#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/ParticleGeometry.hpp"
#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <vector>

namespace yw {
namespace {
using Clock = std::chrono::steady_clock;

constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float fixedPhysicsStep = 1.0f / 60.0f;
constexpr float cameraMouseSensitivity = 0.0024f;
constexpr float targetFrameSeconds = 1.0f / 60.0f;
constexpr float sandFixedPhysicsStep = 1.0f / 120.0f;
// Each mound keeps a small coarse support set and can allocate a dense local
// impact patch. The total is a resource ceiling, not the resting particle target.
constexpr std::size_t maximumSandBaseParticleCount = 10U;
constexpr std::size_t maximumSandImpactDetailParticles = 50U;
constexpr std::size_t maximumSandParticleCount =
    maximumSandBaseParticleCount + maximumSandImpactDetailParticles;
constexpr std::size_t impactSandDetailTarget = maximumSandImpactDetailParticles;
constexpr std::size_t initialSandSupportParticleCount = 10U;
constexpr std::size_t minimumSandSupportParticleCount = 4U;
// The finer render heightfield is required to show the local impact patch;
// DEM collision remains separately tessellated at a coarser bounded resolution.
constexpr int sandSurfaceGridSizeX = 256;
constexpr int sandSurfaceGridSizeZ = 256;
constexpr float sandSurfaceMinX = -10.0f;
constexpr float sandSurfaceMaxX = 10.0f;
constexpr float sandSurfaceMinZ = -10.0f;
constexpr float sandSurfaceMaxZ = 10.0f;
// Place the game sun in the initial camera's forward sky so it is clearly visible.
constexpr Vec3 sceneSunDirection{0.12f, 0.22f, -0.968f};

::yw::physics::bpsnext::BPSDemBridgeSettings makeSandBridgeSettings() {
    using namespace ::yw::physics::bpsnext;
    BPSDemBridgeSettings settings;
    // BPS nodes are surface probes, not sand grains: gravity must not pull
    // them through the independently rendered heightfield. Their motion is
    // driven by detected impacts and tangential surface forces.
    settings.simulation.gravity = {0.0f, 0.0f, 0.0f};
    settings.simulation.linearDampingPerSecond = 1.10f;
    settings.simulation.angularDampingPerSecond = 2.00f;
    settings.simulation.speculativeContactDistanceMeters = 0.001f;
    // Keep near-contact GJK convergence inside the 1 mm speculative-contact
    // band; sub-millimeter gaps are treated as contact rather than iterated
    // indefinitely on nearly parallel faceted faces.
    settings.simulation.narrowPhase.gjkTolerance = 0.0005f;
    settings.simulation.broadPhase.cellSize = 0.9f;
    settings.simulation.broadPhase.overlapTolerance = 0.001f;
    // Probe bodies are lightweight structural markers; 16 iterations are
    // sufficient for their sparse contacts and avoid spending grain-DEM cost
    // on a network that is not itself the sand mass.
    settings.simulation.solver.velocityIterations = 16U;
    settings.simulation.solver.baumgarteFactor = 0.05f;
    settings.simulation.solver.penetrationSlopMeters = 0.006f;
    settings.simulation.solver.maximumBiasSpeed = 0.5f;
    settings.simulation.solver.enableFriction = true;
    settings.simulation.granularContact.enableRollingResistance = true;
    settings.simulation.granularContact.enableTorsionalResistance = true;
    settings.simulation.granularContact.rollingResistanceCoefficient = 0.04f;
    settings.simulation.granularContact.torsionalResistanceCoefficient = 0.015f;
    settings.simulation.maximumContactCacheAgeFrames = 2U;
    // The initial heap is a low-speed settling scene. CCD remains available in
    // BPSNext and has dedicated tests, but is deliberately not used here until
    // its high-motion edge cases have been calibrated for this grain set.
    settings.simulation.enableContinuousCollisionDetection = false;
    settings.restitution = 0.0f;
    settings.staticFriction = 0.70f;
    settings.dynamicFriction = 0.54f;
    return settings;
}
}

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer3D renderer;
    PhysicsWorld3D physics;
    ::yw::physics::bpsnext::BPSParticleSystem sandParticles;
    ::yw::physics::bpsnext::BPSDemBridge sandBridge{makeSandBridgeSettings()};
    ::yw::physics::bpsnext::BPSSandWorld sandArena;
    struct SandSupportNode final {
        Vec3 referencePosition{};
        Vec3 lastObservedVelocity{};
        float influenceRadius = 0.45f;
        bool isAnchor = false;
    };
    ::yw::physics::bpsnext::ParticleGeometry sandSupportGeometry;
    std::unordered_map<std::uint64_t, ::yw::physics::bpsnext::ParticleGeometry> sandGeometryById;
    std::unordered_map<std::uint64_t, SandSupportNode> sandSupportNodes;
    std::map<std::pair<std::uint64_t, std::uint64_t>, float> sandBranchRestLengths;
    std::vector<float> sandCommittedHeightField;
    std::vector<float> sandWorkingHeightField;
    std::uint64_t nextSandParticleId = 1U;
    std::size_t sandMaximumActiveParticles = maximumSandParticleCount;
    ::yw::physics::bpsnext::SimulationStepResult sandLastStepDiagnostics{};
    float sandPhysicsAccumulator = 0.0f;
    float sandSupportQuietSeconds = 0.0f;
    float sandSupportDetailCooldown = 0.0f;
    bool sandSupportMonitoringArmed = false;
    bool sandCollisionRefinementActive = false;
    Vec3 sandCollisionPatchCenter{};
    float debugTitleAccumulator = 0.0f;
    bool bpsDebugEnabled = false;
    Vec3 sandGranularFlowCenter{};
    float sandGranularFlowRadius = 0.0f;
    float sandGranularFlowRemainingSeconds = 0.0f;

    World3D world;
    renderer::Camera3D camera;

    std::vector<renderer::MeshVertex3D> sandSurfaceVertices;
    std::vector<renderer::DustRenderInstance> dustRenderInstances;
    float sandSurfaceRebuildAccumulator = 0.0f;
    bool sandSurfaceNeedsRebuild = false;
    std::vector<std::uint64_t> sandSurfaceColliderIds;
    std::uint64_t sandSurfaceColliderGeneration = 0U;

    int selectedTool = 0;
    bool leftDragging = false;
    float toolYaw = 0.0f;
    float skyTimeSeconds = 0.0f;

    renderer::MeshHandle cubeMesh = 0;
    renderer::MeshHandle sphereMesh = 0;
    renderer::MeshHandle planeMesh = 0;

    bool initialized = false;
    bool running = false;
    bool simulationPaused = false;
    bool gravityEnabled = true;

    // First-person free-fly camera input state.
    bool cameraLookActive = false;
    bool moveForward = false;
    bool moveBackward = false;
    bool moveLeft = false;
    bool moveRight = false;
    bool moveUp = false;
    bool moveDown = false;
    bool moveFast = false;
    bool moveSlow = false;
    float cameraYaw = 0.0f;
    float cameraPitch = -0.21f;
    float cameraMoveSpeed = 14.0f;
    float physicsAccumulator = 0.0f;

    [[nodiscard]] Vec3 cameraForward() const noexcept {
        const float cp = std::cos(cameraPitch);
        return Vec3{
            std::sin(cameraYaw) * cp,
            std::sin(cameraPitch),
            -std::cos(cameraYaw) * cp
        }.normalized();
    }

    [[nodiscard]] Vec3 cameraRight() const noexcept {
        // Build the horizontal right axis from yaw only. This remains stable
        // near the upper/lower pitch limits and prevents camera roll/flips.
        return Vec3{std::cos(cameraYaw), 0.0f, std::sin(cameraYaw)};
    }

    void updateCamera() noexcept {
        constexpr float pitchLimit = 1.48352986f; // 85 degrees; avoid the vertical look singularity
        cameraPitch = std::clamp(cameraPitch, -pitchLimit, pitchLimit);
        const Vec3 forward = cameraForward();
        camera.target = camera.position + forward;
        camera.up = {0.0f, 1.0f, 0.0f};
        camera.verticalFovRadians = 1.30899694f; // 75 degrees, open-world default
        camera.nearPlane = 0.05f;
        camera.farPlane = 3000.0f;

        int width = 0;
        int height = 0;
        window.getSize(width, height);
        if (width > 0 && height > 0) {
            camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        }
    }

    void setCameraCapture(bool enabled) noexcept {
        cameraLookActive = enabled;
        window.setRelativeMouseMode(enabled);
        if (!enabled) {
            moveForward = moveBackward = moveLeft = moveRight = false;
            moveUp = moveDown = moveFast = moveSlow = false;
        }
    }

    void resetCamera() noexcept {
        camera.position = {0.0f, 5.0f, 18.0f};
        cameraYaw = 0.0f;
        cameraPitch = -0.21f;
        cameraMoveSpeed = 14.0f;
        updateCamera();
    }

    void updateBpsDebugTitle() {
        if (!bpsDebugEnabled) return;
        const auto& network = sandParticles.network();
        const auto& simulation = sandBridge.simulationWorld();
        std::size_t dynamicBodies = 0U;
        std::size_t staticBodies = 0U;
        std::size_t sleepingBodies = 0U;
        std::size_t anchorCount = 0U;
        std::size_t branchCount = 0U;
        for (const auto& [id, node] : sandSupportNodes) {
            (void)id;
            if (node.isAnchor) ++anchorCount;
            else ++branchCount;
        }
        for (std::size_t i = 0; i < simulation.bodyCount(); ++i) {
            const auto* body = simulation.bodyAt(i);
            if (body == nullptr) continue;
            if (body->isStatic) ++staticBodies;
            else {
                ++dynamicBodies;
                if (body->isSleeping) ++sleepingBodies;
            }
        }
        std::ostringstream title;
        title << "BPS AGGREGATE | Nodes " << network.particleCount()
              << '/' << sandMaximumActiveParticles
              << " | Anchors " << anchorCount
              << " | Branches " << branchCount
              << " | Links " << network.linkCount()
              << " | DEM " << dynamicBodies << '+' << staticBodies
              << " | Sleep " << sleepingBodies
              << " | Geo " << sandGeometryById.size()
              << " | Dust " << dustRenderInstances.size()
              << " | Tri " << sandSurfaceVertices.size() / 3U
              << " | Contact " << sandLastStepDiagnostics.confirmedContacts
              << " | Pairs " << sandLastStepDiagnostics.solvedPairs;
        window.setTitle(title.str());
    }
    void updateCameraMovement(float deltaTime) noexcept {
        if (!cameraLookActive || deltaTime <= 0.0f) return;
        const Vec3 forward = cameraForward();
        const Vec3 right = cameraRight();
        Vec3 movement{};
        if (moveForward) movement += forward;
        if (moveBackward) movement -= forward;
        if (moveRight) movement += right;
        if (moveLeft) movement -= right;
        if (moveUp) movement.y += 1.0f;
        if (moveDown) movement.y -= 1.0f;

        const float magnitudeSquared = movement.lengthSquared();
        if (magnitudeSquared <= 1.0e-8f) return;

        float speed = cameraMoveSpeed;
        if (moveFast) speed *= 4.0f;
        if (moveSlow) speed *= 0.25f;
        movement *= 1.0f / std::sqrt(magnitudeSquared);
        camera.position += movement * (speed * deltaTime);
        updateCamera();
    }

    void setMovementKey(platform::KeyCode key, bool pressed) noexcept {
        switch (key) {
        case platform::KeyCode::W: moveForward = pressed; break;
        case platform::KeyCode::S: moveBackward = pressed; break;
        case platform::KeyCode::A: moveLeft = pressed; break;
        case platform::KeyCode::D: moveRight = pressed; break;
        case platform::KeyCode::E:
        case platform::KeyCode::Space: moveUp = pressed; break;
        case platform::KeyCode::Q:
        case platform::KeyCode::C: moveDown = pressed; break;
        case platform::KeyCode::Shift: moveFast = pressed; break;
        case platform::KeyCode::Control: moveSlow = pressed; break;
        default: break;
        }
    }

    [[nodiscard]] Vec3 screenRay(float mouseX, float mouseY) const noexcept {
        int width = 0;
        int height = 0;
        window.getSize(width, height);
        if (width <= 0 || height <= 0) return cameraForward();

        const float ndcX = (mouseX / static_cast<float>(width)) * 2.0f - 1.0f;
        const float ndcY = 1.0f - (mouseY / static_cast<float>(height)) * 2.0f;
        const Vec3 forward = cameraForward();
        const Vec3 worldUp{0.0f, 1.0f, 0.0f};
        const Vec3 right = cross(forward, worldUp).normalized();
        const Vec3 up = cross(right, forward).normalized();
        const float tangent = std::tan(camera.verticalFovRadians * 0.5f);
        const float aspect = static_cast<float>(width) / static_cast<float>(height);
        return (forward + right * (ndcX * tangent * aspect) +
            up * (ndcY * tangent)).normalized();
    }

    [[nodiscard]] bool initializeBpsNextSand() {
        using namespace ::yw::physics::bpsnext;
        (void)sandArena.clear(sandBridge);
        sandBridge.clear();
        sandSurfaceColliderIds.clear();
        sandSurfaceColliderGeneration = 0U;
        sandParticles.clear();
        sandGeometryById.clear();
        sandSupportNodes.clear();
        sandBranchRestLengths.clear();
        sandCommittedHeightField.clear();
        sandWorkingHeightField.clear();
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
        sandSupportMonitoringArmed = false;
        sandCollisionRefinementActive = false;
        sandCollisionPatchCenter = {};
        sandGranularFlowCenter = {};
        sandGranularFlowRadius = 0.0f;
        sandGranularFlowRemainingSeconds = 0.0f;
        sandPhysicsAccumulator = 0.0f;
        debugTitleAccumulator = 0.0f;
        sandLastStepDiagnostics = {};
        nextSandParticleId = 1U;
        sandMaximumActiveParticles = maximumSandParticleCount;
        if (!makeIcosahedronGeometry(sandSupportGeometry)) {
            std::cerr << "[BPSNext] Could not build invisible BPS marker geometry.\n";
            return false;
        }
        constexpr float moundHeight = 3.00f;
        constexpr float moundSigma = 2.90f;
        const std::size_t sampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        sandCommittedHeightField.assign(sampleCount, 0.0f);
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        // Sand owns its continuous geometry and volume. This initial shape is
        // generated directly into the sand heightfield, never from BPS nodes.
        for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                const float radiusSquared = worldX * worldX + worldZ * worldZ;
                sandCommittedHeightField[static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x)] =
                    moundHeight * std::exp(
                        -0.5f * radiusSquared / (moundSigma * moundSigma));
            }
        }
        sandWorkingHeightField = sandCommittedHeightField;
        BPSSandArenaSettings arenaSettings;
        arenaSettings.firstStaticBodyId = 1000000000ULL;
        arenaSettings.floorHeight = 0.0f;
        arenaSettings.halfWidthX = 9.0f;
        arenaSettings.halfDepthZ = 9.0f;
        arenaSettings.floorThickness = 0.4f;
        arenaSettings.wallThickness = 0.4f;
        arenaSettings.wallHeight = 5.0f;
        if (sandArena.createRectangularArena(sandBridge, arenaSettings) !=
            BPSSandWorldError::None) {
            std::cerr << "[BPSNext] Static sand arena construction failed.\n";
            return false;
        }
        if (!addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) {
            std::cerr << "[BPSNext] Initial BPS anchor network creation failed.\n";
            return false;
        }
        rebuildSandSurface();
        if (!updateSandSurfaceCollision()) {
            std::cerr << "[BPSNext] Initial continuous sand collider construction failed.\n";
            return false;
        }
        updateSandDustRenderData();
        std::cout << "[BPSNext] Independent continuous sand mound initialized"
                     " | height=" << moundHeight << " m\n";
        std::cout << "[BPSNext] BPS monitoring anchors="
                  << sandSupportNodes.size()
                  << " | local branch budget=" << maximumSandImpactDetailParticles
                  << " | maximum active BPS nodes=" << maximumSandParticleCount
                  << " | sand geometry independent from BPS\n";
        std::cout << "[BPSNext] DEM bodies=" << sandBridge.bodyCount()
                  << " | static arena bodies=" << sandArena.obstacleCount()
                  << " | fixed step=120 Hz\n";
        return true;
    }
    [[nodiscard]] float sampleSandHeight(
        const std::vector<float>& field, float worldX, float worldZ) const noexcept {
        const std::size_t expected =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        if (field.size() != expected) return 0.0f;

        const float gridX = std::clamp(
            (worldX - sandSurfaceMinX) /
                (sandSurfaceMaxX - sandSurfaceMinX) *
                static_cast<float>(sandSurfaceGridSizeX - 1),
            0.0f, static_cast<float>(sandSurfaceGridSizeX - 1));
        const float gridZ = std::clamp(
            (worldZ - sandSurfaceMinZ) /
                (sandSurfaceMaxZ - sandSurfaceMinZ) *
                static_cast<float>(sandSurfaceGridSizeZ - 1),
            0.0f, static_cast<float>(sandSurfaceGridSizeZ - 1));
        const int x0 = static_cast<int>(std::floor(gridX));
        const int z0 = static_cast<int>(std::floor(gridZ));
        const int x1 = std::min(x0 + 1, sandSurfaceGridSizeX - 1);
        const int z1 = std::min(z0 + 1, sandSurfaceGridSizeZ - 1);
        const float tx = gridX - static_cast<float>(x0);
        const float tz = gridZ - static_cast<float>(z0);
        const auto at = [&](int x, int z) {
            return field[static_cast<std::size_t>(z * sandSurfaceGridSizeX + x)];
        };
        const float a = at(x0, z0) * (1.0f - tx) + at(x1, z0) * tx;
        const float b = at(x0, z1) * (1.0f - tx) + at(x1, z1) * tx;
        return a * (1.0f - tz) + b * tz;
    }

    [[nodiscard]] Vec3 sampleSandNormal(
        const std::vector<float>& field, float worldX, float worldZ) const noexcept {
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const float left = sampleSandHeight(field, worldX - stepX, worldZ);
        const float right = sampleSandHeight(field, worldX + stepX, worldZ);
        const float back = sampleSandHeight(field, worldX, worldZ - stepZ);
        const float front = sampleSandHeight(field, worldX, worldZ + stepZ);
        return Vec3{-(right - left) / (2.0f * stepX), 1.0f,
                    -(front - back) / (2.0f * stepZ)}.normalized();
    }

    // Conservative local avalanche relaxation. Material moves only from a
    // cell whose slope exceeds the angle of repose into its lower neighbor.
    // Pairwise height transfers conserve the heightfield volume (before the
    // ground clamp) and are restricted to the active impact neighborhood.
    void relaxGranularHeightField(
        std::vector<float>& field, const Vec3& center,
        float radiusMeters, int iterations) const {
        const std::size_t expected = static_cast<std::size_t>(
            sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        if (field.size() != expected || radiusMeters <= 0.0f || iterations <= 0) return;

        // Dry loose sand: use a 30-degree repose angle (mu = tan(theta)).
        // Static friction holds below this threshold; gravity drives downslope
        // transfer only where the local surface exceeds it.
        constexpr float reposeSlope = 0.57735027f; // tan(30 degrees)
        constexpr float transferRate = 0.18f;
        constexpr float maximumTransferPerEdge = 0.004f;
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const int minX = std::clamp(static_cast<int>(std::floor(
            (center.x - radiusMeters - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int maxX = std::clamp(static_cast<int>(std::ceil(
            (center.x + radiusMeters - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int minZ = std::clamp(static_cast<int>(std::floor(
            (center.z - radiusMeters - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);
        const int maxZ = std::clamp(static_cast<int>(std::ceil(
            (center.z + radiusMeters - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);
        const float radiusSquared = radiusMeters * radiusMeters;
        std::vector<float> delta(field.size(), 0.0f);

        const auto transferPair = [&](std::size_t first, std::size_t second,
            float distance) {
            const float difference = field[first] - field[second];
            const float excess = std::abs(difference) - reposeSlope * distance;
            if (excess <= 0.0f) return;
            const std::size_t source = difference > 0.0f ? first : second;
            const std::size_t destination = difference > 0.0f ? second : first;
            const float available = std::max(0.0f, field[source] + delta[source]);
            const float amount = std::min({
                excess * transferRate,
                maximumTransferPerEdge,
                available * 0.08f
            });
            if (amount <= 1.0e-7f) return;
            delta[source] -= amount;
            delta[destination] += amount;
        };

        for (int iteration = 0; iteration < iterations; ++iteration) {
            std::fill(delta.begin(), delta.end(), 0.0f);
            for (int z = minZ; z <= maxZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                for (int x = minX; x <= maxX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const float dx = worldX - center.x;
                    const float dz = worldZ - center.z;
                    if (dx * dx + dz * dz > radiusSquared) continue;
                    const std::size_t index = static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x);
                    if (x + 1 <= maxX) {
                        transferPair(index, index + 1U, stepX);
                    }
                    if (z + 1 <= maxZ) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX), stepZ);
                    }
                    if (x + 1 <= maxX && z + 1 <= maxZ) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX + 1), std::sqrt(stepX * stepX + stepZ * stepZ));
                    }
                    if (x > minX && z + 1 <= maxZ) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX - 1), std::sqrt(stepX * stepX + stepZ * stepZ));
                    }
                }
            }
            for (int z = minZ; z <= maxZ; ++z) {
                for (int x = minX; x <= maxX; ++x) {
                    const std::size_t index = static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x);
                    field[index] = std::max(0.0f, field[index] + delta[index]);
                }
            }
        }
    }

    // An impact excavates a shallow bowl and deposits the displaced material
    // in a surrounding rim. The discrete height sum is conserved by normalizing
    // the rim weights, then the repose solver lets the rim slump naturally.
    void applyGranularImpactCrater(const Vec3& hitPoint, float impulseNs) {
        if (sandCommittedHeightField.size() != static_cast<std::size_t>(
                sandSurfaceGridSizeX * sandSurfaceGridSizeZ)) return;
        const float strength = std::clamp(impulseNs / 1.0f, 0.35f, 1.4f);
        const float craterRadius = 0.62f + 0.10f * strength;
        const float craterDepth = 0.045f + 0.035f * strength;
        const float sigma = craterRadius * 0.72f;
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const int minX = std::clamp(static_cast<int>(std::floor(
            (hitPoint.x - craterRadius * 2.3f - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int maxX = std::clamp(static_cast<int>(std::ceil(
            (hitPoint.x + craterRadius * 2.3f - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int minZ = std::clamp(static_cast<int>(std::floor(
            (hitPoint.z - craterRadius * 2.3f - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);
        const int maxZ = std::clamp(static_cast<int>(std::ceil(
            (hitPoint.z + craterRadius * 2.3f - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);
        std::vector<float> rimWeights(sandCommittedHeightField.size(), 0.0f);
        float removedHeightSum = 0.0f;
        float rimWeightSum = 0.0f;

        for (int z = minZ; z <= maxZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            for (int x = minX; x <= maxX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                const float dx = worldX - hitPoint.x;
                const float dz = worldZ - hitPoint.z;
                const float distance = std::sqrt(dx * dx + dz * dz);
                const std::size_t index = static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x);
                if (distance <= craterRadius) {
                    const float kernel = std::exp(-0.5f * (dx * dx + dz * dz) /
                        (sigma * sigma));
                    const float edgeT = std::clamp(
                        (craterRadius - distance) / (0.18f * craterRadius), 0.0f, 1.0f);
                    const float edgeFade = edgeT * edgeT * (3.0f - 2.0f * edgeT);
                    const float removal = std::min(
                        sandCommittedHeightField[index], craterDepth * kernel * edgeFade);
                    sandCommittedHeightField[index] -= removal;
                    removedHeightSum += removal;
                } else if (distance <= craterRadius * 2.3f) {
                    const float ringDistance =
                        (distance - craterRadius * 1.38f) / (craterRadius * 0.38f);
                    const float edgeT = std::clamp(
                        (distance - craterRadius) / (0.28f * craterRadius), 0.0f, 1.0f);
                    const float edgeFade = edgeT * edgeT * (3.0f - 2.0f * edgeT);
                    const float weight = edgeFade *
                        std::exp(-0.5f * ringDistance * ringDistance);
                    rimWeights[index] = weight;
                    rimWeightSum += weight;
                }
            }
        }
        if (removedHeightSum > 0.0f && rimWeightSum > 1.0e-6f) {
            const float depositScale = removedHeightSum / rimWeightSum;
            for (int z = minZ; z <= maxZ; ++z) {
                for (int x = minX; x <= maxX; ++x) {
                    const std::size_t index = static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x);
                    sandCommittedHeightField[index] += rimWeights[index] * depositScale;
                }
            }
        }
        sandWorkingHeightField = sandCommittedHeightField;
        sandGranularFlowCenter = hitPoint;
        // Include the upper slope feeding the impact hollow, not only the rim.
        sandGranularFlowRadius = std::max(3.0f, craterRadius * 5.0f);
        sandGranularFlowRemainingSeconds = 4.5f;
        relaxGranularHeightField(
            sandCommittedHeightField, hitPoint, sandGranularFlowRadius, 16);
        sandWorkingHeightField = sandCommittedHeightField;
    }



    [[nodiscard]] bool connectSandSupportBranch(
        std::uint64_t idA, std::uint64_t idB) {
        if (idA == idB) return false;
        const auto* aParticle = sandParticles.network().findParticle(idA);
        const auto* bParticle = sandParticles.network().findParticle(idB);
        if (aParticle == nullptr || bParticle == nullptr) return false;
        const bool alreadyConnected = std::find(
            aParticle->neighborIds.begin(), aParticle->neighborIds.end(), idB) !=
            aParticle->neighborIds.end();
        if (!alreadyConnected && !sandParticles.network().connect(idA, idB)) {
            return false;
        }
        const auto a = sandSupportNodes.find(idA);
        const auto b = sandSupportNodes.find(idB);
        if (a == sandSupportNodes.end() || b == sandSupportNodes.end()) return false;
        const auto key = std::minmax(idA, idB);
        sandBranchRestLengths[{key.first, key.second}] =
            (b->second.referencePosition - a->second.referencePosition).length();
        return true;
    }

    // BPS links exchange momentum, not position-restoring spring forces.
    // A connected neighborhood gradually shares velocity differences, so
    // several probes produce a local average response without pulling one
    // another into a rigid chain or forcing their spacing back to a rest length.
    void applySandNetworkCollectiveResponse(float timeStepSeconds) {
        if (timeStepSeconds <= 0.0f || sandBranchRestLengths.empty()) return;
        constexpr float helperMassKg = 0.12f;
        constexpr float consensusRatePerSecond = 3.2f;
        constexpr float maximumEdgeImpulseNs = 0.0025f;
        const float blend = 1.0f - std::exp(
            -consensusRatePerSecond * timeStepSeconds);

        std::unordered_map<std::uint64_t, float> incidentWeights;
        const auto edgeWeight = [](float referenceLength) {
            return 1.0f / std::max(referenceLength, 0.12f);
        };
        for (const auto& [edge, referenceLength] : sandBranchRestLengths) {
            const float weight = edgeWeight(referenceLength);
            incidentWeights[edge.first] += weight;
            incidentWeights[edge.second] += weight;
        }

        // Accumulate all edge exchanges first. Applying them after this pass
        // avoids making the result depend on unordered_map iteration order.
        std::unordered_map<std::uint64_t, Vec3> netImpulses;
        for (const auto& [edge, referenceLength] : sandBranchRestLengths) {
            const auto* bodyA = sandBridge.findBody(edge.first);
            const auto* bodyB = sandBridge.findBody(edge.second);
            if (bodyA == nullptr || bodyB == nullptr ||
                bodyA->isStatic || bodyB->isStatic) continue;

            const Vec3 relativeVelocity =
                bodyB->motion.linearVelocity - bodyA->motion.linearVelocity;
            const float relativeSpeed = relativeVelocity.length();
            if (!std::isfinite(relativeSpeed) || relativeSpeed <= 1.0e-4f) continue;

            const float weight = edgeWeight(referenceLength);
            const float denominator = std::sqrt(std::max(
                1.0e-8f,
                incidentWeights[edge.first] * incidentWeights[edge.second]));
            const float normalizedWeight = weight / denominator;
            Vec3 impulse = relativeVelocity *
                (0.5f * helperMassKg * blend * normalizedWeight);
            const float impulseLength = impulse.length();
            if (impulseLength > maximumEdgeImpulseNs) {
                impulse *= maximumEdgeImpulseNs / impulseLength;
            }
            netImpulses[edge.first] += impulse;
            netImpulses[edge.second] -= impulse;
        }

        for (const auto& [id, impulse] : netImpulses) {
            if (impulse.lengthSquared() <= 1.0e-12f) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            (void)sandBridge.applyImpulseAtPoint(
                id, impulse, body->motion.position);
        }
    }

    [[nodiscard]] bool addSandSupportNodes(
        const Vec3& center, std::size_t requestedCount, const Vec3& preferredAxis) {
        using namespace ::yw::physics::bpsnext;
        const std::size_t currentCount = sandSupportNodes.size();
        const bool creatingAnchors = currentCount == 0U;
        if (requestedCount == 0U ||
            (creatingAnchors && requestedCount < minimumSandSupportParticleCount) ||
            (creatingAnchors && requestedCount > maximumSandBaseParticleCount) ||
            currentCount >= maximumSandParticleCount ||
            requestedCount > maximumSandParticleCount - currentCount ||
            sandCommittedHeightField.empty() ||
            !std::isfinite(center.x) || !std::isfinite(center.y) ||
            !std::isfinite(center.z)) return false;

        Vec3 axis{preferredAxis.x, 0.0f, preferredAxis.z};
        if (axis.lengthSquared() <= 1.0e-8f) axis = {1.0f, 0.0f, 0.0f};
        axis = axis.normalized();
        Vec3 side = cross({0.0f, 1.0f, 0.0f}, axis).normalized();
        if (side.lengthSquared() <= 1.0e-8f) side = {0.0f, 0.0f, 1.0f};

        std::vector<Vec3> positions;
        positions.reserve(requestedCount);
        if (creatingAnchors) {
            // Derive principal axes from the actual sand footprint.
            const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
                static_cast<float>(sandSurfaceGridSizeX - 1);
            const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
                static_cast<float>(sandSurfaceGridSizeZ - 1);
            double weightSum = 0.0;
            double meanX = 0.0;
            double meanZ = 0.0;
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const float weight = std::max(0.0f, sandCommittedHeightField[
                        static_cast<std::size_t>(z * sandSurfaceGridSizeX + x)]);
                    weightSum += weight;
                    meanX += static_cast<double>(worldX) * weight;
                    meanZ += static_cast<double>(worldZ) * weight;
                }
            }
            if (weightSum <= 1.0e-8) return false;
            meanX /= weightSum;
            meanZ /= weightSum;
            double xx = 0.0;
            double zz = 0.0;
            double xz = 0.0;
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const double dx = worldX - meanX;
                    const double dz = worldZ - meanZ;
                    const double weight = std::max(0.0f, sandCommittedHeightField[
                        static_cast<std::size_t>(z * sandSurfaceGridSizeX + x)]);
                    xx += dx * dx * weight;
                    zz += dz * dz * weight;
                    xz += dx * dz * weight;
                }
            }
            xx /= weightSum;
            zz /= weightSum;
            xz /= weightSum;
            const double anisotropy = std::sqrt(
                std::max(0.0, (xx - zz) * (xx - zz) + 4.0 * xz * xz));
            const double angle = anisotropy > 1.0e-6
                ? 0.5 * std::atan2(2.0 * xz, xx - zz) : 0.0;
            axis = {static_cast<float>(std::cos(angle)), 0.0f,
                    static_cast<float>(std::sin(angle))};
            side = {-axis.z, 0.0f, axis.x};
            const double majorVariance = 0.5 * (xx + zz + anisotropy);
            const float footprintRadius = std::clamp(
                2.0f * static_cast<float>(std::sqrt(std::max(majorVariance, 0.01))),
                0.8f, 5.5f);
            const Vec3 centroid{
                static_cast<float>(meanX), 0.0f, static_cast<float>(meanZ)};
            const std::array<std::array<float, 2>, 10> anchorPattern{{
                {{0.00f, 0.00f}},
                {{-0.38f, 0.00f}}, {{0.38f, 0.00f}},
                {{0.00f, -0.38f}}, {{0.00f, 0.38f}},
                {{-0.70f, -0.70f}}, {{0.70f, -0.70f}},
                {{-0.70f, 0.70f}}, {{0.70f, 0.70f}},
                {{0.95f, 0.00f}}
            }};
            for (std::size_t i = 0; i < requestedCount; ++i) {
                positions.push_back(centroid +
                    axis * (anchorPattern[i][0] * footprintRadius) +
                    side * (anchorPattern[i][1] * footprintRadius));
            }
        } else {
            // Local branches are concentrated around the disturbed region.
            constexpr float goldenAngle = 2.39996323f;
            constexpr float innerRadius = 0.16f;
            constexpr float outerRadius = 1.20f;
            for (std::size_t i = 0U; i < requestedCount; ++i) {
                const float t = (static_cast<float>(i) + 0.5f) /
                    static_cast<float>(requestedCount);
                const float radius = innerRadius +
                    (outerRadius - innerRadius) * std::sqrt(t);
                const float angle = goldenAngle * static_cast<float>(i);
                positions.push_back(center +
                    axis * (radius * std::cos(angle)) +
                    side * (radius * std::sin(angle)));
            }
        }

        constexpr float helperRadiusMeters = 0.04f;
        constexpr float helperMassKg = 0.12f;
        constexpr float helperVolumeM3 =
            4.0f / 3.0f * 3.14159265358979323846f *
            helperRadiusMeters * helperRadiusMeters * helperRadiusMeters;
        const std::vector<std::uint64_t> existingIds =
            sandParticles.network().particleIds();
        std::vector<BPSParticleSeed> seeds;
        std::vector<std::uint64_t> newIds;
        seeds.reserve(requestedCount);
        newIds.reserve(requestedCount);
        for (const Vec3& markerBasePosition : positions) {
            const float x = markerBasePosition.x;
            const float z = markerBasePosition.z;
            // Put each probe on the actual render surface normal, with only
            // enough clearance for its diagnostic marker. Do not seed probes
            // from the coarse DEM collision approximation.
            const Vec3 surfacePoint{
                x, sampleSandHeight(sandWorkingHeightField, x, z), z};
            const Vec3 surfaceNormal = sampleSandNormal(
                sandWorkingHeightField, x, z);
            const Vec3 markerPosition = surfacePoint + surfaceNormal * 0.085f;
            BPSParticleState state;
            state.position = markerPosition;
            state.orientation = {};
            state.massKg = helperMassKg;
            state.solidVolumeM3 = helperVolumeM3;
            const std::uint64_t id = nextSandParticleId++;
            seeds.push_back({id, state});
            newIds.push_back(id);
        }
        if (!sandParticles.addInitialParticles(seeds)) {
            std::cerr << "[BPSNext] Could not add BPS support/branch nodes.\n";
            return false;
        }

        bool registrationOk = true;
        for (const BPSParticleSeed& seed : seeds) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, seed.id, sandSupportGeometry)) {
                registrationOk = false;
                break;
            }
            sandGeometryById.emplace(seed.id, sandSupportGeometry);
            sandSupportNodes.emplace(seed.id, SandSupportNode{
                seed.state.position, seed.state.linearVelocity,
                creatingAnchors ? 0.55f : 0.24f, creatingAnchors});
        }
        if (registrationOk) {
            std::vector<std::uint64_t> candidates = existingIds;
            for (std::size_t i = 0; i < newIds.size(); ++i) {
                if (creatingAnchors && i == 0U) {
                    candidates.push_back(newIds[i]);
                    continue;
                }
                std::uint64_t nearestId = 0U;
                float nearestDistanceSquared = std::numeric_limits<float>::max();
                const Vec3 p = sandSupportNodes.at(newIds[i]).referencePosition;
                for (const std::uint64_t candidateId : candidates) {
                    const auto candidate = sandSupportNodes.find(candidateId);
                    if (candidate == sandSupportNodes.end()) continue;
                    const float distanceSquared =
                        (candidate->second.referencePosition - p).lengthSquared();
                    if (distanceSquared < nearestDistanceSquared) {
                        nearestDistanceSquared = distanceSquared;
                        nearestId = candidateId;
                    }
                }
                if (nearestId == 0U ||
                    !connectSandSupportBranch(nearestId, newIds[i])) {
                    registrationOk = false;
                    break;
                }

                // Add a second independent neighbor whenever available.
                // This closes local loops so load can be shared across a mesh
                // instead of propagating through a single parent-child chain.
                std::uint64_t secondNearestId = 0U;
                float secondNearestDistanceSquared =
                    std::numeric_limits<float>::max();
                for (const std::uint64_t candidateId : candidates) {
                    if (candidateId == nearestId) continue;
                    const auto candidate = sandSupportNodes.find(candidateId);
                    if (candidate == sandSupportNodes.end()) continue;
                    const float distanceSquared =
                        (candidate->second.referencePosition - p).lengthSquared();
                    if (distanceSquared < secondNearestDistanceSquared) {
                        secondNearestDistanceSquared = distanceSquared;
                        secondNearestId = candidateId;
                    }
                }
                if (secondNearestId != 0U &&
                    !connectSandSupportBranch(secondNearestId, newIds[i])) {
                    registrationOk = false;
                    break;
                }
                candidates.push_back(newIds[i]);
            }
        }
        const auto rollbackNodes = [&]() {
            for (const std::uint64_t id : newIds) {
                (void)sandParticles.network().removeParticle(id);
                sandSupportNodes.erase(id);
                sandGeometryById.erase(id);
            }
            for (auto it = sandBranchRestLengths.begin();
                 it != sandBranchRestLengths.end();) {
                const bool touchesNew =
                    std::find(newIds.begin(), newIds.end(), it->first.first) != newIds.end() ||
                    std::find(newIds.begin(), newIds.end(), it->first.second) != newIds.end();
                if (touchesNew) it = sandBranchRestLengths.erase(it);
                else ++it;
            }
            (void)sandBridge.synchronize(sandParticles);
        };
        if (!registrationOk) {
            rollbackNodes();
            std::cerr << "[BPSNext] BPS anchor/branch topology construction failed.\n";
            return false;
        }
        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            rollbackNodes();
            std::cerr << "[BPSNext] BPS marker DEM synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            return false;
        }
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.30f;
        return true;
    }

    void rebaseSandAnchorReferences() {
        for (auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            node.referencePosition = body->motion.position;
            node.lastObservedVelocity = body->motion.linearVelocity;
        }
    }

    void removeSandSupportBranches() {
        std::vector<std::uint64_t> branchIds;
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) branchIds.push_back(id);
        }
        for (const std::uint64_t id : branchIds) {
            (void)sandParticles.network().removeParticle(id);
            sandSupportNodes.erase(id);
            sandGeometryById.erase(id);
        }
        for (auto it = sandBranchRestLengths.begin();
             it != sandBranchRestLengths.end();) {
            const bool endpointRemoved =
                std::find(branchIds.begin(), branchIds.end(), it->first.first) != branchIds.end() ||
                std::find(branchIds.begin(), branchIds.end(), it->first.second) != branchIds.end();
            if (endpointRemoved) it = sandBranchRestLengths.erase(it);
            else ++it;
        }
        const auto syncError = sandBridge.synchronize(sandParticles);
        if (syncError != ::yw::physics::bpsnext::BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Could not prune temporary BPS branches; simulation paused.\n";
            simulationPaused = true;
            return;
        }
        rebaseSandAnchorReferences();
        sandCollisionRefinementActive = false;
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
    }

    void updateSandSupportLifecycle(float deltaTime) {
        if (sandSupportNodes.empty()) return;
        const float safeDelta = std::max(deltaTime, 1.0e-4f);
        sandSupportDetailCooldown = std::max(
            0.0f, sandSupportDetailCooldown - safeDelta);
        float maximumSpeed = 0.0f;
        float maximumAcceleration = 0.0f;
        float maximumDisplacement = 0.0f;
        float maximumShearSpeed = 0.0f;
        std::uint64_t fastestParticleId = 0U;
        Vec3 fastestPosition{};
        Vec3 fastestVelocity{};
        for (auto& [id, node] : sandSupportNodes) {
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const Vec3 velocity = body->motion.linearVelocity;
            const float speed = velocity.length();
            const float acceleration =
                (velocity - node.lastObservedVelocity).length() / safeDelta;
            const float displacement =
                (body->motion.position - node.referencePosition).length();
            node.lastObservedVelocity = velocity;
            maximumAcceleration = std::max(maximumAcceleration, acceleration);
            maximumDisplacement = std::max(maximumDisplacement, displacement);
            if (speed > maximumSpeed) {
                maximumSpeed = speed;
                fastestParticleId = id;
                fastestPosition = body->motion.position;
                fastestVelocity = velocity;
            }
        }
        const auto& network = sandParticles.network();
        for (const std::uint64_t id : network.particleIds()) {
            const auto* particle = network.findParticle(id);
            const auto* bodyA = sandBridge.findBody(id);
            if (particle == nullptr || bodyA == nullptr) continue;
            for (const std::uint64_t neighborId : particle->neighborIds) {
                if (neighborId <= id) continue;
                const auto* bodyB = sandBridge.findBody(neighborId);
                if (bodyB == nullptr) continue;
                const Vec3 relative =
                    bodyA->motion.linearVelocity - bodyB->motion.linearVelocity;
                maximumShearSpeed = std::max(
                    maximumShearSpeed, std::sqrt(
                        relative.x * relative.x + relative.z * relative.z));
            }
        }

        constexpr float stableSpeedThreshold = 0.055f;
        constexpr float stableDurationSeconds = 3.50f;
        if (!sandSupportMonitoringArmed) {
            if (maximumSpeed <= stableSpeedThreshold) {
                sandSupportQuietSeconds += safeDelta;
            } else {
                sandSupportQuietSeconds = 0.0f;
            }
            if (sandSupportQuietSeconds >= 0.85f) {
                sandSupportMonitoringArmed = true;
                sandSupportQuietSeconds = 0.0f;
                rebaseSandAnchorReferences();
            }
            return;
        }

        const bool disturbed =
            maximumSpeed >= 0.10f ||
            maximumAcceleration >= 2.0f ||
            maximumShearSpeed >= 0.10f ||
            (maximumDisplacement >= 0.035f && maximumSpeed >= 0.035f);
        if (disturbed) {
            sandSurfaceNeedsRebuild = true;
            sandSupportQuietSeconds = 0.0f;
            const std::size_t anchorCount = static_cast<std::size_t>(
                std::count_if(sandSupportNodes.begin(), sandSupportNodes.end(),
                    [](const auto& item) { return item.second.isAnchor; }));
            const std::size_t branchCount = sandSupportNodes.size() - anchorCount;
            if (branchCount < impactSandDetailTarget &&
                sandSupportDetailCooldown <= 0.0f &&
                fastestParticleId != 0U) {
                Vec3 branchAxis{fastestVelocity.x, 0.0f, fastestVelocity.z};
                if (branchAxis.lengthSquared() <= 1.0e-8f) {
                    branchAxis = {fastestPosition.x, 0.0f, fastestPosition.z};
                }
                if (branchAxis.lengthSquared() <= 1.0e-8f)
                    branchAxis = {1.0f, 0.0f, 0.0f};
                const std::size_t count = std::min<std::size_t>(
                    8U, impactSandDetailTarget - branchCount);
                if (addSandSupportNodes(fastestPosition, count, branchAxis)) {
                    std::cout << "[BPSNext] Local BPS branching"
                              << " | anchors=" << anchorCount
                              << " | branches="
                              << sandSupportNodes.size() - anchorCount
                              << " | shear=" << maximumShearSpeed
                              << " | acceleration=" << maximumAcceleration
                              << '\n';
                }
            }
        } else {
            sandSupportQuietSeconds += safeDelta;
        }

        if (sandSupportQuietSeconds >= stableDurationSeconds) {
            const bool hadTemporaryBranches =
                sandSupportNodes.size() > maximumSandBaseParticleCount;
            const bool collisionNeedsRefresh =
                hadTemporaryBranches || sandCollisionRefinementActive;
            if (hadTemporaryBranches) {
                sandSurfaceNeedsRebuild = true;
                rebuildSandSurface();
                sandCommittedHeightField = sandWorkingHeightField;
                removeSandSupportBranches();
            }
            rebaseSandAnchorReferences();
            sandSupportMonitoringArmed = false;
            sandSupportQuietSeconds = 0.0f;
            if (collisionNeedsRefresh && !simulationPaused) {
                sandCollisionRefinementActive = false;
                sandWorkingHeightField = sandCommittedHeightField;
                rebuildSandSurface();
                sandSurfaceNeedsRebuild = false;
                (void)updateSandSurfaceCollision();
                std::cout << "[BPSNext] Stable again | temporary branches removed"
                          << " | anchors retained=" << sandSupportNodes.size()
                          << " | sand geometry preserved\n";
            }
        }
    }
    void rebuildSandSurface() {
        constexpr float extentX = sandSurfaceMaxX - sandSurfaceMinX;
        constexpr float extentZ = sandSurfaceMaxZ - sandSurfaceMinZ;
        constexpr float stepX = extentX /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        constexpr float stepZ = extentZ /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        constexpr float groundY = 0.0f;
        const std::size_t sampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        if (sandCommittedHeightField.size() != sampleCount) {
            sandCommittedHeightField.assign(sampleCount, groundY);
        }

        std::vector<float> heights = sandCommittedHeightField;
        // Accumulate probe contributions and average overlapping responses.
        std::vector<float> weightedSurfaceDelta(sampleCount, 0.0f);
        std::vector<float> surfaceResponseWeight(sampleCount, 0.0f);
        for (const auto& [id, node] : sandSupportNodes) {
            if (!sandSupportMonitoringArmed) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const Vec3 current = body->motion.position;

            const Vec3 reference = node.referencePosition;
            const float radius = std::max(node.influenceRadius, 0.1f);
            const float radiusSquared = radius * radius;
            const float verticalDisplacement = std::clamp(
                current.y - reference.y, -1.10f, 1.10f);

            const float minX = std::min(current.x, reference.x) - radius * 2.5f;
            const float maxX = std::max(current.x, reference.x) + radius * 2.5f;
            const float minZ = std::min(current.z, reference.z) - radius * 2.5f;
            const float maxZ = std::max(current.z, reference.z) + radius * 2.5f;
            const int minGridX = std::clamp(static_cast<int>(
                std::floor((minX - sandSurfaceMinX) / stepX)),
                0, sandSurfaceGridSizeX - 1);
            const int maxGridX = std::clamp(static_cast<int>(
                std::ceil((maxX - sandSurfaceMinX) / stepX)),
                0, sandSurfaceGridSizeX - 1);
            const int minGridZ = std::clamp(static_cast<int>(
                std::floor((minZ - sandSurfaceMinZ) / stepZ)),
                0, sandSurfaceGridSizeZ - 1);
            const int maxGridZ = std::clamp(static_cast<int>(
                std::ceil((maxZ - sandSurfaceMinZ) / stepZ)),
                0, sandSurfaceGridSizeZ - 1);

            for (int z = minGridZ; z <= maxGridZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                const float currentDz = worldZ - current.z;
                const float referenceDz = worldZ - reference.z;
                for (int x = minGridX; x <= maxGridX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const float currentDx = worldX - current.x;
                    const float referenceDx = worldX - reference.x;
                    const float currentDistanceSquared =
                        currentDx * currentDx + currentDz * currentDz;
                    const float referenceDistanceSquared =
                        referenceDx * referenceDx + referenceDz * referenceDz;
                    const float currentKernel = std::exp(
                        -0.5f * currentDistanceSquared / radiusSquared);
                    const float referenceKernel = std::exp(
                        -0.5f * referenceDistanceSquared / radiusSquared);
                    // Move material locally instead of simply adding/removing
                    // height: the narrow kernel gains volume while its broader
                    // 1.5x-radius ring gives approximately equal volume back.
                    const float outerKernel = std::exp(
                        -0.5f * currentDistanceSquared / (2.25f * radiusSquared));
                    const float horizontalTransfer =
                        0.18f * (currentKernel - referenceKernel);
                    // Keep the surface/probe feedback gain below one. A gain
                    // above one made the moving DEM proxy chase a receding
                    // collision surface and amplified the deformation.
                    const float verticalTransfer = 0.55f * verticalDisplacement *
                        (currentKernel - (1.0f / 2.25f) * outerKernel);
                    const float responseWeight =
                        std::max(currentKernel, referenceKernel);
                    if (responseWeight <= 1.0e-5f) continue;
                    const std::size_t index = static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x);
                    weightedSurfaceDelta[index] +=
                        (horizontalTransfer + verticalTransfer) * responseWeight;
                    surfaceResponseWeight[index] += responseWeight;
                }
            }
        }
        // One probe keeps its own response; overlapping neighbors contribute
        // their weighted mean, not an additive force that grows with node count.
        for (std::size_t i = 0; i < heights.size(); ++i) {
            if (surfaceResponseWeight[i] <= 1.0e-6f) continue;
            const float collectiveDelta =
                weightedSurfaceDelta[i] / surfaceResponseWeight[i];
            heights[i] = std::max(groundY, heights[i] + collectiveDelta);
        }

        // Do not blur the whole deformation like a viscous fluid. Let only
        // over-steep cells move downslope through a conservative repose solver.
        // Commit ONLY the solver's material-transfer delta to the persistent
        // field. Without this, every rebuild restarted from the same committed
        // surface and the avalanche could never accumulate over time.
        if (sandGranularFlowRemainingSeconds > 0.0f &&
            sandGranularFlowRadius > 0.0f) {
            const std::vector<float> beforeAvalanche = heights;
            relaxGranularHeightField(
                heights, sandGranularFlowCenter, sandGranularFlowRadius, 2);
            for (std::size_t i = 0; i < heights.size(); ++i) {
                const float transferredHeight = heights[i] - beforeAvalanche[i];
                if (std::abs(transferredHeight) <= 1.0e-8f) continue;
                sandCommittedHeightField[i] = std::max(
                    groundY, sandCommittedHeightField[i] + transferredHeight);
            }
        }
        sandWorkingHeightField = heights;

        sandSurfaceVertices.clear();
        sandSurfaceVertices.reserve(sampleCount * 6U);
        const auto vertexAt = [&](int x, int z) {
            const std::size_t index =
                static_cast<std::size_t>(z * sandSurfaceGridSizeX + x);
            const float left = heights[static_cast<std::size_t>(
                z * sandSurfaceGridSizeX + std::max(0, x - 1))];
            const float right = heights[static_cast<std::size_t>(
                z * sandSurfaceGridSizeX +
                std::min(sandSurfaceGridSizeX - 1, x + 1))];
            const float back = heights[static_cast<std::size_t>(
                std::max(0, z - 1) * sandSurfaceGridSizeX + x)];
            const float front = heights[static_cast<std::size_t>(
                std::min(sandSurfaceGridSizeZ - 1, z + 1) *
                    sandSurfaceGridSizeX + x)];
            const Vec3 normal = Vec3{
                -(right - left) / (2.0f * stepX), 1.0f,
                -(front - back) / (2.0f * stepZ)}.normalized();
            const float px = sandSurfaceMinX + static_cast<float>(x) * stepX;
            const float pz = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            return renderer::MeshVertex3D{
                {px, heights[index] + 0.004f, pz},
                normal, {px * 3.5f, pz * 3.5f}
            };
        };

        for (int z = 0; z < sandSurfaceGridSizeZ - 1; ++z) {
            for (int x = 0; x < sandSurfaceGridSizeX - 1; ++x) {
                const std::size_t index =
                    static_cast<std::size_t>(z * sandSurfaceGridSizeX + x);
                const float maximum = std::max({
                    heights[index], heights[index + 1],
                    heights[index + sandSurfaceGridSizeX],
                    heights[index + sandSurfaceGridSizeX + 1]
                });
                if (maximum < groundY + 0.015f) continue;
                const auto a = vertexAt(x, z);
                const auto b = vertexAt(x, z + 1);
                const auto c = vertexAt(x + 1, z);
                const auto d = vertexAt(x + 1, z + 1);
                sandSurfaceVertices.insert(
                    sandSurfaceVertices.end(), {a, b, c, c, b, d});
            }
        }

        if (!renderer.updateSandSurface(sandSurfaceVertices)) {
            std::cerr << "[BPSNext] Continuous aggregate surface upload failed.\n";
        }
    }

    [[nodiscard]] bool updateSandSurfaceCollision() {
        using namespace ::yw::physics::bpsnext;
        // Collision is rebuilt from the independently owned continuous sand field.
        // BPS probes can influence that field while active, but they are never the
        // source geometry of the mound and are never treated as physical sand grains.

        // The render heightfield is represented in DEM by a bounded set of
        // convex triangular prisms. Each prism has the same sampled top face
        // as the coarse collision tessellation and a small buried base; the
        // two triangles of each cell meet without a top-surface gap.
        constexpr int collisionCellsX = 16;
        constexpr int collisionCellsZ = 16;
        constexpr int localCollisionCells = 32;
        constexpr float buriedBaseY = -0.12f;
        const float cellStepX =
            (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(collisionCellsX);
        const float cellStepZ =
            (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(collisionCellsZ);

        // Replace a 2x2 block of coarse cells with a 32x32 local patch.
        // Snapping the patch to coarse-cell boundaries prevents overlapping
        // static convex colliders and avoids gaps at the refinement boundary.
        int patchStartX = 0;
        int patchStartZ = 0;
        float patchMinX = sandSurfaceMinX;
        float patchMinZ = sandSurfaceMinZ;
        if (sandCollisionRefinementActive) {
            const float gridX = std::clamp(
                (sandCollisionPatchCenter.x - sandSurfaceMinX) / cellStepX,
                0.0f, static_cast<float>(collisionCellsX - 1));
            const float gridZ = std::clamp(
                (sandCollisionPatchCenter.z - sandSurfaceMinZ) / cellStepZ,
                0.0f, static_cast<float>(collisionCellsZ - 1));
            const int cellX = static_cast<int>(std::floor(gridX));
            const int cellZ = static_cast<int>(std::floor(gridZ));
            const float fractionX = gridX - static_cast<float>(cellX);
            const float fractionZ = gridZ - static_cast<float>(cellZ);
            patchStartX = std::clamp(cellX - (fractionX < 0.5f ? 1 : 0),
                0, collisionCellsX - 2);
            patchStartZ = std::clamp(cellZ - (fractionZ < 0.5f ? 1 : 0),
                0, collisionCellsZ - 2);
            patchMinX = sandSurfaceMinX + static_cast<float>(patchStartX) * cellStepX;
            patchMinZ = sandSurfaceMinZ + static_cast<float>(patchStartZ) * cellStepZ;
        }

        const std::uint64_t generationBase =
            2000000000ULL + (++sandSurfaceColliderGeneration) * 10000ULL;
        std::vector<std::uint64_t> newColliderIds;
        newColliderIds.reserve(sandCollisionRefinementActive ? 2500U : 512U);
        std::uint64_t localIndex = 0U;

        const auto registerTriangle = [&](const Vec3& a, const Vec3& b,
            const Vec3& c) -> bool {
            if (std::max({a.y, b.y, c.y}) < 0.015f) return true;

            std::vector<Vec3> vertices{
                a, b, c,
                {a.x, buriedBaseY, a.z},
                {b.x, buriedBaseY, b.z},
                {c.x, buriedBaseY, c.z}
            };
            std::vector<Triangle> triangles{
                {0U, 1U, 2U}, {3U, 5U, 4U},
                {1U, 0U, 3U}, {1U, 3U, 4U},
                {2U, 1U, 4U}, {2U, 4U, 5U},
                {0U, 2U, 5U}, {0U, 5U, 3U}
            };

            ParticleGeometry geometry;
            if (!geometry.buildConvex(vertices, triangles)) return false;

            // buildConvex recenters the mesh at its volume centroid. Preserve
            // that world-space centroid as the static body's transform.
            const Vec3 centroid = vertices.front() - geometry.vertices().front();
            const float volume = static_cast<float>(geometry.referenceVolume());
            if (!std::isfinite(volume) || volume <= 1.0e-8f) return false;

            const std::uint64_t id = generationBase + localIndex++;
            if (!sandBridge.registerStaticBody(
                    id, geometry, centroid, volume)) {
                return false;
            }
            newColliderIds.push_back(id);
            return true;
        };

        const std::vector<float>& field = sandWorkingHeightField.empty()
            ? sandCommittedHeightField : sandWorkingHeightField;
        if (field.empty()) return false;

        for (int z = 0; z < collisionCellsZ; ++z) {
            const float z0 = sandSurfaceMinZ + z * cellStepZ;
            const float z1 = z0 + cellStepZ;
            for (int x = 0; x < collisionCellsX; ++x) {
                if (sandCollisionRefinementActive &&
                    x >= patchStartX && x < patchStartX + 2 &&
                    z >= patchStartZ && z < patchStartZ + 2) {
                    continue;
                }
                const float x0 = sandSurfaceMinX + x * cellStepX;
                const float x1 = x0 + cellStepX;
                const Vec3 a{x0, sampleSandHeight(field, x0, z0), z0};
                const Vec3 b{x0, sampleSandHeight(field, x0, z1), z1};
                const Vec3 c{x1, sampleSandHeight(field, x1, z0), z0};
                const Vec3 d{x1, sampleSandHeight(field, x1, z1), z1};
                if (!registerTriangle(a, b, c) ||
                    !registerTriangle(c, b, d)) {
                    for (const std::uint64_t id : newColliderIds)
                        (void)sandBridge.removeStaticBody(id);
                    return false;
                }
            }
        }

        if (sandCollisionRefinementActive) {
            const float localStepX = (2.0f * cellStepX) /
                static_cast<float>(localCollisionCells);
            const float localStepZ = (2.0f * cellStepZ) /
                static_cast<float>(localCollisionCells);
            for (int z = 0; z < localCollisionCells; ++z) {
                const float z0 = patchMinZ + static_cast<float>(z) * localStepZ;
                const float z1 = z0 + localStepZ;
                for (int x = 0; x < localCollisionCells; ++x) {
                    const float x0 = patchMinX + static_cast<float>(x) * localStepX;
                    const float x1 = x0 + localStepX;
                    const Vec3 a{x0, sampleSandHeight(field, x0, z0), z0};
                    const Vec3 b{x0, sampleSandHeight(field, x0, z1), z1};
                    const Vec3 c{x1, sampleSandHeight(field, x1, z0), z0};
                    const Vec3 d{x1, sampleSandHeight(field, x1, z1), z1};
                    if (!registerTriangle(a, b, c) ||
                        !registerTriangle(c, b, d)) {
                        for (const std::uint64_t id : newColliderIds)
                            (void)sandBridge.removeStaticBody(id);
                        return false;
                    }
                }
            }
        }

        // Swap only after the new collider set is fully constructed. This
        // avoids a frame with no physical sand surface during deformation.
        for (const std::uint64_t oldId : sandSurfaceColliderIds) {
            if (!sandBridge.removeStaticBody(oldId)) {
                for (const std::uint64_t id : newColliderIds)
                    (void)sandBridge.removeStaticBody(id);
                return false;
            }
        }
        sandSurfaceColliderIds = std::move(newColliderIds);
        return !sandSurfaceColliderIds.empty();
    }

    void updateSandDustRenderData() {
        // BPSNext has no fake dust inventory. Keep the existing renderer path
        // explicitly empty until a mass-conserving dust transfer model exists.
        dustRenderInstances.clear();
        (void)renderer.updateDustInstances(dustRenderInstances);
    }

    [[nodiscard]] bool findSandSurfaceHit(
        const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const {
        const std::vector<float>& field = sandWorkingHeightField.empty()
            ? sandCommittedHeightField : sandWorkingHeightField;
        if (field.empty() || direction.lengthSquared() <= 1.0e-8f) return false;

        constexpr float marchStep = 0.035f;
        constexpr float maximumDistance = 100.0f;
        float previousDistance = 0.0f;
        for (float distance = marchStep;
             distance <= maximumDistance; distance += marchStep) {
            const Vec3 point = origin + direction * distance;
            if (point.x < sandSurfaceMinX || point.x > sandSurfaceMaxX ||
                point.z < sandSurfaceMinZ || point.z > sandSurfaceMaxZ) {
                previousDistance = distance;
                continue;
            }

            const float surfaceHeight =
                sampleSandHeight(field, point.x, point.z);
            if (point.y <= surfaceHeight) {
                float low = previousDistance;
                float high = distance;
                for (int iteration = 0; iteration < 12; ++iteration) {
                    const float middle = 0.5f * (low + high);
                    const Vec3 candidate = origin + direction * middle;
                    const float candidateHeight = sampleSandHeight(
                        field, candidate.x, candidate.z);
                    if (candidate.y > candidateHeight) low = middle;
                    else high = middle;
                }
                const float hitDistance = 0.5f * (low + high);
                hitPoint = origin + direction * hitDistance;
                hitPoint.y = sampleSandHeight(
                    field, hitPoint.x, hitPoint.z);
                return true;
            }
            previousDistance = distance;
        }
        return false;
    }

    [[nodiscard]] bool trySandImpact() {
        using namespace ::yw::physics::bpsnext;
        const Vec3 direction = screenRay(
            static_cast<float>(windowWidth) * 0.5f,
            static_cast<float>(windowHeight) * 0.5f);
        Vec3 hitPoint{};
        if (!findSandSurfaceHit(camera.position, direction, hitPoint)) return false;
        if (sandSupportNodes.empty() &&
            !addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) return false;

        sandSupportMonitoringArmed = true;
        rebaseSandAnchorReferences();
        applyGranularImpactCrater(hitPoint, 1.15f);
        sandWorkingHeightField = sandCommittedHeightField;
        sandCollisionPatchCenter = hitPoint;
        sandCollisionRefinementActive = true;
        if (!updateSandSurfaceCollision()) {
            sandCollisionRefinementActive = false;
            std::cerr << "[BPSNext] Local sand collision refinement failed.\n";
            return false;
        }

        const Vec3 impactAxis{direction.x, 0.0f, direction.z};
        const std::size_t anchorCount = static_cast<std::size_t>(
            std::count_if(sandSupportNodes.begin(), sandSupportNodes.end(),
                [](const auto& item) { return item.second.isAnchor; }));
        const std::size_t branchCount = sandSupportNodes.size() - anchorCount;
        if (branchCount < impactSandDetailTarget) {
            const std::size_t addCount = impactSandDetailTarget - branchCount;
            if (!addSandSupportNodes(hitPoint, addCount, impactAxis)) {
                std::cerr << "[BPSNext] Could not allocate local BPS impact branches.\n";
            }
        }

        // Feed the network a real compressive component as well as lateral
        // shear. The heightfield remains the sand; probes only report its local
        // collective response and are stopped by the current surface collider.
        const Vec3 anchorImpulse{
            direction.x * 0.12f, -0.10f, direction.z * 0.12f};
        float anchorWeightSum = 0.0f;
        std::vector<std::pair<std::uint64_t, float>> anchors;
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float dx = body->motion.position.x - hitPoint.x;
            const float dz = body->motion.position.z - hitPoint.z;
            const float weight = std::exp(
                -0.5f * (dx * dx + dz * dz) / 9.0f);
            anchors.emplace_back(id, weight);
            anchorWeightSum += weight;
        }
        if (anchorWeightSum > 1.0e-6f) {
            for (const auto& [id, weight] : anchors) {
                const auto* body = sandBridge.findBody(id);
                if (body == nullptr) continue;
                const Vec3 point = body->motion.position;
                const Vec3 weightedImpulse =
                    anchorImpulse * (weight / anchorWeightSum);
                (void)sandBridge.applyImpulseAtPoint(id, weightedImpulse, point);
            }
        }

        const Vec3 branchImpulse{
            direction.x * 0.24f, -0.48f, direction.z * 0.24f};
        std::vector<std::pair<std::uint64_t, float>> affectedBranches;
        float branchWeightSum = 0.0f;
        for (const auto& [id, node] : sandSupportNodes) {
            if (node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float dx = body->motion.position.x - hitPoint.x;
            const float dz = body->motion.position.z - hitPoint.z;
            const float distanceSquared = dx * dx + dz * dz;
            if (distanceSquared > 1.65f * 1.65f) continue;
            const float weight = std::exp(
                -0.5f * distanceSquared / (0.72f * 0.72f));
            affectedBranches.emplace_back(id, weight);
            branchWeightSum += weight;
        }
        if (branchWeightSum > 1.0e-6f) {
            for (const auto& [id, weight] : affectedBranches) {
                const auto* body = sandBridge.findBody(id);
                if (body == nullptr) continue;
                const Vec3 radial{
                    body->motion.position.x - hitPoint.x,
                    0.0f,
                    body->motion.position.z - hitPoint.z};
                const Vec3 outward = radial.lengthSquared() > 1.0e-8f
                    ? radial.normalized() : Vec3{};
                const Vec3 desiredImpulse =
                    branchImpulse * (weight / branchWeightSum) +
                    outward * (0.18f * weight / branchWeightSum);
                (void)sandBridge.applyImpulseAtPoint(
                    id, desiredImpulse, body->motion.position);
            }
        }

        sandSupportQuietSeconds = 0.0f;
        sandSurfaceRebuildAccumulator = 0.10f;
        sandSurfaceNeedsRebuild = true;
        rebuildSandSurface();
        sandSurfaceNeedsRebuild = false;
        updateSandDustRenderData();
        std::cout << "[BPSNext] Impact activated BPS locally"
                  << " | anchors=" << anchorCount
                  << " | local branches=" << sandSupportNodes.size() - anchorCount
                  << " | affected probes=" << affectedBranches.size()
                  << " | continuous sand field retained\n";
        return true;
    }
    [[nodiscard]] GameObject3D& createBoxObject(
        const std::string& name,
        Vec3 position,
        Vec3 scale,
        renderer::Material3D material,
        bool isStatic = false) {
        Transform3D transform;
        transform.position = position;
        transform.scale = scale;

        GameObject3D& object = world.createObject(
            name, cubeMesh, transform, material);
        object.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
        object.body.isStatic = isStatic;
        object.body.mass = isStatic ? 0.0f : 1.0f;
        object.body.friction = 0.72f;
        object.body.restitution = 0.08f;
        if (!physics.createBody(object)) {
            std::cerr << "[Scene3D] Failed to create rigid body for " << name << ".\n";
        }
        return object;
    }

    [[nodiscard]] GameObject3D& createSphereObject(
        const std::string& name,
        Vec3 position,
        Vec3 scale,
        renderer::Material3D material,
        float mass = 1.0f,
        float radius = 0.5f) {
        Transform3D transform;
        transform.position = position;
        transform.scale = scale;

        GameObject3D& object = world.createObject(
            name, sphereMesh, transform, material);
        object.collider = Collider3D::makeSphere(radius);
        object.body.mass = mass;
        object.body.friction = 0.62f;
        object.body.restitution = 0.16f;
        if (!physics.createBody(object)) {
            std::cerr << "[Scene3D] Failed to create rigid body for " << name << ".\n";
        }
        return object;
    }

    [[nodiscard]] bool createDemoScene() {
        // Base scene setup; SandLab rendering resources remain available without a simulation backend.
        physics.removeAllBodies();
        world.clear();
        physicsAccumulator = 0.0f;

        cubeMesh = renderer.createMesh(renderer::Mesh3D::makeCube());
        planeMesh = renderer.createMesh(renderer::Mesh3D::makePlane());
        sphereMesh = renderer.createMesh(renderer::Mesh3D::makeUvSphere(16, 12));
        if (sphereMesh == 0) {
            std::cerr << "[BPS DEBUG] Marker sphere mesh unavailable; live link rendering remains enabled.\n";
        }
        if (cubeMesh == 0 || planeMesh == 0) {
            std::cerr << "[Ground] Could not upload the ground meshes.\n";
            return false;
        }

#ifndef YW_ASSET_DIR
#define YW_ASSET_DIR "Assets"
#endif
        const std::string sandAssetDirectory =
            std::string(YW_ASSET_DIR) + "/Materials/Sand";
        if (!renderer.createSandResources(sandAssetDirectory)) {
            std::cerr << "[Ground] Existing PBR sand/ground texture resources failed to load.\n";
            return false;
        }

        // Preserve the legacy SandLab scene, but source all sand state from
        // the new convex BPSNext + DEM runtime.
        if (!initializeBpsNextSand()) return false;
        rebuildSandSurface();
        updateSandDustRenderData();

        physics.setGravity({0.0f, -9.81f, 0.0f});

        // Invisible Jolt collider: 80 x 1 x 80, with its top exactly at y=0.
        Transform3D colliderTransform;
        colliderTransform.position = {0.0f, -0.5f, 0.0f};
        colliderTransform.scale = {80.0f, 1.0f, 80.0f};
        GameObject3D& groundCollider = world.createObject(
            "Ground Collider", cubeMesh, colliderTransform);
        groundCollider.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
        groundCollider.body.isStatic = true;
        groundCollider.body.friction = 0.90f;
        groundCollider.body.restitution = 0.0f;
        groundCollider.visible = false;
        if (!physics.createBody(groundCollider)) {
            std::cerr << "[Ground] Failed to create the static physics floor.\n";
            return false;
        }

        resetCamera();
        setCameraCapture(true);
        std::cout << "[Ground] Flat 80 x 80 plane at y=0.\n";
        std::cout << "[Ground] Static Jolt collider active; top surface is exactly y=0.\n";
        std::cout << "[Camera] Free-fly FPS camera enabled; crosshair HUD active.\n";
        std::cout << "[Camera] WASD move | Mouse look | Space/E up | Q/C down | Shift boost | Ctrl precision.\n";
        std::cout << "[Camera] Tab capture/release | Esc release | Wheel speed | [ ] speed fine-tune | R reset.\n";
        std::cout << "[Input] Tab captures mouse for aiming.\n";
        return true;
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            setCameraCapture(false);
            running = false;
            return;
        }
        if (event.type == platform::EventType::FocusLost) {
            setCameraCapture(false);
            return;
        }

        if (event.type == platform::EventType::KeyDown ||
            event.type == platform::EventType::KeyUp) {
            const bool pressed = event.type == platform::EventType::KeyDown;
            setMovementKey(event.key, pressed);
            if (!pressed || event.repeat) return;

            switch (event.key) {
            case platform::KeyCode::F1:
                bpsDebugEnabled = !bpsDebugEnabled;
                debugTitleAccumulator = 0.0f;
                if (bpsDebugEnabled) {
                    updateBpsDebugTitle();
                    std::cout << "[BPS DEBUG] Enabled. Live particles and branch links are rendered in the scene; counters are shown in the window title.\n";
                } else {
                    window.setTitle("Your World Engine - Ground Stage");
                    std::cout << "[BPS DEBUG] Disabled.\n";
                }
                break;
            case platform::KeyCode::Minus:
            case platform::KeyCode::Equals:
                // The sandbox budget is fixed by design; keyboard input cannot
                // raise it above the required hard limit.
                sandMaximumActiveParticles = maximumSandParticleCount;
                std::cout << "[BPS] Particle limit is fixed at "
                          << maximumSandParticleCount << ".\n";
                updateBpsDebugTitle();
                break;
            case platform::KeyCode::Escape:
                setCameraCapture(false);
                break;
            case platform::KeyCode::Tab:
                setCameraCapture(!cameraLookActive);
                break;
            case platform::KeyCode::R:
                resetCamera();
                break;
            case platform::KeyCode::LeftBracket:
                cameraMoveSpeed = std::max(2.0f, cameraMoveSpeed / 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            case platform::KeyCode::RightBracket:
                cameraMoveSpeed = std::min(200.0f, cameraMoveSpeed * 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            default:
                break;
            }
            return;
        }

        if (event.type == platform::EventType::MouseButtonDown && event.leftMouseButton) {
            (void)trySandImpact();
            return;
        }

        if (event.type == platform::EventType::MouseMotion && cameraLookActive) {
            cameraYaw += event.mouseDeltaX * cameraMouseSensitivity;
            cameraPitch -= event.mouseDeltaY * cameraMouseSensitivity;
            cameraYaw = std::remainder(cameraYaw, 6.28318530718f);
            updateCamera();
            return;
        }

        if (event.type == platform::EventType::MouseWheel) {
            cameraMoveSpeed = std::clamp(
                cameraMoveSpeed * std::exp(event.wheelY * 0.12f), 2.0f, 200.0f);
            std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
        }
    }

    void update(float deltaTime) {
        const float safeDelta = std::clamp(deltaTime, 0.0f, 0.05f);
        skyTimeSeconds += safeDelta;
        updateCameraMovement(safeDelta);
        if (bpsDebugEnabled) {
            debugTitleAccumulator += safeDelta;
            if (debugTitleAccumulator >= 0.50f) {
                debugTitleAccumulator = 0.0f;
                updateBpsDebugTitle();
            }
        }
        if (simulationPaused) return;

        sandPhysicsAccumulator += safeDelta;
        std::uint32_t sandSubsteps = 0U;
        sandGranularFlowRemainingSeconds = std::max(
            0.0f, sandGranularFlowRemainingSeconds - safeDelta);
        while (sandPhysicsAccumulator >= sandFixedPhysicsStep && sandSubsteps < 6U) {
            // Diffuse momentum across linked neighbors before DEM integration.
            applySandNetworkCollectiveResponse(sandFixedPhysicsStep);
            const ::yw::physics::bpsnext::BPSDemBridgeStepResult step =
                sandBridge.step(sandParticles, sandFixedPhysicsStep);
            sandLastStepDiagnostics = step.simulation;
            if (!step.valid) {
                std::cerr << "[BPSNext] DEM step failed; bridge error="
                          << static_cast<int>(step.error)
                          << " | CCD reason="
                          << static_cast<int>(step.simulation.ccdFailureReason)
                          << "\n";
                simulationPaused = true;
                break;
            }
            sandPhysicsAccumulator -= sandFixedPhysicsStep;
            ++sandSubsteps;
        }
        if (sandSubsteps == 6U) {
            sandPhysicsAccumulator = std::min(
                sandPhysicsAccumulator, sandFixedPhysicsStep);
        }

        updateSandSupportLifecycle(safeDelta);

        sandSurfaceRebuildAccumulator += safeDelta;
        if (sandSurfaceRebuildAccumulator >= 0.10f) {
            // Rebuild only when probes or the local avalanche actually changed
            // the field. Keep DEM collision frozen during motion: recreating
            // hundreds of convex terrain bodies every 100 ms caused large
            // frame-time spikes and made probes chase a moving collider.
            if (sandSurfaceNeedsRebuild || sandGranularFlowRemainingSeconds > 0.0f) {
                rebuildSandSurface();
                sandSurfaceNeedsRebuild = false;
                updateSandDustRenderData();
            }
            sandSurfaceRebuildAccumulator = 0.0f;
        }

        physicsAccumulator += safeDelta;

        // Fixed-step Jolt updates prevent frame-rate-dependent contact instability.
        int substeps = 0;
        while (physicsAccumulator >= fixedPhysicsStep && substeps < 4) {
            physics.step(world, fixedPhysicsStep, 1);
            physicsAccumulator -= fixedPhysicsStep;
            ++substeps;
        }
        if (substeps == 4) {
            physicsAccumulator = std::min(physicsAccumulator, fixedPhysicsStep);
        }
    }

    void renderWorld() {
        if (planeMesh == 0) return;

        // Draw the procedural atmosphere first, then the existing textured PBR ground.
        // Both use the same fixed sun direction for consistent illumination.
        renderer.drawSky(skyTimeSeconds, sceneSunDirection);
        renderer.drawSandGround();
        renderer.drawSandSurface();

        // F1 overlays the live BPS DEM proxies and their actual network links.
        // These are diagnostic markers, not the visible sand mass.
        if (bpsDebugEnabled) {
            renderer::Material3D nodeMaterial;
            nodeMaterial.baseColor = {1.0f, 0.48f, 0.08f};
            nodeMaterial.roughness = 0.82f;
            renderer::Material3D linkMaterial;
            linkMaterial.baseColor = {0.08f, 0.86f, 1.0f};
            linkMaterial.roughness = 0.72f;

            const auto& network = sandParticles.network();
            for (const std::uint64_t id : network.particleIds()) {
                const auto* particle = network.findParticle(id);
                if (particle == nullptr) continue;
                for (const std::uint64_t neighborId : particle->neighborIds) {
                    if (neighborId <= id) continue;
                    const auto* bodyA = sandBridge.findBody(id);
                    const auto* bodyB = sandBridge.findBody(neighborId);
                    if (bodyA == nullptr || bodyB == nullptr) continue;
                    const Vec3 offset = bodyB->motion.position - bodyA->motion.position;
                    const float length = offset.length();
                    if (!std::isfinite(length) || length <= 1.0e-4f) continue;
                    const Vec3 direction = offset / length;
                    Transform3D link;
                    link.position = (bodyA->motion.position + bodyB->motion.position) * 0.5f;
                    link.rotation = {
                        std::atan2(std::sqrt(direction.x * direction.x + direction.z * direction.z), direction.y),
                        std::atan2(direction.x, direction.z),
                        0.0f
                    };
                    link.scale = {0.018f, length, 0.018f};
                    renderer.drawMesh(cubeMesh, link, linkMaterial);
                }
            }

            if (sphereMesh != 0) {
                for (const auto& [id, node] : sandSupportNodes) {
                    const auto* body = sandBridge.findBody(id);
                    if (body == nullptr) continue;
                    Transform3D marker;
                    marker.position = body->motion.position;
                    const float diameter = node.isAnchor ? 0.14f : 0.09f;
                    marker.scale = {diameter, diameter, diameter};
                    renderer.drawMesh(sphereMesh, marker, nodeMaterial);
                }
            }
        }
        renderer.drawDustParticles();

        // Render ordinary world objects above the ground. The invisible collider
        // is deliberately excluded; it exists only for physical contact.
        for (const GameObject3D& object : world.objects()) {
            if (!object.visible || object.mesh == 0) continue;
            renderer.drawMesh(object.mesh, object.transform, object.material);
        }

        // Screen-locked four-segment crosshair, rendered through the HUD pipeline
        // so world depth never hides it.
        if (cameraLookActive && cubeMesh != 0) {
            const Vec3 forward = cameraForward();
            const Vec3 right = cameraRight();
            const Vec3 up = cross(right, forward).normalized();
            constexpr float reticleDistance = 1.5f;
            const Vec3 center = camera.position + forward * reticleDistance;
            const Vec3 reticleRotation{cameraPitch, -cameraYaw, 0.0f};

            int viewportWidth = 0;
            int viewportHeight = 0;
            window.getSize(viewportWidth, viewportHeight);
            if (viewportHeight > 0) {
                const float worldPerPixel =
                    (2.0f * reticleDistance * std::tan(camera.verticalFovRadians * 0.5f)) /
                    static_cast<float>(viewportHeight);

                const auto drawReticleSet = [&](float armPixels, float gapPixels,
                    float thicknessPixels, float depthPixels,
                    const renderer::Material3D& material) {
                    const float arm = armPixels * worldPerPixel;
                    const float gap = gapPixels * worldPerPixel;
                    const float thickness = thicknessPixels * worldPerPixel;
                    const float offset = gap * 0.5f + arm * 0.5f;
                    const float depth = depthPixels * worldPerPixel;

                    const auto drawBar = [&](const Vec3& position, bool horizontal) {
                        Transform3D bar;
                        bar.position = position;
                        bar.rotation = reticleRotation;
                        bar.scale = horizontal
                            ? Vec3{arm, thickness, depth}
                            : Vec3{thickness, arm, depth};
                        renderer.drawMeshOverlay(cubeMesh, bar, material);
                    };

                    drawBar(center + right * offset, true);
                    drawBar(center - right * offset, true);
                    drawBar(center + up * offset, false);
                    drawBar(center - up * offset, false);
                };

                renderer::Material3D outline;
                outline.baseColor = {0.015f, 0.018f, 0.022f};
                outline.roughness = 1.0f;
                renderer::Material3D core;
                core.baseColor = {0.96f, 0.97f, 1.0f};
                core.roughness = 1.0f;

                drawReticleSet(10.0f, 4.0f, 3.2f, 2.4f, outline);
                drawReticleSet(7.0f, 5.0f, 1.25f, 1.1f, core);
            }
        }
    }
    int runLoop(Application* application) {
        if (!initialized) {
            std::cerr << "[Core] Cannot run: engine is not initialized.\n";
            return 1;
        }

        if (application != nullptr) application->onStart();
        running = true;
        auto previousTime = Clock::now();

        while (running) {
            const auto frameStart = Clock::now();
            const auto now = frameStart;
            const float deltaTime = std::clamp(
                std::chrono::duration<float>(now - previousTime).count(), 0.0f, 0.1f);
            previousTime = now;

            platform::WindowEvent event;
            while (window.pollEvent(event)) handleEvent(event);
            if (!running) break;
            if (application != nullptr) application->onUpdate(deltaTime);
            else update(deltaTime);
            renderer.beginFrame({16, 21, 30, 255});
            renderer.setCamera(camera);
            if (application != nullptr) application->onRender(renderer);
            else renderWorld();
            renderer.endFrame();

            const auto frameWork = Clock::now() - frameStart;
            const auto frameBudget = std::chrono::duration<double>(targetFrameSeconds);
            if (!renderer.isVSyncEnabled() && frameWork < frameBudget) {
                std::this_thread::sleep_for(frameBudget - frameWork);
            }
        }

        if (application != nullptr) application->onShutdown();
        std::cout << "[Core] 3D render loop stopped.\n";
        return 0;
    }
};

Engine::Engine()
    : impl_(std::make_unique<Impl>()) {
}

Engine::~Engine() {
    shutdown();
}

bool Engine::initialize() {
    if (impl_->initialized) return true;

    std::cout << "================================================\n";
    std::cout << "          YOUR WORLD ENGINE - GROUND STAGE      \n";
    std::cout << "================================================\n";
    std::cout << "[Core] Initializing Vulkan renderer and ground physics...\n";

    if (!impl_->window.create(
        "Your World Engine - Ground Stage", windowWidth, windowHeight, true)) {
        std::cerr << "[Core] Vulkan-capable window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] Vulkan renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }
    if (!impl_->physics.initialize(8192, 1)) {
        std::cerr << "[Core] Jolt 3D physics initialization failed.\n";
        impl_->renderer.destroy();
        impl_->window.destroy();
        return false;
    }
    if (!impl_->createDemoScene()) {
        std::cerr << "[Core] 3D demo scene initialization failed.\n";
        impl_->physics.shutdown();
        impl_->renderer.destroy();
        impl_->window.destroy();
        return false;
    }
    impl_->initialized = true;
    std::cout << "[Core] 3D engine initialized successfully.\n";
    std::cout << "[Renderer] Vulkan via SDL GPU, SPIR-V shaders, GPU meshes and depth target.\n";
    std::cout << "[Physics] Jolt 5.7.0: 3D broadphase, rigid-body contacts, friction and gravity.\n";
    std::cout << "[Scene] Continuous sand field + adaptive BPS support network.\n";
    std::cout << "[Input] LMB: localized sand impact + adaptive BPS branching | Free-fly camera: WASD + mouse.\n";
    std::cout << "[Physics] Jolt ground contact is stepped at a fixed 60 Hz.\n";
    std::cout << "[Legacy] 2D renderer, Box2D and 2D material solver remain isolated for compatibility.\n";
    return true;
}

int Engine::run() {
    return impl_ != nullptr ? impl_->runLoop(nullptr) : 1;
}

int Engine::run(Application& application) {
    return impl_ != nullptr ? impl_->runLoop(&application) : 1;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->physics.shutdown();
    impl_->renderer.destroy();
    impl_->window.destroy();
    if (impl_->initialized) {
        std::cout << "[Core] 3D engine shutdown complete.\n";
    }
    impl_->initialized = false;
}

} // namespace yw
