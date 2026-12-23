#include "YourWorldApplication.hpp"
#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <unordered_map>
#include <vector>

#include "YourWorld/Core/Application.hpp"

#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/Physics/BPS/BPSProbeSystem.hpp"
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

class YourWorldApplication::Impl final {
public:
    ApplicationContext& context;
    renderer::Renderer3D& renderer;

    explicit Impl(ApplicationContext& appContext)
        : context(appContext), renderer(appContext.renderer()) {}

    PhysicsWorld3D physics;
    ::yw::physics::bps::BPSProbeSystem sandBps;
    ::yw::physics::bpsnext::BPSDemBridge sandBridge{makeSandBridgeSettings()};
    ::yw::physics::bpsnext::BPSSandWorld sandArena;
    std::uint64_t nextSandProbeId = 1U;
    std::vector<float> sandCommittedHeightField;
    std::vector<float> sandWorkingHeightField;
    float sandSupportDetailCooldown = 0.0f;
    bool sandCollisionRefinementActive = false;
    Vec3 sandCollisionPatchCenter{};
    float debugTitleAccumulator = 0.0f;
    bool bpsDebugEnabled = false;
    Vec3 sandGranularFlowCenter{};
    float sandGranularFlowRadius = 0.0f;
    bool sandGranularUnsettled = false;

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
    bool touchActive = false;
    float lastTouchX = 0.0f;
    float lastTouchY = 0.0f;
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
        context.getWindowSize(width, height);
        if (width > 0 && height > 0) {
            camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        }
    }

    void setCameraCapture(bool enabled) noexcept {
        cameraLookActive = enabled;
        context.setRelativeMouseMode(enabled);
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
        const auto stats = sandBps.inspect();
        std::ostringstream title;
        title << "BPS GUIDE NETWORK"
              << " | Probes " << stats.activeProbeCount
              << " | Anchors " << stats.anchorCount
              << " | Branches " << stats.branchCount
              << " | Links " << stats.undirectedLinkCount
              << " | Activity " << stats.maximumActivity
              << " | Stable " << stats.stableSeconds << "s";
        context.setWindowTitle(title.str());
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

    void setMovementKey(KeyCode key, bool pressed) noexcept {
        switch (key) {
        case KeyCode::W: moveForward = pressed; break;
        case KeyCode::S: moveBackward = pressed; break;
        case KeyCode::A: moveLeft = pressed; break;
        case KeyCode::D: moveRight = pressed; break;
        case KeyCode::E:
        case KeyCode::Space: moveUp = pressed; break;
        case KeyCode::Q:
        case KeyCode::C: moveDown = pressed; break;
        case KeyCode::Shift: moveFast = pressed; break;
        case KeyCode::Control: moveSlow = pressed; break;
        default: break;
        }
    }

    [[nodiscard]] Vec3 screenRay(float mouseX, float mouseY) const noexcept {
        int width = 0;
        int height = 0;
        context.getWindowSize(width, height);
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

    [[nodiscard]] bool initializeSandAndBps() {
        using namespace ::yw::physics::bpsnext;
        (void)sandArena.clear(sandBridge);
        sandBridge.clear();
        sandBps.clear();
        sandSurfaceColliderIds.clear();
        sandSurfaceColliderGeneration = 0U;
        sandCommittedHeightField.clear();
        sandWorkingHeightField.clear();
        sandSupportDetailCooldown = 0.0f;
        sandCollisionRefinementActive = false;
        sandCollisionPatchCenter = {};
        sandGranularFlowCenter = {};
        sandGranularFlowRadius = 0.0f;
        sandGranularUnsettled = false;
        debugTitleAccumulator = 0.0f;
        nextSandProbeId = 1U;

        constexpr float moundHeight = 3.00f;
        constexpr float moundSigma = 2.90f;
        const std::size_t sampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        sandCommittedHeightField.assign(sampleCount, 0.0f);
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        // Sand owns its continuous geometry and volume. BPS only samples
        // structural changes; its guides never create material or collision bodies.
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
            std::cerr << "[Sand] Static arena construction failed.\n";
            return false;
        }
        if (!addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) {
            std::cerr << "[BPS] Could not initialize 4-10 sparse guide anchors.\n";
            return false;
        }
        if (!rebuildSandSurface() || !updateSandSurfaceCollision()) {
            std::cerr << "[Sand] Initial continuous-surface collision build failed.\n";
            return false;
        }
        updateSandDustRenderData();
        std::cout << "[Sand] Independent continuous mound initialized"
                  << " | height=" << moundHeight << " m\n";
        const auto stats = sandBps.inspect();
        std::cout << "[BPS] Non-physical guide network"
                  << " | anchors=" << stats.anchorCount
                  << " | active probes=" << stats.activeProbeCount
                  << " | branch budget="
                  << sandBps.settings().maximumActiveProbes - stats.anchorCount
                  << " | static DEM arena bodies=" << sandArena.obstacleCount()
                  << "\n";
        return stats.valid;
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
    [[nodiscard]] bool relaxGranularHeightField(
        std::vector<float>& field, const Vec3& center,
        float radiusMeters, int iterations) const {
        const std::size_t expected = static_cast<std::size_t>(
            sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        if (field.size() != expected || radiusMeters <= 0.0f || iterations <= 0) return false;

        // Loose dry sand is allowed to slump until local slopes reach 25 degrees.
        // Static friction holds below this threshold; gravity drives downslope
        // transfer only where the local surface exceeds it.
        constexpr float reposeSlope = 0.46630766f; // tan(25 degrees)
        constexpr float transferRate = 0.46f;
        constexpr float maximumTransferPerEdge = 0.012f;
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
        const auto insideRadius = [&](int x, int z) {
            const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            const float dx = worldX - center.x;
            const float dz = worldZ - center.z;
            return dx * dx + dz * dz <= radiusSquared;
        };
        std::vector<float> delta(field.size(), 0.0f);

        const auto transferPair = [&](std::size_t first, std::size_t second,
            float distance) {
            const float currentFirst = field[first] + delta[first];
            const float currentSecond = field[second] + delta[second];
            const float difference = currentFirst - currentSecond;
            const float excess = std::abs(difference) - reposeSlope * distance;
            if (excess <= 0.0f) return;
            const std::size_t source = difference > 0.0f ? first : second;
            const std::size_t destination = difference > 0.0f ? second : first;
            const float available = std::max(
                0.0f, source == first ? currentFirst : currentSecond);
            const float amount = std::min({
                excess * transferRate,
                maximumTransferPerEdge,
                available * 0.20f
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
                    if (x + 1 <= maxX && insideRadius(x + 1, z)) {
                        transferPair(index, index + 1U, stepX);
                    }
                    if (z + 1 <= maxZ && insideRadius(x, z + 1)) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX), stepZ);
                    }
                    if (x + 1 <= maxX && z + 1 <= maxZ &&
                        insideRadius(x + 1, z + 1)) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX + 1),
                            std::sqrt(stepX * stepX + stepZ * stepZ));
                    }
                    if (x > minX && z + 1 <= maxZ &&
                        insideRadius(x - 1, z + 1)) {
                        transferPair(index, index + static_cast<std::size_t>(
                            sandSurfaceGridSizeX - 1),
                            std::sqrt(stepX * stepX + stepZ * stepZ));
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
        float maximumRemainingExcess = 0.0f;
        const auto inspectSlope = [&](std::size_t first, std::size_t second,
            float distance) {
            maximumRemainingExcess = std::max(
                maximumRemainingExcess,
                std::abs(field[first] - field[second]) - reposeSlope * distance);
        };
        for (int z = minZ; z <= maxZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            for (int x = minX; x <= maxX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                const float dx = worldX - center.x;
                const float dz = worldZ - center.z;
                if (dx * dx + dz * dz > radiusSquared) continue;
                const std::size_t index = static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x);
                if (x + 1 <= maxX && insideRadius(x + 1, z))
                    inspectSlope(index, index + 1U, stepX);
                if (z + 1 <= maxZ && insideRadius(x, z + 1))
                    inspectSlope(index, index + static_cast<std::size_t>(
                        sandSurfaceGridSizeX), stepZ);
                if (x + 1 <= maxX && z + 1 <= maxZ &&
                    insideRadius(x + 1, z + 1))
                    inspectSlope(index, index + static_cast<std::size_t>(
                        sandSurfaceGridSizeX + 1),
                        std::sqrt(stepX * stepX + stepZ * stepZ));
                if (x > minX && z + 1 <= maxZ &&
                    insideRadius(x - 1, z + 1))
                    inspectSlope(index, index + static_cast<std::size_t>(
                        sandSurfaceGridSizeX - 1),
                        std::sqrt(stepX * stepX + stepZ * stepZ));
            }
        }
        return maximumRemainingExcess > 0.0015f;
    }

    // An impact excavates a shallow bowl and deposits the displaced material
    // in a surrounding rim. The discrete height sum is conserved by normalizing
    // the rim weights, then the repose solver lets the rim slump naturally.
    void applyGranularImpactCrater(const Vec3& hitPoint, float impulseNs) {
        if (sandCommittedHeightField.size() != static_cast<std::size_t>(
                sandSurfaceGridSizeX * sandSurfaceGridSizeZ)) return;

        const std::vector<float> originalField = sandCommittedHeightField;
        const float strength = std::clamp(impulseNs / 1.0f, 0.35f, 1.4f);
        const float craterRadius = 0.68f + 0.10f * strength;
        const float craterDepth = 0.055f + 0.040f * strength;
        const float sigma = craterRadius * 0.72f;
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const int minX = std::clamp(static_cast<int>(std::floor(
            (hitPoint.x - craterRadius * 3.2f - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int maxX = std::clamp(static_cast<int>(std::ceil(
            (hitPoint.x + craterRadius * 3.2f - sandSurfaceMinX) / stepX)),
            0, sandSurfaceGridSizeX - 1);
        const int minZ = std::clamp(static_cast<int>(std::floor(
            (hitPoint.z - craterRadius * 3.2f - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);
        const int maxZ = std::clamp(static_cast<int>(std::ceil(
            (hitPoint.z + craterRadius * 3.2f - sandSurfaceMinZ) / stepZ)),
            0, sandSurfaceGridSizeZ - 1);

        std::vector<float> rimWeights(sandCommittedHeightField.size(), 0.0f);
        double removedHeightSum = 0.0;
        double rimWeightSum = 0.0;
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
                        (craterRadius - distance) / (0.18f * craterRadius),
                        0.0f, 1.0f);
                    const float edgeFade = edgeT * edgeT * (3.0f - 2.0f * edgeT);
                    const float removal = std::min(
                        sandCommittedHeightField[index],
                        craterDepth * kernel * edgeFade);
                    sandCommittedHeightField[index] -= removal;
                    removedHeightSum += removal;
                } else if (distance <= craterRadius * 3.2f) {
                    const float ringDistance =
                        (distance - craterRadius * 1.65f) / (craterRadius * 0.88f);
                    const float edgeT = std::clamp(
                        (distance - craterRadius) / (0.50f * craterRadius),
                        0.0f, 1.0f);
                    const float edgeFade = edgeT * edgeT * (3.0f - 2.0f * edgeT);
                    const float weight = edgeFade *
                        std::exp(-0.5f * ringDistance * ringDistance);
                    rimWeights[index] = weight;
                    rimWeightSum += weight;
                }
            }
        }

        // If the deposit support is degenerate (for example, an impact at the
        // boundary), roll back the excavation rather than losing represented sand.
        if (removedHeightSum > 0.0 && rimWeightSum > 1.0e-8) {
            const float depositScale = static_cast<float>(
                removedHeightSum / rimWeightSum);
            for (int z = minZ; z <= maxZ; ++z) {
                for (int x = minX; x <= maxX; ++x) {
                    const std::size_t index = static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x);
                    sandCommittedHeightField[index] += rimWeights[index] * depositScale;
                }
            }
        } else if (removedHeightSum > 0.0) {
            sandCommittedHeightField = originalField;
        }

        sandGranularFlowCenter = hitPoint;
        // The entire disturbed neighborhood is solved repeatedly until its
        // measured slope excess reaches the angle-of-repose tolerance.
        sandGranularFlowRadius = std::max(4.0f, craterRadius * 5.5f);
        sandGranularUnsettled = relaxGranularHeightField(
            sandCommittedHeightField, hitPoint, sandGranularFlowRadius, 24);
        sandSurfaceNeedsRebuild = sandGranularUnsettled;
        sandWorkingHeightField = sandCommittedHeightField;
    }

    [[nodiscard]] bool addSandSupportNodes(
        const Vec3& center, std::size_t requestedCount, const Vec3& preferredAxis) {
        using ::yw::physics::bps::BPSProbeSeed;
        const bool creatingAnchors = sandBps.probes().empty();
        if (requestedCount == 0U ||
            (creatingAnchors &&
                (requestedCount < minimumSandSupportParticleCount ||
                 requestedCount > maximumSandBaseParticleCount)) ||
            requestedCount > sandBps.settings().maximumActiveProbes -
                std::min(sandBps.settings().maximumActiveProbes,
                         sandBps.inspect().activeProbeCount) ||
            sandCommittedHeightField.empty() ||
            !std::isfinite(center.x) || !std::isfinite(center.y) ||
            !std::isfinite(center.z)) {
            return false;
        }

        Vec3 axis{preferredAxis.x, 0.0f, preferredAxis.z};
        if (axis.lengthSquared() <= 1.0e-8f) axis = {1.0f, 0.0f, 0.0f};
        axis = axis.normalized();
        Vec3 side = cross({0.0f, 1.0f, 0.0f}, axis).normalized();
        if (side.lengthSquared() <= 1.0e-8f) side = {0.0f, 0.0f, 1.0f};

        std::vector<Vec3> positions;
        positions.reserve(requestedCount);
        if (creatingAnchors) {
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
            for (std::size_t i = 0U; i < requestedCount; ++i) {
                positions.push_back(centroid +
                    axis * (anchorPattern[i][0] * footprintRadius) +
                    side * (anchorPattern[i][1] * footprintRadius));
            }
        } else {
            // New guides are concentrated at the disturbed region and never
            // split, instantiate, or add physical sand.
            constexpr float goldenAngle = 2.39996323f;
            constexpr float innerRadius = 0.16f;
            constexpr float outerRadius = 1.20f;
            for (std::size_t i = 0U; i < requestedCount; ++i) {
                const float t = (static_cast<float>(i) + 0.5f) /
                    static_cast<float>(requestedCount);
                const float radius = innerRadius +
                    (outerRadius - innerRadius) * std::sqrt(t);
                const float angle = goldenAngle *
                    static_cast<float>(sandBps.branchCount() + i);
                positions.push_back(center +
                    axis * (radius * std::cos(angle)) +
                    side * (radius * std::sin(angle)));
            }
        }

        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        std::vector<BPSProbeSeed> seeds;
        seeds.reserve(requestedCount);
        for (const Vec3& guidePosition : positions) {
            const float x = std::clamp(
                guidePosition.x, sandSurfaceMinX, sandSurfaceMaxX);
            const float z = std::clamp(
                guidePosition.z, sandSurfaceMinZ, sandSurfaceMaxZ);
            const Vec3 position{
                x,
                sampleSandHeight(sandWorkingHeightField.empty()
                    ? sandCommittedHeightField : sandWorkingHeightField, x, z),
                z
            };
            seeds.push_back({
                nextSandProbeId++,
                position,
                creatingAnchors,
                creatingAnchors ? 0.55f : 0.24f
            });
        }

        if (creatingAnchors) {
            if (!sandBps.initializeAnchors(seeds)) {
                std::cerr << "[BPS] Anchor network initialization rejected.\n";
                return false;
            }
        } else if (!sandBps.addBranchProbes(seeds)) {
            std::cerr << "[BPS] Local guide branching rejected.\n";
            return false;
        }

        sandSupportDetailCooldown = 0.30f;
        return sandBps.inspect().valid;
    }

    void syncBpsGuidesToMaterialSurface() {
        if (sandBps.probes().empty()) return;
        const std::vector<float>& field = sandWorkingHeightField.empty()
            ? sandCommittedHeightField : sandWorkingHeightField;
        if (field.empty()) return;

        std::vector<::yw::physics::bps::BPSProbePositionUpdate> updates;
        updates.reserve(sandBps.probes().size());
        for (const auto& probe : sandBps.probes()) {
            const float x = std::clamp(
                probe.position.x, sandSurfaceMinX, sandSurfaceMaxX);
            const float z = std::clamp(
                probe.position.z, sandSurfaceMinZ, sandSurfaceMaxZ);
            const float surfaceY = sampleSandHeight(field, x, z);
            if (std::abs(surfaceY - probe.position.y) > 1.0e-4f) {
                updates.push_back({
                    probe.id, Vec3{x, surfaceY, z}
                });
            }
        }
        if (!updates.empty() &&
            !sandBps.updateObservedPositions(updates)) {
            std::cerr << "[BPS] Batched material-to-guide synchronization failed.\n";
        }
    }

    void updateSandSupportLifecycle(float deltaTime) {
        if (sandBps.probes().empty()) return;
        const float safeDelta = std::clamp(deltaTime, 0.0f, 0.25f);
        if (safeDelta <= 0.0f) return;
        syncBpsGuidesToMaterialSurface();
        sandSupportDetailCooldown = std::max(
            0.0f, sandSupportDetailCooldown - safeDelta);

        // Physical settling is decided by the material solver, not by BPS
        // probe movement or a wall-clock timeout. BPS waits for both the
        // material and its own guide activity to remain stable.
        const bool pruned = sandBps.update(
            safeDelta, !sandGranularUnsettled);
        if (pruned) {
            sandCollisionRefinementActive = false;
            sandSupportDetailCooldown = 0.0f;
            sandWorkingHeightField = sandCommittedHeightField;
            sandSurfaceNeedsRebuild = true;
            std::cout << "[BPS] Settled | temporary probes pruned"
                      << " | retained anchors=" << sandBps.anchorCount()
                      << " | sand volume/surface ownership unchanged\n";
            return;
        }

        // Branch locally from the strongest observed guide. Explicit impact
        // observations and material-surface displacement both feed this path;
        // one active region must not allocate probes across the whole mound.
        const std::size_t branchCount = sandBps.branchCount();
        const std::size_t branchBudget =
            sandBps.settings().maximumActiveProbes -
            sandBps.anchorCount();
        const auto hottest = std::max_element(
            sandBps.probes().begin(), sandBps.probes().end(),
            [](const auto& lhs, const auto& rhs) {
                return lhs.activity < rhs.activity;
            });
        constexpr float branchingActivityThreshold = 0.12f;
        if (hottest != sandBps.probes().end() &&
            hottest->activity >= branchingActivityThreshold &&
            branchCount < branchBudget &&
            sandSupportDetailCooldown <= 0.0f) {
            Vec3 centroid{};
            std::size_t count = 0U;
            for (const auto& probe : sandBps.probes()) {
                if (!probe.anchor) continue;
                centroid += probe.position;
                ++count;
            }
            if (count > 0U) centroid *= 1.0f / static_cast<float>(count);
            Vec3 axis{
                hottest->position.x - centroid.x,
                0.0f,
                hottest->position.z - centroid.z
            };
            if (axis.lengthSquared() <= 1.0e-8f) axis = {1.0f, 0.0f, 0.0f};
            const std::size_t addCount = std::min<std::size_t>(
                4U, branchBudget - branchCount);
            const Vec3 hotspotPosition = hottest->position;
            const float hotspotActivity = hottest->activity;
            if (addSandSupportNodes(hotspotPosition, addCount, axis)) {
                std::cout << "[BPS] Adaptive local branching"
                          << " | branch count=" << sandBps.branchCount()
                          << " | local activity=" << hotspotActivity
                          << "\n";
            }
        }
    }

    [[nodiscard]] bool rebuildSandSurface() {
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
        // BPS probes are diagnostic/support nodes, not sand mass. Their contact
        // jitter or rebound must never lift the visible heightfield. Deformation
        // comes only from conservative impact transfer and granular relaxation.
        // Do not blur the whole deformation like a viscous fluid. Let only
        // over-steep cells move downslope through a conservative repose solver.
        // Commit ONLY the solver's material-transfer delta to the persistent
        // field. Without this, every rebuild restarted from the same committed
        // surface and the avalanche could never accumulate over time.
        if (sandGranularUnsettled && sandGranularFlowRadius > 0.0f) {
            const std::vector<float> beforeAvalanche = heights;
            const bool stillUnsettled = relaxGranularHeightField(
                heights, sandGranularFlowCenter, sandGranularFlowRadius, 16);
            for (std::size_t i = 0; i < heights.size(); ++i) {
                const float transferredHeight = heights[i] - beforeAvalanche[i];
                if (std::abs(transferredHeight) <= 1.0e-8f) continue;
                sandCommittedHeightField[i] = std::max(
                    groundY, sandCommittedHeightField[i] + transferredHeight);
            }
            sandGranularUnsettled = stillUnsettled;
            if (stillUnsettled) sandSurfaceNeedsRebuild = true;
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
            std::cerr << "[Sand] Continuous aggregate surface upload failed.\n";
            return false;
        }
        return true;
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
        const auto discardNewColliders = [&]() {
            for (const std::uint64_t id : newColliderIds) {
                if (!sandBridge.removeStaticBody(id) &&
                    sandBridge.findBody(id) != nullptr) {
                    // A failed rollback must not orphan a live static body.
                    sandSurfaceColliderIds.push_back(id);
                }
            }
        };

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
                    discardNewColliders();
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
                        discardNewColliders();
                        return false;
                    }
                }
            }
        }

        // New collision geometry is complete before retirement begins. If
        // an old body cannot be removed, keep its ID alongside the new full
        // surface set rather than deleting the replacement and leaving a
        // partially-collided heightfield. The caller pauses on that error.
        std::vector<std::uint64_t> retainedOldIds;
        retainedOldIds.reserve(sandSurfaceColliderIds.size());
        bool retirementFailed = false;
        for (const std::uint64_t oldId : sandSurfaceColliderIds) {
            if (!sandBridge.removeStaticBody(oldId) &&
                sandBridge.findBody(oldId) != nullptr) {
                retainedOldIds.push_back(oldId);
                retirementFailed = true;
            }
        }
        sandSurfaceColliderIds = std::move(newColliderIds);
        sandSurfaceColliderIds.insert(
            sandSurfaceColliderIds.end(),
            retainedOldIds.begin(), retainedOldIds.end());
        return !retirementFailed && !sandSurfaceColliderIds.empty();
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

        const bool originInsideDomain =
            origin.x >= sandSurfaceMinX && origin.x <= sandSurfaceMaxX &&
            origin.z >= sandSurfaceMinZ && origin.z <= sandSurfaceMaxZ;
        if (originInsideDomain &&
            origin.y <= sampleSandHeight(field, origin.x, origin.z) + 1.0e-4f) {
            // A ray beginning inside the solid is not a valid incoming surface hit.
            return false;
        }

        const auto insideDomain = [](const Vec3& point) {
            return point.x >= sandSurfaceMinX && point.x <= sandSurfaceMaxX &&
                point.z >= sandSurfaceMinZ && point.z <= sandSurfaceMaxZ;
        };

        constexpr float marchStep = 0.035f;
        constexpr float maximumDistance = 100.0f;
        float previousDistance = 0.0f;
        for (float distance = marchStep;
             distance <= maximumDistance; distance += marchStep) {
            const Vec3 point = origin + direction * distance;
            if (!insideDomain(point)) {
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
                    if (!insideDomain(candidate)) {
                        low = middle;
                        continue;
                    }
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
        using namespace ::yw::physics::bps;
        int viewportWidth = 0;
        int viewportHeight = 0;
        context.getWindowSize(viewportWidth, viewportHeight);
        if (viewportWidth <= 0 || viewportHeight <= 0) return false;
        const Vec3 direction = screenRay(
            static_cast<float>(viewportWidth) * 0.5f,
            static_cast<float>(viewportHeight) * 0.5f);
        Vec3 hitPoint{};
        if (!findSandSurfaceHit(camera.position, direction, hitPoint)) return false;
        if (sandBps.probes().empty() &&
            !addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) {
            return false;
        }

        // Snapshot all persistent state so a failed renderer/DEM update cannot
        // leave material geometry and collision geometry describing different
        // versions of the same mound.
        const std::vector<float> previousCommitted = sandCommittedHeightField;
        const std::vector<float> previousWorking = sandWorkingHeightField;
        const Vec3 previousFlowCenter = sandGranularFlowCenter;
        const float previousFlowRadius = sandGranularFlowRadius;
        const bool previousUnsettled = sandGranularUnsettled;
        const bool previousRefinementActive = sandCollisionRefinementActive;
        const Vec3 previousPatchCenter = sandCollisionPatchCenter;
        const bool previousSurfaceNeedsRebuild = sandSurfaceNeedsRebuild;
        const float previousRebuildAccumulator = sandSurfaceRebuildAccumulator;

        const auto rollbackImpact = [&]() {
            sandCommittedHeightField = previousCommitted;
            sandWorkingHeightField = previousCommitted;
            sandGranularFlowCenter = previousFlowCenter;
            sandGranularFlowRadius = previousFlowRadius;
            sandGranularUnsettled = false;
            sandCollisionRefinementActive = previousRefinementActive;
            sandCollisionPatchCenter = previousPatchCenter;
            sandSurfaceNeedsRebuild = previousSurfaceNeedsRebuild;
            sandSurfaceRebuildAccumulator = previousRebuildAccumulator;

            const bool surfaceRestored = rebuildSandSurface();
            sandWorkingHeightField = previousWorking;
            sandGranularUnsettled = previousUnsettled;
            sandSurfaceNeedsRebuild = previousSurfaceNeedsRebuild;
            const bool collisionRestored = updateSandSurfaceCollision();
            if (!surfaceRestored || !collisionRestored) {
                std::cerr << "[Sand] Impact rollback could not fully restore the previous surface/collision set; pausing.\n";
                simulationPaused = true;
            }
        };

        // BPS records only a valid observation; it is deliberately delayed
        // until the independent material and collision updates have succeeded.
        applyGranularImpactCrater(hitPoint, 1.15f);
        sandWorkingHeightField = sandCommittedHeightField;
        sandCollisionPatchCenter = hitPoint;
        sandCollisionRefinementActive = true;
        if (!rebuildSandSurface()) {
            rollbackImpact();
            return false;
        }
        sandSurfaceNeedsRebuild = sandGranularUnsettled;
        if (!updateSandSurfaceCollision()) {
            rollbackImpact();
            return false;
        }

        const BPSProbeImpact observation{
            hitPoint, 1.15f, 0.30f, 1.80f, 3U, direction
        };
        if (!sandBps.observeImpact(observation)) {
            rollbackImpact();
            std::cerr << "[BPS] Impact observation was rejected; material transaction rolled back.\n";
            return false;
        }

        // A sufficiently strong local impact immediately allocates a small
        // guide patch at the hit location. The same normalized observation is
        // replayed after allocation so the new guides receive the event too;
        // max/saturated activity prevents double-counting the impulse.
        const std::size_t branchCount = sandBps.branchCount();
        const std::size_t branchBudget =
            sandBps.settings().maximumActiveProbes -
            sandBps.anchorCount();
        const float branchingImpulseThreshold =
            0.12f * sandBps.settings().normalImpulseForFullActivityNs;
        if (observation.normalImpulseNs >= branchingImpulseThreshold &&
            branchCount < branchBudget &&
            sandSupportDetailCooldown <= 0.0f) {
            const std::size_t addCount = std::min<std::size_t>(
                4U, branchBudget - branchCount);
            if (addCount > 0U &&
                addSandSupportNodes(hitPoint, addCount, direction)) {
                if (!sandBps.observeImpact(observation)) {
                    std::cerr << "[BPS] Newly-created local guides rejected their impact observation.\n";
                }
            } else {
                std::cerr << "[BPS] Impact observed, but local guide allocation was unavailable.\n";
            }
        }

        sandSurfaceRebuildAccumulator = 0.0f;
        updateSandDustRenderData();
        const auto stats = sandBps.inspect();
        std::cout << "[BPS] Local impact observed"
                  << " | anchors=" << stats.anchorCount
                  << " | branches=" << stats.branchCount
                  << " | max activity=" << stats.maximumActivity
                  << " | material remains independently owned\n";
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

        // Sand is a continuous material field; DEM owns static collision,
        // while BPS is only a sparse non-physical guide network.
        if (!initializeSandAndBps()) return false;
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

    void handleEvent(const InputEvent& event) {
        if (event.type == InputEventType::Quit) {
            setCameraCapture(false);
            running = false;
            return;
        }
        if (event.type == InputEventType::FocusLost) {
            setCameraCapture(false);
            return;
        }

        if (event.type == InputEventType::KeyDown ||
            event.type == InputEventType::KeyUp) {
            const bool pressed = event.type == InputEventType::KeyDown;
            setMovementKey(event.key, pressed);
            if (!pressed || event.repeat) return;

            switch (event.key) {
            case KeyCode::F1:
                bpsDebugEnabled = !bpsDebugEnabled;
                debugTitleAccumulator = 0.0f;
                if (bpsDebugEnabled) {
                    updateBpsDebugTitle();
                    std::cout << "[BPS DEBUG] Enabled. Non-physical guide probes and links are rendered in the scene; counters are shown in the window title.\n";
                } else {
                    context.setWindowTitle("Your World Engine - Ground Stage");
                    std::cout << "[BPS DEBUG] Disabled.\n";
                }
                break;
            case KeyCode::Minus:
            case KeyCode::Equals:
                // The sandbox budget is fixed by design; keyboard input cannot
                // raise it above the required hard limit.
                std::cout << "[BPS] Guide-node budget is fixed at "
                          << sandBps.settings().maximumActiveProbes << ".\n";
                updateBpsDebugTitle();
                break;
            case KeyCode::Escape:
                setCameraCapture(false);
                break;
            case KeyCode::Tab:
                setCameraCapture(!cameraLookActive);
                break;
            case KeyCode::R:
                resetCamera();
                break;
            case KeyCode::LeftBracket:
                cameraMoveSpeed = std::max(2.0f, cameraMoveSpeed / 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            case KeyCode::RightBracket:
                cameraMoveSpeed = std::min(200.0f, cameraMoveSpeed * 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            default:
                break;
            }
            return;
        }

        if (event.type == InputEventType::MouseButtonDown && event.leftMouseButton) {
            (void)trySandImpact();
            return;
        }

        if (event.type == InputEventType::MouseMotion && cameraLookActive) {
            cameraYaw += event.mouseDeltaX * cameraMouseSensitivity;
            cameraPitch -= event.mouseDeltaY * cameraMouseSensitivity;
            cameraYaw = std::remainder(cameraYaw, 6.28318530718f);
            updateCamera();
            return;
        }

        if (event.type == InputEventType::MouseWheel) {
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

        updateSandSupportLifecycle(safeDelta);
        sandSurfaceRebuildAccumulator += safeDelta;
        if (sandSurfaceRebuildAccumulator >= 0.10f) {
            if (sandSurfaceNeedsRebuild || sandGranularUnsettled) {
                if (!rebuildSandSurface()) {
                    std::cerr << "[Sand] Surface mesh rebuild failed; pausing.\n";
                    simulationPaused = true;
                    return;
                }
                sandSurfaceNeedsRebuild = false;
                updateSandDustRenderData();

                // The physical collision approximation is rebuilt from the
                // same committed heightfield as the rendered surface. Never
                // leave stale collider geometry after a visible deformation.
                if (!updateSandSurfaceCollision()) {
                    std::cerr << "[Sand] Collision surface refresh failed; pausing.\n";
                    simulationPaused = true;
                }
            }
            sandSurfaceRebuildAccumulator = 0.0f;
        }

        physicsAccumulator += safeDelta;
        int substeps = 0;
        while (physicsAccumulator >= fixedPhysicsStep && substeps < 4) {
            physics.step(world, fixedPhysicsStep, 1);
            physicsAccumulator -= fixedPhysicsStep;
            ++substeps;
        }
        if (substeps == 4) {
            physicsAccumulator = std::min(
                physicsAccumulator, fixedPhysicsStep);
        }
    }

    void renderWorld() {
        if (planeMesh == 0) return;

        // Draw the procedural atmosphere first, then the existing textured PBR ground.
        // Both use the same fixed sun direction for consistent illumination.
        renderer.drawSky(skyTimeSeconds, sceneSunDirection);
        renderer.drawSandGround();
        renderer.drawSandSurface();

        // F1 overlays the sparse, non-physical guide network. The markers are
        // diagnostic only: they are never DEM bodies or rendered sand grains.
        if (bpsDebugEnabled) {
            renderer::Material3D nodeMaterial;
            nodeMaterial.baseColor = {1.0f, 0.48f, 0.08f};
            nodeMaterial.roughness = 0.82f;
            renderer::Material3D linkMaterial;
            linkMaterial.baseColor = {0.08f, 0.86f, 1.0f};
            linkMaterial.roughness = 0.72f;

            for (const auto& probe : sandBps.probes()) {
                for (const auto neighborId : probe.neighborIds) {
                    if (neighborId <= probe.id) continue;
                    const auto* neighbor = sandBps.findProbe(neighborId);
                    if (neighbor == nullptr) continue;
                    const Vec3 offset = neighbor->position - probe.position;
                    const float length = offset.length();
                    if (!std::isfinite(length) || length <= 1.0e-4f) continue;
                    const Vec3 direction = offset / length;
                    Transform3D link;
                    link.position = (probe.position + neighbor->position) * 0.5f;
                    link.rotation = {
                        std::atan2(std::sqrt(
                            direction.x * direction.x +
                            direction.z * direction.z), direction.y),
                        std::atan2(direction.x, direction.z),
                        0.0f
                    };
                    link.scale = {0.018f, length, 0.018f};
                    renderer.drawMesh(cubeMesh, link, linkMaterial);
                }
            }

            if (sphereMesh != 0) {
                for (const auto& probe : sandBps.probes()) {
                    Transform3D marker;
                    marker.position = probe.position;
                    const float diameter = probe.anchor ? 0.14f : 0.09f;
                    marker.scale = {diameter, diameter, diameter};
                    renderer.drawMesh(sphereMesh, marker, nodeMaterial);
                }
            }
        }
        renderer.drawDustParticles();        renderer.drawDustParticles();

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
            context.getWindowSize(viewportWidth, viewportHeight);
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
    [[nodiscard]] bool initializeGame() {
        if (initialized) return true;
        if (!physics.initialize(8192, 1)) {
            std::cerr << "[Core] 3D physics initialization failed.\n";
            return false;
        }
        if (!createDemoScene()) {
            std::cerr << "[Core] Your World application scene initialization failed.\n";
            physics.shutdown();
            return false;
        }
        initialized = true;
        std::cout << "[YourWorld] Game application initialized through WorldEngine.\n";
        std::cout << "[Renderer] Vulkan via SDL GPU, SPIR-V shaders, GPU meshes and depth target.\n";
        std::cout << "[Physics] Jolt 3D rigid-body simulation initialized.\n";
        std::cout << "[Scene] SandLab material state, DEM collision and sparse BPS guides are owned by Your World.\n";
        return true;
    }
};

} // namespace yw

namespace yw {
YourWorldApplication::YourWorldApplication() = default;
YourWorldApplication::~YourWorldApplication() = default;

bool YourWorldApplication::onStart(ApplicationContext& context) {
    impl_ = std::make_unique<Impl>(context);
    if (!impl_->initializeGame()) {
        impl_.reset();
        return false;
    }
    return true;
}

void YourWorldApplication::onEvent(
    const InputEvent& event, ApplicationContext& context) {
    if (impl_ == nullptr) return;

    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);

    if (event.type == InputEventType::TouchDown) {
        impl_->touchActive = true;
        impl_->lastTouchX = event.touchX;
        impl_->lastTouchY = event.touchY;
        InputEvent pointer = event;
        pointer.type = InputEventType::MouseButtonDown;
        pointer.leftMouseButton = true;
        pointer.mouseX = event.touchX * static_cast<float>(std::max(width, 1));
        pointer.mouseY = event.touchY * static_cast<float>(std::max(height, 1));
        impl_->handleEvent(pointer);
        return;
    }

    if (event.type == InputEventType::TouchMotion && impl_->touchActive) {
        InputEvent pointer = event;
        pointer.type = InputEventType::MouseMotion;
        pointer.mouseDeltaX = (event.touchX - impl_->lastTouchX) *
            static_cast<float>(std::max(width, 1));
        pointer.mouseDeltaY = (event.touchY - impl_->lastTouchY) *
            static_cast<float>(std::max(height, 1));
        impl_->lastTouchX = event.touchX;
        impl_->lastTouchY = event.touchY;
        impl_->handleEvent(pointer);
        return;
    }

    if (event.type == InputEventType::TouchUp) {
        impl_->touchActive = false;
        return;
    }

    impl_->handleEvent(event);
}

void YourWorldApplication::onUpdate(
    float deltaTime, ApplicationContext& context) {
    (void)context;
    if (impl_ != nullptr) impl_->update(deltaTime);
}

renderer::Camera3D YourWorldApplication::getCamera() const {
    return impl_ != nullptr ? impl_->camera : renderer::Camera3D{};
}

void YourWorldApplication::onRender(ApplicationContext& context) {
    (void)context;
    if (impl_ != nullptr) impl_->renderWorld();
}

void YourWorldApplication::onShutdown(ApplicationContext& context) {
    (void)context;
    if (impl_ == nullptr) return;
    impl_->physics.shutdown();
    if (impl_->cubeMesh != 0) impl_->renderer.destroyMesh(impl_->cubeMesh);
    if (impl_->sphereMesh != 0) impl_->renderer.destroyMesh(impl_->sphereMesh);
    if (impl_->planeMesh != 0) impl_->renderer.destroyMesh(impl_->planeMesh);
    impl_->initialized = false;
    impl_.reset();
}
} // namespace yw
