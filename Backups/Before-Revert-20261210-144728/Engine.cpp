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
constexpr std::size_t maximumSandParticleCount = 400U;
constexpr std::size_t maximumSandBaseParticleCount = 10U;
constexpr std::size_t maximumSandImpactDetailParticles = 50U;
constexpr std::size_t maximumSandGrainPatchParticles = 384U;
constexpr std::size_t impactSandDetailTarget = 50U;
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
    settings.simulation.gravity = {0.0f, -9.81f, 0.0f};
    settings.simulation.linearDampingPerSecond = 0.18f;
    settings.simulation.angularDampingPerSecond = 0.45f;
    settings.simulation.speculativeContactDistanceMeters = 0.001f;
    // Keep near-contact GJK convergence inside the 1 mm speculative-contact
    // band; sub-millimeter gaps are treated as contact rather than iterated
    // indefinitely on nearly parallel faceted faces.
    settings.simulation.narrowPhase.gjkTolerance = 0.0005f;
    settings.simulation.broadPhase.cellSize = 0.9f;
    settings.simulation.broadPhase.overlapTolerance = 0.001f;
    settings.simulation.solver.velocityIterations = 40U;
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
        float influenceRadius = 0.85f;
        float solidVolumeM3 = 0.0f;
        bool isGrain = false;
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
    bool sandSupportRefinementEnabled = false;
    bool sandGrainPatchActive = false;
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
        std::size_t grainCount = 0U;
        std::size_t helperCount = 0U;
        for (const auto& [id, node] : sandSupportNodes) {
            (void)id;
            if (node.isGrain) ++grainCount;
            else ++helperCount;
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
        title << "BPS AGGREGATE | Particles " << network.particleCount()
              << '/' << sandMaximumActiveParticles
              << " | Grains " << grainCount
              << " | Helpers " << helperCount
              << " | Branch links " << network.linkCount()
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
        sandSupportRefinementEnabled = false;
        sandGrainPatchActive = false;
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

        // The visible material is reconstructed from the same physical DEM
        // grains that carry mass, momentum, contact and friction in the solver.
        // No hidden support proxies define the mound shape.
        if (!makeIcosahedronGeometry(sandSupportGeometry)) {
            std::cerr << "[BPSNext] Could not build the invisible support-marker geometry.\n";
            return false;
        }

        const std::size_t aggregateSampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        // The initial surface is generated only after its BPS support graph is
        // connected; until then the DEM markers sample the flat ground level.
        sandCommittedHeightField.assign(aggregateSampleCount, 0.0f);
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

        // Build the mound from actual DEM grains from frame zero. There is no
        // procedural Gaussian support-graph mound underneath the particles.
        BPSGrainPopulationSettings populationSettings;
        populationSettings.firstParticleId = 1U;
        populationSettings.randomSeed = 2466687835447400ULL;
        populationSettings.particleCount = maximumSandParticleCount;
        populationSettings.placementAttemptsPerParticle = 512U;
        populationSettings.materialDensityKgPerM3 = 1600.0f;
        populationSettings.meanEquivalentDiameterMeters = 0.31f;
        populationSettings.diameterCoefficientOfVariation = 0.035f;
        populationSettings.minimumDiameterMeters = 0.30f;
        populationSettings.maximumDiameterMeters = 0.32f;
        populationSettings.boxShapeWeight = 0.0f;
        populationSettings.icosahedronShapeWeight = 1.0f;
        populationSettings.facetedPebbleShapeWeight = 0.0f;
        populationSettings.regionCenter = {0.0f, 2.0f, 0.0f};
        populationSettings.regionHalfExtents = {5.0f, 4.0f, 5.0f};
        populationSettings.minimumSurfaceGapMeters = 0.0008f;

        BPSGrainPopulationGenerator generator;
        BPSGrainPopulation population = generator.generate(populationSettings);
        if (!population.valid ||
            population.grains.size() != maximumSandParticleCount) {
            std::cerr << "[BPSNext] Initial physical grain generation failed; error="
                      << static_cast<int>(population.error)
                      << " failedIndex=" << population.failedParticleIndex << '\n';
            return false;
        }

        float maximumGrainRadius = 0.0f;
        for (const BPSGeneratedGrain& grain : population.grains) {
            maximumGrainRadius = std::max(
                maximumGrainRadius, grain.boundingRadiusMeters);
        }
        const float grainPitch = 2.0f * maximumGrainRadius + 0.001f;
        const float rowPitch = grainPitch * 0.86602540378f;
        const float layerPitch = grainPitch * 0.81649658093f;
        constexpr float reposeAngleRadians = 0.52359877559f;
        const float radialStep = layerPitch / std::tan(reposeAngleRadians);
        std::vector<Vec3> heapPositions;
        heapPositions.reserve(population.grains.size());
        float heapBaseRadius = 1.80f;

        // Increase the heap footprint until the 30-degree conical lattice can
        // hold the full population. Each layer is a staggered close-packed
        // hexagonal sheet; the final sheet is filled from its center outward.
        for (int attempt = 0; attempt < 120 &&
                heapPositions.size() < population.grains.size(); ++attempt) {
            heapBaseRadius = 1.80f + 0.025f * static_cast<float>(attempt);
            heapPositions.clear();
            const float baseY = maximumGrainRadius + 0.0015f;
            for (int layer = 0; layer < 32 &&
                    heapPositions.size() < population.grains.size(); ++layer) {
                const float allowedRadius =
                    heapBaseRadius - static_cast<float>(layer) * radialStep;
                if (allowedRadius < 0.0f) break;
                struct Site final { float radiusSquared; Vec3 position; };
                std::vector<Site> sites;
                const int rowLimit = static_cast<int>(
                    std::ceil(allowedRadius / rowPitch)) + 1;
                const int columnLimit = static_cast<int>(
                    std::ceil(allowedRadius / grainPitch)) + 2;
                for (int row = -rowLimit; row <= rowLimit; ++row) {
                    const float rowOffset =
                        (std::abs(row) % 2 != 0) ? 0.5f * grainPitch : 0.0f;
                    for (int column = -columnLimit;
                         column <= columnLimit; ++column) {
                        const float layerOffsetX =
                            (layer % 2 != 0) ? 0.5f * grainPitch : 0.0f;
                        const float layerOffsetZ =
                            (layer % 2 != 0) ? rowPitch / 3.0f : 0.0f;
                        const float x =
                            static_cast<float>(column) * grainPitch +
                            rowOffset + layerOffsetX;
                        const float z =
                            static_cast<float>(row) * rowPitch + layerOffsetZ;
                        const float r2 = x * x + z * z;
                        if (r2 > allowedRadius * allowedRadius) continue;
                        sites.push_back({
                            r2,
                            {x, baseY + static_cast<float>(layer) * layerPitch, z}
                        });
                    }
                }
                std::sort(sites.begin(), sites.end(),
                    [](const Site& a, const Site& b) {
                        return a.radiusSquared < b.radiusSquared;
                    });
                for (const Site& site : sites) {
                    if (heapPositions.size() >= population.grains.size()) break;
                    heapPositions.push_back(site.position);
                }
            }
        }

        if (heapPositions.size() != population.grains.size()) {
            std::cerr << "[BPSNext] Could not create a full close-packed heap lattice.\n";
            return false;
        }
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            population.grains[i].state.position = heapPositions[i];
        }

        const std::vector<BPSParticleSeed> grainSeeds =
            population.makeParticleSeeds();
        if (grainSeeds.size() != maximumSandParticleCount ||
            !sandParticles.addInitialParticles(grainSeeds)) {
            std::cerr << "[BPSNext] Initial DEM grain batch insertion failed.\n";
            return false;
        }

        sandGeometryById.reserve(population.grains.size());
        sandSupportNodes.reserve(population.grains.size());
        for (const BPSGeneratedGrain& grain : population.grains) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, grain.id, grain.geometry)) {
                std::cerr << "[BPSNext] Initial grain geometry registration failed for "
                          << grain.id << ".\n";
                return false;
            }
            sandGeometryById.emplace(grain.id, grain.geometry);
            SandSupportNode node;
            node.referencePosition = grain.state.position;
            node.influenceRadius = grain.boundingRadiusMeters;
            node.solidVolumeM3 = grain.state.solidVolumeM3;
            node.isGrain = true;
            sandSupportNodes.emplace(grain.id, node);
        }

        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Initial physical grain DEM synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            return false;
        }
        nextSandParticleId = population.grains.back().id + 1U;
        sandGrainPatchActive = true;
        sandSupportRefinementEnabled = false;
        sandMaximumActiveParticles = maximumSandParticleCount;

        rebuildSandSurface();
        if (!updateSandSurfaceCollision()) {
            std::cerr << "[BPSNext] Initial grain heap collision setup failed.\n";
            return false;
        }
        updateSandDustRenderData();

        float highestGrainY = 0.0f;
        for (const auto& [id, node] : sandSupportNodes) {
            (void)node;
            const auto* body = sandBridge.findBody(id);
            if (body != nullptr)
                highestGrainY = std::max(highestGrainY, body->motion.position.y +
                    sandSupportNodes.at(id).influenceRadius);
        }
        std::cout << "[BPSNext] Physical grain heap initialized | grains="
                  << population.stats.particleCount
                  << " | total mass=" << population.stats.totalMassKg
                  << " kg | solid volume=" << population.stats.totalSolidVolumeM3
                  << " m^3 | heap base radius=" << heapBaseRadius
                  << " m | initial top=" << highestGrainY
                  << " m | repose angle=30 degrees\n";
        std::cout << "[BPSNext] DEM bodies=" << sandBridge.bodyCount()
                  << " | static arena bodies=" << sandArena.obstacleCount()
                  << " | fixed step=120 Hz | no proxy helpers in grain contacts\n";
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
        const float craterRadius = 0.48f + 0.08f * strength;
        const float craterDepth = 0.16f + 0.09f * strength;
        const float sigma = craterRadius * 0.52f;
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
        if (idA == idB || !sandParticles.network().connect(idA, idB)) {
            return false;
        }
        const SandSupportNode& a = sandSupportNodes.at(idA);
        const SandSupportNode& b = sandSupportNodes.at(idB);
        const auto key = std::minmax(idA, idB);
        sandBranchRestLengths[{key.first, key.second}] =
            (b.referencePosition - a.referencePosition).length();
        return true;
    }

    [[nodiscard]] bool addSandSupportNodes(
        const Vec3& center, std::size_t requestedCount, const Vec3& preferredAxis) {
        using namespace ::yw::physics::bpsnext;
        const std::size_t currentCount = sandSupportNodes.size();
        const bool hasExistingMound = std::any_of(
            sandCommittedHeightField.begin(), sandCommittedHeightField.end(),
            [](float height) { return height > 0.02f; });
        const bool initializingMound = currentCount == 0U && !hasExistingMound;
        if (requestedCount == 0U ||
            (currentCount == 0U && requestedCount < minimumSandSupportParticleCount) ||
            (currentCount == 0U && requestedCount > maximumSandBaseParticleCount) ||
            currentCount >= maximumSandParticleCount ||
            requestedCount > maximumSandParticleCount - currentCount ||
            !std::isfinite(center.x) || !std::isfinite(center.y) ||
            !std::isfinite(center.z)) {
            return false;
        }

        Vec3 axis{preferredAxis.x, 0.0f, preferredAxis.z};
        if (axis.lengthSquared() <= 1.0e-8f) axis = {1.0f, 0.0f, 0.0f};
        axis = axis.normalized();
        Vec3 side = cross({0.0f, 1.0f, 0.0f}, axis).normalized();
        if (side.lengthSquared() <= 1.0e-8f) side = {0.0f, 0.0f, 1.0f};

        std::vector<Vec3> offsets;
        offsets.reserve(requestedCount);
        if (initializingMound) {
            const std::array<Vec3, 10> crossOffsets{{
                {0.0f, 0.0f, 0.0f},
                {-0.85f, 0.0f, 0.0f},
                {0.85f, 0.0f, 0.0f},
                {0.0f, 0.0f, -0.85f},
                {0.0f, 0.0f, 0.85f},
                {-1.30f, 0.0f, -1.30f},
                {1.30f, 0.0f, -1.30f},
                {-1.30f, 0.0f, 1.30f},
                {1.30f, 0.0f, 1.30f},
                {1.65f, 0.0f, 0.0f}
            }};
            for (std::size_t i = 0; i < requestedCount; ++i) {
                const Vec3 local = crossOffsets[i];
                offsets.push_back(axis * local.x + side * local.z);
            }
        } else {
            // Impact detail is distributed over a compact 2D disk rather than
            // a single line. A golden-angle spiral avoids coincident helpers
            // while keeping the highest density near the impact center.
            constexpr float goldenAngle = 2.39996323f;
            constexpr float innerRadius = 0.22f;
            constexpr float outerRadius = 1.30f;
            for (std::size_t i = 0U; i < requestedCount; ++i) {
                const float t = (static_cast<float>(i) + 0.5f) /
                    static_cast<float>(requestedCount);
                const float radius = innerRadius +
                    (outerRadius - innerRadius) * std::sqrt(t);
                const float angle = goldenAngle * static_cast<float>(i);
                const float localX = radius * std::cos(angle);
                const float localZ = radius * std::sin(angle);
                offsets.push_back(axis * localX + side * localZ);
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
        for (const Vec3& offset : offsets) {
            const float x = center.x + offset.x;
            const float z = center.z + offset.z;
            // The first support graph is placed just above the mound envelope
            // it is about to generate, so its DEM proxies do not begin buried
            // inside their own newly registered collision surface. Later local
            // markers are placed just above the current deformed heightfield.
            const float initialEnvelope = initializingMound
                ? 3.00f * std::exp(-0.5f *
                    (offset.x * offset.x + offset.z * offset.z) /
                    (2.90f * 2.90f))
                : 0.0f;
            const float y = std::max(
                sampleSandHeight(sandWorkingHeightField, x, z),
                initialEnvelope) + 0.13f;
            BPSParticleState state;
            state.position = {x, y, z};
            state.orientation = {};
            // This virtual inertial mass belongs only to the hidden support
            // marker. It is deliberately excluded from the visible mound mass.
            state.massKg = helperMassKg;
            state.solidVolumeM3 = helperVolumeM3;
            const std::uint64_t id = nextSandParticleId++;
            seeds.push_back({id, state});
            newIds.push_back(id);
        }

        if (!sandParticles.addInitialParticles(seeds)) {
            std::cerr << "[BPSNext] Could not add auxiliary support particles.\n";
            return false;
        }

        bool geometryRegistrationOk = true;
        for (const BPSParticleSeed& seed : seeds) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, seed.id, sandSupportGeometry)) {
                geometryRegistrationOk = false;
                break;
            }
            sandGeometryById.emplace(seed.id, sandSupportGeometry);
            sandSupportNodes.emplace(seed.id, SandSupportNode{
                seed.state.position, initializingMound ? 2.90f : 0.55f});
        }

        if (geometryRegistrationOk) {
            if (existingIds.empty()) {
                for (std::size_t i = 1U; i < newIds.size(); ++i) {
                    if (!connectSandSupportBranch(newIds[0], newIds[i])) {
                        geometryRegistrationOk = false;
                        break;
                    }
                }
            } else {
                for (const std::uint64_t newId : newIds) {
                    const Vec3 newPosition = sandSupportNodes.at(newId).referencePosition;
                    std::uint64_t nearestId = 0U;
                    float nearestDistanceSquared = std::numeric_limits<float>::max();
                    for (const std::uint64_t existingId : existingIds) {
                        const auto found = sandSupportNodes.find(existingId);
                        if (found == sandSupportNodes.end()) continue;
                        const float distanceSquared =
                            (found->second.referencePosition - newPosition).lengthSquared();
                        if (distanceSquared < nearestDistanceSquared) {
                            nearestDistanceSquared = distanceSquared;
                            nearestId = existingId;
                        }
                    }
                    if (nearestId == 0U ||
                        !connectSandSupportBranch(nearestId, newId)) {
                        geometryRegistrationOk = false;
                        break;
                    }
                }
                if (geometryRegistrationOk && newIds.size() >= 2U) {
                    geometryRegistrationOk = connectSandSupportBranch(
                        newIds[0], newIds[1]);
                }
            }
        }

        if (!geometryRegistrationOk) {
            for (const std::uint64_t id : newIds) {
                (void)sandParticles.network().removeParticle(id);
                sandSupportNodes.erase(id);
                sandGeometryById.erase(id);
            }
            for (auto it = sandBranchRestLengths.begin();
                 it != sandBranchRestLengths.end();) {
                if (std::find(newIds.begin(), newIds.end(), it->first.first) != newIds.end() ||
                    std::find(newIds.begin(), newIds.end(), it->first.second) != newIds.end()) {
                    it = sandBranchRestLengths.erase(it);
                } else {
                    ++it;
                }
            }
            (void)sandBridge.synchronize(sandParticles);
            return false;
        }

        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Support-marker DEM synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            for (const std::uint64_t id : newIds) {
                (void)sandParticles.network().removeParticle(id);
                sandSupportNodes.erase(id);
                sandGeometryById.erase(id);
            }
            for (auto it = sandBranchRestLengths.begin();
                 it != sandBranchRestLengths.end();) {
                if (std::find(newIds.begin(), newIds.end(), it->first.first) != newIds.end() ||
                    std::find(newIds.begin(), newIds.end(), it->first.second) != newIds.end()) {
                    it = sandBranchRestLengths.erase(it);
                } else {
                    ++it;
                }
            }
            (void)sandBridge.synchronize(sandParticles);
            return false;
        }

        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.30f;
        return true;
    }

    [[nodiscard]] bool buildSandAggregateFromSupportGraph(
        float peakHeightMeters) {
        if (sandSupportNodes.size() < minimumSandSupportParticleCount ||
            sandBranchRestLengths.empty() ||
            !std::isfinite(peakHeightMeters) || peakHeightMeters <= 0.0f) {
            return false;
        }

        constexpr float nodeSigma = 2.90f;
        constexpr float branchSigma = 1.05f;
        constexpr float branchEnvelopeScale = 0.88f;
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const std::size_t sampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        std::vector<float> heights(sampleCount, 0.0f);

        // Each node contributes a smooth local envelope. Every explicit branch
        // contributes a continuous capsule-like ridge between its endpoints.
        // Taking their envelope creates one connected aggregate surface.
        for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                float height = 0.0f;

                for (const auto& [id, node] : sandSupportNodes) {
                    (void)id;
                    const float dx = worldX - node.referencePosition.x;
                    const float dz = worldZ - node.referencePosition.z;
                    const float distanceSquared = dx * dx + dz * dz;
                    const float sigma = std::max(node.influenceRadius, nodeSigma);
                    const float nodeHeight = peakHeightMeters * std::exp(
                        -0.5f * distanceSquared / (sigma * sigma));
                    height = std::max(height, nodeHeight);
                }

                for (const auto& [key, restLength] : sandBranchRestLengths) {
                    (void)restLength;
                    const auto aIt = sandSupportNodes.find(key.first);
                    const auto bIt = sandSupportNodes.find(key.second);
                    if (aIt == sandSupportNodes.end() ||
                        bIt == sandSupportNodes.end()) {
                        continue;
                    }
                    const Vec3 a = aIt->second.referencePosition;
                    const Vec3 b = bIt->second.referencePosition;
                    const float abX = b.x - a.x;
                    const float abZ = b.z - a.z;
                    const float segmentLengthSquared = abX * abX + abZ * abZ;
                    const float projection = segmentLengthSquared > 1.0e-8f
                        ? std::clamp(((worldX - a.x) * abX +
                                      (worldZ - a.z) * abZ) /
                                     segmentLengthSquared, 0.0f, 1.0f)
                        : 0.0f;
                    const float closestX = a.x + projection * abX;
                    const float closestZ = a.z + projection * abZ;
                    const float dx = worldX - closestX;
                    const float dz = worldZ - closestZ;
                    const float distanceSquared = dx * dx + dz * dz;
                    const float branchHeight =
                        peakHeightMeters * branchEnvelopeScale *
                        std::exp(-0.5f * distanceSquared /
                            (branchSigma * branchSigma));
                    height = std::max(height, branchHeight);
                }

                heights[static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x)] =
                    height >= 0.008f ? height : 0.0f;
            }
        }

        // Smooth the joined node/branch envelopes into one continuous skin.
        constexpr float weights[5] = {
            1.0f / 16.0f, 4.0f / 16.0f, 6.0f / 16.0f,
            4.0f / 16.0f, 1.0f / 16.0f
        };
        std::vector<float> filtered(sampleCount, 0.0f);
        for (int pass = 0; pass < 3; ++pass) {
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -2; offset <= 2; ++offset) {
                        const int sx = std::clamp(
                            x + offset, 0, sandSurfaceGridSizeX - 1);
                        sum += heights[static_cast<std::size_t>(
                            z * sandSurfaceGridSizeX + sx)] *
                            weights[offset + 2];
                    }
                    filtered[static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -2; offset <= 2; ++offset) {
                        const int sz = std::clamp(
                            z + offset, 0, sandSurfaceGridSizeZ - 1);
                        sum += heights[static_cast<std::size_t>(
                            sz * sandSurfaceGridSizeX + x)] *
                            weights[offset + 2];
                    }
                    filtered[static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
        }

        float maximumHeight = 0.0f;
        for (float height : heights) maximumHeight = std::max(maximumHeight, height);
        if (!std::isfinite(maximumHeight) || maximumHeight <= 0.01f) {
            return false;
        }

        sandCommittedHeightField = heights;
        sandWorkingHeightField = heights;
        return true;
    }


    [[nodiscard]] bool spawnSandGrainPatch(const Vec3& center) {
        using namespace ::yw::physics::bpsnext;
        if (sandGrainPatchActive || sandCommittedHeightField.empty() ||
            sandSupportNodes.size() + maximumSandGrainPatchParticles >
                maximumSandParticleCount) {
            return false;
        }

        BPSGrainPopulationSettings settings;
        settings.firstParticleId = nextSandParticleId;
        settings.randomSeed = 2466687835447400ULL ^
            (static_cast<std::uint64_t>(sandBridge.frameIndex()) * 0x9E3779B97F4A7C15ULL);
        settings.particleCount = maximumSandGrainPatchParticles;
        settings.placementAttemptsPerParticle = 512U;
        settings.materialDensityKgPerM3 = 1600.0f;
        settings.meanEquivalentDiameterMeters = 0.035f;
        settings.diameterCoefficientOfVariation = 0.055f;
        settings.minimumDiameterMeters = 0.032f;
        settings.maximumDiameterMeters = 0.038f;
        settings.boxShapeWeight = 0.25f;
        settings.icosahedronShapeWeight = 0.75f;
        settings.facetedPebbleShapeWeight = 0.0f;
        // The generator creates geometry/mass only. Positions are replaced
        // below by a compact staggered close-packed pile above the local skin.
        settings.regionCenter = {center.x, center.y + 0.80f, center.z};
        settings.regionHalfExtents = {0.75f, 0.75f, 0.75f};
        settings.minimumSurfaceGapMeters = 0.0005f;

        BPSGrainPopulationGenerator generator;
        BPSGrainPopulation population = generator.generate(settings);
        if (!population.valid ||
            population.grains.size() != maximumSandGrainPatchParticles) {
            std::cerr << "[BPSNext] Local grain population generation failed; error="
                      << static_cast<int>(population.error)
                      << " failedIndex=" << population.failedParticleIndex << '\n';
            return false;
        }

        // Arrange 384 real grains in four staggered close-packed layers.
        // The maximum bounding radius defines a conservative FCC-like pitch;
        // each bottom-layer grain is placed just above the sampled terrain.
        constexpr int grainColumns = 12;
        constexpr int grainRows = 8;
        constexpr int grainLayers = 4;
        static_assert(grainColumns * grainRows * grainLayers ==
            static_cast<int>(maximumSandGrainPatchParticles));
        float maximumGrainRadius = 0.0f;
        for (const BPSGeneratedGrain& grain : population.grains) {
            maximumGrainRadius = std::max(
                maximumGrainRadius, grain.boundingRadiusMeters);
        }
        const float grainPitch = 2.0f * maximumGrainRadius + 0.0008f;
        const float rowPitch = grainPitch * 0.8660254f;
        const float layerPitch = grainPitch * 0.8164966f;
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            const int layer = static_cast<int>(
                i / static_cast<std::size_t>(grainColumns * grainRows));
            const int inLayer = static_cast<int>(
                i % static_cast<std::size_t>(grainColumns * grainRows));
            const int row = inLayer / grainColumns;
            const int column = inLayer % grainColumns;
            const float layerOffset = (layer & 1) != 0 ? 0.5f * grainPitch : 0.0f;
            const float rowOffset = (row & 1) != 0 ? 0.5f * grainPitch : 0.0f;
            const float x = center.x +
                (static_cast<float>(column) -
                    0.5f * static_cast<float>(grainColumns - 1)) * grainPitch +
                rowOffset + layerOffset;
            const float z = center.z +
                (static_cast<float>(row) -
                    0.5f * static_cast<float>(grainRows - 1)) * rowPitch +
                ((layer & 1) != 0 ? rowPitch / 3.0f : 0.0f);
            BPSGeneratedGrain& grain = population.grains[i];
            const float terrainY = sampleSandHeight(
                sandCommittedHeightField, x, z);
            float packedY = terrainY + grain.boundingRadiusMeters + 0.0015f +
                static_cast<float>(layer) * layerPitch;

            // Terrain slope can change the support height between adjacent
            // lattice sites. Lift a candidate only as much as required to keep
            // every pair of bounding spheres non-interpenetrating.
            for (std::size_t previous = 0; previous < i; ++previous) {
                const BPSGeneratedGrain& other = population.grains[previous];
                const float dx = x - other.state.position.x;
                const float dz = z - other.state.position.z;
                const float minimumDistance = grain.boundingRadiusMeters +
                    other.boundingRadiusMeters + 0.0005f;
                const float horizontalSquared = dx * dx + dz * dz;
                const float minimumSquared = minimumDistance * minimumDistance;
                if (horizontalSquared >= minimumSquared) continue;
                const float requiredVertical = std::sqrt(
                    std::max(0.0f, minimumSquared - horizontalSquared));
                packedY = std::max(
                    packedY, other.state.position.y + requiredVertical);
            }
            grain.state.position = {x, packedY, z};
        }

        constexpr float extractionRadius = 0.78f;
        constexpr float extractionSigma = 0.48f;
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        const float cellArea = stepX * stepZ;
        const float requiredHeightSum =
            static_cast<float>(population.stats.totalSolidVolumeM3) / cellArea;
        const float radiusSquared = extractionRadius * extractionRadius;
        std::vector<std::pair<std::size_t, float>> extractionWeights;
        extractionWeights.reserve(2048U);
        float weightSum = 0.0f;
        float availableVolume = 0.0f;
        for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            const float dz = worldZ - center.z;
            for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                const float dx = worldX - center.x;
                const float distanceSquared = dx * dx + dz * dz;
                if (distanceSquared > radiusSquared) continue;
                const std::size_t index = static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x);
                const float height = sandCommittedHeightField[index];
                if (height <= 1.0e-6f) continue;
                const float weight = height * std::exp(
                    -0.5f * distanceSquared /
                    (extractionSigma * extractionSigma));
                extractionWeights.emplace_back(index, weight);
                weightSum += weight;
                availableVolume += height * cellArea;
            }
        }
        if (weightSum <= 1.0e-6f ||
            requiredHeightSum >= weightSum ||
            availableVolume < population.stats.totalSolidVolumeM3 * 1.10) {
            std::cerr << "[BPSNext] Not enough local surface mass for a conservative grain patch.\n";
            return false;
        }

        const std::vector<BPSParticleSeed> seeds = population.makeParticleSeeds();
        if (seeds.size() != population.grains.size() ||
            !sandParticles.addInitialParticles(seeds)) {
            std::cerr << "[BPSNext] Could not insert the local grain batch.\n";
            return false;
        }

        bool geometryOk = true;
        for (const BPSGeneratedGrain& grain : population.grains) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, grain.id, grain.geometry)) {
                geometryOk = false;
                break;
            }
            sandGeometryById.emplace(grain.id, grain.geometry);
            sandSupportNodes.emplace(grain.id, SandSupportNode{
                grain.state.position, grain.boundingRadiusMeters,
                grain.state.solidVolumeM3, true});
        }
        if (!geometryOk) {
            for (const BPSGeneratedGrain& grain : population.grains) {
                (void)sandParticles.network().removeParticle(grain.id);
                sandSupportNodes.erase(grain.id);
                sandGeometryById.erase(grain.id);
            }
            (void)sandBridge.synchronize(sandParticles);
            std::cerr << "[BPSNext] Local grain geometry registration failed.\n";
            return false;
        }

        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            for (const BPSGeneratedGrain& grain : population.grains) {
                (void)sandParticles.network().removeParticle(grain.id);
                sandSupportNodes.erase(grain.id);
                sandGeometryById.erase(grain.id);
            }
            (void)sandBridge.synchronize(sandParticles);
            std::cerr << "[BPSNext] Local grain DEM synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            return false;
        }

        // Transfer exactly the generated grains' solid volume out of the
        // continuous surface. Their later heightfield reconstruction adds the
        // same volume back at their gravity/contact-determined resting places.
        const std::vector<float> previousCommitted = sandCommittedHeightField;
        for (const auto& [index, weight] : extractionWeights) {
            sandCommittedHeightField[index] = std::max(
                0.0f, sandCommittedHeightField[index] -
                    requiredHeightSum * (weight / weightSum));
        }
        sandWorkingHeightField = sandCommittedHeightField;
        sandCollisionPatchCenter = center;
        sandCollisionRefinementActive = true;
        if (!updateSandSurfaceCollision()) {
            sandCollisionRefinementActive = false;
            sandCommittedHeightField = previousCommitted;
            sandWorkingHeightField = previousCommitted;
            for (const BPSGeneratedGrain& grain : population.grains) {
                (void)sandParticles.network().removeParticle(grain.id);
                sandSupportNodes.erase(grain.id);
                sandGeometryById.erase(grain.id);
            }
            (void)sandBridge.synchronize(sandParticles);
            std::cerr << "[BPSNext] Could not refresh the local grain-bed collision surface.\n";
            return false;
        }

        nextSandParticleId = population.grains.back().id + 1U;
        sandGrainPatchActive = true;
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
        std::cout << "[BPSNext] Real local grain patch activated | grains="
                  << population.stats.particleCount << " | mass="
                  << population.stats.totalMassKg << " kg | solid volume="
                  << population.stats.totalSolidVolumeM3
                  << " m^3 | mean diameter="
                  << population.stats.meanEquivalentDiameterMeters
                  << " m | grain-grain DEM contacts enabled\n";
        return true;
    }

    void applySandSupportBranchForces(float timeStepSeconds) {
        (void)timeStepSeconds;
        // BPS links are neighborhood/topology data and are rendered in Debug.
        // Do not tether markers to their spawn positions or apply Hooke springs:
        // those artificial elastic forces were the source of the jelly response.
        // DEM gravity, convex contacts, friction and rolling resistance now govern motion.
    }

    [[nodiscard]] bool retireSandSupportHelpers() {
        std::vector<std::uint64_t> helperIds;
        helperIds.reserve(sandSupportNodes.size());
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isGrain) helperIds.push_back(id);
        }
        if (helperIds.empty()) return true;

        for (const std::uint64_t id : helperIds) {
            if (!sandParticles.network().removeParticle(id)) {
                std::cerr << "[BPSNext] Could not remove an auxiliary support marker.\n";
                return false;
            }
            sandSupportNodes.erase(id);
            sandGeometryById.erase(id);
        }
        // Branch rest lengths belong only to the retired helper graph. The
        // live grain network keeps its own spatial-neighbor links.
        sandBranchRestLengths.clear();
        const auto error = sandBridge.synchronize(sandParticles);
        if (error != ::yw::physics::bpsnext::BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Could not detach auxiliary markers from grain DEM; error="
                      << static_cast<int>(error) << '\n';
            simulationPaused = true;
            return false;
        }
        return true;
    }

    void removeSandSupportNetwork() {
        const std::vector<std::uint64_t> ids =
            sandParticles.network().particleIds();
        for (const std::uint64_t id : ids) {
            (void)sandParticles.network().removeParticle(id);
        }
        const ::yw::physics::bpsnext::BPSDemBridgeError error =
            sandBridge.synchronize(sandParticles);
        if (error != ::yw::physics::bpsnext::BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Could not retire settled support markers; error="
                      << static_cast<int>(error) << ". Simulation paused.\n";
            simulationPaused = true;
            return;
        }
        sandSupportNodes.clear();
        sandBranchRestLengths.clear();
        sandGeometryById.clear();
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
        sandSupportRefinementEnabled = false;
        sandGrainPatchActive = false;
        sandCollisionRefinementActive = false;
    }

    void updateSandSupportLifecycle(float deltaTime) {
        if (sandSupportNodes.empty()) return;
        sandSupportDetailCooldown = std::max(
            0.0f, sandSupportDetailCooldown - deltaTime);

        float maximumSpeed = 0.0f;
        std::uint64_t fastestParticleId = 0U;
        Vec3 fastestPosition{};
        Vec3 fastestVelocity{};
        for (const auto& [id, node] : sandSupportNodes) {
            (void)node;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float speed = body->motion.linearVelocity.length();
            if (speed > maximumSpeed) {
                maximumSpeed = speed;
                fastestParticleId = id;
                fastestPosition = body->motion.position;
                fastestVelocity = body->motion.linearVelocity;
            }
        }

        constexpr float stableSpeedThreshold = 0.055f;
        // Keep local detail alive through a longer settling window so the
        // surface can finish redistributing before helpers are consolidated.
        constexpr float stableDurationSeconds = 3.50f;
        if (maximumSpeed <= stableSpeedThreshold) {
            sandSupportQuietSeconds += deltaTime;
        } else {
            sandSupportQuietSeconds = 0.0f;
            // Motion adds a few local helpers only around the active region.
            // The resting support set is at most ten; local impact detail can
            // grow the full mound toward the sixty-helper resource ceiling.
            if (!sandGrainPatchActive && sandSupportRefinementEnabled &&
                maximumSpeed >= 0.45f &&
                sandSupportNodes.size() < maximumSandParticleCount &&
                sandSupportDetailCooldown <= 0.0f &&
                fastestParticleId != 0U) {
                Vec3 tangent = cross(
                    fastestVelocity, {0.0f, 1.0f, 0.0f}).normalized();
                if (tangent.lengthSquared() <= 1.0e-8f)
                    tangent = {1.0f, 0.0f, 0.0f};
                const std::size_t detailCount = std::min<std::size_t>(
                    4U, maximumSandParticleCount - sandSupportNodes.size());
                if (addSandSupportNodes(
                        fastestPosition, detailCount, tangent)) {
                    std::cout << "[BPSNext] Local support detail increased near moving region"
                              << " | markers=" << sandSupportNodes.size()
                              << " | branch links=" << sandParticles.network().linkCount()
                              << '\n';
                }
            }
        }

        // A physical grain heap is persistent world matter, not temporary
        // scaffolding. Never consolidate or delete its grains when they sleep.
        if (sandGrainPatchActive) return;

        if (sandSupportQuietSeconds >= stableDurationSeconds) {
            // Keep the live network intact while Debug is enabled so the user
            // can inspect resting particles and links. Normal mode still bakes
            // the surface and retires temporary helpers after settling.
            if (bpsDebugEnabled) return;
            // Bake the current continuous surface first. The DEM support
            // particles are temporary scaffolding and are then fully retired.
            rebuildSandSurface();
            sandCommittedHeightField = sandWorkingHeightField;
            removeSandSupportNetwork();
            if (!simulationPaused) {
                rebuildSandSurface();
                std::cout << "[BPSNext] Aggregate stabilized and consolidated"
                          << " | continuous sand geometry retained"
                          << " | temporary DEM support markers removed\n";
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
        for (const auto& [id, node] : sandSupportNodes) {
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const Vec3 current = body->motion.position;

            if (node.isGrain) {
                // The visible skin is the upper envelope of the actual convex
                // grain proxies. Do not sum Gaussian mass blobs: that creates
                // artificial pillars and makes the heap grow without geometry.
                const float radius = std::max(node.influenceRadius, stepX * 0.5f);
                const float radiusSquared = radius * radius;
                const int minGridX = std::clamp(static_cast<int>(
                    std::floor((current.x - radius - sandSurfaceMinX) / stepX)),
                    0, sandSurfaceGridSizeX - 1);
                const int maxGridX = std::clamp(static_cast<int>(
                    std::ceil((current.x + radius - sandSurfaceMinX) / stepX)),
                    0, sandSurfaceGridSizeX - 1);
                const int minGridZ = std::clamp(static_cast<int>(
                    std::floor((current.z - radius - sandSurfaceMinZ) / stepZ)),
                    0, sandSurfaceGridSizeZ - 1);
                const int maxGridZ = std::clamp(static_cast<int>(
                    std::ceil((current.z + radius - sandSurfaceMinZ) / stepZ)),
                    0, sandSurfaceGridSizeZ - 1);
                for (int z = minGridZ; z <= maxGridZ; ++z) {
                    const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                    const float dz = worldZ - current.z;
                    for (int x = minGridX; x <= maxGridX; ++x) {
                        const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                        const float dx = worldX - current.x;
                        const float distanceSquared = dx * dx + dz * dz;
                        if (distanceSquared > radiusSquared) continue;
                        const float capHeight = current.y + std::sqrt(
                            std::max(0.0f, radiusSquared - distanceSquared));
                        float& height = heights[static_cast<std::size_t>(
                            z * sandSurfaceGridSizeX + x)];
                        height = std::max(height, capHeight);
                    }
                }
                continue;
            }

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
                    float& height = heights[static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x)];
                    height = std::max(
                        groundY, height + horizontalTransfer + verticalTransfer);
                }
            }
        }

        // A single compact filter joins adjacent grain caps into a continuous
        // skin. It does not change grain positions, velocities, contacts or mass.
        if (sandGrainPatchActive) {
            constexpr float weights[5] = {
                1.0f / 16.0f, 4.0f / 16.0f, 6.0f / 16.0f,
                4.0f / 16.0f, 1.0f / 16.0f
            };
            std::vector<float> filtered(sampleCount, groundY);
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -2; offset <= 2; ++offset) {
                        const int sx = std::clamp(
                            x + offset, 0, sandSurfaceGridSizeX - 1);
                        sum += heights[static_cast<std::size_t>(
                            z * sandSurfaceGridSizeX + sx)] * weights[offset + 2];
                    }
                    filtered[static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -2; offset <= 2; ++offset) {
                        const int sz = std::clamp(
                            z + offset, 0, sandSurfaceGridSizeZ - 1);
                        sum += heights[static_cast<std::size_t>(
                            sz * sandSurfaceGridSizeX + x)] * weights[offset + 2];
                    }
                    filtered[static_cast<std::size_t>(
                        z * sandSurfaceGridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
        }

        // Do not blur the whole deformation like a viscous fluid. Let only
        // over-steep cells move downslope through a conservative repose solver.
        // Commit ONLY the solver's material-transfer delta to the persistent
        // field. Without this, every rebuild restarted from the same committed
        // surface and the avalanche could never accumulate over time.
        if (!sandGrainPatchActive &&
            sandGranularFlowRemainingSeconds > 0.0f &&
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
        // During an active grain patch, keep its excavated support surface fixed.
        // Rebuilding collision from the grain-derived render skin would make the
        // grains collide with their own reconstructed mass and create feedback.
        if (sandGrainPatchActive) return true;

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
        if (!findSandSurfaceHit(camera.position, direction, hitPoint)) {
            return false;
        }

        // Do not carve a synthetic crater before the grains move. That
        // pre-baked bowl removed far more volume than the real grain patch and
        // was the main cause of the mound losing its shape.
        if (!sandGrainPatchActive || sandSupportNodes.empty()) {
            std::cerr << "[BPSNext] No persistent physical grain heap is active.\n";
            return false;
        }
        // Impact acts on the existing heap. It does not generate a second
        // sparse cloud or pre-carve a synthetic crater into the visible mound.
        sandSupportQuietSeconds = 0.0f;
        constexpr float strikeImpulse = 420.0f;
        constexpr float radialImpulse = 95.0f;

        // Apply impact only to physical grains. Auxiliary support markers
        // have already been retired and cannot steal impulse or collide with
        // the granular material.
        std::vector<std::pair<std::uint64_t, float>> affected;
        affected.reserve(sandSupportNodes.size());
        float weightSum = 0.0f;
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isGrain) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float dx = body->motion.position.x - hitPoint.x;
            const float dy = body->motion.position.y - hitPoint.y;
            const float dz = body->motion.position.z - hitPoint.z;
            const float distanceSquared = dx * dx + dz * dz;
            if (distanceSquared > 0.82f * 0.82f ||
                std::abs(dy) > 0.68f) continue;
            const float weight = std::exp(
                -0.5f * distanceSquared / (0.38f * 0.38f)) *
                std::exp(-0.5f * dy * dy / (0.36f * 0.36f));
            affected.emplace_back(id, weight);
            weightSum += weight;
        }
        if (affected.empty() || weightSum <= 1.0e-6f) return false;

        const Vec3 totalImpulse{
            direction.x * 45.0f,
            -strikeImpulse,
            direction.z * 45.0f
        };
        for (const auto& [id, weight] : affected) {
            const auto* body = sandBridge.findBody(id);
            const auto node = sandSupportNodes.find(id);
            if (body == nullptr || node == sandSupportNodes.end()) continue;
            const float share = weight / weightSum;
            const Vec3 radial{
                body->motion.position.x - hitPoint.x,
                0.0f,
                body->motion.position.z - hitPoint.z
            };
            const Vec3 outward = radial.lengthSquared() > 1.0e-8f
                ? radial.normalized() : Vec3{};
            const Vec3 impulse =
                totalImpulse * share + outward * (radialImpulse * share);
            const Vec3 applicationPoint = body->motion.position +
                outward * (node->second.influenceRadius * 0.65f) -
                Vec3{0.0f, node->second.influenceRadius * 0.20f, 0.0f};
            (void)sandBridge.applyImpulseAtPoint(id, impulse, applicationPoint);
        }

        sandSupportQuietSeconds = 0.0f;
        sandSurfaceRebuildAccumulator = 0.10f;
        rebuildSandSurface();
        updateSandDustRenderData();
        std::cout << "[BPSNext] Aggregate impact at ("
                  << hitPoint.x << ", " << hitPoint.y << ", " << hitPoint.z
                  << ") | live grains=" << sandSupportNodes.size()
                  << " | branch links=" << sandParticles.network().linkCount()
                  << " | unified sand mesh retained\n";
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
            rebuildSandSurface();
            if (!updateSandSurfaceCollision()) {
                std::cerr << "[BPSNext] DEM surface collider refresh failed; simulation paused.\n";
                simulationPaused = true;
            }
            updateSandDustRenderData();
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
                    const float diameter = node.isGrain
                        ? std::max(0.012f, node.influenceRadius * 2.0f)
                        : 0.12f;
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
    std::cout << "[Scene] Legacy SandLab scene + BPSNext convex-grain DEM backend.\n";
    std::cout << "[Input] LMB: localized BPSNext impact/refinement | Free-fly camera: WASD + mouse.\n";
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
