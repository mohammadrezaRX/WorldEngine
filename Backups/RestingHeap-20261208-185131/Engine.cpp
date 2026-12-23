#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/Physics/BPSNext/AdaptiveResolution.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/MergingEngine.hpp"
#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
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
constexpr std::size_t maximumSandParticleCount = 30U;
// Place the game sun in the initial camera's forward sky so it is clearly visible.
constexpr Vec3 sceneSunDirection{0.12f, 0.22f, -0.968f};

using BPSQuaternion = ::yw::physics::bpsnext::Quaternion;

Vec3 rotateBPSVector(const Vec3& value, const BPSQuaternion& orientation) noexcept {
    const Vec3 vectorPart{orientation.x, orientation.y, orientation.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * orientation.w + cross(vectorPart, twiceCross);
}

Vec3 inverseRotateBPSVector(const Vec3& value, const BPSQuaternion& orientation) noexcept {
    return rotateBPSVector(value, BPSQuaternion{
        orientation.w, -orientation.x, -orientation.y, -orientation.z});
}

bool orientBpsGrainToRestingFace(
    ::yw::physics::bpsnext::BPSGeneratedGrain& grain) noexcept {
    const auto& vertices = grain.geometry.vertices();
    const auto& triangles = grain.geometry.triangles();
    float bestAreaSquared = 0.0f;
    Vec3 bestNormal{};

    for (const auto& triangle : triangles) {
        const Vec3 a = vertices[triangle.a];
        const Vec3 b = vertices[triangle.b];
        const Vec3 c = vertices[triangle.c];
        Vec3 normal = cross(b - a, c - a);
        const float areaSquared = normal.lengthSquared();
        if (!std::isfinite(areaSquared) || areaSquared <= bestAreaSquared)
            continue;
        const Vec3 faceCenter = (a + b + c) / 3.0f;
        if (dot(normal, faceCenter) < 0.0f) normal = -normal;
        bestAreaSquared = areaSquared;
        bestNormal = normal.normalized();
    }

    if (bestAreaSquared <= 1.0e-12f ||
        bestNormal.lengthSquared() <= 0.9f) return false;

    const Vec3 worldDown{0.0f, -1.0f, 0.0f};
    const float cosine = std::clamp(dot(bestNormal, worldDown), -1.0f, 1.0f);
    BPSQuaternion orientation;
    if (cosine < -0.9999f) {
        Vec3 axis = cross(bestNormal, {1.0f, 0.0f, 0.0f}).normalized();
        if (axis.lengthSquared() <= 0.9f)
            axis = cross(bestNormal, {0.0f, 0.0f, 1.0f}).normalized();
        orientation = {0.0f, axis.x, axis.y, axis.z};
    } else {
        const Vec3 axis = cross(bestNormal, worldDown);
        orientation = {1.0f + cosine, axis.x, axis.y, axis.z};
        const float length = std::sqrt(
            orientation.w * orientation.w +
            orientation.x * orientation.x +
            orientation.y * orientation.y +
            orientation.z * orientation.z);
        if (!std::isfinite(length) || length <= 1.0e-8f) return false;
        orientation.w /= length;
        orientation.x /= length;
        orientation.y /= length;
        orientation.z /= length;
    }

    grain.state.orientation = orientation;
    grain.state.angularMomentum = {};
    return true;
}

::yw::physics::bpsnext::BPSDemBridgeSettings makeSandBridgeSettings() {
    using namespace ::yw::physics::bpsnext;
    BPSDemBridgeSettings settings;
    settings.simulation.gravity = {0.0f, -9.81f, 0.0f};
    settings.simulation.linearDampingPerSecond = 1.5f;
    settings.simulation.angularDampingPerSecond = 3.0f;
    settings.simulation.speculativeContactDistanceMeters = 0.001f;
    settings.simulation.broadPhase.cellSize = 0.9f;
    settings.simulation.broadPhase.overlapTolerance = 0.001f;
    settings.simulation.solver.velocityIterations = 40U;
    settings.simulation.solver.baumgarteFactor = 0.05f;
    settings.simulation.solver.penetrationSlopMeters = 0.006f;
    settings.simulation.solver.maximumBiasSpeed = 0.5f;
    settings.simulation.solver.enableFriction = true;
    settings.simulation.granularContact.enableRollingResistance = true;
    settings.simulation.granularContact.enableTorsionalResistance = true;
    settings.simulation.granularContact.rollingResistanceCoefficient = 0.08f;
    settings.simulation.granularContact.torsionalResistanceCoefficient = 0.025f;
    settings.simulation.maximumContactCacheAgeFrames = 2U;
    // The initial heap is a low-speed settling scene. CCD remains available in
    // BPSNext and has dedicated tests, but is deliberately not used here until
    // its high-motion edge cases have been calibrated for this grain set.
    settings.simulation.enableContinuousCollisionDetection = false;
    settings.restitution = 0.0f;
    settings.staticFriction = 0.82f;
    settings.dynamicFriction = 0.68f;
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
    ::yw::physics::bpsnext::BPSBranchingEngine sandBranching;
    ::yw::physics::bpsnext::BPSAdaptiveResolutionController sandAdaptiveResolution;
    ::yw::physics::bpsnext::BPSMergingEngine sandMerging;
    std::unordered_map<std::uint64_t, ::yw::physics::bpsnext::ParticleGeometry> sandGeometryById;
    std::map<std::pair<std::uint64_t, std::uint64_t>, std::uint64_t>
        sandMergeCandidateSinceFrame;
    std::uint64_t nextSandParticleId = 1U;
    std::size_t sandMaximumActiveParticles = maximumSandParticleCount;
    ::yw::physics::bpsnext::SimulationStepResult sandLastStepDiagnostics{};
    float sandPhysicsAccumulator = 0.0f;
    float sandMergeCheckAccumulator = 0.0f;
    float debugTitleAccumulator = 0.0f;
    bool bpsDebugEnabled = false;

    World3D world;
    renderer::Camera3D camera;

    std::vector<renderer::MeshVertex3D> sandSurfaceVertices;
    std::vector<renderer::DustRenderInstance> dustRenderInstances;
    float sandSurfaceRebuildAccumulator = 0.0f;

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
    float cameraPitch = -0.18f;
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
        cameraPitch = -0.18f;
        cameraMoveSpeed = 14.0f;
        updateCamera();
    }

    void updateBpsDebugTitle() {
        if (!bpsDebugEnabled) return;

        const auto& network = sandParticles.network();
        const auto& lineage = sandParticles.lineage();
        const auto& simulation = sandBridge.simulationWorld();
        std::size_t dynamicBodies = 0U;
        std::size_t staticBodies = 0U;
        std::size_t sleepingBodies = 0U;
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
        title << "BPS DEBUG [RESTING-HEAP FIX 2026-12-08] | Part " << network.particleCount()
              << '/' << sandMaximumActiveParticles
              << " | Links " << network.linkCount()
              << " | Branch " << lineage.branchEventCount()
              << " | Merge " << lineage.mergeEventCount()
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
        sandParticles.clear();
        sandGeometryById.clear();
        std::cout << "[BPSNext] HARD PARTICLE LIMIT BUILD 2026-12-08 | cap="
                  << maximumSandParticleCount << "\n";
        sandAdaptiveResolution.clear();
        sandMergeCandidateSinceFrame.clear();
        sandPhysicsAccumulator = 0.0f;
        sandMergeCheckAccumulator = 0.0f;
        debugTitleAccumulator = 0.0f;
        sandLastStepDiagnostics = {};
        nextSandParticleId = 1U;

        // Reserve exactly the fixed runtime population. The actual lattice
        // spacing is derived from generated grain bounds after their geometry
        // and mass properties are known; a fixed 0.42 m pitch caused severe
        // initial interpenetration for the largest faceted grains.
        std::vector<Vec3> moundLattice(maximumSandParticleCount);

        BPSGrainPopulationSettings populationSettings;
        populationSettings.firstParticleId = 1U;
        populationSettings.randomSeed = 2466687835447400ULL;
        if (moundLattice.size() != maximumSandParticleCount) {
            std::cerr << "[BPSNext] Initial grain count does not match hard cap.\n";
            return false;
        }
        populationSettings.particleCount = maximumSandParticleCount;
        populationSettings.placementAttemptsPerParticle = 512U;
        populationSettings.materialDensityKgPerM3 = 2650.0f;
        populationSettings.meanEquivalentDiameterMeters = 0.42f;
        populationSettings.diameterCoefficientOfVariation = 0.055f;
        populationSettings.minimumDiameterMeters = 0.39f;
        populationSettings.maximumDiameterMeters = 0.45f;
        populationSettings.boxShapeWeight = 0.0f;
        populationSettings.icosahedronShapeWeight = 0.0f;
        populationSettings.facetedPebbleShapeWeight = 1.0f;
        populationSettings.regionCenter = {0.0f, 1.5f, 0.0f};
        populationSettings.regionHalfExtents = {5.8f, 3.5f, 5.8f};
        populationSettings.minimumSurfaceGapMeters = 0.001f;

        BPSGrainPopulationGenerator generator;
        BPSGrainPopulation population = generator.generate(populationSettings);
        if (!population.valid ||
            population.grains.size() != moundLattice.size()) {
            std::cerr << "[BPSNext] Grain population generation failed; error="
                      << static_cast<int>(population.error)
                      << " failedIndex=" << population.failedParticleIndex << '\n';
            return false;
        }

        float maximumGrainRadius = 0.0f;
        std::vector<float> bottomExtents(population.grains.size(), 0.01f);
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            BPSGeneratedGrain& grain = population.grains[i];
            if (!orientBpsGrainToRestingFace(grain)) {
                std::cerr << "[BPSNext] Could not find a stable resting face for grain "
                          << grain.id << ".\n";
                return false;
            }
            maximumGrainRadius = std::max(
                maximumGrainRadius, grain.boundingRadiusMeters);

            // supportPoint expects a geometry-local direction. Convert world
            // down into that local frame before finding the actual floor point.
            const Vec3 localDown = inverseRotateBPSVector(
                {0.0f, -1.0f, 0.0f}, grain.state.orientation);
            const Vec3 localBottom = grain.geometry.supportPoint(
                localDown, grain.state.solidVolumeM3);
            const Vec3 worldBottom =
                rotateBPSVector(localBottom, grain.state.orientation);
            bottomExtents[i] = std::max(-worldBottom.y, 0.01f);
        }
        if (!std::isfinite(maximumGrainRadius) || maximumGrainRadius <= 0.0f) {
            std::cerr << "[BPSNext] Generated grain bounds are invalid.\n";
            return false;
        }

        // Base grains are separated by their conservative bounding radii.
        // Upper grains are placed at the minimum height that clears all four
        // supporting grains, rather than at an arbitrary layer increment.
        const float spacing = maximumGrainRadius * 2.0f + 0.002f;
        moundLattice.assign(maximumSandParticleCount, {});
        for (int iz = -2; iz <= 2; ++iz) {
            for (int ix = -2; ix <= 2; ++ix) {
                const std::size_t index =
                    static_cast<std::size_t>((iz + 2) * 5 + (ix + 2));
                moundLattice[index] = {
                    static_cast<float>(ix) * spacing,
                    bottomExtents[index] + 0.00025f,
                    static_cast<float>(iz) * spacing
                };
            }
        }

        std::size_t upperIndex = 25U;
        for (int signZ : {-1, 1}) {
            for (int signX : {-1, 1}) {
                const float x = 0.5f * spacing * static_cast<float>(signX);
                const float z = 0.5f * spacing * static_cast<float>(signZ);
                float centerY = -1.0e30f;
                for (int iz = (signZ < 0 ? -1 : 0);
                     iz <= (signZ < 0 ? 0 : 1); ++iz) {
                    for (int ix = (signX < 0 ? -1 : 0);
                         ix <= (signX < 0 ? 0 : 1); ++ix) {
                        const std::size_t supportIndex =
                            static_cast<std::size_t>((iz + 2) * 5 + (ix + 2));
                        const float dx = x - static_cast<float>(ix) * spacing;
                        const float dz = z - static_cast<float>(iz) * spacing;
                        const float sumRadius =
                            population.grains[upperIndex].boundingRadiusMeters +
                            population.grains[supportIndex].boundingRadiusMeters +
                            0.00025f;
                        const float verticalSquared = std::max(
                            sumRadius * sumRadius - dx * dx - dz * dz, 0.0f);
                        centerY = std::max(
                            centerY, moundLattice[supportIndex].y +
                                std::sqrt(verticalSquared));
                    }
                }
                moundLattice[upperIndex++] = {x, centerY, z};
            }
        }

        float topY = -1.0e30f;
        for (std::size_t supportIndex = 25U;
             supportIndex < 29U; ++supportIndex) {
            const float dx = moundLattice[supportIndex].x;
            const float dz = moundLattice[supportIndex].z;
            const float sumRadius =
                population.grains[29U].boundingRadiusMeters +
                population.grains[supportIndex].boundingRadiusMeters +
                0.00025f;
            const float verticalSquared = std::max(
                sumRadius * sumRadius - dx * dx - dz * dz, 0.0f);
            topY = std::max(
                topY, moundLattice[supportIndex].y +
                    std::sqrt(verticalSquared));
        }
        moundLattice[29U] = {0.0f, topY, 0.0f};

        if (moundLattice.size() != population.grains.size()) {
            std::cerr << "[BPSNext] Resting lattice does not match the grain population.\n";
            return false;
        }
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            population.grains[i].state.position = moundLattice[i];
        }
        std::cout << "[BPSNext] Resting heap initialized | pitch=" << spacing
                  << " m | grain count=" << population.grains.size()
                  << " | zero-overlap support placement enabled\n";

        const std::vector<BPSParticleSeed> seeds = population.makeParticleSeeds();
        if (seeds.size() != populationSettings.particleCount ||
            !sandParticles.addInitialParticles(seeds)) {
            std::cerr << "[BPSNext] Initial BPS particle batch registration failed.\n";
            return false;
        }

        sandGeometryById.reserve(population.grains.size() * 2U);
        for (const BPSGeneratedGrain& grain : population.grains) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, grain.id, grain.geometry)) {
                std::cerr << "[BPSNext] Geometry registration failed for particle "
                          << grain.id << ".\n";
                return false;
            }
            sandGeometryById.emplace(grain.id, grain.geometry);
        }
        nextSandParticleId =
            population.grains.back().id + 1U;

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

        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Initial DEM bridge synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            return false;
        }

        std::cout << "[BPSNext] SandLab migrated to convex faceted grains | grains="
                  << population.stats.particleCount << " | mass="
                  << population.stats.totalMassKg << " kg | solid volume="
                  << population.stats.totalSolidVolumeM3 << " m^3\n";
        std::cout << "[BPSNext] DEM bodies=" << sandBridge.bodyCount()
                  << " | static arena bodies=" << sandArena.obstacleCount()
                  << " | fixed step=120 Hz | rolling/torsional resistance enabled\n";
        return true;
    }

    void rebuildSandSurface() {
        struct SurfaceSample final {
            Vec3 position{};
            float radius = 0.0f;
        };

        std::vector<SurfaceSample> samples;
        const auto& simulation = sandBridge.simulationWorld();
        samples.reserve(simulation.bodyCount());
        for (std::size_t i = 0; i < simulation.bodyCount(); ++i) {
            const ::yw::physics::bpsnext::SimulationBody* body =
                simulation.bodyAt(i);
            if (body == nullptr || body->isStatic ||
                !body->motion.massProperties.valid) {
                continue;
            }
            const float radius = body->motion.massProperties.boundingRadiusM;
            if (!std::isfinite(radius) || radius <= 1.0e-5f ||
                !std::isfinite(body->motion.position.x) ||
                !std::isfinite(body->motion.position.y) ||
                !std::isfinite(body->motion.position.z)) {
                continue;
            }
            samples.push_back({body->motion.position, radius});
        }

        sandSurfaceVertices.clear();
        if (samples.empty()) {
            if (!renderer.updateSandSurface(sandSurfaceVertices)) {
                std::cerr << "[BPSNext] Empty surface clear failed.\n";
            }
            return;
        }

        // Keep the reconstruction domain and sampling lattice invariant.
        // Deriving min/max from moving grain centers shifted every vertex on
        // every rebuild, which looked like a travelling wave even when the
        // underlying displacement was tiny.
        constexpr int gridSizeX = 128;
        constexpr int gridSizeZ = 128;
        constexpr float minX = -10.0f;
        constexpr float maxX = 10.0f;
        constexpr float minZ = -10.0f;
        constexpr float maxZ = 10.0f;
        constexpr float extentX = maxX - minX;
        constexpr float extentZ = maxZ - minZ;
        constexpr float stepX = extentX / static_cast<float>(gridSizeX - 1);
        constexpr float stepZ = extentZ / static_cast<float>(gridSizeZ - 1);
        constexpr float groundY = 0.0f;
        std::vector<float> heights(
            static_cast<std::size_t>(gridSizeX * gridSizeZ), groundY);

        for (const SurfaceSample& sample : samples) {
            const float radius = sample.radius;
            const int minGridX = std::max(0, static_cast<int>(
                std::floor((sample.position.x - radius - minX) / stepX)));
            const int maxGridX = std::min(gridSizeX - 1, static_cast<int>(
                std::ceil((sample.position.x + radius - minX) / stepX)));
            const int minGridZ = std::max(0, static_cast<int>(
                std::floor((sample.position.z - radius - minZ) / stepZ)));
            const int maxGridZ = std::min(gridSizeZ - 1, static_cast<int>(
                std::ceil((sample.position.z + radius - minZ) / stepZ)));

            for (int z = minGridZ; z <= maxGridZ; ++z) {
                const float worldZ = minZ + static_cast<float>(z) * stepZ;
                const float dz = (worldZ - sample.position.z) / radius;
                for (int x = minGridX; x <= maxGridX; ++x) {
                    const float worldX = minX + static_cast<float>(x) * stepX;
                    const float dx = (worldX - sample.position.x) / radius;
                    const float radialSquared = dx * dx + dz * dz;
                    if (radialSquared > 1.0f) continue;
                    const float surfaceY = sample.position.y +
                        radius * std::sqrt(std::max(1.0f - radialSquared, 0.0f));
                    float& height =
                        heights[static_cast<std::size_t>(z * gridSizeX + x)];
                    height = std::max(height, surfaceY);
                }
            }
        }

        // Reconstruct the continuous sand skin for the same PBR material path
        // used by the legacy SandLab. This is render-only and never feeds back
        // into BPSNext contact geometry or particle state.
        constexpr int blurRadius = 2;
        constexpr float blurWeights[5] = {
            1.0f / 16.0f, 4.0f / 16.0f, 6.0f / 16.0f,
            4.0f / 16.0f, 1.0f / 16.0f
        };
        std::vector<float> filtered(heights.size(), groundY);
        for (int pass = 0; pass < 3; ++pass) {
            for (int z = 0; z < gridSizeZ; ++z) {
                for (int x = 0; x < gridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -blurRadius; offset <= blurRadius; ++offset) {
                        const int sx = std::clamp(x + offset, 0, gridSizeX - 1);
                        sum += heights[static_cast<std::size_t>(z * gridSizeX + sx)] *
                            blurWeights[offset + blurRadius];
                    }
                    filtered[static_cast<std::size_t>(z * gridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
            for (int z = 0; z < gridSizeZ; ++z) {
                for (int x = 0; x < gridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -blurRadius; offset <= blurRadius; ++offset) {
                        const int sz = std::clamp(z + offset, 0, gridSizeZ - 1);
                        sum += heights[static_cast<std::size_t>(sz * gridSizeX + x)] *
                            blurWeights[offset + blurRadius];
                    }
                    filtered[static_cast<std::size_t>(z * gridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
        }

        sandSurfaceVertices.reserve(
            static_cast<std::size_t>(gridSizeX * gridSizeZ * 6));
        const auto vertexAt = [&](int x, int z) {
            const std::size_t index = static_cast<std::size_t>(z * gridSizeX + x);
            const float left = heights[static_cast<std::size_t>(
                z * gridSizeX + std::max(0, x - 1))];
            const float right = heights[static_cast<std::size_t>(
                z * gridSizeX + std::min(gridSizeX - 1, x + 1))];
            const float back = heights[static_cast<std::size_t>(
                std::max(0, z - 1) * gridSizeX + x)];
            const float front = heights[static_cast<std::size_t>(
                std::min(gridSizeZ - 1, z + 1) * gridSizeX + x)];
            const Vec3 normal = Vec3{
                -(right - left) / (2.0f * stepX), 1.0f,
                -(front - back) / (2.0f * stepZ)}.normalized();
            const float px = minX + static_cast<float>(x) * stepX;
            const float pz = minZ + static_cast<float>(z) * stepZ;
            return renderer::MeshVertex3D{
                {px, heights[index] + 0.004f, pz},
                normal, {px * 3.5f, pz * 3.5f}
            };
        };

        for (int z = 0; z < gridSizeZ - 1; ++z) {
            for (int x = 0; x < gridSizeX - 1; ++x) {
                const std::size_t index = static_cast<std::size_t>(z * gridSizeX + x);
                const float maximum = std::max({
                    heights[index], heights[index + 1],
                    heights[index + gridSizeX],
                    heights[index + gridSizeX + 1]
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
            std::cerr << "[BPSNext] Continuous surface upload failed.\n";
        }
    }
    void updateSandDustRenderData() {
        // BPSNext has no fake dust inventory. Keep the existing renderer path
        // explicitly empty until a mass-conserving dust transfer model exists.
        dustRenderInstances.clear();
        (void)renderer.updateDustInstances(dustRenderInstances);
    }

    void updateSandMerging() {
        using namespace ::yw::physics::bpsnext;

        const bool overBudget =
            sandParticles.network().particleCount() > sandMaximumActiveParticles;

        BPSMergeSettings settings;
        settings.maximumRelativeSpeedMPerS = 0.045f;
        settings.maximumDensityRelativeDifference = 0.12f;
        // The initial packed lattice uses ~0.54 m center spacing and
        // ~0.42 m equivalent diameters. 1.15 rejected every resting pair
        // before the quiet-time rule could even be considered.
        settings.maximumCenterDistanceScale = 1.35f;
        settings.distanceSkinMeters = 0.012f;
        settings.maximumRecentNormalImpulseNs = 0.08f;
        settings.maximumAccelerationMPerS2 = 0.75f;
        settings.maximumRecentContactCount = 0U;

        if (!sandParticles.network().rebuildSpatialLinks()) {
            std::cerr << "[BPSNext] Spatial-link refresh failed before merge scan.\n";
            simulationPaused = true;
            return;
        }
        const BPSMergeCandidateList candidateList =
            sandMerging.findCandidates(sandParticles.network(), {}, settings);
        if (!candidateList.valid) {
            std::cerr << "[BPSNext] Merge candidate scan rejected the particle network; error="
                      << static_cast<int>(candidateList.error) << '\n';
            return;
        }

        // Requiring the same quiet neighbor pair to remain eligible for two
        // seconds prevents one low-speed frame from triggering coarsening.
        // The current SimulationWorld exposes aggregate contact telemetry,
        // not per-particle contact history, so eligibility is intentionally
        // conservative and also requires very low relative linear speed.
        constexpr std::uint64_t requiredQuietFrames = 240U;
        const std::uint64_t frame = sandBridge.frameIndex();
        std::map<std::pair<std::uint64_t, std::uint64_t>, bool> seenCandidates;

        for (const BPSMergeCandidate& candidate : candidateList.candidates) {
            const auto key = std::make_pair(
                candidate.particleAId, candidate.particleBId);
            seenCandidates.emplace(key, true);

            auto [sinceIt, inserted] =
                sandMergeCandidateSinceFrame.try_emplace(key, frame);
            (void)inserted;
            if (frame < sinceIt->second ||
                frame - sinceIt->second < requiredQuietFrames) {
                continue;
            }

            const auto geometryA = sandGeometryById.find(candidate.particleAId);
            const auto geometryB = sandGeometryById.find(candidate.particleBId);
            if (geometryA == sandGeometryById.end() ||
                geometryB == sandGeometryById.end() ||
                nextSandParticleId >=
                    std::numeric_limits<std::uint64_t>::max() - 1U) {
                sinceIt->second = frame;
                continue;
            }

            const BPSMergeResult merge = sandMerging.merge(
                sandParticles,
                candidate.particleAId,
                candidate.particleBId,
                nextSandParticleId,
                geometryA->second,
                geometryB->second,
                {},
                settings);
            if (!merge.valid) {
                // A failed energy/geometry check is retried only after another
                // quiet interval; it must never be forced through the solver.
                sinceIt->second = frame;
                continue;
            }

            // The BPS network/lineage commit has happened. If the DEM bridge
            // cannot adopt and synchronize the merged geometry, stop stepping
            // rather than leaving the physical and spatial states divergent.
            if (!sandBridge.adoptMergeResult(merge, sandParticles)) {
                std::cerr << "[BPSNext] BPS merge committed but DEM adoption failed; simulation paused.\n";
                simulationPaused = true;
                return;
            }
            const BPSDemBridgeError syncError =
                sandBridge.synchronize(sandParticles);
            if (syncError != BPSDemBridgeError::None) {
                std::cerr << "[BPSNext] DEM synchronization after merge failed; error="
                          << static_cast<int>(syncError)
                          << " | simulation paused.\n";
                simulationPaused = true;
                return;
            }

            sandGeometryById.erase(candidate.particleAId);
            sandGeometryById.erase(candidate.particleBId);
            sandGeometryById.emplace(merge.mergedId, merge.geometry);
            ++nextSandParticleId;
            // Retire only quiet-pair timers involving the two consumed IDs.
            // Other still-eligible pairs keep their full quiet history, so a
            // large over-budget population can coarsen without restarting a
            // two-second wait after every single merge.
            for (auto it = sandMergeCandidateSinceFrame.begin();
                 it != sandMergeCandidateSinceFrame.end();) {
                if (it->first.first == candidate.particleAId ||
                    it->first.second == candidate.particleAId ||
                    it->first.first == candidate.particleBId ||
                    it->first.second == candidate.particleBId) {
                    it = sandMergeCandidateSinceFrame.erase(it);
                } else {
                    ++it;
                }
            }

            std::cout << (overBudget
                ? "[BPSNext] Budget coarsening merge: "
                : "[BPSNext] Quiet merge: ")
                      << candidate.particleAId << " + "
                      << candidate.particleBId << " -> " << merge.mergedId
                      << " | active particles="
                      << sandParticles.network().particleCount()
                      << " | mass=" << merge.metrics.totalMassKg
                      << " kg | dissipated energy="
                      << merge.metrics.dissipatedKineticEnergyJ << " J\n";

            rebuildSandSurface();
            updateSandDustRenderData();
            return; // At most one merge per evaluation; refresh neighborhoods first.
        }

        for (auto it = sandMergeCandidateSinceFrame.begin();
             it != sandMergeCandidateSinceFrame.end();) {
            if (!seenCandidates.contains(it->first)) {
                it = sandMergeCandidateSinceFrame.erase(it);
            } else {
                ++it;
            }
        }
    }

    [[nodiscard]] bool trySandImpact() {
        using namespace ::yw::physics::bpsnext;
        if (!sandParticles.network().rebuildSpatialLinks()) {
            std::cerr << "[BPSNext] Spatial-link refresh failed before impact.\n";
            return false;
        }
        const Vec3 direction = screenRay(
            static_cast<float>(windowWidth) * 0.5f,
            static_cast<float>(windowHeight) * 0.5f);
        const auto& simulation = sandBridge.simulationWorld();

        float closestDistance = std::numeric_limits<float>::max();
        std::uint64_t closestBodyId = 0U;
        Vec3 hitPoint{};

        for (std::size_t i = 0; i < simulation.bodyCount(); ++i) {
            const SimulationBody* body = simulation.bodyAt(i);
            if (body == nullptr || body->isStatic || body->geometry == nullptr ||
                !body->geometry->valid() || !body->motion.massProperties.valid) {
                continue;
            }

            const float scale = body->motion.massProperties.uniformScale;
            if (!std::isfinite(scale) || scale <= 0.0f) continue;
            const Vec3 localOrigin = inverseRotateBPSVector(
                camera.position - body->motion.position,
                body->motion.orientation);
            const Vec3 localDirection = inverseRotateBPSVector(
                direction, body->motion.orientation);

            const auto& vertices = body->geometry->vertices();
            if (vertices.empty()) continue;
            Vec3 boundsMin = vertices.front() * scale;
            Vec3 boundsMax = boundsMin;
            for (const Vec3& vertex : vertices) {
                const Vec3 scaled = vertex * scale;
                boundsMin.x = std::min(boundsMin.x, scaled.x);
                boundsMin.y = std::min(boundsMin.y, scaled.y);
                boundsMin.z = std::min(boundsMin.z, scaled.z);
                boundsMax.x = std::max(boundsMax.x, scaled.x);
                boundsMax.y = std::max(boundsMax.y, scaled.y);
                boundsMax.z = std::max(boundsMax.z, scaled.z);
            }

            float nearDistance = 0.0f;
            float farDistance = closestDistance;
            bool intersectsBounds = true;
            for (int axis = 0; axis < 3; ++axis) {
                const auto component = [axis](const Vec3& value) {
                    return axis == 0 ? value.x : (axis == 1 ? value.y : value.z);
                };
                const float origin = component(localOrigin);
                const float ray = component(localDirection);
                const float minimum = component(boundsMin);
                const float maximum = component(boundsMax);
                if (std::abs(ray) <= 1.0e-8f) {
                    if (origin < minimum || origin > maximum) {
                        intersectsBounds = false;
                        break;
                    }
                    continue;
                }
                float first = (minimum - origin) / ray;
                float second = (maximum - origin) / ray;
                if (first > second) std::swap(first, second);
                nearDistance = std::max(nearDistance, first);
                farDistance = std::min(farDistance, second);
                if (nearDistance > farDistance) {
                    intersectsBounds = false;
                    break;
                }
            }

            if (intersectsBounds && farDistance >= 0.0f &&
                nearDistance < closestDistance) {
                closestDistance = nearDistance;
                closestBodyId = body->id;
                hitPoint = camera.position + direction * nearDistance;
            }
        }

        if (closestBodyId == 0U) return false;

        constexpr float toolStrikeImpulse = 80.0f;
        const Vec3 impactImpulse =
            direction * toolStrikeImpulse + Vec3{0.0f, 16.0f, 0.0f};
        if (!sandBridge.applyImpulseAtPoint(
                closestBodyId, impactImpulse, hitPoint)) {
            return false;
        }

        // Impact is the first adaptive-resolution signal for the new backend.
        // Only one local split is allowed per strike; the branching operation
        // conserves mass and linear/angular momentum and returns real convex
        // child meshes, which the bridge adopts before the next DEM step.
        BPSAdaptiveResolutionSettings adaptiveSettings;
        adaptiveSettings.maximumActiveParticles = sandMaximumActiveParticles;
        adaptiveSettings.maximumSplitsPerEvaluation = 1U;
        adaptiveSettings.cooldownFrames = 20U;
        adaptiveSettings.minimumScoreToSplit = 0.15f;
        adaptiveSettings.minimumEquivalentDiameterMeters = 0.16f;
        adaptiveSettings.weightImpact = 1.0f;
        adaptiveSettings.weightContact = 0.0f;
        adaptiveSettings.weightAcceleration = 0.0f;
        adaptiveSettings.weightShear = 0.0f;
        adaptiveSettings.weightTangential = 0.0f;

        const SimulationBody* hitBody =
            simulation.findBody(closestBodyId);
        const float influenceRadius = hitBody != nullptr
            ? std::max(hitBody->motion.massProperties.boundingRadiusM * 2.5f, 0.5f)
            : 0.75f;
        const std::vector<BPSAdaptiveImpactSource> impactSources{
            {hitPoint, influenceRadius, 1.0f}
        };
        BPSAdaptiveResolutionPlan plan = sandAdaptiveResolution.evaluate(
            sandParticles.network(), {}, impactSources,
            sandBridge.frameIndex(), adaptiveSettings);

        std::size_t branchCount = 0U;
        for (const std::uint64_t particleId : plan.splitParticleIds) {
            if (sandParticles.network().particleCount() >=
                maximumSandParticleCount) {
                break;
            }
            const auto geometryIt = sandGeometryById.find(particleId);
            const BPSNetworkParticle* particle =
                sandParticles.findParticle(particleId);
            if (geometryIt == sandGeometryById.end() || particle == nullptr ||
                nextSandParticleId >=
                    std::numeric_limits<std::uint64_t>::max() - 1U) {
                continue;
            }

            const Vec3 splitNormalLocal = inverseRotateBPSVector(
                direction, particle->state.orientation).normalized();
            BPSBranchResult branch = sandBranching.branch(
                sandParticles, particleId, geometryIt->second,
                nextSandParticleId, nextSandParticleId + 1U,
                splitNormalLocal, 0.5f);
            if (!branch.valid) {
                std::cerr << "[BPSNext] Local refinement rejected; branch error="
                          << static_cast<int>(branch.error) << '\n';
                continue;
            }
            if (!sandBridge.adoptBranchResult(branch, sandParticles)) {
                std::cerr << "[BPSNext] Branch committed but DEM bridge rejected "
                             "the child geometry; simulation paused to protect state.\n";
                simulationPaused = true;
                return false;
            }

            for (const BPSBranchChild& child : branch.children) {
                sandGeometryById.emplace(child.id, child.geometry);
            }
            sandGeometryById.erase(particleId);
            nextSandParticleId += 2U;
            sandAdaptiveResolution.notifyBranched(
                particleId, sandBridge.frameIndex());
            ++branchCount;
        }

        rebuildSandSurface();
        updateSandDustRenderData();
        std::cout << "[BPSNext] Local impact at (" << hitPoint.x << ", "
                  << hitPoint.y << ", " << hitPoint.z << ") | hit particle="
                  << closestBodyId << " | active grains="
                  << sandParticles.network().particleCount()
                  << " | local branch operations=" << branchCount << '\n';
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
                    std::cout << "[BPS DEBUG] Enabled. Live counters are shown in the window title.\n";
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

        const bool overParticleBudget =
            sandParticles.network().particleCount() > sandMaximumActiveParticles;
        const float mergeCheckInterval = overParticleBudget ? 0.10f : 0.50f;
        sandMergeCheckAccumulator += safeDelta;
        if (sandMergeCheckAccumulator >= mergeCheckInterval) {
            sandMergeCheckAccumulator -= mergeCheckInterval;
            updateSandMerging();
        }

        sandSurfaceRebuildAccumulator += safeDelta;
        if (sandSurfaceRebuildAccumulator >= 0.10f) {
            rebuildSandSurface();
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
