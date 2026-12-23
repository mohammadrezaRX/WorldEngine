#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

using yw::Vec3;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::SimulationWorld;
using yw::physics::bpsnext::SimulationWorldSettings;
using yw::physics::bpsnext::Triangle;

namespace {

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
    {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
    {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2}
}};

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

bool makeBox(ParticleGeometry& box, float width, float height, float depth) {
    const float x = 0.5f * width;
    const float y = 0.5f * height;
    const float z = 0.5f * depth;
    std::vector<Vec3> vertices{
        {-x,-y,-z}, {x,-y,-z}, {x,y,-z}, {-x,y,-z},
        {-x,-y,z}, {x,-y,z}, {x,y,z}, {-x,y,z}
    };
    return box.buildConvex(std::move(vertices),
        std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()));
}

SimulationWorldSettings validationSettings() {
    SimulationWorldSettings settings;
    settings.gravity = {0.0f, -9.81f, 0.0f};
    settings.broadPhase.cellSize = 1.0f;
    settings.broadPhase.maximumCellsPerProxy = 512U;
    settings.solver.velocityIterations = 32U;
    settings.solver.baumgarteFactor = 0.2f;
    settings.solver.penetrationSlopMeters = 0.003f;
    settings.solver.maximumBiasSpeed = 2.0f;
    settings.solver.enableFriction = true;
    return settings;
}

double translationalEnergy(const SimulationWorld& world) {
    double energy = 0.0;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const auto* body = world.bodyAt(i);
        if (body == nullptr || body->isStatic) continue;
        const Vec3 v = body->motion.linearVelocity;
        energy += 0.5 * body->motion.massProperties.massKg *
            static_cast<double>(v.lengthSquared());
        energy += body->motion.massProperties.rotationalKineticEnergy(
            body->motion.angularVelocity);
    }
    return energy;
}

Vec3 totalMomentum(const SimulationWorld& world) {
    Vec3 momentum{};
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const auto* body = world.bodyAt(i);
        if (body == nullptr || body->isStatic) continue;
        momentum += body->motion.linearVelocity *
            body->motion.massProperties.massKg;
    }
    return momentum;
}

double vecDistance(const Vec3& a, const Vec3& b) {
    return static_cast<double>((a - b).length());
}

int validateFreeFlightConservation(const ParticleGeometry& unitCube) {
    auto settings = validationSettings();
    settings.gravity = {};
    SimulationWorld world(settings);

    if (!world.addDynamicBody(1U, unitCube, {-20,0,0}, 2.0f, 1.0f,
            {}, {0.3f,-0.2f,0.1f}, {0.4f,0.2f,0.1f}) ||
        !world.addDynamicBody(2U, unitCube, {20,0,0}, 3.0f, 2.0f,
            {}, {-0.1f,0.15f,-0.05f}, {-0.2f,0.3f,0.1f})) {
        return fail("free-flight bodies are created");
    }

    const Vec3 momentumBefore = totalMomentum(world);
    const double energyBefore = translationalEnergy(world);
    constexpr float dt = 1.0f / 120.0f;
    constexpr int frames = 120;

    for (int i = 0; i < frames; ++i) {
        const auto step = world.step(dt);
        if (!step.valid || step.confirmedContacts != 0U)
            return fail("free-flight steps stay valid without contacts");
    }

    const Vec3 momentumAfter = totalMomentum(world);
    const double energyAfter = translationalEnergy(world);
    const auto* first = world.findBody(1U);
    const auto* second = world.findBody(2U);
    if (first == nullptr || second == nullptr ||
        vecDistance(momentumBefore, momentumAfter) > 1.0e-5 ||
        !near(energyBefore, energyAfter, 1.0e-5) ||
        !near(first->motion.position.x, -19.7, 2.0e-4) ||
        !near(second->motion.position.x, 19.9, 2.0e-4)) {
        return fail("linear momentum, kinetic energy and free-flight displacement are conserved");
    }

    std::cout << "FREE_FLIGHT energyBefore=" << energyBefore
              << " energyAfter=" << energyAfter
              << " momentumError=" << vecDistance(momentumBefore, momentumAfter)
              << '\n';
    return 0;
}

int validateGranularPile(const ParticleGeometry& grain) {
    ParticleGeometry floor;
    if (!makeBox(floor, 8.0f, 1.0f, 8.0f))
        return fail("pile support geometry builds");

    auto settings = validationSettings();
    settings.gravity = {0.0f, -9.81f, 0.0f};
    // A granular pile is dissipative, unlike the free-flight conservation
    // fixture. Use the same physically-granular contact ingredients validated
    // by the resting-heap diagnostic: rolling/torsional resistance, zero bounce,
    // and enough damping for solver residuals to settle instead of accumulating
    // into lateral bottom-layer drift.
    settings.linearDampingPerSecond = 1.5f;
    settings.angularDampingPerSecond = 3.0f;
    settings.solver.baumgarteFactor = 0.05f;
    settings.solver.penetrationSlopMeters = 0.006f;
    settings.solver.maximumBiasSpeed = 0.5f;
    settings.granularContact.enableRollingResistance = true;
    settings.granularContact.enableTorsionalResistance = true;
    settings.granularContact.rollingResistanceCoefficient = 0.08f;
    settings.granularContact.torsionalResistanceCoefficient = 0.025f;
    settings.solver.velocityIterations = 48U;
    SimulationWorld world(settings);

    if (!world.addStaticBody(1U, floor, {0.0f,-0.5f,0.0f},
            64.0f, {}, 0.0f, 0.8f, 0.6f)) {
        return fail("pile support is created");
    }

    std::uint64_t id = 10U;
    std::size_t dynamicCount = 0U;
    auto addLayer = [&](int halfCount, float y, float spacing) -> bool {
        for (int x = -halfCount; x <= halfCount; ++x) {
            for (int z = -halfCount; z <= halfCount; ++z) {
                // Exact touching lattice: artificial jitter created initial
                // overlaps/gaps and injected unwanted lateral separation impulses.
                const Vec3 position{
                    static_cast<float>(x) * spacing,
                    y,
                    static_cast<float>(z) * spacing
                };
                if (!world.addDynamicBody(id++, grain, position, 1.0f, 1.0f,
                        {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
                    return false;
                }
                ++dynamicCount;
            }
        }
        return true;
    };

    // 5x5 base + 3x3 middle + four supported side extensions + one top:
    // 25 + 9 + 4 + 1 = 39 convex bodies. Every upper grain has a direct
    // support below; avoid a corner-balanced cap that intentionally collapses.
    if (!addLayer(2, 0.50f, 1.0f) ||
        !addLayer(1, 1.50f, 1.0f)) {
        return fail("lower pile layers are created");
    }
    constexpr std::array<Vec3, 4> sideSupports{{
        {2.0f,1.50f,0.0f}, {-2.0f,1.50f,0.0f},
        {0.0f,1.50f,2.0f}, {0.0f,1.50f,-2.0f}
    }};
    for (const Vec3& position : sideSupports) {
        if (!world.addDynamicBody(id++, grain, position, 1.0f, 1.0f,
                {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
            return fail("supported side grain is created");
        }
        ++dynamicCount;
    }
    if (!world.addDynamicBody(id++, grain, {0.0f,2.50f,0.0f},
            1.0f, 1.0f, {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
        return fail("top grain is created");
    }
    ++dynamicCount;

    constexpr float dt = 1.0f / 120.0f;
    constexpr int frames = 600;
    std::size_t totalNarrowPhase = 0U;
    std::size_t totalInvalidPairs = 0U;
    std::size_t totalTouchingPairs = 0U;
    std::size_t totalWarmStarted = 0U;
    float maximumPenetration = 0.0f;
    float epaAtMaximumManifoldDepth = 0.0f;
    std::uint64_t maximumPenetrationBodyA = 0U;
    std::uint64_t maximumPenetrationBodyB = 0U;
    std::uint64_t maximumPenetrationFrame = 0U;
    std::vector<Vec3> peakPositions;
    std::vector<yw::physics::bpsnext::Quaternion> peakOrientations;
    float peakInputSpeed = 0.0f;
    std::uint64_t peakInputSpeedBody = 0U;
    float maximumObservedSpeed = 0.0f;
    float peakInputAngularSpeed = 0.0f;
    float maximumObservedAngularSpeed = 0.0f;
    std::uint64_t maximumObservedSpeedFrame = 0U;
    std::uint64_t maximumObservedSpeedBody = 0U;
    double simulationMilliseconds = 0.0;

    const auto start = std::chrono::steady_clock::now();
    for (int frame = 0; frame < frames; ++frame) {
        float frameInputSpeed = 0.0f;
        float frameInputAngularSpeed = 0.0f;
        std::uint64_t frameInputSpeedBody = 0U;
        for (std::size_t bodyIndex = 0; bodyIndex < world.bodyCount(); ++bodyIndex) {
            const auto* body = world.bodyAt(bodyIndex);
            if (body == nullptr || body->isStatic) continue;
            const float speed = body->motion.linearVelocity.length();
            frameInputAngularSpeed = std::max(
                frameInputAngularSpeed, body->motion.angularVelocity.length());
            if (speed > frameInputSpeed) {
                frameInputSpeed = speed;
                frameInputSpeedBody = body->id;
            }
        }
        const auto step = world.step(dt);
        if (!step.valid) return fail("multi-grain simulation remains valid for 600 steps");
        totalNarrowPhase += step.narrowPhaseTests;
        totalInvalidPairs += step.invalidNarrowPhasePairs;
        totalTouchingPairs += step.touchingPairs;
        totalWarmStarted += step.warmStartedPoints;
        maximumObservedAngularSpeed = std::max(
            maximumObservedAngularSpeed, frameInputAngularSpeed);
        if (frameInputSpeed > maximumObservedSpeed) {
            maximumObservedSpeed = frameInputSpeed;
            maximumObservedSpeedFrame = static_cast<std::uint64_t>(frame + 1);
            maximumObservedSpeedBody = frameInputSpeedBody;
        }
        if (step.maximumPenetrationDepth > maximumPenetration) {
            maximumPenetration = step.maximumPenetrationDepth;
            epaAtMaximumManifoldDepth = step.epaPenetrationAtMaximumManifoldDepth;
            maximumPenetrationBodyA = step.maximumPenetrationBodyA;
            maximumPenetrationBodyB = step.maximumPenetrationBodyB;
            maximumPenetrationFrame = static_cast<std::uint64_t>(frame + 1);
            peakInputSpeed = frameInputSpeed;
            peakInputAngularSpeed = frameInputAngularSpeed;
            peakInputSpeedBody = frameInputSpeedBody;
            peakPositions.clear();
            peakOrientations.clear();
            for (std::size_t bodyIndex = 0; bodyIndex < world.bodyCount(); ++bodyIndex) {
                const auto* body = world.bodyAt(bodyIndex);
                peakPositions.push_back(body->motion.position);
                peakOrientations.push_back(body->motion.orientation);
            }
        }
    }
    simulationMilliseconds = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();

    float maximumFinalSpeed = 0.0f;
    float lowestCenterY = 1.0e9f;
    float maximumBottomLayerHorizontalDrift = 0.0f;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const auto* body = world.bodyAt(i);
        if (body == nullptr || body->isStatic) continue;
        const Vec3 velocity = body->motion.linearVelocity;
        if (!std::isfinite(body->motion.position.y) ||
            !std::isfinite(velocity.lengthSquared())) {
            return fail("pile states remain finite");
        }
        maximumFinalSpeed = std::max(maximumFinalSpeed, velocity.length());
        lowestCenterY = std::min(lowestCenterY, body->motion.position.y);
        if (body->id >= 10U && body->id <= 34U) {
            const int index = static_cast<int>(body->id - 10U);
            const float initialX = static_cast<float>(index / 5 - 2);
            const float initialZ = static_cast<float>(index % 5 - 2);
            const float dx = body->motion.position.x - initialX;
            const float dz = body->motion.position.z - initialZ;
            maximumBottomLayerHorizontalDrift = std::max(
                maximumBottomLayerHorizontalDrift, std::sqrt(dx * dx + dz * dz));
        }
    }

    float largestPeakPairPenetration = 0.0f;
    float largestPeakManifoldPenetration = 0.0f;
    float peakManifoldEpaPenetration = 0.0f;
    std::uint64_t peakManifoldA = 0U;
    std::uint64_t peakManifoldB = 0U;
    std::uint64_t peakOverlapA = 0U;
    std::uint64_t peakOverlapB = 0U;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const auto* a = world.bodyAt(i);
        if (a == nullptr) continue;
        for (std::size_t j = i + 1; j < world.bodyCount(); ++j) {
            const auto* b = world.bodyAt(j);
            if (b == nullptr) continue;
            const yw::physics::bpsnext::ConvexInstance shapeA{
                a->geometry, peakPositions[i], peakOrientations[i], a->solidVolumeM3};
            const yw::physics::bpsnext::ConvexInstance shapeB{
                b->geometry, peakPositions[j], peakOrientations[j], b->solidVolumeM3};
            const auto collision = yw::physics::bpsnext::collideConvex(
                shapeA, shapeB, settings.narrowPhase);
            if (collision.validInput && collision.converged &&
                collision.intersecting && collision.penetrationValid) {
                if (collision.penetrationDepth > largestPeakPairPenetration) {
                    largestPeakPairPenetration = collision.penetrationDepth;
                    peakOverlapA = a->id;
                    peakOverlapB = b->id;
                }
                const auto manifold = yw::physics::bpsnext::buildContactManifold(
                    shapeA, shapeB, collision, settings.manifold);
                if (manifold.valid &&
                    manifold.penetrationDepth > largestPeakManifoldPenetration) {
                    largestPeakManifoldPenetration = manifold.penetrationDepth;
                    peakManifoldEpaPenetration = collision.penetrationDepth;
                    peakManifoldA = a->id;
                    peakManifoldB = b->id;
                }
            }
        }
    }

    float largestFinalPairPenetration = 0.0f;
    std::uint64_t finalOverlapA = 0U;
    std::uint64_t finalOverlapB = 0U;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const auto* a = world.bodyAt(i);
        if (a == nullptr) continue;
        for (std::size_t j = i + 1; j < world.bodyCount(); ++j) {
            const auto* b = world.bodyAt(j);
            if (b == nullptr) continue;
            const yw::physics::bpsnext::ConvexInstance shapeA{
                a->geometry, a->motion.position, a->motion.orientation,
                a->solidVolumeM3};
            const yw::physics::bpsnext::ConvexInstance shapeB{
                b->geometry, b->motion.position, b->motion.orientation,
                b->solidVolumeM3};
            const auto collision = yw::physics::bpsnext::collideConvex(
                shapeA, shapeB, settings.narrowPhase);
            if (collision.validInput && collision.converged &&
                collision.intersecting && collision.penetrationValid &&
                collision.penetrationDepth > largestFinalPairPenetration) {
                largestFinalPairPenetration = collision.penetrationDepth;
                finalOverlapA = a->id;
                finalOverlapB = b->id;
            }
        }
    }

    std::cout << "PILE bodies=" << dynamicCount
              << " frames=" << frames
              << " narrowPhaseTests=" << totalNarrowPhase
              << " invalidPairs=" << totalInvalidPairs
              << " zeroDepthTouchPairs=" << totalTouchingPairs
              << " warmStartedPoints=" << totalWarmStarted
              << " maxPenetration=" << maximumPenetration
              << " maxPenFrame=" << maximumPenetrationFrame
              << " maxManifoldPair=" << maximumPenetrationBodyA << "," << maximumPenetrationBodyB
              << " epaAtMaxManifold=" << epaAtMaximumManifoldDepth
              << " peakInputSpeed=" << peakInputSpeed
              << " peakInputAngularSpeed=" << peakInputAngularSpeed
              << " maxObservedAngularSpeed=" << maximumObservedAngularSpeed
              << " peakInputBody=" << peakInputSpeedBody
              << " maxObservedSpeed=" << maximumObservedSpeed
              << " maxSpeedFrame=" << maximumObservedSpeedFrame
              << " maxSpeedBody=" << maximumObservedSpeedBody
              << " peakStatePairPenetration=" << largestPeakPairPenetration
              << " peakPairIds=" << peakOverlapA << "," << peakOverlapB
              << " peakManifoldPenetration=" << largestPeakManifoldPenetration
              << " peakManifoldEpaDepth=" << peakManifoldEpaPenetration
              << " peakManifoldIds=" << peakManifoldA << "," << peakManifoldB
              << " finalPairPenetration=" << largestFinalPairPenetration
              << " finalPairIds=" << finalOverlapA << "," << finalOverlapB
              << " lowestCenterY=" << lowestCenterY
              << " maxFinalSpeed=" << maximumFinalSpeed
              << " maxBottomLayerDrift=" << maximumBottomLayerHorizontalDrift
              << " elapsedMs=" << simulationMilliseconds
              << " msPerStep=" << (simulationMilliseconds / frames)
              << '\n';

    if (dynamicCount != 39U || world.bodyCount() != dynamicCount + 1U ||
        totalNarrowPhase == 0U || totalWarmStarted == 0U ||
        totalInvalidPairs > std::max<std::size_t>(1U, totalNarrowPhase / 1000U) ||
        lowestCenterY < -0.05f || maximumPenetration > 0.03f ||
        largestFinalPairPenetration > 0.02f ||
        maximumFinalSpeed > 0.05f ||
        maximumBottomLayerHorizontalDrift > 0.03f) {
        return fail("pile has bounded penetration, bounded bottom-layer drift and a bounded final speed");
    }
    return 0;
}

int validateBroadPhaseScaling(const ParticleGeometry& unitCube) {
    auto settings = validationSettings();
    settings.gravity = {};
    settings.broadPhase.cellSize = 1.0f;
    SimulationWorld world(settings);

    constexpr int side = 20;
    constexpr int bodyCount = side * side;
    for (int z = 0; z < side; ++z) {
        for (int x = 0; x < side; ++x) {
            const std::uint64_t id = static_cast<std::uint64_t>(1 + z * side + x);
            if (!world.addDynamicBody(id, unitCube,
                    {static_cast<float>(x) * 3.0f, 0.0f,
                     static_cast<float>(z) * 3.0f},
                    1.0f, 1.0f)) {
                return fail("400-body broad-phase scene is created");
            }
        }
    }

    const auto start = std::chrono::steady_clock::now();
    const auto step = world.step(1.0f / 60.0f);
    const double elapsedMs = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    std::cout << "BROAD_PHASE bodies=" << bodyCount
              << " rawPairChecks=" << step.broadPhase.rawPairChecks
              << " allPairs=" << (static_cast<std::size_t>(bodyCount) *
                  static_cast<std::size_t>(bodyCount - 1) / 2U)
              << " candidates=" << step.broadPhase.candidatePairs
              << " occupiedCells=" << step.broadPhase.occupiedCells
              << " elapsedMs=" << elapsedMs << '\n';

    if (!step.valid || step.bodyCount != static_cast<std::size_t>(bodyCount) ||
        step.broadPhase.validProxies != static_cast<std::size_t>(bodyCount) ||
        step.broadPhase.candidatePairs != 0U ||
        step.broadPhase.rawPairChecks >=
            static_cast<std::size_t>(bodyCount) *
            static_cast<std::size_t>(bodyCount - 1) / 2U) {
        return fail("spatial hash avoids an all-pairs scan for a dispersed 400-body scene");
    }
    return 0;
}

int validateContinuousCollisionDetection(
    const ParticleGeometry& projectile,
    const ParticleGeometry& wall) {
    auto settings = validationSettings();
    settings.gravity = {};
    settings.ccdMotionThreshold = 0.1f;

    // A fast, non-bouncing projectile must stop at the near face of a thin wall.
    SimulationWorld stoppingWorld(settings);
    if (!stoppingWorld.addStaticBody(1U, wall, {0,0,0}, 3.2f) ||
        !stoppingWorld.addDynamicBody(2U, projectile, {-5,0,0},
            1.0f, 0.015625f, {}, {1000.0f,0.0f,0.0f})) {
        return fail("high-speed CCD stopping bodies are created");
    }

    const auto stoppingStep = stoppingWorld.step(0.01f);
    const auto* stopped = stoppingWorld.findBody(2U);
    if (!stoppingStep.valid || stopped == nullptr) {
        return fail("high-speed CCD stopping step completes");
    }

    const float stoppedX = stopped->motion.position.x;
    const float stoppedSpeed = stopped->motion.linearVelocity.x;
    const bool stoppedBeforeWall =
        stoppingStep.ccdImpacts == 1U &&
        stoppedX < -0.20f && stoppedX > -0.30f &&
        std::abs(stoppedSpeed) < 1.0f;
    std::cout << "CCD_STOP startX=-5 speed=1000 dt=0.01 finalX="
              << stoppedX << " finalVx=" << stoppedSpeed
              << " sweptPairs=" << stoppingStep.ccdSweptCandidatePairs
              << " ccdTests=" << stoppingStep.ccdTests
              << " impacts=" << stoppingStep.ccdImpacts
              << " iterations=" << stoppingStep.ccdIterations << '\n';
    if (!stoppedBeforeWall)
        return fail("CCD prevents a fast body from tunnelling through a thin wall");

    // One fixed step contains two impacts: first wall, then the wall behind
    // the projectile after restitution reverses its direction.
    SimulationWorld bouncingWorld(settings);
    if (!bouncingWorld.addStaticBody(
            1U, wall, {0,0,0}, 3.2f, {}, 0.5f, 0.6f, 0.4f) ||
        !bouncingWorld.addDynamicBody(
            2U, projectile, {-1.5f,0,0}, 1.0f, 0.015625f,
            {}, {1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f) ||
        !bouncingWorld.addStaticBody(
            3U, wall, {-3.0f,0,0}, 3.2f, {}, 0.5f, 0.6f, 0.4f)) {
        return fail("multi-impact CCD restitution bodies are created");
    }

    const auto bounceStep = bouncingWorld.step(0.01f);
    const auto* bounced = bouncingWorld.findBody(2U);
    if (!bounceStep.valid || bounced == nullptr ||
        bounceStep.ccdImpacts != 2U ||
        bounced->motion.position.x <= -2.2f ||
        bounced->motion.position.x >= -1.6f ||
        bounced->motion.linearVelocity.x <= 100.0f) {
        return fail("CCD resolves multiple impacts and restitution in one step");
    }

    std::cout << "CCD_MULTI_IMPACT finalX=" << bounced->motion.position.x
              << " finalVx=" << bounced->motion.linearVelocity.x
              << " impacts=" << bounceStep.ccdImpacts << '\n';

    // Dynamic-versus-dynamic sweep: both bodies must exchange momentum without
    // crossing through each other during the same fixed step.
    SimulationWorld dynamicPairWorld(settings);
    if (!dynamicPairWorld.addDynamicBody(
            1U, projectile, {-5,0,0}, 1.0f, 0.015625f,
            {}, {1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f) ||
        !dynamicPairWorld.addDynamicBody(
            2U, projectile, {5,0,0}, 1.0f, 0.015625f,
            {}, {-1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f)) {
        return fail("dynamic-dynamic CCD bodies are created");
    }
    const auto pairStep = dynamicPairWorld.step(0.01f);
    const auto* left = dynamicPairWorld.findBody(1U);
    const auto* right = dynamicPairWorld.findBody(2U);
    if (!pairStep.valid || left == nullptr || right == nullptr ||
        pairStep.ccdImpacts != 1U ||
        left->motion.position.x >= right->motion.position.x ||
        left->motion.linearVelocity.x >= -100.0f ||
        right->motion.linearVelocity.x <= 100.0f) {
        return fail("CCD prevents dynamic bodies from tunnelling through each other");
    }
    std::cout << "CCD_DYNAMIC_PAIR leftX=" << left->motion.position.x
              << " rightX=" << right->motion.position.x
              << " leftVx=" << left->motion.linearVelocity.x
              << " rightVx=" << right->motion.linearVelocity.x
              << " impacts=" << pairStep.ccdImpacts << '\n';
    return 0;
}

} // namespace

int main() {
    ParticleGeometry unitCube;
    ParticleGeometry projectile;
    ParticleGeometry wall;
    if (!makeBox(unitCube, 1.0f, 1.0f, 1.0f) ||
        !makeBox(projectile, 0.25f, 0.25f, 0.25f) ||
        !makeBox(wall, 0.2f, 4.0f, 4.0f)) {
        return fail("validation geometries build");
    }

    int failures = 0;
    failures += validateFreeFlightConservation(unitCube);
    failures += validateGranularPile(unitCube);
    failures += validateBroadPhaseScaling(unitCube);
    failures += validateContinuousCollisionDetection(projectile, wall);

    if (failures != 0) return 1;
    std::cout << "PASS: BPSNext System 9 physics validation audit.\n";
    return 0;
}
