#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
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

bool near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

std::vector<Vec3> cubeVertices() {
    return {
        {-0.5f,-0.5f,-0.5f}, {0.5f,-0.5f,-0.5f},
        {0.5f,0.5f,-0.5f}, {-0.5f,0.5f,-0.5f},
        {-0.5f,-0.5f,0.5f}, {0.5f,-0.5f,0.5f},
        {0.5f,0.5f,0.5f}, {-0.5f,0.5f,0.5f}
    };
}

bool makeCube(ParticleGeometry& cube) {
    return cube.buildConvex(
        cubeVertices(),
        std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()));
}

} // namespace

int main() {
    ParticleGeometry cube;
    if (!makeCube(cube)) return fail("unit cube geometry builds");

    SimulationWorldSettings settings;
    settings.gravity = {0.0f, -9.81f, 0.0f};
    settings.broadPhase.cellSize = 1.0f;
    settings.solver.velocityIterations = 24U;
    settings.solver.timeStepSeconds = 1.0f / 60.0f;
    settings.solver.baumgarteFactor = 0.2f;
    settings.solver.penetrationSlopMeters = 0.005f;
    settings.solver.enableFriction = true;

    // External impulses use the same mass and full inertia properties as
    // contact impulses. An off-center hit must create angular velocity.
    SimulationWorld impulseWorld(settings);
    if (!impulseWorld.addDynamicBody(
            100U, cube, {0,0,0}, 1.0f, 1.0f)) {
        return fail("impulse test body is added");
    }
    if (!impulseWorld.addStaticBody(
            101U, cube, {5,0,0}, 1.0f)) {
        return fail("static impulse-rejection body is added");
    }
    if (!impulseWorld.applyImpulseAtPoint(
            100U, {4.0f,0.0f,0.0f}, {0.0f,0.5f,0.0f})) {
        return fail("off-center external impulse is accepted");
    }
    const auto* impulseBody = impulseWorld.findBody(100U);
    if (impulseBody == nullptr ||
        !near(impulseBody->motion.linearVelocity.x, 4.0f, 1.0e-5f) ||
        impulseBody->motion.angularVelocity.z >= -1.0e-4f) {
        return fail("off-center impulse changes linear and angular velocity");
    }
    if (impulseWorld.applyImpulseAtPoint(
            101U, {1,0,0}, {5,0,0}) ||
        impulseWorld.applyImpulseAtPoint(
            999U, {1,0,0}, {0,0,0}) ||
        impulseWorld.applyImpulseAtPoint(
            100U, {std::numeric_limits<float>::infinity(),0,0}, {0,0,0})) {
        return fail("static, unknown and non-finite impulses are rejected");
    }

    SimulationWorld world(settings);
    if (!world.addStaticBody(1U, cube, {0,0,0}, 1.0f,
            {}, 0.0f, 0.6f, 0.4f)) {
        return fail("static ground body is added");
    }
    if (!world.addDynamicBody(2U, cube, {0,1,0}, 1.0f, 1.0f,
            {}, {}, {}, 0.0f, 0.6f, 0.4f)) {
        return fail("dynamic cube is added");
    }
    if (world.addDynamicBody(2U, cube, {0,3,0}, 1.0f, 1.0f) ||
        world.addDynamicBody(0U, cube, {0,3,0}, 1.0f, 1.0f) ||
        world.addDynamicBody(3U, cube, {0,3,0}, -1.0f, 1.0f)) {
        return fail("duplicate IDs and invalid body mass are rejected");
    }

    const float dt = 1.0f / 60.0f;
    const auto first = world.step(dt);
    if (!first.valid || first.bodyCount != 2U ||
        first.dynamicBodyCount != 1U ||
        first.broadPhase.candidatePairs != 1U ||
        first.narrowPhaseTests != 1U ||
        first.confirmedContacts != 1U ||
        first.solvedPairs != 1U ||
        first.manifoldPoints == 0U ||
        first.warmStartedPoints != 0U) {
        return fail("first simulation step completes the full collision pipeline");
    }

    const auto second = world.step(dt);
    const auto* resting = world.findBody(2U);
    if (!second.valid || second.confirmedContacts != 1U ||
        second.warmStartedPoints == 0U || resting == nullptr ||
        !near(resting->motion.position.y, 1.0f, 2.0e-3f) ||
        std::abs(resting->motion.linearVelocity.y) > 2.0e-3f) {
        return fail("resting contact remains stable and warm-starts on the next frame");
    }

    // Repeated fixed-size steps must not accumulate a visible resting drift.
    for (int frame = 0; frame < 120; ++frame) {
        const auto step = world.step(dt);
        if (!step.valid) return fail("resting simulation remains valid over 120 steps");
    }
    resting = world.findBody(2U);
    if (resting == nullptr ||
        !near(resting->motion.position.y, 1.0f, 5.0e-3f) ||
        std::abs(resting->motion.linearVelocity.y) > 3.0e-3f ||
        !resting->isSleeping) {
        return fail("resting body settles and enters the sleeping state");
    }
    if (!world.applyImpulseAtPoint(
            2U, {0.1f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f})) {
        return fail("external impulse wakes a resting body");
    }
    resting = world.findBody(2U);
    if (resting == nullptr || resting->isSleeping ||
        resting->motion.linearVelocity.x <= 0.0f) {
        return fail("sleeping body wakes and responds to a new impulse");
    }

    // A second supported location lets another dynamic body fall without
    // colliding with the already-resting cube.
    if (!world.addStaticBody(5U, cube, {2.0f,0.0f,0.0f},
            1.0f, {}, 0.0f, 0.5f, 0.35f)) {
        return fail("second static support is added");
    }
    if (!world.addDynamicBody(3U, cube, {2.0f,2.0f,0.0f},
            1.0f, 1.0f, {}, {}, {}, 0.0f, 0.5f, 0.35f)) {
        return fail("falling test body is added");
    }
    bool sawNewContact = false;
    bool sawWarmStart = false;
    for (int frame = 0; frame < 150; ++frame) {
        const auto step = world.step(dt);
        if (!step.valid) return fail("falling simulation step stays valid");
        sawNewContact = sawNewContact || step.confirmedContacts > 0U;
        sawWarmStart = sawWarmStart || step.warmStartedPoints > 0U;
    }
    const auto* fallen = world.findBody(3U);
    if (fallen == nullptr || !sawNewContact || !sawWarmStart ||
        !near(fallen->motion.position.y, 1.0f, 0.04f) ||
        std::abs(fallen->motion.linearVelocity.y) > 0.08f) {
        return fail("falling cube collides, settles and warm-starts against the ground");
    }

    // A remote body should remain outside the candidate/contact pipeline.
    if (!world.addDynamicBody(4U, cube, {20.0f,10.0f,0.0f},
            1.0f, 1.0f, {}, {}, {0.0f,0.5f,0.0f})) {
        return fail("isolated rotating body is added");
    }
    const auto isolatedStep = world.step(dt);
    const auto* isolated = world.findBody(4U);
    if (!isolatedStep.valid || isolated == nullptr ||
        isolated->motion.orientation.w >= 0.999999f) {
        return fail("free body integrates gravity and angular orientation without contacts");
    }

    // Invalid time steps are transactional: no frame or body state advances.
    const std::uint64_t beforeFrame = world.frameIndex();
    const float beforeY = isolated->motion.position.y;
    const auto invalid = world.step(0.0f);
    const auto* afterInvalid = world.findBody(4U);
    if (invalid.valid || world.frameIndex() != beforeFrame ||
        afterInvalid == nullptr || afterInvalid->motion.position.y != beforeY) {
        return fail("invalid step is rejected without advancing simulation state");
    }

    if (!world.removeBody(3U) || world.findBody(3U) != nullptr ||
        world.findBody(4U) == nullptr ||
        world.cachedContactPairCount() != 0U) {
        return fail("removing a body updates indexed lookups and clears cached contact impulses");
    }

    world.clear();
    if (world.bodyCount() != 0U || world.frameIndex() != 0U ||
        world.cachedContactPairCount() != 0U) {
        return fail("clearing the world resets bodies, contacts and frame index");
    }

    std::cout << "PASS: BPSNext integrated discrete convex simulation step.\n";
    return 0;
}
