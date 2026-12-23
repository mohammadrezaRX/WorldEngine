#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"

#include <array>
#include <cmath>
#include <iostream>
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

bool makeBox(ParticleGeometry& output, float x, float y, float z) {
    const float hx = x * 0.5f;
    const float hy = y * 0.5f;
    const float hz = z * 0.5f;
    return output.buildConvex({
        {-hx,-hy,-hz}, {hx,-hy,-hz},
        {hx,hy,-hz}, {-hx,hy,-hz},
        {-hx,-hy,hz}, {hx,-hy,hz},
        {hx,hy,hz}, {-hx,hy,hz}
    }, std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()));
}

SimulationWorldSettings ccdSettings() {
    SimulationWorldSettings settings;
    settings.gravity = {};
    settings.broadPhase.cellSize = 1.0f;
    settings.broadPhase.maximumCellsPerProxy = 512U;
    settings.solver.velocityIterations = 32U;
    settings.solver.baumgarteFactor = 0.2f;
    settings.solver.penetrationSlopMeters = 0.003f;
    settings.solver.maximumBiasSpeed = 2.0f;
    settings.solver.enableFriction = true;
    settings.enableContinuousCollisionDetection = true;
    settings.maximumCcdIterations = 32U;
    settings.maximumCcdImpactsPerStep = 8U;
    settings.ccdTargetDistanceMeters = 2.5e-4f;
    settings.ccdMotionThreshold = 0.1f;
    settings.ccdSafetyFactor = 0.8f;
    return settings;
}

int testFastBodyStopsAtThinWall(
    const ParticleGeometry& projectile, const ParticleGeometry& wall) {
    SimulationWorld world(ccdSettings());
    if (!world.addStaticBody(1U, wall, {0,0,0}, 3.2f) ||
        !world.addDynamicBody(2U, projectile, {-5,0,0},
            1.0f, 0.015625f, {}, {1000.0f,0.0f,0.0f})) {
        return fail("stopping scene bodies are created");
    }

    const auto step = world.step(0.01f);
    const auto* body = world.findBody(2U);
    if (!step.valid || body == nullptr || step.ccdImpacts != 1U ||
        body->motion.position.x < -0.30f ||
        body->motion.position.x > -0.20f ||
        std::abs(body->motion.linearVelocity.x) > 1.0f) {
        return fail("fast projectile stops at the near side of a thin wall");
    }
    std::cout << "CCD_STOP x=" << body->motion.position.x
              << " vx=" << body->motion.linearVelocity.x
              << " toiIterations=" << step.ccdIterations << '\n';
    return 0;
}

int testMultipleImpactsInOneStep(
    const ParticleGeometry& projectile, const ParticleGeometry& wall) {
    SimulationWorld world(ccdSettings());
    if (!world.addStaticBody(
            1U, wall, {0,0,0}, 3.2f, {}, 0.5f, 0.6f, 0.4f) ||
        !world.addDynamicBody(
            2U, projectile, {-1.5f,0,0}, 1.0f, 0.015625f,
            {}, {1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f) ||
        !world.addStaticBody(
            3U, wall, {-3.0f,0,0}, 3.2f, {}, 0.5f, 0.6f, 0.4f)) {
        return fail("multi-impact scene bodies are created");
    }

    const auto step = world.step(0.01f);
    const auto* body = world.findBody(2U);
    if (!step.valid || body == nullptr || step.ccdImpacts != 2U ||
        body->motion.position.x <= -2.2f ||
        body->motion.position.x >= -1.6f ||
        body->motion.linearVelocity.x <= 100.0f) {
        return fail("two impacts and two restitution responses resolve in one step");
    }
    std::cout << "CCD_MULTI_IMPACT x=" << body->motion.position.x
              << " vx=" << body->motion.linearVelocity.x
              << " impacts=" << step.ccdImpacts << '\n';
    return 0;
}

int testFastBodyMissesWall(
    const ParticleGeometry& projectile, const ParticleGeometry& wall) {
    SimulationWorld world(ccdSettings());
    if (!world.addStaticBody(1U, wall, {0,0,0}, 3.2f) ||
        !world.addDynamicBody(2U, projectile, {-5,3.0f,0},
            1.0f, 0.015625f, {}, {1000.0f,0.0f,0.0f})) {
        return fail("near-miss scene bodies are created");
    }

    const auto step = world.step(0.01f);
    const auto* body = world.findBody(2U);
    if (!step.valid || body == nullptr || step.ccdImpacts != 0U ||
        step.ccdFailedPairs != 0U ||
        std::abs(body->motion.position.x - 5.0f) > 1.0e-3f ||
        std::abs(body->motion.linearVelocity.x - 1000.0f) > 1.0e-3f) {
        return fail("CCD does not create a false impact for a swept near miss");
    }
    std::cout << "CCD_NEAR_MISS finalX=" << body->motion.position.x
              << " ccdTests=" << step.ccdTests << '\n';
    return 0;
}

int testDynamicBodiesDoNotTunnel(const ParticleGeometry& projectile) {
    SimulationWorld world(ccdSettings());
    if (!world.addDynamicBody(
            1U, projectile, {-5,0,0}, 1.0f, 0.015625f,
            {}, {1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f) ||
        !world.addDynamicBody(
            2U, projectile, {5,0,0}, 1.0f, 0.015625f,
            {}, {-1000.0f,0.0f,0.0f}, {}, 0.5f, 0.6f, 0.4f)) {
        return fail("dynamic pair scene bodies are created");
    }

    const auto step = world.step(0.01f);
    const auto* left = world.findBody(1U);
    const auto* right = world.findBody(2U);
    if (!step.valid || left == nullptr || right == nullptr ||
        step.ccdImpacts != 1U ||
        left->motion.position.x >= right->motion.position.x ||
        left->motion.linearVelocity.x >= -100.0f ||
        right->motion.linearVelocity.x <= 100.0f) {
        return fail("dynamic bodies collide and rebound without crossing");
    }
    std::cout << "CCD_DYNAMIC_PAIR leftX=" << left->motion.position.x
              << " rightX=" << right->motion.position.x
              << " impacts=" << step.ccdImpacts << '\n';
    return 0;
}

int testInsufficientBudgetFailsTransactionally(
    const ParticleGeometry& projectile, const ParticleGeometry& wall) {
    auto settings = ccdSettings();
    settings.maximumCcdIterations = 1U;
    SimulationWorld world(settings);
    if (!world.addStaticBody(1U, wall, {0,0,0}, 3.2f) ||
        !world.addDynamicBody(2U, projectile, {-5,0,0},
            1.0f, 0.015625f, {}, {1000.0f,0.0f,0.0f})) {
        return fail("fail-closed scene bodies are created");
    }

    const auto beforeFrame = world.frameIndex();
    const auto step = world.step(0.01f);
    const auto* body = world.findBody(2U);
    if (step.valid || step.ccdFailedPairs == 0U ||
        world.frameIndex() != beforeFrame || body == nullptr ||
        std::abs(body->motion.position.x + 5.0f) > 1.0e-6f ||
        std::abs(body->motion.linearVelocity.x - 1000.0f) > 1.0e-4f) {
        return fail("CCD budget exhaustion aborts without committing a possible tunnel");
    }
    std::cout << "CCD_FAIL_CLOSED failedPairs=" << step.ccdFailedPairs
              << " frame=" << world.frameIndex() << '\n';
    return 0;
}

} // namespace

int main() {
    ParticleGeometry projectile;
    ParticleGeometry wall;
    if (!makeBox(projectile, 0.25f, 0.25f, 0.25f) ||
        !makeBox(wall, 0.2f, 4.0f, 4.0f)) {
        return fail("CCD test geometries build");
    }

    if (testFastBodyStopsAtThinWall(projectile, wall) != 0) return 1;
    if (testMultipleImpactsInOneStep(projectile, wall) != 0) return 1;
    if (testFastBodyMissesWall(projectile, wall) != 0) return 1;
    if (testDynamicBodiesDoNotTunnel(projectile) != 0) return 1;
    if (testInsufficientBudgetFailsTransactionally(projectile, wall) != 0)
        return 1;

    std::cout << "PASS: BPSNext conservative-advancement CCD tests.\n";
    return 0;
}
