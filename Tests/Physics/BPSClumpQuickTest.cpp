#include "YourWorld/Physics/BPS/BPSWorld.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <vector>

namespace {

yw::Vec3 rotateXYZ(
    const yw::Vec3& value, const yw::physics::bps::Quaternion& q) {
    const yw::Vec3 vectorPart{q.x, q.y, q.z};
    const yw::Vec3 twiceCross{
        2.0f * (vectorPart.y * value.z - vectorPart.z * value.y),
        2.0f * (vectorPart.z * value.x - vectorPart.x * value.z),
        2.0f * (vectorPart.x * value.y - vectorPart.y * value.x)
    };
    const yw::Vec3 secondCross{
        vectorPart.y * twiceCross.z - vectorPart.z * twiceCross.y,
        vectorPart.z * twiceCross.x - vectorPart.x * twiceCross.z,
        vectorPart.x * twiceCross.y - vectorPart.y * twiceCross.x
    };
    return value + twiceCross * q.w + secondCross;
}

std::pair<float, float> clumpVerticalBounds(const yw::physics::bps::Particle& particle) {
    constexpr float g = 1.61803398875f;
    constexpr std::array<yw::Vec3, 12> directions{{
        {0.0f,  1.0f,  g}, {0.0f, -1.0f,  g},
        {0.0f,  1.0f, -g}, {0.0f, -1.0f, -g},
        {1.0f,  g, 0.0f}, {-1.0f,  g, 0.0f},
        {1.0f, -g, 0.0f}, {-1.0f, -g, 0.0f},
        {g, 0.0f,  1.0f}, {g, 0.0f, -1.0f},
        {-g, 0.0f,  1.0f}, {-g, 0.0f, -1.0f}
    }};

    float minimum = 1.0e6f;
    float maximum = -1.0e6f;
    for (const yw::Vec3& direction : directions) {
        const yw::Vec3 offset = rotateXYZ(
            direction.normalized() * (particle.collisionRadius * 0.38f),
            particle.orientation);
        const float radius = particle.collisionRadius * 0.62f;
        minimum = std::min(minimum, offset.y - radius);
        maximum = std::max(maximum, offset.y + radius);
    }
    return {minimum, maximum};
}

} // namespace

int main() {
    using namespace yw;
    using namespace yw::physics::bps;

    BPSWorld world;
    world.createTestMound();

    float initialRadius = 0.0f;
    float initialHeight = world.settings().groundHeight;
    for (const Particle& particle : world.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        initialRadius = std::max(initialRadius,
            std::sqrt(particle.position.x * particle.position.x +
                      particle.position.z * particle.position.z));
        initialHeight = std::max(initialHeight,
            particle.position.y + clumpVerticalBounds(particle).second);
    }

    const float initialMass = world.totalMass();
    constexpr int simulationSteps = 1200; // 10 seconds at 120 Hz.
    for (int step = 0; step < simulationSteps; ++step) {
        world.step(1.0f / 120.0f);
        if ((step + 1) % 120 == 0) {
            float stageRadius = 0.0f;
            float stageHeight = world.settings().groundHeight;
            for (const Particle& particle : world.particles()) {
                if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
                stageRadius = std::max(stageRadius,
                    std::sqrt(particle.position.x * particle.position.x +
                              particle.position.z * particle.position.z));
                stageHeight = std::max(stageHeight,
                    particle.position.y + clumpVerticalBounds(particle).second);
            }
            std::cout << "CLUMP_PROGRESS seconds=" << ((step + 1) / 120)
                      << " radius=" << stageRadius
                      << " height=" << stageHeight
                      << " leaves=" << world.activeParticleCount()
                      << " contacts=" << world.diagnostics().contactCount
                      << " ms=" << world.diagnostics().simulationMilliseconds
                      << std::endl;
        }
    }

    float finalRadius = 0.0f;
    float finalHeight = world.settings().groundHeight;
    float minimumClearance = 1.0e6f;
    float maximumSpeed = 0.0f;
    std::vector<float> speeds;
    speeds.reserve(world.activeParticleCount());

    for (const Particle& particle : world.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        finalRadius = std::max(finalRadius,
            std::sqrt(particle.position.x * particle.position.x +
                      particle.position.z * particle.position.z));
        const auto bounds = clumpVerticalBounds(particle);
        finalHeight = std::max(finalHeight, particle.position.y + bounds.second);
        minimumClearance = std::min(minimumClearance,
            particle.position.y + bounds.first - world.settings().groundHeight);
        const float speed = particle.velocity.length();
        speeds.push_back(speed);
        maximumSpeed = std::max(maximumSpeed, speed);
    }

    std::sort(speeds.begin(), speeds.end());
    const float p95Speed = speeds.empty() ? 0.0f :
        speeds[static_cast<std::size_t>(
            0.95f * static_cast<float>(speeds.size() - 1U))];
    const float massError = std::abs(world.totalMass() - initialMass) /
        std::max(initialMass, 1.0e-6f);

    std::cout << "CLUMP_SETTLE seconds=10"
              << " initialRadius=" << initialRadius
              << " finalRadius=" << finalRadius
              << " initialHeight=" << initialHeight
              << " finalHeight=" << finalHeight
              << " minClearance=" << minimumClearance
              << " p95Speed=" << p95Speed
              << " maxSpeed=" << maximumSpeed
              << " leaves=" << world.activeParticleCount()
              << " contacts=" << world.diagnostics().contactCount
              << " massError=" << massError
              << std::endl;

    if (!world.validateHierarchy() || !world.validateMass() || !world.validateVolume()) {
        std::cerr << "FAIL: clump mound hierarchy/material accounting\n";
        return 1;
    }
    if (!std::isfinite(finalRadius) || !std::isfinite(finalHeight) ||
        finalRadius > initialRadius * 1.45f ||
        finalHeight < initialHeight * 0.45f ||
        minimumClearance < -0.04f ||
        p95Speed > 1.2f ||
        maximumSpeed > 5.0f ||
        massError > 1.0e-4f) {
        std::cerr << "FAIL: clump mound does not retain a bounded, coherent pile\n";
        return 1;
    }

    BPSWorld fallingWorld;
    const ParticleId fallingId = fallingWorld.addParticle(
        {0.0f, 3.0f, 0.0f}, {}, 1.0f, 0.25f);
    (void)fallingId;
    for (int step = 0; step < 600; ++step) {
        fallingWorld.step(1.0f / 120.0f);
    }
    const Particle& fallen = fallingWorld.particles().front();
    const float fallBottom = fallen.position.y + clumpVerticalBounds(fallen).first;
    std::cout << "CLUMP_FALL bottom=" << fallBottom
              << " centerY=" << fallen.position.y
              << " vy=" << fallen.velocity.y
              << " angular=" << fallen.angularVelocity.length()
              << " contacts=" << fallingWorld.diagnostics().contactCount
              << std::endl;

    // Isolate load transmission with a mechanically supported three-to-one
    // tetrahedral stack. The upper grain sits over the triangular void formed
    // by three base grains, rather than on an inherently unstable single-file column.
    BPSWorld supportWorld;
    Material supportSand;
    supportSand.staticFriction = 0.88f;
    supportSand.dynamicFriction = 0.76f;
    supportSand.restitution = 0.045f;
    supportSand.rollingResistance = 0.95f;
    constexpr float supportSpacing = 0.46f;
    constexpr float supportHeight = supportSpacing * 0.81649658093f;
    (void)supportWorld.addParticle({0.0f, 0.25f, 0.0f}, {}, 1.0f, 0.25f, supportSand);
    (void)supportWorld.addParticle({supportSpacing, 0.25f, 0.0f}, {}, 1.0f, 0.25f, supportSand);
    (void)supportWorld.addParticle(
        {supportSpacing * 0.5f, 0.25f, supportSpacing * 0.86602540378f},
        {}, 1.0f, 0.25f, supportSand);
    const ParticleId supportedTopId = supportWorld.addParticle(
        {supportSpacing * 0.5f, 0.25f + supportHeight,
         supportSpacing * 0.28867513459f},
        {}, 1.0f, 0.25f, supportSand);
    const Vec3 initialTopPosition =
        supportWorld.particles().back().position;
    for (int step = 0; step < 1200; ++step) {
        supportWorld.step(1.0f / 120.0f);
    }
    const auto topIterator = std::find_if(
        supportWorld.particles().begin(), supportWorld.particles().end(),
        [supportedTopId](const Particle& particle) {
            return particle.id == supportedTopId;
        });
    if (topIterator != supportWorld.particles().end()) {
        const Particle& supportedTop = *topIterator;
        std::cout << "CLUMP_SUPPORT topDisplacement="
                  << (supportedTop.position - initialTopPosition).length()
                  << " topHeight=" << supportedTop.position.y
                  << " topSpeed=" << supportedTop.velocity.length()
                  << " topAngular=" << supportedTop.angularVelocity.length()
                  << " contacts=" << supportWorld.diagnostics().contactCount
                  << std::endl;
    }

    std::cout << "PASS: clump DEM preserves a coherent, continuous mound over 10 seconds\n";
    return 0;
}
