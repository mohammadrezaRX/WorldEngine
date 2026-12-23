#include "YourWorld/Physics/BPSNext/AdaptiveResolution.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/SandWorld.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <vector>

using yw::Vec3;
using namespace yw::physics::bpsnext;

namespace {
int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

Vec3 rotateVector(const Vec3& value, const Quaternion& q) noexcept {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = yw::cross(vectorPart, value) * 2.0f;
    return value + twiceCross * q.w + yw::cross(vectorPart, twiceCross);
}
}

int main() {
    constexpr float spacing = 0.54f;
    constexpr float depthStep = spacing * 0.86602540378f;
    constexpr float verticalStep = spacing * 0.81649658093f;
    constexpr float nominalSupportRadius = 0.27f;
    constexpr float crestSurfaceHeight = 2.85f;
    constexpr float reposeGradient = 0.50f;
    const float baseCenterHeight = nominalSupportRadius;
    const float crestCenterHeight = crestSurfaceHeight - nominalSupportRadius;
    const float moundRadius =
        (crestCenterHeight - baseCenterHeight) / reposeGradient;
    const int maximumRows =
        static_cast<int>(std::ceil(moundRadius / depthStep)) + 1;
    const int maximumColumns =
        static_cast<int>(std::ceil(moundRadius / spacing)) + 1;
    const int maximumLayers =
        static_cast<int>(std::ceil(
            (crestCenterHeight - baseCenterHeight) / verticalStep)) + 1;

    std::vector<Vec3> lattice;
    for (int layer = 0; layer < maximumLayers; ++layer) {
        const bool layerB = (layer & 1) != 0;
        const float layerOffsetX = layerB ? spacing * 0.5f : 0.0f;
        const float layerOffsetZ = layerB ? depthStep / 3.0f : 0.0f;
        const float nominalY =
            baseCenterHeight + static_cast<float>(layer) * verticalStep;
        for (int iz = -maximumRows; iz <= maximumRows; ++iz) {
            const float z = static_cast<float>(iz) * depthStep + layerOffsetZ;
            for (int ix = -maximumColumns; ix <= maximumColumns; ++ix) {
                const float rowStagger =
                    (iz & 1) != 0 ? spacing * 0.5f : 0.0f;
                const float x = static_cast<float>(ix) * spacing +
                    rowStagger + layerOffsetX;
                const float radial = std::sqrt(x * x + z * z);
                if (radial > moundRadius) continue;
                if (nominalY > crestCenterHeight - radial * reposeGradient)
                    continue;
                lattice.push_back({x, static_cast<float>(layer), z});
            }
        }
    }
    if (lattice.size() < 100U) return fail("legacy dune silhouette produces a substantial grain lattice");

    BPSGrainPopulationSettings populationSettings;
    populationSettings.firstParticleId = 1U;
    populationSettings.randomSeed = 2466687835447400ULL;
    populationSettings.particleCount = lattice.size();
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
    if (!population.valid || population.grains.size() != lattice.size())
        return fail("SandLab coarse faceted-grain population generates");

    for (std::size_t i = 0; i < population.grains.size(); ++i) {
        auto& grain = population.grains[i];
        if (grain.shape != BPSGrainShape::FacetedPebble ||
            !grain.geometry.valid()) {
            return fail("every physical SandLab grain uses convex pebble geometry");
        }
        const Vec3 localBottom = grain.geometry.supportPoint(
            {0.0f, -1.0f, 0.0f}, grain.state.solidVolumeM3);
        const Vec3 worldBottom = rotateVector(localBottom, grain.state.orientation);
        const float bottomExtent = std::max(-worldBottom.y, 0.01f);
        grain.state.position = {
            lattice[i].x,
            bottomExtent + lattice[i].y * verticalStep + 0.002f,
            lattice[i].z
        };
    }

    BPSParticleSystem particles;
    if (!particles.addInitialParticles(population.makeParticleSeeds()) ||
        particles.network().particleCount() != population.grains.size() ||
        !particles.network().inspect().valid) {
        return fail("mound seeds enter the BPS network transactionally");
    }

    BPSDemBridgeSettings bridgeSettings;
    bridgeSettings.simulation.gravity = {0.0f, -9.81f, 0.0f};
    bridgeSettings.simulation.broadPhase.cellSize = 0.9f;
    bridgeSettings.simulation.solver.velocityIterations = 20U;
    bridgeSettings.simulation.solver.baumgarteFactor = 0.14f;
    bridgeSettings.simulation.solver.penetrationSlopMeters = 0.004f;
    bridgeSettings.simulation.solver.maximumBiasSpeed = 1.5f;
    bridgeSettings.simulation.enableContinuousCollisionDetection = false;
    bridgeSettings.simulation.granularContact.enableRollingResistance = true;
    bridgeSettings.simulation.granularContact.enableTorsionalResistance = true;
    bridgeSettings.simulation.granularContact.rollingResistanceCoefficient = 0.08f;
    bridgeSettings.simulation.granularContact.torsionalResistanceCoefficient = 0.025f;
    bridgeSettings.staticFriction = 0.82f;
    bridgeSettings.dynamicFriction = 0.68f;
    BPSDemBridge bridge(bridgeSettings);

    for (const auto& grain : population.grains) {
        if (!bridge.registerParticleGeometry(particles, grain.id, grain.geometry))
            return fail("all unique convex grain meshes register with the DEM bridge");
    }

    BPSSandWorld arena;
    BPSSandArenaSettings arenaSettings;
    arenaSettings.firstStaticBodyId = 1000000000ULL;
    arenaSettings.floorHeight = 0.0f;
    arenaSettings.halfWidthX = 9.0f;
    arenaSettings.halfDepthZ = 9.0f;
    arenaSettings.floorThickness = 0.4f;
    arenaSettings.wallThickness = 0.4f;
    arenaSettings.wallHeight = 5.0f;
    if (arena.createRectangularArena(bridge, arenaSettings) != BPSSandWorldError::None ||
        arena.obstacleCount() != 5U) {
        return fail("floor and surrounding walls are installed as static convex DEM bodies");
    }
    if (bridge.synchronize(particles) != BPSDemBridgeError::None ||
        bridge.bodyCount() != population.grains.size() + arena.obstacleCount()) {
        return fail("BPSNext and DEM body inventories synchronize");
    }

    for (int step = 0; step < 6; ++step) {
        const BPSDemBridgeStepResult result = bridge.step(particles, 1.0f / 120.0f);
        if (!result.valid ||
            result.synchronizedBodyCount != population.grains.size()) {
            std::cerr << "bridge error=" << static_cast<int>(result.error)
                      << " frame=" << result.simulation.frameIndex << '\n';
            return fail("coarse faceted heap completes initial DEM settling steps");
        }
    }

    if (bridge.frameIndex() != 6U ||
        particles.network().particleCount() != population.grains.size() ||
        !particles.network().inspect().valid) {
        return fail("BPSNext network remains valid after DEM state synchronization");
    }

    std::cout << "SANDLAB_MIGRATION grains=" << population.grains.size()
              << " staticBodies=" << arena.obstacleCount()
              << " massKg=" << population.stats.totalMassKg
              << " volumeM3=" << population.stats.totalSolidVolumeM3
              << " frames=" << bridge.frameIndex() << '\n';
    std::cout << "PASS: BPSNext SandLab migration bootstrap and settling test.\n";
    return 0;
}
