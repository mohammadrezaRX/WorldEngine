#pragma once
#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"
#include <cstddef>
#include <cstdint>
#include <vector>
namespace yw::physics::bpsnext {
enum class BPSGrainShape : std::uint8_t { Box = 0U, Icosahedron, FacetedPebble };
struct BPSGrainPopulationSettings final {
    std::uint64_t firstParticleId = 1U;
    std::uint64_t randomSeed = 2466687835447400ULL;
    std::size_t particleCount = 128U;
    std::uint32_t placementAttemptsPerParticle = 256U;
    float materialDensityKgPerM3 = 1600.0f;
    float meanEquivalentDiameterMeters = 0.02f;
    float diameterCoefficientOfVariation = 0.25f;
    float minimumDiameterMeters = 0.006f;
    float maximumDiameterMeters = 0.04f;
    float boxShapeWeight = 0.5f;
    float icosahedronShapeWeight = 0.5f;
    float facetedPebbleShapeWeight = 0.0f;
    Vec3 regionCenter{};
    Vec3 regionHalfExtents{0.5f, 0.5f, 0.5f};
    float minimumSurfaceGapMeters = 0.0005f;
    Vec3 initialLinearVelocity{};
    Vec3 initialAngularVelocity{};
};
struct BPSGeneratedGrain final {
    std::uint64_t id = 0U;
    BPSParticleState state{};
    ParticleGeometry geometry{};
    BPSGrainShape shape = BPSGrainShape::Box;
    float equivalentDiameterMeters = 0.0f;
    float boundingRadiusMeters = 0.0f;
};
enum class BPSGrainPopulationError : std::uint8_t {
    None = 0U, InvalidSettings, ParticleIdRangeOverflow,
    GeometryBuildFailed, InvalidMassProperties, PlacementFailed
};
struct BPSGrainPopulationStats final {
    std::size_t particleCount = 0U;
    double totalSolidVolumeM3 = 0.0;
    double totalMassKg = 0.0;
    float minimumEquivalentDiameterMeters = 0.0f;
    float maximumEquivalentDiameterMeters = 0.0f;
    float meanEquivalentDiameterMeters = 0.0f;
};
struct BPSGrainPopulation final {
    bool valid = false;
    BPSGrainPopulationError error = BPSGrainPopulationError::None;
    std::size_t failedParticleIndex = 0U;
    BPSGrainPopulationStats stats{};
    std::vector<BPSGeneratedGrain> grains;
    [[nodiscard]] std::vector<BPSParticleSeed> makeParticleSeeds() const;
};
class BPSGrainPopulationGenerator final {
public:
    [[nodiscard]] BPSGrainPopulation generate(
        const BPSGrainPopulationSettings& settings = {}) const;
};
} // namespace yw::physics::bpsnext
