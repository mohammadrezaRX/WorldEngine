#pragma once
#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"
#include <cstddef>
#include <cstdint>
#include <vector>
namespace yw::physics::bpsnext {
struct BPSMergeObservation final {
    std::uint64_t particleId=0U;
    float recentNormalImpulseNs=0.0f;
    float accelerationMPerS2=0.0f;
    std::uint32_t recentContactCount=0U;
};
struct BPSMergeSettings final {
    float maximumRelativeSpeedMPerS=0.25f;
    float maximumDensityRelativeDifference=0.1f;
    float maximumCenterDistanceScale=2.0f;
    float distanceSkinMeters=0.005f;
    float maximumRecentNormalImpulseNs=0.05f;
    float maximumAccelerationMPerS2=0.5f;
    std::uint32_t maximumRecentContactCount=0U;
    float energyRelativeTolerance=2.0e-4f;
};
enum class BPSMergeError : std::uint8_t {
    None=0U, InvalidSettings, InvalidParticleNetwork,
    InvalidObservations, ParticleNotFound, NotSpatialNeighbors,
    ParticlesIncompatible, InvalidSourceGeometry,
    InvalidSourceMassProperties, MergedGeometryFailed,
    EnergyWouldIncrease, ParticleSystemCommitRejected
};
struct BPSMergeCandidate final {
    std::uint64_t particleAId=0U;
    std::uint64_t particleBId=0U;
    float compatibilityScore=0.0f;
    float relativeSpeedMPerS=0.0f;
    float relativeDensityDifference=0.0f;
    float centerDistanceMeters=0.0f;
};
struct BPSMergeCandidateList final {
    bool valid=false;
    BPSMergeError error=BPSMergeError::None;
    std::vector<BPSMergeCandidate> candidates;
};
struct BPSMergeMetrics final {
    float totalMassKg=0.0f;
    float totalSolidVolumeM3=0.0f;
    Vec3 linearMomentumErrorKgMPerS{};
    Vec3 angularMomentumErrorKgM2PerS{};
    float kineticEnergyBeforeJ=0.0f;
    float kineticEnergyAfterJ=0.0f;
    float dissipatedKineticEnergyJ=0.0f;
};
struct BPSMergeResult final {
    bool valid=false;
    BPSMergeError error=BPSMergeError::None;
    std::uint64_t sourceAId=0U;
    std::uint64_t sourceBId=0U;
    std::uint64_t mergedId=0U;
    BPSParticleState state{};
    ParticleGeometry geometry{};
    BPSMergeMetrics metrics{};
};
class BPSMergingEngine final {
public:
    [[nodiscard]] BPSMergeCandidateList findCandidates(
        const BPSParticleNetwork& network,
        const std::vector<BPSMergeObservation>& observations,
        const BPSMergeSettings& settings={}) const;
    [[nodiscard]] BPSMergeResult merge(
        BPSParticleSystem& particleSystem,
        std::uint64_t sourceAId,std::uint64_t sourceBId,
        std::uint64_t mergedId,
        const ParticleGeometry& geometryA,
        const ParticleGeometry& geometryB,
        const std::vector<BPSMergeObservation>& observations={},
        const BPSMergeSettings& settings={}) const;
};
} // namespace yw::physics::bpsnext
