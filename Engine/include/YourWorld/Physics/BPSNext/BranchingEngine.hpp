#pragma once

#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace yw::physics::bpsnext {

struct BPSBranchSettings final {
    float geometryToleranceMeters = 1.0e-6f;
    float minimumChildVolumeRatio = 1.0e-3f;
    float conservationRelativeTolerance = 2.0e-4f;
    std::size_t maximumChildVertices = 4096U;
    std::size_t maximumChildTriangles = 8192U;
};

enum class BPSBranchError : std::uint8_t {
    None = 0U,
    ParentNotFound,
    ParentAlreadyBranched,
    InvalidParentGeometry,
    InvalidSettings,
    InvalidChildIds,
    InvalidSplitPlane,
    DegenerateSplit,
    ChildGeometryBuildFailed,
    ChildVolumeTooSmall,
    VolumeNotConserved,
    MassNotConserved,
    LinearMomentumNotConserved,
    AngularMomentumNotConserved,
    KineticEnergyNotConserved,
    ParticleSystemCommitRejected
};

struct BPSBranchChild final {
    std::uint64_t id = 0U;
    BPSParticleState state{};
    ParticleGeometry geometry{};
};

struct BPSBranchMetrics final {
    float parentVolumeM3 = 0.0f;
    float childVolumeSumM3 = 0.0f;
    float parentMassKg = 0.0f;
    float childMassSumKg = 0.0f;
    Vec3 linearMomentumErrorKgMPerS{};
    Vec3 angularMomentumErrorKgM2PerS{};
    float kineticEnergyErrorJ = 0.0f;
    float minimumChildVolumeRatio = 0.0f;
};

struct BPSBranchResult final {
    bool valid = false;
    BPSBranchError error = BPSBranchError::None;
    std::uint64_t parentId = 0U;
    BPSBranchMetrics metrics{};
    std::vector<BPSBranchChild> children;
};

// Splits one active convex particle into two active network particles.
// The spatial network is updated immediately; split ancestry is recorded in
// BPSParticleLineage and is not used as the physical neighborhood structure.
class BPSBranchingEngine final {
public:
    [[nodiscard]] BPSBranchResult branch(
        BPSParticleSystem& particleSystem,
        std::uint64_t parentId,
        const ParticleGeometry& parentGeometry,
        std::uint64_t childAId,
        std::uint64_t childBId,
        const Vec3& splitNormalLocal,
        float splitOffsetFraction = 0.5f,
        const BPSBranchSettings& settings = {}) const;
};

} // namespace yw::physics::bpsnext
