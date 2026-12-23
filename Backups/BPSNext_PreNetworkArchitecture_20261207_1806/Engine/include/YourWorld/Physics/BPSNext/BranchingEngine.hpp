#pragma once

#include "YourWorld/Physics/BPSNext/ParticleHierarchy.hpp"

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
    HierarchyRejected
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

// Splits a convex parent solid with one local-space plane. The two closed
// convex child meshes exactly partition the parent's represented solid volume.
// Child rigid-body states are initialized from the parent's rigid velocity
// field, preserving total mass, volume, linear momentum, angular momentum and
// kinetic energy within the configured numerical tolerance.
//
// A successful call registers the child states in the hierarchy atomically.
// The returned child geometries remain owned by the caller and can later be
// supplied to the DEM/SimulationWorld bridge.
class BPSBranchingEngine final {
public:
    [[nodiscard]] BPSBranchResult branch(
        BPSParticleHierarchy& hierarchy,
        std::uint64_t parentId,
        const ParticleGeometry& parentGeometry,
        std::uint64_t childAId,
        std::uint64_t childBId,
        const Vec3& splitNormalLocal,
        float splitOffsetFraction = 0.5f,
        const BPSBranchSettings& settings = {}) const;
};

} // namespace yw::physics::bpsnext
