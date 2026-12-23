#pragma once

#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace yw::physics::bpsnext {

struct Aabb final {
    Vec3 minimum{};
    Vec3 maximum{};
    bool valid = false;
};

struct BroadPhaseProxy final {
    std::uint64_t id = 0U;
    ConvexInstance shape{};
    // Optional conservative swept bounds. When valid, these bounds replace
    // the instantaneous shape AABB for candidate generation.
    Aabb sweptBounds{};
};

struct CandidatePair final {
    std::size_t indexA = 0U;
    std::size_t indexB = 0U;
    std::uint64_t idA = 0U;
    std::uint64_t idB = 0U;
};

struct BroadPhaseSettings final {
    float cellSize = 1.0f;
    float overlapTolerance = 1.0e-5f;
    std::size_t maximumCellsPerProxy = 512U;
};

struct BroadPhaseDiagnostics final {
    std::size_t inputProxies = 0U;
    std::size_t validProxies = 0U;
    std::size_t invalidProxies = 0U;
    std::size_t occupiedCells = 0U;
    std::size_t cellInsertions = 0U;
    std::size_t oversizedProxies = 0U;
    std::size_t rawPairChecks = 0U;
    std::size_t candidatePairs = 0U;
    std::size_t maximumCellOccupancy = 0U;
};

// Computes a tight world-space AABB from the actual mesh vertices, solid-volume
// scale and orientation. It does not approximate the geometry with a sphere.
[[nodiscard]] Aabb computeWorldAabb(
    const ConvexInstance& shape) noexcept;

[[nodiscard]] bool overlaps(
    const Aabb& a, const Aabb& b, float tolerance = 0.0f) noexcept;

// Uniform-grid spatial hash. Large AABBs that would occupy too many cells use
// a conservative overflow list and are checked against every valid proxy,
// preventing missed pairs at the cost of bounded fallback work.
class SpatialHashBroadPhase final {
public:
    explicit SpatialHashBroadPhase(
        const BroadPhaseSettings& settings = {}) noexcept;

    [[nodiscard]] const BroadPhaseSettings& settings() const noexcept {
        return settings_;
    }

    // Output is deterministic and contains no duplicate pairs. Invalid proxies
    // are skipped and counted in diagnostics. IDs must be unique and nonzero.
    [[nodiscard]] bool build(
        const std::vector<BroadPhaseProxy>& proxies,
        std::vector<CandidatePair>& output,
        BroadPhaseDiagnostics& diagnostics) const;

private:
    BroadPhaseSettings settings_{};
};

} // namespace yw::physics::bpsnext
