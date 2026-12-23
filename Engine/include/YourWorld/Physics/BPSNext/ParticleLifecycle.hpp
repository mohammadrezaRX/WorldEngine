#pragma once
#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>
namespace yw::physics::bpsnext {
struct BPSGeometryFootprint final {
    std::uint64_t particleId=0U;
    std::size_t vertexCount=0U;
    std::size_t triangleCount=0U;
    std::size_t estimatedBytes=0U;
};
struct BPSParticleLifecycleSettings final {
    std::uint64_t firstGeneratedParticleId=1U;
    std::size_t maximumActiveParticles=100000U;
    std::size_t maximumGeometryVertices=4000000U;
    std::size_t maximumGeometryTriangles=8000000U;
    std::size_t maximumEstimatedGeometryBytes=512U*1024U*1024U;
    std::size_t maximumSplitsPerFrame=64U;
    std::size_t maximumMergesPerFrame=512U;
    std::size_t maximumChildrenPerBranch=8U;
};
enum class BPSLifecycleError : std::uint8_t {
    None=0U, AlreadyInitialized, NotInitialized, InvalidSettings,
    InvalidNetwork, InvalidGeometryFootprint, DuplicateParticleId,
    UnknownParticle, ParticleIdExhausted, ParticleBudgetExceeded,
    GeometryVertexBudgetExceeded, GeometryTriangleBudgetExceeded,
    GeometryMemoryBudgetExceeded, SplitBudgetExceeded,
    MergeBudgetExceeded, InvalidBranchRequest, InvalidMergeRequest,
    InvalidFrameIndex
};
struct BPSParticleLifecycleStats final {
    bool valid=false;
    BPSLifecycleError error=BPSLifecycleError::None;
    std::size_t activeParticleCount=0U;
    std::size_t geometryVertexCount=0U;
    std::size_t geometryTriangleCount=0U;
    std::size_t estimatedGeometryBytes=0U;
    std::size_t splitsThisFrame=0U;
    std::size_t mergesThisFrame=0U;
    std::size_t reservedParticleIdCount=0U;
    std::uint64_t frameIndex=0U;
};
class BPSParticleLifecycleManager final {
public:
    explicit BPSParticleLifecycleManager(
        const BPSParticleLifecycleSettings& settings={});
    [[nodiscard]] BPSLifecycleError initialize(
        const BPSParticleSystem& particleSystem,
        const std::vector<BPSGeometryFootprint>& activeGeometry);
    [[nodiscard]] bool beginFrame(std::uint64_t frameIndex) noexcept;
    [[nodiscard]] bool allocateParticleIds(
        std::size_t count,std::vector<std::uint64_t>& outputIds);
    // Cancels unused reservations but permanently retires the IDs so they
    // can never be handed out again.
    [[nodiscard]] bool abandonReservedParticleIds(
        const std::vector<std::uint64_t>& particleIds);
    [[nodiscard]] bool canCommitBranch(
        std::uint64_t parentId,
        const std::vector<BPSGeometryFootprint>& children,
        BPSLifecycleError* error=nullptr) const;
    [[nodiscard]] BPSLifecycleError commitBranch(
        std::uint64_t parentId,
        const std::vector<BPSGeometryFootprint>& children);
    [[nodiscard]] bool canCommitMerge(
        std::uint64_t sourceAId,std::uint64_t sourceBId,
        const BPSGeometryFootprint& merged,
        BPSLifecycleError* error=nullptr) const noexcept;
    [[nodiscard]] BPSLifecycleError commitMerge(
        std::uint64_t sourceAId,std::uint64_t sourceBId,
        const BPSGeometryFootprint& merged);
    [[nodiscard]] bool isActive(std::uint64_t particleId) const noexcept;
    [[nodiscard]] bool wasAllocated(std::uint64_t particleId) const noexcept;
    [[nodiscard]] bool validateAgainst(
        const BPSParticleSystem& particleSystem) const;
    [[nodiscard]] std::size_t activeParticleCount() const noexcept {
        return active_.size();
    }
    [[nodiscard]] BPSParticleLifecycleStats inspect() const noexcept;
    [[nodiscard]] const BPSParticleLifecycleSettings& settings() const noexcept {
        return settings_;
    }
    void clear() noexcept;
private:
    struct Footprint final {
        std::size_t vertices=0U;
        std::size_t triangles=0U;
        std::size_t bytes=0U;
    };
    [[nodiscard]] bool validSettings() const noexcept;
    [[nodiscard]] bool validFootprint(
        const BPSGeometryFootprint& footprint) const noexcept;
    [[nodiscard]] BPSLifecycleError checkTotals(
        std::size_t particles,std::size_t vertices,
        std::size_t triangles,std::size_t bytes) const noexcept;
    [[nodiscard]] BPSLifecycleError checkBranch(
        std::uint64_t parentId,
        const std::vector<BPSGeometryFootprint>& children) const;
    [[nodiscard]] BPSLifecycleError checkMerge(
        std::uint64_t sourceAId,std::uint64_t sourceBId,
        const BPSGeometryFootprint& merged) const noexcept;
    BPSParticleLifecycleSettings settings_{};
    std::unordered_map<std::uint64_t,Footprint> active_;
    std::unordered_set<std::uint64_t> knownIds_;
    std::unordered_set<std::uint64_t> reservedIds_;
    std::size_t geometryVertices_=0U;
    std::size_t geometryTriangles_=0U;
    std::size_t estimatedGeometryBytes_=0U;
    std::size_t splitsThisFrame_=0U;
    std::size_t mergesThisFrame_=0U;
    std::uint64_t frameIndex_=0U;
    std::uint64_t nextParticleId_=1U;
    bool idSpaceExhausted_=false;
    bool initialized_=false;
};
} // namespace yw::physics::bpsnext
