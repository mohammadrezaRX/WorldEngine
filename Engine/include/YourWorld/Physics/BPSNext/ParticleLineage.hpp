#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace yw::physics::bpsnext {

// Provenance only: records which particle IDs were produced by a split.
// It does not determine which particles are active or how they interact.
class BPSParticleLineage final {
public:
    [[nodiscard]] bool registerInitialParticle(std::uint64_t id);
    [[nodiscard]] bool registerInitialParticles(
        const std::vector<std::uint64_t>& ids);
    [[nodiscard]] bool canRecordBranch(
        std::uint64_t parentId,
        const std::vector<std::uint64_t>& childIds) const noexcept;
    [[nodiscard]] bool recordBranch(
        std::uint64_t parentId,
        const std::vector<std::uint64_t>& childIds);
    [[nodiscard]] bool canRecordMerge(
        std::uint64_t sourceAId, std::uint64_t sourceBId,
        std::uint64_t mergedId) const noexcept;
    [[nodiscard]] bool recordMerge(
        std::uint64_t sourceAId, std::uint64_t sourceBId,
        std::uint64_t mergedId);

    [[nodiscard]] bool knows(std::uint64_t id) const noexcept;
    [[nodiscard]] std::optional<std::uint64_t> parentOf(
        std::uint64_t particleId) const noexcept;
    [[nodiscard]] std::vector<std::uint64_t> parentsOf(
        std::uint64_t particleId) const;
    [[nodiscard]] std::vector<std::uint64_t> knownParticleIds() const;
    [[nodiscard]] std::vector<std::uint64_t> childrenOf(
        std::uint64_t parentId) const;

    [[nodiscard]] std::size_t particleCount() const noexcept {
        return knownIds_.size();
    }
    [[nodiscard]] std::size_t initialParticleCount() const noexcept {
        return initialIds_.size();
    }
    [[nodiscard]] std::size_t branchEventCount() const noexcept {
        return childrenByParent_.size();
    }
    [[nodiscard]] std::size_t mergeEventCount() const noexcept {
        return mergeParentsByParticle_.size();
    }

    [[nodiscard]] bool inspect() const;
    void clear() noexcept;

private:
    std::vector<std::uint64_t> initialIds_;
    std::unordered_set<std::uint64_t> knownIds_;
    std::unordered_map<std::uint64_t, std::uint64_t> parentByParticle_;
    std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
        childrenByParent_;
    std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
        mergeParentsByParticle_;
};

} // namespace yw::physics::bpsnext
