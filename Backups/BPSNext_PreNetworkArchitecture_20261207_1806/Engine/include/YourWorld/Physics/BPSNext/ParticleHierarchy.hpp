#pragma once

#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

namespace yw::physics::bpsnext {

// Physical state stored at every hierarchy level. Linear momentum is derived
// from mass * linearVelocity; density is derived from mass / solidVolumeM3.
// Angular momentum is stored explicitly about this particle's center of mass.
struct BPSParticleState final {
    Vec3 position{};
    Quaternion orientation{};
    Vec3 linearVelocity{};
    Vec3 angularMomentum{};
    float massKg = 0.0f;
    float solidVolumeM3 = 0.0f;

    [[nodiscard]] float densityKgPerM3() const noexcept {
        return solidVolumeM3 > 0.0f ? massKg / solidVolumeM3 : 0.0f;
    }

    [[nodiscard]] Vec3 linearMomentumKgMPerS() const noexcept {
        return linearVelocity * massKg;
    }
};

struct BPSParticleSeed final {
    std::uint64_t id = 0U;
    BPSParticleState state{};
};

// Nodes remain in the hierarchy after branching. A node with children is an
// inactive parent representation; only leaves are active particle candidates.
struct BPSParticleNode final {
    std::uint64_t id = 0U;
    std::uint64_t parentId = 0U; // zero denotes a root
    BPSParticleState state{};
    std::vector<std::uint64_t> childIds;

    [[nodiscard]] bool isLeaf() const noexcept {
        return childIds.empty();
    }
};

enum class ParticleHierarchyError : std::uint8_t {
    None = 0U,
    IndexMismatch,
    InvalidNodeId,
    DuplicateNodeId,
    InvalidParticleState,
    ParentNotFound,
    ParentAlreadyBranched,
    BranchRequiresAtLeastTwoChildren,
    DuplicateChildId,
    ChildIdAlreadyExists,
    MissingParent,
    MissingChild,
    ParentChildMismatch,
    DuplicateChildReference,
    InvalidRoot,
    MultipleParentsOrCycle,
    DisconnectedNode
};

struct ParticleHierarchyStats final {
    bool valid = false;
    ParticleHierarchyError error = ParticleHierarchyError::None;
    std::uint64_t errorNodeId = 0U;
    std::size_t nodeCount = 0U;
    std::size_t rootCount = 0U;
    std::size_t branchCount = 0U;
    std::size_t leafCount = 0U;
    std::uint32_t maximumDepth = 0U;
};

// Stores a forest of stable-ID particle trees. This system owns hierarchy
// topology and per-node physical state only. It does not decide when to branch,
// generate child geometry, enforce conservation during state transfer, merge
// nodes, or insert active leaves into SimulationWorld.
class BPSParticleHierarchy final {
public:
    // Adds an independent root particle. IDs must be nonzero and unique.
    [[nodiscard]] bool addRoot(
        std::uint64_t id, const BPSParticleState& state);

    // Registers at least two children under an existing leaf. The operation
    // is atomic for validation failures. The parent remains stored but becomes
    // inactive because it is no longer a leaf. Child state construction and
    // conservation are the responsibility of the future Branching system.
    [[nodiscard]] bool addChildren(
        std::uint64_t parentId,
        const std::vector<BPSParticleSeed>& children);

    [[nodiscard]] const BPSParticleNode* findNode(
        std::uint64_t id) const noexcept;

    [[nodiscard]] std::vector<std::uint64_t> rootIds() const;
    [[nodiscard]] std::vector<std::uint64_t> leafIds() const;
    [[nodiscard]] std::optional<std::uint32_t> depthOf(
        std::uint64_t id) const noexcept;

    [[nodiscard]] std::size_t nodeCount() const noexcept {
        return nodes_.size();
    }
    [[nodiscard]] std::size_t rootCount() const noexcept {
        return rootIds_.size();
    }

    [[nodiscard]] ParticleHierarchyStats inspect() const;
    void clear() noexcept;

private:
    std::vector<BPSParticleNode> nodes_;
    std::vector<std::uint64_t> rootIds_;
    std::unordered_map<std::uint64_t, std::size_t> indexById_;
};

} // namespace yw::physics::bpsnext
