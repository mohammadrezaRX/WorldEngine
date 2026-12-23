#include "YourWorld/Physics/BPSNext/ParticleHierarchy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w) &&
        std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

double quaternionLengthSquared(const Quaternion& value) noexcept {
    return static_cast<double>(value.w) * value.w +
        static_cast<double>(value.x) * value.x +
        static_cast<double>(value.y) * value.y +
        static_cast<double>(value.z) * value.z;
}

Quaternion normalized(Quaternion value) noexcept {
    const double lengthSquared = quaternionLengthSquared(value);
    if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-20) {
        return {};
    }
    const float inverseLength =
        static_cast<float>(1.0 / std::sqrt(lengthSquared));
    value.w *= inverseLength;
    value.x *= inverseLength;
    value.y *= inverseLength;
    value.z *= inverseLength;
    return value;
}

bool validState(const BPSParticleState& state) noexcept {
    if (!finite(state.position) || !finite(state.orientation) ||
        !finite(state.linearVelocity) || !finite(state.angularMomentum) ||
        !std::isfinite(state.massKg) || state.massKg <= 0.0f ||
        !std::isfinite(state.solidVolumeM3) ||
        state.solidVolumeM3 <= 0.0f) {
        return false;
    }

    const double orientationLengthSquared =
        quaternionLengthSquared(state.orientation);
    const double density =
        static_cast<double>(state.massKg) / state.solidVolumeM3;
    if (!std::isfinite(orientationLengthSquared) ||
        orientationLengthSquared <= 1.0e-20 ||
        !std::isfinite(density) ||
        density > std::numeric_limits<float>::max()) {
        return false;
    }

    const Vec3 linearMomentum =
        state.linearVelocity * state.massKg;
    return finite(linearMomentum);
}

} // namespace

bool BPSParticleHierarchy::addRoot(
    std::uint64_t id, const BPSParticleState& state) {
    if (id == 0U || indexById_.contains(id) || !validState(state)) {
        return false;
    }

    BPSParticleNode node;
    node.id = id;
    node.parentId = 0U;
    node.state = state;
    node.state.orientation = normalized(node.state.orientation);

    const std::size_t index = nodes_.size();
    nodes_.push_back(std::move(node));
    indexById_.emplace(id, index);
    rootIds_.push_back(id);
    return true;
}

bool BPSParticleHierarchy::addChildren(
    std::uint64_t parentId,
    const std::vector<BPSParticleSeed>& children) {
    const auto parentEntry = indexById_.find(parentId);
    if (parentId == 0U || parentEntry == indexById_.end()) {
        return false;
    }
    if (children.size() < 2U) return false;

    const std::size_t parentIndex = parentEntry->second;
    if (!nodes_[parentIndex].isLeaf()) return false;

    std::unordered_set<std::uint64_t> pendingIds;
    pendingIds.reserve(children.size());
    std::vector<BPSParticleNode> pendingNodes;
    pendingNodes.reserve(children.size());

    for (const BPSParticleSeed& child : children) {
        if (child.id == 0U || child.id == parentId ||
            !pendingIds.insert(child.id).second ||
            indexById_.contains(child.id) ||
            !validState(child.state)) {
            return false;
        }

        BPSParticleNode node;
        node.id = child.id;
        node.parentId = parentId;
        node.state = child.state;
        node.state.orientation = normalized(node.state.orientation);
        pendingNodes.push_back(std::move(node));
    }

    // All semantic checks complete before mutating the hierarchy.
    nodes_.reserve(nodes_.size() + pendingNodes.size());
    indexById_.reserve(indexById_.size() + pendingNodes.size());
    nodes_[parentIndex].childIds.reserve(pendingNodes.size());

    for (BPSParticleNode& child : pendingNodes) {
        const std::uint64_t childId = child.id;
        const std::size_t childIndex = nodes_.size();
        nodes_.push_back(std::move(child));
        indexById_.emplace(childId, childIndex);
        nodes_[parentIndex].childIds.push_back(childId);
    }
    return true;
}

const BPSParticleNode* BPSParticleHierarchy::findNode(
    std::uint64_t id) const noexcept {
    const auto found = indexById_.find(id);
    if (found == indexById_.end() || found->second >= nodes_.size()) {
        return nullptr;
    }
    return &nodes_[found->second];
}

std::vector<std::uint64_t> BPSParticleHierarchy::rootIds() const {
    return rootIds_;
}

std::vector<std::uint64_t> BPSParticleHierarchy::leafIds() const {
    std::vector<std::uint64_t> result;
    result.reserve(nodes_.size());
    for (const BPSParticleNode& node : nodes_) {
        if (node.isLeaf()) result.push_back(node.id);
    }
    return result;
}

std::optional<std::uint32_t> BPSParticleHierarchy::depthOf(
    std::uint64_t id) const noexcept {
    const BPSParticleNode* node = findNode(id);
    if (node == nullptr) return std::nullopt;

    std::uint32_t depth = 0U;
    while (node->parentId != 0U) {
        if (depth == std::numeric_limits<std::uint32_t>::max()) {
            return std::nullopt;
        }
        ++depth;
        node = findNode(node->parentId);
        if (node == nullptr || depth > nodes_.size()) {
            return std::nullopt;
        }
    }
    return depth;
}

ParticleHierarchyStats BPSParticleHierarchy::inspect() const {
    ParticleHierarchyStats result;
    result.nodeCount = nodes_.size();
    result.rootCount = rootIds_.size();

    const auto fail = [&result](
        ParticleHierarchyError error, std::uint64_t nodeId) {
        result.valid = false;
        result.error = error;
        result.errorNodeId = nodeId;
        return result;
    };

    if (indexById_.size() != nodes_.size()) {
        return fail(ParticleHierarchyError::IndexMismatch, 0U);
    }

    std::unordered_set<std::uint64_t> roots;
    roots.reserve(rootIds_.size());
    for (const std::uint64_t rootId : rootIds_) {
        const BPSParticleNode* root = findNode(rootId);
        if (root == nullptr || root->parentId != 0U ||
            !roots.insert(rootId).second) {
            return fail(ParticleHierarchyError::InvalidRoot, rootId);
        }
    }

    for (std::size_t i = 0U; i < nodes_.size(); ++i) {
        const BPSParticleNode& node = nodes_[i];
        const auto indexed = indexById_.find(node.id);
        if (node.id == 0U || indexed == indexById_.end() ||
            indexed->second != i) {
            return fail(ParticleHierarchyError::IndexMismatch, node.id);
        }
        if (!validState(node.state)) {
            return fail(ParticleHierarchyError::InvalidParticleState, node.id);
        }

        if (node.parentId == 0U) {
            if (!roots.contains(node.id)) {
                return fail(ParticleHierarchyError::InvalidRoot, node.id);
            }
        } else {
            const BPSParticleNode* parent = findNode(node.parentId);
            if (parent == nullptr) {
                return fail(ParticleHierarchyError::MissingParent, node.id);
            }
            if (std::count(
                    parent->childIds.begin(), parent->childIds.end(),
                    node.id) != 1) {
                return fail(
                    ParticleHierarchyError::ParentChildMismatch, node.id);
            }
        }

        std::unordered_set<std::uint64_t> localChildren;
        localChildren.reserve(node.childIds.size());
        for (const std::uint64_t childId : node.childIds) {
            if (!localChildren.insert(childId).second) {
                return fail(
                    ParticleHierarchyError::DuplicateChildReference, node.id);
            }
            const BPSParticleNode* child = findNode(childId);
            if (child == nullptr) {
                return fail(ParticleHierarchyError::MissingChild, node.id);
            }
            if (child->parentId != node.id) {
                return fail(
                    ParticleHierarchyError::ParentChildMismatch, childId);
            }
        }

        if (node.isLeaf()) ++result.leafCount;
        else ++result.branchCount;
    }

    // Iterative traversal avoids recursion depth limits for deeply branched trees.
    std::unordered_set<std::uint64_t> visited;
    visited.reserve(nodes_.size());
    std::vector<std::pair<std::uint64_t, std::uint32_t>> stack;
    stack.reserve(nodes_.size());
    for (const std::uint64_t rootId : rootIds_) {
        stack.emplace_back(rootId, 0U);
    }

    while (!stack.empty()) {
        const auto [nodeId, depth] = stack.back();
        stack.pop_back();
        if (!visited.insert(nodeId).second) {
            return fail(
                ParticleHierarchyError::MultipleParentsOrCycle, nodeId);
        }
        result.maximumDepth = std::max(result.maximumDepth, depth);

        const BPSParticleNode* node = findNode(nodeId);
        if (node == nullptr) {
            return fail(ParticleHierarchyError::MissingChild, nodeId);
        }
        if (depth == std::numeric_limits<std::uint32_t>::max() &&
            !node->childIds.empty()) {
            return fail(ParticleHierarchyError::MultipleParentsOrCycle, nodeId);
        }
        for (const std::uint64_t childId : node->childIds) {
            stack.emplace_back(childId, depth + 1U);
        }
    }

    if (visited.size() != nodes_.size()) {
        for (const BPSParticleNode& node : nodes_) {
            if (!visited.contains(node.id)) {
                return fail(
                    ParticleHierarchyError::DisconnectedNode, node.id);
            }
        }
        return fail(ParticleHierarchyError::DisconnectedNode, 0U);
    }

    result.valid = true;
    result.error = ParticleHierarchyError::None;
    return result;
}

void BPSParticleHierarchy::clear() noexcept {
    nodes_.clear();
    rootIds_.clear();
    indexById_.clear();
}

} // namespace yw::physics::bpsnext
