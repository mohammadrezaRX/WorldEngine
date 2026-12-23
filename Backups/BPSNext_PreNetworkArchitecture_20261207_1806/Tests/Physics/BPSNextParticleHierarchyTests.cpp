#include "YourWorld/Physics/BPSNext/ParticleHierarchy.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using yw::Vec3;
using yw::physics::bpsnext::BPSParticleHierarchy;
using yw::physics::bpsnext::BPSParticleSeed;
using yw::physics::bpsnext::BPSParticleState;
using yw::physics::bpsnext::ParticleHierarchyError;

namespace {

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

BPSParticleState state(
    float mass, float volume, const Vec3& position = {},
    const Vec3& velocity = {}) {
    BPSParticleState result;
    result.position = position;
    result.linearVelocity = velocity;
    result.massKg = mass;
    result.solidVolumeM3 = volume;
    result.angularMomentum = {0.0f, 0.0f, 0.25f};
    return result;
}

bool contains(const std::vector<std::uint64_t>& values, std::uint64_t id) {
    for (const std::uint64_t value : values) {
        if (value == id) return true;
    }
    return false;
}

} // namespace

int main() {
    BPSParticleHierarchy hierarchy;

    if (!hierarchy.addRoot(1U, state(100.0f, 0.1f, {0,2,0}, {1,0,0}))) {
        return fail("valid root particle is accepted");
    }
    if (!hierarchy.addRoot(2U, state(12.0f, 0.012f, {4,2,0}))) {
        return fail("a second independent root is accepted");
    }

    const auto* root = hierarchy.findNode(1U);
    if (root == nullptr || !root->isLeaf() || root->parentId != 0U ||
        root->state.densityKgPerM3() < 999.9f ||
        root->state.densityKgPerM3() > 1000.1f ||
        root->state.linearMomentumKgMPerS().x != 100.0f) {
        return fail("root stores state and exposes derived density/momentum");
    }

    BPSParticleState invalidOrientation = state(1.0f, 1.0f);
    invalidOrientation.orientation = {0.0f, 0.0f, 0.0f, 0.0f};
    if (hierarchy.addRoot(1U, state(1,1)) ||
        hierarchy.addRoot(0U, state(1,1)) ||
        hierarchy.addRoot(3U, state(-1,1)) ||
        hierarchy.addRoot(4U, state(1,0)) ||
        hierarchy.addRoot(5U, invalidOrientation)) {
        return fail("zero, duplicate and invalid roots are rejected");
    }

    // Hierarchy topology registration only: the future Branching system will
    // construct these child states and enforce mass/volume/momentum transfer.
    const std::vector<BPSParticleSeed> firstBranch{
        {10U, state(25.0f, 0.025f, {-0.25f,2,0})},
        {11U, state(75.0f, 0.075f, {0.25f,2,0})}
    };
    if (!hierarchy.addChildren(1U, firstBranch)) {
        return fail("a root can receive a child set");
    }

    root = hierarchy.findNode(1U);
    const auto* child10 = hierarchy.findNode(10U);
    if (root == nullptr || root->isLeaf() || root->childIds.size() != 2U ||
        child10 == nullptr || child10->parentId != 1U || !child10->isLeaf()) {
        return fail("parent/child links are reciprocal and parent becomes inactive");
    }

    const std::size_t beforeRejectedBranch = hierarchy.nodeCount();
    if (hierarchy.addChildren(1U, firstBranch) ||
        hierarchy.addChildren(10U, {{20U, state(25,0.025f)}}) ||
        hierarchy.addChildren(999U, firstBranch) ||
        hierarchy.addChildren(11U, {{20U, state(-1,1)}, {21U, state(1,1)}}) ||
        hierarchy.addChildren(11U, {{20U, state(1,1)}, {20U, state(1,1)}}) ||
        hierarchy.addChildren(11U, {{10U, state(1,1)}, {21U, state(1,1)}}) ||
        hierarchy.addChildren(11U, {{20U, state(1,1)}, {21U, state(0,1)}})) {
        return fail("invalid, duplicate, non-leaf and undersized branches are rejected");
    }
    if (hierarchy.nodeCount() != beforeRejectedBranch) {
        return fail("rejected child registration leaves hierarchy unchanged");
    }

    const std::vector<BPSParticleSeed> nestedBranch{
        {20U, state(6.25f, 0.00625f, {-0.4f,2,0})},
        {21U, state(6.25f, 0.00625f, {-0.2f,2,0})},
        {22U, state(6.25f, 0.00625f, {0.0f,2,0})},
        {23U, state(6.25f, 0.00625f, {0.2f,2,0})}
    };
    if (!hierarchy.addChildren(10U, nestedBranch)) {
        return fail("a leaf can be branched at a deeper level");
    }

    const auto stats = hierarchy.inspect();
    const auto leaves = hierarchy.leafIds();
    const auto roots = hierarchy.rootIds();
    if (!stats.valid || stats.error != ParticleHierarchyError::None ||
        stats.nodeCount != 8U || stats.rootCount != 2U ||
        stats.branchCount != 2U || stats.leafCount != 6U ||
        stats.maximumDepth != 2U || roots.size() != 2U ||
        !contains(roots, 1U) || !contains(roots, 2U) ||
        leaves.size() != 6U || contains(leaves, 1U) ||
        contains(leaves, 10U) || !contains(leaves, 11U) ||
        !contains(leaves, 2U) || !contains(leaves, 20U) ||
        !contains(leaves, 21U) || !contains(leaves, 22U) ||
        !contains(leaves, 23U)) {
        return fail("forest statistics and active leaf set are correct");
    }

    const auto rootDepth = hierarchy.depthOf(1U);
    const auto nestedDepth = hierarchy.depthOf(23U);
    if (!rootDepth.has_value() || *rootDepth != 0U ||
        !nestedDepth.has_value() || *nestedDepth != 2U ||
        hierarchy.depthOf(404U).has_value()) {
        return fail("node depth queries handle roots, descendants and missing IDs");
    }

    hierarchy.clear();
    const auto cleared = hierarchy.inspect();
    if (hierarchy.nodeCount() != 0U || hierarchy.rootCount() != 0U ||
        !cleared.valid || cleared.nodeCount != 0U ||
        cleared.rootCount != 0U || cleared.leafCount != 0U) {
        return fail("clear resets an empty, valid hierarchy");
    }

    std::cout << "HIERARCHY nodes=8 roots=2 branches=2 leaves=6 maxDepth=2\n";
    std::cout << "PASS: BPSNext particle hierarchy tests.\n";
    return 0;
}
