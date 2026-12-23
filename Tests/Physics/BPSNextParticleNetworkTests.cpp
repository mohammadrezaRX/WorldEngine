#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using yw::Vec3;
using namespace yw::physics::bpsnext;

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

bool contains(
    const std::vector<std::uint64_t>& values, std::uint64_t id) {
    for (const std::uint64_t value : values) {
        if (value == id) return true;
    }
    return false;
}

} // namespace

int main() {
    BPSParticleNetwork network;
    const std::vector<BPSParticleSeed> initial{
        {1U, state(1.0f, 0.001f, {0.0f, 0.0f, 0.0f})},
        {2U, state(1.0f, 0.001f, {0.15f, 0.0f, 0.0f})},
        {3U, state(1.0f, 0.001f, {0.0f, 0.18f, 0.0f})},
        {4U, state(1.0f, 0.001f, {0.0f, 0.0f, 0.195f})},
        {5U, state(1.0f, 0.001f, {-0.14f, 0.0f, 0.0f})},
        {6U, state(1.0f, 0.001f, {5.0f, 0.0f, 0.0f})}
    };
    if (!network.addParticles(initial) || !network.rebuildSpatialLinks()) {
        return fail("valid particles enter the 3D spatial network");
    }

    const auto firstStats = network.inspect();
    const auto neighbors1 = network.neighborsOf(1U);
    if (!firstStats.valid || firstStats.particleCount != 6U ||
        !contains(neighbors1, 2U) || !contains(neighbors1, 3U) ||
        !contains(neighbors1, 5U) || contains(neighbors1, 4U) ||
        contains(neighbors1, 6U)) {
        return fail("spatial hash links nearby particles in all 3D directions and excludes distant particles");
    }

    for (const std::uint64_t neighborId : neighbors1) {
        const auto* neighbor = network.findParticle(neighborId);
        if (neighbor == nullptr ||
            !contains(neighbor->neighborIds, 1U)) {
            return fail("every spatial link is reciprocal");
        }
    }

    BPSParticleState moved = state(
        1.0f, 0.001f, {5.1f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f});
    if (!network.updateState(2U, moved) ||
        contains(network.neighborsOf(1U), 2U) ||
        network.findParticle(2U)->neighborIds.empty()) {
        return fail("moving a particle rebuilds its local neighbor links");
    }

    if (!network.connect(1U, 6U) ||
        !contains(network.neighborsOf(1U), 6U) ||
        !contains(network.neighborsOf(6U), 1U)) {
        return fail("explicit interaction links are symmetric");
    }
    if (!network.disconnect(1U, 6U) ||
        contains(network.neighborsOf(1U), 6U) ||
        contains(network.neighborsOf(6U), 1U)) {
        return fail("explicit interaction links can be removed symmetrically");
    }

    if (!network.removeParticle(3U) ||
        network.findParticle(3U) != nullptr ||
        contains(network.neighborsOf(1U), 3U) ||
        network.inspect().particleCount != 5U) {
        return fail("removing a particle removes all reciprocal links");
    }

    const std::size_t beforeInvalid = network.particleCount();
    if (network.addParticle(0U, state(1,0.001f)) ||
        network.addParticle(1U, state(1,0.001f)) ||
        network.addParticle(7U, state(-1,0.001f)) ||
        network.addParticle(8U, state(1,0.0f))) {
        return fail("zero, duplicate and physically invalid particles are rejected");
    }
    if (network.particleCount() != beforeInvalid ||
        !network.inspect().valid) {
        return fail("rejected particle insertion leaves the graph unchanged");
    }

    BPSParticleNetwork invalidCoordinates;
    if (!invalidCoordinates.addParticle(
            90U, state(
                1.0f, 0.001f,
                {std::numeric_limits<float>::max(), 0.0f, 0.0f})) ||
        invalidCoordinates.rebuildSpatialLinks()) {
        return fail("unrepresentable spatial-hash coordinates fail closed");
    }

    // The top-level particle system keeps physical adjacency and split history
    // separate. Initial particles are active in the network and roots only in
    // the provenance record.
    BPSParticleSystem system;
    const std::vector<BPSParticleSeed> systemSeeds{
        {100U, state(10.0f, 0.01f, {-0.1f, 0.0f, 0.0f})},
        {101U, state(10.0f, 0.01f, {0.1f, 0.0f, 0.0f})}
    };
    if (!system.addInitialParticles(systemSeeds) ||
        system.network().particleCount() != 2U ||
        system.lineage().particleCount() != 2U ||
        system.lineage().branchEventCount() != 0U ||
        !system.lineage().inspect() ||
        !system.network().inspect().valid) {
        return fail("bulk particle initialization builds network and lineage together");
    }
    if (system.addInitialParticles({
            {102U, state(1,0.001f)}, {102U, state(1,0.001f)}}) ||
        system.network().particleCount() != 2U ||
        system.lineage().particleCount() != 2U) {
        return fail("duplicate bulk initialization is rejected transactionally");
    }

    const auto systemIds = system.network().particleIds();
    if (systemIds.size() != 2U || systemIds[0] != 100U ||
        systemIds[1] != 101U) {
        return fail("active particle IDs are enumerable in deterministic order");
    }

    system.clear();
    if (system.network().particleCount() != 0U ||
        system.lineage().particleCount() != 0U ||
        !system.lineage().inspect() ||
        !system.network().inspect().valid) {
        return fail("clearing the particle system resets both independent structures");
    }

    std::cout << "NETWORK particles=" << firstStats.particleCount
              << " links=" << firstStats.undirectedLinkCount
              << " isolated=" << firstStats.isolatedParticleCount
              << " maxDegree=" << firstStats.maximumNeighborCount << '\n';
    std::cout << "PASS: BPSNext spatial particle network tests.\n";
    return 0;
}
