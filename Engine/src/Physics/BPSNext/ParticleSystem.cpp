#include "YourWorld/Physics/BPSNext/ParticleSystem.hpp"

#include <utility>
#include <vector>

namespace yw::physics::bpsnext {

BPSParticleSystem::BPSParticleSystem(
    const BPSParticleNetworkSettings& settings)
    : network_(settings) {
}

bool BPSParticleSystem::addInitialParticle(
    std::uint64_t id, const BPSParticleState& state) {
    return addInitialParticles({BPSParticleSeed{id, state}});
}

bool BPSParticleSystem::addInitialParticles(
    const std::vector<BPSParticleSeed>& particles) {
    if (particles.empty()) return true;

    std::vector<std::uint64_t> ids;
    ids.reserve(particles.size());
    for (const BPSParticleSeed& particle : particles) {
        ids.push_back(particle.id);
    }

    BPSParticleNetwork nextNetwork = network_;
    BPSParticleLineage nextLineage = lineage_;
    if (!nextNetwork.addParticles(particles) ||
        !nextNetwork.rebuildSpatialLinks() ||
        !nextLineage.registerInitialParticles(ids)) {
        return false;
    }

    network_ = std::move(nextNetwork);
    lineage_ = std::move(nextLineage);
    return true;
}

bool BPSParticleSystem::updateParticleStates(
    const std::vector<BPSParticleSeed>& particles) {
    return network_.updateStates(particles);
}

bool BPSParticleSystem::updateParticleStatesWithoutSpatialRebuild(
    const std::vector<BPSParticleSeed>& particles) {
    return network_.updateStatesWithoutSpatialRebuild(particles);
}

bool BPSParticleSystem::commitBranch(
    std::uint64_t parentId,
    const std::vector<BPSParticleSeed>& children) {
    std::vector<std::uint64_t> childIds;
    childIds.reserve(children.size());
    for (const BPSParticleSeed& child : children) {
        childIds.push_back(child.id);
    }
    if (!lineage_.canRecordBranch(parentId, childIds)) return false;

    BPSParticleLineage nextLineage = lineage_;
    if (!nextLineage.recordBranch(parentId, childIds) ||
        !network_.replaceWithChildren(parentId, children)) {
        return false;
    }

    lineage_ = std::move(nextLineage);
    return true;
}

bool BPSParticleSystem::commitMerge(
    std::uint64_t sourceAId, std::uint64_t sourceBId,
    const BPSParticleSeed& mergedParticle) {
    if (!lineage_.canRecordMerge(
            sourceAId, sourceBId, mergedParticle.id)) {
        return false;
    }

    BPSParticleLineage nextLineage = lineage_;
    if (!nextLineage.recordMerge(
            sourceAId, sourceBId, mergedParticle.id) ||
        !network_.replaceWithMerged(
            sourceAId, sourceBId, mergedParticle)) {
        return false;
    }

    lineage_ = std::move(nextLineage);
    return true;
}

void BPSParticleSystem::clear() noexcept {
    network_.clear();
    lineage_.clear();
}

} // namespace yw::physics::bpsnext
