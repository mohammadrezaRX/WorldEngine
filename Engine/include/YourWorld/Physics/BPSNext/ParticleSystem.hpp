#pragma once

#include "YourWorld/Physics/BPSNext/ParticleLineage.hpp"
#include "YourWorld/Physics/BPSNext/ParticleNetwork.hpp"

#include <cstdint>
#include <vector>

namespace yw::physics::bpsnext {

// Main BPS particle state: the live spatial network plus a separate,
// non-physical split-provenance record.
class BPSParticleSystem final {
public:
    explicit BPSParticleSystem(
        const BPSParticleNetworkSettings& settings = {});

    [[nodiscard]] bool addInitialParticle(
        std::uint64_t id, const BPSParticleState& state);
    [[nodiscard]] bool addInitialParticles(
        const std::vector<BPSParticleSeed>& particles);
    [[nodiscard]] bool updateParticleStates(
        const std::vector<BPSParticleSeed>& particles);
    [[nodiscard]] bool updateParticleStatesWithoutSpatialRebuild(
        const std::vector<BPSParticleSeed>& particles);

    // Called only after all split geometry and conserved child states have
    // been prepared. Replaces the active parent with active network children
    // and records the split separately as lineage metadata.
    [[nodiscard]] bool commitBranch(
        std::uint64_t parentId,
        const std::vector<BPSParticleSeed>& children);
    [[nodiscard]] bool commitMerge(
        std::uint64_t sourceAId, std::uint64_t sourceBId,
        const BPSParticleSeed& mergedParticle);

    [[nodiscard]] const BPSNetworkParticle* findParticle(
        std::uint64_t id) const noexcept {
        return network_.findParticle(id);
    }

    [[nodiscard]] BPSParticleNetwork& network() noexcept {
        return network_;
    }
    [[nodiscard]] const BPSParticleNetwork& network() const noexcept {
        return network_;
    }
    [[nodiscard]] BPSParticleLineage& lineage() noexcept {
        return lineage_;
    }
    [[nodiscard]] const BPSParticleLineage& lineage() const noexcept {
        return lineage_;
    }

    void clear() noexcept;

private:
    BPSParticleNetwork network_;
    BPSParticleLineage lineage_;
};

} // namespace yw::physics::bpsnext
