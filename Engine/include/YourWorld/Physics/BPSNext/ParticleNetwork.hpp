#pragma once

#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::physics::bpsnext {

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

// A live particle is an independent network member. Its neighbor IDs are
// symmetric spatial-proximity links, not parent/child ownership relations.
struct BPSNetworkParticle final {
    std::uint64_t id = 0U;
    BPSParticleState state{};
    std::vector<std::uint64_t> neighborIds;
};

struct BPSParticleNetworkSettings final {
    // A pair is linked when centerDistance <= scale * (equivalentRadiusA +
    // equivalentRadiusB) + skinDistanceMeters.
    float neighborDistanceScale = 1.5f;
    float skinDistanceMeters = 0.005f;
};

enum class BPSParticleNetworkError : std::uint8_t {
    None = 0U,
    InvalidSettings,
    InvalidParticleId,
    DuplicateParticleId,
    InvalidParticleState,
    MissingParticle,
    SelfLink,
    MissingNeighbor,
    DuplicateNeighbor,
    AsymmetricLink,
    InvalidSpatialCoordinate
};

struct BPSParticleNetworkStats final {
    bool valid = false;
    BPSParticleNetworkError error = BPSParticleNetworkError::None;
    std::uint64_t errorParticleId = 0U;
    std::size_t particleCount = 0U;
    std::size_t undirectedLinkCount = 0U;
    std::size_t isolatedParticleCount = 0U;
    std::size_t maximumNeighborCount = 0U;
};

// Spatial neighborhood graph for the currently active particles.
// The graph is rebuilt through a uniform spatial hash; no particle is a
// parent/child of another, and every live particle is independently active.
class BPSParticleNetwork final {
public:
    explicit BPSParticleNetwork(
        const BPSParticleNetworkSettings& settings = {});

    [[nodiscard]] bool addParticle(
        std::uint64_t id, const BPSParticleState& state);
    [[nodiscard]] bool addParticles(
        const std::vector<BPSParticleSeed>& particles);
    [[nodiscard]] bool updateState(
        std::uint64_t id, const BPSParticleState& state);
    // Transactional state update that also refreshes proximity links.
    [[nodiscard]] bool updateStates(
        const std::vector<BPSParticleSeed>& particles);
    // Fast bridge path for fixed-step synchronization. Proximity links remain
    // unchanged until the caller explicitly invokes rebuildSpatialLinks().
    [[nodiscard]] bool updateStatesWithoutSpatialRebuild(
        const std::vector<BPSParticleSeed>& particles);
    [[nodiscard]] bool removeParticle(std::uint64_t id) noexcept;

    // Explicit links are available for external interaction systems. A
    // spatial rebuild replaces them with the current proximity graph.
    [[nodiscard]] bool connect(std::uint64_t idA, std::uint64_t idB);
    [[nodiscard]] bool disconnect(
        std::uint64_t idA, std::uint64_t idB) noexcept;

    [[nodiscard]] bool rebuildSpatialLinks();
    [[nodiscard]] bool rebuildSpatialLinks(
        const BPSParticleNetworkSettings& settings);

    // Replaces one active particle with a prepared child set. The operation
    // validates/builds on a candidate network before committing.
    [[nodiscard]] bool replaceWithChildren(
        std::uint64_t parentId,
        const std::vector<BPSParticleSeed>& children);
    [[nodiscard]] bool replaceWithMerged(
        std::uint64_t sourceAId, std::uint64_t sourceBId,
        const BPSParticleSeed& mergedParticle);

    [[nodiscard]] const BPSNetworkParticle* findParticle(
        std::uint64_t id) const noexcept;
    [[nodiscard]] std::vector<std::uint64_t> particleIds() const;
    [[nodiscard]] std::vector<std::uint64_t> neighborsOf(
        std::uint64_t id) const;

    [[nodiscard]] std::size_t particleCount() const noexcept {
        return particles_.size();
    }
    [[nodiscard]] std::size_t linkCount() const noexcept;
    [[nodiscard]] const BPSParticleNetworkSettings& settings() const noexcept {
        return settings_;
    }

    [[nodiscard]] BPSParticleNetworkStats inspect() const;
    void clear() noexcept;

private:
    [[nodiscard]] std::size_t indexOf(
        std::uint64_t id) const noexcept;

    BPSParticleNetworkSettings settings_{};
    std::vector<BPSNetworkParticle> particles_;
    std::unordered_map<std::uint64_t, std::size_t> indexById_;
};

} // namespace yw::physics::bpsnext
