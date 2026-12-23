#pragma once

#include "YourWorld/Physics/BPSNext/ContactSolver.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::physics::bpsnext {

struct ContactPersistenceSettings final {
    float localAnchorMatchTolerance = 0.025f;
    float minimumNormalAlignment = 0.85f;
    std::uint64_t maximumFramesWithoutContact = 1U;
};

struct ContactPersistenceStats final {
    std::uint32_t matchedPoints = 0U;
    std::uint32_t newPoints = 0U;
    std::uint32_t unmatchedCachedPoints = 0U;
    std::uint32_t expiredPairs = 0U;
};

struct ContactPairKey final {
    std::uint64_t bodyA = 0U;
    std::uint64_t bodyB = 0U;
};

class ContactPersistence final {
public:
    // Pair order is significant and must match the A/B order used by the
    // manifold and solver. IDs must be unique, nonzero, and distinct.
    [[nodiscard]] ContactWarmStart prepareWarmStart(
        ContactPairKey key,
        const ContactSolverBody& bodyA,
        const ContactSolverBody& bodyB,
        const ContactManifold& manifold,
        std::uint64_t frameIndex,
        float timeStepSeconds,
        const ContactPersistenceSettings& settings = {},
        ContactPersistenceStats* stats = nullptr) const;

    // Stores only a successful solver result. Local anchors and local contact
    // normal are saved so body motion does not invalidate world-space points.
    [[nodiscard]] bool storeSolvedContacts(
        ContactPairKey key,
        const ContactSolverBody& bodyA,
        const ContactSolverBody& bodyB,
        const ContactManifold& manifold,
        const ContactSolveResult& solveResult,
        std::uint64_t frameIndex,
        float timeStepSeconds);

    std::uint32_t prune(
        std::uint64_t currentFrame,
        std::uint64_t maximumFramesWithoutContact = 1U);

    void clear() noexcept;
    [[nodiscard]] bool erase(ContactPairKey key) noexcept;
    [[nodiscard]] std::size_t cachedPairCount() const noexcept;

private:
    struct PairKeyHash final {
        [[nodiscard]] std::size_t operator()(
            const ContactPairKey& key) const noexcept;
    };

    struct CachedPoint final {
        std::uint32_t featureA = 0xffffffffU;
        std::uint32_t featureB = 0xffffffffU;
        Vec3 localAnchorA{};
        Vec3 localAnchorB{};
        Vec3 localFrictionImpulseA{};
        float normalImpulseNs = 0.0f;
    };

    struct PairCache final {
        Vec3 localNormalA{};
        float timeStepSeconds = 0.0f;
        std::uint64_t lastUpdatedFrame = 0U;
        std::vector<CachedPoint> points;
    };

    struct PairKeyEqual final {
        [[nodiscard]] bool operator()(
            const ContactPairKey& lhs,
            const ContactPairKey& rhs) const noexcept;
    };

    std::unordered_map<ContactPairKey, PairCache,
                       PairKeyHash, PairKeyEqual> pairs_;
};

} // namespace yw::physics::bpsnext
