#pragma once

#include "YourWorld/Physics/BPSNext/BroadPhase.hpp"
#include "YourWorld/Physics/BPSNext/ContactPersistence.hpp"
#include "YourWorld/Physics/BPSNext/GranularContactModel.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::physics::bpsnext {

struct SimulationBody final {
    std::uint64_t id = 0U;
    const ParticleGeometry* geometry = nullptr;
    float solidVolumeM3 = 0.0f;
    bool isStatic = false;
    ContactSolverBody motion{};
    bool isSleeping = false;
    float sleepTimerSeconds = 0.0f;
};

struct SimulationWorldSettings final {
    Vec3 gravity{0.0f, -9.81f, 0.0f};
    // Exponential velocity damping rates (s^-1). Zero preserves an undamped
    // idealized world; granular scenes may enable calibrated dissipation.
    float linearDampingPerSecond = 0.0f;
    float angularDampingPerSecond = 0.0f;
    // Optional speculative contact range. When enabled, closing pairs within
    // this gap are stopped before they numerically penetrate one another.
    float speculativeContactDistanceMeters = 0.0f;
    BroadPhaseSettings broadPhase{};
    GjkEpaSettings narrowPhase{};
    ContactManifoldSettings manifold{};
    ContactSolverSettings solver{};
    GranularContactSettings granularContact{};
    ContactPersistenceSettings persistence{};
    std::uint64_t maximumContactCacheAgeFrames = 1U;

    // Continuous collision detection uses conservative advancement over swept
    // broad-phase bounds. Slow pairs stay on the discrete path.
    bool enableContinuousCollisionDetection = true;
    std::uint32_t maximumCcdIterations = 32U;
    std::uint32_t maximumCcdImpactsPerStep = 8U;
    float ccdTargetDistanceMeters = 2.5e-4f;
    float ccdMotionThreshold = 0.1f; // fraction of the smaller body's diameter
    float ccdSafetyFactor = 0.8f;
    float ccdTimeToleranceSeconds = 1.0e-6f;

    // Quiet dynamic bodies sleep after remaining below both thresholds for
    // this duration. Contacts and external impulses can wake them again.
    float sleepLinearVelocityThresholdMPerS = 0.012f;
    float sleepAngularVelocityThresholdRadPerS = 0.025f;
    float sleepTimeThresholdSeconds = 0.75f;
};

enum class CcdFailureReason : std::uint8_t {
    None = 0U,
    InvalidSweptBroadPhase,
    InvalidTimeOfImpact,
    InvalidImpactContact,
    InvalidImpactManifold,
    InvalidImpactSolve,
    ImpactLimitReached
};

struct SimulationStepResult final {
    bool valid = false;
    CcdFailureReason ccdFailureReason = CcdFailureReason::None;
    std::uint32_t ccdFailureDetail = 0U;
    std::uint32_t ccdFailureGjkIterations = 0U;
    float ccdFailureDistanceMeters = 0.0f;
    std::uint64_t frameIndex = 0U;
    std::size_t bodyCount = 0U;
    std::size_t dynamicBodyCount = 0U;
    BroadPhaseDiagnostics broadPhase{};
    std::size_t narrowPhaseTests = 0U;
    std::size_t invalidNarrowPhasePairs = 0U;
    std::size_t invalidManifoldPairs = 0U;
    std::size_t invalidSolverPairs = 0U;
    std::size_t invalidGjkInputPairs = 0U;
    std::size_t nonConvergedGjkPairs = 0U;
    std::uint32_t maximumGjkIterationsUsed = 0U;
    std::size_t touchingPairs = 0U;
    std::size_t ccdSweptCandidatePairs = 0U;
    std::size_t ccdTests = 0U;
    std::size_t ccdImpacts = 0U;
    std::size_t ccdIterations = 0U;
    std::size_t ccdFailedPairs = 0U;
    std::size_t confirmedContacts = 0U;
    std::size_t manifoldPoints = 0U;
    std::size_t solvedPairs = 0U;
    std::size_t warmStartedPoints = 0U;
    std::uint32_t expiredContactPairs = 0U;
    float maximumPenetrationDepth = 0.0f;
    float maximumEpaPenetrationDepth = 0.0f;
    float epaPenetrationAtMaximumManifoldDepth = 0.0f;
    std::uint64_t maximumPenetrationBodyA = 0U;
    std::uint64_t maximumPenetrationBodyB = 0U;
    float totalNormalImpulseNs = 0.0f;
    float totalFrictionImpulseNs = 0.0f;
    float totalRollingResistanceImpulseNsM = 0.0f;
    float totalTorsionalResistanceImpulseNsM = 0.0f;
    float totalGranularDissipatedEnergyJ = 0.0f;
};

// Standalone convex-body simulation with a discrete solver and selective
// conservative-advancement CCD for high-motion pairs. It owns body states and
// contact persistence, while geometry objects remain caller-owned and must
// outlive every body that references them. Body IDs are unique, nonzero/stable.
class SimulationWorld final {
public:
    explicit SimulationWorld(
        const SimulationWorldSettings& settings = {});

    [[nodiscard]] bool addDynamicBody(
        std::uint64_t id,
        const ParticleGeometry& geometry,
        const Vec3& position,
        float massKg,
        float solidVolumeM3,
        const Quaternion& orientation = {},
        const Vec3& linearVelocity = {},
        const Vec3& angularVelocity = {},
        float restitution = 0.0f,
        float staticFriction = 0.6f,
        float dynamicFriction = 0.45f);

    [[nodiscard]] bool addStaticBody(
        std::uint64_t id,
        const ParticleGeometry& geometry,
        const Vec3& position,
        float solidVolumeM3,
        const Quaternion& orientation = {},
        float restitution = 0.0f,
        float staticFriction = 0.6f,
        float dynamicFriction = 0.45f);

    // Applies a world-space impulse (N*s) at a world-space point (m).
    // The point may be off-center; the full local inertia tensor determines
    // the resulting angular-velocity change. Static bodies are rejected.
    [[nodiscard]] bool applyImpulseAtPoint(
        std::uint64_t id,
        const Vec3& impulseNs,
        const Vec3& worldPoint) noexcept;

    [[nodiscard]] bool removeBody(std::uint64_t id) noexcept;
    void clear() noexcept;

    [[nodiscard]] SimulationStepResult step(float timeStepSeconds);

    [[nodiscard]] std::size_t bodyCount() const noexcept {
        return bodies_.size();
    }
    [[nodiscard]] std::uint64_t frameIndex() const noexcept {
        return frameIndex_;
    }
    [[nodiscard]] const SimulationBody* bodyAt(
        std::size_t index) const noexcept;
    [[nodiscard]] const SimulationBody* findBody(
        std::uint64_t id) const noexcept;
    [[nodiscard]] std::size_t cachedContactPairCount() const noexcept {
        return persistence_.cachedPairCount();
    }
    [[nodiscard]] const SimulationWorldSettings& settings() const noexcept {
        return settings_;
    }

private:
    SimulationWorldSettings settings_{};
    SpatialHashBroadPhase broadPhase_;
    ContactPersistence persistence_;
    std::vector<SimulationBody> bodies_;
    // Body IDs are queried for every particle during bridge synchronization.
    // Keep direct indices instead of repeatedly scanning the full body array.
    std::unordered_map<std::uint64_t, std::size_t> bodyIndexById_;
    std::uint64_t frameIndex_ = 0U;
};

} // namespace yw::physics::bpsnext
