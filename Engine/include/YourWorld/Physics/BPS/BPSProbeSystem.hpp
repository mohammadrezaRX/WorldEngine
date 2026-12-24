#pragma once

#include "YourWorld/Math/Vec3.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace yw::physics::bps {

using ProbeId = std::uint64_t;

enum class ProbeLifecycleState : std::uint8_t {
    Dormant = 0U,
    Monitoring,
    Stable,
    Activated,
    Branching,
    ActiveSimulation,
    Settling
};

struct BPSProbeSeed final {
    ProbeId id = 0U;
    Vec3 position{};
    bool anchor = false;
    float influenceRadiusMeters = 0.45f;
};

struct BPSProbePositionUpdate final {
    ProbeId id = 0U;
    Vec3 observedMaterialPosition{};
};

struct BPSProbeImpact final {
    Vec3 position{};
    float normalImpulseNs = 0.0f;
    float tangentialImpulseNs = 0.0f;
    float influenceRadiusMeters = 0.5f;
    std::uint32_t contactCount = 1U;
    Vec3 direction{0.0f, -1.0f, 0.0f};
};

struct BPSProbeNode final {
    ProbeId id = 0U;
    Vec3 position{};
    bool anchor = false;
    float influenceRadiusMeters = 0.45f;
    float activity = 0.0f;
    float normalImpulseNs = 0.0f;
    float tangentialImpulseNs = 0.0f;
    Vec3 motionSignal{};
    Vec3 pendingDisplacement{};
    std::uint32_t contactCount = 0U;
    std::vector<ProbeId> neighborIds;
};

struct BPSProbeSystemSettings final {
    std::size_t minimumAnchorCount = 4U;
    std::size_t maximumAnchorCount = 10U;
    std::size_t maximumActiveProbes = 60U;
    // Target local degree. The graph may use one additional edge on a node
    // when required to bridge two disconnected local components.
    std::size_t maximumNeighborsPerProbe = 6U;
    float maximumConnectionDistanceMeters = 3.0f;
    float normalImpulseForFullActivityNs = 1.0f;
    float tangentialImpulseForFullActivityNs = 0.75f;
    float activityDecayPerSecond = 1.8f;
    float neighborInfluence = 0.35f;
    float stableActivityThreshold = 0.025f;
    float displacementForFullActivityMeters = 0.10f;
    float stableDurationSeconds = 3.5f;
};

enum class BPSProbeError : std::uint8_t {
    None = 0U,
    InvalidSettings,
    AlreadyInitialized,
    NotInitialized,
    InvalidAnchorCount,
    InvalidProbe,
    DuplicateProbeId,
    ProbeBudgetExceeded,
    InvalidImpact
};

struct BPSProbeStats final {
    bool valid = false;
    BPSProbeError error = BPSProbeError::None;
    ProbeLifecycleState state = ProbeLifecycleState::Dormant;
    std::size_t activeProbeCount = 0U;
    std::size_t anchorCount = 0U;
    std::size_t branchCount = 0U;
    std::size_t undirectedLinkCount = 0U;
    float maximumActivity = 0.0f;
    float meanActivity = 0.0f;
    float stableSeconds = 0.0f;
};

// BPS is a sparse, non-physical guide network. Nodes never own mass, volume,
// collision geometry, or DEM bodies. DEM/surface solvers own physical response;
// this system only observes disturbances and adapts local sampling density.
class BPSProbeSystem final {
public:
    explicit BPSProbeSystem(
        const BPSProbeSystemSettings& settings = {});

    [[nodiscard]] bool initializeAnchors(
        const std::vector<BPSProbeSeed>& anchors);

    // Adds temporary guide probes around a disturbed region. These are graph
    // nodes only; no physical material is split or created.
    [[nodiscard]] bool addBranchProbes(
        const std::vector<BPSProbeSeed>& branches);

    // Material/DEM motion is reflected into the guide graph in one direction:
    // moving a guide never moves the material. The displacement activates the
    // affected guide and its local neighborhood.
    [[nodiscard]] bool updateProbePosition(
        ProbeId id, const Vec3& observedMaterialPosition);
    // Applies a complete frame's surface observations as one transaction and
    // rebuilds the sparse graph once, rather than once per moved guide.
    [[nodiscard]] bool updateObservedPositions(
        const std::vector<BPSProbePositionUpdate>& updates);

    // A DEM/contact/impact observation activates nearby probes with a
    // normalized Gaussian influence. Probe count cannot multiply impulse.
    [[nodiscard]] bool observeImpact(const BPSProbeImpact& impact);

    // Activity diffuses through weighted neighbors using a normalized average.
    // Temporary branches are pruned only after the external material solver
    // reports physical stability and BPS activity has remained low long enough.
    [[nodiscard]] bool update(float deltaTimeSeconds, bool materialStable);

    [[nodiscard]] bool pruneTemporaryBranches();
    void clearActivity() noexcept;
    void clear() noexcept;

    [[nodiscard]] float sampleLocalActivity(
        const Vec3& worldPosition) const noexcept;
    [[nodiscard]] Vec3 sampleLocalMotion(
        const Vec3& worldPosition) const noexcept;
    [[nodiscard]] const BPSProbeNode* findProbe(ProbeId id) const noexcept;
    [[nodiscard]] const std::vector<BPSProbeNode>& probes() const noexcept {
        return probes_;
    }
    [[nodiscard]] std::size_t anchorCount() const noexcept;
    [[nodiscard]] std::size_t branchCount() const noexcept;
    [[nodiscard]] const BPSProbeSystemSettings& settings() const noexcept {
        return settings_;
    }
    [[nodiscard]] BPSProbeStats inspect() const noexcept;

private:
    [[nodiscard]] bool validSettings() const noexcept;
    [[nodiscard]] bool rebuildLinks(
        std::vector<BPSProbeNode>& probes) const;
    [[nodiscard]] std::size_t indexOf(ProbeId id) const noexcept;

    BPSProbeSystemSettings settings_{};
    std::vector<BPSProbeNode> probes_;
    bool initialized_ = false;
    float stableSeconds_ = 0.0f;
    ProbeLifecycleState state_ = ProbeLifecycleState::Dormant;
};

} // namespace yw::physics::bps
