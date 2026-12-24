#include "YourWorld/Physics/BPS/BPSProbeSystem.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using namespace yw;
using namespace yw::physics::bps;

namespace {

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

BPSProbeSeed anchor(ProbeId id, Vec3 position) {
    return {id, position, true, 0.65f};
}

BPSProbeSeed branch(ProbeId id, Vec3 position) {
    return {id, position, false, 0.28f};
}

bool symmetricLinks(const BPSProbeSystem& system) {
    for (const auto& probe : system.probes()) {
        for (const ProbeId neighborId : probe.neighborIds) {
            const BPSProbeNode* neighbor = system.findProbe(neighborId);
            if (neighbor == nullptr ||
                std::find(neighbor->neighborIds.begin(),
                          neighbor->neighborIds.end(), probe.id) ==
                    neighbor->neighborIds.end()) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

int main() {
    BPSProbeSystemSettings settings;
    settings.maximumActiveProbes = 16U;
    settings.maximumNeighborsPerProbe = 4U;
    settings.maximumConnectionDistanceMeters = 2.5f;
    settings.activityDecayPerSecond = 2.0f;
    settings.stableDurationSeconds = 0.8f;
    settings.stableActivityThreshold = 0.02f;

    BPSProbeSystem system(settings);
    const std::vector<BPSProbeSeed> tooFew{
        anchor(1U, {-1.0f, 0.0f, 0.0f}),
        anchor(2U, {1.0f, 0.0f, 0.0f}),
        anchor(3U, {0.0f, 0.0f, 1.0f})
    };
    if (system.initializeAnchors(tooFew) ||
        system.inspect().valid) {
        return fail("fewer than four anchors are rejected");
    }

    const std::vector<BPSProbeSeed> anchors{
        anchor(1U, {-1.0f, 0.0f, 0.0f}),
        anchor(2U, {1.0f, 0.0f, 0.0f}),
        anchor(3U, {0.0f, 0.0f, -1.0f}),
        anchor(4U, {0.0f, 0.0f, 1.0f})
    };
    if (!system.initializeAnchors(anchors) ||
        !system.inspect().valid ||
        system.anchorCount() != 4U ||
        system.branchCount() != 0U ||
        !symmetricLinks(system)) {
        return fail("four sparse anchors initialize a symmetric guide graph");
    }

    BPSProbeSystemSettings invalidAnchorBudget = settings;
    invalidAnchorBudget.maximumAnchorCount = 11U;
    BPSProbeSystem invalidAnchorSystem(invalidAnchorBudget);
    if (invalidAnchorSystem.inspect().error != BPSProbeError::InvalidSettings ||
        invalidAnchorSystem.initializeAnchors(anchors)) {
        return fail("anchor count cannot exceed the architectural 4-10 range");
    }

    BPSProbeSystemSettings invalidProbeBudget = settings;
    invalidProbeBudget.maximumActiveProbes = 513U;
    BPSProbeSystem invalidBudgetSystem(invalidProbeBudget);
    if (invalidBudgetSystem.inspect().error != BPSProbeError::InvalidSettings ||
        invalidBudgetSystem.initializeAnchors(anchors)) {
        return fail("maximum probe budget is bounded against quadratic graph growth");
    }

    if (system.initializeAnchors(anchors)) {
        return fail("initial anchors cannot be initialized twice");
    }

    if (!system.updateProbePosition(1U, {-1.0f, 0.10f, 0.0f}) ||
        !system.inspect().valid ||
        system.inspect().state != ProbeLifecycleState::Activated ||
        system.sampleLocalActivity({-1.0f, 0.10f, 0.0f}) <= 0.5f ||
        system.sampleLocalMotion({-1.0f, 0.10f, 0.0f}).y <= 0.5f ||
        !symmetricLinks(system)) {
        return fail("observed surface displacement activates only the guide network");
    }
    const float movedProbeActivity = system.sampleLocalActivity(
        {-1.0f, 0.10f, 0.0f});
    if (system.updateProbePosition(
            1U, {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}) ||
        std::abs(system.sampleLocalActivity(
            {-1.0f, 0.10f, 0.0f}) - movedProbeActivity) > 1.0e-6f) {
        return fail("invalid observed positions are rejected transactionally");
    }

    // Small material-height updates must keep guides aligned without
    // continually resetting the stable dwell timer. Significant displacement
    // must still reactivate the network immediately.
    BPSProbeSystem stabilitySystem(settings);
    if (!stabilitySystem.initializeAnchors(anchors) ||
        !stabilitySystem.addBranchProbes({
            branch(5U, {-0.30f, 0.0f, -0.20f}),
            branch(6U, {0.30f, 0.0f, -0.20f}),
            branch(7U, {-0.30f, 0.0f, 0.20f}),
            branch(8U, {0.30f, 0.0f, 0.20f})
        })) {
        return fail("stability fixture creates its guide network");
    }
    (void)stabilitySystem.update(0.25f, true);
    const float stableBeforeSmallMove =
        stabilitySystem.inspect().stableSeconds;
    if (!stabilitySystem.updateProbePosition(
            1U, {-1.0f, 0.001f, 0.0f}) ||
        stabilitySystem.inspect().stableSeconds + 1.0e-6f <
            stableBeforeSmallMove) {
        return fail("sub-threshold surface drift does not reset BPS stability dwell");
    }
    (void)stabilitySystem.update(0.10f, true);
    if (stabilitySystem.inspect().stableSeconds < 0.34f ||
        stabilitySystem.inspect().state != ProbeLifecycleState::Settling) {
        return fail("small guide tracking preserves stable-state accumulation");
    }
    if (!stabilitySystem.updateProbePosition(
            1U, {-1.0f, 0.011f, 0.0f}) ||
        stabilitySystem.inspect().stableSeconds != 0.0f ||
        stabilitySystem.inspect().state != ProbeLifecycleState::Activated) {
        return fail("meaningful guide displacement restarts the stability lifecycle");
    }

    BPSProbeSystem batchSystem(settings);
    if (!batchSystem.initializeAnchors(anchors)) {
        return fail("batched-position fixture initializes anchors");
    }
    const Vec3 batchPositionBefore = batchSystem.findProbe(1U)->position;
    const Vec3 otherPositionBefore = batchSystem.findProbe(2U)->position;
    const std::vector<BPSProbePositionUpdate> invalidBatch{
        {1U, {-1.0f, 0.02f, 0.0f}},
        {2U, {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}}
    };
    if (batchSystem.updateObservedPositions(invalidBatch) ||
        (batchSystem.findProbe(1U)->position - batchPositionBefore).length() > 1.0e-6f ||
        (batchSystem.findProbe(2U)->position - otherPositionBefore).length() > 1.0e-6f ||
        batchSystem.inspect().state != ProbeLifecycleState::Monitoring ||
        !batchSystem.inspect().valid) {
        return fail("invalid batched surface observations are rejected atomically");
    }
    const std::vector<BPSProbePositionUpdate> validBatch{
        {1U, {-1.0f, 0.02f, 0.0f}},
        {2U, {1.0f, -0.02f, 0.0f}}
    };
    if (!batchSystem.updateObservedPositions(validBatch) ||
        batchSystem.inspect().state != ProbeLifecycleState::Activated ||
        !batchSystem.inspect().valid ||
        !symmetricLinks(batchSystem)) {
        return fail("valid batched surface observations update the graph once");
    }

    BPSProbeSystem slowMotionSystem(settings);
    if (!slowMotionSystem.initializeAnchors(anchors)) {
        return fail("slow-motion fixture initializes anchors");
    }
    for (int step = 1; step <= 3; ++step) {
        const float y = 0.001f * static_cast<float>(step);
        if (!slowMotionSystem.updateProbePosition(
                1U, {-1.0f, y, 0.0f})) {
            return fail("small material displacement samples are accepted");
        }
    }
    if (slowMotionSystem.inspect().state != ProbeLifecycleState::Activated ||
        slowMotionSystem.findProbe(1U)->activity <=
            settings.stableActivityThreshold) {
        return fail("slow cumulative material motion eventually activates a BPS guide");
    }

    const BPSProbeImpact impact{
        {0.0f, 0.0f, 0.0f}, 1.0f, 0.25f, 0.65f, 3U,
        {1.0f, 0.0f, 0.0f}
    };
    if (!system.observeImpact(impact)) {
        return fail("valid impact observation is accepted");
    }
    const float nearbyActivity = system.sampleLocalActivity({0.0f, 0.0f, 0.0f});
    const float remoteActivity = system.sampleLocalActivity({30.0f, 0.0f, 30.0f});
    if (nearbyActivity <= 0.0f ||
        nearbyActivity <= remoteActivity ||
        system.sampleLocalMotion({0.0f, 0.0f, 0.0f}).x <= 0.0f) {
        return fail("impact activity remains spatially localized");
    }

    const std::vector<BPSProbeSeed> branches{
        branch(5U, {9.70f, 0.0f, 9.80f}),
        branch(6U, {10.30f, 0.0f, 9.80f}),
        branch(7U, {9.70f, 0.0f, 10.20f}),
        branch(8U, {10.30f, 0.0f, 10.20f})
    };
    if (!system.addBranchProbes(branches) ||
        system.branchCount() != 4U ||
        system.inspect().activeProbeCount != 8U ||
        !symmetricLinks(system)) {
        return fail("branching adds local guide nodes without splitting material");
    }

    // The branch island is deliberately far from all original anchors. The
    // topology must remain connected, while its long bridge must not transmit
    // a local impact as a full-strength response to the distant anchor cluster.
    system.clearActivity();
    if (!system.observeImpact({
            {10.0f, 0.0f, 10.0f}, 1.0f, 0.2f, 0.7f, 3U,
            {0.0f, 1.0f, 0.0f}
        })) {
        return fail("distant branch impact is observed");
    }
    // update() returns false while material is unstable; that is expected.
    (void)system.update(0.1f, false);
    const BPSProbeNode* remoteBranch = system.findProbe(5U);
    const BPSProbeNode* distantAnchor = system.findProbe(1U);
    if (remoteBranch == nullptr || distantAnchor == nullptr ||
        remoteBranch->activity < 0.5f ||
        distantAnchor->activity > 0.05f) {
        return fail("distance-weighted links preserve local impact response");
    }

    if (system.pruneTemporaryBranches() || system.branchCount() != 4U) {
        return fail("direct pruning cannot bypass the material-stability dwell window");
    }

    const auto invalidBefore = system.inspect();
    const std::vector<BPSProbeSeed> duplicate{
        branch(5U, {0.0f, 0.0f, 0.0f})
    };
    if (system.addBranchProbes(duplicate) ||
        system.inspect().activeProbeCount != invalidBefore.activeProbeCount) {
        return fail("duplicate branch IDs are rejected transactionally");
    }
    const std::vector<BPSProbeSeed> budgetOverflow{
        branch(9U, {0.0f, 0.0f, 0.5f}),
        branch(10U, {0.0f, 0.0f, -0.5f}),
        branch(11U, {0.0f, 0.0f, 0.8f}),
        branch(12U, {0.0f, 0.0f, -0.8f}),
        branch(13U, {0.0f, 0.0f, 1.0f}),
        branch(14U, {0.0f, 0.0f, -1.0f}),
        branch(15U, {0.0f, 0.0f, 1.2f}),
        branch(16U, {0.0f, 0.0f, -1.2f}),
        branch(17U, {0.0f, 0.0f, 1.4f})
    };
    if (system.addBranchProbes(budgetOverflow) ||
        system.inspect().activeProbeCount != 8U) {
        return fail("active-probe budget rejects the whole branch batch");
    }

    system.clearActivity();

    // A large elapsed time alone is insufficient to prune while the material
    // solver still reports a moving/unstable surface.
    for (int i = 0; i < 80; ++i) {
        (void)system.update(0.1f, false);
    }
    if (system.branchCount() != 4U) {
        return fail("branches remain while the physical material is unstable");
    }

    // Even after the material is stable, the BPS signal must first decay below
    // its threshold and then remain quiet for the configured dwell interval.
    for (int i = 0; i < 100; ++i) {
        (void)system.update(0.1f, true);
    }
    const BPSProbeStats settled = system.inspect();
    if (!settled.valid ||
        settled.anchorCount != 4U ||
        settled.branchCount != 0U ||
        settled.activeProbeCount != 4U ||
        settled.state != ProbeLifecycleState::Stable ||
        !symmetricLinks(system)) {
        return fail("stable lifecycle prunes only temporary guides and retains anchors");
    }

    if (system.observeImpact({{}, 0.0f, 0.0f, 0.0f, 1U})) {
        return fail("zero-radius impact is rejected");
    }
    if (system.observeImpact({
            {}, 1.0f, 0.0f, 0.5f, 1U, {1.0e30f, 0.0f, 0.0f}
        })) {
        return fail("overflowing impact direction magnitude is rejected");
    }
    if (!system.inspect().valid ||
        system.observeImpact({
            {0.0f, 0.0f, 0.0f}, 1.0f, 0.0f, 0.5f, 1U, {}
        })) {
        return fail("invalid observations do not corrupt the graph");
    }

    system.clear();
    if (system.inspect().valid || !system.probes().empty()) {
        return fail("clear releases the complete probe network");
    }

    std::cout << "PASS: BPS sparse probe architecture tests.\n";
    return 0;
}
