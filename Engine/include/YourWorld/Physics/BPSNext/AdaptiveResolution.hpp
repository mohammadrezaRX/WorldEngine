#pragma once
#include "YourWorld/Physics/BPSNext/ParticleNetwork.hpp"
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>
namespace yw::physics::bpsnext {
struct BPSAdaptiveObservation final {
    std::uint64_t particleId = 0U;
    float normalImpulseNs = 0.0f;
    float tangentialImpulseNs = 0.0f;
    float accelerationMPerS2 = 0.0f;
    std::uint32_t contactCount = 0U;
};
struct BPSAdaptiveImpactSource final {
    Vec3 position{};
    float influenceRadiusMeters = 0.1f;
    float intensity = 1.0f;
};
struct BPSAdaptiveResolutionSettings final {
    std::size_t maximumActiveParticles = 100000U;
    std::size_t maximumSplitsPerEvaluation = 64U;
    std::uint64_t cooldownFrames = 8U;
    float minimumScoreToSplit = 0.55f;
    float minimumEquivalentDiameterMeters = 0.001f;
    float minimumRefinementFraction = 0.08f;
    float maximumRefinementFraction = 0.5f;
    float normalImpulseForMaximumScoreNs = 1.0f;
    float tangentialImpulseForMaximumScoreNs = 0.75f;
    float accelerationForMaximumScoreMPerS2 = 20.0f;
    float shearRateForMaximumScorePerS = 15.0f;
    float contactCountForMaximumScore = 6.0f;
    float impactDistanceSigmaScale = 1.0f;
    float weightImpact = 0.35f;
    float weightContact = 0.2f;
    float weightAcceleration = 0.15f;
    float weightShear = 0.2f;
    float weightTangential = 0.1f;
};
enum class BPSAdaptiveDecisionReason : std::uint8_t {
    SplitAccepted = 0U, BelowThreshold, AtMinimumResolution,
    Cooldown, ParticleBudget, SplitBudget, NoRefinementRequired
};
struct BPSAdaptiveParticleDecision final {
    std::uint64_t particleId = 0U;
    float refinementScore = 0.0f;
    float impactInfluence = 0.0f;
    float localShearRatePerS = 0.0f;
    float currentEquivalentDiameterMeters = 0.0f;
    float targetEquivalentDiameterMeters = 0.0f;
    bool shouldSplit = false;
    BPSAdaptiveDecisionReason reason =
        BPSAdaptiveDecisionReason::BelowThreshold;
};
struct BPSAdaptiveResolutionPlan final {
    bool valid = false;
    std::vector<BPSAdaptiveParticleDecision> decisions;
    std::vector<std::uint64_t> splitParticleIds;
    std::size_t activeParticleCount = 0U;
    std::size_t availableSplitBudget = 0U;
    std::size_t acceptedSplitCount = 0U;
    float maximumRefinementScore = 0.0f;
    float meanRefinementScore = 0.0f;
};
class BPSAdaptiveResolutionController final {
public:
    [[nodiscard]] BPSAdaptiveResolutionPlan evaluate(
        const BPSParticleNetwork& network,
        const std::vector<BPSAdaptiveObservation>& observations,
        const std::vector<BPSAdaptiveImpactSource>& impactSources,
        std::uint64_t frameIndex,
        const BPSAdaptiveResolutionSettings& settings = {});
    void notifyBranched(std::uint64_t particleId,std::uint64_t frameIndex);
    void clear() noexcept;
private:
    std::unordered_map<std::uint64_t,std::uint64_t> lastBranchFrameByParticle_;
};
} // namespace yw::physics::bpsnext
