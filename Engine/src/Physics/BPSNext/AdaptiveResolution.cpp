#include "YourWorld/Physics/BPSNext/AdaptiveResolution.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_set>
namespace yw::physics::bpsnext {
namespace {
bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);
}
bool validSettings(const BPSAdaptiveResolutionSettings& s) noexcept {
    const std::array<float,5> weights{
        s.weightImpact,s.weightContact,s.weightAcceleration,
        s.weightShear,s.weightTangential};
    float total=0.0f;
    for(float w:weights) {
        if(!std::isfinite(w)||w<0.0f) return false;
        total+=w;
    }
    return s.maximumActiveParticles>0U&&
        s.maximumSplitsPerEvaluation>0U&&
        std::isfinite(s.minimumScoreToSplit)&&s.minimumScoreToSplit>=0.0f&&
        s.minimumScoreToSplit<=1.0f&&
        std::isfinite(s.minimumEquivalentDiameterMeters)&&
        s.minimumEquivalentDiameterMeters>0.0f&&
        std::isfinite(s.minimumRefinementFraction)&&
        s.minimumRefinementFraction>0.0f&&
        s.minimumRefinementFraction<1.0f&&
        std::isfinite(s.maximumRefinementFraction)&&
        s.maximumRefinementFraction>=s.minimumRefinementFraction&&
        s.maximumRefinementFraction<1.0f&&
        std::isfinite(s.normalImpulseForMaximumScoreNs)&&
        s.normalImpulseForMaximumScoreNs>0.0f&&
        std::isfinite(s.tangentialImpulseForMaximumScoreNs)&&
        s.tangentialImpulseForMaximumScoreNs>0.0f&&
        std::isfinite(s.accelerationForMaximumScoreMPerS2)&&
        s.accelerationForMaximumScoreMPerS2>0.0f&&
        std::isfinite(s.shearRateForMaximumScorePerS)&&
        s.shearRateForMaximumScorePerS>0.0f&&
        std::isfinite(s.contactCountForMaximumScore)&&
        s.contactCountForMaximumScore>0.0f&&
        std::isfinite(s.impactDistanceSigmaScale)&&
        s.impactDistanceSigmaScale>0.0f&&
        total>0.0f;
}
float saturate(float value) noexcept {
    return std::clamp(value,0.0f,1.0f);
}
float equivalentDiameter(float volume) noexcept {
    constexpr double sixOverPi=6.0/3.14159265358979323846;
    return static_cast<float>(std::cbrt(
        sixOverPi*static_cast<double>(volume)));
}
bool validObservation(const BPSAdaptiveObservation& o) noexcept {
    return o.particleId!=0U&&std::isfinite(o.normalImpulseNs)&&
        o.normalImpulseNs>=0.0f&&std::isfinite(o.tangentialImpulseNs)&&
        o.tangentialImpulseNs>=0.0f&&
        std::isfinite(o.accelerationMPerS2)&&o.accelerationMPerS2>=0.0f;
}
}
BPSAdaptiveResolutionPlan BPSAdaptiveResolutionController::evaluate(
    const BPSParticleNetwork& network,
    const std::vector<BPSAdaptiveObservation>& observations,
    const std::vector<BPSAdaptiveImpactSource>& impactSources,
    std::uint64_t frameIndex,
    const BPSAdaptiveResolutionSettings& settings) {
    BPSAdaptiveResolutionPlan plan;
    if(!validSettings(settings)||!network.inspect().valid||
       network.particleCount()>settings.maximumActiveParticles) return plan;
    std::unordered_map<std::uint64_t,BPSAdaptiveObservation> observationById;
    observationById.reserve(observations.size());
    for(const auto& observation:observations) {
        if(!validObservation(observation)||
           network.findParticle(observation.particleId)==nullptr||
           !observationById.emplace(observation.particleId,observation).second)
            return plan;
    }
    for(const auto& source:impactSources) {
        if(!finite(source.position)||
           !std::isfinite(source.influenceRadiusMeters)||
           source.influenceRadiusMeters<=0.0f||
           !std::isfinite(source.intensity)||source.intensity<0.0f||
           source.intensity>1.0f) return plan;
    }

    plan.activeParticleCount=network.particleCount();
    const std::size_t remainingCapacity=
        settings.maximumActiveParticles-plan.activeParticleCount;
    plan.availableSplitBudget=std::min(
        {remainingCapacity,settings.maximumSplitsPerEvaluation});
    plan.decisions.reserve(network.particleCount());
    double scoreSum=0.0;

    for(const std::uint64_t id:network.particleIds()) {
        const BPSNetworkParticle* particle=network.findParticle(id);
        if(particle==nullptr) return BPSAdaptiveResolutionPlan{};
        BPSAdaptiveObservation observation;
        observation.particleId=id;
        const auto observed=observationById.find(id);
        if(observed!=observationById.end()) observation=observed->second;

        const float diameter=equivalentDiameter(
            particle->state.solidVolumeM3);
        if(!std::isfinite(diameter)||diameter<=0.0f)
            return BPSAdaptiveResolutionPlan{};

        float impact=0.0f;
        for(const auto& source:impactSources) {
            const Vec3 delta=particle->state.position-source.position;
            const double distance=std::sqrt(
                static_cast<double>(delta.x)*delta.x+
                static_cast<double>(delta.y)*delta.y+
                static_cast<double>(delta.z)*delta.z);
            const double sigma=source.influenceRadiusMeters*
                settings.impactDistanceSigmaScale;
            const float influence=source.intensity*static_cast<float>(
                std::exp(-0.5*(distance*distance)/(sigma*sigma)));
            impact=std::max(impact,influence);
        }

        float maxShear=0.0f;
        for(const std::uint64_t neighborId:particle->neighborIds) {
            const BPSNetworkParticle* neighbor=network.findParticle(neighborId);
            if(neighbor==nullptr) return BPSAdaptiveResolutionPlan{};
            const Vec3 separation=neighbor->state.position-particle->state.position;
            const float distance=separation.length();
            if(distance>1.0e-6f) {
                const float relativeSpeed=
                    (neighbor->state.linearVelocity-
                     particle->state.linearVelocity).length();
                maxShear=std::max(maxShear,relativeSpeed/distance);
            }
        }

        const float normalScore=saturate(
            observation.normalImpulseNs/settings.normalImpulseForMaximumScoreNs);
        const float tangentScore=saturate(
            observation.tangentialImpulseNs/
            settings.tangentialImpulseForMaximumScoreNs);
        const float contactScore=saturate(
            static_cast<float>(observation.contactCount)/
            settings.contactCountForMaximumScore);
        const float accelerationScore=saturate(
            observation.accelerationMPerS2/
            settings.accelerationForMaximumScoreMPerS2);
        const float shearScore=saturate(
            maxShear/settings.shearRateForMaximumScorePerS);
        const float contactCombined=std::max(contactScore,normalScore);
        const double weightSum=static_cast<double>(
            settings.weightImpact+settings.weightContact+
            settings.weightAcceleration+settings.weightShear+
            settings.weightTangential);
        const float score=saturate(static_cast<float>(
            (settings.weightImpact*impact+
             settings.weightContact*contactCombined+
             settings.weightAcceleration*accelerationScore+
             settings.weightShear*shearScore+
             settings.weightTangential*tangentScore)/weightSum));

        BPSAdaptiveParticleDecision decision;
        decision.particleId=id;
        decision.refinementScore=score;
        decision.impactInfluence=impact;
        decision.localShearRatePerS=maxShear;
        decision.currentEquivalentDiameterMeters=diameter;
        const float thresholdSpan=std::max(
            1.0f-settings.minimumScoreToSplit,1.0e-6f);
        const float refinementSignal=score<settings.minimumScoreToSplit?
            0.0f:saturate(
                (score-settings.minimumScoreToSplit)/thresholdSpan);
        const float refineFraction=score<settings.minimumScoreToSplit?
            0.0f:settings.minimumRefinementFraction+
                (settings.maximumRefinementFraction-
                 settings.minimumRefinementFraction)*refinementSignal;
        decision.targetEquivalentDiameterMeters=
            diameter*(1.0f-refineFraction);

        if(diameter<=settings.minimumEquivalentDiameterMeters) {
            decision.reason=BPSAdaptiveDecisionReason::AtMinimumResolution;
        } else if(score<settings.minimumScoreToSplit) {
            decision.reason=BPSAdaptiveDecisionReason::BelowThreshold;
        } else if(refineFraction<settings.minimumRefinementFraction) {
            decision.reason=BPSAdaptiveDecisionReason::NoRefinementRequired;
        } else {
            const auto previous=lastBranchFrameByParticle_.find(id);
            if(previous!=lastBranchFrameByParticle_.end()&&
               frameIndex>=previous->second&&
               frameIndex-previous->second<settings.cooldownFrames) {
                decision.reason=BPSAdaptiveDecisionReason::Cooldown;
            } else {
                decision.shouldSplit=true;
                decision.reason=BPSAdaptiveDecisionReason::SplitAccepted;
            }
        }
        plan.maximumRefinementScore=std::max(
            plan.maximumRefinementScore,score);
        scoreSum+=score;
        plan.decisions.push_back(decision);
    }

    std::sort(plan.decisions.begin(),plan.decisions.end(),
        [](const auto& a,const auto& b) {
            if(a.refinementScore!=b.refinementScore)
                return a.refinementScore>b.refinementScore;
            return a.particleId<b.particleId;
        });
    std::size_t accepted=0U;
    for(auto& decision:plan.decisions) {
        if(!decision.shouldSplit) continue;
        if(accepted>=plan.availableSplitBudget) {
            decision.shouldSplit=false;
            decision.reason=plan.activeParticleCount>=
                settings.maximumActiveParticles?
                BPSAdaptiveDecisionReason::ParticleBudget:
                BPSAdaptiveDecisionReason::SplitBudget;
            continue;
        }
        plan.splitParticleIds.push_back(decision.particleId);
        ++accepted;
    }
    plan.acceptedSplitCount=accepted;
    plan.meanRefinementScore=plan.decisions.empty()?0.0f:
        static_cast<float>(scoreSum/plan.decisions.size());
    plan.valid=true;
    return plan;
}
void BPSAdaptiveResolutionController::notifyBranched(
    std::uint64_t particleId,std::uint64_t frameIndex) {
    if(particleId!=0U) lastBranchFrameByParticle_[particleId]=frameIndex;
}
void BPSAdaptiveResolutionController::clear() noexcept {
    lastBranchFrameByParticle_.clear();
}
} // namespace yw::physics::bpsnext
