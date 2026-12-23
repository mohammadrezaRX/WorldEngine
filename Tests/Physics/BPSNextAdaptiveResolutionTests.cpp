#include "YourWorld/Physics/BPSNext/AdaptiveResolution.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace yw::physics::bpsnext;
using yw::Vec3;
namespace {
int fail(const char* m){std::cerr<<"FAIL: "<<m<<'\n';return 1;}
bool near(double a,double b,double e){return std::abs(a-b)<=e;}
BPSParticleState state(const Vec3& p,const Vec3& v={}) {
    BPSParticleState s;s.position=p;s.linearVelocity=v;
    s.massKg=1.0f;s.solidVolumeM3=0.001f;return s;
}
}
int main(){
    BPSParticleNetwork network;
    std::vector<BPSParticleSeed> seeds;
    std::uint64_t id=1U;
    for(int x=0;x<5;++x) for(int y=0;y<3;++y)
      for(int z=0;z<3;++z) {
        const Vec3 p{0.03f*x,0.03f*y,0.03f*z};
        const Vec3 v=(x==0)?Vec3{2.0f,0.0f,0.0f}:Vec3{};
        seeds.push_back({id++,state(p,v)});
      }
    if(!network.addParticles(seeds)||!network.rebuildSpatialLinks())
        return fail("adaptive fixture network is valid");

    BPSAdaptiveResolutionController controller;
    BPSAdaptiveResolutionSettings settings;
    settings.maximumActiveParticles=network.particleCount()+2U;
    settings.maximumSplitsPerEvaluation=10U;
    settings.minimumScoreToSplit=0.4f;
    settings.normalImpulseForMaximumScoreNs=1.0f;
    settings.contactCountForMaximumScore=3.0f;
    settings.accelerationForMaximumScoreMPerS2=10.0f;
    settings.shearRateForMaximumScorePerS=10.0f;
    settings.weightImpact=0.5f;
    settings.weightContact=0.2f;
    settings.weightAcceleration=0.1f;
    settings.weightShear=0.1f;
    settings.weightTangential=0.1f;
    std::vector<BPSAdaptiveObservation> observations{
        {1U,3.0f,1.0f,20.0f,8U}
    };
    const std::vector<BPSAdaptiveImpactSource> impacts{
        {{0.0f,0.0f,0.0f},0.055f,1.0f}
    };
    const auto plan=controller.evaluate(network,observations,impacts,10U,settings);
    if(!plan.valid||plan.decisions.size()!=network.particleCount()||
       plan.acceptedSplitCount==0U||plan.acceptedSplitCount>2U||
       plan.splitParticleIds.empty())
        return fail("hotspot produces a bounded set of split proposals");
    const auto hotDecision=std::find_if(plan.decisions.begin(),plan.decisions.end(),
        [](const auto& d){return d.particleId==1U;});
    const auto remoteDecision=std::find_if(plan.decisions.begin(),plan.decisions.end(),
        [](const auto& d){return d.particleId==45U;});
    if(hotDecision==plan.decisions.end()||
       hotDecision->impactInfluence<0.9f||!hotDecision->shouldSplit||
       remoteDecision==plan.decisions.end()||
       remoteDecision->impactInfluence>=0.1f||
       remoteDecision->reason!=BPSAdaptiveDecisionReason::BelowThreshold||
       !near(remoteDecision->targetEquivalentDiameterMeters,
             remoteDecision->currentEquivalentDiameterMeters,1.0e-5f))
        return fail("refinement falls with distance from the impact hotspot");
    for(const auto& d:plan.decisions) {
        if(d.refinementScore<0.0f||d.refinementScore>1.0f||
           d.targetEquivalentDiameterMeters>d.currentEquivalentDiameterMeters)
            return fail("refinement scores and target diameters remain bounded");
    }

    controller.notifyBranched(1U,10U);
    const auto cooldown=controller.evaluate(network,observations,impacts,11U,settings);
    const auto cooldownDecision=std::find_if(cooldown.decisions.begin(),
        cooldown.decisions.end(),[](const auto& d){return d.particleId==1U;});
    if(!cooldown.valid||cooldownDecision==cooldown.decisions.end()||
       cooldownDecision->reason!=BPSAdaptiveDecisionReason::Cooldown||
       cooldownDecision->shouldSplit)
        return fail("recently branched particle obeys the cooldown window");

    settings.maximumActiveParticles=network.particleCount();
    const auto noBudget=controller.evaluate(network,observations,impacts,30U,settings);
    if(!noBudget.valid||noBudget.acceptedSplitCount!=0U)
        return fail("active-particle cap blocks extra refinement");

    settings.maximumActiveParticles=network.particleCount()+20U;
    settings.maximumSplitsPerEvaluation=1U;
    const auto limited=controller.evaluate(network,observations,impacts,30U,settings);
    if(!limited.valid||limited.acceptedSplitCount>1U)
        return fail("per-evaluation split budget is enforced");

    const auto quiet=controller.evaluate(network,{}, {},40U,settings);
    if(!quiet.valid||quiet.acceptedSplitCount!=0U)
        return fail("quiet region without observations or impact sources remains coarse");

    auto badObservations=observations;
    badObservations.push_back(observations.front());
    if(controller.evaluate(network,badObservations,impacts,50U,settings).valid)
        return fail("duplicate particle observations are rejected");
    settings.minimumScoreToSplit=2.0f;
    if(controller.evaluate(network,observations,impacts,50U,settings).valid)
        return fail("invalid adaptive thresholds are rejected");

    controller.clear();
    std::cout<<"PASS: BPSNext adaptive resolution controller tests.\\n";
    return 0;
}
