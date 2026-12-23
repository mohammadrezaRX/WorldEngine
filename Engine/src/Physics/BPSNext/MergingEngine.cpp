#include "YourWorld/Physics/BPSNext/MergingEngine.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>
namespace yw::physics::bpsnext {
namespace {
constexpr std::array<Triangle,12> kBoxFaces{{
    {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,4,7},{0,7,3},
    {1,2,6},{1,6,5},{0,1,5},{0,5,4},{3,7,6},{3,6,2}
}};
bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);
}
bool finite(const Quaternion& q) noexcept {
    return std::isfinite(q.w)&&std::isfinite(q.x)&&
        std::isfinite(q.y)&&std::isfinite(q.z);
}
Quaternion normalized(Quaternion q) noexcept {
    const double n=static_cast<double>(q.w)*q.w+
        static_cast<double>(q.x)*q.x+static_cast<double>(q.y)*q.y+
        static_cast<double>(q.z)*q.z;
    if(!std::isfinite(n)||n<=1.0e-20) return {};
    const float inv=static_cast<float>(1.0/std::sqrt(n));
    q.w*=inv;q.x*=inv;q.y*=inv;q.z*=inv;return q;
}
Vec3 rotate(const Vec3& v,const Quaternion& q) noexcept {
    const Vec3 u{q.x,q.y,q.z};
    const Vec3 t=yw::cross(u,v)*2.0f;
    return v+t*q.w+yw::cross(u,t);
}
Vec3 inverseRotate(const Vec3& v,const Quaternion& q) noexcept {
    return rotate(v,Quaternion{q.w,-q.x,-q.y,-q.z});
}
bool finitePositive(float v) noexcept {
    return std::isfinite(v)&&v>0.0f;
}
bool validSettings(const BPSMergeSettings& s) noexcept {
    return finitePositive(s.maximumRelativeSpeedMPerS)&&
        std::isfinite(s.maximumDensityRelativeDifference)&&
        s.maximumDensityRelativeDifference>=0.0f&&
        std::isfinite(s.maximumCenterDistanceScale)&&
        s.maximumCenterDistanceScale>0.0f&&
        std::isfinite(s.distanceSkinMeters)&&s.distanceSkinMeters>=0.0f&&
        std::isfinite(s.maximumRecentNormalImpulseNs)&&
        s.maximumRecentNormalImpulseNs>=0.0f&&
        finitePositive(s.maximumAccelerationMPerS2)&&
        std::isfinite(s.energyRelativeTolerance)&&
        s.energyRelativeTolerance>=0.0f&&s.energyRelativeTolerance<=0.01f;
}
bool validObservation(const BPSMergeObservation& o) noexcept {
    return o.particleId!=0U&&std::isfinite(o.recentNormalImpulseNs)&&
        o.recentNormalImpulseNs>=0.0f&&
        std::isfinite(o.accelerationMPerS2)&&o.accelerationMPerS2>=0.0f;
}
float equivalentRadius(float volume) noexcept {
    constexpr double factor=3.0/(4.0*3.14159265358979323846);
    return static_cast<float>(std::cbrt(factor*volume));
}
bool angularVelocity(
    const ParticleGeometry& geometry,const BPSParticleState& state,
    Vec3& worldOmega,GeometryMassProperties& mass) noexcept {
    if(!finite(state.position)||!finite(state.orientation)||
       !finite(state.linearVelocity)||!finite(state.angularMomentum)||
       !finitePositive(state.massKg)||!finitePositive(state.solidVolumeM3))
        return false;
    const Quaternion q=normalized(state.orientation);
    mass=geometry.makeMassProperties(state.massKg,state.solidVolumeM3);
    if(!mass.valid) return false;
    const Vec3 localL=inverseRotate(state.angularMomentum,q);
    worldOmega=rotate(mass.inverseInertiaMultiply(localL),q);
    return finite(worldOmega);
}
double kineticEnergy(const BPSParticleState& s,const Vec3& omega) noexcept {
    return 0.5*static_cast<double>(s.massKg)*
        (static_cast<double>(s.linearVelocity.x)*s.linearVelocity.x+
         static_cast<double>(s.linearVelocity.y)*s.linearVelocity.y+
         static_cast<double>(s.linearVelocity.z)*s.linearVelocity.z)+
        0.5*(static_cast<double>(s.angularMomentum.x)*omega.x+
             static_cast<double>(s.angularMomentum.y)*omega.y+
             static_cast<double>(s.angularMomentum.z)*omega.z);
}
bool buildMergedBox(
    const ParticleGeometry& geometryA,const BPSParticleState& stateA,
    const GeometryMassProperties& massA,
    const ParticleGeometry& geometryB,const BPSParticleState& stateB,
    const GeometryMassProperties& massB,const Vec3& centerOfMass,
    float totalVolume,ParticleGeometry& output) {
    double hx=0.0,hy=0.0,hz=0.0;
    const auto accumulate=[&](
        const ParticleGeometry& geometry,const BPSParticleState& state,
        const GeometryMassProperties& mass) {
        const Quaternion q=normalized(state.orientation);
        for(const Vec3& vertex:geometry.vertices()) {
            const Vec3 world=state.position+rotate(
                vertex*mass.uniformScale,q);
            const Vec3 relative=world-centerOfMass;
            hx=std::max(hx,std::abs(static_cast<double>(relative.x)));
            hy=std::max(hy,std::abs(static_cast<double>(relative.y)));
            hz=std::max(hz,std::abs(static_cast<double>(relative.z)));
        }
    };
    accumulate(geometryA,stateA,massA);
    accumulate(geometryB,stateB,massB);
    hx=std::max(hx,1.0e-5);hy=std::max(hy,1.0e-5);hz=std::max(hz,1.0e-5);
    const double envelopeVolume=8.0*hx*hy*hz;
    const double scale=std::cbrt(static_cast<double>(totalVolume)/envelopeVolume);
    if(!std::isfinite(scale)||scale<=0.0) return false;
    hx*=scale;hy*=scale;hz*=scale;
    const double limit=std::numeric_limits<float>::max()*0.25;
    if(hx>limit||hy>limit||hz>limit) return false;
    const float x=static_cast<float>(hx);
    const float y=static_cast<float>(hy);
    const float z=static_cast<float>(hz);
    std::vector<Vec3> vertices{
        {-x,-y,-z},{x,-y,-z},{x,y,-z},{-x,y,-z},
        {-x,-y,z},{x,-y,z},{x,y,z},{-x,y,z}
    };
    return output.buildConvex(std::move(vertices),
        std::vector<Triangle>(kBoxFaces.begin(),kBoxFaces.end()));
}
}
BPSMergeCandidateList BPSMergingEngine::findCandidates(
    const BPSParticleNetwork& network,
    const std::vector<BPSMergeObservation>& observations,
    const BPSMergeSettings& settings) const {
    BPSMergeCandidateList result;
    if(!validSettings(settings)||!network.inspect().valid) {
        result.error=BPSMergeError::InvalidSettings;return result;
    }
    std::unordered_map<std::uint64_t,BPSMergeObservation> observed;
    observed.reserve(observations.size());
    for(const auto& o:observations) {
        if(!validObservation(o)||network.findParticle(o.particleId)==nullptr||
           !observed.emplace(o.particleId,o).second) {
            result.error=BPSMergeError::InvalidObservations;return result;
        }
    }
    for(const auto idA:network.particleIds()) {
        const auto* a=network.findParticle(idA);
        if(a==nullptr) {result.error=BPSMergeError::InvalidParticleNetwork;return result;}
        for(const auto idB:a->neighborIds) {
            if(idB<=idA) continue;
            const auto* b=network.findParticle(idB);
            if(b==nullptr) {result.error=BPSMergeError::InvalidParticleNetwork;return result;}
            const float densityA=a->state.densityKgPerM3();
            const float densityB=b->state.densityKgPerM3();
            const float meanDensity=0.5f*(densityA+densityB);
            const float densityDifference=std::abs(densityA-densityB)/
                std::max(meanDensity,1.0e-6f);
            const float relativeSpeed=
                (a->state.linearVelocity-b->state.linearVelocity).length();
            const float distance=
                (a->state.position-b->state.position).length();
            const float reach=settings.maximumCenterDistanceScale*
                (equivalentRadius(a->state.solidVolumeM3)+
                 equivalentRadius(b->state.solidVolumeM3))+
                settings.distanceSkinMeters;
            const auto oa=observed.find(idA),ob=observed.find(idB);
            const BPSMergeObservation sa=oa==observed.end()?BPSMergeObservation{idA}:oa->second;
            const BPSMergeObservation sb=ob==observed.end()?BPSMergeObservation{idB}:ob->second;
            if(densityDifference>settings.maximumDensityRelativeDifference||
               relativeSpeed>settings.maximumRelativeSpeedMPerS||
               distance>reach||
               sa.recentNormalImpulseNs>settings.maximumRecentNormalImpulseNs||
               sb.recentNormalImpulseNs>settings.maximumRecentNormalImpulseNs||
               sa.accelerationMPerS2>settings.maximumAccelerationMPerS2||
               sb.accelerationMPerS2>settings.maximumAccelerationMPerS2||
               sa.recentContactCount>settings.maximumRecentContactCount||
               sb.recentContactCount>settings.maximumRecentContactCount)
                continue;
            const float speedScore=relativeSpeed/settings.maximumRelativeSpeedMPerS;
            const float densityScore=settings.maximumDensityRelativeDifference>0.0f?
                densityDifference/settings.maximumDensityRelativeDifference:0.0f;
            const float impulseScore=settings.maximumRecentNormalImpulseNs>0.0f?
                std::max(sa.recentNormalImpulseNs,sb.recentNormalImpulseNs)/
                    settings.maximumRecentNormalImpulseNs:0.0f;
            const float accelerationScore=std::max(
                sa.accelerationMPerS2,sb.accelerationMPerS2)/
                settings.maximumAccelerationMPerS2;
            const float score=1.0f-std::clamp(std::max({
                speedScore,densityScore,impulseScore,accelerationScore}),0.0f,1.0f);
            result.candidates.push_back({
                idA,idB,score,relativeSpeed,densityDifference,distance
            });
        }
    }
    std::sort(result.candidates.begin(),result.candidates.end(),
        [](const auto& a,const auto& b) {
            if(a.compatibilityScore!=b.compatibilityScore)
                return a.compatibilityScore>b.compatibilityScore;
            if(a.particleAId!=b.particleAId) return a.particleAId<b.particleAId;
            return a.particleBId<b.particleBId;
        });
    result.valid=true;result.error=BPSMergeError::None;return result;
}
BPSMergeResult BPSMergingEngine::merge(
    BPSParticleSystem& system,std::uint64_t idA,std::uint64_t idB,
    std::uint64_t mergedId,const ParticleGeometry& geometryA,
    const ParticleGeometry& geometryB,
    const std::vector<BPSMergeObservation>& observations,
    const BPSMergeSettings& settings) const {
    BPSMergeResult result;result.sourceAId=idA;result.sourceBId=idB;
    result.mergedId=mergedId;
    if(!validSettings(settings)) {result.error=BPSMergeError::InvalidSettings;return result;}
    const auto* a=system.findParticle(idA);
    const auto* b=system.findParticle(idB);
    if(a==nullptr||b==nullptr||idA==idB||mergedId==0U||
       system.lineage().knows(mergedId)||system.findParticle(mergedId)!=nullptr) {
        result.error=BPSMergeError::ParticleNotFound;return result;
    }
    if(!std::binary_search(a->neighborIds.begin(),a->neighborIds.end(),idB)) {
        result.error=BPSMergeError::NotSpatialNeighbors;return result;
    }
    const auto candidateList=findCandidates(system.network(),observations,settings);
    if(!candidateList.valid) {result.error=candidateList.error;return result;}
    const auto eligible=std::find_if(candidateList.candidates.begin(),
        candidateList.candidates.end(),[&](const auto& c) {
            return c.particleAId==std::min(idA,idB)&&
                   c.particleBId==std::max(idA,idB);
        });
    if(eligible==candidateList.candidates.end()) {
        result.error=BPSMergeError::ParticlesIncompatible;return result;
    }
    if(!geometryA.valid()||!geometryB.valid()) {
        result.error=BPSMergeError::InvalidSourceGeometry;return result;
    }
    Vec3 omegaA,omegaB;
    GeometryMassProperties massA,massB;
    if(!angularVelocity(geometryA,a->state,omegaA,massA)||
       !angularVelocity(geometryB,b->state,omegaB,massB)) {
        result.error=BPSMergeError::InvalidSourceMassProperties;return result;
    }

    const float totalMass=a->state.massKg+b->state.massKg;
    const float totalVolume=a->state.solidVolumeM3+b->state.solidVolumeM3;
    if(!finitePositive(totalMass)||!finitePositive(totalVolume)) {
        result.error=BPSMergeError::InvalidSourceMassProperties;return result;
    }
    const Vec3 center=(a->state.position*a->state.massKg+
        b->state.position*b->state.massKg)/totalMass;
    const Vec3 momentum=a->state.linearMomentumKgMPerS()+
        b->state.linearMomentumKgMPerS();
    const Vec3 velocity=momentum/totalMass;
    const Vec3 totalAngular=a->state.angularMomentum+
        b->state.angularMomentum+
        yw::cross(a->state.position-center,
            a->state.linearMomentumKgMPerS())+
        yw::cross(b->state.position-center,
            b->state.linearMomentumKgMPerS());
    const double energyBefore=kineticEnergy(a->state,omegaA)+
        kineticEnergy(b->state,omegaB);

    if(!std::isfinite(energyBefore)||energyBefore<0.0||
       !finite(center)||!finite(velocity)||!finite(totalAngular)) {
        result.error=BPSMergeError::InvalidSourceMassProperties;return result;
    }
    if(!buildMergedBox(geometryA,a->state,massA,geometryB,b->state,massB,
        center,totalVolume,result.geometry)) {
        result.error=BPSMergeError::MergedGeometryFailed;return result;
    }
    const auto mergedMass=result.geometry.makeMassProperties(totalMass,totalVolume);
    if(!mergedMass.valid) {result.error=BPSMergeError::MergedGeometryFailed;return result;}

    BPSParticleState mergedState;
    mergedState.position=center;
    mergedState.orientation={};
    mergedState.linearVelocity=velocity;
    mergedState.angularMomentum=totalAngular;
    mergedState.massKg=totalMass;
    mergedState.solidVolumeM3=totalVolume;
    const Vec3 mergedOmega=mergedMass.inverseInertiaMultiply(totalAngular);
    const double energyAfter=kineticEnergy(mergedState,mergedOmega);
    const double energyTolerance=settings.energyRelativeTolerance*
        std::max(energyBefore,1.0e-12);
    if(!std::isfinite(energyAfter)||energyAfter<0.0||
       energyAfter>energyBefore+energyTolerance) {
        result.error=BPSMergeError::EnergyWouldIncrease;return result;
    }

    result.metrics.totalMassKg=totalMass;
    result.metrics.totalSolidVolumeM3=totalVolume;
    result.metrics.linearMomentumErrorKgMPerS=
        mergedState.linearMomentumKgMPerS()-momentum;
    result.metrics.angularMomentumErrorKgM2PerS=
        mergedState.angularMomentum-totalAngular;
    result.metrics.kineticEnergyBeforeJ=static_cast<float>(energyBefore);
    result.metrics.kineticEnergyAfterJ=static_cast<float>(energyAfter);
    result.metrics.dissipatedKineticEnergyJ=static_cast<float>(
        std::max(0.0,energyBefore-energyAfter));

    const double momentumScale=std::max(
        static_cast<double>(momentum.length()),1.0e-20);
    const double angularScale=std::max(
        static_cast<double>(totalAngular.length()),1.0e-20);
    if(result.metrics.linearMomentumErrorKgMPerS.length()>
            momentumScale*2.0e-5+1.0e-7||
       result.metrics.angularMomentumErrorKgM2PerS.length()>
            angularScale*2.0e-5+1.0e-7) {
        result.error=BPSMergeError::MergedGeometryFailed;return result;
    }
    if(!system.commitMerge(idA,idB,{mergedId,mergedState})) {
        result.error=BPSMergeError::ParticleSystemCommitRejected;return result;
    }
    result.state=mergedState;
    result.error=BPSMergeError::None;
    result.valid=true;
    return result;
}
} // namespace yw::physics::bpsnext
