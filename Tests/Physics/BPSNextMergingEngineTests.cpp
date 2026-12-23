#include "YourWorld/Physics/BPSNext/MergingEngine.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <utility>
#include <vector>
using namespace yw::physics::bpsnext;
using yw::Vec3;
namespace {
constexpr std::array<Triangle,12> faces{{
 {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,4,7},{0,7,3},
 {1,2,6},{1,6,5},{0,1,5},{0,5,4},{3,7,6},{3,6,2}
}};
int fail(const char* m){std::cerr<<"FAIL: "<<m<<'\n';return 1;}
ParticleGeometry makeBox(){
 ParticleGeometry g;
 std::vector<Vec3> v{{-.5f,-.5f,-.5f},{.5f,-.5f,-.5f},
 {.5f,.5f,-.5f},{-.5f,.5f,-.5f},{-.5f,-.5f,.5f},
 {.5f,-.5f,.5f},{.5f,.5f,.5f},{-.5f,.5f,.5f}};
 (void)g.buildConvex(std::move(v),std::vector<Triangle>(faces.begin(),faces.end()));
 return g;
}
BPSParticleState state(const Vec3& p,const Vec3& v){
 BPSParticleState s;s.position=p;s.linearVelocity=v;
 s.massKg=1.0f;s.solidVolumeM3=0.5f;return s;
}
}
int main(){
 const ParticleGeometry cube=makeBox();
 if(!cube.valid()) return fail("source cube geometry is valid");
 BPSParticleSystem system;
 const std::vector<BPSParticleSeed> seeds{
  {1U,state({-0.25f,0,0},{0,0.2f,0})},
  {2U,state({0.25f,0,0},{0,-0.2f,0})}
 };
 if(!system.addInitialParticles(seeds)||
    system.network().findParticle(1U)==nullptr||
    system.network().findParticle(2U)==nullptr||
    !system.network().inspect().valid)
  return fail("two compatible low-speed neighbors enter the particle network");

 BPSMergingEngine merging;
 BPSMergeSettings settings;
 settings.maximumRelativeSpeedMPerS=0.5f;
 settings.maximumDensityRelativeDifference=0.05f;
 settings.maximumCenterDistanceScale=2.0f;
 settings.maximumRecentNormalImpulseNs=0.05f;
 settings.maximumAccelerationMPerS2=1.0f;
 settings.maximumRecentContactCount=0U;
 const auto candidates=merging.findCandidates(system.network(),{},settings);
 if(!candidates.valid||candidates.candidates.size()!=1U||
    candidates.candidates[0].particleAId!=1U||
    candidates.candidates[0].particleBId!=2U)
  return fail("candidate scanner ranks the quiet compatible neighbor pair");

 const auto activeCandidates=merging.findCandidates(system.network(),
  {{1U,0.2f,0.0f,0U}},settings);
 if(!activeCandidates.valid||!activeCandidates.candidates.empty())
  return fail("recent impact activity prevents premature merging");

 BPSDemBridge bridge;
 if(!bridge.registerParticleGeometry(system,1U,cube)||
    !bridge.registerParticleGeometry(system,2U,cube)||
    bridge.synchronize(system)!=BPSDemBridgeError::None||
    bridge.bodyCount()!=2U)
  return fail("source particles synchronize to DEM before merging");

 const auto merged=merging.merge(
  system,1U,2U,3U,cube,cube,{},settings);
 if(!merged.valid||merged.error!=BPSMergeError::None||
    !merged.geometry.valid()||
    system.findParticle(1U)!=nullptr||system.findParticle(2U)!=nullptr||
    system.findParticle(3U)==nullptr||
    system.network().particleCount()!=1U)
  return fail("merge replaces two active particles with one coarse particle");

 const auto* particle=system.findParticle(3U);
 const auto parents=system.lineage().parentsOf(3U);
 if(particle==nullptr||parents.size()!=2U||
    parents[0]!=1U||parents[1]!=2U||
    system.lineage().mergeEventCount()!=1U||
    !system.lineage().inspect()||!system.network().inspect().valid)
  return fail("merged particle records two-parent lineage in a valid DAG");

 if(std::abs(merged.state.massKg-2.0f)>1.0e-6f||
    std::abs(merged.state.solidVolumeM3-1.0f)>1.0e-6f||
    merged.metrics.linearMomentumErrorKgMPerS.length()>1.0e-6f||
    merged.metrics.angularMomentumErrorKgM2PerS.length()>2.0e-5f||
    std::abs(merged.state.angularMomentum.z+0.1f)>2.0e-5f||
    merged.metrics.kineticEnergyAfterJ>
      merged.metrics.kineticEnergyBeforeJ+1.0e-6f||
    merged.metrics.dissipatedKineticEnergyJ<0.0f)
  return fail("merge conserves mass, volume, linear/angular momentum and does not create energy");

 if(!bridge.adoptMergeResult(merged,system)||
    bridge.synchronize(system)!=BPSDemBridgeError::None||
    bridge.bodyCount()!=1U||bridge.findBody(1U)!=nullptr||
    bridge.findBody(2U)!=nullptr||bridge.findBody(3U)==nullptr||
    bridge.ownedGeometryCount()!=1U)
  return fail("DEM bridge adopts merged geometry and replaces both source bodies");

 const auto badId=merging.merge(system,1U,2U,4U,cube,cube,{},settings);
 if(badId.valid||badId.error!=BPSMergeError::ParticleNotFound)
  return fail("inactive source IDs cannot be merged again");

 BPSParticleSystem separated;
 const std::vector<BPSParticleSeed> farSeeds{
  {10U,state({-10,0,0},{} )},{11U,state({10,0,0},{})}
 };
 if(!separated.addInitialParticles(farSeeds))
  return fail("separated merge fixture initializes");
 const auto notNeighbors=merging.merge(
  separated,10U,11U,12U,cube,cube,{},settings);
 if(notNeighbors.valid||notNeighbors.error!=BPSMergeError::NotSpatialNeighbors||
    separated.network().particleCount()!=2U)
  return fail("non-neighbor particles are not merged");

 BPSParticleSystem incompatible;
 const std::vector<BPSParticleSeed> densitySeeds{
  {20U,state({0,0,0},{})},
  {21U,BPSParticleState{{0.2f,0,0},{},{},{},4.0f,0.5f}}
 };
 if(!incompatible.addInitialParticles(densitySeeds))
  return fail("density mismatch fixture initializes");
 const auto densityCandidates=merging.findCandidates(
  incompatible.network(),{},settings);
 if(!densityCandidates.valid||!densityCandidates.candidates.empty())
  return fail("particles with incompatible material density are not candidates");

 BPSMergeSettings invalidSettings=settings;
 invalidSettings.maximumRelativeSpeedMPerS=0.0f;
 if(merging.findCandidates(system.network(),{},invalidSettings).valid)
  return fail("invalid merge settings are rejected");

 bridge.clear();
 if(bridge.bodyCount()!=0U||bridge.ownedGeometryCount()!=0U)
  return fail("bridge clear releases merged body and mesh");

 std::cout<<"MERGE mass="<<merged.metrics.totalMassKg
  <<" volume="<<merged.metrics.totalSolidVolumeM3
  <<" energyBefore="<<merged.metrics.kineticEnergyBeforeJ
  <<" energyAfter="<<merged.metrics.kineticEnergyAfterJ
  <<" dissipated="<<merged.metrics.dissipatedKineticEnergyJ<<'\n';
 std::cout<<"PASS: BPSNext conservative particle merging tests.\n";
 return 0;
}
