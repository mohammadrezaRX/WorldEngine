#include "YourWorld/Physics/BPSNext/ParticleLifecycle.hpp"
#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"
#include "YourWorld/Physics/BPSNext/MergingEngine.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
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
ParticleGeometry makeBox(float side){
 ParticleGeometry g;const float h=side*0.5f;
 std::vector<Vec3> v{{-h,-h,-h},{h,-h,-h},{h,h,-h},{-h,h,-h},
  {-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h}};
 (void)g.buildConvex(std::move(v),
  std::vector<Triangle>(faces.begin(),faces.end()));
 return g;
}
BPSParticleState state(float mass,float volume,const Vec3& p={}){
 BPSParticleState s;s.position=p;s.massKg=mass;s.solidVolumeM3=volume;
 return s;
}
BPSGeometryFootprint footprint(
 std::uint64_t id,const ParticleGeometry& geometry){
 return {id,geometry.vertices().size(),geometry.triangles().size(),0U};
}
}
int main(){
 const ParticleGeometry parentGeometry=makeBox(2.0f);
 if(!parentGeometry.valid()) return fail("lifecycle parent geometry is valid");

 BPSParticleSystem particles;
 if(!particles.addInitialParticle(1U,state(12.0f,8.0f,{0,2,0})))
  return fail("lifecycle particle system initializes");
 BPSParticleLifecycleSettings settings;
 settings.firstGeneratedParticleId=100U;
 settings.maximumActiveParticles=2U;
 settings.maximumGeometryVertices=256U;
 settings.maximumGeometryTriangles=512U;
 settings.maximumEstimatedGeometryBytes=65536U;
 settings.maximumSplitsPerFrame=1U;
 settings.maximumMergesPerFrame=1U;
 settings.maximumChildrenPerBranch=4U;
 BPSParticleLifecycleManager lifecycle(settings);
 if(lifecycle.initialize(particles,{footprint(1U,parentGeometry)})!=
     BPSLifecycleError::None||
    !lifecycle.validateAgainst(particles))
  return fail("lifecycle manager initializes from active BPS particles and geometry");

 std::vector<std::uint64_t> childIds;
 if(!lifecycle.allocateParticleIds(2U,childIds)||
    childIds.size()!=2U||childIds[0]!=100U||childIds[1]!=101U||
    !lifecycle.wasAllocated(100U)||lifecycle.isActive(100U))
  return fail("lifecycle manager allocates unique non-active particle IDs");

 const std::vector<BPSGeometryFootprint> conservativeChildren{
  {childIds[0],64U,128U,0U},{childIds[1],64U,128U,0U}
 };
 BPSLifecycleError reason=BPSLifecycleError::None;
 if(!lifecycle.canCommitBranch(1U,conservativeChildren,&reason)||
    reason!=BPSLifecycleError::None)
  return fail("branch preflight accepts a split inside the active and memory budgets");

 BPSBranchingEngine branching;
 const auto branch=branching.branch(
  particles,1U,parentGeometry,childIds[0],childIds[1],{1,0,0},0.5f);
 if(!branch.valid||branch.children.size()!=2U)
  return fail("BPS branching executes after lifecycle preflight");
 const std::vector<BPSGeometryFootprint> actualChildren{
  footprint(branch.children[0].id,branch.children[0].geometry),
  footprint(branch.children[1].id,branch.children[1].geometry)
 };
 if(lifecycle.commitBranch(1U,actualChildren)!=BPSLifecycleError::None||
    !lifecycle.validateAgainst(particles)||
    lifecycle.activeParticleCount()!=2U||
    lifecycle.isActive(1U)||!lifecycle.isActive(childIds[0])||
    !lifecycle.isActive(childIds[1]))
  return fail("lifecycle commit tracks branch replacement and retired parent");

 auto stats=lifecycle.inspect();
 if(!stats.valid||stats.activeParticleCount!=2U||
    stats.splitsThisFrame!=1U||stats.geometryVertexCount!=
      actualChildren[0].vertexCount+actualChildren[1].vertexCount)
  return fail("lifecycle geometry and per-frame split accounting is correct");

 std::vector<std::uint64_t> nextIds;
 if(!lifecycle.allocateParticleIds(2U,nextIds)||
    nextIds[0]<=childIds[1]||nextIds[1]<=nextIds[0])
  return fail("generated IDs remain monotonic after branching");
 const std::vector<BPSGeometryFootprint> nextChildren{
  {nextIds[0],8U,12U,0U},{nextIds[1],8U,12U,0U}
 };
 if(lifecycle.canCommitBranch(childIds[0],nextChildren,&reason)||
    reason!=BPSLifecycleError::SplitBudgetExceeded)
  return fail("per-frame split quota blocks a second split");
 if(!lifecycle.beginFrame(2U)||lifecycle.beginFrame(1U))
  return fail("frame advancement resets budgets and rejects backward frame indices");
 if(lifecycle.canCommitBranch(childIds[0],nextChildren,&reason)||
    reason!=BPSLifecycleError::ParticleBudgetExceeded)
  return fail("global active-particle cap blocks refinement beyond capacity");

 BPSMergingEngine merging;
 BPSMergeSettings mergeSettings;
 mergeSettings.maximumRelativeSpeedMPerS=1.0f;
 mergeSettings.maximumDensityRelativeDifference=0.1f;
 const auto merge=merging.merge(
  particles,childIds[0],childIds[1],nextIds[0],
  branch.children[0].geometry,branch.children[1].geometry,
  {},mergeSettings);
 if(!merge.valid||!merge.geometry.valid())
  return fail("quiet siblings merge into a coarser representative");
 const auto mergedFootprint=footprint(merge.mergedId,merge.geometry);
 if(!lifecycle.canCommitMerge(
        childIds[0],childIds[1],mergedFootprint,&reason)||
    reason!=BPSLifecycleError::None||
    lifecycle.commitMerge(childIds[0],childIds[1],mergedFootprint)!=
      BPSLifecycleError::None||
    !lifecycle.validateAgainst(particles)||
    lifecycle.activeParticleCount()!=1U||
    !lifecycle.isActive(nextIds[0])||
    lifecycle.isActive(childIds[0])||lifecycle.isActive(childIds[1]))
  return fail("lifecycle commit tracks merge replacement and both retired sources");
 stats=lifecycle.inspect();
 if(!stats.valid||stats.activeParticleCount!=1U||
    stats.mergesThisFrame!=1U||stats.splitsThisFrame!=0U||
    lifecycle.wasAllocated(1U)==false||
    lifecycle.wasAllocated(childIds[0])==false)
  return fail("retired IDs remain permanently known and resource counts stay valid");

 // A separate manager demonstrates that each split operation is preflighted
 // against geometry vertex limits, not only the active particle count.
 BPSParticleSystem budgetParticles;
 if(!budgetParticles.addInitialParticle(7U,state(1.0f,1.0f)))
  return fail("geometry-budget fixture initializes");
 BPSParticleLifecycleSettings vertexLimit=settings;
 vertexLimit.maximumActiveParticles=10U;
 vertexLimit.maximumGeometryVertices=15U;
 BPSParticleLifecycleManager vertexManager(vertexLimit);
 if(vertexManager.initialize(
       budgetParticles,{{7U,8U,12U,0U}})!=BPSLifecycleError::None||
    vertexManager.allocateParticleIds(2U,childIds)==false)
  return fail("vertex-budget manager initializes and reserves child IDs");
 const std::vector<BPSGeometryFootprint> tooManyVertices{
  {childIds[0],8U,12U,0U},{childIds[1],8U,12U,0U}
 };
 if(vertexManager.canCommitBranch(7U,tooManyVertices,&reason)||
    reason!=BPSLifecycleError::GeometryVertexBudgetExceeded)
  return fail("geometry vertex budget prevents oversized branching");

 // A separate merge budget permits only one merge in a frame.
 BPSParticleSystem fourParticles;
 const std::vector<BPSParticleSeed> fourSeeds{
  {1U,state(1,0.001f,{0,0,0})},{2U,state(1,0.001f,{0.1f,0,0})},
  {3U,state(1,0.001f,{1,0,0})},{4U,state(1,0.001f,{1.1f,0,0})}
 };
 if(!fourParticles.addInitialParticles(fourSeeds))
  return fail("merge-budget fixture initializes");
 BPSParticleLifecycleSettings mergeLimit=settings;
 mergeLimit.maximumActiveParticles=4U;
 mergeLimit.maximumMergesPerFrame=1U;
 BPSParticleLifecycleManager mergeManager(mergeLimit);
 const std::vector<BPSGeometryFootprint> fourGeometry{
  {1U,8U,12U,0U},{2U,8U,12U,0U},
  {3U,8U,12U,0U},{4U,8U,12U,0U}
 };
 if(mergeManager.initialize(fourParticles,fourGeometry)!=
     BPSLifecycleError::None||
    mergeManager.commitMerge(1U,2U,{5U,8U,12U,0U})!=
     BPSLifecycleError::None||
    mergeManager.canCommitMerge(3U,4U,{6U,8U,12U,0U},&reason)||
    reason!=BPSLifecycleError::MergeBudgetExceeded)
  return fail("per-frame merge quota blocks excess consolidation");

 // Abandoned reservations are retired permanently rather than recycled.
 std::vector<std::uint64_t> abandonedIds;
 if(!lifecycle.allocateParticleIds(1U,abandonedIds)||
    abandonedIds.size()!=1U||
    !lifecycle.abandonReservedParticleIds(abandonedIds)||
    lifecycle.isActive(abandonedIds[0])||
    !lifecycle.wasAllocated(abandonedIds[0]))
  return fail("cancelled ID reservations are retired without being reused");

 // Allocation is transactional at the ID-space boundary.
 BPSParticleSystem idParticles;
 if(!idParticles.addInitialParticle(1U,state(1,1)))
  return fail("ID-overflow fixture initializes");
 BPSParticleLifecycleSettings idLimit=settings;
 idLimit.firstGeneratedParticleId=std::numeric_limits<std::uint64_t>::max();
 BPSParticleLifecycleManager idManager(idLimit);
 if(idManager.initialize(idParticles,{{1U,8U,12U,0U}})!=
     BPSLifecycleError::None)
  return fail("ID-overflow manager initializes");
 std::vector<std::uint64_t> overflowIds;
 if(idManager.allocateParticleIds(2U,overflowIds)||!overflowIds.empty()||
    !idManager.allocateParticleIds(1U,overflowIds)||
    overflowIds.size()!=1U||
    overflowIds[0]!=std::numeric_limits<std::uint64_t>::max()||
    idManager.allocateParticleIds(1U,overflowIds))
  return fail("ID allocation fails closed at uint64 exhaustion without partial output");

 lifecycle.clear();
 if(lifecycle.inspect().valid||lifecycle.activeParticleCount()!=0U)
  return fail("lifecycle clear releases accounting and returns to uninitialized state");

 std::cout<<"LIFECYCLE active="<<stats.activeParticleCount
  <<" vertices="<<stats.geometryVertexCount
  <<" triangles="<<stats.geometryTriangleCount
  <<" estimatedBytes="<<stats.estimatedGeometryBytes<<'\n';
 std::cout<<"PASS: BPSNext particle lifecycle and budget tests.\n";
 return 0;
}
