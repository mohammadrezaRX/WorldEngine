#include "YourWorld/Physics/BPSNext/AdaptiveResolution.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/ParticleLifecycle.hpp"
#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>
using namespace yw::physics::bpsnext;
using yw::Vec3;
namespace {
constexpr std::array<Triangle,12> boxFaces{{
 {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,4,7},{0,7,3},
 {1,2,6},{1,6,5},{0,1,5},{0,5,4},{3,7,6},{3,6,2}
}};
int fail(const char* message){
 std::cerr<<"FAIL: "<<message<<'\n';return 1;
}
ParticleGeometry makeBox(const Vec3& half){
 ParticleGeometry geometry;
 std::vector<Vec3> vertices{
  {-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},
  {half.x,half.y,-half.z},{-half.x,half.y,-half.z},
  {-half.x,-half.y,half.z},{half.x,-half.y,half.z},
  {half.x,half.y,half.z},{-half.x,half.y,half.z}
 };
 (void)geometry.buildConvex(std::move(vertices),
  std::vector<Triangle>(boxFaces.begin(),boxFaces.end()));
 return geometry;
}
BPSGeometryFootprint footprint(
 std::uint64_t id,const ParticleGeometry& geometry){
 return {id,geometry.vertices().size(),geometry.triangles().size(),0U};
}
bool near(double a,double b,double tolerance){
 return std::abs(a-b)<=tolerance;
}
struct BenchmarkRow final{
 std::size_t count=0U;
 std::size_t links=0U;
 double buildMilliseconds=0.0;
};
bool runNetworkBenchmark(
 std::size_t count,std::uint64_t seed,BenchmarkRow& row){
 BPSParticleNetwork network;
 std::mt19937_64 random(seed);
 std::uniform_real_distribution<float> position(-6.0f,6.0f);
 std::vector<BPSParticleSeed> particles;
 particles.reserve(count);
 for(std::size_t i=0;i<count;++i){
  BPSParticleState state;
  state.position={position(random),position(random),position(random)};
  state.massKg=0.16f;
  state.solidVolumeM3=0.0001f;
  particles.push_back({
   static_cast<std::uint64_t>(i)+1U,state
  });
 }
 const auto start=std::chrono::steady_clock::now();
 if(!network.addParticles(particles)||!network.rebuildSpatialLinks())
  return false;
 const auto finish=std::chrono::steady_clock::now();
 const auto stats=network.inspect();
 if(!stats.valid||stats.particleCount!=count||
    stats.undirectedLinkCount!=network.linkCount()) return false;
 row.count=count;
 row.links=stats.undirectedLinkCount;
 row.buildMilliseconds=
  std::chrono::duration<double,std::milli>(finish-start).count();
 return std::isfinite(row.buildMilliseconds)&&row.buildMilliseconds>=0.0;
}
}
int main(){
 // 1) Generate a deterministic mixed-size grain population.
 BPSGrainPopulationSettings populationSettings;
 populationSettings.firstParticleId=1U;
 populationSettings.randomSeed=20261207ULL;
 populationSettings.particleCount=16U;
 populationSettings.placementAttemptsPerParticle=512U;
 populationSettings.materialDensityKgPerM3=1600.0f;
 populationSettings.meanEquivalentDiameterMeters=0.05f;
 populationSettings.diameterCoefficientOfVariation=0.18f;
 populationSettings.minimumDiameterMeters=0.035f;
 populationSettings.maximumDiameterMeters=0.065f;
 populationSettings.boxShapeWeight=0.5f;
 populationSettings.icosahedronShapeWeight=0.5f;
 populationSettings.regionCenter={0.0f,1.3f,0.0f};
 populationSettings.regionHalfExtents={0.65f,0.65f,0.65f};
 populationSettings.minimumSurfaceGapMeters=0.001f;
 const auto population=
  BPSGrainPopulationGenerator{}.generate(populationSettings);
 if(!population.valid||population.grains.size()!=16U||
    population.stats.totalMassKg<=0.0||
    population.stats.totalSolidVolumeM3<=0.0)
  return fail("final validation generates a valid 16-grain mixed population");

 BPSParticleSystem particles;
 if(!particles.addInitialParticles(population.makeParticleSeeds())||
    particles.network().particleCount()!=population.grains.size()||
    !particles.network().inspect().valid||
    !particles.lineage().inspect())
  return fail("generated population enters the spatial BPS network");

 // 2) Register DEM geometries and create a static ground surface.
 SimulationWorldSettings simulation;
 simulation.gravity={0.0f,-9.81f,0.0f};
 simulation.broadPhase.cellSize=0.5f;
 simulation.solver.velocityIterations=20U;
 simulation.solver.enableFriction=true;
 simulation.solver.penetrationSlopMeters=0.002f;
 // This long settling benchmark targets stable low-speed granular contacts.
 // High-speed continuous impacts are independently covered by BPSNextCcdTests.
 simulation.enableContinuousCollisionDetection=false;
 simulation.granularContact.enableRollingResistance=true;
 simulation.granularContact.rollingResistanceCoefficient=0.035f;
 BPSDemBridgeSettings bridgeSettings;
 bridgeSettings.simulation=simulation;
 bridgeSettings.staticFriction=0.65f;
 bridgeSettings.dynamicFriction=0.45f;
 BPSDemBridge bridge(bridgeSettings);
 for(const auto& grain:population.grains){
  if(!bridge.registerParticleGeometry(
       particles,grain.id,grain.geometry))
   return fail("all generated convex geometries register with the DEM bridge");
 }
 BPSSandWorld sandWorld;
 if(!sandWorld.addBoxObstacle(
      bridge,9000U,{0.0f,-0.1f,0.0f},{4.0f,0.1f,4.0f})||
    bridge.synchronize(particles)!=BPSDemBridgeError::None||
    bridge.bodyCount()!=population.grains.size()+1U||
    bridge.staticBodyCount()!=1U)
  return fail("the population and static ground enter one SimulationWorld");

 // 3) Initialize lifecycle accounting from the actual active particles.
 std::vector<BPSGeometryFootprint> footprints;
 footprints.reserve(population.grains.size());
 for(const auto& grain:population.grains)
  footprints.push_back(footprint(grain.id,grain.geometry));
 BPSParticleLifecycleSettings lifecycleSettings;
 lifecycleSettings.firstGeneratedParticleId=10000U;
 lifecycleSettings.maximumActiveParticles=64U;
 lifecycleSettings.maximumGeometryVertices=200000U;
 lifecycleSettings.maximumGeometryTriangles=400000U;
 lifecycleSettings.maximumEstimatedGeometryBytes=64U*1024U*1024U;
 lifecycleSettings.maximumSplitsPerFrame=4U;
 lifecycleSettings.maximumMergesPerFrame=8U;
 BPSParticleLifecycleManager lifecycle(lifecycleSettings);
 if(lifecycle.initialize(particles,footprints)!=BPSLifecycleError::None||
    !lifecycle.validateAgainst(particles))
  return fail("lifecycle manager initializes from the actual grain population");

 // 4) Settle grains against the environment and measure physical contacts.
 std::size_t totalConfirmedContacts=0U;
 std::size_t totalSolvedPairs=0U;
 constexpr int settlingSteps=240;
 for(int frame=0;frame<settlingSteps;++frame){
  const auto step=bridge.step(particles,1.0f/120.0f);
  if(!step.valid||step.synchronizedBodyCount!=population.grains.size()) {
   std::cerr<<"SETTLING_FAILURE frame="<<frame
    <<" bridgeError="<<static_cast<int>(step.error)
    <<" simValid="<<step.simulation.valid
    <<" ccdReason="<<static_cast<int>(step.simulation.ccdFailureReason)
    <<" ccdDetail="<<step.simulation.ccdFailureDetail
    <<" ccdFailedPairs="<<step.simulation.ccdFailedPairs
    <<" bodyCount="<<bridge.bodyCount()
    <<" synced="<<step.synchronizedBodyCount<<'\\n';
   return fail("full BPS/DEM/world bridge remains valid during settling");
  }
  totalConfirmedContacts+=step.simulation.confirmedContacts;
  totalSolvedPairs+=step.simulation.solvedPairs;
 }
 if(totalConfirmedContacts==0U||totalSolvedPairs==0U||
    !particles.network().inspect().valid||
    !particles.lineage().inspect()||
    !lifecycle.validateAgainst(particles))
  return fail("settling produces contacts while preserving network and lifecycle invariants");

 double finalMass=0.0,finalVolume=0.0;
 for(const std::uint64_t id:particles.network().particleIds()){
  const auto* particle=particles.findParticle(id);
  const auto* body=bridge.findBody(id);
  if(particle==nullptr||body==nullptr||body->isStatic||
     !std::isfinite(particle->state.position.y)||
     !std::isfinite(particle->state.linearVelocity.y)||
     particle->state.position.y<=0.0f)
   return fail("settled dynamic grains remain finite and above the ground");
  finalMass+=particle->state.massKg;
  finalVolume+=particle->state.solidVolumeM3;
 }
 if(!near(finalMass,population.stats.totalMassKg,2.0e-4)||
    !near(finalVolume,population.stats.totalSolidVolumeM3,2.0e-6))
  return fail("DEM settling preserves total BPS mass and represented solid volume");

 // 5) Use a localized impact signal to request one adaptive split.
 std::uint64_t targetId=0U;
 float bestKineticProxy=std::numeric_limits<float>::max();
 for(const std::uint64_t id:particles.network().particleIds()){
  const auto* particle=particles.findParticle(id);
  if(particle==nullptr) continue;
  const float proxy=
   particle->state.linearVelocity.lengthSquared()+
   particle->state.angularMomentum.lengthSquared();
  if(proxy<bestKineticProxy){bestKineticProxy=proxy;targetId=id;}
 }
 const auto* target=particles.findParticle(targetId);
 if(target==nullptr) return fail("a settled target grain is selected");
 BPSAdaptiveResolutionSettings adaptiveSettings;
 adaptiveSettings.maximumActiveParticles=64U;
 adaptiveSettings.maximumSplitsPerEvaluation=1U;
 adaptiveSettings.minimumScoreToSplit=0.8f;
 adaptiveSettings.weightImpact=1.0f;
 adaptiveSettings.weightContact=0.0f;
 adaptiveSettings.weightAcceleration=0.0f;
 adaptiveSettings.weightShear=0.0f;
 adaptiveSettings.weightTangential=0.0f;
 const std::vector<BPSAdaptiveObservation> observations{
  {targetId,2.0f,0.5f,10.0f,4U}
 };
 const std::vector<BPSAdaptiveImpactSource> impactSources{
  {target->state.position,0.025f,1.0f}
 };
 BPSAdaptiveResolutionController adaptive;
 if(!lifecycle.beginFrame(1U))
  return fail("lifecycle begins the adaptive refinement frame");
 const auto plan=adaptive.evaluate(
  particles.network(),observations,impactSources,1U,adaptiveSettings);
 if(!plan.valid||plan.splitParticleIds.size()!=1U||
    plan.splitParticleIds[0]!=targetId)
  return fail("localized impact prioritizes the selected grain for refinement");

 std::vector<std::uint64_t> childIds;
 if(!lifecycle.allocateParticleIds(2U,childIds)||childIds.size()!=2U)
  return fail("lifecycle reserves child IDs for the adaptive split");
 const auto sourceGeometry=std::find_if(
  population.grains.begin(),population.grains.end(),
  [targetId](const auto& grain){return grain.id==targetId;});
 if(sourceGeometry==population.grains.end())
  return fail("source geometry remains available for the selected grain");
 const std::vector<BPSGeometryFootprint> conservativeChildren{
  {childIds[0],128U,256U,0U},{childIds[1],128U,256U,0U}
 };
 if(!lifecycle.canCommitBranch(
      targetId,conservativeChildren))
  return fail("lifecycle preflights adaptive refinement inside its resource limits");

 BPSBranchingEngine branching;
 const auto branch=branching.branch(
  particles,targetId,sourceGeometry->geometry,
  childIds[0],childIds[1],{1.0f,0.0f,0.0f},0.5f);
 if(!branch.valid||branch.children.size()!=2U)
  return fail("adaptive plan becomes a conservative geometric branch");
 std::vector<BPSGeometryFootprint> childFootprints;
 childFootprints.reserve(branch.children.size());
 for(const auto& child:branch.children)
  childFootprints.push_back(footprint(child.id,child.geometry));
 if(lifecycle.commitBranch(targetId,childFootprints)!=
      BPSLifecycleError::None||
    !bridge.adoptBranchResult(branch,particles)||
    bridge.synchronize(particles)!=BPSDemBridgeError::None)
  return fail("branch commit reaches lifecycle, geometry ownership and DEM synchronization");
 adaptive.notifyBranched(targetId,1U);
 if(!lifecycle.validateAgainst(particles)||
    particles.network().particleCount()!=population.grains.size()+1U||
    bridge.bodyCount()!=population.grains.size()+2U||
    bridge.findBody(targetId)!=nullptr||
    bridge.findBody(childIds[0])==nullptr||
    bridge.findBody(childIds[1])==nullptr)
  return fail("post-branch active network and DEM body set remain synchronized");

 const auto postBranch=bridge.step(particles,1.0f/120.0f);
 if(!postBranch.valid||!lifecycle.validateAgainst(particles)||
    !particles.network().inspect().valid||!particles.lineage().inspect())
  return fail("post-branch simulation step preserves all connected subsystems");

 // 6) Benchmark spatial-neighborhood construction at increasing particle counts.
 std::array<BenchmarkRow,3> rows{};
 const std::array<std::size_t,3> sizes{{512U,2048U,8192U}};
 for(std::size_t i=0;i<sizes.size();++i){
  if(!runNetworkBenchmark(sizes[i],20261207ULL+i,rows[i]))
   return fail("spatial network benchmark completes with a valid neighbor graph");
 }

 const auto lifecycleStats=lifecycle.inspect();
 if(!lifecycleStats.valid||
    lifecycleStats.activeParticleCount!=particles.network().particleCount()||
    lifecycleStats.geometryVertexCount==0U||
    lifecycleStats.geometryTriangleCount==0U||
    lifecycleStats.estimatedGeometryBytes==0U)
  return fail("final lifecycle report agrees with the active BPS network");

 std::cout<<"VALIDATION grains="<<population.stats.particleCount
  <<" contacts="<<totalConfirmedContacts
  <<" solvedPairs="<<totalSolvedPairs
  <<" massKg="<<finalMass
  <<" volumeM3="<<finalVolume
  <<" splitTarget="<<targetId
  <<" activeAfterSplit="<<lifecycleStats.activeParticleCount<<'\n';
 for(const auto& row:rows)
  std::cout<<"NETWORK_BENCHMARK particles="<<row.count
   <<" links="<<row.links
   <<" buildMs="<<row.buildMilliseconds<<'\n';
 std::cout<<"PASS: BPSNext end-to-end validation and benchmark suite.\n";
 return 0;
}
