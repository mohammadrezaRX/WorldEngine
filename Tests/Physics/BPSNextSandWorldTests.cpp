#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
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
ParticleGeometry makeBox(float side){
 ParticleGeometry g;const float h=side*0.5f;
 std::vector<Vec3> v{{-h,-h,-h},{h,-h,-h},{h,h,-h},{-h,h,-h},
  {-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h}};
 (void)g.buildConvex(std::move(v),
  std::vector<Triangle>(faces.begin(),faces.end()));
 return g;
}
BPSParticleState state(float mass,float volume,const Vec3& p){
 BPSParticleState s;s.position=p;s.massKg=mass;s.solidVolumeM3=volume;return s;
}
}
int main(){
 const ParticleGeometry grain=makeBox(1.0f);
 if(!grain.valid()) return fail("sand-world grain geometry is valid");

 SimulationWorldSettings simulation;
 simulation.gravity={0.0f,-9.81f,0.0f};
 simulation.broadPhase.cellSize=1.5f;
 simulation.solver.velocityIterations=24U;
 simulation.solver.enableFriction=true;
 simulation.solver.penetrationSlopMeters=0.002f;
 simulation.granularContact.enableRollingResistance=true;
 simulation.granularContact.rollingResistanceCoefficient=0.04f;
 BPSDemBridgeSettings bridgeSettings;
 bridgeSettings.simulation=simulation;
 bridgeSettings.staticFriction=0.7f;
 bridgeSettings.dynamicFriction=0.5f;
 BPSDemBridge bridge(bridgeSettings);

 BPSParticleSystem particles;
 if(!particles.addInitialParticle(
      1U,state(1.0f,1.0f,{0.0f,1.8f,0.0f}))||
    !bridge.registerParticleGeometry(particles,1U,grain))
  return fail("single falling BPS grain initializes");

 BPSSandWorld sandWorld;
 BPSSandArenaSettings arena;
 arena.firstStaticBodyId=1000U;
 arena.horizontalCenter={0,0,0};
 arena.floorHeight=0.0f;
 arena.halfWidthX=2.5f;
 arena.halfDepthZ=2.5f;
 arena.floorThickness=0.2f;
 arena.wallThickness=0.15f;
 arena.wallHeight=2.0f;
 if(sandWorld.createRectangularArena(bridge,arena)!=
      BPSSandWorldError::None||
    sandWorld.obstacleCount()!=5U||
    bridge.staticBodyCount()!=5U||
    bridge.ownedGeometryCount()!=6U)
  return fail("arena creates a floor and four walls with bridge-owned meshes");

 if(bridge.synchronize(particles)!=BPSDemBridgeError::None||
    bridge.bodyCount()!=6U||
    bridge.staticBodyCount()!=5U)
  return fail("particle synchronization preserves all static environment bodies");
 for(const auto id:sandWorld.obstacleIds()){
  const SimulationBody* body=bridge.findBody(id);
  if(body==nullptr||!body->isStatic)
   return fail("every registered arena component is a static DEM body");
 }

 if(sandWorld.addBoxObstacle(
       bridge,1U,{4,0,0},{0.5f,0.5f,0.5f})||
    sandWorld.addBoxObstacle(
       bridge,1000U,{4,0,0},{0.5f,0.5f,0.5f})||
    sandWorld.addBoxObstacle(
       bridge,2000U,{4,0,0},{0.0f,0.5f,0.5f}))
  return fail("environment rejects dynamic-ID collisions, duplicate IDs and invalid extents");

 const ParticleGeometry ico=[] {
  ParticleGeometry g;(void)makeIcosahedronGeometry(g);return g;
 }();
 if(!sandWorld.addConvexObstacle(
       bridge,2000U,ico,{4,1,0},0.01f)||
    bridge.staticBodyCount()!=6U||
    bridge.findBody(2000U)==nullptr||!bridge.findBody(2000U)->isStatic)
  return fail("custom convex obstacles can be registered as static bodies");
 if(!sandWorld.removeObstacle(bridge,2000U)||
    bridge.findBody(2000U)!=nullptr||bridge.staticBodyCount()!=5U)
  return fail("obstacle removal removes the DEM body and releases its mesh");

 // Run the actual BPS-to-DEM bridge against the arena. The grain should fall
 // under gravity and settle on the floor; static bodies must not be copied
 // into the BPS network or overwritten by particle-state synchronization.
 for(int i=0;i<240;++i){
  const auto step=bridge.step(particles,1.0f/120.0f);
  if(!step.valid||step.synchronizedBodyCount!=1U)
   return fail("sand-world settling step completes with the static arena retained");
 }
 const auto* settled=bridge.findBody(1U);
 const auto* networkGrain=particles.findParticle(1U);
 if(settled==nullptr||networkGrain==nullptr||
    settled->motion.position.y<0.47f||
    settled->motion.position.y>0.54f||
    std::abs(settled->motion.linearVelocity.y)>0.08f||
    std::abs(networkGrain->state.position.y-settled->motion.position.y)>1.0e-5f||
    particles.network().particleCount()!=1U||
    bridge.staticBodyCount()!=5U)
  return fail("grain settles on the static floor and only dynamic state synchronizes to BPS");

 const float heightBeforeRemoval=settled->motion.position.y;
 const bool wasSleepingBeforeRemoval=settled->isSleeping;
 if(!sandWorld.removeObstacle(bridge,arena.firstStaticBodyId)||
    bridge.findBody(arena.firstStaticBodyId)!=nullptr||
    bridge.staticBodyCount()!=4U)
  return fail("floor can be removed independently from surrounding walls");
 const auto* wokenAfterRemoval=bridge.findBody(1U);
 if(wokenAfterRemoval==nullptr||wokenAfterRemoval->isSleeping)
  return fail("removing a support wakes a previously sleeping dynamic grain");
 for(int i=0;i<20;++i){
  const auto step=bridge.step(particles,1.0f/120.0f);
  if(!step.valid) return fail("grain continues stepping after floor removal");
 }
 const auto* falling=bridge.findBody(1U);
 if(falling==nullptr||falling->motion.position.y>=heightBeforeRemoval-0.01f)
  return fail("removing floor changes the dynamic grain's trajectory");

 if(!sandWorld.clear(bridge)||
    sandWorld.obstacleCount()!=0U||
    bridge.staticBodyCount()!=0U||
    bridge.bodyCount()!=1U||
    bridge.ownedGeometryCount()!=1U)
  return fail("environment clear removes only static bodies and preserves dynamic BPS bodies");

 // Arena construction checks all IDs before adding anything, avoiding a
 // partially-created enclosure when an ID conflicts with an existing body.
 BPSDemBridge conflictBridge;
 const ParticleGeometry blocker=makeBox(1.0f);
 if(!conflictBridge.registerStaticBody(
       arena.firstStaticBodyId+2U,blocker,{10,0,0},1.0f))
  return fail("arena conflict fixture registers its blocker");
 BPSSandWorld conflictWorld;
 if(conflictWorld.createRectangularArena(conflictBridge,arena)!=
       BPSSandWorldError::DuplicateObstacleId||
    conflictWorld.obstacleCount()!=0U||
    conflictBridge.staticBodyCount()!=1U||
    conflictBridge.findBody(arena.firstStaticBodyId)!=nullptr||
    conflictBridge.findBody(arena.firstStaticBodyId+1U)!=nullptr)
  return fail("arena ID collision is rejected before creating a partial arena");

 conflictBridge.clear();
 bridge.clear();
 if(bridge.bodyCount()!=0U||bridge.staticBodyCount()!=0U||
    bridge.ownedGeometryCount()!=0U)
  return fail("bridge clear releases all static and dynamic geometry ownership");

 std::cout<<"SAND_WORLD arenaBodies=5 settlingY="<<heightBeforeRemoval
  <<" wasSleepingBeforeFloorRemoval="<<wasSleepingBeforeRemoval
  <<" staticRemaining="<<bridge.staticBodyCount()<<'\n';
 std::cout<<"PASS: BPSNext sand-world environment integration tests.\n";
 return 0;
}
