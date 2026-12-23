#include "YourWorld/Physics/BPSNext/GranularContactModel.hpp"
#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"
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
Vec3 rotate(const Vec3& v,const Quaternion& q){
 const Vec3 u{q.x,q.y,q.z};const Vec3 t=yw::cross(u,v)*2.0f;
 return v+t*q.w+yw::cross(u,t);
}
Vec3 inverseRotate(const Vec3& v,const Quaternion& q){
 return rotate(v,Quaternion{q.w,-q.x,-q.y,-q.z});
}
Vec3 angularMomentum(const ContactSolverBody& b){
 const Vec3 local=inverseRotate(b.angularVelocity,b.orientation);
 return rotate(b.massProperties.multiplyInertia(local),b.orientation);
}
float angularEnergy(const ContactSolverBody& b){
 const Vec3 l=angularMomentum(b);
 return 0.5f*yw::dot(l,b.angularVelocity);
}
ContactManifold makeContact(){
 ContactManifold m;m.valid=true;m.normal={1,0,0};
 ManifoldPoint p;p.pointA={0,0,0};p.pointB={0,0,0};
 p.position={0,0,0};p.separation=0.0f;m.points.push_back(p);return m;
}
}
int main(){
 const ParticleGeometry cube=makeBox();
 if(!cube.valid()) return fail("granular contact cube geometry builds");
 const auto mass=cube.makeMassProperties(1.0f,1.0f);
 if(!mass.valid) return fail("granular contact mass properties are valid");
 ContactSolverSettings solver;
 solver.velocityIterations=16U;solver.timeStepSeconds=1.0f/60.0f;
 solver.enableFriction=false;solver.restitutionVelocityThreshold=0.0f;
 ContactSolverBody a=makeDynamicContactBody(
  mass,{-0.5f,0,0},{},{0.5f,0,0},{},0.0f,0.0f,0.0f);
 ContactSolverBody b=makeDynamicContactBody(
  mass,{0.5f,0,0},{},{-0.5f,0,0},{2.0f,2.0f,1.0f},0.0f,0.0f,0.0f);
 if(!a.valid||!b.valid) return fail("dynamic contact bodies are valid");
 const ContactManifold manifold=makeContact();
 GranularContactSettings granular;
 granular.enableRollingResistance=true;
 granular.enableTorsionalResistance=true;
 granular.rollingResistanceCoefficient=0.1f;
 granular.torsionalResistanceCoefficient=0.2f;
 granular.minimumNormalImpulseNs=1.0e-6f;
 const Vec3 angularBefore=angularMomentum(a)+angularMomentum(b);
 const float energyBefore=angularEnergy(a)+angularEnergy(b);
 const float relativeBefore=(b.angularVelocity-a.angularVelocity).length();
 const auto solved=solveGranularContactImpulses(
  a,b,manifold,solver,granular);
 if(!solved.valid||!solved.contact.valid||
    solved.contact.totalNormalImpulseNs<=0.0f||
    solved.rollingAngularImpulseNsM.length()<=0.0f||
    solved.torsionalAngularImpulseNsM.length()<=0.0f)
  return fail("normal contact activates both rolling and torsional resistance");
 if((angularMomentum(a)+angularMomentum(b)-angularBefore).length()>2.0e-5f||
    (b.angularVelocity-a.angularVelocity).length()>=relativeBefore||
    angularEnergy(a)+angularEnergy(b)>energyBefore+1.0e-5f||
    solved.dissipatedRotationalEnergyJ<=0.0f)
  return fail("resistance conserves total angular momentum and dissipates rotation energy");

 ContactSolverBody disabledA=makeDynamicContactBody(
  mass,{-0.5f,0,0},{},{0.5f,0,0},{},0,0,0);
 ContactSolverBody disabledB=makeDynamicContactBody(
  mass,{0.5f,0,0},{},{-0.5f,0,0},{2,2,1},0,0,0);
 GranularContactSettings disabled;
 const auto noResistance=solveGranularContactImpulses(
  disabledA,disabledB,manifold,solver,disabled);
 if(!noResistance.valid||
    noResistance.rollingAngularImpulseNsM.length()!=0.0f||
    noResistance.torsionalAngularImpulseNsM.length()!=0.0f||
    (disabledB.angularVelocity-Vec3{2,2,1}).length()>1.0e-5f)
  return fail("disabled granular resistance preserves base solver spin response");

 ContactSolverBody staticA=makeStaticContactBody({-0.5f,0,0},0,0,0);
 ContactSolverBody dynamicB=makeDynamicContactBody(
  mass,{0.5f,0,0},{},{-0.5f,0,0},{0,2,1},0,0,0);
 const auto staticSolved=solveGranularContactImpulses(
  staticA,dynamicB,manifold,solver,granular);
 if(!staticSolved.valid||staticA.angularVelocity.length()!=0.0f||
    dynamicB.angularVelocity.length()>Vec3{0,2,1}.length())
  return fail("rolling resistance works against a static support without moving it");

 GranularContactSettings invalid=granular;
 invalid.rollingResistanceCoefficient=2.0f;
 ContactSolverBody invalidA=makeDynamicContactBody(
  mass,{-0.5f,0,0},{},{0.5f,0,0},{},0,0,0);
 ContactSolverBody invalidB=makeDynamicContactBody(
  mass,{0.5f,0,0},{},{-0.5f,0,0},{2,2,1},0,0,0);
 const auto rejected=solveGranularContactImpulses(
  invalidA,invalidB,manifold,solver,invalid);
 if(rejected.valid||invalidB.angularVelocity.y!=2.0f)
  return fail("invalid granular settings fail without modifying solver bodies");

 SimulationWorldSettings worldSettings;
 worldSettings.gravity={0,0,0};
 worldSettings.enableContinuousCollisionDetection=false;
 worldSettings.solver.enableFriction=false;
 worldSettings.solver.velocityIterations=16U;
 worldSettings.granularContact=granular;
 SimulationWorld world(worldSettings);
 if(!world.addDynamicBody(100U,cube,{-0.49f,0,0},1,1,
       {},{0.5f,0,0},{},0,0,0)||
    !world.addDynamicBody(101U,cube,{0.49f,0,0},1,1,
       {},{-0.5f,0,0},{2,2,1},0,0,0))
  return fail("granular world bodies are added");
 const auto step=world.step(1.0f/60.0f);
 const auto* bodyA=world.findBody(100U);
 const auto* bodyB=world.findBody(101U);
 if(!step.valid||step.confirmedContacts==0U||
    step.totalRollingResistanceImpulseNsM<=0.0f||
    step.totalTorsionalResistanceImpulseNsM<=0.0f||
    step.totalGranularDissipatedEnergyJ<=0.0f||
    bodyA==nullptr||bodyB==nullptr||
    bodyB->motion.angularVelocity.length()>=Vec3{2,2,1}.length())
  return fail("SimulationWorld runs granular resistance in its contact pipeline");

 std::cout<<"GRANULAR rollingImpulse="<<step.totalRollingResistanceImpulseNsM
  <<" torsionalImpulse="<<step.totalTorsionalResistanceImpulseNsM
  <<" dissipatedJ="<<step.totalGranularDissipatedEnergyJ<<'\n';
 std::cout<<"PASS: BPSNext granular contact model tests.\n";
 return 0;
}
