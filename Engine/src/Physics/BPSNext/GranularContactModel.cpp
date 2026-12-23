#include "YourWorld/Physics/BPSNext/GranularContactModel.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace yw::physics::bpsnext {
namespace {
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
bool dynamic(const ContactSolverBody& b) noexcept {
    return b.valid&&b.inverseMass>0.0f&&b.massProperties.valid;
}
Vec3 inverseInertiaWorld(
    const ContactSolverBody& body,const Vec3& worldVector) noexcept {
    if(!dynamic(body)) return {};
    const Quaternion q=normalized(body.orientation);
    const Vec3 local=inverseRotate(worldVector,q);
    return rotate(body.massProperties.inverseInertiaMultiply(local),q);
}
float inverseAngularMass(
    const ContactSolverBody& body,const Vec3& axis) noexcept {
    if(!dynamic(body)) return 0.0f;
    const Vec3 response=inverseInertiaWorld(body,axis);
    const float value=yw::dot(axis,response);
    return std::isfinite(value)&&value>0.0f?value:0.0f;
}
bool applyAngularImpulse(
    ContactSolverBody& body,const Vec3& impulse) noexcept {
    if(!dynamic(body)) return true;
    const Vec3 delta=inverseInertiaWorld(body,impulse);
    const Vec3 updated=body.angularVelocity+delta;
    if(!finite(updated)) return false;
    body.angularVelocity=updated;
    return true;
}
float rotationalEnergy(const ContactSolverBody& b) noexcept {
    if(!dynamic(b)) return 0.0f;
    const Quaternion q=normalized(b.orientation);
    const Vec3 localOmega=inverseRotate(b.angularVelocity,q);
    const Vec3 localL=b.massProperties.multiplyInertia(localOmega);
    const double energy=0.5*(
        static_cast<double>(localOmega.x)*localL.x+
        static_cast<double>(localOmega.y)*localL.y+
        static_cast<double>(localOmega.z)*localL.z);
    return std::isfinite(energy)&&energy>=0.0?
        static_cast<float>(energy):std::numeric_limits<float>::quiet_NaN();
}
float effectiveRadius(
    const ContactSolverBody& a,const ContactSolverBody& b) noexcept {
    const float ra=dynamic(a)?a.massProperties.boundingRadiusM:0.0f;
    const float rb=dynamic(b)?b.massProperties.boundingRadiusM:0.0f;
    if(ra>0.0f&&rb>0.0f) return 2.0f*ra*rb/(ra+rb);
    return std::max(ra,rb);
}
bool applyResistanceMode(
    ContactSolverBody& a,ContactSolverBody& b,
    const Vec3& axis,float relativeSpeed,float coefficient,
    float radius,float normalImpulse,Vec3& appliedImpulse) noexcept {
    if(coefficient<=0.0f||relativeSpeed<=1.0e-7f||
       radius<=0.0f||normalImpulse<=0.0f) return true;
    const Vec3 unitAxis=axis.normalized();
    if(unitAxis.lengthSquared()<=0.9f) return true;
    const float inverseMass=inverseAngularMass(a,unitAxis)+
        inverseAngularMass(b,unitAxis);
    if(!std::isfinite(inverseMass)||inverseMass<=1.0e-12f) return true;
    const float required=relativeSpeed/inverseMass;
    const float maximum=coefficient*radius*normalImpulse;
    const float magnitude=std::min(required,maximum);
    if(!std::isfinite(magnitude)||magnitude<0.0f) return false;
    const Vec3 impulse=unitAxis*magnitude;
    if(!applyAngularImpulse(a,impulse)||
       !applyAngularImpulse(b,-impulse)) return false;
    appliedImpulse=impulse;
    return true;
}
}
bool validGranularContactSettings(
    const GranularContactSettings& s) noexcept {
    return std::isfinite(s.rollingResistanceCoefficient)&&
        s.rollingResistanceCoefficient>=0.0f&&
        s.rollingResistanceCoefficient<=1.0f&&
        std::isfinite(s.torsionalResistanceCoefficient)&&
        s.torsionalResistanceCoefficient>=0.0f&&
        s.torsionalResistanceCoefficient<=1.0f&&
        std::isfinite(s.minimumNormalImpulseNs)&&
        s.minimumNormalImpulseNs>=0.0f&&
        std::isfinite(s.energyRelativeTolerance)&&
        s.energyRelativeTolerance>=0.0f&&
        s.energyRelativeTolerance<=0.01f;
}
GranularContactResult solveGranularContactImpulses(
    ContactSolverBody& bodyA,ContactSolverBody& bodyB,
    const ContactManifold& manifold,const ContactSolverSettings& solverSettings,
    const GranularContactSettings& granularSettings,
    const ContactWarmStart* warmStart) noexcept {
    GranularContactResult result;
    if(!validGranularContactSettings(granularSettings)) return result;
    ContactSolverBody a=bodyA,b=bodyB;
    result.contact=solveContactImpulses(
        a,b,manifold,solverSettings,warmStart);
    if(!result.contact.valid) return result;
    const float before=rotationalEnergy(a)+rotationalEnergy(b);
    if(!std::isfinite(before)) return result;
    const float normalImpulse=result.contact.totalNormalImpulseNs;
    const float radius=effectiveRadius(a,b);
    if(normalImpulse>=granularSettings.minimumNormalImpulseNs&&radius>0.0f) {
        const Vec3 normal=manifold.normal.normalized();
        if(normal.lengthSquared()<=0.9f) return result;
        const Vec3 relativeOmega=b.angularVelocity-a.angularVelocity;
        const float twistSpeed=yw::dot(relativeOmega,normal);
        const Vec3 twist=normal*twistSpeed;
        const Vec3 rolling=relativeOmega-twist;
        if(granularSettings.enableRollingResistance&&
           !applyResistanceMode(a,b,rolling,rolling.length(),
             granularSettings.rollingResistanceCoefficient,radius,
             normalImpulse,result.rollingAngularImpulseNsM)) return result;
        if(granularSettings.enableTorsionalResistance&&
           !applyResistanceMode(a,b,twist,std::abs(twistSpeed),
             granularSettings.torsionalResistanceCoefficient,radius,
             normalImpulse,result.torsionalAngularImpulseNsM)) return result;
    }
    const float after=rotationalEnergy(a)+rotationalEnergy(b);
    if(!std::isfinite(after)) return result;
    const float tolerance=granularSettings.energyRelativeTolerance*
        std::max(before,1.0e-12f);
    if(after>before+tolerance) return result;
    result.dissipatedRotationalEnergyJ=std::max(0.0f,before-after);
    bodyA=a;bodyB=b;result.valid=true;return result;
}
} // namespace yw::physics::bpsnext
