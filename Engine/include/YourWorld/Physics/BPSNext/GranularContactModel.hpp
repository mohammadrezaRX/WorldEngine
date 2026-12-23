#pragma once
#include "YourWorld/Physics/BPSNext/ContactSolver.hpp"
namespace yw::physics::bpsnext {
struct GranularContactSettings final {
    bool enableRollingResistance=false;
    bool enableTorsionalResistance=false;
    float rollingResistanceCoefficient=0.0f;
    float torsionalResistanceCoefficient=0.0f;
    float minimumNormalImpulseNs=1.0e-6f;
    float energyRelativeTolerance=1.0e-5f;
};
struct GranularContactResult final {
    bool valid=false;
    ContactSolveResult contact{};
    Vec3 rollingAngularImpulseNsM{};
    Vec3 torsionalAngularImpulseNsM{};
    float dissipatedRotationalEnergyJ=0.0f;
};
[[nodiscard]] bool validGranularContactSettings(
    const GranularContactSettings& settings) noexcept;
[[nodiscard]] GranularContactResult solveGranularContactImpulses(
    ContactSolverBody& bodyA,ContactSolverBody& bodyB,
    const ContactManifold& manifold,
    const ContactSolverSettings& solverSettings,
    const GranularContactSettings& granularSettings,
    const ContactWarmStart* warmStart=nullptr) noexcept;
} // namespace yw::physics::bpsnext
