#include "YourWorld/Physics/BPSNext/MassProperties.hpp"

#include <cmath>
#include <iostream>
#include <limits>

namespace {

bool near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

} // namespace

int main() {
    using yw::Vec3;
    using yw::physics::bpsnext::makeEquivalentSolidSphereProperties;

    constexpr float pi = 3.14159265358979323846f;
    constexpr float unitSphereVolume = (4.0f / 3.0f) * pi;

    const auto unit = makeEquivalentSolidSphereProperties(1.0f, unitSphereVolume);
    if (!unit.valid) return fail("unit-sphere properties are valid");
    if (!near(unit.equivalentSolidRadiusM, 1.0f, 1.0e-5f))
        return fail("equivalent radius follows solid volume");
    if (!near(unit.isotropicInertiaKgM2, 0.4f, 1.0e-5f))
        return fail("homogeneous solid-sphere inertia is 2/5 m r^2");
    if (!near(unit.inverseIsotropicInertia(), 2.5f, 1.0e-5f))
        return fail("inverse inertia is finite and correct");

    // Eight times the solid volume doubles the equivalent radius and
    // quadruples inertia when mass is unchanged.
    const auto larger = makeEquivalentSolidSphereProperties(
        1.0f, 8.0f * unitSphereVolume);
    if (!larger.valid ||
        !near(larger.equivalentSolidRadiusM, 2.0f, 1.0e-5f) ||
        !near(larger.isotropicInertiaKgM2, 1.6f, 2.0e-5f)) {
        return fail("solid-volume scaling is cubic for radius and quadratic for inertia");
    }

    // At fixed solid volume, inertia scales linearly with mass.
    const auto heavier = makeEquivalentSolidSphereProperties(
        3.0f, unitSphereVolume);
    if (!heavier.valid ||
        !near(heavier.isotropicInertiaKgM2, 1.2f, 2.0e-5f)) {
        return fail("inertia scales linearly with mass");
    }

    const Vec3 omega{2.0f, -3.0f, 4.0f};
    const Vec3 expectedAngularMomentum = omega * unit.isotropicInertiaKgM2;
    const Vec3 actualAngularMomentum = unit.angularMomentum(omega);
    if ((actualAngularMomentum - expectedAngularMomentum).length() > 1.0e-5f)
        return fail("angular momentum uses the same mass-properties model");

    const Vec3 angularImpulse{0.4f, -0.8f, 1.2f};
    const Vec3 angularVelocityDelta = unit.angularVelocityDelta(angularImpulse);
    if ((angularVelocityDelta * unit.isotropicInertiaKgM2 -
         angularImpulse).length() > 1.0e-5f) {
        return fail("angular impulse and inverse inertia are consistent");
    }

    const float expectedEnergy =
        0.5f * unit.isotropicInertiaKgM2 * omega.lengthSquared();
    if (!near(unit.rotationalKineticEnergy(omega), expectedEnergy, 1.0e-5f))
        return fail("rotational kinetic energy uses the same inertia");

    const auto invalidZeroMass = makeEquivalentSolidSphereProperties(
        0.0f, unitSphereVolume);
    const auto invalidNegativeVolume = makeEquivalentSolidSphereProperties(
        1.0f, -unitSphereVolume);
    const auto invalidNaN = makeEquivalentSolidSphereProperties(
        std::numeric_limits<float>::quiet_NaN(), unitSphereVolume);
    const auto invalidInfinity = makeEquivalentSolidSphereProperties(
        1.0f, std::numeric_limits<float>::infinity());
    if (invalidZeroMass.valid || invalidNegativeVolume.valid ||
        invalidNaN.valid || invalidInfinity.valid) {
        return fail("invalid mass and volume inputs are rejected");
    }
    if (invalidZeroMass.inverseIsotropicInertia() != 0.0f ||
        invalidZeroMass.rotationalKineticEnergy(omega) != 0.0f) {
        return fail("invalid properties fail safely");
    }

    std::cout << "PASS: BPSNext equivalent-solid mass properties and rotational invariants.\n";
    return 0;
}
