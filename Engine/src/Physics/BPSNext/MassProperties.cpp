#include "YourWorld/Physics/BPSNext/MassProperties.hpp"

#include <cmath>
#include <limits>

namespace yw::physics::bpsnext {
namespace {

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kSolidSphereInertiaFactor = 0.4;

[[nodiscard]] bool finitePositive(float value) noexcept {
    return std::isfinite(value) && value > 0.0f;
}

} // namespace

float MassProperties::inverseIsotropicInertia() const noexcept {
    if (!valid || !finitePositive(isotropicInertiaKgM2)) return 0.0f;
    return 1.0f / isotropicInertiaKgM2;
}

Vec3 MassProperties::angularMomentum(
    const Vec3& angularVelocity) const noexcept {
    if (!valid) return {};
    return angularVelocity * isotropicInertiaKgM2;
}

Vec3 MassProperties::angularVelocityDelta(
    const Vec3& angularImpulse) const noexcept {
    return angularImpulse * inverseIsotropicInertia();
}

float MassProperties::rotationalKineticEnergy(
    const Vec3& angularVelocity) const noexcept {
    if (!valid) return 0.0f;
    return 0.5f * isotropicInertiaKgM2 *
        angularVelocity.lengthSquared();
}

MassProperties makeEquivalentSolidSphereProperties(
    float massKg, float solidVolumeM3) noexcept {
    MassProperties result;
    if (!finitePositive(massKg) || !finitePositive(solidVolumeM3)) {
        return result;
    }

    const double volume = static_cast<double>(solidVolumeM3);
    const double mass = static_cast<double>(massKg);
    const double radius = std::cbrt((3.0 * volume) / (4.0 * kPi));
    const double inertia =
        kSolidSphereInertiaFactor * mass * radius * radius;

    constexpr double maxFloat =
        static_cast<double>(std::numeric_limits<float>::max());
    if (!std::isfinite(radius) || !std::isfinite(inertia) ||
        radius <= 0.0 || inertia <= 0.0 ||
        radius > maxFloat || inertia > maxFloat) {
        return result;
    }

    result.massKg = massKg;
    result.solidVolumeM3 = solidVolumeM3;
    result.equivalentSolidRadiusM = static_cast<float>(radius);
    result.isotropicInertiaKgM2 = static_cast<float>(inertia);
    result.valid = finitePositive(result.equivalentSolidRadiusM) &&
        finitePositive(result.isotropicInertiaKgM2);
    if (!result.valid) return {};

    return result;
}

} // namespace yw::physics::bpsnext
