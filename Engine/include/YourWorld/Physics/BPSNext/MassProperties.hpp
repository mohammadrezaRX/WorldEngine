#pragma once

#include "YourWorld/Math/Vec3.hpp"

namespace yw::physics::bpsnext {

// Initial mass model for BPSNext: a homogeneous sphere with the same true
// solid volume as the represented material. Collision envelopes are deliberately
// excluded from this calculation; they belong to the contact-geometry system.
struct MassProperties final {
    float massKg = 0.0f;
    float solidVolumeM3 = 0.0f;
    float equivalentSolidRadiusM = 0.0f;
    float isotropicInertiaKgM2 = 0.0f;
    bool valid = false;

    [[nodiscard]] float inverseIsotropicInertia() const noexcept;
    [[nodiscard]] Vec3 angularMomentum(const Vec3& angularVelocity) const noexcept;
    [[nodiscard]] Vec3 angularVelocityDelta(
        const Vec3& angularImpulse) const noexcept;
    [[nodiscard]] float rotationalKineticEnergy(
        const Vec3& angularVelocity) const noexcept;
};

// Returns invalid properties for non-finite, zero, negative, or unrepresentable
// inputs. This is an explicit equivalent-solid-sphere approximation, not a
// claim that a future non-spherical grain has spherical inertia.
[[nodiscard]] MassProperties makeEquivalentSolidSphereProperties(
    float massKg, float solidVolumeM3) noexcept;

} // namespace yw::physics::bpsnext
