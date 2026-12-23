#pragma once

#include "YourWorld/Physics/BPSNext/ContactManifold.hpp"

#include <array>
#include <cstdint>

namespace yw::physics::bpsnext {

struct ContactSolverBody final {
    Vec3 position{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    Quaternion orientation{};
    GeometryMassProperties massProperties{};
    float inverseMass = 0.0f;
    float restitution = 0.0f;
    float staticFriction = 0.6f;
    float dynamicFriction = 0.45f;
    bool valid = false;
};

struct ContactSolverSettings final {
    std::uint32_t velocityIterations = 10U;
    float timeStepSeconds = 1.0f / 60.0f;
    float penetrationSlopMeters = 0.005f;
    float baumgarteFactor = 0.2f;
    float maximumBiasSpeed = 2.0f;
    float restitutionVelocityThreshold = 0.5f;
    bool enableFriction = true;
};

struct ContactWarmStart final {
    bool valid = false;
    std::uint32_t contactCount = 0U;
    std::uint32_t matchedCount = 0U;
    float previousTimeStepSeconds = 0.0f;
    std::array<float, 4> normalImpulseNs{};
    std::array<Vec3, 4> frictionImpulseWorld{};
    std::array<bool, 4> matched{};
};

struct ContactSolveResult final {
    bool valid = false;
    std::uint32_t contactCount = 0U;
    std::uint32_t iterations = 0U;
    std::uint32_t warmStartedCount = 0U;
    float totalNormalImpulseNs = 0.0f;
    float totalFrictionImpulseNs = 0.0f;
    float maximumNormalResidual = 0.0f;
    std::array<float, 4> normalImpulseNs{};
    std::array<Vec3, 4> frictionImpulseWorld{};
};

// Dynamic bodies derive inverse mass and the complete local inertia tensor
// from ParticleGeometry's true-solid-volume mass properties.
[[nodiscard]] ContactSolverBody makeDynamicContactBody(
    const GeometryMassProperties& massProperties,
    const Vec3& worldPosition,
    const Quaternion& orientation = {},
    const Vec3& linearVelocity = {},
    const Vec3& angularVelocity = {},
    float restitution = 0.0f,
    float staticFriction = 0.6f,
    float dynamicFriction = 0.45f) noexcept;

// A static body has zero inverse mass and zero angular response.
[[nodiscard]] ContactSolverBody makeStaticContactBody(
    const Vec3& worldPosition,
    float restitution = 0.0f,
    float staticFriction = 0.6f,
    float dynamicFriction = 0.45f) noexcept;

// Solves non-penetration and restitution using sequential normal impulses.
// Coulomb friction is optionally solved at each point after its normal impulse.
// The body velocities are modified in place; positions are not integrated.
[[nodiscard]] ContactSolveResult solveContactImpulses(
    ContactSolverBody& a,
    ContactSolverBody& b,
    const ContactManifold& manifold,
    const ContactSolverSettings& settings = {},
    const ContactWarmStart* warmStart = nullptr) noexcept;

} // namespace yw::physics::bpsnext
