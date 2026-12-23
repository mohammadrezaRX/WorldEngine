#pragma once

#include "YourWorld/Math/Vec2.hpp"

namespace yw {

struct RigidBody2D final {
    float mass = 1.0f;
    float restitution = 0.35f;
    float friction = 0.65f;
    float linearDamping = 0.02f;
    float angularDamping = 0.05f;
    float gravityScale = 1.0f;

    bool isStatic = false;
    bool isKinematic = false;
    bool useGravity = true;
    bool fixedRotation = false;
    bool bullet = false;
    bool enableSleep = true;

    Vec2 velocity{};
    float angularVelocity = 0.0f;
    Vec2 accumulatedForce{};

    [[nodiscard]] float inverseMass() const noexcept {
        return (isStatic || isKinematic || mass <= 0.0f) ? 0.0f : 1.0f / mass;
    }

    void applyForce(Vec2 force) noexcept {
        if (!isStatic && !isKinematic) {
            accumulatedForce += force;
        }
    }
};

} // namespace yw
