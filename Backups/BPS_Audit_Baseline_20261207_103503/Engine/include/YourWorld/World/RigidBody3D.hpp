#pragma once

#include "YourWorld/Math/Vec3.hpp"

namespace yw {

struct RigidBody3D final {
    float mass = 1.0f;
    float friction = 0.55f;
    float restitution = 0.12f;
    float gravityFactor = 1.0f;
    bool isStatic = false;
    bool isKinematic = false;
    bool allowSleep = true;

    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
};

} // namespace yw
