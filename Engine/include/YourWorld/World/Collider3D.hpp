#pragma once

#include "YourWorld/Math/Vec3.hpp"

namespace yw {

enum class Collider3DType {
    None,
    Box,
    Sphere
};

struct Collider3D final {
    Collider3DType type = Collider3DType::None;
    Vec3 boxHalfExtents{0.5f, 0.5f, 0.5f};
    float sphereRadius = 0.5f;

    [[nodiscard]] static Collider3D makeBox(Vec3 halfExtents) noexcept {
        Collider3D result;
        result.type = Collider3DType::Box;
        result.boxHalfExtents = {
            halfExtents.x > 0.001f ? halfExtents.x : 0.001f,
            halfExtents.y > 0.001f ? halfExtents.y : 0.001f,
            halfExtents.z > 0.001f ? halfExtents.z : 0.001f
        };
        return result;
    }

    [[nodiscard]] static Collider3D makeSphere(float radius) noexcept {
        Collider3D result;
        result.type = Collider3DType::Sphere;
        result.sphereRadius = radius > 0.001f ? radius : 0.001f;
        return result;
    }
};

} // namespace yw
