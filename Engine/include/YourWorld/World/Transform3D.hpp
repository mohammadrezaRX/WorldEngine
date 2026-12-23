#pragma once

#include "YourWorld/Math/Mat4.hpp"

namespace yw {

struct Transform3D final {
    Vec3 position{};
    Vec3 rotation{}; // Euler angles in radians: pitch (X), yaw (Y), roll (Z).
    Vec3 scale{1.0f, 1.0f, 1.0f};

    [[nodiscard]] Mat4 matrix() const noexcept {
        return Mat4::translation(position) *
            Mat4::rotationEuler(rotation) *
            Mat4::scaling(scale);
    }
};

} // namespace yw
