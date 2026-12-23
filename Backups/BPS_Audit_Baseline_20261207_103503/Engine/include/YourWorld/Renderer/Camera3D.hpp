#pragma once

#include "YourWorld/Math/Mat4.hpp"

namespace yw::renderer {

struct Camera3D final {
    Vec3 position{7.5f, 6.0f, 9.5f};
    Vec3 target{0.0f, 0.0f, 0.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    float verticalFovRadians = 0.9599310886f;
    float aspectRatio = 16.0f / 9.0f;
    float nearPlane = 0.05f;
    float farPlane = 500.0f;

    [[nodiscard]] Mat4 viewMatrix() const noexcept {
        return Mat4::lookAt(position, target, up);
    }
    [[nodiscard]] Mat4 projectionMatrix() const noexcept {
        return Mat4::perspective(verticalFovRadians, aspectRatio, nearPlane, farPlane);
    }
    [[nodiscard]] Mat4 viewProjectionMatrix() const noexcept {
        return projectionMatrix() * viewMatrix();
    }
};

} // namespace yw::renderer
