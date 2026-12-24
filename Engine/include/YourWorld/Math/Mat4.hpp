#pragma once

#include "YourWorld/Math/Vec3.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace yw {

struct Mat4 final {
    std::array<float, 16> values{};

    [[nodiscard]] constexpr float* data() noexcept { return values.data(); }
    [[nodiscard]] constexpr const float* data() const noexcept { return values.data(); }
    [[nodiscard]] constexpr float& at(int row, int column) noexcept {
        return values[static_cast<std::size_t>(column * 4 + row)];
    }
    [[nodiscard]] constexpr float at(int row, int column) const noexcept {
        return values[static_cast<std::size_t>(column * 4 + row)];
    }

    [[nodiscard]] static constexpr Mat4 identity() noexcept {
        Mat4 result{};
        result.at(0, 0) = 1.0f; result.at(1, 1) = 1.0f;
        result.at(2, 2) = 1.0f; result.at(3, 3) = 1.0f;
        return result;
    }

    [[nodiscard]] static Mat4 translation(const Vec3& value) noexcept {
        Mat4 result = identity();
        result.at(0, 3) = value.x;
        result.at(1, 3) = value.y;
        result.at(2, 3) = value.z;
        return result;
    }

    [[nodiscard]] static Mat4 scaling(const Vec3& value) noexcept {
        Mat4 result = identity();
        result.at(0, 0) = value.x;
        result.at(1, 1) = value.y;
        result.at(2, 2) = value.z;
        return result;
    }

    [[nodiscard]] static Mat4 rotationEuler(const Vec3& radians) noexcept {
        const float cx = std::cos(radians.x), sx = std::sin(radians.x);
        const float cy = std::cos(radians.y), sy = std::sin(radians.y);
        const float cz = std::cos(radians.z), sz = std::sin(radians.z);

        Mat4 rx = identity();
        rx.at(1, 1) = cx; rx.at(1, 2) = -sx;
        rx.at(2, 1) = sx; rx.at(2, 2) = cx;
        Mat4 ry = identity();
        ry.at(0, 0) = cy; ry.at(0, 2) = sy;
        ry.at(2, 0) = -sy; ry.at(2, 2) = cy;
        Mat4 rz = identity();
        rz.at(0, 0) = cz; rz.at(0, 1) = -sz;
        rz.at(1, 0) = sz; rz.at(1, 1) = cz;
        return rz * ry * rx;
    }

    [[nodiscard]] static Mat4 perspective(
        float verticalFovRadians, float aspect, float nearPlane, float farPlane) noexcept {
        Mat4 result{};
        if (aspect <= 0.0f || nearPlane <= 0.0f || farPlane <= nearPlane) return identity();
        constexpr float pi = 3.14159265358979323846f;
        const float fov = std::clamp(verticalFovRadians, 0.01f, pi - 0.01f);
        const float f = 1.0f / std::tan(fov * 0.5f);
        // SDL_GPU uses Y-up normalized device coordinates and a 0..1 depth range.
        // Its Vulkan backend handles the API-specific coordinate conversion internally.
        result.at(0, 0) = f / aspect;
        result.at(1, 1) = f;
        result.at(2, 2) = farPlane / (nearPlane - farPlane);
        result.at(2, 3) = (farPlane * nearPlane) / (nearPlane - farPlane);
        result.at(3, 2) = -1.0f;
        return result;
    }

    [[nodiscard]] static Mat4 orthographic(
        float left, float right, float bottom, float top,
        float nearPlane, float farPlane) noexcept {
        Mat4 result = identity();
        if (std::abs(right - left) <= 1.0e-6f ||
            std::abs(top - bottom) <= 1.0e-6f ||
            std::abs(farPlane - nearPlane) <= 1.0e-6f) return result;
        result.at(0, 0) = 2.0f / (right - left);
        result.at(1, 1) = 2.0f / (top - bottom);
        // Right-handed camera space (visible points have negative Z), depth 0..1.
        result.at(2, 2) = 1.0f / (nearPlane - farPlane);
        result.at(0, 3) = -(right + left) / (right - left);
        result.at(1, 3) = -(top + bottom) / (top - bottom);
        result.at(2, 3) = nearPlane / (nearPlane - farPlane);
        return result;
    }

    [[nodiscard]] static Mat4 lookAt(
        const Vec3& eye, const Vec3& target, const Vec3& worldUp) noexcept {
        const Vec3 forward = (target - eye).normalized();
        Vec3 side = cross(forward, worldUp).normalized();
        if (side.lengthSquared() < 1.0e-8f) {
            side = cross(forward, Vec3{0.0f, 0.0f, 1.0f}).normalized();
        }
        const Vec3 up = cross(side, forward).normalized();

        Mat4 result = identity();
        result.at(0, 0) = side.x; result.at(0, 1) = side.y;
        result.at(0, 2) = side.z; result.at(0, 3) = -dot(side, eye);
        result.at(1, 0) = up.x; result.at(1, 1) = up.y;
        result.at(1, 2) = up.z; result.at(1, 3) = -dot(up, eye);
        result.at(2, 0) = -forward.x; result.at(2, 1) = -forward.y;
        result.at(2, 2) = -forward.z; result.at(2, 3) = dot(forward, eye);
        return result;
    }

    [[nodiscard]] Mat4 operator*(const Mat4& rhs) const noexcept {
        Mat4 result{};
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                for (int inner = 0; inner < 4; ++inner) {
                    result.at(row, column) += at(row, inner) * rhs.at(inner, column);
                }
            }
        }
        return result;
    }
};

} // namespace yw
