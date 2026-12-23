#pragma once

#include <cmath>

namespace yw {

struct Vec3 final {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() noexcept = default;
    constexpr Vec3(float xValue, float yValue, float zValue) noexcept
        : x(xValue), y(yValue), z(zValue) {}

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& rhs) const noexcept {
        return {x + rhs.x, y + rhs.y, z + rhs.z};
    }
    [[nodiscard]] constexpr Vec3 operator-(const Vec3& rhs) const noexcept {
        return {x - rhs.x, y - rhs.y, z - rhs.z};
    }
    [[nodiscard]] constexpr Vec3 operator-() const noexcept {
        return {-x, -y, -z};
    }
    [[nodiscard]] constexpr Vec3 operator*(float scalar) const noexcept {
        return {x * scalar, y * scalar, z * scalar};
    }
    [[nodiscard]] constexpr Vec3 operator/(float scalar) const noexcept {
        return scalar != 0.0f ? Vec3{x / scalar, y / scalar, z / scalar} : Vec3{};
    }

    constexpr Vec3& operator+=(const Vec3& rhs) noexcept {
        x += rhs.x; y += rhs.y; z += rhs.z; return *this;
    }
    constexpr Vec3& operator-=(const Vec3& rhs) noexcept {
        x -= rhs.x; y -= rhs.y; z -= rhs.z; return *this;
    }
    constexpr Vec3& operator*=(float scalar) noexcept {
        x *= scalar; y *= scalar; z *= scalar; return *this;
    }

    [[nodiscard]] constexpr float lengthSquared() const noexcept {
        return x * x + y * y + z * z;
    }
    [[nodiscard]] float length() const noexcept {
        return std::sqrt(lengthSquared());
    }
    [[nodiscard]] Vec3 normalized() const noexcept {
        const float magnitude = length();
        return magnitude > 1.0e-6f ? *this / magnitude : Vec3{};
    }
};

[[nodiscard]] constexpr inline Vec3 operator*(float scalar, const Vec3& value) noexcept {
    return value * scalar;
}
[[nodiscard]] constexpr inline float dot(const Vec3& lhs, const Vec3& rhs) noexcept {
    return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}
[[nodiscard]] constexpr inline Vec3 cross(const Vec3& lhs, const Vec3& rhs) noexcept {
    return {
        lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.z * rhs.x - lhs.x * rhs.z,
        lhs.x * rhs.y - lhs.y * rhs.x
    };
}

} // namespace yw
