#pragma once

#include <cmath>

namespace yw {

struct Vec2 final {
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2() noexcept = default;
    constexpr Vec2(float xValue, float yValue) noexcept : x(xValue), y(yValue) {}

    [[nodiscard]] constexpr Vec2 operator+(const Vec2& rhs) const noexcept {
        return {x + rhs.x, y + rhs.y};
    }
    [[nodiscard]] constexpr Vec2 operator-(const Vec2& rhs) const noexcept {
        return {x - rhs.x, y - rhs.y};
    }
    [[nodiscard]] constexpr Vec2 operator*(float scalar) const noexcept {
        return {x * scalar, y * scalar};
    }
    [[nodiscard]] constexpr Vec2 operator/(float scalar) const noexcept {
        return {x / scalar, y / scalar};
    }

    constexpr Vec2& operator+=(const Vec2& rhs) noexcept {
        x += rhs.x;
        y += rhs.y;
        return *this;
    }
    constexpr Vec2& operator-=(const Vec2& rhs) noexcept {
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }
    constexpr Vec2& operator*=(float scalar) noexcept {
        x *= scalar;
        y *= scalar;
        return *this;
    }

    [[nodiscard]] float lengthSquared() const noexcept {
        return x * x + y * y;
    }
    [[nodiscard]] float length() const noexcept {
        return std::sqrt(lengthSquared());
    }
    [[nodiscard]] Vec2 normalized() const noexcept {
        const float magnitude = length();
        return magnitude > 1.0e-6f ? *this / magnitude : Vec2{};
    }
};

[[nodiscard]] constexpr inline Vec2 operator*(float scalar, const Vec2& value) noexcept {
    return value * scalar;
}

[[nodiscard]] constexpr inline float dot(const Vec2& lhs, const Vec2& rhs) noexcept {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

} // namespace yw