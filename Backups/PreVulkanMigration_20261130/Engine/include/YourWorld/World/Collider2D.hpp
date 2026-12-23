#pragma once

#include "YourWorld/Math/Vec2.hpp"

namespace yw {

enum class ColliderType2D {
    None,
    Circle,
    Box
};

struct Collider2D final {
    ColliderType2D type = ColliderType2D::None;
    float radius = 0.0f;
    Vec2 size{}; // Full width and height for an axis-aligned box.

    [[nodiscard]] static Collider2D makeCircle(float circleRadius) noexcept {
        Collider2D result;
        result.type = ColliderType2D::Circle;
        result.radius = circleRadius;
        return result;
    }

    [[nodiscard]] static Collider2D makeBox(Vec2 fullSize) noexcept {
        Collider2D result;
        result.type = ColliderType2D::Box;
        result.size = fullSize;
        return result;
    }
};

} // namespace yw