#pragma once

#include "YourWorld/Math/Vec2.hpp"

namespace yw {

struct Transform2D final {
    Vec2 position{};
    float rotation = 0.0f; // Radians; oriented-box collision is not part of Physics 0.1.
    Vec2 scale{1.0f, 1.0f};
};

} // namespace yw