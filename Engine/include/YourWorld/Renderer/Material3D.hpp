#pragma once

#include "YourWorld/Math/Vec3.hpp"

namespace yw::renderer {

struct Material3D final {
    Vec3 baseColor{0.72f, 0.74f, 0.78f};
    float roughness = 0.72f;
    float metallic = 0.0f;
    float opacity = 1.0f;
};

} // namespace yw::renderer
