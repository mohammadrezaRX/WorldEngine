#pragma once

#include "YourWorld/Math/Vec3.hpp"

namespace yw::renderer {

struct Material3D final {
    Vec3 baseColor{0.72f, 0.74f, 0.78f};
    float roughness = 0.72f;
    float metallic = 0.0f;
    float opacity = 1.0f;
    Vec3 emissive{0.0f, 0.0f, 0.0f};
    float normalScale = 1.0f;
    float occlusionStrength = 1.0f;
    float clearcoat = 0.0f;
    float clearcoatRoughness = 0.10f;
    float clearcoatNormalScale = 1.0f;
};

} // namespace yw::renderer
