#pragma once

#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Math/Vec3.hpp"

#include <array>
#include <cstdint>

namespace yw::renderer {

struct TextureUvTransform3D final {
    Vec2 offset{};
    Vec2 scale{1.0f, 1.0f};
    float rotation = 0.0f;
    std::uint32_t texCoord = 0;
};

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
    // Slot order: base color, normal, roughness, AO, metallic-roughness,
    // emissive, clearcoat, clearcoat roughness, clearcoat normal.
    std::array<TextureUvTransform3D, 9> textureUvTransforms{};
};

} // namespace yw::renderer
