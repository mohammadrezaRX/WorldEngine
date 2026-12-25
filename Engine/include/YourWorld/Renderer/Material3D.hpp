#pragma once

#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Math/Vec3.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace yw::renderer {

enum class MaterialAlphaMode3D : std::uint8_t { Opaque, Mask, Blend };

struct TextureSource3D final {
    std::string path;
    std::shared_ptr<const std::vector<std::uint8_t>> encodedBytes;

    [[nodiscard]] bool empty() const noexcept {
        return path.empty() && (!encodedBytes || encodedBytes->empty());
    }
};

struct TextureTransform3D final {
    Vec2 offset{};
    Vec2 scale{1.0f, 1.0f};
    float rotation = 0.0f;
};

struct Material3D final {
    // Preserve the original aggregate-initialization order for source compatibility.
    Vec3 baseColor{0.72f, 0.74f, 0.78f};
    float roughness = 0.72f;
    float metallic = 0.0f;
    float baseColorAlpha = 1.0f;

    Vec3 emissiveFactor{};
    float emissiveStrength = 1.0f;
    float normalScale = 1.0f;
    float occlusionStrength = 1.0f;
    float alphaCutoff = 0.5f;
    float ior = 1.5f;
    float transmission = 0.0f;

    MaterialAlphaMode3D alphaMode = MaterialAlphaMode3D::Opaque;
    bool doubleSided = false;
    bool unlit = false;

    TextureSource3D baseColorTexture;
    TextureSource3D normalTexture;
    TextureSource3D metallicRoughnessTexture;
    TextureSource3D occlusionTexture;
    TextureSource3D emissiveTexture;
    // Optional scalar roughness map; overrides the G channel of metallicRoughnessTexture.
    TextureSource3D roughnessTexture;

    // KHR_texture_transform values for each independent material texture slot.
    TextureTransform3D baseColorTextureTransform{};
    TextureTransform3D normalTextureTransform{};
    TextureTransform3D metallicRoughnessTextureTransform{};
    TextureTransform3D occlusionTextureTransform{};
    TextureTransform3D emissiveTextureTransform{};
    TextureTransform3D roughnessTextureTransform{};

    // Optional linear height texture for parallax occlusion mapping.
    TextureSource3D heightTexture;
    TextureTransform3D heightTextureTransform{};
    float heightScale = 0.035f;
};

} // namespace yw::renderer
