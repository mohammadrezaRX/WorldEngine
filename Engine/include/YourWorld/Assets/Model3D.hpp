#pragma once

#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace yw::assets {

struct ModelPrimitive3D final {
    std::string name;
    std::string materialName;
    renderer::Mesh3D mesh;
    renderer::Material3D material;
    std::int32_t baseColorImage = -1;
    std::int32_t normalImage = -1;
    std::int32_t metallicRoughnessImage = -1;
    std::int32_t occlusionImage = -1;
    std::int32_t emissiveImage = -1;
    std::int32_t clearcoatImage = -1;
    std::int32_t clearcoatRoughnessImage = -1;
    std::int32_t clearcoatNormalImage = -1;
};

struct ModelImage3D final {
    std::vector<std::uint8_t> encodedBytes;
    std::string mimeType;
};

struct Model3D final {
    std::vector<ModelPrimitive3D> primitives;
    std::vector<ModelImage3D> images;

    [[nodiscard]] bool isValid() const noexcept {
        return !primitives.empty();
    }
};

[[nodiscard]] bool loadGLBModel(
    const std::string& path, Model3D& model, std::string& error);

[[nodiscard]] bool fitModelToBounds(
    Model3D& model, const Vec3& targetBounds) noexcept;

} // namespace yw::assets
