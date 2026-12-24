#pragma once

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Material3D.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace pishtaz {

struct ImportedGlbPrimitive final {
    yw::renderer::Mesh3D mesh;
    yw::renderer::Material3D material;
    std::int32_t baseColorImage = -1;
    std::int32_t normalImage = -1;
    std::int32_t metallicRoughnessImage = -1;
    std::int32_t occlusionImage = -1;
    std::int32_t emissiveImage = -1;
};

struct ImportedGlbImage final {
    std::vector<std::uint8_t> encodedBytes;
    std::string mimeType;
};

// Loads triangle primitives and embedded image payloads from binary glTF 2.0.
// Supports node transforms, PBR factors, embedded PNG/JPEG maps and meshopt.
[[nodiscard]] bool loadGlbModel(
    const std::string& path,
    std::vector<ImportedGlbPrimitive>& output,
    std::vector<ImportedGlbImage>& images,
    std::string& error);

} // namespace pishtaz
