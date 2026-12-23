#pragma once

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Material3D.hpp"

#include <string>
#include <vector>

namespace pishtaz {

struct ImportedGlbPrimitive final {
    yw::renderer::Mesh3D mesh;
    yw::renderer::Material3D material;
};

// Loads triangle primitives from a binary glTF 2.0 file. Supports embedded GLB
// buffers, node transforms, PBR base-color factors and EXT_meshopt_compression.
[[nodiscard]] bool loadGlbModel(
    const std::string& path,
    std::vector<ImportedGlbPrimitive>& output,
    std::string& error);

} // namespace pishtaz
