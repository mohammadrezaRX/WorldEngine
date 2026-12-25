#pragma once

#include "YourWorld/Renderer/Mesh3D.hpp"

#include <cstdint>
#include <string>

namespace yw::renderer {

struct GeometryDisplacementOptions3D final {
    std::uint32_t subdivisions = 4;
    float heightScale = 0.1f;
    float midlevel = 0.5f;
    TextureTransform3D textureTransform{};
};

// Builds a tessellated mesh with real vertex displacement from a linear height field.
// The source mesh is never modified.
[[nodiscard]] bool applyHeightDisplacement3D(
    const Mesh3D& source,
    const std::uint8_t* heightRgba,
    std::uint32_t heightWidth,
    std::uint32_t heightHeight,
    const GeometryDisplacementOptions3D& options,
    Mesh3D& output,
    std::string* error = nullptr);

} // namespace yw::renderer
