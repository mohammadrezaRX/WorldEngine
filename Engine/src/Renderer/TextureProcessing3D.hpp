#pragma once

#include <cstdint>
#include <vector>

namespace yw::renderer::detail {

// Area-weighted RGBA8 downsampling. RGB is filtered in linear light for sRGB
// images, alpha is premultiplied during color filtering, and normal maps are
// averaged as vectors then renormalized.
[[nodiscard]] bool resizeRgba8Area(
    const std::uint8_t* source,
    std::uint32_t sourceWidth,
    std::uint32_t sourceHeight,
    std::uint32_t destinationWidth,
    std::uint32_t destinationHeight,
    bool sourceIsSrgb,
    bool normalMap,
    std::vector<std::uint8_t>& destination);

} // namespace yw::renderer::detail
