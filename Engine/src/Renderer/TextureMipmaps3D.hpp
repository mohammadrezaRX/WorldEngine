#pragma once

#include <cstdint>
#include <vector>

namespace yw::renderer::detail {

struct Rgba8MipLevel3D final {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> pixels;
};

// Area-resamples a decoded RGBA image without dropping source texels. Color maps
// are filtered in linear light with premultiplied alpha; normal maps are averaged
// as vectors and renormalized. This is used when an explicit texture size cap is set.
[[nodiscard]] bool resampleRgba8Area(
    const std::uint8_t* source, std::uint32_t sourceWidth, std::uint32_t sourceHeight,
    std::uint32_t targetWidth, std::uint32_t targetHeight,
    bool sourceIsSrgb, bool normalMap, std::vector<std::uint8_t>& output);

// Builds mip levels while retaining the base image byte-for-byte. Color data is
// filtered in linear light with premultiplied alpha; normal maps are filtered as
// vectors and renormalized; non-color material maps are averaged as linear data.
[[nodiscard]] bool buildRgba8MipChain(
    const std::uint8_t* source, std::uint32_t width, std::uint32_t height,
    bool sourceIsSrgb, bool normalMap, std::vector<Rgba8MipLevel3D>& output);

} // namespace yw::renderer::detail
