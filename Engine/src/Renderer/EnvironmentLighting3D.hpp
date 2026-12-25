#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace yw::renderer::detail {

struct EnvironmentMipLevel3D final {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<float> rgba;
};

struct EnvironmentLightingData3D final {
    std::vector<EnvironmentMipLevel3D> specularMips;
    // Irradiance-convolved real spherical harmonics, RGB per coefficient.
    std::array<std::array<float, 3>, 9> diffuseIrradianceSH{};
};

// Builds a linear-light equirectangular environment, a GGX-prefiltered
// specular mip chain, and diffuse irradiance spherical harmonics.
[[nodiscard]] bool buildEnvironmentLighting3D(
    const float* rgba,
    std::uint32_t width,
    std::uint32_t height,
    EnvironmentLightingData3D& output);

} // namespace yw::renderer::detail
