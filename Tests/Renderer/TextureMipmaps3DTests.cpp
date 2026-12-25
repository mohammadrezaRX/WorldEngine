#include "Renderer/TextureMipmaps3D.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

namespace {
int failures = 0;
void expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "[TextureMipmaps3D] FAIL: " << message << '\n';
        ++failures;
    }
}
} // namespace

int main() {
    using yw::renderer::detail::Rgba8MipLevel3D;
    using yw::renderer::detail::buildRgba8MipChain;
    using yw::renderer::detail::resampleRgba8Area;

    {
        const std::uint8_t checker[] = {
            0, 0, 0, 255, 255, 255, 255, 255,
            255, 255, 255, 255, 0, 0, 0, 255
        };
        std::vector<Rgba8MipLevel3D> chain;
        const bool ok = buildRgba8MipChain(checker, 2, 2, false, false, chain);
        expect(ok && chain.size() == 2, "2x2 image must produce one mip level");
        if (ok && chain.size() == 2) {
            expect(chain[1].pixels[0] == 128 && chain[1].pixels[1] == 128 &&
                   chain[1].pixels[2] == 128, "data maps average all source texels");
            expect(chain[1].pixels[3] == 255, "opaque alpha remains opaque");
            expect(chain[0].pixels == std::vector<std::uint8_t>(checker, checker + 16),
                   "base source level is retained exactly");
        }
    }
    {
        const std::uint8_t blackWhite[] = {0, 0, 0, 255, 255, 255, 255, 255};
        std::vector<Rgba8MipLevel3D> chain;
        const bool ok = buildRgba8MipChain(blackWhite, 2, 1, true, false, chain);
        expect(ok && chain.size() == 2, "sRGB image must produce a mip chain");
        if (ok && chain.size() == 2)
            expect(chain[1].pixels[0] >= 187 && chain[1].pixels[0] <= 189,
                   "sRGB data is averaged in linear light");
    }
    {
        const std::uint8_t alphaEdge[] = {255, 0, 0, 255, 0, 0, 255, 0};
        std::vector<Rgba8MipLevel3D> chain;
        const bool ok = buildRgba8MipChain(alphaEdge, 2, 1, true, false, chain);
        expect(ok && chain.size() == 2, "alpha texture must produce a mip chain");
        if (ok && chain.size() == 2) {
            expect(chain[1].pixels[0] == 255 && chain[1].pixels[1] == 0 &&
                   chain[1].pixels[2] == 0,
                   "transparent hidden RGB does not bleed into opaque color");
            expect(chain[1].pixels[3] == 128, "alpha coverage is averaged");
        }
    }
    {
        const std::uint8_t normals[] = {255, 128, 128, 255, 128, 255, 128, 255};
        std::vector<Rgba8MipLevel3D> chain;
        const bool ok = buildRgba8MipChain(normals, 2, 1, false, true, chain);
        expect(ok && chain.size() == 2, "normal map must produce a mip chain");
        if (ok && chain.size() == 2) {
            const auto& mip = chain[1].pixels;
            const double nx = static_cast<double>(mip[0]) / 127.5 - 1.0;
            const double ny = static_cast<double>(mip[1]) / 127.5 - 1.0;
            const double nz = static_cast<double>(mip[2]) / 127.5 - 1.0;
            expect(std::abs(std::sqrt(nx*nx + ny*ny + nz*nz) - 1.0) < 0.02,
                   "normal mip levels average and renormalize tangent-space vectors");
        }
    }
    {
        const std::uint8_t oddWidth[] = {
            0, 0, 0, 255, 128, 128, 128, 255, 255, 255, 255, 255
        };
        std::vector<Rgba8MipLevel3D> chain;
        const bool ok = buildRgba8MipChain(oddWidth, 3, 1, false, false, chain);
        expect(ok && chain.size() == 2, "odd image dimensions produce a mip chain");
        if (ok && chain.size() == 2)
            expect(chain[1].pixels[0] >= 127 && chain[1].pixels[0] <= 129,
                   "odd-dimension mip generation includes every texel");
    }
    {
        const std::uint8_t source[] = {
            0, 0, 0, 255, 128, 128, 128, 255, 255, 255, 255, 255
        };
        std::vector<std::uint8_t> reduced;
        const bool ok = resampleRgba8Area(
            source, 3, 1, 2, 1, false, false, reduced);
        expect(ok && reduced.size() == 8,
               "explicit texture downscaling must return the requested dimensions");
        if (ok && reduced.size() == 8) {
            expect(reduced[0] >= 42 && reduced[0] <= 44 &&
                   reduced[4] >= 212 && reduced[4] <= 214,
                   "area filtering must integrate every covered texel, including fractional edge coverage");
        }
    }
    {
        const std::uint8_t blackWhite[] = {0, 0, 0, 255, 255, 255, 255, 255};
        std::vector<std::uint8_t> reduced;
        const bool ok = resampleRgba8Area(
            blackWhite, 2, 1, 1, 1, true, false, reduced);
        expect(ok && reduced.size() == 4,
               "sRGB area downscaling must return a valid pixel");
        if (ok && reduced.size() == 4) {
            expect(reduced[0] >= 187 && reduced[0] <= 189,
                   "sRGB area downscaling must average in linear light");
        }
    }
    {
        const std::uint8_t alphaEdge[] = {
            255, 0, 0, 255, 0, 0, 255, 0
        };
        std::vector<std::uint8_t> reduced;
        const bool ok = resampleRgba8Area(
            alphaEdge, 2, 1, 1, 1, true, false, reduced);
        expect(ok && reduced.size() == 4,
               "alpha-aware area downscaling must return a valid pixel");
        if (ok && reduced.size() == 4) {
            expect(reduced[0] == 255 && reduced[1] == 0 && reduced[2] == 0,
                   "area downscaling must prevent transparent hidden RGB from bleeding");
            expect(reduced[3] >= 127 && reduced[3] <= 128,
                   "area downscaling must preserve averaged alpha coverage");
        }
    }
    {
        const std::uint8_t normals[] = {
            255, 128, 128, 255, 128, 255, 128, 255
        };
        std::vector<std::uint8_t> reduced;
        const bool ok = resampleRgba8Area(
            normals, 2, 1, 1, 1, false, true, reduced);
        expect(ok && reduced.size() == 4,
               "normal-map downscaling must preserve a valid output texel");
        if (ok && reduced.size() == 4) {
            const double nx = static_cast<double>(reduced[0]) / 127.5 - 1.0;
            const double ny = static_cast<double>(reduced[1]) / 127.5 - 1.0;
            const double nz = static_cast<double>(reduced[2]) / 127.5 - 1.0;
            expect(std::abs(std::sqrt(nx * nx + ny * ny + nz * nz) - 1.0) < 0.02,
                   "normal-map downscaling must average vectors and renormalize them");
        }
    }
    {
        std::vector<Rgba8MipLevel3D> chain;
        expect(!buildRgba8MipChain(nullptr, 2, 2, false, false, chain),
               "null texture data is rejected");
        const std::uint8_t pixel[] = {0, 0, 0, 255};
        expect(buildRgba8MipChain(pixel, 1, 1, false, false, chain) && chain.size() == 1,
               "1x1 texture remains a valid single-level texture");
    }
    if (failures != 0) {
        std::cerr << failures << " texture mipmap regression test(s) failed.\n";
        return 1;
    }
    std::cout << "Texture mipmap regression tests passed.\n";
    return 0;
}
