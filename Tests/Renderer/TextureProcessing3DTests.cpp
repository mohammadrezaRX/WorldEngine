#include "Renderer/TextureProcessing3D.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

namespace {
int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "[TextureProcessing3D] FAIL: " << message << '\n';
        ++failures;
    }
}
}

int main() {
    {
        const std::uint8_t checker[] = {
            0, 0, 0, 255, 255, 255, 255, 255,
            255, 255, 255, 255, 0, 0, 0, 255
        };
        std::vector<std::uint8_t> output;
        const bool ok = yw::renderer::detail::resizeRgba8Area(
            checker, 2, 2, 1, 1, false, false, output);
        expect(ok && output.size() == 4, "2x2 area reduction must produce one RGBA pixel");
        if (ok && output.size() == 4) {
            expect(output[0] == 128 && output[1] == 128 && output[2] == 128,
                   "checkerboard reduction must average the full source footprint");
            expect(output[3] == 255, "opaque source pixels must remain opaque");
        }
    }

    {
        const std::uint8_t blackWhite[] = {0, 0, 0, 255, 255, 255, 255, 255};
        std::vector<std::uint8_t> output;
        const bool ok = yw::renderer::detail::resizeRgba8Area(
            blackWhite, 2, 1, 1, 1, true, false, output);
        expect(ok && output.size() == 4, "sRGB reduction must succeed");
        if (ok && output.size() == 4) {
            expect(output[0] >= 187 && output[0] <= 189,
                   "sRGB colors must be averaged in linear light");
        }
    }

    {
        const std::uint8_t transparentEdge[] = {
            255, 0, 0, 255, 0, 0, 255, 0
        };
        std::vector<std::uint8_t> output;
        const bool ok = yw::renderer::detail::resizeRgba8Area(
            transparentEdge, 2, 1, 1, 1, true, false, output);
        expect(ok && output.size() == 4, "alpha-aware reduction must succeed");
        if (ok && output.size() == 4) {
            expect(output[0] == 255 && output[1] == 0 && output[2] == 0,
                   "transparent blue texels must not bleed into opaque red");
            expect(output[3] == 128, "alpha coverage must be averaged");
        }
    }

    {
        const std::uint8_t normals[] = {
            255, 128, 128, 255, 128, 255, 128, 255
        };
        std::vector<std::uint8_t> output;
        const bool ok = yw::renderer::detail::resizeRgba8Area(
            normals, 2, 1, 1, 1, false, true, output);
        expect(ok && output.size() == 4, "normal-map reduction must succeed");
        if (ok && output.size() == 4) {
            const double nx = static_cast<double>(output[0]) / 127.5 - 1.0;
            const double ny = static_cast<double>(output[1]) / 127.5 - 1.0;
            const double nz = static_cast<double>(output[2]) / 127.5 - 1.0;
            const double length = std::sqrt(nx * nx + ny * ny + nz * nz);
            expect(std::abs(length - 1.0) < 0.02,
                   "filtered normal vectors must be renormalized");
        }
    }

    {
        std::vector<std::uint8_t> output;
        expect(!yw::renderer::detail::resizeRgba8Area(
                   nullptr, 2, 2, 1, 1, false, false, output),
               "null source data must be rejected");
        const std::uint8_t pixel[] = {0, 0, 0, 255};
        expect(!yw::renderer::detail::resizeRgba8Area(
                   pixel, 1, 1, 2, 1, false, false, output),
               "the downsampling helper must reject upscaling");
    }

    if (failures != 0) {
        std::cerr << failures << " texture processing test(s) failed.\n";
        return 1;
    }
    std::cout << "Texture processing tests passed.\n";
    return 0;
}
