#include "TextureProcessing3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace {
[[nodiscard]] double srgbToLinear(double value) noexcept {
    return value <= 0.04045
        ? value / 12.92
        : std::pow((value + 0.055) / 1.055, 2.4);
}

[[nodiscard]] double linearToSrgb(double value) noexcept {
    value = std::clamp(value, 0.0, 1.0);
    return value <= 0.0031308
        ? value * 12.92
        : 1.055 * std::pow(value, 1.0 / 2.4) - 0.055;
}

[[nodiscard]] std::uint8_t toByte(double value) noexcept {
    return static_cast<std::uint8_t>(
        std::clamp(std::lround(std::clamp(value, 0.0, 1.0) * 255.0), 0L, 255L));
}
} // namespace

namespace yw::renderer::detail {

bool resizeRgba8Area(
    const std::uint8_t* source,
    std::uint32_t sourceWidth,
    std::uint32_t sourceHeight,
    std::uint32_t destinationWidth,
    std::uint32_t destinationHeight,
    bool sourceIsSrgb,
    bool normalMap,
    std::vector<std::uint8_t>& destination) {
    if (source == nullptr || sourceWidth == 0 || sourceHeight == 0 ||
        destinationWidth == 0 || destinationHeight == 0 ||
        destinationWidth > sourceWidth || destinationHeight > sourceHeight) {
        return false;
    }

    const std::uint64_t sourcePixelCount =
        static_cast<std::uint64_t>(sourceWidth) * sourceHeight;
    const std::uint64_t outputPixelCount =
        static_cast<std::uint64_t>(destinationWidth) * destinationHeight;
    if (sourcePixelCount > std::numeric_limits<std::size_t>::max() / 4ULL ||
        outputPixelCount > std::numeric_limits<std::size_t>::max() / 4ULL) {
        return false;
    }
    destination.resize(static_cast<std::size_t>(outputPixelCount * 4ULL));

    for (std::uint32_t y = 0; y < destinationHeight; ++y) {
        const double sourceTop =
            static_cast<double>(y) * sourceHeight / destinationHeight;
        const double sourceBottom =
            static_cast<double>(y + 1U) * sourceHeight / destinationHeight;
        const std::uint32_t firstY = static_cast<std::uint32_t>(std::floor(sourceTop));
        const std::uint32_t endY = std::min(
            static_cast<std::uint32_t>(std::ceil(sourceBottom)), sourceHeight);

        for (std::uint32_t x = 0; x < destinationWidth; ++x) {
            const double sourceLeft =
                static_cast<double>(x) * sourceWidth / destinationWidth;
            const double sourceRight =
                static_cast<double>(x + 1U) * sourceWidth / destinationWidth;
            const std::uint32_t firstX = static_cast<std::uint32_t>(std::floor(sourceLeft));
            const std::uint32_t endX = std::min(
                static_cast<std::uint32_t>(std::ceil(sourceRight)), sourceWidth);

            double accumulatedR = 0.0;
            double accumulatedG = 0.0;
            double accumulatedB = 0.0;
            double accumulatedAlpha = 0.0;
            double accumulatedNormalX = 0.0;
            double accumulatedNormalY = 0.0;
            double accumulatedNormalZ = 0.0;
            double totalWeight = 0.0;

            for (std::uint32_t sourceY = firstY; sourceY < endY; ++sourceY) {
                const double weightY = std::max(
                    0.0, std::min(sourceBottom, static_cast<double>(sourceY + 1U)) -
                             std::max(sourceTop, static_cast<double>(sourceY)));
                if (weightY <= 0.0) continue;

                for (std::uint32_t sourceX = firstX; sourceX < endX; ++sourceX) {
                    const double weightX = std::max(
                        0.0, std::min(sourceRight, static_cast<double>(sourceX + 1U)) -
                                 std::max(sourceLeft, static_cast<double>(sourceX)));
                    const double weight = weightX * weightY;
                    if (weight <= 0.0) continue;

                    const std::size_t index =
                        (static_cast<std::size_t>(sourceY) * sourceWidth + sourceX) * 4U;
                    const double red = static_cast<double>(source[index]) / 255.0;
                    const double green = static_cast<double>(source[index + 1U]) / 255.0;
                    const double blue = static_cast<double>(source[index + 2U]) / 255.0;
                    const double alpha = static_cast<double>(source[index + 3U]) / 255.0;

                    if (normalMap) {
                        accumulatedNormalX += (red * 2.0 - 1.0) * weight;
                        accumulatedNormalY += (green * 2.0 - 1.0) * weight;
                        accumulatedNormalZ += (blue * 2.0 - 1.0) * weight;
                    } else if (sourceIsSrgb) {
                        // Premultiply in linear space to avoid transparent-edge color fringes.
                        accumulatedR += srgbToLinear(red) * alpha * weight;
                        accumulatedG += srgbToLinear(green) * alpha * weight;
                        accumulatedB += srgbToLinear(blue) * alpha * weight;
                    } else {
                        accumulatedR += red * weight;
                        accumulatedG += green * weight;
                        accumulatedB += blue * weight;
                    }

                    accumulatedAlpha += alpha * weight;
                    totalWeight += weight;
                }
            }

            if (totalWeight <= 0.0) return false;
            const double averageAlpha = accumulatedAlpha / totalWeight;
            double red = 0.0;
            double green = 0.0;
            double blue = 0.0;

            if (normalMap) {
                double nx = accumulatedNormalX / totalWeight;
                double ny = accumulatedNormalY / totalWeight;
                double nz = accumulatedNormalZ / totalWeight;
                const double length = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (length > 1.0e-8) {
                    nx /= length;
                    ny /= length;
                    nz /= length;
                } else {
                    nx = 0.0;
                    ny = 0.0;
                    nz = 1.0;
                }
                red = nx * 0.5 + 0.5;
                green = ny * 0.5 + 0.5;
                blue = nz * 0.5 + 0.5;
            } else if (sourceIsSrgb) {
                if (accumulatedAlpha > 1.0e-8) {
                    red = linearToSrgb(accumulatedR / accumulatedAlpha);
                    green = linearToSrgb(accumulatedG / accumulatedAlpha);
                    blue = linearToSrgb(accumulatedB / accumulatedAlpha);
                }
            } else {
                red = accumulatedR / totalWeight;
                green = accumulatedG / totalWeight;
                blue = accumulatedB / totalWeight;
            }

            const std::size_t outputIndex =
                (static_cast<std::size_t>(y) * destinationWidth + x) * 4U;
            destination[outputIndex] = toByte(red);
            destination[outputIndex + 1U] = toByte(green);
            destination[outputIndex + 2U] = toByte(blue);
            destination[outputIndex + 3U] = toByte(averageAlpha);
        }
    }

    return true;
}

} // namespace yw::renderer::detail
