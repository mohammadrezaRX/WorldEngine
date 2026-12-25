#include "TextureMipmaps3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

namespace {
[[nodiscard]] double srgbToLinear(double value) noexcept {
    return value <= 0.04045 ? value / 12.92
        : std::pow((value + 0.055) / 1.055, 2.4);
}
[[nodiscard]] double linearToSrgb(double value) noexcept {
    value = std::clamp(value, 0.0, 1.0);
    return value <= 0.0031308 ? value * 12.92
        : 1.055 * std::pow(value, 1.0 / 2.4) - 0.055;
}
[[nodiscard]] std::uint8_t toByte(double value) noexcept {
    const long rounded = std::lround(std::clamp(value, 0.0, 1.0) * 255.0);
    return static_cast<std::uint8_t>(std::clamp(rounded, 0L, 255L));
}
} // namespace

namespace yw::renderer::detail {

bool resampleRgba8Area(
    const std::uint8_t* source, std::uint32_t sourceWidth, std::uint32_t sourceHeight,
    std::uint32_t targetWidth, std::uint32_t targetHeight,
    bool sourceIsSrgb, bool normalMap, std::vector<std::uint8_t>& output) {
    output.clear();
    if (source == nullptr || sourceWidth == 0 || sourceHeight == 0 ||
        targetWidth == 0 || targetHeight == 0 ||
        targetWidth > sourceWidth || targetHeight > sourceHeight) {
        return false;
    }

    constexpr std::uint64_t maxBytes =
        std::numeric_limits<std::uint64_t>::max();
    if (static_cast<std::uint64_t>(sourceWidth) > maxBytes / 4ULL / sourceHeight ||
        static_cast<std::uint64_t>(targetWidth) > maxBytes / 4ULL / targetHeight) {
        return false;
    }
    const std::uint64_t sourceBytes =
        static_cast<std::uint64_t>(sourceWidth) * sourceHeight * 4ULL;
    const std::uint64_t targetBytes =
        static_cast<std::uint64_t>(targetWidth) * targetHeight * 4ULL;
    if (sourceBytes > std::numeric_limits<std::size_t>::max() ||
        targetBytes > std::numeric_limits<std::size_t>::max()) {
        return false;
    }

    try {
        output.resize(static_cast<std::size_t>(targetBytes));
        for (std::uint32_t y = 0; y < targetHeight; ++y) {
            const double top = static_cast<double>(y) * sourceHeight / targetHeight;
            const double bottom = static_cast<double>(y + 1U) * sourceHeight / targetHeight;
            const std::uint32_t firstY = static_cast<std::uint32_t>(std::floor(top));
            const std::uint32_t endY = std::min(
                static_cast<std::uint32_t>(std::ceil(bottom)), sourceHeight);

            for (std::uint32_t x = 0; x < targetWidth; ++x) {
                const double left = static_cast<double>(x) * sourceWidth / targetWidth;
                const double right = static_cast<double>(x + 1U) * sourceWidth / targetWidth;
                const std::uint32_t firstX = static_cast<std::uint32_t>(std::floor(left));
                const std::uint32_t endX = std::min(
                    static_cast<std::uint32_t>(std::ceil(right)), sourceWidth);

                double sumR = 0.0, sumG = 0.0, sumB = 0.0;
                double sumAlpha = 0.0, sumNormalX = 0.0;
                double sumNormalY = 0.0, sumNormalZ = 0.0, totalWeight = 0.0;
                for (std::uint32_t sourceY = firstY; sourceY < endY; ++sourceY) {
                    const double weightY = std::max(
                        0.0, std::min(bottom, static_cast<double>(sourceY + 1U)) -
                                 std::max(top, static_cast<double>(sourceY)));
                    if (weightY <= 0.0) continue;
                    for (std::uint32_t sourceX = firstX; sourceX < endX; ++sourceX) {
                        const double weightX = std::max(
                            0.0, std::min(right, static_cast<double>(sourceX + 1U)) -
                                     std::max(left, static_cast<double>(sourceX)));
                        const double weight = weightX * weightY;
                        if (weight <= 0.0) continue;
                        const std::size_t index =
                            (static_cast<std::size_t>(sourceY) * sourceWidth + sourceX) * 4U;
                        const double red = static_cast<double>(source[index]) / 255.0;
                        const double green = static_cast<double>(source[index + 1U]) / 255.0;
                        const double blue = static_cast<double>(source[index + 2U]) / 255.0;
                        const double alpha = static_cast<double>(source[index + 3U]) / 255.0;
                        if (normalMap) {
                            sumNormalX += (red * 2.0 - 1.0) * weight;
                            sumNormalY += (green * 2.0 - 1.0) * weight;
                            sumNormalZ += (blue * 2.0 - 1.0) * weight;
                        } else if (sourceIsSrgb) {
                            sumR += srgbToLinear(red) * alpha * weight;
                            sumG += srgbToLinear(green) * alpha * weight;
                            sumB += srgbToLinear(blue) * alpha * weight;
                        } else {
                            sumR += red * weight;
                            sumG += green * weight;
                            sumB += blue * weight;
                        }
                        sumAlpha += alpha * weight;
                        totalWeight += weight;
                    }
                }
                if (totalWeight <= 0.0) {
                    output.clear();
                    return false;
                }

                const double alpha = sumAlpha / totalWeight;
                double red = 0.0, green = 0.0, blue = 0.0;
                if (normalMap) {
                    double nx = sumNormalX / totalWeight;
                    double ny = sumNormalY / totalWeight;
                    double nz = sumNormalZ / totalWeight;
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
                    if (sumAlpha > 1.0e-8) {
                        red = linearToSrgb(sumR / sumAlpha);
                        green = linearToSrgb(sumG / sumAlpha);
                        blue = linearToSrgb(sumB / sumAlpha);
                    }
                } else {
                    red = sumR / totalWeight;
                    green = sumG / totalWeight;
                    blue = sumB / totalWeight;
                }

                const std::size_t destination =
                    (static_cast<std::size_t>(y) * targetWidth + x) * 4U;
                output[destination] = toByte(red);
                output[destination + 1U] = toByte(green);
                output[destination + 2U] = toByte(blue);
                output[destination + 3U] = toByte(alpha);
            }
        }
    } catch (...) {
        output.clear();
        return false;
    }
    return true;
}

bool buildRgba8MipChain(
    const std::uint8_t* source, std::uint32_t width, std::uint32_t height,
    bool sourceIsSrgb, bool normalMap, std::vector<Rgba8MipLevel3D>& output) {
    output.clear();
    if (source == nullptr || width == 0 || height == 0) return false;
    if (static_cast<std::uint64_t>(width) >
        std::numeric_limits<std::uint64_t>::max() / 4ULL / height) return false;

    const std::uint64_t sourceBytes =
        static_cast<std::uint64_t>(width) * height * 4ULL;
    if (sourceBytes > std::numeric_limits<std::size_t>::max()) return false;

    Rgba8MipLevel3D base;
    base.width = width;
    base.height = height;
    base.pixels.assign(source, source + static_cast<std::size_t>(sourceBytes));
    output.push_back(std::move(base));

    while (width > 1U || height > 1U) {
        const Rgba8MipLevel3D& previous = output.back();
        const std::uint32_t nextWidth = std::max(1U, width / 2U);
        const std::uint32_t nextHeight = std::max(1U, height / 2U);
        const std::uint64_t nextBytes =
            static_cast<std::uint64_t>(nextWidth) * nextHeight * 4ULL;
        if (nextBytes > std::numeric_limits<std::size_t>::max()) {
            output.clear();
            return false;
        }

        Rgba8MipLevel3D next;
        next.width = nextWidth;
        next.height = nextHeight;
        next.pixels.resize(static_cast<std::size_t>(nextBytes));

        for (std::uint32_t y = 0; y < nextHeight; ++y) {
            const double top = static_cast<double>(y) * height / nextHeight;
            const double bottom = static_cast<double>(y + 1U) * height / nextHeight;
            const std::uint32_t firstY = static_cast<std::uint32_t>(std::floor(top));
            const std::uint32_t endY = std::min(
                static_cast<std::uint32_t>(std::ceil(bottom)), height);

            for (std::uint32_t x = 0; x < nextWidth; ++x) {
                const double left = static_cast<double>(x) * width / nextWidth;
                const double right = static_cast<double>(x + 1U) * width / nextWidth;
                const std::uint32_t firstX = static_cast<std::uint32_t>(std::floor(left));
                const std::uint32_t endX = std::min(
                    static_cast<std::uint32_t>(std::ceil(right)), width);

                double sumR = 0.0, sumG = 0.0, sumB = 0.0;
                double sumAlpha = 0.0, sumNormalX = 0.0;
                double sumNormalY = 0.0, sumNormalZ = 0.0, totalWeight = 0.0;

                for (std::uint32_t sourceY = firstY; sourceY < endY; ++sourceY) {
                    const double weightY = std::max(
                        0.0, std::min(bottom, static_cast<double>(sourceY + 1U)) -
                                 std::max(top, static_cast<double>(sourceY)));
                    if (weightY <= 0.0) continue;

                    for (std::uint32_t sourceX = firstX; sourceX < endX; ++sourceX) {
                        const double weightX = std::max(
                            0.0, std::min(right, static_cast<double>(sourceX + 1U)) -
                                     std::max(left, static_cast<double>(sourceX)));
                        const double weight = weightX * weightY;
                        if (weight <= 0.0) continue;

                        const std::size_t index =
                            (static_cast<std::size_t>(sourceY) * width + sourceX) * 4U;
                        const double red = static_cast<double>(previous.pixels[index]) / 255.0;
                        const double green = static_cast<double>(previous.pixels[index + 1U]) / 255.0;
                        const double blue = static_cast<double>(previous.pixels[index + 2U]) / 255.0;
                        const double alpha = static_cast<double>(previous.pixels[index + 3U]) / 255.0;

                        if (normalMap) {
                            sumNormalX += (red * 2.0 - 1.0) * weight;
                            sumNormalY += (green * 2.0 - 1.0) * weight;
                            sumNormalZ += (blue * 2.0 - 1.0) * weight;
                        } else if (sourceIsSrgb) {
                            sumR += srgbToLinear(red) * alpha * weight;
                            sumG += srgbToLinear(green) * alpha * weight;
                            sumB += srgbToLinear(blue) * alpha * weight;
                        } else {
                            sumR += red * weight;
                            sumG += green * weight;
                            sumB += blue * weight;
                        }
                        sumAlpha += alpha * weight;
                        totalWeight += weight;
                    }
                }

                if (totalWeight <= 0.0) {
                    output.clear();
                    return false;
                }

                const double alpha = sumAlpha / totalWeight;
                double red = 0.0, green = 0.0, blue = 0.0;
                if (normalMap) {
                    double nx = sumNormalX / totalWeight;
                    double ny = sumNormalY / totalWeight;
                    double nz = sumNormalZ / totalWeight;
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
                    if (sumAlpha > 1.0e-8) {
                        red = linearToSrgb(sumR / sumAlpha);
                        green = linearToSrgb(sumG / sumAlpha);
                        blue = linearToSrgb(sumB / sumAlpha);
                    }
                } else {
                    red = sumR / totalWeight;
                    green = sumG / totalWeight;
                    blue = sumB / totalWeight;
                }

                const std::size_t destinationIndex =
                    (static_cast<std::size_t>(y) * nextWidth + x) * 4U;
                next.pixels[destinationIndex] = toByte(red);
                next.pixels[destinationIndex + 1U] = toByte(green);
                next.pixels[destinationIndex + 2U] = toByte(blue);
                next.pixels[destinationIndex + 3U] = toByte(alpha);
            }
        }

        output.push_back(std::move(next));
        width = nextWidth;
        height = nextHeight;
    }
    return true;
}

} // namespace yw::renderer::detail
