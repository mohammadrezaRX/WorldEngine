#include "EnvironmentLighting3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

namespace {
constexpr double Pi = 3.1415926535897932384626433832795;
constexpr std::uint32_t PrefilterSamples = 128U;

struct DVec3 final {
    double x = 0.0, y = 0.0, z = 0.0;
};

DVec3 normalize(DVec3 v) noexcept {
    const double length = std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
    if (length <= 1.0e-12) return {0.0, 1.0, 0.0};
    return {v.x/length, v.y/length, v.z/length};
}
DVec3 cross(DVec3 a, DVec3 b) noexcept {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
double dot(DVec3 a, DVec3 b) noexcept { return a.x*b.x+a.y*b.y+a.z*b.z; }

DVec3 directionFromUv(double u, double v) noexcept {
    const double phi = (u - 0.5) * 2.0 * Pi;
    const double theta = std::clamp(v, 0.0, 1.0) * Pi;
    const double sine = std::sin(theta);
    return {sine * std::cos(phi), std::cos(theta), sine * std::sin(phi)};
}

double radicalInverse(std::uint32_t bits) noexcept {
    bits = (bits << 16U) | (bits >> 16U);
    bits = ((bits & 0x55555555U) << 1U) | ((bits & 0xAAAAAAAAU) >> 1U);
    bits = ((bits & 0x33333333U) << 2U) | ((bits & 0xCCCCCCCCU) >> 2U);
    bits = ((bits & 0x0F0F0F0FU) << 4U) | ((bits & 0xF0F0F0F0U) >> 4U);
    bits = ((bits & 0x00FF00FFU) << 8U) | ((bits & 0xFF00FF00U) >> 8U);
    return static_cast<double>(bits) * 2.3283064365386963e-10;
}

DVec3 importanceSampleGGX(
    double xiX, double xiY, double roughness, DVec3 normal) noexcept {
    const double alpha = roughness * roughness;
    const double alphaSquared = alpha * alpha;
    const double phi = 2.0 * Pi * xiX;
    const double cosineTheta = std::sqrt(
        (1.0 - xiY) / std::max(1.0 + (alphaSquared - 1.0) * xiY, 1.0e-12));
    const double sineTheta = std::sqrt(std::max(0.0, 1.0-cosineTheta*cosineTheta));
    const DVec3 halfTangent{
        std::cos(phi) * sineTheta,
        std::sin(phi) * sineTheta,
        cosineTheta
    };
    const DVec3 up = std::abs(normal.y) < 0.999
        ? DVec3{0.0, 1.0, 0.0} : DVec3{1.0, 0.0, 0.0};
    const DVec3 tangent = normalize(cross(up, normal));
    const DVec3 bitangent = cross(normal, tangent);
    return normalize({
        tangent.x * halfTangent.x + bitangent.x * halfTangent.y + normal.x * halfTangent.z,
        tangent.y * halfTangent.x + bitangent.y * halfTangent.y + normal.y * halfTangent.z,
        tangent.z * halfTangent.x + bitangent.z * halfTangent.y + normal.z * halfTangent.z
    });
}

void sampleEquirectangular(
    const float* pixels, std::uint32_t width, std::uint32_t height,
    DVec3 direction, double output[3]) noexcept {
    direction = normalize(direction);
    const double u = std::atan2(direction.z, direction.x) / (2.0 * Pi) + 0.5;
    const double v = std::acos(std::clamp(direction.y, -1.0, 1.0)) / Pi;
    const double fx = u * width - 0.5;
    const double fy = v * height - 0.5;
    const auto floorX = static_cast<std::int64_t>(std::floor(fx));
    const auto floorY = static_cast<std::int64_t>(std::floor(fy));
    const double tx = fx - std::floor(fx);
    const double ty = fy - std::floor(fy);
    const auto wrapX = [width](std::int64_t x) {
        const std::int64_t mod = x % static_cast<std::int64_t>(width);
        return static_cast<std::uint32_t>(
            mod < 0 ? mod + static_cast<std::int64_t>(width) : mod);
    };
    const auto clampY = [height](std::int64_t y) {
        return static_cast<std::uint32_t>(std::clamp<std::int64_t>(
            y, 0, static_cast<std::int64_t>(height) - 1));
    };
    const std::uint32_t x0=wrapX(floorX), x1=wrapX(floorX+1);
    const std::uint32_t y0=clampY(floorY), y1=clampY(floorY+1);
    const auto read = [&](std::uint32_t x, std::uint32_t y, int c) {
        const std::size_t index =
            (static_cast<std::size_t>(y) * width + x) * 4U +
            static_cast<std::size_t>(c);
        return static_cast<double>(pixels[index]);
    };
    for (int c=0;c<3;++c) {
        const double a = read(x0,y0,c)*(1.0-tx)+read(x1,y0,c)*tx;
        const double b = read(x0,y1,c)*(1.0-tx)+read(x1,y1,c)*tx;
        output[c] = a*(1.0-ty)+b*ty;
    }
}

void projectDiffuseSH(
    const float* pixels, std::uint32_t width, std::uint32_t height,
    std::array<std::array<float,3>,9>& result) {
    std::array<std::array<double,3>,9> coefficients{};
    const double deltaPhi = 2.0 * Pi / static_cast<double>(width);
    for (std::uint32_t y=0;y<height;++y) {
        const double theta0 = Pi * static_cast<double>(y) / height;
        const double theta1 = Pi * static_cast<double>(y+1U) / height;
        const double solidAngle = deltaPhi * (std::cos(theta0)-std::cos(theta1));
        const double v = (static_cast<double>(y)+0.5)/height;
        for (std::uint32_t x=0;x<width;++x) {
            const double u=(static_cast<double>(x)+0.5)/width;
            const DVec3 d=directionFromUv(u,v);
            const std::size_t base=(static_cast<std::size_t>(y)*width+x)*4U;
            const double color[3]={
                std::max(0.0,static_cast<double>(pixels[base])),
                std::max(0.0,static_cast<double>(pixels[base+1U])),
                std::max(0.0,static_cast<double>(pixels[base+2U]))
            };
            const double basis[9]={
                0.282095,
                0.488603*d.y,
                0.488603*d.z,
                0.488603*d.x,
                1.092548*d.x*d.y,
                1.092548*d.y*d.z,
                0.315392*(3.0*d.z*d.z-1.0),
                1.092548*d.x*d.z,
                0.546274*(d.x*d.x-d.y*d.y)
            };
            for(std::size_t coefficient=0;coefficient<9;++coefficient)
                for(std::size_t channel=0;channel<3;++channel)
                    coefficients[coefficient][channel]+=
                        color[channel]*basis[coefficient]*solidAngle;
        }
    }
    const double convolution[9]={
        Pi, 2.0*Pi/3.0, 2.0*Pi/3.0, 2.0*Pi/3.0,
        Pi/4.0, Pi/4.0, Pi/4.0, Pi/4.0, Pi/4.0
    };
    for(std::size_t coefficient=0;coefficient<9;++coefficient)
        for(std::size_t channel=0;channel<3;++channel)
            result[coefficient][channel]=static_cast<float>(
                coefficients[coefficient][channel]*convolution[coefficient]);
}
} // namespace

namespace yw::renderer::detail {

bool buildEnvironmentLighting3D(
    const float* rgba, std::uint32_t width, std::uint32_t height,
    EnvironmentLightingData3D& output) {
    output = {};
    try {
    if (rgba == nullptr || width == 0 || height == 0) return false;
    if (static_cast<std::uint64_t>(width) >
        std::numeric_limits<std::uint64_t>::max() / 4ULL / height) return false;
    const std::uint64_t pixelCount=static_cast<std::uint64_t>(width)*height;
    // The source is RGBA32F: validate both component count and byte size.
    if (pixelCount > std::numeric_limits<std::size_t>::max() /
                         (4U * sizeof(float))) return false;
    const std::size_t floatCount=static_cast<std::size_t>(pixelCount*4ULL);
    for(std::size_t i=0;i<floatCount;++i)
        if(!std::isfinite(rgba[i])) return false;

    EnvironmentMipLevel3D base;
    base.width=width;
    base.height=height;
    base.rgba.assign(rgba,rgba+floatCount);
    output.specularMips.push_back(std::move(base));
    projectDiffuseSH(rgba,width,height,output.diffuseIrradianceSH);

    std::uint32_t mipWidth=width,mipHeight=height;
    while(mipWidth>1U||mipHeight>1U) {
        const std::uint32_t nextWidth=std::max(1U,mipWidth/2U);
        const std::uint32_t nextHeight=std::max(1U,mipHeight/2U);
        const std::uint64_t nextPixels=
            static_cast<std::uint64_t>(nextWidth)*nextHeight;
        if(nextPixels>std::numeric_limits<std::size_t>::max() /
                              (4U * sizeof(float))) {
            output={};
            return false;
        }
        EnvironmentMipLevel3D mip;
        mip.width=nextWidth;
        mip.height=nextHeight;
        mip.rgba.resize(static_cast<std::size_t>(nextPixels*4ULL));
        const double roughness=static_cast<double>(output.specularMips.size())/
            static_cast<double>(
                static_cast<std::uint32_t>(std::floor(std::log2(
                    static_cast<double>(std::max(width,height)))))+1U-1U);
        for(std::uint32_t y=0;y<nextHeight;++y) {
            const double v=(static_cast<double>(y)+0.5)/nextHeight;
            for(std::uint32_t x=0;x<nextWidth;++x) {
                const double u=(static_cast<double>(x)+0.5)/nextWidth;
                const DVec3 normal=directionFromUv(u,v);
                const DVec3 view=normal;
                double accumulated[3]{};
                double totalWeight=0.0;
                for(std::uint32_t sample=0;sample<PrefilterSamples;++sample) {
                    const double xiX=static_cast<double>(sample)/PrefilterSamples;
                    const double xiY=radicalInverse(sample);
                    const DVec3 halfVector=importanceSampleGGX(
                        xiX,xiY,roughness,normal);
                    const DVec3 light=normalize({
                        2.0*dot(view,halfVector)*halfVector.x-view.x,
                        2.0*dot(view,halfVector)*halfVector.y-view.y,
                        2.0*dot(view,halfVector)*halfVector.z-view.z
                    });
                    const double normalDotLight=std::max(dot(normal,light),0.0);
                    if(normalDotLight<=0.0) continue;
                    double sampleColor[3]{};
                    sampleEquirectangular(rgba,width,height,light,sampleColor);
                    for(std::size_t channel=0;channel<3;++channel)
                        accumulated[channel]+=sampleColor[channel]*normalDotLight;
                    totalWeight+=normalDotLight;
                }
                const std::size_t target=
                    (static_cast<std::size_t>(y)*nextWidth+x)*4U;
                for(std::size_t channel=0;channel<3;++channel)
                    mip.rgba[target+channel]=static_cast<float>(
                        totalWeight>1.0e-12?accumulated[channel]/totalWeight:0.0);
                mip.rgba[target+3U]=1.0f;
            }
        }
        output.specularMips.push_back(std::move(mip));
        mipWidth=nextWidth;
        mipHeight=nextHeight;
    }
    return true;
    } catch (...) {
        output = {};
        return false;
    }
}

} // namespace yw::renderer::detail
