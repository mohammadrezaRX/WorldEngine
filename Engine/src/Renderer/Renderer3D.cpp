#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/Renderer/ModelLoader3D.hpp"
#include "TextureMipmaps3D.hpp"
#include "EnvironmentLighting3D.hpp"
#include "YourWorld/Renderer/MeshDisplacement3D.hpp"

#include "Simulation/stb_image.h"

#include <webp/decode.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_gpu.h>

#include <algorithm>
#include <array>
#include <bit>
#include <utility>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <fstream>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef YW_SHADER_DIR
#define YW_SHADER_DIR "Shaders"
#endif

namespace yw::renderer {
namespace {

struct GpuSubmesh final {
    Uint32 firstVertex = 0;
    Uint32 vertexCount = 0;
    Uint32 materialIndex = 0;
    std::string name;
    std::string materialName;
};

struct GpuMesh final {
    SDL_GPUBuffer* vertexBuffer = nullptr;
    Uint32 vertexCount = 0;
    Vec3 localBoundsCenter{};
    float localBoundsRadius = 0.0f;
    std::vector<GpuSubmesh> submeshes;
    std::vector<Material3D> materials;
};

struct alignas(16) VertexUniforms final {
    float model[16]{};
    float viewProjection[16]{};
    float lightViewProjection[16]{};
};

struct alignas(16) ShadowVertexUniforms final {
    float model[16]{};
    float lightViewProjection[16]{};
};

struct alignas(16) ShadowFragmentUniforms final {
    float alphaParameters[4]{}; // mask enabled, alpha cutoff, base alpha, reserved
    float uvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float uvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
};

struct alignas(16) GpuLocalLight final {
    float positionRange[4]{};
    float colorIntensity[4]{};
    float directionType[4]{};
    float coneCosines[4]{};
};

struct GpuEnvironmentMap3D final {
    SDL_GPUTexture* texture = nullptr;
    Uint32 maxMipLevel = 0;
    std::array<std::array<float, 3>, 9> diffuseIrradianceSH{};
};

struct alignas(16) GpuReflectionProbeUniform final {
    float positionIntensity[4]{};
    float extentsBlend[4]{};
    float parameters[4]{};
    float diffuseIrradianceSH[9][4]{};
};

struct GpuReflectionProbe3D final {
    ReflectionProbeHandle3D handle = 0;
    GpuEnvironmentMap3D environment{};
    Vec3 center{};
    Vec3 extents{1.0f, 1.0f, 1.0f};
    float blendDistance = 0.0f;
    float intensity = 1.0f;
};

struct alignas(16) FragmentUniforms final {
    float baseColor[4]{};
    float cameraPosition[4]{};
    float lightDirection[4]{};
    float materialParameters[4]{};
    float emissive[4]{};
    float materialOptions[4]{};
    float opticalProperties[4]{}; // transmission, IOR
    float textureOptions[4]{}; // x: roughness map, y: height map
    float heightParameters[4]{}; // x: parallax depth scale
    float environmentParameters[4]{}; // intensity, specular max LOD, active, probe count
    float shadowParameters[4]{}; // active, depth bias, inverse map resolution, reserved
    float diffuseIrradianceSH[9][4]{};
    GpuReflectionProbeUniform reflectionProbes[MaxReflectionProbes3D]{};
    float baseColorUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float baseColorUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float normalUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float normalUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float metallicRoughnessUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float metallicRoughnessUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float occlusionUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float occlusionUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float emissiveUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float emissiveUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float roughnessUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float roughnessUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float heightUvScaleOffset[4]{1.0f, 1.0f, 0.0f, 0.0f};
    float heightUvRotation[4]{0.0f, 1.0f, 0.0f, 0.0f};
    float lightCounts[4]{};
    GpuLocalLight localLights[MaxLocalLights3D]{};
};

struct PendingMaterialDraw final {
    MeshHandle mesh = 0;
    Transform3D transform{};
    Material3D material{};
    Uint32 firstVertex = 0;
    Uint32 vertexCount = 0;
    float distanceSquared = 0.0f;
};

struct alignas(16) SandGpuInstance final {
    float position[4]{};
    float scaleTiling[4]{};
    float tint[4]{};
};

struct DustQuadVertex final {
    float corner[2]{};
    float uv[2]{};
};

struct alignas(16) DustGpuInstance final {
    float centerSize[4]{};
    float tintAlpha[4]{};
    float rotation[4]{};
};

struct alignas(16) DustVertexUniforms final {
    float viewProjection[16]{};
    float cameraRight[4]{};
    float cameraUp[4]{};
};

struct alignas(16) SandVertexUniforms final {
    float viewProjection[16]{};
};

struct alignas(16) SandFragmentUniforms final {
    float cameraPosition[4]{};
    float lightDirection[4]{};
    float lighting[4]{};
};

struct alignas(16) SkyUniforms final {
    float cameraPosition[4]{};
    float cameraForward[4]{};
    float cameraRight[4]{};
    float cameraUp[4]{};
    float sunDirection[4]{};
    float cameraParameters[4]{};
};

constexpr Vec3 kSunDirection{0.12f, 0.22f, -0.968f};

[[nodiscard]] std::vector<std::uint8_t> readBinaryFile(const std::string& path) {
    std::string resolvedPath = path;
#if !defined(__ANDROID__)
    const bool absolutePath = !path.empty() &&
        (path.front() == '/' || path.front() == '\\' ||
         (path.size() >= 3U && path[1] == ':'));
    if (!absolutePath) {
        const char* basePath = SDL_GetBasePath();
        if (basePath != nullptr) {
            resolvedPath = basePath;
            if (!resolvedPath.empty() && resolvedPath.back() != '/' &&
                resolvedPath.back() != '\\') {
                resolvedPath.push_back('/');
            }
            resolvedPath += path;
        }
    }
#endif
    std::size_t size = 0;
    void* fileData = SDL_LoadFile(resolvedPath.c_str(), &size);
    if (fileData == nullptr || size == 0) {
        if (fileData != nullptr) SDL_free(fileData);
        return {};
    }

    const auto* begin = static_cast<const std::uint8_t*>(fileData);
    std::vector<std::uint8_t> bytes(begin, begin + size);
    SDL_free(fileData);
    return bytes;
}

[[nodiscard]] SDL_GPUShader* createShader(
    SDL_GPUDevice* device,
    const std::vector<std::uint8_t>& code,
    SDL_GPUShaderStage stage,
    const char* name,
    Uint32 samplers = 0) {
    if (code.empty()) return nullptr;

    SDL_GPUShaderCreateInfo info{};
    info.code_size = code.size();
    info.code = code.data();
    info.entrypoint = "main";
    info.format = SDL_GPU_SHADERFORMAT_SPIRV;
    info.stage = stage;
    info.num_samplers = samplers;
    info.num_uniform_buffers = 1;

    SDL_GPUShader* shader = SDL_CreateGPUShader(device, &info);
    if (shader == nullptr) {
        std::cerr << "[Renderer3D] Could not create " << name
                  << " SPIR-V shader: " << SDL_GetError() << '\n';
    }
    return shader;
}

[[nodiscard]] bool uploadBuffer(
    SDL_GPUDevice* device,
    SDL_GPUBuffer* destination,
    const void* data,
    Uint32 byteCount) {
    if (device == nullptr || destination == nullptr || data == nullptr || byteCount == 0) {
        return false;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = byteCount;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(device, &transferInfo);
    if (transfer == nullptr) {
        std::cerr << "[Renderer3D] uploadBuffer transfer allocation failed ("
                  << byteCount << " bytes): " << SDL_GetError() << std::endl;
        return false;
    }

    void* mapped = SDL_MapGPUTransferBuffer(device, transfer, false);
    if (mapped == nullptr) {
        std::cerr << "[Renderer3D] uploadBuffer transfer mapping failed ("
                  << byteCount << " bytes): " << SDL_GetError() << std::endl;
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        return false;
    }
    std::memcpy(mapped, data, byteCount);
    SDL_UnmapGPUTransferBuffer(device, transfer);

    SDL_GPUCommandBuffer* command = SDL_AcquireGPUCommandBuffer(device);
    if (command == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        return false;
    }

    SDL_GPUCopyPass* copyPass = SDL_BeginGPUCopyPass(command);
    if (copyPass == nullptr) {
        SDL_CancelGPUCommandBuffer(command);
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        return false;
    }

    SDL_GPUTransferBufferLocation source{};
    source.transfer_buffer = transfer;
    source.offset = 0;

    SDL_GPUBufferRegion target{};
    target.buffer = destination;
    target.offset = 0;
    target.size = byteCount;

    SDL_UploadToGPUBuffer(copyPass, &source, &target, false);
    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(device, transfer);
    return submitted;
}

[[nodiscard]] SDL_GPUShader* createSandShader(
    SDL_GPUDevice* device, const std::vector<std::uint8_t>& code,
    SDL_GPUShaderStage stage, Uint32 samplers, const char* name) {
    if (code.empty()) return nullptr;
    SDL_GPUShaderCreateInfo info{};
    info.code_size = code.size();
    info.code = code.data();
    info.entrypoint = "main";
    info.format = SDL_GPU_SHADERFORMAT_SPIRV;
    info.stage = stage;
    info.num_samplers = samplers;
    info.num_uniform_buffers = 1;
    SDL_GPUShader* shader = SDL_CreateGPUShader(device, &info);
    if (shader == nullptr) {
        std::cerr << "[SandRenderer] Could not create " << name
                  << " shader: " << SDL_GetError() << '\n';
    }
    return shader;
}

[[nodiscard]] SDL_GPUTexture* loadBmpTexture(
    SDL_GPUDevice* device, const std::string& path) {
    SDL_Surface* sourceSurface = SDL_LoadBMP(path.c_str());
    if (sourceSurface == nullptr) {
        std::cerr << "[SandRenderer] Could not load texture " << path
                  << ": " << SDL_GetError() << '\n';
        return nullptr;
    }
    SDL_Surface* rgba = SDL_ConvertSurface(sourceSurface, SDL_PIXELFORMAT_RGBA32);
    SDL_DestroySurface(sourceSurface);
    if (rgba == nullptr || rgba->w <= 0 || rgba->h <= 0) {
        if (rgba != nullptr) SDL_DestroySurface(rgba);
        std::cerr << "[SandRenderer] Could not convert texture: " << path << '\n';
        return nullptr;
    }

    const Uint32 width = static_cast<Uint32>(rgba->w);
    const Uint32 height = static_cast<Uint32>(rgba->h);
    const std::size_t byteCount = static_cast<std::size_t>(width) * height * 4U;
    if (byteCount > std::numeric_limits<Uint32>::max()) {
        SDL_DestroySurface(rgba);
        return nullptr;
    }

    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER | SDL_GPU_TEXTUREUSAGE_COLOR_TARGET;
    textureInfo.width = width;
    textureInfo.height = height;
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = static_cast<Uint32>(
        std::floor(std::log2(static_cast<float>(std::max(width, height))))) + 1U;
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    SDL_GPUTexture* texture = SDL_CreateGPUTexture(device, &textureInfo);
    if (texture == nullptr) {
        SDL_DestroySurface(rgba);
        std::cerr << "[SandRenderer] GPU texture allocation failed: " << SDL_GetError() << '\n';
        return nullptr;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = static_cast<Uint32>(byteCount);
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(device, &transferInfo);
    if (transfer == nullptr) {
        SDL_ReleaseGPUTexture(device, texture);
        SDL_DestroySurface(rgba);
        return nullptr;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(device, transfer, false));
    if (mapped == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        SDL_DestroySurface(rgba);
        return nullptr;
    }
    const auto* pixels = static_cast<const std::uint8_t*>(rgba->pixels);
    const std::size_t rowBytes = static_cast<std::size_t>(width) * 4U;
    for (Uint32 y = 0; y < height; ++y) {
        std::memcpy(mapped + static_cast<std::size_t>(y) * rowBytes,
            pixels + static_cast<std::size_t>(y) * static_cast<std::size_t>(rgba->pitch),
            rowBytes);
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);
    SDL_DestroySurface(rgba);

    SDL_GPUCommandBuffer* command = SDL_AcquireGPUCommandBuffer(device);
    if (command == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }
    SDL_GPUCopyPass* copyPass = SDL_BeginGPUCopyPass(command);
    if (copyPass == nullptr) {
        SDL_CancelGPUCommandBuffer(command);
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }
    SDL_GPUTextureTransferInfo source{};
    source.transfer_buffer = transfer;
    source.offset = 0;
    source.pixels_per_row = width;
    source.rows_per_layer = height;
    SDL_GPUTextureRegion destination{};
    destination.texture = texture;
    destination.mip_level = 0;
    destination.layer = 0;
    destination.x = destination.y = destination.z = 0;
    destination.w = width;
    destination.h = height;
    destination.d = 1;
    SDL_UploadToGPUTexture(copyPass, &source, &destination, false);
    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(device, transfer);
    if (!submitted) {
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }
    if (textureInfo.num_levels > 1) {
        SDL_GPUCommandBuffer* mipCommand = SDL_AcquireGPUCommandBuffer(device);
        if (mipCommand == nullptr) {
            SDL_ReleaseGPUTexture(device, texture);
            return nullptr;
        }
        SDL_GenerateMipmapsForGPUTexture(mipCommand, texture);
        if (!SDL_SubmitGPUCommandBuffer(mipCommand)) {
            SDL_ReleaseGPUTexture(device, texture);
            return nullptr;
        }
    }
    return texture;
}

[[nodiscard]] SDL_GPUTexture* uploadMaterialPixels(
    SDL_GPUDevice* device, const std::uint8_t* pixels,
    Uint32 width, Uint32 height, bool srgb, bool normalMap = false,
    bool* retryableAllocationFailure = nullptr);

[[nodiscard]] SDL_GPUTexture* loadJpegTexture(
    SDL_GPUDevice* device, const std::string& path, bool srgb, bool normalMap) {
    if (device == nullptr || path.empty()) return nullptr;

    // SDL_LoadFile uses the same desktop/Android virtual asset path as the
    // material and glTF loaders. Do not bypass Android's packaged asset IO.
    std::size_t encodedSize = 0;
    void* encoded = SDL_LoadFile(path.c_str(), &encodedSize);
    if (encoded == nullptr || encodedSize == 0) {
        if (encoded != nullptr) SDL_free(encoded);
        std::cerr << "[SandRenderer] Could not read source PBR image "
                  << path << ": " << SDL_GetError() << '\n';
        return nullptr;
    }

    int width = 0;
    int height = 0;
    int channels = 0;
    unsigned char* decoded = nullptr;
    void (*freeDecoded)(void*) = stbi_image_free;
    if (encodedSize <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        decoded = stbi_load_from_memory(
            static_cast<const stbi_uc*>(encoded), static_cast<int>(encodedSize),
            &width, &height, &channels, 4);
    }
    if (decoded == nullptr) {
        decoded = WebPDecodeRGBA(
            static_cast<const std::uint8_t*>(encoded), encodedSize, &width, &height);
        if (decoded != nullptr) freeDecoded = WebPFree;
    }
    SDL_free(encoded);

    if (decoded == nullptr || width <= 0 || height <= 0) {
        if (decoded != nullptr) freeDecoded(decoded);
        const char* reason = stbi_failure_reason();
        std::cerr << "[SandRenderer] Could not decode source PBR image "
                  << path << ": "
                  << (reason != nullptr ? reason : "unknown decoder error") << '\n';
        return nullptr;
    }

    // Retain every authored texel. The shared material upload path creates
    // semantic mip levels for color, tangent-space normal and linear data maps.
    SDL_GPUTexture* texture = uploadMaterialPixels(
        device, decoded, static_cast<Uint32>(width), static_cast<Uint32>(height),
        srgb, normalMap);
    freeDecoded(decoded);
    return texture;
}

[[nodiscard]] SDL_GPUTexture* uploadMaterialPixels(
    SDL_GPUDevice* device, const std::uint8_t* pixels,
    Uint32 width, Uint32 height, bool srgb, bool normalMap,
    bool* retryableAllocationFailure) {
    if (retryableAllocationFailure != nullptr) *retryableAllocationFailure = false;
    if (device == nullptr || pixels == nullptr || width == 0 || height == 0) return nullptr;

    std::vector<detail::Rgba8MipLevel3D> mipLevels;
    if (!detail::buildRgba8MipChain(pixels, width, height, srgb, normalMap, mipLevels) ||
        mipLevels.empty()) {
        std::cerr << "[Renderer3D] Could not build a valid material mip chain.\n";
        return nullptr;
    }

    std::uint64_t totalBytes64 = 0;
    for (const auto& level : mipLevels) {
        const std::uint64_t levelBytes = static_cast<std::uint64_t>(level.pixels.size());
        if (levelBytes > std::numeric_limits<Uint32>::max() - totalBytes64) {
            if (retryableAllocationFailure != nullptr)
                *retryableAllocationFailure = true;
            return nullptr;
        }
        totalBytes64 += levelBytes;
    }
    const Uint32 totalBytes = static_cast<Uint32>(totalBytes64);

    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = srgb ? SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM_SRGB
                              : SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER;
    textureInfo.width = width;
    textureInfo.height = height;
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = static_cast<Uint32>(mipLevels.size());
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    if (!SDL_GPUTextureSupportsFormat(
            device, textureInfo.format, SDL_GPU_TEXTURETYPE_2D,
            SDL_GPU_TEXTUREUSAGE_SAMPLER)) {
        std::cerr << "[Renderer3D] GPU does not support sampling the requested material format.\n";
        return nullptr;
    }

    SDL_GPUTexture* texture = SDL_CreateGPUTexture(device, &textureInfo);
    if (texture == nullptr) {
        if (retryableAllocationFailure != nullptr)
            *retryableAllocationFailure = true;
        return nullptr;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = totalBytes;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(device, &transferInfo);
    if (transfer == nullptr) {
        if (retryableAllocationFailure != nullptr)
            *retryableAllocationFailure = true;
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }

    void* mapped = SDL_MapGPUTransferBuffer(device, transfer, false);
    if (mapped == nullptr) {
        if (retryableAllocationFailure != nullptr)
            *retryableAllocationFailure = true;
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }

    std::vector<Uint32> levelOffsets;
    levelOffsets.reserve(mipLevels.size());
    Uint32 offset = 0;
    for (const auto& level : mipLevels) {
        levelOffsets.push_back(offset);
        std::memcpy(static_cast<std::uint8_t*>(mapped) + offset,
                    level.pixels.data(), level.pixels.size());
        offset += static_cast<Uint32>(level.pixels.size());
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);

    SDL_GPUCommandBuffer* command = SDL_AcquireGPUCommandBuffer(device);
    if (command == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }
    SDL_GPUCopyPass* copyPass = SDL_BeginGPUCopyPass(command);
    if (copyPass == nullptr) {
        SDL_CancelGPUCommandBuffer(command);
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }

    for (std::size_t levelIndex = 0; levelIndex < mipLevels.size(); ++levelIndex) {
        const auto& level = mipLevels[levelIndex];
        SDL_GPUTextureTransferInfo source{};
        source.transfer_buffer = transfer;
        source.offset = levelOffsets[levelIndex];
        source.pixels_per_row = level.width;
        source.rows_per_layer = level.height;

        SDL_GPUTextureRegion destination{};
        destination.texture = texture;
        destination.mip_level = static_cast<Uint32>(levelIndex);
        destination.layer = 0;
        destination.x = destination.y = destination.z = 0;
        destination.w = level.width;
        destination.h = level.height;
        destination.d = 1;
        SDL_UploadToGPUTexture(copyPass, &source, &destination, false);
    }

    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(device, transfer);
    if (!submitted) {
        SDL_ReleaseGPUTexture(device, texture);
        return nullptr;
    }
    return texture;
}

[[nodiscard]] std::uint16_t floatToHalf(float value) noexcept {
    const std::uint32_t bits = std::bit_cast<std::uint32_t>(value);
    const std::uint32_t sign = (bits >> 16U) & 0x8000U;
    const std::uint32_t exponent = (bits >> 23U) & 0xffU;
    std::uint32_t mantissa = bits & 0x7fffffU;
    if (exponent == 0xffU) return static_cast<std::uint16_t>(sign | 0x7bffU);
    int halfExponent = static_cast<int>(exponent) - 112;
    if (halfExponent >= 31) return static_cast<std::uint16_t>(sign | 0x7bffU);
    if (halfExponent <= 0) {
        if (halfExponent < -10) return static_cast<std::uint16_t>(sign);
        mantissa |= 0x800000U;
        const unsigned int shift = static_cast<unsigned int>(1 - halfExponent);
        const std::uint32_t rounded = (mantissa >> shift) + 0x1000U;
        return static_cast<std::uint16_t>(sign | (rounded >> 13U));
    }
    mantissa += 0x1000U;
    if ((mantissa & 0x800000U) != 0U) {
        mantissa = 0U;
        ++halfExponent;
        if (halfExponent >= 31) return static_cast<std::uint16_t>(sign | 0x7bffU);
    }
    return static_cast<std::uint16_t>(
        sign | (static_cast<std::uint32_t>(halfExponent) << 10U) | (mantissa >> 13U));
}

[[nodiscard]] bool createGpuEnvironmentMapFromPixels(
    SDL_GPUDevice* device, const float* rgbaPixels,
    std::uint32_t width, std::uint32_t height,
    GpuEnvironmentMap3D& output, std::string* error) {
    output = {};
    if (device == nullptr || rgbaPixels == nullptr || width == 0 || height == 0) {
        if (error != nullptr) *error = "Environment pixel data or GPU device is invalid.";
        return false;
    }
    detail::EnvironmentLightingData3D lighting;
    const bool built = detail::buildEnvironmentLighting3D(
        rgbaPixels, static_cast<std::uint32_t>(width),
        static_cast<std::uint32_t>(height), lighting);
    if (!built || lighting.specularMips.empty()) {
        if (error != nullptr) *error = "Could not prefilter the supplied environment pixel data.";
        return false;
    }

    std::uint64_t totalBytes64 = 0;
    std::vector<Uint32> levelOffsets;
    try {
        levelOffsets.reserve(lighting.specularMips.size());
        for (const auto& level : lighting.specularMips) {
            if (level.width == 0U || level.height == 0U ||
                static_cast<std::uint64_t>(level.width) >
                    std::numeric_limits<std::uint64_t>::max() / 8ULL / level.height) {
                if (error != nullptr) *error = "Environment mip dimensions are invalid or overflow.";
                return false;
            }
            const std::uint64_t levelBytes =
                static_cast<std::uint64_t>(level.width) * level.height * 8ULL;
            if (levelBytes > std::numeric_limits<Uint32>::max() - totalBytes64) {
                if (error != nullptr) *error = "Environment image exceeds SDL transfer-buffer capacity.";
                return false;
            }
            levelOffsets.push_back(static_cast<Uint32>(totalBytes64));
            totalBytes64 += levelBytes;
        }
    } catch (...) {
        if (error != nullptr) *error = "Could not allocate environment mip upload metadata.";
        return false;
    }
    if (totalBytes64 == 0U) return false;
    const Uint32 totalBytes = static_cast<Uint32>(totalBytes64);

    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER;
    textureInfo.width = static_cast<Uint32>(width);
    textureInfo.height = static_cast<Uint32>(height);
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = static_cast<Uint32>(lighting.specularMips.size());
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    if (!SDL_GPUTextureSupportsFormat(
            device, textureInfo.format, SDL_GPU_TEXTURETYPE_2D,
            SDL_GPU_TEXTUREUSAGE_SAMPLER)) {
        if (error != nullptr) *error = "GPU does not support sampling RGBA16F environment maps.";
        return false;
    }
    SDL_GPUTexture* texture = SDL_CreateGPUTexture(device, &textureInfo);
    if (texture == nullptr) {
        if (error != nullptr) *error = "GPU environment texture allocation failed: " +
                                      std::string(SDL_GetError());
        return false;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = totalBytes;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(device, &transferInfo);
    if (transfer == nullptr) {
        SDL_ReleaseGPUTexture(device, texture);
        if (error != nullptr) *error = "Environment transfer-buffer allocation failed: " +
                                      std::string(SDL_GetError());
        return false;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(device, transfer, false));
    if (mapped == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        if (error != nullptr) *error = "Environment transfer-buffer mapping failed: " +
                                      std::string(SDL_GetError());
        return false;
    }

    for (std::size_t levelIndex = 0;
         levelIndex < lighting.specularMips.size(); ++levelIndex) {
        const auto& level = lighting.specularMips[levelIndex];
        const Uint32 offset = levelOffsets[levelIndex];
        const std::size_t expectedFloatCount =
            static_cast<std::size_t>(level.width) * level.height * 4U;
        if (level.rgba.size() != expectedFloatCount) {
            SDL_UnmapGPUTransferBuffer(device, transfer);
            SDL_ReleaseGPUTransferBuffer(device, transfer);
            SDL_ReleaseGPUTexture(device, texture);
            if (error != nullptr) *error = "Environment mip data size does not match its dimensions.";
            return false;
        }
        for (std::size_t i = 0; i < level.rgba.size(); ++i) {
            const std::uint16_t half = floatToHalf(level.rgba[i]);
            std::memcpy(mapped + offset + i * sizeof(half), &half, sizeof(half));
        }
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);

    SDL_GPUCommandBuffer* command = SDL_AcquireGPUCommandBuffer(device);
    if (command == nullptr) {
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        if (error != nullptr) *error = "Could not acquire an environment upload command buffer.";
        return false;
    }
    SDL_GPUCopyPass* copyPass = SDL_BeginGPUCopyPass(command);
    if (copyPass == nullptr) {
        SDL_CancelGPUCommandBuffer(command);
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        if (error != nullptr) *error = "Could not begin the environment upload copy pass.";
        return false;
    }
    for (std::size_t i = 0; i < lighting.specularMips.size(); ++i) {
        const auto& level = lighting.specularMips[i];
        SDL_GPUTextureTransferInfo source{};
        source.transfer_buffer = transfer;
        source.offset = levelOffsets[i];
        source.pixels_per_row = level.width;
        source.rows_per_layer = level.height;
        SDL_GPUTextureRegion destination{};
        destination.texture = texture;
        destination.mip_level = static_cast<Uint32>(i);
        destination.layer = 0;
        destination.x = destination.y = destination.z = 0;
        destination.w = level.width;
        destination.h = level.height;
        destination.d = 1;
        SDL_UploadToGPUTexture(copyPass, &source, &destination, false);
    }
    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(device, transfer);
    if (!submitted) {
        SDL_ReleaseGPUTexture(device, texture);
        if (error != nullptr) *error = "Environment map upload failed: " +
                                      std::string(SDL_GetError());
        return false;
    }

    output.texture = texture;
    output.maxMipLevel = static_cast<Uint32>(lighting.specularMips.size() - 1U);
    output.diffuseIrradianceSH = lighting.diffuseIrradianceSH;
    return true;
}

[[nodiscard]] float srgbChannelToLinear(float encoded) noexcept {
    const float value = std::clamp(encoded, 0.0f, 1.0f);
    return value <= 0.04045f
        ? value / 12.92f
        : std::pow((value + 0.055f) / 1.055f, 2.4f);
}

[[nodiscard]] bool createGpuEnvironmentMap(
    SDL_GPUDevice* device, const std::string& path,
    GpuEnvironmentMap3D& output, std::string* error) {
    output = {};
    if (device == nullptr || path.empty()) {
        if (error != nullptr) *error = "Environment map path or GPU device is invalid.";
        return false;
    }
    std::size_t encodedSize = 0;
    void* encoded = SDL_LoadFile(path.c_str(), &encodedSize);
    if (encoded == nullptr || encodedSize == 0) {
        if (encoded != nullptr) SDL_free(encoded);
        if (error != nullptr) *error = "Could not read the environment image: " + path;
        return false;
    }

    int width = 0;
    int height = 0;
    int sourceChannels = 0;
    const auto* encodedBytes = static_cast<const stbi_uc*>(encoded);
    const bool decoderSizeSupported =
        encodedSize <= static_cast<std::size_t>(std::numeric_limits<int>::max());
    const bool isHdr = decoderSizeSupported &&
        stbi_is_hdr_from_memory(encodedBytes, static_cast<int>(encodedSize)) != 0;

    float* decodedHdr = nullptr;
    std::uint8_t* decodedLdr = nullptr;
    void (*freeLdr)(void*) = stbi_image_free;
    std::vector<float> linearLdrPixels;
    if (isHdr) {
        decodedHdr = stbi_loadf_from_memory(
            encodedBytes, static_cast<int>(encodedSize),
            &width, &height, &sourceChannels, 4);
    } else {
        if (decoderSizeSupported) {
            decodedLdr = stbi_load_from_memory(
                encodedBytes, static_cast<int>(encodedSize),
                &width, &height, &sourceChannels, 4);
        }
        if (decodedLdr == nullptr) {
            decodedLdr = WebPDecodeRGBA(encodedBytes, encodedSize, &width, &height);
            if (decodedLdr != nullptr) freeLdr = WebPFree;
        }
    }
    SDL_free(encoded);

    if ((isHdr && decodedHdr == nullptr) ||
        (!isHdr && decodedLdr == nullptr) || width <= 0 || height <= 0) {
        if (decodedHdr != nullptr) stbi_image_free(decodedHdr);
        if (decodedLdr != nullptr) freeLdr(decodedLdr);
        if (error != nullptr) {
            const char* reason = stbi_failure_reason();
            *error = "Could not decode HDR/LDR environment image " + path +
                ": " + (reason != nullptr ? reason : "unknown decoder error");
        }
        return false;
    }

    const float* linearPixels = decodedHdr;
    if (!isHdr) {
        const std::uint64_t pixelCount =
            static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height);
        if (pixelCount > std::numeric_limits<std::size_t>::max() /
                             (4U * sizeof(float))) {
            freeLdr(decodedLdr);
            if (error != nullptr) *error = "LDR environment image dimensions overflow memory limits.";
            return false;
        }
        try {
            linearLdrPixels.resize(static_cast<std::size_t>(pixelCount * 4ULL));
        } catch (...) {
            freeLdr(decodedLdr);
            if (error != nullptr) *error = "Could not allocate linear environment pixels.";
            return false;
        }
        for (std::size_t i = 0; i < linearLdrPixels.size(); i += 4U) {
            linearLdrPixels[i] =
                srgbChannelToLinear(static_cast<float>(decodedLdr[i]) / 255.0f);
            linearLdrPixels[i + 1U] =
                srgbChannelToLinear(static_cast<float>(decodedLdr[i + 1U]) / 255.0f);
            linearLdrPixels[i + 2U] =
                srgbChannelToLinear(static_cast<float>(decodedLdr[i + 2U]) / 255.0f);
            // Alpha is a linear coverage value, never an sRGB color channel.
            linearLdrPixels[i + 3U] =
                static_cast<float>(decodedLdr[i + 3U]) / 255.0f;
        }
        freeLdr(decodedLdr);
        linearPixels = linearLdrPixels.data();
    }

    const bool uploaded = createGpuEnvironmentMapFromPixels(
        device, linearPixels, static_cast<std::uint32_t>(width),
        static_cast<std::uint32_t>(height), output, error);
    if (decodedHdr != nullptr) stbi_image_free(decodedHdr);
    return uploaded;
}

[[nodiscard]] SDL_GPUTexture* loadMaterialTexture(
    SDL_GPUDevice* device, const TextureSource3D& source,
    bool srgb, bool normalMap, Uint32 maxDimension = 0U) {
    if (device == nullptr) return nullptr;
    const SDL_GPUTextureFormat requestedFormat = srgb
        ? SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM_SRGB
        : SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    if (!SDL_GPUTextureSupportsFormat(
            device, requestedFormat, SDL_GPU_TEXTURETYPE_2D,
            SDL_GPU_TEXTUREUSAGE_SAMPLER)) {
        std::cerr << "[Renderer3D] GPU does not support the required material texture format.\n";
        return nullptr;
    }
    int width = 0, height = 0, channels = 0;
    unsigned char* decoded = nullptr;
    void (*freeDecoded)(void*) = stbi_image_free;
    const auto decodeWebP = [&](const std::uint8_t* bytes, std::size_t size) {
        if (bytes == nullptr || size == 0) return;
        decoded = WebPDecodeRGBA(bytes, size, &width, &height);
        if (decoded != nullptr) {
            channels = 4;
            freeDecoded = WebPFree;
        }
    };
    if (source.encodedBytes && !source.encodedBytes->empty()) {
        const auto& bytes = *source.encodedBytes;
        if (bytes.size() <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            decoded = stbi_load_from_memory(
                bytes.data(), static_cast<int>(bytes.size()),
                &width, &height, &channels, 4);
        }
        if (decoded == nullptr) decodeWebP(bytes.data(), bytes.size());
    } else if (!source.path.empty()) {
        // SDL_LoadFile resolves packaged Android assets as well as desktop files.
        // Decode from memory so texture loading uses the same asset I/O path as glTF.
        std::size_t encodedSize = 0;
        void* encoded = SDL_LoadFile(source.path.c_str(), &encodedSize);
        if (encoded != nullptr) {
            if (encodedSize <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                decoded = stbi_load_from_memory(
                    static_cast<const stbi_uc*>(encoded),
                    static_cast<int>(encodedSize),
                    &width, &height, &channels, 4);
            }
            if (decoded == nullptr) {
                decodeWebP(static_cast<const std::uint8_t*>(encoded), encodedSize);
            }
        }
        if (encoded != nullptr) SDL_free(encoded);
    }
    if (decoded == nullptr || width <= 0 || height <= 0) {
        if (decoded != nullptr) freeDecoded(decoded);
        std::cerr << "[Renderer3D] Material image decode failed: "
                  << (source.path.empty() ? "<embedded image>" : source.path) << '\n';
        return nullptr;
    }

    // A zero limit is deliberately unlimited: preserve the decoded Asset.
    const float scale = maxDimension == 0U ? 1.0f :
        std::min(1.0f, static_cast<float>(maxDimension) /
            static_cast<float>(std::max(width, height)));
    const Uint32 outWidth = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(width) * scale))));
    const Uint32 outHeight = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(height) * scale))));
    const std::uint64_t outBytes64 =
        static_cast<std::uint64_t>(outWidth) * outHeight * 4ULL;
    if (outBytes64 > std::numeric_limits<Uint32>::max()) {
        freeDecoded(decoded);
        return nullptr;
    }

    std::vector<std::uint8_t> resized;
    const std::uint8_t* pixels = decoded;
    if (outWidth != static_cast<Uint32>(width) ||
        outHeight != static_cast<Uint32>(height)) {
        if (!detail::resampleRgba8Area(
                decoded, static_cast<Uint32>(width), static_cast<Uint32>(height),
                outWidth, outHeight, srgb, normalMap, resized)) {
            freeDecoded(decoded);
            std::cerr << "[Renderer3D] Area-weighted texture downscaling failed for "
                      << (source.path.empty() ? "<embedded image>" : source.path) << '\n';
            return nullptr;
        }
        pixels = resized.data();
    }

    SDL_GPUTexture* texture = nullptr;
    const std::uint8_t* attemptPixels = pixels;
    Uint32 attemptWidth = outWidth;
    Uint32 attemptHeight = outHeight;
    std::vector<std::uint8_t> fallbackPixels;

    // Preserve native resolution whenever the device can allocate it. If the
    // requested image exceeds a real GPU allocation/transfer limit, retry with
    // exact area filtering instead of failing the material or forcing a global cap.
    for (;;) {
        bool retryableAllocationFailure = false;
        texture = uploadMaterialPixels(
            device, attemptPixels, attemptWidth, attemptHeight, srgb, normalMap,
            &retryableAllocationFailure);
        if (texture != nullptr || !retryableAllocationFailure ||
            (attemptWidth == 1U && attemptHeight == 1U)) {
            break;
        }

        const Uint32 nextWidth = std::max(1U, attemptWidth / 2U);
        const Uint32 nextHeight = std::max(1U, attemptHeight / 2U);
        std::vector<std::uint8_t> nextPixels;
        if (!detail::resampleRgba8Area(
                attemptPixels, attemptWidth, attemptHeight,
                nextWidth, nextHeight, srgb, normalMap, nextPixels)) {
            break;
        }
        fallbackPixels = std::move(nextPixels);
        attemptPixels = fallbackPixels.data();
        attemptWidth = nextWidth;
        attemptHeight = nextHeight;
    }

    if (texture == nullptr) {
        std::cerr << "[Renderer3D] GPU could not allocate material texture at any supported size: "
                  << (source.path.empty() ? "<embedded image>" : source.path) << '\n';
    } else if (attemptWidth != outWidth || attemptHeight != outHeight) {
        std::cerr << "[Renderer3D] Material texture reduced to "
                  << attemptWidth << "x" << attemptHeight
                  << " after the GPU rejected larger dimensions: "
                  << (source.path.empty() ? "<embedded image>" : source.path) << '\n';
    }
    freeDecoded(decoded);
    return texture;
}

[[nodiscard]] std::vector<MeshVertex3D> expandMeshVertices(const Mesh3D& mesh) {
    std::vector<MeshVertex3D> result;
    result.reserve(mesh.indices.size());
    for (const std::uint32_t index : mesh.indices) {
        if (index >= mesh.vertices.size()) return {};
        result.push_back(mesh.vertices[index]);
    }
    return result;
}

[[nodiscard]] std::uint32_t grainHash(std::uint32_t value) noexcept {
    value ^= value >> 16U;
    value *= 0x7FEB352DU;
    value ^= value >> 15U;
    value *= 0x846CA68BU;
    value ^= value >> 16U;
    return value;
}

[[nodiscard]] float grainRandom(std::uint32_t seed) noexcept {
    return static_cast<float>(grainHash(seed) & 0x00FFFFFFU) / 16777215.0f;
}

[[nodiscard]] std::vector<MeshVertex3D> makeIrregularGrainVertices() {
    const Mesh3D source = Mesh3D::makeUvSphere(10, 6);
    std::vector<MeshVertex3D> vertices = expandMeshVertices(source);
    for (MeshVertex3D& vertex : vertices) {
        const Vec3 direction = vertex.position.normalized();
        const int qx = static_cast<int>(std::lround((direction.x + 1.0f) * 2048.0f));
        const int qy = static_cast<int>(std::lround((direction.y + 1.0f) * 2048.0f));
        const int qz = static_cast<int>(std::lround((direction.z + 1.0f) * 2048.0f));
        const std::uint32_t seed = grainHash(
            static_cast<std::uint32_t>(qx * 73856093) ^
            static_cast<std::uint32_t>(qy * 19349663) ^
            static_cast<std::uint32_t>(qz * 83492791));
        const float radial = 0.91f + 0.18f * grainRandom(seed);
        vertex.position = {
            direction.x * radial,
            direction.y * radial * 0.68f,
            direction.z * radial * 0.86f
        };
    }

    // Flat per-face normals expose the grain's angular facets instead of a smooth sphere.
    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3) {
        const Vec3 a = vertices[i].position;
        const Vec3 b = vertices[i + 1].position;
        const Vec3 c = vertices[i + 2].position;
        Vec3 normal = cross(b - a, c - a).normalized();
        const Vec3 center = (a + b + c) / 3.0f;
        if (dot(normal, center) < 0.0f) normal = -normal;
        if (normal.lengthSquared() < 1.0e-8f) normal = center.normalized();
        vertices[i].normal = normal;
        vertices[i + 1].normal = normal;
        vertices[i + 2].normal = normal;
    }
    return vertices;
}

} // namespace

class Renderer3D::Impl final {
public:
    SDL_Window* window = nullptr;
    SDL_GPUDevice* device = nullptr;
    SDL_GPUGraphicsPipeline* pipeline = nullptr;
    SDL_GPUGraphicsPipeline* transparentPipeline = nullptr;
    SDL_GPUGraphicsPipeline* overlayPipeline = nullptr;
    SDL_GPUGraphicsPipeline* skyPipeline = nullptr;
    SDL_GPUGraphicsPipeline* shadowPipeline = nullptr;
    SDL_GPUTextureFormat shadowColorFormat = SDL_GPU_TEXTUREFORMAT_INVALID;
    SDL_GPUTexture* depthTexture = nullptr;
    SDL_GPUTexture* shadowColorTexture = nullptr;
    SDL_GPUTexture* shadowDepthTexture = nullptr;
    SDL_GPUSampler* shadowSampler = nullptr;
    Uint32 shadowMapResolution = 0;
    Mat4 shadowLightViewProjection = Mat4::identity();
    bool shadowPassActive = false;
    bool shadowMapAvailable = false;
    SDL_GPUTextureFormat swapchainFormat = SDL_GPU_TEXTUREFORMAT_INVALID;

    SDL_GPUCommandBuffer* commandBuffer = nullptr;
    SDL_GPURenderPass* renderPass = nullptr;
    SDL_GPUTexture* swapchainTexture = nullptr;

    Camera3D camera{};
    Vec3 sunDirection = kSunDirection;
    std::unordered_map<MeshHandle, GpuMesh> meshes;
    MeshHandle nextMeshHandle = 1;
    std::array<LocalLight3D, MaxLocalLights3D> localLights{};
    Uint32 localLightCount = 0;

    SDL_GPUSampler* materialSampler = nullptr;
    SDL_GPUSampler* environmentSampler = nullptr;
    SDL_GPUTexture* materialFallbackWhite = nullptr;
    SDL_GPUTexture* materialFallbackNormal = nullptr;
    SDL_GPUTexture* materialFallbackBlack = nullptr;
    GpuEnvironmentMap3D environmentMap{};
    float environmentIntensity = 1.0f;
    std::array<GpuReflectionProbe3D, MaxReflectionProbes3D> reflectionProbes{};
    ReflectionProbeHandle3D nextReflectionProbeHandle = 1;
    std::unordered_map<std::string, SDL_GPUTexture*> materialTextures;
    std::unordered_map<ModelHandle, MeshHandle> models;
    ModelHandle nextModelHandle = 1;
    std::unordered_map<TextureHandle, SDL_GPUTexture*> uiTextures;
    std::unordered_map<TextureHandle, SDL_GPUTexture*> worldTextures;
    TextureHandle nextTextureHandle = 1;
    SDL_GPUGraphicsPipeline* uiPipeline = nullptr;
    SDL_GPUSampler* uiSampler = nullptr;
    Uint32 textureMaxDimension = 0U;
    std::vector<PendingMaterialDraw> transparentDraws;
    bool flushingTransparentDraws = false;

    Uint32 width = 0;
    Uint32 height = 0;
    SDL_GPUGraphicsPipeline* sandPipeline = nullptr;
    SDL_GPUGraphicsPipeline* dustPipeline = nullptr;
    SDL_GPUBuffer* dustQuadBuffer = nullptr;
    SDL_GPUBuffer* dustInstanceBuffer = nullptr;
    SDL_GPUTexture* dustTexture = nullptr;
    SDL_GPUSampler* dustSampler = nullptr;
    Uint32 dustInstanceCount = 0;
    bool dustReady = false;
    SDL_GPUBuffer* sandSphereBuffer = nullptr;
    SDL_GPUBuffer* sandGroundBuffer = nullptr;
    SDL_GPUBuffer* sandSurfaceBuffer = nullptr;
    SDL_GPUBuffer* sandInstanceBuffer = nullptr;
    SDL_GPUBuffer* sandGroundInstanceBuffer = nullptr;
    SDL_GPUBuffer* sandSurfaceInstanceBuffer = nullptr;
    Uint32 sandSphereVertexCount = 0;
    Uint32 sandGroundVertexCount = 0;
    Uint32 sandSurfaceVertexCount = 0;
    Uint32 sandInstanceCount = 0;
    std::array<SDL_GPUTexture*, 3> sandTextures{};
    std::array<SDL_GPUTexture*, 3> groundTextures{};
    SDL_GPUSampler* sandSampler = nullptr;
    bool sandReady = false;

    [[nodiscard]] bool createMaterialResources() {
        SDL_GPUSamplerCreateInfo samplerInfo{};
        samplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
        samplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
        samplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
        samplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
        samplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
        samplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
        samplerInfo.min_lod = 0.0f;
        samplerInfo.max_lod = 1000.0f;
        samplerInfo.enable_anisotropy = true;
        samplerInfo.max_anisotropy = 8.0f;
        materialSampler = SDL_CreateGPUSampler(device, &samplerInfo);
        if (materialSampler == nullptr) {
            const std::string anisotropyError = SDL_GetError();
            SDL_ClearError();
            samplerInfo.enable_anisotropy = false;
            samplerInfo.max_anisotropy = 1.0f;
            materialSampler = SDL_CreateGPUSampler(device, &samplerInfo);
            if (materialSampler != nullptr) {
                std::cerr << "[Renderer3D] 8x anisotropic filtering unavailable; "
                             "using trilinear filtering: " << anisotropyError << '\n';
            }
        }
        static constexpr std::uint8_t white[4] = {255,255,255,255};
        static constexpr std::uint8_t normal[4] = {128,128,255,255};
        static constexpr std::uint8_t black[4] = {0,0,0,255};
        materialFallbackWhite = uploadMaterialPixels(device, white, 1, 1, true);
        materialFallbackNormal = uploadMaterialPixels(device, normal, 1, 1, false);
        materialFallbackBlack = uploadMaterialPixels(device, black, 1, 1, true);

        SDL_GPUSamplerCreateInfo environmentSamplerInfo{};
        environmentSamplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
        environmentSamplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
        environmentSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
        environmentSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
        environmentSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
        environmentSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
        environmentSamplerInfo.min_lod = 0.0f;
        environmentSamplerInfo.max_lod = 1000.0f;
        environmentSamplerInfo.enable_anisotropy = true;
        environmentSamplerInfo.max_anisotropy = 8.0f;
        environmentSampler = SDL_CreateGPUSampler(device, &environmentSamplerInfo);
        if (environmentSampler == nullptr) {
            const std::string anisotropyError = SDL_GetError();
            SDL_ClearError();
            environmentSamplerInfo.enable_anisotropy = false;
            environmentSamplerInfo.max_anisotropy = 1.0f;
            environmentSampler = SDL_CreateGPUSampler(device, &environmentSamplerInfo);
            if (environmentSampler != nullptr) {
                std::cerr << "[Renderer3D] Environment sampler anisotropy unavailable; "
                             "using trilinear sampling: " << anisotropyError << '\n';
            }
        }
        return materialSampler != nullptr && environmentSampler != nullptr &&
               materialFallbackWhite != nullptr && materialFallbackNormal != nullptr &&
               materialFallbackBlack != nullptr;
    }

    [[nodiscard]] SDL_GPUTexture* resolveMaterialTexture(
        const TextureSource3D& source, bool srgb, SDL_GPUTexture* fallback,
        bool normalMap = false) {
        if (source.empty()) return fallback;
        std::string key;
        if (source.path.empty()) {
            std::uint64_t hash = 14695981039346656037ULL;
            for (const std::uint8_t byte : *source.encodedBytes) {
                hash ^= byte;
                hash *= 1099511628211ULL;
            }
            key = "memory:" + std::to_string(hash) + ":" +
                  std::to_string(source.encodedBytes->size());
        } else {
            key = "path:" + source.path;
        }
        key += srgb ? ":srgb" : ":linear";
        key += normalMap ? ":normal" : ":regular";
        key += ":max" + std::to_string(textureMaxDimension);
        const auto found = materialTextures.find(key);
        if (found != materialTextures.end()) return found->second;
        SDL_GPUTexture* loaded = loadMaterialTexture(
            device, source, srgb, normalMap, textureMaxDimension);
        if (loaded == nullptr) {
            // Remember failed loads too: a missing asset should not trigger
            // disk decoding and error logging on every frame.
            materialTextures.emplace(std::move(key), fallback);
            return fallback;
        }
        materialTextures.emplace(std::move(key), loaded);
        return loaded;
    }

    void bindMaterial(const Material3D& material) {
        if (materialSampler == nullptr || environmentSampler == nullptr ||
            renderPass == nullptr) return;
        SDL_GPUTextureSamplerBinding bindings[9U + MaxReflectionProbes3D]{};
        bindings[0] = {resolveMaterialTexture(
            material.baseColorTexture, true, materialFallbackWhite), materialSampler};
        bindings[1] = {resolveMaterialTexture(
            material.normalTexture, false, materialFallbackNormal, true), materialSampler};
        bindings[2] = {resolveMaterialTexture(
            material.metallicRoughnessTexture, false, materialFallbackWhite), materialSampler};
        bindings[3] = {resolveMaterialTexture(
            material.occlusionTexture, false, materialFallbackWhite), materialSampler};
        bindings[4] = {resolveMaterialTexture(
            material.emissiveTexture, true, materialFallbackBlack), materialSampler};
        bindings[5] = {resolveMaterialTexture(
            material.roughnessTexture, false, materialFallbackWhite), materialSampler};
        bindings[6] = {resolveMaterialTexture(
            material.heightTexture, false, materialFallbackWhite), materialSampler};
        bindings[7] = {environmentMap.texture != nullptr
            ? environmentMap.texture : materialFallbackBlack, environmentSampler};
        for (std::size_t i = 0; i < MaxReflectionProbes3D; ++i) {
            bindings[8U + i] = {
                reflectionProbes[i].environment.texture != nullptr
                    ? reflectionProbes[i].environment.texture : materialFallbackBlack,
                environmentSampler};
        }
        bindings[8U + MaxReflectionProbes3D] = {
            shadowColorTexture != nullptr ? shadowColorTexture : materialFallbackWhite,
            shadowSampler != nullptr ? shadowSampler : materialSampler};
        SDL_BindGPUFragmentSamplers(renderPass, 0, bindings,
            static_cast<Uint32>(9U + MaxReflectionProbes3D));
    }

    bool frameActive = false;
    bool vsyncEnabled = true;
    bool ready = false;
};

Renderer3D::~Renderer3D() {
    destroy();
}

bool Renderer3D::create(void* nativeWindow) {
    if (nativeWindow == nullptr) {
        std::cerr << "[Renderer3D] Cannot create Vulkan renderer: null window.\n";
        return false;
    }
    if (isReady()) return true;
    if (impl_ == nullptr) impl_ = new Impl{};

    impl_->window = static_cast<SDL_Window*>(nativeWindow);
    impl_->device = SDL_CreateGPUDevice(SDL_GPU_SHADERFORMAT_SPIRV, true, "vulkan");
    if (impl_->device == nullptr) {
        std::cerr << "[Renderer3D] Vulkan GPU device creation failed: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    const char* driver = SDL_GetGPUDeviceDriver(impl_->device);
    if (driver == nullptr || std::string(driver) != "vulkan") {
        std::cerr << "[Renderer3D] Requested Vulkan, but SDL selected: "
                  << (driver != nullptr ? driver : "unknown") << '\n';
        destroy();
        return false;
    }
    if (!SDL_ClaimWindowForGPUDevice(impl_->device, impl_->window)) {
        std::cerr << "[Renderer3D] Could not claim window for Vulkan: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    // The PBR shader explicitly encodes linear output to sRGB at the boundary.
    if (!SDL_SetGPUSwapchainParameters(
            impl_->device, impl_->window,
            SDL_GPU_SWAPCHAINCOMPOSITION_SDR, SDL_GPU_PRESENTMODE_VSYNC)) {
        std::cerr << "[Renderer3D] Could not configure the SDR swapchain: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    (void)SDL_SetGPUAllowedFramesInFlight(impl_->device, 2);
    impl_->swapchainFormat = SDL_GetGPUSwapchainTextureFormat(
        impl_->device, impl_->window);
    if (impl_->swapchainFormat == SDL_GPU_TEXTUREFORMAT_INVALID) {
        std::cerr << "[Renderer3D] Invalid Vulkan swapchain format.\n";
        destroy();
        return false;
    }
    const std::string shaderRoot = YW_SHADER_DIR;
    const auto vertexCode = readBinaryFile(shaderRoot + "/world_3d.vert.spv");
    const auto fragmentCode = readBinaryFile(shaderRoot + "/world_3d.frag.spv");
    if (vertexCode.empty() || fragmentCode.empty()) {
        std::cerr << "[Renderer3D] Compiled SPIR-V files were not found in "
                  << shaderRoot << ".\n";
        destroy();
        return false;
    }
    SDL_GPUShader* vertexShader = createShader(
        impl_->device, vertexCode, SDL_GPU_SHADERSTAGE_VERTEX, "vertex");
    if (vertexShader == nullptr) {
        destroy();
        return false;
    }
    SDL_GPUShader* fragmentShader = createShader(
        impl_->device, fragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, "fragment",
        static_cast<Uint32>(9U + MaxReflectionProbes3D));
    if (fragmentShader == nullptr) {
        SDL_ReleaseGPUShader(impl_->device, vertexShader);
        destroy();
        return false;
    }
    SDL_GPUVertexBufferDescription vertexBufferDescription{};
    vertexBufferDescription.slot = 0;
    vertexBufferDescription.pitch = static_cast<Uint32>(sizeof(MeshVertex3D));
    vertexBufferDescription.input_rate = SDL_GPU_VERTEXINPUTRATE_VERTEX;

    const SDL_GPUVertexAttribute attributes[] = {
        {0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
            static_cast<Uint32>(offsetof(MeshVertex3D, position))},
        {1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
            static_cast<Uint32>(offsetof(MeshVertex3D, normal))},
        {2, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2,
            static_cast<Uint32>(offsetof(MeshVertex3D, uv))},
        {3, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
            static_cast<Uint32>(offsetof(MeshVertex3D, tangent))},
        {4, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT,
            static_cast<Uint32>(offsetof(MeshVertex3D, tangentSign))}
    };

    SDL_GPUVertexInputState vertexInput{};
    vertexInput.vertex_buffer_descriptions = &vertexBufferDescription;
    vertexInput.num_vertex_buffers = 1;
    vertexInput.vertex_attributes = attributes;
    vertexInput.num_vertex_attributes = 5;

    SDL_GPUColorTargetDescription colorTarget{};
    colorTarget.format = impl_->swapchainFormat;

    SDL_GPUGraphicsPipelineCreateInfo pipelineInfo{};
    pipelineInfo.vertex_shader = vertexShader;
    pipelineInfo.fragment_shader = fragmentShader;
    pipelineInfo.vertex_input_state = vertexInput;
    pipelineInfo.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
    pipelineInfo.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
    pipelineInfo.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
    pipelineInfo.rasterizer_state.front_face = SDL_GPU_FRONTFACE_COUNTER_CLOCKWISE;
    pipelineInfo.rasterizer_state.enable_depth_clip = true;
    pipelineInfo.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
    pipelineInfo.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS;
    pipelineInfo.depth_stencil_state.enable_depth_test = true;
    pipelineInfo.depth_stencil_state.enable_depth_write = true;
    pipelineInfo.target_info.color_target_descriptions = &colorTarget;
    pipelineInfo.target_info.num_color_targets = 1;
    pipelineInfo.target_info.depth_stencil_format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
    pipelineInfo.target_info.has_depth_stencil_target = true;
    impl_->pipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &pipelineInfo);

    const SDL_GPUTextureUsageFlags shadowTextureUsage =
        SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    const bool depthTargetSupported = SDL_GPUTextureSupportsFormat(
        impl_->device, SDL_GPU_TEXTUREFORMAT_D32_FLOAT,
        SDL_GPU_TEXTURETYPE_2D, SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET);
    if (depthTargetSupported &&
        SDL_GPUTextureSupportsFormat(
            impl_->device, SDL_GPU_TEXTUREFORMAT_R32_FLOAT,
            SDL_GPU_TEXTURETYPE_2D, shadowTextureUsage)) {
        impl_->shadowColorFormat = SDL_GPU_TEXTUREFORMAT_R32_FLOAT;
    } else if (depthTargetSupported &&
        SDL_GPUTextureSupportsFormat(
            impl_->device, SDL_GPU_TEXTUREFORMAT_R16_FLOAT,
            SDL_GPU_TEXTURETYPE_2D, shadowTextureUsage)) {
        // R16_FLOAT is a portable fallback where R32_FLOAT render targets are absent.
        impl_->shadowColorFormat = SDL_GPU_TEXTUREFORMAT_R16_FLOAT;
    }

    if (impl_->shadowColorFormat != SDL_GPU_TEXTUREFORMAT_INVALID) {
        const auto shadowVertexCode = readBinaryFile(shaderRoot + "/shadow_3d.vert.spv");
        const auto shadowFragmentCode = readBinaryFile(shaderRoot + "/shadow_3d.frag.spv");
        SDL_GPUShader* shadowVertexShader = createShader(
            impl_->device, shadowVertexCode, SDL_GPU_SHADERSTAGE_VERTEX, "shadow vertex");
        SDL_GPUShader* shadowFragmentShader = createShader(
            impl_->device, shadowFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT,
            "shadow fragment", 1);
        if (shadowVertexShader != nullptr && shadowFragmentShader != nullptr) {
            SDL_GPUColorTargetDescription shadowColorTarget{};
            shadowColorTarget.format = impl_->shadowColorFormat;
            SDL_GPUGraphicsPipelineCreateInfo shadowInfo = pipelineInfo;
            shadowInfo.vertex_shader = shadowVertexShader;
            shadowInfo.fragment_shader = shadowFragmentShader;
            shadowInfo.target_info.color_target_descriptions = &shadowColorTarget;
            shadowInfo.target_info.num_color_targets = 1;
            shadowInfo.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS;
            shadowInfo.depth_stencil_state.enable_depth_test = true;
            shadowInfo.depth_stencil_state.enable_depth_write = true;
            shadowInfo.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
            impl_->shadowPipeline = SDL_CreateGPUGraphicsPipeline(
                impl_->device, &shadowInfo);
        }
        if (shadowVertexShader != nullptr)
            SDL_ReleaseGPUShader(impl_->device, shadowVertexShader);
        if (shadowFragmentShader != nullptr)
            SDL_ReleaseGPUShader(impl_->device, shadowFragmentShader);
    }
    if (impl_->shadowPipeline == nullptr) {
        impl_->shadowColorFormat = SDL_GPU_TEXTUREFORMAT_INVALID;
        std::cerr << "[Renderer3D] Directional shadow mapping unavailable on this GPU; "
                     "continuing without shadows.\n";
    }

    // Alpha-blended materials keep depth testing but do not write transparent depth.
    SDL_GPUColorTargetDescription transparentColorTarget = colorTarget;
    transparentColorTarget.blend_state.enable_blend = true;
    transparentColorTarget.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
    transparentColorTarget.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    transparentColorTarget.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    transparentColorTarget.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    transparentColorTarget.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    transparentColorTarget.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
    SDL_GPUGraphicsPipelineCreateInfo transparentInfo = pipelineInfo;
    transparentInfo.target_info.color_target_descriptions = &transparentColorTarget;
    transparentInfo.depth_stencil_state.enable_depth_write = false;
    impl_->transparentPipeline = SDL_CreateGPUGraphicsPipeline(
        impl_->device, &transparentInfo);

    // HUD/canvas geometry remains visible over the world and supports alpha.
    SDL_GPUColorTargetDescription overlayColorTarget = colorTarget;
    overlayColorTarget.blend_state.enable_blend = true;
    overlayColorTarget.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
    overlayColorTarget.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    overlayColorTarget.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    overlayColorTarget.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    overlayColorTarget.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    overlayColorTarget.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
    SDL_GPUGraphicsPipelineCreateInfo overlayInfo = pipelineInfo;
    overlayInfo.target_info.color_target_descriptions = &overlayColorTarget;
    overlayInfo.depth_stencil_state.enable_depth_test = false;
    overlayInfo.depth_stencil_state.enable_depth_write = false;
    impl_->overlayPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &overlayInfo);

    // Reusable alpha-blended UI sprite pipeline; it deliberately bypasses depth testing.
    const auto uiFragmentCode = readBinaryFile(shaderRoot + "/ui_sprite.frag.spv");
    SDL_GPUShader* uiFragmentShader = createShader(
        impl_->device, uiFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, "UI sprite fragment", 1);
    if (uiFragmentShader != nullptr) {
        SDL_GPUColorTargetDescription uiColorTarget = colorTarget;
        uiColorTarget.blend_state.enable_blend = true;
        uiColorTarget.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
        uiColorTarget.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
        uiColorTarget.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
        uiColorTarget.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
        uiColorTarget.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
        uiColorTarget.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
        SDL_GPUGraphicsPipelineCreateInfo uiInfo = pipelineInfo;
        uiInfo.fragment_shader = uiFragmentShader;
        uiInfo.target_info.color_target_descriptions = &uiColorTarget;
        uiInfo.depth_stencil_state.enable_depth_test = false;
        uiInfo.depth_stencil_state.enable_depth_write = false;
        impl_->uiPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &uiInfo);
        SDL_ReleaseGPUShader(impl_->device, uiFragmentShader);
    }
    SDL_GPUSamplerCreateInfo uiSamplerInfo{};
    uiSamplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
    uiSamplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
    uiSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
    uiSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.max_lod = 0.0f;
    impl_->uiSampler = SDL_CreateGPUSampler(impl_->device, &uiSamplerInfo);

    SDL_GPUSamplerCreateInfo shadowSamplerInfo{};
    shadowSamplerInfo.min_filter = SDL_GPU_FILTER_NEAREST;
    shadowSamplerInfo.mag_filter = SDL_GPU_FILTER_NEAREST;
    shadowSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
    shadowSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    shadowSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    shadowSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    shadowSamplerInfo.min_lod = 0.0f;
    shadowSamplerInfo.max_lod = 0.0f;
    if (impl_->shadowColorFormat != SDL_GPU_TEXTUREFORMAT_INVALID) {
        impl_->shadowSampler = SDL_CreateGPUSampler(impl_->device, &shadowSamplerInfo);
        if (impl_->shadowSampler == nullptr) {
            std::cerr << "[Renderer3D] Shadow sampling unavailable: "
                      << SDL_GetError() << '\n';
            if (impl_->shadowPipeline != nullptr) {
                SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->shadowPipeline);
                impl_->shadowPipeline = nullptr;
            }
            impl_->shadowColorFormat = SDL_GPU_TEXTUREFORMAT_INVALID;
        }
    }

    // Full-screen sky pipeline: no vertex buffers and no depth interaction.
    const auto skyVertexCode = readBinaryFile(shaderRoot + "/sky_fullscreen.vert.spv");
    const auto skyFragmentCode = readBinaryFile(shaderRoot + "/sky_atmosphere.frag.spv");
    SDL_GPUShader* skyVertexShader = nullptr;
    SDL_GPUShader* skyFragmentShader = nullptr;
    if (!skyVertexCode.empty() && !skyFragmentCode.empty()) {
        SDL_GPUShaderCreateInfo skyVertexInfo{};
        skyVertexInfo.code_size = skyVertexCode.size();
        skyVertexInfo.code = skyVertexCode.data();
        skyVertexInfo.entrypoint = "main";
        skyVertexInfo.format = SDL_GPU_SHADERFORMAT_SPIRV;
        skyVertexInfo.stage = SDL_GPU_SHADERSTAGE_VERTEX;
        skyVertexInfo.num_uniform_buffers = 0;
        skyVertexShader = SDL_CreateGPUShader(impl_->device, &skyVertexInfo);
        skyFragmentShader = createShader(
            impl_->device, skyFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT,
            "atmosphere fragment");
    }

    if (skyVertexShader != nullptr && skyFragmentShader != nullptr) {
        SDL_GPUGraphicsPipelineCreateInfo skyInfo = pipelineInfo;
        skyInfo.vertex_shader = skyVertexShader;
        skyInfo.fragment_shader = skyFragmentShader;
        skyInfo.vertex_input_state = SDL_GPUVertexInputState{};
        skyInfo.depth_stencil_state.enable_depth_test = false;
        skyInfo.depth_stencil_state.enable_depth_write = false;
        impl_->skyPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &skyInfo);
    }
    if (skyVertexShader != nullptr) SDL_ReleaseGPUShader(impl_->device, skyVertexShader);
    if (skyFragmentShader != nullptr) SDL_ReleaseGPUShader(impl_->device, skyFragmentShader);

    SDL_ReleaseGPUShader(impl_->device, vertexShader);
    SDL_ReleaseGPUShader(impl_->device, fragmentShader);
    if (impl_->pipeline == nullptr || impl_->transparentPipeline == nullptr ||
        impl_->overlayPipeline == nullptr || impl_->skyPipeline == nullptr ||
        impl_->uiPipeline == nullptr || impl_->uiSampler == nullptr) {
        std::cerr << "[Renderer3D] Vulkan graphics pipeline creation failed: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    if (!impl_->createMaterialResources()) {
        std::cerr << "[Renderer3D] Could not initialize material texture resources: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    impl_->ready = true;
    std::cout << "[Renderer3D] Vulkan GPU backend initialized. Driver="
              << driver << ", swapchain format="
              << static_cast<int>(impl_->swapchainFormat) << ".\n";
    return true;
}

MeshHandle Renderer3D::createMesh(const Mesh3D& mesh) {
    if (!isReady() || !mesh.isValid()) return 0;
    if (mesh.indices.size() > std::numeric_limits<Uint32>::max() ||
        mesh.indices.size() > std::numeric_limits<std::size_t>::max() / sizeof(MeshVertex3D)) {
        return 0;
    }

    std::vector<MeshVertex3D> expanded;
    expanded.reserve(mesh.indices.size());
    GpuMesh gpu{};
    gpu.materials = mesh.materials;

    auto appendSubmesh = [&](std::uint32_t firstIndex, std::uint32_t indexCount,
                             std::uint32_t materialIndex,
                             const std::string& name,
                             const std::string& materialName) -> bool {
        const std::uint64_t end = static_cast<std::uint64_t>(firstIndex) + indexCount;
        if (indexCount < 3 || indexCount % 3 != 0 || end > mesh.indices.size()) return false;
        if (!mesh.materials.empty() && materialIndex >= mesh.materials.size()) return false;
        if (expanded.size() > std::numeric_limits<Uint32>::max() - indexCount) return false;
        GpuSubmesh submesh{};
        submesh.firstVertex = static_cast<Uint32>(expanded.size());
        submesh.vertexCount = indexCount;
        submesh.materialIndex = materialIndex;
        submesh.name = name;
        submesh.materialName = materialName;
        for (std::uint32_t i = 0; i < indexCount; ++i) {
            const std::uint32_t index = mesh.indices[firstIndex + i];
            if (index >= mesh.vertices.size()) return false;
            expanded.push_back(mesh.vertices[index]);
        }
        gpu.submeshes.push_back(submesh);
        return true;
    };

    if (mesh.submeshes.empty()) {
        if (!appendSubmesh(0, static_cast<std::uint32_t>(mesh.indices.size()), 0, {}, {})) return 0;
    } else {
        for (const MeshSubmesh3D& submesh : mesh.submeshes) {
            if (!appendSubmesh(submesh.firstIndex, submesh.indexCount, submesh.materialIndex,
                               submesh.name, submesh.materialName)) {
                std::cerr << "[Renderer3D] Invalid submesh range or material index.\n";
                return 0;
            }
        }
    }
    if (expanded.empty()) return 0;

    // Generate tangent frames for application-created meshes that do not
    // provide them. glTF imports already supply or generate tangent frames.
    for (std::size_t i = 0; i + 2 < expanded.size(); i += 3) {
        MeshVertex3D& a = expanded[i];
        MeshVertex3D& b = expanded[i + 1];
        MeshVertex3D& c = expanded[i + 2];
        const Vec3 edge1 = b.position - a.position;
        const Vec3 edge2 = c.position - a.position;
        const Vec2 delta1 = b.uv - a.uv;
        const Vec2 delta2 = c.uv - a.uv;
        const float determinant = delta1.x * delta2.y - delta1.y * delta2.x;
        if (std::abs(determinant) < 1.0e-8f) continue;
        const float inverse = 1.0f / determinant;
        const Vec3 tangent = (edge1 * delta2.y - edge2 * delta1.y) * inverse;
        const Vec3 bitangent = (edge2 * delta1.x - edge1 * delta2.x) * inverse;
        MeshVertex3D* vertices[] = {&a, &b, &c};
        for (MeshVertex3D* vertex : vertices) {
            if (vertex->tangent.lengthSquared() > 1.0e-8f) continue;
            const Vec3 normal = vertex->normal.normalized();
            Vec3 orthogonal = tangent - normal * dot(normal, tangent);
            orthogonal = orthogonal.normalized();
            if (orthogonal.lengthSquared() <= 1.0e-8f) continue;
            vertex->tangent = orthogonal;
            vertex->tangentSign =
                dot(cross(normal, orthogonal), bitangent) < 0.0f ? -1.0f : 1.0f;
        }
    }

    // Cache a conservative local-space bounding sphere for frustum culling.
    // The center is the AABB midpoint; the radius encloses every expanded vertex.
    Vec3 boundsMin = expanded.front().position;
    Vec3 boundsMax = expanded.front().position;
    for (const MeshVertex3D& vertex : expanded) {
        boundsMin.x = std::min(boundsMin.x, vertex.position.x);
        boundsMin.y = std::min(boundsMin.y, vertex.position.y);
        boundsMin.z = std::min(boundsMin.z, vertex.position.z);
        boundsMax.x = std::max(boundsMax.x, vertex.position.x);
        boundsMax.y = std::max(boundsMax.y, vertex.position.y);
        boundsMax.z = std::max(boundsMax.z, vertex.position.z);
    }
    gpu.localBoundsCenter = (boundsMin + boundsMax) * 0.5f;
    float boundsRadiusSquared = 0.0f;
    for (const MeshVertex3D& vertex : expanded) {
        boundsRadiusSquared = std::max(
            boundsRadiusSquared,
            (vertex.position - gpu.localBoundsCenter).lengthSquared());
    }
    gpu.localBoundsRadius = std::sqrt(boundsRadiusSquared);

    // Upload model textures while the asset is created, not during the first
    // draw call. This keeps first-frame material binding from recording nested
    // GPU copy submissions in the middle of the scene render pass.
    for (const Material3D& material : gpu.materials) {
        (void)impl_->resolveMaterialTexture(
            material.baseColorTexture, true, impl_->materialFallbackWhite);
        (void)impl_->resolveMaterialTexture(
            material.normalTexture, false, impl_->materialFallbackNormal, true);
        (void)impl_->resolveMaterialTexture(
            material.metallicRoughnessTexture, false, impl_->materialFallbackWhite);
        (void)impl_->resolveMaterialTexture(
            material.occlusionTexture, false, impl_->materialFallbackWhite);
        (void)impl_->resolveMaterialTexture(
            material.emissiveTexture, true, impl_->materialFallbackBlack);
        (void)impl_->resolveMaterialTexture(
            material.roughnessTexture, false, impl_->materialFallbackWhite);
        (void)impl_->resolveMaterialTexture(
            material.heightTexture, false, impl_->materialFallbackWhite);
    }

    const std::size_t byteSize = expanded.size() * sizeof(MeshVertex3D);
    if (byteSize > std::numeric_limits<Uint32>::max()) return 0;
    SDL_GPUBufferCreateInfo bufferInfo{};
    bufferInfo.usage = SDL_GPU_BUFFERUSAGE_VERTEX;
    bufferInfo.size = static_cast<Uint32>(byteSize);
    gpu.vertexBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (gpu.vertexBuffer == nullptr) {
        std::cerr << "[Renderer3D] Vulkan vertex buffer creation failed: "
                  << SDL_GetError() << '\n';
        return 0;
    }
    if (!uploadBuffer(impl_->device, gpu.vertexBuffer, expanded.data(),
                      static_cast<Uint32>(byteSize))) {
        SDL_ReleaseGPUBuffer(impl_->device, gpu.vertexBuffer);
        std::cerr << "[Renderer3D] Vulkan mesh upload failed: " << SDL_GetError() << '\n';
        return 0;
    }

    gpu.vertexCount = static_cast<Uint32>(expanded.size());
    const MeshHandle handle = impl_->nextMeshHandle++;
    impl_->meshes.emplace(handle, std::move(gpu));
    return handle;
}


MeshHandle Renderer3D::createDisplacedMesh(
    const Mesh3D& source, const TextureSource3D& heightMap,
    const GeometryDisplacementOptions3D& options, std::string* error) {
    if (error != nullptr) error->clear();
    if (!isReady()) {
        if (error != nullptr) *error = "Renderer is not ready.";
        return 0;
    }
    if (heightMap.empty()) {
        if (error != nullptr) *error = "A non-empty height-map source is required.";
        return 0;
    }

    const std::uint8_t* encodedBytes = nullptr;
    std::size_t encodedSize = 0;
    void* fileBytes = nullptr;
    if (heightMap.encodedBytes && !heightMap.encodedBytes->empty()) {
        encodedBytes = heightMap.encodedBytes->data();
        encodedSize = heightMap.encodedBytes->size();
    } else if (!heightMap.path.empty()) {
        fileBytes = SDL_LoadFile(heightMap.path.c_str(), &encodedSize);
        if (fileBytes == nullptr || encodedSize == 0) {
            if (fileBytes != nullptr) SDL_free(fileBytes);
            if (error != nullptr) {
                *error = "Could not read geometry height map " + heightMap.path +
                         ": " + SDL_GetError();
            }
            return 0;
        }
        encodedBytes = static_cast<const std::uint8_t*>(fileBytes);
    }

    int width = 0;
    int height = 0;
    int channels = 0;
    std::uint8_t* decodedPixels = nullptr;
    void (*freeDecoded)(void*) = stbi_image_free;
    if (encodedBytes != nullptr) {
        if (encodedSize <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            decodedPixels = stbi_load_from_memory(
                encodedBytes, static_cast<int>(encodedSize),
                &width, &height, &channels, 4);
        }
        if (decodedPixels == nullptr) {
            decodedPixels = WebPDecodeRGBA(encodedBytes, encodedSize, &width, &height);
            if (decodedPixels != nullptr) freeDecoded = WebPFree;
        }
    }
    if (fileBytes != nullptr) SDL_free(fileBytes);

    if (decodedPixels == nullptr || width <= 0 || height <= 0) {
        if (decodedPixels != nullptr) freeDecoded(decodedPixels);
        if (error != nullptr) {
            const char* reason = stbi_failure_reason();
            *error = "Could not decode geometry height map " +
                (heightMap.path.empty() ? std::string("<embedded image>") : heightMap.path) +
                ": " + (reason != nullptr ? reason : "unknown decoder error");
        }
        return 0;
    }

    Mesh3D displaced;
    std::string displacementError;
    const bool displacedSuccessfully = applyHeightDisplacement3D(
        source, decodedPixels, static_cast<std::uint32_t>(width),
        static_cast<std::uint32_t>(height), options, displaced, &displacementError);
    freeDecoded(decodedPixels);
    if (!displacedSuccessfully) {
        if (error != nullptr) *error = displacementError.empty()
            ? "Geometry displacement failed." : displacementError;
        return 0;
    }

    const MeshHandle handle = createMesh(displaced);
    if (handle == 0 && error != nullptr) {
        *error = "Displaced geometry was generated but could not be uploaded to the GPU: " +
                 std::string(SDL_GetError());
    }
    return handle;
}


bool Renderer3D::createSandResources(const std::string& textureDirectory) {
    if (!isReady() || impl_->sandReady) return impl_ != nullptr && impl_->sandReady;

    const std::string shaderRoot = YW_SHADER_DIR;
    const auto vertexCode = readBinaryFile(shaderRoot + "/sand_instanced.vert.spv");
    const auto fragmentCode = readBinaryFile(shaderRoot + "/sand_pbr.frag.spv");
    SDL_GPUShader* vertexShader = createSandShader(
        impl_->device, vertexCode, SDL_GPU_SHADERSTAGE_VERTEX, 0, "instanced vertex");
    SDL_GPUShader* fragmentShader = createSandShader(
        impl_->device, fragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, 3, "textured PBR fragment");
    if (vertexShader == nullptr || fragmentShader == nullptr) {
        if (vertexShader != nullptr) SDL_ReleaseGPUShader(impl_->device, vertexShader);
        if (fragmentShader != nullptr) SDL_ReleaseGPUShader(impl_->device, fragmentShader);
        return false;
    }

    SDL_GPUVertexBufferDescription vertexDescriptions[2]{};
    vertexDescriptions[0].slot = 0;
    vertexDescriptions[0].pitch = static_cast<Uint32>(sizeof(MeshVertex3D));
    vertexDescriptions[0].input_rate = SDL_GPU_VERTEXINPUTRATE_VERTEX;
    vertexDescriptions[1].slot = 1;
    vertexDescriptions[1].pitch = static_cast<Uint32>(sizeof(SandGpuInstance));
    vertexDescriptions[1].input_rate = SDL_GPU_VERTEXINPUTRATE_INSTANCE;

    const SDL_GPUVertexAttribute attributes[] = {
        {0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
            static_cast<Uint32>(offsetof(MeshVertex3D, position))},
        {1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
            static_cast<Uint32>(offsetof(MeshVertex3D, normal))},
        {2, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2,
            static_cast<Uint32>(offsetof(MeshVertex3D, uv))},
        {3, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4,
            static_cast<Uint32>(offsetof(SandGpuInstance, position))},
        {4, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4,
            static_cast<Uint32>(offsetof(SandGpuInstance, scaleTiling))},
        {5, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4,
            static_cast<Uint32>(offsetof(SandGpuInstance, tint))}
    };
    SDL_GPUVertexInputState vertexInput{};
    vertexInput.vertex_buffer_descriptions = vertexDescriptions;
    vertexInput.num_vertex_buffers = 2;
    vertexInput.vertex_attributes = attributes;
    vertexInput.num_vertex_attributes = 6;

    SDL_GPUColorTargetDescription colorTarget{};
    colorTarget.format = impl_->swapchainFormat;
    SDL_GPUGraphicsPipelineCreateInfo pipelineInfo{};
    pipelineInfo.vertex_shader = vertexShader;
    pipelineInfo.fragment_shader = fragmentShader;
    pipelineInfo.vertex_input_state = vertexInput;
    pipelineInfo.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
    pipelineInfo.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
    pipelineInfo.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
    pipelineInfo.rasterizer_state.front_face = SDL_GPU_FRONTFACE_COUNTER_CLOCKWISE;
    pipelineInfo.rasterizer_state.enable_depth_clip = true;
    pipelineInfo.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
    pipelineInfo.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS;
    pipelineInfo.depth_stencil_state.enable_depth_test = true;
    pipelineInfo.depth_stencil_state.enable_depth_write = true;
    pipelineInfo.target_info.color_target_descriptions = &colorTarget;
    pipelineInfo.target_info.num_color_targets = 1;
    pipelineInfo.target_info.depth_stencil_format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
    pipelineInfo.target_info.has_depth_stencil_target = true;
    impl_->sandPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &pipelineInfo);
    SDL_ReleaseGPUShader(impl_->device, vertexShader);
    SDL_ReleaseGPUShader(impl_->device, fragmentShader);
    if (impl_->sandPipeline == nullptr) {
        std::cerr << "[SandRenderer] Pipeline creation failed: " << SDL_GetError() << '\n';
        return false;
    }

    const auto grainVertices = makeIrregularGrainVertices();
    const Mesh3D plane = Mesh3D::makePlane();
    const auto planeVertices = expandMeshVertices(plane);
    if (grainVertices.empty() || planeVertices.empty()) return false;

    SDL_GPUBufferCreateInfo bufferInfo{};
    bufferInfo.usage = SDL_GPU_BUFFERUSAGE_VERTEX;
    bufferInfo.size = static_cast<Uint32>(grainVertices.size() * sizeof(MeshVertex3D));
    impl_->sandSphereBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandSphereBuffer == nullptr) {
        std::cerr << "[SandRenderer] Grain vertex buffer allocation failed ("
                  << bufferInfo.size << " bytes): " << SDL_GetError() << std::endl;
        return false;
    }
    if (!uploadBuffer(impl_->device, impl_->sandSphereBuffer, grainVertices.data(),
            static_cast<Uint32>(grainVertices.size() * sizeof(MeshVertex3D)))) {
        std::cerr << "[SandRenderer] Grain vertex buffer upload failed." << std::endl;
        return false;
    }
    impl_->sandSphereVertexCount = static_cast<Uint32>(grainVertices.size());

    bufferInfo.size = static_cast<Uint32>(planeVertices.size() * sizeof(MeshVertex3D));
    impl_->sandGroundBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandGroundBuffer == nullptr) {
        std::cerr << "[SandRenderer] Ground vertex buffer allocation failed ("
                  << bufferInfo.size << " bytes): " << SDL_GetError() << std::endl;
        return false;
    }
    if (!uploadBuffer(impl_->device, impl_->sandGroundBuffer, planeVertices.data(),
            static_cast<Uint32>(planeVertices.size() * sizeof(MeshVertex3D)))) {
        std::cerr << "[SandRenderer] Ground vertex buffer upload failed." << std::endl;
        return false;
    }
    impl_->sandGroundVertexCount = static_cast<Uint32>(planeVertices.size());

    // Dynamic dune heightfield: reserve the full 256x256 grid capacity.
    // The engine may emit up to six vertices for every grid cell.
    constexpr Uint32 maxSurfaceVertices = 256U * 256U * 6U;
    bufferInfo.size = maxSurfaceVertices * static_cast<Uint32>(sizeof(MeshVertex3D));
    impl_->sandSurfaceBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandSurfaceBuffer == nullptr) {
        std::cerr << "[SandRenderer] Surface vertex buffer allocation failed ("
                  << bufferInfo.size << " bytes): " << SDL_GetError() << std::endl;
        return false;
    }

    constexpr Uint32 maxInstances = 32768;
    bufferInfo.size = maxInstances * static_cast<Uint32>(sizeof(SandGpuInstance));
    impl_->sandInstanceBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandInstanceBuffer == nullptr) {
        std::cerr << "[SandRenderer] Sand instance buffer allocation failed ("
                  << bufferInfo.size << " bytes): " << SDL_GetError() << std::endl;
        return false;
    }

    SandGpuInstance groundInstance{};
    groundInstance.position[0] = 0.0f;
    // Keep the visual contact plane coincident with the DEM ground at y=0.
    // The tiny positive offset avoids depth fighting with the platform top.
    groundInstance.position[1] = 0.001f;
    groundInstance.position[2] = 0.0f;
    groundInstance.position[3] = -1.0f; // Reserved no-rotation marker for the flat ground.
    groundInstance.scaleTiling[0] = 80.0f;
    groundInstance.scaleTiling[1] = 1.0f;
    groundInstance.scaleTiling[2] = 80.0f;
    groundInstance.scaleTiling[3] = 20.0f;
    groundInstance.tint[0] = groundInstance.tint[1] =
        groundInstance.tint[2] = groundInstance.tint[3] = 1.0f;
    bufferInfo.size = static_cast<Uint32>(sizeof(SandGpuInstance));
    impl_->sandGroundInstanceBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandGroundInstanceBuffer == nullptr) {
        std::cerr << "[SandRenderer] Ground instance buffer allocation failed: "
                  << SDL_GetError() << std::endl;
        return false;
    }
    if (!uploadBuffer(impl_->device, impl_->sandGroundInstanceBuffer,
            &groundInstance, static_cast<Uint32>(sizeof(groundInstance)))) {
        std::cerr << "[SandRenderer] Ground instance buffer upload failed." << std::endl;
        return false;
    }

    SandGpuInstance surfaceInstance{};
    surfaceInstance.position[1] = 0.003f;
    // The dune is a static continuous mesh, not an instanced sand grain.
    surfaceInstance.position[3] = -1.0f;
    surfaceInstance.scaleTiling[0] = 1.0f;
    surfaceInstance.scaleTiling[1] = 1.0f;
    surfaceInstance.scaleTiling[2] = 1.0f;
    surfaceInstance.scaleTiling[3] = 0.20f;
    surfaceInstance.tint[0] = surfaceInstance.tint[1] =
        surfaceInstance.tint[2] = surfaceInstance.tint[3] = 1.0f;
    bufferInfo.size = static_cast<Uint32>(sizeof(SandGpuInstance));
    impl_->sandSurfaceInstanceBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (impl_->sandSurfaceInstanceBuffer == nullptr) {
        std::cerr << "[SandRenderer] Surface instance buffer allocation failed: "
                  << SDL_GetError() << std::endl;
        return false;
    }
    if (!uploadBuffer(impl_->device, impl_->sandSurfaceInstanceBuffer,
            &surfaceInstance, static_cast<Uint32>(sizeof(surfaceInstance)))) {
        std::cerr << "[SandRenderer] Surface instance buffer upload failed." << std::endl;
        return false;
    }

    const std::string sandRoot = textureDirectory + "/PolyHaven/DenseSand/";
    const std::string groundRoot = textureDirectory + "/ambientCG/Ground061/";
    const std::array<std::string, 3> sandPaths{
        sandRoot + "dense_sand_albedo_8k.jpg",
        sandRoot + "dense_sand_normal_gl_8k.jpg",
        sandRoot + "dense_sand_roughness_8k.jpg"
    };
    const std::array<std::string, 3> groundPaths{
        groundRoot + "Ground061_8K-JPG_Color.jpg",
        groundRoot + "Ground061_8K-JPG_NormalGL.jpg",
        groundRoot + "Ground061_8K-JPG_Roughness.jpg"
    };
    for (std::size_t i = 0; i < 3; ++i) {
        const bool srgbColor = i == 0;
        const bool tangentSpaceNormal = i == 1;
        impl_->sandTextures[i] = loadJpegTexture(
            impl_->device, sandPaths[i], srgbColor, tangentSpaceNormal);
        impl_->groundTextures[i] = loadJpegTexture(
            impl_->device, groundPaths[i], srgbColor, tangentSpaceNormal);
        if (impl_->sandTextures[i] == nullptr || impl_->groundTextures[i] == nullptr) {
            std::cerr << "[SandRenderer] A required source PBR texture could not be uploaded.\n";
            return false;
        }
    }

    SDL_GPUSamplerCreateInfo samplerInfo{};
    samplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
    samplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
    samplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
    samplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    samplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    samplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    samplerInfo.max_anisotropy = 8.0f;
    samplerInfo.enable_anisotropy = true;
    samplerInfo.max_lod = 13.0f;
    impl_->sandSampler = SDL_CreateGPUSampler(impl_->device, &samplerInfo);
    if (impl_->sandSampler == nullptr) {
        const std::string anisotropyError = SDL_GetError();
        SDL_ClearError();
        samplerInfo.enable_anisotropy = false;
        samplerInfo.max_anisotropy = 1.0f;
        impl_->sandSampler = SDL_CreateGPUSampler(impl_->device, &samplerInfo);
        if (impl_->sandSampler == nullptr) {
            std::cerr << "[SandRenderer] Sampler creation failed: "
                      << anisotropyError << " | " << SDL_GetError() << '\n';
            return false;
        }
        std::cerr << "[SandRenderer] Anisotropy unavailable; using trilinear filtering: "
                  << anisotropyError << '\n';
    }

    const auto dustVertexCode = readBinaryFile(shaderRoot + "/dust_billboard.vert.spv");
    const auto dustFragmentCode = readBinaryFile(shaderRoot + "/dust_billboard.frag.spv");
    SDL_GPUShader* dustVertexShader = createSandShader(
        impl_->device, dustVertexCode, SDL_GPU_SHADERSTAGE_VERTEX, 0, "dust billboard vertex");
    SDL_GPUShader* dustFragmentShader = createSandShader(
        impl_->device, dustFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, 1, "dust billboard fragment");
    if (dustVertexShader == nullptr || dustFragmentShader == nullptr) {
        if (dustVertexShader != nullptr) SDL_ReleaseGPUShader(impl_->device, dustVertexShader);
        if (dustFragmentShader != nullptr) SDL_ReleaseGPUShader(impl_->device, dustFragmentShader);
        return false;
    }

    SDL_GPUVertexBufferDescription dustVertexDescriptions[2]{};
    dustVertexDescriptions[0].slot = 0;
    dustVertexDescriptions[0].pitch = static_cast<Uint32>(sizeof(DustQuadVertex));
    dustVertexDescriptions[0].input_rate = SDL_GPU_VERTEXINPUTRATE_VERTEX;
    dustVertexDescriptions[1].slot = 1;
    dustVertexDescriptions[1].pitch = static_cast<Uint32>(sizeof(DustGpuInstance));
    dustVertexDescriptions[1].input_rate = SDL_GPU_VERTEXINPUTRATE_INSTANCE;
    const SDL_GPUVertexAttribute dustAttributes[] = {
        {0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, static_cast<Uint32>(offsetof(DustQuadVertex, corner))},
        {1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, static_cast<Uint32>(offsetof(DustQuadVertex, uv))},
        {2, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4, static_cast<Uint32>(offsetof(DustGpuInstance, centerSize))},
        {3, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4, static_cast<Uint32>(offsetof(DustGpuInstance, tintAlpha))},
        {4, 1, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4, static_cast<Uint32>(offsetof(DustGpuInstance, rotation))}
    };
    SDL_GPUVertexInputState dustVertexInput{};
    dustVertexInput.vertex_buffer_descriptions = dustVertexDescriptions;
    dustVertexInput.num_vertex_buffers = 2;
    dustVertexInput.vertex_attributes = dustAttributes;
    dustVertexInput.num_vertex_attributes = 5;

    SDL_GPUColorTargetDescription dustColorTarget{};
    dustColorTarget.format = impl_->swapchainFormat;
    dustColorTarget.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
    dustColorTarget.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    dustColorTarget.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    dustColorTarget.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    dustColorTarget.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    dustColorTarget.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
    dustColorTarget.blend_state.enable_blend = true;

    SDL_GPUGraphicsPipelineCreateInfo dustPipelineInfo{};
    dustPipelineInfo.vertex_shader = dustVertexShader;
    dustPipelineInfo.fragment_shader = dustFragmentShader;
    dustPipelineInfo.vertex_input_state = dustVertexInput;
    dustPipelineInfo.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
    dustPipelineInfo.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
    dustPipelineInfo.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
    dustPipelineInfo.rasterizer_state.front_face = SDL_GPU_FRONTFACE_COUNTER_CLOCKWISE;
    dustPipelineInfo.rasterizer_state.enable_depth_clip = true;
    dustPipelineInfo.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
    dustPipelineInfo.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS_OR_EQUAL;
    dustPipelineInfo.depth_stencil_state.enable_depth_test = true;
    dustPipelineInfo.depth_stencil_state.enable_depth_write = false;
    dustPipelineInfo.target_info.color_target_descriptions = &dustColorTarget;
    dustPipelineInfo.target_info.num_color_targets = 1;
    dustPipelineInfo.target_info.depth_stencil_format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
    dustPipelineInfo.target_info.has_depth_stencil_target = true;
    impl_->dustPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &dustPipelineInfo);
    SDL_ReleaseGPUShader(impl_->device, dustVertexShader);
    SDL_ReleaseGPUShader(impl_->device, dustFragmentShader);
    if (impl_->dustPipeline == nullptr) {
        std::cerr << "[DustRenderer] Alpha pipeline creation failed: " << SDL_GetError() << '\n';
        return false;
    }

    const DustQuadVertex dustQuad[] = {
        {{-0.5f, -0.5f}, {0.0f, 1.0f}},
        {{ 0.5f, -0.5f}, {1.0f, 1.0f}},
        {{ 0.5f,  0.5f}, {1.0f, 0.0f}},
        {{-0.5f, -0.5f}, {0.0f, 1.0f}},
        {{ 0.5f,  0.5f}, {1.0f, 0.0f}},
        {{-0.5f,  0.5f}, {0.0f, 0.0f}}
    };
    SDL_GPUBufferCreateInfo dustBufferInfo{};
    dustBufferInfo.usage = SDL_GPU_BUFFERUSAGE_VERTEX;
    dustBufferInfo.size = static_cast<Uint32>(sizeof(dustQuad));
    impl_->dustQuadBuffer = SDL_CreateGPUBuffer(impl_->device, &dustBufferInfo);
    if (impl_->dustQuadBuffer == nullptr) {
        std::cerr << "[DustRenderer] Quad vertex buffer allocation failed: "
                  << SDL_GetError() << std::endl;
        return false;
    }
    if (!uploadBuffer(impl_->device, impl_->dustQuadBuffer, dustQuad,
                      static_cast<Uint32>(sizeof(dustQuad)))) {
        std::cerr << "[DustRenderer] Quad vertex buffer upload failed." << std::endl;
        return false;
    }
    dustBufferInfo.size = 1800U * static_cast<Uint32>(sizeof(DustGpuInstance));
    impl_->dustInstanceBuffer = SDL_CreateGPUBuffer(impl_->device, &dustBufferInfo);
    if (impl_->dustInstanceBuffer == nullptr) {
        std::cerr << "[DustRenderer] Dust instance buffer allocation failed: "
                  << SDL_GetError() << std::endl;
        return false;
    }

    const std::string dustTexturePath = std::string(YW_ASSET_DIR) +
        "/Particles/whitePuffAtlas.png";
    impl_->dustTexture = loadJpegTexture(impl_->device, dustTexturePath, true, false);
    if (impl_->dustTexture == nullptr) return false;
    SDL_GPUSamplerCreateInfo dustSamplerInfo{};
    dustSamplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
    dustSamplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
    dustSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
    dustSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    dustSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    dustSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    dustSamplerInfo.max_lod = 9.0f;
    impl_->dustSampler = SDL_CreateGPUSampler(impl_->device, &dustSamplerInfo);
    if (impl_->dustSampler == nullptr) return false;
    impl_->dustReady = true;
    std::cout << "[DustRenderer] Kenney CC0 white-puff texture loaded; alpha billboards ready.\n";

    impl_->sandReady = true;
    std::cout << "[SandRenderer] Irregular faceted grains ready: 2K runtime albedo/normal "
              << "from 8K sources, 1K roughness, full mip chain and 8x anisotropy.\n";
    return true;
}

bool Renderer3D::updateSandInstances(
    const std::vector<SandRenderInstance>& instances) {
    if (impl_ == nullptr || !impl_->sandReady || impl_->sandInstanceBuffer == nullptr) {
        return false;
    }
    constexpr std::size_t maxInstances = 32768;
    if (instances.size() > maxInstances) {
        std::cerr << "[SandRenderer] Instance limit exceeded: " << instances.size() << '\n';
        return false;
    }
    if (instances.empty()) {
        impl_->sandInstanceCount = 0;
        return true;
    }
    std::vector<SandGpuInstance> gpuInstances;
    gpuInstances.reserve(instances.size());
    for (const SandRenderInstance& source : instances) {
        SandGpuInstance target{};
        target.position[0] = source.position.x;
        target.position[1] = source.position.y;
        target.position[2] = source.position.z;
        target.position[3] = source.rotationSeed;
        target.scaleTiling[0] = source.scale.x;
        target.scaleTiling[1] = source.scale.y;
        target.scaleTiling[2] = source.scale.z;
        target.scaleTiling[3] = source.textureScale;
        target.tint[0] = source.tint.x;
        target.tint[1] = source.tint.y;
        target.tint[2] = source.tint.z;
        target.tint[3] = 1.0f;
        gpuInstances.push_back(target);
    }
    const Uint32 byteCount = static_cast<Uint32>(
        gpuInstances.size() * sizeof(SandGpuInstance));
    if (!uploadBuffer(impl_->device, impl_->sandInstanceBuffer,
                      gpuInstances.data(), byteCount)) {
        std::cerr << "[SandRenderer] Instance buffer upload failed: " << SDL_GetError() << '\n';
        return false;
    }
    impl_->sandInstanceCount = static_cast<Uint32>(gpuInstances.size());
    return true;
}

bool Renderer3D::updateDustInstances(const std::vector<DustRenderInstance>& instances) {
    if (impl_ == nullptr || !impl_->dustReady || impl_->dustInstanceBuffer == nullptr) return false;
    constexpr std::size_t maxInstances = 1800U;
    if (instances.size() > maxInstances) return false;
    if (instances.empty()) {
        impl_->dustInstanceCount = 0;
        return true;
    }
    std::vector<DustGpuInstance> gpuInstances;
    gpuInstances.reserve(instances.size());
    for (const DustRenderInstance& source : instances) {
        DustGpuInstance target{};
        target.centerSize[0] = source.position.x;
        target.centerSize[1] = source.position.y;
        target.centerSize[2] = source.position.z;
        target.centerSize[3] = std::max(source.size, 0.01f);
        target.tintAlpha[0] = source.tint.x;
        target.tintAlpha[1] = source.tint.y;
        target.tintAlpha[2] = source.tint.z;
        target.tintAlpha[3] = std::clamp(source.opacity, 0.0f, 1.0f);
        target.rotation[0] = source.rotation;
        target.rotation[1] = source.textureFrame;
        gpuInstances.push_back(target);
    }
    const Uint32 byteCount = static_cast<Uint32>(gpuInstances.size() * sizeof(DustGpuInstance));
    if (!uploadBuffer(impl_->device, impl_->dustInstanceBuffer, gpuInstances.data(), byteCount)) {
        std::cerr << "[DustRenderer] Billboard instance upload failed: " << SDL_GetError() << '\n';
        return false;
    }
    impl_->dustInstanceCount = static_cast<Uint32>(gpuInstances.size());
    return true;
}

bool Renderer3D::updateSandSurface(const std::vector<MeshVertex3D>& vertices) {
    if (impl_ == nullptr || !impl_->sandReady || impl_->sandSurfaceBuffer == nullptr) return false;
    constexpr std::size_t maxVertices = 256U * 256U * 6U;
    if (vertices.size() > maxVertices || vertices.size() % 3U != 0U) return false;
    if (vertices.empty()) {
        impl_->sandSurfaceVertexCount = 0;
        return true;
    }
    const Uint32 byteCount = static_cast<Uint32>(vertices.size() * sizeof(MeshVertex3D));
    if (!uploadBuffer(impl_->device, impl_->sandSurfaceBuffer, vertices.data(), byteCount)) {
        std::cerr << "[SandRenderer] Heightfield upload failed: " << SDL_GetError() << '\n';
        return false;
    }
    impl_->sandSurfaceVertexCount = static_cast<Uint32>(vertices.size());
    return true;
}

void Renderer3D::drawSandGround() noexcept {
    if (impl_ == nullptr || !impl_->sandReady || !impl_->frameActive) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->sandPipeline);
    const SDL_GPUBufferBinding bindings[] = {
        {impl_->sandGroundBuffer, 0},
        {impl_->sandGroundInstanceBuffer, 0}
    };
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, bindings, 2);
    SDL_GPUTextureSamplerBinding textures[3]{};
    for (std::size_t i = 0; i < 3; ++i) {
        textures[i].texture = impl_->groundTextures[i];
        textures[i].sampler = impl_->sandSampler;
    }
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, textures, 3);
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    SandVertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));
    SandFragmentUniforms fragmentUniforms{};
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.lightDirection[0] = -impl_->sunDirection.x;
    fragmentUniforms.lightDirection[1] = -impl_->sunDirection.y;
    fragmentUniforms.lightDirection[2] = -impl_->sunDirection.z;
    fragmentUniforms.lighting[0] = 0.26f;
    fragmentUniforms.lighting[1] = 3.50f;
    fragmentUniforms.lighting[2] = 3.32f;
    fragmentUniforms.lighting[3] = 3.05f;
    SDL_PushGPUVertexUniformData(impl_->commandBuffer, 0,
        &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(impl_->commandBuffer, 0,
        &fragmentUniforms, static_cast<Uint32>(sizeof(fragmentUniforms)));
    SDL_DrawGPUPrimitives(impl_->renderPass, impl_->sandGroundVertexCount, 1, 0, 0);
}

void Renderer3D::drawSandSurface() noexcept {
    if (impl_ == nullptr || !impl_->sandReady || !impl_->frameActive ||
        impl_->sandSurfaceVertexCount == 0) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->sandPipeline);
    const SDL_GPUBufferBinding bindings[] = {
        {impl_->sandSurfaceBuffer, 0},
        {impl_->sandSurfaceInstanceBuffer, 0}
    };
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, bindings, 2);
    SDL_GPUTextureSamplerBinding textures[3]{};
    for (std::size_t i = 0; i < 3; ++i) {
        textures[i].texture = impl_->sandTextures[i];
        textures[i].sampler = impl_->sandSampler;
    }
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, textures, 3);
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    SandVertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(), sizeof(vertexUniforms.viewProjection));
    SandFragmentUniforms fragmentUniforms{};
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.lightDirection[0] = -impl_->sunDirection.x;
    fragmentUniforms.lightDirection[1] = -impl_->sunDirection.y;
    fragmentUniforms.lightDirection[2] = -impl_->sunDirection.z;
    // Soft ambient fill keeps the shaded face of the dune sand-readable.
    fragmentUniforms.lighting[0] = 0.50f;
    fragmentUniforms.lighting[1] = 3.50f;
    fragmentUniforms.lighting[2] = 3.32f;
    fragmentUniforms.lighting[3] = 3.05f;
    SDL_PushGPUVertexUniformData(impl_->commandBuffer, 0, &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(impl_->commandBuffer, 0, &fragmentUniforms, static_cast<Uint32>(sizeof(fragmentUniforms)));
    SDL_DrawGPUPrimitives(impl_->renderPass, impl_->sandSurfaceVertexCount, 1, 0, 0);
}

void Renderer3D::drawSandParticles() noexcept {
    if (impl_ == nullptr || !impl_->sandReady || !impl_->frameActive ||
        impl_->sandInstanceCount == 0) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->sandPipeline);
    const SDL_GPUBufferBinding bindings[] = {
        {impl_->sandSphereBuffer, 0},
        {impl_->sandInstanceBuffer, 0}
    };
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, bindings, 2);
    SDL_GPUTextureSamplerBinding textures[3]{};
    for (std::size_t i = 0; i < 3; ++i) {
        textures[i].texture = impl_->sandTextures[i];
        textures[i].sampler = impl_->sandSampler;
    }
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, textures, 3);
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    SandVertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));
    SandFragmentUniforms fragmentUniforms{};
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.lightDirection[0] = -impl_->sunDirection.x;
    fragmentUniforms.lightDirection[1] = -impl_->sunDirection.y;
    fragmentUniforms.lightDirection[2] = -impl_->sunDirection.z;
    fragmentUniforms.lighting[0] = 0.26f;
    fragmentUniforms.lighting[1] = 3.50f;
    fragmentUniforms.lighting[2] = 3.32f;
    fragmentUniforms.lighting[3] = 3.05f;
    SDL_PushGPUVertexUniformData(impl_->commandBuffer, 0,
        &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(impl_->commandBuffer, 0,
        &fragmentUniforms, static_cast<Uint32>(sizeof(fragmentUniforms)));
    SDL_DrawGPUPrimitives(impl_->renderPass, impl_->sandSphereVertexCount,
                          impl_->sandInstanceCount, 0, 0);
}

void Renderer3D::drawDustParticles() noexcept {
    if (impl_ == nullptr || !impl_->dustReady || !impl_->frameActive ||
        impl_->dustInstanceCount == 0) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->dustPipeline);
    const SDL_GPUBufferBinding bindings[] = {
        {impl_->dustQuadBuffer, 0},
        {impl_->dustInstanceBuffer, 0}
    };
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, bindings, 2);
    SDL_GPUTextureSamplerBinding textureBinding{};
    textureBinding.texture = impl_->dustTexture;
    textureBinding.sampler = impl_->dustSampler;
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, &textureBinding, 1);

    const Vec3 forward = (impl_->camera.target - impl_->camera.position).normalized();
    const Vec3 worldUp{0.0f, 1.0f, 0.0f};
    const Vec3 right = cross(forward, worldUp).normalized();
    const Vec3 up = cross(right, forward).normalized();
    DustVertexUniforms uniforms{};
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    std::memcpy(uniforms.viewProjection, viewProjection.data(), sizeof(uniforms.viewProjection));
    uniforms.cameraRight[0] = right.x;
    uniforms.cameraRight[1] = right.y;
    uniforms.cameraRight[2] = right.z;
    uniforms.cameraUp[0] = up.x;
    uniforms.cameraUp[1] = up.y;
    uniforms.cameraUp[2] = up.z;
    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &uniforms, static_cast<Uint32>(sizeof(uniforms)));
    SDL_DrawGPUPrimitives(impl_->renderPass, 6U, impl_->dustInstanceCount, 0, 0);
}

void Renderer3D::destroyMesh(MeshHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr) return;
    const auto it = impl_->meshes.find(handle);
    if (it == impl_->meshes.end()) return;
    if (it->second.vertexBuffer != nullptr) {
        SDL_ReleaseGPUBuffer(impl_->device, it->second.vertexBuffer);
    }
    impl_->meshes.erase(it);
}


namespace {
[[nodiscard]] bool fitMeshToBounds(Mesh3D& mesh, const Vec3& target) noexcept {
    if (!mesh.isValid() || target.x <= 0.0f || target.y <= 0.0f || target.z <= 0.0f)
        return false;
    Vec3 minimum = mesh.vertices.front().position;
    Vec3 maximum = minimum;
    for (const MeshVertex3D& vertex : mesh.vertices) {
        minimum.x = std::min(minimum.x, vertex.position.x);
        minimum.y = std::min(minimum.y, vertex.position.y);
        minimum.z = std::min(minimum.z, vertex.position.z);
        maximum.x = std::max(maximum.x, vertex.position.x);
        maximum.y = std::max(maximum.y, vertex.position.y);
        maximum.z = std::max(maximum.z, vertex.position.z);
    }
    const Vec3 size = maximum - minimum;
    const float sx = size.x > 1.0e-6f ? target.x / size.x : std::numeric_limits<float>::max();
    const float sy = size.y > 1.0e-6f ? target.y / size.y : std::numeric_limits<float>::max();
    const float sz = size.z > 1.0e-6f ? target.z / size.z : std::numeric_limits<float>::max();
    const float scale = std::min({sx, sy, sz});
    if (!std::isfinite(scale) || scale <= 0.0f) return false;
    const Vec3 center = (minimum + maximum) * 0.5f;
    for (MeshVertex3D& vertex : mesh.vertices)
        vertex.position = (vertex.position - center) * scale;
    return true;
}
[[nodiscard]] TextureSource3D makeTextureSource(const std::string& path) {
    TextureSource3D source;
    source.path = path;
    return source;
}
} // namespace

ModelHandle Renderer3D::createModel(const Mesh3D& model, std::string* error) {
    if (error != nullptr) error->clear();
    if (!isReady() || !model.isValid()) {
        if (error != nullptr) *error = "Renderer is not ready or model geometry is invalid.";
        return 0;
    }
    const MeshHandle mesh = createMesh(model);
    if (mesh == 0) {
        if (error != nullptr) *error = "Could not upload model geometry or its material textures.";
        return 0;
    }
    const ModelHandle handle = impl_->nextModelHandle++;
    impl_->models.emplace(handle, mesh);
    return handle;
}

ModelHandle Renderer3D::loadModel(const std::string& path, std::string* error) {
    return loadModel(path, ModelLoadOptions3D{}, error);
}

ModelHandle Renderer3D::loadModel(
    const std::string& path, const ModelLoadOptions3D& options, std::string* error) {
    if (error != nullptr) error->clear();
    Mesh3D model;
    std::string importError;
    if (!loadGLTF3D(path, model, &importError)) {
        if (error != nullptr) *error = importError;
        std::cerr << "[Renderer3D][MODEL IMPORT FAILED] " << path << ": "
                  << importError << '\n';
        return 0;
    }
    if (!options.displacementTexturePath.empty()) {
        if (!std::isfinite(options.displacementScale) ||
            !std::isfinite(options.displacementMidlevel) ||
            options.displacementSubdivisions == 0) {
            if (error != nullptr) *error = "Geometry displacement options are invalid.";
            return 0;
        }
        std::size_t encodedHeightSize = 0;
        void* encodedHeight = SDL_LoadFile(
            options.displacementTexturePath.c_str(), &encodedHeightSize);
        if (encodedHeight == nullptr || encodedHeightSize == 0) {
            if (encodedHeight != nullptr) SDL_free(encodedHeight);
            if (error != nullptr) {
                *error = "Could not read geometry displacement map " +
                    options.displacementTexturePath + ": " + SDL_GetError();
            }
            return 0;
        }

        int heightWidth = 0;
        int heightHeight = 0;
        int sourceChannels = 0;
        stbi_uc* heightPixels = nullptr;
        void (*freeHeightPixels)(void*) = stbi_image_free;
        if (encodedHeightSize <= static_cast<std::size_t>(
                std::numeric_limits<int>::max())) {
            heightPixels = stbi_load_from_memory(
                static_cast<const stbi_uc*>(encodedHeight),
                static_cast<int>(encodedHeightSize),
                &heightWidth, &heightHeight, &sourceChannels, 4);
        }
        if (heightPixels == nullptr) {
            heightPixels = WebPDecodeRGBA(
                static_cast<const std::uint8_t*>(encodedHeight), encodedHeightSize,
                &heightWidth, &heightHeight);
            if (heightPixels != nullptr) freeHeightPixels = WebPFree;
        }
        SDL_free(encodedHeight);
        if (heightPixels == nullptr || heightWidth <= 0 || heightHeight <= 0) {
            if (heightPixels != nullptr) freeHeightPixels(heightPixels);
            if (error != nullptr) {
                const char* reason = stbi_failure_reason();
                *error = "Could not decode geometry displacement map " +
                    options.displacementTexturePath + ": " +
                    (reason != nullptr ? reason : "unknown decoder error");
            }
            return 0;
        }
        (void)sourceChannels;
        GeometryDisplacementOptions3D displacementOptions;
        displacementOptions.subdivisions = options.displacementSubdivisions;
        displacementOptions.heightScale = options.displacementScale;
        displacementOptions.midlevel = options.displacementMidlevel;
        displacementOptions.textureTransform = options.displacementTextureTransform;
        Mesh3D displacedModel;
        std::string displacementError;
        const bool displaced = applyHeightDisplacement3D(
            model, heightPixels, static_cast<std::uint32_t>(heightWidth),
            static_cast<std::uint32_t>(heightHeight), displacementOptions,
            displacedModel, &displacementError);
        freeHeightPixels(heightPixels);
        if (!displaced) {
            if (error != nullptr) *error = displacementError;
            std::cerr << "[Renderer3D][GEOMETRY DISPLACEMENT FAILED] "
                      << path << ": " << displacementError << '\n';
            return 0;
        }
        model = std::move(displacedModel);
    }
    if (options.requireBaseColorTexture) {
        const bool hasBaseColor = std::any_of(model.materials.begin(), model.materials.end(),
            [](const Material3D& material) { return !material.baseColorTexture.empty(); });
        if (!hasBaseColor) {
            if (error != nullptr) *error = "Model has no base-color texture.";
            return 0;
        }
    }
    if (options.fitToBounds && !fitMeshToBounds(model, options.targetBounds)) {
        if (error != nullptr) *error = "Model could not be fitted to the requested bounds.";
        return 0;
    }

    if (impl_ == nullptr || !isReady()) {
        if (error != nullptr) *error = "Renderer is not ready.";
        return 0;
    }
    const Uint32 previousLimit = impl_->textureMaxDimension;
    impl_->textureMaxDimension = options.maxTextureDimension;
    const ModelHandle handle = createModel(model, error);
    impl_->textureMaxDimension = previousLimit;
    if (handle == 0 && error != nullptr && error->empty()) *error = "Model upload failed.";
    return handle;
}

void Renderer3D::destroyModel(ModelHandle handle) noexcept {
    if (impl_ == nullptr || handle == 0) return;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end()) return;
    destroyMesh(found->second);
    impl_->models.erase(found);
}

void Renderer3D::drawModel(ModelHandle handle, const Transform3D& transform) noexcept {
    if (!isReady() || !impl_->frameActive || handle == 0) return;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end()) return;

    const auto meshFound = impl_->meshes.find(found->second);
    if (meshFound == impl_->meshes.end()) return;
    const GpuMesh& gpuMesh = meshFound->second;

    // Cull imported model instances outside the active camera frustum before
    // issuing per-submesh GPU draws. The local sphere remains conservative
    // under rotation and non-uniform scale.
    if (gpuMesh.localBoundsRadius > 0.0f) {
        const Mat4 modelMatrix = transform.matrix();
        const Vec3 localCenter = gpuMesh.localBoundsCenter;
        const Vec3 worldCenter{
            modelMatrix.at(0, 0) * localCenter.x +
                modelMatrix.at(0, 1) * localCenter.y +
                modelMatrix.at(0, 2) * localCenter.z + modelMatrix.at(0, 3),
            modelMatrix.at(1, 0) * localCenter.x +
                modelMatrix.at(1, 1) * localCenter.y +
                modelMatrix.at(1, 2) * localCenter.z + modelMatrix.at(1, 3),
            modelMatrix.at(2, 0) * localCenter.x +
                modelMatrix.at(2, 1) * localCenter.y +
                modelMatrix.at(2, 2) * localCenter.z + modelMatrix.at(2, 3)
        };
        const float maximumScale = std::max({
            std::abs(transform.scale.x),
            std::abs(transform.scale.y),
            std::abs(transform.scale.z)
        });
        const float worldRadius = gpuMesh.localBoundsRadius * maximumScale;
        const Vec3 toCenter = worldCenter - impl_->camera.position;
        const Vec3 forward =
            (impl_->camera.target - impl_->camera.position).normalized();
        const Vec3 right = cross(forward, impl_->camera.up).normalized();
        const Vec3 cameraUp = cross(right, forward).normalized();

        if (forward.lengthSquared() > 1.0e-8f &&
            right.lengthSquared() > 1.0e-8f &&
            cameraUp.lengthSquared() > 1.0e-8f) {
            const float depth = dot(toCenter, forward);
            const float nearPlane = std::max(impl_->camera.nearPlane, 0.0f);
            const float farPlane = std::max(impl_->camera.farPlane, nearPlane);
            if (depth + worldRadius < nearPlane ||
                depth - worldRadius > farPlane) return;

            float halfHeight = 0.0f;
            if (impl_->camera.orthographicProjection) {
                halfHeight = std::max(
                    impl_->camera.orthographicHeight, 0.001f) * 0.5f;
            } else {
                const float fov = std::clamp(
                    impl_->camera.verticalFovRadians, 0.01f, 3.13f);
                halfHeight = std::max(depth, 0.0f) * std::tan(fov * 0.5f);
            }
            const float halfWidth = halfHeight *
                std::max(impl_->camera.aspectRatio, 0.001f);
            const float edgePadding = worldRadius * 1.25f;
            if (std::abs(dot(toCenter, right)) > halfWidth + edgePadding ||
                std::abs(dot(toCenter, cameraUp)) > halfHeight + edgePadding) {
                return;
            }
        }
    }

    drawMesh(found->second, transform);
}

std::size_t Renderer3D::getModelPartCount(ModelHandle handle) const noexcept {
    if (impl_ == nullptr || handle == 0) return 0;
    const auto model = impl_->models.find(handle);
    if (model == impl_->models.end()) return 0;
    const auto mesh = impl_->meshes.find(model->second);
    return mesh == impl_->meshes.end() ? 0 : mesh->second.submeshes.size();
}

bool Renderer3D::getModelPartInfo(
    ModelHandle handle, std::size_t partIndex, ModelPartInfo3D& output) const {
    if (impl_ == nullptr || handle == 0) return false;
    const auto model = impl_->models.find(handle);
    if (model == impl_->models.end()) return false;
    const auto mesh = impl_->meshes.find(model->second);
    if (mesh == impl_->meshes.end() || partIndex >= mesh->second.submeshes.size()) return false;
    const GpuSubmesh& submesh = mesh->second.submeshes[partIndex];
    output.name = submesh.name;
    output.materialName = submesh.materialName;
    output.material = submesh.materialIndex < mesh->second.materials.size()
        ? mesh->second.materials[submesh.materialIndex] : Material3D{};
    return true;
}

bool Renderer3D::setModelPartMaterial(
    ModelHandle handle, std::size_t partIndex, const Material3D& material) noexcept {
    if (impl_ == nullptr || handle == 0) return false;
    const auto model = impl_->models.find(handle);
    if (model == impl_->models.end()) return false;
    const auto mesh = impl_->meshes.find(model->second);
    if (mesh == impl_->meshes.end() || partIndex >= mesh->second.submeshes.size()) return false;
    const std::uint32_t materialIndex = mesh->second.submeshes[partIndex].materialIndex;
    if (materialIndex >= mesh->second.materials.size()) return false;
    mesh->second.materials[materialIndex] = material;
    (void)impl_->resolveMaterialTexture(material.baseColorTexture, true, impl_->materialFallbackWhite);
    (void)impl_->resolveMaterialTexture(material.normalTexture, false, impl_->materialFallbackNormal, true);
    (void)impl_->resolveMaterialTexture(material.metallicRoughnessTexture, false, impl_->materialFallbackWhite);
    (void)impl_->resolveMaterialTexture(material.occlusionTexture, false, impl_->materialFallbackWhite);
    (void)impl_->resolveMaterialTexture(material.emissiveTexture, true, impl_->materialFallbackBlack);
    (void)impl_->resolveMaterialTexture(material.roughnessTexture, false, impl_->materialFallbackWhite);
    (void)impl_->resolveMaterialTexture(material.heightTexture, false, impl_->materialFallbackWhite);
    return true;
}

TextureHandle Renderer3D::createUiTexture(const std::string& path) {
    if (!isReady() || path.empty() || impl_->uiSampler == nullptr) return 0;
    SDL_GPUTexture* texture = loadMaterialTexture(
        impl_->device, makeTextureSource(path), false, false, 0U);
    if (texture == nullptr) return 0;
    const TextureHandle handle = impl_->nextTextureHandle++;
    impl_->uiTextures.emplace(handle, texture);
    return handle;
}

TextureHandle Renderer3D::createUiTextureFromRGBA(
    const std::uint8_t* pixels, std::uint32_t width, std::uint32_t height,
    std::uint32_t rowPitch) {
    const std::uint64_t minimumRowPitch =
        static_cast<std::uint64_t>(width) * 4ULL;
    if (!isReady() || pixels == nullptr || width == 0 || height == 0 ||
        minimumRowPitch > std::numeric_limits<Uint32>::max() ||
        static_cast<std::uint64_t>(rowPitch) < minimumRowPitch) return 0;
    const std::uint64_t byteCount64 =
        static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) * 4ULL;
    if (byteCount64 > std::numeric_limits<Uint32>::max()) return 0;
    const Uint32 byteCount = static_cast<Uint32>(byteCount64);

    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER;
    textureInfo.width = width;
    textureInfo.height = height;
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = 1;
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    SDL_GPUTexture* texture = SDL_CreateGPUTexture(impl_->device, &textureInfo);
    if (texture == nullptr) return 0;

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = byteCount;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(impl_->device, &transferInfo);
    if (transfer == nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(impl_->device, transfer, false));
    if (mapped == nullptr) {
        SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }
    const std::size_t rowBytes = static_cast<std::size_t>(width) * 4U;
    for (std::uint32_t row = 0; row < height; ++row) {
        std::memcpy(mapped + static_cast<std::size_t>(row) * rowBytes,
            pixels + static_cast<std::size_t>(row) * rowPitch, rowBytes);
    }
    SDL_UnmapGPUTransferBuffer(impl_->device, transfer);

    SDL_GPUCommandBuffer* command = SDL_AcquireGPUCommandBuffer(impl_->device);
    if (command == nullptr) {
        SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }
    SDL_GPUCopyPass* copyPass = SDL_BeginGPUCopyPass(command);
    if (copyPass == nullptr) {
        SDL_CancelGPUCommandBuffer(command);
        SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }
    SDL_GPUTextureTransferInfo source{};
    source.transfer_buffer = transfer;
    source.offset = 0;
    source.pixels_per_row = width;
    source.rows_per_layer = height;
    SDL_GPUTextureRegion destination{};
    destination.texture = texture;
    destination.mip_level = 0;
    destination.layer = 0;
    destination.x = destination.y = destination.z = 0;
    destination.w = width;
    destination.h = height;
    destination.d = 1;
    SDL_UploadToGPUTexture(copyPass, &source, &destination, false);
    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
    if (!submitted) {
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }

    const TextureHandle handle = impl_->nextTextureHandle++;
    impl_->uiTextures.emplace(handle, texture);
    return handle;
}

TextureHandle Renderer3D::createWorldTexture(const std::string& path) {
    if (!isReady() || path.empty()) return 0;
    SDL_GPUTexture* texture = loadMaterialTexture(
        impl_->device, makeTextureSource(path), false, false, 0U);
    if (texture == nullptr) return 0;
    const TextureHandle handle = impl_->nextTextureHandle++;
    impl_->worldTextures.emplace(handle, texture);
    return handle;
}

TextureHandle Renderer3D::createWorldTextureFromMemory(
    const std::uint8_t* encodedBytes, std::size_t encodedSize) {
    if (!isReady() || encodedBytes == nullptr || encodedSize == 0 ||
        encodedSize > static_cast<std::size_t>(std::numeric_limits<int>::max())) return 0;
    auto ownedBytes = std::make_shared<std::vector<std::uint8_t>>(
        encodedBytes, encodedBytes + encodedSize);
    TextureSource3D source;
    source.encodedBytes = std::move(ownedBytes);
    SDL_GPUTexture* texture = loadMaterialTexture(
        impl_->device, source, false, false, 0U);
    if (texture == nullptr) return 0;
    const TextureHandle handle = impl_->nextTextureHandle++;
    impl_->worldTextures.emplace(handle, texture);
    return handle;
}

void Renderer3D::destroyUiTexture(TextureHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr) return;
    const auto found = impl_->uiTextures.find(handle);
    if (found == impl_->uiTextures.end()) return;
    if (found->second != nullptr) SDL_ReleaseGPUTexture(impl_->device, found->second);
    impl_->uiTextures.erase(found);
}

void Renderer3D::destroyWorldTexture(TextureHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr) return;
    const auto found = impl_->worldTextures.find(handle);
    if (found == impl_->worldTextures.end()) return;
    if (found->second != nullptr) SDL_ReleaseGPUTexture(impl_->device, found->second);
    impl_->worldTextures.erase(found);
}

bool Renderer3D::loadPbrTextureSet(
    const PbrTextureSetPaths3D& paths, PbrTextureSet3D& output, std::string* error) {
    output = {};
    if (error != nullptr) error->clear();
    if (!isReady()) {
        if (error != nullptr) *error = "Renderer is not ready.";
        return false;
    }
    if (!paths.clearcoat.empty() || !paths.clearcoatRoughness.empty() ||
        !paths.clearcoatNormal.empty()) {
        if (error != nullptr) *error = "Clearcoat textures are not supported by this material pipeline.";
        return false;
    }
    const auto assign = [](const std::string& path, TextureSource3D& destination) {
        if (path.empty()) return true;
        destination.path = path;
        return true;
    };
    if (!assign(paths.baseColor, output.baseColor) ||
        !assign(paths.normal, output.normal) ||
        !assign(paths.roughness, output.roughness) ||
        !assign(paths.ambientOcclusion, output.ambientOcclusion) ||
        !assign(paths.metallicRoughness, output.metallicRoughness) ||
        !assign(paths.emissive, output.emissive) ||
        !assign(paths.height, output.height)) {
        output = {};
        if (error != nullptr) *error = "Invalid PBR texture path.";
        return false;
    }

    // Decode and upload every requested PBR image during asset preparation,
    // before a render pass is active. This avoids first-frame stalls and
    // prevents texture-copy submissions from being triggered by draw calls.
    const auto prepareTexture = [&](const TextureSource3D& source, bool srgb,
                                    SDL_GPUTexture* fallback, bool normalMap,
                                    const char* slotName) {
        if (source.empty()) return true;
        SDL_GPUTexture* texture = impl_->resolveMaterialTexture(
            source, srgb, fallback, normalMap);
        if (texture != nullptr && texture != fallback) return true;

        const std::string message = std::string("Could not decode/upload PBR ") +
            slotName + " texture: " + source.path;
        if (error != nullptr) *error = message;
        std::cerr << "[Renderer3D][PBR TEXTURE FAILED] " << message << '\n';
        return false;
    };

    if (!prepareTexture(output.baseColor, true, impl_->materialFallbackWhite,
                        false, "base-color") ||
        !prepareTexture(output.normal, false, impl_->materialFallbackNormal,
                        true, "normal") ||
        !prepareTexture(output.roughness, false, impl_->materialFallbackWhite,
                        false, "roughness") ||
        !prepareTexture(output.ambientOcclusion, false, impl_->materialFallbackWhite,
                        false, "ambient-occlusion") ||
        !prepareTexture(output.metallicRoughness, false, impl_->materialFallbackWhite,
                        false, "metallic-roughness") ||
        !prepareTexture(output.emissive, true, impl_->materialFallbackBlack,
                        false, "emissive") ||
        !prepareTexture(output.height, false, impl_->materialFallbackWhite,
                        false, "height")) {
        output = {};
        return false;
    }
    return true;
}

void Renderer3D::destroyPbrTextureSet(PbrTextureSet3D& textures) noexcept {
    textures = {};
}

void Renderer3D::drawPbrTexturedMesh(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material,
    const PbrTextureSet3D& textures) noexcept {
    Material3D textured = material;
    if (!textures.baseColor.empty()) textured.baseColorTexture = textures.baseColor;
    if (!textures.normal.empty()) textured.normalTexture = textures.normal;
    if (!textures.roughness.empty()) textured.roughnessTexture = textures.roughness;
    if (!textures.ambientOcclusion.empty()) textured.occlusionTexture = textures.ambientOcclusion;
    if (!textures.metallicRoughness.empty()) textured.metallicRoughnessTexture = textures.metallicRoughness;
    if (!textures.emissive.empty()) textured.emissiveTexture = textures.emissive;
    if (!textures.height.empty()) textured.heightTexture = textures.height;
    drawMesh(mesh, transform, textured);
}

void Renderer3D::drawTexturedMeshOverlay(
    MeshHandle mesh, const Transform3D& transform, TextureHandle texture,
    const Vec3& tint, float opacity) noexcept {
    if (!isReady() || !impl_->frameActive || impl_->uiPipeline == nullptr ||
        impl_->uiSampler == nullptr) return;
    const auto meshIt = impl_->meshes.find(mesh);
    const auto textureIt = impl_->uiTextures.find(texture);
    if (meshIt == impl_->meshes.end() || textureIt == impl_->uiTextures.end() ||
        meshIt->second.vertexBuffer == nullptr || textureIt->second == nullptr) return;

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->uiPipeline);
    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    VertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));
    const float tintUniforms[4] = {tint.x, tint.y, tint.z, std::clamp(opacity, 0.0f, 1.0f)};
    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, tintUniforms, static_cast<Uint32>(sizeof(tintUniforms)));
    SDL_GPUBufferBinding vertexBinding{};
    vertexBinding.buffer = meshIt->second.vertexBuffer;
    vertexBinding.offset = 0;
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &vertexBinding, 1);
    SDL_GPUTextureSamplerBinding textureBinding{};
    textureBinding.texture = textureIt->second;
    textureBinding.sampler = impl_->uiSampler;
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, &textureBinding, 1);
    SDL_DrawGPUPrimitives(impl_->renderPass, meshIt->second.vertexCount, 1, 0, 0);
}

void Renderer3D::setCamera(const Camera3D& camera) noexcept {
    if (impl_ != nullptr) impl_->camera = camera;
    if (impl_ != nullptr && impl_->height > 0) {
        impl_->camera.aspectRatio = static_cast<float>(impl_->width) /
            static_cast<float>(impl_->height);
    }
}

bool Renderer3D::setEnvironmentMap(
    const std::string& path, float intensity, std::string* error) {
    if (!isReady() || !std::isfinite(intensity) || intensity < 0.0f) {
        if (error != nullptr) *error = "Renderer is not ready or environment intensity is invalid.";
        return false;
    }
    GpuEnvironmentMap3D candidate;
    if (!createGpuEnvironmentMap(impl_->device, path, candidate, error)) return false;
    if (impl_->environmentMap.texture != nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, impl_->environmentMap.texture);
    }
    impl_->environmentMap = std::move(candidate);
    impl_->environmentIntensity = intensity;
    return true;
}

bool Renderer3D::setEnvironmentMapFromPixels(
    const float* rgbaPixels, std::uint32_t width, std::uint32_t height,
    float intensity, std::string* error) {
    if (error != nullptr) error->clear();
    if (!isReady() || rgbaPixels == nullptr || width == 0 || height == 0 ||
        !std::isfinite(intensity) || intensity < 0.0f) {
        if (error != nullptr) *error =
            "Renderer, environment pixels, dimensions, or intensity are invalid.";
        return false;
    }
    GpuEnvironmentMap3D candidate;
    if (!createGpuEnvironmentMapFromPixels(
            impl_->device, rgbaPixels, width, height, candidate, error)) {
        return false;
    }
    if (impl_->environmentMap.texture != nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, impl_->environmentMap.texture);
    }
    impl_->environmentMap = std::move(candidate);
    impl_->environmentIntensity = intensity;
    return true;
}

void Renderer3D::clearEnvironmentMap() noexcept {
    if (impl_ == nullptr) return;
    if (impl_->device != nullptr && impl_->environmentMap.texture != nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, impl_->environmentMap.texture);
    }
    impl_->environmentMap = {};
    impl_->environmentIntensity = 1.0f;
}

ReflectionProbeHandle3D Renderer3D::addReflectionProbe(
    const ReflectionProbeDesc3D& description, std::string* error) {
    if (!isReady() || description.environmentMapPath.empty() ||
        !std::isfinite(description.center.x) || !std::isfinite(description.center.y) ||
        !std::isfinite(description.center.z) ||
        !std::isfinite(description.extents.x) || !std::isfinite(description.extents.y) ||
        !std::isfinite(description.extents.z) ||
        description.extents.x <= 0.0f || description.extents.y <= 0.0f ||
        description.extents.z <= 0.0f ||
        !std::isfinite(description.blendDistance) || description.blendDistance < 0.0f ||
        !std::isfinite(description.intensity) || description.intensity < 0.0f) {
        if (error != nullptr) *error = "Reflection probe descriptor is invalid.";
        return 0;
    }
    auto slot = std::find_if(
        impl_->reflectionProbes.begin(), impl_->reflectionProbes.end(),
        [](const GpuReflectionProbe3D& probe) { return probe.handle == 0; });
    if (slot == impl_->reflectionProbes.end()) {
        if (error != nullptr) *error = "The maximum number of reflection probes is already active.";
        return 0;
    }

    GpuEnvironmentMap3D environment;
    if (!createGpuEnvironmentMap(
            impl_->device, description.environmentMapPath, environment, error)) {
        return 0;
    }
    ReflectionProbeHandle3D handle = impl_->nextReflectionProbeHandle++;
    if (handle == 0) handle = impl_->nextReflectionProbeHandle++;
    slot->handle = handle;
    slot->environment = std::move(environment);
    slot->center = description.center;
    slot->extents = description.extents;
    slot->blendDistance = description.blendDistance;
    slot->intensity = description.intensity;
    return handle;
}

bool Renderer3D::removeReflectionProbe(ReflectionProbeHandle3D handle) noexcept {
    if (impl_ == nullptr || handle == 0) return false;
    const auto found = std::find_if(
        impl_->reflectionProbes.begin(), impl_->reflectionProbes.end(),
        [handle](const GpuReflectionProbe3D& probe) { return probe.handle == handle; });
    if (found == impl_->reflectionProbes.end()) return false;
    if (impl_->device != nullptr && found->environment.texture != nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, found->environment.texture);
    }
    const auto lastActive = std::find_if(
        impl_->reflectionProbes.rbegin(), impl_->reflectionProbes.rend(),
        [](const GpuReflectionProbe3D& probe) { return probe.handle != 0; });
    if (lastActive != impl_->reflectionProbes.rend() &&
        &*lastActive != &*found) {
        *found = std::move(*lastActive);
        *lastActive = {};
    } else {
        *found = {};
    }
    return true;
}

void Renderer3D::setLights(const std::vector<LocalLight3D>& lights) noexcept {
    if (impl_ == nullptr) return;
    impl_->localLightCount = static_cast<Uint32>(
        std::min(lights.size(), MaxLocalLights3D));
    for (Uint32 i = 0; i < impl_->localLightCount; ++i) {
        LocalLight3D light = lights[i];
        light.color = {
            std::isfinite(light.color.x) ? std::max(0.0f, light.color.x) : 0.0f,
            std::isfinite(light.color.y) ? std::max(0.0f, light.color.y) : 0.0f,
            std::isfinite(light.color.z) ? std::max(0.0f, light.color.z) : 0.0f
        };
        light.intensity = std::isfinite(light.intensity)
            ? std::clamp(light.intensity, 0.0f, 100000.0f) : 0.0f;
        light.range = std::isfinite(light.range)
            ? std::clamp(light.range, 0.01f, 100000.0f) : 0.01f;
        if (!std::isfinite(light.position.x) || !std::isfinite(light.position.y) ||
            !std::isfinite(light.position.z)) {
            light.position = {};
        }
        if (!std::isfinite(light.direction.x) ||
            !std::isfinite(light.direction.y) ||
            !std::isfinite(light.direction.z)) {
            light.direction = {0.0f, -1.0f, 0.0f};
        } else {
            light.direction = light.direction.normalized();
            if (light.direction.lengthSquared() < 1.0e-8f) {
                light.direction = {0.0f, -1.0f, 0.0f};
            }
        }
        light.innerConeCos = std::isfinite(light.innerConeCos)
            ? std::clamp(light.innerConeCos, -1.0f, 1.0f) : 0.90f;
        light.outerConeCos = std::isfinite(light.outerConeCos)
            ? std::clamp(light.outerConeCos, -1.0f, 1.0f) : 0.80f;
        if (light.innerConeCos < light.outerConeCos) {
            std::swap(light.innerConeCos, light.outerConeCos);
        }
        // smoothstep requires the outer edge to be strictly below the inner edge.
        if (light.innerConeCos <= light.outerConeCos) {
            const float midpoint = 0.5f * (light.innerConeCos + light.outerConeCos);
            light.innerConeCos = std::min(1.0f, midpoint + 0.0005f);
            light.outerConeCos = std::max(-1.0f, midpoint - 0.0005f);
        }
        impl_->localLights[i] = light;
    }
}


bool Renderer3D::beginDirectionalShadowPass(
    const Vec3& requestedLightDirection, float shadowDistance,
    std::uint32_t resolution) {
    if (!isReady() || !impl_->frameActive || impl_->renderPass == nullptr ||
        impl_->shadowPipeline == nullptr || impl_->shadowSampler == nullptr ||
        impl_->shadowColorFormat == SDL_GPU_TEXTUREFORMAT_INVALID ||
        impl_->shadowPassActive || !std::isfinite(requestedLightDirection.x) ||
        !std::isfinite(requestedLightDirection.y) ||
        !std::isfinite(requestedLightDirection.z) ||
        !std::isfinite(shadowDistance) || shadowDistance < 10.0f ||
        resolution < 256U || resolution > 8192U) {
        return false;
    }

    Vec3 lightDirection = requestedLightDirection.normalized();
    if (lightDirection.lengthSquared() < 1.0e-8f) return false;

    const Vec3 cameraForward =
        (impl_->camera.target - impl_->camera.position).normalized();
    if (cameraForward.lengthSquared() < 1.0e-8f) return false;
    const Vec3 center = impl_->camera.position +
        cameraForward * (shadowDistance * 0.45f);
    const Vec3 lightUp = std::abs(dot(lightDirection, Vec3{0.0f, 1.0f, 0.0f})) > 0.97f
        ? Vec3{0.0f, 0.0f, 1.0f} : Vec3{0.0f, 1.0f, 0.0f};
    float halfHeight = impl_->camera.orthographicProjection
        ? std::max(impl_->camera.orthographicHeight * 0.5f, 1.0f)
        : shadowDistance *
            std::tan(std::clamp(impl_->camera.verticalFovRadians, 0.05f, 2.8f) * 0.5f);
    halfHeight = std::max(halfHeight * 1.12f + 2.0f, 4.0f);
    const float aspect = std::max(impl_->camera.aspectRatio, 0.25f);
    const float halfWidth = halfHeight * aspect;

    // Snap the light-space center to shadow texels to prevent camera-motion shimmer.
    const Vec3 lightForward = -lightDirection;
    const Vec3 lightRight = cross(lightForward, lightUp).normalized();
    const Vec3 lightCameraUp = cross(lightRight, lightForward).normalized();
    const float worldUnitsPerTexelX =
        (2.0f * halfWidth) / static_cast<float>(resolution);
    const float worldUnitsPerTexelY =
        (2.0f * halfHeight) / static_cast<float>(resolution);
    const float centerRight = dot(center, lightRight);
    const float centerUp = dot(center, lightCameraUp);
    const float snappedRight =
        std::round(centerRight / worldUnitsPerTexelX) * worldUnitsPerTexelX;
    const float snappedUp =
        std::round(centerUp / worldUnitsPerTexelY) * worldUnitsPerTexelY;
    const Vec3 snappedCenter = center +
        lightRight * (snappedRight - centerRight) +
        lightCameraUp * (snappedUp - centerUp);
    const Vec3 lightEye = snappedCenter + lightDirection * shadowDistance;
    const Mat4 lightView = Mat4::lookAt(lightEye, snappedCenter, lightUp);
    const Mat4 lightProjection = Mat4::orthographic(
        -halfWidth, halfWidth, -halfHeight, halfHeight,
        0.1f, shadowDistance * 2.5f + 50.0f);
    impl_->shadowLightViewProjection = lightProjection * lightView;
    impl_->shadowMapAvailable = false;

    const auto resumeMainPass = [&]() -> bool {
        SDL_GPUColorTargetInfo colorTarget{};
        colorTarget.texture = impl_->swapchainTexture;
        colorTarget.load_op = SDL_GPU_LOADOP_LOAD;
        colorTarget.store_op = SDL_GPU_STOREOP_STORE;

        SDL_GPUDepthStencilTargetInfo depthTarget{};
        depthTarget.texture = impl_->depthTexture;
        depthTarget.load_op = SDL_GPU_LOADOP_LOAD;
        depthTarget.store_op = SDL_GPU_STOREOP_STORE;
        depthTarget.stencil_load_op = SDL_GPU_LOADOP_DONT_CARE;
        depthTarget.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE;

        impl_->renderPass = SDL_BeginGPURenderPass(
            impl_->commandBuffer, &colorTarget, 1, &depthTarget);
        if (impl_->renderPass == nullptr) {
            std::cerr << "[Renderer3D] Could not resume the scene pass after shadows: "
                      << SDL_GetError() << '\n';
            SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
            impl_->commandBuffer = nullptr;
            impl_->swapchainTexture = nullptr;
            impl_->frameActive = false;
            return false;
        }
        SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->pipeline);
        SDL_GPUViewport viewport{};
        viewport.x = 0.0f;
        viewport.y = 0.0f;
        viewport.w = static_cast<float>(impl_->width);
        viewport.h = static_cast<float>(impl_->height);
        viewport.min_depth = 0.0f;
        viewport.max_depth = 1.0f;
        SDL_SetGPUViewport(impl_->renderPass, &viewport);
        return true;
    };

    // Preserve the already-rendered sky and cleared scene depth before switching
    // to the shadow-map render targets.
    SDL_EndGPURenderPass(impl_->renderPass);
    impl_->renderPass = nullptr;

    const SDL_GPUTextureUsageFlags shadowUsage =
        SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    if (!SDL_GPUTextureSupportsFormat(
            impl_->device, impl_->shadowColorFormat,
            SDL_GPU_TEXTURETYPE_2D, shadowUsage) ||
        !SDL_GPUTextureSupportsFormat(
            impl_->device, SDL_GPU_TEXTUREFORMAT_D32_FLOAT,
            SDL_GPU_TEXTURETYPE_2D, SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET)) {
        std::cerr << "[Renderer3D] This GPU does not support the requested shadow-map formats.\n";
        (void)resumeMainPass();
        return false;
    }

    if (impl_->shadowMapResolution != resolution ||
        impl_->shadowColorTexture == nullptr || impl_->shadowDepthTexture == nullptr) {
        SDL_GPUTextureCreateInfo colorInfo{};
        colorInfo.type = SDL_GPU_TEXTURETYPE_2D;
        colorInfo.format = impl_->shadowColorFormat;
        colorInfo.usage = shadowUsage;
        colorInfo.width = resolution;
        colorInfo.height = resolution;
        colorInfo.layer_count_or_depth = 1;
        colorInfo.num_levels = 1;
        colorInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
        SDL_GPUTexture* newColor = SDL_CreateGPUTexture(impl_->device, &colorInfo);

        SDL_GPUTextureCreateInfo depthInfo{};
        depthInfo.type = SDL_GPU_TEXTURETYPE_2D;
        depthInfo.format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
        depthInfo.usage = SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET;
        depthInfo.width = resolution;
        depthInfo.height = resolution;
        depthInfo.layer_count_or_depth = 1;
        depthInfo.num_levels = 1;
        depthInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
        SDL_GPUTexture* newDepth = SDL_CreateGPUTexture(impl_->device, &depthInfo);

        if (newColor == nullptr || newDepth == nullptr) {
            if (newColor != nullptr) SDL_ReleaseGPUTexture(impl_->device, newColor);
            if (newDepth != nullptr) SDL_ReleaseGPUTexture(impl_->device, newDepth);
            std::cerr << "[Renderer3D] Could not allocate directional shadow targets: "
                      << SDL_GetError() << '\n';
            (void)resumeMainPass();
            return false;
        }
        if (impl_->shadowColorTexture != nullptr)
            SDL_ReleaseGPUTexture(impl_->device, impl_->shadowColorTexture);
        if (impl_->shadowDepthTexture != nullptr)
            SDL_ReleaseGPUTexture(impl_->device, impl_->shadowDepthTexture);
        impl_->shadowColorTexture = newColor;
        impl_->shadowDepthTexture = newDepth;
        impl_->shadowMapResolution = resolution;
    }

    SDL_GPUColorTargetInfo shadowColorTarget{};
    shadowColorTarget.texture = impl_->shadowColorTexture;
    shadowColorTarget.clear_color = {1.0f, 1.0f, 1.0f, 1.0f};
    shadowColorTarget.load_op = SDL_GPU_LOADOP_CLEAR;
    shadowColorTarget.store_op = SDL_GPU_STOREOP_STORE;

    SDL_GPUDepthStencilTargetInfo shadowDepthTarget{};
    shadowDepthTarget.texture = impl_->shadowDepthTexture;
    shadowDepthTarget.clear_depth = 1.0f;
    shadowDepthTarget.load_op = SDL_GPU_LOADOP_CLEAR;
    shadowDepthTarget.store_op = SDL_GPU_STOREOP_DONT_CARE;
    shadowDepthTarget.stencil_load_op = SDL_GPU_LOADOP_DONT_CARE;
    shadowDepthTarget.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE;

    impl_->renderPass = SDL_BeginGPURenderPass(
        impl_->commandBuffer, &shadowColorTarget, 1, &shadowDepthTarget);
    if (impl_->renderPass == nullptr) {
        std::cerr << "[Renderer3D] Could not begin directional shadow pass: "
                  << SDL_GetError() << '\n';
        (void)resumeMainPass();
        return false;
    }

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->shadowPipeline);
    SDL_GPUViewport viewport{};
    viewport.x = 0.0f;
    viewport.y = 0.0f;
    viewport.w = static_cast<float>(resolution);
    viewport.h = static_cast<float>(resolution);
    viewport.min_depth = 0.0f;
    viewport.max_depth = 1.0f;
    SDL_SetGPUViewport(impl_->renderPass, &viewport);
    impl_->shadowPassActive = true;
    return true;
}

void Renderer3D::drawShadowMesh(
    MeshHandle mesh, const Transform3D& transform) noexcept {
    if (!isReady() || !impl_->frameActive || !impl_->shadowPassActive ||
        impl_->renderPass == nullptr || impl_->shadowPipeline == nullptr) return;
    const auto found = impl_->meshes.find(mesh);
    if (found == impl_->meshes.end() || found->second.vertexBuffer == nullptr) return;
    const GpuMesh& gpuMesh = found->second;
    const Mat4 model = transform.matrix();

    const auto drawSubmesh = [&](const GpuSubmesh& submesh) {
        Material3D fallback;
        const Material3D& material = submesh.materialIndex < gpuMesh.materials.size()
            ? gpuMesh.materials[submesh.materialIndex] : fallback;
        // Alpha-blended surfaces do not have a stable opaque shadow silhouette.
        // Alpha-mask materials preserve their cutout using the base-color alpha.
        if (material.alphaMode == MaterialAlphaMode3D::Blend ||
            submesh.vertexCount == 0) return;

        ShadowVertexUniforms vertexUniforms{};
        std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
        std::memcpy(vertexUniforms.lightViewProjection,
            impl_->shadowLightViewProjection.data(),
            sizeof(vertexUniforms.lightViewProjection));

        ShadowFragmentUniforms fragmentUniforms{};
        fragmentUniforms.alphaParameters[0] =
            material.alphaMode == MaterialAlphaMode3D::Mask ? 1.0f : 0.0f;
        fragmentUniforms.alphaParameters[1] =
            std::clamp(material.alphaCutoff, 0.0f, 1.0f);
        fragmentUniforms.alphaParameters[2] =
            std::clamp(material.baseColorAlpha, 0.0f, 1.0f);
        const TextureTransform3D& uvTransform = material.baseColorTextureTransform;
        fragmentUniforms.uvScaleOffset[0] = uvTransform.scale.x;
        fragmentUniforms.uvScaleOffset[1] = uvTransform.scale.y;
        fragmentUniforms.uvScaleOffset[2] = uvTransform.offset.x;
        fragmentUniforms.uvScaleOffset[3] = uvTransform.offset.y;
        fragmentUniforms.uvRotation[0] = std::sin(uvTransform.rotation);
        fragmentUniforms.uvRotation[1] = std::cos(uvTransform.rotation);

        SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->shadowPipeline);
        SDL_PushGPUVertexUniformData(
            impl_->commandBuffer, 0, &vertexUniforms,
            static_cast<Uint32>(sizeof(vertexUniforms)));
        SDL_PushGPUFragmentUniformData(
            impl_->commandBuffer, 0, &fragmentUniforms,
            static_cast<Uint32>(sizeof(fragmentUniforms)));

        SDL_GPUTextureSamplerBinding baseColorBinding{};
        baseColorBinding.texture = impl_->resolveMaterialTexture(
            material.baseColorTexture, true, impl_->materialFallbackWhite);
        baseColorBinding.sampler = impl_->materialSampler;
        SDL_BindGPUFragmentSamplers(
            impl_->renderPass, 0, &baseColorBinding, 1);

        SDL_GPUBufferBinding vertexBinding{};
        vertexBinding.buffer = gpuMesh.vertexBuffer;
        vertexBinding.offset = 0;
        SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &vertexBinding, 1);
        SDL_DrawGPUPrimitives(
            impl_->renderPass, submesh.vertexCount, 1, submesh.firstVertex, 0);
    };

    if (gpuMesh.submeshes.empty()) {
        GpuSubmesh wholeMesh{};
        wholeMesh.vertexCount = gpuMesh.vertexCount;
        drawSubmesh(wholeMesh);
        return;
    }
    for (const GpuSubmesh& submesh : gpuMesh.submeshes) drawSubmesh(submesh);
}

void Renderer3D::drawShadowModel(
    ModelHandle model, const Transform3D& transform) noexcept {
    if (!isReady() || model == 0 || !impl_->shadowPassActive) return;
    const auto found = impl_->models.find(model);
    if (found == impl_->models.end()) return;
    drawShadowMesh(found->second, transform);
}

bool Renderer3D::endDirectionalShadowPass() noexcept {
    if (impl_ == nullptr || !impl_->shadowPassActive ||
        !impl_->frameActive || impl_->renderPass == nullptr) return false;

    SDL_EndGPURenderPass(impl_->renderPass);
    impl_->renderPass = nullptr;
    impl_->shadowPassActive = false;

    SDL_GPUColorTargetInfo colorTarget{};
    colorTarget.texture = impl_->swapchainTexture;
    colorTarget.load_op = SDL_GPU_LOADOP_LOAD;
    colorTarget.store_op = SDL_GPU_STOREOP_STORE;

    SDL_GPUDepthStencilTargetInfo depthTarget{};
    depthTarget.texture = impl_->depthTexture;
    depthTarget.load_op = SDL_GPU_LOADOP_LOAD;
    depthTarget.store_op = SDL_GPU_STOREOP_STORE;
    depthTarget.stencil_load_op = SDL_GPU_LOADOP_DONT_CARE;
    depthTarget.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE;

    impl_->renderPass = SDL_BeginGPURenderPass(
        impl_->commandBuffer, &colorTarget, 1, &depthTarget);
    if (impl_->renderPass == nullptr) {
        std::cerr << "[Renderer3D] Could not restore the scene pass after shadows: "
                  << SDL_GetError() << '\n';
        SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
        impl_->swapchainTexture = nullptr;
        impl_->frameActive = false;
        impl_->shadowMapAvailable = false;
        return false;
    }

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->pipeline);
    SDL_GPUViewport viewport{};
    viewport.x = 0.0f;
    viewport.y = 0.0f;
    viewport.w = static_cast<float>(impl_->width);
    viewport.h = static_cast<float>(impl_->height);
    viewport.min_depth = 0.0f;
    viewport.max_depth = 1.0f;
    SDL_SetGPUViewport(impl_->renderPass, &viewport);
    impl_->shadowMapAvailable = true;
    return true;
}

void Renderer3D::drawSky(
    float elapsedSeconds, const Vec3& requestedSunDirection) noexcept {
    if (!isReady() || !impl_->frameActive || impl_->skyPipeline == nullptr) return;

    const Vec3 forward = (impl_->camera.target - impl_->camera.position).normalized();
    const Vec3 worldUp{0.0f, 1.0f, 0.0f};
    // Keep the sky basis aligned with the engine's world-up camera basis.
    // The engine clamps pitch to 85 degrees, so this horizontal axis is stable.
    const Vec3 right = cross(forward, worldUp).normalized();
    const Vec3 up = cross(right, forward).normalized();
    Vec3 sunDirection = requestedSunDirection.normalized();
    if (sunDirection.lengthSquared() < 1.0e-8f) {
        sunDirection = impl_->sunDirection;
    } else {
        impl_->sunDirection = sunDirection;
    }

    SkyUniforms uniforms{};
    uniforms.cameraPosition[0] = impl_->camera.position.x;
    uniforms.cameraPosition[1] = impl_->camera.position.y;
    uniforms.cameraPosition[2] = impl_->camera.position.z;
    uniforms.cameraForward[0] = forward.x;
    uniforms.cameraForward[1] = forward.y;
    uniforms.cameraForward[2] = forward.z;
    uniforms.cameraRight[0] = right.x;
    uniforms.cameraRight[1] = right.y;
    uniforms.cameraRight[2] = right.z;
    uniforms.cameraUp[0] = up.x;
    uniforms.cameraUp[1] = up.y;
    uniforms.cameraUp[2] = up.z;
    uniforms.sunDirection[0] = sunDirection.x;
    uniforms.sunDirection[1] = sunDirection.y;
    uniforms.sunDirection[2] = sunDirection.z;
    uniforms.cameraParameters[0] = impl_->camera.verticalFovRadians;
    uniforms.cameraParameters[1] = impl_->camera.aspectRatio;
    uniforms.cameraParameters[2] = elapsedSeconds;
    uniforms.cameraParameters[3] = 1.0f;

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->skyPipeline);
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, &uniforms, static_cast<Uint32>(sizeof(uniforms)));
    SDL_DrawGPUPrimitives(impl_->renderPass, 3, 1, 0, 0);
}

void Renderer3D::beginFrame(Color clearColor) noexcept {
    if (!isReady() || impl_->frameActive) return;
    impl_->commandBuffer = SDL_AcquireGPUCommandBuffer(impl_->device);
    if (impl_->commandBuffer == nullptr) {
        std::cerr << "[Renderer3D] Could not acquire Vulkan command buffer: "
                  << SDL_GetError() << '\n';
        return;
    }

    impl_->swapchainTexture = nullptr;
    Uint32 width = 0;
    Uint32 height = 0;
    if (!SDL_WaitAndAcquireGPUSwapchainTexture(
        impl_->commandBuffer, impl_->window, &impl_->swapchainTexture, &width, &height)) {
        std::cerr << "[Renderer3D] Could not acquire Vulkan swapchain texture: "
                  << SDL_GetError() << '\n';
        SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
        return;
    }
    if (impl_->swapchainTexture == nullptr || width == 0 || height == 0) {
        SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
        impl_->swapchainTexture = nullptr;
        return;
    }

    if (impl_->depthTexture == nullptr || impl_->width != width || impl_->height != height) {
        if (impl_->depthTexture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->depthTexture);
            impl_->depthTexture = nullptr;
        }

        SDL_GPUTextureCreateInfo depthInfo{};
        depthInfo.type = SDL_GPU_TEXTURETYPE_2D;
        depthInfo.format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
        depthInfo.usage = SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET;
        depthInfo.width = width;
        depthInfo.height = height;
        depthInfo.layer_count_or_depth = 1;
        depthInfo.num_levels = 1;
        depthInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
        impl_->depthTexture = SDL_CreateGPUTexture(impl_->device, &depthInfo);
        if (impl_->depthTexture == nullptr) {
            std::cerr << "[Renderer3D] Could not create Vulkan depth target: "
                      << SDL_GetError() << '\n';
            SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
            impl_->commandBuffer = nullptr;
            impl_->swapchainTexture = nullptr;
            return;
        }
        impl_->width = width;
        impl_->height = height;
        impl_->camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
    }

    SDL_GPUColorTargetInfo colorTarget{};
    colorTarget.texture = impl_->swapchainTexture;
    colorTarget.clear_color = {
        static_cast<float>(clearColor.r) / 255.0f,
        static_cast<float>(clearColor.g) / 255.0f,
        static_cast<float>(clearColor.b) / 255.0f,
        static_cast<float>(clearColor.a) / 255.0f
    };
    colorTarget.load_op = SDL_GPU_LOADOP_CLEAR;
    colorTarget.store_op = SDL_GPU_STOREOP_STORE;

    SDL_GPUDepthStencilTargetInfo depthTarget{};
    depthTarget.texture = impl_->depthTexture;
    depthTarget.clear_depth = 1.0f;
    depthTarget.load_op = SDL_GPU_LOADOP_CLEAR;
    depthTarget.store_op = SDL_GPU_STOREOP_STORE;
    depthTarget.stencil_load_op = SDL_GPU_LOADOP_DONT_CARE;
    depthTarget.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE;
    impl_->renderPass = SDL_BeginGPURenderPass(
        impl_->commandBuffer, &colorTarget, 1, &depthTarget);
    if (impl_->renderPass == nullptr) {
        std::cerr << "[Renderer3D] Could not begin Vulkan render pass: "
                  << SDL_GetError() << '\n';
        SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
        impl_->swapchainTexture = nullptr;
        return;
    }
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->pipeline);
    SDL_GPUViewport viewport{};
    viewport.x = 0.0f;
    viewport.y = 0.0f;
    viewport.w = static_cast<float>(width);
    viewport.h = static_cast<float>(height);
    viewport.min_depth = 0.0f;
    viewport.max_depth = 1.0f;
    SDL_SetGPUViewport(impl_->renderPass, &viewport);
    impl_->transparentDraws.clear();
    impl_->flushingTransparentDraws = false;
    impl_->shadowMapAvailable = false;
    impl_->shadowPassActive = false;
    impl_->frameActive = true;
}

void Renderer3D::drawMesh(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material) noexcept {
    if (!isReady() || !impl_->frameActive) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end()) return;
    drawMeshRange(mesh, transform, material, 0, it->second.vertexCount, false);
}

void Renderer3D::drawMesh(MeshHandle mesh, const Transform3D& transform) noexcept {
    if (!isReady() || !impl_->frameActive) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end()) return;
    for (const GpuSubmesh& submesh : it->second.submeshes) {
        Material3D fallback;
        const Material3D& material = submesh.materialIndex < it->second.materials.size()
            ? it->second.materials[submesh.materialIndex] : fallback;
        drawMeshRange(mesh, transform, material,
                      submesh.firstVertex, submesh.vertexCount, false);
    }
}

void Renderer3D::drawMeshRange(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material,
    std::uint32_t firstVertex, std::uint32_t vertexCount, bool overlay) noexcept {
    if (!isReady() || !impl_->frameActive || vertexCount == 0) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end() || it->second.vertexBuffer == nullptr ||
        static_cast<std::uint64_t>(firstVertex) + vertexCount > it->second.vertexCount) return;

    if (!overlay && material.alphaMode == MaterialAlphaMode3D::Blend &&
        !impl_->flushingTransparentDraws) {
        const Vec3 delta = transform.position - impl_->camera.position;
        PendingMaterialDraw pending{};
        pending.mesh = mesh;
        pending.transform = transform;
        pending.material = material;
        pending.firstVertex = firstVertex;
        pending.vertexCount = vertexCount;
        pending.distanceSquared = delta.lengthSquared();
        try {
            impl_->transparentDraws.push_back(std::move(pending));
            return;
        } catch (...) {
            // Preserve rendering if a transparent queue allocation fails.
            // The fallback is immediate and may not be correctly depth-sorted.
            std::cerr << "[Renderer3D] Transparent draw queue allocation failed; "
                         "drawing this submesh immediately.\n";
        }
    }

    SDL_GPUGraphicsPipeline* selectedPipeline = overlay
        ? impl_->overlayPipeline
        : (material.alphaMode == MaterialAlphaMode3D::Blend
            ? impl_->transparentPipeline : impl_->pipeline);
    if (selectedPipeline == nullptr) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, selectedPipeline);
    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();

    VertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));
    std::memcpy(vertexUniforms.lightViewProjection,
                impl_->shadowLightViewProjection.data(),
                sizeof(vertexUniforms.lightViewProjection));

    FragmentUniforms fragmentUniforms{};
    fragmentUniforms.baseColor[0] = material.baseColor.x;
    fragmentUniforms.baseColor[1] = material.baseColor.y;
    fragmentUniforms.baseColor[2] = material.baseColor.z;
    fragmentUniforms.baseColor[3] = std::clamp(material.baseColorAlpha, 0.0f, 1.0f);
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.cameraPosition[3] = 1.0f;
    fragmentUniforms.lightDirection[0] = -impl_->sunDirection.x;
    fragmentUniforms.lightDirection[1] = -impl_->sunDirection.y;
    fragmentUniforms.lightDirection[2] = -impl_->sunDirection.z;
    fragmentUniforms.lightDirection[3] = 0.0f;
    fragmentUniforms.materialParameters[0] = std::clamp(material.roughness, 0.045f, 1.0f);
    fragmentUniforms.materialParameters[1] = std::clamp(material.metallic, 0.0f, 1.0f);
    fragmentUniforms.materialParameters[2] = std::clamp(material.occlusionStrength, 0.0f, 1.0f);
    fragmentUniforms.materialParameters[3] = std::clamp(material.alphaCutoff, 0.0f, 1.0f);
    fragmentUniforms.emissive[0] = std::max(0.0f, material.emissiveFactor.x);
    fragmentUniforms.emissive[1] = std::max(0.0f, material.emissiveFactor.y);
    fragmentUniforms.emissive[2] = std::max(0.0f, material.emissiveFactor.z);
    fragmentUniforms.emissive[3] = std::max(0.0f, material.emissiveStrength);
    fragmentUniforms.materialOptions[0] = material.unlit ? 1.0f : 0.0f;
    fragmentUniforms.materialOptions[1] = std::isfinite(material.normalScale)
        ? std::max(0.0f, material.normalScale) : 1.0f;
    fragmentUniforms.materialOptions[2] =
        material.alphaMode == MaterialAlphaMode3D::Mask ? 1.0f :
        (material.alphaMode == MaterialAlphaMode3D::Blend ? 2.0f : 0.0f);
    fragmentUniforms.materialOptions[3] = material.doubleSided ? 1.0f : 0.0f;
    fragmentUniforms.opticalProperties[0] = std::clamp(material.transmission, 0.0f, 1.0f);
    fragmentUniforms.opticalProperties[1] = std::clamp(material.ior, 1.0f, 3.0f);
    fragmentUniforms.textureOptions[0] = material.roughnessTexture.empty() ? 0.0f : 1.0f;
    fragmentUniforms.textureOptions[1] = material.heightTexture.empty() ? 0.0f : 1.0f;
    fragmentUniforms.heightParameters[0] = std::isfinite(material.heightScale)
        ? std::max(0.0f, material.heightScale) : 0.0f;
    fragmentUniforms.environmentParameters[0] = impl_->environmentIntensity;
    fragmentUniforms.environmentParameters[1] =
        static_cast<float>(impl_->environmentMap.maxMipLevel);
    fragmentUniforms.environmentParameters[2] =
        impl_->environmentMap.texture != nullptr ? 1.0f : 0.0f;
    const auto copySH = [](float destination[9][4],
                           const std::array<std::array<float, 3>, 9>& source) {
        for (std::size_t coefficient = 0; coefficient < 9; ++coefficient) {
            for (std::size_t channel = 0; channel < 3; ++channel) {
                destination[coefficient][channel] = source[coefficient][channel];
            }
            destination[coefficient][3] = 0.0f;
        }
    };
    copySH(fragmentUniforms.diffuseIrradianceSH,
           impl_->environmentMap.diffuseIrradianceSH);
    Uint32 activeProbeCount = 0;
    for (std::size_t i = 0; i < MaxReflectionProbes3D; ++i) {
        const GpuReflectionProbe3D& probe = impl_->reflectionProbes[i];
        if (probe.handle == 0 || probe.environment.texture == nullptr) continue;
        GpuReflectionProbeUniform& gpuProbe = fragmentUniforms.reflectionProbes[i];
        gpuProbe.positionIntensity[0] = probe.center.x;
        gpuProbe.positionIntensity[1] = probe.center.y;
        gpuProbe.positionIntensity[2] = probe.center.z;
        gpuProbe.positionIntensity[3] = probe.intensity;
        gpuProbe.extentsBlend[0] = probe.extents.x;
        gpuProbe.extentsBlend[1] = probe.extents.y;
        gpuProbe.extentsBlend[2] = probe.extents.z;
        gpuProbe.extentsBlend[3] = probe.blendDistance;
        gpuProbe.parameters[0] = static_cast<float>(probe.environment.maxMipLevel);
        copySH(gpuProbe.diffuseIrradianceSH, probe.environment.diffuseIrradianceSH);
        ++activeProbeCount;
    }
    fragmentUniforms.environmentParameters[3] = static_cast<float>(activeProbeCount);
    fragmentUniforms.shadowParameters[0] =
        impl_->shadowMapAvailable && impl_->shadowColorTexture != nullptr ? 1.0f : 0.0f;
    fragmentUniforms.shadowParameters[1] = 0.00025f;
    fragmentUniforms.shadowParameters[2] = impl_->shadowMapResolution > 0
        ? 1.0f / static_cast<float>(impl_->shadowMapResolution) : 1.0f;
    const auto setUvTransform = [](float scaleOffset[4], float rotation[4],
                                   const TextureTransform3D& transform) {
        scaleOffset[0] = transform.scale.x;
        scaleOffset[1] = transform.scale.y;
        scaleOffset[2] = transform.offset.x;
        scaleOffset[3] = transform.offset.y;
        rotation[0] = std::sin(transform.rotation);
        rotation[1] = std::cos(transform.rotation);
    };
    setUvTransform(fragmentUniforms.baseColorUvScaleOffset,
        fragmentUniforms.baseColorUvRotation, material.baseColorTextureTransform);
    setUvTransform(fragmentUniforms.normalUvScaleOffset,
        fragmentUniforms.normalUvRotation, material.normalTextureTransform);
    setUvTransform(fragmentUniforms.metallicRoughnessUvScaleOffset,
        fragmentUniforms.metallicRoughnessUvRotation, material.metallicRoughnessTextureTransform);
    setUvTransform(fragmentUniforms.occlusionUvScaleOffset,
        fragmentUniforms.occlusionUvRotation, material.occlusionTextureTransform);
    setUvTransform(fragmentUniforms.emissiveUvScaleOffset,
        fragmentUniforms.emissiveUvRotation, material.emissiveTextureTransform);
    setUvTransform(fragmentUniforms.roughnessUvScaleOffset,
        fragmentUniforms.roughnessUvRotation, material.roughnessTextureTransform);
    setUvTransform(fragmentUniforms.heightUvScaleOffset,
        fragmentUniforms.heightUvRotation, material.heightTextureTransform);
    fragmentUniforms.lightCounts[0] = static_cast<float>(impl_->localLightCount);
    for (Uint32 i = 0; i < impl_->localLightCount; ++i) {
        const LocalLight3D& light = impl_->localLights[i];
        GpuLocalLight& gpuLight = fragmentUniforms.localLights[i];
        gpuLight.positionRange[0] = light.position.x;
        gpuLight.positionRange[1] = light.position.y;
        gpuLight.positionRange[2] = light.position.z;
        gpuLight.positionRange[3] = light.range;
        gpuLight.colorIntensity[0] = light.color.x;
        gpuLight.colorIntensity[1] = light.color.y;
        gpuLight.colorIntensity[2] = light.color.z;
        gpuLight.colorIntensity[3] = light.intensity;
        gpuLight.directionType[0] = light.direction.x;
        gpuLight.directionType[1] = light.direction.y;
        gpuLight.directionType[2] = light.direction.z;
        gpuLight.directionType[3] =
            light.type == LocalLightType3D::Spot ? 1.0f : 0.0f;
        gpuLight.coneCosines[0] = light.innerConeCos;
        gpuLight.coneCosines[1] = light.outerConeCos;
    }
    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, &fragmentUniforms,
        static_cast<Uint32>(sizeof(fragmentUniforms)));

    impl_->bindMaterial(material);
    SDL_GPUBufferBinding binding{};
    binding.buffer = it->second.vertexBuffer;
    binding.offset = 0;
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &binding, 1);
    SDL_DrawGPUPrimitives(impl_->renderPass, vertexCount, 1, firstVertex, 0);
}

void Renderer3D::drawMeshOverlay(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material) noexcept {
    if (!isReady() || !impl_->frameActive || impl_->overlayPipeline == nullptr) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end()) return;
    drawMeshRange(mesh, transform, material, 0, it->second.vertexCount, true);
}


void Renderer3D::endFrame() noexcept {
    if (impl_ == nullptr || !impl_->frameActive) return;
    if (impl_->shadowPassActive) (void)endDirectionalShadowPass();
    if (!impl_->frameActive || impl_->renderPass == nullptr) return;
    std::sort(impl_->transparentDraws.begin(), impl_->transparentDraws.end(),
        [](const PendingMaterialDraw& a, const PendingMaterialDraw& b) {
            return a.distanceSquared > b.distanceSquared;
        });
    impl_->flushingTransparentDraws = true;
    for (const PendingMaterialDraw& pending : impl_->transparentDraws) {
        drawMeshRange(pending.mesh, pending.transform, pending.material,
                      pending.firstVertex, pending.vertexCount, false);
    }
    impl_->flushingTransparentDraws = false;
    impl_->transparentDraws.clear();

    SDL_EndGPURenderPass(impl_->renderPass);
    impl_->renderPass = nullptr;
    impl_->frameActive = false;
    if (!SDL_SubmitGPUCommandBuffer(impl_->commandBuffer)) {
        std::cerr << "[Renderer3D] Vulkan command submission failed: "
                  << SDL_GetError() << '\n';
    }
    impl_->commandBuffer = nullptr;
    impl_->swapchainTexture = nullptr;
}

void Renderer3D::destroy() noexcept {
    if (impl_ == nullptr) return;

    if (impl_->frameActive && impl_->renderPass != nullptr) {
        SDL_EndGPURenderPass(impl_->renderPass);
        impl_->renderPass = nullptr;
        impl_->frameActive = false;
        (void)SDL_SubmitGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
    }
    else if (impl_->commandBuffer != nullptr) {
        SDL_CancelGPUCommandBuffer(impl_->commandBuffer);
        impl_->commandBuffer = nullptr;
    }

    if (impl_->device != nullptr) {
        for (auto& [handle, mesh] : impl_->meshes) {
            (void)handle;
            if (mesh.vertexBuffer != nullptr) {
                SDL_ReleaseGPUBuffer(impl_->device, mesh.vertexBuffer);
            }
        }
        impl_->meshes.clear();
        impl_->transparentDraws.clear();
        for (auto& [key, texture] : impl_->materialTextures) {
            (void)key;
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
        }
        impl_->materialTextures.clear();
        for (auto& [handle, texture] : impl_->uiTextures) {
            (void)handle;
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
        }
        impl_->uiTextures.clear();
        for (auto& [handle, texture] : impl_->worldTextures) {
            (void)handle;
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
        }
        impl_->worldTextures.clear();
        impl_->models.clear();
        SDL_GPUTexture* materialFallbacks[] = {
            impl_->materialFallbackWhite, impl_->materialFallbackNormal,
            impl_->materialFallbackBlack
        };
        for (SDL_GPUTexture* texture : materialFallbacks) {
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
        }
        impl_->materialFallbackWhite = nullptr;
        impl_->materialFallbackNormal = nullptr;
        impl_->materialFallbackBlack = nullptr;
        if (impl_->environmentMap.texture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->environmentMap.texture);
        }
        impl_->environmentMap = {};
        if (impl_->shadowColorTexture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->shadowColorTexture);
            impl_->shadowColorTexture = nullptr;
        }
        if (impl_->shadowDepthTexture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->shadowDepthTexture);
            impl_->shadowDepthTexture = nullptr;
        }
        impl_->shadowMapResolution = 0;
        impl_->shadowColorFormat = SDL_GPU_TEXTUREFORMAT_INVALID;
        impl_->shadowMapAvailable = false;
        impl_->shadowPassActive = false;
        for (GpuReflectionProbe3D& probe : impl_->reflectionProbes) {
            if (probe.environment.texture != nullptr) {
                SDL_ReleaseGPUTexture(impl_->device, probe.environment.texture);
            }
            probe = {};
        }
        impl_->environmentIntensity = 1.0f;
        impl_->nextReflectionProbeHandle = 1;
        if (impl_->materialSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->materialSampler);
            impl_->materialSampler = nullptr;
        }
        if (impl_->environmentSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->environmentSampler);
            impl_->environmentSampler = nullptr;
        }
        if (impl_->shadowSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->shadowSampler);
            impl_->shadowSampler = nullptr;
        }
        if (impl_->uiSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->uiSampler);
            impl_->uiSampler = nullptr;
        }

        if (impl_->sandPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->sandPipeline);
            impl_->sandPipeline = nullptr;
        }
        if (impl_->dustPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->dustPipeline);
            impl_->dustPipeline = nullptr;
        }
        SDL_GPUBuffer* dustBuffers[] = {impl_->dustQuadBuffer, impl_->dustInstanceBuffer};
        for (SDL_GPUBuffer* buffer : dustBuffers) {
            if (buffer != nullptr) SDL_ReleaseGPUBuffer(impl_->device, buffer);
        }
        impl_->dustQuadBuffer = impl_->dustInstanceBuffer = nullptr;
        if (impl_->dustTexture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->dustTexture);
            impl_->dustTexture = nullptr;
        }
        if (impl_->dustSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->dustSampler);
            impl_->dustSampler = nullptr;
        }
        impl_->dustReady = false;
        impl_->dustInstanceCount = 0;
        SDL_GPUBuffer* sandBuffers[] = {
            impl_->sandSphereBuffer, impl_->sandGroundBuffer, impl_->sandSurfaceBuffer,
            impl_->sandInstanceBuffer, impl_->sandGroundInstanceBuffer,
            impl_->sandSurfaceInstanceBuffer
        };
        for (SDL_GPUBuffer* buffer : sandBuffers) {
            if (buffer != nullptr) SDL_ReleaseGPUBuffer(impl_->device, buffer);
        }
        impl_->sandSphereBuffer = impl_->sandGroundBuffer = impl_->sandSurfaceBuffer = nullptr;
        impl_->sandInstanceBuffer = impl_->sandGroundInstanceBuffer = impl_->sandSurfaceInstanceBuffer = nullptr;
        for (SDL_GPUTexture*& texture : impl_->sandTextures) {
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
            texture = nullptr;
        }
        for (SDL_GPUTexture*& texture : impl_->groundTextures) {
            if (texture != nullptr) SDL_ReleaseGPUTexture(impl_->device, texture);
            texture = nullptr;
        }
        if (impl_->sandSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->sandSampler);
            impl_->sandSampler = nullptr;
        }
        impl_->sandReady = false;
        if (impl_->depthTexture != nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, impl_->depthTexture);
            impl_->depthTexture = nullptr;
        }
        if (impl_->skyPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->skyPipeline);
            impl_->skyPipeline = nullptr;
        }
        if (impl_->shadowPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->shadowPipeline);
            impl_->shadowPipeline = nullptr;
        }
        if (impl_->transparentPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->transparentPipeline);
            impl_->transparentPipeline = nullptr;
        }
        if (impl_->overlayPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->overlayPipeline);
            impl_->overlayPipeline = nullptr;
        }
        if (impl_->uiPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->uiPipeline);
            impl_->uiPipeline = nullptr;
        }
        if (impl_->pipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->pipeline);
            impl_->pipeline = nullptr;
        }
        if (impl_->window != nullptr) {
            SDL_ReleaseWindowFromGPUDevice(impl_->device, impl_->window);
        }
        SDL_DestroyGPUDevice(impl_->device);
        impl_->device = nullptr;
    }

    delete impl_;
    impl_ = nullptr;
}

bool Renderer3D::isReady() const noexcept {
    return impl_ != nullptr && impl_->ready && impl_->device != nullptr &&
        impl_->pipeline != nullptr;
}

bool Renderer3D::isVSyncEnabled() const noexcept {
    return impl_ != nullptr && impl_->vsyncEnabled;
}

} // namespace yw::renderer
