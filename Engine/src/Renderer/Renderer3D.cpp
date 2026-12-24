#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/Assets/Model3D.hpp"

#include "Simulation/stb_image.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_gpu.h>
#include <webp/decode.h>

#include <algorithm>
#include <array>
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
#include <utility>
#include <vector>

#ifndef YW_SHADER_DIR
#define YW_SHADER_DIR "Shaders"
#endif

namespace yw::renderer {
namespace {

struct GpuMesh final {
    SDL_GPUBuffer* vertexBuffer = nullptr;
    Uint32 vertexCount = 0;
};

struct GpuModelPart final {
    MeshHandle mesh = 0;
    std::string name;
    std::string materialName;
    Material3D material{};
    PbrTextureSet3D textures{};
};

struct GpuModel final {
    std::vector<GpuModelPart> parts;
    std::vector<TextureHandle> textures;
};

struct alignas(16) VertexUniforms final {
    float model[16]{};
    float viewProjection[16]{};
};

struct alignas(16) GpuLocalLight final {
    float positionRange[4]{};
    float colorIntensity[4]{};
    float directionType[4]{};
    float coneCosines[4]{};
};

struct alignas(16) FragmentUniforms final {
    float baseColor[4]{};
    float cameraPosition[4]{};
    float lightDirection[4]{};
    float materialParameters[4]{};
    float emissiveColor[4]{};
    float lightCounts[4]{};
    GpuLocalLight localLights[MaxLocalLights3D]{};
};

struct alignas(16) PbrTextureFragmentUniforms final {
    float baseColor[4]{};
    float cameraPosition[4]{};
    float lightDirection[4]{};
    float materialParameters[4]{};
    float textureScale[4]{};
    float emissiveColor[4]{};
    float clearcoatParameters[4]{};
    float textureUv[18][4]{};
    float lightCounts[4]{};
    GpuLocalLight localLights[MaxLocalLights3D]{};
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
    std::size_t size = 0;
    void* fileData = SDL_LoadFile(path.c_str(), &size);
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
    const char* name) {
    if (code.empty()) return nullptr;

    SDL_GPUShaderCreateInfo info{};
    info.code_size = code.size();
    info.code = code.data();
    info.entrypoint = "main";
    info.format = SDL_GPU_SHADERFORMAT_SPIRV;
    info.stage = stage;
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

[[nodiscard]] SDL_GPUTexture* loadJpegTexture(
    SDL_GPUDevice* device, const std::string& path, Uint32 maxDimension) {
    std::size_t encodedSize = 0;
    void* encodedData = SDL_LoadFile(path.c_str(), &encodedSize);
    if (encodedData == nullptr || encodedSize == 0 ||
        encodedSize > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        if (encodedData != nullptr) SDL_free(encodedData);
        std::cerr << "[Renderer3D] Could not read texture " << path
                  << ": " << SDL_GetError() << '\n';
        return nullptr;
    }

    int sourceWidth = 0;
    int sourceHeight = 0;
    int sourceChannels = 0;
    unsigned char* decoded = stbi_load_from_memory(
        static_cast<const unsigned char*>(encodedData),
        static_cast<int>(encodedSize),
        &sourceWidth, &sourceHeight, &sourceChannels, 4);
    SDL_free(encodedData);
    if (decoded == nullptr || sourceWidth <= 0 || sourceHeight <= 0) {
        if (decoded != nullptr) stbi_image_free(decoded);
        std::cerr << "[SandRenderer] Could not decode 8-bit image " << path << '\n';
        return nullptr;
    }

    const float scale = std::min(1.0f,
        static_cast<float>(maxDimension) /
        static_cast<float>(std::max(sourceWidth, sourceHeight)));
    const Uint32 width = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(sourceWidth) * scale))));
    const Uint32 height = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(sourceHeight) * scale))));
    const std::uint64_t byteCount64 =
        static_cast<std::uint64_t>(width) * height * 4ULL;
    if (byteCount64 > std::numeric_limits<Uint32>::max()) {
        stbi_image_free(decoded);
        return nullptr;
    }
    const Uint32 byteCount = static_cast<Uint32>(byteCount64);

    std::vector<std::uint8_t> resizedPixels;
    const std::uint8_t* pixels = decoded;
    if (width != static_cast<Uint32>(sourceWidth) ||
        height != static_cast<Uint32>(sourceHeight)) {
        resizedPixels.resize(byteCount);
        for (Uint32 y = 0; y < height; ++y) {
            const Uint32 sourceY0 = static_cast<Uint32>(
                (static_cast<std::uint64_t>(y) * sourceHeight) / height);
            const Uint32 sourceY1 = std::max(sourceY0 + 1U, static_cast<Uint32>(
                (static_cast<std::uint64_t>(y + 1U) * sourceHeight) / height));
            for (Uint32 x = 0; x < width; ++x) {
                const Uint32 sourceX0 = static_cast<Uint32>(
                    (static_cast<std::uint64_t>(x) * sourceWidth) / width);
                const Uint32 sourceX1 = std::max(sourceX0 + 1U, static_cast<Uint32>(
                    (static_cast<std::uint64_t>(x + 1U) * sourceWidth) / width));
                std::uint32_t accum[4]{};
                std::uint32_t sampleCount = 0;
                for (Uint32 sy = sourceY0; sy < std::min(sourceY1, static_cast<Uint32>(sourceHeight)); ++sy) {
                    for (Uint32 sx = sourceX0; sx < std::min(sourceX1, static_cast<Uint32>(sourceWidth)); ++sx) {
                        const std::size_t sourceIndex =
                            (static_cast<std::size_t>(sy) * static_cast<std::size_t>(sourceWidth) +
                             sx) * 4U;
                        for (std::size_t channel = 0; channel < 4; ++channel)
                            accum[channel] += decoded[sourceIndex + channel];
                        ++sampleCount;
                    }
                }
                const std::size_t targetIndex =
                    (static_cast<std::size_t>(y) * width + x) * 4U;
                const std::uint32_t divisor = std::max(sampleCount, 1U);
                for (std::size_t channel = 0; channel < 4; ++channel)
                    resizedPixels[targetIndex + channel] = static_cast<std::uint8_t>(
                        (accum[channel] + divisor / 2U) / divisor);
            }
        }
        pixels = resizedPixels.data();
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
        stbi_image_free(decoded);
        std::cerr << "[SandRenderer] GPU allocation failed for " << path
                  << ": " << SDL_GetError() << '\n';
        return nullptr;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = byteCount;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(device, &transferInfo);
    if (transfer == nullptr) {
        std::cerr << "[SandRenderer] Upload-buffer allocation failed for " << path
                  << " (" << width << "x" << height << ", "
                  << (byteCount / (1024U * 1024U)) << " MiB): "
                  << SDL_GetError() << std::endl;
        SDL_ReleaseGPUTexture(device, texture);
        stbi_image_free(decoded);
        return nullptr;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(device, transfer, false));
    if (mapped == nullptr) {
        std::cerr << "[SandRenderer] Upload-buffer mapping failed for " << path
                  << ": " << SDL_GetError() << std::endl;
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        SDL_ReleaseGPUTexture(device, texture);
        stbi_image_free(decoded);
        return nullptr;
    }
    std::memcpy(mapped, pixels, byteCount);
    SDL_UnmapGPUTransferBuffer(device, transfer);
    stbi_image_free(decoded);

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
    std::cout << "[SandRenderer] Loaded " << path << " (" << width << "x"
              << height << ", full mip chain).\n";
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
    SDL_GPUGraphicsPipeline* overlayPipeline = nullptr;
    SDL_GPUGraphicsPipeline* skyPipeline = nullptr;
    SDL_GPUTexture* depthTexture = nullptr;
    SDL_GPUTextureFormat swapchainFormat = SDL_GPU_TEXTUREFORMAT_INVALID;
    SDL_GPUTextureFormat depthFormat = SDL_GPU_TEXTUREFORMAT_INVALID;

    SDL_GPUCommandBuffer* commandBuffer = nullptr;
    SDL_GPURenderPass* renderPass = nullptr;
    SDL_GPUTexture* swapchainTexture = nullptr;

    Camera3D camera{};
    std::vector<LocalLight3D> localLights;
    std::unordered_map<MeshHandle, GpuMesh> meshes;
    MeshHandle nextMeshHandle = 1;
    std::unordered_map<ModelHandle, GpuModel> models;
    ModelHandle nextModelHandle = 1;
    std::unordered_map<TextureHandle, SDL_GPUTexture*> uiTextures;
    std::unordered_map<TextureHandle, SDL_GPUTexture*> worldTextures;
    TextureHandle defaultMaterialTexture = 0;
    TextureHandle nextTextureHandle = 1;
    SDL_GPUGraphicsPipeline* uiPipeline = nullptr;
    SDL_GPUSampler* uiSampler = nullptr;
    SDL_GPUGraphicsPipeline* worldTexturePipeline = nullptr;
    SDL_GPUSampler* worldSampler = nullptr;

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

    // Keep Vulkan device requirements limited to features used by this renderer.
    const SDL_PropertiesID deviceProperties = SDL_CreateProperties();
    if (deviceProperties == 0) {
        std::cerr << "[Renderer3D] Could not create Vulkan device properties: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
#if defined(__ANDROID__)
    constexpr bool gpuDebugMode = false;
#else
    constexpr bool gpuDebugMode = true;
#endif
    bool propertiesReady =
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_DEBUGMODE_BOOLEAN, gpuDebugMode) &&
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_VERBOSE_BOOLEAN, true) &&
        SDL_SetStringProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_NAME_STRING, "vulkan");
#if defined(__ANDROID__)
    propertiesReady = propertiesReady &&
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_FEATURE_CLIP_DISTANCE_BOOLEAN, false) &&
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_FEATURE_DEPTH_CLAMPING_BOOLEAN, false) &&
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_FEATURE_INDIRECT_DRAW_FIRST_INSTANCE_BOOLEAN, false) &&
        SDL_SetBooleanProperty(deviceProperties,
            SDL_PROP_GPU_DEVICE_CREATE_FEATURE_ANISOTROPY_BOOLEAN, false);
#endif
    if (!propertiesReady) {
        std::cerr << "[Renderer3D] Could not configure Vulkan device properties: "
                  << SDL_GetError() << '\n';
        SDL_DestroyProperties(deviceProperties);
        destroy();
        return false;
    }

    impl_->device = SDL_CreateGPUDeviceWithProperties(deviceProperties);
    SDL_DestroyProperties(deviceProperties);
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
    (void)SDL_SetGPUAllowedFramesInFlight(impl_->device, 2);
    impl_->swapchainFormat = SDL_GetGPUSwapchainTextureFormat(
        impl_->device, impl_->window);
    if (impl_->swapchainFormat == SDL_GPU_TEXTUREFORMAT_INVALID) {
        std::cerr << "[Renderer3D] Invalid Vulkan swapchain format.\n";
        destroy();
        return false;
    }

    constexpr std::array<SDL_GPUTextureFormat, 3> depthFormatCandidates{{
        SDL_GPU_TEXTUREFORMAT_D32_FLOAT,
        SDL_GPU_TEXTUREFORMAT_D24_UNORM,
        SDL_GPU_TEXTUREFORMAT_D16_UNORM
    }};
    for (const SDL_GPUTextureFormat candidate : depthFormatCandidates) {
        if (SDL_GPUTextureSupportsFormat(
                impl_->device, candidate, SDL_GPU_TEXTURETYPE_2D,
                SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET)) {
            impl_->depthFormat = candidate;
            break;
        }
    }
    if (impl_->depthFormat == SDL_GPU_TEXTUREFORMAT_INVALID) {
        std::cerr << "[Renderer3D] No supported Vulkan depth texture format was found.\n";
        destroy();
        return false;
    }
#if defined(__ANDROID__)
    const std::string shaderRoot = YW_SHADER_DIR;
#else
    const char* executableBasePath = SDL_GetBasePath();
    if (executableBasePath == nullptr) {
        std::cerr << "[Renderer3D] Could not resolve executable directory for SPIR-V files: "
                  << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    const std::string shaderRoot = std::string(executableBasePath) + "Shaders";
#endif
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
        impl_->device, fragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, "fragment");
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
        {3, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2,
            static_cast<Uint32>(offsetof(MeshVertex3D, uv1))},
        {4, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4,
            static_cast<Uint32>(offsetof(MeshVertex3D, tangent))},
        {5, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4,
            static_cast<Uint32>(offsetof(MeshVertex3D, color))}
    };

    SDL_GPUVertexInputState vertexInput{};
    vertexInput.vertex_buffer_descriptions = &vertexBufferDescription;
    vertexInput.num_vertex_buffers = 1;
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
    pipelineInfo.target_info.depth_stencil_format = impl_->depthFormat;
    pipelineInfo.target_info.has_depth_stencil_target = true;
    impl_->pipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &pipelineInfo);

    // HUD geometry remains visible over the world and supports real alpha blending.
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

    // Keep world texture rendering depth-tested; HUD sprites use their overlay pipeline.
    const auto worldTextureFragmentCode = readBinaryFile(
        shaderRoot + "/world_texture.frag.spv");
    SDL_GPUShader* worldTextureFragmentShader = createSandShader(
        impl_->device, worldTextureFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT,
        9, "PBR world texture fragment");
    if (worldTextureFragmentShader != nullptr) {
        SDL_GPUGraphicsPipelineCreateInfo worldTextureInfo = pipelineInfo;
        worldTextureInfo.vertex_shader = vertexShader;
        worldTextureInfo.fragment_shader = worldTextureFragmentShader;
        impl_->worldTexturePipeline = SDL_CreateGPUGraphicsPipeline(
            impl_->device, &worldTextureInfo);
        SDL_ReleaseGPUShader(impl_->device, worldTextureFragmentShader);
    }

    const auto uiFragmentCode = readBinaryFile(shaderRoot + "/ui_sprite.frag.spv");
    SDL_GPUShader* uiVertexShader = createSandShader(
        impl_->device, vertexCode, SDL_GPU_SHADERSTAGE_VERTEX, 0, "UI sprite vertex");
    SDL_GPUShader* uiFragmentShader = createSandShader(
        impl_->device, uiFragmentCode, SDL_GPU_SHADERSTAGE_FRAGMENT, 1, "UI sprite fragment");
    if (uiVertexShader != nullptr && uiFragmentShader != nullptr) {
        SDL_GPUColorTargetDescription uiColorTarget = colorTarget;
        uiColorTarget.blend_state.enable_blend = true;
        uiColorTarget.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
        uiColorTarget.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
        uiColorTarget.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
        uiColorTarget.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
        uiColorTarget.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
        uiColorTarget.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
        SDL_GPUGraphicsPipelineCreateInfo uiInfo = pipelineInfo;
        uiInfo.vertex_shader = uiVertexShader;
        uiInfo.fragment_shader = uiFragmentShader;
        uiInfo.depth_stencil_state.enable_depth_test = false;
        uiInfo.depth_stencil_state.enable_depth_write = false;
        uiInfo.target_info.color_target_descriptions = &uiColorTarget;
        impl_->uiPipeline = SDL_CreateGPUGraphicsPipeline(impl_->device, &uiInfo);
    }
    if (uiVertexShader != nullptr) SDL_ReleaseGPUShader(impl_->device, uiVertexShader);
    if (uiFragmentShader != nullptr) SDL_ReleaseGPUShader(impl_->device, uiFragmentShader);

    SDL_GPUSamplerCreateInfo uiSamplerInfo{};
    uiSamplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
    uiSamplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
    uiSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
    uiSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    uiSamplerInfo.max_lod = 0.0f;
    impl_->uiSampler = SDL_CreateGPUSampler(impl_->device, &uiSamplerInfo);

    SDL_GPUSamplerCreateInfo worldSamplerInfo{};
    worldSamplerInfo.min_filter = SDL_GPU_FILTER_LINEAR;
    worldSamplerInfo.mag_filter = SDL_GPU_FILTER_LINEAR;
    worldSamplerInfo.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
    worldSamplerInfo.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    worldSamplerInfo.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    worldSamplerInfo.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
    worldSamplerInfo.max_lod = 12.0f;
    impl_->worldSampler = SDL_CreateGPUSampler(impl_->device, &worldSamplerInfo);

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
    if (impl_->pipeline == nullptr || impl_->overlayPipeline == nullptr ||
        impl_->uiPipeline == nullptr || impl_->uiSampler == nullptr ||
        impl_->worldTexturePipeline == nullptr || impl_->worldSampler == nullptr ||
        impl_->skyPipeline == nullptr) {
        std::cerr << "[Renderer3D] Vulkan graphics pipeline creation failed: "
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
    for (const std::uint32_t index : mesh.indices) {
        if (index >= mesh.vertices.size()) {
            std::cerr << "[Renderer3D] Mesh contains an out-of-range index.\n";
            return 0;
        }
        expanded.push_back(mesh.vertices[index]);
    }
    if (expanded.empty()) return 0;

    const std::size_t byteSize = expanded.size() * sizeof(MeshVertex3D);
    if (byteSize > std::numeric_limits<Uint32>::max()) return 0;

    SDL_GPUBufferCreateInfo bufferInfo{};
    bufferInfo.usage = SDL_GPU_BUFFERUSAGE_VERTEX;
    bufferInfo.size = static_cast<Uint32>(byteSize);

    GpuMesh gpu{};
    gpu.vertexBuffer = SDL_CreateGPUBuffer(impl_->device, &bufferInfo);
    if (gpu.vertexBuffer == nullptr) {
        std::cerr << "[Renderer3D] Vulkan vertex buffer creation failed: "
                  << SDL_GetError() << '\n';
        return 0;
    }

    if (!uploadBuffer(
        impl_->device, gpu.vertexBuffer, expanded.data(),
        static_cast<Uint32>(byteSize))) {
        SDL_ReleaseGPUBuffer(impl_->device, gpu.vertexBuffer);
        std::cerr << "[Renderer3D] Vulkan mesh upload failed: " << SDL_GetError() << '\n';
        return 0;
    }

    gpu.vertexCount = static_cast<Uint32>(expanded.size());
    const MeshHandle handle = impl_->nextMeshHandle++;
    impl_->meshes.emplace(handle, gpu);
    return handle;
}


ModelHandle Renderer3D::createModel(
    const assets::Model3D& model, std::uint32_t maxTextureDimension,
    std::string* error) {
    if (error != nullptr) error->clear();
    if (!isReady() || !model.isValid()) {
        if (error != nullptr) *error = "Renderer is not ready or model has no triangle primitives.";
        return 0;
    }

    GpuModel gpuModel;
    std::vector<TextureHandle> imageHandles;
    imageHandles.reserve(model.images.size());
    gpuModel.textures.reserve(model.images.size());
    gpuModel.parts.reserve(model.primitives.size());

    const auto releasePartialModel = [&]() {
        for (const GpuModelPart& part : gpuModel.parts)
            if (part.mesh != 0) destroyMesh(part.mesh);
        for (const TextureHandle texture : gpuModel.textures)
            if (texture != 0) destroyWorldTexture(texture);
        gpuModel.parts.clear();
        gpuModel.textures.clear();
    };
    const auto fail = [&](const std::string& message) -> ModelHandle {
        if (error != nullptr) *error = message;
        releasePartialModel();
        std::cerr << "[Renderer3D][MODEL FAILED] " << message << '\n';
        return 0;
    };

    if (impl_->defaultMaterialTexture == 0) {
        static constexpr std::array<std::uint8_t, 68> whitePng{{
            0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A,
            0x00,0x00,0x00,0x0D,0x49,0x48,0x44,0x52,
            0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x01,
            0x08,0x06,0x00,0x00,0x00,0x1F,0x15,0xC4,
            0x89,0x00,0x00,0x00,0x0B,0x49,0x44,0x41,
            0x54,0x78,0x9C,0x63,0xF8,0x0F,0x04,0x00,
            0x09,0xFB,0x03,0xFD,0xFB,0x5E,0x6B,0x2B,
            0x00,0x00,0x00,0x00,0x49,0x45,0x4E,0x44,
            0xAE,0x42,0x60,0x82
        }};
        impl_->defaultMaterialTexture = createWorldTextureFromMemory(
            whitePng.data(), whitePng.size(), 1);
        if (impl_->defaultMaterialTexture == 0)
            return fail("Could not create neutral fallback texture for factor-only materials.");
    }

    for (std::size_t i = 0; i < model.images.size(); ++i) {
        const assets::ModelImage3D& image = model.images[i];
        if (image.encodedBytes.empty())
            return fail("Model image " + std::to_string(i) + " is empty.");
        const TextureHandle texture = createWorldTextureFromMemory(
            image.encodedBytes.data(), image.encodedBytes.size(), maxTextureDimension);
        if (texture == 0) {
            return fail("Could not decode or upload model image " + std::to_string(i) +
                " (mime=" + image.mimeType + ").");
        }
        imageHandles.push_back(texture);
        gpuModel.textures.push_back(texture);
    }

    const auto resolveImage = [&](std::int32_t imageIndex, TextureHandle& texture) {
        if (imageIndex == -1) return true;
        if (imageIndex < 0 ||
            static_cast<std::size_t>(imageIndex) >= imageHandles.size()) return false;
        texture = imageHandles[static_cast<std::size_t>(imageIndex)];
        return texture != 0;
    };

    for (const assets::ModelPrimitive3D& primitive : model.primitives) {
        GpuModelPart part;
        part.name = primitive.name;
        part.materialName = primitive.materialName;
        part.material = primitive.material;
        if (!resolveImage(primitive.baseColorImage, part.textures.baseColor) ||
            !resolveImage(primitive.normalImage, part.textures.normal) ||
            !resolveImage(primitive.metallicRoughnessImage,
                part.textures.metallicRoughness) ||
            !resolveImage(primitive.occlusionImage, part.textures.ambientOcclusion) ||
            !resolveImage(primitive.emissiveImage, part.textures.emissive) ||
            !resolveImage(primitive.clearcoatImage, part.textures.clearcoat) ||
            !resolveImage(primitive.clearcoatRoughnessImage, part.textures.clearcoatRoughness) ||
            !resolveImage(primitive.clearcoatNormalImage, part.textures.clearcoatNormal)) {
            return fail("A material in model references an invalid or unavailable image.");
        }
        const bool hasAnyTexture =
            part.textures.baseColor != 0 || part.textures.normal != 0 ||
            part.textures.roughness != 0 || part.textures.ambientOcclusion != 0 ||
            part.textures.metallicRoughness != 0 || part.textures.emissive != 0 ||
            part.textures.clearcoat != 0 || part.textures.clearcoatRoughness != 0 ||
            part.textures.clearcoatNormal != 0;
        if (!hasAnyTexture)
            part.textures.baseColor = impl_->defaultMaterialTexture;

        part.mesh = createMesh(primitive.mesh);
        if (part.mesh == 0)
            return fail("Could not upload model mesh: " + primitive.name);
        std::cout << "[Renderer3D][MATERIAL] " << part.name
                  << " | " << (part.materialName.empty() ? "<unnamed>" : part.materialName)
                  << " | roughness=" << part.material.roughness
                  << " metallic=" << part.material.metallic
                  << " clearcoat=" << part.material.clearcoat
                  << " clearcoatRoughness=" << part.material.clearcoatRoughness
                  << '\n';
        gpuModel.parts.push_back(std::move(part));
    }

    if (gpuModel.parts.empty()) return fail("Model did not produce any renderable primitives.");
    const ModelHandle handle = impl_->nextModelHandle++;
    impl_->models.emplace(handle, std::move(gpuModel));
    std::cout << "[Renderer3D][MODEL OK] Loaded " << model.primitives.size()
              << " primitives and " << model.images.size() << " images.\n";
    return handle;
}


ModelHandle Renderer3D::loadModel(
    const std::string& path, std::uint32_t maxTextureDimension, std::string* error) {
    ModelLoadOptions3D options;
    options.maxTextureDimension = maxTextureDimension;
    return loadModel(path, options, error);
}

ModelHandle Renderer3D::loadModel(
    const std::string& path, const ModelLoadOptions3D& options, std::string* error) {
    assets::Model3D model;
    std::string importError;
    if (!assets::loadGLBModel(path, model, importError)) {
        if (error != nullptr) *error = importError;
        std::cerr << "[Renderer3D][MODEL IMPORT FAILED] " << path
                  << ": " << importError << '\n';
        return 0;
    }

    if (options.requireBaseColorTexture) {
        const bool hasBaseColor = std::any_of(model.primitives.begin(),
            model.primitives.end(), [](const assets::ModelPrimitive3D& part) {
                return part.baseColorImage >= 0;
            });
        if (!hasBaseColor) {
            if (error != nullptr) *error = "Model has no base-color texture.";
            std::cerr << "[Renderer3D][MODEL VALIDATION FAILED] "
                      << path << ": no base-color texture.\n";
            return 0;
        }
    }

    if (options.fitToBounds &&
        !assets::fitModelToBounds(model, options.targetBounds)) {
        if (error != nullptr) *error = "Model could not be fitted to the requested bounds.";
        std::cerr << "[Renderer3D][MODEL VALIDATION FAILED] "
                  << path << ": invalid fit bounds or empty geometry.\n";
        return 0;
    }

    const ModelHandle handle = createModel(
        model, options.maxTextureDimension, error);
    if (handle == 0)
        std::cerr << "[Renderer3D][MODEL UPLOAD FAILED] " << path << '\n';
    return handle;
}


std::size_t Renderer3D::getModelPartCount(ModelHandle handle) const noexcept {
    if (impl_ == nullptr || handle == 0) return 0;
    const auto found = impl_->models.find(handle);
    return found == impl_->models.end() ? 0 : found->second.parts.size();
}

bool Renderer3D::getModelPartInfo(
    ModelHandle handle, std::size_t partIndex, ModelPartInfo3D& output) const {
    if (impl_ == nullptr || handle == 0) return false;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end() || partIndex >= found->second.parts.size())
        return false;
    const GpuModelPart& part = found->second.parts[partIndex];
    output.name = part.name;
    output.materialName = part.materialName;
    output.material = part.material;
    return true;
}

bool Renderer3D::setModelPartMaterial(
    ModelHandle handle, std::size_t partIndex, const Material3D& material) noexcept {
    if (impl_ == nullptr || handle == 0) return false;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end() || partIndex >= found->second.parts.size())
        return false;
    auto& part = found->second.parts[partIndex];
    const auto uvTransforms = part.material.textureUvTransforms;
    part.material = material;
    // Keep imported texture-coordinate layouts when scalar material factors change.
    part.material.textureUvTransforms = uvTransforms;
    return true;
}

void Renderer3D::destroyModel(ModelHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr || handle == 0) return;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end()) return;
    for (const GpuModelPart& part : found->second.parts)
        if (part.mesh != 0) destroyMesh(part.mesh);
    for (const TextureHandle texture : found->second.textures)
        if (texture != 0) destroyWorldTexture(texture);
    impl_->models.erase(found);
}

void Renderer3D::drawModel(
    ModelHandle handle, const Transform3D& transform) noexcept {
    if (!isReady() || !impl_->frameActive || handle == 0) return;
    const auto found = impl_->models.find(handle);
    if (found == impl_->models.end()) return;
    for (const GpuModelPart& part : found->second.parts)
        drawPbrTexturedMesh(part.mesh, transform, part.material, part.textures);
}

TextureHandle Renderer3D::createUiTexture(const std::string& path) {
    if (!isReady() || path.empty() || impl_->uiSampler == nullptr) return 0;
    std::size_t encodedSize = 0;
    void* encodedData = SDL_LoadFile(path.c_str(), &encodedSize);
    if (encodedData == nullptr || encodedSize == 0 ||
        encodedSize > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        if (encodedData != nullptr) SDL_free(encodedData);
        std::cerr << "[Renderer3D] Could not read UI image " << path << ": "
                  << SDL_GetError() << '\n';
        return 0;
    }
    int width = 0, height = 0, channels = 0;
    unsigned char* pixels = stbi_load_from_memory(
        static_cast<const stbi_uc*>(encodedData), static_cast<int>(encodedSize),
        &width, &height, &channels, 4);
    SDL_free(encodedData);
    if (pixels == nullptr || width <= 0 || height <= 0) {
        if (pixels != nullptr) stbi_image_free(pixels);
        std::cerr << "[Renderer3D] Could not decode UI image " << path << '\n';
        return 0;
    }
    const std::uint64_t bytes64 =
        static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) * 4ULL;
    if (bytes64 > std::numeric_limits<Uint32>::max()) {
        stbi_image_free(pixels);
        return 0;
    }
    const Uint32 byteCount = static_cast<Uint32>(bytes64);
    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER;
    textureInfo.width = static_cast<Uint32>(width);
    textureInfo.height = static_cast<Uint32>(height);
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = 1;
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    SDL_GPUTexture* texture = SDL_CreateGPUTexture(impl_->device, &textureInfo);
    if (texture == nullptr) {
        stbi_image_free(pixels);
        return 0;
    }
    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = byteCount;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(impl_->device, &transferInfo);
    if (transfer == nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, texture);
        stbi_image_free(pixels);
        return 0;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(impl_->device, transfer, false));
    if (mapped == nullptr) {
        SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
        SDL_ReleaseGPUTexture(impl_->device, texture);
        stbi_image_free(pixels);
        return 0;
    }
    std::memcpy(mapped, pixels, byteCount);
    SDL_UnmapGPUTransferBuffer(impl_->device, transfer);
    stbi_image_free(pixels);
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
    source.pixels_per_row = static_cast<Uint32>(width);
    source.rows_per_layer = static_cast<Uint32>(height);
    SDL_GPUTextureRegion destination{};
    destination.texture = texture;
    destination.mip_level = 0;
    destination.layer = 0;
    destination.x = destination.y = destination.z = 0;
    destination.w = static_cast<Uint32>(width);
    destination.h = static_cast<Uint32>(height);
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
    std::cout << "[Renderer3D] Loaded UI sprite " << path << " ("
              << width << "x" << height << ").\n";
    return handle;
}


TextureHandle Renderer3D::createWorldTexture(
    const std::string& path, std::uint32_t maxDimension) {
    if (!isReady() || path.empty() || impl_->worldSampler == nullptr) return 0;

    std::size_t encodedSize = 0;
    void* encodedData = SDL_LoadFile(path.c_str(), &encodedSize);
    if (encodedData == nullptr || encodedSize == 0) {
        if (encodedData != nullptr) SDL_free(encodedData);
        std::cerr << "[Renderer3D] Could not read world texture " << path
                  << ": " << SDL_GetError() << '\n';
        return 0;
    }
    const TextureHandle result = createWorldTextureFromMemory(
        static_cast<const std::uint8_t*>(encodedData), encodedSize, maxDimension);
    SDL_free(encodedData);
    if (result != 0) std::cout << "[Renderer3D] Loaded world texture file " << path << ".\n";
    return result;
}

TextureHandle Renderer3D::createWorldTextureFromMemory(
    const std::uint8_t* encodedBytes, std::size_t encodedSize,
    std::uint32_t maxDimension) {
    if (!isReady() || encodedBytes == nullptr || encodedSize == 0 ||
        encodedSize > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        impl_->worldSampler == nullptr) return 0;

    int width = 0, height = 0, channels = 0;
    void (*freeDecoded)(void*) = stbi_image_free;
    unsigned char* decoded = stbi_load_from_memory(
        reinterpret_cast<const stbi_uc*>(encodedBytes), static_cast<int>(encodedSize),
        &width, &height, &channels, 4);
    if (decoded == nullptr) {
        decoded = WebPDecodeRGBA(encodedBytes, encodedSize, &width, &height);
        if (decoded != nullptr) freeDecoded = WebPFree;
    }
    if (decoded == nullptr || width <= 0 || height <= 0) {
        if (decoded != nullptr) freeDecoded(decoded);
        std::cerr << "[Renderer3D][TEXTURE DECODE FAILED] embedded GLB image"
                  << " | formats=PNG/JPEG/WebP"
                  << " | bytes=" << encodedSize << '\n';
        return 0;
    }

    const int sourceWidth = width;
    const int sourceHeight = height;
    maxDimension = std::max(maxDimension, 1U);
    const float scale = std::min(1.0f, static_cast<float>(maxDimension) /
        static_cast<float>(std::max(width, height)));
    const Uint32 targetWidth = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(width) * scale))));
    const Uint32 targetHeight = static_cast<Uint32>(std::max(
        1, static_cast<int>(std::lround(static_cast<float>(height) * scale))));
    const std::uint64_t byteCount64 =
        static_cast<std::uint64_t>(targetWidth) * targetHeight * 4ULL;
    if (byteCount64 > std::numeric_limits<Uint32>::max()) {
        freeDecoded(decoded);
        return 0;
    }
    const Uint32 byteCount = static_cast<Uint32>(byteCount64);

    std::vector<std::uint8_t> resized;
    const std::uint8_t* sourcePixels = decoded;
    if (targetWidth != static_cast<Uint32>(width) ||
        targetHeight != static_cast<Uint32>(height)) {
        resized.resize(byteCount);
        for (Uint32 y = 0; y < targetHeight; ++y) {
            const Uint32 sourceY = std::min(static_cast<Uint32>(height - 1),
                static_cast<Uint32>((static_cast<std::uint64_t>(y) * height) / targetHeight));
            for (Uint32 x = 0; x < targetWidth; ++x) {
                const Uint32 sourceX = std::min(static_cast<Uint32>(width - 1),
                    static_cast<Uint32>((static_cast<std::uint64_t>(x) * width) / targetWidth));
                const std::size_t from =
                    (static_cast<std::size_t>(sourceY) * static_cast<std::size_t>(width) +
                     sourceX) * 4U;
                const std::size_t to =
                    (static_cast<std::size_t>(y) * targetWidth + x) * 4U;
                std::memcpy(resized.data() + to, decoded + from, 4U);
            }
        }
        sourcePixels = resized.data();
    }

    SDL_GPUTextureCreateInfo textureInfo{};
    textureInfo.type = SDL_GPU_TEXTURETYPE_2D;
    textureInfo.format = SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    textureInfo.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER | SDL_GPU_TEXTUREUSAGE_COLOR_TARGET;
    textureInfo.width = targetWidth;
    textureInfo.height = targetHeight;
    textureInfo.layer_count_or_depth = 1;
    textureInfo.num_levels = static_cast<Uint32>(
        std::floor(std::log2(static_cast<float>(std::max(targetWidth, targetHeight))))) + 1U;
    textureInfo.sample_count = SDL_GPU_SAMPLECOUNT_1;
    SDL_GPUTexture* texture = SDL_CreateGPUTexture(impl_->device, &textureInfo);
    if (texture == nullptr) {
        freeDecoded(decoded);
        return 0;
    }

    SDL_GPUTransferBufferCreateInfo transferInfo{};
    transferInfo.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
    transferInfo.size = byteCount;
    SDL_GPUTransferBuffer* transfer = SDL_CreateGPUTransferBuffer(impl_->device, &transferInfo);
    if (transfer == nullptr) {
        SDL_ReleaseGPUTexture(impl_->device, texture);
        freeDecoded(decoded);
        return 0;
    }
    auto* mapped = static_cast<std::uint8_t*>(
        SDL_MapGPUTransferBuffer(impl_->device, transfer, false));
    if (mapped == nullptr) {
        SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
        SDL_ReleaseGPUTexture(impl_->device, texture);
        freeDecoded(decoded);
        return 0;
    }
    std::memcpy(mapped, sourcePixels, byteCount);
    SDL_UnmapGPUTransferBuffer(impl_->device, transfer);
    freeDecoded(decoded);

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
    source.pixels_per_row = targetWidth;
    source.rows_per_layer = targetHeight;
    SDL_GPUTextureRegion destination{};
    destination.texture = texture;
    destination.mip_level = 0;
    destination.layer = 0;
    destination.x = destination.y = destination.z = 0;
    destination.w = targetWidth;
    destination.h = targetHeight;
    destination.d = 1;
    SDL_UploadToGPUTexture(copyPass, &source, &destination, false);
    SDL_EndGPUCopyPass(copyPass);
    const bool submitted = SDL_SubmitGPUCommandBuffer(command);
    SDL_ReleaseGPUTransferBuffer(impl_->device, transfer);
    if (!submitted) {
        SDL_ReleaseGPUTexture(impl_->device, texture);
        return 0;
    }

    if (textureInfo.num_levels > 1) {
        SDL_GPUCommandBuffer* mipCommand = SDL_AcquireGPUCommandBuffer(impl_->device);
        if (mipCommand == nullptr) {
            SDL_ReleaseGPUTexture(impl_->device, texture);
            return 0;
        }
        SDL_GenerateMipmapsForGPUTexture(mipCommand, texture);
        if (!SDL_SubmitGPUCommandBuffer(mipCommand)) {
            SDL_ReleaseGPUTexture(impl_->device, texture);
            return 0;
        }
    }

    const TextureHandle handle = impl_->nextTextureHandle++;
    impl_->worldTextures.emplace(handle, texture);
    std::cout << "[Renderer3D][TEXTURE UPLOAD] "
              << sourceWidth << "x" << sourceHeight << " -> "
              << targetWidth << "x" << targetHeight
              << " | maxDimension=" << maxDimension
              << " | encodedBytes=" << encodedSize
              << " | mipmaps=generated\n";
    return handle;
}

void Renderer3D::destroyWorldTexture(TextureHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr || handle == 0) return;
    const auto it = impl_->worldTextures.find(handle);
    if (it == impl_->worldTextures.end()) return;
    if (it->second != nullptr) SDL_ReleaseGPUTexture(impl_->device, it->second);
    impl_->worldTextures.erase(it);
}

bool Renderer3D::loadPbrTextureSet(const PbrTextureSetPaths3D& paths,
    PbrTextureSet3D& output, std::uint32_t maxTextureDimension, std::string* error) {
    if (error != nullptr) error->clear();
    destroyPbrTextureSet(output);
    const auto loadRequired = [&](const std::string& path, TextureHandle& destination,
        const char* label) {
        if (path.empty()) {
            if (error != nullptr) *error = std::string("Required PBR map path is empty: ") + label;
            return false;
        }
        destination = createWorldTexture(path, maxTextureDimension);
        if (destination == 0) {
            if (error != nullptr) *error = std::string("Could not load required PBR map (") + label + "): " + path;
            return false;
        }
        return true;
    };
    const auto loadOptional = [&](const std::string& path, TextureHandle& destination,
        const char* label) {
        if (path.empty()) return;
        destination = createWorldTexture(path, maxTextureDimension);
        if (destination == 0)
            std::cerr << "[Renderer3D][PBR WARNING] Optional map unavailable (" << label << "): " << path << '\n';
    };
    if (!loadRequired(paths.baseColor, output.baseColor, "base color") ||
        !loadRequired(paths.normal, output.normal, "normal") ||
        !loadRequired(paths.roughness, output.roughness, "roughness")) {
        destroyPbrTextureSet(output);
        return false;
    }
    loadOptional(paths.ambientOcclusion, output.ambientOcclusion, "ambient occlusion");
    loadOptional(paths.metallicRoughness, output.metallicRoughness, "metallic-roughness");
    loadOptional(paths.emissive, output.emissive, "emissive");
    loadOptional(paths.clearcoat, output.clearcoat, "clearcoat");
    loadOptional(paths.clearcoatRoughness, output.clearcoatRoughness, "clearcoat roughness");
    loadOptional(paths.clearcoatNormal, output.clearcoatNormal, "clearcoat normal");
    return true;
}

void Renderer3D::destroyPbrTextureSet(PbrTextureSet3D& textures) noexcept {
    const TextureHandle handles[] = {textures.baseColor, textures.normal, textures.roughness,
        textures.ambientOcclusion, textures.metallicRoughness, textures.emissive,
        textures.clearcoat, textures.clearcoatRoughness, textures.clearcoatNormal};
    for (std::size_t i = 0; i < 9; ++i) {
        if (handles[i] == 0) continue;
        bool duplicate = false;
        for (std::size_t j = 0; j < i; ++j) duplicate = duplicate || handles[j] == handles[i];
        if (!duplicate) destroyWorldTexture(handles[i]);
    }
    textures = {};
}

void Renderer3D::destroyUiTexture(TextureHandle handle) noexcept {
    if (impl_ == nullptr || impl_->device == nullptr || handle == 0) return;
    const auto it = impl_->uiTextures.find(handle);
    if (it == impl_->uiTextures.end()) return;
    if (it->second != nullptr) SDL_ReleaseGPUTexture(impl_->device, it->second);
    impl_->uiTextures.erase(it);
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
    pipelineInfo.target_info.depth_stencil_format = impl_->depthFormat;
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
        // 2K albedo/normal and 1K roughness keep GPU uploads reliable on
        // 4 GB laptop GPUs while remaining sufficient for the 1280x720 view.
        const Uint32 maxDimension = i == 2 ? 1024U : 2048U;
        impl_->sandTextures[i] = loadJpegTexture(
            impl_->device, sandPaths[i], maxDimension);
        impl_->groundTextures[i] = loadJpegTexture(
            impl_->device, groundPaths[i], maxDimension);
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
        std::cerr << "[SandRenderer] Sampler creation failed: " << SDL_GetError() << '\n';
        return false;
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
    dustPipelineInfo.target_info.depth_stencil_format = impl_->depthFormat;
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
    impl_->dustTexture = loadJpegTexture(impl_->device, dustTexturePath, 512U);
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
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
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
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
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
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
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

void Renderer3D::setCamera(const Camera3D& camera) noexcept {
    if (impl_ != nullptr) impl_->camera = camera;
    if (impl_ != nullptr && impl_->height > 0) {
        impl_->camera.aspectRatio = static_cast<float>(impl_->width) /
            static_cast<float>(impl_->height);
    }
}

void Renderer3D::setLights(const std::vector<LocalLight3D>& lights) noexcept {
    if (impl_ == nullptr) return;
    impl_->localLights.clear();
    impl_->localLights.reserve(std::min(lights.size(), MaxLocalLights3D));
    for (const LocalLight3D& source : lights) {
        if (impl_->localLights.size() >= MaxLocalLights3D) break;
        if (!std::isfinite(source.intensity) || !std::isfinite(source.range) ||
            source.intensity <= 0.0f || source.range <= 0.0f) continue;
        LocalLight3D light = source;
        light.intensity = std::max(light.intensity, 0.0f);
        light.range = std::max(light.range, 0.001f);
        light.innerConeCos = std::clamp(light.innerConeCos, -1.0f, 1.0f);
        light.outerConeCos = std::clamp(light.outerConeCos, -1.0f, 1.0f);
        if (light.innerConeCos < light.outerConeCos)
            std::swap(light.innerConeCos, light.outerConeCos);
        impl_->localLights.push_back(light);
    }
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
    const Vec3 sunDirection = requestedSunDirection.normalized();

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
        depthInfo.format = impl_->depthFormat;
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
    depthTarget.store_op = SDL_GPU_STOREOP_DONT_CARE;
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
    impl_->frameActive = true;
}

void Renderer3D::drawMesh(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material) noexcept {
    if (!isReady() || !impl_->frameActive) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end() || it->second.vertexBuffer == nullptr) return;
    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->pipeline);
    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();

    VertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
    std::memcpy(
        vertexUniforms.viewProjection, viewProjection.data(),
        sizeof(vertexUniforms.viewProjection));

    FragmentUniforms fragmentUniforms{};
    fragmentUniforms.baseColor[0] = material.baseColor.x;
    fragmentUniforms.baseColor[1] = material.baseColor.y;
    fragmentUniforms.baseColor[2] = material.baseColor.z;
    fragmentUniforms.baseColor[3] = 1.0f;
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.cameraPosition[3] = 1.0f;
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
    fragmentUniforms.lightDirection[3] = 0.0f;
    fragmentUniforms.materialParameters[0] = std::clamp(material.roughness, 0.045f, 1.0f);
    fragmentUniforms.materialParameters[1] = std::clamp(material.metallic, 0.0f, 1.0f);
    fragmentUniforms.materialParameters[2] = 0.12f;
    fragmentUniforms.materialParameters[3] = 0.0f;
    fragmentUniforms.emissiveColor[0] = material.emissive.x;
    fragmentUniforms.emissiveColor[1] = material.emissive.y;
    fragmentUniforms.emissiveColor[2] = material.emissive.z;
    fragmentUniforms.emissiveColor[3] = 1.0f;
    fragmentUniforms.lightCounts[0] = static_cast<float>(impl_->localLights.size());
    for (std::size_t i = 0; i < impl_->localLights.size(); ++i) {
        const LocalLight3D& light = impl_->localLights[i];
        GpuLocalLight& gpu = fragmentUniforms.localLights[i];
        gpu.positionRange[0] = light.position.x;
        gpu.positionRange[1] = light.position.y;
        gpu.positionRange[2] = light.position.z;
        gpu.positionRange[3] = light.range;
        gpu.colorIntensity[0] = light.color.x;
        gpu.colorIntensity[1] = light.color.y;
        gpu.colorIntensity[2] = light.color.z;
        gpu.colorIntensity[3] = light.intensity;
        gpu.directionType[0] = light.direction.x;
        gpu.directionType[1] = light.direction.y;
        gpu.directionType[2] = light.direction.z;
        gpu.directionType[3] = light.type == LocalLightType3D::Spot ? 1.0f : 0.0f;
        gpu.coneCosines[0] = light.innerConeCos;
        gpu.coneCosines[1] = light.outerConeCos;
    }
    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, &fragmentUniforms,
        static_cast<Uint32>(sizeof(fragmentUniforms)));
    SDL_GPUBufferBinding binding{};
    binding.buffer = it->second.vertexBuffer;
    binding.offset = 0;
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &binding, 1);
    SDL_DrawGPUPrimitives(
        impl_->renderPass, it->second.vertexCount, 1, 0, 0);
}


void Renderer3D::drawPbrTexturedMesh(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material,
    const PbrTextureSet3D& textures, float tilingU, float tilingV) noexcept {
    if (!isReady() || !impl_->frameActive || impl_->worldTexturePipeline == nullptr ||
        impl_->worldSampler == nullptr) return;

    const auto meshIt = impl_->meshes.find(mesh);
    if (meshIt == impl_->meshes.end() || meshIt->second.vertexBuffer == nullptr) return;

    const auto resolveTexture = [&](TextureHandle handle) -> SDL_GPUTexture* {
        if (handle == 0) return nullptr;
        const auto found = impl_->worldTextures.find(handle);
        return found == impl_->worldTextures.end() ? nullptr : found->second;
    };
    SDL_GPUTexture* baseColor = resolveTexture(textures.baseColor);
    SDL_GPUTexture* normal = resolveTexture(textures.normal);
    SDL_GPUTexture* roughness = resolveTexture(textures.roughness);
    SDL_GPUTexture* ao = resolveTexture(textures.ambientOcclusion);
    SDL_GPUTexture* metallicRoughness = resolveTexture(textures.metallicRoughness);
    SDL_GPUTexture* emissive = resolveTexture(textures.emissive);
    SDL_GPUTexture* clearcoat = resolveTexture(textures.clearcoat);
    SDL_GPUTexture* clearcoatRoughness = resolveTexture(textures.clearcoatRoughness);
    SDL_GPUTexture* clearcoatNormal = resolveTexture(textures.clearcoatNormal);

    if ((textures.baseColor != 0 && baseColor == nullptr) ||
        (textures.normal != 0 && normal == nullptr) ||
        (textures.roughness != 0 && roughness == nullptr) ||
        (textures.ambientOcclusion != 0 && ao == nullptr) ||
        (textures.metallicRoughness != 0 && metallicRoughness == nullptr) ||
        (textures.emissive != 0 && emissive == nullptr) ||
        (textures.clearcoat != 0 && clearcoat == nullptr) ||
        (textures.clearcoatRoughness != 0 && clearcoatRoughness == nullptr) ||
        (textures.clearcoatNormal != 0 && clearcoatNormal == nullptr)) return;

    // The descriptor layout is fixed. Missing optional glTF maps are disabled
    // by flags in the shader; the already-loaded material texture only fills
    // the unused descriptor slot and is never sampled for that map.
    SDL_GPUTexture* descriptorTexture = baseColor != nullptr ? baseColor :
        (normal != nullptr ? normal : (roughness != nullptr ? roughness :
        (ao != nullptr ? ao : (metallicRoughness != nullptr ? metallicRoughness :
        (emissive != nullptr ? emissive : (clearcoat != nullptr ? clearcoat :
        (clearcoatRoughness != nullptr ? clearcoatRoughness : clearcoatNormal)))))));
    if (descriptorTexture == nullptr) return;

    int textureFlags = 0;
    if (baseColor != nullptr) textureFlags |= 1;
    if (normal != nullptr) textureFlags |= 2;
    if (roughness != nullptr) textureFlags |= 4;
    if (ao != nullptr) textureFlags |= 8;
    if (metallicRoughness != nullptr) textureFlags |= 16;
    if (emissive != nullptr) textureFlags |= 32;
    if (clearcoat != nullptr) textureFlags |= 64;
    if (clearcoatRoughness != nullptr) textureFlags |= 128;
    if (clearcoatNormal != nullptr) textureFlags |= 256;

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->worldTexturePipeline);
    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    VertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));

    PbrTextureFragmentUniforms fragmentUniforms{};
    fragmentUniforms.baseColor[0] = material.baseColor.x;
    fragmentUniforms.baseColor[1] = material.baseColor.y;
    fragmentUniforms.baseColor[2] = material.baseColor.z;
    fragmentUniforms.baseColor[3] = 1.0f;
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.cameraPosition[3] = 1.0f;
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
    fragmentUniforms.materialParameters[0] =
        std::clamp(material.roughness, 0.045f, 1.0f);
    fragmentUniforms.materialParameters[1] =
        std::clamp(material.metallic, 0.0f, 1.0f);
    fragmentUniforms.materialParameters[2] = 0.16f;
    fragmentUniforms.materialParameters[3] = static_cast<float>(textureFlags);
    fragmentUniforms.textureScale[0] = std::max(tilingU, 0.001f);
    fragmentUniforms.textureScale[1] = std::max(tilingV, 0.001f);
    fragmentUniforms.textureScale[2] = std::clamp(material.normalScale, 0.0f, 2.0f);
    fragmentUniforms.textureScale[3] = std::clamp(material.occlusionStrength, 0.0f, 1.0f);
    fragmentUniforms.emissiveColor[0] = material.emissive.x;
    fragmentUniforms.emissiveColor[1] = material.emissive.y;
    fragmentUniforms.emissiveColor[2] = material.emissive.z;
    fragmentUniforms.emissiveColor[3] = 1.0f;
    fragmentUniforms.clearcoatParameters[0] =
        std::clamp(material.clearcoat, 0.0f, 1.0f);
    fragmentUniforms.clearcoatParameters[1] =
        std::clamp(material.clearcoatRoughness, 0.04f, 1.0f);
    fragmentUniforms.clearcoatParameters[2] =
        std::clamp(material.clearcoatNormalScale, 0.0f, 2.0f);
    for (std::size_t slot = 0; slot < material.textureUvTransforms.size(); ++slot) {
        const auto& uvTransform = material.textureUvTransforms[slot];
        const float cosine = std::cos(uvTransform.rotation);
        const float sine = std::sin(uvTransform.rotation);
        float* offsetScale = fragmentUniforms.textureUv[slot * 2U];
        offsetScale[0] = uvTransform.offset.x;
        offsetScale[1] = uvTransform.offset.y;
        offsetScale[2] = uvTransform.scale.x;
        offsetScale[3] = uvTransform.scale.y;
        float* rotationSet = fragmentUniforms.textureUv[slot * 2U + 1U];
        rotationSet[0] = cosine;
        rotationSet[1] = sine;
        rotationSet[2] = uvTransform.texCoord == 1U ? 1.0f : 0.0f;
        const bool tangentUvCompatible =
            uvTransform.texCoord == 0U &&
            std::abs(uvTransform.offset.x) < 1.0e-6f &&
            std::abs(uvTransform.offset.y) < 1.0e-6f &&
            std::abs(uvTransform.scale.x - 1.0f) < 1.0e-6f &&
            std::abs(uvTransform.scale.y - 1.0f) < 1.0e-6f &&
            std::abs(uvTransform.rotation) < 1.0e-6f;
        rotationSet[3] = tangentUvCompatible ? 1.0f : 0.0f;
    }
    fragmentUniforms.lightCounts[0] = static_cast<float>(impl_->localLights.size());
    for (std::size_t i = 0; i < impl_->localLights.size(); ++i) {
        const LocalLight3D& light = impl_->localLights[i];
        GpuLocalLight& gpu = fragmentUniforms.localLights[i];
        gpu.positionRange[0] = light.position.x;
        gpu.positionRange[1] = light.position.y;
        gpu.positionRange[2] = light.position.z;
        gpu.positionRange[3] = light.range;
        gpu.colorIntensity[0] = light.color.x;
        gpu.colorIntensity[1] = light.color.y;
        gpu.colorIntensity[2] = light.color.z;
        gpu.colorIntensity[3] = light.intensity;
        gpu.directionType[0] = light.direction.x;
        gpu.directionType[1] = light.direction.y;
        gpu.directionType[2] = light.direction.z;
        gpu.directionType[3] = light.type == LocalLightType3D::Spot ? 1.0f : 0.0f;
        gpu.coneCosines[0] = light.innerConeCos;
        gpu.coneCosines[1] = light.outerConeCos;
    }

    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &vertexUniforms,
        static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, &fragmentUniforms,
        static_cast<Uint32>(sizeof(fragmentUniforms)));

    SDL_GPUBufferBinding vertexBinding{};
    vertexBinding.buffer = meshIt->second.vertexBuffer;
    vertexBinding.offset = 0;
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &vertexBinding, 1);

    SDL_GPUTextureSamplerBinding textureBindings[9]{};
    textureBindings[0].texture = baseColor != nullptr ? baseColor : descriptorTexture;
    textureBindings[1].texture = normal != nullptr ? normal : descriptorTexture;
    textureBindings[2].texture = roughness != nullptr ? roughness : descriptorTexture;
    textureBindings[3].texture = ao != nullptr ? ao : descriptorTexture;
    textureBindings[4].texture = metallicRoughness != nullptr ? metallicRoughness : descriptorTexture;
    textureBindings[5].texture = emissive != nullptr ? emissive : descriptorTexture;
    textureBindings[6].texture = clearcoat != nullptr ? clearcoat : descriptorTexture;
    textureBindings[7].texture = clearcoatRoughness != nullptr ? clearcoatRoughness : descriptorTexture;
    textureBindings[8].texture = clearcoatNormal != nullptr ? clearcoatNormal : descriptorTexture;
    for (SDL_GPUTextureSamplerBinding& binding : textureBindings)
        binding.sampler = impl_->worldSampler;
    SDL_BindGPUFragmentSamplers(impl_->renderPass, 0, textureBindings, 9);
    SDL_DrawGPUPrimitives(impl_->renderPass, meshIt->second.vertexCount, 1, 0, 0);
}

void Renderer3D::drawMeshOverlay(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material) noexcept {
    if (!isReady() || !impl_->frameActive || impl_->overlayPipeline == nullptr) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end() || it->second.vertexBuffer == nullptr) return;

    SDL_BindGPUGraphicsPipeline(impl_->renderPass, impl_->overlayPipeline);
    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();

    VertexUniforms vertexUniforms{};
    std::memcpy(vertexUniforms.model, model.data(), sizeof(vertexUniforms.model));
    std::memcpy(vertexUniforms.viewProjection, viewProjection.data(),
                sizeof(vertexUniforms.viewProjection));

    FragmentUniforms fragmentUniforms{};
    fragmentUniforms.baseColor[0] = material.baseColor.x;
    fragmentUniforms.baseColor[1] = material.baseColor.y;
    fragmentUniforms.baseColor[2] = material.baseColor.z;
    fragmentUniforms.baseColor[3] = std::clamp(material.opacity, 0.0f, 1.0f);
    fragmentUniforms.cameraPosition[0] = impl_->camera.position.x;
    fragmentUniforms.cameraPosition[1] = impl_->camera.position.y;
    fragmentUniforms.cameraPosition[2] = impl_->camera.position.z;
    fragmentUniforms.cameraPosition[3] = 1.0f;
    fragmentUniforms.lightDirection[0] = -kSunDirection.x;
    fragmentUniforms.lightDirection[1] = -kSunDirection.y;
    fragmentUniforms.lightDirection[2] = -kSunDirection.z;
    fragmentUniforms.materialParameters[0] = std::clamp(material.roughness, 0.045f, 1.0f);
    fragmentUniforms.materialParameters[1] = std::clamp(material.metallic, 0.0f, 1.0f);
    fragmentUniforms.materialParameters[2] = 0.12f;
    fragmentUniforms.materialParameters[3] = 0.0f;
    fragmentUniforms.emissiveColor[0] = material.emissive.x;
    fragmentUniforms.emissiveColor[1] = material.emissive.y;
    fragmentUniforms.emissiveColor[2] = material.emissive.z;
    fragmentUniforms.emissiveColor[3] = 1.0f;

    SDL_PushGPUVertexUniformData(
        impl_->commandBuffer, 0, &vertexUniforms, static_cast<Uint32>(sizeof(vertexUniforms)));
    SDL_PushGPUFragmentUniformData(
        impl_->commandBuffer, 0, &fragmentUniforms,
        static_cast<Uint32>(sizeof(fragmentUniforms)));

    SDL_GPUBufferBinding binding{};
    binding.buffer = it->second.vertexBuffer;
    binding.offset = 0;
    SDL_BindGPUVertexBuffers(impl_->renderPass, 0, &binding, 1);
    SDL_DrawGPUPrimitives(impl_->renderPass, it->second.vertexCount, 1, 0, 0);
}

void Renderer3D::drawTexturedMeshOverlay(
    MeshHandle mesh, const Transform3D& transform,
    TextureHandle texture, const Vec3& tint, float opacity) noexcept {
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
    const float tintUniforms[4] = {
        tint.x, tint.y, tint.z, std::clamp(opacity, 0.0f, 1.0f)};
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

void Renderer3D::endFrame() noexcept {
    if (impl_ == nullptr || !impl_->frameActive) return;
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
        impl_->models.clear();
        impl_->meshes.clear();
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
        impl_->defaultMaterialTexture = 0;
        if (impl_->uiSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->uiSampler);
            impl_->uiSampler = nullptr;
        }
        if (impl_->worldSampler != nullptr) {
            SDL_ReleaseGPUSampler(impl_->device, impl_->worldSampler);
            impl_->worldSampler = nullptr;
        }
        if (impl_->worldTexturePipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->worldTexturePipeline);
            impl_->worldTexturePipeline = nullptr;
        }
        if (impl_->uiPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->uiPipeline);
            impl_->uiPipeline = nullptr;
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
        if (impl_->overlayPipeline != nullptr) {
            SDL_ReleaseGPUGraphicsPipeline(impl_->device, impl_->overlayPipeline);
            impl_->overlayPipeline = nullptr;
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
