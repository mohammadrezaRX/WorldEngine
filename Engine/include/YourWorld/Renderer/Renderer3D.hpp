#pragma once

#include "YourWorld/Assets/Model3D.hpp"
#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace yw::renderer {

using MeshHandle = std::uint32_t;
using TextureHandle = std::uint32_t;
using ModelHandle = std::uint32_t;

struct SandRenderInstance final {
    Vec3 position{};
    Vec3 scale{0.04f, 0.03f, 0.035f};
    Vec3 tint{1.0f, 1.0f, 1.0f};
    float textureScale = 1.0f;
    float rotationSeed = 0.0f;
};

struct DustRenderInstance final {
    Vec3 position{};
    float size = 0.5f;
    Vec3 tint{0.78f, 0.72f, 0.60f};
    float opacity = 0.5f;
    float rotation = 0.0f;
    float textureFrame = 0.0f;
};

struct PbrTextureSetPaths3D final {
    std::string baseColor;
    std::string normal;
    std::string roughness;
    std::string ambientOcclusion;
    std::string metallicRoughness;
    std::string emissive;
    std::string clearcoat;
    std::string clearcoatRoughness;
    std::string clearcoatNormal;
};

struct PbrTextureSet3D final {
    TextureHandle baseColor = 0;
    TextureHandle normal = 0;
    TextureHandle roughness = 0;
    TextureHandle ambientOcclusion = 0;
    TextureHandle metallicRoughness = 0;
    TextureHandle emissive = 0;
    TextureHandle clearcoat = 0;
    TextureHandle clearcoatRoughness = 0;
    TextureHandle clearcoatNormal = 0;
};

struct ModelPartInfo3D final {
    std::string name;
    std::string materialName;
    Material3D material{};
};

enum class LocalLightType3D : std::uint8_t { Point, Spot };

struct LocalLight3D final {
    Vec3 position{};
    Vec3 direction{0.0f, -1.0f, 0.0f};
    Vec3 color{1.0f, 1.0f, 1.0f};
    float intensity = 1.0f;
    float range = 10.0f;
    float innerConeCos = 0.90f;
    float outerConeCos = 0.80f;
    LocalLightType3D type = LocalLightType3D::Point;
};

inline constexpr std::size_t MaxLocalLights3D = 8;

struct ModelLoadOptions3D final {
    std::uint32_t maxTextureDimension = 1024;
    bool fitToBounds = false;
    Vec3 targetBounds{1.0f, 1.0f, 1.0f};
    bool requireBaseColorTexture = false;
};

class Renderer3D final {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] MeshHandle createMesh(const Mesh3D& mesh);
    [[nodiscard]] ModelHandle createModel(const assets::Model3D& model,
        std::uint32_t maxTextureDimension = 1024, std::string* error = nullptr);
    [[nodiscard]] ModelHandle loadModel(const std::string& path,
        std::uint32_t maxTextureDimension = 1024, std::string* error = nullptr);
    [[nodiscard]] ModelHandle loadModel(const std::string& path,
        const ModelLoadOptions3D& options, std::string* error = nullptr);
    void destroyModel(ModelHandle handle) noexcept;
    void drawModel(ModelHandle handle, const Transform3D& transform) noexcept;
    [[nodiscard]] std::size_t getModelPartCount(ModelHandle handle) const noexcept;
    [[nodiscard]] bool getModelPartInfo(
        ModelHandle handle, std::size_t partIndex, ModelPartInfo3D& output) const;
    [[nodiscard]] bool setModelPartMaterial(
        ModelHandle handle, std::size_t partIndex, const Material3D& material) noexcept;
    void destroyMesh(MeshHandle handle) noexcept;
    [[nodiscard]] TextureHandle createUiTexture(const std::string& path);
    [[nodiscard]] TextureHandle createWorldTexture(const std::string& path,
        std::uint32_t maxDimension = 1024);
    [[nodiscard]] TextureHandle createWorldTextureFromMemory(
        const std::uint8_t* encodedBytes, std::size_t encodedSize,
        std::uint32_t maxDimension = 1024);
    [[nodiscard]] bool loadPbrTextureSet(const PbrTextureSetPaths3D& paths,
        PbrTextureSet3D& output, std::uint32_t maxTextureDimension = 1024,
        std::string* error = nullptr);
    void destroyWorldTexture(TextureHandle handle) noexcept;
    void destroyPbrTextureSet(PbrTextureSet3D& textures) noexcept;
    void destroyUiTexture(TextureHandle handle) noexcept;
    void drawTexturedMeshOverlay(MeshHandle mesh, const Transform3D& transform,
        TextureHandle texture, const Vec3& tint = {1.0f, 1.0f, 1.0f},
        float opacity = 1.0f) noexcept;

    [[nodiscard]] bool createSandResources(const std::string& textureDirectory);
    [[nodiscard]] bool updateSandInstances(const std::vector<SandRenderInstance>& instances);
    [[nodiscard]] bool updateDustInstances(const std::vector<DustRenderInstance>& instances);
    [[nodiscard]] bool updateSandSurface(const std::vector<MeshVertex3D>& vertices);
    void drawSandGround() noexcept;
    void drawSandSurface() noexcept;
    void drawSandParticles() noexcept;
    void drawDustParticles() noexcept;

    void setCamera(const Camera3D& camera) noexcept;
    void setLights(const std::vector<LocalLight3D>& lights) noexcept;
    void drawSky(float elapsedSeconds, const Vec3& sunDirection) noexcept;
    void beginFrame(Color clearColor = {17, 22, 31, 255}) noexcept;
    void drawMesh(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material) noexcept;
    void drawPbrTexturedMesh(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material, const PbrTextureSet3D& textures,
        float tilingU = 1.0f, float tilingV = 1.0f) noexcept;
    void drawMeshOverlay(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material) noexcept;
    void endFrame() noexcept;
    void destroy() noexcept;

    [[nodiscard]] bool isReady() const noexcept;
    [[nodiscard]] bool isVSyncEnabled() const noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::renderer
