#pragma once

#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/ModelLoader3D.hpp"
#include "YourWorld/Renderer/MeshDisplacement3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace yw::renderer {

using MeshHandle = std::uint32_t;
using ModelHandle = std::uint32_t;
using TextureHandle = std::uint32_t;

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
    std::string height;
};

// CPU-side source references; the renderer's material cache performs GPU upload.
struct PbrTextureSet3D final {
    TextureSource3D baseColor, normal, roughness, ambientOcclusion;
    TextureSource3D metallicRoughness, emissive;
    TextureSource3D clearcoat, clearcoatRoughness, clearcoatNormal;
    TextureSource3D height;
};
struct ModelLoadOptions3D final {
    // Zero keeps source textures at their authored resolution.
    std::uint32_t maxTextureDimension = 0;
    bool fitToBounds = false;
    Vec3 targetBounds{1.0f, 1.0f, 1.0f};
    bool requireBaseColorTexture = false;
    // Optional true CPU-side geometry displacement before GPU upload.
    std::string displacementTexturePath;
    float displacementScale = 0.0f;
    float displacementMidlevel = 0.5f;
    std::uint32_t displacementSubdivisions = 4;
    TextureTransform3D displacementTextureTransform{};
};
struct ModelPartInfo3D final {
    std::string name;
    std::string materialName;
    Material3D material{};
};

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

enum class LocalLightType3D : std::uint8_t {
    Point,
    Spot
};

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
inline constexpr std::size_t MaxReflectionProbes3D = 4;
using ReflectionProbeHandle3D = std::uint32_t;

struct ReflectionProbeDesc3D final {
    // Linear HDR .hdr or LDR equirectangular environment image.
    std::string environmentMapPath;
    Vec3 center{};
    Vec3 extents{10.0f, 10.0f, 10.0f};
    float blendDistance = 2.0f;
    float intensity = 1.0f;
};

class Renderer3D final {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] MeshHandle createMesh(const Mesh3D& mesh);
    // Build actual displaced geometry from a linear height field, then upload it.
    [[nodiscard]] MeshHandle createDisplacedMesh(
        const Mesh3D& source, const TextureSource3D& heightMap,
        const GeometryDisplacementOptions3D& options,
        std::string* error = nullptr);
    void destroyMesh(MeshHandle handle) noexcept;

    [[nodiscard]] ModelHandle createModel(const Mesh3D& model, std::string* error = nullptr);
    [[nodiscard]] ModelHandle loadModel(const std::string& path, std::string* error = nullptr);
    [[nodiscard]] ModelHandle loadModel(const std::string& path,
        const ModelLoadOptions3D& options, std::string* error = nullptr);
    void destroyModel(ModelHandle handle) noexcept;
    void drawModel(ModelHandle handle, const Transform3D& transform) noexcept;
    [[nodiscard]] std::size_t getModelPartCount(ModelHandle handle) const noexcept;
    [[nodiscard]] bool getModelPartInfo(
        ModelHandle handle, std::size_t partIndex, ModelPartInfo3D& output) const;
    [[nodiscard]] bool setModelPartMaterial(
        ModelHandle handle, std::size_t partIndex, const Material3D& material) noexcept;

    [[nodiscard]] TextureHandle createUiTexture(const std::string& path);
    // Upload tightly packed or row-pitched RGBA8 pixels as a sampled UI texture.
    [[nodiscard]] TextureHandle createUiTextureFromRGBA(
        const std::uint8_t* pixels, std::uint32_t width, std::uint32_t height,
        std::uint32_t rowPitch);
    [[nodiscard]] TextureHandle createWorldTexture(const std::string& path);
    [[nodiscard]] TextureHandle createWorldTextureFromMemory(
        const std::uint8_t* encodedBytes, std::size_t encodedSize);
    void destroyUiTexture(TextureHandle handle) noexcept;
    void destroyWorldTexture(TextureHandle handle) noexcept;
    void drawTexturedMeshOverlay(MeshHandle mesh, const Transform3D& transform,
        TextureHandle texture, const Vec3& tint = {1.0f, 1.0f, 1.0f},
        float opacity = 1.0f) noexcept;

    [[nodiscard]] bool loadPbrTextureSet(const PbrTextureSetPaths3D& paths,
        PbrTextureSet3D& output, std::string* error = nullptr);
    void destroyPbrTextureSet(PbrTextureSet3D& textures) noexcept;
    void drawPbrTexturedMesh(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material, const PbrTextureSet3D& textures) noexcept;

    [[nodiscard]] bool createSandResources(const std::string& textureDirectory);
    [[nodiscard]] bool updateSandInstances(const std::vector<SandRenderInstance>& instances);
    [[nodiscard]] bool updateDustInstances(const std::vector<DustRenderInstance>& instances);
    [[nodiscard]] bool updateSandSurface(const std::vector<MeshVertex3D>& vertices);
    void drawSandGround() noexcept;
    void drawSandSurface() noexcept;
    void drawSandParticles() noexcept;
    void drawDustParticles() noexcept;

    void setCamera(const Camera3D& camera) noexcept;
    // Load HDR/LDR equirectangular maps into GGX specular mips and diffuse SH.
    [[nodiscard]] bool setEnvironmentMap(
        const std::string& path, float intensity = 1.0f, std::string* error = nullptr);
    // Upload linear-light RGBA32F equirectangular pixels as a global HDR environment.
    [[nodiscard]] bool setEnvironmentMapFromPixels(
        const float* rgbaPixels, std::uint32_t width, std::uint32_t height,
        float intensity = 1.0f, std::string* error = nullptr);
    void clearEnvironmentMap() noexcept;
    [[nodiscard]] ReflectionProbeHandle3D addReflectionProbe(
        const ReflectionProbeDesc3D& description, std::string* error = nullptr);
    [[nodiscard]] bool removeReflectionProbe(ReflectionProbeHandle3D handle) noexcept;
    // Up to MaxLocalLights3D point/spot lights are evaluated by the PBR shader.
    void setLights(const std::vector<LocalLight3D>& lights) noexcept;

    // Render an explicit directional shadow-caster pass, then resume the active
    // scene pass. lightDirection points from shaded surfaces toward the light.
    [[nodiscard]] bool beginDirectionalShadowPass(
        const Vec3& lightDirection, float shadowDistance = 180.0f,
        std::uint32_t resolution = 2048);
    void drawShadowMesh(MeshHandle mesh, const Transform3D& transform) noexcept;
    void drawShadowModel(ModelHandle model, const Transform3D& transform) noexcept;
    [[nodiscard]] bool endDirectionalShadowPass() noexcept;

    void drawSky(float elapsedSeconds, const Vec3& sunDirection) noexcept;
    void beginFrame(Color clearColor = {17, 22, 31, 255}) noexcept;
    // Legacy single-material draw and material-per-submesh draw.
    void drawMesh(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material) noexcept;
    void drawMesh(MeshHandle mesh, const Transform3D& transform) noexcept;
    void drawMeshOverlay(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material) noexcept;
    void endFrame() noexcept;
    void destroy() noexcept;

    [[nodiscard]] bool isReady() const noexcept;
    [[nodiscard]] bool isVSyncEnabled() const noexcept;

private:
    void drawMeshRange(MeshHandle mesh, const Transform3D& transform,
        const Material3D& material, std::uint32_t firstVertex,
        std::uint32_t vertexCount, bool overlay) noexcept;

    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::renderer
