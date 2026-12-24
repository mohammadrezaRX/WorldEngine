#pragma once

#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace yw::renderer {

using MeshHandle = std::uint32_t;
using TextureHandle = std::uint32_t;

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

struct PbrTextureSet3D final {
    TextureHandle baseColor = 0;
    TextureHandle normal = 0;
    TextureHandle roughness = 0;
    TextureHandle ambientOcclusion = 0;
    TextureHandle metallicRoughness = 0;
    TextureHandle emissive = 0;
};

class Renderer3D final {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] MeshHandle createMesh(const Mesh3D& mesh);
    void destroyMesh(MeshHandle handle) noexcept;
    [[nodiscard]] TextureHandle createUiTexture(const std::string& path);
    [[nodiscard]] TextureHandle createWorldTexture(const std::string& path,
        std::uint32_t maxDimension = 1024);
    [[nodiscard]] TextureHandle createWorldTextureFromMemory(
        const std::uint8_t* encodedBytes, std::size_t encodedSize,
        std::uint32_t maxDimension = 1024);
    void destroyUiTexture(TextureHandle handle) noexcept;
    void drawTexturedMeshOverlay(MeshHandle mesh, const Transform3D& transform,
        TextureHandle texture, const Vec3& tint = {1.0f, 1.0f, 1.0f}) noexcept;

    [[nodiscard]] bool createSandResources(const std::string& textureDirectory);
    [[nodiscard]] bool updateSandInstances(const std::vector<SandRenderInstance>& instances);
    [[nodiscard]] bool updateDustInstances(const std::vector<DustRenderInstance>& instances);
    [[nodiscard]] bool updateSandSurface(const std::vector<MeshVertex3D>& vertices);
    void drawSandGround() noexcept;
    void drawSandSurface() noexcept;
    void drawSandParticles() noexcept;
    void drawDustParticles() noexcept;

    void setCamera(const Camera3D& camera) noexcept;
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
