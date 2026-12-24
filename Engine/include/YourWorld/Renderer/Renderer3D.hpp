#pragma once

#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstddef>\n#include <cstdint>
#include <string>
#include <vector>

namespace yw::renderer {

using MeshHandle = std::uint32_t;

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

class Renderer3D final {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] MeshHandle createMesh(const Mesh3D& mesh);
    void destroyMesh(MeshHandle handle) noexcept;

    [[nodiscard]] bool createSandResources(const std::string& textureDirectory);
    [[nodiscard]] bool updateSandInstances(const std::vector<SandRenderInstance>& instances);
    [[nodiscard]] bool updateDustInstances(const std::vector<DustRenderInstance>& instances);
    [[nodiscard]] bool updateSandSurface(const std::vector<MeshVertex3D>& vertices);
    void drawSandGround() noexcept;
    void drawSandSurface() noexcept;
    void drawSandParticles() noexcept;
    void drawDustParticles() noexcept;

    void setCamera(const Camera3D& camera) noexcept;
    // Up to MaxLocalLights3D point/spot lights are evaluated by the PBR shader.
    void setLights(const std::vector<LocalLight3D>& lights) noexcept;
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
