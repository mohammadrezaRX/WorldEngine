#pragma once

#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstdint>

namespace yw::renderer {

using MeshHandle = std::uint32_t;

class Renderer3D final {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] MeshHandle createMesh(const Mesh3D& mesh);
    void destroyMesh(MeshHandle handle) noexcept;

    void setCamera(const Camera3D& camera) noexcept;
    void beginFrame(Color clearColor = {17, 22, 31, 255}) noexcept;
    void drawMesh(MeshHandle mesh, const Transform3D& transform,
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
