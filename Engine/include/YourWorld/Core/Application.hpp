#pragma once
#include "YourWorld/Core/InputEvent.hpp"
#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

namespace yw {
// Implement this interface in each consuming game project.
// The engine owns the native window, Vulkan-backed renderer, and frame loop;
// the application owns its scene, gameplay, and simulation state.
class Application {
public:
    virtual ~Application() = default;
    virtual void onStart() {}
    virtual void onEvent(const InputEvent& event) { (void)event; }
    virtual void onUpdate(float deltaTime) { (void)deltaTime; }
    [[nodiscard]] virtual renderer::Camera3D getCamera() const { return {}; }
    virtual void onRender(renderer::Renderer3D& renderer) = 0;
    virtual void onShutdown() {}
};
} // namespace yw
