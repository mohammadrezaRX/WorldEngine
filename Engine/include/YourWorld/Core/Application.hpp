#pragma once

#include "YourWorld/Core/InputEvent.hpp"
#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

#include <string>

namespace yw {

// Narrow application-facing access to engine services. The concrete window
// implementation remains private to the engine.
class ApplicationContext {
public:
    virtual ~ApplicationContext() = default;

    [[nodiscard]] virtual renderer::Renderer3D& renderer() noexcept = 0;
    virtual void getWindowSize(int& width, int& height) const noexcept = 0;
    virtual void setWindowTitle(const std::string& title) noexcept = 0;
    virtual void setRelativeMouseMode(bool enabled) noexcept = 0;
    virtual void requestStop() noexcept = 0;
};

// Implemented by a game project. Game state and gameplay stay outside Engine.
class Application {
public:
    virtual ~Application() = default;

    [[nodiscard]] virtual bool onStart(ApplicationContext& context) {
        (void)context;
        return true;
    }
    virtual void onEvent(const InputEvent& event, ApplicationContext& context) {
        (void)event;
        (void)context;
    }
    virtual void onUpdate(float deltaTime, ApplicationContext& context) {
        (void)deltaTime;
        (void)context;
    }
    [[nodiscard]] virtual renderer::Camera3D getCamera() const { return {}; }
    virtual void onRender(ApplicationContext& context) = 0;
    virtual void onShutdown(ApplicationContext& context) { (void)context; }
};

} // namespace yw
