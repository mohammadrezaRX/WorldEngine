#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Core/Diagnostics.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <iostream>
#include <thread>

namespace yw {
namespace {
using Clock = std::chrono::steady_clock;
constexpr float kMaximumDeltaSeconds = 0.1f;
constexpr float kTargetFrameSeconds = 1.0f / 60.0f;

InputEvent convertEvent(const platform::WindowEvent& source) noexcept {
    InputEvent result{};
    result.type = static_cast<InputEventType>(source.type);
    result.key = static_cast<KeyCode>(source.key);
    result.mouseX = source.mouseX;
    result.mouseY = source.mouseY;
    result.mouseDeltaX = source.mouseDeltaX;
    result.mouseDeltaY = source.mouseDeltaY;
    result.wheelY = source.wheelY;
    result.repeat = source.repeat;
    result.leftMouseButton = source.leftMouseButton;
    result.rightMouseButton = source.rightMouseButton;
    result.middleMouseButton = source.middleMouseButton;
    result.touchX = source.touchX;
    result.touchY = source.touchY;
    result.touchPressure = source.touchPressure;
    result.touchId = source.touchId;
    result.fingerId = source.fingerId;
    return result;
}
} // namespace

class Engine::Impl final : public ApplicationContext {
public:
    platform::Window window;
    renderer::Renderer3D rendererBackend;
    bool initialized = false;
    bool running = false;

    [[nodiscard]] renderer::Renderer3D& renderer() noexcept override {
        return rendererBackend;
    }
    void getWindowSize(int& width, int& height) const noexcept override {
        window.getSize(width, height);
    }
    void setWindowTitle(const std::string& title) noexcept override {
        window.setTitle(title);
    }
    void setRelativeMouseMode(bool enabled) noexcept override {
        window.setRelativeMouseMode(enabled);
    }
    void requestStop() noexcept override {
        running = false;
    }
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}
Engine::~Engine() { shutdown(); }

bool Engine::initialize(const EngineConfig& config) {
    if (impl_ == nullptr) {
        (void)diagnostics::reportError(
            "Engine allocation failed", "Engine implementation pointer is null.");
        return false;
    }
    if (impl_->initialized) return true;

    if (!impl_->window.create(
        config.windowTitle, config.windowWidth, config.windowHeight, true)) {
        const std::string details = std::string("SDL window creation failed: ") + SDL_GetError();
        std::cerr << "[WorldEngine] " << details << '\n';
        (void)diagnostics::reportError("Window initialization failed", details);
        return false;
    }

    if (!impl_->rendererBackend.create(impl_->window.nativeHandle())) {
        const std::string details = std::string(
            "Vulkan Renderer3D initialization failed: ") + SDL_GetError();
        std::cerr << "[WorldEngine] " << details << '\n';
        (void)diagnostics::reportError("Vulkan renderer initialization failed", details);
        impl_->rendererBackend.destroy();
        impl_->window.destroy();
        return false;
    }

    impl_->initialized = true;
    std::cout << "[WorldEngine] Engine host initialized.\n";
    return true;
}
int Engine::run(Application& application) {
    if (impl_ == nullptr || !impl_->initialized) {
        constexpr const char* details =
            "Initialize the engine before running an application.";
        std::cerr << "[WorldEngine] " << details << '\n';
        (void)diagnostics::reportError(
            "Engine run requested before initialization", details);
        return 1;
    }

    impl_->running = true;
    const auto safeShutdown = [&]() noexcept {
        try {
            application.onShutdown(*impl_);
        } catch (const std::exception& error) {
            (void)diagnostics::reportError(
                "Exception during application shutdown", error.what());
        } catch (...) {
            (void)diagnostics::reportError(
                "Unknown exception during application shutdown",
                "Application::onShutdown threw a non-standard C++ exception.");
        }
    };

    try {
        const bool applicationReady = application.onStart(*impl_);
        if (!applicationReady) {
            impl_->running = false;
            safeShutdown();
            return 1;
        }

        auto previousFrame = Clock::now();
        while (impl_->running) {
            const auto frameStart = Clock::now();
            platform::WindowEvent nativeEvent{};
            while (impl_->window.pollEvent(nativeEvent)) {
                const InputEvent event = convertEvent(nativeEvent);
                application.onEvent(event, *impl_);
                if (event.type == InputEventType::Quit) {
                    impl_->running = false;
                    break;
                }
            }
            if (!impl_->running) break;

            const float deltaTime = std::clamp(
                std::chrono::duration<float>(frameStart - previousFrame).count(),
                0.0f, kMaximumDeltaSeconds);
            previousFrame = frameStart;
            application.onUpdate(deltaTime, *impl_);
            if (!impl_->running) break;

            renderer::Camera3D camera = application.getCamera();
            int width = 0;
            int height = 0;
            impl_->window.getSize(width, height);
            if (width > 0 && height > 0) {
                camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
            }

            impl_->rendererBackend.beginFrame();
            impl_->rendererBackend.setCamera(camera);
            application.onRender(*impl_);
            impl_->rendererBackend.endFrame();

            const auto frameWork = Clock::now() - frameStart;
            const auto frameBudget = std::chrono::duration<double>(kTargetFrameSeconds);
            if (!impl_->rendererBackend.isVSyncEnabled() && frameWork < frameBudget) {
                std::this_thread::sleep_for(frameBudget - frameWork);
            }
        }

        safeShutdown();
        return 0;
    } catch (const std::exception& error) {
        impl_->running = false;
        (void)diagnostics::reportError(
            "Unhandled C++ exception in game loop", error.what());
        safeShutdown();
        return 1;
    } catch (...) {
        impl_->running = false;
        (void)diagnostics::reportError(
            "Unknown exception in game loop",
            "A game callback threw a non-standard C++ exception.");
        safeShutdown();
        return 1;
    }
}
void Engine::requestStop() noexcept {
    if (impl_ != nullptr) impl_->requestStop();
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->running = false;
    impl_->rendererBackend.destroy();
    impl_->window.destroy();
    impl_->initialized = false;
}

} // namespace yw
