#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"
#include "Platform/Window.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include <algorithm>
#include <chrono>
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
    return result;
}
}

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer3D renderer;
    bool initialized = false;
    bool running = false;
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}
Engine::~Engine() { shutdown(); }

bool Engine::initialize(const EngineConfig& config) {
    if (impl_ == nullptr) return false;
    if (impl_->initialized) return true;
    if (!impl_->window.create(config.windowTitle, config.windowWidth, config.windowHeight, true)) {
        std::cerr << "[WorldEngine] Window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[WorldEngine] Renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }
    impl_->initialized = true;
    std::cout << "[WorldEngine] Engine host initialized.\n";
    return true;
}

int Engine::run(Application& application) {
    if (impl_ == nullptr || !impl_->initialized) {
        std::cerr << "[WorldEngine] Initialize the engine before running an application.\n";
        return 1;
    }

    impl_->running = true;
    application.onStart();
    auto previousFrame = Clock::now();

    while (impl_->running) {
        const auto frameStart = Clock::now();
        platform::WindowEvent nativeEvent{};
        while (impl_->window.pollEvent(nativeEvent)) {
            const InputEvent event = convertEvent(nativeEvent);
            application.onEvent(event);
            if (event.type == InputEventType::Quit ||
                (event.type == InputEventType::KeyDown && event.key == KeyCode::Escape)) {
                impl_->running = false;
                break;
            }
        }
        if (!impl_->running) break;

        const float deltaTime = std::clamp(
            std::chrono::duration<float>(frameStart - previousFrame).count(),
            0.0f, kMaximumDeltaSeconds);
        previousFrame = frameStart;
        application.onUpdate(deltaTime);

        renderer::Camera3D camera = application.getCamera();
        int width = 0;
        int height = 0;
        impl_->window.getSize(width, height);
        if (width > 0 && height > 0) {
            camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        }

        impl_->renderer.beginFrame();
        impl_->renderer.setCamera(camera);
        application.onRender(impl_->renderer);
        impl_->renderer.endFrame();

        const auto frameWork = Clock::now() - frameStart;
        const auto frameBudget = std::chrono::duration<double>(kTargetFrameSeconds);
        if (!impl_->renderer.isVSyncEnabled() && frameWork < frameBudget) {
            std::this_thread::sleep_for(frameBudget - frameWork);
        }
    }

    application.onShutdown();
    return 0;
}

void Engine::requestStop() noexcept {
    if (impl_ != nullptr) impl_->running = false;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->running = false;
    impl_->renderer.destroy();
    impl_->window.destroy();
    impl_->initialized = false;
}
} // namespace yw
