#include "YourWorld/Core/Engine.hpp"

#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Renderer/Renderer2D.hpp"
#include "Platform/Window.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>

namespace yw {

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer2D renderer;
    bool initialized = false;
};

Engine::Engine()
    : impl_(std::make_unique<Impl>()) {
}

Engine::~Engine() {
    shutdown();
}

bool Engine::initialize() {
    if (impl_->initialized) {
        return true;
    }

    std::cout << "====================================\n";
    std::cout << "       YOUR WORLD ENGINE 0.2.0       \n";
    std::cout << "====================================\n";
    std::cout << "[Core] Initializing engine...\n";

    if (!impl_->window.create("Your World Engine", 1280, 720)) {
        std::cerr << "[Core] Window initialization failed.\n";
        return false;
    }

    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] Renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }

    impl_->initialized = true;
    std::cout << "[Core] Engine initialized successfully.\n";
    std::cout << "[Core] Starting application frame loop...\n";
    return true;
}

int Engine::run(Application& application) {
    if (!impl_->initialized) {
        std::cerr << "[Core] Cannot run: engine is not initialized.\n";
        return 1;
    }

    application.onStart();

    using Clock = std::chrono::steady_clock;
    auto previousFrame = Clock::now();
    bool running = true;
    int exitCode = 0;

    while (running) {
        running = impl_->window.processEvents();
        if (!running) {
            break;
        }

        const auto currentFrame = Clock::now();
        float deltaTime = std::chrono::duration<float>(currentFrame - previousFrame).count();
        previousFrame = currentFrame;
        deltaTime = std::clamp(deltaTime, 0.0F, 0.1F);

        application.onUpdate(deltaTime);

        if (!impl_->renderer.clear({18, 22, 31, 255})) {
            std::cerr << "[Core] Failed to clear the frame.\n";
            exitCode = 1;
            break;
        }

        application.onRender(impl_->renderer);

        if (!impl_->renderer.present()) {
            std::cerr << "[Core] Failed to present the frame.\n";
            exitCode = 1;
            break;
        }
    }

    application.onShutdown();
    std::cout << "[Core] Application frame loop stopped.\n";
    return exitCode;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) {
        return;
    }

    impl_->renderer.destroy();
    impl_->window.destroy();

    if (impl_->initialized) {
        std::cout << "[Core] Engine shutdown complete.\n";
    }

    impl_->initialized = false;
}

} // namespace yw