#include "YourWorld/Core/Engine.hpp"

#include "Platform/Window.hpp"
#include "Renderer/Renderer.hpp"

#include <iostream>

namespace yw {

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer renderer;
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
    std::cout << "       YOUR WORLD ENGINE 0.1.0       \n";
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
    std::cout << "[Core] Close the window to exit.\n";
    return true;
}

int Engine::run() {
    if (!impl_->initialized) {
        std::cerr << "[Core] Cannot run: engine is not initialized.\n";
        return 1;
    }

    bool running = true;
    while (running) {
        running = impl_->window.processEvents();
        if (!running) {
            break;
        }

        // Temporary SDL3-backed clear. The engine-facing Renderer API is ours;
        // a dedicated 2D/3D graphics backend will replace this implementation later.
        impl_->renderer.clear(18, 22, 31, 255);
        impl_->renderer.present();
    }

    std::cout << "[Core] Main loop stopped.\n";
    return 0;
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
