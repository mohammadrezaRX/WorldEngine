#include "Platform/Window.hpp"

#include <SDL3/SDL.h>

#include <iostream>

namespace yw::platform {

class Window::Impl final {
public:
    SDL_Window* handle = nullptr;
    bool ownsSdlVideo = false;
};

Window::~Window() {
    destroy();
}

bool Window::create(const std::string& title, int width, int height) {
    if (impl_ != nullptr && impl_->handle != nullptr) {
        return true;
    }

    if (width <= 0 || height <= 0) {
        std::cerr << "[Platform] Invalid window dimensions.\n";
        return false;
    }

    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::cerr << "[Platform] SDL_Init failed: " << SDL_GetError() << '\n';
        return false;
    }

    if (impl_ == nullptr) {
        impl_ = new Impl{};
    }
    impl_->ownsSdlVideo = true;
    impl_->handle = SDL_CreateWindow(
        title.c_str(),
        width,
        height,
        SDL_WINDOW_RESIZABLE
    );

    if (impl_->handle == nullptr) {
        std::cerr << "[Platform] SDL_CreateWindow failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }

    std::cout << "[Platform] Window created: " << title << '\n';
    return true;
}

bool Window::processEvents() {
    if (impl_ == nullptr || impl_->handle == nullptr) {
        return false;
    }

    const SDL_WindowID windowId = SDL_GetWindowID(impl_->handle);
    SDL_Event event{};

    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_EVENT_QUIT) {
            return false;
        }

        if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED &&
            event.window.windowID == windowId) {
            return false;
        }
    }

    return true;
}

void* Window::nativeHandle() const noexcept {
    if (impl_ == nullptr) {
        return nullptr;
    }

    return impl_->handle;
}

void Window::destroy() noexcept {
    if (impl_ == nullptr) {
        return;
    }

    if (impl_->handle != nullptr) {
        SDL_DestroyWindow(impl_->handle);
        impl_->handle = nullptr;
    }

    if (impl_->ownsSdlVideo) {
        SDL_Quit();
        impl_->ownsSdlVideo = false;
    }

    delete impl_;
    impl_ = nullptr;
}

} // namespace yw::platform