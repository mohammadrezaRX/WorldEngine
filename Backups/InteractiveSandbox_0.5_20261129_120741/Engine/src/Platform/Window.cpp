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
    impl_->handle = SDL_CreateWindow(title.c_str(), width, height, SDL_WINDOW_RESIZABLE);
    if (impl_->handle == nullptr) {
        std::cerr << "[Platform] SDL_CreateWindow failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }

    std::cout << "[Platform] Window created: " << title << " (" << width << 'x' << height << ")\n";
    return true;
}

bool Window::pollEvent(WindowEvent& event) {
    event = {};
    if (impl_ == nullptr || impl_->handle == nullptr) {
        return false;
    }

    SDL_Event nativeEvent{};
    if (!SDL_PollEvent(&nativeEvent)) {
        return false;
    }

    switch (nativeEvent.type) {
    case SDL_EVENT_QUIT:
    case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
        event.type = EventType::Quit;
        break;

    case SDL_EVENT_KEY_DOWN:
        event.type = EventType::KeyDown;
        event.repeat = nativeEvent.key.repeat;
        switch (nativeEvent.key.key) {
        case SDLK_SPACE: event.key = KeyCode::Space; break;
        case SDLK_R: event.key = KeyCode::R; break;
        case SDLK_G: event.key = KeyCode::G; break;
        case SDLK_1: event.key = KeyCode::One; break;
        case SDLK_2: event.key = KeyCode::Two; break;
        default: event.key = KeyCode::Unknown; break;
        }
        break;

    case SDL_EVENT_MOUSE_BUTTON_DOWN:
        event.type = EventType::MouseButtonDown;
        event.mouseX = nativeEvent.button.x;
        event.mouseY = nativeEvent.button.y;
        event.leftMouseButton = nativeEvent.button.button == SDL_BUTTON_LEFT;
        break;

    default:
        event.type = EventType::None;
        break;
    }

    return true;
}

void* Window::nativeHandle() const noexcept {
    return (impl_ != nullptr) ? impl_->handle : nullptr;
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