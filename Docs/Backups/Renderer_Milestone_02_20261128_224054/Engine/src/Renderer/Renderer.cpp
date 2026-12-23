#include "Renderer/Renderer.hpp"

#include <SDL3/SDL.h>

#include <iostream>

namespace yw::renderer {

class Renderer::Impl final {
public:
    SDL_Renderer* handle = nullptr;
};

Renderer::~Renderer() {
    destroy();
}

bool Renderer::create(void* nativeWindow) {
    if (nativeWindow == nullptr) {
        std::cerr << "[Renderer] Cannot create renderer: window handle is null.\n";
        return false;
    }

    if (impl_ != nullptr && impl_->handle != nullptr) {
        return true;
    }

    if (impl_ == nullptr) {
        impl_ = new Impl{};
    }

    auto* window = static_cast<SDL_Window*>(nativeWindow);
    impl_->handle = SDL_CreateRenderer(window, nullptr);

    if (impl_->handle == nullptr) {
        std::cerr << "[Renderer] SDL_CreateRenderer failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }

    std::cout << "[Renderer] SDL3 renderer initialized.\n";
    return true;
}

void Renderer::clear(std::uint8_t red, std::uint8_t green, std::uint8_t blue, std::uint8_t alpha) {
    if (impl_ == nullptr || impl_->handle == nullptr) {
        return;
    }

    SDL_SetRenderDrawColor(impl_->handle, red, green, blue, alpha);
    SDL_RenderClear(impl_->handle);
}

void Renderer::present() {
    if (impl_ != nullptr && impl_->handle != nullptr) {
        SDL_RenderPresent(impl_->handle);
    }
}

void Renderer::destroy() noexcept {
    if (impl_ == nullptr) {
        return;
    }

    if (impl_->handle != nullptr) {
        SDL_DestroyRenderer(impl_->handle);
        impl_->handle = nullptr;
    }

    delete impl_;
    impl_ = nullptr;
}

} // namespace yw::renderer
