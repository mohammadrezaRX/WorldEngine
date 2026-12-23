#include "YourWorld/Renderer/Renderer2D.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>

namespace yw::renderer {

class Renderer2D::Impl final {
public:
    SDL_Renderer* handle = nullptr;
};

namespace {

bool applyColor(SDL_Renderer* renderer, Color color) {
    if (renderer == nullptr) {
        return false;
    }

    if (!SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a)) {
        std::cerr << "[Renderer] SDL_SetRenderDrawColor failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

} // namespace

Renderer2D::Renderer2D() = default;

Renderer2D::~Renderer2D() {
    destroy();
}

bool Renderer2D::create(void* nativeWindow) {
    if (nativeWindow == nullptr) {
        std::cerr << "[Renderer] Cannot create renderer: window handle is null.\n";
        return false;
    }

    if (isReady()) {
        return true;
    }

    impl_ = std::make_unique<Impl>();
    auto* window = static_cast<SDL_Window*>(nativeWindow);
    impl_->handle = SDL_CreateRenderer(window, nullptr);

    if (impl_->handle == nullptr) {
        std::cerr << "[Renderer] SDL_CreateRenderer failed: " << SDL_GetError() << '\n';
        impl_.reset();
        return false;
    }

    if (!SDL_SetRenderDrawBlendMode(impl_->handle, SDL_BLENDMODE_BLEND)) {
        std::cerr << "[Renderer] Could not enable alpha blending: " << SDL_GetError() << '\n';
    }

    std::cout << "[Renderer] YourWorld Renderer2D initialized (SDL3 backend).\n";
    return true;
}

bool Renderer2D::clear(Color color) {
    if (!isReady() || !applyColor(impl_->handle, color)) {
        return false;
    }

    if (!SDL_RenderClear(impl_->handle)) {
        std::cerr << "[Renderer] SDL_RenderClear failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

bool Renderer2D::drawLine(Vec2 from, Vec2 to, Color color) {
    if (!isReady() || !applyColor(impl_->handle, color)) {
        return false;
    }

    if (!SDL_RenderLine(impl_->handle, from.x, from.y, to.x, to.y)) {
        std::cerr << "[Renderer] SDL_RenderLine failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

bool Renderer2D::drawRect(Rect rect, Color color) {
    if (!isReady() || rect.width <= 0.0F || rect.height <= 0.0F ||
        !applyColor(impl_->handle, color)) {
        return false;
    }

    const SDL_FRect nativeRect{rect.x, rect.y, rect.width, rect.height};
    if (!SDL_RenderRect(impl_->handle, &nativeRect)) {
        std::cerr << "[Renderer] SDL_RenderRect failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

bool Renderer2D::fillRect(Rect rect, Color color) {
    if (!isReady() || rect.width <= 0.0F || rect.height <= 0.0F ||
        !applyColor(impl_->handle, color)) {
        return false;
    }

    const SDL_FRect nativeRect{rect.x, rect.y, rect.width, rect.height};
    if (!SDL_RenderFillRect(impl_->handle, &nativeRect)) {
        std::cerr << "[Renderer] SDL_RenderFillRect failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

bool Renderer2D::drawCircle(Vec2 center, float radius, Color color, int segments) {
    if (!isReady() || radius <= 0.0F || radius > 100000.0F ||
        !applyColor(impl_->handle, color)) {
        return false;
    }

    segments = std::clamp(segments, 8, 512);
    constexpr float TwoPi = 6.28318530717958647692F;
    const float step = TwoPi / static_cast<float>(segments);

    for (int index = 0; index < segments; ++index) {
        const float angleA = static_cast<float>(index) * step;
        const float angleB = static_cast<float>(index + 1) * step;

        const float x1 = center.x + std::cos(angleA) * radius;
        const float y1 = center.y + std::sin(angleA) * radius;
        const float x2 = center.x + std::cos(angleB) * radius;
        const float y2 = center.y + std::sin(angleB) * radius;

        if (!SDL_RenderLine(impl_->handle, x1, y1, x2, y2)) {
            std::cerr << "[Renderer] Circle segment failed: " << SDL_GetError() << '\n';
            return false;
        }
    }

    return true;
}

bool Renderer2D::fillCircle(Vec2 center, float radius, Color color) {
    if (!isReady() || radius <= 0.0F || radius > 8192.0F ||
        !applyColor(impl_->handle, color)) {
        return false;
    }

    const int rowLimit = static_cast<int>(std::ceil(radius));
    const float radiusSquared = radius * radius;

    for (int row = -rowLimit; row <= rowLimit; ++row) {
        const float y = static_cast<float>(row);
        const float remaining = radiusSquared - (y * y);
        if (remaining < 0.0F) {
            continue;
        }

        const float halfWidth = std::sqrt(remaining);
        if (!SDL_RenderLine(
                impl_->handle,
                center.x - halfWidth,
                center.y + y,
                center.x + halfWidth,
                center.y + y)) {
            std::cerr << "[Renderer] Filled circle failed: " << SDL_GetError() << '\n';
            return false;
        }
    }

    return true;
}

bool Renderer2D::present() {
    if (!isReady()) {
        return false;
    }

    if (!SDL_RenderPresent(impl_->handle)) {
        std::cerr << "[Renderer] SDL_RenderPresent failed: " << SDL_GetError() << '\n';
        return false;
    }

    return true;
}

bool Renderer2D::isReady() const noexcept {
    return impl_ != nullptr && impl_->handle != nullptr;
}

void Renderer2D::destroy() noexcept {
    if (impl_ != nullptr && impl_->handle != nullptr) {
        SDL_DestroyRenderer(impl_->handle);
        impl_->handle = nullptr;
    }

    impl_.reset();
}

} // namespace yw::renderer