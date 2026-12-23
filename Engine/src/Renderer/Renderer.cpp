#include "YourWorld/Renderer/Renderer2D.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <iostream>

namespace yw::renderer {

class Renderer2D::Impl final {
public:
    SDL_Renderer* handle = nullptr;
    SDL_Texture* pixelTexture = nullptr;
    int pixelTextureWidth = 0;
    int pixelTextureHeight = 0;
};

namespace {
void applyColor(SDL_Renderer* renderer, Color color) noexcept {
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
}
}

Renderer2D::~Renderer2D() {
    destroy();
}

bool Renderer2D::create(void* nativeWindow) {
    if (nativeWindow == nullptr) {
        std::cerr << "[Renderer2D] Cannot create renderer: window handle is null.\n";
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
        std::cerr << "[Renderer2D] SDL_CreateRenderer failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    std::cout << "[Renderer2D] SDL3 rendering backend ready.\n";
    return true;
}

void Renderer2D::beginFrame(Color clearColor) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;
    applyColor(impl_->handle, clearColor);
    SDL_RenderClear(impl_->handle);
}

void Renderer2D::drawLine(Vec2 from, Vec2 to, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;
    applyColor(impl_->handle, color);
    SDL_RenderLine(impl_->handle, from.x, from.y, to.x, to.y);
}

void Renderer2D::drawDebugText(Vec2 position, const char* text, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr || text == nullptr) return;
    applyColor(impl_->handle, color);
    (void)SDL_RenderDebugText(impl_->handle, position.x, position.y, text);
}

void Renderer2D::drawPixelBuffer(
    const std::uint32_t* rgbaPixels, int width, int height,
    Vec2 topLeft, int pixelScale) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr || rgbaPixels == nullptr ||
        width <= 0 || height <= 0 || pixelScale <= 0) return;

    if (impl_->pixelTexture == nullptr || impl_->pixelTextureWidth != width ||
        impl_->pixelTextureHeight != height) {
        if (impl_->pixelTexture != nullptr) {
            SDL_DestroyTexture(impl_->pixelTexture);
            impl_->pixelTexture = nullptr;
        }
        impl_->pixelTexture = SDL_CreateTexture(
            impl_->handle, SDL_PIXELFORMAT_RGBA32, SDL_TEXTUREACCESS_STREAMING, width, height);
        if (impl_->pixelTexture == nullptr) return;
        impl_->pixelTextureWidth = width;
        impl_->pixelTextureHeight = height;
        (void)SDL_SetTextureScaleMode(impl_->pixelTexture, SDL_SCALEMODE_NEAREST);
        (void)SDL_SetTextureBlendMode(impl_->pixelTexture, SDL_BLENDMODE_BLEND);
    }

    const int pitch = width * static_cast<int>(sizeof(std::uint32_t));
    if (!SDL_UpdateTexture(impl_->pixelTexture, nullptr, rgbaPixels, pitch)) return;

    const SDL_FRect destination{
        topLeft.x, topLeft.y,
        static_cast<float>(width * pixelScale),
        static_cast<float>(height * pixelScale)
    };
    (void)SDL_RenderTexture(impl_->handle, impl_->pixelTexture, nullptr, &destination);
}

void Renderer2D::fillRect(Vec2 center, Vec2 size, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;
    const SDL_FRect rect{
        center.x - size.x * 0.5f,
        center.y - size.y * 0.5f,
        size.x,
        size.y
    };
    applyColor(impl_->handle, color);
    SDL_RenderFillRect(impl_->handle, &rect);
}

void Renderer2D::drawRectOutline(Vec2 center, Vec2 size, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;
    const SDL_FRect rect{
        center.x - size.x * 0.5f,
        center.y - size.y * 0.5f,
        size.x,
        size.y
    };
    applyColor(impl_->handle, color);
    SDL_RenderRect(impl_->handle, &rect);
}

void Renderer2D::fillRotatedRect(
    Vec2 center,
    Vec2 size,
    float rotationRadians,
    Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;

    const float c = std::cos(rotationRadians);
    const float s = std::sin(rotationRadians);
    const float hx = size.x * 0.5f;
    const float hy = size.y * 0.5f;
    const Vec2 local[4] = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};

    SDL_Vertex vertices[4]{};
    for (int i = 0; i < 4; ++i) {
        const float x = local[i].x * c - local[i].y * s;
        const float y = local[i].x * s + local[i].y * c;
        vertices[i].position = {center.x + x, center.y + y};
        vertices[i].color = {
            static_cast<float>(color.r) / 255.0f,
            static_cast<float>(color.g) / 255.0f,
            static_cast<float>(color.b) / 255.0f,
            static_cast<float>(color.a) / 255.0f
        };
        vertices[i].tex_coord = {0.0f, 0.0f};
    }

    constexpr int indices[6] = {0, 1, 2, 0, 2, 3};
    (void)SDL_RenderGeometry(impl_->handle, nullptr, vertices, 4, indices, 6);
}

void Renderer2D::drawRotatedRectOutline(
    Vec2 center,
    Vec2 size,
    float rotationRadians,
    Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr) return;

    const float c = std::cos(rotationRadians);
    const float s = std::sin(rotationRadians);
    const float hx = size.x * 0.5f;
    const float hy = size.y * 0.5f;
    const Vec2 local[4] = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
    SDL_FPoint points[4]{};

    for (int i = 0; i < 4; ++i) {
        const float x = local[i].x * c - local[i].y * s;
        const float y = local[i].x * s + local[i].y * c;
        points[i] = {center.x + x, center.y + y};
    }

    applyColor(impl_->handle, color);
    for (int i = 0; i < 4; ++i) {
        const SDL_FPoint a = points[i];
        const SDL_FPoint b = points[(i + 1) % 4];
        (void)SDL_RenderLine(impl_->handle, a.x, a.y, b.x, b.y);
    }
}

void Renderer2D::fillCircle(Vec2 center, float radius, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr || radius <= 0.0f) return;
    applyColor(impl_->handle, color);
    const int r = std::max(1, static_cast<int>(std::ceil(radius)));
    const float radiusSquared = radius * radius;
    for (int y = -r; y <= r; ++y) {
        const float remaining = radiusSquared - static_cast<float>(y * y);
        if (remaining < 0.0f) continue;
        const float halfWidth = std::sqrt(remaining);
        SDL_RenderLine(impl_->handle,
            center.x - halfWidth, center.y + static_cast<float>(y),
            center.x + halfWidth, center.y + static_cast<float>(y));
    }
}

void Renderer2D::drawCircleOutline(Vec2 center, float radius, Color color) noexcept {
    if (impl_ == nullptr || impl_->handle == nullptr || radius <= 0.0f) return;
    constexpr int segments = 48;
    constexpr float pi = 3.14159265358979323846f;
    applyColor(impl_->handle, color);
    for (int i = 0; i < segments; ++i) {
        const float a0 = (static_cast<float>(i) / segments) * 2.0f * pi;
        const float a1 = (static_cast<float>(i + 1) / segments) * 2.0f * pi;
        SDL_RenderLine(impl_->handle,
            center.x + std::cos(a0) * radius,
            center.y + std::sin(a0) * radius,
            center.x + std::cos(a1) * radius,
            center.y + std::sin(a1) * radius);
    }
}

void Renderer2D::present() noexcept {
    if (impl_ != nullptr && impl_->handle != nullptr) {
        SDL_RenderPresent(impl_->handle);
    }
}

void Renderer2D::destroy() noexcept {
    if (impl_ == nullptr) return;
    if (impl_->pixelTexture != nullptr) {
        SDL_DestroyTexture(impl_->pixelTexture);
        impl_->pixelTexture = nullptr;
    }
    if (impl_->handle != nullptr) {
        SDL_DestroyRenderer(impl_->handle);
        impl_->handle = nullptr;
    }
    delete impl_;
    impl_ = nullptr;
}

} // namespace yw::renderer