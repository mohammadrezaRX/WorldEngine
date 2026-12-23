#pragma once

#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Renderer/Color.hpp"

#include <cstdint>

namespace yw::renderer {

class Renderer2D final {
public:
    Renderer2D() = default;
    ~Renderer2D();

    Renderer2D(const Renderer2D&) = delete;
    Renderer2D& operator=(const Renderer2D&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    void beginFrame(Color clearColor) noexcept;
    void drawLine(Vec2 from, Vec2 to, Color color) noexcept;
    void drawDebugText(Vec2 position, const char* text, Color color) noexcept;
    void drawPixelBuffer(const std::uint32_t* rgbaPixels, int width, int height,
        Vec2 topLeft, int pixelScale = 1) noexcept;
    void fillRect(Vec2 center, Vec2 size, Color color) noexcept;
    void drawRectOutline(Vec2 center, Vec2 size, Color color) noexcept;
    void fillRotatedRect(Vec2 center, Vec2 size, float rotationRadians, Color color) noexcept;
    void drawRotatedRectOutline(Vec2 center, Vec2 size, float rotationRadians, Color color) noexcept;
    void fillCircle(Vec2 center, float radius, Color color) noexcept;
    void drawCircleOutline(Vec2 center, float radius, Color color) noexcept;
    void present() noexcept;
    void destroy() noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::renderer