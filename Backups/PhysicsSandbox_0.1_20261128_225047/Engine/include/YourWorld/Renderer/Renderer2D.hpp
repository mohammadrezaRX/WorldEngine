#pragma once

#include <cstdint>
#include <memory>

namespace yw::renderer {

struct Vec2 {
    float x = 0.0F;
    float y = 0.0F;
};

struct Rect {
    float x = 0.0F;
    float y = 0.0F;
    float width = 0.0F;
    float height = 0.0F;
};

struct Color {
    std::uint8_t r = 255;
    std::uint8_t g = 255;
    std::uint8_t b = 255;
    std::uint8_t a = 255;
};

// Engine-facing 2D drawing API. SDL3 remains an implementation detail.
class Renderer2D final {
public:
    Renderer2D();
    ~Renderer2D();

    Renderer2D(const Renderer2D&) = delete;
    Renderer2D& operator=(const Renderer2D&) = delete;
    Renderer2D(Renderer2D&&) = delete;
    Renderer2D& operator=(Renderer2D&&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    [[nodiscard]] bool clear(Color color);
    [[nodiscard]] bool drawLine(Vec2 from, Vec2 to, Color color);
    [[nodiscard]] bool drawRect(Rect rect, Color color);
    [[nodiscard]] bool fillRect(Rect rect, Color color);
    [[nodiscard]] bool drawCircle(Vec2 center, float radius, Color color, int segments = 48);
    [[nodiscard]] bool fillCircle(Vec2 center, float radius, Color color);
    [[nodiscard]] bool present();
    [[nodiscard]] bool isReady() const noexcept;
    void destroy() noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace yw::renderer