#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Renderer/Renderer2D.hpp"

#include <cmath>
#include <cstdlib>

namespace {

class SandboxApplication final : public yw::Application {
public:
    void onUpdate(float deltaTime) override {
        elapsedSeconds_ += deltaTime;
    }

    void onRender(yw::renderer::Renderer2D& renderer) override {
        using yw::renderer::Color;
        using yw::renderer::Rect;
        using yw::renderer::Vec2;

        const Color gridColor{38, 48, 63, 255};
        const Color floorColor{75, 88, 107, 255};
        const Color platformColor{105, 125, 148, 255};
        const Color blue{55, 165, 245, 255};
        const Color orange{245, 165, 65, 255};
        const Color white{225, 232, 240, 255};

        // Background grid: this is a renderer test, not a physics world yet.
        for (float x = 40.0F; x < 1280.0F; x += 40.0F) {
            (void)renderer.drawLine({x, 0.0F}, {x, 720.0F}, gridColor);
        }
        for (float y = 40.0F; y < 720.0F; y += 40.0F) {
            (void)renderer.drawLine({0.0F, y}, {1280.0F, y}, gridColor);
        }

        // Static platforms and test geometry.
        (void)renderer.fillRect({70.0F, 620.0F, 1140.0F, 28.0F}, floorColor);
        (void)renderer.drawRect({70.0F, 620.0F, 1140.0F, 28.0F}, white);
        (void)renderer.fillRect({190.0F, 500.0F, 190.0F, 18.0F}, platformColor);
        (void)renderer.fillRect({500.0F, 430.0F, 190.0F, 18.0F}, platformColor);
        (void)renderer.fillRect({850.0F, 520.0F, 190.0F, 18.0F}, platformColor);

        // Rectangle primitives.
        (void)renderer.fillRect({255.0F, 455.0F, 62.0F, 45.0F}, orange);
        (void)renderer.drawRect({255.0F, 455.0F, 62.0F, 45.0F}, white);
        (void)renderer.fillRect({565.0F, 385.0F, 62.0F, 45.0F}, blue);

        // Circle primitives. The vertical movement is only a visual test;
        // actual gravity and collision physics are a later milestone.
        const float bounce = std::abs(std::sin(elapsedSeconds_ * 1.7F));
        const float ballY = 550.0F - bounce * 190.0F;
        (void)renderer.fillCircle({760.0F, ballY}, 28.0F, blue);
        (void)renderer.drawCircle({760.0F, ballY}, 28.0F, white, 56);

        // A diagonal line verifies line rendering and float coordinates.
        (void)renderer.drawLine({1080.0F, 250.0F}, {1170.0F, 340.0F}, orange);
        (void)renderer.drawCircle({1125.0F, 295.0F}, 48.0F, orange, 48);

        // Keep a reference so the Vector2 type is exercised in this sample.
        const Vec2 marker{110.0F, 580.0F};
        (void)renderer.fillCircle(marker, 7.0F, white);
    }

private:
    float elapsedSeconds_ = 0.0F;
};

} // namespace

int main() {
    yw::Engine engine;

    if (!engine.initialize()) {
        return EXIT_FAILURE;
    }

    SandboxApplication sandbox;
    return engine.run(sandbox);
}