#include "YourWorld/Physics/Box2DWorld2D.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <vector>

namespace {

using yw::physics::BodyDefinition2D;
using yw::physics::BodyId2D;
using yw::physics::BodyState2D;
using yw::physics::BodyType2D;
using yw::physics::Box2DWorld2D;
using yw::physics::Material2D;
using yw::physics::Vec2;

constexpr float kPixelsPerMeter = 48.0f;
constexpr float kLeftMargin = 40.0f;
constexpr float kBottomMargin = 54.0f;
constexpr float kFixedTimeStep = 1.0f / 60.0f;
constexpr int kPhysicsSubSteps = 6;

enum class ShapeKind : std::uint8_t { Circle, Box };

struct VisualBody final {
    BodyId2D body{};
    ShapeKind shape = ShapeKind::Circle;
    float radius = 0.5f;
    Vec2 halfExtents{0.5f, 0.5f};
    SDL_Color color{90, 180, 235, 255};
};

[[nodiscard]] SDL_FPoint worldToScreen(Vec2 point, int height) {
    return SDL_FPoint{
        kLeftMargin + point.x * kPixelsPerMeter,
        static_cast<float>(height) - kBottomMargin - point.y * kPixelsPerMeter
    };
}

[[nodiscard]] Vec2 screenToWorld(float x, float y, int height) {
    return Vec2{
        (x - kLeftMargin) / kPixelsPerMeter,
        (static_cast<float>(height) - kBottomMargin - y) / kPixelsPerMeter
    };
}

void setColor(SDL_Renderer* renderer, SDL_Color color) {
    (void)SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
}

void drawCircle(SDL_Renderer* renderer, SDL_FPoint center, float radiusPixels, SDL_Color color) {
    const int radius = std::clamp(static_cast<int>(std::ceil(radiusPixels)), 1, 256);
    setColor(renderer, color);
    for (int y = -radius; y <= radius; ++y) {
        const float yy = static_cast<float>(y);
        const float dx = std::sqrt(std::max(0.0f, radiusPixels * radiusPixels - yy * yy));
        (void)SDL_RenderLine(renderer,
            center.x - dx, center.y + yy,
            center.x + dx, center.y + yy);
    }

    const SDL_Color outline{
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.r) + 35)),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.g) + 35)),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.b) + 35)),
        255
    };
    setColor(renderer, outline);
    constexpr int segments = 32;
    for (int i = 0; i < segments; ++i) {
        const float a0 = (static_cast<float>(i) / segments) * 6.28318530718f;
        const float a1 = (static_cast<float>(i + 1) / segments) * 6.28318530718f;
        (void)SDL_RenderLine(renderer,
            center.x + std::cos(a0) * radiusPixels,
            center.y + std::sin(a0) * radiusPixels,
            center.x + std::cos(a1) * radiusPixels,
            center.y + std::sin(a1) * radiusPixels);
    }
}

void drawFilledQuad(SDL_Renderer* renderer, const std::array<SDL_FPoint, 4>& points, SDL_Color color) {
    float minY = points[0].y;
    float maxY = points[0].y;
    for (const auto& point : points) {
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
    }

    setColor(renderer, color);
    const int firstY = static_cast<int>(std::floor(minY));
    const int lastY = static_cast<int>(std::ceil(maxY));
    for (int scanY = firstY; scanY <= lastY; ++scanY) {
        const float y = static_cast<float>(scanY);
        std::array<float, 4> intersections{};
        int count = 0;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const SDL_FPoint a = points[i];
            const SDL_FPoint b = points[(i + 1U) % points.size()];
            if ((a.y <= y && b.y > y) || (b.y <= y && a.y > y)) {
                const float t = (y - a.y) / (b.y - a.y);
                intersections[static_cast<std::size_t>(count++)] = a.x + t * (b.x - a.x);
            }
        }
        if (count >= 2) {
            std::sort(intersections.begin(), intersections.begin() + count);
            (void)SDL_RenderLine(renderer, intersections[0], y, intersections[1], y);
        }
    }

    const SDL_Color outline{
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.r) + 35)),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.g) + 35)),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.b) + 35)),
        255
    };
    setColor(renderer, outline);
    for (std::size_t i = 0; i < points.size(); ++i) {
        const SDL_FPoint a = points[i];
        const SDL_FPoint b = points[(i + 1U) % points.size()];
        (void)SDL_RenderLine(renderer, a.x, a.y, b.x, b.y);
    }
}

void drawBox(
    SDL_Renderer* renderer,
    SDL_FPoint center,
    Vec2 halfExtents,
    float angle,
    SDL_Color color) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    const std::array<Vec2, 4> local{{
        {-halfExtents.x, -halfExtents.y},
        { halfExtents.x, -halfExtents.y},
        { halfExtents.x,  halfExtents.y},
        {-halfExtents.x,  halfExtents.y}
    }};

    std::array<SDL_FPoint, 4> points{};
    for (std::size_t i = 0; i < local.size(); ++i) {
        const float x = local[i].x * c - local[i].y * s;
        const float y = local[i].x * s + local[i].y * c;
        points[i] = SDL_FPoint{
            center.x + x * kPixelsPerMeter,
            center.y - y * kPixelsPerMeter
        };
    }
    drawFilledQuad(renderer, points, color);
}

[[nodiscard]] BodyId2D addBox(
    Box2DWorld2D& world,
    std::vector<VisualBody>& visuals,
    Vec2 position,
    Vec2 halfExtents,
    BodyType2D type,
    float angle,
    SDL_Color color,
    Material2D material = {}) {
    BodyDefinition2D definition{};
    definition.type = type;
    definition.position = position;
    definition.angleRadians = angle;
    definition.bullet = type == BodyType2D::Dynamic;
    const BodyId2D id = world.createBox(definition, halfExtents, material);
    if (id) {
        visuals.push_back(VisualBody{id, ShapeKind::Box, 0.0f, halfExtents, color});
    }
    return id;
}

[[nodiscard]] BodyId2D addCircle(
    Box2DWorld2D& world,
    std::vector<VisualBody>& visuals,
    Vec2 position,
    float radius,
    SDL_Color color,
    Material2D material = {}) {
    BodyDefinition2D definition{};
    definition.type = BodyType2D::Dynamic;
    definition.position = position;
    definition.bullet = true;
    const BodyId2D id = world.createCircle(definition, radius, material);
    if (id) {
        visuals.push_back(VisualBody{id, ShapeKind::Circle, radius, {}, color});
    }
    return id;
}

void createDemoScene(Box2DWorld2D& world, std::vector<VisualBody>& visuals) {
    visuals.clear();

    const Material2D groundMaterial{0.0f, 0.85f, 0.02f};
    const Material2D woodMaterial{1.0f, 0.62f, 0.04f};
    const Material2D rubberMaterial{0.9f, 0.82f, 0.48f};

    // Static world boundaries. The top of the floor is y = 0 metres.
    (void)addBox(world, visuals, {12.5f, -0.5f}, {12.5f, 0.5f},
        BodyType2D::Static, 0.0f, SDL_Color{74, 91, 112, 255}, groundMaterial);
    (void)addBox(world, visuals, {-0.30f, 6.0f}, {0.30f, 6.0f},
        BodyType2D::Static, 0.0f, SDL_Color{62, 79, 100, 255}, groundMaterial);
    (void)addBox(world, visuals, {25.30f, 6.0f}, {0.30f, 6.0f},
        BodyType2D::Static, 0.0f, SDL_Color{62, 79, 100, 255}, groundMaterial);

    // Static platforms and angled ramps.
    (void)addBox(world, visuals, {5.6f, 2.0f}, {2.2f, 0.16f},
        BodyType2D::Static, 0.10f, SDL_Color{190, 133, 62, 255}, groundMaterial);
    (void)addBox(world, visuals, {17.5f, 3.3f}, {2.4f, 0.16f},
        BodyType2D::Static, -0.13f, SDL_Color{190, 133, 62, 255}, groundMaterial);
    (void)addBox(world, visuals, {12.0f, 1.1f}, {1.2f, 0.14f},
        BodyType2D::Static, 0.0f, SDL_Color{128, 111, 174, 255}, groundMaterial);

    // Dynamic circles with different sizes and materials.
    (void)addCircle(world, visuals, {3.0f, 7.5f}, 0.42f, SDL_Color{74, 184, 235, 255}, rubberMaterial);
    (void)addCircle(world, visuals, {4.0f, 9.2f}, 0.34f, SDL_Color{93, 211, 184, 255}, rubberMaterial);
    (void)addCircle(world, visuals, {6.0f, 8.3f}, 0.52f, SDL_Color{225, 172, 78, 255}, rubberMaterial);
    (void)addCircle(world, visuals, {19.0f, 8.8f}, 0.40f, SDL_Color{202, 119, 220, 255}, rubberMaterial);

    // A small box stack to exercise stable resting contacts.
    const SDL_Color boxColor{111, 151, 222, 255};
    (void)addBox(world, visuals, {10.0f, 0.52f}, {0.48f, 0.48f},
        BodyType2D::Dynamic, 0.02f, boxColor, woodMaterial);
    (void)addBox(world, visuals, {10.0f, 1.53f}, {0.48f, 0.48f},
        BodyType2D::Dynamic, -0.01f, boxColor, woodMaterial);
    (void)addBox(world, visuals, {10.0f, 2.54f}, {0.48f, 0.48f},
        BodyType2D::Dynamic, 0.015f, boxColor, woodMaterial);
    (void)addBox(world, visuals, {13.0f, 5.5f}, {0.55f, 0.55f},
        BodyType2D::Dynamic, 0.18f, SDL_Color{229, 120, 99, 255}, woodMaterial);
}

void renderScene(
    SDL_Renderer* renderer,
    Box2DWorld2D& world,
    const std::vector<VisualBody>& visuals,
    int width,
    int height) {
    (void)SDL_SetRenderDrawColor(renderer, 15, 20, 30, 255);
    (void)SDL_RenderClear(renderer);

    // Background grid, one metre per cell.
    (void)SDL_SetRenderDrawColor(renderer, 35, 46, 62, 255);
    for (float x = kLeftMargin; x < static_cast<float>(width); x += kPixelsPerMeter) {
        (void)SDL_RenderLine(renderer, x, 0.0f, x, static_cast<float>(height));
    }
    for (float y = static_cast<float>(height) - kBottomMargin;
         y > 0.0f; y -= kPixelsPerMeter) {
        (void)SDL_RenderLine(renderer, 0.0f, y, static_cast<float>(width), y);
    }

    // World baseline.
    const float groundScreenY = static_cast<float>(height) - kBottomMargin;
    (void)SDL_SetRenderDrawColor(renderer, 104, 126, 151, 255);
    (void)SDL_RenderLine(renderer, 0.0f, groundScreenY,
        static_cast<float>(width), groundScreenY);

    for (const VisualBody& visual : visuals) {
        BodyState2D state{};
        if (!world.getBodyState(visual.body, state)) continue;
        const SDL_FPoint center = worldToScreen(state.position, height);
        if (visual.shape == ShapeKind::Circle) {
            drawCircle(renderer, center, visual.radius * kPixelsPerMeter, visual.color);
        }
        else {
            drawBox(renderer, center, visual.halfExtents, state.angleRadians, visual.color);
        }
    }

    (void)SDL_RenderPresent(renderer);
}

} // namespace

int main() {
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::cerr << "SDL_Init failed: " << SDL_GetError() << '\n';
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow(
        "Your World Engine - Box2D Physics Sandbox 0.3",
        1280, 720, SDL_WINDOW_RESIZABLE);
    if (window == nullptr) {
        std::cerr << "SDL_CreateWindow failed: " << SDL_GetError() << '\n';
        SDL_Quit();
        return 1;
    }

    SDL_Renderer* renderer = SDL_CreateRenderer(window, nullptr);
    if (renderer == nullptr) {
        std::cerr << "SDL_CreateRenderer failed: " << SDL_GetError() << '\n';
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    Box2DWorld2D::Settings settings{};
    settings.gravity = {0.0f, -9.81f};
    settings.subStepCount = kPhysicsSubSteps;
    settings.enableSleep = true;
    settings.enableContinuousCollision = true;
    settings.enableWarmStarting = true;

    auto world = std::make_unique<Box2DWorld2D>(settings);
    std::vector<VisualBody> visuals;
    createDemoScene(*world, visuals);

    std::cout << "Your World Engine - Physics Sandbox 0.3\n"
              << "Physics backend: Box2D 3.2.0\n"
              << "Units: metres, kilograms, seconds\n"
              << "Controls: SPACE pause | G gravity | R reset | 1 circle | 2 box | left-click spawn | ESC quit\n";

    bool running = true;
    bool paused = false;
    bool gravityEnabled = true;
    ShapeKind selectedShape = ShapeKind::Circle;
    auto previousTime = std::chrono::steady_clock::now();
    float accumulator = 0.0f;
    float titleTimer = 0.0f;

    while (running) {
        SDL_Event event{};
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_EVENT_QUIT) {
                running = false;
            }
            else if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat) {
                switch (event.key.key) {
                case SDLK_ESCAPE:
                    running = false;
                    break;
                case SDLK_SPACE:
                    paused = !paused;
                    accumulator = 0.0f;
                    break;
                case SDLK_G:
                    gravityEnabled = !gravityEnabled;
                    world->setGravity(gravityEnabled ? Vec2{0.0f, -9.81f} : Vec2{0.0f, 0.0f});
                    break;
                case SDLK_R:
                    world = std::make_unique<Box2DWorld2D>(settings);
                    createDemoScene(*world, visuals);
                    accumulator = 0.0f;
                    paused = false;
                    gravityEnabled = true;
                    break;
                case SDLK_1:
                    selectedShape = ShapeKind::Circle;
                    break;
                case SDLK_2:
                    selectedShape = ShapeKind::Box;
                    break;
                default:
                    break;
                }
            }
            else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN &&
                     event.button.button == SDL_BUTTON_LEFT) {
                int width = 1280;
                int height = 720;
                (void)SDL_GetWindowSize(window, &width, &height);
                const Vec2 position = screenToWorld(event.button.x, event.button.y, height);
                if (position.x > 0.5f && position.x < 24.5f &&
                    position.y > 0.5f && position.y < 13.0f) {
                    if (selectedShape == ShapeKind::Circle) {
                        (void)addCircle(*world, visuals, position, 0.38f,
                            SDL_Color{89, 196, 244, 255}, Material2D{1.0f, 0.58f, 0.30f});
                    }
                    else {
                        (void)addBox(*world, visuals, position, {0.42f, 0.42f},
                            BodyType2D::Dynamic, 0.0f,
                            SDL_Color{236, 168, 91, 255}, Material2D{1.0f, 0.65f, 0.08f});
                    }
                }
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const std::chrono::duration<float> elapsed = now - previousTime;
        previousTime = now;
        const float frameTime = std::clamp(elapsed.count(), 0.0f, 0.25f);

        if (!paused) {
            accumulator += frameTime;
            int stepsThisFrame = 0;
            constexpr int kMaxStepsPerFrame = 8;
            while (accumulator >= kFixedTimeStep && stepsThisFrame < kMaxStepsPerFrame) {
                world->step(kFixedTimeStep);
                accumulator -= kFixedTimeStep;
                ++stepsThisFrame;
            }
            if (stepsThisFrame == kMaxStepsPerFrame && accumulator >= kFixedTimeStep) {
                accumulator = 0.0f; // prevent a spiral of death after a long stall
            }
        }

        int width = 1280;
        int height = 720;
        (void)SDL_GetWindowSize(window, &width, &height);
        renderScene(renderer, *world, visuals, width, height);

        titleTimer += frameTime;
        if (titleTimer >= 0.25f) {
            char title[256]{};
            std::snprintf(title, sizeof(title),
                "Your World Engine | Box2D 3.2 | Bodies: %zu | %s | Gravity: %s | 1 Circle  2 Box  Click Spawn",
                world->bodyCount(), paused ? "PAUSED" : "RUNNING",
                gravityEnabled ? "ON" : "OFF");
            SDL_SetWindowTitle(window, title);
            titleTimer = 0.0f;
        }
    }

    world.reset();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}