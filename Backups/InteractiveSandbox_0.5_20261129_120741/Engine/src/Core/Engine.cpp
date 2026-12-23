#include "YourWorld/Core/Engine.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld2D.hpp"
#include "YourWorld/Renderer/Renderer2D.hpp"
#include "YourWorld/World/World2D.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <string>

namespace yw {
namespace {

using renderer::Color;
using Clock = std::chrono::steady_clock;

constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float fixedTimeStep = 1.0f / 120.0f;

[[nodiscard]] Color brighter(Color color, int amount) noexcept {
    const auto add = [amount](std::uint8_t value) {
        return static_cast<std::uint8_t>(std::min(255, static_cast<int>(value) + amount));
    };
    return {add(color.r), add(color.g), add(color.b), color.a};
}

} // namespace

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer2D renderer;
    World2D world;
    PhysicsWorld2D physics;
    bool initialized = false;
    bool running = false;
    bool paused = false;
    bool gravityEnabled = true;
    bool spawnBoxes = false;
    unsigned int spawnedObjectCount = 0;

    void createSandboxScene() {
        // The physics facade must discard native Box2D bodies before Object IDs are reused.
        physics.reset();
        world.clear();
        spawnedObjectCount = 0;

        // Static room geometry.
        (void)world.createBox("Ground", {640.0f, 700.0f}, {1280.0f, 40.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Left Wall", {8.0f, 360.0f}, {16.0f, 720.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Right Wall", {1272.0f, 360.0f}, {16.0f, 720.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Platform A", {800.0f, 540.0f}, {260.0f, 18.0f}, 0.0f,
            Color{238, 166, 65, 255}, true);
        (void)world.createBox("Platform B", {430.0f, 455.0f}, {210.0f, 18.0f}, 0.0f,
            Color{238, 166, 65, 255}, true);
        (void)world.createBox("Platform C", {650.0f, 345.0f}, {180.0f, 18.0f}, 0.0f,
            Color{238, 166, 65, 255}, true);

        // Dynamic bodies: these move only because PhysicsWorld2D integrates gravity
        // and resolves collisions, not because of a scripted animation.
        GameObject2D& ballA = world.createCircle("Ball A", {250.0f, 120.0f}, 25.0f, 1.0f,
            Color{69, 181, 245, 255});
        ballA.body.restitution = 0.62f;
        ballA.body.friction = 0.55f;

        GameObject2D& ballB = world.createCircle("Ball B", {330.0f, 80.0f}, 19.0f, 0.8f,
            Color{94, 211, 155, 255});
        ballB.body.restitution = 0.58f;

        GameObject2D& boxA = world.createBox("Crate A", {500.0f, 100.0f}, {58.0f, 58.0f}, 2.0f,
            Color{186, 133, 235, 255});
        boxA.body.restitution = 0.22f;

        GameObject2D& boxB = world.createBox("Crate B", {590.0f, 65.0f}, {75.0f, 42.0f}, 1.5f,
            Color{235, 115, 105, 255});
        boxB.body.restitution = 0.28f;

        physics.setGravity(gravityEnabled ? Vec2{0.0f, 980.0f} : Vec2{});
    }

    void spawnAt(Vec2 position) {
        ++spawnedObjectCount;
        const std::string name = "Spawned " + std::to_string(spawnedObjectCount);
        if (spawnBoxes) {
            GameObject2D& object = world.createBox(name, position, {42.0f, 42.0f}, 1.2f,
                Color{245, 190, 75, 255});
            object.body.restitution = 0.30f;
        }
        else {
            GameObject2D& object = world.createCircle(name, position, 20.0f, 0.9f,
                Color{73, 190, 235, 255});
            object.body.restitution = 0.60f;
        }
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            running = false;
            return;
        }
        if (event.type == platform::EventType::KeyDown && !event.repeat) {
            switch (event.key) {
            case platform::KeyCode::Space:
                paused = !paused;
                std::cout << "[Sandbox] Simulation " << (paused ? "PAUSED" : "RUNNING") << '\n';
                break;
            case platform::KeyCode::R:
                createSandboxScene();
                paused = false;
                std::cout << "[Sandbox] Scene reset.\n";
                break;
            case platform::KeyCode::G:
                gravityEnabled = !gravityEnabled;
                physics.setGravity(gravityEnabled ? Vec2{0.0f, 980.0f} : Vec2{});
                std::cout << "[Sandbox] Gravity " << (gravityEnabled ? "ON" : "OFF") << '\n';
                break;
            case platform::KeyCode::One:
                spawnBoxes = false;
                std::cout << "[Sandbox] Spawn mode: CIRCLE. Left-click to create.\n";
                break;
            case platform::KeyCode::Two:
                spawnBoxes = true;
                std::cout << "[Sandbox] Spawn mode: BOX. Left-click to create.\n";
                break;
            default:
                break;
            }
        }
        else if (event.type == platform::EventType::MouseButtonDown && event.leftMouseButton) {
            spawnAt({event.mouseX, event.mouseY});
        }
    }

    void renderGrid() {
        const Color gridColor{34, 43, 57, 255};
        const Color axisColor{55, 69, 88, 255};
        constexpr int gridSpacing = 40;
        for (int x = 0; x <= windowWidth; x += gridSpacing) {
            const Color color = (x == windowWidth / 2) ? axisColor : gridColor;
            renderer.drawLine({static_cast<float>(x), 0.0f},
                              {static_cast<float>(x), static_cast<float>(windowHeight)}, color);
        }
        for (int y = 0; y <= windowHeight; y += gridSpacing) {
            const Color color = (y == windowHeight / 2) ? axisColor : gridColor;
            renderer.drawLine({0.0f, static_cast<float>(y)},
                              {static_cast<float>(windowWidth), static_cast<float>(y)}, color);
        }
    }

    void renderWorld() {
        for (const GameObject2D& object : world.objects()) {
            if (!object.visible) continue;
            const Color outline = brighter(object.color, 35);
            if (object.collider.type == ColliderType2D::Circle) {
                const float scale = std::max(std::abs(object.transform.scale.x), std::abs(object.transform.scale.y));
                const float radius = object.collider.radius * scale;
                renderer.fillCircle(object.transform.position, radius, object.color);
                renderer.drawCircleOutline(object.transform.position, radius, outline);
            }
            else if (object.collider.type == ColliderType2D::Box) {
                const Vec2 size{
                    object.collider.size.x * std::abs(object.transform.scale.x),
                    object.collider.size.y * std::abs(object.transform.scale.y)
                };
                renderer.fillRotatedRect(
                    object.transform.position, size, object.transform.rotation, object.color);
                renderer.drawRotatedRectOutline(
                    object.transform.position, size, object.transform.rotation, outline);
            }
        }
    }
};

Engine::Engine()
    : impl_(std::make_unique<Impl>()) {
}

Engine::~Engine() {
    shutdown();
}

bool Engine::initialize() {
    if (impl_->initialized) return true;

    std::cout << "==============================================\n";
    std::cout << "        YOUR WORLD ENGINE - PHYSICS 0.4       \n";
    std::cout << "==============================================\n";
    std::cout << "[Core] Initializing engine...\n";

    if (!impl_->window.create("Your World Engine - Physics Sandbox 0.4", windowWidth, windowHeight)) {
        std::cerr << "[Core] Window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] Renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }

    impl_->createSandboxScene();
    impl_->initialized = true;
    std::cout << "[Core] Engine initialized successfully.\n";
    std::cout << "[Physics] Backend: Box2D 3.2.0 (metre-based simulation).\n";
    std::cout << "[Physics] Pixel scale: 100 pixels per metre.\n";
    std::cout << "[Sandbox] " << impl_->world.size() << " objects created.\n";
    std::cout << "\nControls:\n"
              << "  SPACE  - Pause / resume simulation\n"
              << "  G      - Toggle gravity\n"
              << "  R      - Reset sandbox\n"
              << "  1      - Select circle spawn mode\n"
              << "  2      - Select box spawn mode\n"
              << "  LEFT CLICK - Spawn selected object\n"
              << "  Close window - Exit\n\n";
    return true;
}

int Engine::run() {
    if (!impl_->initialized) {
        std::cerr << "[Core] Cannot run: engine is not initialized.\n";
        return 1;
    }

    impl_->running = true;
    auto previousTime = Clock::now();
    double accumulator = 0.0;

    while (impl_->running) {
        const auto currentTime = Clock::now();
        double frameTime = std::chrono::duration<double>(currentTime - previousTime).count();
        previousTime = currentTime;
        frameTime = std::clamp(frameTime, 0.0, 0.25);

        platform::WindowEvent event;
        while (impl_->window.pollEvent(event)) {
            impl_->handleEvent(event);
        }

        if (!impl_->running) break;

        if (!impl_->paused) {
            accumulator += frameTime;
            while (accumulator >= fixedTimeStep) {
                impl_->physics.step(impl_->world, fixedTimeStep);
                accumulator -= fixedTimeStep;
            }
        }
        else {
            accumulator = 0.0;
        }

        impl_->renderer.beginFrame(Color{17, 22, 31, 255});
        impl_->renderGrid();
        impl_->renderWorld();
        impl_->renderer.present();
    }

    std::cout << "[Core] Main loop stopped.\n";
    return 0;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->renderer.destroy();
    impl_->window.destroy();
    if (impl_->initialized) {
        std::cout << "[Core] Engine shutdown complete.\n";
    }
    impl_->initialized = false;
}

} // namespace yw