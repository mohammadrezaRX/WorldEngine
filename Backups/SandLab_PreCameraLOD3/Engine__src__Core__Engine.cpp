#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/Sand/SandWorld.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <fstream>
#include <thread>
#include <vector>

namespace yw {
namespace {
using Clock = std::chrono::steady_clock;

constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float fixedPhysicsStep = 1.0f / 60.0f;
constexpr float cameraOrbitSensitivity = 0.006f;
constexpr float cameraZoomSensitivity = 0.12f;
constexpr float targetFrameSeconds = 1.0f / 60.0f;
}

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer3D renderer;
    PhysicsWorld3D physics;
    World3D world;
    sand::SandWorld sandWorld;
    std::vector<sand::SandVisualParticle> sandVisualParticles;
    std::vector<renderer::SandRenderInstance> sandRenderInstances;
    sand::SandToolState tool;
    renderer::Camera3D camera;

    int selectedTool = 0;
    bool leftDragging = false;
    float toolYaw = 0.0f;
    float sandMetricsTimer = 0.0f;

    renderer::MeshHandle cubeMesh = 0;
    renderer::MeshHandle sphereMesh = 0;
    renderer::MeshHandle planeMesh = 0;

    bool initialized = false;
    bool running = false;
    bool simulationPaused = false;
    bool orbitDragging = false;
    bool gravityEnabled = true;

    float cameraYaw = 0.68f;
    float cameraPitch = 0.43f;
    float cameraDistance = 15.0f;
    float physicsAccumulator = 0.0f;

    std::size_t grainCount = 0;

    void updateCamera() noexcept {
        const float horizontal = std::cos(cameraPitch) * cameraDistance;
        camera.position = camera.target + Vec3{
            std::sin(cameraYaw) * horizontal,
            std::sin(cameraPitch) * cameraDistance,
            std::cos(cameraYaw) * horizontal
        };
        camera.up = {0.0f, 1.0f, 0.0f};
    }

    void resetCamera() noexcept {
        camera.target = {0.0f, 0.55f, 0.0f};
        cameraYaw = 0.72f;
        cameraPitch = 0.49f;
        cameraDistance = 8.8f;
        updateCamera();
    }

    [[nodiscard]] Vec3 screenToSandPoint(float mouseX, float mouseY) const noexcept {
        const float ndcX = (mouseX / static_cast<float>(windowWidth)) * 2.0f - 1.0f;
        const float ndcY = 1.0f - (mouseY / static_cast<float>(windowHeight)) * 2.0f;
        const Vec3 forward = (camera.target - camera.position).normalized();
        const Vec3 worldUp{0.0f, 1.0f, 0.0f};
        const Vec3 right = cross(forward, worldUp).normalized();
        const Vec3 up = cross(right, forward).normalized();
        const float tangent = std::tan(camera.verticalFovRadians * 0.5f);
        const Vec3 direction = (forward +
            right * (ndcX * tangent * camera.aspectRatio) +
            up * (ndcY * tangent)).normalized();
        if (std::abs(direction.y) < 1.0e-4f) {
            return {tool.position.x, 0.45f, tool.position.z};
        }
        const float distance = (0.45f - camera.position.y) / direction.y;
        if (distance <= 0.0f) return {tool.position.x, 0.45f, tool.position.z};
        const Vec3 point = camera.position + direction * distance;
        return {
            std::clamp(point.x, -4.5f, 4.5f),
            0.45f,
            std::clamp(point.z, -4.5f, 4.5f)
        };
    }

    [[nodiscard]] GameObject3D& createBoxObject(
        const std::string& name,
        Vec3 position,
        Vec3 scale,
        renderer::Material3D material,
        bool isStatic = false) {
        Transform3D transform;
        transform.position = position;
        transform.scale = scale;

        GameObject3D& object = world.createObject(
            name, cubeMesh, transform, material);
        object.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
        object.body.isStatic = isStatic;
        object.body.mass = isStatic ? 0.0f : 1.0f;
        object.body.friction = 0.72f;
        object.body.restitution = 0.08f;
        if (!physics.createBody(object)) {
            std::cerr << "[Scene3D] Failed to create rigid body for " << name << ".\n";
        }
        return object;
    }

    [[nodiscard]] GameObject3D& createSphereObject(
        const std::string& name,
        Vec3 position,
        Vec3 scale,
        renderer::Material3D material,
        float mass = 1.0f,
        float radius = 0.5f) {
        Transform3D transform;
        transform.position = position;
        transform.scale = scale;

        GameObject3D& object = world.createObject(
            name, sphereMesh, transform, material);
        object.collider = Collider3D::makeSphere(radius);
        object.body.mass = mass;
        object.body.friction = 0.62f;
        object.body.restitution = 0.16f;
        if (!physics.createBody(object)) {
            std::cerr << "[Scene3D] Failed to create rigid body for " << name << ".\n";
        }
        return object;
    }

    void createGranularPile() {
        // First 3D granular prototype: individual spherical grains collide in full 3D via Jolt.
        constexpr int countX = 4;
        constexpr int countY = 4;
        constexpr int countZ = 4;
        constexpr float radius = 0.105f;
        constexpr float spacing = 0.205f;

        for (int layer = 0; layer < countY; ++layer) {
            for (int z = 0; z < countZ; ++z) {
                for (int x = 0; x < countX; ++x) {
                    const float stagger = (layer % 2 == 0) ? 0.0f : spacing * 0.5f;
                    const Vec3 position{
                        -0.34f + static_cast<float>(x) * spacing + stagger,
                        -0.55f + static_cast<float>(layer) * spacing,
                        2.45f + static_cast<float>(z) * spacing
                    };

                    const float shade = static_cast<float>((x + 2 * z + layer) % 4) * 0.025f;
                    renderer::Material3D sandMaterial;
                    sandMaterial.baseColor = {
                        0.72f + shade, 0.49f + shade, 0.25f + shade * 0.5f
                    };
                    sandMaterial.roughness = 0.94f;
                    sandMaterial.metallic = 0.0f;

                    (void)createSphereObject(
                        "Sand Grain " + std::to_string(grainCount + 1),
                        position,
                        {radius / 0.5f, radius / 0.5f, radius / 0.5f},
                        sandMaterial,
                        0.025f,
                        0.5f);
                    ++grainCount;
                }
            }
        }
    }

    [[nodiscard]] bool createDemoScene() {
        physics.removeAllBodies();
        world.clear();
        grainCount = 0;

        cubeMesh = renderer.createMesh(renderer::Mesh3D::makeCube());
        if (cubeMesh == 0) {
            std::cerr << "[SandLab] Could not upload the tool mesh.\n";
            return false;
        }
#ifndef YW_ASSET_DIR
#define YW_ASSET_DIR "Assets"
#endif
        const std::string textureDirectory =
            std::string(YW_ASSET_DIR) + "/Materials/Sand";
        if (!renderer.createSandResources(textureDirectory)) {
            std::cerr << "[SandLab] Textured instanced renderer initialization failed.\n";
            return false;
        }

        sandWorld.createTestMound();
        sandVisualParticles.clear();
        sandWorld.buildVisualParticles(sandVisualParticles);
        sandRenderInstances.clear();
        sandRenderInstances.reserve(sandVisualParticles.size());
        for (const sand::SandVisualParticle& particle : sandVisualParticles) {
            renderer::SandRenderInstance instance;
            instance.position = particle.position;
            instance.scale = {
                particle.radius * 2.0f * particle.shapeScale.x,
                particle.radius * 2.0f * particle.shapeScale.y,
                particle.radius * 2.0f * particle.shapeScale.z
            };
            instance.tint = particle.tint;
            instance.textureScale = 2.5f;
            instance.rotationSeed = particle.rotationSeed;
            sandRenderInstances.push_back(instance);
        }
        if (!renderer.updateSandInstances(sandRenderInstances)) {
            std::cerr << "[SandLab] Initial granular instance upload failed.\n";
            return false;
        }

        tool = {};
        tool.position = {0.25f, 0.45f, 1.7f};
        tool.previousPosition = tool.position;
        tool.radius = 0.58f;
        tool.strength = 2.8f;
        selectedTool = 0;
        leftDragging = false;
        resetCamera();
        physics.setGravity({0.0f, -9.81f, 0.0f});
        std::cout << "[SandLab] Scene ready: " << sandWorld.particleCount()
                  << " coarse DEM bodies representing eight fine grains each, "
                  << sandVisualParticles.size() << " GPU-instanced visual grains.\n";
        std::cout << "[SandLab] Ground: 34x34 units. Runtime maps: 4K albedo/normal "
                  << "from 8K sources, 2K roughness.\n";
        std::cout << "[SandLab] LMB hit/drag | RMB orbit | Wheel zoom | 1 Shovel | 2 Tamper | "
                  << "B wind | [ ] wind speed | N wind direction | Space pause | R reset.\n";
        return true;
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            running = false;
            return;
        }

        if (event.type == platform::EventType::KeyDown) {
            if (event.repeat) return;
            switch (event.key) {
            case platform::KeyCode::Space: simulationPaused = !simulationPaused; break;
            case platform::KeyCode::R: resetCamera(); break;
            case platform::KeyCode::B:
                sandWorld.toggleWind();
                std::cout << "[SandLab] Wind "
                          << (sandWorld.wind().enabled ? "ON" : "OFF") << '\n';
                break;
            case platform::KeyCode::N: sandWorld.rotateWind(0.261799388f); break;
            case platform::KeyCode::One:
                selectedTool = 0; tool.radius = 0.58f; tool.strength = 2.8f;
                std::cout << "[SandLab] Shovel selected.\n";
                break;
            case platform::KeyCode::Two:
                selectedTool = 1; tool.radius = 0.43f; tool.strength = 1.65f;
                std::cout << "[SandLab] Tamper selected.\n";
                break;
            case platform::KeyCode::LeftBracket:
                sandWorld.setWindSpeed(sandWorld.wind().speed - 0.25f); break;
            case platform::KeyCode::RightBracket:
                sandWorld.setWindSpeed(sandWorld.wind().speed + 0.25f); break;
            case platform::KeyCode::W: camera.target.z -= 0.35f; break;
            case platform::KeyCode::S: camera.target.z += 0.35f; break;
            case platform::KeyCode::A: camera.target.x -= 0.35f; break;
            case platform::KeyCode::D: camera.target.x += 0.35f; break;
            case platform::KeyCode::E: camera.target.y += 0.25f; break;
            case platform::KeyCode::Q: camera.target.y -= 0.25f; break;
            case platform::KeyCode::Equals:
                cameraDistance = std::max(3.0f, cameraDistance - 0.6f); break;
            case platform::KeyCode::Minus:
                cameraDistance = std::min(28.0f, cameraDistance + 0.6f); break;
            default: break;
            }
            updateCamera();
            return;
        }

        if (event.type == platform::EventType::MouseButtonDown && event.rightMouseButton) {
            orbitDragging = true;
            return;
        }
        if (event.type == platform::EventType::MouseButtonUp && event.rightMouseButton) {
            orbitDragging = false;
            return;
        }
        if (event.type == platform::EventType::MouseButtonDown && event.leftMouseButton) {
            leftDragging = true;
            tool.previousPosition = tool.position;
            tool.position = screenToSandPoint(event.mouseX, event.mouseY);
            const Vec3 direction = selectedTool == 0
                ? Vec3{0.08f, 0.20f, -0.75f} : Vec3{0.0f, -0.45f, 0.12f};
            sandWorld.strike(tool.position, direction, tool.radius, tool.strength);
            tool.active = true;
            return;
        }
        if (event.type == platform::EventType::MouseButtonUp && event.leftMouseButton) {
            leftDragging = false;
            tool.active = false;
            return;
        }
        if (event.type == platform::EventType::MouseMotion && orbitDragging) {
            cameraYaw -= event.mouseDeltaX * cameraOrbitSensitivity;
            cameraPitch = std::clamp(
                cameraPitch - event.mouseDeltaY * cameraOrbitSensitivity, -1.35f, 1.35f);
            updateCamera();
            return;
        }
        if (event.type == platform::EventType::MouseMotion && leftDragging && event.leftMouseButton) {
            const Vec3 nextPosition = screenToSandPoint(event.mouseX, event.mouseY);
            const Vec3 movement = nextPosition - tool.position;
            if (movement.lengthSquared() > 1.0e-5f) {
                toolYaw = std::atan2(movement.x, movement.z);
                sandWorld.sweepTool(tool.position, nextPosition, tool.radius, tool.strength);
                tool.previousPosition = tool.position;
                tool.position = nextPosition;
            }
            return;
        }
        if (event.type == platform::EventType::MouseWheel) {
            cameraDistance *= std::exp(-event.wheelY * cameraZoomSensitivity);
            cameraDistance = std::clamp(cameraDistance, 3.0f, 28.0f);
            updateCamera();
        }
    }

    void update(float deltaTime) {
        if (simulationPaused) return;
        const float safeDelta = std::clamp(deltaTime, 0.0f, 0.05f);
        sandWorld.step(safeDelta);
        sandWorld.buildVisualParticles(sandVisualParticles);
        sandRenderInstances.clear();
        sandRenderInstances.reserve(sandVisualParticles.size());
        for (const sand::SandVisualParticle& particle : sandVisualParticles) {
            renderer::SandRenderInstance instance;
            instance.position = particle.position;
            instance.scale = {
                particle.radius * 2.0f * particle.shapeScale.x,
                particle.radius * 2.0f * particle.shapeScale.y,
                particle.radius * 2.0f * particle.shapeScale.z
            };
            instance.tint = particle.tint;
            instance.textureScale = 2.5f;
            instance.rotationSeed = particle.rotationSeed;
            sandRenderInstances.push_back(instance);
        }
        (void)renderer.updateSandInstances(sandRenderInstances);

        sandMetricsTimer += safeDelta;
        if (sandMetricsTimer >= 5.0f) {
            sandMetricsTimer = 0.0f;
            std::cout << "[SandLab] DEM=" << sandWorld.particleCount()
                      << " (refined=" << sandWorld.refinedParticleCount()
                      << "), visual instances=" << sandVisualParticles.size()
                      << ", mass=" << sandWorld.totalMass()
                      << ", wind=" << sandWorld.wind().speed << " m/s "
                      << (sandWorld.wind().enabled ? "ON" : "OFF") << '\n';
        }
    }

    void renderWorld() {
        renderer.drawSandGround();
        renderer.drawSandParticles();
        if (cubeMesh == 0) return;

        renderer::Material3D toolMetal;
        toolMetal.baseColor = selectedTool == 0
            ? Vec3{0.32f, 0.38f, 0.43f} : Vec3{0.23f, 0.27f, 0.30f};
        toolMetal.roughness = 0.32f;
        toolMetal.metallic = 0.72f;
        Transform3D blade;
        blade.position = tool.position + Vec3{0.0f, 0.19f, 0.0f};
        blade.rotation.y = toolYaw;
        blade.scale = selectedTool == 0
            ? Vec3{0.74f, 0.12f, 0.50f} : Vec3{0.62f, 0.16f, 0.62f};
        renderer.drawMesh(cubeMesh, blade, toolMetal);

        renderer::Material3D handleMaterial;
        handleMaterial.baseColor = {0.33f, 0.19f, 0.085f};
        handleMaterial.roughness = 0.78f;
        Transform3D handle;
        handle.position = tool.position + Vec3{0.0f, 0.50f, -0.34f};
        handle.rotation.y = toolYaw;
        handle.scale = {0.095f, 0.62f, 0.095f};
        renderer.drawMesh(cubeMesh, handle, handleMaterial);
    }
    int runLoop(Application* application) {
        if (!initialized) {
            std::cerr << "[Core] Cannot run: engine is not initialized.\n";
            return 1;
        }

        if (application != nullptr) application->onStart();
        running = true;
        auto previousTime = Clock::now();

        while (running) {
            const auto frameStart = Clock::now();
            const auto now = frameStart;
            const float deltaTime = std::clamp(
                std::chrono::duration<float>(now - previousTime).count(), 0.0f, 0.1f);
            previousTime = now;

            platform::WindowEvent event;
            while (window.pollEvent(event)) handleEvent(event);
            if (!running) break;
            if (application != nullptr) application->onUpdate(deltaTime);
            else update(deltaTime);
            renderer.beginFrame({16, 21, 30, 255});
            renderer.setCamera(camera);
            if (application != nullptr) application->onRender(renderer);
            else renderWorld();
            renderer.endFrame();

            const auto frameWork = Clock::now() - frameStart;
            const auto frameBudget = std::chrono::duration<double>(targetFrameSeconds);
            if (!renderer.isVSyncEnabled() && frameWork < frameBudget) {
                std::this_thread::sleep_for(frameBudget - frameWork);
            }
        }

        if (application != nullptr) application->onShutdown();
        std::cout << "[Core] 3D render loop stopped.\n";
        return 0;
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

    std::cout << "================================================\n";
    std::cout << "           YOUR WORLD ENGINE - SAND LAB         \n";
    std::cout << "================================================\n";
    std::cout << "[Core] Initializing Vulkan renderer and Jolt physics...\n";

    if (!impl_->window.create(
        "Your World Engine - Sand Lab", windowWidth, windowHeight, true)) {
        std::cerr << "[Core] Vulkan-capable window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] Vulkan renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }
    if (!impl_->physics.initialize(8192, 1)) {
        std::cerr << "[Core] Jolt 3D physics initialization failed.\n";
        impl_->renderer.destroy();
        impl_->window.destroy();
        return false;
    }
    if (!impl_->createDemoScene()) {
        std::cerr << "[Core] 3D demo scene initialization failed.\n";
        impl_->physics.shutdown();
        impl_->renderer.destroy();
        impl_->window.destroy();
        return false;
    }
    impl_->initialized = true;
    std::cout << "[Core] 3D engine initialized successfully.\n";
    std::cout << "[Renderer] Vulkan via SDL GPU, SPIR-V shaders, GPU meshes and depth target.\n";
    std::cout << "[Physics] Jolt 5.7.0: 3D broadphase, rigid-body contacts, friction and gravity.\n";
    std::cout << "[Sand] Custom 3D DEM, adaptive 8:1 refinement, spatial hash and GPU-instanced grain rendering.\n";
    std::cout << "[Input] LMB hit/drag sand | RMB orbit | Wheel zoom | 1 Shovel | 2 Tamper | B wind | [ ] wind speed | N wind direction.\n";
    std::cout << "[Input] SPACE pause | R reset camera. Sand Lab wind is independent from Jolt gravity.\n";
    std::cout << "[Legacy] 2D renderer, Box2D and 2D material solver remain isolated for compatibility.\n";
    return true;
}

int Engine::run() {
    return impl_ != nullptr ? impl_->runLoop(nullptr) : 1;
}

int Engine::run(Application& application) {
    return impl_ != nullptr ? impl_->runLoop(&application) : 1;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->physics.shutdown();
    impl_->renderer.destroy();
    impl_->window.destroy();
    if (impl_->initialized) {
        std::cout << "[Core] 3D engine shutdown complete.\n";
    }
    impl_->initialized = false;
}

} // namespace yw
