#include "YourWorld/Core/Engine.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

namespace yw {
namespace {
using Clock = std::chrono::steady_clock;
constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float targetFrameSeconds = 1.0f / 60.0f;
constexpr float cameraOrbitSensitivity = 0.006f;
constexpr float cameraZoomSensitivity = 0.12f;
}

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer3D renderer;
    World3D world;
    renderer::Camera3D camera;

    renderer::MeshHandle cubeMesh = 0;
    renderer::MeshHandle sphereMesh = 0;
    renderer::MeshHandle planeMesh = 0;
    ObjectId3D animatedObject = 0;

    bool initialized = false;
    bool running = false;
    bool animationPaused = false;
    bool orbitDragging = false;
    float cameraYaw = 0.68f;
    float cameraPitch = 0.43f;
    float cameraDistance = 12.0f;
    double elapsedSeconds = 0.0;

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
        camera.target = {0.0f, 0.0f, 0.0f};
        cameraYaw = 0.68f;
        cameraPitch = 0.43f;
        cameraDistance = 12.0f;
        updateCamera();
    }

    [[nodiscard]] bool createDemoScene() {
        world.clear();

        cubeMesh = renderer.createMesh(renderer::Mesh3D::makeCube());
        sphereMesh = renderer.createMesh(renderer::Mesh3D::makeUvSphere(40, 24));
        planeMesh = renderer.createMesh(renderer::Mesh3D::makePlane());

        if (cubeMesh == 0 || sphereMesh == 0 || planeMesh == 0) {
            std::cerr << "[Scene3D] One or more primitive meshes could not be uploaded.\n";
            return false;
        }

        using renderer::Material3D;
        Transform3D ground;
        ground.position = {0.0f, -1.15f, 0.0f};
        ground.scale = {22.0f, 1.0f, 22.0f};
        (void)world.createObject("Ground", planeMesh, ground,
            Material3D{{0.18f, 0.22f, 0.27f}, 0.94f, 0.0f});

        Transform3D leftCube;
        leftCube.position = {-2.15f, -0.275f, 0.1f};
        leftCube.rotation = {0.13f, 0.48f, 0.08f};
        leftCube.scale = {1.75f, 1.75f, 1.75f};
        (void)world.createObject("Rotating Cube", cubeMesh, leftCube,
            Material3D{{0.83f, 0.34f, 0.16f}, 0.36f, 0.08f});

        Transform3D rightSphere;
        rightSphere.position = {2.1f, -0.425f, 0.15f};
        rightSphere.scale = {1.45f, 1.45f, 1.45f};
        (void)world.createObject("Blue Sphere", sphereMesh, rightSphere,
            Material3D{{0.12f, 0.43f, 0.78f}, 0.24f, 0.18f});

        Transform3D rearCube;
        rearCube.position = {0.1f, 0.15f, -2.55f};
        rearCube.rotation = {0.0f, -0.24f, 0.0f};
        rearCube.scale = {1.0f, 2.3f, 1.0f};
        (void)world.createObject("Tall Block", cubeMesh, rearCube,
            Material3D{{0.66f, 0.62f, 0.29f}, 0.68f, 0.0f});

        Transform3D smallSphere;
        smallSphere.position = {0.0f, 1.65f, 2.05f};
        smallSphere.scale = {0.72f, 0.72f, 0.72f};
        (void)world.createObject("Floating Sphere", sphereMesh, smallSphere,
            Material3D{{0.28f, 0.72f, 0.48f}, 0.31f, 0.05f});

        for (const GameObject3D& object : world.objects()) {
            if (object.name == "Rotating Cube") {
                animatedObject = object.id;
                break;
            }
        }
        resetCamera();
        std::cout << "[Scene3D] Demo world created: " << world.size()
                  << " objects, three GPU meshes.\n";
        return true;
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            running = false;
            return;
        }

        if (event.type == platform::EventType::KeyDown) {
            switch (event.key) {
            case platform::KeyCode::Space:
                if (!event.repeat) animationPaused = !animationPaused;
                break;
            case platform::KeyCode::R:
                if (!event.repeat) resetCamera();
                break;
            case platform::KeyCode::W:
                camera.target.z -= 0.35f;
                break;
            case platform::KeyCode::S:
                camera.target.z += 0.35f;
                break;
            case platform::KeyCode::A:
                camera.target.x -= 0.35f;
                break;
            case platform::KeyCode::D:
                camera.target.x += 0.35f;
                break;
            case platform::KeyCode::E:
                camera.target.y += 0.25f;
                break;
            case platform::KeyCode::Q:
                camera.target.y -= 0.25f;
                break;
            case platform::KeyCode::Equals:
                cameraDistance = std::max(3.0f, cameraDistance - 0.6f);
                break;
            case platform::KeyCode::Minus:
                cameraDistance = std::min(40.0f, cameraDistance + 0.6f);
                break;
            default:
                break;
            }
            updateCamera();
            return;
        }

        if (event.type == platform::EventType::MouseButtonDown &&
            event.rightMouseButton) {
            orbitDragging = true;
        }
        else if (event.type == platform::EventType::MouseButtonUp &&
            event.rightMouseButton) {
            orbitDragging = false;
        }
        else if (event.type == platform::EventType::MouseMotion &&
            (orbitDragging || event.rightMouseButton)) {
            cameraYaw -= event.mouseDeltaX * cameraOrbitSensitivity;
            cameraPitch = std::clamp(
                cameraPitch - event.mouseDeltaY * cameraOrbitSensitivity,
                -1.35f, 1.35f);
            updateCamera();
        }
        else if (event.type == platform::EventType::MouseWheel) {
            cameraDistance *= std::exp(-event.wheelY * cameraZoomSensitivity);
            cameraDistance = std::clamp(cameraDistance, 3.0f, 40.0f);
            updateCamera();
        }
    }

    void update(float deltaTime) {
        elapsedSeconds += deltaTime;
        if (animationPaused || animatedObject == 0) return;
        if (GameObject3D* object = world.find(animatedObject)) {
            object->transform.rotation.y += deltaTime * 0.48f;
        }
    }

    void renderScene() {
        renderer.beginFrame({16, 21, 30, 255});
        renderer.setCamera(camera);
        for (const GameObject3D& object : world.objects()) {
            if (object.visible && object.mesh != 0) {
                renderer.drawMesh(object.mesh, object.transform, object.material);
            }
        }
        renderer.endFrame();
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
            if (application != nullptr) {
                application->onRender(renderer);
            }
            else {
                for (const GameObject3D& object : world.objects()) {
                    if (object.visible && object.mesh != 0) {
                        renderer.drawMesh(object.mesh, object.transform, object.material);
                    }
                }
            }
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

    std::cout << "==============================================\n";
    std::cout << "         YOUR WORLD ENGINE - 3D CORE          \n";
    std::cout << "==============================================\n";
    std::cout << "[Core] Initializing 3D engine foundation...\n";

    if (!impl_->window.create(
        "Your World Engine - 3D Core", windowWidth, windowHeight, true)) {
        std::cerr << "[Core] OpenGL window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] OpenGL renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }

    if (!impl_->createDemoScene()) {
        std::cerr << "[Core] 3D demo resources could not be created.\n";
        impl_->renderer.destroy();
        impl_->window.destroy();
        return false;
    }
    impl_->initialized = true;
    std::cout << "[Core] 3D engine initialized successfully.\n";
    std::cout << "[Renderer] OpenGL 3.3 core, depth buffer, perspective camera, GPU mesh buffers.\n";
    std::cout << "[Input] Right-drag orbit | Wheel zoom | WASD move | Q/E height | +/- distance | R reset.\n";
    std::cout << "[Input] SPACE pauses/resumes the rotating demo object.\n";
    std::cout << "[Compatibility] The previous 2D renderer and 2D simulation modules remain in the project.\n";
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
    impl_->renderer.destroy();
    impl_->window.destroy();
    if (impl_->initialized) {
        std::cout << "[Core] 3D engine shutdown complete.\n";
    }
    impl_->initialized = false;
}

} // namespace yw
