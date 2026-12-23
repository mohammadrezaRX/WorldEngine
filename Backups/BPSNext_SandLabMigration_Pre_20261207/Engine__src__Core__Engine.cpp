#include "YourWorld/Core/Engine.hpp"
#include "YourWorld/Core/Application.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/Physics/BPS/BPSWorld.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <limits>
#include <thread>
#include <vector>

namespace yw {
namespace {
using Clock = std::chrono::steady_clock;

constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float fixedPhysicsStep = 1.0f / 60.0f;
constexpr float cameraMouseSensitivity = 0.0024f;
constexpr float targetFrameSeconds = 1.0f / 60.0f;
// Place the game sun in the initial camera's forward sky so it is clearly visible.
constexpr Vec3 sceneSunDirection{0.12f, 0.22f, -0.968f};
}

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer3D renderer;
    PhysicsWorld3D physics;
    ::yw::physics::bps::BPSWorld sandBps;
    World3D world;
    renderer::Camera3D camera;

    std::vector<renderer::MeshVertex3D> sandSurfaceVertices;
    std::vector<renderer::DustRenderInstance> dustRenderInstances;
    float sandSurfaceRebuildAccumulator = 0.0f;

    int selectedTool = 0;
    bool leftDragging = false;
    float toolYaw = 0.0f;
    float skyTimeSeconds = 0.0f;

    renderer::MeshHandle cubeMesh = 0;
    renderer::MeshHandle sphereMesh = 0;
    renderer::MeshHandle planeMesh = 0;

    bool initialized = false;
    bool running = false;
    bool simulationPaused = false;
    bool gravityEnabled = true;

    // First-person free-fly camera input state.
    bool cameraLookActive = false;
    bool moveForward = false;
    bool moveBackward = false;
    bool moveLeft = false;
    bool moveRight = false;
    bool moveUp = false;
    bool moveDown = false;
    bool moveFast = false;
    bool moveSlow = false;
    float cameraYaw = 0.0f;
    float cameraPitch = -0.18f;
    float cameraMoveSpeed = 14.0f;
    float physicsAccumulator = 0.0f;

    [[nodiscard]] Vec3 cameraForward() const noexcept {
        const float cp = std::cos(cameraPitch);
        return Vec3{
            std::sin(cameraYaw) * cp,
            std::sin(cameraPitch),
            -std::cos(cameraYaw) * cp
        }.normalized();
    }

    [[nodiscard]] Vec3 cameraRight() const noexcept {
        // Build the horizontal right axis from yaw only. This remains stable
        // near the upper/lower pitch limits and prevents camera roll/flips.
        return Vec3{std::cos(cameraYaw), 0.0f, std::sin(cameraYaw)};
    }

    void updateCamera() noexcept {
        constexpr float pitchLimit = 1.48352986f; // 85 degrees; avoid the vertical look singularity
        cameraPitch = std::clamp(cameraPitch, -pitchLimit, pitchLimit);
        const Vec3 forward = cameraForward();
        camera.target = camera.position + forward;
        camera.up = {0.0f, 1.0f, 0.0f};
        camera.verticalFovRadians = 1.30899694f; // 75 degrees, open-world default
        camera.nearPlane = 0.05f;
        camera.farPlane = 3000.0f;

        int width = 0;
        int height = 0;
        window.getSize(width, height);
        if (width > 0 && height > 0) {
            camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        }
    }

    void setCameraCapture(bool enabled) noexcept {
        cameraLookActive = enabled;
        window.setRelativeMouseMode(enabled);
        if (!enabled) {
            moveForward = moveBackward = moveLeft = moveRight = false;
            moveUp = moveDown = moveFast = moveSlow = false;
        }
    }

    void resetCamera() noexcept {
        camera.position = {0.0f, 5.0f, 18.0f};
        cameraYaw = 0.0f;
        cameraPitch = -0.18f;
        cameraMoveSpeed = 14.0f;
        updateCamera();
    }

    void updateCameraMovement(float deltaTime) noexcept {
        if (!cameraLookActive || deltaTime <= 0.0f) return;
        const Vec3 forward = cameraForward();
        const Vec3 right = cameraRight();
        Vec3 movement{};
        if (moveForward) movement += forward;
        if (moveBackward) movement -= forward;
        if (moveRight) movement += right;
        if (moveLeft) movement -= right;
        if (moveUp) movement.y += 1.0f;
        if (moveDown) movement.y -= 1.0f;

        const float magnitudeSquared = movement.lengthSquared();
        if (magnitudeSquared <= 1.0e-8f) return;

        float speed = cameraMoveSpeed;
        if (moveFast) speed *= 4.0f;
        if (moveSlow) speed *= 0.25f;
        movement *= 1.0f / std::sqrt(magnitudeSquared);
        camera.position += movement * (speed * deltaTime);
        updateCamera();
    }

    void setMovementKey(platform::KeyCode key, bool pressed) noexcept {
        switch (key) {
        case platform::KeyCode::W: moveForward = pressed; break;
        case platform::KeyCode::S: moveBackward = pressed; break;
        case platform::KeyCode::A: moveLeft = pressed; break;
        case platform::KeyCode::D: moveRight = pressed; break;
        case platform::KeyCode::E:
        case platform::KeyCode::Space: moveUp = pressed; break;
        case platform::KeyCode::Q:
        case platform::KeyCode::C: moveDown = pressed; break;
        case platform::KeyCode::Shift: moveFast = pressed; break;
        case platform::KeyCode::Control: moveSlow = pressed; break;
        default: break;
        }
    }

    [[nodiscard]] Vec3 screenRay(float mouseX, float mouseY) const noexcept {
        int width = 0;
        int height = 0;
        window.getSize(width, height);
        if (width <= 0 || height <= 0) return cameraForward();

        const float ndcX = (mouseX / static_cast<float>(width)) * 2.0f - 1.0f;
        const float ndcY = 1.0f - (mouseY / static_cast<float>(height)) * 2.0f;
        const Vec3 forward = cameraForward();
        const Vec3 worldUp{0.0f, 1.0f, 0.0f};
        const Vec3 right = cross(forward, worldUp).normalized();
        const Vec3 up = cross(right, forward).normalized();
        const float tangent = std::tan(camera.verticalFovRadians * 0.5f);
        const float aspect = static_cast<float>(width) / static_cast<float>(height);
        return (forward + right * (ndcX * tangent * aspect) +
            up * (ndcY * tangent)).normalized();
    }

    void rebuildSandSurface() {
        constexpr int minimumGridSize = 96;
        constexpr int maximumGridSize = 128;
        constexpr float targetCellSize = 0.145f;
        constexpr float worldMargin = 1.0f;

        std::vector<::yw::physics::bps::SurfaceSample> samples;
        sandBps.buildSurfaceSamples(samples);
        sandSurfaceVertices.clear();

        // No material samples means no surface. Explicitly clear the previous
        // GPU vertex count so stale geometry cannot remain visible.
        if (samples.empty()) {
            if (!renderer.updateSandSurface(sandSurfaceVertices)) {
                std::cerr << "[BPS] Empty surface clear failed.\n";
            }
            return;
        }

        float minCenterX = std::numeric_limits<float>::max();
        float maxCenterX = std::numeric_limits<float>::lowest();
        float minCenterZ = std::numeric_limits<float>::max();
        float maxCenterZ = std::numeric_limits<float>::lowest();
        float maximumRadius = 0.0f;
        for (const ::yw::physics::bps::SurfaceSample& sample : samples) {
            if (!std::isfinite(sample.position.x) ||
                !std::isfinite(sample.position.z) ||
                !std::isfinite(sample.radius) || sample.radius <= 1.0e-5f) {
                continue;
            }
            minCenterX = std::min(minCenterX, sample.position.x);
            maxCenterX = std::max(maxCenterX, sample.position.x);
            minCenterZ = std::min(minCenterZ, sample.position.z);
            maxCenterZ = std::max(maxCenterZ, sample.position.z);
            maximumRadius = std::max(maximumRadius, sample.radius);
        }
        if (maximumRadius <= 1.0e-5f) {
            if (!renderer.updateSandSurface(sandSurfaceVertices)) {
                std::cerr << "[BPS] Invalid surface clear failed.\n";
            }
            return;
        }

        // The surface follows the actual material bounds. The former fixed
        // [-7,+7] square silently clipped any sand that travelled outside it.
        const float minX = minCenterX - maximumRadius - worldMargin;
        const float maxX = maxCenterX + maximumRadius + worldMargin;
        const float minZ = minCenterZ - maximumRadius - worldMargin;
        const float maxZ = maxCenterZ + maximumRadius + worldMargin;
        const float extentX = std::max(maxX - minX, 2.0f);
        const float extentZ = std::max(maxZ - minZ, 2.0f);
        const auto resolutionFor = [=](float extent) {
            return std::clamp(
                static_cast<int>(std::ceil(extent / targetCellSize)) + 1,
                minimumGridSize, maximumGridSize);
        };
        const int gridSizeX = resolutionFor(extentX);
        const int gridSizeZ = resolutionFor(extentZ);
        const float stepX = extentX / static_cast<float>(gridSizeX - 1);
        const float stepZ = extentZ / static_cast<float>(gridSizeZ - 1);
        const float groundY = sandBps.settings().groundHeight;
        std::vector<float> heights(
            static_cast<std::size_t>(gridSizeX * gridSizeZ), groundY);

        for (const ::yw::physics::bps::SurfaceSample& sample : samples) {
            const float radius = sample.radius;
            if (!std::isfinite(radius) || radius <= 1.0e-5f) continue;
            const int minGridX = std::max(0, static_cast<int>(
                std::floor((sample.position.x - radius - minX) / stepX)));
            const int maxGridX = std::min(gridSizeX - 1, static_cast<int>(
                std::ceil((sample.position.x + radius - minX) / stepX)));
            const int minGridZ = std::max(0, static_cast<int>(
                std::floor((sample.position.z - radius - minZ) / stepZ)));
            const int maxGridZ = std::min(gridSizeZ - 1, static_cast<int>(
                std::ceil((sample.position.z + radius - minZ) / stepZ)));

            for (int z = minGridZ; z <= maxGridZ; ++z) {
                const float worldZ = minZ + static_cast<float>(z) * stepZ;
                const float dz = (worldZ - sample.position.z) / radius;
                for (int x = minGridX; x <= maxGridX; ++x) {
                    const float worldX = minX + static_cast<float>(x) * stepX;
                    const float dx = (worldX - sample.position.x) / radius;
                    const float radialSquared = dx * dx + dz * dz;
                    if (radialSquared > 1.0f) continue;

                    const float surfaceY = sample.position.y +
                        radius * std::sqrt(std::max(1.0f - radialSquared, 0.0f));
                    float& height = heights[static_cast<std::size_t>(z * gridSizeX + x)];
                    height = std::max(height, surfaceY);
                }
            }
        }

        // Reconstruct a continuous bulk surface instead of exposing the
        // spherical envelope of every coarse BPS representative. This filter
        // affects render geometry only; it never feeds back into the solver.
        constexpr int blurRadius = 2;
        constexpr float blurWeights[5] = {1.0f / 16.0f, 4.0f / 16.0f,
            6.0f / 16.0f, 4.0f / 16.0f, 1.0f / 16.0f};
        std::vector<float> filtered(heights.size(), groundY);
        for (int pass = 0; pass < 4; ++pass) {
            for (int z = 0; z < gridSizeZ; ++z) {
                for (int x = 0; x < gridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -blurRadius; offset <= blurRadius; ++offset) {
                        const int sampleX = std::clamp(x + offset, 0, gridSizeX - 1);
                        sum += heights[static_cast<std::size_t>(z * gridSizeX + sampleX)] *
                            blurWeights[offset + blurRadius];
                    }
                    filtered[static_cast<std::size_t>(z * gridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
            for (int z = 0; z < gridSizeZ; ++z) {
                for (int x = 0; x < gridSizeX; ++x) {
                    float sum = 0.0f;
                    for (int offset = -blurRadius; offset <= blurRadius; ++offset) {
                        const int sampleZ = std::clamp(z + offset, 0, gridSizeZ - 1);
                        sum += heights[static_cast<std::size_t>(sampleZ * gridSizeX + x)] *
                            blurWeights[offset + blurRadius];
                    }
                    filtered[static_cast<std::size_t>(z * gridSizeX + x)] = sum;
                }
            }
            heights.swap(filtered);
        }

        sandSurfaceVertices.reserve(
            static_cast<std::size_t>(maximumGridSize * maximumGridSize * 6));
        const auto vertexAt = [&](int x, int z) {
            const std::size_t index = static_cast<std::size_t>(z * gridSizeX + x);
            const float left = heights[static_cast<std::size_t>(
                z * gridSizeX + std::max(0, x - 1))];
            const float right = heights[static_cast<std::size_t>(
                z * gridSizeX + std::min(gridSizeX - 1, x + 1))];
            const float back = heights[static_cast<std::size_t>(
                std::max(0, z - 1) * gridSizeX + x)];
            const float front = heights[static_cast<std::size_t>(
                std::min(gridSizeZ - 1, z + 1) * gridSizeX + x)];
            const Vec3 normal = Vec3{
                -(right - left) / (2.0f * stepX), 1.0f,
                -(front - back) / (2.0f * stepZ)}.normalized();
            const float px = minX + static_cast<float>(x) * stepX;
            const float pz = minZ + static_cast<float>(z) * stepZ;
            return renderer::MeshVertex3D{
                {px, heights[index] + 0.004f, pz},
                normal, {px * 3.5f, pz * 3.5f}};
        };

        for (int z = 0; z < gridSizeZ - 1; ++z) {
            for (int x = 0; x < gridSizeX - 1; ++x) {
                const std::size_t index = static_cast<std::size_t>(z * gridSizeX + x);
                const float maximum = std::max({
                    heights[index], heights[index + 1],
                    heights[index + gridSizeX], heights[index + gridSizeX + 1]});
                if (maximum < groundY + 0.015f) continue;
                const auto a = vertexAt(x, z);
                const auto b = vertexAt(x, z + 1);
                const auto c = vertexAt(x + 1, z);
                const auto d = vertexAt(x + 1, z + 1);
                sandSurfaceVertices.insert(
                    sandSurfaceVertices.end(), {a, b, c, c, b, d});
            }
        }

        if (!renderer.updateSandSurface(sandSurfaceVertices)) {
            std::cerr << "[BPS] Continuous surface upload failed.\n";
        }
    }

    void updateSandDustRenderData() {
        dustRenderInstances.clear();
        const auto& dust = sandBps.dustParticles();
        dustRenderInstances.reserve(dust.size());
        for (const ::yw::physics::bps::DustParticle& particle : dust) {
            renderer::DustRenderInstance instance;
            instance.position = particle.position;
            instance.size = particle.radius * 2.2f;
            instance.tint = {0.78f, 0.70f, 0.56f};
            instance.opacity = std::clamp(0.52f - particle.age * 0.035f, 0.08f, 0.52f);
            instance.rotation = particle.age * 0.35f;
            instance.textureFrame = static_cast<float>(
                static_cast<std::uint32_t>(particle.age * 5.0f) % 16U);
            dustRenderInstances.push_back(instance);
        }
        (void)renderer.updateDustInstances(dustRenderInstances);
    }

    [[nodiscard]] bool trySandImpact() {
        const Vec3 direction = screenRay(
            static_cast<float>(windowWidth) * 0.5f,
            static_cast<float>(windowHeight) * 0.5f);
        Vec3 hitPoint{};
        if (!sandBps.raycastSurface(camera.position, direction, hitPoint)) return false;

        // Treat the mouse strike as a hand tool, not an explosion. The
        // previous 7.8 kN·s impulse over a 1.15 m radius launched a large
        // fraction of the coarse 100 kg representatives and triggered a
        // hierarchy split, which looked like the heap liquefying.
        constexpr float toolStrikeImpulse = 80.0f; // kg·m/s (N·s)
        const Vec3 impactImpulse =
            direction * toolStrikeImpulse + Vec3{0.0f, 16.0f, 0.0f};
        sandBps.applyImpulseAtPoint(hitPoint, impactImpulse, 0.55f);
        rebuildSandSurface();
        updateSandDustRenderData();
        std::cout << "[BPS] Local impact at (" << hitPoint.x << ", "
                  << hitPoint.y << ", " << hitPoint.z << ") | active leaves="
                  << sandBps.activeParticleCount() << " | branch operations="
                  << sandBps.diagnostics().branchOperations << '\n';
        return true;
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

    [[nodiscard]] bool createDemoScene() {
        // Base scene setup; SandLab rendering resources remain available without a simulation backend.
        physics.removeAllBodies();
        world.clear();
        physicsAccumulator = 0.0f;

        cubeMesh = renderer.createMesh(renderer::Mesh3D::makeCube());
        planeMesh = renderer.createMesh(renderer::Mesh3D::makePlane());
        if (cubeMesh == 0 || planeMesh == 0) {
            std::cerr << "[Ground] Could not upload the ground meshes.\n";
            return false;
        }

#ifndef YW_ASSET_DIR
#define YW_ASSET_DIR "Assets"
#endif
        const std::string sandAssetDirectory =
            std::string(YW_ASSET_DIR) + "/Materials/Sand";
        if (!renderer.createSandResources(sandAssetDirectory)) {
            std::cerr << "[Ground] Existing PBR sand/ground texture resources failed to load.\n";
            return false;
        }

        // SandLab owns no second solver: its material state comes from BPS.
        sandBps.createTestMound();
        rebuildSandSurface();
        updateSandDustRenderData();
        std::cout << "[BPS] Initialized hierarchical sand mound | leaves="
                  << sandBps.activeParticleCount() << " | nodes="
                  << sandBps.hierarchyNodeCount() << " | mass="
                  << sandBps.totalMass() << " kg\n";

        physics.setGravity({0.0f, -9.81f, 0.0f});

        // Invisible Jolt collider: 80 x 1 x 80, with its top exactly at y=0.
        Transform3D colliderTransform;
        colliderTransform.position = {0.0f, -0.5f, 0.0f};
        colliderTransform.scale = {80.0f, 1.0f, 80.0f};
        GameObject3D& groundCollider = world.createObject(
            "Ground Collider", cubeMesh, colliderTransform);
        groundCollider.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
        groundCollider.body.isStatic = true;
        groundCollider.body.friction = 0.90f;
        groundCollider.body.restitution = 0.0f;
        groundCollider.visible = false;
        if (!physics.createBody(groundCollider)) {
            std::cerr << "[Ground] Failed to create the static physics floor.\n";
            return false;
        }

        resetCamera();
        setCameraCapture(true);
        std::cout << "[Ground] Flat 80 x 80 plane at y=0.\n";
        std::cout << "[Ground] Static Jolt collider active; top surface is exactly y=0.\n";
        std::cout << "[Camera] Free-fly FPS camera enabled; crosshair HUD active.\n";
        std::cout << "[Camera] WASD move | Mouse look | Space/E up | Q/C down | Shift boost | Ctrl precision.\n";
        std::cout << "[Camera] Tab capture/release | Esc release | Wheel speed | [ ] speed fine-tune | R reset.\n";
        std::cout << "[Input] Tab captures mouse for aiming.\n";
        return true;
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            setCameraCapture(false);
            running = false;
            return;
        }
        if (event.type == platform::EventType::FocusLost) {
            setCameraCapture(false);
            return;
        }

        if (event.type == platform::EventType::KeyDown ||
            event.type == platform::EventType::KeyUp) {
            const bool pressed = event.type == platform::EventType::KeyDown;
            setMovementKey(event.key, pressed);
            if (!pressed || event.repeat) return;

            switch (event.key) {
            case platform::KeyCode::Escape:
                setCameraCapture(false);
                break;
            case platform::KeyCode::Tab:
                setCameraCapture(!cameraLookActive);
                break;
            case platform::KeyCode::R:
                resetCamera();
                break;
            case platform::KeyCode::LeftBracket:
                cameraMoveSpeed = std::max(2.0f, cameraMoveSpeed / 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            case platform::KeyCode::RightBracket:
                cameraMoveSpeed = std::min(200.0f, cameraMoveSpeed * 1.25f);
                std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
                break;
            default:
                break;
            }
            return;
        }

        if (event.type == platform::EventType::MouseButtonDown && event.leftMouseButton) {
            (void)trySandImpact();
            return;
        }

        if (event.type == platform::EventType::MouseMotion && cameraLookActive) {
            cameraYaw += event.mouseDeltaX * cameraMouseSensitivity;
            cameraPitch -= event.mouseDeltaY * cameraMouseSensitivity;
            cameraYaw = std::remainder(cameraYaw, 6.28318530718f);
            updateCamera();
            return;
        }

        if (event.type == platform::EventType::MouseWheel) {
            cameraMoveSpeed = std::clamp(
                cameraMoveSpeed * std::exp(event.wheelY * 0.12f), 2.0f, 200.0f);
            std::cout << "[Camera] Move speed: " << cameraMoveSpeed << " m/s\n";
        }
    }

    void update(float deltaTime) {
        const float safeDelta = std::clamp(deltaTime, 0.0f, 0.05f);
        skyTimeSeconds += safeDelta;
        updateCameraMovement(safeDelta);
        if (simulationPaused) return;

        sandBps.step(safeDelta);
        sandSurfaceRebuildAccumulator += safeDelta;
        if (sandSurfaceRebuildAccumulator >= 0.10f) {
            rebuildSandSurface();
            updateSandDustRenderData();
            sandSurfaceRebuildAccumulator = 0.0f;
        }

        physicsAccumulator += safeDelta;

        // Fixed-step Jolt updates prevent frame-rate-dependent contact instability.
        int substeps = 0;
        while (physicsAccumulator >= fixedPhysicsStep && substeps < 4) {
            physics.step(world, fixedPhysicsStep, 1);
            physicsAccumulator -= fixedPhysicsStep;
            ++substeps;
        }
        if (substeps == 4) {
            physicsAccumulator = std::min(physicsAccumulator, fixedPhysicsStep);
        }
    }

    void renderWorld() {
        if (planeMesh == 0) return;

        // Draw the procedural atmosphere first, then the existing textured PBR ground.
        // Both use the same fixed sun direction for consistent illumination.
        renderer.drawSky(skyTimeSeconds, sceneSunDirection);
        renderer.drawSandGround();
        renderer.drawSandSurface();
        renderer.drawDustParticles();

        // Render ordinary world objects above the ground. The invisible collider
        // is deliberately excluded; it exists only for physical contact.
        for (const GameObject3D& object : world.objects()) {
            if (!object.visible || object.mesh == 0) continue;
            renderer.drawMesh(object.mesh, object.transform, object.material);
        }

        // Screen-locked four-segment crosshair, rendered through the HUD pipeline
        // so world depth never hides it.
        if (cameraLookActive && cubeMesh != 0) {
            const Vec3 forward = cameraForward();
            const Vec3 right = cameraRight();
            const Vec3 up = cross(right, forward).normalized();
            constexpr float reticleDistance = 1.5f;
            const Vec3 center = camera.position + forward * reticleDistance;
            const Vec3 reticleRotation{cameraPitch, -cameraYaw, 0.0f};

            int viewportWidth = 0;
            int viewportHeight = 0;
            window.getSize(viewportWidth, viewportHeight);
            if (viewportHeight > 0) {
                const float worldPerPixel =
                    (2.0f * reticleDistance * std::tan(camera.verticalFovRadians * 0.5f)) /
                    static_cast<float>(viewportHeight);

                const auto drawReticleSet = [&](float armPixels, float gapPixels,
                    float thicknessPixels, float depthPixels,
                    const renderer::Material3D& material) {
                    const float arm = armPixels * worldPerPixel;
                    const float gap = gapPixels * worldPerPixel;
                    const float thickness = thicknessPixels * worldPerPixel;
                    const float offset = gap * 0.5f + arm * 0.5f;
                    const float depth = depthPixels * worldPerPixel;

                    const auto drawBar = [&](const Vec3& position, bool horizontal) {
                        Transform3D bar;
                        bar.position = position;
                        bar.rotation = reticleRotation;
                        bar.scale = horizontal
                            ? Vec3{arm, thickness, depth}
                            : Vec3{thickness, arm, depth};
                        renderer.drawMeshOverlay(cubeMesh, bar, material);
                    };

                    drawBar(center + right * offset, true);
                    drawBar(center - right * offset, true);
                    drawBar(center + up * offset, false);
                    drawBar(center - up * offset, false);
                };

                renderer::Material3D outline;
                outline.baseColor = {0.015f, 0.018f, 0.022f};
                outline.roughness = 1.0f;
                renderer::Material3D core;
                core.baseColor = {0.96f, 0.97f, 1.0f};
                core.roughness = 1.0f;

                drawReticleSet(10.0f, 4.0f, 3.2f, 2.4f, outline);
                drawReticleSet(7.0f, 5.0f, 1.25f, 1.1f, core);
            }
        }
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
    std::cout << "          YOUR WORLD ENGINE - GROUND STAGE      \n";
    std::cout << "================================================\n";
    std::cout << "[Core] Initializing Vulkan renderer and ground physics...\n";

    if (!impl_->window.create(
        "Your World Engine - Ground Stage", windowWidth, windowHeight, true)) {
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
    std::cout << "[Scene] SandLab surface is driven by the hierarchical BPS material solver.\n";
    std::cout << "[Input] LMB: localized BPS impact | Free-fly camera: WASD + mouse.\n";
    std::cout << "[Physics] Jolt ground contact is stepped at a fixed 60 Hz.\n";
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
