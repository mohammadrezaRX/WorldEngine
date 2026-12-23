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

    struct DustParticle final {
        Vec3 position{};
        Vec3 velocity{};
        float age = 0.0f;
        float lifetime = 3.2f;
        float size = 0.32f;
        float seed = 0.0f;
        float mass = 0.0f;
    };
    World3D world;
    sand::SandWorld sandWorld;
    std::vector<sand::SandVisualParticle> sandVisualParticles;
    std::vector<renderer::SandRenderInstance> sandRenderInstances;
    std::vector<renderer::DustRenderInstance> dustRenderInstances;
    std::vector<renderer::MeshVertex3D> sandSurfaceVertices;
    std::vector<DustParticle> dustParticles;
    bool sandSimulationActive = false;
    // Rebuild the visible heightfield at 15 Hz; DEM physics continues at its own step rate.
    float sandSurfaceRebuildAccumulator = 1.0f / 15.0f;
    float airborneDustMass = 0.0f;
    std::uint32_t dustRandomState = 0xA341316CU;
    sand::SandToolState tool;
    renderer::Camera3D camera;

    int selectedTool = 0;
    bool leftDragging = false;
    float toolYaw = 0.0f;
    float sandMetricsTimer = 0.0f;
    float sandSlopeP95Degrees = 0.0f;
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

    std::size_t grainCount = 0;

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
        cameraPitch = 0.10f;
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

    [[nodiscard]] Vec3 screenToSandPoint(float mouseX, float mouseY) const noexcept {
        int width = 0;
        int height = 0;
        window.getSize(width, height);
        if (width <= 0 || height <= 0) return {tool.position.x, 0.0f, tool.position.z};

        const float ndcX = (mouseX / static_cast<float>(width)) * 2.0f - 1.0f;
        const float ndcY = 1.0f - (mouseY / static_cast<float>(height)) * 2.0f;
        const Vec3 forward = (camera.target - camera.position).normalized();
        const Vec3 worldUp{0.0f, 1.0f, 0.0f};
        const Vec3 right = cross(forward, worldUp).normalized();
        const Vec3 up = cross(right, forward).normalized();
        const float tangent = std::tan(camera.verticalFovRadians * 0.5f);
        const float aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        const Vec3 direction = (forward +
            right * (ndcX * tangent * aspectRatio) +
            up * (ndcY * tangent)).normalized();

        // First intersect the visible DEM grain surface, then fall back to the
        // level y=0 platform. This keeps shovel/tamper interaction on top of dunes.
        float nearestDistance = std::numeric_limits<float>::max();
        Vec3 hitPoint{tool.position.x, 0.0f, tool.position.z};
        bool hasHit = false;

        if (direction.y < -1.0e-4f) {
            const float floorDistance = -camera.position.y / direction.y;
            if (floorDistance > 0.0f) {
                nearestDistance = floorDistance;
                hitPoint = camera.position + direction * floorDistance;
                hasHit = true;
            }
        }

        for (const sand::SandParticle& particle : sandWorld.particles()) {
            const Vec3 originToCenter = camera.position - particle.position;
            const float b = dot(originToCenter, direction);
            const float boundRadius = particle.radius * std::max({
                particle.shapeScale.x, particle.shapeScale.y, particle.shapeScale.z});
            const float c = originToCenter.lengthSquared() - boundRadius * boundRadius;
            const float discriminant = b * b - c;
            if (discriminant < 0.0f) continue;
            const float root = std::sqrt(discriminant);
            float hitDistance = -b - root;
            if (hitDistance <= 0.0f) hitDistance = -b + root;
            if (hitDistance > 0.0f && hitDistance < nearestDistance) {
                nearestDistance = hitDistance;
                hitPoint = camera.position + direction * hitDistance;
                hasHit = true;
            }
        }

        if (!hasHit) return {tool.position.x, 0.0f, tool.position.z};
        hitPoint.x = std::clamp(hitPoint.x, -13.7f, 13.7f);
        hitPoint.z = std::clamp(hitPoint.z, -13.7f, 13.7f);
        return hitPoint;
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

    [[nodiscard]] float dustRandom01() noexcept {
        dustRandomState ^= dustRandomState << 13U;
        dustRandomState ^= dustRandomState >> 17U;
        dustRandomState ^= dustRandomState << 5U;
        return static_cast<float>(dustRandomState & 0x00FFFFFFU) / 16777215.0f;
    }

    void emitImpactDust(const Vec3& impactPoint, float strength) {
        constexpr std::size_t burstCount = 96U;
        if (dustParticles.size() >= 1800U) return;
        const float totalDustMass = sandWorld.extractMassAtPoint(
            impactPoint, 1.10f, 0.025f);
        if (totalDustMass <= 0.0f) return;
        const std::size_t available = std::min(
            burstCount, 1800U - dustParticles.size());
        const float massPerPuff = totalDustMass / static_cast<float>(available);
        airborneDustMass += totalDustMass;

        for (std::size_t i = 0; i < available; ++i) {
            DustParticle dust;
            const float angle = dustRandom01() * 6.28318530718f;
            const float radial = std::sqrt(dustRandom01()) * 0.92f;
            dust.position = impactPoint + Vec3{
                std::cos(angle) * radial,
                0.08f + dustRandom01() * 0.30f,
                std::sin(angle) * radial};
            const float lift = 0.85f + strength * 0.28f + dustRandom01() * 0.80f;
            dust.velocity = Vec3{
                std::cos(angle) * (0.25f + dustRandom01() * 0.85f),
                lift,
                std::sin(angle) * (0.25f + dustRandom01() * 0.85f)};
            dust.lifetime = 2.2f + dustRandom01() * 2.0f;
            dust.size = 0.38f + dustRandom01() * 0.62f;
            dust.seed = dustRandom01();
            dust.mass = massPerPuff;
            dustParticles.push_back(dust);
        }
    }

    void updateSandVisuals() {
        sandWorld.buildVisualParticles(sandVisualParticles);
        sandRenderInstances.clear();
        sandRenderInstances.reserve(sandVisualParticles.size());
        for (const sand::SandVisualParticle& grain : sandVisualParticles) {
            renderer::SandRenderInstance instance;
            instance.position = grain.position;
            instance.scale = {
                grain.radius * 2.0f * grain.shapeScale.x,
                grain.radius * 2.0f * grain.shapeScale.y,
                grain.radius * 2.0f * grain.shapeScale.z};
            instance.tint = grain.tint;
            instance.textureScale = 1.0f;
            instance.rotationSeed = grain.rotationSeed;
            sandRenderInstances.push_back(instance);
        }
        (void)renderer.updateSandInstances(sandRenderInstances);
    }

    void updateDust(float dt) {
        for (std::size_t i = 0; i < dustParticles.size();) {
            DustParticle& dust = dustParticles[i];
            dust.age += dt;
            const float flutter = std::sin(dust.age * 2.7f + dust.seed * 17.0f);
            dust.velocity += Vec3{flutter * 0.16f, -0.82f, -flutter * 0.11f} * dt;
            dust.velocity *= std::exp(-0.18f * dt);
            dust.position += dust.velocity * dt;
            if (dust.age >= dust.lifetime) {
                sandWorld.depositMassAtPoint(dust.position, dust.mass);
                airborneDustMass = std::max(0.0f, airborneDustMass - dust.mass);
                dustParticles[i] = dustParticles.back();
                dustParticles.pop_back();
                continue;
            }
            ++i;
        }

        dustRenderInstances.clear();
        dustRenderInstances.reserve(dustParticles.size());
        for (const DustParticle& dust : dustParticles) {
            const float normalizedAge = std::clamp(dust.age / dust.lifetime, 0.0f, 1.0f);
            const float fadeIn = std::clamp(dust.age / 0.22f, 0.0f, 1.0f);
            const float fadeOut = std::clamp((1.0f - normalizedAge) * 2.6f, 0.0f, 1.0f);
            renderer::DustRenderInstance instance;
            instance.position = dust.position;
            instance.size = dust.size * (1.0f + 1.35f * normalizedAge);
            instance.tint = {
                0.78f + dust.seed * 0.08f,
                0.70f + dust.seed * 0.08f,
                0.57f + dust.seed * 0.06f};
            instance.opacity = 0.58f * fadeIn * fadeOut;
            instance.rotation = dust.seed * 6.28318530718f + dust.age * 0.12f;
            instance.textureFrame = std::floor(dust.seed * 16.0f);
            dustRenderInstances.push_back(instance);
        }

        const Vec3 cameraPosition = camera.position;
        std::sort(dustRenderInstances.begin(), dustRenderInstances.end(),
            [&cameraPosition](const renderer::DustRenderInstance& a,
                              const renderer::DustRenderInstance& b) {
                return (a.position - cameraPosition).lengthSquared() >
                       (b.position - cameraPosition).lengthSquared();
            });
        (void)renderer.updateDustInstances(dustRenderInstances);
    }

    [[nodiscard]] bool trySandImpact() {
        const Vec3 direction = cameraForward();
        float nearestT = std::numeric_limits<float>::max();
        Vec3 hitPoint{};
        bool hit = false;
        for (const sand::SandParticle& particle : sandWorld.particles()) {
            const Vec3 radii{
                std::max(0.025f, particle.radius * particle.shapeScale.x),
                std::max(0.025f, particle.radius * particle.shapeScale.y),
                std::max(0.025f, particle.radius * particle.shapeScale.z)};
            const Vec3 origin = camera.position - particle.position;
            const Vec3 scaledOrigin{origin.x / radii.x, origin.y / radii.y, origin.z / radii.z};
            const Vec3 scaledDirection{direction.x / radii.x, direction.y / radii.y, direction.z / radii.z};
            const float aa = dot(scaledDirection, scaledDirection);
            const float bb = 2.0f * dot(scaledOrigin, scaledDirection);
            const float cc = dot(scaledOrigin, scaledOrigin) - 1.0f;
            const float discriminant = bb * bb - 4.0f * aa * cc;
            if (discriminant < 0.0f || aa <= 1.0e-8f) continue;
            const float root = std::sqrt(discriminant);
            float t = (-bb - root) / (2.0f * aa);
            if (t <= 0.0f) t = (-bb + root) / (2.0f * aa);
            if (t > 0.0f && t < nearestT) {
                nearestT = t;
                hitPoint = camera.position + direction * t;
                hit = true;
            }
        }
        if (!hit) return false;
        constexpr float impactStrength = 3.8f;
        constexpr float impactRadius = 1.65f;
        const Vec3 impulseDirection = direction;
        sandWorld.strike(hitPoint, impulseDirection, impactRadius, impactStrength);
        sandSimulationActive = true;
        // Dust and loose-grain rendering are intentionally disabled while the
        // DEM contact model, dune shape and impact response are being stabilized.
        std::cout << "[Impact] LMB hit sand | strength=" << impactStrength
                  << " | dust visuals disabled\n";
        return true;
    }

    void rebuildSandSurface() {
        // The continuous heightfield is the only visible sand surface.
        // DEM aggregates remain hidden physical proxies during this stage.
        constexpr int gridSize = 128;
        constexpr float minX = -12.0f;
        constexpr float minZ = -14.0f;
        constexpr float extentX = 24.0f;
        constexpr float extentZ = 24.0f;
        constexpr float stepX = extentX / static_cast<float>(gridSize - 1);
        constexpr float stepZ = extentZ / static_cast<float>(gridSize - 1);
        std::vector<float> heights(static_cast<std::size_t>(gridSize * gridSize), 0.0f);

        // Reconstruct the visible heightfield from the persistent DEM aggregates.
        // Each aggregate contributes its spherical upper envelope; no analytic dune
        // profile is rendered independently of the physical mass distribution.
        for (const sand::SandParticle& particle : sandWorld.particles()) {
            const float radiusX = particle.radius * particle.shapeScale.x;
            const float radiusY = particle.radius * particle.shapeScale.y;
            const float radiusZ = particle.radius * particle.shapeScale.z;
            const int minGridX = std::max(0, static_cast<int>(
                std::floor((particle.position.x - radiusX - minX) / stepX)));
            const int maxGridX = std::min(gridSize - 1, static_cast<int>(
                std::ceil((particle.position.x + radiusX - minX) / stepX)));
            const int minGridZ = std::max(0, static_cast<int>(
                std::floor((particle.position.z - radiusZ - minZ) / stepZ)));
            const int maxGridZ = std::min(gridSize - 1, static_cast<int>(
                std::ceil((particle.position.z + radiusZ - minZ) / stepZ)));
            for (int z = minGridZ; z <= maxGridZ; ++z) {
                const float worldZ = minZ + static_cast<float>(z) * stepZ;
                const float dz = (worldZ - particle.position.z) / radiusZ;
                for (int x = minGridX; x <= maxGridX; ++x) {
                    const float worldX = minX + static_cast<float>(x) * stepX;
                    const float dx = (worldX - particle.position.x) / radiusX;
                    const float radialSquared = dx * dx + dz * dz;
                    if (radialSquared > 1.0f) continue;
                    const float surfaceY = particle.position.y +
                        radiusY * std::sqrt(std::max(1.0f - radialSquared, 0.0f));
                    float& height = heights[static_cast<std::size_t>(z * gridSize + x)];
                    height = std::max(height, surfaceY);
                }
            }
        }

        // Coarse DEM spheres are a physical representation, not the final visible
        // grain pattern. Smooth their upper envelope into one continuous sand skin.
        std::vector<float> smoothedHeights(heights.size(), 0.0f);
        // Only a very light reconstruction filter: repeated diffusion was
        // flattening the dune and creating a fluid-like rolling surface.
        for (int pass = 0; pass < 2; ++pass) {
            for (int z = 1; z < gridSize - 1; ++z) {
                for (int x = 1; x < gridSize - 1; ++x) {
                    const std::size_t i = static_cast<std::size_t>(z * gridSize + x);
                    const float center = heights[i] * 4.0f;
                    const float cardinal =
                        heights[i - 1] + heights[i + 1] +
                        heights[i - gridSize] + heights[i + gridSize];
                    const float diagonal =
                        heights[i - gridSize - 1] + heights[i - gridSize + 1] +
                        heights[i + gridSize - 1] + heights[i + gridSize + 1];
                    const float average = (center + cardinal * 2.0f + diagonal) / 16.0f;
                    // A restrained filter hides only the smallest DEM sampling
                    // artifacts; it must not diffuse the dune toward a flat liquid wave.
                    smoothedHeights[i] = heights[i] + (average - heights[i]) * 0.18f;
                }
            }
            heights.swap(smoothedHeights);
            std::fill(smoothedHeights.begin(), smoothedHeights.end(), 0.0f);
        }

        // Estimate the exposed dune's slope distribution. The 95th percentile is a
        // robust angle-of-repose proxy; it is not a substitute for a dedicated slump test.
        std::vector<float> surfaceSlopes;
        surfaceSlopes.reserve(static_cast<std::size_t>((gridSize - 2) * (gridSize - 2)));
        for (int z = 1; z < gridSize - 1; ++z) {
            for (int x = 1; x < gridSize - 1; ++x) {
                const std::size_t i = static_cast<std::size_t>(z * gridSize + x);
                if (heights[i] < 0.03f || heights[i - 1] < 0.02f ||
                    heights[i + 1] < 0.02f || heights[i - gridSize] < 0.02f ||
                    heights[i + gridSize] < 0.02f) continue;
                const float dx = (heights[i + 1] - heights[i - 1]) / (2.0f * stepX);
                const float dz = (heights[i + gridSize] - heights[i - gridSize]) / (2.0f * stepZ);
                surfaceSlopes.push_back(std::atan(std::sqrt(dx * dx + dz * dz)) *
                    (180.0f / 3.14159265358979323846f));
            }
        }
        if (!surfaceSlopes.empty()) {
            const std::size_t p95 = static_cast<std::size_t>(
                0.95f * static_cast<float>(surfaceSlopes.size() - 1));
            std::nth_element(surfaceSlopes.begin(), surfaceSlopes.begin() + p95,
                surfaceSlopes.end());
            sandSlopeP95Degrees = surfaceSlopes[p95];
        } else {
            sandSlopeP95Degrees = 0.0f;
        }

        sandSurfaceVertices.clear();
        sandSurfaceVertices.reserve(127U * 127U * 6U);
        const auto vertexAt = [&](int x, int z) {
            const std::size_t i = static_cast<std::size_t>(z * gridSize + x);
            const float left = heights[static_cast<std::size_t>(z * gridSize + std::max(0, x - 1))];
            const float right = heights[static_cast<std::size_t>(z * gridSize + std::min(gridSize - 1, x + 1))];
            const float back = heights[static_cast<std::size_t>(std::max(0, z - 1) * gridSize + x)];
            const float front = heights[static_cast<std::size_t>(std::min(gridSize - 1, z + 1) * gridSize + x)];
            const Vec3 normal = Vec3{
                -(right - left) / (2.0f * stepX), 1.0f,
                -(front - back) / (2.0f * stepZ)}.normalized();
            const float px = minX + static_cast<float>(x) * stepX;
            const float pz = minZ + static_cast<float>(z) * stepZ;
            return renderer::MeshVertex3D{
                {px, heights[i] + 0.003f, pz}, normal, {px * 5.0f, pz * 5.0f}};
        };

        for (int z = 0; z < gridSize - 1; ++z) {
            for (int x = 0; x < gridSize - 1; ++x) {
                const std::size_t i = static_cast<std::size_t>(z * gridSize + x);
                const float maximum = std::max({
                    heights[i], heights[i + 1],
                    heights[i + gridSize], heights[i + gridSize + 1]});
                // Do not draw the flat rectangular area around the dune.
                if (maximum < 0.002f) continue;
                const auto a = vertexAt(x, z);
                const auto b = vertexAt(x, z + 1);
                const auto c = vertexAt(x + 1, z);
                const auto d = vertexAt(x + 1, z + 1);
                sandSurfaceVertices.insert(sandSurfaceVertices.end(), {a, b, c, c, b, d});
            }
        }
        if (!sandSurfaceVertices.empty() && !renderer.updateSandSurface(sandSurfaceVertices)) {
            std::cerr << "[Sand] Failed to upload the continuous dune surface.\n";
        }
    }

    void initializeSandDiagnosticsLog() {
        std::ofstream log("E:\\World Engine\\SandDiagnostics.txt", std::ios::trunc);
        if (log) {
            log << "elapsed_s,particle_count,candidate_pair_checks,particle_contact_pairs,physics_ms,physics_substeps,surface_slope_p95_deg\n";
        } else {
            std::cerr << "[SandDebug] Could not create E:\\World Engine\\SandDiagnostics.txt\n";
        }
        sandMetricsTimer = 0.0f;
    }

    void appendSandDiagnostics(float deltaTime) {
        sandMetricsTimer += deltaTime;
        if (sandMetricsTimer < 1.0f) return;
        sandMetricsTimer = 0.0f;
        const sand::SandWorld::StepDiagnostics& d = sandWorld.diagnostics();
        std::ofstream log("E:\\World Engine\\SandDiagnostics.txt", std::ios::app);
        if (!log) {
            std::cerr << "[SandDebug] Could not append diagnostics log.\n";
            return;
        }
        log << skyTimeSeconds << ',' << sandWorld.particleCount() << ','
            << d.candidatePairs << ',' << d.contactPairs << ','
            << d.physicsMilliseconds << ',' << d.substeps << ','
            << sandSlopeP95Degrees << '\n';
    }

    [[nodiscard]] bool createDemoScene() {
        // Physics-only sand stage: DEM impacts remain active, while dust and
        // loose-grain visual effects are disabled until contact stability is proven.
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
        // The visible dune is now generated from the same persistent DEM mass
        // that will later receive impacts and deposit airborne sand.
        sandWorld.createTestMound();
        sandWorld.setWindEnabled(false);
        rebuildSandSurface();
        initializeSandDiagnosticsLog();
        std::cout << "[Sand] Persistent dune DEM initialized: "
                  << sandWorld.particleCount() << " aggregates, mass "
                  << sandWorld.totalMass() << ".\n";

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
        std::cout << "[Input] LMB: strong sand impact + mass-tracked dust burst. Tab captures mouse for aiming.\n";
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
        if (sandSimulationActive) {
            sandWorld.step(safeDelta);
            sandSurfaceRebuildAccumulator += safeDelta;
            if (sandSurfaceRebuildAccumulator >= (1.0f / 15.0f)) {
                rebuildSandSurface();
                sandSurfaceRebuildAccumulator = 0.0f;
            }
            appendSandDiagnostics(safeDelta);
        }
        // Dust motion/update is disabled during the physics-only stage.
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
        // Loose visual grains and dust are intentionally not rendered yet.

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
    std::cout << "[Scene] DEM dune and LMB impact physics active; dust/grain visuals disabled.\n";
    std::cout << "[Input] Camera controls and LMB sand impact enabled; wind disabled.\n";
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
