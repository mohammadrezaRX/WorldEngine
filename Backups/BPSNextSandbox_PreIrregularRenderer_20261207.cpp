#include "Platform/Window.hpp"

#include "YourWorld/Math/Vec3.hpp"
#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"
#include "YourWorld/Renderer/Camera3D.hpp"
#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <thread>
#include <utility>
#include <vector>

namespace {

using yw::Vec3;
using yw::renderer::Camera3D;
using yw::renderer::Material3D;
using yw::renderer::Mesh3D;
using yw::renderer::MeshHandle;
using yw::renderer::Renderer3D;
using yw::Transform3D;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::SimulationWorld;
using yw::physics::bpsnext::SimulationWorldSettings;
using yw::physics::bpsnext::Triangle;

using Clock = std::chrono::steady_clock;

constexpr float kFixedStep = 1.0f / 120.0f;
constexpr float kPi = 3.14159265358979323846f;

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
    {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
    {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2}
}};

bool makeBoxGeometry(
    ParticleGeometry& output, float width, float height, float depth) {
    const float x = 0.5f * width;
    const float y = 0.5f * height;
    const float z = 0.5f * depth;
    std::vector<Vec3> vertices{
        {-x,-y,-z}, {x,-y,-z}, {x,y,-z}, {-x,y,-z},
        {-x,-y,z}, {x,-y,z}, {x,y,z}, {-x,y,z}
    };
    return output.buildConvex(std::move(vertices),
        std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()));
}

Vec3 rotateVector(const Vec3& value, const Quaternion& orientation) noexcept {
    const Vec3 vectorPart{orientation.x, orientation.y, orientation.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * orientation.w +
        cross(vectorPart, twiceCross);
}

Vec3 inverseRotateVector(
    const Vec3& value, const Quaternion& orientation) noexcept {
    return rotateVector(value, Quaternion{
        orientation.w, -orientation.x, -orientation.y, -orientation.z});
}

Vec3 quaternionToEuler(const Quaternion& q) noexcept {
    const float sinRollCosPitch = 2.0f * (q.w * q.x + q.y * q.z);
    const float cosRollCosPitch = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    const float roll = std::atan2(sinRollCosPitch, cosRollCosPitch);

    const float sinPitch = std::clamp(
        2.0f * (q.w * q.y - q.z * q.x), -1.0f, 1.0f);
    const float pitch = std::asin(sinPitch);

    const float sinYawCosPitch = 2.0f * (q.w * q.z + q.x * q.y);
    const float cosYawCosPitch = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    const float yaw = std::atan2(sinYawCosPitch, cosYawCosPitch);
    return {roll, pitch, yaw};
}

SimulationWorldSettings makeSettings() {
    SimulationWorldSettings settings;
    settings.gravity = {0.0f, -9.81f, 0.0f};
    settings.broadPhase.cellSize = 1.0f;
    settings.solver.velocityIterations = 48U;
    settings.solver.baumgarteFactor = 0.2f;
    settings.solver.penetrationSlopMeters = 0.003f;
    settings.solver.maximumBiasSpeed = 2.0f;
    settings.solver.enableFriction = true;
    settings.maximumContactCacheAgeFrames = 1U;
    return settings;
}

class BPSNextSandbox final {
public:
    int run() {
        std::cout << "================================================\n";
        std::cout << "              BPSNEXT SANDBOX\n";
        std::cout << "        Interactive Stage 10 Grain Test\n";
        std::cout << "================================================\n";

        if (!makeBoxGeometry(cubeGeometry_, 1.0f, 1.0f, 1.0f) ||
            !makeBoxGeometry(floorGeometry_, 8.0f, 1.0f, 8.0f)) {
            std::cerr << "[BPSNextSandbox] Convex geometry creation failed.\n";
            return 1;
        }

        if (!window_.create("BPSNext Sandbox - Stage 10", 1440, 900, true)) {
            std::cerr << "[BPSNextSandbox] Window creation failed.\n";
            return 1;
        }
        if (!renderer_.create(window_.nativeHandle())) {
            std::cerr << "[BPSNextSandbox] Renderer creation failed.\n";
            window_.destroy();
            return 1;
        }

        cubeMesh_ = renderer_.createMesh(Mesh3D::makeCube());
        if (cubeMesh_ == 0U) {
            std::cerr << "[BPSNextSandbox] Cube mesh upload failed.\n";
            shutdown();
            return 1;
        }

        resetScene();
        updateCamera();

        std::cout << "[Controls] Left click: punch picked grain | "
                     "Space: pause/resume | R: reset | "
                     "Right mouse drag: orbit | Wheel: zoom | Esc: quit\n";
        std::cout << "[Physics] 39 dynamic convex test grains (temporary cube "
                     "geometry), 1 static support, BPSNext SimulationWorld.\n";
        std::cout << "[Isolation] No BPS Baseline, Jolt or legacy Engine game loop "
                     "is initialized by this executable.\n";

        const int result = runLoop();
        shutdown();
        return result;
    }

private:
    yw::platform::Window window_;
    Renderer3D renderer_;
    ParticleGeometry cubeGeometry_;
    ParticleGeometry floorGeometry_;
    SimulationWorld world_{makeSettings()};
    MeshHandle cubeMesh_ = 0U;

    Camera3D camera_{};
    Vec3 cameraTarget_{0.0f, 1.35f, 0.0f};
    float cameraYaw_ = 0.68f;
    float cameraPitch_ = 0.32f;
    float cameraDistance_ = 15.5f;
    float accumulator_ = 0.0f;
    float elapsedSeconds_ = 0.0f;
    std::uint64_t renderedFrames_ = 0U;
    bool running_ = true;
    bool paused_ = false;
    bool orbiting_ = false;
    std::uint64_t lastHitBodyId_ = 0U;

    const Material3D floorMaterial_{{0.25f, 0.28f, 0.31f}, 0.92f, 0.0f};
    const std::array<Vec3, 4> grainColors_{{
        {0.69f, 0.47f, 0.27f},
        {0.78f, 0.57f, 0.34f},
        {0.62f, 0.39f, 0.22f},
        {0.84f, 0.66f, 0.43f}
    }};

    void resetCamera() noexcept {
        cameraTarget_ = {0.0f, 1.35f, 0.0f};
        cameraYaw_ = 0.68f;
        cameraPitch_ = 0.32f;
        cameraDistance_ = 15.5f;
        updateCamera();
    }

    void updateCamera() noexcept {
        cameraPitch_ = std::clamp(cameraPitch_, -1.25f, 1.25f);
        cameraDistance_ = std::clamp(cameraDistance_, 7.0f, 32.0f);
        const float horizontal = std::cos(cameraPitch_) * cameraDistance_;
        camera_.position = cameraTarget_ + Vec3{
            std::sin(cameraYaw_) * horizontal,
            std::sin(cameraPitch_) * cameraDistance_,
            std::cos(cameraYaw_) * horizontal
        };
        camera_.target = cameraTarget_;
        camera_.up = {0.0f, 1.0f, 0.0f};
        camera_.verticalFovRadians = 0.9599311f;
        camera_.nearPlane = 0.05f;
        camera_.farPlane = 250.0f;
        int width = 0;
        int height = 0;
        window_.getSize(width, height);
        if (width > 0 && height > 0) {
            camera_.aspectRatio = static_cast<float>(width) /
                static_cast<float>(height);
        }
    }

    void punchAtScreen(float mouseX, float mouseY) {
        int width = 0;
        int height = 0;
        window_.getSize(width, height);
        if (width <= 0 || height <= 0 ||
            !std::isfinite(mouseX) || !std::isfinite(mouseY)) {
            return;
        }

        const float ndcX = 2.0f * mouseX / static_cast<float>(width) - 1.0f;
        const float ndcY = 1.0f - 2.0f * mouseY / static_cast<float>(height);
        const Vec3 forward = (camera_.target - camera_.position).normalized();
        const Vec3 right = cross(forward, camera_.up).normalized();
        const Vec3 screenUp = cross(right, forward).normalized();
        const float halfHeight = std::tan(camera_.verticalFovRadians * 0.5f);
        const Vec3 rayDirection = (
            forward + right * (ndcX * camera_.aspectRatio * halfHeight) +
            screenUp * (ndcY * halfHeight)).normalized();
        if (rayDirection.lengthSquared() <= 0.9f) return;

        // Transform the cursor ray into each grain's local frame and test its
        // geometry-derived oriented bounds. Physics response still uses the
        // normal BPSNext impulse/contact pipeline.
        float closestDistance = std::numeric_limits<float>::max();
        std::uint64_t closestBodyId = 0U;
        Vec3 impactPoint{};
        for (std::size_t i = 0U; i < world_.bodyCount(); ++i) {
            const auto* body = world_.bodyAt(i);
            if (body == nullptr || body->isStatic) continue;

            if (body->geometry == nullptr ||
                body->geometry->vertices().empty()) {
                continue;
            }
            const float scale = body->motion.massProperties.uniformScale;
            if (!std::isfinite(scale) || scale <= 0.0f) continue;

            const Vec3 localOrigin = inverseRotateVector(
                camera_.position - body->motion.position,
                body->motion.orientation);
            const Vec3 localDirection = inverseRotateVector(
                rayDirection, body->motion.orientation);
            const auto& vertices = body->geometry->vertices();
            Vec3 boundsMin = vertices.front() * scale;
            Vec3 boundsMax = boundsMin;
            for (const Vec3& vertex : vertices) {
                const Vec3 scaled = vertex * scale;
                boundsMin.x = std::min(boundsMin.x, scaled.x);
                boundsMin.y = std::min(boundsMin.y, scaled.y);
                boundsMin.z = std::min(boundsMin.z, scaled.z);
                boundsMax.x = std::max(boundsMax.x, scaled.x);
                boundsMax.y = std::max(boundsMax.y, scaled.y);
                boundsMax.z = std::max(boundsMax.z, scaled.z);
            }

            float nearDistance = 0.0f;
            float farDistance = closestDistance;
            bool intersectsBounds = true;
            for (int axis = 0; axis < 3; ++axis) {
                const auto component = [axis](const Vec3& value) {
                    return axis == 0 ? value.x : (axis == 1 ? value.y : value.z);
                };
                const float origin = component(localOrigin);
                const float direction = component(localDirection);
                const float minimum = component(boundsMin);
                const float maximum = component(boundsMax);
                if (std::abs(direction) <= 1.0e-8f) {
                    if (origin < minimum || origin > maximum) {
                        intersectsBounds = false;
                        break;
                    }
                    continue;
                }

                float first = (minimum - origin) / direction;
                float second = (maximum - origin) / direction;
                if (first > second) std::swap(first, second);
                nearDistance = std::max(nearDistance, first);
                farDistance = std::min(farDistance, second);
                if (nearDistance > farDistance) {
                    intersectsBounds = false;
                    break;
                }
            }

            if (intersectsBounds && farDistance >= 0.0f &&
                nearDistance < closestDistance) {
                closestDistance = nearDistance;
                closestBodyId = body->id;
                impactPoint = camera_.position + rayDirection * nearDistance;
            }
        }

        if (closestBodyId == 0U) {
            std::cout << "[Punch] No grain under cursor.\n";
            return;
        }

        constexpr float kPunchImpulseNs = 5.0f;
        const Vec3 impulse = rayDirection * kPunchImpulseNs;
        if (!world_.applyImpulseAtPoint(
                closestBodyId, impulse, impactPoint)) {
            std::cout << "[Punch] Target rejected the impulse.\n";
            return;
        }

        lastHitBodyId_ = closestBodyId;
        std::cout << "[Punch] grain=" << closestBodyId
                  << " impulse=" << kPunchImpulseNs << " N*s"
                  << " point=(" << impactPoint.x << ','
                  << impactPoint.y << ',' << impactPoint.z << ")\n";
    }

    void resetScene() {
        world_.clear();
        accumulator_ = 0.0f;
        paused_ = false;
        lastHitBodyId_ = 0U;

        if (!world_.addStaticBody(
                1U, floorGeometry_, {0.0f, -0.5f, 0.0f}, 64.0f,
                {}, 0.0f, 0.8f, 0.6f)) {
            std::cerr << "[BPSNextSandbox] Static support creation failed.\n";
            running_ = false;
            return;
        }

        std::uint64_t id = 10U;
        const auto addLayer = [&](int halfCount, float y, float spacing) {
            for (int x = -halfCount; x <= halfCount; ++x) {
                for (int z = -halfCount; z <= halfCount; ++z) {
                    // Keep the initial lattice exactly touching. Small random
                    // offsets produced artificial penetrations and lateral kicks.
                    const Vec3 position{
                        static_cast<float>(x) * spacing,
                        y,
                        static_cast<float>(z) * spacing
                    };
                    if (!world_.addDynamicBody(
                            id++, cubeGeometry_, position, 1.0f, 1.0f,
                            {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
                        std::cerr << "[BPSNextSandbox] Grain creation failed.\n";
                        running_ = false;
                        return;
                    }
                }
            }
        };

        // Stable 25 + 13 + 1 scene: each upper grain has a direct support.
        addLayer(2, 0.50f, 1.0f);
        addLayer(1, 1.50f, 1.0f);
        constexpr std::array<Vec3, 4> sideSupports{{
            {2.0f,1.50f,0.0f}, {-2.0f,1.50f,0.0f},
            {0.0f,1.50f,2.0f}, {0.0f,1.50f,-2.0f}
        }};
        for (const Vec3& position : sideSupports) {
            if (!world_.addDynamicBody(
                    id++, cubeGeometry_, position, 1.0f, 1.0f,
                    {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
                std::cerr << "[BPSNextSandbox] Upper support creation failed.\n";
                running_ = false;
                return;
            }
        }
        if (!world_.addDynamicBody(
                id++, cubeGeometry_, {0.0f, 2.50f, 0.0f}, 1.0f, 1.0f,
                {}, {}, {}, 0.0f, 0.8f, 0.6f)) {
            std::cerr << "[BPSNextSandbox] Top grain creation failed.\n";
            running_ = false;
            return;
        }

        std::cout << "[Scene] Reset complete: bodies=" << world_.bodyCount()
                  << " (39 dynamic + 1 static).\n";
    }

    void handleEvents() {
        yw::platform::WindowEvent event;
        while (window_.pollEvent(event)) {
            if (event.type == yw::platform::EventType::Quit) {
                running_ = false;
                continue;
            }

            if (event.type == yw::platform::EventType::KeyDown &&
                !event.repeat) {
                if (event.key == yw::platform::KeyCode::Escape) {
                    running_ = false;
                } else if (event.key == yw::platform::KeyCode::Space) {
                    paused_ = !paused_;
                    accumulator_ = 0.0f;
                    std::cout << (paused_ ? "[Simulation] Paused.\n"
                                          : "[Simulation] Resumed.\n");
                } else if (event.key == yw::platform::KeyCode::R) {
                    resetScene();
                    std::cout << "[Simulation] Scene reset.\n";
                }
            }

            if (event.type == yw::platform::EventType::MouseButtonDown &&
                event.leftMouseButton) {
                punchAtScreen(event.mouseX, event.mouseY);
            } else if (event.type == yw::platform::EventType::MouseButtonDown &&
                       event.rightMouseButton) {
                orbiting_ = true;
                window_.setRelativeMouseMode(true);
            } else if (event.type == yw::platform::EventType::MouseButtonUp &&
                       event.rightMouseButton) {
                orbiting_ = false;
                window_.setRelativeMouseMode(false);
            } else if (event.type == yw::platform::EventType::FocusLost) {
                orbiting_ = false;
                window_.setRelativeMouseMode(false);
            } else if (event.type == yw::platform::EventType::MouseMotion &&
                       orbiting_) {
                cameraYaw_ -= event.mouseDeltaX * 0.004f;
                cameraPitch_ += event.mouseDeltaY * 0.004f;
                updateCamera();
            } else if (event.type == yw::platform::EventType::MouseWheel) {
                cameraDistance_ *= std::pow(0.88f, event.wheelY);
                updateCamera();
            }
        }
    }

    void update(float deltaTime) {
        elapsedSeconds_ += deltaTime;
        if (paused_) return;

        accumulator_ = std::min(accumulator_ + deltaTime, kFixedStep * 12.0f);
        std::uint32_t substeps = 0U;
        while (accumulator_ >= kFixedStep && substeps < 12U) {
            const auto result = world_.step(kFixedStep);
            if (!result.valid) {
                paused_ = true;
                std::cerr << "[Simulation] BPSNext step rejected at frame "
                          << world_.frameIndex() << ". Simulation paused.\n";
                break;
            }
            accumulator_ -= kFixedStep;
            ++substeps;
        }

        if (renderedFrames_ != 0U && renderedFrames_ % 240U == 0U) {
            const auto* body = world_.findBody(10U);
            if (body != nullptr) {
                std::cout << "[Diagnostics] frame=" << world_.frameIndex()
                          << " firstGrainY=" << body->motion.position.y
                          << " cachedPairs=" << world_.cachedContactPairCount()
                          << '\n';
            }
        }
    }

    void render() {
        renderer_.beginFrame({16, 21, 30, 255});
        renderer_.setCamera(camera_);
        renderer_.drawSky(elapsedSeconds_, Vec3{0.12f, 0.22f, -0.968f});

        Transform3D floorTransform;
        floorTransform.position = {0.0f, -0.5f, 0.0f};
        floorTransform.scale = {8.0f, 1.0f, 8.0f};
        renderer_.drawMesh(cubeMesh_, floorTransform, floorMaterial_);

        for (std::size_t i = 0; i < world_.bodyCount(); ++i) {
            const auto* body = world_.bodyAt(i);
            if (body == nullptr || body->isStatic) continue;

            Transform3D transform;
            transform.position = body->motion.position;
            transform.rotation = quaternionToEuler(body->motion.orientation);
            transform.scale = {1.0f, 1.0f, 1.0f};

            Material3D material;
            material.baseColor = body->id == lastHitBodyId_
                ? Vec3{1.0f, 0.82f, 0.18f}
                : grainColors_[static_cast<std::size_t>(
                    (body->id / 7U) % grainColors_.size())];
            material.roughness = 0.88f;
            material.metallic = 0.0f;
            renderer_.drawMesh(cubeMesh_, transform, material);
        }

        renderer_.endFrame();
        ++renderedFrames_;
    }

    int runLoop() {
        running_ = true;
        auto previous = Clock::now();
        while (running_) {
            const auto frameStart = Clock::now();
            const float deltaTime = std::clamp(
                std::chrono::duration<float>(frameStart - previous).count(),
                0.0f, 0.1f);
            previous = frameStart;

            handleEvents();
            if (!running_) break;
            update(deltaTime);
            updateCamera();
            render();

            const auto work = Clock::now() - frameStart;
            const auto frameBudget = std::chrono::duration<double>(1.0 / 60.0);
            if (!renderer_.isVSyncEnabled() && work < frameBudget) {
                std::this_thread::sleep_for(frameBudget - work);
            }
        }
        return 0;
    }

    void shutdown() noexcept {
        if (cubeMesh_ != 0U) {
            renderer_.destroyMesh(cubeMesh_);
            cubeMesh_ = 0U;
        }
        renderer_.destroy();
        window_.destroy();
    }
};

} // namespace

int main() {
    BPSNextSandbox sandbox;
    return sandbox.run();
}
