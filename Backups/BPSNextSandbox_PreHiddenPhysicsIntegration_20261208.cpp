#include "Platform/Window.hpp"

#include "YourWorld/Math/Vec3.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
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
#include <unordered_map>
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
using yw::physics::bpsnext::BPSGrainPopulation;
using yw::physics::bpsnext::BPSGrainPopulationGenerator;
using yw::physics::bpsnext::BPSGrainPopulationSettings;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::SimulationWorld;
using yw::physics::bpsnext::SimulationWorldSettings;
using yw::physics::bpsnext::Triangle;

using Clock = std::chrono::steady_clock;

constexpr float kFixedStep = 1.0f / 120.0f;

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

Mesh3D makeRenderMesh(const ParticleGeometry& geometry) {
    Mesh3D mesh;
    const auto& vertices = geometry.vertices();
    const auto& triangles = geometry.triangles();
    if (!geometry.valid() || vertices.size() < 4U || triangles.size() < 4U)
        return mesh;

    // Duplicate the three vertices of every face so flat-shaded facets remain
    // visible instead of being averaged into a smooth sphere.
    mesh.vertices.reserve(triangles.size() * 3U);
    mesh.indices.reserve(triangles.size() * 3U);
    for (const Triangle& triangle : triangles) {
        if (triangle.a >= vertices.size() ||
            triangle.b >= vertices.size() ||
            triangle.c >= vertices.size()) {
            return {};
        }

        const Vec3& a = vertices[triangle.a];
        const Vec3& b = vertices[triangle.b];
        const Vec3& c = vertices[triangle.c];
        const Vec3 normal = cross(b - a, c - a).normalized();
        if (normal.lengthSquared() <= 1.0e-12f) return {};

        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back({a, normal, {}});
        mesh.vertices.push_back({b, normal, {}});
        mesh.vertices.push_back({c, normal, {}});
        mesh.indices.push_back(base);
        mesh.indices.push_back(base + 1U);
        mesh.indices.push_back(base + 2U);
    }
    return mesh;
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
    settings.broadPhase.cellSize = 0.65f;
    settings.solver.velocityIterations = 32U;
    settings.solver.baumgarteFactor = 0.14f;
    settings.solver.penetrationSlopMeters = 0.004f;
    settings.solver.maximumBiasSpeed = 1.5f;
    settings.solver.enableFriction = true;
    settings.granularContact.enableRollingResistance = true;
    settings.granularContact.enableTorsionalResistance = true;
    settings.granularContact.rollingResistanceCoefficient = 0.08f;
    settings.granularContact.torsionalResistanceCoefficient = 0.025f;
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

        if (!makeBoxGeometry(floorGeometry_, 8.0f, 1.0f, 8.0f)) {
            std::cerr << "[BPSNextSandbox] Floor geometry creation failed.\n";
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

        floorMesh_ = renderer_.createMesh(Mesh3D::makeCube());
        if (floorMesh_ == 0U) {
            std::cerr << "[BPSNextSandbox] Floor mesh upload failed.\n";
            shutdown();
            return 1;
        }
        if (!createPopulation()) {
            shutdown();
            return 1;
        }

        resetScene();
        updateCamera();

        std::cout << "[Controls] Left click: punch picked grain | "
                     "Space: pause/resume | R: reset | "
                     "Right mouse drag: orbit | Wheel: zoom | Esc: quit\n";
        std::cout << "[Physics] " << population_.grains.size()
                  << " variable-size faceted convex grains, 1 static support, "
                     "BPSNext SimulationWorld.\n";
        std::cout << "[Rendering] Per-grain convex geometry uploaded to Vulkan "
                     "with flat face normals.\n";
        std::cout << "[Isolation] No BPS Baseline, Jolt or legacy Engine game loop "
                     "is initialized by this executable.\n";

        const int result = runLoop();
        shutdown();
        return result;
    }

private:
    yw::platform::Window window_;
    Renderer3D renderer_;
    ParticleGeometry floorGeometry_;
    BPSGrainPopulation population_{};
    SimulationWorld world_{makeSettings()};
    MeshHandle floorMesh_ = 0U;
    std::unordered_map<std::uint64_t, MeshHandle> grainMeshes_;

    Camera3D camera_{};
    Vec3 cameraTarget_{0.0f, 1.65f, 0.0f};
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

    bool createPopulation() {
        BPSGrainPopulationSettings settings;
        settings.firstParticleId = 10U;
        settings.randomSeed = 2466687835447400ULL;
        settings.particleCount = 72U;
        settings.placementAttemptsPerParticle = 512U;
        settings.materialDensityKgPerM3 = 2650.0f;
        settings.meanEquivalentDiameterMeters = 0.32f;
        settings.diameterCoefficientOfVariation = 0.18f;
        settings.minimumDiameterMeters = 0.24f;
        settings.maximumDiameterMeters = 0.42f;
        settings.boxShapeWeight = 0.0f;
        settings.icosahedronShapeWeight = 0.0f;
        settings.facetedPebbleShapeWeight = 1.0f;
        settings.regionCenter = {0.0f, 3.2f, 0.0f};
        settings.regionHalfExtents = {1.8f, 1.65f, 1.8f};
        settings.minimumSurfaceGapMeters = 0.004f;

        BPSGrainPopulationGenerator generator;
        population_ = generator.generate(settings);
        if (!population_.valid ||
            population_.grains.size() != settings.particleCount) {
            std::cerr << "[BPSNextSandbox] Grain population generation failed. "
                      << "Error=" << static_cast<int>(population_.error)
                      << " index=" << population_.failedParticleIndex << '\n';
            return false;
        }

        grainMeshes_.reserve(population_.grains.size());
        for (const auto& grain : population_.grains) {
            const Mesh3D mesh = makeRenderMesh(grain.geometry);
            if (!mesh.isValid()) {
                std::cerr << "[BPSNextSandbox] Render mesh conversion failed for grain "
                          << grain.id << ".\n";
                return false;
            }
            const MeshHandle handle = renderer_.createMesh(mesh);
            if (handle == 0U) {
                std::cerr << "[BPSNextSandbox] Vulkan mesh upload failed for grain "
                          << grain.id << ".\n";
                return false;
            }
            grainMeshes_.emplace(grain.id, handle);
        }

        std::cout << "[Population] count=" << population_.stats.particleCount
                  << " massKg=" << population_.stats.totalMassKg
                  << " volumeM3=" << population_.stats.totalSolidVolumeM3
                  << " meanDiameterM="
                  << population_.stats.meanEquivalentDiameterMeters << '\n';
        return true;
    }

    void resetCamera() noexcept {
        cameraTarget_ = {0.0f, 1.65f, 0.0f};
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
                {}, 0.0f, 0.82f, 0.68f)) {
            std::cerr << "[BPSNextSandbox] Static support creation failed.\n";
            running_ = false;
            return;
        }

        for (const auto& grain : population_.grains) {
            const auto massProperties = grain.geometry.makeMassProperties(
                grain.state.massKg, grain.state.solidVolumeM3);
            if (!massProperties.valid) {
                std::cerr << "[BPSNextSandbox] Invalid mass properties for grain "
                          << grain.id << ".\n";
                running_ = false;
                return;
            }

            // BPSParticleState stores world-space angular momentum. Convert it
            // through the local full inertia tensor to the solver's world-space
            // angular velocity without discarding the generated spin state.
            const Vec3 localAngularMomentum = inverseRotateVector(
                grain.state.angularMomentum, grain.state.orientation);
            const Vec3 localAngularVelocity =
                massProperties.inverseInertiaMultiply(localAngularMomentum);
            const Vec3 angularVelocity = rotateVector(
                localAngularVelocity, grain.state.orientation);

            if (!world_.addDynamicBody(
                    grain.id, grain.geometry, grain.state.position,
                    grain.state.massKg, grain.state.solidVolumeM3,
                    grain.state.orientation, grain.state.linearVelocity,
                    angularVelocity, 0.0f, 0.82f, 0.68f)) {
                std::cerr << "[BPSNextSandbox] Grain insertion failed for ID "
                          << grain.id << ".\n";
                running_ = false;
                return;
            }
        }

        std::cout << "[Scene] Reset complete: bodies=" << world_.bodyCount()
                  << " (" << population_.grains.size()
                  << " generated convex grains + 1 static support).\n";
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
        renderer_.drawMesh(floorMesh_, floorTransform, floorMaterial_);

        for (std::size_t i = 0; i < world_.bodyCount(); ++i) {
            const auto* body = world_.bodyAt(i);
            if (body == nullptr || body->isStatic) continue;

            const auto meshIt = grainMeshes_.find(body->id);
            if (meshIt == grainMeshes_.end()) continue;

            Transform3D transform;
            transform.position = body->motion.position;
            transform.rotation = quaternionToEuler(body->motion.orientation);
            const float scale = body->motion.massProperties.uniformScale;
            transform.scale = {scale, scale, scale};

            Material3D material;
            material.baseColor = body->id == lastHitBodyId_
                ? Vec3{1.0f, 0.82f, 0.18f}
                : grainColors_[static_cast<std::size_t>(
                    (body->id / 7U) % grainColors_.size())];
            material.roughness = 0.88f;
            material.metallic = 0.0f;
            renderer_.drawMesh(meshIt->second, transform, material);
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
        for (const auto& [id, handle] : grainMeshes_) {
            (void)id;
            renderer_.destroyMesh(handle);
        }
        grainMeshes_.clear();
        if (floorMesh_ != 0U) {
            renderer_.destroyMesh(floorMesh_);
            floorMesh_ = 0U;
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
