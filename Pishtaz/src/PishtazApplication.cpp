#include "PishtazApplication.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace pishtaz {
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kMaximumForwardSpeed = 34.0f;
constexpr float kMaximumReverseSpeed = 8.0f;
constexpr float kVehicleMass = 1250.0f;
constexpr float kWheelBase = 2.75f;
constexpr float kMaximumSteeringAngle = 0.52f;
constexpr float kFixedPhysicsStep = 1.0f / 60.0f;
constexpr float kMaximumFrameDelta = 0.05f;

yw::renderer::Material3D material(
    yw::Vec3 color, float roughness = 0.78f, float metallic = 0.0f) {
    yw::renderer::Material3D result;
    result.baseColor = color;
    result.roughness = roughness;
    result.metallic = metallic;
    return result;
}

yw::Vec3 rotateLocal(yw::Vec3 value, float yaw) noexcept {
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);
    return {value.x * c + value.z * s, value.y, -value.x * s + value.z * c};
}

yw::renderer::Mesh3D makeWheelMesh(int segments = 28) {
    using yw::renderer::Mesh3D;
    using yw::renderer::MeshVertex3D;
    Mesh3D mesh;
    segments = std::clamp(segments, 12, 64);
    mesh.vertices.reserve(static_cast<std::size_t>((segments + 1) * 4 + 2));
    mesh.indices.reserve(static_cast<std::size_t>(segments * 12));

    // The wheel axle is local X. The tyre remains a separate, rotatable mesh.
    for (int i = 0; i <= segments; ++i) {
        const float angle = 2.0f * kPi * static_cast<float>(i) /
            static_cast<float>(segments);
        const float y = 0.5f * std::cos(angle);
        const float z = 0.5f * std::sin(angle);
        const yw::Vec3 normal{0.0f, std::cos(angle), std::sin(angle)};
        mesh.vertices.push_back({{-0.5f, y, z}, normal, {
            static_cast<float>(i) / static_cast<float>(segments), 0.0f}});
        mesh.vertices.push_back({{0.5f, y, z}, normal, {
            static_cast<float>(i) / static_cast<float>(segments), 1.0f}});
    }

    for (int i = 0; i < segments; ++i) {
        const std::uint32_t left = static_cast<std::uint32_t>(i * 2);
        const std::uint32_t right = left + 1U;
        const std::uint32_t nextLeft = left + 2U;
        const std::uint32_t nextRight = left + 3U;
        mesh.indices.insert(mesh.indices.end(), {
            left, right, nextRight, left, nextRight, nextLeft
        });
    }

    const std::uint32_t leftCenter = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({{-0.5f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {0.5f, 0.5f}});
    const std::uint32_t rightCenter = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({{0.5f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.5f, 0.5f}});
    const std::uint32_t leftRing = static_cast<std::uint32_t>(mesh.vertices.size());

    for (int i = 0; i < segments; ++i) {
        const float angle = 2.0f * kPi * static_cast<float>(i) /
            static_cast<float>(segments);
        const float y = 0.5f * std::cos(angle);
        const float z = 0.5f * std::sin(angle);
        mesh.vertices.push_back({{-0.5f, y, z}, {-1.0f, 0.0f, 0.0f}, {0.5f + y, 0.5f + z}});
        mesh.vertices.push_back({{0.5f, y, z}, {1.0f, 0.0f, 0.0f}, {0.5f + y, 0.5f + z}});
    }

    for (int i = 0; i < segments; ++i) {
        const std::uint32_t current = leftRing + static_cast<std::uint32_t>(i * 2);
        const std::uint32_t next = leftRing + static_cast<std::uint32_t>(((i + 1) % segments) * 2);
        mesh.indices.insert(mesh.indices.end(), {
            leftCenter, next, current,
            rightCenter, current + 1U, next + 1U
        });
    }
    return mesh;
}

yw::renderer::Mesh3D makeArrowMesh() {
    using yw::renderer::Mesh3D;
    using yw::renderer::MeshVertex3D;
    Mesh3D mesh;
    const std::array<yw::Vec3, 7> points{{
        {0.0f, 0.50f, 0.0f},
        {-0.42f, 0.12f, 0.0f},
        {-0.20f, 0.12f, 0.0f},
        {-0.20f, -0.48f, 0.0f},
        {0.20f, -0.48f, 0.0f},
        {0.20f, 0.12f, 0.0f},
        {0.42f, 0.12f, 0.0f}
    }};
    for (const yw::Vec3& point : points) {
        mesh.vertices.push_back({point, {0.0f, 0.0f, 1.0f}, {point.x + 0.5f, point.y + 0.5f}});
    }
    mesh.indices = {
        0, 1, 2,
        0, 2, 5,
        0, 5, 6,
        2, 3, 4,
        2, 4, 5
    };
    return mesh;
}
} // namespace

PishtazApplication::~PishtazApplication() = default;

bool PishtazApplication::onStart(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();

    cubeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeCube());
    planeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makePlane());
    sphereMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeUvSphere(20, 12));
    wheelMesh_ = renderer.createMesh(makeWheelMesh());
    arrowMesh_ = renderer.createMesh(makeArrowMesh());
    if (cubeMesh_ == 0 || planeMesh_ == 0 || sphereMesh_ == 0 ||
        wheelMesh_ == 0 || arrowMesh_ == 0) {
        return false;
    }

    carParts_ = {
        // Chassis is the dynamic rigid body; these are its separate visual components.
        {{0.0f, 0.0f, 0.0f}, {1.95f, 0.62f, 3.85f},
            material({0.78f, 0.055f, 0.035f}, 0.30f, 0.28f)},
        {{0.0f, 0.50f, -0.22f}, {1.48f, 0.78f, 1.92f},
            material({0.035f, 0.20f, 0.30f}, 0.22f, 0.48f)},
        {{0.0f, 0.36f, 1.18f}, {1.72f, 0.34f, 1.12f},
            material({0.86f, 0.075f, 0.045f}, 0.28f, 0.24f)},
        {{0.0f, -0.20f, 1.96f}, {1.92f, 0.22f, 0.24f},
            material({0.10f, 0.11f, 0.12f})},
        {{0.0f, -0.20f, -1.96f}, {1.92f, 0.22f, 0.24f},
            material({0.10f, 0.11f, 0.12f})}
    };

    roadMarkings_.clear();
    barriers_.clear();
    for (int i = 0; i < 38; ++i) {
        yw::Transform3D dash;
        dash.position = {0.0f, 0.018f, -16.0f + static_cast<float>(i) * 11.0f};
        dash.scale = {0.18f, 0.025f, 5.0f};
        roadMarkings_.push_back(dash);

        for (const float side : {-1.0f, 1.0f}) {
            yw::Transform3D barrier;
            barrier.position = {side * 7.0f, 0.55f,
                -16.0f + static_cast<float>(i) * 11.0f};
            barrier.scale = {0.48f, 1.1f, 8.0f};
            barriers_.push_back(barrier);
        }
    }

    if (!createPhysicsScene()) {
        physics_.shutdown();
        return false;
    }

    resetCar();
    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);
    updateCamera(width, height);
    context.setWindowTitle("Pishtaz | Drive");
    return true;
}

bool PishtazApplication::createPhysicsScene() noexcept {
    if (!physics_.initialize(256, 2)) return false;

    // One static ground collider supports the road and the surrounding terrain.
    yw::Transform3D groundTransform;
    groundTransform.position = {0.0f, -0.5f, 180.0f};
    auto& ground = physicsWorld_.createObject(
        "Ground Collider", cubeMesh_, groundTransform,
        material({0.12f, 0.27f, 0.13f}, 1.0f));
    ground.collider = yw::Collider3D::makeBox({80.0f, 0.5f, 245.0f});
    ground.body.isStatic = true;
    ground.body.friction = 0.95f;
    if (!physics_.createBody(ground)) return false;

    // Every visible roadside barrier now has a matching static Jolt box collider.
    const auto barrierMaterial = material({0.76f, 0.16f, 0.08f}, 0.78f);
    for (std::size_t i = 0; i < barriers_.size(); ++i) {
        yw::Transform3D colliderTransform = barriers_[i];
        // Collider3D extents are already expressed in world units; do not
        // multiply them by the visual mesh's full-size scale a second time.
        colliderTransform.scale = {1.0f, 1.0f, 1.0f};
        auto& barrier = physicsWorld_.createObject(
            "Road Barrier " + std::to_string(i), cubeMesh_, colliderTransform, barrierMaterial);
        barrier.collider = yw::Collider3D::makeBox({0.24f, 0.55f, 4.0f});
        barrier.body.isStatic = true;
        barrier.body.friction = 0.82f;
        barrier.body.restitution = 0.04f;
        if (!physics_.createBody(barrier)) return false;
    }

    yw::Transform3D chassisTransform;
    chassisTransform.position = {0.0f, 0.66f, 0.0f};
    auto& chassis = physicsWorld_.createObject(
        "Pishtaz Vehicle Chassis", cubeMesh_, chassisTransform,
        material({0.78f, 0.055f, 0.035f}, 0.30f, 0.28f));
    chassis.collider = yw::Collider3D::makeBox({0.975f, 0.34f, 1.925f});
    chassis.body.mass = kVehicleMass;
    chassis.body.friction = 0.78f;
    chassis.body.restitution = 0.025f;
    chassis.body.gravityFactor = 1.0f;
    chassis.body.linearDamping = 0.035f;
    chassis.body.angularDamping = 0.18f;
    chassis.body.continuousCollisionDetection = true;
    chassis.body.allowSleep = false;
    carBodyId_ = chassis.id;
    if (!physics_.createBody(chassis)) return false;

    return physics_.bodyCount() == barriers_.size() + 2U;
}

void PishtazApplication::resetCar() noexcept {
    carPosition_ = {0.0f, 0.66f, 0.0f};
    carYaw_ = 0.0f;
    speedMetersPerSecond_ = 0.0f;
    steering_ = 0.0f;
    throttle_ = 0.0f;
    brake_ = 0.0f;
    wheelRotation_ = 0.0f;
    physicsAccumulator_ = 0.0f;
    handbrake_ = false;

    if (carBodyId_ != 0 && physics_.isInitialized()) {
        (void)physics_.setPositionAndRotation(carBodyId_, carPosition_, {}, true);
        (void)physics_.setLinearVelocity(carBodyId_, {});
        (void)physics_.setAngularVelocity(carBodyId_, {});
        if (yw::GameObject3D* chassis = physicsWorld_.find(carBodyId_)) {
            chassis->transform.position = carPosition_;
            chassis->transform.rotation = {};
            chassis->body.linearVelocity = {};
            chassis->body.angularVelocity = {};
        }
    }
}

void PishtazApplication::onEvent(
    const yw::InputEvent& event, yw::ApplicationContext& context) {
    (void)context;
    if (event.type == yw::InputEventType::FocusLost) {
        throttle_ = 0.0f;
        brake_ = 0.0f;
        steering_ = 0.0f;
        handbrake_ = false;
        activeTouches_.clear();
        leftTouchPressed_ = rightTouchPressed_ = false;
        gasTouchPressed_ = brakeTouchPressed_ = false;
        return;
    }

    if (event.type == yw::InputEventType::TouchDown ||
        event.type == yw::InputEventType::TouchMotion ||
        event.type == yw::InputEventType::TouchUp) {
        if (event.type == yw::InputEventType::TouchUp) {
            activeTouches_.erase(event.fingerId);
        } else {
            activeTouches_[event.fingerId] = {event.touchX, event.touchY};
        }
        updateTouchControls();
        return;
    }

    if (event.type != yw::InputEventType::KeyDown &&
        event.type != yw::InputEventType::KeyUp) {
        return;
    }

    const bool pressed = event.type == yw::InputEventType::KeyDown;
    switch (event.key) {
    case yw::KeyCode::W:
        throttle_ = pressed ? 1.0f : (throttle_ > 0.0f ? 0.0f : throttle_);
        break;
    case yw::KeyCode::S:
        if (pressed) {
            if (std::abs(speedMetersPerSecond_) < 0.6f) {
                throttle_ = -0.65f;
                brake_ = 0.0f;
            } else {
                brake_ = 1.0f;
                throttle_ = 0.0f;
            }
        } else {
            throttle_ = throttle_ < 0.0f ? 0.0f : throttle_;
            brake_ = 0.0f;
        }
        break;
    case yw::KeyCode::A:
        steering_ = pressed ? -1.0f : (steering_ < 0.0f ? 0.0f : steering_);
        break;
    case yw::KeyCode::D:
        steering_ = pressed ? 1.0f : (steering_ > 0.0f ? 0.0f : steering_);
        break;
    case yw::KeyCode::Space:
        handbrake_ = pressed;
        break;
    case yw::KeyCode::R:
        if (pressed && !event.repeat) resetCar();
        break;
    default:
        break;
    }
}

void PishtazApplication::updateTouchControls() noexcept {
    leftTouchPressed_ = false;
    rightTouchPressed_ = false;
    gasTouchPressed_ = false;
    brakeTouchPressed_ = false;

    const auto inside = [](const TouchState& touch, float x, float y) {
        return std::abs(touch.x - x) <= 0.095f &&
            std::abs(touch.y - y) <= 0.16f;
    };

    for (const auto& [fingerId, touch] : activeTouches_) {
        (void)fingerId;
        leftTouchPressed_ = leftTouchPressed_ || inside(touch, 0.12f, 0.82f);
        rightTouchPressed_ = rightTouchPressed_ || inside(touch, 0.32f, 0.82f);
        brakeTouchPressed_ = brakeTouchPressed_ || inside(touch, 0.68f, 0.82f);
        gasTouchPressed_ = gasTouchPressed_ || inside(touch, 0.88f, 0.82f);
    }

    // SDL finger coordinates are normalized, so the controls scale with every phone resolution.
    const int left = leftTouchPressed_ ? 1 : 0;
    const int right = rightTouchPressed_ ? 1 : 0;
    steering_ = static_cast<float>(right - left);
    throttle_ = gasTouchPressed_ ? 1.0f : 0.0f;
    brake_ = brakeTouchPressed_ ? 1.0f : 0.0f;
}

void PishtazApplication::updateVehiclePhysics(float deltaTime) noexcept {
    if (carBodyId_ == 0 || !physics_.isInitialized()) return;
    yw::GameObject3D* chassis = physicsWorld_.find(carBodyId_);
    if (chassis == nullptr) return;

    const float yaw = chassis->transform.rotation.y;
    const yw::Vec3 forward{std::sin(yaw), 0.0f, std::cos(yaw)};
    const yw::Vec3 right{std::cos(yaw), 0.0f, -std::sin(yaw)};
    const yw::Vec3 velocity = chassis->body.linearVelocity;
    const yw::Vec3 horizontalVelocity{velocity.x, 0.0f, velocity.z};
    const float forwardSpeed = yw::dot(horizontalVelocity, forward);
    const float horizontalSpeed = horizontalVelocity.length();

    yw::Vec3 totalForce{};

    if (throttle_ > 0.0f) {
        const float engineFade = std::clamp(
            (kMaximumForwardSpeed - forwardSpeed) / 8.0f, 0.0f, 1.0f);
        totalForce += forward * (9500.0f * throttle_ * engineFade);
    } else if (throttle_ < 0.0f) {
        if (forwardSpeed > 0.65f) {
            totalForce -= forward * (13000.0f * std::min(1.0f, -throttle_));
        } else {
            const float reverseFade = std::clamp(
                (kMaximumReverseSpeed + forwardSpeed) / 4.0f, 0.0f, 1.0f);
            totalForce -= forward * (5200.0f * -throttle_ * reverseFade);
        }
    }

    float appliedBrake = brake_;
    if (handbrake_) appliedBrake = std::max(appliedBrake, 0.9f);
    if (appliedBrake > 0.0f && horizontalSpeed > 0.08f) {
        totalForce -= horizontalVelocity.normalized() * (13500.0f * appliedBrake);
    }

    // Aerodynamic drag and rolling resistance act against the horizontal velocity.
    if (horizontalSpeed > 0.02f) {
        totalForce -= horizontalVelocity * (0.42f * horizontalSpeed);
        totalForce -= horizontalVelocity.normalized() * 125.0f;
    }

    // Lateral tyre grip resists sideways sliding, with a lower limit while handbraking.
    const float lateralSpeed = yw::dot(horizontalVelocity, right);
    const float gripLimit = kVehicleMass * 9.81f * (handbrake_ ? 0.48f : 0.92f);
    const float lateralForce = std::clamp(
        -lateralSpeed * (kVehicleMass / 0.16f), -gripLimit, gripLimit);
    totalForce += right * lateralForce;
    (void)physics_.addForce(carBodyId_, totalForce);

    // Bicycle-model steering target, stabilized by the chassis yaw inertia.
    float targetYawRate = forwardSpeed / kWheelBase *
        std::tan(kMaximumSteeringAngle * steering_);
    targetYawRate = std::clamp(targetYawRate, -1.25f, 1.25f);
    if (horizontalSpeed < 0.7f) targetYawRate = 0.0f;
    const float yawInertia = (kVehicleMass / 12.0f) *
        (3.85f * 3.85f + 1.95f * 1.95f);
    const float yawError = targetYawRate - chassis->body.angularVelocity.y;
    const float steeringTorque = std::clamp(
        yawError * yawInertia / 0.20f, -14000.0f, 14000.0f);
    (void)physics_.addTorque(carBodyId_, {0.0f, steeringTorque, 0.0f});

    physics_.step(physicsWorld_, deltaTime, 1);

    chassis = physicsWorld_.find(carBodyId_);
    if (chassis == nullptr) return;
    carPosition_ = chassis->transform.position;
    carYaw_ = chassis->transform.rotation.y;
    const yw::Vec3 updatedForward{
        std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    speedMetersPerSecond_ = yw::dot(chassis->body.linearVelocity, updatedForward);
    wheelRotation_ = std::remainder(
        wheelRotation_ + speedMetersPerSecond_ * deltaTime / 0.34f, 2.0f * kPi);
}

void PishtazApplication::onUpdate(
    float deltaTime, yw::ApplicationContext& context) {
    const float dt = std::clamp(deltaTime, 0.0f, kMaximumFrameDelta);
    if (dt <= 0.0f) return;

    skyTime_ += dt;
    physicsAccumulator_ = std::min(physicsAccumulator_ + dt, 3.0f * kFixedPhysicsStep);
    int physicsSteps = 0;
    while (physicsAccumulator_ >= kFixedPhysicsStep && physicsSteps < 3) {
        updateVehiclePhysics(kFixedPhysicsStep);
        physicsAccumulator_ -= kFixedPhysicsStep;
        ++physicsSteps;
    }

    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);
    updateCamera(width, height);

    titleAccumulator_ += dt;
    if (titleAccumulator_ >= 0.25f) {
        titleAccumulator_ = 0.0f;
        const int kmh = static_cast<int>(
            std::round(std::abs(speedMetersPerSecond_) * 3.6f));
        context.setWindowTitle("Pishtaz | " + std::to_string(kmh) + " km/h");
    }
}

void PishtazApplication::updateCamera(
    int viewportWidth, int viewportHeight) noexcept {
    const yw::Vec3 forward{std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    camera_.position = carPosition_ - forward * 8.5f + yw::Vec3{0.0f, 4.1f, 0.0f};
    camera_.target = carPosition_ + forward * 2.0f + yw::Vec3{0.0f, 0.8f, 0.0f};
    camera_.up = {0.0f, 1.0f, 0.0f};

    const float aspect = (viewportWidth > 0 && viewportHeight > 0)
        ? static_cast<float>(viewportWidth) / static_cast<float>(viewportHeight)
        : (16.0f / 9.0f);
    camera_.aspectRatio = std::clamp(aspect, 1.0f, 2.7f);

    // Keep the horizontal field of view consistent on narrow and ultrawide phones.
    const float baseVerticalFov = 1.02f;
    const float baseAspect = 16.0f / 9.0f;
    const float adjustedVerticalFov = 2.0f * std::atan(
        std::tan(baseVerticalFov * 0.5f) * baseAspect / camera_.aspectRatio);
    camera_.verticalFovRadians = std::clamp(adjustedVerticalFov, 0.86f, 1.42f);
    camera_.nearPlane = 0.05f;
    camera_.farPlane = 600.0f;
}

yw::renderer::Camera3D PishtazApplication::getCamera() const {
    return camera_;
}

void PishtazApplication::drawPart(
    yw::renderer::Renderer3D& renderer,
    const Part& part,
    const yw::Vec3& position,
    float yaw) const noexcept {
    yw::Transform3D transform;
    transform.position = position + rotateLocal(part.offset, yaw);
    transform.rotation.y = yaw;
    transform.scale = part.scale;
    renderer.drawMesh(cubeMesh_, transform, part.material);
}

void PishtazApplication::drawTouchButton(
    yw::renderer::Renderer3D& renderer,
    float centerX, float centerY,
    float radiusX, float radiusY,
    float arrowRotation,
    const yw::Vec3& color,
    bool pressed) const noexcept {
    const yw::Vec3 forward = (camera_.target - camera_.position).normalized();
    const yw::Vec3 worldUp{0.0f, 1.0f, 0.0f};
    const yw::Vec3 right = yw::cross(forward, worldUp).normalized();
    const yw::Vec3 up = yw::cross(right, forward).normalized();

    const float distance = 3.1f;
    const float halfHeight = std::tan(camera_.verticalFovRadians * 0.5f) * distance;
    const float halfWidth = halfHeight * camera_.aspectRatio;
    const float ndcX = centerX * 2.0f - 1.0f;
    const float ndcY = 1.0f - centerY * 2.0f;
    const float buttonWidth = halfWidth * radiusX * 2.0f;
    const float buttonHeight = halfHeight * radiusY * 2.0f;
    const float cameraYaw = std::atan2(forward.x, forward.z);
    const float cameraPitch = -std::asin(std::clamp(forward.y, -1.0f, 1.0f));
    const yw::Vec3 center = camera_.position + forward * distance +
        right * (ndcX * halfWidth) + up * (ndcY * halfHeight);

    yw::Transform3D button;
    button.position = center;
    button.rotation = {cameraPitch, cameraYaw, 0.0f};
    button.scale = {buttonWidth, buttonHeight, 0.12f};
    const yw::Vec3 inactiveColor = color * 0.68f;
    renderer.drawMeshOverlay(
        sphereMesh_, button, material(pressed ? color : inactiveColor, 0.72f, 0.05f));

    yw::Transform3D arrow;
    arrow.position = center - forward * 0.075f;
    arrow.rotation = {cameraPitch, cameraYaw, arrowRotation};
    arrow.scale = {buttonWidth * 0.48f, buttonHeight * 0.56f, 0.035f};
    renderer.drawMeshOverlay(
        arrowMesh_, arrow, material({0.94f, 0.96f, 1.0f}, 0.48f, 0.0f));
}

void PishtazApplication::drawTouchControls(
    yw::renderer::Renderer3D& renderer) const noexcept {
#if defined(__ANDROID__)
    // All hit areas and visuals share normalized coordinates, independent of DPI/resolution.
    drawTouchButton(renderer, 0.12f, 0.82f, 0.095f, 0.16f,
        kPi * 0.5f, {0.12f, 0.35f, 0.66f}, leftTouchPressed_);
    drawTouchButton(renderer, 0.32f, 0.82f, 0.095f, 0.16f,
        -kPi * 0.5f, {0.12f, 0.35f, 0.66f}, rightTouchPressed_);
    drawTouchButton(renderer, 0.68f, 0.82f, 0.095f, 0.16f,
        kPi, {0.72f, 0.22f, 0.10f}, brakeTouchPressed_);
    drawTouchButton(renderer, 0.88f, 0.82f, 0.095f, 0.16f,
        0.0f, {0.12f, 0.55f, 0.26f}, gasTouchPressed_);
#else
    (void)renderer;
#endif
}

void PishtazApplication::onRender(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    renderer.drawSky(skyTime_, {0.22f, 0.72f, -0.65f});

    // Keep the existing prototype environment; visual polish is intentionally deferred.
    yw::Transform3D ground;
    ground.position = {0.0f, -0.055f, 165.0f};
    ground.scale = {120.0f, 1.0f, 390.0f};
    renderer.drawMesh(planeMesh_, ground, material({0.12f, 0.27f, 0.13f}, 1.0f));

    yw::Transform3D road;
    road.position = {0.0f, -0.02f, 165.0f};
    road.scale = {12.0f, 1.0f, 390.0f};
    renderer.drawMesh(planeMesh_, road, material({0.075f, 0.082f, 0.09f}, 0.96f));

    const auto white = material({0.90f, 0.89f, 0.79f}, 0.9f);
    for (const auto& marking : roadMarkings_) {
        renderer.drawMesh(cubeMesh_, marking, white);
    }

    const auto barrierColor = material({0.76f, 0.16f, 0.08f}, 0.78f);
    for (const auto& barrier : barriers_) {
        renderer.drawMesh(cubeMesh_, barrier, barrierColor);
    }

    for (const Part& part : carParts_) {
        drawPart(renderer, part, carPosition_, carYaw_);
    }

    // Four individual cylindrical tyres, with steering on the front axle and wheel spin.
    const auto tire = material({0.025f, 0.028f, 0.032f}, 0.98f);
    for (const float x : {-0.98f, 0.98f}) {
        for (const float z : {-1.25f, 1.25f}) {
            const bool frontWheel = z > 0.0f;
            yw::Transform3D wheel;
            wheel.position = carPosition_ + rotateLocal({x, -0.30f, z}, carYaw_);
            wheel.rotation = {
                wheelRotation_,
                carYaw_ + (frontWheel ? steering_ * kMaximumSteeringAngle : 0.0f),
                0.0f
            };
            wheel.scale = {0.34f, 0.66f, 0.66f};
            renderer.drawMesh(wheelMesh_, wheel, tire);
        }
    }

    drawTouchControls(renderer);
}

void PishtazApplication::onShutdown(yw::ApplicationContext& context) {
    physics_.shutdown();
    physicsWorld_.clear();

    auto& renderer = context.renderer();
    if (cubeMesh_ != 0) renderer.destroyMesh(cubeMesh_);
    if (planeMesh_ != 0) renderer.destroyMesh(planeMesh_);
    if (sphereMesh_ != 0) renderer.destroyMesh(sphereMesh_);
    if (wheelMesh_ != 0) renderer.destroyMesh(wheelMesh_);
    if (arrowMesh_ != 0) renderer.destroyMesh(arrowMesh_);
    cubeMesh_ = planeMesh_ = sphereMesh_ = wheelMesh_ = arrowMesh_ = 0;
    carBodyId_ = 0;
}

} // namespace pishtaz
