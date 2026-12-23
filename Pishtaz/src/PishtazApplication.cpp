#include "PishtazApplication.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace pishtaz {
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kMaximumForwardSpeed = 34.0f;
constexpr float kMaximumReverseSpeed = 8.0f;
constexpr float kAcceleration = 10.0f;
constexpr float kBrakeAcceleration = 17.0f;
constexpr float kReverseAcceleration = 5.0f;
constexpr float kRollingResistance = 0.65f;
constexpr float kMaximumDelta = 0.05f;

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
} // namespace

PishtazApplication::~PishtazApplication() = default;

bool PishtazApplication::onStart(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();

    cubeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeCube());
    planeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makePlane());
    sphereMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeUvSphere(16, 10));
    if (cubeMesh_ == 0 || planeMesh_ == 0 || sphereMesh_ == 0) {
        return false;
    }

    // Main body, cabin and a front hood. Wheels are separate sphere meshes.
    carParts_ = {
        {{0.0f, 0.62f, 0.0f}, {1.95f, 0.62f, 3.85f}, material({0.78f, 0.055f, 0.035f}, 0.30f, 0.28f)},
        {{0.0f, 1.12f, -0.22f}, {1.48f, 0.78f, 1.92f}, material({0.035f, 0.20f, 0.30f}, 0.22f, 0.48f)},
        {{0.0f, 0.98f, 1.18f}, {1.72f, 0.34f, 1.12f}, material({0.86f, 0.075f, 0.045f}, 0.28f, 0.24f)},
        {{0.0f, 0.42f, 1.96f}, {1.92f, 0.22f, 0.24f}, material({0.10f, 0.11f, 0.12f})},
        {{0.0f, 0.42f, -1.96f}, {1.92f, 0.22f, 0.24f}, material({0.10f, 0.11f, 0.12f})}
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
            barrier.position = {side * 7.0f, 0.55f, -16.0f + static_cast<float>(i) * 11.0f};
            barrier.scale = {0.48f, 1.1f, 8.0f};
            barriers_.push_back(barrier);
        }
    }

    resetCar();
    updateCamera();
    context.setWindowTitle("Pishtaz | First Drive Prototype");
    ready_ = true;
    return true;
}

void PishtazApplication::resetCar() noexcept {
    carPosition_ = {0.0f, 0.0f, 0.0f};
    carYaw_ = 0.0f;
    speedMetersPerSecond_ = 0.0f;
    steering_ = 0.0f;
    throttle_ = 0.0f;
    handbrake_ = false;
}

void PishtazApplication::onEvent(
    const yw::InputEvent& event, yw::ApplicationContext& context) {
    (void)context;
    if (event.type == yw::InputEventType::FocusLost) {
        throttle_ = 0.0f;
        steering_ = 0.0f;
        handbrake_ = false;
        activeTouches_.clear();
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
        throttle_ = pressed ? -1.0f : (throttle_ < 0.0f ? 0.0f : throttle_);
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
    throttle_ = 0.0f;
    steering_ = 0.0f;
    for (const auto& [fingerId, touch] : activeTouches_) {
        (void)fingerId;
        if (touch.x < 0.5f) {
            steering_ = touch.y >= 0.5f ? -1.0f : 1.0f;
        } else {
            throttle_ = touch.y >= 0.5f ? 1.0f : -1.0f;
        }
    }
}

void PishtazApplication::onUpdate(
    float deltaTime, yw::ApplicationContext& context) {
    const float dt = std::clamp(deltaTime, 0.0f, kMaximumDelta);
    if (dt <= 0.0f) return;

    skyTime_ += dt;

    if (throttle_ > 0.0f) {
        speedMetersPerSecond_ += kAcceleration * dt;
    } else if (throttle_ < 0.0f) {
        if (speedMetersPerSecond_ > 0.6f) {
            speedMetersPerSecond_ = std::max(
                0.0f, speedMetersPerSecond_ - kBrakeAcceleration * dt);
        } else {
            speedMetersPerSecond_ -= kReverseAcceleration * dt;
        }
    } else {
        const float resistance = handbrake_ ? 7.5f : kRollingResistance;
        const float reduction = resistance * dt;
        if (speedMetersPerSecond_ > 0.0f) {
            speedMetersPerSecond_ = std::max(0.0f, speedMetersPerSecond_ - reduction);
        } else {
            speedMetersPerSecond_ = std::min(0.0f, speedMetersPerSecond_ + reduction);
        }
    }

    speedMetersPerSecond_ = std::clamp(
        speedMetersPerSecond_, -kMaximumReverseSpeed, kMaximumForwardSpeed);

    const float speedFactor = std::clamp(std::abs(speedMetersPerSecond_) / 7.0f, 0.0f, 1.0f);
    const float reverseSign = speedMetersPerSecond_ >= 0.0f ? 1.0f : -1.0f;
    const float turnRate = 1.25f * (0.18f + 0.82f * speedFactor);
    carYaw_ += steering_ * turnRate * reverseSign * dt;

    const yw::Vec3 forward{std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    carPosition_ += forward * (speedMetersPerSecond_ * dt);

    // Keep the first prototype simple: leaving the road slows the car rather
    // than pretending to have calibrated suspension or tire physics.
    if (std::abs(carPosition_.x) > 5.5f) {
        speedMetersPerSecond_ *= std::max(0.0f, 1.0f - 1.9f * dt);
    }

    updateCamera();

    titleAccumulator_ += dt;
    if (titleAccumulator_ >= 0.2f) {
        titleAccumulator_ = 0.0f;
        const int kmh = static_cast<int>(std::round(std::abs(speedMetersPerSecond_) * 3.6f));
        context.setWindowTitle("Pishtaz | " + std::to_string(kmh) + " km/h | W/S A/D Space R");
    }
}

void PishtazApplication::updateCamera() noexcept {
    const yw::Vec3 forward{std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    camera_.position = carPosition_ - forward * 8.5f + yw::Vec3{0.0f, 4.1f, 0.0f};
    camera_.target = carPosition_ + forward * 2.0f + yw::Vec3{0.0f, 1.0f, 0.0f};
    camera_.up = {0.0f, 1.0f, 0.0f};
    camera_.verticalFovRadians = 1.02f;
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

void PishtazApplication::onRender(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    renderer.drawSky(skyTime_, {0.22f, 0.72f, -0.65f});

    // Open grass area and a dark asphalt road.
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

    const auto tire = material({0.025f, 0.028f, 0.032f}, 0.98f);
    for (const float x : {-0.98f, 0.98f}) {
        for (const float z : {-1.25f, 1.25f}) {
            yw::Transform3D wheel;
            wheel.position = carPosition_ + rotateLocal({x, 0.36f, z}, carYaw_);
            wheel.rotation.y = carYaw_;
            wheel.scale = {0.58f, 0.58f, 0.32f};
            renderer.drawMesh(sphereMesh_, wheel, tire);
        }
    }
}

void PishtazApplication::onShutdown(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    if (cubeMesh_ != 0) renderer.destroyMesh(cubeMesh_);
    if (planeMesh_ != 0) renderer.destroyMesh(planeMesh_);
    if (sphereMesh_ != 0) renderer.destroyMesh(sphereMesh_);
    cubeMesh_ = planeMesh_ = sphereMesh_ = 0;
    ready_ = false;
}

} // namespace pishtaz
