#include "YourWorld/Physics/PhysicsWorld2D.hpp"

#include "YourWorld/Physics/Box2DWorld2D.hpp"
#include "YourWorld/World/World2D.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_map>
#include <unordered_set>

namespace yw {
namespace {

constexpr float kDefaultPixelsPerMeter = 100.0f;
constexpr float kPi = 3.14159265358979323846f;

[[nodiscard]] physics::Vec2 toMeters(Vec2 value, float scale) noexcept {
    return {value.x / scale, value.y / scale};
}

[[nodiscard]] Vec2 toPixels(physics::Vec2 value, float scale) noexcept {
    return {value.x * scale, value.y * scale};
}

[[nodiscard]] float safeScale(float value) noexcept {
    return std::isfinite(value) ? std::max(0.001f, std::abs(value)) : 1.0f;
}

} // namespace

class PhysicsWorld2D::Impl final {
public:
    explicit Impl(const Settings& requested)
        : settings(requested) {
        if (!std::isfinite(settings.pixelsPerMeter) || settings.pixelsPerMeter < 1.0f) {
            settings.pixelsPerMeter = kDefaultPixelsPerMeter;
        }
        settings.subStepCount = std::clamp(settings.subStepCount, 1, 16);
        rebuildBackend();
    }

    void rebuildBackend() {
        bodies.clear();
        draggingObjectId = 0;

        physics::Box2DWorld2D::Settings backendSettings{};
        backendSettings.gravity = toMeters(settings.gravity, settings.pixelsPerMeter);
        backendSettings.subStepCount = settings.subStepCount;
        backendSettings.enableSleep = settings.enableSleep;
        backendSettings.enableContinuousCollision = settings.enableContinuousCollision;
        backendSettings.enableWarmStarting = settings.enableWarmStarting;

        backend = std::make_unique<physics::Box2DWorld2D>(backendSettings);
    }

    [[nodiscard]] physics::BodyId2D createBody(const GameObject2D& object) {
        using physics::BodyDefinition2D;
        using physics::BodyType2D;
        using physics::Material2D;

        if (object.collider.type == ColliderType2D::None) {
            return {};
        }

        BodyDefinition2D definition{};
        definition.type = object.body.isStatic ? BodyType2D::Static
            : (object.body.isKinematic ? BodyType2D::Kinematic : BodyType2D::Dynamic);
        definition.position = toMeters(object.transform.position, settings.pixelsPerMeter);
        definition.angleRadians = object.transform.rotation;
        definition.linearVelocity = toMeters(object.body.velocity, settings.pixelsPerMeter);
        definition.angularVelocity = object.body.angularVelocity;
        definition.linearDamping = std::max(0.0f, object.body.linearDamping);
        definition.angularDamping = std::max(0.0f, object.body.angularDamping);
        definition.gravityScale = object.body.useGravity
            ? std::max(0.0f, object.body.gravityScale) : 0.0f;
        definition.fixedRotation = object.body.fixedRotation;
        definition.bullet = object.body.bullet;
        definition.enableSleep = object.body.enableSleep;

        const float sx = safeScale(object.transform.scale.x);
        const float sy = safeScale(object.transform.scale.y);
        const bool immovable = definition.type != BodyType2D::Dynamic;

        Material2D material{};
        material.friction = std::clamp(object.body.friction, 0.0f, 1.0f);
        material.restitution = std::clamp(object.body.restitution, 0.0f, 1.0f);

        if (object.collider.type == ColliderType2D::Circle) {
            const float radiusPixels = object.collider.radius * std::max(sx, sy);
            const float radiusMeters = radiusPixels / settings.pixelsPerMeter;
            const float area = kPi * radiusMeters * radiusMeters;
            material.density = immovable || object.body.mass <= 0.0f
                ? 0.0f : std::max(0.001f, object.body.mass / std::max(area, 1.0e-6f));
            return backend->createCircle(definition, radiusMeters, material);
        }

        if (object.collider.type == ColliderType2D::Box) {
            const float widthMeters = object.collider.size.x * sx / settings.pixelsPerMeter;
            const float heightMeters = object.collider.size.y * sy / settings.pixelsPerMeter;
            const float area = widthMeters * heightMeters;
            material.density = immovable || object.body.mass <= 0.0f
                ? 0.0f : std::max(0.001f, object.body.mass / std::max(area, 1.0e-6f));
            return backend->createBox(
                definition,
                {widthMeters * 0.5f, heightMeters * 0.5f},
                material);
        }

        return {};
    }

    Settings settings{};
    std::unique_ptr<physics::Box2DWorld2D> backend;
    std::unordered_map<ObjectId, physics::BodyId2D> bodies;
    ObjectId draggingObjectId = 0;
};

PhysicsWorld2D::PhysicsWorld2D()
    : PhysicsWorld2D(Settings{}) {
}

PhysicsWorld2D::PhysicsWorld2D(const Settings& settings)
    : impl_(std::make_unique<Impl>(settings)) {
}

PhysicsWorld2D::~PhysicsWorld2D() = default;

void PhysicsWorld2D::reset() {
    if (impl_) {
        impl_->rebuildBackend();
    }
}

void PhysicsWorld2D::setGravity(Vec2 gravityPixelsPerSecondSquared) {
    if (!impl_ || !std::isfinite(gravityPixelsPerSecondSquared.x) ||
        !std::isfinite(gravityPixelsPerSecondSquared.y)) {
        return;
    }

    impl_->settings.gravity = gravityPixelsPerSecondSquared;
    impl_->backend->setGravity(
        toMeters(gravityPixelsPerSecondSquared, impl_->settings.pixelsPerMeter));
}

bool PhysicsWorld2D::setObjectTransform(
    std::uint32_t objectId, Vec2 positionPixels, float rotationRadians) {
    if (!impl_ || !std::isfinite(positionPixels.x) || !std::isfinite(positionPixels.y) ||
        !std::isfinite(rotationRadians)) return false;
    const auto found = impl_->bodies.find(objectId);
    if (found == impl_->bodies.end()) return false;
    return impl_->backend->setTransform(
        found->second,
        toMeters(positionPixels, impl_->settings.pixelsPerMeter),
        rotationRadians);
}

bool PhysicsWorld2D::setObjectKinematic(std::uint32_t objectId, bool kinematic) {
    if (!impl_ || objectId == 0) return false;

    if (kinematic) {
        impl_->draggingObjectId = objectId;
    }
    else {
        if (impl_->draggingObjectId != objectId) return true;
        impl_->draggingObjectId = 0;
    }

    const auto found = impl_->bodies.find(objectId);
    // New GameObjects are registered on the next fixed step. Keep the pending drag state.
    if (found == impl_->bodies.end()) return kinematic;

    const auto targetType = kinematic
        ? physics::BodyType2D::Kinematic
        : physics::BodyType2D::Dynamic;
    if (!impl_->backend->setBodyType(found->second, targetType)) return false;

    // A grab starts from rest, and release should not inherit editor-manipulation velocity.
    (void)impl_->backend->setLinearVelocity(found->second, {0.0f, 0.0f});
    (void)impl_->backend->setAngularVelocity(found->second, 0.0f);
    return true;
}

bool PhysicsWorld2D::setObjectVelocity(
    std::uint32_t objectId, Vec2 velocityPixelsPerSecond, float angularVelocity) {
    if (!impl_ || !std::isfinite(velocityPixelsPerSecond.x) ||
        !std::isfinite(velocityPixelsPerSecond.y) || !std::isfinite(angularVelocity)) return false;
    const auto found = impl_->bodies.find(objectId);
    if (found == impl_->bodies.end()) return false;
    const bool linearOk = impl_->backend->setLinearVelocity(
        found->second, toMeters(velocityPixelsPerSecond, impl_->settings.pixelsPerMeter));
    const bool angularOk = impl_->backend->setAngularVelocity(found->second, angularVelocity);
    return linearOk && angularOk;
}

bool PhysicsWorld2D::setObjectMaterial(
    std::uint32_t objectId, float friction, float restitution) {
    if (!impl_ || !std::isfinite(friction) || !std::isfinite(restitution)) return false;
    const auto found = impl_->bodies.find(objectId);
    if (found == impl_->bodies.end()) return false;
    return impl_->backend->setMaterial(found->second, friction, restitution);
}

bool PhysicsWorld2D::setObjectMass(std::uint32_t objectId, float mass) {
    if (!impl_ || !std::isfinite(mass) || mass <= 0.0f) return false;
    const auto found = impl_->bodies.find(objectId);
    if (found == impl_->bodies.end()) return false;
    return impl_->backend->setMass(found->second, mass);
}

bool PhysicsWorld2D::removeObject(std::uint32_t objectId) {
    if (!impl_) return false;
    const auto found = impl_->bodies.find(objectId);
    if (found == impl_->bodies.end()) return false;
    const bool destroyed = impl_->backend->destroyBody(found->second);
    impl_->bodies.erase(found);
    if (impl_->draggingObjectId == objectId) impl_->draggingObjectId = 0;
    return destroyed;
}

Vec2 PhysicsWorld2D::gravity() const noexcept {
    return impl_ ? impl_->settings.gravity : Vec2{};
}

std::size_t PhysicsWorld2D::bodyCount() const noexcept {
    return impl_ && impl_->backend ? impl_->backend->bodyCount() : 0U;
}

void PhysicsWorld2D::step(World2D& world, float fixedDeltaTime) {
    if (!impl_ || !impl_->backend || !std::isfinite(fixedDeltaTime) ||
        fixedDeltaTime <= 0.0f) {
        return;
    }

    auto& objects = world.objects();
    std::unordered_set<ObjectId> liveIds;
    liveIds.reserve(objects.size());

    // Register objects lazily. New sandbox objects become physics bodies on the next fixed step.
    for (GameObject2D& object : objects) {
        liveIds.insert(object.id);

        auto found = impl_->bodies.find(object.id);
        if (found == impl_->bodies.end() || !impl_->backend->isValid(found->second)) {
            const physics::BodyId2D handle = impl_->createBody(object);
            if (handle) {
                impl_->bodies[object.id] = handle;
                if (object.id == impl_->draggingObjectId) {
                    (void)impl_->backend->setBodyType(handle, physics::BodyType2D::Kinematic);
                }
            }
        }
    }

    // Destroy native bodies whose GameObjects have been removed.
    for (auto it = impl_->bodies.begin(); it != impl_->bodies.end();) {
        if (liveIds.find(it->first) == liveIds.end()) {
            (void)impl_->backend->destroyBody(it->second);
            it = impl_->bodies.erase(it);
        }
        else {
            ++it;
        }
    }

    // Apply accumulated forces once per simulation step.
    for (GameObject2D& object : objects) {
        const auto found = impl_->bodies.find(object.id);
        if (found != impl_->bodies.end() &&
            object.body.accumulatedForce.lengthSquared() > 0.0f) {
            (void)impl_->backend->applyForceToCenter(
                found->second,
                {object.body.accumulatedForce.x, object.body.accumulatedForce.y},
                true);
        }
        object.body.accumulatedForce = {};
    }

    impl_->backend->step(fixedDeltaTime);

    // Copy the solved physics state back into the engine's public GameObjects.
    for (GameObject2D& object : objects) {
        const auto found = impl_->bodies.find(object.id);
        if (found == impl_->bodies.end()) {
            continue;
        }

        physics::BodyState2D state{};
        if (!impl_->backend->getBodyState(found->second, state)) {
            continue;
        }

        object.transform.position = toPixels(state.position, impl_->settings.pixelsPerMeter);
        object.transform.rotation = state.angleRadians;
        object.body.velocity = toPixels(state.linearVelocity, impl_->settings.pixelsPerMeter);
        object.body.angularVelocity = state.angularVelocity;
        // Kinematic editor-drag bodies report zero mass; retain the GameObject's real mass.
        if (state.type == physics::BodyType2D::Dynamic) {
            object.body.mass = state.mass;
        }
    }
}

} // namespace yw
