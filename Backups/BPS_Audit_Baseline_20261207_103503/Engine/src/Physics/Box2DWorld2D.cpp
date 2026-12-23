#include "YourWorld/Physics/Box2DWorld2D.hpp"

#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>

namespace yw::physics {
namespace {

[[nodiscard]] b2BodyType toBox2D(BodyType2D type) noexcept {
    switch (type) {
    case BodyType2D::Static:    return b2_staticBody;
    case BodyType2D::Kinematic: return b2_kinematicBody;
    case BodyType2D::Dynamic:   return b2_dynamicBody;
    }
    return b2_staticBody;
}

[[nodiscard]] BodyType2D fromBox2D(b2BodyType type) noexcept {
    switch (type) {
    case b2_staticBody:    return BodyType2D::Static;
    case b2_kinematicBody: return BodyType2D::Kinematic;
    case b2_dynamicBody:   return BodyType2D::Dynamic;
    default:               return BodyType2D::Static;
    }
}

[[nodiscard]] bool finite(float value) noexcept {
    return std::isfinite(value);
}

} // namespace

class Box2DWorld2D::Impl final {
public:
    struct BodyRecord final {
        b2BodyId nativeId{};
        b2ShapeId shapeId{};
        float area = 0.0f;
    };

    explicit Impl(const Settings& requestedSettings)
        : settings(requestedSettings) {
        settings.subStepCount = std::clamp(settings.subStepCount, 1, 16);
        if (!finite(settings.gravity.x)) settings.gravity.x = 0.0f;
        if (!finite(settings.gravity.y)) settings.gravity.y = -9.81f;

        b2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = {settings.gravity.x, settings.gravity.y};
        worldDef.enableSleep = settings.enableSleep;
        world = b2CreateWorld(&worldDef);

        if (b2World_IsValid(world)) {
            b2World_EnableContinuous(world, settings.enableContinuousCollision);
            b2World_EnableWarmStarting(world, settings.enableWarmStarting);
            // A modest maximum avoids unstable extreme velocities in the sandbox.
            b2World_SetMaxLinearSpeed(world, 100.0f);
        }
    }

    ~Impl() {
        if (b2World_IsValid(world)) {
            b2DestroyWorld(world);
        }
    }

    [[nodiscard]] b2BodyId createBody(const BodyDefinition2D& definition) {
        b2BodyDef bodyDef = b2DefaultBodyDef();
        bodyDef.type = toBox2D(definition.type);
        bodyDef.position = {definition.position.x, definition.position.y};
        bodyDef.rotation = b2MakeRot(definition.angleRadians);
        bodyDef.linearVelocity = {definition.linearVelocity.x, definition.linearVelocity.y};
        bodyDef.angularVelocity = definition.angularVelocity;
        bodyDef.linearDamping = std::max(0.0f, definition.linearDamping);
        bodyDef.angularDamping = std::max(0.0f, definition.angularDamping);
        bodyDef.gravityScale = definition.gravityScale;
        bodyDef.enableSleep = definition.enableSleep;
        bodyDef.isBullet = definition.bullet;
        bodyDef.motionLocks.angularZ = definition.fixedRotation;
        return b2CreateBody(world, &bodyDef);
    }

    [[nodiscard]] b2ShapeDef makeShapeDef(const Material2D& material) const {
        b2ShapeDef shapeDef = b2DefaultShapeDef();
        shapeDef.density = std::max(0.0f, material.density);
        shapeDef.material.friction = std::max(0.0f, material.friction);
        shapeDef.material.restitution = std::clamp(material.restitution, 0.0f, 1.0f);
        return shapeDef;
    }

    [[nodiscard]] BodyId2D registerBody(b2BodyId nativeId, b2ShapeId shapeId, float area) {
        if (!b2Body_IsValid(nativeId)) {
            return {};
        }
        const std::uint64_t id = nextId++;
        bodies.emplace(id, BodyRecord{nativeId, shapeId, area});
        return BodyId2D{id};
    }

    Settings settings{};
    b2WorldId world{};
    std::unordered_map<std::uint64_t, BodyRecord> bodies;
    std::uint64_t nextId = 1;
};

Box2DWorld2D::Box2DWorld2D()
    : Box2DWorld2D(Settings{}) {
}

Box2DWorld2D::Box2DWorld2D(const Settings& settings)
    : impl_(std::make_unique<Impl>(settings)) {
}

Box2DWorld2D::~Box2DWorld2D() = default;

BodyId2D Box2DWorld2D::createCircle(
    const BodyDefinition2D& body,
    float radius,
    const Material2D& material) {
    if (!impl_ || !b2World_IsValid(impl_->world) || !finite(radius) || radius <= 0.0f) {
        return {};
    }
    if (!finite(body.position.x) || !finite(body.position.y) ||
        !finite(body.angleRadians) || !finite(body.linearVelocity.x) ||
        !finite(body.linearVelocity.y) || !finite(body.angularVelocity)) {
        return {};
    }

    const b2BodyId nativeBody = impl_->createBody(body);
    if (!b2Body_IsValid(nativeBody)) {
        return {};
    }

    const b2ShapeDef shapeDef = impl_->makeShapeDef(material);
    b2Circle circle{};
    circle.center = {0.0f, 0.0f};
    circle.radius = radius;
    const b2ShapeId shapeId = b2CreateCircleShape(nativeBody, &shapeDef, &circle);
    const float area = 3.14159265358979323846f * radius * radius;

    return impl_->registerBody(nativeBody, shapeId, area);
}

BodyId2D Box2DWorld2D::createBox(
    const BodyDefinition2D& body,
    Vec2 halfExtents,
    const Material2D& material) {
    if (!impl_ || !b2World_IsValid(impl_->world) ||
        !finite(halfExtents.x) || !finite(halfExtents.y) ||
        halfExtents.x <= 0.0f || halfExtents.y <= 0.0f) {
        return {};
    }
    if (!finite(body.position.x) || !finite(body.position.y) ||
        !finite(body.angleRadians) || !finite(body.linearVelocity.x) ||
        !finite(body.linearVelocity.y) || !finite(body.angularVelocity)) {
        return {};
    }

    const b2BodyId nativeBody = impl_->createBody(body);
    if (!b2Body_IsValid(nativeBody)) {
        return {};
    }

    const b2ShapeDef shapeDef = impl_->makeShapeDef(material);
    const b2Polygon polygon = b2MakeBox(halfExtents.x, halfExtents.y);
    const b2ShapeId shapeId = b2CreatePolygonShape(nativeBody, &shapeDef, &polygon);
    const float area = 4.0f * halfExtents.x * halfExtents.y;

    return impl_->registerBody(nativeBody, shapeId, area);
}

bool Box2DWorld2D::destroyBody(BodyId2D id) {
    if (!impl_ || !id) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end()) return false;

    if (b2Body_IsValid(found->second.nativeId)) {
        b2DestroyBody(found->second.nativeId);
    }
    impl_->bodies.erase(found);
    return true;
}

bool Box2DWorld2D::setBodyType(BodyId2D id, BodyType2D type) {
    if (!impl_ || !id) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Body_SetType(found->second.nativeId, toBox2D(type));
    return true;
}

bool Box2DWorld2D::getBodyState(BodyId2D id, BodyState2D& state) const {
    if (!impl_ || !id) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) {
        return false;
    }

    const b2BodyId native = found->second.nativeId;
    const b2Vec2 position = b2Body_GetPosition(native);
    const b2Vec2 velocity = b2Body_GetLinearVelocity(native);

    state.type = fromBox2D(b2Body_GetType(native));
    state.position = {position.x, position.y};
    state.linearVelocity = {velocity.x, velocity.y};
    state.angleRadians = b2Rot_GetAngle(b2Body_GetRotation(native));
    state.angularVelocity = b2Body_GetAngularVelocity(native);
    state.mass = b2Body_GetMass(native);
    state.awake = b2Body_IsAwake(native);
    return true;
}

bool Box2DWorld2D::isValid(BodyId2D id) const {
    if (!impl_ || !id) return false;
    const auto found = impl_->bodies.find(id.value);
    return found != impl_->bodies.end() && b2Body_IsValid(found->second.nativeId);
}

bool Box2DWorld2D::applyForceToCenter(BodyId2D id, Vec2 force, bool wake) {
    if (!impl_ || !id || !finite(force.x) || !finite(force.y)) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Body_ApplyForceToCenter(found->second.nativeId, {force.x, force.y}, wake);
    return true;
}

bool Box2DWorld2D::setLinearVelocity(BodyId2D id, Vec2 velocity) {
    if (!impl_ || !id || !finite(velocity.x) || !finite(velocity.y)) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Body_SetLinearVelocity(found->second.nativeId, {velocity.x, velocity.y});
    return true;
}

bool Box2DWorld2D::setAngularVelocity(BodyId2D id, float velocity) {
    if (!impl_ || !id || !finite(velocity)) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Body_SetAngularVelocity(found->second.nativeId, velocity);
    return true;
}

bool Box2DWorld2D::setTransform(BodyId2D id, Vec2 position, float angleRadians) {
    if (!impl_ || !id || !finite(position.x) || !finite(position.y) || !finite(angleRadians)) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Body_SetTransform(found->second.nativeId, {position.x, position.y}, b2MakeRot(angleRadians));
    return true;
}

bool Box2DWorld2D::setMaterial(BodyId2D id, float friction, float restitution) {
    if (!impl_ || !id || !finite(friction) || !finite(restitution)) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId)) return false;
    b2Shape_SetFriction(found->second.shapeId, std::clamp(friction, 0.0f, 1.0f));
    b2Shape_SetRestitution(found->second.shapeId, std::clamp(restitution, 0.0f, 1.0f));
    return true;
}

bool Box2DWorld2D::setMass(BodyId2D id, float mass) {
    if (!impl_ || !id || !finite(mass) || mass <= 0.0f) return false;
    const auto found = impl_->bodies.find(id.value);
    if (found == impl_->bodies.end() || !b2Body_IsValid(found->second.nativeId) ||
        found->second.area <= 0.0f) return false;
    if (b2Body_GetType(found->second.nativeId) != b2_dynamicBody) return false;
    const float density = mass / found->second.area;
    b2Shape_SetDensity(found->second.shapeId, density, true);
    return true;
}

void Box2DWorld2D::step(float fixedTimeStep) {
    if (!impl_ || !b2World_IsValid(impl_->world) ||
        !finite(fixedTimeStep) || fixedTimeStep <= 0.0f) {
        return;
    }
    // The application supplies a fixed step. The clamp is a final safety guard.
    const float safeStep = std::clamp(fixedTimeStep, 1.0f / 1000.0f, 1.0f / 20.0f);
    b2World_Step(impl_->world, safeStep, impl_->settings.subStepCount);
}

void Box2DWorld2D::setGravity(Vec2 gravityValue) {
    if (!impl_ || !b2World_IsValid(impl_->world)) return;
    if (!finite(gravityValue.x) || !finite(gravityValue.y)) return;
    impl_->settings.gravity = gravityValue;
    b2World_SetGravity(impl_->world, {gravityValue.x, gravityValue.y});
}

Vec2 Box2DWorld2D::gravity() const noexcept {
    return impl_ ? impl_->settings.gravity : Vec2{};
}

std::size_t Box2DWorld2D::bodyCount() const noexcept {
    return impl_ ? impl_->bodies.size() : 0U;
}

} // namespace yw::physics