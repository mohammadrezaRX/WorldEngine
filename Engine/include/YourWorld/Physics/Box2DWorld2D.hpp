#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace yw::physics {

struct Vec2 final { float x = 0.0f; float y = 0.0f; };

enum class BodyType2D : std::uint8_t { Static, Kinematic, Dynamic };

struct BodyId2D final {
    std::uint64_t value = 0;
    [[nodiscard]] explicit operator bool() const noexcept { return value != 0; }
};

struct Material2D final {
    float density = 1.0f;
    float friction = 0.55f;
    float restitution = 0.08f;
};

struct BodyDefinition2D final {
    BodyType2D type = BodyType2D::Dynamic;
    Vec2 position{};
    float angleRadians = 0.0f;
    Vec2 linearVelocity{};
    float angularVelocity = 0.0f;
    float linearDamping = 0.0f;
    float angularDamping = 0.05f;
    float gravityScale = 1.0f;
    bool fixedRotation = false;
    bool bullet = false;
    bool enableSleep = true;
};

struct BodyState2D final {
    BodyType2D type = BodyType2D::Static;
    Vec2 position{};
    Vec2 linearVelocity{};
    float angleRadians = 0.0f;
    float angularVelocity = 0.0f;
    float mass = 0.0f;
    bool awake = false;
};

class Box2DWorld2D final {
public:
    struct Settings final {
        Vec2 gravity{0.0f, -9.81f};
        int subStepCount = 4;
        bool enableSleep = true;
        bool enableContinuousCollision = true;
        bool enableWarmStarting = true;
    };

    Box2DWorld2D();
    explicit Box2DWorld2D(const Settings& settings);
    ~Box2DWorld2D();

    Box2DWorld2D(const Box2DWorld2D&) = delete;
    Box2DWorld2D& operator=(const Box2DWorld2D&) = delete;
    Box2DWorld2D(Box2DWorld2D&&) = delete;
    Box2DWorld2D& operator=(Box2DWorld2D&&) = delete;

    [[nodiscard]] BodyId2D createCircle(
        const BodyDefinition2D& body, float radius,
        const Material2D& material = Material2D{});

    [[nodiscard]] BodyId2D createBox(
        const BodyDefinition2D& body, Vec2 halfExtents,
        const Material2D& material = Material2D{});

    [[nodiscard]] bool destroyBody(BodyId2D id);
    [[nodiscard]] bool setBodyType(BodyId2D id, BodyType2D type);
    [[nodiscard]] bool getBodyState(BodyId2D id, BodyState2D& state) const;
    [[nodiscard]] bool isValid(BodyId2D id) const;
    [[nodiscard]] bool applyForceToCenter(BodyId2D id, Vec2 force, bool wake = true);
    [[nodiscard]] bool setLinearVelocity(BodyId2D id, Vec2 velocity);
    [[nodiscard]] bool setAngularVelocity(BodyId2D id, float velocity);
    [[nodiscard]] bool setTransform(BodyId2D id, Vec2 position, float angleRadians);
    [[nodiscard]] bool setMaterial(BodyId2D id, float friction, float restitution);
    [[nodiscard]] bool setMass(BodyId2D id, float mass);

    void step(float fixedTimeStep);
    void setGravity(Vec2 gravity);
    [[nodiscard]] Vec2 gravity() const noexcept;
    [[nodiscard]] std::size_t bodyCount() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace yw::physics
