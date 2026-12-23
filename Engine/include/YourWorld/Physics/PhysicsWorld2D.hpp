#pragma once

#include "YourWorld/Math/Vec2.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>

namespace yw {

class World2D;

// Engine-facing physics facade. Game code works in pixels; the backend uses metres.
class PhysicsWorld2D final {
public:
    struct Settings final {
        Vec2 gravity{0.0f, 980.0f}; // pixels / second^2, screen Y points down
        float pixelsPerMeter = 100.0f;
        int subStepCount = 6;
        bool enableSleep = true;
        bool enableContinuousCollision = true;
        bool enableWarmStarting = true;
    };

    PhysicsWorld2D();
    explicit PhysicsWorld2D(const Settings& settings);
    ~PhysicsWorld2D();

    PhysicsWorld2D(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D& operator=(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D(PhysicsWorld2D&&) = delete;
    PhysicsWorld2D& operator=(PhysicsWorld2D&&) = delete;

    // Recreates the backend and forgets all body handles. Call after clearing/rebuilding a World2D.
    void reset();

    void setGravity(Vec2 gravityPixelsPerSecondSquared);
    [[nodiscard]] bool setObjectTransform(std::uint32_t objectId, Vec2 positionPixels, float rotationRadians);
    // Temporarily changes a dynamic body to kinematic while the editor holds it.
    [[nodiscard]] bool setObjectKinematic(std::uint32_t objectId, bool kinematic);
    [[nodiscard]] bool setObjectVelocity(std::uint32_t objectId, Vec2 velocityPixelsPerSecond, float angularVelocity = 0.0f);
    [[nodiscard]] bool setObjectMaterial(std::uint32_t objectId, float friction, float restitution);
    [[nodiscard]] bool setObjectMass(std::uint32_t objectId, float mass);
    [[nodiscard]] bool removeObject(std::uint32_t objectId);
    [[nodiscard]] Vec2 gravity() const noexcept;
    [[nodiscard]] std::size_t bodyCount() const noexcept;

    // Synchronizes newly-created GameObjects, steps Box2D, then copies solved transforms back.
    void step(World2D& world, float fixedDeltaTime);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace yw
