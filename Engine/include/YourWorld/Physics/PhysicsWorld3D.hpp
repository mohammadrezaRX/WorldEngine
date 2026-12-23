#pragma once

#include "YourWorld/World/GameObject3D.hpp"

#include <cstddef>
#include <memory>

namespace yw {

class World3D;

class PhysicsWorld3D final {
public:
    PhysicsWorld3D();
    ~PhysicsWorld3D();

    PhysicsWorld3D(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D& operator=(const PhysicsWorld3D&) = delete;

    [[nodiscard]] bool initialize(
        std::size_t maxBodies = 8192, unsigned int workerThreads = 2);
    void shutdown() noexcept;

    [[nodiscard]] bool createBody(const GameObject3D& object);
    [[nodiscard]] bool removeBody(ObjectId3D objectId) noexcept;

    // Runtime controls for dynamic bodies (e.g. vehicle drivetrain and steering).
    [[nodiscard]] bool setPositionAndRotation(
        ObjectId3D objectId, Vec3 position, Vec3 rotation,
        bool activate = true) noexcept;
    [[nodiscard]] bool setLinearVelocity(ObjectId3D objectId, Vec3 velocity) noexcept;
    [[nodiscard]] bool setAngularVelocity(ObjectId3D objectId, Vec3 velocity) noexcept;
    [[nodiscard]] bool addForce(ObjectId3D objectId, Vec3 force) noexcept;
    [[nodiscard]] bool addTorque(ObjectId3D objectId, Vec3 torque) noexcept;
    void removeAllBodies() noexcept;

    void setGravity(Vec3 gravity) noexcept;
    [[nodiscard]] Vec3 gravity() const noexcept;

    void step(World3D& world, float deltaTime, int collisionSteps = 1);
    void syncToWorld(World3D& world);

    [[nodiscard]] std::size_t bodyCount() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace yw
