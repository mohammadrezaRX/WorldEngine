#pragma once

#include "YourWorld/World/GameObject3D.hpp"

#include <cstddef>
#include <memory>

namespace yw {

enum class VehicleDriveMode3D {
    FrontWheelDrive,
    RearWheelDrive,
    AllWheelDrive
};

class World3D;

struct VehiclePhysicsSettings3D final {
    float halfTrackWidth = 0.98f;
    float frontAxleZ = 1.25f;
    float rearAxleZ = -1.25f;
    float wheelAttachmentY = -0.30f;
    float wheelRadius = 0.34f;
    float wheelWidth = 0.30f;
    float suspensionMinLength = 0.015f;
    float suspensionMaxLength = 0.20f;
    float suspensionFrequency = 2.2f;
    float suspensionDamping = 0.72f;
    float maxSteeringAngle = 0.52f;
    float maxEngineTorque = 720.0f;
    float maxBrakeTorque = 1800.0f;
    float maxHandBrakeTorque = 3200.0f;
    float antiRollBarStiffness = 3000.0f;
    float maxPitchRollAngle = 0.70f;
    float longitudinalGripScale = 1.0f;
    float lateralGripScale = 1.0f;
    float frontLongitudinalGripScale = 1.0f;
    float frontLateralGripScale = 1.0f;
    float rearLongitudinalGripScale = 1.0f;
    float rearLateralGripScale = 1.0f;
    VehicleDriveMode3D driveMode = VehicleDriveMode3D::FrontWheelDrive;
    bool enableSuspensionForcePoint = false;
    bool enableAntiRollBars = true;
};

struct VehicleWheelState3D final {
    Transform3D transform{};
    bool hasContact = false;
    float angularVelocity = 0.0f;
    float rotationAngle = 0.0f;
    float steeringAngle = 0.0f;
    float suspensionLength = 0.0f;
};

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

    [[nodiscard]] bool createVehicle(
        ObjectId3D chassisId,
        const VehiclePhysicsSettings3D& settings = {});
    [[nodiscard]] bool setVehicleInput(
        ObjectId3D chassisId,
        float forward,
        float steering,
        float brake,
        float handBrake) noexcept;
    [[nodiscard]] bool getVehicleWheelState(
        ObjectId3D chassisId,
        std::size_t wheelIndex,
        VehicleWheelState3D& outState) const noexcept;
    [[nodiscard]] bool removeVehicle(ObjectId3D chassisId) noexcept;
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
