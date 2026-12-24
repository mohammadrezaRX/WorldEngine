#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <cmath>
#include <iostream>

int main() {
    using namespace yw;

    PhysicsWorld3D physics;
    if (!physics.initialize(32, 1)) {
        std::cerr << "Vehicle physics initialization failed.\n";
        return 1;
    }

    World3D world;

    Transform3D groundTransform;
    groundTransform.position = {0.0f, -0.5f, 0.0f};
    groundTransform.scale = {80.0f, 1.0f, 80.0f};
    GameObject3D& ground = world.createObject("Vehicle Test Ground", 0, groundTransform);
    ground.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
    ground.body.isStatic = true;
    ground.body.friction = 0.95f;
    if (!physics.createBody(ground)) {
        std::cerr << "Could not create vehicle test ground.\n";
        return 1;
    }

    Transform3D chassisTransform;
    chassisTransform.position = {0.0f, 0.86f, 0.0f};
    GameObject3D& chassis = world.createObject("Front Wheel Drive Test Car", 0, chassisTransform);
    chassis.collider = Collider3D::makeBox({0.84f, 0.32f, 2.05f});
    chassis.body.mass = 1180.0f;
    chassis.body.friction = 0.88f;
    chassis.body.restitution = 0.02f;
    chassis.body.linearDamping = 0.035f;
    chassis.body.angularDamping = 0.14f;
    chassis.body.centerOfMassOffset = {0.0f, -0.12f, 0.0f};
    chassis.body.continuousCollisionDetection = true;
    chassis.body.allowSleep = false;
    const ObjectId3D chassisId = chassis.id;
    if (!physics.createBody(chassis)) {
        std::cerr << "Could not create vehicle chassis.\n";
        physics.shutdown();
        return 1;
    }

    VehiclePhysicsSettings3D settings;
    settings.halfTrackWidth = 0.74f;
    settings.frontAxleZ = 1.27f;
    settings.rearAxleZ = -1.27f;
    settings.wheelAttachmentY = -0.28f;
    settings.wheelRadius = 0.32f;
    settings.wheelWidth = 0.21f;
    settings.suspensionMinLength = 0.025f;
    settings.suspensionMaxLength = 0.25f;
    settings.suspensionFrequency = 2.0f;
    settings.suspensionDamping = 0.72f;
    settings.maxEngineTorque = 850.0f;
    settings.maxBrakeTorque = 2200.0f;
    settings.driveMode = VehicleDriveMode3D::FrontWheelDrive;
    settings.longitudinalGripScale = 1.0f;
    settings.lateralGripScale = 1.0f;
    settings.frontLongitudinalGripScale = 1.05f;
    settings.frontLateralGripScale = 0.98f;
    settings.rearLongitudinalGripScale = 0.94f;
    settings.rearLateralGripScale = 1.03f;
    if (!physics.createVehicle(chassisId, settings)) {
        std::cerr << "Could not create four-wheel vehicle constraint.\n";
        physics.shutdown();
        return 1;
    }

    for (int step = 0; step < 180; ++step) {
        if (!physics.setVehicleInput(chassisId, 0.0f, 0.0f, 0.0f, 0.0f)) {
            std::cerr << "Could not release vehicle controls.\n";
            physics.shutdown();
            return 1;
        }
        physics.step(world, 1.0f / 60.0f, 2);
    }

    int contactingWheels = 0;
    for (std::size_t i = 0; i < 4; ++i) {
        VehicleWheelState3D wheel;
        if (!physics.getVehicleWheelState(chassisId, i, wheel)) {
            std::cerr << "Could not read wheel state " << i << ".\n";
            physics.shutdown();
            return 1;
        }
        if (wheel.hasContact && std::isfinite(wheel.suspensionLength) &&
            wheel.suspensionLength >= 0.0f) {
            ++contactingWheels;
        }
    }
    if (contactingWheels < 3) {
        std::cerr << "Suspension did not establish stable ground contact. Wheels="
                  << contactingWheels << "\n";
        physics.shutdown();
        return 1;
    }

    for (int step = 0; step < 180; ++step) {
        (void)physics.setVehicleInput(chassisId, 1.0f, 0.0f, 0.0f, 0.0f);
        physics.step(world, 1.0f / 60.0f, 2);
    }

    const GameObject3D* movingChassis = world.find(chassisId);
    if (movingChassis == nullptr ||
        !std::isfinite(movingChassis->transform.position.z) ||
        movingChassis->transform.position.z < 0.5f) {
        std::cerr << "Front-wheel-drive vehicle did not move under throttle.\n";
        physics.shutdown();
        return 1;
    }

    physics.shutdown();
    std::cout << "Jolt four-wheel suspension, tire contact and front-wheel drivetrain passed.\n";
    return 0;
}
