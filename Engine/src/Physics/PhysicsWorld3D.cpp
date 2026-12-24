#include "YourWorld/Physics/PhysicsWorld3D.hpp"

#include "YourWorld/World/World3D.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <fstream>
#include <unordered_map>

namespace yw {
namespace {

namespace Layers {
constexpr JPH::ObjectLayer NonMoving = 0;
constexpr JPH::ObjectLayer Moving = 1;
}

namespace BroadPhaseLayers {
constexpr JPH::BroadPhaseLayer NonMoving{0};
constexpr JPH::BroadPhaseLayer Moving{1};
}

class ObjectLayerPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    [[nodiscard]] bool ShouldCollide(
        JPH::ObjectLayer first, JPH::ObjectLayer second) const override {
        if (first == Layers::NonMoving) return second == Layers::Moving;
        if (first == Layers::Moving) return true;
        return false;
    }
};

class BroadPhaseLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    [[nodiscard]] JPH::uint GetNumBroadPhaseLayers() const override {
        return 2;
    }

    [[nodiscard]] JPH::BroadPhaseLayer GetBroadPhaseLayer(
        JPH::ObjectLayer layer) const override {
        return layer == Layers::NonMoving
            ? BroadPhaseLayers::NonMoving : BroadPhaseLayers::Moving;
    }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    [[nodiscard]] const char* GetBroadPhaseLayerName(
        JPH::BroadPhaseLayer layer) const override {
        return layer == BroadPhaseLayers::NonMoving ? "NON_MOVING" : "MOVING";
    }
#endif
};

class ObjectVsBroadPhaseLayerFilter final
    : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    [[nodiscard]] bool ShouldCollide(
        JPH::ObjectLayer objectLayer, JPH::BroadPhaseLayer broadPhaseLayer) const override {
        if (objectLayer == Layers::NonMoving) {
            return broadPhaseLayer == BroadPhaseLayers::Moving;
        }
        return objectLayer == Layers::Moving;
    }
};

[[nodiscard]] JPH::Vec3 toJolt(Vec3 value) noexcept {
    return {value.x, value.y, value.z};
}

[[nodiscard]] Vec3 fromJolt(JPH::Vec3 value) noexcept {
    return {value.GetX(), value.GetY(), value.GetZ()};
}

[[nodiscard]] JPH::Quat toJoltRotation(Vec3 euler) noexcept {
    const JPH::Quat x = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), euler.x);
    const JPH::Quat y = JPH::Quat::sRotation(JPH::Vec3::sAxisY(), euler.y);
    const JPH::Quat z = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), euler.z);
    return z * y * x;
}

[[nodiscard]] Vec3 fromJoltRotation(const JPH::Quat& q) noexcept {
    const float x = q.GetX();
    const float y = q.GetY();
    const float z = q.GetZ();
    const float w = q.GetW();

    const float sinXCosY = 2.0f * (w * x + y * z);
    const float cosXCosY = 1.0f - 2.0f * (x * x + y * y);
    const float rotationX = std::atan2(sinXCosY, cosXCosY);

    const float sinY = std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
    const float rotationY = std::asin(sinY);

    const float sinZCosY = 2.0f * (w * z + x * y);
    const float cosZCosY = 1.0f - 2.0f * (y * y + z * z);
    const float rotationZ = std::atan2(sinZCosY, cosZCosY);
    return {rotationX, rotationY, rotationZ};
}

} // namespace

class PhysicsWorld3D::Impl final {
public:
    std::unique_ptr<JPH::TempAllocator> tempAllocator;
    std::unique_ptr<JPH::JobSystemThreadPool> jobSystem;
    std::unique_ptr<JPH::PhysicsSystem> physicsSystem;

    BroadPhaseLayerInterface broadPhaseLayerInterface;
    ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter;
    ObjectLayerPairFilter objectLayerPairFilter;

    std::unordered_map<ObjectId3D, JPH::BodyID> bodyIds;
    JPH::Ref<JPH::VehicleConstraint> vehicleConstraint;
    JPH::Ref<JPH::VehicleCollisionTester> vehicleCollisionTester;
    ObjectId3D vehicleChassisId = 0;
    Vec3 gravity{0.0f, -9.81f, 0.0f};
    bool initialized = false;
    bool ownsJoltFactory = false;
};

PhysicsWorld3D::PhysicsWorld3D()
    : impl_(std::make_unique<Impl>()) {
}

PhysicsWorld3D::~PhysicsWorld3D() {
    shutdown();
}

bool PhysicsWorld3D::initialize(std::size_t maxBodies, unsigned int workerThreads) {
    if (impl_->initialized) return true;
    if (maxBodies == 0 || maxBodies > JPH::PhysicsSystem::cMaxBodiesLimit) {
        std::cerr << "[Physics3D] Invalid maximum body count.\n";
        return false;
    }

    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    impl_->ownsJoltFactory = true;
    JPH::RegisterTypes();

    impl_->tempAllocator = std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(8 * 1024 * 1024);
    const unsigned int threads = std::clamp(workerThreads, 1u, 4u);
    impl_->jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
        JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, static_cast<int>(threads));
    impl_->physicsSystem = std::make_unique<JPH::PhysicsSystem>();

    const JPH::uint bodyLimit = static_cast<JPH::uint>(maxBodies);
    const JPH::uint maxBodyPairs = static_cast<JPH::uint>(
        std::max<std::size_t>(4096, maxBodies * 4));
    const JPH::uint maxContactConstraints = static_cast<JPH::uint>(
        std::max<std::size_t>(2048, maxBodies * 2));

    impl_->physicsSystem->Init(
        bodyLimit,
        0,
        maxBodyPairs,
        maxContactConstraints,
        impl_->broadPhaseLayerInterface,
        impl_->objectVsBroadPhaseLayerFilter,
        impl_->objectLayerPairFilter);
    impl_->physicsSystem->SetGravity(toJolt(impl_->gravity));
    impl_->initialized = true;

    std::cout << "[Physics3D] Jolt Physics 5.7.0 initialized. Bodies="
              << bodyLimit << ", worker threads=" << threads << ".\n";
    return true;
}

void PhysicsWorld3D::shutdown() noexcept {
    if (impl_ == nullptr) return;

    if (impl_->vehicleConstraint != nullptr) {
        (void)removeVehicle(impl_->vehicleChassisId);
    }
    removeAllBodies();
    impl_->physicsSystem.reset();
    impl_->jobSystem.reset();
    impl_->tempAllocator.reset();

    if (impl_->ownsJoltFactory) {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
        impl_->ownsJoltFactory = false;
    }
    impl_->initialized = false;
}

bool PhysicsWorld3D::createBody(const GameObject3D& object) {
    if (!impl_->initialized || object.id == 0 ||
        object.collider.type == Collider3DType::None) {
        return false;
    }
    if (impl_->bodyIds.contains(object.id)) return false;

    JPH::RefConst<JPH::Shape> shape;
    const Vec3 scale{
        std::max(std::abs(object.transform.scale.x), 0.001f),
        std::max(std::abs(object.transform.scale.y), 0.001f),
        std::max(std::abs(object.transform.scale.z), 0.001f)
    };

    if (object.collider.type == Collider3DType::Box) {
        const Vec3 half{
            object.collider.boxHalfExtents.x * scale.x,
            object.collider.boxHalfExtents.y * scale.y,
            object.collider.boxHalfExtents.z * scale.z
        };
        shape = new JPH::BoxShape(toJolt(half));
    }
    else if (object.collider.type == Collider3DType::Sphere) {
        const float radius = object.collider.sphereRadius *
            std::max({scale.x, scale.y, scale.z});
        shape = new JPH::SphereShape(radius);
    }
    if (shape == nullptr) return false;

    if (object.body.centerOfMassOffset.lengthSquared() > 1.0e-8f) {
        const auto offsetShape = JPH::OffsetCenterOfMassShapeSettings(
            toJolt(object.body.centerOfMassOffset), shape.GetPtr()).Create();
        if (offsetShape.HasError()) {
            std::cerr << "[Physics3D] Could not create center-of-mass offset shape: "
                      << offsetShape.GetError().c_str() << '\n';
            return false;
        }
        shape = offsetShape.Get();
    }

    JPH::EMotionType motionType = JPH::EMotionType::Dynamic;
    JPH::ObjectLayer layer = Layers::Moving;
    if (object.body.isStatic) {
        motionType = JPH::EMotionType::Static;
        layer = Layers::NonMoving;
    }
    else if (object.body.isKinematic) {
        motionType = JPH::EMotionType::Kinematic;
        layer = Layers::Moving;
    }

    JPH::BodyCreationSettings settings(
        shape,
        JPH::RVec3(
            static_cast<JPH::Real>(object.transform.position.x),
            static_cast<JPH::Real>(object.transform.position.y),
            static_cast<JPH::Real>(object.transform.position.z)),
        toJoltRotation(object.transform.rotation),
        motionType,
        layer);
    settings.mFriction = std::clamp(object.body.friction, 0.0f, 1.0f);
    settings.mRestitution = std::clamp(object.body.restitution, 0.0f, 1.0f);
    settings.mGravityFactor = object.body.gravityFactor;
    settings.mLinearDamping = std::max(0.0f, object.body.linearDamping);
    settings.mAngularDamping = std::max(0.0f, object.body.angularDamping);
    settings.mAllowSleeping = object.body.allowSleep;
    settings.mMotionQuality = object.body.continuousCollisionDetection
        ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
    settings.mUserData = object.id;

    if (!object.body.isStatic && !object.body.isKinematic) {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = std::max(object.body.mass, 0.001f);
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem->GetBodyInterface();
    const JPH::EActivation activation = object.body.isStatic
        ? JPH::EActivation::DontActivate : JPH::EActivation::Activate;
    const JPH::BodyID bodyId = bodyInterface.CreateAndAddBody(settings, activation);
    if (bodyId.IsInvalid()) {
        std::cerr << "[Physics3D] Jolt could not allocate a body for object "
                  << object.id << ".\n";
        return false;
    }

    impl_->bodyIds.emplace(object.id, bodyId);
    return true;
}

bool PhysicsWorld3D::createVehicle(
    ObjectId3D chassisId, const VehiclePhysicsSettings3D& requestedSettings) {
    if (!impl_->initialized || impl_->vehicleConstraint != nullptr ||
        chassisId == 0) {
        return false;
    }

    const auto bodyIt = impl_->bodyIds.find(chassisId);
    if (bodyIt == impl_->bodyIds.end()) return false;

    VehiclePhysicsSettings3D settings = requestedSettings;
    settings.halfTrackWidth = std::clamp(settings.halfTrackWidth, 0.35f, 2.0f);
    settings.wheelRadius = std::clamp(settings.wheelRadius, 0.12f, 0.8f);
    settings.wheelWidth = std::clamp(settings.wheelWidth, 0.08f, 0.65f);
    settings.suspensionMinLength = std::max(0.0f, settings.suspensionMinLength);
    settings.suspensionMaxLength = std::max(
        settings.suspensionMinLength + 0.01f,
        settings.suspensionMaxLength);
    settings.suspensionFrequency = std::clamp(settings.suspensionFrequency, 0.2f, 6.0f);
    settings.suspensionDamping = std::clamp(settings.suspensionDamping, 0.0f, 2.0f);
    settings.maxSteeringAngle = std::clamp(settings.maxSteeringAngle, 0.05f, 1.0f);
    settings.maxEngineTorque = std::clamp(settings.maxEngineTorque, 50.0f, 3000.0f);
    settings.maxBrakeTorque = std::clamp(settings.maxBrakeTorque, 100.0f, 6000.0f);
    settings.maxHandBrakeTorque = std::clamp(settings.maxHandBrakeTorque, 100.0f, 8000.0f);
    settings.maxPitchRollAngle = std::clamp(settings.maxPitchRollAngle, 0.2f, 1.45f);
    settings.longitudinalGripScale = std::clamp(settings.longitudinalGripScale, 0.10f, 1.75f);
    settings.lateralGripScale = std::clamp(settings.lateralGripScale, 0.10f, 1.75f);
    settings.frontLongitudinalGripScale = std::clamp(settings.frontLongitudinalGripScale, 0.10f, 1.75f);
    settings.frontLateralGripScale = std::clamp(settings.frontLateralGripScale, 0.10f, 1.75f);
    settings.rearLongitudinalGripScale = std::clamp(settings.rearLongitudinalGripScale, 0.10f, 1.75f);
    settings.rearLateralGripScale = std::clamp(settings.rearLateralGripScale, 0.10f, 1.75f);
    settings.antiRollBarStiffness = std::clamp(settings.antiRollBarStiffness, 0.0f, 10000.0f);

    JPH::VehicleConstraintSettings vehicleSettings;
    vehicleSettings.mUp = JPH::Vec3::sAxisY();
    vehicleSettings.mForward = JPH::Vec3::sAxisZ();
    vehicleSettings.mMaxPitchRollAngle = settings.maxPitchRollAngle;

    const auto makeWheel = [&settings](
        float x, float z, bool front) -> JPH::WheelSettingsWV* {
        auto* wheel = new JPH::WheelSettingsWV();
        wheel->mPosition = JPH::Vec3(x, settings.wheelAttachmentY, z);
        wheel->mSuspensionDirection = JPH::Vec3(0.0f, -1.0f, 0.0f);
        wheel->mSteeringAxis = JPH::Vec3::sAxisY();
        wheel->mWheelUp = JPH::Vec3::sAxisY();
        wheel->mWheelForward = JPH::Vec3::sAxisZ();
        wheel->mSuspensionMinLength = settings.suspensionMinLength;
        wheel->mSuspensionMaxLength = settings.suspensionMaxLength;
        wheel->mSuspensionSpring.mFrequency = settings.suspensionFrequency;
        wheel->mSuspensionSpring.mDamping = settings.suspensionDamping;
        wheel->mEnableSuspensionForcePoint = settings.enableSuspensionForcePoint;
        // Jolt keeps each tire's longitudinal and lateral slip curves independent.
        // Scale the built-in slip response without replacing its stable default profile.
        const float longitudinalGrip = settings.longitudinalGripScale *
            (front ? settings.frontLongitudinalGripScale : settings.rearLongitudinalGripScale);
        const float lateralGrip = settings.lateralGripScale *
            (front ? settings.frontLateralGripScale : settings.rearLateralGripScale);
        for (auto& point : wheel->mLongitudinalFriction.mPoints) {
            point.mY *= longitudinalGrip;
        }
        for (auto& point : wheel->mLateralFriction.mPoints) {
            point.mY *= lateralGrip;
        }
        wheel->mRadius = settings.wheelRadius;
        wheel->mWidth = settings.wheelWidth;
        wheel->mMaxSteerAngle = front ? settings.maxSteeringAngle : 0.0f;
        wheel->mMaxBrakeTorque = settings.maxBrakeTorque;
        wheel->mMaxHandBrakeTorque = front ? 0.0f : settings.maxHandBrakeTorque;
        return wheel;
    };

    // Wheel order is front-left, front-right, rear-left, rear-right.
    vehicleSettings.mWheels = {
        makeWheel(settings.halfTrackWidth, settings.frontAxleZ, true),
        makeWheel(-settings.halfTrackWidth, settings.frontAxleZ, true),
        makeWheel(settings.halfTrackWidth, settings.rearAxleZ, false),
        makeWheel(-settings.halfTrackWidth, settings.rearAxleZ, false)
    };

    auto* controllerSettings = new JPH::WheeledVehicleControllerSettings();
    controllerSettings->mEngine.mMaxTorque = settings.maxEngineTorque;
    controllerSettings->mEngine.mMaxRPM = 6200.0f;
    controllerSettings->mEngine.mMinRPM = 850.0f;
    controllerSettings->mTransmission.mMode = JPH::ETransmissionMode::Auto;
    const auto setDifferential = [controllerSettings](
        std::size_t index, JPH::uint leftWheel, JPH::uint rightWheel, float torqueRatio) {
        auto& differential = controllerSettings->mDifferentials[index];
        differential.mLeftWheel = leftWheel;
        differential.mRightWheel = rightWheel;
        differential.mEngineTorqueRatio = torqueRatio;
        differential.mDifferentialRatio = 3.42f;
        differential.mLimitedSlipRatio = 1.4f;
    };

    switch (settings.driveMode) {
    case VehicleDriveMode3D::FrontWheelDrive:
        controllerSettings->mDifferentials.resize(1);
        setDifferential(0, 0, 1, 1.0f);
        break;
    case VehicleDriveMode3D::RearWheelDrive:
        controllerSettings->mDifferentials.resize(1);
        setDifferential(0, 2, 3, 1.0f);
        break;
    case VehicleDriveMode3D::AllWheelDrive:
        controllerSettings->mDifferentials.resize(2);
        setDifferential(0, 0, 1, 0.5f);
        setDifferential(1, 2, 3, 0.5f);
        break;
    }
    for (auto& differential : controllerSettings->mDifferentials) {
        differential.mDifferentialRatio = 3.42f;
        differential.mLimitedSlipRatio = 1.4f;
    }
    vehicleSettings.mController = controllerSettings;

    if (settings.enableAntiRollBars) {
        vehicleSettings.mAntiRollBars.resize(2);
        vehicleSettings.mAntiRollBars[0].mLeftWheel = 0;
        vehicleSettings.mAntiRollBars[0].mRightWheel = 1;
        vehicleSettings.mAntiRollBars[0].mStiffness = settings.antiRollBarStiffness;
        vehicleSettings.mAntiRollBars[1].mLeftWheel = 2;
        vehicleSettings.mAntiRollBars[1].mRightWheel = 3;
        vehicleSettings.mAntiRollBars[1].mStiffness = settings.antiRollBarStiffness;
    }

    JPH::Ref<JPH::VehicleConstraint> constraint;
    {
        JPH::BodyLockWrite bodyLock(
            impl_->physicsSystem->GetBodyLockInterface(), bodyIt->second);
        if (!bodyLock.Succeeded()) return false;
        if (bodyLock.GetBody().GetMotionType() != JPH::EMotionType::Dynamic) {
            std::cerr << "[Physics3D] A vehicle chassis must be a dynamic body.\n";
            return false;
        }
        constraint = new JPH::VehicleConstraint(bodyLock.GetBody(), vehicleSettings);
    }

    JPH::Ref<JPH::VehicleCollisionTester> collisionTester =
        new JPH::VehicleCollisionTesterCastCylinder(Layers::Moving, 0.1f);
    constraint->SetVehicleCollisionTester(collisionTester);

    impl_->vehicleConstraint = constraint;
    impl_->vehicleCollisionTester = collisionTester;
    impl_->vehicleChassisId = chassisId;
    impl_->physicsSystem->AddConstraint(constraint);
    impl_->physicsSystem->AddStepListener(constraint);
    return true;
}

bool PhysicsWorld3D::setVehicleInput(
    ObjectId3D chassisId,
    float forward,
    float steering,
    float brake,
    float handBrake) noexcept {
    if (!impl_->initialized || impl_->vehicleConstraint == nullptr ||
        impl_->vehicleChassisId != chassisId) {
        return false;
    }

    auto* controller = static_cast<JPH::WheeledVehicleController*>(
        impl_->vehicleConstraint->GetController());
    if (controller == nullptr) return false;

    controller->SetDriverInput(
        std::clamp(forward, -1.0f, 1.0f),
        std::clamp(steering, -1.0f, 1.0f),
        std::clamp(brake, 0.0f, 1.0f),
        std::clamp(handBrake, 0.0f, 1.0f));

    if (forward != 0.0f || steering != 0.0f || brake != 0.0f || handBrake != 0.0f) {
        const auto bodyIt = impl_->bodyIds.find(chassisId);
        if (bodyIt != impl_->bodyIds.end()) {
            impl_->physicsSystem->GetBodyInterface().ActivateBody(bodyIt->second);
        }
    }
    return true;
}

bool PhysicsWorld3D::getVehicleWheelState(
    ObjectId3D chassisId,
    std::size_t wheelIndex,
    VehicleWheelState3D& outState) const noexcept {
    if (!impl_->initialized || impl_->vehicleConstraint == nullptr ||
        impl_->vehicleChassisId != chassisId || wheelIndex >= 4) {
        return false;
    }

    const JPH::Wheel* wheel = impl_->vehicleConstraint->GetWheel(
        static_cast<JPH::uint>(wheelIndex));
    if (wheel == nullptr) return false;

    const JPH::RMat44 matrix = impl_->vehicleConstraint->GetWheelWorldTransform(
        static_cast<JPH::uint>(wheelIndex),
        -JPH::Vec3::sAxisX(),
        JPH::Vec3::sAxisY());
    const JPH::Vec3 axisX = matrix.GetAxisX();
    const JPH::Vec3 axisY = matrix.GetAxisY();
    const JPH::Vec3 axisZ = matrix.GetAxisZ();
    const float sinYaw = std::clamp(-axisX.GetZ(), -1.0f, 1.0f);
    const float yaw = std::asin(sinYaw);
    const float cosYaw = std::cos(yaw);

    outState.transform.position = {
        static_cast<float>(matrix.GetTranslation().GetX()),
        static_cast<float>(matrix.GetTranslation().GetY()),
        static_cast<float>(matrix.GetTranslation().GetZ())
    };
    if (std::abs(cosYaw) > 1.0e-4f) {
        outState.transform.rotation = {
            std::atan2(axisY.GetZ(), axisZ.GetZ()),
            yaw,
            std::atan2(axisX.GetY(), axisX.GetX())
        };
    } else {
        outState.transform.rotation = {
            std::atan2(-axisZ.GetY(), axisY.GetY()),
            yaw,
            0.0f
        };
    }
    outState.hasContact = wheel->HasContact();
    outState.angularVelocity = wheel->GetAngularVelocity();
    outState.rotationAngle = wheel->GetRotationAngle();
    outState.steeringAngle = wheel->GetSteerAngle();
    outState.suspensionLength = wheel->GetSuspensionLength();
    return true;
}

bool PhysicsWorld3D::removeVehicle(ObjectId3D chassisId) noexcept {
    if (!impl_->initialized || impl_->vehicleConstraint == nullptr ||
        impl_->vehicleChassisId != chassisId) {
        return false;
    }

    impl_->physicsSystem->RemoveStepListener(impl_->vehicleConstraint.GetPtr());
    impl_->physicsSystem->RemoveConstraint(impl_->vehicleConstraint.GetPtr());
    impl_->vehicleConstraint = nullptr;
    impl_->vehicleCollisionTester = nullptr;
    impl_->vehicleChassisId = 0;
    return true;
}

bool PhysicsWorld3D::setPositionAndRotation(
    ObjectId3D objectId, Vec3 position, Vec3 rotation, bool activate) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    impl_->physicsSystem->GetBodyInterface().SetPositionAndRotation(
        it->second,
        JPH::RVec3(position.x, position.y, position.z),
        toJoltRotation(rotation),
        activate ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    return true;
}

bool PhysicsWorld3D::setLinearVelocity(
    ObjectId3D objectId, Vec3 velocity) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    impl_->physicsSystem->GetBodyInterface().SetLinearVelocity(it->second, toJolt(velocity));
    return true;
}

bool PhysicsWorld3D::setAngularVelocity(
    ObjectId3D objectId, Vec3 velocity) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    impl_->physicsSystem->GetBodyInterface().SetAngularVelocity(it->second, toJolt(velocity));
    return true;
}

bool PhysicsWorld3D::addForce(ObjectId3D objectId, Vec3 force) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    impl_->physicsSystem->GetBodyInterface().AddForce(
        it->second, toJolt(force), JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld3D::addTorque(ObjectId3D objectId, Vec3 torque) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    impl_->physicsSystem->GetBodyInterface().AddTorque(
        it->second, toJolt(torque), JPH::EActivation::Activate);
    return true;
}

bool PhysicsWorld3D::removeBody(ObjectId3D objectId) noexcept {
    if (!impl_->initialized) return false;
    const auto it = impl_->bodyIds.find(objectId);
    if (it == impl_->bodyIds.end()) return false;
    if (impl_->vehicleConstraint != nullptr && impl_->vehicleChassisId == objectId) {
        (void)removeVehicle(objectId);
    }

    JPH::BodyInterface& bodyInterface = impl_->physicsSystem->GetBodyInterface();
    bodyInterface.RemoveBody(it->second);
    bodyInterface.DestroyBody(it->second);
    impl_->bodyIds.erase(it);
    return true;
}

void PhysicsWorld3D::removeAllBodies() noexcept {
    if (impl_ == nullptr || !impl_->initialized) return;
    if (impl_->vehicleConstraint != nullptr) {
        (void)removeVehicle(impl_->vehicleChassisId);
    }
    if (impl_->bodyIds.empty()) return;
    JPH::BodyInterface& bodyInterface = impl_->physicsSystem->GetBodyInterface();
    for (const auto& [objectId, bodyId] : impl_->bodyIds) {
        (void)objectId;
        if (bodyInterface.IsAdded(bodyId)) bodyInterface.RemoveBody(bodyId);
        bodyInterface.DestroyBody(bodyId);
    }
    impl_->bodyIds.clear();
}

void PhysicsWorld3D::setGravity(Vec3 gravityValue) noexcept {
    if (impl_ == nullptr) return;
    impl_->gravity = gravityValue;
    if (impl_->initialized) impl_->physicsSystem->SetGravity(toJolt(gravityValue));
}

Vec3 PhysicsWorld3D::gravity() const noexcept {
    return impl_ != nullptr ? impl_->gravity : Vec3{};
}

void PhysicsWorld3D::step(World3D& world, float deltaTime, int collisionSteps) {
    if (!impl_->initialized || deltaTime <= 0.0f) return;
    const int safeCollisionSteps = std::clamp(collisionSteps, 1, 4);
    (void)impl_->physicsSystem->Update(
        deltaTime, safeCollisionSteps, impl_->tempAllocator.get(), impl_->jobSystem.get());
    syncToWorld(world);
}

void PhysicsWorld3D::syncToWorld(World3D& world) {
    if (!impl_->initialized) return;
    const JPH::BodyInterface& bodyInterface = impl_->physicsSystem->GetBodyInterface();

    for (const auto& [objectId, bodyId] : impl_->bodyIds) {
        GameObject3D* object = world.find(objectId);
        if (object == nullptr || object->body.isStatic) continue;

        JPH::RVec3 position;
        JPH::Quat rotation;
        bodyInterface.GetPositionAndRotation(bodyId, position, rotation);
        object->transform.position = {
            static_cast<float>(position.GetX()),
            static_cast<float>(position.GetY()),
            static_cast<float>(position.GetZ())
        };
        object->transform.rotation = fromJoltRotation(rotation);
        object->body.linearVelocity = fromJolt(bodyInterface.GetLinearVelocity(bodyId));
        object->body.angularVelocity = fromJolt(bodyInterface.GetAngularVelocity(bodyId));
    }
}

std::size_t PhysicsWorld3D::bodyCount() const noexcept {
    return impl_ != nullptr ? impl_->bodyIds.size() : 0;
}

bool PhysicsWorld3D::isInitialized() const noexcept {
    return impl_ != nullptr && impl_->initialized;
}

} // namespace yw
