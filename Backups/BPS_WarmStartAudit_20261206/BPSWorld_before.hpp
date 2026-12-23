#pragma once

#include "YourWorld/Math/Vec3.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

namespace yw::physics::bps {

using ParticleId = std::uint64_t;
inline constexpr std::size_t kBranchFactor = 8U;

enum class ParticleState : std::uint8_t {
    Active,
    Sleeping,
    Inactive
};

struct Material final {
    float trueDensity = 2650.0f;
    float bulkDensity = 1600.0f;
    float staticFriction = 0.72f;
    float dynamicFriction = 0.56f;
    float restitution = 0.06f;
    float normalStiffness = 180000.0f;
    float damping = 0.18f;
    float rollingResistance = 0.80f;
    float cohesion = 0.0f;
    float scaleFrictionGain = 0.012f;
};

struct InternalState final {
    float contactStress = 0.0f;
    float strain = 0.0f;
    float deformation = 0.0f;
    float stableTime = 0.0f;
    float impactEnergy = 0.0f;
    float internalEnergy = 0.0f;
    bool branchRequested = false;
};

struct Quaternion final {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Particle final {
    ParticleId id = 0;
    ParticleId parentId = 0;
    std::array<ParticleId, kBranchFactor> children{};
    std::uint8_t childCount = 0;
    std::uint32_t level = 0;

    Vec3 position{};
    Vec3 velocity{};
    Vec3 acceleration{};
    Vec3 rotation{}; // Cached XYZ Euler representation for diagnostics/tools.
    Quaternion orientation{}; // Authoritative local-to-world grain orientation.
    Vec3 angularVelocity{}; // World-space angular velocity, radians/second.

    float mass = 0.0f;
    float representedVolume = 0.0f;
    float solidVolume = 0.0f;
    float bulkDensity = 0.0f;
    float collisionRadius = 0.0f;

    Material material{};
    InternalState internal{};
    ParticleState state = ParticleState::Active;
};

struct DustParticle final {
    Vec3 position{};
    Vec3 velocity{};
    float mass = 0.0f;
    float representedVolume = 0.0f;
    float solidVolume = 0.0f;
    float radius = 0.025f;
    float age = 0.0f;
    float drag = 1.8f;
    Material material{};
};

struct SurfaceSample final {
    Vec3 position{};
    float radius = 0.0f;
};

struct CollisionPlane final {
    Vec3 point{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    float staticFriction = 0.72f;
    float dynamicFriction = 0.56f;
    float restitution = 0.0f;
};

struct Settings final {
    Vec3 gravity{0.0f, -9.81f, 0.0f};
    float fixedTimeStep = 1.0f / 120.0f;
    float spatialCellSize = 0.55f;
    float groundHeight = 0.0f;
    float sleepLinearSpeed = 0.045f;
    float sleepAngularSpeed = 0.06f;
    float sleepDelay = 0.85f;
    float mergeDelay = 1.35f;
    float branchImpulsePerMass = 1.35f;
    float maximumFrameTime = 0.10f;
    std::uint32_t maximumLevel = 5;
    std::size_t maximumActiveParticles = 16000U;
};

struct Diagnostics final {
    std::uint64_t fixedSteps = 0;
    std::uint64_t branchOperations = 0;
    std::uint64_t mergeOperations = 0;
    std::uint64_t contactCount = 0;
    std::uint64_t candidatePairs = 0;
    std::size_t activeParticles = 0;
    std::size_t sleepingParticles = 0;
    std::size_t inactiveHierarchyNodes = 0;
    std::size_t dustParticles = 0;
    float totalMass = 0.0f;
    float totalNormalContactForce = 0.0f;
    float maximumNormalContactForce = 0.0f;
    float totalTangentialContactForce = 0.0f;
    float simulationMilliseconds = 0.0f;
};

class BPSWorld final {
public:
    BPSWorld();
    explicit BPSWorld(const Settings& settings);

    void reset() noexcept;
    void createTestMound();
    [[nodiscard]] ParticleId addParticle(
        const Vec3& position,
        const Vec3& velocity,
        float mass,
        float collisionRadius,
        const Material& material = Material{});

    void step(float frameDeltaSeconds) noexcept;
    void addStaticPlane(const CollisionPlane& plane);
    void clearStaticPlanes() noexcept;
    [[nodiscard]] bool branchParticle(ParticleId parentId);
    [[nodiscard]] bool tryMergeChildren(ParticleId parentId, bool requireStable = true);
    [[nodiscard]] bool setParticleKinematics(
        ParticleId particleId, const Vec3& velocity, const Vec3& angularVelocity) noexcept;
    void applyImpulseAtPoint(const Vec3& point, const Vec3& impulse, float radius);
    [[nodiscard]] std::size_t removeMaterialInSphere(
        const Vec3& center, float radius);
    [[nodiscard]] bool raycastSurface(
        const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const noexcept;

    [[nodiscard]] bool emitDustFromParticle(
        ParticleId particleId, float massFraction, const Vec3& initialVelocity);
    void buildSurfaceSamples(std::vector<SurfaceSample>& output) const;

    [[nodiscard]] const std::vector<Particle>& particles() const noexcept { return particles_; }
    [[nodiscard]] const std::vector<DustParticle>& dustParticles() const noexcept { return dust_; }
    [[nodiscard]] const Diagnostics& diagnostics() const noexcept { return diagnostics_; }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }

    [[nodiscard]] float totalMass() const noexcept;
    [[nodiscard]] float totalRepresentedVolume() const noexcept;
    [[nodiscard]] float totalSolidVolume() const noexcept;
    [[nodiscard]] Vec3 totalLinearMomentum() const noexcept;
    [[nodiscard]] Vec3 totalAngularMomentum() const noexcept;
    [[nodiscard]] float totalKineticAndInternalEnergy() const noexcept;
    [[nodiscard]] std::size_t activeParticleCount() const noexcept;
    [[nodiscard]] std::size_t sleepingParticleCount() const noexcept;
    [[nodiscard]] std::size_t hierarchyNodeCount() const noexcept { return particles_.size(); }
    [[nodiscard]] ParticleId findSurfaceParticle(
        const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const noexcept;
    [[nodiscard]] bool validateHierarchy() const noexcept;
    [[nodiscard]] bool validateMass(float relativeTolerance = 1.0e-4f) const noexcept;
    [[nodiscard]] bool validateVolume(float relativeTolerance = 1.0e-4f) const noexcept;

private:
    struct Contact final {
        std::size_t a = 0;
        std::size_t b = 0;
        Vec3 normal{};
        Vec3 armA{};
        Vec3 armB{};
        float penetration = 0.0f;
        float contactRadiusSum = 0.0f;
        float manifoldWeight = 1.0f;
        std::uint32_t featureIndex = 0;
        float accumulatedNormalImpulse = 0.0f;
        Vec3 accumulatedTangentialImpulse{};
        Vec3 accumulatedRollingImpulse{};
    };

    struct ContactKey final {
        ParticleId first = 0;
        ParticleId second = 0;
        std::uint32_t environmentIndex = 0;
        [[nodiscard]] bool operator==(const ContactKey& other) const noexcept {
            return first == other.first && second == other.second &&
                environmentIndex == other.environmentIndex;
        }
    };

    struct ContactKeyHash final {
        [[nodiscard]] std::size_t operator()(const ContactKey& key) const noexcept;
    };

    struct ContactHistory final {
        Vec3 normal{};
        Vec3 tangentialDisplacement{};
        float normalImpulse = 0.0f;
        Vec3 tangentialImpulse{};
        Vec3 rollingImpulse{};
        std::uint64_t lastSeenStep = 0;
    };

    struct Cell final {
        int x = 0;
        int y = 0;
        int z = 0;
        [[nodiscard]] bool operator==(const Cell& other) const noexcept {
            return x == other.x && y == other.y && z == other.z;
        }
    };

    struct CellHash final {
        [[nodiscard]] std::size_t operator()(const Cell& cell) const noexcept;
    };

    [[nodiscard]] Particle* findParticle(ParticleId id) noexcept;
    [[nodiscard]] const Particle* findParticle(ParticleId id) const noexcept;
    [[nodiscard]] static float inverseMass(const Particle& particle) noexcept;
    [[nodiscard]] static float inverseInertia(const Particle& particle) noexcept;
    [[nodiscard]] static bool isLeaf(const Particle& particle) noexcept;
    [[nodiscard]] float effectiveFriction(const Particle& particle) const noexcept;

    void stepFixed(float dt) noexcept;
    void buildContacts(std::vector<Contact>& contacts) noexcept;
    void solveContacts(
        std::vector<Contact>& contacts, float dt,
        std::vector<Vec3>& forces, std::vector<Vec3>& torques) noexcept;
    void solveContactConstraints(
        std::vector<Contact>& contacts, float dt,
        bool warmStart, bool collectDiagnostics) noexcept;
    void solveEnvironmentContacts(
        float dt, std::vector<Vec3>& forces, std::vector<Vec3>& torques) noexcept;
    void solveEnvironmentContactConstraints(
        float dt, bool warmStart, bool collectDiagnostics) noexcept;
    void correctEnvironmentPenetrations() noexcept;
    void updateParticleStates(float dt) noexcept;
    void evaluateAdaptiveResolution() noexcept;
    void updateDust(float dt) noexcept;
    void refreshDiagnostics() noexcept;
    void mergeEligibleFamilies() noexcept;

    Settings settings_{};
    std::vector<Particle> particles_;
    std::vector<DustParticle> dust_;
    std::vector<CollisionPlane> environmentPlanes_;
    std::unordered_map<ParticleId, std::size_t> particleIndex_;
    std::unordered_map<ContactKey, ContactHistory, ContactKeyHash> contactHistory_;
    std::vector<Vec3> forceScratch_;
    std::vector<Vec3> torqueScratch_;
    std::uint64_t contactStep_ = 0;
    ParticleId nextParticleId_ = 1;
    double createdMassTotal_ = 0.0;
    double createdRepresentedVolumeTotal_ = 0.0;
    double createdSolidVolumeTotal_ = 0.0;
    float accumulator_ = 0.0f;
    Diagnostics diagnostics_{};
};

} // namespace yw::physics::bps
