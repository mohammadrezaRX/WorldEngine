#pragma once

#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"
#include "YourWorld/Physics/BPSNext/MergingEngine.hpp"
#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace yw::physics::bpsnext {

struct BPSDemBridgeSettings final {
    SimulationWorldSettings simulation{};
    float restitution = 0.0f;
    float staticFriction = 0.6f;
    float dynamicFriction = 0.45f;
};

enum class BPSDemBridgeError : std::uint8_t {
    None = 0U,
    InvalidSettings,
    InvalidParticleNetwork,
    MissingParticleGeometry,
    InvalidParticleMassProperties,
    BodyCreationFailed,
    BodyRemovalFailed,
    InvalidBranchResult,
    BranchLineageMismatch,
    InvalidMergeResult,
    DuplicateGeometryId,
    SimulationStepFailed,
    NetworkStateSyncFailed,
    UnknownParticle
};

struct BPSDemBridgeStepResult final {
    bool valid = false;
    BPSDemBridgeError error = BPSDemBridgeError::None;
    SimulationStepResult simulation{};
    std::size_t synchronizedBodyCount = 0U;
};

// Owns all geometry referenced by its SimulationWorld and synchronizes the
// live BPS network with DEM bodies. The DEM world is authoritative for motion
// during stepping; after a successful step, all resulting states are copied
// back to the BPS network in one transactional update.
class BPSDemBridge final {
public:
    explicit BPSDemBridge(
        const BPSDemBridgeSettings& settings = {});

    // Register the geometry for a currently active BPS particle. Geometry is
    // copied into bridge-owned storage and remains alive while a DEM body uses it.
    [[nodiscard]] bool registerParticleGeometry(
        const BPSParticleSystem& particleSystem,
        std::uint64_t particleId,
        const ParticleGeometry& geometry);

    // Static environment bodies are owned by the bridge and remain in the
    // SimulationWorld across particle-network synchronization and stepping.
    [[nodiscard]] bool registerStaticBody(
        std::uint64_t bodyId,
        const ParticleGeometry& geometry,
        const Vec3& position,
        float solidVolumeM3,
        const Quaternion& orientation = {});
    [[nodiscard]] bool removeStaticBody(std::uint64_t bodyId) noexcept;
    [[nodiscard]] std::size_t staticBodyCount() const noexcept {
        return staticGeometries_.size();
    }

    // Adopt the child geometries returned by a successful BranchingEngine
    // operation after confirming their IDs and provenance in the particle system.
    [[nodiscard]] bool adoptBranchResult(
        const BPSBranchResult& branch,
        const BPSParticleSystem& particleSystem);
    [[nodiscard]] bool adoptMergeResult(
        const BPSMergeResult& merge,
        const BPSParticleSystem& particleSystem);

    // Adds missing active bodies and removes retired bodies. Existing bodies
    // retain their current DEM motion and contact cache.
    [[nodiscard]] BPSDemBridgeError synchronize(
        const BPSParticleSystem& particleSystem);

    [[nodiscard]] BPSDemBridgeStepResult step(
        BPSParticleSystem& particleSystem,
        float timeStepSeconds);

    [[nodiscard]] bool applyImpulseAtPoint(
        std::uint64_t particleId,
        const Vec3& impulseNs,
        const Vec3& worldPoint) noexcept;

    [[nodiscard]] const SimulationBody* findBody(
        std::uint64_t particleId) const noexcept {
        return world_.findBody(particleId);
    }

    [[nodiscard]] std::size_t bodyCount() const noexcept {
        return world_.bodyCount();
    }
    [[nodiscard]] std::size_t ownedGeometryCount() const noexcept {
        return geometries_.size() + staticGeometries_.size();
    }
    [[nodiscard]] std::uint64_t frameIndex() const noexcept {
        return world_.frameIndex();
    }
    [[nodiscard]] const SimulationWorld& simulationWorld() const noexcept {
        return world_;
    }

    void clear() noexcept;

private:
    [[nodiscard]] bool validSettings() const noexcept;

    struct StaticGeometryRecord final {
        ParticleGeometry geometry{};
        Vec3 position{};
        float solidVolumeM3 = 0.0f;
        Quaternion orientation{};
    };

    BPSDemBridgeSettings settings_{};
    // These maps are declared before world_: reverse destruction order destroys
    // SimulationWorld first, while every referenced mesh is still alive.
    std::unordered_map<std::uint64_t, ParticleGeometry> geometries_;
    std::unordered_set<std::uint64_t> activeBodyIds_;
    std::unordered_map<std::uint64_t, StaticGeometryRecord> staticGeometries_;
    SimulationWorld world_;
};

} // namespace yw::physics::bpsnext
