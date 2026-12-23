#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w) &&
        std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

double quaternionLengthSquared(const Quaternion& value) noexcept {
    return static_cast<double>(value.w) * value.w +
        static_cast<double>(value.x) * value.x +
        static_cast<double>(value.y) * value.y +
        static_cast<double>(value.z) * value.z;
}

Quaternion normalized(Quaternion value) noexcept {
    const double lengthSquared = quaternionLengthSquared(value);
    if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-20) {
        return {};
    }
    const float inverseLength =
        static_cast<float>(1.0 / std::sqrt(lengthSquared));
    value.w *= inverseLength;
    value.x *= inverseLength;
    value.y *= inverseLength;
    value.z *= inverseLength;
    return value;
}

Vec3 rotateVector(
    const Vec3& value, const Quaternion& orientation) noexcept {
    const Vec3 vectorPart{
        orientation.x, orientation.y, orientation.z
    };
    const Vec3 twiceCross = yw::cross(vectorPart, value) * 2.0f;
    return value + twiceCross * orientation.w +
        yw::cross(vectorPart, twiceCross);
}

Vec3 inverseRotateVector(
    const Vec3& value, const Quaternion& orientation) noexcept {
    return rotateVector(
        value, Quaternion{
            orientation.w, -orientation.x, -orientation.y, -orientation.z
        });
}

bool validState(const BPSParticleState& state) noexcept {
    if (!finite(state.position) || !finite(state.orientation) ||
        !finite(state.linearVelocity) || !finite(state.angularMomentum) ||
        !std::isfinite(state.massKg) || state.massKg <= 0.0f ||
        !std::isfinite(state.solidVolumeM3) ||
        state.solidVolumeM3 <= 0.0f) {
        return false;
    }
    const double orientationLength =
        quaternionLengthSquared(state.orientation);
    const double density =
        static_cast<double>(state.massKg) / state.solidVolumeM3;
    return std::isfinite(orientationLength) &&
        orientationLength > 1.0e-20 &&
        std::isfinite(density);
}

bool validMaterial(const BPSDemBridgeSettings& settings) noexcept {
    return std::isfinite(settings.restitution) &&
        settings.restitution >= 0.0f && settings.restitution <= 1.0f &&
        std::isfinite(settings.staticFriction) &&
        settings.staticFriction >= 0.0f &&
        std::isfinite(settings.dynamicFriction) &&
        settings.dynamicFriction >= 0.0f &&
        settings.dynamicFriction <= settings.staticFriction;
}

bool angularVelocityFromState(
    const ParticleGeometry& geometry,
    const BPSParticleState& state,
    Vec3& angularVelocityWorld) noexcept {
    const Quaternion orientation = normalized(state.orientation);
    const GeometryMassProperties mass =
        geometry.makeMassProperties(state.massKg, state.solidVolumeM3);
    if (!mass.valid) return false;

    const Vec3 angularMomentumLocal =
        inverseRotateVector(state.angularMomentum, orientation);
    const Vec3 angularVelocityLocal =
        mass.inverseInertiaMultiply(angularMomentumLocal);
    angularVelocityWorld =
        rotateVector(angularVelocityLocal, orientation);
    return finite(angularVelocityWorld);
}

bool angularMomentumFromBody(
    const SimulationBody& body,
    Vec3& angularMomentumWorld) noexcept {
    if (body.geometry == nullptr || !body.geometry->valid() ||
        !body.motion.massProperties.valid) {
        return false;
    }

    const Quaternion orientation = normalized(body.motion.orientation);
    const Vec3 angularVelocityLocal =
        inverseRotateVector(body.motion.angularVelocity, orientation);
    const Vec3 angularMomentumLocal =
        body.motion.massProperties.angularMomentum(angularVelocityLocal);
    angularMomentumWorld =
        rotateVector(angularMomentumLocal, orientation);
    return finite(angularMomentumWorld);
}

} // namespace

BPSDemBridge::BPSDemBridge(const BPSDemBridgeSettings& settings)
    : settings_(settings), world_(settings.simulation) {
}

bool BPSDemBridge::validSettings() const noexcept {
    return validMaterial(settings_);
}

bool BPSDemBridge::registerParticleGeometry(
    const BPSParticleSystem& particleSystem,
    std::uint64_t particleId,
    const ParticleGeometry& geometry) {
    if (!validSettings() || !geometry.valid() ||
        particleSystem.findParticle(particleId) == nullptr ||
        geometries_.contains(particleId) ||
        staticGeometries_.contains(particleId)) {
        return false;
    }
    geometries_.emplace(particleId, geometry);
    return true;
}

bool BPSDemBridge::registerStaticBody(
    std::uint64_t bodyId,
    const ParticleGeometry& geometry,
    const Vec3& position,
    float solidVolumeM3,
    const Quaternion& orientation) {
    if (!validSettings() || bodyId == 0U || !geometry.valid() ||
        !finite(position) || !finite(orientation) ||
        quaternionLengthSquared(orientation) <= 1.0e-20 ||
        !std::isfinite(solidVolumeM3) || solidVolumeM3 <= 0.0f ||
        geometries_.contains(bodyId) || activeBodyIds_.contains(bodyId) ||
        staticGeometries_.contains(bodyId) || world_.findBody(bodyId) != nullptr) {
        return false;
    }

    StaticGeometryRecord record;
    record.geometry = geometry;
    record.position = position;
    record.solidVolumeM3 = solidVolumeM3;
    record.orientation = normalized(orientation);
    const auto inserted = staticGeometries_.emplace(bodyId, std::move(record));
    if (!inserted.second) return false;

    const StaticGeometryRecord& stored = inserted.first->second;
    if (!world_.addStaticBody(
            bodyId, stored.geometry, stored.position,
            stored.solidVolumeM3, stored.orientation,
            settings_.restitution, settings_.staticFriction,
            settings_.dynamicFriction)) {
        staticGeometries_.erase(inserted.first);
        return false;
    }
    return true;
}

bool BPSDemBridge::removeStaticBody(std::uint64_t bodyId) noexcept {
    const auto found = staticGeometries_.find(bodyId);
    if (found == staticGeometries_.end()) return false;
    if (!world_.removeBody(bodyId)) return false;
    staticGeometries_.erase(found);
    return true;
}

bool BPSDemBridge::adoptBranchResult(
    const BPSBranchResult& branch,
    const BPSParticleSystem& particleSystem) {
    if (!validSettings() || !branch.valid ||
        branch.error != BPSBranchError::None ||
        branch.parentId == 0U || branch.children.size() < 2U ||
        particleSystem.findParticle(branch.parentId) != nullptr ||
        particleSystem.lineage().childrenOf(branch.parentId).size() !=
            branch.children.size()) {
        return false;
    }

    std::unordered_set<std::uint64_t> pendingIds;
    pendingIds.reserve(branch.children.size());
    for (const BPSBranchChild& child : branch.children) {
        const auto parent = particleSystem.lineage().parentOf(child.id);
        const BPSNetworkParticle* active =
            particleSystem.findParticle(child.id);
        if (child.id == 0U || !child.geometry.valid() ||
            !pendingIds.insert(child.id).second ||
            geometries_.contains(child.id) ||
            staticGeometries_.contains(child.id) || active == nullptr ||
            !parent.has_value() || *parent != branch.parentId) {
            return false;
        }
    }

    geometries_.reserve(geometries_.size() + branch.children.size());
    for (const BPSBranchChild& child : branch.children) {
        geometries_.emplace(child.id, child.geometry);
    }
    return true;
}

bool BPSDemBridge::adoptMergeResult(
    const BPSMergeResult& merge,
    const BPSParticleSystem& particleSystem) {
    if (!validSettings() || !merge.valid ||
        merge.error != BPSMergeError::None ||
        merge.sourceAId == 0U || merge.sourceBId == 0U ||
        merge.sourceAId == merge.sourceBId || merge.mergedId == 0U ||
        !merge.geometry.valid() ||
        particleSystem.findParticle(merge.sourceAId) != nullptr ||
        particleSystem.findParticle(merge.sourceBId) != nullptr ||
        particleSystem.findParticle(merge.mergedId) == nullptr ||
        geometries_.contains(merge.mergedId) ||
        staticGeometries_.contains(merge.mergedId)) {
        return false;
    }

    const std::vector<std::uint64_t> parents =
        particleSystem.lineage().parentsOf(merge.mergedId);
    if (parents.size() != 2U ||
        std::find(parents.begin(), parents.end(), merge.sourceAId) ==
            parents.end() ||
        std::find(parents.begin(), parents.end(), merge.sourceBId) ==
            parents.end()) {
        return false;
    }

    geometries_.emplace(merge.mergedId, merge.geometry);
    return true;
}

BPSDemBridgeError BPSDemBridge::synchronize(
    const BPSParticleSystem& particleSystem) {
    if (!validSettings()) return BPSDemBridgeError::InvalidSettings;

    const BPSParticleNetworkStats networkStats =
        particleSystem.network().inspect();
    if (!networkStats.valid || !particleSystem.lineage().inspect()) {
        return BPSDemBridgeError::InvalidParticleNetwork;
    }

    const std::vector<std::uint64_t> desiredIds =
        particleSystem.network().particleIds();
    for (const std::uint64_t id : desiredIds) {
        const BPSNetworkParticle* particle =
            particleSystem.findParticle(id);
        if (staticGeometries_.contains(id)) {
            return BPSDemBridgeError::BodyCreationFailed;
        }
        const auto geometry = geometries_.find(id);
        if (particle == nullptr || geometry == geometries_.end()) {
            return BPSDemBridgeError::MissingParticleGeometry;
        }
        if (!validState(particle->state)) {
            return BPSDemBridgeError::InvalidParticleMassProperties;
        }
        const GeometryMassProperties mass =
            geometry->second.makeMassProperties(
                particle->state.massKg, particle->state.solidVolumeM3);
        Vec3 angularVelocity;
        if (!mass.valid || !angularVelocityFromState(
                geometry->second, particle->state, angularVelocity)) {
            return BPSDemBridgeError::InvalidParticleMassProperties;
        }
    }

    // Add all new bodies first. If one fails, only these new bodies are rolled
    // back; existing bodies and their contact persistence remain untouched.
    std::vector<std::uint64_t> addedIds;
    addedIds.reserve(desiredIds.size());
    for (const std::uint64_t id : desiredIds) {
        if (activeBodyIds_.contains(id)) {
            if (world_.findBody(id) == nullptr ||
                staticGeometries_.contains(id)) {
                for (const std::uint64_t added : addedIds) {
                    (void)world_.removeBody(added);
                }
                return BPSDemBridgeError::BodyCreationFailed;
            }
            continue;
        }

        const BPSNetworkParticle* particle =
            particleSystem.findParticle(id);
        const ParticleGeometry& geometry = geometries_.at(id);
        Vec3 angularVelocity;
        if (!angularVelocityFromState(
                geometry, particle->state, angularVelocity) ||
            !world_.addDynamicBody(
                id, geometry,
                particle->state.position,
                particle->state.massKg,
                particle->state.solidVolumeM3,
                particle->state.orientation,
                particle->state.linearVelocity,
                angularVelocity,
                settings_.restitution,
                settings_.staticFriction,
                settings_.dynamicFriction)) {
            for (const std::uint64_t added : addedIds) {
                (void)world_.removeBody(added);
            }
            return BPSDemBridgeError::BodyCreationFailed;
        }
        addedIds.push_back(id);
    }

    // Remove retired bodies only after every replacement body was created.
    std::vector<std::uint64_t> retiredIds;
    retiredIds.reserve(activeBodyIds_.size());
    for (const std::uint64_t id : activeBodyIds_) {
        if (!std::binary_search(desiredIds.begin(), desiredIds.end(), id)) {
            retiredIds.push_back(id);
        }
    }
    for (const std::uint64_t id : retiredIds) {
        if (!world_.removeBody(id)) {
            for (const std::uint64_t added : addedIds) {
                (void)world_.removeBody(added);
            }
            return BPSDemBridgeError::BodyRemovalFailed;
        }
        activeBodyIds_.erase(id);
        geometries_.erase(id);
    }

    for (const std::uint64_t id : addedIds) {
        activeBodyIds_.insert(id);
    }
    return BPSDemBridgeError::None;
}

BPSDemBridgeStepResult BPSDemBridge::step(
    BPSParticleSystem& particleSystem,
    float timeStepSeconds) {
    BPSDemBridgeStepResult result;
    result.error = synchronize(particleSystem);
    if (result.error != BPSDemBridgeError::None) return result;

    result.simulation = world_.step(timeStepSeconds);
    if (!result.simulation.valid) {
        result.error = BPSDemBridgeError::SimulationStepFailed;
        return result;
    }

    std::vector<BPSParticleSeed> updates;
    updates.reserve(activeBodyIds_.size());
    const std::vector<std::uint64_t> activeIds =
        particleSystem.network().particleIds();
    for (const std::uint64_t id : activeIds) {
        const SimulationBody* body = world_.findBody(id);
        if (body == nullptr) {
            result.error = BPSDemBridgeError::BodyCreationFailed;
            return result;
        }

        Vec3 angularMomentum;
        if (!angularMomentumFromBody(*body, angularMomentum)) {
            result.error = BPSDemBridgeError::NetworkStateSyncFailed;
            return result;
        }

        BPSParticleState state;
        state.position = body->motion.position;
        state.orientation = body->motion.orientation;
        state.linearVelocity = body->motion.linearVelocity;
        state.angularMomentum = angularMomentum;
        state.massKg = body->motion.massProperties.massKg;
        state.solidVolumeM3 = body->motion.massProperties.solidVolumeM3;
        if (!validState(state)) {
            result.error = BPSDemBridgeError::NetworkStateSyncFailed;
            return result;
        }
        updates.push_back({id, state});
    }

    if (!particleSystem.updateParticleStatesWithoutSpatialRebuild(updates)) {
        result.error = BPSDemBridgeError::NetworkStateSyncFailed;
        return result;
    }

    result.synchronizedBodyCount = activeBodyIds_.size();
    result.error = BPSDemBridgeError::None;
    result.valid = true;
    return result;
}

bool BPSDemBridge::applyImpulseAtPoint(
    std::uint64_t particleId,
    const Vec3& impulseNs,
    const Vec3& worldPoint) noexcept {
    if (!activeBodyIds_.contains(particleId)) return false;
    return world_.applyImpulseAtPoint(particleId, impulseNs, worldPoint);
}

void BPSDemBridge::clear() noexcept {
    world_.clear();
    geometries_.clear();
    activeBodyIds_.clear();
    staticGeometries_.clear();
}

} // namespace yw::physics::bpsnext
