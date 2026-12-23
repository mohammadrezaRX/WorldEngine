#include "YourWorld/Physics/BPSNext/ParticleNetwork.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>

namespace yw::physics::bpsnext {
namespace {

constexpr double kPi = 3.14159265358979323846;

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

bool validState(const BPSParticleState& state) noexcept {
    if (!finite(state.position) || !finite(state.orientation) ||
        !finite(state.linearVelocity) || !finite(state.angularMomentum) ||
        !std::isfinite(state.massKg) || state.massKg <= 0.0f ||
        !std::isfinite(state.solidVolumeM3) ||
        state.solidVolumeM3 <= 0.0f) {
        return false;
    }

    const double orientationLengthSquared =
        quaternionLengthSquared(state.orientation);
    const double density =
        static_cast<double>(state.massKg) / state.solidVolumeM3;
    return std::isfinite(orientationLengthSquared) &&
        orientationLengthSquared > 1.0e-20 &&
        std::isfinite(density) &&
        density <= std::numeric_limits<float>::max() &&
        finite(state.linearMomentumKgMPerS());
}

bool validSettings(const BPSParticleNetworkSettings& settings) noexcept {
    return std::isfinite(settings.neighborDistanceScale) &&
        settings.neighborDistanceScale > 0.0f &&
        std::isfinite(settings.skinDistanceMeters) &&
        settings.skinDistanceMeters >= 0.0f;
}

double equivalentRadius(float solidVolumeM3) noexcept {
    return std::cbrt(
        3.0 * static_cast<double>(solidVolumeM3) / (4.0 * kPi));
}

struct GridCell final {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const GridCell&) const noexcept = default;
};

struct GridCellHash final {
    std::size_t operator()(const GridCell& cell) const noexcept {
        const auto mix = [](std::uint64_t value) noexcept {
            value ^= value >> 30U;
            value *= 0xbf58476d1ce4e5b9ULL;
            value ^= value >> 27U;
            value *= 0x94d049bb133111ebULL;
            value ^= value >> 31U;
            return value;
        };
        const std::uint64_t x = mix(static_cast<std::uint64_t>(cell.x));
        const std::uint64_t y = mix(static_cast<std::uint64_t>(cell.y));
        const std::uint64_t z = mix(static_cast<std::uint64_t>(cell.z));
        return static_cast<std::size_t>(
            x ^ (y + 0x9e3779b97f4a7c15ULL + (x << 6U) + (x >> 2U)) ^
            (z + 0x517cc1b727220a95ULL + (y << 6U) + (y >> 2U)));
    }
};

bool toCellCoordinate(
    const Vec3& position, double cellSize, GridCell& output) noexcept {
    if (!finite(position) || !std::isfinite(cellSize) || cellSize <= 0.0) {
        return false;
    }
    const auto convert = [cellSize](float component, std::int64_t& value) {
        const double coordinate = std::floor(
            static_cast<double>(component) / cellSize);
        constexpr double low =
            static_cast<double>(std::numeric_limits<std::int64_t>::min()) + 2.0;
        constexpr double high =
            static_cast<double>(std::numeric_limits<std::int64_t>::max()) - 2.0;
        if (!std::isfinite(coordinate) || coordinate < low ||
            coordinate > high) {
            return false;
        }
        value = static_cast<std::int64_t>(coordinate);
        return true;
    };
    return convert(position.x, output.x) &&
        convert(position.y, output.y) &&
        convert(position.z, output.z);
}

} // namespace

BPSParticleNetwork::BPSParticleNetwork(
    const BPSParticleNetworkSettings& settings)
    : settings_(settings) {
}

std::size_t BPSParticleNetwork::indexOf(
    std::uint64_t id) const noexcept {
    const auto found = indexById_.find(id);
    return found == indexById_.end() ? particles_.size() : found->second;
}

bool BPSParticleNetwork::addParticle(
    std::uint64_t id, const BPSParticleState& state) {
    return addParticles({BPSParticleSeed{id, state}});
}

bool BPSParticleNetwork::addParticles(
    const std::vector<BPSParticleSeed>& particles) {
    if (!validSettings(settings_)) return false;

    std::unordered_set<std::uint64_t> pendingIds;
    pendingIds.reserve(particles.size());
    for (const BPSParticleSeed& seed : particles) {
        if (seed.id == 0U || indexById_.contains(seed.id) ||
            !pendingIds.insert(seed.id).second || !validState(seed.state)) {
            return false;
        }
    }

    particles_.reserve(particles_.size() + particles.size());
    indexById_.reserve(indexById_.size() + particles.size());
    for (const BPSParticleSeed& seed : particles) {
        BPSNetworkParticle particle;
        particle.id = seed.id;
        particle.state = seed.state;
        particle.state.orientation = normalized(particle.state.orientation);
        const std::size_t index = particles_.size();
        particles_.push_back(std::move(particle));
        indexById_.emplace(seed.id, index);
    }
    return true;
}

bool BPSParticleNetwork::updateState(
    std::uint64_t id, const BPSParticleState& state) {
    return updateStates({BPSParticleSeed{id, state}});
}

bool BPSParticleNetwork::updateStates(
    const std::vector<BPSParticleSeed>& updates) {
    if (updates.empty()) return true;

    std::unordered_set<std::uint64_t> updatedIds;
    updatedIds.reserve(updates.size());
    for (const BPSParticleSeed& update : updates) {
        if (update.id == 0U || indexOf(update.id) >= particles_.size() ||
            !updatedIds.insert(update.id).second ||
            !validState(update.state)) {
            return false;
        }
    }

    BPSParticleNetwork candidate = *this;
    for (const BPSParticleSeed& update : updates) {
        const std::size_t index = candidate.indexOf(update.id);
        candidate.particles_[index].state = update.state;
        candidate.particles_[index].state.orientation =
            normalized(candidate.particles_[index].state.orientation);
    }
    if (!candidate.rebuildSpatialLinks()) return false;
    *this = std::move(candidate);
    return true;
}

bool BPSParticleNetwork::updateStatesWithoutSpatialRebuild(
    const std::vector<BPSParticleSeed>& updates) {
    if (updates.empty()) return true;

    std::unordered_set<std::uint64_t> updatedIds;
    updatedIds.reserve(updates.size());
    for (const BPSParticleSeed& update : updates) {
        if (update.id == 0U || indexOf(update.id) >= particles_.size() ||
            !updatedIds.insert(update.id).second ||
            !validState(update.state)) {
            return false;
        }
    }

    // The DEM bridge synchronizes every fixed substep. Avoid copying the
    // complete graph and rebuilding its spatial hash on this hot path.
    for (const BPSParticleSeed& update : updates) {
        const std::size_t index = indexOf(update.id);
        particles_[index].state = update.state;
        particles_[index].state.orientation =
            normalized(particles_[index].state.orientation);
    }
    return true;
}

bool BPSParticleNetwork::removeParticle(std::uint64_t id) noexcept {
    const std::size_t index = indexOf(id);
    if (index >= particles_.size()) return false;

    for (BPSNetworkParticle& particle : particles_) {
        auto& neighbors = particle.neighborIds;
        neighbors.erase(
            std::remove(neighbors.begin(), neighbors.end(), id),
            neighbors.end());
    }

    particles_.erase(particles_.begin() + static_cast<std::ptrdiff_t>(index));
    indexById_.erase(id);
    for (std::size_t i = index; i < particles_.size(); ++i) {
        indexById_[particles_[i].id] = i;
    }
    return true;
}

bool BPSParticleNetwork::connect(
    std::uint64_t idA, std::uint64_t idB) {
    if (idA == idB) return false;
    const std::size_t indexA = indexOf(idA);
    const std::size_t indexB = indexOf(idB);
    if (indexA >= particles_.size() || indexB >= particles_.size()) {
        return false;
    }

    auto insertSorted = [](std::vector<std::uint64_t>& values,
                           std::uint64_t value) {
        const auto position = std::lower_bound(values.begin(), values.end(), value);
        if (position == values.end() || *position != value) {
            values.insert(position, value);
        }
    };
    insertSorted(particles_[indexA].neighborIds, idB);
    insertSorted(particles_[indexB].neighborIds, idA);
    return true;
}

bool BPSParticleNetwork::disconnect(
    std::uint64_t idA, std::uint64_t idB) noexcept {
    if (idA == idB) return false;
    const std::size_t indexA = indexOf(idA);
    const std::size_t indexB = indexOf(idB);
    if (indexA >= particles_.size() || indexB >= particles_.size()) {
        return false;
    }

    auto eraseValue = [](std::vector<std::uint64_t>& values,
                         std::uint64_t value) {
        values.erase(
            std::remove(values.begin(), values.end(), value), values.end());
    };
    eraseValue(particles_[indexA].neighborIds, idB);
    eraseValue(particles_[indexB].neighborIds, idA);
    return true;
}

bool BPSParticleNetwork::rebuildSpatialLinks() {
    return rebuildSpatialLinks(settings_);
}

bool BPSParticleNetwork::rebuildSpatialLinks(
    const BPSParticleNetworkSettings& settings) {
    if (!validSettings(settings)) return false;
    if (particles_.empty()) {
        settings_ = settings;
        return true;
    }

    double maximumRadius = 0.0;
    for (const BPSNetworkParticle& particle : particles_) {
        if (!validState(particle.state)) return false;
        maximumRadius = std::max(
            maximumRadius, equivalentRadius(particle.state.solidVolumeM3));
    }

    const double maximumReach =
        2.0 * maximumRadius * settings.neighborDistanceScale +
        settings.skinDistanceMeters;
    const double cellSize = std::max(maximumReach, 1.0e-9);
    std::vector<GridCell> particleCells(particles_.size());
    std::unordered_map<GridCell, std::vector<std::size_t>, GridCellHash> grid;
    grid.reserve(particles_.size() * 2U);

    for (std::size_t i = 0U; i < particles_.size(); ++i) {
        if (!toCellCoordinate(
                particles_[i].state.position, cellSize, particleCells[i])) {
            return false;
        }
        grid[particleCells[i]].push_back(i);
    }

    std::vector<std::vector<std::uint64_t>> newNeighbors(particles_.size());
    for (std::size_t i = 0U; i < particles_.size(); ++i) {
        const GridCell center = particleCells[i];
        const double radiusA = equivalentRadius(
            particles_[i].state.solidVolumeM3);

        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const GridCell cell{
                        center.x + dx, center.y + dy, center.z + dz
                    };
                    const auto bucket = grid.find(cell);
                    if (bucket == grid.end()) continue;

                    for (const std::size_t j : bucket->second) {
                        if (j <= i) continue;
                        const Vec3& positionA = particles_[i].state.position;
                        const Vec3& positionB = particles_[j].state.position;
                        const double deltaX =
                            static_cast<double>(positionB.x) - positionA.x;
                        const double deltaY =
                            static_cast<double>(positionB.y) - positionA.y;
                        const double deltaZ =
                            static_cast<double>(positionB.z) - positionA.z;
                        const double distanceSquared =
                            deltaX * deltaX + deltaY * deltaY +
                            deltaZ * deltaZ;
                        const double radiusB = equivalentRadius(
                            particles_[j].state.solidVolumeM3);
                        const double reach =
                            settings.neighborDistanceScale *
                                (radiusA + radiusB) +
                            settings.skinDistanceMeters;
                        if (distanceSquared <= reach * reach) {
                            newNeighbors[i].push_back(particles_[j].id);
                            newNeighbors[j].push_back(particles_[i].id);
                        }
                    }
                }
            }
        }
    }

    for (std::size_t i = 0U; i < particles_.size(); ++i) {
        std::sort(newNeighbors[i].begin(), newNeighbors[i].end());
        particles_[i].neighborIds = std::move(newNeighbors[i]);
    }
    settings_ = settings;
    return true;
}

bool BPSParticleNetwork::replaceWithChildren(
    std::uint64_t parentId,
    const std::vector<BPSParticleSeed>& children) {
    if (indexOf(parentId) >= particles_.size() || children.size() < 2U) {
        return false;
    }

    BPSParticleNetwork candidate = *this;
    if (!candidate.removeParticle(parentId) ||
        !candidate.addParticles(children) ||
        !candidate.rebuildSpatialLinks()) {
        return false;
    }
    *this = std::move(candidate);
    return true;
}

bool BPSParticleNetwork::replaceWithMerged(
    std::uint64_t sourceAId, std::uint64_t sourceBId,
    const BPSParticleSeed& mergedParticle) {
    if (sourceAId == sourceBId || mergedParticle.id == 0U ||
        mergedParticle.id == sourceAId ||
        mergedParticle.id == sourceBId ||
        indexOf(sourceAId) >= particles_.size() ||
        indexOf(sourceBId) >= particles_.size() ||
        indexById_.contains(mergedParticle.id)) {
        return false;
    }

    BPSParticleNetwork candidate = *this;
    if (!candidate.removeParticle(sourceAId) ||
        !candidate.removeParticle(sourceBId) ||
        !candidate.addParticles({mergedParticle}) ||
        !candidate.rebuildSpatialLinks()) {
        return false;
    }
    *this = std::move(candidate);
    return true;
}

const BPSNetworkParticle* BPSParticleNetwork::findParticle(
    std::uint64_t id) const noexcept {
    const std::size_t index = indexOf(id);
    return index < particles_.size() ? &particles_[index] : nullptr;
}

std::vector<std::uint64_t> BPSParticleNetwork::particleIds() const {
    std::vector<std::uint64_t> result;
    result.reserve(particles_.size());
    for (const BPSNetworkParticle& particle : particles_) {
        result.push_back(particle.id);
    }
    std::sort(result.begin(), result.end());
    return result;
}

std::vector<std::uint64_t> BPSParticleNetwork::neighborsOf(
    std::uint64_t id) const {
    const BPSNetworkParticle* particle = findParticle(id);
    return particle == nullptr
        ? std::vector<std::uint64_t>{}
        : particle->neighborIds;
}

std::size_t BPSParticleNetwork::linkCount() const noexcept {
    std::size_t degreeSum = 0U;
    for (const BPSNetworkParticle& particle : particles_) {
        degreeSum += particle.neighborIds.size();
    }
    return degreeSum / 2U;
}

BPSParticleNetworkStats BPSParticleNetwork::inspect() const {
    BPSParticleNetworkStats result;
    result.particleCount = particles_.size();

    const auto fail = [&result](
        BPSParticleNetworkError error, std::uint64_t id) {
        result.valid = false;
        result.error = error;
        result.errorParticleId = id;
        return result;
    };

    if (indexById_.size() != particles_.size()) {
        return fail(BPSParticleNetworkError::DuplicateParticleId, 0U);
    }
    if (!validSettings(settings_)) {
        return fail(BPSParticleNetworkError::InvalidSettings, 0U);
    }

    std::size_t degreeSum = 0U;
    for (std::size_t i = 0U; i < particles_.size(); ++i) {
        const BPSNetworkParticle& particle = particles_[i];
        const auto indexed = indexById_.find(particle.id);
        if (particle.id == 0U || indexed == indexById_.end() ||
            indexed->second != i) {
            return fail(BPSParticleNetworkError::InvalidParticleId, particle.id);
        }
        if (!validState(particle.state)) {
            return fail(
                BPSParticleNetworkError::InvalidParticleState, particle.id);
        }

        degreeSum += particle.neighborIds.size();
        if (particle.neighborIds.empty()) ++result.isolatedParticleCount;
        result.maximumNeighborCount = std::max(
            result.maximumNeighborCount, particle.neighborIds.size());

        std::uint64_t previousId = 0U;
        for (const std::uint64_t neighborId : particle.neighborIds) {
            if (neighborId == particle.id) {
                return fail(BPSParticleNetworkError::SelfLink, particle.id);
            }
            if (neighborId <= previousId) {
                return fail(
                    BPSParticleNetworkError::DuplicateNeighbor, particle.id);
            }
            previousId = neighborId;
            const BPSNetworkParticle* neighbor = findParticle(neighborId);
            if (neighbor == nullptr) {
                return fail(
                    BPSParticleNetworkError::MissingNeighbor, particle.id);
            }
            if (!std::binary_search(
                    neighbor->neighborIds.begin(),
                    neighbor->neighborIds.end(), particle.id)) {
                return fail(
                    BPSParticleNetworkError::AsymmetricLink, particle.id);
            }
        }
    }

    result.undirectedLinkCount = degreeSum / 2U;
    result.valid = true;
    result.error = BPSParticleNetworkError::None;
    return result;
}

void BPSParticleNetwork::clear() noexcept {
    particles_.clear();
    indexById_.clear();
}

} // namespace yw::physics::bpsnext
