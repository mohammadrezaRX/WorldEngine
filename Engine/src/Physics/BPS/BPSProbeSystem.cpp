#include "YourWorld/Physics/BPS/BPSProbeSystem.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace yw::physics::bps {
namespace {

constexpr std::size_t kMaximumAnchorCount = 10U;
constexpr std::size_t kMaximumActiveProbeCount = 512U;

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

bool validSeed(const BPSProbeSeed& seed) noexcept {
    return seed.id != 0U &&
        finite(seed.position) &&
        std::isfinite(seed.influenceRadiusMeters) &&
        seed.influenceRadiusMeters > 0.0f;
}

float saturate(float value) noexcept {
    return std::clamp(value, 0.0f, 1.0f);
}

double distanceSquared(const Vec3& a, const Vec3& b) noexcept {
    const double x = static_cast<double>(a.x) - b.x;
    const double y = static_cast<double>(a.y) - b.y;
    const double z = static_cast<double>(a.z) - b.z;
    return x * x + y * y + z * z;
}

} // namespace

BPSProbeSystem::BPSProbeSystem(const BPSProbeSystemSettings& settings)
    : settings_(settings) {
}

bool BPSProbeSystem::validSettings() const noexcept {
    return settings_.minimumAnchorCount >= 4U &&
        settings_.maximumAnchorCount >= settings_.minimumAnchorCount &&
        settings_.maximumAnchorCount <= kMaximumAnchorCount &&
        settings_.maximumActiveProbes >= settings_.maximumAnchorCount &&
        settings_.maximumActiveProbes <= kMaximumActiveProbeCount &&
        settings_.maximumNeighborsPerProbe >= 2U &&
        settings_.maximumNeighborsPerProbe < settings_.maximumActiveProbes &&
        std::isfinite(settings_.maximumConnectionDistanceMeters) &&
        settings_.maximumConnectionDistanceMeters > 0.0f &&
        std::isfinite(settings_.normalImpulseForFullActivityNs) &&
        settings_.normalImpulseForFullActivityNs > 0.0f &&
        std::isfinite(settings_.tangentialImpulseForFullActivityNs) &&
        settings_.tangentialImpulseForFullActivityNs > 0.0f &&
        std::isfinite(settings_.activityDecayPerSecond) &&
        settings_.activityDecayPerSecond > 0.0f &&
        std::isfinite(settings_.neighborInfluence) &&
        settings_.neighborInfluence >= 0.0f &&
        settings_.neighborInfluence <= 1.0f &&
        std::isfinite(settings_.stableActivityThreshold) &&
        settings_.stableActivityThreshold >= 0.0f &&
        settings_.stableActivityThreshold < 1.0f &&
        std::isfinite(settings_.displacementForFullActivityMeters) &&
        settings_.displacementForFullActivityMeters > 0.0f &&
        std::isfinite(settings_.stableDurationSeconds) &&
        settings_.stableDurationSeconds > 0.0f;
}

std::size_t BPSProbeSystem::indexOf(ProbeId id) const noexcept {
    const auto found = std::find_if(
        probes_.begin(), probes_.end(),
        [id](const BPSProbeNode& probe) { return probe.id == id; });
    return found == probes_.end()
        ? probes_.size()
        : static_cast<std::size_t>(found - probes_.begin());
}

bool BPSProbeSystem::rebuildLinks(
    std::vector<BPSProbeNode>& probes) const {
    struct CandidateEdge final {
        std::size_t a = 0U;
        std::size_t b = 0U;
        double distanceSquared = 0.0;
    };

    for (BPSProbeNode& probe : probes) {
        probe.neighborIds.clear();
    }
    if (probes.size() < 2U) return true;

    const std::size_t count = probes.size();
    const double maximumDistanceSquared =
        static_cast<double>(settings_.maximumConnectionDistanceMeters) *
        settings_.maximumConnectionDistanceMeters;
    std::vector<CandidateEdge> candidates;
    candidates.reserve(count * (count - 1U) / 2U);

    for (std::size_t i = 0U; i < count; ++i) {
        for (std::size_t j = i + 1U; j < count; ++j) {
            candidates.push_back({
                i, j, distanceSquared(probes[i].position, probes[j].position)
            });
        }
    }
    std::sort(candidates.begin(), candidates.end(),
        [](const CandidateEdge& a, const CandidateEdge& b) {
            if (a.distanceSquared != b.distanceSquared) {
                return a.distanceSquared < b.distanceSquared;
            }
            if (a.a != b.a) return a.a < b.a;
            return a.b < b.b;
        });

    // First build local links under the configured degree limit.
    std::vector<std::size_t> degree(count, 0U);
    for (const CandidateEdge& edge : candidates) {
        if (edge.distanceSquared > maximumDistanceSquared) break;
        if (degree[edge.a] >= settings_.maximumNeighborsPerProbe ||
            degree[edge.b] >= settings_.maximumNeighborsPerProbe) {
            continue;
        }
        probes[edge.a].neighborIds.push_back(probes[edge.b].id);
        probes[edge.b].neighborIds.push_back(probes[edge.a].id);
        ++degree[edge.a];
        ++degree[edge.b];
    }

    // Local K-neighborhoods can still form disconnected islands. Connect the
    // islands by their shortest available inter-component edge. A single
    // additional degree is reserved for this structural bridge; ordinary
    // local links continue to obey maximumNeighborsPerProbe.
    std::vector<std::size_t> parent(count);
    for (std::size_t i = 0U; i < count; ++i) parent[i] = i;
    const auto findRoot = [&parent](std::size_t node) {
        while (parent[node] != node) {
            parent[node] = parent[parent[node]];
            node = parent[node];
        }
        return node;
    };
    std::size_t componentCount = count;
    for (std::size_t i = 0U; i < count; ++i) {
        for (const ProbeId neighborId : probes[i].neighborIds) {
            const auto neighbor = std::find_if(
                probes.begin(), probes.end(),
                [neighborId](const BPSProbeNode& candidate) {
                    return candidate.id == neighborId;
                });
            if (neighbor == probes.end()) return false;
            const std::size_t j = static_cast<std::size_t>(
                neighbor - probes.begin());
            std::size_t rootA = findRoot(i);
            std::size_t rootB = findRoot(j);
            if (rootA != rootB) {
                parent[rootB] = rootA;
                --componentCount;
            }
        }
    }

    const std::size_t bridgeDegreeLimit =
        settings_.maximumNeighborsPerProbe + 1U;
    while (componentCount > 1U) {
        std::size_t bestEdge = candidates.size();
        unsigned bestOverflow = std::numeric_limits<unsigned>::max();
        double bestDistance = std::numeric_limits<double>::max();

        for (std::size_t edgeIndex = 0U;
             edgeIndex < candidates.size(); ++edgeIndex) {
            const CandidateEdge& edge = candidates[edgeIndex];
            if (degree[edge.a] >= bridgeDegreeLimit ||
                degree[edge.b] >= bridgeDegreeLimit) {
                continue;
            }
            if (findRoot(edge.a) == findRoot(edge.b)) continue;

            const unsigned overflow =
                static_cast<unsigned>(
                    degree[edge.a] >= settings_.maximumNeighborsPerProbe) +
                static_cast<unsigned>(
                    degree[edge.b] >= settings_.maximumNeighborsPerProbe);
            if (overflow < bestOverflow ||
                (overflow == bestOverflow &&
                 edge.distanceSquared < bestDistance)) {
                bestEdge = edgeIndex;
                bestOverflow = overflow;
                bestDistance = edge.distanceSquared;
            }
        }

        if (bestEdge >= candidates.size()) return false;
        const CandidateEdge& edge = candidates[bestEdge];
        probes[edge.a].neighborIds.push_back(probes[edge.b].id);
        probes[edge.b].neighborIds.push_back(probes[edge.a].id);
        ++degree[edge.a];
        ++degree[edge.b];

        const std::size_t rootA = findRoot(edge.a);
        const std::size_t rootB = findRoot(edge.b);
        if (rootA != rootB) {
            parent[rootB] = rootA;
            --componentCount;
        }
    }

    for (BPSProbeNode& probe : probes) {
        std::sort(probe.neighborIds.begin(), probe.neighborIds.end());
        probe.neighborIds.erase(
            std::unique(probe.neighborIds.begin(), probe.neighborIds.end()),
            probe.neighborIds.end());
    }
    return true;
}

bool BPSProbeSystem::initializeAnchors(
    const std::vector<BPSProbeSeed>& anchors) {
    if (!validSettings()) return false;
    if (initialized_) return false;
    if (anchors.size() < settings_.minimumAnchorCount ||
        anchors.size() > settings_.maximumAnchorCount) {
        return false;
    }

    std::unordered_set<ProbeId> ids;
    ids.reserve(anchors.size());
    std::vector<BPSProbeNode> candidate;
    candidate.reserve(anchors.size());
    for (const BPSProbeSeed& seed : anchors) {
        if (!validSeed(seed) || !seed.anchor ||
            !ids.insert(seed.id).second) {
            return false;
        }
        BPSProbeNode probe;
        probe.id = seed.id;
        probe.position = seed.position;
        probe.anchor = true;
        probe.influenceRadiusMeters = seed.influenceRadiusMeters;
        candidate.push_back(std::move(probe));
    }

    if (!rebuildLinks(candidate)) return false;
    probes_ = std::move(candidate);
    initialized_ = true;
    stableSeconds_ = 0.0f;
    state_ = ProbeLifecycleState::Monitoring;
    return true;
}

bool BPSProbeSystem::addBranchProbes(
    const std::vector<BPSProbeSeed>& branches) {
    if (!initialized_ || !validSettings()) return false;
    if (branches.empty()) return true;
    if (branches.size() > settings_.maximumActiveProbes -
            std::min(settings_.maximumActiveProbes, probes_.size())) {
        return false;
    }

    std::unordered_set<ProbeId> ids;
    ids.reserve(probes_.size() + branches.size());
    for (const BPSProbeNode& probe : probes_) ids.insert(probe.id);

    std::vector<BPSProbeNode> candidate = probes_;
    candidate.reserve(candidate.size() + branches.size());
    for (const BPSProbeSeed& seed : branches) {
        if (!validSeed(seed) || seed.anchor ||
            !ids.insert(seed.id).second) {
            return false;
        }
        BPSProbeNode probe;
        probe.id = seed.id;
        probe.position = seed.position;
        probe.anchor = false;
        probe.influenceRadiusMeters = seed.influenceRadiusMeters;
        candidate.push_back(std::move(probe));
    }

    if (!rebuildLinks(candidate)) return false;
    probes_ = std::move(candidate);
    stableSeconds_ = 0.0f;
    state_ = ProbeLifecycleState::Branching;
    return true;
}


bool BPSProbeSystem::updateProbePosition(
    ProbeId id, const Vec3& observedMaterialPosition) {
    return updateObservedPositions({BPSProbePositionUpdate{
        id, observedMaterialPosition
    }});
}

bool BPSProbeSystem::updateObservedPositions(
    const std::vector<BPSProbePositionUpdate>& updates) {
    if (!initialized_ || !validSettings()) return false;
    if (updates.empty()) return true;

    std::unordered_map<ProbeId, std::size_t> indices;
    indices.reserve(probes_.size());
    for (std::size_t i = 0U; i < probes_.size(); ++i) {
        indices.emplace(probes_[i].id, i);
    }

    std::unordered_set<ProbeId> updatedIds;
    updatedIds.reserve(updates.size());
    std::vector<BPSProbeNode> candidate = probes_;
    bool changed = false;
    bool meaningfulMotion = false;

    for (const BPSProbePositionUpdate& update : updates) {
        if (update.id == 0U || !finite(update.observedMaterialPosition) ||
            !updatedIds.insert(update.id).second) {
            return false;
        }
        const auto found = indices.find(update.id);
        if (found == indices.end()) return false;

        BPSProbeNode& probe = candidate[found->second];
        const Vec3 displacement =
            update.observedMaterialPosition - probe.position;
        const float distance = displacement.length();
        if (!std::isfinite(distance)) return false;
        if (distance <= 1.0e-6f) continue;

        probe.position = update.observedMaterialPosition;
        probe.pendingDisplacement += displacement;
        const float accumulatedDistance = probe.pendingDisplacement.length();
        if (!std::isfinite(accumulatedDistance)) return false;
        const float displacementActivity = saturate(
            accumulatedDistance / settings_.displacementForFullActivityMeters);
        if (displacementActivity > settings_.stableActivityThreshold) {
            probe.activity = std::max(probe.activity, displacementActivity);
            probe.motionSignal =
                probe.pendingDisplacement.normalized() * probe.activity;
            probe.pendingDisplacement = {};
            meaningfulMotion = true;
        }
        // Sub-threshold position drift still tracks the material surface and
        // accumulates its net displacement. Slow motion therefore eventually
        // activates the guide once the cumulative movement crosses the threshold.
        changed = true;
    }

    if (!changed) return true;
    if (!rebuildLinks(candidate)) return false;
    probes_ = std::move(candidate);
    if (meaningfulMotion) {
        stableSeconds_ = 0.0f;
        state_ = ProbeLifecycleState::Activated;
    }
    return true;
}

bool BPSProbeSystem::observeImpact(const BPSProbeImpact& impact) {
    if (!initialized_ ||
        !finite(impact.position) ||
        !std::isfinite(impact.normalImpulseNs) ||
        impact.normalImpulseNs < 0.0f ||
        !std::isfinite(impact.tangentialImpulseNs) ||
        impact.tangentialImpulseNs < 0.0f ||
        !std::isfinite(impact.influenceRadiusMeters) ||
        impact.influenceRadiusMeters <= 0.0f ||
        !finite(impact.direction) ||
        !std::isfinite(impact.direction.lengthSquared()) ||
        impact.direction.lengthSquared() <= 1.0e-8f ||
        impact.contactCount == 0U) {
        return false;
    }

    const float normalSignal = saturate(
        impact.normalImpulseNs / settings_.normalImpulseForFullActivityNs);
    const float tangentialSignal = saturate(
        impact.tangentialImpulseNs /
        settings_.tangentialImpulseForFullActivityNs);
    const float sourceActivity = std::max(normalSignal, tangentialSignal);
    if (sourceActivity <= 0.0f) return true;
    const Vec3 sourceDirection = impact.direction.normalized();

    const double radiusSquared =
        static_cast<double>(impact.influenceRadiusMeters) *
        impact.influenceRadiusMeters;
    for (BPSProbeNode& probe : probes_) {
        const double distance = distanceSquared(
            probe.position, impact.position);
        const float influence = static_cast<float>(
            std::exp(-0.5 * distance / radiusSquared));
        const float weightedActivity = sourceActivity * influence;
        probe.activity = std::max(probe.activity, weightedActivity);
        probe.normalImpulseNs = std::max(
            probe.normalImpulseNs,
            impact.normalImpulseNs * influence);
        probe.tangentialImpulseNs = std::max(
            probe.tangentialImpulseNs,
            impact.tangentialImpulseNs * influence);
        const Vec3 incomingMotion = sourceDirection * weightedActivity;
        const Vec3 combinedMotion = probe.motionSignal + incomingMotion;
        const float combinedLength = combinedMotion.length();
        probe.motionSignal = combinedLength > 1.0f
            ? combinedMotion / combinedLength
            : combinedMotion;
        if (weightedActivity > 0.05f) {
            probe.contactCount = std::max(
                probe.contactCount, impact.contactCount);
        }
    }

    stableSeconds_ = 0.0f;
    state_ = ProbeLifecycleState::Activated;
    return true;
}

bool BPSProbeSystem::update(
    float deltaTimeSeconds, bool materialStable) {
    if (!initialized_ || !std::isfinite(deltaTimeSeconds) ||
        deltaTimeSeconds < 0.0f || deltaTimeSeconds > 1.0f) {
        return false;
    }
    if (deltaTimeSeconds == 0.0f) return false;

    std::vector<float> nextActivity(probes_.size(), 0.0f);
    std::vector<Vec3> nextMotion(probes_.size());
    const float decay = std::exp(
        -settings_.activityDecayPerSecond * deltaTimeSeconds);
    float maximumNextActivity = 0.0f;

    for (std::size_t i = 0U; i < probes_.size(); ++i) {
        const BPSProbeNode& probe = probes_[i];
        double weightedNeighborActivity = 0.0;
        Vec3 weightedNeighborMotion{};
        double totalWeight = 0.0;
        for (const ProbeId neighborId : probe.neighborIds) {
            const std::size_t neighborIndex = indexOf(neighborId);
            if (neighborIndex >= probes_.size()) return false;
            const double distance = std::sqrt(std::max(
                distanceSquared(probe.position,
                                probes_[neighborIndex].position),
                1.0e-8));
            const double normalizedDistance =
                distance / settings_.maximumConnectionDistanceMeters;
            const double spatialAttenuation =
                std::exp(-0.5 * normalizedDistance * normalizedDistance);
            const double weight =
                spatialAttenuation / std::max(distance, 0.05);
            weightedNeighborActivity +=
                probes_[neighborIndex].activity * weight;
            weightedNeighborMotion +=
                probes_[neighborIndex].motionSignal * static_cast<float>(weight);
            totalWeight += weight;
        }
        const float neighborAverage = totalWeight > 0.0
            ? static_cast<float>(weightedNeighborActivity / totalWeight)
            : probe.activity;
        const Vec3 neighborMotionAverage = totalWeight > 0.0
            ? weightedNeighborMotion / static_cast<float>(totalWeight)
            : probe.motionSignal;
        // The total spatial weight controls the effective neighbor blend.
        // Long inter-component bridge links preserve graph connectivity but
        // must not spread a local impact across the whole mound in one step.
        const float effectiveNeighborInfluence =
            settings_.neighborInfluence *
            saturate(static_cast<float>(totalWeight));
        const Vec3 normalizedMotionResponse =
            probe.motionSignal * (1.0f - effectiveNeighborInfluence) +
            neighborMotionAverage * effectiveNeighborInfluence;
        const float normalizedResponse =
            probe.activity * (1.0f - effectiveNeighborInfluence) +
            neighborAverage * effectiveNeighborInfluence;
        nextActivity[i] = saturate(normalizedResponse * decay);
        nextMotion[i] = normalizedMotionResponse * decay;
        maximumNextActivity = std::max(
            maximumNextActivity, nextActivity[i]);
    }

    for (std::size_t i = 0U; i < probes_.size(); ++i) {
        BPSProbeNode& probe = probes_[i];
        probe.activity = nextActivity[i];
        probe.motionSignal = nextMotion[i];
        probe.normalImpulseNs *= decay;
        probe.tangentialImpulseNs *= decay;
        if (probe.activity < 0.005f) probe.contactCount = 0U;
    }

    const bool settled =
        materialStable &&
        maximumNextActivity <= settings_.stableActivityThreshold;
    if (settled) {
        stableSeconds_ += deltaTimeSeconds;
        state_ = branchCount() > 0U
            ? ProbeLifecycleState::Settling
            : ProbeLifecycleState::Stable;
    } else {
        stableSeconds_ = 0.0f;
        state_ = maximumNextActivity > settings_.stableActivityThreshold
            ? ProbeLifecycleState::ActiveSimulation
            : ProbeLifecycleState::Monitoring;
    }

    if (stableSeconds_ >= settings_.stableDurationSeconds &&
        branchCount() > 0U) {
        if (!pruneTemporaryBranches()) return false;
        state_ = ProbeLifecycleState::Stable;
        stableSeconds_ = 0.0f;
        return true;
    }
    return false;
}

bool BPSProbeSystem::pruneTemporaryBranches() {
    // Keep the lifecycle invariant true even for direct API callers: temporary
    // guides may be retired only after the externally observed material is
    // stable and the BPS quiet-time window has fully elapsed.
    if (!initialized_ ||
        state_ != ProbeLifecycleState::Settling ||
        stableSeconds_ < settings_.stableDurationSeconds) return false;
    std::vector<BPSProbeNode> anchors;
    anchors.reserve(anchorCount());
    for (const BPSProbeNode& probe : probes_) {
        if (probe.anchor) {
            BPSProbeNode retained = probe;
            retained.activity = 0.0f;
            retained.normalImpulseNs = 0.0f;
            retained.tangentialImpulseNs = 0.0f;
            retained.motionSignal = {};
            retained.pendingDisplacement = {};
            retained.contactCount = 0U;
            anchors.push_back(std::move(retained));
        }
    }
    if (anchors.size() < settings_.minimumAnchorCount ||
        anchors.size() > settings_.maximumAnchorCount) {
        return false;
    }
    if (!rebuildLinks(anchors)) return false;
    probes_ = std::move(anchors);
    stableSeconds_ = 0.0f;
    state_ = ProbeLifecycleState::Stable;
    return true;
}

void BPSProbeSystem::clearActivity() noexcept {
    for (BPSProbeNode& probe : probes_) {
        probe.activity = 0.0f;
        probe.normalImpulseNs = 0.0f;
        probe.tangentialImpulseNs = 0.0f;
        probe.motionSignal = {};
        probe.pendingDisplacement = {};
        probe.contactCount = 0U;
    }
    stableSeconds_ = 0.0f;
    state_ = initialized_
        ? ProbeLifecycleState::Monitoring
        : ProbeLifecycleState::Dormant;
}

void BPSProbeSystem::clear() noexcept {
    probes_.clear();
    initialized_ = false;
    stableSeconds_ = 0.0f;
    state_ = ProbeLifecycleState::Dormant;
}

float BPSProbeSystem::sampleLocalActivity(
    const Vec3& worldPosition) const noexcept {
    if (!initialized_ || !finite(worldPosition)) return 0.0f;
    double weightedActivity = 0.0;
    double totalWeight = 0.0;
    for (const BPSProbeNode& probe : probes_) {
        const double radius = probe.influenceRadiusMeters;
        const double distance = distanceSquared(
            probe.position, worldPosition);
        const double weight = std::exp(
            -0.5 * distance / std::max(radius * radius, 1.0e-12));
        weightedActivity += probe.activity * weight;
        totalWeight += weight;
    }
    return totalWeight > 0.0
        ? saturate(static_cast<float>(weightedActivity / totalWeight))
        : 0.0f;
}


Vec3 BPSProbeSystem::sampleLocalMotion(
    const Vec3& worldPosition) const noexcept {
    if (!initialized_ || !finite(worldPosition)) return {};
    Vec3 weightedMotion{};
    double totalWeight = 0.0;
    for (const BPSProbeNode& probe : probes_) {
        const double radius = probe.influenceRadiusMeters;
        const double distance = distanceSquared(
            probe.position, worldPosition);
        const double weight = std::exp(
            -0.5 * distance / std::max(radius * radius, 1.0e-12));
        weightedMotion += probe.motionSignal * static_cast<float>(weight);
        totalWeight += weight;
    }
    return totalWeight > 0.0
        ? weightedMotion / static_cast<float>(totalWeight)
        : Vec3{};
}

const BPSProbeNode* BPSProbeSystem::findProbe(ProbeId id) const noexcept {
    const std::size_t index = indexOf(id);
    return index < probes_.size() ? &probes_[index] : nullptr;
}

std::size_t BPSProbeSystem::anchorCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        probes_.begin(), probes_.end(),
        [](const BPSProbeNode& probe) { return probe.anchor; }));
}

std::size_t BPSProbeSystem::branchCount() const noexcept {
    return probes_.size() - anchorCount();
}

BPSProbeStats BPSProbeSystem::inspect() const noexcept {
    BPSProbeStats result;
    result.state = state_;
    result.activeProbeCount = probes_.size();
    result.anchorCount = anchorCount();
    result.branchCount = branchCount();
    result.stableSeconds = stableSeconds_;
    if (!validSettings()) {
        result.error = BPSProbeError::InvalidSettings;
        return result;
    }
    if (!initialized_) {
        result.error = BPSProbeError::NotInitialized;
        return result;
    }
    if (result.anchorCount < settings_.minimumAnchorCount ||
        result.anchorCount > settings_.maximumAnchorCount ||
        result.activeProbeCount > settings_.maximumActiveProbes) {
        result.error = BPSProbeError::InvalidAnchorCount;
        return result;
    }

    std::unordered_map<ProbeId, std::size_t> indexById;
    indexById.reserve(probes_.size());
    double activitySum = 0.0;
    for (std::size_t i = 0U; i < probes_.size(); ++i) {
        const BPSProbeNode& probe = probes_[i];
        if (probe.id == 0U || !finite(probe.position) ||
            !std::isfinite(probe.influenceRadiusMeters) ||
            probe.influenceRadiusMeters <= 0.0f ||
            !std::isfinite(probe.activity) ||
            probe.activity < 0.0f || probe.activity > 1.0f ||
            !finite(probe.motionSignal) ||
            probe.motionSignal.lengthSquared() > 1.00001f ||
            !finite(probe.pendingDisplacement) ||
            !std::isfinite(probe.normalImpulseNs) ||
            probe.normalImpulseNs < 0.0f ||
            !std::isfinite(probe.tangentialImpulseNs) ||
            probe.tangentialImpulseNs < 0.0f ||
            probe.neighborIds.size() >
                settings_.maximumNeighborsPerProbe + 1U ||
            !indexById.emplace(probe.id, i).second) {
            result.error = BPSProbeError::InvalidProbe;
            return result;
        }
        activitySum += probe.activity;
        result.maximumActivity = std::max(
            result.maximumActivity, probe.activity);
        result.undirectedLinkCount += probe.neighborIds.size();
    }

    if ((result.undirectedLinkCount & 1U) != 0U) {
        result.error = BPSProbeError::InvalidProbe;
        return result;
    }
    result.undirectedLinkCount /= 2U;

    for (const BPSProbeNode& probe : probes_) {
        std::unordered_set<ProbeId> uniqueNeighbors;
        uniqueNeighbors.reserve(probe.neighborIds.size());
        for (const ProbeId neighborId : probe.neighborIds) {
            const auto neighbor = indexById.find(neighborId);
            if (neighbor == indexById.end() ||
                neighborId == probe.id ||
                !uniqueNeighbors.insert(neighborId).second) {
                result.error = BPSProbeError::InvalidProbe;
                return result;
            }
            const auto& reverse =
                probes_[neighbor->second].neighborIds;
            if (std::find(reverse.begin(), reverse.end(), probe.id) ==
                reverse.end()) {
                result.error = BPSProbeError::InvalidProbe;
                return result;
            }
        }
    }

    std::vector<std::size_t> parent(probes_.size());
    for (std::size_t i = 0U; i < parent.size(); ++i) parent[i] = i;
    const auto findRoot = [&parent](std::size_t node) {
        while (parent[node] != node) {
            parent[node] = parent[parent[node]];
            node = parent[node];
        }
        return node;
    };
    for (std::size_t i = 0U; i < probes_.size(); ++i) {
        for (const ProbeId neighborId : probes_[i].neighborIds) {
            const auto neighbor = indexById.find(neighborId);
            if (neighbor == indexById.end()) {
                result.error = BPSProbeError::InvalidProbe;
                return result;
            }
            const std::size_t rootA = findRoot(i);
            const std::size_t rootB = findRoot(neighbor->second);
            if (rootA != rootB) parent[rootB] = rootA;
        }
    }
    const std::size_t graphRoot = findRoot(0U);
    for (std::size_t i = 1U; i < probes_.size(); ++i) {
        if (findRoot(i) != graphRoot) {
            result.error = BPSProbeError::InvalidProbe;
            return result;
        }
    }

    result.meanActivity = probes_.empty()
        ? 0.0f
        : static_cast<float>(activitySum / probes_.size());
    result.valid = true;
    result.error = BPSProbeError::None;
    return result;
}

} // namespace yw::physics::bps
