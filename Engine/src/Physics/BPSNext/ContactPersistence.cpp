#include "YourWorld/Physics/BPSNext/ContactPersistence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finite(const Quaternion& q) noexcept {
    return std::isfinite(q.w) && std::isfinite(q.x) &&
        std::isfinite(q.y) && std::isfinite(q.z);
}

Quaternion normalized(Quaternion q) noexcept {
    const double n2 = static_cast<double>(q.w) * q.w +
        static_cast<double>(q.x) * q.x +
        static_cast<double>(q.y) * q.y +
        static_cast<double>(q.z) * q.z;
    if (!std::isfinite(n2) || n2 <= 1.0e-20) return {};
    const float inv = static_cast<float>(1.0 / std::sqrt(n2));
    q.w *= inv; q.x *= inv; q.y *= inv; q.z *= inv;
    return q;
}

Vec3 rotate(const Vec3& v, const Quaternion& q) noexcept {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(vectorPart, v) * 2.0f;
    return v + twiceCross * q.w + cross(vectorPart, twiceCross);
}

Vec3 inverseRotate(const Vec3& v, const Quaternion& q) noexcept {
    return rotate(v, Quaternion{q.w, -q.x, -q.y, -q.z});
}

bool validBodyTransform(const ContactSolverBody& body) noexcept {
    const double q2 = static_cast<double>(body.orientation.w) * body.orientation.w +
        static_cast<double>(body.orientation.x) * body.orientation.x +
        static_cast<double>(body.orientation.y) * body.orientation.y +
        static_cast<double>(body.orientation.z) * body.orientation.z;
    return body.valid && finite(body.position) && finite(body.orientation) &&
        std::isfinite(q2) && q2 > 1.0e-20;
}

bool validPair(ContactPairKey key) noexcept {
    return key.bodyA != 0U && key.bodyB != 0U &&
        key.bodyA != key.bodyB;
}

bool validSettings(const ContactPersistenceSettings& settings) noexcept {
    return std::isfinite(settings.localAnchorMatchTolerance) &&
        settings.localAnchorMatchTolerance > 0.0f &&
        std::isfinite(settings.minimumNormalAlignment) &&
        settings.minimumNormalAlignment >= -1.0f &&
        settings.minimumNormalAlignment <= 1.0f;
}

Vec3 localAnchor(
    const Vec3& worldPoint, const ContactSolverBody& body) noexcept {
    return inverseRotate(
        worldPoint - body.position, normalized(body.orientation));
}

} // namespace

std::size_t ContactPersistence::PairKeyHash::operator()(
    const ContactPairKey& key) const noexcept {
    const std::uint64_t mixed =
        key.bodyA ^ (key.bodyB + 0x9e3779b97f4a7c15ULL +
                     (key.bodyA << 6U) + (key.bodyA >> 2U));
    return static_cast<std::size_t>(mixed ^ (mixed >> 32U));
}

bool ContactPersistence::PairKeyEqual::operator()(
    const ContactPairKey& lhs,
    const ContactPairKey& rhs) const noexcept {
    return lhs.bodyA == rhs.bodyA && lhs.bodyB == rhs.bodyB;
}

ContactWarmStart ContactPersistence::prepareWarmStart(
    ContactPairKey key,
    const ContactSolverBody& bodyA,
    const ContactSolverBody& bodyB,
    const ContactManifold& manifold,
    std::uint64_t frameIndex,
    float timeStepSeconds,
    const ContactPersistenceSettings& settings,
    ContactPersistenceStats* stats) const {
    ContactWarmStart warmStart;
    if (stats != nullptr) *stats = {};
    if (!validPair(key) || !validBodyTransform(bodyA) ||
        !validBodyTransform(bodyB) || !manifold.valid ||
        manifold.points.empty() || manifold.points.size() > 4U ||
        !finite(manifold.normal) || manifold.normal.lengthSquared() <= 0.9f ||
        !std::isfinite(timeStepSeconds) || timeStepSeconds <= 0.0f ||
        !validSettings(settings)) {
        return warmStart;
    }

    warmStart.contactCount =
        static_cast<std::uint32_t>(manifold.points.size());
    const auto found = pairs_.find(key);
    if (found == pairs_.end()) {
        if (stats != nullptr) stats->newPoints = warmStart.contactCount;
        return warmStart;
    }

    const PairCache& cache = found->second;
    if (frameIndex < cache.lastUpdatedFrame ||
        frameIndex - cache.lastUpdatedFrame >
            settings.maximumFramesWithoutContact ||
        !std::isfinite(cache.timeStepSeconds) ||
        cache.timeStepSeconds <= 0.0f) {
        if (stats != nullptr) {
            stats->newPoints = warmStart.contactCount;
            stats->unmatchedCachedPoints =
                static_cast<std::uint32_t>(cache.points.size());
        }
        return warmStart;
    }

    const Quaternion qA = normalized(bodyA.orientation);
    const Quaternion qB = normalized(bodyB.orientation);
    const Vec3 cachedWorldNormal =
        rotate(cache.localNormalA, qA).normalized();
    const Vec3 currentNormal = manifold.normal.normalized();
    if (dot(cachedWorldNormal, currentNormal) <
        settings.minimumNormalAlignment) {
        if (stats != nullptr) {
            stats->newPoints = warmStart.contactCount;
            stats->unmatchedCachedPoints =
                static_cast<std::uint32_t>(cache.points.size());
        }
        return warmStart;
    }

    warmStart.valid = true;
    warmStart.previousTimeStepSeconds = cache.timeStepSeconds;
    std::vector<bool> used(cache.points.size(), false);
    const float toleranceSquared =
        settings.localAnchorMatchTolerance *
        settings.localAnchorMatchTolerance;

    for (std::size_t pointIndex = 0U;
         pointIndex < manifold.points.size(); ++pointIndex) {
        const ManifoldPoint& point = manifold.points[pointIndex];
        if (!finite(point.pointA) || !finite(point.pointB)) {
            if (stats != nullptr) ++stats->newPoints;
            continue;
        }
        const Vec3 anchorA = localAnchor(point.pointA, bodyA);
        const Vec3 anchorB = localAnchor(point.pointB, bodyB);

        std::size_t bestIndex = cache.points.size();
        float bestScore = std::numeric_limits<float>::max();
        for (std::size_t cachedIndex = 0U;
             cachedIndex < cache.points.size(); ++cachedIndex) {
            if (used[cachedIndex]) continue;
            const CachedPoint& cached = cache.points[cachedIndex];
            if (cached.featureA != point.featureA ||
                cached.featureB != point.featureB) continue;

            const float distanceA =
                (anchorA - cached.localAnchorA).lengthSquared();
            const float distanceB =
                (anchorB - cached.localAnchorB).lengthSquared();
            if (distanceA > toleranceSquared ||
                distanceB > toleranceSquared) continue;
            const float score = distanceA + distanceB;
            if (score < bestScore) {
                bestScore = score;
                bestIndex = cachedIndex;
            }
        }

        if (bestIndex == cache.points.size()) {
            if (stats != nullptr) ++stats->newPoints;
            continue;
        }

        used[bestIndex] = true;
        const CachedPoint& cached = cache.points[bestIndex];
        warmStart.normalImpulseNs[pointIndex] =
            cached.normalImpulseNs;
        warmStart.frictionImpulseWorld[pointIndex] =
            rotate(cached.localFrictionImpulseA, qA);
        warmStart.matched[pointIndex] = true;
        ++warmStart.matchedCount;
        if (stats != nullptr) ++stats->matchedPoints;
    }

    if (stats != nullptr) {
        for (bool wasUsed : used) {
            if (!wasUsed) ++stats->unmatchedCachedPoints;
        }
    }
    return warmStart;
}

bool ContactPersistence::storeSolvedContacts(
    ContactPairKey key,
    const ContactSolverBody& bodyA,
    const ContactSolverBody& bodyB,
    const ContactManifold& manifold,
    const ContactSolveResult& solveResult,
    std::uint64_t frameIndex,
    float timeStepSeconds) {
    if (!validPair(key) || !validBodyTransform(bodyA) ||
        !validBodyTransform(bodyB) || !manifold.valid ||
        manifold.points.empty() || manifold.points.size() > 4U ||
        !finite(manifold.normal) || manifold.normal.lengthSquared() <= 0.9f ||
        !solveResult.valid ||
        solveResult.contactCount != manifold.points.size() ||
        !std::isfinite(timeStepSeconds) || timeStepSeconds <= 0.0f) {
        return false;
    }

    PairCache cache;
    const Quaternion qA = normalized(bodyA.orientation);
    cache.localNormalA = inverseRotate(manifold.normal.normalized(), qA);
    cache.timeStepSeconds = timeStepSeconds;
    cache.lastUpdatedFrame = frameIndex;
    cache.points.reserve(manifold.points.size());

    for (std::size_t i = 0U; i < manifold.points.size(); ++i) {
        const ManifoldPoint& point = manifold.points[i];
        const float normalImpulse = solveResult.normalImpulseNs[i];
        const Vec3 frictionImpulse = solveResult.frictionImpulseWorld[i];
        if (!finite(point.pointA) || !finite(point.pointB) ||
            !std::isfinite(normalImpulse) || normalImpulse < 0.0f ||
            !finite(frictionImpulse)) {
            return false;
        }

        CachedPoint cached;
        cached.featureA = point.featureA;
        cached.featureB = point.featureB;
        cached.localAnchorA = localAnchor(point.pointA, bodyA);
        cached.localAnchorB = localAnchor(point.pointB, bodyB);
        cached.localFrictionImpulseA = inverseRotate(
            frictionImpulse, qA);
        cached.normalImpulseNs = normalImpulse;
        if (!finite(cached.localAnchorA) || !finite(cached.localAnchorB) ||
            !finite(cached.localFrictionImpulseA)) {
            return false;
        }
        cache.points.push_back(cached);
    }

    pairs_.insert_or_assign(key, std::move(cache));
    return true;
}

std::uint32_t ContactPersistence::prune(
    std::uint64_t currentFrame,
    std::uint64_t maximumFramesWithoutContact) {
    std::uint32_t removed = 0U;
    for (auto it = pairs_.begin(); it != pairs_.end();) {
        const bool expired = currentFrame >= it->second.lastUpdatedFrame &&
            currentFrame - it->second.lastUpdatedFrame >
                maximumFramesWithoutContact;
        if (expired) {
            it = pairs_.erase(it);
            ++removed;
        } else {
            ++it;
        }
    }
    return removed;
}

void ContactPersistence::clear() noexcept {
    pairs_.clear();
}

bool ContactPersistence::erase(ContactPairKey key) noexcept {
    return pairs_.erase(key) != 0U;
}

std::size_t ContactPersistence::cachedPairCount() const noexcept {
    return pairs_.size();
}

} // namespace yw::physics::bpsnext
