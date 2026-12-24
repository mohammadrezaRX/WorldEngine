#include "YourWorld/Physics/BPSNext/SimulationWorld.hpp"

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

double quaternionLengthSquared(const Quaternion& q) noexcept {
    return static_cast<double>(q.w) * q.w +
        static_cast<double>(q.x) * q.x +
        static_cast<double>(q.y) * q.y +
        static_cast<double>(q.z) * q.z;
}

Quaternion normalized(Quaternion q) noexcept {
    const double lengthSquared = quaternionLengthSquared(q);
    if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-20)
        return {};
    const float inverseLength =
        static_cast<float>(1.0 / std::sqrt(lengthSquared));
    q.w *= inverseLength;
    q.x *= inverseLength;
    q.y *= inverseLength;
    q.z *= inverseLength;
    return q;
}

Quaternion multiply(const Quaternion& a, const Quaternion& b) noexcept {
    return {
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

Vec3 rotateVector(const Vec3& value, const Quaternion& orientation) noexcept {
    const Vec3 vectorPart{orientation.x, orientation.y, orientation.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * orientation.w +
        cross(vectorPart, twiceCross);
}

Vec3 inverseRotateVector(
    const Vec3& value, const Quaternion& orientation) noexcept {
    return rotateVector(
        value, Quaternion{orientation.w, -orientation.x,
                          -orientation.y, -orientation.z});
}

Vec3 worldSupportPoint(
    const ConvexInstance& shape,
    const Vec3& worldDirection) noexcept {
    const Quaternion orientation = normalized(shape.orientation);
    const Vec3 localDirection = inverseRotateVector(worldDirection, orientation);
    return shape.position + rotateVector(
        shape.geometry->supportPoint(localDirection, shape.solidVolumeM3),
        orientation);
}

Quaternion integrateOrientation(
    const Quaternion& orientation,
    const Vec3& angularVelocity,
    float timeStepSeconds) noexcept {
    const Quaternion omega{
        0.0f, angularVelocity.x, angularVelocity.y, angularVelocity.z};
    const Quaternion derivative = multiply(omega, orientation);
    Quaternion advanced{
        orientation.w + 0.5f * derivative.w * timeStepSeconds,
        orientation.x + 0.5f * derivative.x * timeStepSeconds,
        orientation.y + 0.5f * derivative.y * timeStepSeconds,
        orientation.z + 0.5f * derivative.z * timeStepSeconds
    };
    return normalized(advanced);
}

bool validMaterial(
    float restitution, float staticFriction,
    float dynamicFriction) noexcept {
    return std::isfinite(restitution) && restitution >= 0.0f &&
        restitution <= 1.0f && std::isfinite(staticFriction) &&
        staticFriction >= 0.0f && std::isfinite(dynamicFriction) &&
        dynamicFriction >= 0.0f && dynamicFriction <= staticFriction;
}

bool validWorldSettings(const SimulationWorldSettings& settings) noexcept {
    return finite(settings.gravity) &&
        std::isfinite(settings.linearDampingPerSecond) &&
        settings.linearDampingPerSecond >= 0.0f &&
        settings.linearDampingPerSecond <= 100.0f &&
        std::isfinite(settings.angularDampingPerSecond) &&
        settings.angularDampingPerSecond >= 0.0f &&
        settings.angularDampingPerSecond <= 100.0f &&
        std::isfinite(settings.speculativeContactDistanceMeters) &&
        settings.speculativeContactDistanceMeters >= 0.0f &&
        settings.speculativeContactDistanceMeters <= 1.0e-3f &&
        validGranularContactSettings(settings.granularContact) &&
        settings.solver.velocityIterations > 0U &&
        settings.solver.velocityIterations <= 128U &&
        std::isfinite(settings.solver.penetrationSlopMeters) &&
        settings.solver.penetrationSlopMeters >= 0.0f &&
        std::isfinite(settings.solver.baumgarteFactor) &&
        settings.solver.baumgarteFactor >= 0.0f &&
        settings.solver.baumgarteFactor <= 1.0f &&
        std::isfinite(settings.solver.maximumBiasSpeed) &&
        settings.solver.maximumBiasSpeed >= 0.0f &&
        std::isfinite(settings.solver.restitutionVelocityThreshold) &&
        settings.solver.restitutionVelocityThreshold >= 0.0f &&
        std::isfinite(settings.persistence.localAnchorMatchTolerance) &&
        settings.persistence.localAnchorMatchTolerance > 0.0f &&
        std::isfinite(settings.persistence.minimumNormalAlignment) &&
        settings.persistence.minimumNormalAlignment >= -1.0f &&
        settings.persistence.minimumNormalAlignment <= 1.0f &&
        settings.maximumCcdIterations > 0U &&
        settings.maximumCcdIterations <= 128U &&
        settings.maximumCcdImpactsPerStep > 0U &&
        settings.maximumCcdImpactsPerStep <= 64U &&
        std::isfinite(settings.ccdTargetDistanceMeters) &&
        settings.ccdTargetDistanceMeters > 0.0f &&
        settings.ccdTargetDistanceMeters <= 0.01f &&
        std::isfinite(settings.ccdMotionThreshold) &&
        settings.ccdMotionThreshold >= 0.0f &&
        settings.ccdMotionThreshold <= 1.0f &&
        std::isfinite(settings.ccdSafetyFactor) &&
        settings.ccdSafetyFactor > 0.0f &&
        settings.ccdSafetyFactor <= 1.0f &&
        std::isfinite(settings.ccdTimeToleranceSeconds) &&
        settings.ccdTimeToleranceSeconds > 0.0f &&
        settings.ccdTimeToleranceSeconds <= 1.0e-3f &&
        std::isfinite(settings.sleepLinearVelocityThresholdMPerS) &&
        settings.sleepLinearVelocityThresholdMPerS > 0.0f &&
        std::isfinite(settings.sleepAngularVelocityThresholdRadPerS) &&
        settings.sleepAngularVelocityThresholdRadPerS > 0.0f &&
        std::isfinite(settings.sleepTimeThresholdSeconds) &&
        settings.sleepTimeThresholdSeconds > 0.0f;
}

float scaledBoundingRadius(const SimulationBody& body) noexcept {
    if (body.geometry == nullptr || !body.geometry->valid() ||
        !std::isfinite(body.solidVolumeM3) || body.solidVolumeM3 <= 0.0f) {
        return 0.0f;
    }
    const double scale = std::cbrt(
        static_cast<double>(body.solidVolumeM3) /
        body.geometry->referenceVolume());
    const double radius =
        scale * static_cast<double>(body.geometry->unitBoundingRadius());
    if (!std::isfinite(radius) || radius <= 0.0 ||
        radius > static_cast<double>(std::numeric_limits<float>::max())) {
        return 0.0f;
    }
    return static_cast<float>(radius);
}

Aabb makeSweptBounds(
    const SimulationBody& body,
    const ContactSolverBody& state,
    float timeHorizon) noexcept {
    Aabb result;
    const float radius = scaledBoundingRadius(body);
    if (radius <= 0.0f || !std::isfinite(timeHorizon) ||
        timeHorizon < 0.0f) {
        return result;
    }

    const ConvexInstance startShape{
        body.geometry, state.position, state.orientation, body.solidVolumeM3};
    const Vec3 endPosition =
        state.position + state.linearVelocity * timeHorizon;
    const Quaternion endOrientation = integrateOrientation(
        state.orientation, state.angularVelocity, timeHorizon);
    const ConvexInstance endShape{
        body.geometry, endPosition, endOrientation, body.solidVolumeM3};
    const Aabb start = computeWorldAabb(startShape);
    const Aabb end = computeWorldAabb(endShape);
    if (!start.valid || !end.valid) return result;

    const float angularTravel =
        state.angularVelocity.length() * timeHorizon;
    const float angularExpansion =
        std::min(2.0f * radius, radius * angularTravel);

    result.minimum = {
        std::min(start.minimum.x, end.minimum.x) - angularExpansion,
        std::min(start.minimum.y, end.minimum.y) - angularExpansion,
        std::min(start.minimum.z, end.minimum.z) - angularExpansion
    };
    result.maximum = {
        std::max(start.maximum.x, end.maximum.x) + angularExpansion,
        std::max(start.maximum.y, end.maximum.y) + angularExpansion,
        std::max(start.maximum.z, end.maximum.z) + angularExpansion
    };
    result.valid = finite(result.minimum) && finite(result.maximum);
    return result;
}

struct TimeOfImpactResult final {
    bool valid = true;
    bool hit = false;
    float timeSeconds = 0.0f;
    std::uint32_t iterations = 0U;
    std::uint32_t failureCode = 0U;
    std::uint32_t failedGjkIterations = 0U;
    float failedDistanceMeters = 0.0f;
    ConvexContact contact{};
};

Vec3 velocityAtWitness(
    const ContactSolverBody& body,
    const Vec3& witness) noexcept {
    return body.linearVelocity +
        cross(body.angularVelocity, witness - body.position);
}

TimeOfImpactResult conservativeAdvance(
    const SimulationBody& bodyA,
    const ContactSolverBody& stateA,
    const SimulationBody& bodyB,
    const ContactSolverBody& stateB,
    float maximumTime,
    const SimulationWorldSettings& settings) noexcept {
    TimeOfImpactResult result;
    const float radiusA = scaledBoundingRadius(bodyA);
    const float radiusB = scaledBoundingRadius(bodyB);
    if (radiusA <= 0.0f || radiusB <= 0.0f ||
        !std::isfinite(maximumTime) || maximumTime < 0.0f) {
        result.valid = false;
        result.failureCode = 1U;
        return result;
    }

    float time = 0.0f;
    for (std::uint32_t iteration = 0U;
         iteration < settings.maximumCcdIterations; ++iteration) {
        result.iterations = iteration + 1U;
        ContactSolverBody atA = stateA;
        ContactSolverBody atB = stateB;
        atA.position += stateA.linearVelocity * time;
        atB.position += stateB.linearVelocity * time;
        atA.orientation = integrateOrientation(
            stateA.orientation, stateA.angularVelocity, time);
        atB.orientation = integrateOrientation(
            stateB.orientation, stateB.angularVelocity, time);

        const ConvexInstance shapeA{
            bodyA.geometry, atA.position, atA.orientation, bodyA.solidVolumeM3};
        const ConvexInstance shapeB{
            bodyB.geometry, atB.position, atB.orientation, bodyB.solidVolumeM3};
        const ConvexContact contact = collideConvex(
            shapeA, shapeB, settings.narrowPhase);
        if (!contact.validInput || !contact.converged ||
            !std::isfinite(contact.distance) || contact.distance < 0.0f ||
            !finite(contact.normal) || !finite(contact.pointA) ||
            !finite(contact.pointB)) {
            result.valid = false;
            result.failureCode = 2U;
            return result;
        }

        Vec3 normal = contact.normal.normalized();
        if (normal.lengthSquared() <= 0.9f) {
            normal = (atB.position - atA.position).normalized();
        }
        if (normal.lengthSquared() <= 0.9f) {
            result.valid = false;
            result.failureCode = 3U;
            return result;
        }

        const Vec3 relativeWitnessVelocity =
            velocityAtWitness(atB, contact.pointB) -
            velocityAtWitness(atA, contact.pointA);
        const float closingSpeed = -dot(relativeWitnessVelocity, normal);
        const float distance = contact.intersecting
            ? 0.0f : contact.distance;

        // The advancement sequence approaches the target distance
        // geometrically. Once the remaining gap is below the narrow-phase
        // spatial precision, another float time increment may round to zero.
        // Treat that sub-micrometre remainder as the TOI instead of failing
        // closed after already converging on the contact.
        const float effectiveTargetDistance =
            settings.ccdTargetDistanceMeters + 1.0e-6f;
        if (distance <= effectiveTargetDistance) {
            // A touching or overlapping pair moving apart is not a new TOI.
            if (closingSpeed > 1.0e-4f) {
                result.hit = true;
                result.timeSeconds = time;
                result.contact = contact;
            }
            return result;
        }

        const float relativeLinearBound =
            (stateB.linearVelocity - stateA.linearVelocity).length();
        const float angularBound =
            stateA.angularVelocity.length() * radiusA +
            stateB.angularVelocity.length() * radiusB;
        const float speedBound = relativeLinearBound + angularBound;
        if (!std::isfinite(speedBound)) {
            result.valid = false;
            result.failureCode = 4U;
            return result;
        }
        if (speedBound <= 1.0e-7f) return result;

        const float safeAdvance =
            (distance - settings.ccdTargetDistanceMeters) /
            speedBound * settings.ccdSafetyFactor;
        if (!std::isfinite(safeAdvance) || safeAdvance <= 0.0f) {
            result.valid = false;
            result.failureCode = 5U;
            return result;
        }

        const float nextTime = time + safeAdvance;
        if (!std::isfinite(nextTime) || nextTime <= time) {
            result.valid = false;
            result.failureCode = 6U;
            return result;
        }
        time = nextTime;
        if (time > maximumTime) return result;
    }

    // Exhausting the advancement budget while still separated is not treated
    // as a miss: callers abort the step rather than silently permitting tunnel.
    result.valid = false;
    result.failureCode = 7U;
    return result;
}

ContactManifold makeImpactManifold(
    const ConvexInstance& shapeA,
    const ConvexInstance& shapeB,
    const ConvexContact& collision,
    const ContactManifoldSettings& settings,
    bool bodyAIsStatic,
    bool bodyBIsStatic) {
    if (collision.penetrationValid && collision.intersecting &&
        collision.penetrationDepth > 1.0e-5f) {
        return buildContactManifold(shapeA, shapeB, collision, settings);
    }

    ContactManifold manifold;
    const Vec3 normal = collision.normal.normalized();
    if (!collision.validInput || !collision.converged ||
        !finite(normal) || normal.lengthSquared() <= 0.9f ||
        !finite(collision.pointA) || !finite(collision.pointB) ||
        !std::isfinite(collision.distance) ||
        collision.distance > 1.0e-3f) {
        return manifold;
    }

    ManifoldPoint point;
    const Vec3 supportA = worldSupportPoint(shapeA, normal);
    const Vec3 supportB = worldSupportPoint(shapeB, -normal);
    const float planeA = dot(supportA, normal);
    const float planeB = dot(supportB, normal);
    const float supportSeparation = planeB - planeA;
    const float reportedSeparation = collision.intersecting
        ? 0.0f : std::max(collision.distance, 0.0f);

    // GJK witnesses on parallel faces can be arbitrary corners of the support
    // polygons. Use the dynamic body's center projected onto the contact plane
    // when the other body is static (floor/wall); averaging with a large static
    // arena body shifts the point toward the arena origin and creates a false
    // lever arm. For two dynamic bodies, use their center midpoint.
    const Vec3 contactReference =
        bodyAIsStatic != bodyBIsStatic
        ? (bodyAIsStatic ? shapeB.position : shapeA.position)
        : (shapeA.position + shapeB.position) * 0.5f;
    const Vec3 tangentCenter =
        contactReference - normal * dot(contactReference, normal);
    if (std::isfinite(supportSeparation) &&
        std::abs(supportSeparation - reportedSeparation) <= 5.0e-3f) {
        point.pointA = tangentCenter + normal * planeA;
        point.pointB = tangentCenter + normal * planeB;
        point.separation = std::max(supportSeparation, 0.0f);
    } else {
        point.pointA = collision.pointA;
        point.pointB = collision.pointB;
        point.separation = reportedSeparation;
    }
    point.position = (point.pointA + point.pointB) * 0.5f;
    manifold.valid = true;
    manifold.normal = normal;
    manifold.points.push_back(point);
    return manifold;
}

void advanceBodies(
    const std::vector<SimulationBody>& bodies,
    std::vector<ContactSolverBody>& states,
    float timeStepSeconds) noexcept {
    if (timeStepSeconds <= 0.0f) return;
    for (std::size_t i = 0U; i < bodies.size(); ++i) {
        if (bodies[i].isStatic) continue;
        states[i].position += states[i].linearVelocity * timeStepSeconds;
        states[i].orientation = integrateOrientation(
            states[i].orientation, states[i].angularVelocity,
            timeStepSeconds);
    }
}

bool pairNeedsCcd(
    const SimulationBody& bodyA,
    const ContactSolverBody& stateA,
    const SimulationBody& bodyB,
    const ContactSolverBody& stateB,
    float timeHorizon,
    float motionThreshold) noexcept {
    const float radiusA = scaledBoundingRadius(bodyA);
    const float radiusB = scaledBoundingRadius(bodyB);
    if (radiusA <= 0.0f || radiusB <= 0.0f) return false;
    const float relativeMotion =
        ((stateB.linearVelocity - stateA.linearVelocity).length() +
         stateA.angularVelocity.length() * radiusA +
         stateB.angularVelocity.length() * radiusB) * timeHorizon;
    const float minimumDiameter = 2.0f * std::min(radiusA, radiusB);
    return relativeMotion > motionThreshold * minimumDiameter;
}

} // namespace

SimulationWorld::SimulationWorld(const SimulationWorldSettings& settings)
    : settings_(settings), broadPhase_(settings.broadPhase) {
    if (!validWorldSettings(settings_)) {
        settings_ = {};
        broadPhase_ = SpatialHashBroadPhase(settings_.broadPhase);
    }
}

bool SimulationWorld::addDynamicBody(
    std::uint64_t id,
    const ParticleGeometry& geometry,
    const Vec3& position,
    float massKg,
    float solidVolumeM3,
    const Quaternion& orientation,
    const Vec3& linearVelocity,
    const Vec3& angularVelocity,
    float restitution,
    float staticFriction,
    float dynamicFriction) {
    if (id == 0U || !geometry.valid() || !finite(position) ||
        !finite(orientation) || !finite(linearVelocity) ||
        !finite(angularVelocity) ||
        quaternionLengthSquared(orientation) <= 1.0e-20 ||
        !std::isfinite(massKg) || massKg <= 0.0f ||
        !std::isfinite(solidVolumeM3) || solidVolumeM3 <= 0.0f ||
        !validMaterial(restitution, staticFriction, dynamicFriction) ||
        findBody(id) != nullptr) {
        return false;
    }

    const GeometryMassProperties mass =
        geometry.makeMassProperties(massKg, solidVolumeM3);
    if (!mass.valid) return false;

    ContactSolverBody motion = makeDynamicContactBody(
        mass, position, normalized(orientation), linearVelocity,
        angularVelocity, restitution, staticFriction, dynamicFriction);
    if (!motion.valid) return false;

    const std::size_t index = bodies_.size();
    bodies_.push_back({id, &geometry, solidVolumeM3, false, motion});
    bodyIndexById_.emplace(id, index);
    return true;
}

bool SimulationWorld::addStaticBody(
    std::uint64_t id,
    const ParticleGeometry& geometry,
    const Vec3& position,
    float solidVolumeM3,
    const Quaternion& orientation,
    float restitution,
    float staticFriction,
    float dynamicFriction) {
    if (id == 0U || !geometry.valid() || !finite(position) ||
        !finite(orientation) ||
        quaternionLengthSquared(orientation) <= 1.0e-20 ||
        !std::isfinite(solidVolumeM3) || solidVolumeM3 <= 0.0f ||
        !validMaterial(restitution, staticFriction, dynamicFriction) ||
        findBody(id) != nullptr) {
        return false;
    }

    ContactSolverBody motion = makeStaticContactBody(
        position, restitution, staticFriction, dynamicFriction);
    motion.orientation = normalized(orientation);
    if (!motion.valid) return false;

    const std::size_t index = bodies_.size();
    bodies_.push_back({id, &geometry, solidVolumeM3, true, motion});
    bodyIndexById_.emplace(id, index);
    return true;
}

bool SimulationWorld::applyImpulseAtPoint(
    std::uint64_t id,
    const Vec3& impulseNs,
    const Vec3& worldPoint) noexcept {
    if (!finite(impulseNs) || !finite(worldPoint)) return false;

    const auto indexed = bodyIndexById_.find(id);
    if (indexed == bodyIndexById_.end() || indexed->second >= bodies_.size()) {
        return false;
    }
    SimulationBody& body = bodies_[indexed->second];
    if (body.isStatic || !body.motion.valid ||
        body.motion.inverseMass <= 0.0f ||
        !body.motion.massProperties.valid) {
        return false;
    }

    // Work on a copy so invalid numerical results never partially modify the
    // live simulation body.
    ContactSolverBody updated = body.motion;
    updated.linearVelocity += impulseNs * updated.inverseMass;

    const Vec3 angularImpulseWorld =
        cross(worldPoint - updated.position, impulseNs);
    const Quaternion orientation = normalized(updated.orientation);
    const Vec3 angularImpulseLocal =
        inverseRotateVector(angularImpulseWorld, orientation);
    const Vec3 angularDeltaLocal =
        updated.massProperties.inverseInertiaMultiply(angularImpulseLocal);
    const Vec3 angularDeltaWorld =
        rotateVector(angularDeltaLocal, orientation);
    updated.angularVelocity += angularDeltaWorld;

    if (!finite(updated.linearVelocity) ||
        !finite(updated.angularVelocity)) {
        return false;
    }

    body.motion = updated;
    body.isSleeping = false;
    body.sleepTimerSeconds = 0.0f;
    return true;
}

bool SimulationWorld::removeBody(std::uint64_t id) noexcept {
    const auto indexed = bodyIndexById_.find(id);
    if (indexed == bodyIndexById_.end() || indexed->second >= bodies_.size()) {
        return false;
    }
    const std::size_t index = indexed->second;
    // Removing any body can remove a support from a resting pile. We do not
    // maintain a separate contact-dependency graph, so conservatively wake all
    // sleeping dynamics before the next step rather than letting an unsupported
    // body remain frozen forever.
    bodies_.erase(bodies_.begin() + static_cast<std::ptrdiff_t>(index));
    for (SimulationBody& body : bodies_) {
        if (body.isStatic) continue;
        body.isSleeping = false;
        body.sleepTimerSeconds = 0.0f;
    }
    bodyIndexById_.erase(indexed);
    for (std::size_t i = index; i < bodies_.size(); ++i) {
        bodyIndexById_[bodies_[i].id] = i;
    }
    // Clearing avoids stale warm-start impulses if an ID is later reused.
    persistence_.clear();
    return true;
}

void SimulationWorld::clear() noexcept {
    bodies_.clear();
    bodyIndexById_.clear();
    persistence_.clear();
    frameIndex_ = 0U;
}

const SimulationBody* SimulationWorld::bodyAt(
    std::size_t index) const noexcept {
    return index < bodies_.size() ? &bodies_[index] : nullptr;
}

const SimulationBody* SimulationWorld::findBody(
    std::uint64_t id) const noexcept {
    const auto found = bodyIndexById_.find(id);
    return found == bodyIndexById_.end() || found->second >= bodies_.size()
        ? nullptr : &bodies_[found->second];
}

SimulationStepResult SimulationWorld::step(float timeStepSeconds) {
    SimulationStepResult result;
    result.frameIndex = frameIndex_;
    result.bodyCount = bodies_.size();

    if (!validWorldSettings(settings_) ||
        !std::isfinite(timeStepSeconds) ||
        timeStepSeconds <= 0.0f || timeStepSeconds > 0.1f ||
        frameIndex_ == std::numeric_limits<std::uint64_t>::max()) {
        return result;
    }

    const std::size_t count = bodies_.size();
    std::vector<ContactSolverBody> predicted;
    std::vector<Quaternion> originalOrientations;
    std::vector<BroadPhaseProxy> proxies;
    predicted.reserve(count);
    originalOrientations.reserve(count);
    proxies.reserve(count);

    for (const SimulationBody& body : bodies_) {
        if (body.geometry == nullptr || !body.geometry->valid() ||
            !std::isfinite(body.solidVolumeM3) ||
            body.solidVolumeM3 <= 0.0f || !body.motion.valid ||
            !finite(body.motion.position) ||
            !finite(body.motion.linearVelocity) ||
            !finite(body.motion.angularVelocity) ||
            !finite(body.motion.orientation) ||
            quaternionLengthSquared(body.motion.orientation) <= 1.0e-20) {
            return result;
        }

        originalOrientations.push_back(body.motion.orientation);
        ContactSolverBody state = body.motion;

        if (!body.isStatic) {
            // Sleeping bodies remain in collision detection as full-mass
            // bodies, but do not accumulate gravity-driven numerical jitter.
            // A contact impulse above the sleep threshold wakes them below.
            if (body.isSleeping) {
                state.linearVelocity = {};
                state.angularVelocity = {};
            } else {
                state.linearVelocity += settings_.gravity * timeStepSeconds;
            }
            // Pre-solve damping limits residual motion carried into the next
            // integration interval; post-solve damping below also attenuates
            // velocity reintroduced by contact bias and iterative impulses.
            if (settings_.linearDampingPerSecond > 0.0f) {
                const float factor = std::exp(
                    -settings_.linearDampingPerSecond * timeStepSeconds);
                state.linearVelocity *= factor;
            }
            if (settings_.angularDampingPerSecond > 0.0f) {
                const float factor = std::exp(
                    -settings_.angularDampingPerSecond * timeStepSeconds);
                state.angularVelocity *= factor;
            }
            ++result.dynamicBodyCount;
        }
        predicted.push_back(state);
        proxies.push_back({
            body.id,
            ConvexInstance{
                body.geometry, state.position, state.orientation,
                body.solidVolumeM3
            }
        });
    }

    std::vector<CandidatePair> candidatePairs;
    ContactPersistence nextPersistence = persistence_;
    const std::uint64_t currentFrame = frameIndex_;
    std::vector<bool> ccdImpacted(count, false);

    // Event-driven conservative advancement. This path is activated only
    // when at least one dynamic body's travel is a meaningful fraction of its
    // diameter; otherwise the regular discrete step remains inexpensive.
    bool needsCcdPass = false;
    if (settings_.enableContinuousCollisionDetection) {
        for (std::size_t i = 0U; i < count; ++i) {
            if (bodies_[i].isStatic) continue;
            const float radius = scaledBoundingRadius(bodies_[i]);
            const float motionBound =
                (predicted[i].linearVelocity.length() +
                 predicted[i].angularVelocity.length() * radius) *
                timeStepSeconds;
            if (radius > 0.0f &&
                motionBound > settings_.ccdMotionThreshold * radius * 0.5f) {
                needsCcdPass = true;
                break;
            }
        }
    }

    if (needsCcdPass) {
        float remainingTime = timeStepSeconds;
        std::uint32_t impactEvents = 0U;
        while (remainingTime > settings_.ccdTimeToleranceSeconds) {
            std::vector<BroadPhaseProxy> sweptProxies;
            sweptProxies.reserve(count);
            for (std::size_t i = 0U; i < count; ++i) {
                sweptProxies.push_back({
                    bodies_[i].id,
                    ConvexInstance{
                        bodies_[i].geometry, predicted[i].position,
                        predicted[i].orientation, bodies_[i].solidVolumeM3},
                    makeSweptBounds(bodies_[i], predicted[i], remainingTime)
                });
            }

            std::vector<CandidatePair> sweptPairs;
            BroadPhaseDiagnostics sweptDiagnostics;
            if (!broadPhase_.build(
                    sweptProxies, sweptPairs, sweptDiagnostics)) {
                result.ccdFailureReason = CcdFailureReason::InvalidSweptBroadPhase;
                return result;
            }
            result.ccdSweptCandidatePairs += sweptPairs.size();

            bool foundImpact = false;
            CandidatePair impactPair{};
            TimeOfImpactResult earliestImpact;
            earliestImpact.timeSeconds = remainingTime +
                settings_.ccdTimeToleranceSeconds;

            for (const CandidatePair& pair : sweptPairs) {
                if (pair.indexA >= count || pair.indexB >= count ||
                    pair.indexA >= pair.indexB ||
                    pair.idA != bodies_[pair.indexA].id ||
                    pair.idB != bodies_[pair.indexB].id) {
                    return result;
                }
                if (bodies_[pair.indexA].isStatic &&
                    bodies_[pair.indexB].isStatic) {
                    continue;
                }
                const std::size_t indexA = pair.indexA;
                const std::size_t indexB = pair.indexB;
                if (!pairNeedsCcd(
                        bodies_[indexA], predicted[indexA],
                        bodies_[indexB], predicted[indexB],
                        remainingTime, settings_.ccdMotionThreshold)) {
                    continue;
                }

                ++result.ccdTests;
                const TimeOfImpactResult toi = conservativeAdvance(
                    bodies_[indexA], predicted[indexA],
                    bodies_[indexB], predicted[indexB],
                    remainingTime, settings_);
                result.ccdIterations += toi.iterations;
                if (!toi.valid) {
                    ++result.ccdFailedPairs;
                    result.ccdFailureReason = CcdFailureReason::InvalidTimeOfImpact;
                    result.ccdFailureDetail = toi.failureCode;
                    result.ccdFailureGjkIterations = toi.failedGjkIterations;
                    result.ccdFailureDistanceMeters = toi.failedDistanceMeters;
                    return result; // Fail closed: never commit a possible tunnel.
                }
                if (toi.hit && toi.timeSeconds < earliestImpact.timeSeconds) {
                    earliestImpact = toi;
                    impactPair = pair;
                    foundImpact = true;
                }
            }

            if (!foundImpact) {
                advanceBodies(bodies_, predicted, remainingTime);
                remainingTime = 0.0f;
                break;
            }

            if (impactEvents >= settings_.maximumCcdImpactsPerStep) {
                result.ccdFailureReason = CcdFailureReason::ImpactLimitReached;
                return result;
            }

            const float advanceTime = std::clamp(
                earliestImpact.timeSeconds, 0.0f, remainingTime);
            advanceBodies(bodies_, predicted, advanceTime);
            remainingTime -= advanceTime;

            const std::size_t indexA = impactPair.indexA;
            const std::size_t indexB = impactPair.indexB;
            const ConvexInstance impactShapeA{
                bodies_[indexA].geometry, predicted[indexA].position,
                predicted[indexA].orientation, bodies_[indexA].solidVolumeM3};
            const ConvexInstance impactShapeB{
                bodies_[indexB].geometry, predicted[indexB].position,
                predicted[indexB].orientation, bodies_[indexB].solidVolumeM3};
            const ConvexContact impactContact = collideConvex(
                impactShapeA, impactShapeB, settings_.narrowPhase);
            if (!impactContact.validInput || !impactContact.converged) {
                ++result.ccdFailedPairs;
                result.ccdFailureReason = CcdFailureReason::InvalidImpactContact;
                return result;
            }
            const ContactManifold impactManifold = makeImpactManifold(
                impactShapeA, impactShapeB, impactContact, settings_.manifold,
                bodies_[indexA].isStatic, bodies_[indexB].isStatic);
            if (!impactManifold.valid || impactManifold.points.empty()) {
                ++result.ccdFailedPairs;
                result.ccdFailureReason = CcdFailureReason::InvalidImpactManifold;
                return result;
            }

            ContactSolverBody solverA = predicted[indexA];
            ContactSolverBody solverB = predicted[indexB];
            ContactWarmStart warmStart = nextPersistence.prepareWarmStart(
                {impactPair.idA, impactPair.idB}, solverA, solverB,
                impactManifold, currentFrame, timeStepSeconds,
                settings_.persistence);
            ContactSolverSettings solverSettings = settings_.solver;
            solverSettings.timeStepSeconds = std::max(
                remainingTime, settings_.ccdTimeToleranceSeconds);
            const GranularContactResult granularSolved =
                solveGranularContactImpulses(
                    solverA, solverB, impactManifold, solverSettings,
                    settings_.granularContact, &warmStart);
            const ContactSolveResult& solved = granularSolved.contact;
            if (!granularSolved.valid || !solved.valid ||
                !nextPersistence.storeSolvedContacts(
                    {impactPair.idA, impactPair.idB}, solverA, solverB,
                    impactManifold, solved, currentFrame, timeStepSeconds)) {
                ++result.ccdFailedPairs;
                result.ccdFailureReason = CcdFailureReason::InvalidImpactSolve;
                return result;
            }

            predicted[indexA] = solverA;
            predicted[indexB] = solverB;
            ccdImpacted[indexA] = true;
            ccdImpacted[indexB] = true;
            ++result.ccdImpacts;
            ++result.confirmedContacts;
            ++result.solvedPairs;
            result.manifoldPoints += impactManifold.points.size();
            result.warmStartedPoints += solved.warmStartedCount;
            result.maximumPenetrationDepth = std::max(
                result.maximumPenetrationDepth, impactManifold.penetrationDepth);
            result.maximumEpaPenetrationDepth = std::max(
                result.maximumEpaPenetrationDepth, impactContact.penetrationDepth);
            result.totalNormalImpulseNs += solved.totalNormalImpulseNs;
            result.totalFrictionImpulseNs += solved.totalFrictionImpulseNs;
            result.totalRollingResistanceImpulseNsM +=
                granularSolved.rollingAngularImpulseNsM.length();
            result.totalTorsionalResistanceImpulseNsM +=
                granularSolved.torsionalAngularImpulseNsM.length();
            result.totalGranularDissipatedEnergyJ +=
                granularSolved.dissipatedRotationalEnergyJ;
            ++impactEvents;

            // Guarantee temporal progress for an impact reported at t ~= 0.
            // Post-solve separating velocity normally makes this unnecessary,
            // but the nudge also protects against degenerate zero-impulse hits.
            if (advanceTime <= settings_.ccdTimeToleranceSeconds &&
                remainingTime > 0.0f) {
                const float nudge = std::min(
                    remainingTime, settings_.ccdTimeToleranceSeconds * 2.0f);
                advanceBodies(bodies_, predicted, nudge);
                remainingTime -= nudge;
            }
        }
        if (remainingTime > 0.0f) {
            advanceBodies(bodies_, predicted, remainingTime);
        }
    } else {
        advanceBodies(bodies_, predicted, timeStepSeconds);
    }

    // Rebuild instantaneous end-of-step proxies for the ordinary manifold
    // solver. CCD has already consumed and resolved earlier impacts.
    proxies.clear();
    for (std::size_t i = 0U; i < count; ++i) {
        proxies.push_back({
            bodies_[i].id,
            ConvexInstance{
                bodies_[i].geometry, predicted[i].position,
                predicted[i].orientation, bodies_[i].solidVolumeM3}
        });
    }
    if (!broadPhase_.build(proxies, candidatePairs, result.broadPhase)) {
        return result;
    }

    std::vector<Vec3> preDiscreteVelocities;
    preDiscreteVelocities.reserve(count);
    for (const ContactSolverBody& state : predicted) {
        preDiscreteVelocities.push_back(state.linearVelocity);
    }

    for (const CandidatePair& pair : candidatePairs) {
        if (pair.indexA >= count || pair.indexB >= count ||
            pair.indexA >= pair.indexB ||
            pair.idA != bodies_[pair.indexA].id ||
            pair.idB != bodies_[pair.indexB].id) {
            return result;
        }
        if (bodies_[pair.indexA].isStatic &&
            bodies_[pair.indexB].isStatic) {
            continue;
        }

        ++result.narrowPhaseTests;
        const ConvexInstance shapeA = proxies[pair.indexA].shape;
        const ConvexInstance shapeB = proxies[pair.indexB].shape;
        const ConvexContact collision = collideConvex(
            shapeA, shapeB, settings_.narrowPhase);
        result.maximumGjkIterationsUsed = std::max(
            result.maximumGjkIterationsUsed, collision.gjkIterations);
        if (!collision.validInput || !collision.converged) {
            ++result.invalidNarrowPhasePairs;
            if (!collision.validInput) ++result.invalidGjkInputPairs;
            else ++result.nonConvergedGjkPairs;
            continue;
        }
        const bool speculativeContact =
            !collision.intersecting &&
            settings_.speculativeContactDistanceMeters > 0.0f &&
            std::isfinite(collision.distance) &&
            collision.distance <= settings_.speculativeContactDistanceMeters;
        if (!collision.intersecting && !speculativeContact) continue;

        // GJK can identify a touching/intersecting pair while EPA cannot form
        // a reliable penetration tetrahedron. Do not drop that pair: construct
        // a zero-depth support-plane manifold so its closing velocity is still
        // cancelled. Without this fallback some grains receive gravity for a
        // whole step and then rebound when EPA later finds a deeper overlap.
        const bool epaTouchingFallback =
            collision.intersecting && !collision.penetrationValid;
        if (epaTouchingFallback) ++result.touchingPairs;

        // A near-contact manifold has positive separation and zero penetration
        // bias. The solver only cancels closing velocity, avoiding the repeated
        // gravity-fall / penetration-correction cycle at tiny gaps.
        const ContactManifold manifold =
            (speculativeContact || epaTouchingFallback)
            ? makeImpactManifold(
                shapeA, shapeB, collision, settings_.manifold,
                bodies_[pair.indexA].isStatic, bodies_[pair.indexB].isStatic)
            : buildContactManifold(shapeA, shapeB, collision, settings_.manifold);
        if (!manifold.valid || manifold.points.empty()) {
            ++result.invalidNarrowPhasePairs;
            ++result.invalidManifoldPairs;
            continue;
        }

        ContactSolverBody solverA = predicted[pair.indexA];
        ContactSolverBody solverB = predicted[pair.indexB];
        ContactWarmStart warmStart = nextPersistence.prepareWarmStart(
            {pair.idA, pair.idB}, solverA, solverB, manifold,
            currentFrame, timeStepSeconds, settings_.persistence);

        ContactSolverSettings solverSettings = settings_.solver;
        solverSettings.timeStepSeconds = timeStepSeconds;
        const GranularContactResult granularSolved =
            solveGranularContactImpulses(
                solverA, solverB, manifold, solverSettings,
                settings_.granularContact, &warmStart);
        const ContactSolveResult& solved = granularSolved.contact;
        if (!granularSolved.valid || !solved.valid) {
            ++result.invalidNarrowPhasePairs;
            ++result.invalidSolverPairs;
            continue;
        }
        if (!nextPersistence.storeSolvedContacts(
                {pair.idA, pair.idB}, solverA, solverB,
                manifold, solved, currentFrame, timeStepSeconds)) {
            return result;
        }

        predicted[pair.indexA] = solverA;
        predicted[pair.indexB] = solverB;
        ++result.confirmedContacts;
        ++result.solvedPairs;
        result.manifoldPoints += manifold.points.size();
        result.warmStartedPoints += solved.warmStartedCount;
        result.maximumEpaPenetrationDepth = std::max(
            result.maximumEpaPenetrationDepth, collision.penetrationDepth);
        if (manifold.penetrationDepth > result.maximumPenetrationDepth) {
            result.maximumPenetrationDepth = manifold.penetrationDepth;
            result.epaPenetrationAtMaximumManifoldDepth =
                collision.penetrationDepth;
            result.maximumPenetrationBodyA = pair.idA;
            result.maximumPenetrationBodyB = pair.idB;
        }
        result.totalNormalImpulseNs += solved.totalNormalImpulseNs;
        result.totalFrictionImpulseNs += solved.totalFrictionImpulseNs;
        result.totalRollingResistanceImpulseNsM +=
            granularSolved.rollingAngularImpulseNsM.length();
        result.totalTorsionalResistanceImpulseNsM +=
            granularSolved.torsionalAngularImpulseNsM.length();
        result.totalGranularDissipatedEnergyJ +=
            granularSolved.dissipatedRotationalEnergyJ;
    }

    // Discrete end-of-step impulses preserve the legacy velocity correction
    // for bodies that did not have a TOI during this step. Bodies that already
    // advanced through a CCD event keep their event-integrated trajectory.
    for (std::size_t i = 0U; i < count; ++i) {
        if (bodies_[i].isStatic) continue;
        if (!ccdImpacted[i]) {
            predicted[i].position +=
                (predicted[i].linearVelocity - preDiscreteVelocities[i]) *
                timeStepSeconds;
            predicted[i].orientation = integrateOrientation(
                originalOrientations[i], predicted[i].angularVelocity,
                timeStepSeconds);
        }
        if (!finite(predicted[i].position) ||
            !finite(predicted[i].orientation) ||
            !finite(predicted[i].linearVelocity) ||
            !finite(predicted[i].angularVelocity)) {
            return result;
        }
    }

    result.expiredContactPairs = nextPersistence.prune(
        currentFrame, settings_.maximumContactCacheAgeFrames);
    const float sleepLinearThresholdSquared =
        settings_.sleepLinearVelocityThresholdMPerS *
        settings_.sleepLinearVelocityThresholdMPerS;
    const float sleepAngularThresholdSquared =
        settings_.sleepAngularVelocityThresholdRadPerS *
        settings_.sleepAngularVelocityThresholdRadPerS;
    for (std::size_t i = 0U; i < count; ++i) {
        SimulationBody& body = bodies_[i];
        if (!body.isStatic) {
            // Apply dissipative granular damping after contact impulses. This
            // attenuates solver-induced residual motion in the same step,
            // instead of allowing every contact solve to re-inject it before
            // the next frame's damping pass.
            if (settings_.linearDampingPerSecond > 0.0f) {
                const float factor = std::exp(
                    -settings_.linearDampingPerSecond * timeStepSeconds);
                predicted[i].linearVelocity *= factor;
            }
            if (settings_.angularDampingPerSecond > 0.0f) {
                const float factor = std::exp(
                    -settings_.angularDampingPerSecond * timeStepSeconds);
                predicted[i].angularVelocity *= factor;
            }
            const bool quiet =
                predicted[i].linearVelocity.lengthSquared() <=
                    sleepLinearThresholdSquared &&
                predicted[i].angularVelocity.lengthSquared() <=
                    sleepAngularThresholdSquared;
            if (quiet) {
                body.sleepTimerSeconds += timeStepSeconds;
                if (body.isSleeping ||
                    body.sleepTimerSeconds >= settings_.sleepTimeThresholdSeconds) {
                    body.isSleeping = true;
                    predicted[i].linearVelocity = {};
                    predicted[i].angularVelocity = {};
                }
            } else {
                body.isSleeping = false;
                body.sleepTimerSeconds = 0.0f;
            }
        }
        body.motion = predicted[i];
    }
    persistence_ = std::move(nextPersistence);
    ++frameIndex_;
    result.frameIndex = frameIndex_;
    result.valid = true;
    return result;
}

} // namespace yw::physics::bpsnext
