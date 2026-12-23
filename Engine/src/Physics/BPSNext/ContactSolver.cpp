#include "YourWorld/Physics/BPSNext/ContactSolver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

bool finite(const GeometryMassProperties& p) noexcept {
    if (!p.valid || !std::isfinite(p.massKg) || p.massKg <= 0.0f)
        return false;
    for (float value : p.inertiaTensorKgM2) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

bool materialValid(float restitution, float staticFriction,
                   float dynamicFriction) noexcept {
    return std::isfinite(restitution) && restitution >= 0.0f &&
        restitution <= 1.0f && std::isfinite(staticFriction) &&
        staticFriction >= 0.0f && std::isfinite(dynamicFriction) &&
        dynamicFriction >= 0.0f && dynamicFriction <= staticFriction;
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
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(u, v) * 2.0f;
    return v + twiceCross * q.w + cross(u, twiceCross);
}

Vec3 inverseRotate(const Vec3& v, const Quaternion& q) noexcept {
    return rotate(v, Quaternion{q.w, -q.x, -q.y, -q.z});
}

Vec3 inverseInertiaWorld(
    const ContactSolverBody& body, const Vec3& worldTorqueImpulse) noexcept {
    if (body.inverseMass <= 0.0f || !body.massProperties.valid) return {};
    const Vec3 local = inverseRotate(worldTorqueImpulse, body.orientation);
    const Vec3 localDelta = body.massProperties.inverseInertiaMultiply(local);
    return rotate(localDelta, body.orientation);
}

Vec3 velocityAtPoint(
    const ContactSolverBody& body, const Vec3& relativePoint) noexcept {
    return body.linearVelocity + cross(body.angularVelocity, relativePoint);
}

float effectiveMassInverse(
    const ContactSolverBody& a, const ContactSolverBody& b,
    const Vec3& rA, const Vec3& rB, const Vec3& axis) noexcept {
    const Vec3 angularA = inverseInertiaWorld(a, cross(rA, axis));
    const Vec3 angularB = inverseInertiaWorld(b, cross(rB, axis));
    const float angularTermA = dot(axis, cross(angularA, rA));
    const float angularTermB = dot(axis, cross(angularB, rB));
    return a.inverseMass + b.inverseMass +
        std::max(angularTermA, 0.0f) + std::max(angularTermB, 0.0f);
}

void applyImpulse(
    ContactSolverBody& body, const Vec3& relativePoint,
    const Vec3& impulse) noexcept {
    if (body.inverseMass <= 0.0f) return;
    body.linearVelocity += impulse * body.inverseMass;
    body.angularVelocity += inverseInertiaWorld(
        body, cross(relativePoint, impulse));
}

bool validBody(const ContactSolverBody& body) noexcept {
    if (!body.valid || !finite(body.position) ||
        !finite(body.linearVelocity) || !finite(body.angularVelocity) ||
        !finite(body.orientation) || !materialValid(
            body.restitution, body.staticFriction, body.dynamicFriction) ||
        !std::isfinite(body.inverseMass) || body.inverseMass < 0.0f) {
        return false;
    }
    if (body.inverseMass > 0.0f) {
        if (!finite(body.massProperties)) return false;
        const float expected = 1.0f / body.massProperties.massKg;
        if (!std::isfinite(expected) ||
            std::abs(expected - body.inverseMass) >
                std::max(1.0e-5f, expected * 1.0e-4f)) {
            return false;
        }
    }
    return true;
}

struct ContactAccumulation final {
    Vec3 rA{};
    Vec3 rB{};
    float accumulatedNormal = 0.0f;
    Vec3 accumulatedFriction{};
    float targetRestitutionSpeed = 0.0f;
    float biasSpeed = 0.0f;
};

} // namespace

ContactSolverBody makeDynamicContactBody(
    const GeometryMassProperties& massProperties,
    const Vec3& worldPosition,
    const Quaternion& orientation,
    const Vec3& linearVelocity,
    const Vec3& angularVelocity,
    float restitution,
    float staticFriction,
    float dynamicFriction) noexcept {
    ContactSolverBody body;
    if (!finite(massProperties) || !finite(worldPosition) ||
        !finite(orientation) || !finite(linearVelocity) ||
        !finite(angularVelocity) ||
        !materialValid(restitution, staticFriction, dynamicFriction)) {
        return body;
    }
    const double q2 = static_cast<double>(orientation.w) * orientation.w +
        static_cast<double>(orientation.x) * orientation.x +
        static_cast<double>(orientation.y) * orientation.y +
        static_cast<double>(orientation.z) * orientation.z;
    if (!std::isfinite(q2) || q2 <= 1.0e-20) return body;

    body.position = worldPosition;
    body.linearVelocity = linearVelocity;
    body.angularVelocity = angularVelocity;
    body.orientation = normalized(orientation);
    body.massProperties = massProperties;
    body.inverseMass = 1.0f / massProperties.massKg;
    body.restitution = restitution;
    body.staticFriction = staticFriction;
    body.dynamicFriction = dynamicFriction;
    body.valid = std::isfinite(body.inverseMass) && body.inverseMass > 0.0f;
    return body;
}

ContactSolverBody makeStaticContactBody(
    const Vec3& worldPosition,
    float restitution,
    float staticFriction,
    float dynamicFriction) noexcept {
    ContactSolverBody body;
    if (!finite(worldPosition) ||
        !materialValid(restitution, staticFriction, dynamicFriction)) {
        return body;
    }
    body.position = worldPosition;
    body.inverseMass = 0.0f;
    body.restitution = restitution;
    body.staticFriction = staticFriction;
    body.dynamicFriction = dynamicFriction;
    body.valid = true;
    return body;
}

ContactSolveResult solveContactImpulses(
    ContactSolverBody& a,
    ContactSolverBody& b,
    const ContactManifold& manifold,
    const ContactSolverSettings& settings,
    const ContactWarmStart* warmStart) noexcept {
    ContactSolveResult result;
    if (!validBody(a) || !validBody(b) ||
        (a.inverseMass == 0.0f && b.inverseMass == 0.0f) ||
        !manifold.valid || manifold.points.empty() ||
        manifold.points.size() > 4U || !finite(manifold.normal) ||
        manifold.normal.lengthSquared() <= 0.9f ||
        settings.velocityIterations == 0U ||
        settings.velocityIterations > 128U ||
        !std::isfinite(settings.timeStepSeconds) ||
        settings.timeStepSeconds <= 0.0f ||
        !std::isfinite(settings.penetrationSlopMeters) ||
        settings.penetrationSlopMeters < 0.0f ||
        !std::isfinite(settings.baumgarteFactor) ||
        settings.baumgarteFactor < 0.0f || settings.baumgarteFactor > 1.0f ||
        !std::isfinite(settings.maximumBiasSpeed) ||
        settings.maximumBiasSpeed < 0.0f ||
        !std::isfinite(settings.restitutionVelocityThreshold) ||
        settings.restitutionVelocityThreshold < 0.0f) {
        return result;
    }
    if (warmStart != nullptr && warmStart->valid) {
        if (warmStart->contactCount > 4U ||
            warmStart->matchedCount > warmStart->contactCount ||
            !std::isfinite(warmStart->previousTimeStepSeconds) ||
            warmStart->previousTimeStepSeconds <= 0.0f) {
            return result;
        }
        for (std::uint32_t i = 0U; i < warmStart->contactCount; ++i) {
            if (!std::isfinite(warmStart->normalImpulseNs[i]) ||
                warmStart->normalImpulseNs[i] < 0.0f ||
                !finite(warmStart->frictionImpulseWorld[i])) {
                return result;
            }
        }
    }

    const Vec3 normal = manifold.normal.normalized();
    const float restitution = std::max(a.restitution, b.restitution);
    const float staticFriction = std::sqrt(
        a.staticFriction * b.staticFriction);
    const float dynamicFriction = std::sqrt(
        a.dynamicFriction * b.dynamicFriction);
    std::vector<ContactAccumulation> contacts;
    contacts.reserve(manifold.points.size());

    for (std::size_t pointIndex = 0U;
         pointIndex < manifold.points.size(); ++pointIndex) {
        const ManifoldPoint& point = manifold.points[pointIndex];
        if (!finite(point.pointA) || !finite(point.pointB) ||
            !finite(point.position) || !std::isfinite(point.separation) ||
            point.separation > 1.0e-3f) {
            return result;
        }
        ContactAccumulation contact;
        contact.rA = point.pointA - a.position;
        contact.rB = point.pointB - b.position;

        const Vec3 relativeVelocity =
            velocityAtPoint(b, contact.rB) -
            velocityAtPoint(a, contact.rA);
        const float initialNormalSpeed = dot(relativeVelocity, normal);
        const bool persistedContact =
            warmStart != nullptr && warmStart->valid &&
            pointIndex < warmStart->contactCount &&
            warmStart->matched[pointIndex];
        if (!persistedContact &&
            initialNormalSpeed < -settings.restitutionVelocityThreshold) {
            contact.targetRestitutionSpeed =
                -restitution * initialNormalSpeed;
        }
        const float penetration = std::max(
            -point.separation - settings.penetrationSlopMeters, 0.0f);
        contact.biasSpeed = std::min(
            settings.baumgarteFactor * penetration /
                settings.timeStepSeconds,
            settings.maximumBiasSpeed);
        contacts.push_back(contact);
    }

    // Warm starting applies the previous frame's accumulated impulses before
    // iterative refinement. Impulses are scaled by the bounded time-step ratio.
    if (warmStart != nullptr && warmStart->valid) {
        const float rawRatio =
            settings.timeStepSeconds / warmStart->previousTimeStepSeconds;
        const float timeStepRatio = std::clamp(rawRatio, 0.25f, 4.0f);
        const std::uint32_t count = std::min(
            static_cast<std::uint32_t>(contacts.size()),
            warmStart->contactCount);
        for (std::uint32_t i = 0U; i < count; ++i) {
            ContactAccumulation& contact = contacts[i];
            contact.accumulatedNormal =
                warmStart->normalImpulseNs[i] * timeStepRatio;
            Vec3 friction = settings.enableFriction
                ? warmStart->frictionImpulseWorld[i] * timeStepRatio
                : Vec3{};
            friction -= normal * dot(friction, normal);
            const float frictionLength = friction.length();
            const float frictionLimit =
                staticFriction * contact.accumulatedNormal;
            if (frictionLength > frictionLimit && frictionLength > 1.0e-9f) {
                friction *= frictionLimit / frictionLength;
            }
            contact.accumulatedFriction = friction;
            if (contact.accumulatedNormal > 0.0f ||
                contact.accumulatedFriction.lengthSquared() > 0.0f) {
                const Vec3 impulse =
                    normal * contact.accumulatedNormal +
                    contact.accumulatedFriction;
                applyImpulse(a, contact.rA, -impulse);
                applyImpulse(b, contact.rB, impulse);
                ++result.warmStartedCount;
            }
        }
    }

    result.valid = true;
    result.contactCount = static_cast<std::uint32_t>(contacts.size());
    const float inverseMassSum = a.inverseMass + b.inverseMass;
    if (inverseMassSum <= 0.0f) {
        result.valid = false;
        return result;
    }

    for (std::uint32_t iteration = 0U;
         iteration < settings.velocityIterations; ++iteration) {
        result.iterations = iteration + 1U;
        float maximumResidual = 0.0f;
        for (ContactAccumulation& contact : contacts) {
            const float denominator = effectiveMassInverse(
                a, b, contact.rA, contact.rB, normal);
            if (!std::isfinite(denominator) || denominator <= 1.0e-9f) {
                continue;
            }

            const Vec3 relativeVelocity =
                velocityAtPoint(b, contact.rB) -
                velocityAtPoint(a, contact.rA);
            const float normalSpeed = dot(relativeVelocity, normal);
            const float deltaImpulse =
                (contact.biasSpeed + contact.targetRestitutionSpeed -
                 normalSpeed) / denominator;
            const float previous = contact.accumulatedNormal;
            contact.accumulatedNormal = std::max(
                previous + deltaImpulse, 0.0f);
            const float applied = contact.accumulatedNormal - previous;

            if (applied != 0.0f) {
                const Vec3 impulse = normal * applied;
                applyImpulse(a, contact.rA, -impulse);
                applyImpulse(b, contact.rB, impulse);
            }

            // Coulomb friction is accumulated as a world-space tangent vector.
            // This avoids independently clamping two arbitrary tangent axes.
            if (settings.enableFriction &&
                contact.accumulatedNormal > 0.0f) {
                const Vec3 frictionRelativeVelocity =
                    velocityAtPoint(b, contact.rB) -
                    velocityAtPoint(a, contact.rA);
                const Vec3 tangentVelocity = frictionRelativeVelocity -
                    normal * dot(frictionRelativeVelocity, normal);
                const float tangentSpeed = tangentVelocity.length();
                if (std::isfinite(tangentSpeed) && tangentSpeed > 1.0e-7f) {
                    const Vec3 tangent = tangentVelocity / tangentSpeed;
                    const float tangentDenominator = effectiveMassInverse(
                        a, b, contact.rA, contact.rB, tangent);
                    if (std::isfinite(tangentDenominator) &&
                        tangentDenominator > 1.0e-9f) {
                        const Vec3 previousFriction =
                            contact.accumulatedFriction;
                        Vec3 candidateFriction = previousFriction -
                            tangent * (tangentSpeed / tangentDenominator);
                        const float candidateLength =
                            candidateFriction.length();
                        const float staticLimit =
                            staticFriction * contact.accumulatedNormal;
                        if (candidateLength > staticLimit) {
                            const float dynamicLimit =
                                dynamicFriction * contact.accumulatedNormal;
                            candidateFriction = candidateLength > 1.0e-9f
                                ? candidateFriction *
                                    (dynamicLimit / candidateLength)
                                : Vec3{};
                        }
                        contact.accumulatedFriction = candidateFriction;
                        const Vec3 frictionDelta =
                            candidateFriction - previousFriction;
                        if (frictionDelta.lengthSquared() > 0.0f) {
                            applyImpulse(a, contact.rA, -frictionDelta);
                            applyImpulse(b, contact.rB, frictionDelta);
                        }
                    }
                }
            }

            maximumResidual = std::max(
                maximumResidual,
                std::max(contact.biasSpeed + contact.targetRestitutionSpeed -
                    dot(velocityAtPoint(b, contact.rB) -
                        velocityAtPoint(a, contact.rA), normal), 0.0f));
        }

        if (iteration + 1U == settings.velocityIterations) {
            result.maximumNormalResidual = maximumResidual;
        }
    }

    for (std::size_t i = 0U; i < contacts.size(); ++i) {
        const ContactAccumulation& contact = contacts[i];
        result.totalNormalImpulseNs += contact.accumulatedNormal;
        result.totalFrictionImpulseNs += contact.accumulatedFriction.length();
        result.normalImpulseNs[i] = contact.accumulatedNormal;
        result.frictionImpulseWorld[i] = contact.accumulatedFriction;
    }
    result.valid = std::isfinite(result.totalNormalImpulseNs) &&
        std::isfinite(result.totalFrictionImpulseNs) &&
        finite(a.linearVelocity) && finite(b.linearVelocity) &&
        finite(a.angularVelocity) && finite(b.angularVelocity);
    return result;
}

} // namespace yw::physics::bpsnext
