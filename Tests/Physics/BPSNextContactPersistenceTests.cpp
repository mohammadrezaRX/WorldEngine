#include "YourWorld/Physics/BPSNext/ContactPersistence.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <utility>
#include <vector>

using yw::Vec3;
using yw::physics::bpsnext::ContactManifold;
using yw::physics::bpsnext::ContactPairKey;
using yw::physics::bpsnext::ContactPersistence;
using yw::physics::bpsnext::ContactPersistenceSettings;
using yw::physics::bpsnext::ContactPersistenceStats;
using yw::physics::bpsnext::ContactSolverBody;
using yw::physics::bpsnext::ContactSolverSettings;
using yw::physics::bpsnext::GeometryMassProperties;
using yw::physics::bpsnext::ManifoldPoint;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::Triangle;
using yw::physics::bpsnext::makeDynamicContactBody;
using yw::physics::bpsnext::makeStaticContactBody;
using yw::physics::bpsnext::solveContactImpulses;

namespace {

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
    {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
    {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2}
}};

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

bool near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

std::vector<Vec3> cubeVertices() {
    return {
        {-0.5f,-0.5f,-0.5f}, {0.5f,-0.5f,-0.5f},
        {0.5f,0.5f,-0.5f}, {-0.5f,0.5f,-0.5f},
        {-0.5f,-0.5f,0.5f}, {0.5f,-0.5f,0.5f},
        {0.5f,0.5f,0.5f}, {-0.5f,0.5f,0.5f}
    };
}

Quaternion axisAngle(Vec3 axis, float angle) {
    axis = axis.normalized();
    const float half = 0.5f * angle;
    const float sine = std::sin(half);
    return {std::cos(half), axis.x * sine, axis.y * sine, axis.z * sine};
}

ContactManifold makeContact(
    const Vec3& anchor, std::uint32_t featureA = 4U,
    std::uint32_t featureB = 9U, const Vec3& normal = {0,1,0}) {
    ContactManifold manifold;
    manifold.valid = true;
    manifold.normal = normal.normalized();
    ManifoldPoint point;
    point.pointA = anchor;
    point.pointB = anchor;
    point.position = anchor;
    point.separation = 0.0f;
    point.featureA = featureA;
    point.featureB = featureB;
    manifold.points.push_back(point);
    return manifold;
}

} // namespace

int main() {
    ParticleGeometry cube;
    if (!cube.buildConvex(
            cubeVertices(),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("cache test cube geometry builds");
    }
    const GeometryMassProperties mass =
        cube.makeMassProperties(1.0f, 1.0f);
    if (!mass.valid) return fail("cache test mass properties are valid");

    constexpr ContactPairKey pair{1001U, 2002U};
    constexpr float dt = 1.0f / 60.0f;
    ContactSolverSettings solverSettings;
    solverSettings.timeStepSeconds = dt;
    solverSettings.baumgarteFactor = 0.0f;
    solverSettings.restitutionVelocityThreshold = 0.0f;
    solverSettings.enableFriction = false;

    ContactPersistence persistence;
    ContactPersistenceStats stats;

    // First frame has no cache: the solver computes a fresh impulse.
    ContactSolverBody floor = makeStaticContactBody(
        {0,0,0}, 0.0f, 0.6f, 0.4f);
    ContactSolverBody body = makeDynamicContactBody(
        mass, {0,1,0}, {}, {0,-1,0});
    ContactManifold firstManifold = makeContact({0,0.5f,0});
    auto warm = persistence.prepareWarmStart(
        pair, floor, body, firstManifold, 1U, dt, {}, &stats);
    if (warm.valid || stats.newPoints != 1U) {
        return fail("first-seen contact is correctly classified as new");
    }

    auto solved = solveContactImpulses(
        floor, body, firstManifold, solverSettings);
    if (!solved.valid || !near(solved.normalImpulseNs[0], 1.0f, 2.0e-4f)) {
        return fail("first frame produces the expected normal impulse");
    }
    if (!persistence.storeSolvedContacts(
            pair, floor, body, firstManifold, solved, 1U, dt)) {
        return fail("first frame contact impulse is cached");
    }
    if (persistence.cachedPairCount() != 1U)
        return fail("one contact pair is retained");

    // Both bodies translate together between frames and the contact point moves
    // slightly in local coordinates. Matching must use body-local anchors,
    // not stale world-space points.
    floor = makeStaticContactBody({0.01f,0,0}, 0.0f, 0.6f, 0.4f);
    body = makeDynamicContactBody(
        mass, {0.01f,1,0}, {}, {0,-1,0});
    ContactManifold secondManifold = makeContact({0.012f,0.5f,0.001f});
    warm = persistence.prepareWarmStart(
        pair, floor, body, secondManifold, 2U, dt, {}, &stats);
    if (!warm.valid || warm.contactCount != 1U ||
        warm.matchedCount != 1U || stats.matchedPoints != 1U ||
        !near(warm.normalImpulseNs[0], 1.0f, 2.0e-4f)) {
        return fail("local anchors preserve a contact across small body motion");
    }

    solved = solveContactImpulses(
        floor, body, secondManifold, solverSettings, &warm);
    if (!solved.valid || solved.warmStartedCount != 1U ||
        !near(body.linearVelocity.y, 0.0f, 2.0e-4f) ||
        !near(solved.normalImpulseNs[0], 1.0f, 2.0e-4f)) {
        return fail("warm-started impulse is applied then iteratively stabilized");
    }

    // A matched resting contact must not receive restitution again merely
    // because gravity made it close slightly during the next frame.
    ContactSolverBody restingWithRestitution = makeDynamicContactBody(
        mass, {0.01f,1,0}, {}, {0,-0.2f,0}, {}, 0.5f);
    const auto noRepeatedBounce = solveContactImpulses(
        floor, restingWithRestitution, secondManifold,
        solverSettings, &warm);
    if (!noRepeatedBounce.valid ||
        !near(restingWithRestitution.linearVelocity.y, 0.0f, 2.0e-4f)) {
        return fail("persistent contacts do not retrigger restitution");
    }

    if (!persistence.storeSolvedContacts(
            pair, floor, body, secondManifold, solved, 2U, dt)) {
        return fail("updated contact cache is committed");
    }

    // A changed feature ID must not inherit an unrelated impulse.
    ContactManifold changedFeature = makeContact(
        {0.012f,0.5f,0.001f}, 77U, 88U);
    warm = persistence.prepareWarmStart(
        pair, floor, body, changedFeature, 3U, dt, {}, &stats);
    if (!warm.valid || warm.matchedCount != 0U ||
        stats.newPoints != 1U || stats.unmatchedCachedPoints != 1U ||
        warm.normalImpulseNs[0] != 0.0f) {
        return fail("feature changes do not reuse stale contact impulses");
    }

    // A contact displaced beyond the local-anchor tolerance is new even when
    // its face identifiers remain identical.
    ContactManifold movedContact = makeContact({0.2f,0.5f,0.001f});
    warm = persistence.prepareWarmStart(
        pair, floor, body, movedContact, 3U, dt, {}, &stats);
    if (!warm.valid || warm.matchedCount != 0U || stats.newPoints != 1U) {
        return fail("local-anchor drift beyond tolerance invalidates the match");
    }

    // Normals that diverge too far are not warm-started.
    ContactManifold flipped = makeContact(
        {0.012f,0.5f,0.001f}, 4U, 9U, {0,-1,0});
    warm = persistence.prepareWarmStart(
        pair, floor, body, flipped, 3U, dt, {}, &stats);
    if (warm.valid || stats.newPoints != 1U) {
        return fail("large normal change invalidates the cached patch");
    }

    // A small common rotation preserves local anchors and the local normal.
    const Quaternion rotation = axisAngle({0,0,1}, 0.15f);
    const auto rotatePoint = [&](const Vec3& p) {
        const Vec3 v = p - Vec3{0.01f,0,0};
        const Vec3 u{rotation.x, rotation.y, rotation.z};
        const Vec3 t = cross(u, v) * 2.0f;
        return Vec3{0.01f,0,0} + v + t * rotation.w + cross(u,t);
    };
    ContactSolverBody rotatedFloor = makeStaticContactBody(
        {0.01f,0,0}, 0.0f, 0.6f, 0.4f);
    rotatedFloor.orientation = rotation;
    const Vec3 rotatedBodyPosition = rotatePoint({0.01f,1,0});
    ContactSolverBody rotatedBody = makeDynamicContactBody(
        mass, rotatedBodyPosition, rotation, {0,0,0});
    const Vec3 rotatedAnchor = rotatePoint({0.012f,0.5f,0.001f});
    ContactManifold rotatedManifold = makeContact(
        rotatedAnchor, 4U, 9U,
        {-std::sin(0.15f), std::cos(0.15f), 0.0f});
    warm = persistence.prepareWarmStart(
        pair, rotatedFloor, rotatedBody, rotatedManifold, 3U, dt, {}, &stats);
    if (!warm.valid || warm.matchedCount != 1U) {
        return fail("body rotation preserves locally identified contact");
    }

    // Friction impulse is cached in body A's local frame and follows that
    // body's orientation when the same contact patch rotates in world space.
    ContactPersistence frictionCache;
    ContactSolverBody frictionFloor = makeStaticContactBody(
        {0,0,0}, 0.0f, 0.6f, 0.4f);
    ContactSolverBody slider = makeDynamicContactBody(
        mass, {0,1,0}, {}, {2,-1,0}, {}, 0.0f, 0.6f, 0.4f);
    ContactManifold slidingContact = makeContact({0,0.5f,0});
    ContactSolverSettings frictionSettings = solverSettings;
    frictionSettings.enableFriction = true;
    const auto frictionSolved = solveContactImpulses(
        frictionFloor, slider, slidingContact, frictionSettings);
    if (!frictionSolved.valid ||
        frictionSolved.frictionImpulseWorld[0].x >= -1.0e-4f ||
        !frictionCache.storeSolvedContacts(
            {3001U,4002U}, frictionFloor, slider, slidingContact,
            frictionSolved, 10U, dt)) {
        return fail("tangential impulse is stored for persistence");
    }

    const Quaternion quarterTurn =
        axisAngle({0,0,1}, 1.57079632679f);
    ContactSolverBody turnedFloor = makeStaticContactBody(
        {0,0,0}, 0.0f, 0.6f, 0.4f);
    turnedFloor.orientation = quarterTurn;
    ContactSolverBody turnedSlider = makeDynamicContactBody(
        mass, {-1,0,0}, quarterTurn, {0,0,0});
    ContactManifold turnedContact = makeContact(
        {-0.5f,0,0}, 4U, 9U, {-1,0,0});
    const auto turnedWarm = frictionCache.prepareWarmStart(
        {3001U,4002U}, turnedFloor, turnedSlider, turnedContact,
        11U, dt);
    if (!turnedWarm.valid || turnedWarm.matchedCount != 1U ||
        turnedWarm.frictionImpulseWorld[0].y >= -1.0e-4f ||
        std::abs(turnedWarm.frictionImpulseWorld[0].x) > 2.0e-4f) {
        return fail("cached friction impulse rotates with the reference body");
    }

    // A changed pair ID is isolated, and inactive contacts are pruned.
    const ContactPairKey otherPair{1001U, 3003U};
    warm = persistence.prepareWarmStart(
        otherPair, floor, body, secondManifold, 3U, dt);
    if (warm.valid) return fail("different body pair cannot read this cache entry");

    ContactPersistenceSettings shortLifetime;
    shortLifetime.maximumFramesWithoutContact = 1U;
    warm = persistence.prepareWarmStart(
        pair, floor, body, secondManifold, 4U, dt, shortLifetime, &stats);
    if (warm.valid) return fail("expired contact does not warm start");
    if (persistence.prune(4U, 1U) != 1U ||
        persistence.cachedPairCount() != 0U) {
        return fail("inactive pair cache is pruned");
    }

    // Invalid IDs and invalid persistence tolerances are rejected.
    warm = persistence.prepareWarmStart(
        {0U, 2U}, floor, body, secondManifold, 5U, dt);
    if (warm.valid) return fail("zero body ID is rejected");
    ContactPersistenceSettings invalidSettings;
    invalidSettings.localAnchorMatchTolerance = 0.0f;
    warm = persistence.prepareWarmStart(
        pair, floor, body, secondManifold, 5U, dt, invalidSettings);
    if (warm.valid) return fail("zero anchor tolerance is rejected");

    std::cout << "PASS: BPSNext local-anchor contact persistence and warm starting.\n";
    return 0;
}
