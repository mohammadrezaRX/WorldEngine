#include "YourWorld/Physics/BPSNext/ContactSolver.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <vector>
#include <utility>

using yw::Vec3;
using yw::physics::bpsnext::ContactManifold;
using yw::physics::bpsnext::ContactSolverBody;
using yw::physics::bpsnext::ContactSolverSettings;
using yw::physics::bpsnext::GeometryMassProperties;
using yw::physics::bpsnext::ManifoldPoint;
using yw::physics::bpsnext::ParticleGeometry;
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

yw::physics::bpsnext::Quaternion axisAngle(
    Vec3 axis, float angle) {
    axis = axis.normalized();
    const float half = 0.5f * angle;
    const float sine = std::sin(half);
    return {std::cos(half), axis.x * sine, axis.y * sine, axis.z * sine};
}

ContactManifold onePointManifold(
    const Vec3& normal, const Vec3& pointA,
    const Vec3& pointB, float separation) {
    ContactManifold manifold;
    manifold.valid = true;
    manifold.normal = normal.normalized();
    manifold.penetrationDepth = std::max(-separation, 0.0f);
    ManifoldPoint point;
    point.pointA = pointA;
    point.pointB = pointB;
    point.position = (pointA + pointB) * 0.5f;
    point.separation = separation;
    manifold.points.push_back(point);
    return manifold;
}

} // namespace

int main() {
    ParticleGeometry cube;
    if (!cube.buildConvex(
            cubeVertices(),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("unit cube geometry builds");
    }
    const GeometryMassProperties mass =
        cube.makeMassProperties(1.0f, 1.0f);
    if (!mass.valid || !near(mass.inertiaTensorKgM2[0], 1.0f/6.0f, 1.0e-5f))
        return fail("cube provides its full geometry-derived inertia");

    ContactSolverSettings settings;
    settings.baumgarteFactor = 0.0f;
    settings.restitutionVelocityThreshold = 0.0f;
    settings.enableFriction = false;

    // Equal masses, head-on, zero restitution: momentum is shared and the
    // relative normal speed is removed.
    ContactSolverBody a = makeDynamicContactBody(
        mass, {0,0,0}, {}, {1,0,0});
    ContactSolverBody b = makeDynamicContactBody(
        mass, {1,0,0}, {}, {-1,0,0});
    ContactManifold centerHit = onePointManifold(
        {1,0,0}, {0.5f,0,0}, {0.5f,0,0}, 0.0f);
    auto solved = solveContactImpulses(a, b, centerHit, settings);
    if (!solved.valid || !near(solved.totalNormalImpulseNs, 1.0f, 2.0e-4f) ||
        !near(a.linearVelocity.x, 0.0f, 2.0e-4f) ||
        !near(b.linearVelocity.x, 0.0f, 2.0e-4f)) {
        return fail("normal impulse resolves equal-mass head-on impact");
    }

    // Restitution of 0.5 should reverse the relative speed at half magnitude.
    a = makeDynamicContactBody(mass, {0,0,0}, {}, {1,0,0}, {}, 0.5f);
    b = makeDynamicContactBody(mass, {1,0,0}, {}, {-1,0,0}, {}, 0.5f);
    solved = solveContactImpulses(a, b, centerHit, settings);
    if (!solved.valid || !near(a.linearVelocity.x, -0.5f, 3.0e-4f) ||
        !near(b.linearVelocity.x, 0.5f, 3.0e-4f)) {
        return fail("restitution restores the configured fraction of impact speed");
    }

    // A static surface receives no response; the dynamic body's angular
    // response must come from the full local polyhedral inertia tensor.
    ContactSolverBody floor = makeStaticContactBody(
        {0,0,0}, 0.0f, 0.6f, 0.4f);
    ContactSolverBody falling = makeDynamicContactBody(
        mass, {0,0,0}, {}, {0,-1,0});
    ContactManifold offCenter = onePointManifold(
        {0,1,0}, {0.5f,0,0}, {0.5f,0,0}, 0.0f);
    solved = solveContactImpulses(floor, falling, offCenter, settings);
    if (!solved.valid || falling.angularVelocity.z <= 1.0e-4f ||
        !near(falling.linearVelocity.y, -0.6f, 2.0e-3f)) {
        return fail("off-centre impulse produces geometry-derived angular response");
    }
    if (floor.linearVelocity.lengthSquared() != 0.0f ||
        floor.angularVelocity.lengthSquared() != 0.0f) {
        return fail("static body remains immovable");
    }

    // A four-point patch on a symmetric face must not inject net spin.
    ContactManifold fourPoint;
    fourPoint.valid = true;
    fourPoint.normal = {0,1,0};
    for (float x : {-0.5f, 0.5f}) {
        for (float z : {-0.5f, 0.5f}) {
            ManifoldPoint point;
            point.pointA = {x,0.5f,z};
            point.pointB = point.pointA;
            point.position = point.pointA;
            point.separation = 0.0f;
            fourPoint.points.push_back(point);
        }
    }
    falling = makeDynamicContactBody(
        mass, {0,1,0}, {}, {0,-1,0});
    ContactSolverSettings patchSettings = settings;
    patchSettings.velocityIterations = 32U;
    solved = solveContactImpulses(floor, falling, fourPoint, patchSettings);
    if (!solved.valid || solved.contactCount != 4U ||
        !near(solved.totalNormalImpulseNs, 1.0f, 3.0e-3f) ||
        std::abs(falling.linearVelocity.y) > 3.0e-3f ||
        falling.angularVelocity.length() > 5.0e-3f) {
        return fail("symmetric four-point patch resolves without artificial spin");
    }

    // Rotating a non-spherical body must rotate its inverse inertia tensor
    // into world coordinates before applying an off-centre angular impulse.
    ParticleGeometry elongatedBox;
    auto elongatedVertices = cubeVertices();
    for (Vec3& vertex : elongatedVertices) {
        vertex.x *= 2.0f;
        vertex.y *= 1.0f;
        vertex.z *= 0.5f;
    }
    if (!elongatedBox.buildConvex(
            std::move(elongatedVertices),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("elongated box geometry builds");
    }
    const auto elongatedMass =
        elongatedBox.makeMassProperties(1.0f, 1.0f);
    if (!elongatedMass.valid ||
        !near(elongatedMass.inertiaTensorKgM2[0], 0.1041667f, 2.0e-5f) ||
        !near(elongatedMass.inertiaTensorKgM2[4], 0.3541667f, 2.0e-5f)) {
        return fail("elongated box has distinct principal inertias");
    }
    const ContactManifold rotatedInertiaHit = onePointManifold(
        {0,1,0}, {0,0,0.25f}, {0,0,0.25f}, 0.0f);
    auto identityBody = makeDynamicContactBody(
        elongatedMass, {0,0,0}, {}, {0,-1,0});
    auto rotatedBody = makeDynamicContactBody(
        elongatedMass, {0,0,0},
        axisAngle({0,0,1}, 1.57079632679f), {0,-1,0});
    solved = solveContactImpulses(floor, identityBody,
        rotatedInertiaHit, settings);
    const float identityAngularResponse =
        std::abs(identityBody.angularVelocity.x);
    ContactSolverBody rotatedFloor = makeStaticContactBody({0,0,0}, 0, 0.6f, 0.4f);
    const auto rotatedSolved = solveContactImpulses(
        rotatedFloor, rotatedBody, rotatedInertiaHit, settings);
    if (!solved.valid || !rotatedSolved.valid ||
        identityAngularResponse <= 1.0e-4f ||
        std::abs(rotatedBody.angularVelocity.x) >=
            identityAngularResponse * 0.6f) {
        return fail("world-space inertia follows body orientation");
    }

    // Penetration bias is capped and produces a bounded separating velocity.
    falling = makeDynamicContactBody(mass, {0,0,0}, {}, {});
    ContactManifold penetrating = onePointManifold(
        {0,1,0}, {0,0,0}, {0,0,0}, -0.2f);
    settings.baumgarteFactor = 0.2f;
    settings.maximumBiasSpeed = 1.25f;
    solved = solveContactImpulses(floor, falling, penetrating, settings);
    if (!solved.valid || falling.linearVelocity.y <= 0.0f ||
        falling.linearVelocity.y > 1.251f) {
        return fail("penetration bias stays within its configured speed cap");
    }

    // Static friction cancels a sufficiently small tangential slip at the
    // contact point, while dynamic friction is capped by mu_d * normalImpulse.
    settings.enableFriction = true;
    ContactSolverBody sliding = makeDynamicContactBody(
        mass, {0,1,0}, {}, {2,-1,0}, {}, 0.0f, 0.6f, 0.4f);
    ContactManifold floorContact = onePointManifold(
        {0,1,0}, {0,0.5f,0}, {0,0.5f,0}, 0.0f);
    solved = solveContactImpulses(floor, sliding, floorContact, settings);
    const Vec3 dynamicContactVelocity = sliding.linearVelocity +
        cross(sliding.angularVelocity, Vec3{0,-0.5f,0});
    if (!solved.valid || !near(solved.totalNormalImpulseNs, 1.0f, 2.0e-3f) ||
        !near(solved.totalFrictionImpulseNs, 0.4f, 2.0e-3f) ||
        !near(sliding.linearVelocity.x, 1.6f, 2.0e-3f) ||
        dynamicContactVelocity.x <= 0.0f) {
        return fail("dynamic Coulomb friction is capped by normal impulse");
    }

    sliding = makeDynamicContactBody(
        mass, {0,1,0}, {}, {0.1f,-1,0}, {}, 0.0f, 0.6f, 0.4f);
    solved = solveContactImpulses(floor, sliding, floorContact, settings);
    const Vec3 staticContactVelocity = sliding.linearVelocity +
        cross(sliding.angularVelocity, Vec3{0,-0.5f,0});
    if (!solved.valid || solved.totalFrictionImpulseNs <= 0.0f ||
        solved.totalFrictionImpulseNs > 0.6f * solved.totalNormalImpulseNs ||
        std::abs(staticContactVelocity.x) > 2.0e-3f) {
        return fail("static friction cancels low-speed slip without exceeding its cone");
    }

    // Invalid solver input must not alter body velocities.
    ContactSolverBody invalid = falling;
    invalid.valid = false;
    const Vec3 before = b.linearVelocity;
    solved = solveContactImpulses(invalid, b, centerHit, settings);
    if (solved.valid || b.linearVelocity.x != before.x)
        return fail("invalid body is rejected without partial mutation");

    settings.velocityIterations = 0U;
    solved = solveContactImpulses(floor, falling, centerHit, settings);
    if (solved.valid) return fail("zero solver iterations are rejected");

    std::cout << "PASS: BPSNext sequential normal impulses and rotational response.\n";
    return 0;
}
