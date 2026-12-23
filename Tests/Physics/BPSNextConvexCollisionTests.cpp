#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <vector>

namespace {

using yw::Vec3;
using yw::physics::bpsnext::ConvexInstance;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::Triangle;

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2},
    {4, 5, 6}, {4, 6, 7},
    {0, 4, 7}, {0, 7, 3},
    {1, 2, 6}, {1, 6, 5},
    {0, 1, 5}, {0, 5, 4},
    {3, 7, 6}, {3, 6, 2}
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
        {-0.5f, -0.5f, -0.5f}, {0.5f, -0.5f, -0.5f},
        {0.5f, 0.5f, -0.5f}, {-0.5f, 0.5f, -0.5f},
        {-0.5f, -0.5f, 0.5f}, {0.5f, -0.5f, 0.5f},
        {0.5f, 0.5f, 0.5f}, {-0.5f, 0.5f, 0.5f}
    };
}

Quaternion axisAngle(Vec3 axis, float angle) {
    axis = axis.normalized();
    const float half = 0.5f * angle;
    const float sine = std::sin(half);
    return {std::cos(half), axis.x * sine, axis.y * sine, axis.z * sine};
}

} // namespace

int main() {
    using yw::physics::bpsnext::collideConvex;

    ParticleGeometry cube;
    if (!cube.buildConvex(
            cubeVertices(),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("test cube geometry is valid");
    }

    ConvexInstance a{&cube, {0.0f, 0.0f, 0.0f}, {}, 8.0f};
    ConvexInstance b{&cube, {3.0f, 0.0f, 0.0f}, {}, 8.0f};

    // Both unit reference cubes are scaled to side length 2.
    const auto separated = collideConvex(a, b);
    if (!separated.validInput || !separated.converged ||
        separated.intersecting || separated.penetrationValid) {
        return fail("separated cubes produce a converged non-intersection");
    }
    if (!near(separated.distance, 1.0f, 2.0e-4f))
        return fail("GJK returns the exact axis-aligned cube gap");
    if (separated.normal.x < 0.99f ||
        std::abs(separated.normal.y) > 2.0e-4f ||
        std::abs(separated.normal.z) > 2.0e-4f) {
        return fail("separation normal points from A toward B");
    }
    if (!near(separated.pointA.x, 1.0f, 2.0e-4f) ||
        !near(separated.pointB.x, 2.0f, 2.0e-4f)) {
        return fail("GJK returns consistent closest witness points");
    }

    // Reverse the pair: distance stays constant and normal reverses.
    const auto reversed = collideConvex(b, a);
    if (!reversed.converged || reversed.intersecting ||
        !near(reversed.distance, separated.distance, 2.0e-4f) ||
        reversed.normal.x > -0.99f) {
        return fail("GJK result is symmetric under pair reversal");
    }

    // A small positive overlap should produce the expected EPA depth.
    b.position = {1.5f, 0.0f, 0.0f};
    const auto overlap = collideConvex(a, b);
    if (!overlap.validInput || !overlap.converged || !overlap.intersecting)
        return fail("overlapping cubes are detected by GJK");
    if (!overlap.penetrationValid)
        return fail("EPA constructs a valid penetration contact");
    if (!near(overlap.penetrationDepth, 0.5f, 3.0e-3f))
        return fail("EPA returns the expected cube penetration depth");
    if (overlap.normal.x < 0.98f ||
        std::abs(overlap.normal.y) > 3.0e-3f ||
        std::abs(overlap.normal.z) > 3.0e-3f) {
        return fail("EPA penetration normal points from A toward B");
    }
    if (!std::isfinite(overlap.contactPoint.x) ||
        !std::isfinite(overlap.contactPoint.y) ||
        !std::isfinite(overlap.contactPoint.z)) {
        return fail("EPA contact point is finite");
    }

    const auto reverseOverlap = collideConvex(b, a);
    if (!reverseOverlap.intersecting || !reverseOverlap.penetrationValid ||
        !near(reverseOverlap.penetrationDepth, overlap.penetrationDepth, 3.0e-3f) ||
        dot(reverseOverlap.normal, overlap.normal) > -0.98f) {
        return fail("EPA penetration is symmetric under pair reversal");
    }

    // A rotated convex object must still be detected without using its AABB as
    // the narrow-phase collision shape.
    ConvexInstance rotated = b;
    rotated.position = {0.0f, 1.6f, 0.0f};
    rotated.orientation = axisAngle({0.0f, 0.0f, 1.0f}, 0.37f);
    const auto rotatedHit = collideConvex(a, rotated);
    if (!rotatedHit.validInput || !rotatedHit.converged ||
        !rotatedHit.intersecting || !rotatedHit.penetrationValid ||
        !std::isfinite(rotatedHit.penetrationDepth) ||
        rotatedHit.penetrationDepth <= 0.0f) {
        return fail("GJK and EPA handle rotated convex boxes");
    }

    // Touching counts as contact within the configured GJK tolerance. EPA
    // penetration may remain zero/undefined for a zero-volume intersection.
    b.position = {2.0f, 0.0f, 0.0f};
    const auto touching = collideConvex(a, b);
    if (!touching.validInput || !touching.converged ||
        (!touching.intersecting && touching.distance > 2.0e-4f) ||
        (touching.penetrationValid && touching.penetrationDepth > 2.0e-4f)) {
        return fail("touching cubes are classified without inventing penetration");
    }

    // Degenerate transforms and invalid settings are rejected safely.
    ConvexInstance invalid = a;
    invalid.orientation = {0.0f, 0.0f, 0.0f, 0.0f};
    if (collideConvex(invalid, b).validInput)
        return fail("zero quaternion is rejected");
    if (collideConvex(a, b, {0U, 64U, 1.0e-5f, 1.0e-4f}).validInput)
        return fail("zero GJK iteration budget is rejected");

    std::cout << "PASS: BPSNext GJK distance, EPA penetration and convex contact witnesses.\n";
    return 0;
}
