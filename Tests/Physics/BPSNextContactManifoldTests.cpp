#include "YourWorld/Physics/BPSNext/ContactManifold.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <vector>

using yw::Vec3;
using yw::physics::bpsnext::ContactManifold;
using yw::physics::bpsnext::ConvexInstance;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::Triangle;
using yw::physics::bpsnext::buildContactManifold;
using yw::physics::bpsnext::collideConvex;

namespace {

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
    ParticleGeometry cube;
    if (!cube.buildConvex(
            cubeVertices(),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("test cube mesh builds");
    }

    ConvexInstance a{&cube, {0.0f, 0.0f, 0.0f}, {}, 8.0f};
    ConvexInstance b{&cube, {1.5f, 0.0f, 0.0f}, {}, 8.0f};
    const auto overlap = collideConvex(a, b);
    if (!overlap.converged || !overlap.intersecting ||
        !overlap.penetrationValid ||
        !near(overlap.penetrationDepth, 0.5f, 3.0e-3f)) {
        return fail("EPA supplies the overlapping cube contact");
    }

    const ContactManifold manifold = buildContactManifold(a, b, overlap);
    if (!manifold.valid || manifold.usedEpaFallback ||
        manifold.points.size() != 4U) {
        return fail("coplanar triangle pairs merge into one four-point face manifold");
    }
    if (manifold.normal.x < 0.99f ||
        !near(manifold.penetrationDepth, 0.5f, 2.0e-3f)) {
        return fail("manifold normal and depth match the face contact");
    }

    unsigned int cornerMask = 0U;
    for (const auto& point : manifold.points) {
        if (!near(point.pointA.x, 1.0f, 2.0e-4f) ||
            !near(point.pointB.x, 0.5f, 2.0e-4f) ||
            !near(point.separation, -0.5f, 2.0e-4f) ||
            !near(point.position.x, 0.75f, 2.0e-4f) ||
            !near(std::abs(point.position.y), 1.0f, 2.0e-4f) ||
            !near(std::abs(point.position.z), 1.0f, 2.0e-4f) ||
            point.featureA == 0xffffffffU ||
            point.featureB == 0xffffffffU) {
            return fail("each manifold point has paired surface anchors and face features");
        }
        const unsigned int corner =
            (point.position.y > 0.0f ? 2U : 0U) |
            (point.position.z > 0.0f ? 1U : 0U);
        cornerMask |= (1U << corner);
    }
    if (cornerMask != 0x0fU) {
        return fail("face clipping retains all four distinct square-patch corners");
    }

    // Pair reversal must preserve the geometric points while swapping anchors
    // and reversing the A-to-B normal.
    const auto reverseCollision = collideConvex(b, a);
    const auto reverseManifold =
        buildContactManifold(b, a, reverseCollision);
    if (!reverseManifold.valid || reverseManifold.points.size() != 4U ||
        dot(reverseManifold.normal, manifold.normal) > -0.99f) {
        return fail("reversed pair produces a reversed manifold normal");
    }
    for (const auto& point : reverseManifold.points) {
        bool matched = false;
        for (const auto& original : manifold.points) {
            if ((point.pointA - original.pointB).lengthSquared() < 1.0e-7f &&
                (point.pointB - original.pointA).lengthSquared() < 1.0e-7f) {
                matched = true;
                break;
            }
        }
        if (!matched) return fail("reversed manifold swaps corresponding surface anchors");
    }

    // A rotated convex box must still produce a valid clipped manifold.
    ConvexInstance rotated = b;
    rotated.position = {0.0f, 1.6f, 0.0f};
    rotated.orientation = axisAngle({0.0f, 0.0f, 1.0f}, 0.37f);
    const auto rotatedCollision = collideConvex(a, rotated);
    const auto rotatedManifold =
        buildContactManifold(a, rotated, rotatedCollision);
    if (!rotatedCollision.penetrationValid || !rotatedManifold.valid ||
        rotatedManifold.points.empty() || rotatedManifold.points.size() > 4U) {
        return fail("rotated convex boxes produce a bounded contact manifold");
    }
    for (const auto& point : rotatedManifold.points) {
        if (!std::isfinite(point.separation) ||
            !std::isfinite(point.position.x) ||
            !std::isfinite(point.position.y) ||
            !std::isfinite(point.position.z)) {
            return fail("rotated manifold contains finite contact data");
        }
    }

    // Invalid collision state must never be promoted into a physical contact.
    auto invalidCollision = overlap;
    invalidCollision.penetrationValid = false;
    if (buildContactManifold(a, b, invalidCollision).valid) {
        return fail("invalid EPA penetration is rejected");
    }
    invalidCollision = overlap;
    invalidCollision.normal = {};
    if (buildContactManifold(a, b, invalidCollision).valid) {
        return fail("zero collision normal is rejected");
    }

    // Face clipping must not invent a deep overlap when EPA validates
    // only a near-touching witness (a degenerate-direction regression).
    auto nearTouchingCollision = overlap;
    nearTouchingCollision.penetrationDepth = 0.0f;
    const auto nearTouchingFallback =
        buildContactManifold(a, b, nearTouchingCollision);
    if (!nearTouchingFallback.valid ||
        !nearTouchingFallback.usedEpaFallback ||
        nearTouchingFallback.points.size() != 1U ||
        nearTouchingFallback.penetrationDepth != 0.0f) {
        return fail("inconsistent clipped depth falls back to the EPA witness");
    }

    // The point budget is a hard upper bound for downstream solvers.
    yw::physics::bpsnext::ContactManifoldSettings reducedSettings;
    reducedSettings.maximumPoints = 2U;
    const auto reduced = buildContactManifold(a, b, overlap, reducedSettings);
    if (!reduced.valid || reduced.points.size() != 2U) {
        return fail("maximum manifold point budget is respected");
    }

    // If neither body's face aligns with the supplied direction closely
    // enough, preserve EPA's witness instead of inventing a clipped patch.
    auto diagonalContact = overlap;
    diagonalContact.normal = Vec3{1.0f, 1.0f, 1.0f}.normalized();
    yw::physics::bpsnext::ContactManifoldSettings fallbackSettings;
    fallbackSettings.minimumFaceAlignment = 0.99f;
    const auto fallback =
        buildContactManifold(a, b, diagonalContact, fallbackSettings);
    if (!fallback.valid || !fallback.usedEpaFallback ||
        fallback.points.size() != 1U) {
        return fail("misaligned reference features use the explicit EPA fallback");
    }

    std::cout << "PASS: BPSNext feature-merged convex contact manifold clipping.\n";
    return 0;
}
