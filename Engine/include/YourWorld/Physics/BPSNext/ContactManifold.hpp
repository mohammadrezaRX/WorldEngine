#pragma once

#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <cstdint>
#include <vector>

namespace yw::physics::bpsnext {

struct ManifoldPoint final {
    Vec3 pointA{};
    Vec3 pointB{};
    Vec3 position{};
    // Signed separation along the manifold normal: negative means penetration.
    float separation = 0.0f;
    std::uint32_t featureA = 0xffffffffU;
    std::uint32_t featureB = 0xffffffffU;
};

struct ContactManifold final {
    bool valid = false;
    bool usedEpaFallback = false;
    Vec3 normal{}; // From shape A toward shape B.
    float penetrationDepth = 0.0f;
    std::uint32_t referenceFace = 0xffffffffU;
    std::uint32_t incidentFace = 0xffffffffU;
    std::vector<ManifoldPoint> points;
};

struct ContactManifoldSettings final {
    std::uint32_t maximumPoints = 4U;
    float clippingTolerance = 1.0e-4f;
    float contactTolerance = 1.0e-3f;
    float minimumFaceAlignment = 0.15f;
};

// Builds a feature-based convex contact manifold from a valid GJK/EPA overlap.
// Coplanar mesh triangles are merged into polygonal faces before clipping.
// If no stable face pair can be built, the valid EPA witness is retained as a
// one-point fallback. The result is standalone and is not yet solver-integrated.
[[nodiscard]] ContactManifold buildContactManifold(
    const ConvexInstance& a,
    const ConvexInstance& b,
    const ConvexContact& collision,
    const ContactManifoldSettings& settings = {});

} // namespace yw::physics::bpsnext
