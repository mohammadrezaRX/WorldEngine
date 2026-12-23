#pragma once

#include "YourWorld/Math/Vec3.hpp"
#include "YourWorld/Physics/BPSNext/ParticleGeometry.hpp"

#include <cstdint>

namespace yw::physics::bpsnext {

struct Quaternion final {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct ConvexInstance final {
    const ParticleGeometry* geometry = nullptr;
    Vec3 position{};
    Quaternion orientation{};
    float solidVolumeM3 = 0.0f;
};

struct GjkEpaSettings final {
    std::uint32_t maximumGjkIterations = 48U;
    std::uint32_t maximumEpaIterations = 64U;
    float gjkTolerance = 1.0e-5f;
    float epaTolerance = 1.0e-4f;
};

struct ConvexContact final {
    bool validInput = false;
    bool converged = false;
    bool intersecting = false;
    bool penetrationValid = false;
    float distance = 0.0f;
    float penetrationDepth = 0.0f;
    Vec3 normal{};       // From shape A toward shape B.
    Vec3 pointA{};
    Vec3 pointB{};
    Vec3 contactPoint{};
    std::uint32_t gjkIterations = 0U;
    std::uint32_t epaIterations = 0U;
};

// GJK computes separation distance and witness points. For intersecting pairs,
// EPA computes a minimum-translation direction, penetration depth and contact
// witnesses. All returned points and the normal are in world coordinates.
[[nodiscard]] ConvexContact collideConvex(
    const ConvexInstance& a,
    const ConvexInstance& b,
    const GjkEpaSettings& settings = {}) noexcept;

} // namespace yw::physics::bpsnext
