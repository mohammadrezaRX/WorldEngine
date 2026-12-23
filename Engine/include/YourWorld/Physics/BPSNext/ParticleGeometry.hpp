#pragma once

#include "YourWorld/Math/Vec3.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace yw::physics::bpsnext {

struct Triangle final {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::uint32_t c = 0;
};

// Inertia tensor is row-major in the geometry's local, center-of-mass frame.
// It is a full symmetric tensor, not a scalar sphere approximation.
struct GeometryMassProperties final {
    float massKg = 0.0f;
    float solidVolumeM3 = 0.0f;
    float uniformScale = 0.0f;
    float boundingRadiusM = 0.0f;
    std::array<float, 9> inertiaTensorKgM2{};
    bool valid = false;

    [[nodiscard]] Vec3 multiplyInertia(const Vec3& angularVelocity) const noexcept;
    [[nodiscard]] Vec3 inverseInertiaMultiply(const Vec3& angularImpulse) const noexcept;
    [[nodiscard]] Vec3 angularMomentum(const Vec3& angularVelocity) const noexcept;
    [[nodiscard]] float rotationalKineticEnergy(
        const Vec3& angularVelocity) const noexcept;
};

// A closed, consistently wound, convex triangle mesh. buildConvex() recenters
// the local vertices at the volume centroid and caches exact uniform-density
// polyhedral volume moments. Geometry scale is later determined by solid volume.
class ParticleGeometry final {
public:
    [[nodiscard]] bool buildConvex(
        std::vector<Vec3> vertices,
        std::vector<Triangle> triangles);

    [[nodiscard]] bool valid() const noexcept { return valid_; }
    [[nodiscard]] double referenceVolume() const noexcept { return referenceVolume_; }
    [[nodiscard]] float unitBoundingRadius() const noexcept { return unitBoundingRadius_; }
    [[nodiscard]] const std::vector<Vec3>& vertices() const noexcept { return vertices_; }
    [[nodiscard]] const std::vector<Triangle>& triangles() const noexcept { return triangles_; }

    [[nodiscard]] GeometryMassProperties makeMassProperties(
        float massKg, float solidVolumeM3) const noexcept;

    // Returns a scaled point on the convex geometry in its local COM frame.
    // The direction need not be normalized. Invalid inputs return the origin.
    [[nodiscard]] Vec3 supportPoint(
        const Vec3& direction, float solidVolumeM3) const noexcept;

private:
    std::vector<Vec3> vertices_;
    std::vector<Triangle> triangles_;
    // Unit-mass inertia tensor at unit geometry scale, row-major.
    std::array<double, 9> unitMassInertia_{};
    double referenceVolume_ = 0.0;
    float unitBoundingRadius_ = 0.0f;
    bool valid_ = false;
};

// Builds a regular icosahedron from its convex hull. This is the first
// canonical angular-grain shape; it is geometry data only, not a live solver.
[[nodiscard]] bool makeIcosahedronGeometry(ParticleGeometry& output);

} // namespace yw::physics::bpsnext
