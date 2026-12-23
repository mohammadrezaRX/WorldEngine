#include "YourWorld/Physics/BPSNext/ParticleGeometry.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <utility>
#include <vector>

namespace {

using yw::Vec3;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Triangle;

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2}, // -Z
    {4, 5, 6}, {4, 6, 7}, // +Z
    {0, 4, 7}, {0, 7, 3}, // -X
    {1, 2, 6}, {1, 6, 5}, // +X
    {0, 1, 5}, {0, 5, 4}, // -Y
    {3, 7, 6}, {3, 6, 2}  // +Y
}};

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

std::vector<Vec3> makeBoxVertices(
    const Vec3& half, bool rotate) {
    std::vector<Vec3> result{
        {-half.x, -half.y, -half.z},
        { half.x, -half.y, -half.z},
        { half.x,  half.y, -half.z},
        {-half.x,  half.y, -half.z},
        {-half.x, -half.y,  half.z},
        { half.x, -half.y,  half.z},
        { half.x,  half.y,  half.z},
        {-half.x,  half.y,  half.z}
    };

    if (rotate) {
        const float ax = 0.23f;
        const float ay = 0.47f;
        const float az = 0.31f;
        for (Vec3& v : result) {
            const Vec3 rx{
                v.x,
                v.y * std::cos(ax) - v.z * std::sin(ax),
                v.y * std::sin(ax) + v.z * std::cos(ax)};
            const Vec3 ry{
                rx.x * std::cos(ay) + rx.z * std::sin(ay),
                rx.y,
                -rx.x * std::sin(ay) + rx.z * std::cos(ay)};
            v = {
                ry.x * std::cos(az) - ry.y * std::sin(az),
                ry.x * std::sin(az) + ry.y * std::cos(az),
                ry.z};
        }
    }
    return result;
}

} // namespace

int main() {
    ParticleGeometry cube;
    if (!cube.buildConvex(makeBoxVertices({0.5f, 0.5f, 0.5f}, false),
                          std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("closed convex cube mesh is accepted");
    }
    if (!near(cube.referenceVolume(), 1.0, 1.0e-6))
        return fail("cube volume is integrated from its triangles");
    if (!near(cube.unitBoundingRadius(), std::sqrt(0.75), 1.0e-6))
        return fail("cube bounding radius is measured from its centroid");

    // A consistently reversed winding is still a valid closed boundary.
    auto reversedFaces = std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end());
    for (Triangle& face : reversedFaces) std::swap(face.b, face.c);
    ParticleGeometry reversedCube;
    if (!reversedCube.buildConvex(
            makeBoxVertices({0.5f, 0.5f, 0.5f}, false),
            std::move(reversedFaces)) ||
        !near(reversedCube.referenceVolume(), 1.0, 1.0e-6)) {
        return fail("globally reversed triangle winding is handled correctly");
    }

    // Scale a unit cube to side length 2 (solid volume 8). For mass 2,
    // each centroidal principal moment is (1/6) * m * side^2 = 4/3.
    const auto cubeMass = cube.makeMassProperties(2.0f, 8.0f);
    if (!cubeMass.valid ||
        !near(cubeMass.uniformScale, 2.0, 1.0e-6) ||
        !near(cubeMass.boundingRadiusM, 2.0 * std::sqrt(0.75), 1.0e-5)) {
        return fail("solid-volume scaling and collision bound are consistent");
    }
    if (!near(cubeMass.inertiaTensorKgM2[0], 4.0 / 3.0, 2.0e-5) ||
        !near(cubeMass.inertiaTensorKgM2[4], 4.0 / 3.0, 2.0e-5) ||
        !near(cubeMass.inertiaTensorKgM2[8], 4.0 / 3.0, 2.0e-5)) {
        return fail("cube inertia matches the exact homogeneous-solid result");
    }
    if (!near(cubeMass.inertiaTensorKgM2[1], 0.0, 1.0e-6) ||
        !near(cubeMass.inertiaTensorKgM2[2], 0.0, 1.0e-6) ||
        !near(cubeMass.inertiaTensorKgM2[5], 0.0, 1.0e-6)) {
        return fail("cube inertia tensor has zero products of inertia");
    }

    const Vec3 supportX = cube.supportPoint({1.0f, 0.0f, 0.0f}, 8.0f);
    if (!near(supportX.x, 1.0, 1.0e-6))
        return fail("support mapping returns the furthest scaled vertex");
    const Vec3 zeroDirection = cube.supportPoint({}, 8.0f);
    if (zeroDirection.lengthSquared() != 0.0f)
        return fail("zero support direction returns a safe origin");

    const Vec3 omega{1.3f, -0.7f, 2.1f};
    const Vec3 angularMomentum = cubeMass.angularMomentum(omega);
    const Vec3 restoredOmega = cubeMass.inverseInertiaMultiply(angularMomentum);
    if ((restoredOmega - omega).length() > 2.0e-5f)
        return fail("full inertia tensor inverse recovers angular velocity");
    if (!near(cubeMass.rotationalKineticEnergy(omega),
              0.5 * yw::dot(omega, angularMomentum), 1.0e-6)) {
        return fail("rotational energy agrees with tensor angular momentum");
    }

    // A rotated, non-cubic box must retain nonzero off-diagonal inertia terms.
    ParticleGeometry rotatedBox;
    if (!rotatedBox.buildConvex(
            makeBoxVertices({1.0f, 0.5f, 0.25f}, true),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("rotated asymmetric convex box mesh is accepted");
    }
    const auto rotatedMass = rotatedBox.makeMassProperties(1.0f, 1.0f);
    if (!rotatedMass.valid)
        return fail("rotated box mass properties are valid");
    const auto& tensor = rotatedMass.inertiaTensorKgM2;
    if (!near(tensor[1], tensor[3], 1.0e-6) ||
        !near(tensor[2], tensor[6], 1.0e-6) ||
        !near(tensor[5], tensor[7], 1.0e-6)) {
        return fail("full inertia tensor is symmetric");
    }
    if (std::abs(tensor[1]) + std::abs(tensor[2]) +
        std::abs(tensor[5]) < 1.0e-3f) {
        return fail("asymmetric orientation produces products of inertia");
    }
    const Vec3 rotatedImpulse{0.3f, -0.8f, 0.4f};
    const Vec3 rotatedDelta = rotatedMass.inverseInertiaMultiply(rotatedImpulse);
    if ((rotatedMass.multiplyInertia(rotatedDelta) -
         rotatedImpulse).length() > 2.0e-5f) {
        return fail("inverse of the full rotated tensor is correct");
    }

    // The geometry is homogeneous and its local coordinate frame is centered
    // at its volume centroid, independent of the input mesh's rotation.
    Vec3 vertexAverage{};
    for (const Vec3& vertex : rotatedBox.vertices()) vertexAverage += vertex;
    vertexAverage *= 1.0f / static_cast<float>(rotatedBox.vertices().size());
    if (vertexAverage.length() > 1.0e-6f)
        return fail("local geometry is recentered at its centroid");

    // An open mesh must never be accepted as a particle's solid boundary.
    auto openFaces = std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end());
    openFaces.pop_back();
    ParticleGeometry openMesh;
    if (openMesh.buildConvex(
            makeBoxVertices({0.5f, 0.5f, 0.5f}, false),
            std::move(openFaces))) {
        return fail("open mesh is rejected");
    }
    if (cube.makeMassProperties(0.0f, 1.0f).valid ||
        cube.makeMassProperties(1.0f, -1.0f).valid) {
        return fail("invalid mass or solid volume is rejected");
    }

    ParticleGeometry icosahedron;
    if (!yw::physics::bpsnext::makeIcosahedronGeometry(icosahedron))
        return fail("canonical icosahedron is generated as a valid convex mesh");
    if (icosahedron.vertices().size() != 12U ||
        icosahedron.triangles().size() != 20U) {
        return fail("icosahedron has 12 vertices and 20 triangular faces");
    }
    if (!near(icosahedron.referenceVolume(), 17.4535599, 2.0e-4))
        return fail("icosahedron reference volume matches its regular solid");
    const auto grain = icosahedron.makeMassProperties(0.25f, 0.001f);
    if (!grain.valid || !std::isfinite(grain.boundingRadiusM) ||
        grain.boundingRadiusM <= 0.0f) {
        return fail("icosahedral grain scales from true solid volume");
    }
    if (!near(grain.inertiaTensorKgM2[0], grain.inertiaTensorKgM2[4], 2.0e-6) ||
        !near(grain.inertiaTensorKgM2[4], grain.inertiaTensorKgM2[8], 2.0e-6)) {
        return fail("regular icosahedron has isotropic principal inertia");
    }

    // Runtime sand collision patches are closed convex triangular prisms.
    const std::vector<Vec3> prismVertices{
        {0.0f, 1.0f, 0.0f}, {0.0f, 2.0f, 1.0f}, {1.0f, 1.5f, 0.0f},
        {0.0f, -0.12f, 0.0f}, {0.0f, -0.12f, 1.0f}, {1.0f, -0.12f, 0.0f}
    };
    const std::vector<Triangle> prismFaces{
        {0U, 1U, 2U}, {3U, 5U, 4U},
        {1U, 0U, 3U}, {1U, 3U, 4U},
        {2U, 1U, 4U}, {2U, 4U, 5U},
        {0U, 2U, 5U}, {0U, 5U, 3U}
    };
    ParticleGeometry sandCollisionPrism;
    if (!sandCollisionPrism.buildConvex(prismVertices, prismFaces) ||
        sandCollisionPrism.referenceVolume() <= 1.0e-5) {
        return fail("heightfield triangular-prism collision patch is a valid convex solid");
    }

    std::cout << "PASS: BPSNext convex particle geometry, support mapping and full inertia tensor.\n";
    return 0;
}
