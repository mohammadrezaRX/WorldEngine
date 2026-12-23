#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <utility>
#include <vector>

using yw::Vec3;
using namespace yw::physics::bpsnext;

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

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

bool nearVec(const Vec3& a, const Vec3& b, float tolerance) {
    return (a - b).length() <= tolerance;
}

Vec3 rotate(const Vec3& value, const Quaternion& q) {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = yw::cross(vectorPart, value) * 2.0f;
    return value + twiceCross * q.w + yw::cross(vectorPart, twiceCross);
}

ParticleGeometry makeBox(float side) {
    ParticleGeometry geometry;
    const float h = side * 0.5f;
    std::vector<Vec3> vertices{
        {-h,-h,-h}, {h,-h,-h}, {h,h,-h}, {-h,h,-h},
        {-h,-h,h}, {h,-h,h}, {h,h,h}, {-h,h,h}
    };
    (void)geometry.buildConvex(
        std::move(vertices),
        std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()));
    return geometry;
}

BPSParticleState makeParentState(
    const ParticleGeometry& geometry,
    const Vec3& localAngularVelocity) {
    BPSParticleState state;
    state.position = {3.0f, 4.0f, -2.0f};
    state.orientation = {
        0.70710678118f, 0.0f, 0.0f, 0.70710678118f
    };
    state.linearVelocity = {1.25f, -0.5f, 2.0f};
    state.massKg = 12.0f;
    state.solidVolumeM3 = 8.0f;

    const auto mass = geometry.makeMassProperties(
        state.massKg, state.solidVolumeM3);
    const Vec3 localAngularMomentum =
        mass.angularMomentum(localAngularVelocity);
    state.angularMomentum = rotate(
        localAngularMomentum, state.orientation);
    return state;
}

} // namespace

int main() {
    const ParticleGeometry parentGeometry = makeBox(2.0f);
    if (!parentGeometry.valid() ||
        !near(parentGeometry.referenceVolume(), 8.0, 1.0e-6)) {
        return fail("parent cube geometry is valid and has volume 8");
    }

    const Vec3 localOmega{0.4f, -0.6f, 1.3f};
    BPSParticleSystem particleSystem;
    const BPSParticleState originalParentState =
        makeParentState(parentGeometry, localOmega);
    if (!particleSystem.addInitialParticle(1U, originalParentState)) {
        return fail("initial particle is added to the active network");
    }

    BPSBranchingEngine branching;
    const BPSBranchResult split = branching.branch(
        particleSystem, 1U, parentGeometry, 10U, 11U, {1,0,0}, 0.5f);
    if (!split.valid || split.error != BPSBranchError::None ||
        split.children.size() != 2U) {
        std::cerr << "Branch error code: " << static_cast<int>(split.error) << '\n';
        return fail("center-plane split produces two child particles");
    }

    const auto* retiredParent = particleSystem.findParticle(1U);
    const auto* childA = particleSystem.findParticle(10U);
    const auto* childB = particleSystem.findParticle(11U);
    const auto originalChildren = particleSystem.lineage().childrenOf(1U);
    const auto networkStats = particleSystem.network().inspect();
    if (retiredParent != nullptr || childA == nullptr || childB == nullptr ||
        particleSystem.network().particleCount() != 2U ||
        originalChildren.size() != 2U ||
        originalChildren[0] != 10U || originalChildren[1] != 11U ||
        !particleSystem.lineage().inspect() || !networkStats.valid) {
        return fail("branch replaces the active parent with independent network particles and records provenance");
    }
    if (childA->neighborIds.size() != 1U ||
        childA->neighborIds[0] != 11U ||
        childB->neighborIds.size() != 1U ||
        childB->neighborIds[0] != 10U) {
        return fail("new child particles immediately receive symmetric spatial links");
    }

    const auto& a = split.children[0];
    const auto& b = split.children[1];
    if (!a.geometry.valid() || !b.geometry.valid() ||
        !near(a.geometry.referenceVolume(), 4.0, 2.0e-5) ||
        !near(b.geometry.referenceVolume(), 4.0, 2.0e-5) ||
        !near(a.state.solidVolumeM3, 4.0, 2.0e-5) ||
        !near(b.state.solidVolumeM3, 4.0, 2.0e-5) ||
        !near(a.state.massKg, 6.0, 2.0e-5) ||
        !near(b.state.massKg, 6.0, 2.0e-5)) {
        return fail("children are valid closed half-volume meshes with proportional mass");
    }

    if (!near(split.metrics.childVolumeSumM3, 8.0, 2.0e-5) ||
        !near(split.metrics.childMassSumKg, 12.0, 2.0e-5) ||
        !near(split.metrics.linearMomentumErrorKgMPerS.length(), 0.0, 2.0e-5) ||
        !near(split.metrics.angularMomentumErrorKgM2PerS.length(), 0.0, 3.0e-5) ||
        std::abs(split.metrics.kineticEnergyErrorJ) > 2.0e-4) {
        return fail("branch conserves volume, mass, linear/angular momentum and kinetic energy");
    }

    const Vec3 expectedOffsetA = rotate({0.5f,0,0}, a.state.orientation);
    const Vec3 expectedOffsetB = rotate({-0.5f,0,0}, b.state.orientation);
    if (!nearVec(
            a.state.position,
            originalParentState.position + expectedOffsetA, 2.0e-5f) ||
        !nearVec(
            b.state.position,
            originalParentState.position + expectedOffsetB, 2.0e-5f)) {
        return fail("child centers are placed at the exact volume centroids");
    }

    const Vec3 parentOmegaWorld = rotate(localOmega, a.state.orientation);
    const Vec3 expectedVelocityA =
        originalParentState.linearVelocity +
        yw::cross(parentOmegaWorld, expectedOffsetA);
    const Vec3 expectedVelocityB =
        originalParentState.linearVelocity +
        yw::cross(parentOmegaWorld, expectedOffsetB);
    if (!nearVec(a.state.linearVelocity, expectedVelocityA, 2.0e-5f) ||
        !nearVec(b.state.linearVelocity, expectedVelocityB, 2.0e-5f)) {
        return fail("child linear velocities inherit the parent's rigid velocity field");
    }

    // An oblique plane creates two non-box convex solids, not scaled copies.
    BPSParticleSystem obliqueSystem;
    if (!obliqueSystem.addInitialParticle(
            100U, makeParentState(parentGeometry, {0.0f, 0.0f, 0.0f}))) {
        return fail("oblique parent is added to the network");
    }
    const auto oblique = branching.branch(
        obliqueSystem, 100U, parentGeometry,
        101U, 102U, {1.0f, 1.0f, 0.0f}, 0.5f);
    if (!oblique.valid || oblique.children.size() != 2U ||
        !oblique.children[0].geometry.valid() ||
        !oblique.children[1].geometry.valid() ||
        !near(oblique.metrics.childVolumeSumM3, 8.0, 2.0e-5) ||
        obliqueSystem.network().particleCount() != 2U) {
        return fail("oblique plane creates two valid convex network particles");
    }

    // A child can be split again; ancestry remains metadata, not active topology.
    const ParticleGeometry nestedParentGeometry = split.children[0].geometry;
    const auto nested = branching.branch(
        particleSystem, 10U, nestedParentGeometry,
        20U, 21U, {0,1,0}, 0.5f);
    const auto nestedLineage = particleSystem.lineage().inspect();
    if (!nested.valid || !nestedLineage ||
        particleSystem.lineage().particleCount() != 5U ||
        particleSystem.lineage().branchEventCount() != 2U ||
        particleSystem.network().particleCount() != 3U ||
        particleSystem.findParticle(10U) != nullptr ||
        particleSystem.findParticle(20U) == nullptr ||
        particleSystem.findParticle(21U) == nullptr ||
        particleSystem.lineage().parentOf(20U) != 10U) {
        return fail("nested split updates the active graph and separate lineage history");
    }

    const std::size_t beforeRejected = particleSystem.lineage().particleCount();
    const auto duplicateIds = branching.branch(
        particleSystem, 11U, split.children[1].geometry,
        20U, 22U, {1,0,0}, 0.5f);
    const auto invalidNormal = branching.branch(
        particleSystem, 11U, split.children[1].geometry,
        30U, 31U, {0,0,0}, 0.5f);
    const auto invalidFraction = branching.branch(
        particleSystem, 11U, split.children[1].geometry,
        30U, 31U, {1,0,0}, 0.0f);
    const auto missingParent = branching.branch(
        particleSystem, 999U, parentGeometry,
        30U, 31U, {1,0,0}, 0.5f);
    const auto alreadyRetiredParent = branching.branch(
        particleSystem, 1U, parentGeometry,
        30U, 31U, {1,0,0}, 0.5f);
    if (duplicateIds.valid || invalidNormal.valid || invalidFraction.valid ||
        missingParent.valid || alreadyRetiredParent.valid ||
        particleSystem.lineage().particleCount() != beforeRejected) {
        return fail("invalid requests are rejected without changing network or lineage state");
    }

    BPSParticleSystem tooSmallSystem;
    if (!tooSmallSystem.addInitialParticle(
            200U, makeParentState(parentGeometry, {}))) {
        return fail("minimum-child-volume parent is added");
    }
    BPSBranchSettings minimumSettings;
    minimumSettings.minimumChildVolumeRatio = 0.1f;
    const auto tooSmall = branching.branch(
        tooSmallSystem, 200U, parentGeometry,
        201U, 202U, {1,0,0}, 0.01f, minimumSettings);
    if (tooSmall.valid ||
        tooSmall.error != BPSBranchError::ChildVolumeTooSmall ||
        tooSmallSystem.network().particleCount() != 1U ||
        tooSmallSystem.lineage().particleCount() != 1U) {
        return fail("very small child fractions are rejected transactionally");
    }

    // Non-box convex grains must split through the same general mesh clipper.
    ParticleGeometry icosahedron;
    if (!makeIcosahedronGeometry(icosahedron)) {
        return fail("irregular-grain test geometry is generated");
    }
    BPSParticleState icoState;
    icoState.position = {-1.0f, 2.0f, 0.5f};
    icoState.linearVelocity = {0.2f, -0.3f, 0.7f};
    icoState.massKg = 0.25f;
    icoState.solidVolumeM3 = 0.001f;
    const auto icoMass = icosahedron.makeMassProperties(
        icoState.massKg, icoState.solidVolumeM3);
    icoState.angularMomentum = icoMass.angularMomentum({0.2f, 0.7f, -0.3f});
    BPSParticleSystem icoSystem;
    if (!icoMass.valid || !icoSystem.addInitialParticle(400U, icoState)) {
        return fail("irregular convex parent is initialized");
    }
    const auto icoSplit = branching.branch(
        icoSystem, 400U, icosahedron,
        401U, 402U, {0.3f, -0.7f, 0.2f}, 0.38f);
    if (!icoSplit.valid || icoSplit.children.size() != 2U ||
        !icoSplit.children[0].geometry.valid() ||
        !icoSplit.children[1].geometry.valid() ||
        !near(icoSplit.metrics.childVolumeSumM3, 0.001, 2.0e-8) ||
        icoSplit.metrics.angularMomentumErrorKgM2PerS.length() > 2.0e-7f) {
        return fail("irregular icosahedral grain splits with conserved state");
    }

    // Reversed but consistently wound parent meshes must branch identically.
    ParticleGeometry reversedGeometry = parentGeometry;
    auto reversedFaces = reversedGeometry.triangles();
    for (Triangle& triangle : reversedFaces) std::swap(triangle.b, triangle.c);
    ParticleGeometry inwardGeometry;
    if (!inwardGeometry.buildConvex(
            reversedGeometry.vertices(), std::move(reversedFaces))) {
        return fail("reversed parent winding remains valid geometry");
    }
    BPSParticleSystem reversedSystem;
    BPSParticleState reversedState = makeParentState(
        inwardGeometry, {0.0f, 0.0f, 0.0f});
    if (!reversedSystem.addInitialParticle(300U, reversedState)) {
        return fail("reversed-winding parent is added");
    }
    const auto reversedSplit = branching.branch(
        reversedSystem, 300U, inwardGeometry,
        301U, 302U, {0,0,1}, 0.5f);
    if (!reversedSplit.valid ||
        !reversedSplit.children[0].geometry.valid() ||
        !reversedSplit.children[1].geometry.valid() ||
        !near(reversedSplit.metrics.childVolumeSumM3, 8.0, 2.0e-5)) {
        return fail("branching supports globally reversed mesh winding");
    }

    std::cout << "BRANCH parentVolume=8 childVolumes=4+4 "
                 "mass=12 childMasses=6+6 "
                 "linearMomentumError="
              << split.metrics.linearMomentumErrorKgMPerS.length()
              << " angularMomentumError="
              << split.metrics.angularMomentumErrorKgM2PerS.length()
              << " energyError=" << split.metrics.kineticEnergyErrorJ << '\n';
    std::cout << "PASS: BPSNext network-based conservative branching tests.\n";
    return 0;
}
