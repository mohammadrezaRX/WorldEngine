#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"

#include <array>
#include <cmath>
#include <iostream>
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

BPSParticleState makeState(
    float mass, float volume, const Vec3& position,
    const Vec3& velocity = {}) {
    BPSParticleState state;
    state.position = position;
    state.linearVelocity = velocity;
    state.massKg = mass;
    state.solidVolumeM3 = volume;
    return state;
}

} // namespace

int main() {
    const ParticleGeometry cube = makeBox(1.0f);
    if (!cube.valid()) return fail("bridge test cube geometry is valid");

    SimulationWorldSettings worldSettings;
    worldSettings.gravity = {0.0f, -9.81f, 0.0f};
    worldSettings.solver.velocityIterations = 20U;
    BPSDemBridgeSettings bridgeSettings;
    bridgeSettings.simulation = worldSettings;
    bridgeSettings.staticFriction = 0.65f;
    bridgeSettings.dynamicFriction = 0.45f;
    BPSDemBridge bridge(bridgeSettings);

    BPSParticleSystem particles;
    const std::vector<BPSParticleSeed> initial{
        {1U, makeState(1.0f, 1.0f, {0.0f, 2.0f, 0.0f})},
        {2U, makeState(1.0f, 1.0f, {2.0f, 2.0f, 0.0f})}
    };
    if (!particles.addInitialParticles(initial) ||
        !bridge.registerParticleGeometry(particles, 1U, cube) ||
        !bridge.registerParticleGeometry(particles, 2U, cube)) {
        return fail("initial BPS particles and owned geometries are registered");
    }

    if (bridge.synchronize(particles) != BPSDemBridgeError::None ||
        bridge.bodyCount() != 2U || bridge.ownedGeometryCount() != 2U ||
        bridge.findBody(1U) == nullptr || bridge.findBody(2U) == nullptr) {
        return fail("synchronization creates one DEM body per active BPS particle");
    }

    if (bridge.registerParticleGeometry(particles, 1U, cube) ||
        bridge.registerParticleGeometry(particles, 999U, cube)) {
        return fail("duplicate or inactive geometry registration is rejected");
    }

    // DEM is authoritative during a step and the resulting state is copied
    // back to the spatial network so its neighborhoods stay synchronized.
    const auto firstStep = bridge.step(particles, 1.0f / 60.0f);
    const BPSNetworkParticle* updated = particles.findParticle(1U);
    if (!firstStep.valid || firstStep.synchronizedBodyCount != 2U ||
        bridge.frameIndex() != 1U || updated == nullptr ||
        updated->state.position.y >= 2.0f ||
        updated->state.linearVelocity.y >= 0.0f) {
        return fail("bridge steps DEM and copies updated motion back into BPS");
    }

    if (!bridge.applyImpulseAtPoint(
            1U, {1.0f, 0.0f, 0.0f},
            {updated->state.position.x, updated->state.position.y + 0.5f,
             updated->state.position.z})) {
        return fail("external impulses forward to the active DEM body");
    }
    if (bridge.applyImpulseAtPoint(
            999U, {1.0f, 0.0f, 0.0f}, {})) {
        return fail("unknown particle impulse is rejected");
    }

    // A branch retires the parent in the network. The bridge adopts the
    // returned child meshes, creates child DEM bodies, then removes the parent.
    BPSParticleSystem splitParticles;
    if (!splitParticles.addInitialParticle(
            10U, makeState(8.0f, 8.0f, {5.0f, 5.0f, 0.0f}))) {
        return fail("branch parent is inserted");
    }
    BPSDemBridge splitBridge;
    const ParticleGeometry largeCube = makeBox(2.0f);
    if (!splitBridge.registerParticleGeometry(
            splitParticles, 10U, largeCube) ||
        splitBridge.synchronize(splitParticles) != BPSDemBridgeError::None) {
        return fail("branch parent body is synchronized");
    }

    BPSBranchingEngine branching;
    const BPSBranchResult branch = branching.branch(
        splitParticles, 10U, largeCube, 11U, 12U, {1,0,0}, 0.5f);
    if (!branch.valid ||
        splitBridge.adoptBranchResult(branch, splitParticles) == false) {
        return fail("bridge accepts valid branch child geometries and lineage");
    }

    if (splitBridge.synchronize(splitParticles) != BPSDemBridgeError::None ||
        splitBridge.bodyCount() != 2U ||
        splitBridge.findBody(10U) != nullptr ||
        splitBridge.findBody(11U) == nullptr ||
        splitBridge.findBody(12U) == nullptr ||
        splitBridge.ownedGeometryCount() != 2U) {
        return fail("branch sync replaces the parent body with child bodies");
    }

    // Repeated steps use the same owned geometry addresses and update the
    // active BPS states without losing the network/lineage invariants.
    const auto falling = splitBridge.step(splitParticles, 1.0f / 120.0f);
    if (!falling.valid || !splitParticles.network().inspect().valid ||
        !splitParticles.lineage().inspect()) {
        return fail("post-branch DEM steps preserve active network and lineage");
    }

    const auto badStep = splitBridge.step(splitParticles, 0.0f);
    if (badStep.valid ||
        badStep.error != BPSDemBridgeError::SimulationStepFailed) {
        return fail("invalid time step is reported without a successful bridge step");
    }

    // Missing geometry is detected before any new DEM body is committed.
    BPSParticleSystem missingGeometry;
    if (!missingGeometry.addInitialParticle(
            90U, makeState(1.0f, 1.0f, {0,0,0}))) {
        return fail("missing-geometry fixture is initialized");
    }
    BPSDemBridge missingBridge;
    if (missingBridge.synchronize(missingGeometry) !=
            BPSDemBridgeError::MissingParticleGeometry ||
        missingBridge.bodyCount() != 0U) {
        return fail("missing geometry fails before creating a partial body set");
    }

    splitBridge.clear();
    if (splitBridge.bodyCount() != 0U ||
        splitBridge.ownedGeometryCount() != 0U ||
        splitBridge.frameIndex() != 0U) {
        return fail("bridge clear releases world bodies and owned geometry");
    }

    std::cout << "PASS: BPSNext BPS-to-DEM bridge tests.\n";
    return 0;
}
