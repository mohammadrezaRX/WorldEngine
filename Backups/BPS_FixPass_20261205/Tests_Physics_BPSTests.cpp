#include "YourWorld/Physics/BPS/BPSWorld.hpp"

#include <cmath>
#include <iostream>
#include <vector>

namespace {

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

bool near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

bool nearVec(const yw::Vec3& a, const yw::Vec3& b, float tolerance) {
    return (a - b).length() <= tolerance;
}

} // namespace

int main() {
    using namespace yw;
    using namespace yw::physics::bps;

    // Branching must preserve mass, volume, center of mass, linear/angular
    // momentum and rigid-body kinetic energy for an unforced particle.
    Settings quietSettings;
    quietSettings.gravity = {};
    BPSWorld branchingWorld(quietSettings);
    Material material;
    const ParticleId root = branchingWorld.addParticle(
        {0.0f, 4.0f, 0.0f}, {}, 8.0f, 0.8f, material);
    if (root == 0) return fail("root particle creation");

    const Vec3 initialMomentum = {16.0f, -8.0f, 4.0f};
    const Vec3 initialAngularVelocity = {0.4f, -0.2f, 0.3f};
    if (!branchingWorld.setParticleKinematics(
        root, initialMomentum / 8.0f, initialAngularVelocity)) {
        return fail("root particle kinematics");
    }

    const float massBeforeBranch = branchingWorld.totalMass();
    const Vec3 momentumBeforeBranch = branchingWorld.totalLinearMomentum();
    const Vec3 angularBeforeBranch = branchingWorld.totalAngularMomentum();
    const float energyBeforeBranch = branchingWorld.totalKineticAndInternalEnergy();

    if (!branchingWorld.branchParticle(root))
        return fail("a leaf can branch into eight children");
    if (branchingWorld.activeParticleCount() != 8U)
        return fail("branched parent is not double-counted as an active body");
    if (!branchingWorld.validateHierarchy())
        return fail("hierarchy and child mass/volume conservation");
    if (!branchingWorld.validateMass() || !branchingWorld.validateVolume())
        return fail("global mass and both volume measures are conserved after branching");
    if (!near(branchingWorld.totalMass(), massBeforeBranch, 1.0e-5f))
        return fail("branching conserves total mass");
    if (!nearVec(branchingWorld.totalLinearMomentum(), momentumBeforeBranch, 1.0e-4f))
        return fail("branching conserves linear momentum");
    if (!nearVec(branchingWorld.totalAngularMomentum(), angularBeforeBranch, 1.0e-4f))
        return fail("branching conserves angular momentum");
    if (!near(branchingWorld.totalKineticAndInternalEnergy(), energyBeforeBranch, 2.0e-4f))
        return fail("branching conserves kinetic/internal energy");

    if (!branchingWorld.tryMergeChildren(root, false))
        return fail("compatible siblings can merge back into their parent");
    if (branchingWorld.activeParticleCount() != 1U)
        return fail("merged parent becomes the only active representative");
    if (branchingWorld.particles().front().state != ParticleState::Active)
        return fail("merging preserves motion by keeping a moving parent active");
    if (!branchingWorld.validateHierarchy() || !branchingWorld.validateMass() ||
        !branchingWorld.validateVolume())
        return fail("hierarchy, mass and volume remain valid after merging");
    if (!near(branchingWorld.totalMass(), massBeforeBranch, 1.0e-5f))
        return fail("merging conserves total mass");
    if (!nearVec(branchingWorld.totalLinearMomentum(), momentumBeforeBranch, 1.0e-4f))
        return fail("merging conserves linear momentum");
    if (!nearVec(branchingWorld.totalAngularMomentum(), angularBeforeBranch, 1.0e-4f))
        return fail("merging conserves angular momentum");
    if (!near(branchingWorld.totalKineticAndInternalEnergy(), energyBeforeBranch, 2.0e-4f))
        return fail("merging conserves kinetic/internal energy");

    // A localized impulse must affect only its nearby material and transfer
    // the requested linear momentum exactly when no dust is emitted.
    BPSWorld impactWorld(quietSettings);
    const ParticleId impacted = impactWorld.addParticle({0.0f, 3.0f, 0.0f}, {}, 10.0f, 0.3f);
    const ParticleId neighborA = impactWorld.addParticle({3.0f, 3.0f, 0.0f}, {}, 10.0f, 0.3f);
    const ParticleId neighborB = impactWorld.addParticle({6.0f, 3.0f, 0.0f}, {}, 10.0f, 0.3f);
    (void)neighborA;
    (void)neighborB;
    impactWorld.applyImpulseAtPoint({0.0f, 3.0f, 0.0f}, {10.0f, 0.0f, 0.0f}, 0.2f);
    if (!nearVec(impactWorld.totalLinearMomentum(), {10.0f, 0.0f, 0.0f}, 1.0e-4f))
        return fail("localized impulse transfers its exact linear momentum");
    const auto& impactedParticle = impactWorld.particles().front();
    if (impactedParticle.id != impacted || impactedParticle.velocity.x < 0.99f)
        return fail("impulse activates the contacted particle");
    if (impactWorld.particles()[1].velocity.lengthSquared() > 1.0e-8f ||
        impactWorld.particles()[2].velocity.lengthSquared() > 1.0e-8f) {
        return fail("distant particles are not globally activated");
    }

    // An energetic impact requests local branching; it must not refine the
    // entire world or exceed the hierarchy's configured active-particle cap.
    BPSWorld adaptiveWorld(quietSettings);
    const ParticleId adaptiveRoot = adaptiveWorld.addParticle(
        {0.0f, 3.0f, 0.0f}, {}, 10.0f, 0.3f);
    adaptiveWorld.applyImpulseAtPoint(
        {0.0f, 3.0f, 0.0f}, {40.0f, 0.0f, 0.0f}, 0.2f);
    adaptiveWorld.step(1.0f / 120.0f);
    if (adaptiveWorld.activeParticleCount() != 8U ||
        !adaptiveWorld.validateHierarchy() ||
        adaptiveWorld.diagnostics().branchOperations != 1U) {
        return fail("adaptive resolution branches only the impacted particle");
    }
    (void)adaptiveRoot;

    // A hit on the BPS mound must refine and move only the local family.
    // Far-field material must not collapse merely because the center was struck.
    BPSWorld localMoundWorld;
    localMoundWorld.createTestMound();
    const std::vector<Particle> moundBefore = localMoundWorld.particles();
    ParticleId moundTargetId = 0;
    Vec3 moundTargetPosition{};
    float targetHeight = -1.0f;
    for (const Particle& particle : moundBefore) {
        if (particle.childCount == 0U &&
            particle.state != ParticleState::Inactive &&
            particle.position.x * particle.position.x +
                particle.position.z * particle.position.z < 0.1f &&
            particle.position.y > targetHeight) {
            targetHeight = particle.position.y;
            moundTargetId = particle.id;
            moundTargetPosition = particle.position;
        }
    }
    if (moundTargetId == 0) return fail("find a top-center BPS mound particle");
    localMoundWorld.applyImpulseAtPoint(
        moundTargetPosition, {0.0f, 2200.0f, 0.0f}, 0.20f);
    for (int i = 0; i < 24; ++i) localMoundWorld.step(1.0f / 120.0f);
    if (localMoundWorld.diagnostics().branchOperations == 0U)
        return fail("local mound impact activates adaptive branching");
    for (std::size_t i = 0; i < moundBefore.size(); ++i) {
        const Particle& before = moundBefore[i];
        if (before.childCount != 0U ||
            (before.position - moundTargetPosition).length() < 3.0f) continue;
        const Particle& after = localMoundWorld.particles()[i];
        if ((after.position - before.position).length() > 0.025f ||
            after.velocity.length() > 0.025f) {
            return fail("a local impact does not trigger far-field mound collapse");
        }
    }
    if (!localMoundWorld.validateMass() ||
        !localMoundWorld.validateVolume() ||
        !localMoundWorld.validateHierarchy()) {
        return fail("localized mound impact preserves BPS material invariants");
    }

    // Falling material must collide with the environment and settle instead
    // of passing through the ground or behaving like a fluid.
    BPSWorld fallingWorld;
    const ParticleId falling = fallingWorld.addParticle(
        {0.0f, 3.0f, 0.0f}, {}, 1.0f, 0.25f);
    (void)falling;
    for (int i = 0; i < 600; ++i) fallingWorld.step(1.0f / 120.0f);
    const Particle& settled = fallingWorld.particles().front();
    if (!std::isfinite(settled.position.y) ||
        settled.position.y < 0.245f || settled.position.y > 0.265f)
        return fail("particle settles on the environment plane");
    if (std::abs(settled.velocity.y) > 0.2f)
        return fail("normal contact damping removes repeated bouncing");
    if (!fallingWorld.validateMass())
        return fail("mass remains conserved during gravity and contact");

    // Dust is a mass transfer, not a visual-only spawn. Settled dust returns
    // to the BPS particle set without changing the world material budget.
    BPSWorld dustWorld;
    const ParticleId dusty = dustWorld.addParticle(
        {0.0f, 0.35f, 0.0f}, {}, 10.0f, 0.3f);
    if (!dustWorld.setParticleKinematics(
        dusty, {0.4f, 0.1f, -0.2f}, {0.1f, 0.2f, 0.3f}))
        return fail("dust source kinematics");
    const float dustMassBefore = dustWorld.totalMass();
    const float dustBulkVolumeBefore = dustWorld.totalRepresentedVolume();
    const float dustSolidVolumeBefore = dustWorld.totalSolidVolume();
    const Vec3 dustMomentumBefore = dustWorld.totalLinearMomentum();
    const Vec3 dustAngularBefore = dustWorld.totalAngularMomentum();
    if (!dustWorld.emitDustFromParticle(dusty, 0.01f, {1.0f, -1.0f, 0.2f}))
        return fail("dust can be released from a material particle");
    if (!near(dustWorld.totalMass(), dustMassBefore, 1.0e-5f))
        return fail("dust emission conserves total mass");
    if (!near(dustWorld.totalRepresentedVolume(), dustBulkVolumeBefore, 1.0e-7f) ||
        !near(dustWorld.totalSolidVolume(), dustSolidVolumeBefore, 1.0e-7f))
        return fail("dust emission conserves bulk and solid volume");
    if (!nearVec(dustWorld.totalLinearMomentum(), dustMomentumBefore, 1.0e-4f))
        return fail("dust emission conserves linear momentum through recoil");
    if (!nearVec(dustWorld.totalAngularMomentum(), dustAngularBefore, 1.0e-4f))
        return fail("dust emission conserves angular momentum through spin recoil");
    for (int i = 0; i < 360; ++i) dustWorld.step(1.0f / 120.0f);
    if (dustWorld.dustParticles().size() != 0U)
        return fail("settled dust is returned to the material particle set");
    if (!near(dustWorld.totalMass(), dustMassBefore, 1.0e-4f) ||
        !dustWorld.validateMass() || !dustWorld.validateVolume()) {
        return fail("dust deposition conserves world mass");
    }

    // The initial SandLab pile is BPS material, but the renderer only receives
    // continuous surface samples rather than visible simulation particles.
    BPSWorld moundWorld;
    moundWorld.createTestMound();
    std::vector<SurfaceSample> surfaceSamples;
    moundWorld.buildSurfaceSamples(surfaceSamples);
    if (surfaceSamples.empty() || moundWorld.activeParticleCount() < 30U)
        return fail("SandLab test mound is initialized from bulk BPS particles");
    if (!moundWorld.validateMass() || !moundWorld.validateHierarchy() ||
        !moundWorld.validateVolume())
        return fail("initial mound hierarchy, mass and volume invariants");

    std::cout
        << "PASS: branching/merging conserve mass, both volume measures, momentum and energy\n"
        << "PASS: hierarchy prevents parent/child double counting\n"
        << "PASS: localized impulses affect only nearby particles\n"
        << "PASS: adaptive resolution branches the impacted particle only\n"
        << "PASS: local mound impact does not collapse the far field\n"
        << "PASS: particles settle on environment planes\n"
        << "PASS: dust transfer conserves mass, volume and emission momentum\n"
        << "PASS: SandLab mound exposes surface samples, not render particles\n";
    return 0;
}
