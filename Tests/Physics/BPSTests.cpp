#include "YourWorld/Physics/BPS/BPSWorld.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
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

yw::Vec3 rotateClumpOffset(const yw::Vec3& value, const yw::Vec3& angles) {
    const float sx = std::sin(angles.x);
    const float cx = std::cos(angles.x);
    const float sy = std::sin(angles.y);
    const float cy = std::cos(angles.y);
    const float sz = std::sin(angles.z);
    const float cz = std::cos(angles.z);
    const yw::Vec3 xRotated{
        value.x, value.y * cx - value.z * sx, value.y * sx + value.z * cx};
    const yw::Vec3 yRotated{
        xRotated.x * cy + xRotated.z * sy,
        xRotated.y,
        -xRotated.x * sy + xRotated.z * cy};
    return {
        yRotated.x * cz - yRotated.y * sz,
        yRotated.x * sz + yRotated.y * cz,
        yRotated.z};
}

yw::Vec3 rotateClumpOffset(
    const yw::Vec3& value, const yw::physics::bps::Quaternion& q) {
    const yw::Vec3 vectorPart{q.x, q.y, q.z};
    const yw::Vec3 twiceCross{
        2.0f * (vectorPart.y * value.z - vectorPart.z * value.y),
        2.0f * (vectorPart.z * value.x - vectorPart.x * value.z),
        2.0f * (vectorPart.x * value.y - vectorPart.y * value.x)
    };
    const yw::Vec3 secondCross{
        vectorPart.y * twiceCross.z - vectorPart.z * twiceCross.y,
        vectorPart.z * twiceCross.x - vectorPart.x * twiceCross.z,
        vectorPart.x * twiceCross.y - vectorPart.y * twiceCross.x
    };
    return value + twiceCross * q.w + secondCross;
}

float clumpBottomExtent(const yw::physics::bps::Particle& particle) {
    constexpr float g = 1.61803398875f;
    constexpr std::array<yw::Vec3, 12> directions{{
        {0.0f,  1.0f,  g}, {0.0f, -1.0f,  g},
        {0.0f,  1.0f, -g}, {0.0f, -1.0f, -g},
        {1.0f,  g, 0.0f}, {-1.0f,  g, 0.0f},
        {1.0f, -g, 0.0f}, {-1.0f, -g, 0.0f},
        {g, 0.0f,  1.0f}, {g, 0.0f, -1.0f},
        {-g, 0.0f,  1.0f}, {-g, 0.0f, -1.0f}
    }};
    float minimum = std::numeric_limits<float>::max();
    for (const yw::Vec3& direction : directions) {
        const yw::Vec3 offset = rotateClumpOffset(
            direction.normalized() * (particle.collisionRadius * 0.38f),
            particle.orientation);
        minimum = std::min(minimum,
            offset.y - particle.collisionRadius * 0.62f);
    }
    return minimum;
}

} // namespace

int main() {
    using namespace yw;
    using namespace yw::physics::bps;

    // Branching must preserve mass, volume, center of mass, linear/angular
    // momentum and rigid-body kinetic energy for an unforced particle.
    Settings quietSettings;
    quietSettings.gravity = {};

    // A constant world-space angular velocity must integrate to a unit
    // quaternion and match the analytic axis-angle solution (not Euler rates).
    BPSWorld orientationWorld(quietSettings);
    const ParticleId spinningId = orientationWorld.addParticle(
        {0.0f, 3.0f, 0.0f}, {}, 1.0f, 0.25f);
    const Quaternion initialSpinOrientation =
        orientationWorld.particles().front().orientation;
    if (!orientationWorld.setParticleKinematics(
        spinningId, {}, {0.0f, 0.0f, 1.0f})) {
        return fail("set angular velocity for quaternion integration test");
    }
    for (int step = 0; step < 120; ++step) {
        orientationWorld.step(1.0f / 120.0f);
    }
    const Quaternion integratedOrientation =
        orientationWorld.particles().front().orientation;
    const Quaternion expectedDelta{
        std::cos(0.5f), 0.0f, 0.0f, std::sin(0.5f)};
    const Quaternion expectedOrientation{
        expectedDelta.w * initialSpinOrientation.w -
            expectedDelta.z * initialSpinOrientation.z,
        expectedDelta.w * initialSpinOrientation.x -
            expectedDelta.z * initialSpinOrientation.y,
        expectedDelta.w * initialSpinOrientation.y +
            expectedDelta.z * initialSpinOrientation.x,
        expectedDelta.w * initialSpinOrientation.z +
            expectedDelta.z * initialSpinOrientation.w
    };
    const float orientationNorm = std::sqrt(
        integratedOrientation.w * integratedOrientation.w +
        integratedOrientation.x * integratedOrientation.x +
        integratedOrientation.y * integratedOrientation.y +
        integratedOrientation.z * integratedOrientation.z);
    const float orientationDot =
        integratedOrientation.w * expectedOrientation.w +
        integratedOrientation.x * expectedOrientation.x +
        integratedOrientation.y * expectedOrientation.y +
        integratedOrientation.z * expectedOrientation.z;
    if (!near(orientationNorm, 1.0f, 1.0e-5f) ||
        std::abs(std::abs(orientationDot) - 1.0f) > 1.0e-4f) {
        return fail("world-space angular velocity integrates with normalized quaternions");
    }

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

    // Reproduce the actual SandLab mouse strike at a physically calibrated
    // hand-tool impulse. A normal hit must disturb only the surface patch; it
    // must not launch coarse representatives or trigger a hierarchy explosion.
    BPSWorld strikeWorld;
    BPSWorld strikeControlWorld;
    strikeWorld.createTestMound();
    strikeControlWorld.createTestMound();
    ParticleId strikeTargetId = 0;
    Vec3 strikePoint{};
    float strikeTargetHeight = -1.0f;
    for (const Particle& particle : strikeWorld.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive ||
            particle.position.x * particle.position.x +
                particle.position.z * particle.position.z >= 0.8f) continue;
        if (particle.position.y > strikeTargetHeight) {
            strikeTargetHeight = particle.position.y;
            strikeTargetId = particle.id;
            strikePoint = particle.position;
        }
    }
    if (strikeTargetId == 0) return fail("find local tool-strike target");
    const std::size_t leavesBeforeStrike = strikeWorld.activeParticleCount();
    const Vec3 toolImpulse{0.0f, 16.0f, 80.0f};
    strikeWorld.applyImpulseAtPoint(strikePoint, toolImpulse, 0.55f);
    if (!nearVec(strikeWorld.totalLinearMomentum(), toolImpulse, 1.0e-3f)) {
        return fail("tool strike transfers its exact bounded momentum");
    }
    float immediateStrikeSpeed = 0.0f;
    for (const Particle& particle : strikeWorld.particles()) {
        if (particle.childCount == 0U && particle.state != ParticleState::Inactive) {
            immediateStrikeSpeed = std::max(
                immediateStrikeSpeed, particle.velocity.length());
        }
    }
    for (int i = 0; i < 240; ++i) {
        strikeWorld.step(1.0f / 120.0f);
        strikeControlWorld.step(1.0f / 120.0f);
    }
    float postStrikeMaximumSpeed = 0.0f;
    for (const Particle& particle : strikeWorld.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        if (!std::isfinite(particle.position.x) ||
            !std::isfinite(particle.position.y) ||
            !std::isfinite(particle.position.z) ||
            !std::isfinite(particle.velocity.length())) {
            return fail("tool strike leaves all active grains finite");
        }
        postStrikeMaximumSpeed = std::max(
            postStrikeMaximumSpeed, particle.velocity.length());
    }
    float controlMaximumSpeed = 0.0f;
    for (const Particle& particle : strikeControlWorld.particles()) {
        if (particle.childCount == 0U && particle.state != ParticleState::Inactive) {
            controlMaximumSpeed = std::max(
                controlMaximumSpeed, particle.velocity.length());
        }
    }
    std::cout << "DEM_STRIKE leaves=" << strikeWorld.activeParticleCount()
              << " branches=" << strikeWorld.diagnostics().branchOperations
              << " immediateMaxSpeed=" << immediateStrikeSpeed
              << " postMaxSpeed=" << postStrikeMaximumSpeed
              << " controlMaxSpeed=" << controlMaximumSpeed
              << " contacts=" << strikeWorld.diagnostics().contactCount
              << std::endl;
    if (strikeWorld.activeParticleCount() != leavesBeforeStrike ||
        strikeWorld.diagnostics().branchOperations != 0U ||
        immediateStrikeSpeed > 1.0f ||
        postStrikeMaximumSpeed > controlMaximumSpeed + 1.0f ||
        !strikeWorld.validateMass() ||
        !strikeWorld.validateVolume() ||
        !strikeWorld.validateHierarchy()) {
        return fail("normal hand-tool strike stays bounded relative to the unstruck control heap");
    }

    // Validate the production adaptive hierarchy in a gravitational heap:
    // settle with refinement enabled, strike one local top region, then continue
    // with mixed representative sizes and verify finite, conserved state.
    BPSWorld mixedResolutionWorld;
    mixedResolutionWorld.createTestMound();
    for (int i = 0; i < 1200; ++i) {
        mixedResolutionWorld.step(1.0f / 120.0f);
    }
    ParticleId mixedTargetId = 0;
    Vec3 mixedTargetPosition{};
    float mixedTargetHeight = -1.0f;
    for (const Particle& particle : mixedResolutionWorld.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive ||
            particle.position.x * particle.position.x +
                particle.position.z * particle.position.z >= 0.1f) continue;
        if (particle.position.y > mixedTargetHeight) {
            mixedTargetHeight = particle.position.y;
            mixedTargetId = particle.id;
            mixedTargetPosition = particle.position;
        }
    }
    if (mixedTargetId == 0) return fail("find adaptive heap impact target");
    mixedResolutionWorld.applyImpulseAtPoint(
        mixedTargetPosition, {0.0f, 900.0f, 0.0f}, 0.12f);
    mixedResolutionWorld.step(1.0f / 120.0f);
    if (mixedResolutionWorld.diagnostics().branchOperations == 0U) {
        return fail("localized heap impact refines material under production settings");
    }
    for (int i = 0; i < 240; ++i) {
        mixedResolutionWorld.step(1.0f / 120.0f);
    }
    float mixedMaximumSpeed = 0.0f;
    for (const Particle& particle : mixedResolutionWorld.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        if (!std::isfinite(particle.position.x) ||
            !std::isfinite(particle.position.y) ||
            !std::isfinite(particle.position.z) ||
            !std::isfinite(particle.velocity.length())) {
            return fail("mixed-resolution DEM remains finite after localized refinement");
        }
        mixedMaximumSpeed = std::max(mixedMaximumSpeed, particle.velocity.length());
    }
    std::cout << "DEM_MIXED leaves=" << mixedResolutionWorld.activeParticleCount()
              << " branches=" << mixedResolutionWorld.diagnostics().branchOperations
              << " maxSpeed=" << mixedMaximumSpeed
              << " maxForce=" << mixedResolutionWorld.diagnostics().maximumNormalContactForce
              << '\n';
    if (mixedResolutionWorld.activeParticleCount() >
            mixedResolutionWorld.settings().maximumActiveParticles ||
        mixedMaximumSpeed > 25.0f ||
        !mixedResolutionWorld.validateMass() ||
        !mixedResolutionWorld.validateVolume() ||
        !mixedResolutionWorld.validateHierarchy()) {
        return fail("mixed-resolution heap remains bounded and conserves material invariants");
    }

    // Isolate the rolling/sliding law on a plane with the same slope as
    // the initial heap. With sufficient static friction and rolling resistance,
    // a single representative should remain supported instead of freely rolling.
    Settings inclineSettings;
    inclineSettings.maximumLevel = 0U;
    BPSWorld inclineWorld(inclineSettings);
    inclineWorld.clearStaticPlanes();
    constexpr float testSlope = 0.61f;
    const float slopeAngle = std::atan(testSlope);
    const Vec3 slopeNormal{
        std::sin(slopeAngle), std::cos(slopeAngle), 0.0f};
    const Vec3 downhillTangent{
        std::cos(slopeAngle), -std::sin(slopeAngle), 0.0f};
    inclineWorld.addStaticPlane(CollisionPlane{
        {}, slopeNormal, 0.74f, 0.58f, 0.0f
    });
    Material inclineSand;
    inclineSand.trueDensity = 2650.0f;
    inclineSand.bulkDensity = 1580.0f;
    inclineSand.staticFriction = 0.74f;
    inclineSand.dynamicFriction = 0.58f;
    inclineSand.restitution = 0.045f;
    inclineSand.normalStiffness = 180000.0f;
    inclineSand.damping = 0.22f;
    inclineSand.rollingResistance = 0.80f;
    constexpr float inclineRadius = 0.21f;
    // addParticle assigns ID 1 in this isolated world. Match its deterministic
    // orientation and place the actual lowest tetrahedral lobe tangent to the
    // inclined plane; using the bounding-sphere radius leaves a false initial gap.
    const Vec3 inclineRotation{
        std::fmod(2.39996323f, 2.0f * 3.14159265358979323846f),
        std::fmod(0.75487766f, 2.0f * 3.14159265358979323846f),
        std::fmod(1.32471796f, 2.0f * 3.14159265358979323846f)
    };
    constexpr float inclineGoldenRatio = 1.61803398875f;
    constexpr std::array<Vec3, 12> inclineLobes{{
        {0.0f,  1.0f,  inclineGoldenRatio},
        {0.0f, -1.0f,  inclineGoldenRatio},
        {0.0f,  1.0f, -inclineGoldenRatio},
        {0.0f, -1.0f, -inclineGoldenRatio},
        {1.0f,  inclineGoldenRatio, 0.0f},
        {-1.0f, inclineGoldenRatio, 0.0f},
        {1.0f, -inclineGoldenRatio, 0.0f},
        {-1.0f,-inclineGoldenRatio, 0.0f},
        {inclineGoldenRatio, 0.0f,  1.0f},
        {inclineGoldenRatio, 0.0f, -1.0f},
        {-inclineGoldenRatio, 0.0f,  1.0f},
        {-inclineGoldenRatio, 0.0f, -1.0f}
    }};
    float inclineSupport = 0.0f;
    for (const Vec3& direction : inclineLobes) {
        const Vec3 offset = rotateClumpOffset(
            direction.normalized() * (inclineRadius * 0.38f),
            inclineRotation);
        inclineSupport = std::max(
            inclineSupport, dot(offset, -slopeNormal) + inclineRadius * 0.62f);
    }
    const float inclineMass = inclineSand.trueDensity *
        (4.0f / 3.0f) * 3.14159265358979323846f *
        inclineRadius * inclineRadius * inclineRadius;
    // Preload the compliant contact by the normal static weight / stiffness.
    // Starting at near-zero overlap would let the grain accelerate before its
    // normal spring can build the force required to support its weight.
    const float planeNormalStiffness = inclineSand.normalStiffness * 1.8f;
    const float normalLoad = inclineMass *
        std::abs(dot(inclineSettings.gravity, slopeNormal));
    const float preload = normalLoad / planeNormalStiffness;
    const Vec3 inclineStart = slopeNormal * (inclineSupport - preload);
    (void)inclineWorld.addParticle(
        inclineStart, {}, inclineMass, inclineRadius, inclineSand);
    for (int i = 0; i < 7200; ++i) {
        inclineWorld.step(1.0f / 120.0f);
    }
    const Particle& inclineParticle = inclineWorld.particles().front();
    const float inclineTravel = dot(
        inclineParticle.position - inclineStart, downhillTangent);
    std::cout << "DEM_INCLINE travel=" << inclineTravel
              << " speed=" << inclineParticle.velocity.length()
              << " contacts=" << inclineWorld.diagnostics().contactCount
              << " normalForce=" << inclineWorld.diagnostics().totalNormalContactForce
              << " maxForce=" << inclineWorld.diagnostics().maximumNormalContactForce
              << " angularSpeed=" << inclineParticle.angularVelocity.length()
              << " tangentForce=" << inclineWorld.diagnostics().totalTangentialContactForce
              << " angleDeg=" << (slopeAngle * 57.2957795f) << '\n';
    if (!std::isfinite(inclineTravel) ||
        std::abs(inclineTravel) > 0.20f ||
        inclineParticle.velocity.length() > 0.15f) {
        return fail("a representative rests on a slope below its calibrated friction/rolling limit");
    }

    // First allow the seeded bulk to settle under gravity and the DEM
    // contact network. Only then measure the locality of a later excavation hit.
    Settings unrefinedHeapSettings;
    unrefinedHeapSettings.maximumLevel = 0U; // Isolate base DEM stability from refinement.
    BPSWorld localMoundWorld(unrefinedHeapSettings);
    localMoundWorld.createTestMound();
    for (int second = 0; second < 6; ++second) {
        for (int i = 0; i < 1200; ++i) {
            localMoundWorld.step(1.0f / 120.0f);
        }
        float stageMaxSpeed = 0.0f;
        std::vector<float> stageSpeeds;
        for (const Particle& particle : localMoundWorld.particles()) {
            if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
            const float speed = particle.velocity.length();
            stageMaxSpeed = std::max(stageMaxSpeed, speed);
            stageSpeeds.push_back(speed);
        }
        std::sort(stageSpeeds.begin(), stageSpeeds.end());
        const float stageP95 = stageSpeeds.empty() ? 0.0f :
            stageSpeeds[static_cast<std::size_t>(
                0.95f * static_cast<float>(stageSpeeds.size() - 1U))];
        std::cout << "DEM_SETTLE_T=" << ((second + 1) * 10)
                  << " p95=" << stageP95 << " max=" << stageMaxSpeed
                  << " contacts=" << localMoundWorld.diagnostics().contactCount
                  << '\n';
    }
    const std::vector<Particle> moundBefore = localMoundWorld.particles();
    float settledMaxSpeed = 0.0f;
    float minimumGroundClearance = std::numeric_limits<float>::max();
    std::vector<float> settledSpeeds;
    settledSpeeds.reserve(moundBefore.size());
    for (const Particle& particle : moundBefore) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        const float speed = particle.velocity.length();
        settledMaxSpeed = std::max(settledMaxSpeed, speed);
        settledSpeeds.push_back(speed);
        minimumGroundClearance = std::min(
            minimumGroundClearance,
            particle.position.y + clumpBottomExtent(particle) -
                localMoundWorld.settings().groundHeight);
    }
    std::sort(settledSpeeds.begin(), settledSpeeds.end());
    const float p95Speed = settledSpeeds.empty() ? 0.0f :
        settledSpeeds[static_cast<std::size_t>(
            0.95f * static_cast<float>(settledSpeeds.size() - 1U))];
    float maximumHeapHeight = localMoundWorld.settings().groundHeight;
    float maximumHeapRadius = 0.0f;
    std::size_t preCutLocalCandidates = 0U;
    for (const Particle& particle : moundBefore) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        maximumHeapHeight = std::max(maximumHeapHeight, particle.position.y);
        maximumHeapRadius = std::max(maximumHeapRadius,
            std::sqrt(particle.position.x * particle.position.x +
                      particle.position.z * particle.position.z));
        const float localDistance = std::sqrt(
            (particle.position.x - 2.45f) * (particle.position.x - 2.45f) +
            particle.position.z * particle.position.z);
        if (localDistance < 3.0f && particle.position.y > 0.65f) {
            ++preCutLocalCandidates;
        }
    }
    std::cout << "DEM_SETTLE maxSpeed=" << settledMaxSpeed
              << " p95Speed=" << p95Speed
              << " maxHeight=" << maximumHeapHeight
              << " maxRadius=" << maximumHeapRadius
              << " localCandidates=" << preCutLocalCandidates
              << " minClearance=" << minimumGroundClearance
              << " contacts=" << localMoundWorld.diagnostics().contactCount
              << " normalForce=" << localMoundWorld.diagnostics().totalNormalContactForce
              << " mass=" << localMoundWorld.totalMass() << '\n';
    if (localMoundWorld.sleepingParticleCount() != 0U ||
        localMoundWorld.diagnostics().contactCount == 0U ||
        localMoundWorld.diagnostics().totalNormalContactForce <= 0.0f ||
        localMoundWorld.diagnostics().maximumNormalContactForce <= 0.0f) {
        return fail("gravity is carried by an active persistent contact network");
    }
    if (minimumGroundClearance < -0.04f || p95Speed > 0.45f || settledMaxSpeed > 1.6f) {
        return fail("DEM heap remains above the ground and reaches a bounded settling state");
    }
    if (!localMoundWorld.validateMass() || !localMoundWorld.validateVolume()) {
        return fail("gravity-driven heap settling conserves material mass and volume");
    }
    // Excavate a finite volume from one flank, and run an identical control
    // heap without excavation. Comparing the two isolates excavation-induced
    // slump from the natural residual settling of the coarse DEM heap.
    BPSWorld controlMoundWorld = localMoundWorld;
    const Vec3 excavationCenter{2.45f, 0.65f, 0.0f};
    constexpr float excavationRadius = 0.82f;
    const float massBeforeExcavation = localMoundWorld.totalMass();
    const std::size_t removedParticles =
        localMoundWorld.removeMaterialInSphere(excavationCenter, excavationRadius);
    const float massAfterExcavation = localMoundWorld.totalMass();
    if (removedParticles < 3U || !(massAfterExcavation < massBeforeExcavation)) {
        return fail("side excavation removes a real finite quantity of material");
    }
    if (!localMoundWorld.validateMass() || !localMoundWorld.validateVolume() ||
        !localMoundWorld.validateHierarchy()) {
        return fail("side excavation preserves remaining hierarchy and material accounting");
    }

    constexpr int excavationSteps = 240;
    for (int i = 0; i < excavationSteps; ++i) {
        localMoundWorld.step(1.0f / 120.0f);
        controlMoundWorld.step(1.0f / 120.0f);
    }
    float maximumLocalDrop = 0.0f;
    float maximumOppositeVelocityChange = 0.0f;
    float maximumOppositePositionError = 0.0f;
    std::size_t localSurvivors = 0U;
    for (std::size_t i = 0; i < moundBefore.size(); ++i) {
        const Particle& before = moundBefore[i];
        if (before.childCount != 0U || before.state == ParticleState::Inactive) continue;
        const Particle& after = localMoundWorld.particles()[i];
        const Particle& controlAfter = controlMoundWorld.particles()[i];
        if (after.state == ParticleState::Inactive ||
            controlAfter.state == ParticleState::Inactive) continue;

        const float horizontalDistance = std::sqrt(
            (before.position.x - excavationCenter.x) *
                (before.position.x - excavationCenter.x) +
            (before.position.z - excavationCenter.z) *
                (before.position.z - excavationCenter.z));
        if (horizontalDistance < 3.0f &&
            before.position.y > excavationCenter.y) {
            ++localSurvivors;
            maximumLocalDrop = std::max(
                maximumLocalDrop, controlAfter.position.y - after.position.y);
        }

        if (before.position.x < -2.0f) {
            maximumOppositeVelocityChange = std::max(
                maximumOppositeVelocityChange,
                (after.velocity - controlAfter.velocity).length());
            maximumOppositePositionError = std::max(
                maximumOppositePositionError,
                (after.position - controlAfter.position).length());
        }
    }
    std::cout << "DEM_EXCAVATION removed=" << removedParticles
              << " localSurvivors=" << localSurvivors
              << " maxLocalDropVsControl=" << maximumLocalDrop
              << " oppositeDvVsControl=" << maximumOppositeVelocityChange
              << " oppositeErrorVsControl=" << maximumOppositePositionError << '\n';
    if (localSurvivors == 0U || maximumLocalDrop < 0.025f) {
        return fail("unsupported material beside a side cut responds by slumping");
    }
    if (maximumOppositeVelocityChange > 0.8f ||
        maximumOppositePositionError > 0.22f) {
        return fail("a local side cut does not trigger an unsupported far-field collapse");
    }
    if (!localMoundWorld.validateMass() ||
        !localMoundWorld.validateVolume() ||
        !localMoundWorld.validateHierarchy()) {
        return fail("side excavation and resulting slump preserve remaining material accounting");
    }

    // Surface samples are world-space material data, not constrained to the
    // old renderer's fixed +/-7 metre square.
    BPSWorld worldExtent;
    (void)worldExtent.addParticle({8.5f, 0.5f, 0.0f}, {}, 1.0f, 0.25f);
    std::vector<SurfaceSample> extendedSamples;
    worldExtent.buildSurfaceSamples(extendedSamples);
    if (extendedSamples.size() != 1U ||
        extendedSamples.front().position.x <= 7.0f) {
        return fail("BPS surface samples remain available outside the old render square");
    }

    // Falling material must collide with the environment and settle instead
    // of passing through the ground or behaving like a fluid.
    BPSWorld fallingWorld;
    const ParticleId falling = fallingWorld.addParticle(
        {0.0f, 3.0f, 0.0f}, {}, 1.0f, 0.25f);
    (void)falling;
    for (int i = 0; i < 600; ++i) fallingWorld.step(1.0f / 120.0f);
    const Particle& settled = fallingWorld.particles().front();
    const float settledBottom = settled.position.y + clumpBottomExtent(settled);
    if (!std::isfinite(settledBottom) ||
        std::abs(settledBottom - fallingWorld.settings().groundHeight) > 0.03f)
        return fail("clump settles on the environment plane without penetrating it");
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
    float maximumMoundRadius = 0.0f;
    for (const Particle& particle : moundWorld.particles()) {
        if (particle.childCount != 0U || particle.state == ParticleState::Inactive) continue;
        maximumMoundRadius = std::max(maximumMoundRadius,
            std::sqrt(particle.position.x * particle.position.x +
                      particle.position.z * particle.position.z));
    }
    if (surfaceSamples.empty() || moundWorld.activeParticleCount() < 900U ||
        maximumMoundRadius < 3.8f) {
        return fail("SandLab mound has the intended dense material coverage and radius");
    }
    if (!moundWorld.validateMass() || !moundWorld.validateHierarchy() ||
        !moundWorld.validateVolume())
        return fail("initial mound hierarchy, mass and volume invariants");

    std::cout
        << "PASS: branching/merging conserve mass, both volume measures, momentum and energy\n"
        << "PASS: hierarchy prevents parent/child double counting\n"
        << "PASS: localized impulses affect only nearby particles\n"
        << "PASS: adaptive resolution branches the impacted particle only\n"
        << "PASS: mixed-resolution heap remains finite after local refinement\n"
        << "PASS: gravity-driven heap settles with persistent load-bearing contacts\n"
        << "PASS: side excavation removes material and induces local slump\n"
        << "PASS: side excavation leaves the opposite flank close to its control trajectory\n"
        << "PASS: BPS surface samples remain available beyond the old render bounds\n"
        << "PASS: dense mound seed preserves its intended radius and coverage\n"
        << "PASS: particles settle on environment planes\n"
        << "PASS: dust transfer conserves mass, volume and emission momentum\n"
        << "PASS: SandLab mound exposes surface samples, not render particles\n";
    return 0;
}
