#include "YourWorld/Sand/SandWorld.hpp"

#include <cmath>
#include <iostream>
#include <vector>

namespace {
[[nodiscard]] bool near(float a, float b, float epsilon = 1.0e-4f) {
    return std::abs(a - b) <= epsilon;
}
[[nodiscard]] bool finite(const yw::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
}

int main() {
    using namespace yw;
    using namespace yw::sand;

    SandWorld world;
    SandMaterial invalidMaterial;
    invalidMaterial.coarseParticleRadius = -1.0f;
    invalidMaterial.frictionCoefficient = 4.0f;
    invalidMaterial.youngModulus = -10.0f;
    invalidMaterial.poissonRatio = 0.8f;
    invalidMaterial.restitutionCoefficient = 0.0f;
    invalidMaterial.rollingFrictionCoefficient = 1.0f;
    world.setMaterial(invalidMaterial);
    if (!near(world.material().coarseParticleRadius, 0.025f) ||
        !near(world.material().frictionCoefficient, 2.0f) ||
        !near(world.material().youngModulus, 1000.0f) ||
        !near(world.material().poissonRatio, 0.49f) ||
        !near(world.material().restitutionCoefficient, 0.01f) ||
        !near(world.material().rollingFrictionCoefficient, 0.5f)) {
        std::cerr << "SandMaterial parameter sanitization test failed.\\n";
        return 1;
    }
    world.setMaterial(SandMaterial{});

    SandWorld impulseWorld;
    impulseWorld.createTestMound();
    const SandParticle impulseTarget = impulseWorld.particles().front();
    const Vec3 appliedImpulse{20.0f, 0.0f, 0.0f};
    const Vec3 impulsePoint = impulseTarget.position + Vec3{0.0f, 0.0f, impulseTarget.radius};
    impulseWorld.applyImpulseAtPoint(impulseTarget.id, impulsePoint, appliedImpulse);
    const SandParticle* impulseResult = nullptr;
    for (const SandParticle& particle : impulseWorld.particles()) {
        if (particle.id == impulseTarget.id) {
            impulseResult = &particle;
            break;
        }
    }
    if (impulseResult == nullptr ||
        !near((impulseResult->velocity * impulseResult->mass - appliedImpulse).length(), 0.0f, 1.0e-3f) ||
        impulseResult->angularVelocity.length() <= 1.0f ||
        impulseWorld.kineticEnergy() <= 0.0f) {
        std::cerr << "Off-center impulse linear/angular momentum test failed.\\n";
        return 1;
    }
    SandWorld massTransferWorld;
    massTransferWorld.createTestMound();
    const float massBeforeTransfer = massTransferWorld.totalMass();
    const Vec3 massTransferPoint = massTransferWorld.particles().front().position;
    const float airborneMass = massTransferWorld.extractMassAtPoint(
        massTransferPoint, 0.75f, 0.001f);
    const float massWhileAirborne = massTransferWorld.totalMass() + airborneMass;
    massTransferWorld.depositMassAtPoint(massTransferPoint, airborneMass);
    if (airborneMass <= 0.0f ||
        !near(massWhileAirborne, massBeforeTransfer, 1.0e-4f) ||
        !near(massTransferWorld.totalMass(), massBeforeTransfer, 1.0e-4f)) {
        std::cerr << "Sand-to-dust mass transfer conservation test failed.\\n";
        return 1;
    }

    SandWorld refinementAngularWorld;
    refinementAngularWorld.createTestMound();
    std::uint32_t refinementId = 0;
    float nearestCenter = 1.0e9f;
    for (const SandParticle& particle : refinementAngularWorld.particles()) {
        const float distance = (particle.position - Vec3{0.0f, 0.22f, -2.0f}).lengthSquared();
        if (distance < nearestCenter) {
            nearestCenter = distance;
            refinementId = particle.id;
        }
    }
    const SandParticle* sourceParticle = nullptr;
    for (const SandParticle& particle : refinementAngularWorld.particles())
        if (particle.id == refinementId) sourceParticle = &particle;
    if (sourceParticle == nullptr) return 1;
    const SandParticle sourceCopy = *sourceParticle;
    const Vec3 angularImpulsePoint = sourceCopy.position + Vec3{0.0f, 0.0f, sourceCopy.radius};
    refinementAngularWorld.applyImpulseAtPoint(
        refinementId, angularImpulsePoint, Vec3{1.0f, 0.0f, 0.0f});
    SandParticle spunSource{};
    for (const SandParticle& particle : refinementAngularWorld.particles())
        if (particle.id == refinementId) spunSource = particle;
    const Vec3 originalAngularMomentum =
        refinementAngularWorld.angularMomentum();
    refinementAngularWorld.strike(
        spunSource.position, Vec3{0.0f, 1.0f, 0.0f}, 0.0f, 0.0f);
    const Vec3 refinedAngularMomentum =
        refinementAngularWorld.angularMomentum();
    if (refinementAngularWorld.refinedParticleCount() < 8 ||
        (refinedAngularMomentum - originalAngularMomentum).length() > 0.01f) {
        std::cerr << "Refinement angular momentum conservation test failed: refined="
                  << refinementAngularWorld.refinedParticleCount()
                  << " delta=" << (refinedAngularMomentum - originalAngularMomentum).length()
                  << "\\n";
        return 1;
    }

    world.createTestMound();
    const std::size_t coarseCount = world.particleCount();
    const float initialMass = world.totalMass();
    bool validInternalAggregate = true;
    for (const SandParticle& particle : world.particles()) {
        float internalMass = 0.0f;
        Vec3 internalCenter{};
        for (const SandInternalGrain& grain : particle.internalGrains) {
            internalMass += grain.mass;
            internalCenter += grain.localPosition * grain.mass;
            if (!finite(grain.localPosition) || grain.mass <= 0.0f || grain.radius <= 0.0f)
                validInternalAggregate = false;
        }
        if (!near(internalMass, particle.mass, 1.0e-5f) ||
            internalCenter.length() > 1.0e-5f) validInternalAggregate = false;
    }
    if (!validInternalAggregate) {
        std::cerr << "Hidden six-direction DEM aggregate mass/centroid test failed.\\n";
        return 1;
    }
    bool foundEllipsoidalGrain = false;
    for (const SandParticle& particle : world.particles()) {
        const float volumeScale = particle.shapeScale.x *
            particle.shapeScale.y * particle.shapeScale.z;
        if (std::abs(volumeScale - 1.0f) > 1.0e-3f ||
            !std::isfinite(particle.orientation.w) ||
            !std::isfinite(particle.orientation.x) ||
            !std::isfinite(particle.orientation.y) ||
            !std::isfinite(particle.orientation.z) ||
            std::abs(particle.orientation.w * particle.orientation.w +
                     particle.orientation.x * particle.orientation.x +
                     particle.orientation.y * particle.orientation.y +
                     particle.orientation.z * particle.orientation.z - 1.0f) > 1.0e-3f) {
            std::cerr << "Ellipsoid shape/orientation normalization test failed.\\n";
            return 1;
        }
        if (std::abs(particle.shapeScale.x - 1.0f) > 0.08f ||
            std::abs(particle.shapeScale.y - 1.0f) > 0.08f ||
            std::abs(particle.shapeScale.z - 1.0f) > 0.08f) {
            foundEllipsoidalGrain = true;
        }
    }
    if (!foundEllipsoidalGrain) {
        std::cerr << "Non-spherical physical grain generation test failed.\\n";
        return 1;
    }
    if (coarseCount < 80 || initialMass <= 0.0f || !world.wind().enabled) {
        std::cerr << "Sand mound initialization or default wind test failed.\n";
        return 1;
    }

    std::vector<SandVisualParticle> visuals;
    world.buildVisualParticles(visuals);
    const std::size_t initialVisualCount = visuals.size();
    if (initialVisualCount != 0) {
        std::cerr << "Static bulk sand should remain on the heightfield, not render as loose chunks.\n";
        return 1;
    }

    world.strike({0.0f, 0.52f, 0.0f}, {0.0f, 0.25f, -1.0f}, 0.95f, 2.8f);
    std::uint8_t deepestLevel = 0;
    for (const SandParticle& particle : world.particles()) {
        if (particle.lodLevel > deepestLevel) deepestLevel = particle.lodLevel;
    }
    bool refinedInternalMassValid = true;
    for (const SandParticle& particle : world.particles()) {
        float internalMass = 0.0f;
        for (const SandInternalGrain& grain : particle.internalGrains)
            internalMass += grain.mass;
        if (!near(internalMass, particle.mass, 1.0e-5f))
            refinedInternalMassValid = false;
    }
    if (world.refinedParticleCount() == 0 ||
        world.particleCount() <= coarseCount || deepestLevel < 3 ||
        !near(world.totalMass(), initialMass, 0.25f) ||
        !refinedInternalMassValid) {
        std::cerr << "Four-level adaptive DEM failed: initial=" << coarseCount
                  << " current=" << world.particleCount()
                  << " refined=" << world.refinedParticleCount()
                  << " deepestLOD=" << static_cast<int>(deepestLevel)
                  << " initialMass=" << initialMass
                  << " currentMass=" << world.totalMass() << "\\n";
        return 1;
    }
    world.buildVisualParticles(visuals);
    if (visuals.size() <= initialVisualCount) {
        std::cerr << "Visual detail did not increase after physical refinement.\n";
        return 1;
    }

    for (int i = 0; i < 180; ++i) world.step(1.0f / 60.0f);
    if (!near(world.totalMass(), initialMass, 0.25f) ||
        !std::isfinite(world.kineticEnergy())) {
        std::cerr << "DEM long-run mass/energy stability test failed.\n";
        return 1;
    }
    for (const SandParticle& particle : world.particles()) {
        if (!finite(particle.position) || !finite(particle.velocity) ||
            particle.position.y < particle.radius * 0.5f - 1.0e-3f ||
            particle.velocity.length() > 8.001f) {
            std::cerr << "DEM particle stability/bounds test failed.\n";
            return 1;
        }
    }

    SandWorld calm;
    SandWorld windy;
    calm.createTestMound();
    windy.createTestMound();
    calm.setWindEnabled(false);
    windy.setWindSpeed(8.0f);
    for (int i = 0; i < 120; ++i) {
        calm.step(1.0f / 60.0f);
        windy.step(1.0f / 60.0f);
    }
    const auto centerX = [](const SandWorld& sample) {
        float weightedX = 0.0f;
        for (const SandParticle& p : sample.particles()) weightedX += p.position.x * p.mass;
        return weightedX / sample.totalMass();
    };
    if (!windy.wind().enabled || !finite(windy.wind().direction) ||
        !near(calm.totalMass(), windy.totalMass(), 0.002f) ||
        centerX(windy) <= centerX(calm) + 0.001f) {
        std::cerr << "Wind force direction or mass stability test failed.\n";
        return 1;
    }

    world.setWindEnabled(false);
    world.setWindEnabled(true);
    world.rotateWind(0.5f);
    world.setWindSpeed(3.0f);
    if (!world.wind().enabled || !near(world.wind().speed, 3.0f) ||
        !finite(world.wind().direction)) {
        std::cerr << "Wind controls test failed.\n";
        return 1;
    }

    std::cout << "SandLab DEM, three-level adaptive LOD, mass conservation, visual expansion, "
                 "stability, and wind tests passed.\n";
    return 0;
}
