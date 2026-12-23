#include "YourWorld/Sand/SandWorld.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace {
[[nodiscard]] bool near(float a, float b, float epsilon = 1.0e-3f) {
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
        std::cerr << "SandMaterial parameter sanitization test failed.\n";
        return 1;
    }

    world.setMaterial(SandMaterial{});
    world.createTestMound();
    const float initialMass = world.totalMass();
    const std::size_t initialStored = world.storedGrainCount();
    std::vector<SandSurfaceSample> surface;
    world.buildSurfaceSamples(surface);
    if (initialStored < 80U || world.particleCount() != 0U ||
        surface.size() != initialStored || initialMass <= 0.0f) {
        std::cerr << "BPS idle state must contain stored bulk and zero active DEM bodies.\n";
        return 1;
    }

    // Idle frames do not run the DEM solver.
    for (int i = 0; i < 30; ++i) world.step(1.0f / 60.0f);
    if (world.particleCount() != 0U || world.storedGrainCount() != initialStored ||
        world.diagnostics().substeps != 0U ||
        world.diagnostics().physicsMilliseconds != 0.0) {
        std::cerr << "BPS idle state unexpectedly executed DEM physics.\n";
        return 1;
    }

    Vec3 hitPoint{};
    if (!world.raycastSurface({0.0f, 10.0f, -2.0f},
                              {0.0f, -1.0f, 0.0f}, hitPoint) ||
        !finite(hitPoint) || hitPoint.y <= 0.0f) {
        std::cerr << "Raycast did not hit the dormant BPS dune.\n";
        return 1;
    }

    world.strike(hitPoint, Vec3{0.0f, 0.0f, -1.0f}, 1.65f, 3.8f);
    const std::size_t activeAfterWake = world.particleCount();
    const std::size_t storedAfterWake = world.storedGrainCount();
    const std::uint64_t branchCountAfterWake = world.branchActivationCount();
    if (activeAfterWake == 0U || activeAfterWake > 2048U ||
        storedAfterWake >= initialStored ||
        !near(world.totalMass(), initialMass, initialMass * 1.0e-4f)) {
        std::cerr << "BPS local activation or mass conservation failed: active="
                  << activeAfterWake << " stored=" << storedAfterWake
                  << " massDelta=" << world.totalMass() - initialMass << "\n";
        return 1;
    }

    // A strong local impulse should move one branch far enough to request
    // activation of neighboring dormant grains.
    const auto targetIt = std::max_element(
        world.particles().begin(), world.particles().end(),
        [](const SandParticle& a, const SandParticle& b) {
            return a.position.x < b.position.x;
        });
    const SandParticle target = *targetIt;
    world.applyImpulseAtPoint(
        target.id, target.position + Vec3{0.0f, 0.0f, target.radius},
        Vec3{60.0f, 0.0f, 0.0f});
    for (int i = 0; i < 4; ++i) world.step(1.0f / 60.0f);
    if (world.branchActivationCount() <= branchCountAfterWake ||
        world.storedGrainCount() >= storedAfterWake ||
        !near(world.totalMass(), initialMass, initialMass * 1.0e-4f)) {
        std::cerr << "BPS branch propagation or mass conservation failed: branches="
                  << world.branchActivationCount() << " branchesAtWake=" << branchCountAfterWake
                  << " activeAtWake=" << activeAfterWake
                  << " storedAtWake=" << storedAfterWake
                  << " storedNow=" << world.storedGrainCount()
                  << " massDelta=" << world.totalMass() - initialMass << "\n";
        return 1;
    }
    const bool branchStayedLocal = std::all_of(
        world.particles().begin(), world.particles().end(),
        [&hitPoint](const SandParticle& particle) {
            const float dx = particle.position.x - hitPoint.x;
            const float dz = particle.position.z - hitPoint.z;
            return dx * dx + dz * dz <= 3.8f * 3.8f;
        });
    if (!branchStayedLocal) {
        std::cerr << "BPS avalanche escaped its local activation radius.\n";
        return 1;
    }

    bool validParticles = true;
    for (const SandParticle& particle : world.particles()) {
        float internalMass = 0.0f;
        for (const SandInternalGrain& grain : particle.internalGrains) {
            internalMass += grain.mass;
            if (!finite(grain.localPosition) || grain.mass <= 0.0f ||
                grain.radius <= 0.0f) validParticles = false;
        }
        if (!finite(particle.position) || !finite(particle.velocity) ||
            !near(internalMass, particle.mass, 1.0e-3f) ||
            particle.position.y < particle.radius * 0.5f - 1.0e-3f ||
            particle.velocity.length() > 8.001f) validParticles = false;
    }
    if (!validParticles || !std::isfinite(world.kineticEnergy())) {
        std::cerr << "BPS active DEM particle stability test failed.\n";
        return 1;
    }

    std::vector<SandVisualParticle> visuals;
    world.buildVisualParticles(visuals);
    if (visuals.empty() || std::any_of(visuals.begin(), visuals.end(),
        [](const SandVisualParticle& grain) {
            return grain.radius <= 0.0f || grain.radius > 0.13f ||
                   !finite(grain.position);
        })) {
        std::cerr << "BPS refined active grains must be visible and remain at fine scale.\n";
        return 1;
    }

    const float massBeforeExtraction = world.totalMass();
    const float extracted = world.extractMassAtPoint(hitPoint, 1.0f, 0.01f);
    world.depositMassAtPoint(hitPoint, extracted);
    if (extracted <= 0.0f ||
        !near(world.totalMass(), massBeforeExtraction, massBeforeExtraction * 1.0e-5f)) {
        std::cerr << "BPS static/active material mass transfer test failed.\n";
        return 1;
    }

    SandWorld staticOnly;
    staticOnly.createTestMound();
    const float staticMass = staticOnly.totalMass();
    const float transferred = staticOnly.extractMassAtPoint(hitPoint, 1.0f, 0.01f);
    staticOnly.depositMassAtPoint(hitPoint, transferred);
    if (transferred <= 0.0f || !near(staticOnly.totalMass(), staticMass, staticMass * 1.0e-5f) ||
        staticOnly.particleCount() != 0U) {
        std::cerr << "Dormant material must support mass transfer without waking DEM.\n";
        return 1;
    }

    // A zero-force event must not wake a dormant BPS region.
    SandWorld sleeping;
    sleeping.createTestMound();
    const float sleepingMass = sleeping.totalMass();
    const std::size_t sleepingStored = sleeping.storedGrainCount();
    sleeping.strike(Vec3{0.0f, 1.35f, -2.0f},
                    Vec3{0.0f, -1.0f, 0.0f}, 0.15f, 0.0f);
    sleeping.step(1.0f / 60.0f);
    if (sleeping.hasActiveParticles() ||
        sleeping.storedGrainCount() != sleepingStored ||
        !near(sleeping.totalMass(), sleepingMass, sleepingMass * 1.0e-5f) ||
        sleeping.diagnostics().substeps != 0U) {
        std::cerr << "BPS zero-force event incorrectly activated dormant material.\n";
        return 1;
    }

    std::cout << "BPS idle storage, local DEM activation, bounded branch propagation, "
                 "visible fine grains, static supports, mass conservation, and raycast tests passed.\n";
    return 0;
}
