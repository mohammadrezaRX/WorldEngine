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
    invalidMaterial.normalStiffness = -10.0f;
    world.setMaterial(invalidMaterial);
    if (!near(world.material().coarseParticleRadius, 0.025f) ||
        !near(world.material().frictionCoefficient, 2.0f) ||
        !near(world.material().normalStiffness, 100.0f)) {
        std::cerr << "SandMaterial parameter sanitization test failed.\\n";
        return 1;
    }
    world.setMaterial(SandMaterial{});
    world.createTestMound();
    const std::size_t coarseCount = world.particleCount();
    const float initialMass = world.totalMass();
    if (coarseCount < 80 || initialMass <= 0.0f || !world.wind().enabled) {
        std::cerr << "Sand mound initialization or default wind test failed.\n";
        return 1;
    }

    std::vector<SandVisualParticle> visuals;
    world.buildVisualParticles(visuals);
    const std::size_t initialVisualCount = visuals.size();
    if (initialVisualCount < coarseCount * 8) {
        std::cerr << "Visual grain expansion test failed.\n";
        return 1;
    }

    world.strike({0.0f, 0.52f, 0.0f}, {0.0f, 0.25f, -1.0f}, 0.95f, 2.8f);
    if (world.refinedParticleCount() == 0 ||
        world.particleCount() <= coarseCount ||
        !near(world.totalMass(), initialMass, 0.01f)) {
        std::cerr << "Adaptive 8:1 failed: initial=" << coarseCount << " current=" << world.particleCount() << " refined=" << world.refinedParticleCount() << " initialMass=" << initialMass << " currentMass=" << world.totalMass() << "\\n";
        return 1;
    }
    world.buildVisualParticles(visuals);
    if (visuals.size() <= initialVisualCount) {
        std::cerr << "Visual detail did not increase after physical refinement.\n";
        return 1;
    }

    for (int i = 0; i < 180; ++i) world.step(1.0f / 60.0f);
    if (!near(world.totalMass(), initialMass, 0.01f) ||
        !std::isfinite(world.kineticEnergy())) {
        std::cerr << "DEM long-run mass/energy stability test failed.\n";
        return 1;
    }
    for (const SandParticle& particle : world.particles()) {
        if (!finite(particle.position) || !finite(particle.velocity) ||
            particle.position.y < particle.radius - 1.0e-3f ||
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

    std::cout << "SandLab DEM, adaptive 8:1 LOD, mass conservation, visual expansion, "
                 "stability, and wind tests passed.\n";
    return 0;
}
