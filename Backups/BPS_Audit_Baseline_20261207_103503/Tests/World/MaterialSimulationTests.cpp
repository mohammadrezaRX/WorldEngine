#include "YourWorld/Simulation/MaterialSimulation2D.hpp"

#include <cmath>
#include <iostream>

namespace {
int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

bool hasMaterialBelow(
    const yw::simulation::MaterialSimulation2D& simulation,
    yw::simulation::Material2D material, int minimumY) {
    for (int y = minimumY; y < simulation.height(); y += 3) {
        for (int x = 0; x < simulation.width(); x += 3) {
            if (simulation.cellAt(x, y) == material) return true;
        }
    }
    return false;
}
}

int main() {
    using yw::Vec2;
    using yw::simulation::Material2D;
    using yw::simulation::MaterialSimulation2D;

    MaterialSimulation2D::Settings settings{};
    settings.width = 320;
    settings.height = 240;
    settings.maxGranularParticles = 3000;
    settings.maxWaterParticles = 3000;
    settings.maxFlameParticles = 1000;
    settings.solverSubSteps = 3;
    MaterialSimulation2D simulation(settings);

    // Granular sand must fall as independent grains and remain conserved.
    simulation.paintCircle(80, 25, 14, Material2D::Sand);
    const std::size_t initialSand = simulation.count(Material2D::Sand);
    if (initialSand < 8U) return fail("sand brush creates individual grains");
    for (int i = 0; i < 150; ++i) simulation.update(1.0f / 60.0f);
    if (simulation.count(Material2D::Sand) != initialSand)
        return fail("sand grains are conserved during DEM motion");
    if (!hasMaterialBelow(simulation, Material2D::Sand, 150))
        return fail("sand falls under gravity and settles on the floor");

    // Stable connected grains collapse into composite proxies without losing their
    // individual identities or render positions. A local impact wakes the touched group.
    simulation.clear();
    simulation.paintCircle(160, 90, 22, Material2D::Sand);
    const std::size_t clusteredSand = simulation.count(Material2D::Sand);
    for (int i = 0; i < 240; ++i) simulation.update(1.0f / 60.0f);
    const std::size_t groupedGrains = simulation.compositeGrainCount();
    if (simulation.clusterCount() == 0U || groupedGrains < 4U)
        return fail("settled sand forms composite clusters while retaining individual grains");
    if (simulation.batchCount() == 0U ||
        simulation.batchedGrainCount() != groupedGrains ||
        simulation.batchBondCount() == 0U ||
        simulation.activeDemGrainCount() >= clusteredSand)
        return fail("batch particles own a sparse internal contact network");
    if (simulation.count(Material2D::Sand) != clusteredSand)
        return fail("batch creation preserves every visible sand grain");

    const float conservedMass = simulation.totalGranularMass();
    const float conservedVolume = simulation.totalGranularVolume();
    const Vec2 momentumBeforeImpact = simulation.totalGranularMomentum();
    simulation.applyImpulseCircle({160.0f, 214.0f}, 28.0f, {5200.0f, -1800.0f});
    const Vec2 momentumAfterImpact = simulation.totalGranularMomentum();
    if (std::abs(simulation.totalGranularMass() - conservedMass) > 0.001f ||
        std::abs(simulation.totalGranularVolume() - conservedVolume) > 0.001f)
        return fail("batch wake conserves granular mass and volume");
    if (std::abs((momentumAfterImpact.x - momentumBeforeImpact.x) - 5200.0f) > 0.5f ||
        std::abs((momentumAfterImpact.y - momentumBeforeImpact.y) + 1800.0f) > 0.5f)
        return fail("batch wake and impulse transfer conserve linear momentum");
    if (simulation.compositeGrainCount() >= groupedGrains)
        return fail("localized impact wakes the touched composite cluster into DEM");
    if (simulation.count(Material2D::Sand) != clusteredSand)
        return fail("cluster wake and impact conserve sand grain count");
    for (int i = 0; i < 24; ++i) simulation.update(1.0f / 60.0f);
    if (simulation.count(Material2D::Sand) != clusteredSand)
        return fail("DEM continues to conserve grains after impact");

    // Soil is also granular and therefore must move; cohesion/friction are material properties.
    simulation.clear();
    simulation.paintCircle(72, 25, 13, Material2D::Soil);
    const std::size_t initialSoil = simulation.count(Material2D::Soil);
    if (initialSoil < 8U) return fail("soil brush creates particles");
    for (int i = 0; i < 150; ++i) simulation.update(1.0f / 60.0f);
    if (simulation.count(Material2D::Soil) != initialSoil)
        return fail("soil particles are conserved");
    if (!hasMaterialBelow(simulation, Material2D::Soil, 150))
        return fail("soil is dynamic granular material, not a fixed wall");

    // Water is a separate SPH fluid. Its particles must not be deleted by the solver.
    simulation.clear();
    simulation.paintCircle(160, 35, 22, Material2D::Water);
    const std::size_t initialWater = simulation.count(Material2D::Water);
    if (initialWater < 15U) return fail("water brush creates fluid particles");
    for (int i = 0; i < 100; ++i) simulation.update(1.0f / 60.0f);
    if (simulation.count(Material2D::Water) != initialWater)
        return fail("water particle volume is conserved");
    if (!hasMaterialBelow(simulation, Material2D::Water, 130))
        return fail("water falls and forms a pool");
    if (!std::isfinite(simulation.averageWaterDensity()) ||
        simulation.averageWaterDensity() < 0.55f ||
        simulation.averageWaterDensity() > 1.65f)
        return fail("PBF water density remains close to its rest density");

    // Painting water over grains must not silently replace the solid material.
    simulation.clear();
    simulation.paintCircle(145, 110, 18, Material2D::Sand);
    const std::size_t sandBeforeWater = simulation.count(Material2D::Sand);
    simulation.paintCircle(145, 110, 18, Material2D::Water);
    if (simulation.count(Material2D::Sand) != sandBeforeWater)
        return fail("water brush does not replace granular solids");

    // Fire is a heat/flame effect, not a material that overwrites sand.
    simulation.clear();
    simulation.paintCircle(145, 110, 20, Material2D::Sand);
    const std::size_t sandBeforeFire = simulation.count(Material2D::Sand);
    simulation.paintCircle(145, 110, 20, Material2D::Fire);
    if (simulation.count(Material2D::Sand) != sandBeforeFire)
        return fail("fire heats solid grains without replacing them");
    simulation.paintCircle(220, 80, 13, Material2D::Fire);
    if (simulation.count(Material2D::Fire) == 0U)
        return fail("fire tool creates independent flame particles in free air");

    // Replace applies only between granular solid presets (e.g. sand -> soil).
    simulation.clear();
    simulation.paintCircle(150, 115, 22, Material2D::Sand);
    const std::size_t sandBeforeReplace = simulation.count(Material2D::Sand);
    simulation.paintCircle(150, 115, 22, Material2D::Soil);
    if (simulation.count(Material2D::Soil) == 0U ||
        simulation.count(Material2D::Sand) >= sandBeforeReplace)
        return fail("solid brush Replace changes sand grains into soil grains");

    // Wind is a velocity field, not a material that occupies a cell.
    simulation.clear();
    simulation.applyWindLine(25, 90, 285, 90, 34, 1.5f);
    for (int i = 0; i < 4; ++i) simulation.update(1.0f / 60.0f);
    if (!std::isfinite(simulation.averageAirSpeed()) ||
        simulation.averageAirSpeed() <= 0.0f)
        return fail("wind strokes inject a finite air velocity field");

    // The eraser removes every material phase in the selected area.
    simulation.paintCircle(150, 115, 22, Material2D::Sand);
    simulation.paintCircle(150, 115, 22, Material2D::Water);
    simulation.paintCircle(150, 115, 22, Material2D::Fire);
    simulation.paintCircle(150, 115, 42, Material2D::Empty);
    if (simulation.count(Material2D::Sand) != 0U ||
        simulation.count(Material2D::Soil) != 0U ||
        simulation.count(Material2D::Water) != 0U ||
        simulation.count(Material2D::Fire) != 0U)
        return fail("eraser clears grains, fluid and flame effects");

    std::cout << "PASS: independent sand grains fall and settle\n"
              << "PASS: hierarchical batches own sparse internal bonds\n"
              << "PASS: batch wake conserves mass, volume and linear momentum\n"
              << "PASS: soil is dynamic granular material with separate properties\n"
              << "PASS: SPH water particles conserve volume and form a pool\n"
              << "PASS: water paint does not replace solid grains\n"
              << "PASS: fire heat/flames do not replace sand\n"
              << "PASS: Replace semantics apply only to granular solids\n"
              << "PASS: wind operates as an air velocity field\n"
              << "PASS: eraser clears all material phases\n";
    return 0;
}
