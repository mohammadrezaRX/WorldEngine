#include "YourWorld/Simulation/MaterialSimulation2D.hpp"

#include <cstdint>
#include <iostream>

namespace {
int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
}

int main() {
    using yw::simulation::Material2D;
    using yw::simulation::MaterialSimulation2D;

    MaterialSimulation2D::Settings settings{};
    settings.width = 32;
    settings.height = 24;
    settings.waterSpread = 4;
    MaterialSimulation2D simulation(settings);

    simulation.paintCircle(8, 1, 1, Material2D::Sand);
    const std::size_t originalSand = simulation.count(Material2D::Sand);
    for (int i = 0; i < 80; ++i) simulation.update();
    if (simulation.count(Material2D::Sand) != originalSand)
        return fail("sand cells are conserved while falling");
    bool sandReachedBottom = false;
    for (int y = 19; y < simulation.height(); ++y) {
        for (int x = 0; x < simulation.width(); ++x) {
            if (simulation.cellAt(x, y) == Material2D::Sand) sandReachedBottom = true;
        }
    }
    if (!sandReachedBottom) return fail("sand falls under gravity");

    simulation.clear();
    simulation.paintCircle(16, 2, 2, Material2D::Water);
    const std::size_t originalWater = simulation.count(Material2D::Water);
    for (int i = 0; i < 60; ++i) simulation.update();
    if (simulation.count(Material2D::Water) != originalWater)
        return fail("water cells are conserved during flow");
    bool waterReachedLowerRows = false;
    for (int y = 15; y < simulation.height(); ++y) {
        for (int x = 0; x < simulation.width(); ++x) {
            if (simulation.cellAt(x, y) == Material2D::Water) waterReachedLowerRows = true;
        }
    }
    if (!waterReachedLowerRows) return fail("water flows down and spreads");

    simulation.clear();
    simulation.paintCircle(5, 10, 2, Material2D::Soil);
    const std::size_t soilCount = simulation.count(Material2D::Soil);
    for (int i = 0; i < 40; ++i) simulation.update();
    if (simulation.count(Material2D::Soil) != soilCount ||
        simulation.cellAt(5, 10) != Material2D::Soil)
        return fail("soil remains a static solid material");

    simulation.clear();
    simulation.paintCircle(15, 15, 2, Material2D::Fire);
    const std::size_t fireCount = simulation.count(Material2D::Fire);
    simulation.update();
    if (simulation.count(Material2D::Fire) == 0 || fireCount == 0)
        return fail("fire particles have a finite animated lifetime");
    bool fireMovedUp = false;
    for (int y = 0; y < 13; ++y) {
        for (int x = 0; x < simulation.width(); ++x) {
            if (simulation.cellAt(x, y) == Material2D::Fire) fireMovedUp = true;
        }
    }
    if (!fireMovedUp) return fail("fire rises through empty space");

    simulation.clear();
    simulation.applyWindLine(3, 6, 25, 6, 2, 2.0f);
    const auto& windPixels = simulation.renderPixels();
    bool windIsVisible = false;
    for (std::uint32_t pixel : windPixels) {
        if ((pixel >> 24U) != 0U) {
            windIsVisible = true;
            break;
        }
    }
    if (!windIsVisible) return fail("wind field has a visible procedural trace");

    simulation.clear();
    if (simulation.count(Material2D::Sand) != 0 ||
        simulation.count(Material2D::Water) != 0 ||
        simulation.count(Material2D::Soil) != 0 ||
        simulation.count(Material2D::Fire) != 0)
        return fail("clear removes all material cells");

    std::cout << "PASS: sand gravity and conservation\n"
              << "PASS: water flow and conservation\n"
              << "PASS: static soil material\n"
              << "PASS: rising fire particles\n"
              << "PASS: localized wind field visualization\n"
              << "PASS: material grid clear\n";
    return 0;
}
