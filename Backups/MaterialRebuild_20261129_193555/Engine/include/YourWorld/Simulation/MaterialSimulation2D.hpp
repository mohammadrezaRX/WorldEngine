#pragma once

#include "YourWorld/Math/Vec2.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace yw::simulation {

enum class Material2D : std::uint8_t {
    Empty,
    Sand,
    Water,
    Soil,
    Fire
};

class MaterialSimulation2D final {
public:
    struct Settings final {
        int width = 320;
        int height = 180;
        int waterSpread = 5;
    };

    MaterialSimulation2D();
    explicit MaterialSimulation2D(const Settings& settings);

    void clear() noexcept;
    void update(float deltaSeconds = 1.0f / 60.0f) noexcept;

    void paintCircle(int centerX, int centerY, int radius, Material2D material) noexcept;
    void applyWindLine(int fromX, int fromY, int toX, int toY,
        int radius, float strength = 1.0f) noexcept;

    [[nodiscard]] Material2D cellAt(int x, int y) const noexcept;
    [[nodiscard]] std::size_t count(Material2D material) const noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] std::uint64_t tickCount() const noexcept;

    // RGBA32 pixels; empty cells are transparent so the renderer background remains visible.
    [[nodiscard]] const std::vector<std::uint32_t>& renderPixels() noexcept;

private:
    struct Cell final {
        Material2D material = Material2D::Empty;
        std::uint8_t life = 0;
        std::uint8_t variation = 0;
    };

    [[nodiscard]] std::size_t indexOf(int x, int y) const noexcept;
    [[nodiscard]] bool inside(int x, int y) const noexcept;
    [[nodiscard]] std::uint32_t randomNext() noexcept;
    [[nodiscard]] int randomRange(int minimum, int maximum) noexcept;
    void moveCell(int fromX, int fromY, int toX, int toY) noexcept;
    void updateSand(int x, int y) noexcept;
    void updateWater(int x, int y) noexcept;
    void updateFire(int x, int y) noexcept;
    void decayWind() noexcept;
    void rebuildRenderPixels() noexcept;

    Settings settings_{};
    std::vector<Cell> cells_;
    std::vector<std::uint8_t> updated_;
    std::vector<std::int8_t> windX_;
    std::vector<std::int8_t> windY_;
    std::vector<std::uint32_t> pixels_;
    std::uint32_t randomState_ = 0xA341316Cu;
    std::uint64_t ticks_ = 0;
    float accumulator_ = 0.0f;
    bool renderDirty_ = true;
    int scanDirection_ = 1;
};

} // namespace yw::simulation
