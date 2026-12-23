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

// Hybrid particle/field simulation. Fire and wind are effects, not replacement cell materials.
class MaterialSimulation2D final {
public:
    struct Settings final {
        int width = 1280;
        int height = 720;
        int maxGranularParticles = 12000;
        int maxWaterParticles = 14000;
        int maxFlameParticles = 5000;
        int solverSubSteps = 4;
        float pixelsPerMeter = 100.0f;
    };

    MaterialSimulation2D();
    explicit MaterialSimulation2D(const Settings& settings);

    void clear() noexcept;
    void update(float deltaSeconds = 1.0f / 60.0f) noexcept;

    // Sand/soil painting replaces only existing granular grains. Water adds fluid particles.
    // Fire injects heat/flames and never deletes or replaces solid particles.
    void paintCircle(int centerX, int centerY, int radius, Material2D material) noexcept;
    void applyWindLine(int fromX, int fromY, int toX, int toY,
        int radius, float strength = 1.0f) noexcept;

    [[nodiscard]] Material2D cellAt(int x, int y) const noexcept;
    [[nodiscard]] std::size_t count(Material2D material) const noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] std::uint64_t tickCount() const noexcept;
    [[nodiscard]] float averageWaterDensity() const noexcept;
    [[nodiscard]] float averageAirSpeed() const noexcept;

    // Full-resolution RGBA32 buffer for one texture upload per frame.
    [[nodiscard]] const std::vector<std::uint32_t>& renderPixels() noexcept;

private:
    struct GranularParticle final {
        Vec2 position{};
        Vec2 velocity{};
        Vec2 acceleration{};
        float radius = 2.5f;
        float mass = 1.0f;
        float density = 2650.0f;
        float staticFriction = 0.62f;
        float dynamicFriction = 0.48f;
        float rollingResistance = 0.025f;
        float cohesion = 0.0f;
        float temperature = 293.15f;
        float moisture = 0.0f;
        float angle = 0.0f;
        float angularVelocity = 0.0f;
        std::uint32_t seed = 1;
        Material2D material = Material2D::Sand;
    };

    struct WaterParticle final {
        Vec2 position{};
        Vec2 previousPosition{};
        Vec2 velocity{};
        Vec2 force{};
        float density = 0.0f;
        float pressure = 0.0f;
        float lambda = 0.0f;
        float radius = 2.15f;
        float mass = 1.0f;
        std::uint32_t seed = 1;
    };

    struct FlameParticle final {
        Vec2 position{};
        Vec2 velocity{};
        float age = 0.0f;
        float lifetime = 0.7f;
        float intensity = 1.0f;
        float radius = 4.0f;
        std::uint32_t seed = 1;
    };

    struct AirCell final {
        Vec2 velocity{};
        Vec2 previousVelocity{};
        float temperature = 293.15f;
        float previousTemperature = 293.15f;
        float pressure = 0.0f;
    };

    struct Grid final {
        int width = 0;
        int height = 0;
        float cellSize = 12.0f;
        std::vector<int> heads;
        std::vector<int> next;
    };

    [[nodiscard]] std::uint32_t randomNext() noexcept;
    [[nodiscard]] float randomUnit() noexcept;
    [[nodiscard]] float randomRange(float minimum, float maximum) noexcept;
    [[nodiscard]] std::size_t airIndex(int x, int y) const noexcept;
    [[nodiscard]] bool inside(float x, float y, float margin = 0.0f) const noexcept;
    [[nodiscard]] Vec2 sampleAirVelocity(Vec2 position) const noexcept;
    [[nodiscard]] float sampleAirTemperature(Vec2 position) const noexcept;

    void rebuildGranularHash() noexcept;
    void rebuildWaterHash() noexcept;
    void updateGranular(float dt) noexcept;
    void updateWater(float dt) noexcept;
    void coupleWaterAndGranular(float dt) noexcept;
    void updateAir(float dt) noexcept;
    void updateThermal(float dt) noexcept;
    void updateFlames(float dt) noexcept;

    void paintGranular(Vec2 center, int radius, Material2D material) noexcept;
    void paintWater(Vec2 center, int radius) noexcept;
    void paintFire(Vec2 center, int radius) noexcept;
    void eraseArea(Vec2 center, int radius) noexcept;
    void removeGranularAt(std::size_t index) noexcept;
    [[nodiscard]] bool overlapsGranular(Vec2 position, float radius) const noexcept;
    [[nodiscard]] bool overlapsWater(Vec2 position, float radius) const noexcept;

    void renderGranular(std::vector<std::uint32_t>& pixels) const noexcept;
    void renderWater(std::vector<std::uint32_t>& pixels) const noexcept;
    void renderFlames(std::vector<std::uint32_t>& pixels) const noexcept;
    void renderAir(std::vector<std::uint32_t>& pixels) const noexcept;
    void rebuildRenderPixels() noexcept;
    void blendPixel(std::vector<std::uint32_t>& pixels,
        int x, int y, std::uint32_t rgba) const noexcept;
    void drawSoftDisc(std::vector<std::uint32_t>& pixels, Vec2 center,
        float radius, std::uint32_t rgba, float edgeSoftness = 0.7f) const noexcept;

    Settings settings_{};
    std::vector<GranularParticle> granular_;
    std::vector<WaterParticle> water_;
    std::vector<FlameParticle> flames_;
    std::vector<AirCell> air_;
    std::vector<std::uint32_t> pixels_;

    Grid granularGrid_{};
    Grid waterGrid_{};

    std::uint32_t randomState_ = 0xA341316Cu;
    std::uint64_t ticks_ = 0;
    float accumulator_ = 0.0f;
    float waterDensityAverage_ = 0.0f;
    float airSpeedAverage_ = 0.0f;
    bool renderDirty_ = true;
};

} // namespace yw::simulation
