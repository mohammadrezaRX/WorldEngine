#pragma once

#include "YourWorld/Math/Vec2.hpp"

#include <array>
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

// Granular grains stay individually addressable/renderable. Stable groups may be
// advanced by a composite proxy; disturbed groups return to per-grain DEM.
class MaterialSimulation2D final {
public:
    struct Settings final {
        int width = 1280;
        int height = 720;
        int maxGranularParticles = 12000;
        int maxWaterParticles = 14000;
        int maxFlameParticles = 5000;
        int solverSubSteps = 2;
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

    // A point/radial impulse wakes intersected granular batches, then acts on member grains.
    // The impulse is momentum (mass * velocity), in the simulation's pixel-space units.
    void applyImpulseCircle(Vec2 center, float radius, Vec2 impulse) noexcept;

    [[nodiscard]] Material2D cellAt(int x, int y) const noexcept;
    [[nodiscard]] std::size_t count(Material2D material) const noexcept;
    [[nodiscard]] std::size_t batchCount() const noexcept;
    [[nodiscard]] std::size_t batchedGrainCount() const noexcept;
    [[nodiscard]] std::size_t activeDemGrainCount() const noexcept;
    [[nodiscard]] std::size_t batchBondCount() const noexcept;
    [[nodiscard]] float totalGranularMass() const noexcept;
    [[nodiscard]] float totalGranularVolume() const noexcept;
    [[nodiscard]] Vec2 totalGranularMomentum() const noexcept;
    [[nodiscard]] std::size_t clusterCount() const noexcept;
    [[nodiscard]] std::size_t compositeGrainCount() const noexcept;
    [[nodiscard]] std::size_t stableCandidateCount() const noexcept;
    [[nodiscard]] std::size_t sleepingGrainCount() const noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] std::uint64_t tickCount() const noexcept;
    [[nodiscard]] float averageWaterDensity() const noexcept;
    [[nodiscard]] float averageAirSpeed() const noexcept;
    [[nodiscard]] float lastAirMilliseconds() const noexcept;
    [[nodiscard]] float lastWaterMilliseconds() const noexcept;
    [[nodiscard]] float lastGranularMilliseconds() const noexcept;
    [[nodiscard]] float lastCouplingMilliseconds() const noexcept;
    [[nodiscard]] float lastRenderMilliseconds() const noexcept;

    // Full-resolution RGBA32 buffer for one texture upload per frame.
    [[nodiscard]] const std::vector<std::uint32_t>& renderPixels() noexcept;

private:
    static constexpr std::uint32_t kNoBatch = 0U;
    static constexpr std::size_t kMinBatchGrains = 2U;
    static constexpr std::size_t kMaxBatchGrains = 96U;

    struct GranularBatchBond final {
        std::uint16_t first = 0;
        std::uint16_t second = 0;
        float restLength = 0.0f;
        float stiffness = 640.0f;
        float damping = 32.0f;
        float yieldStrain = 0.08f;
        float breakStrain = 0.23f;
        float damage = 0.0f;
        bool active = true;
    };

    struct GranularParticle final {
        Vec2 position{};
        Vec2 velocity{};
        Vec2 acceleration{};
        Vec2 batchLocalPosition{};
        Vec2 batchLocalVelocity{};
        std::array<Vec2, 9> shapeLocal{};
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
        float batchLocalAngle = 0.0f;
        float batchLocalAngularVelocity = 0.0f;
        float stableTime = 0.0f;
        bool sleeping = false;
        bool supported = false;
        std::uint32_t batchId = kNoBatch;
        std::uint32_t seed = 1;
        Material2D material = Material2D::Sand;
    };

    // One batch is a coarse physical particle with a sparse internal contact/bond
    // network. Its member records preserve visual microstructure without running a
    // full all-pairs DEM solve inside the batch.
    struct GranularBatch final {
        std::vector<std::uint32_t> members;
        std::vector<GranularBatchBond> bonds;
        Vec2 center{};
        Vec2 velocity{};
        Vec2 momentum{};
        float angle = 0.0f;
        float angularVelocity = 0.0f;
        float mass = 0.0f;
        float volume = 0.0f;
        float density = 0.0f;
        float inertia = 0.0f;
        float pressure = 0.0f;
        float shearStress = 0.0f;
        float damage = 0.0f;
        float brokenBondRatio = 0.0f;
        float staticFriction = 0.0f;
        float dynamicFriction = 0.0f;
        float minLocalX = 0.0f;
        float maxLocalX = 0.0f;
        float minLocalY = 0.0f;
        float maxLocalY = 0.0f;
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

    struct VisualEffectParticle final {
        Vec2 position{};
        Vec2 velocity{};
        float age = 0.0f;
        float lifetime = 1.8f;
        float radius = 5.0f;
        float opacity = 0.45f;
        std::uint32_t seed = 1;
        bool smoke = false;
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
    void insertGranularHash(std::size_t index) noexcept;
    void insertWaterHash(std::size_t index) noexcept;
    void buildStableBatches() noexcept;
    void updateBatches(float dt) noexcept;
    void wakeBatch(std::uint32_t batchId) noexcept;
    void wakeSleepingGrainsTouchingActiveParticles() noexcept;
    void wakeBatchesTouchingActiveParticles() noexcept;
    void invalidateBatches() noexcept;
    void updateGranular(float dt) noexcept;
    void updateWater(float dt) noexcept;
    void coupleWaterAndGranular(float dt) noexcept;
    void updateAir(float dt) noexcept;
    void updateThermal(float dt) noexcept;
    void updateFlames(float dt) noexcept;
    void spawnVisualEffect(Vec2 position, Vec2 velocity, bool smoke, int count) noexcept;
    void updateVisualEffects(float dt) noexcept;
    void renderVisualEffects(std::vector<std::uint32_t>& pixels) const noexcept;

    void paintGranular(Vec2 center, int radius, Material2D material) noexcept;
    void paintWater(Vec2 center, int radius) noexcept;
    void paintFire(Vec2 center, int radius) noexcept;
    void eraseArea(Vec2 center, int radius) noexcept;
    void removeGranularAt(std::size_t index) noexcept;
    [[nodiscard]] bool overlapsGranular(Vec2 position, float radius) const noexcept;
    [[nodiscard]] bool overlapsWater(Vec2 position, float radius) const noexcept;

    void renderGranular(std::vector<std::uint32_t>& pixels) const noexcept;
    void drawIrregularGrain(std::vector<std::uint32_t>& pixels,
        const GranularParticle& particle) const noexcept;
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
    std::vector<GranularBatch> batches_;
    std::vector<std::uint8_t> batchVisited_;
    std::vector<std::uint32_t> batchQueue_;
    std::vector<std::uint32_t> batchWakeQueue_;
    std::vector<WaterParticle> water_;
    std::vector<FlameParticle> flames_;
    std::vector<VisualEffectParticle> visualEffects_;
    std::vector<AirCell> air_;
    std::vector<Vec2> waterCorrections_;
    std::vector<std::uint32_t> pixels_;

    Grid granularGrid_{};
    Grid waterGrid_{};

    std::uint32_t randomState_ = 0xA341316Cu;
    std::uint64_t ticks_ = 0;
    float accumulator_ = 0.0f;
    float waterDensityAverage_ = 0.0f;
    float airSpeedAverage_ = 0.0f;
    float lastAirMilliseconds_ = 0.0f;
    float lastWaterMilliseconds_ = 0.0f;
    float lastGranularMilliseconds_ = 0.0f;
    float lastCouplingMilliseconds_ = 0.0f;
    float lastRenderMilliseconds_ = 0.0f;
    bool renderDirty_ = true;
};

} // namespace yw::simulation
