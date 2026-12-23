#include "YourWorld/Simulation/MaterialSimulation2D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace yw::simulation {
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 980.0f;       // pixels / second^2
constexpr float kAmbientTemperature = 293.15f;
constexpr float kAirCellSize = 16.0f;
constexpr float kGranularCellSize = 12.0f;
constexpr float kWaterSmoothingLength = 12.0f;
constexpr float kWaterSpacing = 4.7f;
constexpr float kWaterRestDensity = 1.0f; // normalized mass per simulated 2D area
constexpr float kWaterPressureStiffness = 12000.0f;
constexpr float kWaterViscosity = 0.16f;

[[nodiscard]] std::uint32_t rgba(
    std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a = 255) noexcept {
    return static_cast<std::uint32_t>(r) |
        (static_cast<std::uint32_t>(g) << 8U) |
        (static_cast<std::uint32_t>(b) << 16U) |
        (static_cast<std::uint32_t>(a) << 24U);
}
[[nodiscard]] std::uint8_t byte(float value) noexcept {
    return static_cast<std::uint8_t>(std::clamp(value, 0.0f, 255.0f));
}
[[nodiscard]] float clampLength(float value, float maximum) noexcept {
    return std::clamp(value, -maximum, maximum);
}
} // namespace

MaterialSimulation2D::MaterialSimulation2D()
    : MaterialSimulation2D(Settings{}) {
}

MaterialSimulation2D::MaterialSimulation2D(const Settings& settings)
    : settings_(settings) {
    settings_.width = std::clamp(settings_.width, 320, 1920);
    settings_.height = std::clamp(settings_.height, 240, 1080);
    settings_.maxGranularParticles = std::clamp(settings_.maxGranularParticles, 100, 30000);
    settings_.maxWaterParticles = std::clamp(settings_.maxWaterParticles, 100, 30000);
    settings_.maxFlameParticles = std::clamp(settings_.maxFlameParticles, 100, 10000);
    settings_.solverSubSteps = std::clamp(settings_.solverSubSteps, 2, 8);
    settings_.pixelsPerMeter = std::clamp(settings_.pixelsPerMeter, 20.0f, 500.0f);

    granularGrid_.cellSize = kGranularCellSize;
    granularGrid_.width = (settings_.width + 11) / 12;
    granularGrid_.height = (settings_.height + 11) / 12;
    granularGrid_.heads.resize(static_cast<std::size_t>(
        granularGrid_.width * granularGrid_.height), -1);

    waterGrid_.cellSize = kWaterSmoothingLength;
    waterGrid_.width = (settings_.width + 11) / 12;
    waterGrid_.height = (settings_.height + 11) / 12;
    waterGrid_.heads.resize(static_cast<std::size_t>(
        waterGrid_.width * waterGrid_.height), -1);

    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    air_.resize(static_cast<std::size_t>(airWidth * airHeight));
    pixels_.resize(static_cast<std::size_t>(settings_.width) *
        static_cast<std::size_t>(settings_.height));
    rebuildRenderPixels();
}

void MaterialSimulation2D::clear() noexcept {
    granular_.clear();
    water_.clear();
    flames_.clear();
    for (AirCell& cell : air_) {
        cell = AirCell{};
        cell.temperature = kAmbientTemperature;
        cell.previousTemperature = kAmbientTemperature;
    }
    ticks_ = 0;
    accumulator_ = 0.0f;
    waterDensityAverage_ = 0.0f;
    airSpeedAverage_ = 0.0f;
    renderDirty_ = true;
}

std::uint32_t MaterialSimulation2D::randomNext() noexcept {
    randomState_ ^= randomState_ << 13U;
    randomState_ ^= randomState_ >> 17U;
    randomState_ ^= randomState_ << 5U;
    return randomState_;
}

float MaterialSimulation2D::randomUnit() noexcept {
    return static_cast<float>(randomNext() & 0x00FFFFFFU) / 16777215.0f;
}

float MaterialSimulation2D::randomRange(float minimum, float maximum) noexcept {
    return minimum + (maximum - minimum) * randomUnit();
}

std::size_t MaterialSimulation2D::airIndex(int x, int y) const noexcept {
    const int gridWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(gridWidth) +
        static_cast<std::size_t>(x);
}

bool MaterialSimulation2D::inside(float x, float y, float margin) const noexcept {
    return x >= margin && y >= margin &&
        x < static_cast<float>(settings_.width) - margin &&
        y < static_cast<float>(settings_.height) - margin;
}

Vec2 MaterialSimulation2D::sampleAirVelocity(Vec2 position) const noexcept {
    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    const float gridX = std::clamp(position.x / kAirCellSize - 0.5f,
        0.0f, static_cast<float>(airWidth) - 1.0f);
    const float gridY = std::clamp(position.y / kAirCellSize - 0.5f,
        0.0f, static_cast<float>(airHeight) - 1.0f);
    const int x0 = static_cast<int>(gridX);
    const int y0 = static_cast<int>(gridY);
    const int x1 = std::min(x0 + 1, airWidth - 1);
    const int y1 = std::min(y0 + 1, airHeight - 1);
    const float tx = gridX - static_cast<float>(x0);
    const float ty = gridY - static_cast<float>(y0);
    const Vec2 a = air_[airIndex(x0, y0)].velocity * (1.0f - tx) +
        air_[airIndex(x1, y0)].velocity * tx;
    const Vec2 b = air_[airIndex(x0, y1)].velocity * (1.0f - tx) +
        air_[airIndex(x1, y1)].velocity * tx;
    return a * (1.0f - ty) + b * ty;
}

float MaterialSimulation2D::sampleAirTemperature(Vec2 position) const noexcept {
    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    const int x = std::clamp(static_cast<int>(position.x / kAirCellSize),
        0, airWidth - 1);
    const int y = std::clamp(static_cast<int>(position.y / kAirCellSize),
        0, airHeight - 1);
    return air_[airIndex(x, y)].temperature;
}

bool MaterialSimulation2D::overlapsGranular(Vec2 position, float radius) const noexcept {
    const float radiusSquared = radius * radius;
    for (const GranularParticle& particle : granular_) {
        const Vec2 delta = particle.position - position;
        const float limit = radius + particle.radius;
        if (delta.lengthSquared() < std::max(radiusSquared, limit * limit * 0.80f)) {
            return true;
        }
    }
    return false;
}

bool MaterialSimulation2D::overlapsWater(Vec2 position, float radius) const noexcept {
    const float radiusSquared = radius * radius;
    for (const WaterParticle& particle : water_) {
        const Vec2 delta = particle.position - position;
        const float limit = radius + particle.radius;
        if (delta.lengthSquared() < std::max(radiusSquared, limit * limit * 0.70f)) {
            return true;
        }
    }
    return false;
}

void MaterialSimulation2D::removeGranularAt(std::size_t index) noexcept {
    if (index >= granular_.size()) return;
    if (index + 1U != granular_.size()) {
        granular_[index] = granular_.back();
    }
    granular_.pop_back();
}

void MaterialSimulation2D::paintGranular(
    Vec2 center, int radius, Material2D material) noexcept {
    const float radiusF = static_cast<float>(std::clamp(radius, 2, 100));
    const float radiusSquared = radiusF * radiusF;

    // Explicit solid-material painting has Replace semantics only between granular solids.
    for (std::size_t i = 0; i < granular_.size();) {
        const GranularParticle& particle = granular_[i];
        const Vec2 delta = particle.position - center;
        if (delta.lengthSquared() <= radiusSquared &&
            particle.material != material) {
            removeGranularAt(i);
        }
        else {
            ++i;
        }
    }

    const float spacing = material == Material2D::Sand ? 3.8f : 5.4f;
    const int left = std::max(8, static_cast<int>(center.x - radiusF));
    const int right = std::min(settings_.width - 8, static_cast<int>(center.x + radiusF));
    const int top = std::max(8, static_cast<int>(center.y - radiusF));
    const int bottom = std::min(settings_.height - 18, static_cast<int>(center.y + radiusF));

    for (float y = static_cast<float>(top); y <= static_cast<float>(bottom);
         y += spacing) {
        for (float x = static_cast<float>(left); x <= static_cast<float>(right);
             x += spacing) {
            const Vec2 position{x + randomRange(-0.55f, 0.55f),
                y + randomRange(-0.55f, 0.55f)};
            const Vec2 offset = position - center;
            if (offset.lengthSquared() > radiusSquared) continue;
            if (overlapsGranular(position, material == Material2D::Sand ? 1.7f : 2.7f)) continue;
            if (granular_.size() >= static_cast<std::size_t>(
                settings_.maxGranularParticles)) return;

            GranularParticle particle{};
            particle.position = position;
            particle.material = material;
            particle.seed = randomNext();
            particle.angle = randomRange(-0.2f, 0.2f);

            if (material == Material2D::Sand) {
                // A clean, homogeneous sand preset. Per-grain overrides can be added later.
                particle.radius = 1.7f;
                particle.density = 2650.0f;
                particle.mass = (particle.density / 1000.0f) *
                    kPi * particle.radius * particle.radius;
                particle.staticFriction = 0.66f;
                particle.dynamicFriction = 0.48f;
                particle.rollingResistance = 0.022f;
                particle.cohesion = 0.0f;
            }
            else {
                // Soil remains particulate, but cohesive and more resistant to shear.
                particle.radius = 2.7f;
                particle.density = 1550.0f;
                particle.mass = (particle.density / 1000.0f) *
                    kPi * particle.radius * particle.radius;
                particle.staticFriction = 0.84f;
                particle.dynamicFriction = 0.69f;
                particle.rollingResistance = 0.075f;
                particle.cohesion = 52.0f;
            }
            granular_.push_back(particle);
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::paintWater(Vec2 center, int radius) noexcept {
    const float radiusF = static_cast<float>(std::clamp(radius, 2, 100));
    const float radiusSquared = radiusF * radiusF;
    const int left = std::max(8, static_cast<int>(center.x - radiusF));
    const int right = std::min(settings_.width - 8, static_cast<int>(center.x + radiusF));
    const int top = std::max(8, static_cast<int>(center.y - radiusF));
    const int bottom = std::min(settings_.height - 18, static_cast<int>(center.y + radiusF));

    for (float y = static_cast<float>(top); y <= static_cast<float>(bottom);
         y += kWaterSpacing) {
        for (float x = static_cast<float>(left); x <= static_cast<float>(right);
             x += kWaterSpacing) {
            const Vec2 position{x + randomRange(-0.25f, 0.25f),
                y + randomRange(-0.25f, 0.25f)};
            if ((position - center).lengthSquared() > radiusSquared) continue;
            // Water is injected into free space. It never deletes or replaces sand/soil.
            if (overlapsGranular(position, 2.0f) || overlapsWater(position, 3.1f)) continue;
            if (water_.size() >= static_cast<std::size_t>(settings_.maxWaterParticles)) return;
            WaterParticle particle{};
            particle.position = position;
            particle.mass = kWaterSpacing * kWaterSpacing;
            particle.radius = 2.2f;
            particle.seed = randomNext();
            water_.push_back(particle);
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::paintFire(Vec2 center, int radius) noexcept {
    const float radiusF = static_cast<float>(std::clamp(radius, 2, 100));
    const float radiusSquared = radiusF * radiusF;

    // Fire is an energy source. It heats the air field and creates flame sprites in free air.
    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    const int left = std::max(0, static_cast<int>((center.x - radiusF) / kAirCellSize));
    const int right = std::min(airWidth - 1,
        static_cast<int>((center.x + radiusF) / kAirCellSize));
    const int top = std::max(0, static_cast<int>((center.y - radiusF) / kAirCellSize));
    const int bottom = std::min(airHeight - 1,
        static_cast<int>((center.y + radiusF) / kAirCellSize));
    for (int gy = top; gy <= bottom; ++gy) {
        for (int gx = left; gx <= right; ++gx) {
            const Vec2 cellCenter{
                (static_cast<float>(gx) + 0.5f) * kAirCellSize,
                (static_cast<float>(gy) + 0.5f) * kAirCellSize};
            if ((cellCenter - center).lengthSquared() <= radiusSquared) {
                AirCell& cell = air_[airIndex(gx, gy)];
                cell.temperature = std::max(cell.temperature, 1200.0f);
            }
        }
    }

    for (float y = center.y - radiusF; y <= center.y + radiusF; y += 6.0f) {
        for (float x = center.x - radiusF; x <= center.x + radiusF; x += 6.0f) {
            const Vec2 position{x, y};
            if ((position - center).lengthSquared() > radiusSquared) continue;
            if (overlapsGranular(position, 2.0f) || overlapsWater(position, 2.0f)) continue;
            if (flames_.size() >= static_cast<std::size_t>(settings_.maxFlameParticles)) return;
            FlameParticle flame{};
            flame.position = position;
            flame.velocity = {randomRange(-12.0f, 12.0f), randomRange(-80.0f, -35.0f)};
            flame.age = randomRange(0.0f, 0.08f);
            flame.lifetime = randomRange(4.0f, 5.0f);
            flame.intensity = randomRange(0.75f, 1.0f);
            flame.radius = randomRange(3.0f, 6.0f);
            flame.seed = randomNext();
            flames_.push_back(flame);
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::eraseArea(Vec2 center, int radius) noexcept {
    const float radiusSquared = static_cast<float>(radius * radius);
    granular_.erase(std::remove_if(granular_.begin(), granular_.end(),
        [&](const GranularParticle& particle) {
            return (particle.position - center).lengthSquared() <= radiusSquared;
        }), granular_.end());
    water_.erase(std::remove_if(water_.begin(), water_.end(),
        [&](const WaterParticle& particle) {
            return (particle.position - center).lengthSquared() <= radiusSquared;
        }), water_.end());
    flames_.erase(std::remove_if(flames_.begin(), flames_.end(),
        [&](const FlameParticle& flame) {
            return (flame.position - center).lengthSquared() <= radiusSquared;
        }), flames_.end());

    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    const int left = std::max(0, static_cast<int>((center.x - radius) / kAirCellSize));
    const int right = std::min(airWidth - 1,
        static_cast<int>((center.x + radius) / kAirCellSize));
    const int top = std::max(0, static_cast<int>((center.y - radius) / kAirCellSize));
    const int bottom = std::min(airHeight - 1,
        static_cast<int>((center.y + radius) / kAirCellSize));
    for (int y = top; y <= bottom; ++y) {
        for (int x = left; x <= right; ++x) {
            AirCell& cell = air_[airIndex(x, y)];
            cell.temperature = kAmbientTemperature;
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::paintCircle(
    int centerX, int centerY, int radius, Material2D material) noexcept {
    const Vec2 center{static_cast<float>(centerX), static_cast<float>(centerY)};
    radius = std::clamp(radius, 2, 100);
    switch (material) {
    case Material2D::Sand:
    case Material2D::Soil:
        paintGranular(center, radius, material);
        break;
    case Material2D::Water:
        paintWater(center, radius);
        break;
    case Material2D::Fire:
        paintFire(center, radius);
        break;
    case Material2D::Empty:
    default:
        eraseArea(center, radius);
        break;
    }
}

void MaterialSimulation2D::applyWindLine(
    int fromX, int fromY, int toX, int toY, int radius, float strength) noexcept {
    if (!std::isfinite(strength)) return;
    radius = std::clamp(radius, 4, 100);
    const float dx = static_cast<float>(toX - fromX);
    const float dy = static_cast<float>(toY - fromY);
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 0.5f) return;

    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));
    const Vec2 direction{dx / length, dy / length};
    const Vec2 impulse = direction * (std::clamp(strength, 0.1f, 3.0f) * 170.0f);
    const int segments = std::max(1, static_cast<int>(std::ceil(length / 8.0f)));
    for (int segment = 0; segment <= segments; ++segment) {
        const float t = static_cast<float>(segment) / static_cast<float>(segments);
        const Vec2 position{
            static_cast<float>(fromX) + dx * t,
            static_cast<float>(fromY) + dy * t};
        const int left = std::max(0, static_cast<int>((position.x - radius) / kAirCellSize));
        const int right = std::min(airWidth - 1,
            static_cast<int>((position.x + radius) / kAirCellSize));
        const int top = std::max(0, static_cast<int>((position.y - radius) / kAirCellSize));
        const int bottom = std::min(airHeight - 1,
            static_cast<int>((position.y + radius) / kAirCellSize));

        for (int gy = top; gy <= bottom; ++gy) {
            for (int gx = left; gx <= right; ++gx) {
                const Vec2 cellCenter{
                    (static_cast<float>(gx) + 0.5f) * kAirCellSize,
                    (static_cast<float>(gy) + 0.5f) * kAirCellSize};
                const float distanceSquared = (cellCenter - position).lengthSquared();
                if (distanceSquared > static_cast<float>(radius * radius)) continue;
                const float falloff = 1.0f - std::sqrt(distanceSquared) /
                    static_cast<float>(radius);
                air_[airIndex(gx, gy)].velocity += impulse * (falloff * 0.65f);
            }
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::rebuildGranularHash() noexcept {
    std::fill(granularGrid_.heads.begin(), granularGrid_.heads.end(), -1);
    granularGrid_.next.resize(granular_.size(), -1);
    for (std::size_t i = 0; i < granular_.size(); ++i) {
        const int x = std::clamp(static_cast<int>(
            granular_[i].position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
        const int y = std::clamp(static_cast<int>(
            granular_[i].position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);
        const std::size_t cell = static_cast<std::size_t>(
            y * granularGrid_.width + x);
        granularGrid_.next[i] = granularGrid_.heads[cell];
        granularGrid_.heads[cell] = static_cast<int>(i);
    }
}

void MaterialSimulation2D::rebuildWaterHash() noexcept {
    std::fill(waterGrid_.heads.begin(), waterGrid_.heads.end(), -1);
    waterGrid_.next.resize(water_.size(), -1);
    for (std::size_t i = 0; i < water_.size(); ++i) {
        const int x = std::clamp(static_cast<int>(
            water_[i].position.x / waterGrid_.cellSize), 0, waterGrid_.width - 1);
        const int y = std::clamp(static_cast<int>(
            water_[i].position.y / waterGrid_.cellSize), 0, waterGrid_.height - 1);
        const std::size_t cell = static_cast<std::size_t>(y * waterGrid_.width + x);
        waterGrid_.next[i] = waterGrid_.heads[cell];
        waterGrid_.heads[cell] = static_cast<int>(i);
    }
}

void MaterialSimulation2D::updateWater(float dt) noexcept {
    if (water_.empty()) {
        waterDensityAverage_ = 0.0f;
        return;
    }

    constexpr float h = kWaterSmoothingLength;
    constexpr float h2 = h * h;
    constexpr float rho0 = kWaterRestDensity;
    const float poly6 = 4.0f / (kPi * h2 * h2 * h2 * h2);
    const float gradientFactor = -24.0f / (kPi * h2 * h2 * h2 * h2);

    // Predict positions using gravity and air drag before enforcing incompressibility.
    for (WaterParticle& particle : water_) {
        particle.previousPosition = particle.position;
        const Vec2 airVelocity = sampleAirVelocity(particle.position);
        particle.velocity += Vec2{0.0f, kGravity} * dt;
        particle.velocity += (airVelocity - particle.velocity) *
            std::clamp(dt * 0.16f, 0.0f, 0.04f);
        particle.position += particle.velocity * dt;

        const float left = particle.radius + 6.0f;
        const float right = static_cast<float>(settings_.width) - particle.radius - 6.0f;
        const float floor = static_cast<float>(settings_.height) - particle.radius - 12.0f;
        const float ceiling = particle.radius + 6.0f;
        particle.position.x = std::clamp(particle.position.x, left, right);
        particle.position.y = std::clamp(particle.position.y, ceiling, floor);
    }

    // Position-Based Fluids: solve density constraints iteratively instead of relying on
    // a stiff equation-of-state pressure force. This is more stable at game time steps.
    constexpr int densityIterations = 5;
    for (int iteration = 0; iteration < densityIterations; ++iteration) {
        rebuildWaterHash();
        float densitySum = 0.0f;

        // Compute density and the constraint multiplier for each particle.
        for (std::size_t i = 0; i < water_.size(); ++i) {
            WaterParticle& particle = water_[i];
            const int gx = std::clamp(static_cast<int>(
                particle.position.x / h), 0, waterGrid_.width - 1);
            const int gy = std::clamp(static_cast<int>(
                particle.position.y / h), 0, waterGrid_.height - 1);

            float density = 0.0f;
            Vec2 gradientSum{};
            float gradientMagnitudeSum = 0.0f;

            for (int oy = -1; oy <= 1; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const int nx = gx + ox;
                    const int ny = gy + oy;
                    if (nx < 0 || ny < 0 ||
                        nx >= waterGrid_.width || ny >= waterGrid_.height) continue;
                    int j = waterGrid_.heads[static_cast<std::size_t>(
                        ny * waterGrid_.width + nx)];
                    while (j >= 0) {
                        const WaterParticle& other = water_[static_cast<std::size_t>(j)];
                        const Vec2 delta = particle.position - other.position;
                        const float distanceSquared = delta.lengthSquared();
                        if (distanceSquared < h2) {
                            const float q = h2 - distanceSquared;
                            density += other.mass * poly6 * q * q * q;

                            if (static_cast<std::size_t>(j) != i &&
                                distanceSquared > 1.0e-8f) {
                                const Vec2 gradient = delta *
                                    (gradientFactor * q * q * other.mass / rho0);
                                gradientSum += gradient;
                                gradientMagnitudeSum += gradient.lengthSquared();
                            }
                        }
                        j = waterGrid_.next[static_cast<std::size_t>(j)];
                    }
                }
            }

            particle.density = std::max(density, rho0 * 0.1f);
            const float constraint = std::max(0.0f, particle.density / rho0 - 1.0f);
            gradientMagnitudeSum += gradientSum.lengthSquared();
            particle.lambda = -constraint / (gradientMagnitudeSum + 1.0e-6f);
            particle.pressure = kWaterPressureStiffness * constraint;
            densitySum += particle.density;
        }

        waterDensityAverage_ = densitySum / static_cast<float>(water_.size());

        // Symmetric position corrections preserve pair momentum and reduce clumping.
        std::vector<Vec2> corrections(water_.size(), Vec2{});
        for (std::size_t i = 0; i < water_.size(); ++i) {
            const WaterParticle& particle = water_[i];
            const int gx = std::clamp(static_cast<int>(
                particle.position.x / h), 0, waterGrid_.width - 1);
            const int gy = std::clamp(static_cast<int>(
                particle.position.y / h), 0, waterGrid_.height - 1);
            Vec2 correction{};

            for (int oy = -1; oy <= 1; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const int nx = gx + ox;
                    const int ny = gy + oy;
                    if (nx < 0 || ny < 0 ||
                        nx >= waterGrid_.width || ny >= waterGrid_.height) continue;
                    int j = waterGrid_.heads[static_cast<std::size_t>(
                        ny * waterGrid_.width + nx)];
                    while (j >= 0) {
                        if (static_cast<std::size_t>(j) != i) {
                            const WaterParticle& other = water_[static_cast<std::size_t>(j)];
                            const Vec2 delta = particle.position - other.position;
                            const float distanceSquared = delta.lengthSquared();
                            if (distanceSquared > 1.0e-8f && distanceSquared < h2) {
                                const float q = h2 - distanceSquared;
                                const Vec2 gradient = delta *
                                    (gradientFactor * q * q);
                                correction += gradient *
                                    ((particle.lambda + other.lambda) * other.mass / rho0);
                            }
                        }
                        j = waterGrid_.next[static_cast<std::size_t>(j)];
                    }
                }
            }

            const float correctionLength = correction.length();
            if (correctionLength > 2.0f) correction *= 2.0f / correctionLength;
            corrections[i] = correction;
        }

        for (std::size_t i = 0; i < water_.size(); ++i) {
            WaterParticle& particle = water_[i];
            particle.position += corrections[i];

            const float left = particle.radius + 6.0f;
            const float right = static_cast<float>(settings_.width) - particle.radius - 6.0f;
            const float floor = static_cast<float>(settings_.height) - particle.radius - 12.0f;
            const float ceiling = particle.radius + 6.0f;
            particle.position.x = std::clamp(particle.position.x, left, right);
            particle.position.y = std::clamp(particle.position.y, ceiling, floor);
        }
    }

    // Rebuild the neighbor hash once more for XSPH viscosity and stable velocity updates.
    rebuildWaterHash();
    for (std::size_t i = 0; i < water_.size(); ++i) {
        WaterParticle& particle = water_[i];
        const int gx = std::clamp(static_cast<int>(
            particle.position.x / h), 0, waterGrid_.width - 1);
        const int gy = std::clamp(static_cast<int>(
            particle.position.y / h), 0, waterGrid_.height - 1);
        const Vec2 rawVelocity = (particle.position - particle.previousPosition) / dt;
        Vec2 viscosity{};
        float weightSum = 0.0f;

        for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
                const int nx = gx + ox;
                const int ny = gy + oy;
                if (nx < 0 || ny < 0 ||
                    nx >= waterGrid_.width || ny >= waterGrid_.height) continue;
                int j = waterGrid_.heads[static_cast<std::size_t>(
                    ny * waterGrid_.width + nx)];
                while (j >= 0) {
                    if (static_cast<std::size_t>(j) != i) {
                        const WaterParticle& other = water_[static_cast<std::size_t>(j)];
                        const float distanceSquared =
                            (particle.position - other.position).lengthSquared();
                        if (distanceSquared < h2) {
                            const float q = h2 - distanceSquared;
                            const float weight = other.mass * poly6 * q * q * q /
                                std::max(particle.density, rho0 * 0.1f);
                            viscosity += (other.velocity - rawVelocity) * weight;
                            weightSum += weight;
                        }
                    }
                    j = waterGrid_.next[static_cast<std::size_t>(j)];
                }
            }
        }

        Vec2 velocity = rawVelocity;
        if (weightSum > 1.0e-5f) {
            velocity += viscosity * (std::clamp(kWaterViscosity, 0.0f, 0.5f) /
                std::max(1.0f, weightSum));
        }
        const Vec2 airVelocity = sampleAirVelocity(particle.position);
        velocity += (airVelocity - velocity) * std::clamp(dt * 0.12f, 0.0f, 0.025f);
        const float speed = velocity.length();
        if (speed > 1100.0f) velocity *= 1100.0f / speed;
        particle.velocity = velocity;

        const float left = particle.radius + 6.0f;
        const float right = static_cast<float>(settings_.width) - particle.radius - 6.0f;
        const float floor = static_cast<float>(settings_.height) - particle.radius - 12.0f;
        const float ceiling = particle.radius + 6.0f;
        if (particle.position.x <= left + 0.001f && particle.velocity.x < 0.0f) {
            particle.velocity.x *= -0.04f;
        }
        if (particle.position.x >= right - 0.001f && particle.velocity.x > 0.0f) {
            particle.velocity.x *= -0.04f;
        }
        if (particle.position.y <= ceiling + 0.001f && particle.velocity.y < 0.0f) {
            particle.velocity.y *= -0.03f;
        }
        if (particle.position.y >= floor - 0.001f && particle.velocity.y > 0.0f) {
            particle.velocity.y *= -0.02f;
            particle.velocity.x *= 0.992f;
        }
    }
}

void MaterialSimulation2D::updateGranular(float dt) noexcept {
    if (granular_.empty()) return;
    const int subSteps = settings_.solverSubSteps;
    const float subDt = dt / static_cast<float>(subSteps);
    constexpr float cohesionRange = 3.2f;

    for (int step = 0; step < subSteps; ++step) {
        rebuildWaterHash();

        // Gravity, drag, buoyancy and rolling resistance.
        for (GranularParticle& particle : granular_) {
            float submerged = 0.0f;
            const int gx = std::clamp(static_cast<int>(
                particle.position.x / waterGrid_.cellSize), 0, waterGrid_.width - 1);
            const int gy = std::clamp(static_cast<int>(
                particle.position.y / waterGrid_.cellSize), 0, waterGrid_.height - 1);
            int localWater = 0;
            for (int oy = -1; oy <= 1; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const int nx = gx + ox;
                    const int ny = gy + oy;
                    if (nx < 0 || ny < 0 || nx >= waterGrid_.width || ny >= waterGrid_.height) continue;
                    int j = waterGrid_.heads[static_cast<std::size_t>(
                        ny * waterGrid_.width + nx)];
                    while (j >= 0) {
                        if ((water_[static_cast<std::size_t>(j)].position -
                            particle.position).lengthSquared() < 100.0f) ++localWater;
                        j = waterGrid_.next[static_cast<std::size_t>(j)];
                    }
                }
            }
            submerged = std::clamp(static_cast<float>(localWater) / 12.0f, 0.0f, 1.0f);
            const float buoyancyRatio = std::min(1.0f, 1000.0f / particle.density);
            const float effectiveGravity = kGravity *
                (1.0f - submerged * buoyancyRatio);

            const Vec2 airVelocity = sampleAirVelocity(particle.position);
            const Vec2 relativeAir = airVelocity - particle.velocity;
            const float relativeSpeed = relativeAir.length();
            const float dragScale = (21.0f * 1.2f) /
                (particle.density * (particle.radius + 1.0f));
            const Vec2 airDrag = relativeAir * (dragScale * relativeSpeed);

            const float temperature = sampleAirTemperature(particle.position);
            particle.temperature += (temperature - particle.temperature) *
                std::clamp(subDt * 0.12f, 0.0f, 0.05f);

            particle.velocity += (airDrag + Vec2{0.0f, effectiveGravity}) * subDt;
            particle.velocity *= std::max(0.0f,
                1.0f - particle.rollingResistance * subDt * 2.0f);
            particle.position += particle.velocity * subDt;
            particle.angle += particle.angularVelocity * subDt;
        }

        // DEM contact resolution: normal restitution, Coulomb friction and soil cohesion.
        for (int iteration = 0; iteration < 4; ++iteration) {
            rebuildGranularHash();
            for (std::size_t i = 0; i < granular_.size(); ++i) {
                GranularParticle& a = granular_[i];
                const int gx = std::clamp(static_cast<int>(
                    a.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
                const int gy = std::clamp(static_cast<int>(
                    a.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);

                for (int oy = -1; oy <= 1; ++oy) {
                    for (int ox = -1; ox <= 1; ++ox) {
                        const int nx = gx + ox;
                        const int ny = gy + oy;
                        if (nx < 0 || ny < 0 ||
                            nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
                        int j = granularGrid_.heads[static_cast<std::size_t>(
                            ny * granularGrid_.width + nx)];
                        while (j >= 0) {
                            const std::size_t otherIndex = static_cast<std::size_t>(j);
                            if (otherIndex > i) {
                                GranularParticle& b = granular_[otherIndex];
                                Vec2 delta = b.position - a.position;
                                float distanceSquared = delta.lengthSquared();
                                const float sumRadius = a.radius + b.radius;
                                const float distance = std::sqrt(std::max(distanceSquared, 1.0e-8f));
                                const Vec2 normal = distance > 1.0e-4f
                                    ? delta / distance : Vec2{1.0f, 0.0f};
                                const float gap = distance - sumRadius;

                                if (gap < 0.0f) {
                                    const float invA = 1.0f / std::max(a.mass, 0.01f);
                                    const float invB = 1.0f / std::max(b.mass, 0.01f);
                                    const float invSum = invA + invB;
                                    const float correction = std::max(0.0f, -gap - 0.025f) *
                                        0.78f / invSum;
                                    a.position -= normal * (correction * invA);
                                    b.position += normal * (correction * invB);

                                    const Vec2 relativeVelocity = b.velocity - a.velocity;
                                    const float normalSpeed = yw::dot(relativeVelocity, normal);
                                    if (normalSpeed < 0.0f) {
                                        const float restitution = 0.04f;
                                        const float normalImpulse =
                                            -(1.0f + restitution) * normalSpeed / invSum;
                                        const Vec2 impulse = normal * normalImpulse;
                                        a.velocity -= impulse * invA;
                                        b.velocity += impulse * invB;

                                        Vec2 tangentVelocity =
                                            relativeVelocity - normal * normalSpeed;
                                        const float tangentSpeed = tangentVelocity.length();
                                        if (tangentSpeed > 1.0e-5f) {
                                            const Vec2 tangent = tangentVelocity / tangentSpeed;
                                            float tangentImpulse = -yw::dot(
                                                relativeVelocity, tangent) / invSum;
                                            const float staticFriction = std::sqrt(
                                                a.staticFriction * b.staticFriction);
                                            const float dynamicFriction = std::sqrt(
                                                a.dynamicFriction * b.dynamicFriction);
                                            const float requiredImpulse = tangentImpulse;
                                            const float staticLimit = staticFriction * normalImpulse;
                                            const float dynamicLimit = dynamicFriction * normalImpulse;
                                            tangentImpulse = std::abs(requiredImpulse) <= staticLimit
                                                ? requiredImpulse
                                                : std::clamp(requiredImpulse,
                                                    -dynamicLimit, dynamicLimit);
                                            const Vec2 frictionImpulse = tangent * tangentImpulse;
                                            a.velocity -= frictionImpulse * invA;
                                            b.velocity += frictionImpulse * invB;
                                        }
                                    }
                                }
                                else if (gap < cohesionRange &&
                                    a.cohesion > 0.0f && b.cohesion > 0.0f) {
                                    const float strength = std::min(a.cohesion, b.cohesion);
                                    const float attraction = strength *
                                        (1.0f - gap / cohesionRange) * subDt * 0.025f;
                                    a.velocity += normal * (attraction / std::max(a.mass, 1.0f));
                                    b.velocity -= normal * (attraction / std::max(b.mass, 1.0f));
                                }
                            }
                            j = granularGrid_.next[otherIndex];
                        }
                    }
                }
            }

            // Collision against container walls.
            for (GranularParticle& particle : granular_) {
                const float floor = static_cast<float>(settings_.height) -
                    particle.radius - 12.0f;
                const float right = static_cast<float>(settings_.width) -
                    particle.radius - 6.0f;
                const float left = particle.radius + 6.0f;
                if (particle.position.y > floor) {
                    particle.position.y = floor;
                    if (particle.velocity.y > 0.0f) particle.velocity.y *= -0.015f;
                    particle.velocity.x *= std::max(
                        0.0f, 1.0f - particle.dynamicFriction * 0.035f);
                    particle.angularVelocity *= 0.94f;
                }
                if (particle.position.x < left) {
                    particle.position.x = left;
                    if (particle.velocity.x < 0.0f) particle.velocity.x *= -0.02f;
                }
                if (particle.position.x > right) {
                    particle.position.x = right;
                    if (particle.velocity.x > 0.0f) particle.velocity.x *= -0.02f;
                }
                if (particle.position.y < particle.radius + 6.0f) {
                    particle.position.y = particle.radius + 6.0f;
                    if (particle.velocity.y < 0.0f) particle.velocity.y *= -0.02f;
                }
            }
        }
    }
}

void MaterialSimulation2D::coupleWaterAndGranular(float dt) noexcept {
    if (water_.empty() || granular_.empty()) return;
    rebuildGranularHash();
    rebuildWaterHash();

    for (std::size_t wi = 0; wi < water_.size(); ++wi) {
        WaterParticle& water = water_[wi];
        const int gx = std::clamp(static_cast<int>(
            water.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
        const int gy = std::clamp(static_cast<int>(
            water.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);

        for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
                const int nx = gx + ox;
                const int ny = gy + oy;
                if (nx < 0 || ny < 0 ||
                    nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
                int j = granularGrid_.heads[static_cast<std::size_t>(
                    ny * granularGrid_.width + nx)];
                while (j >= 0) {
                    GranularParticle& grain = granular_[static_cast<std::size_t>(j)];
                    Vec2 delta = water.position - grain.position;
                    const float distanceSquared = delta.lengthSquared();
                    const float limit = water.radius + grain.radius;
                    if (distanceSquared < limit * limit) {
                        const float distance = std::sqrt(std::max(distanceSquared, 1.0e-8f));
                        const Vec2 normal = distance > 1.0e-4f
                            ? delta / distance : Vec2{0.0f, -1.0f};
                        const float invWater = 1.0f / std::max(water.mass, 0.01f);
                        const float invGrain = 1.0f / std::max(grain.mass, 0.01f);
                        const float invSum = invWater + invGrain;
                        const float penetration = limit - distance;
                        const float correction = std::max(0.0f, penetration - 0.02f) *
                            0.82f / invSum;
                        water.position += normal * (correction * invWater);
                        grain.position -= normal * (correction * invGrain);

                        const Vec2 relative = water.velocity - grain.velocity;
                        const float normalSpeed = yw::dot(relative, normal);
                        if (normalSpeed < 0.0f) {
                            const float impulseMagnitude = -normalSpeed / invSum;
                            const Vec2 impulse = normal * impulseMagnitude;
                            water.velocity += impulse * invWater;
                            grain.velocity -= impulse * invGrain;
                            // Interfacial drag transfers some fluid momentum to the grain.
                            const Vec2 tangent = relative - normal * normalSpeed;
                            water.velocity -= tangent * (std::clamp(dt * 0.8f, 0.0f, 0.12f));
                            grain.velocity += tangent * (std::clamp(dt * 0.15f, 0.0f, 0.025f));
                        }
                    }
                    j = granularGrid_.next[static_cast<std::size_t>(j)];
                }
            }
        }
    }
}

void MaterialSimulation2D::updateAir(float dt) noexcept {
    if (air_.empty()) return;
    const int gridWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int gridHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));

    for (AirCell& cell : air_) {
        cell.previousVelocity = cell.velocity;
        cell.previousTemperature = cell.temperature;
    }

    const auto samplePrevious = [&](float worldX, float worldY) {
        const float gx = std::clamp(worldX / kAirCellSize - 0.5f,
            0.0f, static_cast<float>(gridWidth - 1));
        const float gy = std::clamp(worldY / kAirCellSize - 0.5f,
            0.0f, static_cast<float>(gridHeight - 1));
        const int x0 = static_cast<int>(gx);
        const int y0 = static_cast<int>(gy);
        const int x1 = std::min(x0 + 1, gridWidth - 1);
        const int y1 = std::min(y0 + 1, gridHeight - 1);
        const float tx = gx - static_cast<float>(x0);
        const float ty = gy - static_cast<float>(y0);
        const Vec2 a = air_[airIndex(x0, y0)].previousVelocity * (1.0f - tx) +
            air_[airIndex(x1, y0)].previousVelocity * tx;
        const Vec2 b = air_[airIndex(x0, y1)].previousVelocity * (1.0f - tx) +
            air_[airIndex(x1, y1)].previousVelocity * tx;
        return a * (1.0f - ty) + b * ty;
    };
    const auto samplePreviousTemperature = [&](float worldX, float worldY) {
        const int x = std::clamp(static_cast<int>(worldX / kAirCellSize), 0, gridWidth - 1);
        const int y = std::clamp(static_cast<int>(worldY / kAirCellSize), 0, gridHeight - 1);
        return air_[airIndex(x, y)].previousTemperature;
    };

    float speedSum = 0.0f;
    for (int y = 0; y < gridHeight; ++y) {
        for (int x = 0; x < gridWidth; ++x) {
            AirCell& cell = air_[airIndex(x, y)];
            const Vec2 world{
                (static_cast<float>(x) + 0.5f) * kAirCellSize,
                (static_cast<float>(y) + 0.5f) * kAirCellSize};
            const Vec2 back = world - cell.previousVelocity * dt;
            cell.velocity = samplePrevious(back.x, back.y) * 0.992f;
            const float previousTemperature = samplePreviousTemperature(back.x, back.y);
            cell.temperature = kAmbientTemperature +
                (previousTemperature - kAmbientTemperature) * 0.998f;
            const float heat = std::max(0.0f, cell.temperature - kAmbientTemperature);
            cell.velocity.y -= std::min(320.0f, heat * 0.20f) * dt;
        }
    }

    // Pressure projection keeps the large-scale wind field from accumulating divergence.
    std::vector<float> divergence(air_.size(), 0.0f);
    std::vector<float> pressure(air_.size(), 0.0f);
    std::vector<float> nextPressure(air_.size(), 0.0f);
    const float inverseCell = 1.0f / (2.0f * kAirCellSize);
    for (int y = 0; y < gridHeight; ++y) {
        for (int x = 0; x < gridWidth; ++x) {
            const int left = std::max(0, x - 1);
            const int right = std::min(gridWidth - 1, x + 1);
            const int up = std::max(0, y - 1);
            const int down = std::min(gridHeight - 1, y + 1);
            const Vec2 vl = air_[airIndex(left, y)].velocity;
            const Vec2 vr = air_[airIndex(right, y)].velocity;
            const Vec2 vu = air_[airIndex(x, up)].velocity;
            const Vec2 vd = air_[airIndex(x, down)].velocity;
            divergence[airIndex(x, y)] =
                (vr.x - vl.x + vd.y - vu.y) * inverseCell;
        }
    }

    for (int iteration = 0; iteration < 10; ++iteration) {
        for (int y = 0; y < gridHeight; ++y) {
            for (int x = 0; x < gridWidth; ++x) {
                const float left = pressure[airIndex(std::max(0, x - 1), y)];
                const float right = pressure[airIndex(std::min(gridWidth - 1, x + 1), y)];
                const float up = pressure[airIndex(x, std::max(0, y - 1))];
                const float down = pressure[airIndex(x, std::min(gridHeight - 1, y + 1))];
                nextPressure[airIndex(x, y)] =
                    (left + right + up + down -
                     divergence[airIndex(x, y)] * kAirCellSize * kAirCellSize) * 0.25f;
            }
        }
        pressure.swap(nextPressure);
    }

    for (int y = 0; y < gridHeight; ++y) {
        for (int x = 0; x < gridWidth; ++x) {
            const int left = std::max(0, x - 1);
            const int right = std::min(gridWidth - 1, x + 1);
            const int up = std::max(0, y - 1);
            const int down = std::min(gridHeight - 1, y + 1);
            const float pressureX = (pressure[airIndex(right, y)] -
                pressure[airIndex(left, y)]) * inverseCell;
            const float pressureY = (pressure[airIndex(x, down)] -
                pressure[airIndex(x, up)]) * inverseCell;
            AirCell& cell = air_[airIndex(x, y)];
            cell.pressure = pressure[airIndex(x, y)];
            cell.velocity.x = clampLength(cell.velocity.x - pressureX * dt * 40.0f, 240.0f);
            cell.velocity.y = clampLength(cell.velocity.y - pressureY * dt * 40.0f, 240.0f);
            speedSum += cell.velocity.length();
        }
    }
    airSpeedAverage_ = speedSum / static_cast<float>(air_.size());
}

void MaterialSimulation2D::updateThermal(float dt) noexcept {
    if (air_.empty()) return;
    const int gridWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int gridHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));

    std::vector<float> nextTemperature(air_.size(), kAmbientTemperature);
    for (int y = 0; y < gridHeight; ++y) {
        for (int x = 0; x < gridWidth; ++x) {
            const float center = air_[airIndex(x, y)].temperature;
            const float left = air_[airIndex(std::max(0, x - 1), y)].temperature;
            const float right = air_[airIndex(std::min(gridWidth - 1, x + 1), y)].temperature;
            const float up = air_[airIndex(x, std::max(0, y - 1))].temperature;
            const float down = air_[airIndex(x, std::min(gridHeight - 1, y + 1))].temperature;
            const float laplacian = left + right + up + down - 4.0f * center;
            nextTemperature[airIndex(x, y)] = center + laplacian *
                std::clamp(dt * 0.08f, 0.0f, 0.02f);
        }
    }
    for (std::size_t i = 0; i < air_.size(); ++i) {
        air_[i].temperature = nextTemperature[i];
    }

    // Water removes heat from nearby air; solids absorb heat but are not combustible by default.
    rebuildWaterHash();
    for (const WaterParticle& water : water_) {
        const int gx = std::clamp(static_cast<int>(
            water.position.x / kAirCellSize), 0, gridWidth - 1);
        const int gy = std::clamp(static_cast<int>(
            water.position.y / kAirCellSize), 0, gridHeight - 1);
        for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
                const int x = gx + ox;
                const int y = gy + oy;
                if (x < 0 || y < 0 || x >= gridWidth || y >= gridHeight) continue;
                AirCell& cell = air_[airIndex(x, y)];
                cell.temperature += (kAmbientTemperature - cell.temperature) *
                    std::clamp(dt * 1.8f, 0.0f, 0.2f);
            }
        }
    }
}

void MaterialSimulation2D::updateFlames(float dt) noexcept {
    if (flames_.empty()) return;
    rebuildWaterHash();

    const int airWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));

    for (std::size_t i = 0; i < flames_.size();) {
        FlameParticle& flame = flames_[i];
        flame.age += dt;
        if (flame.age >= flame.lifetime || flame.position.y < 2.0f) {
            flames_[i] = flames_.back();
            flames_.pop_back();
            continue;
        }

        const Vec2 airVelocity = sampleAirVelocity(flame.position);
        flame.velocity += (airVelocity * 0.75f +
            Vec2{randomRange(-24.0f, 24.0f), -115.0f}) * dt;
        flame.velocity *= 0.985f;
        flame.position += flame.velocity * dt;
        flame.radius *= (1.0f - dt * 0.30f);

        const int gx = std::clamp(static_cast<int>(
            flame.position.x / waterGrid_.cellSize), 0, waterGrid_.width - 1);
        const int gy = std::clamp(static_cast<int>(
            flame.position.y / waterGrid_.cellSize), 0, waterGrid_.height - 1);
        bool quenched = false;
        for (int oy = -1; oy <= 1 && !quenched; ++oy) {
            for (int ox = -1; ox <= 1 && !quenched; ++ox) {
                const int x = gx + ox;
                const int y = gy + oy;
                if (x < 0 || y < 0 || x >= waterGrid_.width || y >= waterGrid_.height) continue;
                int j = waterGrid_.heads[static_cast<std::size_t>(y * waterGrid_.width + x)];
                while (j >= 0) {
                    if ((water_[static_cast<std::size_t>(j)].position -
                        flame.position).lengthSquared() < 64.0f) {
                        quenched = true;
                        break;
                    }
                    j = waterGrid_.next[static_cast<std::size_t>(j)];
                }
            }
        }

        if (quenched) {
            flame.age += dt * 6.0f;
            const int ax = std::clamp(static_cast<int>(
                flame.position.x / kAirCellSize), 0, airWidth - 1);
            const int ay = std::clamp(static_cast<int>(
                flame.position.y / kAirCellSize), 0, airHeight - 1);
            AirCell& cell = air_[airIndex(ax, ay)];
            cell.temperature = std::max(kAmbientTemperature, cell.temperature - 160.0f);
        }
        if (flame.age >= flame.lifetime) {
            flames_[i] = flames_.back();
            flames_.pop_back();
            continue;
        }
        ++i;
    }
}

void MaterialSimulation2D::update(float deltaSeconds) noexcept {
    if (!std::isfinite(deltaSeconds) || deltaSeconds <= 0.0f) return;
    accumulator_ += std::min(deltaSeconds, 0.05f);
    constexpr float simulationStep = 1.0f / 60.0f;

    int updates = 0;
    while (accumulator_ + 1.0e-6f >= simulationStep && updates < 3) {
        updateAir(simulationStep);
        updateWater(simulationStep);
        updateGranular(simulationStep);
        coupleWaterAndGranular(simulationStep);
        updateFlames(simulationStep);
        updateThermal(simulationStep);
        accumulator_ = std::max(0.0f, accumulator_ - simulationStep);
        ++ticks_;
        ++updates;
        renderDirty_ = true;
    }
}

Material2D MaterialSimulation2D::cellAt(int x, int y) const noexcept {
    const Vec2 point{static_cast<float>(x), static_cast<float>(y)};
    float bestDistance = std::numeric_limits<float>::max();
    Material2D best = Material2D::Empty;
    for (const GranularParticle& particle : granular_) {
        const float distance = (particle.position - point).lengthSquared();
        if (distance < bestDistance && distance <= 49.0f) {
            bestDistance = distance;
            best = particle.material;
        }
    }
    for (const WaterParticle& particle : water_) {
        const float distance = (particle.position - point).lengthSquared();
        if (distance < bestDistance && distance <= 49.0f) {
            bestDistance = distance;
            best = Material2D::Water;
        }
    }
    for (const FlameParticle& flame : flames_) {
        const float distance = (flame.position - point).lengthSquared();
        if (distance < bestDistance && distance <= 49.0f) {
            bestDistance = distance;
            best = Material2D::Fire;
        }
    }
    return best;
}

std::size_t MaterialSimulation2D::count(Material2D material) const noexcept {
    switch (material) {
    case Material2D::Sand:
    case Material2D::Soil:
        return static_cast<std::size_t>(std::count_if(
            granular_.begin(), granular_.end(),
            [material](const GranularParticle& particle) {
                return particle.material == material;
            }));
    case Material2D::Water: return water_.size();
    case Material2D::Fire: return flames_.size();
    case Material2D::Empty: return 0;
    default: return 0;
    }
}

int MaterialSimulation2D::width() const noexcept { return settings_.width; }
int MaterialSimulation2D::height() const noexcept { return settings_.height; }
std::uint64_t MaterialSimulation2D::tickCount() const noexcept { return ticks_; }
float MaterialSimulation2D::averageWaterDensity() const noexcept { return waterDensityAverage_; }
float MaterialSimulation2D::averageAirSpeed() const noexcept { return airSpeedAverage_; }

void MaterialSimulation2D::blendPixel(
    std::vector<std::uint32_t>& pixels, int x, int y, std::uint32_t source) const noexcept {
    if (x < 0 || y < 0 || x >= settings_.width || y >= settings_.height) return;
    const std::size_t index = static_cast<std::size_t>(y) *
        static_cast<std::size_t>(settings_.width) + static_cast<std::size_t>(x);
    const std::uint8_t sr = static_cast<std::uint8_t>(source & 0xFFU);
    const std::uint8_t sg = static_cast<std::uint8_t>((source >> 8U) & 0xFFU);
    const std::uint8_t sb = static_cast<std::uint8_t>((source >> 16U) & 0xFFU);
    const std::uint8_t sa = static_cast<std::uint8_t>((source >> 24U) & 0xFFU);
    if (sa == 0) return;

    const std::uint32_t destination = pixels[index];
    const std::uint8_t dr = static_cast<std::uint8_t>(destination & 0xFFU);
    const std::uint8_t dg = static_cast<std::uint8_t>((destination >> 8U) & 0xFFU);
    const std::uint8_t db = static_cast<std::uint8_t>((destination >> 16U) & 0xFFU);
    const std::uint8_t da = static_cast<std::uint8_t>((destination >> 24U) & 0xFFU);
    const float alpha = static_cast<float>(sa) / 255.0f;
    const float inverse = 1.0f - alpha;
    const float outAlpha = alpha + (static_cast<float>(da) / 255.0f) * inverse;
    if (outAlpha <= 1.0e-5f) return;

    const float outR = (static_cast<float>(sr) * alpha +
        static_cast<float>(dr) * (static_cast<float>(da) / 255.0f) * inverse) / outAlpha;
    const float outG = (static_cast<float>(sg) * alpha +
        static_cast<float>(dg) * (static_cast<float>(da) / 255.0f) * inverse) / outAlpha;
    const float outB = (static_cast<float>(sb) * alpha +
        static_cast<float>(db) * (static_cast<float>(da) / 255.0f) * inverse) / outAlpha;
    pixels[index] = rgba(byte(outR), byte(outG), byte(outB), byte(outAlpha * 255.0f));
}

void MaterialSimulation2D::drawSoftDisc(
    std::vector<std::uint32_t>& pixels, Vec2 center, float radius,
    std::uint32_t color, float edgeSoftness) const noexcept {
    if (radius <= 0.1f) return;
    const float softness = std::clamp(edgeSoftness, 0.15f, 2.0f);
    const int left = std::max(0, static_cast<int>(std::floor(center.x - radius - softness)));
    const int right = std::min(settings_.width - 1,
        static_cast<int>(std::ceil(center.x + radius + softness)));
    const int top = std::max(0, static_cast<int>(std::floor(center.y - radius - softness)));
    const int bottom = std::min(settings_.height - 1,
        static_cast<int>(std::ceil(center.y + radius + softness)));
    const std::uint8_t r = static_cast<std::uint8_t>(color & 0xFFU);
    const std::uint8_t g = static_cast<std::uint8_t>((color >> 8U) & 0xFFU);
    const std::uint8_t b = static_cast<std::uint8_t>((color >> 16U) & 0xFFU);
    const std::uint8_t a = static_cast<std::uint8_t>((color >> 24U) & 0xFFU);

    for (int y = top; y <= bottom; ++y) {
        for (int x = left; x <= right; ++x) {
            const float dx = static_cast<float>(x) + 0.5f - center.x;
            const float dy = static_cast<float>(y) + 0.5f - center.y;
            const float distance = std::sqrt(dx * dx + dy * dy);
            const float coverage = std::clamp(
                (radius + softness - distance) / softness, 0.0f, 1.0f);
            if (coverage <= 0.0f) continue;
            blendPixel(pixels, x, y, rgba(r, g, b,
                static_cast<std::uint8_t>(static_cast<float>(a) * coverage)));
        }
    }
}

void MaterialSimulation2D::renderWater(std::vector<std::uint32_t>& pixels) const noexcept {
    // Overlapping soft splats create a continuous liquid surface instead of visible beads.
    for (const WaterParticle& particle : water_) {
        const std::uint32_t seed = particle.seed;
        const int variation = static_cast<int>(seed % 11U) - 5;
        const float radius = particle.radius * 2.0f;
        drawSoftDisc(pixels, particle.position + Vec2{1.0f, 1.35f},
            radius * 1.05f, rgba(5, 34, 70, 86), 2.6f);
        drawSoftDisc(pixels, particle.position,
            radius, rgba(byte(28.0f + variation), byte(116.0f + variation),
                byte(197.0f + variation), 190), 2.5f);
        drawSoftDisc(pixels, particle.position + Vec2{-0.9f, -1.8f},
            radius * 0.56f, rgba(118, 197, 239, 105), 2.0f);
        if ((seed & 7U) == 0U) {
            drawSoftDisc(pixels, particle.position + Vec2{-1.5f, -2.5f},
                radius * 0.24f, rgba(224, 246, 255, 140), 1.4f);
        }
    }
}

void MaterialSimulation2D::renderGranular(
    std::vector<std::uint32_t>& pixels) const noexcept {
    for (const GranularParticle& particle : granular_) {
        const int variation = static_cast<int>(particle.seed % 19U) - 9;
        const float radius = particle.radius *
            (1.0f + static_cast<float>(static_cast<int>((particle.seed >> 8U) % 7U) - 3) * 0.012f);

        if (particle.material == Material2D::Sand) {
            drawSoftDisc(pixels, particle.position + Vec2{0.55f, 0.75f},
                radius * 1.03f, rgba(91, 66, 36, 175), 0.55f);
            drawSoftDisc(pixels, particle.position, radius,
                rgba(byte(218.0f + variation), byte(184.0f + variation),
                    byte(119.0f + variation), 255), 0.48f);
            drawSoftDisc(pixels, particle.position + Vec2{-0.7f, -0.85f},
                radius * 0.38f, rgba(255, 226, 166, 170), 0.42f);
        }
        else {
            const float clumpScale = 1.0f +
                static_cast<float>(static_cast<int>((particle.seed >> 12U) % 5U) - 2) * 0.045f;
            drawSoftDisc(pixels, particle.position + Vec2{0.8f, 1.0f},
                radius * clumpScale, rgba(34, 24, 18, 185), 0.7f);
            drawSoftDisc(pixels, particle.position, radius * clumpScale,
                rgba(byte(119.0f + variation), byte(82.0f + variation),
                    byte(48.0f + variation), 255), 0.72f);
            drawSoftDisc(pixels, particle.position + Vec2{-0.75f, -0.9f},
                radius * 0.27f, rgba(189, 143, 91, 100), 0.45f);
        }

        if (particle.temperature > 500.0f) {
            const float heat = std::clamp((particle.temperature - 500.0f) / 900.0f, 0.0f, 0.55f);
            drawSoftDisc(pixels, particle.position, radius * 1.25f,
                rgba(255, 105, 20, byte(heat * 150.0f)), 1.0f);
        }
    }
}

void MaterialSimulation2D::renderFlames(
    std::vector<std::uint32_t>& pixels) const noexcept {
    for (const FlameParticle& flame : flames_) {
        const float remaining = std::clamp(
            1.0f - flame.age / std::max(flame.lifetime, 0.01f), 0.0f, 1.0f);
        const float radius = flame.radius * (0.65f + remaining * 0.75f);
        drawSoftDisc(pixels, flame.position + Vec2{0.0f, radius * 1.0f},
            radius * 1.55f, rgba(166, 27, 3, byte(128.0f * remaining)), 2.2f);
        drawSoftDisc(pixels, flame.position,
            radius * 1.05f, rgba(255, byte(74.0f + flame.intensity * 90.0f),
                byte(8.0f + remaining * 18.0f), byte(220.0f * remaining)), 1.8f);
        drawSoftDisc(pixels, flame.position + Vec2{0.0f, -radius * 0.9f},
            radius * 0.58f, rgba(255, 183, 65, byte(205.0f * remaining)), 1.35f);
        drawSoftDisc(pixels, flame.position + Vec2{-0.4f, -radius * 1.2f},
            radius * 0.27f, rgba(255, 238, 173, byte(170.0f * remaining)), 1.0f);
    }
}

void MaterialSimulation2D::renderAir(
    std::vector<std::uint32_t>& pixels) const noexcept {
    const int gridWidth = static_cast<int>(std::ceil(
        static_cast<float>(settings_.width) / kAirCellSize));
    const int gridHeight = static_cast<int>(std::ceil(
        static_cast<float>(settings_.height) / kAirCellSize));

    for (int y = 2; y < gridHeight; y += 4) {
        for (int x = 2; x < gridWidth; x += 4) {
            const Vec2 velocity = air_[airIndex(x, y)].velocity;
            const float speed = velocity.length();
            if (speed < 22.0f) continue;
            const Vec2 start{
                (static_cast<float>(x) + 0.5f) * kAirCellSize,
                (static_cast<float>(y) + 0.5f) * kAirCellSize};
            const Vec2 direction = velocity.normalized();
            const Vec2 end = start + direction * std::min(18.0f, speed * 0.055f);
            const int steps = std::max(1, static_cast<int>(
                std::ceil((end - start).length())));
            for (int i = 0; i <= steps; ++i) {
                const float t = static_cast<float>(i) / static_cast<float>(steps);
                const int px = static_cast<int>(std::lround(
                    start.x + (end.x - start.x) * t));
                const int py = static_cast<int>(std::lround(
                    start.y + (end.y - start.y) * t));
                blendPixel(pixels, px, py, rgba(151, 211, 236,
                    byte(std::clamp(speed * 0.34f, 15.0f, 88.0f))));
            }
        }
    }
}

void MaterialSimulation2D::rebuildRenderPixels() noexcept {
    const std::size_t pixelCount = static_cast<std::size_t>(settings_.width) *
        static_cast<std::size_t>(settings_.height);
    if (pixels_.size() != pixelCount) pixels_.resize(pixelCount);
    std::fill(pixels_.begin(), pixels_.end(), 0U);

    // A narrow textured line marks the fixed container floor, not a fake soil material.
    const int floorStart = settings_.height - 12;
    for (int y = floorStart; y < settings_.height; ++y) {
        for (int x = 0; x < settings_.width; ++x) {
            const int grain = static_cast<int>((static_cast<unsigned int>(x * 17 + y * 31)) % 17U) - 8;
            const std::uint8_t r = byte(72.0f + static_cast<float>(grain));
            const std::uint8_t g = byte(55.0f + static_cast<float>(grain) * 0.7f);
            const std::uint8_t b = byte(39.0f + static_cast<float>(grain) * 0.5f);
            blendPixel(pixels_, x, y, rgba(r, g, b, 255));
        }
    }

    renderWater(pixels_);
    renderGranular(pixels_);
    renderFlames(pixels_);
    renderAir(pixels_);
    renderDirty_ = false;
}

const std::vector<std::uint32_t>& MaterialSimulation2D::renderPixels() noexcept {
    if (renderDirty_) rebuildRenderPixels();
    return pixels_;
}

} // namespace yw::simulation
