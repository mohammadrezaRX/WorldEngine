#include "YourWorld/Simulation/MaterialSimulation2D.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>
#include <filesystem>
#include <string>
#include <array>
#include <cctype>
#include <cstdint>

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

namespace yw::simulation {
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 980.0f;       // pixels / second^2
constexpr float kAmbientTemperature = 293.15f;
constexpr float kAirCellSize = 16.0f;
constexpr float kGranularCellSize = 10.0f;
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
[[nodiscard]] Vec2 rotateVector(Vec2 value, float angle) noexcept {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    return {value.x * c - value.y * s, value.x * s + value.y * c};
}
[[nodiscard]] float cross2D(Vec2 a, Vec2 b) noexcept {
    return a.x * b.y - a.y * b.x;
}
} // namespace

struct CpuTexture final {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgb;

    bool load(const std::filesystem::path& path, int maxDimension = 1024) noexcept {
        if (!std::filesystem::exists(path)) return false;
        int sourceWidth = 0;
        int sourceHeight = 0;
        int channels = 0;
        unsigned char* source = stbi_load(path.string().c_str(),
            &sourceWidth, &sourceHeight, &channels, 3);
        if (source == nullptr || sourceWidth <= 0 || sourceHeight <= 0) {
            if (source != nullptr) stbi_image_free(source);
            return false;
        }

        const float scale = std::min(1.0f,
            static_cast<float>(maxDimension) /
            static_cast<float>(std::max(sourceWidth, sourceHeight)));
        width = std::max(1, static_cast<int>(std::lround(sourceWidth * scale)));
        height = std::max(1, static_cast<int>(std::lround(sourceHeight * scale)));
        rgb.resize(static_cast<std::size_t>(width) *
            static_cast<std::size_t>(height) * 3U);

        for (int y = 0; y < height; ++y) {
            const int sy = std::min(sourceHeight - 1,
                static_cast<int>((static_cast<std::int64_t>(y) * sourceHeight) / height));
            for (int x = 0; x < width; ++x) {
                const int sx = std::min(sourceWidth - 1,
                    static_cast<int>((static_cast<std::int64_t>(x) * sourceWidth) / width));
                const std::size_t sourceIndex =
                    (static_cast<std::size_t>(sy) * static_cast<std::size_t>(sourceWidth) +
                     static_cast<std::size_t>(sx)) * 3U;
                const std::size_t targetIndex =
                    (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                     static_cast<std::size_t>(x)) * 3U;
                rgb[targetIndex] = source[sourceIndex];
                rgb[targetIndex + 1U] = source[sourceIndex + 1U];
                rgb[targetIndex + 2U] = source[sourceIndex + 2U];
            }
        }
        stbi_image_free(source);
        return true;
    }

    [[nodiscard]] std::array<std::uint8_t, 3> sample(float u, float v) const noexcept {
        if (rgb.empty() || width <= 0 || height <= 0) return {128U,128U,128U};
        u -= std::floor(u);
        v -= std::floor(v);
        const int x = std::clamp(static_cast<int>(u * static_cast<float>(width)),0,width-1);
        const int y = std::clamp(static_cast<int>(v * static_cast<float>(height)),0,height-1);
        const std::size_t index =
            (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
             static_cast<std::size_t>(x)) * 3U;
        return {rgb[index],rgb[index+1U],rgb[index+2U]};
    }

    [[nodiscard]] bool valid() const noexcept { return !rgb.empty(); }
};

struct CpuSandMaterial final {
    CpuTexture albedo;
    CpuTexture normal;
    CpuTexture roughness;
    CpuTexture height;
    CpuTexture ao;
    bool loaded = false;
};

struct CpuSandTextureLibrary final {
    std::array<CpuSandMaterial,4> materials{};
    bool initialized = false;

    static std::filesystem::path findMap(
        const std::filesystem::path& folder, const std::string& token) {
        if (!std::filesystem::exists(folder)) return {};
        try {
            for (const auto& entry : std::filesystem::recursive_directory_iterator(folder)) {
                if (!entry.is_regular_file()) continue;
                std::string name = entry.path().filename().string();
                std::transform(name.begin(),name.end(),name.begin(),
                    [](unsigned char ch){ return static_cast<char>(std::tolower(ch)); });
                std::string wanted = token;
                std::transform(wanted.begin(),wanted.end(),wanted.begin(),
                    [](unsigned char ch){ return static_cast<char>(std::tolower(ch)); });
                if (name.find(wanted) != std::string::npos) return entry.path();
            }
        } catch (...) {}
        return {};
    }

    void loadOne(CpuSandMaterial& material, const std::filesystem::path& folder,
        const std::string& albedoName, const std::string& normalName,
        const std::string& roughName, const std::string& heightName,
        const std::string& aoName) {
        material.albedo.load(folder / albedoName);
        if (!material.albedo.valid()) {
            const auto path = findMap(folder, "color");
            if (!path.empty()) material.albedo.load(path);
        }
        if (!normalName.empty()) material.normal.load(folder / normalName);
        if (!material.normal.valid()) {
            auto path = findMap(folder,"normalgl");
            if (path.empty()) path = findMap(folder,"normal");
            if (!path.empty()) material.normal.load(path);
        }
        if (!roughName.empty()) material.roughness.load(folder / roughName);
        if (!material.roughness.valid()) {
            const auto path = findMap(folder,"roughness");
            if (!path.empty()) material.roughness.load(path);
        }
        if (!heightName.empty()) material.height.load(folder / heightName);
        if (!material.height.valid()) {
            auto path = findMap(folder,"displacement");
            if (path.empty()) path = findMap(folder,"height");
            if (!path.empty()) material.height.load(path);
        }
        if (!aoName.empty()) material.ao.load(folder / aoName);
        if (!material.ao.valid()) {
            const auto path = findMap(folder,"ambientocclusion");
            if (!path.empty()) material.ao.load(path);
        }
        material.loaded = material.albedo.valid();
    }

    void load() noexcept {
        if (initialized) return;
        initialized = true;
        try {
            const auto sandRoot = std::filesystem::current_path() / "Assets" / "Materials" / "Sand";
            loadOne(materials[0], sandRoot / "PolyHaven" / "Sand01",
                "sand_01_albedo_8k.jpg", "sand_01_normal_gl_8k.jpg",
                "sand_01_roughness_8k.jpg", "sand_01_height_8k.jpg",
                "sand_01_ambient_occlusion_8k.jpg");
            loadOne(materials[1], sandRoot / "PolyHaven" / "DenseSand",
                "dense_sand_albedo_8k.jpg", "dense_sand_normal_gl_8k.jpg",
                "dense_sand_roughness_8k.jpg", "dense_sand_height_8k.jpg",
                "dense_sand_ambient_occlusion_8k.jpg");
            loadOne(materials[2], sandRoot / "ambientCG" / "Ground061","","","","","");
            loadOne(materials[3], sandRoot / "ambientCG" / "Ground090","","","","","");
            if (!materials[2].loaded) materials[2] = materials[0];
            if (!materials[3].loaded) materials[3] = materials[1].loaded ? materials[1] : materials[0];
        } catch (...) {}
    }

    [[nodiscard]] const CpuSandMaterial* choose(std::uint32_t seed) const noexcept {
        const auto& item = materials[static_cast<std::size_t>(seed % materials.size())];
        return item.loaded ? &item : nullptr;
    }
};

CpuSandTextureLibrary& sandTextureLibrary() noexcept {
    static CpuSandTextureLibrary library;
    return library;
}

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
    granularGrid_.width = (settings_.width + 9) / 10;
    granularGrid_.height = (settings_.height + 9) / 10;
    granularGrid_.heads.resize(static_cast<std::size_t>(
        granularGrid_.width * granularGrid_.height), -1);
    granular_.reserve(static_cast<std::size_t>(settings_.maxGranularParticles));
    batches_.reserve(static_cast<std::size_t>(settings_.maxGranularParticles / 4));
    batchQueue_.reserve(kMaxBatchGrains);
    batchWakeQueue_.reserve(static_cast<std::size_t>(settings_.maxGranularParticles / 2));
    batchVisited_.reserve(static_cast<std::size_t>(settings_.maxGranularParticles));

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
    water_.reserve(static_cast<std::size_t>(settings_.maxWaterParticles));
    waterCorrections_.reserve(static_cast<std::size_t>(settings_.maxWaterParticles));
    flames_.reserve(static_cast<std::size_t>(settings_.maxFlameParticles));
    visualEffects_.reserve(1800U);
    sandTextureLibrary().load();
    pixels_.resize(static_cast<std::size_t>(settings_.width) *
        static_cast<std::size_t>(settings_.height));
    rebuildRenderPixels();
}

void MaterialSimulation2D::clear() noexcept {
    granular_.clear();
    batches_.clear();
    batchQueue_.clear();
    batchWakeQueue_.clear();
    batchVisited_.clear();
    std::fill(granularGrid_.heads.begin(), granularGrid_.heads.end(), -1);
    granularGrid_.next.clear();
    water_.clear();
    std::fill(waterGrid_.heads.begin(), waterGrid_.heads.end(), -1);
    waterGrid_.next.clear();
    flames_.clear();
    visualEffects_.clear();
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
    const int gx = std::clamp(static_cast<int>(position.x / granularGrid_.cellSize),
        0, granularGrid_.width - 1);
    const int gy = std::clamp(static_cast<int>(position.y / granularGrid_.cellSize),
        0, granularGrid_.height - 1);

    // A local 3x3 stencil replaces a full scan of every grain during brush insertion.
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            const int nx = gx + ox;
            const int ny = gy + oy;
            if (nx < 0 || ny < 0 ||
                nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
            int index = granularGrid_.heads[static_cast<std::size_t>(
                ny * granularGrid_.width + nx)];
            while (index >= 0) {
                const GranularParticle& particle = granular_[static_cast<std::size_t>(index)];
                const Vec2 delta = particle.position - position;
                const float limit = radius + particle.radius;
                if (delta.lengthSquared() <
                    std::max(radiusSquared, limit * limit * 0.80f)) return true;
                index = granularGrid_.next[static_cast<std::size_t>(index)];
            }
        }
    }
    return false;
}

bool MaterialSimulation2D::overlapsWater(Vec2 position, float radius) const noexcept {
    const float radiusSquared = radius * radius;
    const int gx = std::clamp(static_cast<int>(position.x / waterGrid_.cellSize),
        0, waterGrid_.width - 1);
    const int gy = std::clamp(static_cast<int>(position.y / waterGrid_.cellSize),
        0, waterGrid_.height - 1);

    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            const int nx = gx + ox;
            const int ny = gy + oy;
            if (nx < 0 || ny < 0 ||
                nx >= waterGrid_.width || ny >= waterGrid_.height) continue;
            int index = waterGrid_.heads[static_cast<std::size_t>(
                ny * waterGrid_.width + nx)];
            while (index >= 0) {
                const WaterParticle& particle = water_[static_cast<std::size_t>(index)];
                const Vec2 delta = particle.position - position;
                const float limit = radius + particle.radius;
                if (delta.lengthSquared() <
                    std::max(radiusSquared, limit * limit * 0.70f)) return true;
                index = waterGrid_.next[static_cast<std::size_t>(index)];
            }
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
    const bool replacesBatchedGrains = std::any_of(
        granular_.begin(), granular_.end(),
        [&](const GranularParticle& particle) {
            return particle.material != material &&
                (particle.position - center).lengthSquared() <= radiusSquared;
        });
    if (replacesBatchedGrains) invalidateBatches();
    bool removedAny = false;

    // Explicit solid-material painting has Replace semantics only between granular solids.
    for (std::size_t i = 0; i < granular_.size();) {
        const GranularParticle& particle = granular_[i];
        const Vec2 delta = particle.position - center;
        if (delta.lengthSquared() <= radiusSquared &&
            particle.material != material) {
            removeGranularAt(i);
            removedAny = true;
        }
        else {
            ++i;
        }
    }

    // Replacement already demoted batches before indices were invalidated.
    if (removedAny) rebuildGranularHash();

    const float spacing = material == Material2D::Sand ? 3.55f : 5.4f;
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
            if (overlapsGranular(position, material == Material2D::Sand ? 1.95f : 2.7f)) continue;
            if (granular_.size() >= static_cast<std::size_t>(
                settings_.maxGranularParticles)) return;

            GranularParticle particle{};
            particle.position = position;
            particle.material = material;
            particle.seed = randomNext();
            particle.angle = randomRange(-0.2f, 0.2f);

            if (material == Material2D::Sand) {
                // A clean, homogeneous sand preset. Per-grain overrides can be added later.
                particle.radius = 2.0f;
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

            // Bake each grain's irregular local silhouette once. Runtime rendering
            // only rotates/translates these seven vertices; no per-frame shape hashing
            // or seven trigonometric evaluations are required.
            constexpr std::size_t grainVertexCount = 9U;
            constexpr float grainAngleStep =
                2.0f * kPi / static_cast<float>(grainVertexCount);
            const bool isSandGrain = particle.material == Material2D::Sand;
            const float visualRadius = particle.radius * (isSandGrain ? 1.16f : 1.08f);
            const float radiusY = visualRadius * (isSandGrain ? 0.88f : 1.04f);
            const float shapePhase =
                static_cast<float>((particle.seed >> 16U) & 0xFFU) * (kPi / 128.0f);
            for (std::size_t vertex = 0; vertex < grainVertexCount; ++vertex) {
                std::uint32_t hash = particle.seed ^
                    (static_cast<std::uint32_t>(vertex) * 0x9E3779B9U);
                hash ^= hash >> 16U;
                hash *= 0x7FEB352DU;
                hash ^= hash >> 15U;
                const float radial = 0.76f +
                    static_cast<float>((hash >> 24U) & 0xFFU) * (0.48f / 255.0f);
                const float angularJitter =
                    (static_cast<float>((hash >> 12U) & 0xFFU) / 255.0f - 0.5f) * 0.20f;
                const float angle = shapePhase +
                    grainAngleStep * static_cast<float>(vertex) + angularJitter;
                particle.shapeLocal[vertex] = {
                    std::cos(angle) * visualRadius * radial,
                    std::sin(angle) * radiusY * radial
                };
            }

            granular_.push_back(particle);
            insertGranularHash(granular_.size() - 1U);
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::paintWater(Vec2 center, int radius) noexcept {
    // Existing hash chains remain valid between solver steps; newly painted grains/liquid
    // are linked incrementally so repeated brush stamps do not rebuild the whole grid.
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
            insertWaterHash(water_.size() - 1U);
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
    const std::size_t oldGranularSize = granular_.size();
    const std::size_t oldWaterSize = water_.size();
    const bool removesGranular = std::any_of(
        granular_.begin(), granular_.end(),
        [&](const GranularParticle& particle) {
            return (particle.position - center).lengthSquared() <= radiusSquared;
        });
    if (removesGranular) invalidateBatches();
    granular_.erase(std::remove_if(granular_.begin(), granular_.end(),
        [&](const GranularParticle& particle) {
            return (particle.position - center).lengthSquared() <= radiusSquared;
        }), granular_.end());
    water_.erase(std::remove_if(water_.begin(), water_.end(),
        [&](const WaterParticle& particle) {
            return (particle.position - center).lengthSquared() <= radiusSquared;
        }), water_.end());
    if (granular_.size() != oldGranularSize) {
        rebuildGranularHash();
    }
    if (water_.size() != oldWaterSize) rebuildWaterHash();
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
    const int airWidth = static_cast<int>(std::ceil(static_cast<float>(settings_.width) / kAirCellSize));
    const int airHeight = static_cast<int>(std::ceil(static_cast<float>(settings_.height) / kAirCellSize));
    const Vec2 direction{dx / length, dy / length};
    const Vec2 impulse = direction * (std::clamp(strength, 0.1f, 3.0f) * 170.0f);
    const int segments = std::max(1, static_cast<int>(std::ceil(length / 8.0f)));
    for (int segment = 0; segment <= segments; ++segment) {
        const float t = static_cast<float>(segment) / static_cast<float>(segments);
        const Vec2 position{static_cast<float>(fromX) + dx*t,static_cast<float>(fromY) + dy*t};
        const int left = std::max(0,static_cast<int>((position.x-radius)/kAirCellSize));
        const int right = std::min(airWidth-1,static_cast<int>((position.x+radius)/kAirCellSize));
        const int top = std::max(0,static_cast<int>((position.y-radius)/kAirCellSize));
        const int bottom = std::min(airHeight-1,static_cast<int>((position.y+radius)/kAirCellSize));
        for (int gy=top;gy<=bottom;++gy) {
            for (int gx=left;gx<=right;++gx) {
                const Vec2 cellCenter{(static_cast<float>(gx)+0.5f)*kAirCellSize,
                    (static_cast<float>(gy)+0.5f)*kAirCellSize};
                const float distanceSquared=(cellCenter-position).lengthSquared();
                if(distanceSquared>static_cast<float>(radius*radius)) continue;
                const float falloff=1.0f-std::sqrt(distanceSquared)/static_cast<float>(radius);
                air_[airIndex(gx,gy)].velocity+=impulse*(falloff*0.65f);
            }
        }
        if ((segment%3)==0 && overlapsGranular(position,static_cast<float>(radius)*0.70f)) {
            spawnVisualEffect(position,impulse*0.32f+Vec2{0.0f,-24.0f},false,1);
        }
    }
    renderDirty_=true;
}

void MaterialSimulation2D::applyImpulseCircle(
    Vec2 center, float radius, Vec2 impulse) noexcept {
    if (!std::isfinite(center.x) || !std::isfinite(center.y) ||
        !std::isfinite(radius) || !std::isfinite(impulse.x) ||
        !std::isfinite(impulse.y) || radius <= 0.0f ||
        impulse.lengthSquared() <= 1.0e-8f || granular_.empty()) return;

    radius = std::clamp(radius, 1.0f, 300.0f);
    const float radiusSquared = radius * radius;

    // Any hit grain wakes its entire composite group before detailed contact solving.
    for (const GranularParticle& particle : granular_) {
        const float reach = radius + particle.radius;
        if (particle.batchId != kNoBatch &&
            (particle.position - center).lengthSquared() <= reach * reach) {
            wakeBatch(particle.batchId);
        }
    }

    float totalWeight = 0.0f;
    for (const GranularParticle& particle : granular_) {
        const float distanceSquared = (particle.position - center).lengthSquared();
        if (distanceSquared > radiusSquared) continue;
        const float falloff = 1.0f - std::sqrt(distanceSquared) / radius;
        totalWeight += falloff * std::max(particle.mass, 0.01f);
    }
    if (totalWeight <= 1.0e-6f) return;

    // Distribute the requested impulse by radial weight; total linear momentum is conserved.
    for (GranularParticle& particle : granular_) {
        const Vec2 arm = particle.position - center;
        const float distanceSquared = arm.lengthSquared();
        if (distanceSquared > radiusSquared) continue;
        const float falloff = 1.0f - std::sqrt(distanceSquared) / radius;
        const Vec2 grainImpulse = impulse *
            (falloff * std::max(particle.mass, 0.01f) / totalWeight);
        particle.velocity += grainImpulse / std::max(particle.mass, 0.01f);
        particle.sleeping = false;
        particle.supported = false;
        const float grainInertia = std::max(
            0.5f * particle.mass * particle.radius * particle.radius, 0.01f);
        particle.angularVelocity += cross2D(arm, grainImpulse) / grainInertia;
        particle.stableTime = 0.0f;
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

void MaterialSimulation2D::insertGranularHash(std::size_t index) noexcept {
    if (index >= granular_.size()) return;
    granularGrid_.next.resize(granular_.size(), -1);
    const GranularParticle& particle = granular_[index];
    const int x = std::clamp(static_cast<int>(
        particle.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
    const int y = std::clamp(static_cast<int>(
        particle.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);
    const std::size_t cell = static_cast<std::size_t>(y * granularGrid_.width + x);
    granularGrid_.next[index] = granularGrid_.heads[cell];
    granularGrid_.heads[cell] = static_cast<int>(index);
}

void MaterialSimulation2D::insertWaterHash(std::size_t index) noexcept {
    if (index >= water_.size()) return;
    waterGrid_.next.resize(water_.size(), -1);
    const WaterParticle& particle = water_[index];
    const int x = std::clamp(static_cast<int>(
        particle.position.x / waterGrid_.cellSize), 0, waterGrid_.width - 1);
    const int y = std::clamp(static_cast<int>(
        particle.position.y / waterGrid_.cellSize), 0, waterGrid_.height - 1);
    const std::size_t cell = static_cast<std::size_t>(y * waterGrid_.width + x);
    waterGrid_.next[index] = waterGrid_.heads[cell];
    waterGrid_.heads[cell] = static_cast<int>(index);
}

void MaterialSimulation2D::invalidateBatches() noexcept {
    // Demote every batch while member indices are still valid.
    for (std::size_t i = 0; i < batches_.size(); ++i) {
        if (!batches_[i].members.empty()) {
            wakeBatch(static_cast<std::uint32_t>(i + 1U));
        }
    }
    batches_.clear();
    batchQueue_.clear();
    batchWakeQueue_.clear();
    batchVisited_.clear();
}

void MaterialSimulation2D::wakeBatch(std::uint32_t batchId) noexcept {
    if (batchId == kNoBatch) return;
    const std::size_t batchIndex = static_cast<std::size_t>(batchId - 1U);
    if (batchIndex >= batches_.size()) return;

    GranularBatch& batch = batches_[batchIndex];
    for (const std::uint32_t member : batch.members) {
        if (member >= granular_.size()) continue;
        GranularParticle& particle = granular_[member];
        if (particle.batchId != batchId) continue;

        const Vec2 arm = rotateVector(particle.batchLocalPosition, batch.angle);
        const Vec2 internalVelocity = rotateVector(particle.batchLocalVelocity, batch.angle);
        particle.position = batch.center + arm;
        particle.velocity = batch.velocity +
            Vec2{-batch.angularVelocity * arm.y, batch.angularVelocity * arm.x} +
            internalVelocity;
        particle.angle = batch.angle + particle.batchLocalAngle;
        particle.angularVelocity = batch.angularVelocity +
            particle.batchLocalAngularVelocity;
        particle.batchId = kNoBatch;
        particle.batchLocalPosition = {};
        particle.batchLocalVelocity = {};
        particle.batchLocalAngle = 0.0f;
        particle.batchLocalAngularVelocity = 0.0f;
        particle.sleeping = false;
        particle.supported = false;
        particle.stableTime = 0.0f;
    }
    batch.members.clear();
    batch.bonds.clear();
}

void MaterialSimulation2D::wakeSleepingGrainsTouchingActiveParticles() noexcept {
    for (std::size_t i = 0; i < granular_.size(); ++i) {
        const GranularParticle& active = granular_[i];
        if (active.batchId != kNoBatch || active.sleeping) continue;

        const int gx = std::clamp(static_cast<int>(
            active.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
        const int gy = std::clamp(static_cast<int>(
            active.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);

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
                    GranularParticle& other = granular_[otherIndex];
                    if (otherIndex != i && other.batchId == kNoBatch && other.sleeping) {
                        const float limit = active.radius + other.radius + 0.35f;
                        if ((active.position - other.position).lengthSquared() <
                            limit * limit) {
                            other.sleeping = false;
                            other.supported = false;
                            other.stableTime = 0.0f;
                        }
                    }
                    j = granularGrid_.next[otherIndex];
                }
            }
        }
    }
}

void MaterialSimulation2D::buildStableBatches() noexcept {
    if (granular_.size() < kMinBatchGrains) return;

    rebuildGranularHash();
    batchVisited_.assign(granular_.size(), 0U);
    batchQueue_.clear();

    for (std::size_t seed = 0; seed < granular_.size(); ++seed) {
        if (batchVisited_[seed] != 0U ||
            granular_[seed].batchId != kNoBatch ||
            granular_[seed].stableTime < 0.15f) continue;

        const Material2D material = granular_[seed].material;
        batchQueue_.clear();
        batchQueue_.push_back(static_cast<std::uint32_t>(seed));
        batchVisited_[seed] = 1U;

        for (std::size_t cursor = 0;
             cursor < batchQueue_.size() && batchQueue_.size() < kMaxBatchGrains;
             ++cursor) {
            const std::uint32_t currentIndex = batchQueue_[cursor];
            const GranularParticle& current = granular_[currentIndex];
            const int gx = std::clamp(static_cast<int>(
                current.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
            const int gy = std::clamp(static_cast<int>(
                current.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);

            for (int oy = -1; oy <= 1 && batchQueue_.size() < kMaxBatchGrains; ++oy) {
                for (int ox = -1; ox <= 1 && batchQueue_.size() < kMaxBatchGrains; ++ox) {
                    const int nx = gx + ox;
                    const int ny = gy + oy;
                    if (nx < 0 || ny < 0 ||
                        nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
                    int otherIndex = granularGrid_.heads[static_cast<std::size_t>(
                        ny * granularGrid_.width + nx)];
                    while (otherIndex >= 0 &&
                        batchQueue_.size() < kMaxBatchGrains) {
                        const std::size_t candidateIndex = static_cast<std::size_t>(otherIndex);
                        if (candidateIndex != currentIndex &&
                            batchVisited_[candidateIndex] == 0U) {
                            const GranularParticle& candidate = granular_[candidateIndex];
                            if (candidate.batchId == kNoBatch &&
                                candidate.material == material &&
                                candidate.stableTime >= 0.15f) {
                                const float contactLimit =
                                    (current.radius + candidate.radius) * 1.25f;
                                if ((current.position - candidate.position).lengthSquared() <=
                                    contactLimit * contactLimit) {
                                    batchVisited_[candidateIndex] = 1U;
                                    batchQueue_.push_back(
                                        static_cast<std::uint32_t>(candidateIndex));
                                }
                            }
                        }
                        otherIndex = granularGrid_.next[candidateIndex];
                    }
                }
            }
        }
        if (batchQueue_.size() < kMinBatchGrains) continue;

        GranularBatch batch{};
        batch.material = material;
        float weightedCos = 0.0f;
        float weightedSin = 0.0f;
        for (const std::uint32_t member : batchQueue_) {
            const GranularParticle& particle = granular_[member];
            const float mass = std::max(particle.mass, 0.01f);
            batch.mass += mass;
            batch.volume += kPi * particle.radius * particle.radius;
            batch.center += particle.position * mass;
            batch.velocity += particle.velocity * mass;
            weightedCos += std::cos(particle.angle) * mass;
            weightedSin += std::sin(particle.angle) * mass;
            batch.staticFriction += particle.staticFriction;
            batch.dynamicFriction += particle.dynamicFriction;
        }

        const float inverseMass = 1.0f / std::max(batch.mass, 0.01f);
        batch.center *= inverseMass;
        batch.velocity *= inverseMass;
        batch.momentum = batch.velocity * batch.mass;
        batch.density = batch.mass / std::max(batch.volume, 1.0e-5f);
        batch.angle = std::atan2(weightedSin, weightedCos);
        const float inverseCount = 1.0f / static_cast<float>(batchQueue_.size());
        batch.staticFriction *= inverseCount;
        batch.dynamicFriction *= inverseCount;
        batch.members = batchQueue_;

        batch.minLocalX = std::numeric_limits<float>::max();
        batch.maxLocalX = -std::numeric_limits<float>::max();
        batch.minLocalY = std::numeric_limits<float>::max();
        batch.maxLocalY = -std::numeric_limits<float>::max();
        for (const std::uint32_t member : batch.members) {
            const GranularParticle& particle = granular_[member];
            const Vec2 arm = rotateVector(particle.position - batch.center, -batch.angle);
            batch.minLocalX = std::min(batch.minLocalX, arm.x - particle.radius);
            batch.maxLocalX = std::max(batch.maxLocalX, arm.x + particle.radius);
            batch.minLocalY = std::min(batch.minLocalY, arm.y - particle.radius);
            batch.maxLocalY = std::max(batch.maxLocalY, arm.y + particle.radius);
            batch.inertia += particle.mass *
                ((particle.position - batch.center).lengthSquared() +
                 0.5f * particle.radius * particle.radius);
        }

        float angularMomentum = 0.0f;
        for (const std::uint32_t member : batch.members) {
            const GranularParticle& particle = granular_[member];
            const Vec2 arm = particle.position - batch.center;
            angularMomentum += particle.mass *
                (cross2D(arm, particle.velocity - batch.velocity) +
                 0.5f * particle.radius * particle.radius * particle.angularVelocity);
        }
        batch.angularVelocity = angularMomentum / std::max(batch.inertia, 0.01f);

        const std::uint32_t newBatchId = static_cast<std::uint32_t>(batches_.size() + 1U);
        for (const std::uint32_t member : batch.members) {
            GranularParticle& particle = granular_[member];
            const Vec2 worldArm = particle.position - batch.center;
            const Vec2 localArm = rotateVector(worldArm, -batch.angle);
            const Vec2 rigidVelocity = batch.velocity +
                Vec2{-batch.angularVelocity * worldArm.y,
                     batch.angularVelocity * worldArm.x};
            particle.batchId = newBatchId;
            particle.batchLocalPosition = localArm;
            particle.batchLocalVelocity = rotateVector(
                particle.velocity - rigidVelocity, -batch.angle);
            particle.batchLocalAngle = particle.angle - batch.angle;
            particle.batchLocalAngularVelocity =
                particle.angularVelocity - batch.angularVelocity;
            particle.sleeping = false;
        }

        // Only connected local contacts are retained; no all-pairs force evaluation
        // is performed after the batch has been formed.
        batch.bonds.reserve(batch.members.size() * 4U);
        for (std::size_t i = 0; i < batch.members.size(); ++i) {
            const GranularParticle& a = granular_[batch.members[i]];
            for (std::size_t j = i + 1U; j < batch.members.size(); ++j) {
                const GranularParticle& b = granular_[batch.members[j]];
                const float sumRadius = a.radius + b.radius;
                const float bondLimit = sumRadius * 1.38f;
                const float distanceSquared =
                    (a.position - b.position).lengthSquared();
                if (distanceSquared > bondLimit * bondLimit) continue;
                GranularBatchBond bond{};
                bond.first = static_cast<std::uint16_t>(i);
                bond.second = static_cast<std::uint16_t>(j);
                bond.restLength = std::max(std::sqrt(
                    std::max(distanceSquared, 1.0e-8f)), sumRadius * 0.72f);
                bond.stiffness = material == Material2D::Sand ? 640.0f : 880.0f;
                bond.damping = material == Material2D::Sand ? 28.0f : 42.0f;
                bond.yieldStrain = material == Material2D::Sand ? 0.075f : 0.16f;
                bond.breakStrain = material == Material2D::Sand ? 0.23f : 0.44f;
                batch.bonds.push_back(bond);
            }
        }

        if (batch.bonds.empty()) {
            for (const std::uint32_t member : batch.members) {
                GranularParticle& particle = granular_[member];
                particle.batchId = kNoBatch;
                particle.batchLocalVelocity = {};
                particle.batchLocalAngularVelocity = 0.0f;
            }
            continue;
        }
        batches_.push_back(std::move(batch));
    }
}

void MaterialSimulation2D::updateBatches(float dt) noexcept {
    for (std::size_t batchIndex = 0; batchIndex < batches_.size(); ++batchIndex) {
        GranularBatch& batch = batches_[batchIndex];
        const std::size_t memberCount = batch.members.size();
        if (memberCount < kMinBatchGrains) continue;

        std::array<Vec2, kMaxBatchGrains> dragForces{};
        Vec2 totalForce{};
        Vec2 meanAir{};
        float airSpeedSquared = 0.0f;
        float torque = 0.0f;
        float maximumTemperature = kAmbientTemperature;

        for (std::size_t localIndex = 0; localIndex < memberCount; ++localIndex) {
            const std::uint32_t member = batch.members[localIndex];
            if (member >= granular_.size()) continue;
            const GranularParticle& particle = granular_[member];
            const Vec2 arm = rotateVector(particle.batchLocalPosition, batch.angle);
            const Vec2 rotationalVelocity{
                -batch.angularVelocity * arm.y, batch.angularVelocity * arm.x};
            const Vec2 internalVelocity =
                rotateVector(particle.batchLocalVelocity, batch.angle);
            const Vec2 memberVelocity =
                batch.velocity + rotationalVelocity + internalVelocity;
            const Vec2 airVelocity = sampleAirVelocity(particle.position);
            meanAir += airVelocity;
            airSpeedSquared += airVelocity.lengthSquared();
            maximumTemperature = std::max(maximumTemperature,
                sampleAirTemperature(particle.position));

            const Vec2 relativeAir = airVelocity - memberVelocity;
            const float relativeSpeed = relativeAir.length();
            const float mass = std::max(particle.mass, 0.01f);
            const Vec2 drag = relativeAir * (0.006f * relativeSpeed * mass);
            dragForces[localIndex] = drag;
            totalForce += drag;
            torque += cross2D(arm, drag);
        }

        const float inverseCount = 1.0f / static_cast<float>(memberCount);
        meanAir *= inverseCount;
        const float meanSpeedSquared = airSpeedSquared * inverseCount;
        const float shear = std::sqrt(std::max(
            0.0f, meanSpeedSquared - meanAir.lengthSquared()));
        const Vec2 meanForce = totalForce / std::max(batch.mass, 0.01f);
        batch.shearStress = shear * std::max(batch.density, 0.1f) * 0.006f;

        if (shear > 26.0f || std::abs(meanForce.y) > 85.0f ||
            maximumTemperature > 650.0f) {
            wakeBatch(static_cast<std::uint32_t>(batchIndex + 1U));
            continue;
        }

        float accelerationX = meanForce.x;
        const float staticLimit = batch.staticFriction * kGravity * 0.55f;
        if (std::abs(accelerationX) <= staticLimit) {
            accelerationX = 0.0f;
            batch.velocity.x *= std::exp(-7.0f * dt);
        }
        else {
            const float kineticLimit = batch.dynamicFriction * kGravity * 0.42f;
            accelerationX -= std::copysign(kineticLimit, accelerationX);
        }

        const float inverseInertia = 1.0f / std::max(batch.inertia, 0.01f);
        const float angularAcceleration = torque * inverseInertia;
        if (std::abs(angularAcceleration) > 8.0f) {
            wakeBatch(static_cast<std::uint32_t>(batchIndex + 1U));
            continue;
        }

        // Subtract rigid translation and rotation; only differential loads deform members.
        for (std::size_t localIndex = 0; localIndex < memberCount; ++localIndex) {
            GranularParticle& particle = granular_[batch.members[localIndex]];
            const Vec2 arm = rotateVector(particle.batchLocalPosition, batch.angle);
            const Vec2 angularAccelerationAtArm{
                -angularAcceleration * arm.y, angularAcceleration * arm.x};
            const Vec2 memberAcceleration =
                dragForces[localIndex] / std::max(particle.mass, 0.01f);
            const Vec2 internalAcceleration =
                memberAcceleration - meanForce - angularAccelerationAtArm;
            particle.batchLocalVelocity +=
                rotateVector(internalAcceleration, -batch.angle) * dt;
        }

        std::size_t activeBonds = 0U;
        std::size_t brokenBonds = 0U;
        float maximumStrain = 0.0f;
        float compressionSum = 0.0f;
        for (GranularBatchBond& bond : batch.bonds) {
            if (!bond.active || bond.first >= memberCount || bond.second >= memberCount) {
                ++brokenBonds;
                continue;
            }
            GranularParticle& a = granular_[batch.members[bond.first]];
            GranularParticle& b = granular_[batch.members[bond.second]];
            const Vec2 delta = b.batchLocalPosition - a.batchLocalPosition;
            const float distanceSquared = delta.lengthSquared();
            if (distanceSquared <= 1.0e-10f) continue;
            const float distance = std::sqrt(distanceSquared);
            const Vec2 normal = delta / distance;
            const float extension = distance - bond.restLength;
            const float strain = extension / std::max(bond.restLength, 0.05f);
            maximumStrain = std::max(maximumStrain, std::abs(strain));
            const float relativeSpeed = yw::dot(
                b.batchLocalVelocity - a.batchLocalVelocity, normal);
            const float minimumMass = std::max(0.01f, std::min(a.mass, b.mass));
            const float forceLimit = minimumMass * 280.0f;
            const float bondForce = std::clamp(
                bond.stiffness * extension + bond.damping * relativeSpeed,
                -forceLimit, forceLimit);
            a.batchLocalVelocity +=
                normal * (bondForce / std::max(a.mass, 0.01f) * dt);
            b.batchLocalVelocity -=
                normal * (bondForce / std::max(b.mass, 0.01f) * dt);

            if (bondForce < 0.0f) compressionSum += -bondForce;
            if (strain > bond.yieldStrain) {
                bond.damage = std::min(1.0f, bond.damage +
                    (strain - bond.yieldStrain) * 7.0f * dt);
            }
            else {
                bond.damage = std::max(0.0f, bond.damage - 0.015f * dt);
            }
            if (strain > bond.breakStrain) bond.damage += 2.5f * dt;
            if (bond.damage >= 1.0f ||
                strain > bond.breakStrain * 1.55f) {
                bond.active = false;
                ++brokenBonds;
            }
            else {
                ++activeBonds;
            }
        }

        const std::size_t totalBonds = batch.bonds.size();
        batch.brokenBondRatio = totalBonds == 0U ? 1.0f :
            static_cast<float>(brokenBonds) / static_cast<float>(totalBonds);
        batch.pressure = compressionSum /
            std::max(batch.volume * static_cast<float>(std::max<std::size_t>(activeBonds, 1U)),
                     1.0e-4f);
        batch.damage = std::max(batch.brokenBondRatio, maximumStrain);

        const float fractureLimit = batch.material == Material2D::Sand ? 0.18f : 0.30f;
        const float strainLimit = batch.material == Material2D::Sand ? 0.38f : 0.62f;
        if (activeBonds == 0U || batch.brokenBondRatio > fractureLimit ||
            maximumStrain > strainLimit) {
            wakeBatch(static_cast<std::uint32_t>(batchIndex + 1U));
            continue;
        }

        // Integrate a bounded sparse contact fabric, not an all-pairs granular DEM.
        Vec2 localCenter{};
        Vec2 localMeanVelocity{};
        float localAngularMomentum = 0.0f;
        float localInertia = 0.0f;
        for (const std::uint32_t member : batch.members) {
            GranularParticle& particle = granular_[member];
            particle.batchLocalVelocity *= std::exp(-0.55f * dt);
            const float localSpeed = particle.batchLocalVelocity.length();
            if (localSpeed > 85.0f) {
                particle.batchLocalVelocity *= 85.0f / localSpeed;
            }
            particle.batchLocalAngularVelocity *= std::exp(-1.1f * dt);
            particle.batchLocalPosition += particle.batchLocalVelocity * dt;
            particle.batchLocalAngle += particle.batchLocalAngularVelocity * dt;
            const float mass = std::max(particle.mass, 0.01f);
            localCenter += particle.batchLocalPosition * mass;
            localMeanVelocity += particle.batchLocalVelocity * mass;
        }

        const float inverseMass = 1.0f / std::max(batch.mass, 0.01f);
        localCenter *= inverseMass;
        localMeanVelocity *= inverseMass;
        for (const std::uint32_t member : batch.members) {
            GranularParticle& particle = granular_[member];
            particle.batchLocalPosition -= localCenter;
            particle.batchLocalVelocity -= localMeanVelocity;
            const float mass = std::max(particle.mass, 0.01f);
            localAngularMomentum += mass * (
                cross2D(particle.batchLocalPosition, particle.batchLocalVelocity) +
                0.5f * particle.radius * particle.radius *
                    particle.batchLocalAngularVelocity);
            localInertia += mass * (particle.batchLocalPosition.lengthSquared() +
                0.5f * particle.radius * particle.radius);
        }
        batch.inertia = std::max(localInertia, 0.01f);
        if (localInertia > 1.0e-5f) {
            const float internalAngularVelocity = localAngularMomentum / localInertia;
            batch.angularVelocity += internalAngularVelocity;
            for (const std::uint32_t member : batch.members) {
                GranularParticle& particle = granular_[member];
                const Vec2 arm = particle.batchLocalPosition;
                particle.batchLocalVelocity -= Vec2{
                    -internalAngularVelocity * arm.y,
                    internalAngularVelocity * arm.x};
                particle.batchLocalAngularVelocity -= internalAngularVelocity;
            }
        }

        batch.velocity.x += accelerationX * dt;
        batch.angularVelocity += angularAcceleration * dt;
        batch.angularVelocity *= std::exp(-2.5f * dt);
        batch.center += batch.velocity * dt;
        batch.angle += batch.angularVelocity * dt;
        batch.momentum = batch.velocity * batch.mass;

        bool reachedBoundary = false;
        for (const std::uint32_t member : batch.members) {
            GranularParticle& particle = granular_[member];
            const Vec2 arm = rotateVector(particle.batchLocalPosition, batch.angle);
            const Vec2 internalVelocity =
                rotateVector(particle.batchLocalVelocity, batch.angle);
            particle.position = batch.center + arm;
            particle.velocity = batch.velocity +
                Vec2{-batch.angularVelocity * arm.y, batch.angularVelocity * arm.x} +
                internalVelocity;
            particle.angle = batch.angle + particle.batchLocalAngle;
            particle.angularVelocity = batch.angularVelocity +
                particle.batchLocalAngularVelocity;
            if (particle.position.x < particle.radius + 6.0f ||
                particle.position.x > static_cast<float>(settings_.width) - particle.radius - 6.0f ||
                particle.position.y < particle.radius + 6.0f ||
                particle.position.y > static_cast<float>(settings_.height) - particle.radius - 12.0f) {
                reachedBoundary = true;
            }
        }
        if (reachedBoundary || batch.velocity.length() > 120.0f ||
            std::abs(batch.angularVelocity) > 7.0f) {
            wakeBatch(static_cast<std::uint32_t>(batchIndex + 1U));
        }
    }
}

void MaterialSimulation2D::wakeBatchesTouchingActiveParticles() noexcept {
    // No composite groups means there is nothing to wake. Avoid scanning every
    // active grain's 3x3 neighborhood in the common fully-DEM state.
    if (batches_.empty() || std::none_of(
        batches_.begin(), batches_.end(),
        [](const GranularBatch& cluster) { return !cluster.members.empty(); })) {
        return;
    }

    bool wokeAny = false;
    for (std::size_t i = 0; i < granular_.size(); ++i) {
        const GranularParticle& active = granular_[i];
        if (active.batchId != kNoBatch) continue;

        const int gx = std::clamp(static_cast<int>(
            active.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
        const int gy = std::clamp(static_cast<int>(
            active.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);
        for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
                const int nx = gx + ox;
                const int ny = gy + oy;
                if (nx < 0 || ny < 0 ||
                    nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
                int j = granularGrid_.heads[static_cast<std::size_t>(
                    ny * granularGrid_.width + nx)];
                while (j >= 0) {
                    const GranularParticle& other = granular_[static_cast<std::size_t>(j)];
                    if (other.batchId != kNoBatch) {
                        const float limit = active.radius + other.radius + 0.25f;
                        if ((active.position - other.position).lengthSquared() < limit * limit) {
                            const std::uint32_t batchId = other.batchId;
                            wakeBatch(batchId);
                            wokeAny = true;
                        }
                    }
                    j = granularGrid_.next[static_cast<std::size_t>(j)];
                }
            }
        }
    }
    if (wokeAny) rebuildGranularHash();

    // Composite proxies are cheap only while separated. A moving proxy that reaches
    // another proxy wakes both groups so their actual grain contacts are solved by DEM.
    batchWakeQueue_.clear();
    for (std::size_t clusterIndex = 0; clusterIndex < batches_.size(); ++clusterIndex) {
        const GranularBatch& cluster = batches_[clusterIndex];
        if (cluster.members.empty() ||
            (cluster.velocity.lengthSquared() < 0.25f &&
             std::abs(cluster.angularVelocity) < 0.10f)) continue;

        const std::uint32_t batchId = static_cast<std::uint32_t>(clusterIndex + 1U);
        bool foundContact = false;
        for (const std::uint32_t member : cluster.members) {
            const GranularParticle& grain = granular_[member];
            const int gx = std::clamp(static_cast<int>(
                grain.position.x / granularGrid_.cellSize), 0, granularGrid_.width - 1);
            const int gy = std::clamp(static_cast<int>(
                grain.position.y / granularGrid_.cellSize), 0, granularGrid_.height - 1);

            for (int oy = -1; oy <= 1 && !foundContact; ++oy) {
                for (int ox = -1; ox <= 1 && !foundContact; ++ox) {
                    const int nx = gx + ox;
                    const int ny = gy + oy;
                    if (nx < 0 || ny < 0 ||
                        nx >= granularGrid_.width || ny >= granularGrid_.height) continue;
                    int j = granularGrid_.heads[static_cast<std::size_t>(
                        ny * granularGrid_.width + nx)];
                    while (j >= 0) {
                        const GranularParticle& other = granular_[static_cast<std::size_t>(j)];
                        if (other.batchId != kNoBatch &&
                            other.batchId != batchId) {
                            const float limit = grain.radius + other.radius + 0.25f;
                            if ((grain.position - other.position).lengthSquared() <
                                limit * limit) {
                                batchWakeQueue_.push_back(batchId);
                                batchWakeQueue_.push_back(other.batchId);
                                foundContact = true;
                                break;
                            }
                        }
                        j = granularGrid_.next[static_cast<std::size_t>(j)];
                    }
                }
            }
            if (foundContact) break;
        }
    }

    if (!batchWakeQueue_.empty()) {
        std::sort(batchWakeQueue_.begin(), batchWakeQueue_.end());
        batchWakeQueue_.erase(
            std::unique(batchWakeQueue_.begin(), batchWakeQueue_.end()),
            batchWakeQueue_.end());
        for (const std::uint32_t batchId : batchWakeQueue_) {
            wakeBatch(batchId);
        }
        rebuildGranularHash();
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
        waterCorrections_.resize(water_.size());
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
            waterCorrections_[i] = correction;
        }

        for (std::size_t i = 0; i < water_.size(); ++i) {
            WaterParticle& particle = water_[i];
            particle.position += waterCorrections_[i];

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
        updateBatches(subDt);
        float maxActiveSpeedSquared = 0.0f;

        // Gravity, drag, buoyancy and rolling resistance are evaluated only for DEM-active grains.
        for (GranularParticle& particle : granular_) {
            if (particle.batchId != kNoBatch) continue;
            if (particle.sleeping) {
                // Sleeping grains wake when local air flow or heat is strong enough.
                const Vec2 localAir = sampleAirVelocity(particle.position);
                if (localAir.lengthSquared() < 1600.0f &&
                    sampleAirTemperature(particle.position) < 600.0f) {
                    continue;
                }
                particle.sleeping = false;
                particle.supported = false;
                particle.stableTime = 0.0f;
            }
            particle.supported = false;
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
            maxActiveSpeedSquared = std::max(
                maxActiveSpeedSquared, particle.velocity.lengthSquared());
        }

        // Quiet granular beds need fewer solver passes. Fast impacts receive extra contact
        // iterations so accuracy is concentrated where motion demands it.
        const int contactIterations = maxActiveSpeedSquared > 22500.0f ? 4 : 2;
        for (int iteration = 0; iteration < contactIterations; ++iteration) {
            rebuildGranularHash();
            wakeSleepingGrainsTouchingActiveParticles();
            wakeBatchesTouchingActiveParticles();
            for (std::size_t i = 0; i < granular_.size(); ++i) {
                GranularParticle& a = granular_[i];
                if (a.batchId != kNoBatch || a.sleeping) continue;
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
                            if (otherIndex > i &&
                                granular_[otherIndex].batchId == kNoBatch &&
                                !granular_[otherIndex].sleeping) {
                                GranularParticle& b = granular_[otherIndex];
                                const Vec2 delta = b.position - a.position;
                                const float distanceSquared = delta.lengthSquared();
                                const float sumRadius = a.radius + b.radius;
                                const bool hasCohesion = a.cohesion > 0.0f && b.cohesion > 0.0f;
                                const float interactionRadius = sumRadius +
                                    (hasCohesion ? cohesionRange : 0.0f);

                                // Most spatial-hash neighbors are not close enough to touch.
                                // Reject them by squared distance and avoid an expensive sqrt.
                                if (distanceSquared < interactionRadius * interactionRadius) {
                                    const float distance = std::sqrt(
                                        std::max(distanceSquared, 1.0e-8f));
                                    const Vec2 normal = distance > 1.0e-4f
                                        ? delta / distance : Vec2{1.0f, 0.0f};
                                    const float gap = distance - sumRadius;

                                    if (gap < 0.0f) {
                                        if (normal.y > 0.55f) a.supported = true;
                                        else if (normal.y < -0.55f) b.supported = true;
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
                                    else if (hasCohesion && gap < cohesionRange) {
                                        const float strength = std::min(a.cohesion, b.cohesion);
                                        const float attraction = strength *
                                            (1.0f - gap / cohesionRange) * subDt * 0.025f;
                                        a.velocity += normal * (attraction / std::max(a.mass, 1.0f));
                                        b.velocity -= normal * (attraction / std::max(b.mass, 1.0f));
                                    }
                                }
                            }
                            j = granularGrid_.next[otherIndex];
                        }
                    }
                }
            }

            // Collision against container walls, only for DEM-active grains.
            for (GranularParticle& particle : granular_) {
                if (particle.batchId != kNoBatch || particle.sleeping) continue;
                const float floor = static_cast<float>(settings_.height) -
                    particle.radius - 12.0f;
                const float right = static_cast<float>(settings_.width) -
                    particle.radius - 6.0f;
                const float left = particle.radius + 6.0f;
                if (particle.position.y > floor) {
                    particle.position.y = floor;
                    particle.supported = true;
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

    // Only supported, nearly motionless grains may sleep. This keeps free-falling
    // grains active while allowing settled beds to leave the DEM contact solver.
    for (GranularParticle& particle : granular_) {
        if (particle.batchId == kNoBatch && !particle.sleeping) {
            if (particle.supported &&
                particle.velocity.lengthSquared() < 9.0f &&
                std::abs(particle.angularVelocity) < 0.5f) {
                particle.stableTime = std::min(2.0f, particle.stableTime + dt);
                if (particle.stableTime >= 0.40f) {
                    particle.sleeping = true;
                    particle.velocity = {};
                    particle.angularVelocity = 0.0f;
                }
            }
            else {
                particle.stableTime = 0.0f;
            }
        }
    }
    // Keep the spatial index synchronized for subsequent paint queries.
    rebuildGranularHash();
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
                        if (grain.batchId != kNoBatch) {
                            wakeBatch(grain.batchId);
                        }
                        if (grain.sleeping) {
                            grain.sleeping = false;
                            grain.supported = false;
                            grain.stableTime = 0.0f;
                        }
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
    // Fluid-solid corrections move grains and fluid; refresh both hashes once per frame.
    rebuildGranularHash();
    rebuildWaterHash();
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
        if (((ticks_ + flame.seed) % 5U) == 0U) {
            spawnVisualEffect(flame.position + Vec2{randomRange(-2.0f,2.0f),2.0f},
                flame.velocity*0.12f+Vec2{randomRange(-7.0f,7.0f),-20.0f},true,1);
        }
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

void MaterialSimulation2D::spawnVisualEffect(
    Vec2 position, Vec2 velocity, bool smoke, int amount) noexcept {
    constexpr std::size_t maxEffects = 1800U;
    amount = std::clamp(amount,1,12);
    for (int i = 0; i < amount && visualEffects_.size() < maxEffects; ++i) {
        VisualEffectParticle effect{};
        effect.position = position + Vec2{randomRange(-5.0f,5.0f),randomRange(-3.0f,3.0f)};
        effect.velocity = velocity + Vec2{randomRange(-24.0f,24.0f),
            randomRange(smoke ? -28.0f : -55.0f,smoke ? 8.0f : -8.0f)};
        effect.age = 0.0f;
        effect.lifetime = smoke ? randomRange(1.7f,3.2f) : randomRange(0.75f,1.8f);
        effect.radius = smoke ? randomRange(4.0f,9.0f) : randomRange(2.0f,5.0f);
        effect.opacity = smoke ? randomRange(0.14f,0.28f) : randomRange(0.22f,0.48f);
        effect.seed = randomNext();
        effect.smoke = smoke;
        visualEffects_.push_back(effect);
    }
}

void MaterialSimulation2D::updateVisualEffects(float dt) noexcept {
    for (std::size_t i = 0; i < visualEffects_.size();) {
        VisualEffectParticle& effect = visualEffects_[i];
        effect.age += dt;
        if (effect.age >= effect.lifetime ||
            !inside(effect.position.x,effect.position.y,-40.0f)) {
            visualEffects_[i] = visualEffects_.back();
            visualEffects_.pop_back();
            continue;
        }
        const Vec2 air = sampleAirVelocity(effect.position);
        const float rise = effect.smoke ? -34.0f : -17.0f;
        effect.velocity += (air*(effect.smoke?0.52f:0.68f)+
            Vec2{randomRange(-9.0f,9.0f),rise})*dt;
        effect.velocity *= effect.smoke ? 0.992f : 0.985f;
        effect.position += effect.velocity*dt;
        effect.radius += dt*(effect.smoke?3.8f:1.7f);
        ++i;
    }
}

void MaterialSimulation2D::renderVisualEffects(
    std::vector<std::uint32_t>& pixels) const noexcept {
    for (const VisualEffectParticle& effect : visualEffects_) {
        const float remaining = std::clamp(
            1.0f-effect.age/std::max(effect.lifetime,0.01f),0.0f,1.0f);
        const float pulse = 0.82f+0.18f*std::sin(
            effect.age*(effect.smoke?3.1f:6.2f)+static_cast<float>(effect.seed%100U));
        const float alpha = effect.opacity*remaining*pulse;
        if (effect.smoke) {
            drawSoftDisc(pixels,effect.position+Vec2{2.0f,1.0f},
                effect.radius*1.25f,rgba(49,48,45,byte(alpha*75.0f)),3.6f);
            drawSoftDisc(pixels,effect.position,effect.radius,
                rgba(111,105,95,byte(alpha*105.0f)),3.0f);
            drawSoftDisc(pixels,effect.position+Vec2{-2.0f,-1.0f},
                effect.radius*0.56f,rgba(170,163,151,byte(alpha*72.0f)),2.0f);
        } else {
            drawSoftDisc(pixels,effect.position+Vec2{1.0f,1.5f},
                effect.radius*1.32f,rgba(105,75,43,byte(alpha*85.0f)),2.7f);
            drawSoftDisc(pixels,effect.position,effect.radius,
                rgba(205,174,119,byte(alpha*115.0f)),2.1f);
            if ((effect.seed&3U)==0U) {
                drawSoftDisc(pixels,effect.position+Vec2{-1.0f,-1.0f},
                    effect.radius*0.38f,rgba(232,211,169,byte(alpha*85.0f)),1.6f);
            }
        }
    }
}

void MaterialSimulation2D::update(float deltaSeconds) noexcept {
    if (!std::isfinite(deltaSeconds) || deltaSeconds <= 0.0f) return;
    accumulator_ += std::min(deltaSeconds, 0.05f);
    constexpr float simulationStep = 1.0f / 60.0f;
    using ProfileClock = std::chrono::steady_clock;

    lastAirMilliseconds_ = 0.0f;
    lastWaterMilliseconds_ = 0.0f;
    lastGranularMilliseconds_ = 0.0f;
    lastCouplingMilliseconds_ = 0.0f;

    int updates = 0;
    while (accumulator_ + 1.0e-6f >= simulationStep && updates < 3) {
        auto phaseStart = ProfileClock::now();
        updateAir(simulationStep);
        lastAirMilliseconds_ += std::chrono::duration<float, std::milli>(
            ProfileClock::now() - phaseStart).count();

        phaseStart = ProfileClock::now();
        updateWater(simulationStep);
        lastWaterMilliseconds_ += std::chrono::duration<float, std::milli>(
            ProfileClock::now() - phaseStart).count();

        phaseStart = ProfileClock::now();
        updateGranular(simulationStep);
        lastGranularMilliseconds_ += std::chrono::duration<float, std::milli>(
            ProfileClock::now() - phaseStart).count();

        phaseStart = ProfileClock::now();
        coupleWaterAndGranular(simulationStep);
        updateFlames(simulationStep);
        updateVisualEffects(simulationStep);
        updateThermal(simulationStep);
        if ((ticks_ + 1U) % 30U == 0U) {
            // Batch DEM disabled during sand visual preview.
        }
        lastCouplingMilliseconds_ += std::chrono::duration<float, std::milli>(
            ProfileClock::now() - phaseStart).count();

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
std::size_t MaterialSimulation2D::batchCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        batches_.begin(), batches_.end(),
        [](const GranularBatch& batch) { return !batch.members.empty(); }));
}

std::size_t MaterialSimulation2D::batchedGrainCount() const noexcept {
    std::size_t result = 0;
    for (const GranularBatch& batch : batches_) result += batch.members.size();
    return result;
}

std::size_t MaterialSimulation2D::activeDemGrainCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        granular_.begin(), granular_.end(),
        [](const GranularParticle& particle) {
            return particle.batchId == kNoBatch && !particle.sleeping;
        }));
}

std::size_t MaterialSimulation2D::batchBondCount() const noexcept {
    std::size_t result = 0;
    for (const GranularBatch& batch : batches_) {
        result += static_cast<std::size_t>(std::count_if(
            batch.bonds.begin(), batch.bonds.end(),
            [](const GranularBatchBond& bond) { return bond.active; }));
    }
    return result;
}

float MaterialSimulation2D::totalGranularMass() const noexcept {
    float result = 0.0f;
    for (const GranularParticle& particle : granular_) result += particle.mass;
    return result;
}

float MaterialSimulation2D::totalGranularVolume() const noexcept {
    float result = 0.0f;
    for (const GranularParticle& particle : granular_) {
        result += kPi * particle.radius * particle.radius;
    }
    return result;
}

Vec2 MaterialSimulation2D::totalGranularMomentum() const noexcept {
    Vec2 result{};
    for (const GranularParticle& particle : granular_) {
        result += particle.velocity * particle.mass;
    }
    return result;
}

std::size_t MaterialSimulation2D::clusterCount() const noexcept {
    return batchCount();
}

std::size_t MaterialSimulation2D::compositeGrainCount() const noexcept {
    return batchedGrainCount();
}

std::size_t MaterialSimulation2D::stableCandidateCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        granular_.begin(), granular_.end(),
        [](const GranularParticle& particle) {
            return particle.stableTime >= 0.15f;
        }));
}

std::size_t MaterialSimulation2D::sleepingGrainCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        granular_.begin(), granular_.end(),
        [](const GranularParticle& particle) { return particle.sleeping; }));
}

int MaterialSimulation2D::height() const noexcept { return settings_.height; }
std::uint64_t MaterialSimulation2D::tickCount() const noexcept { return ticks_; }
float MaterialSimulation2D::averageWaterDensity() const noexcept { return waterDensityAverage_; }
float MaterialSimulation2D::averageAirSpeed() const noexcept { return airSpeedAverage_; }
float MaterialSimulation2D::lastAirMilliseconds() const noexcept { return lastAirMilliseconds_; }
float MaterialSimulation2D::lastWaterMilliseconds() const noexcept { return lastWaterMilliseconds_; }
float MaterialSimulation2D::lastGranularMilliseconds() const noexcept { return lastGranularMilliseconds_; }
float MaterialSimulation2D::lastCouplingMilliseconds() const noexcept { return lastCouplingMilliseconds_; }
float MaterialSimulation2D::lastRenderMilliseconds() const noexcept { return lastRenderMilliseconds_; }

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

void MaterialSimulation2D::drawIrregularGrain(
    std::vector<std::uint32_t>& pixels,
    const GranularParticle& particle) const noexcept {
    constexpr std::size_t vertexCount = 9U;
    constexpr float tileSize = 320.0f;
    const bool isSand = particle.material == Material2D::Sand;
    const float visualRadius = particle.radius*(isSand?1.22f:1.08f);
    const float radiusY = visualRadius*(isSand?0.84f:1.04f);
    const float cosine = std::cos(particle.angle);
    const float sine = std::sin(particle.angle);
    const CpuSandMaterial* material =
        isSand ? sandTextureLibrary().choose(particle.seed) : nullptr;

    std::array<Vec2,vertexCount> vertices{};
    for (std::size_t i=0;i<vertexCount;++i) {
        const Vec2 local=particle.shapeLocal[i];
        vertices[i]={particle.position.x+local.x*cosine-local.y*sine,
                     particle.position.y+local.x*sine+local.y*cosine};
    }
    float minY=vertices[0].y, maxY=vertices[0].y;
    for(std::size_t i=1;i<vertexCount;++i){
        minY=std::min(minY,vertices[i].y);
        maxY=std::max(maxY,vertices[i].y);
    }
    const int top=std::max(0,static_cast<int>(std::floor(minY)));
    const int bottom=std::min(settings_.height-1,static_cast<int>(std::ceil(maxY)));
    const int variation=static_cast<int>(particle.seed%13U)-6;
    const int baseR=isSand?220+variation:119+variation;
    const int baseG=isSand?185+variation:82+variation;
    const int baseB=isSand?120+variation:48+variation;

    if(isSand){
        drawSoftDisc(pixels,particle.position+Vec2{0.8f,1.2f},
            visualRadius*0.90f,rgba(65,43,24,44),1.25f);
    }

    for(int y=top;y<=bottom;++y){
        const float scanY=static_cast<float>(y)+0.5f;
        float left=std::numeric_limits<float>::max();
        float right=-std::numeric_limits<float>::max();
        for(std::size_t i=0;i<vertexCount;++i){
            const Vec2 a=vertices[i], b=vertices[(i+1U)%vertexCount];
            const bool crosses=(a.y<=scanY&&b.y>scanY)||(b.y<=scanY&&a.y>scanY);
            if(!crosses) continue;
            const float t=(scanY-a.y)/(b.y-a.y);
            const float x=a.x+(b.x-a.x)*t;
            left=std::min(left,x); right=std::max(right,x);
        }
        if(left>right) continue;
        const int firstX=std::max(0,static_cast<int>(std::ceil(left-0.5f)));
        const int lastX=std::min(settings_.width-1,static_cast<int>(std::floor(right-0.5f)));
        for(int x=firstX;x<=lastX;++x){
            const float nx=(static_cast<float>(x)+0.5f-particle.position.x)/
                std::max(visualRadius,0.1f);
            const float ny=(scanY-particle.position.y)/std::max(radiusY,0.1f);
            float red=static_cast<float>(baseR);
            float green=static_cast<float>(baseG);
            float blue=static_cast<float>(baseB);
            float lighting=std::clamp(0.94f-0.13f*nx+0.16f*-ny,0.68f,1.19f);
            if(material!=nullptr&&material->albedo.valid()){
                const float u=(particle.position.x+nx*visualRadius*0.7f)/tileSize;
                const float v=(particle.position.y+ny*visualRadius*0.7f)/tileSize;
                const auto albedo=material->albedo.sample(u,v);
                red=static_cast<float>(albedo[0]);
                green=static_cast<float>(albedo[1]);
                blue=static_cast<float>(albedo[2]);
                if(material->normal.valid()){
                    const auto n=material->normal.sample(u,v);
                    const float nX=(static_cast<float>(n[0])-127.5f)/127.5f;
                    const float nY=(static_cast<float>(n[1])-127.5f)/127.5f;
                    const float nZ=std::max(0.08f,(static_cast<float>(n[2])-127.5f)/127.5f);
                    const float lambert=std::max(0.0f,nX*(-0.36f)+nY*(-0.50f)+nZ*0.79f);
                    lighting*=0.70f+0.43f*lambert;
                }
                if(material->ao.valid()){
                    const auto ao=material->ao.sample(u,v);
                    lighting*=0.78f+0.22f*(static_cast<float>(ao[0])/255.0f);
                }
                if(material->height.valid()){
                    const auto h=material->height.sample(u,v);
                    lighting*=0.92f+0.16f*(static_cast<float>(h[0])/255.0f);
                }
                if(material->roughness.valid()){
                    const auto rough=material->roughness.sample(u,v);
                    const float smoothness=1.0f-static_cast<float>(rough[0])/255.0f;
                    const float highlight=std::pow(std::clamp(0.62f-0.20f*nx+0.18f*-ny,0.0f,1.0f),10.0f);
                    lighting+=highlight*smoothness*0.10f;
                }
            }
            lighting*=std::clamp(0.97f-0.10f*nx+0.12f*-ny,0.78f,1.10f);
            const std::size_t index=static_cast<std::size_t>(y)*
                static_cast<std::size_t>(settings_.width)+static_cast<std::size_t>(x);
            pixels[index]=rgba(byte(red*lighting),byte(green*lighting),byte(blue*lighting),255);
        }
    }
    if(particle.temperature>500.0f){
        const float heat=std::clamp((particle.temperature-500.0f)/900.0f,0.0f,0.55f);
        drawSoftDisc(pixels,particle.position,visualRadius*1.15f,
            rgba(255,105,20,byte(heat*115.0f)),0.8f);
    }
}

void MaterialSimulation2D::renderGranular(
    std::vector<std::uint32_t>& pixels) const noexcept {
    for (const GranularParticle& particle : granular_) {
        drawIrregularGrain(pixels, particle);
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
    renderVisualEffects(pixels_);
    renderAir(pixels_);
    renderDirty_ = false;
}

const std::vector<std::uint32_t>& MaterialSimulation2D::renderPixels() noexcept {
    if (renderDirty_) {
        const auto renderStart = std::chrono::steady_clock::now();
        rebuildRenderPixels();
        lastRenderMilliseconds_ = std::chrono::duration<float, std::milli>(
            std::chrono::steady_clock::now() - renderStart).count();
    }
    return pixels_;
}

} // namespace yw::simulation
