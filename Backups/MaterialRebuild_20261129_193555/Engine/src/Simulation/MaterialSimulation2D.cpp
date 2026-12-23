#include "YourWorld/Simulation/MaterialSimulation2D.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace yw::simulation {
namespace {
constexpr float kSimulationStep = 1.0f / 60.0f;

[[nodiscard]] std::uint32_t packRgba(
    std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a = 255) noexcept {
    // SDL_PIXELFORMAT_RGBA32 is byte ordered RGBA on every platform.
    return static_cast<std::uint32_t>(r) |
        (static_cast<std::uint32_t>(g) << 8U) |
        (static_cast<std::uint32_t>(b) << 16U) |
        (static_cast<std::uint32_t>(a) << 24U);
}

[[nodiscard]] std::uint8_t clampByte(int value) noexcept {
    return static_cast<std::uint8_t>(std::clamp(value, 0, 255));
}
} // namespace

MaterialSimulation2D::MaterialSimulation2D()
    : MaterialSimulation2D(Settings{}) {
}

MaterialSimulation2D::MaterialSimulation2D(const Settings& settings)
    : settings_(settings) {
    settings_.width = std::clamp(settings_.width, 32, 1024);
    settings_.height = std::clamp(settings_.height, 32, 768);
    settings_.waterSpread = std::clamp(settings_.waterSpread, 1, 16);
    const auto cellCount = static_cast<std::size_t>(settings_.width) *
        static_cast<std::size_t>(settings_.height);
    cells_.resize(cellCount);
    updated_.resize(cellCount);
    windX_.resize(cellCount);
    windY_.resize(cellCount);
    pixels_.resize(cellCount);
    rebuildRenderPixels();
}

void MaterialSimulation2D::clear() noexcept {
    std::fill(cells_.begin(), cells_.end(), Cell{});
    std::fill(windX_.begin(), windX_.end(), std::int8_t{0});
    std::fill(windY_.begin(), windY_.end(), std::int8_t{0});
    std::fill(updated_.begin(), updated_.end(), std::uint8_t{0});
    ticks_ = 0;
    accumulator_ = 0.0f;
    renderDirty_ = true;
}

std::size_t MaterialSimulation2D::indexOf(int x, int y) const noexcept {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(settings_.width) +
        static_cast<std::size_t>(x);
}

bool MaterialSimulation2D::inside(int x, int y) const noexcept {
    return x >= 0 && y >= 0 && x < settings_.width && y < settings_.height;
}

std::uint32_t MaterialSimulation2D::randomNext() noexcept {
    // Small deterministic xorshift generator: no heap allocations or platform RNG dependency.
    randomState_ ^= randomState_ << 13U;
    randomState_ ^= randomState_ >> 17U;
    randomState_ ^= randomState_ << 5U;
    return randomState_;
}

int MaterialSimulation2D::randomRange(int minimum, int maximum) noexcept {
    if (maximum <= minimum) return minimum;
    const auto span = static_cast<std::uint32_t>(maximum - minimum + 1);
    return minimum + static_cast<int>(randomNext() % span);
}

void MaterialSimulation2D::paintCircle(
    int centerX, int centerY, int radius, Material2D material) noexcept {
    radius = std::clamp(radius, 1, 48);
    const int radiusSquared = radius * radius;
    for (int y = std::max(0, centerY - radius);
         y <= std::min(settings_.height - 1, centerY + radius); ++y) {
        for (int x = std::max(0, centerX - radius);
             x <= std::min(settings_.width - 1, centerX + radius); ++x) {
            const int dx = x - centerX;
            const int dy = y - centerY;
            if (dx * dx + dy * dy > radiusSquared) continue;

            Cell& cell = cells_[indexOf(x, y)];
            cell.material = material;
            cell.variation = static_cast<std::uint8_t>(randomRange(0, 31));
            cell.life = material == Material2D::Fire
                ? static_cast<std::uint8_t>(randomRange(130, 260)) : 0;
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::applyWindLine(
    int fromX, int fromY, int toX, int toY, int radius, float strength) noexcept {
    radius = std::clamp(radius, 1, 32);
    if (!std::isfinite(strength)) return;

    const float dx = static_cast<float>(toX - fromX);
    const float dy = static_cast<float>(toY - fromY);
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 0.25f) return;

    const float scale = std::clamp(strength, 0.1f, 3.0f) * 22.0f;
    const int impulseX = std::clamp(static_cast<int>(std::lround((dx / length) * scale)), -48, 48);
    const int impulseY = std::clamp(static_cast<int>(std::lround((dy / length) * scale)), -48, 48);
    const int segments = std::max(1, static_cast<int>(std::ceil(length * 1.5f)));

    for (int segment = 0; segment <= segments; ++segment) {
        const float t = static_cast<float>(segment) / static_cast<float>(segments);
        const int cx = static_cast<int>(std::lround(
            static_cast<float>(fromX) + dx * t));
        const int cy = static_cast<int>(std::lround(
            static_cast<float>(fromY) + dy * t));

        for (int y = std::max(0, cy - radius);
             y <= std::min(settings_.height - 1, cy + radius); ++y) {
            for (int x = std::max(0, cx - radius);
                 x <= std::min(settings_.width - 1, cx + radius); ++x) {
                const int ox = x - cx;
                const int oy = y - cy;
                if (ox * ox + oy * oy > radius * radius) continue;
                const std::size_t index = indexOf(x, y);
                windX_[index] = static_cast<std::int8_t>(std::clamp(
                    static_cast<int>(windX_[index]) + impulseX, -64, 64));
                windY_[index] = static_cast<std::int8_t>(std::clamp(
                    static_cast<int>(windY_[index]) + impulseY, -64, 64));
            }
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::moveCell(int fromX, int fromY, int toX, int toY) noexcept {
    if (!inside(fromX, fromY) || !inside(toX, toY)) return;
    const std::size_t from = indexOf(fromX, fromY);
    const std::size_t to = indexOf(toX, toY);
    std::swap(cells_[from], cells_[to]);
    updated_[from] = 1;
    updated_[to] = 1;
    renderDirty_ = true;
}

void MaterialSimulation2D::updateSand(int x, int y) noexcept {
    const std::size_t currentIndex = indexOf(x, y);
    const int wind = static_cast<int>(windX_[currentIndex]);
    const int firstDirection = wind > 3 ? 1 : (wind < -3 ? -1 : randomRange(0, 1) == 0 ? -1 : 1);
    const int directions[2] = {firstDirection, -firstDirection};

    const auto canDisplace = [this](int tx, int ty) {
        if (!inside(tx, ty)) return false;
        const Material2D target = cells_[indexOf(tx, ty)].material;
        return target == Material2D::Empty || target == Material2D::Water;
    };

    if (canDisplace(x, y + 1)) {
        moveCell(x, y, x, y + 1);
        return;
    }

    for (int direction : directions) {
        if (canDisplace(x + direction, y + 1)) {
            moveCell(x, y, x + direction, y + 1);
            return;
        }
    }

    if (std::abs(wind) > 7 && randomRange(0, 100) < std::min(75, std::abs(wind))) {
        for (int direction : directions) {
            if (canDisplace(x + direction, y)) {
                moveCell(x, y, x + direction, y);
                return;
            }
        }
    }
}

void MaterialSimulation2D::updateWater(int x, int y) noexcept {
    const std::size_t currentIndex = indexOf(x, y);
    const int wind = static_cast<int>(windX_[currentIndex]);
    const int firstDirection = wind > 3 ? 1 : (wind < -3 ? -1 : randomRange(0, 1) == 0 ? -1 : 1);
    const int directions[2] = {firstDirection, -firstDirection};

    const auto isEmpty = [this](int tx, int ty) {
        return inside(tx, ty) && cells_[indexOf(tx, ty)].material == Material2D::Empty;
    };

    if (isEmpty(x, y + 1)) {
        moveCell(x, y, x, y + 1);
        return;
    }

    for (int direction : directions) {
        if (isEmpty(x + direction, y + 1)) {
            moveCell(x, y, x + direction, y + 1);
            return;
        }
    }

    // Water seeks nearby free space, but advances one cell per tick for stable flow.
    for (int direction : directions) {
        if (!isEmpty(x + direction, y)) continue;
        bool hasRoom = false;
        for (int distance = 1; distance <= settings_.waterSpread; ++distance) {
            const int tx = x + direction * distance;
            if (!inside(tx, y)) break;
            if (cells_[indexOf(tx, y)].material == Material2D::Empty) {
                hasRoom = true;
                break;
            }
        }
        if (hasRoom && randomRange(0, 100) < 72) {
            moveCell(x, y, x + direction, y);
            return;
        }
    }

    // Gentle vertical wind can lift or press water only when there is open space.
    const int verticalWind = static_cast<int>(windY_[currentIndex]);
    if (verticalWind < -12 && isEmpty(x, y - 1) && randomRange(0, 100) < 18) {
        moveCell(x, y, x, y - 1);
    }
}

void MaterialSimulation2D::updateFire(int x, int y) noexcept {
    const std::size_t currentIndex = indexOf(x, y);
    Cell& fire = cells_[currentIndex];
    if (fire.life > 0) --fire.life;

    bool touchingWater = false;
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            if (ox == 0 && oy == 0) continue;
            if (!inside(x + ox, y + oy)) continue;
            if (cells_[indexOf(x + ox, y + oy)].material == Material2D::Water) {
                touchingWater = true;
            }
        }
    }

    if (touchingWater) {
        fire.life = fire.life > 8 ? static_cast<std::uint8_t>(fire.life - 8) : 0;
        if (fire.life == 0 || randomRange(0, 100) < 42) {
            fire = Cell{};
            renderDirty_ = true;
            return;
        }
    }

    if (fire.life == 0) {
        fire = Cell{};
        renderDirty_ = true;
        return;
    }

    const int wind = static_cast<int>(windX_[currentIndex]);
    const int preferred = wind > 2 ? 1 : (wind < -2 ? -1 : randomRange(0, 1) == 0 ? -1 : 1);
    const int upY = y - (windY_[currentIndex] < -6 ? 2 : 1);

    if (inside(x, upY) && cells_[indexOf(x, upY)].material == Material2D::Empty) {
        moveCell(x, y, x, upY);
        return;
    }
    if (inside(x + preferred, y - 1) &&
        cells_[indexOf(x + preferred, y - 1)].material == Material2D::Empty) {
        moveCell(x, y, x + preferred, y - 1);
        return;
    }
    if (inside(x - preferred, y - 1) &&
        cells_[indexOf(x - preferred, y - 1)].material == Material2D::Empty &&
        randomRange(0, 100) < 65) {
        moveCell(x, y, x - preferred, y - 1);
        return;
    }

    // A small flame can split into a short-lived spark, giving fire a lively edge.
    if (!touchingWater && fire.life > 55 && randomRange(0, 100) < 3) {
        const int sx = x + randomRange(-1, 1);
        const int sy = y + randomRange(-1, 1);
        if (inside(sx, sy)) {
            const std::size_t sparkIndex = indexOf(sx, sy);
            if (cells_[sparkIndex].material == Material2D::Empty) {
                cells_[sparkIndex] = Cell{
                    Material2D::Fire,
                    static_cast<std::uint8_t>(randomRange(60, 120)),
                    static_cast<std::uint8_t>(randomRange(0, 31))
                };
                updated_[sparkIndex] = 1;
            }
        }
    }
    renderDirty_ = true;
}

void MaterialSimulation2D::decayWind() noexcept {
    const auto decay = [](std::int8_t value) {
        if (value > 0) return static_cast<std::int8_t>(value - 1);
        if (value < 0) return static_cast<std::int8_t>(value + 1);
        return value;
    };
    for (std::size_t i = 0; i < windX_.size(); ++i) {
        windX_[i] = decay(windX_[i]);
        windY_[i] = decay(windY_[i]);
    }
}

void MaterialSimulation2D::update(float deltaSeconds) noexcept {
    if (!std::isfinite(deltaSeconds) || deltaSeconds <= 0.0f) return;
    accumulator_ += std::min(deltaSeconds, 0.05f);
    if (accumulator_ + 1.0e-6f < kSimulationStep) return;
    accumulator_ = std::max(0.0f, accumulator_ - kSimulationStep);
    std::fill(updated_.begin(), updated_.end(), std::uint8_t{0});

    // Bottom-to-top scan gives gravity priority. Alternating row direction reduces bias.
    for (int y = settings_.height - 1; y >= 0; --y) {
        const int start = scanDirection_ > 0 ? 0 : settings_.width - 1;
        const int end = scanDirection_ > 0 ? settings_.width : -1;
        const int increment = scanDirection_ > 0 ? 1 : -1;
        for (int x = start; x != end; x += increment) {
            const std::size_t index = indexOf(x, y);
            if (updated_[index] != 0) continue;
            updated_[index] = 1;

            switch (cells_[index].material) {
            case Material2D::Sand: updateSand(x, y); break;
            case Material2D::Water: updateWater(x, y); break;
            case Material2D::Fire: updateFire(x, y); break;
            case Material2D::Empty:
            case Material2D::Soil:
            default: break;
            }
        }
    }

    scanDirection_ = -scanDirection_;
    decayWind();
    ++ticks_;
    renderDirty_ = true;
}

Material2D MaterialSimulation2D::cellAt(int x, int y) const noexcept {
    return inside(x, y) ? cells_[indexOf(x, y)].material : Material2D::Empty;
}

std::size_t MaterialSimulation2D::count(Material2D material) const noexcept {
    return static_cast<std::size_t>(std::count_if(
        cells_.begin(), cells_.end(),
        [material](const Cell& cell) { return cell.material == material; }));
}

int MaterialSimulation2D::width() const noexcept { return settings_.width; }
int MaterialSimulation2D::height() const noexcept { return settings_.height; }
std::uint64_t MaterialSimulation2D::tickCount() const noexcept { return ticks_; }

void MaterialSimulation2D::rebuildRenderPixels() noexcept {
    if (pixels_.size() != cells_.size()) pixels_.resize(cells_.size());

    for (int y = 0; y < settings_.height; ++y) {
        for (int x = 0; x < settings_.width; ++x) {
            const std::size_t index = indexOf(x, y);
            const Cell& cell = cells_[index];
            const int noise = static_cast<int>(cell.variation) - 15;
            int r = 0, g = 0, b = 0, a = 0;

            switch (cell.material) {
            case Material2D::Sand:
                r = 218 + noise / 2;
                g = 181 + noise / 2;
                b = 104 + noise / 3;
                a = 255;
                break;
            case Material2D::Water: {
                const int ripple = ((x + static_cast<int>(ticks_ / 3U)) % 7 == 0) ? 18 : 0;
                r = 35 + noise / 3;
                g = 126 + noise / 2 + ripple;
                b = 218 + noise / 3;
                a = 225;
                break;
            }
            case Material2D::Soil: {
                const bool exposed = y == 0 || cells_[indexOf(x, y - 1)].material == Material2D::Empty;
                r = (exposed ? 112 : 91) + noise / 2;
                g = (exposed ? 82 : 61) + noise / 2;
                b = 49 + noise / 3;
                a = 255;
                break;
            }
            case Material2D::Fire: {
                const int heat = static_cast<int>(cell.life);
                r = 255;
                g = std::clamp(65 + heat, 65, 235) + noise;
                b = heat > 100 ? 38 : 8 + noise / 2;
                a = 255;
                break;
            }
            case Material2D::Empty:
            default:
                // Draw faint wind wisps where the air field is active.
                if ((std::abs(static_cast<int>(windX_[index])) > 5 ||
                     std::abs(static_cast<int>(windY_[index])) > 5) &&
                    ((x + y + static_cast<int>(ticks_)) % 9 == 0)) {
                    r = 115; g = 190; b = 215; a = 105;
                }
                break;
            }

            pixels_[index] = packRgba(
                clampByte(r), clampByte(g), clampByte(b), clampByte(a));
        }
    }
    renderDirty_ = false;
}

const std::vector<std::uint32_t>& MaterialSimulation2D::renderPixels() noexcept {
    if (renderDirty_) rebuildRenderPixels();
    return pixels_;
}

} // namespace yw::simulation
