#include "YourWorld/Physics/BPSNext/BroadPhase.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace yw::physics::bpsnext {
namespace {

struct Cell final {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const Cell& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct CellHash final {
    std::size_t operator()(const Cell& cell) const noexcept {
        const auto mix = [](std::uint64_t value) noexcept {
            value ^= value >> 30U;
            value *= 0xbf58476d1ce4e5b9ULL;
            value ^= value >> 27U;
            value *= 0x94d049bb133111ebULL;
            value ^= value >> 31U;
            return value;
        };
        const std::uint64_t x = mix(static_cast<std::uint64_t>(cell.x));
        const std::uint64_t y = mix(static_cast<std::uint64_t>(cell.y));
        const std::uint64_t z = mix(static_cast<std::uint64_t>(cell.z));
        return static_cast<std::size_t>(
            x ^ (y + 0x9e3779b97f4a7c15ULL + (x << 6U) + (x >> 2U)) ^
            (z + 0x517cc1b727220a95ULL + (y << 6U) + (y >> 2U)));
    }
};

struct CellRange final {
    Cell minimum{};
    Cell maximum{};
    std::size_t count = 0U;
    bool valid = false;
};

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w) && std::isfinite(value.x) &&
        std::isfinite(value.y) && std::isfinite(value.z);
}

bool validAabb(const Aabb& bounds) noexcept {
    return bounds.valid && finite(bounds.minimum) && finite(bounds.maximum) &&
        bounds.minimum.x <= bounds.maximum.x &&
        bounds.minimum.y <= bounds.maximum.y &&
        bounds.minimum.z <= bounds.maximum.z;
}

Quaternion normalized(Quaternion q) noexcept {
    const double normSquared =
        static_cast<double>(q.w) * q.w +
        static_cast<double>(q.x) * q.x +
        static_cast<double>(q.y) * q.y +
        static_cast<double>(q.z) * q.z;
    if (!std::isfinite(normSquared) || normSquared <= 1.0e-20) return {};
    const float inverseNorm = static_cast<float>(1.0 / std::sqrt(normSquared));
    q.w *= inverseNorm;
    q.x *= inverseNorm;
    q.y *= inverseNorm;
    q.z *= inverseNorm;
    return q;
}

Vec3 rotate(const Vec3& value, const Quaternion& q) noexcept {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * q.w + cross(vectorPart, twiceCross);
}

bool toCellCoordinate(
    float position, float tolerance, float cellSize,
    std::int64_t& output) noexcept {
    const double coordinate = std::floor(
        (static_cast<double>(position) +
         static_cast<double>(tolerance)) /
        static_cast<double>(cellSize));
    constexpr double limit =
        static_cast<double>(std::numeric_limits<std::int64_t>::max()) - 2.0;
    constexpr double lowerLimit =
        static_cast<double>(std::numeric_limits<std::int64_t>::min()) + 2.0;
    if (!std::isfinite(coordinate) ||
        coordinate > limit || coordinate < lowerLimit) {
        return false;
    }
    output = static_cast<std::int64_t>(coordinate);
    return true;
}

bool makeCellRange(
    const Aabb& aabb,
    float tolerance,
    float cellSize,
    std::size_t maximumCells,
    CellRange& range) noexcept {
    if (!aabb.valid || maximumCells == 0U) return false;

    const float negativeTolerance = -tolerance;
    if (!toCellCoordinate(
            aabb.minimum.x, negativeTolerance, cellSize, range.minimum.x) ||
        !toCellCoordinate(
            aabb.minimum.y, negativeTolerance, cellSize, range.minimum.y) ||
        !toCellCoordinate(
            aabb.minimum.z, negativeTolerance, cellSize, range.minimum.z) ||
        !toCellCoordinate(
            aabb.maximum.x, tolerance, cellSize, range.maximum.x) ||
        !toCellCoordinate(
            aabb.maximum.y, tolerance, cellSize, range.maximum.y) ||
        !toCellCoordinate(
            aabb.maximum.z, tolerance, cellSize, range.maximum.z)) {
        return false;
    }

    if (range.maximum.x < range.minimum.x ||
        range.maximum.y < range.minimum.y ||
        range.maximum.z < range.minimum.z) return false;

    const auto extent = [](std::int64_t minimum, std::int64_t maximum,
                           std::size_t cap, std::size_t& result) noexcept {
        const std::uint64_t difference =
            static_cast<std::uint64_t>(maximum) -
            static_cast<std::uint64_t>(minimum);
        if (difference >= static_cast<std::uint64_t>(cap)) return false;
        result = static_cast<std::size_t>(difference + 1U);
        return true;
    };

    std::size_t xCount = 0U;
    std::size_t yCount = 0U;
    std::size_t zCount = 0U;
    if (!extent(range.minimum.x, range.maximum.x, maximumCells, xCount) ||
        !extent(range.minimum.y, range.maximum.y, maximumCells, yCount) ||
        !extent(range.minimum.z, range.maximum.z, maximumCells, zCount)) {
        return false;
    }
    if (xCount > maximumCells / yCount) return false;
    const std::size_t xyCount = xCount * yCount;
    if (xyCount > maximumCells / zCount) return false;

    range.count = xyCount * zCount;
    range.valid = range.count <= maximumCells;
    return range.valid;
}

bool validInstance(const ConvexInstance& shape) noexcept {
    if (shape.geometry == nullptr || !shape.geometry->valid() ||
        !finite(shape.position) || !finite(shape.orientation) ||
        !std::isfinite(shape.solidVolumeM3) || shape.solidVolumeM3 <= 0.0f) {
        return false;
    }
    const double normSquared =
        static_cast<double>(shape.orientation.w) * shape.orientation.w +
        static_cast<double>(shape.orientation.x) * shape.orientation.x +
        static_cast<double>(shape.orientation.y) * shape.orientation.y +
        static_cast<double>(shape.orientation.z) * shape.orientation.z;
    return std::isfinite(normSquared) && normSquared > 1.0e-20;
}

} // namespace

Aabb computeWorldAabb(const ConvexInstance& shape) noexcept {
    Aabb result;
    if (!validInstance(shape)) return result;

    const double scale = std::cbrt(
        static_cast<double>(shape.solidVolumeM3) /
        shape.geometry->referenceVolume());
    if (!std::isfinite(scale) || scale <= 0.0 ||
        scale > static_cast<double>(std::numeric_limits<float>::max())) {
        return result;
    }

    const Quaternion orientation = normalized(shape.orientation);
    Vec3 minimum{
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max()};
    Vec3 maximum{
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max()};

    for (const Vec3& localVertex : shape.geometry->vertices()) {
        const Vec3 world = shape.position +
            rotate(localVertex * static_cast<float>(scale), orientation);
        if (!finite(world)) return {};
        minimum.x = std::min(minimum.x, world.x);
        minimum.y = std::min(minimum.y, world.y);
        minimum.z = std::min(minimum.z, world.z);
        maximum.x = std::max(maximum.x, world.x);
        maximum.y = std::max(maximum.y, world.y);
        maximum.z = std::max(maximum.z, world.z);
    }

    if (shape.geometry->vertices().empty()) return {};
    result.minimum = minimum;
    result.maximum = maximum;
    result.valid = true;
    return result;
}

bool overlaps(
    const Aabb& a, const Aabb& b, float tolerance) noexcept {
    if (!a.valid || !b.valid || !std::isfinite(tolerance) || tolerance < 0.0f) {
        return false;
    }
    return a.minimum.x <= b.maximum.x + tolerance &&
        a.maximum.x + tolerance >= b.minimum.x &&
        a.minimum.y <= b.maximum.y + tolerance &&
        a.maximum.y + tolerance >= b.minimum.y &&
        a.minimum.z <= b.maximum.z + tolerance &&
        a.maximum.z + tolerance >= b.minimum.z;
}

SpatialHashBroadPhase::SpatialHashBroadPhase(
    const BroadPhaseSettings& settings) noexcept
    : settings_(settings) {
    if (!std::isfinite(settings_.cellSize) || settings_.cellSize <= 0.0f) {
        settings_.cellSize = 1.0f;
    }
    if (!std::isfinite(settings_.overlapTolerance) ||
        settings_.overlapTolerance < 0.0f) {
        settings_.overlapTolerance = 0.0f;
    }
    if (settings_.maximumCellsPerProxy == 0U) {
        settings_.maximumCellsPerProxy = 1U;
    }
}

bool SpatialHashBroadPhase::build(
    const std::vector<BroadPhaseProxy>& proxies,
    std::vector<CandidatePair>& output,
    BroadPhaseDiagnostics& diagnostics) const {
    output.clear();
    diagnostics = {};
    diagnostics.inputProxies = proxies.size();

    std::unordered_set<std::uint64_t> seenIds;
    seenIds.reserve(proxies.size());
    std::vector<Aabb> bounds(proxies.size());
    std::vector<CellRange> ranges(proxies.size());
    std::vector<std::size_t> validIndices;
    std::vector<std::size_t> oversizedIndices;
    validIndices.reserve(proxies.size());
    oversizedIndices.reserve(16U);

    for (std::size_t i = 0; i < proxies.size(); ++i) {
        const BroadPhaseProxy& proxy = proxies[i];
        if (proxy.id == 0U || !seenIds.insert(proxy.id).second) {
            ++diagnostics.invalidProxies;
            continue;
        }

        if (!validInstance(proxy.shape)) {
            ++diagnostics.invalidProxies;
            continue;
        }
        bounds[i] = proxy.sweptBounds.valid
            ? proxy.sweptBounds
            : computeWorldAabb(proxy.shape);
        if (!validAabb(bounds[i])) {
            ++diagnostics.invalidProxies;
            continue;
        }

        ++diagnostics.validProxies;
        validIndices.push_back(i);
        if (!makeCellRange(
                bounds[i], settings_.overlapTolerance,
                settings_.cellSize, settings_.maximumCellsPerProxy,
                ranges[i])) {
            oversizedIndices.push_back(i);
            ++diagnostics.oversizedProxies;
        }
    }

    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;
    grid.reserve(validIndices.size() * 4U);

    for (const std::size_t index : validIndices) {
        const CellRange& range = ranges[index];
        if (!range.valid) continue;

        for (std::int64_t z = range.minimum.z; z <= range.maximum.z; ++z) {
            for (std::int64_t y = range.minimum.y; y <= range.maximum.y; ++y) {
                for (std::int64_t x = range.minimum.x; x <= range.maximum.x; ++x) {
                    auto& bucket = grid[Cell{x, y, z}];
                    bucket.push_back(index);
                    ++diagnostics.cellInsertions;
                    diagnostics.maximumCellOccupancy = std::max(
                        diagnostics.maximumCellOccupancy, bucket.size());
                }
            }
        }
    }
    diagnostics.occupiedCells = grid.size();

    auto addPair = [&](std::size_t lhs, std::size_t rhs) {
        if (lhs == rhs || proxies[lhs].id == proxies[rhs].id) return;
        if (lhs > rhs) std::swap(lhs, rhs);
        ++diagnostics.rawPairChecks;
        if (!overlaps(
                bounds[lhs], bounds[rhs], settings_.overlapTolerance)) {
            return;
        }
        output.push_back({
            lhs, rhs, proxies[lhs].id, proxies[rhs].id});
    };

    for (const auto& entry : grid) {
        const std::vector<std::size_t>& bucket = entry.second;
        for (std::size_t i = 0; i < bucket.size(); ++i) {
            for (std::size_t j = i + 1U; j < bucket.size(); ++j) {
                addPair(bucket[i], bucket[j]);
            }
        }
    }

    // Overflow proxies are tested against all valid proxies. They are never
    // inserted into every cell and therefore cannot explode grid memory.
    for (const std::size_t oversized : oversizedIndices) {
        for (const std::size_t other : validIndices) {
            if (oversized != other) addPair(oversized, other);
        }
    }

    std::sort(output.begin(), output.end(),
        [](const CandidatePair& lhs, const CandidatePair& rhs) {
            if (lhs.indexA != rhs.indexA) return lhs.indexA < rhs.indexA;
            return lhs.indexB < rhs.indexB;
        });
    output.erase(
        std::unique(output.begin(), output.end(),
            [](const CandidatePair& lhs, const CandidatePair& rhs) {
                return lhs.indexA == rhs.indexA &&
                    lhs.indexB == rhs.indexB;
            }),
        output.end());

    diagnostics.candidatePairs = output.size();
    return true;
}

} // namespace yw::physics::bpsnext
