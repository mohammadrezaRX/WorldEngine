#include "YourWorld/Physics/BPSNext/BroadPhase.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

namespace {

using yw::Vec3;
using yw::physics::bpsnext::Aabb;
using yw::physics::bpsnext::BroadPhaseDiagnostics;
using yw::physics::bpsnext::BroadPhaseProxy;
using yw::physics::bpsnext::BroadPhaseSettings;
using yw::physics::bpsnext::CandidatePair;
using yw::physics::bpsnext::ConvexInstance;
using yw::physics::bpsnext::ParticleGeometry;
using yw::physics::bpsnext::Quaternion;
using yw::physics::bpsnext::SpatialHashBroadPhase;
using yw::physics::bpsnext::Triangle;

constexpr std::array<Triangle, 12> kBoxFaces{{
    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
    {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
    {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2}
}};

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

bool near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

std::vector<Vec3> cubeVertices() {
    return {
        {-0.5f,-0.5f,-0.5f}, {0.5f,-0.5f,-0.5f},
        {0.5f,0.5f,-0.5f}, {-0.5f,0.5f,-0.5f},
        {-0.5f,-0.5f,0.5f}, {0.5f,-0.5f,0.5f},
        {0.5f,0.5f,0.5f}, {-0.5f,0.5f,0.5f}
    };
}

Quaternion axisAngle(Vec3 axis, float angle) {
    axis = axis.normalized();
    const float half = 0.5f * angle;
    const float sine = std::sin(half);
    return {std::cos(half), axis.x * sine, axis.y * sine, axis.z * sine};
}

BroadPhaseProxy proxy(
    std::uint64_t id, const ParticleGeometry& geometry,
    const Vec3& position, float volume = 8.0f,
    Quaternion orientation = {}) {
    return {id, ConvexInstance{&geometry, position, orientation, volume}};
}

} // namespace

int main() {
    ParticleGeometry cube;
    if (!cube.buildConvex(
            cubeVertices(),
            std::vector<Triangle>(kBoxFaces.begin(), kBoxFaces.end()))) {
        return fail("reference cube geometry is valid");
    }

    // AABB is derived from rotated vertices, not a sphere around the body.
    const auto rotatedAabb = yw::physics::bpsnext::computeWorldAabb(
        ConvexInstance{
            &cube, {2.0f, -1.0f, 3.0f},
            axisAngle({0.0f, 0.0f, 1.0f}, 0.78539816339f), 8.0f});
    if (!rotatedAabb.valid ||
        !near(rotatedAabb.minimum.x, 2.0f - std::sqrt(2.0f), 2.0e-5f) ||
        !near(rotatedAabb.maximum.x, 2.0f + std::sqrt(2.0f), 2.0e-5f) ||
        !near(rotatedAabb.minimum.y, -1.0f - std::sqrt(2.0f), 2.0e-5f) ||
        !near(rotatedAabb.maximum.z, 4.0f, 2.0e-5f)) {
        return fail("rotated geometry produces a tight world-space AABB");
    }

    BroadPhaseSettings settings;
    settings.cellSize = 0.5f;
    settings.maximumCellsPerProxy = 512U;
    SpatialHashBroadPhase broadPhase(settings);
    std::vector<CandidatePair> pairs;
    BroadPhaseDiagnostics diagnostics;

    // Two 2 m cubes overlap by 0.5 m. A third is far away.
    std::vector<BroadPhaseProxy> cluster{
        proxy(1U, cube, {0.0f, 0.0f, 0.0f}),
        proxy(2U, cube, {1.5f, 0.0f, 0.0f}),
        proxy(3U, cube, {8.0f, 0.0f, 0.0f})
    };
    if (!broadPhase.build(cluster, pairs, diagnostics))
        return fail("spatial hash build succeeds");
    if (pairs.size() != 1U || pairs[0].idA != 1U || pairs[0].idB != 2U)
        return fail("only overlapping AABBs produce candidate pairs");
    if (diagnostics.validProxies != 3U ||
        diagnostics.candidatePairs != 1U ||
        diagnostics.occupiedCells == 0U ||
        diagnostics.cellInsertions == 0U) {
        return fail("spatial hash diagnostics are populated");
    }
    if (diagnostics.rawPairChecks <= 1U)
        return fail("multi-cell duplicates are encountered and deduplicated");

    // Coarse cells can contain non-overlapping objects; exact AABB filtering
    // must remove those false positives.
    BroadPhaseSettings coarseSettings;
    coarseSettings.cellSize = 100.0f;
    SpatialHashBroadPhase coarseHash(coarseSettings);
    std::vector<BroadPhaseProxy> sameCell{
        proxy(10U, cube, {0.0f, 0.0f, 0.0f}, 0.001f),
        proxy(11U, cube, {0.8f, 0.0f, 0.0f}, 0.001f)
    };
    if (!coarseHash.build(sameCell, pairs, diagnostics) || !pairs.empty())
        return fail("AABB filtering removes same-cell false positives");

    // Exact face touching remains a candidate within the overlap tolerance.
    std::vector<BroadPhaseProxy> touching{
        proxy(20U, cube, {0.0f, 0.0f, 0.0f}),
        proxy(21U, cube, {2.0f, 0.0f, 0.0f})
    };
    if (!broadPhase.build(touching, pairs, diagnostics) || pairs.size() != 1U)
        return fail("touching AABBs remain candidate contacts");

    // A large proxy overflows the cell budget. It must still be compared with
    // regular proxies without being inserted into thousands of hash cells.
    BroadPhaseSettings overflowSettings;
    overflowSettings.cellSize = 0.5f;
    overflowSettings.maximumCellsPerProxy = 64U;
    SpatialHashBroadPhase overflowHash(overflowSettings);
    std::vector<BroadPhaseProxy> mixedScale{
        proxy(30U, cube, {0.0f, 0.0f, 0.0f}, 8000.0f),
        proxy(31U, cube, {9.95f, 0.0f, 0.0f}, 0.001f),
        proxy(32U, cube, {11.0f, 0.0f, 0.0f}, 0.001f)
    };
    if (!overflowHash.build(mixedScale, pairs, diagnostics))
        return fail("overflow path completes");
    if (diagnostics.oversizedProxies != 1U)
        return fail("large AABB uses overflow list");
    if (pairs.size() != 1U || pairs[0].idA != 30U || pairs[0].idB != 31U)
        return fail("overflow list finds overlaps and rejects distant bodies");

    // Invalid transforms and duplicate/zero IDs are skipped, not inserted.
    auto invalid = proxy(40U, cube, {0.0f, 0.0f, 0.0f});
    invalid.shape.orientation = {0.0f, 0.0f, 0.0f, 0.0f};
    std::vector<BroadPhaseProxy> invalidInput{
        proxy(0U, cube, {0.0f, 0.0f, 0.0f}),
        proxy(41U, cube, {0.0f, 0.0f, 0.0f}),
        proxy(41U, cube, {0.0f, 0.0f, 0.0f}),
        invalid
    };
    if (!broadPhase.build(invalidInput, pairs, diagnostics) ||
        diagnostics.validProxies != 1U ||
        diagnostics.invalidProxies != 3U ||
        !pairs.empty()) {
        return fail("invalid and duplicate proxy identities are safely skipped");
    }

    // A spatially distributed population should not devolve into all-pairs
    // testing: these small grains occupy separate cells and have no candidates.
    std::vector<BroadPhaseProxy> dispersed;
    dispersed.reserve(400U);
    for (std::uint64_t i = 0U; i < 400U; ++i) {
        dispersed.push_back(proxy(
            1000U + i, cube,
            {static_cast<float>(i) * 3.0f + 0.25f, 0.25f, 0.25f},
            0.001f));
    }
    if (!broadPhase.build(dispersed, pairs, diagnostics))
        return fail("dispersed population broad phase succeeds");
    if (!pairs.empty() || diagnostics.candidatePairs != 0U)
        return fail("dispersed grains produce no false candidate pairs");
    if (diagnostics.rawPairChecks >= (400U * 399U) / 2U)
        return fail("spatial hash avoids quadratic all-pairs checks");
    std::cout << "SPATIAL_HASH_400 rawPairChecks="
              << diagnostics.rawPairChecks
              << " allPairs=79800 candidates="
              << diagnostics.candidatePairs
              << " occupiedCells=" << diagnostics.occupiedCells << '\n';

    // Deterministic mixed-scale/rotated scene: the spatial-hash output must
    // exactly match an exhaustive AABB overlap reference (no missed pairs).
    BroadPhaseSettings randomizedSettings;
    randomizedSettings.cellSize = 0.45f;
    randomizedSettings.maximumCellsPerProxy = 64U;
    SpatialHashBroadPhase randomizedHash(randomizedSettings);
    std::vector<BroadPhaseProxy> randomized;
    randomized.reserve(180U);
    std::uint32_t randomState = 0x5A17C9E3U;
    auto nextRandom = [&randomState]() {
        randomState = randomState * 1664525U + 1013904223U;
        return randomState;
    };
    for (std::uint64_t i = 0U; i < 180U; ++i) {
        const float x = static_cast<float>(nextRandom() % 16000U) / 1000.0f - 8.0f;
        const float y = static_cast<float>(nextRandom() % 6000U) / 1000.0f - 3.0f;
        const float z = static_cast<float>(nextRandom() % 16000U) / 1000.0f - 8.0f;
        const float angle = static_cast<float>(nextRandom() % 6283U) / 1000.0f;
        const float volume = (i % 19U == 0U)
            ? 500.0f
            : 0.01f + static_cast<float>(nextRandom() % 1200U) / 1000.0f;
        randomized.push_back(proxy(
            5000U + i, cube, {x, y, z}, volume,
            axisAngle({0.0f, 0.0f, 1.0f}, angle)));
    }
    if (!randomizedHash.build(randomized, pairs, diagnostics))
        return fail("deterministic mixed-scale broad phase succeeds");

    std::vector<Aabb> referenceBounds;
    referenceBounds.reserve(randomized.size());
    for (const BroadPhaseProxy& item : randomized) {
        referenceBounds.push_back(
            yw::physics::bpsnext::computeWorldAabb(item.shape));
    }
    for (std::size_t i = 0; i < randomized.size(); ++i) {
        for (std::size_t j = i + 1U; j < randomized.size(); ++j) {
            const bool expected = yw::physics::bpsnext::overlaps(
                referenceBounds[i], referenceBounds[j],
                randomizedSettings.overlapTolerance);
            const auto found = std::find_if(
                pairs.begin(), pairs.end(),
                [i, j](const CandidatePair& pair) {
                    return pair.indexA == i && pair.indexB == j;
                });
            if (expected != (found != pairs.end())) {
                return fail("spatial hash matches brute-force AABB pair reference");
            }
        }
    }
    std::cout << "SPATIAL_HASH_MIXED_180 rawPairChecks="
              << diagnostics.rawPairChecks
              << " candidates=" << diagnostics.candidatePairs
              << " overflowProxies=" << diagnostics.oversizedProxies
              << " occupiedCells=" << diagnostics.occupiedCells << '\n';

    // Output ordering is stable even when cell-map iteration order differs.
    std::vector<BroadPhaseProxy> reverseInput{
        proxy(53U, cube, {1.5f, 0.0f, 0.0f}),
        proxy(52U, cube, {0.0f, 0.0f, 0.0f}),
        proxy(51U, cube, {8.0f, 0.0f, 0.0f})
    };
    if (!broadPhase.build(reverseInput, pairs, diagnostics) ||
        pairs.size() != 1U ||
        pairs[0].indexA != 0U || pairs[0].indexB != 1U ||
        pairs[0].idA != 53U || pairs[0].idB != 52U) {
        return fail("candidate pair ordering is deterministic by input index");
    }

    std::cout << "PASS: BPSNext AABB spatial hash broad phase and overflow fallback.\n";
    return 0;
}
