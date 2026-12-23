#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <vector>

using namespace yw::physics::bpsnext;
using yw::Vec3;

namespace {
Quaternion rotationBetween(Vec3 from, const Vec3& to) {
    from = from.normalized();
    const Vec3 target = to.normalized();
    const float cosine = std::clamp(yw::dot(from, target), -1.0f, 1.0f);
    if (cosine < -0.9999f) {
        Vec3 axis = yw::cross(from, {1.0f, 0.0f, 0.0f}).normalized();
        if (axis.lengthSquared() < 0.9f)
            axis = yw::cross(from, {0.0f, 0.0f, 1.0f}).normalized();
        return {0.0f, axis.x, axis.y, axis.z};
    }
    const Vec3 axis = yw::cross(from, target);
    Quaternion q{1.0f + cosine, axis.x, axis.y, axis.z};
    const float length = std::sqrt(
        q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    q.w /= length; q.x /= length; q.y /= length; q.z /= length;
    return q;
}

Vec3 rotateVector(const Vec3& value, const Quaternion& q) noexcept;

bool orientToStableFace(BPSGeneratedGrain& grain) {
    const auto& vertices = grain.geometry.vertices();
    const auto& triangles = grain.geometry.triangles();
    float bestAreaSquared = 0.0f;
    Vec3 bestNormal{};
    for (const Triangle& triangle : triangles) {
        const Vec3 a = vertices[triangle.a];
        const Vec3 b = vertices[triangle.b];
        const Vec3 c = vertices[triangle.c];
        Vec3 normal = yw::cross(b - a, c - a);
        const float areaSquared = normal.lengthSquared();
        if (areaSquared <= bestAreaSquared) continue;
        const Vec3 faceCenter = (a + b + c) / 3.0f;
        if (yw::dot(normal, faceCenter) < 0.0f) normal = -normal;
        bestAreaSquared = areaSquared;
        bestNormal = normal.normalized();
    }
    if (bestAreaSquared <= 1.0e-12f ||
        bestNormal.lengthSquared() < 0.9f) return false;
    grain.state.orientation = rotationBetween(
        bestNormal, {0.0f, -1.0f, 0.0f});
    grain.state.angularMomentum = {};
    return true;
}

Vec3 rotateVector(const Vec3& value, const Quaternion& q) noexcept {
    const Vec3 v{q.x, q.y, q.z};
    const Vec3 t = yw::cross(v, value) * 2.0f;
    return value + t * q.w + yw::cross(v, t);
}

Vec3 inverseRotateVector(const Vec3& value, const Quaternion& q) noexcept {
    return rotateVector(value, {q.w, -q.x, -q.y, -q.z});
}

struct Result {
    double meanKineticJ = 0.0;
    double meanRmsSpeed = 0.0;
    float maximumSpeed = 0.0f;
    float maximumAngularSpeed = 0.0f;
    float centerOfMassDrift = 0.0f;
    std::size_t sleeping = 0;
    std::size_t initialOverlaps = 0;
    float maximumInitialPenetration = 0.0f;
    Vec3 finalVelocity{};
    Vec3 finalFloorNormal{};
    float finalFloorDistance = 0.0f;
    bool finalFloorIntersecting = false;
    std::size_t finalSleeping = 0U;
    std::size_t finalMoving = 0U;
    float finalMaximumSpeed = 0.0f;
    std::size_t firstStepContacts = 0U;
    std::size_t firstStepSolvedPairs = 0U;
    float firstStepMaxPenetration = 0.0f;
    float firstStepNormalImpulse = 0.0f;
    float minimumFloorGap = std::numeric_limits<float>::max();
    float maximumFloorGap = 0.0f;
    std::size_t floorNearCount = 0U;
    std::size_t floorIntersectingCount = 0U;
    std::size_t firstNarrowPhaseTests = 0U;
    std::size_t firstInvalidPairs = 0U;
    std::size_t firstTouchingPairs = 0U;
    std::size_t firstCandidates = 0U;
    std::size_t firstInvalidManifolds = 0U;
    std::size_t firstInvalidSolvers = 0U;
    std::size_t firstInvalidGjkInputs = 0U;
    std::size_t firstNonConvergedGjk = 0U;
    std::uint32_t firstMaximumGjkIterations = 0U;
    std::size_t grainsWithNearNeighbor = 0U;
    float meanNearestNeighborGap = 0.0f;
    float maximumNearestNeighborGap = 0.0f;
};

bool runCase(const char* label, float baumgarte, float slop,
             float maxBias, Result& output, bool flatLayout = false,
             bool singleGrain = false, float linearDamping = 0.0f,
             float angularDamping = 0.0f, bool stablePyramid = false,
             float rollingResistance = 0.08f,
             float torsionalResistance = 0.025f,
             float restitution = 0.03f,
             bool stableOrientation = false,
             bool uniformIcosahedra = false,
             int frames = 1200,
             bool stableColumns = false,
             bool useGeneratedPositions = false,
             float packingScale = 2.0f,
             float gravityMagnitude = 9.81f) {
    const std::size_t grainCount = singleGrain ? 1U : 30U;
    float spacing = stablePyramid ? 0.58f : 0.42f;
    float verticalStep = stablePyramid
        ? spacing * 0.70710678118f : 0.42f;
    std::vector<Vec3> lattice;
    lattice.reserve(grainCount);
    if (useGeneratedPositions) {
        lattice.resize(grainCount);
    } else if (singleGrain) {
        lattice.push_back({0.0f, 0.0f, 0.0f});
    } else if (stablePyramid) {
        for (int iz = -2; iz <= 2; ++iz) {
            for (int ix = -2; ix <= 2; ++ix) {
                lattice.push_back({static_cast<float>(ix) * spacing, 0.0f,
                                   static_cast<float>(iz) * spacing});
            }
        }
        lattice.push_back({-0.5f * spacing, 1.0f, -0.5f * spacing});
        lattice.push_back({ 0.5f * spacing, 1.0f, -0.5f * spacing});
        lattice.push_back({-0.5f * spacing, 1.0f,  0.5f * spacing});
        lattice.push_back({ 0.5f * spacing, 1.0f,  0.5f * spacing});
        lattice.push_back({0.0f, 2.0f, 0.0f});
    } else if (flatLayout) {
        constexpr float flatSpacing = 0.58f;
        for (int iz = -2; iz <= 2; ++iz) {
            for (int ix = -3; ix <= 2; ++ix) {
                lattice.push_back({static_cast<float>(ix) * flatSpacing, 0.0f,
                                   static_cast<float>(iz) * flatSpacing});
            }
        }
    } else {
        for (int iz = -2; iz <= 2; ++iz) {
            for (int ix = -2; ix <= 2; ++ix) {
                lattice.push_back({static_cast<float>(ix) * spacing, 0.0f,
                                   static_cast<float>(iz) * spacing});
            }
        }
        lattice.push_back({0.0f, 1.0f, 0.0f});
        lattice.push_back({-spacing, 1.0f, 0.0f});
        lattice.push_back({ spacing, 1.0f, 0.0f});
        lattice.push_back({0.0f, 1.0f, -spacing});
        lattice.push_back({0.0f, 1.0f,  spacing});
    }
    if (lattice.size() != grainCount) return false;

    BPSGrainPopulationSettings populationSettings;
    populationSettings.firstParticleId = 1U;
    populationSettings.randomSeed = 2466687835447400ULL;
    populationSettings.particleCount = grainCount;
    populationSettings.placementAttemptsPerParticle =
        useGeneratedPositions ? 8192U : 512U;
    populationSettings.materialDensityKgPerM3 = 2650.0f;
    populationSettings.meanEquivalentDiameterMeters = 0.42f;
    populationSettings.diameterCoefficientOfVariation =
        uniformIcosahedra ? 0.0f : 0.055f;
    populationSettings.minimumDiameterMeters = 0.39f;
    populationSettings.maximumDiameterMeters = 0.45f;
    populationSettings.boxShapeWeight = 0.0f;
    populationSettings.icosahedronShapeWeight =
        uniformIcosahedra ? 1.0f : 0.0f;
    populationSettings.facetedPebbleShapeWeight =
        uniformIcosahedra ? 0.0f : 1.0f;
    populationSettings.regionCenter = useGeneratedPositions
        ? Vec3{0.0f, 1.2f, 0.0f} : Vec3{0.0f, 1.5f, 0.0f};
    populationSettings.regionHalfExtents = useGeneratedPositions
        ? Vec3{1.0f, 1.0f, 1.0f} : Vec3{5.8f, 3.5f, 5.8f};
    populationSettings.minimumSurfaceGapMeters = 0.001f;

    BPSGrainPopulationGenerator generator;
    BPSGrainPopulation population = generator.generate(populationSettings);
    if (!population.valid || population.grains.size() != grainCount) {
        std::cerr << "POPULATION_ERROR " << label
                  << " code=" << static_cast<int>(population.error)
                  << " failedIndex=" << population.failedParticleIndex
                  << '\\n';
        return false;
    }

    std::vector<float> bottomExtents(grainCount, 0.01f);
    std::vector<float> topExtents(grainCount, 0.01f);
    float maximumRadius = 0.0f;
    std::vector<Vec3> supportPositiveX(grainCount);
    std::vector<Vec3> supportNegativeX(grainCount);
    std::vector<Vec3> supportPositiveZ(grainCount);
    std::vector<Vec3> supportNegativeZ(grainCount);
    float maximumPositiveX = 0.0f;
    float maximumNegativeX = 0.0f;
    float maximumPositiveZ = 0.0f;
    float maximumNegativeZ = 0.0f;
    for (std::size_t i = 0; i < population.grains.size(); ++i) {
        auto& grain = population.grains[i];
        if (stableOrientation && !orientToStableFace(grain)) return false;
        const Vec3 localDown = inverseRotateVector(
            {0.0f, -1.0f, 0.0f}, grain.state.orientation);
        const Vec3 bottom = rotateVector(
            grain.geometry.supportPoint(localDown, grain.state.solidVolumeM3),
            grain.state.orientation);
        bottomExtents[i] = std::max(-bottom.y, 0.01f);
        const Vec3 localUp = inverseRotateVector(
            {0.0f, 1.0f, 0.0f}, grain.state.orientation);
        const Vec3 top = rotateVector(
            grain.geometry.supportPoint(localUp, grain.state.solidVolumeM3),
            grain.state.orientation);
        topExtents[i] = std::max(top.y, 0.01f);
        const auto supportOffset = [&](const Vec3& worldDirection) {
            const Vec3 localDirection = inverseRotateVector(
                worldDirection, grain.state.orientation);
            return rotateVector(
                grain.geometry.supportPoint(
                    localDirection, grain.state.solidVolumeM3),
                grain.state.orientation);
        };
        supportPositiveX[i] = supportOffset({1.0f, 0.0f, 0.0f});
        supportNegativeX[i] = supportOffset({-1.0f, 0.0f, 0.0f});
        supportPositiveZ[i] = supportOffset({0.0f, 0.0f, 1.0f});
        supportNegativeZ[i] = supportOffset({0.0f, 0.0f, -1.0f});
        maximumPositiveX = std::max(maximumPositiveX, supportPositiveX[i].x);
        maximumNegativeX = std::max(maximumNegativeX, -supportNegativeX[i].x);
        maximumPositiveZ = std::max(maximumPositiveZ, supportPositiveZ[i].z);
        maximumNegativeZ = std::max(maximumNegativeZ, -supportNegativeZ[i].z);
        maximumRadius = std::max(maximumRadius, grain.boundingRadiusMeters);
    }

    if (stablePyramid || flatLayout || stableColumns) {
        const float supportGap = 0.00025f;
        const float pitchX = maximumPositiveX + maximumNegativeX + supportGap;
        const float pitchZ = maximumPositiveZ + maximumNegativeZ + supportGap;
        spacing = maximumRadius * packingScale + supportGap;
        lattice.clear();
        if (stableColumns) {
            lattice.resize(grainCount);
            for (int iz = -2; iz <= 2; ++iz) {
                for (int ix = -2; ix <= 2; ++ix) {
                    const std::size_t index =
                        static_cast<std::size_t>((iz + 2) * 5 + (ix + 2));
                    lattice[index] = {
                        static_cast<float>(ix) * pitchX,
                        bottomExtents[index] + supportGap,
                        static_cast<float>(iz) * pitchZ
                    };
                }
            }
            constexpr std::array<std::size_t, 5> supportIndices{
                6U, 8U, 12U, 16U, 18U
            };
            for (std::size_t upper = 0; upper < supportIndices.size(); ++upper) {
                const std::size_t upperIndex = 25U + upper;
                const std::size_t baseIndex = supportIndices[upper];
                lattice[upperIndex] = {
                    lattice[baseIndex].x,
                    lattice[baseIndex].y + topExtents[baseIndex] +
                        bottomExtents[upperIndex] + 0.00025f,
                    lattice[baseIndex].z
                };
            }
        } else if (stablePyramid) {
            lattice.resize(grainCount);
            std::array<std::array<float, 5>, 5> xCoordinates{};
            std::array<std::array<float, 5>, 5> zCoordinates{};

            // Solve each adjacent X spacing from the two actual shape support
            // points, so neighboring grains have only the requested tiny gap.
            for (int iz = 0; iz < 5; ++iz) {
                for (int ix = 1; ix < 5; ++ix) {
                    const std::size_t previous =
                        static_cast<std::size_t>(iz * 5 + ix - 1);
                    const std::size_t current =
                        static_cast<std::size_t>(iz * 5 + ix);
                    xCoordinates[static_cast<std::size_t>(iz)]
                                [static_cast<std::size_t>(ix)] =
                        xCoordinates[static_cast<std::size_t>(iz)]
                                    [static_cast<std::size_t>(ix - 1)] +
                        supportPositiveX[previous].x -
                        supportNegativeX[current].x + supportGap;
                }
            }

            // Separate complete rows in Z using the largest actual support
            // extents in each row. This guarantees diagonal pairs cannot
            // overlap merely because their X coordinates differ by row.
            std::array<float, 5> rowZ{};
            for (int iz = 1; iz < 5; ++iz) {
                float previousRowPositive = 0.0f;
                float currentRowNegative = 0.0f;
                for (int ix = 0; ix < 5; ++ix) {
                    const std::size_t previous =
                        static_cast<std::size_t>((iz - 1) * 5 + ix);
                    const std::size_t current =
                        static_cast<std::size_t>(iz * 5 + ix);
                    previousRowPositive = std::max(
                        previousRowPositive, supportPositiveZ[previous].z);
                    currentRowNegative = std::max(
                        currentRowNegative, -supportNegativeZ[current].z);
                }
                rowZ[static_cast<std::size_t>(iz)] =
                    rowZ[static_cast<std::size_t>(iz - 1)] +
                    previousRowPositive + currentRowNegative + supportGap;
            }
            for (int iz = 0; iz < 5; ++iz) {
                for (int ix = 0; ix < 5; ++ix) {
                    zCoordinates[static_cast<std::size_t>(iz)]
                                [static_cast<std::size_t>(ix)] =
                        rowZ[static_cast<std::size_t>(iz)];
                }
            }

            float meanX = 0.0f;
            float meanZ = 0.0f;
            for (int iz = 0; iz < 5; ++iz) {
                for (int ix = 0; ix < 5; ++ix) {
                    meanX += xCoordinates[static_cast<std::size_t>(iz)]
                                         [static_cast<std::size_t>(ix)];
                    meanZ += zCoordinates[static_cast<std::size_t>(iz)]
                                         [static_cast<std::size_t>(ix)];
                }
            }
            meanX /= 25.0f;
            meanZ /= 25.0f;

            // Every base grain rests on the floor and uses its own support
            // extents; no bounding-sphere approximation is involved.
            for (int iz = 0; iz < 5; ++iz) {
                for (int ix = 0; ix < 5; ++ix) {
                    const std::size_t index =
                        static_cast<std::size_t>(iz * 5 + ix);
                    lattice[index] = {
                        xCoordinates[static_cast<std::size_t>(iz)]
                                    [static_cast<std::size_t>(ix)] - meanX,
                        bottomExtents[index] + supportGap,
                        zCoordinates[static_cast<std::size_t>(iz)]
                                    [static_cast<std::size_t>(ix)] - meanZ
                    };
                }
            }

            // Place each upper grain over one 2x2 cell using the actual
            // vertical support planes of all four grains below it.
            std::size_t upperIndex = 25U;
            for (int signZ : {-1, 1}) {
                for (int signX : {-1, 1}) {
                    const int startZ = signZ < 0 ? 1 : 2;
                    const int startX = signX < 0 ? 1 : 2;
                    float centerX = 0.0f;
                    float centerZ = 0.0f;
                    float centerY = -1.0e30f;
                    for (int iz = startZ; iz <= startZ + 1; ++iz) {
                        for (int ix = startX; ix <= startX + 1; ++ix) {
                            const std::size_t supportIndex =
                                static_cast<std::size_t>(iz * 5 + ix);
                            centerX += lattice[supportIndex].x * 0.25f;
                            centerZ += lattice[supportIndex].z * 0.25f;
                            centerY = std::max(
                                centerY, lattice[supportIndex].y +
                                    topExtents[supportIndex] +
                                    bottomExtents[upperIndex] + supportGap);
                        }
                    }
                    lattice[upperIndex++] = {centerX, centerY, centerZ};
                }
            }

            float topX = 0.0f;
            float topZ = 0.0f;
            float topY = -1.0e30f;
            for (std::size_t supportIndex = 25U;
                 supportIndex < 29U; ++supportIndex) {
                topX += lattice[supportIndex].x * 0.25f;
                topZ += lattice[supportIndex].z * 0.25f;
                topY = std::max(
                    topY, lattice[supportIndex].y +
                        topExtents[supportIndex] + bottomExtents[29U] +
                        supportGap);
            }
            lattice[29U] = {topX, topY, topZ};
        } else {
            for (int iz = -2; iz <= 2; ++iz) {
                for (int ix = -3; ix <= 2; ++ix) {
                    const std::size_t index = lattice.size();
                    lattice.push_back({
                        static_cast<float>(ix) * pitchX,
                        bottomExtents[index] + supportGap,
                        static_cast<float>(iz) * pitchZ
                    });
                }
            }
        }
    } else if (!useGeneratedPositions) {
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            lattice[i].y = bottomExtents[i] + lattice[i].y * verticalStep + 0.00025f;
        }
    }

    if (!useGeneratedPositions) {
        for (std::size_t i = 0; i < population.grains.size(); ++i) {
            population.grains[i].state.position = lattice[i];
        }
    }

    BPSParticleSystem particles;
    if (!particles.addInitialParticles(population.makeParticleSeeds())) return false;

    BPSDemBridgeSettings settings;
    settings.simulation.gravity = {0.0f, -gravityMagnitude, 0.0f};
    settings.simulation.linearDampingPerSecond = linearDamping;
    settings.simulation.angularDampingPerSecond = angularDamping;
    settings.simulation.speculativeContactDistanceMeters = 0.001f;
    settings.simulation.narrowPhase.maximumGjkIterations = 48U;
    settings.simulation.narrowPhase.gjkTolerance = 0.0005f;
    settings.simulation.broadPhase.cellSize = 0.9f;
    settings.simulation.broadPhase.overlapTolerance = 0.001f;
    settings.simulation.solver.velocityIterations = 40U;
    settings.simulation.solver.baumgarteFactor = baumgarte;
    settings.simulation.solver.penetrationSlopMeters = slop;
    settings.simulation.solver.maximumBiasSpeed = maxBias;
    settings.simulation.solver.enableFriction = true;
    settings.simulation.granularContact.enableRollingResistance = true;
    settings.simulation.granularContact.enableTorsionalResistance = true;
    settings.simulation.granularContact.rollingResistanceCoefficient = rollingResistance;
    settings.simulation.granularContact.torsionalResistanceCoefficient = torsionalResistance;
    settings.simulation.maximumContactCacheAgeFrames = 2U;
    settings.simulation.enableContinuousCollisionDetection = false;
    settings.restitution = restitution;
    settings.staticFriction = 0.82f;
    settings.dynamicFriction = 0.68f;
    BPSDemBridge bridge(settings);

    for (const auto& grain : population.grains) {
        if (!bridge.registerParticleGeometry(particles, grain.id, grain.geometry))
            return false;
    }
    BPSSandWorld arena;
    BPSSandArenaSettings arenaSettings;
    arenaSettings.firstStaticBodyId = 1000000000ULL;
    arenaSettings.floorHeight = 0.0f;
    arenaSettings.halfWidthX = 9.0f;
    arenaSettings.halfDepthZ = 9.0f;
    arenaSettings.floorThickness = 0.4f;
    arenaSettings.wallThickness = 0.4f;
    arenaSettings.wallHeight = 5.0f;
    if (arena.createRectangularArena(bridge, arenaSettings) != BPSSandWorldError::None ||
        bridge.synchronize(particles) != BPSDemBridgeError::None) return false;

    std::vector<Vec3> reference(grainCount);
    const auto* floorBody = bridge.simulationWorld().findBody(1000000000ULL);
    if (!floorBody) return false;
    for (std::size_t i = 0; i < grainCount; ++i) {
        const auto* body = bridge.simulationWorld().findBody(i + 1U);
        if (!body) return false;
        reference[i] = body->motion.position;
        const ConvexContact floorContact = collideConvex(
            {body->geometry, body->motion.position,
             body->motion.orientation, body->solidVolumeM3},
            {floorBody->geometry, floorBody->motion.position,
             floorBody->motion.orientation, floorBody->solidVolumeM3});
        if (!floorContact.validInput || !floorContact.converged) {
            std::cout << "GJK_FAIL id=" << body->id
                      << " validInput=" << floorContact.validInput
                      << " converged=" << floorContact.converged
                      << " iterations=" << floorContact.gjkIterations
                      << " distance=" << floorContact.distance
                      << " normal=(" << floorContact.normal.x << ','
                      << floorContact.normal.y << ',' << floorContact.normal.z << ")\n";
        }
        if (!floorContact.validInput) return false;
        const float gap = floorContact.intersecting
            ? -floorContact.penetrationDepth : floorContact.distance;
        output.minimumFloorGap = std::min(output.minimumFloorGap, gap);
        output.maximumFloorGap = std::max(output.maximumFloorGap, gap);
        if (gap <= 0.001f) ++output.floorNearCount;
        if (floorContact.intersecting) ++output.floorIntersectingCount;
        if (grainCount > 1U && gap > 0.001f) {
            std::cout << "FLOOR_GAP id=" << body->id << " gap=" << gap
                      << " position=(" << body->motion.position.x << ','
                      << body->motion.position.y << ','
                      << body->motion.position.z << ")\n";
        }
    }

    std::vector<float> nearestNeighborGaps(
        grainCount, std::numeric_limits<float>::max());
    std::vector<std::uint64_t> nearestNeighborIds(grainCount, 0U);
    for (std::size_t i = 0; i < grainCount; ++i) {
        const auto* bodyA = bridge.simulationWorld().findBody(i + 1U);
        for (std::size_t j = i + 1U; j < grainCount; ++j) {
            const auto* bodyB = bridge.simulationWorld().findBody(j + 1U);
            if (!bodyA || !bodyB) return false;
            const ConvexInstance shapeA{
                bodyA->geometry, bodyA->motion.position,
                bodyA->motion.orientation, bodyA->solidVolumeM3};
            const ConvexInstance shapeB{
                bodyB->geometry, bodyB->motion.position,
                bodyB->motion.orientation, bodyB->solidVolumeM3};
            const Aabb boundsA = computeWorldAabb(shapeA);
            const Aabb boundsB = computeWorldAabb(shapeB);
            if (!boundsA.valid || !boundsB.valid) return false;
            if (!overlaps(boundsA, boundsB, 0.001f)) {
                const Vec3 boxGap{
                    std::max({boundsA.minimum.x - boundsB.maximum.x,
                              boundsB.minimum.x - boundsA.maximum.x, 0.0f}),
                    std::max({boundsA.minimum.y - boundsB.maximum.y,
                              boundsB.minimum.y - boundsA.maximum.y, 0.0f}),
                    std::max({boundsA.minimum.z - boundsB.maximum.z,
                              boundsB.minimum.z - boundsA.maximum.z, 0.0f})
                };
                const float lowerBoundGap = boxGap.length();
                if (lowerBoundGap < nearestNeighborGaps[i]) {
                    nearestNeighborGaps[i] = lowerBoundGap;
                    nearestNeighborIds[i] = bodyB->id;
                }
                if (lowerBoundGap < nearestNeighborGaps[j]) {
                    nearestNeighborGaps[j] = lowerBoundGap;
                    nearestNeighborIds[j] = bodyA->id;
                }
                continue;
            }
            const ConvexContact contact = collideConvex(shapeA, shapeB);
            if (!contact.validInput || !contact.converged) {
                std::cerr << "PAIR_GJK_ERROR " << label
                          << " pair=" << bodyA->id << ',' << bodyB->id
                          << " validInput=" << contact.validInput
                          << " converged=" << contact.converged
                          << " iterations=" << contact.gjkIterations
                          << " distance=" << contact.distance << '\\n';
                return false;
            }
            const float pairGap = contact.intersecting
                ? -contact.penetrationDepth : contact.distance;
            if (pairGap < nearestNeighborGaps[i]) {
                nearestNeighborGaps[i] = pairGap;
                nearestNeighborIds[i] = bodyB->id;
            }
            if (pairGap < nearestNeighborGaps[j]) {
                nearestNeighborGaps[j] = pairGap;
                nearestNeighborIds[j] = bodyA->id;
            }
            if (contact.intersecting && contact.penetrationValid) {
                ++output.initialOverlaps;
                output.maximumInitialPenetration = std::max(
                    output.maximumInitialPenetration, contact.penetrationDepth);
                std::cerr << "INITIAL_OVERLAP " << label
                          << " pair=" << bodyA->id << ',' << bodyB->id
                          << " depth=" << contact.penetrationDepth << " m\\n";
            }
        }
    }
    double nearestGapSum = 0.0;
    for (float gap : nearestNeighborGaps) {
        if (!std::isfinite(gap)) return false;
        nearestGapSum += gap;
        output.maximumNearestNeighborGap = std::max(
            output.maximumNearestNeighborGap, gap);
        if (gap <= 0.001f) ++output.grainsWithNearNeighbor;
    }
    output.meanNearestNeighborGap = static_cast<float>(
        nearestGapSum / static_cast<double>(grainCount));
    if (stablePyramid && stableOrientation) {
        for (std::size_t i = 0; i < grainCount; ++i) {
            std::cout << "NEAREST id=" << (i + 1U)
                      << " other=" << nearestNeighborIds[i]
                      << " gap=" << nearestNeighborGaps[i] << " m\\n";
        }
    }
    if (stablePyramid && stableOrientation &&
        output.initialOverlaps != 0U && frames > 1) {
        std::cerr << "FAIL: stable resting heap starts with "
                  << output.initialOverlaps << " overlapping grain pairs; maxDepth="
                  << output.maximumInitialPenetration << " m.\n";
        return false;
    }

    constexpr float dt = 1.0f / 120.0f;
    double energySum = 0.0;
    double speedSquaredSum = 0.0;
    std::size_t samples = 0U;
    for (int frame = 0; frame < frames; ++frame) {
        const auto step = bridge.step(particles, dt);
        if (!step.valid) {
            std::cerr << "CASE_ERROR " << label << " frame=" << frame
                      << " error=" << static_cast<int>(step.error) << '\n';
            return false;
        }
        if (frame == 0) {
            output.firstStepContacts = step.simulation.confirmedContacts;
            output.firstStepSolvedPairs = step.simulation.solvedPairs;
            output.firstStepMaxPenetration = step.simulation.maximumPenetrationDepth;
            output.firstStepNormalImpulse = step.simulation.totalNormalImpulseNs;
            output.firstNarrowPhaseTests = step.simulation.narrowPhaseTests;
            output.firstInvalidPairs = step.simulation.invalidNarrowPhasePairs;
            output.firstTouchingPairs = step.simulation.touchingPairs;
            output.firstInvalidManifolds = step.simulation.invalidManifoldPairs;
            output.firstInvalidSolvers = step.simulation.invalidSolverPairs;
            output.firstInvalidGjkInputs = step.simulation.invalidGjkInputPairs;
            output.firstNonConvergedGjk = step.simulation.nonConvergedGjkPairs;
            output.firstMaximumGjkIterations = step.simulation.maximumGjkIterationsUsed;
            output.firstCandidates = step.simulation.broadPhase.candidatePairs;
        }
        if (frame >= std::max(frames - 240, 0)) {
            double energy = 0.0;
            double speedSquared = 0.0;
            for (std::size_t i = 0; i < grainCount; ++i) {
                const auto* body = bridge.simulationWorld().findBody(i + 1U);
                if (!body) return false;
                const Vec3 v = body->motion.linearVelocity;
                const float speed = v.length();
                energy += 0.5 * body->motion.massProperties.massKg *
                    static_cast<double>(v.lengthSquared());
                speedSquared += static_cast<double>(v.lengthSquared());
                output.maximumSpeed = std::max(output.maximumSpeed, speed);
                output.maximumAngularSpeed = std::max(
                    output.maximumAngularSpeed, body->motion.angularVelocity.length());
                if (body->isSleeping) ++output.sleeping;
            }
            energySum += energy;
            speedSquaredSum += speedSquared / static_cast<double>(grainCount);
            ++samples;
        }
    }
    output.meanKineticJ = energySum / static_cast<double>(samples);
    output.meanRmsSpeed = std::sqrt(
        speedSquaredSum / static_cast<double>(samples));
    Vec3 center{};
    float totalMass = 0.0f;
    for (std::size_t i = 0; i < grainCount; ++i) {
        const auto* body = bridge.simulationWorld().findBody(i + 1U);
        if (!body) return false;
        center += body->motion.position * body->motion.massProperties.massKg;
        totalMass += body->motion.massProperties.massKg;
    }
    center = center / totalMass;
    Vec3 initialCenter{};
    for (std::size_t i = 0; i < grainCount; ++i) {
        const auto* body = bridge.simulationWorld().findBody(i + 1U);
        initialCenter += reference[i] * body->motion.massProperties.massKg;
    }
    initialCenter = initialCenter / totalMass;
    output.centerOfMassDrift = (center - initialCenter).length();
    for (std::size_t i = 0; i < grainCount; ++i) {
        const auto* body = bridge.simulationWorld().findBody(i + 1U);
        if (!body) return false;
        const float speed = body->motion.linearVelocity.length();
        output.finalMaximumSpeed = std::max(output.finalMaximumSpeed, speed);
        if (body->isSleeping) ++output.finalSleeping;
        if (speed > 0.02f) ++output.finalMoving;
    }
    if (grainCount == 1U) {
        const auto* body = bridge.simulationWorld().findBody(1U);
        const auto* floor = bridge.simulationWorld().findBody(1000000000ULL);
        if (!body || !floor) return false;
        output.finalVelocity = body->motion.linearVelocity;
        const ConvexContact floorContact = collideConvex(
            {floor->geometry, floor->motion.position, floor->motion.orientation,
             floor->solidVolumeM3},
            {body->geometry, body->motion.position, body->motion.orientation,
             body->solidVolumeM3});
        output.finalFloorNormal = floorContact.normal;
        output.finalFloorDistance = floorContact.distance;
        output.finalFloorIntersecting = floorContact.intersecting;
    }

    std::cout << "HEAP_DIAG case=" << label
              << " meanKineticJ=" << output.meanKineticJ
              << " meanRmsSpeed=" << output.meanRmsSpeed
              << " maxSpeed=" << output.maximumSpeed
              << " maxAngularSpeed=" << output.maximumAngularSpeed
              << " comDrift=" << output.centerOfMassDrift
              << " sleepingSamples=" << output.sleeping
              << " initialOverlaps=" << output.initialOverlaps
              << " maxInitialPenetration=" << output.maximumInitialPenetration
              << " finalSleeping=" << output.finalSleeping
              << " finalMoving=" << output.finalMoving
              << " finalMaxSpeed=" << output.finalMaximumSpeed
              << " firstContacts=" << output.firstStepContacts
              << " firstSolved=" << output.firstStepSolvedPairs
              << " firstPenetration=" << output.firstStepMaxPenetration
              << " firstImpulse=" << output.firstStepNormalImpulse
              << " floorMinGap=" << output.minimumFloorGap
              << " floorMaxGap=" << output.maximumFloorGap
              << " floorNear=" << output.floorNearCount
              << " floorIntersecting=" << output.floorIntersectingCount
              << " candidates=" << output.firstCandidates
              << " narrowTests=" << output.firstNarrowPhaseTests
              << " invalidPairs=" << output.firstInvalidPairs
              << " invalidManifolds=" << output.firstInvalidManifolds
              << " invalidSolvers=" << output.firstInvalidSolvers
              << " invalidGjkInputs=" << output.firstInvalidGjkInputs
              << " nonConvergedGjk=" << output.firstNonConvergedGjk
              << " maxGjkIterations=" << output.firstMaximumGjkIterations
              << " touchingPairs=" << output.firstTouchingPairs
              << " grainsWithNearNeighbor=" << output.grainsWithNearNeighbor
              << " meanNearestGap=" << output.meanNearestNeighborGap
              << " maxNearestGap=" << output.maximumNearestNeighborGap;
    if (grainCount == 1U) {
        std::cout << " finalV=(" << output.finalVelocity.x << ','
                  << output.finalVelocity.y << ',' << output.finalVelocity.z << ')'
                  << " floorN=(" << output.finalFloorNormal.x << ','
                  << output.finalFloorNormal.y << ',' << output.finalFloorNormal.z << ')'
                  << " floorDistance=" << output.finalFloorDistance
                  << " floorIntersecting=" << output.finalFloorIntersecting;
    }
    std::cout << '\n';
    return true;
}
}

int main() {
    Result singleRestingGrain;
    Result flatUniformGrains;
    Result flatFacetedGrains;
    Result heapFacetedHighDampingGrains;
    Result heapNoGravity;
    if (!runCase("single_resting_grain", 0.05f, 0.006f, 0.5f,
                 singleRestingGrain, false, true, 1.5f, 3.0f, false,
                 0.08f, 0.025f, 0.0f, true) ||
        !runCase("flat_uniform_icosahedra", 0.05f, 0.006f, 0.5f,
                 flatUniformGrains, true, false, 1.5f, 3.0f, false,
                 0.08f, 0.025f, 0.0f, true, true) ||
        !runCase("flat_faceted_pebbles_30s", 0.05f, 0.006f, 0.5f,
                 flatFacetedGrains, true, false, 1.5f, 3.0f, false,
                 0.08f, 0.025f, 0.0f, true, false, 3600) ||
        !runCase("heap_faceted_pebbles_120s", 0.05f, 0.006f, 0.5f,
                 heapFacetedHighDampingGrains, false, false, 1.5f, 3.0f, true,
                 0.08f, 0.025f, 0.0f, true, false, 14400) ||
        !runCase("heap_no_gravity_30s", 0.05f, 0.006f, 0.5f,
                 heapNoGravity, false, false, 1.5f, 3.0f, true,
                 0.08f, 0.025f, 0.0f, true, false, 3600,
                 false, false, 2.0f, 0.0f)) {
        return 1;
    }
    if (singleRestingGrain.finalSleeping != 1U ||
        singleRestingGrain.finalMoving != 0U) {
        std::cerr << "FAIL: an isolated stable-face grain did not sleep.\n";
        return 1;
    }
    for (const Result* result : {
             &singleRestingGrain, &flatUniformGrains, &flatFacetedGrains,
             &heapFacetedHighDampingGrains, &heapNoGravity}) {
        if (result->firstNonConvergedGjk != 0U ||
            result->firstInvalidGjkInputs != 0U) {
            std::cerr << "FAIL: initial near-contact GJK pair did not converge.\n";
            return 1;
        }
    }
    std::cout << "PASS: resting-grain contact and 30-grain pile diagnostic.\n";
    return 0;
}
