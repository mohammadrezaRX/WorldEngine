#include "YourWorld/Physics/BPSNext/BranchingEngine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

struct Double3 final {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Double3 toDouble(const Vec3& value) noexcept {
    return {value.x, value.y, value.z};
}

Double3 operator+(const Double3& a, const Double3& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Double3 operator-(const Double3& a, const Double3& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Double3 operator*(const Double3& value, double scalar) noexcept {
    return {value.x * scalar, value.y * scalar, value.z * scalar};
}

Double3 crossD(const Double3& a, const Double3& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

double dotD(const Double3& a, const Double3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double lengthSquaredD(const Double3& value) noexcept {
    return dotD(value, value);
}

double lengthD(const Double3& value) noexcept {
    return std::sqrt(lengthSquaredD(value));
}

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w) &&
        std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

bool finitePositive(float value) noexcept {
    return std::isfinite(value) && value > 0.0f;
}

double quaternionLengthSquared(const Quaternion& value) noexcept {
    return static_cast<double>(value.w) * value.w +
        static_cast<double>(value.x) * value.x +
        static_cast<double>(value.y) * value.y +
        static_cast<double>(value.z) * value.z;
}

Quaternion normalized(Quaternion value) noexcept {
    const double lengthSquared = quaternionLengthSquared(value);
    if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-20) {
        return {};
    }
    const float inverseLength =
        static_cast<float>(1.0 / std::sqrt(lengthSquared));
    value.w *= inverseLength;
    value.x *= inverseLength;
    value.y *= inverseLength;
    value.z *= inverseLength;
    return value;
}

Quaternion conjugate(const Quaternion& value) noexcept {
    return {value.w, -value.x, -value.y, -value.z};
}

Vec3 rotateVector(const Vec3& value, const Quaternion& orientation) noexcept {
    const Vec3 vectorPart{orientation.x, orientation.y, orientation.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * orientation.w +
        cross(vectorPart, twiceCross);
}

Vec3 inverseRotateVector(
    const Vec3& value, const Quaternion& orientation) noexcept {
    return rotateVector(value, conjugate(orientation));
}

Vec3 toVec3(const Double3& value) noexcept {
    return {
        static_cast<float>(value.x),
        static_cast<float>(value.y),
        static_cast<float>(value.z)
    };
}

struct PolyMesh final {
    std::vector<Vec3> vertices;
    std::vector<Triangle> triangles;
};

double signedVolumeAndCentroid(
    const std::vector<Vec3>& vertices,
    const std::vector<Triangle>& triangles,
    Double3& centroid) noexcept {
    if (vertices.size() < 4U || triangles.size() < 4U) return 0.0;

    Double3 reference{};
    for (const Vec3& vertex : vertices) {
        reference = reference + toDouble(vertex);
    }
    reference = reference * (1.0 / static_cast<double>(vertices.size()));

    double signedVolume = 0.0;
    Double3 firstMoment{};
    for (const Triangle& triangle : triangles) {
        if (triangle.a >= vertices.size() ||
            triangle.b >= vertices.size() ||
            triangle.c >= vertices.size()) {
            return 0.0;
        }
        const Double3 a = toDouble(vertices[triangle.a]) - reference;
        const Double3 b = toDouble(vertices[triangle.b]) - reference;
        const Double3 c = toDouble(vertices[triangle.c]) - reference;
        const double tetraVolume = dotD(a, crossD(b, c)) / 6.0;
        signedVolume += tetraVolume;
        firstMoment = firstMoment +
            (a + b + c) * (tetraVolume / 4.0);
    }

    if (!std::isfinite(signedVolume) ||
        std::abs(signedVolume) <= 1.0e-18) {
        return 0.0;
    }
    centroid = reference + firstMoment * (1.0 / signedVolume);
    if (!std::isfinite(centroid.x) ||
        !std::isfinite(centroid.y) ||
        !std::isfinite(centroid.z)) {
        return 0.0;
    }
    return signedVolume;
}

Vec3 snapToPlane(
    const Vec3& point, const Vec3& normal,
    float planeOffset, float tolerance) noexcept {
    const float distance = dot(point, normal) - planeOffset;
    if (std::abs(distance) <= tolerance) {
        return point - normal * distance;
    }
    return point;
}

Vec3 intersectionPoint(
    const Vec3& a, const Vec3& b,
    const Vec3& normal, float planeOffset) noexcept {
    const float distanceA = dot(a, normal) - planeOffset;
    const float distanceB = dot(b, normal) - planeOffset;
    const float denominator = distanceA - distanceB;
    if (std::abs(denominator) <= 1.0e-20f) return a;
    const float t = std::clamp(distanceA / denominator, 0.0f, 1.0f);
    return a + (b - a) * t;
}

void addUniquePoint(
    std::vector<Vec3>& points, const Vec3& point,
    float toleranceSquared) {
    for (const Vec3& existing : points) {
        if ((existing - point).lengthSquared() <= toleranceSquared) {
            return;
        }
    }
    points.push_back(point);
}

std::vector<Vec3> clipTriangle(
    const std::array<Vec3, 3>& triangle,
    const Vec3& normal,
    float planeOffset,
    bool keepPositive,
    float tolerance) {
    std::array<Vec3, 3> points{
        snapToPlane(triangle[0], normal, planeOffset, tolerance),
        snapToPlane(triangle[1], normal, planeOffset, tolerance),
        snapToPlane(triangle[2], normal, planeOffset, tolerance)
    };
    std::array<float, 3> distances{};
    for (std::size_t i = 0U; i < 3U; ++i) {
        distances[i] = dot(points[i], normal) - planeOffset;
    }

    std::vector<Vec3> output;
    output.reserve(4U);
    for (std::size_t i = 0U; i < 3U; ++i) {
        const std::size_t previous = (i + 2U) % 3U;
        const bool previousInside = keepPositive
            ? distances[previous] >= 0.0f
            : distances[previous] <= 0.0f;
        const bool currentInside = keepPositive
            ? distances[i] >= 0.0f
            : distances[i] <= 0.0f;

        if (previousInside != currentInside) {
            const Vec3 crossing = intersectionPoint(
                points[previous], points[i], normal, planeOffset);
            output.push_back(crossing);
        }
        if (currentInside) output.push_back(points[i]);
    }

    std::vector<Vec3> cleaned;
    cleaned.reserve(output.size());
    for (const Vec3& point : output) {
        if (cleaned.empty() ||
            (cleaned.back() - point).lengthSquared() > tolerance * tolerance) {
            cleaned.push_back(point);
        }
    }
    if (cleaned.size() > 1U &&
        (cleaned.front() - cleaned.back()).lengthSquared() <=
            tolerance * tolerance) {
        cleaned.pop_back();
    }
    return cleaned;
}

std::uint32_t appendVertex(
    PolyMesh& mesh, const Vec3& point, float toleranceSquared) {
    for (std::size_t i = 0U; i < mesh.vertices.size(); ++i) {
        if ((mesh.vertices[i] - point).lengthSquared() <= toleranceSquared) {
            return static_cast<std::uint32_t>(i);
        }
    }
    mesh.vertices.push_back(point);
    return static_cast<std::uint32_t>(mesh.vertices.size() - 1U);
}

bool appendTriangle(
    PolyMesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c,
    float tolerance) {
    const Vec3 areaVector = cross(b - a, c - a);
    if (!finite(areaVector) ||
        areaVector.lengthSquared() <= tolerance * tolerance *
            tolerance * tolerance) {
        return true;
    }

    const float toleranceSquared = tolerance * tolerance;
    const std::uint32_t ia = appendVertex(mesh, a, toleranceSquared);
    const std::uint32_t ib = appendVertex(mesh, b, toleranceSquared);
    const std::uint32_t ic = appendVertex(mesh, c, toleranceSquared);
    if (ia == ib || ib == ic || ic == ia) return true;
    mesh.triangles.push_back({ia, ib, ic});
    return true;
}

bool appendPolygon(
    PolyMesh& mesh, const std::vector<Vec3>& polygon,
    float tolerance) {
    if (polygon.size() < 3U) return true;

    Vec3 polygonCenter{};
    for (const Vec3& point : polygon) polygonCenter += point;
    polygonCenter *= 1.0f / static_cast<float>(polygon.size());

    Vec3 polygonNormal{};
    for (std::size_t i = 0U; i < polygon.size(); ++i) {
        polygonNormal += cross(
            polygon[i] - polygonCenter,
            polygon[(i + 1U) % polygon.size()] - polygonCenter);
    }
    if (polygonNormal.lengthSquared() <=
        tolerance * tolerance * tolerance * tolerance) {
        return true; // A tangent/degenerate clipped triangle has no face area.
    }

    const std::size_t initialTriangleCount = mesh.triangles.size();
    // Center triangulation preserves every clipped boundary segment, even
    // when the original triangle intersects the plane at collinear vertices.
    for (std::size_t i = 0U; i < polygon.size(); ++i) {
        const std::size_t next = (i + 1U) % polygon.size();
        if (!appendTriangle(
                mesh, polygonCenter, polygon[i], polygon[next], tolerance)) {
            return false;
        }
    }
    return mesh.triangles.size() > initialTriangleCount;
}

bool appendCap(
    PolyMesh& mesh,
    std::vector<Vec3> capPoints,
    const Vec3& splitNormal,
    bool positiveSide,
    double parentWindingSign,
    float tolerance) {
    std::vector<Vec3> uniquePoints;
    uniquePoints.reserve(capPoints.size());
    for (const Vec3& point : capPoints) {
        addUniquePoint(uniquePoints, point, tolerance * tolerance);
    }
    if (uniquePoints.size() < 3U) return false;

    Vec3 center{};
    for (const Vec3& point : uniquePoints) center += point;
    center *= 1.0f / static_cast<float>(uniquePoints.size());

    const Vec3 reference = std::abs(splitNormal.x) < 0.8f
        ? Vec3{1.0f, 0.0f, 0.0f}
        : Vec3{0.0f, 1.0f, 0.0f};
    const Vec3 tangentU = cross(splitNormal, reference).normalized();
    const Vec3 tangentV = cross(splitNormal, tangentU).normalized();

    std::sort(
        uniquePoints.begin(), uniquePoints.end(),
        [&center, &tangentU, &tangentV](const Vec3& a, const Vec3& b) {
            const Vec3 da = a - center;
            const Vec3 db = b - center;
            const float angleA = std::atan2(
                dot(da, tangentV), dot(da, tangentU));
            const float angleB = std::atan2(
                dot(db, tangentV), dot(db, tangentU));
            return angleA < angleB;
        });

    const Vec3 desiredNormal = splitNormal *
        static_cast<float>((positiveSide ? -1.0 : 1.0) * parentWindingSign);
    if (dot(splitNormal, desiredNormal) < 0.0f) {
        std::reverse(uniquePoints.begin(), uniquePoints.end());
    }

    const std::size_t initialTriangleCount = mesh.triangles.size();
    // A boundary fan can skip collinear boundary vertices and create T-junctions
    // against clipped source faces. A center fan preserves every cap edge.
    for (std::size_t i = 0U; i < uniquePoints.size(); ++i) {
        const std::size_t next = (i + 1U) % uniquePoints.size();
        if (!appendTriangle(
                mesh, center, uniquePoints[i], uniquePoints[next], tolerance)) {
            return false;
        }
    }
    return mesh.triangles.size() > initialTriangleCount;
}

bool buildClippedHalf(
    const ParticleGeometry& parentGeometry,
    float parentScale,
    const Vec3& splitNormal,
    float planeOffset,
    bool keepPositive,
    double parentWindingSign,
    float tolerance,
    const BPSBranchSettings& settings,
    const std::vector<Vec3>& sharedCapPoints,
    PolyMesh& output) {
    output = {};
    const auto& sourceVertices = parentGeometry.vertices();
    const auto& sourceTriangles = parentGeometry.triangles();

    for (const Triangle& triangle : sourceTriangles) {
        const std::array<Vec3, 3> points{
            sourceVertices[triangle.a] * parentScale,
            sourceVertices[triangle.b] * parentScale,
            sourceVertices[triangle.c] * parentScale
        };
        std::vector<Vec3> clipped = clipTriangle(
            points, splitNormal, planeOffset, keepPositive, tolerance);
        if (clipped.size() >= 3U &&
            !appendPolygon(output, clipped, tolerance)) {
            return false;
        }
        if (output.vertices.size() > settings.maximumChildVertices ||
            output.triangles.size() > settings.maximumChildTriangles) {
            return false;
        }
    }

    if (!appendCap(
            output, sharedCapPoints, splitNormal, keepPositive,
            parentWindingSign, tolerance)) {
        return false;
    }
    return output.vertices.size() >= 4U &&
        output.triangles.size() >= 4U &&
        output.vertices.size() <= settings.maximumChildVertices &&
        output.triangles.size() <= settings.maximumChildTriangles;
}

bool validSettings(const BPSBranchSettings& settings) noexcept {
    return finitePositive(settings.geometryToleranceMeters) &&
        std::isfinite(settings.minimumChildVolumeRatio) &&
        settings.minimumChildVolumeRatio > 0.0f &&
        settings.minimumChildVolumeRatio < 0.5f &&
        std::isfinite(settings.conservationRelativeTolerance) &&
        settings.conservationRelativeTolerance > 0.0f &&
        settings.conservationRelativeTolerance <= 1.0e-2f &&
        settings.maximumChildVertices >= 4U &&
        settings.maximumChildTriangles >= 4U;
}

bool nearScalar(
    double actual, double expected, double relativeTolerance) noexcept {
    const double scale = std::max(std::abs(expected), 1.0e-30);
    return std::isfinite(actual) &&
        std::abs(actual - expected) <= relativeTolerance * scale + 1.0e-30;
}

bool nearVector(
    const Vec3& actual, const Vec3& expected,
    double relativeTolerance, double referenceScale = 0.0) noexcept {
    const double error = lengthD(toDouble(actual) - toDouble(expected));
    const double scale = std::max({
        lengthD(toDouble(expected)), std::abs(referenceScale), 1.0e-30
    });
    return std::isfinite(error) &&
        error <= relativeTolerance * scale + 1.0e-30;
}

} // namespace

BPSBranchResult BPSBranchingEngine::branch(
    BPSParticleSystem& particleSystem,
    std::uint64_t parentId,
    const ParticleGeometry& parentGeometry,
    std::uint64_t childAId,
    std::uint64_t childBId,
    const Vec3& splitNormalLocal,
    float splitOffsetFraction,
    const BPSBranchSettings& settings) const {
    BPSBranchResult result;
    result.parentId = parentId;

    const BPSNetworkParticle* parentParticle =
        particleSystem.findParticle(parentId);
    if (parentParticle == nullptr) {
        result.error = BPSBranchError::ParentNotFound;
        return result;
    }
    if (!particleSystem.lineage().childrenOf(parentId).empty()) {
        result.error = BPSBranchError::ParentAlreadyBranched;
        return result;
    }
    if (!parentGeometry.valid()) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }
    if (!validSettings(settings)) {
        result.error = BPSBranchError::InvalidSettings;
        return result;
    }
    if (childAId == 0U || childBId == 0U ||
        childAId == childBId || childAId == parentId ||
        childBId == parentId ||
        particleSystem.findParticle(childAId) != nullptr ||
        particleSystem.findParticle(childBId) != nullptr ||
        particleSystem.lineage().knows(childAId) ||
        particleSystem.lineage().knows(childBId)) {
        result.error = BPSBranchError::InvalidChildIds;
        return result;
    }
    if (!finite(splitNormalLocal) ||
        splitNormalLocal.lengthSquared() <= 1.0e-12f ||
        !std::isfinite(splitOffsetFraction) ||
        splitOffsetFraction <= 0.0f || splitOffsetFraction >= 1.0f) {
        result.error = BPSBranchError::InvalidSplitPlane;
        return result;
    }

    const BPSParticleState& parentState = parentParticle->state;
    const Quaternion orientation = normalized(parentState.orientation);
    if (!finite(parentState.position) || !finite(parentState.linearVelocity) ||
        !finite(parentState.angularMomentum) || !finite(orientation) ||
        !finitePositive(parentState.massKg) ||
        !finitePositive(parentState.solidVolumeM3)) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }

    const GeometryMassProperties parentMass = parentGeometry.makeMassProperties(
        parentState.massKg, parentState.solidVolumeM3);
    if (!parentMass.valid) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }

    const double scaleDouble = std::cbrt(
        static_cast<double>(parentState.solidVolumeM3) /
        parentGeometry.referenceVolume());
    if (!std::isfinite(scaleDouble) || scaleDouble <= 0.0 ||
        scaleDouble > std::numeric_limits<float>::max()) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }
    const float parentScale = static_cast<float>(scaleDouble);
    const Vec3 normal = splitNormalLocal.normalized();

    float minimumProjection = std::numeric_limits<float>::max();
    float maximumProjection = -std::numeric_limits<float>::max();
    for (const Vec3& vertex : parentGeometry.vertices()) {
        const float projection = dot(vertex * parentScale, normal);
        minimumProjection = std::min(minimumProjection, projection);
        maximumProjection = std::max(maximumProjection, projection);
    }
    const float projectionRange = maximumProjection - minimumProjection;
    const float tolerance = std::max(
        settings.geometryToleranceMeters,
        parentMass.boundingRadiusM * 1.0e-7f);
    if (!std::isfinite(projectionRange) ||
        projectionRange <= 2.0f * tolerance) {
        result.error = BPSBranchError::InvalidSplitPlane;
        return result;
    }
    const float planeOffset = minimumProjection +
        projectionRange * splitOffsetFraction;
    if (planeOffset <= minimumProjection + tolerance ||
        planeOffset >= maximumProjection - tolerance) {
        result.error = BPSBranchError::DegenerateSplit;
        return result;
    }

    Double3 parentCentroid{};
    const double signedParentVolume = signedVolumeAndCentroid(
        parentGeometry.vertices(), parentGeometry.triangles(),
        parentCentroid);
    if (!std::isfinite(signedParentVolume) ||
        std::abs(signedParentVolume) <= 1.0e-18) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }
    const double parentWindingSign = signedParentVolume >= 0.0 ? 1.0 : -1.0;

    // Gather all plane intersections once so both child caps use the same
    // coordinates and can be verified as the two sides of one partition.
    std::vector<Vec3> capPoints;
    capPoints.reserve(parentGeometry.triangles().size() / 2U + 8U);
    const float toleranceSquared = tolerance * tolerance;
    for (const Triangle& triangle : parentGeometry.triangles()) {
        const std::array<Vec3, 3> points{
            parentGeometry.vertices()[triangle.a] * parentScale,
            parentGeometry.vertices()[triangle.b] * parentScale,
            parentGeometry.vertices()[triangle.c] * parentScale
        };
        std::array<Vec3, 3> snapped{};
        std::array<float, 3> distances{};
        for (std::size_t i = 0U; i < 3U; ++i) {
            snapped[i] = snapToPlane(
                points[i], normal, planeOffset, tolerance);
            distances[i] = dot(snapped[i], normal) - planeOffset;
            if (std::abs(distances[i]) <= tolerance) {
                addUniquePoint(capPoints, snapped[i], toleranceSquared);
            }
        }
        for (std::size_t i = 0U; i < 3U; ++i) {
            const std::size_t next = (i + 1U) % 3U;
            if ((distances[i] < 0.0f && distances[next] > 0.0f) ||
                (distances[i] > 0.0f && distances[next] < 0.0f)) {
                addUniquePoint(
                    capPoints,
                    intersectionPoint(
                        snapped[i], snapped[next], normal, planeOffset),
                    toleranceSquared);
            }
        }
    }
    if (capPoints.size() < 3U) {
        result.error = BPSBranchError::DegenerateSplit;
        return result;
    }

    PolyMesh positiveMesh;
    PolyMesh negativeMesh;
    const bool positiveMeshValid = buildClippedHalf(
        parentGeometry, parentScale, normal, planeOffset, true,
        parentWindingSign, tolerance, settings, capPoints, positiveMesh);
    const bool negativeMeshValid = buildClippedHalf(
        parentGeometry, parentScale, normal, planeOffset, false,
        parentWindingSign, tolerance, settings, capPoints, negativeMesh);
    if (!positiveMeshValid || !negativeMeshValid) {
        result.error = BPSBranchError::ChildGeometryBuildFailed;
        return result;
    }

    Double3 positiveCentroid{};
    Double3 negativeCentroid{};
    const double positiveSignedVolume = signedVolumeAndCentroid(
        positiveMesh.vertices, positiveMesh.triangles, positiveCentroid);
    const double negativeSignedVolume = signedVolumeAndCentroid(
        negativeMesh.vertices, negativeMesh.triangles, negativeCentroid);
    const double positiveVolume = std::abs(positiveSignedVolume);
    const double negativeVolume = std::abs(negativeSignedVolume);
    if (!std::isfinite(positiveVolume) || !std::isfinite(negativeVolume) ||
        positiveVolume <= 0.0 || negativeVolume <= 0.0) {
        result.error = BPSBranchError::ChildGeometryBuildFailed;
        return result;
    }

    const double parentVolume = parentState.solidVolumeM3;
    const double positiveRatio = positiveVolume / parentVolume;
    const double negativeRatio = negativeVolume / parentVolume;
    result.metrics.parentVolumeM3 = parentState.solidVolumeM3;
    result.metrics.childVolumeSumM3 = static_cast<float>(
        positiveVolume + negativeVolume);
    result.metrics.parentMassKg = parentState.massKg;
    result.metrics.minimumChildVolumeRatio = static_cast<float>(
        std::min(positiveRatio, negativeRatio));
    if (positiveRatio < settings.minimumChildVolumeRatio ||
        negativeRatio < settings.minimumChildVolumeRatio) {
        result.error = BPSBranchError::ChildVolumeTooSmall;
        return result;
    }
    if (!nearScalar(
            positiveVolume + negativeVolume, parentVolume,
            settings.conservationRelativeTolerance)) {
        result.error = BPSBranchError::VolumeNotConserved;
        return result;
    }

    BPSBranchChild positiveChild;
    BPSBranchChild negativeChild;
    positiveChild.id = childAId;
    negativeChild.id = childBId;
    const bool positiveGeometryValid = positiveChild.geometry.buildConvex(
        std::move(positiveMesh.vertices),
        std::move(positiveMesh.triangles));
    const bool negativeGeometryValid = negativeChild.geometry.buildConvex(
        std::move(negativeMesh.vertices),
        std::move(negativeMesh.triangles));
    if (!positiveGeometryValid || !negativeGeometryValid) {
        result.error = BPSBranchError::ChildGeometryBuildFailed;
        return result;
    }

    const float positiveChildVolume = static_cast<float>(
        positiveChild.geometry.referenceVolume());
    const float negativeChildVolume = static_cast<float>(
        negativeChild.geometry.referenceVolume());
    if (!finitePositive(positiveChildVolume) ||
        !finitePositive(negativeChildVolume)) {
        result.error = BPSBranchError::ChildGeometryBuildFailed;
        return result;
    }

    const float positiveMass = static_cast<float>(
        static_cast<double>(parentState.massKg) *
        (positiveChildVolume / parentVolume));
    const float negativeMass = parentState.massKg - positiveMass;
    if (!finitePositive(positiveMass) || !finitePositive(negativeMass)) {
        result.error = BPSBranchError::MassNotConserved;
        return result;
    }

    const GeometryMassProperties positiveMassProperties =
        positiveChild.geometry.makeMassProperties(
            positiveMass, positiveChildVolume);
    const GeometryMassProperties negativeMassProperties =
        negativeChild.geometry.makeMassProperties(
            negativeMass, negativeChildVolume);
    if (!positiveMassProperties.valid || !negativeMassProperties.valid) {
        result.error = BPSBranchError::ChildGeometryBuildFailed;
        return result;
    }

    const Vec3 parentAngularMomentumLocal = inverseRotateVector(
        parentState.angularMomentum, orientation);
    const Vec3 parentAngularVelocityLocal =
        parentMass.inverseInertiaMultiply(parentAngularMomentumLocal);
    const Vec3 parentAngularVelocityWorld =
        rotateVector(parentAngularVelocityLocal, orientation);
    if (!finite(parentAngularVelocityLocal) ||
        !finite(parentAngularVelocityWorld)) {
        result.error = BPSBranchError::InvalidParentGeometry;
        return result;
    }

    const Vec3 positiveOffsetLocal = toVec3(positiveCentroid);
    const Vec3 negativeOffsetLocal = toVec3(negativeCentroid);
    const Vec3 positiveOffsetWorld =
        rotateVector(positiveOffsetLocal, orientation);
    const Vec3 negativeOffsetWorld =
        rotateVector(negativeOffsetLocal, orientation);

    const auto initializeChild = [&](
        BPSBranchChild& child,
        const Vec3& offsetWorld,
        const Vec3& localAngularMomentum,
        float childMass,
        float childVolume) {
        child.state.position = parentState.position + offsetWorld;
        child.state.orientation = orientation;
        child.state.linearVelocity = parentState.linearVelocity +
            cross(parentAngularVelocityWorld, offsetWorld);
        child.state.angularMomentum = rotateVector(
            localAngularMomentum, orientation);
        child.state.massKg = childMass;
        child.state.solidVolumeM3 = childVolume;
    };

    initializeChild(
        positiveChild, positiveOffsetWorld,
        positiveMassProperties.angularMomentum(parentAngularVelocityLocal),
        positiveMass, positiveChildVolume);
    initializeChild(
        negativeChild, negativeOffsetWorld,
        negativeMassProperties.angularMomentum(parentAngularVelocityLocal),
        negativeMass, negativeChildVolume);

    result.metrics.childVolumeSumM3 =
        positiveChildVolume + negativeChildVolume;
    result.metrics.childMassSumKg = positiveMass + negativeMass;

    const Vec3 parentLinearMomentum =
        parentState.linearMomentumKgMPerS();
    const Vec3 childrenLinearMomentum =
        positiveChild.state.linearMomentumKgMPerS() +
        negativeChild.state.linearMomentumKgMPerS();
    result.metrics.linearMomentumErrorKgMPerS =
        childrenLinearMomentum - parentLinearMomentum;

    const Vec3 positiveAngularMomentum = positiveChild.state.angularMomentum +
        cross(positiveOffsetWorld,
              positiveChild.state.linearMomentumKgMPerS());
    const Vec3 negativeAngularMomentum = negativeChild.state.angularMomentum +
        cross(negativeOffsetWorld,
              negativeChild.state.linearMomentumKgMPerS());
    result.metrics.angularMomentumErrorKgM2PerS =
        positiveAngularMomentum + negativeAngularMomentum -
        parentState.angularMomentum;

    const double parentKineticEnergy =
        0.5 * parentState.massKg *
            dotD(toDouble(parentState.linearVelocity),
                 toDouble(parentState.linearVelocity)) +
        0.5 * dotD(
            toDouble(parentAngularMomentumLocal),
            toDouble(parentAngularVelocityLocal));
    const Vec3 positiveLocalL = inverseRotateVector(
        positiveChild.state.angularMomentum, orientation);
    const Vec3 negativeLocalL = inverseRotateVector(
        negativeChild.state.angularMomentum, orientation);
    const double childKineticEnergyValue =
        0.5 * positiveMass * dotD(
            toDouble(positiveChild.state.linearVelocity),
            toDouble(positiveChild.state.linearVelocity)) +
        0.5 * negativeMass * dotD(
            toDouble(negativeChild.state.linearVelocity),
            toDouble(negativeChild.state.linearVelocity)) +
        0.5 * dotD(
            toDouble(positiveLocalL),
            toDouble(parentAngularVelocityLocal)) +
        0.5 * dotD(
            toDouble(negativeLocalL),
            toDouble(parentAngularVelocityLocal));
    result.metrics.kineticEnergyErrorJ = static_cast<float>(
        childKineticEnergyValue - parentKineticEnergy);

    const double toleranceRatio = settings.conservationRelativeTolerance;
    const double characteristicVelocity = std::max(
        parentState.linearVelocity.length(),
        parentAngularVelocityWorld.length() * parentMass.boundingRadiusM);
    const double linearMomentumScale =
        static_cast<double>(parentState.massKg) * characteristicVelocity;
    const double angularMomentumScale =
        linearMomentumScale * parentMass.boundingRadiusM;
    if (!nearScalar(
            result.metrics.childVolumeSumM3, parentVolume, toleranceRatio)) {
        result.error = BPSBranchError::VolumeNotConserved;
        return result;
    }
    if (!nearScalar(
            result.metrics.childMassSumKg, parentState.massKg, toleranceRatio)) {
        result.error = BPSBranchError::MassNotConserved;
        return result;
    }
    if (!nearVector(
            childrenLinearMomentum, parentLinearMomentum,
            toleranceRatio, linearMomentumScale)) {
        result.error = BPSBranchError::LinearMomentumNotConserved;
        return result;
    }
    const Vec3 totalChildrenAngular =
        positiveAngularMomentum + negativeAngularMomentum;
    if (!nearVector(
            totalChildrenAngular, parentState.angularMomentum,
            toleranceRatio, angularMomentumScale)) {
        result.error = BPSBranchError::AngularMomentumNotConserved;
        return result;
    }
    if (!nearScalar(
            childKineticEnergyValue, parentKineticEnergy, toleranceRatio)) {
        result.error = BPSBranchError::KineticEnergyNotConserved;
        return result;
    }

    // Reserve the returned geometry payload before committing the particle
    // system, so commit is not followed by a result-vector allocation.
    result.children.reserve(2U);
    std::vector<BPSParticleSeed> childSeeds;
    childSeeds.reserve(2U);
    childSeeds.push_back({childAId, positiveChild.state});
    childSeeds.push_back({childBId, negativeChild.state});
    if (!particleSystem.commitBranch(parentId, childSeeds)) {
        result.error = BPSBranchError::ParticleSystemCommitRejected;
        return result;
    }

    result.children.push_back(std::move(positiveChild));
    result.children.push_back(std::move(negativeChild));
    result.error = BPSBranchError::None;
    result.valid = true;
    return result;
}

} // namespace yw::physics::bpsnext
