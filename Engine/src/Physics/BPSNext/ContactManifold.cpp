#include "YourWorld/Physics/BPSNext/ContactManifold.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

constexpr std::uint32_t kInvalidFeature = 0xffffffffU;

bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finite(const Quaternion& q) noexcept {
    return std::isfinite(q.w) && std::isfinite(q.x) &&
        std::isfinite(q.y) && std::isfinite(q.z);
}

bool finitePositive(float value) noexcept {
    return std::isfinite(value) && value > 0.0f;
}

Quaternion normalized(Quaternion q) noexcept {
    const double n2 = static_cast<double>(q.w) * q.w +
        static_cast<double>(q.x) * q.x +
        static_cast<double>(q.y) * q.y +
        static_cast<double>(q.z) * q.z;
    if (!std::isfinite(n2) || n2 <= 1.0e-20) return {};
    const float inv = static_cast<float>(1.0 / std::sqrt(n2));
    q.w *= inv; q.x *= inv; q.y *= inv; q.z *= inv;
    return q;
}

Vec3 rotate(const Vec3& v, const Quaternion& q) noexcept {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(vectorPart, v) * 2.0f;
    return v + twiceCross * q.w + cross(vectorPart, twiceCross);
}

struct ProjectedPoint final {
    double x = 0.0;
    double y = 0.0;
    Vec3 world{};
};

struct Face final {
    Vec3 normal{};
    float plane = 0.0f;
    std::uint32_t feature = kInvalidFeature;
    std::vector<Vec3> polygon;
};

double cross2(const ProjectedPoint& o,
              const ProjectedPoint& a,
              const ProjectedPoint& b) noexcept {
    return (a.x - o.x) * (b.y - o.y) -
           (a.y - o.y) * (b.x - o.x);
}

std::vector<Vec3> convexFacePolygon(
    const std::vector<Vec3>& worldVertices,
    const Vec3& normal,
    float plane,
    float planeTolerance,
    const Vec3& tangentU) {
    std::vector<ProjectedPoint> projected;
    projected.reserve(worldVertices.size());
    const Vec3 tangentV = cross(normal, tangentU).normalized();

    for (const Vec3& p : worldVertices) {
        if (std::abs(dot(normal, p) - plane) > planeTolerance) continue;
        projected.push_back({
            static_cast<double>(dot(p, tangentU)),
            static_cast<double>(dot(p, tangentV)),
            p
        });
    }
    if (projected.size() < 3U) return {};

    std::sort(projected.begin(), projected.end(),
        [](const ProjectedPoint& lhs, const ProjectedPoint& rhs) {
            if (lhs.x != rhs.x) return lhs.x < rhs.x;
            return lhs.y < rhs.y;
        });

    std::vector<ProjectedPoint> hull;
    hull.reserve(projected.size() * 2U);
    for (const auto& p : projected) {
        while (hull.size() >= 2U &&
               cross2(hull[hull.size() - 2U], hull.back(), p) <= 1.0e-10) {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    const std::size_t lowerSize = hull.size();
    for (std::size_t i = projected.size() - 1U; i-- > 0U;) {
        const auto& p = projected[i];
        while (hull.size() > lowerSize &&
               cross2(hull[hull.size() - 2U], hull.back(), p) <= 1.0e-10) {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    if (!hull.empty()) hull.pop_back();
    if (hull.size() < 3U) return {};

    std::vector<Vec3> polygon;
    polygon.reserve(hull.size());
    for (const auto& p : hull) polygon.push_back(p.world);
    return polygon;
}

bool buildWorldFaces(
    const ConvexInstance& instance,
    const Quaternion& orientation,
    float tolerance,
    std::vector<Face>& output) {
    const auto& geometry = *instance.geometry;
    const double scale = std::cbrt(
        static_cast<double>(instance.solidVolumeM3) /
        geometry.referenceVolume());
    if (!std::isfinite(scale) || scale <= 0.0 ||
        scale > static_cast<double>(std::numeric_limits<float>::max())) {
        return false;
    }

    std::vector<Vec3> worldVertices;
    worldVertices.reserve(geometry.vertices().size());
    const float scaleF = static_cast<float>(scale);
    for (const Vec3& local : geometry.vertices()) {
        const Vec3 world = instance.position +
            rotate(local * scaleF, orientation);
        if (!finite(world)) return false;
        worldVertices.push_back(world);
    }

    float extent = 0.0f;
    for (const Vec3& p : worldVertices) {
        extent = std::max(extent, (p - instance.position).length());
    }
    const float planeTolerance = std::max(tolerance * 2.0f, extent * 1.0e-5f);

    for (std::uint32_t triangleIndex = 0U;
         triangleIndex < geometry.triangles().size(); ++triangleIndex) {
        const Triangle& triangle = geometry.triangles()[triangleIndex];
        const Vec3 a = worldVertices[triangle.a];
        const Vec3 b = worldVertices[triangle.b];
        const Vec3 c = worldVertices[triangle.c];
        Vec3 normal = cross(b - a, c - a).normalized();
        if (normal.lengthSquared() <= 0.9f) continue;

        const Vec3 triangleCenter = (a + b + c) / 3.0f;
        if (dot(normal, triangleCenter - instance.position) < 0.0f) {
            normal = -normal;
        }
        const float plane = dot(normal, a);

        auto existing = std::find_if(output.begin(), output.end(),
            [&](const Face& face) {
                return dot(face.normal, normal) >= 1.0f - 2.0e-5f &&
                    std::abs(face.plane - plane) <= planeTolerance;
            });
        if (existing != output.end()) continue;

        Vec3 tangent = (b - a).normalized();
        tangent = (tangent - normal * dot(tangent, normal)).normalized();
        if (tangent.lengthSquared() <= 0.9f) continue;

        Face face;
        face.normal = normal;
        face.plane = plane;
        face.feature = triangleIndex;
        face.polygon = convexFacePolygon(
            worldVertices, normal, plane, planeTolerance, tangent);
        if (face.polygon.size() >= 3U) output.push_back(std::move(face));
    }
    return !output.empty();
}

const Face* mostAligned(
    const std::vector<Face>& faces,
    const Vec3& direction,
    float& alignment) noexcept {
    const Face* best = nullptr;
    alignment = -std::numeric_limits<float>::max();
    for (const Face& face : faces) {
        const float value = dot(face.normal, direction);
        if (value > alignment) {
            alignment = value;
            best = &face;
        }
    }
    return best;
}

std::vector<Vec3> clipPolygon(
    std::vector<Vec3> subject,
    const std::vector<Vec3>& clipping,
    const Vec3& normal,
    float tolerance) {
    for (std::size_t edgeIndex = 0U;
         edgeIndex < clipping.size() && !subject.empty(); ++edgeIndex) {
        const Vec3 edgeStart = clipping[edgeIndex];
        const Vec3 edgeEnd = clipping[(edgeIndex + 1U) % clipping.size()];
        const Vec3 edge = edgeEnd - edgeStart;
        const float edgeLength = edge.length();
        if (edgeLength <= 1.0e-8f) continue;
        const float allowed = tolerance * edgeLength;

        std::vector<Vec3> output;
        output.reserve(subject.size() + 1U);
        Vec3 previous = subject.back();
        float previousDistance = dot(cross(edge, previous - edgeStart), normal);
        bool previousInside = previousDistance >= -allowed;

        for (const Vec3& current : subject) {
            const float currentDistance =
                dot(cross(edge, current - edgeStart), normal);
            const bool currentInside = currentDistance >= -allowed;
            if (currentInside != previousInside) {
                const float denominator = previousDistance - currentDistance;
                if (std::abs(denominator) > 1.0e-12f) {
                    const float t = std::clamp(
                        previousDistance / denominator, 0.0f, 1.0f);
                    output.push_back(previous + (current - previous) * t);
                }
            }
            if (currentInside) output.push_back(current);
            previous = current;
            previousDistance = currentDistance;
            previousInside = currentInside;
        }
        subject = std::move(output);
    }
    return subject;
}

void reducePoints(std::vector<ManifoldPoint>& points,
                  std::uint32_t maximumPoints) {
    if (points.size() <= maximumPoints) return;
    std::vector<ManifoldPoint> reduced;
    reduced.reserve(maximumPoints);
    for (std::uint32_t i = 0U; i < maximumPoints; ++i) {
        const std::size_t index = static_cast<std::size_t>(
            ((2ULL * i + 1ULL) * points.size()) /
            (2ULL * maximumPoints));
        reduced.push_back(points[std::min(index, points.size() - 1U)]);
    }
    points = std::move(reduced);
}

ContactManifold epaFallback(
    const ConvexContact& collision,
    std::uint32_t maximumPoints) {
    ContactManifold result;
    if (!collision.penetrationValid || maximumPoints == 0U) return result;
    ManifoldPoint point;
    point.pointA = collision.pointA;
    point.pointB = collision.pointB;
    point.position = (point.pointA + point.pointB) * 0.5f;
    point.separation = -std::max(collision.penetrationDepth, 0.0f);
    result.valid = true;
    result.usedEpaFallback = true;
    result.normal = collision.normal.normalized();
    result.penetrationDepth = std::max(collision.penetrationDepth, 0.0f);
    result.points.push_back(point);
    return result;
}

} // namespace

ContactManifold buildContactManifold(
    const ConvexInstance& a,
    const ConvexInstance& b,
    const ConvexContact& collision,
    const ContactManifoldSettings& settings) {
    ContactManifold invalid;
    if (!collision.validInput || !collision.converged ||
        !collision.intersecting || !collision.penetrationValid ||
        a.geometry == nullptr || b.geometry == nullptr ||
        !a.geometry->valid() || !b.geometry->valid() ||
        !finite(a.position) || !finite(b.position) ||
        !finite(a.orientation) || !finite(b.orientation) ||
        !finitePositive(a.solidVolumeM3) || !finitePositive(b.solidVolumeM3) ||
        !finite(collision.normal) || collision.normal.lengthSquared() <= 0.9f ||
        !std::isfinite(collision.penetrationDepth) ||
        collision.penetrationDepth < 0.0f ||
        settings.maximumPoints == 0U || settings.maximumPoints > 4U ||
        !std::isfinite(settings.clippingTolerance) ||
        settings.clippingTolerance < 0.0f ||
        !std::isfinite(settings.contactTolerance) ||
        settings.contactTolerance < 0.0f ||
        !std::isfinite(settings.minimumFaceAlignment) ||
        settings.minimumFaceAlignment < 0.0f ||
        settings.minimumFaceAlignment > 1.0f) {
        return invalid;
    }

    const Quaternion orientationA = normalized(a.orientation);
    const Quaternion orientationB = normalized(b.orientation);
    std::vector<Face> facesA;
    std::vector<Face> facesB;
    if (!buildWorldFaces(a, orientationA, settings.clippingTolerance, facesA) ||
        !buildWorldFaces(b, orientationB, settings.clippingTolerance, facesB)) {
        return epaFallback(collision, settings.maximumPoints);
    }

    const Vec3 epaNormal = collision.normal.normalized();
    float alignmentA = 0.0f;
    float alignmentB = 0.0f;
    const Face* faceA = mostAligned(facesA, epaNormal, alignmentA);
    const Face* faceB = mostAligned(facesB, -epaNormal, alignmentB);
    if (faceA == nullptr || faceB == nullptr ||
        std::max(alignmentA, alignmentB) < settings.minimumFaceAlignment) {
        return epaFallback(collision, settings.maximumPoints);
    }

    const bool referenceIsA = alignmentA >= alignmentB;
    const Face& reference = referenceIsA ? *faceA : *faceB;
    const Vec3 manifoldNormal = referenceIsA ? reference.normal : -reference.normal;
    const Face* incident = nullptr;
    float incidentAlignment = 0.0f;
    incident = mostAligned(
        referenceIsA ? facesB : facesA, -reference.normal, incidentAlignment);
    if (incident == nullptr || incident->polygon.size() < 3U) {
        return epaFallback(collision, settings.maximumPoints);
    }

    std::vector<Vec3> clipped = clipPolygon(
        incident->polygon, reference.polygon, reference.normal,
        settings.clippingTolerance);
    if (clipped.empty()) return epaFallback(collision, settings.maximumPoints);

    std::vector<ManifoldPoint> points;
    points.reserve(clipped.size());
    const Vec3 referenceOrigin = reference.polygon.front();
    const float duplicateToleranceSquared =
        std::max(settings.clippingTolerance * settings.clippingTolerance, 1.0e-12f);
    for (const Vec3& incidentPoint : clipped) {
        const float separation =
            dot(reference.normal, incidentPoint - referenceOrigin);
        if (!std::isfinite(separation) ||
            separation > settings.contactTolerance) continue;

        // Face clipping must not claim a deeper overlap than EPA validated.
        // Near-degenerate GJK/EPA directions can select unrelated support
        // faces; in that case preserve the EPA witness instead of creating
        // an artificial, deeply penetrating manifold.
        const float depthConsistencyTolerance = std::max(
            settings.contactTolerance * 4.0f,
            settings.clippingTolerance * 8.0f);
        const float maximumAllowedPenetration =
            collision.penetrationDepth + depthConsistencyTolerance;
        if (separation < -maximumAllowedPenetration) {
            return epaFallback(collision, settings.maximumPoints);
        }

        const Vec3 projectedReference =
            incidentPoint - reference.normal * separation;
        ManifoldPoint point;
        if (referenceIsA) {
            point.pointA = projectedReference;
            point.pointB = incidentPoint;
            point.featureA = reference.feature;
            point.featureB = incident->feature;
        } else {
            point.pointA = incidentPoint;
            point.pointB = projectedReference;
            point.featureA = incident->feature;
            point.featureB = reference.feature;
        }
        point.position = (point.pointA + point.pointB) * 0.5f;
        point.separation = separation;

        const bool duplicate = std::any_of(
            points.begin(), points.end(), [&](const ManifoldPoint& existing) {
                return (existing.position - point.position).lengthSquared() <=
                    duplicateToleranceSquared;
            });
        if (!duplicate) points.push_back(point);
    }

    if (points.empty()) return epaFallback(collision, settings.maximumPoints);

    // Clipping preserves cyclic polygon order. Rotate to a deterministic
    // lexicographically smallest point before applying the four-point limit.
    const auto first = std::min_element(
        points.begin(), points.end(),
        [](const ManifoldPoint& lhs, const ManifoldPoint& rhs) {
            if (lhs.position.x != rhs.position.x)
                return lhs.position.x < rhs.position.x;
            if (lhs.position.y != rhs.position.y)
                return lhs.position.y < rhs.position.y;
            return lhs.position.z < rhs.position.z;
        });
    std::rotate(points.begin(), first, points.end());
    reducePoints(points, settings.maximumPoints);

    ContactManifold result;
    result.valid = true;
    result.normal = manifoldNormal.normalized();
    result.referenceFace = reference.feature;
    result.incidentFace = incident->feature;
    result.points = std::move(points);
    for (const ManifoldPoint& point : result.points) {
        result.penetrationDepth = std::max(
            result.penetrationDepth, std::max(-point.separation, 0.0f));
    }
    return result;
}

} // namespace yw::physics::bpsnext
