#include "YourWorld/Physics/BPSNext/ConvexCollision.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace yw::physics::bpsnext {
namespace {

constexpr float kDuplicateToleranceSquared = 1.0e-12f;
constexpr double kLinearSolveTolerance = 1.0e-12;

struct SupportVertex final {
    Vec3 point{};
    Vec3 pointA{};
    Vec3 pointB{};
};

struct ClosestSimplex final {
    Vec3 point{};
    Vec3 pointA{};
    Vec3 pointB{};
    std::vector<SupportVertex> simplex;
    bool valid = false;
};

struct EpaFace final {
    std::uint32_t a = 0U;
    std::uint32_t b = 0U;
    std::uint32_t c = 0U;
    Vec3 normal{};
    float distance = 0.0f;
};

bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x) &&
        std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w) && std::isfinite(value.x) &&
        std::isfinite(value.y) && std::isfinite(value.z);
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

Vec3 rotate(const Vec3& v, const Quaternion& q) noexcept {
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(vectorPart, v) * 2.0f;
    return v + twiceCross * q.w + cross(vectorPart, twiceCross);
}

Vec3 inverseRotate(const Vec3& v, const Quaternion& q) noexcept {
    return rotate(v, Quaternion{q.w, -q.x, -q.y, -q.z});
}

Vec3 worldSupport(
    const ConvexInstance& instance,
    const Vec3& worldDirection,
    const Quaternion& orientation) noexcept {
    const Vec3 localDirection = inverseRotate(worldDirection, orientation);
    const Vec3 localPoint = instance.geometry->supportPoint(
        localDirection, instance.solidVolumeM3);
    return instance.position + rotate(localPoint, orientation);
}

SupportVertex support(
    const ConvexInstance& a,
    const ConvexInstance& b,
    const Vec3& direction,
    const Quaternion& orientationA,
    const Quaternion& orientationB) noexcept {
    const Vec3 pointA = worldSupport(a, direction, orientationA);
    const Vec3 pointB = worldSupport(b, -direction, orientationB);
    return {pointA - pointB, pointA, pointB};
}

bool solveLinear(
    double matrix[5][6], int size, double* solution) noexcept {
    for (int column = 0; column < size; ++column) {
        int pivot = column;
        double largest = std::abs(matrix[column][column]);
        for (int row = column + 1; row < size; ++row) {
            const double candidate = std::abs(matrix[row][column]);
            if (candidate > largest) {
                largest = candidate;
                pivot = row;
            }
        }
        if (!std::isfinite(largest) || largest < kLinearSolveTolerance) {
            return false;
        }
        if (pivot != column) {
            for (int c = column; c <= size; ++c) {
                std::swap(matrix[pivot][c], matrix[column][c]);
            }
        }

        const double divisor = matrix[column][column];
        for (int c = column; c <= size; ++c) matrix[column][c] /= divisor;
        for (int row = 0; row < size; ++row) {
            if (row == column) continue;
            const double factor = matrix[row][column];
            for (int c = column; c <= size; ++c) {
                matrix[row][c] -= factor * matrix[column][c];
            }
        }
    }

    for (int i = 0; i < size; ++i) {
        solution[i] = matrix[i][size];
        if (!std::isfinite(solution[i])) return false;
    }
    return true;
}

ClosestSimplex closestToOrigin(
    const std::vector<SupportVertex>& input) {
    ClosestSimplex best;
    // In 3D the closest point of a convex hull is representable by at most
    // four vertices (Caratheodory). Allow one transient fifth support point so
    // a full tetrahedron can be reduced by evaluating all four-point subsets.
    if (input.empty() || input.size() > 5U) return best;

    double bestDistanceSquared = std::numeric_limits<double>::max();
    const unsigned int subsetLimit = 1U << static_cast<unsigned int>(input.size());

    for (unsigned int mask = 1U; mask < subsetLimit; ++mask) {
        std::array<unsigned int, 5> selected{};
        int count = 0;
        for (unsigned int i = 0; i < input.size(); ++i) {
            if ((mask & (1U << i)) != 0U) selected[count++] = i;
        }
        if (count == 0 || count > 4) continue;

        double weights[5]{};
        if (count == 1) {
            weights[0] = 1.0;
        } else {
            // KKT system for the closest point on the selected affine hull:
            // minimize |sum(lambda_i * p_i)|^2 subject to sum(lambda_i)=1.
            double system[5][6]{};
            for (int row = 0; row < count; ++row) {
                for (int column = 0; column < count; ++column) {
                    system[row][column] = static_cast<double>(
                        dot(input[selected[row]].point,
                            input[selected[column]].point));
                }
                system[row][count] = 1.0;
                system[row][count + 1] = 0.0;
                system[count][row] = 1.0;
            }
            system[count][count] = 0.0;
            system[count][count + 1] = 1.0;
            double solved[5]{};
            if (!solveLinear(system, count + 1, solved)) continue;
            for (int i = 0; i < count; ++i) weights[i] = solved[i];
        }

        bool feasible = true;
        double weightSum = 0.0;
        for (int i = 0; i < count; ++i) {
            if (weights[i] < -1.0e-8) {
                feasible = false;
                break;
            }
            weights[i] = std::max(weights[i], 0.0);
            weightSum += weights[i];
        }
        if (!feasible || weightSum <= 1.0e-12) continue;

        Vec3 closest{};
        Vec3 witnessA{};
        Vec3 witnessB{};
        for (int i = 0; i < count; ++i) {
            const float weight = static_cast<float>(weights[i] / weightSum);
            closest += input[selected[i]].point * weight;
            witnessA += input[selected[i]].pointA * weight;
            witnessB += input[selected[i]].pointB * weight;
        }

        const double distanceSquared = static_cast<double>(closest.lengthSquared());
        if (!std::isfinite(distanceSquared) ||
            distanceSquared >= bestDistanceSquared) continue;

        bestDistanceSquared = distanceSquared;
        best.point = closest;
        best.pointA = witnessA;
        best.pointB = witnessB;
        best.simplex.clear();
        for (int i = 0; i < count; ++i) {
            // Keep the simplex threshold aligned with originInsideTetra.
            // Retaining a barycentric vertex below 1e-6 can leave a numerically
            // degenerate four-point simplex; the next support would then create
            // five points, which closestToOrigin cannot reduce.
            if (weights[i] / weightSum > 1.0e-6) {
                best.simplex.push_back(input[selected[i]]);
            }
        }
        best.valid = true;
    }

    return best;
}

bool duplicatePoint(
    const std::vector<SupportVertex>& points,
    const SupportVertex& candidate,
    float toleranceSquared) noexcept {
    for (const SupportVertex& point : points) {
        if ((point.point - candidate.point).lengthSquared() <= toleranceSquared) {
            return true;
        }
    }
    return false;
}

bool originInsideTetra(
    const std::array<SupportVertex, 4>& tetra,
    double& volumeMagnitude) noexcept {
    // Solve [p0 p1 p2 p3; 1 1 1 1] * lambda = [0 0 0 1].
    double matrix[5][6]{};
    for (int column = 0; column < 4; ++column) {
        matrix[0][column] = tetra[column].point.x;
        matrix[1][column] = tetra[column].point.y;
        matrix[2][column] = tetra[column].point.z;
        matrix[3][column] = 1.0;
    }
    matrix[0][4] = 0.0;
    matrix[1][4] = 0.0;
    matrix[2][4] = 0.0;
    matrix[3][4] = 1.0;

    double weights[5]{};
    if (!solveLinear(matrix, 4, weights)) return false;
    for (int i = 0; i < 4; ++i) {
        // EPA requires the origin strictly inside the seed tetrahedron.
        // Accepting zero/negative barycentric weights let a touching shape
        // pair (origin on the Minkowski boundary) masquerade as a volume
        // overlap and could produce a completely incorrect EPA depth.
        if (weights[i] <= 1.0e-6 || weights[i] > 1.0 + 1.0e-6) {
            return false;
        }
    }

    const Vec3 ab = tetra[1].point - tetra[0].point;
    const Vec3 ac = tetra[2].point - tetra[0].point;
    const Vec3 ad = tetra[3].point - tetra[0].point;
    volumeMagnitude = std::abs(static_cast<double>(dot(ab, cross(ac, ad))));
    return std::isfinite(volumeMagnitude) && volumeMagnitude > 1.0e-12;
}

bool buildContainingTetrahedron(
    const std::vector<SupportVertex>& seed,
    const ConvexInstance& a,
    const ConvexInstance& b,
    const Quaternion& orientationA,
    const Quaternion& orientationB,
    float penetrationTolerance,
    std::array<SupportVertex, 4>& tetra) {
    // Before attempting EPA's volumetric seed, reject a pair that is merely
    // touching along its center axis. For the common face-aligned grain case,
    // the Minkowski support distance is zero in this direction; exploring
    // thousands of tetrahedra cannot turn that zero-volume contact into a
    // valid penetration.
    const Vec3 centerOffset = b.position - a.position;
    if (centerOffset.lengthSquared() > 1.0e-12f) {
        const Vec3 centerDirection = centerOffset.normalized();
        const SupportVertex positive = support(
            a, b, centerDirection, orientationA, orientationB);
        const SupportVertex negative = support(
            a, b, -centerDirection, orientationA, orientationB);
        const float minimumPenetration = std::max(
            penetrationTolerance * 2.0f, 1.0e-6f);
        if (dot(positive.point, centerDirection) <= minimumPenetration ||
            dot(negative.point, -centerDirection) <= minimumPenetration) {
            return false;
        }
    }

    // Test the actual polygon face normals from both shapes. For face-aligned
    // grains this identifies zero-depth contact even when tiny solver drift
    // makes the center-to-center axis slightly tilted. A zero support distance
    // means the origin is on the Minkowski boundary, so EPA has no volume to
    // expand and must not run a combinatorial tetrahedron search.
    const float minimumPenetration = std::max(
        penetrationTolerance * 2.0f, 1.0e-6f);
    const auto hasNearBoundaryFace = [&](const ParticleGeometry& geometry,
                                         const Quaternion& orientation) {
        const auto& vertices = geometry.vertices();
        for (const Triangle& triangle : geometry.triangles()) {
            const Vec3 edgeA = vertices[triangle.b] - vertices[triangle.a];
            const Vec3 edgeB = vertices[triangle.c] - vertices[triangle.a];
            const Vec3 localNormal = cross(edgeA, edgeB).normalized();
            if (localNormal.lengthSquared() <= 0.9f) continue;
            const Vec3 worldNormal = rotate(localNormal, orientation).normalized();
            for (const Vec3 direction : {worldNormal, -worldNormal}) {
                const SupportVertex planeSupport = support(
                    a, b, direction, orientationA, orientationB);
                if (dot(planeSupport.point, direction) <= minimumPenetration)
                    return true;
            }
        }
        return false;
    };
    if (hasNearBoundaryFace(*a.geometry, orientationA) ||
        hasNearBoundaryFace(*b.geometry, orientationB)) {
        return false;
    }

    std::vector<SupportVertex> candidates = seed;

    constexpr float g = 1.61803398875f;
    const std::array<Vec3, 26> directions{{
        { 1, 0, 0}, {-1, 0, 0}, {0,  1, 0}, {0, -1, 0},
        {0, 0,  1}, {0, 0, -1},
        { 1, 1, 1}, { 1, 1,-1}, { 1,-1, 1}, { 1,-1,-1},
        {-1, 1, 1}, {-1, 1,-1}, {-1,-1, 1}, {-1,-1,-1},
        {0, 1, g}, {0,-1, g}, {0, 1,-g}, {0,-1,-g},
        {1, g, 0}, {-1, g, 0}, {1,-g, 0}, {-1,-g, 0},
        {g, 0, 1}, {g, 0,-1}, {-g, 0, 1}, {-g, 0,-1}
    }};

    for (const Vec3& direction : directions) {
        const SupportVertex point = support(
            a, b, direction.normalized(), orientationA, orientationB);
        if (!duplicatePoint(candidates, point, 1.0e-10f)) {
            candidates.push_back(point);
        }
    }

    if (candidates.size() < 4U) return false;

    // The old implementation enumerated every 4-point subset of up to
    // 30 support points (30 choose 4 ~= 27,000 tetrahedra) and retained the
    // maximum-volume one. That work was repeated for every near-touching pair.
    // Prefer the GJK simplex ordering and stop as soon as a well-conditioned
    // containing tetrahedron is found. Keep the best thin tetrahedron only as
    // a conservative fallback if no candidate reaches the quality threshold.
    double supportExtent = 0.0;
    for (const SupportVertex& candidate : candidates) {
        supportExtent = std::max(
            supportExtent, static_cast<double>(candidate.point.length()));
    }
    const double minimumGoodVolume = std::max(
        1.0e-12, supportExtent * supportExtent * supportExtent * 1.0e-5);

    double bestVolume = 0.0;
    bool found = false;
    std::size_t examinedTetrahedra = 0U;
    constexpr std::size_t maximumTetrahedronChecks = 4096U;
    for (std::size_t i = 0; i + 3U < candidates.size(); ++i) {
        for (std::size_t j = i + 1U; j + 2U < candidates.size(); ++j) {
            for (std::size_t k = j + 1U; k + 1U < candidates.size(); ++k) {
                for (std::size_t l = k + 1U; l < candidates.size(); ++l) {
                    if (++examinedTetrahedra > maximumTetrahedronChecks)
                        return found;
                    std::array<SupportVertex, 4> candidate{{
                        candidates[i], candidates[j],
                        candidates[k], candidates[l]}};
                    double volume = 0.0;
                    if (!originInsideTetra(candidate, volume)) continue;

                    if (volume > bestVolume) {
                        bestVolume = volume;
                        tetra = candidate;
                        found = true;
                    }
                    if (volume >= minimumGoodVolume) {
                        tetra = candidate;
                        return true;
                    }
                }
            }
        }
    }
    return found;
}

bool makeFace(
    const std::vector<SupportVertex>& vertices,
    std::uint32_t a,
    std::uint32_t b,
    std::uint32_t c,
    EpaFace& output) noexcept {
    Vec3 normal = cross(
        vertices[b].point - vertices[a].point,
        vertices[c].point - vertices[a].point);
    const float length = normal.length();
    if (!std::isfinite(length) || length <= 1.0e-8f) return false;
    normal *= 1.0f / length;

    if (dot(normal, vertices[a].point) < 0.0f) {
        std::swap(b, c);
        normal = -normal;
    }
    const float distance = dot(normal, vertices[a].point);
    if (!std::isfinite(distance) || distance < -1.0e-5f) return false;

    output = {a, b, c, normal, std::max(distance, 0.0f)};
    return true;
}

bool barycentricOnFace(
    const Vec3& point,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    std::array<float, 3>& weights) noexcept {
    const Vec3 v0 = b - a;
    const Vec3 v1 = c - a;
    const Vec3 v2 = point - a;
    const double d00 = dot(v0, v0);
    const double d01 = dot(v0, v1);
    const double d11 = dot(v1, v1);
    const double d20 = dot(v2, v0);
    const double d21 = dot(v2, v1);
    const double denominator = d00 * d11 - d01 * d01;
    if (!std::isfinite(denominator) || std::abs(denominator) <= 1.0e-16) {
        return false;
    }
    const double v = (d11 * d20 - d01 * d21) / denominator;
    const double w = (d00 * d21 - d01 * d20) / denominator;
    const double u = 1.0 - v - w;
    weights = {
        static_cast<float>(u),
        static_cast<float>(v),
        static_cast<float>(w)};
    return std::isfinite(u) && std::isfinite(v) && std::isfinite(w);
}

bool finishEpaFace(
    const EpaFace& face,
    const std::vector<SupportVertex>& vertices,
    ConvexContact& result) noexcept {
    const SupportVertex& a = vertices[face.a];
    const SupportVertex& b = vertices[face.b];
    const SupportVertex& c = vertices[face.c];
    const Vec3 projectedPoint = face.normal * face.distance;
    std::array<float, 3> weights{};
    if (!barycentricOnFace(
            projectedPoint, a.point, b.point, c.point, weights)) {
        return false;
    }

    float sum = weights[0] + weights[1] + weights[2];
    if (!std::isfinite(sum) || std::abs(sum) <= 1.0e-8f) return false;
    for (float& weight : weights) weight = std::max(weight / sum, 0.0f);
    sum = weights[0] + weights[1] + weights[2];
    if (sum <= 1.0e-8f) return false;
    for (float& weight : weights) weight /= sum;

    result.penetrationDepth = std::max(face.distance, 0.0f);
    result.normal = face.normal;
    result.pointA =
        a.pointA * weights[0] + b.pointA * weights[1] + c.pointA * weights[2];
    result.pointB =
        a.pointB * weights[0] + b.pointB * weights[1] + c.pointB * weights[2];
    result.contactPoint = (result.pointA + result.pointB) * 0.5f;
    result.penetrationValid =
        finite(result.normal) && finite(result.pointA) && finite(result.pointB) &&
        result.normal.lengthSquared() > 0.9f;
    return result.penetrationValid;
}

bool expandPolytope(
    std::vector<SupportVertex>& vertices,
    std::vector<EpaFace>& faces,
    const SupportVertex& point,
    float visibilityTolerance) {
    const std::uint32_t newIndex = static_cast<std::uint32_t>(vertices.size());
    std::vector<std::pair<std::uint32_t, std::uint32_t>> boundary;
    std::vector<EpaFace> kept;
    kept.reserve(faces.size() + 8U);

    auto addBoundaryEdge = [&boundary](
        std::uint32_t from, std::uint32_t to) {
        for (auto it = boundary.begin(); it != boundary.end(); ++it) {
            if (it->first == to && it->second == from) {
                boundary.erase(it);
                return;
            }
        }
        boundary.emplace_back(from, to);
    };

    for (const EpaFace& face : faces) {
        const float visible = dot(
            face.normal, point.point - vertices[face.a].point);
        if (visible > visibilityTolerance) {
            addBoundaryEdge(face.a, face.b);
            addBoundaryEdge(face.b, face.c);
            addBoundaryEdge(face.c, face.a);
        } else {
            kept.push_back(face);
        }
    }

    if (boundary.empty()) return false;
    vertices.push_back(point);

    for (const auto& edge : boundary) {
        EpaFace face;
        if (makeFace(vertices, edge.first, edge.second, newIndex, face)) {
            kept.push_back(face);
        }
    }
    faces = std::move(kept);
    return !faces.empty();
}

bool runEpa(
    const std::array<SupportVertex, 4>& tetra,
    const ConvexInstance& a,
    const ConvexInstance& b,
    const Quaternion& orientationA,
    const Quaternion& orientationB,
    const GjkEpaSettings& settings,
    ConvexContact& result) {
    std::vector<SupportVertex> vertices(tetra.begin(), tetra.end());
    std::vector<EpaFace> faces;
    faces.reserve(64U);

    constexpr std::array<std::array<std::uint32_t, 3>, 4> initialFaces{{
        {{0U, 1U, 2U}}, {{0U, 3U, 1U}},
        {{0U, 2U, 3U}}, {{1U, 3U, 2U}}
    }};
    for (const auto& indices : initialFaces) {
        EpaFace face;
        if (makeFace(vertices, indices[0], indices[1], indices[2], face)) {
            faces.push_back(face);
        }
    }
    if (faces.size() < 4U) return false;

    const float tolerance = std::max(settings.epaTolerance, 1.0e-7f);
    for (std::uint32_t iteration = 0U;
         iteration < settings.maximumEpaIterations; ++iteration) {
        result.epaIterations = iteration + 1U;
        const auto closest = std::min_element(
            faces.begin(), faces.end(),
            [](const EpaFace& lhs, const EpaFace& rhs) {
                return lhs.distance < rhs.distance;
            });
        if (closest == faces.end()) return false;

        const EpaFace bestFace = *closest;
        const SupportVertex next = support(
            a, b, bestFace.normal, orientationA, orientationB);
        const float supportDistance = dot(next.point, bestFace.normal);
        const float advance = supportDistance - bestFace.distance;

        if (advance <= tolerance ||
            duplicatePoint(vertices, next, kDuplicateToleranceSquared)) {
            return finishEpaFace(bestFace, vertices, result);
        }

        if (vertices.size() >= 256U) {
            return finishEpaFace(bestFace, vertices, result);
        }
        if (!expandPolytope(
                vertices, faces, next, tolerance * 0.1f)) {
            return finishEpaFace(bestFace, vertices, result);
        }
    }

    if (faces.empty()) return false;
    const auto closest = std::min_element(
        faces.begin(), faces.end(),
        [](const EpaFace& lhs, const EpaFace& rhs) {
            return lhs.distance < rhs.distance;
        });
    return closest != faces.end() &&
        finishEpaFace(*closest, vertices, result);
}

} // namespace

ConvexContact collideConvex(
    const ConvexInstance& a,
    const ConvexInstance& b,
    const GjkEpaSettings& settings) noexcept {
    ConvexContact result;
    if (a.geometry == nullptr || b.geometry == nullptr ||
        !a.geometry->valid() || !b.geometry->valid() ||
        !finite(a.position) || !finite(b.position) ||
        !finite(a.orientation) || !finite(b.orientation) ||
        !std::isfinite(a.solidVolumeM3) || a.solidVolumeM3 <= 0.0f ||
        !std::isfinite(b.solidVolumeM3) || b.solidVolumeM3 <= 0.0f ||
        settings.maximumGjkIterations == 0U ||
        settings.maximumEpaIterations == 0U ||
        !std::isfinite(settings.gjkTolerance) || settings.gjkTolerance <= 0.0f ||
        !std::isfinite(settings.epaTolerance) || settings.epaTolerance <= 0.0f) {
        return result;
    }

    const Quaternion orientationA = normalized(a.orientation);
    const Quaternion orientationB = normalized(b.orientation);
    const float normA =
        a.orientation.w * a.orientation.w + a.orientation.x * a.orientation.x +
        a.orientation.y * a.orientation.y + a.orientation.z * a.orientation.z;
    const float normB =
        b.orientation.w * b.orientation.w + b.orientation.x * b.orientation.x +
        b.orientation.y * b.orientation.y + b.orientation.z * b.orientation.z;
    if (!std::isfinite(normA) || !std::isfinite(normB) ||
        normA <= 1.0e-12f || normB <= 1.0e-12f) {
        return result;
    }

    result.validInput = true;
    Vec3 direction = b.position - a.position;
    if (direction.lengthSquared() <= 1.0e-12f) direction = {1.0f, 0.0f, 0.0f};

    std::vector<SupportVertex> simplex;
    simplex.reserve(4U);
    simplex.push_back(support(
        a, b, direction, orientationA, orientationB));
    ClosestSimplex closest = closestToOrigin(simplex);
    if (!closest.valid) {
        result.validInput = false;
        return result;
    }
    simplex = closest.simplex;

    const float tolerance = std::max(settings.gjkTolerance, 1.0e-7f);
    for (std::uint32_t iteration = 0U;
         iteration < settings.maximumGjkIterations; ++iteration) {
        result.gjkIterations = iteration + 1U;
        const float distanceSquared = closest.point.lengthSquared();

        if (distanceSquared <= tolerance * tolerance) {
            result.intersecting = true;
            result.distance = 0.0f;
            result.converged = true;

            std::array<SupportVertex, 4> tetra{};
            if (buildContainingTetrahedron(
                    simplex, a, b, orientationA, orientationB,
                    tolerance, tetra)) {
                (void)runEpa(
                    tetra, a, b, orientationA, orientationB, settings, result);
            }
            if (!result.penetrationValid) {
                const Vec3 centerDirection = b.position - a.position;
                result.normal = centerDirection.normalized();
                if (result.normal.lengthSquared() <= 0.5f) {
                    result.normal = {1.0f, 0.0f, 0.0f};
                }
                result.pointA = closest.pointA;
                result.pointB = closest.pointB;
                result.contactPoint = (result.pointA + result.pointB) * 0.5f;
            }
            return result;
        }

        direction = -closest.point;
        const SupportVertex next = support(
            a, b, direction, orientationA, orientationB);
        const float improvement =
            dot(next.point, direction) - dot(closest.point, direction);
        const float distance = std::sqrt(distanceSquared);
        const float threshold = tolerance * std::max(1.0f, distance);

        if (improvement <= threshold ||
            duplicatePoint(simplex, next, kDuplicateToleranceSquared)) {
            result.converged = true;
            result.intersecting = false;
            result.distance = distance;
            result.normal = (closest.pointB - closest.pointA).normalized();
            if (result.normal.lengthSquared() <= 0.5f) {
                result.normal = (-closest.point).normalized();
            }
            result.pointA = closest.pointA;
            result.pointB = closest.pointB;
            result.contactPoint = (result.pointA + result.pointB) * 0.5f;
            return result;
        }

        simplex.push_back(next);
        closest = closestToOrigin(simplex);
        if (!closest.valid) return result;
        simplex = closest.simplex;
    }

    // Iteration budget exhausted: return the best distance estimate but do not
    // label the result as converged or as a confirmed collision.
    result.distance = closest.point.length();
    result.pointA = closest.pointA;
    result.pointB = closest.pointB;
    result.contactPoint = (result.pointA + result.pointB) * 0.5f;
    result.normal = (result.pointB - result.pointA).normalized();
    return result;
}

} // namespace yw::physics::bpsnext
