#include "YourWorld/Physics/BPSNext/ParticleGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

namespace yw::physics::bpsnext {
namespace {

struct Double3 final {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Double3 toDouble(const Vec3& v) noexcept {
    return {static_cast<double>(v.x), static_cast<double>(v.y),
            static_cast<double>(v.z)};
}

Double3 operator+(const Double3& a, const Double3& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Double3 operator-(const Double3& a, const Double3& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Double3 operator*(const Double3& a, double s) noexcept {
    return {a.x * s, a.y * s, a.z * s};
}

Double3 crossD(const Double3& a, const Double3& b) noexcept {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

double dotD(const Double3& a, const Double3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double lengthD(const Double3& v) noexcept {
    return std::sqrt(dotD(v, v));
}

bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finitePositive(float value) noexcept {
    return std::isfinite(value) && value > 0.0f;
}

std::array<double, 9> zeroMatrix() noexcept {
    return {};
}

} // namespace

Vec3 GeometryMassProperties::multiplyInertia(
    const Vec3& w) const noexcept {
    if (!valid) return {};
    const auto& m = inertiaTensorKgM2;
    return {
        m[0] * w.x + m[1] * w.y + m[2] * w.z,
        m[3] * w.x + m[4] * w.y + m[5] * w.z,
        m[6] * w.x + m[7] * w.y + m[8] * w.z
    };
}

Vec3 GeometryMassProperties::inverseInertiaMultiply(
    const Vec3& impulse) const noexcept {
    if (!valid) return {};
    const auto& m = inertiaTensorKgM2;
    const double a = m[0], b = m[1], c = m[2];
    const double d = m[3], e = m[4], f = m[5];
    const double g = m[6], h = m[7], i = m[8];
    const double determinant =
        a * (e * i - f * h) - b * (d * i - f * g) +
        c * (d * h - e * g);
    if (!std::isfinite(determinant) || determinant <= 0.0) return {};

    const double x = impulse.x;
    const double y = impulse.y;
    const double z = impulse.z;
    const double inverseDeterminant = 1.0 / determinant;
    return {
        static_cast<float>(((e * i - f * h) * x +
                            (c * h - b * i) * y +
                            (b * f - c * e) * z) * inverseDeterminant),
        static_cast<float>(((f * g - d * i) * x +
                            (a * i - c * g) * y +
                            (c * d - a * f) * z) * inverseDeterminant),
        static_cast<float>(((d * h - e * g) * x +
                            (b * g - a * h) * y +
                            (a * e - b * d) * z) * inverseDeterminant)
    };
}

Vec3 GeometryMassProperties::angularMomentum(
    const Vec3& angularVelocity) const noexcept {
    return multiplyInertia(angularVelocity);
}

float GeometryMassProperties::rotationalKineticEnergy(
    const Vec3& angularVelocity) const noexcept {
    if (!valid) return 0.0f;
    return 0.5f * dot(angularVelocity, multiplyInertia(angularVelocity));
}

bool ParticleGeometry::buildConvex(
    std::vector<Vec3> vertices,
    std::vector<Triangle> triangles) {
    valid_ = false;
    vertices_.clear();
    triangles_.clear();
    unitMassInertia_ = zeroMatrix();
    referenceVolume_ = 0.0;
    unitBoundingRadius_ = 0.0f;

    if (vertices.size() < 4U || triangles.size() < 4U ||
        vertices.size() > static_cast<std::size_t>(
            std::numeric_limits<std::uint32_t>::max())) {
        return false;
    }
    for (const Vec3& vertex : vertices) {
        if (!finite(vertex)) return false;
    }

    Double3 reference{};
    for (const Vec3& vertex : vertices) reference = reference + toDouble(vertex) *
        (1.0 / static_cast<double>(vertices.size()));

    double maxExtent = 0.0;
    for (const Vec3& vertex : vertices) {
        maxExtent = std::max(maxExtent, lengthD(toDouble(vertex) - reference));
    }
    if (!std::isfinite(maxExtent) || maxExtent <= 1.0e-9) return false;

    struct EdgeInfo final { int count = 0; int orientation = 0; };
    std::map<std::pair<std::uint32_t, std::uint32_t>, EdgeInfo> edges;

    double signedVolume = 0.0;
    Double3 firstMoment{};
    std::array<double, 9> secondMoment{};

    for (const Triangle& triangle : triangles) {
        if (triangle.a >= vertices.size() || triangle.b >= vertices.size() ||
            triangle.c >= vertices.size() || triangle.a == triangle.b ||
            triangle.b == triangle.c || triangle.c == triangle.a) {
            return false;
        }

        const Double3 a = toDouble(vertices[triangle.a]) - reference;
        const Double3 b = toDouble(vertices[triangle.b]) - reference;
        const Double3 c = toDouble(vertices[triangle.c]) - reference;
        const Double3 normal = crossD(b - a, c - a);
        if (lengthD(normal) <= maxExtent * maxExtent * 1.0e-10) return false;

        const double tetraVolume = dotD(a, crossD(b, c)) / 6.0;
        signedVolume += tetraVolume;
        firstMoment = firstMoment + (a + b + c) * (tetraVolume / 4.0);

        const Double3 sum = a + b + c;
        const double av[3]{a.x, a.y, a.z};
        const double bv[3]{b.x, b.y, b.z};
        const double cv[3]{c.x, c.y, c.z};
        const double sv[3]{sum.x, sum.y, sum.z};
        const double factor = tetraVolume / 20.0;
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                secondMoment[static_cast<std::size_t>(row * 3 + col)] +=
                    factor * (sv[row] * sv[col] + av[row] * av[col] +
                              bv[row] * bv[col] + cv[row] * cv[col]);
            }
        }

        const std::uint32_t edgeStart[3]{triangle.a, triangle.b, triangle.c};
        const std::uint32_t edgeEnd[3]{triangle.b, triangle.c, triangle.a};
        for (int edge = 0; edge < 3; ++edge) {
            const auto from = edgeStart[edge];
            const auto to = edgeEnd[edge];
            const auto key = std::minmax(from, to);
            EdgeInfo& info = edges[{key.first, key.second}];
            ++info.count;
            info.orientation += (from < to) ? 1 : -1;
        }
    }

    for (const auto& entry : edges) {
        if (entry.second.count != 2 || entry.second.orientation != 0) {
            return false;
        }
    }

    const double volumeTolerance = maxExtent * maxExtent * maxExtent * 1.0e-10;
    if (!std::isfinite(signedVolume) ||
        std::abs(signedVolume) <= volumeTolerance) {
        return false;
    }
    const double windingSign = signedVolume > 0.0 ? 1.0 : -1.0;

    // Every face must be a supporting plane; this prevents non-convex or
    // self-inconsistent meshes from entering the convex narrow phase.
    const double convexTolerance = maxExtent * maxExtent * maxExtent * 1.0e-5;
    for (const Triangle& triangle : triangles) {
        const Double3 a = toDouble(vertices[triangle.a]);
        const Double3 b = toDouble(vertices[triangle.b]);
        const Double3 c = toDouble(vertices[triangle.c]);
        const Double3 normal = crossD(b - a, c - a);
        for (const Vec3& vertex : vertices) {
            const double side = windingSign *
                dotD(normal, toDouble(vertex) - a);
            if (side > convexTolerance) return false;
        }
    }

    // Make all tetrahedral integrals positive for either globally consistent
    // winding direction, then shift the inertia tensor to the volume centroid.
    const double volume = std::abs(signedVolume);
    firstMoment = firstMoment * windingSign;
    for (double& value : secondMoment) value *= windingSign;
    const Double3 centroidRelative = firstMoment * (1.0 / volume);

    std::array<double, 9> inertiaOrigin{};
    const double traceSecond =
        secondMoment[0] + secondMoment[4] + secondMoment[8];
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            const std::size_t index = static_cast<std::size_t>(row * 3 + col);
            inertiaOrigin[index] =
                (row == col ? traceSecond : 0.0) - secondMoment[index];
        }
    }

    const double center[3]{
        centroidRelative.x, centroidRelative.y, centroidRelative.z};
    const double centerSquared = dotD(centroidRelative, centroidRelative);
    std::array<double, 9> inertiaAtCentroid{};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            const std::size_t index = static_cast<std::size_t>(row * 3 + col);
            const double parallelAxis =
                volume * ((row == col ? centerSquared : 0.0) -
                          center[row] * center[col]);
            inertiaAtCentroid[index] =
                (inertiaOrigin[index] - parallelAxis) / volume;
        }
    }

    // Small integration noise can make mathematically symmetric entries differ
    // in the last bits. Store an explicitly symmetric tensor.
    inertiaAtCentroid[1] = inertiaAtCentroid[3] =
        0.5 * (inertiaAtCentroid[1] + inertiaAtCentroid[3]);
    inertiaAtCentroid[2] = inertiaAtCentroid[6] =
        0.5 * (inertiaAtCentroid[2] + inertiaAtCentroid[6]);
    inertiaAtCentroid[5] = inertiaAtCentroid[7] =
        0.5 * (inertiaAtCentroid[5] + inertiaAtCentroid[7]);

    const double det2 =
        inertiaAtCentroid[0] * inertiaAtCentroid[4] -
        inertiaAtCentroid[1] * inertiaAtCentroid[3];
    const double determinant =
        inertiaAtCentroid[0] *
            (inertiaAtCentroid[4] * inertiaAtCentroid[8] -
             inertiaAtCentroid[5] * inertiaAtCentroid[7]) -
        inertiaAtCentroid[1] *
            (inertiaAtCentroid[3] * inertiaAtCentroid[8] -
             inertiaAtCentroid[5] * inertiaAtCentroid[6]) +
        inertiaAtCentroid[2] *
            (inertiaAtCentroid[3] * inertiaAtCentroid[7] -
             inertiaAtCentroid[4] * inertiaAtCentroid[6]);
    if (inertiaAtCentroid[0] <= 0.0 || det2 <= 0.0 ||
        determinant <= 0.0 || !std::isfinite(determinant)) {
        return false;
    }

    const Double3 centroidWorld = reference + centroidRelative;
    std::vector<Vec3> centeredVertices;
    centeredVertices.reserve(vertices.size());
    double boundingRadius = 0.0;
    for (const Vec3& vertex : vertices) {
        const Double3 centered = toDouble(vertex) - centroidWorld;
        const Vec3 value{
            static_cast<float>(centered.x),
            static_cast<float>(centered.y),
            static_cast<float>(centered.z)};
        if (!finite(value)) return false;
        boundingRadius = std::max(boundingRadius, lengthD(toDouble(value)));
        centeredVertices.push_back(value);
    }

    if (!std::isfinite(volume) || !std::isfinite(boundingRadius) ||
        boundingRadius <= 0.0 ||
        volume > static_cast<double>(std::numeric_limits<float>::max()) ||
        boundingRadius > static_cast<double>(std::numeric_limits<float>::max())) {
        return false;
    }

    vertices_ = std::move(centeredVertices);
    triangles_ = std::move(triangles);
    unitMassInertia_ = inertiaAtCentroid;
    referenceVolume_ = volume;
    unitBoundingRadius_ = static_cast<float>(boundingRadius);
    valid_ = true;
    return true;
}

GeometryMassProperties ParticleGeometry::makeMassProperties(
    float massKg, float solidVolumeM3) const noexcept {
    GeometryMassProperties result;
    if (!valid_ || !finitePositive(massKg) ||
        !finitePositive(solidVolumeM3)) {
        return result;
    }

    const double scale = std::cbrt(
        static_cast<double>(solidVolumeM3) / referenceVolume_);
    const double scaleSquared = scale * scale;
    const double bound = static_cast<double>(unitBoundingRadius_) * scale;
    if (!std::isfinite(scale) || !std::isfinite(bound) ||
        scale <= 0.0 || bound <= 0.0 ||
        scale > static_cast<double>(std::numeric_limits<float>::max()) ||
        bound > static_cast<double>(std::numeric_limits<float>::max())) {
        return result;
    }

    result.massKg = massKg;
    result.solidVolumeM3 = solidVolumeM3;
    result.uniformScale = static_cast<float>(scale);
    result.boundingRadiusM = static_cast<float>(bound);
    for (std::size_t i = 0; i < result.inertiaTensorKgM2.size(); ++i) {
        const double value = static_cast<double>(massKg) *
            unitMassInertia_[i] * scaleSquared;
        if (!std::isfinite(value) ||
            std::abs(value) > static_cast<double>(
                std::numeric_limits<float>::max())) {
            return {};
        }
        result.inertiaTensorKgM2[i] = static_cast<float>(value);
    }
    result.valid = true;
    return result;
}

Vec3 ParticleGeometry::supportPoint(
    const Vec3& direction, float solidVolumeM3) const noexcept {
    if (!valid_ || !finite(direction) ||
        direction.lengthSquared() <= 1.0e-16f ||
        !finitePositive(solidVolumeM3)) {
        return {};
    }
    const double scale = std::cbrt(
        static_cast<double>(solidVolumeM3) / referenceVolume_);
    double bestProjection = -std::numeric_limits<double>::max();
    Vec3 best{};
    for (const Vec3& vertex : vertices_) {
        const double projection =
            static_cast<double>(vertex.x) * direction.x +
            static_cast<double>(vertex.y) * direction.y +
            static_cast<double>(vertex.z) * direction.z;
        if (projection > bestProjection) {
            bestProjection = projection;
            best = vertex;
        }
    }
    return best * static_cast<float>(scale);
}

bool makeIcosahedronGeometry(ParticleGeometry& output) {
    constexpr double goldenRatio = 1.6180339887498948482;
    const float g = static_cast<float>(goldenRatio);
    std::vector<Vec3> vertices{
        {0.0f,  1.0f,  g}, {0.0f, -1.0f,  g},
        {0.0f,  1.0f, -g}, {0.0f, -1.0f, -g},
        {1.0f,  g, 0.0f}, {-1.0f,  g, 0.0f},
        {1.0f, -g, 0.0f}, {-1.0f, -g, 0.0f},
        {g, 0.0f,  1.0f}, {g, 0.0f, -1.0f},
        {-g, 0.0f,  1.0f}, {-g, 0.0f, -1.0f}
    };

    Double3 center{};
    for (const Vec3& vertex : vertices) center = center + toDouble(vertex);
    center = center * (1.0 / static_cast<double>(vertices.size()));

    std::vector<Triangle> triangles;
    triangles.reserve(20U);
    constexpr double planeTolerance = 1.0e-6;
    for (std::uint32_t i = 0; i < vertices.size(); ++i) {
        for (std::uint32_t j = i + 1U; j < vertices.size(); ++j) {
            for (std::uint32_t k = j + 1U; k < vertices.size(); ++k) {
                const Double3 a = toDouble(vertices[i]);
                const Double3 b = toDouble(vertices[j]);
                const Double3 c = toDouble(vertices[k]);
                Double3 normal = crossD(b - a, c - a);
                if (lengthD(normal) <= planeTolerance) continue;

                bool hasPositive = false;
                bool hasNegative = false;
                for (std::uint32_t n = 0; n < vertices.size(); ++n) {
                    if (n == i || n == j || n == k) continue;
                    const double side = dotD(
                        normal, toDouble(vertices[n]) - a);
                    hasPositive = hasPositive || side > planeTolerance;
                    hasNegative = hasNegative || side < -planeTolerance;
                }
                if (hasPositive && hasNegative) continue;

                Triangle face{i, j, k};
                if (dotD(normal, a - center) < 0.0) {
                    std::swap(face.b, face.c);
                }
                triangles.push_back(face);
            }
        }
    }

    return triangles.size() == 20U &&
        output.buildConvex(std::move(vertices), std::move(triangles));
}

} // namespace yw::physics::bpsnext
