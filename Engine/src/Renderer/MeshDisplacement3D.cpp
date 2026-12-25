#include "YourWorld/Renderer/MeshDisplacement3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <vector>

namespace yw::renderer {
namespace {

[[nodiscard]] Vec2 transformUv(const Vec2& uv, const TextureTransform3D& transform) noexcept {
    const Vec2 scaled{uv.x * transform.scale.x, uv.y * transform.scale.y};
    const float sine = std::sin(transform.rotation);
    const float cosine = std::cos(transform.rotation);
    return {cosine * scaled.x - sine * scaled.y + transform.offset.x,
            sine * scaled.x + cosine * scaled.y + transform.offset.y};
}

[[nodiscard]] float sampleHeight(
    const std::uint8_t* pixels, std::uint32_t width, std::uint32_t height,
    const Vec2& uv, const TextureTransform3D& transform) noexcept {
    const Vec2 transformed = transformUv(uv, transform);
    const double u = static_cast<double>(transformed.x) -
                     std::floor(static_cast<double>(transformed.x));
    const double v = static_cast<double>(transformed.y) -
                     std::floor(static_cast<double>(transformed.y));
    const double x = u * width - 0.5;
    const double y = v * height - 0.5;
    const auto ix = static_cast<std::int64_t>(std::floor(x));
    const auto iy = static_cast<std::int64_t>(std::floor(y));
    const double tx = x - std::floor(x);
    const double ty = y - std::floor(y);

    const auto wrap = [](std::int64_t index, std::uint32_t extent) {
        const auto size = static_cast<std::int64_t>(extent);
        const auto result = index % size;
        return static_cast<std::uint32_t>(result < 0 ? result + size : result);
    };
    const auto read = [&](std::int64_t px, std::int64_t py) {
        const std::size_t offset =
            (static_cast<std::size_t>(wrap(py, height)) * width + wrap(px, width)) * 4U;
        return static_cast<double>(pixels[offset]) / 255.0;
    };
    const double top = read(ix, iy) * (1.0 - tx) + read(ix + 1, iy) * tx;
    const double bottom = read(ix, iy + 1) * (1.0 - tx) + read(ix + 1, iy + 1) * tx;
    return static_cast<float>(top * (1.0 - ty) + bottom * ty);
}

[[nodiscard]] bool finite(const Vec2& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}
[[nodiscard]] bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
[[nodiscard]] Vec3 safeNormal(const Vec3& value, const Vec3& fallback) noexcept {
    Vec3 result = value.normalized();
    if (result.lengthSquared() <= 1.0e-8f) result = fallback.normalized();
    return result.lengthSquared() > 1.0e-8f ? result : Vec3{0.0f, 1.0f, 0.0f};
}

[[nodiscard]] std::uint64_t rowOffset(
    std::uint32_t subdivisions, std::uint32_t row) noexcept {
    const std::uint64_t r = row;
    return r * (static_cast<std::uint64_t>(subdivisions) + 1ULL) -
           (r * (r == 0 ? 0ULL : r - 1ULL)) / 2ULL;
}

[[nodiscard]] std::uint64_t gridIndex(
    std::uint32_t subdivisions, std::uint32_t row, std::uint32_t column) noexcept {
    return rowOffset(subdivisions, row) + column;
}

} // namespace

bool applyHeightDisplacement3D(
    const Mesh3D& source,
    const std::uint8_t* heightRgba,
    std::uint32_t heightWidth,
    std::uint32_t heightHeight,
    const GeometryDisplacementOptions3D& options,
    Mesh3D& output,
    std::string* error) {
    output = {};
    if (error != nullptr) error->clear();
    const auto fail = [&](const char* message) {
        output = {};
        if (error != nullptr) *error = message;
        return false;
    };

    if (!source.isValid()) return fail("Source mesh is invalid.");
    if (heightRgba == nullptr || heightWidth == 0 || heightHeight == 0)
        return fail("A valid RGBA height map is required.");
    if (options.subdivisions == 0)
        return fail("Displacement subdivisions must be greater than zero.");
    if (!std::isfinite(options.heightScale) || !std::isfinite(options.midlevel) ||
        !finite(options.textureTransform.offset) ||
        !finite(options.textureTransform.scale) ||
        !std::isfinite(options.textureTransform.rotation)) {
        return fail("Displacement parameters must be finite.");
    }

    if (static_cast<std::uint64_t>(heightWidth) >
        std::numeric_limits<std::uint64_t>::max() / 4ULL / heightHeight) {
        return fail("Height-map dimensions overflow the addressable byte count.");
    }
    const std::uint64_t heightBytes =
        static_cast<std::uint64_t>(heightWidth) * heightHeight * 4ULL;
    if (heightBytes > std::numeric_limits<std::size_t>::max())
        return fail("Height-map dimensions exceed addressable memory.");

    const std::uint64_t n = options.subdivisions;
    if (n + 1ULL > std::numeric_limits<std::uint64_t>::max() / (n + 2ULL) ||
        n > std::sqrt(static_cast<long double>(
            std::numeric_limits<std::uint64_t>::max() / 3ULL))) {
        return fail("Displacement subdivision count is too large.");
    }
    const std::uint64_t gridVertices = (n + 1ULL) * (n + 2ULL) / 2ULL;
    const std::uint64_t generatedIndices = 3ULL * n * n;
    if (gridVertices > std::numeric_limits<std::uint32_t>::max() ||
        generatedIndices > std::numeric_limits<std::uint32_t>::max()) {
        return fail("Displacement subdivision count exceeds the mesh index format.");
    }

    const std::uint64_t sourceTriangleCount = source.indices.size() / 3ULL;
    if (sourceTriangleCount != 0 &&
        gridVertices > (std::numeric_limits<std::uint32_t>::max() - 1ULL) /
                           sourceTriangleCount) {
        return fail("Displaced mesh exceeds the 32-bit vertex index format.");
    }
    if (sourceTriangleCount != 0 &&
        generatedIndices > std::numeric_limits<std::uint32_t>::max() /
                               sourceTriangleCount) {
        return fail("Displaced mesh exceeds the 32-bit index range.");
    }

    const std::uint64_t totalVertices = gridVertices * sourceTriangleCount;
    const std::uint64_t totalIndices = generatedIndices * sourceTriangleCount;
    if (totalVertices > std::numeric_limits<std::size_t>::max() ||
        totalIndices > std::numeric_limits<std::size_t>::max()) {
        return fail("Displaced mesh exceeds addressable memory.");
    }

    try {
        output.materials = source.materials;
        output.vertices.reserve(static_cast<std::size_t>(totalVertices));
        output.indices.reserve(static_cast<std::size_t>(totalIndices));

        const auto processRange = [&](std::uint32_t firstIndex,
                                      std::uint32_t indexCount) -> bool {
            if (indexCount == 0 || indexCount % 3U != 0U ||
                static_cast<std::uint64_t>(firstIndex) + indexCount >
                    source.indices.size()) return false;

            for (std::uint32_t offset = 0; offset < indexCount; offset += 3U) {
                const std::size_t triangleOffset =
                    static_cast<std::size_t>(firstIndex) + offset;
                const MeshVertex3D& a = source.vertices[source.indices[triangleOffset]];
                const MeshVertex3D& b = source.vertices[source.indices[triangleOffset + 1U]];
                const MeshVertex3D& c = source.vertices[source.indices[triangleOffset + 2U]];
                if (!finite(a.position) || !finite(b.position) || !finite(c.position) ||
                    !finite(a.uv) || !finite(b.uv) || !finite(c.uv)) return false;

                const Vec3 edge1 = b.position - a.position;
                const Vec3 edge2 = c.position - a.position;
                const Vec2 uvEdge1 = b.uv - a.uv;
                const Vec2 uvEdge2 = c.uv - a.uv;
                const float determinant =
                    uvEdge1.x * uvEdge2.y - uvEdge1.y * uvEdge2.x;
                const Vec3 faceNormal = safeNormal(cross(edge1, edge2), a.normal);
                const Vec3 normalA = safeNormal(a.normal, faceNormal);
                const Vec3 normalB = safeNormal(b.normal, faceNormal);
                const Vec3 normalC = safeNormal(c.normal, faceNormal);

                Vec3 positionDu{};
                Vec3 positionDv{};
                if (std::abs(determinant) > 1.0e-8f) {
                    const float inverseDeterminant = 1.0f / determinant;
                    positionDu =
                        (edge1 * uvEdge2.y - edge2 * uvEdge1.y) * inverseDeterminant;
                    positionDv =
                        (edge2 * uvEdge1.x - edge1 * uvEdge2.x) * inverseDeterminant;
                } else {
                    const Vec3 tangent = safeNormal(a.tangent, edge1);
                    positionDu = tangent;
                    positionDv = cross(faceNormal, tangent) *
                        (a.tangentSign < 0.0f ? -1.0f : 1.0f);
                }

                const std::uint64_t firstVertex = output.vertices.size();
                if (firstVertex + gridVertices >
                    std::numeric_limits<std::uint32_t>::max()) return false;
                std::vector<std::uint32_t> grid(
                    static_cast<std::size_t>(gridVertices),
                    std::numeric_limits<std::uint32_t>::max());

                for (std::uint32_t i = 0; i <= options.subdivisions; ++i) {
                    for (std::uint32_t j = 0; j <= options.subdivisions - i; ++j) {
                        const float wb = static_cast<float>(i) /
                                         static_cast<float>(options.subdivisions);
                        const float wc = static_cast<float>(j) /
                                         static_cast<float>(options.subdivisions);
                        const float wa = 1.0f - wb - wc;
                        const Vec3 basePosition =
                            a.position * wa + b.position * wb + c.position * wc;
                        const Vec3 baseNormal = safeNormal(
                            normalA * wa + normalB * wb + normalC * wc, faceNormal);
                        const Vec2 uv = a.uv * wa + b.uv * wb + c.uv * wc;

                        const float heightValue = sampleHeight(
                            heightRgba, heightWidth, heightHeight,
                            uv, options.textureTransform);
                        const float deltaU = 1.0f / static_cast<float>(heightWidth);
                        const float deltaV = 1.0f / static_cast<float>(heightHeight);
                        const float heightDu = (
                            sampleHeight(heightRgba, heightWidth, heightHeight,
                                {uv.x + deltaU, uv.y}, options.textureTransform) -
                            sampleHeight(heightRgba, heightWidth, heightHeight,
                                {uv.x - deltaU, uv.y}, options.textureTransform)) /
                            (2.0f * deltaU) * options.heightScale;
                        const float heightDv = (
                            sampleHeight(heightRgba, heightWidth, heightHeight,
                                {uv.x, uv.y + deltaV}, options.textureTransform) -
                            sampleHeight(heightRgba, heightWidth, heightHeight,
                                {uv.x, uv.y - deltaV}, options.textureTransform)) /
                            (2.0f * deltaV) * options.heightScale;

                        const Vec3 displacedDu = positionDu + baseNormal * heightDu;
                        const Vec3 displacedDv = positionDv + baseNormal * heightDv;
                        Vec3 normal = safeNormal(cross(displacedDu, displacedDv), baseNormal);
                        if (dot(normal, baseNormal) < 0.0f) normal = -normal;
                        Vec3 tangent = displacedDu - normal * dot(normal, displacedDu);
                        tangent = safeNormal(tangent, a.tangent);
                        const float tangentSign =
                            dot(cross(normal, tangent), displacedDv) < 0.0f ? -1.0f : 1.0f;

                        MeshVertex3D vertex{};
                        vertex.position = basePosition +
                            baseNormal * ((heightValue - options.midlevel) *
                                          options.heightScale);
                        vertex.normal = normal;
                        vertex.uv = uv;
                        vertex.tangent = tangent;
                        vertex.tangentSign = tangentSign;

                        const std::uint64_t localIndex =
                            gridIndex(options.subdivisions, i, j);
                        const std::uint64_t vertexIndex = output.vertices.size();
                        if (localIndex >= grid.size() ||
                            vertexIndex >= std::numeric_limits<std::uint32_t>::max()) {
                            return false;
                        }
                        grid[static_cast<std::size_t>(localIndex)] =
                            static_cast<std::uint32_t>(vertexIndex);
                        output.vertices.push_back(vertex);
                    }
                }

                const auto appendTriangle = [&](std::uint64_t ia,
                                                std::uint64_t ib,
                                                std::uint64_t ic) {
                    if (ia >= grid.size() || ib >= grid.size() || ic >= grid.size())
                        return false;
                    const std::uint32_t aIndex = grid[static_cast<std::size_t>(ia)];
                    const std::uint32_t bIndex = grid[static_cast<std::size_t>(ib)];
                    const std::uint32_t cIndex = grid[static_cast<std::size_t>(ic)];
                    if (aIndex == std::numeric_limits<std::uint32_t>::max() ||
                        bIndex == std::numeric_limits<std::uint32_t>::max() ||
                        cIndex == std::numeric_limits<std::uint32_t>::max()) return false;
                    output.indices.push_back(aIndex);
                    output.indices.push_back(bIndex);
                    output.indices.push_back(cIndex);
                    return true;
                };

                for (std::uint32_t i = 0; i < options.subdivisions; ++i) {
                    for (std::uint32_t j = 0; j < options.subdivisions - i; ++j) {
                        const std::uint64_t first = gridIndex(options.subdivisions, i, j);
                        const std::uint64_t second = gridIndex(options.subdivisions, i + 1U, j);
                        const std::uint64_t third = gridIndex(options.subdivisions, i, j + 1U);
                        if (!appendTriangle(first, second, third)) return false;
                        if (i + j + 1U < options.subdivisions) {
                            const std::uint64_t fourth =
                                gridIndex(options.subdivisions, i + 1U, j + 1U);
                            if (!appendTriangle(second, fourth, third)) return false;
                        }
                    }
                }
            }
            return true;
        };

        if (source.submeshes.empty()) {
            if (source.indices.size() > std::numeric_limits<std::uint32_t>::max() ||
                !processRange(0, static_cast<std::uint32_t>(source.indices.size()))) {
                return fail("Could not displace source mesh triangles.");
            }
        } else {
            output.submeshes.reserve(source.submeshes.size());
            for (const MeshSubmesh3D& sourceSubmesh : source.submeshes) {
                MeshSubmesh3D displacedSubmesh = sourceSubmesh;
                displacedSubmesh.firstIndex =
                    static_cast<std::uint32_t>(output.indices.size());
                if (!processRange(sourceSubmesh.firstIndex, sourceSubmesh.indexCount))
                    return fail("Could not displace a source submesh.");
                displacedSubmesh.indexCount = static_cast<std::uint32_t>(
                    output.indices.size() - displacedSubmesh.firstIndex);
                output.submeshes.push_back(std::move(displacedSubmesh));
            }
        }
    } catch (const std::bad_alloc&) {
        return fail("Insufficient memory while constructing displaced geometry.");
    } catch (...) {
        return fail("Unexpected failure while constructing displaced geometry.");
    }

    if (!output.isValid()) return fail("Geometry displacement produced an invalid mesh.");
    return true;
}

} // namespace yw::renderer
