#include "YourWorld/Renderer/Mesh3D.hpp"

#include <algorithm>
#include <cmath>

namespace yw::renderer {
namespace {
constexpr float halfExtent = 0.5f;
constexpr float pi = 3.14159265358979323846f;

void addFace(Mesh3D& mesh, Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 normal) {
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({a, normal, {0.0f, 0.0f}});
    mesh.vertices.push_back({b, normal, {1.0f, 0.0f}});
    mesh.vertices.push_back({c, normal, {1.0f, 1.0f}});
    mesh.vertices.push_back({d, normal, {0.0f, 1.0f}});
    mesh.indices.insert(mesh.indices.end(), {
        base, base + 1, base + 2, base, base + 2, base + 3
    });
}
} // namespace

Mesh3D Mesh3D::makeCube() {
    Mesh3D mesh;
    const float h = halfExtent;

    addFace(mesh, {-h,-h,h}, {h,-h,h}, {h,h,h}, {-h,h,h}, {0,0,1});
    addFace(mesh, {h,-h,-h}, {-h,-h,-h}, {-h,h,-h}, {h,h,-h}, {0,0,-1});
    addFace(mesh, {h,-h,h}, {h,-h,-h}, {h,h,-h}, {h,h,h}, {1,0,0});
    addFace(mesh, {-h,-h,-h}, {-h,-h,h}, {-h,h,h}, {-h,h,-h}, {-1,0,0});
    addFace(mesh, {-h,h,h}, {h,h,h}, {h,h,-h}, {-h,h,-h}, {0,1,0});
    addFace(mesh, {-h,-h,-h}, {h,-h,-h}, {h,-h,h}, {-h,-h,h}, {0,-1,0});
    return mesh;
}

Mesh3D Mesh3D::makePlane() {
    Mesh3D mesh;
    mesh.vertices = {
        {{-halfExtent, 0.0f, -halfExtent}, {0,1,0}, {0,0}},
        {{-halfExtent, 0.0f,  halfExtent}, {0,1,0}, {0,1}},
        {{ halfExtent, 0.0f,  halfExtent}, {0,1,0}, {1,1}},
        {{ halfExtent, 0.0f, -halfExtent}, {0,1,0}, {1,0}}
    };
    mesh.indices = {0, 1, 2, 0, 2, 3};
    return mesh;
}

Mesh3D Mesh3D::makeUvSphere(int sectors, int stacks) {
    Mesh3D mesh;
    sectors = std::clamp(sectors, 8, 128);
    stacks = std::clamp(stacks, 4, 128);
    mesh.vertices.reserve(static_cast<std::size_t>((sectors + 1) * (stacks + 1)));
    mesh.indices.reserve(static_cast<std::size_t>(sectors * stacks * 6));

    for (int stack = 0; stack <= stacks; ++stack) {
        const float v = static_cast<float>(stack) / static_cast<float>(stacks);
        const float theta = pi * v;
        const float ring = std::sin(theta);
        const float y = std::cos(theta);

        for (int sector = 0; sector <= sectors; ++sector) {
            const float u = static_cast<float>(sector) / static_cast<float>(sectors);
            const float phi = 2.0f * pi * u;
            const Vec3 normal{ring * std::cos(phi), y, ring * std::sin(phi)};
            mesh.vertices.push_back({normal * halfExtent, normal, {u, v}});
        }
    }

    for (int stack = 0; stack < stacks; ++stack) {
        for (int sector = 0; sector < sectors; ++sector) {
            const std::uint32_t a = static_cast<std::uint32_t>(
                stack * (sectors + 1) + sector);
            const std::uint32_t b = a + static_cast<std::uint32_t>(sectors + 1);
            mesh.indices.insert(mesh.indices.end(), {a, b, a + 1, a + 1, b, b + 1});
        }
    }
    return mesh;
}

} // namespace yw::renderer
