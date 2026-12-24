#pragma once

#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Math/Vec3.hpp"
#include "YourWorld/Renderer/Material3D.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace yw::renderer {

struct MeshVertex3D final {
    Vec3 position{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    Vec2 uv{};
    Vec3 tangent{};
    float tangentSign = 1.0f;
};

struct MeshSubmesh3D final {
    std::uint32_t firstIndex = 0;
    std::uint32_t indexCount = 0;
    std::uint32_t materialIndex = 0;
    // Optional source names are preserved by the importer and GPU upload.
    std::string name;
    std::string materialName;
};

struct Mesh3D final {
    std::vector<MeshVertex3D> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<Material3D> materials;
    std::vector<MeshSubmesh3D> submeshes;

    [[nodiscard]] bool isValid() const noexcept {
        if (vertices.size() < 3 || indices.size() < 3 || indices.size() % 3 != 0) {
            return false;
        }
        for (const std::uint32_t index : indices) {
            if (index >= vertices.size()) return false;
        }
        std::uint64_t expectedFirstIndex = 0;
        for (const MeshSubmesh3D& submesh : submeshes) {
            const std::uint64_t end =
                static_cast<std::uint64_t>(submesh.firstIndex) + submesh.indexCount;
            if (submesh.firstIndex != expectedFirstIndex ||
                submesh.indexCount < 3 || submesh.indexCount % 3 != 0 ||
                end > indices.size() ||
                (!materials.empty() && submesh.materialIndex >= materials.size())) {
                return false;
            }
            expectedFirstIndex = end;
        }
        return submeshes.empty() || expectedFirstIndex == indices.size();
    }

    [[nodiscard]] static Mesh3D makeCube();
    [[nodiscard]] static Mesh3D makePlane();
    [[nodiscard]] static Mesh3D makeUvSphere(int sectors = 32, int stacks = 20);
};

} // namespace yw::renderer
