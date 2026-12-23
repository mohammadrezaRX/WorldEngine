#pragma once

#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Math/Vec3.hpp"

#include <cstdint>
#include <vector>

namespace yw::renderer {

struct MeshVertex3D final {
    Vec3 position{};
    Vec3 normal{0.0f, 1.0f, 0.0f};
    Vec2 uv{};
};

struct Mesh3D final {
    std::vector<MeshVertex3D> vertices;
    std::vector<std::uint32_t> indices;

    [[nodiscard]] bool isValid() const noexcept {
        return vertices.size() >= 3 && indices.size() >= 3 && indices.size() % 3 == 0;
    }

    [[nodiscard]] static Mesh3D makeCube();
    [[nodiscard]] static Mesh3D makePlane();
    [[nodiscard]] static Mesh3D makeUvSphere(int sectors = 32, int stacks = 20);
};

} // namespace yw::renderer
