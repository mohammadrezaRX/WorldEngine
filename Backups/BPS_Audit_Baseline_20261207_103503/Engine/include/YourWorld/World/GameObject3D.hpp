#pragma once

#include "YourWorld/Renderer/Material3D.hpp"
#include "YourWorld/World/Collider3D.hpp"
#include "YourWorld/World/RigidBody3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <cstdint>
#include <string>

namespace yw {

using ObjectId3D = std::uint32_t;
using MeshHandle3D = std::uint32_t;

struct GameObject3D final {
    ObjectId3D id = 0;
    std::string name;
    Transform3D transform{};
    Collider3D collider{};
    RigidBody3D body{};
    MeshHandle3D mesh = 0;
    renderer::Material3D material{};
    bool visible = true;
};

} // namespace yw
