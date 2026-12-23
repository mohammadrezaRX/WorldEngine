#pragma once

#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/World/Collider2D.hpp"
#include "YourWorld/World/RigidBody2D.hpp"
#include "YourWorld/World/Transform2D.hpp"

#include <cstdint>
#include <string>

namespace yw {

using ObjectId = std::uint32_t;

struct GameObject2D final {
    ObjectId id = 0;
    std::string name;
    Transform2D transform{};
    Collider2D collider{};
    RigidBody2D body{};
    renderer::Color color{};
    bool visible = true;
};

} // namespace yw