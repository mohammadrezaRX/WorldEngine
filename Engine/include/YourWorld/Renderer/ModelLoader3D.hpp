#pragma once

#include "YourWorld/Renderer/Mesh3D.hpp"

#include <string>

namespace yw::renderer {

// Loads glTF 2.0 (.gltf) and binary glTF (.glb), including node transforms,
// primitive/material boundaries and external or embedded image payloads.
[[nodiscard]] bool loadGLTF3D(
    const std::string& path,
    Mesh3D& output,
    std::string* errorMessage = nullptr) noexcept;

} // namespace yw::renderer
