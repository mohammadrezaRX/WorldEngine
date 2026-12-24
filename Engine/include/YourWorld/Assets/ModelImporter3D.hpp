#pragma once
#include "YourWorld/Assets/Model3D.hpp"

namespace yw::assets {
[[nodiscard]] inline bool importModel3D(
    const std::string& path, Model3D& model, std::string& error) {
    return loadGLBModel(path, model, error);
}
} // namespace yw::assets
