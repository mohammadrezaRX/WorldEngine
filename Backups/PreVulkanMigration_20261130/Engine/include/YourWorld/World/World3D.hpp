#pragma once

#include "YourWorld/World/GameObject3D.hpp"

#include <string>
#include <vector>

namespace yw {

class World3D final {
public:
    [[nodiscard]] GameObject3D& createObject(
        std::string name, MeshHandle3D mesh, const Transform3D& transform,
        const renderer::Material3D& material = {});
    [[nodiscard]] bool destroy(ObjectId3D id);
    [[nodiscard]] GameObject3D* find(ObjectId3D id) noexcept;
    [[nodiscard]] const GameObject3D* find(ObjectId3D id) const noexcept;
    void clear() noexcept;

    [[nodiscard]] std::vector<GameObject3D>& objects() noexcept { return objects_; }
    [[nodiscard]] const std::vector<GameObject3D>& objects() const noexcept { return objects_; }
    [[nodiscard]] std::size_t size() const noexcept { return objects_.size(); }

private:
    ObjectId3D nextId_ = 1;
    std::vector<GameObject3D> objects_;
};

} // namespace yw
