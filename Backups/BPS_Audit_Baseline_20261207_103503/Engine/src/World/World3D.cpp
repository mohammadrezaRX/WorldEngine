#include "YourWorld/World/World3D.hpp"

#include <algorithm>
#include <utility>

namespace yw {

GameObject3D& World3D::createObject(
    std::string name, MeshHandle3D mesh, const Transform3D& transform,
    const renderer::Material3D& material) {
    GameObject3D object;
    object.id = nextId_++;
    object.name = std::move(name);
    object.mesh = mesh;
    object.transform = transform;
    object.material = material;
    objects_.push_back(std::move(object));
    return objects_.back();
}

bool World3D::destroy(ObjectId3D id) {
    const auto it = std::find_if(objects_.begin(), objects_.end(),
        [id](const GameObject3D& object) { return object.id == id; });
    if (it == objects_.end()) return false;
    objects_.erase(it);
    return true;
}

GameObject3D* World3D::find(ObjectId3D id) noexcept {
    const auto it = std::find_if(objects_.begin(), objects_.end(),
        [id](const GameObject3D& object) { return object.id == id; });
    return it == objects_.end() ? nullptr : &(*it);
}

const GameObject3D* World3D::find(ObjectId3D id) const noexcept {
    const auto it = std::find_if(objects_.cbegin(), objects_.cend(),
        [id](const GameObject3D& object) { return object.id == id; });
    return it == objects_.cend() ? nullptr : &(*it);
}

void World3D::clear() noexcept {
    objects_.clear();
    nextId_ = 1;
}

} // namespace yw
