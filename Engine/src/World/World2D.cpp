#include "YourWorld/World/World2D.hpp"

#include <algorithm>
#include <utility>

namespace yw {

GameObject2D World2D::makeBaseObject(
    const std::string& name,
    Vec2 position,
    float mass,
    renderer::Color color,
    bool isStatic
) {
    GameObject2D object;
    object.id = nextId_++;
    object.name = name;
    object.transform.position = position;
    object.body.isStatic = isStatic || mass <= 0.0f;
    object.body.mass = object.body.isStatic ? 0.0f : std::max(mass, 0.001f);
    object.color = color;
    return object;
}

GameObject2D& World2D::createCircle(
    const std::string& name,
    Vec2 position,
    float radius,
    float mass,
    renderer::Color color,
    bool isStatic
) {
    GameObject2D object = makeBaseObject(name, position, mass, color, isStatic);
    object.collider = Collider2D::makeCircle(std::max(radius, 0.5f));
    objects_.push_back(std::move(object));
    return objects_.back();
}

GameObject2D& World2D::createBox(
    const std::string& name,
    Vec2 position,
    Vec2 size,
    float mass,
    renderer::Color color,
    bool isStatic
) {
    GameObject2D object = makeBaseObject(name, position, mass, color, isStatic);
    object.collider = Collider2D::makeBox({std::max(size.x, 1.0f), std::max(size.y, 1.0f)});
    objects_.push_back(std::move(object));
    return objects_.back();
}

bool World2D::destroy(ObjectId id) {
    const auto it = std::find_if(objects_.begin(), objects_.end(),
        [id](const GameObject2D& object) { return object.id == id; });
    if (it == objects_.end()) return false;
    objects_.erase(it);
    return true;
}

GameObject2D* World2D::find(ObjectId id) noexcept {
    const auto it = std::find_if(objects_.begin(), objects_.end(),
        [id](const GameObject2D& object) { return object.id == id; });
    return it == objects_.end() ? nullptr : &(*it);
}

const GameObject2D* World2D::find(ObjectId id) const noexcept {
    const auto it = std::find_if(objects_.cbegin(), objects_.cend(),
        [id](const GameObject2D& object) { return object.id == id; });
    return it == objects_.cend() ? nullptr : &(*it);
}

void World2D::clear() noexcept {
    objects_.clear();
    nextId_ = 1;
}

} // namespace yw