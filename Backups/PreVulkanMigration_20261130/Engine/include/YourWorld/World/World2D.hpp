#pragma once

#include "YourWorld/World/GameObject2D.hpp"

#include <string>
#include <vector>

namespace yw {

class World2D final {
public:
    [[nodiscard]] GameObject2D& createCircle(
        const std::string& name,
        Vec2 position,
        float radius,
        float mass,
        renderer::Color color,
        bool isStatic = false
    );

    [[nodiscard]] GameObject2D& createBox(
        const std::string& name,
        Vec2 position,
        Vec2 size,
        float mass,
        renderer::Color color,
        bool isStatic = false
    );

    [[nodiscard]] bool destroy(ObjectId id);
    [[nodiscard]] GameObject2D* find(ObjectId id) noexcept;
    [[nodiscard]] const GameObject2D* find(ObjectId id) const noexcept;
    void clear() noexcept;

    [[nodiscard]] std::vector<GameObject2D>& objects() noexcept { return objects_; }
    [[nodiscard]] const std::vector<GameObject2D>& objects() const noexcept { return objects_; }
    [[nodiscard]] std::size_t size() const noexcept { return objects_.size(); }

private:
    [[nodiscard]] GameObject2D makeBaseObject(
        const std::string& name,
        Vec2 position,
        float mass,
        renderer::Color color,
        bool isStatic
    );

    ObjectId nextId_ = 1;
    std::vector<GameObject2D> objects_;
};

} // namespace yw