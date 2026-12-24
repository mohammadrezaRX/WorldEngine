#pragma once

#include "YourWorld/Core/InputEvent.hpp"
#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace yw::ui {

using CanvasWidgetId = std::uint32_t;

struct Rect2D final {
    float x = 0.0f;
    float y = 0.0f;
    float width = 0.0f;
    float height = 0.0f;

    [[nodiscard]] bool contains(Vec2 point) const noexcept {
        return width > 0.0f && height > 0.0f &&
            point.x >= x && point.y >= y &&
            point.x <= x + width && point.y <= y + height;
    }
};

enum class CanvasWidgetType : std::uint8_t { Panel, Button, Image };

struct CanvasButtonStyle final {
    renderer::Color normal{44, 52, 66, 255};
    renderer::Color hover{65, 80, 104, 255};
    renderer::Color pressed{31, 39, 52, 255};
    renderer::Color border{110, 125, 148, 255};
    float borderWidth = 1.0f;
};

// Screen-space canvas for reusable HUD/menu controls. Coordinates are pixels
// from the top-left corner. Text is supplied by a separate text-rendering layer.
class Canvas2D final {
public:
    Canvas2D() = default;
    Canvas2D(const Canvas2D&) = delete;
    Canvas2D& operator=(const Canvas2D&) = delete;

    [[nodiscard]] bool create(renderer::Renderer3D& renderer);
    void destroy(renderer::Renderer3D& renderer) noexcept;

    [[nodiscard]] CanvasWidgetId addPanel(
        Rect2D bounds, renderer::Color fill,
        renderer::Color border = {0, 0, 0, 0}, float borderWidth = 0.0f);
    [[nodiscard]] CanvasWidgetId addButton(
        Rect2D bounds, const CanvasButtonStyle& style,
        std::function<void()> onClick);
    [[nodiscard]] CanvasWidgetId addImage(
        Rect2D bounds, renderer::TextureHandle texture,
        renderer::Color tint = {255, 255, 255, 255});

    [[nodiscard]] bool remove(CanvasWidgetId id) noexcept;
    void clear() noexcept;
    [[nodiscard]] bool setEnabled(CanvasWidgetId id, bool enabled) noexcept;
    void setViewport(float width, float height) noexcept;

    [[nodiscard]] bool handleEvent(const InputEvent& event);
    void render(renderer::Renderer3D& renderer,
        const renderer::Camera3D& sceneCamera, float width, float height) const noexcept;

    [[nodiscard]] std::size_t size() const noexcept { return widgets_.size(); }
    [[nodiscard]] bool isCreated() const noexcept { return quadMesh_ != 0; }

private:
    struct Widget final {
        CanvasWidgetId id = 0;
        CanvasWidgetType type = CanvasWidgetType::Panel;
        Rect2D bounds{};
        renderer::Color color{};
        renderer::Color border{};
        float borderWidth = 0.0f;
        CanvasButtonStyle buttonStyle{};
        renderer::TextureHandle texture = 0;
        bool enabled = true;
        std::function<void()> onClick;
    };

    [[nodiscard]] Vec2 eventPosition(const InputEvent& event) const noexcept;
    [[nodiscard]] CanvasWidgetId hitTest(Vec2 point) const noexcept;
    [[nodiscard]] CanvasWidgetId allocateId() noexcept;
    void drawRect(renderer::Renderer3D& renderer, Rect2D rect,
        renderer::Color color) const noexcept;

    std::vector<Widget> widgets_;
    CanvasWidgetId nextId_ = 1;
    CanvasWidgetId hovered_ = 0;
    CanvasWidgetId pressed_ = 0;
    enum class PointerKind : std::uint8_t { None, Mouse, Touch };
    PointerKind activePointer_ = PointerKind::None;
    std::int64_t activeTouchId_ = 0;
    renderer::MeshHandle quadMesh_ = 0;
    float viewportWidth_ = 1.0f;
    float viewportHeight_ = 1.0f;
};

} // namespace yw::ui
