#pragma once

#include "YourWorld/Core/InputEvent.hpp"
#include "YourWorld/Math/Vec2.hpp"
#include "YourWorld/Renderer/Color.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

#include <cstdint>
#include <functional>
#include <string>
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

enum class CanvasWidgetType : std::uint8_t { Panel, Button, Image, Container, Text };
enum class CanvasLayoutDirection : std::uint8_t { Absolute, Horizontal, Vertical };
enum class CanvasTextDirection : std::uint8_t { Auto, LeftToRight, RightToLeft };

struct CanvasLayout final {
    CanvasLayoutDirection direction = CanvasLayoutDirection::Absolute;
    float padding = 0.0f;
    float spacing = 0.0f;
    bool fillCrossAxis = false;
};

struct CanvasButtonStyle final {
    renderer::Color normal{44, 52, 66, 255};
    renderer::Color hover{65, 80, 104, 255};
    renderer::Color pressed{31, 39, 52, 255};
    renderer::Color border{110, 125, 148, 255};
    float borderWidth = 1.0f;
};

enum class CanvasEventType : std::uint8_t {
    PointerEnter, PointerLeave, PointerMove, PointerDown, PointerUp, Click, PointerCancel,
    FocusGained, FocusLost, KeyDown
};

struct CanvasEvent final {
    CanvasEventType type = CanvasEventType::PointerEnter;
    CanvasWidgetId target = 0;
    CanvasWidgetId currentTarget = 0;
    Vec2 position{};
    std::int64_t pointerId = 0;
    KeyCode key = KeyCode::Unknown;
};

using CanvasEventHandler = std::function<bool(const CanvasEvent&)>;

// Coordinates are pixels from the top-left corner. Child bounds are local to
// their parent; horizontal/vertical containers position children automatically.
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
    [[nodiscard]] CanvasWidgetId addContainer(
        Rect2D bounds, renderer::Color fill, const CanvasLayout& layout = {},
        renderer::Color border = {0, 0, 0, 0}, float borderWidth = 0.0f);
    [[nodiscard]] CanvasWidgetId addButton(
        Rect2D bounds, const CanvasButtonStyle& style,
        std::function<void()> onClick);
    [[nodiscard]] CanvasWidgetId addImage(
        Rect2D bounds, renderer::TextureHandle texture,
        renderer::Color tint = {255, 255, 255, 255});
    // Font files are supplied by the game/app; UTF-8 shaping is provided by HarfBuzz.
    [[nodiscard]] CanvasWidgetId addText(renderer::Renderer3D& renderer,
        Rect2D bounds, const std::string& fontPath, const std::string& text,
        float pointSize, renderer::Color color = {255, 255, 255, 255},
        CanvasTextDirection direction = CanvasTextDirection::Auto);
    [[nodiscard]] bool setText(renderer::Renderer3D& renderer,
        CanvasWidgetId id, const std::string& text);

    [[nodiscard]] bool remove(CanvasWidgetId id) noexcept;
    void clear() noexcept;
    [[nodiscard]] bool setEnabled(CanvasWidgetId id, bool enabled) noexcept;
    [[nodiscard]] bool setParent(CanvasWidgetId child, CanvasWidgetId parent) noexcept;
    [[nodiscard]] bool setLayout(CanvasWidgetId container, const CanvasLayout& layout) noexcept;
    [[nodiscard]] bool setBounds(CanvasWidgetId id, Rect2D bounds) noexcept;
    [[nodiscard]] bool setEventHandler(CanvasWidgetId id, CanvasEventHandler handler);
    [[nodiscard]] bool setFocusable(CanvasWidgetId id, bool focusable) noexcept;
    [[nodiscard]] Rect2D getBounds(CanvasWidgetId id) const noexcept;
    [[nodiscard]] CanvasWidgetId focusedWidget() const noexcept { return focused_; }
    void setViewport(float width, float height) noexcept;

    [[nodiscard]] bool handleEvent(const InputEvent& event);
    void render(renderer::Renderer3D& renderer,
        const renderer::Camera3D& sceneCamera, float width, float height) const noexcept;

    [[nodiscard]] std::size_t size() const noexcept { return widgets_.size(); }
    [[nodiscard]] bool isCreated() const noexcept { return quadMesh_ != 0; }

private:
    struct Widget final {
        CanvasWidgetId id = 0;
        CanvasWidgetId parent = 0;
        CanvasWidgetType type = CanvasWidgetType::Panel;
        Rect2D bounds{};
        renderer::Color color{};
        renderer::Color textColor{255, 255, 255, 255};
        renderer::Color border{};
        float borderWidth = 0.0f;
        CanvasButtonStyle buttonStyle{};
        CanvasLayout layout{};
        renderer::TextureHandle texture = 0;
        bool ownsTexture = false;
        std::string fontPath;
        std::string text;
        float pointSize = 16.0f;
        float wrapWidth = 0.0f;
        float textWidth = 0.0f;
        float textHeight = 0.0f;
        CanvasTextDirection textDirection = CanvasTextDirection::Auto;
        bool enabled = true;
        bool focusable = false;
        std::function<void()> onClick;
        CanvasEventHandler onEvent;
    };

    [[nodiscard]] Vec2 eventPosition(const InputEvent& event) const noexcept;
    [[nodiscard]] CanvasWidgetId hitTest(Vec2 point) const noexcept;
    [[nodiscard]] CanvasWidgetId allocateId() noexcept;
    [[nodiscard]] const Widget* findWidget(CanvasWidgetId id) const noexcept;
    [[nodiscard]] Widget* findWidget(CanvasWidgetId id) noexcept;
    [[nodiscard]] Rect2D resolvedBounds(const Widget& widget) const noexcept;
    [[nodiscard]] bool effectivelyEnabled(const Widget& widget) const noexcept;
    [[nodiscard]] bool isPressed(CanvasWidgetId id) const noexcept;
    [[nodiscard]] bool dispatch(CanvasEvent event);
    void drawRect(renderer::Renderer3D& renderer, Rect2D rect,
        renderer::Color color) const noexcept;

    enum class PointerKind : std::uint8_t { Mouse, Touch };
    struct PointerCapture final {
        PointerKind kind = PointerKind::Mouse;
        std::int64_t id = 0;
        CanvasWidgetId widget = 0;
    };

    std::vector<Widget> widgets_;
    std::vector<PointerCapture> pointerCaptures_;
    CanvasWidgetId nextId_ = 1;
    CanvasWidgetId hovered_ = 0;
    CanvasWidgetId focused_ = 0;
    renderer::MeshHandle quadMesh_ = 0;
    renderer::Renderer3D* renderer_ = nullptr;
    bool ttfInitialized_ = false;
    float viewportWidth_ = 1.0f;
    float viewportHeight_ = 1.0f;
};

} // namespace yw::ui
