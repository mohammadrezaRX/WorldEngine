#include "YourWorld/UI/Canvas2D.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <SDL3/SDL.h>
#include <SDL3_ttf/SDL_ttf.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace yw::ui {
namespace {
[[nodiscard]] renderer::Mesh3D makeCanvasQuad() {
    renderer::Mesh3D mesh;
    mesh.vertices = {
        {{-0.5f,-0.5f,0.0f},{0.0f,0.0f,-1.0f},{0.0f,0.0f},{1.0f,0.0f,0.0f},1.0f},
        {{ 0.5f,-0.5f,0.0f},{0.0f,0.0f,-1.0f},{1.0f,0.0f},{1.0f,0.0f,0.0f},1.0f},
        {{ 0.5f, 0.5f,0.0f},{0.0f,0.0f,-1.0f},{1.0f,1.0f},{1.0f,0.0f,0.0f},1.0f},
        {{-0.5f, 0.5f,0.0f},{0.0f,0.0f,-1.0f},{0.0f,1.0f},{1.0f,0.0f,0.0f},1.0f}
    };
    mesh.indices = {0,1,2,0,2,3};
    return mesh;
}
[[nodiscard]] renderer::TextureHandle makeTextTexture(
    renderer::Renderer3D& renderer, const std::string& fontPath,
    const std::string& text, float pointSize, renderer::Color color,
    CanvasTextDirection direction, float wrapWidth,
    int& outputWidth, int& outputHeight) {
    outputWidth = outputHeight = 0;
    if (fontPath.empty() || pointSize <= 0.0f || text.empty()) return 0;
    TTF_Font* font = TTF_OpenFont(fontPath.c_str(), pointSize);
    if (font == nullptr) return 0;
    if (direction != CanvasTextDirection::Auto) {
        const TTF_Direction ttfDirection = direction == CanvasTextDirection::RightToLeft
            ? TTF_DIRECTION_RTL : TTF_DIRECTION_LTR;
        if (!TTF_SetFontDirection(font, ttfDirection)) {
            TTF_CloseFont(font);
            return 0;
        }
    }
    const SDL_Color foreground{color.r, color.g, color.b, color.a};
    SDL_Surface* rendered = wrapWidth > 0.0f
        ? TTF_RenderText_Blended_Wrapped(font, text.c_str(), 0, foreground,
            static_cast<int>(std::clamp(wrapWidth, 1.0f, 16384.0f)))
        : TTF_RenderText_Blended(font, text.c_str(), 0, foreground);
    TTF_CloseFont(font);
    if (rendered == nullptr) return 0;
    SDL_Surface* rgba = SDL_ConvertSurface(rendered, SDL_PIXELFORMAT_RGBA32);
    SDL_DestroySurface(rendered);
    if (rgba == nullptr || rgba->w <= 0 || rgba->h <= 0) {
        if (rgba != nullptr) SDL_DestroySurface(rgba);
        return 0;
    }
    const auto texture = renderer.createUiTextureFromRGBA(
        static_cast<const std::uint8_t*>(rgba->pixels),
        static_cast<std::uint32_t>(rgba->w),
        static_cast<std::uint32_t>(rgba->h),
        static_cast<std::uint32_t>(rgba->pitch));
    if (texture != 0) {
        outputWidth = rgba->w;
        outputHeight = rgba->h;
    }
    SDL_DestroySurface(rgba);
    return texture;
}
[[nodiscard]] renderer::Material3D flatMaterial(renderer::Color color) noexcept {
    renderer::Material3D material;
    material.baseColor = {
        static_cast<float>(color.r)/255.0f,
        static_cast<float>(color.g)/255.0f,
        static_cast<float>(color.b)/255.0f
    };
    material.baseColorAlpha = static_cast<float>(color.a)/255.0f;
    material.alphaMode = color.a < 255 ? renderer::MaterialAlphaMode3D::Blend
                                        : renderer::MaterialAlphaMode3D::Opaque;
    material.unlit = true;
    return material;
}
} // namespace

bool Canvas2D::create(renderer::Renderer3D& renderer) {
    if (quadMesh_ != 0) return renderer_ == &renderer;
    if (renderer_ != nullptr && renderer_ != &renderer) return false;
    if (!ttfInitialized_) {
        if (!TTF_Init()) return false;
        ttfInitialized_ = true;
    }
    renderer_ = &renderer;
    const auto quad = makeCanvasQuad();
    quadMesh_ = renderer.createMesh(quad);
    if (quadMesh_ == 0) {
        // addText may have been used before create(); release those textures too.
        clear();
        TTF_Quit();
        ttfInitialized_ = false;
        renderer_ = nullptr;
        return false;
    }
    return true;
}
void Canvas2D::destroy(renderer::Renderer3D& renderer) noexcept {
    if (renderer_ != nullptr && renderer_ != &renderer) return;
    clear();
    if (quadMesh_ != 0) renderer.destroyMesh(quadMesh_);
    quadMesh_ = 0;
    if (ttfInitialized_) {
        TTF_Quit();
        ttfInitialized_ = false;
    }
    renderer_ = nullptr;
}
CanvasWidgetId Canvas2D::allocateId() noexcept {
    for (std::size_t attempt = 0; attempt <= widgets_.size(); ++attempt) {
        const CanvasWidgetId candidate = nextId_++;
        if (nextId_ == 0) nextId_ = 1;
        if (candidate == 0) continue;
        const bool used = std::any_of(widgets_.begin(), widgets_.end(),
            [candidate](const Widget& widget) { return widget.id == candidate; });
        if (!used) return candidate;
    }
    return 0;
}
const Canvas2D::Widget* Canvas2D::findWidget(CanvasWidgetId id) const noexcept {
    const auto it = std::find_if(widgets_.begin(), widgets_.end(),
        [id](const Widget& widget) { return widget.id == id; });
    return it == widgets_.end() ? nullptr : &*it;
}
Canvas2D::Widget* Canvas2D::findWidget(CanvasWidgetId id) noexcept {
    const auto it = std::find_if(widgets_.begin(), widgets_.end(),
        [id](const Widget& widget) { return widget.id == id; });
    return it == widgets_.end() ? nullptr : &*it;
}
CanvasWidgetId Canvas2D::addPanel(Rect2D bounds, renderer::Color fill,
    renderer::Color border, float borderWidth) {
    const auto id = allocateId();
    if (id == 0) return 0;
    Widget widget;
    widget.id = id;
    widget.type = CanvasWidgetType::Panel;
    widget.bounds = bounds;
    widget.color = fill;
    widget.border = border;
    widget.borderWidth = std::max(0.0f, borderWidth);
    widgets_.push_back(std::move(widget));
    return id;
}
CanvasWidgetId Canvas2D::addContainer(Rect2D bounds, renderer::Color fill,
    const CanvasLayout& layout, renderer::Color border, float borderWidth) {
    const auto id = allocateId();
    if (id == 0) return 0;
    Widget widget;
    widget.id = id;
    widget.type = CanvasWidgetType::Container;
    widget.bounds = bounds;
    widget.color = fill;
    widget.border = border;
    widget.borderWidth = std::max(0.0f, borderWidth);
    widget.layout = layout;
    widget.layout.padding = std::max(0.0f, layout.padding);
    widget.layout.spacing = std::max(0.0f, layout.spacing);
    widgets_.push_back(std::move(widget));
    return id;
}
CanvasWidgetId Canvas2D::addButton(Rect2D bounds, const CanvasButtonStyle& style,
    std::function<void()> onClick) {
    const auto id = allocateId();
    if (id == 0) return 0;
    Widget widget;
    widget.id = id;
    widget.type = CanvasWidgetType::Button;
    widget.bounds = bounds;
    widget.buttonStyle = style;
    widget.color = style.normal;
    widget.border = style.border;
    widget.borderWidth = std::max(0.0f, style.borderWidth);
    widget.focusable = true;
    widget.onClick = std::move(onClick);
    widgets_.push_back(std::move(widget));
    return id;
}
CanvasWidgetId Canvas2D::addImage(Rect2D bounds, renderer::TextureHandle texture,
    renderer::Color tint) {
    const auto id = allocateId();
    if (id == 0) return 0;
    Widget widget;
    widget.id = id;
    widget.type = CanvasWidgetType::Image;
    widget.bounds = bounds;
    widget.texture = texture;
    widget.color = tint;
    widgets_.push_back(std::move(widget));
    return id;
}
CanvasWidgetId Canvas2D::addText(renderer::Renderer3D& renderer, Rect2D bounds,
    const std::string& fontPath, const std::string& text, float pointSize,
    renderer::Color color, CanvasTextDirection direction) {
    if (renderer_ != nullptr && renderer_ != &renderer) return 0;
    if (!ttfInitialized_) {
        if (!TTF_Init()) return 0;
        ttfInitialized_ = true;
    }
    int textureWidth = 0;
    int textureHeight = 0;
    const auto texture = makeTextTexture(renderer, fontPath, text, pointSize,
        color, direction, bounds.width, textureWidth, textureHeight);
    if (texture == 0) return 0;
    const auto id = allocateId();
    if (id == 0) {
        renderer.destroyUiTexture(texture);
        return 0;
    }
    renderer_ = &renderer;
    Widget widget;
    widget.id = id;
    widget.type = CanvasWidgetType::Text;
    widget.bounds = bounds; // Layout box; width is also the text wrap limit.
    widget.wrapWidth = bounds.width;
    widget.textWidth = static_cast<float>(textureWidth);
    widget.textHeight = static_cast<float>(textureHeight);
    widget.texture = texture;
    widget.ownsTexture = true;
    widget.fontPath = fontPath;
    widget.text = text;
    widget.pointSize = pointSize;
    widget.textDirection = direction;
    widget.color = {255, 255, 255, 255}; // Color is baked into the glyph surface.
    widget.textColor = color;
    widgets_.push_back(std::move(widget));
    return id;
}
bool Canvas2D::setText(renderer::Renderer3D& renderer, CanvasWidgetId id,
    const std::string& text) {
    if (renderer_ != nullptr && renderer_ != &renderer) return false;
    Widget* widget = findWidget(id);
    if (widget == nullptr || widget->type != CanvasWidgetType::Text) return false;
    if (!ttfInitialized_) {
        if (!TTF_Init()) return false;
        ttfInitialized_ = true;
    }
    int textureWidth = 0;
    int textureHeight = 0;
    const auto texture = makeTextTexture(renderer, widget->fontPath, text,
        widget->pointSize, widget->textColor, widget->textDirection, widget->wrapWidth,
        textureWidth, textureHeight);
    if (texture == 0) return false;
    if (widget->ownsTexture && widget->texture != 0) renderer.destroyUiTexture(widget->texture);
    widget->texture = texture;
    widget->ownsTexture = true;
    widget->text = text;
    widget->textWidth = static_cast<float>(textureWidth);
    widget->textHeight = static_cast<float>(textureHeight);
    renderer_ = &renderer;
    return true;
}
bool Canvas2D::remove(CanvasWidgetId id) noexcept {
    if (findWidget(id) == nullptr) return false;
    std::vector<CanvasWidgetId> removed{id};
    for (std::size_t cursor = 0; cursor < removed.size(); ++cursor) {
        for (const Widget& widget : widgets_) {
            if (widget.parent == removed[cursor] &&
                std::find(removed.begin(), removed.end(), widget.id) == removed.end()) {
                removed.push_back(widget.id);
            }
        }
    }
    if (std::find(removed.begin(), removed.end(), hovered_) != removed.end()) hovered_ = 0;
    std::erase_if(pointerCaptures_, [&removed](const PointerCapture& capture) {
        return std::find(removed.begin(), removed.end(), capture.widget) != removed.end();
    });
    if (std::find(removed.begin(), removed.end(), focused_) != removed.end()) focused_ = 0;
    if (renderer_ != nullptr) {
        // Release owned text textures before their widget records are erased.
        for (const Widget& widget : widgets_) {
            if (std::find(removed.begin(), removed.end(), widget.id) != removed.end() &&
                widget.ownsTexture && widget.texture != 0) {
                renderer_->destroyUiTexture(widget.texture);
            }
        }
    }
    std::erase_if(widgets_, [&removed](const Widget& widget) {
        return std::find(removed.begin(), removed.end(), widget.id) != removed.end();
    });
    return true;
}
void Canvas2D::clear() noexcept {
    if (renderer_ != nullptr) {
        for (const Widget& widget : widgets_) {
            if (widget.ownsTexture && widget.texture != 0) {
                renderer_->destroyUiTexture(widget.texture);
            }
        }
    }
    widgets_.clear();
    pointerCaptures_.clear();
    hovered_ = focused_ = 0;
}
bool Canvas2D::setEnabled(CanvasWidgetId id, bool enabled) noexcept {
    Widget* widget = findWidget(id);
    if (widget == nullptr) return false;
    widget->enabled = enabled;
    if (!enabled) {
        const auto belongsToDisabledSubtree = [this, id](CanvasWidgetId candidate) {
            while (candidate != 0) {
                if (candidate == id) return true;
                const Widget* current = findWidget(candidate);
                if (current == nullptr) break;
                candidate = current->parent;
            }
            return false;
        };
        if (belongsToDisabledSubtree(hovered_)) hovered_ = 0;
        std::erase_if(pointerCaptures_, [&](const PointerCapture& capture) {
            return belongsToDisabledSubtree(capture.widget);
        });
        if (belongsToDisabledSubtree(focused_)) focused_ = 0;
    }
    return true;
}
bool Canvas2D::setParent(CanvasWidgetId child, CanvasWidgetId parent) noexcept {
    Widget* childWidget = findWidget(child);
    const Widget* parentWidget = findWidget(parent);
    if (childWidget == nullptr || parentWidget == nullptr ||
        parentWidget->type != CanvasWidgetType::Container || child == parent) return false;
    CanvasWidgetId ancestor = parent;
    std::size_t hierarchyDepth = 0;
    while (ancestor != 0) {
        if (ancestor == child || ++hierarchyDepth > 64) return false;
        const Widget* item = findWidget(ancestor);
        if (item == nullptr) break;
        ancestor = item->parent;
    }
    childWidget->parent = parent;
    return true;
}
bool Canvas2D::setLayout(CanvasWidgetId container, const CanvasLayout& layout) noexcept {
    Widget* widget = findWidget(container);
    if (widget == nullptr || widget->type != CanvasWidgetType::Container) return false;
    widget->layout = layout;
    widget->layout.padding = std::max(0.0f, layout.padding);
    widget->layout.spacing = std::max(0.0f, layout.spacing);
    return true;
}
bool Canvas2D::setBounds(CanvasWidgetId id, Rect2D bounds) noexcept {
    Widget* widget = findWidget(id);
    if (widget == nullptr) return false;
    widget->bounds = bounds;
    return true;
}
bool Canvas2D::setEventHandler(CanvasWidgetId id, CanvasEventHandler handler) {
    Widget* widget = findWidget(id);
    if (widget == nullptr) return false;
    widget->onEvent = std::move(handler);
    return true;
}
bool Canvas2D::setFocusable(CanvasWidgetId id, bool focusable) noexcept {
    Widget* widget = findWidget(id);
    if (widget == nullptr) return false;
    widget->focusable = focusable;
    if (!focusable && focused_ == id) focused_ = 0;
    return true;
}
Rect2D Canvas2D::resolvedBounds(const Widget& widget) const noexcept {
    if (widget.parent == 0) return widget.bounds;
    const Widget* parent = findWidget(widget.parent);
    if (parent == nullptr) return widget.bounds;
    const Rect2D parentBounds = resolvedBounds(*parent);
    const float padding = parent->layout.padding;
    if (parent->layout.direction == CanvasLayoutDirection::Absolute) {
        return {parentBounds.x + padding + widget.bounds.x,
                parentBounds.y + padding + widget.bounds.y,
                widget.bounds.width, widget.bounds.height};
    }
    float cursor = parent->layout.direction == CanvasLayoutDirection::Horizontal
        ? parentBounds.x + padding : parentBounds.y + padding;
    for (const Widget& sibling : widgets_) {
        if (sibling.parent != widget.parent) continue;
        if (sibling.id == widget.id) break;
        cursor += parent->layout.direction == CanvasLayoutDirection::Horizontal
            ? sibling.bounds.width : sibling.bounds.height;
        cursor += parent->layout.spacing;
    }
    if (parent->layout.direction == CanvasLayoutDirection::Horizontal) {
        const float height = parent->layout.fillCrossAxis
            ? std::max(0.0f, parentBounds.height - 2.0f * padding) : widget.bounds.height;
        return {cursor, parentBounds.y + padding, widget.bounds.width, height};
    }
    const float width = parent->layout.fillCrossAxis
        ? std::max(0.0f, parentBounds.width - 2.0f * padding) : widget.bounds.width;
    return {parentBounds.x + padding, cursor, width, widget.bounds.height};
}
Rect2D Canvas2D::getBounds(CanvasWidgetId id) const noexcept {
    const Widget* widget = findWidget(id);
    return widget == nullptr ? Rect2D{} : resolvedBounds(*widget);
}
bool Canvas2D::effectivelyEnabled(const Widget& widget) const noexcept {
    if (!widget.enabled) return false;
    CanvasWidgetId parent = widget.parent;
    while (parent != 0) {
        const Widget* ancestor = findWidget(parent);
        if (ancestor == nullptr || !ancestor->enabled) return false;
        parent = ancestor->parent;
    }
    return true;
}
void Canvas2D::setViewport(float width, float height) noexcept {
    viewportWidth_ = std::max(width, 1.0f);
    viewportHeight_ = std::max(height, 1.0f);
}
Vec2 Canvas2D::eventPosition(const InputEvent& event) const noexcept {
    if (event.type == InputEventType::TouchDown ||
        event.type == InputEventType::TouchMotion ||
        event.type == InputEventType::TouchUp) {
        return {event.touchX * viewportWidth_, event.touchY * viewportHeight_};
    }
    return {event.mouseX, event.mouseY};
}
CanvasWidgetId Canvas2D::hitTest(Vec2 point) const noexcept {
    const auto visit = [this, point](auto&& self, const Widget& widget) -> CanvasWidgetId {
        if (!effectivelyEnabled(widget)) return 0;
        // Descendants are above their container regardless of creation order.
        for (auto child = widgets_.rbegin(); child != widgets_.rend(); ++child) {
            if (child->parent != widget.id) continue;
            const CanvasWidgetId target = self(self, *child);
            if (target != 0) return target;
        }
        const Rect2D bounds = resolvedBounds(widget);
        if (bounds.width <= 0.0f || bounds.height <= 0.0f) return 0;
        if ((widget.type == CanvasWidgetType::Button || widget.onEvent) &&
            bounds.contains(point)) return widget.id;
        return 0;
    };
    for (auto root = widgets_.rbegin(); root != widgets_.rend(); ++root) {
        if (root->parent != 0) continue;
        const CanvasWidgetId target = visit(visit, *root);
        if (target != 0) return target;
    }
    return 0;
}
bool Canvas2D::dispatch(CanvasEvent event) {
    CanvasWidgetId current = event.target;
    bool handled = false;
    while (current != 0) {
        Widget* widget = findWidget(current);
        if (widget == nullptr) break;
        const CanvasWidgetId parent = widget->parent;
        if (widget->onEvent) {
            auto callback = widget->onEvent;
            event.currentTarget = current;
            handled = callback(event) || handled;
            if (handled) break;
        }
        current = parent;
    }
    return handled;
}
bool Canvas2D::handleEvent(const InputEvent& event) {
    if (event.type == InputEventType::FocusLost) {
        const bool captured = !pointerCaptures_.empty() || focused_ != 0;
        const auto cancelledPointers = pointerCaptures_;
        pointerCaptures_.clear();
        for (const PointerCapture& capture : cancelledPointers) {
            dispatch({CanvasEventType::PointerCancel, capture.widget, 0, {},
                capture.id});
        }
        if (focused_ != 0) dispatch({CanvasEventType::FocusLost, focused_});
        hovered_ = focused_ = 0;
        return captured;
    }
    if (event.type == InputEventType::KeyDown) {
        if (event.key == KeyCode::Tab) {
            std::vector<CanvasWidgetId> focusable;
            for (const Widget& widget : widgets_) {
                if (widget.focusable && effectivelyEnabled(widget)) focusable.push_back(widget.id);
            }
            if (focusable.empty()) return false;
            const auto current = std::find(focusable.begin(), focusable.end(), focused_);
            const CanvasWidgetId next = current == focusable.end() || std::next(current) == focusable.end()
                ? focusable.front() : *std::next(current);
            if (focused_ != 0) dispatch({CanvasEventType::FocusLost, focused_});
            focused_ = next;
            dispatch({CanvasEventType::FocusGained, focused_});
            return true;
        }
        if (focused_ != 0 && (event.key == KeyCode::Space)) {
            const CanvasWidgetId target = focused_;
            if (dispatch({CanvasEventType::KeyDown, target, 0, {}, 0, event.key})) {
                return true; // A handler can consume Space and suppress default activation.
            }
            Widget* widget = findWidget(target);
            if (widget != nullptr && effectivelyEnabled(*widget) && widget->onClick) {
                auto callback = widget->onClick;
                callback();
            }
            return true;
        }
        if (focused_ != 0) return dispatch({CanvasEventType::KeyDown, focused_, 0, {}, 0, event.key});
        return false;
    }

    const bool mouseMotion = event.type == InputEventType::MouseMotion;
    const bool touchMotion = event.type == InputEventType::TouchMotion;
    if (mouseMotion) {
        const CanvasWidgetId target = hitTest(eventPosition(event));
        if (target != hovered_) {
            if (hovered_ != 0) dispatch({CanvasEventType::PointerLeave, hovered_, 0, eventPosition(event)});
            hovered_ = target;
            if (hovered_ != 0) dispatch({CanvasEventType::PointerEnter, hovered_, 0, eventPosition(event)});
        }
        const auto mouseCapture = std::find_if(pointerCaptures_.begin(), pointerCaptures_.end(),
            [](const PointerCapture& capture) { return capture.kind == PointerKind::Mouse; });
        const bool mouseCaptured = mouseCapture != pointerCaptures_.end();
        const CanvasWidgetId moveTarget = mouseCaptured ? mouseCapture->widget : target;
        if (moveTarget != 0) {
            dispatch({CanvasEventType::PointerMove, moveTarget, 0,
                eventPosition(event), 0});
        }
        return target != 0 || mouseCaptured;
    }
    if (touchMotion) {
        const auto touchCapture = std::find_if(pointerCaptures_.begin(), pointerCaptures_.end(),
            [&event](const PointerCapture& capture) {
                return capture.kind == PointerKind::Touch && capture.id == event.fingerId;
            });
        if (touchCapture == pointerCaptures_.end()) return false;
        dispatch({CanvasEventType::PointerMove, touchCapture->widget, 0,
            eventPosition(event), event.fingerId});
        return true;
    }

    const bool mouseDown = event.type == InputEventType::MouseButtonDown && event.leftMouseButton;
    const bool touchDown = event.type == InputEventType::TouchDown;
    if (mouseDown || touchDown) {
        const PointerKind kind = touchDown ? PointerKind::Touch : PointerKind::Mouse;
        const std::int64_t pointerId = touchDown ? event.fingerId : 0;
        const bool alreadyCaptured = std::any_of(pointerCaptures_.begin(), pointerCaptures_.end(),
            [kind, pointerId](const PointerCapture& capture) {
                return capture.kind == kind && capture.id == pointerId;
            });
        if (alreadyCaptured) return false;
        const CanvasWidgetId target = hitTest(eventPosition(event));
        if (target == 0) return false;
        pointerCaptures_.push_back({kind, pointerId, target});
        if (mouseDown) hovered_ = target;
        const Widget* targetWidget = findWidget(target);
        if (targetWidget != nullptr && targetWidget->focusable && focused_ != target) {
            if (focused_ != 0) dispatch({CanvasEventType::FocusLost, focused_});
            focused_ = target;
            dispatch({CanvasEventType::FocusGained, focused_});
        }
        dispatch({CanvasEventType::PointerDown, target, 0, eventPosition(event), pointerId});
        return true;
    }

    const bool mouseUp = event.type == InputEventType::MouseButtonUp && event.leftMouseButton;
    const bool touchUp = event.type == InputEventType::TouchUp;
    if (!mouseUp && !touchUp) return false;
    const PointerKind kind = touchUp ? PointerKind::Touch : PointerKind::Mouse;
    const std::int64_t pointerId = touchUp ? event.fingerId : 0;
    const auto capture = std::find_if(pointerCaptures_.begin(), pointerCaptures_.end(),
        [kind, pointerId](const PointerCapture& item) {
            return item.kind == kind && item.id == pointerId;
        });
    if (capture == pointerCaptures_.end()) return false;
    const CanvasWidgetId captured = capture->widget;
    pointerCaptures_.erase(capture);
    const CanvasWidgetId target = hitTest(eventPosition(event));
    const CanvasWidgetId activated = captured == target ? captured : 0;
    if (mouseUp) hovered_ = target;
    dispatch({CanvasEventType::PointerUp, captured, 0, eventPosition(event), pointerId});
    if (activated != 0) {
        dispatch({CanvasEventType::Click, activated, 0, eventPosition(event), pointerId});
        Widget* widget = findWidget(activated);
        if (widget != nullptr && effectivelyEnabled(*widget) && widget->onClick) {
            auto callback = widget->onClick;
            callback();
        }
    }
    return true;
}
bool Canvas2D::isPressed(CanvasWidgetId id) const noexcept {
    return std::any_of(pointerCaptures_.begin(), pointerCaptures_.end(),
        [id](const PointerCapture& capture) { return capture.widget == id; });
}
void Canvas2D::drawRect(renderer::Renderer3D& renderer, Rect2D rect,
    renderer::Color color) const noexcept {
    if (quadMesh_ == 0 || rect.width <= 0.0f || rect.height <= 0.0f) return;
    Transform3D transform;
    transform.position = {rect.x + rect.width * 0.5f, rect.y + rect.height * 0.5f, 0.0f};
    transform.scale = {rect.width, rect.height, 1.0f};
    renderer.drawMeshOverlay(quadMesh_, transform, flatMaterial(color));
}
void Canvas2D::render(renderer::Renderer3D& renderer,
    const renderer::Camera3D& sceneCamera, float width, float height) const noexcept {
    if (quadMesh_ == 0 || width <= 0.0f || height <= 0.0f) return;
    renderer::Camera3D camera;
    camera.position = {width * 0.5f, height * 0.5f, -100.0f};
    camera.target = {width * 0.5f, height * 0.5f, 0.0f};
    camera.up = {0.0f, -1.0f, 0.0f};
    camera.aspectRatio = width / height;
    camera.nearPlane = 0.1f;
    camera.farPlane = 500.0f;
    camera.orthographicProjection = true;
    camera.orthographicHeight = height;
    renderer.setCamera(camera);
    const auto drawWidget = [this, &renderer](auto&& self, const Widget& widget) -> void {
        if (!effectivelyEnabled(widget)) return;
        const Rect2D bounds = resolvedBounds(widget);
        if (widget.type == CanvasWidgetType::Image || widget.type == CanvasWidgetType::Text) {
            const Rect2D imageBounds = widget.type == CanvasWidgetType::Text
                ? Rect2D{bounds.x, bounds.y, widget.textWidth, widget.textHeight}
                : bounds;
            Transform3D transform;
            transform.position = {imageBounds.x + imageBounds.width * 0.5f,
                imageBounds.y + imageBounds.height * 0.5f, 0.0f};
            transform.scale = {imageBounds.width, imageBounds.height, 1.0f};
            renderer.drawTexturedMeshOverlay(quadMesh_, transform, widget.texture,
                {static_cast<float>(widget.color.r) / 255.0f,
                 static_cast<float>(widget.color.g) / 255.0f,
                 static_cast<float>(widget.color.b) / 255.0f},
                static_cast<float>(widget.color.a) / 255.0f);
        } else {
            renderer::Color color = widget.color;
            if (widget.type == CanvasWidgetType::Button) {
                color = widget.buttonStyle.normal;
                if (isPressed(widget.id)) color = widget.buttonStyle.pressed;
                else if (hovered_ == widget.id) color = widget.buttonStyle.hover;
            }
            drawRect(renderer, bounds, color);
            const float border = std::min(widget.borderWidth,
                std::min(bounds.width, bounds.height) * 0.5f);
            if (border > 0.0f && widget.border.a != 0) {
                drawRect(renderer, {bounds.x, bounds.y, bounds.width, border}, widget.border);
                drawRect(renderer, {bounds.x, bounds.y + bounds.height - border,
                    bounds.width, border}, widget.border);
                drawRect(renderer, {bounds.x, bounds.y + border, border,
                    std::max(0.0f, bounds.height - 2.0f * border)}, widget.border);
                drawRect(renderer, {bounds.x + bounds.width - border, bounds.y + border,
                    border, std::max(0.0f, bounds.height - 2.0f * border)}, widget.border);
            }
        }
        // Render descendants after their parent so the parent background stays behind.
        for (const Widget& child : widgets_) {
            if (child.parent == widget.id) self(self, child);
        }
    };
    for (const Widget& widget : widgets_) {
        if (widget.parent == 0) drawWidget(drawWidget, widget);
    }
    renderer.setCamera(sceneCamera);
}
} // namespace yw::ui
