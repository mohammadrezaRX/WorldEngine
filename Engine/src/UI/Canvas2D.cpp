#include "YourWorld/UI/Canvas2D.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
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
    if (quadMesh_ != 0) return true;
    const auto quad = makeCanvasQuad();
    quadMesh_ = renderer.createMesh(quad);
    return quadMesh_ != 0;
}
void Canvas2D::destroy(renderer::Renderer3D& renderer) noexcept {
    if (quadMesh_ != 0) renderer.destroyMesh(quadMesh_);
    quadMesh_ = 0;
    clear();
}
CanvasWidgetId Canvas2D::allocateId() noexcept {
    for (std::size_t attempt=0; attempt<=widgets_.size(); ++attempt) {
        const CanvasWidgetId candidate=nextId_++;
        if(nextId_==0) nextId_=1;
        if(candidate==0) continue;
        const bool used=std::any_of(widgets_.begin(),widgets_.end(),
            [candidate](const Widget& w){return w.id==candidate;});
        if(!used) return candidate;
    }
    return 0;
}
CanvasWidgetId Canvas2D::addPanel(Rect2D bounds,renderer::Color fill,
    renderer::Color border,float borderWidth) {
    const auto id=allocateId(); if(id==0) return 0;
    Widget w; w.id=id; w.type=CanvasWidgetType::Panel; w.bounds=bounds;
    w.color=fill; w.border=border; w.borderWidth=std::max(0.0f,borderWidth);
    widgets_.push_back(std::move(w)); return id;
}
CanvasWidgetId Canvas2D::addButton(Rect2D bounds,const CanvasButtonStyle& style,
    std::function<void()> onClick) {
    const auto id=allocateId(); if(id==0) return 0;
    Widget w; w.id=id; w.type=CanvasWidgetType::Button; w.bounds=bounds;
    w.buttonStyle=style; w.color=style.normal; w.border=style.border;
    w.borderWidth=std::max(0.0f,style.borderWidth); w.onClick=std::move(onClick);
    widgets_.push_back(std::move(w)); return id;
}
CanvasWidgetId Canvas2D::addImage(Rect2D bounds,renderer::TextureHandle texture,
    renderer::Color tint) {
    const auto id=allocateId(); if(id==0) return 0;
    Widget w; w.id=id; w.type=CanvasWidgetType::Image; w.bounds=bounds;
    w.texture=texture; w.color=tint; widgets_.push_back(std::move(w)); return id;
}
bool Canvas2D::remove(CanvasWidgetId id) noexcept {
    const auto it = std::find_if(widgets_.begin(), widgets_.end(),
        [id](const Widget& w) { return w.id == id; });
    if (it == widgets_.end()) return false;
    if (hovered_ == id) hovered_ = 0;
    if (pressed_ == id) {
        pressed_ = 0;
        activePointer_ = PointerKind::None;
        activeTouchId_ = 0;
    }
    widgets_.erase(it);
    return true;
}
void Canvas2D::clear() noexcept {
    widgets_.clear();
    hovered_ = pressed_ = 0;
    activePointer_ = PointerKind::None;
    activeTouchId_ = 0;
}
bool Canvas2D::setEnabled(CanvasWidgetId id,bool enabled) noexcept {
    const auto it=std::find_if(widgets_.begin(),widgets_.end(),
        [id](const Widget& w){return w.id==id;});
    if(it==widgets_.end()) return false;
    it->enabled = enabled;
    if (!enabled && hovered_ == id) hovered_ = 0;
    if (!enabled && pressed_ == id) {
        pressed_ = 0;
        activePointer_ = PointerKind::None;
        activeTouchId_ = 0;
    }
    return true;
}
void Canvas2D::setViewport(float width,float height) noexcept {
    viewportWidth_=std::max(width,1.0f);
    viewportHeight_=std::max(height,1.0f);
}
Vec2 Canvas2D::eventPosition(const InputEvent& e) const noexcept {
    if(e.type==InputEventType::TouchDown || e.type==InputEventType::TouchMotion ||
       e.type==InputEventType::TouchUp)
        return {e.touchX*viewportWidth_,e.touchY*viewportHeight_};
    return {e.mouseX,e.mouseY};
}
CanvasWidgetId Canvas2D::hitTest(Vec2 point) const noexcept {
    for(auto it=widgets_.rbegin();it!=widgets_.rend();++it)
        if(it->enabled && it->type==CanvasWidgetType::Button && it->bounds.contains(point))
            return it->id;
    return 0;
}
bool Canvas2D::handleEvent(const InputEvent& e) {
    if (e.type == InputEventType::FocusLost) {
        const bool captured = activePointer_ != PointerKind::None;
        hovered_ = pressed_ = 0;
        activePointer_ = PointerKind::None;
        activeTouchId_ = 0;
        return captured;
    }

    const bool mouseMotion = e.type == InputEventType::MouseMotion;
    const bool touchMotion = e.type == InputEventType::TouchMotion;
    if (mouseMotion || touchMotion) {
        if (activePointer_ == PointerKind::Mouse && touchMotion) return false;
        if (activePointer_ == PointerKind::Touch &&
            (!touchMotion || e.touchId != activeTouchId_)) return false;
        const CanvasWidgetId target = hitTest(eventPosition(e));
        hovered_ = target;
        return target != 0 || pressed_ != 0;
    }

    const bool mouseDown =
        e.type == InputEventType::MouseButtonDown && e.leftMouseButton;
    const bool touchDown = e.type == InputEventType::TouchDown;
    if (mouseDown || touchDown) {
        // A second pointer must not steal an active button press.
        if (activePointer_ != PointerKind::None) return false;
        const CanvasWidgetId target = hitTest(eventPosition(e));
        hovered_ = target;
        if (target == 0) return false;
        pressed_ = target;
        activePointer_ = touchDown ? PointerKind::Touch : PointerKind::Mouse;
        activeTouchId_ = touchDown ? e.touchId : 0;
        return true;
    }

    const bool mouseUp =
        e.type == InputEventType::MouseButtonUp && e.leftMouseButton;
    const bool touchUp = e.type == InputEventType::TouchUp;
    if (!mouseUp && !touchUp) return false;

    const bool matchingMouse = mouseUp && activePointer_ == PointerKind::Mouse;
    const bool matchingTouch = touchUp && activePointer_ == PointerKind::Touch &&
                               e.touchId == activeTouchId_;
    if (!matchingMouse && !matchingTouch) return false;

    const CanvasWidgetId target = hitTest(eventPosition(e));
    const CanvasWidgetId activated =
        (pressed_ != 0 && pressed_ == target) ? pressed_ : 0;
    pressed_ = 0;
    activePointer_ = PointerKind::None;
    activeTouchId_ = 0;
    hovered_ = target;

    if (activated != 0) {
        const auto it = std::find_if(widgets_.begin(), widgets_.end(),
            [activated](const Widget& w) { return w.id == activated; });
        if (it != widgets_.end() && it->enabled && it->onClick) {
            auto callback = it->onClick; // The callback may mutate the widget list.
            callback();
        }
    }
    return true;
}
void Canvas2D::drawRect(renderer::Renderer3D& renderer,Rect2D rect,
    renderer::Color color) const noexcept {
    if(quadMesh_==0 || rect.width<=0.0f || rect.height<=0.0f) return;
    Transform3D transform;
    transform.position={rect.x+rect.width*0.5f,rect.y+rect.height*0.5f,0.0f};
    transform.scale={rect.width,rect.height,1.0f};
    renderer.drawMeshOverlay(quadMesh_,transform,flatMaterial(color));
}
void Canvas2D::render(renderer::Renderer3D& renderer,
    const renderer::Camera3D& sceneCamera,float width,float height) const noexcept {
    if(quadMesh_==0 || width<=0.0f || height<=0.0f) return;
    renderer::Camera3D camera;
    camera.position={width*0.5f,height*0.5f,-100.0f};
    camera.target={width*0.5f,height*0.5f,0.0f};
    camera.up={0.0f,-1.0f,0.0f}; camera.aspectRatio=width/height;
    camera.nearPlane=0.1f; camera.farPlane=500.0f;
    camera.orthographicProjection=true; camera.orthographicHeight=height;
    renderer.setCamera(camera);
    for(const Widget& w:widgets_) {
        if(!w.enabled) continue;
        if(w.type==CanvasWidgetType::Image) {
            Transform3D transform;
            transform.position={w.bounds.x+w.bounds.width*0.5f,
                w.bounds.y+w.bounds.height*0.5f,0.0f};
            transform.scale={w.bounds.width,w.bounds.height,1.0f};
            renderer.drawTexturedMeshOverlay(quadMesh_,transform,w.texture,
                {static_cast<float>(w.color.r)/255.0f,
                 static_cast<float>(w.color.g)/255.0f,
                 static_cast<float>(w.color.b)/255.0f},
                static_cast<float>(w.color.a)/255.0f);
            continue;
        }
        renderer::Color color=w.color;
        if(w.type==CanvasWidgetType::Button) {
            color=w.buttonStyle.normal;
            if(pressed_==w.id) color=w.buttonStyle.pressed;
            else if(hovered_==w.id) color=w.buttonStyle.hover;
        }
        drawRect(renderer,w.bounds,color);
        const float border=std::min(w.borderWidth,
            std::min(w.bounds.width,w.bounds.height)*0.5f);
        if(border>0.0f && w.border.a!=0) {
            drawRect(renderer,{w.bounds.x,w.bounds.y,w.bounds.width,border},w.border);
            drawRect(renderer,{w.bounds.x,w.bounds.y+w.bounds.height-border,
                w.bounds.width,border},w.border);
            drawRect(renderer,{w.bounds.x,w.bounds.y+border,border,
                std::max(0.0f,w.bounds.height-2.0f*border)},w.border);
            drawRect(renderer,{w.bounds.x+w.bounds.width-border,w.bounds.y+border,
                border,std::max(0.0f,w.bounds.height-2.0f*border)},w.border);
        }
    }
    renderer.setCamera(sceneCamera);
}
} // namespace yw::ui
