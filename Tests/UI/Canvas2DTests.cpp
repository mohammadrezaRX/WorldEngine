#include "YourWorld/UI/Canvas2D.hpp"
#include <iostream>

int main() {
    yw::ui::Canvas2D canvas;
    canvas.setViewport(400.0f,200.0f);
    int clicks=0;
    const auto id=canvas.addButton({10.0f,10.0f,100.0f,60.0f},
        yw::ui::CanvasButtonStyle{},[&clicks]{++clicks;});
    yw::InputEvent down{};
    down.type=yw::InputEventType::MouseButtonDown;
    down.leftMouseButton=true; down.mouseX=25.0f; down.mouseY=30.0f;
    if(!canvas.handleEvent(down)) return 1;
    auto up=down; up.type=yw::InputEventType::MouseButtonUp;
    if(!canvas.handleEvent(up) || clicks!=1) return 2;
    yw::InputEvent touchDown{};
    touchDown.type=yw::InputEventType::TouchDown;
    touchDown.touchX=0.05f; touchDown.touchY=0.10f;
    auto touchUp=touchDown; touchUp.type=yw::InputEventType::TouchUp;
    if(!canvas.handleEvent(touchDown) || !canvas.handleEvent(touchUp) || clicks!=2)
        return 3;
    if(!canvas.setEnabled(id,false) || canvas.handleEvent(down)) return 4;
    if(!canvas.remove(id) || canvas.remove(id) || canvas.size()!=0) return 5;
    std::cout<<"Canvas2D pointer/touch/lifecycle tests passed.\n";
    return 0;
}
