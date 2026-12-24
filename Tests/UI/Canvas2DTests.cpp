#include "YourWorld/UI/Canvas2D.hpp"

#include <iostream>

namespace {
int fail(const char* message) {
    std::cerr << message << '\n';
    return 1;
}
}

int main() {
    using namespace yw;
    using namespace yw::ui;

    Canvas2D canvas;
    canvas.setViewport(100.0f, 100.0f);
    int clicks = 0;
    CanvasButtonStyle style;
    const CanvasWidgetId button = canvas.addButton(
        {10.0f, 10.0f, 30.0f, 30.0f}, style, [&clicks] { ++clicks; });
    if (button == 0 || canvas.size() != 1) return fail("Canvas button creation failed.");

    InputEvent event{};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 20.0f;
    event.mouseY = 20.0f;
    if (!canvas.handleEvent(event)) return fail("Mouse press was not captured.");

    event.type = InputEventType::MouseButtonUp;
    if (!canvas.handleEvent(event) || clicks != 1)
        return fail("Mouse click activation failed.");

    event = {};
    event.type = InputEventType::TouchDown;
    event.touchX = 0.2f;
    event.touchY = 0.2f;
    event.touchId = 7;
    if (!canvas.handleEvent(event)) return fail("Touch press was not captured.");

    event.type = InputEventType::TouchUp;
    event.touchId = 8; // Another finger must not release the active pointer.
    if (canvas.handleEvent(event) || clicks != 1)
        return fail("A different touch pointer incorrectly activated a button.");

    event.touchId = 7;
    if (!canvas.handleEvent(event) || clicks != 2)
        return fail("Matching touch pointer did not activate the button.");

    event = {};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 20.0f;
    event.mouseY = 20.0f;
    if (!canvas.handleEvent(event)) return fail("Second mouse press was not captured.");
    if (!canvas.setEnabled(button, false))
        return fail("Disabling a widget failed.");
    event.type = InputEventType::MouseButtonUp;
    if (canvas.handleEvent(event) || clicks != 2)
        return fail("Disabled widget accepted a captured click.");

    if (!canvas.setEnabled(button, true))
        return fail("Re-enabling a widget failed.");
    event.type = InputEventType::MouseButtonDown;
    if (!canvas.handleEvent(event)) return fail("Mouse press before focus loss failed.");
    event.type = InputEventType::FocusLost;
    if (!canvas.handleEvent(event)) return fail("Focus loss did not cancel pointer capture.");
    event = {};
    event.type = InputEventType::MouseButtonUp;
    event.leftMouseButton = true;
    event.mouseX = 20.0f;
    event.mouseY = 20.0f;
    if (canvas.handleEvent(event) || clicks != 2)
        return fail("A release after focus loss incorrectly activated a button.");

    Canvas2D selfRemovingCanvas;
    CanvasWidgetId selfRemovingButton = 0;
    selfRemovingButton = selfRemovingCanvas.addButton(
        {0.0f, 0.0f, 20.0f, 20.0f}, style,
        [&] { (void)selfRemovingCanvas.remove(selfRemovingButton); });
    event = {};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 5.0f;
    event.mouseY = 5.0f;
    if (!selfRemovingCanvas.handleEvent(event))
        return fail("Self-removing button press failed.");
    event.type = InputEventType::MouseButtonUp;
    if (!selfRemovingCanvas.handleEvent(event) || selfRemovingCanvas.size() != 0)
        return fail("Callback mutation invalidated Canvas event routing.");

    if (!canvas.remove(button) || canvas.remove(button) || canvas.size() != 0)
        return fail("Canvas widget removal/lifecycle test failed.");

    std::cout << "Canvas2D pointer capture, focus loss, enable/disable, mutation and lifecycle tests passed.\n";
    return 0;
}