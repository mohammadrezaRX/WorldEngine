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
    event.touchId = 1;
    event.fingerId = 7;
    if (!canvas.handleEvent(event)) return fail("Touch press was not captured.");

    event.type = InputEventType::TouchUp;
    event.touchId = 1;
    event.fingerId = 8;
    if (canvas.handleEvent(event) || clicks != 1)
        return fail("A different touch pointer incorrectly activated a button.");

    event.touchId = 1;
    event.fingerId = 7;
    if (!canvas.handleEvent(event) || clicks != 2)
        return fail("Matching touch pointer did not activate the button.");

    // Pointer movement is routed to the captured widget even outside its bounds.
    Canvas2D dragCanvas;
    dragCanvas.setViewport(100.0f, 100.0f);
    int dragMoves = 0;
    int dragClicks = 0;
    const auto dragButton = dragCanvas.addButton(
        {0, 0, 20, 20}, style, [&] { ++dragClicks; });
    if (!dragCanvas.setEventHandler(dragButton, [&](const CanvasEvent& e) {
        if (e.type == CanvasEventType::PointerMove &&
            e.currentTarget == dragButton && e.position.x > 20.0f) ++dragMoves;
        return false;
    })) return fail("Drag event handler setup failed.");
    event = {};
    event.type = InputEventType::TouchDown;
    event.touchId = 1;
    event.fingerId = 303;
    event.touchX = 0.1f;
    event.touchY = 0.1f;
    if (!dragCanvas.handleEvent(event)) return fail("Drag touch down was not captured.");
    event.type = InputEventType::TouchMotion;
    event.touchX = 0.6f;
    if (!dragCanvas.handleEvent(event) || dragMoves != 1)
        return fail("Captured pointer movement was not routed outside widget bounds.");
    event.type = InputEventType::TouchUp;
    if (!dragCanvas.handleEvent(event) || dragClicks != 0)
        return fail("Releasing a drag outside its widget incorrectly clicked.");

    // Independent fingers can press and release different widgets simultaneously.
    Canvas2D multiTouchCanvas;
    multiTouchCanvas.setViewport(100.0f, 100.0f);
    int leftClicks = 0;
    int rightClicks = 0;
    const auto leftTouchButton = multiTouchCanvas.addButton(
        {0, 0, 20, 20}, style, [&] { ++leftClicks; });
    const auto rightTouchButton = multiTouchCanvas.addButton(
        {30, 0, 20, 20}, style, [&] { ++rightClicks; });
    event = {};
    event.type = InputEventType::TouchDown;
    event.touchId = 1;
    event.fingerId = 101;
    event.touchX = 0.1f;
    event.touchY = 0.1f;
    if (!multiTouchCanvas.handleEvent(event)) return fail("First concurrent touch was not captured.");
    event.touchId = 1;
    event.fingerId = 202;
    event.touchX = 0.4f;
    if (!multiTouchCanvas.handleEvent(event)) return fail("Second concurrent touch was not captured.");
    if (leftTouchButton == 0 || rightTouchButton == 0)
        return fail("Concurrent touch widgets were not created.");
    event.type = InputEventType::TouchUp;
    event.touchId = 1;
    event.fingerId = 101;
    event.touchX = 0.1f;
    if (!multiTouchCanvas.handleEvent(event) || leftClicks != 1 || rightClicks != 0)
        return fail("First concurrent touch released the wrong widget.");
    event.touchId = 1;
    event.fingerId = 202;
    event.touchX = 0.4f;
    if (!multiTouchCanvas.handleEvent(event) || rightClicks != 1)
        return fail("Second concurrent touch did not release its own widget.");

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

    // Horizontal layout uses child dimensions and preserves insertion order.
    Canvas2D layoutCanvas;
    const auto row = layoutCanvas.addContainer(
        {10.0f, 20.0f, 100.0f, 40.0f}, {20, 20, 20, 255},
        {CanvasLayoutDirection::Horizontal, 5.0f, 3.0f, true});
    const auto first = layoutCanvas.addButton({0.0f, 0.0f, 20.0f, 10.0f}, style, [] {});
    const auto second = layoutCanvas.addButton({0.0f, 0.0f, 30.0f, 10.0f}, style, [] {});
    if (!layoutCanvas.setParent(first, row) || !layoutCanvas.setParent(second, row))
        return fail("Container parenting failed.");
    const Rect2D firstBounds = layoutCanvas.getBounds(first);
    const Rect2D secondBounds = layoutCanvas.getBounds(second);
    if (firstBounds.x != 15.0f || firstBounds.y != 25.0f ||
        firstBounds.height != 30.0f || secondBounds.x != 38.0f)
        return fail("Horizontal layout produced incorrect child bounds.");

    // Cross-axis fill can provide a dimension omitted from the child's local size.
    Canvas2D fillCanvas;
    const auto fillColumn = fillCanvas.addContainer(
        {10, 10, 80, 60}, {0, 0, 0, 0},
        {CanvasLayoutDirection::Vertical, 5, 2, true});
    const auto fillChild = fillCanvas.addButton({0, 0, 0, 12}, style, [] {});
    if (!fillCanvas.setParent(fillChild, fillColumn))
        return fail("Cross-axis fill parent setup failed.");
    const Rect2D fillBounds = fillCanvas.getBounds(fillChild);
    if (fillBounds.width != 70.0f || fillBounds.height != 12.0f)
        return fail("Vertical container cross-axis fill failed.");

    // Nested containers reject cycles and removing a container removes descendants.
    const auto nested = layoutCanvas.addContainer({0, 0, 50, 30}, {0, 0, 0, 0});
    if (!layoutCanvas.setParent(nested, row) || layoutCanvas.setParent(row, nested))
        return fail("Container hierarchy accepted a cycle.");
    const auto nestedButton = layoutCanvas.addButton({0, 0, 10, 10}, style, [] {});
    if (!layoutCanvas.setParent(nestedButton, nested))
        return fail("Nested container parenting failed.");
    if (!layoutCanvas.remove(row) || layoutCanvas.size() != 0)
        return fail("Removing a container did not remove its descendants.");

    // Disabling a parent container cancels pointer capture and focus in its subtree.
    Canvas2D disabledTreeCanvas;
    const auto disabledRoot = disabledTreeCanvas.addContainer(
        {0, 0, 80, 80}, {0, 0, 0, 0});
    const auto disabledChild = disabledTreeCanvas.addButton(
        {5, 5, 20, 20}, style, [] {});
    if (!disabledTreeCanvas.setParent(disabledChild, disabledRoot))
        return fail("Disabled-subtree setup failed.");
    event = {};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 10;
    event.mouseY = 10;
    if (!disabledTreeCanvas.handleEvent(event) ||
        disabledTreeCanvas.focusedWidget() != disabledChild)
        return fail("Nested button did not capture input/focus.");
    if (!disabledTreeCanvas.setEnabled(disabledRoot, false) ||
        disabledTreeCanvas.focusedWidget() != 0)
        return fail("Disabling a container did not clear descendant focus.");
    event.type = InputEventType::MouseButtonUp;
    if (disabledTreeCanvas.handleEvent(event))
        return fail("Disabled container retained a descendant pointer capture.");
    if (!disabledTreeCanvas.setEnabled(disabledRoot, true))
        return fail("Re-enabling container failed.");

    // Event handlers bubble from the target to its parent, with currentTarget updated.
    Canvas2D eventCanvas;
    const auto eventContainer = eventCanvas.addContainer({0, 0, 80, 80}, {0, 0, 0, 0});
    const auto eventButton = eventCanvas.addButton({5, 5, 20, 20}, style, [] {});
    if (!eventCanvas.setParent(eventButton, eventContainer))
        return fail("Event routing hierarchy setup failed.");
    int childEvents = 0;
    int parentEvents = 0;
    if (!eventCanvas.setEventHandler(eventButton, [&](const CanvasEvent& e) {
        if (e.type == CanvasEventType::Click && e.currentTarget == eventButton) ++childEvents;
        return false;
    })) return fail("Child event handler setup failed.");
    if (!eventCanvas.setEventHandler(eventContainer, [&](const CanvasEvent& e) {
        if (e.type == CanvasEventType::Click && e.currentTarget == eventContainer) ++parentEvents;
        return false;
    })) return fail("Parent event handler setup failed.");
    event = {};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 10;
    event.mouseY = 10;
    if (!eventCanvas.handleEvent(event)) return fail("Nested button press was not captured.");
    event.type = InputEventType::MouseButtonUp;
    if (!eventCanvas.handleEvent(event) || childEvents != 1 || parentEvents != 1)
        return fail("Bubbling event routing failed.");

    // A child created before its parent must still render/hit-test above the parent.
    Canvas2D hierarchyCanvas;
    int hierarchyChildClicks = 0;
    int hierarchyParentClicks = 0;
    const auto earlyChild = hierarchyCanvas.addButton(
        {5, 5, 20, 20}, style, [&] { ++hierarchyChildClicks; });
    const auto lateParent = hierarchyCanvas.addContainer(
        {0, 0, 60, 60}, {10, 10, 10, 255});
    if (!hierarchyCanvas.setParent(earlyChild, lateParent))
        return fail("Late-parent hierarchy setup failed.");
    if (!hierarchyCanvas.setEventHandler(lateParent, [&](const CanvasEvent& e) {
        if (e.type == CanvasEventType::Click) ++hierarchyParentClicks;
        return false;
    })) return fail("Late-parent event handler setup failed.");
    event = {};
    event.type = InputEventType::MouseButtonDown;
    event.leftMouseButton = true;
    event.mouseX = 10;
    event.mouseY = 10;
    if (!hierarchyCanvas.handleEvent(event)) return fail("Late-parent child press failed.");
    event.type = InputEventType::MouseButtonUp;
    if (!hierarchyCanvas.handleEvent(event) ||
        hierarchyChildClicks != 1 || hierarchyParentClicks != 1)
        return fail("Child z-order or parent event bubbling failed.");

    // Tab focuses buttons in insertion order; Space activates the focused button.
    Canvas2D keyboardCanvas;
    int keyboardClicks = 0;
    const auto keyButton = keyboardCanvas.addButton(
        {0, 0, 20, 20}, style, [&] { ++keyboardClicks; });
    event = {};
    event.type = InputEventType::KeyDown;
    event.key = KeyCode::Tab;
    if (!keyboardCanvas.handleEvent(event) || keyboardCanvas.focusedWidget() != keyButton)
        return fail("Tab focus navigation failed.");
    event.key = KeyCode::Space;
    if (!keyboardCanvas.handleEvent(event) || keyboardClicks != 1)
        return fail("Keyboard button activation failed.");

    Canvas2D consumedKeyCanvas;
    int consumedKeyClicks = 0;
    const auto consumedKeyButton = consumedKeyCanvas.addButton(
        {0, 0, 30, 20}, style, [&] { ++consumedKeyClicks; });
    if (!consumedKeyCanvas.setEventHandler(consumedKeyButton,
        [](const CanvasEvent& e) { return e.type == CanvasEventType::KeyDown; }))
        return fail("Consumed-key handler setup failed.");
    if (!consumedKeyCanvas.setFocusable(consumedKeyButton, true))
        return fail("Consumed-key focus setup failed.");
    event = {};
    event.type = InputEventType::KeyDown;
    event.key = KeyCode::Tab;
    if (!consumedKeyCanvas.handleEvent(event))
        return fail("Consumed-key focus traversal failed.");
    event.key = KeyCode::Space;
    if (!consumedKeyCanvas.handleEvent(event) || consumedKeyClicks != 0)
        return fail("Consumed Space event still triggered default activation.");

    if (!canvas.remove(button) || canvas.remove(button) || canvas.size() != 0)
        return fail("Canvas widget removal/lifecycle test failed.");

    // Renderer resource APIs must remain safe and idempotent before device creation.
    renderer::Renderer3D resourceRenderer;
    const std::uint8_t rgbaPixel[4]{255, 255, 255, 255};
    if (resourceRenderer.isReady() ||
        resourceRenderer.createUiTextureFromRGBA(rgbaPixel, 1, 1, 4) != 0)
        return fail("Renderer accepted a GPU texture upload without a device.");
    resourceRenderer.destroyUiTexture(0);
    resourceRenderer.destroyWorldTexture(0);
    resourceRenderer.destroyMesh(0);
    resourceRenderer.destroyModel(0);
    resourceRenderer.destroy();
    resourceRenderer.destroy();
    if (resourceRenderer.isReady())
        return fail("Renderer destroy was not idempotent.");

    std::cout << "Canvas2D layout, nested routing, multi-pointer input, keyboard focus, resource lifecycle and tests passed.\n";
    return 0;
}
