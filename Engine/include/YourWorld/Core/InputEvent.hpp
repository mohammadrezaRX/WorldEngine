#pragma once
#include <cstdint>

namespace yw {
enum class InputEventType : std::uint8_t {
    None, Quit, FocusLost, KeyDown, KeyUp,
    MouseButtonDown, MouseButtonUp, MouseMotion, MouseWheel,
    TouchDown, TouchMotion, TouchUp
};
enum class KeyCode : std::uint8_t {
    Unknown, Space, R, G, B, W, A, S, D, Q, E, C,
    Shift, Control, Escape,
    One, Two, Three, Four, Five, Six, Tab, Delete, F1, N,
    Minus, Equals, LeftBracket, RightBracket, Comma, Period
};
struct InputEvent final {
    InputEventType type = InputEventType::None;
    KeyCode key = KeyCode::Unknown;
    float mouseX = 0.0f;
    float mouseY = 0.0f;
    float mouseDeltaX = 0.0f;
    float mouseDeltaY = 0.0f;
    float wheelY = 0.0f;
    bool repeat = false;
    bool leftMouseButton = false;
    bool rightMouseButton = false;
    bool middleMouseButton = false;
    float touchX = 0.0f;
    float touchY = 0.0f;
    float touchPressure = 0.0f;
    // SDL touch device id; may be shared by multiple simultaneous fingers.
    std::int64_t touchId = 0;
    // Unique active contact id used for per-pointer capture and multi-touch routing.
    std::int64_t fingerId = 0;
};
} // namespace yw
