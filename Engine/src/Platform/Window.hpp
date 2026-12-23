#pragma once

#include <cstdint>
#include <string>

namespace yw::platform {

enum class EventType {
    None, Quit, FocusLost, KeyDown, KeyUp, MouseButtonDown, MouseButtonUp, MouseMotion, MouseWheel,
    TouchDown, TouchMotion, TouchUp
};

enum class KeyCode {
    Unknown, Space, R, G, B, W, A, S, D, Q, E, C,
    Shift, Control, Escape,
    One, Two, Three, Four, Five, Six, Tab, Delete, F1, N,
    Minus, Equals, LeftBracket, RightBracket, Comma, Period
};

struct WindowEvent final {
    EventType type = EventType::None;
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
    std::int64_t touchId = 0;
    std::int64_t fingerId = 0;
};

class Window final {
public:
    Window() = default;
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool create(
        const std::string& title, int width, int height, bool useVulkanGPU = false);
    [[nodiscard]] bool pollEvent(WindowEvent& event);
    [[nodiscard]] void* nativeHandle() const noexcept;
    void getSize(int& width, int& height) const noexcept;
    void setTitle(const std::string& title) noexcept;
    void setRelativeMouseMode(bool enabled) noexcept;
    void destroy() noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::platform
