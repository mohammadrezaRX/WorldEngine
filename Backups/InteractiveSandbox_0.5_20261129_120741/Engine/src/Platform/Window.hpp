#pragma once

#include <string>

namespace yw::platform {

enum class EventType {
    None,
    Quit,
    KeyDown,
    MouseButtonDown
};

enum class KeyCode {
    Unknown,
    Space,
    R,
    G,
    One,
    Two
};

struct WindowEvent final {
    EventType type = EventType::None;
    KeyCode key = KeyCode::Unknown;
    float mouseX = 0.0f;
    float mouseY = 0.0f;
    bool repeat = false;
    bool leftMouseButton = false;
};

class Window final {
public:
    Window() = default;
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool create(const std::string& title, int width, int height);
    [[nodiscard]] bool pollEvent(WindowEvent& event);
    [[nodiscard]] void* nativeHandle() const noexcept;
    void destroy() noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::platform