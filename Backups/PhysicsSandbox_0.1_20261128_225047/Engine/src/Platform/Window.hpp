#pragma once

#include <string>

namespace yw::platform {

class Window final {
public:
    Window() = default;
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool create(const std::string& title, int width, int height);
    [[nodiscard]] bool processEvents();
    [[nodiscard]] void* nativeHandle() const noexcept;
    void destroy() noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::platform
