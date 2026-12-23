#pragma once

#include <cstdint>

namespace yw::renderer {

class Renderer final {
public:
    Renderer() = default;
    ~Renderer();

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    [[nodiscard]] bool create(void* nativeWindow);
    void clear(std::uint8_t red, std::uint8_t green, std::uint8_t blue, std::uint8_t alpha = 255);
    void present();
    void destroy() noexcept;

private:
    class Impl;
    Impl* impl_ = nullptr;
};

} // namespace yw::renderer
