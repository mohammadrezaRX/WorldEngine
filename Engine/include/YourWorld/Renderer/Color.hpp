#pragma once

#include <cstdint>

namespace yw::renderer {

struct Color final {
    std::uint8_t r = 255;
    std::uint8_t g = 255;
    std::uint8_t b = 255;
    std::uint8_t a = 255;
};

} // namespace yw::renderer