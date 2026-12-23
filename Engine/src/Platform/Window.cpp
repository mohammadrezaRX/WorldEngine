#include "Platform/Window.hpp"

#include <SDL3/SDL.h>

#include <iostream>
#include <fstream>

namespace yw::platform {

class Window::Impl final {
public:
    SDL_Window* handle = nullptr;
    bool ownsSdlVideo = false;
};

Window::~Window() {
    destroy();
}

bool Window::create(
    const std::string& title, int width, int height, bool useVulkanGPU) {
    if (impl_ != nullptr && impl_->handle != nullptr) return true;
    if (width <= 0 || height <= 0) {
        std::cerr << "[Platform] Invalid window dimensions.\n";
        return false;
    }
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::cerr << "[Platform] SDL_Init failed: " << SDL_GetError() << '\n';
        return false;
    }
    if (impl_ == nullptr) impl_ = new Impl{};
    impl_->ownsSdlVideo = true;

    SDL_WindowFlags flags = static_cast<SDL_WindowFlags>(
        useVulkanGPU ? SDL_WINDOW_VULKAN : 0);
#if defined(__ANDROID__)
    // Android must use the physical display surface, not a desktop-sized
    // resizable window. This keeps the swapchain at the device's real density.
    flags = static_cast<SDL_WindowFlags>(
        flags | SDL_WINDOW_FULLSCREEN | SDL_WINDOW_HIGH_PIXEL_DENSITY);
#else
    flags = static_cast<SDL_WindowFlags>(flags | SDL_WINDOW_RESIZABLE);
#endif
    impl_->handle = SDL_CreateWindow(title.c_str(), width, height, flags);
    if (impl_->handle == nullptr) {
        std::cerr << "[Platform] SDL_CreateWindow failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    std::cout << "[Platform] Window created: " << title << " (" << width << 'x' << height
              << "), GPU surface=" << (useVulkanGPU ? "Vulkan" : "SDL Renderer") << '\n';
    return true;
}

bool Window::pollEvent(WindowEvent& event) {
    event = {};
    if (impl_ == nullptr || impl_->handle == nullptr) return false;

    SDL_Event nativeEvent{};
    if (!SDL_PollEvent(&nativeEvent)) return false;

    switch (nativeEvent.type) {
    case SDL_EVENT_QUIT:
    case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
        event.type = EventType::Quit;
        break;

    case SDL_EVENT_WINDOW_FOCUS_LOST:
        event.type = EventType::FocusLost;
        break;

    case SDL_EVENT_KEY_DOWN:
    case SDL_EVENT_KEY_UP:
        event.type = nativeEvent.type == SDL_EVENT_KEY_DOWN
            ? EventType::KeyDown : EventType::KeyUp;
        event.repeat = nativeEvent.key.repeat;
        switch (nativeEvent.key.key) {
        case SDLK_SPACE: event.key = KeyCode::Space; break;
        case SDLK_R: event.key = KeyCode::R; break;
        case SDLK_G: event.key = KeyCode::G; break;
        case SDLK_B: event.key = KeyCode::B; break;
        case SDLK_W: event.key = KeyCode::W; break;
        case SDLK_A: event.key = KeyCode::A; break;
        case SDLK_S: event.key = KeyCode::S; break;
        case SDLK_D: event.key = KeyCode::D; break;
        case SDLK_Q: event.key = KeyCode::Q; break;
        case SDLK_E: event.key = KeyCode::E; break;
        case SDLK_C: event.key = KeyCode::C; break;
        case SDLK_LSHIFT:
        case SDLK_RSHIFT: event.key = KeyCode::Shift; break;
        case SDLK_LCTRL:
        case SDLK_RCTRL: event.key = KeyCode::Control; break;
        case SDLK_ESCAPE: event.key = KeyCode::Escape; break;
        case SDLK_1: event.key = KeyCode::One; break;
        case SDLK_2: event.key = KeyCode::Two; break;
        case SDLK_3: event.key = KeyCode::Three; break;
        case SDLK_4: event.key = KeyCode::Four; break;
        case SDLK_5: event.key = KeyCode::Five; break;
        case SDLK_6: event.key = KeyCode::Six; break;
        case SDLK_TAB: event.key = KeyCode::Tab; break;
        case SDLK_DELETE:
        case SDLK_BACKSPACE: event.key = KeyCode::Delete; break;
        case SDLK_F1: event.key = KeyCode::F1; break;
        case SDLK_N: event.key = KeyCode::N; break;
        case SDLK_MINUS: event.key = KeyCode::Minus; break;
        case SDLK_EQUALS: event.key = KeyCode::Equals; break;
        case SDLK_LEFTBRACKET: event.key = KeyCode::LeftBracket; break;
        case SDLK_RIGHTBRACKET: event.key = KeyCode::RightBracket; break;
        case SDLK_COMMA: event.key = KeyCode::Comma; break;
        case SDLK_PERIOD: event.key = KeyCode::Period; break;
        default: event.key = KeyCode::Unknown; break;
        }
        break;

    case SDL_EVENT_MOUSE_BUTTON_DOWN:
    case SDL_EVENT_MOUSE_BUTTON_UP:
        event.type = nativeEvent.type == SDL_EVENT_MOUSE_BUTTON_DOWN
            ? EventType::MouseButtonDown : EventType::MouseButtonUp;
        event.mouseX = nativeEvent.button.x;
        event.mouseY = nativeEvent.button.y;
        event.leftMouseButton = nativeEvent.button.button == SDL_BUTTON_LEFT;
        event.rightMouseButton = nativeEvent.button.button == SDL_BUTTON_RIGHT;
        event.middleMouseButton = nativeEvent.button.button == SDL_BUTTON_MIDDLE;
        break;

    case SDL_EVENT_MOUSE_MOTION:
        event.type = EventType::MouseMotion;
        event.mouseX = nativeEvent.motion.x;
        event.mouseY = nativeEvent.motion.y;
        event.mouseDeltaX = nativeEvent.motion.xrel;
        event.mouseDeltaY = nativeEvent.motion.yrel;
        event.leftMouseButton = (nativeEvent.motion.state & SDL_BUTTON_LMASK) != 0;
        event.rightMouseButton = (nativeEvent.motion.state & SDL_BUTTON_RMASK) != 0;
        event.middleMouseButton = (nativeEvent.motion.state & SDL_BUTTON_MMASK) != 0;
        break;

    case SDL_EVENT_MOUSE_WHEEL:
        event.type = EventType::MouseWheel;
        event.wheelY = nativeEvent.wheel.y;
        break;

    case SDL_EVENT_FINGER_DOWN:
    case SDL_EVENT_FINGER_MOTION:
    case SDL_EVENT_FINGER_UP: {
        if (nativeEvent.type == SDL_EVENT_FINGER_DOWN) {
            event.type = EventType::TouchDown;
        } else if (nativeEvent.type == SDL_EVENT_FINGER_MOTION) {
            event.type = EventType::TouchMotion;
        } else {
            event.type = EventType::TouchUp;
        }
        // SDL reports touch positions normalized to the window dimensions.
        event.touchX = nativeEvent.tfinger.x;
        event.touchY = nativeEvent.tfinger.y;
        event.touchPressure = nativeEvent.tfinger.pressure;
        event.touchId = static_cast<std::int64_t>(nativeEvent.tfinger.touchID);
        event.fingerId = static_cast<std::int64_t>(nativeEvent.tfinger.fingerID);
        break;
    }

    default:
        event.type = EventType::None;
        break;
    }

    return true;
}

void* Window::nativeHandle() const noexcept {
    return (impl_ != nullptr) ? impl_->handle : nullptr;
}

void Window::getSize(int& width, int& height) const noexcept {
    width = 0;
    height = 0;
    if (impl_ != nullptr && impl_->handle != nullptr) {
        SDL_GetWindowSize(impl_->handle, &width, &height);
    }
}

void Window::setTitle(const std::string& title) noexcept {
    if (impl_ != nullptr && impl_->handle != nullptr) {
        (void)SDL_SetWindowTitle(impl_->handle, title.c_str());
    }
}

void Window::setRelativeMouseMode(bool enabled) noexcept {
#if defined(__ANDROID__)
    // Android provides direct touch coordinates; relative mouse capture is not
    // part of the touchscreen interaction model.
    (void)enabled;
#else
    if (impl_ != nullptr && impl_->handle != nullptr) {
        (void)SDL_SetWindowRelativeMouseMode(impl_->handle, enabled);
    }
#endif
}

void Window::destroy() noexcept {
    if (impl_ == nullptr) return;
    if (impl_->handle != nullptr) {
        SDL_DestroyWindow(impl_->handle);
        impl_->handle = nullptr;
    }
    if (impl_->ownsSdlVideo) {
        SDL_Quit();
        impl_->ownsSdlVideo = false;
    }
    delete impl_;
    impl_ = nullptr;
}

} // namespace yw::platform
