#pragma once

#include "YourWorld/Renderer/Renderer3D.hpp"

namespace yw {

// Optional game hook interface. The engine owns the window and GPU context.
class Application {
public:
    virtual ~Application() = default;

    virtual void onStart() {}
    virtual void onUpdate(float deltaTime) { (void)deltaTime; }
    virtual void onRender(renderer::Renderer3D& renderer) = 0;
    virtual void onShutdown() {}
};

} // namespace yw
