#pragma once
#include "YourWorld/Core/Application.hpp"
#include <memory>

namespace yw {
class YourWorldApplication final : public Application {
public:
    YourWorldApplication();
    ~YourWorldApplication() override;
    YourWorldApplication(const YourWorldApplication&) = delete;
    YourWorldApplication& operator=(const YourWorldApplication&) = delete;
    [[nodiscard]] bool onStart(ApplicationContext& context) override;
    void onEvent(const InputEvent& event, ApplicationContext& context) override;
    void onUpdate(float deltaTime, ApplicationContext& context) override;
    [[nodiscard]] renderer::Camera3D getCamera() const override;
    void onRender(ApplicationContext& context) override;
    void onShutdown(ApplicationContext& context) override;
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace yw
