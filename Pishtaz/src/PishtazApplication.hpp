#pragma once

#include "YourWorld/Core/Application.hpp"

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace pishtaz {

class PishtazApplication final : public yw::Application {
public:
    PishtazApplication() = default;
    ~PishtazApplication() override;

    PishtazApplication(const PishtazApplication&) = delete;
    PishtazApplication& operator=(const PishtazApplication&) = delete;

    [[nodiscard]] bool onStart(yw::ApplicationContext& context) override;
    void onEvent(const yw::InputEvent& event, yw::ApplicationContext& context) override;
    void onUpdate(float deltaTime, yw::ApplicationContext& context) override;
    [[nodiscard]] yw::renderer::Camera3D getCamera() const override;
    void onRender(yw::ApplicationContext& context) override;
    void onShutdown(yw::ApplicationContext& context) override;

private:
    struct TouchState final {
        float x = 0.0f;
        float y = 0.0f;
    };

    void updateTouchControls() noexcept;

    struct Part final {
        yw::Vec3 offset{};
        yw::Vec3 scale{1.0f, 1.0f, 1.0f};
        yw::renderer::Material3D material{};
    };

    void updateCamera() noexcept;
    void drawPart(
        yw::renderer::Renderer3D& renderer,
        const Part& part,
        const yw::Vec3& position,
        float yaw) const noexcept;
    void resetCar() noexcept;

    yw::renderer::Camera3D camera_{};
    yw::renderer::MeshHandle cubeMesh_ = 0;
    yw::renderer::MeshHandle planeMesh_ = 0;
    yw::renderer::MeshHandle sphereMesh_ = 0;

    std::vector<Part> carParts_;
    std::vector<yw::Transform3D> roadMarkings_;
    std::vector<yw::Transform3D> barriers_;

    yw::Vec3 carPosition_{0.0f, 0.0f, 0.0f};
    float carYaw_ = 0.0f;
    float speedMetersPerSecond_ = 0.0f;
    float steering_ = 0.0f;
    float throttle_ = 0.0f;
    bool handbrake_ = false;
    float skyTime_ = 0.0f;
    float titleAccumulator_ = 0.0f;
    bool ready_ = false;
    std::unordered_map<std::int64_t, TouchState> activeTouches_;
};

} // namespace pishtaz
