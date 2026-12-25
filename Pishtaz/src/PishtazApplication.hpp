#pragma once

#include "YourWorld/Core/Application.hpp"
#include "YourWorld/UI/Canvas2D.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <string>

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

    struct WorldModelInstance final {
        yw::renderer::ModelHandle model = 0;
        yw::Transform3D transform{};
    };

    void updateTouchControls() noexcept;
    void updateCanvasUiLayout(int viewportWidth, int viewportHeight) noexcept;
    void updateVehiclePhysics(float deltaTime) noexcept;
    void updateCamera(int viewportWidth, int viewportHeight, float deltaTime) noexcept;
    void drawTouchControls(yw::renderer::Renderer3D& renderer) const noexcept;
    void drawTouchButton(
        yw::renderer::Renderer3D& renderer,
        float centerX, float centerY,
        float radiusX, float radiusY,
        yw::renderer::TextureHandle iconTexture,
        bool pedalControl, bool handbrakeControl, bool pressed) const noexcept;
    void resetCar() noexcept;
    [[nodiscard]] bool createPhysicsScene(std::string& error);

    yw::renderer::Camera3D camera_{};
    yw::ui::Canvas2D canvas_{};
    std::array<yw::ui::CanvasWidgetId, 5> touchControlBackgroundWidgets_{};
    std::array<yw::ui::CanvasWidgetId, 5> touchControlIconWidgets_{};
    std::array<yw::ui::CanvasWidgetId, 5> touchControlHitWidgets_{};
    yw::ui::CanvasWidgetId speedPanelWidget_ = 0;
    yw::ui::CanvasWidgetId speedTextWidget_ = 0;
    int canvasViewportWidth_ = 0;
    int canvasViewportHeight_ = 0;
    yw::renderer::MeshHandle cubeMesh_ = 0;
    yw::renderer::MeshHandle planeMesh_ = 0;
    yw::renderer::MeshHandle roadSurfaceMesh_ = 0;
    yw::renderer::MeshHandle groundSurfaceMesh_ = 0;
    yw::renderer::MeshHandle hudPanelMesh_ = 0;
    yw::renderer::MeshHandle wheelMesh_ = 0;
    yw::renderer::MeshHandle suspensionSpringMesh_ = 0;
    yw::renderer::TextureHandle touchButtonNormalTexture_ = 0;
    yw::renderer::TextureHandle touchButtonPressedTexture_ = 0;
    yw::renderer::TextureHandle touchPedalNormalTexture_ = 0;
    yw::renderer::TextureHandle touchPedalPressedTexture_ = 0;
    yw::renderer::TextureHandle touchSteerLeftTexture_ = 0;
    yw::renderer::TextureHandle touchSteerRightTexture_ = 0;
    yw::renderer::TextureHandle touchBrakeTexture_ = 0;
    yw::renderer::TextureHandle touchGasTexture_ = 0;
    yw::renderer::PbrTextureSet3D roadTextures_{};
    yw::renderer::PbrTextureSet3D groundTextures_{};

    yw::renderer::ModelHandle vehicleModel_ = 0;
    std::vector<yw::renderer::ModelHandle> parkedVehicleModels_;
    yw::renderer::ModelHandle treeModel_ = 0;
    yw::renderer::ModelHandle lightPostModel_ = 0;
    yw::renderer::ModelHandle billboardModel_ = 0;
    yw::renderer::ModelHandle grandStandModel_ = 0;
    yw::renderer::ModelHandle garageModel_ = 0;
    yw::renderer::ModelHandle bannerTowerGreenModel_ = 0;
    yw::renderer::ModelHandle bannerTowerRedModel_ = 0;
    yw::renderer::ModelHandle barrierWallModel_ = 0;
    yw::renderer::ModelHandle fenceModel_ = 0;
    yw::renderer::ModelHandle grandStandAwningModel_ = 0;
    yw::renderer::ModelHandle grandStandCoveredModel_ = 0;
    yw::renderer::ModelHandle pitsOfficeRoofModel_ = 0;
    yw::renderer::ModelHandle tentLongModel_ = 0;
    yw::renderer::ModelHandle tentModel_ = 0;
    yw::renderer::ModelHandle treePineModel_ = 0;
    yw::renderer::ModelHandle treeSmallModel_ = 0;
    std::vector<WorldModelInstance> worldModelInstances_;

    yw::World3D physicsWorld_{};
    yw::PhysicsWorld3D physics_{};
    yw::ObjectId3D carBodyId_ = 0;


    yw::Vec3 carPosition_{0.0f, 0.74f, 0.0f};
    yw::Vec3 carRotation_{};
    float carYaw_ = 0.0f;
    float speedMetersPerSecond_ = 0.0f;
    float steering_ = 0.0f;
    float throttle_ = 0.0f;
    float brake_ = 0.0f;
    float physicsAccumulator_ = 0.0f;
    bool handbrake_ = false;
    bool leftTouchPressed_ = false;
    bool rightTouchPressed_ = false;
    bool gasTouchPressed_ = false;
    bool brakeTouchPressed_ = false;
    bool handbrakeTouchPressed_ = false;
    bool handbrakeKeyPressed_ = false;
    bool cameraInitialized_ = false;
    float skyTime_ = 0.0f;
    float titleAccumulator_ = 0.0f;
    std::unordered_map<std::int64_t, TouchState> activeTouches_;
};

} // namespace pishtaz
