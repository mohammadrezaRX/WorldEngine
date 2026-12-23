#pragma once

#include "YourWorld/Core/Application.hpp"
#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/World/World3D.hpp"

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

    struct Part final {
        yw::Vec3 offset{};
        yw::Vec3 scale{1.0f, 1.0f, 1.0f};
        yw::renderer::Material3D material{};
        yw::Vec3 rotation{};
    };

    struct SceneProp final {
        yw::Transform3D transform{};
        yw::renderer::Material3D material{};
        bool sphere = false;
        bool texturedBuilding = false;
    };

    struct RuntimeModelPart final {
        yw::renderer::MeshHandle mesh = 0;
        yw::renderer::Material3D material{};
        yw::renderer::TextureHandle baseColorTexture = 0;
        yw::Vec3 wheelLocalCenter{};
        std::int32_t wheelIndex = -1;
        bool paintedBody = false;
    };

    struct WorldModelInstance final {
        yw::renderer::MeshHandle mesh = 0;
        yw::Transform3D transform{};
        yw::renderer::Material3D material{};
        yw::renderer::TextureHandle baseColorTexture = 0;
    };

    void updateTouchControls() noexcept;
    void updateVehiclePhysics(float deltaTime) noexcept;
    void updateCamera(int viewportWidth, int viewportHeight, float deltaTime) noexcept;
    void drawTouchControls(yw::renderer::Renderer3D& renderer) const noexcept;
    void drawTouchButton(
        yw::renderer::Renderer3D& renderer,
        float centerX, float centerY,
        float radiusX, float radiusY,
        float arrowRotation,
        const yw::Vec3& color,
        bool pressed) const noexcept;
    void drawPart(
        yw::renderer::Renderer3D& renderer,
        const Part& part,
        const yw::Vec3& position,
        const yw::Vec3& rotation) const noexcept;
    void resetCar() noexcept;
    [[nodiscard]] bool createPhysicsScene() noexcept;

    yw::renderer::Camera3D camera_{};
    yw::renderer::MeshHandle cubeMesh_ = 0;
    yw::renderer::MeshHandle planeMesh_ = 0;
    yw::renderer::MeshHandle roadSurfaceMesh_ = 0;
    yw::renderer::MeshHandle groundSurfaceMesh_ = 0;
    yw::renderer::MeshHandle sidewalkSurfaceMesh_ = 0;
    yw::renderer::MeshHandle hudPanelMesh_ = 0;
    yw::renderer::MeshHandle wheelMesh_ = 0;
    yw::renderer::MeshHandle suspensionSpringMesh_ = 0;
    yw::renderer::MeshHandle arrowMesh_ = 0;
    yw::renderer::MeshHandle sphereMesh_ = 0;
    yw::renderer::TextureHandle touchButtonNormalTexture_ = 0;
    yw::renderer::TextureHandle touchButtonPressedTexture_ = 0;
    yw::renderer::PbrTextureSet3D roadTextures_{};
    yw::renderer::PbrTextureSet3D groundTextures_{};
    yw::renderer::PbrTextureSet3D buildingTextures_{};
    yw::renderer::PbrTextureSet3D sidewalkTextures_{};
    yw::renderer::PbrTextureSet3D carPaintTextures_{};

    std::vector<RuntimeModelPart> vehicleModelParts_;
    std::vector<RuntimeModelPart> treeModelParts_;
    std::vector<RuntimeModelPart> lightPostModelParts_;
    std::vector<RuntimeModelPart> billboardModelParts_;
    std::vector<RuntimeModelPart> grandStandModelParts_;
    std::vector<RuntimeModelPart> garageModelParts_;
    std::vector<RuntimeModelPart> bannerTowerGreenModelParts_;
    std::vector<RuntimeModelPart> bannerTowerRedModelParts_;
    std::vector<RuntimeModelPart> barrierWallModelParts_;
    std::vector<RuntimeModelPart> fenceModelParts_;
    std::vector<RuntimeModelPart> grandStandAwningModelParts_;
    std::vector<RuntimeModelPart> grandStandCoveredModelParts_;
    std::vector<RuntimeModelPart> pitsOfficeRoofModelParts_;
    std::vector<RuntimeModelPart> tentLongModelParts_;
    std::vector<RuntimeModelPart> tentModelParts_;
    std::vector<RuntimeModelPart> treePineModelParts_;
    std::vector<RuntimeModelPart> treeSmallModelParts_;
    std::vector<RuntimeModelPart> roadCornerModelParts_;
    std::vector<WorldModelInstance> worldModelInstances_;
    std::vector<yw::renderer::TextureHandle> importedTextures_;
    std::vector<yw::renderer::TextureHandle> importedTextures_;

    yw::World3D physicsWorld_{};
    yw::PhysicsWorld3D physics_{};
    yw::ObjectId3D carBodyId_ = 0;

    std::vector<Part> carParts_;
    std::vector<yw::Transform3D> roadMarkings_;
    std::vector<yw::Transform3D> barriers_;
    std::vector<SceneProp> cityProps_;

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
    bool cameraInitialized_ = false;
    float skyTime_ = 0.0f;
    float titleAccumulator_ = 0.0f;
    std::unordered_map<std::int64_t, TouchState> activeTouches_;
};

} // namespace pishtaz
