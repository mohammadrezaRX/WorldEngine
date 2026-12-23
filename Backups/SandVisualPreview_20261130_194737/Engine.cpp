#include "YourWorld/Core/Engine.hpp"

#include "Platform/Window.hpp"
#include "YourWorld/Physics/PhysicsWorld2D.hpp"
#include "YourWorld/Renderer/Renderer2D.hpp"
#include "YourWorld/Simulation/MaterialSimulation2D.hpp"
#include "YourWorld/World/World2D.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

namespace yw {
namespace {

using renderer::Color;
using Clock = std::chrono::steady_clock;

constexpr int windowWidth = 1280;
constexpr int windowHeight = 720;
constexpr float fixedTimeStep = 1.0f / 120.0f;
constexpr float panelLeft = 956.0f;
constexpr float panelTop = 14.0f;
constexpr float panelRight = 1266.0f;
constexpr float panelBottom = 292.0f;
constexpr int materialPixelScale = 1;

[[nodiscard]] Color brighter(Color color, int amount) noexcept {
    const auto add = [amount](std::uint8_t value) {
        return static_cast<std::uint8_t>(
            std::min(255, static_cast<int>(value) + amount));
    };
    return {add(color.r), add(color.g), add(color.b), color.a};
}

[[nodiscard]] bool pointInObject(const GameObject2D& object, Vec2 point) noexcept {
    if (!object.visible || object.collider.type == ColliderType2D::None) return false;

    const Vec2 delta = point - object.transform.position;
    const float sx = std::max(0.001f, std::abs(object.transform.scale.x));
    const float sy = std::max(0.001f, std::abs(object.transform.scale.y));

    if (object.collider.type == ColliderType2D::Circle) {
        const float scale = std::max(sx, sy);
        const float radius = object.collider.radius * scale;
        return delta.lengthSquared() <= radius * radius;
    }

    // Transform the pointer into the box's local, unrotated coordinate space.
    const float c = std::cos(object.transform.rotation);
    const float s = std::sin(object.transform.rotation);
    const Vec2 local{
        delta.x * c + delta.y * s,
        -delta.x * s + delta.y * c
    };
    const float halfWidth = object.collider.size.x * sx * 0.5f;
    const float halfHeight = object.collider.size.y * sy * 0.5f;
    return std::abs(local.x) <= halfWidth && std::abs(local.y) <= halfHeight;
}

[[nodiscard]] bool isInspectorArea(Vec2 point) noexcept {
    return point.x >= panelLeft && point.x <= panelRight &&
           point.y >= panelTop && point.y <= panelBottom;
}

} // namespace

class Engine::Impl final {
public:
    platform::Window window;
    renderer::Renderer2D renderer;
    World2D world;
    PhysicsWorld2D physics;
    simulation::MaterialSimulation2D materials;

    bool initialized = false;
    bool running = false;
    bool paused = false;
    bool gravityEnabled = true;
    bool spawnBoxes = false;
    bool debugColliders = false;
    bool dragging = false;
    bool singleStepRequested = false;
    bool materialMode = true;
    bool materialMouseLeft = false;
    bool materialMouseRight = false;
    bool windTool = false;
    simulation::Material2D selectedMaterial = simulation::Material2D::Sand;
    int brushRadius = 16;
    Vec2 materialPreviousPointer{};

    ObjectId selectedObjectId = 0;
    Vec2 dragOffset{};
    Vec2 pointerPosition{};
    unsigned int spawnedObjectCount = 0;

    void createSandboxScene() {
        // Clear native bodies before Object IDs are restarted.
        physics.reset();
        world.clear();
        selectedObjectId = 0;
        dragging = false;
        spawnedObjectCount = 0;

        // Static room geometry.
        (void)world.createBox("Ground", {640.0f, 700.0f}, {1280.0f, 40.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Left Wall", {8.0f, 360.0f}, {16.0f, 720.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Right Wall", {1272.0f, 360.0f}, {16.0f, 720.0f}, 0.0f,
            Color{75, 86, 103, 255}, true);
        (void)world.createBox("Platform A", {800.0f, 540.0f}, {260.0f, 18.0f}, 0.0f,
            Color{238, 166, 65, 255}, true);
        (void)world.createBox("Platform B", {430.0f, 455.0f}, {210.0f, 18.0f}, 0.0f,
            Color{238, 166, 65, 255}, true);
        (void)world.createBox("Platform C", {650.0f, 345.0f}, {180.0f, 18.0f}, 0.0f,
            Color{128, 111, 174, 255}, true);

        GameObject2D& ballA = world.createCircle("Ball A", {250.0f, 120.0f}, 25.0f, 1.0f,
            Color{69, 181, 245, 255});
        ballA.body.restitution = 0.62f;
        ballA.body.friction = 0.55f;

        GameObject2D& ballB = world.createCircle("Ball B", {330.0f, 80.0f}, 19.0f, 0.8f,
            Color{94, 211, 155, 255});
        ballB.body.restitution = 0.58f;

        GameObject2D& boxA = world.createBox("Crate A", {500.0f, 100.0f}, {58.0f, 58.0f}, 2.0f,
            Color{186, 133, 235, 255});
        boxA.body.restitution = 0.22f;
        boxA.transform.rotation = -0.08f;

        GameObject2D& boxB = world.createBox("Crate B", {590.0f, 65.0f}, {75.0f, 42.0f}, 1.5f,
            Color{235, 115, 105, 255});
        boxB.body.restitution = 0.28f;
        boxB.transform.rotation = 0.12f;

        physics.setGravity(gravityEnabled ? Vec2{0.0f, 980.0f} : Vec2{});
    }

    void createMaterialDemoScene() {
        materials.clear();
        // The floor is a boundary; sand and soil themselves remain fully dynamic particles.
        materials.paintCircle(260, 485, 76, simulation::Material2D::Sand);
        materials.paintCircle(820, 620, 86, simulation::Material2D::Water);
        materials.paintCircle(1045, 520, 64, simulation::Material2D::Soil);
        materials.paintCircle(570, 365, 18, simulation::Material2D::Fire);
    }

    [[nodiscard]] GameObject2D* selectedObject() noexcept {
        return selectedObjectId != 0 ? world.find(selectedObjectId) : nullptr;
    }

    [[nodiscard]] GameObject2D* objectAt(Vec2 point) noexcept {
        auto& objects = world.objects();
        for (auto it = objects.rbegin(); it != objects.rend(); ++it) {
            if (pointInObject(*it, point)) return &(*it);
        }
        return nullptr;
    }

    void spawnAt(Vec2 position) {
        // Keep newly created dynamic objects inside the simulation room and away from the HUD.
        position.x = std::clamp(position.x, 34.0f, 920.0f);
        position.y = std::clamp(position.y, 34.0f, 650.0f);

        ++spawnedObjectCount;
        const std::string name = "Object " + std::to_string(spawnedObjectCount);
        GameObject2D* created = nullptr;

        if (spawnBoxes) {
            created = &world.createBox(name, position, {46.0f, 46.0f}, 1.2f,
                Color{245, 190, 75, 255});
            created->body.restitution = 0.30f;
            created->body.friction = 0.68f;
        }
        else {
            created = &world.createCircle(name, position, 22.0f, 0.9f,
                Color{73, 190, 235, 255});
            created->body.restitution = 0.60f;
            created->body.friction = 0.50f;
        }

        selectedObjectId = created->id;
        dragging = true;
        dragOffset = {};
        (void)physics.setObjectKinematic(created->id, true);
        created->body.velocity = {};
        created->body.angularVelocity = 0.0f;
    }

    void endDrag() {
        if (!dragging) return;
        const ObjectId draggedId = selectedObjectId;
        if (draggedId != 0) {
            (void)physics.setObjectKinematic(draggedId, false);
        }
        if (GameObject2D* object = selectedObject()) {
            object->body.velocity = {};
            object->body.angularVelocity = 0.0f;
        }
        dragging = false;
    }

    void deleteSelected() {
        if (selectedObjectId == 0) return;
        (void)physics.removeObject(selectedObjectId);
        (void)world.destroy(selectedObjectId);
        std::cout << "[Sandbox] Deleted object " << selectedObjectId << '\n';
        selectedObjectId = 0;
        dragging = false;
    }

    void deleteAt(Vec2 point) {
        GameObject2D* object = objectAt(point);
        if (object == nullptr) return;
        selectedObjectId = object->id;
        deleteSelected();
    }

    void beginSelection(Vec2 point) {
        GameObject2D* object = objectAt(point);
        if (object == nullptr) {
            selectedObjectId = 0;
            dragging = false;
            return;
        }

        selectedObjectId = object->id;
        dragging = !object->body.isStatic && !object->body.isKinematic;
        dragOffset = object->transform.position - point;

        if (dragging) {
            (void)physics.setObjectKinematic(object->id, true);
            object->body.velocity = {};
            object->body.angularVelocity = 0.0f;
            (void)physics.setObjectVelocity(object->id, {}, 0.0f);
        }
    }

    void dragSelected(Vec2 pointer) {
        if (!dragging) return;
        GameObject2D* object = selectedObject();
        if (object == nullptr || object->body.isStatic || object->body.isKinematic) {
            endDrag();
            return;
        }

        const Vec2 target = pointer + dragOffset;
        object->transform.position = target;
        object->body.velocity = {};
        object->body.angularVelocity = 0.0f;
        (void)physics.setObjectTransform(object->id, target, object->transform.rotation);
        (void)physics.setObjectVelocity(object->id, {}, 0.0f);
    }

    void editSelectedMass(float delta) {
        GameObject2D* object = selectedObject();
        if (object == nullptr || object->body.isStatic || object->body.isKinematic) return;
        object->body.mass = std::clamp(object->body.mass + delta, 0.1f, 100.0f);
        (void)physics.setObjectMass(object->id, object->body.mass);
    }

    void editSelectedFriction(float delta) {
        GameObject2D* object = selectedObject();
        if (object == nullptr) return;
        object->body.friction = std::clamp(object->body.friction + delta, 0.0f, 1.0f);
        (void)physics.setObjectMaterial(
            object->id, object->body.friction, object->body.restitution);
    }

    void editSelectedRestitution(float delta) {
        GameObject2D* object = selectedObject();
        if (object == nullptr) return;
        object->body.restitution = std::clamp(object->body.restitution + delta, 0.0f, 1.0f);
        (void)physics.setObjectMaterial(
            object->id, object->body.friction, object->body.restitution);
    }

    void handleEvent(const platform::WindowEvent& event) {
        if (event.type == platform::EventType::Quit) {
            running = false;
            return;
        }

        if (event.type == platform::EventType::KeyDown && !event.repeat) {
            switch (event.key) {
            case platform::KeyCode::Tab:
                materialMode = !materialMode;
                materialMouseLeft = false;
                materialMouseRight = false;
                endDrag();
                std::cout << "[Sandbox] Mode: "
                          << (materialMode ? "MATERIAL LAB 2D" : "RIGID BODY PHYSICS") << '\n';
                break;
            case platform::KeyCode::Space:
                paused = !paused;
                std::cout << "[Sandbox] Simulation " << (paused ? "PAUSED" : "RUNNING") << '\n';
                break;
            case platform::KeyCode::R:
                if (materialMode) {
                    materials.clear();
                }
                else {
                    createSandboxScene();
                }
                paused = false;
                std::cout << "[Sandbox] Current scene cleared/reset.\n";
                break;
            case platform::KeyCode::G:
                if (!materialMode) {
                    gravityEnabled = !gravityEnabled;
                    physics.setGravity(gravityEnabled ? Vec2{0.0f, 980.0f} : Vec2{});
                    std::cout << "[Sandbox] Gravity " << (gravityEnabled ? "ON" : "OFF") << '\n';
                }
                break;
            case platform::KeyCode::One:
                if (materialMode) {
                    selectedMaterial = simulation::Material2D::Sand;
                    windTool = false;
                }
                else {
                    spawnBoxes = false;
                }
                break;
            case platform::KeyCode::Two:
                if (materialMode) {
                    selectedMaterial = simulation::Material2D::Water;
                    windTool = false;
                }
                else {
                    spawnBoxes = true;
                }
                break;
            case platform::KeyCode::Three:
                if (materialMode) {
                    selectedMaterial = simulation::Material2D::Soil;
                    windTool = false;
                }
                break;
            case platform::KeyCode::Four:
                if (materialMode) {
                    selectedMaterial = simulation::Material2D::Fire;
                    windTool = false;
                }
                break;
            case platform::KeyCode::Five:
                if (materialMode) windTool = true;
                break;
            case platform::KeyCode::Six:
                if (materialMode) {
                    selectedMaterial = simulation::Material2D::Empty;
                    windTool = false;
                }
                break;
            case platform::KeyCode::Delete:
                if (materialMode) materials.clear();
                else deleteSelected();
                break;
            case platform::KeyCode::F1:
                if (!materialMode) debugColliders = !debugColliders;
                break;
            case platform::KeyCode::N:
                if (paused) {
                    if (materialMode) materials.update(1.0f / 60.0f);
                    else singleStepRequested = true;
                }
                break;
            case platform::KeyCode::Q:
                if (!materialMode) {
                    endDrag();
                    selectedObjectId = 0;
                }
                break;
            case platform::KeyCode::Minus:
                if (!materialMode) editSelectedMass(-0.25f);
                break;
            case platform::KeyCode::Equals:
                if (!materialMode) editSelectedMass(0.25f);
                break;
            case platform::KeyCode::LeftBracket:
                if (materialMode) brushRadius = std::max(4, brushRadius - 2);
                else editSelectedFriction(-0.05f);
                break;
            case platform::KeyCode::RightBracket:
                if (materialMode) brushRadius = std::min(100, brushRadius + 2);
                else editSelectedFriction(0.05f);
                break;
            case platform::KeyCode::Comma:
                if (!materialMode) editSelectedRestitution(-0.05f);
                break;
            case platform::KeyCode::Period:
                if (!materialMode) editSelectedRestitution(0.05f);
                break;
            default:
                break;
            }
            return;
        }

        if (event.type == platform::EventType::MouseButtonDown) {
            pointerPosition = {event.mouseX, event.mouseY};
            if (isInspectorArea(pointerPosition)) return;

            if (materialMode) {
                materialPreviousPointer = pointerPosition;
                if (event.leftMouseButton) {
                    materialMouseLeft = true;
                    materialMouseRight = false;
                    if (!windTool) {
                        paintMaterialLine(pointerPosition, pointerPosition, selectedMaterial);
                    }
                }
                else if (event.rightMouseButton) {
                    materialMouseRight = true;
                    materialMouseLeft = false;
                    paintMaterialLine(pointerPosition, pointerPosition, simulation::Material2D::Empty);
                }
                return;
            }

            if (event.leftMouseButton) {
                GameObject2D* hit = objectAt(pointerPosition);
                if (hit != nullptr) {
                    beginSelection(pointerPosition);
                }
                else {
                    selectedObjectId = 0;
                    spawnAt(pointerPosition);
                }
            }
            else if (event.rightMouseButton) {
                deleteAt(pointerPosition);
            }
            return;
        }

        if (event.type == platform::EventType::MouseMotion) {
            pointerPosition = {event.mouseX, event.mouseY};
            if (materialMode) {
                if (materialMouseLeft) {
                    if (windTool) applyWindStroke(materialPreviousPointer, pointerPosition);
                    else paintMaterialLine(materialPreviousPointer, pointerPosition, selectedMaterial);
                }
                else if (materialMouseRight) {
                    paintMaterialLine(materialPreviousPointer, pointerPosition, simulation::Material2D::Empty);
                }
                materialPreviousPointer = pointerPosition;
                return;
            }
            dragSelected(pointerPosition);
            return;
        }

        if (event.type == platform::EventType::MouseButtonUp) {
            pointerPosition = {event.mouseX, event.mouseY};
            if (materialMode) {
                if (event.leftMouseButton) materialMouseLeft = false;
                if (event.rightMouseButton) materialMouseRight = false;
                return;
            }
            if (event.leftMouseButton) endDrag();
        }
    }

    void renderGrid() {
        const Color gridColor{34, 43, 57, 255};
        const Color axisColor{55, 69, 88, 255};
        constexpr int gridSpacing = 40;

        for (int x = 0; x <= windowWidth; x += gridSpacing) {
            const Color color = (x == windowWidth / 2) ? axisColor : gridColor;
            renderer.drawLine({static_cast<float>(x), 0.0f},
                {static_cast<float>(x), static_cast<float>(windowHeight)}, color);
        }
        for (int y = 0; y <= windowHeight; y += gridSpacing) {
            const Color color = (y == windowHeight / 2) ? axisColor : gridColor;
            renderer.drawLine({0.0f, static_cast<float>(y)},
                {static_cast<float>(windowWidth), static_cast<float>(y)}, color);
        }
    }

    void renderWorld() {
        for (const GameObject2D& object : world.objects()) {
            if (!object.visible) continue;

            const Color outline = brighter(object.color, 35);
            const bool selected = object.id == selectedObjectId;

            if (object.collider.type == ColliderType2D::Circle) {
                const float scale = std::max(
                    std::abs(object.transform.scale.x), std::abs(object.transform.scale.y));
                const float radius = object.collider.radius * scale;
                renderer.fillCircle(object.transform.position, radius, object.color);
                renderer.drawCircleOutline(object.transform.position, radius,
                    selected ? Color{245, 245, 255, 255} : outline);

                if (debugColliders) {
                    renderer.drawRectOutline(
                        object.transform.position, {radius * 2.0f, radius * 2.0f},
                        Color{70, 210, 235, 190});
                }
            }
            else if (object.collider.type == ColliderType2D::Box) {
                const float sx = std::abs(object.transform.scale.x);
                const float sy = std::abs(object.transform.scale.y);
                const Vec2 size{object.collider.size.x * sx, object.collider.size.y * sy};

                renderer.fillRotatedRect(
                    object.transform.position, size, object.transform.rotation, object.color);
                renderer.drawRotatedRectOutline(
                    object.transform.position, size, object.transform.rotation,
                    selected ? Color{245, 245, 255, 255} : outline);

                if (debugColliders) {
                    const float c = std::abs(std::cos(object.transform.rotation));
                    const float s = std::abs(std::sin(object.transform.rotation));
                    const Vec2 aabb{
                        size.x * c + size.y * s,
                        size.x * s + size.y * c
                    };
                    renderer.drawRectOutline(
                        object.transform.position, aabb, Color{70, 210, 235, 190});
                }
            }
        }
    }

    void paintMaterialLine(Vec2 from, Vec2 to, simulation::Material2D material) {
        const float dx = to.x - from.x;
        const float dy = to.y - from.y;
        const float length = std::sqrt(dx * dx + dy * dy);
        const int steps = std::max(1, static_cast<int>(std::ceil(length / 5.0f)));
        for (int i = 0; i <= steps; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(steps);
            const int cx = static_cast<int>((from.x + dx * t) / materialPixelScale);
            const int cy = static_cast<int>((from.y + dy * t) / materialPixelScale);
            materials.paintCircle(cx, cy, brushRadius, material);
        }
    }

    void applyWindStroke(Vec2 from, Vec2 to) {
        materials.applyWindLine(
            static_cast<int>(from.x / materialPixelScale),
            static_cast<int>(from.y / materialPixelScale),
            static_cast<int>(to.x / materialPixelScale),
            static_cast<int>(to.y / materialPixelScale),
            brushRadius + 3, 1.15f);
    }

    [[nodiscard]] const char* selectedMaterialName() const noexcept {
        if (windTool) return "WIND";
        switch (selectedMaterial) {
        case simulation::Material2D::Sand: return "SAND";
        case simulation::Material2D::Water: return "WATER";
        case simulation::Material2D::Soil: return "SOIL";
        case simulation::Material2D::Fire: return "FIRE";
        case simulation::Material2D::Empty: return "ERASER";
        default: return "UNKNOWN";
        }
    }

    void renderMaterialHud() {
        renderer.fillRect({1110.0f, 142.0f}, {324.0f, 276.0f}, Color{20, 27, 39, 248});
        renderer.drawRectOutline({1110.0f, 142.0f}, {324.0f, 276.0f}, Color{80, 104, 133, 255});
        renderer.fillRect({951.0f, 142.0f}, {5.0f, 276.0f}, Color{65, 176, 225, 255});

        const Color title{135, 205, 245, 255};
        const Color normal{220, 228, 238, 255};
        const Color muted{145, 160, 180, 255};
        char line[160]{};
        renderer.drawDebugText({970.0f, 24.0f}, "YOUR WORLD | MATERIAL LAB 2D", title);
        renderer.drawDebugText({970.0f, 43.0f}, "1 Sand 2 Water 3 Soil 4 Fire 5 Wind", normal);
        renderer.drawDebugText({970.0f, 59.0f}, "6 Eraser  LMB paint  RMB erase", normal);
        renderer.drawDebugText({970.0f, 75.0f}, "[ / ] brush  SPACE pause  R clear", normal);
        renderer.drawDebugText({970.0f, 91.0f}, "TAB: switch to rigid-body sandbox", normal);
        std::snprintf(line, sizeof(line), "TOOL: %s   BRUSH: %d PX",
            selectedMaterialName(), brushRadius);
        renderer.drawDebugText({970.0f, 119.0f}, line, title);
        std::snprintf(line, sizeof(line), "SAND %zu  WATER %zu  SOIL %zu",
            materials.count(simulation::Material2D::Sand),
            materials.count(simulation::Material2D::Water),
            materials.count(simulation::Material2D::Soil));
        renderer.drawDebugText({970.0f, 144.0f}, line, normal);
        std::snprintf(line, sizeof(line), "FIRE %zu   TICK %llu",
            materials.count(simulation::Material2D::Fire),
            static_cast<unsigned long long>(materials.tickCount()));
        renderer.drawDebugText({970.0f, 163.0f}, line, normal);
        std::snprintf(line, sizeof(line), "WATER DENSITY %.2f  AIR SPEED %.1f",
            materials.averageWaterDensity(), materials.averageAirSpeed());
        renderer.drawDebugText({970.0f, 181.0f}, line, normal);
        std::snprintf(line, sizeof(line), "BATCHES %zu  BATCHED %zu  ACTIVE DEM %zu",
            materials.batchCount(), materials.batchedGrainCount(),
            materials.activeDemGrainCount());
        renderer.drawDebugText({970.0f, 199.0f}, line, normal);
        std::snprintf(line, sizeof(line), "INTERNAL BONDS %zu  MASS %.1f",
            materials.batchBondCount(), materials.totalGranularMass());
        renderer.drawDebugText({970.0f, 216.0f}, line, normal);
        renderer.drawDebugText({970.0f, 238.0f}, "BATCH MATERIAL BEHAVIOR", title);
        renderer.drawDebugText({970.0f, 257.0f}, "Batch particles solve sparse inner bonds.", muted);
        renderer.drawDebugText({970.0f, 275.0f}, "Shear and damage fracture local batches.", muted);
        renderer.drawDebugText({970.0f, 293.0f}, "Water, heat and wind remain coupled.", muted);
        std::snprintf(line, sizeof(line), "MS AIR %.1f WATER %.1f DEM %.1f COUPLE %.1f RENDER %.1f",
            materials.lastAirMilliseconds(), materials.lastWaterMilliseconds(),
            materials.lastGranularMilliseconds(), materials.lastCouplingMilliseconds(),
            materials.lastRenderMilliseconds());
        renderer.drawDebugText({970.0f, 317.0f}, line, title);
    }

    void renderInspector() {
        renderer.fillRect({1111.0f, 141.0f}, {310.0f, 254.0f}, Color{20, 27, 39, 242});
        renderer.drawRectOutline({1111.0f, 141.0f}, {310.0f, 254.0f}, Color{80, 104, 133, 255});
        renderer.fillRect({965.0f, 141.0f}, {5.0f, 254.0f}, Color{65, 176, 225, 255});

        const Color title{135, 205, 245, 255};
        const Color normal{220, 228, 238, 255};
        const Color muted{145, 160, 180, 255};
        renderer.drawDebugText({980.0f, 25.0f}, "YOUR WORLD | PHYSICS SANDBOX", title);
        renderer.drawDebugText({980.0f, 43.0f}, "LMB: select/drag or spawn   RMB: delete", normal);
        renderer.drawDebugText({980.0f, 58.0f}, "1 circle  2 box  SPACE pause  N step", normal);
        renderer.drawDebugText({980.0f, 73.0f}, "G gravity  R reset  F1 collider debug", normal);
        renderer.drawDebugText({980.0f, 88.0f}, "DEL delete  Q deselect", normal);
        renderer.drawDebugText({980.0f, 103.0f}, "-/= mass  [/] friction  ,/. bounce", normal);

        char line[160]{};
        std::snprintf(line, sizeof(line), "STATE: %s   GRAVITY: %s   MODE: %s",
            paused ? "PAUSED" : "RUNNING",
            gravityEnabled ? "ON" : "OFF",
            spawnBoxes ? "BOX" : "CIRCLE");
        renderer.drawDebugText({980.0f, 128.0f}, line, title);

        std::snprintf(line, sizeof(line), "OBJECTS: %zu   PHYSICS BODIES: %zu",
            world.size(), physics.bodyCount());
        renderer.drawDebugText({980.0f, 147.0f}, line, normal);

        const GameObject2D* object = selectedObject();
        if (object == nullptr) {
            renderer.drawDebugText({980.0f, 177.0f}, "INSPECTOR: no object selected", muted);
            renderer.drawDebugText({980.0f, 195.0f}, "Click a body to inspect its properties.", muted);
            return;
        }

        std::snprintf(line, sizeof(line), "SELECTED: %s  ID: %u",
            object->name.c_str(), static_cast<unsigned int>(object->id));
        renderer.drawDebugText({980.0f, 177.0f}, line, title);

        std::snprintf(line, sizeof(line), "POSITION: X %.1f  Y %.1f",
            object->transform.position.x, object->transform.position.y);
        renderer.drawDebugText({980.0f, 195.0f}, line, normal);

        std::snprintf(line, sizeof(line), "ROTATION: %.3f rad  MASS: %.2f kg",
            object->transform.rotation, object->body.mass);
        renderer.drawDebugText({980.0f, 213.0f}, line, normal);

        std::snprintf(line, sizeof(line), "FRICTION: %.2f  RESTITUTION: %.2f",
            object->body.friction, object->body.restitution);
        renderer.drawDebugText({980.0f, 231.0f}, line, normal);

        renderer.drawDebugText({980.0f, 249.0f},
            object->body.isStatic ? "BODY TYPE: STATIC" :
            (object->body.isKinematic ? "BODY TYPE: KINEMATIC" : "BODY TYPE: DYNAMIC"), muted);
    }
};

Engine::Engine()
    : impl_(std::make_unique<Impl>()) {
}

Engine::~Engine() {
    shutdown();
}

bool Engine::initialize() {
    if (impl_->initialized) return true;

    std::cout << "==============================================\n";
    std::cout << "     YOUR WORLD ENGINE - MATERIAL LAB 0.8      \n";
    std::cout << "==============================================\n";
    std::cout << "[Core] Initializing engine...\n";

    if (!impl_->window.create("Your World Engine - Material Lab 2D 0.8",
        windowWidth, windowHeight)) {
        std::cerr << "[Core] Window initialization failed.\n";
        return false;
    }
    if (!impl_->renderer.create(impl_->window.nativeHandle())) {
        std::cerr << "[Core] Renderer initialization failed.\n";
        impl_->window.destroy();
        return false;
    }

    impl_->createSandboxScene();
    impl_->createMaterialDemoScene();
    impl_->materialMode = true;
    impl_->initialized = true;

    std::cout << "[Core] Engine initialized successfully.\n";
    std::cout << "[Physics] Box2D 3.2.0 integrated with World2D.\n";
    std::cout << "[Simulation] Material Lab 2D: sand, water, soil, fire and wind.\n";
    std::cout << "[Sandbox] Press TAB to switch to rigid-body physics.\n";
    return true;
}

int Engine::run() {
    if (!impl_->initialized) {
        std::cerr << "[Core] Cannot run: engine is not initialized.\n";
        return 1;
    }

    impl_->running = true;
    auto previousTime = Clock::now();
    double accumulator = 0.0;

    constexpr auto targetFrameDuration = std::chrono::microseconds(16667);
    while (impl_->running) {
        const auto frameStart = Clock::now();
        const auto currentTime = frameStart;
        double frameTime = std::chrono::duration<double>(currentTime - previousTime).count();
        previousTime = currentTime;
        frameTime = std::clamp(frameTime, 0.0, 0.25);

        platform::WindowEvent event;
        while (impl_->window.pollEvent(event)) {
            impl_->handleEvent(event);
        }

        if (!impl_->running) break;

        if (impl_->singleStepRequested) {
            if (impl_->materialMode) impl_->materials.update(fixedTimeStep);
            else impl_->physics.step(impl_->world, fixedTimeStep);
            impl_->singleStepRequested = false;
            accumulator = 0.0;
        }

        if (!impl_->paused) {
            accumulator += frameTime;
            int stepsThisFrame = 0;
            constexpr int maxStepsPerFrame = 8;
            while (accumulator >= fixedTimeStep && stepsThisFrame < maxStepsPerFrame) {
                if (impl_->materialMode) impl_->materials.update(fixedTimeStep);
                else impl_->physics.step(impl_->world, fixedTimeStep);
                accumulator -= fixedTimeStep;
                ++stepsThisFrame;
            }
            if (stepsThisFrame == maxStepsPerFrame && accumulator >= fixedTimeStep) {
                accumulator = 0.0;
            }
        }
        else {
            accumulator = 0.0;
        }

        impl_->renderer.beginFrame(Color{17, 22, 31, 255});
        if (impl_->materialMode) {
            const auto& pixels = impl_->materials.renderPixels();
            impl_->renderer.drawPixelBuffer(
                pixels.data(), impl_->materials.width(), impl_->materials.height(),
                {0.0f, 0.0f}, materialPixelScale);
            impl_->renderMaterialHud();
        }
        else {
            impl_->renderGrid();
            impl_->renderWorld();
            impl_->renderInspector();
        }
        impl_->renderer.present();

        // Avoid an uncapped render loop consuming an entire CPU core.
        const auto frameEnd = Clock::now();
        const auto frameWork = frameEnd - frameStart;
        if (frameWork < targetFrameDuration) {
            std::this_thread::sleep_for(targetFrameDuration - frameWork);
        }
    }

    std::cout << "[Core] Main loop stopped.\n";
    return 0;
}

void Engine::shutdown() noexcept {
    if (impl_ == nullptr) return;
    impl_->renderer.destroy();
    impl_->window.destroy();
    if (impl_->initialized) {
        std::cout << "[Core] Engine shutdown complete.\n";
    }
    impl_->initialized = false;
}

} // namespace yw
