#include "PishtazApplication.hpp"
#include "GlbModelLoader.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>

namespace pishtaz {
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kVehicleMass = 1180.0f;
constexpr float kFixedPhysicsStep = 1.0f / 60.0f;
constexpr float kMaximumFrameDelta = 0.05f;

yw::renderer::Material3D material(
    yw::Vec3 color, float roughness = 0.78f, float metallic = 0.0f) {
    yw::renderer::Material3D result;
    result.baseColor = color;
    result.roughness = roughness;
    result.metallic = metallic;
    return result;
}

yw::Vec3 rotateLocal(yw::Vec3 value, yw::Vec3 rotation) noexcept {
    // Match Transform3D's Z * Y * X Euler rotation order.
    const float cx = std::cos(rotation.x);
    const float sx = std::sin(rotation.x);
    const float cy = std::cos(rotation.y);
    const float sy = std::sin(rotation.y);
    const float cz = std::cos(rotation.z);
    const float sz = std::sin(rotation.z);
    return {
        cz * cy * value.x + (cz * sy * sx - sz * cx) * value.y +
            (cz * sy * cx + sz * sx) * value.z,
        sz * cy * value.x + (sz * sy * sx + cz * cx) * value.y +
            (sz * sy * cx - cz * sx) * value.z,
        -sy * value.x + cy * sx * value.y + cy * cx * value.z
    };
}

yw::renderer::Mesh3D makeTiledPlaneMesh(float tilingU, float tilingV) {
    using yw::renderer::Mesh3D;
    Mesh3D mesh;
    mesh.vertices = {
        {{-0.5f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{-0.5f, 0.0f,  0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, tilingV}},
        {{ 0.5f, 0.0f,  0.5f}, {0.0f, 1.0f, 0.0f}, {tilingU, tilingV}},
        {{ 0.5f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f}, {tilingU, 0.0f}}
    };
    mesh.indices = {0, 1, 2, 0, 2, 3};
    return mesh;
}

std::string textureAssetPath(const std::string& pack, const std::string& fileName) {
#if defined(__ANDROID__)
    return "PishtazTextures/" + pack + "/" + fileName;
#else
    return std::string(PISHTAZ_TEXTURE_ASSET_DIR) + "/" + pack + "/" + fileName;
#endif
}

std::string modelAssetPath(const std::string& relativePath) {
#if defined(__ANDROID__)
    return "PishtazModels/" + relativePath;
#else
    return std::string(PISHTAZ_MODEL_ASSET_DIR) + "/" + relativePath;
#endif
}

yw::renderer::PbrTextureSet3D loadPbrTextureSet(
    yw::renderer::Renderer3D& renderer, const std::string& pack,
    std::uint32_t maxDimension, bool hasAmbientOcclusionMap) {
    const std::string prefix = pack + "_1K-JPG_";
    yw::renderer::PbrTextureSet3D result;
    result.baseColor = renderer.createWorldTexture(
        textureAssetPath(pack, prefix + "Color.jpg"), maxDimension);
    result.normal = renderer.createWorldTexture(
        textureAssetPath(pack, prefix + "NormalGL.jpg"), maxDimension);
    result.roughness = renderer.createWorldTexture(
        textureAssetPath(pack, prefix + "Roughness.jpg"), maxDimension);
    if (hasAmbientOcclusionMap) {
        result.ambientOcclusion = renderer.createWorldTexture(
            textureAssetPath(pack, prefix + "AmbientOcclusion.jpg"), maxDimension);
    }
    return result;
}

bool hasPbrTextureSet(const yw::renderer::PbrTextureSet3D& textures) noexcept {
    return textures.baseColor != 0 && textures.normal != 0 &&
        textures.roughness != 0;
}

yw::renderer::Mesh3D makeWheelMesh(int segments = 28) {
    using yw::renderer::Mesh3D;
    using yw::renderer::MeshVertex3D;
    Mesh3D mesh;
    segments = std::clamp(segments, 12, 64);
    mesh.vertices.reserve(static_cast<std::size_t>((segments + 1) * 4 + 2));
    mesh.indices.reserve(static_cast<std::size_t>(segments * 12));

    // The wheel axle is local X. The tyre remains a separate, rotatable mesh.
    for (int i = 0; i <= segments; ++i) {
        const float angle = 2.0f * kPi * static_cast<float>(i) /
            static_cast<float>(segments);
        const float y = 0.5f * std::cos(angle);
        const float z = 0.5f * std::sin(angle);
        const yw::Vec3 normal{0.0f, std::cos(angle), std::sin(angle)};
        mesh.vertices.push_back({{-0.5f, y, z}, normal, {
            static_cast<float>(i) / static_cast<float>(segments), 0.0f}});
        mesh.vertices.push_back({{0.5f, y, z}, normal, {
            static_cast<float>(i) / static_cast<float>(segments), 1.0f}});
    }

    for (int i = 0; i < segments; ++i) {
        const std::uint32_t left = static_cast<std::uint32_t>(i * 2);
        const std::uint32_t right = left + 1U;
        const std::uint32_t nextLeft = left + 2U;
        const std::uint32_t nextRight = left + 3U;
        // Keep the side faces counter-clockwise when viewed from outside.
        mesh.indices.insert(mesh.indices.end(), {
            left, nextLeft, nextRight, left, nextRight, right
        });
    }

    const std::uint32_t leftCenter = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({{-0.5f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {0.5f, 0.5f}});
    const std::uint32_t rightCenter = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({{0.5f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.5f, 0.5f}});
    const std::uint32_t leftRing = static_cast<std::uint32_t>(mesh.vertices.size());

    for (int i = 0; i < segments; ++i) {
        const float angle = 2.0f * kPi * static_cast<float>(i) /
            static_cast<float>(segments);
        const float y = 0.5f * std::cos(angle);
        const float z = 0.5f * std::sin(angle);
        mesh.vertices.push_back({{-0.5f, y, z}, {-1.0f, 0.0f, 0.0f}, {0.5f + y, 0.5f + z}});
        mesh.vertices.push_back({{0.5f, y, z}, {1.0f, 0.0f, 0.0f}, {0.5f + y, 0.5f + z}});
    }

    for (int i = 0; i < segments; ++i) {
        const std::uint32_t current = leftRing + static_cast<std::uint32_t>(i * 2);
        const std::uint32_t next = leftRing + static_cast<std::uint32_t>(((i + 1) % segments) * 2);
        mesh.indices.insert(mesh.indices.end(), {
            leftCenter, next, current,
            rightCenter, current + 1U, next + 1U
        });
    }
    return mesh;
}


yw::renderer::Mesh3D makeSuspensionSpringMesh(int turns = 7, int segmentsPerTurn = 12) {
    using yw::renderer::Mesh3D;
    Mesh3D mesh;
    turns = std::clamp(turns, 3, 12);
    segmentsPerTurn = std::clamp(segmentsPerTurn, 6, 24);
    constexpr float coilRadius = 0.075f;
    constexpr float tubeRadius = 0.018f;
    const int longitudinalSegments = turns * segmentsPerTurn;
    mesh.vertices.reserve(static_cast<std::size_t>((longitudinalSegments + 1) * 8));
    mesh.indices.reserve(static_cast<std::size_t>(longitudinalSegments * 8 * 6));

    for (int i = 0; i <= longitudinalSegments; ++i) {
        const float u = static_cast<float>(i) / static_cast<float>(longitudinalSegments);
        const float angle = u * static_cast<float>(turns) * 2.0f * kPi;
        const yw::Vec3 radial{std::cos(angle), 0.0f, std::sin(angle)};
        const yw::Vec3 tangent{
            -coilRadius * std::sin(angle),
            1.0f / (static_cast<float>(turns) * 2.0f * kPi),
            coilRadius * std::cos(angle)};
        const yw::Vec3 binormal = yw::cross(tangent, radial).normalized();
        const yw::Vec3 center{
            coilRadius * std::cos(angle),
            u - 0.5f,
            coilRadius * std::sin(angle)};
        for (int j = 0; j < 8; ++j) {
            const float ringAngle = static_cast<float>(j) * (2.0f * kPi / 8.0f);
            const yw::Vec3 normal =
                radial * std::cos(ringAngle) + binormal * std::sin(ringAngle);
            mesh.vertices.push_back({
                center + normal * tubeRadius,
                normal,
                {u, static_cast<float>(j) / 8.0f}});
        }
    }

    for (int i = 0; i < longitudinalSegments; ++i) {
        for (int j = 0; j < 8; ++j) {
            const std::uint32_t a = static_cast<std::uint32_t>(i * 8 + j);
            const std::uint32_t b = static_cast<std::uint32_t>(i * 8 + (j + 1) % 8);
            const std::uint32_t c = a + 8U;
            const std::uint32_t d = b + 8U;
            mesh.indices.insert(mesh.indices.end(), {a, c, d, a, d, b});
        }
    }
    return mesh;
}

yw::renderer::Mesh3D makeHudPanelMesh() {
    using yw::renderer::Mesh3D;
    using yw::renderer::MeshVertex3D;
    Mesh3D mesh;
    mesh.vertices = {
        {{-0.5f, -0.5f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f}},
        {{ 0.5f, -0.5f, 0.0f}, {0.0f, 0.0f, -1.0f}, {1.0f, 0.0f}},
        {{ 0.5f,  0.5f, 0.0f}, {0.0f, 0.0f, -1.0f}, {1.0f, 1.0f}},
        {{-0.5f,  0.5f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f}}
    };
    mesh.indices = {0, 2, 1, 0, 3, 2};
    return mesh;
}

yw::renderer::Mesh3D makeArrowMesh() {
    using yw::renderer::Mesh3D;
    using yw::renderer::MeshVertex3D;
    Mesh3D mesh;
    const std::array<yw::Vec3, 7> points{{
        {0.0f, 0.50f, 0.0f},
        {-0.42f, 0.12f, 0.0f},
        {-0.20f, 0.12f, 0.0f},
        {-0.20f, -0.48f, 0.0f},
        {0.20f, -0.48f, 0.0f},
        {0.20f, 0.12f, 0.0f},
        {0.42f, 0.12f, 0.0f}
    }};
    for (const yw::Vec3& point : points) {
        mesh.vertices.push_back({point, {0.0f, 0.0f, -1.0f}, {point.x + 0.5f, point.y + 0.5f}});
    }
    mesh.indices = {
        0, 1, 2,
        0, 2, 5,
        0, 5, 6,
        2, 3, 4,
        2, 4, 5
    };
    return mesh;
}
} // namespace

PishtazApplication::~PishtazApplication() = default;

bool PishtazApplication::onStart(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();

    cubeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeCube());
    planeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makePlane());
    roadSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(4.8f, 156.0f));
    groundSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(85.7f, 278.6f));
    sidewalkSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(1.6f, 354.0f));
    hudPanelMesh_ = renderer.createMesh(makeHudPanelMesh());
    wheelMesh_ = renderer.createMesh(makeWheelMesh());
    suspensionSpringMesh_ = renderer.createMesh(makeSuspensionSpringMesh());
    arrowMesh_ = renderer.createMesh(makeArrowMesh());
    sphereMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeUvSphere(16, 10));
    if (cubeMesh_ == 0 || planeMesh_ == 0 || roadSurfaceMesh_ == 0 ||
        groundSurfaceMesh_ == 0 || sidewalkSurfaceMesh_ == 0 || hudPanelMesh_ == 0 ||
        wheelMesh_ == 0 || suspensionSpringMesh_ == 0 || arrowMesh_ == 0 || sphereMesh_ == 0) {
        return false;
    }

#if defined(__ANDROID__)
    const std::string uiRoot = "PishtazUI/PNG/Blue/Default/";
#else
    const std::string uiRoot = std::string(PISHTAZ_UI_ASSET_DIR) + "/PNG/Blue/Default/";
#endif
    // Rectangular automotive-style controls are easier to read and hit than oversized circles.
    touchButtonNormalTexture_ = renderer.createUiTexture(
        uiRoot + "button_rectangle_depth_flat.png");
    touchButtonPressedTexture_ = renderer.createUiTexture(
        uiRoot + "button_rectangle_depth_gloss.png");
    if (touchButtonNormalTexture_ == 0 || touchButtonPressedTexture_ == 0) {
        std::cerr << "[Pishtaz] Kenney touch sprites unavailable; using vector fallback.\n";
    }

    roadTextures_ = loadPbrTextureSet(renderer, "Asphalt033", 1024, true);
    groundTextures_ = loadPbrTextureSet(renderer, "Grass001", 512, true);
    buildingTextures_ = loadPbrTextureSet(renderer, "Plaster001", 512, false);
    sidewalkTextures_ = loadPbrTextureSet(renderer, "Concrete034", 512, false);
    carPaintTextures_ = loadPbrTextureSet(renderer, "PaintedMetal004", 512, false);

    const auto importModel = [&](const std::string& relativePath,
        std::vector<RuntimeModelPart>& destination) {
        std::vector<ImportedGlbPrimitive> imported;
        std::string error;
        if (!loadGlbModel(modelAssetPath(relativePath), imported, error)) {
            std::cerr << "[Pishtaz] Model import skipped (" << relativePath
                      << "): " << error << '\\n';
            return false;
        }
        for (const ImportedGlbPrimitive& primitive : imported) {
            const auto handle = renderer.createMesh(primitive.mesh);
            if (handle == 0) {
                for (const RuntimeModelPart& part : destination)
                    if (part.mesh != 0) renderer.destroyMesh(part.mesh);
                destination.clear();
                std::cerr << "[Pishtaz] GPU mesh creation failed for "
                          << relativePath << '\\n';
                return false;
            }
            RuntimeModelPart part;
            part.mesh = handle;
            part.material = primitive.material;
            part.paintedBody = primitive.material.baseColor.x > 0.45f &&
                primitive.material.baseColor.y < 0.38f &&
                primitive.material.baseColor.z < 0.38f &&
                primitive.material.roughness > 0.18f &&
                primitive.material.metallic < 0.65f;
            destination.push_back(part);
        }
        std::cout << "[Pishtaz] Imported " << destination.size()
                  << " GLB primitives from " << relativePath << '\\n';
        return !destination.empty();
    };

    (void)importModel("Vehicles/race-car-red.glb", vehicleModelParts_);
    (void)importModel("Environment/tree-large.glb", treeModelParts_);
    (void)importModel("Environment/light-post-modern.glb", lightPostModelParts_);
    (void)importModel("Environment/billboard-low.glb", billboardModelParts_);
    (void)importModel("Environment/grand-stand.glb", grandStandModelParts_);
    (void)importModel("Environment/pits-garage.glb", garageModelParts_);

    std::cout << "[Pishtaz] PBR texture sets: road=" << hasPbrTextureSet(roadTextures_)
              << ", ground=" << hasPbrTextureSet(groundTextures_)
              << ", buildings=" << hasPbrTextureSet(buildingTextures_)
              << ", sidewalks=" << hasPbrTextureSet(sidewalkTextures_) << '\n';

    const auto bodyPaint = material({0.72f, 0.045f, 0.028f}, 0.28f, 0.32f);
    const auto glass = material({0.018f, 0.085f, 0.13f}, 0.18f, 0.32f);
    const auto trim = material({0.055f, 0.060f, 0.065f}, 0.72f, 0.12f);
    const auto chrome = material({0.58f, 0.62f, 0.66f}, 0.24f, 0.78f);
    carParts_ = {
        // Original low-poly Iranian-family-sedan silhouette, not a copied production mesh.
        {{0.0f, 0.0f, 0.0f}, {1.72f, 0.56f, 4.30f}, bodyPaint},
        {{0.0f, 0.56f, -0.12f}, {1.46f, 0.72f, 2.12f}, glass},
        {{0.0f, 1.00f, -0.12f}, {1.32f, 0.10f, 1.48f}, bodyPaint},
        {{0.0f, 0.30f, 1.44f}, {1.64f, 0.18f, 1.08f}, bodyPaint},
        {{0.0f, 0.28f, -1.62f}, {1.62f, 0.20f, 0.84f}, bodyPaint},
        {{0.0f, -0.20f, 2.16f}, {1.78f, 0.18f, 0.18f}, trim},
        {{0.0f, -0.20f, -2.16f}, {1.78f, 0.18f, 0.18f}, trim},
        {{0.0f, 0.10f, 2.19f}, {0.70f, 0.15f, 0.055f}, trim},
        {{0.0f, 0.11f, 2.225f}, {0.46f, 0.045f, 0.018f}, chrome},
        {{-0.56f, 0.31f, 2.19f}, {0.34f, 0.17f, 0.065f}, material({0.92f, 0.88f, 0.72f}, 0.18f)},
        {{0.56f, 0.31f, 2.19f}, {0.34f, 0.17f, 0.065f}, material({0.92f, 0.88f, 0.72f}, 0.18f)},
        {{-0.58f, 0.25f, -2.19f}, {0.28f, 0.19f, 0.06f}, material({0.70f, 0.035f, 0.025f}, 0.25f)},
        {{0.58f, 0.25f, -2.19f}, {0.28f, 0.19f, 0.06f}, material({0.70f, 0.035f, 0.025f}, 0.25f)},
        {{-0.88f, 0.48f, 0.62f}, {0.16f, 0.12f, 0.20f}, trim},
        {{0.88f, 0.48f, 0.62f}, {0.16f, 0.12f, 0.20f}, trim},
        {{-0.88f, 0.12f, 0.10f}, {0.035f, 0.045f, 0.18f}, chrome},
        {{0.88f, 0.12f, 0.10f}, {0.035f, 0.045f, 0.18f}, chrome},
        {{-0.87f, 0.10f, -0.78f}, {0.035f, 0.045f, 0.18f}, chrome},
        {{0.87f, 0.10f, -0.78f}, {0.035f, 0.045f, 0.18f}, chrome},
        {{-0.74f, 0.60f, 0.48f}, {0.035f, 0.38f, 0.92f}, glass},
        {{0.74f, 0.60f, 0.48f}, {0.035f, 0.38f, 0.92f}, glass},
        {{-0.74f, 0.60f, -0.62f}, {0.035f, 0.38f, 0.72f}, glass},
        {{0.74f, 0.60f, -0.62f}, {0.035f, 0.38f, 0.72f}, glass},
        {{-0.72f, -0.16f, 0.0f}, {0.08f, 0.12f, 2.70f}, trim},
        {{0.72f, -0.16f, 0.0f}, {0.08f, 0.12f, 2.70f}, trim}
    };

    roadMarkings_.clear();
    barriers_.clear();
    cityProps_.clear();
    for (int i = 0; i < 38; ++i) {
        yw::Transform3D dash;
        dash.position = {0.0f, 0.018f, -16.0f + static_cast<float>(i) * 11.0f};
        dash.scale = {0.18f, 0.025f, 5.0f};
        roadMarkings_.push_back(dash);

        for (const float side : {-1.0f, 1.0f}) {
            yw::Transform3D barrier;
            barrier.position = {side * 7.0f, 0.55f,
                -16.0f + static_cast<float>(i) * 11.0f};
            barrier.scale = {0.48f, 1.1f, 8.0f};
            barriers_.push_back(barrier);
        }
    }

    // Buildings retain the tiled PBR facade fallback; imported CC0 props replace
    // the former primitive trees and streetlights when their GLB files are present.
    const auto addCityProp = [this](yw::Vec3 position, yw::Vec3 scale,
        yw::renderer::Material3D propMaterial, bool sphere) {
        SceneProp prop;
        prop.transform.position = position;
        prop.transform.scale = scale;
        prop.material = propMaterial;
        prop.sphere = sphere;
        prop.texturedBuilding = !sphere && scale.x >= 5.5f && scale.y >= 5.5f;
        cityProps_.push_back(prop);
    };
    const std::array<yw::Vec3, 4> facadeColors{{
        {0.52f, 0.48f, 0.42f}, {0.40f, 0.44f, 0.47f},
        {0.58f, 0.53f, 0.46f}, {0.35f, 0.38f, 0.40f}
    }};
    const auto windowMaterial = material({0.07f, 0.16f, 0.21f}, 0.20f, 0.18f);
    const auto poleMaterial = material({0.19f, 0.21f, 0.23f}, 0.65f, 0.42f);
    const auto foliageMaterial = material({0.10f, 0.27f, 0.13f}, 0.95f);
    const auto trunkMaterial = material({0.23f, 0.14f, 0.08f}, 0.96f);
    for (int i = 0; i < 11; ++i) {
        const float z = -18.0f + static_cast<float>(i) * 32.0f;
        const float width = 6.0f + static_cast<float>(i % 3) * 1.1f;
        const float height = 6.0f + static_cast<float>(i % 4) * 1.7f;
        const float depth = 14.0f + static_cast<float>((i + 1) % 3) * 2.0f;
        for (const float side : {-1.0f, 1.0f}) {
            const float centerX = side * (11.4f + width * 0.5f);
            addCityProp({centerX, height * 0.5f - 0.04f, z},
                {width, height, depth}, material(facadeColors[static_cast<std::size_t>(i % 4)], 0.92f), false);
            for (int window = 0; window < 3; ++window) {
                addCityProp({side * 11.38f, 1.8f + static_cast<float>(window % 2) * 2.1f,
                    z - 4.2f + static_cast<float>(window) * 4.2f},
                    {0.055f, 0.72f, 1.15f}, windowMaterial, false);
            }
            const auto addImportedInstances = [&](const std::vector<RuntimeModelPart>& parts,
                yw::Vec3 position, yw::Vec3 scale, yw::Vec3 rotation = yw::Vec3{}) {
                for (const RuntimeModelPart& part : parts) {
                    WorldModelInstance instance;
                    instance.mesh = part.mesh;
                    instance.material = part.material;
                    instance.transform.position = position;
                    instance.transform.scale = scale;
                    instance.transform.rotation = rotation;
                    worldModelInstances_.push_back(instance);
                }
            };
            if (i % 2 == 0) {
                if (!lightPostModelParts_.empty()) {
                    addImportedInstances(lightPostModelParts_,
                        {side * 8.35f, 0.0f, z + 6.0f}, {6.0f, 6.0f, 6.0f});
                } else {
                    addCityProp({side * 8.35f, 2.6f, z + 6.0f},
                        {0.12f, 5.2f, 0.12f}, poleMaterial, false);
                    addCityProp({side * 7.85f, 5.05f, z + 6.0f},
                        {1.05f, 0.12f, 0.12f}, poleMaterial, false);
                    addCityProp({side * 7.38f, 4.92f, z + 6.0f},
                        {0.34f, 0.16f, 0.34f}, material({0.88f, 0.77f, 0.48f}, 0.3f), true);
                }
            } else {
                if (!treeModelParts_.empty()) {
                    addImportedInstances(treeModelParts_,
                        {side * 9.55f, 0.0f, z + 5.0f}, {4.5f, 4.5f, 4.5f});
                } else {
                    addCityProp({side * 9.55f, 0.85f, z + 5.0f},
                        {0.24f, 1.7f, 0.24f}, trunkMaterial, false);
                    addCityProp({side * 9.55f, 2.0f, z + 5.0f},
                        {1.35f, 1.45f, 1.35f}, foliageMaterial, true);
                }
            }
        }
    }

    const auto addImportedInstances = [&](const std::vector<RuntimeModelPart>& parts,
        yw::Vec3 position, yw::Vec3 scale, yw::Vec3 rotation = yw::Vec3{}) {
        for (const RuntimeModelPart& part : parts) {
            WorldModelInstance instance;
            instance.mesh = part.mesh;
            instance.material = part.material;
            instance.transform.position = position;
            instance.transform.scale = scale;
            instance.transform.rotation = rotation;
            worldModelInstances_.push_back(instance);
        }
    };
    if (!billboardModelParts_.empty()) {
        for (int i = 0; i < 5; ++i) {
            const float z = 12.0f + static_cast<float>(i) * 58.0f;
            for (const float side : {-1.0f, 1.0f})
                addImportedInstances(billboardModelParts_,
                    {side * 9.3f, 1.6f, z}, {3.0f, 3.0f, 3.0f},
                    {0.0f, side > 0.0f ? -kPi * 0.5f : kPi * 0.5f, 0.0f});
        }
    }
    if (!grandStandModelParts_.empty())
        addImportedInstances(grandStandModelParts_, {-14.0f, 0.0f, 132.0f},
            {8.0f, 8.0f, 8.0f});
    if (!garageModelParts_.empty())
        addImportedInstances(garageModelParts_, {14.0f, 0.0f, 214.0f},
            {8.0f, 8.0f, 8.0f});

    if (!createPhysicsScene()) {
        physics_.shutdown();
        return false;
    }

    resetCar();
    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);
    updateCamera(width, height, 0.0f);
    context.setWindowTitle("Pishtaz | Drive");
    return true;
}

bool PishtazApplication::createPhysicsScene() noexcept {
    if (!physics_.initialize(256, 2)) return false;

    // One static ground collider supports the road and the surrounding terrain.
    yw::Transform3D groundTransform;
    groundTransform.position = {0.0f, -0.5f, 180.0f};
    auto& ground = physicsWorld_.createObject(
        "Ground Collider", cubeMesh_, groundTransform,
        material({0.12f, 0.27f, 0.13f}, 1.0f));
    ground.collider = yw::Collider3D::makeBox({80.0f, 0.5f, 245.0f});
    ground.body.isStatic = true;
    ground.body.friction = 0.95f;
    if (!physics_.createBody(ground)) return false;

    // Every visible roadside barrier now has a matching static Jolt box collider.
    const auto barrierMaterial = material({0.34f, 0.37f, 0.40f}, 0.86f);
    for (std::size_t i = 0; i < barriers_.size(); ++i) {
        yw::Transform3D colliderTransform = barriers_[i];
        // Collider3D extents are already expressed in world units; do not
        // multiply them by the visual mesh's full-size scale a second time.
        colliderTransform.scale = {1.0f, 1.0f, 1.0f};
        auto& barrier = physicsWorld_.createObject(
            "Road Barrier " + std::to_string(i), cubeMesh_, colliderTransform, barrierMaterial);
        barrier.collider = yw::Collider3D::makeBox({0.24f, 0.55f, 4.0f});
        barrier.body.isStatic = true;
        barrier.body.friction = 0.82f;
        barrier.body.restitution = 0.04f;
        if (!physics_.createBody(barrier)) return false;
    }

    // Give large procedural buildings real static collision bodies.
    // Small facade details, foliage and street furniture remain visual-only.
    std::size_t buildingColliderCount = 0;
    for (std::size_t i = 0; i < cityProps_.size(); ++i) {
        const SceneProp& prop = cityProps_[i];
        const yw::Vec3 size = prop.transform.scale;
        const bool isBuilding = !prop.sphere &&
            size.x >= 6.0f && size.y >= 6.0f && size.z >= 14.0f;
        if (!isBuilding) continue;

        yw::Transform3D colliderTransform = prop.transform;
        colliderTransform.scale = {1.0f, 1.0f, 1.0f};
        auto& building = physicsWorld_.createObject(
            "City Building Collider " + std::to_string(i),
            cubeMesh_, colliderTransform,
            material({0.42f, 0.42f, 0.42f}, 0.95f));
        building.collider = yw::Collider3D::makeBox({
            size.x * 0.5f, size.y * 0.5f, size.z * 0.5f});
        building.body.isStatic = true;
        building.body.friction = 0.86f;
        building.body.restitution = 0.015f;
        if (!physics_.createBody(building)) return false;
        ++buildingColliderCount;
    }

    yw::Transform3D chassisTransform;
    chassisTransform.position = {0.0f, 0.74f, 0.0f};
    auto& chassis = physicsWorld_.createObject(
        "Pishtaz Vehicle Chassis", cubeMesh_, chassisTransform,
        material({0.78f, 0.055f, 0.035f}, 0.30f, 0.28f));
    chassis.collider = yw::Collider3D::makeBox({0.84f, 0.32f, 2.05f});
    chassis.body.mass = kVehicleMass;
    chassis.body.friction = 0.78f;
    chassis.body.restitution = 0.025f;
    chassis.body.gravityFactor = 1.0f;
    chassis.body.centerOfMassOffset = {0.0f, -0.14f, 0.0f};
    chassis.body.linearDamping = 0.035f;
    chassis.body.angularDamping = 0.18f;
    chassis.body.continuousCollisionDetection = true;
    chassis.body.allowSleep = false;
    carBodyId_ = chassis.id;
    if (!physics_.createBody(chassis)) return false;

    yw::VehiclePhysicsSettings3D vehicleSettings;
    vehicleSettings.halfTrackWidth = 0.74f;
    vehicleSettings.frontAxleZ = 1.27f;
    vehicleSettings.rearAxleZ = -1.27f;
    vehicleSettings.wheelAttachmentY = -0.28f;
    vehicleSettings.wheelRadius = 0.32f;
    vehicleSettings.wheelWidth = 0.21f;
    vehicleSettings.suspensionMinLength = 0.025f;
    vehicleSettings.suspensionMaxLength = 0.23f;
    vehicleSettings.suspensionFrequency = 2.35f;
    vehicleSettings.suspensionDamping = 0.82f;
    vehicleSettings.maxSteeringAngle = 0.48f;
    vehicleSettings.maxEngineTorque = 850.0f;
    vehicleSettings.maxBrakeTorque = 2200.0f;
    vehicleSettings.maxHandBrakeTorque = 3200.0f;
    vehicleSettings.antiRollBarStiffness = 2600.0f;
    vehicleSettings.maxPitchRollAngle = 0.72f;
    vehicleSettings.driveMode = yw::VehicleDriveMode3D::FrontWheelDrive;
    vehicleSettings.longitudinalGripScale = 1.0f;
    vehicleSettings.lateralGripScale = 1.0f;
    vehicleSettings.frontLongitudinalGripScale = 1.02f;
    vehicleSettings.frontLateralGripScale = 0.98f;
    vehicleSettings.rearLongitudinalGripScale = 0.98f;
    vehicleSettings.rearLateralGripScale = 1.02f;
    vehicleSettings.enableSuspensionForcePoint = false;
    vehicleSettings.enableAntiRollBars = true;
    if (!physics_.createVehicle(chassis.id, vehicleSettings)) return false;

    return physics_.bodyCount() ==
        barriers_.size() + buildingColliderCount + 2U;
}

void PishtazApplication::resetCar() noexcept {
    carPosition_ = {0.0f, 0.74f, 0.0f};
    carRotation_ = {};
    carYaw_ = 0.0f;
    speedMetersPerSecond_ = 0.0f;
    steering_ = 0.0f;
    throttle_ = 0.0f;
    brake_ = 0.0f;
    physicsAccumulator_ = 0.0f;
    handbrake_ = false;

    if (carBodyId_ != 0 && physics_.isInitialized()) {
        (void)physics_.setPositionAndRotation(carBodyId_, carPosition_, {}, true);
        (void)physics_.setLinearVelocity(carBodyId_, {});
        (void)physics_.setAngularVelocity(carBodyId_, {});
        if (yw::GameObject3D* chassis = physicsWorld_.find(carBodyId_)) {
            chassis->transform.position = carPosition_;
            chassis->transform.rotation = {};
            chassis->body.linearVelocity = {};
            chassis->body.angularVelocity = {};
        }
    }
}

void PishtazApplication::onEvent(
    const yw::InputEvent& event, yw::ApplicationContext& context) {
    (void)context;
    if (event.type == yw::InputEventType::FocusLost) {
        throttle_ = 0.0f;
        brake_ = 0.0f;
        steering_ = 0.0f;
        handbrake_ = false;
        activeTouches_.clear();
        leftTouchPressed_ = rightTouchPressed_ = false;
        gasTouchPressed_ = brakeTouchPressed_ = false;
        return;
    }

    if (event.type == yw::InputEventType::TouchDown ||
        event.type == yw::InputEventType::TouchMotion ||
        event.type == yw::InputEventType::TouchUp) {
        if (event.type == yw::InputEventType::TouchUp) {
            activeTouches_.erase(event.fingerId);
        } else {
            activeTouches_[event.fingerId] = {event.touchX, event.touchY};
        }
        updateTouchControls();
        return;
    }

    if (event.type != yw::InputEventType::KeyDown &&
        event.type != yw::InputEventType::KeyUp) {
        return;
    }

    const bool pressed = event.type == yw::InputEventType::KeyDown;
    switch (event.key) {
    case yw::KeyCode::W:
        throttle_ = pressed ? 1.0f : (throttle_ > 0.0f ? 0.0f : throttle_);
        break;
    case yw::KeyCode::S:
        if (pressed) {
            if (std::abs(speedMetersPerSecond_) < 0.6f) {
                throttle_ = -0.65f;
                brake_ = 0.0f;
            } else {
                brake_ = 1.0f;
                throttle_ = 0.0f;
            }
        } else {
            throttle_ = throttle_ < 0.0f ? 0.0f : throttle_;
            brake_ = 0.0f;
        }
        break;
    case yw::KeyCode::A:
        steering_ = pressed ? -1.0f : (steering_ < 0.0f ? 0.0f : steering_);
        break;
    case yw::KeyCode::D:
        steering_ = pressed ? 1.0f : (steering_ > 0.0f ? 0.0f : steering_);
        break;
    case yw::KeyCode::Space:
        handbrake_ = pressed;
        break;
    case yw::KeyCode::R:
        if (pressed && !event.repeat) resetCar();
        break;
    default:
        break;
    }
}

void PishtazApplication::updateTouchControls() noexcept {
    leftTouchPressed_ = false;
    rightTouchPressed_ = false;
    gasTouchPressed_ = false;
    brakeTouchPressed_ = false;

    const auto inside = [](const TouchState& touch, float x, float y,
        float halfWidth, float halfHeight) {
        return std::abs(touch.x - x) <= halfWidth &&
            std::abs(touch.y - y) <= halfHeight;
    };

    // Two compact steering paddles on the left; brake and accelerator pedals
    // are separated on the right. Hit regions are deliberately larger than
    // the visible plates for comfortable touch operation.
    for (const auto& [fingerId, touch] : activeTouches_) {
        (void)fingerId;
        leftTouchPressed_ = leftTouchPressed_ ||
            inside(touch, 0.095f, 0.84f, 0.055f, 0.13f);
        rightTouchPressed_ = rightTouchPressed_ ||
            inside(touch, 0.235f, 0.84f, 0.055f, 0.13f);
        brakeTouchPressed_ = brakeTouchPressed_ ||
            inside(touch, 0.765f, 0.84f, 0.055f, 0.13f);
        gasTouchPressed_ = gasTouchPressed_ ||
            inside(touch, 0.905f, 0.84f, 0.055f, 0.13f);
    }

    // SDL finger coordinates are normalized, so the controls scale with every phone resolution.
    const int left = leftTouchPressed_ ? 1 : 0;
    const int right = rightTouchPressed_ ? 1 : 0;
    steering_ = static_cast<float>(right - left);
    throttle_ = gasTouchPressed_ ? 1.0f : 0.0f;
    brake_ = brakeTouchPressed_ ? 1.0f : 0.0f;
}

void PishtazApplication::updateVehiclePhysics(float deltaTime) noexcept {
    if (carBodyId_ == 0 || !physics_.isInitialized()) return;
    yw::GameObject3D* chassis = physicsWorld_.find(carBodyId_);
    if (chassis == nullptr) return;

    const float yaw = chassis->transform.rotation.y;
    const yw::Vec3 forward{std::sin(yaw), 0.0f, std::cos(yaw)};
    const yw::Vec3 velocity = chassis->body.linearVelocity;
    const float forwardSpeed = yw::dot(velocity, forward);

    // When the requested direction opposes the current motion, brake first.
    // Once nearly stopped, the automatic transmission can engage reverse.
    float appliedForward = throttle_;
    float appliedBrake = brake_;
    if (appliedForward * forwardSpeed < -0.55f) {
        appliedForward = 0.0f;
        appliedBrake = std::max(appliedBrake, 1.0f);
    }

    (void)physics_.setVehicleInput(
        carBodyId_, appliedForward, steering_, appliedBrake,
        handbrake_ ? 1.0f : 0.0f);
    physics_.step(physicsWorld_, deltaTime, 2);

    chassis = physicsWorld_.find(carBodyId_);
    if (chassis == nullptr) return;

    carPosition_ = chassis->transform.position;
    carRotation_ = chassis->transform.rotation;
    carYaw_ = carRotation_.y;
    const yw::Vec3 updatedForward{
        std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    speedMetersPerSecond_ = yw::dot(chassis->body.linearVelocity, updatedForward);
}

void PishtazApplication::onUpdate(
    float deltaTime, yw::ApplicationContext& context) {
    const float dt = std::clamp(deltaTime, 0.0f, kMaximumFrameDelta);
    if (dt <= 0.0f) return;

    skyTime_ += dt;
    physicsAccumulator_ = std::min(physicsAccumulator_ + dt, 3.0f * kFixedPhysicsStep);
    int physicsSteps = 0;
    while (physicsAccumulator_ >= kFixedPhysicsStep && physicsSteps < 3) {
        updateVehiclePhysics(kFixedPhysicsStep);
        physicsAccumulator_ -= kFixedPhysicsStep;
        ++physicsSteps;
    }

    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);
    updateCamera(width, height, dt);

    titleAccumulator_ += dt;
    if (titleAccumulator_ >= 0.25f) {
        titleAccumulator_ = 0.0f;
        const int kmh = static_cast<int>(
            std::round(std::abs(speedMetersPerSecond_) * 3.6f));
        context.setWindowTitle("Pishtaz | " + std::to_string(kmh) + " km/h");
    }
}

void PishtazApplication::updateCamera(
    int viewportWidth, int viewportHeight, float deltaTime) noexcept {
    const yw::Vec3 forward{std::sin(carYaw_), 0.0f, std::cos(carYaw_)};
    const yw::Vec3 worldUp{0.0f, 1.0f, 0.0f};
    const yw::Vec3 right{forward.z, 0.0f, -forward.x};
    const float speed = std::abs(speedMetersPerSecond_);
    const float speedBlend = std::clamp(speed / 34.0f, 0.0f, 1.0f);

    // Speed-sensitive chase camera: it pulls back and rises as speed builds,
    // moves slightly outward through a turn, and looks farther down the road.
    const float followDistance = 7.2f + speedBlend * 4.8f;
    const float followHeight = 3.0f + speedBlend * 1.25f;
    const yw::Vec3 desiredPosition = carPosition_ - forward * followDistance +
        right * (steering_ * (0.25f + speedBlend * 0.55f)) +
        worldUp * followHeight;
    const yw::Vec3 desiredTarget = carPosition_ + forward *
        (2.8f + speedBlend * 4.2f) + worldUp * 0.72f;

    // Exponential smoothing avoids a rigid camera while remaining frame-rate independent.
    const float cameraBlend = 1.0f - std::exp(-5.5f * std::max(deltaTime, 0.0f));
    if (!cameraInitialized_) {
        camera_.position = desiredPosition;
        camera_.target = desiredTarget;
        cameraInitialized_ = true;
    } else {
        camera_.position += (desiredPosition - camera_.position) * cameraBlend;
        camera_.target += (desiredTarget - camera_.target) * cameraBlend;
    }
    camera_.up = worldUp;
    camera_.up = {0.0f, 1.0f, 0.0f};

    const float aspect = (viewportWidth > 0 && viewportHeight > 0)
        ? static_cast<float>(viewportWidth) / static_cast<float>(viewportHeight)
        : (16.0f / 9.0f);
    camera_.aspectRatio = std::clamp(aspect, 1.0f, 2.7f);

    // Keep the horizontal field of view consistent on narrow and ultrawide phones.
    const float baseVerticalFov = 0.94f + speedBlend * 0.13f;
    const float baseAspect = 16.0f / 9.0f;
    const float adjustedVerticalFov = 2.0f * std::atan(
        std::tan(baseVerticalFov * 0.5f) * baseAspect / camera_.aspectRatio);
    camera_.verticalFovRadians = std::clamp(adjustedVerticalFov, 0.82f, 1.36f);
    camera_.nearPlane = 0.05f;
    camera_.farPlane = 600.0f;
}

yw::renderer::Camera3D PishtazApplication::getCamera() const {
    return camera_;
}

void PishtazApplication::drawPart(
    yw::renderer::Renderer3D& renderer,
    const Part& part,
    const yw::Vec3& position,
    const yw::Vec3& rotation) const noexcept {
    yw::Transform3D transform;
    transform.position = position + rotateLocal(part.offset, rotation);
    transform.rotation = rotation + part.rotation;
    transform.scale = part.scale;
    renderer.drawMesh(cubeMesh_, transform, part.material);
}

void PishtazApplication::drawTouchButton(
    yw::renderer::Renderer3D& renderer,
    float centerX, float centerY,
    float radiusX, float radiusY,
    float arrowRotation,
    const yw::Vec3& color,
    bool pressed) const noexcept {
    const yw::Vec3 forward = (camera_.target - camera_.position).normalized();
    const yw::Vec3 worldUp{0.0f, 1.0f, 0.0f};
    const yw::Vec3 right = yw::cross(worldUp, forward).normalized();
    const yw::Vec3 up = yw::cross(forward, right).normalized();

    const float distance = 3.1f;
    const float halfHeight = std::tan(camera_.verticalFovRadians * 0.5f) * distance;
    const float halfWidth = halfHeight * camera_.aspectRatio;
    const float ndcX = centerX * 2.0f - 1.0f;
    const float ndcY = 1.0f - centerY * 2.0f;
    const float buttonWidth = halfWidth * radiusX * 4.0f;
    const float buttonHeight = halfHeight * radiusY * 4.0f;
    const float cameraYaw = std::atan2(forward.x, forward.z);
    const float cameraPitch = -std::asin(std::clamp(forward.y, -1.0f, 1.0f));
    const yw::Vec3 center = camera_.position + forward * distance +
        right * (ndcX * halfWidth) + up * (ndcY * halfHeight);

    yw::Transform3D button;
    button.position = center;
    button.rotation = {cameraPitch, cameraYaw, 0.0f};
    button.scale = {buttonWidth, buttonHeight, 0.12f};
    const yw::Vec3 inactiveColor = color * 0.68f;
    const auto sprite = pressed ? touchButtonPressedTexture_ : touchButtonNormalTexture_;
    if (sprite != 0) {
        renderer.drawTexturedMeshOverlay(hudPanelMesh_, button, sprite,
            pressed ? yw::Vec3{1.0f, 1.0f, 1.0f} : yw::Vec3{0.86f, 0.91f, 1.0f});
    } else {
        renderer.drawMeshOverlay(
            hudPanelMesh_, button, material(pressed ? color : inactiveColor, 0.72f, 0.05f));
    }

    if (arrowRotation > 10.0f) {
        // Accelerator/brake controls use a metal pedal face with anti-slip ribs,
        // rather than a decorative arrow placed on top of a generic round button.
        yw::Transform3D pedal;
        pedal.position = center - forward * 0.075f;
        pedal.rotation = {cameraPitch, cameraYaw, 0.0f};
        pedal.scale = {buttonWidth * 0.43f, buttonHeight * 0.70f, 0.035f};
        renderer.drawMeshOverlay(
            hudPanelMesh_, pedal, material({0.075f, 0.085f, 0.095f}, 0.42f, 0.58f));
        for (int rib = 0; rib < 4; ++rib) {
            const float offset = (static_cast<float>(rib) - 1.5f) * buttonHeight * 0.115f;
            yw::Transform3D grip;
            grip.position = center - forward * 0.045f + up * offset;
            grip.rotation = {cameraPitch, cameraYaw, 0.0f};
            grip.scale = {buttonWidth * 0.29f, buttonHeight * 0.035f, 0.025f};
            renderer.drawMeshOverlay(
                cubeMesh_, grip, material({0.48f, 0.52f, 0.56f}, 0.32f, 0.72f));
        }
    } else {
        yw::Transform3D arrow;
        arrow.position = center - forward * 0.075f;
        arrow.rotation = {cameraPitch, cameraYaw, arrowRotation};
        arrow.scale = {buttonWidth * 0.48f, buttonHeight * 0.56f, 0.035f};
        renderer.drawMeshOverlay(
            arrowMesh_, arrow, material({0.94f, 0.96f, 1.0f}, 0.48f, 0.0f));
    }
}

void PishtazApplication::drawTouchControls(
    yw::renderer::Renderer3D& renderer) const noexcept {
#if defined(__ANDROID__)
    // All hit areas and visuals share normalized coordinates, independent of DPI/resolution.
    drawTouchButton(renderer, 0.095f, 0.84f, 0.030f, 0.082f,
        kPi * 0.5f, {0.12f, 0.35f, 0.66f}, leftTouchPressed_);
    drawTouchButton(renderer, 0.235f, 0.84f, 0.030f, 0.082f,
        -kPi * 0.5f, {0.12f, 0.35f, 0.66f}, rightTouchPressed_);
    drawTouchButton(renderer, 0.765f, 0.84f, 0.030f, 0.082f,
        99.0f, {0.72f, 0.22f, 0.10f}, brakeTouchPressed_);
    drawTouchButton(renderer, 0.905f, 0.84f, 0.030f, 0.082f,
        99.0f, {0.12f, 0.55f, 0.26f}, gasTouchPressed_);
#else
    (void)renderer;
#endif
}

void PishtazApplication::onRender(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    renderer.drawSky(skyTime_, {0.22f, 0.72f, -0.65f});

    // Real CC0 PBR maps drive the road, terrain, building facades and sidewalks.
    yw::Transform3D ground;
    ground.position = {0.0f, -0.055f, 165.0f};
    ground.scale = {120.0f, 1.0f, 390.0f};
    if (hasPbrTextureSet(groundTextures_)) {
        renderer.drawPbrTexturedMesh(groundSurfaceMesh_, ground,
            material({1.0f, 1.0f, 1.0f}, 0.98f), groundTextures_);
    } else {
        renderer.drawMesh(planeMesh_, ground, material({0.12f, 0.27f, 0.13f}, 1.0f));
    }

    yw::Transform3D road;
    road.position = {0.0f, -0.02f, 165.0f};
    road.scale = {12.0f, 1.0f, 390.0f};
    if (hasPbrTextureSet(roadTextures_)) {
        renderer.drawPbrTexturedMesh(roadSurfaceMesh_, road,
            material({1.0f, 1.0f, 1.0f}, 0.92f), roadTextures_);
    } else {
        renderer.drawMesh(planeMesh_, road, material({0.075f, 0.082f, 0.09f}, 0.96f));
    }

    const auto sidewalkMaterial = material({0.34f, 0.35f, 0.36f}, 0.96f);
    const auto curbMaterial = material({0.63f, 0.62f, 0.56f}, 0.9f);
    for (const float side : {-1.0f, 1.0f}) {
        yw::Transform3D sidewalk;
        sidewalk.position = {side * 7.85f, -0.012f, 165.0f};
        sidewalk.scale = {1.75f, 0.035f, 390.0f};
        if (hasPbrTextureSet(sidewalkTextures_)) {
            renderer.drawPbrTexturedMesh(sidewalkSurfaceMesh_, sidewalk,
                material({1.0f, 1.0f, 1.0f}, 0.92f), sidewalkTextures_);
        } else {
            renderer.drawMesh(planeMesh_, sidewalk, sidewalkMaterial);
        }
        yw::Transform3D curb;
        curb.position = {side * 6.82f, 0.055f, 165.0f};
        curb.scale = {0.18f, 0.12f, 390.0f};
        renderer.drawMesh(cubeMesh_, curb, curbMaterial);
    }
    for (const SceneProp& prop : cityProps_) {
        if (prop.texturedBuilding && hasPbrTextureSet(buildingTextures_)) {
            const float tilingU = std::max(1.0f, prop.transform.scale.x / 2.2f);
            const float tilingV = std::max(1.0f, prop.transform.scale.y / 2.2f);
            renderer.drawPbrTexturedMesh(cubeMesh_, prop.transform,
                material({1.0f, 1.0f, 1.0f}, 0.88f),
                buildingTextures_, tilingU, tilingV);
        } else {
            renderer.drawMesh(prop.sphere ? sphereMesh_ : cubeMesh_,
                prop.transform, prop.material);
        }
    }

    for (const WorldModelInstance& instance : worldModelInstances_) {
        renderer.drawMesh(instance.mesh, instance.transform, instance.material);
    }

    const auto white = material({0.90f, 0.89f, 0.79f}, 0.9f);
    for (const auto& marking : roadMarkings_) {
        renderer.drawMesh(cubeMesh_, marking, white);
    }

    const auto barrierColor = material({0.34f, 0.37f, 0.40f}, 0.86f);
    for (const auto& barrier : barriers_) {
        renderer.drawMesh(cubeMesh_, barrier, barrierColor);
    }

    if (!vehicleModelParts_.empty()) {
        yw::Transform3D vehicleTransform;
        vehicleTransform.position = carPosition_;
        vehicleTransform.rotation = carRotation_;
        vehicleTransform.scale = {2.35f, 2.1f, 3.2f};
        for (const RuntimeModelPart& part : vehicleModelParts_) {
            if (part.paintedBody && hasPbrTextureSet(carPaintTextures_)) {
                renderer.drawPbrTexturedMesh(part.mesh, vehicleTransform,
                    part.material, carPaintTextures_, 2.0f, 2.0f);
            } else {
                renderer.drawMesh(part.mesh, vehicleTransform, part.material);
            }
        }
    } else {
        for (const Part& part : carParts_)
            drawPart(renderer, part, carPosition_, carRotation_);
    }

    // Keep the live Jolt suspension and wheel visuals for the procedural fallback.
    const auto tire = material({0.025f, 0.028f, 0.032f}, 0.98f);
    if (vehicleModelParts_.empty()) for (std::size_t wheelIndex = 0; wheelIndex < 4; ++wheelIndex) {
        yw::VehicleWheelState3D wheelState;
        if (!physics_.getVehicleWheelState(carBodyId_, wheelIndex, wheelState)) continue;
        // The spring is a separate rendered component following the live
        // Jolt suspension travel; the tire remains its own independently
        // steered and rotating visual mesh.
        const float side = (wheelIndex == 0 || wheelIndex == 2) ? 1.0f : -1.0f;
        const float axleZ = wheelIndex < 2 ? 1.27f : -1.27f;
        const yw::Vec3 springAnchor = carPosition_ +
            rotateLocal({side * 0.74f, -0.28f, axleZ}, carRotation_);
        yw::Transform3D spring;
        spring.position = (springAnchor + wheelState.transform.position) * 0.5f;
        spring.rotation = carRotation_;
        spring.scale = {1.0f, std::clamp(
            (springAnchor - wheelState.transform.position).length(), 0.22f, 0.72f), 1.0f};
        renderer.drawMesh(suspensionSpringMesh_, spring,
            material({0.36f, 0.39f, 0.42f}, 0.34f, 0.76f));

        yw::Transform3D wheel = wheelState.transform;
        wheel.scale = {0.21f, 0.64f, 0.64f};
        renderer.drawMesh(wheelMesh_, wheel, tire);
        yw::Transform3D rim = wheel;
        rim.scale = {0.225f, 0.34f, 0.34f};
        renderer.drawMesh(wheelMesh_, rim, material({0.42f, 0.45f, 0.48f}, 0.28f, 0.82f));
    }

    drawTouchControls(renderer);
}

void PishtazApplication::onShutdown(yw::ApplicationContext& context) {
    physics_.shutdown();
    physicsWorld_.clear();

    auto& renderer = context.renderer();
    if (cubeMesh_ != 0) renderer.destroyMesh(cubeMesh_);
    if (planeMesh_ != 0) renderer.destroyMesh(planeMesh_);
    if (roadSurfaceMesh_ != 0) renderer.destroyMesh(roadSurfaceMesh_);
    if (groundSurfaceMesh_ != 0) renderer.destroyMesh(groundSurfaceMesh_);
    if (sidewalkSurfaceMesh_ != 0) renderer.destroyMesh(sidewalkSurfaceMesh_);
    if (hudPanelMesh_ != 0) renderer.destroyMesh(hudPanelMesh_);
    if (wheelMesh_ != 0) renderer.destroyMesh(wheelMesh_);
    if (suspensionSpringMesh_ != 0) renderer.destroyMesh(suspensionSpringMesh_);
    if (arrowMesh_ != 0) renderer.destroyMesh(arrowMesh_);
    if (sphereMesh_ != 0) renderer.destroyMesh(sphereMesh_);
    if (touchButtonNormalTexture_ != 0) renderer.destroyUiTexture(touchButtonNormalTexture_);
    if (touchButtonPressedTexture_ != 0) renderer.destroyUiTexture(touchButtonPressedTexture_);
    const yw::renderer::TextureHandle worldTextures[] = {
        roadTextures_.baseColor, roadTextures_.normal,
        roadTextures_.roughness, roadTextures_.ambientOcclusion,
        groundTextures_.baseColor, groundTextures_.normal,
        groundTextures_.roughness, groundTextures_.ambientOcclusion,
        buildingTextures_.baseColor, buildingTextures_.normal,
        buildingTextures_.roughness, buildingTextures_.ambientOcclusion,
        sidewalkTextures_.baseColor, sidewalkTextures_.normal,
        sidewalkTextures_.roughness, sidewalkTextures_.ambientOcclusion,
        carPaintTextures_.baseColor, carPaintTextures_.normal,
        carPaintTextures_.roughness, carPaintTextures_.ambientOcclusion
    };
    for (const auto texture : worldTextures) {
        if (texture != 0) renderer.destroyUiTexture(texture);
    }
    roadTextures_ = {};
    groundTextures_ = {};
    buildingTextures_ = {};
    sidewalkTextures_ = {};
    carPaintTextures_ = {};
    touchButtonNormalTexture_ = touchButtonPressedTexture_ = 0;

    const auto destroyModelParts = [&](std::vector<RuntimeModelPart>& parts) {
        for (const RuntimeModelPart& part : parts)
            if (part.mesh != 0) renderer.destroyMesh(part.mesh);
        parts.clear();
    };
    destroyModelParts(vehicleModelParts_);
    destroyModelParts(treeModelParts_);
    destroyModelParts(lightPostModelParts_);
    destroyModelParts(billboardModelParts_);
    destroyModelParts(grandStandModelParts_);
    destroyModelParts(garageModelParts_);
    worldModelInstances_.clear();
    cubeMesh_ = planeMesh_ = roadSurfaceMesh_ = groundSurfaceMesh_ =
        sidewalkSurfaceMesh_ = hudPanelMesh_ = wheelMesh_ = suspensionSpringMesh_ =
        arrowMesh_ = sphereMesh_ = 0;
    carBodyId_ = 0;
}

} // namespace pishtaz
