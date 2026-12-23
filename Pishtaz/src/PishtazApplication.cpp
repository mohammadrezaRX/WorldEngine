#include "PishtazApplication.hpp"
#include "GlbModelLoader.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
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
    sidewalkTextures_ = loadPbrTextureSet(renderer, "Concrete034", 512, false);
    carPaintTextures_ = loadPbrTextureSet(renderer, "PaintedMetal004", 512, false);
    if (!hasPbrTextureSet(roadTextures_) || !hasPbrTextureSet(groundTextures_) ||
        !hasPbrTextureSet(sidewalkTextures_) || !hasPbrTextureSet(carPaintTextures_)) {
        std::cerr << "[Pishtaz] Required PBR texture maps are missing; "
                     "untextured world fallbacks are disabled.\n";
        return false;
    }

    const auto importModel = [&](const std::string& relativePath,
        std::vector<RuntimeModelPart>& destination, bool detectVehicleWheels = false) {
        std::vector<ImportedGlbPrimitive> imported;
        std::vector<ImportedGlbImage> embeddedImages;
        std::string error;
        if (!loadGlbModel(modelAssetPath(relativePath), imported, embeddedImages, error)) {
            std::cerr << "[Pishtaz] Model import failed (" << relativePath
                      << "): " << error << '\n';
            return false;
        }

        std::vector<yw::renderer::TextureHandle> imageHandles(embeddedImages.size(), 0);
        for (std::size_t i = 0; i < embeddedImages.size(); ++i) {
            const auto& image = embeddedImages[i];
            if (image.encodedBytes.empty()) continue;
            const auto texture = renderer.createWorldTextureFromMemory(
                image.encodedBytes.data(), image.encodedBytes.size(), 512);
            if (texture != 0) {
                imageHandles[i] = texture;
                importedTextures_.push_back(texture);
            } else {
                std::cerr << "[Pishtaz] Embedded image " << i << " in "
                          << relativePath << " could not be decoded ("
                          << image.mimeType << ").\n";
            }
        }

        std::size_t dynamicWheelParts = 0;
        for (const ImportedGlbPrimitive& primitive : imported) {
            auto mesh = primitive.mesh;
            yw::Vec3 minimum{
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()};
            yw::Vec3 maximum{
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest()};
            for (const auto& vertex : mesh.vertices) {
                minimum.x = std::min(minimum.x, vertex.position.x);
                minimum.y = std::min(minimum.y, vertex.position.y);
                minimum.z = std::min(minimum.z, vertex.position.z);
                maximum.x = std::max(maximum.x, vertex.position.x);
                maximum.y = std::max(maximum.y, vertex.position.y);
                maximum.z = std::max(maximum.z, vertex.position.z);
            }
            const yw::Vec3 extent = maximum - minimum;
            const yw::Vec3 center = (maximum + minimum) * 0.5f;
            const float radialRatio = std::min(extent.y, extent.z) /
                std::max(std::max(extent.y, extent.z), 0.0001f);
            const bool isWheel = detectVehicleWheels &&
                extent.x > 0.045f && extent.x < 0.19f &&
                extent.y > 0.12f && extent.y < 0.38f &&
                extent.z > 0.12f && extent.z < 0.38f &&
                radialRatio > 0.68f && std::abs(center.x) > 0.16f &&
                std::abs(center.z) > 0.24f && center.y < 0.25f;

            RuntimeModelPart part;
            part.material = primitive.material;
            if (primitive.baseColorImage >= 0 &&
                static_cast<std::size_t>(primitive.baseColorImage) < imageHandles.size()) {
                part.baseColorTexture = imageHandles[static_cast<std::size_t>(
                    primitive.baseColorImage)];
            }
            part.paintedBody = primitive.material.baseColor.x > 0.45f &&
                primitive.material.baseColor.y < 0.38f &&
                primitive.material.baseColor.z < 0.38f &&
                primitive.material.roughness > 0.18f &&
                primitive.material.metallic < 0.65f;

            if (isWheel) {
                part.wheelLocalCenter = center;
                const bool leftSide = center.x > 0.0f;
                const bool frontAxle = center.z > 0.0f;
                part.wheelIndex = frontAxle
                    ? (leftSide ? 0 : 1)
                    : (leftSide ? 2 : 3);
                for (auto& vertex : mesh.vertices) vertex.position = vertex.position - center;
                ++dynamicWheelParts;
            }

            part.mesh = renderer.createMesh(mesh);
            if (part.mesh == 0) {
                for (const RuntimeModelPart& existing : destination)
                    if (existing.mesh != 0) renderer.destroyMesh(existing.mesh);
                destination.clear();
                std::cerr << "[Pishtaz] GPU mesh creation failed for "
                          << relativePath << '\n';
                return false;
            }
            destination.push_back(part);
        }
        std::cout << "[Pishtaz] Imported " << destination.size()
                  << " GLB primitives and " << embeddedImages.size()
                  << " embedded images from " << relativePath
                  << "; dynamic wheel meshes=" << dynamicWheelParts << '\n';
        return !destination.empty();
    };

    const bool vehicleLoaded = importModel("Vehicles/race-car-red.glb", vehicleModelParts_, true);
    const bool treesLoaded = importModel("Environment/tree-large.glb", treeModelParts_);
    const bool lightsLoaded = importModel("Environment/light-post-modern.glb", lightPostModelParts_);
    const bool billboardsLoaded = importModel("Environment/billboard-low.glb", billboardModelParts_);
    const bool grandStandLoaded = importModel("Environment/grand-stand.glb", grandStandModelParts_);
    const bool garageLoaded = importModel("Environment/pits-garage.glb", garageModelParts_);
    const bool bannerGreenLoaded = importModel("Environment/banner-tower-green.glb", bannerTowerGreenModelParts_);
    const bool bannerRedLoaded = importModel("Environment/banner-tower-red.glb", bannerTowerRedModelParts_);
    const bool barrierLoaded = importModel("Environment/barrier-wall.glb", barrierWallModelParts_);
    const bool fenceLoaded = importModel("Environment/fence-straight.glb", fenceModelParts_);
    const bool awningLoaded = importModel("Environment/grand-stand-awning.glb", grandStandAwningModelParts_);
    const bool coveredStandLoaded = importModel("Environment/grand-stand-covered.glb", grandStandCoveredModelParts_);
    const bool officeRoofLoaded = importModel("Environment/pits-office-roof.glb", pitsOfficeRoofModelParts_);
    const bool tentLongLoaded = importModel("Environment/tent-long.glb", tentLongModelParts_);
    const bool tentLoaded = importModel("Environment/tent.glb", tentModelParts_);
    const bool pineLoaded = importModel("Environment/tree-pine.glb", treePineModelParts_);
    const bool smallTreeLoaded = importModel("Environment/tree-small.glb", treeSmallModelParts_);
    const bool roadCornerLoaded = importModel("Environment/road-corner-large.glb", roadCornerModelParts_);
    if (!vehicleLoaded || !treesLoaded || !lightsLoaded || !billboardsLoaded ||
        !grandStandLoaded || !garageLoaded || !bannerGreenLoaded || !bannerRedLoaded ||
        !barrierLoaded || !fenceLoaded || !awningLoaded || !coveredStandLoaded ||
        !officeRoofLoaded || !tentLongLoaded || !tentLoaded || !pineLoaded ||
        !smallTreeLoaded || !roadCornerLoaded) {
        std::cerr << "[Pishtaz] A required imported vehicle/environment model is missing; "
                     "procedural visual fallback is disabled.\n";
        return false;
    }
    const auto wheelPartCount = std::count_if(vehicleModelParts_.begin(),
        vehicleModelParts_.end(), [](const RuntimeModelPart& part) {
            return part.wheelIndex >= 0;
        });
    if (wheelPartCount < 4) {
        std::cerr << "[Pishtaz] Warning: fewer than four separate wheel meshes were detected; "
                     "the imported car wheels may remain static.\n";
    }

    std::cout << "[Pishtaz] PBR texture sets: road=" << hasPbrTextureSet(roadTextures_)
              << ", ground=" << hasPbrTextureSet(groundTextures_)
              << ", buildings=" << hasPbrTextureSet(buildingTextures_)
              << ", sidewalks=" << hasPbrTextureSet(sidewalkTextures_) << '\n';

    roadMarkings_.clear();
    barriers_.clear();
    cityProps_.clear();
    worldModelInstances_.clear();

    const auto addImportedInstances = [&](const std::vector<RuntimeModelPart>& parts,
        yw::Vec3 position, yw::Vec3 scale, yw::Vec3 rotation = yw::Vec3{}) {
        for (const RuntimeModelPart& part : parts) {
            WorldModelInstance instance;
            instance.mesh = part.mesh;
            instance.material = part.material;
            instance.baseColorTexture = part.baseColorTexture;
            instance.transform.position = position;
            instance.transform.scale = scale;
            instance.transform.rotation = rotation;
            worldModelInstances_.push_back(instance);
        }
    };

    // Assemble a varied imported racing venue: service buildings, stands, tents,
    // tree species, barriers, fences, signs and track-side architectural pieces.
    for (int i = 0; i < 15; ++i) {
        const float z = -24.0f + static_cast<float>(i) * 25.0f;
        const float side = (i % 2 == 0) ? -1.0f : 1.0f;
        if (i % 5 == 0) {
            addImportedInstances(garageModelParts_, {side * 16.0f, 0.0f, z}, {7.0f, 7.0f, 7.0f});
            addImportedInstances(pitsOfficeRoofModelParts_, {-side * 16.0f, 0.0f, z}, {6.0f, 6.0f, 6.0f});
        } else if (i % 5 == 1) {
            addImportedInstances(treePineModelParts_, {side * 12.0f, 0.0f, z}, {5.0f, 5.0f, 5.0f});
            addImportedInstances(treeModelParts_, {-side * 12.0f, 0.0f, z}, {4.5f, 4.5f, 4.5f});
        } else if (i % 5 == 2) {
            addImportedInstances(tentLongModelParts_, {side * 14.0f, 0.0f, z}, {7.0f, 7.0f, 7.0f});
            addImportedInstances(tentModelParts_, {-side * 14.0f, 0.0f, z}, {5.0f, 5.0f, 5.0f});
        } else if (i % 5 == 3) {
            addImportedInstances(treeSmallModelParts_, {side * 11.0f, 0.0f, z}, {4.0f, 4.0f, 4.0f});
            addImportedInstances(lightPostModelParts_, {-side * 8.35f, 0.0f, z}, {6.0f, 6.0f, 6.0f});
        } else {
            addImportedInstances(fenceModelParts_, {side * 9.0f, 0.0f, z}, {10.0f, 10.0f, 10.0f});
            addImportedInstances(barrierWallModelParts_, {-side * 8.0f, 0.0f, z}, {8.0f, 8.0f, 8.0f});
        }
    }

    for (int i = 0; i < 5; ++i) {
        const float z = 12.0f + static_cast<float>(i) * 58.0f;
        for (const float side : {-1.0f, 1.0f}) {
            addImportedInstances(billboardModelParts_,
                {side * 9.3f, 1.6f, z}, {3.0f, 3.0f, 3.0f},
                {0.0f, side > 0.0f ? -kPi * 0.5f : kPi * 0.5f, 0.0f});
            addImportedInstances(side > 0.0f ? bannerTowerGreenModelParts_ : bannerTowerRedModelParts_,
                {side * 18.0f, 0.0f, z + 18.0f}, {6.0f, 6.0f, 6.0f});
        }
    }
    addImportedInstances(grandStandModelParts_, {-14.0f, 0.0f, 132.0f}, {8.0f, 8.0f, 8.0f});
    addImportedInstances(grandStandCoveredModelParts_, {14.0f, 0.0f, 132.0f}, {8.0f, 8.0f, 8.0f});
    addImportedInstances(grandStandAwningModelParts_, {-14.0f, 0.0f, 190.0f}, {8.0f, 8.0f, 8.0f});
    addImportedInstances(roadCornerModelParts_, {0.0f, 0.0f, 248.0f}, {12.0f, 1.0f, 12.0f});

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

    // Collision geometry is physics-only; it is never submitted to the renderer.
    yw::Transform3D groundTransform;
    groundTransform.position = {0.0f, -0.5f, 180.0f};
    auto& ground = physicsWorld_.createObject(
        "Ground Collider", cubeMesh_, groundTransform, material({0.0f, 0.0f, 0.0f}));
    ground.collider = yw::Collider3D::makeBox({80.0f, 0.5f, 245.0f});
    ground.body.isStatic = true;
    ground.body.friction = 0.95f;
    if (!physics_.createBody(ground)) return false;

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

    return physics_.bodyCount() == 2U;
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

    // All visible ground surfaces use the installed CC0 PBR texture sets.
    yw::Transform3D ground;
    ground.position = {0.0f, -0.055f, 165.0f};
    ground.scale = {120.0f, 1.0f, 390.0f};
    renderer.drawPbrTexturedMesh(groundSurfaceMesh_, ground,
        material({1.0f, 1.0f, 1.0f}, 0.98f), groundTextures_);

    yw::Transform3D road;
    road.position = {0.0f, -0.02f, 165.0f};
    road.scale = {12.0f, 1.0f, 390.0f};
    renderer.drawPbrTexturedMesh(roadSurfaceMesh_, road,
        material({1.0f, 1.0f, 1.0f}, 0.92f), roadTextures_);

    for (const float side : {-1.0f, 1.0f}) {
        yw::Transform3D sidewalk;
        sidewalk.position = {side * 7.85f, -0.012f, 165.0f};
        sidewalk.scale = {1.75f, 0.035f, 390.0f};
        renderer.drawPbrTexturedMesh(sidewalkSurfaceMesh_, sidewalk,
            material({1.0f, 1.0f, 1.0f}, 0.92f), sidewalkTextures_);
    }

    for (const WorldModelInstance& instance : worldModelInstances_) {
        if (instance.baseColorTexture != 0) {
            yw::renderer::PbrTextureSet3D textures{
                instance.baseColorTexture, carPaintTextures_.normal,
                carPaintTextures_.roughness, 0};
            renderer.drawPbrTexturedMesh(instance.mesh, instance.transform,
                instance.material, textures);
        } else {
            renderer.drawMesh(instance.mesh, instance.transform, instance.material);
        }
    }

    yw::Transform3D vehicleTransform;
    vehicleTransform.position = carPosition_;
    vehicleTransform.rotation = carRotation_;
    vehicleTransform.scale = {2.35f, 2.1f, 3.2f};
    for (const RuntimeModelPart& part : vehicleModelParts_) {
        if (part.wheelIndex >= 0) {
            yw::VehicleWheelState3D wheelState;
            if (!physics_.getVehicleWheelState(carBodyId_,
                    static_cast<std::size_t>(part.wheelIndex), wheelState)) continue;
            yw::Transform3D wheelTransform = wheelState.transform;
            wheelTransform.scale = {2.35f, 2.35f, 2.35f};
            renderer.drawMesh(part.mesh, wheelTransform, part.material);
        } else if (part.baseColorTexture != 0) {
            yw::renderer::PbrTextureSet3D textures{
                part.baseColorTexture, carPaintTextures_.normal,
                carPaintTextures_.roughness, 0};
            renderer.drawPbrTexturedMesh(part.mesh, vehicleTransform,
                part.material, textures);
        } else if (part.paintedBody) {
            renderer.drawPbrTexturedMesh(part.mesh, vehicleTransform,
                part.material, carPaintTextures_, 2.0f, 2.0f);
        } else {
            renderer.drawMesh(part.mesh, vehicleTransform, part.material);
        }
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
    destroyModelParts(bannerTowerGreenModelParts_);
    destroyModelParts(bannerTowerRedModelParts_);
    destroyModelParts(barrierWallModelParts_);
    destroyModelParts(fenceModelParts_);
    destroyModelParts(grandStandAwningModelParts_);
    destroyModelParts(grandStandCoveredModelParts_);
    destroyModelParts(pitsOfficeRoofModelParts_);
    destroyModelParts(tentLongModelParts_);
    destroyModelParts(tentModelParts_);
    destroyModelParts(treePineModelParts_);
    destroyModelParts(treeSmallModelParts_);
    destroyModelParts(roadCornerModelParts_);
    for (const auto texture : importedTextures_) {
        if (texture != 0) renderer.destroyUiTexture(texture);
    }
    importedTextures_.clear();
    worldModelInstances_.clear();
    cubeMesh_ = planeMesh_ = roadSurfaceMesh_ = groundSurfaceMesh_ =
        sidewalkSurfaceMesh_ = hudPanelMesh_ = wheelMesh_ = suspensionSpringMesh_ =
        arrowMesh_ = sphereMesh_ = 0;
    carBodyId_ = 0;
}

} // namespace pishtaz
