#include "PishtazApplication.hpp"
#include "GlbModelLoader.hpp"

#include <SDL3/SDL.h>

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <utility>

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

#if !defined(__ANDROID__)
std::string desktopAssetRoot(const char* relativeRoot) {
    const char* basePath = SDL_GetBasePath();
    std::string root = basePath != nullptr ? basePath : "";
    if (!root.empty() && root.back() != '/' && root.back() != '\\')
        root.push_back('/');
    root += relativeRoot;
    return root;
}
#endif

std::string textureAssetPath(const std::string& pack, const std::string& fileName) {
#if defined(__ANDROID__)
    return "PishtazTextures/" + pack + "/" + fileName;
#else
    return desktopAssetRoot(PISHTAZ_TEXTURE_ASSET_DIR) + "/" + pack + "/" + fileName;
#endif
}

std::string modelAssetPath(const std::string& relativePath) {
#if defined(__ANDROID__)
    return "PishtazModels/" + relativePath;
#else
    return desktopAssetRoot(PISHTAZ_MODEL_ASSET_DIR) + "/" + relativePath;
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

bool hasPbrTextureSet(const yw::renderer::PbrTextureSet3D& textures,
    bool requireAmbientOcclusion = false) noexcept {
    return textures.baseColor != 0 && textures.normal != 0 &&
        textures.roughness != 0 &&
        (!requireAmbientOcclusion || textures.ambientOcclusion != 0);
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
    roadSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(12.0f, 390.0f));
    groundSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(85.7f, 278.6f));
    sidewalkSurfaceMesh_ = renderer.createMesh(makeTiledPlaneMesh(1.6f, 354.0f));
    hudPanelMesh_ = renderer.createMesh(makeHudPanelMesh());
    wheelMesh_ = renderer.createMesh(makeWheelMesh());
    suspensionSpringMesh_ = renderer.createMesh(makeSuspensionSpringMesh());
    arrowMesh_ = renderer.createMesh(makeArrowMesh());
    if (cubeMesh_ == 0 || planeMesh_ == 0 || roadSurfaceMesh_ == 0 ||
        groundSurfaceMesh_ == 0 || sidewalkSurfaceMesh_ == 0 || hudPanelMesh_ == 0 ||
        wheelMesh_ == 0 || suspensionSpringMesh_ == 0 || arrowMesh_ == 0) return false;

#if defined(__ANDROID__)
    const std::string uiRoot = "PishtazUI/PNG/Blue/Default/";
#else
    const std::string uiRoot = desktopAssetRoot(PISHTAZ_UI_ASSET_DIR) + "/PNG/Blue/Default/";
#endif
    touchButtonNormalTexture_ = renderer.createUiTexture(uiRoot + "button_rectangle_depth_flat.png");
    touchButtonPressedTexture_ = renderer.createUiTexture(uiRoot + "button_rectangle_depth_gloss.png");

    roadTextures_ = loadPbrTextureSet(renderer, "Asphalt033", 1024, true);
    groundTextures_ = loadPbrTextureSet(renderer, "Grass001", 512, true);
    sidewalkTextures_ = loadPbrTextureSet(renderer, "Concrete034", 512, false);
    if (!hasPbrTextureSet(roadTextures_, true) ||
        !hasPbrTextureSet(groundTextures_, true)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET FAILED] Required road or ground PBR texture is missing.");
        return false;
    }
    if (!hasPbrTextureSet(sidewalkTextures_)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Sidewalk mesh will not be drawn because its own PBR texture failed to load.");
    }
    if (touchButtonNormalTexture_ == 0 || touchButtonPressedTexture_ == 0) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET FAILED] Required touch-control UI texture is missing.");
        return false;
    }

    const auto normalizeVehicleGeometry = [](std::vector<ImportedGlbPrimitive>& primitives) {
        yw::Vec3 minimum{1.0e9f, 1.0e9f, 1.0e9f};
        yw::Vec3 maximum{-1.0e9f, -1.0e9f, -1.0e9f};
        bool foundVertex = false;
        for (const ImportedGlbPrimitive& primitive : primitives) {
            for (const auto& vertex : primitive.mesh.vertices) {
                minimum.x = std::min(minimum.x, vertex.position.x);
                minimum.y = std::min(minimum.y, vertex.position.y);
                minimum.z = std::min(minimum.z, vertex.position.z);
                maximum.x = std::max(maximum.x, vertex.position.x);
                maximum.y = std::max(maximum.y, vertex.position.y);
                maximum.z = std::max(maximum.z, vertex.position.z);
                foundVertex = true;
            }
        }
        if (!foundVertex) return;
        const yw::Vec3 extent = maximum - minimum;
        const float fitScale = std::min({
            1.82f / std::max(extent.x, 0.001f),
            1.48f / std::max(extent.y, 0.001f),
            4.30f / std::max(extent.z, 0.001f)
        });
        const yw::Vec3 center = (minimum + maximum) * 0.5f;
        for (ImportedGlbPrimitive& primitive : primitives) {
            for (auto& vertex : primitive.mesh.vertices)
                vertex.position = (vertex.position - center) * fitScale;
        }
    };

    const auto importModel = [&](const std::string& relativePath,
        std::vector<RuntimeModelPart>& destination, bool vehicleModel = false) {
        std::vector<ImportedGlbPrimitive> imported;
        std::vector<ImportedGlbImage> modelImages;
        std::string error;
        if (!loadGlbModel(modelAssetPath(relativePath), imported, modelImages, error)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                "[Pishtaz][GLB FAILED] %s | %s", relativePath.c_str(), error.c_str());
            return false;
        }
        if (vehicleModel) normalizeVehicleGeometry(imported);

        std::vector<yw::renderer::TextureHandle> imageHandles(modelImages.size(), 0);
        std::vector<yw::renderer::TextureHandle> pendingTextures;
        const auto releasePendingTextures = [&]() {
            for (const auto texture : pendingTextures)
                if (texture != 0) renderer.destroyUiTexture(texture);
            pendingTextures.clear();
        };

        // Every image declared by the model must decode and reach the GPU.
        // Never keep a partially textured model alive.
        for (std::size_t i = 0; i < modelImages.size(); ++i) {
            const ImportedGlbImage& image = modelImages[i];
            if (image.encodedBytes.empty()) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "[Pishtaz][GLB IMAGE FAILED] %s image %zu is empty.",
                    relativePath.c_str(), i);
                releasePendingTextures();
                return false;
            }
            const auto texture = renderer.createWorldTextureFromMemory(
                image.encodedBytes.data(), image.encodedBytes.size(), 1024);
            if (texture == 0) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "[Pishtaz][GLB IMAGE FAILED] %s image %zu failed GPU upload (mime=%s, bytes=%zu).",
                    relativePath.c_str(), i, image.mimeType.c_str(), image.encodedBytes.size());
                releasePendingTextures();
                return false;
            }
            imageHandles[i] = texture;
            pendingTextures.push_back(texture);
        }

        const auto resolveImage = [&](std::int32_t imageIndex,
            yw::renderer::TextureHandle& handle) {
            if (imageIndex == -1) return true;
            if (imageIndex < 0 ||
                static_cast<std::size_t>(imageIndex) >= imageHandles.size()) return false;
            handle = imageHandles[static_cast<std::size_t>(imageIndex)];
            return handle != 0;
        };

        std::vector<RuntimeModelPart> pendingParts;
        pendingParts.reserve(imported.size());
        bool vehicleHasBaseColorTexture = false;
        for (const ImportedGlbPrimitive& primitive : imported) {
            RuntimeModelPart part;
            if (!resolveImage(primitive.baseColorImage, part.textures.baseColor) ||
                !resolveImage(primitive.normalImage, part.textures.normal) ||
                !resolveImage(primitive.metallicRoughnessImage,
                    part.textures.metallicRoughness) ||
                !resolveImage(primitive.occlusionImage,
                    part.textures.ambientOcclusion) ||
                !resolveImage(primitive.emissiveImage,
                    part.textures.emissive)) {
                for (const RuntimeModelPart& created : pendingParts)
                    if (created.mesh != 0) renderer.destroyMesh(created.mesh);
                releasePendingTextures();
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "[Pishtaz][GLB MATERIAL FAILED] %s has an unresolved referenced texture.",
                    relativePath.c_str());
                return false;
            }

            // A vehicle must contain its own painted/base-color map, but
            // textureless glass, chrome or trim primitives keep their authored
            // glTF material factors instead of borrowing another texture.
            vehicleHasBaseColorTexture = vehicleHasBaseColorTexture ||
                part.textures.baseColor != 0;

            part.mesh = renderer.createMesh(primitive.mesh);
            if (part.mesh == 0) {
                for (const RuntimeModelPart& created : pendingParts)
                    if (created.mesh != 0) renderer.destroyMesh(created.mesh);
                releasePendingTextures();
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "[Pishtaz][GLB MESH FAILED] Could not upload mesh for %s.",
                    relativePath.c_str());
                return false;
            }
            part.material = primitive.material;
            pendingParts.push_back(part);
        }
        if (vehicleModel && !vehicleHasBaseColorTexture) {
            for (const RuntimeModelPart& created : pendingParts)
                if (created.mesh != 0) renderer.destroyMesh(created.mesh);
            releasePendingTextures();
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                "[Pishtaz][GLB MATERIAL FAILED] Vehicle %s has no base-color image.",
                relativePath.c_str());
            return false;
        }

        destination = std::move(pendingParts);
        importedTextures_.insert(
            importedTextures_.end(), pendingTextures.begin(), pendingTextures.end());
        SDL_Log("[Pishtaz][GLB OK] %s | primitives=%zu | image-files=%zu | GPU-textures=%zu",
            relativePath.c_str(), destination.size(), modelImages.size(), pendingTextures.size());
        return !destination.empty();
    };

    if (!importModel("Vehicles/GenericCC0/beige-sedan.glb", vehicleModelParts_, true)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz] Selected player vehicle failed strict model/material loading.");
        return false;
    }

    const std::array<std::string, 5> parkedVehiclePaths{{
        "Vehicles/GenericCC0/white-sedan.glb",
        "Vehicles/GenericCC0/gray-station-wagon.glb",
        "Vehicles/GenericCC0/red-sedan.glb",
        "Vehicles/GenericCC0/yellow-sedan.glb",
        "Vehicles/GenericCC0/orange-sedan.glb"
    }};
    parkedVehicleModelParts_.resize(parkedVehiclePaths.size());
    for (std::size_t i = 0; i < parkedVehiclePaths.size(); ++i) {
        if (!importModel(parkedVehiclePaths[i], parkedVehicleModelParts_[i], true)) {
            // The failed car is omitted completely. Never replace it with a
            // different model or a generated primitive.
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                "[Pishtaz][ASSET OMITTED] Parked vehicle removed: %s",
                parkedVehiclePaths[i].c_str());
        }
    }

    if (!importModel("Environment/tree-large.glb", treeModelParts_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Tree model removed; its GLB or texture failed.");
    if (!importModel("Environment/light-post-modern.glb", lightPostModelParts_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Light-post model removed; its GLB or texture failed.");
    if (!importModel("Environment/billboard-low.glb", billboardModelParts_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Billboard model removed; its GLB or texture failed.");
    if (!importModel("Environment/grand-stand.glb", grandStandModelParts_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Grandstand model removed; its GLB or texture failed.");
    if (!importModel("Environment/pits-garage.glb", garageModelParts_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Garage model removed; its GLB or texture failed.");

    std::cout << "[Pishtaz] PBR texture sets: road=" << hasPbrTextureSet(roadTextures_)
              << ", ground=" << hasPbrTextureSet(groundTextures_)
              << ", sidewalks=" << hasPbrTextureSet(sidewalkTextures_) << '\n';

    const auto addImportedInstances = [&](const std::vector<RuntimeModelPart>& parts,
        yw::Vec3 position, yw::Vec3 scale, yw::Vec3 rotation = yw::Vec3{}) {
        for (const RuntimeModelPart& part : parts) {
            WorldModelInstance instance;
            instance.mesh = part.mesh;
            instance.material = part.material;
            instance.textures = part.textures;
            instance.transform.position = position;
            instance.transform.scale = scale;
            instance.transform.rotation = rotation;
            worldModelInstances_.push_back(instance);
        }
    };

    // Populate the trackside with actual imported trees and lamp posts only.
    for (int i = 0; i < 15; ++i) {
        const float z = -10.0f + static_cast<float>(i) * 27.0f;
        for (const float side : {-1.0f, 1.0f}) {
            if ((i % 2) == 0 && !treeModelParts_.empty()) {
                addImportedInstances(treeModelParts_,
                    {side * 14.0f, 0.0f, z + 7.0f}, {4.5f, 4.5f, 4.5f});
            }
            if ((i % 2) != 0 && !lightPostModelParts_.empty()) {
                addImportedInstances(lightPostModelParts_,
                    {side * 8.6f, 0.0f, z + 7.0f}, {4.0f, 4.0f, 4.0f});
            }
        }
    }

    if (!billboardModelParts_.empty()) {
        for (int i = 0; i < 5; ++i) {
            const float z = 24.0f + static_cast<float>(i) * 70.0f;
            for (const float side : {-1.0f, 1.0f})
                addImportedInstances(billboardModelParts_,
                    {side * 10.2f, 0.0f, z}, {3.0f, 3.0f, 3.0f},
                    {0.0f, side > 0.0f ? -kPi * 0.5f : kPi * 0.5f, 0.0f});
        }
    }

    if (!grandStandModelParts_.empty())
        addImportedInstances(grandStandModelParts_, {-19.0f, 0.0f, 145.0f},
            {8.0f, 8.0f, 8.0f});
    if (!garageModelParts_.empty()) {
        addImportedInstances(garageModelParts_, {19.0f, 0.0f, 205.0f},
            {8.0f, 8.0f, 8.0f});
        addImportedInstances(garageModelParts_, {19.0f, 0.0f, 245.0f},
            {8.0f, 8.0f, 8.0f});
    }

    // Display the other five imported vehicle models around the paddock.
    const std::array<yw::Vec3, 5> parkedVehiclePositions{{
        {-17.0f, 0.74f, 42.0f},
        {17.0f, 0.74f, 92.0f},
        {-17.0f, 0.74f, 176.0f},
        {17.0f, 0.74f, 276.0f},
        {-17.0f, 0.74f, 346.0f}
    }};
    for (std::size_t i = 0; i < parkedVehicleModelParts_.size(); ++i) {
        if (parkedVehicleModelParts_[i].empty()) continue;
        addImportedInstances(parkedVehicleModelParts_[i],
            parkedVehiclePositions[i], {1.0f, 1.0f, 1.0f});
    }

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

void PishtazApplication::drawTouchButton(
    yw::renderer::Renderer3D& renderer,
    float centerX, float centerY,
    float radiusX, float radiusY,
    float arrowRotation,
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
    const auto sprite = pressed ? touchButtonPressedTexture_ : touchButtonNormalTexture_;
    renderer.drawTexturedMeshOverlay(hudPanelMesh_, button, sprite,
        pressed ? yw::Vec3{1.0f, 1.0f, 1.0f} : yw::Vec3{0.86f, 0.91f, 1.0f});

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
        kPi * 0.5f, leftTouchPressed_);
    drawTouchButton(renderer, 0.235f, 0.84f, 0.030f, 0.082f,
        -kPi * 0.5f, rightTouchPressed_);
    drawTouchButton(renderer, 0.765f, 0.84f, 0.030f, 0.082f,
        99.0f, brakeTouchPressed_);
    drawTouchButton(renderer, 0.905f, 0.84f, 0.030f, 0.082f,
        99.0f, gasTouchPressed_);
#else
    (void)renderer;
#endif
}

void PishtazApplication::onRender(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    renderer.drawSky(skyTime_, {0.22f, 0.72f, -0.65f});

    const auto drawImportedMesh = [&](yw::renderer::MeshHandle mesh,
        const yw::Transform3D& transform, const yw::renderer::Material3D& modelMaterial,
        const yw::renderer::PbrTextureSet3D& modelTextures) {
        const bool hasAnyTexture = modelTextures.baseColor != 0 ||
            modelTextures.normal != 0 || modelTextures.roughness != 0 ||
            modelTextures.ambientOcclusion != 0 ||
            modelTextures.metallicRoughness != 0 ||
            modelTextures.emissive != 0;
        if (hasAnyTexture) {
            renderer.drawPbrTexturedMesh(mesh, transform, modelMaterial, modelTextures);
        } else {
            // An untextured GLB material is rendered only with its own glTF factors.
            // No other model's texture pack or generated map is substituted.
            renderer.drawMesh(mesh, transform, modelMaterial);
        }
    };

    // PBR road, grass and concrete surfaces replace flat world-color planes.
    // The 3D dressing and vehicles below are imported meshes, not box-built props.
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

    if (hasPbrTextureSet(sidewalkTextures_)) {
        for (const float side : {-1.0f, 1.0f}) {
            yw::Transform3D sidewalk;
            sidewalk.position = {side * 7.85f, -0.012f, 165.0f};
            sidewalk.scale = {1.75f, 0.035f, 390.0f};
            renderer.drawPbrTexturedMesh(sidewalkSurfaceMesh_, sidewalk,
                material({1.0f, 1.0f, 1.0f}, 0.92f), sidewalkTextures_);
        }
    }

    for (const WorldModelInstance& instance : worldModelInstances_) {
        drawImportedMesh(instance.mesh, instance.transform, instance.material,
            instance.textures);
    }

    yw::Transform3D vehicleTransform;
    vehicleTransform.position = carPosition_;
    vehicleTransform.rotation = carRotation_;
    vehicleTransform.scale = {1.0f, 1.0f, 1.0f};
    for (const RuntimeModelPart& part : vehicleModelParts_) {
        drawImportedMesh(part.mesh, vehicleTransform, part.material,
            part.textures);
    }

    // Keep independently simulated Jolt wheels and suspension visible on the sedan.
    const auto tire = material({0.025f, 0.028f, 0.032f}, 0.98f);
    for (std::size_t wheelIndex = 0; wheelIndex < 4; ++wheelIndex) {
        yw::VehicleWheelState3D wheelState;
        if (!physics_.getVehicleWheelState(carBodyId_, wheelIndex, wheelState)) continue;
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
    if (touchButtonNormalTexture_ != 0) renderer.destroyUiTexture(touchButtonNormalTexture_);
    if (touchButtonPressedTexture_ != 0) renderer.destroyUiTexture(touchButtonPressedTexture_);
    const yw::renderer::TextureHandle worldTextures[] = {
        roadTextures_.baseColor, roadTextures_.normal,
        roadTextures_.roughness, roadTextures_.ambientOcclusion,
        groundTextures_.baseColor, groundTextures_.normal,
        groundTextures_.roughness, groundTextures_.ambientOcclusion,
        sidewalkTextures_.baseColor, sidewalkTextures_.normal,
        sidewalkTextures_.roughness, sidewalkTextures_.ambientOcclusion,
    };
    for (const auto texture : worldTextures) {
        if (texture != 0) renderer.destroyUiTexture(texture);
    }
    for (const auto texture : importedTextures_) {
        if (texture != 0) renderer.destroyUiTexture(texture);
    }
    importedTextures_.clear();
    roadTextures_ = {};
    groundTextures_ = {};
    sidewalkTextures_ = {};
    touchButtonNormalTexture_ = touchButtonPressedTexture_ = 0;

    const auto destroyModelParts = [&](std::vector<RuntimeModelPart>& parts) {
        for (const RuntimeModelPart& part : parts)
            if (part.mesh != 0) renderer.destroyMesh(part.mesh);
        parts.clear();
    };
    destroyModelParts(vehicleModelParts_);
    for (auto& parts : parkedVehicleModelParts_) destroyModelParts(parts);
    parkedVehicleModelParts_.clear();
    destroyModelParts(treeModelParts_);
    destroyModelParts(lightPostModelParts_);
    destroyModelParts(billboardModelParts_);
    destroyModelParts(grandStandModelParts_);
    destroyModelParts(garageModelParts_);
    worldModelInstances_.clear();
    cubeMesh_ = planeMesh_ = roadSurfaceMesh_ = groundSurfaceMesh_ =
        sidewalkSurfaceMesh_ = hudPanelMesh_ = wheelMesh_ = suspensionSpringMesh_ =
        arrowMesh_ = 0;
    carBodyId_ = 0;
}

} // namespace pishtaz
