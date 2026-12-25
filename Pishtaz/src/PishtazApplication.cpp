#include "PishtazApplication.hpp"

#include <SDL3/SDL.h>
#include "YourWorld/Core/Diagnostics.hpp"

#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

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

std::vector<float> makePishtazEnvironmentMap(const yw::Vec3& requestedSunDirection) {
    constexpr std::uint32_t width = 256;
    constexpr std::uint32_t height = 128;
    constexpr float pi = 3.14159265358979323846f;
    const yw::Vec3 sunDirection = requestedSunDirection.normalized();
    std::vector<float> pixels(
        static_cast<std::size_t>(width) * height * 4U, 1.0f);

    for (std::uint32_t y = 0; y < height; ++y) {
        const float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(height);
        const float theta = v * pi;
        const float sineTheta = std::sin(theta);
        for (std::uint32_t x = 0; x < width; ++x) {
            const float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(width);
            const float phi = (u - 0.5f) * 2.0f * pi;
            const yw::Vec3 direction{
                sineTheta * std::cos(phi),
                std::cos(theta),
                sineTheta * std::sin(phi)
            };

            const float skyHeight = std::clamp(direction.y, 0.0f, 1.0f);
            const float horizonBlend = std::pow(1.0f - skyHeight, 2.25f);
            const yw::Vec3 zenith{0.075f, 0.19f, 0.43f};
            const yw::Vec3 horizon{0.48f, 0.62f, 0.80f};
            yw::Vec3 radiance = zenith * (1.0f - horizonBlend) +
                                horizon * horizonBlend;

            if (direction.y < 0.0f) {
                const float groundBlend = std::clamp(-direction.y * 3.0f, 0.0f, 1.0f);
                const yw::Vec3 horizonGround{0.30f, 0.34f, 0.27f};
                const yw::Vec3 ground{0.075f, 0.095f, 0.065f};
                radiance = horizonGround * (1.0f - groundBlend) +
                           ground * groundBlend;
            }

            const float sunCosine = std::clamp(
                yw::dot(direction, sunDirection), 0.0f, 1.0f);
            const float atmosphericGlow = std::exp((sunCosine - 1.0f) * 46.0f);
            const float solarDisc = std::exp((sunCosine - 1.0f) * 9000.0f);
            radiance += yw::Vec3{1.0f, 0.63f, 0.36f} * (atmosphericGlow * 0.65f);
            radiance += yw::Vec3{18.0f, 15.0f, 11.5f} * solarDisc;

            const std::size_t index =
                (static_cast<std::size_t>(y) * width + x) * 4U;
            pixels[index] = std::max(radiance.x, 0.0f);
            pixels[index + 1U] = std::max(radiance.y, 0.0f);
            pixels[index + 2U] = std::max(radiance.z, 0.0f);
            pixels[index + 3U] = 1.0f;
        }
    }
    return pixels;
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

} // namespace

PishtazApplication::~PishtazApplication() = default;

bool PishtazApplication::onStart(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();

    const yw::Vec3 sunDirection{0.22f, 0.72f, -0.65f};
    const std::vector<float> environmentPixels =
        makePishtazEnvironmentMap(sunDirection);
    std::string environmentError;
    if (!renderer.setEnvironmentMapFromPixels(
            environmentPixels.data(), 256U, 128U, 0.85f, &environmentError)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_RENDER,
            "[Pishtaz] HDR image-based lighting unavailable: %s",
            environmentError.c_str());
    }

    cubeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makeCube());
    planeMesh_ = renderer.createMesh(yw::renderer::Mesh3D::makePlane());
    hudPanelMesh_ = renderer.createMesh(makeHudPanelMesh());
    wheelMesh_ = renderer.createMesh(makeWheelMesh());
    suspensionSpringMesh_ = renderer.createMesh(makeSuspensionSpringMesh());
    const bool primitiveMeshesReady = cubeMesh_ != 0 && planeMesh_ != 0 &&
        hudPanelMesh_ != 0 && wheelMesh_ != 0 && suspensionSpringMesh_ != 0;
    if (!YW_SOFT_ASSERT(primitiveMeshesReady,
        "Startup stage: create primitive GPU meshes. A required MeshHandle is zero.")) {
        return false;
    }

#if defined(__ANDROID__)
    const std::string uiRoot = "PishtazUI/PNG/Blue/Default/";
#else
    const std::string uiRoot = desktopAssetRoot(PISHTAZ_UI_ASSET_DIR) + "/PNG/Blue/Default/";
#endif
    // Kenney UI Pack (CC0): rounded plates plus directional icon sprites.
    touchButtonNormalTexture_ = renderer.createUiTexture(uiRoot + "button_round_depth_flat.png");
    touchButtonPressedTexture_ = renderer.createUiTexture(uiRoot + "button_round_depth_gloss.png");
    touchPedalNormalTexture_ = renderer.createUiTexture(uiRoot + "button_rectangle_depth_flat.png");
    touchPedalPressedTexture_ = renderer.createUiTexture(uiRoot + "button_rectangle_depth_gloss.png");
#if defined(__ANDROID__)
    const std::string uiExtraRoot = "PishtazUI/PNG/Extra/Default/";
#else
    const std::string uiExtraRoot = desktopAssetRoot(PISHTAZ_UI_ASSET_DIR) + "/PNG/Extra/Default/";
#endif
    touchSteerLeftTexture_ = renderer.createUiTexture(uiRoot + "arrow_basic_w.png");
    touchSteerRightTexture_ = renderer.createUiTexture(uiRoot + "arrow_basic_e.png");
    touchBrakeTexture_ = renderer.createUiTexture(uiExtraRoot + "icon_arrow_down_light.png");
    touchGasTexture_ = renderer.createUiTexture(uiExtraRoot + "icon_arrow_up_light.png");

    const auto pbrTexturePaths = [](const std::string& pack) {
        const std::string prefix = pack + "_1K-JPG_";
        yw::renderer::PbrTextureSetPaths3D paths;
        paths.baseColor = textureAssetPath(pack, prefix + "Color.jpg");
        paths.normal = textureAssetPath(pack, prefix + "NormalGL.jpg");
        paths.roughness = textureAssetPath(pack, prefix + "Roughness.jpg");
        paths.ambientOcclusion = textureAssetPath(pack, prefix + "AmbientOcclusion.jpg");
        paths.height = textureAssetPath(pack, prefix + "Displacement.jpg");
        return paths;
    };
    std::string roadTextureError;
    std::string groundTextureError;
    if (!renderer.loadPbrTextureSet(
            pbrTexturePaths("Asphalt033"), roadTextures_, &roadTextureError)) {
        const std::string details =
            std::string("Startup stage: load required Asphalt033 PBR textures. ") + roadTextureError;
        (void)YW_SOFT_ASSERT(false, details);
        return false;
    }
    if (!renderer.loadPbrTextureSet(
            pbrTexturePaths("Grass001"), groundTextures_, &groundTextureError)) {
        const std::string details =
            std::string("Startup stage: load required Grass001 PBR textures. ") + groundTextureError;
        (void)YW_SOFT_ASSERT(false, details);
        renderer.destroyPbrTextureSet(roadTextures_);
        renderer.destroyPbrTextureSet(groundTextures_);
        return false;
    }

    yw::renderer::GeometryDisplacementOptions3D roadDisplacement;
    roadDisplacement.subdivisions = 128U;
    roadDisplacement.heightScale = 0.012f;
    roadDisplacement.midlevel = 0.5f;
    // Keep geometric height frequencies independent from the 156x asphalt
    // albedo/normal tiling; this leaves enough vertices per displacement feature.
    roadDisplacement.textureTransform.scale = {0.05f, 0.01f};
    roadSurfaceMesh_ = renderer.createDisplacedMesh(
        makeTiledPlaneMesh(4.8f, 156.0f), roadTextures_.height,
        roadDisplacement, &roadTextureError);
    if (roadSurfaceMesh_ == 0) {
        const std::string details =
            std::string("Startup stage: create displaced asphalt geometry. ") +
            roadTextureError;
        (void)YW_SOFT_ASSERT(false, details);
        renderer.destroyPbrTextureSet(roadTextures_);
        renderer.destroyPbrTextureSet(groundTextures_);
        return false;
    }

    yw::renderer::GeometryDisplacementOptions3D groundDisplacement;
    groundDisplacement.subdivisions = 256U;
    groundDisplacement.heightScale = 0.18f;
    groundDisplacement.midlevel = 0.5f;
    // The grass material tiles hundreds of times across the field. Its
    // geometric relief uses a separate low-frequency UV domain to avoid
    // undersampling while preserving the original PBR texture density.
    groundDisplacement.textureTransform.scale = {0.01f, 0.005f};
    groundSurfaceMesh_ = renderer.createDisplacedMesh(
        makeTiledPlaneMesh(85.7f, 278.6f), groundTextures_.height,
        groundDisplacement, &groundTextureError);
    if (groundSurfaceMesh_ == 0) {
        const std::string details =
            std::string("Startup stage: create displaced grass terrain geometry. ") +
            groundTextureError;
        (void)YW_SOFT_ASSERT(false, details);
        renderer.destroyMesh(roadSurfaceMesh_);
        roadSurfaceMesh_ = 0;
        renderer.destroyPbrTextureSet(roadTextures_);
        renderer.destroyPbrTextureSet(groundTextures_);
        return false;
    }
    if (touchButtonNormalTexture_ == 0 || touchButtonPressedTexture_ == 0 ||
        touchPedalNormalTexture_ == 0 || touchPedalPressedTexture_ == 0 ||
        touchSteerLeftTexture_ == 0 || touchSteerRightTexture_ == 0 ||
        touchBrakeTexture_ == 0 || touchGasTexture_ == 0) {
        (void)YW_SOFT_ASSERT(false,
            "Startup stage: load touch-control UI textures. One or more PNG textures could not be uploaded.");
        return false;
    }



    std::string lastModelLoadError;
    const auto importModel = [&](const std::string& relativePath,
        yw::renderer::ModelHandle& destination, bool vehicleModel = false) {
        yw::renderer::ModelLoadOptions3D options;
        if (vehicleModel) {
            options.fitToBounds = true;
            options.targetBounds = {1.82f, 1.48f, 4.30f};
            options.requireBaseColorTexture = true;
        }

        std::string error;
        const auto modelHandle = renderer.loadModel(
            modelAssetPath(relativePath), options, &error);
        if (modelHandle == 0) {
            lastModelLoadError = relativePath + " | " + error;
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                "[Pishtaz][MODEL LOAD FAILED] %s", lastModelLoadError.c_str());
            return false;
        }

        destination = modelHandle;
        SDL_Log("[Pishtaz][MODEL READY] %s | parts=%zu",
            relativePath.c_str(), renderer.getModelPartCount(modelHandle));
        return true;
    };

    std::cout << "[Pishtaz] WorldEngine PBR materials ready: Asphalt033 road, "
              << "Grass001 ground.\n";


    if (!importModel("Vehicles/GenericCC0/red-sedan.glb", vehicleModel_, true)) {
        const std::string details =
            std::string("Startup stage: required player vehicle GLB could not be loaded: ") + lastModelLoadError;
        (void)YW_SOFT_ASSERT(false, details);
        return false;
    }

    const std::array<std::string, 5> parkedVehiclePaths{{
        "Vehicles/GenericCC0/white-sedan.glb",
        "Vehicles/GenericCC0/gray-station-wagon.glb",
        "Vehicles/GenericCC0/beige-sedan.glb",
        "Vehicles/GenericCC0/yellow-sedan.glb",
        "Vehicles/GenericCC0/orange-sedan.glb"
    }};
    parkedVehicleModels_.assign(parkedVehiclePaths.size(), 0);
    for (std::size_t i = 0; i < parkedVehiclePaths.size(); ++i) {
        if (!importModel(parkedVehiclePaths[i], parkedVehicleModels_[i], true)) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                "[Pishtaz][ASSET OMITTED] Parked vehicle removed: %s",
                parkedVehiclePaths[i].c_str());
        }
    }

    if (!importModel("Environment/tree-large.glb", treeModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Tree model removed; its GLB or texture failed.");
    if (!importModel("Environment/light-post-modern.glb", lightPostModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Light-post model removed; its GLB or texture failed.");
    if (!importModel("Environment/billboard-low.glb", billboardModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Billboard model removed; its GLB or texture failed.");
    if (!importModel("Environment/grand-stand.glb", grandStandModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Grandstand model removed; its GLB or texture failed.");
    if (!importModel("Environment/pits-garage.glb", garageModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Garage model removed; its GLB or texture failed.");

    if (!importModel("Environment/banner-tower-green.glb", bannerTowerGreenModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Green banner tower removed.");
    if (!importModel("Environment/banner-tower-red.glb", bannerTowerRedModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Red banner tower removed.");
    if (!importModel("Environment/barrier-wall.glb", barrierWallModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Barrier wall removed.");
    if (!importModel("Environment/fence-straight.glb", fenceModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Fence model removed.");
    if (!importModel("Environment/grand-stand-awning.glb", grandStandAwningModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Grandstand awning removed.");
    if (!importModel("Environment/grand-stand-covered.glb", grandStandCoveredModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Covered grandstand removed.");
    if (!importModel("Environment/pits-office-roof.glb", pitsOfficeRoofModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Pits office roof removed.");
    if (!importModel("Environment/tent-long.glb", tentLongModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Long tent removed.");
    if (!importModel("Environment/tent.glb", tentModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Tent model removed.");
    if (!importModel("Environment/tree-pine.glb", treePineModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Pine tree removed.");
    if (!importModel("Environment/tree-small.glb", treeSmallModel_))
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "[Pishtaz][ASSET OMITTED] Small tree removed.");

    const auto addImportedInstances = [&](yw::renderer::ModelHandle model,
        yw::Vec3 position, yw::Vec3 scale, yw::Vec3 rotation = yw::Vec3{}) {
        if (model == 0) return;
        WorldModelInstance instance;
        instance.model = model;
        instance.transform.position = position;
        instance.transform.scale = scale;
        instance.transform.rotation = rotation;
        worldModelInstances_.push_back(instance);
    };

    // Assemble a varied imported racing venue from Engine-owned GLB models.
    for (int i = 0; i < 15; ++i) {
        const float z = -24.0f + static_cast<float>(i) * 25.0f;
        const float side = (i % 2 == 0) ? -1.0f : 1.0f;
        switch (i % 5) {
        case 0:
            addImportedInstances(garageModel_, {side * 16.0f, 0.0f, z}, {7.0f, 7.0f, 7.0f});
            addImportedInstances(pitsOfficeRoofModel_, {-side * 16.0f, 0.0f, z}, {6.0f, 6.0f, 6.0f});
            break;
        case 1:
            addImportedInstances(treePineModel_, {side * 12.0f, 0.0f, z}, {5.0f, 5.0f, 5.0f});
            addImportedInstances(treeModel_, {-side * 12.0f, 0.0f, z}, {4.5f, 4.5f, 4.5f});
            break;
        case 2:
            addImportedInstances(tentLongModel_, {side * 14.0f, 0.0f, z}, {7.0f, 7.0f, 7.0f});
            addImportedInstances(tentModel_, {-side * 14.0f, 0.0f, z}, {5.0f, 5.0f, 5.0f});
            break;
        case 3:
            addImportedInstances(treeSmallModel_, {side * 11.0f, 0.0f, z}, {4.0f, 4.0f, 4.0f});
            addImportedInstances(lightPostModel_, {-side * 8.35f, 0.0f, z}, {6.0f, 6.0f, 6.0f});
            break;
        default:
            addImportedInstances(fenceModel_, {side * 9.0f, 0.0f, z}, {10.0f, 10.0f, 10.0f});
            addImportedInstances(barrierWallModel_, {-side * 8.0f, 0.0f, z}, {8.0f, 8.0f, 8.0f});
            break;
        }
    }

    for (int i = 0; i < 5; ++i) {
        const float z = 12.0f + static_cast<float>(i) * 58.0f;
        for (const float side : {-1.0f, 1.0f}) {
            addImportedInstances(billboardModel_,
                {side * 9.3f, 1.6f, z}, {3.0f, 3.0f, 3.0f},
                {0.0f, side > 0.0f ? -kPi * 0.5f : kPi * 0.5f, 0.0f});
            addImportedInstances(side > 0.0f ? bannerTowerGreenModel_ : bannerTowerRedModel_,
                {side * 18.0f, 0.0f, z + 18.0f}, {6.0f, 6.0f, 6.0f});
        }
    }

    addImportedInstances(grandStandModel_, {-14.0f, 0.0f, 132.0f}, {8.0f, 8.0f, 8.0f});
    addImportedInstances(grandStandCoveredModel_, {14.0f, 0.0f, 132.0f}, {8.0f, 8.0f, 8.0f});
    addImportedInstances(grandStandAwningModel_, {-14.0f, 0.0f, 190.0f}, {8.0f, 8.0f, 8.0f});

    // Display the other five imported vehicle models around the paddock.
    const std::array<yw::Vec3, 5> parkedVehiclePositions{{
        {-17.0f, 0.74f, 42.0f},
        {17.0f, 0.74f, 92.0f},
        {-17.0f, 0.74f, 176.0f},
        {17.0f, 0.74f, 276.0f},
        {-17.0f, 0.74f, 346.0f}
    }};
    for (std::size_t i = 0; i < parkedVehicleModels_.size(); ++i) {
        if (parkedVehicleModels_[i] == 0) continue;
        addImportedInstances(parkedVehicleModels_[i],
            parkedVehiclePositions[i], {1.0f, 1.0f, 1.0f});
    }

    std::string physicsError;
    if (!createPhysicsScene(physicsError)) {
        physics_.shutdown();
        (void)YW_SOFT_ASSERT(false, physicsError);
        return false;
    }

    // The game HUD and touch controls are rendered by the Engine Canvas2D.
    if (!canvas_.create(renderer)) {
        (void)YW_SOFT_ASSERT(false,
            "Startup stage: initialize Engine Canvas2D. Canvas GPU/UI resources could not be created.");
        return false;
    }
#if defined(__ANDROID__)
    const std::string uiFontPath = "PishtazUI/Font/Kenney Future Narrow.ttf";
#else
    const std::string uiFontPath = desktopAssetRoot(PISHTAZ_UI_ASSET_DIR) +
        "/Font/Kenney Future Narrow.ttf";
#endif
    speedPanelWidget_ = canvas_.addPanel(
        {20.0f, 20.0f, 228.0f, 66.0f}, {12, 18, 28, 190},
        {96, 116, 142, 210}, 1.5f);
    speedTextWidget_ = canvas_.addText(renderer,
        {34.0f, 30.0f, 200.0f, 42.0f}, uiFontPath, "0 km/h", 29.0f,
        {245, 249, 255, 255});
    if (speedPanelWidget_ == 0 || speedTextWidget_ == 0) {
        (void)YW_SOFT_ASSERT(false,
            std::string("Startup stage: create speed HUD/font. Font path: ") + uiFontPath);
        canvas_.destroy(renderer);
        return false;
    }

#if defined(__ANDROID__)
    const std::array<yw::renderer::TextureHandle, 5> controlBackgrounds{{
        touchButtonNormalTexture_, touchButtonNormalTexture_,
        touchButtonNormalTexture_, touchPedalNormalTexture_,
        touchPedalNormalTexture_
    }};
    const std::array<yw::renderer::TextureHandle, 5> controlIcons{{
        touchSteerLeftTexture_, touchSteerRightTexture_, 0,
        touchBrakeTexture_, touchGasTexture_
    }};
    for (std::size_t i = 0; i < controlBackgrounds.size(); ++i) {
        touchControlBackgroundWidgets_[i] = canvas_.addImage(
            {0.0f, 0.0f, 1.0f, 1.0f}, controlBackgrounds[i]);
        if (controlIcons[i] != 0) {
            touchControlIconWidgets_[i] = canvas_.addImage(
                {0.0f, 0.0f, 1.0f, 1.0f}, controlIcons[i]);
        } else {
            touchControlIconWidgets_[i] = canvas_.addText(renderer,
                {0.0f, 0.0f, 120.0f, 40.0f}, uiFontPath, "HB", 17.0f,
                {250, 252, 255, 255});
        }
        yw::ui::CanvasButtonStyle hitStyle;
        hitStyle.normal = {0, 0, 0, 0};
        hitStyle.hover = {255, 255, 255, 18};
        hitStyle.pressed = {255, 255, 255, 58};
        hitStyle.border = {0, 0, 0, 0};
        hitStyle.borderWidth = 0.0f;
        touchControlHitWidgets_[i] = canvas_.addButton(
            {0.0f, 0.0f, 1.0f, 1.0f}, hitStyle, [] {});
        if (touchControlBackgroundWidgets_[i] == 0 ||
            touchControlHitWidgets_[i] == 0 ||
            touchControlIconWidgets_[i] == 0) {
            (void)YW_SOFT_ASSERT(false,
                std::string("Startup stage: create Android touch-control widget index=") + std::to_string(i));
            canvas_.destroy(renderer);
            return false;
        }
    }
#endif

    resetCar();
    int width = 0;
    int height = 0;
    context.getWindowSize(width, height);
    updateCanvasUiLayout(width, height);
    updateCamera(width, height, 0.0f);
    context.setWindowTitle("Pishtaz | Drive");
    return true;
}

bool PishtazApplication::createPhysicsScene(std::string& error) {
    if (!physics_.initialize(256, 2)) {
        error = "Physics stage: Jolt Physics initialization failed (maxBodies=256, workerThreads=2).";
        return false;
    }

    // One static ground collider supports the road and the surrounding terrain.
    yw::Transform3D groundTransform;
    groundTransform.position = {0.0f, -0.5f, 180.0f};
    auto& ground = physicsWorld_.createObject(
        "Ground Collider", cubeMesh_, groundTransform,
        material({0.12f, 0.27f, 0.13f}, 1.0f));
    ground.collider = yw::Collider3D::makeBox({80.0f, 0.5f, 245.0f});
    ground.body.isStatic = true;
    ground.body.friction = 0.95f;
    if (!physics_.createBody(ground)) {
        error = "Physics stage: failed to create the static ground collider body.";
        return false;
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
    if (!physics_.createBody(chassis)) {
        error = "Physics stage: failed to create the player vehicle chassis body.";
        return false;
    }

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
    if (!physics_.createVehicle(chassis.id, vehicleSettings)) {
        error = "Physics stage: Jolt failed to create the vehicle constraint/controller.";
        return false;
    }

    if (physics_.bodyCount() != 2U) {
        error = std::string("Physics stage: unexpected body count; expected 2, actual=") +
            std::to_string(physics_.bodyCount());
        return false;
    }
    return true;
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
    handbrakeKeyPressed_ = false;
    handbrakeTouchPressed_ = false;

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

void PishtazApplication::updateCanvasUiLayout(
    int viewportWidth, int viewportHeight) noexcept {
    const float width = static_cast<float>(std::max(viewportWidth, 1));
    const float height = static_cast<float>(std::max(viewportHeight, 1));
    canvas_.setViewport(width, height);
    canvasViewportWidth_ = viewportWidth;
    canvasViewportHeight_ = viewportHeight;

    const float hudScale = std::clamp(std::min(width / 1280.0f, height / 720.0f),
        0.72f, 1.35f);
    const float panelWidth = 228.0f * hudScale;
    const float panelHeight = 66.0f * hudScale;
    const float panelX = 20.0f * hudScale;
    const float panelY = 20.0f * hudScale;
    if (speedPanelWidget_ != 0) {
        (void)canvas_.setBounds(speedPanelWidget_,
            {panelX, panelY, panelWidth, panelHeight});
    }
    if (speedTextWidget_ != 0) {
        (void)canvas_.setBounds(speedTextWidget_,
            {panelX + 14.0f * hudScale, panelY + 10.0f * hudScale,
             panelWidth - 28.0f * hudScale, panelHeight - 18.0f * hudScale});
    }

#if defined(__ANDROID__)
    constexpr std::array<float, 5> centerX{{0.11f, 0.29f, 0.50f, 0.71f, 0.89f}};
    constexpr std::array<float, 5> halfWidth{{0.065f, 0.065f, 0.055f, 0.065f, 0.065f}};
    constexpr std::array<float, 5> halfHeight{{0.092f, 0.092f, 0.086f, 0.092f, 0.092f}};
    for (std::size_t i = 0; i < centerX.size(); ++i) {
        const float buttonWidth = halfWidth[i] * 2.0f * width;
        const float buttonHeight = halfHeight[i] * 2.0f * height;
        const float x = centerX[i] * width - buttonWidth * 0.5f;
        const float y = 0.84f * height - buttonHeight * 0.5f;
        const yw::ui::Rect2D buttonBounds{x, y, buttonWidth, buttonHeight};
        if (touchControlBackgroundWidgets_[i] != 0)
            (void)canvas_.setBounds(touchControlBackgroundWidgets_[i], buttonBounds);
        if (touchControlHitWidgets_[i] != 0)
            (void)canvas_.setBounds(touchControlHitWidgets_[i], buttonBounds);
        if (touchControlIconWidgets_[i] != 0) {
            const float iconWidth = buttonWidth * 0.48f;
            const float iconHeight = buttonHeight * 0.48f;
            if (i == 2) {
                (void)canvas_.setBounds(touchControlIconWidgets_[i], {
                    centerX[i] * width - 14.0f,
                    0.84f * height - 11.0f,
                    120.0f, 40.0f
                });
            } else {
                (void)canvas_.setBounds(touchControlIconWidgets_[i], {
                    centerX[i] * width - iconWidth * 0.5f,
                    0.84f * height - iconHeight * 0.5f,
                    iconWidth, iconHeight
                });
            }
        }
    }
#endif
}

void PishtazApplication::onEvent(
    const yw::InputEvent& event, yw::ApplicationContext& context) {
    (void)context;
    (void)canvas_.handleEvent(event);
    if (event.type == yw::InputEventType::FocusLost) {
        throttle_ = 0.0f;
        brake_ = 0.0f;
        steering_ = 0.0f;
        handbrake_ = false;
        handbrakeKeyPressed_ = false;
        activeTouches_.clear();
        leftTouchPressed_ = rightTouchPressed_ = false;
        gasTouchPressed_ = brakeTouchPressed_ = handbrakeTouchPressed_ = false;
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
        handbrakeKeyPressed_ = pressed;
        handbrake_ = handbrakeKeyPressed_ || handbrakeTouchPressed_;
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
    handbrakeTouchPressed_ = false;

    const auto inside = [](const TouchState& touch, float x, float y,
        float halfWidth, float halfHeight) {
        return std::abs(touch.x - x) <= halfWidth &&
            std::abs(touch.y - y) <= halfHeight;
    };

    // Five fixed touch zones: steering pair, handbrake, brake and accelerator.
    // The hit regions are slightly larger than their visible buttons.
    for (const auto& [fingerId, touch] : activeTouches_) {
        (void)fingerId;
        leftTouchPressed_ = leftTouchPressed_ ||
            inside(touch, 0.11f, 0.84f, 0.065f, 0.13f);
        rightTouchPressed_ = rightTouchPressed_ ||
            inside(touch, 0.29f, 0.84f, 0.065f, 0.13f);
        handbrakeTouchPressed_ = handbrakeTouchPressed_ ||
            inside(touch, 0.50f, 0.84f, 0.060f, 0.12f);
        brakeTouchPressed_ = brakeTouchPressed_ ||
            inside(touch, 0.71f, 0.84f, 0.065f, 0.13f);
        gasTouchPressed_ = gasTouchPressed_ ||
            inside(touch, 0.89f, 0.84f, 0.065f, 0.13f);
    }

    const int left = leftTouchPressed_ ? 1 : 0;
    const int right = rightTouchPressed_ ? 1 : 0;
    steering_ = static_cast<float>(right - left);
    throttle_ = gasTouchPressed_ ? 1.0f : 0.0f;
    brake_ = brakeTouchPressed_ ? 1.0f : 0.0f;
    handbrake_ = handbrakeKeyPressed_ || handbrakeTouchPressed_;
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
    updateCanvasUiLayout(width, height);
    updateCamera(width, height, dt);

    titleAccumulator_ += dt;
    if (titleAccumulator_ >= 0.25f) {
        titleAccumulator_ = 0.0f;
        const int kmh = static_cast<int>(
            std::round(std::abs(speedMetersPerSecond_) * 3.6f));
        context.setWindowTitle("Pishtaz | " + std::to_string(kmh) + " km/h");
        if (speedTextWidget_ != 0) {
            (void)canvas_.setText(context.renderer(), speedTextWidget_,
                std::to_string(kmh) + " km/h");
        }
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
    camera_.aspectRatio = std::clamp(aspect, 0.45f, 3.0f);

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
    yw::renderer::TextureHandle iconTexture,
    bool pedalControl, bool handbrakeControl, bool pressed) const noexcept {
    const yw::Vec3 forward = (camera_.target - camera_.position).normalized();
    const yw::Vec3 worldUp{0.0f, 1.0f, 0.0f};
    const yw::Vec3 right = yw::cross(forward, worldUp).normalized();
    const yw::Vec3 up = yw::cross(right, forward).normalized();

    const float distance = 3.1f;
    const float halfHeight = std::tan(camera_.verticalFovRadians * 0.5f) * distance;
    const float halfWidth = halfHeight * camera_.aspectRatio;
    const float ndcX = centerX * 2.0f - 1.0f;
    const float ndcY = 1.0f - centerY * 2.0f;
    const float visualRadiusY = pedalControl
        ? radiusY
        : std::clamp(radiusX * camera_.aspectRatio, 0.028f, 0.075f);
    const float buttonWidth = halfWidth * radiusX * 4.0f;
    const float buttonHeight = halfHeight * visualRadiusY * 4.0f;
    const float cameraYaw = std::atan2(forward.x, forward.z);
    const float cameraPitch = -std::asin(std::clamp(forward.y, -1.0f, 1.0f));
    const yw::Vec3 center = camera_.position + forward * distance +
        right * (ndcX * halfWidth) + up * (ndcY * halfHeight);

    // Every plate and icon is aligned to the same camera plane and center.
    // Kenney's rounded button sprite replaces the old square procedural panel.
    yw::Transform3D button;
    button.position = center;
    button.rotation = {cameraPitch, cameraYaw, 0.0f};
    button.scale = {buttonWidth, buttonHeight, 0.12f};
    const auto background = pedalControl
        ? (pressed ? touchPedalPressedTexture_ : touchPedalNormalTexture_)
        : (pressed ? touchButtonPressedTexture_ : touchButtonNormalTexture_);
    renderer.drawTexturedMeshOverlay(
        hudPanelMesh_, button, background,
        pressed ? yw::Vec3{1.0f, 1.0f, 1.0f} : yw::Vec3{0.88f, 0.93f, 1.0f},
        pressed ? 0.84f : 0.58f);

    if (pedalControl) {
        // Original vector-style pedal: angled metal plate with anti-slip ribs.
        yw::Transform3D pedal;
        pedal.position = center - forward * 0.075f;
        pedal.rotation = {cameraPitch, cameraYaw, 0.0f};
        pedal.scale = {buttonWidth * 0.43f, buttonHeight * 0.68f, 0.035f};
        auto pedalMaterial = material({0.075f, 0.085f, 0.095f}, 0.42f, 0.58f);
        pedalMaterial.baseColorAlpha = 0.78f;
        renderer.drawMeshOverlay(hudPanelMesh_, pedal, pedalMaterial);
        for (int rib = 0; rib < 4; ++rib) {
            const float offset = (static_cast<float>(rib) - 1.5f) * buttonHeight * 0.105f;
            yw::Transform3D grip;
            grip.position = center - forward * 0.045f + up * offset;
            grip.rotation = {cameraPitch, cameraYaw, 0.0f};
            grip.scale = {buttonWidth * 0.29f, buttonHeight * 0.032f, 0.025f};
            auto gripMaterial = material({0.48f, 0.52f, 0.56f}, 0.32f, 0.72f);
            gripMaterial.baseColorAlpha = 0.88f;
            renderer.drawMeshOverlay(cubeMesh_, grip, gripMaterial);
        }
    } else if (handbrakeControl) {
        // Simple vector lever and grip, clearly distinct from the pedal controls.
        yw::Transform3D lever;
        lever.position = center - forward * 0.075f + up * (buttonHeight * 0.02f);
        lever.rotation = {cameraPitch, cameraYaw, -0.18f};
        lever.scale = {buttonWidth * 0.075f, buttonHeight * 0.48f, 0.035f};
        auto leverMaterial = material({0.76f, 0.79f, 0.82f}, 0.28f, 0.72f);
        leverMaterial.baseColorAlpha = 0.86f;
        renderer.drawMeshOverlay(cubeMesh_, lever, leverMaterial);
        yw::Transform3D grip;
        grip.position = center - forward * 0.10f + up * (buttonHeight * 0.28f);
        grip.rotation = {cameraPitch, cameraYaw, -0.18f};
        grip.scale = {buttonWidth * 0.25f, buttonHeight * 0.12f, 0.06f};
        auto handbrakeGripMaterial = material({0.16f, 0.18f, 0.21f}, 0.34f, 0.18f);
        handbrakeGripMaterial.baseColorAlpha = 0.92f;
        renderer.drawMeshOverlay(cubeMesh_, grip, handbrakeGripMaterial);
    }
    if (iconTexture != 0) {
        // Kenney directional glyphs sit above the pedal/lever geometry.
        yw::Transform3D icon;
        icon.position = center - forward * 0.12f;
        icon.rotation = {cameraPitch, cameraYaw, 0.0f};
        icon.scale = {buttonWidth * 0.48f, buttonHeight * 0.48f, 0.025f};
        renderer.drawTexturedMeshOverlay(
            hudPanelMesh_, icon, iconTexture, {0.96f, 0.98f, 1.0f}, 0.98f);
    }
}

void PishtazApplication::drawTouchControls(
    yw::renderer::Renderer3D& renderer) const noexcept {
#if defined(__ANDROID__)
    // Normalized screen positions are shared with updateTouchControls().
    drawTouchButton(renderer, 0.11f, 0.84f, 0.065f, 0.092f,
        touchSteerLeftTexture_, false, false, leftTouchPressed_);
    drawTouchButton(renderer, 0.29f, 0.84f, 0.065f, 0.092f,
        touchSteerRightTexture_, false, false, rightTouchPressed_);
    drawTouchButton(renderer, 0.50f, 0.84f, 0.055f, 0.086f,
        0, false, true, handbrakeTouchPressed_);
    drawTouchButton(renderer, 0.71f, 0.84f, 0.065f, 0.092f,
        touchBrakeTexture_, true, false, brakeTouchPressed_);
    drawTouchButton(renderer, 0.89f, 0.84f, 0.065f, 0.092f,
        touchGasTexture_, true, false, gasTouchPressed_);
#else
    (void)renderer;
#endif
}

void PishtazApplication::onRender(yw::ApplicationContext& context) {
    auto& renderer = context.renderer();
    const yw::Vec3 sunDirection{0.22f, 0.72f, -0.65f};
    renderer.drawSky(skyTime_, sunDirection);

    // Keep the main scene color/depth attachments and render real caster geometry
    // into the engine-owned directional shadow map before drawing the opaque scene.
    yw::Transform3D ground;
    ground.position = {0.0f, -0.055f, 165.0f};
    ground.scale = {120.0f, 1.0f, 390.0f};

    yw::Transform3D road;
    road.position = {0.0f, -0.02f, 165.0f};
    road.scale = {12.0f, 1.0f, 390.0f};

    yw::Transform3D vehicleTransform;
    vehicleTransform.position = carPosition_;
    vehicleTransform.rotation = carRotation_;
    vehicleTransform.scale = {1.0f, 1.0f, 1.0f};

    if (renderer.beginDirectionalShadowPass(sunDirection, 180.0f, 2048U)) {
        // Use the same height-displaced terrain meshes for shadow casting and receiving.
        renderer.drawShadowMesh(groundSurfaceMesh_, ground);
        renderer.drawShadowMesh(roadSurfaceMesh_, road);
        for (const WorldModelInstance& instance : worldModelInstances_)
            renderer.drawShadowModel(instance.model, instance.transform);
        renderer.drawShadowModel(vehicleModel_, vehicleTransform);
        (void)renderer.endDirectionalShadowPass();
    }

    // PBR road and grass surfaces use WorldEngine's shared material renderer.
    renderer.drawPbrTexturedMesh(groundSurfaceMesh_, ground,
        material({1.0f, 1.0f, 1.0f}, 0.98f), groundTextures_);
    renderer.drawPbrTexturedMesh(roadSurfaceMesh_, road,
        material({1.0f, 1.0f, 1.0f}, 0.92f), roadTextures_);

    for (const WorldModelInstance& instance : worldModelInstances_)
        renderer.drawModel(instance.model, instance.transform);

    renderer.drawModel(vehicleModel_, vehicleTransform);

    // The selected GLB contains complete, integrated wheel geometry.
    // Do not draw a second set of procedural wheels/springs over those baked wheels.
    // Jolt still simulates all four wheels for vehicle handling and suspension.

    int viewportWidth = 0;
    int viewportHeight = 0;
    context.getWindowSize(viewportWidth, viewportHeight);
    canvas_.render(renderer, camera_,
        static_cast<float>(viewportWidth), static_cast<float>(viewportHeight));
}

void PishtazApplication::onShutdown(yw::ApplicationContext& context) {
    physics_.shutdown();
    physicsWorld_.clear();

    auto& renderer = context.renderer();
    canvas_.destroy(renderer);
    touchControlBackgroundWidgets_.fill(0);
    touchControlIconWidgets_.fill(0);
    touchControlHitWidgets_.fill(0);
    speedPanelWidget_ = speedTextWidget_ = 0;
    if (cubeMesh_ != 0) renderer.destroyMesh(cubeMesh_);
    if (planeMesh_ != 0) renderer.destroyMesh(planeMesh_);
    if (roadSurfaceMesh_ != 0) renderer.destroyMesh(roadSurfaceMesh_);
    if (groundSurfaceMesh_ != 0) renderer.destroyMesh(groundSurfaceMesh_);
    if (hudPanelMesh_ != 0) renderer.destroyMesh(hudPanelMesh_);
    if (wheelMesh_ != 0) renderer.destroyMesh(wheelMesh_);
    if (suspensionSpringMesh_ != 0) renderer.destroyMesh(suspensionSpringMesh_);
    if (touchButtonNormalTexture_ != 0) renderer.destroyUiTexture(touchButtonNormalTexture_);
    if (touchButtonPressedTexture_ != 0) renderer.destroyUiTexture(touchButtonPressedTexture_);
    if (touchPedalNormalTexture_ != 0) renderer.destroyUiTexture(touchPedalNormalTexture_);
    if (touchPedalPressedTexture_ != 0) renderer.destroyUiTexture(touchPedalPressedTexture_);
    if (touchSteerLeftTexture_ != 0) renderer.destroyUiTexture(touchSteerLeftTexture_);
    if (touchSteerRightTexture_ != 0) renderer.destroyUiTexture(touchSteerRightTexture_);
    if (touchBrakeTexture_ != 0) renderer.destroyUiTexture(touchBrakeTexture_);
    if (touchGasTexture_ != 0) renderer.destroyUiTexture(touchGasTexture_);
    renderer.destroyPbrTextureSet(roadTextures_);
    renderer.destroyPbrTextureSet(groundTextures_);
    touchButtonNormalTexture_ = touchButtonPressedTexture_ = 0;
    touchPedalNormalTexture_ = touchPedalPressedTexture_ = 0;
    touchSteerLeftTexture_ = touchSteerRightTexture_ = 0;
    touchBrakeTexture_ = touchGasTexture_ = 0;


    const auto destroyModel = [&](yw::renderer::ModelHandle& model) {
        if (model != 0) renderer.destroyModel(model);
        model = 0;
    };
    destroyModel(vehicleModel_);
    for (auto& model : parkedVehicleModels_) destroyModel(model);
    parkedVehicleModels_.clear();
    destroyModel(treeModel_);
    destroyModel(lightPostModel_);
    destroyModel(billboardModel_);
    destroyModel(grandStandModel_);
    destroyModel(garageModel_);
    destroyModel(bannerTowerGreenModel_);
    destroyModel(bannerTowerRedModel_);
    destroyModel(barrierWallModel_);
    destroyModel(fenceModel_);
    destroyModel(grandStandAwningModel_);
    destroyModel(grandStandCoveredModel_);
    destroyModel(pitsOfficeRoofModel_);
    destroyModel(tentLongModel_);
    destroyModel(tentModel_);
    destroyModel(treePineModel_);
    destroyModel(treeSmallModel_);
    worldModelInstances_.clear();
    cubeMesh_ = planeMesh_ = roadSurfaceMesh_ = groundSurfaceMesh_ =
        hudPanelMesh_ = wheelMesh_ = suspensionSpringMesh_ =
    carBodyId_ = 0;
}

} // namespace pishtaz
