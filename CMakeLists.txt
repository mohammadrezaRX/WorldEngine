cmake_minimum_required(VERSION 3.26)

project(WorldEngine
    VERSION 1.0.0
    DESCRIPTION "Reusable C++20 engine with SDL3/Vulkan rendering, Jolt 3D physics and simulation modules"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(WORLDENGINE_BUILD_TESTS "Build WorldEngine regression tests" ${PROJECT_IS_TOP_LEVEL})
include(CTest)

include(FetchContent)

# Runtime glTF assets may use EXT_meshopt_compression. Decode those
# buffer views in the shared Engine importer on desktop and Android.
set(MESHOPT_BUILD_DEMO OFF CACHE BOOL "Do not build meshoptimizer demos" FORCE)
set(MESHOPT_BUILD_GLTFPACK OFF CACHE BOOL "Do not build gltfpack" FORCE)
set(MESHOPT_BUILD_SHARED_LIBS OFF CACHE BOOL "Build meshoptimizer as a static library" FORCE)
FetchContent_Declare(
    meshoptimizer
    GIT_REPOSITORY https://github.com/zeux/meshoptimizer.git
    GIT_TAG v0.25
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
)
FetchContent_MakeAvailable(meshoptimizer)

# Some embedded glTF images use the WebP format via EXT_texture_webp.
set(WEBP_BUILD_ANIM_UTILS OFF CACHE BOOL "Do not build WebP animation tools" FORCE)
set(WEBP_BUILD_CWEBP OFF CACHE BOOL "Do not build cwebp" FORCE)
set(WEBP_BUILD_DWEBP OFF CACHE BOOL "Do not build dwebp" FORCE)
set(WEBP_BUILD_GIF2WEBP OFF CACHE BOOL "Do not build gif2webp" FORCE)
set(WEBP_BUILD_IMG2WEBP OFF CACHE BOOL "Do not build img2webp" FORCE)
set(WEBP_BUILD_VWEBP OFF CACHE BOOL "Do not build vwebp" FORCE)
set(WEBP_BUILD_WEBPMUX OFF CACHE BOOL "Do not build webpmux" FORCE)
set(WEBP_BUILD_EXTRAS OFF CACHE BOOL "Do not build WebP extras" FORCE)
set(WEBP_BUILD_LIBWEBPMUX OFF CACHE BOOL "Do not build WebP mux library" FORCE)
set(WEBP_BUILD_LIBWEBPDEMUX OFF CACHE BOOL "Do not build WebP demux library" FORCE)
FetchContent_Declare(
    libwebp
    GIT_REPOSITORY https://github.com/webmproject/libwebp.git
    GIT_TAG v1.5.0
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
)
FetchContent_MakeAvailable(libwebp)

# SDL3 owns the window/event layer and its GPU API uses the Vulkan backend.
# Public engine interfaces do not expose SDL, Vulkan or Jolt types.
if(ANDROID)
    # SDLActivity loads libSDL3.so before libmain.so on Android.
    set(SDL_SHARED ON CACHE BOOL "Build SDL3 as a shared library on Android" FORCE)
    set(SDL_STATIC OFF CACHE BOOL "Do not build static SDL3 on Android" FORCE)
else()
    set(SDL_SHARED OFF CACHE BOOL "Build SDL3 as a shared library" FORCE)
    set(SDL_STATIC ON CACHE BOOL "Build SDL3 as a static library" FORCE)
endif()
set(SDL_TESTS OFF CACHE BOOL "Do not build SDL3 tests" FORCE)
set(SDL_EXAMPLES OFF CACHE BOOL "Do not build SDL3 examples" FORCE)
set(SDL_TEST_LIBRARY OFF CACHE BOOL "Do not build SDL3 test library" FORCE)
set(SDL_INSTALL OFF CACHE BOOL "Do not install SDL3" FORCE)

FetchContent_Declare(
    SDL3
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG release-3.4.20
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
)
FetchContent_MakeAvailable(SDL3)
# SDL_ttf's CMake package discovery requires SDL3Config.cmake even when SDL3
# was added through FetchContent. Point it at SDL3's generated build-tree config.
FetchContent_GetProperties(SDL3 SOURCE_DIR SDL3_SOURCE_DIR BINARY_DIR SDL3_BINARY_DIR)
set(SDL3_DIR "${SDL3_BINARY_DIR}" CACHE PATH "SDL3 FetchContent package config" FORCE)

# SDL3 exposes these aliases in normal builds; keep them explicit for SDL_ttf's
# package-detection guard when SDL3 is brought in through FetchContent.
if(TARGET SDL3_Headers AND NOT TARGET SDL3::Headers)
    add_library(SDL3::Headers ALIAS SDL3_Headers)
elseif(NOT TARGET SDL3::Headers)
    add_library(SDL3_Headers INTERFACE)
    target_include_directories(SDL3_Headers INTERFACE
        "${SDL3_SOURCE_DIR}/include" "${SDL3_BINARY_DIR}/include-revision")
    add_library(SDL3::Headers ALIAS SDL3_Headers)
endif()
if(NOT TARGET SDL3::SDL3)
    if(TARGET SDL3-static)
        add_library(SDL3::SDL3 ALIAS SDL3-static)
    elseif(TARGET SDL3-shared)
        add_library(SDL3::SDL3 ALIAS SDL3-shared)
    endif()
endif()
if(TARGET SDL3-shared AND NOT TARGET SDL3::SDL3-shared)
    add_library(SDL3::SDL3-shared ALIAS SDL3-shared)
endif()

# SDL_ttf provides UTF-8 text rasterization; HarfBuzz is enabled for proper
# script shaping (including right-to-left scripts). Its pinned submodules keep
# FreeType/HarfBuzz builds reproducible on Windows and Android.
# Keep SDL_ttf static on Windows as well as Android so it links against
# the SDL3 target selected above (SDL3::SDL3).
set(BUILD_SHARED_LIBS OFF)
set(SDLTTF_SAMPLES OFF CACHE BOOL "Do not build SDL_ttf samples" FORCE)
set(SDLTTF_INSTALL OFF CACHE BOOL "Do not install SDL_ttf" FORCE)
set(SDLTTF_VENDORED ON CACHE BOOL "Build pinned SDL_ttf dependencies" FORCE)
set(SDLTTF_HARFBUZZ ON CACHE BOOL "Enable complex-script text shaping" FORCE)
set(SDLTTF_PLUTOSVG OFF CACHE BOOL "Disable optional SVG emoji backend" FORCE)
FetchContent_Declare(
    SDL3_ttf
    GIT_REPOSITORY https://github.com/libsdl-org/SDL_ttf.git
    # Pin a known SDL_ttf revision whose CMake correctly detects SDL3 FetchContent targets.
    GIT_TAG 878ed6c4d7fb3f39fa80ac2500505a526e5b835c
    GIT_SHALLOW FALSE
    GIT_SUBMODULES_RECURSE TRUE
    GIT_PROGRESS TRUE
)
FetchContent_MakeAvailable(SDL3_ttf)

# cgltf is a lightweight, single-header glTF 2.0 parser. Keep it pinned so
# model-import behavior is deterministic across Windows and Android builds.
FetchContent_Declare(
    cgltf
    GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git
    GIT_TAG v1.15
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(cgltf)

# Legacy 2D physics remains available for compatibility.
set(BOX2D_SAMPLES OFF CACHE BOOL "Do not build Box2D samples" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "Do not build Box2D benchmarks" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "Do not build Box2D documentation" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "Do not build Box2D internal tests" FORCE)
set(BOX2D_PROFILE OFF CACHE BOOL "Disable Box2D profiling integration" FORCE)

FetchContent_Declare(
    box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v3.2.0
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
)
FetchContent_MakeAvailable(box2d)

# Jolt Physics 5.7.0 is pinned as a Git submodule under External/ and built as a static library.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/External/JoltPhysics/Build/CMakeLists.txt")
    message(FATAL_ERROR "JoltPhysics submodule is missing. Run: git submodule update --init --recursive")
endif()
set(JPH_BUILD_SHARED_LIBS OFF CACHE BOOL "Build Jolt as a static library" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "Use the same dynamic MSVC runtime as the engine" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "Disable Jolt LTO in the first integration" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "Do not make third-party warnings fatal" FORCE)
set(GENERATE_DEBUG_SYMBOLS OFF CACHE BOOL "Disable third-party debug symbols" FORCE)
set(ENABLE_INSTALL OFF CACHE BOOL "Do not install Jolt from the engine build" FORCE)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "Disable Jolt debug renderer" FORCE)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "Disable Jolt profiler" FORCE)
set(PROFILER_IN_DISTRIBUTION OFF CACHE BOOL "Disable Jolt profiler in distribution" FORCE)
set(JPH_USE_DX12 OFF CACHE BOOL "Do not build Jolt GPU compute backend" FORCE)
set(JPH_USE_VK OFF CACHE BOOL "Do not build Jolt GPU compute backend" FORCE)
set(JPH_USE_MTL OFF CACHE BOOL "Do not build Jolt GPU compute backend" FORCE)
set(JPH_USE_CPU_COMPUTE ON CACHE BOOL "Keep Jolt CPU compute backend" FORCE)
add_subdirectory(External/JoltPhysics/Build External/JoltPhysics/build)

# Compile the Vulkan backend's SPIR-V shaders with the Vulkan SDK.
find_program(YW_GLSLC_EXECUTABLE
    NAMES glslc
    HINTS
        "$ENV{VULKAN_SDK}/Bin"
        "E:/SDKs/VulkanSDK-1.4.363.1/Bin"
)
if(NOT YW_GLSLC_EXECUTABLE)
    message(FATAL_ERROR "glslc was not found. Set VULKAN_SDK or YW_GLSLC_EXECUTABLE.")
endif()

set(YW_SHADER_BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/Shaders")
set(YW_VERTEX_SHADER_SPV "${YW_SHADER_BINARY_DIR}/world_3d.vert.spv")
set(YW_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/world_3d.frag.spv")
set(YW_SAND_VERTEX_SHADER_SPV "${YW_SHADER_BINARY_DIR}/sand_instanced.vert.spv")
set(YW_SAND_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/sand_pbr.frag.spv")
set(YW_SKY_VERTEX_SHADER_SPV "${YW_SHADER_BINARY_DIR}/sky_fullscreen.vert.spv")
set(YW_SKY_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/sky_atmosphere.frag.spv")
set(YW_DUST_VERTEX_SHADER_SPV "${YW_SHADER_BINARY_DIR}/dust_billboard.vert.spv")
set(YW_DUST_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/dust_billboard.frag.spv")
set(YW_UI_SPRITE_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/ui_sprite.frag.spv")
set(YW_SHADOW_VERTEX_SHADER_SPV "${YW_SHADER_BINARY_DIR}/shadow_3d.vert.spv")
set(YW_SHADOW_FRAGMENT_SHADER_SPV "${YW_SHADER_BINARY_DIR}/shadow_3d.frag.spv")

add_custom_command(
    OUTPUT "${YW_VERTEX_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=vert
            -o "${YW_VERTEX_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/world_3d.vert"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/world_3d.vert"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_FRAGMENT_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/world_3d.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/world_3d.frag"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_SAND_VERTEX_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=vert
            -o "${YW_SAND_VERTEX_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sand_instanced.vert"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sand_instanced.vert"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_SAND_FRAGMENT_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_SAND_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sand_pbr.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sand_pbr.frag"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_SKY_VERTEX_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=vert
            -o "${YW_SKY_VERTEX_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sky_fullscreen.vert"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sky_fullscreen.vert"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_SKY_FRAGMENT_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_SKY_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sky_atmosphere.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/sky_atmosphere.frag"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_DUST_VERTEX_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=vert
            -o "${YW_DUST_VERTEX_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/dust_billboard.vert"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/dust_billboard.vert"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_DUST_FRAGMENT_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_DUST_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/dust_billboard.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/dust_billboard.frag"
    VERBATIM
)

add_custom_command(
    OUTPUT "${YW_UI_SPRITE_FRAGMENT_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_UI_SPRITE_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/ui_sprite.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/ui_sprite.frag"
    VERBATIM
)

add_custom_command(
    OUTPUT "${YW_SHADOW_VERTEX_SHADER_SPV}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${YW_SHADER_BINARY_DIR}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=vert
            -o "${YW_SHADOW_VERTEX_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/shadow_3d.vert"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/shadow_3d.vert"
    VERBATIM
)
add_custom_command(
    OUTPUT "${YW_SHADOW_FRAGMENT_SHADER_SPV}"
    COMMAND "${YW_GLSLC_EXECUTABLE}" --target-env=vulkan1.2 -fshader-stage=frag
            -o "${YW_SHADOW_FRAGMENT_SHADER_SPV}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/shadow_3d.frag"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/Shaders/shadow_3d.frag"
    VERBATIM
)
add_custom_target(WorldEngineShaders ALL
    DEPENDS "${YW_VERTEX_SHADER_SPV}" "${YW_FRAGMENT_SHADER_SPV}"
            "${YW_SAND_VERTEX_SHADER_SPV}" "${YW_SAND_FRAGMENT_SHADER_SPV}"
            "${YW_SKY_VERTEX_SHADER_SPV}" "${YW_SKY_FRAGMENT_SHADER_SPV}"
            "${YW_DUST_VERTEX_SHADER_SPV}" "${YW_DUST_FRAGMENT_SHADER_SPV}"
            "${YW_UI_SPRITE_FRAGMENT_SHADER_SPV}"
            "${YW_SHADOW_VERTEX_SHADER_SPV}" "${YW_SHADOW_FRAGMENT_SHADER_SPV}"
)

file(GLOB_RECURSE YW_ENGINE_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src/*.cpp"
)

# MikkTSpace is the reference tangent-space generator used by common normal-map
# baking and runtime pipelines. Keep its unmodified C source vendored and pinned.
add_library(WorldEngineMikkTSpace STATIC
    Engine/src/ThirdParty/MikkTSpace/mikktspace.c
)
target_include_directories(WorldEngineMikkTSpace PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src/ThirdParty/MikkTSpace"
)
set_target_properties(WorldEngineMikkTSpace PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    C_STANDARD 99
    C_STANDARD_REQUIRED ON
)

add_library(WorldEngine STATIC ${YW_ENGINE_SOURCES})
add_library(WorldEngine::Engine ALIAS WorldEngine)
set_target_properties(WorldEngine PROPERTIES EXPORT_NAME Engine)
add_dependencies(WorldEngine WorldEngineShaders)

target_include_directories(WorldEngine
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/include"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
        "${cgltf_SOURCE_DIR}"
)
target_link_libraries(WorldEngine PRIVATE
    SDL3::SDL3 SDL3_ttf::SDL3_ttf box2d::box2d Jolt
    meshoptimizer webp WorldEngineMikkTSpace
)
target_compile_features(WorldEngine PUBLIC cxx_std_20)
if(ANDROID)
    # Copy compiled SPIR-V into the Gradle project APK assets before packaging.
    set(WORLDENGINE_SHADER_RUNTIME_DIR "Shaders")
    # Gradle's Assets source directory is merged into the APK assets root.
    # SDL 3.4.20 resolves relative I/O paths against packaged assets on Android.
    set(WORLDENGINE_ASSET_RUNTIME_DIR ".")
    # When embedded by Pishtaz, package assets into the game's own APK.
    # Standalone Engine/AndroidTemplate builds keep the template asset destination.
    if(EXISTS "${CMAKE_SOURCE_DIR}/Android/app/src/main")
        set(WORLDENGINE_ANDROID_ASSET_DIR "${CMAKE_SOURCE_DIR}/Android/app/src/main/assets")
    else()
        set(WORLDENGINE_ANDROID_ASSET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/AndroidTemplate/app/src/main/assets")
    endif()
    set(WORLDENGINE_ANDROID_ASSET_COMMANDS)
    if(CMAKE_SOURCE_DIR STREQUAL "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz" AND
       EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Assets/Imported")
        list(APPEND WORLDENGINE_ANDROID_ASSET_COMMANDS
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazUI/PNG"
            COMMAND "${CMAKE_COMMAND}" -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Assets/Imported/UI/Kenney/PNG" "${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazUI/PNG"
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazUI/Font"
            COMMAND "${CMAKE_COMMAND}" -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Assets/Imported/UI/Kenney/Font" "${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazUI/Font"
            COMMAND "${CMAKE_COMMAND}" "-DASSET_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Assets/Imported/Textures" "-DASSET_DESTINATION_DIR=${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazTextures" -P "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Tools/copy-pbr-assets.cmake"
            COMMAND "${CMAKE_COMMAND}" "-DASSET_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Assets/Imported/Models" "-DASSET_DESTINATION_DIR=${WORLDENGINE_ANDROID_ASSET_DIR}/PishtazModels" -P "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz/Tools/copy-model-assets.cmake"
        )
    endif()

    add_custom_target(WorldEngineAndroidAssets
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_VERTEX_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/world_3d.vert.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/world_3d.frag.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SAND_VERTEX_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/sand_instanced.vert.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SAND_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/sand_pbr.frag.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SKY_VERTEX_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/sky_fullscreen.vert.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SKY_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/sky_atmosphere.frag.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_DUST_VERTEX_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/dust_billboard.vert.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_DUST_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/dust_billboard.frag.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_UI_SPRITE_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/ui_sprite.frag.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SHADOW_VERTEX_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/shadow_3d.vert.spv"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${YW_SHADOW_FRAGMENT_SHADER_SPV}" "${WORLDENGINE_ANDROID_ASSET_DIR}/Shaders/shadow_3d.frag.spv"
        ${WORLDENGINE_ANDROID_ASSET_COMMANDS}
        DEPENDS WorldEngineShaders
        VERBATIM
    )
    add_dependencies(WorldEngine WorldEngineAndroidAssets)
elseif(CMAKE_SOURCE_DIR STREQUAL "${CMAKE_CURRENT_SOURCE_DIR}/Pishtaz")
    # Pishtaz packages compiled shaders beside its executable under bin/Shaders.
    # Resolve them from SDL_GetBasePath(), not from the temporary build directory.
    set(WORLDENGINE_SHADER_RUNTIME_DIR "Shaders")
    set(WORLDENGINE_ASSET_RUNTIME_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Assets")
else()
    set(WORLDENGINE_SHADER_RUNTIME_DIR "${YW_SHADER_BINARY_DIR}")
    set(WORLDENGINE_ASSET_RUNTIME_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Assets")
endif()

target_compile_definitions(WorldEngine PRIVATE
    YW_SHADER_DIR="${WORLDENGINE_SHADER_RUNTIME_DIR}"
    YW_ASSET_DIR="${WORLDENGINE_ASSET_RUNTIME_DIR}"
)

if(WORLDENGINE_BUILD_TESTS)
    add_executable(WorldEnginePhysicsTests Tests/Physics/Box2DPhysicsTests.cpp)
    target_link_libraries(WorldEnginePhysicsTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEnginePhysicsRegression COMMAND WorldEnginePhysicsTests)

    add_executable(WorldEngineWorldPhysicsIntegrationTests
        Tests/Physics/WorldPhysicsIntegrationTests.cpp
    )
    target_link_libraries(WorldEngineWorldPhysicsIntegrationTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineWorldPhysicsIntegration COMMAND WorldEngineWorldPhysicsIntegrationTests)

    add_executable(WorldEngineMaterialSimulationTests
        Tests/World/MaterialSimulationTests.cpp
    )
    target_link_libraries(WorldEngineMaterialSimulationTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineMaterialSimulation COMMAND WorldEngineMaterialSimulationTests)

    add_executable(WorldEngineMath3DTests Tests/Renderer/Math3DTests.cpp)
    target_link_libraries(WorldEngineMath3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineMath3D COMMAND WorldEngineMath3DTests)

    add_executable(WorldEngineModelLoader3DTests Tests/Renderer/ModelLoader3DTests.cpp)
    target_link_libraries(WorldEngineModelLoader3DTests PRIVATE WorldEngine::Engine meshoptimizer)
    add_test(NAME WorldEngineModelLoader3D COMMAND WorldEngineModelLoader3DTests)

    add_executable(WorldEngineTextureMipmaps3DTests
        Tests/Renderer/TextureMipmaps3DTests.cpp
    )
    target_include_directories(WorldEngineTextureMipmaps3DTests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
    )
    target_link_libraries(WorldEngineTextureMipmaps3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineTextureMipmaps3D COMMAND WorldEngineTextureMipmaps3DTests)

    add_executable(WorldEngineEnvironmentLighting3DTests
        Tests/Renderer/EnvironmentLighting3DTests.cpp
    )
    target_include_directories(WorldEngineEnvironmentLighting3DTests PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
    )
    target_link_libraries(WorldEngineEnvironmentLighting3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineEnvironmentLighting3D COMMAND WorldEngineEnvironmentLighting3DTests)

    add_executable(WorldEngineMeshDisplacement3DTests
        Tests/Renderer/MeshDisplacement3DTests.cpp
    )
    target_link_libraries(WorldEngineMeshDisplacement3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineMeshDisplacement3D COMMAND WorldEngineMeshDisplacement3DTests)

    add_executable(WorldEngineCanvas2DTests Tests/UI/Canvas2DTests.cpp)
    target_link_libraries(WorldEngineCanvas2DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineCanvas2D COMMAND WorldEngineCanvas2DTests)

    add_executable(WorldEngineVehiclePhysics3DTests Tests/Physics/VehiclePhysics3DTests.cpp)
    target_link_libraries(WorldEngineVehiclePhysics3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineVehiclePhysics3D COMMAND WorldEngineVehiclePhysics3DTests)
    if(MSVC)
        target_compile_options(WorldEngineVehiclePhysics3DTests PRIVATE /W4 /permissive- /Zc:preprocessor)
    else()
        target_compile_options(WorldEngineVehiclePhysics3DTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_executable(WorldEnginePhysics3DTests Tests/Physics/Physics3DTests.cpp)
    target_link_libraries(WorldEnginePhysics3DTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEnginePhysics3D COMMAND WorldEnginePhysics3DTests)

    add_executable(WorldEngineBPSTests Tests/Physics/BPSTests.cpp)
    target_link_libraries(WorldEngineBPSTests PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineBPS COMMAND WorldEngineBPSTests)

    add_executable(WorldEngineBPSClumpQuickTest Tests/Physics/BPSClumpQuickTest.cpp)
    target_link_libraries(WorldEngineBPSClumpQuickTest PRIVATE WorldEngine::Engine)
    add_test(NAME WorldEngineBPSClumpQuick COMMAND WorldEngineBPSClumpQuickTest)

    add_executable(WorldEngineBPSNextMassPropertiesTests
        Tests/Physics/BPSNextMassPropertiesTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextMassPropertiesTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextMassProperties
        COMMAND WorldEngineBPSNextMassPropertiesTests
    )

    add_executable(WorldEngineBPSNextParticleGeometryTests
        Tests/Physics/BPSNextParticleGeometryTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextParticleGeometryTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextParticleGeometry
        COMMAND WorldEngineBPSNextParticleGeometryTests
    )

    add_executable(WorldEngineBPSNextConvexCollisionTests
        Tests/Physics/BPSNextConvexCollisionTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextConvexCollisionTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextConvexCollision
        COMMAND WorldEngineBPSNextConvexCollisionTests
    )

    add_executable(WorldEngineBPSNextBroadPhaseTests
        Tests/Physics/BPSNextBroadPhaseTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextBroadPhaseTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextBroadPhase
        COMMAND WorldEngineBPSNextBroadPhaseTests
    )

    add_executable(WorldEngineBPSNextContactManifoldTests
        Tests/Physics/BPSNextContactManifoldTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextContactManifoldTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextContactManifold
        COMMAND WorldEngineBPSNextContactManifoldTests
    )

    add_executable(WorldEngineBPSNextContactSolverTests
        Tests/Physics/BPSNextContactSolverTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextContactSolverTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextContactSolver
        COMMAND WorldEngineBPSNextContactSolverTests
    )

    add_executable(WorldEngineBPSNextContactPersistenceTests
        Tests/Physics/BPSNextContactPersistenceTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextContactPersistenceTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextContactPersistence
        COMMAND WorldEngineBPSNextContactPersistenceTests
    )

    add_executable(WorldEngineBPSNextSimulationWorldTests
        Tests/Physics/BPSNextSimulationWorldTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextSimulationWorldTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextSimulationWorld
        COMMAND WorldEngineBPSNextSimulationWorldTests
    )

    add_executable(WorldEngineBPSNextPhysicsValidationTests
        Tests/Physics/BPSNextPhysicsValidationTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextPhysicsValidationTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextPhysicsValidation
        COMMAND WorldEngineBPSNextPhysicsValidationTests
    )

    add_executable(WorldEngineBPSNextCcdTests
        Tests/Physics/BPSNextCcdTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextCcdTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextCcd
        COMMAND WorldEngineBPSNextCcdTests
    )

    add_executable(WorldEngineBPSNextParticleNetworkTests
        Tests/Physics/BPSNextParticleNetworkTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextParticleNetworkTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextParticleNetwork
        COMMAND WorldEngineBPSNextParticleNetworkTests
    )

    add_executable(WorldEngineBPSNextBranchingEngineTests
        Tests/Physics/BPSNextBranchingEngineTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextBranchingEngineTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextBranchingEngine
        COMMAND WorldEngineBPSNextBranchingEngineTests
    )

    add_executable(WorldEngineBPSNextDemBridgeTests
        Tests/Physics/BPSNextDemBridgeTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextDemBridgeTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextDemBridge
        COMMAND WorldEngineBPSNextDemBridgeTests
    )

    add_executable(WorldEngineBPSNextGrainPopulationTests
        Tests/Physics/BPSNextGrainPopulationTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextGrainPopulationTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextGrainPopulation
        COMMAND WorldEngineBPSNextGrainPopulationTests
    )

    add_executable(WorldEngineBPSProbeSystemTests
        Tests/Physics/BPSProbeSystemTests.cpp
    )
    target_link_libraries(WorldEngineBPSProbeSystemTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSProbeSystem
        COMMAND WorldEngineBPSProbeSystemTests
    )

    add_executable(WorldEngineBPSNextAdaptiveResolutionTests
        Tests/Physics/BPSNextAdaptiveResolutionTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextAdaptiveResolutionTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextAdaptiveResolution
        COMMAND WorldEngineBPSNextAdaptiveResolutionTests
    )

    add_executable(WorldEngineBPSNextMergingEngineTests
        Tests/Physics/BPSNextMergingEngineTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextMergingEngineTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextMergingEngine
        COMMAND WorldEngineBPSNextMergingEngineTests
    )

    add_executable(WorldEngineBPSNextGranularContactTests
        Tests/Physics/BPSNextGranularContactTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextGranularContactTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextGranularContact
        COMMAND WorldEngineBPSNextGranularContactTests
    )

    add_executable(WorldEngineBPSNextParticleLifecycleTests
        Tests/Physics/BPSNextParticleLifecycleTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextParticleLifecycleTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextParticleLifecycle
        COMMAND WorldEngineBPSNextParticleLifecycleTests
    )

    add_executable(WorldEngineBPSNextSandWorldTests
        Tests/Physics/BPSNextSandWorldTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextSandWorldTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextSandWorld
        COMMAND WorldEngineBPSNextSandWorldTests
    )

    add_executable(WorldEngineBPSNextSandLabMigrationTests
        Tests/Physics/BPSNextSandLabMigrationTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextSandLabMigrationTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextSandLabMigration
        COMMAND WorldEngineBPSNextSandLabMigrationTests
    )

    add_executable(WorldEngineBPSNextRestingHeapDiagnostic
        Tests/Physics/BPSNextRestingHeapDiagnostic.cpp
    )
    target_link_libraries(WorldEngineBPSNextRestingHeapDiagnostic PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextRestingHeapDiagnostic
        COMMAND WorldEngineBPSNextRestingHeapDiagnostic
    )

    add_executable(WorldEngineBPSNextValidationBenchmarkTests
        Tests/Physics/BPSNextValidationBenchmarkTests.cpp
    )
    target_link_libraries(WorldEngineBPSNextValidationBenchmarkTests PRIVATE WorldEngine::Engine)
    add_test(
        NAME WorldEngineBPSNextValidationBenchmark
        COMMAND WorldEngineBPSNextValidationBenchmarkTests
    )

endif()

if(MSVC)
    foreach(target WorldEnginePhysicsTests WorldEngineWorldPhysicsIntegrationTests
                   WorldEngineMaterialSimulationTests WorldEngineMath3DTests
                   WorldEngineModelLoader3DTests WorldEngineCanvas2DTests WorldEnginePhysics3DTests WorldEngineBPSTests
                   WorldEngineBPSClumpQuickTest WorldEngineBPSNextMassPropertiesTests
                   WorldEngineBPSNextParticleGeometryTests
                   WorldEngineBPSNextConvexCollisionTests
                   WorldEngineBPSNextBroadPhaseTests
                   WorldEngineBPSNextContactManifoldTests
                   WorldEngineBPSNextContactSolverTests
                   WorldEngineBPSNextContactPersistenceTests
                   WorldEngineBPSNextSimulationWorldTests
                   WorldEngineBPSNextPhysicsValidationTests
                   WorldEngineBPSNextCcdTests
                   WorldEngineBPSNextParticleNetworkTests
                   WorldEngineBPSNextBranchingEngineTests
                   WorldEngineBPSNextDemBridgeTests
                   WorldEngineBPSNextGrainPopulationTests
                   WorldEngineBPSProbeSystemTests
                   WorldEngineBPSNextAdaptiveResolutionTests
                   WorldEngineBPSNextMergingEngineTests
                   WorldEngineBPSNextGranularContactTests
                   WorldEngineBPSNextParticleLifecycleTests
                   WorldEngineBPSNextSandWorldTests
                   WorldEngineBPSNextSandLabMigrationTests
                   WorldEngineBPSNextValidationBenchmarkTests
                   WorldEngineBPSNextRestingHeapDiagnostic)
        if(TARGET ${target})
            target_compile_options(${target} PRIVATE /W4 /permissive- /Zc:preprocessor)
        endif()
    endforeach()
else()
    foreach(target WorldEnginePhysicsTests WorldEngineWorldPhysicsIntegrationTests
                   WorldEngineMaterialSimulationTests WorldEngineMath3DTests
                   WorldEngineCanvas2DTests WorldEnginePhysics3DTests WorldEngineBPSTests
                   WorldEngineBPSClumpQuickTest WorldEngineBPSNextMassPropertiesTests
                   WorldEngineBPSNextParticleGeometryTests
                   WorldEngineBPSNextConvexCollisionTests
                   WorldEngineBPSNextBroadPhaseTests
                   WorldEngineBPSNextContactManifoldTests
                   WorldEngineBPSNextContactSolverTests
                   WorldEngineBPSNextContactPersistenceTests
                   WorldEngineBPSNextSimulationWorldTests
                   WorldEngineBPSNextPhysicsValidationTests
                   WorldEngineBPSNextCcdTests
                   WorldEngineBPSNextParticleNetworkTests
                   WorldEngineBPSNextBranchingEngineTests
                   WorldEngineBPSNextDemBridgeTests
                   WorldEngineBPSNextGrainPopulationTests
                   WorldEngineBPSProbeSystemTests
                   WorldEngineBPSNextAdaptiveResolutionTests
                   WorldEngineBPSNextMergingEngineTests
                   WorldEngineBPSNextGranularContactTests
                   WorldEngineBPSNextParticleLifecycleTests
                   WorldEngineBPSNextSandWorldTests
                   WorldEngineBPSNextSandLabMigrationTests
                   WorldEngineBPSNextValidationBenchmarkTests
                   WorldEngineBPSNextRestingHeapDiagnostic)
        if(TARGET ${target})
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
    endforeach()
endif()


# Your World is a separate application consuming the same finalized Engine.
# Do not add it when WorldEngine is embedded by another game (for example Pishtaz).
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Game/YourWorld/YourWorldApplication.cpp")
    set(YOURWORLD_SOURCES
        Game/Sandbox/main.cpp
        Game/YourWorld/YourWorldApplication.cpp
    )
    if(ANDROID)
        add_library(main SHARED EXCLUDE_FROM_ALL ${YOURWORLD_SOURCES})
        set(YOURWORLD_TARGET main)
    else()
        add_executable(YourWorldGame EXCLUDE_FROM_ALL ${YOURWORLD_SOURCES})
        set(YOURWORLD_TARGET YourWorldGame)
    endif()

    target_link_libraries(${YOURWORLD_TARGET} PRIVATE WorldEngine::Engine SDL3::SDL3)
    target_compile_features(${YOURWORLD_TARGET} PRIVATE cxx_std_20)
    if(MSVC)
        target_compile_options(${YOURWORLD_TARGET} PRIVATE /W4 /permissive- /Zc:preprocessor)
    else()
        target_compile_options(${YOURWORLD_TARGET} PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    set_target_properties(${YOURWORLD_TARGET} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin"
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
    )

    if(NOT ANDROID)
        # Keep the full game asset tree beside the executable for portable builds.
        add_custom_command(TARGET ${YOURWORLD_TARGET} POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                    "${CMAKE_CURRENT_SOURCE_DIR}/Assets"
                    "$<TARGET_FILE_DIR:${YOURWORLD_TARGET}>/Assets"
            COMMAND "${CMAKE_COMMAND}" -E copy_directory
                    "${YW_SHADER_BINARY_DIR}"
                    "$<TARGET_FILE_DIR:${YOURWORLD_TARGET}>/Shaders"
            COMMENT "Staging Your World runtime assets and Engine shaders"
            VERBATIM
        )
    endif()
endif()
