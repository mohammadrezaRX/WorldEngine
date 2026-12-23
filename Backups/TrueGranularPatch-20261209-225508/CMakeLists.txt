cmake_minimum_required(VERSION 3.26)

project(YourWorldEngine
    VERSION 1.0.0
    DESCRIPTION "Your World Engine - Vulkan 3D rendering, Jolt 3D physics and legacy 2D systems"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# SDL3 owns the window/event layer and its GPU API uses the Vulkan backend.
# Public engine interfaces do not expose SDL, Vulkan or Jolt types.
set(SDL_SHARED OFF CACHE BOOL "Build SDL3 as a shared library" FORCE)
set(SDL_STATIC ON CACHE BOOL "Build SDL3 as a static library" FORCE)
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

# Jolt Physics 5.7.0 is vendored under External/ and built as a static library.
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
add_custom_target(YourWorldShaders ALL
    DEPENDS "${YW_VERTEX_SHADER_SPV}" "${YW_FRAGMENT_SHADER_SPV}"
            "${YW_SAND_VERTEX_SHADER_SPV}" "${YW_SAND_FRAGMENT_SHADER_SPV}"
            "${YW_SKY_VERTEX_SHADER_SPV}" "${YW_SKY_FRAGMENT_SHADER_SPV}"
            "${YW_DUST_VERTEX_SHADER_SPV}" "${YW_DUST_FRAGMENT_SHADER_SPV}"
)

file(GLOB_RECURSE YW_ENGINE_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src/*.cpp"
)

add_library(YourWorldEngine STATIC ${YW_ENGINE_SOURCES})
add_library(YourWorld::Engine ALIAS YourWorldEngine)
add_dependencies(YourWorldEngine YourWorldShaders)

target_include_directories(YourWorldEngine
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/include"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
)
target_link_libraries(YourWorldEngine PRIVATE SDL3::SDL3 box2d::box2d Jolt)
target_compile_features(YourWorldEngine PUBLIC cxx_std_20)
target_compile_definitions(YourWorldEngine PRIVATE
    YW_SHADER_DIR="${YW_SHADER_BINARY_DIR}"
    YW_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Assets"
)

add_executable(YourWorldSandbox Game/Sandbox/main.cpp)
target_link_libraries(YourWorldSandbox PRIVATE YourWorld::Engine)

# Compatibility launch target for the integrated SandLab application.
# Internal BPSNext representatives stay invisible; Engine.cpp renders the continuous sand surface.
add_executable(YourWorldBPSNextSandbox Game/Sandbox/BPSNextSandbox.cpp)
target_include_directories(YourWorldBPSNextSandbox PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
)
target_link_libraries(YourWorldBPSNextSandbox PRIVATE YourWorld::Engine)
set_target_properties(YourWorldBPSNextSandbox PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

if(MSVC)
    target_compile_options(YourWorldEngine PRIVATE /W4 /permissive- /Zc:preprocessor)
    target_compile_options(YourWorldSandbox PRIVATE /W4 /permissive- /Zc:preprocessor)
    target_compile_options(YourWorldBPSNextSandbox PRIVATE /W4 /permissive- /Zc:preprocessor)
else()
    target_compile_options(YourWorldEngine PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(YourWorldSandbox PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(YourWorldBPSNextSandbox PRIVATE -Wall -Wextra -Wpedantic)
endif()

set_target_properties(YourWorldSandbox PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

include(CTest)

# Legacy 2D physics testbed.
add_executable(YourWorldPhysicsSandbox Game/Sandbox/PhysicsSandbox.cpp)
target_link_libraries(YourWorldPhysicsSandbox PRIVATE YourWorld::Engine SDL3::SDL3)
set_target_properties(YourWorldPhysicsSandbox PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

if(BUILD_TESTING)
    add_executable(YourWorldPhysicsTests Tests/Physics/Box2DPhysicsTests.cpp)
    target_link_libraries(YourWorldPhysicsTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldPhysicsRegression COMMAND YourWorldPhysicsTests)

    add_executable(YourWorldWorldPhysicsIntegrationTests
        Tests/Physics/WorldPhysicsIntegrationTests.cpp
    )
    target_link_libraries(YourWorldWorldPhysicsIntegrationTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldWorldPhysicsIntegration COMMAND YourWorldWorldPhysicsIntegrationTests)

    add_executable(YourWorldMaterialSimulationTests
        Tests/World/MaterialSimulationTests.cpp
    )
    target_link_libraries(YourWorldMaterialSimulationTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldMaterialSimulation COMMAND YourWorldMaterialSimulationTests)

    add_executable(YourWorldMath3DTests Tests/Renderer/Math3DTests.cpp)
    target_link_libraries(YourWorldMath3DTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldMath3D COMMAND YourWorldMath3DTests)

    add_executable(YourWorldPhysics3DTests Tests/Physics/Physics3DTests.cpp)
    target_link_libraries(YourWorldPhysics3DTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldPhysics3D COMMAND YourWorldPhysics3DTests)

    add_executable(YourWorldBPSTests Tests/Physics/BPSTests.cpp)
    target_link_libraries(YourWorldBPSTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldBPS COMMAND YourWorldBPSTests)

    add_executable(YourWorldBPSClumpQuickTest Tests/Physics/BPSClumpQuickTest.cpp)
    target_link_libraries(YourWorldBPSClumpQuickTest PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldBPSClumpQuick COMMAND YourWorldBPSClumpQuickTest)

    add_executable(YourWorldBPSNextMassPropertiesTests
        Tests/Physics/BPSNextMassPropertiesTests.cpp
    )
    target_link_libraries(YourWorldBPSNextMassPropertiesTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextMassProperties
        COMMAND YourWorldBPSNextMassPropertiesTests
    )

    add_executable(YourWorldBPSNextParticleGeometryTests
        Tests/Physics/BPSNextParticleGeometryTests.cpp
    )
    target_link_libraries(YourWorldBPSNextParticleGeometryTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextParticleGeometry
        COMMAND YourWorldBPSNextParticleGeometryTests
    )

    add_executable(YourWorldBPSNextConvexCollisionTests
        Tests/Physics/BPSNextConvexCollisionTests.cpp
    )
    target_link_libraries(YourWorldBPSNextConvexCollisionTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextConvexCollision
        COMMAND YourWorldBPSNextConvexCollisionTests
    )

    add_executable(YourWorldBPSNextBroadPhaseTests
        Tests/Physics/BPSNextBroadPhaseTests.cpp
    )
    target_link_libraries(YourWorldBPSNextBroadPhaseTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextBroadPhase
        COMMAND YourWorldBPSNextBroadPhaseTests
    )

    add_executable(YourWorldBPSNextContactManifoldTests
        Tests/Physics/BPSNextContactManifoldTests.cpp
    )
    target_link_libraries(YourWorldBPSNextContactManifoldTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextContactManifold
        COMMAND YourWorldBPSNextContactManifoldTests
    )

    add_executable(YourWorldBPSNextContactSolverTests
        Tests/Physics/BPSNextContactSolverTests.cpp
    )
    target_link_libraries(YourWorldBPSNextContactSolverTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextContactSolver
        COMMAND YourWorldBPSNextContactSolverTests
    )

    add_executable(YourWorldBPSNextContactPersistenceTests
        Tests/Physics/BPSNextContactPersistenceTests.cpp
    )
    target_link_libraries(YourWorldBPSNextContactPersistenceTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextContactPersistence
        COMMAND YourWorldBPSNextContactPersistenceTests
    )

    add_executable(YourWorldBPSNextSimulationWorldTests
        Tests/Physics/BPSNextSimulationWorldTests.cpp
    )
    target_link_libraries(YourWorldBPSNextSimulationWorldTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextSimulationWorld
        COMMAND YourWorldBPSNextSimulationWorldTests
    )

    add_executable(YourWorldBPSNextPhysicsValidationTests
        Tests/Physics/BPSNextPhysicsValidationTests.cpp
    )
    target_link_libraries(YourWorldBPSNextPhysicsValidationTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextPhysicsValidation
        COMMAND YourWorldBPSNextPhysicsValidationTests
    )

    add_executable(YourWorldBPSNextCcdTests
        Tests/Physics/BPSNextCcdTests.cpp
    )
    target_link_libraries(YourWorldBPSNextCcdTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextCcd
        COMMAND YourWorldBPSNextCcdTests
    )

    add_executable(YourWorldBPSNextParticleNetworkTests
        Tests/Physics/BPSNextParticleNetworkTests.cpp
    )
    target_link_libraries(YourWorldBPSNextParticleNetworkTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextParticleNetwork
        COMMAND YourWorldBPSNextParticleNetworkTests
    )

    add_executable(YourWorldBPSNextBranchingEngineTests
        Tests/Physics/BPSNextBranchingEngineTests.cpp
    )
    target_link_libraries(YourWorldBPSNextBranchingEngineTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextBranchingEngine
        COMMAND YourWorldBPSNextBranchingEngineTests
    )

    add_executable(YourWorldBPSNextDemBridgeTests
        Tests/Physics/BPSNextDemBridgeTests.cpp
    )
    target_link_libraries(YourWorldBPSNextDemBridgeTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextDemBridge
        COMMAND YourWorldBPSNextDemBridgeTests
    )

    add_executable(YourWorldBPSNextGrainPopulationTests
        Tests/Physics/BPSNextGrainPopulationTests.cpp
    )
    target_link_libraries(YourWorldBPSNextGrainPopulationTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextGrainPopulation
        COMMAND YourWorldBPSNextGrainPopulationTests
    )

    add_executable(YourWorldBPSNextAdaptiveResolutionTests
        Tests/Physics/BPSNextAdaptiveResolutionTests.cpp
    )
    target_link_libraries(YourWorldBPSNextAdaptiveResolutionTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextAdaptiveResolution
        COMMAND YourWorldBPSNextAdaptiveResolutionTests
    )

    add_executable(YourWorldBPSNextMergingEngineTests
        Tests/Physics/BPSNextMergingEngineTests.cpp
    )
    target_link_libraries(YourWorldBPSNextMergingEngineTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextMergingEngine
        COMMAND YourWorldBPSNextMergingEngineTests
    )

    add_executable(YourWorldBPSNextGranularContactTests
        Tests/Physics/BPSNextGranularContactTests.cpp
    )
    target_link_libraries(YourWorldBPSNextGranularContactTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextGranularContact
        COMMAND YourWorldBPSNextGranularContactTests
    )

    add_executable(YourWorldBPSNextParticleLifecycleTests
        Tests/Physics/BPSNextParticleLifecycleTests.cpp
    )
    target_link_libraries(YourWorldBPSNextParticleLifecycleTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextParticleLifecycle
        COMMAND YourWorldBPSNextParticleLifecycleTests
    )

    add_executable(YourWorldBPSNextSandWorldTests
        Tests/Physics/BPSNextSandWorldTests.cpp
    )
    target_link_libraries(YourWorldBPSNextSandWorldTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextSandWorld
        COMMAND YourWorldBPSNextSandWorldTests
    )

    add_executable(YourWorldBPSNextSandLabMigrationTests
        Tests/Physics/BPSNextSandLabMigrationTests.cpp
    )
    target_link_libraries(YourWorldBPSNextSandLabMigrationTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextSandLabMigration
        COMMAND YourWorldBPSNextSandLabMigrationTests
    )

    add_executable(YourWorldBPSNextRestingHeapDiagnostic
        Tests/Physics/BPSNextRestingHeapDiagnostic.cpp
    )
    target_link_libraries(YourWorldBPSNextRestingHeapDiagnostic PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextRestingHeapDiagnostic
        COMMAND YourWorldBPSNextRestingHeapDiagnostic
    )

    add_executable(YourWorldBPSNextValidationBenchmarkTests
        Tests/Physics/BPSNextValidationBenchmarkTests.cpp
    )
    target_link_libraries(YourWorldBPSNextValidationBenchmarkTests PRIVATE YourWorld::Engine)
    add_test(
        NAME YourWorldBPSNextValidationBenchmark
        COMMAND YourWorldBPSNextValidationBenchmarkTests
    )

endif()

if(MSVC)
    target_compile_options(YourWorldPhysicsSandbox PRIVATE /W4 /permissive- /Zc:preprocessor)
    foreach(target YourWorldPhysicsTests YourWorldWorldPhysicsIntegrationTests
                   YourWorldMaterialSimulationTests YourWorldMath3DTests
                   YourWorldPhysics3DTests YourWorldBPSTests
                   YourWorldBPSClumpQuickTest YourWorldBPSNextMassPropertiesTests
                   YourWorldBPSNextParticleGeometryTests
                   YourWorldBPSNextConvexCollisionTests
                   YourWorldBPSNextBroadPhaseTests
                   YourWorldBPSNextContactManifoldTests
                   YourWorldBPSNextContactSolverTests
                   YourWorldBPSNextContactPersistenceTests
                   YourWorldBPSNextSimulationWorldTests
                   YourWorldBPSNextPhysicsValidationTests
                   YourWorldBPSNextCcdTests
                   YourWorldBPSNextParticleNetworkTests
                   YourWorldBPSNextBranchingEngineTests
                   YourWorldBPSNextDemBridgeTests
                   YourWorldBPSNextGrainPopulationTests
                   YourWorldBPSNextAdaptiveResolutionTests
                   YourWorldBPSNextMergingEngineTests
                   YourWorldBPSNextGranularContactTests
                   YourWorldBPSNextParticleLifecycleTests
                   YourWorldBPSNextSandWorldTests
                   YourWorldBPSNextSandLabMigrationTests
                   YourWorldBPSNextValidationBenchmarkTests
                   YourWorldBPSNextRestingHeapDiagnostic)
        if(TARGET ${target})
            target_compile_options(${target} PRIVATE /W4 /permissive- /Zc:preprocessor)
        endif()
    endforeach()
else()
    target_compile_options(YourWorldPhysicsSandbox PRIVATE -Wall -Wextra -Wpedantic)
    foreach(target YourWorldPhysicsTests YourWorldWorldPhysicsIntegrationTests
                   YourWorldMaterialSimulationTests YourWorldMath3DTests
                   YourWorldPhysics3DTests YourWorldBPSTests
                   YourWorldBPSClumpQuickTest YourWorldBPSNextMassPropertiesTests
                   YourWorldBPSNextParticleGeometryTests
                   YourWorldBPSNextConvexCollisionTests
                   YourWorldBPSNextBroadPhaseTests
                   YourWorldBPSNextContactManifoldTests
                   YourWorldBPSNextContactSolverTests
                   YourWorldBPSNextContactPersistenceTests
                   YourWorldBPSNextSimulationWorldTests
                   YourWorldBPSNextPhysicsValidationTests
                   YourWorldBPSNextCcdTests
                   YourWorldBPSNextParticleNetworkTests
                   YourWorldBPSNextBranchingEngineTests
                   YourWorldBPSNextDemBridgeTests
                   YourWorldBPSNextGrainPopulationTests
                   YourWorldBPSNextAdaptiveResolutionTests
                   YourWorldBPSNextMergingEngineTests
                   YourWorldBPSNextGranularContactTests
                   YourWorldBPSNextParticleLifecycleTests
                   YourWorldBPSNextSandWorldTests
                   YourWorldBPSNextSandLabMigrationTests
                   YourWorldBPSNextValidationBenchmarkTests
                   YourWorldBPSNextRestingHeapDiagnostic)
        if(TARGET ${target})
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
    endforeach()
endif()
