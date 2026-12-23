cmake_minimum_required(VERSION 3.26)

project(YourWorldEngine
    VERSION 0.9.0
    DESCRIPTION "Your World Engine - OpenGL 3D rendering and world foundation with legacy 2D simulation"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# SDL3 owns the window/event layer and creates the OpenGL context.
# The legacy Renderer2D backend remains available; Engine now boots Renderer3D.
# Engine public headers do not expose SDL or OpenGL types.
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
# Box2D 3.2.0: robust 2D rigid-body backend, pinned for reproducible builds.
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

file(GLOB_RECURSE YW_ENGINE_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src/*.cpp"
)

add_library(YourWorldEngine STATIC ${YW_ENGINE_SOURCES})

add_library(YourWorld::Engine ALIAS YourWorldEngine)

target_include_directories(YourWorldEngine
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/include"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/Engine/src"
)

target_link_libraries(YourWorldEngine PRIVATE SDL3::SDL3)
target_compile_features(YourWorldEngine PUBLIC cxx_std_20)

add_executable(YourWorldSandbox
    Game/Sandbox/main.cpp
)
target_link_libraries(YourWorldSandbox PRIVATE YourWorld::Engine)

if(MSVC)
    target_compile_options(YourWorldEngine PRIVATE /W4 /permissive- /Zc:preprocessor)
    target_compile_options(YourWorldSandbox PRIVATE /W4 /permissive- /Zc:preprocessor)
else()
    target_compile_options(YourWorldEngine PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(YourWorldSandbox PRIVATE -Wall -Wextra -Wpedantic)
endif()

set_target_properties(YourWorldSandbox PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

include(CTest)

# Physics backend is private: public YourWorld headers do not expose Box2D types.
target_link_libraries(YourWorldEngine PRIVATE box2d::box2d)

# Dedicated physics testbed. It uses the engine's Box2D adapter and SDL3 presentation.
add_executable(YourWorldPhysicsSandbox
    Game/Sandbox/PhysicsSandbox.cpp
)
target_link_libraries(YourWorldPhysicsSandbox PRIVATE YourWorld::Engine SDL3::SDL3)
set_target_properties(YourWorldPhysicsSandbox PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

if(BUILD_TESTING)
    add_executable(YourWorldPhysicsTests
        Tests/Physics/Box2DPhysicsTests.cpp
    )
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

    add_executable(YourWorldMath3DTests
        Tests/Renderer/Math3DTests.cpp
    )
    target_link_libraries(YourWorldMath3DTests PRIVATE YourWorld::Engine)
    add_test(NAME YourWorldMath3D COMMAND YourWorldMath3DTests)
endif()
if(MSVC)
    target_compile_options(YourWorldPhysicsSandbox PRIVATE /W4 /permissive- /Zc:preprocessor)
    if(TARGET YourWorldPhysicsTests)
        target_compile_options(YourWorldPhysicsTests PRIVATE /W4 /permissive- /Zc:preprocessor)
    endif()
    if(TARGET YourWorldWorldPhysicsIntegrationTests)
        target_compile_options(YourWorldWorldPhysicsIntegrationTests PRIVATE /W4 /permissive- /Zc:preprocessor)
    endif()
    if(TARGET YourWorldMaterialSimulationTests)
        target_compile_options(YourWorldMaterialSimulationTests PRIVATE /W4 /permissive- /Zc:preprocessor)
    endif()
    if(TARGET YourWorldMath3DTests)
        target_compile_options(YourWorldMath3DTests PRIVATE /W4 /permissive- /Zc:preprocessor)
    endif()
else()
    target_compile_options(YourWorldPhysicsSandbox PRIVATE -Wall -Wextra -Wpedantic)
    if(TARGET YourWorldPhysicsTests)
        target_compile_options(YourWorldPhysicsTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET YourWorldWorldPhysicsIntegrationTests)
        target_compile_options(YourWorldWorldPhysicsIntegrationTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET YourWorldMaterialSimulationTests)
        target_compile_options(YourWorldMaterialSimulationTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET YourWorldMath3DTests)
        target_compile_options(YourWorldMath3DTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()