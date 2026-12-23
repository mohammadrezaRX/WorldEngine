cmake_minimum_required(VERSION 3.26)

project(YourWorldEngine
    VERSION 0.2.0
    DESCRIPTION "Your World Engine - 2D object and physics sandbox"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# SDL3 is used for the operating-system window and the first 2D renderer backend.
# Engine public headers do not expose SDL types.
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

add_library(YourWorldEngine STATIC
    Engine/src/Core/Engine.cpp
    Engine/src/Platform/Window.cpp
    Engine/src/Renderer/Renderer.cpp
    Engine/src/World/World2D.cpp
    Engine/src/Physics/PhysicsWorld2D.cpp
)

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