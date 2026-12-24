cmake_minimum_required(VERSION 3.26)

project(Pishtaz
    VERSION 0.1.0
    DESCRIPTION "Pishtaz first playable driving prototype"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(WORLDENGINE_BUILD_TESTS OFF CACHE BOOL "Do not build engine tests with the game" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "Do not build engine tests with the game" FORCE)

get_filename_component(WORLDENGINE_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
add_subdirectory("${WORLDENGINE_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/WorldEngineBuild")

set(PISHTAZ_SOURCES
    src/main.cpp
    src/PishtazApplication.cpp
    src/GlbModelLoader.cpp
)

if(ANDROID)
    # SDLActivity loads libmain.so and calls the SDL_main entry point.
    add_library(main SHARED ${PISHTAZ_SOURCES})
    set(PISHTAZ_TARGET main)
else()
    add_executable(PishtazGame ${PISHTAZ_SOURCES})
    set(PISHTAZ_TARGET PishtazGame)
endif()

target_link_libraries(${PISHTAZ_TARGET} PRIVATE WorldEngine::Engine SDL3::SDL3 meshoptimizer)
target_include_directories(${PISHTAZ_TARGET} PRIVATE
    "${WORLDENGINE_ROOT}/Engine/ThirdParty/cgltf")
target_compile_definitions(${PISHTAZ_TARGET} PRIVATE
    PISHTAZ_UI_ASSET_DIR="Assets/Imported/UI/Kenney"
    PISHTAZ_TEXTURE_ASSET_DIR="Assets/Imported/Textures"
    PISHTAZ_MODEL_ASSET_DIR="Assets/Imported/Models")

if(MSVC)
    target_compile_options(${PISHTAZ_TARGET} PRIVATE /W4 /permissive- /Zc:preprocessor)
else()
    target_compile_options(${PISHTAZ_TARGET} PRIVATE -Wall -Wextra -Wpedantic)
endif()

set_target_properties(${PISHTAZ_TARGET} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
)

if(NOT ANDROID)
    # Copy imported runtime assets beside the executable. Desktop code resolves
    # these paths from SDL_GetBasePath(), not from the temporary CI checkout.
    add_custom_command(TARGET ${PISHTAZ_TARGET} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_CURRENT_LIST_DIR}/Assets/Imported"
            "$<TARGET_FILE_DIR:${PISHTAZ_TARGET}>/Assets/Imported"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_CURRENT_BINARY_DIR}/WorldEngineBuild/Shaders"
            "$<TARGET_FILE_DIR:${PISHTAZ_TARGET}>/Shaders"
        COMMENT "Copying Pishtaz runtime assets and SPIR-V shaders beside the executable"
        VERBATIM
    )
endif()
