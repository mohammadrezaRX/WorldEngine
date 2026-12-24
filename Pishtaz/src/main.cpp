#if defined(__ANDROID__)
#include <SDL3/SDL_main.h>
#endif

#include "YourWorld/Core/Engine.hpp"
#include "PishtazApplication.hpp"

#include <cstdlib>
#include <iostream>

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;

    yw::Engine engine;
    yw::EngineConfig config;
    config.windowTitle = "Pishtaz | First Drive Prototype";
    config.windowWidth = 1280;
    config.windowHeight = 720;
    if (!engine.initialize(config)) {
        std::cerr << "WorldEngine failed to initialize Pishtaz.\n";
        return EXIT_FAILURE;
    }

    pishtaz::PishtazApplication application;
    return engine.run(application);
}
