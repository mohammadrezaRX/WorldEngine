#include "YourWorld/Core/Engine.hpp"
#include "YourWorldApplication.hpp"

#include <cstdlib>
#include <iostream>

int main() {
    yw::Engine engine;
    yw::EngineConfig config;
    config.windowTitle = "Your World";
    config.windowWidth = 1280;
    config.windowHeight = 720;

    if (!engine.initialize(config)) {
        std::cerr << "WorldEngine failed to initialize Your World.\n";
        return EXIT_FAILURE;
    }

    yw::YourWorldApplication application;
    return engine.run(application);
}
