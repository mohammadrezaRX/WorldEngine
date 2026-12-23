#include "YourWorld/Core/Engine.hpp"

#include <cstdlib>
#include <iostream>

int main() {
    yw::Engine engine;

    if (!engine.initialize()) {
        std::cerr << "Your World Engine failed to initialize.\n";
        return EXIT_FAILURE;
    }

    return engine.run();
}
