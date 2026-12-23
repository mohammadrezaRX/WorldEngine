# WorldEngine Architecture

## Project boundary

WorldEngine is a reusable C++20 engine library. It does not own a game executable,
gameplay scene, vehicle rules, campaign, or a particular project's startup scene.
Each consuming game supplies its own yw::Application implementation and links
against WorldEngine::Engine.

A consuming project's CMake file can include this repository as a subdirectory
and link its game target to WorldEngine::Engine.

## Runtime ownership

- Engine owns the SDL3 window, SDL GPU renderer configured for Vulkan, and frame lifecycle.
- Application is implemented by the consuming game. It receives input events,
  frame delta time, the renderer and a camera.
- The game owns its scene, gameplay state, save data, and physics-world lifetime.
- Engine modules under Engine/include/YourWorld expose math, world objects,
  rendering, physics and simulation APIs.

## Rendering

SDL3 provides the window and GPU dispatch layer. The current backend requests
Vulkan and uses SPIR-V shaders compiled by Vulkan SDK glslc. Public renderer
interfaces expose engine-owned types rather than SDL/Vulkan handles.

## Physics and simulation

Jolt provides the 3D rigid-body backend. Box2D remains available through the
2D adapter. BPS/BPSNext are engine simulation modules and are not tied to a
specific game's main loop or project executable.

## Platform scope

Windows x64 with MSVC is the first supported and CI target.
Android/APK packaging, Android input/window integration and Android graphics
backend validation are not implemented in this branch.
