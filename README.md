# WorldEngine

WorldEngine is a standalone C++20 engine library. Game projects consume the engine; game-specific entry points, scenes, assets, and build targets do not belong in this branch.

## Current platform scope

- Windows x64 is the primary supported build target.
- Rendering uses SDL3 GPU with the Vulkan backend.
- Jolt Physics provides 3D rigid-body simulation; Box2D remains available for 2D.
- Android/APK packaging is not currently supported.

## Requirements

- CMake 3.26 or newer
- Visual Studio 2022 with the Desktop development with C++ workload
- Vulkan SDK (including `glslc`)
- Git, with Git LFS available for repository assets

SDL3 and Box2D are fetched by CMake at configure time. Jolt is included under `External/JoltPhysics`.

## Build on Windows

Set `VULKAN_SDK` to the Vulkan SDK installation directory, then run:

```powershell
./Tools/build.ps1 -Configuration Release -Test
```

Or use the CMake presets:

```powershell
cmake --preset windows-msvc
cmake --build --preset windows-msvc
ctest --preset windows-msvc
```

The same engine build and regression tests are run by the Windows GitHub Actions workflow.

## Repository layout

- `Engine/`: public headers and engine implementation
- `Assets/Shaders/`: runtime shaders required by the engine renderer
- `Assets/Materials/` and `Assets/Particles/`: engine-owned runtime resources
- `External/`: vendored third-party source
- `Tests/`: engine regression and integration tests
- `Docs/`: engine architecture and subsystem documentation
- `Tools/`: engine build and asset utilities

Game projects are maintained on their own branches and consume this engine without adding their game code to the engine branch.
