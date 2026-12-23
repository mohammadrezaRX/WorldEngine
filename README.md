# WorldEngine

WorldEngine is a reusable C++20 engine library. Game-specific entry points,
scenes, gameplay rules, save data and executable targets belong to the consuming
game project, not to this repository's `main` branch.

## Platform scope

- **Primary target:** Windows x64 with MSVC.
- **Rendering:** SDL3 GPU with the Vulkan backend and SPIR-V shaders.
- **Physics:** Jolt for 3D rigid bodies and Box2D through the 2D adapter.
- **Simulation:** reusable BPS/BPSNext modules.
- **Android/APK:** not implemented or validated yet.

## Requirements

- CMake 3.26 or newer
- Visual Studio 2022 or newer, with the Desktop development with C++ workload
- Vulkan SDK with `glslc`
- Git and Git LFS

SDL3 and Box2D are fetched by CMake. Jolt is pinned as a Git submodule.

## Get the source

For a fresh clone:

```powershell
git clone --recurse-submodules https://github.com/mohammadrezaRX/WorldEngine.git
cd WorldEngine
git lfs install
git lfs pull
git submodule update --init --recursive
```

For an existing checkout, run the last three commands from the repository root.
Set `VULKAN_SDK` to your Vulkan SDK installation directory.

## Build and test on Windows

The build script detects an installed Visual Studio CMake generator:

```powershell
./Tools/build.ps1 -Configuration Release -Test
```

To remove the repository's `Build` directory before rebuilding:

```powershell
./Tools/build.ps1 -Configuration Release -Clean -Test
```

The `windows-ci` CMake preset is used by GitHub Actions and targets Visual Studio
2022 on GitHub's Windows runner.

## Use WorldEngine from a game project

Add this repository as a CMake subdirectory and link the game executable to
the public engine target:

```cmake
add_subdirectory(path/to/WorldEngine WorldEngineBuild)
target_link_libraries(MyGame PRIVATE WorldEngine::Engine)
```

Implement `yw::Application` in the game project. The Engine owns the window,
renderer and frame loop; the game owns its scene, gameplay, physics-world
instances and save data. The application receives input events and frame
updates, supplies its camera, and renders through the engine's renderer.

## Repository layout

- `Engine/`: public headers and engine implementation
- `Assets/Shaders/`: runtime shaders used by the renderer
- `Assets/Materials/` and `Assets/Particles/`: engine runtime resources
- `External/`: pinned third-party source
- `Tests/`: engine regression and integration tests
- `Docs/`: engine architecture and subsystem documentation
- `Tools/`: build and asset utilities
- `.github/workflows/`: Windows build and test workflow

Game projects use separate branches and consume the engine target rather than
adding their own executable or gameplay code to this branch.
