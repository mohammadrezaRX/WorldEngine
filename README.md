# WorldEngine

WorldEngine is a reusable C++20 engine library. Game-specific entry points,
scenes, gameplay rules, save data and executable targets belong to the consuming
game project, not to this repository's `main` branch.

## Platform scope

- **Primary target:** Windows x64 with MSVC.
- **Rendering:** SDL3 GPU with the Vulkan backend and SPIR-V shaders.
- **Physics:** Jolt for 3D rigid bodies and Box2D through the 2D adapter.
- **Simulation:** reusable BPS/BPSNext modules.
- **Android/APK:** an ARM64 SDL3/Gradle packaging path is being established;
  device compatibility and APK builds still need CI/device validation.

## Requirements

- CMake 3.26 or newer
- Visual Studio 2022 or newer, with the Desktop development with C++ workload
- Vulkan SDK with `glslc`
- Git and Git LFS

SDL3, SDL_ttf (with vendored FreeType and HarfBuzz) and Box2D are fetched by CMake. Jolt is pinned as a Git submodule.

## Get the source

```powershell
git clone --recurse-submodules https://github.com/mohammadrezaRX/WorldEngine.git
cd WorldEngine
git lfs install
git lfs pull
git submodule update --init --recursive
```

Set `VULKAN_SDK` to your Vulkan SDK installation directory.

## Build and test on Windows

```powershell
./Tools/build.ps1 -Configuration Release -Test
```

## Use WorldEngine from a game project

Add this repository as a CMake subdirectory and link the game executable to
the public engine target:

```cmake
add_subdirectory(path/to/WorldEngine WorldEngineBuild)
target_link_libraries(MyGame PRIVATE WorldEngine::Engine)
```

Implement `yw::Application` in the game project. The Engine owns the window,
renderer and frame loop; the game owns its scene, gameplay, physics-world
instances and save data. The application receives keyboard, mouse and normalized
multi-touch events, frame updates, and rendering access through ApplicationContext.

## Android

The shared SDL 3.4.20 Java bridge is under `AndroidTemplate`. The two game
branches contain independent Gradle app projects:

- Your World: `Android/`
- Pishtaz: `Pishtaz/Android/`

They target ARM64, Android API 24+, NDK r28c and Gradle/AGP 9.6/9.5.
Build locally with the project's `gradlew.bat assembleDebug`. The renderer
requires Vulkan 1.2 and packages the compiled SPIR-V and game assets into APK
assets. APK generation and real-device validation are separate acceptance steps;
this repository does not yet claim either has passed.

## Repository layout

- `Engine/`: public headers and engine implementation
- `Assets/`: engine runtime textures and shaders
- `External/`: pinned third-party source
- `Tests/`: engine regression and integration tests
- `Docs/`: engine architecture and subsystem documentation
- `Tools/`: build and asset utilities
- `AndroidTemplate/`: shared SDL 3.4.20 Android Java bridge and Gradle wrapper
- `.github/workflows/`: build and test workflows

Game projects use separate branches and consume the shared engine target.
