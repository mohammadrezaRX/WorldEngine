# پیشتاز — Pishtaz 0.1

Pishtaz is an independent game project that consumes the shared WorldEngine
library. Version 0.1 is an initial driving sandbox, not the finished game.

## Current prototype

- Third-person chase camera
- Basic arcade acceleration, braking, reverse and steering
- Road, lane markings and roadside barriers
- Keyboard controls on Windows
- Multi-touch steering/throttle controls on Android
- Jolt four-wheel vehicle physics with individual tire contact, suspension travel,
  front-wheel drivetrain preset, chassis collision and fixed-step simulation
- Procedural Iranian-family-sedan prototype and a low-cost urban roadside scene
- External GLTF/FBX model and PBR texture import are not yet wired into the renderer
- No traffic AI, missions, audio or save system yet

## Windows build

From the repository root:

```powershell
git lfs pull
git submodule update --init --recursive
cmake -S Pishtaz -B Build/Pishtaz -G "Visual Studio 17 2022" -A x64
cmake --build Build/Pishtaz --config Release --target PishtazGame
```

Requirements: Visual Studio 2022 or newer with C++, CMake 3.26+, Vulkan SDK
(including `glslc`), Git and Git LFS.

Controls: **W** accelerate, **S** brake/reverse, **A/D** steer, **Space** handbrake,
**R** reset.

## Android APK

Open `Pishtaz/Android` in Android Studio or build from PowerShell:

```powershell
cd Pishtaz/Android
.gradlew.bat assembleDebug
```

The first Android target is ARM64. It requires Android SDK 36, NDK 28.2.13676358,
CMake 3.31.6, Java 17 and a Vulkan 1.2-capable device. The APK output is
`app/build/outputs/apk/debug/app-debug.apk`.

The repository has APK and Windows build workflows, but builds are not considered
verified until the CI jobs obtain a runner and complete successfully.
