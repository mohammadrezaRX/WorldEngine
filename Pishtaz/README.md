# پیشتاز — Pishtaz 0.1

Pishtaz is an independent game project that consumes the shared WorldEngine
library. This first milestone is a small, playable driving sandbox, not the
final game design.

## Current prototype

- Third-person chase camera
- Basic arcade acceleration, braking, reverse and steering
- Simple road, lane markings and barriers
- Keyboard controls on Windows
- No final vehicle dynamics, suspension, tire model, collisions, AI traffic,
  missions, audio or save system yet

## Windows build

From the repository root:

```powershell
git lfs pull
git submodule update --init --recursive
cmake -S Pishtaz -B Build/Pishtaz -A x64
cmake --build Build/Pishtaz --config Release --target PishtazGame
```

Requirements: Visual Studio 2022 or newer with C++, CMake 3.26+, Vulkan SDK
(including `glslc`), Git and Git LFS.

Controls: **W** accelerate, **S** brake/reverse, **A/D** steer, **Space** handbrake,
**R** reset.

## Android

Open `Pishtaz/Android` in Android Studio and build the Debug APK, or run:

```powershell
./gradlew assembleDebug
```

The Android configuration targets ARM64 and requires Android SDK 36, NDK r28c
or newer, CMake 3.26+, and Java 17.
