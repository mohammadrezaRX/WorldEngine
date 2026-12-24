# Your World Android

Build a debug ARM64 APK with Android Studio or the Gradle wrapper.

## Requirements

- Android SDK Platform 36 and Build Tools 36.0.0
- Android NDK 28.2.13676358
- CMake 3.31.6
- JDK 17
- A host `glslc` executable (Vulkan SDK on Windows; package `glslc` on Ubuntu)

## Build

From this directory:

```powershell
.gradlew.bat assembleDebug
```

Output:

`app/build/outputs/apk/debug/app-debug.apk`

The first Android target is `arm64-v8a`. The current renderer requires Vulkan
1.2 at runtime. Touch interaction is forwarded through the engine input API.
This APK has not yet been validated on a physical Android device.
