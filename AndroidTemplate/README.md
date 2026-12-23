# SDL3 Android Java bridge

The Java sources under this folder are copied from the upstream SDL 3.4.20
Android project and are kept in the `org.libsdl.app` package. Do not edit the
SDL bridge classes casually: SDLActivity, SDL.java and SDLSurface implement the
Java/JNI lifecycle and Android input bridge used by SDL.

Source: https://github.com/libsdl-org/SDL/tree/release-3.4.20/android-project

The Gradle wrapper used by each game project is pinned to Gradle 9.6.0.
Android application projects include this Java source directory through their
Gradle sourceSets, so SDL's implementation is shared rather than copied twice.

The SDL project is distributed under the zlib license. The full upstream
license text is kept in LICENSE.txt.
