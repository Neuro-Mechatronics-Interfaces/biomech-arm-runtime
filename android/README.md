# biomech-arm-runtime — Android

A reusable Android library (`biomech-runtime`, an AAR) that embeds the native
MuJoCo biomechanical arm/hand runtime, plus a standalone validation app
(`biomech-sample`). `arm64-v8a` only for this milestone.

- Full architecture, toolchain pins, and build steps: [`docs/android_port.md`](../docs/android_port.md)
- Kotlin/JNI API reference: [`docs/android_api.md`](../docs/android_api.md)
- Primary hand model and current validation: [`docs/primary_model.md`](../docs/primary_model.md)
- C/JNI method map and ownership: [`docs/native_api.md`](../docs/native_api.md)
- 128-channel sleeve integration and testing: [`docs/hdsemg_integration.md`](../docs/hdsemg_integration.md)
- MyoHID integration contract: [`docs/android_myohid_integration.md`](../docs/android_myohid_integration.md)

## Quick start

```powershell
cd android

# 1) One-time: install the pinned native toolchain (see docs/android_port.md)
sdkmanager "ndk;27.2.12479018" "cmake;3.22.1"

# 2) Kotlin unit tests (no device / NDK needed)
.\gradlew.bat :biomech-runtime:testDebugUnitTest

# 3) Build the AAR and the sample APK
.\gradlew.bat :biomech-runtime:assembleRelease
.\gradlew.bat :biomech-sample:assembleDebug

# 4) On a connected arm64-v8a device
.\gradlew.bat :biomech-sample:installDebug
.\gradlew.bat :biomech-runtime:connectedDebugAndroidTest
.\gradlew.bat :biomech-sample:connectedDebugAndroidTest
```

## What is where

| Path | Purpose |
|------|---------|
| `biomech-runtime/src/main/kotlin/com/biomech/runtime/` | public Kotlin API (`BiomechRuntime`, `ModelInfo`, `BiomechState`, `ModelAssets`, `ReplayReader`) |
| `biomech-runtime/src/main/cpp/` | JNI bridge + CMake that reuses the repo's `src/**` and cross-compiles MuJoCo 3.2.6 |
| `biomech-runtime/consumer-rules.pro` | R8 rules preserving the JNI boundary for consumers |
| `biomech-sample/` | Compose validation app: model select, synthetic activation, `.bactr` replay, benchmark, numeric state + landmark view. **No BLE/EMG.** |

The native runtime sources are **not** copied here — the CMake build compiles the
existing `../src/**/*.cpp` directly, so the desktop and Android builds share one
source of truth. The default desktop CMake build needs no Android SDK/NDK/Gradle.

## Wrapper note

`gradle-wrapper.properties` pins Gradle 8.13, but the wrapper JAR/scripts
(`gradlew`, `gradlew.bat`, `gradle/wrapper/gradle-wrapper.jar`) are not committed
here. Generate them once with an installed Gradle 8.13:

```powershell
cd android
gradle wrapper --gradle-version 8.13
```

(or open `android/` in Android Studio, which provisions the wrapper automatically).
