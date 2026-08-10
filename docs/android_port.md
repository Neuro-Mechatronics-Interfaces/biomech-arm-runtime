# Android port — architecture, toolchain, and build

This document describes the Android (`arm64-v8a`) port of the native biomechanical
runtime: how it is structured, the pinned toolchain, how to build the AAR and the
sample APK, and the current blockers. The stable product remains the native runtime
and its C ABI (`include/biomech/biomech_api.h`); Android, Kotlin, and JNI are
replaceable layers on top of it.

## Layout

```
android/
├── settings.gradle.kts          self-contained Gradle build (NOT MyoHID)
├── build.gradle.kts
├── gradle.properties            native toolchain pins (NDK/CMake/SDK/ABI)
├── gradle/libs.versions.toml    plugin/library versions (aligned with MyoHID)
├── biomech-runtime/             the reusable AAR
│   ├── build.gradle.kts
│   ├── consumer-rules.pro        JNI-preserving R8 rules applied to consumers
│   └── src/main/
│       ├── cpp/                  JNI bridge + CMake (fetches & builds MuJoCo)
│       └── kotlin/com/biomech/runtime/   Kotlin API
└── biomech-sample/              standalone validation app (Compose, no BLE/EMG)
```

The native runtime is **reused, not duplicated**: the module's
`src/main/cpp/CMakeLists.txt` compiles the existing `src/**/*.cpp` from the repo
root directly. The only platform-specific file, `src/windows/hires_clock.cpp`,
already has a portable (`#else`) path; the Android build reaches it and adds
`setpriority`-based thread priority under `__ANDROID__`. No Windows-only behavior
(`TIME_CRITICAL`, `timeBeginPeriod`, Win32 threads) is compiled on Android.

## Architecture

```
 packaged model (assets)                        Kotlin / app
        │  ModelAssets.ensureExtracted (copy + SHA-256 verify)
        ▼
 filesDir/biomech_models/<id>/model/model.xml
        │  BiomechRuntime.load  ─────────────►  JNI  ──►  bio_create
        │                                                   │
 normalized activation ─ submitActivationFrame ─► JNI ─► bio_submit_activation
                                                            │  (lock-free transport)
                                          long-lived native simulation thread
                                          (SubstepScheduler → mj_step ×5)
        curated BiomechState ◄─ pollState ◄─ JNI ◄─ bio_poll_state
```

- One long-lived **native** simulation thread owns MuJoCo physics (never an Android
  UI timer). It advances ~10 ms of simulated time per activation frame using the
  drift-free `SubstepScheduler` (5 substeps for a 2 ms model).
- The JNI boundary is **coarse-grained**: one call per responsibility, dense arrays,
  no MuJoCo type crosses it, no name lookup on the hot path, no callback into Kotlin
  from the physics loop. State is copied with `Set<Type>ArrayRegion` — no pinned Java
  pointers are retained.
- Output profiles filter the site block natively, so the full 507-site set is never
  copied unless a profile requests it.

## Pinned Android toolchain

Chosen to match the read-only MyoHID reference project so the AAR drops in without a
toolchain bump.

| Component     | Version            | Where pinned                         |
|---------------|--------------------|--------------------------------------|
| Gradle        | 8.13               | `gradle/wrapper/gradle-wrapper.properties` |
| AGP           | 8.13.2             | `gradle/libs.versions.toml`          |
| Kotlin        | 2.1.20             | `gradle/libs.versions.toml`          |
| NDK           | 27.2.12479018 (r27c) | `gradle.properties` (`biomech.ndkVersion`) |
| CMake         | 3.22.1             | `gradle.properties` (`biomech.cmakeVersion`) |
| compileSdk    | 35                 | `gradle.properties`                  |
| targetSdk     | 35                 | `gradle.properties`                  |
| minSdk        | 29                 | `gradle.properties`                  |
| Java/JVM      | 11                 | module `compileOptions`/`kotlinOptions` |
| ABI           | `arm64-v8a` only   | `gradle.properties` (`biomech.abi`)  |
| MuJoCo        | 3.2.6 (from source)| `gradle.properties` (`biomech.mujocoTag`) |
| Compose BOM   | 2025.02.00         | `gradle/libs.versions.toml`          |

With Android SDK auto-download enabled (the default), the Android Gradle Plugin
**auto-provisions** these exact NDK and CMake versions on the first native build
(observed here: AGP installed NDK `27.2.12479018` automatically from the `ndkVersion`
pin). If auto-download is disabled, install them once:

```powershell
# From the Android SDK cmdline-tools:
sdkmanager "ndk;27.2.12479018" "cmake;3.22.1"
```

`:biomech-runtime` runs a `preflightNativeToolchain` task that logs this exact
command as a warning if either is missing (it does not block AGP's auto-provisioning).

## MuJoCo Android build

`src/main/cpp/CMakeLists.txt` fetches MuJoCo 3.2.6 from source via `FetchContent`
(overridable with `-Dbiomech.mujocoTag=` or a local `BIOMECH_MUJOCO_SOURCE_DIR`) and
builds only the core `mujoco` shared library. Disabled: `MUJOCO_BUILD_SIMULATE`,
`MUJOCO_BUILD_EXAMPLES`, `MUJOCO_BUILD_TESTS`, `MUJOCO_TEST_PYTHON_UTIL`, AVX
intrinsics (x86-only). No GLFW, no Python, no desktop `simulate`.

Linkage layout (the simpler reliable arrangement): **two shared libraries** packaged
in the AAR — `libmujoco.so` and `libbiomech_android.so` (which links it), plus
`libc++_shared.so`. The Windows `mujoco.dll` and the packaged `.mjb` are never used
on Android.

Two Android-specific adaptations were needed and are applied automatically:

1. **`patches/mujoco/android/10-android-localtime.patch`** — MuJoCo 3.2.6's
   `mju_writeLog` detects a thread-safe `localtime` only via feature-test macros the
   NDK doesn't define, so it hits a `#error`. The patch adds `defined(__ANDROID__)`
   to the POSIX branch (Bionic has `localtime_r`). Applied deterministically and
   idempotently by `apply_mujoco_patches.cmake` (see `patches/mujoco/android/README.md`).
2. **IPO/LTO disabled for the linked `.so`s** (in the module's `CMakeLists.txt`).
   MuJoCo force-enables `CMAKE_INTERPROCEDURAL_OPTIMIZATION` for non-Debug configs,
   and CMake's Clang IPO rule links with `-fuse-ld=gold` — but NDK r27 ships only
   lld, so the Release link fails with `invalid linker name '-fuse-ld=gold'`.
   Turning IPO off for the `mujoco` and `biomech_android` targets keeps them on lld.

AGP is also told to build **only** the `biomech_android` target (`targets` filter),
so MuJoCo's sample/plugin executables (`user_eg*`, which need qhull symbols) are
never linked.

## Building

```powershell
cd C:\MyRepos\CAD\biomech-arm-runtime\android

# Kotlin unit tests (no device, no NDK):
.\gradlew.bat :biomech-runtime:testDebugUnitTest

# AAR (needs NDK + CMake installed):
.\gradlew.bat :biomech-runtime:assembleRelease
# -> biomech-runtime/build/outputs/aar/biomech-runtime-release.aar

# Sample APK (stages model assets minus .mjb + the .bactr fixture):
.\gradlew.bat :biomech-sample:assembleDebug
# -> biomech-sample/build/outputs/apk/debug/biomech-sample-debug.apk

# Publish AAR to the local Maven repo (local.biomech:biomech-runtime:0.1.0):
.\gradlew.bat :biomech-runtime:publishToMavenLocal
```

Connected-device tests (require a plugged-in `arm64-v8a` phone):

```powershell
adb devices
.\gradlew.bat :biomech-runtime:connectedDebugAndroidTest   # native self-test
.\gradlew.bat :biomech-sample:connectedDebugAndroidTest    # load/step/replay myoElbow
```

## Packaged model.xml must be self-consistent for direct-XML loading

The desktop path can load `model/model.mjb`; Android deliberately does not (it loads
`model/model.xml`). This surfaced a latent packaging issue: the generated
`model.xml` used relative include/mesh/texture paths (`../elbow/assets/…`,
`meshdir=".."`) that do **not** match the packaged directory layout
(`model/includes/…`, `model/meshes/…`, `model/textures/…`), and the decorative
scene include referenced a mesh (`human_lowpoly.stl`) that was not packaged. Loading
the XML directly therefore failed with `BIO_ERR_MODEL_LOAD`.

For a package to load via `model.xml` on Android, the entry file must use paths that
resolve against the packaged tree, e.g. for the myo models:

```xml
<compiler meshdir="meshes/myosuite/simhive/myo_sim" texturedir="textures/myosuite/simhive/myo_sim"/>
<include file="includes/myosuite/simhive/myo_sim/<part>/assets/<part>_assets.xml"/>
<include file="includes/myosuite/simhive/myo_sim/<part>/assets/<part>_body.xml"/>
```

with `../myo_sim/meshes/X.stl` mesh references resolving to
`meshes/myosuite/simhive/myo_sim/meshes/X.stl`. **This correction belongs in
`tools/model_packager`** (emit a direct-XML-loadable entry and package every
referenced asset). The committed packages were corrected to this form so the three
models load on-device; regenerating them through a fixed packager should reproduce
it.

## Model packaging on Android

The authoritative artifact is the packaged **XML** tree (`model/model.xml` +
`includes/` + `meshes/` + `textures/` + `manifest/` + `metadata/`), staged into the
host app's assets (the sample stages `models/packaged/<id>`, excluding the ~50 MB
`.mjb`). `ModelAssets.ensureExtracted` copies it once into private `filesDir`,
verifies every file's SHA-256 against `manifest/dependency_manifest.json`, records
the package hash as an extraction marker, and re-extracts only when that hash
changes. MuJoCo then loads `model/model.xml` with ordinary relative-path mesh/texture
resolution. A `mjVFS` + `AAssetManager` loader is a documented future option, not a
blocker for the first port.

## Versioning policy

| Surface              | Version    | Compatibility rule                         |
|----------------------|------------|--------------------------------------------|
| Android library      | 0.7.0      | semver; consumer coordinate `local.biomech:biomech-runtime` |
| C ABI                | 0.7.0 (major 0, minor 7) | `BIOMECH_ABI_VERSION_*`; additive within a major. Minor 7 adds the external kinematic fit (`bio_fit_observations` / `bio_apply_fit_candidate`, see [`kinematic_fit.md`](kinematic_fit.md)) |
| Model manifest schema| 3          | `schema_version` in `model_manifest.json`; schema 3 adds the `kinematic_fit` capability section |
| `.bactr` schema      | 1          | `kSchemaVersion`; reader rejects other majors |
| MuJoCo               | 3.2.6      | pinned; do not bump for the port           |

## Visualization

Implemented in the intended order: (1) headless runtime, (2) numeric state panel,
(3) a `Canvas`-based **landmark** view (`LandmarkCanvas`) drawing the profile's site
positions and an approximate articulated chain. This is explicitly **not** an
anatomical mesh renderer. A richer OpenGL ES 3 renderer driven by `mjv_updateScene`
→ `mjvScene` is a separate later milestone (MuJoCo's desktop `mjr_*` renderer is not
assumed to work on GLES); when built it must keep the render thread independent of
physics with immutable owned snapshots and preserve headless mode.

## Blockers

See the final report / `docs/android_myohid_integration.md`. In short: this
environment has **no Android NDK and no MuJoCo source** (only the Windows prebuilt
MuJoCo and no CMake), so the native cross-compile, AAR assembly, and any device run
could not be executed here. Everything is source-complete and the desktop build is
untouched; the outstanding work is running the pinned toolchain on a machine with the
NDK installed and an `arm64-v8a` device.
