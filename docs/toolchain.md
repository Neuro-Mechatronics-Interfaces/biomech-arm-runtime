# Windows toolchain (Phase 1)

This project targets a reproducible Windows 11 build. The runtime is C++20 with a plain C ABI, linked against a pinned MuJoCo release.

## Required tools

| Tool | Notes |
| --- | --- |
| Visual Studio 2022 Build Tools (or Community) | Provides MSVC, the Windows SDK, and `clang-cl` if the "C++ Clang tools for Windows" component is installed. |
| Windows SDK 10.0.22000 or newer | Installed with VS 2022. |
| CMake ≥ 3.24 | Presets v6 are used. |
| Ninja | Generator for all presets. |
| LLVM/Clang (`clang-cl`) | Recommended for release builds; MuJoCo documents better Windows performance with Clang than MSVC. An MSVC fallback preset is provided. |

Confirm the compilers resolve in your shell (a *Developer PowerShell for VS 2022* sets these up automatically):

```powershell
cmake --version
ninja --version
clang-cl --version   # or: cl
```

If `clang-cl` is missing, either add the "C++ Clang tools for Windows" VS component or use the `windows-prebuilt-release-msvc` preset.

## MuJoCo

Two supported paths, matching the two CMake presets:

1. **Prebuilt (default, recommended).** Fetch the official prebuilt Windows x86-64 release into `vendor/mujoco`:

   ```powershell
   pwsh tools/bootstrap/fetch_mujoco.ps1
   ```

   The script verifies a SHA256 pinned in [`versions.lock`](../versions.lock). On first run the pin is empty; the script prints the computed hash and stops so you can confirm authenticity and record it. See the script header for details.

2. **From source.** Add MuJoCo as a git submodule pinned to a release tag under `vendor/mujoco`, then configure with the `windows-source-release` preset. MuJoCo's own CMake builds a `mujoco` target; `cmake/mujoco.cmake` aliases it to `mujoco::mujoco`. Use this path only when you must patch the engine (Phase 8).

Do **not** use the obsolete `mujoco-py` package. Python tooling uses the current official `mujoco` package (see [`versions.lock`](../versions.lock)).

## Build

Run from a VS developer environment (the **x64 Native Tools Command Prompt for
VS 2022**, or after running `vcvars64.bat`) so Ninja finds the MSVC toolchain.

```powershell
# DEFAULT: prebuilt MuJoCo, MSVC release
cmake --preset windows-prebuilt-release-msvc
cmake --build --preset windows-prebuilt-release-msvc
ctest --test-dir build/windows-prebuilt-release-msvc --output-on-failure

# OPTIONAL faster build: clang-cl (needs the "C++ Clang tools for Windows" VS
# component; MuJoCo docs cite better Windows performance with Clang)
cmake --preset windows-prebuilt-release
cmake --build --preset windows-prebuilt-release

# Vendored MuJoCo source (Phase 8 patching)
cmake --preset windows-source-release
cmake --build --preset windows-source-release
```

The build also produces `tools/model_probe` (the native validator used by the
model packager — see [`model_packaging.md`](model_packaging.md)).

Outputs land in `build/<preset>/bin/`, with `biomech.dll` and `mujoco.dll` copied next to the apps.

## Optional native viewer (GLFW)

The GLFW/OpenGL viewer is off by default so headless builds need no window-system
development files. Enable it with the dedicated preset (or the `-D` flag):

```powershell
cmake --preset windows-prebuilt-release-msvc-viewer
cmake --build --preset windows-prebuilt-release-msvc-viewer
```

`cmake/glfw.cmake` prefers a system/vcpkg `glfw3` (`find_package`) and otherwise
fetches GLFW pinned to `GLFW_VERSION` in [`versions.lock`](../versions.lock) (3.4,
matching MuJoCo's own `simulate`). OpenGL comes from the system. Only this
configuration pulls in GLFW; the server, benchmark, replay, probe, and tests never
require it. On Windows `timeBeginPeriod`/`timeEndPeriod` are already paired in the
runtime's `ScopedTimerResolution` (process-wide 1 ms timer resolution for the
duration of the simulation thread); the viewer adds no further system-timer or
power changes and needs no administrator privileges. See
[`viewer_replay.md`](viewer_replay.md).

## Smoke test (once a model is packaged)

```powershell
build/windows-prebuilt-release/bin/biomech_server.exe models/packaged/myoElbow/model.xml --frames 500 --excite 0.1
build/windows-prebuilt-release/bin/biomech_benchmark.exe models/packaged/myoElbow/model.xml --seconds 10
```

The transport unit tests (`ctest`) run without MuJoCo and validate the lock-free ring/mailbox primitives — useful as a first CI gate.
