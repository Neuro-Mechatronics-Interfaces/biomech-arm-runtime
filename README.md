# biomech-arm-runtime

A native, soft-real-time biomechanical simulation service built around an existing [MyoSuite](https://github.com/MyoHub/myosuite) arm/hand MuJoCo model.

The **stable product is the native runtime and its C ABI** ([`include/biomech/biomech_api.h`](include/biomech/biomech_api.h)). MyoSuite, model conversion, Python/Rust bindings, renderers, and EMG decoding are treated as replaceable layers *around* that ABI.

```
EMG acquisition + decoding
        |  ActivationFrame, nominally every 10 ms
        v
+-------------------------------------------+
| Biomechanical Runtime (this repo)         |
|  input queue -> fixed-rate MuJoCo step    |
|  (1-2 ms) -> state extraction             |
+-------------------------------------------+
        |  StateFrame, nominally every 10 ms
        v
Online EMG pipeline / analysis / feedback

        +----------------------+
        | Decoupled renderer   |  60-120 Hz, reads snapshots
        +----------------------+
```

## Status

This is the **runtime foundation** (Phase 1/3/4/5 skeleton). It contains:

- The stable C ABI (`bio_create`, `bio_submit_activation`, `bio_poll_state`, ...).
- A C++20 core: three-thread architecture (input / simulation / render), lock-free transport (SPSC ring + triple-buffer mailbox), a fixed-rate `mj_step` loop with zero-order-hold and deadline accounting, and versioned state-snapshot extraction.
- CMake with two presets: `windows-prebuilt-release` and `windows-source-release`.
- A bootstrap script to fetch a pinned MuJoCo prebuilt release.

Phase 2 (the model packager) is implemented: `tools/model_packager` resolves the recursive MJCF include/asset graph, produces a self-contained rewritten package, validates it with the pinned MuJoCo via a native `model_probe`, and emits runtime
+ dependency + provenance manifests.

Phase 6 (viewer + replay) is implemented: an optional native GLFW/OpenGL viewer (`apps/biomech_viewer`, behind `-DBIOMECH_BUILD_VIEWER=ON`) that renders a visualization-only `mjData` on a decoupled thread with quaternion-correct interpolation, camera controls, overlays, and muscle coloring; a deterministic `.bactr` activation recording format with lockstep and real-time replay (`apps/biomech_replay`, additive ABI `bio_step_frame`); and curated output profiles as validated package metadata. See [`docs/viewer_replay.md`](docs/viewer_replay.md). Still open: personalization (Phase 7) and plugin work (Phase 8). See [`docs/roadmap.md`](docs/roadmap.md).

> The C++ code is written against the public MuJoCo C API. It is not yet compiled in
> CI because MuJoCo is not vendored in the checkout — run the bootstrap first
> (see below).

## Build (Windows 11)

Prerequisites: Visual Studio 2022 Build Tools (or Community), Windows SDK 10.0.22000+, CMake, and Ninja. The **default preset uses MSVC**; `clang-cl` is an optional faster preset (needs the "C++ Clang tools for Windows" VS component). See [`docs/toolchain.md`](docs/toolchain.md).

1. Fetch the pinned MuJoCo prebuilt release into vendor/mujoco

```bat
powershell tools/bootstrap/fetch_mujoco.ps1
```

2. From a VS developer environment (x64 Native Tools prompt, or run vcvars64):

```bat
"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
cmake --preset windows-prebuilt-release-msvc
cmake --build --preset windows-prebuilt-release-msvc
ctest --test-dir build/windows-prebuilt-release-msvc --output-on-failure
```

Optional clang-cl release (after installing the LLVM VS component): `cmake --preset windows-prebuilt-release && cmake --build --preset windows-prebuilt-release`.

Pinned dependency versions live in [`versions.lock`](versions.lock).

## Package a model

Turn a MuJoCo/MyoSuite MJCF into a self-contained, validated package the runtime loads without Python (see [`docs/model_packaging.md`](docs/model_packaging.md)):

```powershell
pip install -r tools/model_packager/requirements.txt
python tools/model_packager/package_model.py `
    --entry vendor/mujoco/model/tendon_arm/arm26.xml `
    --source-root vendor/mujoco/model/tendon_arm `
    --output models/packaged/arm26 --model-id arm26 --emit-mjb --force

# Re-export the MyoSuite packages from the pinned model source.
pwsh tools/bootstrap/fetch_myosuite.ps1
$env:MYOSUITE_ROOT = "$PWD/vendor/myosuite"

python tools/model_packager/package_model.py `
    --model myoElbow `
    --source-root $env:MYOSUITE_ROOT `
    --output models/packaged/myoElbow --model-id myoElbow --emit-mjb --force

python tools/model_packager/package_model.py `
    --model myoHand `
    --source-root $env:MYOSUITE_ROOT `
    --output models/packaged/myoHand --model-id myoHand --emit-mjb --force

python tools/model_packager/package_model.py `
    --model myoArm `
    --source-root $env:MYOSUITE_ROOT `
    --output models/packaged/myoArm --model-id myoArm --emit-mjb --force

# Run the runtime against the packaged model (no hard-coded channel counts):
build/windows-prebuilt-release-msvc/bin/biomech_server.exe --model-package models/packaged/arm26
```

Each package's `manifest/model_manifest.json` carries a nonempty `model_hash` — the
canonical identity of the compiled model. With `--emit-mjb` (used by all commands above)
it is the SHA-256 of the shipped `model/model.mjb`; without it, the SHA-256 of the staged
entry XML. The packager computes this from the deterministic staged bytes, so re-running a
command with unchanged inputs reproduces the same `model_hash`. This is distinct from the
whole-package `package_hash` in `dependency_manifest.json`. Consumers that pin model
identity — e.g. the MATLAB `biomech.MexSession` (`matlab/+biomech/MexSession.m`), which
**rejects a manifest whose `model_hash` is empty** and falls back to a sensor-only session
— depend on this field being populated, so regenerate a package with these commands rather
than hand-editing a manifest.

## Viewer and deterministic replay

```powershell
# Build with the optional native viewer:
cmake --preset windows-prebuilt-release-msvc-viewer
cmake --build --preset windows-prebuilt-release-msvc-viewer

# Watch the full arm at 60 Hz with timing + muscle overlays:
build/windows-prebuilt-release-msvc-viewer/bin/biomech_viewer.exe --model-package models/packaged/myoArm --render-hz 60 --overlay timing,muscle

# Record a pulse, then replay it deterministically and check bit-exactness:
biomech_replay.exe --model-package models/packaged/myoElbow `
    --record recordings/myoElbow_pulse.bactr --lockstep --frames 200 --excite 0.3 --pulse-frames 60
biomech_replay.exe --model-package models/packaged/myoElbow `
    --replay recordings/myoElbow_pulse.bactr --lockstep --compare --tol 0.0
```

See [`docs/viewer_replay.md`](docs/viewer_replay.md) for controls, overlays, the `.bactr` recording format, determinism guarantees, and curated output profiles.

## Licensing

MuJoCo (Apache-2.0) and MyoSuite model assets (Apache-2.0) retain their upstream attribution. See [`NOTICE`](NOTICE). This repository's own sources are under the license in [`LICENSE`](LICENSE). 
