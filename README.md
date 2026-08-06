# biomech-arm-runtime

A native, soft-real-time biomechanical simulation service built around an existing
[MyoSuite](https://github.com/MyoHub/myosuite) arm/hand MuJoCo model.

The **stable product is the native runtime and its C ABI**
([`include/biomech/biomech_api.h`](include/biomech/biomech_api.h)). MyoSuite, model
conversion, Python/Rust bindings, renderers, and EMG decoding are treated as
replaceable layers *around* that ABI.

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
- A C++20 core: three-thread architecture (input / simulation / render), lock-free
  transport (SPSC ring + triple-buffer mailbox), a fixed-rate `mj_step` loop with
  zero-order-hold and deadline accounting, and versioned state-snapshot extraction.
- CMake with two presets: `windows-prebuilt-release` and `windows-source-release`.
- A bootstrap script to fetch a pinned MuJoCo prebuilt release.

Phase 2 (the model packager) is implemented: `tools/model_packager` resolves the
recursive MJCF include/asset graph, produces a self-contained rewritten package,
validates it with the pinned MuJoCo via a native `model_probe`, and emits runtime
+ dependency + provenance manifests. It does **not** yet contain: personalization
(Phase 7), the native GLFW viewer body (Phase 6 is a stub), or plugin work
(Phase 8). See [`docs/roadmap.md`](docs/roadmap.md).

> The C++ code is written against the public MuJoCo C API. It is not yet compiled in
> CI because MuJoCo is not vendored in the checkout — run the bootstrap first
> (see below).

## Build (Windows 11)

Prerequisites: Visual Studio 2022 Build Tools (or Community), Windows SDK
10.0.22000+, CMake, and Ninja. The **default preset uses MSVC**; `clang-cl` is an
optional faster preset (needs the "C++ Clang tools for Windows" VS component).
See [`docs/toolchain.md`](docs/toolchain.md).

```powershell
# 1. Fetch the pinned MuJoCo prebuilt release into vendor/mujoco
pwsh tools/bootstrap/fetch_mujoco.ps1

# 2. From a VS developer environment (x64 Native Tools prompt, or run vcvars64):
cmake --preset windows-prebuilt-release-msvc
cmake --build --preset windows-prebuilt-release-msvc
ctest --test-dir build/windows-prebuilt-release-msvc --output-on-failure
```

Optional clang-cl release (after installing the LLVM VS component):
`cmake --preset windows-prebuilt-release && cmake --build --preset windows-prebuilt-release`.

Pinned dependency versions live in [`versions.lock`](versions.lock).

## Package a model

Turn a MuJoCo/MyoSuite MJCF into a self-contained, validated package the runtime
loads without Python (see [`docs/model_packaging.md`](docs/model_packaging.md)):

```powershell
pip install -r tools/model_packager/requirements.txt
python tools/model_packager/package_model.py `
    --entry vendor/mujoco/model/tendon_arm/arm26.xml `
    --source-root vendor/mujoco/model/tendon_arm `
    --output models/packaged/arm26 --model-id arm26 --emit-mjb

# Run the runtime against the packaged model (no hard-coded channel counts):
build/windows-prebuilt-release-msvc/bin/biomech_server.exe --model-package models/packaged/arm26
```

## Licensing

MuJoCo (Apache-2.0) and MyoSuite model assets (Apache-2.0) retain their upstream
attribution. See [`NOTICE`](NOTICE). This repository's own sources are under the
license in [`LICENSE`](LICENSE).
