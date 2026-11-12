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

The runtime includes forward simulation, inverse/trajectory analysis, Android JNI/Kotlin bindings, and the following core components:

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

## Hand model and integration documentation

Use [`myoHand` as the hand-focused reference](docs/primary_model.md); Android JNI is model-independent and also supports the full `myoArm`. The reference guide records model-selection evidence, current package dimensions, tested capabilities, and integration gaps.

- [C ABI / JNI method map, ownership, timing, threading, and native example](docs/native_api.md)
- [Kotlin / Android API](docs/android_api.md)
- [128-channel HDsEMG sleeve integration and validation plan](docs/hdsemg_integration.md): synchronized recording, unsupervised structure, pose-prediction baselines, and object-manipulation test gates

The current native header ABI is 0.10.0. This library consumes model excitation, so a sleeve needs an upstream acquisition/calibration/decoder layer; no trained sleeve decoder or human manipulation validation ships here.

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

## Additional Documentation

| Topic | Documentation |
| --- | --- |
| Primary model and repository review | [Model selection, dimensions, validation, and integration gaps](docs/primary_model.md) |
| Runtime APIs and state | [C ABI / JNI contract and example](docs/native_api.md), [Kotlin / Android API](docs/android_api.md), [state-field dictionary](docs/state_fields.md) |
| HDsEMG sleeve integration | [128-channel acquisition, clustering, pose prediction, and manipulation-validation plan](docs/hdsemg_integration.md) |
| Inverse analysis and external kinematics | [Static inverse activation](docs/inverse_activation.md), [CMC activation trajectories](docs/cmc_activation.md), [kinematic fitting](docs/kinematic_fit.md) |
| Models and packaging | [MyoSuite model progression](docs/myosuite_models.md), [model packaging](docs/model_packaging.md) |
| Android deployment | [Android build and sample](android/README.md), [port details](docs/android_port.md), [MyoHID integration contract](docs/android_myohid_integration.md) |
| Scene loads and afferents | [Extrinsic forces and muscle-spindle estimates](docs/extrinsic_forces_and_afferents.md) |
| Rendering and replay | [Viewer controls, recording, and deterministic replay](docs/viewer_replay.md) |
| Planned work | [Project roadmap](docs/roadmap.md) |

## Collaborator setup: MCP servers

Install the Handoff, GraphViz, and LaTeX MCP servers with `pip install -r tools/mcp/requirements.txt` inside the project `.venv`, or run `tools/mcp/install-mcp.ps1`. See [`docs/mcp_setup.md`](docs/mcp_setup.md) for registration and system dependencies.

## Licensing

MuJoCo (Apache-2.0) and MyoSuite model assets (Apache-2.0) retain their upstream attribution. See [`NOTICE`](NOTICE). This repository's own sources are under the license in [`LICENSE`](LICENSE).

<!-- handoff-mcp:begin (managed by `handoff-mcp init --vscode`) -->
## Handoff MCP — session memory for agents

This repo has the `handoff` MCP server configured (see `.mcp.json` /
`.codex/config.toml`). It is a durable, project-scoped place to leave
breadcrumbs between sessions. Use it instead of re-deriving context.

**At the start of a session**, call `handoff_list` to reload where prior work
stopped and what to do next, and `todo_list` for outstanding next steps. This is
cheaper and more reliable than re-reading the whole transcript.

**While working**, when you find something that must be done but is not the
current focus, call `todo_add` rather than holding it in the conversation.

**When context gets heavy** (stale greps, large logs, finished sub-tasks pile
up), call `context_report`, then `context_compact` — it returns a
summarise-then-handoff procedure and can persist the summary as a handoff in one
call.

**At the end of a work chunk**, call `handoff_add` with a summary, next steps,
and the few key facts (file paths, decisions, gotchas) the next worker needs. A
fresh session can then resume from `handoff_list` alone.

**Close the loop** with `todo_update` (done/dropped) and `handoff_resolve` so
the open lists stay a true worklist.

| Tool | Use it to |
| --- | --- |
| `handoff_list` | Reload breadcrumbs at session start. |
| `handoff_add` | Record where you stopped and what is next. |
| `handoff_resolve` | Mark a handoff done. |
| `todo_add` / `todo_list` / `todo_update` | Track next-step TODOs. |
| `project_status` | Counts of open todos and handoffs. |
| `context_report` / `context_compact` | Notice and shrink a bloated context window. |

Every tool is scoped to this project only; there is no way to reach another
project's data. Full reference: `docs/TOOL_GUIDE.md`.
<!-- handoff-mcp:end -->

<!-- graphviz-mcp:begin -->
## GraphViz MCP diagrams

This repository is configured to use the [GraphViz MCP server](https://graphviz.org/) for
maintainable technical diagrams. Claude Code (`.mcp.json`) and Codex (`.codex/config.toml`)
launch the stdio server automatically; no daemon or open server workspace is required.

Treat a version-controlled `.dot` file as the source of truth and SVG as the default
generated artifact (PNG for compatibility, PDF for publication). Any single graph is limited
to five rows, five columns, and 25 nodes including boundary endpoints. Small oversized
layouts reflow into one image. Larger graphs use connectivity and labeled clusters or node
`mcp_group` attributes to form meaningful detail panels. Panels preserve labeled boundary
connections; the overview summarizes actual contents. Generated `.bounded.dot`, parent and
inner `.dot` files stay beside the source. Publish/sync embeds detail panels in Markdown.

### Typical workflows

**Author a new diagram and keep the source under version control**

> Use the GraphViz MCP tools to document this state machine. Keep the DOT source under
> `docs/diagrams/`, render it to SVG, and link the diagram from the relevant Markdown.

**Publish or refresh a diagram inside a Markdown document**

```text
graphviz_publish_markdown(
    project_dir=".",
    dot_path="docs/diagrams/state-flow.dot",
    markdown_path="README.md",
    format="svg",
    anchor="## State flow",
)
```

The managed image block is inserted once and updated in place on later calls:

```markdown
<!-- graphviz:docs/diagrams/state-flow.dot -->
![State flow](docs/diagrams/state-flow.svg)
<!-- /graphviz:docs/diagrams/state-flow.dot -->
```

**Validate before committing**

Call `graphviz_validate`: `layout.requires_bounded_layout` signals reflow or splitting,
and `layout.requires_encapsulation` signals a graph over 25 nodes. Inspect rendered panels
and their `boundary_connections` to confirm the breakdown preserves the intended flow.

### Available tools

| Tool | Purpose |
| --- | --- |
| `graphviz_environment` | Report the resolved `dot` path, version, engines, and limits. |
| `graphviz_validate` | Validate a `.dot` source and report the computed layout. |
| `graphviz_render` | Render an existing `.dot` source to SVG/PNG/PDF. |
| `graphviz_render_source` | Write a `.dot` source and render it in one call. |
| `graphviz_publish_markdown` | Render and insert/refresh a managed Markdown image block. |
| `graphviz_sync` | Re-render a source and optionally refresh its Markdown block. |
<!-- graphviz-mcp:end -->
