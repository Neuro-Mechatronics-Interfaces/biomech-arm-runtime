# Viewer, recording, and replay

This document covers the Phase 6 native viewer, the deterministic activation
recording format, and the lockstep / real-time replay tooling added in this
milestone. The core architectural rule holds throughout: **the native runtime
and its C ABI are the stable product; the viewer, the replay source, and the
output profiles are replaceable layers around it.**

## Building the viewer

The viewer is optional and off by default so headless builds never need GLFW or
OpenGL development files:

```powershell
cmake --preset windows-prebuilt-release-msvc-viewer
# equivalently:
cmake --preset windows-prebuilt-release-msvc -DBIOMECH_BUILD_VIEWER=ON

cmake --build --preset windows-prebuilt-release-msvc-viewer
```

`cmake/glfw.cmake` supplies the `glfw` target. It prefers a system/vcpkg GLFW
(`find_package(glfw3)`); otherwise it fetches GLFW pinned to the tag in
`versions.lock` (`GLFW_VERSION`, currently 3.4 — the version MuJoCo's own
`simulate` app builds against for the pinned 3.2.6 release). OpenGL comes from the
system. The default (non-viewer) presets do not include `glfw.cmake` at all, so
`biomech_server`, `biomech_benchmark`, `biomech_replay`, `model_probe`,
`biomech_physcheck`, and every test still build with no window-system dependency.

The viewer accepts the same model argument as the other apps:

```powershell
biomech_viewer.exe --model-package models/packaged/myoArm
biomech_viewer.exe --model models/packaged/myoArm/model/model.xml
```

Other flags: `--render-hz N` (default 60), `--duration S`, `--activation-interval-ms`,
`--replay FILE`, `--loop-replay`, `--excite V`, `--channel K`, `--overlay a,b,c`,
`--camera NAME`, `--vsync on|off`, `--headless`.

## Viewer architecture and thread ownership

```
activation source (--replay recording | --excite)   [activation thread]
               |  bio_submit_activation
               v
    runtime simulation thread (authoritative physics, owns ITS mjData)
               |  bio_poll_state  (lock-free mailbox)
               v
    snapshot pump  -->  RenderSnapshot double buffer   [pump thread]
               |
               v
    render thread (= main/GLFW thread): interpolate the two most recent
    snapshots, load them into a VISUALIZATION-ONLY mjData, mj_forward, draw.
```

Guarantees, matching the milestone brief:

- The render thread **never** calls `mj_step` and never writes `qpos`, `qvel`,
  `ctrl`, or `act` of the runtime's simulation state. It owns a *second*,
  visualization-only `mjModel`/`mjData` (approach #1 from the brief): the pose is
  loaded from an immutable `RenderSnapshot` and `mj_forward` computes the derived
  site/geom positions for drawing.
- Physics never waits for the renderer. The hand-off is a **latest-value** double
  buffer (`SnapshotBuffer`) guarded by a short mutex taken only by the pump and
  render threads — never by the runtime's simulation thread, whose only coupling
  is the lock-free `bio_poll_state` mailbox. Intermediate frames are dropped and
  counted, never queued.
- A stopped, paused (`Space`), or minimized renderer does not stop physics.
- Closing the window (or `Esc`, or `--duration`) sets a shared flag and joins the
  activation and pump threads for an orderly shutdown.
- `--headless` runs the identical simulation/pump path with no window or GL, for
  benchmarking the physics + extraction + snapshot pipeline.

### Render snapshot (what crosses to the renderer)

`RenderSnapshot` (`src/render/render_snapshot.hpp`) is a small owned copy: `qpos`,
`qvel`, `ctrl`, `act`, `actuator_force`, timing, and counters. It deliberately
does **not** copy the full state frame — e.g. all 507 myoArm site poses (3549
doubles). The render thread reconstructs Cartesian positions itself via
`mj_forward`, so the simulation→render hand-off stays small.

### Reported render metrics

Published snapshots, consumed snapshots, dropped/intermediate snapshots, maximum
snapshot age, and the current simulation→render latency are tracked in
`SnapshotBuffer` and the timing overlay. Runtime-side counters (deadline misses,
input drops, output overruns, numerical warnings) come straight from the state
frame.

## Interpolation

`src/render/interpolate.{hpp,cpp}` interpolates generalized coordinates between the
two most recent snapshots for smooth rendering decoupled from the physics cadence.
It is **generalized**, not hard-coded to scalar joints:

- Hinge / slide (scalar) coordinates interpolate linearly.
- Free-joint translation interpolates linearly; free-joint rotation and ball
  joints use **normalized quaternion SLERP** (shortest arc), never component-wise
  linear interpolation.
- The blend fraction is clamped to `[0,1]`. When snapshots are stale or
  out of order, `plan_interpolation` reports "not active" and the renderer draws
  the newest complete snapshot rather than extrapolating.

Interpolated state is **display only** and is never fed back into physics. The
pinned MyoSuite models happen to use only scalar joint coordinates, but the
implementation stays general (`JointLayout` describes each joint's type and
address) so a free/ball-jointed model renders correctly too.

Reported: simulation snapshot interval, render interval, interpolation fraction,
rendered snapshot age, and whether interpolation is active or clamped (timing
overlay).

## Camera and interaction

| Input | Action |
| --- | --- |
| Left drag | orbit |
| Right drag | pan (Shift for horizontal) |
| Scroll | zoom |
| Backspace | reset camera |
| Tab | cycle fixed camera preset / body tracking |
| Space | pause **visual** updates (physics keeps running) |
| Right arrow | single visual refresh (while paused) |
| C | cycle muscle color mode (original / ctrl / act / force) |
| F1 / F2 | toggle contact points / contact forces |
| T / M / H | toggle timing / model / help overlay |
| Esc | quit |

Pausing visual updates does **not** pause the simulation. Body names for camera
tracking presets (e.g. the hand-root body) are resolved to ids once at
initialization — no hard-coded ids. Default framing comes from
`mjv_defaultFreeCamera` (model extent); package metadata can override targets.

## Overlays and muscle visualization

Timing overlay: simulation time, wall time, activation interval, model timestep ×
substeps, real-time factor, render Hz, interpolation fraction/state, snapshot age,
simulation→render latency, input age, deadline misses, input drops, output
overruns, numerical warnings, render drops.

Model overlay: model id, `nq/nv/nu/na`, muscle color mode, camera mode, applied
sequence, and missing/decaying/diverged flags.

**Muscle color modes** recolor the tendon geoms MuJoCo already draws (no change to
the source MyoSuite package):

- `original` — the model's own colors (default preserved mode).
- `ctrl` — commanded excitation (`mjData.ctrl`).
- `act` — internal muscle activation (`mjData.act`).
- `force` — actuator force, normalized by a **documented policy**: a running peak
  (`force_ref`, decayed slowly toward the current frame's max) so colors are
  stable frame-to-frame rather than re-scaling every frame.

Color ramps grey (inactive) → red (active). **Color never represents measured
EMG** — it is commanded excitation, internal activation, or model force only.

**Contact visualization** uses MuJoCo's supported `mjVIS_CONTACTPOINT` /
`mjVIS_CONTACTFORCE` flags (F1/F2). Those draw the true MuJoCo contacts and are
distinct from the runtime's first-pass per-site `contact_force` summary (see the
caveat below and `docs/state_fields.md`).

## Activation recording format (`.bactr`)

The recording format (`src/replay/activation_recording.{hpp,cpp}`) is versioned,
self-describing, deterministic, streamable, and parseable from C++, Python, and
Rust without MyoSuite or MuJoCo. Layout (little-endian):

```
[8]   magic "BIOMACR\x01"
[4]   uint32 header_len
[N]   UTF-8 JSON header  (schema/model identity/channels/limits/policies)
...   tagged record stream:
      'F' frame : kind(0=submitted,1=applied) | flags | sequence |
                  source_time_ns | channel_count | float32[cc] excitation |
                  [flags&VALIDITY] uint8[cc] validity
      'R' reset : use_keyframe | keyframe_index | sequence_at_reset
      'A' note  : len | utf8
      'C' chkpt : sequence | blob_len | uint8[blob_len] state_blob (opaque)
      'E' end   : frame_count | crc64   (integrity footer + EOF marker)
```

The JSON header carries the schema version, model id, model hash, package hash,
MuJoCo version, activation interval, channel count, the exact channel ordering
with per-channel control limits, the default value semantics, the validity-mask
flag, the start-timestamp policy, and an optional `created_wall_ns` (omitted for
reproducible recordings, giving byte-identical files for identical inputs).

Design choices required by the brief: a small binary body under a JSON header (no
dependence on C struct padding); every frame re-states `channel_count` so a
mid-frame truncation is detected as a short read; the `'E'` footer holds a
**CRC-64/XZ** over all preceding bytes so a missing/short footer flags a truncated
file (the reader still returns the frames it recovered) and a flipped byte flags a
CRC mismatch. Raw pointers, `mjData`, and `.mjb` are never used as the recording
format; state checkpoints are stored only as the opaque `bio_save_state` blob.

**Submitted vs applied.** Each frame carries a `kind` byte and the header declares
the default. *Submitted* frames are what the producer sent (pre clamp / missing-
input policy); *applied* frames are what actually reached `mjData.ctrl` (post
policy). `biomech_replay --record --record-applied` writes both, interleaved and
distinguishable, so a recording can capture the exact applied control alongside
the request.

## Replay: lockstep vs real-time

`biomech_replay` drives a recording through the production runtime:

```powershell
# Record a pulse, then replay it deterministically and check determinism:
biomech_replay.exe --model-package models/packaged/myoElbow `
    --record recordings/myoElbow_pulse.bactr --lockstep --frames 200 `
    --excite 0.3 --pulse-frames 60

biomech_replay.exe --model-package models/packaged/myoElbow `
    --replay recordings/myoElbow_pulse.bactr --lockstep --compare --tol 0.0
```

Before replaying, the recording's **identity is verified** against the loaded
model: model id, model hash, package hash, channel count, exact channel ordering,
and activation interval must match, or replay is refused with a per-field reason.

- **Lockstep** (`--lockstep`, default): advances with the additive ABI
  `bio_step_frame`, which steps synchronously on a **deterministic internal clock
  derived from simulated time** — it never reads the OS scheduler. Runs as fast as
  possible, no sleeping. Intended for regression tests. `bio_step_frame` is only
  valid while the runtime is paused (created/reset with `start=0`), so the live
  simulation thread is never a second writer of `mjData`.
- **Real-time** (`--realtime`): submits frames paced at the recorded activation
  interval to the live simulation thread. Intended for visualization / pipeline
  testing. The viewer's `--replay` uses this path.

`--compare` runs the recording twice in lockstep and reports **max_abs / RMS**
differences across `qpos`, `qvel`, `act`, `ctrl`, `actuator_force`, `ten_length`,
and compares numerical-warning counts. If the recording embeds `'C'` checkpoints,
replay verifies it reproduces each checkpoint's `bio_save_state` blob bit-for-bit.

### Determinism guarantees

Bit-exact replay is **expected on the same build, CPU, and MuJoCo version** — this
is what the lockstep regression test asserts (`--tol 0.0`). It is **not** assumed
across compilers, CPUs, or MuJoCo versions (floating-point contraction, SIMD, and
math-library differences apply); use `--tol ABS` / `--rel-tol REL` there. The
lockstep path has **no wall-clock dependency**, so results do not vary with
scheduling. This complements `biomech_physcheck`, which already proves bit-exact
`mj_getState`/`mj_setState` save-restore replay.

## Curated output profiles

An output *profile* is package metadata naming a recommended **subset** of sites
(plus a hand-root body) for common online use — e.g. an external EMG pipeline that
wants only fingertip and arm-marker landmarks, not all of myoArm's sites. It is
**metadata, not state omission**: the full state API is unchanged; consumers opt
in.

Profiles are declared per model alias in `tools/model_packager/config/models.json`
under `output_profiles`. At packaging time every configured site/body name is
validated against the real model (the probe's `sites`/`bodies` arrays):

- A site name absent from the model is **dropped and warned** by default, or an
  error under `--strict-names`.
- `bodies` is an ordered **candidate** list for the hand-root body (models name it
  differently); the packager keeps those that exist. None present → warn / (strict)
  error.

The validated profile — resolved names plus a `requested`/`missing` audit — is
embedded in `manifest/model_manifest.json` under `output_profiles`. There is no
literal wrist or palm site: the radius/ulna markers serve as wrist landmarks and
the hand-root body gives palm pose.

**Consumer side** (`src/runtime/output_profile.{hpp,cpp}`, MuJoCo-free): parse the
profiles and the manifest's `sites`/`bodies` arrays, resolve each name to a dense
index **once at initialization**, then copy only the curated subset out of a full
`BioStateFrame` with **no per-frame string lookups**. The k-th manifest site maps
to `site_pose[7k .. 7k+6]` (and the 6- and 3-wide velocity/contact blocks). Names
that do not resolve are skipped and reported.

## Contact-force caveat

The `contact_force` state field remains a **first-pass, per-site body-associated
summary** — it does not identify individual geoms or contact patches, and it is
**not** fingertip-pad force. It is preserved for backward compatibility and is
clearly distinguished in the viewer (which draws true MuJoCo contacts via the
supported visualization flags) and here. For per-geom or per-pad detail, add
dedicated MuJoCo `touch`/`force` sensors to the model and read `sensordata`.

## Known renderer limitations

- The viewer loads a second, visualization-only `mjModel` from the same package;
  it must be the same model the runtime loaded (same package) for poses to align.
- Muscle recoloring targets tendon geoms; actuators that are not tendon-driven are
  left with original colors.
- `force` normalization uses a running-peak reference; absolute force magnitude is
  not shown numerically per muscle (only via color).
- High-DPI: the framebuffer size (not window size) drives the viewport; monitor
  refresh rates other than 60 Hz are handled (render rate is independent of vsync
  when `--vsync off`).

## Headless fallback

Every path above has a headless equivalent: `biomech_viewer --headless` runs the
simulation + snapshot pipeline with no window; `biomech_replay --lockstep` needs
no display; and the whole default build (server, benchmark, replay, tests) builds
and runs without GLFW/OpenGL.
