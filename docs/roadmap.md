# Roadmap and phase status

The stable product is the native runtime and its C ABI
([`include/biomech/biomech_api.h`](../include/biomech/biomech_api.h)). Everything
else is a replaceable layer. Status of the eight phases from the design brief:

| Phase | Scope | Status |
| --- | --- | --- |
| 1 | Windows toolchain, two CMake presets, prebuilt-MuJoCo bootstrap, smoke test | **Foundation in place.** Presets + bootstrap + `biomech_server` smoke driver written; needs MuJoCo fetched to build. |
| 2 | `model_packager`: self-contained model dir, path rewrite, unique-name validation, manifest, `.mjb` | **Implemented.** Graph-based include/asset resolver, path rewriter, native MuJoCo validation (`model_probe`), runtime+dependency+provenance manifests, optional `.mjb`, 26 passing tests. Packaged + ran `arm26`. See [`model_packaging.md`](model_packaging.md). |
| 3 | Activation interface: manifest-driven channels, `ActivationFrame`, clamp / stale / missing-input policies, direct vs mapped | **Implemented** in the runtime (clamp, sequence/stale rejection, hold-then-decay, validity mask). Mapped mode lives upstream by design. **MyoSuite progression validated** — see below and [`myosuite_models.md`](myosuite_models.md). |
| 4 | Fixed-rate simulation: 3 threads, SPSC ring + mailbox, `mj_step` substeps, ZOH, deadline accounting | **Implemented.** Transport primitives unit-tested. |
| 5 | State-output API: opaque handle, versioned snapshots, counters, save/restore | **Implemented.** Field dictionary in [`state_fields.md`](state_fields.md). |
| 6 | Native GLFW/OpenGL renderer, 60–120 Hz, interpolation, headless mode | **Implemented** (`apps/biomech_viewer`, behind `-DBIOMECH_BUILD_VIEWER=ON`). Decoupled render thread with a visualization-only `mjData`, latest-value snapshot mailbox, generalized quaternion-correct interpolation, camera/overlays/muscle-color, headless mode. Deterministic recording (`.bactr`) + lockstep/real-time replay (`apps/biomech_replay`, `bio_step_frame`) and curated output profiles landed alongside. See [`viewer_replay.md`](viewer_replay.md). |
| 7 | Personalization: subject-parameter file applied at packaging time; layered validation | **Not started.** Belongs in `tools/model_packager`, not the stepping loop. |
| 8 | Nonstandard muscle behavior via plugins/patches, not core forks | **Not started.** `patches/mujoco/` reserved; source preset supports a vendored submodule. |

## Phase 3 (MyoSuite progression) — done

MyoSuite pinned and vendored; `myoElbow`, `myoHand`, and `myoArm` packaged,
validated (0 MuJoCo warnings, `.mjb` round-trip, reproducible hashes), actively
tested (`biomech_physcheck` 13/13 each), and benchmarked (`sim_ms/frame` = 10.000,
0 non-finite). The interval-driven substep policy replaced the fixed-5 policy
(drift-free accumulator, unit-tested). Full detail, dimensions, activation
semantics, state schema, and reproducibility recipe:
[`myosuite_models.md`](myosuite_models.md).

## Immediate next steps

1. `myoArmNoHandMuscles`: generate the static reduced XML via MyoSuite's mjSpec
   `edit_fn_arm_reaching` (needs MuJoCo Python + MyoSuite env); the alias
   currently packages the full arm base. The validated full `myoArm` is its
   superset. See [`myosuite_models.md`](myosuite_models.md). (Deliberately NOT a
   blocker for the viewer/replay milestone.)
2. Confirm the real hand-root **body** name in the packaged myoHand/myoArm and
   pin it in the `online_emg_default` profile's `bodies` candidate list; the
   packager validates the candidates and keeps whichever exists.
3. External EMG-to-muscle / synergy mapper validation against real-time replay
   through the viewer (the abstract activation interface is unchanged).
4. Personalization (Phase 7): apply subject parameters during packaging staging.

### Done in the viewer/replay milestone

- Native viewer (`apps/biomech_viewer`) with decoupled rendering, interpolation,
  camera, overlays, muscle color, and headless mode.
- Deterministic `.bactr` activation recording format + `biomech_replay`
  (lockstep via `bio_step_frame`, real-time, `--compare`); additive ABI minor 2.
- Curated output profiles as validated package metadata + a MuJoCo-free consumer
  resolver. See [`viewer_replay.md`](viewer_replay.md).

## Design invariants (do not regress)

- The simulation thread never blocks on rendering, logging, networking, or the
  decoder. Only control-plane ops (reset/save/restore) briefly take `sim_mutex_`.
- No MuJoCo type crosses the C ABI.
- Channel/state names are resolved once at init; per-frame traffic is dense arrays.
- The runtime has no dependency on the EMG decoder or on Python/Gymnasium/MyoSuite
  at runtime.
