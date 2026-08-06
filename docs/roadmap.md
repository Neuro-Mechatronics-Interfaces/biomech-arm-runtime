# Roadmap and phase status

The stable product is the native runtime and its C ABI
([`include/biomech/biomech_api.h`](../include/biomech/biomech_api.h)). Everything
else is a replaceable layer. Status of the eight phases from the design brief:

| Phase | Scope | Status |
| --- | --- | --- |
| 1 | Windows toolchain, two CMake presets, prebuilt-MuJoCo bootstrap, smoke test | **Foundation in place.** Presets + bootstrap + `biomech_server` smoke driver written; needs MuJoCo fetched to build. |
| 2 | `model_packager`: self-contained model dir, path rewrite, unique-name validation, manifest, `.mjb` | **Implemented.** Graph-based include/asset resolver, path rewriter, native MuJoCo validation (`model_probe`), runtime+dependency+provenance manifests, optional `.mjb`, 26 passing tests. Packaged + ran `arm26`. See [`model_packaging.md`](model_packaging.md). |
| 3 | Activation interface: manifest-driven channels, `ActivationFrame`, clamp / stale / missing-input policies, direct vs mapped | **Implemented** in the runtime (clamp, sequence/stale rejection, hold-then-decay, validity mask). Mapped mode lives upstream by design. |
| 4 | Fixed-rate simulation: 3 threads, SPSC ring + mailbox, `mj_step` substeps, ZOH, deadline accounting | **Implemented.** Transport primitives unit-tested. |
| 5 | State-output API: opaque handle, versioned snapshots, counters, save/restore | **Implemented.** Field dictionary in [`state_fields.md`](state_fields.md). |
| 6 | Native GLFW/OpenGL renderer, 60–120 Hz, interpolation, headless mode | **Stub** (`apps/biomech_viewer`). Runtime is already renderer-agnostic; viewer consumes the C ABI. |
| 7 | Personalization: subject-parameter file applied at packaging time; layered validation | **Not started.** Belongs in `tools/model_packager`, not the stepping loop. |
| 8 | Nonstandard muscle behavior via plugins/patches, not core forks | **Not started.** `patches/mujoco/` reserved; source preset supports a vendored submodule. |

## Immediate next steps

1. With `MYOSUITE_ROOT` set to a pinned MyoSuite checkout, package `myoElbow`
   (then `myoHand → myoArmNoHandMuscles → myoArm`) via the packager alias table —
   no model-specific code needed. See [`model_packaging.md`](model_packaging.md).
2. Add a lockstep replay harness (paused start, `bio_reset` + fixed activation +
   `bio_save_state`) for tight deterministic-replay checks — the wall-clock-paced
   path in `biomech_server --check-determinism` is only a loose smoke check.
3. Wire GLFW into `biomech_viewer` behind `-DBIOMECH_BUILD_VIEWER=ON`.
4. Personalization (Phase 7): apply subject parameters during packaging staging.

## Design invariants (do not regress)

- The simulation thread never blocks on rendering, logging, networking, or the
  decoder. Only control-plane ops (reset/save/restore) briefly take `sim_mutex_`.
- No MuJoCo type crosses the C ABI.
- Channel/state names are resolved once at init; per-frame traffic is dense arrays.
- The runtime has no dependency on the EMG decoder or on Python/Gymnasium/MyoSuite
  at runtime.
