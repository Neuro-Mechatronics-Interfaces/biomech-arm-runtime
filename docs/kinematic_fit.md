# External kinematic fit (ABI minor 7)

A generic surface for registering the model to **external kinematic evidence** — camera hand/arm landmarks, a motion-capture rig, or any source that can report where named model sites/bodies are in space. It is deliberately free of any tracker-specific vocabulary (no MediaPipe/vision types anywhere): the runtime only ever learns *which manifest site/body* each observed point corresponds to, never what produced it.

The surface is **additive** over the existing C ABI (`libbiomech_android.so`, `NativeBridge`, `BiomechRuntime`): no existing entry point or struct field moved. New structs are `struct_size`-gated exactly like the ABI-minor-3/6 additions.

- Introduced in C ABI minor 7; the current ABI minor 8 library reports `0x000800`.
- Introduced in AAR 0.7.0; current artifact: `local.biomech:biomech-runtime:0.8.0`.
- Introduced in manifest schema 3; current schema 4 retains the unchanged
  `"kinematic_fit"` section and adds the independent CMC capability.

## Two-phase control-plane model

The fit is split into a **pure computation** and a **separate explicit apply**, so a candidate can be inspected before anything touches the running simulation.

1. **`bio_fit_observations`** — a side-effect-free computation. It runs a bounded,
   deterministic **damped Gauss-Newton** registration on a *scratch* `mjData`
   (never the live integration state or the lock-free rings), starting from the
   current live `qpos`, and returns an **owned candidate** (a proposed generalized
   position `qpos`) plus **diagnostics**. It does **not** change what the simulation
   is doing. Like the inverse solves and `bio_reset`, it briefly takes the sim mutex.

2. **`bio_apply_fit_candidate`** — *stages* an already-computed candidate. The
   **simulation thread is the sole owner/writer of authoritative MuJoCo state**; it
   consumes the staged `qpos` at the next **10 ms / 100 Hz frame boundary**
   (`bio_step_frame` while paused, or the real-time loop while running). Nothing is
   written to `mjData` on the caller/JNI thread. The candidate is validated against
   the model generation and freshness first.

No optimizer, allocation-heavy, logging, file, UI, or JNI-callback work ever runs on the simulation thread. The only per-frame cost the fit adds to the loop is the one-shot copy of a staged `qpos` at the boundary.

## Observations, identifiers, and coordinate frames

An observation batch (`BioObservationBatch`) carries a single **space** for all its points, a capture timestamp, and an array of `BioObservation`. Each observation names a model feature by its **manifest id**:

- `BIO_OBS_TARGET_SITE` → the manifest `"sites"[].index` (a MuJoCo site id).
- `BIO_OBS_TARGET_BODY` → the manifest `"bodies"[].index` (a MuJoCo body id).

Read `bio_get_manifest` once at load, map your landmark names to those ids, and pass the ids here. No new id space is introduced; the authoritative id lists are still `"sites"` / `"bodies"`.

### `BIO_OBS_SPACE_WORLD_3D`

- `point = (x, y, z)` in **metres**, in the **same right-handed world frame** as
  `BioStateFrame.site_pose` / `body_pose` (the MuJoCo world frame). Compared
  directly to the model site/body world position. Camera metadata is ignored.

### `BIO_OBS_SPACE_IMAGE_2D`

- `point = (u, v, unused)` in **pixels**. Image convention: origin at the
  **top-left**, `+u` right, `+v` **down**. Requires `BioCameraMetadata`.
- **Intrinsics** are the standard pinhole parameters in pixels (`fx, fy, cx, cy`).
- **Extrinsics** give the **world → camera** rigid transform: for a world point
  `Xw`, the camera-frame point is
  `Xc = R(cam_from_world_quat) · Xw + cam_from_world_pos` with `cam_from_world_quat`
  a `(w, x, y, z)` quaternion (normalized internally) and `cam_from_world_pos` in
  metres. The camera looks down **+Z_cam** (OpenCV convention); a model point
  projects to a pixel only when `Xc.z > 0`:
  `u = fx·Xc.x/Xc.z + cx`, `v = fy·Xc.y/Xc.z + cy`. `image_width/height` are
  informational (points outside them are still used).

### Confidence

`confidence` is normally in `[0,1]`. A point with `confidence <= 0` is **counted** (`rejected_count`) but contributes nothing to the solve; larger confidence weights a point more heavily in the least-squares objective.

### Input memory ownership

Every array reachable from a `BioObservationBatch` (the observations and the optional camera metadata) is **borrowed for the duration of the `bio_fit_observations` call only**. The runtime copies whatever it needs before returning, so the caller may free or reuse those buffers the instant the call returns. The returned candidate owns its own storage.

## Deterministic rejection

Before any solve, a batch is rejected with `BIO_ERR_INVALID_ARGUMENT` when it is malformed: a `struct_size` smaller than the ABI struct, `IMAGE_2D` without camera metadata, non-finite camera intrinsics/extrinsics, an unknown target kind, an out-of-range site/body id, a non-finite point coordinate, or **zero matched points** (every point had `confidence <= 0`). Diagnostics (`matched_count`, `rejected_count`, …) are still populated where possible so a caller can see *why* it was rejected; `*out_candidate` is set to `NULL` on any error.

## Diagnostics

`BioFitDiagnostics` reports registration/match counts, objective quality, timing, and joint-limit effects. Residuals are in the batch's **native units** (pixels for `IMAGE_2D`, metres for `WORLD_3D`), confidence-weighted RMS across all matched points and coordinates, so `residual_rms_before` and `residual_rms_after` are directly comparable and `(before − after)` is the fit's improvement.

| field | meaning |
|---|---|
| `observation_count` / `matched_count` / `rejected_count` | points supplied / used / dropped |
| `iterations` / `converged` | GN steps performed; whether `max\|dq\|` fell below `eps` |
| `residual_rms_before` / `residual_rms_after` | weighted RMS at the base state and the candidate |
| `max_abs_dq` | largest per-DOF change base → candidate |
| `clamped_joint_count` | limited joints the fit held at a range endpoint |
| `capture_time_ns` | batch capture time (downstream age basis) |
| `base_sim_time_ns` | `sim_time_ns` of the state the fit started from |
| `model_generation` | generation the candidate is bound to |

## Candidate ownership, generation binding, and freshness

A `BioFitCandidate` is **owned by the caller** and freed with `bio_fit_candidate_destroy` (NULL-safe). It is bound to the producing runtime instance and the **model generation** at fit time. The runtime keeps a generation counter that **increments on every `bio_reset` and `bio_restore_state`**.

`bio_apply_fit_candidate` rejects, deterministically:

- a candidate from a **different handle** (foreign) → `BIO_ERR_STALE_FRAME`;
- a candidate whose generation no longer matches (a reset/restore happened after
  the fit — **stale**) → `BIO_ERR_STALE_FRAME`;
- a candidate that was **already applied** (consumed) → `BIO_ERR_STALE_FRAME`.

A successfully applied candidate has already had its `qpos` copied into the runtime, so it may be destroyed immediately after `bio_apply_fit_candidate` returns `BIO_OK`. A pending staged candidate is discarded by `bio_reset` / `bio_restore_state`.

## The apply boundary (exactly when it becomes visible)

`bio_apply_fit_candidate` copies the candidate `qpos` into a staged buffer under the sim mutex and returns; it does **not** write `mjData`. The simulation thread consumes it at the **start of the next `run_frame`** — i.e. the next 10 ms / 100 Hz boundary — writing `d->qpos` and refreshing kinematics before that frame's physics step. Consequences that are directly tested:

- While the runtime is **paused** (`start_running = 0`), an applied candidate is
  **not** visible to `bio_poll_state` until the next `bio_step_frame`. A poll taken
  between apply and step returns the unchanged pre-apply state.
- The **lockstep** path (`bio_step_frame`) and the real-time loop share the same
  `run_frame`, so apply behaves identically whether or not the real-time thread is
  running.

If several candidates are staged before a boundary, **latest-wins**: the most recent successful stage is applied and earlier un-consumed stages are discarded.

## Joint-limit policy

The fit **always solves within the model joint limits** (single-DOF hinge/slide joints are projected into range every iteration), so a candidate `qpos` is never itself out of range. `bio_apply_fit_candidate`'s `joint_limit_policy` (`BioFitJointLimitPolicy`) governs a candidate whose fit *saturated* a limit (`clamped_joint_count > 0` — the observations implied an unreachable posture):

- `BIO_FIT_LIMIT_CLAMP` (default) — apply the limit-respecting candidate as-is.
- `BIO_FIT_LIMIT_REJECT` — refuse it, returning `BIO_ERR_INFEASIBLE` without
  staging.

Limits are never silently violated: `CLAMP` holds at the limit (recorded in `clamped_joint_count`), `REJECT` refuses.

## Thread safety

- `bio_fit_observations` and `bio_apply_fit_candidate` each briefly take the sim
  mutex (like `bio_reset`); they are mutually excluded with `run_frame` and the
  other control-plane ops, and run concurrently with the lock-free
  `bio_submit_activation` / `bio_poll_state` hot paths.
- The simulation thread stays the sole writer of authoritative `mjData`: apply only
  *stages*; the sim thread applies.
- A `BioFitCandidate` handle is **not** itself thread-safe — use one candidate from
  one thread. The runtime never retains the candidate pointer past a successful
  apply (it copies the `qpos`), so there is no use-after-free across threads if the
  caller does not apply and destroy the same candidate concurrently.

## C ABI example

```c
/* One 100 Hz control-plane cycle: register the model to WORLD_3D landmarks. */
BioObservation obs[N];                 /* fill target_type/target_id/point/confidence */
BioObservationBatch batch = {0};
batch.struct_size = sizeof(batch);
batch.space = BIO_OBS_SPACE_WORLD_3D;
batch.capture_time_ns = capture_ns;
batch.observation_count = N;
batch.observations = obs;              /* borrowed for this call only */

BioFitDiagnostics diag = { .struct_size = sizeof(diag) };
BioFitCandidate* cand = NULL;
int st = bio_fit_observations(h, &batch, /*options=*/NULL, &cand, &diag);
if (st == BIO_OK && diag.residual_rms_after < diag.residual_rms_before) {
    st = bio_apply_fit_candidate(h, cand, BIO_FIT_LIMIT_CLAMP); /* staged */
}
bio_fit_candidate_destroy(cand);       /* safe once applied (or on any path) */
/* The new posture is visible after the next bio_step_frame (paused) or frame. */
```

## Kotlin API

`BiomechRuntime.fitObservations(space, captureTimeNs, observations, camera?, options)` returns an owned `FitCandidate` (`qpos` + `diagnostics`) without touching the live sim; `BiomechRuntime.applyFitCandidate(candidate, policy)` stages it for the next boundary. Value types (`KinematicObservation`, `CameraMetadata`, `FitOptions`, `FitDiagnostics`, `FitCandidate`) and enums (`ObservationSpace`, `ObservationTarget`, `JointLimitPolicy`) live in `KinematicFit.kt` and carry no vision dependency. `FitCandidate` is `AutoCloseable` — close it to free the native handle (safe immediately after a successful apply).

```kotlin
val obs = landmarks.map {
    KinematicObservation(ObservationTarget.BODY, it.bodyId,
                         floatArrayOf(it.x, it.y, it.z), it.confidence)
}
rt.fitObservations(ObservationSpace.WORLD_3D, captureNs, obs).use { cand ->
    if (cand.diagnostics.residualRmsAfter < cand.diagnostics.residualRmsBefore) {
        rt.applyFitCandidate(cand, JointLimitPolicy.CLAMP)   // visible next frame
    }
}
```

The JNI mapping (`NativeBridge.fitObservations` / `applyFitCandidate` / `fitCandidateDestroy`) passes observations as dependency-light parallel arrays (`targetTypes`, `targetIds`, `points`, `confidences`) and copies all buffers safely (`Get/SetArrayRegion`); no MuJoCo or vision type crosses JNI, and no second native library is introduced.

## Tests

- `tests/inverse/test_kinematic_fit.cpp` — MuJoCo-free kernel: pinhole projection,
  weighted RMS, and a damped Gauss-Newton step for WORLD_3D and IMAGE_2D (CI gate).
- `tests/api/test_kinematic_fit_abi.cpp` — full C ABI against a packaged model
  (myoElbow): ABI version, id resolution, IMAGE_2D/WORLD_3D happy paths, invalid
  inputs, diagnostics, no live-state mutation during fit, deferred apply visible
  only at the next boundary, stale/foreign/consumed rejection, and joint-limit
  reject/clamp.
- `android/.../test/.../KinematicFitTest.kt` — pins the Kotlin enum native values to
  the C ABI and checks candidate lifecycle. The device-boundary is covered by the
  desktop C-ABI test above; add an instrumented test when a device/emulator with a
  packaged model is available.
