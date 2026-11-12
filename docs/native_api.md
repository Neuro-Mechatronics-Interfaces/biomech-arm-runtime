# Native C ABI and Android JNI contract

This reference covers ABI **0.10.0** in [`biomech_api.h`](../include/biomech/biomech_api.h), implemented by [`biomech_api.cpp`](../src/api/biomech_api.cpp). The header is authoritative for exact C declarations and struct layouts. The [primary model guide](primary_model.md) explains why `myoHand` is the hand-integration reference; the API itself accepts other packaged models.

## Library and version boundary

Desktop clients link `biomech.dll`/its import library; Android's `libbiomech_android.so` compiles the same C ABI implementation plus [`biomech_jni.cpp`](../android/biomech-runtime/src/main/cpp/biomech_jni.cpp), linking `libmujoco.so`. The AAR also carries `libc++_shared.so` for `arm64-v8a`. The host application supplies extracted model assets. No MuJoCo structs, electrode packets, or tracker-specific objects cross the public ABI.

`bio_abi_version()` packs `(major << 16) | (minor << 8) | patch`. Compare the major and require a minor at least as new as every capability used. Initialize structs to zero and set every applicable `struct_size = sizeof(struct)`, including output structs. Respect reserved fields. Size-gating exists on appended fields and newer analysis structures; it is not a general guarantee that `bio_create` can read an arbitrarily truncated legacy `BioConfig`.

Kotlin callers use `com.biomech.runtime.BiomechRuntime`. `NativeBridge` is internal: the bridge exports `Java_com_biomech_runtime_NativeBridge_<method>` JNI symbols with the signatures declared in [`NativeBridge.kt`](../android/biomech-runtime/src/main/kotlin/com/biomech/runtime/NativeBridge.kt). Its `Long` runtime handle points to an Android wrapper, not directly to a C `BioHandle`; never exchange the two. Candidate and replay handles are separate owned objects. R8 consumer rules preserve the binding names. Build matching Kotlin and native artifacts together.

The legacy Python ctypes config definition currently lacks `activation_interval_s` and has an older reserved layout. Its offsets do not match the current C header; regenerate or correct and verify the binding before loading current binaries. Rust bindings remain a placeholder. For new FFI clients, derive layouts from this header and check `sizeof`/`offsetof` against a native probe rather than copying those older definitions.

## Method inventory

Names in the middle column are internal JNI methods. Public Kotlin methods appear in the final column. Unqualified C functions below all use the `bio_` prefix.

| C export | JNI method | Public Kotlin equivalent / contract |
| --- | --- | --- |
| `bio_abi_version`, `bio_build_string`, `bio_status_string` | `abiVersion`, `buildString`, `statusString` | Companion `nativeAbiVersion`, `nativeBuildString`; status messages via exceptions |
| `bio_create` | `create` | `load(modelPackage, activationIntervalSeconds=0.010, startRunning=true, emitQacc=false, fusimotorMode=FUSIMOTOR_OFF)` |
| `bio_get_manifest` | `manifestJson` | `modelInfo` parses runtime counts and package metadata |
| `bio_submit_activation` | `submitActivation` | `submitActivationFrame(sequence, sourceTimeNs, activation, validityMask=null)` |
| `bio_poll_state` | `pollInto` | `pollState(profile="online_emg_default")` |
| `bio_step_frame` | `stepFrame(handle, frames)` | `stepFrames(frames)` or submit-and-step `stepFrame(sequence, sourceTimeNs, activation)`; paused only |
| `bio_reset` | `reset` | `reset(useKeyframe=false, keyframeIndex=0, start=true, clearCounters=true)` |
| `bio_save_state`, `bio_restore_state` | `saveState`, `restoreState` | Owned `ByteArray` checkpoint and restore |
| `bio_destroy` | `destroy` | `close()`; Kotlin close is idempotent |
| `bio_set_mocap_pose` | `setMocapPose` | World position `[3]`, WXYZ quaternion `[4]`, manifest mocap index |
| `bio_set_body_wrench` | `setBodyWrench` | World force `[3]` N and torque `[3]` N m, manifest body ID; persists until cleared |
| `bio_set_gravity` | `setGravity` | Gravity `[3]` m/s², staged at a step boundary |
| `bio_submit_fusimotor` | `submitFusimotor` | Optional gamma `[nspindle]`; default mode OFF produces unavailable Ia values |
| `bio_inverse_activation` | `inverseActivation` | qpos `[nq]`, optional qvel/qacc `[nv]`, output activation `[nu]` |
| `bio_inverse_activation_for_joints` | `inverseActivationForJoints` | Manifest hinge/slide joint IDs and targets, static hold from rest |
| `bio_solve_activation_for_generalized_force` | `solveActivationForGeneralizedForce` | qpos `[nq]`, target qfrc `[nv]`, optional positive weights `[nu]` and DOF mask `[nv]` |
| `bio_bias_force` | `biasForce` | Static inverse generalized force `[nv]` at qpos `[nq]` |
| `bio_get_mesh_geometry` | `meshGeomCount`, `meshGeomInfo`, `meshGeomData` | `meshGeometry()`, load-time/cached body-local meshes |
| `bio_get_muscle_viz_geometry` | `muscleVizGeomCount`, `muscleVizGeomInfo`, `muscleVizGeomData`, `muscleVizChannelFingerprint` | `muscleVizGeometry()`, channel-keyed body-local paths |
| `bio_fit_observations` | `fitObservations` | Owned `FitCandidate` from world-3D or calibrated image-2D point evidence |
| `bio_fit_candidate_get_qpos`, `bio_fit_candidate_get_diagnostics` | Copied during `fitObservations` | Candidate qpos and diagnostics; copied storage |
| `bio_apply_fit_candidate` | `applyFitCandidate` | Stage for next frame, with clamp/reject joint-limit policy |
| `bio_fit_candidate_destroy` | `fitCandidateDestroy` | `FitCandidate.close()` / `use` |
| `bio_evaluate_pose` | `evaluatePose` | `evaluatePose(qpos, profile)` returns copied scratch site/body poses |
| `bio_solve_cmc_trajectory` | `solveCmcTrajectory` | Buffered `CmcTrajectoryInput` and `CmcOptions` to `CmcTrajectoryResult` |
| No public C export | `startRecording`, `stopRecording` | `.bactr` helpers on `BiomechRuntime`; implemented around the C++ recording helper |
| No public C export | `replayLoad`, `replayInfo`, `replayFrame`, `replayClose` | `ReplayReader.open(...).use { ... }` |
| No public C export | `selfTest` | Internal Android instrumentation diagnostic |

Scene/gamma methods require minor 3; static inverse 4; force allocation/bias 5; mesh/body pose 6; kinematic fit 7; CMC 8; muscle paths 9; scratch pose evaluation 10. Consult the algorithm-specific documents for candidate generation binding and CMC option constraints.

## Forward input, timing, and threading

`BioConfig` accepts exactly one UTF-8 XML or MJB path. XML loads its relative includes/assets from a self-contained package. MJB is pinned to the MuJoCo version; Android deliberately uses XML. `activation_interval_s=0` selects 0.010 s unless the legacy substep override is supplied. Physics timestep must not exceed the interval. Noninteger step ratios use a drift-bounded accumulator.

`BioActivationFrame` has a strictly increasing `uint64_t sequence`, `int64_t source_time_ns`, `channel_count=nu`, float excitation `[nu]`, and optional byte validity `[nu]` (zero holds that model channel). Inputs are copied during submission. In Kotlin, use nonnegative increasing `Long` sequence values and check every `SubmitResult`. Validate finite values and the manifest's channel ranges upstream. A sleeve quality mask `[128]` must be translated into model-channel validity; it cannot be passed directly to a 39-channel model.

Native `BIO_OK` on submission means queued. Sequence/staleness and clamp/reject checks occur when the simulator consumes the newest queued record; older queued records are discarded. A full ring returns `BIO_ERR_STALE_FRAME`. Use `applied_sequence`, `dropped_input_count`, and the actual `ctrl` snapshot to determine what reached physics. Kotlin's `stepFrame` convenience method currently ignores its internal submit status; explicit submit, `stepFrames(1)`, and poll allow callers to inspect both stages.

Default missing-input handling holds for 30 ms then exponentially decays with a 50 ms time constant. The source timestamp threshold (default 200 ms) is checked against the newest applied source timestamp; it is not a maximum wall-clock input-age guarantee. Use upstream age checks as well. Monotonic capture times must share the runtime epoch, or be mapped into it, for `input_age_ns = produced_wall_ns - input_source_time_ns` to be meaningful. Android uses a `steady_clock`/CLOCK_MONOTONIC native path; verify its offset to the acquisition clock and do not mix wall time or suspend-inclusive clocks without conversion. Offline lockstep uses a synthetic timeline; its wall/source-age fields are not acquisition latency measurements.

Use **one submitting thread and one polling thread per handle**, concurrently with each other. The rings are SPSC and the mailbox has one consumer. Kotlin read locks protect lifecycle access, not multiple simultaneous producers/pollers. Serialize gamma submissions on one producer too. Finish all calls before C `bio_destroy`; double-destroy or use of a freed C pointer is invalid. Control-plane operations serialize on the simulation mutex and may stall real-time physics, so run long analysis on a separate paused handle. Keep recording I/O off a latency-critical experiment path until its behavior is measured or changed.

Polling returns the latest snapshot and may return the same `frame_index` repeatedly. Creation publishes an initial snapshot, including when paused. Poll success does not prove a new excitation was applied. Reset starts a new sequence/timing segment and invalidates outstanding fit candidates; coordinate producer activity around it rather than assuming it is an acquisition-stream barrier.

## Output sizes and ownership

| Data | Storage/lifetime |
| --- | --- |
| Manifest | Query `bio_get_manifest(h, NULL, &size)`; allocate `size` bytes including NUL, then fetch. Package-only profiles/scene provenance are separate metadata. |
| `BioStateFrame` arrays | Borrowed until the next poll on that handle; copy before retaining or sharing. C emits full site/body arrays. |
| Kotlin `BiomechState` | Newly allocated/copy-owned arrays per poll; site blocks are profile-filtered. Treat arrays as read-only by convention. |
| Mesh/muscle geometry | C pointers borrow handle-owned immutable data until destroy; Kotlin copies/cache owns its geometry. |
| Inverse, CMC, evaluate outputs | Caller-owned output arrays; input pointers are borrowed for the call only. |
| Fit candidate | Independently owned; destroy once. After successful apply its staged qpos is copied and the candidate can be destroyed immediately. |
| Serialized state | Caller-owned byte buffer; size-query before allocation; MuJoCo-version and native model-identity checked on restore. |

Generalized arrays use `nq`, `nv`, `nu`, and `na` separately. Site pose is `7*nsite`, velocity `6*nsite`, contact summary `3*nsite`; body pose is `7*nbody`. Poses use metres followed by `(qw,qx,qy,qz)` in world coordinates. Native `bio_evaluate_pose` requires exact full site/body output lengths, while JNI performs profile filtering after evaluation. `BioStateFrame` contains optional qacc and sensordata; the present JNI/Kotlin snapshot omits both. The 17-slot JNI header and primitive array types are specified in [android_api.md](android_api.md).

## Status and inverse-analysis semantics

`BIO_OK=0`; failures are negative. The enum in the header includes invalid argument `-1`, ABI mismatch `-2`, load `-3`, manifest truncation `-4`, channel mismatch `-5`, stale `-6`, no state `-7`, serialization `-8`, numerical `-9`, not running `-10`, internal `-11`, infeasible `-12`.

Static inverse/force C calls write bounded best-effort activation even on `INFEASIBLE`. Kotlin's static wrappers throw and do not return that vector. CMC instead retains best-effort results with a status in both C and Kotlin. Infeasibility is an optimization residual test, not a demonstration that a human cannot perform a posture. Inspect geometry, loads, constrained DOFs, saturation, and tracking error before admitting any reference labels.

Inverse/force scratch calculations reset state; a live `setBodyWrench` or live object pose is not automatically reproduced there. Force allocation uses the caller's qfrc target and subtracts actuator passive bias internally; `biasForce` returns static `qfrc_inverse`. Test those force conventions against measured load cases before constructing voluntary-versus-hold targets. Optional actuator weights alter an optimization prior; they do not establish electrode-to-muscle observability.

Kotlin argument checks may throw `IllegalArgumentException`, lifecycle `check` calls may throw `IllegalStateException`, and native failures usually throw `BiomechException`. Submission reports normal flow outcomes through `SubmitResult`; poll is nullable for `NO_STATE` and can throw for other statuses. Check numerical flags independently of API return status. Ia NaNs with fusimotor mode OFF are intentional unavailability.

## Minimal paused C example

This C99 function loads an extracted hand XML, prints the authoritative runtime manifest, submits a finite zero-excitation frame, and checks that sequence 1 was applied. Link it to the native library; it is a transport smoke test, not a functional grasp or calibration. `source_ns` is the chosen capture/synthetic timestamp. Production callers parse and persist the manifest, including channel identities.

```c
#include <biomech/biomech_api.h>
#include <stdio.h>
#include <stdlib.h>

int smoke_step(const char *xml_path, int64_t source_ns) {
    uint32_t abi = bio_abi_version();
    if ((abi >> 16) != BIOMECH_ABI_VERSION_MAJOR || ((abi >> 8) & 255u) < 10)
        return BIO_ERR_ABI_MISMATCH;
    BioConfig cfg = {0};
    cfg.struct_size = sizeof cfg;
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = xml_path;
    cfg.activation_interval_s = 0.010;
    cfg.start_running = 0;
    int rc = BIO_OK;
    BioHandle *h = bio_create(&cfg, &rc);
    if (!h) return rc;
    char *manifest = NULL;
    float *excitation = NULL;
    size_t bytes = 0;
    BioStateFrame state = {0};
    state.struct_size = sizeof state;
    if ((rc = bio_get_manifest(h, NULL, &bytes)) != BIO_OK) goto done;
    manifest = (char *)malloc(bytes);
    if (!manifest) { rc = BIO_ERR_INTERNAL; goto done; }
    if ((rc = bio_get_manifest(h, manifest, &bytes)) != BIO_OK) goto done;
    puts(manifest);
    if ((rc = bio_poll_state(h, &state)) != BIO_OK) goto done;
    excitation = (float *)calloc(state.ctrl_count, sizeof *excitation);
    if (!excitation) { rc = BIO_ERR_INTERNAL; goto done; }
    BioActivationFrame frame = {0};
    frame.sequence = 1;
    frame.source_time_ns = source_ns;
    frame.channel_count = state.ctrl_count;
    frame.excitation = excitation;
    if ((rc = bio_submit_activation(h, &frame)) != BIO_OK) goto done;
    if ((rc = bio_step_frame(h, 1)) != BIO_OK) goto done;
    if ((rc = bio_poll_state(h, &state)) != BIO_OK) goto done;
    if (state.applied_sequence != 1 || (state.flags & BIO_STATE_DIVERGED))
        rc = BIO_ERR_NUMERICAL;
    /* Copy any required state arrays here, before the next poll/destroy. */
done:
    free(excitation);
    free(manifest);
    bio_destroy(h);
    return rc;
}
```

For Android packaging/build commands see [android/README.md](../android/README.md). For acquisition metadata, unsupervised analysis, prediction baselines, and validation gates see [hdsemg_integration.md](hdsemg_integration.md).
