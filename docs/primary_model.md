# Primary hand model and repository review

Review date: 2026-11-12. This guide describes the checked-in implementation and the locally generated packages inspected during review. Generated packages are ignored by Git; discover dimensions and identities again when rebuilding them.

## Model selection

Use **`myoHand` as the reference for hand-focused Android integration**. This is a choice based on existing consumers and tests, rather than a restriction in JNI:

- `tools/inverse_targets_export/export_inverse_targets.py` defaults to `myoHand`. Its exported `biomech_inverse_targets.json` and the two asset copies under `android/MyoHID/` identify that model.
- `tests/api/test_mesh_and_body_pose.cpp` runs against the hand package; the Android sample also has a hand-mesh test.
- `android/biomech-sample/build.gradle.kts` stages `myoElbow,myoHand,myoArm` by default. The runtime AAR bundles no model and `NativeBridge.create` loads whichever packaged XML the caller supplies.
- `android/MyoHID/` in this checkout contains exported assets, not the complete downstream MyoHID application. Those assets establish target-model identity, not a verified end-to-end sleeve integration.

`myoArm` is the more extensive anatomical model. Use it when shoulder/elbow configuration, reaching, proximal loads, or an object scene must be represented. A forearm sleeve alone does not measure its proximal muscles; those states and inputs need additional evidence or explicit assumptions. `myoArmNoHandMuscles` currently aliases the full arm entry unless a separate reduction is performed; it is not a validated alternative hand model.

| Model/package | nq / nv | Excitation / activation counts | Bodies / sites / tendons | Intended role |
| --- | --- | --- | --- | --- |
| `myoElbow` | 1 / 1 | 6 / 6 | 5 / 39 / 6 | Small deterministic API and inverse-analysis regression fixture |
| `myoHand` | 23 / 23 | 39 / 39 | 39 / 328 / 39 | Hand/wrist/forearm rotation, hand-target export, reference sleeve integration |
| Neutral upstream `myoArm` | 38 / 38 | 63 / 63 | 40 / 507 / 67 | Full arm and hand without the packager's added scene |
| Locally packaged `myoArm` with current scene configuration | 45 / 44 | 63 / 63 | 42 / 507 / 67 | Adds mocap `rest_surface` and a free-joint `prop_ball` |

The current arm scene in `tools/model_packager/config/models.json` adds seven position coordinates and six velocity DOFs for the ball. Its quaternion explains `nq != nv`. Historical tables showing 38/38 describe the neutral anatomy, not this configured package. All inspected MyoSuite packages use a 0.002 s physics timestep and a nominal 0.010 s activation interval (five substeps). Model dimensions are not ABI constants.

The model sources are pinned to MyoSuite `94300995076b20ed6a8cfc65794c54bc997a0697`, `myo_sim` `33f3ded946f55adbdcf963c99999587aadaf975f`, and MuJoCo 3.2.6; see `versions.lock` and [model packaging](model_packaging.md).

## Hand coordinates and outputs

`myoHand` includes forearm `pro_sup`, wrist `deviation` and `flexion`, four thumb coordinates, and four coordinates for each other digit. Resolve joint IDs and `qposadr`/`dofadr` from `joints`; a joint ID is not generally a position-array offset. The index MCP flexion joint is **`mcp2_flexion`**, not `index_mcp_flex`. Hinge positions are radians; velocities are rad/s. Check joint ranges and sign conventions against reference motion before converting glove or camera angles.

There are 39 muscle excitation channels, including forearm and intrinsic hand actuators. `activation_channels[i]` defines `ctrl[i]`; use the manifest's `act_index`/`act_num` for internal activation storage. Equal counts in these models do not make `ctrl` and `act` interchangeable. `ctrl` is excitation; `act` evolves through activation dynamics; actuator force also depends on length and velocity. The 128 recording channels of a sleeve are a different space from these 39 model channels.

The resolved hand `online_emg_default` profile contains `THtip`, `IFtip`, `MFtip`, `RFtip`, and `LFtip`. The requested `R.Ulna_marker` and `R.Radius_marker` are absent in this hand model; the packager records them in `missing_sites`. They are available in the full arm. The current resolver retains all existing body candidates (`lunate`, `firstmc`, `radius`); it does not select one authoritative palm body. Choose and calibrate a palm frame explicitly, including any offset to the measured landmark. There is no literal `hand_root` body in these inspected packages.

The C state exposes all sites and all bodies. JNI filters site pose/velocity/contact blocks to the resolved profile while retaining full generalized state and full body poses. Profile names and flags are metadata; they do not reduce physics or guarantee that all other arrays are omitted. Unknown or absent profiles fall back to all sites in the current bridge. See [state fields](state_fields.md) for units, quaternions, contact attribution, and ownership.

## Exported capabilities

The current header ABI is **0.10.0**. Android's configured artifact version is also 0.10.0, while the root CMake project still identifies itself as 0.9.0. Query `bio_abi_version()` or `BiomechRuntime.nativeAbiVersion()` for native capabilities; filenames and project versions alone do not establish them.

| Use | Supported operation | Interpretation |
| --- | --- | --- |
| Excitation-driven state | `submitActivationFrame` + `pollState`, or paused stepping | Forward simulation from model-ordered controls; needs a calibrated EMG decoder |
| Pose-only prediction | `evaluatePose` | Map predicted qpos to body/site poses on scratch state; no live state change or muscle inference |
| Register measured landmarks | `fitObservations`, inspect candidate, optionally `applyFitCandidate` | Fit positions to model geometry; fit quality and observability must be checked |
| Static model reference | `inverseActivation`, `inverseActivationForJoints` | One bounded, regularized activation solution for specified kinematics |
| Explicit force reference | `solveActivationForGeneralizedForce`, `biasForce` | Isometric force allocation with optional actuator costs and constrained DOFs |
| Buffered trajectory reference | `solveCmcTrajectory` | Acausal kinematics-derived reference with tracking/feasibility diagnostics |
| Scenes and loads | `setMocapPose`, `setBodyWrench`, `setGravity` | Control existing scene bodies and persistent loads; no runtime object creation API |
| Diagnostics and visualization | manifests, mesh and muscle paths, state counters, optional Ia estimates | Model outputs; not measured EMG or validated neural recordings |

The [C ABI contract](native_api.md) maps the complete export surface to JNI/Kotlin and gives a native example. The [Android API reference](android_api.md) describes Kotlin types and primitive-array transfer. Existing [kinematic fit](kinematic_fit.md), [inverse activation](inverse_activation.md), and [CMC](cmc_activation.md) documents cover their algorithms.

Inverse results are model-dependent references. Muscle redundancy, unmeasured contact loads, subject geometry, and simultaneous co-contraction prevent interpreting them as unique physiological labels. Static inverse outputs represent activation, while the forward input is excitation; identical vector shapes do not compensate for activation dynamics during movement. Inverse scratch routines reset applied loads; do not assume a live body wrench or object state is included. Validate load-aware behavior before using manipulation trials as inverse labels.

## Review findings and validation

The working tree was clean before this documentation work. A fresh MSVC Release build in `build/docs-review` succeeded using the local MuJoCo 3.2.6 prebuilt library. All **15 registered CTest tests** passed, `python -m pytest tests/model_packager -q` passed **38 tests**, and standalone hand/scene-enabled-arm `biomech_physcheck` runs each passed **13 checks**. Android `:biomech-runtime:testDebugUnitTest` passed **21 tests**. The C example in [native_api.md](native_api.md) was extracted, compiled as C, and run successfully on `myoHand`; all 29 C export names appear in the method inventory. Test registrations depend on generated model packages being present. These checks establish software regression behavior on this Windows machine, not human biomechanical accuracy. The pre-existing MSVC build cache referenced a removed compiler; the fresh build used installed MSVC 19.44 rather than altering that cache's compiler configuration.

The native suite covers transport, timing, recording/replay, profiles, interpolation, spindle mathematics, static optimization, kinematic-fit and CMC kernels, elbow physical checks and inverse/fit ABI cases, and hand mesh/body poses. See the sleeve validation plan for the additional hand-specific and recording-based tests. Device instrumentation was not run in this review: `adb devices` reported no connected device. Android test sources include an elbow lockstep fixture and a three-model load test; its historical `myoArm` 38-coordinate assertion needs updating for the configured scene.

Integration gaps found by source inspection:

- Use one activation producer and one state poller per handle. Kotlin's shared read lock permits simultaneous callers but does not turn the native SPSC queue, JNI scratch arrays, or state mailbox into multi-producer/multi-consumer transports.
- Native submit success means enqueued, not necessarily applied. The simulator drains to the newest queued frame and checks sequence, source-time staleness, and clamp/reject policy at consumption. Confirm application using `appliedSequence` and counters.
- Android recording currently writes submitted frames. `recordApplied` is stored but does not produce an applied-frame stream, and file writes occur on the submit path. `.bactr` is not a complete synchronized EMG/kinematics/object-state recording.
- `emitQacc` configures native output, but Kotlin's `BiomechState`/`pollInto` do not expose qacc or sensordata. Add bridge fields before relying on them on Android.
- The current clamp/reject comparisons do not establish complete NaN/Inf rejection for excitation. Validate finiteness upstream; add explicit rejection and regression tests before accepting arbitrary decoder output.
- Save/restore validates the native source-file identity and MuJoCo version. That native FNV identity differs from packager SHA-256 model/package identities and is not a complete dependency-integrity check. Persist package identity separately.
- The legacy Python ctypes `_Config` in `bindings/python/biomech/__init__.py` lacks the current `activation_interval_s` field and uses the older reserved layout. Its field offsets do not match this header; update/verify layouts before using it with current binaries. The Rust binding directory is a placeholder. The C and Kotlin/JNI surfaces are the integration reference here.

The [128-channel HDsEMG plan](hdsemg_integration.md) defines an incremental evaluation protocol and concrete future work. There is no trained sleeve decoder, electrode forward model, or demonstrated dexterous object-manipulation validation in the inspected runtime.
