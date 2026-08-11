# CMC activation trajectory (ABI minor 8)

`bio_solve_cmc_trajectory` is a buffered, kinematics-only analysis that converts a short history of registered generalized positions into the model-ordered muscle activation history needed to track it. The same surface is available on Android as `BiomechRuntime.solveCmcTrajectory` in `local.biomech:biomech-runtime:0.8.0`.

The operation is additive and analysis-only. It runs under the control-plane mutex on `cmc_d_`, a dedicated scratch `mjData` that is distinct from live `d_`, inverse `inv_d_`, and fit `fit_d_`. It never submits activation, stages qpos, changes the live clock, or touches the lock-free transport. Manifest schema 4 advertises the capability as `cmc_activation_trajectory`.

## Why the solve is trajectory-based

A minimum-effort solve at one posture cannot recover a movement's sequential co-contraction. A fast flex-and-stop contains an agonist acceleration burst, an antagonist braking burst implied by deceleration, and often a smaller agonist settling burst. CMC retains this AG1-ANT-AG2 sequence by differentiating the trajectory without erasing its deceleration, splitting the history into sub-movements, and replaying each sub-movement through forward dynamics.

Only sequential triphasic co-contraction is observable this way. Simultaneous flexor/extensor activation that increases stiffness while producing zero net torque leaves no unique kinematic signature. The optional `co_contraction_prior` mixes in a caller-selected baseline for applications that need a stiffness reference, but that baseline is not inferred physiology and must not be described as ground truth.

## Reference construction and tracking law

The input is 3 to 4096 rows of qpos plus strictly increasing nanosecond timestamps with adjacent frames no more than one second apart, which gives the control-plane operation an explicit work bound. Optional caller qvel/qacc rows bypass the corresponding estimates. When velocity is omitted, the runtime expresses qpos relative to the first frame in MuJoCo's `nv`-dimensional tangent space, so quaternion and free-joint models remain valid when `nq != nv`. A local polynomial is fitted around each non-uniform timestamp to estimate velocity and acceleration.

The default five-frame cubic window is deliberately short. A larger window suppresses measurement noise but also attenuates acceleration extrema, especially the negative acceleration that carries the antagonist braking signal. `smoothing_window` and `polynomial_order` expose that tradeoff; callers should tune them against recorded trajectory noise rather than maximize smoothness.

At frame `k`, the desired acceleration is

```text
qacc* = qacc_ref + kv * (qvel_ref - qvel_scratch)
                   + kp * difference(qpos_scratch, qpos_ref)
```

The runtime places `cmc_d_` at the scratch state, runs `mj_inverse` with `qacc*`, and passes the required generalized force to the shared `solve_static_opt_on_scratch` redundancy resolver. The resulting activation is applied to `cmc_d_`, which advances exactly one input interval using `activation_substeps`. The next solve therefore includes activation dynamics and accumulated tracking error. Every activation is clamped to `[0,1]` in manifest actuator order.

`NONE` treats the whole history as one movement. `CALLER` accepts a complete, non-overlapping array of inclusive `[start_frame,end_frame]` partitions. `RUNTIME`, the default when C options are omitted and the Kotlin default, splits at low-speed valleys between minimum-jerk-like speed lobes. Each segment begins from its own reference state and zero activation history, preventing error or activation state from one movement from smearing into the next.

## C ABI

All variable-size structs set `struct_size`; input arrays are borrowed only for the duration of the call.

```c
BioCmcTrajectoryInput in = {0};
in.struct_size = sizeof(in);
in.nframes = nframes;
in.nq = nq;
in.nv = nv;
in.qpos_frames = qpos;          /* nframes*nq, row-major */
in.timestamps_ns = time_ns;     /* nframes, strictly increasing */

BioCmcOptions opt = {0};
opt.struct_size = sizeof(opt);
opt.smoothing_window = 5;
opt.polynomial_order = 3;
opt.segmentation_mode = BIO_CMC_SEGMENT_RUNTIME;
opt.kp = 100.0;
opt.kv = 20.0;
opt.activation_substeps = 8;
opt.min_segment_frames = 3;
opt.speed_minima_threshold = 0.12;

BioCmcDiagnostics diag = {0};
diag.struct_size = sizeof(diag);
int status = bio_solve_cmc_trajectory(
    handle, &in, &opt,
    activation, nframes * nu,
    per_frame_residual, nframes,
    aligned_time_ns, &diag);
```

`activation_weights` and `constrained_dofs` reuse the torque-target static-optimization semantics described in [inverse_activation.md](inverse_activation.md). Their explicit lengths must equal `nu` and `nv`. Output residual and timestamp arrays are optional. The activation buffer is required and must hold at least `nframes*nu` doubles.

The function returns `BIO_OK`, `BIO_ERR_INFEASIBLE`, or `BIO_ERR_INVALID_ARGUMENT`. `BIO_ERR_INFEASIBLE` is a best-effort result: every activation, timestamp, residual, and diagnostic entry is still written. Diagnostics include trajectory RMS tracking error, infeasible frames, frame-actuator saturations, sub-movement count, generation, input endpoints, and maximum segment lookahead in frames and nanoseconds.

## Windowing and synchronized sEMG

This is an acausal operation. Local-polynomial estimates use lookahead and a sub-movement boundary cannot be finalized until its end is visible. `analysis_lookahead_frames` and `analysis_latency_ns` report the maximum segment delay. Output timestamps are copied exactly from the inputs, so a caller should buffer the synchronized sEMG feature stream by the reported latency and join features to activation labels by timestamp. The timestamps label the original movement frames, not the later wall-clock time when analysis completed.

The solve is bound to the runtime generation reported in diagnostics. Reset and restore increment that generation and serialize with a solve, so a call observes either the state before or after the control-plane operation, never an interleaving. The result is an owned caller buffer rather than a staged candidate, so reset does not invalidate already copied output. Destroy waits for the Kotlin exclusive lock/native call boundary; calling a C handle after `bio_destroy` is invalid as for every ABI entry point.

On one handle, CMC, reset/restore, inverse solves, kinematic fit, save/restore, and stepping serialize on the control-plane mutex. Lock-free submit and poll may be called concurrently, though the simulation thread waits at the mutex boundary while the bounded analysis runs. Do not call CMC from the 100 Hz submit/poll hot path.

## Kotlin

```kotlin
val input = CmcTrajectoryInput(
    qposFrames = registeredQpos,
    timestampsNs = captureTimesNs,
)
val result = runtime.solveCmcTrajectory(
    input,
    CmcOptions(segmentationMode = SegmentationMode.RUNTIME),
)

// Preserve input time alignment when joining to buffered feature frames.
for (frame in result.frameTimeNs.indices) {
    val activationOffset = frame * runtime.modelInfo.channelCount
    // result.activation[activationOffset + actuator]
}
```

Kotlin validates dimensions, finiteness, monotonic time, options, and caller partitions before JNI. JNI copies primitive arrays and does not retain pinned storage. `CmcTrajectoryResult.status` may be `BiomechException.Codes.INFEASIBLE`; in that case `activation`, `frameTimeNs`, `trackingResidual`, and `diagnostics` are still valid. Other native errors throw `BiomechException`.

## Verification

`test_cmc_trajectory` covers deceleration-preserving differentiation on non-uniform timestamps, two-lobe speed-minimum segmentation, the tracking law, and short-input rejection without MuJoCo. `test_cmc_trajectory_abi` forward-simulates a known myoElbow flexor-extensor-flexor drive, recovers a stronger extensor burst during measured deceleration than acceleration, replays the recovered activation, checks caller segmentation and timeline latency, proves the live qpos is unchanged, verifies generation changes after reset, and rejects malformed/non-finite/short buffers. `CmcTrajectoryTest` pins Kotlin enum values and device-free validation/lifecycle behavior.

The static free-space case retains the minimum-effort limitation: absent a caller prior, the result contains no invented simultaneous stiffness co-contraction. Treat it as a sequential-co-contraction reference for supervised EMG mapping, not a complete physiological activation measurement.
