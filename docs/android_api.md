# Android / Kotlin API reference

Package `com.biomech.runtime`. The supported surface is [`BiomechRuntime`]; the `NativeBridge` JNI object is internal.

## BiomechRuntime

`class BiomechRuntime : AutoCloseable` — one instance owns one native runtime handle and its simulation thread.

```kotlin
val extracted = ModelAssets.ensureExtracted(context, "myoElbow")
val rt = BiomechRuntime()
val info: ModelInfo = rt.load(extracted.packageDir.absolutePath)   // starts the sim thread
rt.submitActivationFrame(seq, System.nanoTime(), activation)       // 100 Hz
val state: BiomechState? = rt.pollState()                          // curated snapshot
rt.close()
```

| Member | Responsibility |
|--------|----------------|
| `load(modelPackage, activationIntervalSeconds=0.010, startRunning=true, emitQacc=false): ModelInfo` | Load `model/model.xml` + `manifest/model_manifest.json` from an extracted package dir. `startRunning=false` for lockstep replay. |
| `submitActivationFrame(sequence, sourceTimeNs, activation, validityMask?=null): SubmitResult` | Enqueue one dense normalized frame. Length must equal `modelInfo.channelCount`. Non-blocking. |
| `pollState(profile="online_emg_default"): BiomechState?` | Latest curated snapshot filtered to `profile`; `null` until the first snapshot. |
| `stepFrame(sequence, sourceTimeNs, activation): BiomechState` | Deterministic single-frame advance (only when loaded with `startRunning=false`). |
| `stepFrames(frames): Int` | Advance N frames holding/decaying input. |
| `reset(useKeyframe=false, keyframeIndex=0, start=true, clearCounters=true)` | Reset physics state (thread-safe). |
| `inverseActivation(qpos, qvel?=null, qacc?=null): FloatArray` | ABI 4. Solve the per-actuator activation (length `channelCount`, `[0,1]`, manifest order) that reproduces the target kinematics — inverse dynamics + static optimization. Control-plane (exclusive lock). |
| `inverseActivationForJoints(jointIndex, value, normalized): FloatArray` | ABI 4. Joint-target hold: start from rest, set the given manifest joints (absolute or normalized), zero vel/accel, solve. |
| `solveCmcTrajectory(input, options=CmcOptions()): CmcTrajectoryResult` | ABI 8. Buffered qpos history to input-aligned activation history using deceleration-preserving differentiation, sub-movement decomposition, and scratch forward replay. Best-effort output is retained on `INFEASIBLE`. |
| `saveState(): ByteArray` / `restoreState(blob)` | Versioned save/restore (hash + MuJoCo-version checked natively). |
| `startRecording(path, recordApplied=true)` / `stopRecording()` | Record submitted frames to a `.bactr` file. |
| `close()` | Stop the sim thread, free MuJoCo, invalidate the handle. Idempotent. |
| `modelInfo: ModelInfo` | Populated by `load`, including the channel fingerprint and load-time muscle visualization paths. |
| `muscleVizGeometry(): List<MuscleVizGeometry>` | Body-local anatomical paths keyed by activation channel; resolved once at load. |
| companion `nativeAbiVersion()`, `nativeBuildString()` | Diagnostics. |

### Threading & lifecycle

- `submitActivationFrame` / `pollState` are safe from different threads concurrently
  (native transport is lock-free, freshest-wins); they take a shared read lock only
  to be safe against `close`.
- `load` / `reset` / `save`/`restore` / `stepFrame` / `solveCmcTrajectory` / recording / `close` take an
  exclusive lock — do not call them from the poll/submit hot path.
- After `close`, mutating/poll calls throw `BiomechException(CLOSED)`; `submit`
  returns `SubmitResult.INVALID`. Never crashes.
- The class owns no Android component. Drive submit from the decoded-activation
  callback and poll from a UI/poll loop; stop or `close` when leaving the foreground.

## ModelInfo

```
modelId, packageHash, mujocoVersion
nq, nv, nu, na, nsite, ntendon, nbody
modelTimestepS, activationIntervalS, substepsPerFrame
nspindle, fusimotorMode                             // afferent block (ABI minor 3)
channels: List<ActivationChannel>   // index, name, minimum, maximum, isMuscle, hasActivation
joints: List<JointInfo>             // index, name, type, qposAdr, dofAdr, limited, range[2] (ABI minor 4)
bodies: List<BodyInfo>              // index, name, parent (ABI minor 6); aligned to bodyPose
channelCount, channelNames, channelRanges
outputProfiles: List<String>
channelIndex(name): Int
jointIndex(name): Int               // MuJoCo joint id for a manifest joint name, or -1
bodyIndex(name): Int                // MuJoCo body id for a manifest body name, or -1
channelFingerprint: String          // dense actuator index/name identity
muscleVizGeometry: List<MuscleVizGeometry> // omitted channels have no entry
muscleVizOmittedChannels: List<Int>        // explicit manifest omissions
```

`channels` order **is** the activation vector order: `activation[i]` drives `channels[i]`. Verified models: `myoElbow` 1/1/6/6, `myoHand` 23/23/39/39, `myoArm` 38/38/63/63, all at 2 ms timestep / 10 ms interval / 5 substeps.

`joints` (ABI minor 4) is the manifest joint list, used to build inverse-activation targets by name: `modelInfo.jointIndex("index_mcp_flex")` → the id to pass in `inverseActivationForJoints(jointIndex, value, normalized)`. Only single-DOF hinge/ slide joints (`JointInfo.isSingleDof`) are valid inverse-activation targets.

## BiomechState

Immutable snapshot; arrays are freshly allocated per poll (safe for Compose/Flows).

```
flags (+ isValid/isMissingInput/isDecaying/isNumericalWarn/isDiverged)
appliedSequence, inputSourceTimeNs, appliedWallNs, simTimeNs, simTimeS,
producedWallNs, inputAgeNs, frameIndex,
droppedInputCount, outputOverrunCount, deadlineMissCount, numericalWarningCount,
writtenSiteCount,
qpos, qvel, ctrl, act, actuatorForce, qfrcActuator, tenLength, tenVelocity,
sitePose (7/site), siteVel (6/site), contactForce (3/site)
afferentIa (1/spindle muscle, ABI minor 3)
bodyPose (7/body, world; ABI minor 6) — aligned to modelInfo.bodies
hasNonFiniteState(): Boolean
```

Site arrays are already profile-filtered. Units/frames follow [docs/state_fields.md](state_fields.md). `bodyPose` (px,py,pz, qw,qx,qy,qz per body, world frame) composes with `BiomechRuntime.meshGeometry()` — one `MeshGeom` (bodyIndex, localPos, localQuatWxyz, vertices, indices) per render mesh geom, resolved once at load — to draw per-bone meshes skinned to the live pose (ABI minor 6).

`muscleVizGeometry()` is the corresponding load-time overlay contract (ABI minor
9). Each path is keyed by `channelIndex`, contains at least proximal and distal
points, and stores every point in its owning body's local frame. Compose each
point with the matching seven-value `bodyPose` entry; do not infer coordinates
from actuator names. The manifest records source sites/wrapping geoms, a stable
channel fingerprint, and explicit omitted channel indices when the compiled model
does not expose two stable Cartesian path points. The displayed drive is
`BiomechState.ctrl` (`normalized_excitation`); `actuatorForce` remains a separate
diagnostic. A renderer may smooth the drive and emit a bounded onset cue, but the
cue is not a measured activation-propagation velocity and does not change model
biomechanics.

## State-transfer contract (JNI)

`pollInto` fills a caller-owned `LongArray` header plus dense primitive arrays sized from the manifest. Byte order is the device's native order (arm64-v8a little-endian). `simTimeS` rides the header as `Double.doubleToRawLongBits`. Header slots (must match `HeaderSlot` in `biomech_jni.cpp`):

```
0 flags            5 producedWallNs      10 deadlineMissCount
1 appliedSequence  6 inputAgeNs          11 numericalWarningCount
2 inputSourceTimeNs 7 frameIndex          12 status (echo)
3 appliedWallNs    8 droppedInputCount   13 writtenSiteCount
4 simTimeNs        9 outputOverrunCount   14 simTimeS bits
                                          15 afferentCount (ABI minor 3)
                                          16 bodyPoseCount (ABI minor 6)
```

`pollInto` also fills an `afferentIa` `DoubleArray` (one Ia rate per spindle muscle, `NaN` if the fusimotor mode is off; slot 15 is how many were written) and a `bodyPose` `DoubleArray` (7 doubles per body, world frame; slot 16 is how many were written). Extrinsic-force / afferent control uses `setMocapPose` / `setBodyWrench` / `setGravity` / `submitFusimotor` on `BiomechRuntime` (ABI minor 3). Render mesh geometry uses `meshGeometry()` (ABI minor 6), resolved once and cached.

## Errors

`BiomechException(status, message)` — thrown for non-flow failures (model load, ABI mismatch, serialize, use-after-close, asset hash/incompleteness). `status` is the C ABI `BioStatus` (negative) or a `BiomechException.Codes` wrapper code. Recoverable per-frame conditions are return values (`SubmitResult`, nullable `pollState`), never exceptions.

`inverseActivation` / `inverseActivationForJoints` throw `BiomechException` with `Codes.INFEASIBLE` (−12, ABI minor 4) when the kinematic target cannot be produced within tolerance (the muscles saturate) — treat that posture/level as unrealizable, not as a supervised target — and `Codes.INVALID_ARGUMENT` on a dimension/joint-type mismatch.

## Replay

```kotlin
ReplayReader.open(path).use { r ->
    r.verifyAgainst(model)          // -> list of identity mismatches (empty = ok)
    for (i in 0 until r.frameCount) {
        val f = r.frame(i)
        rt.stepFrame(f.sequence, f.sourceTimeNs, f.excitation)   // lockstep
    }
}
```

`ReplayReader` exposes `modelId`, `channelCount`, `frameCount`, `footerPresent`, `activationIntervalS`, `isTruncated`, `isCrcMismatch`.

## External kinematic fit (ABI minor 7)

Register the model to external kinematic evidence (camera hand/arm landmarks, mocap, …) without any tracker-specific type. `fitObservations` returns an owned, inspectable `FitCandidate`; `applyFitCandidate` stages it for the next 100 Hz frame.

```kotlin
val obs = landmarks.map {
    KinematicObservation(ObservationTarget.BODY, it.bodyId,
                         floatArrayOf(it.x, it.y, it.z), it.confidence)
}
rt.fitObservations(ObservationSpace.WORLD_3D, captureNs, obs).use { cand ->
    if (cand.diagnostics.residualRmsAfter < cand.diagnostics.residualRmsBefore)
        rt.applyFitCandidate(cand, JointLimitPolicy.CLAMP)   // visible next frame
}
```

- The fit runs on a native scratch and does **not** mutate the live sim; the applied
  candidate becomes visible only at the next `stepFrame` (paused) or real-time frame.
- Resolve `targetId` against `modelInfo.bodies` (`BODY`) or the manifest `sites`
  list (`SITE`). `IMAGE_2D` requires `CameraMetadata` (pinhole, world→camera
  extrinsics); `WORLD_3D` is the world frame of `bodyPose`/site poses. See
  [kinematic_fit.md](kinematic_fit.md) for coordinate frames, ownership, generation
  binding, stale-candidate rejection, thread-safety, the apply boundary, and the
  joint-limit policy.
- `applyFitCandidate` throws `Codes.STALE_FRAME` (foreign/stale/already-applied),
  `Codes.INFEASIBLE` (`REJECT` and the fit hit a joint limit), or
  `Codes.INVALID_ARGUMENT`. `FitCandidate` is `AutoCloseable`.

## Scratch pose evaluation (ABI minor 10)

`BiomechRuntime.evaluatePose(qpos, profile)` evaluates an arbitrary generalized
position on dedicated native scratch data and returns an owned
`CameraReferencePose` containing copied `qpos`, `bodyPose`, and profile-filtered
`sitePose` arrays. Each pose entry is position plus a WXYZ quaternion in the
MuJoCo world frame. The call is serialized with other control-plane operations,
copies the current live mocap scene placement, and never stages a fit candidate,
changes the live qpos, or touches activation/state rings. The returned arrays
remain valid independently of later evaluations and poll calls.

## CMC activation trajectory (ABI minor 8)

`CmcTrajectoryInput` contains flattened qpos rows, nanosecond timestamps, optional qvel/qacc rows, and optional `SubMovement` partitions. `CmcOptions` selects `SegmentationMode.NONE`, `CALLER`, or `RUNTIME`, local-polynomial differentiation, tracking gains, static-optimization weights/DOFs, an optional simultaneous co-contraction prior, and scratch activation substeps.

The operation is acausal and analysis-only. `CmcDiagnostics.analysisLookaheadFrames` and `analysisLatencyNs` describe the buffering delay; `CmcTrajectoryResult.frameTimeNs` exactly matches the input timeline so synchronized sEMG features can be delay-matched by timestamp. Sequential AG1-ANT-AG2 braking is recoverable from deceleration; simultaneous zero-net-torque stiffness is not observable and any requested prior is a reference, not physiological truth. `INFEASIBLE` remains a valid best-effort result rather than an exception. See [cmc_activation.md](cmc_activation.md) for the equations, ownership, lifecycle, and thread-safety contract.

## Model assets

`ModelAssets.ensureExtracted(context, modelId, verifyAllHashes=false): Extracted` extracts `assets/models/<modelId>/…` into `filesDir`, verifies every file's SHA-256 against `dependency_manifest.json`, and returns `packageDir`, `modelXml`, `packageManifestJson`, `packageHash`. Throws `ASSET_HASH_MISMATCH` / `ASSET_INCOMPLETE` on a corrupt or partial package.
