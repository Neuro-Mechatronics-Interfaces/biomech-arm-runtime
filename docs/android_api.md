# Android / Kotlin API reference

Package `com.biomech.runtime`. The supported surface is [`BiomechRuntime`]; the `NativeBridge` JNI object is internal.

Current native ABI: **0.10.0**. See the [C/JNI method map](native_api.md) for the complete export inventory and ownership rules, the [primary model guide](primary_model.md) for `myoHand` versus `myoArm`, and the [HDsEMG plan](hdsemg_integration.md) for acquisition/decoder validation. The AAR carries no model assets or EMG decoder.

## BiomechRuntime

`class BiomechRuntime : AutoCloseable` — one instance owns one native runtime handle and its simulation thread.

```kotlin
val extracted = ModelAssets.ensureExtracted(context, "myoHand")
BiomechRuntime().use { rt ->
    val info = rt.load(extracted.packageDir.absolutePath, startRunning = false)
    // Synthetic zero-excitation smoke test; replace with a calibrated decoder.
    val excitation = FloatArray(info.channelCount)
    check(rt.submitActivationFrame(1L, 1_000_000_000L, excitation) == SubmitResult.ACCEPTED)
    check(rt.stepFrames(1) == 0)
    val state = requireNotNull(rt.pollState())
    check(state.appliedSequence == 1L)
    val reference = rt.evaluatePose(state.qpos) // copied scratch poses; live state unchanged
}
```

| Member | Responsibility |
|--------|----------------|
| `load(modelPackage, activationIntervalSeconds=0.010, startRunning=true, emitQacc=false, fusimotorMode=FUSIMOTOR_OFF): ModelInfo` | Load packaged XML and package metadata. `startRunning=false` for lockstep replay. `emitQacc` affects native snapshots; qacc is not currently transferred to Kotlin. |
| `submitActivationFrame(sequence, sourceTimeNs, activation, validityMask?=null): SubmitResult` | Enqueue one dense normalized frame. Length must equal `modelInfo.channelCount`. Non-blocking. |
| `pollState(profile="online_emg_default"): BiomechState?` | Latest curated snapshot filtered to `profile`; `null` until the first snapshot. |
| `stepFrame(sequence, sourceTimeNs, activation): BiomechState` | Deterministic single-frame advance (only when loaded with `startRunning=false`). |
| `stepFrames(frames): Int` | Advance N frames holding/decaying input. |
| `reset(useKeyframe=false, keyframeIndex=0, start=true, clearCounters=true)` | Reset physics state (thread-safe). |
| `inverseActivation(qpos, qvel?=null, qacc?=null): FloatArray` | ABI 4. Solve a regularized per-actuator activation reference (length `channelCount`, `[0,1]`, manifest order) for target kinematics. Control-plane (exclusive lock). |
| `inverseActivationForJoints(jointIndex, value, normalized): FloatArray` | ABI 4. Joint-target hold: start from rest, set the given manifest joints (absolute or normalized), zero vel/accel, solve. |
| `solveActivationForGeneralizedForce(qpos, qfrc, activationWeights?=null, constrainedDofs?=null): FloatArray` | ABI 5. Isometric force allocation. qfrc has length `nv`; optional positive actuator weights have length `nu`, Boolean DOF mask length `nv`. Live scene loads are not copied to inverse scratch. |
| `biasForce(qpos): DoubleArray` | ABI 5. Static inverse generalized force, length `nv`. Validate passive/hold-force conventions against the intended load cases. |
| `setMocapPose(mocapIndex, pos, quatWxyz)` / `setBodyWrench(bodyIndex, force, torque)` / `setGravity(gravity)` | ABI 3. Stage existing scene placement, persistent world wrench, or gravity for the next step. Resolve scene/body IDs from manifests. |
| `submitFusimotor(gamma): Int` | ABI 3. Optional per-spindle gamma, length `nspindle`; raw status returned. |
| `fitObservations(...)` / `applyFitCandidate(candidate, policy)` | ABI 7. Inspect an owned scratch-fit candidate; optionally stage it for a frame boundary. Close the candidate. |
| `evaluatePose(qpos, profile="online_emg_default"): CameraReferencePose` | ABI 10. Evaluate copied body/site poses from arbitrary qpos without changing live state. |
| `solveCmcTrajectory(input, options=CmcOptions()): CmcTrajectoryResult` | ABI 8. Buffered qpos history to input-aligned activation history using deceleration-preserving differentiation, sub-movement decomposition, and scratch forward replay. Best-effort output is retained on `INFEASIBLE`. |
| `saveState(): ByteArray` / `restoreState(blob)` | Versioned save/restore (hash + MuJoCo-version checked natively). |
| `startRecording(path, recordApplied=true)` / `stopRecording()` | Record submitted frames to a `.bactr` file. |
| `close()` | Stop the sim thread, free MuJoCo, invalidate the handle. Idempotent. |
| `modelInfo: ModelInfo` | Populated by `load`, including the channel fingerprint and load-time muscle visualization paths. |
| `muscleVizGeometry(): List<MuscleVizGeometry>` | Body-local anatomical paths keyed by activation channel; resolved once at load. |
| `meshGeometry(): List<MeshGeom>` | ABI 6. Cached mesh geometry with body-local transforms. |
| companion `nativeAbiVersion()`, `nativeBuildString()` | Diagnostics. |

### Threading & lifecycle

- Use one `submitActivationFrame` producer and one `pollState` consumer concurrently. Native transport is SPSC/latest-value; Kotlin's shared read lock protects lifecycle access but does not serialize multiple submitters or pollers. Fan out copied state downstream. Validate finite decoder values upstream.
- `load` / `reset` / `save`/`restore` / `stepFrame` / `solveCmcTrajectory` / recording / `close` take an
  exclusive lock — do not call them from the poll/submit hot path.
- After `close`, submit returns `SubmitResult.INVALID`, poll and most control calls throw `BiomechException(CLOSED)`, and load's lifecycle `check` throws `IllegalStateException`. Kotlin argument checks can throw `IllegalArgumentException`. Do not use a freed native C handle.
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

`channels` order **is** the excitation vector order: `activation[i]` drives `channels[i]`. Neutral model nq/nv/nu/na counts are `myoElbow` 1/1/6/6, `myoHand` 23/23/39/39, and upstream `myoArm` 38/38/63/63. The configured arm package adds a free-joint ball and currently reports **45/44/63/63**. Read runtime counts rather than hard-code them. All inspected packages use 2 ms physics / 10 ms interval / 5 substeps.

`joints` (ABI minor 4) is the manifest joint list, used to build inverse-activation targets by name: `modelInfo.jointIndex("mcp2_flexion")` → the id to pass in `inverseActivationForJoints(jointIndex, value, normalized)`. Only single-DOF hinge/slide joints (`JointInfo.isSingleDof`) are valid scalar inverse targets. Joint IDs and qpos/DOF addresses are different concepts.

## BiomechState

Owned snapshot; arrays are freshly allocated per poll. Kotlin arrays remain mutable, so treat them as read-only when publishing through Compose/Flows. Poll may repeat the latest `frameIndex`, including the initial snapshot published at creation; success does not imply a new applied input.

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

Site arrays are already profile-filtered; generalized arrays and body poses remain full-size. Resolve site order from the actual package profile, not the full manifest site order. Unknown/missing profiles currently fall back to all sites. The hand default resolves to five fingertips; its requested arm wrist-marker sites are absent. Units/frames follow [state_fields.md](state_fields.md). `bodyPose` (px,py,pz, qw,qx,qy,qz per body, world frame) composes with `BiomechRuntime.meshGeometry()` — one `MeshGeom` (bodyIndex, localPos, localQuatWxyz, vertices, indices) per render mesh geom — to draw per-bone meshes skinned to the live pose (ABI minor 6). Native qacc and sensordata are not exposed by this Kotlin snapshot.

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

`pollInto` fills a caller-owned `LongArray` header (at least **17 slots**) plus dense primitive arrays sized from runtime counts. JNI copies typed arrays with `Set<Type>ArrayRegion`; this is not a packed-byte wire protocol. Controls are `FloatArray`; state numeric arrays are `DoubleArray`. `simTimeS` rides the header as `Double.doubleToRawLongBits`. Header slots (must match `HeaderSlot` in `biomech_jni.cpp`):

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

`BiomechException(status, message)` is used for native failures and asset errors; `status` is a negative C `BioStatus` or wrapper code. Kotlin preconditions also use standard argument/state exceptions. Submission uses `SubmitResult` for flow outcomes, and poll returns null for `NO_STATE`; poll throws for other native errors. Check numerical flags separately. `ACCEPTED` means enqueued; confirm application using `appliedSequence` and counters. `stepFrame` currently ignores its internal submission return code, so use explicit submit plus `stepFrames(1)` when that distinction matters.

Static inverse and force-allocation wrappers throw on `Codes.INFEASIBLE` (−12) and discard the native best-effort vector. This means the configured model/optimization missed its force residual tolerance, not that a human posture is impossible. Treat such references as failed labels until assumptions and loads are checked. CMC retains best-effort results and status instead. Shape validation can throw `IllegalArgumentException`; native joint/type validation returns `INVALID_ARGUMENT`.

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

Current Android recording writes submitted frames on the submit path. `recordApplied` is stored but does not add applied-frame records. Log polled state/provenance and raw EMG/kinematics separately for experiments; measure disk-I/O latency before recording from a real-time decode callback.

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

`ModelAssets.ensureExtracted(context, modelId, verifyAllHashes=false): Extracted` extracts `assets/models/<modelId>/…` into `filesDir` and returns `packageDir`, `modelXml`, `packageManifestJson`, `packageHash`. After a new extraction it verifies listed dependency hashes when a dependency manifest exists. A cache hit checks the marker and XML presence; use `verifyAllHashes=true` to recheck dependencies on that path. Missing dependency manifests currently skip per-file verification. The extraction marker/returned `packageHash` prefers the package manifest's `model_hash`, then nested `package.package_hash`; persist full dependency/package identity separately. Failed listed-file checks throw `ASSET_HASH_MISMATCH` / `ASSET_INCOMPLETE`.
