# Android / Kotlin API reference

Package `com.biomech.runtime`. The supported surface is [`BiomechRuntime`]; the
`NativeBridge` JNI object is internal.

## BiomechRuntime

`class BiomechRuntime : AutoCloseable` — one instance owns one native runtime handle
and its simulation thread.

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
| `saveState(): ByteArray` / `restoreState(blob)` | Versioned save/restore (hash + MuJoCo-version checked natively). |
| `startRecording(path, recordApplied=true)` / `stopRecording()` | Record submitted frames to a `.bactr` file. |
| `close()` | Stop the sim thread, free MuJoCo, invalidate the handle. Idempotent. |
| `modelInfo: ModelInfo` | Populated by `load`. |
| companion `nativeAbiVersion()`, `nativeBuildString()` | Diagnostics. |

### Threading & lifecycle

- `submitActivationFrame` / `pollState` are safe from different threads concurrently
  (native transport is lock-free, freshest-wins); they take a shared read lock only
  to be safe against `close`.
- `load` / `reset` / `save`/`restore` / `stepFrame` / recording / `close` take an
  exclusive lock — do not call them from the poll/submit hot path.
- After `close`, mutating/poll calls throw `BiomechException(CLOSED)`; `submit`
  returns `SubmitResult.INVALID`. Never crashes.
- The class owns no Android component. Drive submit from the decoded-activation
  callback and poll from a UI/poll loop; stop or `close` when leaving the foreground.

## ModelInfo

```
modelId, packageHash, mujocoVersion
nq, nv, nu, na, nsite, ntendon
modelTimestepS, activationIntervalS, substepsPerFrame
channels: List<ActivationChannel>   // index, name, minimum, maximum, isMuscle, hasActivation
channelCount, channelNames, channelRanges
outputProfiles: List<String>
channelIndex(name): Int
```

`channels` order **is** the activation vector order: `activation[i]` drives
`channels[i]`. Verified models: `myoElbow` 1/1/6/6, `myoHand` 23/23/39/39, `myoArm`
38/38/63/63, all at 2 ms timestep / 10 ms interval / 5 substeps.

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
hasNonFiniteState(): Boolean
```

Site arrays are already profile-filtered. Units/frames follow
[docs/state_fields.md](state_fields.md).

## State-transfer contract (JNI)

`pollInto` fills a caller-owned `LongArray` header plus dense primitive arrays sized
from the manifest. Byte order is the device's native order (arm64-v8a
little-endian). `simTimeS` rides the header as `Double.doubleToRawLongBits`. Header
slots (must match `HeaderSlot` in `biomech_jni.cpp`):

```
0 flags            5 producedWallNs      10 deadlineMissCount
1 appliedSequence  6 inputAgeNs          11 numericalWarningCount
2 inputSourceTimeNs 7 frameIndex          12 status (echo)
3 appliedWallNs    8 droppedInputCount   13 writtenSiteCount
4 simTimeNs        9 outputOverrunCount   14 simTimeS bits
                                          15 afferentCount (ABI minor 3)
```

`pollInto` also fills an `afferentIa` `DoubleArray` (one Ia rate per spindle
muscle, `NaN` if the fusimotor mode is off); slot 15 is how many were written.
Extrinsic-force / afferent control uses `setMocapPose` / `setBodyWrench` /
`setGravity` / `submitFusimotor` on `BiomechRuntime` (ABI minor 3).

## Errors

`BiomechException(status, message)` — thrown for non-flow failures (model load, ABI
mismatch, serialize, use-after-close, asset hash/incompleteness). `status` is the C
ABI `BioStatus` (negative) or a `BiomechException.Codes` wrapper code. Recoverable
per-frame conditions are return values (`SubmitResult`, nullable `pollState`), never
exceptions.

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

`ReplayReader` exposes `modelId`, `channelCount`, `frameCount`, `footerPresent`,
`activationIntervalS`, `isTruncated`, `isCrcMismatch`.

## Model assets

`ModelAssets.ensureExtracted(context, modelId, verifyAllHashes=false): Extracted`
extracts `assets/models/<modelId>/…` into `filesDir`, verifies every file's SHA-256
against `dependency_manifest.json`, and returns `packageDir`, `modelXml`,
`packageManifestJson`, `packageHash`. Throws `ASSET_HASH_MISMATCH` /
`ASSET_INCOMPLETE` on a corrupt or partial package.
