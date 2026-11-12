# Integrating the biomech-runtime AAR into MyoHID

For the current implementation review, use [primary_model.md](primary_model.md), [native_api.md](native_api.md), and the [128-channel HDsEMG validation plan](hdsemg_integration.md). The hand-target assets in this checkout identify `myoHand` (39 actuator channels); JNI itself is model-independent. The full MyoHID application is external, so the historical observations below do not establish a working sleeve decoder or current app integration.

This is a forward-looking contract. **No file under
`C:\MyRepos\Python\Mudra\android\MyoHID` is modified by this task** — the directory
was inspected read-only to make this integration concrete. It describes how MyoHID
*could later* consume the AAR without changing the native C ABI and without moving
any EMG/BLE/USB processing into this repository.

The architectural boundary is fixed:

```
existing MyoHID stream/EMG pipeline (BLE/USB, sedna Ceres decoders, gestures)
               │
        normalized activation vector  (already decoded — this library never sees raw EMG)
               │
        BiomechRuntime AAR  (this repo)
               │
        biomechanical state  →  MyoHID UI / logging / downstream
```

## Read-only MyoHID findings

Observed in the reference project (for alignment only):

| Aspect | MyoHID | Consequence for the AAR |
|--------|--------|-------------------------|
| Gradle wrapper | 8.13 | AAR build pinned to 8.13 |
| AGP | 8.13.2 | matched |
| Kotlin | 2.1.20 | matched |
| compileSdk / targetSdk / minSdk | 35 / 35 / 29 | matched (AAR minSdk 29 ≤ MyoHID) |
| Java / jvmTarget | 11 | matched |
| UI | Jetpack Compose + Material3, navigation-compose | sample uses Compose too |
| Async | kotlinx-coroutines 1.9, `Flow`/`StateFlow`, `Dispatchers` | recommended integration shape |
| DI/state | `MyoHidApplication : Application` hosts cross-ViewModel shared state via `SharedFlow`/`StateFlow` | natural place to own a `BiomechRuntime` or expose a state `Flow` |
| Background | `MyoHidForegroundService` (`FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE`) keepalive | reuse if biomech must run while backgrounded; otherwise default policy stops the sim |
| Native code today | none (no NDK, no `externalNativeBuild`; `sedna` is pure Java/Kotlin) | consuming the AAR adds `arm64-v8a` `.so`s but needs **no** NDK in MyoHID |
| Modules | `:app`, `:sedna` (device link), `:shared:mudra-core` | add the AAR as a new dependency of `:app` |
| Version catalog | `gradle/libs.versions.toml` | add one catalog entry |
| EMG/gesture decode | `sedna` (`CeresEmgEncoding`, `CeresBatchDecoder`, gesture decoders) + `app/ble` | this is the upstream of the activation vector; **not** touched |

MyoHID already emits decoded, normalized signals (e.g. gesture events as a
`SharedFlow<String>` off `MyoHidApplication`). The biomech integration consumes a
**normalized per-muscle activation vector** produced by that same pipeline (or a
synergy mapper in front of it); it never parses device packets.

## 1. Gradle dependency form

Local file (simplest):

```kotlin
// app/build.gradle.kts
dependencies {
    implementation(files("libs/biomech-runtime-release.aar"))
}
```

or via local Maven (`./gradlew :biomech-runtime:publishToMavenLocal`):

```kotlin
// settings: ensure mavenLocal() is a repository, then
implementation("local.biomech:biomech-runtime:0.1.0")
```

The AAR's `consumer-rules.pro` is applied automatically and preserves the JNI entry
points and public API under R8.

## 2. Required ABI filters

The AAR ships `arm64-v8a` only. MyoHID needs no NDK, but should constrain its APK:

```kotlin
android { defaultConfig { ndk { abiFilters += "arm64-v8a" } } }
```

## 3. Required asset packaging

MyoHID (or a shared module) supplies the packaged model tree under
`assets/models/<modelId>/…` (the `model/`, `includes/`, `meshes/`, `textures/`,
`manifest/`, `metadata/` layout, **excluding** the `.mjb`). The AAR does not bundle
models, keeping it small and reusable. `ModelAssets.ensureExtracted(context, id)`
handles copy + SHA-256 verification into `filesDir`.

## 4. Runtime initialization

Own one `BiomechRuntime` for the session (e.g. in `MyoHidApplication` or a
dedicated `BiomechController`):

```kotlin
private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
private var rt: BiomechRuntime? = null

fun start(modelId: String) = scope.launch {
    val pkg = ModelAssets.ensureExtracted(app, modelId)
    rt = BiomechRuntime().also { it.load(pkg.packageDir.absolutePath) }  // sim thread starts
}
```

## 5. Activation frame submission

From the existing decoded-activation callback (whatever produces normalized
per-muscle excitation), on any thread:

```kotlin
fun onActivation(seq: Long, sourceTimeNs: Long, activation: FloatArray) {
    rt?.submitActivationFrame(seq, sourceTimeNs, activation)   // non-blocking
}
```

`activation.size` must equal `modelInfo.channelCount` (39 for `myoHand`, 63 for `myoArm`). Electrode channels require a calibrated upstream mapping into these actuator channels.

## 6. Expected normalized channel ordering

`activation[i]` drives `modelInfo.channels[i]` (a MuJoCo actuator). Resolve the
mapping **once** at init from `modelInfo.channelNames` / `channelIndex(name)` — never
by name per frame. Values are normalized excitation, normally `[0,1]`; out-of-range
values are clamped per the runtime's clamp policy.

## 7. Timestamp semantics

`sourceTimeNs` is the upstream capture time on a monotonic clock
(`System.nanoTime()` is appropriate). The runtime records when each frame is applied
and reports `inputAgeNs = producedWallNs − inputSourceTimeNs` in every snapshot.
`sequence` must strictly increase per stream; equal/lower or stale frames are checked and dropped at simulation consumption. `ACCEPTED` means enqueued, not necessarily applied; inspect `appliedSequence`. Verify acquisition/native clock offset and drift before interpreting input age.

## 8. Threading expectations

The AAR owns the physics thread. MyoHID must not step MuJoCo from a UI timer. Submit
from one decode thread; poll from one UI/collector loop. One submitter and one poller are safe concurrently; multiple submitters or pollers are not covered by the native SPSC/scratch-buffer contract. Keep lifecycle calls (`load`/`reset`/`save`/`close`) off the hot path.

## 9. Lifecycle calls

- `onCreate`/session-start → `load`.
- Foreground → keep submitting/polling.
- Background (default policy) → stop submitting and stop your poll loop; optionally
  `reset(start=false)` or `close`. Use the existing `MyoHidForegroundService`
  (`CONNECTED_DEVICE`) only if biomech must keep running while backgrounded.
- Activity recreation / rotation → keep the `BiomechRuntime` in a retained scope
  (Application/ViewModel), not the Activity.
- Session-end/process-shutdown → `close()`.

## 10. Missing-input behavior

If fresh activation stops, the runtime holds the last activation for a grace period
then exponentially decays toward zero (`BIO_MISSING_HOLD_THEN_DECAY`). Snapshots set
`isMissingInput` / `isDecaying`. No action needed from MyoHID beyond observing the
flags.

## 11. State polling

```kotlin
val state = rt?.pollState("online_emg_default")   // curated, profile-filtered
// state.qpos, state.act, state.actuatorForce, state.sitePose (fingertips/markers)…
```

Poll at your UI/consumer rate. Use an output profile to avoid copying all 507
`myoArm` sites. Expose to Compose as a `StateFlow<BiomechState?>` produced by a
`Dispatchers.Default` collector — mirroring MyoHID's existing `Flow`-based state
sharing.

## 12. Error handling

- `submitActivationFrame` → `SubmitResult` (`ACCEPTED`/`STALE`/`CHANNEL_MISMATCH`/
  `INVALID`); never throws.
- `pollState` → nullable on `NO_STATE`; creation already publishes an initial snapshot. Other native failures or use after close can throw. Deduplicate repeated `frameIndex` values.
- `load`/`save`/`restore`/asset extraction → `BiomechException(status, message)`.
- Numerical trouble surfaces as `state.isNumericalWarn` / `isDiverged` and the
  `numericalWarningCount` counter, not as exceptions.

## 13. Recording / replay hooks

`rt.startRecording(path, recordApplied=true)` currently writes submitted frames to a `.bactr`
file on the submit path; `recordApplied` is stored but does not write applied records. `stopRecording()` finalizes it. Record synchronized EMG, kinematics, loads and actual applied-state provenance separately, and measure disk-I/O delay. `ReplayReader.open(path)` + `stepFrame`
(lockstep) or `submitActivationFrame` (real-time) replays a recording. Useful for
capturing a session's activation stream for offline analysis or regression.

## 14. Shutdown behavior

`close()` stops the sim thread, frees MuJoCo, and invalidates the handle. Idempotent
and safe to call from `onCleared`/`onDestroy`. After close, further calls are safe
(throw `CLOSED` / return `INVALID`), never a native crash.

## What the library must never depend on

BLE classes, USB classes, device packet structures, MyoHID services, MyoHID
application classes, or Android UI beyond the minimal `Context` needed for asset
extraction. Those all stay upstream of the activation vector. The recommended
integration call site is a small `BiomechController` owned by `MyoHidApplication`
(or a ViewModel in a retained scope) that consumes the existing decoded-activation
`Flow` and republishes a `StateFlow<BiomechState?>` — no change to `sedna`, the BLE
layer, or the C ABI.
