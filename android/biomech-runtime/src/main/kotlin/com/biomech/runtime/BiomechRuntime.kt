package com.biomech.runtime

import java.io.File
import java.util.concurrent.locks.ReentrantReadWriteLock
import kotlin.concurrent.read
import kotlin.concurrent.write

/**
 * Public Android API around the native biomechanical runtime (the stable C ABI in
 * `include/biomech/biomech_api.h`). One instance owns one native runtime handle and
 * its long-lived simulation thread.
 *
 * ## Threading & lifecycle
 * - [submitActivationFrame] and [pollState] are safe to call concurrently from
 *   different threads (the native transport is lock-free, freshest-wins); they take
 *   a shared read lock here only to be safe against [close].
 * - [load], [reset], [saveState], [restoreState], [stepFrame], recording control
 *   and [close] take an exclusive lock; do not call them from the poll/submit hot
 *   path.
 * - After [close] every method throws [BiomechException] (`CLOSED`). Idempotent.
 * - The class does NOT own any Android component. In the sample and in MyoHID, drive
 *   [submitActivationFrame] from the decoded-activation callback and [pollState]
 *   from a UI/poll loop; stop or [close] when the app leaves the foreground.
 *
 * ## Typical use
 * ```
 * val model = ModelAssets.ensureExtracted(context, "myoElbow")
 * val rt = BiomechRuntime()
 * val info = rt.load(model.packageDir.absolutePath)      // real-time thread starts
 * rt.submitActivationFrame(seq, System.nanoTime(), activation)
 * val state = rt.pollState()                             // curated snapshot or null
 * rt.close()
 * ```
 */
class BiomechRuntime : AutoCloseable {

    private val lock = ReentrantReadWriteLock()
    @Volatile private var handle: Long = 0L
    @Volatile private var closed = false

    /** Populated by [load]; the immutable description of the loaded model. */
    lateinit var modelInfo: ModelInfo
        private set

    // Reused poll scratch (guarded by the read/write lock).
    private val header = LongArray(HEADER_SLOTS)
    private var siteScratch = DoubleArray(0)   // nsite*7, sized at load

    val isLoaded: Boolean get() = handle != 0L && !closed

    // -------------------------------------------------------------------------
    // Load
    // -------------------------------------------------------------------------
    /**
     * Load a packaged model from an extracted package directory (see
     * [ModelAssets.ensureExtracted]). The directory must contain
     * `model/model.xml` and `manifest/model_manifest.json`.
     *
     * @param modelPackage absolute path to the extracted package directory.
     * @param activationIntervalSeconds activation+state cadence (default 100 Hz).
     * @param startRunning start the real-time simulation thread immediately. Pass
     *        `false` for deterministic [stepFrame] lockstep replay.
     * @param emitQacc include generalized accelerations in each snapshot.
     */
    @JvmOverloads
    fun load(
        modelPackage: String,
        activationIntervalSeconds: Double = 0.010,
        startRunning: Boolean = true,
        emitQacc: Boolean = false,
    ): ModelInfo = lock.write {
        check(!closed) { "BiomechRuntime is closed" }
        check(handle == 0L) { "already loaded; create a new BiomechRuntime per model" }

        val dir = File(modelPackage)
        val xml = File(dir, "model/model.xml")
        require(xml.isFile) { "no model/model.xml under $modelPackage" }
        val pkgManifestFile = File(dir, "manifest/model_manifest.json")
        val pkgManifest = if (pkgManifestFile.isFile) pkgManifestFile.readText() else null

        val h = NativeBridge.create(
            xml.absolutePath, pkgManifest, activationIntervalSeconds, startRunning, emitQacc,
        )
        if (h == 0L) throw BiomechException(BiomechException.Codes.MODEL_LOAD, "bio_create returned null")
        handle = h

        val info = ManifestParser.build(NativeBridge.manifestJson(h), pkgManifest)
        modelInfo = info
        siteScratch = DoubleArray(info.nsite * 7)
        info
    }

    // -------------------------------------------------------------------------
    // Activation input
    // -------------------------------------------------------------------------
    /**
     * Submit one dense normalized activation frame. Non-blocking. Returns a
     * [SubmitResult]; a dropped frame is a normal condition, never an exception.
     *
     * @param activation length must equal `modelInfo.channelCount` (== nu).
     * @param validityMask optional per-channel mask (0 = hold previous), same length.
     */
    @JvmOverloads
    fun submitActivationFrame(
        sequence: Long,
        sourceTimeNs: Long,
        activation: FloatArray,
        validityMask: ByteArray? = null,
    ): SubmitResult = lock.read {
        if (closed || handle == 0L) return SubmitResult.INVALID
        if (activation.size != modelInfo.channelCount) return SubmitResult.CHANNEL_MISMATCH
        if (validityMask != null && validityMask.size != activation.size) return SubmitResult.INVALID
        SubmitResult.fromStatus(
            NativeBridge.submitActivation(handle, sequence, sourceTimeNs, activation, validityMask),
        )
    }

    // -------------------------------------------------------------------------
    // State output
    // -------------------------------------------------------------------------
    /**
     * Copy the latest curated state snapshot, filtered to [profile]. Returns null
     * if no snapshot has been produced yet (normal right after load).
     */
    @JvmOverloads
    fun pollState(profile: String = ManifestParser.DEFAULT_PROFILE): BiomechState? = lock.read {
        if (closed || handle == 0L) throw closedException()
        doPoll(profile)
    }

    // -------------------------------------------------------------------------
    // Deterministic lockstep stepping (runtime must be paused: startRunning=false)
    // -------------------------------------------------------------------------
    /**
     * Submit [activation] and advance exactly one activation frame deterministically
     * (wall-clock independent), then return the resulting snapshot. Only valid when
     * the runtime was loaded with `startRunning = false`.
     */
    fun stepFrame(sequence: Long, sourceTimeNs: Long, activation: FloatArray): BiomechState = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(activation.size == modelInfo.channelCount) { "activation length != channel count" }
        NativeBridge.submitActivation(handle, sequence, sourceTimeNs, activation, null)
        val st = NativeBridge.stepFrame(handle, 1)
        if (st != 0 && st != BiomechException.Codes.NUMERICAL) throw BiomechException(st, "bio_step_frame")
        doPoll(ManifestParser.DEFAULT_PROFILE)
            ?: throw BiomechException(BiomechException.Codes.NO_STATE, "no state after stepFrame")
    }

    /** Advance [frames] frames without submitting new activation (holds/decays). */
    fun stepFrames(frames: Int): Int = lock.write {
        if (closed || handle == 0L) throw closedException()
        NativeBridge.stepFrame(handle, frames)
    }

    /**
     * Poll implementation. The caller must hold either the read or the write lock;
     * a fresh snapshot is allocated per call for value-semantics safety. Site arrays
     * are already profile-filtered by the native side (no full 507-site copy).
     */
    private fun doPoll(profile: String): BiomechState? {
        val info = modelInfo
        val qpos = DoubleArray(info.nq); val qvel = DoubleArray(info.nv)
        val ctrl = FloatArray(info.nu); val act = DoubleArray(info.na)
        val actuatorForce = DoubleArray(info.nu); val qfrcActuator = DoubleArray(info.nv)
        val tenLength = DoubleArray(info.ntendon); val tenVelocity = DoubleArray(info.ntendon)
        val siteVel = DoubleArray(siteScratch.size / 7 * 6)
        val contact = DoubleArray(siteScratch.size / 7 * 3)
        val status = NativeBridge.pollInto(
            handle, profile, header, qpos, qvel, ctrl, act, actuatorForce, qfrcActuator,
            tenLength, tenVelocity, siteScratch, siteVel, contact,
        )
        if (status == BiomechException.Codes.NO_STATE) return null
        if (status != 0) throw BiomechException(status, "bio_poll_state")
        val nSites = header[H_WRITTEN_SITE_COUNT].toInt()
        return BiomechState(
            flags = header[H_FLAGS].toInt(),
            appliedSequence = header[H_APPLIED_SEQUENCE],
            inputSourceTimeNs = header[H_INPUT_SOURCE_TIME_NS],
            appliedWallNs = header[H_APPLIED_WALL_NS],
            simTimeNs = header[H_SIM_TIME_NS],
            simTimeS = Double.fromBits(header[H_SIM_TIME_S_BITS]),
            producedWallNs = header[H_PRODUCED_WALL_NS],
            inputAgeNs = header[H_INPUT_AGE_NS],
            frameIndex = header[H_FRAME_INDEX],
            droppedInputCount = header[H_DROPPED_INPUT],
            outputOverrunCount = header[H_OUTPUT_OVERRUN],
            deadlineMissCount = header[H_DEADLINE_MISS],
            numericalWarningCount = header[H_NUMERICAL_WARN],
            writtenSiteCount = nSites,
            qpos = qpos, qvel = qvel, ctrl = ctrl, act = act,
            actuatorForce = actuatorForce, qfrcActuator = qfrcActuator,
            tenLength = tenLength, tenVelocity = tenVelocity,
            sitePose = siteScratch.copyOf(nSites * 7),
            siteVel = siteVel.copyOf(nSites * 6),
            contactForce = contact.copyOf(nSites * 3),
        )
    }

    // -------------------------------------------------------------------------
    // Reset / serialization
    // -------------------------------------------------------------------------
    @JvmOverloads
    fun reset(
        useKeyframe: Boolean = false,
        keyframeIndex: Int = 0,
        start: Boolean = true,
        clearCounters: Boolean = true,
    ) = lock.write {
        if (closed || handle == 0L) throw closedException()
        val st = NativeBridge.reset(handle, useKeyframe, keyframeIndex, start, clearCounters)
        if (st != 0) throw BiomechException(st, "bio_reset")
    }

    fun saveState(): ByteArray = lock.write {
        if (closed || handle == 0L) throw closedException()
        NativeBridge.saveState(handle)
    }

    fun restoreState(state: ByteArray) = lock.write {
        if (closed || handle == 0L) throw closedException()
        val st = NativeBridge.restoreState(handle, state)
        if (st != 0) throw BiomechException(st, "bio_restore_state")
    }

    // -------------------------------------------------------------------------
    // Recording (.bactr)
    // -------------------------------------------------------------------------
    @JvmOverloads
    fun startRecording(path: String, recordApplied: Boolean = true) = lock.write {
        if (closed || handle == 0L) throw closedException()
        val st = NativeBridge.startRecording(handle, path, recordApplied)
        if (st != 0) throw BiomechException(st, "startRecording")
    }

    fun stopRecording() = lock.write {
        if (closed || handle == 0L) throw closedException()
        NativeBridge.stopRecording(handle)
    }

    // -------------------------------------------------------------------------
    // Shutdown
    // -------------------------------------------------------------------------
    override fun close() = lock.write {
        if (closed) return@write
        closed = true
        val h = handle
        handle = 0L
        if (h != 0L) NativeBridge.destroy(h)
    }

    private fun closedException() =
        BiomechException(BiomechException.Codes.CLOSED, "BiomechRuntime is closed")

    companion object {
        /** ABI version the loaded native library reports, packed (major<<16|minor<<8|patch). */
        fun nativeAbiVersion(): Int = NativeBridge.abiVersion()

        /** Human-readable native build string (mujoco version, compiler). */
        fun nativeBuildString(): String = NativeBridge.buildString()

        // Header slot indices -- must match HeaderSlot in biomech_jni.cpp.
        private const val H_FLAGS = 0
        private const val H_APPLIED_SEQUENCE = 1
        private const val H_INPUT_SOURCE_TIME_NS = 2
        private const val H_APPLIED_WALL_NS = 3
        private const val H_SIM_TIME_NS = 4
        private const val H_PRODUCED_WALL_NS = 5
        private const val H_INPUT_AGE_NS = 6
        private const val H_FRAME_INDEX = 7
        private const val H_DROPPED_INPUT = 8
        private const val H_OUTPUT_OVERRUN = 9
        private const val H_DEADLINE_MISS = 10
        private const val H_NUMERICAL_WARN = 11
        private const val H_STATUS = 12
        private const val H_WRITTEN_SITE_COUNT = 13
        private const val H_SIM_TIME_S_BITS = 14
        private const val HEADER_SLOTS = 15
    }
}
