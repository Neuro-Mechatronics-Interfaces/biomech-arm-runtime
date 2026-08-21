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

    // Render mesh geometry (ABI minor 6), resolved once on first meshGeometry()
    // call and cached (the underlying model is immutable).
    @Volatile private var meshGeomCache: List<MeshGeom>? = null
    // Muscle paths are resolved once at load; points are tiny compared with mesh
    // data and are never allocated on the poll/render path.
    @Volatile private var muscleVizCache: List<MuscleVizGeometry> = emptyList()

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
        fusimotorMode: Int = FUSIMOTOR_OFF,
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
            fusimotorMode,
        )
        if (h == 0L) throw BiomechException(BiomechException.Codes.MODEL_LOAD, "bio_create returned null")
        handle = h

        val info = ManifestParser.build(NativeBridge.manifestJson(h), pkgManifest)
        val nativeFingerprint = NativeBridge.muscleVizChannelFingerprint(h)
        if (info.channelFingerprint.isNotEmpty() && nativeFingerprint != info.channelFingerprint) {
            NativeBridge.destroy(h)
            handle = 0L
            throw BiomechException(
                BiomechException.Codes.INVALID_ARGUMENT,
                "runtime/package muscle visualization channel fingerprint mismatch",
            )
        }
        val muscleViz = readMuscleVizGeometry(h, info.channelCount)
        muscleVizCache = muscleViz
        modelInfo = info.copy(muscleVizGeometry = muscleViz)
        siteScratch = DoubleArray(info.nsite * 7)
        modelInfo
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

    // -------------------------------------------------------------------------
    // Extrinsic forces / scene / gravity (ABI minor 3). Control-plane; staged
    // for the next step boundary (do not call from the poll/submit hot path).
    // -------------------------------------------------------------------------
    /**
     * Place a kinematically-anchored scene primitive (mocap body) in the world
     * frame. [mocapIndex] is the 0-based index from the manifest `scene.mocap`
     * list. [pos] is length 3; [quatWxyz] is (w,x,y,z), length 4 (normalized
     * natively). Persists until changed.
     */
    fun setMocapPose(mocapIndex: Int, pos: DoubleArray, quatWxyz: DoubleArray) = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(pos.size >= 3 && quatWxyz.size >= 4) { "pos[3], quatWxyz[4] required" }
        val st = NativeBridge.setMocapPose(handle, mocapIndex, pos, quatWxyz)
        if (st != 0) throw BiomechException(st, "bio_set_mocap_pose")
    }

    /**
     * Apply a persistent external wrench to a body in the world frame. [bodyIndex]
     * is a MuJoCo body id from the manifest `bodies` list. All-zero clears it.
     * [force] and [torque] are each length 3.
     */
    fun setBodyWrench(bodyIndex: Int, force: DoubleArray, torque: DoubleArray) = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(force.size >= 3 && torque.size >= 3) { "force[3], torque[3] required" }
        val st = NativeBridge.setBodyWrench(handle, bodyIndex, force, torque)
        if (st != 0) throw BiomechException(st, "bio_set_body_wrench")
    }

    /** Override the global gravity vector (m/s^2, length 3). */
    fun setGravity(gravity: DoubleArray) = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(gravity.size >= 3) { "gravity[3] required" }
        val st = NativeBridge.setGravity(handle, gravity)
        if (st != 0) throw BiomechException(st, "bio_set_gravity")
    }

    /**
     * Submit per-spindle fusimotor (gamma) drive, one value per spindle muscle
     * (`modelInfo.nspindle`, in manifest order), each normally in [0,1]. Required
     * for `BIO_FUSIMOTOR_EXPLICIT`. Non-blocking; a dropped frame is normal.
     * Returns the raw status (0 == BIO_OK).
     */
    fun submitFusimotor(gamma: FloatArray): Int = lock.read {
        if (closed || handle == 0L) return BiomechException.Codes.INVALID_ARGUMENT
        if (gamma.size != modelInfo.nspindle) return BiomechException.Codes.CHANNEL_MISMATCH
        NativeBridge.submitFusimotor(handle, gamma)
    }

    // -------------------------------------------------------------------------
    // Inverse activation (ABI minor 4): kinematic target -> muscle activation.
    // Control-plane (exclusive lock); runs on a native scratch mjData and does not
    // perturb the forward real-time sim beyond a brief lock. Do not call from the
    // poll/submit hot path. The returned activation has length
    // `modelInfo.channelCount`, in manifest actuator order, each in [0,1] -- the
    // same shape [submitActivationFrame] consumes, so it is a supervised target
    // MyoHID can regress EMG features against directly.
    // -------------------------------------------------------------------------
    /**
     * Solve the per-actuator activation that reproduces the desired kinematics under
     * this model: inverse dynamics for the required generalized force, then static
     * optimization of the muscle redundancy (minimize Σ aᵢ²). Gravity, passive
     * muscle force, moment arms and (when supplied) velocity/acceleration terms are
     * all accounted for.
     *
     * @param qpos generalized positions, length `modelInfo.nq`.
     * @param qvel optional generalized velocities, length `modelInfo.nv`; null ⇒
     *        quasi-static (velocity 0).
     * @param qacc optional generalized accelerations, length `modelInfo.nv`; null ⇒
     *        hold (acceleration 0).
     * @return per-actuator activation, length `modelInfo.channelCount`.
     * @throws BiomechException `INFEASIBLE` if the target cannot be reproduced within
     *         tolerance (muscles saturate — treat the posture/level as unrealizable,
     *         not as a target), or `INVALID_ARGUMENT` on a dimension mismatch.
     */
    @JvmOverloads
    fun inverseActivation(
        qpos: DoubleArray,
        qvel: DoubleArray? = null,
        qacc: DoubleArray? = null,
    ): FloatArray = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(qpos.size == modelInfo.nq) { "qpos length ${qpos.size} != nq ${modelInfo.nq}" }
        require(qvel == null || qvel.size == modelInfo.nv) { "qvel length != nv ${modelInfo.nv}" }
        require(qacc == null || qacc.size == modelInfo.nv) { "qacc length != nv ${modelInfo.nv}" }
        // The native side derives nv from the qvel/qacc array length; a quasi-static
        // hold (both null) would leave nv unknown, so substitute an explicit zero
        // vector of length nv (identical to the C "NULL => 0" semantics).
        val qv = qvel ?: DoubleArray(modelInfo.nv)
        val qa = qacc ?: DoubleArray(modelInfo.nv)
        val out = DoubleArray(modelInfo.channelCount)
        val st = NativeBridge.inverseActivation(handle, qpos, qv, qa, out)
        if (st != 0) throw BiomechException(st, "bio_inverse_activation")
        FloatArray(out.size) { out[it].toFloat() }
    }

    /**
     * Convenience joint-target hold. Starts from the model's rest pose, sets the
     * listed joints, zeroes velocity/acceleration, and solves (see [inverseActivation]).
     * Address joints by manifest id — see [ModelInfo.joints] / [ModelInfo.jointIndex].
     *
     * @param jointIndex MuJoCo joint ids (manifest `joints` list). Each must be a
     *        single-DOF hinge or slide.
     * @param value target per joint. If [normalized], each is in [0,1] over the
     *        joint's range; otherwise absolute (radians for hinge, metres for slide).
     * @return per-actuator activation, length `modelInfo.channelCount`.
     * @throws BiomechException `INFEASIBLE` / `INVALID_ARGUMENT` as [inverseActivation].
     */
    fun inverseActivationForJoints(
        jointIndex: IntArray,
        value: DoubleArray,
        normalized: Boolean,
    ): FloatArray = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(jointIndex.size == value.size) {
            "jointIndex (${jointIndex.size}) and value (${value.size}) length mismatch"
        }
        val out = DoubleArray(modelInfo.channelCount)
        val st = NativeBridge.inverseActivationForJoints(handle, jointIndex, value, normalized, out)
        if (st != 0) throw BiomechException(st, "bio_inverse_activation_for_joints")
        FloatArray(out.size) { out[it].toFloat() }
    }

    /**
     * Torque-target static optimization (ABI minor 5). Places the model isometrically
     * at [qpos] (qvel = qacc = 0) and returns the minimum-effort per-actuator
     * activations whose active muscle force produces the generalized force [qfrc]
     * (length `modelInfo.nv`). Gravity/passive are NOT added -- pass a zero-at-rest
     * voluntary torque for a zero-at-rest activation (see [biasForce] to add a hold).
     *
     * @param qpos posture, length `modelInfo.nq`.
     * @param qfrc target generalized force, length `modelInfo.nv`.
     * @param activationWeights optional per-actuator cost (length `channelCount`);
     *        null ⇒ uniform. Large weights steer force onto cheaper actuators (e.g.
     *        weight intrinsic hand muscles high for a surface-EMG target).
     * @param constrainedDofs optional per-DOF 0/1 mask (length `modelInfo.nv`); null ⇒
     *        all DOFs constrained. A zero leaves that DOF free (its qfrc row is not
     *        enforced) -- isolate a joint's actuation from proximal co-contraction.
     * @return per-actuator activation, length `channelCount`.
     * @throws BiomechException `INFEASIBLE` (best-effort still returned via the code)
     *         / `INVALID_ARGUMENT`.
     */
    fun solveActivationForGeneralizedForce(
        qpos: DoubleArray,
        qfrc: DoubleArray,
        activationWeights: FloatArray? = null,
        constrainedDofs: BooleanArray? = null,
    ): FloatArray = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(qpos.size == modelInfo.nq) { "qpos length ${qpos.size} != nq ${modelInfo.nq}" }
        require(qfrc.size == modelInfo.nv) { "qfrc length ${qfrc.size} != nv ${modelInfo.nv}" }
        require(activationWeights == null || activationWeights.size == modelInfo.channelCount) {
            "activationWeights length != channelCount ${modelInfo.channelCount}"
        }
        require(constrainedDofs == null || constrainedDofs.size == modelInfo.nv) {
            "constrainedDofs length != nv ${modelInfo.nv}"
        }
        val w = activationWeights?.let { DoubleArray(it.size) { i -> it[i].toDouble() } }
        val cd = constrainedDofs?.let { ByteArray(it.size) { i -> if (it[i]) 1 else 0 } }
        val out = DoubleArray(modelInfo.channelCount)
        val st = NativeBridge.solveActivationForGeneralizedForce(handle, qpos, qfrc, w, cd, out)
        if (st != 0) throw BiomechException(st, "bio_solve_activation_for_generalized_force")
        FloatArray(out.size) { out[it].toFloat() }
    }

    /**
     * The gravity + passive (bias) generalized force that holds the model statically
     * at [qpos] (ABI minor 5). Add it to a task torque to keep the limb held while
     * producing that torque. Returns length `modelInfo.nv`.
     */
    fun biasForce(qpos: DoubleArray): DoubleArray = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(qpos.size == modelInfo.nq) { "qpos length ${qpos.size} != nq ${modelInfo.nq}" }
        val out = DoubleArray(modelInfo.nv)
        val st = NativeBridge.biasForce(handle, qpos, out)
        if (st != 0) throw BiomechException(st, "bio_bias_force")
        out
    }

    // -------------------------------------------------------------------------
    // Buffered CMC activation-trajectory analysis (ABI minor 8). This is an
    // acausal control-plane operation on dedicated native scratch state; it never
    // changes the live simulation and must not be called from submit/poll hot paths.
    // -------------------------------------------------------------------------
    /**
     * Recover the model-ordered activation history required to track [input].
     * Runtime segmentation solves each movement separately so acceleration,
     * antagonist braking, and settling remain a triphasic sequence. Returned frame
     * times exactly match the input, and diagnostics report the analysis lookahead
     * needed to delay-match a synchronized feature stream.
     *
     * `INFEASIBLE` is returned in [CmcTrajectoryResult.status] instead of thrown:
     * every frame still carries the native best-effort activation and residual.
     */
    @JvmOverloads
    fun solveCmcTrajectory(
        input: CmcTrajectoryInput,
        options: CmcOptions = CmcOptions(),
    ): CmcTrajectoryResult = lock.write {
        if (closed || handle == 0L) throw closedException()
        input.validate(modelInfo.nq, modelInfo.nv)
        options.validate(input, modelInfo.nv, modelInfo.channelCount)
        val activationCount = input.frameCount.toLong() * modelInfo.channelCount
        require(activationCount <= Int.MAX_VALUE) { "CMC activation output is too large" }
        val segmentPairs = if (input.subMovements.isEmpty()) null else IntArray(
            input.subMovements.size * 2,
        ).also { pairs ->
            input.subMovements.forEachIndexed { i, segment ->
                pairs[2 * i] = segment.startFrame
                pairs[2 * i + 1] = segment.endFrame
            }
        }
        val weights = options.activationWeights?.let {
            DoubleArray(it.size) { index -> it[index].toDouble() }
        }
        val constrained = options.constrainedDofs?.let {
            ByteArray(it.size) { index -> if (it[index]) 1 else 0 }
        }
        val activation = DoubleArray(activationCount.toInt())
        val alignedTime = LongArray(input.frameCount)
        val residual = DoubleArray(input.frameCount)
        val diagLong = LongArray(10)
        val diagDouble = DoubleArray(1)
        val status = NativeBridge.solveCmcTrajectory(
            handle, input.frameCount, modelInfo.nq, modelInfo.nv,
            input.qposFrames, input.timestampsNs, input.qvelFrames, input.qaccFrames,
            segmentPairs, options.segmentationMode.nativeValue, options.smoothingWindow,
            options.polynomialOrder, options.kp, options.kv, weights, constrained,
            options.coContractionPrior, options.activationSubsteps,
            options.minSegmentFrames, options.speedMinimaThreshold,
            activation, alignedTime, residual, diagLong, diagDouble,
        )
        if (status != 0 && status != BiomechException.Codes.INFEASIBLE) {
            throw BiomechException(status, "bio_solve_cmc_trajectory")
        }
        CmcTrajectoryResult(
            activation = FloatArray(activation.size) { activation[it].toFloat() },
            frameTimeNs = alignedTime,
            trackingResidual = residual,
            diagnostics = CmcDiagnostics(
                frameCount = diagLong[0].toInt(),
                actuatorCount = diagLong[1].toInt(),
                subMovementCount = diagLong[2].toInt(),
                infeasibleFrameCount = diagLong[3].toInt(),
                saturatedActuatorCount = diagLong[4].toInt(),
                analysisLookaheadFrames = diagLong[5].toInt(),
                firstInputTimeNs = diagLong[6],
                lastInputTimeNs = diagLong[7],
                analysisLatencyNs = diagLong[8],
                modelGeneration = diagLong[9],
                trackingResidualRms = diagDouble[0],
            ),
            status = status,
        )
    }

    // -------------------------------------------------------------------------
    // External kinematic fit (ABI minor 7). Control-plane (exclusive lock); the
    // fit runs on a native scratch mjData and does not perturb the live sim, and an
    // applied candidate becomes visible only at the next 100 Hz frame boundary. Do
    // not call from the poll/submit hot path.
    // -------------------------------------------------------------------------
    /**
     * Register the model to external observations of named sites/bodies and return an
     * owned, inspectable [FitCandidate] (the proposed generalized position plus
     * [FitDiagnostics]) WITHOUT touching the live simulation. Resolve each
     * observation's [KinematicObservation.targetId] against [ModelInfo.bodies] (for
     * [ObservationTarget.BODY]) or the manifest `sites` list (for
     * [ObservationTarget.SITE]).
     *
     * The returned candidate must be [applyFitCandidate]-ed to take effect and
     * [FitCandidate.close]-d to free its native storage.
     *
     * @param space whether [observations] are 2D image pixels or 3D world metres.
     * @param captureTimeNs upstream capture timestamp (recorded as the age basis).
     * @param observations at least one; all interpreted in [space].
     * @param camera required for [ObservationSpace.IMAGE_2D], ignored for WORLD_3D.
     * @throws BiomechException on a malformed batch (unknown id, non-finite point,
     *         IMAGE_2D without a camera, zero matched points): the raw BioStatus.
     * @throws IllegalArgumentException on obviously invalid Kotlin arguments.
     */
    @JvmOverloads
    fun fitObservations(
        space: ObservationSpace,
        captureTimeNs: Long,
        observations: List<KinematicObservation>,
        camera: CameraMetadata? = null,
        options: FitOptions = FitOptions(),
    ): FitCandidate = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(observations.isNotEmpty()) { "observations must not be empty" }
        require(space != ObservationSpace.IMAGE_2D || camera != null) {
            "IMAGE_2D fit requires camera metadata"
        }
        val n = observations.size
        val targetTypes = IntArray(n) { observations[it].target.nativeValue }
        val targetIds = IntArray(n) { observations[it].targetId }
        val points = FloatArray(n * 3)
        val confidences = FloatArray(n)
        for (i in 0 until n) {
            val o = observations[i]
            require(o.point.size >= if (space == ObservationSpace.IMAGE_2D) 2 else 3) {
                "observation $i point too short for $space"
            }
            points[3 * i] = o.point[0]
            points[3 * i + 1] = o.point[1]
            points[3 * i + 2] = if (o.point.size >= 3) o.point[2] else 0f
            confidences[i] = o.confidence
        }
        val cam = camera?.let {
            require(it.camFromWorldQuatWxyz.size >= 4 && it.camFromWorldPos.size >= 3) {
                "camera quaternion[4] + position[3] required"
            }
            doubleArrayOf(
                it.fx, it.fy, it.cx, it.cy,
                it.camFromWorldQuatWxyz[0], it.camFromWorldQuatWxyz[1],
                it.camFromWorldQuatWxyz[2], it.camFromWorldQuatWxyz[3],
                it.camFromWorldPos[0], it.camFromWorldPos[1], it.camFromWorldPos[2],
            )
        }

        val diagLong = LongArray(10)
        val diagDouble = DoubleArray(3)
        val qpos = DoubleArray(modelInfo.nq)
        val statusOut = IntArray(1)
        val ptr = NativeBridge.fitObservations(
            handle, space.nativeValue, captureTimeNs, targetTypes, targetIds, points, confidences,
            cam, camera?.imageWidth ?: 0, camera?.imageHeight ?: 0,
            options.maxIterations, options.damping, options.convergenceEps,
            diagLong, diagDouble, qpos, statusOut,
        )
        val status = statusOut[0]
        if (ptr == 0L || status != 0) {
            if (ptr != 0L) NativeBridge.fitCandidateDestroy(ptr)
            throw BiomechException(status, "bio_fit_observations")
        }
        FitCandidate(ptr, qpos, decodeDiagnostics(diagLong, diagDouble))
    }

    /**
     * Stage [candidate] to be applied at the next 100 Hz simulation boundary
     * (bio_step_frame while paused, or the real-time loop). Does not write model
     * state on this thread; the simulation thread applies it before the next frame.
     * Validates ownership, model generation and freshness natively.
     *
     * @param policy joint-limit behavior; [JointLimitPolicy.REJECT] refuses a
     *        candidate whose fit saturated a joint limit.
     * @return the candidate's [FitDiagnostics] (also on [FitCandidate.diagnostics]).
     * @throws BiomechException `STALE_FRAME` (foreign/stale/already-applied),
     *         `INFEASIBLE` (REJECT and a joint limit was hit), or `INVALID_ARGUMENT`.
     */
    @JvmOverloads
    fun applyFitCandidate(
        candidate: FitCandidate,
        policy: JointLimitPolicy = JointLimitPolicy.CLAMP,
    ): FitDiagnostics = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(candidate.isOpen) { "candidate is closed" }
        val st = NativeBridge.applyFitCandidate(handle, candidate.nativePtr, policy.nativeValue)
        if (st != 0) throw BiomechException(st, "bio_apply_fit_candidate")
        candidate.diagnostics
    }

    /**
     * Evaluate world body/site poses for an arbitrary qpos candidate without
     * staging it or changing the live simulation. The returned arrays are owned
     * by the immutable [CameraReferencePose] and are safe to retain for camera
     * rendering while later candidates are evaluated.
     */
    @JvmOverloads
    fun evaluatePose(
        qpos: DoubleArray,
        profile: String = ManifestParser.DEFAULT_PROFILE,
    ): CameraReferencePose = lock.write {
        if (closed || handle == 0L) throw closedException()
        require(qpos.size == modelInfo.nq) { "qpos length ${qpos.size} != nq ${modelInfo.nq}" }
        val sitePose = DoubleArray(modelInfo.nsite * 7)
        val bodyPose = DoubleArray(modelInfo.nbody * 7)
        val writtenSiteCount = IntArray(1)
        val status = NativeBridge.evaluatePose(
            handle, qpos, profile, sitePose, bodyPose, writtenSiteCount,
        )
        if (status != 0) throw BiomechException(status, "bio_evaluate_pose")
        val siteCount = writtenSiteCount[0].coerceIn(0, sitePose.size)
        CameraReferencePose(qpos, bodyPose, sitePose.copyOf(siteCount))
    }

    private fun decodeDiagnostics(l: LongArray, d: DoubleArray) = FitDiagnostics(
        space = if (l[0].toInt() == ObservationSpace.IMAGE_2D.nativeValue) ObservationSpace.IMAGE_2D
            else ObservationSpace.WORLD_3D,
        observationCount = l[1].toInt(),
        matchedCount = l[2].toInt(),
        rejectedCount = l[3].toInt(),
        iterations = l[4].toInt(),
        clampedJointCount = l[5].toInt(),
        converged = l[6] != 0L,
        residualRmsBefore = d[0],
        residualRmsAfter = d[1],
        maxAbsDq = d[2],
        captureTimeNs = l[7],
        baseSimTimeNs = l[8],
        modelGeneration = l[9],
    )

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
        val afferentIa = DoubleArray(info.nspindle)
        val bodyPose = DoubleArray(info.nbody * 7)
        val status = NativeBridge.pollInto(
            handle, profile, header, qpos, qvel, ctrl, act, actuatorForce, qfrcActuator,
            tenLength, tenVelocity, siteScratch, siteVel, contact, afferentIa, bodyPose,
        )
        if (status == BiomechException.Codes.NO_STATE) return null
        if (status != 0) throw BiomechException(status, "bio_poll_state")
        val nSites = header[H_WRITTEN_SITE_COUNT].toInt()
        val nAfferent = header[H_AFFERENT_COUNT].toInt()
        val nBodyPose = header[H_BODY_POSE_COUNT].toInt()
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
            afferentIa = afferentIa.copyOf(nAfferent),
            bodyPose = if (nBodyPose == bodyPose.size) bodyPose else bodyPose.copyOf(nBodyPose),
        )
    }

    // -------------------------------------------------------------------------
    // Render mesh geometry (ABI minor 6)
    // -------------------------------------------------------------------------
    /**
     * The packaged per-bone render meshes, resolved from the compiled model once and
     * cached. One [MeshGeom] per render geom of type mesh, each with its owning body
     * index, its mesh→body local transform, and mesh-local vertices + triangle
     * indices. Compose per frame with [BiomechState.bodyPose] to skin the meshes to
     * the live pose:
     * ```
     * world = bodyPose[bodyIndex] ∘ localXform ∘ vertex
     * ```
     * A model with no render meshes returns an empty list. Safe to call repeatedly;
     * the first call resolves and every later call returns the cached list.
     */
    fun meshGeometry(): List<MeshGeom> {
        meshGeomCache?.let { return it }
        return lock.write {
            if (closed || handle == 0L) throw closedException()
            meshGeomCache ?: run {
                val count = NativeBridge.meshGeomCount(handle)
                val meta = IntArray(3)
                val xform = DoubleArray(7)
                val list = ArrayList<MeshGeom>(if (count > 0) count else 0)
                for (i in 0 until count) {
                    val st = NativeBridge.meshGeomInfo(handle, i, meta, xform)
                    if (st != 0) throw BiomechException(st, "meshGeomInfo[$i]")
                    val bodyIndex = meta[0]
                    val vertexCount = meta[1]
                    val triangleCount = meta[2]
                    val vertices = FloatArray(vertexCount * 3)
                    val indices = IntArray(triangleCount * 3)
                    val sd = NativeBridge.meshGeomData(handle, i, vertices, indices)
                    if (sd != 0) throw BiomechException(sd, "meshGeomData[$i]")
                    list += MeshGeom(
                        bodyIndex = bodyIndex,
                        localPos = doubleArrayOf(xform[0], xform[1], xform[2]),
                        localQuatWxyz = doubleArrayOf(xform[3], xform[4], xform[5], xform[6]),
                        vertices = vertices,
                        indices = indices,
                    )
                }
                list.also { meshGeomCache = it }
            }
        }
    }

    /**
     * Return the load-time anatomical paths keyed by [MuscleVizGeometry.channelIndex].
     * Each point is in its owning body's local frame and must be composed with the
     * current [BiomechState.bodyPose]. A missing channel has no entry by design.
     */
    fun muscleVizGeometry(): List<MuscleVizGeometry> = muscleVizCache

    private fun readMuscleVizGeometry(nativeHandle: Long, channelCount: Int): List<MuscleVizGeometry> {
        val count = NativeBridge.muscleVizGeomCount(nativeHandle)
        if (count <= 0) return emptyList()
        val meta = IntArray(4)
        val list = ArrayList<MuscleVizGeometry>(count)
        val seen = HashSet<Int>()
        for (i in 0 until count) {
            val st = NativeBridge.muscleVizGeomInfo(nativeHandle, i, meta)
            if (st != 0) throw BiomechException(st, "muscleVizGeomInfo[$i]")
            val channel = meta[0]
            require(channel in 0 until channelCount) { "muscle viz channel out of range: $channel" }
            require(seen.add(channel)) { "duplicate muscle viz channel: $channel" }
            val pointCount = meta[3]
            require(pointCount in 2..MUSCLE_VIZ_MAX_POINTS_PER_PATH) {
                "muscle viz path point count must be in 2..$MUSCLE_VIZ_MAX_POINTS_PER_PATH"
            }
            val raw = DoubleArray(pointCount * 7)
            val ds = NativeBridge.muscleVizGeomData(nativeHandle, i, raw)
            if (ds != 0) throw BiomechException(ds, "muscleVizGeomData[$i]")
            val points = ArrayList<MuscleVizPoint>(pointCount)
            for (p in 0 until pointCount) {
                val base = p * 7
                points += MuscleVizPoint(
                    bodyIndex = raw[base].toInt(),
                    kind = raw[base + 1].toInt(),
                    sourceType = raw[base + 2].toInt(),
                    sourceIndex = raw[base + 3].toInt(),
                    localPosition = floatArrayOf(
                        raw[base + 4].toFloat(), raw[base + 5].toFloat(), raw[base + 6].toFloat(),
                    ),
                )
            }
            list += MuscleVizGeometry(channel, meta[1], meta[2], points)
        }
        return list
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

        // BioFusimotorMode values for [load]'s fusimotorMode (ABI minor 3). OFF
        // leaves afferentIa as NaN; the others enable the group-Ia estimate.
        const val FUSIMOTOR_OFF = 0
        const val FUSIMOTOR_STATIC_BIAS = 1
        const val FUSIMOTOR_FROM_ALPHA = 2
        const val FUSIMOTOR_EXPLICIT = 3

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
        private const val H_AFFERENT_COUNT = 15
        private const val H_BODY_POSE_COUNT = 16
        private const val HEADER_SLOTS = 17
    }
}
