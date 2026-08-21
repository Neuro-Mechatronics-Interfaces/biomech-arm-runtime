package com.biomech.runtime

/**
 * Thin JNI surface. Every method maps 1:1 to an entry point in
 * `src/main/cpp/biomech_jni.cpp`. This object is deliberately internal and
 * low-level: [BiomechRuntime] is the supported public API.
 *
 * The native library (`libbiomech_android.so`, which links `libmujoco.so`) is
 * loaded once when this object is first touched. Names/descriptors here are
 * preserved by `consumer-rules.pro`, so R8 in a consuming app will not break the
 * binding.
 */
internal object NativeBridge {
    init {
        // libmujoco.so is a NEEDED dependency of libbiomech_android.so; the dynamic
        // linker resolves it from the same jniLibs dir, so only the top library is
        // loaded explicitly.
        System.loadLibrary("biomech_android")
    }

    external fun abiVersion(): Int
    external fun buildString(): String
    external fun statusString(status: Int): String

    external fun create(
        xmlPath: String,
        packageManifestJson: String?,
        intervalS: Double,
        startRunning: Boolean,
        emitQacc: Boolean,
        fusimotorMode: Int,
    ): Long

    external fun manifestJson(handle: Long): String
    external fun destroy(handle: Long)

    external fun submitActivation(
        handle: Long,
        sequence: Long,
        sourceTimeNs: Long,
        excitation: FloatArray,
        validityMask: ByteArray?,
    ): Int

    external fun pollInto(
        handle: Long,
        profile: String,
        header: LongArray,
        qpos: DoubleArray,
        qvel: DoubleArray,
        ctrl: FloatArray,
        act: DoubleArray,
        actuatorForce: DoubleArray,
        qfrcActuator: DoubleArray,
        tenLength: DoubleArray,
        tenVelocity: DoubleArray,
        sitePose: DoubleArray,
        siteVel: DoubleArray,
        contactForce: DoubleArray,
        afferentIa: DoubleArray,
        bodyPose: DoubleArray,
    ): Int

    // Scratch pose evaluation (ABI minor 10). qpos is copied into dedicated
    // native scratch data; sitePose is filtered to profile and outSiteCount[0]
    // reports the number of values written. bodyPose is always 7*nbody.
    external fun evaluatePose(
        handle: Long,
        qpos: DoubleArray,
        profile: String,
        sitePose: DoubleArray,
        bodyPose: DoubleArray,
        outSiteCount: IntArray,
    ): Int

    // Render mesh geometry (ABI minor 6), resolved once at load. meshGeomInfo fills
    // meta=[bodyIndex, vertexCount, triangleCount] and xform=[pos x3, quatWxyz x4];
    // meshGeomData fills vertices (3*vertexCount) and indices (3*triangleCount).
    external fun meshGeomCount(handle: Long): Int
    external fun meshGeomInfo(handle: Long, index: Int, meta: IntArray, xform: DoubleArray): Int
    external fun meshGeomData(handle: Long, index: Int, vertices: FloatArray, indices: IntArray): Int

    // Muscle activation visualization geometry (ABI minor 9). meta is
    // [channelIndex, tendonIndex, provenanceFlags, pointCount]; data is seven
    // doubles per point: body, kind, sourceType, sourceIndex, local xyz.
    external fun muscleVizGeomCount(handle: Long): Int
    external fun muscleVizGeomInfo(handle: Long, index: Int, meta: IntArray): Int
    external fun muscleVizGeomData(handle: Long, index: Int, data: DoubleArray): Int
    external fun muscleVizChannelFingerprint(handle: Long): String

    external fun stepFrame(handle: Long, frames: Int): Int

    // Extrinsic forces / scene / gravity (ABI minor 3).
    external fun setMocapPose(handle: Long, mocapIndex: Int, pos: DoubleArray, quatWxyz: DoubleArray): Int
    external fun setBodyWrench(handle: Long, bodyIndex: Int, force: DoubleArray, torque: DoubleArray): Int
    external fun setGravity(handle: Long, gravity: DoubleArray): Int
    // Fusimotor (efferent) input for the afferent block (ABI minor 3).
    external fun submitFusimotor(handle: Long, gamma: FloatArray): Int

    // Inverse activation (ABI minor 4). Fill outActivation (length nu) and return
    // the raw BioStatus (0 == OK, -12 == INFEASIBLE with best-effort result).
    external fun inverseActivation(
        handle: Long,
        qpos: DoubleArray,
        qvel: DoubleArray?,
        qacc: DoubleArray?,
        outActivation: DoubleArray,
    ): Int

    external fun inverseActivationForJoints(
        handle: Long,
        jointIndex: IntArray,
        value: DoubleArray,
        normalized: Boolean,
        outActivation: DoubleArray,
    ): Int

    // Torque-target static optimization (ABI minor 5). activationWeights (length nu)
    // and constrainedDofs (length nv of 0/1) are optional (null => uniform / all
    // constrained). Fill outActivation (length nu); return raw BioStatus.
    external fun solveActivationForGeneralizedForce(
        handle: Long,
        qpos: DoubleArray,
        qfrc: DoubleArray,
        activationWeights: DoubleArray?,
        constrainedDofs: ByteArray?,
        outActivation: DoubleArray,
    ): Int

    external fun biasForce(handle: Long, qpos: DoubleArray, outQfrc: DoubleArray): Int

    // Buffered CMC activation-trajectory analysis (ABI minor 8). qpos/qvel/qacc
    // are flattened row-major primitive arrays; subMovements is flattened
    // inclusive [start,end] pairs. outDiagLong>=10 and outDiagDouble>=1.
    external fun solveCmcTrajectory(
        handle: Long,
        nframes: Int,
        nq: Int,
        nv: Int,
        qposFrames: DoubleArray,
        timestampsNs: LongArray,
        qvelFrames: DoubleArray?,
        qaccFrames: DoubleArray?,
        subMovements: IntArray?,
        segmentationMode: Int,
        smoothingWindow: Int,
        polynomialOrder: Int,
        kp: Double,
        kv: Double,
        activationWeights: DoubleArray?,
        constrainedDofs: ByteArray?,
        coContractionPrior: Double,
        activationSubsteps: Int,
        minSegmentFrames: Int,
        speedMinimaThreshold: Double,
        outActivation: DoubleArray,
        outFrameTimeNs: LongArray,
        outTrackingResidual: DoubleArray?,
        outDiagLong: LongArray,
        outDiagDouble: DoubleArray,
    ): Int

    // External kinematic fit (ABI minor 7). fitObservations returns the OWNED native
    // candidate handle (0 on error) and copies diagnostics + the proposed qpos into
    // the caller arrays. Observations are passed as dependency-light parallel arrays
    // (no vision/MediaPipe type crosses JNI): targetTypes/targetIds (length n),
    // points (3*n), confidences (n). camera (length 11 [fx,fy,cx,cy, qw,qx,qy,qz,
    // tx,ty,tz]) is null for WORLD_3D. outDiagLong>=10, outDiagDouble>=3, outQpos=nq,
    // outStatus>=1 (the raw BioStatus). applyFitCandidate stages a candidate;
    // fitCandidateDestroy frees it.
    external fun fitObservations(
        handle: Long,
        space: Int,
        captureTimeNs: Long,
        targetTypes: IntArray,
        targetIds: IntArray,
        points: FloatArray,
        confidences: FloatArray,
        camera: DoubleArray?,
        imageWidth: Int,
        imageHeight: Int,
        maxIterations: Int,
        damping: Double,
        convergenceEps: Double,
        outDiagLong: LongArray,
        outDiagDouble: DoubleArray,
        outQpos: DoubleArray,
        outStatus: IntArray,
    ): Long

    external fun applyFitCandidate(handle: Long, candidatePtr: Long, jointLimitPolicy: Int): Int
    external fun fitCandidateDestroy(candidatePtr: Long)

    external fun reset(
        handle: Long,
        useKeyframe: Boolean,
        keyframeIndex: Int,
        start: Boolean,
        clearCounters: Boolean,
    ): Int

    external fun saveState(handle: Long): ByteArray
    external fun restoreState(handle: Long, blob: ByteArray): Int

    external fun startRecording(handle: Long, path: String, recordApplied: Boolean): Int
    external fun stopRecording(handle: Long): Int

    external fun replayLoad(path: String): Long
    external fun replayInfo(replayHandle: Long, info: LongArray): String?
    external fun replayFrame(replayHandle: Long, index: Int, meta: LongArray, excitation: FloatArray): Int
    external fun replayClose(replayHandle: Long)

    /** Cross-compiled native self-test (scheduler + .bactr round trip). "OK" or "FAIL: ...". */
    external fun selfTest(tmpDir: String): String
}
