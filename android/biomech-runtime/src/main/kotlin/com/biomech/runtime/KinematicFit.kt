package com.biomech.runtime

/**
 * Value types for the external kinematic fit (ABI minor 7): registering the model
 * to external kinematic evidence (camera hand/arm landmarks, a mocap rig, or any
 * source that can report where named model sites/bodies are). Deliberately free of
 * any tracker-specific vocabulary -- the runtime only ever learns which manifest
 * site/body each point observes, never what produced it.
 *
 * Resolve observation ids against [ModelInfo.bodies] / [ModelInfo.joints] and the
 * manifest `sites` list (see [BiomechRuntime.fitObservations]).
 */

/** The coordinate space of an observation batch (all points share one space). */
enum class ObservationSpace(val nativeValue: Int) {
    /**
     * 2D image points in PIXELS. Origin at the top-left, +u right, +v DOWN. Requires
     * [CameraMetadata]; each point is compared to the pinhole projection of the model
     * site/body. Only x (u) and y (v) of [KinematicObservation.point] are read.
     */
    IMAGE_2D(0),

    /**
     * 3D world points in METRES, in the same right-handed world frame as
     * [BiomechState.bodyPose] / site poses. Compared directly to the model world
     * position; camera metadata is ignored.
     */
    WORLD_3D(1),
}

/** Whether an observation names a model site or a model body. */
enum class ObservationTarget(val nativeValue: Int) {
    SITE(0), // targetId is a manifest `sites` index
    BODY(1), // targetId is a manifest `bodies` index ([ModelInfo.bodies])
}

/**
 * What [BiomechRuntime.applyFitCandidate] does with a candidate whose fit saturated
 * a joint limit ([FitDiagnostics.clampedJointCount] > 0). The candidate qpos is
 * always within the model joint limits regardless; [REJECT] additionally refuses
 * one that hit a limit (the observations implied an out-of-range posture).
 */
enum class JointLimitPolicy(val nativeValue: Int) {
    CLAMP(0),  // default: apply the limit-respecting candidate as-is
    REJECT(1), // refuse a candidate that saturated any joint limit
}

/**
 * One external observation of a single model site/body.
 *
 * @param target whether [targetId] names a site or a body.
 * @param targetId manifest site or body index (see [target]).
 * @param point observed coordinates. IMAGE_2D: (u, v, unused) in pixels. WORLD_3D:
 *        (x, y, z) in metres, world frame. Must be finite in the active components.
 * @param confidence detection confidence, normally in [0,1]. A value <= 0 is counted
 *        but contributes nothing to the fit; larger weights the point more heavily.
 */
data class KinematicObservation(
    val target: ObservationTarget,
    val targetId: Int,
    val point: FloatArray,
    val confidence: Float = 1.0f,
) {
    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}

/**
 * Pinhole camera metadata for an [ObservationSpace.IMAGE_2D] batch. Defines the
 * world->pixels transform. Intrinsics are the standard pinhole parameters in pixels.
 * Extrinsics give the WORLD -> CAMERA rigid transform: for a world point Xw the
 * camera-frame point is Xc = R([camFromWorldQuatWxyz]) * Xw + [camFromWorldPos],
 * camera looking down +Z_cam (OpenCV); a point projects only when Xc.z > 0:
 * `u = fx*Xc.x/Xc.z + cx`, `v = fy*Xc.y/Xc.z + cy`.
 *
 * @param camFromWorldQuatWxyz world->camera rotation quaternion (w,x,y,z); need not
 *        be normalized.
 * @param camFromWorldPos world->camera translation, metres, length 3.
 */
data class CameraMetadata(
    val fx: Double,
    val fy: Double,
    val cx: Double,
    val cy: Double,
    val camFromWorldQuatWxyz: DoubleArray,
    val camFromWorldPos: DoubleArray,
    val imageWidth: Int = 0,
    val imageHeight: Int = 0,
) {
    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}

/** Tuning for the bounded Gauss-Newton solve. Every 0/absent value takes its default. */
data class FitOptions(
    val maxIterations: Int = 0,      // 0 => native default (16)
    val damping: Double = 0.0,       // 0 => native default (1e-3)
    val convergenceEps: Double = 0.0, // 0 => native default (1e-6)
)

/**
 * Diagnostics returned with a [FitCandidate]. Residuals are in the batch's native
 * units (PIXELS for IMAGE_2D, METRES for WORLD_3D), confidence-weighted RMS across
 * all matched points, so `residualRmsBefore - residualRmsAfter` is the fit's
 * improvement.
 *
 * @param clampedJointCount limited joints the fit held at a range endpoint (a
 *        [JointLimitPolicy.REJECT] apply refuses a candidate with this > 0).
 * @param modelGeneration the runtime generation this candidate is bound to; a reset
 *        or restore advances it and makes the candidate stale.
 */
data class FitDiagnostics(
    val space: ObservationSpace,
    val observationCount: Int,
    val matchedCount: Int,
    val rejectedCount: Int,
    val iterations: Int,
    val clampedJointCount: Int,
    val converged: Boolean,
    val residualRmsBefore: Double,
    val residualRmsAfter: Double,
    val maxAbsDq: Double,
    val captureTimeNs: Long,
    val baseSimTimeNs: Long,
    val modelGeneration: Long,
)

/**
 * An owned, inspectable fit candidate produced by [BiomechRuntime.fitObservations].
 * It carries the proposed generalized position ([qpos]) and [diagnostics] and holds
 * a native handle bound to the producing runtime and its model generation.
 *
 * Inspect it, then hand it to [BiomechRuntime.applyFitCandidate] to stage it for the
 * next 100 Hz simulation boundary. Applying does not consume the Kotlin object, but
 * a second apply of the same candidate is rejected natively. Always [close] a
 * candidate when done to free its native storage; a candidate may be closed
 * immediately after a successful apply (the runtime has copied its qpos by then).
 * This object is NOT thread-safe; use one candidate from one thread.
 */
class FitCandidate internal constructor(
    internal var nativePtr: Long,
    val qpos: DoubleArray,
    val diagnostics: FitDiagnostics,
) : AutoCloseable {
    @Volatile private var closed = false

    val isOpen: Boolean get() = !closed && nativePtr != 0L

    override fun close() {
        if (closed) return
        closed = true
        val p = nativePtr
        nativePtr = 0L
        if (p != 0L) NativeBridge.fitCandidateDestroy(p)
    }
}
