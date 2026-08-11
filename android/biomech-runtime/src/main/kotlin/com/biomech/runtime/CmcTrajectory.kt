package com.biomech.runtime

/** Sub-movement decomposition mode; native values are frozen by ABI minor 8. */
enum class SegmentationMode(val nativeValue: Int) {
    NONE(0),
    CALLER(1),
    RUNTIME(2),
}

/** Inclusive frame range for one caller-supplied sub-movement. */
data class SubMovement(val startFrame: Int, val endFrame: Int) {
    init {
        require(startFrame >= 0) { "startFrame must be non-negative" }
        require(endFrame >= startFrame) { "endFrame must be >= startFrame" }
    }
}

/**
 * Dependency-light, timestamped kinematic history for CMC analysis. Arrays are
 * flattened row-major: qpos is `frameCount*nq`, optional qvel/qacc are
 * `frameCount*nv`. The runtime copies them during the call and retains nothing.
 */
data class CmcTrajectoryInput(
    val qposFrames: DoubleArray,
    val timestampsNs: LongArray,
    val qvelFrames: DoubleArray? = null,
    val qaccFrames: DoubleArray? = null,
    val subMovements: List<SubMovement> = emptyList(),
) {
    val frameCount: Int get() = timestampsNs.size

    internal fun validate(nq: Int, nv: Int) {
        require(frameCount in 3..4096) { "CMC trajectory requires 3..4096 frames" }
        require(qposFrames.size.toLong() == frameCount.toLong() * nq) {
            "qposFrames length ${qposFrames.size} != frameCount*nq ${frameCount * nq}"
        }
        require(qvelFrames == null || qvelFrames.size.toLong() == frameCount.toLong() * nv) {
            "qvelFrames length must equal frameCount*nv"
        }
        require(qaccFrames == null || qaccFrames.size.toLong() == frameCount.toLong() * nv) {
            "qaccFrames length must equal frameCount*nv"
        }
        require(qposFrames.all { it.isFinite() }) { "qposFrames must be finite" }
        require(qvelFrames?.all { it.isFinite() } != false) { "qvelFrames must be finite" }
        require(qaccFrames?.all { it.isFinite() } != false) { "qaccFrames must be finite" }
        for (i in 1 until frameCount) {
            require(timestampsNs[i] > timestampsNs[i - 1]) {
                "timestampsNs must be strictly increasing"
            }
            val intervalNs = timestampsNs[i].toDouble() - timestampsNs[i - 1].toDouble()
            require(intervalNs <= 1_000_000_000.0) {
                "adjacent CMC frames must be no more than 1 second apart"
            }
        }
        if (subMovements.isNotEmpty()) {
            var expected = 0
            subMovements.forEachIndexed { index, segment ->
                require(segment.startFrame == expected) {
                    "subMovement $index must start at $expected"
                }
                require(segment.endFrame < frameCount) { "subMovement $index exceeds frameCount" }
                expected = segment.endFrame + 1
            }
            require(expected == frameCount) { "subMovements must cover every frame exactly once" }
        }
    }

    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}

/**
 * CMC tuning. The short local-polynomial window intentionally preserves braking
 * deceleration; increasing it suppresses noise but can erase the antagonist burst.
 * [coContractionPrior] adds a caller-requested simultaneous baseline and must not be
 * interpreted as kinematically observed physiological ground truth.
 */
data class CmcOptions(
    val smoothingWindow: Int = 5,
    val polynomialOrder: Int = 3,
    val segmentationMode: SegmentationMode = SegmentationMode.RUNTIME,
    val kp: Double = 100.0,
    val kv: Double = 20.0,
    val activationWeights: FloatArray? = null,
    val constrainedDofs: BooleanArray? = null,
    val coContractionPrior: Double = 0.0,
    val activationSubsteps: Int = 8,
    val minSegmentFrames: Int = 3,
    val speedMinimaThreshold: Double = 0.12,
) {
    internal fun validate(input: CmcTrajectoryInput, nv: Int, nu: Int) {
        require(smoothingWindow in 3..15) { "smoothingWindow must be in 3..15" }
        require(polynomialOrder in 2..5 && polynomialOrder < smoothingWindow) {
            "polynomialOrder must be in 2..5 and smaller than smoothingWindow"
        }
        require(kp.isFinite() && kp > 0.0 && kv.isFinite() && kv > 0.0) {
            "kp and kv must be finite and positive"
        }
        require(activationWeights == null || activationWeights.size == nu) {
            "activationWeights length must equal channelCount $nu"
        }
        require(activationWeights?.all { it.isFinite() && it > 0f } != false) {
            "activationWeights must be finite and positive"
        }
        require(constrainedDofs == null || constrainedDofs.size == nv) {
            "constrainedDofs length must equal nv $nv"
        }
        require(coContractionPrior.isFinite() && coContractionPrior >= 0.0 &&
            coContractionPrior < 1.0) { "coContractionPrior must be in [0,1)" }
        require(activationSubsteps in 1..128) { "activationSubsteps must be in 1..128" }
        require(minSegmentFrames >= 2) { "minSegmentFrames must be at least 2" }
        require(speedMinimaThreshold.isFinite() && speedMinimaThreshold > 0.0 &&
            speedMinimaThreshold <= 1.0) {
            "speedMinimaThreshold must be in (0,1]"
        }
        require(segmentationMode != SegmentationMode.CALLER || input.subMovements.isNotEmpty()) {
            "CALLER segmentation requires subMovements"
        }
    }

    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}

data class CmcDiagnostics(
    val frameCount: Int,
    val actuatorCount: Int,
    val subMovementCount: Int,
    val infeasibleFrameCount: Int,
    val saturatedActuatorCount: Int,
    val analysisLookaheadFrames: Int,
    val trackingResidualRms: Double,
    val firstInputTimeNs: Long,
    val lastInputTimeNs: Long,
    val analysisLatencyNs: Long,
    val modelGeneration: Long,
)

/** Best-effort output. [status] may be `-12` (INFEASIBLE); arrays remain valid. */
data class CmcTrajectoryResult(
    val activation: FloatArray,
    val frameTimeNs: LongArray,
    val trackingResidual: DoubleArray,
    val diagnostics: CmcDiagnostics,
    val status: Int,
) {
    val isFeasible: Boolean get() = status == 0

    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}
