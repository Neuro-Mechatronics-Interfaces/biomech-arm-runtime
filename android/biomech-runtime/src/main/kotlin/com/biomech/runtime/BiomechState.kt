package com.biomech.runtime

/**
 * A curated biomechanical state snapshot, decoded from one `pollInto` copy. All
 * arrays are freshly allocated per poll (value semantics safe for Compose/Flows);
 * site arrays are already filtered to the requested output profile.
 *
 * Units and reference frames follow docs/state_fields.md:
 *  - [qpos]/[qvel] generalized (MuJoCo joint order)
 *  - [ctrl] normalized excitation actually applied
 *  - [act] internal muscle activation state
 *  - [actuatorForce] scalar actuator force (N or N·m)
 *  - [sitePose] 7 doubles/site: px,py,pz, qw,qx,qy,qz (world)
 *  - [siteVel] 6 doubles/site: vx,vy,vz, wx,wy,wz (world)
 *  - [contactForce] 3 doubles/site: fx,fy,fz (world)
 *  - [afferentIa] group-Ia spindle firing rate (imp/s) per spindle muscle; NaN
 *    where the fusimotor mode is off (empty if the model has no muscle actuators)
 *  - [bodyPose] 7 doubles/body: px,py,pz, qw,qx,qy,qz (world), index-aligned to
 *    the manifest bodies list (body 0 = world). Compose with
 *    [BiomechRuntime.meshGeometry] to pose per-bone meshes.
 */
data class BiomechState(
    val flags: Int,
    val appliedSequence: Long,
    val inputSourceTimeNs: Long,
    val appliedWallNs: Long,
    val simTimeNs: Long,
    val simTimeS: Double,
    val producedWallNs: Long,
    val inputAgeNs: Long,
    val frameIndex: Long,
    val droppedInputCount: Long,
    val outputOverrunCount: Long,
    val deadlineMissCount: Long,
    val numericalWarningCount: Long,
    val writtenSiteCount: Int,
    val qpos: DoubleArray,
    val qvel: DoubleArray,
    val ctrl: FloatArray,
    val act: DoubleArray,
    val actuatorForce: DoubleArray,
    val qfrcActuator: DoubleArray,
    val tenLength: DoubleArray,
    val tenVelocity: DoubleArray,
    val sitePose: DoubleArray,
    val siteVel: DoubleArray,
    val contactForce: DoubleArray,
    val afferentIa: DoubleArray = DoubleArray(0),
    val bodyPose: DoubleArray = DoubleArray(0),
) {
    val isValid: Boolean get() = flags and FLAG_VALID != 0
    val isMissingInput: Boolean get() = flags and FLAG_MISSING_INPUT != 0
    val isDecaying: Boolean get() = flags and FLAG_DECAYING != 0
    val isNumericalWarn: Boolean get() = flags and FLAG_NUMERICAL_WARN != 0
    val isDiverged: Boolean get() = flags and FLAG_DIVERGED != 0

    /** True if any qpos/qvel value is non-finite (NaN/Inf) -- a divergence signal. */
    fun hasNonFiniteState(): Boolean =
        qpos.any { !it.isFinite() } || qvel.any { !it.isFinite() }

    companion object {
        const val FLAG_VALID = 1 shl 0
        const val FLAG_MISSING_INPUT = 1 shl 1
        const val FLAG_DECAYING = 1 shl 2
        const val FLAG_NUMERICAL_WARN = 1 shl 3
        const val FLAG_DIVERGED = 1 shl 4
    }

    // data class over arrays: identity-based equals/hashCode are fine here (each
    // poll yields a distinct snapshot); override only to silence the array warning.
    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}
