package com.biomech.runtime

/** A stable body-local point exported from a spatial tendon path. */
data class MuscleVizPoint(
    val bodyIndex: Int,
    val kind: Int,
    val sourceType: Int,
    val sourceIndex: Int,
    val localPosition: FloatArray,
) {
    init {
        require(localPosition.size == 3) { "localPosition must have 3 values" }
    }
}

/** One activation-channel-to-tendon visualization path. */
data class MuscleVizGeometry(
    val channelIndex: Int,
    val tendonIndex: Int,
    val provenanceFlags: Int,
    val points: List<MuscleVizPoint>,
)

/**
 * Compose a body-local visualization point with one world-frame body pose.
 * [bodyPose] is the seven-value `(px, py, pz, qw, qx, qy, qz)` entry used by
 * [BiomechState.bodyPose]. The calculation is allocation-free for callers that
 * provide [out].
 */
fun MuscleVizPoint.toWorld(bodyPose: DoubleArray, out: FloatArray = FloatArray(3)): FloatArray {
    require(out.size >= 3) { "out must have 3 values" }
    require(bodyPose.size >= 7) { "bodyPose must have 7 values" }
    val x = localPosition[0].toDouble()
    val y = localPosition[1].toDouble()
    val z = localPosition[2].toDouble()
    val qw = bodyPose[3]
    val qx = bodyPose[4]
    val qy = bodyPose[5]
    val qz = bodyPose[6]
    // q * v * conjugate(q), expanded to avoid temporary quaternion objects.
    val tx = 2.0 * (qy * z - qz * y)
    val ty = 2.0 * (qz * x - qx * z)
    val tz = 2.0 * (qx * y - qy * x)
    out[0] = (x + qw * tx + (qy * tz - qz * ty) + bodyPose[0]).toFloat()
    out[1] = (y + qw * ty + (qz * tx - qx * tz) + bodyPose[1]).toFloat()
    out[2] = (z + qw * tz + (qx * ty - qy * tx) + bodyPose[2]).toFloat()
    return out
}

internal const val MUSCLE_VIZ_PROVENANCE_SITE = 1
internal const val MUSCLE_VIZ_PROVENANCE_WRAP_GEOM = 2
internal const val MUSCLE_VIZ_MAX_POINTS_PER_PATH = 64
