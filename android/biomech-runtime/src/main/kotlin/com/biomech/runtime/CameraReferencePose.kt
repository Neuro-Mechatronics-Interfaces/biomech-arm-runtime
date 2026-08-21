package com.biomech.runtime

/**
 * Caller-owned world poses evaluated from one arbitrary qpos candidate.
 *
 * The arrays are copied at construction and are never backed by native or poll
 * scratch storage. They use the same layouts as [BiomechState.sitePose] and
 * [BiomechState.bodyPose]: position followed by a WXYZ quaternion per entry.
 */
class CameraReferencePose internal constructor(
    qpos: DoubleArray,
    bodyPose: DoubleArray,
    sitePose: DoubleArray,
) {
    val qpos: DoubleArray = qpos.copyOf()
    val bodyPose: DoubleArray = bodyPose.copyOf()
    val sitePose: DoubleArray = sitePose.copyOf()
}
