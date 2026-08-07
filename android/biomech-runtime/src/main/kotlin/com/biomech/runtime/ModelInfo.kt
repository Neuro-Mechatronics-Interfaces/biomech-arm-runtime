package com.biomech.runtime

/** One activation channel (MuJoCo actuator), resolved once at load. */
data class ActivationChannel(
    val index: Int,
    val name: String,
    val minimum: Double,
    val maximum: Double,
    val isMuscle: Boolean,
    val hasActivation: Boolean,
)

/**
 * One model joint, resolved once at load (ABI minor 4 surface of the manifest
 * `joints` list). Used to build inverse-activation joint targets by name.
 *
 * @param index MuJoCo joint id — the value to pass in `jointIndex` to
 *        [BiomechRuntime.inverseActivationForJoints].
 * @param type MuJoCo `mjtJoint` code (0 free, 1 ball, 2 slide, 3 hinge). Only
 *        single-DOF slide/hinge joints are valid inverse-activation targets.
 * @param qposAdr first `qpos` address of this joint (index into a qpos vector).
 * @param dofAdr first `qvel`/`dof` address of this joint.
 * @param limited whether the joint has a finite range.
 * @param range `[lo, hi]` joint limits (radians for hinge, metres for slide);
 *        meaningful only when [limited]. Normalized joint targets map [0,1] across it.
 */
data class JointInfo(
    val index: Int,
    val name: String,
    val type: Int,
    val qposAdr: Int,
    val dofAdr: Int,
    val limited: Boolean,
    val range: DoubleArray,
) {
    val isSingleDof: Boolean get() = type == TYPE_HINGE || type == TYPE_SLIDE

    companion object {
        const val TYPE_FREE = 0
        const val TYPE_BALL = 1
        const val TYPE_SLIDE = 2
        const val TYPE_HINGE = 3
    }
}

/**
 * Immutable description of a loaded model, assembled from the runtime manifest
 * (authoritative counts + channels, produced by `bio_get_manifest`) and the
 * package manifest (model id, package hash, output-profile names).
 *
 * Channel ordering here IS the ordering the runtime expects for every activation
 * frame: `activation[i]` drives `channels[i]`.
 */
data class ModelInfo(
    val modelId: String,
    val packageHash: String,
    val mujocoVersion: String,
    val nq: Int,
    val nv: Int,
    val nu: Int,
    val na: Int,
    val nsite: Int,
    val ntendon: Int,
    val nspindle: Int,
    val fusimotorMode: Int,
    val modelTimestepS: Double,
    val activationIntervalS: Double,
    val substepsPerFrame: Int,
    val channels: List<ActivationChannel>,
    val outputProfiles: List<String>,
    /** Model joints (manifest `joints` list), for building inverse-activation targets. */
    val joints: List<JointInfo> = emptyList(),
) {
    val channelCount: Int get() = channels.size
    val channelNames: List<String> get() = channels.map { it.name }
    val channelRanges: List<ClosedFloatingPointRange<Double>> get() =
        channels.map { it.minimum..it.maximum }

    /** Index of a channel by manifest name, or -1 if absent. */
    fun channelIndex(name: String): Int = channels.indexOfFirst { it.name == name }

    /**
     * MuJoCo joint id for a manifest joint name, or -1 if absent. Pass the result
     * in the `jointIndex` array to [BiomechRuntime.inverseActivationForJoints].
     */
    fun jointIndex(name: String): Int = joints.firstOrNull { it.name == name }?.index ?: -1
}
