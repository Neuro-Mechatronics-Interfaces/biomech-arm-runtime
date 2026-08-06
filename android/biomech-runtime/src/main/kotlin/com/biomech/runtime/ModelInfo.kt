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
) {
    val channelCount: Int get() = channels.size
    val channelNames: List<String> get() = channels.map { it.name }
    val channelRanges: List<ClosedFloatingPointRange<Double>> get() =
        channels.map { it.minimum..it.maximum }

    /** Index of a channel by manifest name, or -1 if absent. */
    fun channelIndex(name: String): Int = channels.indexOfFirst { it.name == name }
}
