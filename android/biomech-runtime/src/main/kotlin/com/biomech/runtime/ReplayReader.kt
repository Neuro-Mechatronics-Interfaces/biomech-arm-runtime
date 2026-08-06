package com.biomech.runtime

/**
 * Reader for a `.bactr` activation recording, used to drive deterministic replay on
 * Android. Wraps a native [biomech::replay::RecordingReader]. The whole (small)
 * recording is parsed at [open]; [frame] then copies one decoded frame's excitation
 * into a caller-owned array, so the caller can drive lockstep
 * ([BiomechRuntime.stepFrame]) or real-time ([BiomechRuntime.submitActivationFrame])
 * replay while polling state.
 */
class ReplayReader private constructor(
    private var handle: Long,
    val modelId: String,
    val channelCount: Int,
    val frameCount: Int,
    val footerPresent: Boolean,
    val activationIntervalS: Double,
    /** Native `ReadStatus` ordinal: 0=Ok, 5=Truncated, 6=CrcMismatch (see header). */
    val readStatus: Int,
) : AutoCloseable {

    private val meta = LongArray(2)

    /** One decoded frame's identity + excitation (copied into a fresh array). */
    data class Frame(val sequence: Long, val sourceTimeNs: Long, val excitation: FloatArray) {
        override fun equals(other: Any?) = this === other
        override fun hashCode() = System.identityHashCode(this)
    }

    /** Copy frame [index] (0-based). Throws on out-of-range. */
    fun frame(index: Int): Frame {
        check(handle != 0L) { "ReplayReader is closed" }
        val exc = FloatArray(channelCount)
        val cc = NativeBridge.replayFrame(handle, index, meta, exc)
        require(cc >= 0) { "replay frame $index out of range (frameCount=$frameCount)" }
        return Frame(meta[0], meta[1], exc)
    }

    val isTruncated: Boolean get() = readStatus == READ_TRUNCATED
    val isCrcMismatch: Boolean get() = readStatus == READ_CRC_MISMATCH

    /**
     * Verify identity against a loaded model. Returns a list of human-readable
     * mismatch reasons (empty == compatible). Checks channel count, activation
     * interval, and (when the recording declares one) model id.
     */
    fun verifyAgainst(model: ModelInfo, intervalTolS: Double = 1e-6): List<String> = buildList {
        if (channelCount != 0 && channelCount != model.channelCount) {
            add("channel count ${channelCount} != model ${model.channelCount}")
        }
        if (activationIntervalS > 0.0 &&
            kotlin.math.abs(activationIntervalS - model.activationIntervalS) > intervalTolS
        ) {
            add("activation interval $activationIntervalS != model ${model.activationIntervalS}")
        }
        if (modelId.isNotEmpty() && model.modelId.isNotEmpty() && modelId != model.modelId) {
            add("model id '$modelId' != loaded '${model.modelId}'")
        }
    }

    override fun close() {
        val h = handle
        handle = 0L
        if (h != 0L) NativeBridge.replayClose(h)
    }

    companion object {
        private const val READ_TRUNCATED = 5
        private const val READ_CRC_MISMATCH = 6

        fun open(path: String): ReplayReader {
            val h = NativeBridge.replayLoad(path)
            if (h == 0L) {
                throw BiomechException(
                    BiomechException.Codes.SERIALIZE,
                    "failed to open .bactr recording: $path (bad magic/header/not found)",
                )
            }
            val info = LongArray(5)
            val modelId = NativeBridge.replayInfo(h, info) ?: ""
            return ReplayReader(
                handle = h,
                modelId = modelId,
                readStatus = info[0].toInt(),
                channelCount = info[1].toInt(),
                frameCount = info[2].toInt(),
                footerPresent = info[3] == 1L,
                activationIntervalS = Double.fromBits(info[4]),
            )
        }
    }
}
