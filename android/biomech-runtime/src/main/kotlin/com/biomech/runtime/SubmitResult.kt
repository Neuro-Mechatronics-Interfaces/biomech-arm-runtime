package com.biomech.runtime

/**
 * Outcome of [BiomechRuntime.submitActivationFrame]. Submission is non-blocking and
 * lock-free; a rejected frame is a normal, expected condition (freshest-wins
 * transport), so it is a return value rather than an exception.
 */
enum class SubmitResult(val status: Int) {
    /** Frame enqueued for the simulation thread. */
    ACCEPTED(0),

    /** Dropped: sequence not increasing, or older than the stale threshold. */
    STALE(BiomechException.Codes.STALE_FRAME),

    /** Dropped: activation channel count did not match the model. */
    CHANNEL_MISMATCH(BiomechException.Codes.CHANNEL_MISMATCH),

    /** Rejected: bad argument (e.g. runtime closed, null/short array). */
    INVALID(BiomechException.Codes.INVALID_ARGUMENT);

    val accepted: Boolean get() = this == ACCEPTED

    companion object {
        fun fromStatus(status: Int): SubmitResult = when (status) {
            0 -> ACCEPTED
            BiomechException.Codes.STALE_FRAME -> STALE
            BiomechException.Codes.CHANNEL_MISMATCH -> CHANNEL_MISMATCH
            else -> INVALID
        }
    }
}
