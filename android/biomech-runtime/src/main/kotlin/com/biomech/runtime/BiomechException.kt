package com.biomech.runtime

/**
 * Stable exception thrown by [BiomechRuntime] for native failures that are not
 * part of normal flow (model load failure, ABI mismatch, serialization failure,
 * use-after-close). Recoverable per-frame conditions (a stale activation frame, no
 * state yet) are returned as [SubmitResult] / nullable poll results, never thrown.
 *
 * [status] is the underlying `BioStatus` code from the C ABI (negative), or one of
 * the [Codes] constants for wrapper-level failures.
 */
class BiomechException(
    val status: Int,
    message: String,
) : RuntimeException(message) {
    object Codes {
        // Mirror of the negative BioStatus codes in include/biomech/biomech_api.h.
        const val INVALID_ARGUMENT = -1
        const val ABI_MISMATCH = -2
        const val MODEL_LOAD = -3
        const val MANIFEST_TRUNCATED = -4
        const val CHANNEL_MISMATCH = -5
        const val STALE_FRAME = -6
        const val NO_STATE = -7
        const val SERIALIZE = -8
        const val NUMERICAL = -9
        const val NOT_RUNNING = -10
        const val INTERNAL = -11
        const val INFEASIBLE = -12 // inverse/CMC solve: unreachable (best effort written)

        // Wrapper-level (Kotlin) failures that never originate in the C ABI.
        const val CLOSED = -100
        const val ASSET_HASH_MISMATCH = -101
        const val ASSET_INCOMPLETE = -102
    }
}
