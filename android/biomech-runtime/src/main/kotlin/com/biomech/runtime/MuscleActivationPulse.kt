package com.biomech.runtime

import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min

/**
 * Allocation-free per-channel excitation smoothing and onset-pulse state.
 *
 * The input is `ctrl`, the normalized neural/excitation drive, not
 * `actuatorForce` and not a claim of measured physiological activation. The
 * pulse is a bounded UI cue for positive onset; its progress is a normalized
 * animation phase and must not be presented as propagation velocity.
 */
class MuscleActivationPulseTracker(
    channelCount: Int,
    private val smoothingTauSeconds: Float = 0.040f,
    private val pulseDurationSeconds: Float = 0.180f,
    private val pulseDecayTauSeconds: Float = 0.120f,
    private val onsetThreshold: Float = 0.05f,
) {
    init {
        require(channelCount >= 0)
        require(smoothingTauSeconds > 0f && pulseDurationSeconds > 0f && pulseDecayTauSeconds > 0f)
        require(onsetThreshold >= 0f)
    }

    val smoothedExcitation = FloatArray(channelCount)
    val pulseIntensity = FloatArray(channelCount)
    val pulseProgress = FloatArray(channelCount)

    private val previousInput = FloatArray(channelCount)
    private val pulseAge = FloatArray(channelCount) { pulseDurationSeconds }

    /** Advance state using a bounded elapsed time and return reusable output arrays. */
    fun update(ctrl: FloatArray, deltaSeconds: Float): MuscleActivationPulseTracker {
        require(ctrl.size == smoothedExcitation.size) { "ctrl length must equal channelCount" }
        val dt = deltaSeconds.coerceIn(0f, 0.25f)
        val smoothAlpha = (1f - exp((-dt / smoothingTauSeconds).toDouble()).toFloat()).coerceIn(0f, 1f)
        val pulseDecay = exp((-dt / pulseDecayTauSeconds).toDouble()).toFloat().coerceIn(0f, 1f)
        for (i in ctrl.indices) {
            val input = ctrl[i].coerceIn(0f, 1f)
            val rise = input - previousInput[i]
            smoothedExcitation[i] += (input - smoothedExcitation[i]) * smoothAlpha
            pulseIntensity[i] = (pulseIntensity[i] * pulseDecay).coerceIn(0f, 1f)
            pulseAge[i] = min(pulseDurationSeconds, pulseAge[i] + dt)
            if (rise > onsetThreshold && input > onsetThreshold) {
                pulseIntensity[i] = max(pulseIntensity[i], min(1f, rise / onsetThreshold))
                pulseAge[i] = 0f
            }
            pulseProgress[i] = (pulseAge[i] / pulseDurationSeconds).coerceIn(0f, 1f)
            previousInput[i] = input
        }
        return this
    }

    fun reset() {
        smoothedExcitation.fill(0f)
        pulseIntensity.fill(0f)
        pulseProgress.fill(1f)
        previousInput.fill(0f)
        pulseAge.fill(pulseDurationSeconds)
    }
}

