package com.biomech.runtime

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** Pure-JVM tests for the value types' decoding logic. */
class ResultAndStateTest {

    @Test
    fun submitResultMapping() {
        assertEquals(SubmitResult.ACCEPTED, SubmitResult.fromStatus(0))
        assertEquals(SubmitResult.STALE, SubmitResult.fromStatus(BiomechException.Codes.STALE_FRAME))
        assertEquals(SubmitResult.CHANNEL_MISMATCH, SubmitResult.fromStatus(BiomechException.Codes.CHANNEL_MISMATCH))
        assertEquals(SubmitResult.INVALID, SubmitResult.fromStatus(-999))
        assertTrue(SubmitResult.ACCEPTED.accepted)
        assertFalse(SubmitResult.STALE.accepted)
    }

    @Test
    fun stateFlagDecoding() {
        val st = state(BiomechState.FLAG_VALID or BiomechState.FLAG_MISSING_INPUT or BiomechState.FLAG_DECAYING)
        assertTrue(st.isValid)
        assertTrue(st.isMissingInput)
        assertTrue(st.isDecaying)
        assertFalse(st.isDiverged)
    }

    @Test
    fun nonFiniteDetection() {
        val bad = state(BiomechState.FLAG_VALID, qpos = doubleArrayOf(1.0, Double.NaN))
        assertTrue(bad.hasNonFiniteState())
        val good = state(BiomechState.FLAG_VALID, qpos = doubleArrayOf(1.0, 2.0))
        assertFalse(good.hasNonFiniteState())
    }

    private fun state(flags: Int, qpos: DoubleArray = DoubleArray(0)) = BiomechState(
        flags = flags, appliedSequence = 0, inputSourceTimeNs = 0, appliedWallNs = 0,
        simTimeNs = 0, simTimeS = 0.0, producedWallNs = 0, inputAgeNs = 0, frameIndex = 0,
        droppedInputCount = 0, outputOverrunCount = 0, deadlineMissCount = 0,
        numericalWarningCount = 0, writtenSiteCount = 0, qpos = qpos, qvel = DoubleArray(0),
        ctrl = FloatArray(0), act = DoubleArray(0), actuatorForce = DoubleArray(0),
        qfrcActuator = DoubleArray(0), tenLength = DoubleArray(0), tenVelocity = DoubleArray(0),
        sitePose = DoubleArray(0), siteVel = DoubleArray(0), contactForce = DoubleArray(0),
    )
}
