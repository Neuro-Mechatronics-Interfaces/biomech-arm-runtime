package com.biomech.runtime

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/** Pure-JVM ABI-value and lifecycle/validation tests; no native library is loaded. */
class CmcTrajectoryTest {
    @Test
    fun segmentationNativeValuesMatchCAbi() {
        assertEquals(0, SegmentationMode.NONE.nativeValue)
        assertEquals(1, SegmentationMode.CALLER.nativeValue)
        assertEquals(2, SegmentationMode.RUNTIME.nativeValue)
    }

    @Test
    fun inputAcceptsCompleteTwoMovementPartition() {
        val input = CmcTrajectoryInput(
            qposFrames = doubleArrayOf(0.0, 0.2, 0.4, 0.4, 0.7, 1.0),
            timestampsNs = longArrayOf(0, 10, 20, 30, 40, 50),
            subMovements = listOf(SubMovement(0, 2), SubMovement(3, 5)),
        )
        input.validate(nq = 1, nv = 1)
        CmcOptions(segmentationMode = SegmentationMode.CALLER).validate(input, nv = 1, nu = 6)
        assertEquals(6, input.frameCount)
    }

    @Test
    fun malformedTimelineAndMissingCallerSegmentsAreRejected() {
        val mixedTime = CmcTrajectoryInput(
            qposFrames = doubleArrayOf(0.0, 0.1, 0.2),
            timestampsNs = longArrayOf(10, 10, 20),
        )
        assertThrows(IllegalArgumentException::class.java) { mixedTime.validate(1, 1) }

        val valid = CmcTrajectoryInput(
            qposFrames = doubleArrayOf(0.0, 0.1, 0.2),
            timestampsNs = longArrayOf(0, 10, 20),
        )
        valid.validate(1, 1)
        assertThrows(IllegalArgumentException::class.java) {
            CmcOptions(segmentationMode = SegmentationMode.CALLER).validate(valid, 1, 6)
        }
    }

    @Test
    fun bestEffortResultRetainsTimelineAndInfeasibleStatus() {
        val result = CmcTrajectoryResult(
            activation = FloatArray(18),
            frameTimeNs = longArrayOf(100, 110, 120),
            trackingResidual = doubleArrayOf(0.0, 0.01, 0.02),
            diagnostics = CmcDiagnostics(
                frameCount = 3, actuatorCount = 6, subMovementCount = 1,
                infeasibleFrameCount = 1, saturatedActuatorCount = 2,
                analysisLookaheadFrames = 2, trackingResidualRms = 0.013,
                firstInputTimeNs = 100, lastInputTimeNs = 120,
                analysisLatencyNs = 20, modelGeneration = 4,
            ),
            status = BiomechException.Codes.INFEASIBLE,
        )
        assertFalse(result.isFeasible)
        assertEquals(100L, result.frameTimeNs.first())
        assertEquals(120L, result.frameTimeNs.last())
        assertTrue(result.diagnostics.analysisLookaheadFrames > 0)
    }
}
