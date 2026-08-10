package com.biomech.runtime

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pure-JVM tests for the external-kinematic-fit value types (ABI minor 7). These do
 * NOT load the native library: they pin the enum native values to the C ABI's fixed
 * integers (so a silent divergence from biomech_api.h is caught) and check the
 * candidate lifecycle logic that does not require a native handle.
 */
class KinematicFitTest {

    @Test
    fun enumNativeValuesMatchCAbi() {
        // BioObservationSpace
        assertEquals(0, ObservationSpace.IMAGE_2D.nativeValue)
        assertEquals(1, ObservationSpace.WORLD_3D.nativeValue)
        // BioObservationTarget
        assertEquals(0, ObservationTarget.SITE.nativeValue)
        assertEquals(1, ObservationTarget.BODY.nativeValue)
        // BioFitJointLimitPolicy
        assertEquals(0, JointLimitPolicy.CLAMP.nativeValue)
        assertEquals(1, JointLimitPolicy.REJECT.nativeValue)
    }

    @Test
    fun closedCandidateIsNotOpenAndCloseIsSafe() {
        // nativePtr 0 => never opens; close() must not touch the native bridge.
        val diag = FitDiagnostics(
            space = ObservationSpace.WORLD_3D, observationCount = 3, matchedCount = 3,
            rejectedCount = 0, iterations = 4, clampedJointCount = 0, converged = true,
            residualRmsBefore = 0.02, residualRmsAfter = 0.001, maxAbsDq = 0.05,
            captureTimeNs = 42, baseSimTimeNs = 0, modelGeneration = 1,
        )
        val c = FitCandidate(0L, DoubleArray(3), diag)
        assertFalse(c.isOpen)
        c.close() // must be a no-op (guarded on nativePtr != 0), no native load
        assertFalse(c.isOpen)
    }

    @Test
    fun diagnosticsCarryImprovementAndBinding() {
        val diag = FitDiagnostics(
            space = ObservationSpace.IMAGE_2D, observationCount = 5, matchedCount = 4,
            rejectedCount = 1, iterations = 8, clampedJointCount = 2, converged = false,
            residualRmsBefore = 12.0, residualRmsAfter = 3.5, maxAbsDq = 0.4,
            captureTimeNs = 100, baseSimTimeNs = 200, modelGeneration = 7,
        )
        assertTrue("fit improved the residual", diag.residualRmsAfter < diag.residualRmsBefore)
        assertEquals(1, diag.rejectedCount)
        assertEquals(2, diag.clampedJointCount)
        assertEquals(7L, diag.modelGeneration)
    }
}
