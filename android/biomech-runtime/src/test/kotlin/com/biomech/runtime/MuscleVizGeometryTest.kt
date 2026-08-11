package com.biomech.runtime

import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class MuscleVizGeometryTest {
    @Test
    fun bodyLocalPointTransformsWithBodyPose() {
        val half = sqrt(0.5)
        val point = MuscleVizPoint(2, 2, 0, 4, floatArrayOf(1f, 0f, 0f))
        val world = point.toWorld(doubleArrayOf(1.0, 2.0, 3.0, half, 0.0, 0.0, half))
        assertEquals(1.0f, world[0], 1e-5f)
        assertEquals(3.0f, world[1], 1e-5f)
        assertEquals(3.0f, world[2], 1e-5f)
    }

    @Test
    fun parserMapsGeometryByChannelAndValidatesFingerprint() {
        val json = """
            {"schema_version":4,"counts":{"nq":1,"nv":1,"nu":2,"na":0,"nsite":0,"ntendon":1,"nbody":2},
             "activation_channels":[{"index":0,"name":"A"},{"index":1,"name":"B"}],
             "muscle_viz_geometry":{"schema_version":1,"channel_fingerprint":"abc",
               "geometries":[{"channel_index":1,"tendon_index":0,"provenance_flags":1,
                 "points":[{"body_index":1,"kind":0,"source_type":0,"source_index":2,"local_pos":[0,0,0]},
                           {"body_index":1,"kind":1,"source_type":0,"source_index":3,"local_pos":[1,0,0]}]}]}}
        """.trimIndent()
        val info = ManifestParser.build(json, json)
        assertEquals("abc", info.channelFingerprint)
        assertEquals(1, info.muscleVizGeometry.single().channelIndex)
        assertEquals(2, info.muscleVizGeometry.single().points.size)
    }

    @Test(expected = IllegalArgumentException::class)
    fun parserRejectsPackageFingerprintMismatch() {
        val runtime = """{"counts":{"nu":1},"activation_channels":[{"index":0,"name":"A"}],"muscle_viz_geometry":{"channel_fingerprint":"runtime","geometries":[]}}"""
        val pkg = """{"muscle_viz_geometry":{"channel_fingerprint":"package"}}"""
        ManifestParser.build(runtime, pkg)
    }

    @Test
    fun pulseOnsetIsBoundedAndDecays() {
        val tracker = MuscleActivationPulseTracker(1)
        tracker.update(floatArrayOf(0f), 0.01f)
        tracker.update(floatArrayOf(0.8f), 0.01f)
        assertTrue(tracker.smoothedExcitation[0] in 0f..1f)
        assertTrue(tracker.pulseIntensity[0] in 0f..1f)
        assertEquals(0f, tracker.pulseProgress[0], 1e-6f)
        repeat(40) { tracker.update(floatArrayOf(0.8f), 0.01f) }
        assertTrue(tracker.pulseIntensity[0] < 0.1f)
        assertTrue(tracker.pulseProgress[0] > 0.9f)
    }
}

