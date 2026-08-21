package com.biomech.runtime

import org.junit.Assert.assertArrayEquals
import org.junit.Test

class CameraReferencePoseTest {
    @Test
    fun poseCopiesCandidateAndScratchArrays() {
        val qpos = doubleArrayOf(0.1, 0.2)
        val body = doubleArrayOf(1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0)
        val site = doubleArrayOf(4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0)
        val pose = CameraReferencePose(qpos, body, site)

        qpos[0] = 9.0
        body[0] = 9.0
        site[0] = 9.0

        assertArrayEquals(doubleArrayOf(0.1, 0.2), pose.qpos, 0.0)
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0), pose.bodyPose, 0.0)
        assertArrayEquals(doubleArrayOf(4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0), pose.sitePose, 0.0)
    }
}
