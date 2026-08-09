package com.biomech.runtime

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** Pure-JVM tests for manifest decoding (no device / native library). */
class ManifestParserTest {

    private val runtimeManifest = """
        {
          "schema_version": 2,
          "model_id": "biomech-model",
          "mujoco_version": "3.2.6",
          "physics_timestep_s": 0.002,
          "activation_interval_s": 0.01,
          "substeps_per_frame": 5,
          "counts": {"nq":1,"nv":1,"nu":6,"na":6,"ntendon":6,"nsite":39,"nbody":3},
          "activation_channels": [
            {"index":0,"name":"TRIlong","minimum":0.001,"maximum":1,"is_muscle":true,"has_activation":true},
            {"index":1,"name":"TRIlat","minimum":0.001,"maximum":1,"is_muscle":true,"has_activation":true}
          ],
          "joints": [
            {"index":0,"name":"r_elbow_flex","type":3,"qposadr":0,"dofadr":0,"limited":true,"range":[0,2.27]}
          ],
          "bodies": [
            {"index":0,"name":"world","parent":0},
            {"index":1,"name":"humerus","parent":0},
            {"index":2,"name":"ulna","parent":1}
          ]
        }
    """.trimIndent()

    private val packageManifest = """
        {
          "model_id": "myoElbow",
          "model_hash": "9fc818540b5578eca7a4b4035c44879f4bac76911bcae92efde74976a444dbd0",
          "package": {"package_hash":"9fc818540b5578eca7a4b4035c44879f4bac76911bcae92efde74976a444dbd0"}
        }
    """.trimIndent()

    @Test
    fun parsesCountsAndChannels() {
        val info = ManifestParser.build(runtimeManifest, null)
        assertEquals(1, info.nq)
        assertEquals(6, info.nu)
        assertEquals(6, info.na)
        assertEquals(39, info.nsite)
        assertEquals(2, info.channelCount)
        assertEquals("TRIlong", info.channelNames[0])
        assertEquals(0.002, info.modelTimestepS, 1e-9)
        assertEquals(0.01, info.activationIntervalS, 1e-9)
        assertEquals(5, info.substepsPerFrame)
    }

    @Test
    fun mergesPackageIdentity() {
        val info = ManifestParser.build(runtimeManifest, packageManifest)
        assertEquals("myoElbow", info.modelId)
        assertTrue(info.packageHash.startsWith("9fc81854"))
    }

    @Test
    fun defaultProfileAlwaysAdvertised() {
        val info = ManifestParser.build(runtimeManifest, null)
        assertTrue(info.outputProfiles.contains(ManifestParser.DEFAULT_PROFILE))
    }

    @Test
    fun channelIndexLookup() {
        val info = ManifestParser.build(runtimeManifest, null)
        assertEquals(1, info.channelIndex("TRIlat"))
        assertEquals(-1, info.channelIndex("nope"))
    }

    @Test
    fun parsesBodiesAndResolvesByName() {
        val info = ManifestParser.build(runtimeManifest, null)
        assertEquals(3, info.nbody)
        assertEquals(3, info.bodies.size)
        assertEquals("world", info.bodies[0].name)
        assertEquals(0, info.bodies[0].index)
        val ulna = info.bodies[2]
        assertEquals("ulna", ulna.name)
        assertEquals(1, ulna.parent)
        assertEquals(2, info.bodyIndex("ulna"))
        assertEquals(-1, info.bodyIndex("nope"))
    }

    @Test
    fun parsesJointsAndResolvesByName() {
        val info = ManifestParser.build(runtimeManifest, null)
        assertEquals(1, info.joints.size)
        val j = info.joints[0]
        assertEquals("r_elbow_flex", j.name)
        assertEquals(JointInfo.TYPE_HINGE, j.type)
        assertTrue(j.isSingleDof)
        assertEquals(0, j.qposAdr)
        assertEquals(2.27, j.range[1], 1e-9)
        assertEquals(0, info.jointIndex("r_elbow_flex"))
        assertEquals(-1, info.jointIndex("nope"))
    }
}
