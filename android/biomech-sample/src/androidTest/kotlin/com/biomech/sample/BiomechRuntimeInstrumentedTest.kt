package com.biomech.sample

import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import com.biomech.runtime.BiomechRuntime
import com.biomech.runtime.ModelAssets
import com.biomech.runtime.ReplayReader
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import java.io.File

/**
 * End-to-end device test: extract + verify myoElbow assets, load, step, poll,
 * reset, save/restore, and run lockstep replay of the bundled .bactr fixture.
 * Requires the sample's staged model assets (myoElbow) + fixture.
 */
@RunWith(AndroidJUnit4::class)
class BiomechRuntimeInstrumentedTest {

    private val ctx get() = InstrumentationRegistry.getInstrumentation().targetContext
    private lateinit var rt: BiomechRuntime

    @Before fun setUp() { rt = BiomechRuntime() }
    @After fun tearDown() { rt.close() }

    private fun loadElbow(startRunning: Boolean): com.biomech.runtime.ModelInfo {
        val extracted = ModelAssets.ensureExtracted(ctx, "myoElbow", verifyAllHashes = true)
        assertTrue(extracted.modelXml.isFile)
        return rt.load(extracted.packageDir.absolutePath, startRunning = startRunning)
    }

    @Test
    fun loadReportsExpectedCounts() {
        val info = loadElbow(startRunning = false)
        assertEquals("myoElbow", info.modelId)
        assertEquals(1, info.nq); assertEquals(1, info.nv)
        assertEquals(6, info.nu); assertEquals(6, info.na)
        assertEquals(6, info.channelCount)
        assertTrue(info.packageHash.isNotEmpty())
    }

    @Test
    fun stepsHundredFramesFinite() {
        val info = loadElbow(startRunning = false)
        val exc = FloatArray(info.nu) { 0.05f }
        var st = rt.stepFrame(1, 0, exc)
        for (i in 2..100) st = rt.stepFrame(i.toLong(), i * 10_000_000L, exc)
        assertNotNull(st)
        assertFalse("state must be finite", st.hasNonFiniteState())
        assertEquals(0L, st.numericalWarningCount)
    }

    @Test
    fun singleMusclePulseMovesElbow() {
        val info = loadElbow(startRunning = false)
        val rest = FloatArray(info.nu) { 0.001f }
        val q0 = rt.stepFrame(1, 0, rest).qpos[0]
        val pulse = FloatArray(info.nu) { 0.001f }.also { it[0] = 0.9f }
        var last = q0
        for (i in 2..60) last = rt.stepFrame(i.toLong(), i * 10_000_000L, pulse).qpos[0]
        assertTrue("qpos should change under a muscle pulse", kotlin.math.abs(last - q0) > 1e-4)
    }

    @Test
    fun resetAndSaveRestore() {
        val info = loadElbow(startRunning = false)
        val exc = FloatArray(info.nu) { 0.4f }
        repeat(20) { rt.stepFrame(it + 1L, it * 10_000_000L, exc) }
        val blob = rt.saveState()
        assertTrue(blob.isNotEmpty())
        val saved = rt.stepFrame(100, 1_000_000_000L, exc).qpos[0]
        rt.restoreState(blob)
        // After restore, stepping the same input reproduces the same trajectory.
        val afterRestore = rt.stepFrame(100, 1_000_000_000L, exc).qpos[0]
        assertEquals(saved, afterRestore, 1e-6)
        rt.reset()
    }

    @Test
    fun lockstepReplayOfFixture() {
        val info = loadElbow(startRunning = false)
        val fixture = copyFixture()
        ReplayReader.open(fixture).use { r ->
            assertEquals(6, r.channelCount)
            assertTrue(r.verifyAgainst(info).isEmpty())
            var st = rt.stepFrame(0, 0, r.frame(0).excitation)
            for (i in 1 until r.frameCount) {
                val f = r.frame(i)
                st = rt.stepFrame(f.sequence, f.sourceTimeNs, f.excitation)
            }
            assertFalse(st.hasNonFiniteState())
        }
    }

    @Test
    fun loadsAllThreeModels() {
        // myoElbow 1/1/6/6, myoHand 23/23/39/39, myoArm 38/38/63/63.
        val expected = listOf(
            Triple("myoElbow", 6, 1), Triple("myoHand", 39, 23), Triple("myoArm", 63, 38),
        )
        for ((id, nu, nq) in expected) {
            BiomechRuntime().use { r ->
                val ex = ModelAssets.ensureExtracted(ctx, id)
                val info = r.load(ex.packageDir.absolutePath, startRunning = false)
                assertEquals(id, info.modelId)
                assertEquals("$id nu", nu, info.nu)
                assertEquals("$id nq", nq, info.nq)
                val st = r.stepFrame(1, 0, FloatArray(info.nu) { 0.02f })
                assertFalse("$id must be finite", st.hasNonFiniteState())
            }
        }
    }

    @Test
    fun closedHandleRejectsUse() {
        loadElbow(startRunning = false)
        rt.close()
        var threw = false
        try { rt.pollState() } catch (e: com.biomech.runtime.BiomechException) { threw = true }
        assertTrue("poll after close must throw", threw)
        // Submit after close is a safe INVALID, not a crash.
        assertEquals(
            com.biomech.runtime.SubmitResult.INVALID,
            rt.submitActivationFrame(1, 0, FloatArray(6)),
        )
    }

    private fun copyFixture(): String {
        val out = File(ctx.filesDir, "myoElbow_pulse.bactr")
        ctx.assets.open("recordings/myoElbow_pulse.bactr").use { input ->
            out.outputStream().use { input.copyTo(it) }
        }
        return out.absolutePath
    }
}
