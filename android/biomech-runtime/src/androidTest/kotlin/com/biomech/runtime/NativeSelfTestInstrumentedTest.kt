package com.biomech.runtime

import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * On-device checks that need no model: the native library loads, reports a sane ABI
 * version, and the cross-compiled scheduler + .bactr round-trip self-test passes.
 * These run on the library module alone (no bundled model assets).
 */
@RunWith(AndroidJUnit4::class)
class NativeSelfTestInstrumentedTest {

    @Test
    fun abiVersionIsSane() {
        val v = BiomechRuntime.nativeAbiVersion()
        val major = (v shr 16) and 0xFF
        val minor = (v shr 8) and 0xFF
        assertEquals("ABI major must match the header", 0, major)
        // ABI minor 7 added the external kinematic fit (bio_fit_observations /
        // bio_apply_fit_candidate); minor 6 added per-body poses + mesh geometry.
        // The AAR must not regress below the minor those features require.
        assertTrue("ABI minor must be >= 7 (external kinematic fit)", minor >= 7)
        assertTrue("build string non-empty", BiomechRuntime.nativeBuildString().isNotEmpty())
    }

    @Test
    fun nativeSelfTestPasses() {
        val tmp = InstrumentationRegistry.getInstrumentation().targetContext.cacheDir.absolutePath
        val result = NativeBridge.selfTest(tmp)
        assertEquals("native self-test", "OK", result)
    }
}
