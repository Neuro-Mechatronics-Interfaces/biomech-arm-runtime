package com.biomech.sample

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.height
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.runtime.Composable
import androidx.compose.ui.unit.dp
import com.biomech.runtime.BiomechState
import kotlin.math.max
import kotlin.math.min

/**
 * Minimal landmark visualization: projects the curated site positions (from the
 * output profile in [BiomechState.sitePose]) onto the XZ plane and draws them as
 * points connected in manifest order as an approximate articulated chain.
 *
 * This is deliberately NOT an anatomical mesh renderer -- it is the first visual
 * layer proving the runtime, drawn on a plain Compose [Canvas]. A richer OpenGL ES
 * MuJoCo scene renderer is a separate, later milestone (see docs/android_port.md).
 */
@Composable
fun LandmarkCanvas(state: BiomechState, modifier: Modifier = Modifier) {
    Canvas(modifier.height(220.dp)) {
        val n = state.writtenSiteCount
        if (n <= 0) return@Canvas
        val pose = state.sitePose

        // Gather XZ points; auto-fit to the canvas with margin.
        var minX = Double.MAX_VALUE; var maxX = -Double.MAX_VALUE
        var minZ = Double.MAX_VALUE; var maxZ = -Double.MAX_VALUE
        val xs = DoubleArray(n); val zs = DoubleArray(n)
        for (k in 0 until n) {
            val px = pose[k * 7 + 0]; val pz = pose[k * 7 + 2]
            xs[k] = px; zs[k] = pz
            minX = min(minX, px); maxX = max(maxX, px)
            minZ = min(minZ, pz); maxZ = max(maxZ, pz)
        }
        val spanX = (maxX - minX).coerceAtLeast(1e-3)
        val spanZ = (maxZ - minZ).coerceAtLeast(1e-3)
        val margin = 24f
        val scale = min((size.width - 2 * margin) / spanX, (size.height - 2 * margin) / spanZ).toFloat()

        fun project(k: Int): Offset {
            val x = margin + ((xs[k] - minX) * scale).toFloat()
            // Flip Z so "up" is up on screen.
            val y = size.height - margin - ((zs[k] - minZ) * scale).toFloat()
            return Offset(x, y)
        }

        // Chain segments in manifest order (approximate articulated chain).
        for (k in 0 until n - 1) {
            drawLine(Color(0xFF8899AA), project(k), project(k + 1), strokeWidth = 3f)
        }
        // Landmark points.
        for (k in 0 until n) {
            drawCircle(Color(0xFF2266DD), radius = 6f, center = project(k))
        }
    }
}
