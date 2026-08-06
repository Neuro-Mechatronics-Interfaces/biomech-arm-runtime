package com.biomech.sample

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AssistChip
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.FilterChip
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

/**
 * Single-screen validation UI: model select, synthetic activation controls, replay,
 * benchmark, a live numeric state panel, and a landmark visualization. No BLE/EMG.
 */
@Composable
fun SampleScreen(ui: SampleViewModel.UiState, vm: SampleViewModel) {
    Column(
        Modifier.fillMaxSize().padding(12.dp).verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text("Biomech Runtime — Sample", fontWeight = FontWeight.Bold, fontSize = 20.sp)

        // ---- Model selection --------------------------------------------------
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            ui.availableModels.forEach { m ->
                FilterChip(
                    selected = ui.selectedModel == m,
                    onClick = { vm.selectModel(m) },
                    label = { Text(m) },
                )
            }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = { vm.load() }, enabled = !ui.loading) {
                Text(if (ui.loading) "Loading…" else "Load")
            }
            OutlinedButton(onClick = { vm.reset() }, enabled = ui.model != null) { Text("Reset") }
            OutlinedButton(onClick = { vm.stop() }, enabled = ui.mode != SampleViewModel.Mode.IDLE) { Text("Stop") }
        }

        // ---- Model info -------------------------------------------------------
        ui.model?.let { info ->
            Card(Modifier.fillMaxWidth()) {
                Column(Modifier.padding(10.dp)) {
                    Text("${info.modelId}", fontWeight = FontWeight.SemiBold)
                    Mono("nq/nv/nu/na = ${info.nq}/${info.nv}/${info.nu}/${info.na}   sites=${info.nsite}")
                    Mono("timestep=${info.modelTimestepS}s  interval=${info.activationIntervalS}s  substeps=${info.substepsPerFrame}")
                    Mono("channels=${info.channelCount}  mujoco=${info.mujocoVersion}")
                    Mono("hash=${info.packageHash.take(16)}")
                }
            }
        }

        // ---- Synthetic activation --------------------------------------------
        if (ui.model != null) {
            Text("Synthetic activation", fontWeight = FontWeight.SemiBold)
            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                SampleViewModel.Pattern.values().forEach { p ->
                    FilterChip(ui.pattern == p, onClick = { vm.setPattern(p) }, label = { Text(p.name) })
                }
            }
            val chName = ui.model.channelNames.getOrNull(ui.selectedChannel) ?: "?"
            Mono("channel ${ui.selectedChannel}: $chName   level=${"%.2f".format(ui.level)}")
            Slider(
                value = ui.selectedChannel.toFloat(),
                onValueChange = { vm.setChannel(it.toInt()) },
                valueRange = 0f..(ui.model.channelCount - 1).coerceAtLeast(1).toFloat(),
            )
            Slider(value = ui.level, onValueChange = { vm.setLevel(it) }, valueRange = 0f..1f)
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = { vm.startSynthetic() }) { Text("Run synthetic") }
                OutlinedButton(onClick = { vm.toggleRecording() }) {
                    Text(if (ui.recording) "Stop rec" else "Record .bactr")
                }
            }

            // ---- Replay -------------------------------------------------------
            Text("Replay (myoElbow_pulse.bactr fixture)", fontWeight = FontWeight.SemiBold)
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = { vm.startReplay(lockstep = true) }) { Text("Lockstep") }
                OutlinedButton(onClick = { vm.startReplay(lockstep = false) }) { Text("Real-time") }
            }

            // ---- Benchmark ----------------------------------------------------
            Text("Headless benchmark", fontWeight = FontWeight.SemiBold)
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedButton(onClick = { vm.runBenchmark(30) }) { Text("30 s") }
                OutlinedButton(onClick = { vm.runBenchmark(60) }) { Text("60 s") }
            }
            ui.benchmark?.let { b ->
                Card(Modifier.fillMaxWidth()) {
                    Column(Modifier.padding(10.dp)) {
                        Mono("frames=${b.frames}  dur=${"%.1f".format(b.durationS)}s  RTF=${"%.3f".format(b.realTimeFactor)}")
                        Mono("poll p50/p95/p99/max = ${"%.0f".format(b.p50Us)}/${"%.0f".format(b.p95Us)}/${"%.0f".format(b.p99Us)}/${"%.0f".format(b.maxUs)} µs")
                        Mono("misses=${b.deadlineMisses}  drops=${b.inputDrops}  warn=${b.numericalWarnings}  drift=${"%.2f".format(b.simDriftMs)}ms")
                    }
                }
            }
        }

        // ---- Live state -------------------------------------------------------
        ui.state?.let { st ->
            AssistChip(onClick = {}, label = {
                Text(
                    buildString {
                        if (st.isMissingInput) append("MISSING ")
                        if (st.isDecaying) append("DECAY ")
                        if (st.isNumericalWarn) append("WARN ")
                        if (st.isDiverged) append("DIVERGED ")
                        if (isEmpty()) append("VALID")
                    },
                )
            })
            Card(Modifier.fillMaxWidth()) {
                Column(Modifier.padding(10.dp)) {
                    Mono("frame=${st.frameIndex}  seq=${st.appliedSequence}  simT=${"%.3f".format(st.simTimeS)}s")
                    Mono("age=${st.inputAgeNs / 1000}µs  misses=${st.deadlineMissCount}  drops=${st.droppedInputCount}  warn=${st.numericalWarningCount}")
                    Mono("qpos=${fmt(st.qpos, 6)}")
                    Mono("act =${fmt(st.actDouble(), 8)}")
                    Mono("frc =${fmt(st.actuatorForce, 6)}")
                    Mono("sites=${st.writtenSiteCount}  tip=${fmt(st.firstSiteXyz(), 3)}")
                }
            }
            LandmarkCanvas(st, Modifier.fillMaxWidth())
        }

        // ---- Log --------------------------------------------------------------
        if (ui.log.isNotEmpty()) {
            Text("Log", fontWeight = FontWeight.SemiBold)
            Column { ui.log.takeLast(8).forEach { Mono(it) } }
        }
    }
}

@Composable
private fun Mono(text: String) =
    Text(text, fontFamily = FontFamily.Monospace, fontSize = 12.sp)

private fun fmt(a: DoubleArray, n: Int): String =
    a.take(n).joinToString(", ") { "%.3f".format(it) } + if (a.size > n) ", …" else ""

private fun com.biomech.runtime.BiomechState.actDouble(): DoubleArray = act
private fun com.biomech.runtime.BiomechState.firstSiteXyz(): DoubleArray =
    if (sitePose.size >= 3) doubleArrayOf(sitePose[0], sitePose[1], sitePose[2]) else DoubleArray(0)
