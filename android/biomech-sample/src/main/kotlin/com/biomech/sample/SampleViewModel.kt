package com.biomech.sample

import android.app.Application
import android.content.Context
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.biomech.runtime.BiomechRuntime
import com.biomech.runtime.BiomechState
import com.biomech.runtime.ModelAssets
import com.biomech.runtime.ModelInfo
import com.biomech.runtime.ReplayReader
import com.biomech.runtime.SubmitResult
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import kotlin.math.PI
import kotlin.math.sin

/**
 * Drives the biomech runtime for the sample. All native calls happen on a
 * background dispatcher; UI observes [ui] as a [StateFlow]. This is the same shape
 * (background driver + Flow to Compose) recommended for MyoHID integration.
 */
class SampleViewModel(app: Application) : AndroidViewModel(app) {

    enum class Pattern { PULSE, HOLD, DECAY, CO_CONTRACTION }
    enum class Mode { IDLE, SYNTHETIC, REPLAY_REALTIME, REPLAY_LOCKSTEP }

    data class UiState(
        val availableModels: List<String> = listOf("myoElbow", "myoHand", "myoArm"),
        val selectedModel: String = "myoElbow",
        val loading: Boolean = false,
        val model: ModelInfo? = null,
        val state: BiomechState? = null,
        val mode: Mode = Mode.IDLE,
        val pattern: Pattern = Pattern.PULSE,
        val selectedChannel: Int = 0,
        val level: Float = 0.6f,
        val recording: Boolean = false,
        val benchmark: BenchmarkResult? = null,
        val log: List<String> = emptyList(),
    )

    data class BenchmarkResult(
        val model: String,
        val frames: Long,
        val durationS: Double,
        val p50Us: Double,
        val p95Us: Double,
        val p99Us: Double,
        val maxUs: Double,
        val realTimeFactor: Double,
        val deadlineMisses: Long,
        val inputDrops: Long,
        val numericalWarnings: Long,
        val simDriftMs: Double,
    )

    private val _ui = MutableStateFlow(UiState())
    val ui: StateFlow<UiState> = _ui.asStateFlow()

    private var runtime: BiomechRuntime? = null
    private var driver: Job? = null
    private var replay: ReplayReader? = null

    private fun log(msg: String) {
        _ui.value = _ui.value.copy(log = (_ui.value.log + msg).takeLast(60))
    }

    // -------------------------------------------------------------------------
    fun selectModel(name: String) {
        if (_ui.value.mode != Mode.IDLE) stop()
        _ui.value = _ui.value.copy(selectedModel = name)
    }

    fun setPattern(p: Pattern) { _ui.value = _ui.value.copy(pattern = p) }
    fun setChannel(i: Int) { _ui.value = _ui.value.copy(selectedChannel = i) }
    fun setLevel(v: Float) { _ui.value = _ui.value.copy(level = v) }

    fun load() {
        val model = _ui.value.selectedModel
        _ui.value = _ui.value.copy(loading = true)
        viewModelScope.launch(Dispatchers.Default) {
            try {
                closeRuntime()
                val ctx: Context = getApplication()
                val extracted = ModelAssets.ensureExtracted(ctx, model)
                val rt = BiomechRuntime()
                val info = rt.load(extracted.packageDir.absolutePath, startRunning = false)
                runtime = rt
                _ui.value = _ui.value.copy(loading = false, model = info, state = null)
                log("Loaded $model: nq/nv/nu/na=${info.nq}/${info.nv}/${info.nu}/${info.na}, hash=${info.packageHash.take(12)}")
            } catch (e: Exception) {
                _ui.value = _ui.value.copy(loading = false, model = null)
                log("Load failed: ${e.message}")
            }
        }
    }

    // -------------------------------------------------------------------------
    fun startSynthetic() {
        val rt = runtime ?: run { log("Load a model first"); return }
        stop()
        rt.reset(start = true)
        _ui.value = _ui.value.copy(mode = Mode.SYNTHETIC)
        driver = viewModelScope.launch(Dispatchers.Default) {
            runSynthetic(rt)
        }
    }

    private suspend fun runSynthetic(rt: BiomechRuntime) {
        val info = rt.modelInfo
        val nu = info.nu
        val periodNs = (info.activationIntervalS * 1e9).toLong()
        var seq = 0L
        var next = System.nanoTime()
        val exc = FloatArray(nu)
        while (viewModelScope.isActive && _ui.value.mode == Mode.SYNTHETIC) {
            fillSynthetic(exc, seq)
            rt.submitActivationFrame(seq, System.nanoTime(), exc)
            val st = rt.pollState()
            if (st != null) _ui.value = _ui.value.copy(state = st)
            seq++
            next += periodNs
            val sleep = next - System.nanoTime()
            if (sleep > 0) kotlinx.coroutines.delay(sleep / 1_000_000)
        }
    }

    private fun fillSynthetic(exc: FloatArray, seq: Long) {
        val s = _ui.value
        val ch = s.selectedChannel.coerceIn(0, exc.size - 1)
        val level = s.level
        val minv = 0.001f
        for (i in exc.indices) exc[i] = minv
        when (s.pattern) {
            Pattern.HOLD -> exc[ch] = level
            Pattern.PULSE -> {
                val phase = (seq % 100L).toInt()   // 1 s pulse cycle at 100 Hz
                exc[ch] = if (phase < 20) (level * sin(PI * phase / 20.0)).toFloat() else minv
            }
            Pattern.DECAY -> {
                val phase = (seq % 100L).toInt()
                exc[ch] = (level * Math.exp(-phase / 25.0)).toFloat().coerceAtLeast(minv)
            }
            Pattern.CO_CONTRACTION -> {
                exc[ch] = level
                exc[(ch + 1) % exc.size] = level          // antagonist
            }
        }
    }

    // -------------------------------------------------------------------------
    fun startReplay(lockstep: Boolean) {
        val rt = runtime ?: run { log("Load a model first"); return }
        stop()
        viewModelScope.launch(Dispatchers.Default) {
            try {
                val path = ensureFixtureOnDisk()
                val r = ReplayReader.open(path)
                replay = r
                val mismatches = r.verifyAgainst(rt.modelInfo)
                if (mismatches.isNotEmpty()) {
                    log("Replay identity mismatch: ${mismatches.joinToString("; ")}")
                    r.close(); replay = null; return@launch
                }
                log("Replay ${r.frameCount} frames (model=${r.modelId}, footer=${r.footerPresent}, truncated=${r.isTruncated})")
                _ui.value = _ui.value.copy(mode = if (lockstep) Mode.REPLAY_LOCKSTEP else Mode.REPLAY_REALTIME)
                rt.reset(start = !lockstep)
                if (lockstep) runLockstepReplay(rt, r) else runRealtimeReplay(rt, r)
            } catch (e: Exception) {
                log("Replay failed: ${e.message}")
            } finally {
                replay?.close(); replay = null
                _ui.value = _ui.value.copy(mode = Mode.IDLE)
            }
        }.also { driver = it }
    }

    private suspend fun runLockstepReplay(rt: BiomechRuntime, r: ReplayReader) {
        for (i in 0 until r.frameCount) {
            if (!viewModelScope.isActive || _ui.value.mode != Mode.REPLAY_LOCKSTEP) break
            val f = r.frame(i)
            val st = rt.stepFrame(f.sequence, f.sourceTimeNs, f.excitation)
            if (i % 4 == 0) _ui.value = _ui.value.copy(state = st)   // ~throttle UI
        }
        log("Lockstep replay complete")
    }

    private suspend fun runRealtimeReplay(rt: BiomechRuntime, r: ReplayReader) {
        val periodNs = (rt.modelInfo.activationIntervalS * 1e9).toLong()
        var next = System.nanoTime()
        for (i in 0 until r.frameCount) {
            if (!viewModelScope.isActive || _ui.value.mode != Mode.REPLAY_REALTIME) break
            val f = r.frame(i)
            rt.submitActivationFrame(f.sequence, System.nanoTime(), f.excitation)
            rt.pollState()?.let { _ui.value = _ui.value.copy(state = it) }
            next += periodNs
            val sleep = next - System.nanoTime()
            if (sleep > 0) kotlinx.coroutines.delay(sleep / 1_000_000)
        }
        log("Real-time replay complete")
    }

    private fun ensureFixtureOnDisk(): String {
        val ctx: Context = getApplication()
        val out = File(ctx.filesDir, "myoElbow_pulse.bactr")
        if (!out.isFile) {
            ctx.assets.open("recordings/myoElbow_pulse.bactr").use { input ->
                out.outputStream().use { input.copyTo(it) }
            }
        }
        return out.absolutePath
    }

    // -------------------------------------------------------------------------
    fun runBenchmark(durationS: Int = 30) {
        val rt = runtime ?: run { log("Load a model first"); return }
        stop()
        driver = viewModelScope.launch(Dispatchers.Default) {
            log("Benchmarking ${rt.modelInfo.modelId} headless for ${durationS}s ...")
            val res = benchmark(rt, durationS)
            _ui.value = _ui.value.copy(benchmark = res)
            log("RTF=${"%.3f".format(res.realTimeFactor)} p99=${"%.0f".format(res.p99Us)}us misses=${res.deadlineMisses}")
        }
    }

    private suspend fun benchmark(rt: BiomechRuntime, durationS: Int): BenchmarkResult = withContext(Dispatchers.Default) {
        rt.reset(start = true)
        val info = rt.modelInfo
        val nu = info.nu
        val periodNs = (info.activationIntervalS * 1e9).toLong()
        val totalFrames = (durationS * 1_000_000_000L) / periodNs
        val exc = FloatArray(nu) { 0.05f }
        val intervals = ArrayList<Long>(totalFrames.toInt().coerceAtMost(400_000))
        var seq = 0L
        var next = System.nanoTime()
        var last = next
        var lastState: BiomechState? = null
        val t0 = System.nanoTime()
        while (isActive && seq < totalFrames) {
            fillSynthetic(exc, seq)
            rt.submitActivationFrame(seq, System.nanoTime(), exc)
            lastState = rt.pollState() ?: lastState
            val now = System.nanoTime()
            intervals.add(now - last)
            last = now
            seq++
            next += periodNs
            val sleep = next - System.nanoTime()
            if (sleep > 0) kotlinx.coroutines.delay(sleep / 1_000_000)
        }
        val elapsedS = (System.nanoTime() - t0) / 1e9
        intervals.sort()
        fun pct(p: Double): Double =
            if (intervals.isEmpty()) 0.0 else intervals[((intervals.size - 1) * p).toInt()].toDouble() / 1000.0
        val simS = lastState?.simTimeS ?: 0.0
        BenchmarkResult(
            model = info.modelId,
            frames = seq,
            durationS = elapsedS,
            p50Us = pct(0.50), p95Us = pct(0.95), p99Us = pct(0.99),
            maxUs = (intervals.lastOrNull() ?: 0L).toDouble() / 1000.0,
            realTimeFactor = if (elapsedS > 0) simS / elapsedS else 0.0,
            deadlineMisses = lastState?.deadlineMissCount ?: 0,
            inputDrops = lastState?.droppedInputCount ?: 0,
            numericalWarnings = lastState?.numericalWarningCount ?: 0,
            simDriftMs = (simS - seq * info.activationIntervalS) * 1000.0,
        )
    }

    // -------------------------------------------------------------------------
    fun toggleRecording() {
        val rt = runtime ?: return
        viewModelScope.launch(Dispatchers.Default) {
            try {
                if (_ui.value.recording) {
                    rt.stopRecording(); _ui.value = _ui.value.copy(recording = false); log("Recording stopped")
                } else {
                    val ctx: Context = getApplication()
                    val path = File(ctx.filesDir, "capture_${rt.modelInfo.modelId}.bactr").absolutePath
                    rt.startRecording(path, recordApplied = true)
                    _ui.value = _ui.value.copy(recording = true); log("Recording to $path")
                }
            } catch (e: Exception) { log("Recording error: ${e.message}") }
        }
    }

    fun reset() {
        val rt = runtime ?: return
        viewModelScope.launch(Dispatchers.Default) { rt.reset(start = _ui.value.mode != Mode.IDLE); log("Reset") }
    }

    fun stop() {
        driver?.cancel(); driver = null
        _ui.value = _ui.value.copy(mode = Mode.IDLE)
    }

    // -------------------------------------------------------------------------
    // Lifecycle: pause sim when app leaves foreground (default background policy).
    fun onAppPause() {
        val savedMode = _ui.value.mode
        if (savedMode != Mode.IDLE) { stop(); log("Paused (app backgrounded)") }
    }

    fun onAppResume() { /* user restarts a mode explicitly; state is preserved */ }

    private fun closeRuntime() {
        driver?.cancel(); driver = null
        replay?.close(); replay = null
        runtime?.close(); runtime = null
    }

    override fun onCleared() {
        closeRuntime()
        super.onCleared()
    }
}
