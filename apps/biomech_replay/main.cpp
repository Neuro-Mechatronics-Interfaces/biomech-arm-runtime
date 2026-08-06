// biomech_replay -- deterministic activation recording + replay driver.
//
// Records an activation stream to the self-describing .bactr format (see
// src/replay/activation_recording.hpp), and replays a recording through the
// production runtime in one of two modes:
//
//   --lockstep : advance with bio_step_frame (a deterministic, wall-clock-
//                INDEPENDENT clock). Runs as fast as possible; intended for
//                regression tests. Bit-exact on the same build/machine.
//   --realtime : submit frames paced at the recorded activation interval to the
//                live simulation thread; intended for visualization / pipeline
//                testing.
//
// --compare runs the recording twice in lockstep and reports max/RMS differences
// across selected state arrays (a determinism check), and if the recording
// embeds state checkpoints, verifies replay reproduces them bit-for-bit.
//
// Determinism guarantees (documented in docs/viewer_replay.md): bit-exact replay
// is expected for the SAME build, CPU, and MuJoCo version. Across compilers /
// CPUs / MuJoCo versions use --tol / --rel-tol tolerance checks instead.
//
// Usage:
//   biomech_replay <model|--model-package dir>
//        [--record FILE [--record-applied]] [--replay FILE]
//        [--lockstep | --realtime] [--compare] [--tol ABS] [--rel-tol REL]
//        [--frames N] [--excite V] [--channel K] [--pulse-frames P]
#include "biomech/biomech_api.h"
#include "common/manifest_query.hpp"
#include "common/model_arg.hpp"
#include "replay/activation_recording.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

using namespace biomech::replay;

namespace {

// The lockstep_replay helper consults the recording's default semantics to avoid
// double-applying an "applied" stream; a file-scope flag keeps its signature small.
bool header_default_is_applied_ = false;

int64_t wall_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

std::string get_manifest(BioHandle* h) {
    size_t sz = 0;
    bio_get_manifest(h, nullptr, &sz);
    std::string buf(sz, '\0');
    bio_get_manifest(h, buf.data(), &sz);
    if (!buf.empty() && buf.back() == '\0') buf.pop_back();
    return buf;
}

// Build a recording header from a runtime manifest.
RecordingHeader header_from_manifest(const biomech::apps::ManifestInfo& mi, bool applied_default,
                                     bool has_validity) {
    RecordingHeader h;
    h.model_id = mi.model_id;
    h.model_hash = mi.model_hash;
    h.package_hash = mi.package_hash;
    h.mujoco_version = mi.mujoco_version;
    h.activation_interval_s = mi.activation_interval_s;
    h.channel_count = mi.nu;
    h.has_validity = has_validity;
    h.default_semantics = applied_default ? FrameKind::Applied : FrameKind::Submitted;
    h.writer = std::string("biomech_replay ") + bio_build_string();
    for (const auto& c : mi.channels) h.channels.push_back({c.name, c.minimum, c.maximum});
    return h;
}

BioConfig make_config(const std::string& path, bool is_mjb, bool start_running) {
    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = is_mjb ? nullptr : path.c_str();
    cfg.model_mjb_path = is_mjb ? path.c_str() : nullptr;
    cfg.activation_interval_s = 0.010;
    cfg.clamp_policy = BIO_CLAMP_TO_RANGE;
    cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY;
    cfg.start_running = start_running ? 1u : 0u;
    return cfg;
}

// Selected state arrays captured for comparison.
struct StateCapture {
    std::vector<double> qpos, qvel, act, actuator_force, ten_length;
    std::vector<float> ctrl;
    uint64_t warnings = 0;
    void grab(const BioStateFrame& sf) {
        qpos.assign(sf.qpos, sf.qpos + sf.qpos_count);
        qvel.assign(sf.qvel, sf.qvel + sf.qvel_count);
        act.assign(sf.act, sf.act + sf.act_count);
        actuator_force.assign(sf.actuator_force, sf.actuator_force + sf.actuator_force_count);
        ten_length.assign(sf.ten_length, sf.ten_length + sf.ten_length_count);
        ctrl.assign(sf.ctrl, sf.ctrl + sf.ctrl_count);
        warnings = sf.numerical_warning_count;
    }
};

template <class T>
void diff_stats(const std::vector<T>& a, const std::vector<T>& b, double& max_abs, double& rms) {
    max_abs = 0.0;
    double sumsq = 0.0;
    const size_t n = std::min(a.size(), b.size());
    for (size_t i = 0; i < n; ++i) {
        const double d = std::fabs(static_cast<double>(a[i]) - static_cast<double>(b[i]));
        max_abs = std::max(max_abs, d);
        sumsq += d * d;
    }
    rms = n ? std::sqrt(sumsq / n) : 0.0;
}

void report_capture_diff(const char* label, const StateCapture& a, const StateCapture& b) {
    struct Row { const char* name; double mx, rms; };
    auto row = [](const char* nm, const auto& x, const auto& y) {
        double mx, rms;
        diff_stats(x, y, mx, rms);
        return Row{nm, mx, rms};
    };
    Row rows[] = {
        row("qpos", a.qpos, b.qpos),
        row("qvel", a.qvel, b.qvel),
        row("act", a.act, b.act),
        row("ctrl", a.ctrl, b.ctrl),
        row("actuator_force", a.actuator_force, b.actuator_force),
        row("ten_length", a.ten_length, b.ten_length),
    };
    std::printf("  %s (max_abs / rms):\n", label);
    for (const auto& r : rows) std::printf("    %-16s %.3e / %.3e\n", r.name, r.mx, r.rms);
    std::printf("    %-16s recording=%llu replay=%llu\n", "warnings",
                (unsigned long long)a.warnings, (unsigned long long)b.warnings);
}

// ---- Lockstep replay of a set of submitted frames -------------------------
// Runs the recording deterministically; captures the final state and optionally
// verifies embedded checkpoints. Returns 0 on success.
int lockstep_replay(BioHandle* h, const std::vector<Record>& records, uint32_t nch,
                    const std::map<uint64_t, std::vector<uint8_t>>& checkpoints,
                    StateCapture& final_state, int& checkpoint_mismatches) {
    BioResetOptions ro;
    std::memset(&ro, 0, sizeof(ro));
    ro.struct_size = sizeof(ro);
    ro.start = 0; // stay paused for deterministic stepping
    ro.clear_counters = 1;
    bio_reset(h, &ro);

    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    checkpoint_mismatches = 0;
    std::vector<uint8_t> blob;

    for (const Record& rec : records) {
        if (rec.kind == Record::Kind::Reset) {
            BioResetOptions r2;
            std::memset(&r2, 0, sizeof(r2));
            r2.struct_size = sizeof(r2);
            r2.use_keyframe = rec.reset.use_keyframe ? 1u : 0u;
            r2.keyframe_index = rec.reset.keyframe_index;
            r2.start = 0;
            r2.clear_counters = 0;
            bio_reset(h, &r2);
            continue;
        }
        if (rec.kind != Record::Kind::Frame) continue;
        // Replay exactly ONE stream: the submitted frames normally (re-running
        // them through the runtime's clamp/missing policy reproduces the applied
        // values), or the applied frames for an applied-only recording. Frames of
        // the other kind, if present, are skipped so nothing is double-applied.
        const FrameKind want = header_default_is_applied_ ? FrameKind::Applied : FrameKind::Submitted;
        if (rec.frame.kind != want) continue;

        const FrameRecord& f = rec.frame;
        BioActivationFrame af;
        std::memset(&af, 0, sizeof(af));
        af.sequence = f.sequence;
        af.source_time_ns = f.source_time_ns;
        af.channel_count = nch;
        af.excitation = f.excitation.data();
        af.validity_mask = f.has_validity() ? f.validity.data() : nullptr;
        bio_submit_activation(h, &af);

        if (bio_step_frame(h, 1) == BIO_ERR_NUMERICAL) {
            std::fprintf(stderr, "replay diverged at sequence %llu\n",
                         (unsigned long long)f.sequence);
        }
        bio_poll_state(h, &sf);

        // Verify a checkpoint recorded at this sequence, if any.
        auto it = checkpoints.find(sf.applied_sequence);
        if (it != checkpoints.end()) {
            BioSerializedState ss;
            std::memset(&ss, 0, sizeof(ss));
            ss.struct_size = sizeof(ss);
            bio_save_state(h, &ss); // size query
            blob.resize(ss.size);
            ss.data = blob.data();
            if (bio_save_state(h, &ss) == BIO_OK) {
                if (blob.size() != it->second.size() ||
                    std::memcmp(blob.data(), it->second.data(), blob.size()) != 0)
                    ++checkpoint_mismatches;
            }
        }
    }
    final_state.grab(sf);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: %s <model|--model-package dir> [--record FILE [--record-applied]]\n"
                     "         [--replay FILE] [--lockstep|--realtime] [--compare]\n"
                     "         [--tol ABS] [--rel-tol REL] [--frames N] [--excite V]\n"
                     "         [--channel K] [--pulse-frames P]\n",
                     argv[0]);
        return 2;
    }

    std::string model_arg, record_path, replay_path;
    bool lockstep = true, realtime = false, compare = false, record_applied = false;
    int frames = 200, channel = -1, pulse_frames = 0;
    float excite = 0.2f;
    double tol = 0.0, rel_tol = 0.0;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--model-package" && i + 1 < argc) model_arg = argv[++i];
        else if (a == "--record" && i + 1 < argc) record_path = argv[++i];
        else if (a == "--record-applied") record_applied = true;
        else if (a == "--replay" && i + 1 < argc) replay_path = argv[++i];
        else if (a == "--lockstep") { lockstep = true; realtime = false; }
        else if (a == "--realtime") { realtime = true; lockstep = false; }
        else if (a == "--compare") compare = true;
        else if (a == "--tol" && i + 1 < argc) tol = std::atof(argv[++i]);
        else if (a == "--rel-tol" && i + 1 < argc) rel_tol = std::atof(argv[++i]);
        else if (a == "--frames" && i + 1 < argc) frames = std::atoi(argv[++i]);
        else if (a == "--excite" && i + 1 < argc) excite = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--channel" && i + 1 < argc) channel = std::atoi(argv[++i]);
        else if (a == "--pulse-frames" && i + 1 < argc) pulse_frames = std::atoi(argv[++i]);
        else if (model_arg.empty() && a[0] != '-') model_arg = a;
    }
    if (model_arg.empty()) {
        std::fprintf(stderr, "error: no model specified\n");
        return 2;
    }
    const auto resolved = biomech::apps::resolve_model_arg(model_arg);
    if (!resolved.ok) {
        std::fprintf(stderr, "error: %s\n", resolved.error.c_str());
        return 2;
    }

    // Lockstep needs a paused runtime; realtime uses the live thread.
    const bool start_running = realtime;
    BioConfig cfg = make_config(resolved.path, resolved.is_mjb, start_running);
    int status = 0;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        std::fprintf(stderr, "bio_create failed: %s\n", bio_status_string(status));
        return 1;
    }
    const biomech::apps::ManifestInfo mi = biomech::apps::parse_manifest(get_manifest(h));
    const uint32_t nch = mi.nu;
    std::printf("model=%s nch=%u interval=%.4fs mujoco=%s mode=%s\n", mi.model_id.c_str(), nch,
                mi.activation_interval_s, mi.mujoco_version.c_str(),
                lockstep ? "lockstep" : "realtime");

    int rc = 0;

    // ---------------------------------------------------------------- RECORD
    if (!record_path.empty()) {
        RecordingWriter w;
        RecordingHeader hdr = header_from_manifest(mi, record_applied, /*has_validity=*/false);
        if (!w.open(record_path, hdr)) {
            std::fprintf(stderr, "record open failed: %s\n", w.error().c_str());
            bio_destroy(h);
            return 1;
        }
        // Deterministic driven source: hold `excite` on channel (or all muscles)
        // for pulse_frames (0 => whole run), then zero.
        BioResetOptions ro;
        std::memset(&ro, 0, sizeof(ro));
        ro.struct_size = sizeof(ro);
        ro.start = start_running ? 1u : 0u;
        ro.clear_counters = 1;
        bio_reset(h, &ro);

        BioStateFrame sf;
        std::memset(&sf, 0, sizeof(sf));
        sf.struct_size = sizeof(sf);
        std::vector<float> exc(nch, 0.0f);
        for (int fr = 0; fr < frames; ++fr) {
            const bool on = (pulse_frames == 0) || (fr < pulse_frames);
            std::fill(exc.begin(), exc.end(), 0.0f);
            if (on) {
                if (channel >= 0 && channel < static_cast<int>(nch)) exc[channel] = excite;
                else for (auto& e : exc) e = excite;
            }
            BioActivationFrame af;
            std::memset(&af, 0, sizeof(af));
            af.sequence = static_cast<uint64_t>(fr) + 1;
            af.source_time_ns = static_cast<int64_t>(fr) *
                                static_cast<int64_t>(mi.activation_interval_s * 1e9);
            af.channel_count = nch;
            af.excitation = exc.data();
            bio_submit_activation(h, &af);

            // Submitted frame.
            FrameRecord subf;
            subf.kind = FrameKind::Submitted;
            subf.sequence = af.sequence;
            subf.source_time_ns = af.source_time_ns;
            subf.excitation = exc;
            w.write_frame(subf);

            if (realtime)
                std::this_thread::sleep_for(
                    std::chrono::nanoseconds(static_cast<int64_t>(mi.activation_interval_s * 1e9)));
            else
                bio_step_frame(h, 1);
            bio_poll_state(h, &sf);

            // Applied frame (post clamp / missing-input policy): what actually hit
            // ctrl. Distinguished from submitted by the frame kind byte.
            if (record_applied) {
                FrameRecord appf;
                appf.kind = FrameKind::Applied;
                appf.sequence = sf.applied_sequence;
                appf.source_time_ns = sf.input_source_time_ns;
                appf.excitation.assign(sf.ctrl, sf.ctrl + sf.ctrl_count);
                if (sf.flags & BIO_STATE_MISSING_INPUT) appf.flags |= FRAME_MISSING_INPUT;
                w.write_frame(appf);
            }
        }
        w.write_annotation("recorded by biomech_replay");
        w.finalize();
        std::printf("recorded %llu frame records to %s (%s)\n",
                    (unsigned long long)w.frame_count(), record_path.c_str(),
                    record_applied ? "submitted+applied" : "submitted");
    }

    // ---------------------------------------------------------------- REPLAY
    if (!replay_path.empty()) {
        RecordingReader rd;
        ReadStatus st = rd.load(replay_path);
        if (st != ReadStatus::Ok && st != ReadStatus::Truncated) {
            std::fprintf(stderr, "replay load failed: %s\n", read_status_string(st));
            bio_destroy(h);
            return 1;
        }
        if (st == ReadStatus::Truncated)
            std::fprintf(stderr, "warning: recording is truncated; replaying %zu recovered frames\n",
                         rd.frames().size());

        // Verify recording identity against the loaded model.
        RecordingReader::Expectation exp;
        exp.model_id = mi.model_id;
        exp.model_hash = mi.model_hash;
        exp.package_hash = mi.package_hash;
        exp.channel_count = nch;
        exp.channel_names = mi.channel_names();
        exp.activation_interval_s = mi.activation_interval_s;
        auto vr = rd.verify(exp);
        if (!vr.ok) {
            std::fprintf(stderr, "recording does not match model:\n");
            for (const auto& m : vr.mismatches) std::fprintf(stderr, "  - %s\n", m.c_str());
            bio_destroy(h);
            return 1;
        }
        std::printf("recording verified against model (%zu records)\n", rd.records().size());
        header_default_is_applied_ = (rd.header().default_semantics == FrameKind::Applied);

        // Collect embedded checkpoints (sequence -> blob).
        std::map<uint64_t, std::vector<uint8_t>> checkpoints;
        for (const auto& r : rd.records())
            if (r.kind == Record::Kind::Checkpoint)
                checkpoints[r.checkpoint.sequence] = r.checkpoint.state_blob;

        if (realtime) {
            // Real-time replay through the live simulation thread.
            BioStateFrame sf;
            std::memset(&sf, 0, sizeof(sf));
            sf.struct_size = sizeof(sf);
            const int64_t period_ns = static_cast<int64_t>(rd.header().activation_interval_s * 1e9);
            int64_t next = wall_ns();
            uint64_t applied = 0;
            const FrameKind want =
                header_default_is_applied_ ? FrameKind::Applied : FrameKind::Submitted;
            for (const auto& r : rd.records()) {
                if (r.kind != Record::Kind::Frame || r.frame.kind != want) continue;
                const FrameRecord& f = r.frame;
                BioActivationFrame af;
                std::memset(&af, 0, sizeof(af));
                af.sequence = f.sequence;
                af.source_time_ns = wall_ns();
                af.channel_count = nch;
                af.excitation = f.excitation.data();
                af.validity_mask = f.has_validity() ? f.validity.data() : nullptr;
                bio_submit_activation(h, &af);
                next += period_ns;
                while (wall_ns() < next) std::this_thread::yield();
                bio_poll_state(h, &sf);
                ++applied;
            }
            std::printf("real-time replay: applied %llu frames, sim_time=%.3fs, deadline_miss=%llu\n",
                        (unsigned long long)applied, sf.sim_time_s,
                        (unsigned long long)sf.deadline_miss_count);
        } else {
            // Lockstep, deterministic.
            StateCapture a;
            int cp_mismatch_a = 0;
            lockstep_replay(h, rd.records(), nch, checkpoints, a, cp_mismatch_a);
            std::printf("lockstep replay: final sim ok; checkpoint mismatches=%d\n", cp_mismatch_a);

            if (compare) {
                StateCapture b;
                int cp_mismatch_b = 0;
                lockstep_replay(h, rd.records(), nch, checkpoints, b, cp_mismatch_b);
                report_capture_diff("determinism (run A vs run B)", a, b);
                double mx, rms;
                diff_stats(a.qpos, b.qpos, mx, rms);
                const double thresh = std::max(tol, rel_tol);
                const bool exact = (mx == 0.0);
                const bool within = (thresh > 0.0 && mx <= thresh);
                std::printf("  verdict: %s (max|dqpos|=%.3e, tol=%.3e)\n",
                            exact ? "BIT-EXACT" : (within ? "WITHIN-TOL" : "DIFFERS"), mx, thresh);
                if (!exact && !within) rc = 1;
                if (cp_mismatch_a || cp_mismatch_b) {
                    std::fprintf(stderr, "  checkpoint mismatches: A=%d B=%d\n", cp_mismatch_a,
                                 cp_mismatch_b);
                    rc = 1;
                }
            }
        }
    }

    bio_destroy(h);
    return rc;
}
