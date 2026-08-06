// biomech_server -- headless smoke test / reference driver for the runtime.
//
// Phase 1 smoke test: load a packaged model, print its manifest, apply a fixed
// muscle excitation, step headlessly for a fixed number of frames, and print a
// few state values. Also demonstrates save/restore and deterministic replay:
// with --replay <file> it reads an activation recording and feeds it frame by
// frame; two runs of the same recording must produce identical final qpos
// within documented tolerance.
//
// Usage:
//   biomech_server <model.xml|model.mjb> [--frames N] [--excite VALUE]
//                  [--replay activations.f32] [--check-determinism]
#include "biomech/biomech_api.h"
#include "common/model_arg.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace {

int64_t now_ns() {
    // Coarse wall clock for source timestamps; the runtime has its own hi-res
    // clock for scheduling. std::chrono is fine here (not the RT path).
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

void print_manifest(BioHandle* h) {
    size_t sz = 0;
    bio_get_manifest(h, nullptr, &sz);
    std::string buf(sz, '\0');
    bio_get_manifest(h, buf.data(), &sz);
    std::printf("---- manifest ----\n%s\n------------------\n", buf.c_str());
}

// Load a flat float32 recording: [frame0 ch0..chN-1][frame1 ...]. Returns the
// channel count inferred as total/ frames if a frames hint is given; otherwise
// the caller must pass channel_count.
std::vector<float> load_recording(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    const auto bytes = static_cast<size_t>(f.tellg());
    f.seekg(0);
    std::vector<float> data(bytes / sizeof(float));
    f.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(bytes));
    return data;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: %s <model.xml|model.mjb|package-dir> [--model-package <dir>]\n"
                     "          [--frames N] [--excite V] [--replay file] [--check-determinism]\n",
                     argv[0]);
        return 2;
    }

    std::string model_arg;
    int frames = 500;
    float excite = 0.1f;
    std::string replay_path;
    bool check_determinism = false;

    // First non-flag argument is the model (file or package dir). --model-package
    // is an explicit alias for supplying a packaged directory.
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--model-package" && i + 1 < argc) model_arg = argv[++i];
        else if (a == "--frames" && i + 1 < argc) frames = std::atoi(argv[++i]);
        else if (a == "--excite" && i + 1 < argc) excite = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--replay" && i + 1 < argc) replay_path = argv[++i];
        else if (a == "--check-determinism") check_determinism = true;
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
    const std::string model_path = resolved.path;
    const bool is_mjb = resolved.is_mjb;

    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = is_mjb ? nullptr : model_path.c_str();
    cfg.model_mjb_path = is_mjb ? model_path.c_str() : nullptr;
    cfg.physics_timestep_s = 0.0;   // use the model's own timestep
    cfg.activation_interval_s = 0.010; // 100 Hz; substeps derived from timestep
    cfg.clamp_policy = BIO_CLAMP_TO_RANGE;
    cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY;
    cfg.start_running = 1;
    cfg.emit_qacc = 0;

    auto run_once = [&](std::vector<double>& final_qpos) -> int {
        int status = 0;
        BioHandle* h = bio_create(&cfg, &status);
        if (!h) {
            std::fprintf(stderr, "bio_create failed: %s\n", bio_status_string(status));
            return 1;
        }
        if (final_qpos.empty()) print_manifest(h);

        // Determine channel count from an initial poll.
        BioStateFrame sf;
        std::memset(&sf, 0, sizeof(sf));
        sf.struct_size = sizeof(sf);
        // Wait briefly for the first snapshot.
        for (int tries = 0; tries < 100 && bio_poll_state(h, &sf) == BIO_ERR_NO_STATE; ++tries)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const uint32_t nch = sf.ctrl_count;

        std::vector<float> recording;
        if (!replay_path.empty()) recording = load_recording(replay_path);

        std::vector<float> exc(nch, excite);
        uint64_t seq = 1;
        for (int fr = 0; fr < frames; ++fr) {
            if (!recording.empty()) {
                const size_t off = static_cast<size_t>(fr) * nch;
                if (off + nch <= recording.size())
                    std::copy(recording.begin() + off, recording.begin() + off + nch, exc.begin());
            }
            BioActivationFrame af;
            std::memset(&af, 0, sizeof(af));
            af.sequence = seq++;
            af.source_time_ns = now_ns();
            af.channel_count = nch;
            af.excitation = exc.data();
            bio_submit_activation(h, &af);

            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 10 ms cadence
            bio_poll_state(h, &sf);
        }

        // Report a summary.
        std::printf("frames=%d sim_time=%.3fs applied_seq=%llu dropped=%llu overrun=%llu "
                    "deadline_miss=%llu warn=%llu\n",
                    frames, sf.sim_time_s, (unsigned long long)sf.applied_sequence,
                    (unsigned long long)sf.dropped_input_count,
                    (unsigned long long)sf.output_overrun_count,
                    (unsigned long long)sf.deadline_miss_count,
                    (unsigned long long)sf.numerical_warning_count);

        final_qpos.assign(sf.qpos, sf.qpos + sf.qpos_count);
        bio_destroy(h);
        return 0;
    };

    std::vector<double> qpos_a;
    if (int rc = run_once(qpos_a)) return rc;

    if (check_determinism) {
        std::vector<double> qpos_b;
        if (int rc = run_once(qpos_b)) return rc;
        double max_abs = 0.0;
        for (size_t i = 0; i < qpos_a.size() && i < qpos_b.size(); ++i)
            max_abs = std::max(max_abs, std::fabs(qpos_a[i] - qpos_b[i]));
        std::printf("determinism: max |dqpos| = %.3e (note: wall-clock-paced input "
                    "makes this loose; use a lockstep harness for tight replay)\n",
                    max_abs);
    }
    return 0;
}
