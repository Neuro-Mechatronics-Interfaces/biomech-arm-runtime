// biomech_benchmark -- soft-real-time performance harness.
//
// Because the target is soft real-time on Windows, performance is reported as
// deadline misses and percentile latencies, NOT just an average rate. This
// harness submits activation at the nominal 10 ms cadence, polls each frame,
// records poll-to-poll intervals, and prints the distribution plus the runtime's
// own deadline-miss / overrun counters.
//
// Usage: biomech_benchmark <model.xml|model.mjb> [--seconds S]
#include "biomech/biomech_api.h"
#include "common/model_arg.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {
int64_t now_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
double pct(std::vector<double>& v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    size_t idx = static_cast<size_t>(p / 100.0 * (v.size() - 1));
    return v[idx];
}
} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <model.xml|model.mjb|package-dir> "
                             "[--model-package <dir>] [--seconds S]\n", argv[0]);
        return 2;
    }
    std::string model_arg;
    double seconds = 10.0;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--model-package" && i + 1 < argc) model_arg = argv[++i];
        else if (model_arg.empty() && a[0] != '-') model_arg = a;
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
    cfg.substeps_per_frame = 5;
    cfg.start_running = 1;

    int status = 0;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        std::fprintf(stderr, "bio_create failed: %s\n", bio_status_string(status));
        return 1;
    }

    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    for (int tries = 0; tries < 200 && bio_poll_state(h, &sf) == BIO_ERR_NO_STATE; ++tries)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const uint32_t nch = sf.ctrl_count;

    std::vector<float> exc(nch, 0.05f);
    const int total_frames = static_cast<int>(seconds * 100.0); // 10 ms cadence
    std::vector<double> interval_ms;
    interval_ms.reserve(total_frames);

    int64_t last = now_ns();
    uint64_t seq = 1;
    const int64_t period_ns = 10'000'000;
    int64_t next = now_ns();
    for (int fr = 0; fr < total_frames; ++fr) {
        next += period_ns;
        BioActivationFrame af;
        std::memset(&af, 0, sizeof(af));
        af.sequence = seq++;
        af.source_time_ns = now_ns();
        af.channel_count = nch;
        af.excitation = exc.data();
        bio_submit_activation(h, &af);

        // Busy-wait to the next 10 ms boundary (benchmark driver, not the RT loop).
        while (now_ns() < next) std::this_thread::yield();
        bio_poll_state(h, &sf);
        const int64_t t = now_ns();
        interval_ms.push_back((t - last) / 1e6);
        last = t;
    }

    std::printf("=== benchmark: %s ===\n", model_path.c_str());
    std::printf("frames=%d nominal_period=10.0ms\n", total_frames);
    const double mx = interval_ms.empty()
                          ? 0.0
                          : *std::max_element(interval_ms.begin(), interval_ms.end());
    std::printf("poll interval ms:  p50=%.3f p95=%.3f p99=%.3f max=%.3f\n",
                pct(interval_ms, 50), pct(interval_ms, 95), pct(interval_ms, 99), mx);
    std::printf("runtime counters:  deadline_miss=%llu overrun=%llu dropped=%llu warn=%llu\n",
                (unsigned long long)sf.deadline_miss_count,
                (unsigned long long)sf.output_overrun_count,
                (unsigned long long)sf.dropped_input_count,
                (unsigned long long)sf.numerical_warning_count);

    bio_destroy(h);
    return 0;
}
