// test_substep_scheduler -- verifies the interval->substeps timing policy
// (Phase 3G). No MuJoCo dependency, so it runs in the same CI gate as the
// transport tests. Returns nonzero on first failure.
//
// Properties under test:
//   * substeps-per-frame is derived from activation_interval / model_timestep,
//     NOT a fixed constant (2 ms -> 5, 5 ms -> 2, 1 ms -> 10, 2.5 ms -> 4);
//   * for non-integer ratios the per-frame step count alternates but cumulative
//     simulated time stays locked to the nominal timeline (bounded drift);
//   * long runs never accumulate unbounded drift;
//   * every frame advances at least one step (no stalls).
#include "simulation/substep_scheduler.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

using biomech::sim::SubstepScheduler;

namespace {
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}
} // namespace

// For an exact integer ratio, every frame takes exactly the same step count and
// drift is exactly zero forever.
static void test_exact_ratio(double interval, double timestep, uint32_t expect_steps) {
    SubstepScheduler s(interval, timestep);
    check(s.nominal_substeps() == expect_steps, "nominal substeps for exact ratio");
    check(s.exact_ratio(), "exact_ratio true for integer ratio");
    for (int f = 0; f < 100000; ++f) {
        const uint32_t n = s.steps_for_next_frame();
        if (n != expect_steps) {
            std::fprintf(stderr, "FAIL: exact ratio frame %d took %u steps, want %u\n", f, n,
                         expect_steps);
            ++g_failures;
            break;
        }
    }
    // 100000 frames of exact stepping: sim time == nominal time to the bit.
    check(std::fabs(s.drift_s()) < 1e-9, "exact ratio: zero long-run drift");
}

// For a non-integer ratio the per-frame count alternates, but cumulative sim
// time never drifts by more than half a timestep, forever.
static void test_inexact_ratio(double interval, double timestep) {
    SubstepScheduler s(interval, timestep);
    check(!s.exact_ratio(), "exact_ratio false for non-integer ratio");
    double max_abs_drift = 0.0;
    uint64_t total_steps = 0;
    for (int f = 0; f < 200000; ++f) {
        const uint32_t n = s.steps_for_next_frame();
        check(n >= 1, "every frame advances at least one step");
        total_steps += n;
        max_abs_drift = std::fmax(max_abs_drift, std::fabs(s.drift_s()));
    }
    // Drift is bounded by half a timestep by construction (round-to-nearest).
    check(max_abs_drift <= timestep * 0.5 + 1e-12, "inexact ratio: drift bounded by dt/2");
    // The mean step count must equal interval/timestep to high precision.
    const double mean = static_cast<double>(total_steps) / s.total_frames();
    check(std::fabs(mean - interval / timestep) < 1e-3, "inexact ratio: mean substeps correct");
}

// timestep > interval is degenerate; the scheduler still guarantees forward
// progress (>=1 step/frame). The runtime rejects this config up front, but the
// scheduler must never stall or divide-by-zero.
static void test_degenerate() {
    SubstepScheduler s(0.010, 0.020); // dt > interval
    for (int f = 0; f < 1000; ++f) check(s.steps_for_next_frame() >= 1, "degenerate: >=1 step");
    SubstepScheduler z(0.010, 0.0); // zero timestep guard
    check(z.steps_for_next_frame() == 1, "zero timestep -> 1 step, no div0");
}

int main() {
    // The four required model timesteps against the nominal 10 ms interval.
    test_exact_ratio(0.010, 0.001, 10); // 1 ms
    test_exact_ratio(0.010, 0.002, 5);  // 2 ms
    test_exact_ratio(0.010, 0.0025, 4); // 2.5 ms
    test_exact_ratio(0.010, 0.005, 2);  // 5 ms

    // Non-integer ratios: 3 ms (3.333..), and an odd interval/timestep pair.
    test_inexact_ratio(0.010, 0.003);
    test_inexact_ratio(0.010, 0.0007);

    test_degenerate();

    if (g_failures == 0) {
        std::printf("substep_scheduler: all checks passed\n");
        return 0;
    }
    std::fprintf(stderr, "substep_scheduler: %d checks FAILED\n", g_failures);
    return 1;
}
