// MuJoCo-free checks for the ABI-minor-8 CMC trajectory signal kernel.
#include <cmath>
#include <cstdio>
#include <vector>

#include "inverse/cmc_trajectory.hpp"

namespace {
int failures = 0;
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}
bool near(double a, double b, double tolerance) {
    return std::fabs(a - b) <= tolerance;
}
}  // namespace

int main() {
    // A quadratic sampled at deliberately non-uniform times. A local polynomial of
    // order 3 must preserve its constant negative (braking) acceleration instead of
    // smoothing it toward zero.
    const int64_t time_ns[] = {0,          8'000'000,  19'000'000, 31'000'000,
                               46'000'000, 60'000'000, 79'000'000};
    constexpr uint32_t frames = 7;
    double position[frames];
    for (uint32_t i = 0; i < frames; ++i) {
        const double t = time_ns[i] * 1e-9;
        position[i] = 3.0 * t - 2.0 * t * t;  // v=3-4t, a=-4
    }
    double velocity[frames]{};
    double acceleration[frames]{};
    check(biomech::inverse::local_polynomial_derivatives(position, time_ns, frames, 1, 5, 3,
                                                         velocity, acceleration),
          "non-uniform local-polynomial differentiation succeeds");
    for (uint32_t i = 0; i < frames; ++i) {
        const double t = time_ns[i] * 1e-9;
        check(near(velocity[i], 3.0 - 4.0 * t, 1e-8), "velocity retained on non-uniform grid");
        check(near(acceleration[i], -4.0, 1e-6), "deceleration is preserved");
    }

    // Two minimum-jerk-like speed lobes separated by a zero-speed valley produce
    // two complete, non-overlapping sub-movements.
    const double two_lobes[] = {0, 1, 2, 1, 0, 0, 1, 2, 1, 0};
    const auto segments = biomech::inverse::segment_speed_minima(two_lobes, 10, 1, 3, 0.2);
    check(segments.size() == 2, "speed minimum extracts two sub-movements");
    if (segments.size() == 2) {
        check(segments[0].start_frame == 0 && segments[0].end_frame == 4,
              "first sub-movement covers first lobe");
        check(segments[1].start_frame == 5 && segments[1].end_frame == 9,
              "second sub-movement covers second lobe");
    }

    const double qacc_ref[] = {1.0, -2.0};
    const double qvel_ref[] = {0.5, -0.5};
    const double qvel_actual[] = {0.2, -0.4};
    const double qpos_error[] = {0.1, -0.2};
    double desired[2]{};
    biomech::inverse::computed_torque_acceleration(qacc_ref, qvel_ref, qvel_actual, qpos_error, 2,
                                                   10.0, 3.0, desired);
    check(near(desired[0], 2.9, 1e-12), "tracking law combines accel/velocity/position");
    check(near(desired[1], -4.3, 1e-12), "tracking law preserves signed braking term");

    check(!biomech::inverse::local_polynomial_derivatives(position, time_ns, 2, 1, 5, 3, velocity,
                                                          acceleration),
          "too-short trajectory rejected");

    if (failures == 0) {
        std::printf("OK: CMC trajectory kernel\n");
        return 0;
    }
    std::fprintf(stderr, "%d failure(s)\n", failures);
    return 1;
}
