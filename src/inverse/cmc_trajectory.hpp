// cmc_trajectory.hpp -- pure, MuJoCo-free signal-processing helpers behind the
// computed-muscle-control trajectory solve (ABI minor 8).
#ifndef BIOMECH_INVERSE_CMC_TRAJECTORY_HPP
#define BIOMECH_INVERSE_CMC_TRAJECTORY_HPP

#include <cstdint>
#include <vector>

namespace biomech::inverse {

struct CmcSegment {
    uint32_t start_frame = 0;  // inclusive
    uint32_t end_frame = 0;    // inclusive
};

// Fit a local polynomial independently to every signal component around each
// timestamp. out_velocity receives the first derivative and out_acceleration the
// second derivative. Timestamps may be non-uniform but must be strictly increasing.
// window is clamped at the ends while retaining as much look-behind/look-ahead as
// possible. Returns false for malformed/non-finite input or an underdetermined fit.
bool local_polynomial_derivatives(const double* samples, const int64_t* timestamps_ns,
                                  uint32_t nframes, uint32_t dimensions, uint32_t window,
                                  uint32_t polynomial_order, double* out_velocity,
                                  double* out_acceleration);

// Runtime sub-movement extraction. Finds interior low-speed valleys (including a
// flat pause between two minimum-jerk movements) and returns a complete,
// non-overlapping inclusive partition of [0,nframes-1].
std::vector<CmcSegment> segment_speed_minima(const double* qvel, uint32_t nframes, uint32_t nv,
                                             uint32_t min_segment_frames,
                                             double relative_speed_threshold);

// Computed-torque tracking law, factored for deterministic unit testing.
void computed_torque_acceleration(const double* qacc_ref, const double* qvel_ref,
                                  const double* qvel_actual, const double* qpos_error, uint32_t nv,
                                  double kp, double kv, double* out_qacc);

}  // namespace biomech::inverse

#endif  // BIOMECH_INVERSE_CMC_TRAJECTORY_HPP
