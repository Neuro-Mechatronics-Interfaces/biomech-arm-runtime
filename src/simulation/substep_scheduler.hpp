// substep_scheduler.hpp -- maps a fixed activation/state interval onto an
// integer number of physics substeps per frame, WITHOUT drift, for any model
// timestep. Header-only and MuJoCo-free so it is unit-tested in isolation.
//
// Why this exists
// ---------------
// The runtime publishes one state snapshot and consumes one activation batch per
// "frame". The wall cadence of a frame is the activation interval (nominally
// 10 ms => 100 Hz). The amount of *simulated* time advanced per frame must match
// that interval, otherwise sim time runs ahead of / behind wall time. The number
// of MuJoCo substeps therefore depends on the model's own physics timestep:
//
//     substeps ~= activation_interval / model_timestep
//
// which is NOT a constant (e.g. 5 for a 2 ms model, 2 for a 5 ms model, 10 for a
// 1 ms model). A fixed "always 5 substeps" policy advances 25 ms per frame on a
// 5 ms model -- the bug this class removes.
//
// Non-integer ratios (e.g. 3 ms timestep -> 3.33 substeps) are handled with an
// accumulator: each frame we recompute the total number of steps that *should*
// have been taken by now (round(frames * interval / timestep)) and take the
// difference. This keeps cumulative simulated time locked to the nominal
// timeline to within half a timestep forever -- no unbounded drift.
#ifndef BIOMECH_SIM_SUBSTEP_SCHEDULER_HPP
#define BIOMECH_SIM_SUBSTEP_SCHEDULER_HPP

#include <cmath>
#include <cstdint>

namespace biomech::sim {

class SubstepScheduler {
public:
    SubstepScheduler() = default;
    SubstepScheduler(double interval_s, double timestep_s) { configure(interval_s, timestep_s); }

    // interval_s: simulated (and wall) time targeted per frame, e.g. 0.010.
    // timestep_s: the model's physics timestep. Both must be > 0. Resets counters.
    void configure(double interval_s, double timestep_s) {
        interval_s_ = interval_s;
        timestep_s_ = timestep_s;
        reset();
    }

    void reset() {
        total_frames_ = 0;
        total_steps_ = 0;
    }

    // Rounded substeps-per-frame for reporting (>= 1). For integer ratios this is
    // exactly the per-frame step count; for non-integer ratios it is the mean,
    // rounded, and individual frames alternate around it.
    uint32_t nominal_substeps() const {
        if (interval_s_ <= 0.0 || timestep_s_ <= 0.0) return 1;
        long n = std::lround(interval_s_ / timestep_s_);
        return n < 1 ? 1u : static_cast<uint32_t>(n);
    }

    // True when interval is an (near-)integer multiple of timestep, so every
    // frame takes the same number of steps and drift is exactly zero.
    bool exact_ratio() const {
        if (interval_s_ <= 0.0 || timestep_s_ <= 0.0) return false;
        const double r = interval_s_ / timestep_s_;
        return std::fabs(r - std::lround(r)) < 1e-9 * r;
    }

    double interval_s() const { return interval_s_; }
    double timestep_s() const { return timestep_s_; }

    // Advance the frame counter and return the number of mj_step calls to make so
    // that cumulative simulated time stays locked (to within half a timestep) to
    // frames*interval. Always returns >= 1 so the sim never stalls, even for the
    // degenerate case timestep > interval (which the runtime rejects up front).
    uint32_t steps_for_next_frame() {
        ++total_frames_;
        if (timestep_s_ <= 0.0) return 1;
        // Total steps that should have been taken by the end of this frame.
        double want_f = std::floor((static_cast<double>(total_frames_) * interval_s_) / timestep_s_ + 0.5);
        uint64_t want = want_f < 0.0 ? 0 : static_cast<uint64_t>(want_f);
        if (want <= total_steps_) want = total_steps_ + 1; // guarantee forward progress
        const uint32_t steps = static_cast<uint32_t>(want - total_steps_);
        total_steps_ = want;
        return steps;
    }

    uint64_t total_frames() const { return total_frames_; }
    uint64_t total_steps() const { return total_steps_; }

    // Actual simulated time we have advanced (steps * timestep).
    double sim_time_s() const { return static_cast<double>(total_steps_) * timestep_s_; }
    // Nominal simulated time the frame timeline calls for (frames * interval).
    double nominal_time_s() const { return static_cast<double>(total_frames_) * interval_s_; }
    // Bounded to ~half a timestep for exact-progress ratios: sim - nominal.
    double drift_s() const { return sim_time_s() - nominal_time_s(); }

private:
    double interval_s_ = 0.010;
    double timestep_s_ = 0.002;
    uint64_t total_frames_ = 0;
    uint64_t total_steps_ = 0;
};

} // namespace biomech::sim

#endif // BIOMECH_SIM_SUBSTEP_SCHEDULER_HPP
