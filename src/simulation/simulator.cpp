#include "simulation/simulator.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "state/state_extractor.hpp"

namespace biomech::sim {
namespace {

int total_warnings(const mjData* d) {
    int total = 0;
    for (int i = 0; i < mjNWARNING; ++i) total += d->warning[i].number;
    return total;
}

bool all_finite(const double* v, int n) {
    for (int i = 0; i < n; ++i)
        if (!std::isfinite(v[i])) return false;
    return true;
}

} // namespace

Simulator::Simulator(Model& model, transport::SpscActivationRing& ring, const SimConfig& cfg,
                     std::string& error)
    : model_(model), ring_(ring), cfg_(cfg) {
    stepper_.configure(cfg_.frame_interval_s, model_.timestep_s());
    d_ = mj_makeData(model_.handle());
    if (!d_) {
        error = "mj_makeData failed";
        return;
    }
    excitation_.assign(model_.dims().nu, 0.0);
    last_validity_.assign(model_.dims().nu, 1);
    last_warning_total_ = total_warnings(d_);
}

Simulator::~Simulator() {
    if (d_) mj_deleteData(d_);
}

void Simulator::reset(int keyframe_index, bool clear_counters) {
    if (keyframe_index >= 0 && keyframe_index < model_.handle()->nkey) {
        mj_resetDataKeyframe(model_.handle(), d_, keyframe_index);
    } else {
        mj_resetData(model_.handle(), d_);
    }
    mj_forward(model_.handle(), d_); // consistent derived quantities for first snapshot

    std::fill(excitation_.begin(), excitation_.end(), 0.0);
    std::fill(last_validity_.begin(), last_validity_.end(), uint8_t{1});
    have_applied_ = false;
    applied_sequence_ = 0;
    input_source_time_ns_ = 0;
    applied_wall_ns_ = 0;
    last_fresh_wall_ns_ = 0;
    newest_source_time_ns_ = 0;
    diverged_ = false;
    last_warning_total_ = total_warnings(d_);
    stepper_.reset(); // restart the substep accumulator with sim time (d_->time == 0)
    if (clear_counters) counters_ = state::Counters{};
}

void Simulator::apply_activation(int64_t now_ns) {
    const uint32_t nu = model_.dims().nu;
    const double stale_ns = cfg_.stale_threshold_ms * 1e6;
    bool applied_fresh = false;

    if (ring_.pop_latest(scratch_, &counters_.dropped_input)) {
        const bool bad_count = (scratch_.channel_count != nu);
        const bool out_of_order = have_applied_ && (scratch_.sequence <= applied_sequence_);
        const bool stale = have_applied_ &&
                           (static_cast<double>(newest_source_time_ns_ - scratch_.source_time_ns) > stale_ns);

        bool rejected = bad_count || out_of_order || stale;

        // Clamp / reject policy on the values themselves.
        if (!rejected && cfg_.clamp_policy == BIO_REJECT_FRAME) {
            for (uint32_t i = 0; i < nu && !rejected; ++i) {
                const auto& ch = model_.channels()[i];
                if (scratch_.excitation[i] < ch.minimum || scratch_.excitation[i] > ch.maximum)
                    rejected = true;
            }
        }

        if (rejected) {
            ++counters_.dropped_input;
        } else {
            for (uint32_t i = 0; i < nu; ++i) {
                const bool valid = !scratch_.has_validity || scratch_.validity[i] != 0;
                if (!valid) continue; // hold this channel
                double v = scratch_.excitation[i];
                if (cfg_.clamp_policy == BIO_CLAMP_TO_RANGE) {
                    const auto& ch = model_.channels()[i];
                    if (v < ch.minimum) v = ch.minimum;
                    if (v > ch.maximum) v = ch.maximum;
                }
                excitation_[i] = v;
            }
            applied_sequence_ = scratch_.sequence;
            input_source_time_ns_ = scratch_.source_time_ns;
            applied_wall_ns_ = now_ns;
            last_fresh_wall_ns_ = now_ns;
            if (scratch_.source_time_ns > newest_source_time_ns_)
                newest_source_time_ns_ = scratch_.source_time_ns;
            have_applied_ = true;
            applied_fresh = true;
        }
    }

    if (applied_fresh) return; // fresh input this frame

    // Missing-input policy. The decay step is one activation interval of wall
    // time (the cadence at which fresh input is expected), independent of how the
    // interval is split into physics substeps.
    const double frame_dt_s = cfg_.frame_interval_s;
    const double tau_s = (cfg_.missing_decay_tau_ms > 0 ? cfg_.missing_decay_tau_ms : 50.0) * 1e-3;
    const double decay = std::exp(-frame_dt_s / tau_s);
    const int64_t elapsed = have_applied_ ? (now_ns - last_fresh_wall_ns_) : INT64_MAX;
    const double grace_ns = cfg_.missing_grace_ms * 1e6;

    switch (cfg_.missing_policy) {
        case BIO_MISSING_HOLD:
            break; // keep excitation_ unchanged
        case BIO_MISSING_ZERO:
            std::fill(excitation_.begin(), excitation_.end(), 0.0);
            break;
        case BIO_MISSING_DECAY:
            for (double& e : excitation_) e *= decay;
            break;
        case BIO_MISSING_HOLD_THEN_DECAY:
        default:
            if (static_cast<double>(elapsed) >= grace_ns)
                for (double& e : excitation_) e *= decay;
            break;
    }
}

void Simulator::write_ctrl_to_data() {
    const uint32_t nu = model_.dims().nu;
    for (uint32_t i = 0; i < nu; ++i) {
        d_->ctrl[model_.channels()[i].actuator_id] = excitation_[i];
    }
}

bool Simulator::run_frame(int64_t now_ns, state::StateSnapshot& out) {
    const mjModel* m = model_.handle();

    uint32_t frame_flags = 0;

    apply_activation(now_ns);
    write_ctrl_to_data();

    // Number of physics steps for this frame is derived so that simulated time
    // advanced per frame tracks the activation interval with no long-run drift,
    // regardless of the model timestep (not a fixed substep count).
    const uint32_t steps = stepper_.steps_for_next_frame();
    for (uint32_t k = 0; k < steps; ++k) {
        mj_step(m, d_);
    }

    // Numerical warnings produced during these substeps.
    const int wt = total_warnings(d_);
    if (wt > last_warning_total_) {
        counters_.numerical_warning += static_cast<uint64_t>(wt - last_warning_total_);
        last_warning_total_ = wt;
        frame_flags |= BIO_STATE_NUMERICAL_WARN;
    }
    if (!all_finite(d_->qpos, m->nq) || !all_finite(d_->qvel, m->nv)) {
        diverged_ = true;
        frame_flags |= BIO_STATE_DIVERGED;
    }

    // Missing-input flags for this frame.
    const bool missing = (applied_wall_ns_ != now_ns); // no fresh frame applied now
    if (missing && have_applied_) {
        frame_flags |= BIO_STATE_MISSING_INPUT;
        if (cfg_.missing_policy == BIO_MISSING_DECAY ||
            (cfg_.missing_policy == BIO_MISSING_HOLD_THEN_DECAY &&
             (now_ns - last_fresh_wall_ns_) >= cfg_.missing_grace_ms * 1e6))
            frame_flags |= BIO_STATE_DECAYING;
    }

    ++frame_index_;
    counters_.frame_index = frame_index_;

    state::extract(m, d_, model_.site_ids(), cfg_.emit_qacc, out);

    out.flags = frame_flags | BIO_STATE_VALID;
    out.applied_sequence = applied_sequence_;
    out.input_source_time_ns = input_source_time_ns_;
    out.applied_wall_ns = applied_wall_ns_;
    out.sim_time_s = d_->time;
    out.sim_time_ns = static_cast<int64_t>(d_->time * 1e9);
    out.produced_wall_ns = now_ns;
    out.input_age_ns = have_applied_ ? (now_ns - input_source_time_ns_) : 0;
    out.counters = counters_;

    return !diverged_;
}

void Simulator::snapshot_only(int64_t now_ns, state::StateSnapshot& out) {
    const mjModel* m = model_.handle();
    state::extract(m, d_, model_.site_ids(), cfg_.emit_qacc, out);
    out.flags = BIO_STATE_VALID | (diverged_ ? BIO_STATE_DIVERGED : 0u);
    out.applied_sequence = applied_sequence_;
    out.input_source_time_ns = input_source_time_ns_;
    out.applied_wall_ns = applied_wall_ns_;
    out.sim_time_s = d_->time;
    out.sim_time_ns = static_cast<int64_t>(d_->time * 1e9);
    out.produced_wall_ns = now_ns;
    out.input_age_ns = have_applied_ ? (now_ns - input_source_time_ns_) : 0;
    out.counters = counters_;
}

size_t Simulator::serialize(uint8_t* buf, size_t cap) const {
    const mjModel* m = model_.handle();
    const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
    const size_t bytes = static_cast<size_t>(nstate) * sizeof(mjtNum);
    if (buf && cap >= bytes) {
        // mj_getState writes mjtNum; buffer may be unaligned, so stage locally.
        std::vector<mjtNum> tmp(static_cast<size_t>(nstate));
        mj_getState(m, d_, tmp.data(), mjSTATE_INTEGRATION);
        std::memcpy(buf, tmp.data(), bytes);
    }
    return bytes;
}

bool Simulator::deserialize(const uint8_t* buf, size_t size) {
    const mjModel* m = model_.handle();
    const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
    const size_t bytes = static_cast<size_t>(nstate) * sizeof(mjtNum);
    if (!buf || size != bytes) return false;
    std::vector<mjtNum> tmp(static_cast<size_t>(nstate));
    std::memcpy(tmp.data(), buf, bytes);
    mj_setState(m, d_, tmp.data(), mjSTATE_INTEGRATION);
    mj_forward(m, d_);
    diverged_ = false;
    last_warning_total_ = total_warnings(d_);
    return true;
}

} // namespace biomech::sim
