#include "simulation/simulator.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "afferent/afferent_extractor.hpp"
#include "inverse/cmc_trajectory.hpp"
#include "inverse/kinematic_fit.hpp"
#include "inverse/static_optimization.hpp"
#include "state/state_extractor.hpp"

namespace biomech::sim {
namespace {

int total_warnings(const mjData* d) {
    int total = 0;
    for (int i = 0; i < mjNWARNING; ++i) total += d->warning[i].number;
    return total;
}

bool all_finite(const double* v, size_t n) {
    for (size_t i = 0; i < n; ++i)
        if (!std::isfinite(v[i])) return false;
    return true;
}

}  // namespace

Simulator::Simulator(Model& model, transport::SpscActivationRing& ring,
                     transport::SpscActivationRing& fusimotor_ring, const SimConfig& cfg,
                     std::string& error)
    : model_(model), ring_(ring), fusimotor_ring_(fusimotor_ring), cfg_(cfg) {
    stepper_.configure(cfg_.frame_interval_s, model_.timestep_s());
    d_ = mj_makeData(model_.handle());
    if (!d_) {
        error = "mj_makeData failed";
        return;
    }
    excitation_.assign(model_.dims().nu, 0.0);
    last_validity_.assign(model_.dims().nu, 1);
    last_warning_total_ = total_warnings(d_);

    // Extrinsic-force / scene staging buffers, sized to the immutable model.
    const mjModel* m = model_.handle();
    staged_mocap_pos_.assign(static_cast<size_t>(m->nmocap) * 3, 0.0);
    staged_mocap_quat_.assign(static_cast<size_t>(m->nmocap) * 4, 0.0);
    mocap_set_.assign(static_cast<size_t>(m->nmocap), 0);
    staged_xfrc_.assign(static_cast<size_t>(m->nbody) * 6, 0.0);

    // Per-spindle fusimotor gamma, default full drive (1.0) so STATIC_BIAS fires
    // at the paper's static bias before any explicit gamma arrives.
    fusimotor_.assign(model_.spindle_muscles().size(), 1.0);
}

Simulator::~Simulator() {
    if (d_) mj_deleteData(d_);
    if (inv_d_) mj_deleteData(inv_d_);  // scratch for inverse activation (ABI minor 4)
    if (fit_d_) mj_deleteData(fit_d_);  // scratch for external kinematic fit (ABI minor 7)
    if (cmc_d_) mj_deleteData(cmc_d_);  // scratch for CMC trajectory solve (ABI minor 8)
    if (pose_d_) mj_deleteData(pose_d_); // scratch for arbitrary pose evaluation (ABI minor 10)
}

void Simulator::reset(int keyframe_index, bool clear_counters) {
    if (keyframe_index >= 0 && keyframe_index < model_.handle()->nkey) {
        mj_resetDataKeyframe(model_.handle(), d_, keyframe_index);
    } else {
        mj_resetData(model_.handle(), d_);
    }
    mj_forward(model_.handle(), d_);  // consistent derived quantities for first snapshot

    std::fill(excitation_.begin(), excitation_.end(), 0.0);
    std::fill(last_validity_.begin(), last_validity_.end(), uint8_t{1});
    std::fill(fusimotor_.begin(), fusimotor_.end(), 1.0);  // back to full static drive
    have_applied_ = false;
    applied_sequence_ = 0;
    input_source_time_ns_ = 0;
    applied_wall_ns_ = 0;
    last_fresh_wall_ns_ = 0;
    newest_source_time_ns_ = 0;
    diverged_ = false;
    fit_pending_ = false;  // drop any staged kinematic-fit candidate (ABI minor 7)
    last_warning_total_ = total_warnings(d_);
    stepper_.reset();  // restart the substep accumulator with sim time (d_->time == 0)
    if (clear_counters) counters_ = state::Counters{};
}

void Simulator::apply_activation(int64_t now_ns) {
    const uint32_t nu = model_.dims().nu;
    const double stale_ns = cfg_.stale_threshold_ms * 1e6;
    bool applied_fresh = false;

    if (ring_.pop_latest(scratch_, &counters_.dropped_input)) {
        const bool bad_count = (scratch_.channel_count != nu);
        const bool out_of_order = have_applied_ && (scratch_.sequence <= applied_sequence_);
        const bool stale =
            have_applied_ &&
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
                if (!valid) continue;  // hold this channel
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

    if (applied_fresh) return;  // fresh input this frame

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
            break;  // keep excitation_ unchanged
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

void Simulator::apply_fusimotor() {
    // Latest-wins drain of the fusimotor ring into the persistent per-spindle
    // gamma. Only EXPLICIT mode consumes it, but draining unconditionally keeps
    // the ring from filling if a caller submits in another mode. Mismatched
    // counts are ignored (the runtime already rejects those at submit time).
    uint64_t skipped = 0;
    if (fusimotor_ring_.pop_latest(fusi_scratch_, &skipped)) {
        if (fusi_scratch_.channel_count == fusimotor_.size()) {
            for (size_t i = 0; i < fusimotor_.size(); ++i)
                fusimotor_[i] = fusi_scratch_.excitation[i];
        }
    }
}

void Simulator::apply_extrinsic() {
    mjModel* m = model_.handle();

    // Kinematically-anchored scene primitives: copy each caller-placed mocap pose
    // into mjData (mocap bodies are driven purely by mocap_pos/quat).
    for (int i = 0; i < m->nmocap; ++i) {
        if (!mocap_set_[i]) continue;
        d_->mocap_pos[3 * i + 0] = staged_mocap_pos_[3 * i + 0];
        d_->mocap_pos[3 * i + 1] = staged_mocap_pos_[3 * i + 1];
        d_->mocap_pos[3 * i + 2] = staged_mocap_pos_[3 * i + 2];
        d_->mocap_quat[4 * i + 0] = staged_mocap_quat_[4 * i + 0];
        d_->mocap_quat[4 * i + 1] = staged_mocap_quat_[4 * i + 1];
        d_->mocap_quat[4 * i + 2] = staged_mocap_quat_[4 * i + 2];
        d_->mocap_quat[4 * i + 3] = staged_mocap_quat_[4 * i + 3];
    }

    // Persistent external wrenches. MuJoCo never auto-clears xfrc_applied, so we
    // own the whole buffer: copying the staged copy each frame makes a cleared
    // (zeroed) entry actually zero the applied force, and a held load persist.
    if (any_xfrc_)
        std::memcpy(d_->xfrc_applied, staged_xfrc_.data(), staged_xfrc_.size() * sizeof(double));

    // Global gravity override (model field, safe to mutate between steps).
    if (gravity_set_) {
        m->opt.gravity[0] = staged_gravity_[0];
        m->opt.gravity[1] = staged_gravity_[1];
        m->opt.gravity[2] = staged_gravity_[2];
    }
}

void Simulator::extract_afferents(state::StateSnapshot& out) {
    const auto& muscles = model_.spindle_muscles();
    if (muscles.empty()) {
        out.afferent_ia.clear();
        return;
    }

    // Map the ABI fusimotor mode to the spindle model's mode plus the gamma / EMG
    // drive sources. OFF -> NaN (block unavailable). STATIC_BIAS -> full static
    // bias (gamma defaults to 1.0). FROM_ALPHA -> static bias + an alpha/EMG-linked
    // term taken from each muscle's applied excitation. EXPLICIT -> static bias
    // scaled by the caller-supplied per-spindle gamma.
    afferent::FusimotorMode amode = afferent::FusimotorMode::kDisabled;
    const std::vector<double>* gamma = nullptr;
    static const std::vector<double> kEmpty;

    switch (cfg_.fusimotor_mode) {
        case BIO_FUSIMOTOR_OFF:
            out.afferent_ia.assign(muscles.size(), std::nan(""));
            return;
        case BIO_FUSIMOTOR_STATIC_BIAS:
            amode = afferent::FusimotorMode::kStaticBias;
            gamma = &kEmpty;  // gamma = 1.0
            break;
        case BIO_FUSIMOTOR_FROM_ALPHA:
            amode = afferent::FusimotorMode::kLinkedEmg;
            gamma = &kEmpty;  // gamma = 1.0; EMG carries the dynamic term
            emg_scratch_.resize(muscles.size());
            for (size_t k = 0; k < muscles.size(); ++k)
                emg_scratch_[k] = excitation_[muscles[k].actuator_id];
            break;
        case BIO_FUSIMOTOR_EXPLICIT:
        default:
            amode = afferent::FusimotorMode::kStaticBias;
            gamma = &fusimotor_;
            break;
    }

    const std::vector<double>& emg =
        (cfg_.fusimotor_mode == BIO_FUSIMOTOR_FROM_ALPHA) ? emg_scratch_ : kEmpty;
    afferent::extract_ia(d_, muscles, amode, *gamma, emg, out.afferent_ia);
}

int Simulator::set_mocap_pose(uint32_t mocap_index, const double pos[3],
                              const double quat_wxyz[4]) {
    const mjModel* m = model_.handle();
    if (!pos || !quat_wxyz || mocap_index >= static_cast<uint32_t>(m->nmocap))
        return BIO_ERR_INVALID_ARGUMENT;
    const uint32_t i = mocap_index;
    staged_mocap_pos_[3 * i + 0] = pos[0];
    staged_mocap_pos_[3 * i + 1] = pos[1];
    staged_mocap_pos_[3 * i + 2] = pos[2];
    double q[4] = {quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]};
    if (mju_normalize4(q) < mjMINVAL) {
        q[0] = 1.0;
        q[1] = q[2] = q[3] = 0.0;
    }
    staged_mocap_quat_[4 * i + 0] = q[0];
    staged_mocap_quat_[4 * i + 1] = q[1];
    staged_mocap_quat_[4 * i + 2] = q[2];
    staged_mocap_quat_[4 * i + 3] = q[3];
    mocap_set_[i] = 1;
    return BIO_OK;
}

int Simulator::set_body_wrench(uint32_t body_index, const double force[3], const double torque[3]) {
    const mjModel* m = model_.handle();
    // Body 0 is the world body; applying a wrench to it is meaningless.
    if (!force || !torque || body_index == 0 || body_index >= static_cast<uint32_t>(m->nbody))
        return BIO_ERR_INVALID_ARGUMENT;
    const uint32_t b = body_index;
    staged_xfrc_[6 * b + 0] = force[0];
    staged_xfrc_[6 * b + 1] = force[1];
    staged_xfrc_[6 * b + 2] = force[2];
    staged_xfrc_[6 * b + 3] = torque[0];
    staged_xfrc_[6 * b + 4] = torque[1];
    staged_xfrc_[6 * b + 5] = torque[2];
    any_xfrc_ = true;
    return BIO_OK;
}

int Simulator::set_gravity(const double gravity[3]) {
    if (!gravity) return BIO_ERR_INVALID_ARGUMENT;
    staged_gravity_[0] = gravity[0];
    staged_gravity_[1] = gravity[1];
    staged_gravity_[2] = gravity[2];
    gravity_set_ = true;
    return BIO_OK;
}

// --- Inverse activation (ABI minor 4) --------------------------------------
// Everything below runs on inv_d_ (a scratch mjData distinct from the live d_),
// called by the runtime under sim_mutex_, so it never perturbs the forward path.

mjData* Simulator::inverse_scratch() {
    if (!inv_d_) inv_d_ = mj_makeData(model_.handle());
    return inv_d_;
}

int Simulator::solve_inverse_on_scratch(double* out_activation, uint32_t nu) {
    mjModel* m = model_.handle();
    mjData* s = inv_d_;

    // Inverse dynamics: qfrc_inverse is the generalized force the actuators (and
    // any applied/external force -- zero on the scratch) must supply to realize
    // the scratch qacc at the scratch qpos/qvel. It already nets out gravity,
    // passive, bias (Coriolis/centrifugal), so requiring the muscles to produce it
    // yields the correct antigravity activation. It also populates the transmission
    // moments and actuator length/velocity used below.
    mj_inverse(m, s);
    return solve_static_opt_on_scratch(s, s->qfrc_inverse, out_activation, nu);
}

int Simulator::solve_static_opt_on_scratch(mjData* s, const double* rhs, double* out_activation,
                                           uint32_t nu, const double* weights,
                                           const uint8_t* constrained_dofs) {
    mjModel* m = model_.handle();
    const int nv = m->nv;
    const int NU = m->nu;

    // Actuated relation: qfrc_actuator[dof] = sum_i moment_{i,dof} * force_i, with
    // muscle force_i = gain_i(l,v) * a_i + bias_i(l) (MuJoCo's affine-in-activation
    // model; gain from the force-length-velocity curve, bias the passive force).
    // Fold gain into A and move bias to the RHS so the decision variable is a_i:
    //   A[dof,i] = moment_{i,dof} * gain_i ,
    //   b[dof]   = qfrc_inverse[dof] - sum_i moment_{i,dof} * bias_i .
    // Then solve_static_optimization resolves the redundancy (min sum a_i^2).
    std::vector<double> A(static_cast<size_t>(nv) * NU, 0.0);
    std::vector<double> b(static_cast<size_t>(nv));
    for (int j = 0; j < nv; ++j) b[j] = rhs[j];

    for (int i = 0; i < NU; ++i) {
        const double len = s->actuator_length[i];
        const double vel = s->actuator_velocity[i];
        const double* gp = m->actuator_gainprm + static_cast<size_t>(i) * mjNGAIN;
        const double* bp = m->actuator_biasprm + static_cast<size_t>(i) * mjNBIAS;
        const double* lr = m->actuator_lengthrange + static_cast<size_t>(i) * 2;
        const double acc0 = m->actuator_acc0[i];

        double gain = 0.0;
        switch (m->actuator_gaintype[i]) {
            case mjGAIN_MUSCLE:
                gain = mju_muscleGain(len, vel, lr, acc0, gp);
                break;
            case mjGAIN_AFFINE:
                gain = gp[0] + gp[1] * len + gp[2] * vel;
                break;
            case mjGAIN_FIXED:
            default:
                gain = gp[0];
                break;  // FIXED / USER fallback: constant gain
        }
        double bias = 0.0;
        switch (m->actuator_biastype[i]) {
            case mjBIAS_MUSCLE:
                bias = mju_muscleBias(len, lr, acc0, bp);
                break;
            case mjBIAS_AFFINE:
                bias = bp[0] + bp[1] * len + bp[2] * vel;
                break;
            case mjBIAS_NONE:
            default:
                bias = 0.0;
                break;
        }

        // Sparse transmission moment row for actuator i.
        const int nnz = s->moment_rownnz[i];
        const int adr = s->moment_rowadr[i];
        for (int k = 0; k < nnz; ++k) {
            const int dof = s->moment_colind[adr + k];
            const double mmt = s->actuator_moment[adr + k];
            A[static_cast<size_t>(dof) * NU + i] = mmt * gain;
            b[static_cast<size_t>(dof)] -= mmt * bias;
        }
    }

    // Free DOFs: where constrained_dofs[j] == 0, drop that row entirely (zero its A
    // row and b) so it imposes no constraint -- the target is enforced only on the
    // selected DOFs and muscle side-effects elsewhere are neither required nor
    // penalized. NULL keeps every DOF constrained.
    if (constrained_dofs) {
        for (int j = 0; j < nv; ++j) {
            if (constrained_dofs[j]) continue;
            b[static_cast<size_t>(j)] = 0.0;
            for (int i = 0; i < NU; ++i) A[static_cast<size_t>(j) * NU + i] = 0.0;
        }
    }

    // Feasibility tolerance scaled to the target generalized-force magnitude: a
    // fixed absolute tolerance would be too tight for large torques and too loose
    // for tiny ones. 0.1% of ||b|| with a small absolute floor.
    double bn = 0.0;
    for (int j = 0; j < nv; ++j) bn += b[j] * b[j];
    bn = std::sqrt(bn);

    inverse::StaticOptOptions opt;
    opt.feasibility_tol = std::max(1e-6, 1e-3 * bn);
    const inverse::StaticOptResult r = inverse::solve_static_optimization(
        A.data(), nv, NU, b.data(), weights, out_activation, opt);
    (void)nu;  // nu == NU, validated by the caller
    return r.feasible ? BIO_OK : BIO_ERR_INFEASIBLE;
}

int Simulator::inverse_activation(const double* qpos, uint32_t nq, const double* qvel,
                                  const double* qacc, uint32_t nv, double* out_activation,
                                  uint32_t nu) {
    mjModel* m = model_.handle();
    if (!qpos || !out_activation) return BIO_ERR_INVALID_ARGUMENT;
    if (nq != static_cast<uint32_t>(m->nq) || nv != static_cast<uint32_t>(m->nv) ||
        nu != static_cast<uint32_t>(m->nu))
        return BIO_ERR_INVALID_ARGUMENT;
    mjData* s = inverse_scratch();
    if (!s) return BIO_ERR_INTERNAL;

    mj_resetData(m, s);  // clean baseline: act/warmstart/applied all zero
    std::memcpy(s->qpos, qpos, sizeof(double) * nq);
    if (qvel) std::memcpy(s->qvel, qvel, sizeof(double) * nv);  // else 0 (quasi-static)
    if (qacc) std::memcpy(s->qacc, qacc, sizeof(double) * nv);  // else 0 (hold)
    return solve_inverse_on_scratch(out_activation, nu);
}

int Simulator::inverse_activation_for_joints(const uint32_t* joint_index, const double* value,
                                             uint32_t count, int normalized, double* out_activation,
                                             uint32_t nu) {
    mjModel* m = model_.handle();
    if (!out_activation) return BIO_ERR_INVALID_ARGUMENT;
    if (nu != static_cast<uint32_t>(m->nu)) return BIO_ERR_INVALID_ARGUMENT;
    if (count > 0 && (!joint_index || !value)) return BIO_ERR_INVALID_ARGUMENT;
    mjData* s = inverse_scratch();
    if (!s) return BIO_ERR_INTERNAL;

    mj_resetData(m, s);
    // Rest pose: keyframe 0 if the model ships one, else qpos0. qvel/qacc stay 0
    // (a static hold), so the solve returns the activation that holds this posture.
    if (m->nkey > 0)
        std::memcpy(s->qpos, m->key_qpos, sizeof(double) * m->nq);
    else
        std::memcpy(s->qpos, m->qpos0, sizeof(double) * m->nq);

    for (uint32_t k = 0; k < count; ++k) {
        const uint32_t jid = joint_index[k];
        if (jid >= static_cast<uint32_t>(m->njnt)) return BIO_ERR_INVALID_ARGUMENT;
        const int jt = m->jnt_type[jid];
        // Single-DOF joints only: their coordinate maps to one qpos slot, so a
        // scalar (absolute or normalized) target is well-defined.
        if (jt != mjJNT_HINGE && jt != mjJNT_SLIDE) return BIO_ERR_INVALID_ARGUMENT;
        const int adr = m->jnt_qposadr[jid];
        double v = value[k];
        if (normalized) {
            const double lo = m->jnt_range[2 * jid + 0];
            const double hi = m->jnt_range[2 * jid + 1];
            if (!m->jnt_limited[jid] || !(hi > lo)) return BIO_ERR_INVALID_ARGUMENT;
            v = lo + v * (hi - lo);
        }
        s->qpos[adr] = v;
    }
    return solve_inverse_on_scratch(out_activation, nu);
}

int Simulator::solve_activation_for_generalized_force(const double* qpos, uint32_t nq,
                                                      const double* qfrc, uint32_t nv,
                                                      double* out_activation, uint32_t nu,
                                                      const double* activation_weights,
                                                      const uint8_t* constrained_dofs) {
    mjModel* m = model_.handle();
    if (!qpos || !qfrc || !out_activation) return BIO_ERR_INVALID_ARGUMENT;
    if (nq != static_cast<uint32_t>(m->nq) || nv != static_cast<uint32_t>(m->nv) ||
        nu != static_cast<uint32_t>(m->nu))
        return BIO_ERR_INVALID_ARGUMENT;
    mjData* s = inverse_scratch();
    if (!s) return BIO_ERR_INTERNAL;

    mj_resetData(m, s);  // clean baseline: act/warmstart/applied all zero
    std::memcpy(s->qpos, qpos, sizeof(double) * nq);
    // Isometric: qvel = qacc = 0 (mj_resetData zeroed them). mj_inverse evaluates
    // the transmission (moment arms, actuator length/velocity) at this posture; its
    // qfrc_inverse is the gravity+passive hold torque, which we DISCARD -- the
    // caller's `qfrc` is used verbatim as the static-optimization target so a
    // zero-at-rest voluntary torque yields a zero-at-rest activation. Optional
    // per-actuator cost weights steer the redundancy (e.g. off unobservable muscles).
    mj_inverse(m, s);
    return solve_static_opt_on_scratch(s, qfrc, out_activation, nu, activation_weights,
                                       constrained_dofs);
}

int Simulator::bias_force(const double* qpos, uint32_t nq, double* out_qfrc, uint32_t nv) {
    mjModel* m = model_.handle();
    if (!qpos || !out_qfrc) return BIO_ERR_INVALID_ARGUMENT;
    if (nq != static_cast<uint32_t>(m->nq) || nv != static_cast<uint32_t>(m->nv))
        return BIO_ERR_INVALID_ARGUMENT;
    mjData* s = inverse_scratch();
    if (!s) return BIO_ERR_INTERNAL;

    mj_resetData(m, s);
    std::memcpy(s->qpos, qpos, sizeof(double) * nq);
    // qvel = qacc = 0 -> qfrc_inverse is exactly the gravity + passive generalized
    // force required to hold the model statically at this posture.
    mj_inverse(m, s);
    std::memcpy(out_qfrc, s->qfrc_inverse, sizeof(double) * nv);
    return BIO_OK;
}

// --- Computed-muscle-control trajectory (ABI minor 8) -----------------------
// Dedicated cmc_d_ discipline: the buffered analysis never reads or writes the
// live integration state, inv_d_, fit_d_, or either lock-free transport.

mjData* Simulator::cmc_scratch() {
    if (!cmc_d_) cmc_d_ = mj_makeData(model_.handle());
    return cmc_d_;
}

int Simulator::solve_cmc_trajectory(const BioCmcTrajectoryInput& input,
                                    const BioCmcOptions& options, double* out_activation,
                                    CmcResult& out) {
    mjModel* m = model_.handle();
    const uint32_t nq = static_cast<uint32_t>(m->nq);
    const uint32_t nv = static_cast<uint32_t>(m->nv);
    const uint32_t nu = static_cast<uint32_t>(m->nu);
    const uint32_t nf = input.nframes;
    if (!input.qpos_frames || !input.timestamps_ns || !out_activation || nf < 3 || nf > 4096 ||
        input.nq != nq || input.nv != nv)
        return BIO_ERR_INVALID_ARGUMENT;
    if (!all_finite(input.qpos_frames, static_cast<size_t>(nf) * nq) ||
        (input.qvel_frames && !all_finite(input.qvel_frames, static_cast<size_t>(nf) * nv)) ||
        (input.qacc_frames && !all_finite(input.qacc_frames, static_cast<size_t>(nf) * nv)))
        return BIO_ERR_INVALID_ARGUMENT;
    for (uint32_t frame = 1; frame < nf; ++frame) {
        if (input.timestamps_ns[frame] <= input.timestamps_ns[frame - 1])
            return BIO_ERR_INVALID_ARGUMENT;
        const uint64_t interval_ns = static_cast<uint64_t>(input.timestamps_ns[frame]) -
                                     static_cast<uint64_t>(input.timestamps_ns[frame - 1]);
        if (interval_ns > 1'000'000'000ull) return BIO_ERR_INVALID_ARGUMENT;
    }

    const uint32_t window = options.smoothing_window;
    const uint32_t order = options.polynomial_order;
    if (window < 3 || window > 15 || order < 2 || order > 5 || order >= window ||
        !std::isfinite(options.kp) || !std::isfinite(options.kv) || options.kp < 0.0 ||
        options.kv < 0.0 || !std::isfinite(options.co_contraction_prior) ||
        options.co_contraction_prior < 0.0 || options.co_contraction_prior >= 1.0 ||
        options.activation_substeps == 0 || options.activation_substeps > 128 ||
        !std::isfinite(options.speed_minima_threshold) || options.speed_minima_threshold < 0.0 ||
        options.speed_minima_threshold > 1.0)
        return BIO_ERR_INVALID_ARGUMENT;
    if (options.activation_weights) {
        for (uint32_t i = 0; i < nu; ++i)
            if (!(options.activation_weights[i] > 0.0) ||
                !std::isfinite(options.activation_weights[i]))
                return BIO_ERR_INVALID_ARGUMENT;
    }

    // Express each qpos relative to frame zero in MuJoCo's nv-dimensional tangent
    // space. This makes the local-polynomial derivative valid for quaternion/free
    // joints where nq != nv and component-wise qpos differentiation is invalid.
    std::vector<double> tangent(static_cast<size_t>(nf) * nv, 0.0);
    for (uint32_t frame = 1; frame < nf; ++frame) {
        mj_differentiatePos(m, tangent.data() + static_cast<size_t>(frame) * nv, 1.0,
                            input.qpos_frames, input.qpos_frames + static_cast<size_t>(frame) * nq);
    }

    std::vector<double> qvel(static_cast<size_t>(nf) * nv, 0.0);
    std::vector<double> qacc(static_cast<size_t>(nf) * nv, 0.0);
    std::vector<double> derivative_scratch(static_cast<size_t>(nf) * nv, 0.0);
    if (input.qvel_frames) {
        std::memcpy(qvel.data(), input.qvel_frames, sizeof(double) * qvel.size());
        if (input.qacc_frames) {
            std::memcpy(qacc.data(), input.qacc_frames, sizeof(double) * qacc.size());
        } else if (!inverse::local_polynomial_derivatives(qvel.data(), input.timestamps_ns, nf, nv,
                                                          window, order, qacc.data(),
                                                          derivative_scratch.data())) {
            return BIO_ERR_INVALID_ARGUMENT;
        }
    } else {
        if (!inverse::local_polynomial_derivatives(tangent.data(), input.timestamps_ns, nf, nv,
                                                   window, order, qvel.data(), qacc.data()))
            return BIO_ERR_INVALID_ARGUMENT;
        if (input.qacc_frames)
            std::memcpy(qacc.data(), input.qacc_frames, sizeof(double) * qacc.size());
    }

    std::vector<inverse::CmcSegment> segments;
    if (options.segmentation_mode == BIO_CMC_SEGMENT_NONE) {
        segments.push_back({0, nf - 1});
    } else if (options.segmentation_mode == BIO_CMC_SEGMENT_CALLER) {
        if (!input.sub_movements || input.sub_movement_count == 0) return BIO_ERR_INVALID_ARGUMENT;
        uint32_t expected_start = 0;
        for (uint32_t i = 0; i < input.sub_movement_count; ++i) {
            const BioSubMovement& supplied = input.sub_movements[i];
            if (supplied.struct_size < sizeof(BioSubMovement) || supplied.reserved != 0 ||
                supplied.start_frame != expected_start ||
                supplied.end_frame < supplied.start_frame || supplied.end_frame >= nf)
                return BIO_ERR_INVALID_ARGUMENT;
            segments.push_back({supplied.start_frame, supplied.end_frame});
            expected_start = supplied.end_frame + 1;
        }
        if (expected_start != nf) return BIO_ERR_INVALID_ARGUMENT;
    } else if (options.segmentation_mode == BIO_CMC_SEGMENT_RUNTIME) {
        segments = inverse::segment_speed_minima(qvel.data(), nf, nv, options.min_segment_frames,
                                                 options.speed_minima_threshold);
        if (segments.empty()) return BIO_ERR_INVALID_ARGUMENT;
    } else {
        return BIO_ERR_INVALID_ARGUMENT;
    }

    std::fill(out_activation, out_activation + static_cast<size_t>(nf) * nu, 0.0);
    out = CmcResult{};
    out.tracking_residual.assign(nf, 0.0);
    out.sub_movement_count = static_cast<uint32_t>(segments.size());
    for (const inverse::CmcSegment& segment : segments) {
        const uint32_t frames = segment.end_frame - segment.start_frame;
        out.analysis_lookahead_frames = std::max(out.analysis_lookahead_frames, frames);
        out.analysis_latency_ns =
            std::max(out.analysis_latency_ns, input.timestamps_ns[segment.end_frame] -
                                                  input.timestamps_ns[segment.start_frame]);
    }

    mjData* s = cmc_scratch();
    if (!s) return BIO_ERR_INTERNAL;
    std::vector<double> qpos_error(nv, 0.0);
    std::vector<double> desired_qacc(nv, 0.0);
    bool any_infeasible = false;
    double residual_squared = 0.0;

    for (const inverse::CmcSegment& segment : segments) {
        mj_resetData(m, s);
        const size_t first_q = static_cast<size_t>(segment.start_frame) * nq;
        const size_t first_v = static_cast<size_t>(segment.start_frame) * nv;
        std::memcpy(s->qpos, input.qpos_frames + first_q, sizeof(double) * nq);
        std::memcpy(s->qvel, qvel.data() + first_v, sizeof(double) * nv);
        mj_forward(m, s);

        for (uint32_t frame = segment.start_frame; frame <= segment.end_frame; ++frame) {
            const size_t qoff = static_cast<size_t>(frame) * nq;
            const size_t voff = static_cast<size_t>(frame) * nv;
            const size_t aoff = static_cast<size_t>(frame) * nu;
            mj_differentiatePos(m, qpos_error.data(), 1.0, s->qpos, input.qpos_frames + qoff);
            double frame_error_squared = 0.0;
            for (uint32_t dof = 0; dof < nv; ++dof)
                frame_error_squared += qpos_error[dof] * qpos_error[dof];
            out.tracking_residual[frame] = std::sqrt(frame_error_squared / nv);
            residual_squared += frame_error_squared;

            inverse::computed_torque_acceleration(qacc.data() + voff, qvel.data() + voff, s->qvel,
                                                  qpos_error.data(), nv, options.kp, options.kv,
                                                  desired_qacc.data());
            std::memcpy(s->qacc, desired_qacc.data(), sizeof(double) * nv);
            mj_inverse(m, s);
            const int solve_status =
                solve_static_opt_on_scratch(s, s->qfrc_inverse, out_activation + aoff, nu,
                                            options.activation_weights, options.constrained_dofs);
            if (solve_status == BIO_ERR_INFEASIBLE) {
                any_infeasible = true;
                ++out.infeasible_frame_count;
            } else if (solve_status != BIO_OK) {
                return solve_status;
            }

            for (uint32_t actuator = 0; actuator < nu; ++actuator) {
                double& activation = out_activation[aoff + actuator];
                if (options.co_contraction_prior > 0.0) {
                    activation = options.co_contraction_prior +
                                 (1.0 - options.co_contraction_prior) * activation;
                }
                activation = std::clamp(activation, 0.0, 1.0);
                if (activation >= 1.0 - 1e-9) ++out.saturated_actuator_count;
                s->ctrl[actuator] = activation;
            }

            if (frame < segment.end_frame) {
                const double interval_s = static_cast<double>(input.timestamps_ns[frame + 1] -
                                                              input.timestamps_ns[frame]) *
                                          1e-9;
                const double saved_timestep = m->opt.timestep;
                m->opt.timestep = interval_s / options.activation_substeps;
                for (uint32_t substep = 0; substep < options.activation_substeps; ++substep)
                    mj_step(m, s);
                m->opt.timestep = saved_timestep;
                if (!all_finite(s->qpos, m->nq) || !all_finite(s->qvel, m->nv)) {
                    any_infeasible = true;
                    if (solve_status != BIO_ERR_INFEASIBLE) ++out.infeasible_frame_count;
                    // Preserve the always-written best-effort contract: re-anchor
                    // the scratch replay at the next reference and continue.
                    mj_resetData(m, s);
                    std::memcpy(s->qpos, input.qpos_frames + qoff + nq, sizeof(double) * nq);
                    std::memcpy(s->qvel, qvel.data() + voff + nv, sizeof(double) * nv);
                    mj_forward(m, s);
                }
            }
        }
    }

    out.tracking_residual_rms =
        std::sqrt(residual_squared / (static_cast<double>(nf) * static_cast<double>(nv)));
    return any_infeasible ? BIO_ERR_INFEASIBLE : BIO_OK;
}

// --- External kinematic fit (ABI minor 7) ----------------------------------
// Registration of the model to external observations. Everything below runs on
// fit_d_ (a scratch mjData distinct from the live d_ and the inverse inv_d_),
// called by the runtime under sim_mutex_, so it never perturbs the forward path.

mjData* Simulator::fit_scratch() {
    if (!fit_d_) fit_d_ = mj_makeData(model_.handle());
    return fit_d_;
}

namespace {
bool finite2(const float* p) {
    return std::isfinite(p[0]) && std::isfinite(p[1]);
}
bool finite3(const float* p) {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
}
}  // namespace

int Simulator::fit_observations(const BioObservationBatch& batch, const BioFitOptions& opts,
                                FitResult& out) {
    mjModel* m = model_.handle();
    const int nq = m->nq;
    const int nv = m->nv;

    // ---- validate the batch structurally --------------------------------------
    if (batch.observation_count == 0 || !batch.observations) return BIO_ERR_INVALID_ARGUMENT;
    if (batch.space != BIO_OBS_SPACE_IMAGE_2D && batch.space != BIO_OBS_SPACE_WORLD_3D)
        return BIO_ERR_INVALID_ARGUMENT;
    const bool image = (batch.space == BIO_OBS_SPACE_IMAGE_2D);

    inverse::FitCamera cam;
    if (image) {
        const BioCameraMetadata* c = batch.camera;
        if (!c) return BIO_ERR_INVALID_ARGUMENT;
        const bool finite_intr = std::isfinite(c->fx) && std::isfinite(c->fy) &&
                                 std::isfinite(c->cx) && std::isfinite(c->cy);
        bool finite_ext = true;
        for (int i = 0; i < 4; ++i)
            finite_ext = finite_ext && std::isfinite(c->cam_from_world_quat[i]);
        for (int i = 0; i < 3; ++i)
            finite_ext = finite_ext && std::isfinite(c->cam_from_world_pos[i]);
        if (!finite_intr || !finite_ext) return BIO_ERR_INVALID_ARGUMENT;
        double q[4] = {c->cam_from_world_quat[0], c->cam_from_world_quat[1],
                       c->cam_from_world_quat[2], c->cam_from_world_quat[3]};
        if (mju_normalize4(q) < mjMINVAL) {
            q[0] = 1.0;
            q[1] = q[2] = q[3] = 0.0;
        }
        mju_quat2Mat(cam.R_cw, q);
        cam.t_cw[0] = c->cam_from_world_pos[0];
        cam.t_cw[1] = c->cam_from_world_pos[1];
        cam.t_cw[2] = c->cam_from_world_pos[2];
        cam.fx = c->fx;
        cam.fy = c->fy;
        cam.cx = c->cx;
        cam.cy = c->cy;
    }

    // ---- resolve observations: hard-reject unknown ids / non-finite points -----
    // A confidence <= 0 point is valid but counted as rejected and ignored.
    struct Active {
        uint32_t target_type;
        uint32_t target_id;
        double obs[3];
        double conf;
    };
    std::vector<Active> active;
    active.reserve(batch.observation_count);
    uint32_t rejected = 0;
    for (uint32_t i = 0; i < batch.observation_count; ++i) {
        const BioObservation& o = batch.observations[i];
        if (o.target_type == BIO_OBS_TARGET_SITE) {
            if (o.target_id >= static_cast<uint32_t>(m->nsite)) return BIO_ERR_INVALID_ARGUMENT;
        } else if (o.target_type == BIO_OBS_TARGET_BODY) {
            if (o.target_id >= static_cast<uint32_t>(m->nbody)) return BIO_ERR_INVALID_ARGUMENT;
        } else {
            return BIO_ERR_INVALID_ARGUMENT;  // unknown target kind
        }
        const bool ok_finite = image ? finite2(o.point) : finite3(o.point);
        if (!ok_finite) return BIO_ERR_INVALID_ARGUMENT;
        if (!(o.confidence > 0.0f)) {
            ++rejected;
            continue;
        }
        Active a;
        a.target_type = o.target_type;
        a.target_id = o.target_id;
        a.obs[0] = o.point[0];
        a.obs[1] = o.point[1];
        a.obs[2] = image ? 0.0 : o.point[2];
        a.conf = o.confidence;
        active.push_back(a);
    }

    // Fill the shape/id-level diagnostics regardless of the outcome below.
    out.qpos.assign(static_cast<size_t>(nq), 0.0);
    out.space = batch.space;
    out.observation_count = batch.observation_count;
    out.matched_count = static_cast<uint32_t>(active.size());
    out.rejected_count = rejected;
    out.iterations = 0;
    out.clamped_joint_count = 0;
    out.converged = 0;
    out.residual_rms_before = 0.0;
    out.residual_rms_after = 0.0;
    out.max_abs_dq = 0.0;
    out.base_sim_time_ns = static_cast<int64_t>(d_->time * 1e9);

    if (active.empty()) return BIO_ERR_INVALID_ARGUMENT;  // nothing to fit

    // ---- scratch: start from the CURRENT live posture --------------------------
    mjData* s = fit_scratch();
    if (!s) return BIO_ERR_INTERNAL;
    mj_resetData(m, s);
    std::memcpy(s->qpos, d_->qpos, sizeof(double) * nq);
    // Match the live mocap placement so mocap-anchored sites resolve identically.
    if (m->nmocap > 0) {
        std::memcpy(s->mocap_pos, d_->mocap_pos, sizeof(double) * m->nmocap * 3);
        std::memcpy(s->mocap_quat, d_->mocap_quat, sizeof(double) * m->nmocap * 4);
    }
    std::vector<double> base_qpos(s->qpos, s->qpos + nq);

    const inverse::FitSpace space =
        image ? inverse::FitSpace::kImage2D : inverse::FitSpace::kWorld3D;
    const inverse::FitCamera* camp = image ? &cam : nullptr;
    const uint32_t max_iter = opts.max_iterations ? opts.max_iterations : 16u;
    const double damping = opts.damping > 0.0 ? opts.damping : 1e-3;
    const double eps = opts.convergence_eps > 0.0 ? opts.convergence_eps : 1e-6;

    // Per-point world position + 3xnv Jacobian, reused across iterations.
    const size_t np = active.size();
    std::vector<double> jac(np * 3 * static_cast<size_t>(nv));
    std::vector<inverse::FitPoint> pts(np);
    std::vector<double> dq(nv);
    std::vector<uint8_t> joint_clamped(m->njnt, 0);

    auto assemble = [&]() {
        mj_kinematics(m, s);
        mj_comPos(m, s);  // populate cdof so the Jacobians are valid
        for (size_t k = 0; k < np; ++k) {
            const Active& a = active[k];
            double* jp = jac.data() + k * 3 * nv;
            const double* wp;
            if (a.target_type == BIO_OBS_TARGET_SITE) {
                wp = s->site_xpos + 3 * a.target_id;
                mj_jacSite(m, s, jp, nullptr, static_cast<int>(a.target_id));
            } else {
                wp = s->xpos + 3 * a.target_id;
                mj_jac(m, s, jp, nullptr, wp, static_cast<int>(a.target_id));
            }
            inverse::FitPoint& p = pts[k];
            p.world_pos[0] = wp[0];
            p.world_pos[1] = wp[1];
            p.world_pos[2] = wp[2];
            p.jac = jp;
            p.obs[0] = a.obs[0];
            p.obs[1] = a.obs[1];
            p.obs[2] = a.obs[2];
            p.confidence = a.conf;
        }
    };

    uint32_t iters = 0;
    bool converged = false;
    double first_rms = 0.0;
    for (uint32_t it = 0; it < max_iter; ++it) {
        assemble();
        inverse::FitStepResult step = inverse::fit_gauss_newton_step(
            pts.data(), static_cast<int>(np), nv, space, camp, damping, dq.data());
        if (it == 0) first_rms = step.residual_rms;
        if (!step.ok || step.rows == 0) break;
        ++iters;
        mj_integratePos(m, s->qpos, dq.data(), 1.0);

        // Project single-DOF limited joints back into range; flag any that clamp.
        for (int j = 0; j < m->njnt; ++j) {
            if (!m->jnt_limited[j]) continue;
            const int jt = m->jnt_type[j];
            if (jt != mjJNT_HINGE && jt != mjJNT_SLIDE) continue;
            const int adr = m->jnt_qposadr[j];
            const double lo = m->jnt_range[2 * j + 0];
            const double hi = m->jnt_range[2 * j + 1];
            if (s->qpos[adr] < lo) {
                s->qpos[adr] = lo;
                joint_clamped[j] = 1;
            } else if (s->qpos[adr] > hi) {
                s->qpos[adr] = hi;
                joint_clamped[j] = 1;
            }
        }

        double max_dq = 0.0;
        for (int c = 0; c < nv; ++c) max_dq = std::fmax(max_dq, std::fabs(dq[c]));
        if (max_dq < eps) {
            converged = true;
            break;
        }
    }

    // Final residual at the candidate posture.
    assemble();
    const double after_rms =
        inverse::fit_residual_rms(pts.data(), static_cast<int>(np), space, camp);

    uint32_t clamped = 0;
    for (int j = 0; j < m->njnt; ++j) clamped += joint_clamped[j];
    double max_abs_dq = 0.0;
    for (int k = 0; k < nq; ++k)
        max_abs_dq = std::fmax(max_abs_dq, std::fabs(s->qpos[k] - base_qpos[k]));

    std::memcpy(out.qpos.data(), s->qpos, sizeof(double) * nq);
    out.iterations = iters;
    out.clamped_joint_count = clamped;
    out.converged = converged ? 1u : 0u;
    out.residual_rms_before = first_rms;
    out.residual_rms_after = after_rms;
    out.max_abs_dq = max_abs_dq;
    return BIO_OK;
}

int Simulator::evaluate_pose(const double* qpos, uint32_t nq, double* out_site_pose,
                             uint32_t site_pose_count, double* out_body_pose,
                             uint32_t body_pose_count) {
    mjModel* m = model_.handle();
    const uint32_t expected_nq = static_cast<uint32_t>(m->nq);
    const uint32_t expected_sites = static_cast<uint32_t>(m->nsite) * 7u;
    const uint32_t expected_bodies = static_cast<uint32_t>(m->nbody) * 7u;
    if (!qpos || nq != expected_nq || site_pose_count != expected_sites ||
        body_pose_count != expected_bodies || (expected_sites > 0 && !out_site_pose) ||
        (expected_bodies > 0 && !out_body_pose))
        return BIO_ERR_INVALID_ARGUMENT;
    if (!all_finite(qpos, expected_nq)) return BIO_ERR_INVALID_ARGUMENT;

    if (!pose_d_) pose_d_ = mj_makeData(m);
    if (!pose_d_) return BIO_ERR_INTERNAL;
    mj_resetData(m, pose_d_);
    std::memcpy(pose_d_->qpos, qpos, sizeof(double) * expected_nq);
    // Mocap bodies are part of the scene, not qpos. Mirror their current live
    // placement so candidate poses use the same external scene as the fit.
    if (m->nmocap > 0) {
        std::memcpy(pose_d_->mocap_pos, d_->mocap_pos, sizeof(double) * m->nmocap * 3);
        std::memcpy(pose_d_->mocap_quat, d_->mocap_quat, sizeof(double) * m->nmocap * 4);
    }
    mj_forward(m, pose_d_);
    if (!all_finite(pose_d_->xpos, static_cast<size_t>(m->nbody) * 3) ||
        !all_finite(pose_d_->xquat, static_cast<size_t>(m->nbody) * 4) ||
        !all_finite(pose_d_->site_xpos, static_cast<size_t>(m->nsite) * 3) ||
        !all_finite(pose_d_->site_xmat, static_cast<size_t>(m->nsite) * 9))
        return BIO_ERR_NUMERICAL;

    for (int b = 0; b < m->nbody; ++b) {
        double* dst = out_body_pose + static_cast<size_t>(b) * 7;
        dst[0] = pose_d_->xpos[3 * b + 0];
        dst[1] = pose_d_->xpos[3 * b + 1];
        dst[2] = pose_d_->xpos[3 * b + 2];
        dst[3] = pose_d_->xquat[4 * b + 0];
        dst[4] = pose_d_->xquat[4 * b + 1];
        dst[5] = pose_d_->xquat[4 * b + 2];
        dst[6] = pose_d_->xquat[4 * b + 3];
    }
    for (int s = 0; s < m->nsite; ++s) {
        double* dst = out_site_pose + static_cast<size_t>(s) * 7;
        dst[0] = pose_d_->site_xpos[3 * s + 0];
        dst[1] = pose_d_->site_xpos[3 * s + 1];
        dst[2] = pose_d_->site_xpos[3 * s + 2];
        mju_mat2Quat(dst + 3, &pose_d_->site_xmat[9 * s]);
    }
    return BIO_OK;
}

int Simulator::stage_fit_qpos(const double* qpos, uint32_t nq) {
    const mjModel* m = model_.handle();
    if (!qpos || nq != static_cast<uint32_t>(m->nq)) return BIO_ERR_INVALID_ARGUMENT;
    staged_fit_qpos_.assign(qpos, qpos + nq);
    fit_pending_ = true;  // consumed by apply_pending_fit() at the next frame boundary
    return BIO_OK;
}

void Simulator::apply_pending_fit() {
    if (!fit_pending_) return;
    const mjModel* m = model_.handle();
    if (staged_fit_qpos_.size() == static_cast<size_t>(m->nq)) {
        std::memcpy(d_->qpos, staged_fit_qpos_.data(), sizeof(double) * m->nq);
        // Refresh derived kinematics so a snapshot taken this frame is consistent
        // with the applied posture; the subsequent mj_step integrates from here.
        mj_forward(m, d_);
    }
    fit_pending_ = false;
}

bool Simulator::run_frame(int64_t now_ns, state::StateSnapshot& out) {
    const mjModel* m = model_.handle();

    uint32_t frame_flags = 0;

    apply_pending_fit();  // consume a staged kinematic-fit candidate at the boundary
    apply_activation(now_ns);
    apply_fusimotor();
    write_ctrl_to_data();
    apply_extrinsic();  // stage mocap/xfrc/gravity into mjData before stepping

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
    const bool missing = (applied_wall_ns_ != now_ns);  // no fresh frame applied now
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
    extract_afferents(out);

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
    extract_afferents(out);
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

size_t Simulator::scene_state_bytes() const {
    const mjModel* m = model_.handle();
    const size_t n = static_cast<size_t>(m->nmocap) * 3 + static_cast<size_t>(m->nmocap) * 4 +
                     static_cast<size_t>(m->nbody) * 6;
    return n * sizeof(mjtNum);
}

size_t Simulator::serialize(uint8_t* buf, size_t cap) const {
    const mjModel* m = model_.handle();
    const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
    const size_t integ_bytes = static_cast<size_t>(nstate) * sizeof(mjtNum);
    // mjSTATE_INTEGRATION covers qpos/qvel/act/time but NOT mocap_pos/quat or
    // xfrc_applied; append those so scene placement and held loads survive a
    // save/restore round trip (blob format_version 2).
    const size_t bytes = integ_bytes + scene_state_bytes();
    if (buf && cap >= bytes) {
        std::vector<mjtNum> tmp(static_cast<size_t>(nstate));
        mj_getState(m, d_, tmp.data(), mjSTATE_INTEGRATION);
        std::memcpy(buf, tmp.data(), integ_bytes);
        size_t off = integ_bytes;
        std::memcpy(buf + off, d_->mocap_pos, static_cast<size_t>(m->nmocap) * 3 * sizeof(mjtNum));
        off += static_cast<size_t>(m->nmocap) * 3 * sizeof(mjtNum);
        std::memcpy(buf + off, d_->mocap_quat, static_cast<size_t>(m->nmocap) * 4 * sizeof(mjtNum));
        off += static_cast<size_t>(m->nmocap) * 4 * sizeof(mjtNum);
        std::memcpy(buf + off, d_->xfrc_applied,
                    static_cast<size_t>(m->nbody) * 6 * sizeof(mjtNum));
    }
    return bytes;
}

bool Simulator::deserialize(const uint8_t* buf, size_t size) {
    const mjModel* m = model_.handle();
    const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
    const size_t integ_bytes = static_cast<size_t>(nstate) * sizeof(mjtNum);
    const size_t bytes = integ_bytes + scene_state_bytes();
    if (!buf || size != bytes) return false;
    std::vector<mjtNum> tmp(static_cast<size_t>(nstate));
    std::memcpy(tmp.data(), buf, integ_bytes);
    mj_setState(m, d_, tmp.data(), mjSTATE_INTEGRATION);

    // Restore mocap poses + applied wrenches, then re-stage them so the next
    // apply_extrinsic() re-applies the same values instead of overwriting them.
    size_t off = integ_bytes;
    const size_t mp = static_cast<size_t>(m->nmocap) * 3 * sizeof(mjtNum);
    const size_t mq = static_cast<size_t>(m->nmocap) * 4 * sizeof(mjtNum);
    const size_t xf = static_cast<size_t>(m->nbody) * 6 * sizeof(mjtNum);
    std::memcpy(d_->mocap_pos, buf + off, mp);
    std::memcpy(staged_mocap_pos_.data(), buf + off, mp);
    off += mp;
    std::memcpy(d_->mocap_quat, buf + off, mq);
    std::memcpy(staged_mocap_quat_.data(), buf + off, mq);
    off += mq;
    std::memcpy(d_->xfrc_applied, buf + off, xf);
    std::memcpy(staged_xfrc_.data(), buf + off, xf);
    std::fill(mocap_set_.begin(), mocap_set_.end(), uint8_t{1});
    any_xfrc_ = true;

    mj_forward(m, d_);
    diverged_ = false;
    fit_pending_ = false;  // a restored state supersedes any staged kinematic fit
    last_warning_total_ = total_warnings(d_);
    return true;
}

}  // namespace biomech::sim
