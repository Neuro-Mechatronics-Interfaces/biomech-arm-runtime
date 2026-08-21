// simulator.hpp -- single-threaded physics stepping logic. Owns mjData, applies
// activation input (with clamp / missing-input policy), advances a fixed number
// of MuJoCo substeps per frame, and extracts one StateSnapshot per frame.
//
// This class contains NO threading and NO timing: the runtime thread drives it.
// That keeps the physics logic testable and the timing policy in one place.
#ifndef BIOMECH_SIM_SIMULATOR_HPP
#define BIOMECH_SIM_SIMULATOR_HPP

#include <cstdint>
#include <vector>

#include "biomech/biomech_api.h"
#include "simulation/model.hpp"
#include "simulation/substep_scheduler.hpp"
#include "state/state_snapshot.hpp"
#include "transport/spsc_ring.hpp"

struct mjData_;
typedef struct mjData_ mjData;

namespace biomech::sim {

// Output of Simulator::fit_observations (ABI minor 7). The runtime copies these
// into a BioFitCandidate + BioFitDiagnostics, adding the capture time and model
// generation it owns. Residuals are in the batch's native units (pixels / metres).
struct FitResult {
    std::vector<double> qpos;  // proposed generalized position (length nq)
    uint32_t space = 0;        // echoes BioObservationSpace
    uint32_t observation_count = 0;
    uint32_t matched_count = 0;
    uint32_t rejected_count = 0;
    uint32_t iterations = 0;
    uint32_t clamped_joint_count = 0;
    uint32_t converged = 0;
    double residual_rms_before = 0.0;
    double residual_rms_after = 0.0;
    double max_abs_dq = 0.0;
    int64_t base_sim_time_ns = 0;
};

// Output metadata from the ABI-minor-8 computed-muscle-control trajectory solve.
// Activation storage is supplied by the caller; residuals are retained here so the
// runtime can copy optional diagnostics without exposing MuJoCo types.
struct CmcResult {
    std::vector<double> tracking_residual;
    uint32_t sub_movement_count = 0;
    uint32_t infeasible_frame_count = 0;
    uint32_t saturated_actuator_count = 0;
    uint32_t analysis_lookahead_frames = 0;
    double tracking_residual_rms = 0.0;
    int64_t analysis_latency_ns = 0;
};

struct SimConfig {
    // Simulated (and wall) time advanced per published frame; the activation /
    // state cadence. The physics substep count is DERIVED from this and the
    // model timestep (see SubstepScheduler), not fixed. Nominal 100 Hz.
    double frame_interval_s = 0.010;
    // Reporting only: round(frame_interval_s / timestep). The scheduler owns the
    // true per-frame step count so non-integer ratios do not drift.
    uint32_t substeps_per_frame = 5;
    BioClampPolicy clamp_policy = BIO_CLAMP_TO_RANGE;
    BioMissingInputPolicy missing_policy = BIO_MISSING_HOLD_THEN_DECAY;
    double missing_grace_ms = 30.0;
    double missing_decay_tau_ms = 50.0;
    double stale_threshold_ms = 200.0;
    bool emit_qacc = false;
    // How the muscle-spindle afferent block is driven (ABI minor 3). OFF leaves
    // every afferent_ia entry as NaN and the block unavailable.
    BioFusimotorMode fusimotor_mode = BIO_FUSIMOTOR_OFF;
};

class Simulator {
  public:
    // Borrows `model`, the activation input `ring`, and the fusimotor input
    // `fusimotor_ring` (all owned by the runtime). The fusimotor ring is sized to
    // the model's spindle-muscle count and carries per-spindle gamma drive.
    Simulator(Model& model, transport::SpscActivationRing& ring,
              transport::SpscActivationRing& fusimotor_ring, const SimConfig& cfg,
              std::string& error);
    ~Simulator();
    Simulator(const Simulator&) = delete;
    Simulator& operator=(const Simulator&) = delete;

    // Reset physics state. If keyframe_index >= 0 reset to that keyframe, else to
    // qpos0. When clear_counters is true the running counters are zeroed.
    void reset(int keyframe_index, bool clear_counters);

    // Fill `out` from the CURRENT physics state without stepping. Used to publish
    // an initial snapshot right after reset so bio_poll_state works immediately.
    void snapshot_only(int64_t now_ns, state::StateSnapshot& out);

    // Advance one frame (substeps_per_frame mj_steps) and fill `out`. `now_ns` is
    // the wall clock used to timestamp the snapshot and compute input age.
    // Returns false if the state diverged (NaN/Inf); the snapshot still carries
    // the diverged flag so callers can react.
    bool run_frame(int64_t now_ns, state::StateSnapshot& out);

    const state::Dims& dims() const { return model_.dims(); }
    state::Counters counters() const { return counters_; }

    // Full-state (de)serialization for checkpoint / deterministic replay.
    // Returns required size; if buf is non-null and cap is large enough, writes.
    size_t serialize(uint8_t* buf, size_t cap) const;
    bool deserialize(const uint8_t* buf, size_t size);

    // Report a consumer overrun (a produced snapshot the poller never fetched).
    void note_output_overrun() { ++counters_.output_overrun; }
    // Report a physics-loop deadline miss (frame took longer than its period).
    void note_deadline_miss() { ++counters_.deadline_miss; }

    // Control-plane extrinsic-force / scene setters (ABI minor 3). Called by the
    // runtime while holding sim_mutex_ (mutually excluded with run_frame), so they
    // stage into buffers the sim thread applies before the next mj_step. Each
    // returns BIO_OK or BIO_ERR_INVALID_ARGUMENT (bad index).
    int set_mocap_pose(uint32_t mocap_index, const double pos[3], const double quat_wxyz[4]);
    int set_body_wrench(uint32_t body_index, const double force[3], const double torque[3]);
    int set_gravity(const double gravity[3]);

    // Inverse activation (ABI minor 4). Runs on a dedicated scratch mjData
    // (inv_d_, lazily allocated) so the live integration state is never touched.
    // Called by the runtime under sim_mutex_. Returns BIO_OK, BIO_ERR_INFEASIBLE
    // (out still written), or BIO_ERR_INVALID_ARGUMENT.
    int inverse_activation(const double* qpos, uint32_t nq, const double* qvel, const double* qacc,
                           uint32_t nv, double* out_activation, uint32_t nu);
    int inverse_activation_for_joints(const uint32_t* joint_index, const double* value,
                                      uint32_t count, int normalized, double* out_activation,
                                      uint32_t nu);

    // Torque-target static optimization (ABI minor 5). Same scratch-mjData
    // discipline as inverse_activation. solve_activation_for_generalized_force
    // isometrically resolves the redundancy for a caller-supplied qfrc RHS;
    // bias_force returns the gravity+passive hold torque at qpos.
    int solve_activation_for_generalized_force(const double* qpos, uint32_t nq, const double* qfrc,
                                               uint32_t nv, double* out_activation, uint32_t nu,
                                               const double* activation_weights,
                                               const uint8_t* constrained_dofs);
    int bias_force(const double* qpos, uint32_t nq, double* out_qfrc, uint32_t nv);

    // External kinematic fit (ABI minor 7). Runs a bounded, deterministic damped
    // Gauss-Newton registration of the model to external observations on the
    // dedicated fit scratch mjData (fit_d_), starting from the CURRENT live qpos;
    // the live integration state and rings are never touched. Called by the runtime
    // under sim_mutex_. Returns BIO_OK (out filled) or BIO_ERR_INVALID_ARGUMENT.
    int fit_observations(const BioObservationBatch& batch, const BioFitOptions& opts,
                         FitResult& out);

    // Scratch pose evaluation (ABI minor 10). Copies qpos into a dedicated
    // mjData, runs forward kinematics, and copies world site/body poses without
    // touching the live integration data.
    int evaluate_pose(const double* qpos, uint32_t nq, double* out_site_pose,
                      uint32_t site_pose_count, double* out_body_pose,
                      uint32_t body_pose_count);

    // Buffered computed-muscle-control solve (ABI minor 8). Uses cmc_d_, a dedicated
    // scratch mjData distinct from live/inverse/fit state. Called under sim_mutex_.
    int solve_cmc_trajectory(const BioCmcTrajectoryInput& input, const BioCmcOptions& options,
                             double* out_activation, CmcResult& out);

    // Stage a fit candidate's generalized position for application at the next frame
    // boundary. Called by the runtime under sim_mutex_ (mutually excluded with
    // run_frame); the sim thread consumes it in run_frame. Copies qpos (already
    // limit-respecting). nq must equal the model nq.
    int stage_fit_qpos(const double* qpos, uint32_t nq);
    // Drop any staged-but-unapplied fit (used by reset/restore).
    void clear_pending_fit() { fit_pending_ = false; }

  private:
    void apply_activation(int64_t now_ns);
    // Core inverse solve on inv_d_: mj_inverse for the required generalized force,
    // then the shared static-opt stage below. The scratch qpos/qvel/qacc must
    // already be set. Returns a BioStatus.
    int solve_inverse_on_scratch(double* out_activation, uint32_t nu);
    // Shared static-optimization second stage on inv_d_: given a target generalized
    // force `rhs` (length nv) and mj_inverse ALREADY run on inv_d_ (transmission
    // moments/lengths/velocities populated), build A[dof,i]=moment_i*gain_i and
    // b[dof]=rhs[dof]-sum moment_i*bias_i, then solve min sum a^2 s.t. A a=b,
    // 0<=a<=1. Returns BIO_OK or BIO_ERR_INFEASIBLE (out still written).
    int solve_static_opt_on_scratch(mjData* scratch, const double* rhs, double* out_activation,
                                    uint32_t nu, const double* weights = nullptr,
                                    const uint8_t* constrained_dofs = nullptr);
    mjData* inverse_scratch();  // lazily mj_makeData(inv_d_)
    mjData* fit_scratch();      // lazily mj_makeData(fit_d_) for kinematic fit
    mjData* cmc_scratch();      // lazily mj_makeData(cmc_d_) for CMC trajectory solve
    // Consume a staged fit candidate into d_ before stepping (frame boundary). Runs
    // on the sim thread inside run_frame under sim_mutex_.
    void apply_pending_fit();
    void apply_fusimotor();
    void apply_extrinsic();  // stage mocap/xfrc/gravity into mjData
    void extract_afferents(state::StateSnapshot& out);
    void write_ctrl_to_data();
    // Extra bytes appended to the integration-state blob for mocap/xfrc (format 2).
    size_t scene_state_bytes() const;

    Model& model_;
    transport::SpscActivationRing& ring_;
    transport::SpscActivationRing& fusimotor_ring_;
    SimConfig cfg_;
    SubstepScheduler stepper_;  // derives substeps/frame from interval & timestep
    mjData* d_ = nullptr;
    mjData* inv_d_ = nullptr;  // scratch for inverse activation (ABI minor 4), lazy
    mjData* fit_d_ = nullptr;  // scratch for external kinematic fit (ABI minor 7), lazy
    mjData* pose_d_ = nullptr; // scratch for arbitrary pose evaluation (ABI minor 10), lazy
    mjData* cmc_d_ = nullptr;  // scratch for CMC activation trajectory (ABI minor 8), lazy

    // --- External kinematic fit staging (ABI minor 7). staged_fit_qpos_ is written
    // by stage_fit_qpos() (runtime, under sim_mutex_) and consumed by the sim thread
    // in run_frame via apply_pending_fit(), so mjData stays single-writer. --------
    std::vector<double> staged_fit_qpos_;  // nq, applied at the next frame boundary
    bool fit_pending_ = false;

    // Current excitation applied to mjData.ctrl (double precision internally).
    std::vector<double> excitation_;
    std::vector<uint8_t> last_validity_;

    // Input provenance for the most recently applied fresh frame.
    uint64_t applied_sequence_ = 0;
    bool have_applied_ = false;
    int64_t input_source_time_ns_ = 0;
    int64_t applied_wall_ns_ = 0;
    int64_t last_fresh_wall_ns_ = 0;
    int64_t newest_source_time_ns_ = 0;  // for staleness comparison

    // Scratch record drained from the ring (avoids per-frame allocation).
    transport::ActivationRecord scratch_;

    // --- Extrinsic-force / scene staging (Feature A). Written by the setters,
    // read by apply_extrinsic(); both run under the runtime's sim_mutex_. ------
    std::vector<double> staged_mocap_pos_;   // nmocap * 3 (world)
    std::vector<double> staged_mocap_quat_;  // nmocap * 4 (w,x,y,z, normalized)
    std::vector<uint8_t> mocap_set_;         // per-mocap: has the caller placed it?
    std::vector<double> staged_xfrc_;        // nbody * 6 (force[3], torque[3], world)
    bool any_xfrc_ = false;                  // any wrench ever set -> apply each frame
    double staged_gravity_[3] = {0.0, 0.0, 0.0};
    bool gravity_set_ = false;

    // --- Fusimotor / afferent (Feature B) ------------------------------------
    transport::ActivationRecord fusi_scratch_;  // drained from the fusimotor ring
    std::vector<double> fusimotor_;             // per-spindle gamma (EXPLICIT), default 1.0
    std::vector<double> emg_scratch_;           // per-spindle alpha/EMG drive (FROM_ALPHA)

    state::Counters counters_;
    uint64_t frame_index_ = 0;
    bool diverged_ = false;
    int last_warning_total_ = 0;
};

}  // namespace biomech::sim

#endif  // BIOMECH_SIM_SIMULATOR_HPP
