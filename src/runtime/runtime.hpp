// runtime.hpp -- the orchestrator behind the C ABI (one instance per BioHandle).
//
// Threads:
//   * Input thread(s): whoever calls bio_submit_activation (lock-free ring push).
//   * Simulation thread: owns mjData, steps at a fixed rate, publishes snapshots.
//   * Consumer thread: whoever calls bio_poll_state (lock-free mailbox acquire).
//
// The simulation thread never blocks on rendering, logging, networking, or the
// decoder. The only cross-thread blocking is on control-plane operations
// (reset/save/restore), which briefly take sim_mutex_ between frames; the
// real-time submit/poll paths are lock-free.
#ifndef BIOMECH_RUNTIME_RUNTIME_HPP
#define BIOMECH_RUNTIME_RUNTIME_HPP

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "biomech/biomech_api.h"
#include "simulation/model.hpp"
#include "simulation/simulator.hpp"
#include "state/state_snapshot.hpp"
#include "transport/mailbox.hpp"
#include "transport/spsc_ring.hpp"

namespace biomech::runtime {

class Runtime {
  public:
    // Build from a validated BioConfig. On failure returns nullptr and sets
    // *out_status. On success the simulation thread is running unless the config
    // requested a paused start.
    static std::unique_ptr<Runtime> create(const BioConfig& cfg, int* out_status);
    ~Runtime();

    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;

    const std::string& manifest_json() const { return manifest_; }

    int submit_activation(const BioActivationFrame& frame);
    int poll_state(BioStateFrame& out);
    // Deterministic lockstep advance (bio_step_frame). Only valid while paused.
    int step_frames(uint32_t frames);
    int reset(const BioResetOptions* opts);
    int save_state(BioSerializedState& state);
    int restore_state(const BioSerializedState& state);

    // Extrinsic forces / scene / gravity (ABI minor 3). Control-plane: each takes
    // sim_mutex_ briefly and stages the change for the next step boundary.
    int set_mocap_pose(uint32_t mocap_index, const double pos[3], const double quat_wxyz[4]);
    int set_body_wrench(uint32_t body_index, const double force[3], const double torque[3]);
    int set_gravity(const double gravity[3]);
    // Fusimotor (efferent) input for the afferent block (ABI minor 3). Lock-free,
    // mirrors submit_activation. count must equal the model's spindle-muscle count.
    int submit_fusimotor(const float* gamma, uint32_t count);

    // Inverse activation (ABI minor 4). Control-plane: takes sim_mutex_ briefly and
    // runs on the Simulator's scratch mjData, never touching the live integration
    // state or the lock-free rings. Both return BIO_OK, BIO_ERR_INFEASIBLE (result
    // still written), or BIO_ERR_INVALID_ARGUMENT.
    int inverse_activation(const double* qpos, uint32_t nq, const double* qvel, const double* qacc,
                           uint32_t nv, double* out_activation, uint32_t nu);
    int inverse_activation_for_joints(const uint32_t* joint_index, const double* value,
                                      uint32_t count, int normalized, double* out_activation,
                                      uint32_t nu);

    // Torque-target static optimization (ABI minor 5). Control-plane, same mutex /
    // scratch discipline as the inverse solves.
    int solve_activation_for_generalized_force(const double* qpos, uint32_t nq, const double* qfrc,
                                               uint32_t nv, double* out_activation, uint32_t nu,
                                               const double* activation_weights,
                                               const uint8_t* constrained_dofs);
    int bias_force(const double* qpos, uint32_t nq, double* out_qfrc, uint32_t nv);

    // Buffered CMC trajectory analysis (ABI minor 8). Serialized with other
    // control-plane operations; writes no live state and returns the generation
    // against which the scratch replay was solved in diagnostics.
    int solve_cmc_trajectory(const BioCmcTrajectoryInput* input, const BioCmcOptions* options,
                             double* out_activation, uint32_t out_activation_len,
                             double* out_tracking_residual, uint32_t out_tracking_residual_len,
                             int64_t* out_frame_time_ns, BioCmcDiagnostics* diagnostics);

    // Render mesh geometry export (ABI minor 6). Resolved once from the immutable
    // mjModel and cached; all pointers in *out borrow storage owned by this handle
    // (the cached BioMeshGeom vector and mjModel), valid until destruction.
    int mesh_geometry(BioMeshGeometry& out);

    // Muscle activation visualization geometry (ABI minor 9). Resolved once from
    // spatial-tendon sites/wraps; point storage is handle-owned and immutable.
    int muscle_viz_geometry(BioMuscleVizGeometry& out);

    // External kinematic fit (ABI minor 7). fit_observations runs the pure solve on
    // the Simulator's fit scratch (under sim_mutex_, live state untouched) and
    // returns an owned candidate tagged with this runtime + the current model
    // generation. apply_fit_candidate validates ownership/generation/freshness and
    // stages the candidate's qpos for the next frame boundary. Both take sim_mutex_.
    int fit_observations(const BioObservationBatch* batch, const BioFitOptions* options,
                         BioFitCandidate** out_candidate, BioFitDiagnostics* out_diagnostics);
    int apply_fit_candidate(BioFitCandidate* candidate, uint32_t joint_limit_policy);

    // Scratch pose evaluation (ABI minor 10). The output arrays are caller-owned
    // and contain the full model site/body pose blocks.
    int evaluate_pose(const double* qpos, uint32_t nq, double* out_site_pose,
                      uint32_t site_pose_count, double* out_body_pose,
                      uint32_t body_pose_count);

  private:
    Runtime() = default;
    void sim_loop();
    void publish_snapshot_locked(int64_t now_ns);  // requires sim_mutex_ held

    std::unique_ptr<sim::Model> model_;
    std::unique_ptr<transport::SpscActivationRing> ring_;
    std::unique_ptr<transport::SpscActivationRing> fusimotor_ring_;
    std::unique_ptr<sim::Simulator> sim_;
    transport::Mailbox<state::StateSnapshot> mailbox_;

    sim::SimConfig sim_cfg_;
    int64_t period_ns_ = 10'000'000;  // activation interval (wall cadence)
    // Monotonic clock for deterministic lockstep stepping (bio_step_frame),
    // advanced by period_ns_ per frame so it never reads the OS wall clock.
    int64_t lockstep_clock_ns_ = 0;
    uint32_t channel_count_ = 0;
    uint32_t spindle_count_ = 0;  // fusimotor channel count (== spindle muscles)
    uint64_t fusimotor_seq_ = 0;  // monotonic tag for fusimotor ring pushes
    // Model generation for external-kinematic-fit candidate freshness (ABI minor 7)
    // and CMC solve provenance (ABI minor 8):
    // starts at 1 and increments on every reset / restore, so a candidate computed
    // against an older configuration is rejected as stale on apply.
    uint64_t model_generation_ = 1;

    std::thread sim_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> paused_{false};
    std::atomic<bool> ever_published_{false};
    std::mutex sim_mutex_;  // serializes stepping / reset / (de)serialize (producer side)

    // Consumer-side flag: has any snapshot ever been consumed by poll?
    bool have_consumed_ = false;

    std::string manifest_;

    // Render mesh geometry (ABI minor 6), built lazily on first mesh_geometry()
    // call and cached. Entries borrow mjModel storage (immutable after compile).
    std::vector<BioMeshGeom> mesh_geoms_;
    bool mesh_geoms_built_ = false;
    void build_mesh_geometry_locked();  // requires sim_mutex_ held

    std::vector<BioMuscleVizPoint> muscle_viz_points_;
    std::vector<BioMuscleVizGeom> muscle_viz_geometries_;
    std::string muscle_viz_channel_fingerprint_;
    bool muscle_viz_built_ = false;
    void build_muscle_viz_geometry_locked();  // requires sim_mutex_ held
};

}  // namespace biomech::runtime

#endif  // BIOMECH_RUNTIME_RUNTIME_HPP
