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

private:
    Runtime() = default;
    void sim_loop();
    void publish_snapshot_locked(int64_t now_ns); // requires sim_mutex_ held

    std::unique_ptr<sim::Model> model_;
    std::unique_ptr<transport::SpscActivationRing> ring_;
    std::unique_ptr<sim::Simulator> sim_;
    transport::Mailbox<state::StateSnapshot> mailbox_;

    sim::SimConfig sim_cfg_;
    int64_t period_ns_ = 10'000'000; // activation interval (wall cadence)
    // Monotonic clock for deterministic lockstep stepping (bio_step_frame),
    // advanced by period_ns_ per frame so it never reads the OS wall clock.
    int64_t lockstep_clock_ns_ = 0;
    uint32_t channel_count_ = 0;

    std::thread sim_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> paused_{false};
    std::atomic<bool> ever_published_{false};
    std::mutex sim_mutex_; // serializes stepping / reset / (de)serialize (producer side)

    // Consumer-side flag: has any snapshot ever been consumed by poll?
    bool have_consumed_ = false;

    std::string manifest_;
};

} // namespace biomech::runtime

#endif // BIOMECH_RUNTIME_RUNTIME_HPP
