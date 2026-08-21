#include "runtime/runtime.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstring>

#include "runtime/fit_candidate.hpp"
#include "runtime/manifest.hpp"
#include "runtime/model_manifest.hpp"
#include "windows/hires_clock.hpp"

namespace biomech::runtime {
namespace {

// format_version 2 (ABI minor 3) appends mocap_pos/quat + xfrc_applied after the
// mjSTATE_INTEGRATION payload, which excludes them; a v1 blob is rejected.
constexpr uint32_t kBlobFormatVersion = 2;
constexpr char kBlobMagic[8] = {'B', 'I', 'O', 'M', 'S', 'T', '0', '1'};

#pragma pack(push, 1)
struct BlobHeader {
    char magic[8];
    uint32_t format_version;
    int32_t mujoco_version;
    char model_hash[16];  // FNV-1a hex, no NUL
    uint64_t payload_bytes;
};
#pragma pack(pop)

double or_default(double v, double d) {
    return v > 0.0 ? v : d;
}

bool struct_has(uint32_t struct_size, size_t offset, size_t field_size) {
    return struct_size >= offset && field_size <= struct_size - offset;
}

}  // namespace

std::unique_ptr<Runtime> Runtime::create(const BioConfig& cfg, int* out_status) {
    auto fail = [&](int s) -> std::unique_ptr<Runtime> {
        if (out_status) *out_status = s;
        return nullptr;
    };

    std::string err;
    auto model = sim::Model::load(cfg.model_xml_path ? cfg.model_xml_path : "",
                                  cfg.model_mjb_path ? cfg.model_mjb_path : "",
                                  cfg.physics_timestep_s, cfg.emit_qacc != 0, err);
    if (!model) return fail(BIO_ERR_MODEL_LOAD);

    auto rt = std::unique_ptr<Runtime>(new Runtime());
    rt->model_ = std::move(model);
    rt->channel_count_ = rt->model_->dims().nu;

    // Timing policy (Phase 3G): the activation interval is the wall cadence AND
    // the simulated time advanced per frame. Substeps are derived from it and the
    // model timestep, so a 2 ms model runs 5 substeps/frame while a 5 ms model
    // runs 2 -- both advancing ~10 ms of sim time per 10 ms frame.
    const double timestep = rt->model_->timestep_s();
    double interval = cfg.activation_interval_s;
    if (interval <= 0.0) {
        // Backward compatibility: a caller that only set the legacy
        // substeps_per_frame keeps its old cadence (substeps*timestep). A caller
        // that set neither gets the 100 Hz default.
        interval = (cfg.substeps_per_frame > 0)
                       ? static_cast<double>(cfg.substeps_per_frame) * timestep
                       : 0.010;
    }
    // Each frame must contain at least one physics step: the model timestep must
    // not exceed the activation interval. Reject an unusable configuration.
    if (timestep <= 0.0 || timestep > interval * 1.0000001) return fail(BIO_ERR_INVALID_ARGUMENT);

    rt->sim_cfg_.frame_interval_s = interval;
    rt->sim_cfg_.substeps_per_frame = sim::SubstepScheduler(interval, timestep).nominal_substeps();
    rt->sim_cfg_.clamp_policy = cfg.clamp_policy;
    rt->sim_cfg_.missing_policy = cfg.missing_input_policy;
    rt->sim_cfg_.missing_grace_ms = or_default(cfg.missing_grace_ms, 30.0);
    rt->sim_cfg_.missing_decay_tau_ms = or_default(cfg.missing_decay_tau_ms, 50.0);
    rt->sim_cfg_.stale_threshold_ms = or_default(cfg.stale_threshold_ms, 200.0);
    rt->sim_cfg_.emit_qacc = cfg.emit_qacc != 0;
    rt->sim_cfg_.fusimotor_mode = static_cast<BioFusimotorMode>(cfg.fusimotor_mode);

    // Wall period is the activation interval itself, decoupled from substeps.
    rt->period_ns_ = static_cast<int64_t>(interval * 1e9);
    if (rt->period_ns_ <= 0) rt->period_ns_ = 10'000'000;

    // Input queue: 256 slots is far above the ~1 frame/10ms arrival rate.
    rt->ring_ = std::make_unique<transport::SpscActivationRing>(256, rt->channel_count_);

    // Second lock-free ring for per-spindle fusimotor (gamma) drive. Sized to the
    // spindle-muscle count (0 for a model with no muscle actuators; the ring is
    // still constructed so submit_fusimotor can report a clean channel mismatch).
    rt->spindle_count_ = static_cast<uint32_t>(rt->model_->spindle_muscles().size());
    rt->fusimotor_ring_ = std::make_unique<transport::SpscActivationRing>(256, rt->spindle_count_);

    rt->sim_ = std::make_unique<sim::Simulator>(*rt->model_, *rt->ring_, *rt->fusimotor_ring_,
                                                rt->sim_cfg_, err);
    if (!err.empty()) return fail(BIO_ERR_MODEL_LOAD);

    // Pre-size every mailbox slot so publishing never allocates.
    const state::Dims dims = rt->model_->dims();
    rt->mailbox_.init_slots([&](state::StateSnapshot& s) { s.allocate(dims); });

    rt->manifest_ = build_manifest_json(*rt->model_, rt->sim_cfg_);

    // Initial reset + snapshot so bio_poll_state works before the first step.
    {
        std::lock_guard<std::mutex> lk(rt->sim_mutex_);
        rt->sim_->reset(-1, /*clear_counters=*/true);
        rt->publish_snapshot_locked(win::now_ns());
    }

    rt->paused_.store(cfg.start_running == 0, std::memory_order_release);
    rt->running_.store(true, std::memory_order_release);
    rt->sim_thread_ = std::thread([rt = rt.get()] { rt->sim_loop(); });

    if (out_status) *out_status = BIO_OK;
    return rt;
}

Runtime::~Runtime() {
    running_.store(false, std::memory_order_release);
    if (sim_thread_.joinable()) sim_thread_.join();
    // sim_ owns mjData, model_ owns mjModel; destroyed in declared order.
}

void Runtime::publish_snapshot_locked(int64_t now_ns) {
    state::StateSnapshot& slot = mailbox_.producer_slot();
    sim_->snapshot_only(now_ns, slot);
    mailbox_.publish();
    ever_published_.store(true, std::memory_order_release);
}

void Runtime::sim_loop() {
    win::ScopedTimerResolution timer_res;
    // Soft-real-time: run the physics loop above ordinary desktop threads so it is
    // preempted far less often. Best-effort; ignored if the OS denies it.
    win::raise_current_thread_priority();
    int64_t next = win::now_ns() + period_ns_;

    while (running_.load(std::memory_order_acquire)) {
        if (paused_.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            next = win::now_ns() + period_ns_;
            continue;
        }

        const int64_t t = win::now_ns();
        {
            std::lock_guard<std::mutex> lk(sim_mutex_);
            // If the previous snapshot was never polled, that is an output overrun.
            if (mailbox_.has_fresh()) sim_->note_output_overrun();
            state::StateSnapshot& slot = mailbox_.producer_slot();
            sim_->run_frame(t, slot);
            mailbox_.publish();
            ever_published_.store(true, std::memory_order_release);
        }

        next += period_ns_;
        const int64_t now = win::now_ns();
        if (now >= next) {
            sim_->note_deadline_miss();
            next = now;  // resync to avoid a catch-up spiral
        } else {
            win::wait_until(next);
        }
    }
}

int Runtime::submit_activation(const BioActivationFrame& frame) {
    if (frame.channel_count != channel_count_) return BIO_ERR_CHANNEL_MISMATCH;
    if (!frame.excitation) return BIO_ERR_INVALID_ARGUMENT;
    const bool ok = ring_->push(frame.sequence, frame.source_time_ns, frame.channel_count,
                                frame.excitation, frame.validity_mask);
    // Ring full: the frame is dropped as the freshest-wins policy prefers newest
    // data; the sim thread counts drained drops. Report as not-accepted.
    return ok ? BIO_OK : BIO_ERR_STALE_FRAME;
}

int Runtime::poll_state(BioStateFrame& out) {
    const bool fresh = mailbox_.acquire();
    if (!have_consumed_ && !fresh) {
        if (!ever_published_.load(std::memory_order_acquire)) return BIO_ERR_NO_STATE;
    }
    if (fresh) have_consumed_ = true;

    const state::StateSnapshot& s = mailbox_.consumer_slot();

    out.flags = s.flags;
    out.applied_sequence = s.applied_sequence;
    out.input_source_time_ns = s.input_source_time_ns;
    out.applied_wall_ns = s.applied_wall_ns;
    out.sim_time_ns = s.sim_time_ns;
    out.sim_time_s = s.sim_time_s;
    out.produced_wall_ns = s.produced_wall_ns;
    out.input_age_ns = s.input_age_ns;

    out.frame_index = s.counters.frame_index;
    out.dropped_input_count = s.counters.dropped_input;
    out.output_overrun_count = s.counters.output_overrun;
    out.deadline_miss_count = s.counters.deadline_miss;
    out.numerical_warning_count = s.counters.numerical_warning;

    auto set = [](const auto* p, size_t n, auto*& dst, uint32_t& cnt) {
        dst = p;
        cnt = static_cast<uint32_t>(n);
    };
    set(s.qpos.data(), s.qpos.size(), out.qpos, out.qpos_count);
    set(s.qvel.data(), s.qvel.size(), out.qvel, out.qvel_count);
    set(s.qacc.data(), s.qacc.size(), out.qacc, out.qacc_count);
    set(s.ctrl.data(), s.ctrl.size(), out.ctrl, out.ctrl_count);
    set(s.act.data(), s.act.size(), out.act, out.act_count);
    set(s.actuator_force.data(), s.actuator_force.size(), out.actuator_force,
        out.actuator_force_count);
    set(s.qfrc_actuator.data(), s.qfrc_actuator.size(), out.qfrc_actuator, out.qfrc_actuator_count);
    set(s.ten_length.data(), s.ten_length.size(), out.ten_length, out.ten_length_count);
    set(s.ten_velocity.data(), s.ten_velocity.size(), out.ten_velocity, out.ten_velocity_count);
    set(s.site_pose.data(), s.site_pose.size(), out.site_pose, out.site_pose_count);
    set(s.site_vel.data(), s.site_vel.size(), out.site_vel, out.site_vel_count);
    set(s.contact_force.data(), s.contact_force.size(), out.contact_force, out.contact_force_count);
    set(s.sensordata.data(), s.sensordata.size(), out.sensordata, out.sensordata_count);

    // ABI minor 3 (appended, size-gated): only touch afferent_ia when the caller's
    // struct is large enough to hold it, so a pre-0.3 caller with a smaller
    // BioStateFrame is never written past its end. Each appended field is guarded
    // independently on the offset of its own count member.
    if (out.struct_size >= offsetof(BioStateFrame, afferent_ia_count) + sizeof(uint32_t)) {
        set(s.afferent_ia.data(), s.afferent_ia.size(), out.afferent_ia, out.afferent_ia_count);
    }

    // ABI minor 6 (appended, size-gated): per-body world pose. body_pose_count is
    // the last field, so a caller compiled against ABI minor <= 5 passes the smaller
    // sizeof and this write is skipped entirely.
    if (out.struct_size >= offsetof(BioStateFrame, body_pose_count) + sizeof(uint32_t)) {
        set(s.body_pose.data(), s.body_pose.size(), out.body_pose, out.body_pose_count);
    }

    return BIO_OK;
}

int Runtime::step_frames(uint32_t frames) {
    // Lockstep stepping is only safe when the live sim thread is not also
    // stepping mjData. Require the paused state so there is a single writer.
    if (!paused_.load(std::memory_order_acquire)) return BIO_ERR_NOT_RUNNING;
    if (frames == 0) return BIO_OK;

    bool diverged = false;
    std::lock_guard<std::mutex> lk(sim_mutex_);
    for (uint32_t i = 0; i < frames; ++i) {
        // Deterministic monotonic time: never reads the OS wall clock, so a
        // lockstep replay is reproducible regardless of scheduling.
        lockstep_clock_ns_ += period_ns_;
        if (mailbox_.has_fresh()) sim_->note_output_overrun();
        state::StateSnapshot& slot = mailbox_.producer_slot();
        const bool ok = sim_->run_frame(lockstep_clock_ns_, slot);
        mailbox_.publish();
        ever_published_.store(true, std::memory_order_release);
        if (!ok) {
            diverged = true;
            break;
        }
    }
    return diverged ? BIO_ERR_NUMERICAL : BIO_OK;
}

int Runtime::reset(const BioResetOptions* opts) {
    int keyframe = -1;
    bool clear = true;
    bool set_running = false;
    bool run = false;
    if (opts) {
        if (opts->use_keyframe) keyframe = static_cast<int>(opts->keyframe_index);
        clear = opts->clear_counters != 0;
        set_running = true;
        run = opts->start != 0;
    }

    {
        std::lock_guard<std::mutex> lk(sim_mutex_);
        sim_->reset(keyframe, clear);
        lockstep_clock_ns_ = 0;  // restart the deterministic lockstep clock
        ++model_generation_;     // invalidate outstanding fit candidates (ABI minor 7)
        publish_snapshot_locked(win::now_ns());
    }
    if (set_running) paused_.store(!run, std::memory_order_release);
    return BIO_OK;
}

int Runtime::save_state(BioSerializedState& state) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    const size_t payload = sim_->serialize(nullptr, 0);
    const size_t total = sizeof(BlobHeader) + payload;

    if (!state.data) {
        state.size = total;
        return BIO_OK;  // size query
    }
    if (state.size < total) {
        state.size = total;
        return BIO_ERR_SERIALIZE;
    }

    BlobHeader h{};
    std::memcpy(h.magic, kBlobMagic, sizeof(h.magic));
    h.format_version = kBlobFormatVersion;
    h.mujoco_version = mj_version();
    std::memcpy(h.model_hash, model_->model_hash().data(), sizeof(h.model_hash));
    h.payload_bytes = payload;
    std::memcpy(state.data, &h, sizeof(h));
    sim_->serialize(state.data + sizeof(h), payload);
    state.size = total;
    return BIO_OK;
}

int Runtime::restore_state(const BioSerializedState& state) {
    if (!state.data || state.size < sizeof(BlobHeader)) return BIO_ERR_SERIALIZE;
    BlobHeader h{};
    std::memcpy(&h, state.data, sizeof(h));
    if (std::memcmp(h.magic, kBlobMagic, sizeof(h.magic)) != 0) return BIO_ERR_SERIALIZE;
    if (h.format_version != kBlobFormatVersion) return BIO_ERR_SERIALIZE;
    if (h.mujoco_version != mj_version()) return BIO_ERR_SERIALIZE;
    if (std::memcmp(h.model_hash, model_->model_hash().data(), sizeof(h.model_hash)) != 0)
        return BIO_ERR_SERIALIZE;
    if (state.size < sizeof(BlobHeader) + h.payload_bytes) return BIO_ERR_SERIALIZE;

    std::lock_guard<std::mutex> lk(sim_mutex_);
    if (!sim_->deserialize(state.data + sizeof(h), h.payload_bytes)) return BIO_ERR_SERIALIZE;
    ++model_generation_;  // invalidate outstanding fit candidates (ABI minor 7)
    publish_snapshot_locked(win::now_ns());
    return BIO_OK;
}

int Runtime::set_mocap_pose(uint32_t mocap_index, const double pos[3], const double quat_wxyz[4]) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->set_mocap_pose(mocap_index, pos, quat_wxyz);
}

int Runtime::set_body_wrench(uint32_t body_index, const double force[3], const double torque[3]) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->set_body_wrench(body_index, force, torque);
}

int Runtime::set_gravity(const double gravity[3]) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->set_gravity(gravity);
}

int Runtime::submit_fusimotor(const float* gamma, uint32_t count) {
    if (!gamma) return BIO_ERR_INVALID_ARGUMENT;
    if (count != spindle_count_) return BIO_ERR_CHANNEL_MISMATCH;
    // Lock-free freshest-wins, like activation. A zero-spindle model has an empty
    // ring; a push of count 0 succeeds but carries nothing. Sequence/time are not
    // meaningful for gamma (latest-wins), so a monotonic counter suffices.
    const bool ok = fusimotor_ring_->push(++fusimotor_seq_, 0, count, gamma, nullptr);
    return ok ? BIO_OK : BIO_ERR_STALE_FRAME;
}

int Runtime::inverse_activation(const double* qpos, uint32_t nq, const double* qvel,
                                const double* qacc, uint32_t nv, double* out_activation,
                                uint32_t nu) {
    // Control-plane: exclude the sim thread while the scratch mjData is used. The
    // solve never touches the live d_ / rings, so a running forward sim is
    // undisturbed apart from this brief lock.
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->inverse_activation(qpos, nq, qvel, qacc, nv, out_activation, nu);
}

int Runtime::inverse_activation_for_joints(const uint32_t* joint_index, const double* value,
                                           uint32_t count, int normalized, double* out_activation,
                                           uint32_t nu) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->inverse_activation_for_joints(joint_index, value, count, normalized,
                                               out_activation, nu);
}

int Runtime::solve_activation_for_generalized_force(const double* qpos, uint32_t nq,
                                                    const double* qfrc, uint32_t nv,
                                                    double* out_activation, uint32_t nu,
                                                    const double* activation_weights,
                                                    const uint8_t* constrained_dofs) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->solve_activation_for_generalized_force(qpos, nq, qfrc, nv, out_activation, nu,
                                                        activation_weights, constrained_dofs);
}

int Runtime::bias_force(const double* qpos, uint32_t nq, double* out_qfrc, uint32_t nv) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->bias_force(qpos, nq, out_qfrc, nv);
}

int Runtime::solve_cmc_trajectory(const BioCmcTrajectoryInput* input, const BioCmcOptions* options,
                                  double* out_activation, uint32_t out_activation_len,
                                  double* out_tracking_residual, uint32_t out_tracking_residual_len,
                                  int64_t* out_frame_time_ns, BioCmcDiagnostics* diagnostics) {
    constexpr size_t kRequiredInput = offsetof(BioCmcTrajectoryInput, timestamps_ns) +
                                      sizeof(BioCmcTrajectoryInput::timestamps_ns);
    if (!input || !out_activation || input->struct_size < kRequiredInput)
        return BIO_ERR_INVALID_ARGUMENT;
    if (options && options->struct_size < sizeof(uint32_t)) return BIO_ERR_INVALID_ARGUMENT;
    if (diagnostics && diagnostics->struct_size < sizeof(uint32_t)) return BIO_ERR_INVALID_ARGUMENT;

    BioCmcTrajectoryInput in{};
    std::memcpy(&in, input, std::min<size_t>(input->struct_size, sizeof(in)));
    const uint64_t activation_count = static_cast<uint64_t>(in.nframes) * channel_count_;
    if (activation_count > UINT32_MAX || out_activation_len < activation_count)
        return BIO_ERR_INVALID_ARGUMENT;
    if ((out_tracking_residual == nullptr) != (out_tracking_residual_len == 0) ||
        (out_tracking_residual && out_tracking_residual_len < in.nframes))
        return BIO_ERR_INVALID_ARGUMENT;

    BioCmcOptions opts{};
    opts.struct_size = sizeof(opts);
    opts.smoothing_window = 5;
    opts.polynomial_order = 3;
    opts.segmentation_mode = BIO_CMC_SEGMENT_RUNTIME;
    opts.kp = 100.0;
    opts.kv = 20.0;
    opts.activation_substeps = 8;
    opts.min_segment_frames = 3;
    opts.speed_minima_threshold = 0.12;
    if (options) {
        BioCmcOptions supplied{};
        std::memcpy(&supplied, options, std::min<size_t>(options->struct_size, sizeof(supplied)));
#define CMC_OPTION_PRESENT(field) \
    struct_has(options->struct_size, offsetof(BioCmcOptions, field), sizeof(supplied.field))
        if (CMC_OPTION_PRESENT(smoothing_window) && supplied.smoothing_window)
            opts.smoothing_window = supplied.smoothing_window;
        if (CMC_OPTION_PRESENT(polynomial_order) && supplied.polynomial_order)
            opts.polynomial_order = supplied.polynomial_order;
        if (CMC_OPTION_PRESENT(segmentation_mode))
            opts.segmentation_mode = supplied.segmentation_mode;
        if (CMC_OPTION_PRESENT(kp) && supplied.kp != 0.0) opts.kp = supplied.kp;
        if (CMC_OPTION_PRESENT(kv) && supplied.kv != 0.0) opts.kv = supplied.kv;
        if (CMC_OPTION_PRESENT(activation_weights))
            opts.activation_weights = supplied.activation_weights;
        if (CMC_OPTION_PRESENT(activation_weights_len))
            opts.activation_weights_len = supplied.activation_weights_len;
        if (CMC_OPTION_PRESENT(constrained_dofs)) opts.constrained_dofs = supplied.constrained_dofs;
        if (CMC_OPTION_PRESENT(constrained_dofs_len))
            opts.constrained_dofs_len = supplied.constrained_dofs_len;
        if (CMC_OPTION_PRESENT(co_contraction_prior))
            opts.co_contraction_prior = supplied.co_contraction_prior;
        if (CMC_OPTION_PRESENT(activation_substeps) && supplied.activation_substeps)
            opts.activation_substeps = supplied.activation_substeps;
        if (CMC_OPTION_PRESENT(min_segment_frames) && supplied.min_segment_frames)
            opts.min_segment_frames = supplied.min_segment_frames;
        if (CMC_OPTION_PRESENT(speed_minima_threshold) && supplied.speed_minima_threshold != 0.0)
            opts.speed_minima_threshold = supplied.speed_minima_threshold;
        if (CMC_OPTION_PRESENT(reserved)) {
            for (uint32_t value : supplied.reserved)
                if (value != 0) return BIO_ERR_INVALID_ARGUMENT;
        }
#undef CMC_OPTION_PRESENT
    }
    if ((opts.activation_weights == nullptr) != (opts.activation_weights_len == 0) ||
        (opts.activation_weights && opts.activation_weights_len != channel_count_) ||
        (opts.constrained_dofs == nullptr) != (opts.constrained_dofs_len == 0) ||
        (opts.constrained_dofs && opts.constrained_dofs_len != model_->dims().nv))
        return BIO_ERR_INVALID_ARGUMENT;

    sim::CmcResult result;
    int status;
    uint64_t generation;
    {
        std::lock_guard<std::mutex> lk(sim_mutex_);
        status = sim_->solve_cmc_trajectory(in, opts, out_activation, result);
        generation = model_generation_;
    }
    if (status != BIO_OK && status != BIO_ERR_INFEASIBLE) return status;
    if (out_tracking_residual)
        std::memcpy(out_tracking_residual, result.tracking_residual.data(),
                    sizeof(double) * in.nframes);
    if (out_frame_time_ns)
        std::memcpy(out_frame_time_ns, in.timestamps_ns, sizeof(int64_t) * in.nframes);

    if (diagnostics) {
        const uint32_t caller_size = diagnostics->struct_size;
#define WRITE_CMC_DIAG(field, value)                                    \
    do {                                                                \
        if (struct_has(caller_size, offsetof(BioCmcDiagnostics, field), \
                       sizeof(diagnostics->field)))                     \
            diagnostics->field = (value);                               \
    } while (false)
        WRITE_CMC_DIAG(frame_count, in.nframes);
        WRITE_CMC_DIAG(actuator_count, channel_count_);
        WRITE_CMC_DIAG(sub_movement_count, result.sub_movement_count);
        WRITE_CMC_DIAG(infeasible_frame_count, result.infeasible_frame_count);
        WRITE_CMC_DIAG(saturated_actuator_count, result.saturated_actuator_count);
        WRITE_CMC_DIAG(analysis_lookahead_frames, result.analysis_lookahead_frames);
        WRITE_CMC_DIAG(reserved, 0u);
        WRITE_CMC_DIAG(tracking_residual_rms, result.tracking_residual_rms);
        WRITE_CMC_DIAG(first_input_time_ns, in.timestamps_ns[0]);
        WRITE_CMC_DIAG(last_input_time_ns, in.timestamps_ns[in.nframes - 1]);
        WRITE_CMC_DIAG(analysis_latency_ns, result.analysis_latency_ns);
        WRITE_CMC_DIAG(model_generation, generation);
#undef WRITE_CMC_DIAG
    }
    return status;
}

void Runtime::build_mesh_geometry_locked() {
    const mjModel* m = model_->handle();
    mesh_geoms_.clear();
    // One entry per render geom of type mesh. All pointers borrow mjModel storage,
    // which is immutable after compile and outlives the handle. mesh_face indices
    // are already mesh-local (0-based within the mesh's own vertex block), so they
    // index directly into the per-geom `vertices` slice with no global offset.
    for (int i = 0; i < m->ngeom; ++i) {
        if (m->geom_type[i] != mjGEOM_MESH) continue;
        const int dataid = m->geom_dataid[i];
        if (dataid < 0) continue;  // defensive: a mesh geom always has a mesh dataid

        BioMeshGeom g{};
        g.body_index = static_cast<uint32_t>(m->geom_bodyid[i]);
        g.geom_index = static_cast<uint32_t>(i);
        g.local_pos[0] = m->geom_pos[3 * i + 0];
        g.local_pos[1] = m->geom_pos[3 * i + 1];
        g.local_pos[2] = m->geom_pos[3 * i + 2];
        g.local_quat[0] = m->geom_quat[4 * i + 0];
        g.local_quat[1] = m->geom_quat[4 * i + 1];
        g.local_quat[2] = m->geom_quat[4 * i + 2];
        g.local_quat[3] = m->geom_quat[4 * i + 3];

        const int vadr = m->mesh_vertadr[dataid];
        const int vnum = m->mesh_vertnum[dataid];
        const int fadr = m->mesh_faceadr[dataid];
        const int fnum = m->mesh_facenum[dataid];
        g.vertices = m->mesh_vert + static_cast<size_t>(vadr) * 3;
        g.vertex_count = static_cast<uint32_t>(vnum);
        g.indices = m->mesh_face + static_cast<size_t>(fadr) * 3;
        g.triangle_count = static_cast<uint32_t>(fnum);

        mesh_geoms_.push_back(g);
    }
    mesh_geoms_built_ = true;
}

int Runtime::mesh_geometry(BioMeshGeometry& out) {
    if (out.struct_size < sizeof(BioMeshGeometry)) return BIO_ERR_INVALID_ARGUMENT;
    // One-shot at load; take the sim mutex so the (immutable) build races nothing.
    std::lock_guard<std::mutex> lk(sim_mutex_);
    if (!mesh_geoms_built_) build_mesh_geometry_locked();
    out.geom_count = static_cast<uint32_t>(mesh_geoms_.size());
    out.geoms = mesh_geoms_.empty() ? nullptr : mesh_geoms_.data();
    return BIO_OK;
}

void Runtime::build_muscle_viz_geometry_locked() {
    const MuscleVizModelData data = build_muscle_viz_geometry(model_->handle());
    muscle_viz_channel_fingerprint_ = data.channel_fingerprint;
    muscle_viz_points_.clear();
    muscle_viz_geometries_.clear();
    size_t point_count = 0;
    for (const auto& geometry : data.geometries) point_count += geometry.points.size();
    muscle_viz_points_.reserve(point_count);
    muscle_viz_geometries_.reserve(data.geometries.size());
    for (const auto& geometry : data.geometries) {
        const size_t point_start = muscle_viz_points_.size();
        for (const auto& point : geometry.points) {
            BioMuscleVizPoint out{};
            out.body_index = point.body_index;
            out.kind = point.kind;
            out.source_type = point.source_type;
            out.source_index = point.source_index;
            out.local_pos[0] = point.local_pos[0];
            out.local_pos[1] = point.local_pos[1];
            out.local_pos[2] = point.local_pos[2];
            muscle_viz_points_.push_back(out);
        }
        BioMuscleVizGeom out{};
        out.channel_index = geometry.channel_index;
        out.tendon_index = geometry.tendon_index;
        out.provenance_flags = geometry.provenance_flags;
        out.point_count = static_cast<uint32_t>(geometry.points.size());
        out.points = muscle_viz_points_.data() + point_start;
        muscle_viz_geometries_.push_back(out);
    }
    muscle_viz_built_ = true;
}

int Runtime::muscle_viz_geometry(BioMuscleVizGeometry& out) {
    if (out.struct_size < sizeof(BioMuscleVizGeometry)) return BIO_ERR_INVALID_ARGUMENT;
    std::lock_guard<std::mutex> lk(sim_mutex_);
    if (!muscle_viz_built_) build_muscle_viz_geometry_locked();
    out.geometry_count = static_cast<uint32_t>(muscle_viz_geometries_.size());
    out.geometries = muscle_viz_geometries_.empty() ? nullptr : muscle_viz_geometries_.data();
    out.channel_fingerprint = muscle_viz_channel_fingerprint_.c_str();
    return BIO_OK;
}

// --- External kinematic fit (ABI minor 7) ----------------------------------

namespace {
// Copy a Simulator FitResult's scalar diagnostics into a BioFitDiagnostics,
// honoring the caller's struct_size (all fields here fit within the single ABI
// minor 7 struct, so this is a straight copy once struct_size is large enough).
void fill_diag(BioFitDiagnostics& d, const sim::FitResult& r, int64_t capture_time_ns,
               uint64_t generation) {
    d.space = r.space;
    d.observation_count = r.observation_count;
    d.matched_count = r.matched_count;
    d.rejected_count = r.rejected_count;
    d.iterations = r.iterations;
    d.clamped_joint_count = r.clamped_joint_count;
    d.converged = r.converged;
    d.residual_rms_before = r.residual_rms_before;
    d.residual_rms_after = r.residual_rms_after;
    d.max_abs_dq = r.max_abs_dq;
    d.capture_time_ns = capture_time_ns;
    d.base_sim_time_ns = r.base_sim_time_ns;
    d.model_generation = generation;
}
}  // namespace

int Runtime::fit_observations(const BioObservationBatch* batch, const BioFitOptions* options,
                              BioFitCandidate** out_candidate, BioFitDiagnostics* out_diagnostics) {
    if (out_candidate) *out_candidate = nullptr;
    if (!batch) return BIO_ERR_INVALID_ARGUMENT;
    if (batch->struct_size < sizeof(BioObservationBatch)) return BIO_ERR_INVALID_ARGUMENT;
    if (options && options->struct_size < sizeof(BioFitOptions)) return BIO_ERR_INVALID_ARGUMENT;

    BioFitOptions opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.struct_size = sizeof(opts);
    if (options) {
        opts.max_iterations = options->max_iterations;
        opts.damping = options->damping;
        opts.convergence_eps = options->convergence_eps;
    }

    sim::FitResult result;
    int status;
    uint64_t gen;
    {
        // Control-plane: exclude the sim thread while the fit scratch is used. The
        // solve never touches the live d_ / rings, so a running forward sim is
        // undisturbed apart from this brief lock.
        std::lock_guard<std::mutex> lk(sim_mutex_);
        status = sim_->fit_observations(*batch, opts, result);
        gen = model_generation_;
    }

    // Diagnostics are populated even on a rejected batch (matched_count etc.), so a
    // caller can see WHY it was rejected.
    if (out_diagnostics && out_diagnostics->struct_size >= sizeof(BioFitDiagnostics)) {
        fill_diag(*out_diagnostics, result, batch->capture_time_ns, gen);
    }
    if (status != BIO_OK) return status;

    auto* c = new (std::nothrow) BioFitCandidate();
    if (!c) return BIO_ERR_INTERNAL;
    c->owner = this;
    c->generation = gen;
    c->consumed = false;
    c->qpos = result.qpos;
    c->diag.struct_size = sizeof(BioFitDiagnostics);
    fill_diag(c->diag, result, batch->capture_time_ns, gen);

    if (out_candidate)
        *out_candidate = c;
    else
        delete c;  // caller does not want the candidate; do not leak it
    return BIO_OK;
}

int Runtime::apply_fit_candidate(BioFitCandidate* candidate, uint32_t joint_limit_policy) {
    if (!candidate) return BIO_ERR_INVALID_ARGUMENT;
    // Foreign handle, stale generation, or an already-consumed candidate are all
    // rejected as no-longer-applicable (BIO_ERR_STALE_FRAME), deterministically.
    if (candidate->owner != this) return BIO_ERR_STALE_FRAME;
    if (candidate->consumed) return BIO_ERR_STALE_FRAME;

    std::lock_guard<std::mutex> lk(sim_mutex_);
    if (candidate->generation != model_generation_) return BIO_ERR_STALE_FRAME;
    // BIO_FIT_LIMIT_REJECT: refuse a candidate whose fit saturated a joint limit
    // (the observations implied an out-of-range posture). The staged qpos itself is
    // always limit-respecting, so BIO_FIT_LIMIT_CLAMP simply applies it.
    if (joint_limit_policy == BIO_FIT_LIMIT_REJECT && candidate->diag.clamped_joint_count > 0)
        return BIO_ERR_INFEASIBLE;

    const int st =
        sim_->stage_fit_qpos(candidate->qpos.data(), static_cast<uint32_t>(candidate->qpos.size()));
    if (st != BIO_OK) return st;
    candidate->consumed = true;  // one-shot: a second apply is rejected above
    return BIO_OK;
}

int Runtime::evaluate_pose(const double* qpos, uint32_t nq, double* out_site_pose,
                           uint32_t site_pose_count, double* out_body_pose,
                           uint32_t body_pose_count) {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    return sim_->evaluate_pose(qpos, nq, out_site_pose, site_pose_count, out_body_pose,
                               body_pose_count);
}

}  // namespace biomech::runtime
