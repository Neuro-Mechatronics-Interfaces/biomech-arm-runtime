#include "runtime/runtime.hpp"

#include <mujoco/mujoco.h>

#include <chrono>
#include <cstring>

#include "runtime/manifest.hpp"
#include "windows/hires_clock.hpp"

namespace biomech::runtime {
namespace {

constexpr uint32_t kBlobFormatVersion = 1;
constexpr char kBlobMagic[8] = {'B', 'I', 'O', 'M', 'S', 'T', '0', '1'};

#pragma pack(push, 1)
struct BlobHeader {
    char magic[8];
    uint32_t format_version;
    int32_t mujoco_version;
    char model_hash[16]; // FNV-1a hex, no NUL
    uint64_t payload_bytes;
};
#pragma pack(pop)

double or_default(double v, double d) { return v > 0.0 ? v : d; }

} // namespace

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

    rt->sim_cfg_.substeps_per_frame = cfg.substeps_per_frame ? cfg.substeps_per_frame : 5;
    rt->sim_cfg_.clamp_policy = cfg.clamp_policy;
    rt->sim_cfg_.missing_policy = cfg.missing_input_policy;
    rt->sim_cfg_.missing_grace_ms = or_default(cfg.missing_grace_ms, 30.0);
    rt->sim_cfg_.missing_decay_tau_ms = or_default(cfg.missing_decay_tau_ms, 50.0);
    rt->sim_cfg_.stale_threshold_ms = or_default(cfg.stale_threshold_ms, 200.0);
    rt->sim_cfg_.emit_qacc = cfg.emit_qacc != 0;

    rt->period_ns_ = static_cast<int64_t>(rt->sim_cfg_.substeps_per_frame *
                                          rt->model_->timestep_s() * 1e9);
    if (rt->period_ns_ <= 0) rt->period_ns_ = 2'000'000;

    // Input queue: 256 slots is far above the ~1 frame/10ms arrival rate.
    rt->ring_ = std::make_unique<transport::SpscActivationRing>(256, rt->channel_count_);

    rt->sim_ = std::make_unique<sim::Simulator>(*rt->model_, *rt->ring_, rt->sim_cfg_, err);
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
            next = now; // resync to avoid a catch-up spiral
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
    set(s.qfrc_actuator.data(), s.qfrc_actuator.size(), out.qfrc_actuator,
        out.qfrc_actuator_count);
    set(s.ten_length.data(), s.ten_length.size(), out.ten_length, out.ten_length_count);
    set(s.ten_velocity.data(), s.ten_velocity.size(), out.ten_velocity, out.ten_velocity_count);
    set(s.site_pose.data(), s.site_pose.size(), out.site_pose, out.site_pose_count);
    set(s.site_vel.data(), s.site_vel.size(), out.site_vel, out.site_vel_count);
    set(s.contact_force.data(), s.contact_force.size(), out.contact_force,
        out.contact_force_count);
    set(s.sensordata.data(), s.sensordata.size(), out.sensordata, out.sensordata_count);

    return BIO_OK;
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
        return BIO_OK; // size query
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
    publish_snapshot_locked(win::now_ns());
    return BIO_OK;
}

} // namespace biomech::runtime
