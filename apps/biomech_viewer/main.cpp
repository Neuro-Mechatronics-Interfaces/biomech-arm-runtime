// biomech_viewer -- native GLFW/OpenGL real-time viewer (Phase 6).
//
// Architecture (see docs/viewer_replay.md and the milestone brief, Parts A-E):
//
//     activation source (--replay recording | --excite)   [activation thread]
//                    |  bio_submit_activation
//                    v
//         runtime simulation thread (authoritative physics, owns its mjData)
//                    |  bio_poll_state  (lock-free)
//                    v
//         snapshot pump  --> RenderSnapshot double buffer  [pump thread]
//                    |
//                    v
//         render thread (this = main thread): interpolate between the two most
//         recent snapshots, load them into a VISUALIZATION-ONLY mjData, run
//         mj_forward, and draw with mjv_/mjr_. The render thread NEVER calls
//         mj_step and never writes the runtime's simulation state.
//
// Invariants preserved:
//   * The render thread owns a second, visualization-only mjModel/mjData. It is
//     populated from immutable RenderSnapshots; the runtime's mjData is never
//     touched by rendering (approach #1 from the brief).
//   * Physics never waits for the renderer: the snapshot hand-off is a latest-
//     value buffer; intermediate frames are dropped and counted, never queued.
//   * Camera manipulation and overlays touch only the viz state.
//   * A minimized or stopped renderer does not stop physics.
//
// This file needs GLFW + MuJoCo's mjv_/mjr_ API and only builds behind
// -DBIOMECH_BUILD_VIEWER=ON; headless builds never compile it.
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "biomech/biomech_api.h"
#include "common/manifest_query.hpp"
#include "common/model_arg.hpp"
#include "render/interpolate.hpp"
#include "render/joint_layout.hpp"
#include "render/render_snapshot.hpp"
#include "replay/activation_recording.hpp"

using biomech::render::InterpPlan;
using biomech::render::JointLayout;
using biomech::render::JointType;
using biomech::render::RenderSnapshot;

namespace {

// ------------------------------------------------------------------ globals
// GLFW callbacks are C function pointers, so the interactive state they mutate is
// file-scope. Everything the render thread reads/writes lives here; the sim and
// activation threads never touch it.
struct ViewerState {
    // MuJoCo visualization objects (render thread only).
    mjModel* vm = nullptr;   // visualization-only model
    mjData* vd = nullptr;    // visualization-only data
    mjvCamera cam;
    mjvOption opt;
    mjvScene scn;
    mjrContext con;
    mjvPerturb pert;

    // Interaction.
    bool button_left = false, button_middle = false, button_right = false;
    double lastx = 0, lasty = 0;
    bool visual_paused = false;   // freeze visual updates (physics keeps running)
    bool single_step_vis = false; // one visual refresh while paused
    int muscle_color_mode = 0;    // 0 original, 1 ctrl, 2 act, 3 force
    int overlay_mask = 0x7;       // bit0 timing, bit1 model, bit2 help
    int camera_preset = 0;
    int tracked_body = -1;

    // Model metadata resolved once.
    biomech::apps::ManifestInfo manifest;
    JointLayout layout;
    // Actuator -> tendon id for muscle coloring (‑1 if not tendon-driven).
    std::vector<int> act_tendon;
    // Force normalization reference (documented policy): running max |force|.
    double force_ref = 1.0;

    // Selected camera targets from metadata / model extent.
    std::vector<int> preset_bodies; // body ids for fixed presets
};
ViewerState g;

// ------------------------------------------------------ render-snapshot buffer
// Holds the two most recent snapshots (prev, curr) for interpolation. The pump
// thread writes under a short mutex; the render thread copies both out under the
// same mutex. This mutex is NEVER taken by the runtime's simulation thread (that
// path is the lock-free bio_poll_state mailbox), so physics never blocks on it.
struct SnapshotBuffer {
    std::mutex mu;
    RenderSnapshot prev;
    RenderSnapshot curr;
    // Metrics (Part B "track and report").
    std::atomic<uint64_t> published{0}; // sim snapshots the pump observed as new
    std::atomic<uint64_t> consumed{0};  // snapshots the renderer actually drew
    std::atomic<uint64_t> dropped{0};   // new snapshots superseded before drawn

    void push(const RenderSnapshot& s) {
        std::lock_guard<std::mutex> lk(mu);
        // If curr was never consumed before being overwritten, it was dropped.
        prev = curr;
        curr = s;
    }
    // Copy the current pair out. Returns false until at least one snapshot exists.
    bool snapshot(RenderSnapshot& out_prev, RenderSnapshot& out_curr) {
        std::lock_guard<std::mutex> lk(mu);
        if (!curr.valid) return false;
        out_prev = prev.valid ? prev : curr;
        out_curr = curr;
        return true;
    }
};
SnapshotBuffer g_buf;

std::atomic<bool> g_running{true};

int64_t wall_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

// ------------------------------------------------------------- model helpers
void build_joint_layout(const mjModel* m, JointLayout& layout) {
    layout.nq = m->nq;
    layout.nv = m->nv;
    for (int j = 0; j < m->njnt; ++j) {
        JointType t;
        switch (m->jnt_type[j]) {
            case mjJNT_FREE: t = JointType::Free; break;
            case mjJNT_BALL: t = JointType::Ball; break;
            case mjJNT_SLIDE: t = JointType::Slide; break;
            default: t = JointType::Hinge; break;
        }
        layout.add(t, m->jnt_qposadr[j], m->jnt_dofadr[j]);
    }
}

// Map each actuator to the tendon it drives (for muscle coloring), or -1.
void build_actuator_tendon_map(const mjModel* m, std::vector<int>& out) {
    out.assign(m->nu, -1);
    for (int a = 0; a < m->nu; ++a)
        if (m->actuator_trntype[a] == mjTRN_TENDON) out[a] = m->actuator_trnid[2 * a];
}

// ------------------------------------------------------------- GLFW callbacks
void cb_keyboard(GLFWwindow* w, int key, int, int act, int) {
    if (act != GLFW_PRESS && act != GLFW_REPEAT) return;
    switch (key) {
        case GLFW_KEY_SPACE: g.visual_paused = !g.visual_paused; break;
        case GLFW_KEY_RIGHT: g.single_step_vis = true; break; // one visual refresh
        case GLFW_KEY_BACKSPACE: {
            // Reset the CAMERA only (never physics from here).
            mjv_defaultFreeCamera(g.vm, &g.cam);
            break;
        }
        case GLFW_KEY_C: // cycle muscle color mode
            g.muscle_color_mode = (g.muscle_color_mode + 1) % 4;
            break;
        case GLFW_KEY_T: // toggle timing overlay
            g.overlay_mask ^= 0x1;
            break;
        case GLFW_KEY_M: // toggle model overlay
            g.overlay_mask ^= 0x2;
            break;
        case GLFW_KEY_H: // toggle help overlay
            g.overlay_mask ^= 0x4;
            break;
        case GLFW_KEY_F1: // contact points
            g.opt.flags[mjVIS_CONTACTPOINT] = !g.opt.flags[mjVIS_CONTACTPOINT];
            break;
        case GLFW_KEY_F2: // contact forces
            g.opt.flags[mjVIS_CONTACTFORCE] = !g.opt.flags[mjVIS_CONTACTFORCE];
            break;
        case GLFW_KEY_TAB: { // cycle fixed camera presets / body tracking
            if (!g.preset_bodies.empty()) {
                g.camera_preset = (g.camera_preset + 1) % (static_cast<int>(g.preset_bodies.size()) + 1);
                if (g.camera_preset == 0) {
                    g.cam.type = mjCAMERA_FREE;
                    g.tracked_body = -1;
                } else {
                    g.tracked_body = g.preset_bodies[g.camera_preset - 1];
                    g.cam.type = mjCAMERA_TRACKING;
                    g.cam.trackbodyid = g.tracked_body;
                }
            }
            break;
        }
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
        default: break;
    }
}

void cb_mouse_button(GLFWwindow* w, int, int, int) {
    g.button_left = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    g.button_middle = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    g.button_right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    glfwGetCursorPos(w, &g.lastx, &g.lasty);
}

void cb_mouse_move(GLFWwindow* w, double xpos, double ypos) {
    if (!g.button_left && !g.button_middle && !g.button_right) return;
    const double dx = xpos - g.lastx, dy = ypos - g.lasty;
    g.lastx = xpos;
    g.lasty = ypos;
    int width, height;
    glfwGetWindowSize(w, &width, &height);
    const bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                       glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    mjtMouse action;
    if (g.button_right) action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;      // pan
    else if (g.button_left) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V; // orbit
    else action = mjMOUSE_ZOOM;
    mjv_moveCamera(g.vm, action, dx / height, dy / height, &g.scn, &g.cam);
}

void cb_scroll(GLFWwindow*, double, double yoffset) {
    mjv_moveCamera(g.vm, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &g.scn, &g.cam); // zoom
}

// -------------------------------------------------------- snapshot conversion
void copy_frame_to_snapshot(const BioStateFrame& sf, RenderSnapshot& s) {
    s.valid = true;
    s.state_flags = sf.flags;
    s.sim_time_s = sf.sim_time_s;
    s.sim_time_ns = sf.sim_time_ns;
    s.produced_wall_ns = sf.produced_wall_ns;
    s.input_source_time_ns = sf.input_source_time_ns;
    s.input_age_ns = sf.input_age_ns;
    s.frame_index = sf.frame_index;
    s.applied_sequence = sf.applied_sequence;
    s.dropped_input_count = sf.dropped_input_count;
    s.output_overrun_count = sf.output_overrun_count;
    s.deadline_miss_count = sf.deadline_miss_count;
    s.numerical_warning_count = sf.numerical_warning_count;
    std::memcpy(s.qpos.data(), sf.qpos, s.qpos.size() * sizeof(double));
    std::memcpy(s.qvel.data(), sf.qvel, s.qvel.size() * sizeof(double));
    for (size_t i = 0; i < s.ctrl.size(); ++i) s.ctrl[i] = sf.ctrl[i];
    std::memcpy(s.act.data(), sf.act, s.act.size() * sizeof(double));
    std::memcpy(s.actuator_force.data(), sf.actuator_force,
                s.actuator_force.size() * sizeof(double));
}

// ----------------------------------------------------------- muscle coloring
// Map a normalized activity level [0,1] to a color: grey (inactive) -> red
// (active). Alpha is preserved from the original geom.
void activity_color(double v, float* rgba) {
    v = std::clamp(v, 0.0, 1.0);
    rgba[0] = static_cast<float>(0.5 + 0.5 * v);        // red rises with activity
    rgba[1] = static_cast<float>(0.5 * (1.0 - v));      // green falls
    rgba[2] = static_cast<float>(0.5 * (1.0 - v));      // blue falls
    // rgba[3] kept by caller
}

// After mjv_updateScene, recolor tendon geoms by the driving muscle's activity.
// `mode`: 1=ctrl 2=act 3=force. Preserves original colors for mode 0.
void recolor_muscles(const RenderSnapshot& s, int mode) {
    if (mode == 0) return;
    const mjModel* m = g.vm;
    // Per-tendon activity value.
    std::vector<double> tendon_val(m->ntendon, 0.0);
    std::vector<uint8_t> tendon_has(m->ntendon, 0);
    double frame_max_force = 1e-6;
    for (int a = 0; a < m->nu; ++a) {
        const int ten = g.act_tendon[a];
        if (ten < 0) continue;
        double v = 0.0;
        if (mode == 1) {
            v = (a < static_cast<int>(s.ctrl.size())) ? s.ctrl[a] : 0.0;
        } else if (mode == 2) {
            const int ai = g.manifest.channels.size() > static_cast<size_t>(a)
                               ? g.manifest.channels[a].act_index
                               : -1;
            v = (ai >= 0 && ai < static_cast<int>(s.act.size())) ? s.act[ai] : 0.0;
        } else { // force
            const double f = (a < static_cast<int>(s.actuator_force.size()))
                                 ? std::fabs(s.actuator_force[a])
                                 : 0.0;
            frame_max_force = std::max(frame_max_force, f);
            v = f; // normalized below
        }
        tendon_val[ten] = std::max(tendon_val[ten], v);
        tendon_has[ten] = 1;
    }
    // Force mode: normalize by a running reference (documented policy) so colors
    // are stable frame-to-frame rather than re-scaling every frame.
    if (mode == 3) {
        g.force_ref = std::max(g.force_ref * 0.999, frame_max_force);
        for (int t = 0; t < m->ntendon; ++t)
            if (tendon_has[t]) tendon_val[t] = tendon_val[t] / g.force_ref;
    }
    for (int i = 0; i < g.scn.ngeom; ++i) {
        mjvGeom& geom = g.scn.geoms[i];
        if (geom.objtype != mjOBJ_TENDON) continue;
        const int ten = geom.objid;
        if (ten < 0 || ten >= m->ntendon || !tendon_has[ten]) continue;
        const float alpha = geom.rgba[3];
        activity_color(tendon_val[ten], geom.rgba);
        geom.rgba[3] = alpha;
    }
}

// --------------------------------------------------------------- pump thread
// Polls the runtime for new snapshots as fast as practical and feeds the buffer.
void pump_thread(BioHandle* h) {
    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    RenderSnapshot s;
    s.allocate(g.manifest.nq, g.manifest.nv, g.manifest.nu, g.manifest.na);
    uint64_t last_frame_index = ~0ULL;
    while (g_running.load(std::memory_order_acquire)) {
        if (bio_poll_state(h, &sf) == BIO_OK && sf.frame_index != last_frame_index) {
            last_frame_index = sf.frame_index;
            copy_frame_to_snapshot(sf, s);
            g_buf.published.fetch_add(1, std::memory_order_relaxed);
            g_buf.push(s);
        }
        // Poll faster than the ~100 Hz sim cadence so no snapshot is missed here;
        // this thread never blocks the sim thread (bio_poll_state is lock-free).
        std::this_thread::sleep_for(std::chrono::microseconds(2000));
    }
}

// -------------------------------------------------------- activation thread
struct ActivationSource {
    bool from_recording = false;
    bool loop = false;
    std::vector<biomech::replay::FrameRecord> frames; // submitted frames
    float excite = 0.0f;
    int channel = -1;
    double interval_s = 0.010;
    uint32_t nch = 0;
};

void activation_thread(BioHandle* h, ActivationSource src) {
    const int64_t period_ns = static_cast<int64_t>(src.interval_s * 1e9);
    std::vector<float> exc(src.nch, 0.0f);
    uint64_t seq = 1;
    size_t rec_idx = 0;
    int64_t next = wall_ns();
    while (g_running.load(std::memory_order_acquire)) {
        BioActivationFrame af;
        std::memset(&af, 0, sizeof(af));
        af.channel_count = src.nch;
        af.source_time_ns = wall_ns();
        if (src.from_recording) {
            if (rec_idx >= src.frames.size()) {
                if (!src.loop) break;
                rec_idx = 0;
            }
            const auto& f = src.frames[rec_idx++];
            af.sequence = seq++;
            af.excitation = f.excitation.data();
            af.validity_mask = f.has_validity() ? f.validity.data() : nullptr;
        } else {
            std::fill(exc.begin(), exc.end(), 0.0f);
            if (src.channel >= 0 && src.channel < static_cast<int>(src.nch)) exc[src.channel] = src.excite;
            else for (auto& e : exc) e = src.excite;
            af.sequence = seq++;
            af.excitation = exc.data();
        }
        bio_submit_activation(h, &af);
        next += period_ns;
        int64_t now = wall_ns();
        if (now < next) std::this_thread::sleep_for(std::chrono::nanoseconds(next - now));
        else next = now;
    }
}

// ------------------------------------------------------------------ overlays
std::string fmt_timing(const RenderSnapshot& s, const InterpPlan& plan, double render_hz,
                       double snapshot_age_ms, double sim_to_render_ms) {
    char b[1024];
    std::snprintf(b, sizeof(b),
                  "sim time      %.3f s\n"
                  "wall          %.3f s\n"
                  "activation    %.1f ms (%.0f Hz)\n"
                  "model dt      %.4f s x %u substeps\n"
                  "render        %.0f Hz\n"
                  "interp frac   %.2f %s\n"
                  "snapshot age  %.1f ms\n"
                  "sim->render   %.1f ms\n"
                  "input age     %.1f ms\n"
                  "deadline miss %llu\n"
                  "input drops   %llu\n"
                  "out overrun   %llu\n"
                  "num warnings  %llu\n"
                  "render drops  %llu",
                  s.sim_time_s, wall_ns() / 1e9, g.manifest.activation_interval_s * 1e3,
                  1.0 / std::max(1e-9, g.manifest.activation_interval_s),
                  g.manifest.physics_timestep_s, g.manifest.substeps_per_frame, render_hz,
                  plan.fraction, plan.active ? (plan.clamped ? "(clamped)" : "(active)") : "(newest)",
                  snapshot_age_ms, sim_to_render_ms, s.input_age_ns / 1e6,
                  (unsigned long long)s.deadline_miss_count,
                  (unsigned long long)s.dropped_input_count,
                  (unsigned long long)s.output_overrun_count,
                  (unsigned long long)s.numerical_warning_count,
                  (unsigned long long)(g_buf.published.load() - g_buf.consumed.load()));
    return b;
}

std::string fmt_model(const RenderSnapshot& s) {
    const char* color_mode[] = {"original", "ctrl", "act", "force"};
    char b[512];
    std::snprintf(b, sizeof(b),
                  "model         %s\n"
                  "nq/nv/nu/na   %u/%u/%u/%u\n"
                  "muscle color  %s\n"
                  "camera        %s\n"
                  "applied seq   %llu\n"
                  "flags         %s%s%s",
                  g.manifest.model_id.c_str(), g.manifest.nq, g.manifest.nv, g.manifest.nu,
                  g.manifest.na, color_mode[g.muscle_color_mode],
                  g.cam.type == mjCAMERA_TRACKING ? "tracking" : "free",
                  (unsigned long long)s.applied_sequence,
                  (s.state_flags & BIO_STATE_MISSING_INPUT) ? "MISSING " : "",
                  (s.state_flags & BIO_STATE_DECAYING) ? "DECAYING " : "",
                  (s.state_flags & BIO_STATE_DIVERGED) ? "DIVERGED " : "ok");
    return b;
}

const char* kHelp =
    "Controls\n"
    "Left drag    orbit\n"
    "Right drag   pan\n"
    "Scroll       zoom\n"
    "Backspace    reset camera\n"
    "Tab          cycle camera preset / body track\n"
    "Space        pause visual (physics keeps running)\n"
    "Right arrow  single visual refresh\n"
    "C            cycle muscle color (orig/ctrl/act/force)\n"
    "F1/F2        toggle contact points / forces\n"
    "T/M/H        toggle timing / model / help overlay\n"
    "Esc          quit";

} // namespace

int main(int argc, char** argv) {
    // ------------------------------------------------------------- arguments
    std::string model_arg, replay_path;
    double render_hz = 60.0, duration_s = 0.0, activation_interval_ms = 10.0;
    float excite = 0.0f;
    int channel = -1;
    bool headless = false, loop_replay = false, vsync = true;
    std::string overlay_arg = "timing,model,help", camera_arg;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return (i + 1 < argc) ? argv[++i] : ""; };
        if (a == "--model" || a == "--model-package") model_arg = next();
        else if (a == "--render-hz") render_hz = std::atof(next());
        else if (a == "--duration") duration_s = std::atof(next());
        else if (a == "--activation-interval-ms") activation_interval_ms = std::atof(next());
        else if (a == "--replay") replay_path = next();
        else if (a == "--loop-replay") loop_replay = true;
        else if (a == "--excite") excite = static_cast<float>(std::atof(next()));
        else if (a == "--channel") channel = std::atoi(next());
        else if (a == "--camera") camera_arg = next();
        else if (a == "--overlay") overlay_arg = next();
        else if (a == "--headless") headless = true;
        else if (a == "--vsync") vsync = (std::string(next()) != "off");
        else if (model_arg.empty() && a[0] != '-') model_arg = a;
    }
    if (model_arg.empty()) {
        std::fprintf(stderr, "usage: %s <model|--model-package dir> [--render-hz N] "
                             "[--duration S] [--replay FILE] [--loop-replay] [--excite V] "
                             "[--channel K] [--overlay timing,muscle,...] [--camera NAME] "
                             "[--headless] [--vsync on|off]\n",
                     argv[0]);
        return 2;
    }
    const auto resolved = biomech::apps::resolve_model_arg(model_arg);
    if (!resolved.ok) {
        std::fprintf(stderr, "error: %s\n", resolved.error.c_str());
        return 2;
    }

    // Parse overlay selection.
    g.overlay_mask = 0;
    if (overlay_arg.find("timing") != std::string::npos) g.overlay_mask |= 0x1;
    if (overlay_arg.find("model") != std::string::npos) g.overlay_mask |= 0x2;
    if (overlay_arg.find("help") != std::string::npos) g.overlay_mask |= 0x4;
    if (overlay_arg.find("muscle") != std::string::npos) g.muscle_color_mode = 2; // act

    // ------------------------------------------------------- create runtime
    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = resolved.is_mjb ? nullptr : resolved.path.c_str();
    cfg.model_mjb_path = resolved.is_mjb ? resolved.path.c_str() : nullptr;
    cfg.activation_interval_s = activation_interval_ms * 1e-3;
    cfg.clamp_policy = BIO_CLAMP_TO_RANGE;
    cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY;
    cfg.start_running = 1;
    int status = 0;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        std::fprintf(stderr, "bio_create failed: %s\n", bio_status_string(status));
        return 1;
    }

    // Manifest (once).
    {
        size_t sz = 0;
        bio_get_manifest(h, nullptr, &sz);
        std::string buf(sz, '\0');
        bio_get_manifest(h, buf.data(), &sz);
        if (!buf.empty() && buf.back() == '\0') buf.pop_back();
        g.manifest = biomech::apps::parse_manifest(buf);
    }

    // ------------------------------------------------- visualization mjModel
    // The render thread owns its own model+data; the runtime keeps its own.
    char err[1024] = {0};
    g.vm = resolved.is_mjb ? mj_loadModel(resolved.path.c_str(), nullptr)
                           : mj_loadXML(resolved.path.c_str(), nullptr, err, sizeof(err));
    if (!g.vm) {
        std::fprintf(stderr, "viewer model load failed: %s\n", err[0] ? err : "unknown");
        bio_destroy(h);
        return 1;
    }
    g.vd = mj_makeData(g.vm);
    build_joint_layout(g.vm, g.layout);
    build_actuator_tendon_map(g.vm, g.act_tendon);

    // Camera preset bodies: prefer a hand-root body if present, else the last
    // body; names are resolved once (no hard-coded ids).
    for (const char* nm : {"hand_root", "lunate", "radius", "humerus"}) {
        int id = mj_name2id(g.vm, mjOBJ_BODY, nm);
        if (id >= 0) g.preset_bodies.push_back(id);
    }

    // ---------------------------------------------------- activation source
    ActivationSource src;
    src.interval_s = cfg.activation_interval_s;
    src.nch = g.manifest.nu;
    src.excite = excite;
    src.channel = channel;
    src.loop = loop_replay;
    if (!replay_path.empty()) {
        biomech::replay::RecordingReader rd;
        auto st = rd.load(replay_path);
        if (st != biomech::replay::ReadStatus::Ok && st != biomech::replay::ReadStatus::Truncated) {
            std::fprintf(stderr, "replay load failed: %s\n", biomech::replay::read_status_string(st));
            mj_deleteData(g.vd); mj_deleteModel(g.vm); bio_destroy(h);
            return 1;
        }
        src.from_recording = true;
        src.frames = rd.frames(biomech::replay::FrameKind::Submitted);
        std::printf("replaying %zu frames from %s (loop=%d)\n", src.frames.size(),
                    replay_path.c_str(), loop_replay ? 1 : 0);
    }

    // ------------------------------------------------------------ threads up
    g_running.store(true);
    std::thread pump(pump_thread, h);
    std::thread act(activation_thread, h, src);

    // ------------------------------------------------------- headless branch
    // Headless uses the SAME simulation path; it simply skips window/GL setup.
    // Useful for benchmarking the physics+extraction+snapshot pipeline without a
    // display. Runs for --duration then exits cleanly.
    if (headless) {
        const double secs = duration_s > 0 ? duration_s : 10.0;
        std::printf("headless: running %.1f s (no window)\n", secs);
        const int64_t end = wall_ns() + static_cast<int64_t>(secs * 1e9);
        RenderSnapshot a, b;
        while (wall_ns() < end && g_running.load()) {
            if (g_buf.snapshot(a, b)) g_buf.consumed.fetch_add(1, std::memory_order_relaxed);
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
        g_running.store(false);
        act.join();
        pump.join();
        std::printf("headless done: published=%llu consumed=%llu sim_time=%.3fs\n",
                    (unsigned long long)g_buf.published.load(),
                    (unsigned long long)g_buf.consumed.load(), b.valid ? b.sim_time_s : 0.0);
        mj_deleteData(g.vd);
        mj_deleteModel(g.vm);
        bio_destroy(h);
        return 0;
    }

    // ----------------------------------------------------------- GLFW window
    if (!glfwInit()) {
        std::fprintf(stderr, "glfwInit failed\n");
        g_running.store(false); act.join(); pump.join();
        mj_deleteData(g.vd); mj_deleteModel(g.vm); bio_destroy(h);
        return 1;
    }
    GLFWwindow* window = glfwCreateWindow(1280, 960, "biomech_viewer", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "glfwCreateWindow failed\n");
        glfwTerminate();
        g_running.store(false); act.join(); pump.join();
        mj_deleteData(g.vd); mj_deleteModel(g.vm); bio_destroy(h);
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(vsync ? 1 : 0);

    mjv_defaultCamera(&g.cam);
    mjv_defaultOption(&g.opt);
    mjv_defaultScene(&g.scn);
    mjr_defaultContext(&g.con);
    mjv_defaultPerturb(&g.pert);
    mjv_makeScene(g.vm, &g.scn, 4000); // room for many tendon geoms
    mjr_makeContext(g.vm, &g.con, mjFONTSCALE_150);

    // Default framing from model extent (metadata-free fallback).
    mjv_defaultFreeCamera(g.vm, &g.cam);

    glfwSetKeyCallback(window, cb_keyboard);
    glfwSetCursorPosCallback(window, cb_mouse_move);
    glfwSetMouseButtonCallback(window, cb_mouse_button);
    glfwSetScrollCallback(window, cb_scroll);

    // Interpolate slightly in the past so the render target stays within the two
    // most recent snapshots' window (one activation interval of delay).
    const int64_t interp_delay_ns = static_cast<int64_t>(cfg.activation_interval_s * 1e9);
    const double render_period_s = 1.0 / std::max(1.0, render_hz);

    std::vector<double> interp_qpos(g.manifest.nq, 0.0);
    RenderSnapshot sp, sc;
    const int64_t start_wall = wall_ns();
    double next_render = glfwGetTime();

    while (!glfwWindowShouldClose(window) && g_running.load()) {
        if (duration_s > 0 && (wall_ns() - start_wall) > duration_s * 1e9) break;

        // Skip drawing (but keep the event loop alive) when minimized.
        int fbw = 0, fbh = 0;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        const bool minimized = (fbw == 0 || fbh == 0);

        const bool do_refresh = !g.visual_paused || g.single_step_vis;
        g.single_step_vis = false;

        if (!minimized && do_refresh && g_buf.snapshot(sp, sc)) {
            g_buf.consumed.fetch_add(1, std::memory_order_relaxed);

            // Interpolate between the two most recent snapshots by wall time.
            const int64_t target = wall_ns() - interp_delay_ns;
            const InterpPlan plan = biomech::render::plan_interpolation(
                static_cast<double>(sp.produced_wall_ns), static_cast<double>(sc.produced_wall_ns),
                static_cast<double>(target));
            if (plan.active) {
                biomech::render::interpolate_qpos(g.layout, sp.qpos.data(), sc.qpos.data(),
                                                  plan.fraction, interp_qpos.data());
            } else {
                std::copy(sc.qpos.begin(), sc.qpos.end(), interp_qpos.begin()); // newest
            }

            // Load the DISPLAY pose into the viz-only data and compute derived
            // quantities. mj_forward (never mj_step) => no physics is advanced.
            std::memcpy(g.vd->qpos, interp_qpos.data(), g.manifest.nq * sizeof(double));
            std::memcpy(g.vd->qvel, sc.qvel.data(), g.manifest.nv * sizeof(double));
            for (uint32_t a = 0; a < g.manifest.nu; ++a) g.vd->ctrl[a] = sc.ctrl[a];
            if (g.manifest.na) std::memcpy(g.vd->act, sc.act.data(), g.manifest.na * sizeof(double));
            mj_forward(g.vm, g.vd);

            mjrRect viewport = {0, 0, fbw, fbh};
            mjv_updateScene(g.vm, g.vd, &g.opt, &g.pert, &g.cam, mjCAT_ALL, &g.scn);
            recolor_muscles(sc, g.muscle_color_mode);
            mjr_render(viewport, &g.scn, &g.con);

            // Overlays.
            const double snapshot_age_ms = (wall_ns() - sc.produced_wall_ns) / 1e6;
            const double sim_to_render_ms = snapshot_age_ms; // newest snapshot to now
            if (g.overlay_mask & 0x1) {
                std::string t = fmt_timing(sc, plan, render_hz, snapshot_age_ms, sim_to_render_ms);
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, t.c_str(), nullptr, &g.con);
            }
            if (g.overlay_mask & 0x2) {
                std::string t = fmt_model(sc);
                mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport, t.c_str(), nullptr, &g.con);
            }
            if (g.overlay_mask & 0x4) {
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport, "biomech_viewer", kHelp,
                            &g.con);
            }
            glfwSwapBuffers(window);
        }

        glfwPollEvents();

        // Cap the render rate when vsync is off (vsync otherwise paces swaps).
        if (!vsync) {
            next_render += render_period_s;
            const double now = glfwGetTime();
            if (now < next_render)
                std::this_thread::sleep_for(std::chrono::duration<double>(next_render - now));
            else
                next_render = now;
        }
    }

    // ---------------------------------------------------- orderly shutdown
    g_running.store(false);
    act.join();
    pump.join();
    mjv_freeScene(&g.scn);
    mjr_freeContext(&g.con);
    mj_deleteData(g.vd);
    mj_deleteModel(g.vm);
    glfwDestroyWindow(window);
    glfwTerminate();
    bio_destroy(h);
    return 0;
}
