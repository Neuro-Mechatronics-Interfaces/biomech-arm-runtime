/* ============================================================================
 * biomech_api.h  --  Stable C ABI for the biomechanical arm runtime.
 *
 * This header is THE stable product. Everything else in the repository
 * (MyoSuite, model conversion, renderers, Python/Rust bindings, EMG decoding)
 * is a replaceable layer around this ABI.
 *
 * Design rules:
 *   - Plain C ABI. Usable from C, C++, Rust, Python (ctypes/cffi).
 *   - No MuJoCo types are exposed. Downstream code is never tied to a
 *     particular mjModel/mjData struct layout.
 *   - The physics runtime knows nothing about electrodes, features, decoders,
 *     or calibration. Its input is model actuator EXCITATION, not raw EMG.
 *   - Per-frame communication uses dense arrays, not strings. Names are
 *     resolved to indices exactly once, at initialization, and reported
 *     through the JSON manifest (bio_get_manifest).
 *
 * ABI stability: additive changes only within a major version. The layout of
 * every struct below is frozen for a given BIOMECH_ABI_VERSION_MAJOR. New
 * fields are appended and gated behind a larger BIOMECH_ABI_VERSION_MINOR and
 * a struct-size field where present.
 * ============================================================================ */
#ifndef BIOMECH_API_H
#define BIOMECH_API_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#if defined(BIOMECH_BUILD_DLL)
#define BIOMECH_API __declspec(dllexport)
#elif defined(BIOMECH_USE_DLL)
#define BIOMECH_API __declspec(dllimport)
#else
#define BIOMECH_API
#endif
#else
#define BIOMECH_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Versioning
 * -------------------------------------------------------------------------- */
#define BIOMECH_ABI_VERSION_MAJOR 0
#define BIOMECH_ABI_VERSION_MINOR 10
#define BIOMECH_ABI_VERSION_PATCH 0

/* Returns the ABI version the loaded library was built with, packed as
 * (major << 16) | (minor << 8) | patch. Callers compare the major against
 * BIOMECH_ABI_VERSION_MAJOR before using any other entry point. */
BIOMECH_API uint32_t bio_abi_version(void);

/* Human-readable build string, e.g. "biomech 0.1.0 (mujoco 3.2.6, clang-cl)".
 * Never NULL; owned by the library; valid for the process lifetime. */
BIOMECH_API const char* bio_build_string(void);

/* --------------------------------------------------------------------------
 * Status codes. All int-returning functions return BIO_OK (0) on success and a
 * negative BioStatus otherwise. bio_status_string() maps a code to text.
 * -------------------------------------------------------------------------- */
typedef enum BioStatus {
    BIO_OK = 0,
    BIO_ERR_INVALID_ARGUMENT = -1,   /* NULL pointer, bad size, out of range   */
    BIO_ERR_ABI_MISMATCH = -2,       /* config->abi_version_major mismatch     */
    BIO_ERR_MODEL_LOAD = -3,         /* MJCF/MJB failed to load or compile     */
    BIO_ERR_MANIFEST_TRUNCATED = -4, /* provided buffer too small; *size set   */
    BIO_ERR_CHANNEL_MISMATCH = -5,   /* activation channel_count != model      */
    BIO_ERR_STALE_FRAME = -6,        /* sequence not increasing / too old      */
    BIO_ERR_NO_STATE = -7,           /* poll before any snapshot produced      */
    BIO_ERR_SERIALIZE = -8,          /* save/restore buffer or version problem */
    BIO_ERR_NUMERICAL = -9,          /* mjWarning / NaN / diverged state       */
    BIO_ERR_NOT_RUNNING = -10,       /* handle stopped or never started        */
    BIO_ERR_INTERNAL = -11,
    BIO_ERR_INFEASIBLE = -12 /* inverse solve: target unreachable (ABI 4)*/
} BioStatus;

/* Never NULL; static storage. */
BIOMECH_API const char* bio_status_string(int status);

/* --------------------------------------------------------------------------
 * Policies
 * -------------------------------------------------------------------------- */

/* What to do with excitation values outside [minimum, maximum]. */
typedef enum BioClampPolicy {
    BIO_CLAMP_TO_RANGE = 0, /* clamp each channel into its declared range  */
    BIO_REJECT_FRAME = 1    /* drop the whole frame; increment dropped ctr */
} BioClampPolicy;

/* What to do when no fresh activation frame has arrived. The default safe
 * behavior HOLDS the last activation for a short grace period, then DECAYS
 * toward zero. */
typedef enum BioMissingInputPolicy {
    BIO_MISSING_HOLD_THEN_DECAY = 0, /* default: hold grace_ms, then exp decay  */
    BIO_MISSING_HOLD = 1,            /* hold last activation indefinitely        */
    BIO_MISSING_DECAY = 2,           /* decay toward zero immediately            */
    BIO_MISSING_ZERO = 3             /* snap to zero immediately                 */
} BioMissingInputPolicy;

/* How the muscle-spindle (group-Ia) afferent block is driven (ABI minor 3). The
 * afferent firing estimate is physiologically meaningless without a fusimotor
 * (gamma / efferent) state, so it is GATED on a mode: BIO_FUSIMOTOR_OFF leaves
 * every afferent_ia entry as NaN and the block flagged unavailable. See
 * docs/extrinsic_forces_and_afferents.md and src/afferent/spindle.hpp. */
typedef enum BioFusimotorMode {
    BIO_FUSIMOTOR_OFF = 0,         /* afferent block disabled (afferent_ia = NaN)   */
    BIO_FUSIMOTOR_STATIC_BIAS = 1, /* fixed static fusimotor bias only              */
    BIO_FUSIMOTOR_FROM_ALPHA = 2,  /* dynamic term derived from ctrl/excitation     */
    BIO_FUSIMOTOR_EXPLICIT = 3     /* caller supplies per-spindle gamma each frame  */
} BioFusimotorMode;

/* --------------------------------------------------------------------------
 * Configuration passed to bio_create.
 * -------------------------------------------------------------------------- */
typedef struct BioConfig {
    /* Set to sizeof(BioConfig) by the caller so the library can detect the
     * caller's struct version. */
    uint32_t struct_size;
    /* Must equal BIOMECH_ABI_VERSION_MAJOR or bio_create returns
     * BIO_ERR_ABI_MISMATCH. */
    uint32_t abi_version_major;

    /* Exactly one of model_xml_path / model_mjb_path must be non-NULL. Paths
     * are UTF-8. An .mjb is a compiled model tied to the pinned MuJoCo version;
     * an .xml is a self-contained packaged MJCF (see tools/model_packager). */
    const char* model_xml_path;
    const char* model_mjb_path;

    /* Physics timestep in seconds. 0 => use the model's own <option timestep>.
     * Typical target is 0.001-0.002 s. */
    double physics_timestep_s;

    /* Simulated (and wall) time advanced per published state snapshot / consumed
     * activation batch, in seconds. This is the activation+state cadence; the
     * nominal value is 0.010 (100 Hz). The number of physics substeps is DERIVED
     * from this and the model timestep (substeps ~= interval / timestep), so a
     * 2 ms model runs 5 substeps and a 5 ms model runs 2 -- both advancing ~10 ms
     * of simulated time per frame. Non-integer ratios are handled with a drift-
     * free accumulator. 0 => default of 0.010 s (unless the legacy
     * substeps_per_frame is set; see below). The model timestep must not exceed
     * this interval or bio_create returns BIO_ERR_INVALID_ARGUMENT. */
    double activation_interval_s;

    /* LEGACY / override. Historically the fixed number of physics substeps per
     * frame. Prefer activation_interval_s. If activation_interval_s is 0 and this
     * is nonzero, the interval is taken as substeps_per_frame * timestep for
     * backward compatibility. If activation_interval_s is set, this field is
     * ignored for timing (the runtime reports the derived, rounded value in the
     * manifest). 0 => derive from activation_interval_s. */
    uint32_t substeps_per_frame;

    /* Input handling. */
    BioClampPolicy clamp_policy;
    BioMissingInputPolicy missing_input_policy;
    /* Grace period (ms) for BIO_MISSING_HOLD_THEN_DECAY before decay begins.
     * 0 => default of 30 ms. */
    double missing_grace_ms;
    /* Exponential decay time constant (ms) toward zero. 0 => default of 50 ms. */
    double missing_decay_tau_ms;
    /* A frame whose source_time_ns is older than this many ms relative to the
     * newest accepted frame is discarded as stale. 0 => default of 200 ms. */
    double stale_threshold_ms;

    /* If nonzero, the runtime starts its simulation thread immediately on
     * create. If zero, it starts paused and steps only after bio_reset with
     * start=1 (useful for deterministic replay setup). */
    uint32_t start_running;

    /* If nonzero, qacc is included in every state snapshot (costs a copy). */
    uint32_t emit_qacc;

    /* How the muscle-spindle afferent block is driven (BioFusimotorMode, ABI
     * minor 3). 0 (BIO_FUSIMOTOR_OFF) leaves the afferent output disabled, so a
     * zero-initialized legacy caller keeps the pre-0.3 behavior (no afferent_ia).
     * Consumed one reserved slot; the struct size is unchanged. */
    uint32_t fusimotor_mode;

    /* Reserved for future additive fields; must be zeroed by the caller.
     * (Reduced from 8 to 6 when activation_interval_s consumed two slots, then to
     * 5 when fusimotor_mode consumed one; the struct size is unchanged so a
     * zero-initialized caller stays compatible.) */
    uint32_t reserved[5];
} BioConfig;

/* --------------------------------------------------------------------------
 * Activation input.
 *
 * The runtime treats `excitation` as MuJoCo actuator control (mjData.ctrl) for
 * the model's muscle actuators. In direct-muscle mode there is one channel per
 * muscle actuator; in mapped mode an upstream synergy mapper has already
 * expanded a low-dimensional command into per-muscle excitation before it
 * reaches here. The runtime does not distinguish the two.
 *
 * Semantics enforced by bio_submit_activation:
 *   - `sequence` must strictly increase; equal/lower sequences are dropped.
 *   - Out-of-order or stale (by source_time_ns) frames are dropped.
 *   - Values are clamped or the frame is rejected per BioClampPolicy.
 *   - The time the frame is actually applied to mjData.ctrl is recorded and
 *     surfaced in the next StateFrame (applied_wall_ns / input_age_ns).
 * -------------------------------------------------------------------------- */
typedef struct BioActivationFrame {
    uint64_t sequence;      /* strictly increasing per stream          */
    int64_t source_time_ns; /* upstream capture time, CLOCK epoch       */
    uint32_t channel_count; /* must equal manifest activation count     */
    uint32_t _pad;
    const float* excitation;      /* channel_count values, normally [0,1]     */
    const uint8_t* validity_mask; /* optional; channel_count bytes, 0 = hold  */
} BioActivationFrame;

/* --------------------------------------------------------------------------
 * State output.
 *
 * bio_poll_state fills a caller-provided BioStateFrame. The array pointers it
 * sets BORROW runtime-internal storage that stays valid only until the NEXT
 * bio_poll_state call on the same handle. Copy anything you need to keep.
 *
 * All arrays are dense; index-to-joint / index-to-muscle mappings, units,
 * reference frames, and coordinate conventions are published once via
 * bio_get_manifest and documented in docs/state_fields.md.
 * -------------------------------------------------------------------------- */
typedef struct BioStateFrame {
    uint32_t struct_size; /* set by caller to sizeof(BioStateFrame)  */
    uint32_t flags;       /* BioStateFlags bitfield                    */

    /* Provenance / timing (all nanoseconds unless noted). */
    uint64_t applied_sequence;    /* input sequence most recently applied     */
    int64_t input_source_time_ns; /* source_time_ns of that input             */
    int64_t applied_wall_ns;      /* when it was written to ctrl              */
    int64_t sim_time_ns;          /* physics clock (integer ns of sim time)   */
    double sim_time_s;            /* physics clock in seconds (mjData.time)   */
    int64_t produced_wall_ns;     /* when this snapshot was produced          */
    int64_t input_age_ns;         /* produced_wall_ns - input_source_time_ns  */

    /* Counters (monotonic since last reset). */
    uint64_t frame_index;          /* snapshot counter                         */
    uint64_t dropped_input_count;  /* stale/out-of-order/rejected frames       */
    uint64_t output_overrun_count; /* snapshots the consumer failed to poll    */
    uint64_t deadline_miss_count;  /* physics steps that missed their deadline */
    uint64_t numerical_warning_count;

    /* Core kinematic/dynamic state. Pointers borrow internal storage. */
    const double* qpos;
    uint32_t qpos_count; /* generalized pos   */
    const double* qvel;
    uint32_t qvel_count; /* generalized vel   */
    const double* qacc;
    uint32_t qacc_count; /* 0 unless emit_qacc*/

    const float* ctrl;
    uint32_t ctrl_count; /* last excitation    */
    const double* act;
    uint32_t act_count; /* muscle activation  */
    const double* actuator_force;
    uint32_t actuator_force_count;
    const double* qfrc_actuator;
    uint32_t qfrc_actuator_count; /* joint torque*/
    const double* ten_length;
    uint32_t ten_length_count;
    const double* ten_velocity;
    uint32_t ten_velocity_count;

    /* Selected Cartesian poses: 7 doubles per site (px,py,pz, qw,qx,qy,qz),
     * world frame. Which sites are included is fixed at create time and listed
     * in the manifest (palm, wrist, fingertips). */
    const double* site_pose;
    uint32_t site_pose_count; /* = 7 * nsite  */
    /* Selected Cartesian velocities: 6 doubles per site (vx,vy,vz, wx,wy,wz). */
    const double* site_vel;
    uint32_t site_vel_count; /* = 6 * nsite  */

    /* Contact-force summaries at configured sites (fingertips, palm):
     * 3 doubles per site (fx,fy,fz) resolved in world frame. */
    const double* contact_force;
    uint32_t contact_force_count; /* = 3 * nsite*/

    /* Raw configured MuJoCo sensor outputs (mjData.sensordata), passthrough. */
    const double* sensordata;
    uint32_t sensordata_count;

    /* ---- ABI minor 3 (appended; size-gated on struct_size) -----------------
     * Estimated group-Ia (muscle-spindle) afferent firing rate, one value per
     * spindle muscle, in impulses/s. The spindle-muscle set, per-muscle params,
     * and the active fusimotor mode are published once in the manifest
     * ("afferent" section). An entry is NaN where the fusimotor mode is
     * BIO_FUSIMOTOR_OFF (afferent block disabled). These pointers are written
     * only when the caller's struct_size is large enough to hold them; a caller
     * compiled against ABI minor <= 2 (smaller struct) never sees them. */
    const double* afferent_ia;
    uint32_t afferent_ia_count;

    /* ---- ABI minor 6 (appended; size-gated on struct_size) -----------------
     * Per-MuJoCo-body world pose: 7 doubles per body (px,py,pz, qw,qx,qy,qz),
     * WORLD frame -- the SAME convention and world frame already used by
     * site_pose, so a consumer can reuse its existing world->screen projection.
     * Populated from mjData.xpos and mjData.xquat (xquat is already wxyz). Body 0
     * is the world body (identity pose at the origin). The body list (index/name)
     * is published in the manifest "bodies" section; this array is index-aligned
     * to it. Compose with bio_get_mesh_geometry's per-geom local transform to pose
     * packaged per-bone meshes to the live pose. Written only when the caller's
     * struct_size is large enough to hold it; a caller compiled against ABI minor
     * <= 5 (smaller struct) never sees it. */
    const double* body_pose;
    uint32_t body_pose_count; /* = 7 * nbody */
} BioStateFrame;

typedef enum BioStateFlags {
    BIO_STATE_VALID = 1u << 0,          /* snapshot is well-formed              */
    BIO_STATE_MISSING_INPUT = 1u << 1,  /* holding/decaying (no fresh input)    */
    BIO_STATE_DECAYING = 1u << 2,       /* actively decaying toward zero        */
    BIO_STATE_NUMERICAL_WARN = 1u << 3, /* an mjWarning fired this interval     */
    BIO_STATE_DIVERGED = 1u << 4        /* NaN/Inf detected; sim halted         */
} BioStateFlags;

/* --------------------------------------------------------------------------
 * Reset / serialization
 * -------------------------------------------------------------------------- */
typedef struct BioResetOptions {
    uint32_t struct_size;
    /* If nonzero, reset to the model keyframe of this index; else to qpos0. */
    uint32_t use_keyframe;
    uint32_t keyframe_index;
    /* Start (1) or leave paused (0) after reset. */
    uint32_t start;
    /* Zero all counters (dropped/overrun/deadline/warnings). */
    uint32_t clear_counters;
    uint32_t reserved[3];
} BioResetOptions;

/* Opaque, versioned serialized state. Obtain the required size by calling
 * bio_save_state with data=NULL; the library sets *size. Then allocate and call
 * again. The blob embeds the model hash and MuJoCo version; bio_restore_state
 * refuses a blob whose hash/version does not match the running model. */
typedef struct BioSerializedState {
    uint32_t struct_size;
    uint32_t format_version;
    uint8_t* data; /* caller-owned buffer, or NULL to query size */
    size_t size;   /* in: capacity; out: bytes needed/written    */
} BioSerializedState;

/* --------------------------------------------------------------------------
 * Opaque handle + lifecycle
 * -------------------------------------------------------------------------- */
typedef struct BioHandle BioHandle;

/* Create a runtime: load the model, resolve activation channel names to
 * actuator indices, allocate mjData, and (if start_running) launch the
 * simulation thread. Returns NULL on failure; pass a non-NULL out_status to
 * learn why. */
BIOMECH_API BioHandle* bio_create(const BioConfig* config, int* out_status);

/* Serialize the immutable model/channel/state-field manifest as UTF-8 JSON into
 * `buffer`. On entry *size is the buffer capacity; on return it is the number of
 * bytes written (or, if BIO_ERR_MANIFEST_TRUNCATED, the size required including
 * the NUL). Pass buffer=NULL to query the size. */
BIOMECH_API int bio_get_manifest(BioHandle* h, char* buffer, size_t* size);

/* Enqueue an activation frame (non-blocking, lock-free). The frame's arrays are
 * copied; the caller may reuse its buffers immediately. Returns BIO_OK if
 * enqueued, BIO_ERR_STALE_FRAME if dropped by sequence/staleness policy, or
 * BIO_ERR_CHANNEL_MISMATCH. */
BIOMECH_API int bio_submit_activation(BioHandle* h, const BioActivationFrame* frame);

/* Copy the latest published state snapshot into *frame (borrowing internal
 * storage until the next poll on this handle). Returns BIO_ERR_NO_STATE if no
 * snapshot exists yet. Non-blocking. */
BIOMECH_API int bio_poll_state(BioHandle* h, BioStateFrame* frame);

/* Reset simulation state (thread-safe; the sim thread applies it at a step
 * boundary). Pass NULL for default options (reset to qpos0, keep running
 * state, clear counters). */
BIOMECH_API int bio_reset(BioHandle* h, const BioResetOptions* options);

/* Save / restore full physics state for deterministic replay and checkpoints. */
BIOMECH_API int bio_save_state(BioHandle* h, BioSerializedState* state);
BIOMECH_API int bio_restore_state(BioHandle* h, const BioSerializedState* state);

/* Deterministic, wall-clock-INDEPENDENT stepping for lockstep replay and
 * regression tests (ABI minor 2). Synchronously advances the simulation by
 * `frames` activation frames using an internal monotonic clock derived from
 * simulated time (not the OS scheduler), publishing one state snapshot per frame
 * through the same production stepping path (Simulator::run_frame) that the live
 * thread uses -- so the clamp / missing-input / substep policy is identical.
 *
 * Only valid when the runtime is PAUSED (created with start_running=0, or reset
 * with start=0); otherwise returns BIO_ERR_NOT_RUNNING so the live sim thread is
 * never a second writer of mjData. Submit each frame's activation with
 * bio_submit_activation before the corresponding bio_step_frame call. Returns
 * BIO_OK, or BIO_ERR_NUMERICAL if the state diverged during stepping (the
 * snapshot still carries BIO_STATE_DIVERGED). frames==0 is a no-op returning
 * BIO_OK. This does not exist to replace the threaded loop; it is the lockstep
 * entry point the wall-clock loop cannot provide. */
BIOMECH_API int bio_step_frame(BioHandle* h, uint32_t frames);

/* --------------------------------------------------------------------------
 * Extrinsic forces, resting surfaces, gravity (ABI minor 3).
 *
 * These are low-rate CONTROL-PLANE operations, not per-frame real-time input:
 * they are staged under the same mutex discipline as bio_reset (applied at the
 * next step boundary), NOT routed through the lock-free activation ring. Each
 * call stages a change that the simulation thread copies into mjData before the
 * next mj_step; the change persists until overwritten.
 *
 * Scene primitives (mocap bodies) and their indices, plus the addressable body
 * list, are published in the manifest ("scene" and "bodies" sections). Because
 * mjModel is immutable after compile, the primitive pool is fixed at package
 * time; you position/enable primitives, you do not create them at runtime.
 *
 * NOTE: bio_save_state / bio_restore_state use mjSTATE_INTEGRATION, which does
 * NOT include mocap_pos/quat or xfrc_applied unless format_version >= 2 blobs
 * are used; a held load / placed surface must otherwise be re-applied by the
 * caller after a restore. See docs/extrinsic_forces_and_afferents.md. */

/* Place a kinematically-anchored scene primitive (mocap body) in the world
 * frame. `mocap_index` is the 0-based index from the manifest "scene.mocap"
 * list (== mjData mocap slot), NOT a body id. `quat_wxyz` is (w,x,y,z) and need
 * not be normalized (the runtime normalizes it). Applied at the next step
 * boundary; persists until changed. Returns BIO_ERR_INVALID_ARGUMENT for a bad
 * handle/pointer or an out-of-range index. */
BIOMECH_API int bio_set_mocap_pose(BioHandle* h, uint32_t mocap_index, const double pos[3],
                                   const double quat_wxyz[4]);

/* Apply a persistent external wrench (force + torque) to a body in the world
 * frame (writes mjData.xfrc_applied). All-zero clears it. This is the general
 * extrinsic-load hook: a resting-surface reaction, a custom gravity vector on
 * the hand, or a load on a digit. `body_index` is a MuJoCo body id from the
 * manifest "bodies" list (0 = world; rejected). MuJoCo does not auto-clear
 * xfrc_applied, so a held load persists correctly across frames until changed.
 * Returns BIO_ERR_INVALID_ARGUMENT for a bad handle/pointer or index. */
BIOMECH_API int bio_set_body_wrench(BioHandle* h, uint32_t body_index, const double force[3],
                                    const double torque[3]);

/* Override the global gravity vector (m/s^2), writing mjModel.opt.gravity. Safe
 * to mutate between steps under the sim mutex. Returns BIO_ERR_INVALID_ARGUMENT
 * for a bad handle/pointer. */
BIOMECH_API int bio_set_gravity(BioHandle* h, const double gravity[3]);

/* --------------------------------------------------------------------------
 * Fusimotor (efferent) input for the afferent block (ABI minor 3).
 *
 * Enqueue per-spindle static gamma drive, one value per spindle muscle (the set
 * and order are published in the manifest "afferent" section), each normally in
 * [0,1]. Mirrors bio_submit_activation exactly: non-blocking, lock-free
 * (a second SPSC ring), freshest-wins, the arrays are copied so the caller may
 * reuse them immediately. Required for BIO_FUSIMOTOR_EXPLICIT; ignored (but
 * accepted) in the other modes. `count` must equal the manifest spindle-muscle
 * count or BIO_ERR_CHANNEL_MISMATCH is returned. If the model has no spindle
 * muscles this returns BIO_ERR_CHANNEL_MISMATCH for any nonzero count. */
BIOMECH_API int bio_submit_fusimotor(BioHandle* h, const float* gamma, uint32_t count);

/* --------------------------------------------------------------------------
 * Inverse activation: kinematic target -> muscle activation (ABI minor 4).
 *
 * The forward path (submit_activation -> physics -> poll_state) answers "given
 * these activations, what motion results?" These entry points answer the inverse:
 * "given this desired posture/trajectory, what activations produce it under this
 * model?" -- inverse dynamics for the required generalized force, then a static-
 * optimization solve of the muscle redundancy into per-actuator activations.
 *
 * DISCIPLINE (identical to bio_set_gravity et al.): these are low-rate CONTROL-
 * PLANE operations, NOT per-frame real-time input. Each briefly takes the sim
 * mutex and runs on a dedicated SCRATCH mjData -- the live integration state
 * (qpos/qvel/act/time) and the lock-free activation/state triple buffer are never
 * touched, so calling these does not perturb a running forward simulation. Do NOT
 * call them from the poll/submit hot path.
 *
 * OUTPUT SHAPE: out_activation has length nu (== manifest channelCount), in
 * manifest actuator order -- identical shape/order to what bio_submit_activation
 * consumes, so the result can be used as a supervised target directly. Every
 * entry is clamped to [0,1].
 *
 * OBJECTIVE: minimize sum_i a_i^2 (activation-squared, the OpenSim/CMC static-
 * optimization objective) subject to the moment-balance equality and 0<=a_i<=1.
 * Gravity, passive muscle force, Coriolis/centrifugal, and moment arms are all
 * accounted for by mj_inverse + the muscle force-length-velocity gain, so a
 * gravity-loaded hold returns nonzero antigravity activation even at a "0" level.
 *
 * FEASIBILITY: if the target cannot be reproduced within tolerance (the muscles
 * saturate before balancing the required force), the call returns
 * BIO_ERR_INFEASIBLE and STILL writes the best-effort clamped activation, so the
 * caller can inspect it rather than being handed a silent saturation. BIO_OK means
 * the residual is within tolerance. See docs/inverse_activation.md. */

/* Low-level inverse solve. Places the model at (qpos, qvel, qacc) on a scratch
 * mjData, runs inverse dynamics for the required generalized force, and resolves
 * the muscle redundancy to per-actuator activations. qvel and/or qacc may be NULL
 * for a quasi-static (hold) solve (treated as 0 -> a posture the model holds at
 * rest). nq must equal the model nq, nv must equal the model nv, and nu must equal
 * channelCount, or BIO_ERR_INVALID_ARGUMENT is returned. Returns BIO_OK,
 * BIO_ERR_INFEASIBLE (result still written), or BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_inverse_activation(BioHandle* h, const double* qpos, uint32_t nq,
                                       const double* qvel /*or NULL*/,
                                       const double* qacc /*or NULL*/, uint32_t nv,
                                       double* out_activation, uint32_t nu);

/* Convenience joint-target hold. Starts from the rest pose (keyframe 0 if the
 * model has keyframes, else qpos0), sets the listed joints to the given values,
 * zeroes velocity/accel (a static hold), and solves. `joint_index[k]` is a MuJoCo
 * joint id from the manifest "joints" list; each addressed joint must be a single-
 * DOF hinge or slide (one qpos), else BIO_ERR_INVALID_ARGUMENT. If `normalized` is
 * nonzero, each `value[k]` is in [0,1] and mapped across that joint's range
 * (range[0] + value*(range[1]-range[0])); a joint without a finite range in the
 * model is rejected in normalized mode. If `normalized` is 0, `value[k]` is the
 * absolute joint coordinate (radians for hinge, metres for slide). out_activation
 * has length nu. Returns BIO_OK, BIO_ERR_INFEASIBLE (result still written), or
 * BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_inverse_activation_for_joints(BioHandle* h, const uint32_t* joint_index,
                                                  const double* value, uint32_t count,
                                                  int normalized, double* out_activation,
                                                  uint32_t nu);

/* --------------------------------------------------------------------------
 * Torque-target activation solve (ABI minor 5).
 *
 * The two entry points above answer "what activations reproduce this posture /
 * trajectory?" -- they run mj_inverse over a kinematic target, then resolve the
 * muscle redundancy. For calibration against sEMG the relevant target is a
 * GENERALIZED FORCE (joint torque), not a posture: sEMG amplitude tracks torque,
 * a flexion torque REQUIRES flexors, and the minimum-effort solution carries no
 * antagonist co-contraction. These entry points expose the static-optimization
 * SECOND STAGE directly, with a caller-supplied right-hand side and no kinematic
 * mj_inverse of a trajectory.
 *
 * Same discipline as the inverse solves: low-rate CONTROL-PLANE ops that briefly
 * take the sim mutex and run on a dedicated SCRATCH mjData; the live integration
 * state and lock-free rings are untouched. Do NOT call from the poll/submit hot
 * path. out_activation has length nu (== manifest channelCount), manifest actuator
 * order, every entry clamped to [0,1]. Same feasibility contract as the inverse:
 * BIO_ERR_INFEASIBLE still writes the best-effort clamped activation. */

/* Static optimization with a caller-supplied generalized-force right-hand side.
 * Places the model at the fixed posture `qpos` with qvel = qacc = 0 (isometric:
 * the muscle force-length is evaluated at that posture, force-velocity at zero
 * velocity), evaluates the muscle transmission there, and returns the minimum-
 * effort activations whose active muscle force produces the generalized force
 * `qfrc` (length nv). This is bio_inverse_activation's second stage without the
 * mj_inverse trajectory step: `qfrc` is used verbatim as the target -- gravity and
 * passive forces are NOT added in (pass the zero-at-rest VOLUNTARY torque to get a
 * zero-at-rest activation map; add bio_bias_force yourself if you want a held
 * limb). nq must equal model nq, nv model nv, nu channelCount, else
 * BIO_ERR_INVALID_ARGUMENT.
 *
 * `activation_weights` (length nu, or NULL) sets a per-actuator cost weight in the
 * redundancy-resolution objective (min sum w_i a_i^2). NULL means all-ones (the
 * plain min-effort solution). A large weight steers force off that actuator onto
 * cheaper ones without excluding it outright -- e.g. weighting the intrinsic hand
 * muscles high so a surface-EMG target (which cannot observe them) resolves onto
 * the observable extrinsic muscles. Weights affect only which muscles share the
 * load, never the target force itself.
 *
 * `constrained_dofs` (length nv, or NULL) selects which generalized coordinates the
 * `qfrc` target is enforced on: a nonzero entry constrains that DOF to qfrc[dof];
 * a zero entry leaves that DOF FREE (its qfrc row imposes nothing, and muscle side-
 * effects there are neither required nor penalized). NULL constrains every DOF (the
 * full target). Freeing the non-target DOFs isolates a joint's own actuation from
 * the proximal stabilization it would otherwise force -- e.g. a per-digit target
 * that constrains only that digit's joints, so a multi-joint muscle's wrist moment
 * is not cancelled by spurious wrist co-contraction.
 *
 * Returns BIO_OK, BIO_ERR_INFEASIBLE (result still written), or
 * BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_solve_activation_for_generalized_force(
    BioHandle* h, const double* qpos, uint32_t nq, const double* qfrc, uint32_t nv,
    double* out_activation, uint32_t nu, const double* activation_weights /*or NULL*/,
    const uint8_t* constrained_dofs /*or NULL: all constrained*/);

/* Convenience: the gravity + passive (bias) generalized force that holds the model
 * statically at `qpos` (mj_inverse with qvel = qacc = 0, i.e. mjData.qfrc_inverse).
 * Lets a caller add task torque on top of the postural hold if desired
 * (qfrc_target = bias + tau). Writes nv values into out_qfrc. nq must equal model
 * nq and nv model nv, else BIO_ERR_INVALID_ARGUMENT. Returns BIO_OK or
 * BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_bias_force(BioHandle* h, const double* qpos, uint32_t nq, double* out_qfrc,
                               uint32_t nv);

/* --------------------------------------------------------------------------
 * Render mesh geometry export (ABI minor 6).
 *
 * The mesh<->body binding and each mesh's local (mesh->body) frame live in the
 * compiled mjModel, NOT reliably in the packaged model.xml, so they are exported
 * from the runtime rather than re-parsed downstream. This is a LOAD-TIME ONE-SHOT
 * (not a hot path): call once after bio_create, cache the result, and combine it
 * per frame with body_pose to pose per-bone meshes:
 *
 *     world_vertex = body_pose[body_index] o {local_pos, local_quat} o vertex
 *
 * One BioMeshGeom is produced per RENDER geom of type mesh (mjModel.geom_type[i]
 * == mjGEOM_MESH). All pointers BORROW immutable mjModel storage owned by the
 * handle and stay valid until bio_destroy; copy anything you need past that.
 *
 * Vertices are mesh-local xyz triples. Triangle indices are 0-based WITHIN this
 * geom's own `vertices` block (mesh-local, exactly as MuJoCo stores mesh_face),
 * so index k addresses vertices[3*k .. 3*k+2] directly -- no global offset. */
typedef struct BioMeshGeom {
    uint32_t body_index;     /* owning MuJoCo body id (mjModel.geom_bodyid)  */
    uint32_t geom_index;     /* the source geom id (mjModel geom order)      */
    double local_pos[3];     /* geom frame position rel. to its body         */
    double local_quat[4];    /* geom frame orientation (w,x,y,z) rel. to body*/
    const float* vertices;   /* 3 * vertex_count floats, mesh-local xyz      */
    uint32_t vertex_count;   /* vertices (each 3 floats)                     */
    const int32_t* indices;  /* 3 * triangle_count ints, local vertex ids    */
    uint32_t triangle_count; /* triangles (each 3 ints)                     */
} BioMeshGeom;

/* Out-parameter for bio_get_mesh_geometry. Set struct_size to sizeof before the
 * call. `geoms` borrows internal storage valid until bio_destroy. */
typedef struct BioMeshGeometry {
    uint32_t struct_size;     /* set by caller to sizeof(BioMeshGeometry)  */
    uint32_t geom_count;      /* number of render mesh geoms               */
    const BioMeshGeom* geoms; /* geom_count entries; borrows handle storage*/
} BioMeshGeometry;

/* Fill *out with the render mesh geometry (see BioMeshGeometry). Resolved once and
 * cached inside the handle; safe to call repeatedly. Returns BIO_OK, or
 * BIO_ERR_INVALID_ARGUMENT for a bad handle/pointer or a struct_size too small to
 * hold BioMeshGeometry. A model with no render mesh geoms yields geom_count 0 and
 * a NULL geoms pointer, still returning BIO_OK. */
BIOMECH_API int bio_get_mesh_geometry(BioHandle* h, BioMeshGeometry* out);

/* --------------------------------------------------------------------------
 * Muscle activation visualization geometry (ABI minor 9).
 *
 * This is a load-time, additive description keyed by activation channel index.
 * It is derived only from MuJoCo muscle transmissions and spatial-tendon sites
 * or wrapping geoms. Every point is local to its owning body; combine it with
 * the matching body_pose entry each frame. Channels without at least two stable
 * Cartesian path points are omitted and listed in the manifest's
 * muscle_viz_geometry.omitted_channel_indices array.
 *
 * The path is a visualization anchor contract, not a dynamic tendon solver.
 * In particular, a rendered onset pulse must not be interpreted as measured
 * propagation velocity.
 */
typedef enum BioMuscleVizPointKind {
    BIO_MUSCLE_VIZ_PROXIMAL = 0,
    BIO_MUSCLE_VIZ_DISTAL = 1,
    BIO_MUSCLE_VIZ_PATH = 2,
    BIO_MUSCLE_VIZ_WRAP = 3,
} BioMuscleVizPointKind;

typedef struct BioMuscleVizPoint {
    uint32_t body_index;    /* index into BioStateFrame.body_pose              */
    uint32_t kind;          /* BioMuscleVizPointKind                           */
    uint32_t source_type;   /* 0 site, 1 wrapping geom                        */
    uint32_t source_index;  /* MuJoCo site or geom id                         */
    double local_pos[3];    /* owning-body-local metres                        */
} BioMuscleVizPoint;

typedef struct BioMuscleVizGeom {
    uint32_t channel_index; /* activation_channels[index] / ctrl[index]        */
    int32_t tendon_index;   /* MuJoCo tendon id                                */
    uint32_t provenance_flags; /* bit 0 sites, bit 1 wrapping geoms             */
    uint32_t point_count;
    const BioMuscleVizPoint* points; /* borrowed until bio_destroy               */
} BioMuscleVizGeom;

typedef struct BioMuscleVizGeometry {
    uint32_t struct_size;       /* set to sizeof(BioMuscleVizGeometry)           */
    uint32_t geometry_count;
    const BioMuscleVizGeom* geometries; /* borrowed until bio_destroy             */
    const char* channel_fingerprint; /* 16 hex chars; borrowed until destroy      */
} BioMuscleVizGeometry;

/* Fill *out with the cached muscle visualization geometry. The result is stable
 * for the model lifetime and safe to call repeatedly. A model with no eligible
 * paths returns geometry_count == 0 and a non-NULL channel fingerprint. */
BIOMECH_API int bio_get_muscle_viz_geometry(BioHandle* h, BioMuscleVizGeometry* out);

/* --------------------------------------------------------------------------
 * External kinematic fit (ABI minor 7).
 *
 * A generic surface for registering the model to EXTERNAL kinematic evidence --
 * camera hand/arm landmarks, a motion-capture rig, or any other source that can
 * report where named model sites/bodies are in space. It is deliberately free of
 * any tracker-specific vocabulary: the runtime never learns what produced the
 * points, only which manifest site/body each one observes.
 *
 * Two-phase, control-plane discipline (like the inverse solves and reset):
 *   1. bio_fit_observations  -- a PURE, side-effect-free computation. It runs a
 *      bounded, deterministic damped Gauss-Newton solve on a SCRATCH mjData
 *      (never the live integration state) starting from the current live qpos,
 *      and returns an OWNED candidate (proposed generalized position) plus
 *      diagnostics. It does NOT change what the simulation is doing.
 *   2. bio_apply_fit_candidate -- STAGES an already-computed candidate. The
 *      simulation thread (sole owner/writer of authoritative mjData) consumes it
 *      at the next 10 ms / 100 Hz frame boundary (bio_step_frame while paused, or
 *      the real-time loop while running). The candidate is validated against the
 *      model generation and freshness first; nothing is applied on the caller /
 *      JNI thread.
 *
 * Neither call blocks the real-time loop beyond briefly taking the same
 * sim-mutex as bio_reset; no optimizer, allocation-heavy, logging, file, UI or
 * JNI-callback work ever runs on the simulation thread.
 *
 * IDENTIFIER RESOLUTION. Every observation names a target by its manifest id:
 * BIO_OBS_TARGET_SITE resolves target_id against the manifest "sites"[].index
 * list; BIO_OBS_TARGET_BODY against "bodies"[].index. Read bio_get_manifest once
 * at load, map your landmark names to those ids, and pass the ids here. Unknown,
 * out-of-range, non-finite or mixed-space input is rejected deterministically
 * (BIO_ERR_INVALID_ARGUMENT) before any solve, and the manifest advertises this
 * capability under its "kinematic_fit" section.
 *
 * MEMORY OWNERSHIP OF INPUTS. Every array reachable from a BioObservationBatch
 * (the observations and the optional camera metadata) is BORROWED for the
 * duration of the bio_fit_observations call ONLY. The runtime copies whatever it
 * needs before returning, so the caller may free or reuse those buffers the
 * instant the call returns. The returned candidate owns its own storage.
 * -------------------------------------------------------------------------- */

/* The coordinate space a whole observation batch is expressed in. All points in
 * one batch share a single space (mixing is rejected). */
typedef enum BioObservationSpace {
    /* 2D image points, in PIXELS. Origin at the top-left of the image, +u to the
     * right, +v DOWN (the usual image convention). Requires camera metadata: the
     * point is compared to the pinhole projection of the model site/body. Only
     * point[0] (u) and point[1] (v) are read; point[2] is ignored. */
    BIO_OBS_SPACE_IMAGE_2D = 0,
    /* 3D world points, in METRES, in the SAME right-handed world frame as
     * BioStateFrame.site_pose / body_pose (MuJoCo world frame). Compared directly
     * to the model site/body world position. Camera metadata is ignored. */
    BIO_OBS_SPACE_WORLD_3D = 1
} BioObservationSpace;

/* Which kind of model feature an observation names. */
typedef enum BioObservationTarget {
    BIO_OBS_TARGET_SITE = 0, /* target_id is a manifest "sites"[].index  */
    BIO_OBS_TARGET_BODY = 1  /* target_id is a manifest "bodies"[].index */
} BioObservationTarget;

/* What bio_apply_fit_candidate does when the candidate's proposed posture would
 * exceed a joint's model range. The fit ALWAYS solves within the joint limits, so
 * a candidate qpos is never itself out of range; this policy governs a candidate
 * whose fit SATURATED a limit (BioFitDiagnostics.clamped_joint_count > 0), i.e.
 * the observations implied a posture the model cannot reach. */
typedef enum BioFitJointLimitPolicy {
    BIO_FIT_LIMIT_CLAMP = 0, /* default: apply the limit-respecting candidate as-is */
    BIO_FIT_LIMIT_REJECT = 1 /* refuse to stage a candidate that hit any joint limit */
} BioFitJointLimitPolicy;

/* One external observation of a single model site/body. Fixed layout (no
 * struct_size): it is an array element, frozen for this ABI major like
 * BioMeshGeom. */
typedef struct BioObservation {
    uint32_t target_type; /* BioObservationTarget                                  */
    uint32_t target_id;   /* manifest site or body index (see target_type)         */
    /* Observed coordinates. IMAGE_2D: (u, v, unused) in pixels. WORLD_3D: (x, y, z)
     * in metres, world frame. Must be finite (per the active components). */
    float point[3];
    /* Detection confidence, normally [0,1]. A point with confidence <= 0 is COUNTED
     * (rejected_count) but contributes nothing to the solve. Larger confidence
     * weights a point more heavily in the least-squares objective. */
    float confidence;
} BioObservation;

/* Pinhole camera metadata for an IMAGE_2D batch (ignored for WORLD_3D). Defines
 * the transform from the model world frame to pixels. Set struct_size to sizeof.
 *
 * Intrinsics are the standard pinhole parameters in PIXELS. Extrinsics give the
 * WORLD -> CAMERA rigid transform: for a world point Xw, the camera-frame point is
 *   Xc = R(cam_from_world_quat) * Xw + cam_from_world_pos
 * with the camera looking down +Z_cam (OpenCV convention). A model point projects
 * to a pixel only when Xc.z > 0 (in front of the camera):
 *   u = fx * Xc.x / Xc.z + cx ,   v = fy * Xc.y / Xc.z + cy .
 * cam_from_world_quat is (w,x,y,z) and need not be normalized (it is normalized
 * internally). image_width/height are the pixel dimensions the (u,v) live in and
 * are informational (points outside them are still used). */
typedef struct BioCameraMetadata {
    uint32_t struct_size;  /* set by caller to sizeof(BioCameraMetadata) */
    uint32_t image_width;  /* pixels (informational)                     */
    uint32_t image_height; /* pixels (informational)                     */
    uint32_t _pad;
    double fx, fy, cx, cy;         /* pinhole intrinsics, pixels                 */
    double cam_from_world_quat[4]; /* world->camera rotation, (w,x,y,z)        */
    double cam_from_world_pos[3];  /* world->camera translation, metres        */
} BioCameraMetadata;

/* A batch of observations submitted to bio_fit_observations. Set struct_size to
 * sizeof. All arrays are BORROWED for the call only (see the section header). */
typedef struct BioObservationBatch {
    uint32_t struct_size; /* set by caller to sizeof(BioObservationBatch) */
    uint32_t space;       /* BioObservationSpace; one space per batch     */
    /* Upstream capture time in nanoseconds (the tracker's clock). Recorded in the
     * candidate diagnostics as the age basis for downstream staleness policy; the
     * runtime does not itself reject on capture_time. */
    int64_t capture_time_ns;
    uint32_t observation_count; /* number of BioObservation entries             */
    uint32_t _pad;
    const BioObservation* observations; /* observation_count entries (borrowed)    */
    /* Required and non-NULL for IMAGE_2D; ignored (may be NULL) for WORLD_3D. */
    const BioCameraMetadata* camera;
} BioObservationBatch;

/* Tuning for the bounded Gauss-Newton solve. Set struct_size to sizeof; pass NULL
 * to bio_fit_observations for all-defaults. Every field 0 selects its default, so
 * a zeroed struct is the default configuration. */
typedef struct BioFitOptions {
    uint32_t struct_size;    /* set by caller to sizeof(BioFitOptions)          */
    uint32_t max_iterations; /* bounded GN steps; 0 => default 16               */
    double damping;          /* Marquardt damping factor (relative); 0 => 1e-3  */
    double convergence_eps;  /* stop when max|dq| < eps (rad/m); 0 => 1e-6      */
    uint32_t reserved[2];    /* must be zeroed                                   */
} BioFitOptions;

/* Diagnostics filled by bio_fit_observations (and readable from the candidate).
 * Set struct_size to sizeof before the call. Residuals are in the batch's native
 * units (PIXELS for IMAGE_2D, METRES for WORLD_3D), confidence-weighted RMS across
 * all matched points and coordinates, so before/after are directly comparable and
 * (before - after) is the fit's improvement. */
typedef struct BioFitDiagnostics {
    uint32_t struct_size;         /* set by caller to sizeof(BioFitDiagnostics)   */
    uint32_t space;               /* echoes the batch space                       */
    uint32_t observation_count;   /* points supplied                              */
    uint32_t matched_count;       /* points resolved to a valid id, confidence>0  */
    uint32_t rejected_count;      /* points dropped (bad id / non-finite / conf<=0)*/
    uint32_t iterations;          /* GN iterations actually performed             */
    uint32_t clamped_joint_count; /* limited joints held at a range endpoint      */
    uint32_t converged;           /* 1 if max|dq| fell below eps before max_iter  */
    double residual_rms_before;   /* weighted RMS at the base (live) state        */
    double residual_rms_after;    /* weighted RMS at the candidate state          */
    double max_abs_dq;            /* largest per-DOF change base->candidate        */
    int64_t capture_time_ns;      /* batch capture time (downstream age basis)    */
    int64_t base_sim_time_ns;     /* sim_time_ns of the state the fit started from */
    uint64_t model_generation;    /* generation the candidate is bound to         */
} BioFitDiagnostics;

/* Opaque, owned fit candidate. Returned by bio_fit_observations; freed by
 * bio_fit_candidate_destroy. It carries the proposed generalized position and the
 * diagnostics, and is bound to the runtime instance and model generation it was
 * computed against. */
typedef struct BioFitCandidate BioFitCandidate;

/* Compute a fit candidate from an observation batch. PURE: runs on a scratch
 * mjData and does NOT mutate the live simulation state or the lock-free rings
 * (it briefly takes the sim mutex, like bio_reset). On success writes an owned
 * candidate to *out_candidate (caller destroys it with bio_fit_candidate_destroy)
 * and, if out_diagnostics is non-NULL and large enough, fills it.
 *
 * Returns BIO_OK, or BIO_ERR_INVALID_ARGUMENT for a bad handle/struct_size, a
 * malformed batch (NULL/short observations, IMAGE_2D without camera, non-finite
 * camera params), an unknown/out-of-range/mixed target, or zero matched points.
 * out_diagnostics is still populated (matched_count etc.) on a rejected batch
 * where possible, and *out_candidate is set to NULL on any error. */
BIOMECH_API int bio_fit_observations(BioHandle* h, const BioObservationBatch* batch,
                                     const BioFitOptions* options, BioFitCandidate** out_candidate,
                                     BioFitDiagnostics* out_diagnostics);

/* Copy the candidate's proposed generalized position into out_qpos (length nq ==
 * manifest counts.nq). Borrows nothing; the values are copied. Returns BIO_OK or
 * BIO_ERR_INVALID_ARGUMENT (NULL / nq mismatch). */
BIOMECH_API int bio_fit_candidate_get_qpos(const BioFitCandidate* candidate, double* out_qpos,
                                           uint32_t nq);

/* Copy the candidate's diagnostics into *out_diagnostics (set its struct_size
 * first). Returns BIO_OK or BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_fit_candidate_get_diagnostics(const BioFitCandidate* candidate,
                                                  BioFitDiagnostics* out_diagnostics);

/* Stage a candidate to be applied at the next 100 Hz simulation boundary. Does
 * NOT write mjData on the calling thread: it copies the proposed qpos under the
 * sim mutex and the simulation thread applies it before the next frame's step
 * (or the next bio_step_frame while paused). The candidate must belong to THIS
 * handle and match the current model generation, and must not already have been
 * applied.
 *
 * joint_limit_policy is a BioFitJointLimitPolicy. The staged qpos always respects
 * the model joint limits (the fit solved within them); BIO_FIT_LIMIT_REJECT
 * additionally refuses a candidate whose fit saturated a limit
 * (clamped_joint_count > 0), returning BIO_ERR_INFEASIBLE without staging.
 *
 * If several candidates are staged before a boundary, LATEST-WINS: the most
 * recent successful stage is the one applied; earlier un-consumed stages are
 * discarded. A pending stage is also discarded by bio_reset / bio_restore_state.
 *
 * Returns BIO_OK (staged; the candidate is marked consumed), BIO_ERR_STALE_FRAME
 * (foreign handle, stale generation, or already consumed), BIO_ERR_INFEASIBLE
 * (BIO_FIT_LIMIT_REJECT and the fit hit a joint limit), or
 * BIO_ERR_INVALID_ARGUMENT. */
BIOMECH_API int bio_apply_fit_candidate(BioHandle* h, BioFitCandidate* candidate,
                                        uint32_t joint_limit_policy);

/* Destroy a fit candidate and free its storage. Safe with NULL. A candidate that
 * was successfully applied has already had its qpos copied into the runtime, so it
 * may be destroyed immediately after bio_apply_fit_candidate returns BIO_OK. */
BIOMECH_API void bio_fit_candidate_destroy(BioFitCandidate* candidate);

/* --------------------------------------------------------------------------
 * Scratch pose evaluation (ABI minor 10).
 *
 * Evaluate an arbitrary generalized position on a dedicated scratch mjData and
 * copy its world-frame site/body poses into caller-owned arrays. This is a pure
 * control-plane operation: it never changes the live integration state, rings,
 * or pending fit stages. Both output arrays are dense and use the same layouts
 * as BioStateFrame.site_pose/body_pose (7 values per entry, position followed by
 * a (w,x,y,z) quaternion). The counts must exactly match the model's nsite/nbody
 * dimensions; use bio_get_manifest to discover them.
 * -------------------------------------------------------------------------- */
BIOMECH_API int bio_evaluate_pose(BioHandle* h, const double* qpos, uint32_t nq,
                                  double* out_site_pose, uint32_t site_pose_count,
                                  double* out_body_pose, uint32_t body_pose_count);

/* --------------------------------------------------------------------------
 * Computed-muscle-control activation trajectory (ABI minor 8).
 *
 * This buffered, analysis-only operation maps a short timestamped qpos history to
 * the model-ordered activation trajectory needed to track it. It is deliberately
 * kinematics-only: no camera, landmark, or acquisition type crosses this ABI.
 *
 * The solve is acausal because local-polynomial differentiation and runtime
 * sub-movement extraction require future frames. Diagnostics report the resulting
 * lookahead and every output timestamp is copied from the corresponding input so
 * callers can delay-match a synchronized feature stream. It runs under the control-
 * plane mutex on a dedicated scratch mjData and never stages or mutates live state.
 * -------------------------------------------------------------------------- */

typedef enum BioCmcSegmentationMode {
    BIO_CMC_SEGMENT_NONE = 0,   /* treat the complete window as one movement */
    BIO_CMC_SEGMENT_CALLER = 1, /* use input.sub_movements                  */
    BIO_CMC_SEGMENT_RUNTIME = 2 /* extract low-speed/minimum-jerk valleys   */
} BioCmcSegmentationMode;

/* Inclusive [start_frame,end_frame] partition entry. Array entries must set
 * struct_size; caller segmentation must cover every frame exactly once. */
typedef struct BioSubMovement {
    uint32_t struct_size;
    uint32_t start_frame;
    uint32_t end_frame;
    uint32_t reserved;
} BioSubMovement;

/* Timestamped kinematic history. qpos_frames is row-major nframes*nq. Optional
 * qvel/qacc are row-major nframes*nv. All pointers are borrowed for this call only.
 * Required prefix: through timestamps_ns. Optional tail fields are read only when
 * struct_size includes them. */
typedef struct BioCmcTrajectoryInput {
    uint32_t struct_size;
    uint32_t nframes; /* 3..4096                                  */
    uint32_t nq;
    uint32_t nv;
    const double* qpos_frames;
    const int64_t* timestamps_ns; /* strictly increasing; adjacent gap <= 1 s    */
    const double* qvel_frames;    /* or NULL: estimated in configuration tangent space */
    const double* qacc_frames;    /* or NULL: estimated from qvel                    */
    uint32_t sub_movement_count;
    uint32_t reserved;
    const BioSubMovement* sub_movements;
} BioCmcTrajectoryInput;

/* Solver tuning. Pass NULL for defaults. A zero value selects the documented
 * default except segmentation_mode, whose fixed value NONE is meaningful; callers
 * wanting runtime extraction set BIO_CMC_SEGMENT_RUNTIME explicitly.
 *
 * smoothing_window / polynomial_order trade noise suppression against acceleration
 * fidelity. Over-smoothing erases the deceleration that implies the antagonist
 * braking burst, so the default is intentionally short (5 frames, cubic).
 * co_contraction_prior is an optional [0,1) baseline mixed into every activation.
 * It is a caller-requested simultaneous-stiffness reference, NOT physiological
 * ground truth: simultaneous zero-net-torque co-contraction is not observable from
 * kinematics. A zero prior recovers only sequential triphasic co-contraction.
 */
typedef struct BioCmcOptions {
    uint32_t struct_size;
    uint32_t smoothing_window;        /* 0 => 5; valid 3..15                      */
    uint32_t polynomial_order;        /* 0 => 3; valid 2..5, < window             */
    uint32_t segmentation_mode;       /* BioCmcSegmentationMode                   */
    double kp;                        /* position gain; 0 => 100                  */
    double kv;                        /* velocity gain; 0 => 20                   */
    const double* activation_weights; /* optional nu positive finite values       */
    uint32_t activation_weights_len;  /* 0 when pointer is NULL                    */
    const uint8_t* constrained_dofs;  /* optional nv-byte 0/1 mask                 */
    uint32_t constrained_dofs_len;    /* 0 when pointer is NULL                    */
    double co_contraction_prior;      /* 0 => none; otherwise [0,1)               */
    uint32_t activation_substeps;     /* 0 => 8 exact-duration scratch substeps   */
    uint32_t min_segment_frames;      /* runtime segmentation; 0 => 3             */
    double speed_minima_threshold;    /* relative to peak speed; 0 => 0.12        */
    uint32_t reserved[4];             /* must be zero                              */
} BioCmcOptions;

typedef struct BioCmcDiagnostics {
    uint32_t struct_size;
    uint32_t frame_count;
    uint32_t actuator_count;
    uint32_t sub_movement_count;
    uint32_t infeasible_frame_count;
    uint32_t saturated_actuator_count; /* frame-actuator saturation events       */
    uint32_t analysis_lookahead_frames;
    uint32_t reserved;
    double tracking_residual_rms; /* qpos tangent error, RMS across frames  */
    int64_t first_input_time_ns;
    int64_t last_input_time_ns;
    int64_t analysis_latency_ns;
    uint64_t model_generation;
} BioCmcDiagnostics;

/* Solve the buffered trajectory. out_activation must hold at least nframes*nu
 * doubles and is always completely written after validation, including when the
 * return is BIO_ERR_INFEASIBLE. out_tracking_residual is optional (nframes scalar
 * tangent-space RMS values; pass NULL/0 to omit). out_frame_time_ns is optional and
 * receives the input-aligned timestamps. diagnostics is optional; when non-NULL it
 * must set struct_size through model_generation.
 *
 * Returns BIO_OK, BIO_ERR_INFEASIBLE (best effort still written), or
 * BIO_ERR_INVALID_ARGUMENT. Calls on one handle serialize with reset, restore,
 * inverse solves, kinematic fit, and other CMC solves. submit/poll remain lock-free;
 * the simulation thread waits at its normal control-plane mutex boundary. */
BIOMECH_API int bio_solve_cmc_trajectory(BioHandle* h, const BioCmcTrajectoryInput* input,
                                         const BioCmcOptions* options, double* out_activation,
                                         uint32_t out_activation_len,
                                         double* out_tracking_residual /*or NULL*/,
                                         uint32_t out_tracking_residual_len,
                                         int64_t* out_frame_time_ns /*or NULL*/,
                                         BioCmcDiagnostics* diagnostics /*or NULL*/);

/* Stop the simulation thread (if any), free mjData/mjModel, and destroy the
 * handle. Safe to call with NULL. */
BIOMECH_API void bio_destroy(BioHandle* h);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BIOMECH_API_H */
