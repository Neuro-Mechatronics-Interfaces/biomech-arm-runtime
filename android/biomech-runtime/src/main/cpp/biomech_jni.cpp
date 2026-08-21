// ============================================================================
// biomech_jni.cpp -- coarse-grained JNI bridge for com.biomech.runtime.NativeBridge.
//
// Design (matches the port brief, Phase G):
//   * No MuJoCo type crosses JNI. The bridge speaks ONLY the stable C ABI
//     (biomech_api.h) plus two MuJoCo-free helpers (output profiles, .bactr).
//   * One coarse call per responsibility (create / submit / poll / step / reset /
//     save / restore / record / replay), never one call per state field.
//   * Index resolution (channel names, output-profile site indices) happens ONCE
//     at load; the poll/submit hot path does no name lookup, no XML, no logging.
//   * State is copied with Set<Type>ArrayRegion into caller-owned Kotlin arrays --
//     no pinned pointers are ever retained, and nothing calls back into Kotlin
//     from the physics thread.
//
// State-transfer contract (documented in docs/android_api.md):
//   pollInto() fills a caller-provided `header` LongArray (>= 16 slots) plus dense
//   primitive arrays sized from the manifest. Byte order is the device's native
//   order (arm64-v8a little-endian); doubles that must ride in the long header use
//   Double.doubleToRawLongBits. Site arrays are filtered to the named output
//   profile so the 507-site full set is never copied unless the profile asks.
// ============================================================================
#include <android/log.h>
#include <biomech/biomech_api.h>
#include <jni.h>

#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "replay/activation_recording.hpp"
#include "runtime/output_profile.hpp"
#include "simulation/substep_scheduler.hpp"

#define LOG_TAG "biomech"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

using biomech::runtime::OutputProfileSpec;
using biomech::runtime::ResolvedProfile;

namespace {

// Header LongArray slot layout for pollInto (see docs/android_api.md).
enum HeaderSlot {
    H_FLAGS = 0,
    H_APPLIED_SEQUENCE,
    H_INPUT_SOURCE_TIME_NS,
    H_APPLIED_WALL_NS,
    H_SIM_TIME_NS,
    H_PRODUCED_WALL_NS,
    H_INPUT_AGE_NS,
    H_FRAME_INDEX,
    H_DROPPED_INPUT,
    H_OUTPUT_OVERRUN,
    H_DEADLINE_MISS,
    H_NUMERICAL_WARN,
    H_STATUS,
    H_WRITTEN_SITE_COUNT,
    H_SIM_TIME_S_BITS,  // Double.doubleToRawLongBits(sim_time_s)
    H_AFFERENT_COUNT,   // number of afferent_ia values written (ABI minor 3)
    H_BODY_POSE_COUNT,  // number of body_pose values written (7*nbody, ABI minor 6)
    H_COUNT             // = 17; Kotlin allocates >= this
};

// Per-runtime wrapper: owns the BioHandle plus everything resolved once at load.
struct AndroidRuntime {
    BioHandle* h = nullptr;
    std::string runtime_manifest;  // bio_get_manifest (authoritative counts)
    std::string package_manifest;  // from Kotlin assets (profile specs, may be "")

    std::map<std::string, int> site_k;   // site name -> k-index (poll site block)
    std::map<std::string, int> body_id;  // body name -> mujoco id
    std::vector<OutputProfileSpec> profile_specs;
    std::map<std::string, ResolvedProfile> resolved;  // cache by profile name
    uint32_t nsite = 0;
    uint32_t nbody = 0;

    // Render mesh geometry (ABI minor 6), resolved once and cached. The geoms
    // pointer borrows handle-owned storage valid until bio_destroy.
    BioMeshGeometry mesh_geom{};
    bool mesh_geom_ready = false;

    // Muscle activation visualization geometry (ABI minor 9), resolved once and
    // borrowed from the native handle for the lifetime of this wrapper.
    BioMuscleVizGeometry muscle_viz_geom{};
    bool muscle_viz_geom_ready = false;

    // Recording state.
    std::unique_ptr<biomech::replay::RecordingWriter> writer;
    bool record_applied = false;

    // Hot-path scratch (resized once).
    std::vector<float> exc_scratch;
    std::vector<uint8_t> val_scratch;
    std::vector<double> site_scratch;
    std::vector<double> pose_qpos_scratch;
    std::vector<double> pose_site_scratch;
    std::vector<double> pose_body_scratch;
    std::vector<float> fusi_scratch;  // fusimotor gamma (own buffer, no aliasing)
};

// --- exception helper -------------------------------------------------------
void throwBio(JNIEnv* env, int status, const std::string& ctx) {
    jclass cls = env->FindClass("com/biomech/runtime/BiomechException");
    if (!cls) return;  // ClassNotFound already pending
    jmethodID ctor = env->GetMethodID(cls, "<init>", "(ILjava/lang/String;)V");
    std::string msg = ctx + ": " + bio_status_string(status) + " (" + std::to_string(status) + ")";
    jstring jmsg = env->NewStringUTF(msg.c_str());
    jobject ex = env->NewObject(cls, ctor, static_cast<jint>(status), jmsg);
    env->Throw(static_cast<jthrowable>(ex));
}

std::string jstr(JNIEnv* env, jstring s) {
    if (!s) return {};
    const char* c = env->GetStringUTFChars(s, nullptr);
    std::string out = c ? c : "";
    if (c) env->ReleaseStringUTFChars(s, c);
    return out;
}

AndroidRuntime* asRt(jlong handle) {
    return reinterpret_cast<AndroidRuntime*>(handle);
}

// Resolve (once) and return the render mesh geometry. bio_get_mesh_geometry caches
// inside the native handle and borrows immutable mjModel storage, so a NULL geoms
// with geom_count 0 (a model with no render meshes) is a valid, cached result.
const BioMeshGeometry& ensureMeshGeom(AndroidRuntime* rt) {
    if (!rt->mesh_geom_ready) {
        rt->mesh_geom.struct_size = sizeof(BioMeshGeometry);
        if (bio_get_mesh_geometry(rt->h, &rt->mesh_geom) != BIO_OK) {
            rt->mesh_geom.geom_count = 0;
            rt->mesh_geom.geoms = nullptr;
        }
        rt->mesh_geom_ready = true;
    }
    return rt->mesh_geom;
}

const BioMuscleVizGeometry& ensureMuscleVizGeom(AndroidRuntime* rt) {
    if (!rt->muscle_viz_geom_ready) {
        rt->muscle_viz_geom.struct_size = sizeof(BioMuscleVizGeometry);
        if (bio_get_muscle_viz_geometry(rt->h, &rt->muscle_viz_geom) != BIO_OK) {
            rt->muscle_viz_geom.geometry_count = 0;
            rt->muscle_viz_geom.geometries = nullptr;
            rt->muscle_viz_geom.channel_fingerprint = "";
        }
        rt->muscle_viz_geom_ready = true;
    }
    return rt->muscle_viz_geom;
}

// Resolve (and cache) a profile by name. An unknown/empty name falls back to a
// synthetic profile covering ALL sites so poll always works even before packages
// declare output_profiles; the site copy is only skipped when a real profile
// selects a subset.
const ResolvedProfile& resolveProfile(AndroidRuntime* rt, const std::string& name) {
    auto it = rt->resolved.find(name);
    if (it != rt->resolved.end()) return it->second;

    const OutputProfileSpec* spec = nullptr;
    for (const auto& s : rt->profile_specs)
        if (s.name == name) {
            spec = &s;
            break;
        }

    ResolvedProfile r;
    if (spec) {
        r = biomech::runtime::resolve_profile(*spec, rt->site_k, rt->body_id);
    } else {
        // Fallback: every site, in manifest order.
        r.name = name.empty() ? "full" : name;
        r.site_k.resize(rt->nsite);
        r.site_names.resize(rt->nsite);
        for (const auto& kv : rt->site_k)
            if (kv.second >= 0 && static_cast<uint32_t>(kv.second) < rt->nsite) {
                r.site_k[kv.second] = kv.second;
                r.site_names[kv.second] = kv.first;
            }
        r.include_tendon_state = true;
    }
    auto ins = rt->resolved.emplace(name, std::move(r));
    return ins.first->second;
}

// Bounded copy of a native double[] into a Kotlin double[] (min of both sizes).
void setDoubles(JNIEnv* env, jdoubleArray dst, const double* src, uint32_t n) {
    if (!dst || !src || n == 0) return;
    jsize cap = env->GetArrayLength(dst);
    jsize m = static_cast<jsize>(n) < cap ? static_cast<jsize>(n) : cap;
    env->SetDoubleArrayRegion(dst, 0, m, src);
}
void setFloats(JNIEnv* env, jfloatArray dst, const float* src, uint32_t n) {
    if (!dst || !src || n == 0) return;
    jsize cap = env->GetArrayLength(dst);
    jsize m = static_cast<jsize>(n) < cap ? static_cast<jsize>(n) : cap;
    env->SetFloatArrayRegion(dst, 0, m, src);
}

}  // namespace

extern "C" {

// -------- diagnostics -------------------------------------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_abiVersion(JNIEnv*, jobject) {
    return static_cast<jint>(bio_abi_version());
}
JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_buildString(JNIEnv* env, jobject) {
    return env->NewStringUTF(bio_build_string());
}
JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_statusString(JNIEnv* env, jobject,
                                                                             jint status) {
    return env->NewStringUTF(bio_status_string(status));
}

// -------- lifecycle ---------------------------------------------------------
JNIEXPORT jlong JNICALL Java_com_biomech_runtime_NativeBridge_create(
    JNIEnv* env, jobject, jstring xmlPath, jstring packageManifestJson, jdouble intervalS,
    jboolean startRunning, jboolean emitQacc, jint fusimotorMode) {
    const std::string xml = jstr(env, xmlPath);

    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(BioConfig);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = xml.c_str();
    cfg.model_mjb_path = nullptr;  // never the .mjb on Android
    cfg.physics_timestep_s = 0.0;  // use the model's own <option timestep>
    cfg.activation_interval_s = intervalS;
    cfg.clamp_policy = BIO_CLAMP_TO_RANGE;
    cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY;
    cfg.start_running = startRunning ? 1u : 0u;
    cfg.emit_qacc = emitQacc ? 1u : 0u;
    cfg.fusimotor_mode = static_cast<uint32_t>(fusimotorMode);  // BioFusimotorMode; 0 = OFF

    int status = BIO_OK;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        throwBio(env, status, "bio_create");
        return 0;
    }

    auto rt = std::make_unique<AndroidRuntime>();
    rt->h = h;
    rt->package_manifest = jstr(env, packageManifestJson);

    // Fetch the runtime manifest (authoritative counts + site/body name maps).
    size_t sz = 0;
    bio_get_manifest(h, nullptr, &sz);
    std::string man(sz, '\0');
    if (sz) {
        bio_get_manifest(h, man.data(), &sz);
        man.resize(sz ? sz - 1 : 0);  // drop trailing NUL
    }
    rt->runtime_manifest = man;
    rt->site_k = biomech::runtime::site_name_to_k(man);
    rt->body_id = biomech::runtime::body_name_to_id(man);
    rt->nsite = static_cast<uint32_t>(rt->site_k.size());
    rt->nbody = static_cast<uint32_t>(rt->body_id.size());

    // Output-profile specs come from the PACKAGE manifest (Kotlin passes it); the
    // runtime manifest has none. Missing => resolveProfile() falls back to all sites.
    if (!rt->package_manifest.empty())
        rt->profile_specs = biomech::runtime::parse_output_profiles(rt->package_manifest);

    LOGI("created runtime, %u sites, %zu profiles", rt->nsite, rt->profile_specs.size());
    return reinterpret_cast<jlong>(rt.release());
}

JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_manifestJson(JNIEnv* env, jobject,
                                                                             jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) {
        throwBio(env, BIO_ERR_INVALID_ARGUMENT, "manifestJson");
        return nullptr;
    }
    return env->NewStringUTF(rt->runtime_manifest.c_str());
}

JNIEXPORT void JNICALL Java_com_biomech_runtime_NativeBridge_destroy(JNIEnv*, jobject,
                                                                     jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return;
    if (rt->writer) rt->writer->finalize();
    bio_destroy(rt->h);
    delete rt;
}

// -------- activation input --------------------------------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_submitActivation(
    JNIEnv* env, jobject, jlong handle, jlong sequence, jlong sourceTimeNs, jfloatArray excitation,
    jbyteArray validityMask) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !excitation) return BIO_ERR_INVALID_ARGUMENT;

    const jsize cc = env->GetArrayLength(excitation);
    rt->exc_scratch.resize(cc);
    env->GetFloatArrayRegion(excitation, 0, cc, rt->exc_scratch.data());

    const uint8_t* validity = nullptr;
    if (validityMask) {
        const jsize vc = env->GetArrayLength(validityMask);
        if (vc != cc) return BIO_ERR_INVALID_ARGUMENT;
        rt->val_scratch.resize(vc);
        env->GetByteArrayRegion(validityMask, 0, vc,
                                reinterpret_cast<jbyte*>(rt->val_scratch.data()));
        validity = rt->val_scratch.data();
    }

    BioActivationFrame f;
    std::memset(&f, 0, sizeof(f));
    f.sequence = static_cast<uint64_t>(sequence);
    f.source_time_ns = sourceTimeNs;
    f.channel_count = static_cast<uint32_t>(cc);
    f.excitation = rt->exc_scratch.data();
    f.validity_mask = validity;

    int status = bio_submit_activation(rt->h, &f);

    // Record the SUBMITTED frame if a recording is open (deterministic, native).
    if (rt->writer && status == BIO_OK) {
        biomech::replay::FrameRecord fr;
        fr.kind = biomech::replay::FrameKind::Submitted;
        fr.sequence = f.sequence;
        fr.source_time_ns = f.source_time_ns;
        fr.excitation.assign(rt->exc_scratch.begin(), rt->exc_scratch.end());
        if (validity) {
            fr.flags |= biomech::replay::FRAME_HAS_VALIDITY;
            fr.validity.assign(rt->val_scratch.begin(), rt->val_scratch.end());
        }
        rt->writer->write_frame(fr);
    }
    return status;
}

// -------- state output ------------------------------------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_pollInto(
    JNIEnv* env, jobject, jlong handle, jstring profile, jlongArray header, jdoubleArray qpos,
    jdoubleArray qvel, jfloatArray ctrl, jdoubleArray act, jdoubleArray actuatorForce,
    jdoubleArray qfrcActuator, jdoubleArray tenLength, jdoubleArray tenVelocity,
    jdoubleArray sitePose, jdoubleArray siteVel, jdoubleArray contactForce, jdoubleArray afferentIa,
    jdoubleArray bodyPose) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !header) return BIO_ERR_INVALID_ARGUMENT;

    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(BioStateFrame);
    int status = bio_poll_state(rt->h, &sf);
    if (status != BIO_OK) return status;

    // Scalar header (bounded to the array's length).
    jlong hbuf[H_COUNT];
    hbuf[H_FLAGS] = sf.flags;
    hbuf[H_APPLIED_SEQUENCE] = static_cast<jlong>(sf.applied_sequence);
    hbuf[H_INPUT_SOURCE_TIME_NS] = sf.input_source_time_ns;
    hbuf[H_APPLIED_WALL_NS] = sf.applied_wall_ns;
    hbuf[H_SIM_TIME_NS] = sf.sim_time_ns;
    hbuf[H_PRODUCED_WALL_NS] = sf.produced_wall_ns;
    hbuf[H_INPUT_AGE_NS] = sf.input_age_ns;
    hbuf[H_FRAME_INDEX] = static_cast<jlong>(sf.frame_index);
    hbuf[H_DROPPED_INPUT] = static_cast<jlong>(sf.dropped_input_count);
    hbuf[H_OUTPUT_OVERRUN] = static_cast<jlong>(sf.output_overrun_count);
    hbuf[H_DEADLINE_MISS] = static_cast<jlong>(sf.deadline_miss_count);
    hbuf[H_NUMERICAL_WARN] = static_cast<jlong>(sf.numerical_warning_count);
    hbuf[H_STATUS] = status;
    std::memcpy(&hbuf[H_SIM_TIME_S_BITS], &sf.sim_time_s, sizeof(double));

    // Small dense arrays: always copied (each <= nu/nv/ntendon, tiny).
    setDoubles(env, qpos, sf.qpos, sf.qpos_count);
    setDoubles(env, qvel, sf.qvel, sf.qvel_count);
    setFloats(env, ctrl, sf.ctrl, sf.ctrl_count);
    setDoubles(env, act, sf.act, sf.act_count);
    setDoubles(env, actuatorForce, sf.actuator_force, sf.actuator_force_count);
    setDoubles(env, qfrcActuator, sf.qfrc_actuator, sf.qfrc_actuator_count);
    setDoubles(env, tenLength, sf.ten_length, sf.ten_length_count);
    setDoubles(env, tenVelocity, sf.ten_velocity, sf.ten_velocity_count);
    // Afferent Ia rates (ABI minor 3): one per spindle muscle, NaN if the
    // fusimotor mode is off. Small dense array, always copied.
    setDoubles(env, afferentIa, sf.afferent_ia, sf.afferent_ia_count);
    hbuf[H_AFFERENT_COUNT] = static_cast<jlong>(sf.afferent_ia_count);
    // Per-body world poses (ABI minor 6): 7 doubles per body, world frame. Small
    // dense array (7*nbody), always copied like afferentIa.
    setDoubles(env, bodyPose, sf.body_pose, sf.body_pose_count);
    hbuf[H_BODY_POSE_COUNT] = static_cast<jlong>(sf.body_pose_count);

    // Site blocks: filtered to the requested output profile (avoids the full copy).
    const ResolvedProfile& p = resolveProfile(rt, jstr(env, profile));
    if (sitePose && sf.site_pose) {
        biomech::runtime::copy_profile_site_poses(p, sf.site_pose, sf.site_pose_count,
                                                  rt->site_scratch);
        setDoubles(env, sitePose, rt->site_scratch.data(),
                   static_cast<uint32_t>(rt->site_scratch.size()));
    }
    if (siteVel && sf.site_vel) {
        biomech::runtime::copy_profile_site_vels(p, sf.site_vel, sf.site_vel_count,
                                                 rt->site_scratch);
        setDoubles(env, siteVel, rt->site_scratch.data(),
                   static_cast<uint32_t>(rt->site_scratch.size()));
    }
    if (contactForce && sf.contact_force) {
        biomech::runtime::copy_profile_contact_forces(p, sf.contact_force, sf.contact_force_count,
                                                      rt->site_scratch);
        setDoubles(env, contactForce, rt->site_scratch.data(),
                   static_cast<uint32_t>(rt->site_scratch.size()));
    }
    hbuf[H_WRITTEN_SITE_COUNT] = static_cast<jlong>(p.resolved_site_count());

    jsize hcap = env->GetArrayLength(header);
    env->SetLongArrayRegion(header, 0, hcap < H_COUNT ? hcap : H_COUNT, hbuf);
    return BIO_OK;
}

// -------- scratch pose evaluation (ABI minor 10) ---------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_evaluatePose(
    JNIEnv* env, jobject, jlong handle, jdoubleArray qpos, jstring profile,
    jdoubleArray sitePose, jdoubleArray bodyPose, jintArray outSiteCount) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !qpos || !sitePose || !bodyPose || !outSiteCount) return BIO_ERR_INVALID_ARGUMENT;

    const jsize nq = env->GetArrayLength(qpos);
    rt->pose_qpos_scratch.resize(static_cast<size_t>(nq));
    if (nq > 0)
        env->GetDoubleArrayRegion(qpos, 0, nq, rt->pose_qpos_scratch.data());
    rt->pose_site_scratch.resize(static_cast<size_t>(rt->nsite) * 7u);
    rt->pose_body_scratch.resize(static_cast<size_t>(rt->nbody) * 7u);

    const int status = bio_evaluate_pose(
        rt->h, rt->pose_qpos_scratch.data(), static_cast<uint32_t>(nq),
        rt->pose_site_scratch.data(), static_cast<uint32_t>(rt->pose_site_scratch.size()),
        rt->pose_body_scratch.data(), static_cast<uint32_t>(rt->pose_body_scratch.size()));
    if (status != BIO_OK) return status;

    const ResolvedProfile& p = resolveProfile(rt, jstr(env, profile));
    biomech::runtime::copy_profile_site_poses(
        p, rt->pose_site_scratch.data(), static_cast<uint32_t>(rt->pose_site_scratch.size()),
        rt->site_scratch);
    setDoubles(env, sitePose, rt->site_scratch.data(),
               static_cast<uint32_t>(rt->site_scratch.size()));
    setDoubles(env, bodyPose, rt->pose_body_scratch.data(),
               static_cast<uint32_t>(rt->pose_body_scratch.size()));
    const jint count = static_cast<jint>(rt->site_scratch.size());
    const jsize countCap = env->GetArrayLength(outSiteCount);
    if (countCap > 0) env->SetIntArrayRegion(outSiteCount, 0, 1, &count);
    return BIO_OK;
}

// -------- render mesh geometry (ABI minor 6) -------------------------------
// One-shot at load: the Kotlin side calls meshGeomCount(), then per geom
// meshGeomInfo() (counts + body index + local transform) to size its buffers,
// then meshGeomData() to fill them. All three read the cached BioMeshGeometry.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_meshGeomCount(JNIEnv*, jobject,
                                                                           jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    return static_cast<jint>(ensureMeshGeom(rt).geom_count);
}

// meta (>=3 ints): [bodyIndex, vertexCount, triangleCount]. xform (>=7 doubles):
// [localPos x3, localQuatWxyz x4]. Returns BIO_OK or BIO_ERR_INVALID_ARGUMENT.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_meshGeomInfo(JNIEnv* env, jobject,
                                                                          jlong handle, jint index,
                                                                          jintArray meta,
                                                                          jdoubleArray xform) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !meta || !xform) return BIO_ERR_INVALID_ARGUMENT;
    const BioMeshGeometry& mg = ensureMeshGeom(rt);
    if (index < 0 || static_cast<uint32_t>(index) >= mg.geom_count) return BIO_ERR_INVALID_ARGUMENT;
    if (env->GetArrayLength(meta) < 3 || env->GetArrayLength(xform) < 7)
        return BIO_ERR_INVALID_ARGUMENT;
    const BioMeshGeom& g = mg.geoms[index];
    jint m3[3] = {static_cast<jint>(g.body_index), static_cast<jint>(g.vertex_count),
                  static_cast<jint>(g.triangle_count)};
    env->SetIntArrayRegion(meta, 0, 3, m3);
    double x7[7] = {g.local_pos[0],  g.local_pos[1],  g.local_pos[2], g.local_quat[0],
                    g.local_quat[1], g.local_quat[2], g.local_quat[3]};
    env->SetDoubleArrayRegion(xform, 0, 7, x7);
    return BIO_OK;
}

// vertices (>= 3*vertexCount floats) and indices (>= 3*triangleCount ints) are
// filled from this geom's mesh-local storage. Bounded to each array's length.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_meshGeomData(JNIEnv* env, jobject,
                                                                          jlong handle, jint index,
                                                                          jfloatArray vertices,
                                                                          jintArray indices) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    const BioMeshGeometry& mg = ensureMeshGeom(rt);
    if (index < 0 || static_cast<uint32_t>(index) >= mg.geom_count) return BIO_ERR_INVALID_ARGUMENT;
    const BioMeshGeom& g = mg.geoms[index];
    if (vertices && g.vertices) {
        const jsize want = static_cast<jsize>(g.vertex_count) * 3;
        const jsize cap = env->GetArrayLength(vertices);
        env->SetFloatArrayRegion(vertices, 0, want < cap ? want : cap, g.vertices);
    }
    if (indices && g.indices) {
        const jsize want = static_cast<jsize>(g.triangle_count) * 3;
        const jsize cap = env->GetArrayLength(indices);
        // BioMeshGeom.indices is int32_t*, which is jint on arm64; copy directly.
        env->SetIntArrayRegion(indices, 0, want < cap ? want : cap,
                               reinterpret_cast<const jint*>(g.indices));
    }
    return BIO_OK;
}

// -------- muscle activation visualization geometry (ABI minor 9) ----------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_muscleVizGeomCount(
    JNIEnv*, jobject, jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    return static_cast<jint>(ensureMuscleVizGeom(rt).geometry_count);
}

// meta (>=4 ints): [channelIndex, tendonIndex, provenanceFlags, pointCount].
// Fingerprint is returned separately because it belongs to the whole channel set.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_muscleVizGeomInfo(
    JNIEnv* env, jobject, jlong handle, jint index, jintArray meta) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !meta) return BIO_ERR_INVALID_ARGUMENT;
    const BioMuscleVizGeometry& all = ensureMuscleVizGeom(rt);
    if (index < 0 || static_cast<uint32_t>(index) >= all.geometry_count ||
        env->GetArrayLength(meta) < 4)
        return BIO_ERR_INVALID_ARGUMENT;
    const BioMuscleVizGeom& geom = all.geometries[index];
    const jint values[4] = {static_cast<jint>(geom.channel_index), geom.tendon_index,
                            static_cast<jint>(geom.provenance_flags),
                            static_cast<jint>(geom.point_count)};
    env->SetIntArrayRegion(meta, 0, 4, values);
    return BIO_OK;
}

// data (>=5 * pointCount doubles per point): body, kind, sourceType, sourceIndex,
// local x/y/z. The first four values are encoded as exact integer-valued doubles
// so one allocation-free primitive buffer can carry the complete point list.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_muscleVizGeomData(
    JNIEnv* env, jobject, jlong handle, jint index, jdoubleArray data) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !data) return BIO_ERR_INVALID_ARGUMENT;
    const BioMuscleVizGeometry& all = ensureMuscleVizGeom(rt);
    if (index < 0 || static_cast<uint32_t>(index) >= all.geometry_count) return BIO_ERR_INVALID_ARGUMENT;
    const BioMuscleVizGeom& geom = all.geometries[index];
    const jsize cap = env->GetArrayLength(data);
    const jsize want = static_cast<jsize>(geom.point_count) * 7;
    const jsize n = want < cap ? want : cap;
    if (n == 0) return BIO_OK;
    std::vector<jdouble> values(static_cast<size_t>(n));
    const uint32_t points = static_cast<uint32_t>(n / 7);
    for (uint32_t p = 0; p < points; ++p) {
        const BioMuscleVizPoint& point = geom.points[p];
        values[7 * p + 0] = static_cast<jdouble>(point.body_index);
        values[7 * p + 1] = static_cast<jdouble>(point.kind);
        values[7 * p + 2] = static_cast<jdouble>(point.source_type);
        values[7 * p + 3] = static_cast<jdouble>(point.source_index);
        values[7 * p + 4] = point.local_pos[0];
        values[7 * p + 5] = point.local_pos[1];
        values[7 * p + 6] = point.local_pos[2];
    }
    env->SetDoubleArrayRegion(data, 0, n, values.data());
    return BIO_OK;
}

JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_muscleVizChannelFingerprint(
    JNIEnv* env, jobject, jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return nullptr;
    const char* fingerprint = ensureMuscleVizGeom(rt).channel_fingerprint;
    return env->NewStringUTF(fingerprint ? fingerprint : "");
}

// -------- deterministic control --------------------------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_stepFrame(JNIEnv*, jobject,
                                                                       jlong handle, jint frames) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    return bio_step_frame(rt->h, static_cast<uint32_t>(frames));
}

// -------- extrinsic forces / scene / gravity (ABI minor 3) -----------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_setMocapPose(
    JNIEnv* env, jobject, jlong handle, jint mocapIndex, jdoubleArray pos, jdoubleArray quatWxyz) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !pos || !quatWxyz) return BIO_ERR_INVALID_ARGUMENT;
    if (env->GetArrayLength(pos) < 3 || env->GetArrayLength(quatWxyz) < 4)
        return BIO_ERR_INVALID_ARGUMENT;
    double p[3], q[4];
    env->GetDoubleArrayRegion(pos, 0, 3, p);
    env->GetDoubleArrayRegion(quatWxyz, 0, 4, q);
    return bio_set_mocap_pose(rt->h, static_cast<uint32_t>(mocapIndex), p, q);
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_setBodyWrench(
    JNIEnv* env, jobject, jlong handle, jint bodyIndex, jdoubleArray force, jdoubleArray torque) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !force || !torque) return BIO_ERR_INVALID_ARGUMENT;
    if (env->GetArrayLength(force) < 3 || env->GetArrayLength(torque) < 3)
        return BIO_ERR_INVALID_ARGUMENT;
    double f[3], t[3];
    env->GetDoubleArrayRegion(force, 0, 3, f);
    env->GetDoubleArrayRegion(torque, 0, 3, t);
    return bio_set_body_wrench(rt->h, static_cast<uint32_t>(bodyIndex), f, t);
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_setGravity(JNIEnv* env, jobject,
                                                                        jlong handle,
                                                                        jdoubleArray gravity) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !gravity) return BIO_ERR_INVALID_ARGUMENT;
    if (env->GetArrayLength(gravity) < 3) return BIO_ERR_INVALID_ARGUMENT;
    double g[3];
    env->GetDoubleArrayRegion(gravity, 0, 3, g);
    return bio_set_gravity(rt->h, g);
}

// -------- fusimotor (efferent) input for the afferent block -----------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_submitFusimotor(JNIEnv* env, jobject,
                                                                             jlong handle,
                                                                             jfloatArray gamma) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !gamma) return BIO_ERR_INVALID_ARGUMENT;
    const jsize n = env->GetArrayLength(gamma);
    rt->fusi_scratch.resize(n);
    env->GetFloatArrayRegion(gamma, 0, n, rt->fusi_scratch.data());
    return bio_submit_fusimotor(rt->h, rt->fusi_scratch.data(), static_cast<uint32_t>(n));
}

// -------- inverse activation (ABI minor 4) ---------------------------------
// Both fill the caller-provided outActivation (length nu) and RETURN the raw
// BioStatus: 0 == BIO_OK, -12 == BIO_ERR_INFEASIBLE (outActivation still filled
// best-effort), negative else. The Kotlin wrapper decides what to throw. No
// MuJoCo type crosses JNI; only double arrays, like the state copy-out.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_inverseActivation(
    JNIEnv* env, jobject, jlong handle, jdoubleArray qpos, jdoubleArray qvel, jdoubleArray qacc,
    jdoubleArray outActivation) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !qpos || !outActivation) return BIO_ERR_INVALID_ARGUMENT;

    const jsize nq = env->GetArrayLength(qpos);
    const jsize nu = env->GetArrayLength(outActivation);
    // qvel/qacc are optional (null => quasi-static hold). When present they set nv.
    jsize nv = qvel ? env->GetArrayLength(qvel) : (qacc ? env->GetArrayLength(qacc) : 0);

    std::vector<double> qp(static_cast<size_t>(nq));
    env->GetDoubleArrayRegion(qpos, 0, nq, qp.data());
    std::vector<double> qv, qa;
    const double* qvp = nullptr;
    const double* qap = nullptr;
    if (qvel) {
        qv.resize(static_cast<size_t>(nv));
        env->GetDoubleArrayRegion(qvel, 0, nv, qv.data());
        qvp = qv.data();
    }
    if (qacc) {
        const jsize na = env->GetArrayLength(qacc);
        if (nv == 0) nv = na;
        qa.resize(static_cast<size_t>(na));
        env->GetDoubleArrayRegion(qacc, 0, na, qa.data());
        qap = qa.data();
    }

    std::vector<double> out(static_cast<size_t>(nu), 0.0);
    int status =
        bio_inverse_activation(rt->h, qp.data(), static_cast<uint32_t>(nq), qvp, qap,
                               static_cast<uint32_t>(nv), out.data(), static_cast<uint32_t>(nu));
    // Write the (best-effort) activation back even on BIO_ERR_INFEASIBLE.
    if (status == BIO_OK || status == BIO_ERR_INFEASIBLE)
        env->SetDoubleArrayRegion(outActivation, 0, nu, out.data());
    return status;
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_inverseActivationForJoints(
    JNIEnv* env, jobject, jlong handle, jintArray jointIndex, jdoubleArray value,
    jboolean normalized, jdoubleArray outActivation) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !outActivation) return BIO_ERR_INVALID_ARGUMENT;

    const jsize count = jointIndex ? env->GetArrayLength(jointIndex) : 0;
    if (value && env->GetArrayLength(value) != count) return BIO_ERR_INVALID_ARGUMENT;
    const jsize nu = env->GetArrayLength(outActivation);

    std::vector<uint32_t> idx(static_cast<size_t>(count));
    std::vector<double> val(static_cast<size_t>(count));
    if (count > 0) {
        if (!value) return BIO_ERR_INVALID_ARGUMENT;
        std::vector<jint> tmp(static_cast<size_t>(count));
        env->GetIntArrayRegion(jointIndex, 0, count, tmp.data());
        for (jsize i = 0; i < count; ++i) idx[i] = static_cast<uint32_t>(tmp[i]);
        env->GetDoubleArrayRegion(value, 0, count, val.data());
    }

    std::vector<double> out(static_cast<size_t>(nu), 0.0);
    int status = bio_inverse_activation_for_joints(
        rt->h, count ? idx.data() : nullptr, count ? val.data() : nullptr,
        static_cast<uint32_t>(count), normalized ? 1 : 0, out.data(), static_cast<uint32_t>(nu));
    if (status == BIO_OK || status == BIO_ERR_INFEASIBLE)
        env->SetDoubleArrayRegion(outActivation, 0, nu, out.data());
    return status;
}

// -------- torque-target static optimization (ABI minor 5) ------------------
// activationWeights (nullable, length nu) and constrainedDofs (nullable, length
// nv of 0/1) are optional. Fills outActivation (length nu) and returns the raw
// BioStatus (best-effort filled on BIO_ERR_INFEASIBLE), like the inverse solves.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_solveActivationForGeneralizedForce(
    JNIEnv* env, jobject, jlong handle, jdoubleArray qpos, jdoubleArray qfrc,
    jdoubleArray activationWeights, jbyteArray constrainedDofs, jdoubleArray outActivation) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !qpos || !qfrc || !outActivation) return BIO_ERR_INVALID_ARGUMENT;

    const jsize nq = env->GetArrayLength(qpos);
    const jsize nv = env->GetArrayLength(qfrc);
    const jsize nu = env->GetArrayLength(outActivation);
    if (activationWeights && env->GetArrayLength(activationWeights) != nu)
        return BIO_ERR_INVALID_ARGUMENT;
    if (constrainedDofs && env->GetArrayLength(constrainedDofs) != nv)
        return BIO_ERR_INVALID_ARGUMENT;

    std::vector<double> qp(static_cast<size_t>(nq));
    env->GetDoubleArrayRegion(qpos, 0, nq, qp.data());
    std::vector<double> qf(static_cast<size_t>(nv));
    env->GetDoubleArrayRegion(qfrc, 0, nv, qf.data());

    std::vector<double> w;
    const double* wp = nullptr;
    if (activationWeights) {
        w.resize(static_cast<size_t>(nu));
        env->GetDoubleArrayRegion(activationWeights, 0, nu, w.data());
        wp = w.data();
    }
    std::vector<uint8_t> cd;
    const uint8_t* cdp = nullptr;
    if (constrainedDofs) {
        std::vector<jbyte> tmp(static_cast<size_t>(nv));
        env->GetByteArrayRegion(constrainedDofs, 0, nv, tmp.data());
        cd.resize(static_cast<size_t>(nv));
        for (jsize i = 0; i < nv; ++i) cd[i] = static_cast<uint8_t>(tmp[i]);
        cdp = cd.data();
    }

    std::vector<double> out(static_cast<size_t>(nu), 0.0);
    int status = bio_solve_activation_for_generalized_force(
        rt->h, qp.data(), static_cast<uint32_t>(nq), qf.data(), static_cast<uint32_t>(nv),
        out.data(), static_cast<uint32_t>(nu), wp, cdp);
    if (status == BIO_OK || status == BIO_ERR_INFEASIBLE)
        env->SetDoubleArrayRegion(outActivation, 0, nu, out.data());
    return status;
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_biasForce(JNIEnv* env, jobject,
                                                                       jlong handle,
                                                                       jdoubleArray qpos,
                                                                       jdoubleArray outQfrc) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !qpos || !outQfrc) return BIO_ERR_INVALID_ARGUMENT;
    const jsize nq = env->GetArrayLength(qpos);
    const jsize nv = env->GetArrayLength(outQfrc);
    std::vector<double> qp(static_cast<size_t>(nq));
    env->GetDoubleArrayRegion(qpos, 0, nq, qp.data());
    std::vector<double> out(static_cast<size_t>(nv), 0.0);
    int status = bio_bias_force(rt->h, qp.data(), static_cast<uint32_t>(nq), out.data(),
                                static_cast<uint32_t>(nv));
    if (status == BIO_OK) env->SetDoubleArrayRegion(outQfrc, 0, nv, out.data());
    return status;
}

// -------- buffered CMC activation trajectory (ABI minor 8) -----------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_solveCmcTrajectory(
    JNIEnv* env, jobject, jlong handle, jint nframes, jint nq, jint nv, jdoubleArray qposFrames,
    jlongArray timestampsNs, jdoubleArray qvelFrames, jdoubleArray qaccFrames,
    jintArray subMovements, jint segmentationMode, jint smoothingWindow, jint polynomialOrder,
    jdouble kp, jdouble kv, jdoubleArray activationWeights, jbyteArray constrainedDofs,
    jdouble coContractionPrior, jint activationSubsteps, jint minSegmentFrames,
    jdouble speedMinimaThreshold, jdoubleArray outActivation, jlongArray outFrameTimeNs,
    jdoubleArray outTrackingResidual, jlongArray outDiagLong, jdoubleArray outDiagDouble) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || nframes < 0 || nq < 0 || nv < 0 || !qposFrames || !timestampsNs || !outActivation ||
        !outFrameTimeNs || !outDiagLong || !outDiagDouble)
        return BIO_ERR_INVALID_ARGUMENT;
    const int64_t qpos_count = static_cast<int64_t>(nframes) * nq;
    const int64_t state_count = static_cast<int64_t>(nframes) * nv;
    if (qpos_count != env->GetArrayLength(qposFrames) ||
        nframes != env->GetArrayLength(timestampsNs) ||
        (qvelFrames && state_count != env->GetArrayLength(qvelFrames)) ||
        (qaccFrames && state_count != env->GetArrayLength(qaccFrames)) ||
        nframes != env->GetArrayLength(outFrameTimeNs) ||
        (outTrackingResidual && nframes != env->GetArrayLength(outTrackingResidual)) ||
        env->GetArrayLength(outDiagLong) < 10 || env->GetArrayLength(outDiagDouble) < 1)
        return BIO_ERR_INVALID_ARGUMENT;
    const jsize pair_values = subMovements ? env->GetArrayLength(subMovements) : 0;
    if ((pair_values % 2) != 0) return BIO_ERR_INVALID_ARGUMENT;

    std::vector<double> qpos(static_cast<size_t>(qpos_count));
    std::vector<jlong> times(static_cast<size_t>(nframes));
    env->GetDoubleArrayRegion(qposFrames, 0, static_cast<jsize>(qpos_count), qpos.data());
    env->GetLongArrayRegion(timestampsNs, 0, nframes, times.data());
    std::vector<double> qvel, qacc;
    if (qvelFrames) {
        qvel.resize(static_cast<size_t>(state_count));
        env->GetDoubleArrayRegion(qvelFrames, 0, static_cast<jsize>(state_count), qvel.data());
    }
    if (qaccFrames) {
        qacc.resize(static_cast<size_t>(state_count));
        env->GetDoubleArrayRegion(qaccFrames, 0, static_cast<jsize>(state_count), qacc.data());
    }

    std::vector<BioSubMovement> segments(static_cast<size_t>(pair_values / 2));
    if (pair_values > 0) {
        std::vector<jint> pairs(static_cast<size_t>(pair_values));
        env->GetIntArrayRegion(subMovements, 0, pair_values, pairs.data());
        for (jsize i = 0; i < pair_values / 2; ++i) {
            segments[static_cast<size_t>(i)].struct_size = sizeof(BioSubMovement);
            segments[static_cast<size_t>(i)].start_frame = static_cast<uint32_t>(pairs[2 * i]);
            segments[static_cast<size_t>(i)].end_frame = static_cast<uint32_t>(pairs[2 * i + 1]);
        }
    }

    const jsize out_count = env->GetArrayLength(outActivation);
    std::vector<double> activation(static_cast<size_t>(out_count), 0.0);
    std::vector<double> residual(static_cast<size_t>(nframes), 0.0);
    std::vector<int64_t> aligned_time(static_cast<size_t>(nframes), 0);

    std::vector<double> weights;
    if (activationWeights) {
        const jsize count = env->GetArrayLength(activationWeights);
        weights.resize(static_cast<size_t>(count));
        env->GetDoubleArrayRegion(activationWeights, 0, count, weights.data());
    }
    std::vector<uint8_t> constrained;
    if (constrainedDofs) {
        const jsize count = env->GetArrayLength(constrainedDofs);
        std::vector<jbyte> tmp(static_cast<size_t>(count));
        env->GetByteArrayRegion(constrainedDofs, 0, count, tmp.data());
        constrained.resize(static_cast<size_t>(count));
        for (jsize i = 0; i < count; ++i)
            constrained[static_cast<size_t>(i)] = static_cast<uint8_t>(tmp[static_cast<size_t>(i)]);
    }

    BioCmcTrajectoryInput input{};
    input.struct_size = sizeof(input);
    input.nframes = static_cast<uint32_t>(nframes);
    input.nq = static_cast<uint32_t>(nq);
    input.nv = static_cast<uint32_t>(nv);
    input.qpos_frames = qpos.data();
    input.timestamps_ns = reinterpret_cast<const int64_t*>(times.data());
    input.qvel_frames = qvel.empty() ? nullptr : qvel.data();
    input.qacc_frames = qacc.empty() ? nullptr : qacc.data();
    input.sub_movement_count = static_cast<uint32_t>(segments.size());
    input.sub_movements = segments.empty() ? nullptr : segments.data();

    BioCmcOptions options{};
    options.struct_size = sizeof(options);
    options.smoothing_window = static_cast<uint32_t>(smoothingWindow);
    options.polynomial_order = static_cast<uint32_t>(polynomialOrder);
    options.segmentation_mode = static_cast<uint32_t>(segmentationMode);
    options.kp = kp;
    options.kv = kv;
    options.activation_weights = weights.empty() ? nullptr : weights.data();
    options.activation_weights_len = static_cast<uint32_t>(weights.size());
    options.constrained_dofs = constrained.empty() ? nullptr : constrained.data();
    options.constrained_dofs_len = static_cast<uint32_t>(constrained.size());
    options.co_contraction_prior = coContractionPrior;
    options.activation_substeps = static_cast<uint32_t>(activationSubsteps);
    options.min_segment_frames = static_cast<uint32_t>(minSegmentFrames);
    options.speed_minima_threshold = speedMinimaThreshold;

    BioCmcDiagnostics diag{};
    diag.struct_size = sizeof(diag);
    const int status = bio_solve_cmc_trajectory(
        rt->h, &input, &options, activation.data(), static_cast<uint32_t>(out_count),
        outTrackingResidual ? residual.data() : nullptr,
        outTrackingResidual ? static_cast<uint32_t>(nframes) : 0, aligned_time.data(), &diag);
    if (status == BIO_OK || status == BIO_ERR_INFEASIBLE) {
        env->SetDoubleArrayRegion(outActivation, 0, out_count, activation.data());
        env->SetLongArrayRegion(outFrameTimeNs, 0, nframes,
                                reinterpret_cast<const jlong*>(aligned_time.data()));
        if (outTrackingResidual)
            env->SetDoubleArrayRegion(outTrackingResidual, 0, nframes, residual.data());
        const jlong longs[10] = {
            static_cast<jlong>(diag.frame_count),
            static_cast<jlong>(diag.actuator_count),
            static_cast<jlong>(diag.sub_movement_count),
            static_cast<jlong>(diag.infeasible_frame_count),
            static_cast<jlong>(diag.saturated_actuator_count),
            static_cast<jlong>(diag.analysis_lookahead_frames),
            static_cast<jlong>(diag.first_input_time_ns),
            static_cast<jlong>(diag.last_input_time_ns),
            static_cast<jlong>(diag.analysis_latency_ns),
            static_cast<jlong>(diag.model_generation),
        };
        env->SetLongArrayRegion(outDiagLong, 0, 10, longs);
        const jdouble doubles[1] = {diag.tracking_residual_rms};
        env->SetDoubleArrayRegion(outDiagDouble, 0, 1, doubles);
    }
    return status;
}

// -------- external kinematic fit (ABI minor 7) -----------------------------
// fitObservations builds a BioObservationBatch from parallel dependency-light
// arrays (no MediaPipe/vision types cross JNI), runs the native fit, and returns
// the OWNED candidate handle as a jlong (0 on error). Diagnostics + the proposed
// qpos are copied out into caller arrays; the candidate is later applied via
// applyFitCandidate and freed via fitCandidateDestroy.
//
// outDiagLong (>=10): [space, observationCount, matchedCount, rejectedCount,
//   iterations, clampedJointCount, converged, captureTimeNs, baseSimTimeNs,
//   modelGeneration]. outDiagDouble (>=3): [residualBefore, residualAfter,
//   maxAbsDq]. outQpos (nq): the candidate qpos (only written on success).
//   camera (>=11 or null): [fx, fy, cx, cy, qw, qx, qy, qz, tx, ty, tz].
JNIEXPORT jlong JNICALL Java_com_biomech_runtime_NativeBridge_fitObservations(
    JNIEnv* env, jobject, jlong handle, jint space, jlong captureTimeNs, jintArray targetTypes,
    jintArray targetIds, jfloatArray points, jfloatArray confidences, jdoubleArray camera,
    jint imageW, jint imageH, jint maxIter, jdouble damping, jdouble convergenceEps,
    jlongArray outDiagLong, jdoubleArray outDiagDouble, jdoubleArray outQpos, jintArray outStatus) {
    auto setStatus = [&](int s) {
        if (outStatus && env->GetArrayLength(outStatus) >= 1) {
            jint v = s;
            env->SetIntArrayRegion(outStatus, 0, 1, &v);
        }
    };
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !targetTypes || !targetIds || !points || !confidences) {
        setStatus(BIO_ERR_INVALID_ARGUMENT);
        return 0;
    }
    const jsize n = env->GetArrayLength(targetTypes);
    if (env->GetArrayLength(targetIds) != n || env->GetArrayLength(confidences) != n ||
        env->GetArrayLength(points) != n * 3) {
        setStatus(BIO_ERR_INVALID_ARGUMENT);
        return 0;
    }

    std::vector<jint> tt(n), ti(n);
    std::vector<jfloat> pts(static_cast<size_t>(n) * 3), conf(n);
    if (n > 0) {
        env->GetIntArrayRegion(targetTypes, 0, n, tt.data());
        env->GetIntArrayRegion(targetIds, 0, n, ti.data());
        env->GetFloatArrayRegion(points, 0, n * 3, pts.data());
        env->GetFloatArrayRegion(confidences, 0, n, conf.data());
    }

    std::vector<BioObservation> obs(static_cast<size_t>(n));
    for (jsize i = 0; i < n; ++i) {
        std::memset(&obs[i], 0, sizeof(BioObservation));
        obs[i].target_type = static_cast<uint32_t>(tt[i]);
        obs[i].target_id = static_cast<uint32_t>(ti[i]);
        obs[i].point[0] = pts[3 * i + 0];
        obs[i].point[1] = pts[3 * i + 1];
        obs[i].point[2] = pts[3 * i + 2];
        obs[i].confidence = conf[i];
    }

    BioCameraMetadata cam;
    bool have_cam = false;
    if (camera && env->GetArrayLength(camera) >= 11) {
        double c[11];
        env->GetDoubleArrayRegion(camera, 0, 11, c);
        std::memset(&cam, 0, sizeof(cam));
        cam.struct_size = sizeof(cam);
        cam.image_width = static_cast<uint32_t>(imageW);
        cam.image_height = static_cast<uint32_t>(imageH);
        cam.fx = c[0];
        cam.fy = c[1];
        cam.cx = c[2];
        cam.cy = c[3];
        cam.cam_from_world_quat[0] = c[4];
        cam.cam_from_world_quat[1] = c[5];
        cam.cam_from_world_quat[2] = c[6];
        cam.cam_from_world_quat[3] = c[7];
        cam.cam_from_world_pos[0] = c[8];
        cam.cam_from_world_pos[1] = c[9];
        cam.cam_from_world_pos[2] = c[10];
        have_cam = true;
    }

    BioObservationBatch batch;
    std::memset(&batch, 0, sizeof(batch));
    batch.struct_size = sizeof(batch);
    batch.space = static_cast<uint32_t>(space);
    batch.capture_time_ns = captureTimeNs;
    batch.observation_count = static_cast<uint32_t>(n);
    batch.observations = obs.data();
    batch.camera = have_cam ? &cam : nullptr;

    BioFitOptions opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.struct_size = sizeof(opts);
    opts.max_iterations = maxIter > 0 ? static_cast<uint32_t>(maxIter) : 0u;
    opts.damping = damping;
    opts.convergence_eps = convergenceEps;

    BioFitDiagnostics diag;
    std::memset(&diag, 0, sizeof(diag));
    diag.struct_size = sizeof(diag);
    BioFitCandidate* cand = nullptr;
    int status = bio_fit_observations(rt->h, &batch, &opts, &cand, &diag);
    setStatus(status);

    // Diagnostics are populated even on rejection; always copy them out.
    if (outDiagLong && env->GetArrayLength(outDiagLong) >= 10) {
        jlong d[10] = {static_cast<jlong>(diag.space),
                       static_cast<jlong>(diag.observation_count),
                       static_cast<jlong>(diag.matched_count),
                       static_cast<jlong>(diag.rejected_count),
                       static_cast<jlong>(diag.iterations),
                       static_cast<jlong>(diag.clamped_joint_count),
                       static_cast<jlong>(diag.converged),
                       diag.capture_time_ns,
                       diag.base_sim_time_ns,
                       static_cast<jlong>(diag.model_generation)};
        env->SetLongArrayRegion(outDiagLong, 0, 10, d);
    }
    if (outDiagDouble && env->GetArrayLength(outDiagDouble) >= 3) {
        double dd[3] = {diag.residual_rms_before, diag.residual_rms_after, diag.max_abs_dq};
        env->SetDoubleArrayRegion(outDiagDouble, 0, 3, dd);
    }
    if (cand && outQpos) {
        const jsize nq = env->GetArrayLength(outQpos);
        std::vector<double> qp(static_cast<size_t>(nq));
        if (bio_fit_candidate_get_qpos(cand, qp.data(), static_cast<uint32_t>(nq)) == BIO_OK)
            env->SetDoubleArrayRegion(outQpos, 0, nq, qp.data());
    }
    return reinterpret_cast<jlong>(cand);  // 0 when cand == nullptr
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_applyFitCandidate(
    JNIEnv*, jobject, jlong handle, jlong candidatePtr, jint jointLimitPolicy) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || candidatePtr == 0) return BIO_ERR_INVALID_ARGUMENT;
    return bio_apply_fit_candidate(rt->h, reinterpret_cast<BioFitCandidate*>(candidatePtr),
                                   static_cast<uint32_t>(jointLimitPolicy));
}

JNIEXPORT void JNICALL
Java_com_biomech_runtime_NativeBridge_fitCandidateDestroy(JNIEnv*, jobject, jlong candidatePtr) {
    bio_fit_candidate_destroy(reinterpret_cast<BioFitCandidate*>(candidatePtr));
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_reset(JNIEnv*, jobject, jlong handle,
                                                                   jboolean useKeyframe,
                                                                   jint keyframeIndex,
                                                                   jboolean start,
                                                                   jboolean clearCounters) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    BioResetOptions o;
    std::memset(&o, 0, sizeof(o));
    o.struct_size = sizeof(BioResetOptions);
    o.use_keyframe = useKeyframe ? 1u : 0u;
    o.keyframe_index = static_cast<uint32_t>(keyframeIndex);
    o.start = start ? 1u : 0u;
    o.clear_counters = clearCounters ? 1u : 0u;
    return bio_reset(rt->h, &o);
}

// -------- save / restore ----------------------------------------------------
JNIEXPORT jbyteArray JNICALL Java_com_biomech_runtime_NativeBridge_saveState(JNIEnv* env, jobject,
                                                                             jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) {
        throwBio(env, BIO_ERR_INVALID_ARGUMENT, "saveState");
        return nullptr;
    }
    BioSerializedState st;
    std::memset(&st, 0, sizeof(st));
    st.struct_size = sizeof(st);
    st.data = nullptr;
    st.size = 0;
    int status = bio_save_state(rt->h, &st);  // query size
    if (status != BIO_OK && status != BIO_ERR_SERIALIZE && st.size == 0) {
        throwBio(env, status, "saveState(size)");
        return nullptr;
    }
    std::vector<uint8_t> buf(st.size);
    st.data = buf.data();
    status = bio_save_state(rt->h, &st);
    if (status != BIO_OK) {
        throwBio(env, status, "saveState");
        return nullptr;
    }
    jbyteArray out = env->NewByteArray(static_cast<jsize>(st.size));
    env->SetByteArrayRegion(out, 0, static_cast<jsize>(st.size),
                            reinterpret_cast<const jbyte*>(buf.data()));
    return out;
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_restoreState(JNIEnv* env, jobject,
                                                                          jlong handle,
                                                                          jbyteArray blob) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !blob) return BIO_ERR_INVALID_ARGUMENT;
    const jsize n = env->GetArrayLength(blob);
    std::vector<uint8_t> buf(n);
    env->GetByteArrayRegion(blob, 0, n, reinterpret_cast<jbyte*>(buf.data()));
    BioSerializedState st;
    std::memset(&st, 0, sizeof(st));
    st.struct_size = sizeof(st);
    st.data = buf.data();
    st.size = static_cast<size_t>(n);
    return bio_restore_state(rt->h, &st);
}

// -------- recording ---------------------------------------------------------
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_startRecording(
    JNIEnv* env, jobject, jlong handle, jstring path, jboolean recordApplied) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt) return BIO_ERR_INVALID_ARGUMENT;
    if (rt->writer) rt->writer->finalize();

    // Build a self-describing header from the runtime manifest identity + channels.
    biomech::replay::RecordingHeader hdr;
    hdr.writer = "biomech_android 0.1.0";
    hdr.default_semantics = biomech::replay::FrameKind::Submitted;
    // Channel names/limits: parsed from the runtime manifest (activation_channels).
    // Minimal robust parse: rely on the manifest ordering the runtime already uses.
    // (Full channel metadata is available via manifestJson() on the Kotlin side; the
    // recorder stores names for identity checks.)
    auto w = std::make_unique<biomech::replay::RecordingWriter>();
    if (!w->open(jstr(env, path), hdr)) {
        LOGE("startRecording open failed: %s", w->error().c_str());
        return BIO_ERR_SERIALIZE;
    }
    rt->writer = std::move(w);
    rt->record_applied = recordApplied;
    return BIO_OK;
}

JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_stopRecording(JNIEnv*, jobject,
                                                                           jlong handle) {
    AndroidRuntime* rt = asRt(handle);
    if (!rt || !rt->writer) return BIO_ERR_NOT_RUNNING;
    bool ok = rt->writer->finalize();
    rt->writer.reset();
    return ok ? BIO_OK : BIO_ERR_SERIALIZE;
}

// ============================================================================
// Replay reader -- exposed as an independent native handle so the sample can
// drive lockstep/real-time replay while polling state each frame.
// ============================================================================
JNIEXPORT jlong JNICALL Java_com_biomech_runtime_NativeBridge_replayLoad(JNIEnv* env, jobject,
                                                                         jstring path) {
    auto reader = std::make_unique<biomech::replay::RecordingReader>();
    biomech::replay::ReadStatus rs = reader->load(jstr(env, path));
    // Even Truncated/CrcMismatch keep decoded frames; only hard errors return 0.
    using RS = biomech::replay::ReadStatus;
    if (rs == RS::FileNotFound || rs == RS::BadMagic || rs == RS::BadHeader ||
        rs == RS::UnsupportedSchema) {
        LOGE("replayLoad failed: %s", biomech::replay::read_status_string(rs));
        return 0;
    }
    return reinterpret_cast<jlong>(reader.release());
}

// info[0]=readStatus, [1]=channelCount, [2]=frameCount, [3]=footerPresent(0/1),
// [4]=Double.doubleToRawLongBits(activation_interval_s)
JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_replayInfo(JNIEnv* env, jobject,
                                                                           jlong replayHandle,
                                                                           jlongArray info) {
    auto* r = reinterpret_cast<biomech::replay::RecordingReader*>(replayHandle);
    if (!r) return nullptr;
    const auto& h = r->header();
    auto frames = r->frames();
    jlong buf[5];
    buf[0] = static_cast<jlong>(r->status());
    buf[1] = h.channel_count;
    buf[2] = static_cast<jlong>(frames.size());
    buf[3] = r->footer_present() ? 1 : 0;
    double iv = h.activation_interval_s;
    std::memcpy(&buf[4], &iv, sizeof(double));
    jsize cap = env->GetArrayLength(info);
    env->SetLongArrayRegion(info, 0, cap < 5 ? cap : 5, buf);
    return env->NewStringUTF(h.model_id.c_str());
}

// Copy frame `index` into meta[0]=sequence, meta[1]=source_time_ns and the
// excitation array. Returns channel_count, or negative on out-of-range.
JNIEXPORT jint JNICALL Java_com_biomech_runtime_NativeBridge_replayFrame(
    JNIEnv* env, jobject, jlong replayHandle, jint index, jlongArray meta, jfloatArray excitation) {
    auto* r = reinterpret_cast<biomech::replay::RecordingReader*>(replayHandle);
    if (!r) return -1;
    auto frames = r->frames();
    if (index < 0 || static_cast<size_t>(index) >= frames.size()) return -1;
    const auto& f = frames[index];
    jlong m[2] = {static_cast<jlong>(f.sequence), f.source_time_ns};
    env->SetLongArrayRegion(meta, 0, 2, m);
    setFloats(env, excitation, f.excitation.data(), static_cast<uint32_t>(f.excitation.size()));
    return static_cast<jint>(f.excitation.size());
}

JNIEXPORT void JNICALL Java_com_biomech_runtime_NativeBridge_replayClose(JNIEnv*, jobject,
                                                                         jlong replayHandle) {
    delete reinterpret_cast<biomech::replay::RecordingReader*>(replayHandle);
}

// ============================================================================
// Native self-test -- cross-compiled checks that need no MuJoCo model: the
// drift-free SubstepScheduler and a .bactr writer->reader round trip. Runs the
// same logic the desktop C++ unit tests cover, but on the arm64 device, so an
// instrumented test can assert the native math survived the cross-compile.
// Returns "OK" or "FAIL: <reason>".
// ============================================================================
JNIEXPORT jstring JNICALL Java_com_biomech_runtime_NativeBridge_selfTest(JNIEnv* env, jobject,
                                                                         jstring tmpDir) {
    std::string reason;

    // 1) Substep scheduler: 10 ms interval / 2 ms timestep => exactly 5 substeps,
    //    zero drift over many frames.
    {
        biomech::sim::SubstepScheduler s(0.010, 0.002);
        if (s.nominal_substeps() != 5 || !s.exact_ratio()) {
            reason = "scheduler nominal/exact wrong";
        } else {
            for (int i = 0; i < 1000; ++i) {
                if (s.steps_for_next_frame() != 5) {
                    reason = "scheduler step count != 5";
                    break;
                }
            }
            if (reason.empty() && (s.total_steps() != 5000 || std::abs(s.drift_s()) > 1e-9)) {
                reason = "scheduler drift nonzero";
            }
        }
    }
    // 2) Non-integer ratio stays bounded (3 ms timestep).
    if (reason.empty()) {
        biomech::sim::SubstepScheduler s(0.010, 0.003);
        for (int i = 0; i < 10000; ++i) s.steps_for_next_frame();
        if (std::abs(s.drift_s()) > 0.003) reason = "non-integer drift unbounded";
    }
    // 3) .bactr round trip.
    if (reason.empty()) {
        std::string dir = jstr(env, tmpDir);
        std::string path = dir + "/selftest.bactr";
        biomech::replay::RecordingHeader hdr;
        hdr.model_id = "selftest";
        hdr.channel_count = 3;
        hdr.activation_interval_s = 0.010;
        biomech::replay::RecordingWriter w;
        if (!w.open(path, hdr)) {
            reason = "writer open failed: " + w.error();
        } else {
            for (uint64_t i = 0; i < 50; ++i) {
                biomech::replay::FrameRecord fr;
                fr.sequence = i;
                fr.source_time_ns = static_cast<int64_t>(i) * 10'000'000;
                fr.excitation = {static_cast<float>(i) * 0.01f, 0.5f, 0.001f};
                w.write_frame(fr);
            }
            w.finalize();
            biomech::replay::RecordingReader r;
            auto st = r.load(path);
            if (st != biomech::replay::ReadStatus::Ok) {
                reason = std::string("reader status ") + biomech::replay::read_status_string(st);
            } else if (r.frames().size() != 50) {
                reason = "reader frame count mismatch";
            } else if (r.frames()[10].excitation[0] < 0.099f ||
                       r.frames()[10].excitation[0] > 0.101f) {
                reason = "reader excitation mismatch";
            }
        }
    }

    std::string out = reason.empty() ? "OK" : ("FAIL: " + reason);
    return env->NewStringUTF(out.c_str());
}

}  // extern "C"
