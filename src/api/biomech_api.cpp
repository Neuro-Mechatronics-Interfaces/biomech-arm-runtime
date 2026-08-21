// biomech_api.cpp -- the exported C ABI. Thin, exception-safe wrappers over
// biomech::runtime::Runtime. No MuJoCo or C++ types cross this boundary.
#include "biomech/biomech_api.h"

#include <cstring>
#include <new>
#include <string>

#include "runtime/fit_candidate.hpp"
#include "runtime/runtime.hpp"

using biomech::runtime::Runtime;

// The opaque handle simply owns a Runtime.
struct BioHandle {
    std::unique_ptr<Runtime> rt;
};

extern "C" {

BIOMECH_API uint32_t bio_abi_version(void) {
    return (uint32_t(BIOMECH_ABI_VERSION_MAJOR) << 16) |
           (uint32_t(BIOMECH_ABI_VERSION_MINOR) << 8) | uint32_t(BIOMECH_ABI_VERSION_PATCH);
}

BIOMECH_API const char* bio_build_string(void) {
    static const std::string s =
        std::string("biomech ") + std::to_string(BIOMECH_ABI_VERSION_MAJOR) + "." +
        std::to_string(BIOMECH_ABI_VERSION_MINOR) + "." + std::to_string(BIOMECH_ABI_VERSION_PATCH);
    return s.c_str();
}

BIOMECH_API const char* bio_status_string(int status) {
    switch (status) {
        case BIO_OK:
            return "ok";
        case BIO_ERR_INVALID_ARGUMENT:
            return "invalid argument";
        case BIO_ERR_ABI_MISMATCH:
            return "ABI major version mismatch";
        case BIO_ERR_MODEL_LOAD:
            return "model load/compile failed";
        case BIO_ERR_MANIFEST_TRUNCATED:
            return "manifest buffer too small";
        case BIO_ERR_CHANNEL_MISMATCH:
            return "activation channel count mismatch";
        case BIO_ERR_STALE_FRAME:
            return "stale/out-of-order/rejected frame";
        case BIO_ERR_NO_STATE:
            return "no state produced yet";
        case BIO_ERR_SERIALIZE:
            return "serialize/restore failed";
        case BIO_ERR_NUMERICAL:
            return "numerical/invalid state";
        case BIO_ERR_NOT_RUNNING:
            return "runtime not running";
        case BIO_ERR_INFEASIBLE:
            return "inverse target infeasible (best-effort result written)";
        default:
            return "internal error";
    }
}

BIOMECH_API BioHandle* bio_create(const BioConfig* config, int* out_status) {
    if (out_status) *out_status = BIO_ERR_INVALID_ARGUMENT;
    if (!config) return nullptr;
    if (config->abi_version_major != BIOMECH_ABI_VERSION_MAJOR) {
        if (out_status) *out_status = BIO_ERR_ABI_MISMATCH;
        return nullptr;
    }
    if ((config->model_xml_path == nullptr) == (config->model_mjb_path == nullptr)) {
        return nullptr;  // need exactly one
    }

    try {
        int status = BIO_OK;
        auto rt = Runtime::create(*config, &status);
        if (!rt) {
            if (out_status) *out_status = status;
            return nullptr;
        }
        auto* h = new BioHandle{std::move(rt)};
        if (out_status) *out_status = BIO_OK;
        return h;
    } catch (const std::bad_alloc&) {
        if (out_status) *out_status = BIO_ERR_INTERNAL;
        return nullptr;
    } catch (...) {
        if (out_status) *out_status = BIO_ERR_INTERNAL;
        return nullptr;
    }
}

BIOMECH_API int bio_get_manifest(BioHandle* h, char* buffer, size_t* size) {
    if (!h || !size) return BIO_ERR_INVALID_ARGUMENT;
    const std::string& m = h->rt->manifest_json();
    const size_t needed = m.size() + 1;  // include NUL
    if (!buffer) {
        *size = needed;
        return BIO_OK;
    }
    if (*size < needed) {
        *size = needed;
        return BIO_ERR_MANIFEST_TRUNCATED;
    }
    std::memcpy(buffer, m.data(), m.size());
    buffer[m.size()] = '\0';
    *size = needed;
    return BIO_OK;
}

BIOMECH_API int bio_submit_activation(BioHandle* h, const BioActivationFrame* frame) {
    if (!h || !frame) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->submit_activation(*frame);
}

BIOMECH_API int bio_poll_state(BioHandle* h, BioStateFrame* frame) {
    if (!h || !frame) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->poll_state(*frame);
}

BIOMECH_API int bio_reset(BioHandle* h, const BioResetOptions* options) {
    if (!h) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->reset(options);
}

BIOMECH_API int bio_save_state(BioHandle* h, BioSerializedState* state) {
    if (!h || !state) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->save_state(*state);
}

BIOMECH_API int bio_restore_state(BioHandle* h, const BioSerializedState* state) {
    if (!h || !state) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->restore_state(*state);
}

BIOMECH_API int bio_step_frame(BioHandle* h, uint32_t frames) {
    if (!h) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->step_frames(frames);
}

BIOMECH_API int bio_set_mocap_pose(BioHandle* h, uint32_t mocap_index, const double pos[3],
                                   const double quat_wxyz[4]) {
    if (!h || !pos || !quat_wxyz) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->set_mocap_pose(mocap_index, pos, quat_wxyz);
}

BIOMECH_API int bio_set_body_wrench(BioHandle* h, uint32_t body_index, const double force[3],
                                    const double torque[3]) {
    if (!h || !force || !torque) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->set_body_wrench(body_index, force, torque);
}

BIOMECH_API int bio_set_gravity(BioHandle* h, const double gravity[3]) {
    if (!h || !gravity) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->set_gravity(gravity);
}

BIOMECH_API int bio_submit_fusimotor(BioHandle* h, const float* gamma, uint32_t count) {
    if (!h || !gamma) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->submit_fusimotor(gamma, count);
}

BIOMECH_API int bio_inverse_activation(BioHandle* h, const double* qpos, uint32_t nq,
                                       const double* qvel, const double* qacc, uint32_t nv,
                                       double* out_activation, uint32_t nu) {
    if (!h || !qpos || !out_activation) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->inverse_activation(qpos, nq, qvel, qacc, nv, out_activation, nu);
}

BIOMECH_API int bio_inverse_activation_for_joints(BioHandle* h, const uint32_t* joint_index,
                                                  const double* value, uint32_t count,
                                                  int normalized, double* out_activation,
                                                  uint32_t nu) {
    if (!h || !out_activation) return BIO_ERR_INVALID_ARGUMENT;
    if (count > 0 && (!joint_index || !value)) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->inverse_activation_for_joints(joint_index, value, count, normalized,
                                                out_activation, nu);
}

BIOMECH_API int bio_solve_activation_for_generalized_force(BioHandle* h, const double* qpos,
                                                           uint32_t nq, const double* qfrc,
                                                           uint32_t nv, double* out_activation,
                                                           uint32_t nu,
                                                           const double* activation_weights,
                                                           const uint8_t* constrained_dofs) {
    if (!h || !qpos || !qfrc || !out_activation) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->solve_activation_for_generalized_force(qpos, nq, qfrc, nv, out_activation, nu,
                                                         activation_weights, constrained_dofs);
}

BIOMECH_API int bio_bias_force(BioHandle* h, const double* qpos, uint32_t nq, double* out_qfrc,
                               uint32_t nv) {
    if (!h || !qpos || !out_qfrc) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->bias_force(qpos, nq, out_qfrc, nv);
}

BIOMECH_API int bio_solve_cmc_trajectory(BioHandle* h, const BioCmcTrajectoryInput* input,
                                         const BioCmcOptions* options, double* out_activation,
                                         uint32_t out_activation_len, double* out_tracking_residual,
                                         uint32_t out_tracking_residual_len,
                                         int64_t* out_frame_time_ns,
                                         BioCmcDiagnostics* diagnostics) {
    if (!h) return BIO_ERR_INVALID_ARGUMENT;
    try {
        return h->rt->solve_cmc_trajectory(input, options, out_activation, out_activation_len,
                                           out_tracking_residual, out_tracking_residual_len,
                                           out_frame_time_ns, diagnostics);
    } catch (...) {
        return BIO_ERR_INTERNAL;
    }
}

BIOMECH_API int bio_get_mesh_geometry(BioHandle* h, BioMeshGeometry* out) {
    if (!h || !out) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->mesh_geometry(*out);
}

BIOMECH_API int bio_get_muscle_viz_geometry(BioHandle* h, BioMuscleVizGeometry* out) {
    if (!h || !out) return BIO_ERR_INVALID_ARGUMENT;
    return h->rt->muscle_viz_geometry(*out);
}

// --- External kinematic fit (ABI minor 7) ----------------------------------

BIOMECH_API int bio_fit_observations(BioHandle* h, const BioObservationBatch* batch,
                                     const BioFitOptions* options, BioFitCandidate** out_candidate,
                                     BioFitDiagnostics* out_diagnostics) {
    if (out_candidate) *out_candidate = nullptr;
    if (!h || !batch || !out_candidate) return BIO_ERR_INVALID_ARGUMENT;
    try {
        return h->rt->fit_observations(batch, options, out_candidate, out_diagnostics);
    } catch (...) {
        return BIO_ERR_INTERNAL;
    }
}

BIOMECH_API int bio_fit_candidate_get_qpos(const BioFitCandidate* candidate, double* out_qpos,
                                           uint32_t nq) {
    if (!candidate || !out_qpos) return BIO_ERR_INVALID_ARGUMENT;
    if (nq != static_cast<uint32_t>(candidate->qpos.size())) return BIO_ERR_INVALID_ARGUMENT;
    std::memcpy(out_qpos, candidate->qpos.data(), sizeof(double) * nq);
    return BIO_OK;
}

BIOMECH_API int bio_fit_candidate_get_diagnostics(const BioFitCandidate* candidate,
                                                  BioFitDiagnostics* out_diagnostics) {
    if (!candidate || !out_diagnostics) return BIO_ERR_INVALID_ARGUMENT;
    if (out_diagnostics->struct_size < sizeof(BioFitDiagnostics)) return BIO_ERR_INVALID_ARGUMENT;
    const uint32_t keep = out_diagnostics->struct_size;
    *out_diagnostics = candidate->diag;
    out_diagnostics->struct_size = keep;
    return BIO_OK;
}

BIOMECH_API int bio_apply_fit_candidate(BioHandle* h, BioFitCandidate* candidate,
                                        uint32_t joint_limit_policy) {
    if (!h || !candidate) return BIO_ERR_INVALID_ARGUMENT;
    try {
        return h->rt->apply_fit_candidate(candidate, joint_limit_policy);
    } catch (...) {
        return BIO_ERR_INTERNAL;
    }
}

BIOMECH_API void bio_fit_candidate_destroy(BioFitCandidate* candidate) {
    delete candidate;  // safe with NULL
}

// --- Scratch pose evaluation (ABI minor 10) -------------------------------

BIOMECH_API int bio_evaluate_pose(BioHandle* h, const double* qpos, uint32_t nq,
                                  double* out_site_pose, uint32_t site_pose_count,
                                  double* out_body_pose, uint32_t body_pose_count) {
    if (!h || !qpos) return BIO_ERR_INVALID_ARGUMENT;
    try {
        return h->rt->evaluate_pose(qpos, nq, out_site_pose, site_pose_count, out_body_pose,
                                    body_pose_count);
    } catch (...) {
        return BIO_ERR_INTERNAL;
    }
}

BIOMECH_API void bio_destroy(BioHandle* h) {
    delete h;  // ~Runtime stops and joins the sim thread
}

}  // extern "C"
