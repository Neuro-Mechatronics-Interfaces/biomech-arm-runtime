// Host-native worker used by biomech_mex. MATLAB and MuJoCo stay in separate
// processes because MATLAB's bundled C++ runtime is not compatible with the
// desktop MuJoCo DLL in every MATLAB installation.

#include "biomech/biomech_api.h"
#include "worker_protocol.hpp"

#include <cctype>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <io.h>
#include <map>
#include <string>
#include <vector>

using namespace biomech_matlab_protocol;

namespace {

struct WorkerInfo {
    uint64_t abi_version = 0;
    uint64_t capabilities = 0;
    uint64_t nq = 0, nv = 0, nu = 0, nsite = 0, nbody = 0;
    std::string manifest;
};

struct WorkerHandle {
    BioHandle* handle = nullptr;
    std::string model_path;
    WorkerInfo info;
};

bool read_exact(void* data, size_t bytes) {
    return bytes == 0 || static_cast<bool>(std::cin.read(static_cast<char*>(data), static_cast<std::streamsize>(bytes)));
}

void write_response(int32_t status, const std::vector<uint8_t>& payload) {
    const uint8_t protocol_version[] = {2, 0, 0, 0};
    const uint32_t bytes = static_cast<uint32_t>(payload.size());
    std::cout.write(reinterpret_cast<const char*>(&status), sizeof(status));
    std::cout.write(reinterpret_cast<const char*>(protocol_version), sizeof(protocol_version));
    std::cout.write(reinterpret_cast<const char*>(&bytes), sizeof(bytes));
    if (bytes) std::cout.write(reinterpret_cast<const char*>(payload.data()), bytes);
    std::cout.flush();
}

void append_u32_le(std::vector<uint8_t>& output, uint64_t value) {
    const uint8_t bytes[] = {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                             static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
    append_bytes(output, bytes, sizeof(bytes));
}

template <class T>
std::vector<T> read_array(const std::vector<uint8_t>& data, size_t& offset, uint32_t count) {
    const size_t bytes = sizeof(T) * static_cast<size_t>(count);
    if (count && bytes / sizeof(T) != count) throw std::runtime_error("array size overflow");
    if (offset + bytes > data.size()) throw std::runtime_error("truncated worker array");
    std::vector<T> values(count);
    if (bytes) std::memcpy(values.data(), data.data() + offset, bytes);
    offset += bytes;
    return values;
}

template <class T>
void append_array(std::vector<uint8_t>& output, const std::vector<T>& values) {
    append_bytes(output, values.data(), sizeof(T) * values.size());
}

void expect_end(const std::vector<uint8_t>& payload, size_t offset) {
    if (offset != payload.size()) throw std::runtime_error("unexpected worker message tail");
}

bool complete_json(const std::string& value) {
    const size_t end = value.find_last_not_of(" \t\r\n");
    return !value.empty() && value.front() == '{' && end != std::string::npos && value[end] == '}';
}

std::string package_manifest(const std::string& model_path) {
    size_t model_marker = model_path.rfind("\\model\\");
    if (model_marker == std::string::npos) model_marker = model_path.rfind("/model/");
    if (model_marker == std::string::npos) return {};
    const std::string filename = model_path.substr(0, model_marker) +
                                 (model_path[model_marker] == '\\'
                                      ? "\\manifest\\model_manifest.json"
                                      : "/manifest/model_manifest.json");
    std::ifstream input(filename, std::ios::binary);
    if (!input) return {};
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

std::string native_manifest(BioHandle* handle, const std::string& model_path, int& status) {
    // A packaged manifest is complete and belongs to the loaded model. Prefer it
    // before entering older desktop ABI implementations whose manifest query may
    // be truncated or have a shorter compatible struct tail.
    const std::string fallback = package_manifest(model_path);
    if (!fallback.empty()) {
        status = BIO_OK;
        return fallback;
    }
    size_t bytes = 0;
    status = bio_get_manifest(handle, nullptr, &bytes);
    if (status != BIO_ERR_MANIFEST_TRUNCATED && status != BIO_OK) return {};
    std::vector<char> text(bytes ? bytes : 1, '\0');
    status = bio_get_manifest(handle, text.data(), &bytes);
    std::string manifest = status == BIO_OK ? std::string(text.data()) : std::string();
    return manifest;
}

bool json_uint(const std::string& json, const char* key, uint64_t& value) {
    const std::string marker = std::string("\"") + key + "\"";
    const size_t found = json.find(marker);
    if (found == std::string::npos) return false;
    const size_t colon = json.find(':', found + marker.size());
    if (colon == std::string::npos) return false;
    size_t at = colon + 1;
    while (at < json.size() && std::isspace(static_cast<unsigned char>(json[at]))) ++at;
    char* end = nullptr;
    const unsigned long long parsed = std::strtoull(json.c_str() + at, &end, 10);
    if (end == json.c_str() + at || parsed > UINT32_MAX) return false;
    value = parsed;
    return true;
}

bool manifest_capability(const std::string& manifest, const char* name) {
    return manifest.find(std::string("\"") + name + "\"") != std::string::npos;
}

WorkerInfo build_info(BioHandle* handle, const std::string& model_path) {
    WorkerInfo info;
    info.abi_version = bio_abi_version();
    int status = BIO_OK;
    info.manifest = native_manifest(handle, model_path, status);
    if (status != BIO_OK || !complete_json(info.manifest)) return info;
    if (!json_uint(info.manifest, "nq", info.nq) || !json_uint(info.manifest, "nv", info.nv) ||
        !json_uint(info.manifest, "nu", info.nu) || !json_uint(info.manifest, "nsite", info.nsite) ||
        !json_uint(info.manifest, "nbody", info.nbody)) return info;
    const uint32_t minor = (info.abi_version >> 8) & 0xffu;
    info.capabilities = CapabilityGravity;
    if (minor >= 4) info.capabilities |= CapabilityInverseActivation;
    if (minor >= 5) info.capabilities |= CapabilityGeneralizedForce;
    if (minor >= 7 && manifest_capability(info.manifest, "kinematic_fit")) info.capabilities |= CapabilityKinematicFit;
    if (minor >= 10 && manifest_capability(info.manifest, "scratch_pose_evaluator")) info.capabilities |= CapabilityScratchPose;
    if (minor >= 8 && manifest_capability(info.manifest, "cmc_activation_trajectory")) info.capabilities |= CapabilityCmcTrajectory;
    return info;
}

bool supports(const WorkerHandle& entry, uint32_t capability) {
    return (entry.info.capabilities & capability) == capability;
}

void append_state(std::vector<uint8_t>& out, const BioStateFrame& sf) {
    append(out, sf.flags); append(out, sf.applied_sequence); append(out, sf.sim_time_s); append(out, sf.frame_index);
    const uint32_t counts[] = {sf.qpos_count, sf.qvel_count, sf.qacc_count, sf.ctrl_count, sf.act_count,
                               sf.actuator_force_count, sf.qfrc_actuator_count, sf.ten_length_count,
                               sf.ten_velocity_count, sf.site_pose_count, sf.body_pose_count};
    append_bytes(out, counts, sizeof(counts));
    append_bytes(out, sf.qpos, sizeof(double) * sf.qpos_count); append_bytes(out, sf.qvel, sizeof(double) * sf.qvel_count);
    append_bytes(out, sf.qacc, sizeof(double) * sf.qacc_count); append_bytes(out, sf.ctrl, sizeof(float) * sf.ctrl_count);
    append_bytes(out, sf.act, sizeof(double) * sf.act_count); append_bytes(out, sf.actuator_force, sizeof(double) * sf.actuator_force_count);
    append_bytes(out, sf.qfrc_actuator, sizeof(double) * sf.qfrc_actuator_count); append_bytes(out, sf.ten_length, sizeof(double) * sf.ten_length_count);
    append_bytes(out, sf.ten_velocity, sizeof(double) * sf.ten_velocity_count); append_bytes(out, sf.site_pose, sizeof(double) * sf.site_pose_count);
    append_bytes(out, sf.body_pose, sizeof(double) * sf.body_pose_count);
}

void append_fit_diagnostics(std::vector<uint8_t>& out, const BioFitDiagnostics& value) {
    append(out, value.space); append(out, value.observation_count); append(out, value.matched_count); append(out, value.rejected_count);
    append(out, value.iterations); append(out, value.clamped_joint_count); append(out, value.converged); append(out, value.residual_rms_before);
    append(out, value.residual_rms_after); append(out, value.max_abs_dq); append(out, value.capture_time_ns); append(out, value.base_sim_time_ns);
    append(out, value.model_generation);
}

void append_cmc_diagnostics(std::vector<uint8_t>& out, const BioCmcDiagnostics& value) {
    append(out, value.frame_count); append(out, value.actuator_count); append(out, value.sub_movement_count);
    append(out, value.infeasible_frame_count); append(out, value.saturated_actuator_count); append(out, value.analysis_lookahead_frames);
    append(out, value.tracking_residual_rms); append(out, value.first_input_time_ns); append(out, value.last_input_time_ns);
    append(out, value.analysis_latency_ns); append(out, value.model_generation);
}

bool product_fits(uint32_t first, uint32_t second, uint32_t& product) {
    const uint64_t total = static_cast<uint64_t>(first) * second;
    if (total > kMaxMessageBytes / sizeof(double) || total > UINT32_MAX) return false;
    product = static_cast<uint32_t>(total);
    return true;
}

}  // namespace

int main() {
    // stdio defaults to text mode on Windows.  This worker transports arbitrary
    // bytes, so text-mode LF translation would insert 0x0d before every 0x0a.
    // In particular, ABI 0.10.0 contains a 0x0a byte, shifting all following
    // capability dimensions by one byte on the MEX side.
    if (_setmode(_fileno(stdin), _O_BINARY) == -1 || _setmode(_fileno(stdout), _O_BINARY) == -1)
        return kStatusProtocolMismatch;

    std::map<uint64_t, WorkerHandle> handles;
    uint64_t next_id = 1;
    uint32_t version = 0, op_raw = 0, length = 0;
    while (read_exact(&version, sizeof(version)) && read_exact(&op_raw, sizeof(op_raw)) && read_exact(&length, sizeof(length))) {
        if (version != 2u) { write_response(kStatusProtocolMismatch, {}); break; }
        if (length > kMaxMessageBytes) { write_response(kStatusMessageTooLarge, {}); break; }
        std::vector<uint8_t> payload(length);
        if (!read_exact(payload.data(), payload.size())) break;
        try {
            const Op op = static_cast<Op>(op_raw);
            size_t at = 0;
            std::vector<uint8_t> response;
            if (op == Op::Abi) {
                // Handle-less ABI probe: the packed (major<<16)|(minor<<8)|patch
                // version is a build constant, so it is available before any model
                // is loaded. The MEX gateway uses this to advertise a real ABI
                // minor to its MATLAB wrapper at construction time.
                expect_end(payload, at);
                append_u32_le(response, static_cast<uint32_t>(bio_abi_version()));
                write_response(BIO_OK, response);
            } else if (op == Op::Load) {
                const uint8_t start = read<uint8_t>(payload, at);
                const std::string model = read_string(payload, at, payload.size() - at);
                BioConfig cfg{};
                cfg.struct_size = sizeof(cfg); cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR; cfg.model_xml_path = model.c_str();
                cfg.activation_interval_s = 0.010; cfg.clamp_policy = BIO_CLAMP_TO_RANGE; cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY; cfg.start_running = start ? 1u : 0u;
                int status = BIO_OK;
                BioHandle* h = bio_create(&cfg, &status);
                if (!h) { write_response(status, {}); continue; }
                const uint64_t id = next_id++;
                handles.emplace(id, WorkerHandle{h, model, build_info(h, model)});
                append(response, id); write_response(BIO_OK, response);
            } else if (op == Op::Manifest) {
                const uint64_t id = read<uint64_t>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!complete_json(it->second.info.manifest)) { write_response(kStatusUnsupportedCapability, {}); continue; }
                append_bytes(response, it->second.info.manifest.data(), it->second.info.manifest.size()); write_response(BIO_OK, response);
            } else if (op == Op::Capabilities) {
                const uint64_t id = read<uint64_t>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                const WorkerInfo& info = it->second.info;
                append_u32_le(response, info.abi_version); append_u32_le(response, info.capabilities);
                append_u32_le(response, info.nq); append_u32_le(response, info.nv);
                append_u32_le(response, info.nu); append_u32_le(response, info.nsite); append_u32_le(response, info.nbody); write_response(BIO_OK, response);
            } else if (op == Op::Submit) {
                const uint64_t id = read<uint64_t>(payload, at); const uint64_t sequence = read<uint64_t>(payload, at);
                const int64_t source_time = read<int64_t>(payload, at); const uint32_t count = read<uint32_t>(payload, at);
                const auto excitation = read_array<float>(payload, at, count); expect_end(payload, at);
                BioActivationFrame frame{};
                frame.sequence = sequence; frame.source_time_ns = source_time; frame.channel_count = count; frame.excitation = excitation.data();
                const auto it = handles.find(id);
                const int status = it == handles.end() ? BIO_ERR_INVALID_ARGUMENT : bio_submit_activation(it->second.handle, &frame);
                write_response(status, {});
            } else if (op == Op::Step) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t frames = read<uint32_t>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                write_response(it == handles.end() ? BIO_ERR_INVALID_ARGUMENT : bio_step_frame(it->second.handle, frames), {});
            } else if (op == Op::State) {
                const uint64_t id = read<uint64_t>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                BioStateFrame sf{}; sf.struct_size = sizeof(sf);
                const int status = bio_poll_state(it->second.handle, &sf);
                if (status == BIO_OK) append_state(response, sf);
                write_response(status, response);
            } else if (op == Op::SetGravity) {
                const uint64_t id = read<uint64_t>(payload, at); const auto gravity = read_array<double>(payload, at, 3); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityGravity)) { write_response(kStatusUnsupportedAbi, {}); continue; }
                write_response(bio_set_gravity(it->second.handle, gravity.data()), {});
            } else if (op == Op::InverseActivation) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t nq = read<uint32_t>(payload, at); const auto qpos = read_array<double>(payload, at, nq);
                const uint32_t qvel_count = read<uint32_t>(payload, at); const auto qvel = read_array<double>(payload, at, qvel_count);
                const uint32_t qacc_count = read<uint32_t>(payload, at); const auto qacc = read_array<double>(payload, at, qacc_count); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityInverseActivation)) { write_response(kStatusUnsupportedAbi, {}); continue; }
                // qvel/qacc are optional, but their absence does not change the
                // model's velocity dimension.  The C ABI always requires nv to
                // equal the model nv; passing qvel_count here made static solves
                // pass nv=0 and fail with BIO_ERR_INVALID_ARGUMENT.
                if ((qvel_count != 0 && qvel_count != it->second.info.nv) ||
                    (qacc_count != 0 && qacc_count != it->second.info.nv)) {
                    write_response(BIO_ERR_INVALID_ARGUMENT, {});
                    continue;
                }
                std::vector<double> activation(static_cast<size_t>(it->second.info.nu));
                const int status = bio_inverse_activation(
                    it->second.handle, qpos.data(), nq, qvel.empty() ? nullptr : qvel.data(),
                    qacc.empty() ? nullptr : qacc.data(), static_cast<uint32_t>(it->second.info.nv),
                    activation.data(), static_cast<uint32_t>(activation.size()));
                append(response, static_cast<uint32_t>(activation.size())); append_array(response, activation); write_response(status, response);
            } else if (op == Op::InverseActivationForJoints) {
                const uint64_t id = read<uint64_t>(payload, at); const uint8_t normalized = read<uint8_t>(payload, at); const uint32_t count = read<uint32_t>(payload, at);
                const auto joints = read_array<uint32_t>(payload, at, count); const auto values = read_array<double>(payload, at, count); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityInverseActivation)) { write_response(kStatusUnsupportedAbi, {}); continue; }
                std::vector<double> activation(static_cast<size_t>(it->second.info.nu));
                const int status = bio_inverse_activation_for_joints(it->second.handle, joints.data(), values.data(), count, normalized ? 1 : 0, activation.data(), static_cast<uint32_t>(activation.size()));
                append(response, static_cast<uint32_t>(activation.size())); append_array(response, activation); write_response(status, response);
            } else if (op == Op::SolveActivationForGeneralizedForce) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t nq = read<uint32_t>(payload, at); const auto qpos = read_array<double>(payload, at, nq);
                const uint32_t nv = read<uint32_t>(payload, at); const auto qfrc = read_array<double>(payload, at, nv); const uint32_t weight_count = read<uint32_t>(payload, at);
                const auto weights = read_array<double>(payload, at, weight_count); const uint32_t mask_count = read<uint32_t>(payload, at); const auto mask = read_array<uint8_t>(payload, at, mask_count); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityGeneralizedForce)) { write_response(kStatusUnsupportedAbi, {}); continue; }
                std::vector<double> activation(static_cast<size_t>(it->second.info.nu));
                const int status = bio_solve_activation_for_generalized_force(it->second.handle, qpos.data(), nq, qfrc.data(), nv, activation.data(), static_cast<uint32_t>(activation.size()), weights.empty() ? nullptr : weights.data(), mask.empty() ? nullptr : mask.data());
                append(response, static_cast<uint32_t>(activation.size())); append_array(response, activation); write_response(status, response);
            } else if (op == Op::FitObservations) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t space = read<uint32_t>(payload, at); const int64_t capture_time_ns = read<int64_t>(payload, at); const uint32_t count = read<uint32_t>(payload, at);
                std::vector<BioObservation> observations(count);
                for (auto& observation : observations) {
                    observation.target_type = read<uint32_t>(payload, at); observation.target_id = read<uint32_t>(payload, at);
                    const auto point = read_array<float>(payload, at, 3); std::memcpy(observation.point, point.data(), sizeof(observation.point)); observation.confidence = read<float>(payload, at);
                }
                const uint8_t has_camera = read<uint8_t>(payload, at); BioCameraMetadata camera{};
                if (has_camera) {
                    camera.struct_size = sizeof(camera); camera.image_width = read<uint32_t>(payload, at); camera.image_height = read<uint32_t>(payload, at);
                    camera.fx = read<double>(payload, at); camera.fy = read<double>(payload, at); camera.cx = read<double>(payload, at); camera.cy = read<double>(payload, at);
                    const auto quat = read_array<double>(payload, at, 4); const auto position = read_array<double>(payload, at, 3);
                    std::memcpy(camera.cam_from_world_quat, quat.data(), sizeof(camera.cam_from_world_quat)); std::memcpy(camera.cam_from_world_pos, position.data(), sizeof(camera.cam_from_world_pos));
                }
                BioFitOptions options{}; options.struct_size = sizeof(options); options.max_iterations = read<uint32_t>(payload, at); options.damping = read<double>(payload, at); options.convergence_eps = read<double>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityKinematicFit)) { write_response(kStatusUnsupportedCapability, {}); continue; }
                BioObservationBatch batch{}; batch.struct_size = sizeof(batch); batch.space = space; batch.capture_time_ns = capture_time_ns; batch.observation_count = count; batch.observations = observations.data(); batch.camera = has_camera ? &camera : nullptr;
                BioFitDiagnostics diagnostics{}; diagnostics.struct_size = sizeof(diagnostics); BioFitCandidate* candidate = nullptr;
                int status = bio_fit_observations(it->second.handle, &batch, &options, &candidate, &diagnostics);
                if (candidate) {
                    std::vector<double> qpos(static_cast<size_t>(it->second.info.nq));
                    if (status == BIO_OK) status = bio_fit_candidate_get_qpos(candidate, qpos.data(), static_cast<uint32_t>(qpos.size()));
                    if (status == BIO_OK) status = bio_fit_candidate_get_diagnostics(candidate, &diagnostics);
                    bio_fit_candidate_destroy(candidate);
                    if (status == BIO_OK) { append(response, static_cast<uint32_t>(qpos.size())); append_array(response, qpos); }
                }
                append_fit_diagnostics(response, diagnostics); write_response(status, response);
            } else if (op == Op::EvaluatePose) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t nq = read<uint32_t>(payload, at); const auto qpos = read_array<double>(payload, at, nq); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityScratchPose)) { write_response(kStatusUnsupportedCapability, {}); continue; }
                const uint64_t site_total = uint64_t(it->second.info.nsite) * 7, body_total = uint64_t(it->second.info.nbody) * 7;
                if (site_total > UINT32_MAX || body_total > UINT32_MAX) { write_response(kStatusMessageTooLarge, {}); continue; }
                std::vector<double> sites(static_cast<size_t>(site_total)), bodies(static_cast<size_t>(body_total));
                const int status = bio_evaluate_pose(it->second.handle, qpos.data(), nq, sites.data(), static_cast<uint32_t>(sites.size()), bodies.data(), static_cast<uint32_t>(bodies.size()));
                if (status == BIO_OK) { append(response, static_cast<uint32_t>(sites.size())); append_array(response, sites); append(response, static_cast<uint32_t>(bodies.size())); append_array(response, bodies); }
                write_response(status, response);
            } else if (op == Op::SolveCmcTrajectory) {
                const uint64_t id = read<uint64_t>(payload, at); const uint32_t nframes = read<uint32_t>(payload, at); const uint32_t nq = read<uint32_t>(payload, at); const uint32_t nv = read<uint32_t>(payload, at); uint32_t qpos_count = 0;
                if (!product_fits(nframes, nq, qpos_count)) throw std::runtime_error("CMC qpos dimensions too large");
                const auto qpos = read_array<double>(payload, at, qpos_count); const auto timestamps = read_array<int64_t>(payload, at, nframes); const uint8_t has_qvel = read<uint8_t>(payload, at); uint32_t qvel_count = 0;
                if (!product_fits(nframes, nv, qvel_count)) throw std::runtime_error("CMC qvel dimensions too large");
                const auto qvel = has_qvel ? read_array<double>(payload, at, qvel_count) : std::vector<double>{}; const uint8_t has_qacc = read<uint8_t>(payload, at); const auto qacc = has_qacc ? read_array<double>(payload, at, qvel_count) : std::vector<double>{};
                const uint32_t movement_count = read<uint32_t>(payload, at); std::vector<BioSubMovement> movements(movement_count);
                for (auto& movement : movements) { movement.struct_size = sizeof(movement); movement.start_frame = read<uint32_t>(payload, at); movement.end_frame = read<uint32_t>(payload, at); }
                BioCmcOptions options{}; options.struct_size = sizeof(options); options.smoothing_window = read<uint32_t>(payload, at); options.polynomial_order = read<uint32_t>(payload, at); options.segmentation_mode = read<uint32_t>(payload, at); options.kp = read<double>(payload, at); options.kv = read<double>(payload, at);
                const uint32_t weights_count = read<uint32_t>(payload, at); const auto weights = read_array<double>(payload, at, weights_count); const uint32_t mask_count = read<uint32_t>(payload, at); const auto mask = read_array<uint8_t>(payload, at, mask_count); options.co_contraction_prior = read<double>(payload, at); options.activation_substeps = read<uint32_t>(payload, at); options.min_segment_frames = read<uint32_t>(payload, at); options.speed_minima_threshold = read<double>(payload, at); expect_end(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                if (!supports(it->second, CapabilityCmcTrajectory)) { write_response(kStatusUnsupportedCapability, {}); continue; }
                uint32_t activation_count = 0;
                if (!product_fits(nframes, static_cast<uint32_t>(it->second.info.nu), activation_count)) { write_response(kStatusMessageTooLarge, {}); continue; }
                options.activation_weights = weights.empty() ? nullptr : weights.data(); options.activation_weights_len = weights_count; options.constrained_dofs = mask.empty() ? nullptr : mask.data(); options.constrained_dofs_len = mask_count;
                BioCmcTrajectoryInput input{}; input.struct_size = sizeof(input); input.nframes = nframes; input.nq = nq; input.nv = nv; input.qpos_frames = qpos.data(); input.timestamps_ns = timestamps.data(); input.qvel_frames = qvel.empty() ? nullptr : qvel.data(); input.qacc_frames = qacc.empty() ? nullptr : qacc.data(); input.sub_movement_count = movement_count; input.sub_movements = movements.empty() ? nullptr : movements.data();
                std::vector<double> activation(activation_count), residual(nframes); std::vector<int64_t> output_times(nframes); BioCmcDiagnostics diagnostics{}; diagnostics.struct_size = sizeof(diagnostics);
                const int status = bio_solve_cmc_trajectory(it->second.handle, &input, &options, activation.data(), activation_count, residual.data(), nframes, output_times.data(), &diagnostics);
                if (status == BIO_OK || status == BIO_ERR_INFEASIBLE) { append(response, nframes); append(response, static_cast<uint32_t>(it->second.info.nu)); append_array(response, activation); append_array(response, residual); append_array(response, output_times); append_cmc_diagnostics(response, diagnostics); }
                write_response(status, response);
            } else if (op == Op::Destroy) {
                const uint64_t id = read<uint64_t>(payload, at); expect_end(payload, at); const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                BioHandle* handle = it->second.handle; handles.erase(it); write_response(BIO_OK, {}); bio_destroy(handle);
            } else if (op == Op::Shutdown) {
                expect_end(payload, at); write_response(BIO_OK, {}); break;
            } else {
                write_response(BIO_ERR_INVALID_ARGUMENT, {});
            }
        } catch (const std::exception&) {
            write_response(BIO_ERR_INVALID_ARGUMENT, {});
        }
    }
    for (const auto& [id, entry] : handles) bio_destroy(entry.handle);
    return 0;
}
