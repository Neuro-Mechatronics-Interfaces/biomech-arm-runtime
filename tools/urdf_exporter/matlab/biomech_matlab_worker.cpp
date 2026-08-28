// Host-native worker used by biomech_mex. MATLAB and MuJoCo stay in separate
// processes because MATLAB's bundled C++ runtime is not compatible with the
// desktop MuJoCo DLL in every MATLAB installation.

#include "biomech/biomech_api.h"
#include "worker_protocol.hpp"

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace biomech_matlab_protocol;

namespace {

struct WorkerHandle {
    BioHandle* handle = nullptr;
    std::string model_path;
};

bool read_exact(void* data, size_t bytes) {
    return bytes == 0 || static_cast<bool>(std::cin.read(static_cast<char*>(data), static_cast<std::streamsize>(bytes)));
}

void write_response(int32_t status, const std::vector<uint8_t>& payload) {
    const uint32_t bytes = static_cast<uint32_t>(payload.size());
    std::cout.write(reinterpret_cast<const char*>(&status), sizeof(status));
    std::cout.write(reinterpret_cast<const char*>(&bytes), sizeof(bytes));
    if (bytes) std::cout.write(reinterpret_cast<const char*>(payload.data()), bytes);
    std::cout.flush();
}

void append_state(std::vector<uint8_t>& out, const BioStateFrame& sf) {
    append(out, sf.flags); append(out, sf.applied_sequence); append(out, sf.sim_time_s); append(out, sf.frame_index);
    const uint32_t counts[] = {sf.qpos_count, sf.qvel_count, sf.qacc_count, sf.ctrl_count, sf.act_count,
                               sf.actuator_force_count, sf.qfrc_actuator_count, sf.ten_length_count,
                               sf.ten_velocity_count, sf.site_pose_count, sf.body_pose_count};
    append_bytes(out, counts, sizeof(counts));
    append_bytes(out, sf.qpos, sizeof(double) * sf.qpos_count);
    append_bytes(out, sf.qvel, sizeof(double) * sf.qvel_count);
    append_bytes(out, sf.qacc, sizeof(double) * sf.qacc_count);
    append_bytes(out, sf.ctrl, sizeof(float) * sf.ctrl_count);
    append_bytes(out, sf.act, sizeof(double) * sf.act_count);
    append_bytes(out, sf.actuator_force, sizeof(double) * sf.actuator_force_count);
    append_bytes(out, sf.qfrc_actuator, sizeof(double) * sf.qfrc_actuator_count);
    append_bytes(out, sf.ten_length, sizeof(double) * sf.ten_length_count);
    append_bytes(out, sf.ten_velocity, sizeof(double) * sf.ten_velocity_count);
    append_bytes(out, sf.site_pose, sizeof(double) * sf.site_pose_count);
    append_bytes(out, sf.body_pose, sizeof(double) * sf.body_pose_count);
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

}  // namespace

int main() {
    std::map<uint64_t, WorkerHandle> handles;
    uint64_t next_id = 1;
    uint32_t op_raw = 0;
    uint32_t length = 0;
    while (read_exact(&op_raw, sizeof(op_raw)) && read_exact(&length, sizeof(length))) {
        std::vector<uint8_t> payload(length);
        if (!read_exact(payload.data(), payload.size())) break;
        try {
            const Op op = static_cast<Op>(op_raw);
            size_t at = 0;
            std::vector<uint8_t> response;
            if (op == Op::Load) {
                const uint8_t start = read<uint8_t>(payload, at);
                const std::string model = read_string(payload, at, payload.size() - at);
                BioConfig cfg{};
                cfg.struct_size = sizeof(cfg);
                cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
                cfg.model_xml_path = model.c_str();
                cfg.activation_interval_s = 0.010;
                cfg.clamp_policy = BIO_CLAMP_TO_RANGE;
                cfg.missing_input_policy = BIO_MISSING_HOLD_THEN_DECAY;
                cfg.start_running = start ? 1u : 0u;
                int status = BIO_OK;
                BioHandle* h = bio_create(&cfg, &status);
                if (!h) { write_response(status, {}); continue; }
                const uint64_t id = next_id++;
                handles.emplace(id, WorkerHandle{h, model});
                append(response, id);
                write_response(BIO_OK, response);
            } else if (op == Op::Manifest) {
                const uint64_t id = read<uint64_t>(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                size_t bytes = 0;
                int status = bio_get_manifest(it->second.handle, nullptr, &bytes);
                if (status != BIO_ERR_MANIFEST_TRUNCATED && status != BIO_OK) { write_response(status, {}); continue; }
                std::vector<char> text(bytes ? bytes : 1, '\0');
                status = bio_get_manifest(it->second.handle, text.data(), &bytes);
                std::string manifest = status == BIO_OK ? std::string(text.data()) : std::string();
                // Some existing desktop runtime builds expose a manifest string
                // truncated at an internal boundary. A packaged manifest is
                // generated from the same compiled model and is complete; use it
                // only when the ABI response is visibly malformed.
                const std::string fallback = package_manifest(it->second.model_path);
                if (!fallback.empty()) manifest = fallback;
                if (status == BIO_OK && complete_json(manifest)) append_bytes(response, manifest.data(), manifest.size());
                write_response(status, response);
            } else if (op == Op::Submit) {
                const uint64_t id = read<uint64_t>(payload, at);
                const uint64_t sequence = read<uint64_t>(payload, at);
                const int64_t source_time = read<int64_t>(payload, at);
                const uint32_t count = read<uint32_t>(payload, at);
                if (at + sizeof(float) * count > payload.size()) throw std::runtime_error("truncated excitation");
                BioActivationFrame frame{};
                frame.sequence = sequence; frame.source_time_ns = source_time; frame.channel_count = count;
                frame.excitation = reinterpret_cast<const float*>(payload.data() + at);
                const auto it = handles.find(id);
                const int status = it == handles.end() ? BIO_ERR_INVALID_ARGUMENT : bio_submit_activation(it->second.handle, &frame);
                write_response(status, {});
            } else if (op == Op::Step) {
                const uint64_t id = read<uint64_t>(payload, at);
                const uint32_t frames = read<uint32_t>(payload, at);
                const auto it = handles.find(id);
                const int status = it == handles.end() ? BIO_ERR_INVALID_ARGUMENT : bio_step_frame(it->second.handle, frames);
                write_response(status, {});
            } else if (op == Op::State) {
                const uint64_t id = read<uint64_t>(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                BioStateFrame sf{}; sf.struct_size = sizeof(sf);
                const int status = bio_poll_state(it->second.handle, &sf);
                if (status == BIO_OK) append_state(response, sf);
                write_response(status, response);
            } else if (op == Op::Destroy) {
                const uint64_t id = read<uint64_t>(payload, at);
                const auto it = handles.find(id);
                if (it == handles.end()) { write_response(BIO_ERR_INVALID_ARGUMENT, {}); continue; }
                // Acknowledge before teardown. MATLAB must not remain blocked on
                // a native library destructor; the worker then finishes releasing
                // the handle before accepting the next request.
                BioHandle* handle = it->second.handle;
                handles.erase(it);
                write_response(BIO_OK, {});
                bio_destroy(handle);
            } else if (op == Op::Shutdown) {
                write_response(BIO_OK, {});
                break;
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
