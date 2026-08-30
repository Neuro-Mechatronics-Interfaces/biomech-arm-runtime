// biomech_mex -- MATLAB gateway for the host-native worker process.
//
// The MEX file deliberately does not link MuJoCo or biomech.dll. It owns
// MATLAB values and a pipe to biomech_matlab_worker.exe; the worker owns the
// desktop C ABI and all MuJoCo objects in a separate process.

#include "mex.h"

#include "worker_protocol.hpp"

#include <windows.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace biomech_matlab_protocol;

namespace {

struct Worker {
    HANDLE process = nullptr;
    HANDLE input = nullptr;
    HANDLE output = nullptr;
};

Worker worker;
std::set<uint64_t> handles;
std::map<uint64_t, std::string> model_paths;
bool exit_registered = false;

[[noreturn]] void fail(const char* id, const std::string& message) {
    mexErrMsgIdAndTxt(id, "%s", message.c_str());
}

std::string text(const mxArray* value, const char* label) {
    if (!mxIsChar(value) && !mxIsClass(value, "string"))
        fail("biomech_mex:type", std::string(label) + " must be text");
    char* raw = mxArrayToUTF8String(value);
    if (!raw) fail("biomech_mex:text", std::string("could not read ") + label);
    std::string out(raw);
    mxFree(raw);
    return out;
}

uint64_t scalar_u64(const mxArray* value, const char* label) {
    if (!mxIsNumeric(value) || mxIsComplex(value) || mxGetNumberOfElements(value) != 1)
        fail("biomech_mex:scalar", std::string(label) + " must be a real scalar");
    const double x = mxGetScalar(value);
    if (x < 0.0 || x > 18446744073709551615.0)
        fail("biomech_mex:range", std::string(label) + " is out of range");
    return static_cast<uint64_t>(x);
}

int64_t scalar_i64(const mxArray* value, const char* label) {
    if (!mxIsNumeric(value) || mxIsComplex(value) || mxGetNumberOfElements(value) != 1)
        fail("biomech_mex:scalar", std::string(label) + " must be a real scalar");
    return static_cast<int64_t>(mxGetScalar(value));
}

void write_all(HANDLE pipe, const void* data, size_t bytes) {
    const auto* cursor = static_cast<const uint8_t*>(data);
    while (bytes) {
        const DWORD chunk = static_cast<DWORD>(bytes > (1u << 20) ? (1u << 20) : bytes);
        DWORD written = 0;
        if (!WriteFile(pipe, cursor, chunk, &written, nullptr) || written != chunk)
            fail("biomech_mex:worker", "could not write to the MATLAB worker process");
        cursor += written;
        bytes -= written;
    }
}

void read_all(HANDLE pipe, void* data, size_t bytes) {
    auto* cursor = static_cast<uint8_t*>(data);
    while (bytes) {
        const DWORD chunk = static_cast<DWORD>(bytes > (1u << 20) ? (1u << 20) : bytes);
        DWORD received = 0;
        if (!ReadFile(pipe, cursor, chunk, &received, nullptr) || received == 0)
            fail("biomech_mex:worker", "the MATLAB worker process closed unexpectedly");
        cursor += received;
        bytes -= received;
    }
}

void close_worker_handles() {
    if (worker.input) { CloseHandle(worker.input); worker.input = nullptr; }
    if (worker.output) { CloseHandle(worker.output); worker.output = nullptr; }
    if (worker.process) { CloseHandle(worker.process); worker.process = nullptr; }
}

void ensure_worker(const std::string& requested_path) {
    if (worker.process) return;
    std::string path = requested_path;
    if (path.empty()) {
        const DWORD needed = GetEnvironmentVariableA("BIOMECH_MATLAB_WORKER", nullptr, 0);
        if (needed) {
            std::vector<char> value(needed, '\0');
            GetEnvironmentVariableA("BIOMECH_MATLAB_WORKER", value.data(), needed);
            path.assign(value.data());
        }
    }
    if (path.empty())
        fail("biomech_mex:worker", "Set BIOMECH_MATLAB_WORKER or pass the worker executable path to load.");

    SECURITY_ATTRIBUTES attributes{};
    attributes.nLength = sizeof(attributes);
    attributes.bInheritHandle = TRUE;
    HANDLE child_input = nullptr;
    HANDLE child_output = nullptr;
    if (!CreatePipe(&child_input, &worker.input, &attributes, 0) ||
        !CreatePipe(&worker.output, &child_output, &attributes, 0)) {
        close_worker_handles();
        if (child_input) CloseHandle(child_input);
        if (child_output) CloseHandle(child_output);
        fail("biomech_mex:worker", "could not create worker pipes");
    }
    SetHandleInformation(worker.input, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(worker.output, HANDLE_FLAG_INHERIT, 0);

    std::string command = "\"" + path + "\"";
    std::vector<char> command_line(command.begin(), command.end());
    command_line.push_back('\0');
    STARTUPINFOA startup{};
    startup.cb = sizeof(startup);
    startup.dwFlags = STARTF_USESTDHANDLES;
    startup.hStdInput = child_input;
    startup.hStdOutput = child_output;
    startup.hStdError = child_output;
    PROCESS_INFORMATION process_info{};
    if (!CreateProcessA(nullptr, command_line.data(), nullptr, nullptr, TRUE,
                        CREATE_NO_WINDOW, nullptr, nullptr, &startup, &process_info)) {
        CloseHandle(child_input);
        CloseHandle(child_output);
        close_worker_handles();
        fail("biomech_mex:worker", "could not start the MATLAB worker executable: " + path);
    }
    CloseHandle(child_input);
    CloseHandle(child_output);
    CloseHandle(process_info.hThread);
    worker.process = process_info.hProcess;
}

std::vector<uint8_t> request(Op op, const std::vector<uint8_t>& payload,
                             const std::string& requested_worker = {}, int32_t* out_status = nullptr) {
    ensure_worker(requested_worker);
    if (payload.size() > kMaxMessageBytes)
        fail("biomech_mex:range", "worker request exceeds the protocol message bound");
    const uint8_t version[] = {2, 0, 0, 0};
    const uint32_t raw_op = static_cast<uint32_t>(op);
    const uint32_t length = static_cast<uint32_t>(payload.size());
    write_all(worker.input, version, sizeof(version));
    write_all(worker.input, &raw_op, sizeof(raw_op));
    write_all(worker.input, &length, sizeof(length));
    write_all(worker.input, payload.data(), payload.size());
    int32_t status = 0;
    uint32_t response_version = 0;
    uint32_t response_length = 0;
    read_all(worker.output, &status, sizeof(status));
    read_all(worker.output, &response_version, sizeof(response_version));
    read_all(worker.output, &response_length, sizeof(response_length));
    if (response_version != 2u)
        fail("biomech_mex:protocol", "MATLAB worker protocol version does not match this MEX file");
    if (response_length > kMaxMessageBytes)
        fail("biomech_mex:worker", "MATLAB worker returned an oversized response");
    std::vector<uint8_t> response(response_length);
    read_all(worker.output, response.data(), response.size());
    if (out_status) *out_status = status;
    if (status != 0 && !out_status)
        fail("biomech_mex:worker_status", "worker operation failed with status " + std::to_string(status));
    return response;
}

void require_worker_status(int32_t status, const char* operation, bool allow_infeasible = false) {
    if (status == kNativeStatusOk || (allow_infeasible && status == kNativeStatusInfeasible)) return;
    if (status == kStatusProtocolMismatch)
        fail("biomech_mex:protocol", "MATLAB worker protocol mismatch during " + std::string(operation));
    if (status == kStatusUnsupportedAbi)
        fail("biomech_mex:unsupported_abi", "worker ABI does not support " + std::string(operation));
    if (status == kStatusUnsupportedCapability)
        fail("biomech_mex:unsupported_capability", "model manifest does not advertise " + std::string(operation));
    if (status == kStatusMessageTooLarge)
        fail("biomech_mex:range", "worker message exceeds its bounded control-plane limit");
    fail("biomech_mex:worker_status", "worker operation " + std::string(operation) + " failed with status " + std::to_string(status));
}

void cleanup() {
    if (worker.process) TerminateProcess(worker.process, 0);
    handles.clear();
    model_paths.clear();
    close_worker_handles();
}

uint64_t handle(const mxArray* value) {
    const uint64_t id = scalar_u64(value, "handle");
    if (!id || handles.find(id) == handles.end())
        fail("biomech_mex:handle", "unknown or closed handle");
    return id;
}

std::string package_manifest(const std::string& model_path) {
    size_t marker = model_path.rfind("\\model\\");
    char separator = '\\';
    if (marker == std::string::npos) {
        marker = model_path.rfind("/model/");
        separator = '/';
    }
    if (marker == std::string::npos) return {};
    const std::string filename = model_path.substr(0, marker) +
                                 (separator == '\\' ? "\\manifest\\model_manifest.json"
                                                     : "/manifest/model_manifest.json");
    std::ifstream input(filename, std::ios::binary);
    if (!input) return {};
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

mxArray* copy_double_array(const std::vector<uint8_t>& response, size_t& at, uint32_t count) {
    const size_t bytes = sizeof(double) * static_cast<size_t>(count);
    if (at + bytes > response.size()) fail("biomech_mex:worker", "truncated state response");
    mxArray* out = mxCreateDoubleMatrix(1, count, mxREAL);
    if (bytes) std::memcpy(mxGetDoubles(out), response.data() + at, bytes);
    at += bytes;
    return out;
}

std::vector<double> double_values(const mxArray* value, const char* label) {
    if (!mxIsDouble(value) || mxIsComplex(value))
        fail("biomech_mex:type", std::string(label) + " must be a real double array");
    const mwSize count = mxGetNumberOfElements(value);
    if (count > UINT32_MAX) fail("biomech_mex:range", std::string(label) + " is too large");
    const double* source = mxGetDoubles(value);
    return std::vector<double>(source, source + count);
}

std::vector<uint32_t> uint32_values(const mxArray* value, const char* label) {
    if (!mxIsDouble(value) || mxIsComplex(value))
        fail("biomech_mex:type", std::string(label) + " must be a real double array");
    const mwSize count = mxGetNumberOfElements(value);
    if (count > UINT32_MAX) fail("biomech_mex:range", std::string(label) + " is too large");
    std::vector<uint32_t> result(count);
    const double* source = mxGetDoubles(value);
    for (mwSize i = 0; i < count; ++i) {
        const double x = source[i];
        if (!std::isfinite(x) || x < 0 || x > UINT32_MAX || std::floor(x) != x)
            fail("biomech_mex:range", std::string(label) + " must contain uint32 values");
        result[i] = static_cast<uint32_t>(x);
    }
    return result;
}

std::vector<uint8_t> mask_values(const mxArray* value, const char* label) {
    const mwSize count = mxGetNumberOfElements(value);
    if (count > UINT32_MAX) fail("biomech_mex:range", std::string(label) + " is too large");
    std::vector<uint8_t> result(count);
    if (mxIsLogical(value)) {
        const mxLogical* source = mxGetLogicals(value);
        for (mwSize i = 0; i < count; ++i) result[i] = source[i] ? 1u : 0u;
        return result;
    }
    const auto numeric = uint32_values(value, label);
    for (mwSize i = 0; i < count; ++i) {
        if (numeric[i] > 1) fail("biomech_mex:range", std::string(label) + " must contain 0 or 1");
        result[i] = static_cast<uint8_t>(numeric[i]);
    }
    return result;
}

mxArray* activation_response(const std::vector<uint8_t>& response, size_t& at) {
    const uint32_t count = read<uint32_t>(response, at);
    return copy_double_array(response, at, count);
}

void set_status_output(int nlhs, mxArray* plhs[], int32_t status) {
    if (nlhs >= 2) plhs[1] = mxCreateDoubleScalar(status);
}

const mxArray* struct_field(const mxArray* value, const char* name, bool required = true) {
    if (!mxIsStruct(value) || mxGetNumberOfElements(value) != 1)
        fail("biomech_mex:type", "options and observations must be scalar structs");
    const mxArray* field = mxGetField(value, 0, name);
    if (!field && required) fail("biomech_mex:arguments", std::string("missing struct field: ") + name);
    return field;
}

double optional_scalar_field(const mxArray* value, const char* name, double fallback = 0.0) {
    const mxArray* field = struct_field(value, name, false);
    if (!field || mxIsEmpty(field)) return fallback;
    if (!mxIsDouble(field) || mxIsComplex(field) || mxGetNumberOfElements(field) != 1)
        fail("biomech_mex:type", std::string("struct field ") + name + " must be a real double scalar");
    return mxGetScalar(field);
}

mxArray* copy_float_array(const std::vector<uint8_t>& response, size_t& at, uint32_t count) {
    const size_t bytes = sizeof(float) * static_cast<size_t>(count);
    if (at + bytes > response.size()) fail("biomech_mex:worker", "truncated state response");
    mxArray* out = mxCreateDoubleMatrix(1, count, mxREAL);
    const auto* source = reinterpret_cast<const float*>(response.data() + at);
    double* destination = mxGetDoubles(out);
    for (uint32_t i = 0; i < count; ++i) destination[i] = source[i];
    at += bytes;
    return out;
}

mxArray* state(uint64_t id) {
    std::vector<uint8_t> payload;
    append(payload, id);
    const std::vector<uint8_t> response = request(Op::State, payload);
    size_t at = 0;
    const uint32_t flags = read<uint32_t>(response, at);
    const uint64_t applied_sequence = read<uint64_t>(response, at);
    const double sim_time_s = read<double>(response, at);
    const uint64_t frame_index = read<uint64_t>(response, at);
    uint32_t counts[11]{};
    for (auto& count : counts) count = read<uint32_t>(response, at);
    const char* fields[] = {"flags", "applied_sequence", "sim_time_s", "frame_index", "qpos",
                            "qvel", "qacc", "ctrl", "act", "actuator_force", "qfrc_actuator",
                            "ten_length", "ten_velocity", "site_pose", "body_pose"};
    mxArray* out = mxCreateStructMatrix(1, 1, sizeof(fields) / sizeof(fields[0]), fields);
    mxSetField(out, 0, "flags", mxCreateDoubleScalar(flags));
    mxSetField(out, 0, "applied_sequence", mxCreateDoubleScalar(static_cast<double>(applied_sequence)));
    mxSetField(out, 0, "sim_time_s", mxCreateDoubleScalar(sim_time_s));
    mxSetField(out, 0, "frame_index", mxCreateDoubleScalar(static_cast<double>(frame_index)));
    mxSetField(out, 0, "qpos", copy_double_array(response, at, counts[0]));
    mxSetField(out, 0, "qvel", copy_double_array(response, at, counts[1]));
    mxSetField(out, 0, "qacc", copy_double_array(response, at, counts[2]));
    mxSetField(out, 0, "ctrl", copy_float_array(response, at, counts[3]));
    mxSetField(out, 0, "act", copy_double_array(response, at, counts[4]));
    mxSetField(out, 0, "actuator_force", copy_double_array(response, at, counts[5]));
    mxSetField(out, 0, "qfrc_actuator", copy_double_array(response, at, counts[6]));
    mxSetField(out, 0, "ten_length", copy_double_array(response, at, counts[7]));
    mxSetField(out, 0, "ten_velocity", copy_double_array(response, at, counts[8]));
    // Reshape site_pose/body_pose to 7-by-nbody (pos[3] + quat[4] per body),
    // matching the evaluate_pose op so MuscleOverlay.bodyPoseMatrix receives the
    // shape it expects. The worker still sends nbody*7 flat doubles on the wire.
    mxArray* sites = copy_double_array(response, at, counts[9]);
    if (counts[9] % 7 == 0) { mxSetM(sites, 7); mxSetN(sites, counts[9] / 7); }
    mxSetField(out, 0, "site_pose", sites);
    mxArray* bodies = copy_double_array(response, at, counts[10]);
    if (counts[10] % 7 == 0) { mxSetM(bodies, 7); mxSetN(bodies, counts[10] / 7); }
    mxSetField(out, 0, "body_pose", bodies);
    return out;
}

void require_nrhs(int nrhs, int needed, const char* command) {
    if (nrhs < needed) fail("biomech_mex:arguments", std::string(command) + " has too few arguments");
}

}  // namespace

void mexFunction(int nlhs, mxArray* plhs[], int nrhs, const mxArray* prhs[]) {
    if (nrhs < 1) fail("biomech_mex:arguments", "a command is required");
    const std::string command = text(prhs[0], "command");
    if (!exit_registered) {
        mexAtExit(cleanup);
        exit_registered = true;
    }

    if (command == "version") {
        if (nlhs) plhs[0] = mxCreateString("worker-process");
        return;
    }

    if (command == "abi") {
        // Advertise the worker's built-in ABI to the MATLAB wrapper before the
        // first load. This spawns the worker (via ensure_worker) and reads the
        // packed (major<<16)|(minor<<8)|patch version, returning it split into a
        // {major, minor} struct. An optional worker-executable path lets the
        // caller probe the ABI before load even when BIOMECH_MATLAB_WORKER is not
        // set in the environment.
        const std::string worker_path = nrhs >= 2 ? text(prhs[1], "worker executable") : std::string();
        const std::vector<uint8_t> response = request(Op::Abi, {}, worker_path);
        size_t at = 0;
        const uint32_t abi_version = read<uint32_t>(response, at);
        const char* fields[] = {"major", "minor"};
        mxArray* out = mxCreateStructMatrix(1, 1, sizeof(fields) / sizeof(fields[0]), fields);
        mxSetField(out, 0, "major", mxCreateDoubleScalar((abi_version >> 16) & 0xffu));
        mxSetField(out, 0, "minor", mxCreateDoubleScalar((abi_version >> 8) & 0xffu));
        plhs[0] = out;
        return;
    }

    if (command == "load") {
        require_nrhs(nrhs, 2, "load");
        const std::string model = text(prhs[1], "model path");
        const bool start_running = nrhs >= 3 && mxIsLogicalScalarTrue(prhs[2]);
        const std::string worker_path = nrhs >= 4 ? text(prhs[3], "worker executable") : std::string();
        std::vector<uint8_t> payload;
        const uint8_t start = start_running ? 1u : 0u;
        append(payload, start);
        append_bytes(payload, model.data(), model.size());
        const std::vector<uint8_t> response = request(Op::Load, payload, worker_path);
        size_t at = 0;
        const uint64_t id = read<uint64_t>(response, at);
        handles.insert(id);
        model_paths[id] = model;
        plhs[0] = mxCreateNumericMatrix(1, 1, mxUINT64_CLASS, mxREAL);
        *static_cast<uint64_t*>(mxGetData(plhs[0])) = id;
        return;
    }

    if (command == "manifest") {
        require_nrhs(nrhs, 2, "manifest");
        const uint64_t id = handle(prhs[1]);
        const auto model = model_paths.find(id);
        if (model != model_paths.end()) {
            const std::string packaged = package_manifest(model->second);
            if (!packaged.empty()) {
                plhs[0] = mxCreateString(packaged.c_str());
                return;
            }
        }
        std::vector<uint8_t> payload;
        append(payload, id);
        const std::vector<uint8_t> response = request(Op::Manifest, payload);
        std::string manifest(reinterpret_cast<const char*>(response.data()), response.size());
        plhs[0] = mxCreateString(manifest.c_str());
        return;
    }

    if (command == "capabilities") {
        require_nrhs(nrhs, 2, "capabilities");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1]));
        const std::vector<uint8_t> response = request(Op::Capabilities, payload);
        size_t at = 0;
        const uint32_t abi_version = read<uint32_t>(response, at);
        const uint32_t flags = read<uint32_t>(response, at);
        const uint32_t nq = read<uint32_t>(response, at);
        const uint32_t nv = read<uint32_t>(response, at);
        const uint32_t nu = read<uint32_t>(response, at);
        const uint32_t nsite = read<uint32_t>(response, at);
        const uint32_t nbody = read<uint32_t>(response, at);
        const char* fields[] = {"abi_version", "abi_minor", "nq", "nv", "nu", "nsite", "nbody",
                                "set_gravity", "inverse_activation", "generalized_force",
                                "kinematic_fit", "evaluate_pose", "cmc_trajectory"};
        mxArray* out = mxCreateStructMatrix(1, 1, sizeof(fields) / sizeof(fields[0]), fields);
        mxSetField(out, 0, "abi_version", mxCreateDoubleScalar(abi_version));
        mxSetField(out, 0, "abi_minor", mxCreateDoubleScalar((abi_version >> 8) & 0xffu));
        mxSetField(out, 0, "nq", mxCreateDoubleScalar(nq));
        mxSetField(out, 0, "nv", mxCreateDoubleScalar(nv));
        mxSetField(out, 0, "nu", mxCreateDoubleScalar(nu));
        mxSetField(out, 0, "nsite", mxCreateDoubleScalar(nsite));
        mxSetField(out, 0, "nbody", mxCreateDoubleScalar(nbody));
        mxSetField(out, 0, "set_gravity", mxCreateLogicalScalar((flags & CapabilityGravity) != 0));
        mxSetField(out, 0, "inverse_activation", mxCreateLogicalScalar((flags & CapabilityInverseActivation) != 0));
        mxSetField(out, 0, "generalized_force", mxCreateLogicalScalar((flags & CapabilityGeneralizedForce) != 0));
        mxSetField(out, 0, "kinematic_fit", mxCreateLogicalScalar((flags & CapabilityKinematicFit) != 0));
        mxSetField(out, 0, "evaluate_pose", mxCreateLogicalScalar((flags & CapabilityScratchPose) != 0));
        mxSetField(out, 0, "cmc_trajectory", mxCreateLogicalScalar((flags & CapabilityCmcTrajectory) != 0));
        plhs[0] = out;
        return;
    }

    if (command == "set_gravity") {
        require_nrhs(nrhs, 3, "set_gravity");
        const auto gravity = double_values(prhs[2], "gravity");
        if (gravity.size() != 3) fail("biomech_mex:arguments", "gravity must contain exactly three m/s^2 values");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append_bytes(payload, gravity.data(), sizeof(double) * gravity.size());
        int32_t status = 0;
        request(Op::SetGravity, payload, {}, &status);
        require_worker_status(status, "set_gravity");
        if (nlhs) plhs[0] = mxCreateDoubleScalar(status);
        return;
    }

    if (command == "inverse_activation") {
        require_nrhs(nrhs, 3, "inverse_activation");
        const auto qpos = double_values(prhs[2], "qpos");
        const auto qvel = nrhs >= 4 ? double_values(prhs[3], "qvel") : std::vector<double>{};
        const auto qacc = nrhs >= 5 ? double_values(prhs[4], "qacc") : std::vector<double>{};
        if (qvel.empty() != qacc.empty() && !qacc.empty())
            fail("biomech_mex:arguments", "qacc requires qvel; pass [] for both for a static solve");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append(payload, static_cast<uint32_t>(qpos.size())); append_bytes(payload, qpos.data(), sizeof(double) * qpos.size());
        append(payload, static_cast<uint32_t>(qvel.size())); append_bytes(payload, qvel.data(), sizeof(double) * qvel.size());
        append(payload, static_cast<uint32_t>(qacc.size())); append_bytes(payload, qacc.data(), sizeof(double) * qacc.size());
        int32_t status = 0;
        const auto response = request(Op::InverseActivation, payload, {}, &status);
        require_worker_status(status, "inverse_activation", true);
        size_t at = 0;
        plhs[0] = activation_response(response, at);
        set_status_output(nlhs, plhs, status);
        return;
    }

    if (command == "inverse_activation_for_joints") {
        require_nrhs(nrhs, 4, "inverse_activation_for_joints");
        const auto joints = uint32_values(prhs[2], "joint indices");
        const auto values = double_values(prhs[3], "joint values");
        if (joints.size() != values.size()) fail("biomech_mex:arguments", "joint indices and values must have the same length");
        const bool normalized = nrhs < 5 || mxIsLogicalScalarTrue(prhs[4]);
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append(payload, static_cast<uint8_t>(normalized)); append(payload, static_cast<uint32_t>(joints.size()));
        append_bytes(payload, joints.data(), sizeof(uint32_t) * joints.size()); append_bytes(payload, values.data(), sizeof(double) * values.size());
        int32_t status = 0;
        const auto response = request(Op::InverseActivationForJoints, payload, {}, &status);
        require_worker_status(status, "inverse_activation_for_joints", true);
        size_t at = 0;
        plhs[0] = activation_response(response, at);
        set_status_output(nlhs, plhs, status);
        return;
    }

    if (command == "solve_activation_for_generalized_force") {
        require_nrhs(nrhs, 4, "solve_activation_for_generalized_force");
        const auto qpos = double_values(prhs[2], "qpos");
        const auto qfrc = double_values(prhs[3], "qfrc");
        const auto weights = nrhs >= 5 ? double_values(prhs[4], "activation weights") : std::vector<double>{};
        const auto mask = nrhs >= 6 ? mask_values(prhs[5], "constrained DOFs") : std::vector<uint8_t>{};
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append(payload, static_cast<uint32_t>(qpos.size())); append_bytes(payload, qpos.data(), sizeof(double) * qpos.size());
        append(payload, static_cast<uint32_t>(qfrc.size())); append_bytes(payload, qfrc.data(), sizeof(double) * qfrc.size());
        append(payload, static_cast<uint32_t>(weights.size())); append_bytes(payload, weights.data(), sizeof(double) * weights.size());
        append(payload, static_cast<uint32_t>(mask.size())); append_bytes(payload, mask.data(), mask.size());
        int32_t status = 0;
        const auto response = request(Op::SolveActivationForGeneralizedForce, payload, {}, &status);
        require_worker_status(status, "solve_activation_for_generalized_force", true);
        size_t at = 0;
        plhs[0] = activation_response(response, at);
        set_status_output(nlhs, plhs, status);
        return;
    }

    if (command == "evaluate_pose") {
        require_nrhs(nrhs, 3, "evaluate_pose");
        const auto qpos = double_values(prhs[2], "qpos");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append(payload, static_cast<uint32_t>(qpos.size())); append_bytes(payload, qpos.data(), sizeof(double) * qpos.size());
        const auto response = request(Op::EvaluatePose, payload);
        size_t at = 0;
        const uint32_t site_count = read<uint32_t>(response, at);
        mxArray* sites = copy_double_array(response, at, site_count);
        const uint32_t body_count = read<uint32_t>(response, at);
        mxArray* bodies = copy_double_array(response, at, body_count);
        const char* fields[] = {"site_pose", "body_pose"};
        mxArray* out = mxCreateStructMatrix(1, 1, 2, fields);
        mxSetM(sites, 7); mxSetN(sites, site_count / 7); mxSetM(bodies, 7); mxSetN(bodies, body_count / 7);
        mxSetField(out, 0, "site_pose", sites); mxSetField(out, 0, "body_pose", bodies);
        plhs[0] = out;
        return;
    }

    if (command == "fit_observations") {
        require_nrhs(nrhs, 3, "fit_observations");
        const mxArray* observations = prhs[2];
        const mxArray* points = struct_field(observations, "point");
        const mwSize count = mxGetM(points);
        if (!mxIsDouble(points) || mxIsComplex(points) || mxGetN(points) != 3 || count > UINT32_MAX)
            fail("biomech_mex:type", "observations.point must be an N-by-3 real double matrix");
        const auto target_types = uint32_values(struct_field(observations, "target_type"), "observations.target_type");
        const auto target_ids = uint32_values(struct_field(observations, "target_id"), "observations.target_id");
        const auto confidence = double_values(struct_field(observations, "confidence"), "observations.confidence");
        if (target_types.size() != count || target_ids.size() != count || confidence.size() != count)
            fail("biomech_mex:arguments", "every observation field must contain N values");
        uint32_t space = 0;
        const mxArray* space_value = struct_field(observations, "space");
        if (mxIsChar(space_value) || mxIsClass(space_value, "string")) {
            const std::string name = text(space_value, "observations.space");
            if (name == "image_2d") space = kObservationSpaceImage2d;
            else if (name == "world_3d") space = kObservationSpaceWorld3d;
            else fail("biomech_mex:range", "observations.space must be image_2d or world_3d");
        } else {
            space = static_cast<uint32_t>(scalar_u64(space_value, "observations.space"));
            if (space > kObservationSpaceWorld3d) fail("biomech_mex:range", "observations.space is invalid");
        }
        const int64_t capture_time = scalar_i64(struct_field(observations, "capture_time_ns"), "observations.capture_time_ns");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1])); append(payload, space); append(payload, capture_time); append(payload, static_cast<uint32_t>(count));
        const double* point_data = mxGetDoubles(points);
        for (mwSize i = 0; i < count; ++i) {
            append(payload, target_types[i]); append(payload, target_ids[i]);
            for (mwSize j = 0; j < 3; ++j) append(payload, static_cast<float>(point_data[i + count * j]));
            append(payload, static_cast<float>(confidence[i]));
        }
        const mxArray* camera = struct_field(observations, "camera", false);
        const bool has_camera = camera && !mxIsEmpty(camera);
        append(payload, static_cast<uint8_t>(has_camera));
        if (has_camera) {
            append(payload, static_cast<uint32_t>(optional_scalar_field(camera, "image_width")));
            append(payload, static_cast<uint32_t>(optional_scalar_field(camera, "image_height")));
            append(payload, optional_scalar_field(camera, "fx")); append(payload, optional_scalar_field(camera, "fy"));
            append(payload, optional_scalar_field(camera, "cx")); append(payload, optional_scalar_field(camera, "cy"));
            const auto quat = double_values(struct_field(camera, "cam_from_world_quat"), "camera.cam_from_world_quat");
            const auto position = double_values(struct_field(camera, "cam_from_world_pos"), "camera.cam_from_world_pos");
            if (quat.size() != 4 || position.size() != 3) fail("biomech_mex:arguments", "camera quaternion and position must contain 4 and 3 values");
            append_bytes(payload, quat.data(), sizeof(double) * quat.size()); append_bytes(payload, position.data(), sizeof(double) * position.size());
        }
        const mxArray* options = nrhs >= 4 ? prhs[3] : nullptr;
        append(payload, static_cast<uint32_t>(options ? optional_scalar_field(options, "max_iterations") : 0));
        append(payload, options ? optional_scalar_field(options, "damping") : 0.0);
        append(payload, options ? optional_scalar_field(options, "convergence_eps") : 0.0);
        int32_t status = 0;
        const auto response = request(Op::FitObservations, payload, {}, &status);
        require_worker_status(status, "fit_observations");
        size_t at = 0;
        const uint32_t qpos_count = read<uint32_t>(response, at);
        mxArray* qpos = copy_double_array(response, at, qpos_count);
        const char* diagnostic_fields[] = {"space", "observation_count", "matched_count", "rejected_count", "iterations", "clamped_joint_count", "converged", "residual_rms_before", "residual_rms_after", "max_abs_dq", "capture_time_ns", "base_sim_time_ns", "model_generation"};
        mxArray* diagnostics = mxCreateStructMatrix(1, 1, sizeof(diagnostic_fields) / sizeof(diagnostic_fields[0]), diagnostic_fields);
        mxSetField(diagnostics, 0, "space", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "observation_count", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "matched_count", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "rejected_count", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "iterations", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "clamped_joint_count", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "converged", mxCreateLogicalScalar(read<uint32_t>(response, at) != 0));
        mxSetField(diagnostics, 0, "residual_rms_before", mxCreateDoubleScalar(read<double>(response, at)));
        mxSetField(diagnostics, 0, "residual_rms_after", mxCreateDoubleScalar(read<double>(response, at)));
        mxSetField(diagnostics, 0, "max_abs_dq", mxCreateDoubleScalar(read<double>(response, at)));
        mxSetField(diagnostics, 0, "capture_time_ns", mxCreateDoubleScalar(static_cast<double>(read<int64_t>(response, at))));
        mxSetField(diagnostics, 0, "base_sim_time_ns", mxCreateDoubleScalar(static_cast<double>(read<int64_t>(response, at))));
        mxSetField(diagnostics, 0, "model_generation", mxCreateDoubleScalar(static_cast<double>(read<uint64_t>(response, at))));
        const char* fields[] = {"qpos", "diagnostics"};
        mxArray* out = mxCreateStructMatrix(1, 1, 2, fields);
        mxSetField(out, 0, "qpos", qpos); mxSetField(out, 0, "diagnostics", diagnostics);
        plhs[0] = out;
        return;
    }

    if (command == "solve_cmc_trajectory") {
        require_nrhs(nrhs, 4, "solve_cmc_trajectory");
        const uint64_t id = handle(prhs[1]);
        std::vector<uint8_t> capability_payload;
        append(capability_payload, id);
        int32_t capability_status = 0;
        const auto capability_response = request(Op::Capabilities, capability_payload, {}, &capability_status);
        require_worker_status(capability_status, "capabilities");
        size_t capability_at = 0;
        (void)read<uint32_t>(capability_response, capability_at);
        const uint32_t capability_flags = read<uint32_t>(capability_response, capability_at);
        (void)read<uint32_t>(capability_response, capability_at);
        const uint32_t runtime_nv = read<uint32_t>(capability_response, capability_at);
        if ((capability_flags & CapabilityCmcTrajectory) == 0)
            fail("biomech_mex:unsupported_capability", "model manifest does not advertise solve_cmc_trajectory");
        const mxArray* qpos_frames = prhs[2];
        if (!mxIsDouble(qpos_frames) || mxIsComplex(qpos_frames) || mxGetM(qpos_frames) < 3 || mxGetM(qpos_frames) > 4096 || mxGetN(qpos_frames) > UINT32_MAX)
            fail("biomech_mex:type", "qpos_frames must be a 3..4096 by nq real double matrix (one frame per row)");
        const uint32_t nframes = static_cast<uint32_t>(mxGetM(qpos_frames));
        const uint32_t nq = static_cast<uint32_t>(mxGetN(qpos_frames));
        const auto time_values = double_values(prhs[3], "timestamps_ns");
        if (time_values.size() != nframes) fail("biomech_mex:arguments", "timestamps_ns must contain one value per qpos frame");
        std::vector<int64_t> timestamps(nframes);
        for (uint32_t i = 0; i < nframes; ++i) {
            if (!std::isfinite(time_values[i]) || std::floor(time_values[i]) != time_values[i])
                fail("biomech_mex:range", "timestamps_ns must contain finite integer values");
            timestamps[i] = static_cast<int64_t>(time_values[i]);
        }
        const mxArray* options = nrhs >= 5 && !mxIsEmpty(prhs[4]) ? prhs[4] : nullptr;
        const double* qpos_source = mxGetDoubles(qpos_frames);
        std::vector<double> qpos(static_cast<size_t>(nframes) * nq);
        for (uint32_t row = 0; row < nframes; ++row)
            for (uint32_t column = 0; column < nq; ++column)
                qpos[static_cast<size_t>(row) * nq + column] = qpos_source[row + static_cast<size_t>(nframes) * column];
        uint32_t nv = runtime_nv;
        std::vector<double> qvel, qacc;
        const mxArray* qvel_field = options ? struct_field(options, "qvel_frames", false) : nullptr;
        const mxArray* qacc_field = options ? struct_field(options, "qacc_frames", false) : nullptr;
        auto copy_frame_matrix = [&](const mxArray* source, const char* label, std::vector<double>& out) {
            if (!source || mxIsEmpty(source)) return;
            if (!mxIsDouble(source) || mxIsComplex(source) || mxGetM(source) != nframes)
                fail("biomech_mex:type", std::string(label) + " must have one row per qpos frame");
            const uint32_t columns = static_cast<uint32_t>(mxGetN(source));
            if (nv != columns) fail("biomech_mex:arguments", "qvel_frames and qacc_frames must have matching widths");
            const double* values = mxGetDoubles(source);
            out.resize(static_cast<size_t>(nframes) * nv);
            for (uint32_t row = 0; row < nframes; ++row)
                for (uint32_t column = 0; column < nv; ++column)
                    out[static_cast<size_t>(row) * nv + column] = values[row + static_cast<size_t>(nframes) * column];
        };
        copy_frame_matrix(qvel_field, "qvel_frames", qvel);
        copy_frame_matrix(qacc_field, "qacc_frames", qacc);
        const auto weights = options && struct_field(options, "activation_weights", false) ? double_values(struct_field(options, "activation_weights", false), "activation_weights") : std::vector<double>{};
        const auto mask = options && struct_field(options, "constrained_dofs", false) ? mask_values(struct_field(options, "constrained_dofs", false), "constrained_dofs") : std::vector<uint8_t>{};
        if (!mask.empty() && mask.size() != nv) fail("biomech_mex:arguments", "constrained_dofs must have nv values");
        const mxArray* movement_field = options ? struct_field(options, "sub_movements", false) : nullptr;
        std::vector<uint32_t> movement_bounds;
        uint32_t movement_count = 0;
        if (movement_field && !mxIsEmpty(movement_field)) {
            if (!mxIsDouble(movement_field) || mxIsComplex(movement_field) || mxGetN(movement_field) != 2 || mxGetM(movement_field) > UINT32_MAX)
                fail("biomech_mex:type", "sub_movements must be an N-by-2 real double matrix of inclusive 1-based frame bounds");
            movement_count = static_cast<uint32_t>(mxGetM(movement_field));
            const double* source = mxGetDoubles(movement_field);
            for (uint32_t i = 0; i < movement_count; ++i) {
                const double first = source[i], last = source[i + movement_count];
                if (!std::isfinite(first) || !std::isfinite(last) || std::floor(first) != first || std::floor(last) != last || first < 1 || last < first || last > nframes)
                    fail("biomech_mex:range", "sub_movements must use valid inclusive 1-based frame bounds");
                movement_bounds.push_back(static_cast<uint32_t>(first - 1)); movement_bounds.push_back(static_cast<uint32_t>(last - 1));
            }
        }
        uint32_t segmentation_mode = 0;
        if (options) {
            const mxArray* mode = struct_field(options, "segmentation_mode", false);
            if (mode && !mxIsEmpty(mode)) {
                if (mxIsChar(mode) || mxIsClass(mode, "string")) {
                    const std::string value = text(mode, "segmentation_mode");
                    if (value == "none") segmentation_mode = 0;
                    else if (value == "caller") segmentation_mode = 1;
                    else if (value == "runtime") segmentation_mode = 2;
                    else fail("biomech_mex:range", "segmentation_mode must be none, caller, or runtime");
                } else segmentation_mode = static_cast<uint32_t>(scalar_u64(mode, "segmentation_mode"));
            }
        }
        std::vector<uint8_t> payload;
        append(payload, id); append(payload, nframes); append(payload, nq); append(payload, nv); append_bytes(payload, qpos.data(), sizeof(double) * qpos.size()); append_bytes(payload, timestamps.data(), sizeof(int64_t) * timestamps.size());
        append(payload, static_cast<uint8_t>(!qvel.empty())); if (!qvel.empty()) append_bytes(payload, qvel.data(), sizeof(double) * qvel.size());
        append(payload, static_cast<uint8_t>(!qacc.empty())); if (!qacc.empty()) append_bytes(payload, qacc.data(), sizeof(double) * qacc.size());
        append(payload, movement_count); for (uint32_t value : movement_bounds) append(payload, value);
        append(payload, static_cast<uint32_t>(options ? optional_scalar_field(options, "smoothing_window") : 0)); append(payload, static_cast<uint32_t>(options ? optional_scalar_field(options, "polynomial_order") : 0)); append(payload, segmentation_mode);
        append(payload, options ? optional_scalar_field(options, "kp") : 0.0); append(payload, options ? optional_scalar_field(options, "kv") : 0.0);
        append(payload, static_cast<uint32_t>(weights.size())); append_bytes(payload, weights.data(), sizeof(double) * weights.size()); append(payload, static_cast<uint32_t>(mask.size())); append_bytes(payload, mask.data(), mask.size());
        append(payload, options ? optional_scalar_field(options, "co_contraction_prior") : 0.0); append(payload, static_cast<uint32_t>(options ? optional_scalar_field(options, "activation_substeps") : 0)); append(payload, static_cast<uint32_t>(options ? optional_scalar_field(options, "min_segment_frames") : 0)); append(payload, options ? optional_scalar_field(options, "speed_minima_threshold") : 0.0);
        int32_t status = 0;
        const auto response = request(Op::SolveCmcTrajectory, payload, {}, &status);
        require_worker_status(status, "solve_cmc_trajectory", true);
        size_t at = 0;
        const uint32_t output_frames = read<uint32_t>(response, at), nu = read<uint32_t>(response, at);
        mxArray* activation = copy_double_array(response, at, output_frames * nu);
        mxSetM(activation, nu); mxSetN(activation, output_frames);
        mxArray* residual = copy_double_array(response, at, output_frames);
        mxArray* output_times = mxCreateNumericMatrix(1, output_frames, mxINT64_CLASS, mxREAL);
        const size_t time_bytes = sizeof(int64_t) * output_frames;
        if (at + time_bytes > response.size()) fail("biomech_mex:worker", "truncated CMC timestamp response");
        std::memcpy(mxGetData(output_times), response.data() + at, time_bytes); at += time_bytes;
        const char* diagnostic_fields[] = {"frame_count", "actuator_count", "sub_movement_count", "infeasible_frame_count", "saturated_actuator_count", "analysis_lookahead_frames", "tracking_residual_rms", "first_input_time_ns", "last_input_time_ns", "analysis_latency_ns", "model_generation"};
        mxArray* diagnostics = mxCreateStructMatrix(1, 1, sizeof(diagnostic_fields) / sizeof(diagnostic_fields[0]), diagnostic_fields);
        mxSetField(diagnostics, 0, "frame_count", mxCreateDoubleScalar(read<uint32_t>(response, at))); mxSetField(diagnostics, 0, "actuator_count", mxCreateDoubleScalar(read<uint32_t>(response, at))); mxSetField(diagnostics, 0, "sub_movement_count", mxCreateDoubleScalar(read<uint32_t>(response, at))); mxSetField(diagnostics, 0, "infeasible_frame_count", mxCreateDoubleScalar(read<uint32_t>(response, at))); mxSetField(diagnostics, 0, "saturated_actuator_count", mxCreateDoubleScalar(read<uint32_t>(response, at))); mxSetField(diagnostics, 0, "analysis_lookahead_frames", mxCreateDoubleScalar(read<uint32_t>(response, at)));
        mxSetField(diagnostics, 0, "tracking_residual_rms", mxCreateDoubleScalar(read<double>(response, at))); mxSetField(diagnostics, 0, "first_input_time_ns", mxCreateDoubleScalar(static_cast<double>(read<int64_t>(response, at)))); mxSetField(diagnostics, 0, "last_input_time_ns", mxCreateDoubleScalar(static_cast<double>(read<int64_t>(response, at)))); mxSetField(diagnostics, 0, "analysis_latency_ns", mxCreateDoubleScalar(static_cast<double>(read<int64_t>(response, at)))); mxSetField(diagnostics, 0, "model_generation", mxCreateDoubleScalar(static_cast<double>(read<uint64_t>(response, at))));
        const char* fields[] = {"activation", "tracking_residual", "frame_time_ns", "diagnostics"};
        mxArray* out = mxCreateStructMatrix(1, 1, 4, fields);
        mxSetField(out, 0, "activation", activation); mxSetField(out, 0, "tracking_residual", residual); mxSetField(out, 0, "frame_time_ns", output_times); mxSetField(out, 0, "diagnostics", diagnostics);
        plhs[0] = out; set_status_output(nlhs, plhs, status);
        return;
    }

    if (command == "submit") {
        require_nrhs(nrhs, 5, "submit");
        if (!mxIsSingle(prhs[4]) || mxIsComplex(prhs[4]))
            fail("biomech_mex:type", "excitation must be real single");
        const uint64_t id = handle(prhs[1]);
        const uint64_t sequence = scalar_u64(prhs[2], "sequence");
        const int64_t source_time = scalar_i64(prhs[3], "source time");
        const uint32_t count = static_cast<uint32_t>(mxGetNumberOfElements(prhs[4]));
        std::vector<uint8_t> payload;
        append(payload, id); append(payload, sequence); append(payload, source_time); append(payload, count);
        append_bytes(payload, mxGetData(prhs[4]), sizeof(float) * count);
        int32_t status = 0;
        request(Op::Submit, payload, {}, &status);
        if (status != 0 && status != -6)
            fail("biomech_mex:submit", "worker operation failed with status " + std::to_string(status));
        if (nlhs) plhs[0] = mxCreateDoubleScalar(status);
        return;
    }

    if (command == "step") {
        require_nrhs(nrhs, 3, "step");
        std::vector<uint8_t> payload;
        append(payload, handle(prhs[1]));
        append(payload, static_cast<uint32_t>(scalar_u64(prhs[2], "frames")));
        int32_t status = 0;
        request(Op::Step, payload, {}, &status);
        if (status != 0 && status != -9)
            fail("biomech_mex:step", "worker operation failed with status " + std::to_string(status));
        if (nlhs) plhs[0] = mxCreateDoubleScalar(status);
        return;
    }

    if (command == "state") {
        require_nrhs(nrhs, 2, "state");
        plhs[0] = state(handle(prhs[1]));
        return;
    }

    if (command == "destroy") {
        require_nrhs(nrhs, 2, "destroy");
        const uint64_t id = handle(prhs[1]);
        std::vector<uint8_t> payload;
        append(payload, id);
        int32_t status = 0;
        request(Op::Destroy, payload, {}, &status);
        require_worker_status(status, "destroy");
        handles.erase(id);
        model_paths.erase(id);
        if (handles.empty()) {
            // The worker acknowledges native destruction before the runtime can
            // emit any third-party diagnostics. Releasing the process avoids
            // interpreting such diagnostics as a second protocol response.
            cleanup();
        }
        return;
    }

    fail("biomech_mex:command", "unknown command: " + command);
}
