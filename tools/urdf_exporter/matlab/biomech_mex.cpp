// biomech_mex -- MATLAB gateway for the host-native worker process.
//
// The MEX file deliberately does not link MuJoCo or biomech.dll. It owns
// MATLAB values and a pipe to biomech_matlab_worker.exe; the worker owns the
// desktop C ABI and all MuJoCo objects in a separate process.

#include "mex.h"

#include "worker_protocol.hpp"

#include <windows.h>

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
    const uint32_t raw_op = static_cast<uint32_t>(op);
    const uint32_t length = static_cast<uint32_t>(payload.size());
    write_all(worker.input, &raw_op, sizeof(raw_op));
    write_all(worker.input, &length, sizeof(length));
    write_all(worker.input, payload.data(), payload.size());
    int32_t status = 0;
    uint32_t response_length = 0;
    read_all(worker.output, &status, sizeof(status));
    read_all(worker.output, &response_length, sizeof(response_length));
    std::vector<uint8_t> response(response_length);
    read_all(worker.output, response.data(), response.size());
    if (out_status) *out_status = status;
    if (status != 0 && !out_status)
        fail("biomech_mex:worker_status", "worker operation failed with status " + std::to_string(status));
    return response;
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
    mxSetField(out, 0, "site_pose", copy_double_array(response, at, counts[9]));
    mxSetField(out, 0, "body_pose", copy_double_array(response, at, counts[10]));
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
        handles.erase(id);
        model_paths.erase(id);
        // The worker is intentionally process-scoped. Avoid synchronously
        // entering a native destructor from MATLAB; releasing the worker
        // process reclaims all remaining MuJoCo objects deterministically.
        if (handles.empty()) {
            cleanup();
        }
        return;
    }

    fail("biomech_mex:command", "unknown command: " + command);
}
