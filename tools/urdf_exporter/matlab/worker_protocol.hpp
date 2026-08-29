#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace biomech_matlab_protocol {

// The worker and MEX are built together, but retain an explicit envelope version
// so an accidentally mixed pair fails before a control-plane request is decoded.
constexpr uint32_t kProtocolVersion = 2;
constexpr uint32_t kMaxMessageBytes = 64u * 1024u * 1024u;

// Protocol-local status values. They never overlap the stable C ABI errors.
constexpr int32_t kStatusProtocolMismatch = -1001;
constexpr int32_t kStatusUnsupportedAbi = -1002;
constexpr int32_t kStatusUnsupportedCapability = -1003;
constexpr int32_t kStatusMessageTooLarge = -1004;
constexpr int32_t kNativeStatusOk = 0;
constexpr int32_t kNativeStatusInfeasible = -12;
constexpr uint32_t kObservationSpaceImage2d = 0;
constexpr uint32_t kObservationSpaceWorld3d = 1;

enum class Op : uint32_t {
    Load = 1,
    Manifest = 2,
    Submit = 3,
    Step = 4,
    State = 5,
    Destroy = 6,
    Shutdown = 7,
    Capabilities = 8,
    SetGravity = 9,
    InverseActivation = 10,
    InverseActivationForJoints = 11,
    SolveActivationForGeneralizedForce = 12,
    FitObservations = 13,
    EvaluatePose = 14,
    SolveCmcTrajectory = 15,
    // Abi advertises the worker's built-in ABI version (major.minor.patch packed
    // as (major << 16) | (minor << 8) | patch, matching bio_abi_version). It takes
    // an empty payload and needs no loaded model handle, so the MEX gateway can
    // negotiate the ABI before the first load and report a real minor instead of
    // the wrapper's hardcoded default.
    Abi = 16,
};

enum Capability : uint32_t {
    CapabilityGravity = 1u << 0,
    CapabilityInverseActivation = 1u << 1,
    CapabilityGeneralizedForce = 1u << 2,
    CapabilityKinematicFit = 1u << 3,
    CapabilityScratchPose = 1u << 4,
    CapabilityCmcTrajectory = 1u << 5,
};

template <class T>
void append(std::vector<uint8_t>& out, const T& value) {
    const size_t old = out.size();
    if (sizeof(T) > kMaxMessageBytes - old) throw std::runtime_error("worker message too large");
    out.resize(old + sizeof(T));
    std::memcpy(out.data() + old, &value, sizeof(T));
}

inline void append_bytes(std::vector<uint8_t>& out, const void* data, size_t bytes) {
    const size_t old = out.size();
    if (bytes > kMaxMessageBytes - old) throw std::runtime_error("worker message too large");
    out.resize(old + bytes);
    if (bytes) std::memcpy(out.data() + old, data, bytes);
}

template <class T>
T read(const std::vector<uint8_t>& data, size_t& offset) {
    if (offset + sizeof(T) > data.size()) throw std::runtime_error("truncated worker message");
    T value{};
    std::memcpy(&value, data.data() + offset, sizeof(T));
    offset += sizeof(T);
    return value;
}

inline std::string read_string(const std::vector<uint8_t>& data, size_t& offset, size_t length) {
    if (offset + length > data.size()) throw std::runtime_error("truncated worker string");
    std::string value(reinterpret_cast<const char*>(data.data() + offset), length);
    offset += length;
    return value;
}

}  // namespace biomech_matlab_protocol
