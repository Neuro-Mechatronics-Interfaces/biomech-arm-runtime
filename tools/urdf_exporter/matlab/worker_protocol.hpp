#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace biomech_matlab_protocol {

enum class Op : uint32_t { Load = 1, Manifest = 2, Submit = 3, Step = 4, State = 5, Destroy = 6, Shutdown = 7 };

template <class T>
void append(std::vector<uint8_t>& out, const T& value) {
    const size_t old = out.size();
    out.resize(old + sizeof(T));
    std::memcpy(out.data() + old, &value, sizeof(T));
}

inline void append_bytes(std::vector<uint8_t>& out, const void* data, size_t bytes) {
    const size_t old = out.size();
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
