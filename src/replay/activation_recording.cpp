#include "replay/activation_recording.hpp"

#include <cstdio>
#include <cstring>
#include <sstream>

#include "replay/json_mini.hpp"

namespace biomech::replay {
namespace {

// CRC-64/XZ (reflected ECMA-182). Table built once on first use.
struct Crc64Table {
    uint64_t t[256];
    Crc64Table() {
        constexpr uint64_t poly = 0xC96C5795D7870F42ULL; // reflected
        for (int i = 0; i < 256; ++i) {
            uint64_t c = static_cast<uint64_t>(i);
            for (int k = 0; k < 8; ++k) c = (c & 1) ? (c >> 1) ^ poly : (c >> 1);
            t[i] = c;
        }
    }
};
const Crc64Table& crc_table() {
    static const Crc64Table tbl;
    return tbl;
}
// Fold `n` bytes into a running CRC state (which the caller inits to ~0 and
// finalizes with ^ ~0, matching CRC-64/XZ).
uint64_t crc64_update(uint64_t crc, const void* data, size_t n) {
    const auto* p = static_cast<const uint8_t*>(data);
    const auto& t = crc_table().t;
    for (size_t i = 0; i < n; ++i) crc = t[(crc ^ p[i]) & 0xFF] ^ (crc >> 8);
    return crc;
}

std::string json_escape(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    for (char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default: o += c; break;
        }
    }
    return o;
}

std::string build_header_json(const RecordingHeader& h) {
    std::ostringstream j;
    j << "{";
    j << "\"schema\":\"biomech.activation_recording\"";
    j << ",\"schema_version\":" << h.schema_version;
    j << ",\"model_id\":\"" << json_escape(h.model_id) << "\"";
    j << ",\"model_hash\":\"" << json_escape(h.model_hash) << "\"";
    j << ",\"package_hash\":\"" << json_escape(h.package_hash) << "\"";
    j << ",\"mujoco_version\":\"" << json_escape(h.mujoco_version) << "\"";
    j << ",\"activation_interval_s\":" << h.activation_interval_s;
    j << ",\"channel_count\":" << h.channel_count;
    j << ",\"value_encoding\":\"float32_le\"";
    j << ",\"default_semantics\":\""
      << (h.default_semantics == FrameKind::Applied ? "applied" : "submitted") << "\"";
    j << ",\"has_validity\":" << (h.has_validity ? "true" : "false");
    j << ",\"start_timestamp_policy\":\"" << json_escape(h.start_timestamp_policy) << "\"";
    if (h.created_wall_ns.has_value())
        j << ",\"created_wall_ns\":" << *h.created_wall_ns;
    else
        j << ",\"created_wall_ns\":null";
    j << ",\"writer\":\"" << json_escape(h.writer) << "\"";
    j << ",\"channels\":[";
    for (size_t i = 0; i < h.channels.size(); ++i) {
        if (i) j << ",";
        const auto& c = h.channels[i];
        j << "{\"name\":\"" << json_escape(c.name) << "\",\"minimum\":" << c.minimum
          << ",\"maximum\":" << c.maximum << "}";
    }
    j << "]";
    j << "}";
    return j.str();
}

} // namespace

const char* read_status_string(ReadStatus s) {
    switch (s) {
        case ReadStatus::Ok: return "ok";
        case ReadStatus::FileNotFound: return "file not found";
        case ReadStatus::BadMagic: return "bad magic (not a .bactr recording)";
        case ReadStatus::BadHeader: return "malformed JSON header";
        case ReadStatus::UnsupportedSchema: return "unsupported schema version";
        case ReadStatus::Truncated: return "truncated (no valid end footer)";
        case ReadStatus::CrcMismatch: return "CRC64 integrity mismatch";
        case ReadStatus::BadRecord: return "malformed or unrecognized record";
    }
    return "unknown";
}

// ---------------------------------------------------------------------------
// Writer
// ---------------------------------------------------------------------------
RecordingWriter::~RecordingWriter() {
    if (fp_ && !finalized_) finalize();
    if (fp_) std::fclose(static_cast<FILE*>(fp_));
}

void RecordingWriter::put_bytes(const void* data, size_t n) {
    if (!fp_) return;
    if (std::fwrite(data, 1, n, static_cast<FILE*>(fp_)) != n) {
        if (error_.empty()) error_ = "write failed";
        return;
    }
    crc_ = crc64_update(crc_, data, n);
}
void RecordingWriter::put_u8(uint8_t v) { put_bytes(&v, 1); }
void RecordingWriter::put_u16(uint16_t v) {
    uint8_t b[2] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8)};
    put_bytes(b, 2);
}
void RecordingWriter::put_u32(uint32_t v) {
    uint8_t b[4];
    for (int i = 0; i < 4; ++i) b[i] = static_cast<uint8_t>(v >> (8 * i));
    put_bytes(b, 4);
}
void RecordingWriter::put_u64(uint64_t v) {
    uint8_t b[8];
    for (int i = 0; i < 8; ++i) b[i] = static_cast<uint8_t>(v >> (8 * i));
    put_bytes(b, 8);
}
void RecordingWriter::put_i64(int64_t v) { put_u64(static_cast<uint64_t>(v)); }
void RecordingWriter::put_f32(float v) {
    uint32_t bits;
    std::memcpy(&bits, &v, 4);
    put_u32(bits);
}

bool RecordingWriter::open(const std::string& path, const RecordingHeader& header) {
    if (!header.channels.empty() && header.channels.size() != header.channel_count) {
        error_ = "channel_count does not match channels list";
        return false;
    }
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
        error_ = "could not open for writing: " + path;
        return false;
    }
    fp_ = f;
    channel_count_ = header.channel_count;
    header_has_validity_ = header.has_validity;
    crc_ = ~0ULL; // CRC-64/XZ init

    put_bytes(kMagic, sizeof(kMagic));
    const std::string hj = build_header_json(header);
    put_u32(static_cast<uint32_t>(hj.size()));
    put_bytes(hj.data(), hj.size());
    return error_.empty();
}

bool RecordingWriter::write_frame(const FrameRecord& fr) {
    if (!fp_) { error_ = "writer not open"; return false; }
    if (fr.excitation.size() != channel_count_) {
        error_ = "frame excitation size != channel_count";
        return false;
    }
    uint16_t flags = fr.flags;
    const bool has_val = fr.has_validity() && !fr.validity.empty();
    if (has_val) flags |= FRAME_HAS_VALIDITY;
    else flags &= ~static_cast<uint16_t>(FRAME_HAS_VALIDITY);
    if (has_val && fr.validity.size() != channel_count_) {
        error_ = "frame validity size != channel_count";
        return false;
    }

    put_u8('F');
    put_u8(static_cast<uint8_t>(fr.kind));
    put_u16(flags);
    put_u64(fr.sequence);
    put_i64(fr.source_time_ns);
    put_u32(channel_count_);
    for (uint32_t i = 0; i < channel_count_; ++i) put_f32(fr.excitation[i]);
    if (has_val)
        for (uint32_t i = 0; i < channel_count_; ++i) put_u8(fr.validity[i]);

    if (error_.empty()) ++frame_count_;
    return error_.empty();
}

bool RecordingWriter::write_reset(const ResetRecord& r) {
    if (!fp_) { error_ = "writer not open"; return false; }
    put_u8('R');
    put_u8(r.use_keyframe ? 1 : 0);
    put_u32(r.keyframe_index);
    put_u64(r.sequence_at_reset);
    return error_.empty();
}

bool RecordingWriter::write_annotation(const std::string& text) {
    if (!fp_) { error_ = "writer not open"; return false; }
    put_u8('A');
    put_u32(static_cast<uint32_t>(text.size()));
    put_bytes(text.data(), text.size());
    return error_.empty();
}

bool RecordingWriter::write_checkpoint(const CheckpointRecord& c) {
    if (!fp_) { error_ = "writer not open"; return false; }
    put_u8('C');
    put_u64(c.sequence);
    put_u32(static_cast<uint32_t>(c.state_blob.size()));
    put_bytes(c.state_blob.data(), c.state_blob.size());
    return error_.empty();
}

bool RecordingWriter::finalize() {
    if (!fp_ || finalized_) return true;
    finalized_ = true;
    put_u8('E');
    put_u64(frame_count_);
    const uint64_t crc = crc_ ^ ~0ULL; // CRC-64/XZ xorout
    // The CRC value itself is NOT folded into the running CRC.
    uint8_t b[8];
    for (int i = 0; i < 8; ++i) b[i] = static_cast<uint8_t>(crc >> (8 * i));
    if (std::fwrite(b, 1, 8, static_cast<FILE*>(fp_)) != 8 && error_.empty())
        error_ = "write failed (footer crc)";
    std::fflush(static_cast<FILE*>(fp_));
    return error_.empty();
}

// ---------------------------------------------------------------------------
// Reader
// ---------------------------------------------------------------------------
namespace {

// Cursor over an in-memory buffer with bounds-checked little-endian reads.
struct Cursor {
    const uint8_t* p;
    const uint8_t* end;
    bool ok = true;

    size_t remaining() const { return static_cast<size_t>(end - p); }
    bool need(size_t n) {
        if (remaining() < n) { ok = false; return false; }
        return true;
    }
    uint8_t u8() { return need(1) ? *p++ : (ok = false, 0); }
    uint16_t u16() {
        if (!need(2)) return 0;
        uint16_t v = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
        p += 2;
        return v;
    }
    uint32_t u32() {
        if (!need(4)) return 0;
        uint32_t v = 0;
        for (int i = 0; i < 4; ++i) v |= static_cast<uint32_t>(p[i]) << (8 * i);
        p += 4;
        return v;
    }
    uint64_t u64() {
        if (!need(8)) return 0;
        uint64_t v = 0;
        for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(p[i]) << (8 * i);
        p += 8;
        return v;
    }
    int64_t i64() { return static_cast<int64_t>(u64()); }
    float f32() {
        uint32_t bits = u32();
        float v;
        std::memcpy(&v, &bits, 4);
        return v;
    }
};

} // namespace

ReadStatus RecordingReader::load(const std::string& path) {
    records_.clear();
    footer_present_ = false;
    declared_frame_count_ = 0;

    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return status_ = ReadStatus::FileNotFound;
    std::fseek(f, 0, SEEK_END);
    long len = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> buf(len > 0 ? static_cast<size_t>(len) : 0);
    if (!buf.empty() && std::fread(buf.data(), 1, buf.size(), f) != buf.size()) {
        std::fclose(f);
        return status_ = ReadStatus::Truncated;
    }
    std::fclose(f);

    Cursor cur{buf.data(), buf.data() + buf.size()};

    // Magic.
    if (!cur.need(sizeof(kMagic)) || std::memcmp(cur.p, kMagic, sizeof(kMagic)) != 0)
        return status_ = ReadStatus::BadMagic;
    cur.p += sizeof(kMagic);

    // Header.
    uint32_t hlen = cur.u32();
    if (!cur.ok || !cur.need(hlen)) return status_ = ReadStatus::BadHeader;
    std::string hj(reinterpret_cast<const char*>(cur.p), hlen);
    cur.p += hlen;

    bool jok = false;
    jsonmini::Value hv = jsonmini::parse(hj, &jok);
    if (!jok || !hv.is_object()) return status_ = ReadStatus::BadHeader;

    header_ = RecordingHeader{};
    header_.schema_version = static_cast<uint32_t>(hv["schema_version"].as_int(0));
    if (header_.schema_version != kSchemaVersion) return status_ = ReadStatus::UnsupportedSchema;
    header_.model_id = hv["model_id"].as_string();
    header_.model_hash = hv["model_hash"].as_string();
    header_.package_hash = hv["package_hash"].as_string();
    header_.mujoco_version = hv["mujoco_version"].as_string();
    header_.activation_interval_s = hv["activation_interval_s"].as_number(0.010);
    header_.channel_count = static_cast<uint32_t>(hv["channel_count"].as_int(0));
    header_.has_validity = hv["has_validity"].as_bool(false);
    header_.default_semantics =
        (hv["default_semantics"].as_string() == "applied") ? FrameKind::Applied
                                                            : FrameKind::Submitted;
    header_.start_timestamp_policy = hv["start_timestamp_policy"].as_string();
    header_.writer = hv["writer"].as_string();
    if (hv["created_wall_ns"].is_number())
        header_.created_wall_ns = hv["created_wall_ns"].as_int();
    for (const auto& c : hv["channels"].as_array()) {
        ChannelSpec cs;
        cs.name = c["name"].as_string();
        cs.minimum = c["minimum"].as_number(0.0);
        cs.maximum = c["maximum"].as_number(1.0);
        header_.channels.push_back(std::move(cs));
    }

    const uint32_t cc = header_.channel_count;

    // Record stream. Stop on the 'E' footer or on a short/malformed read.
    ReadStatus terminal = ReadStatus::Truncated; // until we see a valid footer
    while (cur.remaining() >= 1) {
        const uint8_t* rec_start = cur.p;
        uint8_t tag = cur.u8();
        if (tag == 'E') {
            declared_frame_count_ = cur.u64();
            uint64_t stored_crc = cur.u64();
            if (!cur.ok) { terminal = ReadStatus::Truncated; break; }
            footer_present_ = true;
            // CRC over everything up to (not including) the stored crc value.
            const size_t crc_bytes = static_cast<size_t>((cur.p - 8) - buf.data());
            uint64_t calc = crc64_update(~0ULL, buf.data(), crc_bytes) ^ ~0ULL;
            terminal = (calc == stored_crc) ? ReadStatus::Ok : ReadStatus::CrcMismatch;
            break;
        } else if (tag == 'F') {
            Record r;
            r.kind = Record::Kind::Frame;
            r.frame.kind = static_cast<FrameKind>(cur.u8());
            r.frame.flags = cur.u16();
            r.frame.sequence = cur.u64();
            r.frame.source_time_ns = cur.i64();
            uint32_t fcc = cur.u32();
            if (!cur.ok || fcc != cc) { cur.p = rec_start; terminal = ReadStatus::Truncated; break; }
            r.frame.excitation.resize(cc);
            for (uint32_t i = 0; i < cc; ++i) r.frame.excitation[i] = cur.f32();
            if (r.frame.has_validity()) {
                r.frame.validity.resize(cc);
                for (uint32_t i = 0; i < cc; ++i) r.frame.validity[i] = cur.u8();
            }
            if (!cur.ok) { terminal = ReadStatus::Truncated; break; }
            records_.push_back(std::move(r));
        } else if (tag == 'R') {
            Record r;
            r.kind = Record::Kind::Reset;
            r.reset.use_keyframe = cur.u8() != 0;
            r.reset.keyframe_index = cur.u32();
            r.reset.sequence_at_reset = cur.u64();
            if (!cur.ok) { terminal = ReadStatus::Truncated; break; }
            records_.push_back(std::move(r));
        } else if (tag == 'A') {
            Record r;
            r.kind = Record::Kind::Annotation;
            uint32_t n = cur.u32();
            if (!cur.ok || !cur.need(n)) { terminal = ReadStatus::Truncated; break; }
            r.annotation.assign(reinterpret_cast<const char*>(cur.p), n);
            cur.p += n;
            records_.push_back(std::move(r));
        } else if (tag == 'C') {
            Record r;
            r.kind = Record::Kind::Checkpoint;
            r.checkpoint.sequence = cur.u64();
            uint32_t n = cur.u32();
            if (!cur.ok || !cur.need(n)) { terminal = ReadStatus::Truncated; break; }
            r.checkpoint.state_blob.assign(cur.p, cur.p + n);
            cur.p += n;
            records_.push_back(std::move(r));
        } else {
            terminal = ReadStatus::BadRecord;
            break;
        }
    }

    return status_ = terminal;
}

std::vector<FrameRecord> RecordingReader::frames(std::optional<FrameKind> only) const {
    std::vector<FrameRecord> out;
    for (const auto& r : records_) {
        if (r.kind != Record::Kind::Frame) continue;
        if (only.has_value() && r.frame.kind != *only) continue;
        out.push_back(r.frame);
    }
    return out;
}

RecordingReader::VerifyResult RecordingReader::verify(const Expectation& exp) const {
    VerifyResult res;
    auto add = [&](const std::string& m) { res.mismatches.push_back(m); };

    if (!exp.model_id.empty() && exp.model_id != header_.model_id)
        add("model_id: recording='" + header_.model_id + "' expected='" + exp.model_id + "'");
    if (!exp.model_hash.empty() && !header_.model_hash.empty() &&
        exp.model_hash != header_.model_hash)
        add("model_hash: recording='" + header_.model_hash + "' expected='" + exp.model_hash + "'");
    if (!exp.package_hash.empty() && !header_.package_hash.empty() &&
        exp.package_hash != header_.package_hash)
        add("package_hash: recording='" + header_.package_hash + "' expected='" + exp.package_hash +
            "'");
    if (exp.channel_count != 0 && exp.channel_count != header_.channel_count)
        add("channel_count: recording=" + std::to_string(header_.channel_count) +
            " expected=" + std::to_string(exp.channel_count));
    if (!exp.channel_names.empty()) {
        if (exp.channel_names.size() != header_.channels.size()) {
            add("channel name count differs (ordering unverifiable)");
        } else {
            for (size_t i = 0; i < exp.channel_names.size(); ++i)
                if (exp.channel_names[i] != header_.channels[i].name)
                    add("channel[" + std::to_string(i) + "]: recording='" +
                        header_.channels[i].name + "' expected='" + exp.channel_names[i] + "'");
        }
    }
    if (exp.activation_interval_s > 0.0) {
        const double d = header_.activation_interval_s - exp.activation_interval_s;
        if ((d < 0 ? -d : d) > exp.interval_tol_s)
            add("activation_interval_s: recording=" +
                std::to_string(header_.activation_interval_s) +
                " expected=" + std::to_string(exp.activation_interval_s));
    }

    res.ok = res.mismatches.empty();
    return res;
}

} // namespace biomech::replay
