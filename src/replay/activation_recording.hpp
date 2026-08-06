// activation_recording.hpp -- a versioned, self-describing on-disk format for
// activation streams, for deterministic offline replay and regression tests.
//
// Format (little-endian throughout), file extension ".bactr":
//
//   [8]   magic  = "BIOMACR\x01"        (Biomech ACtivation Recording, ver byte)
//   [4]   uint32 header_len             (bytes of UTF-8 JSON header that follow)
//   [N]   JSON header                   (schema/model identity/channels/limits)
//   ...   record stream                 (tagged, length-implicit binary records)
//
// Record stream (each begins with a one-byte tag):
//   'F' frame :  uint8 kind(0=submitted,1=applied) | uint16 flags |
//                uint64 sequence | int64 source_time_ns |
//                uint32 channel_count | float32[cc] excitation |
//                [flags&VALIDITY] uint8[cc] validity
//   'R' reset :  uint8 use_keyframe | uint32 keyframe_index | uint64 seq_at_reset
//   'A' note  :  uint32 len | char[len] utf8
//   'C' chkpt :  uint64 sequence | uint32 blob_len | uint8[blob_len] state_blob
//   'E' end   :  uint64 frame_count | uint64 crc64   (footer; integrity + EOF)
//
// Why this shape:
//   * The JSON header is human-inspectable and parseable from any language
//     without knowing C struct padding; the frame body is fixed-width binary for
//     compact, deterministic, streamable writing.
//   * Every frame re-states channel_count, so a truncation mid-frame is detected
//     (a short read) rather than silently accepted.
//   * The 'E' footer carries a CRC64 over all preceding bytes; a missing/short
//     footer flags a truncated file while still yielding the frames read so far.
//   * "submitted" vs "applied" excitation is distinguished per frame (kind byte)
//     AND declared as the recording's default semantics in the header.
//
// This module is MuJoCo-free (state checkpoints are opaque byte blobs), so it is
// unit-tested in the MuJoCo-free CI gate and usable by C++, Python, and Rust.
#ifndef BIOMECH_REPLAY_ACTIVATION_RECORDING_HPP
#define BIOMECH_REPLAY_ACTIVATION_RECORDING_HPP

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace biomech::replay {

constexpr uint8_t kSchemaVersion = 1;
constexpr char kMagic[8] = {'B', 'I', 'O', 'M', 'A', 'C', 'R', 0x01};

// Per-frame excitation semantics.
enum class FrameKind : uint8_t {
    Submitted = 0, // values the producer submitted (pre clamp/missing policy)
    Applied = 1    // values actually written to mjData.ctrl (post policy)
};

// Frame flag bits (uint16 in the record).
enum FrameFlags : uint16_t {
    FRAME_HAS_VALIDITY = 1u << 0, // a per-channel validity mask follows the excitation
    FRAME_MISSING_INPUT = 1u << 1 // recorded frame was a hold/decay (no fresh input)
};

// One channel's identity/limits, mirrored from the model manifest so a recording
// can be validated against a runtime without any name lookup at replay time.
struct ChannelSpec {
    std::string name;
    double minimum = 0.0;
    double maximum = 1.0;
};

// The static, self-describing header (serialized as JSON).
struct RecordingHeader {
    uint32_t schema_version = kSchemaVersion;
    std::string model_id;           // e.g. "myoElbow"
    std::string model_hash;         // runtime FNV model hash (16 hex) or ""
    std::string package_hash;       // packaging sha256 or "" if unpackaged
    std::string mujoco_version;     // e.g. "3.2.6"
    double activation_interval_s = 0.010;
    uint32_t channel_count = 0;
    std::vector<ChannelSpec> channels;
    FrameKind default_semantics = FrameKind::Submitted;
    bool has_validity = false;      // whether frames carry validity masks
    std::string start_timestamp_policy = "source_time_ns as recorded";
    std::optional<int64_t> created_wall_ns; // null for reproducible recordings
    std::string writer;             // e.g. "biomech_replay 0.1.0"
};

// A decoded activation frame.
struct FrameRecord {
    FrameKind kind = FrameKind::Submitted;
    uint16_t flags = 0;
    uint64_t sequence = 0;
    int64_t source_time_ns = 0;
    std::vector<float> excitation;    // channel_count values
    std::vector<uint8_t> validity;    // channel_count values (empty if no mask)
    bool has_validity() const { return (flags & FRAME_HAS_VALIDITY) != 0; }
};

struct ResetRecord {
    bool use_keyframe = false;
    uint32_t keyframe_index = 0;
    uint64_t sequence_at_reset = 0;
};

struct CheckpointRecord {
    uint64_t sequence = 0;
    std::vector<uint8_t> state_blob; // opaque bio_save_state blob
};

// A discriminated record as read from the stream.
struct Record {
    enum class Kind { Frame, Reset, Annotation, Checkpoint } kind;
    FrameRecord frame;
    ResetRecord reset;
    std::string annotation;
    CheckpointRecord checkpoint;
};

// ---------------------------------------------------------------------------
// Writer -- streams records to an open file. Never buffers the whole recording.
// ---------------------------------------------------------------------------
class RecordingWriter {
public:
    RecordingWriter() = default;
    ~RecordingWriter();
    RecordingWriter(const RecordingWriter&) = delete;
    RecordingWriter& operator=(const RecordingWriter&) = delete;

    // Open `path` for writing and emit magic + header. Returns false on error
    // (sets error()). `header.channel_count` and `header.channels.size()` must
    // agree unless channels is empty (names optional; a manifest reference is
    // then implied by model_id/hash).
    bool open(const std::string& path, const RecordingHeader& header);

    // Append records. All return false and set error() on I/O failure.
    bool write_frame(const FrameRecord& f);
    bool write_reset(const ResetRecord& r);
    bool write_annotation(const std::string& text);
    bool write_checkpoint(const CheckpointRecord& c);

    // Write the 'E' footer (frame count + CRC64) and close. Idempotent; called by
    // the destructor if not called explicitly. A recording without a footer is
    // readable but flagged truncated.
    bool finalize();

    uint64_t frame_count() const { return frame_count_; }
    const std::string& error() const { return error_; }

private:
    void put_bytes(const void* data, size_t n);
    void put_u8(uint8_t v);
    void put_u16(uint16_t v);
    void put_u32(uint32_t v);
    void put_u64(uint64_t v);
    void put_i64(int64_t v);
    void put_f32(float v);

    void* fp_ = nullptr; // FILE*
    uint32_t channel_count_ = 0;
    bool header_has_validity_ = false;
    uint64_t frame_count_ = 0;
    uint64_t crc_ = 0; // running CRC64 over header + records (not the footer)
    bool finalized_ = false;
    std::string error_;
};

// ---------------------------------------------------------------------------
// Reader -- opens a recording, parses the header, and iterates records. Reads
// the entire file into memory (recordings are small) for simple random-free
// forward iteration and integrity checking.
// ---------------------------------------------------------------------------
enum class ReadStatus {
    Ok = 0,
    FileNotFound,
    BadMagic,
    BadHeader,
    UnsupportedSchema,
    Truncated,       // stream ended without a valid 'E' footer, or mid-record
    CrcMismatch,     // footer present but CRC64 disagrees
    BadRecord        // an unrecognized tag or malformed record body
};

const char* read_status_string(ReadStatus s);

class RecordingReader {
public:
    // Load and parse `path`. Even on Truncated/CrcMismatch the header and all
    // successfully-decoded records are available (partial recordings are useful
    // for the truncation tests and for salvaging a crashed capture). Hard errors
    // (FileNotFound/BadMagic/BadHeader/UnsupportedSchema) leave records empty.
    ReadStatus load(const std::string& path);

    const RecordingHeader& header() const { return header_; }
    const std::vector<Record>& records() const { return records_; }
    ReadStatus status() const { return status_; }
    bool footer_present() const { return footer_present_; }
    uint64_t declared_frame_count() const { return declared_frame_count_; }

    // Convenience: the frame records only, in stream order, optionally filtered to
    // one semantics kind (a mixed submitted+applied recording can be split).
    std::vector<FrameRecord> frames(std::optional<FrameKind> only = std::nullopt) const;

    // ---- Identity verification against a runtime manifest ------------------
    struct Expectation {
        std::string model_id;      // "" to skip
        std::string model_hash;    // "" to skip
        std::string package_hash;  // "" to skip
        uint32_t channel_count = 0; // 0 to skip
        std::vector<std::string> channel_names; // empty to skip ordering check
        double activation_interval_s = 0.0;     // 0 to skip
        double interval_tol_s = 1e-9;
    };
    struct VerifyResult {
        bool ok = false;
        std::vector<std::string> mismatches; // human-readable reasons
    };
    VerifyResult verify(const Expectation& exp) const;

private:
    RecordingHeader header_;
    std::vector<Record> records_;
    ReadStatus status_ = ReadStatus::Ok;
    bool footer_present_ = false;
    uint64_t declared_frame_count_ = 0;
};

} // namespace biomech::replay

#endif // BIOMECH_REPLAY_ACTIVATION_RECORDING_HPP
