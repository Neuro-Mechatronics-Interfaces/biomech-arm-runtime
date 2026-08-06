// test_activation_recording -- round-trip, integrity, and mismatch-rejection
// tests for the .bactr activation recording format. MuJoCo-free, so it runs in
// the MuJoCo-free CI gate. Returns nonzero on first failure.
#include "replay/activation_recording.hpp"

#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>

using namespace biomech::replay;

namespace {
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

std::string tmp_path(const char* name) {
    // Written into the working directory (ctest runs in the build tree); unique
    // per test name so parallel runs do not collide.
    return std::string("bactr_test_") + name + ".bactr";
}

RecordingHeader make_header(uint32_t nch, bool with_validity) {
    RecordingHeader h;
    h.model_id = "myoElbow";
    h.model_hash = "0123456789abcdef";
    h.package_hash = "deadbeef";
    h.mujoco_version = "3.2.6";
    h.activation_interval_s = 0.010;
    h.channel_count = nch;
    h.has_validity = with_validity;
    h.writer = "test 0.1.0";
    for (uint32_t i = 0; i < nch; ++i)
        h.channels.push_back({"ch" + std::to_string(i), 0.0, 1.0});
    return h;
}

FrameRecord make_frame(uint32_t nch, uint64_t seq, float base) {
    FrameRecord f;
    f.kind = FrameKind::Submitted;
    f.sequence = seq;
    f.source_time_ns = static_cast<int64_t>(seq) * 10'000'000;
    f.excitation.resize(nch);
    for (uint32_t i = 0; i < nch; ++i) f.excitation[i] = base + 0.01f * i;
    return f;
}
} // namespace

// Write a few frames, a reset, an annotation, finalize; read them all back.
static void test_round_trip() {
    const uint32_t nch = 6;
    const std::string path = tmp_path("round_trip");
    {
        RecordingWriter w;
        check(w.open(path, make_header(nch, false)), "open writer");
        for (uint64_t s = 1; s <= 5; ++s) check(w.write_frame(make_frame(nch, s, 0.1f * s)), "write frame");
        ResetRecord r;
        r.sequence_at_reset = 6;
        check(w.write_reset(r), "write reset");
        check(w.write_annotation("pulse start"), "write annotation");
        check(w.finalize(), "finalize");
        check(w.frame_count() == 5, "frame count");
    }
    RecordingReader rd;
    ReadStatus st = rd.load(path);
    check(st == ReadStatus::Ok, "load status ok");
    check(rd.footer_present(), "footer present");
    check(rd.declared_frame_count() == 5, "declared frame count");
    check(rd.header().channel_count == nch, "header channel count");
    check(rd.header().channels.size() == nch, "header channels size");
    check(rd.header().channels[3].name == "ch3", "channel name preserved");
    auto frames = rd.frames();
    check(frames.size() == 5, "read 5 frames");
    check(frames[0].sequence == 1, "frame 0 sequence");
    check(frames[4].sequence == 5, "frame 4 sequence");
    // Exact float round-trip (float32 stored bit-for-bit).
    check(frames[2].excitation[1] == make_frame(nch, 3, 0.3f).excitation[1], "excitation exact");
    // Reset + annotation present in the record stream.
    int resets = 0, notes = 0;
    for (const auto& r : rd.records()) {
        if (r.kind == Record::Kind::Reset) ++resets;
        if (r.kind == Record::Kind::Annotation && r.annotation == "pulse start") ++notes;
    }
    check(resets == 1, "one reset record");
    check(notes == 1, "one annotation record");
}

// Validity masks survive the round trip.
static void test_validity_mask() {
    const uint32_t nch = 4;
    const std::string path = tmp_path("validity");
    {
        RecordingWriter w;
        check(w.open(path, make_header(nch, true)), "open");
        FrameRecord f = make_frame(nch, 1, 0.5f);
        f.flags |= FRAME_HAS_VALIDITY;
        f.validity = {1, 0, 1, 0};
        check(w.write_frame(f), "write validity frame");
        check(w.finalize(), "finalize");
    }
    RecordingReader rd;
    check(rd.load(path) == ReadStatus::Ok, "load ok");
    auto frames = rd.frames();
    check(frames.size() == 1, "one frame");
    check(frames[0].has_validity(), "has validity flag");
    check(frames[0].validity.size() == nch, "validity size");
    check(frames[0].validity[1] == 0 && frames[0].validity[2] == 1, "validity values");
}

// Submitted vs applied are distinguished and separable.
static void test_submitted_vs_applied() {
    const uint32_t nch = 3;
    const std::string path = tmp_path("kinds");
    {
        RecordingWriter w;
        RecordingHeader h = make_header(nch, false);
        check(w.open(path, h), "open");
        FrameRecord sub = make_frame(nch, 1, 2.0f); // out-of-range submitted
        sub.kind = FrameKind::Submitted;
        FrameRecord app = make_frame(nch, 1, 1.0f); // clamped applied
        app.kind = FrameKind::Applied;
        check(w.write_frame(sub), "write submitted");
        check(w.write_frame(app), "write applied");
        check(w.finalize(), "finalize");
    }
    RecordingReader rd;
    check(rd.load(path) == ReadStatus::Ok, "load ok");
    check(rd.frames(FrameKind::Submitted).size() == 1, "one submitted");
    check(rd.frames(FrameKind::Applied).size() == 1, "one applied");
    check(rd.frames().size() == 2, "two total frames");
}

// A file with no footer is flagged Truncated but still yields its frames.
static void test_truncation_no_footer() {
    const uint32_t nch = 2;
    const std::string full = tmp_path("truncate_src");
    {
        RecordingWriter w;
        check(w.open(full, make_header(nch, false)), "open");
        for (uint64_t s = 1; s <= 4; ++s) check(w.write_frame(make_frame(nch, s, 0.1f)), "wf");
        check(w.finalize(), "finalize");
    }
    // Copy the bytes up to (but excluding) the 16-byte footer into a new file.
    std::FILE* in = std::fopen(full.c_str(), "rb");
    check(in != nullptr, "reopen source");
    std::fseek(in, 0, SEEK_END);
    long len = std::ftell(in);
    std::fseek(in, 0, SEEK_SET);
    std::vector<uint8_t> bytes(static_cast<size_t>(len));
    (void)std::fread(bytes.data(), 1, bytes.size(), in);
    std::fclose(in);

    const std::string chopped = tmp_path("truncate_chopped");
    std::FILE* out = std::fopen(chopped.c_str(), "wb");
    check(out != nullptr, "open chopped");
    // Footer is tag(1) + frame_count(8) + crc(8) = 17 bytes.
    (void)std::fwrite(bytes.data(), 1, bytes.size() - 17, out);
    std::fclose(out);

    RecordingReader rd;
    ReadStatus st = rd.load(chopped);
    check(st == ReadStatus::Truncated, "truncated status");
    check(!rd.footer_present(), "no footer");
    check(rd.frames().size() == 4, "still recovered 4 frames");
}

// Corrupting a payload byte makes the CRC mismatch.
static void test_crc_mismatch() {
    const uint32_t nch = 2;
    const std::string path = tmp_path("crc");
    {
        RecordingWriter w;
        check(w.open(path, make_header(nch, false)), "open");
        for (uint64_t s = 1; s <= 3; ++s) check(w.write_frame(make_frame(nch, s, 0.1f)), "wf");
        check(w.finalize(), "finalize");
    }
    // Flip a byte inside the first frame's excitation payload. Targeting a data
    // byte (not a structural field like channel_count) means the record stream
    // still parses to a well-formed footer, so corruption is caught by the CRC
    // rather than by a short/structural read.
    std::FILE* f = std::fopen(path.c_str(), "r+b");
    check(f != nullptr, "reopen r+b");
    // header_len is the u32 at offset 8; record region begins at 12 + header_len.
    std::fseek(f, 8, SEEK_SET);
    uint8_t hb[4];
    (void)std::fread(hb, 1, 4, f);
    const long header_len =
        hb[0] | (hb[1] << 8) | (hb[2] << 16) | (static_cast<long>(hb[3]) << 24);
    // First frame body: tag(1)+kind(1)+flags(2)+seq(8)+src(8)+cc(4)=24, then floats.
    const long pos = 12 + header_len + 24 + 1; // second byte of first excitation float
    std::fseek(f, pos, SEEK_SET);
    int c = std::fgetc(f);
    std::fseek(f, pos, SEEK_SET);
    std::fputc(c ^ 0xFF, f);
    std::fclose(f);

    RecordingReader rd;
    ReadStatus st = rd.load(path);
    check(st == ReadStatus::CrcMismatch, "crc mismatch detected");
    check(rd.footer_present(), "footer still present");
}

// Identity verification against a runtime manifest expectation.
static void test_verify_identity() {
    const uint32_t nch = 6;
    const std::string path = tmp_path("verify");
    {
        RecordingWriter w;
        check(w.open(path, make_header(nch, false)), "open");
        check(w.write_frame(make_frame(nch, 1, 0.1f)), "wf");
        check(w.finalize(), "finalize");
    }
    RecordingReader rd;
    check(rd.load(path) == ReadStatus::Ok, "load ok");

    RecordingReader::Expectation good;
    good.model_id = "myoElbow";
    good.model_hash = "0123456789abcdef";
    good.channel_count = nch;
    good.channel_names = {"ch0", "ch1", "ch2", "ch3", "ch4", "ch5"};
    good.activation_interval_s = 0.010;
    check(rd.verify(good).ok, "matching expectation verifies");

    RecordingReader::Expectation bad_model = good;
    bad_model.model_id = "myoArm";
    check(!rd.verify(bad_model).ok, "wrong model id rejected");

    RecordingReader::Expectation bad_hash = good;
    bad_hash.model_hash = "ffffffffffffffff";
    check(!rd.verify(bad_hash).ok, "wrong model hash rejected");

    RecordingReader::Expectation bad_count = good;
    bad_count.channel_count = 5;
    check(!rd.verify(bad_count).ok, "wrong channel count rejected");

    RecordingReader::Expectation bad_order = good;
    bad_order.channel_names = {"ch0", "ch1", "ch2", "ch3", "ch5", "ch4"};
    check(!rd.verify(bad_order).ok, "wrong channel order rejected");

    RecordingReader::Expectation bad_interval = good;
    bad_interval.activation_interval_s = 0.005;
    check(!rd.verify(bad_interval).ok, "wrong interval rejected");
}

// Bad magic / missing file are hard errors with empty record lists.
static void test_hard_errors() {
    RecordingReader rd;
    check(rd.load("definitely_not_a_file_12345.bactr") == ReadStatus::FileNotFound, "missing file");

    const std::string path = tmp_path("badmagic");
    std::FILE* f = std::fopen(path.c_str(), "wb");
    const char junk[] = "NOTABACTRfileatall.........";
    (void)std::fwrite(junk, 1, sizeof(junk), f);
    std::fclose(f);
    check(rd.load(path) == ReadStatus::BadMagic, "bad magic");
    check(rd.records().empty(), "no records on bad magic");
}

// Determinism: identical inputs produce byte-identical files.
static void test_deterministic_bytes() {
    const uint32_t nch = 4;
    auto write_one = [&](const std::string& path) {
        RecordingWriter w;
        RecordingHeader h = make_header(nch, false);
        h.created_wall_ns = std::nullopt; // reproducible: no wall clock in header
        w.open(path, h);
        for (uint64_t s = 1; s <= 10; ++s) w.write_frame(make_frame(nch, s, 0.05f * s));
        w.finalize();
    };
    const std::string a = tmp_path("det_a");
    const std::string b = tmp_path("det_b");
    write_one(a);
    write_one(b);
    auto slurp = [](const std::string& p) {
        std::FILE* f = std::fopen(p.c_str(), "rb");
        std::fseek(f, 0, SEEK_END);
        long n = std::ftell(f);
        std::fseek(f, 0, SEEK_SET);
        std::vector<uint8_t> v(static_cast<size_t>(n));
        (void)std::fread(v.data(), 1, v.size(), f);
        std::fclose(f);
        return v;
    };
    check(slurp(a) == slurp(b), "identical inputs -> identical bytes");
}

int main() {
    test_round_trip();
    test_validity_mask();
    test_submitted_vs_applied();
    test_truncation_no_footer();
    test_crc_mismatch();
    test_verify_identity();
    test_hard_errors();
    test_deterministic_bytes();

    if (g_failures == 0) {
        std::printf("all activation-recording tests passed\n");
        return 0;
    }
    std::fprintf(stderr, "%d activation-recording test(s) failed\n", g_failures);
    return 1;
}
