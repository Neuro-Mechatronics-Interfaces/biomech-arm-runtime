// End-to-end ABI-minor-8 CMC trajectory test against packaged myoElbow.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "biomech/biomech_api.h"

namespace {
int failures = 0;
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

long manifest_count(const std::string& json, const char* key) {
    const std::string needle = std::string("\"") + key + "\":";
    size_t position = json.find(needle);
    if (position == std::string::npos) return -1;
    position += needle.size();
    return std::strtol(json.c_str() + position, nullptr, 10);
}

BioConfig config_for(const char* xml) {
    BioConfig config{};
    config.struct_size = sizeof(config);
    config.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    config.model_xml_path = xml;
    config.activation_interval_s = 0.010;
    config.start_running = 0;
    return config;
}

std::vector<double> poll_qpos(BioHandle* handle) {
    BioStateFrame state{};
    state.struct_size = sizeof(state);
    if (bio_poll_state(handle, &state) != BIO_OK) return {};
    return std::vector<double>(state.qpos, state.qpos + state.qpos_count);
}

void submit_and_step(BioHandle* handle, uint64_t sequence, int64_t time_ns,
                     const std::vector<float>& activation) {
    BioActivationFrame frame{};
    frame.sequence = sequence;
    frame.source_time_ns = time_ns;
    frame.channel_count = static_cast<uint32_t>(activation.size());
    frame.excitation = activation.data();
    check(bio_submit_activation(handle, &frame) == BIO_OK, "activation submitted");
    check(bio_step_frame(handle, 1) == BIO_OK, "paused frame stepped");
}

double replay_rms(BioHandle* handle, const std::vector<double>& reference, uint32_t nframes,
                  uint32_t nq, uint32_t nu, const std::vector<double>& activation) {
    bio_reset(handle, nullptr);
    double squared = 0.0;
    uint64_t count = 0;
    for (uint32_t frame = 0; frame < nframes; ++frame) {
        const std::vector<double> actual = poll_qpos(handle);
        for (uint32_t q = 0; q < nq; ++q) {
            const double error = actual[q] - reference[static_cast<size_t>(frame) * nq + q];
            squared += error * error;
            ++count;
        }
        if (frame + 1 < nframes) {
            std::vector<float> command(nu);
            for (uint32_t actuator = 0; actuator < nu; ++actuator)
                command[actuator] =
                    static_cast<float>(activation[static_cast<size_t>(frame) * nu + actuator]);
            submit_and_step(handle, frame + 1, static_cast<int64_t>(frame + 1) * 10'000'000,
                            command);
        }
    }
    return std::sqrt(squared / static_cast<double>(count));
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <model.xml>\n", argv[0]);
        return 2;
    }
    check(((bio_abi_version() >> 8) & 0xffu) >= 8, "ABI minor >= 8");

    int status = BIO_OK;
    BioConfig config = config_for(argv[1]);
    BioHandle* handle = bio_create(&config, &status);
    if (!handle) {
        std::fprintf(stderr, "bio_create failed: %d\n", status);
        return 1;
    }

    size_t manifest_size = 0;
    bio_get_manifest(handle, nullptr, &manifest_size);
    std::string manifest(manifest_size, '\0');
    bio_get_manifest(handle, manifest.data(), &manifest_size);
    const uint32_t nq = static_cast<uint32_t>(manifest_count(manifest, "nq"));
    const uint32_t nv = static_cast<uint32_t>(manifest_count(manifest, "nv"));
    const uint32_t nu = static_cast<uint32_t>(manifest_count(manifest, "nu"));
    check(nq == 1 && nv == 1 && nu == 6, "myoElbow dimensions are 1/1/6");
    check(manifest.find("\"schema_version\": 4") != std::string::npos, "manifest schema 4");
    check(manifest.find("\"cmc_activation_trajectory\"") != std::string::npos,
          "manifest advertises CMC trajectory capability");

    // Forward-simulate known AG1 -> ANT -> AG2 excitation. Capture the posture at
    // each input-aligned instant before applying that frame's command.
    constexpr uint32_t nframes = 80;
    std::vector<double> qpos(static_cast<size_t>(nframes) * nq);
    std::vector<int64_t> time(nframes);
    std::vector<float> command(nu, 0.0f);
    for (uint32_t frame = 0; frame < nframes; ++frame) {
        const std::vector<double> current = poll_qpos(handle);
        std::copy(current.begin(), current.end(), qpos.begin() + static_cast<size_t>(frame) * nq);
        time[frame] = static_cast<int64_t>(frame) * 10'000'000;
        std::fill(command.begin(), command.end(), 0.0f);
        if (frame < 22) {
            for (uint32_t i = 3; i < 6; ++i) command[i] = 0.55f;  // flexor acceleration
        } else if (frame < 43) {
            for (uint32_t i = 0; i < 3; ++i) command[i] = 0.35f;  // extensor braking
        } else if (frame < 62) {
            for (uint32_t i = 3; i < 6; ++i) command[i] = 0.12f;  // flexor settle
        }
        if (frame + 1 < nframes) submit_and_step(handle, frame + 1, time[frame], command);
    }
    check(qpos.back() > 0.05, "known drive produces reachable flexion");

    BioSubMovement whole{sizeof(BioSubMovement), 0, nframes - 1, 0};
    BioCmcTrajectoryInput input{};
    input.struct_size = sizeof(input);
    input.nframes = nframes;
    input.nq = nq;
    input.nv = nv;
    input.qpos_frames = qpos.data();
    input.timestamps_ns = time.data();
    input.sub_movement_count = 1;
    input.sub_movements = &whole;
    BioCmcOptions options{};
    options.struct_size = sizeof(options);
    options.smoothing_window = 5;
    options.polynomial_order = 3;
    options.segmentation_mode = BIO_CMC_SEGMENT_CALLER;
    options.kp = 100.0;
    options.kv = 20.0;
    options.activation_substeps = 5;
    options.min_segment_frames = 3;
    options.speed_minima_threshold = 0.12;

    std::vector<double> recovered(static_cast<size_t>(nframes) * nu);
    std::vector<double> residual(nframes);
    std::vector<int64_t> aligned(nframes);
    BioCmcDiagnostics diag{};
    diag.struct_size = sizeof(diag);
    const std::vector<double> live_before = poll_qpos(handle);
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), residual.data(),
                                      nframes, aligned.data(), &diag);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE,
          "CMC returns OK or best-effort INFEASIBLE");
    check(std::all_of(
              recovered.begin(), recovered.end(),
              [](double value) { return std::isfinite(value) && value >= 0.0 && value <= 1.0; }),
          "every activation is written and clamped, including best effort");
    check(std::all_of(residual.begin(), residual.end(),
                      [](double value) { return std::isfinite(value) && value >= 0.0; }),
          "every per-frame tracking residual is written");
    check(diag.frame_count == nframes && diag.actuator_count == nu,
          "diagnostic output shape matches the trajectory");
    check(poll_qpos(handle) == live_before, "CMC does not mutate live state");
    check(aligned == time, "output timestamps align exactly to input");
    check(diag.first_input_time_ns == time.front() && diag.last_input_time_ns == time.back(),
          "diagnostic timeline endpoints align");
    check(diag.analysis_lookahead_frames == nframes - 1 &&
              diag.analysis_latency_ns == time.back() - time.front(),
          "whole-window acausal latency is reported");
    check(diag.sub_movement_count == 1, "caller whole-window segmentation reported");

    // Identify acceleration/deceleration from the captured kinematics themselves,
    // then require an extensor burst specifically in deceleration.
    double acceleration_extensor = 0.0;
    uint32_t acceleration_samples = 0;
    double peak_deceleration_extensor = 0.0;
    for (uint32_t frame = 1; frame + 1 < nframes; ++frame) {
        const double qacc = (qpos[frame + 1] - 2.0 * qpos[frame] + qpos[frame - 1]) / 0.0001;
        double extensor = 0.0;
        for (uint32_t i = 0; i < 3; ++i) extensor += recovered[static_cast<size_t>(frame) * nu + i];
        extensor /= 3.0;
        if (qacc > 1.0) {
            acceleration_extensor += extensor;
            ++acceleration_samples;
        }
        if (qacc < -1.0)
            peak_deceleration_extensor = std::max(peak_deceleration_extensor, extensor);
    }
    const double mean_acceleration_extensor =
        acceleration_samples ? acceleration_extensor / acceleration_samples : 0.0;
    check(acceleration_samples > 0, "captured trajectory contains acceleration frames");
    check(peak_deceleration_extensor > mean_acceleration_extensor + 0.01,
          "recovered antagonist burst is stronger during deceleration");
    check(mean_acceleration_extensor < 0.15,
          "extensor activation remains near zero during pure acceleration");

    const double rms = replay_rms(handle, qpos, nframes, nq, nu, recovered);
    std::printf(
        "CMC replay RMS %.6f rad; residual %.6f; infeasible=%u; ant(acc)=%.4f ant(decel)=%.4f\n",
        rms, diag.tracking_residual_rms, diag.infeasible_frame_count, mean_acceleration_extensor,
        peak_deceleration_extensor);
    check(rms < 0.12, "recovered activation reproduces reachable trajectory");

    // Caller partitioning is deterministic and does not smear across movements.
    BioSubMovement two[2] = {
        {sizeof(BioSubMovement), 0, 42, 0},
        {sizeof(BioSubMovement), 43, nframes - 1, 0},
    };
    input.sub_movement_count = 2;
    input.sub_movements = two;
    BioCmcDiagnostics two_diag{};
    two_diag.struct_size = sizeof(two_diag);
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                      &two_diag);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE,
          "two-sub-movement best-effort solve completes");
    check(two_diag.sub_movement_count == 2, "two caller sub-movements reported");

    // Runtime segmentation on two minimum-jerk flexion lobes separated by a pause.
    // Supplying exact qvel/qacc isolates segmentation/tracking from differentiation.
    std::vector<double> two_qpos(nframes, 0.0);
    std::vector<double> two_qvel(nframes, 0.0);
    std::vector<double> two_qacc(nframes, 0.0);
    auto minimum_jerk = [&](uint32_t begin, uint32_t end, double q0, double distance) {
        const double duration = static_cast<double>(end - begin) * 0.010;
        for (uint32_t frame = begin; frame <= end; ++frame) {
            const double u = static_cast<double>(frame - begin) / (end - begin);
            const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
            two_qpos[frame] = q0 + distance * (10.0 * u3 - 15.0 * u4 + 6.0 * u5);
            two_qvel[frame] = distance / duration * (30.0 * u2 - 60.0 * u3 + 30.0 * u4);
            two_qacc[frame] =
                distance / (duration * duration) * (60.0 * u - 180.0 * u2 + 120.0 * u3);
        }
    };
    minimum_jerk(0, 29, 0.0, 0.4);
    for (uint32_t frame = 30; frame < 40; ++frame) two_qpos[frame] = 0.4;
    minimum_jerk(40, 69, 0.4, 0.4);
    for (uint32_t frame = 70; frame < nframes; ++frame) two_qpos[frame] = 0.8;
    input.qpos_frames = two_qpos.data();
    input.qvel_frames = two_qvel.data();
    input.qacc_frames = two_qacc.data();
    input.sub_movement_count = 0;
    input.sub_movements = nullptr;
    options.segmentation_mode = BIO_CMC_SEGMENT_RUNTIME;
    options.min_segment_frames = 10;
    BioCmcDiagnostics runtime_segments{};
    runtime_segments.struct_size = sizeof(runtime_segments);
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                      &runtime_segments);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE,
          "runtime-segmented two-lobe solve completes");
    check(runtime_segments.sub_movement_count == 2,
          "runtime speed-minimum extraction finds two sub-movements");
    double first_flexor_peak = 0.0, second_flexor_peak = 0.0;
    for (uint32_t frame = 0; frame < 15; ++frame)
        for (uint32_t i = 3; i < 6; ++i)
            first_flexor_peak =
                std::max(first_flexor_peak, recovered[static_cast<size_t>(frame) * nu + i]);
    for (uint32_t frame = 40; frame < 55; ++frame)
        for (uint32_t i = 3; i < 6; ++i)
            second_flexor_peak =
                std::max(second_flexor_peak, recovered[static_cast<size_t>(frame) * nu + i]);
    check(first_flexor_peak > 0.01 && second_flexor_peak > 0.01,
          "two runtime sub-movements recover two agonist bursts");

    // Static free-space degeneracy: without a prior, minimum effort does not
    // invent simultaneous zero-net-torque stiffness. With an explicit prior the
    // baseline is present, but is caller-supplied rather than kinematically inferred.
    std::vector<double> held_qpos(nframes, qpos.front());
    std::vector<double> held_zero(nframes, 0.0);
    input.qpos_frames = held_qpos.data();
    input.qvel_frames = held_zero.data();
    input.qacc_frames = held_zero.data();
    options.segmentation_mode = BIO_CMC_SEGMENT_NONE;
    options.co_contraction_prior = 0.0;
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                      nullptr);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE, "static degeneracy solve completes");
    double maximum_opposing_minimum = 0.0;
    for (uint32_t frame = 0; frame < nframes; ++frame) {
        double extensor = 0.0, flexor = 0.0;
        for (uint32_t i = 0; i < 3; ++i) {
            extensor += recovered[static_cast<size_t>(frame) * nu + i];
            flexor += recovered[static_cast<size_t>(frame) * nu + i + 3];
        }
        maximum_opposing_minimum =
            std::max(maximum_opposing_minimum, std::min(extensor / 3.0, flexor / 3.0));
    }
    check(maximum_opposing_minimum < 0.02,
          "static minimum-effort result has no inferred simultaneous co-contraction");
    options.co_contraction_prior = 0.05;
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                      nullptr);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE, "explicit-prior solve completes");
    check(*std::min_element(recovered.begin(), recovered.end()) >= 0.05 - 1e-9,
          "explicit co-contraction prior injects the requested baseline");
    options.co_contraction_prior = 0.0;

    // Generation provenance advances after reset; a solve never stages state.
    const uint64_t generation_before = two_diag.model_generation;
    bio_reset(handle, nullptr);
    input.qpos_frames = qpos.data();
    input.qvel_frames = nullptr;
    input.qacc_frames = nullptr;
    input.sub_movement_count = 1;
    input.sub_movements = &whole;
    options.segmentation_mode = BIO_CMC_SEGMENT_CALLER;
    options.min_segment_frames = 3;
    BioCmcDiagnostics after_reset{};
    after_reset.struct_size = sizeof(after_reset);
    status = bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                      static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                      &after_reset);
    check(status == BIO_OK || status == BIO_ERR_INFEASIBLE, "post-reset solve completes");
    check(after_reset.model_generation > generation_before,
          "reset advances CMC generation provenance");

    // Robustness: short/invalid struct, mixed timeline, non-finite input, and short
    // output are rejected deterministically.
    BioCmcTrajectoryInput bad = input;
    bad.struct_size = 4;
    check(bio_solve_cmc_trajectory(handle, &bad, &options, recovered.data(),
                                   static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                   nullptr) == BIO_ERR_INVALID_ARGUMENT,
          "short input struct rejected");
    bad = input;
    bad.nframes = 2;
    check(bio_solve_cmc_trajectory(handle, &bad, &options, recovered.data(),
                                   static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                   nullptr) == BIO_ERR_INVALID_ARGUMENT,
          "too-short trajectory rejected");
    std::vector<int64_t> mixed = time;
    mixed[20] = mixed[19];
    bad = input;
    bad.timestamps_ns = mixed.data();
    check(bio_solve_cmc_trajectory(handle, &bad, &options, recovered.data(),
                                   static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                   nullptr) == BIO_ERR_INVALID_ARGUMENT,
          "non-increasing timestamps rejected");
    std::vector<double> nonfinite = qpos;
    nonfinite[10] = std::numeric_limits<double>::quiet_NaN();
    bad = input;
    bad.qpos_frames = nonfinite.data();
    check(bio_solve_cmc_trajectory(handle, &bad, &options, recovered.data(),
                                   static_cast<uint32_t>(recovered.size()), nullptr, 0, nullptr,
                                   nullptr) == BIO_ERR_INVALID_ARGUMENT,
          "non-finite qpos rejected");
    check(bio_solve_cmc_trajectory(handle, &input, &options, recovered.data(),
                                   static_cast<uint32_t>(recovered.size() - 1), nullptr, 0, nullptr,
                                   nullptr) == BIO_ERR_INVALID_ARGUMENT,
          "short activation output rejected");

    bio_destroy(handle);
    if (failures == 0) {
        std::printf("OK: CMC trajectory ABI\n");
        return 0;
    }
    std::fprintf(stderr, "%d failure(s)\n", failures);
    return 1;
}
