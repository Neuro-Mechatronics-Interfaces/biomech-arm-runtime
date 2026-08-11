#include "inverse/cmc_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace biomech::inverse {
namespace {

bool finite_array(const double* values, size_t count) {
    if (!values) return false;
    for (size_t i = 0; i < count; ++i)
        if (!std::isfinite(values[i])) return false;
    return true;
}

double timestamp_delta_seconds(int64_t value, int64_t origin) {
    if (value >= origin) {
        const uint64_t delta = static_cast<uint64_t>(value) - static_cast<uint64_t>(origin);
        return static_cast<double>(delta) * 1e-9;
    }
    const uint64_t delta = static_cast<uint64_t>(origin) - static_cast<uint64_t>(value);
    return -static_cast<double>(delta) * 1e-9;
}

bool solve_dense(std::vector<double>& a, std::vector<double>& b, uint32_t n) {
    for (uint32_t col = 0; col < n; ++col) {
        uint32_t pivot = col;
        double best = std::fabs(a[static_cast<size_t>(col) * n + col]);
        for (uint32_t row = col + 1; row < n; ++row) {
            const double value = std::fabs(a[static_cast<size_t>(row) * n + col]);
            if (value > best) {
                best = value;
                pivot = row;
            }
        }
        if (!(best > 1e-18)) return false;
        if (pivot != col) {
            for (uint32_t k = 0; k < n; ++k)
                std::swap(a[static_cast<size_t>(pivot) * n + k],
                          a[static_cast<size_t>(col) * n + k]);
            std::swap(b[pivot], b[col]);
        }
        const double diagonal = a[static_cast<size_t>(col) * n + col];
        for (uint32_t row = col + 1; row < n; ++row) {
            const double factor = a[static_cast<size_t>(row) * n + col] / diagonal;
            for (uint32_t k = col; k < n; ++k)
                a[static_cast<size_t>(row) * n + k] -= factor * a[static_cast<size_t>(col) * n + k];
            b[row] -= factor * b[col];
        }
    }
    for (uint32_t row = n; row-- > 0;) {
        double value = b[row];
        for (uint32_t k = row + 1; k < n; ++k) value -= a[static_cast<size_t>(row) * n + k] * b[k];
        b[row] = value / a[static_cast<size_t>(row) * n + row];
    }
    return true;
}

}  // namespace

bool local_polynomial_derivatives(const double* samples, const int64_t* timestamps_ns,
                                  uint32_t nframes, uint32_t dimensions, uint32_t window,
                                  uint32_t polynomial_order, double* out_velocity,
                                  double* out_acceleration) {
    if (!samples || !timestamps_ns || !out_velocity || !out_acceleration || nframes < 3 ||
        dimensions == 0 || window < 3 || polynomial_order < 2 || polynomial_order > 5 ||
        window <= polynomial_order ||
        !finite_array(samples, static_cast<size_t>(nframes) * dimensions))
        return false;
    for (uint32_t i = 1; i < nframes; ++i)
        if (timestamps_ns[i] <= timestamps_ns[i - 1]) return false;

    const uint32_t used_window = std::min(window, nframes);
    const uint32_t order = std::min(polynomial_order, used_window - 1);
    if (order < 2) return false;
    const uint32_t coefficients = order + 1;
    const uint32_t half = used_window / 2;
    std::vector<double> normal(static_cast<size_t>(coefficients) * coefficients);
    std::vector<double> rhs(coefficients);
    std::vector<double> powers(2 * order + 1);

    for (uint32_t frame = 0; frame < nframes; ++frame) {
        uint32_t begin = frame > half ? frame - half : 0;
        if (begin + used_window > nframes) begin = nframes - used_window;
        const uint32_t end = begin + used_window;

        double time_scale = 0.0;
        for (uint32_t sample = begin; sample < end; ++sample) {
            const double t =
                std::fabs(timestamp_delta_seconds(timestamps_ns[sample], timestamps_ns[frame]));
            time_scale = std::max(time_scale, t);
        }
        if (!(time_scale > 0.0)) return false;

        std::fill(normal.begin(), normal.end(), 0.0);
        for (uint32_t sample = begin; sample < end; ++sample) {
            const double t =
                timestamp_delta_seconds(timestamps_ns[sample], timestamps_ns[frame]) / time_scale;
            powers[0] = 1.0;
            for (uint32_t p = 1; p <= 2 * order; ++p) powers[p] = powers[p - 1] * t;
            for (uint32_t row = 0; row < coefficients; ++row)
                for (uint32_t col = 0; col < coefficients; ++col)
                    normal[static_cast<size_t>(row) * coefficients + col] += powers[row + col];
        }

        for (uint32_t dim = 0; dim < dimensions; ++dim) {
            std::fill(rhs.begin(), rhs.end(), 0.0);
            for (uint32_t sample = begin; sample < end; ++sample) {
                const double t =
                    timestamp_delta_seconds(timestamps_ns[sample], timestamps_ns[frame]) /
                    time_scale;
                double power = 1.0;
                const double y = samples[static_cast<size_t>(sample) * dimensions + dim];
                for (uint32_t p = 0; p < coefficients; ++p) {
                    rhs[p] += power * y;
                    power *= t;
                }
            }
            std::vector<double> system = normal;
            std::vector<double> coefficients_out = rhs;
            if (!solve_dense(system, coefficients_out, coefficients)) return false;
            out_velocity[static_cast<size_t>(frame) * dimensions + dim] =
                coefficients_out[1] / time_scale;
            out_acceleration[static_cast<size_t>(frame) * dimensions + dim] =
                2.0 * coefficients_out[2] / (time_scale * time_scale);
        }
    }
    return finite_array(out_velocity, static_cast<size_t>(nframes) * dimensions) &&
           finite_array(out_acceleration, static_cast<size_t>(nframes) * dimensions);
}

std::vector<CmcSegment> segment_speed_minima(const double* qvel, uint32_t nframes, uint32_t nv,
                                             uint32_t min_segment_frames,
                                             double relative_speed_threshold) {
    std::vector<CmcSegment> result;
    if (!qvel || nframes == 0 || nv == 0) return result;
    if (nframes == 1) return {{0, 0}};
    min_segment_frames = std::max(2u, min_segment_frames);
    relative_speed_threshold = std::clamp(relative_speed_threshold, 0.0, 1.0);

    std::vector<double> speed(nframes, 0.0);
    double maximum = 0.0;
    for (uint32_t frame = 0; frame < nframes; ++frame) {
        double squared = 0.0;
        for (uint32_t dof = 0; dof < nv; ++dof) {
            const double v = qvel[static_cast<size_t>(frame) * nv + dof];
            squared += v * v;
        }
        speed[frame] = std::sqrt(squared);
        maximum = std::max(maximum, speed[frame]);
    }
    if (!(maximum > std::numeric_limits<double>::epsilon())) return {{0, nframes - 1}};
    const double threshold = relative_speed_threshold * maximum;

    std::vector<uint32_t> cuts;
    uint32_t i = 1;
    while (i + 1 < nframes) {
        if (speed[i] > threshold) {
            ++i;
            continue;
        }
        const uint32_t run_begin = i;
        while (i + 1 < nframes && speed[i] <= threshold) ++i;
        const uint32_t run_end = i - 1;
        uint32_t valley = run_begin;
        for (uint32_t k = run_begin + 1; k <= run_end; ++k) {
            if (speed[k] < speed[valley])
                valley = k;
            else if (speed[k] == speed[valley])
                valley = (run_begin + run_end) / 2;
        }
        const uint32_t previous_start = cuts.empty() ? 0 : cuts.back() + 1;
        const bool left_long_enough = valley + 1 >= previous_start + min_segment_frames;
        const bool right_long_enough = nframes >= valley + 1 + min_segment_frames;
        if (left_long_enough && right_long_enough) cuts.push_back(valley);
    }

    uint32_t start = 0;
    for (uint32_t cut : cuts) {
        result.push_back({start, cut});
        start = cut + 1;
    }
    result.push_back({start, nframes - 1});
    return result;
}

void computed_torque_acceleration(const double* qacc_ref, const double* qvel_ref,
                                  const double* qvel_actual, const double* qpos_error, uint32_t nv,
                                  double kp, double kv, double* out_qacc) {
    for (uint32_t i = 0; i < nv; ++i)
        out_qacc[i] = qacc_ref[i] + kv * (qvel_ref[i] - qvel_actual[i]) + kp * qpos_error[i];
}

}  // namespace biomech::inverse
