#include "vsat/core/iq_synchronizer.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace vsat {

namespace {

using Complex = std::complex<double>;

struct FrequencyOffsetEstimate {
    double offset_hz = 0.0;
    int order_hint = 0;
    double coherence = 0.0;
};

std::vector<float> matched_filter_taps(std::size_t samples_per_symbol) {
    const std::size_t tap_count = std::max<std::size_t>(1, samples_per_symbol);
    std::vector<float> taps(tap_count, 1.0f);
    if (tap_count == 1) {
        return taps;
    }

    for (std::size_t index = 0; index < tap_count; ++index) {
        const double phase =
            static_cast<double>(index) / static_cast<double>(tap_count - 1);
        taps[index] = static_cast<float>(std::max(
            0.05,
            std::pow(std::cos(phase * 3.14159265358979323846 * 0.5), 2.0)));
    }

    double energy = 0.0;
    for (float tap : taps) {
        energy += static_cast<double>(tap) * static_cast<double>(tap);
    }
    const double scale = energy > 0.0 ? std::sqrt(energy) : 1.0;
    for (float& tap : taps) {
        tap = static_cast<float>(tap / scale);
    }

    return taps;
}

std::vector<std::complex<float>> matched_filter_symbols(
    const std::vector<std::complex<float>>& samples,
    std::size_t samples_per_symbol,
    std::size_t timing_phase,
    const std::vector<float>& taps) {
    std::vector<std::complex<float>> filtered;
    if (samples.empty() || taps.empty()) {
        return filtered;
    }

    const std::size_t stride = std::max<std::size_t>(1, samples_per_symbol);
    for (std::size_t start = timing_phase; start + stride <= samples.size(); start += stride) {
        std::complex<double> accum(0.0, 0.0);
        for (std::size_t tap_index = 0; tap_index < stride; ++tap_index) {
            accum += std::complex<double>(samples[start + tap_index].real(),
                                          samples[start + tap_index].imag()) *
                     static_cast<double>(taps[stride - 1 - tap_index]);
        }
        filtered.push_back(static_cast<std::complex<float>>(accum));
    }
    return filtered;
}

double mean_power(const std::vector<std::complex<float>>& samples) {
    if (samples.empty()) {
        return 0.0;
    }

    double sum = 0.0;
    for (const auto& sample : samples) {
        sum += std::norm(sample);
    }
    return sum / static_cast<double>(samples.size());
}

std::vector<std::complex<float>> normalize_samples(std::vector<std::complex<float>> samples) {
    if (samples.empty()) {
        return samples;
    }

    Complex mean(0.0, 0.0);
    for (const auto& sample : samples) {
        mean += Complex(sample.real(), sample.imag());
    }
    mean /= static_cast<double>(samples.size());

    double average_power = 0.0;
    for (auto& sample : samples) {
        sample -= static_cast<std::complex<float>>(mean);
        average_power += std::norm(sample);
    }

    average_power /= static_cast<double>(samples.size());
    const double scale = average_power > 0.0 ? std::sqrt(average_power) : 1.0;

    for (auto& sample : samples) {
        sample /= static_cast<float>(scale);
    }

    return samples;
}

std::pair<int, Complex> estimate_phase_order(const std::vector<std::complex<float>>& normalized_symbols) {
    int best_order = 2;
    Complex best_moment(0.0, 0.0);
    double best_coherence = -1.0;

    const int candidate_orders[] = {2, 4, 8};
    for (const int order : candidate_orders) {
        Complex moment(0.0, 0.0);
        std::size_t count = 0;

        for (const auto& sample : normalized_symbols) {
            const double magnitude = std::abs(sample);
            if (magnitude <= 1e-6) {
                continue;
            }

            const Complex unit = Complex(sample.real(), sample.imag()) / magnitude;
            moment += std::pow(unit, order);
            ++count;
        }

        if (count == 0) {
            continue;
        }

        moment /= static_cast<double>(count);
        const double coherence = std::abs(moment);
        if (coherence > best_coherence) {
            best_coherence = coherence;
            best_order = order;
            best_moment = moment;
        }
    }

    return {best_order, best_moment};
}

FrequencyOffsetEstimate estimate_symbol_rate_frequency_offset(
    const std::vector<std::complex<float>>& samples,
    double sample_rate_hz) {
    FrequencyOffsetEstimate best;
    if (samples.size() < 2 || sample_rate_hz <= 0.0) {
        return best;
    }

    const int candidate_orders[] = {2, 4, 8};
    for (const int order : candidate_orders) {
        Complex correlation(0.0, 0.0);
        std::size_t count = 0;

        for (std::size_t index = 1; index < samples.size(); ++index) {
            const double previous_magnitude = std::abs(samples[index - 1]);
            const double current_magnitude = std::abs(samples[index]);
            if (previous_magnitude <= 1e-6 || current_magnitude <= 1e-6) {
                continue;
            }

            const Complex previous_unit =
                Complex(samples[index - 1].real(), samples[index - 1].imag()) / previous_magnitude;
            const Complex current_unit =
                Complex(samples[index].real(), samples[index].imag()) / current_magnitude;
            correlation +=
                std::pow(current_unit, order) * std::conj(std::pow(previous_unit, order));
            ++count;
        }

        if (count == 0) {
            continue;
        }

        const double coherence = std::abs(correlation) / static_cast<double>(count);
        if (coherence <= best.coherence) {
            continue;
        }

        best.coherence = coherence;
        best.order_hint = order;
        best.offset_hz =
            (std::arg(correlation) / static_cast<double>(order)) * sample_rate_hz /
            (2.0 * 3.14159265358979323846);
    }

    return best;
}

FrequencyOffsetEstimate estimate_oversampled_frequency_offset(
    const std::vector<std::complex<float>>& samples,
    double sample_rate_hz,
    std::size_t samples_per_symbol) {
    FrequencyOffsetEstimate best;
    if (samples.size() < 2 || sample_rate_hz <= 0.0 || samples_per_symbol <= 1) {
        return best;
    }

    for (std::size_t boundary_phase = 0; boundary_phase < samples_per_symbol; ++boundary_phase) {
        Complex correlation(0.0, 0.0);
        std::size_t count = 0;

        for (std::size_t start = boundary_phase;
             start + samples_per_symbol <= samples.size();
             start += samples_per_symbol) {
            for (std::size_t offset = 1; offset < samples_per_symbol; ++offset) {
                const std::complex<float>& previous = samples[start + offset - 1];
                const std::complex<float>& current = samples[start + offset];
                correlation += Complex(current.real(), current.imag()) *
                               std::conj(Complex(previous.real(), previous.imag()));
                ++count;
            }
        }

        if (count == 0) {
            continue;
        }

        const double coherence = std::abs(correlation) / static_cast<double>(count);
        if (coherence <= best.coherence) {
            continue;
        }

        best.offset_hz =
            std::arg(correlation) * sample_rate_hz / (2.0 * 3.14159265358979323846);
        best.order_hint = 1;
        best.coherence = coherence;
    }

    return best;
}

std::vector<std::complex<float>> apply_frequency_correction(
    std::vector<std::complex<float>> samples,
    double sample_rate_hz,
    double frequency_offset_hz) {
    if (samples.empty() || sample_rate_hz <= 0.0 || std::abs(frequency_offset_hz) <= 1e-9) {
        return samples;
    }

    const double angular_step =
        -2.0 * 3.14159265358979323846 * frequency_offset_hz / sample_rate_hz;
    for (std::size_t index = 0; index < samples.size(); ++index) {
        samples[index] *=
            std::polar(1.0f, static_cast<float>(angular_step * static_cast<double>(index)));
    }
    return samples;
}

}  // namespace

SynchronizedIQ IQSynchronizer::synchronize(
    const SpectrumFrame& frame,
    const DetectionRegion& detection) const {
    SynchronizedIQ result;
    if (frame.iq_slices.empty()) {
        return result;
    }

    const IQSlice* best_slice = nullptr;
    double best_delta_hz = std::numeric_limits<double>::infinity();

    for (const IQSlice& slice : frame.iq_slices) {
        const double delta_hz = std::abs(slice.center_frequency_hz - detection.center_frequency_hz);
        if (delta_hz < best_delta_hz) {
            best_delta_hz = delta_hz;
            best_slice = &slice;
        }
    }

    if (best_slice == nullptr || best_slice->samples.empty()) {
        return result;
    }

    const std::size_t stride = std::max<std::size_t>(1, best_slice->samples_per_symbol);
    const FrequencyOffsetEstimate coarse_frequency_offset =
        estimate_oversampled_frequency_offset(best_slice->samples, best_slice->sample_rate_hz, stride);
    const std::vector<std::complex<float>> coarse_corrected_samples = apply_frequency_correction(
        best_slice->samples,
        best_slice->sample_rate_hz,
        coarse_frequency_offset.offset_hz);
    const std::vector<float> taps = matched_filter_taps(stride);
    std::size_t best_phase = 0;
    double best_metric = -1.0;
    std::vector<std::complex<float>> best_symbols;

    for (std::size_t phase = 0; phase < stride; ++phase) {
        const std::vector<std::complex<float>> symbols =
            matched_filter_symbols(coarse_corrected_samples, stride, phase, taps);
        const double metric = mean_power(symbols);
        if (metric > best_metric) {
            best_metric = metric;
            best_phase = phase;
            best_symbols = symbols;
        }
    }

    const double symbol_rate_hz = best_slice->sample_rate_hz / static_cast<double>(stride);
    const FrequencyOffsetEstimate residual_frequency_offset =
        estimate_symbol_rate_frequency_offset(best_symbols, symbol_rate_hz);
    const bool use_residual_frequency_offset = residual_frequency_offset.coherence >= 0.20;
    std::vector<std::complex<float>> frequency_corrected_symbols = apply_frequency_correction(
        std::move(best_symbols),
        symbol_rate_hz,
        use_residual_frequency_offset ? residual_frequency_offset.offset_hz : 0.0);

    std::vector<std::complex<float>> normalized = normalize_samples(std::move(frequency_corrected_symbols));
    const auto [phase_order, phase_moment] = estimate_phase_order(normalized);
    const double phase_rotation = std::arg(phase_moment) / static_cast<double>(phase_order);
    const std::complex<float> rotation =
        std::polar(1.0f, static_cast<float>(-phase_rotation));

    for (auto& sample : normalized) {
        sample *= rotation;
    }

    result.valid = !normalized.empty();
    result.symbols = std::move(normalized);
    result.sample_rate_hz = symbol_rate_hz;
    result.center_frequency_hz = best_slice->center_frequency_hz;
    result.frequency_order_hint =
        (use_residual_frequency_offset &&
         residual_frequency_offset.coherence >= coarse_frequency_offset.coherence)
            ? residual_frequency_offset.order_hint
            : coarse_frequency_offset.order_hint;
    result.frequency_offset_hz =
        coarse_frequency_offset.offset_hz +
        (use_residual_frequency_offset ? residual_frequency_offset.offset_hz : 0.0);
    result.frequency_coherence =
        use_residual_frequency_offset
            ? std::max(coarse_frequency_offset.coherence, residual_frequency_offset.coherence)
            : coarse_frequency_offset.coherence;
    result.timing_phase = static_cast<int>(best_phase);
    result.phase_order_hint = phase_order;
    result.phase_rotation_rad = phase_rotation;
    result.timing_metric = best_metric;
    return result;
}

}  // namespace vsat
