#include "vsat/core/constellation_feature_extractor.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numeric>
#include <vector>

namespace vsat {

namespace {

using Complex = std::complex<double>;

std::vector<Complex> normalize_constellation(std::vector<Complex> points) {
    if (points.empty()) {
        return points;
    }

    double average_power = 0.0;
    for (const Complex& point : points) {
        average_power += std::norm(point);
    }
    average_power /= static_cast<double>(points.size());
    const double scale = average_power > 0.0 ? std::sqrt(average_power) : 1.0;

    for (Complex& point : points) {
        point /= scale;
    }
    return points;
}

std::vector<Complex> reference_constellation(ModulationType type) {
    const double pi = 3.14159265358979323846;
    std::vector<Complex> points;

    switch (type) {
    case ModulationType::BPSK:
        points = {Complex(-1.0, 0.0), Complex(1.0, 0.0)};
        break;
    case ModulationType::QPSK:
        points = {
            Complex(-1.0, -1.0), Complex(-1.0, 1.0),
            Complex(1.0, -1.0), Complex(1.0, 1.0)};
        for (Complex& point : points) {
            point /= std::sqrt(2.0);
        }
        break;
    case ModulationType::PSK8:
        for (int index = 0; index < 8; ++index) {
            const double angle = 2.0 * pi * static_cast<double>(index) / 8.0;
            points.emplace_back(std::cos(angle), std::sin(angle));
        }
        break;
    case ModulationType::APSK16: {
        constexpr double inner_radius = 1.0;
        constexpr double outer_radius = 2.85;
        for (int index = 0; index < 4; ++index) {
            const double angle = pi * 0.25 + 2.0 * pi * static_cast<double>(index) / 4.0;
            points.emplace_back(inner_radius * std::cos(angle), inner_radius * std::sin(angle));
        }
        for (int index = 0; index < 12; ++index) {
            const double angle = pi / 12.0 + 2.0 * pi * static_cast<double>(index) / 12.0;
            points.emplace_back(outer_radius * std::cos(angle), outer_radius * std::sin(angle));
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::APSK32: {
        constexpr double inner_radius = 1.0;
        constexpr double middle_radius = 2.54;
        constexpr double outer_radius = 4.33;
        for (int index = 0; index < 4; ++index) {
            const double angle = pi * 0.25 + 2.0 * pi * static_cast<double>(index) / 4.0;
            points.emplace_back(inner_radius * std::cos(angle), inner_radius * std::sin(angle));
        }
        for (int index = 0; index < 12; ++index) {
            const double angle = pi / 12.0 + 2.0 * pi * static_cast<double>(index) / 12.0;
            points.emplace_back(middle_radius * std::cos(angle), middle_radius * std::sin(angle));
        }
        for (int index = 0; index < 16; ++index) {
            const double angle = pi / 16.0 + 2.0 * pi * static_cast<double>(index) / 16.0;
            points.emplace_back(outer_radius * std::cos(angle), outer_radius * std::sin(angle));
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::QAM16: {
        const double levels[] = {-3.0, -1.0, 1.0, 3.0};
        for (double i : levels) {
            for (double q : levels) {
                points.emplace_back(i, q);
            }
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::QAM64: {
        const double levels[] = {-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0};
        for (double i : levels) {
            for (double q : levels) {
                points.emplace_back(i, q);
            }
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    default:
        break;
    }

    return points;
}

double nearest_constellation_mse(
    const std::vector<std::complex<float>>& samples,
    const std::vector<Complex>& reference) {
    if (samples.empty() || reference.empty()) {
        return std::numeric_limits<double>::infinity();
    }

    double total_error = 0.0;
    for (const auto& sample : samples) {
        const Complex point(sample.real(), sample.imag());
        double min_error = std::numeric_limits<double>::infinity();
        for (const Complex& ref : reference) {
            min_error = std::min(min_error, std::norm(point - ref));
        }
        total_error += min_error;
    }

    return total_error / static_cast<double>(samples.size());
}

}  // namespace

ConstellationFeatures ConstellationFeatureExtractor::extract(const SynchronizedIQ& synchronized_iq) const {
    ConstellationFeatures features;
    if (!synchronized_iq.valid || synchronized_iq.symbols.empty()) {
        return features;
    }

    features.has_iq = true;
    features.frequency_order_hint = synchronized_iq.frequency_order_hint;
    features.frequency_offset_hz = synchronized_iq.frequency_offset_hz;
    features.frequency_coherence = synchronized_iq.frequency_coherence;
    features.timing_phase = synchronized_iq.timing_phase;
    features.phase_order_hint = synchronized_iq.phase_order_hint;
    features.phase_rotation_rad = synchronized_iq.phase_rotation_rad;
    features.timing_metric = synchronized_iq.timing_metric;

    const std::vector<std::complex<float>>& normalized = synchronized_iq.symbols;

    std::vector<double> amplitudes;
    amplitudes.reserve(normalized.size());
    std::vector<double> phases;
    phases.reserve(normalized.size());

    for (const auto& sample : normalized) {
        amplitudes.push_back(std::abs(sample));
        phases.push_back(std::atan2(sample.imag(), sample.real()));
    }

    features.amplitude_mean =
        std::accumulate(amplitudes.begin(), amplitudes.end(), 0.0) / static_cast<double>(amplitudes.size());

    if (amplitudes.size() > 1) {
        double sum = 0.0;
        for (double value : amplitudes) {
            const double delta = value - features.amplitude_mean;
            sum += delta * delta;
        }
        features.amplitude_std = std::sqrt(sum / static_cast<double>(amplitudes.size()));
    }

    if (phases.size() > 1) {
        const double phase_mean =
            std::accumulate(phases.begin(), phases.end(), 0.0) / static_cast<double>(phases.size());
        double sum = 0.0;
        for (double value : phases) {
            const double delta = value - phase_mean;
            sum += delta * delta;
        }
        features.phase_dispersion = std::sqrt(sum / static_cast<double>(phases.size()));
    }

    {
        constexpr int amplitude_bins = 16;
        int counts[amplitude_bins] = {};
        const double max_amplitude = *std::max_element(amplitudes.begin(), amplitudes.end());
        const double safe_max = max_amplitude > 1e-6 ? max_amplitude : 1.0;
        for (double amplitude : amplitudes) {
            int bin = static_cast<int>(std::floor((amplitude / safe_max) * amplitude_bins));
            if (bin < 0) {
                bin = 0;
            }
            if (bin >= amplitude_bins) {
                bin = amplitude_bins - 1;
            }
            ++counts[bin];
        }

        const int occupancy_threshold = std::max<int>(2, static_cast<int>(normalized.size() * 0.04));
        for (int index = 0; index < amplitude_bins; ++index) {
            if (counts[index] < occupancy_threshold) {
                continue;
            }

            const int left = (index > 0) ? counts[index - 1] : 0;
            const int right = (index + 1 < amplitude_bins) ? counts[index + 1] : 0;
            if (counts[index] >= left && counts[index] >= right) {
                ++features.amplitude_peak_count;
            }
        }
    }

    {
        constexpr int phase_bins = 8;
        int counts[phase_bins] = {};
        for (double phase : phases) {
            const double wrapped = (phase + 3.14159265358979323846) / (2.0 * 3.14159265358979323846);
            int bin = static_cast<int>(std::floor(wrapped * phase_bins));
            if (bin < 0) {
                bin = 0;
            }
            if (bin >= phase_bins) {
                bin = phase_bins - 1;
            }
            ++counts[bin];
        }

        const int occupancy_threshold = std::max<int>(1, static_cast<int>(normalized.size() * 0.06));
        for (int count : counts) {
            if (count >= occupancy_threshold) {
                ++features.phase_bin_count;
            }
        }
    }

    {
        constexpr int radial_bins = 10;
        int counts[radial_bins] = {};
        const double max_amplitude = *std::max_element(amplitudes.begin(), amplitudes.end());
        const double safe_max = max_amplitude > 1e-6 ? max_amplitude : 1.0;
        for (double amplitude : amplitudes) {
            int bin = static_cast<int>(std::floor((amplitude / safe_max) * radial_bins));
            if (bin < 0) {
                bin = 0;
            }
            if (bin >= radial_bins) {
                bin = radial_bins - 1;
            }
            ++counts[bin];
        }

        const int occupancy_threshold = std::max<int>(1, static_cast<int>(normalized.size() * 0.06));
        for (int count : counts) {
            if (count >= occupancy_threshold) {
                ++features.radial_bin_count;
            }
        }
    }

    features.mse_bpsk = nearest_constellation_mse(normalized, reference_constellation(ModulationType::BPSK));
    features.mse_qpsk = nearest_constellation_mse(normalized, reference_constellation(ModulationType::QPSK));
    features.mse_8psk = nearest_constellation_mse(normalized, reference_constellation(ModulationType::PSK8));
    features.mse_16apsk = nearest_constellation_mse(normalized, reference_constellation(ModulationType::APSK16));
    features.mse_32apsk = nearest_constellation_mse(normalized, reference_constellation(ModulationType::APSK32));
    features.mse_16qam = nearest_constellation_mse(normalized, reference_constellation(ModulationType::QAM16));
    features.mse_64qam = nearest_constellation_mse(normalized, reference_constellation(ModulationType::QAM64));

    return features;
}

}  // namespace vsat
