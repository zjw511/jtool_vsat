#include "vsat/core/synthetic_signal.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <utility>
#include <vector>

namespace vsat {

namespace {

using Complex = std::complex<float>;

std::vector<Complex> normalize_constellation(std::vector<Complex> points) {
    if (points.empty()) {
        return points;
    }

    double average_power = 0.0;
    for (const Complex& point : points) {
        average_power += std::norm(point);
    }
    average_power /= static_cast<double>(points.size());
    const float scale = static_cast<float>(average_power > 0.0 ? std::sqrt(average_power) : 1.0);

    for (Complex& point : points) {
        point /= scale;
    }
    return points;
}

std::vector<float> pulse_shape(std::size_t samples_per_symbol) {
    const std::size_t count = std::max<std::size_t>(1, samples_per_symbol);
    std::vector<float> pulse(count, 1.0f);
    if (count == 1) {
        return pulse;
    }

    for (std::size_t index = 0; index < count; ++index) {
        const double phase =
            static_cast<double>(index) / static_cast<double>(count - 1);
        pulse[index] = static_cast<float>(std::max(
            0.05,
            std::pow(std::cos(phase * 3.14159265358979323846 * 0.5), 2.0)));
    }

    return pulse;
}

double modulation_profile(ModulationType type, double normalized_distance) {
    const double n = std::clamp(normalized_distance, 0.0, 1.0);
    const double smooth_edge = std::max(0.0, 1.0 - n * n);

    double base = smooth_edge;
    double ripple = 0.0;

    switch (type) {
    case ModulationType::BPSK:
        base = std::pow(smooth_edge, 1.8);
        ripple = 0.02 * std::cos(3.14159265358979323846 * n);
        break;
    case ModulationType::QPSK:
        base = 0.15 + 0.85 * std::pow(smooth_edge, 1.1);
        ripple = 0.04 * std::cos(2.0 * 3.14159265358979323846 * n);
        break;
    case ModulationType::PSK8:
        base = 0.28 + 0.72 * std::pow(smooth_edge, 0.85);
        ripple = 0.06 * std::cos(3.0 * 3.14159265358979323846 * n);
        break;
    case ModulationType::APSK16:
        if (n <= 0.64) {
            base = 0.94 + 0.06 * std::cos(2.0 * 3.14159265358979323846 * n);
        } else {
            const double edge = (n - 0.64) / 0.36;
            base = 0.92 * std::pow(std::max(0.0, 1.0 - edge * edge), 0.82);
        }
        ripple = 0.07 * std::cos(4.0 * 3.14159265358979323846 * n);
        break;
    case ModulationType::APSK32:
        if (n <= 0.70) {
            base = 0.98 + 0.04 * std::cos(3.0 * 3.14159265358979323846 * n);
        } else {
            const double edge = (n - 0.70) / 0.30;
            base = 0.95 * std::pow(std::max(0.0, 1.0 - edge * edge), 0.70);
        }
        ripple = 0.08 * std::cos(5.0 * 3.14159265358979323846 * n);
        break;
    case ModulationType::QAM16:
        if (n <= 0.60) {
            base = 1.0;
        } else {
            const double edge = (n - 0.60) / 0.40;
            base = std::pow(std::max(0.0, 1.0 - edge * edge), 0.75);
        }
        ripple = 0.05 * std::cos(4.0 * 3.14159265358979323846 * n);
        break;
    case ModulationType::QAM64:
        if (n <= 0.72) {
            base = 1.0;
        } else {
            const double edge = (n - 0.72) / 0.28;
            base = std::pow(std::max(0.0, 1.0 - edge * edge), 0.55);
        }
        ripple = 0.10 * std::cos(6.0 * 3.14159265358979323846 * n);
        break;
    default:
        break;
    }

    return std::clamp(base * (1.0 + ripple), 0.0, 1.15);
}

std::vector<Complex> reference_constellation(ModulationType type) {
    const double pi = 3.14159265358979323846;
    std::vector<Complex> points;

    switch (type) {
    case ModulationType::BPSK:
        points = {Complex(-1.0f, 0.0f), Complex(1.0f, 0.0f)};
        break;
    case ModulationType::QPSK:
        points = {
            Complex(-1.0f, -1.0f), Complex(-1.0f, 1.0f),
            Complex(1.0f, -1.0f), Complex(1.0f, 1.0f)};
        for (Complex& point : points) {
            point /= static_cast<float>(std::sqrt(2.0));
        }
        break;
    case ModulationType::PSK8:
        for (int index = 0; index < 8; ++index) {
            const double angle = 2.0 * pi * static_cast<double>(index) / 8.0;
            points.emplace_back(static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)));
        }
        break;
    case ModulationType::APSK16: {
        constexpr float inner_radius = 1.0f;
        constexpr float outer_radius = 2.85f;
        for (int index = 0; index < 4; ++index) {
            const double angle = pi * 0.25 + 2.0 * pi * static_cast<double>(index) / 4.0;
            points.emplace_back(
                inner_radius * static_cast<float>(std::cos(angle)),
                inner_radius * static_cast<float>(std::sin(angle)));
        }
        for (int index = 0; index < 12; ++index) {
            const double angle = pi / 12.0 + 2.0 * pi * static_cast<double>(index) / 12.0;
            points.emplace_back(
                outer_radius * static_cast<float>(std::cos(angle)),
                outer_radius * static_cast<float>(std::sin(angle)));
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::APSK32: {
        constexpr float inner_radius = 1.0f;
        constexpr float middle_radius = 2.54f;
        constexpr float outer_radius = 4.33f;
        for (int index = 0; index < 4; ++index) {
            const double angle = pi * 0.25 + 2.0 * pi * static_cast<double>(index) / 4.0;
            points.emplace_back(
                inner_radius * static_cast<float>(std::cos(angle)),
                inner_radius * static_cast<float>(std::sin(angle)));
        }
        for (int index = 0; index < 12; ++index) {
            const double angle = pi / 12.0 + 2.0 * pi * static_cast<double>(index) / 12.0;
            points.emplace_back(
                middle_radius * static_cast<float>(std::cos(angle)),
                middle_radius * static_cast<float>(std::sin(angle)));
        }
        for (int index = 0; index < 16; ++index) {
            const double angle = pi / 16.0 + 2.0 * pi * static_cast<double>(index) / 16.0;
            points.emplace_back(
                outer_radius * static_cast<float>(std::cos(angle)),
                outer_radius * static_cast<float>(std::sin(angle)));
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::QAM16: {
        const float levels[] = {-3.0f, -1.0f, 1.0f, 3.0f};
        for (float i : levels) {
            for (float q : levels) {
                points.emplace_back(i, q);
            }
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    case ModulationType::QAM64: {
        const float levels[] = {-7.0f, -5.0f, -3.0f, -1.0f, 1.0f, 3.0f, 5.0f, 7.0f};
        for (float i : levels) {
            for (float q : levels) {
                points.emplace_back(i, q);
            }
        }
        points = normalize_constellation(std::move(points));
        break;
    }
    default:
        points = {Complex(0.0f, 0.0f)};
        break;
    }

    return points;
}

std::vector<Complex> generate_iq_samples(
    const SyntheticCarrier& carrier,
    std::mt19937& generator) {
    const std::vector<Complex> constellation = reference_constellation(carrier.modulation_hint);
    std::uniform_int_distribution<std::size_t> symbol_distribution(0, constellation.size() - 1);
    const double snr_db = std::max(6.0, carrier.peak_power_db - 2.0);
    const double linear_snr = std::pow(10.0, snr_db / 10.0);
    const float noise_sigma = static_cast<float>(std::sqrt(1.0 / (2.0 * linear_snr)));
    std::normal_distribution<float> noise_distribution(0.0f, noise_sigma);
    const std::size_t samples_per_symbol = std::max<std::size_t>(1, carrier.samples_per_symbol);
    const std::size_t timing_offset = carrier.timing_offset_samples % samples_per_symbol;
    const double sample_rate_hz = (carrier.bandwidth_hz / 1.2) * static_cast<double>(samples_per_symbol);

    std::vector<float> pulse = pulse_shape(samples_per_symbol);
    std::rotate(pulse.begin(), pulse.begin() + static_cast<std::ptrdiff_t>(timing_offset), pulse.end());

    const Complex phase_rotation = std::polar(1.0f, static_cast<float>(carrier.phase_offset_rad));
    const double angular_step =
        (sample_rate_hz > 0.0)
            ? (2.0 * 3.14159265358979323846 * carrier.frequency_offset_hz / sample_rate_hz)
            : 0.0;

    std::vector<Complex> samples;
    samples.reserve(carrier.iq_symbol_count * samples_per_symbol);
    std::size_t sample_cursor = 0;
    for (std::size_t index = 0; index < carrier.iq_symbol_count; ++index) {
        const Complex symbol = constellation[symbol_distribution(generator)] * phase_rotation;
        for (std::size_t sample_index = 0; sample_index < samples_per_symbol; ++sample_index) {
            const Complex noise(noise_distribution(generator), noise_distribution(generator));
            const Complex frequency_rotation =
                std::polar(1.0f, static_cast<float>(angular_step * static_cast<double>(sample_cursor)));
            samples.push_back(symbol * pulse[sample_index] * frequency_rotation + noise);
            ++sample_cursor;
        }
    }

    return samples;
}

}  // namespace

SpectrumFrame generate_synthetic_spectrum(const SyntheticSpectrumConfig& config) {
    SpectrumFrame frame;
    frame.power_db.resize(config.bins, static_cast<float>(config.noise_floor_db));
    frame.sample_rate_hz = config.sample_rate_hz;
    frame.center_frequency_hz = config.center_frequency_hz;

    std::mt19937 generator(config.random_seed);
    std::normal_distribution<float> noise_distribution(
        static_cast<float>(config.noise_floor_db),
        static_cast<float>(config.noise_jitter_db));

    for (float& value : frame.power_db) {
        value = noise_distribution(generator);
    }

    const double width_hz = bin_width_hz(frame);

    for (const SyntheticCarrier& carrier : config.carriers) {
        const double carrier_center_hz = config.center_frequency_hz + carrier.offset_hz;
        const double half_bandwidth_hz = carrier.bandwidth_hz * 0.5;

        IQSlice iq_slice;
        iq_slice.center_frequency_hz = carrier_center_hz;
        iq_slice.sample_rate_hz = (carrier.bandwidth_hz / 1.2) * static_cast<double>(carrier.samples_per_symbol);
        iq_slice.modulation_hint = carrier.modulation_hint;
        iq_slice.samples_per_symbol = carrier.samples_per_symbol;
        iq_slice.samples = generate_iq_samples(carrier, generator);
        frame.iq_slices.push_back(std::move(iq_slice));

        for (std::size_t bin = 0; bin < frame.power_db.size(); ++bin) {
            const double frequency_hz = bin_center_frequency_hz(frame, bin);
            const double delta_hz = std::abs(frequency_hz - carrier_center_hz);

            if (delta_hz > half_bandwidth_hz) {
                continue;
            }

            const double normalized_distance = delta_hz / std::max(half_bandwidth_hz, width_hz);
            const double shape = modulation_profile(carrier.modulation_hint, normalized_distance);
            const double contribution =
                config.noise_floor_db + std::max(0.0, shape) * carrier.peak_power_db;

            frame.power_db[bin] = std::max(frame.power_db[bin], static_cast<float>(contribution));
        }
    }

    return frame;
}

}  // namespace vsat
