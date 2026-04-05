#include "vsat/core/demodulator.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

namespace vsat {

namespace {

using Complex = std::complex<double>;

struct SymbolDecision {
    std::size_t symbol_index = 0;
    double best_error = std::numeric_limits<double>::infinity();
    double second_error = std::numeric_limits<double>::infinity();
};

bool is_psk(ModulationType type) {
    return type == ModulationType::BPSK ||
           type == ModulationType::QPSK ||
           type == ModulationType::PSK8;
}

bool is_apsk(ModulationType type) {
    return type == ModulationType::APSK16 ||
           type == ModulationType::APSK32;
}

bool is_qam(ModulationType type) {
    return type == ModulationType::QAM16 ||
           type == ModulationType::QAM64;
}

double clamp01(double value) {
    return std::clamp(value, 0.0, 1.0);
}

double wrap_phase(double phase_rad) {
    constexpr double pi = 3.14159265358979323846;
    while (phase_rad < -pi) {
        phase_rad += 2.0 * pi;
    }
    while (phase_rad >= pi) {
        phase_rad -= 2.0 * pi;
    }
    return phase_rad;
}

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
        points = normalize_constellation(std::move(points));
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

int bits_per_symbol(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 1;
    case ModulationType::QPSK:
        return 2;
    case ModulationType::PSK8:
        return 3;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 4;
    case ModulationType::APSK32:
        return 5;
    case ModulationType::QAM64:
        return 6;
    default:
        return 0;
    }
}

std::vector<int> map_symbol_bits(ModulationType type, std::size_t symbol_index);

double evm_limit(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 0.80;
    case ModulationType::QPSK:
        return 0.72;
    case ModulationType::PSK8:
        return 0.64;
    case ModulationType::APSK16:
        return 0.58;
    case ModulationType::APSK32:
        return 0.54;
    case ModulationType::QAM16:
        return 0.50;
    case ModulationType::QAM64:
        return 0.42;
    default:
        return 0.60;
    }
}

double margin_reference(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 4.0;
    case ModulationType::QPSK:
        return 1.8;
    case ModulationType::PSK8:
        return 1.0;
    case ModulationType::APSK16:
        return 0.75;
    case ModulationType::APSK32:
        return 0.55;
    case ModulationType::QAM16:
        return 0.35;
    case ModulationType::QAM64:
        return 0.18;
    default:
        return 0.50;
    }
}

double snr_floor_db(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
        return 4.0;
    case ModulationType::PSK8:
        return 6.0;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 8.0;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 10.0;
    default:
        return 6.0;
    }
}

double timing_reference(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
    case ModulationType::PSK8:
        return 0.35;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.30;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.25;
    default:
        return 0.30;
    }
}

double minimum_quality_score(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 0.46;
    case ModulationType::QPSK:
        return 0.48;
    case ModulationType::PSK8:
        return 0.50;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.52;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.54;
    default:
        return 0.50;
    }
}

double maximum_reliable_ber(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
        return 0.10;
    case ModulationType::PSK8:
        return 0.12;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.14;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.16;
    default:
        return 0.12;
    }
}

std::size_t minimum_reliable_symbols(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 2;
    case ModulationType::QPSK:
        return 4;
    case ModulationType::PSK8:
        return 8;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 12;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 16;
    default:
        return 8;
    }
}

double minimum_frequency_coherence(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
    case ModulationType::PSK8:
        return 0.18;
    case ModulationType::APSK16:
    case ModulationType::APSK32:
    case ModulationType::QAM16:
    case ModulationType::QAM64:
        return 0.10;
    default:
        return 0.12;
    }
}

double minimum_timing_metric(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
    case ModulationType::PSK8:
        return 0.08;
    case ModulationType::APSK16:
    case ModulationType::APSK32:
    case ModulationType::QAM16:
    case ModulationType::QAM64:
        return 0.05;
    default:
        return 0.05;
    }
}

double minimum_symbol_confidence(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 0.42;
    case ModulationType::QPSK:
        return 0.45;
    case ModulationType::PSK8:
        return 0.50;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.54;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.58;
    default:
        return 0.50;
    }
}

double minimum_accepted_symbol_ratio(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
        return 0.45;
    case ModulationType::PSK8:
        return 0.50;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.40;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.35;
    default:
        return 0.40;
    }
}

double minimum_mean_symbol_confidence(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 0.48;
    case ModulationType::QPSK:
        return 0.50;
    case ModulationType::PSK8:
        return 0.54;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.52;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.50;
    default:
        return 0.50;
    }
}

double minimum_mean_bit_confidence(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
    case ModulationType::QPSK:
        return 0.52;
    case ModulationType::PSK8:
        return 0.48;
    case ModulationType::APSK16:
    case ModulationType::QAM16:
        return 0.42;
    case ModulationType::APSK32:
    case ModulationType::QAM64:
        return 0.36;
    default:
        return 0.40;
    }
}

double symbol_confidence_from_decision(
    ModulationType type,
    const SymbolDecision& decision) {
    const double symbol_evm = std::sqrt(std::max(0.0, decision.best_error));
    const double error_score = clamp01(1.0 - symbol_evm / evm_limit(type));
    const double margin =
        std::isfinite(decision.second_error)
            ? std::max(0.0, decision.second_error - decision.best_error)
            : 0.0;
    const double margin_score = clamp01(margin / margin_reference(type));
    const double separation_score =
        std::isfinite(decision.second_error) && decision.second_error > 1.0e-6
            ? clamp01((decision.second_error - decision.best_error) / decision.second_error)
            : 0.0;
    return clamp01(
        0.45 * error_score +
        0.35 * margin_score +
        0.20 * separation_score);
}

double frame_sync_candidate_score(
    ModulationType type,
    const DemodulationRun& run) {
    if (run.symbol_count == 0) {
        return 0.0;
    }
    const double run_evm = std::sqrt(std::max(0.0, run.mean_symbol_error));
    const double evm_score = clamp01(1.0 - run_evm / evm_limit(type));
    return static_cast<double>(run.symbol_count) *
           (0.45 * run.mean_symbol_confidence +
            0.35 * run.mean_bit_confidence +
            0.20 * evm_score);
}

std::vector<std::vector<int>> reference_bit_labels(
    ModulationType type,
    const std::vector<Complex>& reference) {
    std::vector<std::vector<int>> labels;
    labels.reserve(reference.size());
    for (std::size_t symbol_index = 0; symbol_index < reference.size(); ++symbol_index) {
        labels.push_back(map_symbol_bits(type, symbol_index));
    }
    return labels;
}

std::vector<float> soft_bit_metrics_from_sample(
    const std::complex<float>& sample,
    const std::vector<Complex>& reference,
    const std::vector<std::vector<int>>& labels,
    int bit_count) {
    std::vector<float> metrics;
    metrics.reserve(static_cast<std::size_t>(bit_count));
    const Complex point(sample.real(), sample.imag());

    for (int bit_index = 0; bit_index < bit_count; ++bit_index) {
        double min_zero = std::numeric_limits<double>::infinity();
        double min_one = std::numeric_limits<double>::infinity();
        for (std::size_t ref_index = 0; ref_index < reference.size(); ++ref_index) {
            if (labels[ref_index].size() != static_cast<std::size_t>(bit_count)) {
                continue;
            }
            const double distance = std::norm(point - reference[ref_index]);
            if (labels[ref_index][bit_index] == 0) {
                min_zero = std::min(min_zero, distance);
            } else {
                min_one = std::min(min_one, distance);
            }
        }

        if (!std::isfinite(min_zero) || !std::isfinite(min_one)) {
            metrics.push_back(0.0f);
            continue;
        }

        const double normalized =
            (min_zero - min_one) / (min_zero + min_one + 1.0e-6);
        metrics.push_back(static_cast<float>(std::clamp(normalized, -1.0, 1.0)));
    }

    return metrics;
}

double q_function(double x) {
    return 0.5 * std::erfc(x / std::sqrt(2.0));
}

double qam_ber_proxy(int order, double snr_linear) {
    const double k = std::log2(static_cast<double>(order));
    const double root_m = std::sqrt(static_cast<double>(order));
    const double argument = std::sqrt((3.0 * k / (static_cast<double>(order) - 1.0)) * snr_linear);
    const double value = (4.0 / k) * (1.0 - 1.0 / root_m) * q_function(argument);
    return std::clamp(value, 1.0e-6, 0.45);
}

double qam_ser_proxy(int order, double snr_linear) {
    const double root_m = std::sqrt(static_cast<double>(order));
    const double argument = std::sqrt((3.0 / (static_cast<double>(order) - 1.0)) * snr_linear);
    const double edge_error = 2.0 * (1.0 - 1.0 / root_m) * q_function(argument);
    const double value = 1.0 - std::pow(std::max(0.0, 1.0 - edge_error), 2.0);
    return std::clamp(value, 1.0e-6, 0.75);
}

double effective_snr_linear(
    ModulationType type,
    const DemodulationResult& result,
    const SynchronizedIQ& synchronized_iq,
    const ParameterEstimate& estimate) {
    const double snr_linear =
        std::pow(10.0, std::clamp(estimate.snr_db, -5.0, 35.0) / 10.0);
    const double evm_snr_linear =
        1.0 / std::max(result.evm_rms * result.evm_rms, 1.0e-4);
    double combined = std::sqrt(std::clamp(snr_linear * evm_snr_linear, 1.0e-4, 1.0e8));

    const double coherence_factor =
        synchronized_iq.frequency_order_hint > 0
            ? std::clamp(0.55 + 0.45 * synchronized_iq.frequency_coherence, 0.35, 1.0)
            : 1.0;
    const double timing_factor =
        synchronized_iq.timing_metric > 0.0
            ? std::clamp(
                  0.45 + 0.55 * clamp01(synchronized_iq.timing_metric / timing_reference(type)),
                  0.35,
                  1.0)
            : 1.0;
    const double margin_factor =
        0.60 + 0.40 * clamp01(result.mean_decision_margin / margin_reference(type));
    const double confidence_factor =
        0.55 + 0.45 * std::sqrt(std::max(0.0, result.mean_symbol_confidence));
    const double acceptance_factor =
        0.55 + 0.45 * std::sqrt(std::max(0.0, result.accepted_symbol_ratio));
    combined *= coherence_factor * timing_factor * margin_factor * confidence_factor * acceptance_factor;
    return std::clamp(combined, 1.0e-3, 1.0e4);
}

double ber_proxy_from_snr(ModulationType type, double snr_linear) {
    constexpr double pi = 3.14159265358979323846;
    switch (type) {
    case ModulationType::BPSK:
        return std::clamp(q_function(std::sqrt(2.0 * snr_linear)), 1.0e-6, 0.35);
    case ModulationType::QPSK:
        return std::clamp(q_function(std::sqrt(snr_linear)), 1.0e-6, 0.35);
    case ModulationType::PSK8:
        return std::clamp(
            (2.0 / 3.0) * q_function(std::sqrt(2.0 * snr_linear) * std::sin(pi / 8.0)),
            1.0e-6,
            0.35);
    case ModulationType::QAM16:
        return qam_ber_proxy(16, snr_linear);
    case ModulationType::QAM64:
        return qam_ber_proxy(64, snr_linear);
    case ModulationType::APSK16:
        return std::clamp(1.10 * qam_ber_proxy(16, snr_linear * 0.82), 1.0e-6, 0.35);
    case ModulationType::APSK32: {
        const double psk_term =
            0.55 * q_function(std::sqrt(2.0 * snr_linear * 0.72) * std::sin(pi / 16.0));
        const double qam_term = 0.45 * qam_ber_proxy(64, snr_linear * 0.55);
        return std::clamp(1.18 * (psk_term + qam_term), 1.0e-6, 0.35);
    }
    default:
        return 0.25;
    }
}

double ser_proxy_from_snr(ModulationType type, double snr_linear, int symbol_bits) {
    constexpr double pi = 3.14159265358979323846;
    switch (type) {
    case ModulationType::BPSK:
        return std::clamp(ber_proxy_from_snr(type, snr_linear), 1.0e-6, 0.50);
    case ModulationType::QPSK: {
        const double ber = ber_proxy_from_snr(type, snr_linear);
        return std::clamp(1.0 - std::pow(1.0 - ber, 2.0), ber, 0.60);
    }
    case ModulationType::PSK8: {
        const double value =
            2.0 * q_function(std::sqrt(2.0 * snr_linear) * std::sin(pi / 8.0));
        return std::clamp(value, 1.0e-6, 0.70);
    }
    case ModulationType::QAM16:
        return qam_ser_proxy(16, snr_linear);
    case ModulationType::QAM64:
        return qam_ser_proxy(64, snr_linear);
    case ModulationType::APSK16: {
        const double ber = ber_proxy_from_snr(type, snr_linear);
        return std::clamp(1.10 * (1.0 - std::pow(1.0 - ber, 4.0)), ber, 0.75);
    }
    case ModulationType::APSK32: {
        const double ber = ber_proxy_from_snr(type, snr_linear);
        return std::clamp(1.10 * (1.0 - std::pow(1.0 - ber, 5.0)), ber, 0.75);
    }
    default:
        return std::clamp(
            1.0 - std::pow(1.0 - ber_proxy_from_snr(type, snr_linear), std::max(1, symbol_bits)),
            1.0e-6,
            0.75);
    }
}

std::string join_reason_tokens(const std::vector<std::string>& reasons) {
    if (reasons.empty()) {
        return "pass";
    }

    std::ostringstream stream;
    for (std::size_t index = 0; index < reasons.size(); ++index) {
        if (index > 0) {
            stream << "+";
        }
        stream << reasons[index];
    }
    return stream.str();
}

std::vector<int> binary_bits(std::size_t value, int bit_count) {
    std::vector<int> bits(bit_count, 0);
    for (int bit = 0; bit < bit_count; ++bit) {
        const int shift = bit_count - 1 - bit;
        bits[bit] = static_cast<int>((value >> shift) & 0x1ULL);
    }
    return bits;
}

std::vector<int> qam_axis_gray_bits(std::size_t level_index) {
    switch (level_index) {
    case 0:
        return {0, 0};
    case 1:
        return {0, 1};
    case 2:
        return {1, 1};
    default:
        return {1, 0};
    }
}

std::vector<int> qam_axis_gray_bits_64(std::size_t level_index) {
    static const int mapping[8][3] = {
        {0, 0, 0},
        {0, 0, 1},
        {0, 1, 1},
        {0, 1, 0},
        {1, 1, 0},
        {1, 1, 1},
        {1, 0, 1},
        {1, 0, 0},
    };
    return {mapping[level_index][0], mapping[level_index][1], mapping[level_index][2]};
}

std::vector<int> map_symbol_bits(ModulationType type, std::size_t symbol_index) {
    switch (type) {
    case ModulationType::BPSK:
        return {static_cast<int>(symbol_index & 0x1ULL)};
    case ModulationType::QPSK:
        return binary_bits(symbol_index, 2);
    case ModulationType::PSK8: {
        static const int mapping[8][3] = {
            {0, 0, 0},
            {0, 0, 1},
            {0, 1, 1},
            {0, 1, 0},
            {1, 1, 0},
            {1, 1, 1},
            {1, 0, 1},
            {1, 0, 0},
        };
        return {mapping[symbol_index][0], mapping[symbol_index][1], mapping[symbol_index][2]};
    }
    case ModulationType::QAM16: {
        const std::size_t i_index = symbol_index / 4;
        const std::size_t q_index = symbol_index % 4;
        std::vector<int> bits = qam_axis_gray_bits(i_index);
        const std::vector<int> q_bits = qam_axis_gray_bits(q_index);
        bits.insert(bits.end(), q_bits.begin(), q_bits.end());
        return bits;
    }
    case ModulationType::QAM64: {
        const std::size_t i_index = symbol_index / 8;
        const std::size_t q_index = symbol_index % 8;
        std::vector<int> bits = qam_axis_gray_bits_64(i_index);
        const std::vector<int> q_bits = qam_axis_gray_bits_64(q_index);
        bits.insert(bits.end(), q_bits.begin(), q_bits.end());
        return bits;
    }
    case ModulationType::APSK16: {
        static const int mapping[16][4] = {
            {0, 0, 0, 0},
            {0, 0, 0, 1},
            {0, 0, 1, 1},
            {0, 0, 1, 0},
            {1, 0, 0, 0},
            {1, 0, 0, 1},
            {1, 0, 1, 1},
            {1, 0, 1, 0},
            {1, 1, 1, 0},
            {1, 1, 1, 1},
            {1, 1, 0, 1},
            {1, 1, 0, 0},
            {0, 1, 0, 0},
            {0, 1, 0, 1},
            {0, 1, 1, 1},
            {0, 1, 1, 0},
        };
        return {
            mapping[symbol_index][0],
            mapping[symbol_index][1],
            mapping[symbol_index][2],
            mapping[symbol_index][3],
        };
    }
    case ModulationType::APSK32: {
        static const int mapping[32][5] = {
            {0,0,0,0,0},{0,0,0,0,1},{0,0,0,1,1},{0,0,0,1,0},
            {0,1,0,0,0},{0,1,0,0,1},{0,1,0,1,1},{0,1,0,1,0},
            {0,1,1,1,0},{0,1,1,1,1},{0,1,1,0,1},{0,1,1,0,0},
            {0,0,1,0,0},{0,0,1,0,1},{0,0,1,1,1},{0,0,1,1,0},
            {1,0,0,0,0},{1,0,0,0,1},{1,0,0,1,1},{1,0,0,1,0},
            {1,0,1,1,0},{1,0,1,1,1},{1,0,1,0,1},{1,0,1,0,0},
            {1,1,1,0,0},{1,1,1,0,1},{1,1,1,1,1},{1,1,1,1,0},
            {1,1,0,1,0},{1,1,0,1,1},{1,1,0,0,1},{1,1,0,0,0},
        };
        return {
            mapping[symbol_index][0],
            mapping[symbol_index][1],
            mapping[symbol_index][2],
            mapping[symbol_index][3],
            mapping[symbol_index][4],
        };
    }
    default:
        return {};
    }
}

SymbolDecision nearest_symbol_decision(
    const std::complex<float>& sample,
    const std::vector<Complex>& reference) {
    SymbolDecision decision;
    const Complex point(sample.real(), sample.imag());

    for (std::size_t index = 0; index < reference.size(); ++index) {
        const double error = std::norm(point - reference[index]);
        if (error < decision.best_error) {
            decision.second_error = decision.best_error;
            decision.best_error = error;
            decision.symbol_index = index;
        } else if (error < decision.second_error) {
            decision.second_error = error;
        }
    }

    return decision;
}

void fill_secondary_error(SymbolDecision& decision, const std::complex<float>& sample, const std::vector<Complex>& reference) {
    const Complex point(sample.real(), sample.imag());
    decision.best_error = std::norm(point - reference[decision.symbol_index]);
    decision.second_error = std::numeric_limits<double>::infinity();

    for (std::size_t index = 0; index < reference.size(); ++index) {
        if (index == decision.symbol_index) {
            continue;
        }
        const double error = std::norm(point - reference[index]);
        if (error < decision.second_error) {
            decision.second_error = error;
        }
    }
}

SymbolDecision decide_psk_symbol(
    const std::complex<float>& sample,
    const std::vector<Complex>& reference) {
    SymbolDecision decision;
    const double phase = wrap_phase(std::atan2(sample.imag(), sample.real()));

    if (reference.size() == 2) {
        decision.symbol_index = (sample.real() >= 0.0f) ? 1 : 0;
    } else if (reference.size() == 4) {
        if (sample.real() < 0.0f) {
            decision.symbol_index = (sample.imag() < 0.0f) ? 0 : 1;
        } else {
            decision.symbol_index = (sample.imag() < 0.0f) ? 2 : 3;
        }
    } else if (reference.size() == 8) {
        constexpr double pi = 3.14159265358979323846;
        const double step = pi / 4.0;
        int sector = static_cast<int>(std::llround(phase / step));
        sector %= 8;
        if (sector < 0) {
            sector += 8;
        }
        decision.symbol_index = static_cast<std::size_t>(sector);
    } else {
        return nearest_symbol_decision(sample, reference);
    }

    fill_secondary_error(decision, sample, reference);
    return decision;
}

std::vector<double> extract_ring_radii(const std::vector<Complex>& reference) {
    std::vector<double> radii;
    for (const Complex& point : reference) {
        const double radius = std::abs(point);
        bool found = false;
        for (double existing : radii) {
            if (std::abs(existing - radius) < 1.0e-3) {
                found = true;
                break;
            }
        }
        if (!found) {
            radii.push_back(radius);
        }
    }
    std::sort(radii.begin(), radii.end());
    return radii;
}

std::size_t nearest_level_index(double value, const std::vector<double>& levels) {
    std::size_t best_index = 0;
    double best_error = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < levels.size(); ++index) {
        const double error = std::abs(value - levels[index]);
        if (error < best_error) {
            best_error = error;
            best_index = index;
        }
    }
    return best_index;
}

SymbolDecision decide_apsk_symbol(
    const std::complex<float>& sample,
    const std::vector<Complex>& reference) {
    const std::vector<double> radii = extract_ring_radii(reference);
    if (radii.size() < 2) {
        return nearest_symbol_decision(sample, reference);
    }

    std::vector<double> boundaries;
    for (std::size_t index = 0; index + 1 < radii.size(); ++index) {
        boundaries.push_back(0.5 * (radii[index] + radii[index + 1]));
    }

    const double magnitude = std::abs(sample);
    std::size_t ring_index = 0;
    while (ring_index < boundaries.size() && magnitude > boundaries[ring_index]) {
        ++ring_index;
    }

    std::size_t sector_count = 0;
    double phase_offset = 0.0;
    std::size_t base_index = 0;

    if (reference.size() == 16 && ring_index < 2) {
        sector_count = (ring_index == 0) ? 4 : 12;
        phase_offset = (ring_index == 0) ? (3.14159265358979323846 * 0.25) : (3.14159265358979323846 / 12.0);
        base_index = (ring_index == 0) ? 0 : 4;
    } else if (reference.size() == 32 && ring_index < 3) {
        if (ring_index == 0) {
            sector_count = 4;
            phase_offset = 3.14159265358979323846 * 0.25;
            base_index = 0;
        } else if (ring_index == 1) {
            sector_count = 12;
            phase_offset = 3.14159265358979323846 / 12.0;
            base_index = 4;
        } else {
            sector_count = 16;
            phase_offset = 3.14159265358979323846 / 16.0;
            base_index = 16;
        }
    } else {
        return nearest_symbol_decision(sample, reference);
    }

    const double step = 2.0 * 3.14159265358979323846 / static_cast<double>(sector_count);
    const double phase = wrap_phase(std::atan2(sample.imag(), sample.real()) - phase_offset);
    long long sector = static_cast<long long>(std::llround(phase / step));
    sector %= static_cast<long long>(sector_count);
    if (sector < 0) {
        sector += static_cast<long long>(sector_count);
    }

    SymbolDecision decision;
    decision.symbol_index = base_index + static_cast<std::size_t>(sector);
    fill_secondary_error(decision, sample, reference);
    return decision;
}

SymbolDecision decide_qam_symbol(
    const std::complex<float>& sample,
    const std::vector<Complex>& reference) {
    std::vector<double> levels;
    for (const Complex& point : reference) {
        const double real_part = point.real();
        bool found = false;
        for (double existing : levels) {
            if (std::abs(existing - real_part) < 1.0e-3) {
                found = true;
                break;
            }
        }
        if (!found) {
            levels.push_back(real_part);
        }
    }
    std::sort(levels.begin(), levels.end());
    if (levels.empty()) {
        return nearest_symbol_decision(sample, reference);
    }

    const std::size_t i_index = nearest_level_index(sample.real(), levels);
    const std::size_t q_index = nearest_level_index(sample.imag(), levels);

    SymbolDecision decision;
    decision.symbol_index = i_index * levels.size() + q_index;
    fill_secondary_error(decision, sample, reference);
    return decision;
}

SymbolDecision decide_symbol(
    const std::complex<float>& sample,
    ModulationType type,
    const std::vector<Complex>& reference) {
    if (is_psk(type)) {
        return decide_psk_symbol(sample, reference);
    }
    if (is_apsk(type)) {
        return decide_apsk_symbol(sample, reference);
    }
    if (is_qam(type)) {
        return decide_qam_symbol(sample, reference);
    }
    return {};
}

}  // namespace

Demodulator::Demodulator(DemodulatorConfig config) : config_(config) {}

DemodulationResult Demodulator::demodulate(
    const SynchronizedIQ& synchronized_iq,
    const ParameterEstimate& estimate,
    const ClassificationResult& classification) const {
    DemodulationResult result;

    if (!synchronized_iq.valid || synchronized_iq.symbols.empty()) {
        result.estimated_ser = 0.5;
        result.note = "Demodulation skipped because synchronized symbols are unavailable.";
        result.estimated_ber = 0.5;
        result.quality_gate_reason = "no_sync";
        return result;
    }

    const std::vector<Complex> reference = reference_constellation(classification.type);
    const int symbol_bits = bits_per_symbol(classification.type);
    if (reference.empty() || symbol_bits == 0 || classification.type == ModulationType::Unknown) {
        result.estimated_ser = 0.5;
        result.note = "Demodulation skipped because modulation is unsupported or unknown.";
        result.estimated_ber = 0.5;
        result.quality_gate_reason = "unsupported_modulation";
        return result;
    }

    const std::size_t max_symbols =
        std::min<std::size_t>(synchronized_iq.symbols.size(), config_.output_bits / symbol_bits);
    if (max_symbols == 0) {
        result.estimated_ser = 0.5;
        result.note = "Demodulation skipped because output budget is too small for one symbol.";
        result.estimated_ber = 0.5;
        result.quality_gate_reason = "output_budget_too_small";
        return result;
    }
    const std::vector<std::vector<int>> labels =
        reference_bit_labels(classification.type, reference);

    double error_sum = 0.0;
    double margin_sum = 0.0;
    double confidence_sum = 0.0;
    double bit_confidence_sum = 0.0;
    std::vector<std::vector<int>> per_symbol_bits;
    std::vector<std::vector<float>> per_symbol_soft_bits;
    std::vector<double> per_symbol_errors;
    std::vector<double> per_symbol_margins;
    result.bits_per_symbol = symbol_bits;
    result.hard_bits.reserve(max_symbols * static_cast<std::size_t>(symbol_bits));
    result.screened_hard_bits.reserve(max_symbols * static_cast<std::size_t>(symbol_bits));
    result.soft_bit_metrics.reserve(max_symbols * static_cast<std::size_t>(symbol_bits));
    result.screened_soft_bit_metrics.reserve(max_symbols * static_cast<std::size_t>(symbol_bits));
    result.symbol_indices.reserve(max_symbols);
    result.accepted_symbol_mask.reserve(max_symbols);
    result.symbol_confidences.reserve(max_symbols);
    per_symbol_bits.reserve(max_symbols);
    per_symbol_soft_bits.reserve(max_symbols);
    per_symbol_errors.reserve(max_symbols);
    per_symbol_margins.reserve(max_symbols);

    for (std::size_t index = 0; index < max_symbols; ++index) {
        const SymbolDecision decision =
            decide_symbol(synchronized_iq.symbols[index], classification.type, reference);
        const std::vector<int> bits = map_symbol_bits(classification.type, decision.symbol_index);
        const std::vector<float> soft_metrics =
            soft_bit_metrics_from_sample(
                synchronized_iq.symbols[index],
                reference,
                labels,
                symbol_bits);
        const double confidence =
            symbol_confidence_from_decision(classification.type, decision);
        const bool accepted = confidence >= minimum_symbol_confidence(classification.type);
        result.hard_bits.insert(result.hard_bits.end(), bits.begin(), bits.end());
        result.soft_bit_metrics.insert(
            result.soft_bit_metrics.end(),
            soft_metrics.begin(),
            soft_metrics.end());
        per_symbol_bits.push_back(bits);
        per_symbol_soft_bits.push_back(soft_metrics);
        result.symbol_indices.push_back(static_cast<int>(decision.symbol_index));
        result.accepted_symbol_mask.push_back(accepted ? 1 : 0);
        result.symbol_confidences.push_back(static_cast<float>(confidence));
        for (float metric : soft_metrics) {
            bit_confidence_sum += std::abs(metric);
        }
        if (accepted) {
            result.screened_hard_bits.insert(
                result.screened_hard_bits.end(),
                bits.begin(),
                bits.end());
            result.screened_soft_bit_metrics.insert(
                result.screened_soft_bit_metrics.end(),
                soft_metrics.begin(),
                soft_metrics.end());
            ++result.accepted_symbols;
        }
        error_sum += decision.best_error;
        confidence_sum += confidence;
        if (std::isfinite(decision.second_error)) {
            margin_sum += std::max(0.0, decision.second_error - decision.best_error);
        }
        per_symbol_errors.push_back(decision.best_error);
        per_symbol_margins.push_back(
            std::isfinite(decision.second_error)
                ? std::max(0.0, decision.second_error - decision.best_error)
                : 0.0);
    }

    result.decided_symbols = max_symbols;
    result.rejected_symbols = result.decided_symbols - result.accepted_symbols;
    result.mean_symbol_confidence = confidence_sum / static_cast<double>(max_symbols);
    result.accepted_symbol_ratio =
        static_cast<double>(result.accepted_symbols) / static_cast<double>(result.decided_symbols);
    result.mean_bit_confidence =
        bit_confidence_sum / static_cast<double>(max_symbols * static_cast<std::size_t>(symbol_bits));
    result.mean_symbol_error = error_sum / static_cast<double>(max_symbols);
    result.mean_decision_margin = margin_sum / static_cast<double>(max_symbols);
    result.evm_rms = std::sqrt(std::max(0.0, result.mean_symbol_error));

    auto finalize_run = [&](DemodulationRun& run) {
        if (run.symbol_count == 0) {
            return;
        }
        const double symbol_count = static_cast<double>(run.symbol_count);
        const double bit_count = static_cast<double>(std::max<std::size_t>(1, run.soft_bit_metrics.size()));
        run.mean_symbol_error /= symbol_count;
        run.mean_decision_margin /= symbol_count;
        run.mean_symbol_confidence /= symbol_count;
        run.mean_bit_confidence /= bit_count;
        result.longest_accepted_run_symbols =
            std::max(result.longest_accepted_run_symbols, run.symbol_count);
        result.longest_accepted_run_bits =
            std::max(result.longest_accepted_run_bits, run.hard_bits.size());
        result.accepted_runs.push_back(std::move(run));
    };

    DemodulationRun current_run;
    bool run_open = false;
    for (std::size_t index = 0; index < max_symbols; ++index) {
        if (result.accepted_symbol_mask[index] != 0) {
            if (!run_open) {
                current_run = {};
                current_run.start_symbol = index;
                current_run.end_symbol = index;
                run_open = true;
            }
            current_run.end_symbol = index;
            ++current_run.symbol_count;
            current_run.hard_bits.insert(
                current_run.hard_bits.end(),
                per_symbol_bits[index].begin(),
                per_symbol_bits[index].end());
            current_run.soft_bit_metrics.insert(
                current_run.soft_bit_metrics.end(),
                per_symbol_soft_bits[index].begin(),
                per_symbol_soft_bits[index].end());
            current_run.mean_symbol_error += per_symbol_errors[index];
            current_run.mean_decision_margin += per_symbol_margins[index];
            current_run.mean_symbol_confidence += result.symbol_confidences[index];
            for (float metric : per_symbol_soft_bits[index]) {
                current_run.mean_bit_confidence += std::abs(metric);
            }
        } else if (run_open) {
            finalize_run(current_run);
            run_open = false;
        }
    }
    if (run_open) {
        finalize_run(current_run);
    }

    result.accepted_run_count = result.accepted_runs.size();
    double best_run_score = -1.0;
    for (std::size_t run_index = 0; run_index < result.accepted_runs.size(); ++run_index) {
        const DemodulationRun& run = result.accepted_runs[run_index];
        const double run_score = frame_sync_candidate_score(classification.type, run);
        if (run_score > best_run_score) {
            best_run_score = run_score;
            result.recommended_run_index = static_cast<int>(run_index);
        }
    }

    std::size_t screened_bit_offset = 0;
    std::size_t screened_soft_bit_offset = 0;
    double best_candidate_score = -1.0;
    for (std::size_t run_index = 0; run_index < result.accepted_runs.size(); ++run_index) {
        const DemodulationRun& run = result.accepted_runs[run_index];
        FrameSyncCandidateView candidate;
        candidate.run_index = static_cast<int>(run_index);
        candidate.start_symbol = run.start_symbol;
        candidate.end_symbol = run.end_symbol;
        candidate.symbol_count = run.symbol_count;
        candidate.screened_bit_start = screened_bit_offset;
        candidate.screened_bit_end = screened_bit_offset + run.hard_bits.size();
        candidate.screened_soft_bit_start = screened_soft_bit_offset;
        candidate.screened_soft_bit_end = screened_soft_bit_offset + run.soft_bit_metrics.size();
        candidate.candidate_score = frame_sync_candidate_score(classification.type, run);
        candidate.mean_symbol_confidence = run.mean_symbol_confidence;
        candidate.mean_bit_confidence = run.mean_bit_confidence;
        result.frame_sync_candidates.push_back(candidate);
        screened_bit_offset = candidate.screened_bit_end;
        screened_soft_bit_offset = candidate.screened_soft_bit_end;
        if (candidate.candidate_score > best_candidate_score) {
            best_candidate_score = candidate.candidate_score;
            result.recommended_frame_sync_candidate_index = static_cast<int>(run_index);
        }
    }
    result.frame_sync_candidate_count = result.frame_sync_candidates.size();

    const double evm_score = clamp01(1.0 - result.evm_rms / evm_limit(classification.type));
    const double margin_score =
        clamp01(result.mean_decision_margin / margin_reference(classification.type));
    const double snr_score =
        clamp01((estimate.snr_db - snr_floor_db(classification.type)) / 12.0);
    const double coherence_score =
        synchronized_iq.frequency_order_hint > 0
            ? clamp01(synchronized_iq.frequency_coherence / 0.85)
            : 1.0;
    const double timing_score =
        synchronized_iq.timing_metric > 0.0
            ? clamp01(synchronized_iq.timing_metric / timing_reference(classification.type))
            : 1.0;
    const double symbol_budget_score =
        clamp01(static_cast<double>(result.decided_symbols) / 64.0);
    const double bit_confidence_score = clamp01(result.mean_bit_confidence);
    const double confidence_score = clamp01(result.mean_symbol_confidence);
    const double acceptance_score = clamp01(result.accepted_symbol_ratio);
    result.quality_score = clamp01(
        0.20 * evm_score +
        0.12 * margin_score +
        0.13 * snr_score +
        0.10 * coherence_score +
        0.10 * timing_score +
        0.10 * symbol_budget_score +
        0.10 * bit_confidence_score +
        0.10 * confidence_score +
        0.10 * acceptance_score);

    const double snr_linear =
        effective_snr_linear(classification.type, result, synchronized_iq, estimate);
    const double base_ber = ber_proxy_from_snr(classification.type, snr_linear);
    const double base_ser = ser_proxy_from_snr(classification.type, snr_linear, symbol_bits);
    const double evm_penalty = 1.0 - evm_score;
    const double margin_penalty = 1.0 - margin_score;
    const double sync_penalty = 1.0 - (0.5 * coherence_score + 0.5 * timing_score);
    const double bit_confidence_penalty = 1.0 - bit_confidence_score;
    const double confidence_penalty = 1.0 - confidence_score;
    const double acceptance_penalty = 1.0 - acceptance_score;
    const double quality_penalty =
        0.30 * evm_penalty +
        0.20 * margin_penalty +
        0.15 * (1.0 - snr_score) +
        0.10 * sync_penalty +
        0.10 * bit_confidence_penalty +
        0.10 * confidence_penalty +
        0.10 * acceptance_penalty;
    result.estimated_ser = std::clamp(
        std::max(base_ser, quality_penalty * 0.45),
        1.0e-6,
        0.75);
    result.estimated_ber = std::clamp(
        std::max(base_ber, result.estimated_ser / static_cast<double>(std::max(1, symbol_bits))),
        1.0e-6,
        0.35);

    std::vector<std::string> gate_reasons;
    if (result.decided_symbols < minimum_reliable_symbols(classification.type)) {
        gate_reasons.emplace_back("low_symbols");
    }
    if (result.accepted_symbols < minimum_reliable_symbols(classification.type)) {
        gate_reasons.emplace_back("low_usable_symbols");
    }
    if (result.accepted_symbol_ratio < minimum_accepted_symbol_ratio(classification.type)) {
        gate_reasons.emplace_back("high_reject_ratio");
    }
    if (result.mean_bit_confidence < minimum_mean_bit_confidence(classification.type)) {
        gate_reasons.emplace_back("low_bit_confidence");
    }
    if (result.mean_symbol_confidence < minimum_mean_symbol_confidence(classification.type)) {
        gate_reasons.emplace_back("low_symbol_confidence");
    }
    if (result.quality_score < minimum_quality_score(classification.type)) {
        gate_reasons.emplace_back("low_score");
    }
    if (result.estimated_ber > maximum_reliable_ber(classification.type)) {
        gate_reasons.emplace_back("high_ber");
    }
    if (result.evm_rms > evm_limit(classification.type)) {
        gate_reasons.emplace_back("high_evm");
    }
    if (synchronized_iq.frequency_order_hint > 0 &&
        synchronized_iq.frequency_coherence < minimum_frequency_coherence(classification.type)) {
        gate_reasons.emplace_back("low_coherence");
    }
    if (synchronized_iq.timing_metric > 0.0 &&
        synchronized_iq.timing_metric < minimum_timing_metric(classification.type)) {
        gate_reasons.emplace_back("weak_timing");
    }

    result.reliable = gate_reasons.empty();
    result.quality_gate_reason = join_reason_tokens(gate_reasons);
    result.success = true;

    std::ostringstream note;
    note << "Family-specific hard decisions generated from "
         << max_symbols
         << " synchronized symbols; accepted="
         << result.accepted_symbols
         << ", rejected="
         << result.rejected_symbols
         << ", runs="
         << result.accepted_run_count
         << ", frame_sync_candidates="
         << result.frame_sync_candidate_count
         << ", longest_run_symbols="
         << result.longest_accepted_run_symbols
         << ", mean_bit_confidence="
         << result.mean_bit_confidence
         << "; quality_gate="
         << result.quality_gate_reason
         << ".";
    result.note = note.str();
    return result;
}

}  // namespace vsat
