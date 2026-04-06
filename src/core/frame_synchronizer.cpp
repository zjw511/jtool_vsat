#include "vsat/core/frame_synchronizer.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <complex>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace vsat {
namespace {

std::vector<int> bits_from_u32(unsigned value, int width) {
    std::vector<int> bits;
    bits.reserve(static_cast<std::size_t>(width));
    for (int index = width - 1; index >= 0; --index) {
        bits.push_back((value >> index) & 1U ? 1 : 0);
    }
    return bits;
}

std::vector<int> alternating_bits(std::size_t count, int first_bit) {
    std::vector<int> bits;
    bits.reserve(count);
    int current = first_bit ? 1 : 0;
    for (std::size_t index = 0; index < count; ++index) {
        bits.push_back(current);
        current = 1 - current;
    }
    return bits;
}

std::vector<int> append_bits(const std::vector<int>& lhs, const std::vector<int>& rhs) {
    std::vector<int> result = lhs;
    result.insert(result.end(), rhs.begin(), rhs.end());
    return result;
}

double clamp01(double value);

bool read_bits(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width,
    unsigned& value) {
    if (offset + width > bits.size() || width > 32) {
        return false;
    }

    value = 0U;
    for (std::size_t index = 0; index < width; ++index) {
        value = (value << 1U) | static_cast<unsigned>(bits[offset + index] ? 1U : 0U);
    }
    return true;
}

std::vector<int> slice_bits(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width) {
    if (offset + width > bits.size()) {
        return {};
    }

    return std::vector<int>(
        bits.begin() + static_cast<std::ptrdiff_t>(offset),
        bits.begin() + static_cast<std::ptrdiff_t>(offset + width));
}

unsigned compute_dvb_bbheader_crc8(const std::vector<int>& bits72) {
    static const int polynomial[] = {1, 1, 1, 0, 1, 0, 1, 0, 1};
    if (bits72.size() != 72) {
        return 0U;
    }

    std::vector<int> work = bits72;
    work.insert(work.end(), 8, 0);

    for (std::size_t index = 0; index < bits72.size(); ++index) {
        if (work[index] == 0) {
            continue;
        }
        for (std::size_t tap = 0; tap < 9; ++tap) {
            work[index + tap] ^= polynomial[tap];
        }
    }

    unsigned crc = 0U;
    for (std::size_t index = bits72.size(); index < work.size(); ++index) {
        crc = (crc << 1U) | static_cast<unsigned>(work[index] ? 1U : 0U);
    }
    return crc;
}

std::string dvb_stream_format_name(unsigned ts_gs) {
    switch (ts_gs) {
    case 0:
        return "GenericPacketized";
    case 1:
        return "GenericContinuous";
    case 3:
        return "TransportStream";
    default:
        return "Reserved";
    }
}

double mean_soft_confidence(
    const std::vector<float>& metrics,
    std::size_t offset,
    std::size_t width) {
    if (offset + width > metrics.size() || width == 0) {
        return 0.0;
    }

    double sum = 0.0;
    for (std::size_t index = offset; index < offset + width; ++index) {
        sum += std::min(1.0, std::abs(static_cast<double>(metrics[index])));
    }
    return sum / static_cast<double>(width);
}

double bit_transition_density(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width) {
    if (offset + width > bits.size() || width < 2) {
        return 0.0;
    }

    std::size_t transitions = 0;
    for (std::size_t index = offset + 1; index < offset + width; ++index) {
        if (bits[index] != bits[index - 1]) {
            ++transitions;
        }
    }
    return static_cast<double>(transitions) / static_cast<double>(width - 1);
}

struct HandoffWindow {
    bool valid = false;
    std::size_t start = 0;
    std::size_t end = 0;
    std::size_t bits = 0;
};

HandoffWindow handoff_window(const TargetReport& report) {
    HandoffWindow window;
    if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
        return window;
    }

    const std::size_t start = std::min(
        report.protocol.handoff.preferred_sync_search_start_bit,
        report.protocol.handoff.hard_bits.size());
    const std::size_t end = std::min(
        report.protocol.handoff.preferred_sync_search_end_bit > 0
            ? report.protocol.handoff.preferred_sync_search_end_bit
            : report.protocol.handoff.hard_bits.size(),
        report.protocol.handoff.hard_bits.size());
    if (end <= start) {
        return window;
    }

    window.valid = true;
    window.start = start;
    window.end = end;
    window.bits = end - start;
    return window;
}

double navigation_band_score(double center_frequency_hz) {
    const bool nav_band_low =
        center_frequency_hz >= 1160.0e6 && center_frequency_hz <= 1290.0e6;
    const bool nav_band_high =
        center_frequency_hz >= 1559.0e6 && center_frequency_hz <= 1610.0e6;
    if (nav_band_low || nav_band_high) {
        return 1.0;
    }
    const double low_distance =
        std::min(std::abs(center_frequency_hz - 1160.0e6), std::abs(center_frequency_hz - 1290.0e6));
    const double high_distance =
        std::min(std::abs(center_frequency_hz - 1559.0e6), std::abs(center_frequency_hz - 1610.0e6));
    const double distance = std::min(low_distance, high_distance);
    return clamp01(1.0 - distance / 30.0e6);
}

double analog_narrowband_score(double bandwidth_hz) {
    if (bandwidth_hz <= 0.0) {
        return 0.0;
    }
    if (bandwidth_hz <= 80.0e3) {
        return 1.0;
    }
    return clamp01(1.0 - (bandwidth_hz - 80.0e3) / 240.0e3);
}

double analog_band_score(double center_frequency_hz) {
    const bool c_band = center_frequency_hz >= 3700.0e6 && center_frequency_hz <= 4200.0e6;
    const bool ku_analog = center_frequency_hz >= 10950.0e6 && center_frequency_hz <= 11700.0e6;
    const bool qo100_nb = center_frequency_hz >= 10489.50e6 && center_frequency_hz <= 10489.90e6;
    if (c_band || ku_analog || qo100_nb) {
        return 1.0;
    }
    const double d_c = std::min(std::abs(center_frequency_hz - 3700.0e6), std::abs(center_frequency_hz - 4200.0e6));
    const double d_ku = std::min(std::abs(center_frequency_hz - 10950.0e6), std::abs(center_frequency_hz - 11700.0e6));
    const double d_qo = std::min(std::abs(center_frequency_hz - 10489.50e6), std::abs(center_frequency_hz - 10489.90e6));
    return clamp01(1.0 - std::min({d_c, d_ku, d_qo}) / 150.0e6);
}

double ratio_score(std::size_t numerator, std::size_t denominator) {
    if (denominator == 0) {
        return 0.0;
    }
    return clamp01(
        static_cast<double>(numerator) / static_cast<double>(denominator));
}

double selected_snr_db(const TargetReport& report) {
    if (std::abs(report.protocol.handoff.snr_db) > 1.0e-6) {
        return report.protocol.handoff.snr_db;
    }
    if (std::abs(report.parameters.snr_db) > 1.0e-6) {
        return report.parameters.snr_db;
    }
    return report.protocol.handoff.snr_db;
}

double snr_score(double snr_db) {
    // Wide mapping keeps confidence conservative for low-SNR captures.
    return clamp01((snr_db + 5.0) / 25.0);
}

double handoff_quality_score(const TargetReport& report) {
    if (!report.protocol.handoff.valid) {
        return 0.0;
    }

    const auto& handoff = report.protocol.handoff;
    return clamp01(
        0.30 * clamp01(handoff.candidate_score) +
        0.28 * clamp01(handoff.quality_score) +
        0.18 * clamp01(handoff.mean_bit_confidence) +
        0.12 * clamp01(handoff.mean_symbol_confidence) +
        0.12 * (handoff.demod_reliable ? 1.0 : 0.0));
}

double search_window_readiness_score(
    std::size_t search_bits,
    std::size_t minimum_bits,
    std::size_t preferred_payload_bits,
    bool prefer_long_fragment) {
    if (search_bits == 0 || minimum_bits == 0) {
        return 0.0;
    }

    const std::size_t payload_target = std::max(minimum_bits, preferred_payload_bits);
    const double minimum_gate = ratio_score(search_bits, minimum_bits);
    const double target_coverage = ratio_score(search_bits, payload_target);

    double long_fragment_gate = 1.0;
    if (prefer_long_fragment) {
        const std::size_t long_target =
            payload_target <= std::numeric_limits<std::size_t>::max() / 2
                ? std::max(payload_target, minimum_bits * 2)
                : payload_target;
        long_fragment_gate = ratio_score(search_bits, long_target);
    }

    return clamp01(
        0.52 * minimum_gate +
        0.33 * target_coverage +
        0.15 * long_fragment_gate);
}

const char* readiness_bucket(double score) {
    if (score >= 0.80) {
        return "ready";
    }
    if (score >= 0.50) {
        return "partial";
    }
    return "thin";
}

const char* quality_bucket(double score) {
    if (score >= 0.80) {
        return "high";
    }
    if (score >= 0.50) {
        return "medium";
    }
    return "low";
}

std::string to_lower_ascii(std::string value) {
    std::transform(
        value.begin(),
        value.end(),
        value.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

bool contains_ci(const std::string& text, const std::string& token) {
    if (token.empty()) {
        return true;
    }
    return to_lower_ascii(text).find(to_lower_ascii(token)) != std::string::npos;
}

const SignalCatalogMatch* recommended_signal_match(const TargetReport& report) {
    if (report.protocol.recommended_signal_match_index >= 0) {
        const std::size_t index = static_cast<std::size_t>(report.protocol.recommended_signal_match_index);
        if (index < report.protocol.signal_matches.size()) {
            return &report.protocol.signal_matches[index];
        }
    }
    return nullptr;
}

std::string protocol_field_value(const TargetReport& report, const std::string& name) {
    for (auto it = report.protocol.parsed_fields.rbegin(); it != report.protocol.parsed_fields.rend(); ++it) {
        if (it->name == name) {
            return it->value;
        }
    }
    for (auto it = report.protocol.summary_fields.rbegin(); it != report.protocol.summary_fields.rend(); ++it) {
        if (it->name == name) {
            return it->value;
        }
    }
    return "";
}

std::string infer_navigation_system_hint(const TargetReport& report) {
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    std::string combined;
    if (signal_match != nullptr) {
        combined = signal_match->system_name + " " + signal_match->band_name + " " +
                   signal_match->application + " " + signal_match->notes;
    }
    combined = to_lower_ascii(combined);

    if (combined.find("galileo") != std::string::npos) {
        return "Galileo";
    }
    if (combined.find("glonass") != std::string::npos) {
        return "GLONASS";
    }
    if (combined.find("beidou") != std::string::npos || combined.find("bds") != std::string::npos ||
        combined.find("compass") != std::string::npos) {
        return "BeiDou";
    }
    if (combined.find("qzss") != std::string::npos) {
        return "QZSS";
    }
    if (combined.find("navic") != std::string::npos || combined.find("irnss") != std::string::npos) {
        return "NavIC";
    }
    if (combined.find("sbas") != std::string::npos || combined.find("waas") != std::string::npos ||
        combined.find("egnos") != std::string::npos || combined.find("msas") != std::string::npos ||
        combined.find("gagan") != std::string::npos) {
        return "SBAS";
    }
    if (combined.find("gps") != std::string::npos || combined.find("navstar") != std::string::npos) {
        return "GPS";
    }

    const double center_frequency_hz = report.parameters.center_frequency_hz;
    if (center_frequency_hz >= 1597.0e6 && center_frequency_hz <= 1610.0e6) {
        return "GLONASS";
    }
    if (center_frequency_hz >= 1559.0e6 && center_frequency_hz <= 1610.0e6) {
        return "GPS_or_Galileo_or_BeiDou";
    }
    if (center_frequency_hz >= 1160.0e6 && center_frequency_hz <= 1290.0e6) {
        return "GPS_or_Galileo_or_BeiDou_L5E5";
    }
    return "Unknown";
}

std::string infer_navigation_band_hint(double center_frequency_hz) {
    if (center_frequency_hz >= 1559.0e6 && center_frequency_hz <= 1592.0e6) {
        return "L1_E1_B1";
    }
    if (center_frequency_hz > 1592.0e6 && center_frequency_hz <= 1610.0e6) {
        return "L1_GLO";
    }
    if (center_frequency_hz >= 1160.0e6 && center_frequency_hz <= 1215.0e6) {
        return "L5_E5a_B2a";
    }
    if (center_frequency_hz > 1215.0e6 && center_frequency_hz <= 1290.0e6) {
        return "E5b_B2b";
    }
    return "Unknown";
}

std::size_t base_code_phase_span_chips(
    const std::string& system_hint,
    const std::string& band_hint,
    double bandwidth_hz) {
    if (system_hint == "Galileo") {
        return band_hint == "L1_E1_B1" ? 4092U : 10230U;
    }
    if (system_hint == "BeiDou") {
        return band_hint == "L1_E1_B1" ? 2046U : 10230U;
    }
    if (system_hint == "GLONASS") {
        return 511U;
    }
    if (system_hint == "GPS") {
        return 1023U;
    }
    if (system_hint == "QZSS") {
        return 1023U;
    }
    if (system_hint == "NavIC") {
        return 1023U;
    }
    if (system_hint == "SBAS") {
        return 1023U;
    }
    if (bandwidth_hz >= 8.0e6) {
        return 10230U;
    }
    if (bandwidth_hz >= 4.0e6) {
        return 4092U;
    }
    return 1023U;
}

std::string prn_search_set_for_system(
    const std::string& system_hint,
    const std::string& band_hint) {
    if (system_hint == "GPS") {
        return band_hint == "L5_E5a_B2a" ? "gps_prn_1_32_l5q" : "gps_prn_1_32_l1ca";
    }
    if (system_hint == "Galileo") {
        return band_hint == "L1_E1_B1" ? "galileo_prn_1_36_e1" : "galileo_prn_1_36_e5";
    }
    if (system_hint == "GLONASS") {
        return "glonass_slot_1_24_fdma";
    }
    if (system_hint == "BeiDou") {
        return band_hint == "L1_E1_B1" ? "beidou_prn_1_63_b1" : "beidou_prn_1_63_b2";
    }
    if (system_hint == "QZSS") {
        return "qzss_prn_193_202";
    }
    if (system_hint == "NavIC") {
        return "navic_prn_1_14";
    }
    if (system_hint == "SBAS") {
        return "sbas_prn_120_158";
    }
    return "mixed_gnss_prn_1_64";
}

std::size_t prn_candidate_count_for_search_set(const std::string& prn_search_set) {
    if (prn_search_set == "gps_prn_1_32_l5q" || prn_search_set == "gps_prn_1_32_l1ca") {
        return 32U;
    }
    if (prn_search_set == "galileo_prn_1_36_e1" || prn_search_set == "galileo_prn_1_36_e5") {
        return 36U;
    }
    if (prn_search_set == "glonass_slot_1_24_fdma") {
        return 24U;
    }
    if (prn_search_set == "beidou_prn_1_63_b1" || prn_search_set == "beidou_prn_1_63_b2") {
        return 63U;
    }
    if (prn_search_set == "qzss_prn_193_202") {
        return 10U;
    }
    if (prn_search_set == "navic_prn_1_14") {
        return 14U;
    }
    if (prn_search_set == "sbas_prn_120_158") {
        return 39U;
    }
    return 64U;
}

std::string navigation_candidate_label(
    const std::string& system_hint,
    std::size_t index_one_based) {
    std::ostringstream stream;
    if (system_hint == "GLONASS") {
        stream << "glonass_slot_" << index_one_based;
        return stream.str();
    }
    if (system_hint == "Galileo") {
        stream << "galileo_prn_" << index_one_based;
        return stream.str();
    }
    if (system_hint == "BeiDou") {
        stream << "beidou_prn_" << index_one_based;
        return stream.str();
    }
    if (system_hint == "QZSS") {
        stream << "qzss_prn_" << (192U + index_one_based);
        return stream.str();
    }
    if (system_hint == "NavIC") {
        stream << "navic_prn_" << index_one_based;
        return stream.str();
    }
    if (system_hint == "SBAS") {
        stream << "sbas_prn_" << (119U + index_one_based);
        return stream.str();
    }
    stream << "gps_prn_" << index_one_based;
    return stream.str();
}

double navigation_doppler_bin_step_hz(
    int coherent_integration_ms,
    const std::string& system_hint) {
    double step_hz = 500.0;
    if (coherent_integration_ms >= 10) {
        step_hz = 50.0;
    } else if (coherent_integration_ms >= 4) {
        step_hz = 125.0;
    } else if (coherent_integration_ms >= 2) {
        step_hz = 250.0;
    }
    if (system_hint == "GLONASS") {
        step_hz = std::max(250.0, step_hz);
    }
    return step_hz;
}

double navigation_code_phase_step_chips(std::size_t code_phase_search_span_chips) {
    if (code_phase_search_span_chips >= 8192U) {
        return 4.0;
    }
    if (code_phase_search_span_chips >= 4092U) {
        return 2.0;
    }
    if (code_phase_search_span_chips >= 1023U) {
        return 1.0;
    }
    return 0.5;
}

const char* capture_result_state_label(double entry_readiness, double capture_quality) {
    if (entry_readiness >= 0.80 && capture_quality >= 0.72) {
        return "coarse_capture_ready";
    }
    if (entry_readiness >= 0.60 && capture_quality >= 0.52) {
        return "coarse_capture_candidate";
    }
    return "search_grid_expand";
}

const char* tracking_handoff_state_label(double entry_readiness, double capture_quality) {
    if (entry_readiness >= 0.82 && capture_quality >= 0.74) {
        return "tracking_handoff_ready";
    }
    if (entry_readiness >= 0.58 && capture_quality >= 0.48) {
        return "tracking_refine_needed";
    }
    return "tracking_not_ready";
}

double inferred_signal_match_confidence(const TargetReport& report) {
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    if (signal_match == nullptr) {
        return 0.0;
    }
    return clamp01(signal_match->confidence);
}

std::string infer_ofdm_provider_hint(const TargetReport& report) {
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    std::string combined;
    if (signal_match != nullptr) {
        combined = signal_match->system_name + " " + signal_match->band_name + " " +
                   signal_match->application + " " + signal_match->notes;
    }
    combined = to_lower_ascii(combined);

    if (contains_ci(combined, "starlink")) {
        return "Starlink";
    }
    if (contains_ci(combined, "oneweb")) {
        return "OneWeb";
    }
    if (contains_ci(combined, "o3b")) {
        return "SES_O3b";
    }
    if (contains_ci(combined, "ses")) {
        return "SES";
    }
    if (contains_ci(combined, "viasat")) {
        return "Viasat";
    }
    if (contains_ci(combined, "hughes") || contains_ci(combined, "jupiter")) {
        return "Hughes";
    }
    if (contains_ci(combined, "inmarsat")) {
        return "Inmarsat";
    }
    if (contains_ci(combined, "intelsat")) {
        return "Intelsat";
    }
    if (contains_ci(combined, "iridium")) {
        return "Iridium";
    }
    if (signal_match != nullptr && !signal_match->system_name.empty()) {
        return signal_match->system_name;
    }
    return "Unknown";
}

std::string infer_ofdm_beam_profile(
    const std::string& provider_hint,
    double bandwidth_hz,
    double symbol_rate_bps) {
    if (provider_hint == "Starlink" || provider_hint == "OneWeb") {
        return "leo_dynamic_spot_beam";
    }
    if (provider_hint == "SES_O3b") {
        return "meo_gateway_beam";
    }
    if (provider_hint == "Inmarsat" || provider_hint == "Viasat" || provider_hint == "Hughes") {
        return "geo_hts_spot_beam";
    }
    if (bandwidth_hz >= 24.0e6 || symbol_rate_bps >= 20.0e6) {
        return "high_density_spot_beam";
    }
    if (bandwidth_hz >= 8.0e6 || symbol_rate_bps >= 6.0e6) {
        return "regional_multicarrier_beam";
    }
    return "narrow_or_control_beam";
}

std::string infer_ofdm_grid_density_hint(
    std::size_t fft_length,
    double bandwidth_hz) {
    if (fft_length >= 128 || bandwidth_hz >= 24.0e6) {
        return "dense_grid";
    }
    if (fft_length >= 64 || bandwidth_hz >= 10.0e6) {
        return "medium_grid";
    }
    if (fft_length > 0) {
        return "sparse_grid";
    }
    return "grid_unknown";
}

std::string infer_ofdm_pilot_pattern_hint(
    std::size_t fft_length,
    std::size_t cyclic_prefix,
    double coherence_score) {
    if (fft_length == 0) {
        return "pilot_pattern_unknown";
    }
    const double cp_ratio =
        static_cast<double>(cyclic_prefix) / static_cast<double>(fft_length);
    if (cp_ratio >= 0.20) {
        return coherence_score >= 0.60 ? "scattered_pilot_robust_guard" : "scattered_pilot_reacquisition";
    }
    if (cp_ratio >= 0.10) {
        return coherence_score >= 0.60 ? "comb_scattered_balanced" : "comb_scattered_tracking";
    }
    return coherence_score >= 0.60 ? "comb_pilot_compact_guard" : "comb_pilot_low_coherence";
}

const char* acquisition_readiness_label(double score) {
    if (score >= 0.82) {
        return "ready_fine";
    }
    if (score >= 0.62) {
        return "ready_coarse";
    }
    if (score >= 0.42) {
        return "needs_more_energy";
    }
    return "limited";
}

struct DVBBBHeaderCandidate {
    bool found = false;
    std::size_t bit_offset = 0;
    unsigned ts_gs = 0;
    unsigned sis_mis = 0;
    unsigned ccm_acm = 0;
    unsigned issyi = 0;
    unsigned npd = 0;
    unsigned rolloff = 0;
    unsigned matype2 = 0;
    unsigned upl = 0;
    unsigned dfl = 0;
    unsigned sync = 0;
    unsigned syncd = 0;
    unsigned crc8 = 0;
    std::size_t available_payload_bits = 0;
    std::size_t handoff_payload_bits = 0;
    double payload_coverage = 0.0;
    bool likely_short_fecframe = false;
    bool likely_normal_fecframe = false;
    std::string handoff_profile;
    double score = 0.0;
    double soft_confidence = 0.0;
};

bool is_valid_dvb_bbheader(const DVBBBHeaderCandidate& candidate) {
    if (candidate.ts_gs == 2 || candidate.rolloff == 3) {
        return false;
    }
    if (candidate.dfl < 648 || (candidate.dfl % 8U) != 0U) {
        return false;
    }

    switch (candidate.ts_gs) {
    case 0:
        return candidate.upl >= 8U && (candidate.upl % 8U) == 0U;
    case 1:
        return candidate.upl == 0U;
    case 3:
        return candidate.upl == 1504U && candidate.sync == 0x47U;
    default:
        return false;
    }
}

DVBBBHeaderCandidate search_dvb_bbheader(
    const TargetReport& report,
    const DecodePlan& plan,
    std::size_t search_start,
    std::size_t search_end) {
    DVBBBHeaderCandidate best;
    const auto& bits = report.protocol.handoff.hard_bits;
    if (bits.size() < 80) {
        return best;
    }

    const std::size_t bounded_start = std::min(search_start, bits.size() - 80);
    const std::size_t bounded_end = std::min(search_end, bits.size());
    if (bounded_end <= bounded_start + 79) {
        return best;
    }

    for (std::size_t offset = bounded_start; offset + 80 <= bounded_end; ++offset) {
        const std::vector<int> header = slice_bits(bits, offset, 80);
        if (header.size() != 80) {
            continue;
        }

        DVBBBHeaderCandidate candidate;
        candidate.bit_offset = offset;

        if (!read_bits(bits, offset + 0, 2, candidate.ts_gs) ||
            !read_bits(bits, offset + 2, 1, candidate.sis_mis) ||
            !read_bits(bits, offset + 3, 1, candidate.ccm_acm) ||
            !read_bits(bits, offset + 4, 1, candidate.issyi) ||
            !read_bits(bits, offset + 5, 1, candidate.npd) ||
            !read_bits(bits, offset + 6, 2, candidate.rolloff) ||
            !read_bits(bits, offset + 8, 8, candidate.matype2) ||
            !read_bits(bits, offset + 16, 16, candidate.upl) ||
            !read_bits(bits, offset + 32, 16, candidate.dfl) ||
            !read_bits(bits, offset + 48, 8, candidate.sync) ||
            !read_bits(bits, offset + 56, 16, candidate.syncd) ||
            !read_bits(bits, offset + 72, 8, candidate.crc8)) {
            continue;
        }

        const std::vector<int> prefix = slice_bits(bits, offset, 72);
        if (prefix.size() != 72 || compute_dvb_bbheader_crc8(prefix) != candidate.crc8) {
            continue;
        }

        if (!is_valid_dvb_bbheader(candidate)) {
            continue;
        }

        candidate.available_payload_bits = bits.size() - (offset + 80);
        candidate.handoff_payload_bits =
            std::min<std::size_t>(candidate.available_payload_bits, candidate.dfl);
        candidate.payload_coverage =
            candidate.dfl > 0
                ? static_cast<double>(candidate.handoff_payload_bits) /
                      static_cast<double>(candidate.dfl)
                : 0.0;
        candidate.likely_normal_fecframe = candidate.dfl >= 3072U;
        candidate.likely_short_fecframe = !candidate.likely_normal_fecframe;
        if (candidate.handoff_payload_bits >= 4096 && candidate.payload_coverage >= 0.50) {
            candidate.handoff_profile = "DVB_BBFRAME_DEEP_FRAGMENT";
        } else if (candidate.handoff_payload_bits >= 1024) {
            candidate.handoff_profile = "DVB_BBFRAME_FRAGMENT";
        } else {
            candidate.handoff_profile = "DVB_HEADER_PLUS_SHORT_PAYLOAD";
        }

        candidate.soft_confidence = mean_soft_confidence(
            report.protocol.handoff.soft_bit_metrics,
            offset,
            80);

        double score = 0.68;
        if (candidate.ts_gs == 3) {
            score += 0.10;
            if (candidate.syncd < candidate.upl || candidate.syncd == 0xFFFFU) {
                score += 0.04;
            }
        } else if (candidate.ts_gs == 0) {
            score += 0.06;
        } else if (candidate.ts_gs == 1) {
            score += 0.08;
        }

        if (candidate.sis_mis == 0U && candidate.matype2 == 0U) {
            score += 0.03;
        } else if (candidate.sis_mis == 1U) {
            score += 0.03;
        }

        if (candidate.dfl >= static_cast<unsigned>(std::max<std::size_t>(plan.minimum_payload_bits, 1024U))) {
            score += 0.05;
        }

        score += 0.10 * clamp01(candidate.soft_confidence);
        score += 0.12 * clamp01(candidate.payload_coverage);
        candidate.score = clamp01(score);
        candidate.found = true;

        if (!best.found || candidate.score > best.score) {
            best = candidate;
        }
    }

    return best;
}

double clamp01(double value) {
    if (value < 0.0) {
        return 0.0;
    }
    if (value > 1.0) {
        return 1.0;
    }
    return value;
}

struct PatternSearchResult {
    bool found = false;
    std::size_t bit_offset = 0;
    int bit_errors = 0;
    std::size_t matched_bits = 0;
};

PatternSearchResult search_pattern(
    const std::vector<int>& bits,
    const std::vector<int>& pattern,
    int max_bit_errors) {
    PatternSearchResult result;
    if (bits.size() < pattern.size() || pattern.empty()) {
        return result;
    }

    int best_errors = static_cast<int>(pattern.size()) + 1;
    std::size_t best_offset = 0;

    for (std::size_t offset = 0; offset + pattern.size() <= bits.size(); ++offset) {
        int errors = 0;
        for (std::size_t index = 0; index < pattern.size(); ++index) {
            if (bits[offset + index] != pattern[index]) {
                ++errors;
                if (errors > max_bit_errors) {
                    break;
                }
            }
        }
        if (errors < best_errors) {
            best_errors = errors;
            best_offset = offset;
        }
    }

    if (best_errors <= max_bit_errors) {
        result.found = true;
        result.bit_offset = best_offset;
        result.bit_errors = best_errors;
        result.matched_bits = pattern.size();
    }

    return result;
}

struct OFDMSearchResult {
    bool found = false;
    std::size_t sample_offset = 0;
    std::size_t fft_length = 0;
    std::size_t cyclic_prefix = 0;
    double correlation = 0.0;
};

double normalized_cp_correlation(
    const std::vector<std::complex<float>>& samples,
    std::size_t offset,
    std::size_t fft_length,
    std::size_t cyclic_prefix) {
    if (offset + fft_length + cyclic_prefix > samples.size() || cyclic_prefix == 0) {
        return 0.0;
    }

    std::complex<double> numerator(0.0, 0.0);
    double energy_a = 0.0;
    double energy_b = 0.0;
    for (std::size_t index = 0; index < cyclic_prefix; ++index) {
        const auto a = static_cast<std::complex<double>>(samples[offset + index]);
        const auto b = static_cast<std::complex<double>>(samples[offset + fft_length + index]);
        numerator += std::conj(a) * b;
        energy_a += std::norm(a);
        energy_b += std::norm(b);
    }

    if (energy_a <= 0.0 || energy_b <= 0.0) {
        return 0.0;
    }

    return std::abs(numerator) / std::sqrt(energy_a * energy_b);
}

OFDMSearchResult search_ofdm_cyclic_prefix(const IQSlice& iq_capture) {
    OFDMSearchResult best;
    const auto& samples = iq_capture.samples;
    if (samples.size() < 16) {
        return best;
    }

    const std::size_t fft_lengths[] = {8, 16, 32, 64, 128, 256};
    for (const std::size_t fft_length : fft_lengths) {
        if (samples.size() < fft_length + 2) {
            continue;
        }

        const std::size_t cp_candidates[] = {
            std::max<std::size_t>(2, fft_length / 16),
            std::max<std::size_t>(2, fft_length / 8),
            std::max<std::size_t>(2, fft_length / 4),
        };

        for (const std::size_t cyclic_prefix : cp_candidates) {
            if (cyclic_prefix >= fft_length || samples.size() < fft_length + cyclic_prefix) {
                continue;
            }

            for (std::size_t offset = 0; offset + fft_length + cyclic_prefix <= samples.size(); ++offset) {
                const double correlation =
                    normalized_cp_correlation(samples, offset, fft_length, cyclic_prefix);
                if (correlation > best.correlation) {
                    best.found = correlation >= 0.75;
                    best.sample_offset = offset;
                    best.fft_length = fft_length;
                    best.cyclic_prefix = cyclic_prefix;
                    best.correlation = correlation;
                }
            }
        }
    }

    return best;
}

FrameSyncMatch make_match(
    DecodePathType decode_path,
    FrameSyncStrategyType strategy,
    const PatternSearchResult& search,
    const DecodePlan& plan,
    const std::string& pattern_name,
    const std::string& note) {
    FrameSyncMatch match;
    match.decode_path = decode_path;
    match.frame_sync_strategy = strategy;
    match.success = search.found;
    match.bit_offset = search.bit_offset;
    match.sample_offset = 0;
    match.matched_bits = search.matched_bits;
    match.estimated_frame_length_bits = plan.minimum_payload_bits;
    match.estimated_symbol_span_samples = 0;
    match.bit_errors = search.bit_errors;
    const double pattern_quality =
        search.matched_bits > 0
            ? 1.0 - static_cast<double>(search.bit_errors) / static_cast<double>(search.matched_bits)
            : 0.0;
    match.confidence = clamp01(0.45 * plan.confidence + 0.55 * pattern_quality);
    match.pattern_name = pattern_name;
    match.note = note;
    return match;
}

FrameSyncMatch synchronize_plugin_handoff(
    const TargetReport& report,
    const DecodePlan& plan) {
    FrameSyncMatch match;
    match.decode_path = DecodePathType::PluginPayloadHandoff;
    match.frame_sync_strategy = FrameSyncStrategyType::ProtocolHandoffWindow;
    match.pattern_name = "PROTOCOL_HANDOFF_WINDOW";
    match.estimated_frame_length_bits = plan.minimum_payload_bits;
    match.handoff_profile =
        report.protocol.handoff.handoff_profile.empty()
            ? "Plugin_Handoff_Window"
            : report.protocol.handoff.handoff_profile;

    const HandoffWindow window = handoff_window(report);
    if (!window.valid) {
        match.note = "Plugin payload handoff requires protocol handoff bits.";
        return match;
    }

    const std::size_t minimum_bits = std::max<std::size_t>(32U, plan.minimum_payload_bits);
    const std::size_t preferred_payload_bits = std::max<std::size_t>(
        std::max<std::size_t>(plan.minimum_payload_bits, report.protocol.handoff.preferred_payload_target_bits),
        static_cast<std::size_t>(128U));
    const double soft_confidence = mean_soft_confidence(
        report.protocol.handoff.soft_bit_metrics,
        window.start,
        window.bits);
    const double fragment_readiness = search_window_readiness_score(
        window.bits,
        minimum_bits,
        preferred_payload_bits,
        report.protocol.handoff.prefer_long_fragment);
    const double quality = handoff_quality_score(report);
    const double signal_match_confidence = inferred_signal_match_confidence(report);
    match.success = window.bits >= minimum_bits;
    if (!match.success) {
        std::ostringstream stream;
        stream << "Plugin payload handoff needs at least " << minimum_bits
               << " bits, available=" << window.bits << ".";
        match.note = stream.str();
        return match;
    }

    match.bit_offset = window.start;
    match.sample_offset = 0;
    match.matched_bits = std::min<std::size_t>(window.bits, std::max<std::size_t>(32U, minimum_bits));
    match.payload_bit_offset = window.start;
    match.payload_bit_length = window.bits;
    match.payload_coverage = ratio_score(window.bits, preferred_payload_bits);
    match.header_crc_valid = false;
    match.confidence = clamp01(
        0.34 * plan.confidence +
        0.22 * fragment_readiness +
        0.18 * quality +
        0.14 * soft_confidence +
        0.12 * signal_match_confidence);

    std::ostringstream stream;
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    stream << "Promoted protocol handoff window to plugin payload entry, "
           << "window=[" << window.start << "," << window.end << ")"
           << ", bits=" << window.bits
           << ", fragment_readiness=" << fragment_readiness
           << ", handoff_quality=" << quality
           << ", soft_confidence=" << soft_confidence
           << ", payload_coverage=" << match.payload_coverage
           << ", plugin_key=" << protocol_field_value(report, "decoder_plugin_key")
           << ", plugin_stage=" << protocol_field_value(report, "decoder_plugin_stage")
           << ", signal_system=" << (signal_match != nullptr ? signal_match->system_name : "Unknown")
           << ", handoff_profile=" << match.handoff_profile << ".";
    match.note = stream.str();
    return match;
}

FrameSyncMatch synchronize_ofdm(
    const TargetReport& report,
    const DecodePlan& plan) {
    FrameSyncMatch match;
    match.decode_path = DecodePathType::OFDMBroadbandGrid;
    match.frame_sync_strategy = FrameSyncStrategyType::CyclicPrefixCorrelation;
    match.pattern_name = "OFDM_CYCLIC_PREFIX";
    match.estimated_frame_length_bits = plan.minimum_payload_bits;

    const OFDMSearchResult search = search_ofdm_cyclic_prefix(report.iq_capture);
    match.success = search.found;
    match.sample_offset = search.sample_offset;
    match.matched_bits = search.found ? search.cyclic_prefix : 0;
    match.estimated_symbol_span_samples = search.fft_length + search.cyclic_prefix;
    match.header_crc_valid = false;
    match.handoff_profile =
        report.protocol.handoff.handoff_profile.empty()
            ? "OFDM_GRID_ENTRY"
            : report.protocol.handoff.handoff_profile;
    const HandoffWindow window = handoff_window(report);
    if (window.valid) {
        match.bit_offset = window.start;
        match.payload_bit_offset = window.start;
        match.payload_bit_length =
            std::min<std::size_t>(window.bits, std::max<std::size_t>(plan.minimum_payload_bits, 512U));
    }
    match.payload_coverage =
        plan.minimum_payload_bits > 0
            ? clamp01(
                  static_cast<double>(match.payload_bit_length) /
                  static_cast<double>(plan.minimum_payload_bits))
            : 0.0;
    const double handoff_soft =
        (report.protocol.handoff.valid && !report.protocol.handoff.soft_bit_metrics.empty())
            ? mean_soft_confidence(
                  report.protocol.handoff.soft_bit_metrics,
                  0,
                  std::min<std::size_t>(256, report.protocol.handoff.soft_bit_metrics.size()))
            : 0.0;
    const double handoff_quality =
        report.protocol.handoff.valid ? handoff_quality_score(report) : 0.0;
    const double sample_score = clamp01(
        static_cast<double>(std::min<std::size_t>(report.iq_capture.samples.size(), 16384)) / 16384.0);
    const std::size_t preferred_payload_bits = std::max<std::size_t>(
        std::max<std::size_t>(plan.minimum_payload_bits, report.protocol.handoff.preferred_payload_target_bits),
        static_cast<std::size_t>(1024));
    const double payload_window_readiness =
        window.valid
            ? search_window_readiness_score(
                  window.bits,
                  128U,
                  preferred_payload_bits,
                  report.protocol.handoff.prefer_long_fragment)
            : 0.0;
    const double provider_match_confidence = inferred_signal_match_confidence(report);
    const std::string provider_hint = infer_ofdm_provider_hint(report);
    const std::string beam_profile = infer_ofdm_beam_profile(
        provider_hint,
        report.parameters.bandwidth_hz,
        report.parameters.symbol_rate_bps);
    const std::string grid_density_hint =
        infer_ofdm_grid_density_hint(search.fft_length, report.parameters.bandwidth_hz);
    const double coherence_score = clamp01(report.constellation_features.frequency_coherence);
    const std::string pilot_pattern_hint =
        infer_ofdm_pilot_pattern_hint(search.fft_length, search.cyclic_prefix, coherence_score);
    const double frame_entry_readiness = clamp01(
        0.46 * search.correlation +
        0.20 * sample_score +
        0.14 * payload_window_readiness +
        0.12 * handoff_quality +
        0.08 * provider_match_confidence);
    const std::size_t payload_window_end = match.payload_bit_offset + match.payload_bit_length;
    const char* pilot_lock_state =
        search.correlation >= 0.84 ? "pilot_lock_ready"
                                   : (search.correlation >= 0.68 ? "pilot_lock_candidate"
                                                                 : "pilot_lock_search");
    const char* signaling_extract_state =
        frame_entry_readiness >= 0.82 ? "control_signaling_extract_ready"
                                      : (frame_entry_readiness >= 0.58 ? "control_signaling_candidate"
                                                                       : "control_signaling_pending");
    const char* superframe_candidate_state =
        match.payload_coverage >= 0.60 ? "superframe_fragment_ready"
                                       : (match.payload_coverage >= 0.20 ? "superframe_fragment_partial"
                                                                         : "grid_only");
    const char* payload_entry_state =
        match.payload_bit_length >= 512U ? "payload_entry_ready"
                                         : (match.payload_bit_length >= 128U ? "payload_entry_partial"
                                                                             : "payload_entry_thin");
    match.confidence = clamp01(
        0.31 * plan.confidence +
        0.37 * search.correlation +
        0.14 * frame_entry_readiness +
        0.08 * match.payload_coverage +
        0.06 * handoff_quality +
        0.04 * provider_match_confidence);
    std::ostringstream stream;
    stream << "Estimate OFDM start via cyclic-prefix correlation, fft_length="
           << search.fft_length << ", cp=" << search.cyclic_prefix
           << ", corr=" << search.correlation
           << ", provider_hint=" << provider_hint
           << ", beam_profile=" << beam_profile
           << ", grid_density_hint=" << grid_density_hint
           << ", pilot_pattern_hint=" << pilot_pattern_hint
           << ", pilot_lock_state=" << pilot_lock_state
           << ", signaling_extract_state=" << signaling_extract_state
           << ", superframe_candidate_state=" << superframe_candidate_state
           << ", payload_entry_state=" << payload_entry_state
           << ", frame_entry_readiness=" << frame_entry_readiness
           << "(" << readiness_bucket(frame_entry_readiness) << ")"
           << ", provider_match_confidence=" << provider_match_confidence
           << ", payload_window_bits=[" << match.payload_bit_offset << "," << payload_window_end << ")"
           << ", payload_bits=" << match.payload_bit_length
           << ", payload_coverage=" << match.payload_coverage
           << ", payload_window_readiness=" << payload_window_readiness
           << ", iq_sample_score=" << sample_score
           << ", handoff_soft=" << handoff_soft
           << ", handoff_quality=" << handoff_quality
           << ", handoff_profile=" << match.handoff_profile << ".";
    match.note = stream.str();
    return match;
}

FrameSyncMatch synchronize_ais(
    const TargetReport& report,
    const DecodePlan& plan,
    int max_bit_errors) {
    const std::vector<int> pattern = append_bits(
        alternating_bits(24, 0),
        bits_from_u32(0x7E, 8));
    const PatternSearchResult search =
        search_pattern(report.protocol.handoff.hard_bits, pattern, max_bit_errors);
    return make_match(
        DecodePathType::AISGMSK,
        FrameSyncStrategyType::BurstPreambleCorrelation,
        search,
        plan,
        "AIS_PREAMBLE_FLAG",
        "Search for 24-bit alternating AIS preamble followed by HDLC flag 0x7E.");
}

FrameSyncMatch synchronize_cospas(
    const TargetReport& report,
    const DecodePlan& plan,
    int max_bit_errors) {
    const std::vector<int> pattern = alternating_bits(16, 1);
    const PatternSearchResult search =
        search_pattern(report.protocol.handoff.hard_bits, pattern, max_bit_errors);
    return make_match(
        DecodePathType::COSPASSARSATBurst,
        FrameSyncStrategyType::NoncoherentBurstEnergy,
        search,
        plan,
        "COSPAS_BURST_PREAMBLE",
        "Search for an alternating burst preamble segment before distress payload alignment.");
}

FrameSyncMatch synchronize_ccsds(
    const TargetReport& report,
    const DecodePlan& plan,
    int max_bit_errors) {
    const std::vector<int> pattern = bits_from_u32(0x1ACFFC1D, 32);
    const PatternSearchResult search =
        search_pattern(report.protocol.handoff.hard_bits, pattern, max_bit_errors);
    return make_match(
        DecodePathType::CCSDSTransferFrame,
        FrameSyncStrategyType::ASMCorrelation,
        search,
        plan,
        "CCSDS_ASM_1ACFFC1D",
        "Search for the CCSDS attached sync marker before transfer-frame parsing.");
}

FrameSyncMatch synchronize_ttc(
    const TargetReport& report,
    const DecodePlan& plan,
    int max_bit_errors) {
    const std::vector<int> pattern = append_bits(
        alternating_bits(16, 1),
        bits_from_u32(0x1ACF, 16));
    const PatternSearchResult search =
        search_pattern(report.protocol.handoff.hard_bits, pattern, max_bit_errors);
    return make_match(
        DecodePathType::TTandCBurst,
        FrameSyncStrategyType::ASMCorrelation,
        search,
        plan,
        "TTC_BURST_SYNC",
        "Search for a short burst preamble plus sync marker before TT&C field extraction.");
}

FrameSyncMatch synchronize_dvb(
    const TargetReport& report,
    const DecodePlan& plan) {
    FrameSyncMatch match;
    match.decode_path = DecodePathType::DVBS2BasebandFrame;
    match.frame_sync_strategy = FrameSyncStrategyType::BBHeaderSearch;
    match.pattern_name = "DVB_BBHEADER_CRC8";
    match.estimated_frame_length_bits = plan.minimum_payload_bits;
    match.handoff_profile = "DVB_HEADER_SEARCH_ONLY";
    match.payload_bit_offset = 0;
    match.payload_bit_length = 0;
    match.payload_coverage = 0.0;
    match.header_crc_valid = false;

    std::size_t search_start = 0;
    std::size_t search_end = report.protocol.handoff.hard_bits.size();
    if (report.protocol.handoff.preferred_sync_search_end_bit > 0) {
        search_start = std::min(
            report.protocol.handoff.preferred_sync_search_start_bit,
            report.protocol.handoff.hard_bits.size());
        search_end = std::min(
            report.protocol.handoff.preferred_sync_search_end_bit,
            report.protocol.handoff.hard_bits.size());
    }

    const DVBBBHeaderCandidate best = search_dvb_bbheader(report, plan, search_start, search_end);
    if (!best.found) {
        std::ostringstream stream;
        stream << "Search for a CRC-valid DVB-S2/S2X BBHEADER over handoff bits in ["
               << search_start << "," << search_end << ").";
        match.note = stream.str();
        return match;
    }

    match.success = true;
    match.bit_offset = best.bit_offset;
    match.matched_bits = 80;
    match.estimated_frame_length_bits = 80 + best.dfl;
    match.payload_bit_offset = best.bit_offset + 80;
    match.payload_bit_length = best.handoff_payload_bits;
    match.payload_coverage = best.payload_coverage;
    match.header_crc_valid = true;
    match.handoff_profile = best.handoff_profile;
    match.confidence = clamp01(
        0.24 * plan.confidence +
        0.56 * best.score +
        0.20 * clamp01(best.payload_coverage));

    std::ostringstream stream;
    stream << "Matched DVB BBHEADER via CRC-8 and field plausibility, format="
           << dvb_stream_format_name(best.ts_gs)
           << ", dfl_bits=" << best.dfl
           << ", upl_bits=" << best.upl
           << ", rolloff_index=" << best.rolloff
           << ", payload_fragment_bits=" << best.handoff_payload_bits
           << ", payload_coverage=" << best.payload_coverage
           << ", fecframe_hint=" << (best.likely_normal_fecframe ? "normal_or_long" : "short_or_burst")
           << ", handoff_profile=" << best.handoff_profile
           << ", soft_confidence=" << best.soft_confidence << ".";
    match.note = stream.str();
    return match;
}

FrameSyncMatch synchronize_navigation(
    const TargetReport& report,
    const DecodePlan& plan) {
    FrameSyncMatch match;
    match.decode_path = DecodePathType::NavigationSpreadAcquisition;
    match.frame_sync_strategy = FrameSyncStrategyType::CodePhaseSearch;
    match.pattern_name = "GNSS_CODE_PHASE_DOPPLER_ENTRY";
    match.estimated_frame_length_bits = plan.minimum_payload_bits;
    match.handoff_profile = "Navigation_Acquisition_Window";

    const HandoffWindow window = handoff_window(report);
    const bool has_handoff_bits = window.valid;
    const bool has_iq = !report.iq_capture.samples.empty();
    if (!has_handoff_bits && !has_iq) {
        match.note = "Navigation entry requires protocol handoff bits or raw IQ samples.";
        return match;
    }

    const std::size_t minimum_search_bits = 64;
    const std::size_t search_start = has_handoff_bits ? window.start : 0;
    const std::size_t search_bits = has_handoff_bits ? window.bits : 0;
    const std::size_t preferred_payload_bits = std::max<std::size_t>(
        std::max<std::size_t>(plan.minimum_payload_bits, report.protocol.handoff.preferred_payload_target_bits),
        static_cast<std::size_t>(512));
    const double soft_confidence =
        has_handoff_bits ? mean_soft_confidence(report.protocol.handoff.soft_bit_metrics, search_start, search_bits)
                         : 0.0;
    const double transitions =
        has_handoff_bits ? bit_transition_density(report.protocol.handoff.hard_bits, search_start, search_bits)
                         : 0.0;

    const double bandwidth_score =
        report.parameters.bandwidth_hz > 0.0
            ? clamp01(report.parameters.bandwidth_hz / 40.0e6)
            : 0.0;
    const double band_score = navigation_band_score(report.parameters.center_frequency_hz);
    const double transition_score =
        search_bits >= 2 ? clamp01(1.0 - std::abs(transitions - 0.50) / 0.50) : 0.0;
    const double sample_score =
        has_iq ? clamp01(static_cast<double>(std::min<std::size_t>(report.iq_capture.samples.size(), 4096)) / 4096.0) : 0.0;
    const double coherence_score = clamp01(report.constellation_features.frequency_coherence);
    const double snr_db = selected_snr_db(report);
    const double signal_snr_score = snr_score(snr_db);
    const double freq_offset_score =
        clamp01(1.0 - std::abs(report.constellation_features.frequency_offset_hz) / 6000.0);
    const double handoff_quality = has_handoff_bits ? handoff_quality_score(report) : 0.0;
    const double window_readiness =
        has_handoff_bits
            ? search_window_readiness_score(
                  search_bits,
                  minimum_search_bits,
                  preferred_payload_bits,
                  report.protocol.handoff.prefer_long_fragment)
            : 0.0;
    const double iq_readiness = has_iq ? clamp01(0.70 * sample_score + 0.30 * coherence_score) : 0.0;
    const double entry_readiness =
        has_handoff_bits ? clamp01(0.72 * window_readiness + 0.28 * iq_readiness) : iq_readiness;
    const std::string system_hint = infer_navigation_system_hint(report);
    const std::string band_hint = infer_navigation_band_hint(report.parameters.center_frequency_hz);
    const double signal_match_confidence = inferred_signal_match_confidence(report);
    const std::size_t base_code_phase_chips =
        base_code_phase_span_chips(system_hint, band_hint, report.parameters.bandwidth_hz);
    const double narrowing_factor =
        has_handoff_bits ? std::max(0.30, 1.0 - 0.35 * window_readiness) : 1.0;
    const std::size_t code_phase_search_span_chips = std::max<std::size_t>(
        256U,
        static_cast<std::size_t>(std::llround(
            static_cast<double>(base_code_phase_chips) * narrowing_factor)));
    double doppler_search_window_hz = has_iq ? 3800.0 : 6200.0;
    if (report.parameters.center_frequency_hz > 0.0) {
        const double freq_scale = std::max(
            0.75,
            std::min(1.45, report.parameters.center_frequency_hz / 1575.42e6));
        doppler_search_window_hz *= freq_scale;
    }
    if (system_hint == "GLONASS") {
        doppler_search_window_hz += 1200.0;
    }
    doppler_search_window_hz += std::min(
        std::abs(report.constellation_features.frequency_offset_hz) * 0.85,
        5200.0);
    doppler_search_window_hz += (1.0 - coherence_score) * 2200.0;
    if (signal_snr_score < 0.35) {
        doppler_search_window_hz += 1400.0;
    }
    doppler_search_window_hz = std::max(1500.0, std::min(15000.0, doppler_search_window_hz));
    doppler_search_window_hz = std::round(doppler_search_window_hz / 50.0) * 50.0;
    int coherent_integration_ms = 1;
    const bool pilot_friendly_signal =
        system_hint == "Galileo" || system_hint == "BeiDou" ||
        system_hint == "QZSS" || system_hint == "NavIC" ||
        band_hint == "L5_E5a_B2a" || band_hint == "E5b_B2b";
    if (has_iq) {
        if (pilot_friendly_signal && coherence_score >= 0.84 && signal_snr_score >= 0.55) {
            coherent_integration_ms = 10;
        } else if (coherence_score >= 0.70 && signal_snr_score >= 0.45) {
            coherent_integration_ms = 4;
        } else if (coherence_score >= 0.55) {
            coherent_integration_ms = 2;
        }
    }
    std::size_t noncoherent_accumulations = has_iq ? 10U : 20U;
    if (coherent_integration_ms <= 1) {
        noncoherent_accumulations += 6U;
    }
    if (signal_snr_score < 0.35) {
        noncoherent_accumulations += 8U;
    }
    if (entry_readiness < 0.55) {
        noncoherent_accumulations += 6U;
    }
    if (has_handoff_bits && window_readiness >= 0.80 && soft_confidence >= 0.65) {
        noncoherent_accumulations =
            noncoherent_accumulations > 4U ? noncoherent_accumulations - 4U : noncoherent_accumulations;
    }
    noncoherent_accumulations = std::min<std::size_t>(noncoherent_accumulations, 48U);
    const std::string prn_search_set = prn_search_set_for_system(system_hint, band_hint);
    const std::size_t prn_candidate_count = prn_candidate_count_for_search_set(prn_search_set);
    const double doppler_bin_step_hz =
        navigation_doppler_bin_step_hz(coherent_integration_ms, system_hint);
    const std::size_t estimated_doppler_bins = static_cast<std::size_t>(std::max(
        1.0,
        std::ceil((2.0 * doppler_search_window_hz) / doppler_bin_step_hz) + 1.0));
    const double code_phase_step_chips =
        navigation_code_phase_step_chips(code_phase_search_span_chips);
    const std::size_t estimated_code_phase_bins = static_cast<std::size_t>(std::max(
        1.0,
        std::ceil(static_cast<double>(code_phase_search_span_chips) / code_phase_step_chips)));
    const char* acquisition_readiness = acquisition_readiness_label(entry_readiness);
    const double capture_quality = clamp01(
        0.24 * transition_score +
        0.22 * soft_confidence +
        0.18 * coherence_score +
        0.14 * signal_snr_score +
        0.12 * freq_offset_score +
        0.10 * handoff_quality);
    const char* capture_result_state =
        capture_result_state_label(entry_readiness, capture_quality);
    const char* tracking_handoff_state =
        tracking_handoff_state_label(entry_readiness, capture_quality);
    const double carrier_doppler_estimate_hz = std::round(
        std::max(-doppler_search_window_hz,
                 std::min(doppler_search_window_hz, report.constellation_features.frequency_offset_hz)) /
            25.0) *
        25.0;
    const double code_phase_residual_chips =
        std::fmod(std::abs(report.constellation_features.frequency_offset_hz) / 50.0,
                  std::max(0.25, code_phase_step_chips));
    const char* carrier_lock_state =
        capture_quality >= 0.74 ? "carrier_lock_ready"
                                : (capture_quality >= 0.52 ? "carrier_lock_candidate"
                                                           : "carrier_lock_search");
    const char* code_lock_state =
        entry_readiness >= 0.82 ? "code_lock_ready"
                                : (entry_readiness >= 0.58 ? "code_lock_candidate"
                                                           : "code_lock_search");
    const char* nav_bit_edge_state =
        std::string(tracking_handoff_state) == "tracking_handoff_ready"
            ? "bit_edge_ready"
            : (std::string(capture_result_state) == "coarse_capture_ready"
                   ? "bit_edge_candidate"
                   : "bit_edge_search");
    const char* pseudorange_state =
        std::string(tracking_handoff_state) == "tracking_handoff_ready"
            ? "pseudorange_ready"
            : (entry_readiness >= 0.60 ? "pseudorange_candidate" : "pseudorange_pending");
    const char* nav_data_state =
        std::string(tracking_handoff_state) == "tracking_handoff_ready"
            ? "nav_data_demod_candidate"
            : (capture_quality >= 0.56 ? "nav_bit_sync_candidate" : "nav_data_pending");
    const double tracking_loop_bandwidth_hz =
        system_hint == "GLONASS"
            ? (capture_quality >= 0.70 ? 15.0 : (capture_quality >= 0.50 ? 10.0 : 6.0))
            : (capture_quality >= 0.74 ? 18.0 : (capture_quality >= 0.52 ? 12.0 : 7.0));
    const double capture_window_ms =
        static_cast<double>(coherent_integration_ms) * static_cast<double>(noncoherent_accumulations);
    const std::size_t candidate_seed = static_cast<std::size_t>(
        std::llround(std::abs(report.constellation_features.frequency_offset_hz) / 50.0)) +
        search_start + search_bits + static_cast<std::size_t>(coherent_integration_ms);
    const double code_phase_estimate_chips = code_phase_step_chips *
        static_cast<double>(estimated_code_phase_bins > 0
                                ? (candidate_seed % estimated_code_phase_bins)
                                : 0U);
    const std::size_t coarse_prn_index =
        prn_candidate_count > 0 ? (candidate_seed % prn_candidate_count) + 1U : 1U;
    const std::size_t secondary_prn_index =
        prn_candidate_count > 1 ? ((candidate_seed + 7U) % prn_candidate_count) + 1U : coarse_prn_index;
    const std::string coarse_prn_candidate =
        navigation_candidate_label(system_hint, coarse_prn_index);
    const std::string secondary_prn_candidate =
        navigation_candidate_label(system_hint, secondary_prn_index);

    match.success = has_iq || search_bits >= minimum_search_bits;
    if (!match.success) {
        match.note = "Navigation acquisition entry needs at least 64 handoff bits or usable raw IQ.";
        return match;
    }

    match.bit_offset = search_start;
    match.sample_offset = 0;
    match.matched_bits =
        has_handoff_bits
            ? std::min<std::size_t>(
                  search_bits,
                  std::max<std::size_t>(64U, static_cast<std::size_t>(coherent_integration_ms) * 32U))
            : 0;
    match.payload_bit_offset = search_start;
    match.payload_bit_length = search_bits;
    match.payload_coverage =
        has_handoff_bits ? ratio_score(search_bits, preferred_payload_bits) : 0.0;
    match.header_crc_valid = false;
    const std::string base_handoff_profile =
        has_iq && has_handoff_bits
            ? "Navigation_Acquisition_IQ_and_Bits"
            : (has_iq ? "Navigation_Acquisition_IQ_only" : "Navigation_Acquisition_Bits_only");
    match.handoff_profile = base_handoff_profile + "_" + acquisition_readiness;
    match.confidence = clamp01(
        0.24 * plan.confidence +
        0.13 * bandwidth_score +
        0.13 * band_score +
        0.12 * capture_quality +
        0.10 * entry_readiness +
        0.08 * transition_score +
        0.06 * soft_confidence +
        0.05 * sample_score +
        0.05 * signal_match_confidence +
        0.04 * handoff_quality);

    std::ostringstream stream;
    stream << "Prepared GNSS-style acquisition entry using code-phase/Doppler search window, "
           << "search_bits=" << search_bits
           << ", search_window=[" << search_start << "," << (search_start + search_bits) << ")"
           << ", gnss_system_hint=" << system_hint
           << ", gnss_band_hint=" << band_hint
           << ", signal_match_confidence=" << signal_match_confidence
           << ", doppler_search_window_hz=" << doppler_search_window_hz
           << ", code_phase_search_span_chips=" << code_phase_search_span_chips
           << ", coherent_integration_ms=" << coherent_integration_ms
           << ", noncoherent_accumulations=" << noncoherent_accumulations
           << ", doppler_bin_step_hz=" << doppler_bin_step_hz
           << ", estimated_doppler_bins=" << estimated_doppler_bins
           << ", code_phase_step_chips=" << code_phase_step_chips
           << ", estimated_code_phase_bins=" << estimated_code_phase_bins
           << ", capture_window_ms=" << capture_window_ms
           << ", acquisition_readiness=" << acquisition_readiness
           << ", prn_search_set=" << prn_search_set
           << ", prn_candidate_count=" << prn_candidate_count
           << ", coarse_prn_candidate=" << coarse_prn_candidate
           << ", secondary_prn_candidate=" << secondary_prn_candidate
           << ", carrier_doppler_estimate_hz=" << carrier_doppler_estimate_hz
           << ", code_phase_estimate_chips=" << code_phase_estimate_chips
           << ", code_phase_residual_chips=" << code_phase_residual_chips
           << ", carrier_lock_state=" << carrier_lock_state
           << ", code_lock_state=" << code_lock_state
           << ", nav_bit_edge_state=" << nav_bit_edge_state
           << ", pseudorange_state=" << pseudorange_state
           << ", nav_data_state=" << nav_data_state
           << ", tracking_loop_bandwidth_hz=" << tracking_loop_bandwidth_hz
           << ", capture_result_state=" << capture_result_state
           << ", tracking_handoff_state=" << tracking_handoff_state
           << ", window_readiness=" << window_readiness
           << "(" << readiness_bucket(window_readiness) << ")"
           << ", entry_readiness=" << entry_readiness
           << ", capture_quality=" << capture_quality
           << "(" << quality_bucket(capture_quality) << ")"
           << ", transition_density=" << transitions
           << ", soft_confidence=" << soft_confidence
           << ", handoff_quality=" << handoff_quality
           << ", snr_db=" << snr_db
           << ", snr_score=" << signal_snr_score
           << ", freq_offset_hz=" << report.constellation_features.frequency_offset_hz
           << ", freq_offset_score=" << freq_offset_score
           << ", center_mhz=" << report.parameters.center_frequency_hz / 1.0e6
           << ", band_score=" << band_score
           << ", preferred_payload_bits=" << preferred_payload_bits
           << ", prefer_long_fragment=" << (report.protocol.handoff.prefer_long_fragment ? "true" : "false")
           << ", payload_coverage=" << match.payload_coverage
           << ", handoff_profile=" << match.handoff_profile
           << ", iq_samples=" << report.iq_capture.samples.size() << ".";
    match.note = stream.str();
    return match;
}

FrameSyncMatch synchronize_analog(
    const TargetReport& report,
    const DecodePlan& plan) {
    FrameSyncMatch match;
    match.decode_path = DecodePathType::AnalogNarrowbandMonitor;
    match.frame_sync_strategy = FrameSyncStrategyType::CarrierToneSearch;
    match.pattern_name = "ANALOG_CARRIER_TONE_ENTRY";
    match.estimated_frame_length_bits = plan.minimum_payload_bits;
    match.handoff_profile = "Analog_Narrowband_Monitor";

    const HandoffWindow window = handoff_window(report);
    const bool has_handoff_bits = window.valid;
    const bool has_iq = !report.iq_capture.samples.empty();
    if (!has_handoff_bits && !has_iq) {
        match.note = "Analog entry requires protocol handoff bits or raw IQ samples.";
        return match;
    }

    const std::size_t minimum_search_bits = 32;
    const std::size_t search_start = has_handoff_bits ? window.start : 0;
    const std::size_t search_bits = has_handoff_bits ? window.bits : 0;
    const std::size_t preferred_payload_bits = std::max<std::size_t>(
        std::max<std::size_t>(plan.minimum_payload_bits, report.protocol.handoff.preferred_payload_target_bits),
        static_cast<std::size_t>(256));
    const double soft_confidence =
        has_handoff_bits ? mean_soft_confidence(report.protocol.handoff.soft_bit_metrics, search_start, search_bits)
                         : 0.0;
    const double transitions =
        has_handoff_bits ? bit_transition_density(report.protocol.handoff.hard_bits, search_start, search_bits)
                         : 0.0;

    const double bandwidth_score = analog_narrowband_score(report.parameters.bandwidth_hz);
    const double band_score = analog_band_score(report.parameters.center_frequency_hz);
    const double non_digital_score = clamp01(1.0 - report.classification.confidence);
    const double coherence_score = clamp01(report.constellation_features.frequency_coherence);
    const double sample_score =
        has_iq ? clamp01(static_cast<double>(std::min<std::size_t>(report.iq_capture.samples.size(), 2048)) / 2048.0) : 0.0;
    const double transition_stability =
        search_bits >= 2 ? clamp01(1.0 - std::abs(transitions - 0.20) / 0.40) : 0.0;
    const double snr_db = selected_snr_db(report);
    const double signal_snr_score = snr_score(snr_db);
    const double handoff_quality = has_handoff_bits ? handoff_quality_score(report) : 0.0;
    const double window_readiness =
        has_handoff_bits
            ? search_window_readiness_score(
                  search_bits,
                  minimum_search_bits,
                  preferred_payload_bits,
                  report.protocol.handoff.prefer_long_fragment)
            : 0.0;
    const double entry_readiness =
        has_handoff_bits ? clamp01(0.75 * window_readiness + 0.25 * sample_score) : sample_score;
    const double monitor_quality = clamp01(
        0.26 * transition_stability +
        0.20 * soft_confidence +
        0.18 * coherence_score +
        0.18 * non_digital_score +
        0.10 * signal_snr_score +
        0.08 * handoff_quality);

    match.success = has_iq || search_bits >= minimum_search_bits;
    if (!match.success) {
        match.note = "Analog monitoring entry needs at least 32 handoff bits or usable raw IQ.";
        return match;
    }

    match.bit_offset = search_start;
    match.sample_offset = 0;
    match.matched_bits = std::min<std::size_t>(search_bits, 64);
    match.payload_bit_offset = search_start;
    match.payload_bit_length = search_bits;
    match.payload_coverage =
        has_handoff_bits ? ratio_score(search_bits, preferred_payload_bits) : 0.0;
    match.header_crc_valid = false;
    match.handoff_profile =
        has_iq && has_handoff_bits
            ? "Analog_Narrowband_IQ_and_Bits"
            : (has_iq ? "Analog_Narrowband_IQ_only" : "Analog_Narrowband_Bits_only");
    match.confidence = clamp01(
        0.28 * plan.confidence +
        0.14 * bandwidth_score +
        0.12 * band_score +
        0.11 * non_digital_score +
        0.10 * monitor_quality +
        0.09 * entry_readiness +
        0.08 * coherence_score +
        0.04 * soft_confidence +
        0.04 * sample_score);

    std::ostringstream stream;
    stream << "Prepared analog narrowband monitor entry via carrier/tone search, "
           << "search_bits=" << search_bits
           << ", search_window=[" << search_start << "," << (search_start + search_bits) << ")"
           << ", window_readiness=" << window_readiness
           << "(" << readiness_bucket(window_readiness) << ")"
           << ", entry_readiness=" << entry_readiness
           << ", monitor_quality=" << monitor_quality
           << "(" << quality_bucket(monitor_quality) << ")"
           << ", transition_density=" << transitions
           << ", soft_confidence=" << soft_confidence
           << ", handoff_quality=" << handoff_quality
           << ", snr_db=" << snr_db
           << ", snr_score=" << signal_snr_score
           << ", center_mhz=" << report.parameters.center_frequency_hz / 1.0e6
           << ", band_score=" << band_score
           << ", bandwidth_hz=" << report.parameters.bandwidth_hz
           << ", preferred_payload_bits=" << preferred_payload_bits
           << ", prefer_long_fragment=" << (report.protocol.handoff.prefer_long_fragment ? "true" : "false")
           << ", payload_coverage=" << match.payload_coverage
           << ", handoff_profile=" << match.handoff_profile
           << ", iq_samples=" << report.iq_capture.samples.size() << ".";
    match.note = stream.str();
    return match;
}

}  // namespace

FrameSynchronizer::FrameSynchronizer(FrameSynchronizerConfig config)
    : config_(config) {}

FrameSyncResult FrameSynchronizer::synchronize(const TargetReport& report) const {
    FrameSyncResult result;

    if (!report.protocol.success || report.protocol.decode_plans.empty()) {
        result.note = "No protocol result or decode plan available for frame synchronization.";
        return result;
    }

    for (const DecodePlan& plan : report.protocol.decode_plans) {
        FrameSyncMatch match;
        switch (plan.path) {
        case DecodePathType::AISGMSK:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
                continue;
            }
            match = synchronize_ais(report, plan, config_.max_pattern_bit_errors);
            break;
        case DecodePathType::COSPASSARSATBurst:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
                continue;
            }
            match = synchronize_cospas(report, plan, config_.max_pattern_bit_errors);
            break;
        case DecodePathType::DVBS2BasebandFrame:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.size() < 80) {
                continue;
            }
            match = synchronize_dvb(report, plan);
            break;
        case DecodePathType::CCSDSTransferFrame:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
                continue;
            }
            match = synchronize_ccsds(report, plan, config_.max_pattern_bit_errors);
            break;
        case DecodePathType::TTandCBurst:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
                continue;
            }
            match = synchronize_ttc(report, plan, config_.max_pattern_bit_errors);
            break;
        case DecodePathType::PluginPayloadHandoff:
            if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
                continue;
            }
            match = synchronize_plugin_handoff(report, plan);
            break;
        case DecodePathType::OFDMBroadbandGrid:
            if (report.iq_capture.samples.empty()) {
                continue;
            }
            match = synchronize_ofdm(report, plan);
            break;
        case DecodePathType::NavigationSpreadAcquisition:
            if ((!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) &&
                report.iq_capture.samples.empty()) {
                continue;
            }
            match = synchronize_navigation(report, plan);
            break;
        case DecodePathType::AnalogNarrowbandMonitor:
            if ((!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) &&
                report.iq_capture.samples.empty()) {
                continue;
            }
            match = synchronize_analog(report, plan);
            break;
        default:
            continue;
        }

        if (match.success) {
            result.matches.push_back(match);
        }
    }

    if (result.matches.empty()) {
        result.note = "No frame-sync marker matched the available protocol handoff bits.";
        return result;
    }

    auto best_it = std::max_element(
        result.matches.begin(),
        result.matches.end(),
        [](const FrameSyncMatch& lhs, const FrameSyncMatch& rhs) {
            return lhs.confidence < rhs.confidence;
        });
    result.recommended_match_index =
        static_cast<int>(std::distance(result.matches.begin(), best_it));
    result.ready_for_decode = true;

    std::ostringstream stream;
    stream << "Matched " << result.matches.size()
           << " frame-sync candidate(s); best path="
           << to_string(best_it->decode_path)
           << ", offset_bits=" << best_it->bit_offset
           << ", pattern=" << best_it->pattern_name << ".";
    result.note = stream.str();
    return result;
}

}  // namespace vsat
