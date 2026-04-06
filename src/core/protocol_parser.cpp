#include "vsat/core/protocol_parser.h"
#include "vsat/core/signal_catalog.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace vsat {
namespace {

double clamp01(double value) {
    if (value < 0.0) {
        return 0.0;
    }
    if (value > 1.0) {
        return 1.0;
    }
    return value;
}

std::string format_double(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

ProtocolField make_field(const std::string& name, const std::string& value, double confidence) {
    ProtocolField field;
    field.name = name;
    field.value = value;
    field.confidence = clamp01(confidence);
    return field;
}

void attach_decoder_plugin_fields(
    ProtocolParseResult& result,
    const std::string& plugin_family,
    const std::string& plugin_key,
    const std::string& plugin_stage,
    const std::string& plugin_contract,
    const std::string& plugin_priority,
    double confidence) {
    result.parsed_fields.push_back(
        make_field("decoder_plugin_family", plugin_family, confidence));
    result.parsed_fields.push_back(
        make_field("decoder_plugin_key", plugin_key, confidence));
    result.parsed_fields.push_back(
        make_field("decoder_plugin_stage", plugin_stage, std::max(0.40, confidence - 0.04)));
    result.parsed_fields.push_back(
        make_field("decoder_plugin_contract", plugin_contract, std::max(0.38, confidence - 0.06)));
    result.parsed_fields.push_back(
        make_field("decoder_plugin_priority", plugin_priority, std::max(0.36, confidence - 0.08)));
}

bool contains_text(const std::string& text, const std::string& token) {
    return text.find(token) != std::string::npos;
}

template <typename T>
std::vector<T> slice_vector(const std::vector<T>& values, std::size_t start, std::size_t end) {
    if (start >= values.size() || end <= start) {
        return {};
    }
    const std::size_t bounded_end = std::min(end, values.size());
    return std::vector<T>(values.begin() + static_cast<std::ptrdiff_t>(start),
                          values.begin() + static_cast<std::ptrdiff_t>(bounded_end));
}

double match_confidence_by_token(
    const std::vector<SignalCatalogMatch>& matches,
    const std::string& token) {
    double best = 0.0;
    for (const SignalCatalogMatch& match : matches) {
        if (contains_text(match.system_name, token)) {
            best = std::max(best, match.confidence);
        }
    }
    return best;
}

std::string navigation_band_family_from_frequency(double center_frequency_hz) {
    if (center_frequency_hz >= 1570.0e6 && center_frequency_hz <= 1580.0e6) {
        return "L1_E1_B1_overlap";
    }
    if (center_frequency_hz >= 1559.0e6 && center_frequency_hz <= 1570.0e6) {
        return "B1";
    }
    if (center_frequency_hz >= 1598.0e6 && center_frequency_hz <= 1606.5e6) {
        return "GLONASS_L1";
    }
    if (center_frequency_hz >= 1220.0e6 && center_frequency_hz <= 1235.0e6) {
        return "L2";
    }
    if (center_frequency_hz >= 1166.0e6 && center_frequency_hz <= 1187.0e6) {
        return "L5_E5";
    }
    if (center_frequency_hz >= 1197.0e6 && center_frequency_hz <= 1217.0e6) {
        return "B2";
    }
    if (center_frequency_hz >= 1258.0e6 && center_frequency_hz <= 1279.0e6) {
        return "B3";
    }
    return "Lband_multi_constellation";
}

std::string navigation_constellation_hint_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "Glonass_candidate";
    }
    if (band_family == "B1" || band_family == "B2" || band_family == "B3") {
        return "BeiDou_candidate";
    }
    if (band_family == "L2") {
        return "GPS_candidate";
    }
    if (band_family == "L5_E5") {
        return "GPS_Galileo_candidate";
    }
    if (band_family == "L1_E1_B1_overlap") {
        return "GPS_Galileo_BeiDou_B1_overlap_candidate";
    }
    return "GPS_Galileo_BeiDou_Glonass_candidate";
}

std::string navigation_code_family_hint_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "FDMA_or_CDMA_channelized_navigation_codes";
    }
    if (band_family == "L1_E1_B1_overlap") {
        return "BPSK_CBOC_BOC_overlap";
    }
    if (band_family == "L5_E5") {
        return "BPSK_or_AltBOC_wideband_components";
    }
    if (band_family == "B1" || band_family == "B2" || band_family == "B3") {
        return "BPSK_BOC_family";
    }
    if (band_family == "L2") {
        return "BPSK_navigation_code_family";
    }
    return "GNSS_spread_spectrum_code_family";
}

std::string navigation_doppler_search_hint_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "fdma_channel_then_doppler_grid";
    }
    if (band_family == "L5_E5" || band_family == "B2" || band_family == "B3") {
        return "wideband_code_phase_and_doppler_grid";
    }
    return "cdma_code_phase_and_doppler_grid";
}

double navigation_doppler_search_window_hz_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return 14000.0;
    }
    if (band_family == "L5_E5" || band_family == "B2" || band_family == "B3") {
        return 12000.0;
    }
    if (band_family == "L2") {
        return 11000.0;
    }
    return 10000.0;
}

double navigation_code_period_hint_ms_from_band(const std::string& band_family) {
    if (band_family == "L5_E5") {
        return 4.0;
    }
    if (band_family == "B2" || band_family == "B3") {
        return 2.0;
    }
    if (band_family == "GLONASS_L1") {
        return 1.0;
    }
    return 1.0;
}

std::string navigation_prn_family_hint_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "GLONASS_slot_channel_or_CDMA_PRN_family";
    }
    if (band_family == "L5_E5") {
        return "GPS_L5_Galileo_E5_PRN_family";
    }
    if (band_family == "B1" || band_family == "B2" || band_family == "B3") {
        return "BeiDou_B1B2B3_PRN_family";
    }
    if (band_family == "L2") {
        return "GPS_L2C_PRN_family";
    }
    if (band_family == "L1_E1_B1_overlap") {
        return "GPS_CA_Galileo_E1_BeiDou_B1_PRN_family";
    }
    return "multi_constellation_PRN_family";
}

std::string navigation_message_family_hint_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "GLONASS_navigation_string_family";
    }
    if (band_family == "L5_E5") {
        return "CNAV_FNAV_INAV_family";
    }
    if (band_family == "B1" || band_family == "B2" || band_family == "B3") {
        return "BDS_D1_D2_BCNAV_family";
    }
    if (band_family == "L2") {
        return "GPS_L2C_CNAV_family";
    }
    if (band_family == "L1_E1_B1_overlap") {
        return "GPS_LNAV_Galileo_INAV_BDS_B1I_family";
    }
    return "GNSS_navigation_message_family";
}

std::string navigation_constellation_group_from_hint(const std::string& constellation_hint) {
    if (contains_text(constellation_hint, "Glonass")) {
        return "Glonass";
    }
    if (contains_text(constellation_hint, "BeiDou")) {
        return "BeiDou";
    }
    if (contains_text(constellation_hint, "Galileo") && contains_text(constellation_hint, "GPS")) {
        return "GPS_Galileo";
    }
    if (contains_text(constellation_hint, "Galileo")) {
        return "Galileo";
    }
    if (contains_text(constellation_hint, "GPS")) {
        return "GPS";
    }
    return "Mixed_GNSS";
}

std::string navigation_search_profile_from_observation(
    const TargetReport& report,
    const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return report.parameters.bandwidth_hz >= 12.0e6
                   ? "glonass_fdma_channel_then_code_phase_search"
                   : "glonass_fdma_coarse_channel_search";
    }
    if (band_family == "L5_E5") {
        return report.parameters.bandwidth_hz >= 30.0e6
                   ? "wideband_pilot_first_dual_component_search"
                   : "l5_e5_component_code_search";
    }
    if (band_family == "B2" || band_family == "B3") {
        return report.parameters.bandwidth_hz >= 24.0e6
                   ? "beidou_wideband_dual_component_search"
                   : "beidou_midband_code_phase_search";
    }
    if (report.parameters.bandwidth_hz >= 30.0e6) {
        return "multi_constellation_wideband_search";
    }
    if (report.parameters.symbol_rate_bps > 0.0 &&
        report.parameters.symbol_rate_bps <= 2.0e6) {
        return "assisted_low_rate_navigation_search";
    }
    return "baseline_prn_code_doppler_search";
}

std::string navigation_capture_mode_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return "fdma_channelized_capture";
    }
    if (band_family == "L5_E5") {
        return "pilot_assisted_wideband_capture";
    }
    if (band_family == "B2" || band_family == "B3") {
        return "beidou_dual_component_capture";
    }
    if (band_family == "L2") {
        return "assisted_legacy_code_capture";
    }
    if (band_family == "L1_E1_B1_overlap" || band_family == "B1") {
        return "multi_constellation_l1_overlap_capture";
    }
    return "multi_constellation_capture";
}

std::string navigation_prn_search_set_from_context(
    const std::string& constellation_hint,
    const std::string& band_family) {
    if (contains_text(constellation_hint, "Glonass")) {
        return "glonass_slot_1_24_fdma";
    }
    if (contains_text(constellation_hint, "BeiDou") || band_family == "B1" ||
        band_family == "B2" || band_family == "B3") {
        if (band_family == "B1") {
            return "beidou_prn_1_63_b1";
        }
        if (band_family == "B2") {
            return "beidou_prn_1_63_b2";
        }
        if (band_family == "B3") {
            return "beidou_prn_1_63_b3";
        }
        return "beidou_prn_1_63";
    }
    if (contains_text(constellation_hint, "GPS") && contains_text(constellation_hint, "Galileo")) {
        if (band_family == "L5_E5") {
            return "gps_l5_1_32_plus_galileo_e5_1_36";
        }
        return "gps_l1_1_32_plus_galileo_e1_1_36";
    }
    if (contains_text(constellation_hint, "GPS")) {
        if (band_family == "L2") {
            return "gps_prn_1_32_l2c";
        }
        if (band_family == "L5_E5") {
            return "gps_prn_1_32_l5";
        }
        return "gps_prn_1_32_l1ca";
    }
    if (contains_text(constellation_hint, "Galileo")) {
        return band_family == "L5_E5" ? "galileo_prn_1_36_e5" : "galileo_prn_1_36_e1";
    }
    if (band_family == "L1_E1_B1_overlap") {
        return "multi_gnss_prn_1_64_l1e1b1";
    }
    if (band_family == "L5_E5") {
        return "multi_gnss_prn_1_64_l5e5";
    }
    return "mixed_gnss_prn_1_64";
}

std::size_t navigation_prn_candidate_count_from_context(
    const std::string& constellation_hint,
    const std::string& band_family) {
    if (contains_text(constellation_hint, "Glonass")) {
        return 24U;
    }
    if (contains_text(constellation_hint, "BeiDou") || band_family == "B1" ||
        band_family == "B2" || band_family == "B3") {
        return 63U;
    }
    if (contains_text(constellation_hint, "GPS") && contains_text(constellation_hint, "Galileo")) {
        return 68U;
    }
    if (contains_text(constellation_hint, "Galileo")) {
        return 36U;
    }
    if (contains_text(constellation_hint, "GPS")) {
        return 32U;
    }
    return 64U;
}

double navigation_doppler_bin_step_hz_from_band(const std::string& band_family) {
    if (band_family == "L5_E5" || band_family == "B2" || band_family == "B3") {
        return 125.0;
    }
    if (band_family == "GLONASS_L1") {
        return 250.0;
    }
    return 200.0;
}

double navigation_code_phase_step_chips_from_band(const std::string& band_family) {
    if (band_family == "GLONASS_L1") {
        return 0.5;
    }
    if (band_family == "L5_E5" || band_family == "B2" || band_family == "B3") {
        return 2.0;
    }
    return 1.0;
}

std::size_t navigation_estimated_doppler_bins(double search_window_hz, double bin_step_hz) {
    const double bounded_step = std::max(25.0, bin_step_hz);
    return static_cast<std::size_t>(std::max(
        1.0,
        std::ceil((2.0 * std::max(0.0, search_window_hz)) / bounded_step) + 1.0));
}

std::size_t navigation_estimated_code_phase_bins(
    const std::string& band_family,
    double bandwidth_hz,
    double code_phase_step_chips) {
    double base_span = 1023.0;
    if (band_family == "GLONASS_L1") {
        base_span = 511.0;
    } else if (band_family == "L5_E5") {
        base_span = bandwidth_hz >= 30.0e6 ? 10230.0 : 4092.0;
    } else if (band_family == "B2" || band_family == "B3") {
        base_span = 10230.0;
    } else if (band_family == "B1") {
        base_span = 2046.0;
    } else if (band_family == "L1_E1_B1_overlap") {
        base_span = bandwidth_hz >= 20.0e6 ? 4092.0 : 2046.0;
    }
    return static_cast<std::size_t>(std::max(1.0, std::ceil(base_span / std::max(0.5, code_phase_step_chips))));
}

double navigation_capture_window_ms(
    const std::string& acquisition_priority,
    double code_period_hint_ms,
    const std::string& band_family) {
    double periods = 2.0;
    if (acquisition_priority == "high") {
        periods = 8.0;
    } else if (acquisition_priority == "medium") {
        periods = 4.0;
    }
    if (band_family == "GLONASS_L1") {
        periods += 1.0;
    }
    return std::max(1.0, code_period_hint_ms * periods);
}

std::string navigation_capture_target_state(
    const std::string& acquisition_priority,
    std::size_t handoff_bits) {
    if (acquisition_priority == "high" && handoff_bits >= 256U) {
        return "coarse_capture_ready";
    }
    if (acquisition_priority != "low" || handoff_bits >= 96U) {
        return "coarse_capture_candidate";
    }
    return "search_grid_expand";
}

std::string navigation_catalog_band_family(const std::string& system_name) {
    if (contains_text(system_name, "Glonass_L1")) {
        return "GLONASS_L1";
    }
    if (contains_text(system_name, "L5") || contains_text(system_name, "E5")) {
        return "L5_E5";
    }
    if (contains_text(system_name, "B3")) {
        return "B3";
    }
    if (contains_text(system_name, "B2")) {
        return "B2";
    }
    if (contains_text(system_name, "L2")) {
        return "L2";
    }
    if (contains_text(system_name, "B1")) {
        return "B1";
    }
    if (contains_text(system_name, "L1") || contains_text(system_name, "E1")) {
        return "L1_E1_B1_overlap";
    }
    return "Lband_multi_constellation";
}

std::string ofdm_band_family_from_system(const std::string& system_name, const std::string& band_name) {
    if (contains_text(system_name, "Ku") || contains_text(band_name, "Ku")) {
        return "Ku";
    }
    if (contains_text(system_name, "Ka") || contains_text(band_name, "Ka")) {
        return "Ka";
    }
    return "Ku_or_Ka";
}

std::string ofdm_provider_hint_from_traits(const TargetReport& report, const std::string& band_family) {
    if (band_family == "Ku") {
        if (report.parameters.bandwidth_hz >= 220.0e6 &&
            report.modulation_features.plateau_ratio >= 0.78) {
            return "OneWeb_or_Starlink_candidate";
        }
        return "Ku_LEO_broadband_candidate";
    }
    if (band_family == "Ka") {
        if (report.parameters.bandwidth_hz <= 250.0e6 &&
            report.modulation_features.plateau_ratio < 0.84) {
            return "Inmarsat_GX_or_Ka_HTS_candidate";
        }
        if (report.parameters.bandwidth_hz >= 280.0e6 &&
            report.modulation_features.ripple_std_db >= 0.25) {
            return "Starlink_Kuiper_Telesat_candidate";
        }
        return "Ka_LEO_or_HTS_candidate";
    }
    return "LEO_HTS_OFDM_candidate";
}

std::string ofdm_beam_profile_hint_from_traits(const TargetReport& report, const std::string& band_family) {
    const bool ultra_wide = report.parameters.bandwidth_hz >= 350.0e6;
    const bool dense_grid =
        report.modulation_features.plateau_ratio >= 0.82 &&
        report.modulation_features.ripple_std_db >= 0.28;

    if (band_family == "Ku") {
        if (ultra_wide && dense_grid) {
            return "ku_high_capacity_multispot_beam_cluster";
        }
        if (report.parameters.bandwidth_hz >= 150.0e6) {
            return "ku_spot_beam_cluster";
        }
        return "ku_regional_or_partial_capture_beam";
    }

    if (band_family == "Ka") {
        if (ultra_wide && dense_grid) {
            return "ka_feeder_multispot_beam_cluster";
        }
        if (report.parameters.bandwidth_hz >= 180.0e6) {
            return "ka_gateway_or_feeder_beam_cluster";
        }
        return "ka_regional_or_hts_beam";
    }

    return dense_grid ? "multibeam_dense_ofdm_cluster" : "broadband_ofdm_beam_cluster";
}

std::string ofdm_network_cluster_hint_from_provider(
    const std::string& provider_hint,
    const std::string& band_family) {
    if (contains_text(provider_hint, "OneWeb")) {
        return "OneWeb_Ku_LEO_cluster";
    }
    if (contains_text(provider_hint, "Starlink")) {
        return band_family == "Ka" ? "Starlink_Ka_gateway_cluster" : "Starlink_Ku_access_cluster";
    }
    if (contains_text(provider_hint, "Kuiper")) {
        return "Kuiper_Ka_LEO_cluster";
    }
    if (contains_text(provider_hint, "Telesat")) {
        return "Telesat_Lightspeed_Ka_cluster";
    }
    if (contains_text(provider_hint, "Inmarsat_GX")) {
        return "Inmarsat_GX_Ka_HTS_cluster";
    }
    if (band_family == "Ka") {
        return "Ka_LEO_or_HTS_OFDM_cluster";
    }
    if (band_family == "Ku") {
        return "Ku_LEO_OFDM_cluster";
    }
    return "LEO_HTS_OFDM_cluster";
}

void push_waveform_candidate(
    ProtocolParseResult& result,
    WaveformCandidateType type,
    double confidence,
    const std::string& rationale) {
    if (confidence <= 0.0) {
        return;
    }

    WaveformCandidate candidate;
    candidate.type = type;
    candidate.confidence = clamp01(confidence);
    candidate.rationale = rationale;
    result.waveform_candidates.push_back(candidate);
}

double waveform_confidence(
    const ProtocolParseResult& result,
    WaveformCandidateType type) {
    double best = 0.0;
    for (const WaveformCandidate& candidate : result.waveform_candidates) {
        if (candidate.type == type) {
            best = std::max(best, candidate.confidence);
        }
    }
    return best;
}

void push_decode_plan(
    ProtocolParseResult& result,
    DecodePathType path,
    FrameSyncStrategyType frame_sync_strategy,
    double confidence,
    double target_symbol_rate_bps,
    std::size_t minimum_payload_bits,
    bool requires_burst_detection,
    bool requires_noncoherent_discriminator,
    bool requires_ofdm_grid_estimation,
    const std::string& sync_hint,
    const std::string& rationale) {
    if (confidence <= 0.0) {
        return;
    }

    DecodePlan plan;
    plan.path = path;
    plan.frame_sync_strategy = frame_sync_strategy;
    plan.confidence = clamp01(confidence);
    plan.target_symbol_rate_bps = target_symbol_rate_bps;
    plan.minimum_payload_bits = minimum_payload_bits;
    plan.requires_burst_detection = requires_burst_detection;
    plan.requires_noncoherent_discriminator = requires_noncoherent_discriminator;
    plan.requires_ofdm_grid_estimation = requires_ofdm_grid_estimation;
    plan.sync_hint = sync_hint;
    plan.rationale = rationale;
    result.decode_plans.push_back(plan);
}

double base_confidence(const TargetReport& report, const ProtocolFrameHandoff& handoff) {
    double confidence = 0.18;
    confidence += 0.20 * clamp01(report.classification.confidence);
    confidence += 0.18 * clamp01(report.demodulation.quality_score);
    confidence += 0.16 * clamp01(handoff.candidate_score);
    confidence += 0.12 * clamp01(handoff.mean_symbol_confidence);
    confidence += 0.10 * clamp01(handoff.mean_bit_confidence);
    confidence += handoff.valid ? 0.12 : 0.0;
    confidence += report.demodulation.reliable ? 0.08 : 0.0;
    return clamp01(confidence);
}

void append_common_summary_fields(
    ProtocolParseResult& result,
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    result.summary_fields.push_back(
        make_field("modulation", to_string(report.classification.type), report.classification.confidence));
    result.summary_fields.push_back(
        make_field("symbol_rate_msps", format_double(report.parameters.symbol_rate_bps / 1.0e6, 2), 0.90));
    result.summary_fields.push_back(
        make_field("snr_db", format_double(report.parameters.snr_db, 2), 0.85));
    result.summary_fields.push_back(
        make_field("handoff_bits", std::to_string(handoff.bit_count), handoff.valid ? 0.90 : 0.10));
    result.summary_fields.push_back(
        make_field("candidate_score", format_double(handoff.candidate_score, 4), handoff.valid ? 0.85 : 0.10));
    result.summary_fields.push_back(
        make_field("quality_score", format_double(report.demodulation.quality_score, 4), 0.90));
    result.summary_fields.push_back(
        make_field("demod_reliable", report.demodulation.reliable ? "yes" : "no", 0.95));
}

bool is_dvb_modulation(ModulationType type) {
    return type == ModulationType::QPSK ||
           type == ModulationType::PSK8 ||
           type == ModulationType::APSK16 ||
           type == ModulationType::APSK32;
}

std::size_t candidate_span_bits(const FrameSyncCandidateView& candidate) {
    if (candidate.screened_bit_end <= candidate.screened_bit_start) {
        return 0;
    }
    return candidate.screened_bit_end - candidate.screened_bit_start;
}

int select_candidate_index(const TargetReport& report) {
    if (report.demodulation.frame_sync_candidates.empty()) {
        return -1;
    }

    if (!is_dvb_modulation(report.classification.type)) {
        int selected = report.demodulation.recommended_frame_sync_candidate_index;
        if (selected < 0) {
            selected = 0;
        }
        if (selected >= 0 &&
            static_cast<std::size_t>(selected) < report.demodulation.frame_sync_candidates.size()) {
            return selected;
        }
        return 0;
    }

    double best_score = -1.0;
    int best_index = 0;
    for (std::size_t index = 0; index < report.demodulation.frame_sync_candidates.size(); ++index) {
        const auto& candidate = report.demodulation.frame_sync_candidates[index];
        const double bits = static_cast<double>(candidate_span_bits(candidate));
        const double quality =
            0.50 * clamp01(candidate.mean_symbol_confidence) +
            0.50 * clamp01(candidate.mean_bit_confidence);
        const double score = bits * (0.70 + 0.30 * quality);
        if (score > best_score) {
            best_score = score;
            best_index = static_cast<int>(index);
        }
    }

    return best_index;
}

std::size_t dvb_preferred_payload_target_bits(std::size_t bit_count) {
    if (bit_count >= 5000) {
        return 4096;
    }
    if (bit_count >= 2500) {
        return 2048;
    }
    if (bit_count >= 1200) {
        return 1024;
    }
    if (bit_count >= 648) {
        return 648;
    }
    return bit_count;
}

void apply_handoff_profile(ProtocolFrameHandoff& handoff, bool dvb_mode) {
    handoff.preferred_sync_search_start_bit = 0;
    handoff.preferred_sync_search_end_bit = handoff.bit_count;

    if (!handoff.valid) {
        handoff.handoff_profile = "NoHandoff";
        handoff.preferred_payload_target_bits = 0;
        handoff.prefer_long_fragment = false;
        return;
    }

    if (!dvb_mode) {
        handoff.handoff_profile =
            handoff.bit_count >= 512 ? "ScreenedFragment" : "ShortScreenedFragment";
        handoff.preferred_payload_target_bits = 0;
        handoff.prefer_long_fragment = false;
        return;
    }

    handoff.preferred_payload_target_bits = dvb_preferred_payload_target_bits(handoff.bit_count);
    handoff.prefer_long_fragment = handoff.bit_count >= 2048;
    if (handoff.bit_count >= 4096) {
        handoff.handoff_profile = "DVB_BBFRAME_DEEP_FRAGMENT";
    } else if (handoff.bit_count >= 1024) {
        handoff.handoff_profile = "DVB_BBFRAME_FRAGMENT";
    } else if (handoff.bit_count >= 648) {
        handoff.handoff_profile = "DVB_HEADER_PLUS_SHORT_PAYLOAD";
    } else {
        handoff.handoff_profile = "DVB_HEADER_SEARCH_ONLY";
    }
}

bool is_ccsds_style(const TargetReport& report) {
    return (report.classification.type == ModulationType::BPSK ||
            report.classification.type == ModulationType::QPSK) &&
           report.parameters.symbol_rate_bps <= 12.0e6;
}

bool is_ttc_style(const TargetReport& report) {
    return report.classification.type == ModulationType::BPSK &&
           report.parameters.symbol_rate_bps <= 6.0e6;
}

bool is_broadband_vsat_modulation(ModulationType type) {
    return type == ModulationType::QAM16 || type == ModulationType::QAM64;
}

bool in_frequency_range(double frequency_hz, double start_hz, double end_hz) {
    return frequency_hz >= start_hz && frequency_hz <= end_hz;
}

bool is_navigation_band(double center_frequency_hz) {
    return in_frequency_range(center_frequency_hz, 1160.0e6, 1290.0e6) ||
           in_frequency_range(center_frequency_hz, 1559.0e6, 1610.0e6);
}

bool is_mobile_lband(double center_frequency_hz) {
    return in_frequency_range(center_frequency_hz, 1520.0e6, 1559.0e6) ||
           in_frequency_range(center_frequency_hz, 1610.0e6, 1635.0e6);
}

bool is_navigation_style(const TargetReport& report) {
    const bool wide_navigation_bandwidth =
        report.parameters.bandwidth_hz >= 15.0e6 &&
        report.parameters.bandwidth_hz <= 60.0e6;
    const bool coarse_modulation =
        report.classification.type == ModulationType::Unknown ||
        report.classification.type == ModulationType::BPSK;
    return is_navigation_band(report.parameters.center_frequency_hz) &&
           wide_navigation_bandwidth &&
           coarse_modulation;
}

bool is_analog_transponder_style(const TargetReport& report) {
    const bool narrowband =
        report.parameters.bandwidth_hz > 0.0 &&
        report.parameters.bandwidth_hz <= 80.0e3;
    const bool non_digital_hint =
        report.classification.type == ModulationType::Unknown ||
        report.classification.confidence <= 0.45;
    const bool qo100_narrowband =
        in_frequency_range(report.parameters.center_frequency_hz, 10489.50e6, 10489.90e6);
    return narrowband && non_digital_hint && qo100_narrowband;
}

bool is_ofdm_broadband_style(const TargetReport& report) {
    const bool very_wideband = report.parameters.bandwidth_hz >= 60.0e6;
    const bool ofdm_spectral_shape =
        report.modulation_features.plateau_ratio >= 0.70 &&
        report.modulation_features.ripple_std_db >= 0.20;
    const bool ku_broadband_region =
        in_frequency_range(report.parameters.center_frequency_hz, 10600.0e6, 12800.0e6);
    const bool ka_broadband_region =
        in_frequency_range(report.parameters.center_frequency_hz, 17700.0e6, 32300.0e6);
    return very_wideband && ofdm_spectral_shape && (ku_broadband_region || ka_broadband_region);
}

int protocol_specificity_rank(ProtocolFamily family) {
    switch (family) {
    case ProtocolFamily::GenericSatcom:
    case ProtocolFamily::Unknown:
        return 0;
    case ProtocolFamily::CCSDS:
    case ProtocolFamily::TTandC:
        return 1;
    case ProtocolFamily::DVBS:
    case ProtocolFamily::DVBS2:
    case ProtocolFamily::DVBS2X:
    case ProtocolFamily::BroadbandVSAT:
        return 2;
    case ProtocolFamily::OFDMBroadband:
    case ProtocolFamily::NavigationSpreadSpectrum:
    case ProtocolFamily::AnalogTransponder:
        return 1;
    default:
        return 0;
    }
}

ProtocolParseResult make_result(
    ProtocolFamily family,
    const std::string& protocol_name,
    const std::string& parser_name,
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff,
    double confidence_boost,
    const std::string& note) {
    ProtocolParseResult result;
    result.success = handoff.valid;
    result.family = family;
    result.protocol_name = protocol_name;
    result.parser_name = parser_name;
    result.confidence = clamp01(base_confidence(report, handoff) + confidence_boost);
    result.handoff = handoff;
    result.note = note;
    append_common_summary_fields(result, report, handoff);
    return result;
}

ProtocolParseResult parse_dvb_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    ProtocolFamily family = ProtocolFamily::DVBS2;
    std::string protocol_name = "DVB-S2_candidate";
    double boost = 0.08;

    if (report.classification.type == ModulationType::APSK32) {
        family = ProtocolFamily::DVBS2X;
        protocol_name = "DVB-S2X_candidate";
        boost = 0.12;
    } else if (report.classification.type == ModulationType::QPSK &&
               report.parameters.symbol_rate_bps < 10.0e6) {
        family = ProtocolFamily::DVBS;
        protocol_name = "DVB-S_candidate";
        boost = 0.05;
    }

    ProtocolParseResult result = make_result(
        family,
        protocol_name,
        "dvb_family_parser",
        report,
        handoff,
        boost,
        "Heuristic DVB-family protocol match derived from modulation, handoff quality, and carrier rate.");

    result.parsed_fields.push_back(
        make_field("standard_hint", to_string(family), result.confidence));
    result.parsed_fields.push_back(
        make_field("baseband_frame_candidate", handoff.bit_count >= 648 ? "long_frame_likely" : "short_fragment", 0.65));
    result.parsed_fields.push_back(
        make_field("fec_family_hint", "LDPC_BCH_candidate", 0.60));
    result.parsed_fields.push_back(
        make_field("stream_mode_hint", handoff.demod_reliable ? "continuous" : "fragmentary", 0.55));
    result.parsed_fields.push_back(
        make_field("dvb_handoff_profile", handoff.handoff_profile, 0.75));
    result.parsed_fields.push_back(
        make_field("dvb_sync_search_window_bits", std::to_string(handoff.preferred_sync_search_end_bit), 0.70));
    result.parsed_fields.push_back(
        make_field("dvb_payload_target_bits", std::to_string(handoff.preferred_payload_target_bits), 0.72));
    result.parsed_fields.push_back(
        make_field("dvb_fragment_priority", handoff.prefer_long_fragment ? "long_fragment" : "compact_fragment", 0.68));
    return result;
}

ProtocolParseResult parse_ccsds_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    ProtocolFamily family = is_ttc_style(report) ? ProtocolFamily::TTandC : ProtocolFamily::CCSDS;
    const std::string protocol_name =
        family == ProtocolFamily::TTandC ? "TT&C_candidate" : "CCSDS_TM_TC_candidate";

    ProtocolParseResult result = make_result(
        family,
        protocol_name,
        "ccsds_ttc_parser",
        report,
        handoff,
        0.06,
        "Heuristic TM/TC protocol match derived from robust modulation, lower symbol rate, and screened handoff bits.");

    result.parsed_fields.push_back(
        make_field("link_role_hint", family == ProtocolFamily::TTandC ? "telecommand_or_tracking" : "telemetry_or_telecommand", 0.60));
    result.parsed_fields.push_back(
        make_field("coding_hint", "convolutional_or_CCSDS_FEC_candidate", 0.55));
    result.parsed_fields.push_back(
        make_field("frame_sync_input", handoff.bit_count >= 256 ? "candidate_ready" : "fragmentary", 0.60));
    return result;
}

ProtocolParseResult parse_broadband_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    ProtocolParseResult result = make_result(
        ProtocolFamily::BroadbandVSAT,
        "Broadband_VSAT_candidate",
        "broadband_vsat_parser",
        report,
        handoff,
        0.08,
        "Heuristic broadband VSAT match derived from QAM family modulation and screened symbol runs.");

    result.parsed_fields.push_back(
        make_field("service_hint", "HTS_or_IP_trunk_candidate", 0.60));
    result.parsed_fields.push_back(
        make_field("framing_hint", handoff.bit_count >= 512 ? "packetized_payload_candidate" : "short_fragment", 0.55));
    result.parsed_fields.push_back(
        make_field("adaptive_modcod_hint", report.demodulation.reliable ? "stable_link" : "acm_or_faded_link", 0.50));
    attach_decoder_plugin_fields(
        result,
        "broadband_vsat",
        "broadband_vsat.packet_fec_entry",
        handoff.bit_count >= 512 ? "packet_fec_plugin_ready" : "fragment_handoff_only",
        "plugin.vsat.packet_entry.v1",
        handoff.bit_count >= 1024 ? "high" : "medium",
        0.62);
    return result;
}

ProtocolParseResult parse_navigation_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    std::string protocol_name = "Navigation_SpreadSpectrum_candidate";
    std::string band_hint = navigation_band_family_from_frequency(report.parameters.center_frequency_hz);
    std::string constellation_hint = navigation_constellation_hint_from_band(band_hint);
    std::string acquisition_hint = "coarse_code_phase_doppler_search";

    if (band_hint == "L1_E1_B1_overlap") {
        protocol_name = "Navigation_L1E1_candidate";
        acquisition_hint = "l1_e1_code_phase_doppler_search";
    } else if (band_hint == "B1") {
        protocol_name = "Navigation_B1_candidate";
        acquisition_hint = "b1_code_phase_doppler_search";
    } else if (band_hint == "GLONASS_L1") {
        protocol_name = "Navigation_Glonass_L1_candidate";
        acquisition_hint = "glonass_fdma_cdma_channel_search";
    } else if (band_hint == "L5_E5") {
        protocol_name = "Navigation_L5E5_candidate";
        acquisition_hint = "l5_e5_wideband_code_search";
    } else if (band_hint == "B2") {
        protocol_name = "Navigation_B2_candidate";
        acquisition_hint = "b2_code_carrier_search";
    } else if (band_hint == "L2") {
        protocol_name = "Navigation_L2_candidate";
        acquisition_hint = "l2_assisted_code_carrier_search";
    } else if (band_hint == "B3") {
        protocol_name = "Navigation_B3_candidate";
        acquisition_hint = "b3_code_carrier_search";
    }

    const std::string acquisition_window_hint =
        report.parameters.bandwidth_hz >= 30.0e6
            ? "wideband_multi_component_search"
            : "single_component_search";
    const std::string navigation_search_profile =
        navigation_search_profile_from_observation(report, band_hint);
    const double doppler_search_window_hz =
        navigation_doppler_search_window_hz_from_band(band_hint);
    const double code_period_hint_ms =
        navigation_code_period_hint_ms_from_band(band_hint);
    const std::string acquisition_priority =
        (report.demodulation.quality_score >= 0.65 || handoff.bit_count >= 512)
            ? "high"
            : ((report.demodulation.quality_score >= 0.40 || handoff.bit_count >= 192)
                   ? "medium"
                   : "low");
    const std::string constellation_group =
        navigation_constellation_group_from_hint(constellation_hint);
    const std::string navigation_capture_mode =
        navigation_capture_mode_from_band(band_hint);
    const std::string prn_search_set =
        navigation_prn_search_set_from_context(constellation_hint, band_hint);
    const std::size_t prn_candidate_count =
        navigation_prn_candidate_count_from_context(constellation_hint, band_hint);
    const double doppler_bin_step_hz =
        navigation_doppler_bin_step_hz_from_band(band_hint);
    const double code_phase_step_chips =
        navigation_code_phase_step_chips_from_band(band_hint);
    const std::size_t estimated_doppler_bins =
        navigation_estimated_doppler_bins(doppler_search_window_hz, doppler_bin_step_hz);
    const std::size_t estimated_code_phase_bins =
        navigation_estimated_code_phase_bins(
            band_hint,
            report.parameters.bandwidth_hz,
            code_phase_step_chips);
    const double capture_window_ms =
        navigation_capture_window_ms(acquisition_priority, code_period_hint_ms, band_hint);
    const std::string capture_target_state =
        navigation_capture_target_state(acquisition_priority, handoff.bit_count);

    ProtocolParseResult result = make_result(
        ProtocolFamily::NavigationSpreadSpectrum,
        protocol_name,
        "navigation_spread_parser",
        report,
        handoff,
        0.10,
        "Heuristic navigation spread-spectrum match derived from L-band center frequency and wide spread bandwidth.");

    result.summary_fields.push_back(
        make_field("constellation_hint", constellation_hint, 0.72));
    result.summary_fields.push_back(
        make_field("constellation_group", constellation_group, 0.70));
    result.summary_fields.push_back(
        make_field("navigation_band_family", band_hint, 0.74));
    result.parsed_fields.push_back(
        make_field("navigation_band_hint", band_hint, 0.82));
    result.parsed_fields.push_back(
        make_field("navigation_constellation_hint", constellation_hint, 0.80));
    result.parsed_fields.push_back(
        make_field("constellation_hint", constellation_hint, 0.78));
    result.parsed_fields.push_back(
        make_field("constellation_group", constellation_group, 0.74));
    result.parsed_fields.push_back(
        make_field("navigation_code_family_hint", navigation_code_family_hint_from_band(band_hint), 0.78));
    result.parsed_fields.push_back(
        make_field("prn_family_hint", navigation_prn_family_hint_from_band(band_hint), 0.76));
    result.parsed_fields.push_back(
        make_field("navigation_capture_mode", navigation_capture_mode, 0.74));
    result.parsed_fields.push_back(
        make_field("prn_search_set", prn_search_set, 0.72));
    result.parsed_fields.push_back(
        make_field("prn_candidate_count_hint", std::to_string(prn_candidate_count), 0.70));
    result.parsed_fields.push_back(
        make_field("message_family_hint", navigation_message_family_hint_from_band(band_hint), 0.72));
    result.parsed_fields.push_back(
        make_field("navigation_signal_bandwidth_mhz", format_double(report.parameters.bandwidth_hz / 1.0e6, 3), 0.78));
    result.parsed_fields.push_back(
        make_field("navigation_acquisition_hint", acquisition_hint, 0.76));
    result.parsed_fields.push_back(
        make_field("navigation_acquisition_window_hint", acquisition_window_hint, 0.74));
    result.parsed_fields.push_back(
        make_field("navigation_search_profile", navigation_search_profile, 0.76));
    result.parsed_fields.push_back(
        make_field("navigation_doppler_search_hint", navigation_doppler_search_hint_from_band(band_hint), 0.76));
    result.parsed_fields.push_back(
        make_field("doppler_search_window_hz", format_double(doppler_search_window_hz, 0), 0.74));
    result.parsed_fields.push_back(
        make_field("doppler_bin_step_hz", format_double(doppler_bin_step_hz, 0), 0.72));
    result.parsed_fields.push_back(
        make_field("estimated_doppler_bins", std::to_string(estimated_doppler_bins), 0.70));
    result.parsed_fields.push_back(
        make_field("code_period_hint_ms", format_double(code_period_hint_ms, 3), 0.72));
    result.parsed_fields.push_back(
        make_field("code_phase_step_chips", format_double(code_phase_step_chips, 1), 0.70));
    result.parsed_fields.push_back(
        make_field("estimated_code_phase_bins", std::to_string(estimated_code_phase_bins), 0.70));
    result.parsed_fields.push_back(
        make_field("capture_window_ms", format_double(capture_window_ms, 1), 0.72));
    result.parsed_fields.push_back(
        make_field("capture_target_state", capture_target_state, 0.72));
    if (report.parameters.symbol_rate_bps > 0.0) {
        result.parsed_fields.push_back(
            make_field("navigation_symbol_rate_hint_msps", format_double(report.parameters.symbol_rate_bps / 1.0e6, 3), 0.66));
    }
    result.parsed_fields.push_back(
        make_field("spread_spectrum_hint", "code_tracking_required", 0.78));
    result.parsed_fields.push_back(
        make_field("receiver_mode_hint", "acquisition_and_code_lock_stage", 0.70));
    result.parsed_fields.push_back(
        make_field("navigation_message_hint", "ephemeris_and_time_decode_after_tracking_lock", 0.68));
    result.parsed_fields.push_back(
        make_field("tracking_goal_state", "carrier_code_bit_lock_closure", 0.70));
    result.parsed_fields.push_back(
        make_field("measurement_products_hint", "pseudorange_doppler_and_nav_bits", 0.68));
    result.parsed_fields.push_back(
        make_field("navigation_solution_goal", "coarse_observables_then_ephemeris", 0.66));
    result.parsed_fields.push_back(
        make_field("acquisition_priority", acquisition_priority, 0.72));
    return result;
}

ProtocolParseResult parse_analog_transponder_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    ProtocolParseResult result = make_result(
        ProtocolFamily::AnalogTransponder,
        "Analog_Transponder_candidate",
        "analog_transponder_parser",
        report,
        handoff,
        0.08,
        "Heuristic analog transponder match derived from very narrowband carrier shape and non-digital modulation confidence.");

    result.parsed_fields.push_back(
        make_field("analog_mode_hint", "SSB_or_CW_candidate", 0.78));
    result.parsed_fields.push_back(
        make_field("demod_path_hint", "audio_subcarrier_or_tone_monitoring", 0.70));
    result.parsed_fields.push_back(
        make_field("digital_frame_expectation", "low", 0.74));
    attach_decoder_plugin_fields(
        result,
        "analog_transponder",
        "analog.monitor.audio_video_subcarrier",
        "carrier_locked_monitor_stage",
        "plugin.monitor.v1",
        report.parameters.bandwidth_hz <= 20.0e3 ? "high" : "medium",
        0.68);
    return result;
}

ProtocolParseResult parse_ofdm_broadband_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    std::string protocol_name = "OFDM_Broadband_candidate";
    std::string spectrum_zone = "Ku_or_Ka_broadband";
    std::string network_cluster_hint = "LEO_HTS_OFDM_cluster";
    std::string link_role_hint = "leo_or_hts_multicarrier_downlink_candidate";
    if (in_frequency_range(report.parameters.center_frequency_hz, 10600.0e6, 12800.0e6)) {
        protocol_name = "OFDM_Broadband_Ku_candidate";
        spectrum_zone = "Ku";
        link_role_hint = "ku_user_or_gateway_downlink_candidate";
    } else if (in_frequency_range(report.parameters.center_frequency_hz, 17700.0e6, 32300.0e6)) {
        protocol_name = "OFDM_Broadband_Ka_candidate";
        spectrum_zone = "Ka";
        link_role_hint = "ka_feeder_or_gateway_candidate";
    }
    const std::string provider_hint =
        ofdm_provider_hint_from_traits(report, spectrum_zone);
    const std::string beam_profile_hint =
        ofdm_beam_profile_hint_from_traits(report, spectrum_zone);
    network_cluster_hint =
        ofdm_network_cluster_hint_from_provider(provider_hint, spectrum_zone);
    const std::string channelization_hint =
        report.parameters.bandwidth_hz >= 250.0e6
            ? "ultra_wide_multicarrier"
            : (report.parameters.bandwidth_hz >= 120.0e6
                   ? "wide_multicarrier"
                   : "moderate_multicarrier");
    const std::string subcarrier_density_hint =
        (report.modulation_features.plateau_ratio >= 0.82 &&
         report.modulation_features.ripple_std_db >= 0.28)
            ? "dense_subcarrier_grid_likely"
            : "moderate_subcarrier_grid_likely";

    ProtocolParseResult result = make_result(
        ProtocolFamily::OFDMBroadband,
        protocol_name,
        "ofdm_broadband_parser",
        report,
        handoff,
        0.10,
        "Heuristic broadband OFDM match derived from very wide plateau spectrum and subcarrier-ripple characteristics.");

    result.summary_fields.push_back(
        make_field("ofdm_band_family", spectrum_zone, 0.74));
    result.summary_fields.push_back(
        make_field("ofdm_provider_hint", provider_hint, 0.70));
    result.parsed_fields.push_back(
        make_field("waveform_hint", "multicarrier_ofdm_like", 0.80));
    result.parsed_fields.push_back(
        make_field("spectrum_zone_hint", spectrum_zone, 0.78));
    result.parsed_fields.push_back(
        make_field("ofdm_band_family", spectrum_zone, 0.76));
    result.parsed_fields.push_back(
        make_field("bandwidth_class", "wideband_hts_or_leo", 0.76));
    result.parsed_fields.push_back(
        make_field("ofdm_bandwidth_mhz", format_double(report.parameters.bandwidth_hz / 1.0e6, 3), 0.74));
    result.parsed_fields.push_back(
        make_field("ofdm_provider_hint", provider_hint, 0.72));
    result.parsed_fields.push_back(
        make_field("ofdm_network_cluster_hint", network_cluster_hint, 0.70));
    result.parsed_fields.push_back(
        make_field("ofdm_beam_profile_hint", beam_profile_hint, 0.72));
    result.parsed_fields.push_back(
        make_field("ofdm_link_role_hint", link_role_hint, 0.74));
    result.parsed_fields.push_back(
        make_field("ofdm_channelization_hint", channelization_hint, 0.72));
    result.parsed_fields.push_back(
        make_field("ofdm_subcarrier_density_hint", subcarrier_density_hint, 0.70));
    result.parsed_fields.push_back(
        make_field("subcarrier_ripple_db", format_double(report.modulation_features.ripple_std_db, 3), 0.72));
    result.parsed_fields.push_back(
        make_field("plateau_ratio", format_double(report.modulation_features.plateau_ratio, 3), 0.72));
    result.parsed_fields.push_back(
        make_field("next_stage", "cyclic_prefix_and_grid_sync", 0.74));
    result.parsed_fields.push_back(
        make_field("ofdm_signaling_hint", "pilot_lattice_and_control_grid_extract", 0.72));
    result.parsed_fields.push_back(
        make_field("ofdm_superframe_hint",
                   provider_hint.find("Inmarsat") != std::string::npos
                       ? "geo_hts_superframe_candidate"
                       : "leo_multibeam_superframe_candidate",
                   0.68));
    attach_decoder_plugin_fields(
        result,
        "ofdm_broadband",
        "ofdm." + provider_hint + "." + spectrum_zone + ".signaling",
        "grid_locked_signaling_extract",
        "plugin.ofdm.frame_entry.v1",
        report.parameters.bandwidth_hz >= 120.0e6 ? "high" : "medium",
        0.66);
    return result;
}

ProtocolParseResult parse_generic_candidate(
    const TargetReport& report,
    const ProtocolFrameHandoff& handoff) {
    const bool mobile_lband_hint = is_mobile_lband(report.parameters.center_frequency_hz);
    const std::string protocol_name =
        handoff.valid
            ? (mobile_lband_hint ? "Mobile_LBand_Satcom_candidate" : "Generic_Satcom_Link_candidate")
            : "Unparsed_Satcom_Carrier";

    ProtocolParseResult result = make_result(
        ProtocolFamily::GenericSatcom,
        protocol_name,
        "generic_satcom_parser",
        report,
        handoff,
        0.0,
        handoff.valid
            ? "Generic satcom protocol handoff produced; specialized parser not yet matched."
            : "Carrier detected, but no protocol handoff fragment is available yet.");

    result.success = handoff.valid;
    result.parsed_fields.push_back(
        make_field("carrier_mode", "single_carrier_candidate", 0.50));
    if (mobile_lband_hint) {
        result.parsed_fields.push_back(
            make_field("service_domain_hint", "mobile_lband_satcom", 0.72));
    }
    result.parsed_fields.push_back(
        make_field("handoff_ready", handoff.valid ? "yes" : "no", handoff.valid ? 0.90 : 0.10));
    result.parsed_fields.push_back(
        make_field("next_stage", handoff.valid ? "frame_sync_and_FEC" : "improve_demod_handoff", 0.70));
    if (handoff.valid) {
        attach_decoder_plugin_fields(
            result,
            mobile_lband_hint ? "mobile_lband_satcom" : "generic_satcom",
            mobile_lband_hint ? "mobile_lband.custom_payload" : "generic_satcom.custom_payload",
            "protocol_identified_plugin_entry",
            "plugin.custom_payload.v1",
            handoff.bit_count >= 256 ? "medium" : "low",
            0.56);
    }
    return result;
}

void attach_signal_catalog(ProtocolParseResult& result, const TargetReport& report) {
    result.signal_matches = match_signal_catalog(
        SignalCatalogQuery{
            report.parameters.center_frequency_hz,
            report.parameters.bandwidth_hz,
            report.parameters.symbol_rate_bps,
            report.classification.type,
            result.family},
        4);

    if (result.signal_matches.empty()) {
        result.summary_fields.push_back(
            make_field("signal_system", "Unknown", 0.10));
        result.summary_fields.push_back(
            make_field("signal_band", "Unknown", 0.10));
        result.parsed_fields.push_back(
            make_field("signal_catalog_status", "no_catalog_match", 0.20));
        return;
    }

    result.recommended_signal_match_index = 0;
    const SignalCatalogMatch& top_match = result.signal_matches.front();
    result.summary_fields.push_back(
        make_field("signal_system", top_match.system_name, top_match.confidence));
    result.summary_fields.push_back(
        make_field("signal_band", top_match.band_name, top_match.confidence));
    result.summary_fields.push_back(
        make_field("signal_match_confidence", format_double(top_match.confidence, 4), top_match.confidence));
    result.parsed_fields.push_back(
        make_field("signal_modulation_hint", top_match.modulation_hint, top_match.confidence));
    result.parsed_fields.push_back(
        make_field("signal_polarization", top_match.polarization, top_match.confidence));
    result.parsed_fields.push_back(
        make_field("signal_application", top_match.application, top_match.confidence));
}

void enrich_family_identity_from_catalog(
    ProtocolParseResult& result,
    const TargetReport& report) {
    if (result.signal_matches.empty() ||
        result.recommended_signal_match_index < 0 ||
        static_cast<std::size_t>(result.recommended_signal_match_index) >= result.signal_matches.size()) {
        return;
    }

    const SignalCatalogMatch& top =
        result.signal_matches[static_cast<std::size_t>(result.recommended_signal_match_index)];

    if (result.family == ProtocolFamily::NavigationSpreadSpectrum) {
        const double gps_confidence = match_confidence_by_token(result.signal_matches, "GPS");
        const double galileo_confidence = match_confidence_by_token(result.signal_matches, "Galileo");
        const double glonass_confidence = match_confidence_by_token(result.signal_matches, "Glonass");
        const double beidou_confidence = match_confidence_by_token(result.signal_matches, "Beidou");
        const double gps_galileo_confidence = std::max(gps_confidence, galileo_confidence);
        const std::string band_family = navigation_catalog_band_family(top.system_name);

        std::string constellation = "GNSS_Mixed";
        double primary_confidence = gps_galileo_confidence;
        if (glonass_confidence > primary_confidence) {
            constellation = "Glonass";
            primary_confidence = glonass_confidence;
        } else if (beidou_confidence > primary_confidence) {
            constellation = "BeiDou";
            primary_confidence = beidou_confidence;
        } else if (primary_confidence > 0.0) {
            constellation = "GPS_Galileo";
        }

        double secondary_confidence = 0.0;
        const double constellation_scores[] = {gps_galileo_confidence, glonass_confidence, beidou_confidence};
        for (double score : constellation_scores) {
            if (score > primary_confidence + 1.0e-9) {
                continue;
            }
            if (score < primary_confidence - 1.0e-9) {
                secondary_confidence = std::max(secondary_confidence, score);
            }
        }
        const bool mixed_overlap =
            secondary_confidence >= 0.35 &&
            secondary_confidence + 0.08 >= primary_confidence;
        const std::string search_profile =
            navigation_search_profile_from_observation(report, band_family);
        const double doppler_window_hz =
            navigation_doppler_search_window_hz_from_band(band_family);
        const double code_period_ms =
            navigation_code_period_hint_ms_from_band(band_family);
        const std::string capture_mode =
            navigation_capture_mode_from_band(band_family);
        const std::string prn_search_set =
            navigation_prn_search_set_from_context(constellation, band_family);
        const std::size_t prn_candidate_count =
            navigation_prn_candidate_count_from_context(constellation, band_family);
        const double doppler_bin_step_hz =
            navigation_doppler_bin_step_hz_from_band(band_family);
        const double code_phase_step_chips =
            navigation_code_phase_step_chips_from_band(band_family);
        const std::size_t estimated_doppler_bins =
            navigation_estimated_doppler_bins(doppler_window_hz, doppler_bin_step_hz);
        const std::size_t estimated_code_phase_bins =
            navigation_estimated_code_phase_bins(
                band_family,
                report.parameters.bandwidth_hz,
                code_phase_step_chips);
        const std::string refined_priority =
            primary_confidence >= 0.65 ? "high" : (primary_confidence >= 0.40 ? "medium" : "low");
        const std::string capture_target_state =
            navigation_capture_target_state(refined_priority, result.handoff.bit_count);
        const double capture_window_ms_refined =
            navigation_capture_window_ms(refined_priority, code_period_ms, band_family);
        const std::string constellation_group_refined =
            navigation_constellation_group_from_hint(constellation);

        if (mixed_overlap) {
            if (band_family == "L1_E1_B1_overlap" || band_family == "B1") {
                result.protocol_name = "MultiGNSS_L1E1B1_Navigation_candidate";
            } else if (band_family == "L5_E5") {
                result.protocol_name = "MultiGNSS_L5E5_Navigation_candidate";
            } else {
                result.protocol_name = "MultiGNSS_Navigation_candidate";
            }
        } else if (constellation == "Glonass") {
            result.protocol_name =
                band_family == "GLONASS_L1"
                    ? "GLONASS_L1_Navigation_candidate"
                    : "GLONASS_Navigation_candidate";
        } else if (constellation == "BeiDou") {
            if (band_family == "B1") {
                result.protocol_name = "BeiDou_B1_Navigation_candidate";
            } else if (band_family == "B2") {
                result.protocol_name = "BeiDou_B2_Navigation_candidate";
            } else if (band_family == "B3") {
                result.protocol_name = "BeiDou_B3_Navigation_candidate";
            } else {
                result.protocol_name = "BeiDou_Navigation_candidate";
            }
        } else if (constellation == "GPS_Galileo") {
            if (band_family == "L5_E5") {
                result.protocol_name = "GPS_Galileo_L5E5_Navigation_candidate";
            } else if (band_family == "L2") {
                result.protocol_name = "GPS_L2_Navigation_candidate";
            } else {
                result.protocol_name = "GPS_Galileo_Navigation_candidate";
            }
        }

        result.summary_fields.push_back(
            make_field("constellation_hint", constellation, std::max(top.confidence, primary_confidence)));
        result.summary_fields.push_back(
            make_field("navigation_band_family", band_family, top.confidence));
        result.parsed_fields.push_back(
            make_field("navigation_system_hint", top.system_name, top.confidence));
        result.parsed_fields.push_back(
            make_field("navigation_constellation", constellation, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("navigation_provider_hint", constellation, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("navigation_catalog_band_family", band_family, top.confidence));
        result.parsed_fields.push_back(
            make_field("navigation_constellation_confidence", format_double(primary_confidence, 4), std::max(0.25, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("navigation_multi_constellation_overlap", mixed_overlap ? "yes" : "no", mixed_overlap ? 0.70 : 0.40));
        result.parsed_fields.push_back(
            make_field("constellation_hint_refined", constellation, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("constellation_group_refined", constellation_group_refined, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("navigation_search_profile_refined", search_profile, top.confidence));
        result.parsed_fields.push_back(
            make_field("doppler_search_window_hz_refined", format_double(doppler_window_hz, 0), 0.72));
        result.parsed_fields.push_back(
            make_field("code_period_hint_ms_refined", format_double(code_period_ms, 3), 0.70));
        result.parsed_fields.push_back(
            make_field("prn_family_hint_refined", navigation_prn_family_hint_from_band(band_family), 0.74));
        result.parsed_fields.push_back(
            make_field("message_family_hint_refined", navigation_message_family_hint_from_band(band_family), 0.70));
        result.parsed_fields.push_back(
            make_field("navigation_capture_mode_refined", capture_mode, top.confidence));
        result.parsed_fields.push_back(
            make_field("prn_search_set_refined", prn_search_set, top.confidence));
        result.parsed_fields.push_back(
            make_field("prn_candidate_count_hint_refined", std::to_string(prn_candidate_count), 0.70));
        result.parsed_fields.push_back(
            make_field("doppler_bin_step_hz_refined", format_double(doppler_bin_step_hz, 0), 0.70));
        result.parsed_fields.push_back(
            make_field("estimated_doppler_bins_refined", std::to_string(estimated_doppler_bins), 0.68));
        result.parsed_fields.push_back(
            make_field("code_phase_step_chips_refined", format_double(code_phase_step_chips, 1), 0.68));
        result.parsed_fields.push_back(
            make_field("estimated_code_phase_bins_refined", std::to_string(estimated_code_phase_bins), 0.68));
        result.parsed_fields.push_back(
            make_field("capture_window_ms_refined", format_double(capture_window_ms_refined, 1), 0.68));
        result.parsed_fields.push_back(
            make_field("capture_target_state_refined", capture_target_state, 0.70));
        return;
    }

    if (result.family == ProtocolFamily::OFDMBroadband) {
        const double oneweb_confidence = match_confidence_by_token(result.signal_matches, "OneWeb");
        const double starlink_confidence = match_confidence_by_token(result.signal_matches, "Starlink");
        const double kuiper_confidence = match_confidence_by_token(result.signal_matches, "Kuiper");
        const double telesat_confidence = match_confidence_by_token(result.signal_matches, "Telesat");
        const double inmarsat_gx_confidence = match_confidence_by_token(result.signal_matches, "Inmarsat_GX");
        const std::string band_family = ofdm_band_family_from_system(top.system_name, top.band_name);
        const std::string beam_profile_hint =
            ofdm_beam_profile_hint_from_traits(report, band_family);

        std::string provider = "LEO_HTS_OFDM";
        double primary_confidence = 0.0;
        if (oneweb_confidence > primary_confidence) {
            provider = "OneWeb";
            primary_confidence = oneweb_confidence;
        }
        if (starlink_confidence > primary_confidence) {
            provider = "Starlink";
            primary_confidence = starlink_confidence;
        }
        if (kuiper_confidence > primary_confidence) {
            provider = "Kuiper";
            primary_confidence = kuiper_confidence;
        }
        if (telesat_confidence > primary_confidence) {
            provider = "Telesat_Lightspeed";
            primary_confidence = telesat_confidence;
        }
        if (inmarsat_gx_confidence > primary_confidence) {
            provider = "Inmarsat_GX";
            primary_confidence = inmarsat_gx_confidence;
        }

        double secondary_confidence = 0.0;
        const double provider_scores[] = {
            oneweb_confidence,
            starlink_confidence,
            kuiper_confidence,
            telesat_confidence,
            inmarsat_gx_confidence};
        for (double score : provider_scores) {
            if (score > primary_confidence + 1.0e-9) {
                continue;
            }
            if (score < primary_confidence - 1.0e-9) {
                secondary_confidence = std::max(secondary_confidence, score);
            }
        }
        const bool provider_overlap =
            secondary_confidence >= 0.35 &&
            secondary_confidence + 0.10 >= primary_confidence;
        const bool provider_stable =
            primary_confidence >= 0.40 &&
            (primary_confidence - secondary_confidence >= 0.08 || secondary_confidence <= 0.28);

        if (provider_overlap) {
            result.protocol_name =
                band_family == "Ka"
                    ? "LEO_MultiNetwork_Ka_OFDM_candidate"
                    : (band_family == "Ku"
                           ? "LEO_MultiNetwork_Ku_OFDM_candidate"
                           : "LEO_MultiNetwork_OFDM_Broadband_candidate");
            provider = "LEO_MultiNetwork_overlap";
        } else if (!provider_stable) {
            result.protocol_name =
                band_family == "Ka"
                    ? "OFDM_Broadband_Ka_candidate"
                    : (band_family == "Ku"
                           ? "OFDM_Broadband_Ku_candidate"
                           : "OFDM_Broadband_candidate");
            provider = "LEO_HTS_OFDM";
        } else if (provider == "OneWeb") {
            result.protocol_name = "OneWeb_OFDM_Broadband_candidate";
        } else if (provider == "Starlink") {
            result.protocol_name = "Starlink_OFDM_Broadband_candidate";
        } else if (provider == "Kuiper") {
            result.protocol_name = "Kuiper_OFDM_Broadband_candidate";
        } else if (provider == "Telesat_Lightspeed") {
            result.protocol_name = "Telesat_OFDM_Broadband_candidate";
        } else if (provider == "Inmarsat_GX") {
            result.protocol_name = "Inmarsat_GX_OFDM_Broadband_candidate";
        }
        const std::string network_cluster_hint =
            ofdm_network_cluster_hint_from_provider(provider, band_family);

        result.summary_fields.push_back(
            make_field("ofdm_provider_hint", provider, std::max(top.confidence, primary_confidence)));
        result.summary_fields.push_back(
            make_field("ofdm_band_family", band_family, top.confidence));
        result.parsed_fields.push_back(
            make_field("ofdm_network_hint", provider, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("ofdm_system_hint", top.system_name, top.confidence));
        result.parsed_fields.push_back(
            make_field("ofdm_catalog_band_family", band_family, top.confidence));
        result.parsed_fields.push_back(
            make_field("ofdm_provider_hint_refined", provider, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("ofdm_band_family_refined", band_family, top.confidence));
        result.parsed_fields.push_back(
            make_field("ofdm_network_cluster_hint_refined", network_cluster_hint, std::max(top.confidence, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("ofdm_beam_profile_hint_refined", beam_profile_hint, 0.72));
        result.parsed_fields.push_back(
            make_field("ofdm_network_confidence", format_double(primary_confidence, 4), std::max(0.25, primary_confidence)));
        result.parsed_fields.push_back(
            make_field("ofdm_provider_overlap", provider_overlap ? "yes" : "no", provider_overlap ? 0.70 : 0.40));
        result.parsed_fields.push_back(
            make_field("ofdm_provider_stable", provider_stable ? "yes" : "no", provider_stable ? 0.70 : 0.40));
        return;
    }
}

void attach_waveform_candidates(ProtocolParseResult& result, const TargetReport& report) {
    const double iridium_confidence = match_confidence_by_token(result.signal_matches, "Iridium");
    const double inmarsat_confidence = match_confidence_by_token(result.signal_matches, "Inmarsat");
    const double thuraya_confidence = match_confidence_by_token(result.signal_matches, "Thuraya");
    const double ais_confidence = match_confidence_by_token(result.signal_matches, "AIS");
    const double orbcomm_confidence = match_confidence_by_token(result.signal_matches, "Orbcomm");
    const double oneweb_confidence = match_confidence_by_token(result.signal_matches, "OneWeb");
    const double starlink_confidence = match_confidence_by_token(result.signal_matches, "Starlink");
    const double kuiper_confidence = match_confidence_by_token(result.signal_matches, "Kuiper");
    const double telesat_confidence = match_confidence_by_token(result.signal_matches, "Telesat");
    const double inmarsat_gx_confidence = match_confidence_by_token(result.signal_matches, "Inmarsat_GX");

    const double mobile_lband_confidence =
        std::max({iridium_confidence, inmarsat_confidence, thuraya_confidence});
    const double narrowband_tracking_confidence =
        std::max(ais_confidence, orbcomm_confidence);
    const double leo_ofdm_confidence =
        std::max({oneweb_confidence, starlink_confidence, kuiper_confidence, telesat_confidence});

    if (report.classification.type == ModulationType::QPSK) {
        const double qpsk_base =
            0.30 +
            0.10 * clamp01(report.classification.confidence) +
            0.12 * clamp01(report.constellation_features.timing_metric) +
            0.10 * clamp01(report.constellation_features.frequency_coherence) +
            0.08 * clamp01(report.demodulation.mean_symbol_confidence);

        if (report.constellation_features.phase_bin_count >= 4 &&
            report.constellation_features.phase_bin_count <= 6 &&
            report.constellation_features.amplitude_std <= 0.30 &&
            report.parameters.bandwidth_hz <= 8.0e6) {
            const double confidence =
                qpsk_base +
                0.10 * mobile_lband_confidence +
                ((result.family == ProtocolFamily::TTandC ||
                  result.family == ProtocolFamily::CCSDS)
                     ? 0.05
                     : 0.0);
            push_waveform_candidate(
                result,
                WaveformCandidateType::OQPSK,
                confidence,
                "OQPSK-like candidate derived from QPSK family classification, compact phase occupancy, stable timing, and narrow carrier bandwidth.");
        }

        if (report.constellation_features.phase_bin_count >= 5 &&
            report.constellation_features.phase_bin_count <= 8 &&
            report.constellation_features.amplitude_std <= 0.32 &&
            report.parameters.bandwidth_hz <= 10.0e6) {
            const double confidence =
                qpsk_base +
                0.14 * mobile_lband_confidence +
                0.04 * clamp01(report.demodulation.mean_bit_confidence);
            push_waveform_candidate(
                result,
                WaveformCandidateType::PiBy4QPSK,
                confidence,
                "pi/4-QPSK-like candidate derived from QPSK family classification, broadened phase occupancy, and L-band mobile satcom system hints.");
        }
    }

    if ((report.classification.type == ModulationType::BPSK ||
         report.classification.type == ModulationType::QPSK ||
         report.classification.type == ModulationType::Unknown) &&
        report.parameters.bandwidth_hz > 0.0 &&
        report.parameters.bandwidth_hz <= 100.0e3) {
        const double confidence =
            0.32 +
            0.22 * narrowband_tracking_confidence +
            0.12 * clamp01(report.demodulation.mean_bit_confidence) +
            (report.parameters.bandwidth_hz <= 40.0e3 ? 0.10 : 0.0);
        push_waveform_candidate(
            result,
            WaveformCandidateType::GMSK,
            confidence,
            "GMSK-like candidate derived from narrowband carrier width, continuous-envelope style tracking applications, and AIS/Orbcomm signal-catalog hints.");
    }

    if (report.parameters.bandwidth_hz >= 15.0e6 &&
        report.modulation_features.plateau_ratio >= 0.70 &&
        report.modulation_features.ripple_std_db >= 0.15) {
        const double broadband_family_boost =
            (result.family == ProtocolFamily::OFDMBroadband ? 0.16 : 0.0) +
            (result.family == ProtocolFamily::BroadbandVSAT ? 0.08 : 0.0);
        const double confidence =
            0.34 +
            broadband_family_boost +
            0.12 * leo_ofdm_confidence +
            0.08 * inmarsat_gx_confidence +
            0.08 * clamp01(report.modulation_features.plateau_ratio) +
            0.06 * clamp01(report.modulation_features.ripple_std_db / 2.0);
        push_waveform_candidate(
            result,
            WaveformCandidateType::OFDM,
            confidence,
            "OFDM-like candidate derived from broadband plateau spectrum, multi-subcarrier ripple, and LEO/HTS broadband signal-catalog hints (OneWeb/Starlink/Kuiper/Telesat/Inmarsat GX).");
    }

    if (result.waveform_candidates.empty()) {
        result.summary_fields.push_back(
            make_field("waveform_candidate", "Unknown", 0.10));
        result.parsed_fields.push_back(
            make_field("waveform_catalog_status", "no_waveform_candidate", 0.20));
        return;
    }

    auto best_it = std::max_element(
        result.waveform_candidates.begin(),
        result.waveform_candidates.end(),
        [](const WaveformCandidate& lhs, const WaveformCandidate& rhs) {
            return lhs.confidence < rhs.confidence;
        });
    result.recommended_waveform_candidate_index =
        static_cast<int>(std::distance(result.waveform_candidates.begin(), best_it));

    const WaveformCandidate& best = *best_it;
    result.summary_fields.push_back(
        make_field("waveform_candidate", to_string(best.type), best.confidence));
    result.summary_fields.push_back(
        make_field("waveform_candidate_confidence", format_double(best.confidence, 4), best.confidence));
    result.parsed_fields.push_back(
        make_field("waveform_next_stage", "waveform_specific_sync_and_decode", std::max(0.40, best.confidence)));
}

void attach_decode_plans(ProtocolParseResult& result, const TargetReport& report) {
    const double ais_confidence = match_confidence_by_token(result.signal_matches, "AIS");
    const double cospas_confidence = match_confidence_by_token(result.signal_matches, "COSPAS");
    const double iridium_confidence = match_confidence_by_token(result.signal_matches, "Iridium");
    const double inmarsat_confidence = match_confidence_by_token(result.signal_matches, "Inmarsat");
    const double thuraya_confidence = match_confidence_by_token(result.signal_matches, "Thuraya");
    const double globalstar_confidence = match_confidence_by_token(result.signal_matches, "Globalstar");
    const double military_confidence = match_confidence_by_token(result.signal_matches, "Military");
    const double gps_confidence = match_confidence_by_token(result.signal_matches, "GPS");
    const double galileo_confidence = match_confidence_by_token(result.signal_matches, "Galileo");
    const double glonass_confidence = match_confidence_by_token(result.signal_matches, "Glonass");
    const double beidou_confidence = match_confidence_by_token(result.signal_matches, "Beidou");
    const double analog_confidence = match_confidence_by_token(result.signal_matches, "Analog");
    const double qo100_confidence = match_confidence_by_token(result.signal_matches, "QO100");
    const double oneweb_confidence = match_confidence_by_token(result.signal_matches, "OneWeb");
    const double starlink_confidence = match_confidence_by_token(result.signal_matches, "Starlink");
    const double kuiper_confidence = match_confidence_by_token(result.signal_matches, "Kuiper");
    const double telesat_confidence = match_confidence_by_token(result.signal_matches, "Telesat");
    const double inmarsat_gx_confidence = match_confidence_by_token(result.signal_matches, "Inmarsat_GX");
    const double qpsk_offset_confidence = waveform_confidence(result, WaveformCandidateType::OQPSK);
    const double gmsk_confidence = waveform_confidence(result, WaveformCandidateType::GMSK);
    const double ofdm_confidence = waveform_confidence(result, WaveformCandidateType::OFDM);
    const double navigation_confidence =
        std::max({gps_confidence, galileo_confidence, glonass_confidence, beidou_confidence});
    const double mobile_satcom_confidence =
        std::max({iridium_confidence, inmarsat_confidence, thuraya_confidence, globalstar_confidence});
    const double leo_network_confidence =
        std::max({oneweb_confidence, starlink_confidence, kuiper_confidence, telesat_confidence});

    if (ais_confidence > 0.0 || gmsk_confidence > 0.0) {
        const double confidence =
            0.30 + 0.30 * ais_confidence + 0.25 * gmsk_confidence +
            0.05 * clamp01(report.demodulation.mean_bit_confidence);
        push_decode_plan(
            result,
            DecodePathType::AISGMSK,
            FrameSyncStrategyType::BurstPreambleCorrelation,
            confidence,
            9600.0,
            168,
            true,
            true,
            false,
            "AIS training sequence plus slot-aligned burst preamble correlation",
            "Use burst detection, noncoherent discriminator output, and AIS slot preamble correlation before message unpacking.");
    }

    if (cospas_confidence > 0.0) {
        const double confidence =
            0.34 + 0.34 * cospas_confidence +
            0.06 * clamp01(report.demodulation.mean_symbol_confidence);
        push_decode_plan(
            result,
            DecodePathType::COSPASSARSATBurst,
            FrameSyncStrategyType::NoncoherentBurstEnergy,
            confidence,
            0.0,
            112,
            true,
            false,
            false,
            "406 MHz distress burst energy gate followed by sync pattern confirmation",
            "Use noncoherent burst-energy detection first, then align to known emergency beacon burst structure.");
    }

    if (result.family == ProtocolFamily::DVBS ||
        result.family == ProtocolFamily::DVBS2 ||
        result.family == ProtocolFamily::DVBS2X) {
        const std::size_t min_payload_bits =
            result.handoff.preferred_payload_target_bits > 0
                ? result.handoff.preferred_payload_target_bits
                : static_cast<std::size_t>(648);
        const double fragment_score =
            clamp01(static_cast<double>(std::min<std::size_t>(result.handoff.bit_count, 4096)) / 4096.0);
        const double confidence =
            0.34 +
            0.22 * clamp01(result.confidence) +
            0.14 * clamp01(report.demodulation.mean_symbol_confidence) +
            0.12 * fragment_score +
            0.08 * clamp01(result.handoff.mean_bit_confidence);
        std::ostringstream sync_hint;
        sync_hint << "BBHEADER CRC search over " << result.handoff.preferred_sync_search_end_bit
                  << " bits, target payload fragment >= " << min_payload_bits
                  << " bits (" << result.handoff.handoff_profile << ")";
        push_decode_plan(
            result,
            DecodePathType::DVBS2BasebandFrame,
            FrameSyncStrategyType::BBHeaderSearch,
            confidence,
            report.parameters.symbol_rate_bps,
            min_payload_bits,
            false,
            false,
            false,
            sync_hint.str(),
            "Use BBHEADER CRC search and BBFRAME-fragment handoff metadata before LDPC/BCH and stream extraction.");
    }

    if (result.family == ProtocolFamily::CCSDS || is_ccsds_style(report)) {
        const double confidence =
            0.36 + 0.24 * clamp01(result.confidence) +
            0.16 * qpsk_offset_confidence;
        push_decode_plan(
            result,
            DecodePathType::CCSDSTransferFrame,
            FrameSyncStrategyType::ASMCorrelation,
            confidence,
            report.parameters.symbol_rate_bps,
            256,
            false,
            false,
            false,
            "correlate against CCSDS ASM then frame-align to TM/AOS transfer frames",
            "Use ASM correlation on the best protocol handoff bits, then branch to TM/AOS frame parsing and FEC.");
    }

    if (result.family == ProtocolFamily::TTandC || is_ttc_style(report)) {
        const double confidence =
            0.36 + 0.26 * clamp01(result.confidence) +
            0.18 * qpsk_offset_confidence;
        push_decode_plan(
            result,
            DecodePathType::TTandCBurst,
            FrameSyncStrategyType::ASMCorrelation,
            confidence,
            report.parameters.symbol_rate_bps,
            128,
            true,
            false,
            false,
            "telecommand/telemetry burst alignment with known sync marker search",
            "Use burst-aware frame alignment and sync-marker correlation before TM/TC field extraction.");
    }

    if (result.family == ProtocolFamily::NavigationSpreadSpectrum || is_navigation_style(report)) {
        const double confidence =
            0.34 +
            0.28 * clamp01(result.confidence) +
            0.20 * clamp01(navigation_confidence) +
            0.08 * clamp01(report.demodulation.quality_score);
        push_decode_plan(
            result,
            DecodePathType::NavigationSpreadAcquisition,
            FrameSyncStrategyType::CodePhaseSearch,
            confidence,
            0.0,
            0,
            false,
            false,
            false,
            "search PRN/code phase and Doppler over the identified GNSS-style spread-spectrum band",
            "Use spread-spectrum acquisition, code tracking, and navigation-message bit extraction instead of the burst/frame parser chain.");
    }

    if (result.family == ProtocolFamily::AnalogTransponder || is_analog_transponder_style(report)) {
        const double confidence =
            0.32 +
            0.28 * clamp01(result.confidence) +
            0.18 * clamp01(std::max(analog_confidence, qo100_confidence)) +
            0.10 * clamp01(report.classification.confidence <= 0.45 ? 1.0 : 0.0);
        push_decode_plan(
            result,
            DecodePathType::AnalogNarrowbandMonitor,
            FrameSyncStrategyType::CarrierToneSearch,
            confidence,
            0.0,
            0,
            false,
            false,
            false,
            "lock narrowband carrier/tone structure and route to audio or subcarrier monitoring",
            "Use narrowband analog carrier lock, tone search, and audio/subcarrier monitoring rather than digital frame synchronization.");
    }

    if (ofdm_confidence > 0.0 ||
        result.family == ProtocolFamily::OFDMBroadband) {
        const double confidence =
            0.30 +
            0.22 * ofdm_confidence +
            0.14 * clamp01(result.confidence) +
            0.12 * clamp01(leo_network_confidence) +
            0.08 * clamp01(inmarsat_gx_confidence);
        push_decode_plan(
            result,
            DecodePathType::OFDMBroadbandGrid,
            FrameSyncStrategyType::CyclicPrefixCorrelation,
            confidence,
            0.0,
            512,
            false,
            false,
            true,
            "estimate OFDM symbol grid using cyclic prefix and pilot lattice search",
            "Use cyclic-prefix correlation and grid estimation before subcarrier demapping and proprietary frame inference.");
    }

    if (result.family == ProtocolFamily::BroadbandVSAT) {
        const std::size_t minimum_fragment_bits =
            std::max<std::size_t>(96U, std::min<std::size_t>(result.handoff.bit_count, 512U));
        const double fragment_score =
            clamp01(static_cast<double>(std::min<std::size_t>(result.handoff.bit_count, 1024U)) / 1024.0);
        const double confidence =
            0.28 +
            0.24 * clamp01(result.confidence) +
            0.18 * clamp01(report.demodulation.mean_bit_confidence) +
            0.14 * fragment_score +
            0.08 * clamp01(report.demodulation.quality_score);
        push_decode_plan(
            result,
            DecodePathType::PluginPayloadHandoff,
            FrameSyncStrategyType::ProtocolHandoffWindow,
            confidence,
            report.parameters.symbol_rate_bps,
            minimum_fragment_bits,
            false,
            false,
            false,
            "promote screened broadband handoff bits into a plugin-ready packet/fragment parser window",
            "Use protocol handoff bits directly as a broadband packet/fragment entry before proprietary encapsulation plugins.");
    }

    if (result.family == ProtocolFamily::GenericSatcom) {
        const std::size_t minimum_fragment_bits =
            std::max<std::size_t>(64U, std::min<std::size_t>(result.handoff.bit_count, 256U));
        const double fragment_score =
            clamp01(static_cast<double>(std::min<std::size_t>(result.handoff.bit_count, 512U)) / 512.0);
        const double confidence =
            0.24 +
            0.20 * clamp01(result.confidence) +
            0.16 * fragment_score +
            0.12 * clamp01(report.demodulation.mean_bit_confidence) +
            0.10 * clamp01(std::max(mobile_satcom_confidence, military_confidence));
        push_decode_plan(
            result,
            DecodePathType::PluginPayloadHandoff,
            FrameSyncStrategyType::ProtocolHandoffWindow,
            confidence,
            report.parameters.symbol_rate_bps,
            minimum_fragment_bits,
            false,
            false,
            false,
            "promote screened generic/mobile/proprietary handoff bits into a plugin-ready payload window",
            "Use protocol handoff bits directly as a generic/mobile/proprietary plugin entry when no public frame structure is available.");
    }

    if (result.decode_plans.empty()) {
        result.summary_fields.push_back(
            make_field("decode_plan", "Unknown", 0.10));
        result.parsed_fields.push_back(
            make_field("decode_plan_status", "no_decode_plan", 0.20));
        return;
    }

    auto best_it = std::max_element(
        result.decode_plans.begin(),
        result.decode_plans.end(),
        [](const DecodePlan& lhs, const DecodePlan& rhs) {
            return lhs.confidence < rhs.confidence;
        });
    result.recommended_decode_plan_index =
        static_cast<int>(std::distance(result.decode_plans.begin(), best_it));

    const DecodePlan& best = *best_it;
    result.summary_fields.push_back(
        make_field("decode_plan", to_string(best.path), best.confidence));
    result.summary_fields.push_back(
        make_field("frame_sync_strategy", to_string(best.frame_sync_strategy), best.confidence));
    result.parsed_fields.push_back(
        make_field("decode_sync_hint", best.sync_hint, best.confidence));
}

}  // namespace

ProtocolParser::ProtocolParser(ProtocolParserConfig config)
    : config_(config) {}

ProtocolFrameHandoff ProtocolParser::build_handoff(const TargetReport& report) const {
    ProtocolFrameHandoff handoff;
    const bool dvb_mode = is_dvb_modulation(report.classification.type);
    handoff.modulation_type = report.classification.type;
    handoff.center_frequency_hz = report.parameters.center_frequency_hz;
    handoff.symbol_rate_bps = report.parameters.symbol_rate_bps;
    handoff.snr_db = report.parameters.snr_db;
    handoff.quality_score = report.demodulation.quality_score;
    handoff.mean_symbol_confidence = report.demodulation.mean_symbol_confidence;
    handoff.mean_bit_confidence = report.demodulation.mean_bit_confidence;
    handoff.demod_reliable = report.demodulation.reliable;

    const int selected_candidate_index = select_candidate_index(report);

    if (selected_candidate_index >= 0 &&
        static_cast<std::size_t>(selected_candidate_index) < report.demodulation.frame_sync_candidates.size()) {
        const FrameSyncCandidateView& candidate =
            report.demodulation.frame_sync_candidates[static_cast<std::size_t>(selected_candidate_index)];
        handoff.valid = candidate.screened_bit_end > candidate.screened_bit_start;
        handoff.candidate_index = selected_candidate_index;
        handoff.run_index = candidate.run_index;
        handoff.start_symbol = candidate.start_symbol;
        handoff.end_symbol = candidate.end_symbol;
        handoff.symbol_count = candidate.symbol_count;
        handoff.candidate_score = candidate.candidate_score;
        handoff.mean_symbol_confidence = candidate.mean_symbol_confidence;
        handoff.mean_bit_confidence = candidate.mean_bit_confidence;
        handoff.hard_bits = slice_vector(
            report.demodulation.screened_hard_bits,
            candidate.screened_bit_start,
            candidate.screened_bit_end);
        handoff.soft_bit_metrics = slice_vector(
            report.demodulation.screened_soft_bit_metrics,
            candidate.screened_soft_bit_start,
            candidate.screened_soft_bit_end);
        handoff.bit_count = handoff.hard_bits.size();
        apply_handoff_profile(handoff, dvb_mode);
        return handoff;
    }

    int selected_run_index = report.demodulation.recommended_run_index;
    if (selected_run_index < 0 && !report.demodulation.accepted_runs.empty()) {
        selected_run_index = 0;
    }

    if (selected_run_index >= 0 &&
        static_cast<std::size_t>(selected_run_index) < report.demodulation.accepted_runs.size()) {
        const DemodulationRun& run =
            report.demodulation.accepted_runs[static_cast<std::size_t>(selected_run_index)];
        handoff.valid = !run.hard_bits.empty();
        handoff.candidate_index = -1;
        handoff.run_index = selected_run_index;
        handoff.start_symbol = run.start_symbol;
        handoff.end_symbol = run.end_symbol;
        handoff.symbol_count = run.symbol_count;
        handoff.candidate_score = 0.60 * clamp01(run.mean_symbol_confidence) +
                                  0.40 * clamp01(run.mean_bit_confidence);
        handoff.mean_symbol_confidence = run.mean_symbol_confidence;
        handoff.mean_bit_confidence = run.mean_bit_confidence;
        handoff.hard_bits = run.hard_bits;
        handoff.soft_bit_metrics = run.soft_bit_metrics;
        handoff.bit_count = handoff.hard_bits.size();
        apply_handoff_profile(handoff, dvb_mode);
        return handoff;
    }

    apply_handoff_profile(handoff, dvb_mode);
    return handoff;
}

ProtocolParseResult ProtocolParser::parse(const TargetReport& report) const {
    const ProtocolFrameHandoff handoff = build_handoff(report);
    const bool navigation_style = is_navigation_style(report);
    const bool analog_style = is_analog_transponder_style(report);
    const bool ofdm_broadband_style = is_ofdm_broadband_style(report);

    std::vector<ProtocolParseResult> candidates;
    candidates.push_back(parse_generic_candidate(report, handoff));
    if (navigation_style) {
        candidates.push_back(parse_navigation_candidate(report, handoff));
    }
    if (analog_style) {
        candidates.push_back(parse_analog_transponder_candidate(report, handoff));
    }
    if (ofdm_broadband_style) {
        candidates.push_back(parse_ofdm_broadband_candidate(report, handoff));
    }

    if (handoff.valid && handoff.bit_count >= config_.minimum_candidate_bits) {
        if (is_dvb_modulation(report.classification.type)) {
            candidates.push_back(parse_dvb_candidate(report, handoff));
        }
        if (is_ccsds_style(report)) {
            candidates.push_back(parse_ccsds_candidate(report, handoff));
        }
        if (is_broadband_vsat_modulation(report.classification.type)) {
            candidates.push_back(parse_broadband_candidate(report, handoff));
        }
    }

    ProtocolParseResult result = *std::max_element(
        candidates.begin(),
        candidates.end(),
        [](const ProtocolParseResult& lhs, const ProtocolParseResult& rhs) {
            if (lhs.confidence == rhs.confidence) {
                return protocol_specificity_rank(lhs.family) < protocol_specificity_rank(rhs.family);
            }
            return lhs.confidence < rhs.confidence;
        });

    attach_signal_catalog(result, report);
    enrich_family_identity_from_catalog(result, report);
    attach_waveform_candidates(result, report);
    attach_decode_plans(result, report);
    return result;
}

}  // namespace vsat
