#include "vsat/core/signal_catalog.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace vsat {
namespace {

struct CatalogEntry {
    const char* system_name;
    const char* band_name;
    ProtocolFamily family_hint;
    double downlink_start_hz;
    double downlink_end_hz;
    double min_bandwidth_hz;
    double max_bandwidth_hz;
    double min_symbol_rate_bps;
    double max_symbol_rate_bps;
    const char* modulation_hint;
    const char* polarization;
    const char* application;
    const char* notes;
};

constexpr std::array<CatalogEntry, 31> kCatalogEntries = {{
    {"GNSS_GPS_L5_Galileo_E5", "L", ProtocolFamily::NavigationSpreadSpectrum, 1166.0e6, 1187.0e6, 20.0e6, 51.0e6, 0.0, 0.0, "BOC_AltBOC", "RHCP", "high_precision_positioning", "GNSS_SDR_multi_frequency_receivers"},
    {"GNSS_Beidou_B2I", "L", ProtocolFamily::NavigationSpreadSpectrum, 1197.0e6, 1217.0e6, 20.0e6, 40.0e6, 0.0, 0.0, "BPSK_BOC", "RHCP", "regional_global_positioning", "GNSS_SDR_multi_frequency_receivers"},
    {"GNSS_Beidou_B3I", "L", ProtocolFamily::NavigationSpreadSpectrum, 1258.0e6, 1279.0e6, 20.0e6, 40.0e6, 0.0, 0.0, "BPSK_BOC", "RHCP", "regional_global_positioning", "GNSS_SDR_multi_frequency_receivers"},
    {"GNSS_GPS_L1_Galileo_E1", "L", ProtocolFamily::NavigationSpreadSpectrum, 1570.0e6, 1580.0e6, 8.0e6, 40.0e6, 0.0, 0.0, "BPSK_CBOC", "RHCP", "global_navigation_positioning", "GNSS_multi_constellation_receivers"},
    {"GNSS_GPS_L2", "L", ProtocolFamily::NavigationSpreadSpectrum, 1220.0e6, 1235.0e6, 8.0e6, 30.0e6, 0.0, 0.0, "BPSK", "RHCP", "navigation_positioning", "legacy_modernized_GPS_receivers"},
    {"GNSS_Glonass_L1", "L", ProtocolFamily::NavigationSpreadSpectrum, 1598.0e6, 1606.5e6, 4.0e6, 24.0e6, 0.0, 0.0, "FDMA_CDMA", "RHCP", "navigation_positioning", "GLONASS_multi_channel_receivers"},
    {"GNSS_Beidou_B1I_B1C", "L", ProtocolFamily::NavigationSpreadSpectrum, 1559.0e6, 1580.0e6, 8.0e6, 40.0e6, 0.0, 0.0, "BPSK_BOC", "RHCP", "regional_global_positioning", "BeiDou_multi_signal_receivers"},
    {"Iridium_LBand", "L", ProtocolFamily::GenericSatcom, 1616.0e6, 1626.5e6, 0.1e6, 10.0e6, 0.0, 0.0, "DEQPSK_like", "RHCP", "mobile_satellite_telephony", "Iridium_Toolkit_wideband_SDR"},
    {"Inmarsat_Aero_Classic", "L", ProtocolFamily::GenericSatcom, 1535.0e6, 1559.0e6, 0.1e6, 50.0e6, 0.0, 0.0, "DEQPSK_like", "RHCP", "maritime_aeronautical_satcom", "JAERO_patch_antenna_SDR"},
    {"Thuraya_LBand", "L", ProtocolFamily::GenericSatcom, 1525.0e6, 1559.0e6, 0.1e6, 50.0e6, 0.0, 0.0, "CDMA_multimode", "RHCP", "regional_mobile_satcom", "specialized_decoders_SDR"},
    {"Globalstar_LBand", "L", ProtocolFamily::GenericSatcom, 1610.0e6, 1626.5e6, 0.1e6, 20.0e6, 0.0, 0.0, "CDMA_voice_data", "RHCP", "mobile_satellite_telephony", "regional_global_mobile_satcom"},
    {"Inmarsat_GX_Ka", "Ka", ProtocolFamily::BroadbandVSAT, 19700.0e6, 20200.0e6, 5.0e6, 250.0e6, 1.0e6, 250.0e6, "QPSK_APSK_broadband", "RHCP_or_LHCP", "global_broadband_backhaul", "HTS_gateway_and_user_links"},
    {"QO100_Narrowband", "Ku", ProtocolFamily::GenericSatcom, 10489.55e6, 10489.80e6, 0.1e3, 20.0e3, 0.0, 0.0, "SSB_CW", "Linear_or_Circular", "amateur_satellite_relay", "dish_custom_LNB_SDR"},
    {"QO100_Wideband_DVBS2", "Ku", ProtocolFamily::DVBS2, 10491.0e6, 10499.0e6, 0.5e6, 10.0e6, 0.1e6, 5.0e6, "DVB_S2", "Linear_or_Circular", "amateur_broadband_satcom", "GNU_Radio_SDR_dish"},
    {"Orbcomm_VHF", "VHF", ProtocolFamily::GenericSatcom, 137.0e6, 138.0e6, 1.0e3, 100.0e3, 0.0, 0.0, "narrowband_data", "Linear", "asset_tracking_IoT", "SatDump_custom_decoders"},
    {"AIS_Satellite", "VHF", ProtocolFamily::GenericSatcom, 161.95e6, 162.05e6, 15.0e3, 50.0e3, 0.0, 0.0, "GMSK", "Linear", "ship_tracking", "AIS_decoders_SDR"},
    {"COSPAS_SARSAT_406", "UHF", ProtocolFamily::GenericSatcom, 406.0e6, 406.1e6, 1.0e3, 100.0e3, 0.0, 0.0, "burst_digital", "Various", "distress_beacon_detection", "SARSAT_specific_decoders"},
    {"TTC_SBand", "S", ProtocolFamily::TTandC, 2200.0e6, 2290.0e6, 1.0e3, 20.0e6, 1.0e3, 10.0e6, "low_rate_PSK_FM", "Various", "satellite_telemetry_tracking_command", "GNU_Radio_low_rate_demods"},
    {"DeepSpace_XBand", "X", ProtocolFamily::CCSDS, 8400.0e6, 8500.0e6, 1.0e3, 100.0e6, 1.0e3, 20.0e6, "science_downlink", "Various", "deep_space_science_links", "professional_ground_stations"},
    {"DeepSpace_Ka_Science", "Ka", ProtocolFamily::CCSDS, 31700.0e6, 32300.0e6, 1.0e3, 400.0e6, 1.0e3, 100.0e6, "science_downlink", "Various", "deep_space_science_links", "Ka_band_deep_space_receivers"},
    {"Military_XBand_7_8", "X", ProtocolFamily::GenericSatcom, 7000.0e6, 8000.0e6, 0.1e6, 200.0e6, 0.0, 0.0, "encrypted_various", "Various", "military_satcom", "spectrum_shape_detection_only"},
    {"Military_XBand_11_12", "X", ProtocolFamily::GenericSatcom, 11000.0e6, 12000.0e6, 0.1e6, 200.0e6, 0.0, 0.0, "encrypted_various", "Various", "military_satcom", "spectrum_shape_detection_only"},
    {"Military_Ka_20_21", "Ka", ProtocolFamily::GenericSatcom, 20000.0e6, 21000.0e6, 0.1e6, 500.0e6, 0.0, 0.0, "encrypted_various", "Various", "military_satcom", "spectrum_shape_detection_only"},
    {"Ku_Broadband_VSAT", "Ku", ProtocolFamily::BroadbandVSAT, 10700.0e6, 12750.0e6, 1.0e6, 120.0e6, 1.0e6, 120.0e6, "QAM_or_APSK_broadband", "Circular_or_Linear", "broadband_satellite_access", "VSAT_and_HTS_candidate"},
    {"OneWeb_Ku_OFDM", "Ku", ProtocolFamily::OFDMBroadband, 10700.0e6, 12750.0e6, 20.0e6, 500.0e6, 0.0, 0.0, "OFDM_proprietary", "Circular", "LEO_broadband_internet", "blind_identification_custom_GNU_Radio"},
    {"Starlink_Ku_Broadband", "Ku", ProtocolFamily::OFDMBroadband, 10700.0e6, 12700.0e6, 20.0e6, 500.0e6, 0.0, 0.0, "OFDM_broadband", "Dual_Circular", "LEO_broadband_internet", "user_terminal_and_gateway_downlink_candidates"},
    {"Starlink_Ka_Broadband", "Ka", ProtocolFamily::OFDMBroadband, 17700.0e6, 19600.0e6, 20.0e6, 1000.0e6, 0.0, 0.0, "OFDM_broadband", "Dual_Circular", "LEO_broadband_internet", "gateway_downlink_candidate_ranges"},
    {"Kuiper_Ka_Broadband", "Ka", ProtocolFamily::OFDMBroadband, 17700.0e6, 20100.0e6, 20.0e6, 1000.0e6, 0.0, 0.0, "OFDM_broadband", "Dual_Circular", "LEO_broadband_internet", "next_gen_constellation_candidate"},
    {"Telesat_Lightspeed_Ka", "Ka", ProtocolFamily::OFDMBroadband, 17700.0e6, 20200.0e6, 20.0e6, 1000.0e6, 0.0, 0.0, "OFDM_broadband", "Dual_Circular", "LEO_broadband_internet", "multi_beam_broadband_candidate"},
    {"C_Band_Analog_Transponder", "C", ProtocolFamily::AnalogTransponder, 3700.0e6, 4200.0e6, 5.0e6, 72.0e6, 0.0, 0.0, "analog_video_fm", "Linear", "legacy_broadcast_and_feeds", "analog_transponder_signature_detection"},
    {"Ku_Analog_Transponder", "Ku", ProtocolFamily::AnalogTransponder, 10950.0e6, 11700.0e6, 5.0e6, 72.0e6, 0.0, 0.0, "analog_video_fm", "Linear_or_Circular", "legacy_broadcast_and_feeds", "analog_transponder_signature_detection"},
}}; 

double clamp01(double value) {
    if (value < 0.0) {
        return 0.0;
    }
    if (value > 1.0) {
        return 1.0;
    }
    return value;
}

double frequency_score(const CatalogEntry& entry, double center_frequency_hz) {
    if (center_frequency_hz < entry.downlink_start_hz || center_frequency_hz > entry.downlink_end_hz) {
        return 0.0;
    }

    const double center_hz = 0.5 * (entry.downlink_start_hz + entry.downlink_end_hz);
    const double half_span_hz = std::max(1.0, 0.5 * (entry.downlink_end_hz - entry.downlink_start_hz));
    const double normalized_distance = std::abs(center_frequency_hz - center_hz) / half_span_hz;
    return 0.55 + 0.20 * (1.0 - std::min(1.0, normalized_distance));
}

double family_score(ProtocolFamily entry_family, ProtocolFamily query_family) {
    if (query_family == ProtocolFamily::Unknown) {
        return 0.0;
    }
    if (entry_family == query_family) {
        return 0.20;
    }
    if ((entry_family == ProtocolFamily::DVBS || entry_family == ProtocolFamily::DVBS2 || entry_family == ProtocolFamily::DVBS2X) &&
        (query_family == ProtocolFamily::DVBS || query_family == ProtocolFamily::DVBS2 || query_family == ProtocolFamily::DVBS2X)) {
        return 0.12;
    }
    if ((entry_family == ProtocolFamily::TTandC && query_family == ProtocolFamily::CCSDS) ||
        (entry_family == ProtocolFamily::CCSDS && query_family == ProtocolFamily::TTandC)) {
        return 0.08;
    }
    if ((entry_family == ProtocolFamily::BroadbandVSAT && query_family == ProtocolFamily::OFDMBroadband) ||
        (entry_family == ProtocolFamily::OFDMBroadband && query_family == ProtocolFamily::BroadbandVSAT)) {
        return 0.06;
    }
    if (entry_family == ProtocolFamily::GenericSatcom || query_family == ProtocolFamily::GenericSatcom) {
        return 0.04;
    }
    return 0.0;
}

double modulation_score(const CatalogEntry& entry, const SignalCatalogQuery& query) {
    switch (entry.family_hint) {
    case ProtocolFamily::DVBS:
    case ProtocolFamily::DVBS2:
    case ProtocolFamily::DVBS2X:
        if (query.modulation_type == ModulationType::QPSK ||
            query.modulation_type == ModulationType::PSK8 ||
            query.modulation_type == ModulationType::APSK16 ||
            query.modulation_type == ModulationType::APSK32) {
            return 0.12;
        }
        return 0.0;
    case ProtocolFamily::BroadbandVSAT:
        if (query.modulation_type == ModulationType::QAM16 ||
            query.modulation_type == ModulationType::QAM64) {
            return 0.12;
        }
        if (query.modulation_type == ModulationType::QPSK ||
            query.modulation_type == ModulationType::APSK16) {
            return 0.05;
        }
        return 0.0;
    case ProtocolFamily::TTandC:
    case ProtocolFamily::CCSDS:
        if (query.modulation_type == ModulationType::BPSK ||
            query.modulation_type == ModulationType::QPSK) {
            return 0.12;
        }
        return 0.0;
    case ProtocolFamily::OFDMBroadband:
        if (query.protocol_family == ProtocolFamily::OFDMBroadband) {
            return 0.12;
        }
        if (query.modulation_type == ModulationType::QAM16 ||
            query.modulation_type == ModulationType::QAM64) {
            return 0.05;
        }
        return 0.0;
    case ProtocolFamily::NavigationSpreadSpectrum:
        if (query.modulation_type == ModulationType::Unknown) {
            return 0.06;
        }
        return 0.02;
    case ProtocolFamily::GenericSatcom:
        return query.modulation_type == ModulationType::Unknown ? 0.0 : 0.03;
    default:
        return 0.0;
    }
}

double range_metric(double value, double min_value, double max_value) {
    if (value <= 0.0 || min_value <= 0.0 || max_value <= 0.0) {
        return 0.0;
    }
    if (value >= min_value && value <= max_value) {
        return 0.06;
    }
    return -0.03;
}

SignalCatalogMatch to_match(const CatalogEntry& entry, double confidence) {
    SignalCatalogMatch match;
    match.system_name = entry.system_name;
    match.band_name = entry.band_name;
    match.family_hint = entry.family_hint;
    match.downlink_start_hz = entry.downlink_start_hz;
    match.downlink_end_hz = entry.downlink_end_hz;
    match.confidence = clamp01(confidence);
    match.modulation_hint = entry.modulation_hint;
    match.polarization = entry.polarization;
    match.application = entry.application;
    match.notes = entry.notes;
    return match;
}

}  // namespace

std::vector<SignalCatalogMatch> match_signal_catalog(
    const SignalCatalogQuery& query,
    std::size_t max_matches) {
    std::vector<SignalCatalogMatch> matches;

    for (const CatalogEntry& entry : kCatalogEntries) {
        const double freq = frequency_score(entry, query.center_frequency_hz);
        if (freq <= 0.0) {
            continue;
        }

        double confidence = freq;
        confidence += family_score(entry.family_hint, query.protocol_family);
        confidence += modulation_score(entry, query);
        confidence += range_metric(query.bandwidth_hz, entry.min_bandwidth_hz, entry.max_bandwidth_hz);
        confidence += range_metric(query.symbol_rate_bps, entry.min_symbol_rate_bps, entry.max_symbol_rate_bps);

        if (confidence <= 0.0) {
            continue;
        }

        matches.push_back(to_match(entry, confidence));
    }

    std::sort(
        matches.begin(),
        matches.end(),
        [](const SignalCatalogMatch& lhs, const SignalCatalogMatch& rhs) {
            if (lhs.confidence == rhs.confidence) {
                return lhs.system_name < rhs.system_name;
            }
            return lhs.confidence > rhs.confidence;
        });

    if (matches.size() > max_matches) {
        matches.resize(max_matches);
    }

    return matches;
}

}  // namespace vsat
