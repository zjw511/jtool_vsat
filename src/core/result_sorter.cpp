#include "vsat/core/result_sorter.h"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace vsat {
namespace {

double clamp01(double value) {
    return std::clamp(value, 0.0, 1.0);
}

std::string field_value(const std::vector<ProtocolField>& fields, const std::string& name) {
    for (const auto& field : fields) {
        if (field.name == name) {
            return field.value;
        }
    }
    return "";
}

std::string merged_field_value(const TargetReport& report, const std::string& name) {
    std::string value = field_value(report.frame_parse.fields, name);
    if (!value.empty()) {
        return value;
    }
    value = field_value(report.protocol.parsed_fields, name);
    if (!value.empty()) {
        return value;
    }
    return field_value(report.protocol.summary_fields, name);
}

std::string tokenized(std::string value) {
    std::string out;
    out.reserve(value.size());
    bool last_underscore = false;
    for (char ch : value) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch)) {
            out.push_back(ch);
            last_underscore = false;
        } else if (!last_underscore) {
            out.push_back('_');
            last_underscore = true;
        }
    }
    while (!out.empty() && out.front() == '_') {
        out.erase(out.begin());
    }
    while (!out.empty() && out.back() == '_') {
        out.pop_back();
    }
    return out;
}

std::string join_segments(const std::vector<std::string>& segments) {
    std::string out;
    bool first = true;
    for (const auto& segment : segments) {
        if (segment.empty()) {
            continue;
        }
        if (!first) {
            out.push_back('_');
        }
        out += segment;
        first = false;
    }
    return out;
}

std::string navigation_constellation_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "navigation_constellation");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "navigation_constellation_hint");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "navigation_system_hint");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "signal_system_hint");
}

std::string navigation_band_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "navigation_band");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "navigation_catalog_band_family");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "navigation_band_hint");
}

std::string navigation_state_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "acquisition_state");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "acquisition_stage");
}

std::string navigation_readiness_hint(const TargetReport& report) {
    const std::string state = navigation_state_hint(report);
    if (state == "code_phase_ready") {
        return "tracking_ready";
    }
    if (report.frame_sync.ready_for_decode || report.frame_parse.success) {
        return "sync_ready";
    }
    return "search_pending";
}

std::string navigation_top_prn_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "top_prn_candidate");
    if (!value.empty() && value != "Unknown") {
        return value;
    }
    return merged_field_value(report, "prn_search_set");
}

std::string navigation_capture_result_state_hint(const TargetReport& report) {
    return merged_field_value(report, "capture_result_state");
}

std::string navigation_tracking_handoff_state_hint(const TargetReport& report) {
    return merged_field_value(report, "tracking_handoff_state");
}

std::string ofdm_provider_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "ofdm_network_hint");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "ofdm_system_hint");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "signal_system_hint");
}

std::string ofdm_band_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "ofdm_catalog_band_family");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "spectrum_zone_hint");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "signal_band");
}

std::string ofdm_state_hint(const TargetReport& report) {
    std::string value = merged_field_value(report, "grid_entry_hint");
    if (!value.empty()) {
        return value;
    }
    value = merged_field_value(report, "matched_pattern");
    if (!value.empty()) {
        return value;
    }
    return merged_field_value(report, "handoff_profile");
}

std::string ofdm_readiness_hint(const TargetReport& report) {
    if (report.frame_parse.success) {
        return "grid_locked";
    }
    if (report.frame_sync.ready_for_decode) {
        return "grid_candidate_ready";
    }
    return "grid_search_pending";
}

double average_field_confidence(const std::vector<ProtocolField>& fields) {
    if (fields.empty()) {
        return 0.0;
    }

    double sum = 0.0;
    for (const auto& field : fields) {
        sum += clamp01(field.confidence);
    }
    return sum / static_cast<double>(fields.size());
}

bool is_public_standard_family(ProtocolFamily family) {
    return family == ProtocolFamily::DVBS ||
           family == ProtocolFamily::DVBS2 ||
           family == ProtocolFamily::DVBS2X ||
           family == ProtocolFamily::CCSDS ||
           family == ProtocolFamily::TTandC ||
           family == ProtocolFamily::NavigationSpreadSpectrum;
}

bool is_public_standard_path(DecodePathType path) {
    return path == DecodePathType::AISGMSK ||
           path == DecodePathType::COSPASSARSATBurst ||
           path == DecodePathType::DVBS2BasebandFrame ||
           path == DecodePathType::CCSDSTransferFrame ||
           path == DecodePathType::TTandCBurst ||
           path == DecodePathType::NavigationSpreadAcquisition;
}

double best_signal_confidence(const TargetReport& report) {
    if (report.protocol.recommended_signal_match_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_signal_match_index) <
            report.protocol.signal_matches.size()) {
        return report.protocol.signal_matches[static_cast<std::size_t>(
                   report.protocol.recommended_signal_match_index)]
            .confidence;
    }
    return 0.0;
}

std::string best_signal_name(const TargetReport& report) {
    if (report.protocol.recommended_signal_match_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_signal_match_index) <
            report.protocol.signal_matches.size()) {
        return report.protocol.signal_matches[static_cast<std::size_t>(
                   report.protocol.recommended_signal_match_index)]
            .system_name;
    }
    return "Unknown";
}

std::string best_waveform_name(const TargetReport& report) {
    if (report.protocol.recommended_waveform_candidate_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_waveform_candidate_index) <
            report.protocol.waveform_candidates.size()) {
        return to_string(report.protocol.waveform_candidates[static_cast<std::size_t>(
            report.protocol.recommended_waveform_candidate_index)]
                             .type);
    }
    return "Unknown";
}

std::string best_decode_name(const TargetReport& report) {
    if (report.frame_parse.success) {
        return to_string(report.frame_parse.path);
    }
    if (report.frame_sync.recommended_match_index >= 0 &&
        static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
            report.frame_sync.matches.size()) {
        return to_string(report.frame_sync.matches[static_cast<std::size_t>(
            report.frame_sync.recommended_match_index)]
                             .decode_path);
    }
    if (report.protocol.recommended_decode_plan_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_decode_plan_index) <
            report.protocol.decode_plans.size()) {
        return to_string(report.protocol.decode_plans[static_cast<std::size_t>(
            report.protocol.recommended_decode_plan_index)]
                             .path);
    }
    return "Unknown";
}

DecodePathType best_decode_path(const TargetReport& report) {
    if (report.frame_parse.success) {
        return report.frame_parse.path;
    }
    if (report.frame_sync.recommended_match_index >= 0 &&
        static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
            report.frame_sync.matches.size()) {
        return report.frame_sync.matches[static_cast<std::size_t>(
            report.frame_sync.recommended_match_index)]
            .decode_path;
    }
    if (report.protocol.recommended_decode_plan_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_decode_plan_index) <
            report.protocol.decode_plans.size()) {
        return report.protocol.decode_plans[static_cast<std::size_t>(
            report.protocol.recommended_decode_plan_index)]
            .path;
    }
    return DecodePathType::Unknown;
}

double best_frame_sync_confidence(const TargetReport& report) {
    if (report.frame_sync.recommended_match_index >= 0 &&
        static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
            report.frame_sync.matches.size()) {
        return report.frame_sync.matches[static_cast<std::size_t>(
                   report.frame_sync.recommended_match_index)]
            .confidence;
    }
    return 0.0;
}

std::string decode_specific_label(const TargetReport& report) {
    const DecodePathType path = best_decode_path(report);
    if (path == DecodePathType::AISGMSK) {
        const std::string mmsi = field_value(report.frame_parse.fields, "mmsi");
        if (!mmsi.empty()) {
            return "AIS_MMSI_" + mmsi;
        }
    }

    if (path == DecodePathType::CCSDSTransferFrame) {
        const std::string spacecraft_id = field_value(report.frame_parse.fields, "spacecraft_id");
        const std::string vcid = field_value(report.frame_parse.fields, "virtual_channel_id");
        if (!spacecraft_id.empty() && !vcid.empty()) {
            return "CCSDS_SC" + spacecraft_id + "_VC" + vcid;
        }
        if (!spacecraft_id.empty()) {
            return "CCSDS_SC" + spacecraft_id;
        }
    }

    if (path == DecodePathType::TTandCBurst) {
        const std::string command_word = field_value(report.frame_parse.fields, "command_word");
        const std::string sequence = field_value(report.frame_parse.fields, "sequence_counter");
        if (!command_word.empty() && !sequence.empty()) {
            return "TTC_CMD_" + command_word + "_SEQ_" + sequence;
        }
        if (!command_word.empty()) {
            return "TTC_CMD_" + command_word;
        }
    }

    if (path == DecodePathType::DVBS2BasebandFrame) {
        const std::string format = field_value(report.frame_parse.fields, "matype1_stream_format");
        const std::string dfl = field_value(report.frame_parse.fields, "dfl_bits");
        if (!format.empty() && !dfl.empty()) {
            return "DVB_" + format + "_DFL" + dfl;
        }
        if (!format.empty()) {
            return "DVB_" + format;
        }
    }

    if (path == DecodePathType::COSPASSARSATBurst) {
        const std::string fragment = field_value(report.frame_parse.fields, "burst_fragment_hex");
        if (!fragment.empty()) {
            return "COSPAS_" + fragment;
        }
        return "COSPAS_BURST";
    }

    if (path == DecodePathType::OFDMBroadbandGrid) {
        const std::string provider = tokenized(ofdm_provider_hint(report));
        const std::string band = tokenized(ofdm_band_hint(report));
        const std::string state = tokenized(ofdm_state_hint(report));
        const std::string readiness = tokenized(ofdm_readiness_hint(report));
        const std::string sample = merged_field_value(report, "ofdm_symbol_start_sample");
        if (!provider.empty() && !band.empty() && !state.empty()) {
            return "OFDM_" + provider + "_" + band + "_" + state + "_" + readiness;
        }
        if (!provider.empty() && !sample.empty()) {
            return "OFDM_" + provider + "_S" + sample + "_" + readiness;
        }
        if (!sample.empty()) {
            return "OFDM_S" + sample + "_" + readiness;
        }
        return "OFDM_GRID_" + readiness;
    }

    if (path == DecodePathType::NavigationSpreadAcquisition) {
        const std::string prn = tokenized(navigation_top_prn_hint(report));
        const std::string constellation = tokenized(navigation_constellation_hint(report));
        const std::string band = tokenized(navigation_band_hint(report));
        const std::string capture_state = tokenized(navigation_capture_result_state_hint(report));
        const std::string tracking_state = tokenized(navigation_tracking_handoff_state_hint(report));
        const std::string state = tokenized(navigation_state_hint(report));
        const std::string readiness = tokenized(navigation_readiness_hint(report));
        const std::vector<std::string> segments = {
            prn,
            constellation,
            band,
            capture_state,
            tracking_state,
            state,
            readiness,
        };
        const std::string label_body = join_segments(segments);
        if (!label_body.empty()) {
            return "NAV_" + label_body;
        }
        const std::string fallback_readiness = readiness.empty() ? "unknown" : readiness;
        return "NAV_ACQ_" + fallback_readiness;
    }

    if (path == DecodePathType::AnalogNarrowbandMonitor) {
        const std::string mode = field_value(report.frame_parse.fields, "monitor_state");
        const std::string center = field_value(report.frame_parse.fields, "carrier_center_mhz");
        if (!mode.empty() && !center.empty()) {
            return "ANALOG_" + mode + "_" + center + "MHz";
        }
        if (!mode.empty()) {
            return "ANALOG_" + mode;
        }
        return "ANALOG_MON";
    }

    return "";
}

std::string decorated_protocol_family(const TargetReport& report, DecodePathType path) {
    std::string family = to_string(report.protocol.family);
    if (path == DecodePathType::NavigationSpreadAcquisition) {
        const std::string constellation = tokenized(navigation_constellation_hint(report));
        const std::string band = tokenized(navigation_band_hint(report));
        if (!constellation.empty() && !band.empty()) {
            return family + "[" + constellation + "_" + band + "]";
        }
        if (!constellation.empty()) {
            return family + "[" + constellation + "]";
        }
        return family;
    }

    if (path == DecodePathType::OFDMBroadbandGrid) {
        const std::string provider = tokenized(ofdm_provider_hint(report));
        const std::string band = tokenized(ofdm_band_hint(report));
        if (!provider.empty() && !band.empty()) {
            return family + "[" + provider + "_" + band + "]";
        }
        if (!provider.empty()) {
            return family + "[" + provider + "]";
        }
        return family;
    }

    return family;
}

std::string decorated_decode_path(const TargetReport& report, DecodePathType path) {
    std::string decode = best_decode_name(report);
    if (path == DecodePathType::NavigationSpreadAcquisition) {
        const std::string capture_state = tokenized(navigation_capture_result_state_hint(report));
        const std::string tracking_state = tokenized(navigation_tracking_handoff_state_hint(report));
        const std::string state = tokenized(navigation_state_hint(report));
        const std::string readiness = tokenized(navigation_readiness_hint(report));
        const std::vector<std::string> segments = {
            capture_state,
            tracking_state,
            state,
            readiness,
        };
        const std::string joined = join_segments(segments);
        if (!joined.empty()) {
            return decode + "[" + joined + "]";
        }
        return decode;
    }

    if (path == DecodePathType::OFDMBroadbandGrid) {
        const std::string state = tokenized(ofdm_state_hint(report));
        const std::string readiness = tokenized(ofdm_readiness_hint(report));
        if (!state.empty()) {
            return decode + "[" + state + "_" + readiness + "]";
        }
        return decode + "[" + readiness + "]";
    }

    return decode;
}

std::string decode_rationale(const TargetReport& report, DecodePathType path) {
    if (path == DecodePathType::NavigationSpreadAcquisition) {
        const std::string top_prn = navigation_top_prn_hint(report);
        const std::string capture_state = navigation_capture_result_state_hint(report);
        const std::string tracking_state = navigation_tracking_handoff_state_hint(report);
        const std::string constellation = navigation_constellation_hint(report);
        const std::string band = navigation_band_hint(report);
        const std::string state = navigation_state_hint(report);
        const std::string readiness = navigation_readiness_hint(report);
        std::ostringstream stream;
        stream << "Navigation context: top_prn_candidate="
               << (top_prn.empty() ? "Unknown" : top_prn)
               << ", capture_result_state="
               << (capture_state.empty() ? "Unknown" : capture_state)
               << ", tracking_handoff_state="
               << (tracking_state.empty() ? "Unknown" : tracking_state)
               << ", constellation="
               << (constellation.empty() ? "Unknown" : constellation)
               << ", band="
               << (band.empty() ? "Unknown" : band)
               << ", state="
               << (state.empty() ? "Unknown" : state)
               << ", readiness="
               << (readiness.empty() ? "Unknown" : readiness)
               << ".";
        return stream.str();
    }

    if (path == DecodePathType::OFDMBroadbandGrid) {
        const std::string provider = ofdm_provider_hint(report);
        const std::string band = ofdm_band_hint(report);
        const std::string state = ofdm_state_hint(report);
        const std::string readiness = ofdm_readiness_hint(report);
        std::ostringstream stream;
        stream << "OFDM broadband context: provider="
               << (provider.empty() ? "Unknown" : provider)
               << ", band="
               << (band.empty() ? "Unknown" : band)
               << ", state="
               << (state.empty() ? "Unknown" : state)
               << ", readiness="
               << readiness
               << ".";
        return stream.str();
    }

    return "";
}

std::string primary_label(const TargetReport& report) {
    const std::string decode_label = decode_specific_label(report);
    if (!decode_label.empty()) {
        return decode_label;
    }

    const std::string system = best_signal_name(report);
    if (system != "Unknown") {
        return system;
    }

    if (!report.protocol.protocol_name.empty()) {
        return report.protocol.protocol_name;
    }

    const DecodePathType path = best_decode_path(report);
    if (path != DecodePathType::Unknown) {
        return to_string(path);
    }
    return to_string(report.classification.type);
}

std::string make_group_note(const SortedSignalResult& result) {
    std::ostringstream stream;
    stream << "group="
           << result.protocol_family << "/"
           << result.waveform << "/"
           << result.decode_path;
    return stream.str();
}

}  // namespace

SortedSignalResult ResultSorter::classify(const TargetReport& report) const {
    SortedSignalResult result;
    result.sorter_name = "result_sorter_v2";
    const DecodePathType selected_decode_path = best_decode_path(report);
    result.signal_system = best_signal_name(report);
    result.protocol_family = decorated_protocol_family(report, selected_decode_path);
    result.waveform = best_waveform_name(report);
    result.decode_path = decorated_decode_path(report, selected_decode_path);
    result.primary_label = primary_label(report);
    result.public_standard =
        is_public_standard_family(report.protocol.family) ||
        is_public_standard_path(report.frame_parse.path) ||
        is_public_standard_path(selected_decode_path);

    const double signal_confidence = best_signal_confidence(report);
    const double sync_confidence = best_frame_sync_confidence(report);
    const double parse_field_confidence = average_field_confidence(report.frame_parse.fields);
    const double wave_confidence =
        (report.protocol.recommended_waveform_candidate_index >= 0 &&
         static_cast<std::size_t>(report.protocol.recommended_waveform_candidate_index) <
             report.protocol.waveform_candidates.size())
            ? clamp01(report.protocol.waveform_candidates[static_cast<std::size_t>(
                  report.protocol.recommended_waveform_candidate_index)]
                          .confidence)
            : 0.0;
    double confidence =
        0.12 * clamp01(report.classification.confidence) +
        0.22 * clamp01(report.protocol.confidence) +
        0.16 * clamp01(signal_confidence) +
        0.12 * wave_confidence +
        0.16 * clamp01(sync_confidence) +
        0.14 * clamp01(report.demodulation.quality_score) +
        0.08 * clamp01(parse_field_confidence);

    if (report.frame_parse.success) {
        result.success = true;
        result.bucket = SortBucketType::ParsedFrame;
        result.priority = result.public_standard ? 5 : 4;
        result.parse_stage = "FrameParsed";
        confidence += result.public_standard ? 0.22 : 0.16;
        result.note =
            result.public_standard
                ? "Target reached structured frame parsing on a public-standard path."
                : "Target reached structured parsing on a heuristic or proprietary path.";
    } else if (report.frame_sync.ready_for_decode) {
        result.success = true;
        result.bucket = SortBucketType::FrameSynchronized;
        result.priority = result.public_standard ? 4 : 3;
        result.parse_stage = "FrameSynchronized";
        confidence += result.public_standard ? 0.14 : 0.10;
        result.note = "Target reached frame synchronization and is ready for deeper parser stages.";
    } else if (report.protocol.success) {
        result.success = true;
        result.bucket = SortBucketType::ProtocolMatched;
        result.priority = 2;
        result.parse_stage = "ProtocolMatched";
        confidence += 0.06;
        result.note = "Target was sorted to a protocol family and decode path, but not yet frame-synchronized.";
    } else if (!report.protocol.signal_matches.empty()) {
        result.success = true;
        result.bucket = SortBucketType::CatalogMatched;
        result.priority = 1;
        result.parse_stage = "CatalogMatched";
        result.note = "Target was sorted by signal catalog affinity, but lacks protocol/frame parsing.";
    } else {
        result.bucket = SortBucketType::CarrierOnly;
        result.priority = 0;
        result.parse_stage = "CarrierOnly";
        result.note = "Only carrier-level detection is currently available for this target.";
    }

    const std::string enriched_decode_rationale = decode_rationale(report, selected_decode_path);
    if (!enriched_decode_rationale.empty()) {
        result.note += " " + enriched_decode_rationale;
    }
    result.confidence = clamp01(confidence);
    result.note += " " + make_group_note(result) + ".";
    return result;
}

}  // namespace vsat
