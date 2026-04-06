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

std::string decoder_plugin_key(const TargetReport& report) {
    return merged_field_value(report, "decoder_plugin_key");
}

std::string decoder_plugin_stage(const TargetReport& report) {
    return merged_field_value(report, "decoder_plugin_stage");
}

std::string decoder_plugin_family(const TargetReport& report) {
    return merged_field_value(report, "decoder_plugin_family");
}

bool decoder_plugin_ready(const TargetReport& report) {
    return !decoder_plugin_key(report).empty();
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

const SortBucketType deep_decoded_bucket = SortBucketType::DeepDecoded;

bool truthy_flag(const std::string& value) {
    if (value.empty()) {
        return false;
    }
    std::string normalized;
    normalized.reserve(value.size());
    for (char ch : value) {
        normalized.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return normalized == "true" || normalized == "ready" || normalized == "yes" ||
           normalized == "1" || normalized == "ok" || normalized == "on" ||
           normalized == "complete" || normalized == "done";
}

std::string deep_decode_stage_value(const TargetReport& report) {
    const std::string stage = field_value(report.frame_parse.fields, "deep_decode_stage");
    if (!stage.empty()) {
        return stage;
    }
    return field_value(report.frame_parse.fields, "deep_decode_status");
}

std::string deep_decode_context(const TargetReport& report) {
    std::vector<std::string> segments;
    auto append = [&](const char* key, const std::string& value) {
        if (!value.empty()) {
            segments.push_back(std::string(key) + "=" + value);
        }
    };
    append("deep_decode_stage", field_value(report.frame_parse.fields, "deep_decode_stage"));
    append("deep_decode_status", field_value(report.frame_parse.fields, "deep_decode_status"));
    append("deep_decode_scope", field_value(report.frame_parse.fields, "deep_decode_scope"));
    const std::string plugin_ready = field_value(report.frame_parse.fields, "plugin_decode_ready");
    if (!plugin_ready.empty()) {
        segments.push_back("plugin_decode_ready=" +
                           std::string(truthy_flag(plugin_ready) ? "true" : plugin_ready));
    }
    const std::string contract_ready = field_value(report.frame_parse.fields, "l4_contract_ready");
    if (!contract_ready.empty()) {
        segments.push_back("l4_contract_ready=" +
                           std::string(truthy_flag(contract_ready) ? "true" : contract_ready));
    }
    if (segments.empty()) {
        return "";
    }
    std::ostringstream stream;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        if (i > 0) {
            stream << ", ";
        }
        stream << segments[i];
    }
    return stream.str();
}

std::string deep_decode_parse_stage_label(const TargetReport& report, bool is_public) {
    const std::string stage = deep_decode_stage_value(report);
    if (!stage.empty()) {
        return stage;
    }
    if (truthy_flag(field_value(report.frame_parse.fields, "plugin_decode_ready"))) {
        return "PluginDecoded";
    }
    if (truthy_flag(field_value(report.frame_parse.fields, "l4_contract_ready"))) {
        return "DeepDecoded";
    }
    return is_public ? "DeepDecoded" : "PluginDecoded";
}

bool has_deep_decode_indicator(const TargetReport& report) {
    if (truthy_flag(field_value(report.frame_parse.fields, "plugin_decode_ready")) ||
        truthy_flag(field_value(report.frame_parse.fields, "l4_contract_ready"))) {
        return true;
    }
    if (!deep_decode_stage_value(report).empty() &&
        field_value(report.frame_parse.fields, "plugin_decode_ready").empty() &&
        field_value(report.frame_parse.fields, "l4_contract_ready").empty()) {
        return true;
    }
    return false;
}

void append_deep_decode_label_segments(std::vector<std::string>& parts,
                                       const TargetReport& report) {
    const std::string stage_segment = tokenized(deep_decode_stage_value(report));
    if (!stage_segment.empty()) {
        parts.push_back(stage_segment);
    }
    const std::string status_token = tokenized(field_value(report.frame_parse.fields, "deep_decode_status"));
    if (!status_token.empty() && status_token != stage_segment) {
        parts.push_back(status_token);
    }
    const std::string scope_token = tokenized(field_value(report.frame_parse.fields, "deep_decode_scope"));
    if (!scope_token.empty()) {
        parts.push_back(scope_token);
    }
}

const FrameSyncMatch* find_frame_sync_match(const TargetReport& report, DecodePathType path) {
    for (const auto& match : report.frame_sync.matches) {
        if (match.decode_path == path) {
            return &match;
        }
    }
    return nullptr;
}

std::string ais_message_label_hint(const TargetReport& report) {
    const std::string profile = tokenized(field_value(report.frame_parse.fields, "message_profile"));
    const std::string message_type = field_value(report.frame_parse.fields, "message_type");
    const std::string mmsi = field_value(report.frame_parse.fields, "mmsi");
    const std::string vessel_name = tokenized(field_value(report.frame_parse.fields, "vessel_name"));
    const std::string call_sign = tokenized(field_value(report.frame_parse.fields, "call_sign"));
    const std::string imo_number = field_value(report.frame_parse.fields, "imo_number");
    std::string navigation_status = tokenized(field_value(report.frame_parse.fields, "navigation_status_hint"));
    if (navigation_status.empty()) {
        navigation_status = tokenized(field_value(report.frame_parse.fields, "navigation_status"));
    }
    const std::string base = profile.empty() ? "AIS" : profile;
    if (!vessel_name.empty()) {
        std::vector<std::string> parts = {base, vessel_name};
        if (!mmsi.empty()) {
            parts.push_back("MMSI");
            parts.push_back(mmsi);
        }
        return join_segments(parts);
    }
    if (!call_sign.empty()) {
        std::vector<std::string> parts = {base, call_sign};
        if (!imo_number.empty() && imo_number != "0") {
            parts.push_back("IMO" + imo_number);
        }
        return join_segments(parts);
    }
    if (!imo_number.empty() && imo_number != "0") {
        return base + "_IMO" + imo_number;
    }
    if (!mmsi.empty()) {
        return base + "_MMSI_" + mmsi;
    }
    std::vector<std::string> parts;
    parts.push_back(base);
    if (!message_type.empty()) {
        parts.push_back("Type" + message_type);
    }
    if (!navigation_status.empty()) {
        parts.push_back(navigation_status);
    }
    append_deep_decode_label_segments(parts, report);
    const std::string label = join_segments(parts);
    return label.empty() ? "AIS" : label;
}

std::string ais_message_rationale(const TargetReport& report) {
    const std::string profile = field_value(report.frame_parse.fields, "message_profile");
    const std::string type = field_value(report.frame_parse.fields, "message_type");
    const std::string mmsi = field_value(report.frame_parse.fields, "mmsi");
    const std::string nav_status = field_value(report.frame_parse.fields, "navigation_status");
    const std::string nav_status_hint = field_value(report.frame_parse.fields, "navigation_status_hint");
    const std::string vessel_name = field_value(report.frame_parse.fields, "vessel_name");
    const std::string call_sign = field_value(report.frame_parse.fields, "call_sign");
    const std::string destination = field_value(report.frame_parse.fields, "destination");
    std::ostringstream stream;
    stream << "AIS context: profile=" << (profile.empty() ? "unknown" : profile)
           << ", message_type=" << (type.empty() ? "unknown" : type)
           << ", navigation_status=" << (nav_status.empty() ? "unknown" : nav_status)
           << ", navigation_status_hint=" << (nav_status_hint.empty() ? "unknown" : nav_status_hint);
    if (!mmsi.empty()) {
        stream << ", mmsi=" << mmsi;
    }
    if (!vessel_name.empty()) {
        stream << ", vessel_name=" << vessel_name;
    }
    if (!call_sign.empty()) {
        stream << ", call_sign=" << call_sign;
    }
    if (!destination.empty()) {
        stream << ", destination=" << destination;
    }
    const std::string deep_context = deep_decode_context(report);
    if (!deep_context.empty()) {
        stream << ". Deep decode context: " << deep_context << ".";
    } else {
        stream << ".";
    }
    return stream.str();
}

std::string ccsds_transfer_label_hint(const TargetReport& report) {
    const std::string spacecraft_id = field_value(report.frame_parse.fields, "spacecraft_id");
    const std::string vcid = field_value(report.frame_parse.fields, "virtual_channel_id");
    const std::string apid = field_value(report.frame_parse.fields, "packet_apid");
    const std::string frame_profile = tokenized(field_value(report.frame_parse.fields, "transfer_frame_profile"));
    const std::string frame_type = tokenized(field_value(report.frame_parse.fields, "packet_type_hint"));
    const std::string sequence = field_value(report.frame_parse.fields, "packet_sequence_count");
    std::vector<std::string> parts;
    parts.push_back("CCSDS");
    if (!frame_profile.empty()) {
        parts.push_back(frame_profile);
    }
    if (!spacecraft_id.empty()) {
        parts.push_back("SC" + spacecraft_id);
    }
    if (!vcid.empty()) {
        parts.push_back("VC" + vcid);
    }
    if (!apid.empty()) {
        parts.push_back("APID" + apid);
    }
    if (!frame_type.empty()) {
        parts.push_back("FT" + frame_type);
    }
    if (!sequence.empty()) {
        parts.push_back("SEQ" + sequence);
    }
    append_deep_decode_label_segments(parts, report);
    const std::string label = join_segments(parts);
    return label.empty() ? "CCSDS" : label;
}

std::string ccsds_transfer_rationale(const TargetReport& report) {
    const std::string spacecraft_id = field_value(report.frame_parse.fields, "spacecraft_id");
    const std::string vcid = field_value(report.frame_parse.fields, "virtual_channel_id");
    const std::string apid = field_value(report.frame_parse.fields, "packet_apid");
    const std::string frame_profile = field_value(report.frame_parse.fields, "transfer_frame_profile");
    const std::string frame_type = field_value(report.frame_parse.fields, "packet_type_hint");
    const std::string sequence = field_value(report.frame_parse.fields, "packet_sequence_count");
    const std::string packet_zone = field_value(report.frame_parse.fields, "packet_zone_status");
    const std::string payload_framing = field_value(report.frame_parse.fields, "payload_framing_hint");
    std::ostringstream stream;
    stream << "CCSDS context: frame_profile=" << (frame_profile.empty() ? "Unknown" : frame_profile)
           << ", spacecraft_id=" << (spacecraft_id.empty() ? "Unknown" : spacecraft_id)
           << ", vcid=" << (vcid.empty() ? "Unknown" : vcid)
           << ", apid=" << (apid.empty() ? "Unknown" : apid)
           << ", frame_type=" << (frame_type.empty() ? "Unknown" : frame_type)
           << ", sequence_count=" << (sequence.empty() ? "Unknown" : sequence)
           << ", packet_zone=" << (packet_zone.empty() ? "Unknown" : packet_zone)
           << ", payload_framing=" << (payload_framing.empty() ? "Unknown" : payload_framing)
           ;
    const std::string deep_context = deep_decode_context(report);
    if (!deep_context.empty()) {
        stream << ". Deep decode context: " << deep_context << ".";
    } else {
        stream << ".";
    }
    return stream.str();
}

std::string dvb_stream_label_hint(const TargetReport& report) {
    const std::string format = field_value(report.frame_parse.fields, "matype1_stream_format");
    const std::string dfl = field_value(report.frame_parse.fields, "dfl_bits");
    const std::string payload_next_stage = tokenized(field_value(report.frame_parse.fields, "payload_next_stage"));
    const std::string payload_fragment_status = tokenized(field_value(report.frame_parse.fields, "payload_fragment_status"));
    std::string payload_lock = tokenized(field_value(report.frame_parse.fields, "ts_sync_lock"));
    if (payload_lock.empty()) {
        payload_lock = tokenized(field_value(report.frame_parse.fields, "user_packet_sync_status"));
    }
    std::vector<std::string> parts;
    parts.push_back("DVB");
    if (!format.empty()) {
        parts.push_back(format);
    }
    if (!dfl.empty()) {
        parts.push_back("DFL" + dfl);
    }
    if (!payload_next_stage.empty()) {
        parts.push_back(payload_next_stage);
    }
    if (!payload_lock.empty()) {
        parts.push_back(payload_lock);
    }
    if (!payload_fragment_status.empty()) {
        parts.push_back(payload_fragment_status);
    }
    if (const FrameSyncMatch* match = find_frame_sync_match(report, DecodePathType::DVBS2BasebandFrame)) {
        if (!match->handoff_profile.empty()) {
            parts.push_back(tokenized(match->handoff_profile));
        }
    }
    append_deep_decode_label_segments(parts, report);
    const std::string label = join_segments(parts);
    return label.empty() ? "DVB" : label;
}

std::string dvb_stream_rationale(const TargetReport& report) {
    const std::string format = field_value(report.frame_parse.fields, "matype1_stream_format");
    const std::string dfl = field_value(report.frame_parse.fields, "dfl_bits");
    const std::string crc = field_value(report.frame_parse.fields, "bbheader_crc_valid");
    const std::string payload_next_stage = field_value(report.frame_parse.fields, "payload_next_stage");
    const std::string payload_status = field_value(report.frame_parse.fields, "payload_fragment_status");
    const std::string payload_lock =
        !field_value(report.frame_parse.fields, "ts_sync_lock").empty()
            ? field_value(report.frame_parse.fields, "ts_sync_lock")
            : field_value(report.frame_parse.fields, "user_packet_sync_status");
    std::ostringstream stream;
    stream << "DVB BBHEADER context: format=" << (format.empty() ? "Unknown" : format)
           << ", dfl_bits=" << (dfl.empty() ? "Unknown" : dfl)
           << ", crc_valid=" << (crc.empty() ? "unknown" : crc)
           << ", payload_next_stage=" << (payload_next_stage.empty() ? "Unknown" : payload_next_stage)
           << ", payload_status=" << (payload_status.empty() ? "Unknown" : payload_status)
           << ", payload_lock=" << (payload_lock.empty() ? "Unknown" : payload_lock);
    if (const FrameSyncMatch* match = find_frame_sync_match(report, DecodePathType::DVBS2BasebandFrame)) {
        stream << ", handoff_profile=" << (match->handoff_profile.empty() ? "none" : match->handoff_profile)
               << ", payload_bits=" << match->payload_bit_length;
    }
    const std::string deep_context = deep_decode_context(report);
    if (!deep_context.empty()) {
        stream << ". Deep decode context: " << deep_context << ".";
    } else {
        stream << ".";
    }
    return stream.str();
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
        return ais_message_label_hint(report);
    }

    if (path == DecodePathType::CCSDSTransferFrame) {
        return ccsds_transfer_label_hint(report);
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

    if (path == DecodePathType::PluginPayloadHandoff) {
        const std::string plugin_family = tokenized(field_value(report.frame_parse.fields, "plugin_family"));
        const std::string plugin_key = tokenized(field_value(report.frame_parse.fields, "plugin_key"));
        const std::string system = tokenized(best_signal_name(report));
        std::vector<std::string> parts = {"PLUGIN"};
        if (!system.empty() && !plugin_family.empty()) {
            parts.push_back(system);
            parts.push_back(plugin_family);
        } else if (!plugin_key.empty()) {
            parts.push_back(plugin_key);
        } else if (!plugin_family.empty()) {
            parts.push_back(plugin_family);
        } else {
            parts.push_back("ENTRY");
        }
        append_deep_decode_label_segments(parts, report);
        return join_segments(parts);
    }

    if (path == DecodePathType::DVBS2BasebandFrame) {
        return dvb_stream_label_hint(report);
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

    if (path == DecodePathType::PluginPayloadHandoff) {
        const std::string stage = tokenized(field_value(report.frame_parse.fields, "plugin_stage"));
        if (!stage.empty()) {
            return decode + "[" + stage + "]";
        }
    }

    return decode;
}

std::string decode_rationale(const TargetReport& report, DecodePathType path) {
    if (path == DecodePathType::AISGMSK) {
        return ais_message_rationale(report);
    }

    if (path == DecodePathType::CCSDSTransferFrame) {
        return ccsds_transfer_rationale(report);
    }

    if (path == DecodePathType::DVBS2BasebandFrame) {
        return dvb_stream_rationale(report);
    }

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

    if (path == DecodePathType::PluginPayloadHandoff) {
        const std::string plugin_family = field_value(report.frame_parse.fields, "plugin_family");
        const std::string plugin_key = field_value(report.frame_parse.fields, "plugin_key");
        const std::string plugin_stage = field_value(report.frame_parse.fields, "plugin_stage");
        const std::string payload_state = field_value(report.frame_parse.fields, "payload_stage_state");
        const std::string system = best_signal_name(report);
        std::ostringstream stream;
        stream << "Plugin payload context: system="
               << (system.empty() ? "Unknown" : system)
               << ", family="
               << (plugin_family.empty() ? "Unknown" : plugin_family)
               << ", key="
               << (plugin_key.empty() ? "Unknown" : plugin_key)
               << ", stage="
               << (plugin_stage.empty() ? "Unknown" : plugin_stage)
               << ", payload_state="
               << (payload_state.empty() ? "Unknown" : payload_state)
               << ".";
        return stream.str();
    }

    return "";
}

std::string plugin_rationale(const TargetReport& report) {
    const std::string family = decoder_plugin_family(report);
    const std::string key = decoder_plugin_key(report);
    const std::string stage = decoder_plugin_stage(report);
    if (key.empty()) {
        return "";
    }
    std::ostringstream stream;
    stream << "Plugin handoff: family="
           << (family.empty() ? "Unknown" : family)
           << ", key=" << key
           << ", stage=" << (stage.empty() ? "Unknown" : stage)
           ;
    const std::string deep_context = deep_decode_context(report);
    if (!deep_context.empty()) {
        stream << " Deep decode context: " << deep_context << ".";
    } else {
        stream << ".";
    }
    return stream.str();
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
    const bool plugin_ready = decoder_plugin_ready(report);
    const bool deep_decode_ready = has_deep_decode_indicator(report);
    const std::string deep_parse_stage =
        deep_decode_parse_stage_label(report, result.public_standard);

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
        if (deep_decode_ready) {
            result.bucket = deep_decoded_bucket;
            result.priority = result.public_standard ? 6 : 5;
            result.parse_stage = deep_parse_stage;
            confidence += result.public_standard ? 0.30 : 0.24;
            result.note = result.public_standard
                              ? "Target reached deep decode completion on a public-standard path."
                              : "Target reached deep decode completion inside a private plugin-managed path.";
            const std::string deep_context = deep_decode_context(report);
            if (!deep_context.empty()) {
                result.note += " Deep decode context: " + deep_context + ".";
            }
        } else {
            result.bucket = SortBucketType::ParsedFrame;
            result.priority = result.public_standard ? 5 : 4;
            result.parse_stage = (!result.public_standard && plugin_ready) ? "PluginReady" : "FrameParsed";
            confidence += result.public_standard ? 0.22 : 0.16;
            result.note =
                result.public_standard
                    ? "Target reached structured frame parsing on a public-standard path."
                    : (plugin_ready
                           ? "Target reached structured proprietary parsing and is ready for decoder plugin execution."
                           : "Target reached structured parsing on a heuristic or proprietary path.");
        }
    } else if (report.frame_sync.ready_for_decode) {
        result.success = true;
        result.bucket = SortBucketType::FrameSynchronized;
        result.priority = result.public_standard ? 4 : 3;
        result.parse_stage = (!result.public_standard && plugin_ready) ? "PluginPrimed" : "FrameSynchronized";
        confidence += result.public_standard ? 0.14 : 0.10;
        result.note =
            (!result.public_standard && plugin_ready)
                ? "Target reached frame synchronization on a proprietary path and is primed for plugin-aware parser stages."
                : "Target reached frame synchronization and is ready for deeper parser stages.";
    } else if (report.protocol.success) {
        result.success = true;
        result.bucket = SortBucketType::ProtocolMatched;
        result.priority = 2;
        result.parse_stage = (!result.public_standard && plugin_ready) ? "PluginEntry" : "ProtocolMatched";
        confidence += 0.06;
        result.note =
            (!result.public_standard && plugin_ready)
                ? "Target reached protocol-level proprietary plugin entry, but not yet frame-synchronized."
                : "Target was sorted to a protocol family and decode path, but not yet frame-synchronized.";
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
    const std::string enriched_plugin_rationale = plugin_rationale(report);
    if (!enriched_plugin_rationale.empty()) {
        result.note += " " + enriched_plugin_rationale;
    }
    result.confidence = clamp01(confidence);
    result.note += " " + make_group_note(result) + ".";
    return result;
}

}  // namespace vsat
