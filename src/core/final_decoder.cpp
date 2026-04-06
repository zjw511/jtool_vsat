#include "vsat/core/final_decoder.h"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace vsat {
namespace {

double clamp01(double value) {
    return std::clamp(value, 0.0, 1.0);
}

ProtocolField make_field(const std::string& name, const std::string& value, double confidence) {
    ProtocolField field;
    field.name = name;
    field.value = value;
    field.confidence = clamp01(confidence);
    return field;
}

std::string field_value(const std::vector<ProtocolField>& fields, const std::string& name) {
    for (const auto& field : fields) {
        if (field.name == name) {
            return field.value;
        }
    }
    return "";
}

const ProtocolField* find_field(const std::vector<ProtocolField>& fields, const std::string& name) {
    for (const auto& field : fields) {
        if (field.name == name) {
            return &field;
        }
    }
    return nullptr;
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

double average_field_confidence(const std::vector<ProtocolField>& fields) {
    if (fields.empty()) {
        return 0.0;
    }
    double total = 0.0;
    for (const auto& field : fields) {
        total += clamp01(field.confidence);
    }
    return total / static_cast<double>(fields.size());
}

bool truthy_flag(const std::string& value) {
    if (value.empty()) {
        return false;
    }
    std::string normalized;
    normalized.reserve(value.size());
    for (char ch : value) {
        normalized.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return normalized == "true" || normalized == "yes" || normalized == "ready" ||
           normalized == "1" || normalized == "ok" || normalized == "complete";
}

void append_selected_field(
    FinalDecodeResult& result,
    const std::vector<ProtocolField>& primary_fields,
    const TargetReport& report,
    const std::string& name,
    double fallback_confidence) {
    if (const ProtocolField* field = find_field(primary_fields, name)) {
        result.fields.push_back(*field);
        return;
    }
    const std::string value = merged_field_value(report, name);
    if (!value.empty()) {
        result.fields.push_back(make_field(name, value, fallback_confidence));
    }
}

void append_common_fields(FinalDecodeResult& result, const TargetReport& report) {
    append_selected_field(result, report.frame_parse.fields, report, "deep_decode_stage", 0.80);
    append_selected_field(result, report.frame_parse.fields, report, "deep_decode_scope", 0.76);
    append_selected_field(result, report.frame_parse.fields, report, "deep_decode_contract", 0.74);
    append_selected_field(result, report.frame_parse.fields, report, "l4_contract_ready", 0.82);
    append_selected_field(result, report.frame_parse.fields, report, "plugin_decode_ready", 0.78);
}

std::string default_route_key(const TargetReport& report) {
    const std::string key = merged_field_value(report, "decoder_plugin_key");
    if (!key.empty()) {
        return key;
    }
    if (!report.sorted.primary_label.empty()) {
        return report.sorted.primary_label;
    }
    if (!report.protocol.protocol_name.empty()) {
        return report.protocol.protocol_name;
    }
    return "Unknown";
}

std::string route_key_for_path(const TargetReport& report) {
    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK: {
        const std::string imo = merged_field_value(report, "imo_number");
        if (!imo.empty() && imo != "0") {
            return "IMO_" + imo;
        }
        const std::string mmsi = merged_field_value(report, "mmsi");
        if (!mmsi.empty()) {
            return "MMSI_" + mmsi;
        }
        return default_route_key(report);
    }
    case DecodePathType::CCSDSTransferFrame: {
        const std::string route = merged_field_value(report, "space_packet_route_key");
        if (!route.empty()) {
            return route;
        }
        return default_route_key(report);
    }
    case DecodePathType::DVBS2BasebandFrame: {
        const std::string table = merged_field_value(report, "mpeg_table_name");
        const std::string pid = merged_field_value(report, "ts_first_packet_pid");
        if (!table.empty() && !pid.empty()) {
            return table + "_PID_" + pid;
        }
        return default_route_key(report);
    }
    case DecodePathType::TTandCBurst: {
        const std::string route = merged_field_value(report, "service_route_key");
        if (!route.empty()) {
            return route;
        }
        return default_route_key(report);
    }
    case DecodePathType::COSPASSARSATBurst: {
        const std::string marker = merged_field_value(report, "sync_marker_pattern");
        if (!marker.empty()) {
            return marker;
        }
        return default_route_key(report);
    }
    case DecodePathType::NavigationSpreadAcquisition: {
        const std::string prn = merged_field_value(report, "top_prn_candidate");
        const std::string constellation = merged_field_value(report, "constellation_hint");
        if (!prn.empty() && !constellation.empty()) {
            return constellation + "_" + prn;
        }
        return default_route_key(report);
    }
    case DecodePathType::OFDMBroadbandGrid: {
        const std::string provider = merged_field_value(report, "provider_hint");
        const std::string cluster = merged_field_value(report, "network_cluster_hint");
        if (!provider.empty() && !cluster.empty()) {
            return provider + "_" + cluster;
        }
        return default_route_key(report);
    }
    case DecodePathType::AnalogNarrowbandMonitor: {
        const std::string system = merged_field_value(report, "signal_system_hint");
        const std::string mode = merged_field_value(report, "analog_mode_hint");
        if (!system.empty() && !mode.empty()) {
            return system + "_" + mode;
        }
        return default_route_key(report);
    }
    case DecodePathType::PluginPayloadHandoff:
        return default_route_key(report);
    default:
        return default_route_key(report);
    }
}

std::string result_type_for_path(DecodePathType path) {
    switch (path) {
    case DecodePathType::AISGMSK:
        return "AIS_Message";
    case DecodePathType::COSPASSARSATBurst:
        return "COSPAS_Burst";
    case DecodePathType::DVBS2BasebandFrame:
        return "DVB_BBFRAME";
    case DecodePathType::CCSDSTransferFrame:
        return "CCSDS_SpacePacket";
    case DecodePathType::TTandCBurst:
        return "TTandC_Command";
    case DecodePathType::PluginPayloadHandoff:
        return "Plugin_Task";
    case DecodePathType::OFDMBroadbandGrid:
        return "OFDM_Signaling";
    case DecodePathType::NavigationSpreadAcquisition:
        return "GNSS_Observables";
    case DecodePathType::AnalogNarrowbandMonitor:
        return "Analog_Monitor";
    default:
        return "Parsed_Result";
    }
}

void append_path_specific_fields(FinalDecodeResult& result, const TargetReport& report) {
    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK:
        append_selected_field(result, report.frame_parse.fields, report, "message_type", 0.84);
        append_selected_field(result, report.frame_parse.fields, report, "message_profile", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "mmsi", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "vessel_name", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "destination", 0.78);
        break;
    case DecodePathType::CCSDSTransferFrame:
        append_selected_field(result, report.frame_parse.fields, report, "space_packet_route_key", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "transfer_frame_profile", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "packet_apid", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "packet_sequence_count", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_preview_hex", 0.74);
        break;
    case DecodePathType::DVBS2BasebandFrame:
        append_selected_field(result, report.frame_parse.fields, report, "matype1_stream_format", 0.84);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_name", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "pat_program_map_pid_0", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pid", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "payload_preview_hex", 0.74);
        break;
    case DecodePathType::TTandCBurst:
        append_selected_field(result, report.frame_parse.fields, report, "service_route_key", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "command_word", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "service_type", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "payload_fragment_preview_hex", 0.74);
        break;
    case DecodePathType::COSPASSARSATBurst:
        append_selected_field(result, report.frame_parse.fields, report, "sync_marker_pattern", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "burst_word0_hex", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "burst_word1_hex", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "burst_fragment_hex", 0.74);
        break;
    case DecodePathType::NavigationSpreadAcquisition:
        append_selected_field(result, report.frame_parse.fields, report, "constellation_hint", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "top_prn_candidate", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "carrier_doppler_estimate_hz", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "code_phase_estimate_chips", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "measurement_products_ready", 0.76);
        break;
    case DecodePathType::OFDMBroadbandGrid:
        append_selected_field(result, report.frame_parse.fields, report, "provider_hint", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "network_cluster_hint", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "frame_entry_readiness", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "control_word0_hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "decoder_plugin_key", 0.76);
        break;
    case DecodePathType::AnalogNarrowbandMonitor:
        append_selected_field(result, report.frame_parse.fields, report, "analog_mode_hint", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "monitor_state", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "monitor_word0_hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "decoder_plugin_key", 0.76);
        break;
    case DecodePathType::PluginPayloadHandoff:
        append_selected_field(result, report.frame_parse.fields, report, "plugin_family", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "plugin_key", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "plugin_stage", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "access_pattern_hint", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "payload_fragment_preview_hex", 0.74);
        break;
    default:
        break;
    }
}

}  // namespace

FinalDecodeResult FinalDecoder::decode(const TargetReport& report) const {
    FinalDecodeResult result;
    const std::string deep_stage = merged_field_value(report, "deep_decode_stage");
    const std::string deep_contract = merged_field_value(report, "deep_decode_contract");
    const std::string plugin_key = merged_field_value(report, "decoder_plugin_key");
    const std::string plugin_contract = merged_field_value(report, "decoder_plugin_contract");
    const bool ready =
        truthy_flag(merged_field_value(report, "l4_contract_ready")) ||
        truthy_flag(merged_field_value(report, "plugin_decode_ready")) ||
        report.sorted.bucket == SortBucketType::DeepDecoded;

    if (report.frame_parse.success) {
        result.success = true;
        result.terminal = ready;
        result.plugin_backed = !plugin_key.empty();
        result.stage = !deep_stage.empty() ? deep_stage : (report.sorted.parse_stage.empty() ? "FrameParsed" : report.sorted.parse_stage);
        result.result_type = result_type_for_path(report.frame_parse.path);
        result.primary_label = report.sorted.primary_label.empty() ? result.result_type : report.sorted.primary_label;
        result.contract = !deep_contract.empty() ? deep_contract : plugin_contract;
        result.route_key = route_key_for_path(report);
        result.confidence = clamp01(0.60 * report.sorted.confidence + 0.40 * average_field_confidence(report.frame_parse.fields));
        append_common_fields(result, report);
        append_path_specific_fields(result, report);

        std::ostringstream note;
        note << "Assembled final decode result from "
             << (report.sorted.public_standard ? "public-standard" : "plugin-backed")
             << " path " << result.result_type
             << ", stage=" << result.stage
             << ", route_key=" << result.route_key;
        if (!result.contract.empty()) {
            note << ", contract=" << result.contract;
        }
        note << ".";
        result.note = note.str();
        return result;
    }

    if (report.protocol.success && !plugin_key.empty()) {
        result.success = true;
        result.terminal = false;
        result.plugin_backed = true;
        result.stage = report.sorted.parse_stage.empty() ? "PluginEntry" : report.sorted.parse_stage;
        result.result_type = "Plugin_Task";
        result.primary_label = report.sorted.primary_label.empty() ? plugin_key : report.sorted.primary_label;
        result.contract = plugin_contract;
        result.route_key = plugin_key;
        result.confidence = clamp01(0.55 * report.sorted.confidence + 0.45 * report.protocol.confidence);
        result.fields.push_back(make_field("decoder_plugin_family", merged_field_value(report, "decoder_plugin_family"), 0.78));
        result.fields.push_back(make_field("decoder_plugin_key", plugin_key, 0.82));
        append_selected_field(result, report.protocol.parsed_fields, report, "decoder_plugin_stage", 0.76);
        append_selected_field(result, report.protocol.parsed_fields, report, "decoder_plugin_contract", 0.74);
        append_selected_field(result, report.protocol.parsed_fields, report, "decoder_plugin_priority", 0.70);
        append_selected_field(result, report.protocol.parsed_fields, report, "service_domain_hint", 0.68);
        append_selected_field(result, report.protocol.parsed_fields, report, "service_hint", 0.66);
        result.note = "Prepared final plugin task from protocol-level handoff for proprietary/private follow-on decoding.";
        return result;
    }

    if (report.protocol.success) {
        result.success = true;
        result.terminal = false;
        result.plugin_backed = false;
        result.stage = report.sorted.parse_stage.empty() ? "ProtocolMatched" : report.sorted.parse_stage;
        result.result_type = "Protocol_Task";
        result.primary_label = report.protocol.protocol_name.empty() ? "Protocol_Task" : report.protocol.protocol_name;
        result.contract = "";
        result.route_key = default_route_key(report);
        result.confidence = clamp01(0.50 * report.sorted.confidence + 0.50 * report.protocol.confidence);
        append_selected_field(result, report.protocol.summary_fields, report, "decode_plan", 0.72);
        append_selected_field(result, report.protocol.summary_fields, report, "frame_sync_strategy", 0.70);
        append_selected_field(result, report.protocol.summary_fields, report, "signal_system", 0.74);
        result.note = "Prepared protocol-level final task; deeper frame decode is not yet available for this target.";
        return result;
    }

    result.note = "No final decode result is available for this target.";
    return result;
}

}  // namespace vsat
