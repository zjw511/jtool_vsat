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

std::string lowercase(std::string value) {
    for (char& ch : value) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return value;
}

bool contains_token_ci(const std::string& text, const std::string& token) {
    if (text.empty() || token.empty()) {
        return false;
    }
    return lowercase(text).find(lowercase(token)) != std::string::npos;
}

bool has_semantic_value(const std::string& value) {
    if (value.empty()) {
        return false;
    }
    const std::string normalized = lowercase(value);
    return normalized != "unknown" &&
           normalized != "not_available" &&
           normalized != "pending" &&
           normalized != "none";
}

bool usable_field_value(const TargetReport& report, const std::string& name) {
    return has_semantic_value(merged_field_value(report, name));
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
        const std::string message_type = merged_field_value(report, "message_type");
        const std::string aton_name = !merged_field_value(report, "aton_name_full").empty()
                                          ? merged_field_value(report, "aton_name_full")
                                          : merged_field_value(report, "aton_name");
        if (message_type == "21" && !aton_name.empty()) {
            return "ATON_" + aton_name;
        }
        const std::string static_part = merged_field_value(report, "static_report_part");
        const std::string vessel_name = merged_field_value(report, "vessel_name");
        if (message_type == "24" && !static_part.empty() && !vessel_name.empty()) {
            return "AIS24_" + static_part + "_" + vessel_name;
        }
        const std::string imo = merged_field_value(report, "imo_number");
        if (!imo.empty() && imo != "0") {
            return message_type.empty() ? ("IMO_" + imo) : ("IMO_" + imo + "_MSG_" + message_type);
        }
        const std::string mmsi = merged_field_value(report, "mmsi");
        if (!mmsi.empty()) {
            return message_type.empty() ? ("MMSI_" + mmsi) : ("MMSI_" + mmsi + "_MSG_" + message_type);
        }
        return default_route_key(report);
    }
    case DecodePathType::CCSDSTransferFrame: {
        const std::string packet_segment_role = merged_field_value(report, "packet_segment_role");
        const std::string packet_reassembly_route_key = merged_field_value(report, "packet_reassembly_route_key");
        if (!packet_reassembly_route_key.empty() && !packet_segment_role.empty() &&
            packet_segment_role != "unsegmented_packet") {
            return packet_reassembly_route_key;
        }
        const std::string route = merged_field_value(report, "space_packet_route_key");
        if (!route.empty()) {
            return route;
        }
        const std::string packet_body_route = merged_field_value(report, "packet_body_route_key");
        if (!packet_body_route.empty()) {
            return packet_body_route;
        }
        const std::string spacecraft = merged_field_value(report, "spacecraft_id");
        const std::string vcid = merged_field_value(report, "virtual_channel_id");
        const std::string aos_vcfc = merged_field_value(report, "aos_virtual_channel_frame_count");
        if (!spacecraft.empty() && !vcid.empty() && !aos_vcfc.empty()) {
            return "SC" + spacecraft + "_VC" + vcid + "_AOSVCFC_" + aos_vcfc;
        }
        const std::string apid = merged_field_value(report, "packet_apid");
        if (!spacecraft.empty() && !vcid.empty() && !apid.empty()) {
            return "SC" + spacecraft + "_VC" + vcid + "_APID" + apid;
        }
        return default_route_key(report);
    }
    case DecodePathType::DVBS2BasebandFrame: {
        const std::string nit_network_name = merged_field_value(report, "nit_network_name");
        if (!nit_network_name.empty()) {
            return "NIT_" + nit_network_name;
        }
        const std::string gse_reassembly_route_key = merged_field_value(report, "gse_reassembly_route_key");
        if (!gse_reassembly_route_key.empty() && usable_field_value(report, "gse_fragment_id_hex")) {
            return gse_reassembly_route_key;
        }
        const std::string gse_route_key = merged_field_value(report, "gse_route_key");
        if (!gse_route_key.empty()) {
            return gse_route_key;
        }
        const std::string sdt_service = merged_field_value(report, "sdt_service_id_0");
        const std::string sdt_service_name = merged_field_value(report, "sdt_service_name_0");
        const std::string sdt_tsid = merged_field_value(report, "sdt_transport_stream_id");
        if (!sdt_service_name.empty()) {
            return "SDT_" + sdt_service_name;
        }
        if (!sdt_tsid.empty() && !sdt_service.empty()) {
            return "SDT_TS_" + sdt_tsid + "_SVC_" + sdt_service;
        }
        const std::string nit_network = merged_field_value(report, "nit_network_id");
        const std::string nit_tsid = merged_field_value(report, "nit_transport_stream_id_0");
        if (!nit_network.empty() && !nit_tsid.empty()) {
            return "NIT_NET_" + nit_network + "_TS_" + nit_tsid;
        }
        const std::string gse_protocol = merged_field_value(report, "gse_protocol_type_name");
        const std::string gse_state = merged_field_value(report, "gse_packet_state");
        if (!gse_protocol.empty() && !gse_state.empty()) {
            return "GSE_" + gse_protocol + "_" + gse_state;
        }
        const std::string pmt_program = merged_field_value(report, "pmt_program_number");
        const std::string pmt_elementary_pid = merged_field_value(report, "pmt_elementary_pid_0");
        if (!pmt_program.empty() && !pmt_elementary_pid.empty()) {
            return "PMT_PRG_" + pmt_program + "_ESPID_" + pmt_elementary_pid;
        }
        const std::string tsid = merged_field_value(report, "pat_transport_stream_id");
        const std::string program = merged_field_value(report, "pat_program_number_0");
        const std::string pmt_pid = merged_field_value(report, "pat_program_map_pid_0");
        if (!tsid.empty() && !program.empty() && !pmt_pid.empty()) {
            return "TSID_" + tsid + "_PRG_" + program + "_PMT_" + pmt_pid;
        }
        const std::string ts_aggregate_route_key = merged_field_value(report, "ts_aggregate_route_key");
        if (!ts_aggregate_route_key.empty()) {
            return ts_aggregate_route_key;
        }
        const std::string table = merged_field_value(report, "mpeg_table_name");
        const std::string pid = merged_field_value(report, "ts_first_packet_pid");
        if (!table.empty() && !pid.empty()) {
            return table + "_PID_" + pid;
        }
        if (!pid.empty()) {
            return "TS_PID_" + pid;
        }
        return default_route_key(report);
    }
    case DecodePathType::TTandCBurst: {
        const std::string route = merged_field_value(report, "service_route_key");
        if (!route.empty()) {
            return route;
        }
        const std::string command_word = merged_field_value(report, "command_word");
        const std::string service_type = merged_field_value(report, "service_type");
        if (!command_word.empty() && !service_type.empty()) {
            return "CMD_" + command_word + "_SVC_" + service_type;
        }
        return default_route_key(report);
    }
    case DecodePathType::COSPASSARSATBurst: {
        const std::string beacon15 = merged_field_value(report, "beacon_identity_fragment_15hex");
        if (!beacon15.empty()) {
            return "COSPAS15_" + beacon15;
        }
        const std::string registry_key = merged_field_value(report, "beacon_registry_key");
        if (!registry_key.empty()) {
            return registry_key;
        }
        const std::string marker = merged_field_value(report, "sync_marker_pattern");
        const std::string word0 = merged_field_value(report, "burst_word0_hex");
        const std::string word1 = merged_field_value(report, "burst_word1_hex");
        if (!marker.empty() && !word0.empty() && !word1.empty()) {
            return marker + "_" + word0 + "_" + word1;
        }
        if (!marker.empty() && !word0.empty()) {
            return marker + "_" + word0;
        }
        if (!marker.empty()) {
            return marker;
        }
        return default_route_key(report);
    }
    case DecodePathType::NavigationSpreadAcquisition: {
        const std::string constellation = merged_field_value(report, "constellation_hint");
        const std::string prn = merged_field_value(report, "top_prn_candidate");
        const std::string subframe = merged_field_value(report, "gps_lnav_subframe_id");
        if (!prn.empty() && !constellation.empty() && !subframe.empty()) {
            return constellation + "_" + prn + "_SF" + subframe;
        }
        if (!prn.empty() && !constellation.empty()) {
            return constellation + "_" + prn;
        }
        const std::string prn_family = merged_field_value(report, "prn_family_hint");
        if (!constellation.empty() && !prn_family.empty()) {
            return constellation + "_" + prn_family;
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

std::string result_type_for_path(const TargetReport& report) {
    switch (report.frame_parse.path) {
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
        if (truthy_flag(merged_field_value(report, "gnss_pvt_valid"))) {
            return "GNSS_PVT";
        }
        if (truthy_flag(merged_field_value(report, "gps_navigation_message_complete")) ||
            truthy_flag(merged_field_value(report, "gps_ephemeris_ready"))) {
            return "GNSS_NavigationMessage";
        }
        return "GNSS_Observables";
    case DecodePathType::AnalogNarrowbandMonitor:
        return "Analog_Monitor";
    default:
        return "Parsed_Result";
    }
}

std::string default_contract_for_path(const TargetReport& report) {
    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK:
        return "ais_message_router_ready";
    case DecodePathType::COSPASSARSATBurst:
        return "cospas_beacon_payload_router_ready";
    case DecodePathType::DVBS2BasebandFrame:
        return "bbframe_payload_router_ready";
    case DecodePathType::CCSDSTransferFrame:
        return "ccsds_space_packet_router_ready";
    case DecodePathType::TTandCBurst:
        return "ttc_service_router_ready";
    case DecodePathType::NavigationSpreadAcquisition:
        if (truthy_flag(merged_field_value(report, "gnss_pvt_valid"))) {
            return "gnss_pvt_fix_ready";
        }
        if (truthy_flag(merged_field_value(report, "gps_navigation_message_complete")) ||
            truthy_flag(merged_field_value(report, "gps_ephemeris_ready"))) {
            return "gnss_satellite_state_ready";
        }
        return "gnss_tracking_loop_refine_handoff";
    default:
        return "";
    }
}

bool terminal_ready_for_path(const TargetReport& report, bool base_ready) {
    if (base_ready) {
        return true;
    }

    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK:
        return usable_field_value(report, "message_type") &&
               (truthy_flag(merged_field_value(report, "position_tuple_ready")) ||
                usable_field_value(report, "station_type") ||
                usable_field_value(report, "message_body_preview_hex") ||
                usable_field_value(report, "static_report_part"));
    case DecodePathType::CCSDSTransferFrame: {
        const bool aos_frame =
            merged_field_value(report, "transfer_frame_version") == "1" ||
            contains_token_ci(merged_field_value(report, "transfer_frame_profile"), "aos");
        if (aos_frame) {
            return usable_field_value(report, "aos_data_word0_hex") &&
                   truthy_flag(merged_field_value(report, "l4_contract_ready"));
        }
        const std::string packet_zone_status = lowercase(merged_field_value(report, "packet_zone_status"));
        return contains_token_ci(packet_zone_status, "parsed") ||
               contains_token_ci(packet_zone_status, "visible") ||
               usable_field_value(report, "packet_apid") ||
               usable_field_value(report, "space_packet_secondary_header_preview_hex");
    }
    case DecodePathType::DVBS2BasebandFrame: {
        const bool crc_ok = truthy_flag(merged_field_value(report, "bbheader_crc_valid"));
        const bool ts_ready =
            truthy_flag(merged_field_value(report, "ts_first_packet_sync_valid")) ||
            contains_token_ci(merged_field_value(report, "ts_sync_lock"), "locked");
        const bool psi_ready = usable_field_value(report, "mpeg_table_name") ||
                               usable_field_value(report, "pat_program_map_pid_0");
        const bool service_si_ready = usable_field_value(report, "sdt_service_id_0") ||
                                      usable_field_value(report, "nit_network_id");
        const bool generic_ready = contains_token_ci(merged_field_value(report, "user_packet_sync_status"), "visible");
        const bool gse_ready = usable_field_value(report, "gse_packet_state") ||
                               usable_field_value(report, "gse_protocol_type_hex");
        return crc_ok && (ts_ready || psi_ready || service_si_ready || generic_ready || gse_ready);
    }
    case DecodePathType::TTandCBurst:
        return usable_field_value(report, "command_word") &&
               usable_field_value(report, "service_type");
    case DecodePathType::COSPASSARSATBurst:
        return usable_field_value(report, "sync_marker_pattern") &&
               (usable_field_value(report, "burst_word0_hex") ||
                usable_field_value(report, "beacon_identity_fragment_hex"));
    case DecodePathType::NavigationSpreadAcquisition:
        if (truthy_flag(merged_field_value(report, "gnss_pvt_valid")) ||
            truthy_flag(merged_field_value(report, "gps_navigation_message_complete")) ||
            truthy_flag(merged_field_value(report, "gps_ephemeris_ready"))) {
            return true;
        }
        return truthy_flag(merged_field_value(report, "tracking_ready")) ||
               truthy_flag(merged_field_value(report, "coarse_capture_ready")) ||
               contains_token_ci(merged_field_value(report, "measurement_products_ready"), "ready") ||
               truthy_flag(merged_field_value(report, "gps_lnav_preamble_valid"));
    default:
        return base_ready;
    }
}

std::string terminal_reason_for_path(const TargetReport& report, bool terminal_ready) {
    if (!terminal_ready) {
        return "deeper_decode_or_plugin_execution_pending";
    }
    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK:
        if (contains_token_ci(merged_field_value(report, "deep_decode_stage"), "base_station")) {
            return "ais_base_station_time_position_ready";
        }
        if (contains_token_ci(merged_field_value(report, "deep_decode_stage"), "aton")) {
            return "ais_aton_registry_ready";
        }
        if (contains_token_ci(merged_field_value(report, "deep_decode_stage"), "long_range")) {
            return "ais_long_range_navigation_ready";
        }
        if (contains_token_ci(merged_field_value(report, "deep_decode_stage"), "classb")) {
            return "ais_classb_message_semantics_ready";
        }
        return "ais_message_body_semantics_ready";
    case DecodePathType::CCSDSTransferFrame:
        if (merged_field_value(report, "transfer_frame_version") == "1" ||
            contains_token_ci(merged_field_value(report, "transfer_frame_profile"), "aos")) {
            return "ccsds_aos_header_handoff_ready";
        }
        if (contains_token_ci(merged_field_value(report, "packet_reassembly_state"), "first_segment")) {
            return "ccsds_space_packet_segment_start_ready";
        }
        if (contains_token_ci(merged_field_value(report, "packet_reassembly_state"), "continuation_segment")) {
            return "ccsds_space_packet_segment_continue_ready";
        }
        if (contains_token_ci(merged_field_value(report, "packet_reassembly_state"), "last_segment")) {
            return "ccsds_space_packet_segment_tail_ready";
        }
        if (contains_token_ci(merged_field_value(report, "packet_reassembly_hint"), "complete") ||
            contains_token_ci(merged_field_value(report, "packet_payload_entry_status"), "complete")) {
            return "ccsds_space_packet_payload_ready";
        }
        return "ccsds_space_packet_fragment_router_ready";
    case DecodePathType::DVBS2BasebandFrame:
        if (usable_field_value(report, "sdt_service_id_0")) {
            const bool section_complete =
                truthy_flag(merged_field_value(report, "mpeg_section_crc_valid")) ||
                contains_token_ci(merged_field_value(report, "mpeg_section_entry_status"), "complete");
            return section_complete ? "dvb_service_description_ready" : "dvb_service_description_fragment_ready";
        }
        if (usable_field_value(report, "nit_network_id")) {
            const bool section_complete =
                truthy_flag(merged_field_value(report, "mpeg_section_crc_valid")) ||
                contains_token_ci(merged_field_value(report, "mpeg_section_entry_status"), "complete");
            return section_complete ? "dvb_network_information_ready" : "dvb_network_information_fragment_ready";
        }
        if (usable_field_value(report, "gse_protocol_type_hex") || usable_field_value(report, "gse_fragment_id_hex")) {
            const std::string reassembly_state = merged_field_value(report, "gse_reassembly_entry_status");
            if (contains_token_ci(reassembly_state, "end_fragment_crc_ready")) {
                return "dvb_gse_tail_fragment_ready";
            }
            if (contains_token_ci(reassembly_state, "buffer_ready")) {
                return "dvb_gse_fragment_buffer_ready";
            }
            if (contains_token_ci(merged_field_value(report, "gse_payload_completion_status"), "complete")) {
                return "dvb_gse_payload_complete_ready";
            }
            const std::string payload_state = merged_field_value(report, "gse_payload_entry_status");
            if (!payload_state.empty()) {
                return "dvb_gse_payload_entry_ready";
            }
            return "dvb_gse_header_and_payload_entry_ready";
        }
        if (usable_field_value(report, "pmt_program_number")) {
            const bool section_complete =
                truthy_flag(merged_field_value(report, "mpeg_section_crc_valid")) ||
                contains_token_ci(merged_field_value(report, "mpeg_section_entry_status"), "complete");
            return section_complete ? "dvb_pmt_program_map_ready" : "dvb_pmt_program_map_fragment_ready";
        }
        if (usable_field_value(report, "mpeg_table_name")) {
            const bool section_complete =
                truthy_flag(merged_field_value(report, "mpeg_section_crc_valid")) ||
                contains_token_ci(merged_field_value(report, "mpeg_section_entry_status"), "complete");
            return section_complete ? "dvb_psi_section_ready" : "dvb_psi_section_fragment_ready";
        }
        if (contains_token_ci(merged_field_value(report, "ts_multi_packet_visibility_state"), "multiple_complete_packets_visible")) {
            return "dvb_ts_multipacket_payload_ready";
        }
        if (contains_token_ci(merged_field_value(report, "ts_first_packet_payload_entry_status"), "complete")) {
            return "dvb_ts_payload_ready";
        }
        return "dvb_bbheader_and_payload_entry_ready";
    case DecodePathType::TTandCBurst:
        return "ttc_command_service_semantics_ready";
    case DecodePathType::COSPASSARSATBurst:
        if (usable_field_value(report, "beacon_identity_fragment_15hex") &&
            usable_field_value(report, "beacon_format_flag") &&
            usable_field_value(report, "beacon_country_code_candidate")) {
            return "cospas_beacon_identity_fragment_ready";
        }
        return "cospas_burst_fragment_semantics_ready";
    case DecodePathType::NavigationSpreadAcquisition:
        if (truthy_flag(merged_field_value(report, "gnss_pvt_valid"))) {
            return "gnss_pvt_solution_ready";
        }
        if (truthy_flag(merged_field_value(report, "gps_navigation_message_complete")) ||
            truthy_flag(merged_field_value(report, "gps_ephemeris_ready"))) {
            return "gnss_navigation_message_and_ephemeris_ready";
        }
        if (truthy_flag(merged_field_value(report, "gps_lnav_preamble_valid")) &&
            usable_field_value(report, "gps_lnav_subframe_id")) {
            return "gnss_lnav_word_handoff_ready";
        }
        return "gnss_observables_handoff_ready";
    default:
        return "decode_entry_ready";
    }
}

void append_path_specific_fields(FinalDecodeResult& result, const TargetReport& report) {
    switch (report.frame_parse.path) {
    case DecodePathType::AISGMSK:
        append_selected_field(result, report.frame_parse.fields, report, "repeat_indicator", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "message_type", 0.84);
        append_selected_field(result, report.frame_parse.fields, report, "message_profile", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "mmsi", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "base_station_report_kind", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "navigation_status_hint", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "position_accuracy", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "position_status", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "longitude_deg", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "latitude_deg", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "speed_over_ground_knots", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "course_over_ground_deg", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "true_heading", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "position_tuple_ready", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "imo_number", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "call_sign", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "vessel_name", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "static_report_part", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "vendor_id", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "ship_type_code", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "dimension_to_bow_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "dimension_to_stern_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aton_type_hint", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "aton_name", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "aton_name_extension", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aton_name_full", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "aton_dimension_length_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aton_dimension_width_m", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "epfd_type_hint", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "ship_type_hint", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "draught_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "destination", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "station_type", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "utc_year", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "utc_month", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "utc_day", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "utc_hour", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "utc_minute", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "utc_second", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "utc_datetime_status", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "utc_datetime_ready", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "epfd_type", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "off_position_indicator", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "virtual_aid_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "virtual_aid_state", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "assigned_mode_flag", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "raim_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_status_flag", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_status_hint", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "data_terminal_ready", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "message_body_preview_hex", 0.70);
        break;
    case DecodePathType::CCSDSTransferFrame:
        append_selected_field(result, report.frame_parse.fields, report, "space_packet_route_key", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "transfer_frame_profile", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "spacecraft_id", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "virtual_channel_id", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "aos_spacecraft_id_low", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "aos_spacecraft_id_extension", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aos_virtual_channel_frame_count", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "aos_replay_flag", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aos_replay_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aos_vc_frame_count_cycle_use_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_vc_frame_count_cycle", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_signaling_field_hex", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aos_idle_channel_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_route_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "aos_channel_key", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_data_route_key", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_data_word0_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "aos_data_word1_hex", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "aos_data_visible_word_count", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "aos_data_entry_status", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "aos_payload_entry_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "data_field_bits_visible", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "data_field_octets_visible", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "data_field_preview_hex", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "transfer_frame_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "first_header_pointer_state", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "payload_framing_hint", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "packet_zone_status", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "packet_completion_ratio", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_reassembly_hint", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "leading_data_zone_octets", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "leading_data_zone_preview_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_header_status", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "packet_apid", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "packet_apid_type", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "packet_sequence_state", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "packet_segment_role", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_fragment_class", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_reassembly_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_sequence_count", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "packet_sequence_key", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_segment_route_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_reassembly_route_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_length_field", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "packet_declared_data_octets", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_total_octets_estimate", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_declared_octets", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_visible_octets", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_remaining_octets", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_truncation_status", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_entry_status", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_route_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_payload_entry_status", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_payload_route_key", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_service_hint", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "packet_data_field_visible_octets", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_secondary_header_entry_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "packet_secondary_header_visible_octets", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "packet_user_data_entry_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "packet_user_data_visible_octets", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "space_packet_secondary_header_preview_hex", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "space_packet_user_data_preview_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "packet_header_preview_hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "packet_body_preview_hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_trailer_preview_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_word_hex", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_control_type", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_vcid_candidate", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_report_payload_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "ocf_route_key", 0.62);
        break;
    case DecodePathType::DVBS2BasebandFrame:
        append_selected_field(result, report.frame_parse.fields, report, "bbheader_crc_valid", 0.84);
        append_selected_field(result, report.frame_parse.fields, report, "matype1_stream_format", 0.84);
        append_selected_field(result, report.frame_parse.fields, report, "upl_bits", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "dfl_bits", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "payload_fragment_status", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "payload_next_stage", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "ts_sync_lock", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "ts_complete_packets_visible", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "ts_partial_packet_tail_bits", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "ts_multi_packet_visibility_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_sync_valid", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_adaptation_length", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_adaptation_flags_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_random_access", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pcr_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pcr_base", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pcr_extension", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pcr_27mhz", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_payload_expected_bytes", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_payload_visible_bytes", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_payload_remaining_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_payload_entry_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_payload_preview_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_scrambling_state", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_packet_route_key", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "ts_payload_route_key", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_sync_valid", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_pid", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_payload_unit_start", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_continuity_counter", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_scrambling_state", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_payload_expected_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_payload_visible_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_payload_entry_status", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "ts_second_packet_route_key", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "ts_continuity_span_state", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "ts_aggregate_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_id", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_name", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_extension", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_version_number", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_current_next_indicator", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_number", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_last_section_number", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_expected_sections", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_sections_remaining", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_key", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_multipart_state", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_table_entry_status", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_length", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_total_bytes", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_visible_bytes", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_completion_ratio", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_visibility_status", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_entry_status", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_header_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_crc32_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_crc_expected_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_crc_visible", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_crc_status", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "mpeg_section_crc_valid", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pat_transport_stream_id", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "pat_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "pat_version_number", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "pat_program_count_estimate", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "pat_program_number_0", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "pat_program_map_pid_0", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "nit_network_id", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "nit_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "nit_network_name", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "nit_network_descriptors_length", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "nit_transport_stream_id_0", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "nit_original_network_id_0", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_transport_stream_id", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_service_id_0", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_descriptor_tag_0", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_service_type_name_0", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_service_provider_name_0", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "sdt_service_name_0", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_program_number", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_route_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_version_number", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_current_next_indicator", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_section_number", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_last_section_number", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_program_info_length", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_pcr_pid", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_stream_type_0_name", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_elementary_pid_0", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_stream_type_0", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_es_info_length_0", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_stream_descriptor_0_hex", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_stream_type_1", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_stream_type_1_name", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_elementary_pid_1", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "pmt_es_info_length_1", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "ts_first_packet_pid", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "user_packet_sync_status", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gse_candidate_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gse_packet_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gse_start_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gse_end_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gse_header_layout", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gse_length_field", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gse_base_header_hex", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_id", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_id_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_total_pdu_length_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_protocol_field_status", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_header_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_label_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_total_header_bytes", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_label_type_name", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_label_preview_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_protocol_type_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gse_protocol_type_name", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_offset_bits", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_expected_bytes", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_visible_bytes", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_remaining_bytes", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_payload_expected_bytes", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_payload_visible_bytes", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_payload_remaining_bytes", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gse_trailer_crc32_expected_bytes", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gse_trailer_crc32_visible_bytes", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gse_trailer_crc32_hex", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_preview_hex", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_fragment_coverage_ratio", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_entry_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_completion_status", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_reassembly_state", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_reassembly_entry_status", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_route_key", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gse_reassembly_route_key", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gse_payload_route_key", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "payload_preview_hex", 0.74);
        break;
    case DecodePathType::TTandCBurst:
        append_selected_field(result, report.frame_parse.fields, report, "service_route_key", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "command_word", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "command_group", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "command_id", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "sequence_counter", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "service_type", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "service_class", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "service_subtype", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "extension_word", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "payload_fragment_preview_hex", 0.74);
        break;
    case DecodePathType::COSPASSARSATBurst:
        append_selected_field(result, report.frame_parse.fields, report, "sync_marker_pattern", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "burst_payload_bits_available", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "burst_word0_hex", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "burst_word1_hex", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_identity_fragment_hex", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_identity_fragment_15hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_word_pair_signature", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_format_flag", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_format_name", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_message_length_class", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_country_code_candidate", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_country_code_hex", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_protocol_code_candidate", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_protocol_code_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_serial_fragment", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_serial_fragment_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_country_protocol_key", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_registry_key", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_payload_entry_status", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_registry_status", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "beacon_identity_status", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "burst_tail_fragment_hex", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "burst_fragment_hex", 0.74);
        break;
    case DecodePathType::NavigationSpreadAcquisition:
        append_selected_field(result, report.frame_parse.fields, report, "navigation_band", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "constellation_hint", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_constellation", 0.82);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_orbit_model", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "prn_family_hint", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "message_family_hint", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "search_profile", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "prn_search_set", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "prn_candidate_count", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "top_prn_candidate", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "secondary_prn_candidate", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "doppler_search_window_hz", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "doppler_bin_step_hz", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "estimated_doppler_bins", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "carrier_doppler_estimate_hz", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "code_phase_span_chips", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "code_phase_step_chips", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "estimated_code_phase_bins", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "code_phase_estimate_chips", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "code_phase_residual_chips", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "coarse_capture_ready", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "tracking_ready", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "nav_message_readiness", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "measurement_products_ready", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "coarse_pseudorange_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "carrier_range_rate_mps", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_time_of_week_s", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "navigation_solution_stage", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "acquisition_grade", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "navigation_observables_contract", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "nav_word_alignment_state", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_preamble_valid", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_preamble_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_tow_count", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_tlm_word_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_how_word_hex", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_time_of_week_s", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_alert_flag", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_antispoof_flag", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_subframe_name", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_how_state", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_words_visible", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word1_data24_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word1_parity_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word3_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word4_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word2_data24_hex", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word2_parity_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word5_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word6_hex", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word7_hex", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word8_hex", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word9_hex", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_word10_hex", 0.54);
        append_selected_field(result, report.frame_parse.fields, report, "gps_week_number_candidate", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gps_week_number", 0.66);
        append_selected_field(result, report.frame_parse.fields, report, "gps_ura_index_candidate", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_ura_index", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_iode_candidate", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_code_on_l2", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_sv_health", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_iodc", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_l2_p_data_flag", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_clock_model_state", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_group_delay_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_toc_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_clock_bias_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_clock_drift_sps", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_clock_drift_rate_sps2", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_clock_correction_fragment_hex", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_tgd_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_toc_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_clock_bias_s", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_clock_drift_sps", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_clock_drift_rate_sps2", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_ephemeris_block", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gps_ephemeris_fragment_hex", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_toe_candidate_s", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_toe_s", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_toe_s", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_m0_raw_candidate", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_mean_anomaly_rad", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_mean_anomaly_rad", 0.62);
        append_selected_field(result, report.frame_parse.fields, report, "gps_eccentricity_raw_candidate", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_eccentricity", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_eccentricity", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_sqrt_a_raw_candidate", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_sqrt_a_sqrtm", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_sqrt_a_sqrtm", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_semi_major_axis_m", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_semi_major_axis_m", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_crs_m", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_crs_m", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_delta_n_rad_s", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_delta_n_rad_s", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_cuc_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_cuc_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_cus_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_cus_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega0_raw_candidate", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega0_rad", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_right_ascension_rad", 0.60);
        append_selected_field(result, report.frame_parse.fields, report, "gps_i0_raw_candidate", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_i0_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_inclination_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega_raw_candidate", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_argument_of_perigee_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega_dot_raw_candidate", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_omega_dot_rad_s", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_right_ascension_rate_rad_s", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_idot_raw_candidate", 0.54);
        append_selected_field(result, report.frame_parse.fields, report, "gps_idot_rad_s", 0.54);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_inclination_rate_rad_s", 0.54);
        append_selected_field(result, report.frame_parse.fields, report, "gps_cic_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_cic_rad", 0.58);
        append_selected_field(result, report.frame_parse.fields, report, "gps_cis_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_cis_rad", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_crc_m", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_crc_m", 0.56);
        append_selected_field(result, report.frame_parse.fields, report, "gps_navigation_message_complete", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_navigation_message_complete", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gps_ephemeris_ready", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_ephemeris_ready", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_state_ready", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_state_ready", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gps_measurement_epoch_s", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_measurement_epoch_s", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_clock_bias_s", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_clock_drift_sps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_clock_bias_s", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_clock_drift_sps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_position_ecef_x_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_position_ecef_y_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_position_ecef_z_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_position_ecef_x_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_position_ecef_y_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_position_ecef_z_m", 0.74);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_velocity_ecef_x_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_velocity_ecef_y_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_satellite_velocity_ecef_z_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_velocity_ecef_x_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_velocity_ecef_y_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_satellite_velocity_ecef_z_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_position_ecef_x_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_position_ecef_y_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_position_ecef_z_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_velocity_ecef_x_mps", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_velocity_ecef_y_mps", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_velocity_ecef_z_mps", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_acceleration_ecef_x_mps2", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_acceleration_ecef_y_mps2", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_acceleration_ecef_z_mps2", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_ephemeris_epoch_s", 0.68);
        append_selected_field(result, report.frame_parse.fields, report, "gps_corrected_pseudorange_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_geometric_range_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gps_pseudorange_residual_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_corrected_pseudorange_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_geometric_range_m", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pseudorange_residual_m", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_valid", 0.80);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_solver_state", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_used_satellites", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_residual_rms_m", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_gdop", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_pvt_pdop", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_ecef_x_m", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_ecef_y_m", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_ecef_z_m", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_latitude_deg", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_longitude_deg", 0.78);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_altitude_m", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_clock_bias_s", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_clock_bias_m", 0.76);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_velocity_ecef_x_mps", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_velocity_ecef_y_mps", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_velocity_ecef_z_mps", 0.72);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_speed_mps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gnss_receiver_clock_drift_sps", 0.70);
        append_selected_field(result, report.frame_parse.fields, report, "gps_lnav_subframe_payload_hex", 0.64);
        append_selected_field(result, report.frame_parse.fields, report, "navigation_bit_window_hex", 0.70);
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
    const std::string plugin_key = !merged_field_value(report, "decoder_plugin_key").empty()
                                       ? merged_field_value(report, "decoder_plugin_key")
                                       : merged_field_value(report, "plugin_key");
    const std::string plugin_contract = !merged_field_value(report, "decoder_plugin_contract").empty()
                                            ? merged_field_value(report, "decoder_plugin_contract")
                                            : merged_field_value(report, "plugin_contract");
    const bool ready =
        truthy_flag(merged_field_value(report, "l4_contract_ready")) ||
        truthy_flag(merged_field_value(report, "plugin_decode_ready")) ||
        report.sorted.bucket == SortBucketType::DeepDecoded;

    if (report.frame_parse.success) {
        const bool semantic_terminal = terminal_ready_for_path(report, ready);
        const std::string terminal_reason = terminal_reason_for_path(report, semantic_terminal);
        const std::string fallback_contract = default_contract_for_path(report);

        result.success = true;
        result.terminal = semantic_terminal;
        result.plugin_backed = !plugin_key.empty();
        result.stage = !deep_stage.empty() ? deep_stage : (report.sorted.parse_stage.empty() ? "FrameParsed" : report.sorted.parse_stage);
        result.result_type = result_type_for_path(report);
        result.primary_label = report.sorted.primary_label.empty() ? result.result_type : report.sorted.primary_label;
        result.contract = !deep_contract.empty() ? deep_contract
                                                 : (!plugin_contract.empty() ? plugin_contract : fallback_contract);
        result.route_key = route_key_for_path(report);
        result.confidence = clamp01(0.60 * report.sorted.confidence + 0.40 * average_field_confidence(report.frame_parse.fields));
        append_common_fields(result, report);
        append_path_specific_fields(result, report);
        result.fields.push_back(make_field("final_terminal_reason", terminal_reason, result.terminal ? 0.82 : 0.66));
        result.fields.push_back(make_field(
            "final_standard_family",
            report.sorted.public_standard ? "public_standard" : (result.plugin_backed ? "plugin_backed" : "other"),
            report.sorted.public_standard ? 0.82 : 0.72));

        std::ostringstream note;
        note << "Assembled final decode result from "
             << (report.sorted.public_standard ? "public-standard" : "plugin-backed")
             << " path " << result.result_type
             << ", stage=" << result.stage
             << ", route_key=" << result.route_key
             << ", terminal_reason=" << terminal_reason;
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
