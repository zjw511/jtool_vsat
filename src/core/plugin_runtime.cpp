#include "vsat/core/plugin_runtime.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <string>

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

std::string merged_field_value(
    const TargetReport& report,
    const FinalDecodeResult& decoded,
    const std::string& name) {
    std::string value = field_value(report.frame_parse.fields, name);
    if (!value.empty()) {
        return value;
    }
    value = field_value(report.protocol.parsed_fields, name);
    if (!value.empty()) {
        return value;
    }
    value = field_value(report.protocol.summary_fields, name);
    if (!value.empty()) {
        return value;
    }
    value = field_value(decoded.fields, name);
    if (!value.empty()) {
        return value;
    }
    return field_value(report.final_decode.fields, name);
}

void upsert_field(
    std::vector<ProtocolField>& fields,
    const std::string& name,
    const std::string& value,
    double confidence) {
    if (value.empty()) {
        return;
    }
    for (auto& field : fields) {
        if (field.name == name) {
            field.value = value;
            field.confidence = std::max(field.confidence, clamp01(confidence));
            return;
        }
    }
    fields.push_back(make_field(name, value, confidence));
}

std::string to_lower_ascii(const std::string& value) {
    std::string normalized;
    normalized.reserve(value.size());
    for (char ch : value) {
        normalized.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return normalized;
}

bool contains_ascii_ci(const std::string& haystack, const std::string& needle) {
    if (haystack.empty() || needle.empty()) {
        return false;
    }
    return to_lower_ascii(haystack).find(to_lower_ascii(needle)) != std::string::npos;
}

bool starts_with_ascii_ci(const std::string& value, const std::string& prefix) {
    if (value.size() < prefix.size()) {
        return false;
    }
    for (std::size_t i = 0; i < prefix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(value[i])) !=
            std::tolower(static_cast<unsigned char>(prefix[i]))) {
            return false;
        }
    }
    return true;
}

bool is_plugin_contract(const std::string& value) {
    return starts_with_ascii_ci(value, "plugin.");
}

bool semantic_ready_token(const std::string& value) {
    const std::string normalized = to_lower_ascii(value);
    if (normalized.empty()) {
        return false;
    }
    return normalized.find("ready") != std::string::npos ||
           normalized.find("lock") != std::string::npos ||
           normalized.find("decoded") != std::string::npos ||
           normalized.find("complete") != std::string::npos ||
           normalized.find("executed") != std::string::npos;
}

bool truthy_flag(const std::string& value) {
    const std::string normalized = to_lower_ascii(value);
    if (normalized.empty()) {
        return false;
    }
    return normalized == "true" || normalized == "yes" || normalized == "ready" ||
           normalized == "1" || normalized == "ok" || normalized == "complete";
}

bool has_payload_window(const TargetReport& report, const FinalDecodeResult& decoded) {
    return !merged_field_value(report, decoded, "payload_fragment_preview_hex").empty() ||
           !merged_field_value(report, decoded, "plugin_word0_hex").empty() ||
           !merged_field_value(report, decoded, "plugin_word1_hex").empty() ||
           !merged_field_value(report, decoded, "payload_preview_hex").empty() ||
           !merged_field_value(report, decoded, "packet_body_preview_hex").empty();
}

bool has_frame_window(const TargetReport& report, const FinalDecodeResult& decoded) {
    return !merged_field_value(report, decoded, "control_word0_hex").empty() ||
           semantic_ready_token(merged_field_value(report, decoded, "frame_entry_readiness")) ||
           semantic_ready_token(merged_field_value(report, decoded, "payload_entry_state"));
}

bool has_monitor_window(const TargetReport& report, const FinalDecodeResult& decoded) {
    return !merged_field_value(report, decoded, "monitor_word0_hex").empty() ||
           semantic_ready_token(merged_field_value(report, decoded, "monitor_state")) ||
           semantic_ready_token(merged_field_value(report, decoded, "carrier_monitor_state"));
}

std::string infer_contract_from_context(const TargetReport& report, const FinalDecodeResult& decoded) {
    if (is_plugin_contract(decoded.contract)) {
        return decoded.contract;
    }

    const std::string contract_candidates[] = {
        merged_field_value(report, decoded, "decoder_plugin_contract"),
        merged_field_value(report, decoded, "plugin_contract"),
        merged_field_value(report, decoded, "deep_decode_contract"),
    };
    for (const auto& candidate : contract_candidates) {
        if (is_plugin_contract(candidate)) {
            return candidate;
        }
    }

    const std::string key = merged_field_value(report, decoded, "decoder_plugin_key").empty()
                                ? merged_field_value(report, decoded, "plugin_key")
                                : merged_field_value(report, decoded, "decoder_plugin_key");
    const std::string family = merged_field_value(report, decoded, "decoder_plugin_family").empty()
                                   ? merged_field_value(report, decoded, "plugin_family")
                                   : merged_field_value(report, decoded, "decoder_plugin_family");
    const std::string domain = merged_field_value(report, decoded, "service_domain_hint");
    const std::string entry_class = merged_field_value(report, decoded, "payload_entry_class");

    if (contains_ascii_ci(key, "ofdm") || contains_ascii_ci(key, "frame_entry") ||
        contains_ascii_ci(family, "ofdm")) {
        return "plugin.ofdm.frame_entry.v1";
    }
    if (contains_ascii_ci(key, "monitor") || contains_ascii_ci(family, "analog") ||
        contains_ascii_ci(entry_class, "analog")) {
        return "plugin.monitor.v1";
    }
    if (contains_ascii_ci(key, "packet") || contains_ascii_ci(family, "broadband_vsat") ||
        contains_ascii_ci(entry_class, "packet_fragment")) {
        return "plugin.vsat.packet_entry.v1";
    }
    if (contains_ascii_ci(key, "custom_payload") || contains_ascii_ci(key, "generic_satcom") ||
        contains_ascii_ci(family, "mobile_lband") || contains_ascii_ci(family, "generic_satcom") ||
        contains_ascii_ci(domain, "private")) {
        return "plugin.custom_payload.v1";
    }
    return "";
}

bool is_packet_contract(const std::string& contract) {
    return contains_ascii_ci(contract, "packet_entry");
}

bool is_ofdm_contract(const std::string& contract) {
    return contains_ascii_ci(contract, "ofdm.frame_entry");
}

bool is_monitor_contract(const std::string& contract) {
    return contains_ascii_ci(contract, "monitor");
}

bool is_custom_payload_contract(const std::string& contract) {
    return contains_ascii_ci(contract, "custom_payload");
}

std::string classify_custom_payload_result_type(
    const TargetReport& report,
    const FinalDecodeResult& decoded) {
    const std::string domain = merged_field_value(report, decoded, "service_domain_hint");
    const std::string system = merged_field_value(report, decoded, "signal_system");
    const std::string application = merged_field_value(report, decoded, "signal_application");
    const std::string key = merged_field_value(report, decoded, "decoder_plugin_key");

    if (contains_ascii_ci(domain, "mobile_lband") ||
        contains_ascii_ci(system, "Iridium") ||
        contains_ascii_ci(system, "Inmarsat") ||
        contains_ascii_ci(system, "Thuraya") ||
        contains_ascii_ci(system, "Globalstar")) {
        return "Plugin_MobileSatcomPayload";
    }
    if (contains_ascii_ci(domain, "private") ||
        contains_ascii_ci(system, "Military") ||
        contains_ascii_ci(application, "military") ||
        contains_ascii_ci(key, "generic_satcom")) {
        return "Plugin_MilitaryPrivatePayload";
    }
    return "Plugin_CustomPayload";
}

std::string classify_custom_payload_state(
    const TargetReport& report,
    const FinalDecodeResult& decoded) {
    const std::string system = merged_field_value(report, decoded, "signal_system");
    if (contains_ascii_ci(system, "Iridium")) {
        return "iridium_burst_fragment";
    }
    if (contains_ascii_ci(system, "Inmarsat")) {
        return "inmarsat_lband_fragment";
    }
    if (contains_ascii_ci(system, "Thuraya")) {
        return "thuraya_lband_fragment";
    }
    if (contains_ascii_ci(system, "Globalstar")) {
        return "globalstar_lband_fragment";
    }
    if (contains_ascii_ci(system, "Military")) {
        return "military_private_fragment";
    }
    return "generic_custom_fragment";
}

bool already_finalized(const FinalDecodeResult& decoded, const std::string& contract) {
    const std::string runtime_contract = field_value(decoded.fields, "plugin_runtime_contract");
    const std::string runtime_status = field_value(decoded.fields, "plugin_runtime_status");
    if (runtime_contract.empty() || runtime_status.empty()) {
        return false;
    }
    if (contract.empty()) {
        return true;
    }
    return runtime_contract == contract;
}

std::string join_readiness_reason(bool flag_ready, bool payload_ready, bool frame_ready, bool monitor_ready) {
    std::ostringstream builder;
    bool first = true;
    auto append_reason = [&](const char* reason) {
        if (!first) {
            builder << ",";
        }
        builder << reason;
        first = false;
    };
    if (flag_ready) {
        append_reason("flag");
    }
    if (payload_ready) {
        append_reason("payload_window");
    }
    if (frame_ready) {
        append_reason("frame_window");
    }
    if (monitor_ready) {
        append_reason("monitor_window");
    }
    if (first) {
        return "none";
    }
    return builder.str();
}

FinalDecodeResult with_runtime_common(
    FinalDecodeResult result,
    const std::string& stage,
    const std::string& result_type,
    bool terminal,
    double confidence_boost,
    const std::string& note_suffix) {
    result.success = true;
    result.plugin_backed = true;
    result.terminal = result.terminal || terminal;
    result.stage = stage;
    result.result_type = result_type;
    result.confidence = clamp01(result.confidence + confidence_boost);
    if (!result.note.empty()) {
        result.note.push_back(' ');
    }
    result.note += note_suffix;
    return result;
}

}  // namespace

FinalDecodeResult PluginRuntime::finalize(const TargetReport& report, const FinalDecodeResult& decoded) const {
    if (!decoded.success) {
        return decoded;
    }

    const std::string contract = infer_contract_from_context(report, decoded);
    std::string key = merged_field_value(report, decoded, "decoder_plugin_key");
    if (key.empty()) {
        key = merged_field_value(report, decoded, "plugin_key");
    }
    if (key.empty()) {
        key = decoded.route_key;
    }

    const bool plugin_candidate = decoded.plugin_backed || !contract.empty() || !key.empty();
    if (!plugin_candidate) {
        return decoded;
    }
    if (already_finalized(decoded, contract)) {
        return decoded;
    }

    FinalDecodeResult result = decoded;
    const bool flag_ready =
        truthy_flag(merged_field_value(report, decoded, "plugin_decode_ready")) ||
        truthy_flag(merged_field_value(report, decoded, "l4_contract_ready"));
    const bool payload_window_ready = has_payload_window(report, decoded);
    const bool frame_window_ready = has_frame_window(report, decoded);
    const bool monitor_window_ready = has_monitor_window(report, decoded);
    const bool packet_ready = flag_ready || payload_window_ready;
    const bool ofdm_ready = flag_ready || frame_window_ready || payload_window_ready;
    const bool monitor_ready = flag_ready || monitor_window_ready;
    const bool custom_ready = flag_ready || payload_window_ready;
    const bool generic_ready = flag_ready || payload_window_ready || frame_window_ready || monitor_window_ready;
    const std::string readiness_reason =
        join_readiness_reason(flag_ready, payload_window_ready, frame_window_ready, monitor_window_ready);

    if (!contract.empty() && (result.contract.empty() || !is_plugin_contract(result.contract))) {
        result.contract = contract;
    }
    if (!key.empty() &&
        (result.route_key.empty() || !contains_ascii_ci(result.route_key, "plugin") ||
         contains_ascii_ci(result.route_key, "unknown"))) {
        result.route_key = key;
    }
    if (result.primary_label.empty() && !key.empty()) {
        result.primary_label = key;
    }

    if (is_packet_contract(contract)) {
        result = with_runtime_common(
            result,
            packet_ready ? "plugin_runtime_packet_fragment_decoded" : "plugin_runtime_packet_entry_registered",
            "Plugin_BroadbandPacket",
            packet_ready,
            packet_ready ? 0.10 : 0.04,
            "Plugin runtime executed broadband packet-entry contract.");
        upsert_field(result.fields, "plugin_runtime_contract", contract, 0.84);
        upsert_field(result.fields, "plugin_runtime_key", key, 0.82);
        upsert_field(result.fields, "plugin_runtime_status", packet_ready ? "executed" : "registered", 0.82);
        upsert_field(result.fields, "plugin_runtime_result", packet_ready ? "packet_fragment_decoded" : "packet_entry_registered", 0.80);
        upsert_field(result.fields, "plugin_runtime_readiness_source", readiness_reason, 0.76);
        upsert_field(result.fields, "plugin_runtime_service", merged_field_value(report, decoded, "service_hint"), 0.74);
        upsert_field(result.fields, "plugin_runtime_fragment", merged_field_value(report, decoded, "payload_fragment_preview_hex"), 0.72);
        upsert_field(result.fields, "plugin_runtime_access_pattern", merged_field_value(report, decoded, "access_pattern_hint"), 0.70);
        upsert_field(result.fields, "plugin_runtime_payload_entry_state", merged_field_value(report, decoded, "payload_entry_state"), 0.70);
        return result;
    }

    if (is_ofdm_contract(contract)) {
        result = with_runtime_common(
            result,
            ofdm_ready ? "plugin_runtime_ofdm_signaling_decoded" : "plugin_runtime_ofdm_entry_registered",
            "Plugin_OFDMFrameEntry",
            ofdm_ready,
            ofdm_ready ? 0.10 : 0.04,
            "Plugin runtime executed OFDM frame-entry contract.");
        upsert_field(result.fields, "plugin_runtime_contract", contract, 0.84);
        upsert_field(result.fields, "plugin_runtime_key", key, 0.82);
        upsert_field(result.fields, "plugin_runtime_status", ofdm_ready ? "executed" : "registered", 0.82);
        upsert_field(result.fields, "plugin_runtime_result", ofdm_ready ? "ofdm_signaling_decoded" : "ofdm_entry_registered", 0.80);
        upsert_field(result.fields, "plugin_runtime_readiness_source", readiness_reason, 0.76);
        upsert_field(result.fields, "plugin_runtime_control_word0", merged_field_value(report, decoded, "control_word0_hex"), 0.74);
        upsert_field(result.fields, "plugin_runtime_cluster", merged_field_value(report, decoded, "network_cluster_hint"), 0.72);
        upsert_field(result.fields, "plugin_runtime_provider", merged_field_value(report, decoded, "provider_hint"), 0.70);
        upsert_field(result.fields, "plugin_runtime_frame_entry", merged_field_value(report, decoded, "frame_entry_readiness"), 0.70);
        return result;
    }

    if (is_monitor_contract(contract)) {
        result = with_runtime_common(
            result,
            monitor_ready ? "plugin_runtime_analog_monitor_decoded" : "plugin_runtime_analog_monitor_registered",
            "Plugin_AnalogMonitor",
            monitor_ready,
            monitor_ready ? 0.10 : 0.04,
            "Plugin runtime executed analog monitor contract.");
        upsert_field(result.fields, "plugin_runtime_contract", contract, 0.84);
        upsert_field(result.fields, "plugin_runtime_key", key, 0.82);
        upsert_field(result.fields, "plugin_runtime_status", monitor_ready ? "executed" : "registered", 0.82);
        upsert_field(result.fields, "plugin_runtime_result", monitor_ready ? "analog_monitor_decoded" : "analog_monitor_registered", 0.80);
        upsert_field(result.fields, "plugin_runtime_readiness_source", readiness_reason, 0.76);
        upsert_field(result.fields, "plugin_runtime_mode", merged_field_value(report, decoded, "analog_mode_hint"), 0.74);
        upsert_field(result.fields, "plugin_runtime_monitor_word0", merged_field_value(report, decoded, "monitor_word0_hex"), 0.72);
        upsert_field(result.fields, "plugin_runtime_monitor_state", merged_field_value(report, decoded, "monitor_state"), 0.70);
        return result;
    }

    if (is_custom_payload_contract(contract)) {
        const std::string result_type = classify_custom_payload_result_type(report, decoded);
        const std::string custom_state = classify_custom_payload_state(report, decoded);
        result = with_runtime_common(
            result,
            custom_ready ? "plugin_runtime_custom_payload_decoded" : "plugin_runtime_custom_payload_registered",
            result_type,
            custom_ready,
            custom_ready ? 0.08 : 0.03,
            "Plugin runtime registered generic custom-payload contract.");
        upsert_field(result.fields, "plugin_runtime_contract", contract, 0.84);
        upsert_field(result.fields, "plugin_runtime_key", key, 0.82);
        upsert_field(result.fields, "plugin_runtime_status", custom_ready ? "executed" : "registered", 0.82);
        upsert_field(result.fields, "plugin_runtime_result", custom_ready ? custom_state + "_decoded" : custom_state + "_registered", 0.78);
        upsert_field(result.fields, "plugin_runtime_readiness_source", readiness_reason, 0.76);
        upsert_field(result.fields, "plugin_runtime_service_domain", merged_field_value(report, decoded, "service_domain_hint"), 0.72);
        upsert_field(result.fields, "plugin_runtime_service_hint", merged_field_value(report, decoded, "service_hint"), 0.70);
        upsert_field(result.fields, "plugin_runtime_signal_system", merged_field_value(report, decoded, "signal_system"), 0.68);
        upsert_field(result.fields, "plugin_runtime_application", merged_field_value(report, decoded, "signal_application"), 0.66);
        upsert_field(result.fields, "plugin_runtime_fragment", merged_field_value(report, decoded, "payload_fragment_preview_hex"), 0.70);
        return result;
    }

    result = with_runtime_common(
        result,
        generic_ready ? "plugin_runtime_generic_executed" : "plugin_runtime_generic_registered",
        "Plugin_Generic",
        generic_ready,
        generic_ready ? 0.06 : 0.02,
        "Plugin runtime accepted generic decoder contract.");
    upsert_field(result.fields, "plugin_runtime_contract", contract.empty() ? "plugin.generic.contract.v1" : contract, 0.80);
    upsert_field(result.fields, "plugin_runtime_key", key, 0.78);
    upsert_field(result.fields, "plugin_runtime_status", generic_ready ? "executed" : "registered", 0.76);
    upsert_field(result.fields, "plugin_runtime_readiness_source", readiness_reason, 0.72);
    return result;
}

}  // namespace vsat
