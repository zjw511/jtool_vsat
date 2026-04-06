#include "vsat/core/frame_parser.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace vsat {
namespace {

constexpr double kPi = 3.14159265358979323846;

ProtocolField make_field(const std::string& name, const std::string& value, double confidence) {
    ProtocolField field;
    field.name = name;
    field.value = value;
    field.confidence = std::clamp(confidence, 0.0, 1.0);
    return field;
}

std::string format_hex(unsigned value, int width) {
    std::ostringstream stream;
    stream << "0x" << std::uppercase << std::hex << std::setw(width) << std::setfill('0') << value;
    return stream.str();
}

std::string format_decimal(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

std::string bits_to_hex_string(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width) {
    if (offset >= bits.size() || width == 0) {
        return "";
    }

    const std::size_t end = std::min(bits.size(), offset + width);
    std::ostringstream stream;
    stream << "0x";
    unsigned nibble = 0U;
    int nibble_bits = 0;
    for (std::size_t index = offset; index < end; ++index) {
        nibble = (nibble << 1U) | static_cast<unsigned>(bits[index] ? 1U : 0U);
        ++nibble_bits;
        if (nibble_bits == 4) {
            stream << std::uppercase << std::hex << nibble;
            nibble = 0U;
            nibble_bits = 0;
        }
    }
    if (nibble_bits > 0) {
        nibble <<= static_cast<unsigned>(4 - nibble_bits);
        stream << std::uppercase << std::hex << nibble;
    }
    return stream.str();
}

std::vector<unsigned char> bits_to_bytes(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width) {
    std::vector<unsigned char> bytes;
    const std::size_t clamped_width = std::min(width, bits.size() > offset ? bits.size() - offset : 0U);
    const std::size_t byte_count = clamped_width / 8U;
    bytes.reserve(byte_count);
    for (std::size_t byte_index = 0; byte_index < byte_count; ++byte_index) {
        unsigned char value = 0U;
        for (std::size_t bit_index = 0; bit_index < 8U; ++bit_index) {
            value = static_cast<unsigned char>(
                (value << 1U) |
                static_cast<unsigned char>(bits[offset + byte_index * 8U + bit_index] ? 1U : 0U));
        }
        bytes.push_back(value);
    }
    return bytes;
}

unsigned mpeg_crc32_mpeg2(const std::vector<unsigned char>& bytes) {
    unsigned crc = 0xFFFFFFFFU;
    for (unsigned char byte : bytes) {
        crc ^= static_cast<unsigned>(byte) << 24U;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80000000U) != 0U ? ((crc << 1U) ^ 0x04C11DB7U) : (crc << 1U);
        }
    }
    return crc;
}

std::string yes_no(bool value) {
    return value ? "yes" : "no";
}

bool read_bits(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width,
    unsigned& value);

std::string trim_ascii_text(std::string value) {
    while (!value.empty() &&
           (value.back() == ' ' || value.back() == '\0' || value.back() == '\xFF')) {
        value.pop_back();
    }
    std::size_t first = 0;
    while (first < value.size() &&
           (value[first] == ' ' || value[first] == '\0' || value[first] == '\xFF')) {
        ++first;
    }
    return first < value.size() ? value.substr(first) : std::string();
}

std::string read_ascii_text(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t byte_count) {
    std::string value;
    value.reserve(byte_count);
    for (std::size_t index = 0; index < byte_count; ++index) {
        unsigned byte = 0;
        if (!read_bits(bits, offset + index * 8U, 8U, byte)) {
            break;
        }
        if (byte >= 0x20U && byte <= 0x7EU) {
            value.push_back(static_cast<char>(byte));
        } else if (byte == 0U || byte == 0xFFU) {
            value.push_back(' ');
        } else {
            value.push_back('_');
        }
    }
    return trim_ascii_text(value);
}

int sign_extend_raw(unsigned raw, unsigned width) {
    if (width == 0U || width >= 32U) {
        return static_cast<int>(raw);
    }
    const unsigned sign_bit = 1U << static_cast<unsigned>(width - 1U);
    if ((raw & sign_bit) == 0U) {
        return static_cast<int>(raw);
    }
    const unsigned mask = ~((1U << width) - 1U);
    return static_cast<int>(raw | mask);
}

void append_scaled_double_field(
    FrameParseResult& result,
    const std::string& name,
    double value,
    int precision,
    double confidence) {
    if (!std::isfinite(value)) {
        return;
    }
    result.fields.push_back(make_field(name, format_decimal(value, precision), confidence));
}

void append_deep_decode_fields(
    FrameParseResult& result,
    const std::string& stage,
    const std::string& scope,
    const std::string& contract,
    bool ready,
    double confidence) {
    if (!stage.empty()) {
        result.fields.push_back(make_field("deep_decode_stage", stage, confidence));
    }
    if (!scope.empty()) {
        result.fields.push_back(make_field("deep_decode_scope", scope, std::max(0.30, confidence - 0.04)));
    }
    if (!contract.empty()) {
        result.fields.push_back(make_field("deep_decode_contract", contract, std::max(0.28, confidence - 0.06)));
    }
    result.fields.push_back(make_field(
        "l4_contract_ready",
        yes_no(ready),
        ready ? std::max(0.55, confidence) : std::max(0.30, confidence - 0.12)));
}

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

bool read_signed_bits(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t width,
    int& value) {
    unsigned raw = 0U;
    if (!read_bits(bits, offset, width, raw) || width == 0 || width >= 32) {
        return false;
    }

    const unsigned sign_bit = 1U << static_cast<unsigned>(width - 1);
    if ((raw & sign_bit) != 0U) {
        const unsigned mask = ~((1U << static_cast<unsigned>(width)) - 1U);
        raw |= mask;
    }
    value = static_cast<int>(raw);
    return true;
}

std::size_t available_bits(const std::vector<int>& bits, std::size_t offset) {
    return offset < bits.size() ? bits.size() - offset : 0;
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
        return "generic_packetized";
    case 1:
        return "generic_continuous";
    case 3:
        return "transport_stream";
    default:
        return "reserved";
    }
}

std::string dvb_rolloff_name(unsigned value) {
    switch (value) {
    case 0:
        return "0.35";
    case 1:
        return "0.25";
    case 2:
        return "0.20";
    default:
        return "reserved";
    }
}

std::string mpeg_table_name(unsigned table_id) {
    switch (table_id) {
    case 0x00:
        return "PAT";
    case 0x01:
        return "CAT";
    case 0x02:
        return "PMT";
    case 0x40:
        return "NIT_actual";
    case 0x42:
        return "SDT_actual";
    default:
        return "Unknown";
    }
}

std::string mpeg_stream_type_name(unsigned stream_type) {
    switch (stream_type) {
    case 0x01:
        return "MPEG1_Video";
    case 0x02:
        return "MPEG2_Video";
    case 0x03:
        return "MPEG1_Audio";
    case 0x04:
        return "MPEG2_Audio";
    case 0x06:
        return "PES_PrivateData";
    case 0x0F:
        return "AAC_Audio";
    case 0x1B:
        return "H264_AVC_Video";
    case 0x24:
        return "H265_HEVC_Video";
    case 0x81:
        return "AC3_Audio";
    default:
        return "Unknown";
    }
}

std::string mpeg_service_type_name(unsigned service_type) {
    switch (service_type) {
    case 0x01:
        return "digital_television";
    case 0x02:
        return "digital_radio";
    case 0x03:
        return "teletext";
    case 0x0A:
        return "advanced_codec_digital_radio";
    case 0x0C:
        return "data_broadcast";
    case 0x11:
        return "mpeg2_hd_digital_television";
    case 0x16:
        return "h264_sd_digital_television";
    case 0x19:
        return "h264_hd_digital_television";
    case 0x1F:
        return "hevc_digital_television";
    default:
        return "unknown";
    }
}

std::string gse_protocol_type_name(unsigned protocol_type) {
    switch (protocol_type) {
    case 0x0800:
        return "IPv4";
    case 0x86DD:
        return "IPv6";
    case 0x8847:
        return "MPLS_Unicast";
    case 0x8848:
        return "MPLS_Multicast";
    default:
        return "Unknown";
    }
}

std::string gse_label_type_name(unsigned label_type) {
    switch (label_type) {
    case 0:
        return "SixByte_Label";
    case 1:
        return "ThreeByte_Label";
    case 2:
        return "Broadcast_or_NoLabel";
    case 3:
        return "Label_ReUse";
    default:
        return "Unknown";
    }
}

std::string infer_navigation_band(double center_frequency_hz) {
    if (center_frequency_hz >= 1570.0e6 && center_frequency_hz <= 1585.0e6) {
        return "L1_E1_B1";
    }
    if (center_frequency_hz >= 1210.0e6 && center_frequency_hz <= 1240.0e6) {
        return "L2_B2";
    }
    if (center_frequency_hz >= 1160.0e6 && center_frequency_hz <= 1190.0e6) {
        return "L5_E5";
    }
    if (center_frequency_hz >= 1250.0e6 && center_frequency_hz <= 1285.0e6) {
        return "B3";
    }
    if (center_frequency_hz >= 1598.0e6 && center_frequency_hz <= 1607.0e6) {
        return "GLO_L1";
    }
    return "Unknown";
}

std::string infer_navigation_code_family(
    const TargetReport& report,
    const std::string& signal_system_hint) {
    if (signal_system_hint.find("Galileo") != std::string::npos) {
        return "E1_E5_code_family";
    }
    if (signal_system_hint.find("GPS") != std::string::npos) {
        return "GPS_PRN_code_family";
    }
    if (signal_system_hint.find("Glonass") != std::string::npos) {
        return "GLONASS_FDMA_CDMA_code_family";
    }
    if (signal_system_hint.find("Beidou") != std::string::npos) {
        return "BDS_code_family";
    }

    const std::string band = infer_navigation_band(report.parameters.center_frequency_hz);
    if (band == "L1_E1_B1" || band == "L2_B2" || band == "L5_E5" || band == "B3") {
        return "GNSS_code_family";
    }
    return "Unknown";
}

std::string infer_analog_mode_hint(
    const TargetReport& report,
    const std::string& signal_system_hint,
    const std::string& modulation_hint) {
    if (modulation_hint.find("SSB") != std::string::npos || modulation_hint.find("CW") != std::string::npos) {
        return "SSB_CW_monitor";
    }
    if (modulation_hint.find("analog_video_fm") != std::string::npos) {
        return "AnalogVideoFM_monitor";
    }
    if (signal_system_hint.find("QO100_Narrowband") != std::string::npos) {
        return "QO100_SSB_CW_monitor";
    }

    if (report.parameters.bandwidth_hz <= 6.0e3) {
        return "CW_narrow_tone_monitor";
    }
    if (report.parameters.bandwidth_hz <= 20.0e3) {
        return "SSB_voice_monitor";
    }
    return "AnalogNarrowband_monitor";
}

const SignalCatalogMatch* recommended_signal_match(const TargetReport& report) {
    if (report.protocol.recommended_signal_match_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_signal_match_index) < report.protocol.signal_matches.size()) {
        return &report.protocol.signal_matches[static_cast<std::size_t>(report.protocol.recommended_signal_match_index)];
    }
    if (!report.protocol.signal_matches.empty()) {
        return &report.protocol.signal_matches.front();
    }
    return nullptr;
}

std::string latest_field_value(
    const std::vector<ProtocolField>& fields,
    const std::string& name) {
    for (auto it = fields.rbegin(); it != fields.rend(); ++it) {
        if (it->name == name) {
            return it->value;
        }
    }
    return "";
}

std::string protocol_field_value(const TargetReport& report, const std::string& name) {
    std::string value = latest_field_value(report.protocol.parsed_fields, name);
    if (!value.empty()) {
        return value;
    }
    return latest_field_value(report.protocol.summary_fields, name);
}

std::string normalize_hint_value(std::string value) {
    const std::string whitespace = " \t\r\n";
    std::size_t begin = value.find_first_not_of(whitespace);
    if (begin == std::string::npos) {
        return "";
    }
    std::size_t end = value.find_last_not_of(whitespace);
    value = value.substr(begin, end - begin + 1);
    const std::size_t paren = value.find('(');
    if (paren != std::string::npos) {
        value.resize(paren);
        end = value.find_last_not_of(whitespace);
        if (end != std::string::npos) {
            value = value.substr(0, end + 1);
        }
    }
    while (!value.empty() && value.back() == '.') {
        value.pop_back();
    }
    end = value.find_last_not_of(whitespace);
    if (end != std::string::npos) {
        value = value.substr(0, end + 1);
    }
    begin = value.find_first_not_of(whitespace);
    if (begin == std::string::npos) {
        return "";
    }
    end = value.find_last_not_of(whitespace);
    return value.substr(begin, end - begin + 1);
}

double parse_hint_double(const std::string& raw_value) {
    const std::string normalized = normalize_hint_value(raw_value);
    if (normalized.empty()) {
        return 0.0;
    }
    try {
        return std::stod(normalized);
    } catch (...) {
        return 0.0;
    }
}

std::size_t parse_hint_size(const std::string& raw_value) {
    const std::string normalized = normalize_hint_value(raw_value);
    if (normalized.empty()) {
        return 0;
    }
    try {
        return static_cast<std::size_t>(std::stoull(normalized));
    } catch (...) {
        return 0;
    }
}

std::string note_field_value(const std::string& note, const std::string& key) {
    const std::string token = key + "=";
    const std::size_t pos = note.find(token);
    if (pos == std::string::npos) {
        return "";
    }
    const std::size_t value_start = pos + token.size();
    std::size_t value_end = note.find(',', value_start);
    if (value_end == std::string::npos) {
        value_end = note.find('.', value_start);
    }
    if (value_end == std::string::npos) {
        value_end = note.size();
    }
    std::string value = note.substr(value_start, value_end - value_start);
    return normalize_hint_value(value);
}

std::string trim_ais_text(std::string value) {
    for (char& ch : value) {
        if (ch == '@') {
            ch = ' ';
        }
    }
    while (!value.empty() && value.back() == ' ') {
        value.pop_back();
    }
    std::size_t first = value.find_first_not_of(' ');
    if (first == std::string::npos) {
        return "";
    }
    return value.substr(first);
}

char ais_sixbit_char(unsigned value) {
    static const char table[] =
        "@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_ !\"#$%&'()*+,-./0123456789:;<=>?";
    return table[value & 0x3FU];
}

std::string read_ais_sixbit_text(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t char_count) {
    std::string value;
    value.reserve(char_count);
    for (std::size_t index = 0; index < char_count; ++index) {
        unsigned symbol = 0;
        if (!read_bits(bits, offset + index * 6U, 6, symbol)) {
            break;
        }
        value.push_back(ais_sixbit_char(symbol));
    }
    return trim_ais_text(value);
}

std::string ais_message_profile(unsigned message_type) {
    switch (message_type) {
    case 4:
        return "Base_Station_Report";
    case 1:
    case 2:
    case 3:
        return "ClassA_Position_Report";
    case 11:
        return "UTC_Date_Response";
    case 5:
        return "Static_and_Voyage_Data";
    case 18:
        return "ClassB_Position_Report";
    case 19:
        return "ClassB_Extended_Position_Report";
    case 21:
        return "Aid_To_Navigation_Report";
    case 24:
        return "ClassB_Static_Data";
    case 27:
        return "LongRange_Position_Report";
    default:
        return "AIS_Message_Generic";
    }
}

std::string ais_aid_type_name(unsigned aid_type) {
    switch (aid_type) {
    case 0:
        return "Default_No_AtoN";
    case 1:
        return "Reference_Point";
    case 2:
        return "RACON";
    case 3:
        return "Fixed_Off_Shore_Structure";
    case 5:
        return "Light_Without_Sectors";
    case 6:
        return "Light_With_Sectors";
    case 7:
        return "Leading_Light_Front";
    case 8:
        return "Leading_Light_Rear";
    case 9:
        return "Beacon_Cardinal_N";
    case 10:
        return "Beacon_Cardinal_E";
    case 11:
        return "Beacon_Cardinal_S";
    case 12:
        return "Beacon_Cardinal_W";
    case 13:
        return "Beacon_Port_Hand";
    case 14:
        return "Beacon_Starboard_Hand";
    case 15:
        return "Beacon_Preferred_Channel_Port";
    case 16:
        return "Beacon_Preferred_Channel_Starboard";
    case 17:
        return "Beacon_Isolated_Danger";
    case 18:
        return "Beacon_Safe_Water";
    case 19:
        return "Beacon_Special_Mark";
    case 20:
        return "Cardinal_Mark_N";
    case 21:
        return "Cardinal_Mark_E";
    case 22:
        return "Cardinal_Mark_S";
    case 23:
        return "Cardinal_Mark_W";
    case 24:
        return "Port_Hand_Mark";
    case 25:
        return "Starboard_Hand_Mark";
    case 26:
        return "Preferred_Channel_Port";
    case 27:
        return "Preferred_Channel_Starboard";
    case 28:
        return "Isolated_Danger";
    case 29:
        return "Safe_Water";
    case 30:
        return "Special_Mark";
    case 31:
        return "Light_Vessel_or_LANBY_or_Rigs";
    default:
        return "Reserved";
    }
}

std::string ais_navigation_status_name(unsigned nav_status) {
    switch (nav_status) {
    case 0:
        return "under_way_using_engine";
    case 1:
        return "at_anchor";
    case 2:
        return "not_under_command";
    case 3:
        return "restricted_maneuverability";
    case 4:
        return "constrained_by_draught";
    case 5:
        return "moored";
    case 6:
        return "aground";
    case 7:
        return "engaged_in_fishing";
    case 8:
        return "under_way_sailing";
    case 15:
        return "not_defined";
    default:
        return "reserved";
    }
}

std::string ais_ship_type_name(unsigned ship_type) {
    if (ship_type == 0U) {
        return "not_available";
    }
    if (ship_type >= 20U && ship_type <= 29U) {
        return "wing_in_ground";
    }
    if (ship_type == 30U) {
        return "fishing";
    }
    if (ship_type == 31U || ship_type == 32U) {
        return "towing";
    }
    if (ship_type == 33U) {
        return "dredging_or_underwater_ops";
    }
    if (ship_type == 34U) {
        return "diving_ops";
    }
    if (ship_type == 35U) {
        return "military_ops";
    }
    if (ship_type == 36U) {
        return "sailing";
    }
    if (ship_type == 37U) {
        return "pleasure_craft";
    }
    if (ship_type >= 40U && ship_type <= 49U) {
        return "high_speed_craft";
    }
    if (ship_type >= 50U && ship_type <= 59U) {
        return "service_craft";
    }
    if (ship_type >= 60U && ship_type <= 69U) {
        return "passenger";
    }
    if (ship_type >= 70U && ship_type <= 79U) {
        return "cargo";
    }
    if (ship_type >= 80U && ship_type <= 89U) {
        return "tanker";
    }
    if (ship_type >= 90U && ship_type <= 99U) {
        return "other";
    }
    return "reserved";
}

std::string ais_epfd_name(unsigned epfd_type) {
    switch (epfd_type) {
    case 0:
        return "undefined";
    case 1:
        return "GPS";
    case 2:
        return "GLONASS";
    case 3:
        return "combined_GPS_GLONASS";
    case 4:
        return "Loran_C";
    case 5:
        return "Chayka";
    case 6:
        return "integrated_navigation_system";
    case 7:
        return "surveyed";
    case 8:
        return "Galileo";
    default:
        return "reserved";
    }
}

std::string ais_static_part_name(unsigned part_number) {
    switch (part_number) {
    case 0:
        return "PartA_VesselName";
    case 1:
        return "PartB_VesselDetails";
    default:
        return "Reserved";
    }
}

std::string ais_station_type_for_message(unsigned message_type, unsigned part_number) {
    switch (message_type) {
    case 4:
        return "BaseStation_UTCReport";
    case 11:
        return "BaseStation_UTCResponse";
    case 18:
        return "ClassB_Position";
    case 19:
        return "ClassB_ExtendedPosition";
    case 21:
        return "AidToNavigation";
    case 24:
        return part_number == 0U ? "ClassB_StaticPartA" : "ClassB_StaticPartB";
    case 27:
        return "LongRange_Position";
    default:
        return "Generic";
    }
}

std::string gps_lnav_subframe_name(unsigned subframe_id) {
    switch (subframe_id) {
    case 1:
        return "Clock_and_SV_Health";
    case 2:
        return "Ephemeris_1";
    case 3:
        return "Ephemeris_2";
    case 4:
        return "Almanac_or_Special";
    case 5:
        return "Almanac_and_Health";
    default:
        return "Reserved_or_Unknown";
    }
}

std::string cospas_beacon_format_name(unsigned format_flag) {
    return format_flag == 0U ? "short_message_or_location_protocol"
                             : "long_message_protocol";
}

std::string cospas_beacon_message_length_class(unsigned format_flag) {
    return format_flag == 0U ? "short_message" : "long_message";
}

std::string cospas_beacon_registry_key(
    unsigned format_flag,
    unsigned beacon_country_code,
    unsigned beacon_protocol_code,
    unsigned beacon_serial_fragment) {
    return "COSPAS_FMT" + std::to_string(format_flag) +
           "_MID" + std::to_string(beacon_country_code) +
           "_PROTO" + std::to_string(beacon_protocol_code) +
           "_SER" + std::to_string(beacon_serial_fragment);
}

double gnss_chip_rate_hz(
    const std::string& constellation_hint,
    const std::string& message_family_hint,
    const std::string& navigation_band) {
    if (message_family_hint.find("GPS") != std::string::npos ||
        constellation_hint.find("GPS") != std::string::npos ||
        constellation_hint.find("Galileo") != std::string::npos ||
        constellation_hint.find("Beidou") != std::string::npos ||
        navigation_band == "L1_E1_B1" ||
        navigation_band == "L2") {
        return 1.023e6;
    }
    return 0.0;
}

std::string ccsds_transfer_frame_profile(unsigned version) {
    switch (version) {
    case 0:
        return "TM_TransferFrame";
    case 1:
        return "AOS_or_non_TM_version";
    default:
        return "Reserved_or_extended_version";
    }
}

std::string ccsds_transfer_domain_hint(unsigned version) {
    switch (version) {
    case 0:
        return "TM_CCSDS_133_0";
    case 1:
        return "AOS_or_USLP_candidate";
    default:
        return "Extended_or_Proprietary";
    }
}

std::string ccsds_first_header_pointer_state(unsigned first_header_pointer) {
    if (first_header_pointer == 0x7FFU) {
        return "no_packet_header";
    }
    if (first_header_pointer == 0x7FEU) {
        return "idle_data_only";
    }
    return "packet_header_present";
}

std::string ccsds_sequence_flags_name(unsigned sequence_flags) {
    switch (sequence_flags) {
    case 0:
        return "continuation_segment";
    case 1:
        return "first_segment";
    case 2:
        return "last_segment";
    case 3:
        return "unsegmented";
    default:
        return "reserved";
    }
}

std::string ccsds_sequence_role_name(unsigned sequence_flags) {
    switch (sequence_flags) {
    case 0:
        return "continuation_packet_segment";
    case 1:
        return "first_packet_segment";
    case 2:
        return "last_packet_segment";
    case 3:
        return "unsegmented_packet";
    default:
        return "reserved_segment_role";
    }
}

std::string ccsds_segment_length_hint(
    unsigned segment_length_id,
    unsigned first_header_pointer) {
    if (first_header_pointer == 0x7FEU) {
        return "idle_data_zone";
    }
    if (first_header_pointer == 0x7FFU) {
        return "no_space_packet_header";
    }
    switch (segment_length_id) {
    case 3:
        return "packet_or_unsegmented_zone";
    case 1:
    case 2:
        return "segmented_packet_zone";
    default:
        return "length_delimited_zone";
    }
}

std::size_t periodic_sync_slots_visible(
    std::size_t payload_bits,
    std::size_t start_offset_bits,
    std::size_t stride_bits) {
    if (payload_bits <= start_offset_bits || stride_bits == 0) {
        return 0;
    }
    return 1U + (payload_bits - start_offset_bits - 1U) / stride_bits;
}

std::size_t periodic_sync_matches(
    const std::vector<int>& bits,
    std::size_t offset,
    std::size_t payload_bit_length,
    std::size_t start_offset_bits,
    std::size_t stride_bits,
    unsigned expected_sync_byte,
    std::size_t max_checks) {
    if (stride_bits == 0 || max_checks == 0) {
        return 0;
    }

    std::size_t matches = 0;
    const std::size_t payload_end = std::min(bits.size(), offset + payload_bit_length);
    for (std::size_t index = 0; index < max_checks; ++index) {
        const std::size_t byte_offset = offset + start_offset_bits + index * stride_bits;
        if (byte_offset + 8U > payload_end) {
            break;
        }
        unsigned sync_value = 0;
        if (!read_bits(bits, byte_offset, 8, sync_value)) {
            break;
        }
        if (sync_value == expected_sync_byte) {
            ++matches;
        }
    }
    return matches;
}

std::string infer_navigation_constellation_hint(
    const std::string& signal_system_hint,
    const std::string& navigation_band) {
    const bool has_gps = signal_system_hint.find("GPS") != std::string::npos;
    const bool has_galileo = signal_system_hint.find("Galileo") != std::string::npos;
    const bool has_glonass = signal_system_hint.find("Glonass") != std::string::npos;
    const bool has_beidou =
        signal_system_hint.find("Beidou") != std::string::npos ||
        signal_system_hint.find("BeiDou") != std::string::npos ||
        signal_system_hint.find("BDS") != std::string::npos;

    int families = 0;
    families += has_gps ? 1 : 0;
    families += has_galileo ? 1 : 0;
    families += has_glonass ? 1 : 0;
    families += has_beidou ? 1 : 0;
    if (families > 1) {
        return "MultiGNSS";
    }
    if (has_gps) {
        return "GPS";
    }
    if (has_galileo) {
        return "Galileo";
    }
    if (has_glonass) {
        return "GLONASS";
    }
    if (has_beidou) {
        return "BeiDou";
    }

    if (navigation_band == "GLO_L1") {
        return "GLONASS";
    }
    if (navigation_band == "B3") {
        return "BeiDou";
    }
    if (navigation_band == "L5_E5") {
        return "GPS_Galileo";
    }
    if (navigation_band == "L2_B2") {
        return "GPS_BeiDou";
    }
    if (navigation_band == "L1_E1_B1") {
        return "GPS_Galileo_BeiDou_overlap";
    }
    return "GNSS_unknown";
}

std::string infer_navigation_prn_family_hint(
    const std::string& constellation_hint,
    const std::string& signal_system_hint) {
    if (constellation_hint == "GPS") {
        return "GPS_CA_PY_LM_PRN";
    }
    if (constellation_hint == "Galileo") {
        return "Galileo_E1B_E1C_E5_PRN";
    }
    if (constellation_hint == "GLONASS" || signal_system_hint.find("FDMA") != std::string::npos) {
        return "GLONASS_FDMA_slot_or_CDMA_code";
    }
    if (constellation_hint == "BeiDou") {
        return "BeiDou_B1I_B1C_B2I_B3I_PRN";
    }
    if (constellation_hint == "MultiGNSS" || constellation_hint.find("overlap") != std::string::npos) {
        return "MultiGNSS_PRN_family";
    }
    return "GNSS_PRN_family_unknown";
}

std::string infer_navigation_message_family_hint(
    const std::string& constellation_hint,
    const std::string& signal_system_hint) {
    if (constellation_hint == "GPS") {
        return "GPS_LNAV_CNAV_CNAV2";
    }
    if (constellation_hint == "Galileo") {
        return "Galileo_I_NAV_F_NAV_C_NAV";
    }
    if (constellation_hint == "GLONASS" || signal_system_hint.find("Glonass") != std::string::npos) {
        return "GLONASS_navigation_strings";
    }
    if (constellation_hint == "BeiDou") {
        return "BeiDou_D1_D2_CNAV";
    }
    if (constellation_hint == "MultiGNSS" || constellation_hint.find("overlap") != std::string::npos) {
        return "Mixed_GNSS_navigation_message_family";
    }
    return "GNSS_navigation_message_after_tracking_lock";
}

double estimate_navigation_doppler_search_window_hz(
    const TargetReport& report,
    const std::string& navigation_band) {
    const double offset_hz = std::abs(report.constellation_features.frequency_offset_hz);
    const double coherence = std::clamp(report.constellation_features.frequency_coherence, 0.0, 1.0);
    double window_hz = std::max(2500.0, 2.0 * offset_hz + 1200.0 + (1.0 - coherence) * 2400.0);
    if (navigation_band == "GLO_L1") {
        window_hz += 1400.0;
    } else if (navigation_band == "L5_E5") {
        window_hz += 800.0;
    }
    return std::clamp(window_hz, 2500.0, 18000.0);
}

double infer_navigation_code_period_hint_ms(const std::string& navigation_band) {
    if (navigation_band == "L5_E5") {
        return 4.0;
    }
    if (navigation_band == "L2_B2" || navigation_band == "B3") {
        return 2.0;
    }
    return 1.0;
}

std::size_t estimate_navigation_code_phase_span_chips(
    double bandwidth_hz,
    const std::string& navigation_band) {
    if (navigation_band == "L5_E5") {
        return 10230;
    }
    if (navigation_band == "GLO_L1") {
        return 5110;
    }
    if (bandwidth_hz >= 30.0e6) {
        return 10230;
    }
    if (bandwidth_hz >= 15.0e6) {
        return 4092;
    }
    if (bandwidth_hz > 0.0) {
        return 2046;
    }
    return 1023;
}

double estimate_navigation_coherent_integration_ms(
    const TargetReport& report,
    const FrameSyncMatch& match) {
    const double coherence = std::clamp(report.constellation_features.frequency_coherence, 0.0, 1.0);
    if (match.confidence >= 0.84 && coherence >= 0.70) {
        return 10.0;
    }
    if (match.confidence >= 0.68 && coherence >= 0.50) {
        return 4.0;
    }
    if (report.parameters.bandwidth_hz >= 30.0e6) {
        return 2.0;
    }
    return 1.0;
}

std::size_t estimate_navigation_noncoherent_accumulations(
    const TargetReport& report,
    const FrameSyncMatch& match) {
    const double coherence = std::clamp(report.constellation_features.frequency_coherence, 0.0, 1.0);
    if (match.confidence >= 0.82 && coherence >= 0.65) {
        return 2;
    }
    if (match.confidence >= 0.62 && coherence >= 0.45) {
        return 4;
    }
    if (match.confidence >= 0.45) {
        return 8;
    }
    return 12;
}

std::string infer_navigation_handoff_readiness(
    const FrameSyncMatch& match,
    bool has_iq,
    bool handoff_valid,
    std::size_t handoff_bits) {
    if (has_iq && handoff_valid && handoff_bits >= 256 && match.payload_coverage >= 0.60) {
        return "ready_iq_and_bits";
    }
    if (has_iq && handoff_valid && handoff_bits >= 96) {
        return "iq_primary_bits_partial";
    }
    if (has_iq) {
        return "iq_only_entry";
    }
    if (handoff_valid && handoff_bits >= 192) {
        return "bits_only_coarse_entry";
    }
    if (handoff_valid) {
        return "bits_fragmentary";
    }
    return "not_ready";
}

double navigation_acquisition_score(
    const TargetReport& report,
    const FrameSyncMatch& match,
    bool has_iq) {
    const double coherence = std::clamp(report.constellation_features.frequency_coherence, 0.0, 1.0);
    const double iq_score =
        has_iq
            ? std::clamp(
                  static_cast<double>(std::min<std::size_t>(report.iq_capture.samples.size(), 4096U)) / 4096.0,
                  0.0,
                  1.0)
            : 0.0;
    const double bit_score =
        report.protocol.handoff.valid
            ? std::clamp(
                  static_cast<double>(std::min<std::size_t>(report.protocol.handoff.bit_count, 1024U)) / 1024.0,
                  0.0,
                  1.0)
            : 0.0;
    return std::clamp(
        0.42 * std::clamp(match.confidence, 0.0, 1.0) +
            0.22 * std::clamp(match.payload_coverage, 0.0, 1.0) +
            0.18 * coherence +
            0.10 * iq_score +
            0.08 * bit_score,
        0.0,
        1.0);
}

std::string infer_navigation_acquisition_grade(double score) {
    if (score >= 0.85) {
        return "A";
    }
    if (score >= 0.70) {
        return "B";
    }
    if (score >= 0.50) {
        return "C";
    }
    return "D";
}

std::string infer_ofdm_provider_hint(
    const std::string& signal_system_hint,
    double center_frequency_hz,
    double bandwidth_hz) {
    if (signal_system_hint.find("OneWeb") != std::string::npos) {
        return "OneWeb";
    }
    if (signal_system_hint.find("Starlink") != std::string::npos) {
        return "Starlink";
    }
    if (signal_system_hint.find("Kuiper") != std::string::npos) {
        return "Kuiper";
    }
    if (signal_system_hint.find("Telesat") != std::string::npos) {
        return "Telesat_Lightspeed";
    }

    if (center_frequency_hz >= 17700.0e6 && center_frequency_hz <= 32300.0e6) {
        return bandwidth_hz >= 250.0e6
                   ? "Starlink_or_Kuiper_or_Telesat"
                   : "Ka_OFDM_provider_unknown";
    }
    if (center_frequency_hz >= 10600.0e6 && center_frequency_hz <= 12800.0e6) {
        return bandwidth_hz >= 180.0e6
                   ? "OneWeb_or_Starlink"
                   : "Ku_OFDM_provider_unknown";
    }
    return "LEO_HTS_OFDM_unknown";
}

std::string infer_ofdm_network_cluster_hint(
    const std::string& provider_hint,
    double center_frequency_hz,
    double bandwidth_hz) {
    const bool ka = center_frequency_hz >= 17700.0e6 && center_frequency_hz <= 32300.0e6;
    const bool ku = center_frequency_hz >= 10600.0e6 && center_frequency_hz <= 12800.0e6;
    if (provider_hint == "OneWeb") {
        return "OneWeb_Ku_LEO_cluster";
    }
    if (provider_hint == "Starlink") {
        return ka ? "Starlink_Ka_gateway_cluster" : "Starlink_Ku_user_cluster";
    }
    if (provider_hint == "Kuiper") {
        return "Kuiper_Ka_LEO_cluster";
    }
    if (provider_hint == "Telesat_Lightspeed") {
        return "Telesat_Ka_multi_beam_cluster";
    }
    if (ka && bandwidth_hz >= 250.0e6) {
        return "Ka_LEO_ultrawide_cluster";
    }
    if (ka) {
        return "Ka_broadband_cluster";
    }
    if (ku && bandwidth_hz >= 180.0e6) {
        return "Ku_LEO_wide_cluster";
    }
    if (ku) {
        return "Ku_broadband_cluster";
    }
    return "OFDM_cluster_unknown";
}

std::string infer_ofdm_beam_profile(
    const SignalCatalogMatch* signal_match,
    double bandwidth_hz) {
    if (signal_match != nullptr && signal_match->notes.find("multi_beam") != std::string::npos) {
        return "multi_beam_profile";
    }
    if (bandwidth_hz >= 500.0e6) {
        return "ultra_wide_multi_spot_beam";
    }
    if (bandwidth_hz >= 250.0e6) {
        return "wide_multi_spot_beam";
    }
    if (bandwidth_hz >= 120.0e6) {
        return "spot_beam_wide_channel";
    }
    return "regional_or_partial_beam";
}

std::string infer_ofdm_orbital_shell_hint(
    const std::string& provider_hint,
    double center_frequency_hz) {
    if (provider_hint == "Inmarsat_GX") {
        return "GEO_HTS_shell";
    }
    if (provider_hint == "OneWeb" || provider_hint == "Starlink" || provider_hint == "Kuiper" ||
        provider_hint == "Telesat_Lightspeed") {
        return "LEO_broadband_shell";
    }
    if (center_frequency_hz >= 17700.0e6 && center_frequency_hz <= 32300.0e6) {
        return "Ka_broadband_shell";
    }
    if (center_frequency_hz >= 10600.0e6 && center_frequency_hz <= 12800.0e6) {
        return "Ku_broadband_shell";
    }
    return "Broadband_shell_unknown";
}

std::string infer_ofdm_grid_density_hint(
    std::size_t estimated_symbol_span_samples,
    double bandwidth_hz) {
    if (estimated_symbol_span_samples >= 64 || bandwidth_hz >= 250.0e6) {
        return "high_density_grid";
    }
    if (estimated_symbol_span_samples >= 24 || bandwidth_hz >= 80.0e6) {
        return "medium_density_grid";
    }
    if (estimated_symbol_span_samples > 0 || bandwidth_hz > 0.0) {
        return "coarse_density_grid";
    }
    return "grid_density_unknown";
}

std::string infer_ofdm_pilot_pattern_hint(
    std::size_t estimated_symbol_span_samples,
    double bandwidth_hz) {
    if (estimated_symbol_span_samples >= 64) {
        return "comb_pilot_dense";
    }
    if (estimated_symbol_span_samples >= 24 || bandwidth_hz >= 180.0e6) {
        return "comb_pilot_moderate";
    }
    if (estimated_symbol_span_samples > 0 || bandwidth_hz > 0.0) {
        return "pilot_pattern_sparse_or_unknown";
    }
    return "pilot_pattern_unresolved";
}

double estimate_ofdm_subcarrier_spacing_khz(
    double sample_rate_hz,
    std::size_t estimated_symbol_span_samples,
    double cp_ratio_hint) {
    if (sample_rate_hz <= 0.0 || estimated_symbol_span_samples == 0) {
        return 0.0;
    }
    double fft_length = static_cast<double>(estimated_symbol_span_samples) / (1.0 + cp_ratio_hint);
    if (fft_length < 8.0) {
        fft_length = static_cast<double>(estimated_symbol_span_samples);
    }
    const double spacing_hz = sample_rate_hz / fft_length;
    return spacing_hz / 1.0e3;
}

std::string infer_ofdm_frame_entry_readiness(
    const FrameSyncMatch& match,
    bool has_iq,
    std::size_t payload_window_bits) {
    const double payload_score = std::clamp(
        static_cast<double>(std::min<std::size_t>(payload_window_bits, 2048U)) / 2048.0,
        0.0,
        1.0);
    const double span_score = std::clamp(
        static_cast<double>(std::min<std::size_t>(match.estimated_symbol_span_samples, 256U)) / 256.0,
        0.0,
        1.0);
    const double readiness = std::clamp(
        0.50 * std::clamp(match.confidence, 0.0, 1.0) +
            0.24 * std::clamp(match.payload_coverage, 0.0, 1.0) +
            0.16 * payload_score +
            0.10 * span_score,
        0.0,
        1.0);

    if (has_iq && readiness >= 0.80) {
        return "ready_for_frame_entry";
    }
    if (has_iq && readiness >= 0.60) {
        return "coarse_frame_entry_ready";
    }
    if (has_iq && readiness >= 0.40) {
        return "partial_grid_lock";
    }
    return "search_only";
}

std::vector<int> payload_bits(
    const TargetReport& report,
    const FrameSyncMatch& match,
    std::size_t payload_offset_bits,
    std::size_t payload_length_bits) {
    if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.empty()) {
        return {};
    }

    const std::size_t begin = match.bit_offset + payload_offset_bits;
    if (begin >= report.protocol.handoff.hard_bits.size()) {
        return {};
    }

    const std::size_t end = std::min(
        report.protocol.handoff.hard_bits.size(),
        begin + payload_length_bits);
    return std::vector<int>(
        report.protocol.handoff.hard_bits.begin() + static_cast<std::ptrdiff_t>(begin),
        report.protocol.handoff.hard_bits.begin() + static_cast<std::ptrdiff_t>(end));
}

FrameParseResult parse_ais(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.path = DecodePathType::AISGMSK;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.bit_offset + match.matched_bits;
    result.payload_sample_offset = match.sample_offset;
    const auto& bits = report.protocol.handoff.hard_bits;
    const std::size_t message_start = result.payload_bit_offset;
    const std::size_t message_available_bits = available_bits(bits, message_start);
    result.payload_bit_length = message_available_bits;

    unsigned message_type = 0;
    unsigned repeat_indicator = 0;
    unsigned mmsi = 0;
    unsigned nav_status = 0;
    if (read_bits(bits, message_start, 6, message_type) &&
        read_bits(bits, message_start + 6, 2, repeat_indicator) &&
        read_bits(bits, message_start + 8, 30, mmsi)) {
        result.success = true;
        result.fields.push_back(make_field("message_type", std::to_string(message_type), 0.92));
        result.fields.push_back(make_field("repeat_indicator", std::to_string(repeat_indicator), 0.90));
        result.fields.push_back(make_field("mmsi", std::to_string(mmsi), 0.90));
        result.fields.push_back(make_field("mmsi_mid_prefix", std::to_string(mmsi / 1000000U), 0.80));
        result.fields.push_back(make_field("payload_bits_available", std::to_string(message_available_bits), 0.86));
        result.fields.push_back(make_field("message_profile", ais_message_profile(message_type), 0.84));
        if (message_available_bits > 38U) {
            result.fields.push_back(make_field(
                "message_body_preview_hex",
                bits_to_hex_string(bits, message_start + 38U, std::min<std::size_t>(64, message_available_bits - 38U)),
                0.72));
        }
        if (message_type >= 1U && message_type <= 3U &&
            read_bits(bits, message_start + 38, 4, nav_status)) {
            result.fields.push_back(make_field("navigation_status", std::to_string(nav_status), 0.80));
            result.fields.push_back(make_field("navigation_status_hint", ais_navigation_status_name(nav_status), 0.78));
        }

        if (message_type >= 1U && message_type <= 3U && message_available_bits >= 168U) {
            unsigned rate_of_turn = 0;
            unsigned sog = 0;
            unsigned position_accuracy = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned cog = 0;
            unsigned true_heading = 0;
            unsigned timestamp = 0;
            unsigned maneuver_indicator = 0;
            unsigned raim = 0;
            unsigned radio_status = 0;
            if (read_bits(bits, message_start + 42, 8, rate_of_turn) &&
                read_bits(bits, message_start + 50, 10, sog) &&
                read_bits(bits, message_start + 60, 1, position_accuracy) &&
                read_signed_bits(bits, message_start + 61, 28, longitude_raw) &&
                read_signed_bits(bits, message_start + 89, 27, latitude_raw) &&
                read_bits(bits, message_start + 116, 12, cog) &&
                read_bits(bits, message_start + 128, 9, true_heading) &&
                read_bits(bits, message_start + 137, 6, timestamp) &&
                read_bits(bits, message_start + 143, 2, maneuver_indicator) &&
                read_bits(bits, message_start + 148, 1, raim) &&
                read_bits(bits, message_start + 149, 19, radio_status)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108600000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54600000;
                result.fields.push_back(make_field("rate_of_turn_raw", std::to_string(rate_of_turn), 0.80));
                result.fields.push_back(make_field("speed_over_ground_raw", std::to_string(sog), 0.80));
                result.fields.push_back(make_field(
                    "speed_over_ground_knots",
                    sog < 1023U ? format_decimal(static_cast<double>(sog) / 10.0, 1) : "not_available",
                    sog < 1023U ? 0.82 : 0.54));
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.80));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600000.0, 6) : "not_available",
                    longitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600000.0, 6) : "not_available",
                    latitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field("course_over_ground_raw", std::to_string(cog), 0.78));
                result.fields.push_back(make_field(
                    "course_over_ground_deg",
                    cog < 3600U ? format_decimal(static_cast<double>(cog) / 10.0, 1) : "not_available",
                    cog < 3600U ? 0.78 : 0.52));
                result.fields.push_back(make_field("true_heading", std::to_string(true_heading), 0.78));
                result.fields.push_back(make_field("timestamp_second", std::to_string(timestamp), 0.78));
                result.fields.push_back(make_field("maneuver_indicator", std::to_string(maneuver_indicator), 0.74));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.74));
                result.fields.push_back(make_field("radio_status", format_hex(radio_status, 5), 0.72));
                result.fields.push_back(make_field(
                    "position_report_class",
                    "ClassA",
                    0.86));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.82 : 0.52));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.82 : 0.48));
            }
            append_deep_decode_fields(
                result,
                "ais_position_report_parsed",
                "ais_dynamic_navigation_message",
                "ais_navigation_state_ready",
                true,
                0.82);
            result.payload_bit_offset = message_start + 168;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message header and Class-A position-report fields after preamble/flag synchronization.";
        } else if ((message_type == 4U || message_type == 11U) && message_available_bits >= 168U) {
            unsigned utc_year = 0;
            unsigned utc_month = 0;
            unsigned utc_day = 0;
            unsigned utc_hour = 0;
            unsigned utc_minute = 0;
            unsigned utc_second = 0;
            unsigned position_accuracy = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned epfd_type = 0;
            unsigned raim = 0;
            unsigned radio_status = 0;
            if (read_bits(bits, message_start + 38U, 14, utc_year) &&
                read_bits(bits, message_start + 52U, 4, utc_month) &&
                read_bits(bits, message_start + 56U, 5, utc_day) &&
                read_bits(bits, message_start + 61U, 5, utc_hour) &&
                read_bits(bits, message_start + 66U, 6, utc_minute) &&
                read_bits(bits, message_start + 72U, 6, utc_second) &&
                read_bits(bits, message_start + 78U, 1, position_accuracy) &&
                read_signed_bits(bits, message_start + 79U, 28, longitude_raw) &&
                read_signed_bits(bits, message_start + 107U, 27, latitude_raw) &&
                read_bits(bits, message_start + 134U, 4, epfd_type) &&
                read_bits(bits, message_start + 148U, 1, raim) &&
                read_bits(bits, message_start + 149U, 19, radio_status)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108600000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54600000;
                const bool time_visible =
                    utc_year > 0U &&
                    utc_month >= 1U && utc_month <= 12U &&
                    utc_day >= 1U && utc_day <= 31U &&
                    utc_hour <= 23U &&
                    utc_minute <= 59U &&
                    utc_second <= 59U;
                result.fields.push_back(make_field(
                    "base_station_report_kind",
                    message_type == 4U ? "base_station_report" : "utc_date_response",
                    0.82));
                result.fields.push_back(make_field(
                    "station_type",
                    ais_station_type_for_message(message_type, 0U),
                    0.84));
                result.fields.push_back(make_field("utc_year", std::to_string(utc_year), 0.82));
                result.fields.push_back(make_field("utc_month", std::to_string(utc_month), 0.80));
                result.fields.push_back(make_field("utc_day", std::to_string(utc_day), 0.80));
                result.fields.push_back(make_field("utc_hour", std::to_string(utc_hour), 0.80));
                result.fields.push_back(make_field("utc_minute", std::to_string(utc_minute), 0.80));
                result.fields.push_back(make_field("utc_second", std::to_string(utc_second), 0.80));
                result.fields.push_back(make_field(
                    "utc_datetime_status",
                    time_visible ? "utc_datetime_visible" : "utc_datetime_partial_or_invalid",
                    time_visible ? 0.78 : 0.56));
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.80));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600000.0, 6) : "not_available",
                    longitude_valid ? 0.82 : 0.48));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600000.0, 6) : "not_available",
                    latitude_valid ? 0.82 : 0.48));
                result.fields.push_back(make_field("epfd_type", std::to_string(epfd_type), 0.76));
                result.fields.push_back(make_field("epfd_type_hint", ais_epfd_name(epfd_type), 0.74));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.72));
                result.fields.push_back(make_field("radio_status", format_hex(radio_status, 5), 0.72));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.80 : 0.50));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.80 : 0.46));
                result.fields.push_back(make_field(
                    "utc_datetime_ready",
                    yes_no(time_visible),
                    time_visible ? 0.78 : 0.52));
            }
            append_deep_decode_fields(
                result,
                "ais_base_station_report_parsed",
                "ais_base_station_time_position_message",
                "ais_base_station_time_position_ready",
                true,
                0.82);
            result.payload_bit_offset = message_start + 168U;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS base-station UTC/date response fields after preamble/flag synchronization.";
        } else if (message_type == 18U && message_available_bits >= 168U) {
            unsigned reserved = 0;
            unsigned sog = 0;
            unsigned position_accuracy = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned cog = 0;
            unsigned true_heading = 0;
            unsigned timestamp = 0;
            unsigned regional_reserved = 0;
            unsigned cs_unit = 0;
            unsigned display_flag = 0;
            unsigned dsc_flag = 0;
            unsigned band_flag = 0;
            unsigned message22_flag = 0;
            unsigned assigned_mode = 0;
            unsigned raim = 0;
            unsigned radio_status = 0;
            if (read_bits(bits, message_start + 38, 8, reserved) &&
                read_bits(bits, message_start + 46, 10, sog) &&
                read_bits(bits, message_start + 56, 1, position_accuracy) &&
                read_signed_bits(bits, message_start + 57, 28, longitude_raw) &&
                read_signed_bits(bits, message_start + 85, 27, latitude_raw) &&
                read_bits(bits, message_start + 112, 12, cog) &&
                read_bits(bits, message_start + 124, 9, true_heading) &&
                read_bits(bits, message_start + 133, 6, timestamp) &&
                read_bits(bits, message_start + 139, 2, regional_reserved) &&
                read_bits(bits, message_start + 141, 1, cs_unit) &&
                read_bits(bits, message_start + 142, 1, display_flag) &&
                read_bits(bits, message_start + 143, 1, dsc_flag) &&
                read_bits(bits, message_start + 144, 1, band_flag) &&
                read_bits(bits, message_start + 145, 1, message22_flag) &&
                read_bits(bits, message_start + 146, 1, assigned_mode) &&
                read_bits(bits, message_start + 147, 1, raim) &&
                read_bits(bits, message_start + 148, 20, radio_status)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108600000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54600000;
                result.fields.push_back(make_field("reserved_state", format_hex(reserved, 2), 0.70));
                result.fields.push_back(make_field("speed_over_ground_raw", std::to_string(sog), 0.80));
                result.fields.push_back(make_field(
                    "speed_over_ground_knots",
                    sog < 1023U ? format_decimal(static_cast<double>(sog) / 10.0, 1) : "not_available",
                    sog < 1023U ? 0.82 : 0.54));
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.80));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600000.0, 6) : "not_available",
                    longitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600000.0, 6) : "not_available",
                    latitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field("course_over_ground_raw", std::to_string(cog), 0.78));
                result.fields.push_back(make_field(
                    "course_over_ground_deg",
                    cog < 3600U ? format_decimal(static_cast<double>(cog) / 10.0, 1) : "not_available",
                    cog < 3600U ? 0.78 : 0.52));
                result.fields.push_back(make_field("true_heading", std::to_string(true_heading), 0.78));
                result.fields.push_back(make_field("timestamp_second", std::to_string(timestamp), 0.78));
                result.fields.push_back(make_field("regional_reserved", std::to_string(regional_reserved), 0.70));
                result.fields.push_back(make_field("class_b_unit_flag", yes_no(cs_unit != 0U), 0.74));
                result.fields.push_back(make_field("display_flag", yes_no(display_flag != 0U), 0.72));
                result.fields.push_back(make_field("dsc_flag", yes_no(dsc_flag != 0U), 0.72));
                result.fields.push_back(make_field("band_flag", yes_no(band_flag != 0U), 0.72));
                result.fields.push_back(make_field("message22_flag", yes_no(message22_flag != 0U), 0.72));
                result.fields.push_back(make_field("assigned_mode_flag", yes_no(assigned_mode != 0U), 0.72));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.74));
                result.fields.push_back(make_field("radio_status", format_hex(radio_status, 5), 0.72));
                result.fields.push_back(make_field("position_report_class", "ClassB", 0.86));
                result.fields.push_back(make_field(
                    "station_type",
                    ais_station_type_for_message(message_type, 0U),
                    0.84));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.82 : 0.52));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.82 : 0.48));
            }
            append_deep_decode_fields(
                result,
                "ais_classb_position_report_parsed",
                "ais_classb_navigation_message",
                "ais_navigation_state_ready",
                true,
                0.82);
            result.payload_bit_offset = message_start + 168;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message header and Class-B position-report fields after preamble/flag synchronization.";
        } else if (message_type == 19U && message_available_bits >= 312U) {
            unsigned reserved = 0;
            unsigned sog = 0;
            unsigned position_accuracy = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned cog = 0;
            unsigned true_heading = 0;
            unsigned timestamp = 0;
            unsigned regional_reserved = 0;
            unsigned ship_type = 0;
            unsigned dimension_to_bow = 0;
            unsigned dimension_to_stern = 0;
            unsigned dimension_to_port = 0;
            unsigned dimension_to_starboard = 0;
            unsigned epfd_type = 0;
            unsigned raim = 0;
            unsigned dte = 0;
            unsigned assigned_mode = 0;
            const std::string vessel_name = read_ais_sixbit_text(bits, message_start + 143, 20);
            if (read_bits(bits, message_start + 38, 8, reserved) &&
                read_bits(bits, message_start + 46, 10, sog) &&
                read_bits(bits, message_start + 56, 1, position_accuracy) &&
                read_signed_bits(bits, message_start + 57, 28, longitude_raw) &&
                read_signed_bits(bits, message_start + 85, 27, latitude_raw) &&
                read_bits(bits, message_start + 112, 12, cog) &&
                read_bits(bits, message_start + 124, 9, true_heading) &&
                read_bits(bits, message_start + 133, 6, timestamp) &&
                read_bits(bits, message_start + 139, 4, regional_reserved) &&
                read_bits(bits, message_start + 263, 8, ship_type) &&
                read_bits(bits, message_start + 271, 9, dimension_to_bow) &&
                read_bits(bits, message_start + 280, 9, dimension_to_stern) &&
                read_bits(bits, message_start + 289, 6, dimension_to_port) &&
                read_bits(bits, message_start + 295, 6, dimension_to_starboard) &&
                read_bits(bits, message_start + 301, 4, epfd_type) &&
                read_bits(bits, message_start + 305, 1, raim) &&
                read_bits(bits, message_start + 306, 1, dte) &&
                read_bits(bits, message_start + 307, 1, assigned_mode)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108600000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54600000;
                result.fields.push_back(make_field("reserved_state", format_hex(reserved, 2), 0.70));
                result.fields.push_back(make_field("speed_over_ground_raw", std::to_string(sog), 0.80));
                result.fields.push_back(make_field(
                    "speed_over_ground_knots",
                    sog < 1023U ? format_decimal(static_cast<double>(sog) / 10.0, 1) : "not_available",
                    sog < 1023U ? 0.82 : 0.54));
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.80));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600000.0, 6) : "not_available",
                    longitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600000.0, 6) : "not_available",
                    latitude_valid ? 0.84 : 0.50));
                result.fields.push_back(make_field("course_over_ground_raw", std::to_string(cog), 0.78));
                result.fields.push_back(make_field(
                    "course_over_ground_deg",
                    cog < 3600U ? format_decimal(static_cast<double>(cog) / 10.0, 1) : "not_available",
                    cog < 3600U ? 0.78 : 0.52));
                result.fields.push_back(make_field("true_heading", std::to_string(true_heading), 0.78));
                result.fields.push_back(make_field("timestamp_second", std::to_string(timestamp), 0.78));
                result.fields.push_back(make_field("regional_reserved", std::to_string(regional_reserved), 0.70));
                result.fields.push_back(make_field("vessel_name", vessel_name.empty() ? "Unknown" : vessel_name, vessel_name.empty() ? 0.40 : 0.82));
                result.fields.push_back(make_field("ship_type_code", std::to_string(ship_type), 0.80));
                result.fields.push_back(make_field("ship_type_hint", ais_ship_type_name(ship_type), 0.78));
                result.fields.push_back(make_field("dimension_to_bow_m", std::to_string(dimension_to_bow), 0.78));
                result.fields.push_back(make_field("dimension_to_stern_m", std::to_string(dimension_to_stern), 0.78));
                result.fields.push_back(make_field("dimension_to_port_m", std::to_string(dimension_to_port), 0.76));
                result.fields.push_back(make_field("dimension_to_starboard_m", std::to_string(dimension_to_starboard), 0.76));
                result.fields.push_back(make_field("epfd_type", std::to_string(epfd_type), 0.76));
                result.fields.push_back(make_field("epfd_type_hint", ais_epfd_name(epfd_type), 0.74));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.72));
                result.fields.push_back(make_field("data_terminal_ready", dte == 0U ? "yes" : "no", 0.72));
                result.fields.push_back(make_field("assigned_mode_flag", yes_no(assigned_mode != 0U), 0.72));
                result.fields.push_back(make_field("position_report_class", "ClassB_Extended", 0.84));
                result.fields.push_back(make_field("station_type", "ClassB_ExtendedPosition", 0.82));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.82 : 0.52));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.82 : 0.48));
            }
            append_deep_decode_fields(
                result,
                "ais_classb_extended_report_parsed",
                "ais_classb_extended_navigation_message",
                "ais_vessel_registry_ready",
                true,
                0.82);
            result.payload_bit_offset = message_start + 312U;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message type 19 extended Class-B position fields after preamble/flag synchronization.";
        } else if (message_type == 21U && message_available_bits >= 272U) {
            unsigned aid_type = 0;
            unsigned position_accuracy = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned dimension_to_bow = 0;
            unsigned dimension_to_stern = 0;
            unsigned dimension_to_port = 0;
            unsigned dimension_to_starboard = 0;
            unsigned epfd_type = 0;
            unsigned utc_second = 0;
            unsigned off_position = 0;
            unsigned regional_reserved = 0;
            unsigned raim = 0;
            unsigned virtual_aid = 0;
            unsigned assigned_mode = 0;
            const std::string aid_name = read_ais_sixbit_text(bits, message_start + 43U, 20U);
            if (read_bits(bits, message_start + 38U, 5, aid_type) &&
                read_bits(bits, message_start + 163U, 1, position_accuracy) &&
                read_signed_bits(bits, message_start + 164U, 28, longitude_raw) &&
                read_signed_bits(bits, message_start + 192U, 27, latitude_raw) &&
                read_bits(bits, message_start + 219U, 9, dimension_to_bow) &&
                read_bits(bits, message_start + 228U, 9, dimension_to_stern) &&
                read_bits(bits, message_start + 237U, 6, dimension_to_port) &&
                read_bits(bits, message_start + 243U, 6, dimension_to_starboard) &&
                read_bits(bits, message_start + 249U, 4, epfd_type) &&
                read_bits(bits, message_start + 253U, 6, utc_second) &&
                read_bits(bits, message_start + 259U, 1, off_position) &&
                read_bits(bits, message_start + 260U, 8, regional_reserved) &&
                read_bits(bits, message_start + 268U, 1, raim) &&
                read_bits(bits, message_start + 269U, 1, virtual_aid) &&
                read_bits(bits, message_start + 270U, 1, assigned_mode)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108600000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54600000;
                result.fields.push_back(make_field("aton_type_code", std::to_string(aid_type), 0.80));
                result.fields.push_back(make_field("aton_type_hint", ais_aid_type_name(aid_type), 0.78));
                result.fields.push_back(make_field("aton_name", aid_name.empty() ? "Unknown" : aid_name, aid_name.empty() ? 0.40 : 0.82));
                if (message_available_bits >= 356U) {
                    const std::string extension_name = read_ais_sixbit_text(bits, message_start + 272U, 14U);
                    if (!extension_name.empty()) {
                        result.fields.push_back(make_field("aton_name_extension", extension_name, 0.72));
                    }
                }
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.78));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600000.0, 6) : "not_available",
                    longitude_valid ? 0.82 : 0.48));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600000.0, 6) : "not_available",
                    latitude_valid ? 0.82 : 0.48));
                result.fields.push_back(make_field("dimension_to_bow_m", std::to_string(dimension_to_bow), 0.74));
                result.fields.push_back(make_field("dimension_to_stern_m", std::to_string(dimension_to_stern), 0.74));
                result.fields.push_back(make_field("dimension_to_port_m", std::to_string(dimension_to_port), 0.72));
                result.fields.push_back(make_field("dimension_to_starboard_m", std::to_string(dimension_to_starboard), 0.72));
                result.fields.push_back(make_field(
                    "aton_dimension_length_m",
                    std::to_string(dimension_to_bow + dimension_to_stern),
                    0.70));
                result.fields.push_back(make_field(
                    "aton_dimension_width_m",
                    std::to_string(dimension_to_port + dimension_to_starboard),
                    0.68));
                result.fields.push_back(make_field("epfd_type", std::to_string(epfd_type), 0.74));
                result.fields.push_back(make_field("epfd_type_hint", ais_epfd_name(epfd_type), 0.72));
                result.fields.push_back(make_field("utc_second", std::to_string(utc_second), 0.70));
                result.fields.push_back(make_field("off_position_indicator", yes_no(off_position != 0U), 0.70));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.70));
                result.fields.push_back(make_field("virtual_aid_flag", yes_no(virtual_aid != 0U), 0.70));
                result.fields.push_back(make_field(
                    "virtual_aid_state",
                    virtual_aid != 0U ? "virtual_aid" : "physical_aid",
                    0.68));
                result.fields.push_back(make_field("assigned_mode_flag", yes_no(assigned_mode != 0U), 0.70));
                result.fields.push_back(make_field("regional_reserved", std::to_string(regional_reserved), 0.66));
                result.fields.push_back(make_field("station_type", ais_station_type_for_message(message_type, 0U), 0.80));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.80 : 0.50));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.80 : 0.46));
                if (message_available_bits >= 356U) {
                    const std::string extension_name = read_ais_sixbit_text(bits, message_start + 272U, 14U);
                    const std::string aton_name_full = extension_name.empty() ? aid_name : (aid_name + " " + extension_name);
                    result.fields.push_back(make_field("aton_name_full", aton_name_full.empty() ? "Unknown" : aton_name_full, aton_name_full.empty() ? 0.40 : 0.76));
                } else if (!aid_name.empty()) {
                    result.fields.push_back(make_field("aton_name_full", aid_name, 0.74));
                }
            }
            append_deep_decode_fields(
                result,
                "ais_aton_report_parsed",
                "ais_aid_to_navigation_message",
                "ais_aton_registry_ready",
                true,
                0.80);
            result.payload_bit_offset = message_start + std::min<std::size_t>(272U, message_available_bits);
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message type 21 Aid-to-Navigation fields after preamble/flag synchronization.";
        } else if (message_type == 27U && message_available_bits >= 96U) {
            unsigned position_accuracy = 0;
            unsigned raim = 0;
            unsigned long_range_nav_status = 0;
            int longitude_raw = 0;
            int latitude_raw = 0;
            unsigned sog = 0;
            unsigned cog = 0;
            unsigned gnss_status = 0;
            if (read_bits(bits, message_start + 38U, 1, position_accuracy) &&
                read_bits(bits, message_start + 39U, 1, raim) &&
                read_bits(bits, message_start + 40U, 4, long_range_nav_status) &&
                read_signed_bits(bits, message_start + 44U, 18, longitude_raw) &&
                read_signed_bits(bits, message_start + 62U, 17, latitude_raw) &&
                read_bits(bits, message_start + 79U, 6, sog) &&
                read_bits(bits, message_start + 85U, 9, cog) &&
                read_bits(bits, message_start + 94U, 1, gnss_status)) {
                const bool longitude_valid = std::abs(longitude_raw) <= 108000;
                const bool latitude_valid = std::abs(latitude_raw) <= 54000;
                result.fields.push_back(make_field("position_accuracy", std::to_string(position_accuracy), 0.76));
                result.fields.push_back(make_field("navigation_status", std::to_string(long_range_nav_status), 0.74));
                result.fields.push_back(make_field("navigation_status_hint", ais_navigation_status_name(long_range_nav_status), 0.72));
                result.fields.push_back(make_field(
                    "longitude_deg",
                    longitude_valid ? format_decimal(static_cast<double>(longitude_raw) / 600.0, 5) : "not_available",
                    longitude_valid ? 0.80 : 0.48));
                result.fields.push_back(make_field(
                    "latitude_deg",
                    latitude_valid ? format_decimal(static_cast<double>(latitude_raw) / 600.0, 5) : "not_available",
                    latitude_valid ? 0.80 : 0.48));
                result.fields.push_back(make_field(
                    "speed_over_ground_knots",
                    sog < 63U ? std::to_string(sog) : "not_available",
                    sog < 63U ? 0.76 : 0.52));
                result.fields.push_back(make_field(
                    "course_over_ground_deg",
                    cog < 511U ? format_decimal(static_cast<double>(cog) / 2.0, 1) : "not_available",
                    cog < 511U ? 0.74 : 0.50));
                result.fields.push_back(make_field("raim_flag", std::to_string(raim), 0.70));
                result.fields.push_back(make_field("gnss_status_flag", std::to_string(gnss_status), 0.70));
                result.fields.push_back(make_field("station_type", ais_station_type_for_message(message_type, 0U), 0.78));
                result.fields.push_back(make_field(
                    "position_status",
                    longitude_valid && latitude_valid ? "position_valid" : "position_not_available",
                    longitude_valid && latitude_valid ? 0.78 : 0.48));
                result.fields.push_back(make_field(
                    "position_tuple_ready",
                    yes_no(longitude_valid && latitude_valid),
                    longitude_valid && latitude_valid ? 0.78 : 0.46));
                result.fields.push_back(make_field(
                    "gnss_status_hint",
                    gnss_status != 0U ? "gnss_fix_current" : "gnss_fix_latency_or_unknown",
                    0.66));
            }
            append_deep_decode_fields(
                result,
                "ais_long_range_report_parsed",
                "ais_long_range_navigation_message",
                "ais_long_range_router_ready",
                true,
                0.78);
            result.payload_bit_offset = message_start + 96U;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message type 27 long-range position fields after preamble/flag synchronization.";
        } else if (message_type == 5U && message_available_bits >= 424U) {
            unsigned ais_version = 0;
            unsigned imo_number = 0;
            unsigned ship_type = 0;
            unsigned dimension_to_bow = 0;
            unsigned dimension_to_stern = 0;
            unsigned dimension_to_port = 0;
            unsigned dimension_to_starboard = 0;
            unsigned epfd_type = 0;
            unsigned eta_month = 0;
            unsigned eta_day = 0;
            unsigned eta_hour = 0;
            unsigned eta_minute = 0;
            unsigned draught = 0;
            unsigned dte_flag = 0;
            const std::string call_sign = read_ais_sixbit_text(bits, message_start + 70, 7);
            const std::string vessel_name = read_ais_sixbit_text(bits, message_start + 112, 20);
            const std::string destination = read_ais_sixbit_text(bits, message_start + 302, 20);
            if (read_bits(bits, message_start + 38, 2, ais_version) &&
                read_bits(bits, message_start + 40, 30, imo_number) &&
                read_bits(bits, message_start + 232, 8, ship_type) &&
                read_bits(bits, message_start + 240, 9, dimension_to_bow) &&
                read_bits(bits, message_start + 249, 9, dimension_to_stern) &&
                read_bits(bits, message_start + 258, 6, dimension_to_port) &&
                read_bits(bits, message_start + 264, 6, dimension_to_starboard) &&
                read_bits(bits, message_start + 270, 4, epfd_type) &&
                read_bits(bits, message_start + 274, 4, eta_month) &&
                read_bits(bits, message_start + 278, 5, eta_day) &&
                read_bits(bits, message_start + 283, 5, eta_hour) &&
                read_bits(bits, message_start + 288, 6, eta_minute) &&
                read_bits(bits, message_start + 294, 8, draught) &&
                read_bits(bits, message_start + 422, 1, dte_flag)) {
                result.fields.push_back(make_field("ais_version", std::to_string(ais_version), 0.84));
                result.fields.push_back(make_field("imo_number", std::to_string(imo_number), 0.84));
                result.fields.push_back(make_field("call_sign", call_sign.empty() ? "Unknown" : call_sign, call_sign.empty() ? 0.40 : 0.84));
                result.fields.push_back(make_field("vessel_name", vessel_name.empty() ? "Unknown" : vessel_name, vessel_name.empty() ? 0.40 : 0.84));
                result.fields.push_back(make_field("ship_type_code", std::to_string(ship_type), 0.82));
                result.fields.push_back(make_field("ship_type_hint", ais_ship_type_name(ship_type), 0.80));
                result.fields.push_back(make_field("dimension_to_bow_m", std::to_string(dimension_to_bow), 0.80));
                result.fields.push_back(make_field("dimension_to_stern_m", std::to_string(dimension_to_stern), 0.80));
                result.fields.push_back(make_field("dimension_to_port_m", std::to_string(dimension_to_port), 0.78));
                result.fields.push_back(make_field("dimension_to_starboard_m", std::to_string(dimension_to_starboard), 0.78));
                result.fields.push_back(make_field("epfd_type", std::to_string(epfd_type), 0.78));
                result.fields.push_back(make_field("epfd_type_hint", ais_epfd_name(epfd_type), 0.76));
                result.fields.push_back(make_field("eta_month", std::to_string(eta_month), 0.74));
                result.fields.push_back(make_field("eta_day", std::to_string(eta_day), 0.74));
                result.fields.push_back(make_field("eta_hour", std::to_string(eta_hour), 0.74));
                result.fields.push_back(make_field("eta_minute", std::to_string(eta_minute), 0.74));
                result.fields.push_back(make_field(
                    "draught_m",
                    draught > 0U ? format_decimal(static_cast<double>(draught) / 10.0, 1) : "0.0",
                    0.74));
                result.fields.push_back(make_field("destination", destination.empty() ? "Unknown" : destination, destination.empty() ? 0.40 : 0.82));
                result.fields.push_back(make_field("data_terminal_ready", dte_flag == 0U ? "yes" : "no", 0.74));
                result.fields.push_back(make_field("station_type", "ClassA_StaticVoyage", 0.82));
            }
            append_deep_decode_fields(
                result,
                "ais_static_voyage_parsed",
                "ais_static_and_voyage_message",
                "ais_vessel_registry_ready",
                true,
                0.84);
            result.payload_bit_offset = message_start + 424;
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS message header and message-type-5 static/voyage fields after preamble/flag synchronization.";
        } else if (message_type == 24U && message_available_bits >= 40U) {
            unsigned part_number = 0;
            if (read_bits(bits, message_start + 38, 2, part_number)) {
                result.fields.push_back(make_field("static_report_part_number", std::to_string(part_number), 0.82));
                result.fields.push_back(make_field("static_report_part", ais_static_part_name(part_number), 0.80));
                result.fields.push_back(make_field("station_type", ais_station_type_for_message(message_type, part_number), 0.82));
                if (part_number == 0U && message_available_bits >= 160U) {
                    const std::string vessel_name = read_ais_sixbit_text(bits, message_start + 40, 20);
                    result.fields.push_back(make_field("vessel_name", vessel_name.empty() ? "Unknown" : vessel_name, vessel_name.empty() ? 0.40 : 0.84));
                    append_deep_decode_fields(
                        result,
                        "ais_classb_static_part_a_parsed",
                        "ais_classb_static_message",
                        "ais_vessel_registry_ready",
                        true,
                        0.82);
                    result.payload_bit_offset = message_start + 160U;
                    result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
                    result.note = "Parsed AIS message type 24 Part A vessel-name fields after preamble/flag synchronization.";
                } else if (part_number == 1U && message_available_bits >= 162U) {
                    unsigned ship_type = 0;
                    unsigned dimension_to_bow = 0;
                    unsigned dimension_to_stern = 0;
                    unsigned dimension_to_port = 0;
                    unsigned dimension_to_starboard = 0;
                    const std::string vendor_id = read_ais_sixbit_text(bits, message_start + 48, 7);
                    const std::string call_sign = read_ais_sixbit_text(bits, message_start + 90, 7);
                    if (read_bits(bits, message_start + 40, 8, ship_type) &&
                        read_bits(bits, message_start + 132, 9, dimension_to_bow) &&
                        read_bits(bits, message_start + 141, 9, dimension_to_stern) &&
                        read_bits(bits, message_start + 150, 6, dimension_to_port) &&
                        read_bits(bits, message_start + 156, 6, dimension_to_starboard)) {
                        result.fields.push_back(make_field("ship_type_code", std::to_string(ship_type), 0.82));
                        result.fields.push_back(make_field("ship_type_hint", ais_ship_type_name(ship_type), 0.80));
                        result.fields.push_back(make_field("vendor_id", vendor_id.empty() ? "Unknown" : vendor_id, vendor_id.empty() ? 0.40 : 0.78));
                        result.fields.push_back(make_field("call_sign", call_sign.empty() ? "Unknown" : call_sign, call_sign.empty() ? 0.40 : 0.80));
                        result.fields.push_back(make_field("dimension_to_bow_m", std::to_string(dimension_to_bow), 0.78));
                        result.fields.push_back(make_field("dimension_to_stern_m", std::to_string(dimension_to_stern), 0.78));
                        result.fields.push_back(make_field("dimension_to_port_m", std::to_string(dimension_to_port), 0.76));
                        result.fields.push_back(make_field("dimension_to_starboard_m", std::to_string(dimension_to_starboard), 0.76));
                    }
                    append_deep_decode_fields(
                        result,
                        "ais_classb_static_part_b_parsed",
                        "ais_classb_static_message",
                        "ais_vessel_registry_ready",
                        true,
                        0.82);
                    result.payload_bit_offset = message_start + 162U;
                    result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
                    result.note = "Parsed AIS message type 24 Part B vessel-detail fields after preamble/flag synchronization.";
                } else {
                    append_deep_decode_fields(
                        result,
                        "ais_classb_static_header_parsed",
                        "ais_classb_static_message",
                        "ais_vessel_registry_ready",
                        false,
                        0.58);
                    result.payload_bit_offset = message_start + 40U;
                    result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
                    result.note = "Parsed AIS type-24 header fields; static Part A/B body parsing requires more bits.";
                }
            }
        } else {
            append_deep_decode_fields(
                result,
                "ais_message_header_parsed",
                "ais_common_header",
                "ais_message_router_ready",
                false,
                0.58);
            result.payload_bit_offset = message_start + std::min<std::size_t>(38, message_available_bits);
            result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
            result.note = "Parsed AIS common header fields; message-specific body parsing requires more bits or a matching message profile.";
        }
    } else {
        result.note = "AIS sync matched, but not enough payload bits were available for header parsing.";
    }

    return result;
}

FrameParseResult parse_ccsds(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.path = DecodePathType::CCSDSTransferFrame;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.bit_offset + match.matched_bits;
    result.payload_sample_offset = match.sample_offset;
    const auto& bits = report.protocol.handoff.hard_bits;
    const std::size_t frame_start = result.payload_bit_offset;
    result.payload_bit_length = std::min<std::size_t>(48, available_bits(bits, frame_start));

    unsigned version = 0;
    if (!read_bits(bits, frame_start, 2, version)) {
        result.note = "CCSDS ASM matched, but not enough payload bits were available for transfer-frame version parsing.";
        return result;
    }

    if (version == 1U) {
        unsigned spacecraft_id_low = 0;
        unsigned vcid = 0;
        unsigned virtual_count = 0;
        unsigned replay_flag = 0;
        unsigned vc_count_cycle_use_flag = 0;
        unsigned scid_extension = 0;
        unsigned vc_count_cycle = 0;
        if (read_bits(bits, frame_start + 2U, 8U, spacecraft_id_low) &&
            read_bits(bits, frame_start + 10U, 6U, vcid) &&
            read_bits(bits, frame_start + 16U, 24U, virtual_count) &&
            read_bits(bits, frame_start + 40U, 1U, replay_flag) &&
            read_bits(bits, frame_start + 41U, 1U, vc_count_cycle_use_flag) &&
            read_bits(bits, frame_start + 42U, 2U, scid_extension) &&
            read_bits(bits, frame_start + 44U, 4U, vc_count_cycle)) {
            const unsigned spacecraft_id =
                scid_extension == 0U ? spacecraft_id_low
                                     : ((scid_extension & 0x3U) << 8U) | spacecraft_id_low;
            result.success = true;
            result.fields.push_back(make_field("transfer_frame_version", std::to_string(version), 0.92));
            result.fields.push_back(make_field("spacecraft_id", std::to_string(spacecraft_id), 0.90));
            result.fields.push_back(make_field("virtual_channel_id", std::to_string(vcid), 0.90));
            result.fields.push_back(make_field("transfer_frame_profile", ccsds_transfer_frame_profile(version), 0.86));
            result.fields.push_back(make_field("transfer_frame_domain_hint", ccsds_transfer_domain_hint(version), 0.80));
            result.fields.push_back(make_field("transfer_frame_primary_header_hex", bits_to_hex_string(bits, frame_start, 48), 0.78));
            result.fields.push_back(make_field("aos_spacecraft_id_low", std::to_string(spacecraft_id_low), 0.76));
            result.fields.push_back(make_field("aos_spacecraft_id_extension", std::to_string(scid_extension), 0.74));
            result.fields.push_back(make_field("aos_virtual_channel_frame_count", std::to_string(virtual_count), 0.84));
            result.fields.push_back(make_field("aos_replay_flag", yes_no(replay_flag != 0U), 0.76));
            result.fields.push_back(make_field(
                "aos_replay_state",
                replay_flag != 0U ? "replay_transfer_frame" : "realtime_transfer_frame",
                0.74));
            result.fields.push_back(make_field("aos_vc_frame_count_cycle_use_flag", yes_no(vc_count_cycle_use_flag != 0U), 0.74));
            result.fields.push_back(make_field("aos_vc_frame_count_cycle", std::to_string(vc_count_cycle), 0.72));
            result.fields.push_back(make_field(
                "aos_signaling_field_hex",
                bits_to_hex_string(bits, frame_start + 40U, 8U),
                0.74));
            result.fields.push_back(make_field(
                "aos_idle_channel_flag",
                yes_no(vcid == 0x3FU),
                vcid == 0x3FU ? 0.76 : 0.66));
            result.fields.push_back(make_field(
                "aos_route_key",
                "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) + "_AOSVCFC_" +
                    std::to_string(virtual_count),
                0.72));
            result.fields.push_back(make_field(
                "aos_channel_key",
                "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid),
                0.70));
            result.fields.push_back(make_field(
                "payload_framing_hint",
                vcid == 0x3FU ? "aos_idle_data_field" : "aos_multiplexed_data_field",
                0.72));
            result.fields.push_back(make_field(
                "packet_header_status",
                vcid == 0x3FU ? "idle_data_only" : "aos_multiplexing_pdu_pending",
                0.70));
            result.fields.push_back(make_field(
                "packet_zone_status",
                vcid == 0x3FU ? "idle_data_only" : "aos_data_field_visible",
                0.68));
            result.fields.push_back(make_field(
                "fec_handoff_stage",
                protocol_field_value(report, "coding_hint").empty()
                    ? "ccsds_aos_fec_or_deframe_candidate"
                    : protocol_field_value(report, "coding_hint"),
                0.72));

            const std::size_t data_field_start = frame_start + 48U;
            result.payload_bit_offset = data_field_start;
            result.payload_bit_length = available_bits(bits, data_field_start);
            result.fields.push_back(make_field("data_field_bits_visible", std::to_string(result.payload_bit_length), 0.80));
            result.fields.push_back(make_field("data_field_octets_visible", std::to_string(result.payload_bit_length / 8U), 0.78));
            result.fields.push_back(make_field(
                "aos_data_visible_word_count",
                std::to_string(result.payload_bit_length / 16U),
                result.payload_bit_length >= 16U ? 0.72 : 0.42));
            result.fields.push_back(make_field(
                "aos_data_entry_status",
                result.payload_bit_length >= 32U ? "aos_data_words_visible"
                                                 : (result.payload_bit_length > 0U ? "aos_fragment_visible"
                                                                                  : "aos_data_empty"),
                result.payload_bit_length >= 32U ? 0.74 : 0.58));
            result.fields.push_back(make_field(
                "aos_payload_entry_status",
                result.payload_bit_length >= 32U ? "aos_payload_words_visible"
                                                 : (result.payload_bit_length > 0U ? "aos_payload_fragment_visible"
                                                                                  : "aos_payload_empty"),
                result.payload_bit_length >= 32U ? 0.72 : 0.56));
            result.fields.push_back(make_field(
                "aos_data_route_key",
                "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                    "_AOSVCFC_" + std::to_string(virtual_count) + "_DATA",
                0.72));
            result.fields.push_back(make_field(
                "data_field_preview_hex",
                bits_to_hex_string(bits, data_field_start, std::min<std::size_t>(64U, result.payload_bit_length)),
                result.payload_bit_length >= 16U ? 0.76 : 0.30));
            if (result.payload_bit_length >= 16U) {
                result.fields.push_back(make_field(
                    "aos_data_word0_hex",
                    bits_to_hex_string(bits, data_field_start, 16U),
                    0.72));
            }
            if (result.payload_bit_length >= 32U) {
                result.fields.push_back(make_field(
                    "aos_data_word1_hex",
                    bits_to_hex_string(bits, data_field_start + 16U, 16U),
                    0.70));
            }

            append_deep_decode_fields(
                result,
                "aos_transfer_frame_header_parsed",
                "aos_transfer_frame",
                "aos_multiplexing_pdu_router_pending",
                false,
                0.66);
            result.note =
                "Parsed CCSDS AOS transfer-frame primary header and exposed signaling-field/data-field handoff "
                "state after ASM synchronization.";
            return result;
        }

        result.note = "CCSDS AOS transfer-frame version matched, but not enough payload bits were available for AOS primary header parsing.";
        return result;
    }

    unsigned spacecraft_id = 0;
    unsigned vcid = 0;
    unsigned ocf_flag = 0;
    unsigned master_count = 0;
    unsigned virtual_count = 0;
    unsigned secondary_header_flag = 0;
    unsigned sync_flag = 0;
    unsigned packet_order_flag = 0;
    unsigned segment_length_id = 0;
    unsigned first_header_pointer = 0;
    if (read_bits(bits, frame_start, 2, version) &&
        read_bits(bits, frame_start + 2, 10, spacecraft_id) &&
        read_bits(bits, frame_start + 12, 3, vcid) &&
        read_bits(bits, frame_start + 15, 1, ocf_flag) &&
        read_bits(bits, frame_start + 16, 8, master_count) &&
        read_bits(bits, frame_start + 24, 8, virtual_count) &&
        read_bits(bits, frame_start + 32, 1, secondary_header_flag) &&
        read_bits(bits, frame_start + 33, 1, sync_flag) &&
        read_bits(bits, frame_start + 34, 1, packet_order_flag) &&
        read_bits(bits, frame_start + 35, 2, segment_length_id) &&
        read_bits(bits, frame_start + 37, 11, first_header_pointer)) {
        result.success = true;
        result.fields.push_back(make_field("transfer_frame_version", std::to_string(version), 0.92));
        result.fields.push_back(make_field("spacecraft_id", std::to_string(spacecraft_id), 0.90));
        result.fields.push_back(make_field("virtual_channel_id", std::to_string(vcid), 0.90));
        result.fields.push_back(make_field("transfer_frame_profile", ccsds_transfer_frame_profile(version), 0.86));
        result.fields.push_back(make_field("transfer_frame_domain_hint", ccsds_transfer_domain_hint(version), 0.80));
        result.fields.push_back(make_field("ocf_flag", std::to_string(ocf_flag), 0.86));
        result.fields.push_back(make_field("master_channel_frame_count", std::to_string(master_count), 0.85));
        result.fields.push_back(make_field("virtual_channel_frame_count", std::to_string(virtual_count), 0.85));
        result.fields.push_back(make_field(
            "transfer_frame_key",
            "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) + "_MC" +
                std::to_string(master_count) + "_VCFC" + std::to_string(virtual_count),
            0.74));
        result.fields.push_back(make_field("secondary_header_flag", std::to_string(secondary_header_flag), 0.82));
        result.fields.push_back(make_field("sync_flag", std::to_string(sync_flag), 0.82));
        result.fields.push_back(make_field("packet_order_flag", std::to_string(packet_order_flag), 0.82));
        result.fields.push_back(make_field("segment_length_id", std::to_string(segment_length_id), 0.82));
        result.fields.push_back(make_field("first_header_pointer", std::to_string(first_header_pointer), 0.82));
        result.fields.push_back(make_field("first_header_pointer_hex", format_hex(first_header_pointer, 3), 0.80));
        result.fields.push_back(make_field("first_header_pointer_state", ccsds_first_header_pointer_state(first_header_pointer), 0.80));
        result.fields.push_back(make_field("payload_framing_hint", ccsds_segment_length_hint(segment_length_id, first_header_pointer), 0.78));
        result.fields.push_back(make_field(
            "transfer_frame_primary_header_hex",
            bits_to_hex_string(bits, frame_start, 48),
            0.78));
        result.fields.push_back(make_field("ocf_expected", ocf_flag != 0U ? "yes" : "no", 0.78));
        result.fields.push_back(make_field("secondary_header_present", secondary_header_flag != 0U ? "yes" : "no", 0.78));
        result.fields.push_back(make_field(
            "fec_handoff_stage",
            protocol_field_value(report, "coding_hint").empty()
                ? "ccsds_fec_or_deframe_candidate"
                : protocol_field_value(report, "coding_hint"),
            0.72));

        const std::size_t data_field_start = frame_start + 48;
        result.payload_bit_offset = data_field_start;
        result.payload_bit_length = available_bits(bits, data_field_start);
        result.fields.push_back(make_field("data_field_bits_visible", std::to_string(result.payload_bit_length), 0.80));
        result.fields.push_back(make_field("data_field_octets_visible", std::to_string(result.payload_bit_length / 8U), 0.78));
        result.fields.push_back(make_field(
            "data_field_preview_hex",
            bits_to_hex_string(bits, data_field_start, std::min<std::size_t>(64, result.payload_bit_length)),
            result.payload_bit_length >= 16U ? 0.76 : 0.30));
        if (first_header_pointer < 0x7FEU && first_header_pointer > 0U) {
            result.fields.push_back(make_field("leading_data_zone_octets", std::to_string(first_header_pointer), 0.72));
            result.fields.push_back(make_field(
                "leading_data_zone_preview_hex",
                bits_to_hex_string(bits, data_field_start, std::min<std::size_t>(static_cast<std::size_t>(first_header_pointer) * 8U, static_cast<std::size_t>(32U))),
                0.66));
        }

        if (secondary_header_flag != 0U && result.payload_bit_length >= 16U) {
            result.fields.push_back(make_field(
                "secondary_header_preview_hex",
                bits_to_hex_string(bits, data_field_start, std::min<std::size_t>(32, result.payload_bit_length)),
                0.72));
        }

        if (first_header_pointer == 0x7FFU) {
            result.fields.push_back(make_field("packet_header_status", "no_packet_header_in_frame", 0.78));
            result.fields.push_back(make_field("packet_zone_status", "no_space_packet_header_visible", 0.76));
        } else if (first_header_pointer == 0x7FEU) {
            result.fields.push_back(make_field("packet_header_status", "idle_data_only", 0.78));
            result.fields.push_back(make_field("packet_zone_status", "idle_data_only", 0.76));
        } else {
            const std::size_t packet_header_offset =
                data_field_start + static_cast<std::size_t>(first_header_pointer) * 8U;
            result.fields.push_back(make_field("packet_header_offset_bits", std::to_string(packet_header_offset), 0.76));
            result.fields.push_back(make_field("packet_header_offset_octets", std::to_string(first_header_pointer), 0.76));

            unsigned packet_version = 0;
            unsigned packet_type = 0;
            unsigned secondary_header = 0;
            unsigned apid = 0;
            unsigned sequence_flags = 0;
            unsigned sequence_count = 0;
            unsigned packet_length = 0;
            if (read_bits(bits, packet_header_offset, 3, packet_version) &&
                read_bits(bits, packet_header_offset + 3, 1, packet_type) &&
                read_bits(bits, packet_header_offset + 4, 1, secondary_header) &&
                read_bits(bits, packet_header_offset + 5, 11, apid) &&
                read_bits(bits, packet_header_offset + 16, 2, sequence_flags) &&
                read_bits(bits, packet_header_offset + 18, 14, sequence_count) &&
                read_bits(bits, packet_header_offset + 32, 16, packet_length)) {
                const std::size_t packet_bytes_visible =
                    available_bits(bits, packet_header_offset) / 8U;
                const std::size_t packet_declared_data_octets =
                    static_cast<std::size_t>(packet_length) + 1U;
                const std::size_t packet_total_octets =
                    6U + packet_declared_data_octets;
                const std::size_t packet_body_visible_octets =
                    packet_bytes_visible > 6U ? packet_bytes_visible - 6U : 0U;
                const std::size_t packet_body_remaining_octets =
                    packet_declared_data_octets > packet_body_visible_octets
                        ? packet_declared_data_octets - packet_body_visible_octets
                        : 0U;
                const bool packet_complete_visible = packet_bytes_visible >= packet_total_octets;
                result.fields.push_back(make_field("packet_header_status", "parsed", 0.84));
                result.fields.push_back(make_field(
                    "packet_zone_status",
                    packet_complete_visible ? "packet_body_visible" : "packet_fragment_visible",
                    packet_complete_visible ? 0.80 : 0.68));
                result.fields.push_back(make_field("packet_version", std::to_string(packet_version), 0.82));
                result.fields.push_back(make_field("packet_type", std::to_string(packet_type), 0.82));
                result.fields.push_back(make_field(
                    "packet_type_hint",
                    packet_type == 0U ? "telemetry_or_space_packet" : "telecommand_or_control",
                    0.78));
                result.fields.push_back(make_field("packet_secondary_header_flag", std::to_string(secondary_header), 0.82));
                result.fields.push_back(make_field("packet_apid", std::to_string(apid), 0.82));
                result.fields.push_back(make_field(
                    "packet_apid_type",
                    apid == 0x7FFU ? "idle_packet" : "user_apid",
                    0.78));
                result.fields.push_back(make_field("packet_sequence_flags", std::to_string(sequence_flags), 0.80));
                result.fields.push_back(make_field("packet_sequence_state", ccsds_sequence_flags_name(sequence_flags), 0.78));
                result.fields.push_back(make_field("packet_segment_role", ccsds_sequence_role_name(sequence_flags), 0.76));
                result.fields.push_back(make_field("packet_sequence_count", std::to_string(sequence_count), 0.80));
                result.fields.push_back(make_field("packet_length_field", std::to_string(packet_length), 0.80));
                result.fields.push_back(make_field("packet_declared_data_octets", std::to_string(packet_declared_data_octets), 0.78));
                result.fields.push_back(make_field("packet_total_octets_estimate", std::to_string(packet_total_octets), 0.76));
                result.fields.push_back(make_field("packet_octets_visible", std::to_string(packet_bytes_visible), 0.76));
                result.fields.push_back(make_field("packet_body_declared_octets", std::to_string(packet_declared_data_octets), 0.74));
                result.fields.push_back(make_field("packet_body_visible_octets", std::to_string(packet_body_visible_octets), 0.74));
                result.fields.push_back(make_field("packet_body_remaining_octets", std::to_string(packet_body_remaining_octets), 0.72));
                result.fields.push_back(make_field(
                    "packet_service_hint",
                    packet_type == 0U
                        ? (secondary_header != 0U ? "telemetry_secondary_header_packet"
                                                  : "telemetry_packet")
                        : (secondary_header != 0U ? "telecommand_secondary_header_packet"
                                                  : "telecommand_packet"),
                    0.74));
                const double packet_completion_ratio =
                    packet_total_octets > 0U
                        ? std::min(1.0, static_cast<double>(packet_bytes_visible) / static_cast<double>(packet_total_octets))
                        : 0.0;
                result.fields.push_back(make_field("packet_completion_ratio", format_decimal(packet_completion_ratio, 4), 0.72));
                result.fields.push_back(make_field(
                    "packet_reassembly_hint",
                    packet_complete_visible
                        ? "packet_complete"
                        : (sequence_flags == 0U ? "continuation_segment_pending"
                                                : (sequence_flags == 1U ? "expect_more_segments"
                                                                        : (sequence_flags == 2U ? "segment_tail_visible"
                                                                                                : "single_packet_fragment_pending"))),
                    0.72));
                result.fields.push_back(make_field(
                    "space_packet_route_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) + "_APID" + std::to_string(apid),
                    0.74));
                result.fields.push_back(make_field(
                    "packet_sequence_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                        "_APID" + std::to_string(apid) + "_SEQ" + std::to_string(sequence_count),
                    0.72));
                result.fields.push_back(make_field(
                    "packet_segment_route_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                        "_APID" + std::to_string(apid) + "_SEQ" + std::to_string(sequence_count) +
                        "_SEG_" + ccsds_sequence_role_name(sequence_flags),
                    0.70));
                result.fields.push_back(make_field(
                    "packet_reassembly_route_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                        "_APID" + std::to_string(apid) + "_SEQ" + std::to_string(sequence_count) + "_REASM",
                    0.70));
                result.fields.push_back(make_field(
                    "packet_secondary_header_state",
                    secondary_header != 0U ? "secondary_header_expected" : "secondary_header_absent",
                    0.74));
                result.fields.push_back(make_field(
                    "packet_truncation_status",
                    packet_complete_visible ? "complete_packet_visible" : "truncated_in_handoff",
                    packet_complete_visible ? 0.78 : 0.66));
                result.fields.push_back(make_field(
                    "packet_body_entry_status",
                    packet_complete_visible ? "packet_body_complete_entry"
                                            : "packet_body_fragment_entry",
                    packet_complete_visible ? 0.74 : 0.62));
                result.fields.push_back(make_field(
                    "packet_payload_entry_status",
                    packet_complete_visible ? "packet_payload_complete_visible"
                                            : (packet_body_visible_octets > 0U ? "packet_payload_fragment_visible"
                                                                               : "packet_payload_empty"),
                    packet_complete_visible ? 0.72 : (packet_body_visible_octets > 0U ? 0.62 : 0.42)));
                result.fields.push_back(make_field(
                    "packet_fragment_class",
                    packet_complete_visible
                        ? "complete_packet"
                        : (sequence_flags == 0U ? "continuation_segment"
                                                : (sequence_flags == 1U ? "first_segment"
                                                                        : (sequence_flags == 2U ? "last_segment"
                                                                                                : "single_packet_fragment"))),
                    0.70));
                result.fields.push_back(make_field(
                    "packet_reassembly_state",
                    packet_complete_visible
                        ? "packet_complete_visible"
                        : (sequence_flags == 0U ? "continuation_segment_buffer_ready"
                                                : (sequence_flags == 1U ? "first_segment_buffer_ready"
                                                                        : (sequence_flags == 2U ? "last_segment_buffer_ready"
                                                                                                : "single_packet_fragment_visible"))),
                    packet_complete_visible ? 0.72 : 0.66));
                result.fields.push_back(make_field(
                    "packet_body_route_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                        "_APID" + std::to_string(apid) + "_SEQ" + std::to_string(sequence_count),
                    0.72));
                result.fields.push_back(make_field(
                    "packet_payload_route_key",
                    "SC" + std::to_string(spacecraft_id) + "_VC" + std::to_string(vcid) +
                        "_APID" + std::to_string(apid) + "_SEQ" + std::to_string(sequence_count) + "_BODY",
                    0.70));
                result.fields.push_back(make_field(
                    "packet_header_preview_hex",
                    bits_to_hex_string(bits, packet_header_offset, 48),
                    0.76));
                if (available_bits(bits, packet_header_offset + 48U) > 0U) {
                    const std::size_t packet_data_field_visible_octets =
                        available_bits(bits, packet_header_offset + 48U) / 8U;
                    result.fields.push_back(make_field(
                        "packet_data_field_visible_octets",
                        std::to_string(packet_data_field_visible_octets),
                        0.70));
                    result.fields.push_back(make_field(
                        "packet_body_preview_hex",
                        bits_to_hex_string(bits, packet_header_offset + 48U, std::min<std::size_t>(64, available_bits(bits, packet_header_offset + 48U))),
                        0.72));
                    if (secondary_header != 0U) {
                        const std::size_t secondary_header_visible_bits =
                            std::min<std::size_t>(16U, available_bits(bits, packet_header_offset + 48U));
                        result.fields.push_back(make_field(
                            "space_packet_secondary_header_preview_hex",
                            bits_to_hex_string(bits, packet_header_offset + 48U, secondary_header_visible_bits),
                            secondary_header_visible_bits >= 8U ? 0.70 : 0.36));
                        result.fields.push_back(make_field(
                            "packet_secondary_header_visible_octets",
                            std::to_string(secondary_header_visible_bits / 8U),
                            secondary_header_visible_bits >= 8U ? 0.68 : 0.34));
                        result.fields.push_back(make_field(
                            "packet_secondary_header_entry_status",
                            secondary_header_visible_bits >= 16U ? "secondary_header_visible"
                                                                 : (secondary_header_visible_bits > 0U ? "secondary_header_fragment_visible"
                                                                                                       : "secondary_header_empty"),
                            secondary_header_visible_bits >= 16U ? 0.66 : 0.40));
                        if (available_bits(bits, packet_header_offset + 64U) > 0U) {
                            const std::size_t user_data_visible_octets =
                                available_bits(bits, packet_header_offset + 64U) / 8U;
                            result.fields.push_back(make_field(
                                "packet_user_data_visible_octets",
                                std::to_string(user_data_visible_octets),
                                0.66));
                            result.fields.push_back(make_field(
                                "space_packet_user_data_preview_hex",
                                bits_to_hex_string(bits, packet_header_offset + 64U, std::min<std::size_t>(48, available_bits(bits, packet_header_offset + 64U))),
                                0.68));
                            result.fields.push_back(make_field(
                                "packet_user_data_entry_status",
                                packet_complete_visible ? "user_data_complete_visible" : "user_data_fragment_visible",
                                packet_complete_visible ? 0.66 : 0.60));
                        }
                    } else {
                        result.fields.push_back(make_field("packet_secondary_header_visible_octets", "0", 0.64));
                        result.fields.push_back(make_field("packet_secondary_header_entry_status", "secondary_header_absent", 0.66));
                        result.fields.push_back(make_field(
                            "packet_user_data_visible_octets",
                            std::to_string(packet_data_field_visible_octets),
                            0.66));
                        result.fields.push_back(make_field(
                            "space_packet_user_data_preview_hex",
                            bits_to_hex_string(bits, packet_header_offset + 48U, std::min<std::size_t>(48, available_bits(bits, packet_header_offset + 48U))),
                            0.68));
                        result.fields.push_back(make_field(
                            "packet_user_data_entry_status",
                            packet_complete_visible ? "user_data_complete_visible"
                                                    : (packet_data_field_visible_octets > 0U ? "user_data_fragment_visible"
                                                                                             : "user_data_empty"),
                            packet_complete_visible ? 0.66 : (packet_data_field_visible_octets > 0U ? 0.60 : 0.38)));
                    }
                }
                append_deep_decode_fields(
                    result,
                    packet_complete_visible ? "ccsds_space_packet_body_parsed"
                                            : "ccsds_space_packet_fragment_parsed",
                    "ccsds_space_packet_zone",
                    packet_complete_visible ? "ccsds_packet_body_ready" : "ccsds_packet_fragment_router_ready",
                    true,
                    packet_complete_visible ? 0.82 : 0.74);
            } else {
                result.fields.push_back(make_field("packet_header_status", "insufficient_bits", 0.62));
                result.fields.push_back(make_field("packet_zone_status", "packet_header_truncated", 0.62));
                append_deep_decode_fields(
                    result,
                    "ccsds_transfer_frame_header_parsed",
                    "ccsds_transfer_frame",
                    "ccsds_space_packet_locator_pending",
                    false,
                    0.58);
            }
        }
        if (ocf_flag != 0U && available_bits(bits, frame_start) >= 80U) {
            const std::size_t ocf_offset = bits.size() >= 32U ? bits.size() - 32U : 0U;
            result.fields.push_back(make_field(
                "ocf_trailer_preview_hex",
                bits_to_hex_string(bits, ocf_offset, std::min<std::size_t>(32, bits.size() - ocf_offset)),
                0.68));
            unsigned ocf_word = 0;
            if (read_bits(bits, ocf_offset, 32, ocf_word)) {
                result.fields.push_back(make_field("ocf_word_hex", format_hex(ocf_word, 8), 0.66));
                result.fields.push_back(make_field("ocf_control_type", std::to_string((ocf_word >> 30U) & 0x3U), 0.64));
                result.fields.push_back(make_field("ocf_vcid_candidate", std::to_string((ocf_word >> 24U) & 0x3FU), 0.64));
                result.fields.push_back(make_field("ocf_report_payload_hex", format_hex(ocf_word & 0x00FFFFFFU, 6), 0.62));
                result.fields.push_back(make_field(
                    "ocf_route_key",
                    "OCF_T" + std::to_string((ocf_word >> 30U) & 0x3U) + "_VC" + std::to_string((ocf_word >> 24U) & 0x3FU),
                    0.62));
            }
        }
        if (latest_field_value(result.fields, "deep_decode_stage").empty()) {
            append_deep_decode_fields(
                result,
                "ccsds_transfer_frame_header_parsed",
                "ccsds_transfer_frame",
                "ccsds_space_packet_locator_pending",
                first_header_pointer != 0x7FFU && first_header_pointer != 0x7FEU,
                0.62);
        }
        result.note = "Parsed CCSDS transfer-frame primary header and exposed packet-header alignment hints after ASM synchronization.";
    } else {
        result.note = "CCSDS ASM matched, but not enough payload bits were available for primary header parsing.";
    }

    return result;
}

FrameParseResult parse_cospas(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.path = DecodePathType::COSPASSARSATBurst;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.bit_offset + match.matched_bits;
    result.payload_sample_offset = match.sample_offset;
    result.payload_bit_length = std::min<std::size_t>(
        112,
        report.protocol.handoff.hard_bits.size() > result.payload_bit_offset
            ? report.protocol.handoff.hard_bits.size() - result.payload_bit_offset
            : 0);

    if (result.payload_bit_length < 32) {
        result.note = "COSPAS-SARSAT burst sync matched, but not enough burst bits were available for structured extraction.";
        return result;
    }

    result.success = true;
    result.fields.push_back(make_field("burst_payload_bits_available", std::to_string(result.payload_bit_length), 0.92));
    result.fields.push_back(make_field("burst_fragment_words_visible", std::to_string(result.payload_bit_length / 16U), 0.80));
    result.fields.push_back(make_field(
        "burst_fragment_hex",
        bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, std::min<std::size_t>(64, result.payload_bit_length)),
        0.88));
    result.fields.push_back(make_field(
        "burst_tail_fragment_hex",
        bits_to_hex_string(
            report.protocol.handoff.hard_bits,
            result.payload_bit_offset + std::min<std::size_t>(64, result.payload_bit_length),
            result.payload_bit_length > 64 ? std::min<std::size_t>(32, result.payload_bit_length - 64) : 0),
        0.82));
    if (result.payload_bit_length >= 16U) {
        result.fields.push_back(make_field(
            "burst_word0_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 16),
            0.78));
    }
    if (result.payload_bit_length >= 32U) {
        result.fields.push_back(make_field(
            "burst_word1_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 16U, 16),
            0.76));
    }
    if (result.payload_bit_length >= 48U) {
        result.fields.push_back(make_field(
            "beacon_identity_fragment_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 48),
            0.78));
    }
    if (result.payload_bit_length >= 60U) {
        result.fields.push_back(make_field(
            "beacon_identity_fragment_15hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 60),
            0.76));
    }
    if (result.payload_bit_length >= 32U) {
        result.fields.push_back(make_field(
            "beacon_word_pair_signature",
            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 32),
            0.74));
        unsigned beacon_format_flag = 0;
        unsigned beacon_country_code = 0;
        unsigned beacon_protocol_code = 0;
        unsigned beacon_serial_fragment = 0;
        if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 0U, 1, beacon_format_flag) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 1U, 10, beacon_country_code) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 11U, 4, beacon_protocol_code) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 15U, 14, beacon_serial_fragment)) {
            result.fields.push_back(make_field("beacon_format_flag", std::to_string(beacon_format_flag), 0.70));
            result.fields.push_back(make_field("beacon_format_name", cospas_beacon_format_name(beacon_format_flag), 0.68));
            result.fields.push_back(make_field("beacon_message_length_class", cospas_beacon_message_length_class(beacon_format_flag), 0.66));
            result.fields.push_back(make_field("beacon_country_code_candidate", std::to_string(beacon_country_code), 0.72));
            result.fields.push_back(make_field("beacon_country_code_hex", format_hex(beacon_country_code, 3), 0.68));
            result.fields.push_back(make_field("beacon_protocol_code_candidate", std::to_string(beacon_protocol_code), 0.68));
            result.fields.push_back(make_field("beacon_protocol_code_hex", format_hex(beacon_protocol_code, 1), 0.64));
            result.fields.push_back(make_field("beacon_serial_fragment", std::to_string(beacon_serial_fragment), 0.68));
            result.fields.push_back(make_field("beacon_serial_fragment_hex", format_hex(beacon_serial_fragment, 4), 0.66));
            result.fields.push_back(make_field(
                "beacon_country_protocol_key",
                "MID" + std::to_string(beacon_country_code) + "_PROTO" + std::to_string(beacon_protocol_code),
                0.66));
            result.fields.push_back(make_field(
                "beacon_registry_key",
                cospas_beacon_registry_key(
                    beacon_format_flag,
                    beacon_country_code,
                    beacon_protocol_code,
                    beacon_serial_fragment),
                0.68));
            result.fields.push_back(make_field(
                "beacon_payload_entry_status",
                beacon_format_flag == 0U ? "short_message_fragment_entry" : "long_message_fragment_entry",
                0.64));
            result.fields.push_back(make_field(
                "beacon_registry_status",
                result.payload_bit_length >= 60U ? "registry_key_ready" : "registry_key_partial",
                result.payload_bit_length >= 60U ? 0.64 : 0.52));
            result.fields.push_back(make_field(
                "beacon_identity_status",
                beacon_format_flag == 0U ? "short_identity_fragment_visible" : "long_identity_fragment_visible",
                0.66));
        }
    }
    result.fields.push_back(make_field("sync_marker_pattern", match.pattern_name, 0.90));
    append_deep_decode_fields(
        result,
        "cospas_burst_fragment_parsed",
        "cospas_beacon_burst",
        "cospas_beacon_payload_router_ready",
        true,
        0.78);
    result.note = "Parsed a first structured COSPAS-SARSAT burst fragment after preamble alignment.";
    return result;
}

FrameParseResult parse_ttc(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.path = DecodePathType::TTandCBurst;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.bit_offset + match.matched_bits;
    result.payload_sample_offset = match.sample_offset;
    const auto& bits = report.protocol.handoff.hard_bits;
    const std::size_t burst_header_start = result.payload_bit_offset;
    result.payload_bit_length = std::min<std::size_t>(32, available_bits(bits, burst_header_start));

    unsigned command_word = 0;
    unsigned sequence = 0;
    unsigned service = 0;
    if (read_bits(bits, burst_header_start, 16, command_word) &&
        read_bits(bits, burst_header_start + 16, 8, sequence) &&
        read_bits(bits, burst_header_start + 24, 8, service)) {
        result.success = true;
        result.fields.push_back(make_field("command_word", format_hex(command_word, 4), 0.86));
        result.fields.push_back(make_field("sequence_counter", std::to_string(sequence), 0.82));
        result.fields.push_back(make_field("service_type", std::to_string(service), 0.82));
        result.fields.push_back(make_field("command_group", std::to_string((command_word >> 12U) & 0x0FU), 0.76));
        result.fields.push_back(make_field("command_id", std::to_string(command_word & 0x0FFFU), 0.76));
        result.fields.push_back(make_field("sequence_group", std::to_string((sequence >> 4U) & 0x0FU), 0.74));
        result.fields.push_back(make_field("sequence_index", std::to_string(sequence & 0x0FU), 0.74));
        result.fields.push_back(make_field("service_class", std::to_string((service >> 4U) & 0x0FU), 0.74));
        result.fields.push_back(make_field("service_subtype", std::to_string(service & 0x0FU), 0.74));

        unsigned extension_word = 0;
        if (read_bits(bits, burst_header_start + 32, 16, extension_word)) {
            result.fields.push_back(make_field("extension_word", format_hex(extension_word, 4), 0.70));
        }
        if (available_bits(bits, burst_header_start + 32U) > 0U) {
            result.fields.push_back(make_field(
                "payload_fragment_preview_hex",
                bits_to_hex_string(bits, burst_header_start + 32U, std::min<std::size_t>(64, available_bits(bits, burst_header_start + 32U))),
                0.72));
        }
        result.fields.push_back(make_field(
            "service_route_key",
            "CMD_" + format_hex(command_word, 4) + "_SVC_" + std::to_string(service),
            0.72));
        append_deep_decode_fields(
            result,
            available_bits(bits, burst_header_start + 32U) >= 16U ? "ttc_extension_fragment_parsed"
                                                                   : "ttc_command_header_parsed",
            "ttc_command_burst",
            "ttc_service_router_ready",
            true,
            0.78);

        result.payload_bit_offset = burst_header_start + 32;
        result.payload_bit_length = available_bits(bits, result.payload_bit_offset);
        result.note = "Parsed TT&C burst command header and exposed command/service decomposition for downstream routing.";
    } else {
        result.note = "TT&C burst sync matched, but not enough payload bits were available for header parsing.";
    }

    return result;
}

FrameParseResult parse_ofdm(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.success = match.success;
    result.path = DecodePathType::OFDMBroadbandGrid;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.payload_bit_offset;
    result.payload_bit_length = match.payload_bit_length;
    result.payload_sample_offset = match.sample_offset;
    result.fields.push_back(make_field("ofdm_symbol_start_sample", std::to_string(match.sample_offset), 0.90));
    result.fields.push_back(make_field("estimated_symbol_span_samples", std::to_string(match.estimated_symbol_span_samples), 0.90));
    result.fields.push_back(make_field("estimated_frame_payload_bits", std::to_string(match.estimated_frame_length_bits), 0.86));
    result.fields.push_back(make_field("sync_confidence", format_decimal(match.confidence, 4), 0.86));
    result.fields.push_back(make_field("handoff_profile", match.handoff_profile.empty() ? "none" : match.handoff_profile, 0.82));
    result.fields.push_back(make_field("payload_coverage", format_decimal(match.payload_coverage, 4), 0.80));
    result.fields.push_back(make_field(
        "ofdm_sample_rate_mhz",
        format_decimal(report.iq_capture.sample_rate_hz / 1.0e6, 6),
        report.iq_capture.sample_rate_hz > 0.0 ? 0.82 : 0.30));
    const bool has_iq = !report.iq_capture.samples.empty();
    const double cp_ratio_hint =
        match.estimated_symbol_span_samples >= 24 ? 0.125 :
        (match.estimated_symbol_span_samples >= 12 ? 0.250 : 0.0);
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    const std::string signal_system_hint = signal_match != nullptr ? signal_match->system_name : "Unknown";
    const std::string provider_hint = infer_ofdm_provider_hint(
        signal_system_hint,
        report.parameters.center_frequency_hz,
        report.parameters.bandwidth_hz);
    const std::string network_cluster_hint = infer_ofdm_network_cluster_hint(
        provider_hint,
        report.parameters.center_frequency_hz,
        report.parameters.bandwidth_hz);
    const std::string beam_profile = infer_ofdm_beam_profile(signal_match, report.parameters.bandwidth_hz);
    const std::string grid_density_hint = infer_ofdm_grid_density_hint(
        match.estimated_symbol_span_samples,
        report.parameters.bandwidth_hz);
    const std::string pilot_pattern_hint = infer_ofdm_pilot_pattern_hint(
        match.estimated_symbol_span_samples,
        report.parameters.bandwidth_hz);
    const std::size_t payload_window_bits =
        match.payload_bit_length > 0 ? match.payload_bit_length : match.estimated_frame_length_bits;
    const double estimated_subcarrier_spacing_khz = estimate_ofdm_subcarrier_spacing_khz(
        report.iq_capture.sample_rate_hz,
        match.estimated_symbol_span_samples,
        cp_ratio_hint);
    const std::string frame_entry_readiness = infer_ofdm_frame_entry_readiness(
        match,
        has_iq,
        payload_window_bits);
    const std::string orbital_shell_hint = !protocol_field_value(report, "orbital_shell_hint").empty()
                                               ? protocol_field_value(report, "orbital_shell_hint")
                                               : infer_ofdm_orbital_shell_hint(
                                                     provider_hint,
                                                     report.parameters.center_frequency_hz);
    const std::string downlink_band_family = !protocol_field_value(report, "ofdm_band_family_refined").empty()
                                                 ? protocol_field_value(report, "ofdm_band_family_refined")
                                                 : (!protocol_field_value(report, "ofdm_catalog_band_family").empty()
                                                        ? protocol_field_value(report, "ofdm_catalog_band_family")
                                                        : (signal_match != nullptr ? signal_match->band_name : "Unknown"));
    const std::string pilot_lock_state = note_field_value(match.note, "pilot_lock_state");
    const std::string signaling_extract_state = note_field_value(match.note, "signaling_extract_state");
    const std::string superframe_candidate_state = note_field_value(match.note, "superframe_candidate_state");
    const std::string payload_entry_state = note_field_value(match.note, "payload_entry_state");
    const std::string decoder_plugin_key = protocol_field_value(report, "decoder_plugin_key");
    const std::string decoder_plugin_stage = protocol_field_value(report, "decoder_plugin_stage");
    const std::string decoder_plugin_contract = protocol_field_value(report, "decoder_plugin_contract");
    const std::string decoder_plugin_family = protocol_field_value(report, "decoder_plugin_family");
    const std::string control_fragment_hex =
        (report.protocol.handoff.valid && !report.protocol.handoff.hard_bits.empty())
            ? bits_to_hex_string(
                  report.protocol.handoff.hard_bits,
                  match.payload_bit_offset,
                  std::min<std::size_t>(64, payload_window_bits))
            : "";
    const std::string ofdm_signaling_hint =
        !protocol_field_value(report, "ofdm_signaling_hint").empty()
            ? protocol_field_value(report, "ofdm_signaling_hint")
            : "pilot_lattice_and_control_grid_extract";
    const std::string ofdm_superframe_hint =
        !protocol_field_value(report, "ofdm_superframe_hint").empty()
            ? protocol_field_value(report, "ofdm_superframe_hint")
            : (provider_hint.find("Inmarsat") != std::string::npos
                   ? "geo_hts_superframe_candidate"
                   : "leo_multibeam_superframe_candidate");
    const bool plugin_decode_ready =
        !decoder_plugin_key.empty() &&
        (frame_entry_readiness == "ready_for_frame_entry" || payload_window_bits >= 32U);
    const std::string ofdm_deep_stage =
        payload_entry_state == "payload_entry_ready"
            ? "ofdm_frame_entry_parsed"
            : (plugin_decode_ready ? "ofdm_signaling_fragment_parsed" : "ofdm_grid_state_parsed");

    result.fields.push_back(make_field(
        "grid_entry_hint",
        match.estimated_symbol_span_samples >= 16 ? "wide_symbol_grid" : "compact_symbol_grid",
        0.76));
    result.fields.push_back(make_field(
        "cp_ratio_hint",
        format_decimal(cp_ratio_hint, 4),
        0.72));
    if (signal_match != nullptr) {
        result.fields.push_back(make_field(
            "signal_system_hint",
            signal_system_hint,
            std::clamp(signal_match->confidence, 0.40, 0.86)));
    }
    result.fields.push_back(make_field("provider_hint", provider_hint, provider_hint.find("unknown") != std::string::npos ? 0.48 : 0.76));
    result.fields.push_back(make_field("network_cluster_hint", network_cluster_hint, 0.74));
    result.fields.push_back(make_field("beam_profile", beam_profile, 0.70));
    result.fields.push_back(make_field("grid_density_hint", grid_density_hint, 0.72));
    result.fields.push_back(make_field("pilot_pattern_hint", pilot_pattern_hint, 0.68));
    result.fields.push_back(make_field(
        "pilot_lock_state",
        pilot_lock_state.empty() ? (match.confidence >= 0.80 ? "pilot_lock_ready" : "pilot_lock_candidate")
                                 : pilot_lock_state,
        0.74));
    result.fields.push_back(make_field("signaling_extract_state",
                                       signaling_extract_state.empty() ? "control_signaling_candidate"
                                                                       : signaling_extract_state,
                                       0.72));
    result.fields.push_back(make_field("superframe_candidate_state",
                                       superframe_candidate_state.empty() ? "superframe_fragment_partial"
                                                                          : superframe_candidate_state,
                                       0.70));
    result.fields.push_back(make_field("payload_entry_state",
                                       payload_entry_state.empty() ? "payload_entry_partial"
                                                                   : payload_entry_state,
                                       0.72));
    result.fields.push_back(make_field("frame_entry_readiness", frame_entry_readiness, match.success ? 0.78 : 0.44));
    result.fields.push_back(make_field("estimated_subcarrier_spacing_khz", format_decimal(estimated_subcarrier_spacing_khz, 3), estimated_subcarrier_spacing_khz > 0.0 ? 0.70 : 0.30));
    result.fields.push_back(make_field("payload_window_bits", std::to_string(payload_window_bits), payload_window_bits > 0 ? 0.84 : 0.30));
    result.fields.push_back(make_field("orbital_shell_hint", orbital_shell_hint, orbital_shell_hint == "Broadband_shell_unknown" ? 0.34 : 0.68));
    result.fields.push_back(make_field("downlink_band_family", downlink_band_family, downlink_band_family == "Unknown" ? 0.20 : 0.72));
    result.fields.push_back(make_field("ofdm_signaling_hint", ofdm_signaling_hint, 0.72));
    result.fields.push_back(make_field("ofdm_superframe_hint", ofdm_superframe_hint, 0.68));
    if (!control_fragment_hex.empty()) {
        result.fields.push_back(make_field("control_fragment_hex", control_fragment_hex, 0.68));
        result.fields.push_back(make_field(
            "control_word0_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, match.payload_bit_offset, std::min<std::size_t>(16, payload_window_bits)),
            0.66));
        if (payload_window_bits >= 32U) {
            result.fields.push_back(make_field(
                "control_word1_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, match.payload_bit_offset + 16U, 16),
                0.64));
        }
    }
    result.fields.push_back(make_field("plugin_decode_ready", yes_no(plugin_decode_ready), plugin_decode_ready ? 0.76 : 0.48));
    if (!decoder_plugin_family.empty()) {
        result.fields.push_back(make_field("decoder_plugin_family", decoder_plugin_family, 0.68));
    }
    if (!decoder_plugin_key.empty()) {
        result.fields.push_back(make_field("decoder_plugin_key", decoder_plugin_key, 0.68));
    }
    if (!decoder_plugin_stage.empty()) {
        result.fields.push_back(make_field("decoder_plugin_stage", decoder_plugin_stage, 0.66));
    }
    if (!decoder_plugin_contract.empty()) {
        result.fields.push_back(make_field("decoder_plugin_contract", decoder_plugin_contract, 0.64));
    }
    append_deep_decode_fields(
        result,
        ofdm_deep_stage,
        "ofdm_broadband_signaling",
        "ofdm_superframe_and_plugin_router",
        plugin_decode_ready,
        0.78);
    result.fields.push_back(make_field("matched_pattern", match.pattern_name, 0.90));
    result.note =
        "Prepared OFDM signaling/frame-entry metadata from cyclic-prefix correlation, pilot/grid lock, "
        "and plugin-ready control fragment handoff.";
    return result;
}

FrameParseResult parse_navigation_acquisition(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.success = match.success;
    result.path = DecodePathType::NavigationSpreadAcquisition;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.payload_bit_offset > 0 ? match.payload_bit_offset : match.bit_offset;
    result.payload_bit_length = match.payload_bit_length;
    result.payload_sample_offset = match.sample_offset;
    const bool has_iq = !report.iq_capture.samples.empty();
    const std::string navigation_band = infer_navigation_band(report.parameters.center_frequency_hz);
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    const std::string signal_system_hint = signal_match != nullptr ? signal_match->system_name : "Unknown";
    const std::string constellation_hint = infer_navigation_constellation_hint(signal_system_hint, navigation_band);
    const std::string prn_family_hint = infer_navigation_prn_family_hint(constellation_hint, signal_system_hint);
    const double doppler_search_window_hz = estimate_navigation_doppler_search_window_hz(report, navigation_band);
    const std::size_t code_phase_span_chips =
        estimate_navigation_code_phase_span_chips(report.parameters.bandwidth_hz, navigation_band);
    const double coherent_integration_ms = estimate_navigation_coherent_integration_ms(report, match);
    const std::size_t noncoherent_accumulations = estimate_navigation_noncoherent_accumulations(report, match);
    const std::string message_family_hint = infer_navigation_message_family_hint(constellation_hint, signal_system_hint);
    const std::string search_profile = !protocol_field_value(report, "navigation_search_profile_refined").empty()
                                           ? protocol_field_value(report, "navigation_search_profile_refined")
                                           : (!protocol_field_value(report, "navigation_search_profile").empty()
                                                  ? protocol_field_value(report, "navigation_search_profile")
                                                  : "baseline_prn_code_doppler_search");
    const std::string code_period_hint_ms = !protocol_field_value(report, "code_period_hint_ms_refined").empty()
                                                ? protocol_field_value(report, "code_period_hint_ms_refined")
                                                : (!protocol_field_value(report, "code_period_hint_ms").empty()
                                                       ? protocol_field_value(report, "code_period_hint_ms")
                                                       : format_decimal(infer_navigation_code_period_hint_ms(navigation_band), 3));
    const std::string prn_search_set_refined = normalize_hint_value(protocol_field_value(report, "prn_search_set_refined"));
    const std::string prn_search_set_base = normalize_hint_value(protocol_field_value(report, "prn_search_set"));
    const std::string prn_search_set_note = note_field_value(match.note, "prn_search_set");
    const std::string prn_search_set = !prn_search_set_refined.empty()
                                           ? prn_search_set_refined
                                           : (!prn_search_set_base.empty() ? prn_search_set_base : prn_search_set_note);
    const std::string prn_candidate_count_refined =
        normalize_hint_value(protocol_field_value(report, "prn_candidate_count_hint_refined"));
    const std::string prn_candidate_count_base =
        normalize_hint_value(protocol_field_value(report, "prn_candidate_count_hint"));
    const std::string prn_candidate_count_note = note_field_value(match.note, "prn_candidate_count");
    const std::string prn_candidate_count =
        !prn_candidate_count_refined.empty()
            ? prn_candidate_count_refined
            : (!prn_candidate_count_base.empty() ? prn_candidate_count_base : prn_candidate_count_note);
    const std::string doppler_bin_step_refined =
        normalize_hint_value(protocol_field_value(report, "doppler_bin_step_hz_refined"));
    const std::string doppler_bin_step =
        !doppler_bin_step_refined.empty()
            ? doppler_bin_step_refined
            : note_field_value(match.note, "doppler_bin_step_hz");
    const std::string estimated_doppler_bins_refined =
        normalize_hint_value(protocol_field_value(report, "estimated_doppler_bins_refined"));
    const std::string estimated_doppler_bins_note = note_field_value(match.note, "estimated_doppler_bins");
    const std::string estimated_doppler_bins =
        !estimated_doppler_bins_refined.empty()
            ? estimated_doppler_bins_refined
            : estimated_doppler_bins_note;
    const std::string code_phase_step_refined =
        normalize_hint_value(protocol_field_value(report, "code_phase_step_chips_refined"));
    const std::string code_phase_step =
        !code_phase_step_refined.empty()
            ? code_phase_step_refined
            : note_field_value(match.note, "code_phase_step_chips");
    const std::string estimated_code_phase_bins_refined =
        normalize_hint_value(protocol_field_value(report, "estimated_code_phase_bins_refined"));
    const std::string estimated_code_phase_bins_note = note_field_value(match.note, "estimated_code_phase_bins");
    const std::string estimated_code_phase_bins =
        !estimated_code_phase_bins_refined.empty()
            ? estimated_code_phase_bins_refined
            : estimated_code_phase_bins_note;
    const std::string capture_window_refined = normalize_hint_value(protocol_field_value(report, "capture_window_ms_refined"));
    const std::string capture_window_base = normalize_hint_value(protocol_field_value(report, "capture_window_ms"));
    const std::string capture_window_note = note_field_value(match.note, "capture_window_ms");
    const std::string capture_window_ms =
        !capture_window_refined.empty()
            ? capture_window_refined
            : (!capture_window_base.empty() ? capture_window_base : capture_window_note);
    const std::string top_prn_candidate = note_field_value(match.note, "coarse_prn_candidate");
    const std::string secondary_prn_candidate = note_field_value(match.note, "secondary_prn_candidate");
    const std::string carrier_doppler_estimate = note_field_value(match.note, "carrier_doppler_estimate_hz");
    const std::string code_phase_estimate = note_field_value(match.note, "code_phase_estimate_chips");
    const std::string code_phase_residual = note_field_value(match.note, "code_phase_residual_chips");
    const std::string carrier_lock_state = note_field_value(match.note, "carrier_lock_state");
    const std::string code_lock_state = note_field_value(match.note, "code_lock_state");
    const std::string nav_bit_edge_state = note_field_value(match.note, "nav_bit_edge_state");
    const std::string pseudorange_state = note_field_value(match.note, "pseudorange_state");
    const std::string nav_data_state = note_field_value(match.note, "nav_data_state");
    const std::string tracking_loop_bandwidth = note_field_value(match.note, "tracking_loop_bandwidth_hz");
    const std::string capture_result_state = note_field_value(match.note, "capture_result_state");
    const std::string tracking_handoff_state = note_field_value(match.note, "tracking_handoff_state");
    const std::string capture_quality = note_field_value(match.note, "acquisition_quality");
    const std::size_t prn_candidate_count_value = parse_hint_size(prn_candidate_count);
    const std::string prn_candidate_count_label =
        prn_candidate_count_value > 0 ? std::to_string(prn_candidate_count_value) : "0";
    const double doppler_bin_step_value = parse_hint_double(doppler_bin_step);
    const std::string doppler_bin_step_label =
        doppler_bin_step_value > 0.0 ? format_decimal(doppler_bin_step_value, 1)
                                     : (doppler_bin_step.empty() ? "0" : doppler_bin_step);
    const std::size_t estimated_doppler_bins_value = parse_hint_size(estimated_doppler_bins);
    const std::string estimated_doppler_bins_label =
        estimated_doppler_bins_value > 0 ? std::to_string(estimated_doppler_bins_value) : "0";
    const double code_phase_step_value = parse_hint_double(code_phase_step);
    const std::string code_phase_step_label =
        code_phase_step_value > 0.0 ? format_decimal(code_phase_step_value, 2)
                                    : (code_phase_step.empty() ? "0" : code_phase_step);
    const std::size_t estimated_code_phase_bins_value = parse_hint_size(estimated_code_phase_bins);
    const std::string estimated_code_phase_bins_label =
        estimated_code_phase_bins_value > 0 ? std::to_string(estimated_code_phase_bins_value) : "0";
    const double capture_window_ms_value = parse_hint_double(capture_window_ms);
    const std::string capture_window_ms_label =
        capture_window_ms_value > 0.0 ? format_decimal(capture_window_ms_value, 1)
                                      : (capture_window_ms.empty() ? "0" : capture_window_ms);
    const double acquisition_score = navigation_acquisition_score(report, match, has_iq);
    const double capture_quality_value =
        capture_quality.empty() ? acquisition_score : parse_hint_double(capture_quality);
    const std::string capture_quality_label = format_decimal(capture_quality_value, 4);
    const std::string capture_result_state_label =
        capture_result_state.empty() ? "coarse_capture_candidate" : capture_result_state;
    const std::string tracking_handoff_state_label =
        tracking_handoff_state.empty() ? "tracking_refine_needed" : tracking_handoff_state;
    const bool coarse_capture_ready_flag =
        capture_result_state_label == "coarse_capture_ready" ||
        tracking_handoff_state_label == "tracking_handoff_ready";
    const std::string carrier_lock_state_label =
        carrier_lock_state.empty() ? "carrier_lock_candidate" : carrier_lock_state;
    const std::string code_lock_state_label =
        code_lock_state.empty() ? "code_lock_candidate" : code_lock_state;
    const std::string nav_bit_edge_state_label =
        nav_bit_edge_state.empty() ? "bit_edge_candidate" : nav_bit_edge_state;
    const std::string pseudorange_state_label =
        pseudorange_state.empty() ? "pseudorange_candidate" : pseudorange_state;
    const std::string nav_data_state_label =
        nav_data_state.empty() ? "nav_bit_sync_candidate" : nav_data_state;
    const double carrier_doppler_estimate_value = parse_hint_double(carrier_doppler_estimate);
    const double code_phase_estimate_value = parse_hint_double(code_phase_estimate);
    const double code_phase_residual_value = parse_hint_double(code_phase_residual);
    const double tracking_loop_bandwidth_value = parse_hint_double(tracking_loop_bandwidth);
    const std::string carrier_doppler_estimate_label =
        !carrier_doppler_estimate.empty() ? carrier_doppler_estimate
                                          : format_decimal(report.constellation_features.frequency_offset_hz, 1);
    const std::string code_phase_estimate_label =
        !code_phase_estimate.empty() ? code_phase_estimate
                                     : format_decimal(code_phase_step_value, 2);
    const std::string code_phase_residual_label =
        !code_phase_residual.empty() ? code_phase_residual
                                     : format_decimal(std::max(0.0, code_phase_step_value * 0.25), 2);
    const std::string tracking_loop_bandwidth_label =
        tracking_loop_bandwidth_value > 0.0 ? format_decimal(tracking_loop_bandwidth_value, 1)
                                            : "0.0";
    const bool tracking_ready_flag =
        tracking_handoff_state_label == "tracking_handoff_ready" &&
        carrier_lock_state_label == "carrier_lock_ready" &&
        code_lock_state_label == "code_lock_ready";
    const std::string navigation_solution_stage =
        tracking_ready_flag ? "observables_ready"
                            : (coarse_capture_ready_flag ? "tracking_refine_and_bit_sync" : "acquisition_expand");
    const std::string nav_message_readiness =
        tracking_ready_flag ? "nav_bits_candidate"
                            : (coarse_capture_ready_flag ? "bit_sync_pending" : "tracking_not_ready");
    const std::string measurement_products_ready =
        tracking_ready_flag ? "pseudorange_doppler_ready"
                            : (coarse_capture_ready_flag ? "coarse_observables_candidate" : "observables_pending");
    const std::string navigation_bit_window_hex =
        (report.protocol.handoff.valid && !report.protocol.handoff.hard_bits.empty() && result.payload_bit_length > 0)
            ? bits_to_hex_string(
                  report.protocol.handoff.hard_bits,
                  result.payload_bit_offset,
                  std::min<std::size_t>(64, result.payload_bit_length))
            : "";
    const std::string handoff_readiness = infer_navigation_handoff_readiness(
        match,
        has_iq,
        report.protocol.handoff.valid,
        report.protocol.handoff.bit_count);
    const std::string acquisition_grade = infer_navigation_acquisition_grade(acquisition_score);
    const std::string acquisition_stage =
        (match.success && match.confidence >= 0.70)
            ? "fine_code_doppler_refine"
            : (match.success ? "coarse_code_doppler_search" : "search_pending");
    const bool navigation_l4_ready = coarse_capture_ready_flag || tracking_ready_flag;
    const std::string navigation_deep_stage =
        tracking_ready_flag ? "gnss_observables_ready"
                            : (coarse_capture_ready_flag ? "gnss_tracking_fragment_parsed"
                                                         : "gnss_acquisition_state_parsed");

    result.fields.push_back(make_field(
        "acquisition_state",
        match.success ? "code_phase_ready" : "search_pending",
        match.success ? 0.86 : 0.54));
    result.fields.push_back(make_field("acquisition_stage", acquisition_stage, match.success ? 0.84 : 0.50));
    result.fields.push_back(make_field("navigation_band", navigation_band, navigation_band == "Unknown" ? 0.40 : 0.86));
    result.fields.push_back(make_field(
        "carrier_center_mhz",
        format_decimal(report.parameters.center_frequency_hz / 1.0e6, 6),
        0.88));
    result.fields.push_back(make_field(
        "analysis_bandwidth_mhz",
        format_decimal(report.parameters.bandwidth_hz / 1.0e6, 6),
        0.86));
    result.fields.push_back(make_field(
        "doppler_hint_hz",
        format_decimal(report.constellation_features.frequency_offset_hz, 2),
        0.78));
    result.fields.push_back(make_field(
        "frequency_coherence",
        format_decimal(report.constellation_features.frequency_coherence, 4),
        0.76));
    result.fields.push_back(make_field(
        "iq_samples_available",
        std::to_string(report.iq_capture.samples.size()),
        has_iq ? 0.84 : 0.20));
    result.fields.push_back(make_field(
        "iq_sample_rate_mhz",
        format_decimal(report.iq_capture.sample_rate_hz / 1.0e6, 6),
        report.iq_capture.sample_rate_hz > 0.0 ? 0.82 : 0.20));
    result.fields.push_back(make_field(
        "handoff_payload_coverage",
        format_decimal(match.payload_coverage, 4),
        0.74));
    result.fields.push_back(make_field(
        "handoff_bits_available",
        std::to_string(report.protocol.handoff.bit_count),
        report.protocol.handoff.valid ? 0.84 : 0.30));
    result.fields.push_back(make_field(
        "acquisition_profile",
        match.handoff_profile.empty() ? "navigation_spread_acq" : match.handoff_profile,
        0.76));
    result.fields.push_back(make_field(
        "constellation_hint",
        constellation_hint,
        constellation_hint == "GNSS_unknown" ? 0.32 : 0.78));
    result.fields.push_back(make_field(
        "gnss_constellation",
        constellation_hint,
        constellation_hint == "GNSS_unknown" ? 0.32 : 0.78));
    result.fields.push_back(make_field(
        "prn_family_hint",
        prn_family_hint,
        prn_family_hint.find("unknown") != std::string::npos ? 0.36 : 0.74));
    result.fields.push_back(make_field(
        "doppler_search_window_hz",
        format_decimal(doppler_search_window_hz, 2),
        0.72));
    result.fields.push_back(make_field(
        "code_phase_span_chips",
        std::to_string(code_phase_span_chips),
        code_phase_span_chips > 0 ? 0.70 : 0.30));
    result.fields.push_back(make_field(
        "coherent_integration_ms",
        format_decimal(coherent_integration_ms, 1),
        0.68));
    result.fields.push_back(make_field(
        "noncoherent_accumulations",
        std::to_string(noncoherent_accumulations),
        0.68));
    result.fields.push_back(make_field(
        "message_family_hint",
        message_family_hint,
        message_family_hint.find("after_tracking_lock") != std::string::npos ? 0.56 : 0.72));
    result.fields.push_back(make_field(
        "search_profile",
        search_profile,
        0.74));
    result.fields.push_back(make_field(
        "prn_search_set",
        prn_search_set.empty() ? "Unknown" : prn_search_set,
        prn_search_set.empty() ? 0.20 : 0.76));
    result.fields.push_back(make_field(
        "prn_candidate_count",
        prn_candidate_count_label,
        prn_candidate_count.empty() ? 0.20 : 0.72));
    result.fields.push_back(make_field(
        "top_prn_candidate",
        top_prn_candidate.empty() ? "Unknown" : top_prn_candidate,
        top_prn_candidate.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field(
        "secondary_prn_candidate",
        secondary_prn_candidate.empty() ? "Unknown" : secondary_prn_candidate,
        secondary_prn_candidate.empty() ? 0.20 : 0.64));
    result.fields.push_back(make_field(
        "code_period_hint_ms",
        code_period_hint_ms,
        0.72));
    result.fields.push_back(make_field(
        "doppler_bin_step_hz",
        doppler_bin_step_label,
        doppler_bin_step.empty() ? 0.20 : 0.70));
    result.fields.push_back(make_field(
        "estimated_doppler_bins",
        estimated_doppler_bins_label,
        estimated_doppler_bins.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field(
        "code_phase_step_chips",
        code_phase_step_label,
        code_phase_step.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field(
        "estimated_code_phase_bins",
        estimated_code_phase_bins_label,
        estimated_code_phase_bins.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field(
        "capture_window_ms",
        capture_window_ms_label,
        capture_window_ms.empty() ? 0.20 : 0.70));
    result.fields.push_back(make_field(
        "handoff_readiness",
        handoff_readiness,
        (has_iq || report.protocol.handoff.valid) ? 0.74 : 0.30));
    result.fields.push_back(make_field(
        "capture_result_state",
        capture_result_state_label,
        capture_result_state.empty() ? 0.48 : 0.76));
    result.fields.push_back(make_field(
        "tracking_handoff_state",
        tracking_handoff_state_label,
        tracking_handoff_state.empty() ? 0.46 : 0.74));
    result.fields.push_back(make_field(
        "capture_quality",
        capture_quality_label,
        0.72));
    result.fields.push_back(make_field(
        "coarse_capture_ready",
        coarse_capture_ready_flag ? "yes" : "no",
        0.74));
    result.fields.push_back(make_field(
        "tracking_ready",
        tracking_ready_flag ? "yes" : "no",
        tracking_ready_flag ? 0.78 : 0.56));
    result.fields.push_back(make_field(
        "carrier_doppler_estimate_hz",
        carrier_doppler_estimate_label,
        carrier_doppler_estimate_value != 0.0 ? 0.76 : 0.62));
    result.fields.push_back(make_field(
        "code_phase_estimate_chips",
        code_phase_estimate_label,
        code_phase_estimate_value != 0.0 ? 0.74 : 0.60));
    result.fields.push_back(make_field(
        "code_phase_residual_chips",
        code_phase_residual_label,
        code_phase_residual_value >= 0.0 ? 0.72 : 0.56));
    result.fields.push_back(make_field(
        "carrier_lock_state",
        carrier_lock_state_label,
        0.76));
    result.fields.push_back(make_field(
        "code_lock_state",
        code_lock_state_label,
        0.76));
    result.fields.push_back(make_field(
        "nav_bit_edge_state",
        nav_bit_edge_state_label,
        0.74));
    result.fields.push_back(make_field(
        "pseudorange_state",
        pseudorange_state_label,
        0.74));
    result.fields.push_back(make_field(
        "nav_data_state",
        nav_data_state_label,
        0.72));
    result.fields.push_back(make_field(
        "tracking_loop_bandwidth_hz",
        tracking_loop_bandwidth_label,
        tracking_loop_bandwidth_value > 0.0 ? 0.70 : 0.54));
    result.fields.push_back(make_field(
        "navigation_solution_stage",
        navigation_solution_stage,
        0.72));
    result.fields.push_back(make_field(
        "nav_message_readiness",
        nav_message_readiness,
        0.70));
    result.fields.push_back(make_field(
        "measurement_products_ready",
        measurement_products_ready,
        0.72));
    const double chip_rate_hz = gnss_chip_rate_hz(constellation_hint, message_family_hint, navigation_band);
    if (chip_rate_hz > 0.0 && code_phase_estimate_value >= 0.0) {
        constexpr double kSpeedOfLightMps = 299792458.0;
        const double coarse_pseudorange_m =
            (code_phase_estimate_value / chip_rate_hz) * kSpeedOfLightMps;
        result.fields.push_back(make_field(
            "coarse_pseudorange_m",
            format_decimal(coarse_pseudorange_m, 3),
            tracking_ready_flag ? 0.72 : 0.62));
    }
    if (report.parameters.center_frequency_hz > 0.0 && carrier_doppler_estimate_value != 0.0) {
        constexpr double kSpeedOfLightMps = 299792458.0;
        const double carrier_range_rate_mps =
            (-carrier_doppler_estimate_value / report.parameters.center_frequency_hz) * kSpeedOfLightMps;
        result.fields.push_back(make_field(
            "carrier_range_rate_mps",
            format_decimal(carrier_range_rate_mps, 3),
            tracking_ready_flag ? 0.70 : 0.60));
    }
    result.fields.push_back(make_field(
        "navigation_observables_contract",
        tracking_ready_flag ? "gnss_observables_and_navbit_handoff"
                            : "gnss_tracking_loop_refine_handoff",
        tracking_ready_flag ? 0.78 : 0.68));
    if (!navigation_bit_window_hex.empty()) {
        result.fields.push_back(make_field(
            "navigation_bit_window_hex",
            navigation_bit_window_hex,
            0.66));
    }
    if ((tracking_ready_flag || coarse_capture_ready_flag) &&
        (constellation_hint.find("GPS") != std::string::npos ||
         message_family_hint.find("GPS") != std::string::npos ||
         navigation_band == "L1_E1_B1") &&
        result.payload_bit_offset + 60U <= report.protocol.handoff.hard_bits.size()) {
        unsigned gps_preamble = 0;
        unsigned tlm_word = 0;
        unsigned how_word = 0;
        unsigned tow_count = 0;
        unsigned alert_flag = 0;
        unsigned antispoof_flag = 0;
        unsigned subframe_id = 0;
        if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset, 8U, gps_preamble) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset, 30U, tlm_word) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 30U, 30U, how_word) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 30U, 17U, tow_count) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 47U, 1U, alert_flag) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 48U, 1U, antispoof_flag) &&
            read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 49U, 3U, subframe_id)) {
            const bool preamble_valid = gps_preamble == 0x8BU;
            result.fields.push_back(make_field("nav_word_alignment_state", preamble_valid ? "gps_lnav_preamble_locked" : "gps_lnav_preamble_candidate", preamble_valid ? 0.80 : 0.56));
            result.fields.push_back(make_field("nav_message_word_family", "GPS_LNAV", 0.76));
            result.fields.push_back(make_field("gps_lnav_preamble_hex", format_hex(gps_preamble, 2), 0.78));
            result.fields.push_back(make_field("gps_lnav_preamble_valid", yes_no(preamble_valid), preamble_valid ? 0.84 : 0.54));
            result.fields.push_back(make_field("gps_lnav_tlm_word_hex", format_hex(tlm_word, 8), 0.74));
            result.fields.push_back(make_field("gps_lnav_how_word_hex", format_hex(how_word, 8), 0.74));
            result.fields.push_back(make_field("gps_lnav_word1_data24_hex", format_hex((tlm_word >> 6U) & 0x00FFFFFFU, 6), 0.70));
            result.fields.push_back(make_field("gps_lnav_word2_data24_hex", format_hex((how_word >> 6U) & 0x00FFFFFFU, 6), 0.70));
            result.fields.push_back(make_field("gps_lnav_word1_parity_hex", format_hex(tlm_word & 0x3FU, 2), 0.66));
            result.fields.push_back(make_field("gps_lnav_word2_parity_hex", format_hex(how_word & 0x3FU, 2), 0.66));
            result.fields.push_back(make_field("gps_lnav_tow_count", std::to_string(tow_count), 0.72));
            result.fields.push_back(make_field(
                "gps_lnav_time_of_week_s",
                std::to_string(static_cast<unsigned>(tow_count * 6U)),
                0.70));
            result.fields.push_back(make_field(
                "gnss_time_of_week_s",
                std::to_string(static_cast<unsigned>(tow_count * 6U)),
                0.72));
            result.fields.push_back(make_field("gps_lnav_alert_flag", yes_no(alert_flag != 0U), 0.70));
            result.fields.push_back(make_field("gps_lnav_antispoof_flag", yes_no(antispoof_flag != 0U), 0.70));
            result.fields.push_back(make_field("gps_lnav_subframe_id", std::to_string(subframe_id), 0.72));
            result.fields.push_back(make_field("gps_lnav_subframe_name", gps_lnav_subframe_name(subframe_id), 0.70));
            result.fields.push_back(make_field(
                "gps_lnav_how_state",
                preamble_valid ? "how_word_locked" : "how_word_candidate",
                preamble_valid ? 0.74 : 0.56));
            const std::size_t lnav_visible_bits = available_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset);
            const std::size_t lnav_visible_words = std::min<std::size_t>(10U, lnav_visible_bits / 30U);
            result.fields.push_back(make_field("gps_lnav_words_visible", std::to_string(lnav_visible_words), lnav_visible_words >= 2U ? 0.72 : 0.54));
            if (lnav_visible_words >= 3U) {
                unsigned lnav_word3 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 30U, lnav_word3)) {
                    const unsigned lnav_word3_data = (lnav_word3 >> 6U) & 0x00FFFFFFU;
                    result.fields.push_back(make_field("gps_lnav_word3_data24_hex", format_hex(lnav_word3_data, 6), 0.68));
                    result.fields.push_back(make_field("gps_lnav_word3_parity_hex", format_hex(lnav_word3 & 0x3FU, 2), 0.64));
                    if (subframe_id == 1U) {
                        result.fields.push_back(make_field(
                            "gps_week_number_candidate",
                            std::to_string((lnav_word3_data >> 14U) & 0x3FFU),
                            0.62));
                        result.fields.push_back(make_field(
                            "gps_sv_health_candidate",
                            std::to_string((lnav_word3_data >> 8U) & 0x3FU),
                            0.60));
                    } else if (subframe_id == 2U || subframe_id == 3U) {
                        result.fields.push_back(make_field(
                            "gps_iode_candidate",
                            std::to_string((lnav_word3_data >> 16U) & 0xFFU),
                            0.60));
                    }
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word3_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 30U),
                    0.68));
            }
            if (lnav_visible_words >= 4U) {
                unsigned lnav_word4 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 90U, 30U, lnav_word4)) {
                    result.fields.push_back(make_field("gps_lnav_word4_data24_hex", format_hex((lnav_word4 >> 6U) & 0x00FFFFFFU, 6), 0.66));
                    result.fields.push_back(make_field("gps_lnav_word4_parity_hex", format_hex(lnav_word4 & 0x3FU, 2), 0.62));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word4_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 90U, 30U),
                    0.66));
            }
            if (lnav_visible_words >= 5U) {
                unsigned lnav_word5 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 120U, 30U, lnav_word5)) {
                    result.fields.push_back(make_field("gps_lnav_word5_data24_hex", format_hex((lnav_word5 >> 6U) & 0x00FFFFFFU, 6), 0.64));
                    result.fields.push_back(make_field("gps_lnav_word5_parity_hex", format_hex(lnav_word5 & 0x3FU, 2), 0.60));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word5_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 120U, 30U),
                    0.64));
            }
            if (lnav_visible_words >= 6U) {
                unsigned lnav_word6 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 150U, 30U, lnav_word6)) {
                    result.fields.push_back(make_field("gps_lnav_word6_data24_hex", format_hex((lnav_word6 >> 6U) & 0x00FFFFFFU, 6), 0.62));
                    result.fields.push_back(make_field("gps_lnav_word6_parity_hex", format_hex(lnav_word6 & 0x3FU, 2), 0.58));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word6_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 150U, 30U),
                    0.62));
            }
            if (lnav_visible_words >= 7U) {
                unsigned lnav_word7 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 180U, 30U, lnav_word7)) {
                    result.fields.push_back(make_field("gps_lnav_word7_data24_hex", format_hex((lnav_word7 >> 6U) & 0x00FFFFFFU, 6), 0.60));
                    result.fields.push_back(make_field("gps_lnav_word7_parity_hex", format_hex(lnav_word7 & 0x3FU, 2), 0.56));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word7_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 180U, 30U),
                    0.60));
            }
            if (lnav_visible_words >= 8U) {
                unsigned lnav_word8 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 210U, 30U, lnav_word8)) {
                    result.fields.push_back(make_field("gps_lnav_word8_data24_hex", format_hex((lnav_word8 >> 6U) & 0x00FFFFFFU, 6), 0.58));
                    result.fields.push_back(make_field("gps_lnav_word8_parity_hex", format_hex(lnav_word8 & 0x3FU, 2), 0.54));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word8_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 210U, 30U),
                    0.58));
            }
            if (lnav_visible_words >= 9U) {
                unsigned lnav_word9 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 240U, 30U, lnav_word9)) {
                    result.fields.push_back(make_field("gps_lnav_word9_data24_hex", format_hex((lnav_word9 >> 6U) & 0x00FFFFFFU, 6), 0.56));
                    result.fields.push_back(make_field("gps_lnav_word9_parity_hex", format_hex(lnav_word9 & 0x3FU, 2), 0.52));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word9_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 240U, 30U),
                    0.56));
            }
            if (lnav_visible_words >= 10U) {
                unsigned lnav_word10 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 270U, 30U, lnav_word10)) {
                    result.fields.push_back(make_field("gps_lnav_word10_data24_hex", format_hex((lnav_word10 >> 6U) & 0x00FFFFFFU, 6), 0.54));
                    result.fields.push_back(make_field("gps_lnav_word10_parity_hex", format_hex(lnav_word10 & 0x3FU, 2), 0.50));
                }
                result.fields.push_back(make_field(
                    "gps_lnav_word10_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 270U, 30U),
                    0.54));
            }
            if (lnav_visible_words >= 10U) {
                unsigned lnav_word3 = 0;
                unsigned lnav_word4 = 0;
                unsigned lnav_word5 = 0;
                unsigned lnav_word6 = 0;
                unsigned lnav_word7 = 0;
                unsigned lnav_word8 = 0;
                unsigned lnav_word9 = 0;
                unsigned lnav_word10 = 0;
                if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 30U, lnav_word3) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 90U, 30U, lnav_word4) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 120U, 30U, lnav_word5) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 150U, 30U, lnav_word6) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 180U, 30U, lnav_word7) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 210U, 30U, lnav_word8) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 240U, 30U, lnav_word9) &&
                    read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset + 270U, 30U, lnav_word10)) {
                    const unsigned word3_data = (lnav_word3 >> 6U) & 0x00FFFFFFU;
                    const unsigned word4_data = (lnav_word4 >> 6U) & 0x00FFFFFFU;
                    const unsigned word5_data = (lnav_word5 >> 6U) & 0x00FFFFFFU;
                    const unsigned word6_data = (lnav_word6 >> 6U) & 0x00FFFFFFU;
                    const unsigned word7_data = (lnav_word7 >> 6U) & 0x00FFFFFFU;
                    const unsigned word8_data = (lnav_word8 >> 6U) & 0x00FFFFFFU;
                    const unsigned word9_data = (lnav_word9 >> 6U) & 0x00FFFFFFU;
                    const unsigned word10_data = (lnav_word10 >> 6U) & 0x00FFFFFFU;
                    if (subframe_id == 1U) {
                        const unsigned week_number = (word3_data >> 14U) & 0x3FFU;
                        const unsigned code_on_l2 = (word3_data >> 12U) & 0x3U;
                        const unsigned ura_index = (word3_data >> 8U) & 0xFU;
                        const unsigned sv_health = (word3_data >> 2U) & 0x3FU;
                        const unsigned iodc_msb = word3_data & 0x3U;
                        const unsigned l2_p_data_flag = (word4_data >> 23U) & 0x1U;
                        const int tgd_raw = sign_extend_raw(word7_data & 0xFFU, 8U);
                        const unsigned iodc_lsb = (word8_data >> 16U) & 0xFFU;
                        const unsigned toc_raw = word8_data & 0xFFFFU;
                        const int af2_raw = sign_extend_raw((word9_data >> 16U) & 0xFFU, 8U);
                        const int af1_raw = sign_extend_raw(word9_data & 0xFFFFU, 16U);
                        const int af0_raw = sign_extend_raw((word10_data >> 2U) & 0x3FFFFFU, 22U);
                        const unsigned iodc = (iodc_msb << 8U) | iodc_lsb;
                        result.fields.push_back(make_field("gps_code_on_l2_candidate", std::to_string(code_on_l2), 0.60));
                        result.fields.push_back(make_field("gps_ura_index_candidate", std::to_string(ura_index), 0.60));
                        result.fields.push_back(make_field("gps_iodc_msb_candidate", std::to_string(iodc_msb), 0.58));
                        result.fields.push_back(make_field("gps_week_number", std::to_string(week_number), 0.66));
                        result.fields.push_back(make_field("gps_code_on_l2", std::to_string(code_on_l2), 0.64));
                        result.fields.push_back(make_field("gps_ura_index", std::to_string(ura_index), 0.64));
                        result.fields.push_back(make_field("gps_sv_health", std::to_string(sv_health), 0.62));
                        result.fields.push_back(make_field("gps_iodc", std::to_string(iodc), 0.62));
                        result.fields.push_back(make_field("gps_l2_p_data_flag", yes_no(l2_p_data_flag != 0U), 0.60));
                        result.fields.push_back(make_field("gps_clock_model_state", "subframe1_clock_parameters_visible", 0.76));
                        result.fields.push_back(make_field("gnss_orbit_model", "kepler_broadcast", 0.78));
                        append_scaled_double_field(result, "gps_tgd_s", std::ldexp(static_cast<double>(tgd_raw), -31), 12, 0.62);
                        append_scaled_double_field(result, "gps_toc_s", std::ldexp(static_cast<double>(toc_raw), 4), 3, 0.62);
                        append_scaled_double_field(result, "gps_clock_drift_rate_sps2", std::ldexp(static_cast<double>(af2_raw), -55), 15, 0.60);
                        append_scaled_double_field(result, "gps_clock_drift_sps", std::ldexp(static_cast<double>(af1_raw), -43), 15, 0.60);
                        append_scaled_double_field(result, "gps_clock_bias_s", std::ldexp(static_cast<double>(af0_raw), -31), 12, 0.60);
                        append_scaled_double_field(result, "gnss_group_delay_s", std::ldexp(static_cast<double>(tgd_raw), -31), 12, 0.62);
                        append_scaled_double_field(result, "gnss_toc_s", std::ldexp(static_cast<double>(toc_raw), 4), 3, 0.62);
                        append_scaled_double_field(result, "gnss_clock_drift_rate_sps2", std::ldexp(static_cast<double>(af2_raw), -55), 15, 0.60);
                        append_scaled_double_field(result, "gnss_clock_drift_sps", std::ldexp(static_cast<double>(af1_raw), -43), 15, 0.60);
                        append_scaled_double_field(result, "gnss_clock_bias_s", std::ldexp(static_cast<double>(af0_raw), -31), 12, 0.60);
                        result.fields.push_back(make_field(
                            "gps_clock_correction_fragment_hex",
                            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 180U, 120U),
                            0.62));
                    } else if (subframe_id == 2U) {
                        const int crs_raw = sign_extend_raw(word3_data & 0xFFFFU, 16U);
                        const int delta_n_raw = sign_extend_raw((word4_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned m0_raw_unsigned = ((word4_data & 0xFFU) << 24U) | word5_data;
                        const int m0_raw = sign_extend_raw(m0_raw_unsigned, 32U);
                        const int cuc_raw = sign_extend_raw((word6_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned e_raw = ((word6_data & 0xFFU) << 24U) | word7_data;
                        const int cus_raw = sign_extend_raw((word8_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned sqrt_a_raw = ((word8_data & 0xFFU) << 24U) | word9_data;
                        const unsigned toe_raw = (word10_data >> 8U) & 0xFFFFU;
                        result.fields.push_back(make_field("gps_ephemeris_block", "subframe2_orbit_parameters", 0.64));
                        result.fields.push_back(make_field("gps_crs_raw_candidate", std::to_string(crs_raw), 0.60));
                        result.fields.push_back(make_field("gps_delta_n_raw_candidate", std::to_string(delta_n_raw), 0.60));
                        result.fields.push_back(make_field("gps_m0_raw_candidate", std::to_string(m0_raw), 0.60));
                        result.fields.push_back(make_field("gps_cuc_raw_candidate", std::to_string(cuc_raw), 0.58));
                        result.fields.push_back(make_field("gps_eccentricity_raw_candidate", std::to_string(static_cast<unsigned long long>(e_raw)), 0.58));
                        result.fields.push_back(make_field("gps_cus_raw_candidate", std::to_string(cus_raw), 0.56));
                        result.fields.push_back(make_field("gps_sqrt_a_raw_candidate", std::to_string(static_cast<unsigned long long>(sqrt_a_raw)), 0.58));
                        result.fields.push_back(make_field("gps_toe_candidate_s", std::to_string(toe_raw * 16U), 0.58));
                        append_scaled_double_field(result, "gps_crs_m", std::ldexp(static_cast<double>(crs_raw), -5), 3, 0.62);
                        append_scaled_double_field(result, "gps_delta_n_rad_s", std::ldexp(static_cast<double>(delta_n_raw), -43) * kPi, 15, 0.62);
                        append_scaled_double_field(result, "gps_mean_anomaly_rad", std::ldexp(static_cast<double>(m0_raw), -31) * kPi, 12, 0.62);
                        append_scaled_double_field(result, "gps_cuc_rad", std::ldexp(static_cast<double>(cuc_raw), -29), 15, 0.60);
                        append_scaled_double_field(result, "gps_eccentricity", std::ldexp(static_cast<double>(e_raw), -33), 12, 0.60);
                        append_scaled_double_field(result, "gps_cus_rad", std::ldexp(static_cast<double>(cus_raw), -29), 15, 0.58);
                        append_scaled_double_field(result, "gps_sqrt_a_sqrtm", std::ldexp(static_cast<double>(sqrt_a_raw), -19), 6, 0.60);
                        append_scaled_double_field(result, "gps_semi_major_axis_m", std::pow(std::ldexp(static_cast<double>(sqrt_a_raw), -19), 2.0), 3, 0.58);
                        append_scaled_double_field(result, "gps_toe_s", std::ldexp(static_cast<double>(toe_raw), 4), 3, 0.60);
                        append_scaled_double_field(result, "gnss_crs_m", std::ldexp(static_cast<double>(crs_raw), -5), 3, 0.62);
                        append_scaled_double_field(result, "gnss_delta_n_rad_s", std::ldexp(static_cast<double>(delta_n_raw), -43) * kPi, 15, 0.62);
                        append_scaled_double_field(result, "gnss_mean_anomaly_rad", std::ldexp(static_cast<double>(m0_raw), -31) * kPi, 12, 0.62);
                        append_scaled_double_field(result, "gnss_cuc_rad", std::ldexp(static_cast<double>(cuc_raw), -29), 15, 0.60);
                        append_scaled_double_field(result, "gnss_eccentricity", std::ldexp(static_cast<double>(e_raw), -33), 12, 0.60);
                        append_scaled_double_field(result, "gnss_cus_rad", std::ldexp(static_cast<double>(cus_raw), -29), 15, 0.58);
                        append_scaled_double_field(result, "gnss_sqrt_a_sqrtm", std::ldexp(static_cast<double>(sqrt_a_raw), -19), 6, 0.60);
                        append_scaled_double_field(result, "gnss_semi_major_axis_m", std::pow(std::ldexp(static_cast<double>(sqrt_a_raw), -19), 2.0), 3, 0.58);
                        append_scaled_double_field(result, "gnss_toe_s", std::ldexp(static_cast<double>(toe_raw), 4), 3, 0.60);
                        result.fields.push_back(make_field(
                            "gps_ephemeris_fragment_hex",
                            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 240U),
                            0.62));
                    } else if (subframe_id == 3U) {
                        const int cic_raw = sign_extend_raw((word3_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned omega0_raw_unsigned = ((word3_data & 0xFFU) << 24U) | word4_data;
                        const int omega0_raw = sign_extend_raw(omega0_raw_unsigned, 32U);
                        const int cis_raw = sign_extend_raw((word5_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned i0_raw_unsigned = ((word5_data & 0xFFU) << 24U) | word6_data;
                        const int i0_raw = sign_extend_raw(i0_raw_unsigned, 32U);
                        const int crc_raw = sign_extend_raw((word7_data >> 8U) & 0xFFFFU, 16U);
                        const unsigned omega_raw_unsigned = ((word7_data & 0xFFU) << 24U) | word8_data;
                        const int omega_raw = sign_extend_raw(omega_raw_unsigned, 32U);
                        const int omega_dot_raw = sign_extend_raw(word9_data, 24U);
                        const int idot_raw = sign_extend_raw((word10_data >> 2U) & 0x3FFFU, 14U);
                        result.fields.push_back(make_field("gps_ephemeris_block", "subframe3_orbit_plane", 0.64));
                        result.fields.push_back(make_field("gps_cic_raw_candidate", std::to_string(cic_raw), 0.60));
                        result.fields.push_back(make_field("gps_omega0_raw_candidate", std::to_string(omega0_raw), 0.60));
                        result.fields.push_back(make_field("gps_cis_raw_candidate", std::to_string(cis_raw), 0.58));
                        result.fields.push_back(make_field("gps_i0_raw_candidate", std::to_string(i0_raw), 0.58));
                        result.fields.push_back(make_field("gps_crc_raw_candidate", std::to_string(crc_raw), 0.56));
                        result.fields.push_back(make_field("gps_omega_raw_candidate", std::to_string(omega_raw), 0.56));
                        result.fields.push_back(make_field("gps_omega_dot_raw_candidate", std::to_string(omega_dot_raw), 0.56));
                        result.fields.push_back(make_field("gps_idot_raw_candidate", std::to_string(idot_raw), 0.54));
                        append_scaled_double_field(result, "gps_cic_rad", std::ldexp(static_cast<double>(cic_raw), -29), 15, 0.60);
                        append_scaled_double_field(result, "gps_omega0_rad", std::ldexp(static_cast<double>(omega0_raw), -31) * kPi, 12, 0.60);
                        append_scaled_double_field(result, "gps_cis_rad", std::ldexp(static_cast<double>(cis_raw), -29), 15, 0.58);
                        append_scaled_double_field(result, "gps_i0_rad", std::ldexp(static_cast<double>(i0_raw), -31) * kPi, 12, 0.58);
                        append_scaled_double_field(result, "gps_crc_m", std::ldexp(static_cast<double>(crc_raw), -5), 3, 0.56);
                        append_scaled_double_field(result, "gps_omega_rad", std::ldexp(static_cast<double>(omega_raw), -31) * kPi, 12, 0.56);
                        append_scaled_double_field(result, "gps_omega_dot_rad_s", std::ldexp(static_cast<double>(omega_dot_raw), -43) * kPi, 15, 0.56);
                        append_scaled_double_field(result, "gps_idot_rad_s", std::ldexp(static_cast<double>(idot_raw), -43) * kPi, 15, 0.54);
                        append_scaled_double_field(result, "gnss_cic_rad", std::ldexp(static_cast<double>(cic_raw), -29), 15, 0.60);
                        append_scaled_double_field(result, "gnss_right_ascension_rad", std::ldexp(static_cast<double>(omega0_raw), -31) * kPi, 12, 0.60);
                        append_scaled_double_field(result, "gnss_cis_rad", std::ldexp(static_cast<double>(cis_raw), -29), 15, 0.58);
                        append_scaled_double_field(result, "gnss_inclination_rad", std::ldexp(static_cast<double>(i0_raw), -31) * kPi, 12, 0.58);
                        append_scaled_double_field(result, "gnss_crc_m", std::ldexp(static_cast<double>(crc_raw), -5), 3, 0.56);
                        append_scaled_double_field(result, "gnss_argument_of_perigee_rad", std::ldexp(static_cast<double>(omega_raw), -31) * kPi, 12, 0.56);
                        append_scaled_double_field(result, "gnss_right_ascension_rate_rad_s", std::ldexp(static_cast<double>(omega_dot_raw), -43) * kPi, 15, 0.56);
                        append_scaled_double_field(result, "gnss_inclination_rate_rad_s", std::ldexp(static_cast<double>(idot_raw), -43) * kPi, 15, 0.54);
                        result.fields.push_back(make_field(
                            "gps_ephemeris_fragment_hex",
                            bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 240U),
                            0.62));
                    }
                }
            }
            if (lnav_visible_words >= 10U) {
                result.fields.push_back(make_field(
                    "gps_lnav_subframe_payload_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 60U, 240U),
                    0.66));
            }
        }
    }
    result.fields.push_back(make_field(
        "acquisition_grade",
        acquisition_grade,
        std::max(0.45, acquisition_score)));
    result.fields.push_back(make_field(
        "acquisition_grade_score",
        format_decimal(acquisition_score, 4),
        0.74));

    if (signal_match != nullptr) {
        result.fields.push_back(make_field(
            "signal_system_hint",
            signal_system_hint,
            std::clamp(signal_match->confidence, 0.40, 0.86)));
        result.fields.push_back(make_field(
            "code_family_hint",
            infer_navigation_code_family(report, signal_system_hint),
            0.72));
    } else {
        result.fields.push_back(make_field(
            "code_family_hint",
            infer_navigation_code_family(report, ""),
            0.60));
    }
    append_deep_decode_fields(
        result,
        navigation_deep_stage,
        "gnss_tracking_observables",
        tracking_ready_flag ? "gnss_observables_and_navbit_handoff"
                            : "gnss_tracking_loop_refine_handoff",
        navigation_l4_ready,
        tracking_ready_flag ? 0.82 : 0.72);

    result.note =
        "Prepared GNSS fine-capture metadata with PRN/code-phase/Doppler closure, tracking/bit-sync readiness, "
        "and coarse observables handoff for downstream navigation-message and solution extraction.";
    return result;
}

FrameParseResult parse_analog_monitor(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.success = match.success;
    result.path = DecodePathType::AnalogNarrowbandMonitor;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.payload_bit_offset > 0 ? match.payload_bit_offset : match.bit_offset;
    result.payload_bit_length = match.payload_bit_length;
    result.payload_sample_offset = match.sample_offset;
    std::string signal_system_hint = "Unknown";
    std::string modulation_hint = "Unknown";
    std::string polarization_hint = "Unknown";
    if (report.protocol.recommended_signal_match_index >= 0 &&
        static_cast<std::size_t>(report.protocol.recommended_signal_match_index) < report.protocol.signal_matches.size()) {
        const auto& signal_match =
            report.protocol.signal_matches[static_cast<std::size_t>(report.protocol.recommended_signal_match_index)];
        signal_system_hint = signal_match.system_name;
        modulation_hint = signal_match.modulation_hint;
        polarization_hint = signal_match.polarization;
    }
    const std::string analog_mode_hint = infer_analog_mode_hint(report, signal_system_hint, modulation_hint);

    result.fields.push_back(make_field(
        "monitor_state",
        match.success ? "carrier_locked" : "carrier_search",
        match.success ? 0.84 : 0.52));
    result.fields.push_back(make_field(
        "analog_mode_hint",
        analog_mode_hint,
        0.82));
    result.fields.push_back(make_field(
        "monitor_center_mhz",
        format_decimal(report.parameters.center_frequency_hz / 1.0e6, 6),
        0.88));
    result.fields.push_back(make_field(
        "carrier_center_mhz",
        format_decimal(report.parameters.center_frequency_hz / 1.0e6, 6),
        0.88));
    result.fields.push_back(make_field(
        "estimated_narrowband_khz",
        format_decimal(report.parameters.bandwidth_hz / 1.0e3, 3),
        0.84));
    result.fields.push_back(make_field(
        "tone_search_profile",
        match.handoff_profile.empty() ? "analog_narrowband_monitor" : match.handoff_profile,
        0.76));
    result.fields.push_back(make_field(
        "sync_confidence",
        format_decimal(match.confidence, 4),
        0.80));
    result.fields.push_back(make_field(
        "monitor_sample_rate_mhz",
        format_decimal(report.iq_capture.sample_rate_hz / 1.0e6, 6),
        report.iq_capture.sample_rate_hz > 0.0 ? 0.78 : 0.20));
    result.fields.push_back(make_field(
        "tone_monitor_window_hz",
        format_decimal(std::max(500.0, report.parameters.bandwidth_hz * 0.35), 2),
        0.72));
    result.fields.push_back(make_field(
        "handoff_bits_available",
        std::to_string(report.protocol.handoff.bit_count),
        report.protocol.handoff.valid ? 0.80 : 0.30));
    result.fields.push_back(make_field(
        "handoff_payload_coverage",
        format_decimal(match.payload_coverage, 4),
        0.70));
    if (report.protocol.handoff.valid && !report.protocol.handoff.hard_bits.empty()) {
        result.fields.push_back(make_field(
            "monitor_fragment_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, 0, std::min<std::size_t>(64, report.protocol.handoff.hard_bits.size())),
            0.70));
        result.fields.push_back(make_field(
            "monitor_word0_hex",
            bits_to_hex_string(report.protocol.handoff.hard_bits, 0, std::min<std::size_t>(16, report.protocol.handoff.hard_bits.size())),
            0.66));
        if (report.protocol.handoff.hard_bits.size() >= 32U) {
            result.fields.push_back(make_field(
                "monitor_word1_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, 16U, 16),
                0.64));
        }
    }
    result.fields.push_back(make_field("signal_system_hint", signal_system_hint, signal_system_hint == "Unknown" ? 0.20 : 0.72));
    result.fields.push_back(make_field("signal_modulation_hint", modulation_hint, modulation_hint == "Unknown" ? 0.20 : 0.70));
    result.fields.push_back(make_field("signal_polarization_hint", polarization_hint, polarization_hint == "Unknown" ? 0.20 : 0.68));
    const bool analog_plugin_ready = !protocol_field_value(report, "decoder_plugin_key").empty();
    if (!protocol_field_value(report, "decoder_plugin_family").empty()) {
        result.fields.push_back(make_field(
            "decoder_plugin_family",
            protocol_field_value(report, "decoder_plugin_family"),
            0.66));
    }
    if (!protocol_field_value(report, "decoder_plugin_key").empty()) {
        result.fields.push_back(make_field(
            "decoder_plugin_key",
            protocol_field_value(report, "decoder_plugin_key"),
            0.66));
    }
    if (!protocol_field_value(report, "decoder_plugin_stage").empty()) {
        result.fields.push_back(make_field(
            "decoder_plugin_stage",
            protocol_field_value(report, "decoder_plugin_stage"),
            0.64));
    }
    if (!protocol_field_value(report, "decoder_plugin_contract").empty()) {
        result.fields.push_back(make_field(
            "decoder_plugin_contract",
            protocol_field_value(report, "decoder_plugin_contract"),
            0.62));
    }
    result.fields.push_back(make_field("plugin_decode_ready", yes_no(analog_plugin_ready), analog_plugin_ready ? 0.74 : 0.46));
    append_deep_decode_fields(
        result,
        analog_plugin_ready ? "analog_monitor_fragment_parsed" : "analog_carrier_monitor_parsed",
        "analog_subcarrier_monitor",
        "analog_audio_video_plugin_handoff",
        match.success,
        analog_plugin_ready ? 0.78 : 0.70);

    result.note =
        "Prepared analog narrowband monitoring entry with plugin-ready audio/video/subcarrier handoff.";
    return result;
}

FrameParseResult parse_plugin_handoff(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.success = match.success;
    result.path = DecodePathType::PluginPayloadHandoff;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_bit_offset = match.payload_bit_offset > 0 ? match.payload_bit_offset : match.bit_offset;
    result.payload_bit_length = match.payload_bit_length;
    result.payload_sample_offset = match.sample_offset;

    const std::string plugin_family = protocol_field_value(report, "decoder_plugin_family");
    const std::string plugin_key = protocol_field_value(report, "decoder_plugin_key");
    const std::string plugin_stage = protocol_field_value(report, "decoder_plugin_stage");
    const std::string plugin_contract = protocol_field_value(report, "decoder_plugin_contract");
    const std::string plugin_priority = protocol_field_value(report, "decoder_plugin_priority");
    const std::string service_domain = protocol_field_value(report, "service_domain_hint");
    const std::string service_hint = protocol_field_value(report, "service_hint");
    const std::string framing_hint = protocol_field_value(report, "framing_hint");
    const std::string adaptive_modcod_hint = protocol_field_value(report, "adaptive_modcod_hint");
    const std::string signal_modulation_hint = protocol_field_value(report, "signal_modulation_hint");
    const std::string signal_application = protocol_field_value(report, "signal_application");
    const std::string signal_band = protocol_field_value(report, "signal_band");
    const SignalCatalogMatch* signal_match = recommended_signal_match(report);
    const std::string signal_system_hint = signal_match != nullptr ? signal_match->system_name : "Unknown";
    const std::string fragment_preview_hex =
        (report.protocol.handoff.valid && !report.protocol.handoff.hard_bits.empty())
            ? bits_to_hex_string(
                  report.protocol.handoff.hard_bits,
                  result.payload_bit_offset,
                  std::min<std::size_t>(64, result.payload_bit_length))
            : "";
    const bool plugin_decode_ready = !plugin_key.empty() && result.payload_bit_length >= 32U;

    std::string payload_entry_class = "plugin_payload_fragment";
    std::string access_pattern_hint = "custom_payload_fragment";
    std::string payload_stage_state =
        result.payload_bit_length >= 128U ? "plugin_fragment_ready"
                                          : (result.payload_bit_length >= 32U ? "plugin_fragment_partial"
                                                                              : "plugin_fragment_thin");

    if (plugin_family == "broadband_vsat") {
        payload_entry_class = "broadband_packet_fragment";
        access_pattern_hint = "packetized_broadband_or_encapsulation_fragment";
    } else if (plugin_family == "mobile_lband_satcom") {
        payload_entry_class = "mobile_lband_fragment";
        access_pattern_hint = "mobile_lband_burst_or_channel_fragment";
    } else if (plugin_family == "generic_satcom") {
        payload_entry_class = "generic_private_fragment";
        access_pattern_hint = "generic_or_proprietary_payload_fragment";
    } else if (plugin_family == "analog_transponder") {
        payload_entry_class = "analog_plugin_handoff";
        access_pattern_hint = "audio_video_subcarrier_monitor";
    }

    if (signal_system_hint.find("Iridium") != std::string::npos) {
        access_pattern_hint = "iridium_burst_or_ring_channel_candidate";
    } else if (signal_system_hint.find("Globalstar") != std::string::npos) {
        access_pattern_hint = "globalstar_cdma_or_packet_fragment";
    } else if (signal_system_hint.find("Thuraya") != std::string::npos ||
               signal_system_hint.find("Inmarsat") != std::string::npos) {
        access_pattern_hint = "lband_continuous_or_tdma_fragment";
    } else if (signal_system_hint.find("Military") != std::string::npos) {
        access_pattern_hint = "private_military_payload_fragment";
    }

    result.fields.push_back(make_field("plugin_payload_ready", result.success ? "yes" : "no", result.success ? 0.82 : 0.40));
    result.fields.push_back(make_field("plugin_family", plugin_family.empty() ? "unknown" : plugin_family, plugin_family.empty() ? 0.30 : 0.78));
    result.fields.push_back(make_field("plugin_key", plugin_key.empty() ? "unknown" : plugin_key, plugin_key.empty() ? 0.30 : 0.78));
    result.fields.push_back(make_field("plugin_stage", plugin_stage.empty() ? "unknown" : plugin_stage, plugin_stage.empty() ? 0.28 : 0.74));
    result.fields.push_back(make_field("plugin_contract", plugin_contract.empty() ? "unknown" : plugin_contract, plugin_contract.empty() ? 0.26 : 0.72));
    result.fields.push_back(make_field("plugin_priority", plugin_priority.empty() ? "unknown" : plugin_priority, plugin_priority.empty() ? 0.24 : 0.70));
    result.fields.push_back(make_field("payload_entry_class", payload_entry_class, 0.76));
    result.fields.push_back(make_field("access_pattern_hint", access_pattern_hint, 0.74));
    result.fields.push_back(make_field("payload_stage_state", payload_stage_state, 0.74));
    result.fields.push_back(make_field("payload_fragment_bits_visible", std::to_string(result.payload_bit_length), 0.82));
    result.fields.push_back(make_field("payload_fragment_coverage", format_decimal(match.payload_coverage, 4), 0.76));
    result.fields.push_back(make_field("handoff_profile", match.handoff_profile.empty() ? "Plugin_Handoff_Window" : match.handoff_profile, 0.76));
    result.fields.push_back(make_field("signal_system_hint", signal_system_hint, signal_system_hint == "Unknown" ? 0.20 : 0.74));
    result.fields.push_back(make_field("signal_band_hint", signal_band.empty() ? "Unknown" : signal_band, signal_band.empty() ? 0.20 : 0.70));
    result.fields.push_back(make_field("signal_modulation_hint", signal_modulation_hint.empty() ? "Unknown" : signal_modulation_hint, signal_modulation_hint.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field("signal_application_hint", signal_application.empty() ? "Unknown" : signal_application, signal_application.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field("service_domain_hint", service_domain.empty() ? "Unknown" : service_domain, service_domain.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field("service_hint", service_hint.empty() ? "Unknown" : service_hint, service_hint.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field("framing_hint", framing_hint.empty() ? "Unknown" : framing_hint, framing_hint.empty() ? 0.20 : 0.68));
    result.fields.push_back(make_field("adaptive_modcod_hint", adaptive_modcod_hint.empty() ? "Unknown" : adaptive_modcod_hint, adaptive_modcod_hint.empty() ? 0.20 : 0.66));
    if (!fragment_preview_hex.empty()) {
        result.fields.push_back(make_field("payload_fragment_preview_hex", fragment_preview_hex, 0.70));
        result.fields.push_back(make_field(
            "plugin_word0_hex",
            bits_to_hex_string(
                report.protocol.handoff.hard_bits,
                result.payload_bit_offset,
                std::min<std::size_t>(16, result.payload_bit_length)),
            0.66));
        if (result.payload_bit_length >= 32U) {
            result.fields.push_back(make_field(
                "plugin_word1_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 16U, 16),
                0.64));
        }
    }
    result.fields.push_back(make_field("plugin_decode_ready", yes_no(plugin_decode_ready), plugin_decode_ready ? 0.76 : 0.48));
    append_deep_decode_fields(
        result,
        plugin_decode_ready ? "plugin_decode_contract_ready" : "plugin_fragment_parsed",
        plugin_family.empty() ? payload_entry_class : plugin_family,
        plugin_contract.empty() ? "custom_plugin_payload_contract" : plugin_contract,
        plugin_decode_ready,
        0.80);

    result.note =
        "Promoted protocol handoff bits into a structured plugin payload entry for broadband/mobile/proprietary chains.";
    return result;
}

FrameParseResult parse_dvb_bbheader(const TargetReport& report, const FrameSyncMatch& match) {
    FrameParseResult result;
    result.path = DecodePathType::DVBS2BasebandFrame;
    result.frame_sync_strategy = match.frame_sync_strategy;
    result.payload_sample_offset = match.sample_offset;

    if (!report.protocol.handoff.valid || report.protocol.handoff.hard_bits.size() < match.bit_offset + 80) {
        result.note = "DVB BBHEADER matched, but the handoff fragment does not contain the full 80-bit header.";
        return result;
    }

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

    if (!read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 0, 2, ts_gs) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 2, 1, sis_mis) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 3, 1, ccm_acm) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 4, 1, issyi) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 5, 1, npd) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 6, 2, rolloff) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 8, 8, matype2) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 16, 16, upl) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 32, 16, dfl) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 48, 8, sync) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 56, 16, syncd) ||
        !read_bits(report.protocol.handoff.hard_bits, match.bit_offset + 72, 8, crc8)) {
        result.note = "DVB BBHEADER matched, but the parser could not extract all MATYPE/UPL/DFL fields.";
        return result;
    }

    const std::vector<int> header_prefix = slice_bits(report.protocol.handoff.hard_bits, match.bit_offset, 72);
    const bool crc_ok = header_prefix.size() == 72 && compute_dvb_bbheader_crc8(header_prefix) == crc8;
    const std::string fecframe_hint = note_field_value(match.note, "fecframe_hint");
    const std::string payload_coverage_hint = note_field_value(match.note, "payload_coverage");
    const std::string soft_confidence_hint = note_field_value(match.note, "soft_confidence");

    result.payload_bit_offset = match.bit_offset + 80;
    result.payload_bit_length = std::min<std::size_t>(
        static_cast<std::size_t>(dfl),
        report.protocol.handoff.hard_bits.size() > result.payload_bit_offset
            ? report.protocol.handoff.hard_bits.size() - result.payload_bit_offset
            : 0);

    const std::string stream_format = dvb_stream_format_name(ts_gs);
    const std::string payload_fragment_status =
        result.payload_bit_length >= static_cast<std::size_t>(dfl)
            ? "full_data_field_visible"
            : (result.payload_bit_length >= 8U ? "partial_data_field_visible" : "header_only");
    const std::size_t payload_bytes_visible = result.payload_bit_length / 8U;
    const std::size_t upl_bytes = upl / 8U;
    const std::size_t syncd_visible_offset =
        syncd != 0xFFFFU ? std::min<std::size_t>(syncd, result.payload_bit_length) : result.payload_bit_length;

    result.fields.push_back(make_field("matype1_ts_gs", std::to_string(ts_gs), 0.96));
    result.fields.push_back(make_field("matype1_stream_format", stream_format, 0.96));
    result.fields.push_back(make_field("matype1_sis_mis", std::to_string(sis_mis), 0.94));
    result.fields.push_back(make_field("matype1_ccm_acm", std::to_string(ccm_acm), 0.94));
    result.fields.push_back(make_field("matype1_issy_indicator", std::to_string(issyi), 0.92));
    result.fields.push_back(make_field("matype1_null_packet_deletion", std::to_string(npd), 0.92));
    result.fields.push_back(make_field("matype1_rolloff_index", std::to_string(rolloff), 0.94));
    result.fields.push_back(make_field("matype1_rolloff_hint", dvb_rolloff_name(rolloff), 0.90));
    result.fields.push_back(make_field("matype2_isi_or_reserved", std::to_string(matype2), 0.90));
    result.fields.push_back(make_field("upl_bits", std::to_string(upl), 0.92));
    result.fields.push_back(make_field("dfl_bits", std::to_string(dfl), 0.92));
    result.fields.push_back(make_field("sync_byte", format_hex(sync, 2), 0.90));
    result.fields.push_back(make_field("syncd_bits", std::to_string(syncd), 0.90));
    result.fields.push_back(make_field("bbheader_crc8", format_hex(crc8, 2), 0.88));
    result.fields.push_back(make_field("bbheader_crc_valid", crc_ok ? "yes" : "no", crc_ok ? 0.98 : 0.20));
    result.fields.push_back(make_field("input_stream_mode", sis_mis != 0U ? "multiple_input_stream" : "single_input_stream", 0.84));
    result.fields.push_back(make_field("input_stream_identifier", std::to_string(matype2), 0.82));
    result.fields.push_back(make_field("payload_bits_visible", std::to_string(result.payload_bit_length), 0.86));
    result.fields.push_back(make_field("payload_bytes_visible", std::to_string(payload_bytes_visible), 0.84));
    result.fields.push_back(make_field("payload_fragment_status", payload_fragment_status, 0.82));
    result.fields.push_back(make_field("payload_fragment_coverage", payload_coverage_hint.empty() ? format_decimal(match.payload_coverage, 4) : payload_coverage_hint, 0.80));
    result.fields.push_back(make_field("fecframe_length_hint", fecframe_hint.empty() ? (dfl >= 3072U ? "normal_or_long" : "short_or_burst") : fecframe_hint, 0.78));
    result.fields.push_back(make_field("bbheader_soft_confidence", soft_confidence_hint.empty() ? format_decimal(match.confidence, 4) : soft_confidence_hint, 0.74));
    result.fields.push_back(make_field("issy_status", issyi != 0U ? "issy_field_expected" : "issy_not_present", 0.76));
    result.fields.push_back(make_field("null_packet_deletion_status", npd != 0U ? "null_packet_deletion_enabled" : "null_packet_deletion_disabled", 0.76));
    result.fields.push_back(make_field(
        "payload_preview_hex",
        bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, std::min<std::size_t>(64, result.payload_bit_length)),
        result.payload_bit_length >= 8U ? 0.74 : 0.30));
    std::string dvb_deep_stage = "bbframe_payload_fragment_parsed";
    std::string dvb_deep_scope = "bbframe_payload";
    std::string dvb_deep_contract = "bbframe_payload_router_ready";
    bool dvb_l4_ready = crc_ok && result.payload_bit_length >= 16U;

    if (stream_format == "transport_stream") {
        const std::size_t ts_slots_visible =
            periodic_sync_slots_visible(result.payload_bit_length, syncd_visible_offset, upl);
        const std::size_t ts_sync_matches = periodic_sync_matches(
            report.protocol.handoff.hard_bits,
            result.payload_bit_offset,
            result.payload_bit_length,
            syncd_visible_offset,
            upl,
            sync,
            std::max<std::size_t>(1U, std::min<std::size_t>(ts_slots_visible, 4U)));
        const std::string ts_sync_lock =
            ts_slots_visible == 0U ? "sync_offset_out_of_view"
                                   : (ts_sync_matches == 0U ? "no_sync_byte_visible"
                                                            : (ts_sync_matches >= std::min<std::size_t>(ts_slots_visible, 2U)
                                                                   ? "ts_sync_locked"
                                                                   : "ts_sync_partial"));
        result.fields.push_back(make_field("payload_next_stage", "MPEG_TS_packet_deframe", 0.84));
        result.fields.push_back(make_field("ts_packet_length_bytes", std::to_string(upl_bytes), 0.84));
        result.fields.push_back(make_field("ts_syncd_bits", std::to_string(syncd), 0.82));
        result.fields.push_back(make_field("ts_packet_slots_visible", std::to_string(ts_slots_visible), 0.80));
        result.fields.push_back(make_field("ts_sync_matches_visible", std::to_string(ts_sync_matches), 0.80));
        result.fields.push_back(make_field("ts_sync_lock", ts_sync_lock, ts_sync_matches > 0U ? 0.82 : 0.54));
        const std::size_t ts_visible_window_bits =
            syncd_visible_offset <= result.payload_bit_length ? (result.payload_bit_length - syncd_visible_offset) : 0U;
        const std::size_t ts_complete_packets_visible = upl > 0U ? (ts_visible_window_bits / upl) : 0U;
        const std::size_t ts_partial_packet_tail_bits = upl > 0U ? (ts_visible_window_bits % upl) : 0U;
        result.fields.push_back(make_field(
            "ts_complete_packets_visible",
            std::to_string(ts_complete_packets_visible),
            ts_complete_packets_visible > 0U ? 0.78 : 0.48));
        result.fields.push_back(make_field(
            "ts_partial_packet_tail_bits",
            std::to_string(ts_partial_packet_tail_bits),
            ts_partial_packet_tail_bits > 0U ? 0.64 : 0.54));
        result.fields.push_back(make_field(
            "ts_multi_packet_visibility_state",
            ts_complete_packets_visible >= 2U
                ? "multiple_complete_packets_visible"
                : (ts_complete_packets_visible == 1U
                       ? (ts_partial_packet_tail_bits > 0U ? "single_packet_plus_partial_tail" : "single_packet_only")
                       : (ts_partial_packet_tail_bits > 0U ? "partial_packet_only" : "no_complete_packet_visible")),
            ts_complete_packets_visible >= 1U ? 0.74 : 0.48));
        const std::size_t ts_header_offset = result.payload_bit_offset + syncd_visible_offset;
        if (ts_header_offset + 32U <= report.protocol.handoff.hard_bits.size()) {
            unsigned sync_visible = 0;
            unsigned tei = 0;
            unsigned pusi = 0;
            unsigned priority = 0;
            unsigned pid = 0;
            unsigned scrambling = 0;
            unsigned adaptation_control = 0;
            unsigned continuity_counter = 0;
            if (read_bits(report.protocol.handoff.hard_bits, ts_header_offset, 8, sync_visible) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 8, 1, tei) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 9, 1, pusi) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 10, 1, priority) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 11, 13, pid) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 24, 2, scrambling) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 26, 2, adaptation_control) &&
                read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 28, 4, continuity_counter)) {
                result.fields.push_back(make_field("ts_first_packet_sync_byte", format_hex(sync_visible, 2), 0.86));
                result.fields.push_back(make_field("ts_first_packet_sync_valid", sync_visible == sync ? "yes" : "no", sync_visible == sync ? 0.86 : 0.40));
                result.fields.push_back(make_field("ts_first_packet_pid", std::to_string(pid), 0.84));
                result.fields.push_back(make_field("ts_first_packet_payload_unit_start", pusi != 0U ? "yes" : "no", 0.80));
                result.fields.push_back(make_field("ts_first_packet_transport_error", tei != 0U ? "yes" : "no", 0.76));
                result.fields.push_back(make_field("ts_first_packet_priority", priority != 0U ? "yes" : "no", 0.76));
                result.fields.push_back(make_field("ts_first_packet_scrambling_control", std::to_string(scrambling), 0.78));
                result.fields.push_back(make_field(
                    "ts_first_packet_scrambling_state",
                    scrambling == 0U ? "not_scrambled" : "scrambled_or_controlled",
                    scrambling == 0U ? 0.74 : 0.60));
                result.fields.push_back(make_field("ts_first_packet_adaptation_control", std::to_string(adaptation_control), 0.78));
                result.fields.push_back(make_field("ts_first_packet_continuity_counter", std::to_string(continuity_counter), 0.78));
                result.fields.push_back(make_field(
                    "ts_packet_route_key",
                    "PID_" + std::to_string(pid) + "_CC_" + std::to_string(continuity_counter),
                    0.72));
                result.fields.push_back(make_field("ts_first_packet_header_hex", bits_to_hex_string(report.protocol.handoff.hard_bits, ts_header_offset, 32), 0.78));
                dvb_deep_stage = "mpeg_ts_packet_header_parsed";
                dvb_deep_scope = "mpeg_ts_packet";
                dvb_deep_contract = "mpeg_ts_packet_router_ready";
                dvb_l4_ready = crc_ok;

                std::size_t ts_payload_offset = ts_header_offset + 32U;
                const bool payload_visible = adaptation_control == 1U || adaptation_control == 3U;
                unsigned adaptation_length = 0;
                if ((adaptation_control == 2U || adaptation_control == 3U) &&
                    ts_header_offset + 40U <= report.protocol.handoff.hard_bits.size()) {
                    if (read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 32U, 8, adaptation_length)) {
                        result.fields.push_back(make_field("ts_first_packet_adaptation_length", std::to_string(adaptation_length), 0.74));
                        if (adaptation_length > 0U &&
                            ts_header_offset + 48U <= report.protocol.handoff.hard_bits.size()) {
                            unsigned adaptation_flags = 0;
                            if (read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 40U, 8U, adaptation_flags)) {
                                const bool discontinuity_indicator = (adaptation_flags & 0x80U) != 0U;
                                const bool random_access_indicator = (adaptation_flags & 0x40U) != 0U;
                                const bool elementary_stream_priority_indicator = (adaptation_flags & 0x20U) != 0U;
                                const bool pcr_flag = (adaptation_flags & 0x10U) != 0U;
                                const bool opcr_flag = (adaptation_flags & 0x08U) != 0U;
                                const bool splicing_point_flag = (adaptation_flags & 0x04U) != 0U;
                                const bool transport_private_data_flag = (adaptation_flags & 0x02U) != 0U;
                                const bool adaptation_field_extension_flag = (adaptation_flags & 0x01U) != 0U;
                                result.fields.push_back(make_field("ts_first_packet_adaptation_flags_hex", format_hex(adaptation_flags, 2), 0.70));
                                result.fields.push_back(make_field("ts_first_packet_random_access", yes_no(random_access_indicator), 0.68));
                                result.fields.push_back(make_field("ts_first_packet_discontinuity", yes_no(discontinuity_indicator), 0.66));
                                result.fields.push_back(make_field("ts_first_packet_es_priority", yes_no(elementary_stream_priority_indicator), 0.64));
                                result.fields.push_back(make_field("ts_first_packet_pcr_flag", yes_no(pcr_flag), 0.70));
                                result.fields.push_back(make_field("ts_first_packet_opcr_flag", yes_no(opcr_flag), 0.62));
                                result.fields.push_back(make_field("ts_first_packet_splicing_point_flag", yes_no(splicing_point_flag), 0.62));
                                result.fields.push_back(make_field("ts_first_packet_private_data_flag", yes_no(transport_private_data_flag), 0.62));
                                result.fields.push_back(make_field("ts_first_packet_adaptation_extension_flag", yes_no(adaptation_field_extension_flag), 0.62));
                                if (pcr_flag && adaptation_length >= 7U &&
                                    ts_header_offset + 96U <= report.protocol.handoff.hard_bits.size()) {
                                    unsigned pcr_base_high = 0;
                                    unsigned pcr_base_low = 0;
                                    unsigned pcr_extension = 0;
                                    if (read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 48U, 32U, pcr_base_high) &&
                                        read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 80U, 1U, pcr_base_low) &&
                                        read_bits(report.protocol.handoff.hard_bits, ts_header_offset + 87U, 9U, pcr_extension)) {
                                        const unsigned long long pcr_base =
                                            (static_cast<unsigned long long>(pcr_base_high) << 1U) |
                                            static_cast<unsigned long long>(pcr_base_low);
                                        const unsigned long long pcr_27mhz =
                                            pcr_base * 300ULL + static_cast<unsigned long long>(pcr_extension);
                                        result.fields.push_back(make_field("ts_first_packet_pcr_base", std::to_string(pcr_base), 0.70));
                                        result.fields.push_back(make_field("ts_first_packet_pcr_extension", std::to_string(pcr_extension), 0.68));
                                        result.fields.push_back(make_field("ts_first_packet_pcr_27mhz", std::to_string(pcr_27mhz), 0.68));
                                    }
                                }
                            }
                        }
                        ts_payload_offset = ts_header_offset + 40U + static_cast<std::size_t>(adaptation_length) * 8U;
                    }
                }

                const std::size_t ts_payload_expected_bytes =
                    adaptation_control == 1U
                        ? 184U
                        : (adaptation_control == 3U
                               ? (adaptation_length <= 183U ? 183U - static_cast<std::size_t>(adaptation_length) : 0U)
                               : 0U);
                result.fields.push_back(make_field(
                    "ts_first_packet_payload_expected_bytes",
                    std::to_string(ts_payload_expected_bytes),
                    payload_visible ? 0.70 : 0.56));
                if (payload_visible && ts_payload_offset <= report.protocol.handoff.hard_bits.size()) {
                    const std::size_t ts_packet_slot_end =
                        std::min(report.protocol.handoff.hard_bits.size(), ts_header_offset + upl);
                    result.fields.push_back(make_field("ts_payload_offset_bits", std::to_string(ts_payload_offset), 0.74));
                    const std::size_t ts_payload_visible_bits =
                        ts_payload_offset < ts_packet_slot_end
                            ? std::min(
                                  available_bits(report.protocol.handoff.hard_bits, ts_payload_offset),
                                  ts_packet_slot_end - ts_payload_offset)
                            : 0U;
                    const std::size_t ts_payload_visible_bytes = ts_payload_visible_bits / 8U;
                    const std::size_t ts_payload_remaining_bytes =
                        ts_payload_expected_bytes > ts_payload_visible_bytes
                            ? ts_payload_expected_bytes - ts_payload_visible_bytes
                            : 0U;
                    result.fields.push_back(make_field(
                        "ts_first_packet_payload_visible_bytes",
                        std::to_string(ts_payload_visible_bytes),
                        ts_payload_visible_bytes > 0U ? 0.70 : 0.46));
                    result.fields.push_back(make_field(
                        "ts_first_packet_payload_remaining_bytes",
                        std::to_string(ts_payload_remaining_bytes),
                        0.68));
                    result.fields.push_back(make_field(
                        "ts_first_packet_payload_entry_status",
                        ts_payload_visible_bytes >= ts_payload_expected_bytes && ts_payload_expected_bytes > 0U
                            ? "complete_payload_visible"
                            : (ts_payload_visible_bytes > 0U ? "payload_fragment_visible" : "payload_empty"),
                        ts_payload_visible_bytes >= ts_payload_expected_bytes && ts_payload_expected_bytes > 0U ? 0.70
                                                                                                                : (ts_payload_visible_bytes > 0U ? 0.62 : 0.44)));
                    result.fields.push_back(make_field(
                        "ts_payload_route_key",
                        "PID_" + std::to_string(pid) + "_CC_" + std::to_string(continuity_counter) + "_PAYLOAD",
                        0.70));
                    if (ts_payload_visible_bits > 0U) {
                        result.fields.push_back(make_field(
                            "ts_first_packet_payload_preview_hex",
                            bits_to_hex_string(
                                report.protocol.handoff.hard_bits,
                                ts_payload_offset,
                                std::min<std::size_t>(32U, ts_payload_visible_bits)),
                            0.70));
                    }
                    if (pusi != 0U && ts_payload_visible_bits >= 8U) {
                        unsigned pointer_field = 0;
                        if (read_bits(report.protocol.handoff.hard_bits, ts_payload_offset, 8, pointer_field)) {
                            result.fields.push_back(make_field("ts_pointer_field", std::to_string(pointer_field), 0.72));
                            const std::size_t psi_section_offset =
                                ts_payload_offset + 8U + static_cast<std::size_t>(pointer_field) * 8U;
                            if (psi_section_offset + 64U <= report.protocol.handoff.hard_bits.size()) {
                                unsigned table_id = 0;
                                unsigned section_syntax_indicator = 0;
                                unsigned section_length = 0;
                                if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset, 8, table_id) &&
                                    read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 8U, 1, section_syntax_indicator) &&
                                    read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 12U, 12, section_length)) {
                                    result.fields.push_back(make_field("mpeg_table_id", format_hex(table_id, 2), 0.76));
                                    result.fields.push_back(make_field("mpeg_table_name", mpeg_table_name(table_id), 0.74));
                                    result.fields.push_back(make_field("mpeg_section_syntax_indicator", yes_no(section_syntax_indicator != 0U), 0.72));
                                    result.fields.push_back(make_field("mpeg_section_length", std::to_string(section_length), 0.72));
                                    const std::size_t mpeg_section_total_bytes = static_cast<std::size_t>(section_length) + 3U;
                                    const std::size_t mpeg_section_visible_bytes =
                                        available_bits(report.protocol.handoff.hard_bits, psi_section_offset) / 8U;
                                    const double mpeg_section_completion =
                                        mpeg_section_total_bytes > 0U
                                            ? std::min(1.0, static_cast<double>(mpeg_section_visible_bytes) / static_cast<double>(mpeg_section_total_bytes))
                                            : 0.0;
                                    result.fields.push_back(make_field("mpeg_section_total_bytes", std::to_string(mpeg_section_total_bytes), 0.70));
                                    result.fields.push_back(make_field("mpeg_section_visible_bytes", std::to_string(mpeg_section_visible_bytes), 0.70));
                                    result.fields.push_back(make_field("mpeg_section_completion_ratio", format_decimal(mpeg_section_completion, 4), 0.68));
                                    result.fields.push_back(make_field(
                                        "mpeg_section_visibility_status",
                                        mpeg_section_visible_bytes >= mpeg_section_total_bytes
                                            ? "complete_section_visible"
                                            : "section_fragment_visible",
                                        mpeg_section_visible_bytes >= mpeg_section_total_bytes ? 0.72 : 0.62));
                                    result.fields.push_back(make_field(
                                        "mpeg_section_entry_status",
                                        mpeg_section_visible_bytes >= mpeg_section_total_bytes
                                            ? "complete_section_entry"
                                            : "section_fragment_entry",
                                        mpeg_section_visible_bytes >= mpeg_section_total_bytes ? 0.70 : 0.60));
                                    result.fields.push_back(make_field(
                                        "mpeg_section_header_hex",
                                        bits_to_hex_string(report.protocol.handoff.hard_bits, psi_section_offset, 64),
                                        0.70));
                                    if (section_syntax_indicator != 0U) {
                                        unsigned table_id_extension = 0;
                                        unsigned version_number = 0;
                                        unsigned current_next_indicator = 0;
                                        unsigned section_number = 0;
                                        unsigned last_section_number = 0;
                                        if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 24U, 16U, table_id_extension) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 42U, 5U, version_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 47U, 1U, current_next_indicator) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 48U, 8U, section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 56U, 8U, last_section_number)) {
                                            result.fields.push_back(make_field("mpeg_table_extension", std::to_string(table_id_extension), 0.72));
                                            result.fields.push_back(make_field("mpeg_version_number", std::to_string(version_number), 0.70));
                                            result.fields.push_back(make_field("mpeg_current_next_indicator", yes_no(current_next_indicator != 0U), 0.68));
                                            result.fields.push_back(make_field("mpeg_section_number", std::to_string(section_number), 0.68));
                                            result.fields.push_back(make_field("mpeg_last_section_number", std::to_string(last_section_number), 0.68));
                                            result.fields.push_back(make_field(
                                                "mpeg_table_expected_sections",
                                                std::to_string(static_cast<unsigned>(last_section_number) + 1U),
                                                0.66));
                                            result.fields.push_back(make_field(
                                                "mpeg_table_sections_remaining",
                                                std::to_string(
                                                    section_number <= last_section_number
                                                        ? static_cast<unsigned>(last_section_number - section_number)
                                                        : 0U),
                                                0.64));
                                            result.fields.push_back(make_field(
                                                "mpeg_section_multipart_state",
                                                section_number == last_section_number
                                                    ? "single_section_table"
                                                    : (section_number < last_section_number ? "multi_section_table"
                                                                                            : "section_number_out_of_range"),
                                                section_number <= last_section_number ? 0.66 : 0.44));
                                            result.fields.push_back(make_field(
                                                "mpeg_section_key",
                                                mpeg_table_name(table_id) + "_EXT_" + std::to_string(table_id_extension) +
                                                    "_SEC_" + std::to_string(section_number),
                                                0.70));
                                            result.fields.push_back(make_field(
                                                "mpeg_section_route_key",
                                                mpeg_table_name(table_id) + "_EXT_" + std::to_string(table_id_extension) +
                                                    "_SEC_" + std::to_string(section_number),
                                                0.68));
                                            result.fields.push_back(make_field(
                                                "mpeg_table_entry_status",
                                                section_number == last_section_number
                                                    ? "table_section_terminal_visible"
                                                    : "table_section_visible_multi_pending",
                                                0.64));
                                        }
                                    }
                                    if (mpeg_section_visible_bytes >= mpeg_section_total_bytes &&
                                        mpeg_section_total_bytes >= 4U &&
                                        psi_section_offset + mpeg_section_total_bytes * 8U <= report.protocol.handoff.hard_bits.size()) {
                                        const auto section_bytes = bits_to_bytes(
                                            report.protocol.handoff.hard_bits,
                                            psi_section_offset,
                                            mpeg_section_total_bytes * 8U);
                                        const std::size_t crc_offset =
                                            psi_section_offset + (mpeg_section_total_bytes - 4U) * 8U;
                                        unsigned received_crc = 0U;
                                        unsigned expected_crc = 0U;
                                        if (section_bytes.size() == mpeg_section_total_bytes) {
                                            received_crc =
                                                (static_cast<unsigned>(section_bytes[mpeg_section_total_bytes - 4U]) << 24U) |
                                                (static_cast<unsigned>(section_bytes[mpeg_section_total_bytes - 3U]) << 16U) |
                                                (static_cast<unsigned>(section_bytes[mpeg_section_total_bytes - 2U]) << 8U) |
                                                static_cast<unsigned>(section_bytes[mpeg_section_total_bytes - 1U]);
                                            std::vector<unsigned char> section_without_crc(
                                                section_bytes.begin(),
                                                section_bytes.end() - 4);
                                            expected_crc = mpeg_crc32_mpeg2(section_without_crc);
                                            result.fields.push_back(make_field(
                                                "mpeg_section_crc_expected_hex",
                                                format_hex(expected_crc, 8),
                                                0.64));
                                            result.fields.push_back(make_field(
                                                "mpeg_section_crc_status",
                                                expected_crc == received_crc ? "crc_valid" : "crc_mismatch",
                                                expected_crc == received_crc ? 0.70 : 0.54));
                                            result.fields.push_back(make_field(
                                                "mpeg_section_crc_valid",
                                                yes_no(expected_crc == received_crc),
                                                expected_crc == received_crc ? 0.72 : 0.56));
                                        }
                                        result.fields.push_back(make_field(
                                            "mpeg_section_crc32_hex",
                                            section_bytes.size() == mpeg_section_total_bytes
                                                ? format_hex(received_crc, 8)
                                                : bits_to_hex_string(report.protocol.handoff.hard_bits, crc_offset, 32U),
                                            0.66));
                                        result.fields.push_back(make_field("mpeg_section_crc_visible", "yes", 0.64));
                                    } else {
                                        result.fields.push_back(make_field("mpeg_section_crc_visible", "no", 0.52));
                                        result.fields.push_back(make_field("mpeg_section_crc_status", "crc_not_visible", 0.48));
                                        result.fields.push_back(make_field("mpeg_section_crc_valid", "no", 0.46));
                                    }
                                    dvb_deep_stage = "mpeg_ts_psi_section_parsed";
                                    dvb_deep_scope = "mpeg_ts_psi_si";
                                    dvb_deep_contract = "mpeg_ts_service_router_ready";
                                    dvb_l4_ready = true;

                                    if (table_id == 0x00U && psi_section_offset + 64U <= report.protocol.handoff.hard_bits.size()) {
                                        unsigned transport_stream_id = 0;
                                        unsigned version_number = 0;
                                        unsigned current_next_indicator = 0;
                                        unsigned section_number = 0;
                                        unsigned last_section_number = 0;
                                        if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 24U, 16, transport_stream_id) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 42U, 5, version_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 47U, 1, current_next_indicator) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 48U, 8, section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 56U, 8, last_section_number)) {
                                            result.fields.push_back(make_field("pat_transport_stream_id", std::to_string(transport_stream_id), 0.74));
                                            result.fields.push_back(make_field("pat_version_number", std::to_string(version_number), 0.72));
                                            result.fields.push_back(make_field("pat_current_next_indicator", yes_no(current_next_indicator != 0U), 0.70));
                                            result.fields.push_back(make_field("pat_section_number", std::to_string(section_number), 0.70));
                                            result.fields.push_back(make_field("pat_last_section_number", std::to_string(last_section_number), 0.70));
                                            if (section_length >= 9U) {
                                                result.fields.push_back(make_field(
                                                    "pat_program_count_estimate",
                                                    std::to_string((section_length - 9U) / 4U),
                                                    0.66));
                                            }
                                            dvb_deep_stage = "mpeg_pat_section_parsed";

                                            if (psi_section_offset + 96U <= report.protocol.handoff.hard_bits.size()) {
                                                unsigned program_number = 0;
                                                unsigned program_map_pid = 0;
                                                if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 64U, 16, program_number) &&
                                                    read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 83U, 13, program_map_pid)) {
                                                    result.fields.push_back(make_field("pat_program_number_0", std::to_string(program_number), 0.70));
                                                    result.fields.push_back(make_field("pat_program_map_pid_0", std::to_string(program_map_pid), 0.70));
                                                    result.fields.push_back(make_field(
                                                        "pat_route_key",
                                                        "PAT_TSID_" + std::to_string(transport_stream_id) + "_SEC_" +
                                                            std::to_string(section_number),
                                                        0.68));
                                                }
                                            }
                                        }
                                    } else if (table_id == 0x02U && psi_section_offset + 96U <= report.protocol.handoff.hard_bits.size()) {
                                        unsigned program_number = 0;
                                        unsigned version_number = 0;
                                        unsigned current_next_indicator = 0;
                                        unsigned section_number = 0;
                                        unsigned last_section_number = 0;
                                        unsigned pcr_pid = 0;
                                        unsigned program_info_length = 0;
                                        if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 24U, 16, program_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 42U, 5, version_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 47U, 1, current_next_indicator) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 48U, 8, section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 56U, 8, last_section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 67U, 13, pcr_pid) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 84U, 12, program_info_length)) {
                                            result.fields.push_back(make_field("pmt_program_number", std::to_string(program_number), 0.74));
                                            result.fields.push_back(make_field("pmt_version_number", std::to_string(version_number), 0.72));
                                            result.fields.push_back(make_field("pmt_current_next_indicator", yes_no(current_next_indicator != 0U), 0.70));
                                            result.fields.push_back(make_field("pmt_section_number", std::to_string(section_number), 0.70));
                                            result.fields.push_back(make_field("pmt_last_section_number", std::to_string(last_section_number), 0.70));
                                            result.fields.push_back(make_field("pmt_pcr_pid", std::to_string(pcr_pid), 0.74));
                                            result.fields.push_back(make_field("pmt_program_info_length", std::to_string(program_info_length), 0.72));
                                            result.fields.push_back(make_field(
                                                "pmt_route_key",
                                                "PMT_PRG_" + std::to_string(program_number) + "_SEC_" +
                                                    std::to_string(section_number),
                                                0.68));
                                            dvb_deep_stage = "mpeg_pmt_section_parsed";
                                            dvb_deep_scope = "mpeg_ts_program_map";
                                            dvb_deep_contract = "mpeg_ts_program_router_ready";
                                            dvb_l4_ready = true;

                                            const std::size_t es_loop_offset =
                                                psi_section_offset + 96U + static_cast<std::size_t>(program_info_length) * 8U;
                                            if (es_loop_offset + 40U <= report.protocol.handoff.hard_bits.size()) {
                                                unsigned stream_type = 0;
                                                unsigned elementary_pid = 0;
                                                unsigned es_info_length = 0;
                                                if (read_bits(report.protocol.handoff.hard_bits, es_loop_offset, 8, stream_type) &&
                                                    read_bits(report.protocol.handoff.hard_bits, es_loop_offset + 11U, 13, elementary_pid) &&
                                                    read_bits(report.protocol.handoff.hard_bits, es_loop_offset + 28U, 12, es_info_length)) {
                                                    result.fields.push_back(make_field("pmt_stream_type_0", format_hex(stream_type, 2), 0.72));
                                                    result.fields.push_back(make_field("pmt_stream_type_0_name", mpeg_stream_type_name(stream_type), 0.70));
                                                    result.fields.push_back(make_field("pmt_elementary_pid_0", std::to_string(elementary_pid), 0.72));
                                                    result.fields.push_back(make_field("pmt_es_info_length_0", std::to_string(es_info_length), 0.70));
                                                    result.fields.push_back(make_field(
                                                        "pmt_stream_descriptor_0_hex",
                                                        bits_to_hex_string(report.protocol.handoff.hard_bits, es_loop_offset, 40),
                                                        0.68));
                                                    const std::size_t es_entry_1_offset =
                                                        es_loop_offset + 40U + static_cast<std::size_t>(es_info_length) * 8U;
                                                    if (es_entry_1_offset + 40U <= report.protocol.handoff.hard_bits.size()) {
                                                        unsigned stream_type_1 = 0;
                                                        unsigned elementary_pid_1 = 0;
                                                        unsigned es_info_length_1 = 0;
                                                        if (read_bits(report.protocol.handoff.hard_bits, es_entry_1_offset, 8, stream_type_1) &&
                                                            read_bits(report.protocol.handoff.hard_bits, es_entry_1_offset + 11U, 13, elementary_pid_1) &&
                                                            read_bits(report.protocol.handoff.hard_bits, es_entry_1_offset + 28U, 12, es_info_length_1)) {
                                                            result.fields.push_back(make_field("pmt_stream_type_1", format_hex(stream_type_1, 2), 0.68));
                                                            result.fields.push_back(make_field("pmt_stream_type_1_name", mpeg_stream_type_name(stream_type_1), 0.66));
                                                            result.fields.push_back(make_field("pmt_elementary_pid_1", std::to_string(elementary_pid_1), 0.68));
                                                            result.fields.push_back(make_field("pmt_es_info_length_1", std::to_string(es_info_length_1), 0.66));
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    } else if (table_id == 0x40U && psi_section_offset + 80U <= report.protocol.handoff.hard_bits.size()) {
                                        unsigned network_id = 0;
                                        unsigned version_number = 0;
                                        unsigned current_next_indicator = 0;
                                        unsigned section_number = 0;
                                        unsigned last_section_number = 0;
                                        unsigned network_descriptors_length = 0;
                                        if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 24U, 16, network_id) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 42U, 5, version_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 47U, 1, current_next_indicator) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 48U, 8, section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 56U, 8, last_section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 68U, 12, network_descriptors_length)) {
                                            result.fields.push_back(make_field("nit_network_id", std::to_string(network_id), 0.74));
                                            result.fields.push_back(make_field("nit_version_number", std::to_string(version_number), 0.72));
                                            result.fields.push_back(make_field("nit_current_next_indicator", yes_no(current_next_indicator != 0U), 0.70));
                                            result.fields.push_back(make_field("nit_section_number", std::to_string(section_number), 0.70));
                                            result.fields.push_back(make_field("nit_last_section_number", std::to_string(last_section_number), 0.70));
                                            result.fields.push_back(make_field("nit_network_descriptors_length", std::to_string(network_descriptors_length), 0.70));
                                            result.fields.push_back(make_field(
                                                "nit_route_key",
                                                "NIT_NET_" + std::to_string(network_id) + "_SEC_" +
                                                    std::to_string(section_number),
                                                0.68));
                                            dvb_deep_stage = "mpeg_nit_section_parsed";
                                            dvb_deep_scope = "mpeg_ts_network_information";
                                            dvb_deep_contract = "mpeg_ts_network_router_ready";
                                            dvb_l4_ready = true;

                                            const std::size_t network_descriptor_offset = psi_section_offset + 80U;
                                            if (network_descriptors_length >= 2U &&
                                                network_descriptor_offset + static_cast<std::size_t>(network_descriptors_length) * 8U <= report.protocol.handoff.hard_bits.size()) {
                                                unsigned descriptor_tag = 0;
                                                unsigned descriptor_length = 0;
                                                if (read_bits(report.protocol.handoff.hard_bits, network_descriptor_offset, 8U, descriptor_tag) &&
                                                    read_bits(report.protocol.handoff.hard_bits, network_descriptor_offset + 8U, 8U, descriptor_length)) {
                                                    result.fields.push_back(make_field("nit_descriptor_tag_0", format_hex(descriptor_tag, 2), 0.66));
                                                    result.fields.push_back(make_field("nit_descriptor_length_0", std::to_string(descriptor_length), 0.64));
                                                    if (descriptor_tag == 0x40U && descriptor_length > 0U &&
                                                        network_descriptor_offset + 16U + static_cast<std::size_t>(descriptor_length) * 8U <= report.protocol.handoff.hard_bits.size()) {
                                                        const std::string network_name = read_ascii_text(
                                                            report.protocol.handoff.hard_bits,
                                                            network_descriptor_offset + 16U,
                                                            descriptor_length);
                                                        if (!network_name.empty()) {
                                                            result.fields.push_back(make_field("nit_network_name", network_name, 0.64));
                                                        }
                                                    }
                                                }
                                            }

                                            const std::size_t ts_loop_length_offset =
                                                psi_section_offset + 80U + static_cast<std::size_t>(network_descriptors_length) * 8U + 4U;
                                            unsigned transport_stream_loop_length = 0;
                                            if (read_bits(report.protocol.handoff.hard_bits, ts_loop_length_offset, 12U, transport_stream_loop_length)) {
                                                result.fields.push_back(make_field("nit_transport_stream_loop_length", std::to_string(transport_stream_loop_length), 0.66));
                                                const std::size_t ts_entry_offset = ts_loop_length_offset + 12U;
                                                if (ts_entry_offset + 48U <= report.protocol.handoff.hard_bits.size()) {
                                                    unsigned transport_stream_id = 0;
                                                    unsigned original_network_id = 0;
                                                    unsigned transport_descriptors_length = 0;
                                                    if (read_bits(report.protocol.handoff.hard_bits, ts_entry_offset, 16U, transport_stream_id) &&
                                                        read_bits(report.protocol.handoff.hard_bits, ts_entry_offset + 16U, 16U, original_network_id) &&
                                                        read_bits(report.protocol.handoff.hard_bits, ts_entry_offset + 36U, 12U, transport_descriptors_length)) {
                                                        result.fields.push_back(make_field("nit_transport_stream_id_0", std::to_string(transport_stream_id), 0.64));
                                                        result.fields.push_back(make_field("nit_original_network_id_0", std::to_string(original_network_id), 0.64));
                                                        result.fields.push_back(make_field("nit_transport_descriptors_length_0", std::to_string(transport_descriptors_length), 0.62));
                                                    }
                                                }
                                            }
                                        }
                                    } else if (table_id == 0x42U && psi_section_offset + 128U <= report.protocol.handoff.hard_bits.size()) {
                                        unsigned transport_stream_id = 0;
                                        unsigned version_number = 0;
                                        unsigned current_next_indicator = 0;
                                        unsigned section_number = 0;
                                        unsigned last_section_number = 0;
                                        unsigned original_network_id = 0;
                                        if (read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 24U, 16, transport_stream_id) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 42U, 5, version_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 47U, 1, current_next_indicator) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 48U, 8, section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 56U, 8, last_section_number) &&
                                            read_bits(report.protocol.handoff.hard_bits, psi_section_offset + 64U, 16, original_network_id)) {
                                            result.fields.push_back(make_field("sdt_transport_stream_id", std::to_string(transport_stream_id), 0.74));
                                            result.fields.push_back(make_field("sdt_version_number", std::to_string(version_number), 0.72));
                                            result.fields.push_back(make_field("sdt_current_next_indicator", yes_no(current_next_indicator != 0U), 0.70));
                                            result.fields.push_back(make_field("sdt_section_number", std::to_string(section_number), 0.70));
                                            result.fields.push_back(make_field("sdt_last_section_number", std::to_string(last_section_number), 0.70));
                                            result.fields.push_back(make_field("sdt_original_network_id", std::to_string(original_network_id), 0.70));
                                            result.fields.push_back(make_field(
                                                "sdt_route_key",
                                                "SDT_TS_" + std::to_string(transport_stream_id) + "_SEC_" +
                                                    std::to_string(section_number),
                                                0.68));
                                            dvb_deep_stage = "mpeg_sdt_section_parsed";
                                            dvb_deep_scope = "mpeg_ts_service_description";
                                            dvb_deep_contract = "mpeg_ts_service_router_ready";
                                            dvb_l4_ready = true;

                                            const std::size_t service_offset = psi_section_offset + 88U;
                                            unsigned service_id = 0;
                                            unsigned eit_schedule_flag = 0;
                                            unsigned eit_present_following_flag = 0;
                                            unsigned running_status = 0;
                                            unsigned free_ca_mode = 0;
                                            unsigned descriptors_loop_length = 0;
                                            if (read_bits(report.protocol.handoff.hard_bits, service_offset, 16U, service_id) &&
                                                read_bits(report.protocol.handoff.hard_bits, service_offset + 22U, 1U, eit_schedule_flag) &&
                                                read_bits(report.protocol.handoff.hard_bits, service_offset + 23U, 1U, eit_present_following_flag) &&
                                                read_bits(report.protocol.handoff.hard_bits, service_offset + 24U, 3U, running_status) &&
                                                read_bits(report.protocol.handoff.hard_bits, service_offset + 27U, 1U, free_ca_mode) &&
                                                read_bits(report.protocol.handoff.hard_bits, service_offset + 28U, 12U, descriptors_loop_length)) {
                                                result.fields.push_back(make_field("sdt_service_id_0", std::to_string(service_id), 0.72));
                                                result.fields.push_back(make_field("sdt_eit_schedule_flag_0", yes_no(eit_schedule_flag != 0U), 0.68));
                                                result.fields.push_back(make_field("sdt_eit_present_following_flag_0", yes_no(eit_present_following_flag != 0U), 0.68));
                                                result.fields.push_back(make_field("sdt_running_status_0", std::to_string(running_status), 0.66));
                                                result.fields.push_back(make_field("sdt_free_ca_mode_0", yes_no(free_ca_mode != 0U), 0.66));
                                                result.fields.push_back(make_field("sdt_descriptors_loop_length_0", std::to_string(descriptors_loop_length), 0.66));
                                                const std::size_t descriptor_offset = service_offset + 40U;
                                                if (descriptors_loop_length >= 2U &&
                                                    descriptor_offset + static_cast<std::size_t>(descriptors_loop_length) * 8U <= report.protocol.handoff.hard_bits.size()) {
                                                    unsigned descriptor_tag = 0;
                                                    unsigned descriptor_length = 0;
                                                    if (read_bits(report.protocol.handoff.hard_bits, descriptor_offset, 8U, descriptor_tag) &&
                                                        read_bits(report.protocol.handoff.hard_bits, descriptor_offset + 8U, 8U, descriptor_length)) {
                                                        result.fields.push_back(make_field("sdt_descriptor_tag_0", format_hex(descriptor_tag, 2), 0.64));
                                                        result.fields.push_back(make_field("sdt_descriptor_length_0", std::to_string(descriptor_length), 0.62));
                                                        if (descriptor_tag == 0x48U && descriptor_length >= 3U &&
                                                            descriptor_offset + 16U + static_cast<std::size_t>(descriptor_length) * 8U <= report.protocol.handoff.hard_bits.size()) {
                                                            unsigned service_type = 0;
                                                            unsigned provider_name_length = 0;
                                                            if (read_bits(report.protocol.handoff.hard_bits, descriptor_offset + 16U, 8U, service_type) &&
                                                                read_bits(report.protocol.handoff.hard_bits, descriptor_offset + 24U, 8U, provider_name_length)) {
                                                                result.fields.push_back(make_field("sdt_service_type_0", format_hex(service_type, 2), 0.62));
                                                                result.fields.push_back(make_field("sdt_service_type_name_0", mpeg_service_type_name(service_type), 0.60));
                                                                const std::size_t provider_name_offset = descriptor_offset + 32U;
                                                                const std::string provider_name = read_ascii_text(
                                                                    report.protocol.handoff.hard_bits,
                                                                    provider_name_offset,
                                                                    provider_name_length);
                                                                if (!provider_name.empty()) {
                                                                    result.fields.push_back(make_field("sdt_service_provider_name_0", provider_name, 0.62));
                                                                }
                                                                const std::size_t service_name_length_offset =
                                                                    provider_name_offset + static_cast<std::size_t>(provider_name_length) * 8U;
                                                                unsigned service_name_length = 0;
                                                                if (read_bits(report.protocol.handoff.hard_bits, service_name_length_offset, 8U, service_name_length)) {
                                                                    const std::string service_name = read_ascii_text(
                                                                        report.protocol.handoff.hard_bits,
                                                                        service_name_length_offset + 8U,
                                                                        service_name_length);
                                                                    if (!service_name.empty()) {
                                                                        result.fields.push_back(make_field("sdt_service_name_0", service_name, 0.64));
                                                                    }
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                if (ts_complete_packets_visible >= 2U) {
                    const std::size_t ts_second_packet_offset = ts_header_offset + upl;
                    if (ts_second_packet_offset + 32U <= report.protocol.handoff.hard_bits.size()) {
                        unsigned second_sync_visible = 0;
                        unsigned second_tei = 0;
                        unsigned second_pusi = 0;
                        unsigned second_priority = 0;
                        unsigned second_pid = 0;
                        unsigned second_scrambling = 0;
                        unsigned second_adaptation_control = 0;
                        unsigned second_continuity_counter = 0;
                        if (read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset, 8U, second_sync_visible) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 8U, 1U, second_tei) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 9U, 1U, second_pusi) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 10U, 1U, second_priority) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 11U, 13U, second_pid) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 24U, 2U, second_scrambling) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 26U, 2U, second_adaptation_control) &&
                            read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 28U, 4U, second_continuity_counter)) {
                            result.fields.push_back(make_field("ts_second_packet_sync_byte", format_hex(second_sync_visible, 2), 0.80));
                            result.fields.push_back(make_field(
                                "ts_second_packet_sync_valid",
                                second_sync_visible == sync ? "yes" : "no",
                                second_sync_visible == sync ? 0.80 : 0.40));
                            result.fields.push_back(make_field("ts_second_packet_pid", std::to_string(second_pid), 0.78));
                            result.fields.push_back(make_field(
                                "ts_second_packet_payload_unit_start",
                                second_pusi != 0U ? "yes" : "no",
                                0.74));
                            result.fields.push_back(make_field(
                                "ts_second_packet_transport_error",
                                second_tei != 0U ? "yes" : "no",
                                0.70));
                            result.fields.push_back(make_field(
                                "ts_second_packet_priority",
                                second_priority != 0U ? "yes" : "no",
                                0.70));
                            result.fields.push_back(make_field(
                                "ts_second_packet_scrambling_state",
                                second_scrambling == 0U ? "not_scrambled" : "scrambled_or_controlled",
                                second_scrambling == 0U ? 0.68 : 0.56));
                            result.fields.push_back(make_field(
                                "ts_second_packet_continuity_counter",
                                std::to_string(second_continuity_counter),
                                0.72));
                            result.fields.push_back(make_field(
                                "ts_second_packet_header_hex",
                                bits_to_hex_string(report.protocol.handoff.hard_bits, ts_second_packet_offset, 32U),
                                0.72));
                            std::size_t second_payload_offset = ts_second_packet_offset + 32U;
                            unsigned second_adaptation_length = 0U;
                            const bool second_payload_visible =
                                second_adaptation_control == 1U || second_adaptation_control == 3U;
                            if ((second_adaptation_control == 2U || second_adaptation_control == 3U) &&
                                ts_second_packet_offset + 40U <= report.protocol.handoff.hard_bits.size() &&
                                read_bits(report.protocol.handoff.hard_bits, ts_second_packet_offset + 32U, 8U, second_adaptation_length)) {
                                second_payload_offset =
                                    ts_second_packet_offset + 40U + static_cast<std::size_t>(second_adaptation_length) * 8U;
                            }
                            const std::size_t second_payload_expected_bytes =
                                second_adaptation_control == 1U
                                    ? 184U
                                    : (second_adaptation_control == 3U
                                           ? (second_adaptation_length <= 183U
                                                  ? 183U - static_cast<std::size_t>(second_adaptation_length)
                                                  : 0U)
                                           : 0U);
                            const std::size_t second_packet_slot_end =
                                std::min(report.protocol.handoff.hard_bits.size(), ts_second_packet_offset + upl);
                            const std::size_t second_payload_visible_bits =
                                second_payload_visible && second_payload_offset < second_packet_slot_end
                                    ? std::min(
                                          available_bits(report.protocol.handoff.hard_bits, second_payload_offset),
                                          second_packet_slot_end - second_payload_offset)
                                    : 0U;
                            const std::size_t second_payload_visible_bytes = second_payload_visible_bits / 8U;
                            result.fields.push_back(make_field(
                                "ts_second_packet_payload_expected_bytes",
                                std::to_string(second_payload_expected_bytes),
                                second_payload_visible ? 0.68 : 0.50));
                            result.fields.push_back(make_field(
                                "ts_second_packet_payload_visible_bytes",
                                std::to_string(second_payload_visible_bytes),
                                second_payload_visible_bytes > 0U ? 0.68 : 0.46));
                            result.fields.push_back(make_field(
                                "ts_second_packet_payload_entry_status",
                                second_payload_visible_bytes >= second_payload_expected_bytes &&
                                        second_payload_expected_bytes > 0U
                                    ? "complete_payload_visible"
                                    : (second_payload_visible_bytes > 0U ? "payload_fragment_visible" : "payload_empty"),
                                second_payload_visible_bytes >= second_payload_expected_bytes &&
                                        second_payload_expected_bytes > 0U
                                    ? 0.68
                                    : (second_payload_visible_bytes > 0U ? 0.58 : 0.42)));
                            result.fields.push_back(make_field(
                                "ts_second_packet_route_key",
                                "PID_" + std::to_string(second_pid) + "_CC_" + std::to_string(second_continuity_counter),
                                0.68));

                            const bool same_pid = second_pid == pid;
                            const bool cc_sequential =
                                ((continuity_counter + 1U) & 0x0FU) == second_continuity_counter;
                            result.fields.push_back(make_field(
                                "ts_continuity_span_state",
                                same_pid ? (cc_sequential ? "same_pid_sequential" : "same_pid_discontinuous")
                                         : "pid_transition_visible",
                                same_pid && cc_sequential ? 0.72 : 0.62));
                            result.fields.push_back(make_field(
                                "ts_aggregate_route_key",
                                same_pid
                                    ? ("PID_" + std::to_string(pid) + "_CC_" + std::to_string(continuity_counter) +
                                       "_SPAN_2")
                                    : ("PID_" + std::to_string(pid) + "_CC_" + std::to_string(continuity_counter) +
                                       "_TO_PID_" + std::to_string(second_pid) + "_CC_" +
                                       std::to_string(second_continuity_counter)),
                                0.68));
                        }
                    }
                } else {
                    result.fields.push_back(make_field("ts_continuity_span_state", "single_packet_visible", 0.60));
                }
            }
        }
    } else if (stream_format == "generic_packetized") {
        const std::size_t packet_slots_visible =
            upl > 0U ? periodic_sync_slots_visible(result.payload_bit_length, syncd_visible_offset, upl) : 0U;
        const std::size_t packet_sync_matches = upl > 0U
            ? periodic_sync_matches(
                  report.protocol.handoff.hard_bits,
                  result.payload_bit_offset,
                  result.payload_bit_length,
                  syncd_visible_offset,
                  upl,
                  sync,
                  std::max<std::size_t>(1U, std::min<std::size_t>(packet_slots_visible, 3U)))
            : 0U;
        result.fields.push_back(make_field("payload_next_stage", "GenericPacket_or_GSE_deframe", 0.80));
        result.fields.push_back(make_field("user_packet_length_bytes", std::to_string(upl_bytes), 0.80));
        result.fields.push_back(make_field("user_packet_sync_matches_visible", std::to_string(packet_sync_matches), 0.76));
        result.fields.push_back(make_field(
            "user_packet_sync_status",
            packet_slots_visible == 0U ? "sync_offset_out_of_view"
                                       : (packet_sync_matches > 0U ? "packet_sync_visible" : "packet_sync_pending"),
            packet_sync_matches > 0U ? 0.78 : 0.56));
        result.fields.push_back(make_field(
            "gse_candidate_state",
            result.payload_bit_length >= 32U ? "gse_or_generic_packet_candidate" : "gse_candidate_pending",
            result.payload_bit_length >= 32U ? 0.72 : 0.46));
        if (result.payload_bit_length >= 16U) {
            result.fields.push_back(make_field(
                "generic_packet_header_preview_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 16),
                0.72));
            result.fields.push_back(make_field(
                "generic_packet_word0_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 16),
                0.68));
            if (result.payload_bit_length >= 32U) {
                result.fields.push_back(make_field(
                    "generic_packet_word1_hex",
                    bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset + 16U, 16),
                    0.66));
            }
        }
        if (result.payload_bit_length >= 16U) {
            unsigned gse_header = 0;
            if (read_bits(report.protocol.handoff.hard_bits, result.payload_bit_offset, 16U, gse_header)) {
                const bool gse_start_flag = (gse_header & 0x8000U) != 0U;
                const bool gse_end_flag = (gse_header & 0x4000U) != 0U;
                const bool gse_complete_packet = gse_start_flag && gse_end_flag;
                const bool gse_start_fragment = gse_start_flag && !gse_end_flag;
                const bool gse_end_fragment = !gse_start_flag && gse_end_flag;
                const unsigned gse_label_type = (gse_header >> 12U) & 0x3U;
                const unsigned gse_length = gse_header & 0x0FFFU;
                result.fields.push_back(make_field("gse_base_header_hex", format_hex(gse_header, 4), 0.74));
                result.fields.push_back(make_field("gse_start_flag", yes_no(gse_start_flag), 0.72));
                result.fields.push_back(make_field("gse_end_flag", yes_no(gse_end_flag), 0.72));
                result.fields.push_back(make_field("gse_label_type", std::to_string(gse_label_type), 0.70));
                result.fields.push_back(make_field("gse_label_type_name", gse_label_type_name(gse_label_type), 0.68));
                result.fields.push_back(make_field("gse_length_field", std::to_string(gse_length), 0.72));
                result.fields.push_back(make_field(
                    "gse_packet_state",
                    gse_start_flag && gse_end_flag ? "complete_pdu_candidate"
                                                   : (gse_start_flag ? "start_fragment_candidate"
                                                                     : (gse_end_flag ? "end_fragment_candidate"
                                                                                     : "middle_fragment_candidate")),
                    0.70));
                result.fields.push_back(make_field(
                    "gse_header_layout",
                    gse_complete_packet ? "complete_pdu_header"
                                        : (gse_start_fragment ? "start_fragment_header"
                                                              : (gse_end_fragment ? "end_fragment_header"
                                                                                  : "middle_fragment_header")),
                    0.68));
                std::size_t gse_header_bytes = 2U;
                std::size_t gse_label_bytes = 0U;
                std::size_t gse_header_bytes_after_length = 0U;
                std::size_t gse_header_cursor = result.payload_bit_offset + 16U;
                if (!gse_complete_packet && gse_header_cursor + 8U <= report.protocol.handoff.hard_bits.size()) {
                    unsigned gse_fragment_id = 0U;
                    if (read_bits(report.protocol.handoff.hard_bits, gse_header_cursor, 8U, gse_fragment_id)) {
                        result.fields.push_back(make_field("gse_fragment_id", std::to_string(gse_fragment_id), 0.68));
                        result.fields.push_back(make_field("gse_fragment_id_hex", format_hex(gse_fragment_id, 2), 0.66));
                    }
                    gse_header_cursor += 8U;
                    gse_header_bytes += 1U;
                    gse_header_bytes_after_length += 1U;
                }
                if (gse_start_fragment && gse_header_cursor + 16U <= report.protocol.handoff.hard_bits.size()) {
                    unsigned gse_total_length = 0U;
                    if (read_bits(report.protocol.handoff.hard_bits, gse_header_cursor, 16U, gse_total_length)) {
                        result.fields.push_back(make_field("gse_total_pdu_length_bytes", std::to_string(gse_total_length), 0.68));
                    }
                    gse_header_cursor += 16U;
                    gse_header_bytes += 2U;
                    gse_header_bytes_after_length += 2U;
                }
                result.fields.push_back(make_field(
                    "gse_protocol_field_status",
                    gse_start_flag ? "inline_protocol_type" : "carried_by_start_fragment",
                    0.66));
                if (gse_start_flag && gse_header_cursor + 16U <= report.protocol.handoff.hard_bits.size()) {
                    unsigned gse_protocol_type = 0;
                    if (read_bits(report.protocol.handoff.hard_bits, gse_header_cursor, 16U, gse_protocol_type)) {
                        result.fields.push_back(make_field("gse_protocol_type_hex", format_hex(gse_protocol_type, 4), 0.68));
                        result.fields.push_back(make_field("gse_protocol_type_name", gse_protocol_type_name(gse_protocol_type), 0.66));
                    }
                    gse_header_cursor += 16U;
                    gse_header_bytes += 2U;
                    gse_header_bytes_after_length += 2U;
                }
                if (gse_start_flag) {
                    if (gse_label_type == 0U) {
                        gse_label_bytes = 6U;
                    } else if (gse_label_type == 1U) {
                        gse_label_bytes = 3U;
                    }
                }
                result.fields.push_back(make_field("gse_header_bytes", std::to_string(gse_header_bytes), 0.66));
                result.fields.push_back(make_field("gse_label_bytes", std::to_string(gse_label_bytes), 0.66));
                const std::size_t gse_label_offset = gse_header_cursor;
                if (gse_label_bytes > 0U &&
                    gse_label_offset + gse_label_bytes * 8U <= report.protocol.handoff.hard_bits.size()) {
                    result.fields.push_back(make_field(
                        "gse_label_preview_hex",
                        bits_to_hex_string(report.protocol.handoff.hard_bits, gse_label_offset, gse_label_bytes * 8U),
                        0.64));
                }
                const std::size_t gse_payload_offset = gse_label_offset + gse_label_bytes * 8U;
                const std::size_t gse_payload_visible_bits = available_bits(report.protocol.handoff.hard_bits, gse_payload_offset);
                const std::size_t gse_payload_visible_bytes_total = gse_payload_visible_bits / 8U;
                const std::size_t gse_total_header_bytes = gse_header_bytes + gse_label_bytes;
                const std::size_t gse_trailer_crc32_expected_bytes = gse_end_fragment ? 4U : 0U;
                const std::size_t gse_payload_expected_bytes =
                    static_cast<std::size_t>(gse_length) >
                            (gse_header_bytes_after_length + gse_label_bytes + gse_trailer_crc32_expected_bytes)
                        ? static_cast<std::size_t>(gse_length) -
                              (gse_header_bytes_after_length + gse_label_bytes + gse_trailer_crc32_expected_bytes)
                        : 0U;
                const std::size_t gse_payload_visible_bytes =
                    std::min(gse_payload_visible_bytes_total, gse_payload_expected_bytes);
                const std::size_t gse_payload_remaining_bytes =
                    gse_payload_expected_bytes > gse_payload_visible_bytes
                        ? gse_payload_expected_bytes - gse_payload_visible_bytes
                        : 0U;
                const std::size_t gse_trailer_crc32_visible_bytes =
                    gse_payload_visible_bytes_total > gse_payload_visible_bytes
                        ? std::min(
                              gse_trailer_crc32_expected_bytes,
                              gse_payload_visible_bytes_total - gse_payload_visible_bytes)
                        : 0U;
                result.fields.push_back(make_field("gse_total_header_bytes", std::to_string(gse_total_header_bytes), 0.66));
                result.fields.push_back(make_field("gse_payload_expected_bytes", std::to_string(gse_payload_expected_bytes), 0.66));
                result.fields.push_back(make_field("gse_payload_offset_bits", std::to_string(gse_payload_offset), 0.64));
                result.fields.push_back(make_field(
                    "gse_fragment_payload_expected_bytes",
                    std::to_string(gse_payload_expected_bytes),
                    0.66));
                result.fields.push_back(make_field("gse_payload_visible_bytes", std::to_string(gse_payload_visible_bytes), 0.64));
                result.fields.push_back(make_field(
                    "gse_fragment_payload_visible_bytes",
                    std::to_string(gse_payload_visible_bytes),
                    0.64));
                result.fields.push_back(make_field("gse_payload_remaining_bytes", std::to_string(gse_payload_remaining_bytes), 0.62));
                result.fields.push_back(make_field(
                    "gse_fragment_payload_remaining_bytes",
                    std::to_string(gse_payload_remaining_bytes),
                    0.62));
                result.fields.push_back(make_field(
                    "gse_trailer_crc32_expected_bytes",
                    std::to_string(gse_trailer_crc32_expected_bytes),
                    0.60));
                result.fields.push_back(make_field(
                    "gse_trailer_crc32_visible_bytes",
                    std::to_string(gse_trailer_crc32_visible_bytes),
                    0.58));
                if (gse_payload_visible_bytes > 0U) {
                    result.fields.push_back(make_field(
                        "gse_payload_preview_hex",
                        bits_to_hex_string(
                            report.protocol.handoff.hard_bits,
                            gse_payload_offset,
                            std::min<std::size_t>(32U, gse_payload_visible_bytes * 8U)),
                        0.62));
                }
                if (gse_trailer_crc32_visible_bytes >= 4U) {
                    const std::size_t gse_crc_offset = gse_payload_offset + gse_payload_expected_bytes * 8U;
                    result.fields.push_back(make_field(
                        "gse_trailer_crc32_hex",
                        bits_to_hex_string(report.protocol.handoff.hard_bits, gse_crc_offset, 32U),
                        0.60));
                }
                const double gse_fragment_coverage =
                    gse_payload_expected_bytes > 0U
                        ? std::min(
                              1.0,
                              static_cast<double>(gse_payload_visible_bytes) /
                                  static_cast<double>(gse_payload_expected_bytes))
                        : 0.0;
                result.fields.push_back(make_field("gse_fragment_coverage_ratio", format_decimal(gse_fragment_coverage, 4), 0.62));
                result.fields.push_back(make_field(
                    "gse_payload_entry_status",
                    gse_complete_packet ? "complete_payload_entry"
                                        : (gse_start_fragment ? "start_fragment_entry"
                                                              : (gse_end_fragment ? "end_fragment_entry"
                                                                                  : "middle_fragment_entry")),
                    0.66));
                result.fields.push_back(make_field(
                    "gse_payload_completion_status",
                    gse_fragment_coverage >= 1.0 ? "payload_complete_visible"
                                                : (gse_payload_visible_bytes > 0U ? "payload_partial_visible"
                                                                                  : "payload_not_visible"),
                    gse_fragment_coverage >= 1.0 ? 0.64 : (gse_payload_visible_bytes > 0U ? 0.58 : 0.42)));
                result.fields.push_back(make_field(
                    "gse_reassembly_state",
                    gse_complete_packet
                        ? (gse_fragment_coverage >= 1.0 ? "payload_visible_complete" : "complete_pdu_partial_visible")
                        : (gse_start_fragment ? (gse_fragment_coverage >= 1.0 ? "await_tail_fragments"
                                                                              : "start_fragment_partial_visible")
                                              : (gse_end_fragment
                                                     ? (gse_fragment_coverage >= 1.0 &&
                                                                gse_trailer_crc32_visible_bytes >=
                                                                    gse_trailer_crc32_expected_bytes
                                                            ? "tail_fragment_crc_visible"
                                                            : "tail_fragment_partial_visible")
                                                     : (gse_fragment_coverage >= 1.0
                                                            ? "middle_fragment_buffer_ready"
                                                            : "fragment_chain_incomplete"))),
                    0.64));
                result.fields.push_back(make_field(
                    "gse_reassembly_entry_status",
                    gse_complete_packet
                        ? (gse_fragment_coverage >= 1.0 ? "complete_pdu_ready" : "complete_pdu_partial_visible")
                        : (gse_start_fragment ? (gse_fragment_coverage >= 1.0 ? "start_fragment_buffer_ready"
                                                                              : "start_fragment_partial_visible")
                                              : (gse_end_fragment
                                                     ? (gse_fragment_coverage >= 1.0 &&
                                                                gse_trailer_crc32_visible_bytes >=
                                                                    gse_trailer_crc32_expected_bytes
                                                            ? "end_fragment_crc_ready"
                                                            : "end_fragment_partial_visible")
                                                     : (gse_fragment_coverage >= 1.0
                                                            ? "middle_fragment_buffer_ready"
                                                            : "middle_fragment_partial_visible"))),
                    0.62));
                const std::string gse_route_protocol = latest_field_value(result.fields, "gse_protocol_type_name").empty()
                                                           ? latest_field_value(result.fields, "gse_protocol_type_hex")
                                                           : latest_field_value(result.fields, "gse_protocol_type_name");
                const std::string gse_label_key = latest_field_value(result.fields, "gse_label_preview_hex");
                const std::string gse_fragment_id_hex = latest_field_value(result.fields, "gse_fragment_id_hex");
                result.fields.push_back(make_field(
                    "gse_route_key",
                    "GSE_" + (gse_route_protocol.empty() ? std::string("Unknown") : gse_route_protocol) + "_" +
                        latest_field_value(result.fields, "gse_packet_state") +
                        (gse_label_key.empty() ? std::string() : "_" + gse_label_key) +
                        (gse_fragment_id_hex.empty() ? std::string() : "_FID_" + gse_fragment_id_hex),
                    0.64));
                std::string gse_reassembly_route_key =
                    latest_field_value(result.fields, "gse_route_key") + "_PDU";
                if (!gse_fragment_id_hex.empty()) {
                    gse_reassembly_route_key =
                        "GSE_FID_" + gse_fragment_id_hex + "_" +
                        (gse_route_protocol.empty() ? std::string("InheritedProtocol") : gse_route_protocol);
                    const std::string total_length = latest_field_value(result.fields, "gse_total_pdu_length_bytes");
                    if (!total_length.empty()) {
                        gse_reassembly_route_key += "_TL_" + total_length;
                    }
                }
                result.fields.push_back(make_field("gse_reassembly_route_key", gse_reassembly_route_key, 0.62));
                result.fields.push_back(make_field(
                    "gse_payload_route_key",
                    latest_field_value(result.fields, "gse_route_key") + "_PAYLOAD",
                    0.62));
                dvb_deep_stage = "gse_header_fragment_parsed";
                dvb_deep_scope = "bbframe_gse_payload";
                dvb_deep_contract = "gse_packet_router_ready";
                dvb_l4_ready = crc_ok && result.payload_bit_length >= 16U;
            } else {
                dvb_deep_stage = "generic_packet_fragment_parsed";
                dvb_deep_scope = "bbframe_generic_packet_payload";
                dvb_deep_contract = "generic_packet_router_ready";
                dvb_l4_ready = crc_ok && result.payload_bit_length >= 16U;
            }
        } else {
            dvb_deep_stage = "generic_packet_fragment_parsed";
            dvb_deep_scope = "bbframe_generic_packet_payload";
            dvb_deep_contract = "generic_packet_router_ready";
            dvb_l4_ready = crc_ok && result.payload_bit_length >= 16U;
        }
    } else if (stream_format == "generic_continuous") {
        result.fields.push_back(make_field("payload_next_stage", "GenericContinuous_stream_handoff", 0.80));
        result.fields.push_back(make_field("continuous_stream_fragment_bits", std::to_string(result.payload_bit_length), 0.78));
        result.fields.push_back(make_field(
            "continuous_stream_entry_status",
            result.payload_bit_length >= 256U ? "continuous_fragment_ready" : "continuous_fragment_partial",
            result.payload_bit_length >= 256U ? 0.78 : 0.58));
        if (result.payload_bit_length >= 32U) {
            result.fields.push_back(make_field(
                "continuous_stream_window_hex",
                bits_to_hex_string(report.protocol.handoff.hard_bits, result.payload_bit_offset, 32),
                0.68));
        }
        dvb_deep_stage = "continuous_stream_fragment_parsed";
        dvb_deep_scope = "bbframe_continuous_stream";
        dvb_deep_contract = "continuous_stream_router_ready";
        dvb_l4_ready = crc_ok && result.payload_bit_length >= 32U;
    } else {
        result.fields.push_back(make_field("payload_next_stage", "Reserved_stream_format", 0.40));
        dvb_deep_stage = "bbheader_only";
        dvb_deep_scope = "bbframe_reserved_stream";
        dvb_deep_contract = "reserved_stream_pending";
        dvb_l4_ready = false;
    }

    append_deep_decode_fields(
        result,
        dvb_deep_stage,
        dvb_deep_scope,
        dvb_deep_contract,
        dvb_l4_ready,
        dvb_l4_ready ? 0.80 : 0.56);

    result.success = crc_ok;
    result.note =
        crc_ok
            ? "Parsed DVB-S2/S2X BBHEADER fields and exposed BBFRAME payload handoff state after CRC-validated header alignment."
            : "DVB BBHEADER matched, but the parser CRC recheck failed.";
    return result;
}

}  // namespace

FrameParseResult FrameParser::parse(const TargetReport& report) const {
    FrameParseResult result;
    if (!report.frame_sync.ready_for_decode ||
        report.frame_sync.recommended_match_index < 0 ||
        static_cast<std::size_t>(report.frame_sync.recommended_match_index) >= report.frame_sync.matches.size()) {
        result.note = "No frame-sync match is available for frame parsing.";
        return result;
    }

    const FrameSyncMatch& match =
        report.frame_sync.matches[static_cast<std::size_t>(report.frame_sync.recommended_match_index)];

    switch (match.decode_path) {
    case DecodePathType::AISGMSK:
        return parse_ais(report, match);
    case DecodePathType::COSPASSARSATBurst:
        return parse_cospas(report, match);
    case DecodePathType::DVBS2BasebandFrame:
        return parse_dvb_bbheader(report, match);
    case DecodePathType::CCSDSTransferFrame:
        return parse_ccsds(report, match);
    case DecodePathType::TTandCBurst:
        return parse_ttc(report, match);
    case DecodePathType::PluginPayloadHandoff:
        return parse_plugin_handoff(report, match);
    case DecodePathType::OFDMBroadbandGrid:
        return parse_ofdm(report, match);
    case DecodePathType::NavigationSpreadAcquisition:
        return parse_navigation_acquisition(report, match);
    case DecodePathType::AnalogNarrowbandMonitor:
        return parse_analog_monitor(report, match);
    default:
        result.path = match.decode_path;
        result.frame_sync_strategy = match.frame_sync_strategy;
        result.note = "No frame parser is implemented yet for the matched decode path.";
        return result;
    }
}

}  // namespace vsat
