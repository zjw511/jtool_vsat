#include "vsat/core/demodulator.h"
#include "vsat/core/final_decoder.h"
#include "vsat/core/frame_parser.h"
#include "vsat/core/frame_synchronizer.h"
#include "vsat/core/gnss_navigation_solver.h"
#include "vsat/core/iq_file_io.h"
#include "vsat/core/pipeline.h"
#include "vsat/core/plugin_runtime.h"
#include "vsat/core/protocol_parser.h"
#include "vsat/core/result_sorter.h"
#include "vsat/core/scan_tracker.h"
#include "vsat/core/signal_catalog.h"
#include "vsat/core/synthetic_signal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>

namespace {

std::vector<std::complex<float>> direct_test_symbols(vsat::ModulationType type) {
    using Complex = std::complex<float>;
    switch (type) {
    case vsat::ModulationType::BPSK:
        return {Complex(-1.0f, 0.0f), Complex(1.0f, 0.0f)};
    case vsat::ModulationType::QPSK:
        return {
            Complex(-1.0f, -1.0f) / std::sqrt(2.0f),
            Complex(-1.0f, 1.0f) / std::sqrt(2.0f),
            Complex(1.0f, -1.0f) / std::sqrt(2.0f),
            Complex(1.0f, 1.0f) / std::sqrt(2.0f),
        };
    case vsat::ModulationType::PSK8: {
        std::vector<Complex> symbols;
        for (int index = 0; index < 8; ++index) {
            const float angle = static_cast<float>(2.0 * 3.14159265358979323846 * index / 8.0);
            symbols.emplace_back(std::cos(angle), std::sin(angle));
        }
        return symbols;
    }
    case vsat::ModulationType::QAM16: {
        std::vector<Complex> symbols = {
            {-3.0f, -3.0f}, {-3.0f, -1.0f}, {-3.0f, 1.0f}, {-3.0f, 3.0f},
            {-1.0f, -3.0f}, {-1.0f, -1.0f}, {-1.0f, 1.0f}, {-1.0f, 3.0f},
            {1.0f, -3.0f},  {1.0f, -1.0f},  {1.0f, 1.0f},  {1.0f, 3.0f},
            {3.0f, -3.0f},  {3.0f, -1.0f},  {3.0f, 1.0f},  {3.0f, 3.0f},
        };
        const float scale = std::sqrt(10.0f);
        for (auto& symbol : symbols) {
            symbol /= scale;
        }
        return symbols;
    }
    default:
        return {};
    }
}

std::vector<int> expected_direct_bits(vsat::ModulationType type) {
    switch (type) {
    case vsat::ModulationType::BPSK:
        return {0, 1};
    case vsat::ModulationType::QPSK:
        return {0,0, 0,1, 1,0, 1,1};
    case vsat::ModulationType::PSK8:
        return {
            0,0,0, 0,0,1, 0,1,1, 0,1,0,
            1,1,0, 1,1,1, 1,0,1, 1,0,0
        };
    case vsat::ModulationType::QAM16:
        return {
            0,0,0,0, 0,0,0,1, 0,0,1,1, 0,0,1,0,
            0,1,0,0, 0,1,0,1, 0,1,1,1, 0,1,1,0,
            1,1,0,0, 1,1,0,1, 1,1,1,1, 1,1,1,0,
            1,0,0,0, 1,0,0,1, 1,0,1,1, 1,0,1,0
        };
    default:
        return {};
    }
}

vsat::TargetReport make_scan_report(
    double center_frequency_hz,
    double bandwidth_hz,
    double snr_db,
    vsat::ModulationType modulation) {
    vsat::TargetReport report;
    report.detection.freq_start_hz = center_frequency_hz - bandwidth_hz * 0.5;
    report.detection.freq_end_hz = center_frequency_hz + bandwidth_hz * 0.5;
    report.detection.center_frequency_hz = center_frequency_hz;
    report.detection.bandwidth_hz = bandwidth_hz;
    report.detection.peak_power_db = snr_db;
    report.detection.confidence = 0.9;
    report.parameters.center_frequency_hz = center_frequency_hz;
    report.parameters.bandwidth_hz = bandwidth_hz;
    report.parameters.symbol_rate_bps = bandwidth_hz * 0.85;
    report.parameters.snr_db = snr_db;
    report.parameters.confidence = 0.9;
    report.classification.type = modulation;
    report.classification.confidence = 0.92;
    return report;
}

double frequency_offset_tolerance_hz(vsat::ModulationType type) {
    switch (type) {
    case vsat::ModulationType::BPSK:
    case vsat::ModulationType::QPSK:
    case vsat::ModulationType::PSK8:
        return 0.20e6;
    case vsat::ModulationType::APSK16:
    case vsat::ModulationType::APSK32:
    case vsat::ModulationType::QAM16:
    case vsat::ModulationType::QAM64:
        return 0.40e6;
    default:
        return 0.25e6;
    }
}

int expected_bits_per_symbol(vsat::ModulationType type) {
    switch (type) {
    case vsat::ModulationType::BPSK:
        return 1;
    case vsat::ModulationType::QPSK:
        return 2;
    case vsat::ModulationType::PSK8:
        return 3;
    case vsat::ModulationType::APSK16:
    case vsat::ModulationType::QAM16:
        return 4;
    case vsat::ModulationType::APSK32:
        return 5;
    case vsat::ModulationType::QAM64:
        return 6;
    default:
        return 0;
    }
}

vsat::ProtocolFamily expected_protocol_family(vsat::ModulationType type) {
    switch (type) {
    case vsat::ModulationType::QPSK:
    case vsat::ModulationType::PSK8:
    case vsat::ModulationType::APSK16:
        return vsat::ProtocolFamily::DVBS2;
    case vsat::ModulationType::APSK32:
        return vsat::ProtocolFamily::DVBS2X;
    case vsat::ModulationType::QAM16:
    case vsat::ModulationType::QAM64:
        return vsat::ProtocolFamily::BroadbandVSAT;
    case vsat::ModulationType::BPSK:
    default:
        return vsat::ProtocolFamily::GenericSatcom;
    }
}

bool has_waveform_candidate(
    const vsat::ProtocolParseResult& protocol,
    vsat::WaveformCandidateType type) {
    for (const auto& candidate : protocol.waveform_candidates) {
        if (candidate.type == type) {
            return true;
        }
    }
    return false;
}

bool has_decode_plan(
    const vsat::ProtocolParseResult& protocol,
    vsat::DecodePathType path) {
    for (const auto& plan : protocol.decode_plans) {
        if (plan.path == path) {
            return true;
        }
    }
    return false;
}

bool has_protocol_field(const vsat::ProtocolParseResult& protocol, const std::string& name) {
    for (const auto& field : protocol.summary_fields) {
        if (field.name == name) {
            return true;
        }
    }
    for (const auto& field : protocol.parsed_fields) {
        if (field.name == name) {
            return true;
        }
    }
    return false;
}

bool has_protocol_field_name_token(const vsat::ProtocolParseResult& protocol, const std::string& token) {
    for (const auto& field : protocol.summary_fields) {
        if (field.name.find(token) != std::string::npos) {
            return true;
        }
    }
    for (const auto& field : protocol.parsed_fields) {
        if (field.name.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool has_protocol_field_value_token(const vsat::ProtocolParseResult& protocol, const std::string& token) {
    for (const auto& field : protocol.summary_fields) {
        if (field.value.find(token) != std::string::npos) {
            return true;
        }
    }
    for (const auto& field : protocol.parsed_fields) {
        if (field.value.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool has_signal_match_token(const vsat::ProtocolParseResult& protocol, const std::string& token) {
    for (const auto& match : protocol.signal_matches) {
        if (match.system_name.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool has_frame_field(const vsat::FrameParseResult& frame_parse, const std::string& name) {
    for (const auto& field : frame_parse.fields) {
        if (field.name == name) {
            return true;
        }
    }
    return false;
}

bool has_frame_field_name_token(const vsat::FrameParseResult& frame_parse, const std::string& token) {
    for (const auto& field : frame_parse.fields) {
        if (field.name.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool has_frame_field_value_token(const vsat::FrameParseResult& frame_parse, const std::string& token) {
    for (const auto& field : frame_parse.fields) {
        if (field.value.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool parse_stage_contains_any(const vsat::SortedSignalResult& sorted, std::initializer_list<std::string> tokens) {
    for (const auto& token : tokens) {
        if (!token.empty() && sorted.parse_stage.find(token) != std::string::npos) {
            return true;
        }
    }
    return false;
}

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

void append_bits(std::vector<int>& target, const std::vector<int>& extra) {
    target.insert(target.end(), extra.begin(), extra.end());
}

void append_byte_bits(std::vector<int>& target, unsigned value) {
    append_bits(target, bits_from_u32(value & 0xFFU, 8));
}

unsigned mpeg_crc32_mpeg2_test(const std::vector<unsigned>& bytes) {
    unsigned crc = 0xFFFFFFFFU;
    for (unsigned byte : bytes) {
        crc ^= (byte & 0xFFU) << 24U;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80000000U) != 0U ? ((crc << 1U) ^ 0x04C11DB7U) : (crc << 1U);
        }
    }
    return crc;
}

void append_byte_sequence(std::vector<int>& target, const std::vector<unsigned>& bytes) {
    for (unsigned value : bytes) {
        append_byte_bits(target, value);
    }
}

void append_mpeg_section_with_crc(std::vector<int>& target, const std::vector<unsigned>& section_without_crc) {
    append_byte_sequence(target, section_without_crc);
    const unsigned crc = mpeg_crc32_mpeg2_test(section_without_crc);
    append_byte_bits(target, (crc >> 24U) & 0xFFU);
    append_byte_bits(target, (crc >> 16U) & 0xFFU);
    append_byte_bits(target, (crc >> 8U) & 0xFFU);
    append_byte_bits(target, crc & 0xFFU);
}

void append_mpeg_pcr_bits(
    std::vector<int>& target,
    unsigned long long pcr_base,
    unsigned pcr_extension) {
    append_bits(target, bits_from_u32(static_cast<unsigned>((pcr_base >> 1U) & 0xFFFFFFFFU), 32));
    append_bits(
        target,
        bits_from_u32(
            static_cast<unsigned>(((pcr_base & 0x1ULL) << 7U) | (0x3FU << 1U) | ((pcr_extension >> 8U) & 0x1U)),
            8));
    append_bits(target, bits_from_u32(pcr_extension & 0xFFU, 8));
}

std::vector<int> bits_from_signed(int value, int width) {
    std::vector<int> bits;
    bits.reserve(static_cast<std::size_t>(width));
    const uint64_t mask =
        width >= 64 ? ~0ULL : ((width == 0) ? 0ULL : ((1ULL << width) - 1ULL));
    const uint64_t raw = static_cast<uint64_t>(value) & mask;
    for (int index = width - 1; index >= 0; --index) {
        bits.push_back((raw >> index) & 1ULL ? 1 : 0);
    }
    return bits;
}

std::string frame_field_value(
    const vsat::FrameParseResult& frame_parse,
    const std::string& name) {
    for (const auto& field : frame_parse.fields) {
        if (field.name == name) {
            return field.value;
        }
    }
    return "";
}

bool has_final_field(const vsat::FinalDecodeResult& final_decode, const std::string& name) {
    for (const auto& field : final_decode.fields) {
        if (field.name == name) {
            return true;
        }
    }
    return false;
}

std::string final_field_value(const vsat::FinalDecodeResult& final_decode, const std::string& name) {
    for (const auto& field : final_decode.fields) {
        if (field.name == name) {
            return field.value;
        }
    }
    return "";
}

void append_frame_field(vsat::TargetReport& report, const std::string& name, const std::string& value, double confidence) {
    report.frame_parse.fields.push_back({name, value, confidence});
}

std::string format_test_decimal(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

struct TestGpsOrbit {
    std::string prn;
    double toe_s = 0.0;
    double toc_s = 0.0;
    double sqrt_a_sqrtm = 5153.63949069;
    double mean_anomaly_rad = 0.0;
    double omega0_rad = 0.0;
    double i0_rad = 0.9599310886;
    double omega_rad = 0.0;
    double omega_dot_rad_s = 0.0;
};

std::array<double, 3> test_gps_position(const TestGpsOrbit& orbit, double transmit_time_s) {
    constexpr double kMu = 3.986005e14;
    constexpr double kEarthRate = 7.2921151467e-5;
    const double semi_major_axis_m = orbit.sqrt_a_sqrtm * orbit.sqrt_a_sqrtm;
    const double tk_s = transmit_time_s - orbit.toe_s;
    const double n0_rad_s = std::sqrt(kMu / (semi_major_axis_m * semi_major_axis_m * semi_major_axis_m));
    const double u = orbit.mean_anomaly_rad + n0_rad_s * tk_s + orbit.omega_rad;
    const double radius_m = semi_major_axis_m;
    const double x_orbital_m = radius_m * std::cos(u);
    const double y_orbital_m = radius_m * std::sin(u);
    const double omega = orbit.omega0_rad + (orbit.omega_dot_rad_s - kEarthRate) * tk_s - kEarthRate * orbit.toe_s;
    const double cos_omega = std::cos(omega);
    const double sin_omega = std::sin(omega);
    const double cos_i = std::cos(orbit.i0_rad);
    const double sin_i = std::sin(orbit.i0_rad);
    return {
        x_orbital_m * cos_omega - y_orbital_m * cos_i * sin_omega,
        x_orbital_m * sin_omega + y_orbital_m * cos_i * cos_omega,
        y_orbital_m * sin_i,
    };
}

std::array<double, 3> test_gps_velocity(const TestGpsOrbit& orbit, double transmit_time_s) {
    const auto plus = test_gps_position(orbit, transmit_time_s + 0.5);
    const auto minus = test_gps_position(orbit, transmit_time_s - 0.5);
    return {
        plus[0] - minus[0],
        plus[1] - minus[1],
        plus[2] - minus[2],
    };
}

void append_generic_kepler_ephemeris(vsat::TargetReport& report, const TestGpsOrbit& orbit) {
    append_frame_field(report, "gnss_orbit_model", "kepler_broadcast", 0.86);
    append_frame_field(report, "gnss_toc_s", format_test_decimal(orbit.toc_s, 3), 0.84);
    append_frame_field(report, "gnss_toe_s", format_test_decimal(orbit.toe_s, 3), 0.84);
    append_frame_field(report, "gnss_group_delay_s", "0.000000000000", 0.80);
    append_frame_field(report, "gnss_clock_bias_s", "0.000000000000", 0.80);
    append_frame_field(report, "gnss_clock_drift_sps", "0.000000000000000", 0.78);
    append_frame_field(report, "gnss_clock_drift_rate_sps2", "0.000000000000000", 0.76);
    append_frame_field(report, "gnss_crs_m", "0.000", 0.76);
    append_frame_field(report, "gnss_delta_n_rad_s", "0.000000000000000", 0.76);
    append_frame_field(report, "gnss_mean_anomaly_rad", format_test_decimal(orbit.mean_anomaly_rad, 12), 0.82);
    append_frame_field(report, "gnss_cuc_rad", "0.000000000000000", 0.74);
    append_frame_field(report, "gnss_eccentricity", "0.000000000000", 0.78);
    append_frame_field(report, "gnss_cus_rad", "0.000000000000000", 0.74);
    append_frame_field(report, "gnss_semi_major_axis_m", format_test_decimal(orbit.sqrt_a_sqrtm * orbit.sqrt_a_sqrtm, 3), 0.80);
    append_frame_field(report, "gnss_cic_rad", "0.000000000000000", 0.74);
    append_frame_field(report, "gnss_right_ascension_rad", format_test_decimal(orbit.omega0_rad, 12), 0.82);
    append_frame_field(report, "gnss_cis_rad", "0.000000000000000", 0.74);
    append_frame_field(report, "gnss_inclination_rad", format_test_decimal(orbit.i0_rad, 12), 0.80);
    append_frame_field(report, "gnss_crc_m", "0.000", 0.74);
    append_frame_field(report, "gnss_argument_of_perigee_rad", format_test_decimal(orbit.omega_rad, 12), 0.80);
    append_frame_field(report, "gnss_right_ascension_rate_rad_s", format_test_decimal(orbit.omega_dot_rad_s, 15), 0.76);
    append_frame_field(report, "gnss_inclination_rate_rad_s", "0.000000000000000", 0.74);
    append_frame_field(report, "gnss_navigation_message_complete", "yes", 0.86);
}

std::vector<int> build_ais_message_bits(
    unsigned message_type,
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned navigation_status,
    unsigned rate_of_turn,
    unsigned speed_over_ground,
    unsigned position_accuracy,
    int longitude_raw,
    int latitude_raw,
    unsigned course_over_ground,
    unsigned true_heading,
    unsigned timestamp,
    unsigned maneuver_indicator,
    unsigned reserved_bits,
    unsigned raim,
    unsigned radio_status) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(message_type, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(navigation_status, 4));
    append_bits(message, bits_from_u32(rate_of_turn, 8));
    append_bits(message, bits_from_u32(speed_over_ground, 10));
    append_bits(message, bits_from_u32(position_accuracy, 1));
    append_bits(message, bits_from_signed(longitude_raw, 28));
    append_bits(message, bits_from_signed(latitude_raw, 27));
    append_bits(message, bits_from_u32(course_over_ground, 12));
    append_bits(message, bits_from_u32(true_heading, 9));
    append_bits(message, bits_from_u32(timestamp, 6));
    append_bits(message, bits_from_u32(maneuver_indicator, 2));
    append_bits(message, bits_from_u32(reserved_bits, 3));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(radio_status, 19));
    if (message.size() < 168) {
        message.resize(168, 0);
    }
    return message;
}

unsigned ais_sixbit_value(char ch) {
    if (ch >= 'a' && ch <= 'z') {
        ch = static_cast<char>(ch - 'a' + 'A');
    }
    if (ch == ' ') {
        return 32U;
    }
    if (ch >= 'A' && ch <= 'Z') {
        return 1U + static_cast<unsigned>(ch - 'A');
    }
    if (ch >= '0' && ch <= '9') {
        return 48U + static_cast<unsigned>(ch - '0');
    }
    switch (ch) {
    case '-':
        return 45U;
    case '/':
        return 47U;
    default:
        return 32U;
    }
}

void append_ais_sixbit_text(
    std::vector<int>& target,
    const std::string& text,
    std::size_t width_chars) {
    for (std::size_t index = 0; index < width_chars; ++index) {
        const char ch = index < text.size() ? text[index] : ' ';
        append_bits(target, bits_from_u32(ais_sixbit_value(ch), 6));
    }
}

std::vector<int> build_ais_message5_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned ais_version,
    unsigned imo_number,
    const std::string& call_sign,
    const std::string& vessel_name,
    unsigned ship_type,
    unsigned to_bow,
    unsigned to_stern,
    unsigned to_port,
    unsigned to_starboard,
    unsigned epfd_type,
    unsigned eta_month,
    unsigned eta_day,
    unsigned eta_hour,
    unsigned eta_minute,
    unsigned draught_tenths,
    const std::string& destination,
    unsigned dte_flag) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(5, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(ais_version, 2));
    append_bits(message, bits_from_u32(imo_number, 30));
    append_ais_sixbit_text(message, call_sign, 7);
    append_ais_sixbit_text(message, vessel_name, 20);
    append_bits(message, bits_from_u32(ship_type, 8));
    append_bits(message, bits_from_u32(to_bow, 9));
    append_bits(message, bits_from_u32(to_stern, 9));
    append_bits(message, bits_from_u32(to_port, 6));
    append_bits(message, bits_from_u32(to_starboard, 6));
    append_bits(message, bits_from_u32(epfd_type, 4));
    append_bits(message, bits_from_u32(eta_month, 4));
    append_bits(message, bits_from_u32(eta_day, 5));
    append_bits(message, bits_from_u32(eta_hour, 5));
    append_bits(message, bits_from_u32(eta_minute, 6));
    append_bits(message, bits_from_u32(draught_tenths, 8));
    append_ais_sixbit_text(message, destination, 20);
    append_bits(message, bits_from_u32(dte_flag, 1));
    append_bits(message, bits_from_u32(0, 1));
    if (message.size() < 424) {
        message.resize(424, 0);
    }
    return message;
}

std::vector<int> build_ais_message4_11_bits(
    unsigned message_type,
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned utc_year,
    unsigned utc_month,
    unsigned utc_day,
    unsigned utc_hour,
    unsigned utc_minute,
    unsigned utc_second,
    unsigned position_accuracy,
    int longitude_raw,
    int latitude_raw,
    unsigned epfd_type,
    unsigned raim,
    unsigned radio_status) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(message_type, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(utc_year, 14));
    append_bits(message, bits_from_u32(utc_month, 4));
    append_bits(message, bits_from_u32(utc_day, 5));
    append_bits(message, bits_from_u32(utc_hour, 5));
    append_bits(message, bits_from_u32(utc_minute, 6));
    append_bits(message, bits_from_u32(utc_second, 6));
    append_bits(message, bits_from_u32(position_accuracy, 1));
    append_bits(message, bits_from_signed(longitude_raw, 28));
    append_bits(message, bits_from_signed(latitude_raw, 27));
    append_bits(message, bits_from_u32(epfd_type, 4));
    append_bits(message, bits_from_u32(0, 10));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(radio_status, 19));
    if (message.size() < 168) {
        message.resize(168, 0);
    }
    return message;
}

std::vector<int> build_ais_message18_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned reserved,
    unsigned speed_over_ground,
    unsigned position_accuracy,
    int longitude_raw,
    int latitude_raw,
    unsigned course_over_ground,
    unsigned true_heading,
    unsigned timestamp,
    unsigned regional_reserved,
    unsigned cs_unit,
    unsigned display_flag,
    unsigned dsc_flag,
    unsigned band_flag,
    unsigned message22_flag,
    unsigned assigned_mode,
    unsigned raim,
    unsigned radio_status) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(18, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(reserved, 8));
    append_bits(message, bits_from_u32(speed_over_ground, 10));
    append_bits(message, bits_from_u32(position_accuracy, 1));
    append_bits(message, bits_from_signed(longitude_raw, 28));
    append_bits(message, bits_from_signed(latitude_raw, 27));
    append_bits(message, bits_from_u32(course_over_ground, 12));
    append_bits(message, bits_from_u32(true_heading, 9));
    append_bits(message, bits_from_u32(timestamp, 6));
    append_bits(message, bits_from_u32(regional_reserved, 2));
    append_bits(message, bits_from_u32(cs_unit, 1));
    append_bits(message, bits_from_u32(display_flag, 1));
    append_bits(message, bits_from_u32(dsc_flag, 1));
    append_bits(message, bits_from_u32(band_flag, 1));
    append_bits(message, bits_from_u32(message22_flag, 1));
    append_bits(message, bits_from_u32(assigned_mode, 1));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(radio_status, 20));
    if (message.size() < 168) {
        message.resize(168, 0);
    }
    return message;
}

std::vector<int> build_ais_message24_part_a_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    const std::string& vessel_name) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(24, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(0, 2));
    append_ais_sixbit_text(message, vessel_name, 20);
    if (message.size() < 160) {
        message.resize(160, 0);
    }
    return message;
}

std::vector<int> build_ais_message24_part_b_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned ship_type,
    const std::string& vendor_id,
    const std::string& call_sign,
    unsigned to_bow,
    unsigned to_stern,
    unsigned to_port,
    unsigned to_starboard) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(24, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(1, 2));
    append_bits(message, bits_from_u32(ship_type, 8));
    append_ais_sixbit_text(message, vendor_id, 7);
    append_ais_sixbit_text(message, call_sign, 7);
    append_bits(message, bits_from_u32(to_bow, 9));
    append_bits(message, bits_from_u32(to_stern, 9));
    append_bits(message, bits_from_u32(to_port, 6));
    append_bits(message, bits_from_u32(to_starboard, 6));
    if (message.size() < 168) {
        message.resize(168, 0);
    }
    return message;
}

std::vector<int> build_ais_message19_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned reserved,
    unsigned speed_over_ground,
    unsigned position_accuracy,
    int longitude_raw,
    int latitude_raw,
    unsigned course_over_ground,
    unsigned true_heading,
    unsigned timestamp,
    unsigned regional_reserved,
    const std::string& vessel_name,
    unsigned ship_type,
    unsigned to_bow,
    unsigned to_stern,
    unsigned to_port,
    unsigned to_starboard,
    unsigned epfd_type,
    unsigned raim,
    unsigned dte,
    unsigned assigned_mode) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(19, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(reserved, 8));
    append_bits(message, bits_from_u32(speed_over_ground, 10));
    append_bits(message, bits_from_u32(position_accuracy, 1));
    append_bits(message, bits_from_signed(longitude_raw, 28));
    append_bits(message, bits_from_signed(latitude_raw, 27));
    append_bits(message, bits_from_u32(course_over_ground, 12));
    append_bits(message, bits_from_u32(true_heading, 9));
    append_bits(message, bits_from_u32(timestamp, 6));
    append_bits(message, bits_from_u32(regional_reserved, 4));
    append_ais_sixbit_text(message, vessel_name, 20);
    append_bits(message, bits_from_u32(ship_type, 8));
    append_bits(message, bits_from_u32(to_bow, 9));
    append_bits(message, bits_from_u32(to_stern, 9));
    append_bits(message, bits_from_u32(to_port, 6));
    append_bits(message, bits_from_u32(to_starboard, 6));
    append_bits(message, bits_from_u32(epfd_type, 4));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(dte, 1));
    append_bits(message, bits_from_u32(assigned_mode, 1));
    if (message.size() < 312) {
        message.resize(312, 0);
    }
    return message;
}

std::vector<int> build_ais_message21_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned aid_type,
    const std::string& aid_name,
    int longitude_raw,
    int latitude_raw,
    unsigned to_bow,
    unsigned to_stern,
    unsigned to_port,
    unsigned to_starboard,
    unsigned epfd_type,
    unsigned utc_second,
    unsigned off_position,
    unsigned regional_reserved,
    unsigned raim,
    unsigned virtual_aid,
    unsigned assigned_mode,
    const std::string& extension_name) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(21, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(aid_type, 5));
    append_ais_sixbit_text(message, aid_name, 20);
    append_bits(message, bits_from_u32(1, 1));
    append_bits(message, bits_from_signed(longitude_raw, 28));
    append_bits(message, bits_from_signed(latitude_raw, 27));
    append_bits(message, bits_from_u32(to_bow, 9));
    append_bits(message, bits_from_u32(to_stern, 9));
    append_bits(message, bits_from_u32(to_port, 6));
    append_bits(message, bits_from_u32(to_starboard, 6));
    append_bits(message, bits_from_u32(epfd_type, 4));
    append_bits(message, bits_from_u32(utc_second, 6));
    append_bits(message, bits_from_u32(off_position, 1));
    append_bits(message, bits_from_u32(regional_reserved, 8));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(virtual_aid, 1));
    append_bits(message, bits_from_u32(assigned_mode, 1));
    append_bits(message, bits_from_u32(0, 1));
    append_ais_sixbit_text(message, extension_name, 14);
    if (message.size() < 356) {
        message.resize(356, 0);
    }
    return message;
}

std::vector<int> build_ais_message27_bits(
    unsigned repeat_indicator,
    unsigned mmsi,
    unsigned position_accuracy,
    unsigned raim,
    unsigned navigation_status,
    int longitude_raw,
    int latitude_raw,
    unsigned speed_over_ground,
    unsigned course_over_ground,
    unsigned gnss_status) {
    std::vector<int> message;
    append_bits(message, bits_from_u32(27, 6));
    append_bits(message, bits_from_u32(repeat_indicator, 2));
    append_bits(message, bits_from_u32(mmsi, 30));
    append_bits(message, bits_from_u32(position_accuracy, 1));
    append_bits(message, bits_from_u32(raim, 1));
    append_bits(message, bits_from_u32(navigation_status, 4));
    append_bits(message, bits_from_signed(longitude_raw, 18));
    append_bits(message, bits_from_signed(latitude_raw, 17));
    append_bits(message, bits_from_u32(speed_over_ground, 6));
    append_bits(message, bits_from_u32(course_over_ground, 9));
    append_bits(message, bits_from_u32(gnss_status, 1));
    append_bits(message, bits_from_u32(0, 1));
    if (message.size() < 96) {
        message.resize(96, 0);
    }
    return message;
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

std::vector<int> build_dvb_bbheader_bits(
    unsigned ts_gs,
    unsigned sis_mis,
    unsigned ccm_acm,
    unsigned issyi,
    unsigned npd,
    unsigned rolloff,
    unsigned matype2,
    unsigned upl,
    unsigned dfl,
    unsigned sync,
    unsigned syncd) {
    std::vector<int> bits;
    append_bits(bits, bits_from_u32(ts_gs, 2));
    append_bits(bits, bits_from_u32(sis_mis, 1));
    append_bits(bits, bits_from_u32(ccm_acm, 1));
    append_bits(bits, bits_from_u32(issyi, 1));
    append_bits(bits, bits_from_u32(npd, 1));
    append_bits(bits, bits_from_u32(rolloff, 2));
    append_bits(bits, bits_from_u32(matype2, 8));
    append_bits(bits, bits_from_u32(upl, 16));
    append_bits(bits, bits_from_u32(dfl, 16));
    append_bits(bits, bits_from_u32(sync, 8));
    append_bits(bits, bits_from_u32(syncd, 16));
    append_bits(bits, bits_from_u32(compute_dvb_bbheader_crc8(bits), 8));
    return bits;
}

}  // namespace

int main() {
    {
        struct CatalogCase {
            double center_frequency_hz;
            double bandwidth_hz;
            double symbol_rate_bps;
            vsat::ModulationType modulation_type;
            vsat::ProtocolFamily protocol_family;
            const char* expected_system;
        };

        const CatalogCase catalog_cases[] = {
            {1176.45e6, 20.0e6, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::NavigationSpreadSpectrum, "GNSS_GPS_L5_Galileo_E5"},
            {1575.42e6, 24.0e6, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::NavigationSpreadSpectrum, "GNSS_GPS_L1_Galileo_E1"},
            {1602.00e6, 16.0e6, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::NavigationSpreadSpectrum, "GNSS_Glonass_L1"},
            {1613.50e6, 5.0e6, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::GenericSatcom, "Globalstar_LBand"},
            {161.975e6, 25.0e3, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::GenericSatcom, "AIS_Satellite"},
            {406.05e6, 25.0e3, 0.0, vsat::ModulationType::Unknown, vsat::ProtocolFamily::GenericSatcom, "COSPAS_SARSAT_406"},
            {10495.0e6, 2.0e6, 2.0e6, vsat::ModulationType::APSK16, vsat::ProtocolFamily::DVBS2, "QO100_Wideband_DVBS2"},
            {2230.0e6, 1.0e6, 1.0e6, vsat::ModulationType::BPSK, vsat::ProtocolFamily::TTandC, "TTC_SBand"},
        };

        for (const auto& catalog_case : catalog_cases) {
            const auto matches = vsat::match_signal_catalog(
                vsat::SignalCatalogQuery{
                    catalog_case.center_frequency_hz,
                    catalog_case.bandwidth_hz,
                    catalog_case.symbol_rate_bps,
                    catalog_case.modulation_type,
                    catalog_case.protocol_family},
                4);

            if (matches.empty() || matches.front().system_name != catalog_case.expected_system) {
                std::cerr << "Smoke test failed: signal catalog mismatch for "
                          << catalog_case.expected_system
                          << " (got="
                          << (matches.empty() ? "none" : matches.front().system_name)
                          << ").\n";
                return 1;
            }
        }
    }

    {
        vsat::ProtocolParser parser;

        auto make_handoff_report = [](
                                      double center_frequency_hz,
                                      double bandwidth_hz,
                                      double symbol_rate_bps,
                                      double snr_db,
                                      vsat::ModulationType modulation,
                                      double plateau_ratio,
                                      double ripple_std_db,
                                      double amplitude_std,
                                      int phase_bin_count,
                                      double timing_metric,
                                      double frequency_coherence,
                                      double mean_symbol_confidence,
                                      double mean_bit_confidence) {
            vsat::TargetReport report;
            report.parameters.center_frequency_hz = center_frequency_hz;
            report.parameters.bandwidth_hz = bandwidth_hz;
            report.parameters.symbol_rate_bps = symbol_rate_bps;
            report.parameters.snr_db = snr_db;
            report.modulation_features.plateau_ratio = plateau_ratio;
            report.modulation_features.ripple_std_db = ripple_std_db;
            report.classification.type = modulation;
            report.classification.confidence = 0.82;
            report.constellation_features.has_iq = true;
            report.constellation_features.amplitude_std = amplitude_std;
            report.constellation_features.phase_bin_count = phase_bin_count;
            report.constellation_features.timing_metric = timing_metric;
            report.constellation_features.frequency_coherence = frequency_coherence;
            report.demodulation.success = true;
            report.demodulation.quality_score = 0.74;
            report.demodulation.mean_symbol_confidence = mean_symbol_confidence;
            report.demodulation.mean_bit_confidence = mean_bit_confidence;
            report.demodulation.reliable = true;
            report.demodulation.recommended_run_index = 0;
            vsat::DemodulationRun run;
            run.start_symbol = 0;
            run.end_symbol = 31;
            run.symbol_count = 32;
            run.mean_symbol_confidence = mean_symbol_confidence;
            run.mean_bit_confidence = mean_bit_confidence;
            run.hard_bits.assign(64, 1);
            run.soft_bit_metrics.assign(64, 0.75f);
            report.demodulation.accepted_runs.push_back(run);
            report.demodulation.accepted_run_count = 1;
            return report;
        };

        auto check_optional_sync_and_parse = [](
                                                const vsat::TargetReport& source_report,
                                                const vsat::ProtocolParseResult& protocol,
                                                vsat::DecodePathType decode_path,
                                                const char* decode_name) {
            vsat::TargetReport report = source_report;
            report.protocol = protocol;

            vsat::FrameSynchronizer synchronizer;
            vsat::FrameParser frame_parser;
            const auto frame_sync = synchronizer.synchronize(report);
            report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(report);

            bool has_requested_path = false;
            for (const auto& match : frame_sync.matches) {
                if (match.decode_path == decode_path) {
                    has_requested_path = true;
                    if (!match.success) {
                        std::cerr << "Smoke test failed: " << decode_name
                                  << " frame-sync entry exists but returned unsuccessful match.\n";
                        return false;
                    }
                }
            }

            if (!has_requested_path) {
                if (frame_parse.success) {
                    std::cerr << "Smoke test failed: " << decode_name
                              << " frame parse unexpectedly succeeded without a frame-sync match.\n";
                    return false;
                }
                return true;
            }

            if (!frame_sync.ready_for_decode) {
                std::cerr << "Smoke test failed: " << decode_name
                          << " frame-sync match exists but ready_for_decode is false.\n";
                return false;
            }

            if (frame_sync.recommended_match_index >= 0 &&
                static_cast<std::size_t>(frame_sync.recommended_match_index) < frame_sync.matches.size() &&
                frame_sync.matches[static_cast<std::size_t>(frame_sync.recommended_match_index)].decode_path == decode_path) {
                if (frame_parse.path != decode_path) {
                    std::cerr << "Smoke test failed: " << decode_name
                              << " parser path does not follow recommended frame-sync path.\n";
                    return false;
                }
                if (frame_parse.note.empty()) {
                    std::cerr << "Smoke test failed: " << decode_name
                              << " frame parser produced empty note for implemented path.\n";
                    return false;
                }
                if (!has_frame_field(frame_parse, "deep_decode_stage") ||
                    !has_frame_field(frame_parse, "deep_decode_scope") ||
                    !has_frame_field(frame_parse, "deep_decode_contract") ||
                    !has_frame_field(frame_parse, "l4_contract_ready")) {
                    std::cerr << "Smoke test failed: " << decode_name
                              << " frame parser did not expose unified L4 deep-decode fields.\n";
                    return false;
                }
                if (decode_path == vsat::DecodePathType::NavigationSpreadAcquisition) {
                    if (!has_frame_field(frame_parse, "acquisition_state") ||
                        !has_frame_field(frame_parse, "acquisition_profile") ||
                        !has_frame_field(frame_parse, "acquisition_stage") ||
                        !has_frame_field(frame_parse, "code_family_hint") ||
                        !has_frame_field(frame_parse, "constellation_hint") ||
                        !has_frame_field(frame_parse, "handoff_readiness") ||
                        !has_frame_field(frame_parse, "acquisition_grade") ||
                        !has_frame_field(frame_parse, "prn_search_set") ||
                        !has_frame_field(frame_parse, "top_prn_candidate") ||
                        !has_frame_field(frame_parse, "doppler_bin_step_hz") ||
                        !has_frame_field(frame_parse, "estimated_doppler_bins") ||
                        !has_frame_field(frame_parse, "code_phase_step_chips") ||
                        !has_frame_field(frame_parse, "estimated_code_phase_bins") ||
                        !has_frame_field(frame_parse, "capture_result_state") ||
                        !has_frame_field(frame_parse, "tracking_handoff_state") ||
                        !has_frame_field(frame_parse, "coarse_capture_ready") ||
                        !has_frame_field(frame_parse, "tracking_ready") ||
                        !has_frame_field(frame_parse, "carrier_doppler_estimate_hz") ||
                        !has_frame_field(frame_parse, "code_phase_estimate_chips") ||
                        !has_frame_field(frame_parse, "carrier_lock_state") ||
                        !has_frame_field(frame_parse, "code_lock_state") ||
                        !has_frame_field(frame_parse, "nav_message_readiness") ||
                        !has_frame_field(frame_parse, "measurement_products_ready")) {
                        std::cerr << "Smoke test failed: NavigationSpreadAcquisition parser did not expose expected acquisition fields.\n";
                        return false;
                    }
                    if (!has_frame_field_name_token(frame_parse, "acquisition") ||
                        !has_frame_field_value_token(frame_parse, "search")) {
                        std::cerr << "Smoke test failed: NavigationSpreadAcquisition parser did not expose acquisition/search-oriented frame fields.\n";
                        return false;
                    }
                    if (!has_frame_field(frame_parse, "capture_window_ms") ||
                        !has_frame_field(frame_parse, "capture_result_state") ||
                        !has_frame_field(frame_parse, "capture_quality") ||
                        !has_frame_field(frame_parse, "coarse_capture_ready")) {
                        std::cerr << "Smoke test failed: NavigationSpreadAcquisition parser did not expose coarse-capture metrics.\n";
                        return false;
                    }
                    if (!has_frame_field(frame_parse, "navigation_solution_stage") ||
                        !has_frame_field(frame_parse, "navigation_bit_window_hex") ||
                        !has_frame_field(frame_parse, "acquisition_grade_score") ||
                        !has_frame_field(frame_parse, "navigation_observables_contract")) {
                        std::cerr << "Smoke test failed: NavigationSpreadAcquisition parser did not expose L4 solution/status fields.\n";
                        return false;
                    }
                    for (const auto& match : frame_sync.matches) {
                        if (match.decode_path == vsat::DecodePathType::AnalogNarrowbandMonitor ||
                            match.decode_path == vsat::DecodePathType::OFDMBroadbandGrid) {
                            std::cerr << "Smoke test failed: GNSS frame sync unexpectedly exposed analog or OFDM decode path.\n";
                            return false;
                        }
                    }
                }
                if (decode_path == vsat::DecodePathType::AnalogNarrowbandMonitor) {
                    if (!has_frame_field(frame_parse, "monitor_state") ||
                        !has_frame_field(frame_parse, "tone_search_profile") ||
                        !has_frame_field(frame_parse, "analog_mode_hint") ||
                        !has_frame_field(frame_parse, "decoder_plugin_key")) {
                        std::cerr << "Smoke test failed: AnalogNarrowbandMonitor parser did not expose expected monitor fields.\n";
                        return false;
                    }
                    if (!has_frame_field(frame_parse, "monitor_fragment_hex") ||
                        !has_frame_field(frame_parse, "tone_monitor_window_hz") ||
                        !has_frame_field(frame_parse, "decoder_plugin_stage") ||
                        !has_frame_field(frame_parse, "monitor_word0_hex") ||
                        !has_frame_field(frame_parse, "plugin_decode_ready")) {
                        std::cerr << "Smoke test failed: AnalogNarrowbandMonitor parser did not expose L4 monitor fragments/stage.\n";
                        return false;
                    }
                }
                if (decode_path == vsat::DecodePathType::OFDMBroadbandGrid) {
                    if (!has_frame_field(frame_parse, "grid_entry_hint") ||
                        !has_frame_field(frame_parse, "matched_pattern") ||
                        !has_frame_field(frame_parse, "provider_hint") ||
                        !has_frame_field(frame_parse, "frame_entry_readiness") ||
                        !has_frame_field(frame_parse, "pilot_lock_state") ||
                        !has_frame_field(frame_parse, "signaling_extract_state") ||
                        !has_frame_field(frame_parse, "superframe_candidate_state") ||
                        !has_frame_field(frame_parse, "payload_entry_state") ||
                        !has_frame_field(frame_parse, "decoder_plugin_key")) {
                        std::cerr << "Smoke test failed: OFDMBroadbandGrid parser did not expose expected grid/frame-entry fields.\n";
                        return false;
                    }
                    if (!has_frame_field(frame_parse, "control_fragment_hex") ||
                        !has_frame_field(frame_parse, "matched_pattern") ||
                        !has_frame_field(frame_parse, "control_word0_hex") ||
                        !has_frame_field(frame_parse, "plugin_decode_ready")) {
                        std::cerr << "Smoke test failed: OFDMBroadbandGrid parser did not expose L4 signaling fragments.\n";
                        return false;
                    }
                }
                if (decode_path == vsat::DecodePathType::PluginPayloadHandoff) {
                    if (!has_frame_field(frame_parse, "plugin_key") ||
                        !has_frame_field(frame_parse, "plugin_family") ||
                        !has_frame_field(frame_parse, "payload_entry_class") ||
                        !has_frame_field(frame_parse, "payload_fragment_bits_visible") ||
                        !has_frame_field(frame_parse, "payload_stage_state")) {
                        std::cerr << "Smoke test failed: PluginPayloadHandoff parser did not expose expected plugin-entry fields.\n";
                        return false;
                    }
                    if (!has_frame_field(frame_parse, "payload_fragment_preview_hex") ||
                        !has_frame_field(frame_parse, "access_pattern_hint") ||
                        !has_frame_field(frame_parse, "plugin_priority") ||
                        !has_frame_field(frame_parse, "plugin_word0_hex") ||
                        !has_frame_field(frame_parse, "plugin_decode_ready")) {
                        std::cerr << "Smoke test failed: PluginPayloadHandoff parser did not expose L4 plugin fragment hints.\n";
                        return false;
                    }
                }
            }

            return true;
        };

        {
            const vsat::TargetReport report = make_handoff_report(
                1545.0e6,
                2.0e6,
                1.2e6,
                12.0,
                vsat::ModulationType::QPSK,
                0.58,
                0.35,
                0.12,
                6,
                0.72,
                0.66,
                0.78,
                0.81);
            const auto parsed = parser.parse(report);
            if (!has_waveform_candidate(parsed, vsat::WaveformCandidateType::PiBy4QPSK)) {
                std::cerr << "Smoke test failed: protocol parser did not expose pi/4-QPSK candidate.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                2230.0e6,
                1.5e6,
                1.0e6,
                11.0,
                vsat::ModulationType::QPSK,
                0.52,
                0.28,
                0.10,
                5,
                0.76,
                0.70,
                0.80,
                0.82);
            const auto parsed = parser.parse(report);
            if (!has_waveform_candidate(parsed, vsat::WaveformCandidateType::OQPSK)) {
                std::cerr << "Smoke test failed: protocol parser did not expose OQPSK candidate.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::CCSDSTransferFrame)) {
                std::cerr << "Smoke test failed: protocol parser did not expose OQPSK-aligned CCSDS decode plan"
                          << " (family=" << vsat::to_string(parsed.family)
                          << ", decode_plans=" << parsed.decode_plans.size()
                          << ", recommended_decode_plan_index=" << parsed.recommended_decode_plan_index
                          << ").\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                161.975e6,
                25.0e3,
                9.6e3,
                10.0,
                vsat::ModulationType::BPSK,
                0.32,
                0.16,
                0.05,
                2,
                0.45,
                0.40,
                0.74,
                0.78);
            const auto parsed = parser.parse(report);
            if (!has_waveform_candidate(parsed, vsat::WaveformCandidateType::GMSK)) {
                std::cerr << "Smoke test failed: protocol parser did not expose GMSK candidate.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::AISGMSK)) {
                std::cerr << "Smoke test failed: protocol parser did not expose AIS_GMSK decode plan.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                12000.0e6,
                80.0e6,
                0.0,
                16.0,
                vsat::ModulationType::QAM16,
                0.84,
                1.25,
                0.34,
                8,
                0.55,
                0.30,
                0.66,
                0.72);
            const auto parsed = parser.parse(report);
            if (!has_waveform_candidate(parsed, vsat::WaveformCandidateType::OFDM)) {
                std::cerr << "Smoke test failed: protocol parser did not expose OFDM candidate.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::OFDMBroadbandGrid)) {
                std::cerr << "Smoke test failed: protocol parser did not expose OFDM broadband decode plan.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                12140.0e6,
                12.0e6,
                10.0e6,
                13.0,
                vsat::ModulationType::QAM64,
                0.66,
                0.09,
                0.22,
                8,
                0.52,
                0.42,
                0.72,
                0.76);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::BroadbandVSAT) {
                std::cerr << "Smoke test failed: protocol parser did not classify broadband fragment as BroadbandVSAT.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::PluginPayloadHandoff)) {
                std::cerr << "Smoke test failed: broadband VSAT case did not expose plugin payload handoff decode plan.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "decoder_plugin_key") ||
                !has_protocol_field(parsed, "decoder_plugin_stage")) {
                std::cerr << "Smoke test failed: broadband VSAT parser did not expose plugin handoff fields.\n";
                return 1;
            }
            if (!check_optional_sync_and_parse(
                    report,
                    parsed,
                    vsat::DecodePathType::PluginPayloadHandoff,
                    "PluginPayloadHandoff_BroadbandVSAT")) {
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                406.05e6,
                25.0e3,
                0.0,
                9.0,
                vsat::ModulationType::Unknown,
                0.20,
                0.12,
                0.04,
                1,
                0.22,
                0.18,
                0.55,
                0.52);
            const auto parsed = parser.parse(report);
            if (!has_decode_plan(parsed, vsat::DecodePathType::COSPASSARSATBurst)) {
                std::cerr << "Smoke test failed: protocol parser did not expose COSPAS-SARSAT burst decode plan.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                1613.5e6,
                5.0e6,
                0.0,
                9.0,
                vsat::ModulationType::Unknown,
                0.30,
                0.12,
                0.10,
                2,
                0.32,
                0.28,
                0.60,
                0.64);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::GenericSatcom) {
                std::cerr << "Smoke test failed: mobile L-band case did not remain on GenericSatcom family.\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "Globalstar")) {
                std::cerr << "Smoke test failed: mobile L-band case did not retain Globalstar catalog match.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::PluginPayloadHandoff)) {
                std::cerr << "Smoke test failed: mobile L-band case did not expose plugin payload handoff decode plan.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "decoder_plugin_key") ||
                !has_protocol_field(parsed, "service_domain_hint")) {
                std::cerr << "Smoke test failed: mobile L-band parser did not expose plugin/service-domain fields.\n";
                return 1;
            }
            if (!check_optional_sync_and_parse(
                    report,
                    parsed,
                    vsat::DecodePathType::PluginPayloadHandoff,
                    "PluginPayloadHandoff_MobileLBand")) {
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                1575.42e6,
                24.0e6,
                0.0,
                14.0,
                vsat::ModulationType::Unknown,
                0.74,
                0.08,
                0.03,
                2,
                0.18,
                0.20,
                0.42,
                0.45);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::NavigationSpreadSpectrum) {
                std::cerr << "Smoke test failed: protocol parser did not classify GNSS-like signal as NavigationSpreadSpectrum"
                          << " (family=" << vsat::to_string(parsed.family)
                          << ", protocol_name=" << parsed.protocol_name
                          << ", signal_system="
                          << (parsed.signal_matches.empty() ? "none" : parsed.signal_matches.front().system_name)
                          << ").\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::NavigationSpreadAcquisition)) {
                std::cerr << "Smoke test failed: protocol parser did not expose NavigationSpreadAcquisition decode plan.\n";
                return 1;
            }
            if (parsed.protocol_name.find("Navigation") == std::string::npos) {
                std::cerr << "Smoke test failed: navigation-style protocol name is not navigation-oriented (name="
                          << parsed.protocol_name << ").\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "GNSS_")) {
                std::cerr << "Smoke test failed: GNSS-like case did not keep any GNSS signal-system match.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "spread_spectrum_hint")) {
                std::cerr << "Smoke test failed: navigation parser did not expose spread-spectrum hint fields.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "navigation_constellation_hint") ||
                !has_protocol_field(parsed, "navigation_acquisition_hint") ||
                !has_protocol_field(parsed, "navigation_doppler_search_hint") ||
                !has_protocol_field(parsed, "navigation_acquisition_window_hint") ||
                !has_protocol_field(parsed, "prn_family_hint") ||
                !has_protocol_field(parsed, "message_family_hint") ||
                !has_protocol_field(parsed, "navigation_search_profile") ||
                !has_protocol_field(parsed, "doppler_search_window_hz") ||
                !has_protocol_field(parsed, "code_period_hint_ms") ||
                !has_protocol_field(parsed, "navigation_capture_mode") ||
                !has_protocol_field(parsed, "prn_search_set") ||
                !has_protocol_field(parsed, "prn_candidate_count_hint") ||
                !has_protocol_field(parsed, "doppler_bin_step_hz") ||
                !has_protocol_field(parsed, "estimated_doppler_bins") ||
                !has_protocol_field(parsed, "code_phase_step_chips") ||
                !has_protocol_field(parsed, "estimated_code_phase_bins") ||
                !has_protocol_field(parsed, "capture_window_ms") ||
                !has_protocol_field(parsed, "capture_target_state") ||
                !has_protocol_field(parsed, "tracking_goal_state") ||
                !has_protocol_field(parsed, "measurement_products_hint") ||
                !has_protocol_field(parsed, "navigation_solution_goal")) {
                std::cerr << "Smoke test failed: navigation parser did not expose detailed constellation/search/acquisition hints.\n";
                return 1;
            }
            if (!has_protocol_field_name_token(parsed, "constellation") ||
                !has_protocol_field_name_token(parsed, "search") ||
                !has_protocol_field_name_token(parsed, "acquisition")) {
                std::cerr << "Smoke test failed: navigation parser output is missing constellation/search/acquisition-oriented fields.\n";
                return 1;
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::AnalogNarrowbandMonitor)) {
                std::cerr << "Smoke test failed: navigation case unexpectedly exposed analog monitor decode path.\n";
                return 1;
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::OFDMBroadbandGrid)) {
                std::cerr << "Smoke test failed: navigation case unexpectedly exposed OFDM broadband decode path.\n";
                return 1;
            }
            if (!check_optional_sync_and_parse(
                    report,
                    parsed,
                    vsat::DecodePathType::NavigationSpreadAcquisition,
                    "NavigationSpreadAcquisition")) {
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                10489.70e6,
                8.0e3,
                0.0,
                7.0,
                vsat::ModulationType::Unknown,
                0.12,
                0.02,
                0.01,
                1,
                0.12,
                0.10,
                0.36,
                0.34);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::AnalogTransponder) {
                std::cerr << "Smoke test failed: protocol parser did not classify narrowband transponder-like signal as AnalogTransponder"
                          << " (family=" << vsat::to_string(parsed.family)
                          << ", protocol_name=" << parsed.protocol_name
                          << ", signal_system="
                          << (parsed.signal_matches.empty() ? "none" : parsed.signal_matches.front().system_name)
                          << ").\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::AnalogNarrowbandMonitor)) {
                std::cerr << "Smoke test failed: protocol parser did not expose AnalogNarrowbandMonitor decode plan.\n";
                return 1;
            }
            if (parsed.protocol_name.find("Analog") == std::string::npos) {
                std::cerr << "Smoke test failed: analog-style protocol name is not analog-oriented (name="
                          << parsed.protocol_name << ").\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "analog_mode_hint")) {
                std::cerr << "Smoke test failed: analog parser did not expose analog mode hint fields.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "demod_path_hint") ||
                !has_protocol_field(parsed, "digital_frame_expectation") ||
                !has_protocol_field(parsed, "decoder_plugin_key") ||
                !has_protocol_field(parsed, "decoder_plugin_stage")) {
                std::cerr << "Smoke test failed: analog parser did not expose monitor-path framing expectations.\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "QO100") &&
                !has_signal_match_token(parsed, "Analog_Transponder")) {
                std::cerr << "Smoke test failed: analog case did not keep expected narrowband signal matches.\n";
                return 1;
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::NavigationSpreadAcquisition)) {
                std::cerr << "Smoke test failed: analog case unexpectedly exposed navigation acquisition decode path.\n";
                return 1;
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::OFDMBroadbandGrid)) {
                std::cerr << "Smoke test failed: analog case unexpectedly exposed OFDM broadband decode path.\n";
                return 1;
            }
            if (!check_optional_sync_and_parse(
                    report,
                    parsed,
                    vsat::DecodePathType::AnalogNarrowbandMonitor,
                    "AnalogNarrowbandMonitor")) {
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                11750.0e6,
                120.0e6,
                0.0,
                18.0,
                vsat::ModulationType::Unknown,
                0.90,
                1.30,
                0.35,
                8,
                0.48,
                0.30,
                0.65,
                0.70);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::OFDMBroadband) {
                std::cerr << "Smoke test failed: protocol parser did not classify OneWeb-like broadband carrier as OFDMBroadband"
                          << " (family=" << vsat::to_string(parsed.family)
                          << ", protocol_name=" << parsed.protocol_name
                          << ", signal_system="
                          << (parsed.signal_matches.empty() ? "none" : parsed.signal_matches.front().system_name)
                          << ").\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::OFDMBroadbandGrid)) {
                std::cerr << "Smoke test failed: OFDM broadband family case did not expose OFDMBroadbandGrid decode plan.\n";
                return 1;
            }
            if (parsed.protocol_name.find("OFDM") == std::string::npos) {
                std::cerr << "Smoke test failed: OFDM broadband protocol name is not OFDM-oriented (name="
                          << parsed.protocol_name << ").\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "ofdm_network_cluster_hint") ||
                !has_protocol_field(parsed, "ofdm_network_hint") ||
                !has_protocol_field(parsed, "ofdm_provider_overlap") ||
                !has_protocol_field(parsed, "ofdm_subcarrier_density_hint") ||
                !has_protocol_field(parsed, "ofdm_beam_profile_hint") ||
                !has_protocol_field(parsed, "next_stage") ||
                !has_protocol_field(parsed, "ofdm_signaling_hint") ||
                !has_protocol_field(parsed, "ofdm_superframe_hint") ||
                !has_protocol_field(parsed, "decoder_plugin_key") ||
                !has_protocol_field(parsed, "decoder_plugin_stage")) {
                std::cerr << "Smoke test failed: OFDM broadband parser did not expose provider/network/grid-level protocol hints.\n";
                return 1;
            }
            if (!has_protocol_field_name_token(parsed, "network") ||
                !has_protocol_field_name_token(parsed, "provider")) {
                std::cerr << "Smoke test failed: OFDM broadband parser output is missing network/provider-oriented fields.\n";
                return 1;
            }
            if (!has_protocol_field_value_token(parsed, "grid")) {
                std::cerr << "Smoke test failed: OFDM broadband parser output is missing grid-oriented stage hints.\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "OneWeb") &&
                !has_signal_match_token(parsed, "Starlink") &&
                !has_signal_match_token(parsed, "Kuiper") &&
                !has_signal_match_token(parsed, "Telesat")) {
                std::cerr << "Smoke test failed: OFDM broadband case did not keep expected LEO broadband signal matches.\n";
                return 1;
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::NavigationSpreadAcquisition) ||
                has_decode_plan(parsed, vsat::DecodePathType::AnalogNarrowbandMonitor)) {
                std::cerr << "Smoke test failed: OFDM broadband case unexpectedly exposed navigation/analog decode paths.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                19000.0e6,
                180.0e6,
                0.0,
                17.0,
                vsat::ModulationType::Unknown,
                0.92,
                1.35,
                0.36,
                8,
                0.50,
                0.28,
                0.64,
                0.71);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::OFDMBroadband &&
                parsed.family != vsat::ProtocolFamily::BroadbandVSAT) {
                std::cerr << "Smoke test failed: Ka-band LEO-like broadband carrier did not map to OFDM/Broadband family"
                          << " (family=" << vsat::to_string(parsed.family)
                          << ", protocol_name=" << parsed.protocol_name
                          << ").\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "Starlink") &&
                !has_signal_match_token(parsed, "Kuiper") &&
                !has_signal_match_token(parsed, "Telesat") &&
                !has_signal_match_token(parsed, "Inmarsat_GX")) {
                std::cerr << "Smoke test failed: Ka-band broadband case did not keep expected constellation/gateway matches.\n";
                return 1;
            }
            if (parsed.family == vsat::ProtocolFamily::OFDMBroadband) {
                if (!has_decode_plan(parsed, vsat::DecodePathType::OFDMBroadbandGrid)) {
                    std::cerr << "Smoke test failed: Ka-band OFDM broadband case did not expose OFDMBroadbandGrid decode plan.\n";
                    return 1;
                }
                if (!has_protocol_field(parsed, "ofdm_network_hint") ||
                    !has_protocol_field(parsed, "ofdm_network_cluster_hint")) {
                    std::cerr << "Smoke test failed: Ka-band OFDM broadband case did not expose provider/network hints.\n";
                    return 1;
                }
            }
            if (has_decode_plan(parsed, vsat::DecodePathType::NavigationSpreadAcquisition) ||
                has_decode_plan(parsed, vsat::DecodePathType::AnalogNarrowbandMonitor)) {
                std::cerr << "Smoke test failed: Ka-band broadband case unexpectedly exposed navigation/analog decode paths.\n";
                return 1;
            }
        }

        {
            const vsat::TargetReport report = make_handoff_report(
                11200.0e6,
                2.0e6,
                0.0,
                10.0,
                vsat::ModulationType::Unknown,
                0.28,
                0.14,
                0.10,
                3,
                0.34,
                0.30,
                0.62,
                0.66);
            const auto parsed = parser.parse(report);
            if (parsed.family != vsat::ProtocolFamily::GenericSatcom) {
                std::cerr << "Smoke test failed: military generic case did not remain on GenericSatcom family.\n";
                return 1;
            }
            if (!has_signal_match_token(parsed, "Military")) {
                std::cerr << "Smoke test failed: military generic case did not retain military catalog match.\n";
                return 1;
            }
            if (!has_decode_plan(parsed, vsat::DecodePathType::PluginPayloadHandoff)) {
                std::cerr << "Smoke test failed: military generic case did not expose plugin payload handoff decode plan.\n";
                return 1;
            }
            if (!has_protocol_field(parsed, "decoder_plugin_key")) {
                std::cerr << "Smoke test failed: military generic parser did not expose plugin handoff fields.\n";
                return 1;
            }
            if (!check_optional_sync_and_parse(
                    report,
                    parsed,
                    vsat::DecodePathType::PluginPayloadHandoff,
                    "PluginPayloadHandoff_Military")) {
                return 1;
            }
        }
    }

    {
        vsat::FrameSynchronizer synchronizer;
        vsat::FrameParser frame_parser;

        auto make_frame_sync_target = [](
                                          const std::vector<int>& bits,
                                          vsat::DecodePathType path,
                                          vsat::FrameSyncStrategyType strategy,
                                          std::size_t minimum_payload_bits) {
            vsat::TargetReport report;
            report.protocol.success = true;
            report.protocol.handoff.valid = true;
            report.protocol.handoff.hard_bits = bits;
            report.protocol.handoff.bit_count = bits.size();
            vsat::DecodePlan plan;
            plan.path = path;
            plan.frame_sync_strategy = strategy;
            plan.confidence = 0.85;
            plan.minimum_payload_bits = minimum_payload_bits;
            report.protocol.decode_plans.push_back(plan);
            report.protocol.recommended_decode_plan_index = 0;
            return report;
        };

        {
            std::vector<int> bits = {1, 1, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(
                bits,
                build_ais_message_bits(
                    1,         // message type
                    0,         // repeat indicator
                    3669705U,  // mmsi
                    5,         // navigation status
                    10,        // rate of turn
                    55,        // speed over ground
                    1,         // position accuracy
                    73800000,  // longitude raw
                    22458000,  // latitude raw
                    1234,      // course over ground
                    255,       // true heading
                    59,        // timestamp
                    1,         // maneuver indicator
                    0,         // reserved
                    1,         // raim
                    0x1Eu));   // radio status
            bits.insert(bits.end(), 64, 1);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                168);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.recommended_match_index != 0 ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 3 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::AISGMSK ||
                !has_frame_field(frame_parse, "message_type") ||
                !has_frame_field(frame_parse, "mmsi")) {
                std::cerr << "Smoke test failed: frame parser did not parse AIS header fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "rate_of_turn_raw") ||
                !has_frame_field(frame_parse, "speed_over_ground_raw") ||
                !has_frame_field(frame_parse, "longitude_deg") ||
                !has_frame_field(frame_parse, "latitude_deg") ||
                !has_frame_field(frame_parse, "course_over_ground_raw") ||
                frame_field_value(frame_parse, "message_profile") != "ClassA_Position_Report" ||
                !has_frame_field(frame_parse, "position_report_class") ||
                !has_frame_field(frame_parse, "position_status")) {
                std::cerr << "Smoke test failed: AIS parser did not expose the Class-A position-report fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "deep_decode_stage") ||
                !has_frame_field(frame_parse, "deep_decode_scope") ||
                frame_field_value(frame_parse, "l4_contract_ready") != "yes") {
                std::cerr << "Smoke test failed: AIS parser did not expose unified L4 deep-decode state.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 1, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(
                bits,
                build_ais_message4_11_bits(
                    4,
                    0,
                    123456789U,
                    2026,
                    4,
                    6,
                    13,
                    45,
                    27,
                    1,
                    73812000,
                    22476000,
                    1,
                    1,
                    0x15555));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                168);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-4 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "message_profile") != "Base_Station_Report" ||
                frame_field_value(frame_parse, "base_station_report_kind") != "base_station_report" ||
                frame_field_value(frame_parse, "station_type") != "BaseStation_UTCReport" ||
                frame_field_value(frame_parse, "utc_year") != "2026" ||
                frame_field_value(frame_parse, "utc_month") != "4" ||
                frame_field_value(frame_parse, "utc_day") != "6" ||
                frame_field_value(frame_parse, "utc_hour") != "13" ||
                frame_field_value(frame_parse, "utc_minute") != "45" ||
                frame_field_value(frame_parse, "utc_second") != "27" ||
                frame_field_value(frame_parse, "utc_datetime_status") != "utc_datetime_visible" ||
                frame_field_value(frame_parse, "position_tuple_ready") != "yes" ||
                frame_field_value(frame_parse, "epfd_type_hint") != "GPS" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_base_station_report_parsed") {
                std::cerr << "Smoke test failed: AIS type-4 parser did not expose base-station UTC/position fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 1, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(
                bits,
                build_ais_message5_bits(
                    0,
                    412345678U,
                    1,
                    9321483U,
                    "BXT1234",
                    "TEST VESSEL",
                    70,
                    55,
                    18,
                    6,
                    7,
                    1,
                    9,
                    14,
                    16,
                    45,
                    65,
                    "SHANGHAI",
                    0));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                168);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-5 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::AISGMSK ||
                frame_field_value(frame_parse, "message_profile") != "Static_and_Voyage_Data" ||
                frame_field_value(frame_parse, "vessel_name") != "TEST VESSEL" ||
                frame_field_value(frame_parse, "call_sign") != "BXT1234" ||
                frame_field_value(frame_parse, "destination") != "SHANGHAI" ||
                frame_field_value(frame_parse, "ship_type_hint") != "cargo") {
                std::cerr << "Smoke test failed: AIS parser did not expose type-5 static/voyage fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "draught_m") ||
                frame_field_value(frame_parse, "station_type") != "ClassA_StaticVoyage" ||
                frame_field_value(frame_parse, "data_terminal_ready") != "yes") {
                std::cerr << "Smoke test failed: AIS parser did not expose L4 voyage/status indicators.\n";
                return 1;
            }
            if (frame_field_value(frame_parse, "deep_decode_stage") != "ais_static_voyage_parsed" ||
                frame_field_value(frame_parse, "l4_contract_ready") != "yes") {
                std::cerr << "Smoke test failed: AIS type-5 parser did not expose deep-decode contract state.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 0, 1, 1};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(
                bits,
                build_ais_message18_bits(
                    0,
                    563412345U,
                    0,
                    82,
                    1,
                    73850000,
                    22490000,
                    1875,
                    181,
                    22,
                    0,
                    1,
                    1,
                    0,
                    1,
                    0,
                    1,
                    1,
                    0x2A55));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                168);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-18 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "message_profile") != "ClassB_Position_Report" ||
                frame_field_value(frame_parse, "position_report_class") != "ClassB" ||
                frame_field_value(frame_parse, "station_type") != "ClassB_Position" ||
                frame_field_value(frame_parse, "display_flag") != "yes" ||
                frame_field_value(frame_parse, "assigned_mode_flag") != "yes" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_classb_position_report_parsed") {
                std::cerr << "Smoke test failed: AIS type-18 parser did not expose Class-B position fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 1, 0, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(bits, build_ais_message24_part_a_bits(0, 413222333U, "SMALL BOAT"));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                160);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-24 Part A preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "message_profile") != "ClassB_Static_Data" ||
                frame_field_value(frame_parse, "static_report_part") != "PartA_VesselName" ||
                frame_field_value(frame_parse, "vessel_name") != "SMALL BOAT" ||
                frame_field_value(frame_parse, "station_type") != "ClassB_StaticPartA" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_classb_static_part_a_parsed") {
                std::cerr << "Smoke test failed: AIS type-24 Part A parser did not expose vessel-name fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 0, 1, 1};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(bits, build_ais_message24_part_b_bits(0, 413222333U, 36, "VEND123", "BXT8899", 12, 20, 3, 4));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                162);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-24 Part B preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "static_report_part") != "PartB_VesselDetails" ||
                frame_field_value(frame_parse, "vendor_id") != "VEND123" ||
                frame_field_value(frame_parse, "call_sign") != "BXT8899" ||
                frame_field_value(frame_parse, "ship_type_hint") != "sailing" ||
                frame_field_value(frame_parse, "station_type") != "ClassB_StaticPartB" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_classb_static_part_b_parsed") {
                std::cerr << "Smoke test failed: AIS type-24 Part B parser did not expose vessel-detail fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 0, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(bits, build_ais_message19_bits(0, 412998877U, 0, 76, 1, 73500000, 22300000, 1250, 123, 35, 0, "COAST RUNNER", 60, 25, 14, 4, 5, 1, 1, 0, 1));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                312);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-19 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "vessel_name") != "COAST RUNNER" ||
                frame_field_value(frame_parse, "ship_type_hint") != "passenger" ||
                frame_field_value(frame_parse, "station_type") != "ClassB_ExtendedPosition" ||
                frame_field_value(frame_parse, "epfd_type_hint") != "GPS" ||
                frame_field_value(frame_parse, "assigned_mode_flag") != "yes" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_classb_extended_report_parsed") {
                std::cerr << "Smoke test failed: AIS type-19 parser did not expose extended Class-B fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 1, 0, 1};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(bits, build_ais_message21_bits(0, 993001234U, 18, "SAFE WATER", 73812000, 22476000, 9, 4, 2, 2, 1, 17, 0, 3, 1, 1, 0, "EAST"));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                356);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-21 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "aton_type_hint") != "Beacon_Safe_Water" ||
                frame_field_value(frame_parse, "aton_name") != "SAFE WATER" ||
                frame_field_value(frame_parse, "aton_name_extension") != "EAST" ||
                frame_field_value(frame_parse, "aton_name_full") != "SAFE WATER EAST" ||
                frame_field_value(frame_parse, "virtual_aid_state") != "virtual_aid" ||
                frame_field_value(frame_parse, "station_type") != "AidToNavigation" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_aton_report_parsed") {
                std::cerr << "Smoke test failed: AIS type-21 parser did not expose Aid-to-Navigation fields.\n";
                return 1;
            }
            if (frame_field_value(frame_parse, "position_tuple_ready") != "yes" ||
                frame_field_value(frame_parse, "aton_dimension_length_m") != "13" ||
                frame_field_value(frame_parse, "aton_dimension_width_m") != "4") {
                std::cerr << "Smoke test failed: AIS type-21 parser did not expose derived position/dimension fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 1, 0};
            append_bits(bits, alternating_bits(24, 0));
            append_bits(bits, bits_from_u32(0x7E, 8));
            append_bits(bits, build_ais_message27_bits(0, 412555666U, 1, 1, 5, 12345, 23456, 28, 180, 1));
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::AISGMSK,
                vsat::FrameSyncStrategyType::BurstPreambleCorrelation,
                96);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::AISGMSK) {
                std::cerr << "Smoke test failed: frame synchronizer did not match AIS type-27 preamble/flag.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "station_type") != "LongRange_Position" ||
                frame_field_value(frame_parse, "navigation_status_hint") != "moored" ||
                frame_field_value(frame_parse, "gnss_status_hint") != "gnss_fix_current" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "ais_long_range_report_parsed") {
                std::cerr << "Smoke test failed: AIS type-27 parser did not expose long-range fields.\n";
                return 1;
            }
            if (frame_field_value(frame_parse, "position_tuple_ready") != "yes" ||
                frame_field_value(frame_parse, "course_over_ground_deg") != "90.0") {
                std::cerr << "Smoke test failed: AIS type-27 parser did not expose derived long-range navigation fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 0, 1};
            append_bits(bits, alternating_bits(16, 1));
            append_bits(bits, bits_from_u32(0xA5C3F0, 24));
            append_bits(bits, bits_from_u32(0x19D2, 16));
            bits.insert(bits.end(), 40, 0);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::COSPASSARSATBurst,
                vsat::FrameSyncStrategyType::NoncoherentBurstEnergy,
                112);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 4 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::COSPASSARSATBurst) {
                std::cerr << "Smoke test failed: frame synchronizer did not match COSPAS-SARSAT burst preamble.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::COSPASSARSATBurst ||
                !has_frame_field(frame_parse, "burst_payload_bits_available") ||
                !has_frame_field(frame_parse, "burst_fragment_hex")) {
                std::cerr << "Smoke test failed: frame parser did not expose COSPAS-SARSAT burst fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "burst_tail_fragment_hex") ||
                !has_frame_field(frame_parse, "sync_marker_pattern")) {
                std::cerr << "Smoke test failed: COSPAS-SARSAT parser did not expose L4 burst fragments.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "burst_word0_hex") ||
                !has_frame_field(frame_parse, "beacon_identity_fragment_hex") ||
                !has_frame_field(frame_parse, "beacon_identity_fragment_15hex") ||
                !has_frame_field(frame_parse, "beacon_format_name") ||
                !has_frame_field(frame_parse, "beacon_message_length_class") ||
                !has_frame_field(frame_parse, "beacon_country_code_hex") ||
                !has_frame_field(frame_parse, "beacon_protocol_code_hex") ||
                !has_frame_field(frame_parse, "beacon_serial_fragment_hex") ||
                !has_frame_field(frame_parse, "beacon_country_protocol_key") ||
                !has_frame_field(frame_parse, "beacon_registry_key") ||
                !has_frame_field(frame_parse, "beacon_payload_entry_status") ||
                !has_frame_field(frame_parse, "beacon_registry_status") ||
                !has_frame_field(frame_parse, "beacon_identity_status") ||
                frame_field_value(frame_parse, "l4_contract_ready") != "yes") {
                std::cerr << "Smoke test failed: COSPAS-SARSAT parser did not expose deep-decode burst words.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 0, 1, 0, 0, 1, 1};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    3,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    1504,
                    4096,
                    0x47,
                    0));
            for (int packet_index = 0; packet_index < 2; ++packet_index) {
                append_byte_bits(bits, 0x47);
                append_byte_bits(bits, packet_index == 0 ? 0x40 : 0x41);
                append_byte_bits(bits, 0x00);
                append_byte_bits(bits, static_cast<unsigned>(0x10 + packet_index));
                for (int fill = 0; fill < 184; ++fill) {
                    append_byte_bits(bits, static_cast<unsigned>(packet_index == 0 ? 0xFF : 0x55));
                }
            }
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                648);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 7 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame ||
                frame_sync.matches.front().matched_bits != 80 ||
                frame_sync.matches.front().estimated_frame_length_bits != 4176) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::DVBS2BasebandFrame ||
                !has_frame_field(frame_parse, "matype1_stream_format") ||
                !has_frame_field(frame_parse, "dfl_bits") ||
                !has_frame_field(frame_parse, "bbheader_crc_valid")) {
                std::cerr << "Smoke test failed: frame parser did not parse DVB BBHEADER fields.\n";
                return 1;
            }
            const auto& match = frame_sync.matches.front();
            if (match.payload_bit_length == 0 ||
                match.payload_bit_offset != match.bit_offset + 80 ||
                frame_parse.payload_bit_length != match.payload_bit_length ||
                match.payload_coverage <= 0.0 ||
                frame_field_value(frame_parse, "matype1_stream_format") != "transport_stream" ||
                frame_field_value(frame_parse, "matype1_rolloff_hint") != "0.25" ||
                frame_field_value(frame_parse, "ts_complete_packets_visible") != "2" ||
                frame_field_value(frame_parse, "ts_partial_packet_tail_bits") != "0" ||
                frame_field_value(frame_parse, "ts_multi_packet_visibility_state") != "multiple_complete_packets_visible" ||
                frame_field_value(frame_parse, "ts_first_packet_sync_valid") != "yes" ||
                frame_field_value(frame_parse, "ts_first_packet_pid") != "0" ||
                frame_field_value(frame_parse, "ts_first_packet_payload_visible_bytes") != "184" ||
                frame_field_value(frame_parse, "ts_second_packet_sync_valid") != "yes" ||
                frame_field_value(frame_parse, "ts_second_packet_pid") != "256" ||
                frame_field_value(frame_parse, "ts_second_packet_continuity_counter") != "1" ||
                frame_field_value(frame_parse, "ts_second_packet_payload_entry_status") != "complete_payload_visible" ||
                frame_field_value(frame_parse, "ts_continuity_span_state") != "pid_transition_visible" ||
                frame_field_value(frame_parse, "ts_aggregate_route_key") != "PID_0_CC_0_TO_PID_256_CC_1" ||
                !has_frame_field(frame_parse, "payload_preview_hex") ||
                !has_frame_field(frame_parse, "ts_first_packet_header_hex") ||
                !has_frame_field(frame_parse, "ts_first_packet_payload_unit_start") ||
                !has_frame_field(frame_parse, "deep_decode_stage") ||
                !has_frame_field(frame_parse, "deep_decode_contract")) {
                std::cerr << "Smoke test failed: DVB parser did not expose deeper BBFRAME payload/TS hints.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 1, 0, 1};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    3,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    1504,
                    1504,
                    0x47,
                    0));
            append_byte_bits(bits, 0x47);
            append_byte_bits(bits, 0x41);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x10);
            append_byte_bits(bits, 0x00);
            append_mpeg_section_with_crc(
                bits,
                std::vector<unsigned>{
                    0x02, 0xB0, 0x12, 0x00, 0x01, 0xC1, 0x00, 0x00,
                    0xE1, 0x01, 0xF0, 0x00, 0x1B, 0xE1, 0x01, 0xF0, 0x00});
            for (int fill = 0; fill < 162; ++fill) {
                append_byte_bits(bits, 0xFF);
            }
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                512);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB PMT BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "mpeg_table_name") != "PMT" ||
                frame_field_value(frame_parse, "pmt_program_number") != "1" ||
                frame_field_value(frame_parse, "mpeg_table_expected_sections") != "1" ||
                frame_field_value(frame_parse, "mpeg_table_sections_remaining") != "0" ||
                frame_field_value(frame_parse, "mpeg_table_entry_status") != "table_section_terminal_visible" ||
                frame_field_value(frame_parse, "mpeg_section_route_key") != "PMT_EXT_1_SEC_0" ||
                frame_field_value(frame_parse, "pmt_route_key") != "PMT_PRG_1_SEC_0" ||
                frame_field_value(frame_parse, "pmt_pcr_pid") != "257" ||
                frame_field_value(frame_parse, "pmt_stream_type_0_name") != "H264_AVC_Video" ||
                !has_frame_field(frame_parse, "mpeg_section_key") ||
                !has_frame_field(frame_parse, "mpeg_section_crc_visible") ||
                frame_field_value(frame_parse, "mpeg_section_entry_status") != "complete_section_entry" ||
                frame_field_value(frame_parse, "mpeg_section_crc_valid") != "yes" ||
                frame_field_value(frame_parse, "mpeg_section_crc_status") != "crc_valid" ||
                frame_field_value(frame_parse, "pmt_elementary_pid_0") != "257" ||
                frame_field_value(frame_parse, "deep_decode_stage") != "mpeg_pmt_section_parsed") {
                std::cerr << "Smoke test failed: DVB parser did not expose PMT program-map fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 0, 0};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    0,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    128,
                    648,
                    0x00,
                    0));
            append_bits(bits, bits_from_u32((1U << 15U) | (1U << 14U) | 64U, 16));
            append_bits(bits, bits_from_u32(0x0800U, 16));
            bits.insert(bits.end(), 80, 0);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                64);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB generic-packet BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "matype1_stream_format") != "generic_packetized" ||
                frame_field_value(frame_parse, "gse_start_flag") != "yes" ||
                frame_field_value(frame_parse, "gse_end_flag") != "yes" ||
                frame_field_value(frame_parse, "gse_header_layout") != "complete_pdu_header" ||
                frame_field_value(frame_parse, "gse_protocol_field_status") != "inline_protocol_type" ||
                frame_field_value(frame_parse, "gse_protocol_type_hex") != "0x0800" ||
                frame_field_value(frame_parse, "gse_protocol_type_name") != "IPv4" ||
                frame_field_value(frame_parse, "gse_total_header_bytes") != "10" ||
                frame_field_value(frame_parse, "gse_payload_expected_bytes") != "56" ||
                frame_field_value(frame_parse, "gse_fragment_payload_expected_bytes") != "56" ||
                frame_field_value(frame_parse, "gse_payload_visible_bytes") != "4" ||
                frame_field_value(frame_parse, "gse_fragment_payload_visible_bytes") != "4" ||
                frame_field_value(frame_parse, "gse_payload_remaining_bytes") != "52" ||
                frame_field_value(frame_parse, "gse_fragment_payload_remaining_bytes") != "52" ||
                !has_frame_field(frame_parse, "gse_payload_entry_status") ||
                frame_field_value(frame_parse, "gse_payload_completion_status") != "payload_partial_visible" ||
                frame_field_value(frame_parse, "gse_reassembly_entry_status") != "complete_pdu_partial_visible" ||
                !has_frame_field(frame_parse, "gse_reassembly_state") ||
                !has_frame_field(frame_parse, "gse_route_key") ||
                frame_field_value(frame_parse, "gse_reassembly_route_key") !=
                    "GSE_IPv4_complete_pdu_candidate_0x000000000000_PDU" ||
                frame_field_value(frame_parse, "gse_payload_route_key") != "GSE_IPv4_complete_pdu_candidate_0x000000000000_PAYLOAD" ||
                !has_frame_field(frame_parse, "gse_payload_offset_bits") ||
                !has_frame_field(frame_parse, "gse_payload_preview_hex") ||
                frame_field_value(frame_parse, "deep_decode_stage") != "gse_header_fragment_parsed") {
                std::cerr << "Smoke test failed: DVB parser did not expose GSE header fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 0, 0, 1};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    0,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    128,
                    648,
                    0x00,
                    0));
            append_bits(bits, bits_from_u32((1U << 15U) | 15U, 16));
            append_byte_bits(bits, 0x21);
            append_bits(bits, bits_from_u32(64U, 16));
            append_bits(bits, bits_from_u32(0x86DDU, 16));
            append_byte_sequence(bits, {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U});
            append_byte_sequence(bits, {0xAAU, 0xBBU, 0xCCU, 0xDDU});
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                64);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB fragmented GSE BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "gse_start_flag") != "yes" ||
                frame_field_value(frame_parse, "gse_end_flag") != "no" ||
                frame_field_value(frame_parse, "gse_header_layout") != "start_fragment_header" ||
                frame_field_value(frame_parse, "gse_fragment_id") != "33" ||
                frame_field_value(frame_parse, "gse_fragment_id_hex") != "0x21" ||
                frame_field_value(frame_parse, "gse_total_pdu_length_bytes") != "64" ||
                frame_field_value(frame_parse, "gse_protocol_type_name") != "IPv6" ||
                frame_field_value(frame_parse, "gse_total_header_bytes") != "13" ||
                frame_field_value(frame_parse, "gse_payload_expected_bytes") != "4" ||
                frame_field_value(frame_parse, "gse_fragment_payload_expected_bytes") != "4" ||
                frame_field_value(frame_parse, "gse_fragment_payload_visible_bytes") != "4" ||
                frame_field_value(frame_parse, "gse_fragment_payload_remaining_bytes") != "0" ||
                frame_field_value(frame_parse, "gse_reassembly_entry_status") != "start_fragment_buffer_ready" ||
                frame_field_value(frame_parse, "gse_reassembly_route_key") != "GSE_FID_0x21_IPv6_TL_64" ||
                frame_field_value(frame_parse, "gse_route_key") !=
                    "GSE_IPv6_start_fragment_candidate_0x112233445566_FID_0x21") {
                std::cerr << "Smoke test failed: DVB parser did not expose fragmented GSE reassembly fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 0, 0, 1};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    3,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    1504,
                    1504,
                    0x47,
                    0));
            append_byte_bits(bits, 0x47);
            append_byte_bits(bits, 0x01);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x30);
            append_byte_bits(bits, 0x07);
            append_byte_bits(bits, 0x50);
            append_mpeg_pcr_bits(bits, 0x01ABCDEULL, 0x101U);
            for (int fill = 0; fill < 176; ++fill) {
                append_byte_bits(bits, 0xFF);
            }
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                512);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB TS-PCR BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "ts_first_packet_adaptation_length") != "7" ||
                frame_field_value(frame_parse, "ts_first_packet_random_access") != "yes" ||
                frame_field_value(frame_parse, "ts_first_packet_pcr_flag") != "yes" ||
                frame_field_value(frame_parse, "ts_first_packet_pcr_base") != "1752286" ||
                frame_field_value(frame_parse, "ts_first_packet_pcr_extension") != "257" ||
                frame_field_value(frame_parse, "ts_first_packet_pcr_27mhz") != "525686057" ||
                frame_field_value(frame_parse, "ts_first_packet_payload_expected_bytes") != "176" ||
                frame_field_value(frame_parse, "ts_first_packet_payload_visible_bytes") != "176" ||
                frame_field_value(frame_parse, "ts_first_packet_payload_remaining_bytes") != "0" ||
                frame_field_value(frame_parse, "ts_first_packet_payload_entry_status") != "complete_payload_visible" ||
                frame_field_value(frame_parse, "ts_first_packet_scrambling_state") != "not_scrambled" ||
                frame_field_value(frame_parse, "ts_packet_route_key") != "PID_256_CC_0" ||
                frame_field_value(frame_parse, "ts_payload_route_key") != "PID_256_CC_0_PAYLOAD" ||
                !has_frame_field(frame_parse, "ts_first_packet_payload_preview_hex") ||
                frame_field_value(frame_parse, "deep_decode_stage") != "mpeg_ts_packet_header_parsed") {
                std::cerr << "Smoke test failed: DVB parser did not expose TS adaptation/PCR fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 1, 0, 0};
            append_bits(
                bits,
                build_dvb_bbheader_bits(
                    3,
                    0,
                    0,
                    0,
                    0,
                    1,
                    0,
                    1504,
                    1504,
                    0x47,
                    0));
            append_byte_bits(bits, 0x47);
            append_byte_bits(bits, 0x40);
            append_byte_bits(bits, 0x11);
            append_byte_bits(bits, 0x10);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x42);
            append_byte_bits(bits, 0xF0);
            append_byte_bits(bits, 0x1D);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x01);
            append_byte_bits(bits, 0xC1);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x01);
            append_byte_bits(bits, 0xFF);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x01);
            append_byte_bits(bits, 0xFF);
            append_byte_bits(bits, 0x80);
            append_byte_bits(bits, 0x0C);
            append_byte_bits(bits, 0x48);
            append_byte_bits(bits, 0x0A);
            append_byte_bits(bits, 0x01);
            append_byte_bits(bits, 0x03);
            append_byte_bits(bits, 'O');
            append_byte_bits(bits, 'P');
            append_byte_bits(bits, 'S');
            append_byte_bits(bits, 0x04);
            append_byte_bits(bits, 'N');
            append_byte_bits(bits, 'E');
            append_byte_bits(bits, 'W');
            append_byte_bits(bits, 'S');
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x00);
            append_byte_bits(bits, 0x00);
            for (int fill = 0; fill < 151; ++fill) {
                append_byte_bits(bits, 0xFF);
            }
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                512);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::DVBS2BasebandFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match DVB SDT BBHEADER.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "mpeg_table_name") != "SDT_actual" ||
                frame_field_value(frame_parse, "mpeg_table_entry_status") != "table_section_terminal_visible" ||
                frame_field_value(frame_parse, "sdt_route_key") != "SDT_TS_1_SEC_0" ||
                frame_field_value(frame_parse, "sdt_transport_stream_id") != "1" ||
                frame_field_value(frame_parse, "sdt_service_id_0") != "1" ||
                frame_field_value(frame_parse, "sdt_service_type_name_0") != "digital_television" ||
                frame_field_value(frame_parse, "sdt_service_provider_name_0") != "OPS" ||
                frame_field_value(frame_parse, "sdt_service_name_0") != "NEWS" ||
                !has_frame_field(frame_parse, "mpeg_section_key") ||
                !has_frame_field(frame_parse, "mpeg_section_crc_visible") ||
                frame_field_value(frame_parse, "deep_decode_stage") != "mpeg_sdt_section_parsed") {
                std::cerr << "Smoke test failed: DVB parser did not expose SDT service-description fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 1, 1, 0, 1};
            append_bits(bits, bits_from_u32(0x1ACFFC1D, 32));
            std::vector<int> ccsds_header;
            append_bits(ccsds_header, bits_from_u32(0, 2));    // version
            append_bits(ccsds_header, bits_from_u32(42, 10));   // spacecraft_id
            append_bits(ccsds_header, bits_from_u32(2, 3));     // vcid
            append_bits(ccsds_header, bits_from_u32(1, 1));     // ocf_flag
            append_bits(ccsds_header, bits_from_u32(5, 8));     // master_count
            append_bits(ccsds_header, bits_from_u32(7, 8));     // virtual_count
            append_bits(ccsds_header, bits_from_u32(1, 1));     // secondary_header_flag
            append_bits(ccsds_header, bits_from_u32(1, 1));     // sync_flag
            append_bits(ccsds_header, bits_from_u32(0, 1));     // packet_order_flag
            append_bits(ccsds_header, bits_from_u32(1, 2));     // segment_length_id
            const unsigned first_header_pointer = 2U;
            append_bits(ccsds_header, bits_from_u32(first_header_pointer, 11));
            append_bits(ccsds_header, std::vector<int>(first_header_pointer * 8, 0));
            append_bits(ccsds_header, bits_from_u32(1, 3));     // packet_version
            append_bits(ccsds_header, bits_from_u32(0, 1));     // packet_type
            append_bits(ccsds_header, bits_from_u32(1, 1));     // secondary header flag
            append_bits(ccsds_header, bits_from_u32(291, 11));  // apid
            append_bits(ccsds_header, bits_from_u32(3, 2));     // sequence_flags
            append_bits(ccsds_header, bits_from_u32(500, 14));  // sequence_count
            append_bits(ccsds_header, bits_from_u32(256, 16));  // packet_length
            append_bits(bits, ccsds_header);
            bits.insert(bits.end(), 192, 0);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::CCSDSTransferFrame,
                vsat::FrameSyncStrategyType::ASMCorrelation,
                256);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 5 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::CCSDSTransferFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match CCSDS ASM.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::CCSDSTransferFrame ||
                !has_frame_field(frame_parse, "spacecraft_id") ||
                !has_frame_field(frame_parse, "virtual_channel_id")) {
                std::cerr << "Smoke test failed: frame parser did not parse CCSDS primary header fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "packet_header_status") ||
                frame_field_value(frame_parse, "packet_apid") != "291" ||
                frame_field_value(frame_parse, "packet_sequence_count") != "500" ||
                frame_field_value(frame_parse, "packet_segment_role") != "unsegmented_packet" ||
                frame_field_value(frame_parse, "packet_fragment_class") != "single_packet_fragment" ||
                frame_field_value(frame_parse, "packet_reassembly_state") != "single_packet_fragment_visible" ||
                frame_field_value(frame_parse, "packet_sequence_key") != "SC42_VC2_APID291_SEQ500" ||
                frame_field_value(frame_parse, "packet_segment_route_key") != "SC42_VC2_APID291_SEQ500_SEG_unsegmented_packet" ||
                frame_field_value(frame_parse, "packet_reassembly_route_key") != "SC42_VC2_APID291_SEQ500_REASM" ||
                frame_field_value(frame_parse, "packet_body_declared_octets") != "257" ||
                frame_field_value(frame_parse, "packet_body_visible_octets") != "24" ||
                frame_field_value(frame_parse, "packet_body_remaining_octets") != "233" ||
                frame_field_value(frame_parse, "packet_body_entry_status") != "packet_body_fragment_entry" ||
                frame_field_value(frame_parse, "packet_payload_entry_status") != "packet_payload_fragment_visible" ||
                frame_field_value(frame_parse, "packet_body_route_key") != "SC42_VC2_APID291_SEQ500" ||
                frame_field_value(frame_parse, "packet_payload_route_key") != "SC42_VC2_APID291_SEQ500_BODY" ||
                frame_field_value(frame_parse, "transfer_frame_key") != "SC42_VC2_MC5_VCFC7" ||
                !has_frame_field(frame_parse, "packet_length_field") ||
                !has_frame_field(frame_parse, "packet_service_hint") ||
                !has_frame_field(frame_parse, "packet_data_field_visible_octets") ||
                frame_field_value(frame_parse, "packet_secondary_header_entry_status") != "secondary_header_visible" ||
                !has_frame_field(frame_parse, "packet_secondary_header_visible_octets") ||
                frame_field_value(frame_parse, "packet_user_data_visible_octets") != "22" ||
                frame_field_value(frame_parse, "packet_user_data_entry_status") != "user_data_fragment_visible" ||
                !has_frame_field(frame_parse, "packet_user_data_visible_octets") ||
                !has_frame_field(frame_parse, "packet_header_offset_bits") ||
                !has_frame_field(frame_parse, "packet_header_preview_hex") ||
                !has_frame_field(frame_parse, "packet_body_preview_hex") ||
                !has_frame_field(frame_parse, "space_packet_secondary_header_preview_hex") ||
                !has_frame_field(frame_parse, "space_packet_user_data_preview_hex") ||
                !has_frame_field(frame_parse, "packet_truncation_status") ||
                !has_frame_field(frame_parse, "space_packet_route_key") ||
                !has_frame_field(frame_parse, "deep_decode_stage")) {
                std::cerr << "Smoke test failed: CCSDS parser did not expose packet-header/payload-zone fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {1, 0, 1};
            append_bits(bits, bits_from_u32(0x1ACFFC1D, 32));
            std::vector<int> aos_header;
            append_bits(aos_header, bits_from_u32(1, 2));         // version
            append_bits(aos_header, bits_from_u32(0xAB, 8));      // scid low
            append_bits(aos_header, bits_from_u32(7, 6));         // vcid
            append_bits(aos_header, bits_from_u32(0x123456, 24)); // vc frame count
            append_bits(aos_header, bits_from_u32(1, 1));         // replay flag
            append_bits(aos_header, bits_from_u32(1, 1));         // vcfc cycle use
            append_bits(aos_header, bits_from_u32(1, 2));         // scid extension
            append_bits(aos_header, bits_from_u32(9, 4));         // vcfc cycle
            append_bits(bits, aos_header);
            append_byte_bits(bits, 0x12);
            append_byte_bits(bits, 0x34);
            append_byte_bits(bits, 0x56);
            append_byte_bits(bits, 0x78);
            bits.insert(bits.end(), 64, 0);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::CCSDSTransferFrame,
                vsat::FrameSyncStrategyType::ASMCorrelation,
                256);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::CCSDSTransferFrame) {
                std::cerr << "Smoke test failed: frame synchronizer did not match CCSDS AOS ASM.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_field_value(frame_parse, "transfer_frame_version") != "1" ||
                frame_field_value(frame_parse, "spacecraft_id") != "427" ||
                frame_field_value(frame_parse, "virtual_channel_id") != "7" ||
                frame_field_value(frame_parse, "aos_virtual_channel_frame_count") != "1193046" ||
                frame_field_value(frame_parse, "aos_replay_flag") != "yes" ||
                frame_field_value(frame_parse, "aos_vc_frame_count_cycle_use_flag") != "yes" ||
                frame_field_value(frame_parse, "aos_vc_frame_count_cycle") != "9" ||
                frame_field_value(frame_parse, "aos_signaling_field_hex") != "0xD9" ||
                frame_field_value(frame_parse, "aos_route_key") != "SC427_VC7_AOSVCFC_1193046" ||
                frame_field_value(frame_parse, "aos_channel_key") != "SC427_VC7" ||
                frame_field_value(frame_parse, "aos_data_route_key") != "SC427_VC7_AOSVCFC_1193046_DATA" ||
                frame_field_value(frame_parse, "aos_data_word0_hex") != "0x1234" ||
                frame_field_value(frame_parse, "aos_data_visible_word_count") != "6" ||
                frame_field_value(frame_parse, "aos_data_entry_status") != "aos_data_words_visible" ||
                frame_field_value(frame_parse, "aos_payload_entry_status") != "aos_payload_words_visible" ||
                !has_frame_field(frame_parse, "data_field_preview_hex") ||
                frame_field_value(frame_parse, "deep_decode_stage") != "aos_transfer_frame_header_parsed") {
                std::cerr << "Smoke test failed: CCSDS parser did not expose AOS transfer-frame fields.\n";
                return 1;
            }
        }

        {
            std::vector<int> bits = {0, 0};
            append_bits(bits, alternating_bits(16, 1));
            append_bits(bits, bits_from_u32(0x1ACF, 16));
            bits.insert(bits.end(), 64, 1);
            const auto report = make_frame_sync_target(
                bits,
                vsat::DecodePathType::TTandCBurst,
                vsat::FrameSyncStrategyType::ASMCorrelation,
                128);
            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().bit_offset != 2 ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::TTandCBurst) {
                std::cerr << "Smoke test failed: frame synchronizer did not match TT&C burst sync.\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::TTandCBurst ||
                !has_frame_field(frame_parse, "command_word")) {
                std::cerr << "Smoke test failed: frame parser did not parse TT&C burst header fields.\n";
                return 1;
            }
            if (!has_frame_field(frame_parse, "command_group") ||
                !has_frame_field(frame_parse, "command_id") ||
                !has_frame_field(frame_parse, "sequence_group") ||
                !has_frame_field(frame_parse, "sequence_index") ||
                !has_frame_field(frame_parse, "service_class") ||
                !has_frame_field(frame_parse, "extension_word") ||
                !has_frame_field(frame_parse, "payload_fragment_preview_hex") ||
                !has_frame_field(frame_parse, "deep_decode_stage")) {
                std::cerr << "Smoke test failed: TT&C parser did not expose L4 command decomposition.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.parameters.center_frequency_hz = 1575.42e6;
            report.parameters.bandwidth_hz = 2.0e6;
            report.constellation_features.frequency_offset_hz = -1250.0;
            report.constellation_features.frequency_coherence = 0.88;
            report.iq_capture.sample_rate_hz = 4.0e6;
            report.iq_capture.samples.assign(256, std::complex<float>(1.0f, 0.0f));
            report.protocol.success = true;
            report.protocol.handoff.valid = true;
            append_bits(report.protocol.handoff.hard_bits, bits_from_u32(0x8BU << 22U, 30));
            append_bits(report.protocol.handoff.hard_bits, bits_from_u32((12345U << 13U) | (1U << 12U) | (3U << 8U), 30));
            report.protocol.handoff.hard_bits.insert(report.protocol.handoff.hard_bits.end(), 240, 0);
            report.protocol.handoff.bit_count = report.protocol.handoff.hard_bits.size();
            report.protocol.signal_matches.push_back(
                {"GNSS_GPS_L1_Galileo_E1", "L1", vsat::ProtocolFamily::NavigationSpreadSpectrum, 0.0, 0.0, 0.92, "BPSK_spread", "RHCP", "navigation", ""});
            report.protocol.recommended_signal_match_index = 0;
            report.frame_sync.ready_for_decode = true;
            report.frame_sync.recommended_match_index = 0;
            report.frame_sync.matches.push_back(
                {vsat::DecodePathType::NavigationSpreadAcquisition,
                 vsat::FrameSyncStrategyType::CodePhaseSearch,
                 true,
                 0.90,
                 0,
                 0,
                 0,
                 report.protocol.handoff.bit_count,
                 0,
                 0,
                 "GNSS_NAV_WORD",
                 "coarse_prn_candidate=G08, secondary_prn_candidate=G10, carrier_doppler_estimate_hz=-1250.0, code_phase_estimate_chips=512.25, code_phase_residual_chips=0.25, carrier_lock_state=carrier_lock_ready, code_lock_state=code_lock_ready, nav_bit_edge_state=bit_edge_locked, pseudorange_state=pseudorange_ready, nav_data_state=nav_word_sync_ready, tracking_loop_bandwidth_hz=15.0, capture_result_state=coarse_capture_ready, tracking_handoff_state=tracking_handoff_ready, acquisition_quality=0.9200, prn_search_set=G01-G32, prn_candidate_count=32",
                 0,
                 report.protocol.handoff.bit_count,
                 true,
                 1.0,
                 "Navigation_Acquisition_IQ_and_Bits_tracking_ready"});

            const auto frame_parse = frame_parser.parse(report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::NavigationSpreadAcquisition ||
                frame_field_value(frame_parse, "gps_lnav_preamble_valid") != "yes" ||
                frame_field_value(frame_parse, "gps_lnav_subframe_id") != "3" ||
                frame_field_value(frame_parse, "gps_lnav_subframe_name") != "Ephemeris_2" ||
                frame_field_value(frame_parse, "gps_lnav_time_of_week_s") != "74070" ||
                frame_field_value(frame_parse, "gps_lnav_how_state") != "how_word_locked" ||
                frame_field_value(frame_parse, "gps_lnav_words_visible") != "10" ||
                !has_frame_field(frame_parse, "coarse_pseudorange_m") ||
                !has_frame_field(frame_parse, "carrier_range_rate_mps") ||
                !has_frame_field(frame_parse, "gps_lnav_word3_hex") ||
                !has_frame_field(frame_parse, "gps_lnav_word4_hex") ||
                !has_frame_field(frame_parse, "gps_lnav_word6_hex") ||
                !has_frame_field(frame_parse, "gps_lnav_word10_hex") ||
                frame_field_value(frame_parse, "gps_ephemeris_block") != "subframe3_orbit_plane" ||
                !has_frame_field(frame_parse, "gps_omega_dot_raw_candidate") ||
                !has_frame_field(frame_parse, "gps_idot_raw_candidate") ||
                !has_frame_field(frame_parse, "gps_cic_rad") ||
                !has_frame_field(frame_parse, "gps_omega0_rad") ||
                !has_frame_field(frame_parse, "gps_i0_rad") ||
                !has_frame_field(frame_parse, "gps_omega_dot_rad_s") ||
                !has_frame_field(frame_parse, "gps_lnav_subframe_payload_hex") ||
                frame_field_value(frame_parse, "nav_word_alignment_state") != "gps_lnav_preamble_locked") {
                std::cerr << "Smoke test failed: GNSS parser did not expose GPS LNAV word fields.\n";
                return 1;
            }
        }

        {
            std::vector<std::complex<float>> ofdm_samples;
            const std::vector<std::complex<float>> payload = {
                {1.0f, 0.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}, {0.0f, -1.0f},
                {0.5f, 0.5f}, {-0.5f, 0.5f}, {0.5f, -0.5f}, {-0.5f, -0.5f},
            };
            ofdm_samples.push_back({0.2f, -0.1f});
            ofdm_samples.push_back({-0.1f, 0.1f});
            ofdm_samples.push_back(payload[6]);
            ofdm_samples.push_back(payload[7]);
            ofdm_samples.insert(ofdm_samples.end(), payload.begin(), payload.end());
            ofdm_samples.push_back(payload[6]);
            ofdm_samples.push_back(payload[7]);
            ofdm_samples.insert(ofdm_samples.end(), payload.begin(), payload.end());

            vsat::TargetReport report;
            report.protocol.success = true;
            report.protocol.handoff.valid = true;
            report.iq_capture.samples = ofdm_samples;
            vsat::DecodePlan plan;
            plan.path = vsat::DecodePathType::OFDMBroadbandGrid;
            plan.frame_sync_strategy = vsat::FrameSyncStrategyType::CyclicPrefixCorrelation;
            plan.confidence = 0.80;
            plan.minimum_payload_bits = 512;
            report.protocol.decode_plans.push_back(plan);
            report.protocol.recommended_decode_plan_index = 0;

            const auto frame_sync = synchronizer.synchronize(report);
            if (!frame_sync.ready_for_decode ||
                frame_sync.matches.empty() ||
                frame_sync.matches.front().decode_path != vsat::DecodePathType::OFDMBroadbandGrid ||
                frame_sync.matches.front().sample_offset != 2 ||
                frame_sync.matches.front().estimated_symbol_span_samples != 10) {
                std::cerr << "Smoke test failed: frame synchronizer did not detect OFDM cyclic prefix"
                          << " (ready=" << frame_sync.ready_for_decode
                          << ", matches=" << frame_sync.matches.size();
                if (!frame_sync.matches.empty()) {
                    std::cerr << ", path=" << vsat::to_string(frame_sync.matches.front().decode_path)
                              << ", sample_offset=" << frame_sync.matches.front().sample_offset
                              << ", symbol_span_samples=" << frame_sync.matches.front().estimated_symbol_span_samples
                              << ", confidence=" << frame_sync.matches.front().confidence;
                }
                std::cerr << ").\n";
                return 1;
            }
            auto parsed_report = report;
            parsed_report.frame_sync = frame_sync;
            const auto frame_parse = frame_parser.parse(parsed_report);
            if (!frame_parse.success ||
                frame_parse.path != vsat::DecodePathType::OFDMBroadbandGrid ||
                !has_frame_field(frame_parse, "ofdm_symbol_start_sample") ||
                !has_frame_field(frame_parse, "estimated_symbol_span_samples") ||
                !has_frame_field(frame_parse, "grid_entry_hint") ||
                !has_frame_field(frame_parse, "provider_hint") ||
                !has_frame_field(frame_parse, "frame_entry_readiness") ||
                !has_frame_field(frame_parse, "payload_window_bits") ||
                !has_frame_field(frame_parse, "matched_pattern")) {
                std::cerr << "Smoke test failed: frame parser did not expose OFDM grid fields.\n";
                return 1;
            }
        }
    }

    {
        vsat::ResultSorter sorter;

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.90;
            report.demodulation.quality_score = 0.86;
            report.protocol.success = true;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.protocol.protocol_name = "DVB-S2_candidate";
            report.protocol.confidence = 0.88;
            report.protocol.recommended_signal_match_index = 0;
            report.protocol.signal_matches.push_back(vsat::SignalCatalogMatch{
                "QO100_Wideband_DVBS2", "Ku", vsat::ProtocolFamily::DVBS2, 0.0, 0.0, 0.91, "", "", "", ""});
            report.frame_sync.ready_for_decode = true;
            report.frame_sync.recommended_match_index = 0;
            report.frame_sync.matches.push_back(vsat::FrameSyncMatch{
                vsat::DecodePathType::DVBS2BasebandFrame,
                vsat::FrameSyncStrategyType::BBHeaderSearch,
                true,
                0.89,
                0,
                0,
                80,
                4096,
                0,
                0,
                "DVB_BBHEADER_CRC8",
                ""});
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "transport_stream", 0.96});
            report.frame_parse.fields.push_back({"dfl_bits", "4096", 0.92});
            report.frame_parse.fields.push_back({"payload_next_stage", "MPEG_TS_packet_deframe", 0.84});
            report.frame_parse.fields.push_back({"ts_sync_lock", "ts_sync_locked", 0.82});
            report.frame_parse.fields.push_back({"payload_fragment_status", "partial_data_field_visible", 0.80});
            report.frame_parse.fields.push_back({"bbheader_crc_valid", "yes", 0.98});
            report.frame_parse.fields.push_back({"deep_decode_stage", "mpeg_pat_section_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_psi_si", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "mpeg_ts_service_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !sorted.public_standard ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.signal_system != "QO100_Wideband_DVBS2" ||
                sorted.primary_label.find("DVB_") == std::string::npos ||
                sorted.primary_label.find("MPEG_TS_packet_deframe") == std::string::npos ||
                sorted.note.find("DVB BBHEADER context") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not classify parsed DVB target correctly.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.82;
            report.demodulation.quality_score = 0.79;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AISGMSK;
            report.frame_parse.fields.push_back({"message_profile", "Static_and_Voyage_Data", 0.84});
            report.frame_parse.fields.push_back({"message_type", "5", 0.92});
            report.frame_parse.fields.push_back({"mmsi", "412345678", 0.90});
            report.frame_parse.fields.push_back({"vessel_name", "TEST VESSEL", 0.84});
            report.frame_parse.fields.push_back({"call_sign", "BXT1234", 0.84});
            report.frame_parse.fields.push_back({"destination", "SHANGHAI", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ais_static_voyage_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ais_static_and_voyage_message", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ais_vessel_registry_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.primary_label.find("TEST_VESSEL") == std::string::npos ||
                sorted.note.find("AIS context") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not emit enriched AIS label/rationale.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.84;
            report.demodulation.quality_score = 0.81;
            report.protocol.family = vsat::ProtocolFamily::CCSDS;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::CCSDSTransferFrame;
            report.frame_parse.fields.push_back({"transfer_frame_profile", "TM_TransferFrame", 0.86});
            report.frame_parse.fields.push_back({"spacecraft_id", "42", 0.90});
            report.frame_parse.fields.push_back({"virtual_channel_id", "2", 0.90});
            report.frame_parse.fields.push_back({"packet_apid", "291", 0.82});
            report.frame_parse.fields.push_back({"packet_type_hint", "telemetry_or_space_packet", 0.78});
            report.frame_parse.fields.push_back({"packet_sequence_count", "500", 0.80});
            report.frame_parse.fields.push_back({"packet_zone_status", "packet_body_visible", 0.80});
            report.frame_parse.fields.push_back({"payload_framing_hint", "segmented_packet_zone", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ccsds_space_packet_body_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ccsds_space_packet_zone", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ccsds_space_packet_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.primary_label.find("APID291") == std::string::npos ||
                sorted.note.find("CCSDS context") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not emit enriched CCSDS label/rationale.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.60;
            report.demodulation.quality_score = 0.42;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::COSPASSARSATBurst;
            report.frame_parse.fields.push_back({"burst_payload_bits_available", "112", 0.88});
            report.frame_parse.fields.push_back({"burst_fragment_hex", "0xDEADBEEF", 0.84});
            report.frame_parse.fields.push_back({"burst_tail_fragment_hex", "0xBEEF", 0.78});
            report.frame_parse.fields.push_back({"sync_marker_pattern", "COSPAS_FLAG", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_stage", "cospas_burst_fragment_parsed", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_scope", "cospas_beacon_burst", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_contract", "cospas_beacon_payload_router_ready", 0.74});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.82});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.primary_label.find("COSPAS_") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not label COSPAS bursts with L4 context.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.72;
            report.demodulation.quality_score = 0.66;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::TTandCBurst;
            report.frame_parse.fields.push_back({"command_word", "0xA5C3", 0.86});
            report.frame_parse.fields.push_back({"sequence_counter", "14", 0.82});
            report.frame_parse.fields.push_back({"command_group", "10", 0.76});
            report.frame_parse.fields.push_back({"command_id", "300", 0.74});
            report.frame_parse.fields.push_back({"sequence_group", "3", 0.72});
            report.frame_parse.fields.push_back({"sequence_index", "2", 0.72});
            report.frame_parse.fields.push_back({"service_class", "1", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ttc_extension_fragment_parsed", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ttc_command_burst", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ttc_service_router_ready", 0.74});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.82});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.primary_label.find("TTC_CMD_") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not elevate TT&C to deep context.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.30;
            report.demodulation.quality_score = 0.25;

            const auto sorted = sorter.classify(report);
            if (sorted.bucket != vsat::SortBucketType::CarrierOnly ||
                sorted.parse_stage != "CarrierOnly") {
                std::cerr << "Smoke test failed: result sorter did not classify carrier-only target correctly.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.74;
            report.demodulation.quality_score = 0.78;
            report.protocol.family = vsat::ProtocolFamily::NavigationSpreadSpectrum;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::NavigationSpreadAcquisition;
            report.frame_parse.fields.push_back({"navigation_constellation", "GPS_Galileo", 0.80});
            report.frame_parse.fields.push_back({"navigation_band", "L1_E1_B1", 0.78});
            report.frame_parse.fields.push_back({"top_prn_candidate", "gps_prn_7", 0.74});
            report.frame_parse.fields.push_back({"acquisition_state", "code_phase_ready", 0.84});
            report.frame_parse.fields.push_back({"capture_result_state", "coarse_capture_ready", 0.80});
            report.frame_parse.fields.push_back({"tracking_handoff_state", "tracking_handoff_ready", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_stage", "gnss_observables_ready", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "gnss_tracking_observables", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "gnss_observables_and_navbit_handoff", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Deep"}) ||
                sorted.primary_label.find("NAV_") == std::string::npos ||
                sorted.primary_label.find("gps_prn_7") == std::string::npos ||
                sorted.decode_path.find("Navigation_SpreadAcquisition") == std::string::npos ||
                sorted.note.find("Navigation context") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not emit enriched navigation label/path.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.76;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::OFDMBroadband;
            report.protocol.parsed_fields.push_back({"decoder_plugin_family", "ofdm_broadband", 0.68});
            report.protocol.parsed_fields.push_back({"decoder_plugin_key", "ofdm.Starlink.Ka.signaling", 0.68});
            report.protocol.parsed_fields.push_back({"decoder_plugin_stage", "grid_locked_signaling_extract", 0.66});
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::OFDMBroadbandGrid;
            report.frame_parse.fields.push_back({"ofdm_network_hint", "Starlink", 0.82});
            report.frame_parse.fields.push_back({"ofdm_catalog_band_family", "Ka", 0.78});
            report.frame_parse.fields.push_back({"grid_entry_hint", "wide_symbol_grid", 0.76});
            report.frame_parse.fields.push_back({"frame_entry_readiness", "ready_for_frame_entry", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ofdm_signaling_fragment_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ofdm_broadband_signaling", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ofdm_superframe_and_plugin_router", 0.76});
            report.frame_parse.fields.push_back({"plugin_decode_ready", "yes", 0.80});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.82});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Plugin", "Deep"}) ||
                sorted.primary_label.find("OFDM_") == std::string::npos ||
                sorted.decode_path.find("OFDM_BroadbandGrid") == std::string::npos ||
                sorted.note.find("OFDM broadband context") == std::string::npos ||
                sorted.note.find("Plugin handoff") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not emit enriched OFDM label/path.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.68;
            report.demodulation.quality_score = 0.61;
            report.protocol.success = true;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.protocol.confidence = 0.74;
            report.protocol.parsed_fields.push_back({"decoder_plugin_family", "generic_satcom", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_key", "generic_satcom.custom_payload", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_stage", "protocol_identified_plugin_entry", 0.52});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::ProtocolMatched ||
                !parse_stage_contains_any(sorted, {"Plugin"}) ||
                sorted.note.find("Plugin handoff") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not surface protocol-level plugin entry.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.64;
            report.demodulation.quality_score = 0.58;
            report.protocol.family = vsat::ProtocolFamily::AnalogTransponder;
            report.protocol.parsed_fields.push_back({"decoder_plugin_family", "analog_transponder", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_key", "analog_transponder.audio_monitor", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_stage", "analog_monitor_entry", 0.52});
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AnalogNarrowbandMonitor;
            report.frame_parse.fields.push_back({"monitor_state", "carrier_locked", 0.84});
            report.frame_parse.fields.push_back({"tone_search_profile", "analog_audio_scan", 0.76});
            report.frame_parse.fields.push_back({"monitor_fragment_hex", "0xBEEF", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "analog_monitor_fragment_parsed", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_scope", "analog_subcarrier_monitor", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_contract", "analog_audio_video_plugin_handoff", 0.74});
            report.frame_parse.fields.push_back({"plugin_decode_ready", "yes", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.80});

            const auto sorted = sorter.classify(report);
            if (!sorted.success ||
                sorted.bucket != vsat::SortBucketType::DeepDecoded ||
                !parse_stage_contains_any(sorted, {"parsed", "ready", "Plugin", "Deep"}) ||
                sorted.primary_label.find("ANALOG_") == std::string::npos ||
                sorted.note.find("Plugin handoff") == std::string::npos) {
                std::cerr << "Smoke test failed: result sorter did not surface analog monitor deep stage.\n";
                return 1;
            }
        }
    }

    {
        vsat::ResultSorter sorter;
        vsat::FinalDecoder final_decoder;
        vsat::PluginRuntime plugin_runtime;

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.84;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AISGMSK;
            report.frame_parse.fields.push_back({"message_type", "5", 0.92});
            report.frame_parse.fields.push_back({"message_profile", "Static_and_Voyage_Data", 0.84});
            report.frame_parse.fields.push_back({"mmsi", "412345678", 0.90});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ais_static_voyage_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ais_static_and_voyage_message", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ais_vessel_registry_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "AIS_Message" ||
                final_decode.route_key.find("MMSI_412345678") == std::string::npos ||
                !has_final_field(final_decode, "message_type") ||
                final_field_value(final_decode, "deep_decode_stage") != "ais_static_voyage_parsed") {
                std::cerr << "Smoke test failed: final decoder did not materialize AIS deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.83;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AISGMSK;
            report.frame_parse.fields.push_back({"message_profile", "Base_Station_Report", 0.84});
            report.frame_parse.fields.push_back({"message_type", "4", 0.92});
            report.frame_parse.fields.push_back({"mmsi", "123456789", 0.90});
            report.frame_parse.fields.push_back({"base_station_report_kind", "base_station_report", 0.82});
            report.frame_parse.fields.push_back({"station_type", "BaseStation_UTCReport", 0.84});
            report.frame_parse.fields.push_back({"utc_year", "2026", 0.82});
            report.frame_parse.fields.push_back({"utc_month", "4", 0.80});
            report.frame_parse.fields.push_back({"utc_day", "6", 0.80});
            report.frame_parse.fields.push_back({"utc_hour", "13", 0.80});
            report.frame_parse.fields.push_back({"utc_minute", "45", 0.80});
            report.frame_parse.fields.push_back({"utc_second", "27", 0.80});
            report.frame_parse.fields.push_back({"utc_datetime_status", "utc_datetime_visible", 0.78});
            report.frame_parse.fields.push_back({"utc_datetime_ready", "yes", 0.78});
            report.frame_parse.fields.push_back({"position_accuracy", "1", 0.80});
            report.frame_parse.fields.push_back({"longitude_deg", "123.020000", 0.82});
            report.frame_parse.fields.push_back({"latitude_deg", "37.460000", 0.82});
            report.frame_parse.fields.push_back({"position_tuple_ready", "yes", 0.80});
            report.frame_parse.fields.push_back({"epfd_type", "1", 0.76});
            report.frame_parse.fields.push_back({"epfd_type_hint", "GPS", 0.74});
            report.frame_parse.fields.push_back({"raim_flag", "1", 0.72});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ais_base_station_report_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ais_base_station_time_position_message", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ais_base_station_time_position_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.86});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "AIS_Message" ||
                final_decode.route_key != "MMSI_123456789_MSG_4" ||
                final_field_value(final_decode, "base_station_report_kind") != "base_station_report" ||
                final_field_value(final_decode, "station_type") != "BaseStation_UTCReport" ||
                final_field_value(final_decode, "utc_year") != "2026" ||
                final_field_value(final_decode, "utc_minute") != "45" ||
                final_field_value(final_decode, "utc_datetime_ready") != "yes" ||
                final_field_value(final_decode, "epfd_type_hint") != "GPS" ||
                final_field_value(final_decode, "final_terminal_reason") != "ais_base_station_time_position_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize AIS base-station result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.82;
            report.demodulation.quality_score = 0.78;
            report.protocol.family = vsat::ProtocolFamily::CCSDS;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::CCSDSTransferFrame;
            report.frame_parse.fields.push_back({"spacecraft_id", "77", 0.82});
            report.frame_parse.fields.push_back({"virtual_channel_id", "1", 0.80});
            report.frame_parse.fields.push_back({"space_packet_route_key", "SC77_VC1_APID2047", 0.86});
            report.frame_parse.fields.push_back({"transfer_frame_profile", "TM_SpaceDataLink", 0.84});
            report.frame_parse.fields.push_back({"packet_apid", "2047", 0.82});
            report.frame_parse.fields.push_back({"packet_segment_role", "unsegmented_packet", 0.76});
            report.frame_parse.fields.push_back({"packet_sequence_count", "42", 0.80});
            report.frame_parse.fields.push_back({"packet_sequence_key", "SC77_VC1_APID2047_SEQ42", 0.78});
            report.frame_parse.fields.push_back({"packet_body_declared_octets", "8", 0.74});
            report.frame_parse.fields.push_back({"packet_body_visible_octets", "8", 0.74});
            report.frame_parse.fields.push_back({"packet_body_remaining_octets", "0", 0.72});
            report.frame_parse.fields.push_back({"packet_body_entry_status", "packet_body_complete_entry", 0.74});
            report.frame_parse.fields.push_back({"packet_body_route_key", "SC77_VC1_APID2047_SEQ42", 0.72});
            report.frame_parse.fields.push_back({"packet_payload_entry_status", "packet_payload_complete_visible", 0.72});
            report.frame_parse.fields.push_back({"packet_payload_route_key", "SC77_VC1_APID2047_SEQ42_BODY", 0.70});
            report.frame_parse.fields.push_back({"transfer_frame_key", "SC77_VC1_MC0_VCFC0", 0.70});
            report.frame_parse.fields.push_back({"packet_service_hint", "telemetry_secondary_header_packet", 0.76});
            report.frame_parse.fields.push_back({"packet_data_field_visible_octets", "8", 0.74});
            report.frame_parse.fields.push_back({"packet_secondary_header_entry_status", "secondary_header_visible", 0.68});
            report.frame_parse.fields.push_back({"packet_secondary_header_visible_octets", "2", 0.72});
            report.frame_parse.fields.push_back({"packet_user_data_entry_status", "user_data_complete_visible", 0.68});
            report.frame_parse.fields.push_back({"packet_user_data_visible_octets", "6", 0.72});
            report.frame_parse.fields.push_back({"packet_body_preview_hex", "0xDEADBEEF", 0.76});
            report.frame_parse.fields.push_back({"space_packet_secondary_header_preview_hex", "0x1122", 0.74});
            report.frame_parse.fields.push_back({"space_packet_user_data_preview_hex", "0x334455", 0.72});
            report.frame_parse.fields.push_back({"packet_header_preview_hex", "0xAA55", 0.74});
            report.frame_parse.fields.push_back({"ocf_trailer_preview_hex", "0xBEEF", 0.70});
            report.frame_parse.fields.push_back({"ocf_word_hex", "0xC5ABCDEF", 0.68});
            report.frame_parse.fields.push_back({"ocf_control_type", "3", 0.66});
            report.frame_parse.fields.push_back({"ocf_vcid_candidate", "5", 0.66});
            report.frame_parse.fields.push_back({"ocf_report_payload_hex", "0xABCDEF", 0.64});
            report.frame_parse.fields.push_back({"ocf_route_key", "OCF_T3_VC5", 0.62});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ccsds_space_packet_body_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "space_packet_payload_zone", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ccsds_packet_body_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "CCSDS_SpacePacket" ||
                final_decode.route_key != "SC77_VC1_APID2047" ||
                final_field_value(final_decode, "packet_apid") != "2047" ||
                final_field_value(final_decode, "packet_segment_role") != "unsegmented_packet" ||
                final_field_value(final_decode, "packet_sequence_key") != "SC77_VC1_APID2047_SEQ42" ||
                final_field_value(final_decode, "packet_body_declared_octets") != "8" ||
                final_field_value(final_decode, "packet_body_visible_octets") != "8" ||
                final_field_value(final_decode, "packet_body_remaining_octets") != "0" ||
                final_field_value(final_decode, "packet_body_entry_status") != "packet_body_complete_entry" ||
                final_field_value(final_decode, "packet_body_route_key") != "SC77_VC1_APID2047_SEQ42" ||
                final_field_value(final_decode, "packet_payload_entry_status") != "packet_payload_complete_visible" ||
                final_field_value(final_decode, "packet_payload_route_key") != "SC77_VC1_APID2047_SEQ42_BODY" ||
                final_field_value(final_decode, "transfer_frame_key") != "SC77_VC1_MC0_VCFC0" ||
                final_field_value(final_decode, "packet_service_hint") != "telemetry_secondary_header_packet" ||
                final_field_value(final_decode, "packet_secondary_header_entry_status") != "secondary_header_visible" ||
                final_field_value(final_decode, "space_packet_secondary_header_preview_hex") != "0x1122" ||
                final_field_value(final_decode, "packet_user_data_entry_status") != "user_data_complete_visible" ||
                final_field_value(final_decode, "packet_header_preview_hex") != "0xAA55" ||
                final_field_value(final_decode, "packet_body_preview_hex") != "0xDEADBEEF" ||
                final_field_value(final_decode, "ocf_trailer_preview_hex") != "0xBEEF" ||
                final_field_value(final_decode, "ocf_word_hex") != "0xC5ABCDEF" ||
                final_field_value(final_decode, "ocf_report_payload_hex") != "0xABCDEF" ||
                final_field_value(final_decode, "ocf_route_key") != "OCF_T3_VC5" ||
                final_field_value(final_decode, "final_terminal_reason") != "ccsds_space_packet_payload_ready" ||
                final_field_value(final_decode, "final_standard_family") != "public_standard") {
                std::cerr << "Smoke test failed: final decoder did not materialize CCSDS deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.81;
            report.demodulation.quality_score = 0.77;
            report.protocol.family = vsat::ProtocolFamily::CCSDS;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::CCSDSTransferFrame;
            report.frame_parse.fields.push_back({"spacecraft_id", "77", 0.82});
            report.frame_parse.fields.push_back({"virtual_channel_id", "1", 0.80});
            report.frame_parse.fields.push_back({"space_packet_route_key", "SC77_VC1_APID2047", 0.86});
            report.frame_parse.fields.push_back({"transfer_frame_profile", "TM_SpaceDataLink", 0.84});
            report.frame_parse.fields.push_back({"packet_apid", "2047", 0.82});
            report.frame_parse.fields.push_back({"packet_segment_role", "first_packet_segment", 0.76});
            report.frame_parse.fields.push_back({"packet_fragment_class", "first_segment", 0.74});
            report.frame_parse.fields.push_back({"packet_reassembly_state", "first_segment_buffer_ready", 0.74});
            report.frame_parse.fields.push_back({"packet_sequence_count", "42", 0.80});
            report.frame_parse.fields.push_back({"packet_sequence_key", "SC77_VC1_APID2047_SEQ42", 0.78});
            report.frame_parse.fields.push_back({"packet_segment_route_key", "SC77_VC1_APID2047_SEQ42_SEG_first_packet_segment", 0.74});
            report.frame_parse.fields.push_back({"packet_reassembly_route_key", "SC77_VC1_APID2047_SEQ42_REASM", 0.74});
            report.frame_parse.fields.push_back({"packet_body_declared_octets", "128", 0.74});
            report.frame_parse.fields.push_back({"packet_body_visible_octets", "64", 0.74});
            report.frame_parse.fields.push_back({"packet_body_remaining_octets", "64", 0.72});
            report.frame_parse.fields.push_back({"packet_body_entry_status", "packet_body_fragment_entry", 0.74});
            report.frame_parse.fields.push_back({"packet_payload_entry_status", "packet_payload_fragment_visible", 0.72});
            report.frame_parse.fields.push_back({"packet_reassembly_hint", "expect_more_segments", 0.72});
            report.frame_parse.fields.push_back({"packet_body_route_key", "SC77_VC1_APID2047_SEQ42", 0.72});
            report.frame_parse.fields.push_back({"packet_payload_route_key", "SC77_VC1_APID2047_SEQ42_BODY", 0.70});
            report.frame_parse.fields.push_back({"transfer_frame_key", "SC77_VC1_MC0_VCFC0", 0.70});
            report.frame_parse.fields.push_back({"packet_service_hint", "telemetry_secondary_header_packet", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ccsds_space_packet_body_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "space_packet_payload_zone", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ccsds_packet_body_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "CCSDS_SpacePacket" ||
                final_decode.route_key != "SC77_VC1_APID2047_SEQ42_REASM" ||
                final_field_value(final_decode, "packet_segment_role") != "first_packet_segment" ||
                final_field_value(final_decode, "packet_fragment_class") != "first_segment" ||
                final_field_value(final_decode, "packet_reassembly_state") != "first_segment_buffer_ready" ||
                final_field_value(final_decode, "packet_segment_route_key") != "SC77_VC1_APID2047_SEQ42_SEG_first_packet_segment" ||
                final_field_value(final_decode, "packet_reassembly_route_key") != "SC77_VC1_APID2047_SEQ42_REASM" ||
                final_field_value(final_decode, "final_terminal_reason") != "ccsds_space_packet_segment_start_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize CCSDS segmented packet result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.80;
            report.demodulation.quality_score = 0.76;
            report.protocol.family = vsat::ProtocolFamily::CCSDS;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::CCSDSTransferFrame;
            report.frame_parse.fields.push_back({"transfer_frame_version", "1", 0.84});
            report.frame_parse.fields.push_back({"spacecraft_id", "427", 0.82});
            report.frame_parse.fields.push_back({"virtual_channel_id", "7", 0.80});
            report.frame_parse.fields.push_back({"transfer_frame_profile", "AOS_or_non_TM_version", 0.80});
            report.frame_parse.fields.push_back({"aos_virtual_channel_frame_count", "1193046", 0.78});
            report.frame_parse.fields.push_back({"aos_replay_flag", "yes", 0.76});
            report.frame_parse.fields.push_back({"aos_replay_state", "replay_transfer_frame", 0.74});
            report.frame_parse.fields.push_back({"aos_signaling_field_hex", "0xD9", 0.74});
            report.frame_parse.fields.push_back({"aos_route_key", "SC427_VC7_AOSVCFC_1193046", 0.72});
            report.frame_parse.fields.push_back({"aos_channel_key", "SC427_VC7", 0.70});
            report.frame_parse.fields.push_back({"aos_data_route_key", "SC427_VC7_AOSVCFC_1193046_DATA", 0.70});
            report.frame_parse.fields.push_back({"transfer_frame_key", "SC427_VC7_MC0_VCFC0", 0.68});
            report.frame_parse.fields.push_back({"aos_data_word0_hex", "0x1234", 0.72});
            report.frame_parse.fields.push_back({"aos_data_visible_word_count", "6", 0.68});
            report.frame_parse.fields.push_back({"aos_data_entry_status", "aos_data_words_visible", 0.68});
            report.frame_parse.fields.push_back({"aos_payload_entry_status", "aos_payload_words_visible", 0.66});
            report.frame_parse.fields.push_back({"data_field_preview_hex", "0x12345678", 0.72});
            report.frame_parse.fields.push_back({"packet_zone_status", "aos_data_field_visible", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "aos_transfer_frame_header_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "aos_transfer_frame", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "aos_multiplexing_pdu_router_pending", 0.76});
            report.frame_parse.fields.push_back({"l4_contract_ready", "no", 0.72});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                final_decode.terminal ||
                final_decode.route_key != "SC427_VC7_AOSVCFC_1193046" ||
                final_field_value(final_decode, "aos_signaling_field_hex") != "0xD9" ||
                final_field_value(final_decode, "aos_data_word0_hex") != "0x1234" ||
                final_field_value(final_decode, "aos_route_key") != "SC427_VC7_AOSVCFC_1193046" ||
                final_field_value(final_decode, "aos_channel_key") != "SC427_VC7" ||
                final_field_value(final_decode, "aos_data_route_key") != "SC427_VC7_AOSVCFC_1193046_DATA" ||
                final_field_value(final_decode, "aos_data_visible_word_count") != "6" ||
                final_field_value(final_decode, "aos_data_entry_status") != "aos_data_words_visible" ||
                final_field_value(final_decode, "aos_payload_entry_status") != "aos_payload_words_visible" ||
                final_field_value(final_decode, "transfer_frame_key") != "SC427_VC7_MC0_VCFC0" ||
                final_field_value(final_decode, "data_field_preview_hex") != "0x12345678" ||
                final_field_value(final_decode, "final_terminal_reason") != "deeper_decode_or_plugin_execution_pending") {
                std::cerr << "Smoke test failed: final decoder did not materialize CCSDS AOS handoff result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::PSK8;
            report.classification.confidence = 0.86;
            report.demodulation.quality_score = 0.82;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "TS", 0.86});
            report.frame_parse.fields.push_back({"mpeg_table_id", "0x00", 0.82});
            report.frame_parse.fields.push_back({"mpeg_table_name", "PAT_actual", 0.84});
            report.frame_parse.fields.push_back({"mpeg_table_extension", "1", 0.80});
            report.frame_parse.fields.push_back({"mpeg_version_number", "0", 0.78});
            report.frame_parse.fields.push_back({"mpeg_current_next_indicator", "yes", 0.76});
            report.frame_parse.fields.push_back({"mpeg_section_number", "0", 0.76});
            report.frame_parse.fields.push_back({"mpeg_last_section_number", "0", 0.76});
            report.frame_parse.fields.push_back({"mpeg_table_expected_sections", "1", 0.68});
            report.frame_parse.fields.push_back({"mpeg_table_sections_remaining", "0", 0.66});
            report.frame_parse.fields.push_back({"mpeg_section_key", "PAT_actual_EXT_1_SEC_0", 0.78});
            report.frame_parse.fields.push_back({"mpeg_section_route_key", "PAT_actual_EXT_1_SEC_0", 0.76});
            report.frame_parse.fields.push_back({"mpeg_section_multipart_state", "single_section_table", 0.74});
            report.frame_parse.fields.push_back({"mpeg_table_entry_status", "table_section_terminal_visible", 0.68});
            report.frame_parse.fields.push_back({"mpeg_section_length", "18", 0.78});
            report.frame_parse.fields.push_back({"mpeg_section_total_bytes", "21", 0.76});
            report.frame_parse.fields.push_back({"mpeg_section_visible_bytes", "21", 0.76});
            report.frame_parse.fields.push_back({"mpeg_section_visibility_status", "complete_section_visible", 0.74});
            report.frame_parse.fields.push_back({"mpeg_section_entry_status", "complete_section_entry", 0.72});
            report.frame_parse.fields.push_back({"mpeg_section_header_hex", "0x00B0120001C100", 0.74});
            report.frame_parse.fields.push_back({"mpeg_section_crc32_hex", "0xE8F95E7D", 0.70});
            report.frame_parse.fields.push_back({"mpeg_section_crc_expected_hex", "0xE8F95E7D", 0.68});
            report.frame_parse.fields.push_back({"mpeg_section_crc_visible", "yes", 0.68});
            report.frame_parse.fields.push_back({"mpeg_section_crc_status", "crc_valid", 0.68});
            report.frame_parse.fields.push_back({"mpeg_section_crc_valid", "yes", 0.70});
            report.frame_parse.fields.push_back({"ts_first_packet_pid", "256", 0.82});
            report.frame_parse.fields.push_back({"payload_preview_hex", "0x47000010", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_stage", "dvb_ts_psi_section_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_program_specific_information", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "dvb_ts_psi_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "DVB_BBFRAME" ||
                final_decode.route_key != "PAT_actual_PID_256" ||
                final_field_value(final_decode, "mpeg_table_name") != "PAT_actual" ||
                final_field_value(final_decode, "mpeg_table_id") != "0x00" ||
                final_field_value(final_decode, "mpeg_table_expected_sections") != "1" ||
                final_field_value(final_decode, "mpeg_table_sections_remaining") != "0" ||
                final_field_value(final_decode, "mpeg_table_entry_status") != "table_section_terminal_visible" ||
                final_field_value(final_decode, "mpeg_section_route_key") != "PAT_actual_EXT_1_SEC_0" ||
                final_field_value(final_decode, "mpeg_section_key") != "PAT_actual_EXT_1_SEC_0" ||
                final_field_value(final_decode, "mpeg_section_entry_status") != "complete_section_entry" ||
                final_field_value(final_decode, "mpeg_section_crc_visible") != "yes" ||
                final_field_value(final_decode, "mpeg_section_crc_status") != "crc_valid" ||
                final_field_value(final_decode, "mpeg_section_crc_valid") != "yes" ||
                final_field_value(final_decode, "mpeg_section_crc_expected_hex") != "0xE8F95E7D" ||
                final_field_value(final_decode, "mpeg_section_visibility_status") != "complete_section_visible" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_psi_section_ready" ||
                final_field_value(final_decode, "final_standard_family") != "public_standard") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.83;
            report.demodulation.quality_score = 0.79;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "TS", 0.86});
            report.frame_parse.fields.push_back({"bbheader_crc_valid", "yes", 0.84});
            report.frame_parse.fields.push_back({"ts_sync_lock", "ts_sync_locked", 0.82});
            report.frame_parse.fields.push_back({"ts_complete_packets_visible", "2", 0.78});
            report.frame_parse.fields.push_back({"ts_partial_packet_tail_bits", "0", 0.66});
            report.frame_parse.fields.push_back({"ts_multi_packet_visibility_state", "multiple_complete_packets_visible", 0.74});
            report.frame_parse.fields.push_back({"ts_first_packet_sync_valid", "yes", 0.78});
            report.frame_parse.fields.push_back({"ts_first_packet_pid", "0", 0.76});
            report.frame_parse.fields.push_back({"ts_first_packet_payload_entry_status", "complete_payload_visible", 0.74});
            report.frame_parse.fields.push_back({"ts_second_packet_sync_valid", "yes", 0.74});
            report.frame_parse.fields.push_back({"ts_second_packet_pid", "256", 0.74});
            report.frame_parse.fields.push_back({"ts_second_packet_payload_entry_status", "complete_payload_visible", 0.70});
            report.frame_parse.fields.push_back({"ts_continuity_span_state", "pid_transition_visible", 0.68});
            report.frame_parse.fields.push_back({"ts_aggregate_route_key", "PID_0_CC_0_TO_PID_256_CC_1", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "mpeg_ts_packet_header_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_packet", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "mpeg_ts_packet_router_ready", 0.76});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.82});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "PID_0_CC_0_TO_PID_256_CC_1" ||
                final_field_value(final_decode, "ts_complete_packets_visible") != "2" ||
                final_field_value(final_decode, "ts_multi_packet_visibility_state") != "multiple_complete_packets_visible" ||
                final_field_value(final_decode, "ts_second_packet_pid") != "256" ||
                final_field_value(final_decode, "ts_continuity_span_state") != "pid_transition_visible" ||
                final_field_value(final_decode, "ts_aggregate_route_key") != "PID_0_CC_0_TO_PID_256_CC_1" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_ts_multipacket_payload_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB TS multi-packet result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.84;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "TS", 0.86});
            report.frame_parse.fields.push_back({"mpeg_table_name", "PMT", 0.84});
            report.frame_parse.fields.push_back({"mpeg_section_entry_status", "complete_section_entry", 0.72});
            report.frame_parse.fields.push_back({"mpeg_section_crc_valid", "yes", 0.70});
            report.frame_parse.fields.push_back({"pmt_program_number", "1", 0.82});
            report.frame_parse.fields.push_back({"pmt_pcr_pid", "257", 0.80});
            report.frame_parse.fields.push_back({"pmt_stream_type_0_name", "H264_AVC_Video", 0.80});
            report.frame_parse.fields.push_back({"pmt_elementary_pid_0", "257", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_stage", "mpeg_pmt_section_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_program_map", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "mpeg_ts_program_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "PMT_PRG_1_ESPID_257" ||
                final_field_value(final_decode, "pmt_stream_type_0_name") != "H264_AVC_Video") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB PMT deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.83;
            report.demodulation.quality_score = 0.79;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "TS", 0.86});
            report.frame_parse.fields.push_back({"mpeg_table_name", "SDT_actual", 0.84});
            report.frame_parse.fields.push_back({"mpeg_section_entry_status", "complete_section_entry", 0.72});
            report.frame_parse.fields.push_back({"mpeg_section_crc_valid", "yes", 0.70});
            report.frame_parse.fields.push_back({"sdt_transport_stream_id", "1", 0.80});
            report.frame_parse.fields.push_back({"sdt_service_id_0", "1", 0.78});
            report.frame_parse.fields.push_back({"sdt_service_type_name_0", "digital_television", 0.76});
            report.frame_parse.fields.push_back({"sdt_service_provider_name_0", "OPS", 0.74});
            report.frame_parse.fields.push_back({"sdt_service_name_0", "NEWS", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_stage", "mpeg_sdt_section_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_service_description", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "mpeg_ts_service_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "SDT_NEWS" ||
                final_field_value(final_decode, "sdt_service_name_0") != "NEWS" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_service_description_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB SDT deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.82;
            report.demodulation.quality_score = 0.78;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "TS", 0.86});
            report.frame_parse.fields.push_back({"mpeg_table_name", "NIT_actual", 0.84});
            report.frame_parse.fields.push_back({"mpeg_section_entry_status", "complete_section_entry", 0.72});
            report.frame_parse.fields.push_back({"mpeg_section_crc_valid", "yes", 0.70});
            report.frame_parse.fields.push_back({"nit_network_id", "42", 0.78});
            report.frame_parse.fields.push_back({"nit_network_name", "OPERATIONS", 0.76});
            report.frame_parse.fields.push_back({"nit_network_descriptors_length", "6", 0.72});
            report.frame_parse.fields.push_back({"nit_transport_stream_id_0", "1", 0.72});
            report.frame_parse.fields.push_back({"deep_decode_stage", "mpeg_nit_section_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "mpeg_ts_network_information", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "mpeg_ts_network_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "NIT_OPERATIONS" ||
                final_field_value(final_decode, "nit_network_name") != "OPERATIONS" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_network_information_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB NIT deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.82;
            report.demodulation.quality_score = 0.78;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "generic_packetized", 0.84});
            report.frame_parse.fields.push_back({"gse_packet_state", "complete_pdu_candidate", 0.80});
            report.frame_parse.fields.push_back({"gse_protocol_type_hex", "0x0800", 0.78});
            report.frame_parse.fields.push_back({"gse_protocol_type_name", "IPv4", 0.76});
            report.frame_parse.fields.push_back({"gse_start_flag", "yes", 0.74});
            report.frame_parse.fields.push_back({"gse_end_flag", "yes", 0.74});
            report.frame_parse.fields.push_back({"gse_header_layout", "complete_pdu_header", 0.72});
            report.frame_parse.fields.push_back({"gse_length_field", "512", 0.72});
            report.frame_parse.fields.push_back({"gse_protocol_field_status", "inline_protocol_type", 0.68});
            report.frame_parse.fields.push_back({"gse_label_type_name", "SixByte_Label", 0.70});
            report.frame_parse.fields.push_back({"gse_total_header_bytes", "10", 0.68});
            report.frame_parse.fields.push_back({"gse_payload_offset_bits", "256", 0.66});
            report.frame_parse.fields.push_back({"gse_fragment_payload_expected_bytes", "504", 0.66});
            report.frame_parse.fields.push_back({"gse_payload_expected_bytes", "504", 0.66});
            report.frame_parse.fields.push_back({"gse_fragment_payload_visible_bytes", "504", 0.66});
            report.frame_parse.fields.push_back({"gse_payload_visible_bytes", "504", 0.66});
            report.frame_parse.fields.push_back({"gse_fragment_payload_remaining_bytes", "0", 0.64});
            report.frame_parse.fields.push_back({"gse_payload_remaining_bytes", "0", 0.64});
            report.frame_parse.fields.push_back({"gse_reassembly_entry_status", "complete_pdu_ready", 0.66});
            report.frame_parse.fields.push_back({"gse_payload_preview_hex", "0x00000000", 0.64});
            report.frame_parse.fields.push_back({"gse_payload_entry_status", "complete_payload_entry", 0.68});
            report.frame_parse.fields.push_back({"gse_payload_completion_status", "payload_complete_visible", 0.66});
            report.frame_parse.fields.push_back({"gse_reassembly_state", "payload_visible_complete", 0.66});
            report.frame_parse.fields.push_back({"gse_route_key", "GSE_IPv4_complete_pdu_candidate_0x000000000000", 0.66});
            report.frame_parse.fields.push_back({"gse_reassembly_route_key", "GSE_IPv4_complete_pdu_candidate_0x000000000000_PDU", 0.64});
            report.frame_parse.fields.push_back({"gse_payload_route_key", "GSE_IPv4_complete_pdu_candidate_0x000000000000_PAYLOAD", 0.64});
            report.frame_parse.fields.push_back({"payload_preview_hex", "0xABCD1234", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "gse_header_fragment_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "bbframe_gse_payload", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "gse_packet_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "GSE_IPv4_complete_pdu_candidate_0x000000000000" ||
                final_field_value(final_decode, "gse_packet_state") != "complete_pdu_candidate" ||
                final_field_value(final_decode, "gse_protocol_type_hex") != "0x0800" ||
                final_field_value(final_decode, "gse_protocol_type_name") != "IPv4" ||
                final_field_value(final_decode, "gse_start_flag") != "yes" ||
                final_field_value(final_decode, "gse_end_flag") != "yes" ||
                final_field_value(final_decode, "gse_header_layout") != "complete_pdu_header" ||
                final_field_value(final_decode, "gse_length_field") != "512" ||
                final_field_value(final_decode, "gse_protocol_field_status") != "inline_protocol_type" ||
                final_field_value(final_decode, "gse_label_type_name") != "SixByte_Label" ||
                final_field_value(final_decode, "gse_total_header_bytes") != "10" ||
                final_field_value(final_decode, "gse_payload_offset_bits") != "256" ||
                final_field_value(final_decode, "gse_payload_expected_bytes") != "504" ||
                final_field_value(final_decode, "gse_fragment_payload_expected_bytes") != "504" ||
                final_field_value(final_decode, "gse_payload_visible_bytes") != "504" ||
                final_field_value(final_decode, "gse_fragment_payload_visible_bytes") != "504" ||
                final_field_value(final_decode, "gse_payload_remaining_bytes") != "0" ||
                final_field_value(final_decode, "gse_fragment_payload_remaining_bytes") != "0" ||
                final_field_value(final_decode, "gse_payload_preview_hex") != "0x00000000" ||
                final_field_value(final_decode, "gse_payload_entry_status") != "complete_payload_entry" ||
                final_field_value(final_decode, "gse_payload_completion_status") != "payload_complete_visible" ||
                final_field_value(final_decode, "gse_reassembly_state") != "payload_visible_complete" ||
                final_field_value(final_decode, "gse_reassembly_entry_status") != "complete_pdu_ready" ||
                final_field_value(final_decode, "gse_reassembly_route_key") !=
                    "GSE_IPv4_complete_pdu_candidate_0x000000000000_PDU" ||
                final_field_value(final_decode, "gse_payload_route_key") != "GSE_IPv4_complete_pdu_candidate_0x000000000000_PAYLOAD" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_gse_payload_complete_ready" ||
                final_field_value(final_decode, "payload_preview_hex") != "0xABCD1234") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB GSE deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.81;
            report.demodulation.quality_score = 0.77;
            report.protocol.family = vsat::ProtocolFamily::DVBS2;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::DVBS2BasebandFrame;
            report.frame_parse.fields.push_back({"matype1_stream_format", "generic_packetized", 0.84});
            report.frame_parse.fields.push_back({"gse_packet_state", "start_fragment_candidate", 0.80});
            report.frame_parse.fields.push_back({"gse_protocol_type_hex", "0x86DD", 0.78});
            report.frame_parse.fields.push_back({"gse_protocol_type_name", "IPv6", 0.76});
            report.frame_parse.fields.push_back({"gse_start_flag", "yes", 0.74});
            report.frame_parse.fields.push_back({"gse_end_flag", "no", 0.74});
            report.frame_parse.fields.push_back({"gse_fragment_id", "33", 0.72});
            report.frame_parse.fields.push_back({"gse_fragment_id_hex", "0x21", 0.70});
            report.frame_parse.fields.push_back({"gse_total_pdu_length_bytes", "64", 0.70});
            report.frame_parse.fields.push_back({"gse_header_layout", "start_fragment_header", 0.72});
            report.frame_parse.fields.push_back({"gse_protocol_field_status", "inline_protocol_type", 0.68});
            report.frame_parse.fields.push_back({"gse_label_type_name", "SixByte_Label", 0.70});
            report.frame_parse.fields.push_back({"gse_total_header_bytes", "13", 0.68});
            report.frame_parse.fields.push_back({"gse_payload_expected_bytes", "4", 0.66});
            report.frame_parse.fields.push_back({"gse_fragment_payload_expected_bytes", "4", 0.66});
            report.frame_parse.fields.push_back({"gse_payload_visible_bytes", "4", 0.66});
            report.frame_parse.fields.push_back({"gse_fragment_payload_visible_bytes", "4", 0.66});
            report.frame_parse.fields.push_back({"gse_payload_remaining_bytes", "0", 0.64});
            report.frame_parse.fields.push_back({"gse_fragment_payload_remaining_bytes", "0", 0.64});
            report.frame_parse.fields.push_back({"gse_payload_entry_status", "start_fragment_entry", 0.68});
            report.frame_parse.fields.push_back({"gse_payload_completion_status", "payload_complete_visible", 0.66});
            report.frame_parse.fields.push_back({"gse_reassembly_state", "await_tail_fragments", 0.66});
            report.frame_parse.fields.push_back({"gse_reassembly_entry_status", "start_fragment_buffer_ready", 0.66});
            report.frame_parse.fields.push_back(
                {"gse_route_key", "GSE_IPv6_start_fragment_candidate_0x112233445566_FID_0x21", 0.66});
            report.frame_parse.fields.push_back({"gse_reassembly_route_key", "GSE_FID_0x21_IPv6_TL_64", 0.64});
            report.frame_parse.fields.push_back(
                {"gse_payload_route_key", "GSE_IPv6_start_fragment_candidate_0x112233445566_FID_0x21_PAYLOAD", 0.64});
            report.frame_parse.fields.push_back({"deep_decode_stage", "gse_header_fragment_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "bbframe_gse_payload", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "gse_packet_router_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "GSE_FID_0x21_IPv6_TL_64" ||
                final_field_value(final_decode, "gse_fragment_id_hex") != "0x21" ||
                final_field_value(final_decode, "gse_total_pdu_length_bytes") != "64" ||
                final_field_value(final_decode, "gse_reassembly_entry_status") != "start_fragment_buffer_ready" ||
                final_field_value(final_decode, "gse_reassembly_route_key") != "GSE_FID_0x21_IPv6_TL_64" ||
                final_field_value(final_decode, "final_terminal_reason") != "dvb_gse_fragment_buffer_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize DVB fragmented GSE result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.80;
            report.demodulation.quality_score = 0.78;
            report.protocol.family = vsat::ProtocolFamily::NavigationSpreadSpectrum;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::NavigationSpreadAcquisition;
            report.frame_parse.fields.push_back({"constellation_hint", "GPS_L1_CA", 0.84});
            report.frame_parse.fields.push_back({"top_prn_candidate", "G12", 0.82});
            report.frame_parse.fields.push_back({"carrier_doppler_estimate_hz", "-2450", 0.80});
            report.frame_parse.fields.push_back({"code_phase_estimate_chips", "512.5", 0.78});
            report.frame_parse.fields.push_back({"measurement_products_ready", "yes", 0.80});
            report.frame_parse.fields.push_back({"coarse_pseudorange_m", "150196.009", 0.76});
            report.frame_parse.fields.push_back({"carrier_range_rate_mps", "466.034", 0.74});
            report.frame_parse.fields.push_back({"gps_lnav_preamble_valid", "yes", 0.80});
            report.frame_parse.fields.push_back({"gps_lnav_subframe_name", "Ephemeris_2", 0.78});
            report.frame_parse.fields.push_back({"gps_lnav_words_visible", "10", 0.74});
            report.frame_parse.fields.push_back({"gps_lnav_word3_hex", "0x12345678", 0.70});
            report.frame_parse.fields.push_back({"gps_lnav_word4_hex", "0xDEADBEEF", 0.70});
            report.frame_parse.fields.push_back({"gps_lnav_word5_hex", "0xFEEDFACE", 0.70});
            report.frame_parse.fields.push_back({"gps_lnav_word6_hex", "0x00AA55", 0.68});
            report.frame_parse.fields.push_back({"gps_lnav_word10_hex", "0x001122", 0.66});
            report.frame_parse.fields.push_back({"gps_ephemeris_block", "subframe2_orbit_parameters", 0.70});
            report.frame_parse.fields.push_back({"gps_ephemeris_fragment_hex", "0x1111222233334444", 0.68});
            report.frame_parse.fields.push_back({"gps_toe_candidate_s", "345600", 0.66});
            report.frame_parse.fields.push_back({"gps_toe_s", "345600.000", 0.66});
            report.frame_parse.fields.push_back({"gps_delta_n_rad_s", "0.000000123456789", 0.64});
            report.frame_parse.fields.push_back({"gps_mean_anomaly_rad", "1.234567890123", 0.64});
            report.frame_parse.fields.push_back({"gps_eccentricity", "0.010500000000", 0.62});
            report.frame_parse.fields.push_back({"gps_sqrt_a_sqrtm", "5153.639490", 0.62});
            report.frame_parse.fields.push_back({"gps_semi_major_axis_m", "26561612.084", 0.60});
            report.frame_parse.fields.push_back({"gps_lnav_subframe_payload_hex", "0xCAFEBABE", 0.70});
            report.frame_parse.fields.push_back({"nav_word_alignment_state", "gps_word_aligned", 0.70});
            report.frame_parse.fields.push_back({"navigation_bit_window_hex", "0x1A2B3C4D", 0.70});
            report.frame_parse.fields.push_back({"deep_decode_stage", "gnss_observables_ready", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "gnss_tracking_observables", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "gnss_measurement_handoff_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "GNSS_Observables" ||
                final_decode.route_key != "GPS_L1_CA_G12" ||
                final_field_value(final_decode, "top_prn_candidate") != "G12" ||
                final_field_value(final_decode, "gps_lnav_preamble_valid") != "yes" ||
                final_field_value(final_decode, "coarse_pseudorange_m") != "150196.009" ||
                final_field_value(final_decode, "carrier_range_rate_mps") != "466.034" ||
                final_field_value(final_decode, "gps_lnav_subframe_name") != "Ephemeris_2" ||
                final_field_value(final_decode, "gps_lnav_words_visible") != "10" ||
                final_field_value(final_decode, "gps_lnav_word4_hex") != "0xDEADBEEF" ||
                final_field_value(final_decode, "gps_lnav_word5_hex") != "0xFEEDFACE" ||
                final_field_value(final_decode, "gps_lnav_word6_hex") != "0x00AA55" ||
                final_field_value(final_decode, "gps_lnav_word10_hex") != "0x001122" ||
                final_field_value(final_decode, "gps_ephemeris_block") != "subframe2_orbit_parameters" ||
                final_field_value(final_decode, "gps_toe_candidate_s") != "345600" ||
                final_field_value(final_decode, "gps_toe_s") != "345600.000" ||
                final_field_value(final_decode, "gps_delta_n_rad_s") != "0.000000123456789" ||
                final_field_value(final_decode, "gps_mean_anomaly_rad") != "1.234567890123" ||
                final_field_value(final_decode, "gps_eccentricity") != "0.010500000000" ||
                final_field_value(final_decode, "gps_sqrt_a_sqrtm") != "5153.639490" ||
                final_field_value(final_decode, "gps_lnav_subframe_payload_hex") != "0xCAFEBABE" ||
                final_field_value(final_decode, "nav_word_alignment_state") != "gps_word_aligned" ||
                final_field_value(final_decode, "navigation_bit_window_hex") != "0x1A2B3C4D" ||
                final_field_value(final_decode, "final_terminal_reason") != "gnss_observables_handoff_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize GNSS deep result.\n";
                return 1;
            }
        }

        {
            constexpr double kSpeedOfLight = 299792458.0;
            const double tow_s = 100000.0;
            const std::array<double, 3> receiver_ecef = {1115195.0, -4842953.0, 3985350.0};
            const TestGpsOrbit orbits[] = {
                {"G01", tow_s, tow_s, 5153.63949069, 0.15, 0.20, 0.9599310886, 0.00, 0.0},
                {"G03", tow_s, tow_s, 5153.63949069, 1.45, 1.20, 0.9599310886, 0.00, 0.0},
                {"G08", tow_s, tow_s, 5153.63949069, 2.65, 2.35, 0.9599310886, 0.00, 0.0},
                {"G19", tow_s, tow_s, 5153.63949069, 4.05, 3.55, 0.9599310886, 0.00, 0.0},
            };

            std::vector<vsat::TargetReport> gnss_reports;
            for (const auto& orbit : orbits) {
                auto sat_pos = test_gps_position(orbit, tow_s);
                double pseudorange_m = std::sqrt(
                    std::pow(receiver_ecef[0] - sat_pos[0], 2.0) +
                    std::pow(receiver_ecef[1] - sat_pos[1], 2.0) +
                    std::pow(receiver_ecef[2] - sat_pos[2], 2.0));
                const double transmit_time_s = tow_s - pseudorange_m / kSpeedOfLight;
                sat_pos = test_gps_position(orbit, transmit_time_s);
                const auto sat_vel = test_gps_velocity(orbit, transmit_time_s);
                pseudorange_m = std::sqrt(
                    std::pow(receiver_ecef[0] - sat_pos[0], 2.0) +
                    std::pow(receiver_ecef[1] - sat_pos[1], 2.0) +
                    std::pow(receiver_ecef[2] - sat_pos[2], 2.0));
                const std::array<double, 3> los = {
                    (receiver_ecef[0] - sat_pos[0]) / pseudorange_m,
                    (receiver_ecef[1] - sat_pos[1]) / pseudorange_m,
                    (receiver_ecef[2] - sat_pos[2]) / pseudorange_m,
                };
                const double range_rate_mps =
                    -(los[0] * sat_vel[0] + los[1] * sat_vel[1] + los[2] * sat_vel[2]);

                for (int subframe_id = 1; subframe_id <= 3; ++subframe_id) {
                    vsat::TargetReport report;
                    report.classification.type = vsat::ModulationType::BPSK;
                    report.classification.confidence = 0.82;
                    report.demodulation.quality_score = 0.80;
                    report.protocol.family = vsat::ProtocolFamily::NavigationSpreadSpectrum;
                    report.frame_parse.success = true;
                    report.frame_parse.path = vsat::DecodePathType::NavigationSpreadAcquisition;
                    append_frame_field(report, "constellation_hint", "GPS_L1_CA", 0.90);
                    append_frame_field(report, "top_prn_candidate", orbit.prn, 0.90);
                    append_frame_field(report, "gps_lnav_preamble_valid", "yes", 0.88);
                    append_frame_field(report, "gps_lnav_time_of_week_s", format_test_decimal(tow_s, 3), 0.86);
                    append_frame_field(report, "coarse_pseudorange_m", format_test_decimal(pseudorange_m, 3), 0.84);
                    append_frame_field(report, "carrier_range_rate_mps", format_test_decimal(range_rate_mps, 3), 0.82);
                    append_frame_field(report, "gps_lnav_subframe_id", std::to_string(subframe_id), 0.84);
                    append_frame_field(
                        report,
                        "gps_lnav_subframe_name",
                        subframe_id == 1 ? "Clock_and_SV_Health" : (subframe_id == 2 ? "Ephemeris_1" : "Ephemeris_2"),
                        0.82);
                    append_frame_field(report, "gps_week_number", "2300", 0.78);
                    append_frame_field(report, "gps_ura_index", "0", 0.74);
                    append_frame_field(report, "gps_sv_health", "0", 0.74);
                    if (subframe_id == 1) {
                        append_frame_field(report, "gps_toc_s", format_test_decimal(orbit.toc_s, 3), 0.82);
                        append_frame_field(report, "gps_tgd_s", "0.000000000000", 0.80);
                        append_frame_field(report, "gps_clock_bias_s", "0.000000000000", 0.80);
                        append_frame_field(report, "gps_clock_drift_sps", "0.000000000000000", 0.78);
                        append_frame_field(report, "gps_clock_drift_rate_sps2", "0.000000000000000", 0.76);
                        append_frame_field(report, "gps_iodc", "77", 0.74);
                    } else if (subframe_id == 2) {
                        append_frame_field(report, "gps_crs_m", "0.000", 0.78);
                        append_frame_field(report, "gps_delta_n_rad_s", "0.000000000000000", 0.76);
                        append_frame_field(report, "gps_mean_anomaly_rad", format_test_decimal(orbit.mean_anomaly_rad, 12), 0.80);
                        append_frame_field(report, "gps_cuc_rad", "0.000000000000000", 0.74);
                        append_frame_field(report, "gps_eccentricity", "0.000000000000", 0.78);
                        append_frame_field(report, "gps_cus_rad", "0.000000000000000", 0.74);
                        append_frame_field(report, "gps_sqrt_a_sqrtm", format_test_decimal(orbit.sqrt_a_sqrtm, 8), 0.80);
                        append_frame_field(report, "gps_semi_major_axis_m", format_test_decimal(orbit.sqrt_a_sqrtm * orbit.sqrt_a_sqrtm, 3), 0.78);
                        append_frame_field(report, "gps_toe_s", format_test_decimal(orbit.toe_s, 3), 0.80);
                        append_frame_field(report, "gps_iode_candidate", "77", 0.74);
                    } else {
                        append_frame_field(report, "gps_cic_rad", "0.000000000000000", 0.74);
                        append_frame_field(report, "gps_omega0_rad", format_test_decimal(orbit.omega0_rad, 12), 0.80);
                        append_frame_field(report, "gps_cis_rad", "0.000000000000000", 0.74);
                        append_frame_field(report, "gps_i0_rad", format_test_decimal(orbit.i0_rad, 12), 0.78);
                        append_frame_field(report, "gps_crc_m", "0.000", 0.74);
                        append_frame_field(report, "gps_omega_rad", format_test_decimal(orbit.omega_rad, 12), 0.78);
                        append_frame_field(report, "gps_omega_dot_rad_s", "0.000000000000000", 0.74);
                        append_frame_field(report, "gps_idot_rad_s", "0.000000000000000", 0.72);
                    }
                    gnss_reports.push_back(report);
                }
            }

            vsat::GNSSNavigationSolver gnss_solver;
            gnss_solver.solve(gnss_reports);

            vsat::ResultSorter gnss_sorter;
            vsat::FinalDecoder gnss_final_decoder;
            bool pvt_found = false;
            for (auto& report : gnss_reports) {
                report.sorted = gnss_sorter.classify(report);
                report.final_decode = gnss_final_decoder.decode(report);
                if (final_field_value(report.final_decode, "gnss_pvt_valid") == "yes") {
                    pvt_found = true;
                }
            }

            if (!pvt_found ||
                frame_field_value(gnss_reports.front().frame_parse, "gps_navigation_message_complete") != "yes" ||
                frame_field_value(gnss_reports.front().frame_parse, "gps_ephemeris_ready") != "yes" ||
                frame_field_value(gnss_reports.front().frame_parse, "navigation_solution_stage") != "pvt_solved" ||
                frame_field_value(gnss_reports.front().frame_parse, "gnss_pvt_used_satellites") != "4" ||
                final_field_value(gnss_reports.front().final_decode, "gnss_pvt_valid") != "yes" ||
                gnss_reports.front().final_decode.result_type != "GNSS_PVT" ||
                final_field_value(gnss_reports.front().final_decode, "final_terminal_reason") != "gnss_pvt_solution_ready") {
                std::cerr << "Smoke test failed: GNSS navigation solver did not promote complete GPS LNAV reports to PVT.\n";
                return 1;
            }

            const double solved_x = std::stod(frame_field_value(gnss_reports.front().frame_parse, "gnss_receiver_ecef_x_m"));
            const double solved_y = std::stod(frame_field_value(gnss_reports.front().frame_parse, "gnss_receiver_ecef_y_m"));
            const double solved_z = std::stod(frame_field_value(gnss_reports.front().frame_parse, "gnss_receiver_ecef_z_m"));
            if (std::abs(solved_x - receiver_ecef[0]) > 5000.0 ||
                std::abs(solved_y - receiver_ecef[1]) > 5000.0 ||
                std::abs(solved_z - receiver_ecef[2]) > 5000.0) {
                std::cerr << "Smoke test failed: GNSS navigation solver produced an implausible receiver ECEF solution.\n";
                return 1;
            }
        }

        {
            constexpr double kSpeedOfLight = 299792458.0;
            const double tow_s = 110000.0;
            const std::array<double, 3> receiver_ecef = {1115195.0, -4842953.0, 3985350.0};
            const TestGpsOrbit orbits[] = {
                {"E11", tow_s, tow_s, 5440.60000000, 0.35, 0.45, 0.9599310886, 0.00, 0.0},
                {"E24", tow_s, tow_s, 5440.60000000, 1.75, 1.50, 0.9599310886, 0.00, 0.0},
                {"C08", tow_s, tow_s, 6493.38000000, 2.95, 2.60, 0.9599310886, 0.00, 0.0},
                {"C19", tow_s, tow_s, 6493.38000000, 4.15, 3.80, 0.9599310886, 0.00, 0.0},
            };
            const char* constellations[] = {"Galileo", "Galileo", "BeiDou", "BeiDou"};

            std::vector<vsat::TargetReport> gnss_reports;
            for (std::size_t idx = 0; idx < std::size(orbits); ++idx) {
                const auto& orbit = orbits[idx];
                auto sat_pos = test_gps_position(orbit, tow_s);
                double pseudorange_m = std::sqrt(
                    std::pow(receiver_ecef[0] - sat_pos[0], 2.0) +
                    std::pow(receiver_ecef[1] - sat_pos[1], 2.0) +
                    std::pow(receiver_ecef[2] - sat_pos[2], 2.0));
                const double transmit_time_s = tow_s - pseudorange_m / kSpeedOfLight;
                sat_pos = test_gps_position(orbit, transmit_time_s);
                const auto sat_vel = test_gps_velocity(orbit, transmit_time_s);
                pseudorange_m = std::sqrt(
                    std::pow(receiver_ecef[0] - sat_pos[0], 2.0) +
                    std::pow(receiver_ecef[1] - sat_pos[1], 2.0) +
                    std::pow(receiver_ecef[2] - sat_pos[2], 2.0));
                const std::array<double, 3> los = {
                    (receiver_ecef[0] - sat_pos[0]) / pseudorange_m,
                    (receiver_ecef[1] - sat_pos[1]) / pseudorange_m,
                    (receiver_ecef[2] - sat_pos[2]) / pseudorange_m,
                };
                const double range_rate_mps =
                    -(los[0] * sat_vel[0] + los[1] * sat_vel[1] + los[2] * sat_vel[2]);

                vsat::TargetReport report;
                report.classification.type = vsat::ModulationType::BPSK;
                report.classification.confidence = 0.82;
                report.demodulation.quality_score = 0.80;
                report.protocol.family = vsat::ProtocolFamily::NavigationSpreadSpectrum;
                report.frame_parse.success = true;
                report.frame_parse.path = vsat::DecodePathType::NavigationSpreadAcquisition;
                append_frame_field(report, "constellation_hint", constellations[idx], 0.90);
                append_frame_field(report, "gnss_constellation", constellations[idx], 0.90);
                append_frame_field(report, "top_prn_candidate", orbit.prn, 0.90);
                append_frame_field(report, "gnss_time_of_week_s", format_test_decimal(tow_s, 3), 0.86);
                append_frame_field(report, "coarse_pseudorange_m", format_test_decimal(pseudorange_m, 3), 0.84);
                append_frame_field(report, "carrier_range_rate_mps", format_test_decimal(range_rate_mps, 3), 0.82);
                append_generic_kepler_ephemeris(report, orbit);
                gnss_reports.push_back(report);
            }

            vsat::GNSSNavigationSolver gnss_solver;
            gnss_solver.solve(gnss_reports);
            vsat::ResultSorter gnss_sorter;
            vsat::FinalDecoder gnss_final_decoder;
            for (auto& report : gnss_reports) {
                report.sorted = gnss_sorter.classify(report);
                report.final_decode = gnss_final_decoder.decode(report);
            }

            if (final_field_value(gnss_reports.front().final_decode, "gnss_pvt_valid") != "yes" ||
                gnss_reports.front().final_decode.result_type != "GNSS_PVT" ||
                final_field_value(gnss_reports.front().final_decode, "gnss_constellation") != "Galileo" ||
                final_field_value(gnss_reports[2].final_decode, "gnss_constellation") != "BeiDou" ||
                final_field_value(gnss_reports.front().final_decode, "gnss_orbit_model") != "kepler_broadcast") {
                std::cerr << "Smoke test failed: Galileo/BeiDou reports did not enter the unified GNSS PVT solver.\n";
                return 1;
            }
        }

        {
            const double tow_s = 120000.0;
            const std::array<double, 3> receiver_ecef = {1115195.0, -4842953.0, 3985350.0};
            const TestGpsOrbit orbits[] = {
                {"R03", tow_s, tow_s, 5153.63949069, 0.55, 0.30, 0.9599310886, 0.00, 0.0},
                {"R07", tow_s, tow_s, 5153.63949069, 1.95, 1.35, 0.9599310886, 0.00, 0.0},
                {"R12", tow_s, tow_s, 5153.63949069, 3.25, 2.55, 0.9599310886, 0.00, 0.0},
                {"R21", tow_s, tow_s, 5153.63949069, 4.55, 3.75, 0.9599310886, 0.00, 0.0},
            };

            std::vector<vsat::TargetReport> glonass_reports;
            for (const auto& orbit : orbits) {
                const auto sat_pos = test_gps_position(orbit, tow_s);
                const auto sat_vel = test_gps_velocity(orbit, tow_s);
                const double pseudorange_m = std::sqrt(
                    std::pow(receiver_ecef[0] - sat_pos[0], 2.0) +
                    std::pow(receiver_ecef[1] - sat_pos[1], 2.0) +
                    std::pow(receiver_ecef[2] - sat_pos[2], 2.0));
                const std::array<double, 3> los = {
                    (receiver_ecef[0] - sat_pos[0]) / pseudorange_m,
                    (receiver_ecef[1] - sat_pos[1]) / pseudorange_m,
                    (receiver_ecef[2] - sat_pos[2]) / pseudorange_m,
                };
                const double range_rate_mps =
                    -(los[0] * sat_vel[0] + los[1] * sat_vel[1] + los[2] * sat_vel[2]);

                vsat::TargetReport report;
                report.classification.type = vsat::ModulationType::BPSK;
                report.classification.confidence = 0.82;
                report.demodulation.quality_score = 0.80;
                report.protocol.family = vsat::ProtocolFamily::NavigationSpreadSpectrum;
                report.frame_parse.success = true;
                report.frame_parse.path = vsat::DecodePathType::NavigationSpreadAcquisition;
                append_frame_field(report, "constellation_hint", "GLONASS", 0.90);
                append_frame_field(report, "gnss_constellation", "GLONASS", 0.90);
                append_frame_field(report, "top_prn_candidate", orbit.prn, 0.90);
                append_frame_field(report, "gnss_orbit_model", "state_vector", 0.88);
                append_frame_field(report, "gnss_time_of_week_s", format_test_decimal(tow_s, 3), 0.86);
                append_frame_field(report, "coarse_pseudorange_m", format_test_decimal(pseudorange_m, 3), 0.84);
                append_frame_field(report, "carrier_range_rate_mps", format_test_decimal(range_rate_mps, 3), 0.82);
                append_frame_field(report, "gnss_navigation_message_complete", "yes", 0.86);
                append_frame_field(report, "gnss_ephemeris_epoch_s", format_test_decimal(tow_s, 3), 0.84);
                append_frame_field(report, "gnss_position_ecef_x_m", format_test_decimal(sat_pos[0], 3), 0.84);
                append_frame_field(report, "gnss_position_ecef_y_m", format_test_decimal(sat_pos[1], 3), 0.84);
                append_frame_field(report, "gnss_position_ecef_z_m", format_test_decimal(sat_pos[2], 3), 0.84);
                append_frame_field(report, "gnss_velocity_ecef_x_mps", format_test_decimal(sat_vel[0], 3), 0.82);
                append_frame_field(report, "gnss_velocity_ecef_y_mps", format_test_decimal(sat_vel[1], 3), 0.82);
                append_frame_field(report, "gnss_velocity_ecef_z_mps", format_test_decimal(sat_vel[2], 3), 0.82);
                append_frame_field(report, "gnss_acceleration_ecef_x_mps2", "0.000", 0.70);
                append_frame_field(report, "gnss_acceleration_ecef_y_mps2", "0.000", 0.70);
                append_frame_field(report, "gnss_acceleration_ecef_z_mps2", "0.000", 0.70);
                append_frame_field(report, "gnss_clock_bias_s", "0.000000000000", 0.80);
                append_frame_field(report, "gnss_clock_drift_sps", "0.000000000000000", 0.78);
                glonass_reports.push_back(report);
            }

            vsat::GNSSNavigationSolver gnss_solver;
            gnss_solver.solve(glonass_reports);
            vsat::ResultSorter gnss_sorter;
            vsat::FinalDecoder gnss_final_decoder;
            for (auto& report : glonass_reports) {
                report.sorted = gnss_sorter.classify(report);
                report.final_decode = gnss_final_decoder.decode(report);
            }

            if (final_field_value(glonass_reports.front().final_decode, "gnss_pvt_valid") != "yes" ||
                glonass_reports.front().final_decode.result_type != "GNSS_PVT" ||
                final_field_value(glonass_reports.front().final_decode, "gnss_constellation") != "GLONASS" ||
                final_field_value(glonass_reports.front().final_decode, "gnss_orbit_model") != "state_vector" ||
                !has_final_field(glonass_reports.front().final_decode, "gnss_satellite_position_ecef_x_m")) {
                std::cerr << "Smoke test failed: GLONASS state-vector reports did not enter the unified GNSS PVT solver.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.81;
            report.demodulation.quality_score = 0.79;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AISGMSK;
            report.frame_parse.fields.push_back({"message_type", "19", 0.90});
            report.frame_parse.fields.push_back({"message_profile", "AIS_Message_Generic", 0.78});
            report.frame_parse.fields.push_back({"mmsi", "412998877", 0.88});
            report.frame_parse.fields.push_back({"vessel_name", "COAST RUNNER", 0.84});
            report.frame_parse.fields.push_back({"station_type", "ClassB_ExtendedPosition", 0.82});
            report.frame_parse.fields.push_back({"assigned_mode_flag", "yes", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ais_classb_extended_report_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ais_classb_extended_navigation_message", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ais_vessel_registry_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "AIS_Message" ||
                final_decode.route_key != "MMSI_412998877_MSG_19" ||
                final_field_value(final_decode, "station_type") != "ClassB_ExtendedPosition" ||
                final_field_value(final_decode, "assigned_mode_flag") != "yes") {
                std::cerr << "Smoke test failed: final decoder did not materialize AIS type-19 deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.82;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AISGMSK;
            report.frame_parse.fields.push_back({"message_type", "21", 0.90});
            report.frame_parse.fields.push_back({"mmsi", "993001234", 0.88});
            report.frame_parse.fields.push_back({"aton_type_hint", "Beacon_Safe_Water", 0.82});
            report.frame_parse.fields.push_back({"aton_name", "SAFE WATER", 0.82});
            report.frame_parse.fields.push_back({"aton_name_extension", "EAST", 0.78});
            report.frame_parse.fields.push_back({"aton_name_full", "SAFE WATER EAST", 0.84});
            report.frame_parse.fields.push_back({"virtual_aid_state", "virtual_aid", 0.78});
            report.frame_parse.fields.push_back({"off_position_indicator", "no", 0.76});
            report.frame_parse.fields.push_back({"station_type", "AidToNavigation", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ais_aton_report_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ais_aid_to_navigation_message", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "ais_aton_registry_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.route_key != "ATON_SAFE WATER EAST" ||
                final_field_value(final_decode, "aton_name_full") != "SAFE WATER EAST" ||
                final_field_value(final_decode, "virtual_aid_state") != "virtual_aid" ||
                final_field_value(final_decode, "final_terminal_reason") != "ais_aton_registry_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize AIS type-21 Aid-to-Navigation result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.81;
            report.demodulation.quality_score = 0.79;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::COSPASSARSATBurst;
            report.frame_parse.fields.push_back({"sync_marker_pattern", "COSPAS_15HEX", 0.84});
            report.frame_parse.fields.push_back({"burst_word0_hex", "0xA5C3", 0.80});
            report.frame_parse.fields.push_back({"burst_fragment_hex", "0xA5C3E19F11223344", 0.74});
            report.frame_parse.fields.push_back({"beacon_identity_fragment_hex", "0xA5C3E19F1122", 0.74});
            report.frame_parse.fields.push_back({"beacon_identity_fragment_15hex", "0xA5C3E19F112233", 0.74});
            report.frame_parse.fields.push_back({"beacon_word_pair_signature", "0xFEED", 0.72});
            report.frame_parse.fields.push_back({"beacon_format_flag", "1", 0.70});
            report.frame_parse.fields.push_back({"beacon_format_name", "long_message_protocol", 0.70});
            report.frame_parse.fields.push_back({"beacon_message_length_class", "long_message", 0.68});
            report.frame_parse.fields.push_back({"beacon_country_code_candidate", "291", 0.68});
            report.frame_parse.fields.push_back({"beacon_country_code_hex", "0x123", 0.68});
            report.frame_parse.fields.push_back({"beacon_protocol_code_candidate", "5", 0.66});
            report.frame_parse.fields.push_back({"beacon_protocol_code_hex", "0x5", 0.66});
            report.frame_parse.fields.push_back({"beacon_serial_fragment_hex", "0x1122", 0.66});
            report.frame_parse.fields.push_back({"beacon_country_protocol_key", "MID291_PROTO5", 0.66});
            report.frame_parse.fields.push_back({"beacon_registry_key", "COSPAS_FMT1_MID291_PROTO5_SER4386", 0.68});
            report.frame_parse.fields.push_back({"beacon_payload_entry_status", "long_message_fragment_entry", 0.64});
            report.frame_parse.fields.push_back({"beacon_registry_status", "registry_key_ready", 0.62});
            report.frame_parse.fields.push_back({"beacon_identity_status", "long_identity_fragment_visible", 0.68});
            report.frame_parse.fields.push_back({"burst_word1_hex", "0xC3E1", 0.74});
            report.frame_parse.fields.push_back({"burst_tail_fragment_hex", "0x33CC", 0.72});
            report.frame_parse.fields.push_back({"deep_decode_stage", "cospas_burst_fragment_parsed", 0.84});
            report.frame_parse.fields.push_back({"deep_decode_scope", "beacon_burst_fragment", 0.80});
            report.frame_parse.fields.push_back({"deep_decode_contract", "cospas_beacon_registry_ready", 0.78});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.84});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                !final_decode.terminal ||
                final_decode.result_type != "COSPAS_Burst" ||
                final_decode.route_key != "COSPAS15_0xA5C3E19F112233" ||
                final_field_value(final_decode, "burst_word0_hex") != "0xA5C3" ||
                final_field_value(final_decode, "burst_word1_hex") != "0xC3E1" ||
                final_field_value(final_decode, "beacon_identity_fragment_hex") != "0xA5C3E19F1122" ||
                final_field_value(final_decode, "beacon_identity_fragment_15hex") != "0xA5C3E19F112233" ||
                final_field_value(final_decode, "beacon_word_pair_signature") != "0xFEED" ||
                final_field_value(final_decode, "beacon_format_name") != "long_message_protocol" ||
                final_field_value(final_decode, "beacon_message_length_class") != "long_message" ||
                final_field_value(final_decode, "beacon_country_code_hex") != "0x123" ||
                final_field_value(final_decode, "beacon_protocol_code_hex") != "0x5" ||
                final_field_value(final_decode, "beacon_serial_fragment_hex") != "0x1122" ||
                final_field_value(final_decode, "beacon_country_protocol_key") != "MID291_PROTO5" ||
                final_field_value(final_decode, "beacon_registry_key") != "COSPAS_FMT1_MID291_PROTO5_SER4386" ||
                final_field_value(final_decode, "beacon_payload_entry_status") != "long_message_fragment_entry" ||
                final_field_value(final_decode, "beacon_registry_status") != "registry_key_ready" ||
                final_field_value(final_decode, "beacon_identity_status") != "long_identity_fragment_visible" ||
                final_field_value(final_decode, "burst_tail_fragment_hex") != "0x33CC" ||
                final_field_value(final_decode, "burst_fragment_hex") != "0xA5C3E19F11223344" ||
                final_field_value(final_decode, "final_terminal_reason") != "cospas_beacon_identity_fragment_ready") {
                std::cerr << "Smoke test failed: final decoder did not materialize COSPAS deep result.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.70;
            report.demodulation.quality_score = 0.62;
            report.protocol.success = true;
            report.protocol.family = vsat::ProtocolFamily::GenericSatcom;
            report.protocol.protocol_name = "Generic_Satcom_Link_candidate";
            report.protocol.confidence = 0.76;
            report.protocol.parsed_fields.push_back({"decoder_plugin_family", "generic_satcom", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_key", "generic_satcom.custom_payload", 0.56});
            report.protocol.parsed_fields.push_back({"decoder_plugin_stage", "protocol_identified_plugin_entry", 0.52});
            report.protocol.parsed_fields.push_back({"decoder_plugin_contract", "plugin.custom_payload.v1", 0.50});
            report.protocol.parsed_fields.push_back({"service_domain_hint", "private_satcom", 0.48});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            if (!final_decode.success ||
                final_decode.terminal ||
                !final_decode.plugin_backed ||
                final_decode.result_type != "Plugin_Task" ||
                final_decode.route_key != "generic_satcom.custom_payload" ||
                !has_final_field(final_decode, "decoder_plugin_contract")) {
                std::cerr << "Smoke test failed: final decoder did not materialize protocol-level plugin task.\n";
                return 1;
            }

            const auto runtime_result = plugin_runtime.finalize(report, final_decode);
            const std::string runtime_status = final_field_value(runtime_result, "plugin_runtime_status");
            if (!runtime_result.success ||
                runtime_status.empty()) {
                std::cerr << "Smoke test failed: plugin runtime did not register generic custom payload task.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::QPSK;
            report.classification.confidence = 0.78;
            report.demodulation.quality_score = 0.76;
            report.protocol.family = vsat::ProtocolFamily::BroadbandVSAT;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::PluginPayloadHandoff;
            report.frame_parse.fields.push_back({"plugin_family", "broadband_vsat", 0.76});
            report.frame_parse.fields.push_back({"plugin_key", "vsat.broadband.packet", 0.74});
            report.frame_parse.fields.push_back({"plugin_stage", "payload_entry_ready", 0.72});
            report.frame_parse.fields.push_back({"payload_fragment_preview_hex", "0x600DF00D", 0.74});
            report.frame_parse.fields.push_back({"decoder_plugin_key", "vsat.broadband.packet", 0.74});
            report.frame_parse.fields.push_back({"decoder_plugin_contract", "plugin.vsat.packet_entry.v1", 0.72});
            report.frame_parse.fields.push_back({"service_hint", "broadband_packet", 0.70});
            report.frame_parse.fields.push_back({"plugin_decode_ready", "yes", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_stage", "payload_packet_fragment_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "broadband_packet_payload", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "plugin.vsat.packet_entry.v1", 0.76});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.80});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            const auto runtime_result = plugin_runtime.finalize(report, final_decode);
            if (!runtime_result.success ||
                !runtime_result.terminal ||
                runtime_result.result_type != "Plugin_BroadbandPacket" ||
                final_field_value(runtime_result, "plugin_runtime_result") != "packet_fragment_decoded" ||
                final_field_value(runtime_result, "plugin_runtime_fragment") != "0x600DF00D") {
                std::cerr << "Smoke test failed: plugin runtime did not execute broadband packet-entry contract.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::Unknown;
            report.classification.confidence = 0.76;
            report.demodulation.quality_score = 0.80;
            report.protocol.family = vsat::ProtocolFamily::OFDMBroadband;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::OFDMBroadbandGrid;
            report.frame_parse.fields.push_back({"provider_hint", "Starlink", 0.82});
            report.frame_parse.fields.push_back({"network_cluster_hint", "Ka_cluster", 0.80});
            report.frame_parse.fields.push_back({"control_word0_hex", "0xBC93", 0.76});
            report.frame_parse.fields.push_back({"decoder_plugin_key", "ofdm.Starlink.Ka.signaling", 0.68});
            report.frame_parse.fields.push_back({"decoder_plugin_contract", "plugin.ofdm.frame_entry.v1", 0.66});
            report.frame_parse.fields.push_back({"plugin_decode_ready", "yes", 0.74});
            report.frame_parse.fields.push_back({"deep_decode_stage", "ofdm_signaling_fragment_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "ofdm_broadband_signaling", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "plugin.ofdm.frame_entry.v1", 0.76});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.80});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            const auto runtime_result = plugin_runtime.finalize(report, final_decode);
            if (!runtime_result.success ||
                !runtime_result.terminal ||
                runtime_result.result_type != "Plugin_OFDMFrameEntry" ||
                final_field_value(runtime_result, "plugin_runtime_status") != "executed" ||
                !has_final_field(runtime_result, "plugin_runtime_control_word0")) {
                std::cerr << "Smoke test failed: plugin runtime did not execute OFDM frame-entry contract.\n";
                return 1;
            }
        }

        {
            vsat::TargetReport report;
            report.classification.type = vsat::ModulationType::BPSK;
            report.classification.confidence = 0.79;
            report.demodulation.quality_score = 0.77;
            report.protocol.family = vsat::ProtocolFamily::AnalogTransponder;
            report.frame_parse.success = true;
            report.frame_parse.path = vsat::DecodePathType::AnalogNarrowbandMonitor;
            report.frame_parse.fields.push_back({"analog_mode_hint", "SSB_voice_monitor", 0.80});
            report.frame_parse.fields.push_back({"monitor_state", "tone_locked", 0.78});
            report.frame_parse.fields.push_back({"monitor_word0_hex", "0x1357", 0.74});
            report.frame_parse.fields.push_back({"decoder_plugin_key", "analog.monitor.ssb", 0.72});
            report.frame_parse.fields.push_back({"decoder_plugin_contract", "plugin.monitor.v1", 0.70});
            report.frame_parse.fields.push_back({"plugin_decode_ready", "yes", 0.76});
            report.frame_parse.fields.push_back({"deep_decode_stage", "analog_monitor_fragment_parsed", 0.82});
            report.frame_parse.fields.push_back({"deep_decode_scope", "analog_subcarrier_monitor", 0.78});
            report.frame_parse.fields.push_back({"deep_decode_contract", "plugin.monitor.v1", 0.76});
            report.frame_parse.fields.push_back({"l4_contract_ready", "yes", 0.80});
            report.sorted = sorter.classify(report);

            const auto final_decode = final_decoder.decode(report);
            const auto runtime_result = plugin_runtime.finalize(report, final_decode);
            if (!runtime_result.success ||
                !runtime_result.terminal ||
                runtime_result.result_type != "Plugin_AnalogMonitor" ||
                final_field_value(runtime_result, "plugin_runtime_result") != "analog_monitor_decoded" ||
                final_field_value(runtime_result, "plugin_runtime_monitor_word0") != "0x1357") {
                std::cerr << "Smoke test failed: plugin runtime did not execute analog monitor contract.\n";
                return 1;
            }
        }
    }

    {
        const vsat::ModulationType direct_cases[] = {
            vsat::ModulationType::BPSK,
            vsat::ModulationType::QPSK,
            vsat::ModulationType::PSK8,
            vsat::ModulationType::QAM16,
        };

        vsat::Demodulator demodulator({512});
        for (const auto modulation : direct_cases) {
            vsat::SynchronizedIQ synchronized_iq;
            synchronized_iq.valid = true;
            synchronized_iq.symbols = direct_test_symbols(modulation);
            synchronized_iq.sample_rate_hz = 1.0e6;
            synchronized_iq.center_frequency_hz = 12.0e9;

            vsat::ParameterEstimate estimate;
            estimate.snr_db = 25.0;

            vsat::ClassificationResult classification;
            classification.type = modulation;
            classification.confidence = 0.95;

            const vsat::DemodulationResult result =
                demodulator.demodulate(synchronized_iq, estimate, classification);
            if (!result.success) {
                std::cerr << "Smoke test failed: direct demodulation returned failure for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.hard_bits != expected_direct_bits(modulation)) {
                std::cerr << "Smoke test failed: direct demod bit mapping mismatch for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.mean_symbol_error > 1.0e-6 || result.evm_rms > 1.0e-3) {
                std::cerr << "Smoke test failed: direct demod metrics should be near zero for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.screened_hard_bits != expected_direct_bits(modulation) ||
                result.accepted_symbols != result.decided_symbols ||
                result.rejected_symbols != 0) {
                std::cerr << "Smoke test failed: direct demod symbol screening should fully accept "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.accepted_run_count != 1 ||
                result.longest_accepted_run_symbols != result.decided_symbols ||
                result.longest_accepted_run_bits != result.screened_hard_bits.size() ||
                result.recommended_run_index != 0 ||
                result.accepted_runs.size() != 1) {
                std::cerr << "Smoke test failed: direct demod run structure should contain one full run for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.frame_sync_candidate_count != 1 ||
                result.frame_sync_candidates.size() != 1 ||
                result.recommended_frame_sync_candidate_index != 0) {
                std::cerr << "Smoke test failed: direct demod frame-sync candidate view should contain one full candidate for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }
            const auto& direct_candidate = result.frame_sync_candidates.front();
            if (direct_candidate.run_index != 0 ||
                direct_candidate.start_symbol != 0 ||
                direct_candidate.end_symbol + 1 != result.decided_symbols ||
                direct_candidate.screened_bit_start != 0 ||
                direct_candidate.screened_bit_end != result.screened_hard_bits.size() ||
                direct_candidate.screened_soft_bit_end != result.screened_soft_bit_metrics.size()) {
                std::cerr << "Smoke test failed: direct demod frame-sync candidate range is inconsistent for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (result.soft_bit_metrics.size() != result.hard_bits.size() ||
                result.screened_soft_bit_metrics.size() != result.screened_hard_bits.size()) {
                std::cerr << "Smoke test failed: direct demod soft bit outputs are inconsistent for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            for (std::size_t bit_index = 0; bit_index < result.hard_bits.size(); ++bit_index) {
                const float metric = result.soft_bit_metrics[bit_index];
                const int bit = result.hard_bits[bit_index];
                if ((bit == 1 && metric < -1.0e-4f) || (bit == 0 && metric > 1.0e-4f)) {
                    std::cerr << "Smoke test failed: direct demod soft bit polarity mismatch for "
                              << vsat::to_string(modulation) << ".\n";
                    return 1;
                }
            }

            if (result.symbol_confidences.size() != result.decided_symbols ||
                result.accepted_symbol_mask.size() != result.decided_symbols ||
                result.mean_symbol_confidence < 0.80 ||
                result.accepted_symbol_ratio < 0.99) {
                std::cerr << "Smoke test failed: direct demod symbol confidence outputs are invalid for "
                          << vsat::to_string(modulation)
                          << " (mean_symbol_confidence=" << result.mean_symbol_confidence
                          << ", accepted_symbol_ratio=" << result.accepted_symbol_ratio
                          << ", decided_symbols=" << result.decided_symbols
                          << ", accepted_symbols=" << result.accepted_symbols
                          << ").\n";
                return 1;
            }

            if (result.mean_bit_confidence < 0.50) {
                std::cerr << "Smoke test failed: direct demod bit confidence should stay high for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }

            if (!result.reliable) {
                std::cerr << "Smoke test failed: direct demod quality gate should pass for "
                          << vsat::to_string(modulation)
                          << " (reliable=" << result.reliable
                          << ", quality_gate=" << result.quality_gate_reason
                          << ", quality_score=" << result.quality_score
                          << ", estimated_ber=" << result.estimated_ber
                          << ").\n";
                return 1;
            }

            if (result.estimated_ser < result.estimated_ber || result.estimated_ber > 0.02) {
                std::cerr << "Smoke test failed: direct demod BER/SER proxy should stay low for "
                          << vsat::to_string(modulation) << ".\n";
                return 1;
            }
        }
    }

    {
        vsat::Demodulator demodulator({256});
        vsat::SynchronizedIQ synchronized_iq;
        synchronized_iq.valid = true;
        synchronized_iq.symbols = {
            {-0.7071f, -0.7071f},
            {-0.7071f, 0.7071f},
            {0.05f, 0.01f},
            {-0.03f, 0.02f},
            {0.7071f, -0.7071f},
            {0.7071f, 0.7071f},
            {0.03f, -0.02f},
            {-0.01f, -0.04f},
        };
        synchronized_iq.sample_rate_hz = 1.0e6;
        synchronized_iq.center_frequency_hz = 12.0e9;
        synchronized_iq.frequency_order_hint = 4;
        synchronized_iq.frequency_coherence = 0.05;
        synchronized_iq.timing_metric = 0.02;

        vsat::ParameterEstimate estimate;
        estimate.snr_db = 1.5;

        vsat::ClassificationResult classification;
        classification.type = vsat::ModulationType::QPSK;
        classification.confidence = 0.70;

        const vsat::DemodulationResult result =
            demodulator.demodulate(synchronized_iq, estimate, classification);
        if (!result.success) {
            std::cerr << "Smoke test failed: degraded demodulation should still produce a result.\n";
            return 1;
        }
        if (result.accepted_symbols >= result.decided_symbols ||
            result.screened_hard_bits.size() >= result.hard_bits.size() ||
            result.screened_soft_bit_metrics.size() >= result.soft_bit_metrics.size()) {
            std::cerr << "Smoke test failed: degraded demodulation should reject some symbols.\n";
            return 1;
        }
        if (result.frame_sync_candidate_count != result.accepted_run_count ||
            result.frame_sync_candidates.empty() ||
            result.recommended_frame_sync_candidate_index < 0 ||
            static_cast<std::size_t>(result.recommended_frame_sync_candidate_index) >= result.frame_sync_candidates.size()) {
            std::cerr << "Smoke test failed: degraded demodulation should expose frame-sync candidate views"
                      << " (accepted_run_count=" << result.accepted_run_count
                      << ", frame_sync_candidate_count=" << result.frame_sync_candidate_count
                      << ", recommended_frame_sync_candidate_index=" << result.recommended_frame_sync_candidate_index
                      << ", accepted_symbols=" << result.accepted_symbols
                      << ").\n";
            return 1;
        }
        if (result.soft_bit_metrics.size() != result.hard_bits.size() ||
            result.screened_soft_bit_metrics.size() != result.screened_hard_bits.size()) {
            std::cerr << "Smoke test failed: degraded demodulation should expose soft bit metrics.\n";
            return 1;
        }
        if (result.reliable || result.quality_score >= 0.45) {
            std::cerr << "Smoke test failed: degraded demodulation should fail the quality gate.\n";
            return 1;
        }
        if (result.quality_gate_reason.find("low_score") == std::string::npos &&
            result.quality_gate_reason.find("high_ber") == std::string::npos &&
            result.quality_gate_reason.find("high_reject_ratio") == std::string::npos &&
            result.quality_gate_reason.find("low_symbol_confidence") == std::string::npos &&
            result.quality_gate_reason.find("low_bit_confidence") == std::string::npos) {
            std::cerr << "Smoke test failed: degraded demodulation should expose gate reasons.\n";
            return 1;
        }
    }

    struct Case {
        vsat::ModulationType expected;
        double offset_hz;
        double bandwidth_hz;
        double peak_power_db;
        std::size_t timing_offset_samples;
        double frequency_offset_hz;
        double phase_offset_rad;
    };

    const Case cases[] = {
        {vsat::ModulationType::BPSK, -220.0e6, 44.0e6, 13.0, 1, 0.35e6, 0.65},
        {vsat::ModulationType::QPSK, -110.0e6, 36.0e6, 15.0, 2, -0.40e6, -0.55},
        {vsat::ModulationType::PSK8, 40.0e6, 30.0e6, 16.0, 3, 0.55e6, 0.35},
        {vsat::ModulationType::APSK16, 105.0e6, 34.0e6, 18.0, 1, -0.50e6, -0.25},
        {vsat::ModulationType::APSK32, 170.0e6, 28.0e6, 20.0, 2, 0.85e6, 0.45},
        {vsat::ModulationType::QAM16, 150.0e6, 32.0e6, 17.0, 2, -0.30e6, -0.40},
    };

    vsat::AnalyzerPipeline pipeline;

    for (const auto& test_case : cases) {
        vsat::SyntheticSpectrumConfig config;
        config.bins = 512;
        config.sample_rate_hz = 1.0e9;
        config.center_frequency_hz = 12.0e9;
        config.noise_floor_db = -68.0;
        config.noise_jitter_db = 1.2;
        config.carriers = {{
            test_case.offset_hz,
            test_case.bandwidth_hz,
            test_case.peak_power_db,
            test_case.expected,
            384,
            4,
            test_case.timing_offset_samples,
            test_case.frequency_offset_hz,
            test_case.phase_offset_rad
        }};

        const vsat::SpectrumFrame frame = vsat::generate_synthetic_spectrum(config);
        const auto reports = pipeline.analyze(frame);

        if (reports.empty()) {
            std::cerr << "Smoke test failed: no detections for " << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        const auto& report = reports.front();
        if (!report.constellation_features.has_iq) {
            std::cerr << "Smoke test failed: IQ features missing for " << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.constellation_features.timing_metric <= 0.0) {
            std::cerr << "Smoke test failed: timing metric not computed for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.parameters.bandwidth_hz <= 0.0 || report.parameters.snr_db < 4.0) {
            std::cerr << "Smoke test failed: invalid parameters for " << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (!report.demodulation.success || report.demodulation.hard_bits.empty()) {
            std::cerr << "Smoke test failed: real demodulation did not produce bits for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.note.find("Placeholder") != std::string::npos) {
            std::cerr << "Smoke test failed: placeholder demodulation note still present for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        const int bits_per_symbol = expected_bits_per_symbol(test_case.expected);
        if (bits_per_symbol > 0 &&
            (report.demodulation.hard_bits.size() % static_cast<std::size_t>(bits_per_symbol)) != 0) {
            std::cerr << "Smoke test failed: demodulated bit count is inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.bits_per_symbol != bits_per_symbol ||
            report.demodulation.decided_symbols == 0 ||
            report.demodulation.symbol_indices.empty()) {
            std::cerr << "Smoke test failed: demodulation quality fields are incomplete for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.mean_symbol_error <= 0.0 ||
            report.demodulation.evm_rms <= 0.0 ||
            report.demodulation.mean_decision_margin < 0.0) {
            std::cerr << "Smoke test failed: demodulation quality metrics are invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.estimated_ser < report.demodulation.estimated_ber ||
            report.demodulation.quality_score <= 0.0 ||
            report.demodulation.quality_gate_reason.empty()) {
            std::cerr << "Smoke test failed: demodulation gate outputs are incomplete for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.soft_bit_metrics.size() != report.demodulation.hard_bits.size() ||
            report.demodulation.screened_soft_bit_metrics.size() != report.demodulation.screened_hard_bits.size() ||
            report.demodulation.mean_bit_confidence < 0.0 ||
            report.demodulation.mean_bit_confidence > 1.0) {
            std::cerr << "Smoke test failed: soft bit outputs are inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        std::size_t run_symbol_sum = 0;
        std::size_t run_bit_sum = 0;
        std::size_t max_run_symbols = 0;
        for (std::size_t run_index = 0; run_index < report.demodulation.accepted_runs.size(); ++run_index) {
            const auto& run = report.demodulation.accepted_runs[run_index];
            run_symbol_sum += run.symbol_count;
            run_bit_sum += run.hard_bits.size();
            max_run_symbols = std::max(max_run_symbols, run.symbol_count);
            if (run.symbol_count == 0 ||
                run.end_symbol < run.start_symbol ||
                run.hard_bits.size() != run.soft_bit_metrics.size() ||
                run.mean_symbol_confidence < 0.0 ||
                run.mean_symbol_confidence > 1.0 ||
                run.mean_bit_confidence < 0.0 ||
                run.mean_bit_confidence > 1.0) {
                std::cerr << "Smoke test failed: accepted run metadata is invalid for "
                          << vsat::to_string(test_case.expected) << ".\n";
                return 1;
            }
        }
        if (run_symbol_sum != report.demodulation.accepted_symbols ||
            run_bit_sum != report.demodulation.screened_hard_bits.size() ||
            report.demodulation.accepted_run_count != report.demodulation.accepted_runs.size() ||
            max_run_symbols != report.demodulation.longest_accepted_run_symbols ||
            report.demodulation.longest_accepted_run_bits < report.demodulation.longest_accepted_run_symbols) {
            std::cerr << "Smoke test failed: accepted run summary is inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (!report.demodulation.accepted_runs.empty() &&
            (report.demodulation.recommended_run_index < 0 ||
             static_cast<std::size_t>(report.demodulation.recommended_run_index) >= report.demodulation.accepted_runs.size())) {
            std::cerr << "Smoke test failed: recommended accepted run index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.frame_sync_candidate_count != report.demodulation.frame_sync_candidates.size() ||
            report.demodulation.frame_sync_candidate_count != report.demodulation.accepted_run_count) {
            std::cerr << "Smoke test failed: frame-sync candidate count is inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        std::size_t candidate_bit_offset = 0;
        std::size_t candidate_soft_bit_offset = 0;
        for (std::size_t candidate_index = 0;
             candidate_index < report.demodulation.frame_sync_candidates.size();
             ++candidate_index) {
            const auto& candidate = report.demodulation.frame_sync_candidates[candidate_index];
            if (candidate.run_index < 0 ||
                static_cast<std::size_t>(candidate.run_index) >= report.demodulation.accepted_runs.size()) {
                std::cerr << "Smoke test failed: frame-sync candidate run index is invalid for "
                          << vsat::to_string(test_case.expected) << ".\n";
                return 1;
            }
            const auto& run = report.demodulation.accepted_runs[static_cast<std::size_t>(candidate.run_index)];
            if (candidate.start_symbol != run.start_symbol ||
                candidate.end_symbol != run.end_symbol ||
                candidate.symbol_count != run.symbol_count ||
                candidate.screened_bit_start != candidate_bit_offset ||
                candidate.screened_soft_bit_start != candidate_soft_bit_offset ||
                candidate.screened_bit_end < candidate.screened_bit_start ||
                candidate.screened_soft_bit_end < candidate.screened_soft_bit_start ||
                candidate.screened_bit_end - candidate.screened_bit_start != run.hard_bits.size() ||
                candidate.screened_soft_bit_end - candidate.screened_soft_bit_start != run.soft_bit_metrics.size() ||
                candidate.candidate_score <= 0.0 ||
                candidate.mean_symbol_confidence < 0.0 ||
                candidate.mean_symbol_confidence > 1.0 ||
                candidate.mean_bit_confidence < 0.0 ||
                candidate.mean_bit_confidence > 1.0) {
                std::cerr << "Smoke test failed: frame-sync candidate metadata is invalid for "
                          << vsat::to_string(test_case.expected) << ".\n";
                return 1;
            }
            candidate_bit_offset = candidate.screened_bit_end;
            candidate_soft_bit_offset = candidate.screened_soft_bit_end;
        }
        if (candidate_bit_offset != report.demodulation.screened_hard_bits.size() ||
            candidate_soft_bit_offset != report.demodulation.screened_soft_bit_metrics.size()) {
            std::cerr << "Smoke test failed: frame-sync candidate offsets do not cover screened outputs for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (!report.demodulation.frame_sync_candidates.empty() &&
            (report.demodulation.recommended_frame_sync_candidate_index < 0 ||
             static_cast<std::size_t>(report.demodulation.recommended_frame_sync_candidate_index) >= report.demodulation.frame_sync_candidates.size())) {
            std::cerr << "Smoke test failed: recommended frame-sync candidate index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (report.demodulation.symbol_confidences.size() != report.demodulation.decided_symbols ||
            report.demodulation.accepted_symbol_mask.size() != report.demodulation.decided_symbols ||
            report.demodulation.accepted_symbols + report.demodulation.rejected_symbols != report.demodulation.decided_symbols ||
            report.demodulation.accepted_symbol_ratio < 0.0 ||
            report.demodulation.accepted_symbol_ratio > 1.0 ||
            report.demodulation.mean_symbol_confidence < 0.0 ||
            report.demodulation.mean_symbol_confidence > 1.0) {
            std::cerr << "Smoke test failed: symbol screening fields are inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (!report.demodulation.screened_hard_bits.empty() &&
            bits_per_symbol > 0 &&
            (report.demodulation.screened_hard_bits.size() % static_cast<std::size_t>(bits_per_symbol)) != 0) {
            std::cerr << "Smoke test failed: screened bit count is inconsistent for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        const double frequency_error_hz =
            std::abs(report.constellation_features.frequency_offset_hz - test_case.frequency_offset_hz);
        if (frequency_error_hz > frequency_offset_tolerance_hz(test_case.expected)) {
            std::cerr << "Smoke test failed: frequency offset estimate error too large for "
                      << vsat::to_string(test_case.expected)
                      << " (expected=" << test_case.frequency_offset_hz
                      << ", estimated=" << report.constellation_features.frequency_offset_hz
                      << ", coherence=" << report.constellation_features.frequency_coherence
                      << ").\n";
            return 1;
        }

        if (report.classification.type != test_case.expected) {
            std::cerr << "Smoke test failed: expected " << vsat::to_string(test_case.expected)
                      << " but got " << vsat::to_string(report.classification.type)
                      << " (frequency_offset_hz=" << report.constellation_features.frequency_offset_hz
                      << ", frequency_coherence=" << report.constellation_features.frequency_coherence
                      << " (timing_phase=" << report.constellation_features.timing_phase
                      << ", phase_order_hint=" << report.constellation_features.phase_order_hint
                      << ", amplitude_std=" << report.constellation_features.amplitude_std
                      << ", amplitude_peak_count=" << report.constellation_features.amplitude_peak_count
                      << ", phase_bin_count=" << report.constellation_features.phase_bin_count
                      << ", radial_bin_count=" << report.constellation_features.radial_bin_count
                      << ", mse_bpsk=" << report.constellation_features.mse_bpsk
                      << ", mse_qpsk=" << report.constellation_features.mse_qpsk
                      << ", mse_8psk=" << report.constellation_features.mse_8psk
                      << ", mse_16apsk=" << report.constellation_features.mse_16apsk
                      << ", mse_32apsk=" << report.constellation_features.mse_32apsk
                      << ", mse_16qam=" << report.constellation_features.mse_16qam
                      << ", mse_64qam=" << report.constellation_features.mse_64qam
                      << ").\n";
            return 1;
        }

        if (!report.protocol.success ||
            report.protocol.family != expected_protocol_family(test_case.expected) ||
            report.protocol.protocol_name.empty() ||
            report.protocol.parser_name.empty() ||
            !report.protocol.handoff.valid ||
            report.protocol.handoff.bit_count == 0 ||
            report.protocol.signal_matches.empty() ||
            report.protocol.recommended_signal_match_index < 0 ||
            report.protocol.recommended_waveform_candidate_index < -1 ||
            report.protocol.recommended_decode_plan_index < -1 ||
            report.protocol.summary_fields.empty() ||
            report.protocol.parsed_fields.empty()) {
            std::cerr << "Smoke test failed: protocol parsing outputs are incomplete for "
                      << vsat::to_string(test_case.expected)
                      << " (family=" << vsat::to_string(report.protocol.family)
                      << ", name=" << report.protocol.protocol_name
                      << ", parser=" << report.protocol.parser_name
                      << ", handoff_valid=" << report.protocol.handoff.valid
                      << ", handoff_bits=" << report.protocol.handoff.bit_count
                      << ", signal_matches=" << report.protocol.signal_matches.size()
                      << ", recommended_signal_match_index=" << report.protocol.recommended_signal_match_index
                      << ", waveform_candidates=" << report.protocol.waveform_candidates.size()
                      << ", recommended_waveform_candidate_index=" << report.protocol.recommended_waveform_candidate_index
                      << ", decode_plans=" << report.protocol.decode_plans.size()
                      << ", recommended_decode_plan_index=" << report.protocol.recommended_decode_plan_index
                      << ", summary_fields=" << report.protocol.summary_fields.size()
                      << ", parsed_fields=" << report.protocol.parsed_fields.size()
                      << ").\n";
            return 1;
        }

        if (report.protocol.handoff.candidate_index >= 0 &&
            static_cast<std::size_t>(report.protocol.handoff.candidate_index) >=
                report.demodulation.frame_sync_candidates.size()) {
            std::cerr << "Smoke test failed: protocol handoff candidate index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (static_cast<std::size_t>(report.protocol.recommended_signal_match_index) >=
            report.protocol.signal_matches.size()) {
            std::cerr << "Smoke test failed: protocol signal match index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (!report.protocol.waveform_candidates.empty() &&
            static_cast<std::size_t>(report.protocol.recommended_waveform_candidate_index) >=
                report.protocol.waveform_candidates.size()) {
            std::cerr << "Smoke test failed: protocol waveform candidate index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (!report.protocol.decode_plans.empty() &&
            static_cast<std::size_t>(report.protocol.recommended_decode_plan_index) >=
                report.protocol.decode_plans.size()) {
            std::cerr << "Smoke test failed: protocol decode plan index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
        if (!report.frame_sync.matches.empty() &&
            (report.frame_sync.recommended_match_index < 0 ||
             static_cast<std::size_t>(report.frame_sync.recommended_match_index) >=
                 report.frame_sync.matches.size())) {
            std::cerr << "Smoke test failed: frame sync match index is invalid for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }

        if (!report.final_decode.success ||
            report.final_decode.result_type.empty() ||
            report.final_decode.stage.empty() ||
            report.final_decode.note.empty()) {
            std::cerr << "Smoke test failed: final decode outputs are incomplete for "
                      << vsat::to_string(test_case.expected) << ".\n";
            return 1;
        }
    }

    {
        const std::vector<vsat::FrameTargetReports> frames = {
            {0, 0.000000, {
                make_scan_report(12.0000e9, 0.80e6, 10.0, vsat::ModulationType::BPSK),
                make_scan_report(12.0012e9, 0.70e6, 9.0, vsat::ModulationType::BPSK)
            }},
            {1, 0.000050, {
                make_scan_report(12.0005e9, 0.85e6, 11.0, vsat::ModulationType::BPSK)
            }},
            {2, 0.000100, {
                make_scan_report(12.0003e9, 0.78e6, 10.5, vsat::ModulationType::BPSK)
            }}
        };

        const vsat::ScanMergeResult merged = vsat::merge_scan_detections(frames);
        if (merged.merged_frames.size() != 3) {
            std::cerr << "Smoke test failed: scan merge did not preserve frame count.\n";
            return 1;
        }
        if (merged.merged_frames.front().reports.size() != 1) {
            std::cerr << "Smoke test failed: within-frame merge did not collapse adjacent detections.\n";
            return 1;
        }
        if (merged.tracks.size() != 1) {
            std::cerr << "Smoke test failed: cross-frame merge did not produce one stable track.\n";
            return 1;
        }
        if (merged.tracks.front().hit_count != 3 ||
            merged.tracks.front().modulation_type != vsat::ModulationType::BPSK) {
            std::cerr << "Smoke test failed: merged track summary is inconsistent.\n";
            return 1;
        }
    }

    {
        vsat::SyntheticSpectrumConfig config;
        config.bins = 512;
        config.sample_rate_hz = 1.0e9;
        config.center_frequency_hz = 12.0e9;
        config.noise_floor_db = -68.0;
        config.noise_jitter_db = 1.2;
        config.carriers = {{
            -180.0e6,
            48.0e6,
            16.0,
            vsat::ModulationType::BPSK,
            256,
            4,
            1,
            0.35e6,
            0.65
        }};

        const vsat::SpectrumFrame synthetic_frame = vsat::generate_synthetic_spectrum(config);
        const auto& iq_samples = synthetic_frame.iq_slices.front().samples;

        const std::filesystem::path temp_path =
            std::filesystem::current_path() / "build" / "smoke_iq_f32le.bin";
        std::filesystem::create_directories(temp_path.parent_path());
        {
            std::ofstream output(temp_path, std::ios::binary);
            if (!output) {
                std::cerr << "Smoke test failed: could not create temporary IQ file.\n";
                return 1;
            }

            for (const auto& sample : iq_samples) {
                const float i = sample.real();
                const float q = sample.imag();
                output.write(reinterpret_cast<const char*>(&i), sizeof(float));
                output.write(reinterpret_cast<const char*>(&q), sizeof(float));
            }
        }

        const vsat::IQSlice loaded_slice = vsat::load_iq_f32le_file({
            temp_path.string(),
            synthetic_frame.iq_slices.front().sample_rate_hz,
            synthetic_frame.iq_slices.front().center_frequency_hz,
            synthetic_frame.iq_slices.front().samples_per_symbol,
            0
        });
        const vsat::SpectrumFrame loaded_frame = vsat::build_spectrum_frame_from_iq(
            loaded_slice,
            vsat::SpectrumBuildConfig{512, 128, true});
        const auto loaded_reports = pipeline.analyze(loaded_frame);
        const auto scan_frames = vsat::build_spectrum_frames_from_iq(
            loaded_slice,
            vsat::SpectrumBuildConfig{512, 128, false});
        std::vector<vsat::FrameTargetReports> scan_frame_reports;

        std::filesystem::remove(temp_path);

        if (loaded_reports.empty()) {
            std::cerr << "Smoke test failed: IQ file input path produced no detections for BPSK.\n";
            return 1;
        }

        if (loaded_reports.front().classification.type != vsat::ModulationType::BPSK) {
            std::cerr << "Smoke test failed: IQ file input path expected BPSK but got "
                      << vsat::to_string(loaded_reports.front().classification.type)
                      << " (snr_db=" << loaded_reports.front().parameters.snr_db
                      << ", frequency_offset_hz=" << loaded_reports.front().constellation_features.frequency_offset_hz
                      << ", timing_phase=" << loaded_reports.front().constellation_features.timing_phase
                      << ", phase_order_hint=" << loaded_reports.front().constellation_features.phase_order_hint
                      << ", amplitude_std=" << loaded_reports.front().constellation_features.amplitude_std
                      << ", amplitude_peak_count=" << loaded_reports.front().constellation_features.amplitude_peak_count
                      << ", mse_bpsk=" << loaded_reports.front().constellation_features.mse_bpsk
                      << ", mse_qpsk=" << loaded_reports.front().constellation_features.mse_qpsk
                      << ").\n";
            return 1;
        }

        if (!loaded_reports.front().demodulation.success ||
            loaded_reports.front().demodulation.hard_bits.empty()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce demodulated bits.\n";
            return 1;
        }

        if (loaded_reports.front().demodulation.decided_symbols == 0 ||
            loaded_reports.front().demodulation.evm_rms <= 0.0) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce demodulation metrics.\n";
            return 1;
        }

        if (loaded_reports.front().demodulation.quality_score <= 0.0 ||
            loaded_reports.front().demodulation.quality_gate_reason.empty()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce quality gate outputs.\n";
            return 1;
        }

        if (loaded_reports.front().demodulation.soft_bit_metrics.size() !=
                loaded_reports.front().demodulation.hard_bits.size() ||
            loaded_reports.front().demodulation.screened_soft_bit_metrics.size() !=
                loaded_reports.front().demodulation.screened_hard_bits.size()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce soft bit outputs.\n";
            return 1;
        }

        if (loaded_reports.front().demodulation.symbol_confidences.size() !=
                loaded_reports.front().demodulation.decided_symbols ||
            loaded_reports.front().demodulation.accepted_symbol_mask.size() !=
                loaded_reports.front().demodulation.decided_symbols) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce symbol screening metadata.\n";
            return 1;
        }

        if (loaded_reports.front().demodulation.accepted_run_count !=
            loaded_reports.front().demodulation.accepted_runs.size()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce accepted run metadata.\n";
            return 1;
        }
        if (loaded_reports.front().demodulation.frame_sync_candidate_count !=
            loaded_reports.front().demodulation.frame_sync_candidates.size()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce frame-sync candidate metadata.\n";
            return 1;
        }
        if (!loaded_reports.front().protocol.success ||
            loaded_reports.front().protocol.family == vsat::ProtocolFamily::Unknown ||
            !loaded_reports.front().protocol.handoff.valid ||
            loaded_reports.front().protocol.signal_matches.empty()) {
            std::cerr << "Smoke test failed: float32 IQ file path did not produce a valid protocol handoff.\n";
            return 1;
        }

        bool scan_detected_bpsk = false;
        for (std::size_t frame_index = 0; frame_index < scan_frames.size(); ++frame_index) {
            const auto& scan_frame = scan_frames[frame_index];
            const auto reports = pipeline.analyze(scan_frame);
            if (!reports.empty() &&
                reports.front().classification.type == vsat::ModulationType::BPSK) {
                scan_detected_bpsk = true;
            }
            scan_frame_reports.push_back({frame_index, scan_frame.timestamp_s, reports});
        }

        if (!scan_detected_bpsk) {
            std::cerr << "Smoke test failed: sliding spectrum scan did not recover BPSK from float32 IQ.\n";
            return 1;
        }

        const vsat::ScanMergeResult merged_scan = vsat::merge_scan_detections(scan_frame_reports);
        if (merged_scan.tracks.empty()) {
            std::cerr << "Smoke test failed: scan merge did not produce any stable track from float32 IQ.\n";
            return 1;
        }
    }

    {
        vsat::SyntheticSpectrumConfig config;
        config.bins = 512;
        config.sample_rate_hz = 1.0e9;
        config.center_frequency_hz = 12.0e9;
        config.noise_floor_db = -68.0;
        config.noise_jitter_db = 1.2;
        config.carriers = {{
            90.0e6,
            36.0e6,
            17.0,
            vsat::ModulationType::QAM16,
            256,
            4,
            2,
            -0.30e6,
            -0.40
        }};

        const vsat::SpectrumFrame synthetic_frame = vsat::generate_synthetic_spectrum(config);
        const auto& iq_samples = synthetic_frame.iq_slices.front().samples;

        const std::filesystem::path temp_path =
            std::filesystem::current_path() / "build" / "smoke_iq_i16le.bin";
        std::filesystem::create_directories(temp_path.parent_path());
        {
            std::ofstream output(temp_path, std::ios::binary);
            if (!output) {
                std::cerr << "Smoke test failed: could not create temporary int16 IQ file.\n";
                return 1;
            }

            for (const auto& sample : iq_samples) {
                const float clamped_i = std::max(-1.0f, std::min(0.9999695f, sample.real()));
                const float clamped_q = std::max(-1.0f, std::min(0.9999695f, sample.imag()));
                const std::int16_t i = static_cast<std::int16_t>(clamped_i * 32768.0f);
                const std::int16_t q = static_cast<std::int16_t>(clamped_q * 32768.0f);
                output.write(reinterpret_cast<const char*>(&i), sizeof(std::int16_t));
                output.write(reinterpret_cast<const char*>(&q), sizeof(std::int16_t));
            }
        }

        const vsat::IQSlice loaded_slice = vsat::load_iq_i16le_file({
            temp_path.string(),
            synthetic_frame.iq_slices.front().sample_rate_hz,
            synthetic_frame.iq_slices.front().center_frequency_hz,
            synthetic_frame.iq_slices.front().samples_per_symbol,
            0
        });
        const vsat::SpectrumFrame loaded_frame = vsat::build_spectrum_frame_from_iq(
            loaded_slice,
            vsat::SpectrumBuildConfig{512, 128, true});
        const auto reports = pipeline.analyze(loaded_frame);

        std::filesystem::remove(temp_path);

        if (reports.empty()) {
            std::cerr << "Smoke test failed: int16 IQ file input path produced no detections for QAM16.\n";
            return 1;
        }

        if (reports.front().classification.type != vsat::ModulationType::QAM16) {
            std::cerr << "Smoke test failed: int16 IQ file input path expected 16QAM but got "
                      << vsat::to_string(reports.front().classification.type)
                      << " (snr_db=" << reports.front().parameters.snr_db
                      << ", frequency_offset_hz=" << reports.front().constellation_features.frequency_offset_hz
                      << ", timing_phase=" << reports.front().constellation_features.timing_phase
                      << ", phase_order_hint=" << reports.front().constellation_features.phase_order_hint
                      << ", amplitude_std=" << reports.front().constellation_features.amplitude_std
                      << ", amplitude_peak_count=" << reports.front().constellation_features.amplitude_peak_count
                      << ", radial_bin_count=" << reports.front().constellation_features.radial_bin_count
                      << ", mse_16qam=" << reports.front().constellation_features.mse_16qam
                      << ", mse_64qam=" << reports.front().constellation_features.mse_64qam
                      << ").\n";
            return 1;
        }

        if (!reports.front().demodulation.success || reports.front().demodulation.hard_bits.empty()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce demodulated bits.\n";
            return 1;
        }

        if (reports.front().demodulation.decided_symbols == 0 ||
            reports.front().demodulation.evm_rms <= 0.0) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce demodulation metrics.\n";
            return 1;
        }

        if (reports.front().demodulation.quality_score <= 0.0 ||
            reports.front().demodulation.quality_gate_reason.empty()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce quality gate outputs.\n";
            return 1;
        }

        if (reports.front().demodulation.soft_bit_metrics.size() !=
                reports.front().demodulation.hard_bits.size() ||
            reports.front().demodulation.screened_soft_bit_metrics.size() !=
                reports.front().demodulation.screened_hard_bits.size()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce soft bit outputs.\n";
            return 1;
        }

        if (reports.front().demodulation.symbol_confidences.size() !=
                reports.front().demodulation.decided_symbols ||
            reports.front().demodulation.accepted_symbol_mask.size() !=
                reports.front().demodulation.decided_symbols) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce symbol screening metadata.\n";
            return 1;
        }

        if (reports.front().demodulation.accepted_run_count !=
            reports.front().demodulation.accepted_runs.size()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce accepted run metadata.\n";
            return 1;
        }
        if (reports.front().demodulation.frame_sync_candidate_count !=
            reports.front().demodulation.frame_sync_candidates.size()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce frame-sync candidate metadata.\n";
            return 1;
        }
        if (!reports.front().protocol.success ||
            reports.front().protocol.family == vsat::ProtocolFamily::Unknown ||
            !reports.front().protocol.handoff.valid ||
            reports.front().protocol.signal_matches.empty()) {
            std::cerr << "Smoke test failed: int16 IQ file path did not produce a valid protocol handoff.\n";
            return 1;
        }
    }

    std::cout << "Smoke test passed for BPSK/QPSK/8PSK/16APSK/32APSK/16QAM cases.\n";
    return 0;
}
