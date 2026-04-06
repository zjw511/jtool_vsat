#include "vsat/core/gnss_navigation_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <limits>
#include <sstream>

namespace vsat {
namespace {

constexpr double kSpeedOfLightMps = 299792458.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGpsMuM3PerS2 = 3.986005e14;
constexpr double kEarthRotationRadPerS = 7.2921151467e-5;
constexpr double kRelativisticF = -4.442807633e-10;
constexpr double kWgs84SemiMajorAxisM = 6378137.0;
constexpr double kWgs84Flattening = 1.0 / 298.257223563;
constexpr double kWgs84SemiMinorAxisM = kWgs84SemiMajorAxisM * (1.0 - kWgs84Flattening);
constexpr double kMaxTowSeparationS = 12.0;

std::string lowercase(std::string value);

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

std::string format_decimal(double value, int precision) {
    std::ostringstream stream;
    stream.setf(std::ios::fixed);
    stream.precision(precision);
    stream << value;
    return stream.str();
}

std::string yes_no(bool value) {
    return value ? "yes" : "no";
}

bool truthy_flag(const std::string& value) {
    const std::string normalized = lowercase(value);
    return normalized == "yes" || normalized == "true" || normalized == "1" ||
           normalized == "ready" || normalized == "complete" || normalized == "ok";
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

const ProtocolField* find_field(const std::vector<ProtocolField>& fields, const std::string& name) {
    for (const auto& field : fields) {
        if (field.name == name) {
            return &field;
        }
    }
    return nullptr;
}

std::string field_value(const std::vector<ProtocolField>& fields, const std::string& name) {
    if (const ProtocolField* field = find_field(fields, name)) {
        return field->value;
    }
    return "";
}

std::string field_value_any(
    const std::vector<ProtocolField>& fields,
    std::initializer_list<const char*> names) {
    for (const char* name : names) {
        const std::string value = field_value(fields, name);
        if (!value.empty()) {
            return value;
        }
    }
    return "";
}

void upsert_field(std::vector<ProtocolField>& fields, const std::string& name, const std::string& value, double confidence) {
    if (value.empty()) {
        return;
    }
    for (auto& field : fields) {
        if (field.name == name) {
            const bool take_new = field.value.empty() || clamp01(confidence) >= clamp01(field.confidence);
            if (take_new) {
                field.value = value;
                field.confidence = clamp01(confidence);
            }
            return;
        }
    }
    fields.push_back(make_field(name, value, confidence));
}

void upsert_field(std::vector<ProtocolField>& fields, const ProtocolField& field) {
    upsert_field(fields, field.name, field.value, field.confidence);
}

bool parse_double_value(const std::string& text, double& value) {
    if (text.empty()) {
        return false;
    }
    try {
        std::size_t consumed = 0;
        value = std::stod(text, &consumed);
        return consumed > 0;
    } catch (...) {
        return false;
    }
}

bool parse_int_value(const std::string& text, int& value) {
    if (text.empty()) {
        return false;
    }
    try {
        std::size_t consumed = 0;
        value = std::stoi(text, &consumed);
        return consumed > 0;
    } catch (...) {
        return false;
    }
}

bool parse_double_any(
    const std::vector<ProtocolField>& fields,
    std::initializer_list<const char*> names,
    double& value) {
    for (const char* name : names) {
        if (parse_double_value(field_value(fields, name), value)) {
            return true;
        }
    }
    return false;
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

std::string normalized_prn_label(const std::string& value) {
    if (value.empty()) {
        return "";
    }
    std::string label;
    label.reserve(value.size());
    for (char ch : value) {
        if (std::isalnum(static_cast<unsigned char>(ch))) {
            label.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
        }
    }
    return label;
}

int extract_prn_number(const std::string& prn_label) {
    std::string digits;
    for (char ch : prn_label) {
        if (std::isdigit(static_cast<unsigned char>(ch))) {
            digits.push_back(ch);
        }
    }
    if (digits.empty()) {
        return 0;
    }
    try {
        return std::stoi(digits);
    } catch (...) {
        return 0;
    }
}

bool is_supported_gnss_report(const TargetReport& report) {
    if (!report.frame_parse.success || report.frame_parse.path != DecodePathType::NavigationSpreadAcquisition) {
        return false;
    }
    if (!merged_field_value(report, "gnss_orbit_model").empty()) {
        return true;
    }
    const std::string constellation = merged_field_value(report, "constellation_hint");
    const std::string message_family = merged_field_value(report, "message_family_hint");
    const std::string nav_family = merged_field_value(report, "nav_message_word_family");
    return contains_token_ci(constellation, "gps") ||
           contains_token_ci(constellation, "galileo") ||
           contains_token_ci(constellation, "beidou") ||
           contains_token_ci(constellation, "glonass") ||
           contains_token_ci(message_family, "gps") ||
           contains_token_ci(message_family, "galileo") ||
           contains_token_ci(message_family, "beidou") ||
           contains_token_ci(message_family, "glonass") ||
           contains_token_ci(nav_family, "gps_lnav");
}

double wrap_gps_time(double delta_s) {
    constexpr double kHalfWeekS = 302400.0;
    constexpr double kFullWeekS = 604800.0;
    while (delta_s > kHalfWeekS) {
        delta_s -= kFullWeekS;
    }
    while (delta_s < -kHalfWeekS) {
        delta_s += kFullWeekS;
    }
    return delta_s;
}

bool has_required_kepler_ephemeris(const std::vector<ProtocolField>& fields) {
    return !field_value_any(fields, {"gnss_toc_s", "gps_toc_s"}).empty() &&
           !field_value_any(fields, {"gnss_group_delay_s", "gps_tgd_s"}).empty() &&
           !field_value_any(fields, {"gnss_clock_bias_s", "gps_clock_bias_s"}).empty() &&
           !field_value_any(fields, {"gnss_clock_drift_sps", "gps_clock_drift_sps"}).empty() &&
           !field_value_any(fields, {"gnss_clock_drift_rate_sps2", "gps_clock_drift_rate_sps2"}).empty() &&
           !field_value_any(fields, {"gnss_crs_m", "gps_crs_m"}).empty() &&
           !field_value_any(fields, {"gnss_delta_n_rad_s", "gps_delta_n_rad_s"}).empty() &&
           !field_value_any(fields, {"gnss_mean_anomaly_rad", "gps_mean_anomaly_rad"}).empty() &&
           !field_value_any(fields, {"gnss_cuc_rad", "gps_cuc_rad"}).empty() &&
           !field_value_any(fields, {"gnss_eccentricity", "gps_eccentricity"}).empty() &&
           !field_value_any(fields, {"gnss_cus_rad", "gps_cus_rad"}).empty() &&
           (!field_value_any(fields, {"gnss_semi_major_axis_m", "gps_semi_major_axis_m"}).empty() ||
            !field_value_any(fields, {"gnss_sqrt_a_sqrtm", "gps_sqrt_a_sqrtm"}).empty()) &&
           !field_value_any(fields, {"gnss_toe_s", "gps_toe_s"}).empty() &&
           !field_value_any(fields, {"gnss_cic_rad", "gps_cic_rad"}).empty() &&
           !field_value_any(fields, {"gnss_right_ascension_rad", "gps_omega0_rad"}).empty() &&
           !field_value_any(fields, {"gnss_cis_rad", "gps_cis_rad"}).empty() &&
           !field_value_any(fields, {"gnss_inclination_rad", "gps_i0_rad"}).empty() &&
           !field_value_any(fields, {"gnss_crc_m", "gps_crc_m"}).empty() &&
           !field_value_any(fields, {"gnss_argument_of_perigee_rad", "gps_omega_rad"}).empty() &&
           !field_value_any(fields, {"gnss_right_ascension_rate_rad_s", "gps_omega_dot_rad_s"}).empty() &&
           !field_value_any(fields, {"gnss_inclination_rate_rad_s", "gps_idot_rad_s"}).empty();
}

bool has_required_state_vector_ephemeris(const std::vector<ProtocolField>& fields) {
    static const char* required_fields[] = {
        "gnss_ephemeris_epoch_s",
        "gnss_position_ecef_x_m",
        "gnss_position_ecef_y_m",
        "gnss_position_ecef_z_m",
        "gnss_velocity_ecef_x_mps",
        "gnss_velocity_ecef_y_mps",
        "gnss_velocity_ecef_z_mps",
        "gnss_clock_bias_s",
        "gnss_clock_drift_sps",
    };
    for (const char* name : required_fields) {
        if (field_value(fields, name).empty()) {
            return false;
        }
    }
    return true;
}

std::string orbit_model_from_fields(const std::vector<ProtocolField>& fields, const std::string& constellation_hint) {
    std::string model = lowercase(field_value_any(fields, {"gnss_orbit_model"}));
    if (!model.empty()) {
        return model;
    }
    if (has_required_state_vector_ephemeris(fields) || contains_token_ci(constellation_hint, "glonass")) {
        if (has_required_state_vector_ephemeris(fields)) {
            return "state_vector";
        }
    }
    if (has_required_kepler_ephemeris(fields)) {
        return "kepler_broadcast";
    }
    return "";
}

struct SatelliteState {
    bool valid = false;
    std::string satellite_key;
    std::string prn_label;
    int prn = 0;
    double tow_s = 0.0;
    double pseudorange_m = 0.0;
    double range_rate_mps = 0.0;
    bool has_range_rate = false;
    double transmit_time_s = 0.0;
    double sat_clock_bias_s = 0.0;
    double sat_clock_drift_sps = 0.0;
    std::array<double, 3> position_ecef_m = {0.0, 0.0, 0.0};
    std::array<double, 3> velocity_ecef_mps = {0.0, 0.0, 0.0};
};

bool compute_satellite_state_from_ephemeris(
    const std::vector<ProtocolField>& fields,
    double tow_s,
    double pseudorange_m,
    SatelliteState& state) {
    double toc_s = 0.0;
    double toe_s = 0.0;
    double tgd_s = 0.0;
    double af0_s = 0.0;
    double af1_sps = 0.0;
    double af2_sps2 = 0.0;
    double crs_m = 0.0;
    double delta_n_rad_s = 0.0;
    double mean_anomaly_rad = 0.0;
    double cuc_rad = 0.0;
    double eccentricity = 0.0;
    double cus_rad = 0.0;
    double sqrt_a_sqrtm = 0.0;
    double semi_major_axis_m = 0.0;
    double cic_rad = 0.0;
    double omega0_rad = 0.0;
    double cis_rad = 0.0;
    double i0_rad = 0.0;
    double crc_m = 0.0;
    double omega_rad = 0.0;
    double omega_dot_rad_s = 0.0;
    double idot_rad_s = 0.0;
    const bool has_sqrt_a =
        parse_double_any(fields, {"gnss_sqrt_a_sqrtm", "gps_sqrt_a_sqrtm"}, sqrt_a_sqrtm);
    const bool has_semi_major_axis =
        parse_double_any(fields, {"gnss_semi_major_axis_m", "gps_semi_major_axis_m"}, semi_major_axis_m);
    if (!parse_double_any(fields, {"gnss_toc_s", "gps_toc_s"}, toc_s) ||
        !parse_double_any(fields, {"gnss_toe_s", "gps_toe_s"}, toe_s) ||
        !parse_double_any(fields, {"gnss_group_delay_s", "gps_tgd_s"}, tgd_s) ||
        !parse_double_any(fields, {"gnss_clock_bias_s", "gps_clock_bias_s"}, af0_s) ||
        !parse_double_any(fields, {"gnss_clock_drift_sps", "gps_clock_drift_sps"}, af1_sps) ||
        !parse_double_any(fields, {"gnss_clock_drift_rate_sps2", "gps_clock_drift_rate_sps2"}, af2_sps2) ||
        !parse_double_any(fields, {"gnss_crs_m", "gps_crs_m"}, crs_m) ||
        !parse_double_any(fields, {"gnss_delta_n_rad_s", "gps_delta_n_rad_s"}, delta_n_rad_s) ||
        !parse_double_any(fields, {"gnss_mean_anomaly_rad", "gps_mean_anomaly_rad"}, mean_anomaly_rad) ||
        !parse_double_any(fields, {"gnss_cuc_rad", "gps_cuc_rad"}, cuc_rad) ||
        !parse_double_any(fields, {"gnss_eccentricity", "gps_eccentricity"}, eccentricity) ||
        !parse_double_any(fields, {"gnss_cus_rad", "gps_cus_rad"}, cus_rad) ||
        (!has_sqrt_a && !has_semi_major_axis) ||
        !parse_double_any(fields, {"gnss_cic_rad", "gps_cic_rad"}, cic_rad) ||
        !parse_double_any(fields, {"gnss_right_ascension_rad", "gps_omega0_rad"}, omega0_rad) ||
        !parse_double_any(fields, {"gnss_cis_rad", "gps_cis_rad"}, cis_rad) ||
        !parse_double_any(fields, {"gnss_inclination_rad", "gps_i0_rad"}, i0_rad) ||
        !parse_double_any(fields, {"gnss_crc_m", "gps_crc_m"}, crc_m) ||
        !parse_double_any(fields, {"gnss_argument_of_perigee_rad", "gps_omega_rad"}, omega_rad) ||
        !parse_double_any(fields, {"gnss_right_ascension_rate_rad_s", "gps_omega_dot_rad_s"}, omega_dot_rad_s) ||
        !parse_double_any(fields, {"gnss_inclination_rate_rad_s", "gps_idot_rad_s"}, idot_rad_s)) {
        return false;
    }

    const double transit_time_s = pseudorange_m / kSpeedOfLightMps;
    const double t_sv_nominal_s = tow_s - transit_time_s;
    if (!has_semi_major_axis) {
        semi_major_axis_m = sqrt_a_sqrtm * sqrt_a_sqrtm;
    } else {
        if (semi_major_axis_m <= 0.0) {
            return false;
        }
        if (!has_sqrt_a) {
            sqrt_a_sqrtm = std::sqrt(std::max(0.0, semi_major_axis_m));
        }
    }
    if (semi_major_axis_m <= 0.0 || eccentricity < 0.0 || eccentricity >= 1.0) {
        return false;
    }

    auto solve_position = [&](double transmit_time_s, std::array<double, 3>& position) -> bool {
        const double tk_s = wrap_gps_time(transmit_time_s - toe_s);
        const double n0_rad_s = std::sqrt(kGpsMuM3PerS2 / (semi_major_axis_m * semi_major_axis_m * semi_major_axis_m));
        const double corrected_mean_motion_rad_s = n0_rad_s + delta_n_rad_s;
        const double mean_anomaly = mean_anomaly_rad + corrected_mean_motion_rad_s * tk_s;
        double eccentric_anomaly = mean_anomaly;
        for (int iteration = 0; iteration < 12; ++iteration) {
            const double next = mean_anomaly + eccentricity * std::sin(eccentric_anomaly);
            if (std::abs(next - eccentric_anomaly) < 1e-13) {
                eccentric_anomaly = next;
                break;
            }
            eccentric_anomaly = next;
        }
        const double sin_e = std::sin(eccentric_anomaly);
        const double cos_e = std::cos(eccentric_anomaly);
        const double v = std::atan2(std::sqrt(1.0 - eccentricity * eccentricity) * sin_e, cos_e - eccentricity);
        const double phi = v + omega_rad;
        const double two_phi = 2.0 * phi;
        const double du = cuc_rad * std::cos(two_phi) + cus_rad * std::sin(two_phi);
        const double dr = crc_m * std::cos(two_phi) + crs_m * std::sin(two_phi);
        const double di = cic_rad * std::cos(two_phi) + cis_rad * std::sin(two_phi);
        const double argument_of_latitude = phi + du;
        const double radius_m = semi_major_axis_m * (1.0 - eccentricity * cos_e) + dr;
        const double inclination_rad = i0_rad + di + idot_rad_s * tk_s;
        const double x_orbital_m = radius_m * std::cos(argument_of_latitude);
        const double y_orbital_m = radius_m * std::sin(argument_of_latitude);
        const double ascending_node_rad =
            omega0_rad + (omega_dot_rad_s - kEarthRotationRadPerS) * tk_s - kEarthRotationRadPerS * toe_s;
        const double cos_omega = std::cos(ascending_node_rad);
        const double sin_omega = std::sin(ascending_node_rad);
        const double cos_i = std::cos(inclination_rad);
        const double sin_i = std::sin(inclination_rad);
        position[0] = x_orbital_m * cos_omega - y_orbital_m * cos_i * sin_omega;
        position[1] = x_orbital_m * sin_omega + y_orbital_m * cos_i * cos_omega;
        position[2] = y_orbital_m * sin_i;
        return std::isfinite(position[0]) && std::isfinite(position[1]) && std::isfinite(position[2]);
    };

    auto solve_clock = [&](double transmit_time_s) {
        const double dt_oc = wrap_gps_time(transmit_time_s - toc_s);
        const double tk_s = wrap_gps_time(transmit_time_s - toe_s);
        const double n0_rad_s = std::sqrt(kGpsMuM3PerS2 / (semi_major_axis_m * semi_major_axis_m * semi_major_axis_m));
        const double corrected_mean_motion_rad_s = n0_rad_s + delta_n_rad_s;
        const double mean_anomaly = mean_anomaly_rad + corrected_mean_motion_rad_s * tk_s;
        double eccentric_anomaly = mean_anomaly;
        for (int iteration = 0; iteration < 12; ++iteration) {
            const double next = mean_anomaly + eccentricity * std::sin(eccentric_anomaly);
            if (std::abs(next - eccentric_anomaly) < 1e-13) {
                eccentric_anomaly = next;
                break;
            }
            eccentric_anomaly = next;
        }
        const double relativistic = kRelativisticF * eccentricity * sqrt_a_sqrtm * std::sin(eccentric_anomaly);
        return af0_s + af1_sps * dt_oc + af2_sps2 * dt_oc * dt_oc + relativistic - tgd_s;
    };

    double transmit_time_s = t_sv_nominal_s;
    double clock_bias_s = 0.0;
    std::array<double, 3> position = {0.0, 0.0, 0.0};
    for (int iteration = 0; iteration < 3; ++iteration) {
        clock_bias_s = solve_clock(transmit_time_s);
        transmit_time_s = t_sv_nominal_s - clock_bias_s;
        if (!solve_position(transmit_time_s, position)) {
            return false;
        }
    }

    const double delta_t = 0.5;
    std::array<double, 3> position_plus = {0.0, 0.0, 0.0};
    std::array<double, 3> position_minus = {0.0, 0.0, 0.0};
    if (!solve_position(transmit_time_s + delta_t, position_plus) ||
        !solve_position(transmit_time_s - delta_t, position_minus)) {
        return false;
    }
    const double clock_plus = solve_clock(transmit_time_s + delta_t);
    const double clock_minus = solve_clock(transmit_time_s - delta_t);

    state.valid = true;
    state.tow_s = tow_s;
    state.pseudorange_m = pseudorange_m;
    state.transmit_time_s = transmit_time_s;
    state.sat_clock_bias_s = clock_bias_s;
    state.sat_clock_drift_sps = (clock_plus - clock_minus) / (2.0 * delta_t);
    state.position_ecef_m = position;
    state.velocity_ecef_mps = {
        (position_plus[0] - position_minus[0]) / (2.0 * delta_t),
        (position_plus[1] - position_minus[1]) / (2.0 * delta_t),
        (position_plus[2] - position_minus[2]) / (2.0 * delta_t),
    };
    return true;
}

bool compute_satellite_state_from_state_vector(
    const std::vector<ProtocolField>& fields,
    double tow_s,
    double pseudorange_m,
    SatelliteState& state) {
    double epoch_s = 0.0;
    double px_m = 0.0;
    double py_m = 0.0;
    double pz_m = 0.0;
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double vz_mps = 0.0;
    double ax_mps2 = 0.0;
    double ay_mps2 = 0.0;
    double az_mps2 = 0.0;
    double clock_bias_s = 0.0;
    double clock_drift_sps = 0.0;
    if (!parse_double_any(fields, {"gnss_ephemeris_epoch_s", "glonass_ephemeris_epoch_s"}, epoch_s) ||
        !parse_double_any(fields, {"gnss_position_ecef_x_m", "glonass_position_ecef_x_m"}, px_m) ||
        !parse_double_any(fields, {"gnss_position_ecef_y_m", "glonass_position_ecef_y_m"}, py_m) ||
        !parse_double_any(fields, {"gnss_position_ecef_z_m", "glonass_position_ecef_z_m"}, pz_m) ||
        !parse_double_any(fields, {"gnss_velocity_ecef_x_mps", "glonass_velocity_ecef_x_mps"}, vx_mps) ||
        !parse_double_any(fields, {"gnss_velocity_ecef_y_mps", "glonass_velocity_ecef_y_mps"}, vy_mps) ||
        !parse_double_any(fields, {"gnss_velocity_ecef_z_mps", "glonass_velocity_ecef_z_mps"}, vz_mps) ||
        !parse_double_any(fields, {"gnss_clock_bias_s", "glonass_tau_n_s"}, clock_bias_s) ||
        !parse_double_any(fields, {"gnss_clock_drift_sps", "glonass_gamma_n"}, clock_drift_sps)) {
        return false;
    }
    parse_double_any(fields, {"gnss_acceleration_ecef_x_mps2", "glonass_acceleration_ecef_x_mps2"}, ax_mps2);
    parse_double_any(fields, {"gnss_acceleration_ecef_y_mps2", "glonass_acceleration_ecef_y_mps2"}, ay_mps2);
    parse_double_any(fields, {"gnss_acceleration_ecef_z_mps2", "glonass_acceleration_ecef_z_mps2"}, az_mps2);

    const double transit_time_s = pseudorange_m / kSpeedOfLightMps;
    const double transmit_time_s = tow_s - transit_time_s - clock_bias_s;
    const double dt_s = transmit_time_s - epoch_s;

    state.valid = true;
    state.tow_s = tow_s;
    state.pseudorange_m = pseudorange_m;
    state.transmit_time_s = transmit_time_s;
    state.sat_clock_bias_s = clock_bias_s + clock_drift_sps * dt_s;
    state.sat_clock_drift_sps = clock_drift_sps;
    state.position_ecef_m = {
        px_m + vx_mps * dt_s + 0.5 * ax_mps2 * dt_s * dt_s,
        py_m + vy_mps * dt_s + 0.5 * ay_mps2 * dt_s * dt_s,
        pz_m + vz_mps * dt_s + 0.5 * az_mps2 * dt_s * dt_s,
    };
    state.velocity_ecef_mps = {
        vx_mps + ax_mps2 * dt_s,
        vy_mps + ay_mps2 * dt_s,
        vz_mps + az_mps2 * dt_s,
    };
    return true;
}

bool solve_linear_4x4(
    const std::array<std::array<double, 4>, 4>& a_in,
    const std::array<double, 4>& b_in,
    std::array<double, 4>& x_out) {
    std::array<std::array<double, 5>, 4> aug = {};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t col = 0; col < 4; ++col) {
            aug[row][col] = a_in[row][col];
        }
        aug[row][4] = b_in[row];
    }

    for (std::size_t pivot = 0; pivot < 4; ++pivot) {
        std::size_t best = pivot;
        double best_abs = std::abs(aug[pivot][pivot]);
        for (std::size_t row = pivot + 1; row < 4; ++row) {
            const double candidate = std::abs(aug[row][pivot]);
            if (candidate > best_abs) {
                best = row;
                best_abs = candidate;
            }
        }
        if (best_abs < 1e-12) {
            return false;
        }
        if (best != pivot) {
            std::swap(aug[pivot], aug[best]);
        }
        const double pivot_value = aug[pivot][pivot];
        for (std::size_t col = pivot; col < 5; ++col) {
            aug[pivot][col] /= pivot_value;
        }
        for (std::size_t row = 0; row < 4; ++row) {
            if (row == pivot) {
                continue;
            }
            const double factor = aug[row][pivot];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t col = pivot; col < 5; ++col) {
                aug[row][col] -= factor * aug[pivot][col];
            }
        }
    }

    for (std::size_t row = 0; row < 4; ++row) {
        x_out[row] = aug[row][4];
    }
    return true;
}

bool invert_matrix_4x4(
    const std::array<std::array<double, 4>, 4>& input,
    std::array<std::array<double, 4>, 4>& inverse) {
    std::array<std::array<double, 8>, 4> aug = {};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t col = 0; col < 4; ++col) {
            aug[row][col] = input[row][col];
        }
        aug[row][row + 4] = 1.0;
    }

    for (std::size_t pivot = 0; pivot < 4; ++pivot) {
        std::size_t best = pivot;
        double best_abs = std::abs(aug[pivot][pivot]);
        for (std::size_t row = pivot + 1; row < 4; ++row) {
            const double candidate = std::abs(aug[row][pivot]);
            if (candidate > best_abs) {
                best = row;
                best_abs = candidate;
            }
        }
        if (best_abs < 1e-12) {
            return false;
        }
        if (best != pivot) {
            std::swap(aug[pivot], aug[best]);
        }
        const double pivot_value = aug[pivot][pivot];
        for (double& value : aug[pivot]) {
            value /= pivot_value;
        }
        for (std::size_t row = 0; row < 4; ++row) {
            if (row == pivot) {
                continue;
            }
            const double factor = aug[row][pivot];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t col = 0; col < 8; ++col) {
                aug[row][col] -= factor * aug[pivot][col];
            }
        }
    }

    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t col = 0; col < 4; ++col) {
            inverse[row][col] = aug[row][col + 4];
        }
    }
    return true;
}

struct PVTSolution {
    bool valid = false;
    std::array<double, 3> receiver_ecef_m = {0.0, 0.0, 0.0};
    double receiver_clock_bias_m = 0.0;
    std::array<double, 3> receiver_velocity_mps = {0.0, 0.0, 0.0};
    double receiver_clock_drift_mps = 0.0;
    bool has_velocity = false;
    double residual_rms_m = 0.0;
    double gdop = 0.0;
    double pdop = 0.0;
    std::size_t used_satellites = 0;
    std::vector<double> residuals_m;
};

bool solve_pvt(std::vector<SatelliteState>& satellites, PVTSolution& solution) {
    if (satellites.size() < 4) {
        return false;
    }

    std::array<double, 4> state = {0.0, 0.0, 0.0, 0.0};
    for (int iteration = 0; iteration < 10; ++iteration) {
        std::array<std::array<double, 4>, 4> normal = {};
        std::array<double, 4> rhs = {};
        for (const auto& sat : satellites) {
            const double dx = state[0] - sat.position_ecef_m[0];
            const double dy = state[1] - sat.position_ecef_m[1];
            const double dz = state[2] - sat.position_ecef_m[2];
            double range_m = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (range_m < 1.0) {
                range_m = 1.0;
            }
            const std::array<double, 4> h = {dx / range_m, dy / range_m, dz / range_m, 1.0};
            const double predicted_m = range_m + state[3] - kSpeedOfLightMps * sat.sat_clock_bias_s;
            const double residual_m = sat.pseudorange_m - predicted_m;
            for (std::size_t row = 0; row < 4; ++row) {
                rhs[row] += h[row] * residual_m;
                for (std::size_t col = 0; col < 4; ++col) {
                    normal[row][col] += h[row] * h[col];
                }
            }
        }
        std::array<double, 4> delta = {0.0, 0.0, 0.0, 0.0};
        if (!solve_linear_4x4(normal, rhs, delta)) {
            return false;
        }
        double delta_norm = 0.0;
        for (std::size_t index = 0; index < 4; ++index) {
            state[index] += delta[index];
            delta_norm += delta[index] * delta[index];
        }
        if (std::sqrt(delta_norm) < 1e-4) {
            break;
        }
    }

    solution.residuals_m.clear();
    double sum_sq = 0.0;
    std::array<std::array<double, 4>, 4> normal = {};
    for (const auto& sat : satellites) {
        const double dx = state[0] - sat.position_ecef_m[0];
        const double dy = state[1] - sat.position_ecef_m[1];
        const double dz = state[2] - sat.position_ecef_m[2];
        double range_m = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (range_m < 1.0) {
            range_m = 1.0;
        }
        const std::array<double, 4> h = {dx / range_m, dy / range_m, dz / range_m, 1.0};
        const double predicted_m = range_m + state[3] - kSpeedOfLightMps * sat.sat_clock_bias_s;
        const double residual_m = sat.pseudorange_m - predicted_m;
        solution.residuals_m.push_back(residual_m);
        sum_sq += residual_m * residual_m;
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t col = 0; col < 4; ++col) {
                normal[row][col] += h[row] * h[col];
            }
        }
    }

    std::array<std::array<double, 4>, 4> inverse = {};
    if (invert_matrix_4x4(normal, inverse)) {
        solution.gdop = std::sqrt(std::max(0.0, inverse[0][0] + inverse[1][1] + inverse[2][2] + inverse[3][3]));
        solution.pdop = std::sqrt(std::max(0.0, inverse[0][0] + inverse[1][1] + inverse[2][2]));
    }

    std::size_t rate_count = 0;
    for (const auto& sat : satellites) {
        if (sat.has_range_rate) {
            ++rate_count;
        }
    }
    if (rate_count >= 4) {
        std::array<std::array<double, 4>, 4> normal_rate = {};
        std::array<double, 4> rhs_rate = {};
        for (const auto& sat : satellites) {
            if (!sat.has_range_rate) {
                continue;
            }
            const double dx = state[0] - sat.position_ecef_m[0];
            const double dy = state[1] - sat.position_ecef_m[1];
            const double dz = state[2] - sat.position_ecef_m[2];
            double range_m = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (range_m < 1.0) {
                range_m = 1.0;
            }
            const std::array<double, 3> los = {dx / range_m, dy / range_m, dz / range_m};
            const double rhs_value =
                sat.range_rate_mps +
                los[0] * sat.velocity_ecef_mps[0] +
                los[1] * sat.velocity_ecef_mps[1] +
                los[2] * sat.velocity_ecef_mps[2] +
                kSpeedOfLightMps * sat.sat_clock_drift_sps;
            const std::array<double, 4> h = {los[0], los[1], los[2], 1.0};
            for (std::size_t row = 0; row < 4; ++row) {
                rhs_rate[row] += h[row] * rhs_value;
                for (std::size_t col = 0; col < 4; ++col) {
                    normal_rate[row][col] += h[row] * h[col];
                }
            }
        }
        std::array<double, 4> velocity_state = {0.0, 0.0, 0.0, 0.0};
        if (solve_linear_4x4(normal_rate, rhs_rate, velocity_state)) {
            solution.has_velocity = true;
            solution.receiver_velocity_mps = {velocity_state[0], velocity_state[1], velocity_state[2]};
            solution.receiver_clock_drift_mps = velocity_state[3];
        }
    }

    solution.valid = true;
    solution.receiver_ecef_m = {state[0], state[1], state[2]};
    solution.receiver_clock_bias_m = state[3];
    solution.residual_rms_m = std::sqrt(sum_sq / static_cast<double>(satellites.size()));
    solution.used_satellites = satellites.size();
    return true;
}

void ecef_to_lla(
    const std::array<double, 3>& ecef_m,
    double& latitude_deg,
    double& longitude_deg,
    double& altitude_m) {
    const double x = ecef_m[0];
    const double y = ecef_m[1];
    const double z = ecef_m[2];
    const double e2 = 1.0 - (kWgs84SemiMinorAxisM * kWgs84SemiMinorAxisM) /
                                (kWgs84SemiMajorAxisM * kWgs84SemiMajorAxisM);
    longitude_deg = std::atan2(y, x) * 180.0 / kPi;
    const double p = std::sqrt(x * x + y * y);
    double lat_rad = std::atan2(z, p * (1.0 - e2));
    for (int iteration = 0; iteration < 8; ++iteration) {
        const double sin_lat = std::sin(lat_rad);
        const double n = kWgs84SemiMajorAxisM / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
        lat_rad = std::atan2(z + e2 * n * sin_lat, p);
    }
    const double sin_lat = std::sin(lat_rad);
    const double n = kWgs84SemiMajorAxisM / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
    altitude_m = p / std::cos(lat_rad) - n;
    latitude_deg = lat_rad * 180.0 / kPi;
}

void merge_entry_into_report(const GNSSNavigationSolver::SatelliteCacheEntry& entry, TargetReport& report) {
    for (const auto& field : entry.fields) {
        upsert_field(report.frame_parse.fields, field);
    }
}

void prune_cache(std::vector<GNSSNavigationSolver::SatelliteCacheEntry>& cache) {
    constexpr std::size_t kMaxCacheEntries = 96;
    if (cache.size() <= kMaxCacheEntries) {
        return;
    }
    std::sort(cache.begin(), cache.end(), [](const auto& left, const auto& right) {
        return left.update_generation > right.update_generation;
    });
    cache.resize(kMaxCacheEntries);
}

}  // namespace

GNSSNavigationSolver::GNSSNavigationSolver() = default;

GNSSNavigationSolver::SatelliteCacheEntry& GNSSNavigationSolver::find_or_create_entry(
    const std::string& satellite_key,
    const std::string& constellation_hint,
    const std::string& prn_label,
    int prn) const {
    for (auto& entry : cache_) {
        if (entry.satellite_key == satellite_key) {
            if (!constellation_hint.empty()) {
                entry.constellation_hint = constellation_hint;
            }
            if (!prn_label.empty()) {
                entry.prn_label = prn_label;
            }
            if (prn > 0) {
                entry.prn = prn;
            }
            return entry;
        }
    }

    SatelliteCacheEntry entry;
    entry.satellite_key = satellite_key;
    entry.constellation_hint = constellation_hint;
    entry.prn_label = prn_label;
    entry.prn = prn;
    cache_.push_back(entry);
    return cache_.back();
}

void GNSSNavigationSolver::solve(std::vector<TargetReport>& reports) const {
    std::vector<std::string> report_keys(reports.size());
    std::vector<bool> report_is_gnss(reports.size(), false);

    for (std::size_t index = 0; index < reports.size(); ++index) {
        TargetReport& report = reports[index];
        if (!is_supported_gnss_report(report)) {
            continue;
        }

        const std::string constellation_hint = !merged_field_value(report, "gnss_constellation").empty()
                                                   ? merged_field_value(report, "gnss_constellation")
                                                   : merged_field_value(report, "constellation_hint");
        const std::string prn_label = normalized_prn_label(merged_field_value(report, "top_prn_candidate"));
        const int prn = extract_prn_number(prn_label);
        if (prn_label.empty() || prn <= 0) {
            continue;
        }

        report_is_gnss[index] = true;
        report_keys[index] = lowercase(constellation_hint) + ":" + prn_label;
        SatelliteCacheEntry& entry = find_or_create_entry(report_keys[index], constellation_hint, prn_label, prn);
        entry.update_generation = ++update_generation_;
        for (const auto& field : report.frame_parse.fields) {
            upsert_field(entry.fields, field);
        }
        upsert_field(entry.fields, "gnss_constellation", constellation_hint, 0.82);
        const std::string subframe_id_text = merged_field_value(report, "gps_lnav_subframe_id");
        int subframe_id = 0;
        if (parse_int_value(subframe_id_text, subframe_id) && subframe_id >= 1 && subframe_id <= 5) {
            entry.seen_subframe_mask |= (1 << (subframe_id - 1));
        }
        double tow_s = 0.0;
        if (parse_double_value(merged_field_value(report, "gnss_time_of_week_s"), tow_s) ||
            parse_double_value(merged_field_value(report, "gps_lnav_time_of_week_s"), tow_s)) {
            entry.latest_tow_s = tow_s;
            entry.has_tow = true;
            upsert_field(entry.fields, "gnss_time_of_week_s", format_decimal(tow_s, 3), 0.78);
            upsert_field(entry.fields, "gps_lnav_time_of_week_s", format_decimal(tow_s, 3), 0.76);
        }
        double pseudorange_m = 0.0;
        if (parse_double_value(merged_field_value(report, "coarse_pseudorange_m"), pseudorange_m)) {
            entry.latest_pseudorange_m = pseudorange_m;
            entry.has_pseudorange = true;
        }
        double range_rate_mps = 0.0;
        if (parse_double_value(merged_field_value(report, "carrier_range_rate_mps"), range_rate_mps)) {
            entry.latest_range_rate_mps = range_rate_mps;
            entry.has_range_rate = true;
        }
    }

    prune_cache(cache_);

    std::vector<SatelliteState> measurements;
    measurements.reserve(cache_.size());
    double reference_tow_s = -1.0;
    for (const auto& entry : cache_) {
        if (entry.has_tow && entry.latest_tow_s > reference_tow_s) {
            reference_tow_s = entry.latest_tow_s;
        }
    }

    for (auto& entry : cache_) {
        const std::string orbit_model = orbit_model_from_fields(entry.fields, entry.constellation_hint);
        const bool subframe1_ready = (entry.seen_subframe_mask & 0x1) != 0;
        const bool subframe2_ready = (entry.seen_subframe_mask & 0x2) != 0;
        const bool subframe3_ready = (entry.seen_subframe_mask & 0x4) != 0;
        const bool nav_message_complete =
            truthy_flag(field_value(entry.fields, "gnss_navigation_message_complete")) ||
            (subframe1_ready && subframe2_ready && subframe3_ready) ||
            (orbit_model == "kepler_broadcast" && has_required_kepler_ephemeris(entry.fields)) ||
            (orbit_model == "state_vector" && has_required_state_vector_ephemeris(entry.fields));
        upsert_field(entry.fields, "gps_subframe1_ready", yes_no(subframe1_ready), 0.82);
        upsert_field(entry.fields, "gps_subframe2_ready", yes_no(subframe2_ready), 0.82);
        upsert_field(entry.fields, "gps_subframe3_ready", yes_no(subframe3_ready), 0.82);
        upsert_field(entry.fields, "gps_navigation_message_complete", yes_no(nav_message_complete), nav_message_complete ? 0.88 : 0.58);
        upsert_field(entry.fields, "gnss_navigation_message_complete", yes_no(nav_message_complete), nav_message_complete ? 0.88 : 0.58);
        upsert_field(entry.fields, "gnss_orbit_model", orbit_model.empty() ? "unknown" : orbit_model, 0.82);

        const bool ephemeris_ready =
            nav_message_complete &&
            ((orbit_model == "kepler_broadcast" && has_required_kepler_ephemeris(entry.fields)) ||
             (orbit_model == "state_vector" && has_required_state_vector_ephemeris(entry.fields)));
        upsert_field(entry.fields, "gps_ephemeris_ready", yes_no(ephemeris_ready), ephemeris_ready ? 0.86 : 0.56);
        upsert_field(entry.fields, "gps_clock_model_ready", yes_no(subframe1_ready), subframe1_ready ? 0.82 : 0.52);
        upsert_field(entry.fields, "gnss_ephemeris_ready", yes_no(ephemeris_ready), ephemeris_ready ? 0.86 : 0.56);

        if (ephemeris_ready && entry.has_tow && entry.has_pseudorange &&
            (reference_tow_s < 0.0 || std::abs(entry.latest_tow_s - reference_tow_s) <= kMaxTowSeparationS)) {
            SatelliteState state;
            state.satellite_key = entry.satellite_key;
            state.prn = entry.prn;
            state.prn_label = entry.prn_label;
            state.has_range_rate = entry.has_range_rate;
            state.range_rate_mps = entry.latest_range_rate_mps;
            const bool state_ready =
                orbit_model == "state_vector"
                    ? compute_satellite_state_from_state_vector(entry.fields, entry.latest_tow_s, entry.latest_pseudorange_m, state)
                    : compute_satellite_state_from_ephemeris(entry.fields, entry.latest_tow_s, entry.latest_pseudorange_m, state);
            if (state_ready) {
                upsert_field(entry.fields, "gps_satellite_state_ready", "yes", 0.86);
                upsert_field(entry.fields, "gnss_satellite_state_ready", "yes", 0.86);
                upsert_field(entry.fields, "gps_measurement_epoch_s", format_decimal(entry.latest_tow_s, 3), 0.84);
                upsert_field(entry.fields, "gnss_measurement_epoch_s", format_decimal(entry.latest_tow_s, 3), 0.84);
                upsert_field(entry.fields, "gps_satellite_clock_bias_s", format_decimal(state.sat_clock_bias_s, 12), 0.82);
                upsert_field(entry.fields, "gps_satellite_clock_drift_sps", format_decimal(state.sat_clock_drift_sps, 15), 0.80);
                upsert_field(entry.fields, "gnss_satellite_clock_bias_s", format_decimal(state.sat_clock_bias_s, 12), 0.82);
                upsert_field(entry.fields, "gnss_satellite_clock_drift_sps", format_decimal(state.sat_clock_drift_sps, 15), 0.80);
                upsert_field(entry.fields, "gps_satellite_position_ecef_x_m", format_decimal(state.position_ecef_m[0], 3), 0.82);
                upsert_field(entry.fields, "gps_satellite_position_ecef_y_m", format_decimal(state.position_ecef_m[1], 3), 0.82);
                upsert_field(entry.fields, "gps_satellite_position_ecef_z_m", format_decimal(state.position_ecef_m[2], 3), 0.82);
                upsert_field(entry.fields, "gps_satellite_velocity_ecef_x_mps", format_decimal(state.velocity_ecef_mps[0], 3), 0.78);
                upsert_field(entry.fields, "gps_satellite_velocity_ecef_y_mps", format_decimal(state.velocity_ecef_mps[1], 3), 0.78);
                upsert_field(entry.fields, "gps_satellite_velocity_ecef_z_mps", format_decimal(state.velocity_ecef_mps[2], 3), 0.78);
                upsert_field(entry.fields, "gnss_satellite_position_ecef_x_m", format_decimal(state.position_ecef_m[0], 3), 0.82);
                upsert_field(entry.fields, "gnss_satellite_position_ecef_y_m", format_decimal(state.position_ecef_m[1], 3), 0.82);
                upsert_field(entry.fields, "gnss_satellite_position_ecef_z_m", format_decimal(state.position_ecef_m[2], 3), 0.82);
                upsert_field(entry.fields, "gnss_satellite_velocity_ecef_x_mps", format_decimal(state.velocity_ecef_mps[0], 3), 0.78);
                upsert_field(entry.fields, "gnss_satellite_velocity_ecef_y_mps", format_decimal(state.velocity_ecef_mps[1], 3), 0.78);
                upsert_field(entry.fields, "gnss_satellite_velocity_ecef_z_mps", format_decimal(state.velocity_ecef_mps[2], 3), 0.78);
                upsert_field(entry.fields, "navigation_solution_stage", "ephemeris_solved", 0.84);
                upsert_field(entry.fields, "nav_message_readiness", "complete_navigation_message", 0.82);
                upsert_field(entry.fields, "measurement_products_ready", "yes", 0.82);
                upsert_field(entry.fields, "deep_decode_stage", "gnss_navigation_message_ephemeris_ready", 0.86);
                upsert_field(entry.fields, "deep_decode_scope", "gnss_broadcast_navigation_ephemeris", 0.82);
                upsert_field(entry.fields, "deep_decode_contract", "gnss_satellite_state_ready", 0.80);
                upsert_field(entry.fields, "l4_contract_ready", "yes", 0.84);
                measurements.push_back(state);
            }
        }
    }

    PVTSolution pvt;
    if (solve_pvt(measurements, pvt)) {
        double latitude_deg = 0.0;
        double longitude_deg = 0.0;
        double altitude_m = 0.0;
        ecef_to_lla(pvt.receiver_ecef_m, latitude_deg, longitude_deg, altitude_m);
        for (std::size_t index = 0; index < measurements.size(); ++index) {
            const auto& measurement = measurements[index];
            for (auto& entry : cache_) {
                if (entry.satellite_key != measurement.satellite_key) {
                    continue;
                }
                const double dx = pvt.receiver_ecef_m[0] - measurement.position_ecef_m[0];
                const double dy = pvt.receiver_ecef_m[1] - measurement.position_ecef_m[1];
                const double dz = pvt.receiver_ecef_m[2] - measurement.position_ecef_m[2];
                const double geometric_range_m = std::sqrt(dx * dx + dy * dy + dz * dz);
                const double corrected_pseudorange_m =
                    measurement.pseudorange_m + kSpeedOfLightMps * measurement.sat_clock_bias_s;
                upsert_field(entry.fields, "gnss_pvt_valid", "yes", 0.90);
                upsert_field(entry.fields, "gnss_pvt_solver_state", "least_squares_fix", 0.88);
                upsert_field(entry.fields, "gnss_pvt_used_satellites", std::to_string(pvt.used_satellites), 0.88);
                upsert_field(entry.fields, "gnss_pvt_residual_rms_m", format_decimal(pvt.residual_rms_m, 3), 0.84);
                upsert_field(entry.fields, "gnss_pvt_gdop", format_decimal(pvt.gdop, 3), 0.78);
                upsert_field(entry.fields, "gnss_pvt_pdop", format_decimal(pvt.pdop, 3), 0.78);
                upsert_field(entry.fields, "gnss_receiver_ecef_x_m", format_decimal(pvt.receiver_ecef_m[0], 3), 0.88);
                upsert_field(entry.fields, "gnss_receiver_ecef_y_m", format_decimal(pvt.receiver_ecef_m[1], 3), 0.88);
                upsert_field(entry.fields, "gnss_receiver_ecef_z_m", format_decimal(pvt.receiver_ecef_m[2], 3), 0.88);
                upsert_field(entry.fields, "gnss_receiver_latitude_deg", format_decimal(latitude_deg, 8), 0.86);
                upsert_field(entry.fields, "gnss_receiver_longitude_deg", format_decimal(longitude_deg, 8), 0.86);
                upsert_field(entry.fields, "gnss_receiver_altitude_m", format_decimal(altitude_m, 3), 0.84);
                upsert_field(entry.fields, "gnss_receiver_clock_bias_s", format_decimal(pvt.receiver_clock_bias_m / kSpeedOfLightMps, 12), 0.84);
                upsert_field(entry.fields, "gnss_receiver_clock_bias_m", format_decimal(pvt.receiver_clock_bias_m, 3), 0.84);
                if (pvt.has_velocity) {
                    const double speed_mps = std::sqrt(
                        pvt.receiver_velocity_mps[0] * pvt.receiver_velocity_mps[0] +
                        pvt.receiver_velocity_mps[1] * pvt.receiver_velocity_mps[1] +
                        pvt.receiver_velocity_mps[2] * pvt.receiver_velocity_mps[2]);
                    upsert_field(entry.fields, "gnss_receiver_velocity_ecef_x_mps", format_decimal(pvt.receiver_velocity_mps[0], 3), 0.80);
                    upsert_field(entry.fields, "gnss_receiver_velocity_ecef_y_mps", format_decimal(pvt.receiver_velocity_mps[1], 3), 0.80);
                    upsert_field(entry.fields, "gnss_receiver_velocity_ecef_z_mps", format_decimal(pvt.receiver_velocity_mps[2], 3), 0.80);
                    upsert_field(entry.fields, "gnss_receiver_speed_mps", format_decimal(speed_mps, 3), 0.78);
                    upsert_field(entry.fields, "gnss_receiver_clock_drift_sps", format_decimal(pvt.receiver_clock_drift_mps / kSpeedOfLightMps, 15), 0.78);
                }
                upsert_field(entry.fields, "gps_corrected_pseudorange_m", format_decimal(corrected_pseudorange_m, 3), 0.82);
                upsert_field(entry.fields, "gps_geometric_range_m", format_decimal(geometric_range_m, 3), 0.82);
                upsert_field(entry.fields, "gnss_corrected_pseudorange_m", format_decimal(corrected_pseudorange_m, 3), 0.82);
                upsert_field(entry.fields, "gnss_geometric_range_m", format_decimal(geometric_range_m, 3), 0.82);
                if (index < pvt.residuals_m.size()) {
                    upsert_field(entry.fields, "gps_pseudorange_residual_m", format_decimal(pvt.residuals_m[index], 3), 0.80);
                    upsert_field(entry.fields, "gnss_pseudorange_residual_m", format_decimal(pvt.residuals_m[index], 3), 0.80);
                }
                upsert_field(entry.fields, "navigation_solution_stage", "pvt_solved", 0.90);
                upsert_field(entry.fields, "deep_decode_stage", "gnss_pvt_solution_ready", 0.90);
                upsert_field(entry.fields, "deep_decode_scope", "gnss_navigation_message_ephemeris_pvt", 0.86);
                upsert_field(entry.fields, "deep_decode_contract", "gnss_pvt_fix_ready", 0.84);
                upsert_field(entry.fields, "l4_contract_ready", "yes", 0.88);
                break;
            }
        }
    }

    for (std::size_t index = 0; index < reports.size(); ++index) {
        if (!report_is_gnss[index] || report_keys[index].empty()) {
            continue;
        }
        for (const auto& entry : cache_) {
            if (entry.satellite_key == report_keys[index]) {
                merge_entry_into_report(entry, reports[index]);
                break;
            }
        }
    }
}

}  // namespace vsat
