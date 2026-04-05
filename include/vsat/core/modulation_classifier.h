#pragma once

#include "vsat/core/types.h"

namespace vsat {

struct ModulationClassifierConfig {
    double min_snr_db = 5.5;
    double psk_amplitude_std_max = 0.28;
    double apsk_amplitude_std_min = 0.24;
    double apsk_amplitude_std_max = 0.48;
    double apsk32_amplitude_std_min = 0.34;
    int bpsk_phase_bins_max = 4;
    int qpsk_phase_bins_max = 6;
    int bpsk_phase_order_max = 2;
    int qpsk_phase_order_max = 4;
    double bpsk_mse_ratio_max = 0.75;
    double psk8_mse_ratio_max = 0.80;
    int apsk16_peak_count_max = 2;
    int apsk32_peak_count_min = 3;
    int apsk_radial_bins_min = 3;
    int apsk_radial_bins_max = 7;
    double apsk_mse_ratio_max = 0.95;
    double apsk32_mse_ratio_max = 0.96;
    double apsk32_vs_qam16_ratio_max = 0.45;
    double apsk16_vs_qam16_ratio_max = 0.95;
    double apsk16_min_snr_db = 9.5;
    double apsk32_min_snr_db = 12.0;
    int qam64_radial_bins_min = 6;
    double qam64_amplitude_std_min = 0.40;
    double qam_plateau_ratio = 0.68;
    double qam_ripple_std_db = 0.90;
    double qam64_plateau_ratio = 0.75;
    double qam64_ripple_std_db = 1.40;
    double qam64_min_snr_db = 14.0;
    double bpsk_peak_to_mean_db = 2.20;
    double bpsk_edge_drop_db = 3.50;
    double psk8_plateau_ratio = 0.58;
    double psk8_min_snr_db = 11.5;
};

class ModulationClassifier {
public:
    explicit ModulationClassifier(ModulationClassifierConfig config = {});

    ClassificationResult classify(
        const ParameterEstimate& estimate,
        const ModulationFeatures& spectral_features,
        const ConstellationFeatures& constellation_features) const;

private:
    ModulationClassifierConfig config_;
};

}  // namespace vsat
