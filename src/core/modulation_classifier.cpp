#include "vsat/core/modulation_classifier.h"

#include <algorithm>
#include <sstream>

namespace vsat {

ModulationClassifier::ModulationClassifier(ModulationClassifierConfig config) : config_(config) {}

ClassificationResult ModulationClassifier::classify(
    const ParameterEstimate& estimate,
    const ModulationFeatures& features,
    const ConstellationFeatures& constellation_features) const {
    ClassificationResult result;

    if (constellation_features.has_iq) {
        const bool apsk16_like =
            constellation_features.amplitude_std >= config_.apsk_amplitude_std_min &&
            constellation_features.amplitude_std <= config_.apsk_amplitude_std_max &&
            constellation_features.amplitude_peak_count <= config_.apsk16_peak_count_max &&
            constellation_features.phase_bin_count >= 7 &&
            estimate.snr_db >= config_.apsk16_min_snr_db &&
            constellation_features.mse_16apsk <=
                constellation_features.mse_16qam * config_.apsk16_vs_qam16_ratio_max;
        const bool apsk32_like =
            constellation_features.amplitude_std >= config_.apsk32_amplitude_std_min &&
            constellation_features.amplitude_std <= config_.apsk_amplitude_std_max &&
            constellation_features.amplitude_peak_count >= config_.apsk32_peak_count_min &&
            constellation_features.radial_bin_count >= config_.apsk_radial_bins_min &&
            constellation_features.radial_bin_count <= config_.apsk_radial_bins_max &&
            constellation_features.phase_bin_count >= 7 &&
            estimate.snr_db >= config_.apsk32_min_snr_db &&
            constellation_features.mse_32apsk <=
                constellation_features.mse_16qam * config_.apsk32_vs_qam16_ratio_max &&
            constellation_features.mse_32apsk <=
                constellation_features.mse_16qam * config_.apsk_mse_ratio_max;

        if (constellation_features.amplitude_std <= config_.psk_amplitude_std_max) {
            if ((constellation_features.phase_order_hint <= config_.bpsk_phase_order_max &&
                 constellation_features.frequency_order_hint == 2 &&
                 constellation_features.frequency_coherence >= 0.60 &&
                 constellation_features.amplitude_peak_count <= 2) ||
                (constellation_features.phase_order_hint <= config_.bpsk_phase_order_max &&
                ((constellation_features.mse_bpsk <=
                  constellation_features.mse_qpsk * config_.bpsk_mse_ratio_max) ||
                 (constellation_features.phase_bin_count <= config_.bpsk_phase_bins_max &&
                  constellation_features.mse_bpsk < constellation_features.mse_qpsk)))) {
                result.type = ModulationType::BPSK;
            } else if (estimate.snr_db >= config_.psk8_min_snr_db &&
                       constellation_features.phase_order_hint > config_.qpsk_phase_order_max &&
                       constellation_features.mse_8psk <=
                           constellation_features.mse_qpsk * config_.psk8_mse_ratio_max) {
                result.type = ModulationType::PSK8;
            } else {
                result.type = ModulationType::QPSK;
            }
        } else if (apsk32_like &&
                   constellation_features.mse_32apsk <=
                       constellation_features.mse_16apsk * config_.apsk32_mse_ratio_max) {
            result.type = ModulationType::APSK32;
        } else if (apsk16_like) {
            result.type = ModulationType::APSK16;
        } else {
            if (constellation_features.radial_bin_count >= config_.qam64_radial_bins_min &&
                constellation_features.amplitude_std >= config_.qam64_amplitude_std_min &&
                estimate.snr_db >= config_.qam64_min_snr_db) {
                result.type = ModulationType::QAM64;
            } else {
                result.type = ModulationType::QAM16;
            }
        }

        const double family_margin =
            std::abs(constellation_features.amplitude_std - config_.psk_amplitude_std_max);
        result.confidence = std::clamp(0.72 + family_margin, 0.40, 0.98);
    } else if (estimate.snr_db < config_.min_snr_db) {
        result.type = ModulationType::Unknown;
        result.confidence = 0.30;
    } else if (features.plateau_ratio >= config_.qam_plateau_ratio ||
               features.ripple_std_db >= config_.qam_ripple_std_db) {
        if (features.plateau_ratio >= config_.qam64_plateau_ratio &&
            (features.ripple_std_db >= config_.qam64_ripple_std_db ||
             estimate.snr_db >= config_.qam64_min_snr_db)) {
            result.type = ModulationType::QAM64;
            result.confidence = 0.84;
        } else {
            result.type = ModulationType::QAM16;
            result.confidence = 0.81;
        }
    } else if (features.peak_to_mean_db >= config_.bpsk_peak_to_mean_db &&
               features.edge_drop_db >= config_.bpsk_edge_drop_db) {
        result.type = ModulationType::BPSK;
        result.confidence = 0.79;
    } else if (features.plateau_ratio >= config_.psk8_plateau_ratio &&
               estimate.snr_db >= config_.psk8_min_snr_db) {
        result.type = ModulationType::PSK8;
        result.confidence = 0.76;
    } else {
        result.type = ModulationType::QPSK;
        result.confidence = 0.78;
    }

    std::ostringstream rationale;
    rationale << "Baseline classifier using "
              << (constellation_features.has_iq ? "IQ+spectral" : "spectral-only")
              << " features {peak_to_mean_db=" << features.peak_to_mean_db
              << ", plateau_ratio=" << features.plateau_ratio
              << ", edge_drop_db=" << features.edge_drop_db
              << ", ripple_std_db=" << features.ripple_std_db
              << ", amplitude_std=" << constellation_features.amplitude_std
              << ", amplitude_peak_count=" << constellation_features.amplitude_peak_count
              << ", phase_bin_count=" << constellation_features.phase_bin_count
              << ", radial_bin_count=" << constellation_features.radial_bin_count
              << ", mse_bpsk=" << constellation_features.mse_bpsk
              << ", mse_qpsk=" << constellation_features.mse_qpsk
              << ", mse_8psk=" << constellation_features.mse_8psk
              << ", mse_16apsk=" << constellation_features.mse_16apsk
              << ", mse_32apsk=" << constellation_features.mse_32apsk
              << ", mse_16qam=" << constellation_features.mse_16qam
              << ", mse_64qam=" << constellation_features.mse_64qam
              << ", snr_db=" << estimate.snr_db
              << "}.";
    result.rationale = rationale.str();
    return result;
}

}  // namespace vsat
