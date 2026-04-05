#include "vsat/core/parameter_estimator.h"

#include <algorithm>
#include <numeric>
#include <vector>

namespace vsat {

namespace {

float median_of(std::vector<float> values) {
    if (values.empty()) {
        return 0.0f;
    }

    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

}  // namespace

ParameterEstimator::ParameterEstimator(ParameterEstimatorConfig config) : config_(config) {}

ParameterEstimate ParameterEstimator::estimate(
    const SpectrumFrame& frame,
    const DetectionRegion& detection) const {
    ParameterEstimate estimate;
    estimate.center_frequency_hz = detection.center_frequency_hz;
    estimate.bandwidth_hz = detection.bandwidth_hz;

    if (frame.power_db.empty() || detection.end_bin < detection.start_bin ||
        detection.end_bin >= frame.power_db.size()) {
        return estimate;
    }

    std::vector<float> inside_power;
    inside_power.reserve(detection.end_bin - detection.start_bin + 1);
    for (std::size_t bin = detection.start_bin; bin <= detection.end_bin; ++bin) {
        inside_power.push_back(frame.power_db[bin]);
    }

    std::vector<float> outside_power;
    outside_power.reserve(frame.power_db.size() - inside_power.size());
    for (std::size_t bin = 0; bin < frame.power_db.size(); ++bin) {
        if (bin < detection.start_bin || bin > detection.end_bin) {
            outside_power.push_back(frame.power_db[bin]);
        }
    }

    const double signal_average = inside_power.empty()
                                      ? 0.0
                                      : std::accumulate(inside_power.begin(), inside_power.end(), 0.0) /
                                            static_cast<double>(inside_power.size());
    const double noise_floor = median_of(outside_power);

    estimate.symbol_rate_bps = detection.bandwidth_hz / (1.0 + config_.assumed_rolloff);
    estimate.snr_db = signal_average - noise_floor;
    estimate.confidence = std::clamp(detection.confidence * 0.9 + (estimate.snr_db / 30.0), 0.1, 0.99);
    return estimate;
}

}  // namespace vsat

