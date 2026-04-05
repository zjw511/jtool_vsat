#include "vsat/core/carrier_detector.h"

#include <algorithm>
#include <cstddef>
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

CarrierDetector::CarrierDetector(CarrierDetectorConfig config) : config_(config) {}

std::vector<DetectionRegion> CarrierDetector::detect(const SpectrumFrame& frame) const {
    std::vector<DetectionRegion> detections;
    if (frame.power_db.empty()) {
        return detections;
    }

    const float noise_floor = median_of(frame.power_db);
    const float threshold = noise_floor + config_.detection_margin_db;
    bool active_region = false;
    std::size_t region_start = 0;
    std::size_t last_above_threshold = 0;
    std::size_t gap_bins = 0;
    float region_peak = 0.0f;

    const auto emit_region = [&](std::size_t start_bin, std::size_t end_bin, float peak_power) {
        if ((end_bin - start_bin + 1) < config_.min_bins) {
            return;
        }

        DetectionRegion region;
        region.start_bin = start_bin;
        region.end_bin = end_bin;
        region.freq_start_hz = bin_center_frequency_hz(frame, start_bin);
        region.freq_end_hz = bin_center_frequency_hz(frame, end_bin);
        region.center_frequency_hz = 0.5 * (region.freq_start_hz + region.freq_end_hz);
        region.bandwidth_hz = region.freq_end_hz - region.freq_start_hz + bin_width_hz(frame);
        region.peak_power_db = peak_power;
        region.confidence = std::clamp(
            static_cast<double>((peak_power - threshold) / 12.0f),
            0.1,
            0.99);
        detections.push_back(region);
    };

    for (std::size_t index = 0; index < frame.power_db.size(); ++index) {
        const float power = frame.power_db[index];
        const bool above_threshold = power >= threshold;

        if (above_threshold && !active_region) {
            active_region = true;
            region_start = index;
            last_above_threshold = index;
            gap_bins = 0;
            region_peak = power;
            continue;
        }

        if (above_threshold && active_region) {
            region_peak = std::max(region_peak, power);
            last_above_threshold = index;
            gap_bins = 0;
            continue;
        }

        if (active_region && gap_bins < config_.max_gap_bins) {
            ++gap_bins;
            continue;
        }

        if (active_region) {
            emit_region(region_start, last_above_threshold, region_peak);
            active_region = false;
        }
    }

    if (active_region) {
        emit_region(region_start, last_above_threshold, region_peak);
    }

    return detections;
}

}  // namespace vsat
