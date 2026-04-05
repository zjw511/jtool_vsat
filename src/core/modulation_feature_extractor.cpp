#include "vsat/core/modulation_feature_extractor.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace vsat {

namespace {

double mean_of(const std::vector<float>& values, std::size_t begin, std::size_t end) {
    if (begin >= end || end > values.size()) {
        return 0.0;
    }

    double sum = 0.0;
    for (std::size_t index = begin; index < end; ++index) {
        sum += values[index];
    }
    return sum / static_cast<double>(end - begin);
}

double standard_deviation_of(const std::vector<double>& values) {
    if (values.size() < 2) {
        return 0.0;
    }

    const double mean = std::accumulate(values.begin(), values.end(), 0.0) /
                        static_cast<double>(values.size());

    double sum = 0.0;
    for (double value : values) {
        const double delta = value - mean;
        sum += delta * delta;
    }

    return std::sqrt(sum / static_cast<double>(values.size()));
}

}  // namespace

ModulationFeatureExtractor::ModulationFeatureExtractor(ModulationFeatureExtractorConfig config)
    : config_(config) {}

ModulationFeatures ModulationFeatureExtractor::extract(
    const SpectrumFrame& frame,
    const DetectionRegion& detection) const {
    ModulationFeatures features;

    if (frame.power_db.empty() || detection.end_bin < detection.start_bin ||
        detection.end_bin >= frame.power_db.size()) {
        return features;
    }

    const std::size_t detection_width = detection.end_bin - detection.start_bin + 1;
    const std::size_t padding_bins =
        static_cast<std::size_t>(std::llround(static_cast<double>(detection_width) * config_.padding_ratio));
    const std::size_t analysis_start = (detection.start_bin > padding_bins)
                                           ? (detection.start_bin - padding_bins)
                                           : 0;
    const std::size_t analysis_end =
        std::min(frame.power_db.size() - 1, detection.end_bin + padding_bins);

    std::vector<float> inband;
    inband.reserve(analysis_end - analysis_start + 1);
    for (std::size_t index = analysis_start; index <= analysis_end; ++index) {
        inband.push_back(frame.power_db[index]);
    }

    const double peak = *std::max_element(inband.begin(), inband.end());
    const double mean =
        std::accumulate(inband.begin(), inband.end(), 0.0) / static_cast<double>(inband.size());

    features.peak_to_mean_db = peak - mean;

    const double plateau_threshold = peak - 3.0;
    std::size_t plateau_bins = 0;
    for (float value : inband) {
        if (value >= plateau_threshold) {
            ++plateau_bins;
        }
    }
    features.plateau_ratio = static_cast<double>(plateau_bins) / static_cast<double>(inband.size());

    const std::size_t edge_bins = std::max<std::size_t>(1, inband.size() / 4);
    const std::size_t center_begin = inband.size() / 4;
    const std::size_t center_end = std::max(center_begin + 1, (inband.size() * 3) / 4);
    const double edge_mean =
        (mean_of(inband, 0, edge_bins) + mean_of(inband, inband.size() - edge_bins, inband.size())) * 0.5;
    const double center_mean = mean_of(inband, center_begin, center_end);
    features.edge_drop_db = center_mean - edge_mean;

    const std::size_t window = std::max<std::size_t>(1, config_.ripple_window);
    std::vector<double> residuals;
    residuals.reserve(inband.size());
    for (std::size_t index = 0; index < inband.size(); ++index) {
        const std::size_t begin = (index > window / 2) ? (index - window / 2) : 0;
        const std::size_t end = std::min(inband.size(), index + window / 2 + 1);
        const double local_mean = mean_of(inband, begin, end);
        residuals.push_back(static_cast<double>(inband[index]) - local_mean);
    }
    features.ripple_std_db = standard_deviation_of(residuals);

    const std::size_t half = std::max<std::size_t>(1, inband.size() / 2);
    const double left_mean = mean_of(inband, 0, half);
    const double right_mean = mean_of(inband, inband.size() - half, inband.size());
    features.symmetry_error_db = std::abs(left_mean - right_mean);

    return features;
}

}  // namespace vsat
