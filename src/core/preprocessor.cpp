#include "vsat/core/preprocessor.h"

#include <algorithm>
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

Preprocessor::Preprocessor(PreprocessorConfig config) : config_(config) {}

SpectrumFrame Preprocessor::process(const SpectrumFrame& input) const {
    SpectrumFrame output = input;
    if (output.power_db.empty()) {
        return output;
    }

    const std::size_t window = std::max<std::size_t>(1, config_.smoothing_window);
    std::vector<float> smoothed(output.power_db.size(), 0.0f);

    for (std::size_t index = 0; index < output.power_db.size(); ++index) {
        const std::size_t begin = (index > window / 2) ? (index - window / 2) : 0;
        const std::size_t end = std::min(output.power_db.size(), index + window / 2 + 1);

        float sum = 0.0f;
        for (std::size_t current = begin; current < end; ++current) {
            sum += output.power_db[current];
        }
        smoothed[index] = sum / static_cast<float>(end - begin);
    }

    if (config_.remove_baseline) {
        const float baseline = median_of(smoothed);
        for (float& value : smoothed) {
            value -= baseline;
        }
    }

    output.power_db = std::move(smoothed);
    return output;
}

}  // namespace vsat

