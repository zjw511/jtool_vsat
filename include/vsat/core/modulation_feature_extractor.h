#pragma once

#include "vsat/core/types.h"

#include <cstddef>

namespace vsat {

struct ModulationFeatureExtractorConfig {
    std::size_t ripple_window = 5;
    double padding_ratio = 0.0;
};

class ModulationFeatureExtractor {
public:
    explicit ModulationFeatureExtractor(ModulationFeatureExtractorConfig config = {});

    ModulationFeatures extract(const SpectrumFrame& frame, const DetectionRegion& detection) const;

private:
    ModulationFeatureExtractorConfig config_;
};

}  // namespace vsat
