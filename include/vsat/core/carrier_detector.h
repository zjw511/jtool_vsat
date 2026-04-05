#pragma once

#include "vsat/core/types.h"

#include <cstddef>
#include <vector>

namespace vsat {

struct CarrierDetectorConfig {
    float detection_margin_db = 6.0f;
    std::size_t min_bins = 3;
    std::size_t max_gap_bins = 1;
};

class CarrierDetector {
public:
    explicit CarrierDetector(CarrierDetectorConfig config = {});

    std::vector<DetectionRegion> detect(const SpectrumFrame& frame) const;

private:
    CarrierDetectorConfig config_;
};

}  // namespace vsat
