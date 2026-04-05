#pragma once

#include "vsat/core/types.h"

namespace vsat {

struct ParameterEstimatorConfig {
    double assumed_rolloff = 0.20;
};

class ParameterEstimator {
public:
    explicit ParameterEstimator(ParameterEstimatorConfig config = {});

    ParameterEstimate estimate(const SpectrumFrame& frame, const DetectionRegion& detection) const;

private:
    ParameterEstimatorConfig config_;
};

}  // namespace vsat
