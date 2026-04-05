#pragma once

#include "vsat/core/types.h"

namespace vsat {

class IQSynchronizer {
public:
    SynchronizedIQ synchronize(const SpectrumFrame& frame, const DetectionRegion& detection) const;
};

}  // namespace vsat
