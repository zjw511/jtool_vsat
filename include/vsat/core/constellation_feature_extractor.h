#pragma once

#include "vsat/core/types.h"

namespace vsat {

class ConstellationFeatureExtractor {
public:
    ConstellationFeatures extract(const SynchronizedIQ& synchronized_iq) const;
};

}  // namespace vsat
