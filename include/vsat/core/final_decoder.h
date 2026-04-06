#pragma once

#include "vsat/core/types.h"

namespace vsat {

class FinalDecoder {
public:
    FinalDecodeResult decode(const TargetReport& report) const;
};

}  // namespace vsat
