#pragma once

#include "vsat/core/types.h"

namespace vsat {

class FrameParser {
public:
    FrameParseResult parse(const TargetReport& report) const;
};

}  // namespace vsat
