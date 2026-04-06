#pragma once

#include "vsat/core/types.h"

namespace vsat {

class PluginRuntime {
public:
    FinalDecodeResult finalize(const TargetReport& report, const FinalDecodeResult& decoded) const;
};

}  // namespace vsat
