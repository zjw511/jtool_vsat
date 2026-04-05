#pragma once

#include "vsat/core/types.h"

namespace vsat {

class ResultSorter {
public:
    SortedSignalResult classify(const TargetReport& report) const;
};

}  // namespace vsat
