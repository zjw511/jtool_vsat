#pragma once

#include "vsat/core/types.h"

namespace vsat {

struct FrameSynchronizerConfig {
    int max_pattern_bit_errors = 4;
};

class FrameSynchronizer {
public:
    explicit FrameSynchronizer(FrameSynchronizerConfig config = {});

    FrameSyncResult synchronize(const TargetReport& report) const;

private:
    FrameSynchronizerConfig config_;
};

}  // namespace vsat
