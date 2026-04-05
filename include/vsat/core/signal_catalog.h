#pragma once

#include "vsat/core/types.h"

#include <cstddef>
#include <vector>

namespace vsat {

struct SignalCatalogQuery {
    double center_frequency_hz = 0.0;
    double bandwidth_hz = 0.0;
    double symbol_rate_bps = 0.0;
    ModulationType modulation_type = ModulationType::Unknown;
    ProtocolFamily protocol_family = ProtocolFamily::Unknown;
};

std::vector<SignalCatalogMatch> match_signal_catalog(
    const SignalCatalogQuery& query,
    std::size_t max_matches = 4);

}  // namespace vsat
