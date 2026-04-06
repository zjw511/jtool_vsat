#pragma once

#include "vsat/core/types.h"

#include <cstdint>
#include <string>
#include <vector>

namespace vsat {

class GNSSNavigationSolver {
public:
    GNSSNavigationSolver();

    void solve(std::vector<TargetReport>& reports) const;

    struct SatelliteCacheEntry {
        std::string satellite_key;
        std::string constellation_hint;
        std::string prn_label;
        int prn = 0;
        int seen_subframe_mask = 0;
        double latest_tow_s = 0.0;
        double latest_pseudorange_m = 0.0;
        double latest_range_rate_mps = 0.0;
        bool has_tow = false;
        bool has_pseudorange = false;
        bool has_range_rate = false;
        std::uint64_t update_generation = 0;
        std::vector<ProtocolField> fields;
    };

private:
    SatelliteCacheEntry& find_or_create_entry(
        const std::string& satellite_key,
        const std::string& constellation_hint,
        const std::string& prn_label,
        int prn) const;

    mutable std::vector<SatelliteCacheEntry> cache_;
    mutable std::uint64_t update_generation_ = 0;
};

}  // namespace vsat
