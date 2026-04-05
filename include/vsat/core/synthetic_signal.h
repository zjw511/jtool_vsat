#pragma once

#include "vsat/core/types.h"

#include <cstddef>
#include <vector>

namespace vsat {

struct SyntheticCarrier {
    double offset_hz = 0.0;
    double bandwidth_hz = 0.0;
    double peak_power_db = 0.0;
    ModulationType modulation_hint = ModulationType::Unknown;
    std::size_t iq_symbol_count = 256;
    std::size_t samples_per_symbol = 4;
    std::size_t timing_offset_samples = 1;
    double frequency_offset_hz = 0.0;
    double phase_offset_rad = 0.0;
};

struct SyntheticSpectrumConfig {
    std::size_t bins = 512;
    double sample_rate_hz = 1.0e9;
    double center_frequency_hz = 12.0e9;
    double noise_floor_db = -65.0;
    double noise_jitter_db = 1.0;
    std::uint32_t random_seed = 42;
    std::vector<SyntheticCarrier> carriers;
};

SpectrumFrame generate_synthetic_spectrum(const SyntheticSpectrumConfig& config);

}  // namespace vsat
