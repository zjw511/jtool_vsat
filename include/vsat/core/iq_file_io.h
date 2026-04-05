#pragma once

#include "vsat/core/types.h"

#include <cstddef>
#include <string>

namespace vsat {

struct IQFileLoadConfig {
    std::string path;
    double sample_rate_hz = 0.0;
    double center_frequency_hz = 0.0;
    std::size_t samples_per_symbol = 4;
    std::size_t max_complex_samples = 4096;
};

struct SpectrumBuildConfig {
    std::size_t fft_size = 1024;
    std::size_t hop_size = 0;
    bool max_hold = false;
};

IQSlice load_iq_f32le_file(const IQFileLoadConfig& config);
IQSlice load_iq_i16le_file(const IQFileLoadConfig& config);

SpectrumFrame build_spectrum_frame_from_iq(
    const IQSlice& iq_slice,
    std::size_t fft_size = 1024);

SpectrumFrame build_spectrum_frame_from_iq(
    const IQSlice& iq_slice,
    const SpectrumBuildConfig& config);

std::vector<SpectrumFrame> build_spectrum_frames_from_iq(
    const IQSlice& iq_slice,
    const SpectrumBuildConfig& config);

}  // namespace vsat
