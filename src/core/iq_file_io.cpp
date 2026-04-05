#include "vsat/core/iq_file_io.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

namespace vsat {

namespace {

using Complex = std::complex<float>;

template <typename SampleT>
std::vector<SampleT> read_interleaved_samples(
    const IQFileLoadConfig& config,
    const char* format_name) {
    if (config.path.empty()) {
        throw std::runtime_error("IQ file path is empty.");
    }
    if (config.sample_rate_hz <= 0.0) {
        throw std::runtime_error("IQ sample rate must be positive.");
    }

    std::ifstream input(config.path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Failed to open IQ file: " + config.path);
    }

    input.seekg(0, std::ios::end);
    const std::streamoff bytes = input.tellg();
    input.seekg(0, std::ios::beg);

    if (bytes <= 0 || (bytes % static_cast<std::streamoff>(sizeof(SampleT) * 2)) != 0) {
        throw std::runtime_error(std::string("IQ file size is invalid for ") + format_name + " interleaved IQ data.");
    }

    const std::size_t complex_count =
        static_cast<std::size_t>(bytes / static_cast<std::streamoff>(sizeof(SampleT) * 2));
    const std::size_t limited_count =
        (config.max_complex_samples > 0) ? std::min(complex_count, config.max_complex_samples) : complex_count;

    std::vector<SampleT> raw(limited_count * 2);
    input.read(reinterpret_cast<char*>(raw.data()),
               static_cast<std::streamsize>(raw.size() * sizeof(SampleT)));
    if (!input) {
        throw std::runtime_error("Failed to read IQ samples from file: " + config.path);
    }

    return raw;
}

IQSlice make_iq_slice_from_floats(
    const IQFileLoadConfig& config,
    const std::vector<float>& interleaved) {
    const std::size_t complex_count = interleaved.size() / 2;

    IQSlice slice;
    slice.sample_rate_hz = config.sample_rate_hz;
    slice.center_frequency_hz = config.center_frequency_hz;
    slice.samples_per_symbol = std::max<std::size_t>(1, config.samples_per_symbol);
    slice.samples.reserve(complex_count);

    for (std::size_t index = 0; index < complex_count; ++index) {
        slice.samples.emplace_back(interleaved[index * 2], interleaved[index * 2 + 1]);
    }

    return slice;
}

std::size_t clamp_fft_size(std::size_t requested, std::size_t sample_count) {
    std::size_t size = 1;
    while (size < requested && size < sample_count) {
        size <<= 1;
    }
    if (size > sample_count) {
        size >>= 1;
    }
    return std::max<std::size_t>(8, size);
}

void fft_inplace(std::vector<std::complex<float>>& data) {
    const std::size_t n = data.size();
    if (n <= 1) {
        return;
    }

    for (std::size_t index = 1, bit = 0; index < n; ++index) {
        std::size_t mask = n >> 1;
        for (; bit & mask; mask >>= 1) {
            bit ^= mask;
        }
        bit ^= mask;
        if (index < bit) {
            std::swap(data[index], data[bit]);
        }
    }

    for (std::size_t length = 2; length <= n; length <<= 1) {
        const float angle = static_cast<float>(-2.0 * 3.14159265358979323846 / static_cast<double>(length));
        const std::complex<float> wlen(std::cos(angle), std::sin(angle));
        for (std::size_t offset = 0; offset < n; offset += length) {
            std::complex<float> w(1.0f, 0.0f);
            for (std::size_t index = 0; index < length / 2; ++index) {
                const std::complex<float> u = data[offset + index];
                const std::complex<float> v = data[offset + index + length / 2] * w;
                data[offset + index] = u + v;
                data[offset + index + length / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

std::vector<float> hann_window(std::size_t size) {
    std::vector<float> window(size, 1.0f);
    if (size <= 1) {
        return window;
    }

    for (std::size_t index = 0; index < size; ++index) {
        window[index] = static_cast<float>(
            0.5 - 0.5 * std::cos((2.0 * 3.14159265358979323846 * static_cast<double>(index)) /
                                 static_cast<double>(size - 1)));
    }
    return window;
}

std::vector<float> compute_power_spectrum_linear(
    const std::vector<std::complex<float>>& samples,
    std::size_t start,
    std::size_t size,
    const std::vector<float>& window) {
    std::vector<std::complex<float>> spectrum(size, std::complex<float>(0.0f, 0.0f));
    for (std::size_t index = 0; index < size; ++index) {
        spectrum[index] = samples[start + index] * window[index];
    }

    fft_inplace(spectrum);

    std::vector<float> power_linear(size, 0.0f);
    const std::size_t half = size / 2;
    for (std::size_t index = 0; index < size; ++index) {
        const std::size_t shifted = (index + half) % size;
        const float power = std::norm(spectrum[shifted]) / static_cast<float>(size);
        power_linear[index] = power;
    }
    return power_linear;
}

float linear_power_to_db(float power) {
    constexpr float epsilon = 1.0e-12f;
    return 10.0f * std::log10(std::max(power, epsilon));
}

std::vector<std::size_t> build_frame_starts(
    std::size_t sample_count,
    std::size_t frame_size,
    std::size_t hop_size) {
    std::vector<std::size_t> starts;
    starts.push_back(0);

    if (sample_count > frame_size) {
        for (std::size_t start = hop_size; start + frame_size <= sample_count; start += hop_size) {
            starts.push_back(start);
        }
        const std::size_t last_start = sample_count - frame_size;
        if (starts.back() != last_start) {
            starts.push_back(last_start);
        }
    }

    return starts;
}

IQSlice slice_iq_window(const IQSlice& source, std::size_t start, std::size_t size) {
    IQSlice windowed;
    windowed.sample_rate_hz = source.sample_rate_hz;
    windowed.center_frequency_hz = source.center_frequency_hz;
    windowed.modulation_hint = source.modulation_hint;
    windowed.samples_per_symbol = source.samples_per_symbol;
    windowed.samples.reserve(size);

    const auto begin = source.samples.begin() + static_cast<std::ptrdiff_t>(start);
    const auto end = begin + static_cast<std::ptrdiff_t>(size);
    windowed.samples.assign(begin, end);
    return windowed;
}

}  // namespace

IQSlice load_iq_f32le_file(const IQFileLoadConfig& config) {
    const std::vector<float> raw = read_interleaved_samples<float>(config, "float32");
    return make_iq_slice_from_floats(config, raw);
}

IQSlice load_iq_i16le_file(const IQFileLoadConfig& config) {
    const std::vector<std::int16_t> raw = read_interleaved_samples<std::int16_t>(config, "int16");
    std::vector<float> normalized(raw.size(), 0.0f);
    constexpr float scale = 1.0f / 32768.0f;
    for (std::size_t index = 0; index < raw.size(); ++index) {
        normalized[index] = static_cast<float>(raw[index]) * scale;
    }
    return make_iq_slice_from_floats(config, normalized);
}

SpectrumFrame build_spectrum_frame_from_iq(const IQSlice& iq_slice, std::size_t fft_size) {
    return build_spectrum_frame_from_iq(iq_slice, SpectrumBuildConfig{fft_size, 0, false});
}

SpectrumFrame build_spectrum_frame_from_iq(const IQSlice& iq_slice, const SpectrumBuildConfig& config) {
    SpectrumFrame frame;
    frame.sample_rate_hz = iq_slice.sample_rate_hz;
    frame.center_frequency_hz = iq_slice.center_frequency_hz;
    frame.iq_slices.push_back(iq_slice);

    if (iq_slice.samples.empty()) {
        return frame;
    }

    const std::size_t size = clamp_fft_size(config.fft_size, iq_slice.samples.size());
    const std::vector<float> window = hann_window(size);
    const std::size_t hop_size =
        (config.hop_size > 0) ? config.hop_size : std::max<std::size_t>(1, size / 2);
    const std::vector<std::size_t> starts = build_frame_starts(iq_slice.samples.size(), size, hop_size);

    std::vector<float> aggregated(size, config.max_hold ? 0.0f : 0.0f);
    std::size_t frame_count = 0;
    for (std::size_t start : starts) {
        const std::vector<float> frame_power =
            compute_power_spectrum_linear(iq_slice.samples, start, size, window);
        if (config.max_hold) {
            for (std::size_t index = 0; index < size; ++index) {
                aggregated[index] = std::max(aggregated[index], frame_power[index]);
            }
        } else {
            for (std::size_t index = 0; index < size; ++index) {
                aggregated[index] += frame_power[index];
            }
        }
        ++frame_count;
    }

    frame.power_db.resize(size, 0.0f);
    for (std::size_t index = 0; index < size; ++index) {
        const float power = (config.max_hold || frame_count == 0)
                                ? aggregated[index]
                                : aggregated[index] / static_cast<float>(frame_count);
        frame.power_db[index] = linear_power_to_db(power);
    }

    return frame;
}

std::vector<SpectrumFrame> build_spectrum_frames_from_iq(
    const IQSlice& iq_slice,
    const SpectrumBuildConfig& config) {
    std::vector<SpectrumFrame> frames;
    if (iq_slice.samples.empty()) {
        return frames;
    }

    const std::size_t size = clamp_fft_size(config.fft_size, iq_slice.samples.size());
    const std::vector<float> window = hann_window(size);
    const std::size_t hop_size =
        (config.hop_size > 0) ? config.hop_size : std::max<std::size_t>(1, size / 2);
    const std::vector<std::size_t> starts = build_frame_starts(iq_slice.samples.size(), size, hop_size);

    frames.reserve(starts.size());
    for (std::size_t start : starts) {
        SpectrumFrame frame;
        frame.sample_rate_hz = iq_slice.sample_rate_hz;
        frame.center_frequency_hz = iq_slice.center_frequency_hz;
        frame.timestamp_s =
            (iq_slice.sample_rate_hz > 0.0) ? static_cast<double>(start) / iq_slice.sample_rate_hz : 0.0;
        frame.iq_slices.push_back(slice_iq_window(iq_slice, start, size));

        const std::vector<float> power_linear =
            compute_power_spectrum_linear(iq_slice.samples, start, size, window);
        frame.power_db.resize(size, 0.0f);
        for (std::size_t index = 0; index < size; ++index) {
            frame.power_db[index] = linear_power_to_db(power_linear[index]);
        }

        frames.push_back(std::move(frame));
    }

    return frames;
}

}  // namespace vsat
