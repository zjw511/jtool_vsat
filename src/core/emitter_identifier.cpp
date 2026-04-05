#include "vsat/core/emitter_identifier.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>

namespace vsat {

EmitterIdentity EmitterIdentifier::identify(
    const ParameterEstimate& estimate,
    const ClassificationResult& classification) const {
    const auto rounded_frequency_khz =
        static_cast<long long>(std::llround(estimate.center_frequency_hz / 1.0e3));
    const auto rounded_bandwidth_khz =
        static_cast<long long>(std::llround(estimate.bandwidth_hz / 1.0e3));
    const auto rounded_symbol_rate_khz =
        static_cast<long long>(std::llround(estimate.symbol_rate_bps / 1.0e3));
    const auto rounded_snr_x10 =
        static_cast<long long>(std::llround(estimate.snr_db * 10.0));

    std::ostringstream key_stream;
    key_stream << "f=" << rounded_frequency_khz
               << "|bw=" << rounded_bandwidth_khz
               << "|sr=" << rounded_symbol_rate_khz
               << "|snr10=" << rounded_snr_x10
               << "|mod=" << to_string(classification.type);
    const std::string key = key_stream.str();

    const std::size_t digest = std::hash<std::string>{}(key);

    std::ostringstream id_stream;
    id_stream << "EMITTER-"
              << to_string(classification.type)
              << "-"
              << std::hex << std::uppercase
              << (digest & 0xFFFFFF);

    EmitterIdentity identity;
    identity.emitter_id = id_stream.str();
    double confidence = 0.32;
    confidence += 0.36 * std::clamp(classification.confidence, 0.0, 1.0);
    confidence += estimate.center_frequency_hz > 0.0 ? 0.12 : 0.0;
    confidence += estimate.bandwidth_hz > 0.0 ? 0.10 : 0.0;
    confidence += estimate.symbol_rate_bps > 0.0 ? 0.10 : 0.0;
    confidence += estimate.snr_db > 0.0 ? 0.08 : 0.0;
    identity.confidence = std::clamp(confidence, 0.0, 1.0);
    return identity;
}

}  // namespace vsat
