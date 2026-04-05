#pragma once

#include "vsat/core/types.h"

#include <cstddef>

namespace vsat {

struct DemodulatorConfig {
    std::size_t output_bits = 128;
};

class Demodulator {
public:
    explicit Demodulator(DemodulatorConfig config = {});

    DemodulationResult demodulate(
        const SynchronizedIQ& synchronized_iq,
        const ParameterEstimate& estimate,
        const ClassificationResult& classification) const;

private:
    DemodulatorConfig config_;
};

}  // namespace vsat
