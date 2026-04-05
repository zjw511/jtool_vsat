#pragma once

#include "vsat/core/types.h"

#include <cstddef>

namespace vsat {

struct PreprocessorConfig {
    std::size_t smoothing_window = 5;
    bool remove_baseline = true;
};

class Preprocessor {
public:
    explicit Preprocessor(PreprocessorConfig config = {});

    SpectrumFrame process(const SpectrumFrame& input) const;

private:
    PreprocessorConfig config_;
};

}  // namespace vsat

