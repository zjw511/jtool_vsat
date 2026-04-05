#pragma once

#include "vsat/core/types.h"

namespace vsat {

class EmitterIdentifier {
public:
    EmitterIdentity identify(
        const ParameterEstimate& estimate,
        const ClassificationResult& classification) const;
};

}  // namespace vsat

