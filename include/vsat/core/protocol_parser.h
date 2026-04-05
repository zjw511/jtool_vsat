#pragma once

#include "vsat/core/types.h"

namespace vsat {

struct ProtocolParserConfig {
    std::size_t minimum_candidate_bits = 4;
};

class ProtocolParser {
public:
    explicit ProtocolParser(ProtocolParserConfig config = {});

    ProtocolParseResult parse(const TargetReport& report) const;

private:
    ProtocolFrameHandoff build_handoff(const TargetReport& report) const;

    ProtocolParserConfig config_;
};

}  // namespace vsat
