#pragma once

#include "vsat/core/carrier_detector.h"
#include "vsat/core/constellation_feature_extractor.h"
#include "vsat/core/demodulator.h"
#include "vsat/core/emitter_identifier.h"
#include "vsat/core/final_decoder.h"
#include "vsat/core/frame_parser.h"
#include "vsat/core/frame_synchronizer.h"
#include "vsat/core/gnss_navigation_solver.h"
#include "vsat/core/iq_synchronizer.h"
#include "vsat/core/modulation_classifier.h"
#include "vsat/core/modulation_feature_extractor.h"
#include "vsat/core/parameter_estimator.h"
#include "vsat/core/preprocessor.h"
#include "vsat/core/plugin_runtime.h"
#include "vsat/core/protocol_parser.h"
#include "vsat/core/result_sorter.h"

#include <vector>

namespace vsat {

class AnalyzerPipeline {
public:
    AnalyzerPipeline();

    std::vector<TargetReport> analyze(const SpectrumFrame& frame) const;

private:
    Preprocessor preprocessor_;
    CarrierDetector detector_;
    ParameterEstimator estimator_;
    ModulationFeatureExtractor feature_extractor_;
    IQSynchronizer iq_synchronizer_;
    ConstellationFeatureExtractor constellation_extractor_;
    ModulationClassifier classifier_;
    Demodulator demodulator_;
    EmitterIdentifier emitter_identifier_;
    ProtocolParser protocol_parser_;
    FrameSynchronizer frame_synchronizer_;
    FrameParser frame_parser_;
    ResultSorter result_sorter_;
    FinalDecoder final_decoder_;
    PluginRuntime plugin_runtime_;
    mutable GNSSNavigationSolver gnss_navigation_solver_;
};

}  // namespace vsat
