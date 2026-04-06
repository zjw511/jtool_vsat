#include "vsat/core/pipeline.h"

namespace vsat {

namespace {

IQSlice select_best_iq_slice(const SpectrumFrame& frame, const DetectionRegion& detection) {
    IQSlice best;
    if (frame.iq_slices.empty()) {
        return best;
    }

    double best_delta_hz = 0.0;
    bool initialized = false;
    for (const IQSlice& slice : frame.iq_slices) {
        const double delta_hz = std::abs(slice.center_frequency_hz - detection.center_frequency_hz);
        if (!initialized || delta_hz < best_delta_hz) {
            best = slice;
            best_delta_hz = delta_hz;
            initialized = true;
        }
    }
    return best;
}

}  // namespace

AnalyzerPipeline::AnalyzerPipeline() = default;

std::vector<TargetReport> AnalyzerPipeline::analyze(const SpectrumFrame& frame) const {
    const SpectrumFrame processed = preprocessor_.process(frame);
    const std::vector<DetectionRegion> detections = detector_.detect(processed);

    std::vector<TargetReport> reports;
    reports.reserve(detections.size());

    for (const DetectionRegion& detection : detections) {
        TargetReport report;
        report.detection = detection;
        report.parameters = estimator_.estimate(frame, detection);
        report.modulation_features = feature_extractor_.extract(frame, detection);
        report.iq_capture = select_best_iq_slice(frame, detection);
        const SynchronizedIQ synchronized_iq = iq_synchronizer_.synchronize(frame, detection);
        report.constellation_features = constellation_extractor_.extract(synchronized_iq);
        report.classification = classifier_.classify(
            report.parameters,
            report.modulation_features,
            report.constellation_features);
        report.demodulation = demodulator_.demodulate(
            synchronized_iq,
            report.parameters,
            report.classification);
        report.emitter = emitter_identifier_.identify(report.parameters, report.classification);
        report.protocol = protocol_parser_.parse(report);
        report.frame_sync = frame_synchronizer_.synchronize(report);
        report.frame_parse = frame_parser_.parse(report);
        reports.push_back(report);
    }

    gnss_navigation_solver_.solve(reports);

    for (auto& report : reports) {
        report.sorted = result_sorter_.classify(report);
        report.final_decode = final_decoder_.decode(report);
        report.final_decode = plugin_runtime_.finalize(report, report.final_decode);
    }

    return reports;
}

}  // namespace vsat
