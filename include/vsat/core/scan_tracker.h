#pragma once

#include "vsat/core/types.h"

#include <cstddef>
#include <vector>

namespace vsat {

struct FrameTargetReports {
    std::size_t frame_index = 0;
    double timestamp_s = 0.0;
    std::vector<TargetReport> reports;
};

struct ScanTrackSummary {
    std::size_t track_id = 0;
    std::size_t start_frame_index = 0;
    std::size_t end_frame_index = 0;
    double start_time_s = 0.0;
    double end_time_s = 0.0;
    DetectionRegion detection;
    ParameterEstimate parameters;
    ModulationType modulation_type = ModulationType::Unknown;
    double classification_confidence = 0.0;
    double average_snr_db = 0.0;
    std::size_t hit_count = 0;
};

struct ScanMergeResult {
    std::vector<FrameTargetReports> merged_frames;
    std::vector<ScanTrackSummary> tracks;
};

struct ScanTrackerConfig {
    std::size_t max_frame_gap = 1;
    double min_frequency_iou = 0.02;
    double within_frame_max_center_delta_ratio = 4.0;
    double within_frame_max_gap_ratio = 3.0;
    double cross_frame_max_center_delta_ratio = 2.0;
    double cross_frame_max_gap_ratio = 1.2;
};

ScanMergeResult merge_scan_detections(
    const std::vector<FrameTargetReports>& frames,
    const ScanTrackerConfig& config = {});

}  // namespace vsat
