#include "vsat/core/scan_tracker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace vsat {

namespace {

enum class MergeMode {
    WithinFrame,
    CrossFrame,
};

struct MutableTrack {
    std::size_t track_id = 0;
    std::size_t start_frame_index = 0;
    std::size_t end_frame_index = 0;
    double start_time_s = 0.0;
    double end_time_s = 0.0;
    std::vector<TargetReport> members;
    TargetReport summary;
};

bool is_psk(ModulationType type) {
    return type == ModulationType::BPSK ||
           type == ModulationType::QPSK ||
           type == ModulationType::PSK8;
}

bool is_qam(ModulationType type) {
    return type == ModulationType::QAM16 ||
           type == ModulationType::QAM64;
}

bool is_apsk(ModulationType type) {
    return type == ModulationType::APSK16 ||
           type == ModulationType::APSK32;
}

bool same_modulation_family(ModulationType lhs, ModulationType rhs) {
    if (lhs == ModulationType::Unknown || rhs == ModulationType::Unknown) {
        return true;
    }
    if (lhs == rhs) {
        return true;
    }
    return (is_psk(lhs) && is_psk(rhs)) ||
           (is_qam(lhs) && is_qam(rhs)) ||
           (is_apsk(lhs) && is_apsk(rhs));
}

std::size_t modulation_index(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return 1;
    case ModulationType::QPSK:
        return 2;
    case ModulationType::PSK8:
        return 3;
    case ModulationType::APSK16:
        return 4;
    case ModulationType::APSK32:
        return 5;
    case ModulationType::QAM16:
        return 6;
    case ModulationType::QAM64:
        return 7;
    default:
        return 0;
    }
}

double safe_bandwidth_hz(const TargetReport& report) {
    return std::max(
        std::max(report.detection.bandwidth_hz, report.parameters.bandwidth_hz),
        1.0);
}

double center_frequency_hz(const TargetReport& report) {
    if (report.parameters.center_frequency_hz != 0.0) {
        return report.parameters.center_frequency_hz;
    }
    return report.detection.center_frequency_hz;
}

double interval_start_hz(const TargetReport& report) {
    if (report.detection.freq_start_hz != 0.0 || report.detection.freq_end_hz != 0.0) {
        return report.detection.freq_start_hz;
    }
    return center_frequency_hz(report) - 0.5 * safe_bandwidth_hz(report);
}

double interval_end_hz(const TargetReport& report) {
    if (report.detection.freq_start_hz != 0.0 || report.detection.freq_end_hz != 0.0) {
        return report.detection.freq_end_hz;
    }
    return center_frequency_hz(report) + 0.5 * safe_bandwidth_hz(report);
}

double interval_iou(const TargetReport& lhs, const TargetReport& rhs) {
    const double start = std::max(interval_start_hz(lhs), interval_start_hz(rhs));
    const double end = std::min(interval_end_hz(lhs), interval_end_hz(rhs));
    const double intersection = std::max(0.0, end - start);
    const double union_width =
        std::max(interval_end_hz(lhs), interval_end_hz(rhs)) -
        std::min(interval_start_hz(lhs), interval_start_hz(rhs));
    return union_width > 0.0 ? (intersection / union_width) : 0.0;
}

double interval_gap_hz(const TargetReport& lhs, const TargetReport& rhs) {
    if (interval_end_hz(lhs) < interval_start_hz(rhs)) {
        return interval_start_hz(rhs) - interval_end_hz(lhs);
    }
    if (interval_end_hz(rhs) < interval_start_hz(lhs)) {
        return interval_start_hz(lhs) - interval_end_hz(rhs);
    }
    return 0.0;
}

TargetReport merge_report_cluster(const std::vector<TargetReport>& cluster) {
    TargetReport merged;
    if (cluster.empty()) {
        return merged;
    }

    std::size_t representative_index = 0;
    double representative_score = -std::numeric_limits<double>::infinity();
    std::array<double, 8> modulation_scores = {};
    double weighted_center_sum = 0.0;
    double weight_sum = 0.0;
    double min_freq = std::numeric_limits<double>::infinity();
    double max_freq = -std::numeric_limits<double>::infinity();
    double max_peak_power = -std::numeric_limits<double>::infinity();
    double max_symbol_rate = 0.0;
    double confidence_sum = 0.0;
    double detection_confidence_sum = 0.0;
    double snr_sum = 0.0;

    for (std::size_t index = 0; index < cluster.size(); ++index) {
        const TargetReport& report = cluster[index];
        const double weight = std::max(0.1, report.parameters.snr_db + 20.0);
        weighted_center_sum += center_frequency_hz(report) * weight;
        weight_sum += weight;
        min_freq = std::min(min_freq, interval_start_hz(report));
        max_freq = std::max(max_freq, interval_end_hz(report));
        max_peak_power = std::max(max_peak_power, report.detection.peak_power_db);
        max_symbol_rate = std::max(max_symbol_rate, report.parameters.symbol_rate_bps);
        confidence_sum += report.classification.confidence;
        detection_confidence_sum += report.detection.confidence;
        snr_sum += report.parameters.snr_db;
        modulation_scores[modulation_index(report.classification.type)] +=
            std::max(0.1, report.classification.confidence);

        const double score =
            report.classification.confidence * 4.0 +
            report.parameters.snr_db * 0.05 +
            report.detection.confidence;
        if (score > representative_score) {
            representative_score = score;
            representative_index = index;
        }
    }

    merged = cluster[representative_index];

    std::size_t dominant_index = 0;
    for (std::size_t index = 1; index < modulation_scores.size(); ++index) {
        if (modulation_scores[index] > modulation_scores[dominant_index]) {
            dominant_index = index;
        }
    }

    const double merged_center =
        (weight_sum > 0.0) ? (weighted_center_sum / weight_sum)
                           : center_frequency_hz(merged);
    const double merged_bandwidth = std::max(0.0, max_freq - min_freq);

    merged.detection.freq_start_hz = min_freq;
    merged.detection.freq_end_hz = max_freq;
    merged.detection.center_frequency_hz = 0.5 * (min_freq + max_freq);
    merged.detection.bandwidth_hz = merged_bandwidth;
    merged.detection.peak_power_db = max_peak_power;
    merged.detection.confidence =
        detection_confidence_sum / static_cast<double>(cluster.size());

    merged.parameters.center_frequency_hz = merged_center;
    merged.parameters.bandwidth_hz = merged_bandwidth;
    merged.parameters.symbol_rate_bps = max_symbol_rate;
    merged.parameters.snr_db = snr_sum / static_cast<double>(cluster.size());
    merged.parameters.confidence =
        confidence_sum / static_cast<double>(cluster.size());

    switch (dominant_index) {
    case 1:
        merged.classification.type = ModulationType::BPSK;
        break;
    case 2:
        merged.classification.type = ModulationType::QPSK;
        break;
    case 3:
        merged.classification.type = ModulationType::PSK8;
        break;
    case 4:
        merged.classification.type = ModulationType::APSK16;
        break;
    case 5:
        merged.classification.type = ModulationType::APSK32;
        break;
    case 6:
        merged.classification.type = ModulationType::QAM16;
        break;
    case 7:
        merged.classification.type = ModulationType::QAM64;
        break;
    default:
        merged.classification.type = ModulationType::Unknown;
        break;
    }

    merged.classification.confidence =
        modulation_scores[dominant_index] / static_cast<double>(cluster.size());
    return merged;
}

bool can_merge_reports(
    const TargetReport& lhs,
    const TargetReport& rhs,
    const ScanTrackerConfig& config,
    MergeMode mode) {
    if (!same_modulation_family(lhs.classification.type, rhs.classification.type)) {
        return false;
    }

    const double max_bandwidth = std::max(safe_bandwidth_hz(lhs), safe_bandwidth_hz(rhs));
    const double center_delta = std::abs(center_frequency_hz(lhs) - center_frequency_hz(rhs));
    const double iou = interval_iou(lhs, rhs);
    const double gap_hz = interval_gap_hz(lhs, rhs);

    const double center_ratio =
        (mode == MergeMode::WithinFrame)
            ? config.within_frame_max_center_delta_ratio
            : config.cross_frame_max_center_delta_ratio;
    const double gap_ratio =
        (mode == MergeMode::WithinFrame)
            ? config.within_frame_max_gap_ratio
            : config.cross_frame_max_gap_ratio;

    return iou >= config.min_frequency_iou ||
           center_delta <= center_ratio * max_bandwidth ||
           gap_hz <= gap_ratio * max_bandwidth;
}

double report_match_score(
    const TargetReport& lhs,
    const TargetReport& rhs,
    std::size_t frame_gap) {
    const double iou = interval_iou(lhs, rhs);
    const double max_bandwidth = std::max(safe_bandwidth_hz(lhs), safe_bandwidth_hz(rhs));
    const double center_delta = std::abs(center_frequency_hz(lhs) - center_frequency_hz(rhs));
    const double center_score = 1.0 - std::min(1.0, center_delta / std::max(1.0, max_bandwidth * 2.0));
    const double modulation_bonus =
        (lhs.classification.type == rhs.classification.type) ? 0.25 : 0.10;
    const double gap_penalty = 0.10 * static_cast<double>(frame_gap > 0 ? frame_gap - 1 : 0);
    return iou * 2.0 + center_score + modulation_bonus - gap_penalty;
}

std::vector<TargetReport> merge_reports_within_frame(
    std::vector<TargetReport> reports,
    const ScanTrackerConfig& config) {
    if (reports.size() <= 1) {
        return reports;
    }

    std::sort(
        reports.begin(),
        reports.end(),
        [](const TargetReport& lhs, const TargetReport& rhs) {
            return center_frequency_hz(lhs) < center_frequency_hz(rhs);
        });

    std::vector<TargetReport> merged_reports;
    std::vector<TargetReport> current_cluster;
    current_cluster.push_back(reports.front());
    TargetReport current_summary = reports.front();

    for (std::size_t index = 1; index < reports.size(); ++index) {
        if (can_merge_reports(current_summary, reports[index], config, MergeMode::WithinFrame)) {
            current_cluster.push_back(reports[index]);
            current_summary = merge_report_cluster(current_cluster);
            continue;
        }

        merged_reports.push_back(current_summary);
        current_cluster.clear();
        current_cluster.push_back(reports[index]);
        current_summary = reports[index];
    }

    merged_reports.push_back(current_summary);
    return merged_reports;
}

ScanTrackSummary finalize_track(const MutableTrack& track) {
    ScanTrackSummary summary;
    summary.track_id = track.track_id;
    summary.start_frame_index = track.start_frame_index;
    summary.end_frame_index = track.end_frame_index;
    summary.start_time_s = track.start_time_s;
    summary.end_time_s = track.end_time_s;
    summary.detection = track.summary.detection;
    summary.parameters = track.summary.parameters;
    summary.modulation_type = track.summary.classification.type;
    summary.classification_confidence = track.summary.classification.confidence;
    summary.hit_count = track.members.size();

    double snr_sum = 0.0;
    for (const TargetReport& report : track.members) {
        snr_sum += report.parameters.snr_db;
    }
    summary.average_snr_db =
        track.members.empty() ? 0.0 : (snr_sum / static_cast<double>(track.members.size()));
    return summary;
}

MutableTrack merge_track_cluster(const std::vector<MutableTrack>& cluster) {
    MutableTrack merged;
    if (cluster.empty()) {
        return merged;
    }

    merged.track_id = cluster.front().track_id;
    merged.start_frame_index = cluster.front().start_frame_index;
    merged.end_frame_index = cluster.front().end_frame_index;
    merged.start_time_s = cluster.front().start_time_s;
    merged.end_time_s = cluster.front().end_time_s;

    for (const MutableTrack& track : cluster) {
        merged.start_frame_index = std::min(merged.start_frame_index, track.start_frame_index);
        merged.end_frame_index = std::max(merged.end_frame_index, track.end_frame_index);
        merged.start_time_s = std::min(merged.start_time_s, track.start_time_s);
        merged.end_time_s = std::max(merged.end_time_s, track.end_time_s);
        merged.members.insert(merged.members.end(), track.members.begin(), track.members.end());
    }

    merged.summary = merge_report_cluster(merged.members);
    return merged;
}

std::vector<MutableTrack> merge_overlapping_tracks(
    std::vector<MutableTrack> tracks,
    const ScanTrackerConfig& config) {
    if (tracks.size() <= 1) {
        return tracks;
    }

    std::sort(
        tracks.begin(),
        tracks.end(),
        [](const MutableTrack& lhs, const MutableTrack& rhs) {
            return center_frequency_hz(lhs.summary) < center_frequency_hz(rhs.summary);
        });

    std::vector<MutableTrack> merged_tracks;
    std::vector<MutableTrack> current_cluster;
    current_cluster.push_back(tracks.front());
    MutableTrack current_summary = tracks.front();

    for (std::size_t index = 1; index < tracks.size(); ++index) {
        if (can_merge_reports(current_summary.summary, tracks[index].summary, config, MergeMode::CrossFrame)) {
            current_cluster.push_back(tracks[index]);
            current_summary = merge_track_cluster(current_cluster);
            continue;
        }

        merged_tracks.push_back(merge_track_cluster(current_cluster));
        current_cluster.clear();
        current_cluster.push_back(tracks[index]);
        current_summary = tracks[index];
    }

    merged_tracks.push_back(merge_track_cluster(current_cluster));

    for (std::size_t index = 0; index < merged_tracks.size(); ++index) {
        merged_tracks[index].track_id = index + 1;
    }
    return merged_tracks;
}

}  // namespace

ScanMergeResult merge_scan_detections(
    const std::vector<FrameTargetReports>& frames,
    const ScanTrackerConfig& config) {
    ScanMergeResult result;
    result.merged_frames.reserve(frames.size());

    for (const FrameTargetReports& frame : frames) {
        FrameTargetReports merged_frame;
        merged_frame.frame_index = frame.frame_index;
        merged_frame.timestamp_s = frame.timestamp_s;
        merged_frame.reports = merge_reports_within_frame(frame.reports, config);
        result.merged_frames.push_back(std::move(merged_frame));
    }

    std::vector<MutableTrack> tracks;
    std::size_t next_track_id = 1;

    for (const FrameTargetReports& frame : result.merged_frames) {
        std::vector<bool> track_used(tracks.size(), false);

        for (const TargetReport& report : frame.reports) {
            int best_track_index = -1;
            double best_score = -std::numeric_limits<double>::infinity();

            for (std::size_t track_index = 0; track_index < tracks.size(); ++track_index) {
                MutableTrack& track = tracks[track_index];
                if (track_used[track_index] || track.end_frame_index == frame.frame_index) {
                    continue;
                }

                const std::size_t frame_gap =
                    (frame.frame_index >= track.end_frame_index)
                        ? (frame.frame_index - track.end_frame_index)
                        : 0;
                if (frame_gap == 0 || frame_gap > (config.max_frame_gap + 1)) {
                    continue;
                }
                if (!can_merge_reports(track.summary, report, config, MergeMode::CrossFrame)) {
                    continue;
                }

                const double score = report_match_score(track.summary, report, frame_gap);
                if (score > best_score) {
                    best_score = score;
                    best_track_index = static_cast<int>(track_index);
                }
            }

            if (best_track_index >= 0) {
                MutableTrack& track = tracks[static_cast<std::size_t>(best_track_index)];
                track.members.push_back(report);
                track.end_frame_index = frame.frame_index;
                track.end_time_s = frame.timestamp_s;
                track.summary = merge_report_cluster(track.members);
                track_used[static_cast<std::size_t>(best_track_index)] = true;
                continue;
            }

            MutableTrack track;
            track.track_id = next_track_id++;
            track.start_frame_index = frame.frame_index;
            track.end_frame_index = frame.frame_index;
            track.start_time_s = frame.timestamp_s;
            track.end_time_s = frame.timestamp_s;
            track.members.push_back(report);
            track.summary = report;
            tracks.push_back(std::move(track));
            track_used.push_back(true);
        }
    }

    const std::vector<MutableTrack> merged_tracks = merge_overlapping_tracks(std::move(tracks), config);
    result.tracks.reserve(merged_tracks.size());
    for (const MutableTrack& track : merged_tracks) {
        result.tracks.push_back(finalize_track(track));
    }

    std::sort(
        result.tracks.begin(),
        result.tracks.end(),
        [](const ScanTrackSummary& lhs, const ScanTrackSummary& rhs) {
            if (lhs.start_frame_index != rhs.start_frame_index) {
                return lhs.start_frame_index < rhs.start_frame_index;
            }
            return lhs.parameters.center_frequency_hz < rhs.parameters.center_frequency_hz;
        });

    return result;
}

}  // namespace vsat
