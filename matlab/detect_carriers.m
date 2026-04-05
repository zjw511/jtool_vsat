function detections = detect_carriers(frame, detection_margin_db, min_bins, max_gap_bins)
    if nargin < 2
        detection_margin_db = 6.0;
    end
    if nargin < 3
        min_bins = 3;
    end
    if nargin < 4
        max_gap_bins = 1;
    end

    noise_floor_db = median(frame.power_db);
    threshold_db = noise_floor_db + detection_margin_db;
    bin_width_hz = frame.sample_rate_hz / numel(frame.power_db);
    start_frequency_hz = frame.center_frequency_hz - frame.sample_rate_hz / 2.0;

    detections = struct( ...
        'start_bin', {}, ...
        'end_bin', {}, ...
        'freq_start_hz', {}, ...
        'freq_end_hz', {}, ...
        'center_frequency_hz', {}, ...
        'bandwidth_hz', {}, ...
        'peak_power_db', {}, ...
        'confidence', {});

    active_region = false;
    region_start = 0;
    last_above_threshold = 0;
    gap_bins = 0;
    region_peak = 0.0;

    for index = 1:numel(frame.power_db)
        power_db = frame.power_db(index);
        above_threshold = power_db >= threshold_db;

        if above_threshold && ~active_region
            active_region = true;
            region_start = index;
            last_above_threshold = index;
            gap_bins = 0;
            region_peak = power_db;
            continue;
        end

        if above_threshold && active_region
            region_peak = max(region_peak, power_db);
            last_above_threshold = index;
            gap_bins = 0;
            continue;
        end

        if active_region && gap_bins < max_gap_bins
            gap_bins = gap_bins + 1;
            continue;
        end

        if active_region
            detections = append_detection( ...
                detections, region_start, last_above_threshold, region_peak, ...
                min_bins, threshold_db, start_frequency_hz, bin_width_hz);
            active_region = false;
        end
    end

    if active_region
        detections = append_detection( ...
            detections, region_start, last_above_threshold, region_peak, ...
            min_bins, threshold_db, start_frequency_hz, bin_width_hz);
    end
end

function detections = append_detection( ...
    detections, region_start, region_end, region_peak, ...
    min_bins, threshold_db, start_frequency_hz, bin_width_hz)

    if (region_end - region_start + 1) < min_bins
        return;
    end

    freq_start_hz = start_frequency_hz + (region_start - 0.5) * bin_width_hz;
    freq_end_hz = start_frequency_hz + (region_end - 0.5) * bin_width_hz;

    detection.start_bin = region_start;
    detection.end_bin = region_end;
    detection.freq_start_hz = freq_start_hz;
    detection.freq_end_hz = freq_end_hz;
    detection.center_frequency_hz = 0.5 * (freq_start_hz + freq_end_hz);
    detection.bandwidth_hz = freq_end_hz - freq_start_hz + bin_width_hz;
    detection.peak_power_db = region_peak;
    detection.confidence = min(0.99, max(0.1, (region_peak - threshold_db) / 12.0));

    detections(end + 1) = detection;
end

