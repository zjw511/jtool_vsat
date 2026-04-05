function features = extract_modulation_features(raw_frame, detection, ripple_window, padding_ratio)
    if nargin < 3
        ripple_window = 5;
    end
    if nargin < 4
        padding_ratio = 0.0;
    end

    detection_width = detection.end_bin - detection.start_bin + 1;
    padding_bins = round(detection_width * padding_ratio);
    analysis_start = max(1, detection.start_bin - padding_bins);
    analysis_end = min(numel(raw_frame.power_db), detection.end_bin + padding_bins);

    inband = raw_frame.power_db(analysis_start:analysis_end);
    peak_power_db = max(inband);
    mean_power_db = mean(inband);

    features.peak_to_mean_db = peak_power_db - mean_power_db;
    features.plateau_ratio = mean(inband >= (peak_power_db - 3.0));

    edge_bins = max(1, floor(numel(inband) / 4));
    center_begin = floor(numel(inband) / 4) + 1;
    center_end = max(center_begin, floor(numel(inband) * 3 / 4));
    edge_mean = 0.5 * (mean(inband(1:edge_bins)) + mean(inband(end - edge_bins + 1:end)));
    center_mean = mean(inband(center_begin:center_end));
    features.edge_drop_db = center_mean - edge_mean;

    residual = inband - movmean(inband, ripple_window);
    features.ripple_std_db = std(residual);

    half = max(1, floor(numel(inband) / 2));
    left_mean = mean(inband(1:half));
    right_mean = mean(inband(end - half + 1:end));
    features.symmetry_error_db = abs(left_mean - right_mean);
end
