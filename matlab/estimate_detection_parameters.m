function estimate = estimate_detection_parameters(raw_frame, detection, assumed_rolloff)
    if nargin < 3
        assumed_rolloff = 0.20;
    end

    inside_power = raw_frame.power_db(detection.start_bin:detection.end_bin);
    mask = true(size(raw_frame.power_db));
    mask(detection.start_bin:detection.end_bin) = false;
    outside_power = raw_frame.power_db(mask);

    estimate.center_frequency_hz = detection.center_frequency_hz;
    estimate.bandwidth_hz = detection.bandwidth_hz;
    estimate.symbol_rate_bps = detection.bandwidth_hz / (1.0 + assumed_rolloff);
    estimate.snr_db = mean(inside_power) - median(outside_power);
    estimate.confidence = min(0.99, max(0.1, detection.confidence * 0.9 + estimate.snr_db / 30.0));
end

