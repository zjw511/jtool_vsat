raw_frame = generate_synthetic_spectrum();
processed_frame = preprocess_spectrum(raw_frame, 5, true);
detections = detect_carriers(processed_frame, 6.0, 3, 1);

figure('Name', 'VSAT MATLAB Baseline Demo');
subplot(2, 1, 1);
plot(raw_frame.power_db, 'LineWidth', 1.0);
grid on;
xlabel('Bin Index');
ylabel('Power (dB)');
title('Raw Synthetic Spectrum');

subplot(2, 1, 2);
plot(processed_frame.power_db, 'LineWidth', 1.0);
hold on;
threshold_db = median(processed_frame.power_db) + 6.0;
yline(threshold_db, '--r', 'Threshold');
grid on;
xlabel('Bin Index');
ylabel('Processed Power (dB)');
title('Processed Spectrum and Detection Threshold');

fprintf('Detected targets: %d\n', numel(detections));
for index = 1:numel(detections)
    estimate = estimate_detection_parameters(raw_frame, detections(index), 0.20);
    fprintf( ...
        'Target #%d: center=%.2f MHz, bw=%.2f MHz, sym=%.2f Msps, snr=%.2f dB\n', ...
        index, ...
        estimate.center_frequency_hz / 1.0e6, ...
        estimate.bandwidth_hz / 1.0e6, ...
        estimate.symbol_rate_bps / 1.0e6, ...
        estimate.snr_db);
    xline(detections(index).start_bin, ':g');
    xline(detections(index).end_bin, ':g');
end
hold off;
