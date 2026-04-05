function features = extract_constellation_features(raw_frame, detection)
    features.has_iq = false;
    features.amplitude_std = 0.0;
    features.amplitude_mean = 0.0;
    features.phase_dispersion = 0.0;
    features.amplitude_peak_count = 0;
    features.frequency_order_hint = 0;
    features.frequency_offset_hz = 0.0;
    features.frequency_coherence = 0.0;
    features.timing_phase = 0;
    features.phase_order_hint = 0;
    features.phase_rotation_rad = 0.0;
    features.timing_metric = 0.0;
    features.phase_bin_count = 0;
    features.radial_bin_count = 0;
    features.mse_bpsk = 0.0;
    features.mse_qpsk = 0.0;
    features.mse_8psk = 0.0;
    features.mse_16apsk = 0.0;
    features.mse_32apsk = 0.0;
    features.mse_16qam = 0.0;
    features.mse_64qam = 0.0;

    synchronized = synchronize_iq_slice(raw_frame, detection);
    if ~synchronized.valid
        return;
    end

    samples = synchronized.symbols;

    features.has_iq = true;
    features.frequency_order_hint = synchronized.frequency_order_hint;
    features.frequency_offset_hz = synchronized.frequency_offset_hz;
    features.frequency_coherence = synchronized.frequency_coherence;
    features.timing_phase = synchronized.timing_phase;
    features.phase_order_hint = synchronized.phase_order_hint;
    features.phase_rotation_rad = synchronized.phase_rotation_rad;
    features.timing_metric = synchronized.timing_metric;
    amplitudes = abs(samples);
    phases = angle(samples);
    features.amplitude_mean = mean(amplitudes);
    features.amplitude_std = std(amplitudes);
    features.phase_dispersion = std(phases);

    amplitude_edges = linspace(0.0, max(amplitudes) + eps, 17);
    amplitude_counts = histcounts(amplitudes, amplitude_edges);
    amplitude_threshold = max(2, floor(numel(samples) * 0.04));
    for index = 1:numel(amplitude_counts)
        if amplitude_counts(index) < amplitude_threshold
            continue;
        end
        left = 0;
        right = 0;
        if index > 1
            left = amplitude_counts(index - 1);
        end
        if index < numel(amplitude_counts)
            right = amplitude_counts(index + 1);
        end
        if amplitude_counts(index) >= left && amplitude_counts(index) >= right
            features.amplitude_peak_count = features.amplitude_peak_count + 1;
        end
    end

    phase_edges = linspace(-pi, pi, 9);
    phase_counts = histcounts(phases, phase_edges);
    phase_threshold = max(1, floor(numel(samples) * 0.06));
    features.phase_bin_count = sum(phase_counts >= phase_threshold);

    radial_edges = linspace(0.0, max(amplitudes) + eps, 11);
    radial_counts = histcounts(amplitudes, radial_edges);
    radial_threshold = max(1, floor(numel(samples) * 0.06));
    features.radial_bin_count = sum(radial_counts >= radial_threshold);

    features.mse_bpsk = nearest_constellation_mse(samples, reference_constellation('BPSK'));
    features.mse_qpsk = nearest_constellation_mse(samples, reference_constellation('QPSK'));
    features.mse_8psk = nearest_constellation_mse(samples, reference_constellation('8PSK'));
    features.mse_16apsk = nearest_constellation_mse(samples, reference_constellation('16APSK'));
    features.mse_32apsk = nearest_constellation_mse(samples, reference_constellation('32APSK'));
    features.mse_16qam = nearest_constellation_mse(samples, reference_constellation('16QAM'));
    features.mse_64qam = nearest_constellation_mse(samples, reference_constellation('64QAM'));
end

function mse = nearest_constellation_mse(samples, reference)
    error_sum = 0.0;
    for sample = samples
        distances = abs(sample - reference) .^ 2;
        error_sum = error_sum + min(distances);
    end
    mse = error_sum / numel(samples);
end

function points = reference_constellation(modulation)
    switch modulation
        case 'BPSK'
            points = [-1.0 + 0i, 1.0 + 0i];
        case 'QPSK'
            points = [-1.0 - 1.0i, -1.0 + 1.0i, 1.0 - 1.0i, 1.0 + 1.0i] ./ sqrt(2.0);
        case '8PSK'
            points = exp(1i .* 2.0 .* pi .* (0:7) ./ 8.0);
        case '16APSK'
            inner_angles = pi * 0.25 + 2.0 .* pi .* (0:3) ./ 4.0;
            outer_angles = pi / 12.0 + 2.0 .* pi .* (0:11) ./ 12.0;
            points = normalize_constellation([1.0 .* exp(1i .* inner_angles), 2.85 .* exp(1i .* outer_angles)]);
        case '32APSK'
            inner_angles = pi * 0.25 + 2.0 .* pi .* (0:3) ./ 4.0;
            middle_angles = pi / 12.0 + 2.0 .* pi .* (0:11) ./ 12.0;
            outer_angles = pi / 16.0 + 2.0 .* pi .* (0:15) ./ 16.0;
            points = normalize_constellation([ ...
                1.0 .* exp(1i .* inner_angles), ...
                2.54 .* exp(1i .* middle_angles), ...
                4.33 .* exp(1i .* outer_angles)]);
        case '16QAM'
            levels = [-3.0, -1.0, 1.0, 3.0];
            [ii, qq] = meshgrid(levels, levels);
            points = normalize_constellation(ii(:).' + 1i .* qq(:).');
        case '64QAM'
            levels = [-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0];
            [ii, qq] = meshgrid(levels, levels);
            points = normalize_constellation(ii(:).' + 1i .* qq(:).');
        otherwise
            points = 0.0 + 0.0i;
    end
end

function points = normalize_constellation(points)
    average_power = mean(abs(points) .^ 2);
    if average_power > 0
        points = points ./ sqrt(average_power);
    end
end
