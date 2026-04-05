function frame = generate_synthetic_spectrum()
    rng(42, 'twister');

    bins = 512;
    sample_rate_hz = 1.0e9;
    center_frequency_hz = 12.0e9;
    noise_floor_db = -66.0;
    noise_jitter_db = 1.5;

    power_db = noise_floor_db + noise_jitter_db .* randn(1, bins);

    carriers = [
        struct('offset_hz', -180.0e6, 'bandwidth_hz', 48.0e6, 'peak_power_db', 12.0, 'modulation', 'BPSK',  'iq_symbol_count', 320, 'samples_per_symbol', 4, 'timing_offset_samples', 1, 'frequency_offset_hz', 0.35e6, 'phase_offset_rad', 0.65)
        struct('offset_hz',  140.0e6, 'bandwidth_hz', 36.0e6, 'peak_power_db', 18.0, 'modulation', '16QAM', 'iq_symbol_count', 320, 'samples_per_symbol', 4, 'timing_offset_samples', 2, 'frequency_offset_hz', -0.45e6, 'phase_offset_rad', -0.40)
    ];

    bin_width_hz = sample_rate_hz / bins;
    start_frequency_hz = center_frequency_hz - sample_rate_hz / 2.0;

    for row = 1:numel(carriers)
        carrier_center_hz = center_frequency_hz + carriers(row).offset_hz;
        half_bandwidth_hz = carriers(row).bandwidth_hz / 2.0;
        peak_power_db = carriers(row).peak_power_db;

        frame.iq_slices(row).center_frequency_hz = carrier_center_hz;
        frame.iq_slices(row).sample_rate_hz = (carriers(row).bandwidth_hz / 1.2) * carriers(row).samples_per_symbol;
        frame.iq_slices(row).modulation_hint = carriers(row).modulation;
        frame.iq_slices(row).samples_per_symbol = carriers(row).samples_per_symbol;
        frame.iq_slices(row).samples = generate_iq_samples(carriers(row));

        for bin = 1:bins
            frequency_hz = start_frequency_hz + (bin - 0.5) * bin_width_hz;
            delta_hz = abs(frequency_hz - carrier_center_hz);
            if delta_hz > half_bandwidth_hz
                continue;
            end

            normalized_distance = delta_hz / max(half_bandwidth_hz, bin_width_hz);
            shape = modulation_profile(carriers(row).modulation, normalized_distance);
            contribution_db = noise_floor_db + peak_power_db * shape;
            power_db(bin) = max(power_db(bin), contribution_db);
        end
    end

    frame.power_db = power_db;
    frame.sample_rate_hz = sample_rate_hz;
    frame.center_frequency_hz = center_frequency_hz;
end

function samples = generate_iq_samples(carrier)
    constellation = reference_constellation(carrier.modulation);
    symbol_count = carrier.iq_symbol_count;
    snr_db = max(6.0, carrier.peak_power_db - 2.0);
    linear_snr = 10.0 ^ (snr_db / 10.0);
    noise_sigma = sqrt(1.0 / (2.0 * linear_snr));
    samples_per_symbol = max(1, carrier.samples_per_symbol);
    timing_offset = mod(carrier.timing_offset_samples, samples_per_symbol);

    pulse = pulse_shape(samples_per_symbol);
    pulse = circshift(pulse, [0, -timing_offset]);

    sample_indices = randi([1, numel(constellation)], 1, symbol_count);
    symbols = constellation(sample_indices) .* exp(1i .* carrier.phase_offset_rad);
    sample_rate_hz = (carrier.bandwidth_hz / 1.2) * samples_per_symbol;
    angular_step = 0.0;
    if isfield(carrier, 'frequency_offset_hz') && sample_rate_hz > 0
        angular_step = 2.0 * pi * carrier.frequency_offset_hz / sample_rate_hz;
    end

    samples = zeros(1, symbol_count * samples_per_symbol);
    cursor = 1;
    for symbol = symbols
        for sample_index = 1:samples_per_symbol
            noise = noise_sigma .* (randn() + 1i .* randn());
            frequency_rotation = exp(1i .* angular_step .* (cursor - 1));
            samples(cursor) = symbol .* pulse(sample_index) .* frequency_rotation + noise;
            cursor = cursor + 1;
        end
    end
end

function pulse = pulse_shape(samples_per_symbol)
    tap_count = max(1, samples_per_symbol);
    pulse = ones(1, tap_count);
    if tap_count == 1
        return;
    end

    for index = 1:tap_count
        phase = (index - 1) / (tap_count - 1);
        pulse(index) = max(0.05, cos(phase * pi / 2.0) ^ 2);
    end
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
            points = [1.0 .* exp(1i .* inner_angles), 2.85 .* exp(1i .* outer_angles)];
            points = normalize_constellation(points);
        case '32APSK'
            inner_angles = pi * 0.25 + 2.0 .* pi .* (0:3) ./ 4.0;
            middle_angles = pi / 12.0 + 2.0 .* pi .* (0:11) ./ 12.0;
            outer_angles = pi / 16.0 + 2.0 .* pi .* (0:15) ./ 16.0;
            points = [ ...
                1.0 .* exp(1i .* inner_angles), ...
                2.54 .* exp(1i .* middle_angles), ...
                4.33 .* exp(1i .* outer_angles)];
            points = normalize_constellation(points);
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

function value = modulation_profile(modulation, normalized_distance)
    n = min(1.0, max(0.0, normalized_distance));
    smooth_edge = max(0.0, 1.0 - n ^ 2);

    base = smooth_edge;
    ripple = 0.0;

    switch modulation
        case 'BPSK'
            base = smooth_edge ^ 1.8;
            ripple = 0.02 * cos(pi * n);
        case 'QPSK'
            base = 0.15 + 0.85 * smooth_edge ^ 1.1;
            ripple = 0.04 * cos(2.0 * pi * n);
        case '8PSK'
            base = 0.28 + 0.72 * smooth_edge ^ 0.85;
            ripple = 0.06 * cos(3.0 * pi * n);
        case '16APSK'
            if n <= 0.64
                base = 0.94 + 0.06 * cos(2.0 * pi * n);
            else
                edge = (n - 0.64) / 0.36;
                base = 0.92 * max(0.0, 1.0 - edge ^ 2) ^ 0.82;
            end
            ripple = 0.07 * cos(4.0 * pi * n);
        case '32APSK'
            if n <= 0.70
                base = 0.98 + 0.04 * cos(3.0 * pi * n);
            else
                edge = (n - 0.70) / 0.30;
                base = 0.95 * max(0.0, 1.0 - edge ^ 2) ^ 0.70;
            end
            ripple = 0.08 * cos(5.0 * pi * n);
        case '16QAM'
            if n <= 0.60
                base = 1.0;
            else
                edge = (n - 0.60) / 0.40;
                base = max(0.0, 1.0 - edge ^ 2) ^ 0.75;
            end
            ripple = 0.05 * cos(4.0 * pi * n);
        case '64QAM'
            if n <= 0.72
                base = 1.0;
            else
                edge = (n - 0.72) / 0.28;
                base = max(0.0, 1.0 - edge ^ 2) ^ 0.55;
            end
            ripple = 0.10 * cos(6.0 * pi * n);
    end

    value = min(1.15, max(0.0, base * (1.0 + ripple)));
end

function points = normalize_constellation(points)
    average_power = mean(abs(points) .^ 2);
    if average_power > 0
        points = points ./ sqrt(average_power);
    end
end
