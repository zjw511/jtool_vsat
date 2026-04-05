function synchronized = synchronize_iq_slice(raw_frame, detection)
    synchronized.valid = false;
    synchronized.symbols = [];
    synchronized.sample_rate_hz = 0.0;
    synchronized.center_frequency_hz = 0.0;
    synchronized.frequency_order_hint = 0;
    synchronized.frequency_offset_hz = 0.0;
    synchronized.frequency_coherence = 0.0;
    synchronized.timing_phase = 0;
    synchronized.phase_order_hint = 0;
    synchronized.phase_rotation_rad = 0.0;
    synchronized.timing_metric = 0.0;

    if ~isfield(raw_frame, 'iq_slices') || isempty(raw_frame.iq_slices)
        return;
    end

    center_frequencies = arrayfun(@(slice) slice.center_frequency_hz, raw_frame.iq_slices);
    [~, best_index] = min(abs(center_frequencies - detection.center_frequency_hz));
    slice = raw_frame.iq_slices(best_index);
    if isempty(slice.samples)
        return;
    end

    stride = max(1, slice.samples_per_symbol);
    coarse_frequency = estimate_oversampled_frequency_offset(slice.samples, slice.sample_rate_hz, stride);
    corrected_samples = apply_frequency_correction(slice.samples, slice.sample_rate_hz, coarse_frequency.offset_hz);
    taps = matched_filter_taps(stride);
    best_phase = 0;
    best_metric = -1.0;
    best_symbols = [];

    for phase = 0:(stride - 1)
        symbols = matched_filter_symbols(corrected_samples, stride, phase, taps);
        metric = mean(abs(symbols) .^ 2);
        if metric > best_metric
            best_metric = metric;
            best_phase = phase;
            best_symbols = symbols;
        end
    end

    symbol_rate_hz = slice.sample_rate_hz / stride;
    residual_frequency = estimate_symbol_rate_frequency_offset(best_symbols, symbol_rate_hz);
    use_residual_frequency = residual_frequency.coherence >= 0.20;
    if use_residual_frequency
        best_symbols = apply_frequency_correction(best_symbols, symbol_rate_hz, residual_frequency.offset_hz);
    end

    symbols = best_symbols - mean(best_symbols);
    average_power = mean(abs(symbols) .^ 2);
    if average_power > 0
        symbols = symbols ./ sqrt(average_power);
    end

    [phase_order_hint, phase_moment] = estimate_phase_order(symbols);
    phase_rotation_rad = angle(phase_moment) / phase_order_hint;
    symbols = symbols .* exp(-1i .* phase_rotation_rad);

    synchronized.valid = ~isempty(symbols);
    synchronized.symbols = symbols;
    synchronized.sample_rate_hz = symbol_rate_hz;
    synchronized.center_frequency_hz = slice.center_frequency_hz;
    if use_residual_frequency && residual_frequency.coherence >= coarse_frequency.coherence
        synchronized.frequency_order_hint = residual_frequency.order_hint;
    else
        synchronized.frequency_order_hint = coarse_frequency.order_hint;
    end
    synchronized.frequency_offset_hz = coarse_frequency.offset_hz + use_residual_frequency .* residual_frequency.offset_hz;
    if use_residual_frequency
        synchronized.frequency_coherence = max(coarse_frequency.coherence, residual_frequency.coherence);
    else
        synchronized.frequency_coherence = coarse_frequency.coherence;
    end
    synchronized.timing_phase = best_phase;
    synchronized.phase_order_hint = phase_order_hint;
    synchronized.phase_rotation_rad = phase_rotation_rad;
    synchronized.timing_metric = best_metric;
end

function taps = matched_filter_taps(samples_per_symbol)
    tap_count = max(1, samples_per_symbol);
    taps = ones(1, tap_count);
    if tap_count == 1
        return;
    end

    for index = 1:tap_count
        phase = (index - 1) / (tap_count - 1);
        taps(index) = max(0.05, cos(phase * pi / 2.0) ^ 2);
    end

    energy = sqrt(sum(taps .^ 2));
    if energy > 0
        taps = taps ./ energy;
    end
end

function symbols = matched_filter_symbols(samples, stride, phase, taps)
    symbols = [];
    cursor = 1;
    for start = (phase + 1):stride:(numel(samples) - stride + 1)
        window = samples(start:(start + stride - 1));
        symbols(cursor) = sum(window .* fliplr(taps));
        cursor = cursor + 1;
    end
end

function [best_order, best_moment] = estimate_phase_order(symbols)
    candidate_orders = [2, 4, 8];
    best_order = 2;
    best_moment = 0.0 + 0.0i;
    best_coherence = -1.0;

    for order = candidate_orders
        unit = symbols ./ max(abs(symbols), 1e-6);
        moment = mean(unit .^ order);
        coherence = abs(moment);
        if coherence > best_coherence
            best_coherence = coherence;
            best_order = order;
            best_moment = moment;
        end
    end
end

function estimate = estimate_oversampled_frequency_offset(samples, sample_rate_hz, samples_per_symbol)
    estimate.offset_hz = 0.0;
    estimate.order_hint = 0;
    estimate.coherence = 0.0;

    if numel(samples) < 2 || sample_rate_hz <= 0 || samples_per_symbol <= 1
        return;
    end

    for boundary_phase = 0:(samples_per_symbol - 1)
        correlation = 0.0 + 0.0i;
        count = 0;
        for start = (boundary_phase + 1):samples_per_symbol:(numel(samples) - samples_per_symbol + 1)
            window = samples(start:(start + samples_per_symbol - 1));
            correlation = correlation + sum(window(2:end) .* conj(window(1:(end - 1))));
            count = count + (samples_per_symbol - 1);
        end

        if count == 0
            continue;
        end

        coherence = abs(correlation) / count;
        if coherence <= estimate.coherence
            continue;
        end

        estimate.offset_hz = angle(correlation) * sample_rate_hz / (2.0 * pi);
        estimate.order_hint = 1;
        estimate.coherence = coherence;
    end
end

function estimate = estimate_symbol_rate_frequency_offset(samples, sample_rate_hz)
    estimate.offset_hz = 0.0;
    estimate.order_hint = 0;
    estimate.coherence = 0.0;

    if numel(samples) < 2 || sample_rate_hz <= 0
        return;
    end

    candidate_orders = [2, 4, 8];
    for order = candidate_orders
        correlation = 0.0 + 0.0i;
        count = 0;
        for index = 2:numel(samples)
            previous = samples(index - 1);
            current = samples(index);
            if abs(previous) <= 1e-6 || abs(current) <= 1e-6
                continue;
            end

            previous_unit = previous ./ abs(previous);
            current_unit = current ./ abs(current);
            correlation = correlation + (current_unit .^ order) .* conj(previous_unit .^ order);
            count = count + 1;
        end

        if count == 0
            continue;
        end

        coherence = abs(correlation) / count;
        if coherence <= estimate.coherence
            continue;
        end

        estimate.offset_hz = angle(correlation) * sample_rate_hz / (2.0 * pi * order);
        estimate.order_hint = order;
        estimate.coherence = coherence;
    end
end

function corrected = apply_frequency_correction(samples, sample_rate_hz, frequency_offset_hz)
    corrected = samples;
    if isempty(samples) || sample_rate_hz <= 0 || abs(frequency_offset_hz) <= 1e-9
        return;
    end

    sample_index = 0:(numel(samples) - 1);
    corrected = samples .* exp(-1i .* 2.0 .* pi .* frequency_offset_hz .* sample_index ./ sample_rate_hz);
end
