function result = demodulate_baseline(synchronized, estimate, classification)
    result.success = false;
    result.hard_bits = [];
    result.screened_hard_bits = [];
    result.soft_bit_metrics = [];
    result.screened_soft_bit_metrics = [];
    result.symbol_indices = [];
    result.accepted_symbol_mask = [];
    result.symbol_confidences = [];
    result.accepted_runs = struct('start_symbol', {}, 'end_symbol', {}, 'symbol_count', {}, 'hard_bits', {}, 'soft_bit_metrics', {}, 'mean_symbol_error', {}, 'mean_decision_margin', {}, 'mean_symbol_confidence', {}, 'mean_bit_confidence', {});
    result.frame_sync_candidates = struct('run_index', {}, 'start_symbol', {}, 'end_symbol', {}, 'symbol_count', {}, 'screened_bit_start', {}, 'screened_bit_end', {}, 'screened_soft_bit_start', {}, 'screened_soft_bit_end', {}, 'candidate_score', {}, 'mean_symbol_confidence', {}, 'mean_bit_confidence', {});
    result.bits_per_symbol = 0;
    result.decided_symbols = 0;
    result.accepted_symbols = 0;
    result.rejected_symbols = 0;
    result.accepted_run_count = 0;
    result.longest_accepted_run_symbols = 0;
    result.longest_accepted_run_bits = 0;
    result.recommended_run_index = -1;
    result.frame_sync_candidate_count = 0;
    result.recommended_frame_sync_candidate_index = -1;
    result.mean_symbol_error = 0.0;
    result.mean_decision_margin = 0.0;
    result.evm_rms = 0.0;
    result.estimated_ser = 0.5;
    result.estimated_ber = 0.5;
    result.mean_bit_confidence = 0.0;
    result.mean_symbol_confidence = 0.0;
    result.accepted_symbol_ratio = 0.0;
    result.quality_score = 0.0;
    result.reliable = false;
    result.quality_gate_reason = 'no_sync';
    result.note = 'Demodulation skipped because synchronized symbols are unavailable.';

    if ~isfield(synchronized, 'valid') || ~synchronized.valid || isempty(synchronized.symbols)
        return;
    end

    reference = reference_constellation(classification.type);
    bits_per_symbol_value = bits_per_symbol(classification.type);
    if isempty(reference) || bits_per_symbol_value == 0
        result.note = 'Demodulation skipped because modulation is unsupported or unknown.';
        result.quality_gate_reason = 'unsupported_modulation';
        return;
    end

    max_symbols = min(numel(synchronized.symbols), floor(128 / bits_per_symbol_value));
    if max_symbols <= 0
        result.note = 'Demodulation skipped because output budget is too small for one symbol.';
        result.quality_gate_reason = 'output_budget_too_small';
        return;
    end

    error_sum = 0.0;
    margin_sum = 0.0;
    confidence_sum = 0.0;
    bit_confidence_sum = 0.0;
    hard_bits = [];
    screened_hard_bits = [];
    soft_bit_metrics = [];
    screened_soft_bit_metrics = [];
    symbol_indices = zeros(1, max_symbols);
    accepted_symbol_mask = zeros(1, max_symbols);
    symbol_confidences = zeros(1, max_symbols);
    per_symbol_bits = cell(1, max_symbols);
    per_symbol_soft_bits = cell(1, max_symbols);
    per_symbol_errors = zeros(1, max_symbols);
    per_symbol_margins = zeros(1, max_symbols);
    accepted_symbols = 0;
    labels = reference_bit_labels(classification.type, reference);

    for index = 1:max_symbols
        decision = decide_symbol(synchronized.symbols(index), classification.type, reference);
        bits = map_symbol_bits(classification.type, decision.symbol_index);
        bit_metrics = soft_bit_metrics_from_sample(synchronized.symbols(index), reference, labels, bits_per_symbol_value);
        confidence = symbol_confidence_from_decision(classification.type, decision);
        accepted = confidence >= minimum_symbol_confidence(classification.type);
        hard_bits = [hard_bits, bits]; %#ok<AGROW>
        soft_bit_metrics = [soft_bit_metrics, bit_metrics]; %#ok<AGROW>
        symbol_indices(index) = decision.symbol_index;
        accepted_symbol_mask(index) = accepted;
        symbol_confidences(index) = confidence;
        per_symbol_bits{index} = bits;
        per_symbol_soft_bits{index} = bit_metrics;
        per_symbol_errors(index) = decision.best_error;
        if isfinite(decision.second_error)
            per_symbol_margins(index) = max(0.0, decision.second_error - decision.best_error);
        else
            per_symbol_margins(index) = 0.0;
        end
        bit_confidence_sum = bit_confidence_sum + sum(abs(bit_metrics));
        if accepted
            screened_hard_bits = [screened_hard_bits, bits]; %#ok<AGROW>
            screened_soft_bit_metrics = [screened_soft_bit_metrics, bit_metrics]; %#ok<AGROW>
            accepted_symbols = accepted_symbols + 1;
        end
        error_sum = error_sum + decision.best_error;
        confidence_sum = confidence_sum + confidence;
        margin_sum = margin_sum + per_symbol_margins(index);
    end

    result.success = true;
    result.hard_bits = hard_bits;
    result.screened_hard_bits = screened_hard_bits;
    result.soft_bit_metrics = soft_bit_metrics;
    result.screened_soft_bit_metrics = screened_soft_bit_metrics;
    result.symbol_indices = symbol_indices;
    result.accepted_symbol_mask = accepted_symbol_mask;
    result.symbol_confidences = symbol_confidences;
    result.bits_per_symbol = bits_per_symbol_value;
    result.decided_symbols = max_symbols;
    result.accepted_symbols = accepted_symbols;
    result.rejected_symbols = max_symbols - accepted_symbols;
    result.mean_bit_confidence = bit_confidence_sum / (max_symbols * bits_per_symbol_value);
    result.mean_symbol_confidence = confidence_sum / max_symbols;
    result.accepted_symbol_ratio = accepted_symbols / max_symbols;
    result.mean_symbol_error = error_sum / max_symbols;
    result.mean_decision_margin = margin_sum / max_symbols;
    result.evm_rms = sqrt(max(0.0, result.mean_symbol_error));

    accepted_runs = struct('start_symbol', {}, 'end_symbol', {}, 'symbol_count', {}, 'hard_bits', {}, 'soft_bit_metrics', {}, 'mean_symbol_error', {}, 'mean_decision_margin', {}, 'mean_symbol_confidence', {}, 'mean_bit_confidence', {});
    run_open = false;
    current_run = struct();
    for index = 1:max_symbols
        if accepted_symbol_mask(index) ~= 0
            if ~run_open
                current_run = empty_demodulation_run(index - 1);
                run_open = true;
            end
            current_run.end_symbol = index - 1;
            current_run.symbol_count = current_run.symbol_count + 1;
            current_run.hard_bits = [current_run.hard_bits, per_symbol_bits{index}]; %#ok<AGROW>
            current_run.soft_bit_metrics = [current_run.soft_bit_metrics, per_symbol_soft_bits{index}]; %#ok<AGROW>
            current_run.mean_symbol_error = current_run.mean_symbol_error + per_symbol_errors(index);
            current_run.mean_decision_margin = current_run.mean_decision_margin + per_symbol_margins(index);
            current_run.mean_symbol_confidence = current_run.mean_symbol_confidence + symbol_confidences(index);
            current_run.mean_bit_confidence = current_run.mean_bit_confidence + sum(abs(per_symbol_soft_bits{index}));
        elseif run_open
            current_run = finalize_demodulation_run(current_run);
            accepted_runs(end + 1) = current_run; %#ok<AGROW>
            run_open = false;
        end
    end
    if run_open
        current_run = finalize_demodulation_run(current_run);
        accepted_runs(end + 1) = current_run; %#ok<AGROW>
    end

    result.accepted_runs = accepted_runs;
    result.accepted_run_count = numel(accepted_runs);
    if ~isempty(accepted_runs)
        result.longest_accepted_run_symbols = max([accepted_runs.symbol_count]);
        result.longest_accepted_run_bits = max(arrayfun(@(run) numel(run.hard_bits), accepted_runs));
        best_run_score = -1.0;
        best_run_index = -1;
        for run_index = 1:numel(accepted_runs)
            run = accepted_runs(run_index);
            run_score = run.symbol_count * (0.6 * run.mean_symbol_confidence + 0.4 * run.mean_bit_confidence);
            if run_score > best_run_score
                best_run_score = run_score;
                best_run_index = run_index - 1;
            end
        end
        result.recommended_run_index = best_run_index;
    end

    frame_sync_candidates = struct('run_index', {}, 'start_symbol', {}, 'end_symbol', {}, 'symbol_count', {}, 'screened_bit_start', {}, 'screened_bit_end', {}, 'screened_soft_bit_start', {}, 'screened_soft_bit_end', {}, 'candidate_score', {}, 'mean_symbol_confidence', {}, 'mean_bit_confidence', {});
    screened_bit_offset = 0;
    screened_soft_bit_offset = 0;
    best_candidate_score = -1.0;
    best_candidate_index = -1;
    for run_index = 1:numel(accepted_runs)
        run = accepted_runs(run_index);
        candidate.run_index = run_index - 1;
        candidate.start_symbol = run.start_symbol;
        candidate.end_symbol = run.end_symbol;
        candidate.symbol_count = run.symbol_count;
        candidate.screened_bit_start = screened_bit_offset;
        candidate.screened_bit_end = screened_bit_offset + numel(run.hard_bits);
        candidate.screened_soft_bit_start = screened_soft_bit_offset;
        candidate.screened_soft_bit_end = screened_soft_bit_offset + numel(run.soft_bit_metrics);
        candidate.candidate_score = frame_sync_candidate_score(classification.type, run);
        candidate.mean_symbol_confidence = run.mean_symbol_confidence;
        candidate.mean_bit_confidence = run.mean_bit_confidence;
        frame_sync_candidates(end + 1) = candidate; %#ok<AGROW>
        screened_bit_offset = candidate.screened_bit_end;
        screened_soft_bit_offset = candidate.screened_soft_bit_end;
        if candidate.candidate_score > best_candidate_score
            best_candidate_score = candidate.candidate_score;
            best_candidate_index = run_index - 1;
        end
    end
    result.frame_sync_candidates = frame_sync_candidates;
    result.frame_sync_candidate_count = numel(frame_sync_candidates);
    result.recommended_frame_sync_candidate_index = best_candidate_index;

    evm_score = clamp01(1.0 - result.evm_rms / evm_limit(classification.type));
    margin_score = clamp01(result.mean_decision_margin / margin_reference(classification.type));
    snr_score = clamp01((estimate.snr_db - snr_floor_db(classification.type)) / 12.0);

    if isfield(synchronized, 'frequency_order_hint') && synchronized.frequency_order_hint > 0
        coherence_score = clamp01(synchronized.frequency_coherence / 0.85);
    else
        coherence_score = 1.0;
    end

    if isfield(synchronized, 'timing_metric') && synchronized.timing_metric > 0.0
        timing_score = clamp01(synchronized.timing_metric / timing_reference(classification.type));
    else
        timing_score = 1.0;
    end

    symbol_budget_score = clamp01(max_symbols / 64.0);
    bit_confidence_score = clamp01(result.mean_bit_confidence);
    confidence_score = clamp01(result.mean_symbol_confidence);
    acceptance_score = clamp01(result.accepted_symbol_ratio);
    result.quality_score = clamp01( ...
        0.20 * evm_score + ...
        0.12 * margin_score + ...
        0.13 * snr_score + ...
        0.10 * coherence_score + ...
        0.10 * timing_score + ...
        0.10 * symbol_budget_score + ...
        0.10 * bit_confidence_score + ...
        0.10 * confidence_score + ...
        0.10 * acceptance_score);

    snr_linear = effective_snr_linear(classification.type, result, synchronized, estimate);
    base_ber = ber_proxy_from_snr(classification.type, snr_linear);
    base_ser = ser_proxy_from_snr(classification.type, snr_linear, bits_per_symbol_value);
    evm_penalty = 1.0 - evm_score;
    margin_penalty = 1.0 - margin_score;
    sync_penalty = 1.0 - (0.5 * coherence_score + 0.5 * timing_score);
    bit_confidence_penalty = 1.0 - bit_confidence_score;
    confidence_penalty = 1.0 - confidence_score;
    acceptance_penalty = 1.0 - acceptance_score;
    quality_penalty = 0.30 * evm_penalty + 0.20 * margin_penalty + 0.15 * (1.0 - snr_score) + 0.10 * sync_penalty + 0.10 * bit_confidence_penalty + 0.10 * confidence_penalty + 0.10 * acceptance_penalty;
    result.estimated_ser = min(0.75, max(1.0e-6, max(base_ser, quality_penalty * 0.45)));
    result.estimated_ber = min(0.35, max(1.0e-6, max(base_ber, result.estimated_ser / max(1, bits_per_symbol_value))));

    gate_reasons = {};
    if max_symbols < minimum_reliable_symbols(classification.type)
        gate_reasons{end + 1} = 'low_symbols'; %#ok<AGROW>
    end
    if accepted_symbols < minimum_reliable_symbols(classification.type)
        gate_reasons{end + 1} = 'low_usable_symbols'; %#ok<AGROW>
    end
    if result.accepted_symbol_ratio < minimum_accepted_symbol_ratio(classification.type)
        gate_reasons{end + 1} = 'high_reject_ratio'; %#ok<AGROW>
    end
    if result.mean_bit_confidence < minimum_mean_bit_confidence(classification.type)
        gate_reasons{end + 1} = 'low_bit_confidence'; %#ok<AGROW>
    end
    if result.mean_symbol_confidence < minimum_mean_symbol_confidence(classification.type)
        gate_reasons{end + 1} = 'low_symbol_confidence'; %#ok<AGROW>
    end
    if result.quality_score < minimum_quality_score(classification.type)
        gate_reasons{end + 1} = 'low_score'; %#ok<AGROW>
    end
    if result.estimated_ber > maximum_reliable_ber(classification.type)
        gate_reasons{end + 1} = 'high_ber'; %#ok<AGROW>
    end
    if result.evm_rms > evm_limit(classification.type)
        gate_reasons{end + 1} = 'high_evm'; %#ok<AGROW>
    end
    if isfield(synchronized, 'frequency_order_hint') && synchronized.frequency_order_hint > 0 && synchronized.frequency_coherence < minimum_frequency_coherence(classification.type)
        gate_reasons{end + 1} = 'low_coherence'; %#ok<AGROW>
    end
    if isfield(synchronized, 'timing_metric') && synchronized.timing_metric > 0.0 && synchronized.timing_metric < minimum_timing_metric(classification.type)
        gate_reasons{end + 1} = 'weak_timing'; %#ok<AGROW>
    end

    result.reliable = isempty(gate_reasons);
    result.quality_gate_reason = join_reason_tokens(gate_reasons);
    result.note = sprintf('Family-specific hard decisions generated from %d synchronized symbols; accepted=%d, rejected=%d, runs=%d, frame_sync_candidates=%d, longest_run_symbols=%d, mean_bit_confidence=%.4f; quality_gate=%s.', max_symbols, result.accepted_symbols, result.rejected_symbols, result.accepted_run_count, result.frame_sync_candidate_count, result.longest_accepted_run_symbols, result.mean_bit_confidence, result.quality_gate_reason);
end

function run = empty_demodulation_run(start_symbol)
    run.start_symbol = start_symbol;
    run.end_symbol = start_symbol;
    run.symbol_count = 0;
    run.hard_bits = [];
    run.soft_bit_metrics = [];
    run.mean_symbol_error = 0.0;
    run.mean_decision_margin = 0.0;
    run.mean_symbol_confidence = 0.0;
    run.mean_bit_confidence = 0.0;
end

function run = finalize_demodulation_run(run)
    if run.symbol_count <= 0
        return;
    end
    run.mean_symbol_error = run.mean_symbol_error / run.symbol_count;
    run.mean_decision_margin = run.mean_decision_margin / run.symbol_count;
    run.mean_symbol_confidence = run.mean_symbol_confidence / run.symbol_count;
    run.mean_bit_confidence = run.mean_bit_confidence / max(1, numel(run.soft_bit_metrics));
end

function score = frame_sync_candidate_score(modulation, run)
    if run.symbol_count <= 0
        score = 0.0;
        return;
    end
    run_evm = sqrt(max(0.0, run.mean_symbol_error));
    evm_score = clamp01(1.0 - run_evm / evm_limit(modulation));
    score = run.symbol_count * (0.45 * run.mean_symbol_confidence + 0.35 * run.mean_bit_confidence + 0.20 * evm_score);
end

function value = clamp01(value)
    value = min(1.0, max(0.0, value));
end

function value = evm_limit(modulation)
    switch modulation
        case 'BPSK'
            value = 0.80;
        case 'QPSK'
            value = 0.72;
        case '8PSK'
            value = 0.64;
        case '16APSK'
            value = 0.58;
        case '32APSK'
            value = 0.54;
        case '16QAM'
            value = 0.50;
        case '64QAM'
            value = 0.42;
        otherwise
            value = 0.60;
    end
end

function value = margin_reference(modulation)
    switch modulation
        case 'BPSK'
            value = 4.0;
        case 'QPSK'
            value = 1.8;
        case '8PSK'
            value = 1.0;
        case '16APSK'
            value = 0.75;
        case '32APSK'
            value = 0.55;
        case '16QAM'
            value = 0.35;
        case '64QAM'
            value = 0.18;
        otherwise
            value = 0.50;
    end
end

function value = snr_floor_db(modulation)
    switch modulation
        case {'BPSK', 'QPSK'}
            value = 4.0;
        case '8PSK'
            value = 6.0;
        case {'16APSK', '16QAM'}
            value = 8.0;
        case {'32APSK', '64QAM'}
            value = 10.0;
        otherwise
            value = 6.0;
    end
end

function value = timing_reference(modulation)
    switch modulation
        case {'BPSK', 'QPSK', '8PSK'}
            value = 0.35;
        case {'16APSK', '16QAM'}
            value = 0.30;
        case {'32APSK', '64QAM'}
            value = 0.25;
        otherwise
            value = 0.30;
    end
end

function value = minimum_quality_score(modulation)
    switch modulation
        case 'BPSK'
            value = 0.46;
        case 'QPSK'
            value = 0.48;
        case '8PSK'
            value = 0.50;
        case {'16APSK', '16QAM'}
            value = 0.52;
        case {'32APSK', '64QAM'}
            value = 0.54;
        otherwise
            value = 0.50;
    end
end

function value = maximum_reliable_ber(modulation)
    switch modulation
        case {'BPSK', 'QPSK'}
            value = 0.10;
        case '8PSK'
            value = 0.12;
        case {'16APSK', '16QAM'}
            value = 0.14;
        case {'32APSK', '64QAM'}
            value = 0.16;
        otherwise
            value = 0.12;
    end
end

function value = minimum_reliable_symbols(modulation)
    switch modulation
        case 'BPSK'
            value = 2;
        case 'QPSK'
            value = 4;
        case '8PSK'
            value = 8;
        case {'16APSK', '16QAM'}
            value = 12;
        case {'32APSK', '64QAM'}
            value = 16;
        otherwise
            value = 8;
    end
end

function value = minimum_frequency_coherence(modulation)
    switch modulation
        case {'BPSK', 'QPSK', '8PSK'}
            value = 0.18;
        case {'16APSK', '32APSK', '16QAM', '64QAM'}
            value = 0.10;
        otherwise
            value = 0.12;
    end
end

function value = minimum_timing_metric(modulation)
    switch modulation
        case {'BPSK', 'QPSK', '8PSK'}
            value = 0.08;
        case {'16APSK', '32APSK', '16QAM', '64QAM'}
            value = 0.05;
        otherwise
            value = 0.05;
    end
end

function value = minimum_symbol_confidence(modulation)
    switch modulation
        case 'BPSK'
            value = 0.42;
        case 'QPSK'
            value = 0.45;
        case '8PSK'
            value = 0.50;
        case {'16APSK', '16QAM'}
            value = 0.54;
        case {'32APSK', '64QAM'}
            value = 0.58;
        otherwise
            value = 0.50;
    end
end

function value = minimum_accepted_symbol_ratio(modulation)
    switch modulation
        case {'BPSK', 'QPSK'}
            value = 0.45;
        case '8PSK'
            value = 0.50;
        case {'16APSK', '16QAM'}
            value = 0.40;
        case {'32APSK', '64QAM'}
            value = 0.35;
        otherwise
            value = 0.40;
    end
end

function value = minimum_mean_symbol_confidence(modulation)
    switch modulation
        case 'BPSK'
            value = 0.48;
        case 'QPSK'
            value = 0.50;
        case '8PSK'
            value = 0.54;
        case {'16APSK', '16QAM'}
            value = 0.52;
        case {'32APSK', '64QAM'}
            value = 0.50;
        otherwise
            value = 0.50;
    end
end

function value = minimum_mean_bit_confidence(modulation)
    switch modulation
        case {'BPSK', 'QPSK'}
            value = 0.52;
        case '8PSK'
            value = 0.48;
        case {'16APSK', '16QAM'}
            value = 0.42;
        case {'32APSK', '64QAM'}
            value = 0.36;
        otherwise
            value = 0.40;
    end
end

function value = symbol_confidence_from_decision(modulation, decision)
    symbol_evm = sqrt(max(0.0, decision.best_error));
    error_score = clamp01(1.0 - symbol_evm / evm_limit(modulation));
    if isfinite(decision.second_error)
        margin = max(0.0, decision.second_error - decision.best_error);
        separation_score = 0.0;
        if decision.second_error > 1.0e-6
            separation_score = clamp01((decision.second_error - decision.best_error) / decision.second_error);
        end
    else
        margin = 0.0;
        separation_score = 0.0;
    end
    margin_score = clamp01(margin / margin_reference(modulation));
    value = clamp01(0.45 * error_score + 0.35 * margin_score + 0.20 * separation_score);
end

function labels = reference_bit_labels(modulation, reference)
    labels = cell(1, numel(reference));
    for index = 1:numel(reference)
        labels{index} = map_symbol_bits(modulation, index - 1);
    end
end

function metrics = soft_bit_metrics_from_sample(sample, reference, labels, bit_count)
    metrics = zeros(1, bit_count);
    for bit_index = 1:bit_count
        min_zero = inf;
        min_one = inf;
        for ref_index = 1:numel(reference)
            label_bits = labels{ref_index};
            if numel(label_bits) ~= bit_count
                continue;
            end
            distance = abs(sample - reference(ref_index)) .^ 2;
            if label_bits(bit_index) == 0
                min_zero = min(min_zero, distance);
            else
                min_one = min(min_one, distance);
            end
        end

        if ~isfinite(min_zero) || ~isfinite(min_one)
            metrics(bit_index) = 0.0;
        else
            metrics(bit_index) = max(-1.0, min(1.0, (min_zero - min_one) / (min_zero + min_one + 1.0e-6)));
        end
    end
end

function value = q_function(x)
    value = 0.5 * erfc(x / sqrt(2.0));
end

function value = qam_ber_proxy(order, snr_linear)
    bits = log2(order);
    root_m = sqrt(order);
    argument = sqrt((3.0 * bits / (order - 1.0)) * snr_linear);
    value = min(0.45, max(1.0e-6, (4.0 / bits) * (1.0 - 1.0 / root_m) * q_function(argument)));
end

function value = qam_ser_proxy(order, snr_linear)
    root_m = sqrt(order);
    argument = sqrt((3.0 / (order - 1.0)) * snr_linear);
    edge_error = 2.0 * (1.0 - 1.0 / root_m) * q_function(argument);
    value = min(0.75, max(1.0e-6, 1.0 - max(0.0, 1.0 - edge_error) ^ 2));
end

function value = effective_snr_linear(modulation, result, synchronized, estimate)
    snr_linear = 10 .^ (min(35.0, max(-5.0, estimate.snr_db)) / 10.0);
    evm_snr_linear = 1.0 / max(result.evm_rms ^ 2, 1.0e-4);
    combined = sqrt(min(1.0e8, max(1.0e-4, snr_linear * evm_snr_linear)));

    if isfield(synchronized, 'frequency_order_hint') && synchronized.frequency_order_hint > 0
        coherence_factor = min(1.0, max(0.35, 0.55 + 0.45 * synchronized.frequency_coherence));
    else
        coherence_factor = 1.0;
    end

    if isfield(synchronized, 'timing_metric') && synchronized.timing_metric > 0.0
        timing_factor = min(1.0, max(0.35, 0.45 + 0.55 * clamp01(synchronized.timing_metric / timing_reference(modulation))));
    else
        timing_factor = 1.0;
    end

    margin_factor = 0.60 + 0.40 * clamp01(result.mean_decision_margin / margin_reference(modulation));
    bit_confidence_factor = 0.55 + 0.45 * sqrt(max(0.0, result.mean_bit_confidence));
    confidence_factor = 0.55 + 0.45 * sqrt(max(0.0, result.mean_symbol_confidence));
    acceptance_factor = 0.55 + 0.45 * sqrt(max(0.0, result.accepted_symbol_ratio));
    value = min(1.0e4, max(1.0e-3, combined * coherence_factor * timing_factor * margin_factor * bit_confidence_factor * confidence_factor * acceptance_factor));
end

function value = ber_proxy_from_snr(modulation, snr_linear)
    switch modulation
        case 'BPSK'
            value = min(0.35, max(1.0e-6, q_function(sqrt(2.0 * snr_linear))));
        case 'QPSK'
            value = min(0.35, max(1.0e-6, q_function(sqrt(snr_linear))));
        case '8PSK'
            value = min(0.35, max(1.0e-6, (2.0 / 3.0) * q_function(sqrt(2.0 * snr_linear) * sin(pi / 8.0))));
        case '16QAM'
            value = qam_ber_proxy(16, snr_linear);
        case '64QAM'
            value = qam_ber_proxy(64, snr_linear);
        case '16APSK'
            value = min(0.35, max(1.0e-6, 1.10 * qam_ber_proxy(16, snr_linear * 0.82)));
        case '32APSK'
            psk_term = 0.55 * q_function(sqrt(2.0 * snr_linear * 0.72) * sin(pi / 16.0));
            qam_term = 0.45 * qam_ber_proxy(64, snr_linear * 0.55);
            value = min(0.35, max(1.0e-6, 1.18 * (psk_term + qam_term)));
        otherwise
            value = 0.25;
    end
end

function value = ser_proxy_from_snr(modulation, snr_linear, bits_per_symbol_value)
    switch modulation
        case 'BPSK'
            value = min(0.50, max(1.0e-6, ber_proxy_from_snr(modulation, snr_linear)));
        case 'QPSK'
            ber = ber_proxy_from_snr(modulation, snr_linear);
            value = min(0.60, max(ber, 1.0 - (1.0 - ber) ^ 2));
        case '8PSK'
            value = min(0.70, max(1.0e-6, 2.0 * q_function(sqrt(2.0 * snr_linear) * sin(pi / 8.0))));
        case '16QAM'
            value = qam_ser_proxy(16, snr_linear);
        case '64QAM'
            value = qam_ser_proxy(64, snr_linear);
        case '16APSK'
            ber = ber_proxy_from_snr(modulation, snr_linear);
            value = min(0.75, max(ber, 1.10 * (1.0 - (1.0 - ber) ^ 4)));
        case '32APSK'
            ber = ber_proxy_from_snr(modulation, snr_linear);
            value = min(0.75, max(ber, 1.10 * (1.0 - (1.0 - ber) ^ 5)));
        otherwise
            value = min(0.75, max(1.0e-6, 1.0 - (1.0 - ber_proxy_from_snr(modulation, snr_linear)) ^ max(1, bits_per_symbol_value)));
    end
end

function reason = join_reason_tokens(reasons)
    if isempty(reasons)
        reason = 'pass';
        return;
    end
    reason = reasons{1};
    for index = 2:numel(reasons)
        reason = [reason, '+', reasons{index}]; %#ok<AGROW>
    end
end

function points = reference_constellation(modulation)
    switch modulation
        case 'BPSK'
            points = [-1.0 + 0i, 1.0 + 0i];
        case 'QPSK'
            points = [-1.0 - 1.0i, -1.0 + 1.0i, 1.0 - 1.0i, 1.0 + 1.0i];
            points = normalize_constellation(points);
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
            points = [];
    end
end

function points = normalize_constellation(points)
    average_power = mean(abs(points) .^ 2);
    if average_power > 0
        points = points ./ sqrt(average_power);
    end
end

function count = bits_per_symbol(modulation)
    switch modulation
        case 'BPSK'
            count = 1;
        case 'QPSK'
            count = 2;
        case '8PSK'
            count = 3;
        case {'16APSK', '16QAM'}
            count = 4;
        case '32APSK'
            count = 5;
        case '64QAM'
            count = 6;
        otherwise
            count = 0;
    end
end

function bits = map_symbol_bits(modulation, symbol_index)
    index = symbol_index + 1;
    switch modulation
        case 'BPSK'
            bits = [mod(symbol_index, 2)];
        case 'QPSK'
            bits = binary_bits(symbol_index, 2);
        case '8PSK'
            mapping = [
                0 0 0;
                0 0 1;
                0 1 1;
                0 1 0;
                1 1 0;
                1 1 1;
                1 0 1;
                1 0 0];
            bits = mapping(index, :);
        case '16QAM'
            i_index = floor(symbol_index / 4);
            q_index = mod(symbol_index, 4);
            bits = [qam_gray_bits(i_index), qam_gray_bits(q_index)];
        case '64QAM'
            i_index = floor(symbol_index / 8);
            q_index = mod(symbol_index, 8);
            bits = [qam64_gray_bits(i_index), qam64_gray_bits(q_index)];
        case '16APSK'
            mapping = [
                0 0 0 0;
                0 0 0 1;
                0 0 1 1;
                0 0 1 0;
                1 0 0 0;
                1 0 0 1;
                1 0 1 1;
                1 0 1 0;
                1 1 1 0;
                1 1 1 1;
                1 1 0 1;
                1 1 0 0;
                0 1 0 0;
                0 1 0 1;
                0 1 1 1;
                0 1 1 0];
            bits = mapping(index, :);
        case '32APSK'
            mapping = [
                0 0 0 0 0;
                0 0 0 0 1;
                0 0 0 1 1;
                0 0 0 1 0;
                0 1 0 0 0;
                0 1 0 0 1;
                0 1 0 1 1;
                0 1 0 1 0;
                0 1 1 1 0;
                0 1 1 1 1;
                0 1 1 0 1;
                0 1 1 0 0;
                0 0 1 0 0;
                0 0 1 0 1;
                0 0 1 1 1;
                0 0 1 1 0;
                1 0 0 0 0;
                1 0 0 0 1;
                1 0 0 1 1;
                1 0 0 1 0;
                1 0 1 1 0;
                1 0 1 1 1;
                1 0 1 0 1;
                1 0 1 0 0;
                1 1 1 0 0;
                1 1 1 0 1;
                1 1 1 1 1;
                1 1 1 1 0;
                1 1 0 1 0;
                1 1 0 1 1;
                1 1 0 0 1;
                1 1 0 0 0];
            bits = mapping(index, :);
        otherwise
            bits = [];
    end
end

function bits = binary_bits(value, bit_count)
    bits = zeros(1, bit_count);
    for bit = 1:bit_count
        shift = bit_count - bit;
        bits(bit) = bitget(value, shift + 1);
    end
end

function bits = qam_gray_bits(index)
    mapping = [
        0 0;
        0 1;
        1 1;
        1 0];
    bits = mapping(index + 1, :);
end

function bits = qam64_gray_bits(index)
    mapping = [
        0 0 0;
        0 0 1;
        0 1 1;
        0 1 0;
        1 1 0;
        1 1 1;
        1 0 1;
        1 0 0];
    bits = mapping(index + 1, :);
end

function decision = decide_symbol(sample, modulation, reference)
    if any(strcmp(modulation, {'BPSK', 'QPSK', '8PSK'}))
        decision = decide_psk_symbol(sample, reference);
    elseif any(strcmp(modulation, {'16APSK', '32APSK'}))
        decision = decide_apsk_symbol(sample, reference);
    elseif any(strcmp(modulation, {'16QAM', '64QAM'}))
        decision = decide_qam_symbol(sample, reference);
    else
        decision.symbol_index = 0;
        decision.best_error = inf;
        decision.second_error = inf;
    end
end

function decision = decide_psk_symbol(sample, reference)
    phase = wrap_phase(angle(sample));
    if numel(reference) == 2
        decision.symbol_index = real(sample) >= 0;
    elseif numel(reference) == 4
        if real(sample) < 0
            decision.symbol_index = 0 + (imag(sample) >= 0);
        else
            decision.symbol_index = 2 + (imag(sample) >= 0);
        end
    elseif numel(reference) == 8
        sector = round(phase / (pi / 4.0));
        sector = mod(sector, 8);
        if sector < 0
            sector = sector + 8;
        end
        decision.symbol_index = sector;
    else
        decision = nearest_symbol_decision(sample, reference);
        return;
    end
    decision = fill_secondary_error(decision, sample, reference);
end

function decision = decide_apsk_symbol(sample, reference)
    radii = unique(round(abs(reference), 6));
    boundaries = 0.5 .* (radii(1:(end - 1)) + radii(2:end));
    ring_index = 0;
    magnitude = abs(sample);
    while ring_index < numel(boundaries) && magnitude > boundaries(ring_index + 1)
        ring_index = ring_index + 1;
    end

    if numel(reference) == 16
        if ring_index == 0
            sector_count = 4;
            phase_offset = pi * 0.25;
            base_index = 0;
        else
            sector_count = 12;
            phase_offset = pi / 12.0;
            base_index = 4;
        end
    elseif numel(reference) == 32
        if ring_index == 0
            sector_count = 4;
            phase_offset = pi * 0.25;
            base_index = 0;
        elseif ring_index == 1
            sector_count = 12;
            phase_offset = pi / 12.0;
            base_index = 4;
        else
            sector_count = 16;
            phase_offset = pi / 16.0;
            base_index = 16;
        end
    else
        decision = nearest_symbol_decision(sample, reference);
        return;
    end

    phase = wrap_phase(angle(sample) - phase_offset);
    step = 2.0 * pi / sector_count;
    sector = mod(round(phase / step), sector_count);
    if sector < 0
        sector = sector + sector_count;
    end
    decision.symbol_index = base_index + sector;
    decision = fill_secondary_error(decision, sample, reference);
end

function decision = decide_qam_symbol(sample, reference)
    levels = unique(round(real(reference), 6));
    i_index = nearest_level_index(real(sample), levels);
    q_index = nearest_level_index(imag(sample), levels);
    decision.symbol_index = i_index * numel(levels) + q_index;
    decision = fill_secondary_error(decision, sample, reference);
end

function index = nearest_level_index(value, levels)
    [~, index] = min(abs(levels - value));
    index = index - 1;
end

function decision = nearest_symbol_decision(sample, reference)
    distances = abs(sample - reference) .^ 2;
    [sorted, order] = sort(distances);
    decision.symbol_index = order(1) - 1;
    decision.best_error = sorted(1);
    if numel(sorted) > 1
        decision.second_error = sorted(2);
    else
        decision.second_error = inf;
    end
end

function decision = fill_secondary_error(decision, sample, reference)
    distances = abs(sample - reference) .^ 2;
    distances(decision.symbol_index + 1) = inf;
    decision.best_error = abs(sample - reference(decision.symbol_index + 1)) .^ 2;
    decision.second_error = min(distances);
end

function phase = wrap_phase(phase)
    while phase < -pi
        phase = phase + 2.0 * pi;
    end
    while phase >= pi
        phase = phase - 2.0 * pi;
    end
end
