function processed = preprocess_spectrum(frame, smoothing_window, remove_baseline)
    if nargin < 2
        smoothing_window = 5;
    end
    if nargin < 3
        remove_baseline = true;
    end

    processed = frame;
    processed.power_db = movmean(frame.power_db, smoothing_window);

    if remove_baseline
        processed.power_db = processed.power_db - median(processed.power_db);
    end
end

