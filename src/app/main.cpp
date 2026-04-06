#include "vsat/core/iq_file_io.h"
#include "vsat/core/pipeline.h"
#include "vsat/core/scan_tracker.h"
#include "vsat/core/synthetic_signal.h"
#include "vsat/core/types.h"

#include <algorithm>
#include <exception>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace {

struct CommandLineOptions {
    bool parity_report = false;
    bool use_iq_file = false;
    bool iq_file_is_int16 = false;
    bool max_hold = false;
    bool scan_report = false;
    bool show_help = false;
    std::string iq_file_path;
    double sample_rate_hz = 0.0;
    double center_frequency_hz = 0.0;
    std::size_t samples_per_symbol = 4;
    std::size_t fft_size = 1024;
    std::size_t frame_hop_samples = 0;
};

vsat::SyntheticSpectrumConfig default_demo_config() {
    vsat::SyntheticSpectrumConfig config;
    config.bins = 512;
    config.sample_rate_hz = 1.0e9;
    config.center_frequency_hz = 12.0e9;
    config.noise_floor_db = -66.0;
    config.noise_jitter_db = 1.5;
    config.carriers = {
        { -180.0e6, 48.0e6, 12.0, vsat::ModulationType::BPSK, 320, 4, 1, 0.35e6, 0.65 },
        { 140.0e6, 36.0e6, 18.0, vsat::ModulationType::QAM16, 320, 4, 2, -0.45e6, -0.40 },
    };
    return config;
}

void print_usage() {
    std::cout
        << "VSAT_Next CLI\n"
        << "Usage:\n"
        << "  vsat_cli [--parity-report]\n"
        << "  vsat_cli --iq-f32le <path> --sample-rate-hz <hz> --center-frequency-hz <hz> "
           "[--samples-per-symbol <n>] [--fft-size <n>] [--frame-hop-samples <n>] [--max-hold] "
           "[--scan-report] [--parity-report]\n"
        << "  vsat_cli --iq-i16le <path> --sample-rate-hz <hz> --center-frequency-hz <hz> "
           "[--samples-per-symbol <n>] [--fft-size <n>] [--frame-hop-samples <n>] [--max-hold] "
           "[--scan-report] [--parity-report]\n";
}

bool parse_double(const std::string& text, double& value) {
    try {
        size_t parsed = 0;
        value = std::stod(text, &parsed);
        return parsed == text.size();
    } catch (...) {
        return false;
    }
}

bool parse_size(const std::string& text, std::size_t& value) {
    try {
        size_t parsed = 0;
        const unsigned long long parsed_value = std::stoull(text, &parsed);
        if (parsed != text.size()) {
            return false;
        }
        value = static_cast<std::size_t>(parsed_value);
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_arguments(int argc, char* argv[], CommandLineOptions& options) {
    for (int index = 1; index < argc; ++index) {
        const std::string arg = argv[index];
        if (arg == "--parity-report") {
            options.parity_report = true;
        } else if (arg == "--iq-f32le") {
            if (index + 1 >= argc) {
                return false;
            }
            options.use_iq_file = true;
            options.iq_file_is_int16 = false;
            options.iq_file_path = argv[++index];
        } else if (arg == "--iq-i16le") {
            if (index + 1 >= argc) {
                return false;
            }
            options.use_iq_file = true;
            options.iq_file_is_int16 = true;
            options.iq_file_path = argv[++index];
        } else if (arg == "--sample-rate-hz") {
            if (index + 1 >= argc || !parse_double(argv[++index], options.sample_rate_hz)) {
                return false;
            }
        } else if (arg == "--center-frequency-hz") {
            if (index + 1 >= argc || !parse_double(argv[++index], options.center_frequency_hz)) {
                return false;
            }
        } else if (arg == "--samples-per-symbol") {
            if (index + 1 >= argc || !parse_size(argv[++index], options.samples_per_symbol)) {
                return false;
            }
        } else if (arg == "--fft-size") {
            if (index + 1 >= argc || !parse_size(argv[++index], options.fft_size)) {
                return false;
            }
        } else if (arg == "--frame-hop-samples") {
            if (index + 1 >= argc || !parse_size(argv[++index], options.frame_hop_samples)) {
                return false;
            }
        } else if (arg == "--max-hold") {
            options.max_hold = true;
        } else if (arg == "--scan-report") {
            options.scan_report = true;
        } else if (arg == "--help" || arg == "-h") {
            options.show_help = true;
            return true;
        } else {
            return false;
        }
    }

    if (options.use_iq_file) {
        return !options.iq_file_path.empty() && options.sample_rate_hz > 0.0;
    }

    return true;
}

void print_protocol_report(const vsat::ProtocolParseResult& protocol) {
    std::cout << "  Protocol Family: " << vsat::to_string(protocol.family) << "\n";
    std::cout << "  Protocol Name: " << protocol.protocol_name << "\n";
    std::cout << "  Protocol Parser: " << protocol.parser_name << "\n";
    std::cout << "  Protocol Confidence: " << protocol.confidence << "\n";
    std::cout << "  Protocol Handoff Ready: " << (protocol.handoff.valid ? "yes" : "no") << "\n";
    std::cout << "  Protocol Handoff Bits: " << protocol.handoff.bit_count << "\n";
    std::cout << "  Protocol Candidate Index: " << protocol.handoff.candidate_index << "\n";
    std::cout << "  Signal Catalog Matches: " << protocol.signal_matches.size() << "\n";
    std::cout << "  Recommended Signal Match: " << protocol.recommended_signal_match_index << "\n";
    if (protocol.recommended_signal_match_index >= 0 &&
        static_cast<std::size_t>(protocol.recommended_signal_match_index) < protocol.signal_matches.size()) {
        const auto& signal_match =
            protocol.signal_matches[static_cast<std::size_t>(protocol.recommended_signal_match_index)];
        std::cout << "  Signal System: " << signal_match.system_name << "\n";
        std::cout << "  Signal Band: " << signal_match.band_name << "\n";
        std::cout << "  Signal Match Confidence: " << signal_match.confidence << "\n";
    }
    std::cout << "  Waveform Candidates: " << protocol.waveform_candidates.size() << "\n";
    std::cout << "  Recommended Waveform Candidate: " << protocol.recommended_waveform_candidate_index << "\n";
    if (protocol.recommended_waveform_candidate_index >= 0 &&
        static_cast<std::size_t>(protocol.recommended_waveform_candidate_index) < protocol.waveform_candidates.size()) {
        const auto& waveform_candidate =
            protocol.waveform_candidates[static_cast<std::size_t>(protocol.recommended_waveform_candidate_index)];
        std::cout << "  Waveform Candidate: " << vsat::to_string(waveform_candidate.type) << "\n";
        std::cout << "  Waveform Candidate Confidence: " << waveform_candidate.confidence << "\n";
    }
    std::cout << "  Decode Plans: " << protocol.decode_plans.size() << "\n";
    std::cout << "  Recommended Decode Plan: " << protocol.recommended_decode_plan_index << "\n";
    if (protocol.recommended_decode_plan_index >= 0 &&
        static_cast<std::size_t>(protocol.recommended_decode_plan_index) < protocol.decode_plans.size()) {
        const auto& decode_plan =
            protocol.decode_plans[static_cast<std::size_t>(protocol.recommended_decode_plan_index)];
        std::cout << "  Decode Path: " << vsat::to_string(decode_plan.path) << "\n";
        std::cout << "  Frame Sync Strategy: " << vsat::to_string(decode_plan.frame_sync_strategy) << "\n";
        std::cout << "  Decode Plan Confidence: " << decode_plan.confidence << "\n";
    }
    std::cout << "  Protocol Note: " << protocol.note << "\n";
}

void print_frame_sync_report(const vsat::FrameSyncResult& frame_sync) {
    std::cout << "  Frame Sync Matches: " << frame_sync.matches.size() << "\n";
    std::cout << "  Recommended Frame Sync Match: " << frame_sync.recommended_match_index << "\n";
    std::cout << "  Frame Sync Ready: " << (frame_sync.ready_for_decode ? "yes" : "no") << "\n";
    if (frame_sync.recommended_match_index >= 0 &&
        static_cast<std::size_t>(frame_sync.recommended_match_index) < frame_sync.matches.size()) {
        const auto& match =
            frame_sync.matches[static_cast<std::size_t>(frame_sync.recommended_match_index)];
        std::cout << "  Frame Sync Path: " << vsat::to_string(match.decode_path) << "\n";
        std::cout << "  Frame Sync Strategy: " << vsat::to_string(match.frame_sync_strategy) << "\n";
        std::cout << "  Frame Sync Pattern: " << match.pattern_name << "\n";
        std::cout << "  Frame Sync Bit Offset: " << match.bit_offset << "\n";
        std::cout << "  Frame Sync Sample Offset: " << match.sample_offset << "\n";
        std::cout << "  Frame Sync Symbol Span Samples: " << match.estimated_symbol_span_samples << "\n";
        std::cout << "  Frame Sync Confidence: " << match.confidence << "\n";
    }
    std::cout << "  Frame Sync Note: " << frame_sync.note << "\n";
}

void print_frame_parse_report(const vsat::FrameParseResult& frame_parse) {
    std::cout << "  Frame Parse Success: " << (frame_parse.success ? "yes" : "no") << "\n";
    std::cout << "  Frame Parse Path: " << vsat::to_string(frame_parse.path) << "\n";
    std::cout << "  Frame Parse Strategy: " << vsat::to_string(frame_parse.frame_sync_strategy) << "\n";
    std::cout << "  Frame Parse Bit Offset: " << frame_parse.payload_bit_offset << "\n";
    std::cout << "  Frame Parse Sample Offset: " << frame_parse.payload_sample_offset << "\n";
    std::cout << "  Frame Parse Bit Length: " << frame_parse.payload_bit_length << "\n";
    std::cout << "  Frame Parse Fields: " << frame_parse.fields.size() << "\n";
    std::cout << "  Frame Parse Note: " << frame_parse.note << "\n";
}

std::string sort_group_key(const vsat::SortedSignalResult& sorted) {
    const std::string family =
        (sorted.protocol_family.empty() || sorted.protocol_family == "Unknown")
            ? "UnknownFamily"
            : sorted.protocol_family;
    const std::string waveform =
        (sorted.waveform.empty() || sorted.waveform == "Unknown")
            ? "UnknownWaveform"
            : sorted.waveform;
    const std::string path =
        (sorted.decode_path.empty() || sorted.decode_path == "Unknown")
            ? "UnknownPath"
            : sorted.decode_path;
    if (!sorted.signal_system.empty() && sorted.signal_system != "Unknown") {
        return sorted.signal_system + "|" + path;
    }
    return family + "|" + waveform + "|" + path;
}

std::string decode_field_value(const vsat::FinalDecodeResult& final_decode, const std::string& field_name) {
    for (const auto& field : final_decode.fields) {
        if (field.name == field_name) {
            return field.value;
        }
    }
    return {};
}

std::string final_decode_state(const vsat::FinalDecodeResult& final_decode) {
    if (!final_decode.success) {
        return "NoDecode";
    }
    const std::string runtime_status = decode_field_value(final_decode, "plugin_runtime_status");
    if (!runtime_status.empty()) {
        return final_decode.terminal ? "PluginExecutedTerminal" : "PluginExecuted";
    }
    if (final_decode.plugin_backed) {
        return final_decode.terminal ? "PluginTaskReady" : "PluginTaskPending";
    }
    return final_decode.terminal ? "StandardDeepDecoded" : "StandardPartial";
}

void print_sorted_report(const vsat::SortedSignalResult& sorted) {
    std::cout << "  Sort Bucket: " << vsat::to_string(sorted.bucket) << "\n";
    std::cout << "  Sort Stage: " << sorted.parse_stage << "\n";
    std::cout << "  Sort Label: " << sorted.primary_label << "\n";
    std::cout << "  Sort Group Key: " << sort_group_key(sorted) << "\n";
    std::cout << "  Sorter: " << sorted.sorter_name << "\n";
    std::cout << "  Sort System: " << sorted.signal_system << "\n";
    std::cout << "  Sort Family: " << sorted.protocol_family << "\n";
    std::cout << "  Sort Waveform: " << sorted.waveform << "\n";
    std::cout << "  Sort Decode Path: " << sorted.decode_path << "\n";
    std::cout << "  Sort Confidence: " << sorted.confidence << "\n";
    std::cout << "  Public Standard: " << (sorted.public_standard ? "yes" : "no") << "\n";
    std::cout << "  Sort Note: " << sorted.note << "\n";
}

void print_final_decode_report(const vsat::FinalDecodeResult& final_decode) {
    std::cout << "  Final Decode Success: " << (final_decode.success ? "yes" : "no") << "\n";
    std::cout << "  Final Decode Terminal: " << (final_decode.terminal ? "yes" : "no") << "\n";
    std::cout << "  Final Decode Plugin Backed: " << (final_decode.plugin_backed ? "yes" : "no") << "\n";
    std::cout << "  Final Decode Stage: " << final_decode.stage << "\n";
    std::cout << "  Final Decode Type: " << final_decode.result_type << "\n";
    std::cout << "  Final Decode Label: " << final_decode.primary_label << "\n";
    std::cout << "  Final Decode Route Key: " << final_decode.route_key << "\n";
    std::cout << "  Final Decode Contract: " << final_decode.contract << "\n";
    std::cout << "  Final Decode Confidence: " << final_decode.confidence << "\n";
    std::cout << "  Final Decode State: " << final_decode_state(final_decode) << "\n";
    const std::string runtime_status = decode_field_value(final_decode, "plugin_runtime_status");
    const std::string runtime_result = decode_field_value(final_decode, "plugin_runtime_result");
    if (!runtime_status.empty() || !runtime_result.empty()) {
        std::cout << "  Plugin Runtime Status: " << runtime_status << "\n";
        std::cout << "  Plugin Runtime Result: " << runtime_result << "\n";
    }
    std::cout << "  Final Decode Fields: " << final_decode.fields.size() << "\n";
    for (const auto& field : final_decode.fields) {
        std::cout << "    Final Field: " << field.name
                  << "=" << field.value
                  << " (" << field.confidence << ")\n";
    }
    std::cout << "  Final Decode Note: " << final_decode.note << "\n";
}

std::vector<std::size_t> sorted_target_indices(const std::vector<vsat::TargetReport>& reports) {
    std::vector<std::size_t> indices;
    indices.reserve(reports.size());
    for (std::size_t index = 0; index < reports.size(); ++index) {
        indices.push_back(index);
    }

    std::stable_sort(
        indices.begin(),
        indices.end(),
        [&reports](std::size_t lhs_index, std::size_t rhs_index) {
            const auto& lhs = reports[lhs_index];
            const auto& rhs = reports[rhs_index];
            if (lhs.sorted.priority != rhs.sorted.priority) {
                return lhs.sorted.priority > rhs.sorted.priority;
            }
            if (lhs.sorted.public_standard != rhs.sorted.public_standard) {
                return lhs.sorted.public_standard;
            }
            if (lhs.sorted.confidence != rhs.sorted.confidence) {
                return lhs.sorted.confidence > rhs.sorted.confidence;
            }
            if (lhs.emitter.confidence != rhs.emitter.confidence) {
                return lhs.emitter.confidence > rhs.emitter.confidence;
            }
            return lhs.parameters.center_frequency_hz < rhs.parameters.center_frequency_hz;
        });

    return indices;
}

void print_report(const std::vector<vsat::TargetReport>& reports) {
    std::cout << "Detected targets: " << reports.size() << "\n";

    for (std::size_t index = 0; index < reports.size(); ++index) {
        const vsat::TargetReport& report = reports[index];
        std::cout << "Target #" << (index + 1) << "\n";
        std::cout << "  Center Frequency: " << std::fixed << std::setprecision(2)
                  << report.parameters.center_frequency_hz / 1.0e6 << " MHz\n";
        std::cout << "  Bandwidth: " << report.parameters.bandwidth_hz / 1.0e6 << " MHz\n";
        std::cout << "  Symbol Rate: " << report.parameters.symbol_rate_bps / 1.0e6 << " Msps\n";
        std::cout << "  Estimated SNR: " << report.parameters.snr_db << " dB\n";
        std::cout << "  Modulation: " << vsat::to_string(report.classification.type) << "\n";
        std::cout << "  Emitter ID: " << report.emitter.emitter_id << "\n";
        std::cout << "  Emitter Confidence: " << report.emitter.confidence << "\n";
        std::cout << "  Demodulated Bits: " << report.demodulation.hard_bits.size() << "\n";
        std::cout << "  Screened Bits: " << report.demodulation.screened_hard_bits.size() << "\n";
        std::cout << "  Soft Bits: " << report.demodulation.soft_bit_metrics.size() << "\n";
        std::cout << "  Screened Soft Bits: " << report.demodulation.screened_soft_bit_metrics.size() << "\n";
        std::cout << "  Decided Symbols: " << report.demodulation.decided_symbols << "\n";
        std::cout << "  Accepted Symbols: " << report.demodulation.accepted_symbols << "\n";
        std::cout << "  Rejected Symbols: " << report.demodulation.rejected_symbols << "\n";
        std::cout << "  Accepted Runs: " << report.demodulation.accepted_run_count << "\n";
        std::cout << "  Longest Run Symbols: " << report.demodulation.longest_accepted_run_symbols << "\n";
        std::cout << "  Longest Run Bits: " << report.demodulation.longest_accepted_run_bits << "\n";
        std::cout << "  Recommended Run: " << report.demodulation.recommended_run_index << "\n";
        std::cout << "  Frame Sync Candidates: " << report.demodulation.frame_sync_candidate_count << "\n";
        std::cout << "  Recommended Frame Sync Candidate: "
                  << report.demodulation.recommended_frame_sync_candidate_index << "\n";
        std::cout << "  Bits/Symbol: " << report.demodulation.bits_per_symbol << "\n";
        std::cout << "  EVM RMS: " << report.demodulation.evm_rms << "\n";
        std::cout << "  Decision Margin: " << report.demodulation.mean_decision_margin << "\n";
        std::cout << "  Estimated SER: " << report.demodulation.estimated_ser << "\n";
        std::cout << "  Estimated BER: " << report.demodulation.estimated_ber << "\n";
        std::cout << "  Mean Bit Confidence: " << report.demodulation.mean_bit_confidence << "\n";
        std::cout << "  Mean Symbol Confidence: " << report.demodulation.mean_symbol_confidence << "\n";
        std::cout << "  Accepted Symbol Ratio: " << report.demodulation.accepted_symbol_ratio << "\n";
        std::cout << "  Quality Score: " << report.demodulation.quality_score << "\n";
        std::cout << "  Reliable: " << (report.demodulation.reliable ? "yes" : "no") << "\n";
        std::cout << "  Quality Gate: " << report.demodulation.quality_gate_reason << "\n";
        print_protocol_report(report.protocol);
        print_frame_sync_report(report.frame_sync);
        print_frame_parse_report(report.frame_parse);
        print_sorted_report(report.sorted);
        print_final_decode_report(report.final_decode);
    }

    const auto sorted_indices = sorted_target_indices(reports);
    if (!sorted_indices.empty()) {
        std::cout << "Sorted Target View\n";
        std::map<std::string, int> bucket_counts;
        std::map<std::string, int> group_counts;
        for (std::size_t rank = 0; rank < sorted_indices.size(); ++rank) {
            const auto& report = reports[sorted_indices[rank]];
            ++bucket_counts[vsat::to_string(report.sorted.bucket)];
            ++group_counts[sort_group_key(report.sorted)];
            std::cout << "  Rank " << (rank + 1)
                      << ": target=" << (sorted_indices[rank] + 1)
                      << ", bucket=" << vsat::to_string(report.sorted.bucket)
                      << ", stage=" << report.sorted.parse_stage
                      << ", label=" << report.sorted.primary_label
                      << ", group_key=" << sort_group_key(report.sorted)
                      << ", emitter=" << report.emitter.emitter_id
                      << ", confidence=" << report.sorted.confidence
                      << "\n";
        }
        std::cout << "  Sorted Bucket Counts\n";
        for (const auto& entry : bucket_counts) {
            std::cout << "    " << entry.first << ": " << entry.second << "\n";
        }
        std::cout << "  Sorted Group Counts\n";
        int shown = 0;
        for (const auto& entry : group_counts) {
            if (shown >= 6) {
                break;
            }
            std::cout << "    " << entry.first << ": " << entry.second << "\n";
            ++shown;
        }
    }
}

void print_parity_report(const std::vector<vsat::TargetReport>& reports) {
    for (std::size_t index = 0; index < reports.size(); ++index) {
        const vsat::TargetReport& report = reports[index];
        std::cout << "TARGET,"
                  << (index + 1)
                  << ",center_mhz=" << std::fixed << std::setprecision(2)
                  << report.parameters.center_frequency_hz / 1.0e6
                  << ",bandwidth_mhz=" << report.parameters.bandwidth_hz / 1.0e6
                  << ",symbol_rate_msps=" << report.parameters.symbol_rate_bps / 1.0e6
                  << ",snr_db=" << report.parameters.snr_db
                  << ",peak_to_mean_db=" << report.modulation_features.peak_to_mean_db
                  << ",plateau_ratio=" << report.modulation_features.plateau_ratio
                  << ",edge_drop_db=" << report.modulation_features.edge_drop_db
                  << ",ripple_std_db=" << report.modulation_features.ripple_std_db
                  << ",iq=" << (report.constellation_features.has_iq ? 1 : 0)
                  << ",frequency_order_hint=" << report.constellation_features.frequency_order_hint
                  << ",frequency_offset_hz=" << report.constellation_features.frequency_offset_hz
                  << ",frequency_coherence=" << report.constellation_features.frequency_coherence
                  << ",timing_phase=" << report.constellation_features.timing_phase
                  << ",phase_order_hint=" << report.constellation_features.phase_order_hint
                  << ",phase_rotation_rad=" << report.constellation_features.phase_rotation_rad
                  << ",timing_metric=" << report.constellation_features.timing_metric
                  << ",amplitude_std=" << report.constellation_features.amplitude_std
                  << ",amplitude_peak_count=" << report.constellation_features.amplitude_peak_count
                  << ",phase_bin_count=" << report.constellation_features.phase_bin_count
                  << ",radial_bin_count=" << report.constellation_features.radial_bin_count
                  << ",mse_bpsk=" << report.constellation_features.mse_bpsk
                  << ",mse_qpsk=" << report.constellation_features.mse_qpsk
                  << ",mse_8psk=" << report.constellation_features.mse_8psk
                  << ",mse_16apsk=" << report.constellation_features.mse_16apsk
                  << ",mse_32apsk=" << report.constellation_features.mse_32apsk
                  << ",mse_16qam=" << report.constellation_features.mse_16qam
                  << ",mse_64qam=" << report.constellation_features.mse_64qam
                  << ",decided_symbols=" << report.demodulation.decided_symbols
                  << ",accepted_symbols=" << report.demodulation.accepted_symbols
                  << ",rejected_symbols=" << report.demodulation.rejected_symbols
                  << ",accepted_runs=" << report.demodulation.accepted_run_count
                  << ",longest_run_symbols=" << report.demodulation.longest_accepted_run_symbols
                  << ",longest_run_bits=" << report.demodulation.longest_accepted_run_bits
                  << ",recommended_run=" << report.demodulation.recommended_run_index
                  << ",frame_sync_candidates=" << report.demodulation.frame_sync_candidate_count
                  << ",recommended_frame_sync_candidate=" << report.demodulation.recommended_frame_sync_candidate_index
                  << ",bits_per_symbol=" << report.demodulation.bits_per_symbol
                  << ",mean_symbol_error=" << report.demodulation.mean_symbol_error
                  << ",mean_decision_margin=" << report.demodulation.mean_decision_margin
                  << ",evm_rms=" << report.demodulation.evm_rms
                  << ",estimated_ser=" << report.demodulation.estimated_ser
                  << ",estimated_ber=" << report.demodulation.estimated_ber
                  << ",mean_bit_confidence=" << report.demodulation.mean_bit_confidence
                  << ",mean_symbol_confidence=" << report.demodulation.mean_symbol_confidence
                  << ",accepted_symbol_ratio=" << report.demodulation.accepted_symbol_ratio
                  << ",screened_bits=" << report.demodulation.screened_hard_bits.size()
                  << ",soft_bits=" << report.demodulation.soft_bit_metrics.size()
                  << ",screened_soft_bits=" << report.demodulation.screened_soft_bit_metrics.size()
                  << ",quality_score=" << report.demodulation.quality_score
                  << ",reliable=" << (report.demodulation.reliable ? 1 : 0)
                  << ",quality_gate=" << report.demodulation.quality_gate_reason
                  << ",protocol_success=" << (report.protocol.success ? 1 : 0)
                  << ",protocol_family=" << vsat::to_string(report.protocol.family)
                  << ",protocol_name=" << report.protocol.protocol_name
                  << ",protocol_confidence=" << report.protocol.confidence
                  << ",protocol_parser=" << report.protocol.parser_name
                  << ",protocol_handoff_bits=" << report.protocol.handoff.bit_count
                  << ",protocol_handoff_candidate=" << report.protocol.handoff.candidate_index
                  << ",signal_matches=" << report.protocol.signal_matches.size()
                  << ",recommended_signal_match=" << report.protocol.recommended_signal_match_index
                  << ",signal_system="
                  << ((report.protocol.recommended_signal_match_index >= 0 &&
                       static_cast<std::size_t>(report.protocol.recommended_signal_match_index) <
                           report.protocol.signal_matches.size())
                          ? report.protocol.signal_matches[static_cast<std::size_t>(
                                report.protocol.recommended_signal_match_index)]
                                .system_name
                          : "Unknown")
                  << ",signal_band="
                  << ((report.protocol.recommended_signal_match_index >= 0 &&
                       static_cast<std::size_t>(report.protocol.recommended_signal_match_index) <
                           report.protocol.signal_matches.size())
                          ? report.protocol.signal_matches[static_cast<std::size_t>(
                                report.protocol.recommended_signal_match_index)]
                                .band_name
                          : "Unknown")
                  << ",waveform_candidates=" << report.protocol.waveform_candidates.size()
                  << ",recommended_waveform_candidate=" << report.protocol.recommended_waveform_candidate_index
                  << ",waveform_candidate="
                  << ((report.protocol.recommended_waveform_candidate_index >= 0 &&
                       static_cast<std::size_t>(report.protocol.recommended_waveform_candidate_index) <
                           report.protocol.waveform_candidates.size())
                          ? vsat::to_string(report.protocol.waveform_candidates[static_cast<std::size_t>(
                                report.protocol.recommended_waveform_candidate_index)]
                                .type)
                          : "Unknown")
                  << ",decode_plans=" << report.protocol.decode_plans.size()
                  << ",recommended_decode_plan=" << report.protocol.recommended_decode_plan_index
                  << ",decode_path="
                  << ((report.protocol.recommended_decode_plan_index >= 0 &&
                       static_cast<std::size_t>(report.protocol.recommended_decode_plan_index) <
                           report.protocol.decode_plans.size())
                          ? vsat::to_string(report.protocol.decode_plans[static_cast<std::size_t>(
                                report.protocol.recommended_decode_plan_index)]
                                .path)
                          : "Unknown")
                  << ",frame_sync_strategy="
                  << ((report.protocol.recommended_decode_plan_index >= 0 &&
                       static_cast<std::size_t>(report.protocol.recommended_decode_plan_index) <
                           report.protocol.decode_plans.size())
                          ? vsat::to_string(report.protocol.decode_plans[static_cast<std::size_t>(
                                report.protocol.recommended_decode_plan_index)]
                                .frame_sync_strategy)
                          : "Unknown")
                  << ",frame_sync_matches=" << report.frame_sync.matches.size()
                  << ",recommended_frame_sync_match=" << report.frame_sync.recommended_match_index
                  << ",frame_sync_ready=" << (report.frame_sync.ready_for_decode ? 1 : 0)
                  << ",frame_sync_path="
                  << ((report.frame_sync.recommended_match_index >= 0 &&
                       static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
                           report.frame_sync.matches.size())
                          ? vsat::to_string(report.frame_sync.matches[static_cast<std::size_t>(
                                report.frame_sync.recommended_match_index)]
                                .decode_path)
                          : "Unknown")
                  << ",frame_sync_pattern="
                  << ((report.frame_sync.recommended_match_index >= 0 &&
                       static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
                           report.frame_sync.matches.size())
                          ? report.frame_sync.matches[static_cast<std::size_t>(
                                report.frame_sync.recommended_match_index)]
                                .pattern_name
                          : "Unknown")
                  << ",frame_sync_sample_offset="
                  << ((report.frame_sync.recommended_match_index >= 0 &&
                       static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
                           report.frame_sync.matches.size())
                          ? report.frame_sync.matches[static_cast<std::size_t>(
                                report.frame_sync.recommended_match_index)]
                                .sample_offset
                          : 0)
                  << ",frame_sync_symbol_span_samples="
                  << ((report.frame_sync.recommended_match_index >= 0 &&
                       static_cast<std::size_t>(report.frame_sync.recommended_match_index) <
                           report.frame_sync.matches.size())
                          ? report.frame_sync.matches[static_cast<std::size_t>(
                                report.frame_sync.recommended_match_index)]
                                .estimated_symbol_span_samples
                          : 0)
                  << ",frame_parse_success=" << (report.frame_parse.success ? 1 : 0)
                  << ",frame_parse_path=" << vsat::to_string(report.frame_parse.path)
                  << ",frame_parse_fields=" << report.frame_parse.fields.size()
                  << ",frame_parse_bit_offset=" << report.frame_parse.payload_bit_offset
                  << ",frame_parse_sample_offset=" << report.frame_parse.payload_sample_offset
                  << ",sort_bucket=" << vsat::to_string(report.sorted.bucket)
                  << ",sort_stage=" << report.sorted.parse_stage
                  << ",sort_label=" << report.sorted.primary_label
                  << ",sort_system=" << report.sorted.signal_system
                  << ",sort_family=" << report.sorted.protocol_family
                  << ",sort_waveform=" << report.sorted.waveform
                  << ",sort_decode_path=" << report.sorted.decode_path
                  << ",sort_group_key=" << sort_group_key(report.sorted)
                  << ",sort_priority=" << report.sorted.priority
                  << ",sorter=" << report.sorted.sorter_name
                  << ",sort_confidence=" << report.sorted.confidence
                  << ",sort_public_standard=" << (report.sorted.public_standard ? 1 : 0)
                  << ",final_decode_success=" << (report.final_decode.success ? 1 : 0)
                  << ",final_decode_terminal=" << (report.final_decode.terminal ? 1 : 0)
                  << ",final_decode_plugin_backed=" << (report.final_decode.plugin_backed ? 1 : 0)
                  << ",final_decode_state=" << final_decode_state(report.final_decode)
                  << ",final_decode_stage=" << report.final_decode.stage
                  << ",final_decode_type=" << report.final_decode.result_type
                  << ",final_decode_label=" << report.final_decode.primary_label
                  << ",final_decode_route=" << report.final_decode.route_key
                  << ",final_decode_contract=" << report.final_decode.contract
                  << ",final_decode_runtime_status=" << decode_field_value(report.final_decode, "plugin_runtime_status")
                  << ",final_decode_runtime_result=" << decode_field_value(report.final_decode, "plugin_runtime_result")
                  << ",final_decode_fields=" << report.final_decode.fields.size()
                  << ",final_decode_confidence=" << report.final_decode.confidence
                  << ",emitter_id=" << report.emitter.emitter_id
                  << ",emitter_confidence=" << report.emitter.confidence
                  << ",mod=" << vsat::to_string(report.classification.type)
                  << "\n";

        for (std::size_t candidate_index = 0;
             candidate_index < report.demodulation.frame_sync_candidates.size();
             ++candidate_index) {
            const auto& candidate = report.demodulation.frame_sync_candidates[candidate_index];
            std::cout << "TARGET_CANDIDATE"
                      << ",target=" << (index + 1)
                      << ",candidate=" << (candidate_index + 1)
                      << ",run=" << candidate.run_index
                      << ",start_symbol=" << candidate.start_symbol
                      << ",end_symbol=" << candidate.end_symbol
                      << ",symbol_count=" << candidate.symbol_count
                      << ",screened_bit_start=" << candidate.screened_bit_start
                      << ",screened_bit_end=" << candidate.screened_bit_end
                      << ",screened_soft_bit_start=" << candidate.screened_soft_bit_start
                      << ",screened_soft_bit_end=" << candidate.screened_soft_bit_end
                      << ",score=" << candidate.candidate_score
                      << ",mean_symbol_confidence=" << candidate.mean_symbol_confidence
                      << ",mean_bit_confidence=" << candidate.mean_bit_confidence
                      << ",recommended="
                      << (static_cast<int>(candidate_index) ==
                                  report.demodulation.recommended_frame_sync_candidate_index
                              ? 1
                              : 0)
                      << "\n";
        }

        std::cout << "TARGET_PROTOCOL"
                  << ",target=" << (index + 1)
                  << ",family=" << vsat::to_string(report.protocol.family)
                  << ",name=" << report.protocol.protocol_name
                  << ",parser=" << report.protocol.parser_name
                  << ",confidence=" << report.protocol.confidence
                  << ",handoff_ready=" << (report.protocol.handoff.valid ? 1 : 0)
                  << ",handoff_bits=" << report.protocol.handoff.bit_count
                  << ",handoff_candidate=" << report.protocol.handoff.candidate_index
                  << "\n";

        for (std::size_t match_index = 0; match_index < report.protocol.signal_matches.size(); ++match_index) {
            const auto& signal_match = report.protocol.signal_matches[match_index];
            std::cout << "TARGET_SIGNAL_MATCH"
                      << ",target=" << (index + 1)
                      << ",match=" << (match_index + 1)
                      << ",system=" << signal_match.system_name
                      << ",band=" << signal_match.band_name
                      << ",family_hint=" << vsat::to_string(signal_match.family_hint)
                      << ",downlink_start_mhz=" << (signal_match.downlink_start_hz / 1.0e6)
                      << ",downlink_end_mhz=" << (signal_match.downlink_end_hz / 1.0e6)
                      << ",confidence=" << signal_match.confidence
                      << ",modulation_hint=" << signal_match.modulation_hint
                      << ",polarization=" << signal_match.polarization
                      << ",application=" << signal_match.application
                      << ",recommended="
                      << (static_cast<int>(match_index) == report.protocol.recommended_signal_match_index ? 1 : 0)
                      << "\n";
        }

        for (std::size_t waveform_index = 0; waveform_index < report.protocol.waveform_candidates.size(); ++waveform_index) {
            const auto& waveform_candidate = report.protocol.waveform_candidates[waveform_index];
            std::cout << "TARGET_WAVEFORM"
                      << ",target=" << (index + 1)
                      << ",candidate=" << (waveform_index + 1)
                      << ",type=" << vsat::to_string(waveform_candidate.type)
                      << ",confidence=" << waveform_candidate.confidence
                      << ",recommended="
                      << (static_cast<int>(waveform_index) == report.protocol.recommended_waveform_candidate_index ? 1 : 0)
                      << "\n";
        }

        for (std::size_t decode_index = 0; decode_index < report.protocol.decode_plans.size(); ++decode_index) {
            const auto& decode_plan = report.protocol.decode_plans[decode_index];
            std::cout << "TARGET_DECODE_PLAN"
                      << ",target=" << (index + 1)
                      << ",plan=" << (decode_index + 1)
                      << ",path=" << vsat::to_string(decode_plan.path)
                      << ",frame_sync_strategy=" << vsat::to_string(decode_plan.frame_sync_strategy)
                      << ",confidence=" << decode_plan.confidence
                      << ",target_symbol_rate_bps=" << decode_plan.target_symbol_rate_bps
                      << ",minimum_payload_bits=" << decode_plan.minimum_payload_bits
                      << ",requires_burst_detection=" << (decode_plan.requires_burst_detection ? 1 : 0)
                      << ",requires_noncoherent_discriminator=" << (decode_plan.requires_noncoherent_discriminator ? 1 : 0)
                      << ",requires_ofdm_grid_estimation=" << (decode_plan.requires_ofdm_grid_estimation ? 1 : 0)
                      << ",recommended="
                      << (static_cast<int>(decode_index) == report.protocol.recommended_decode_plan_index ? 1 : 0)
                      << "\n";
        }

        for (std::size_t match_index = 0; match_index < report.frame_sync.matches.size(); ++match_index) {
            const auto& match = report.frame_sync.matches[match_index];
            std::cout << "TARGET_FRAME_SYNC"
                      << ",target=" << (index + 1)
                      << ",match=" << (match_index + 1)
                      << ",path=" << vsat::to_string(match.decode_path)
                      << ",frame_sync_strategy=" << vsat::to_string(match.frame_sync_strategy)
                      << ",success=" << (match.success ? 1 : 0)
                      << ",confidence=" << match.confidence
                      << ",bit_offset=" << match.bit_offset
                      << ",sample_offset=" << match.sample_offset
                      << ",matched_bits=" << match.matched_bits
                      << ",estimated_frame_length_bits=" << match.estimated_frame_length_bits
                      << ",estimated_symbol_span_samples=" << match.estimated_symbol_span_samples
                      << ",bit_errors=" << match.bit_errors
                      << ",pattern=" << match.pattern_name
                      << ",recommended="
                      << (static_cast<int>(match_index) == report.frame_sync.recommended_match_index ? 1 : 0)
                      << "\n";
        }

        for (std::size_t field_index = 0; field_index < report.frame_parse.fields.size(); ++field_index) {
            const auto& field = report.frame_parse.fields[field_index];
            std::cout << "TARGET_FRAME_FIELD"
                      << ",target=" << (index + 1)
                      << ",field=" << field.name
                      << ",value=" << field.value
                      << ",confidence=" << field.confidence
                      << "\n";
        }

        for (std::size_t field_index = 0; field_index < report.protocol.summary_fields.size(); ++field_index) {
            const auto& field = report.protocol.summary_fields[field_index];
            std::cout << "TARGET_PROTOCOL_FIELD"
                      << ",target=" << (index + 1)
                      << ",field_group=summary"
                      << ",field=" << field.name
                      << ",value=" << field.value
                      << ",confidence=" << field.confidence
                      << "\n";
        }

        for (std::size_t field_index = 0; field_index < report.protocol.parsed_fields.size(); ++field_index) {
            const auto& field = report.protocol.parsed_fields[field_index];
            std::cout << "TARGET_PROTOCOL_FIELD"
                      << ",target=" << (index + 1)
                      << ",field_group=parsed"
                      << ",field=" << field.name
                      << ",value=" << field.value
                      << ",confidence=" << field.confidence
                      << "\n";
        }

        for (std::size_t field_index = 0; field_index < report.final_decode.fields.size(); ++field_index) {
            const auto& field = report.final_decode.fields[field_index];
            std::cout << "TARGET_DECODE_RESULT_FIELD"
                      << ",target=" << (index + 1)
                      << ",field=" << field.name
                      << ",value=" << field.value
                      << ",confidence=" << field.confidence
                      << "\n";
        }
    }

    const auto sorted_indices = sorted_target_indices(reports);
    std::map<std::string, int> parity_bucket_counts;
    std::map<std::string, int> parity_group_counts;
    for (std::size_t rank = 0; rank < sorted_indices.size(); ++rank) {
        const auto& report = reports[sorted_indices[rank]];
        ++parity_bucket_counts[vsat::to_string(report.sorted.bucket)];
        ++parity_group_counts[sort_group_key(report.sorted)];
        std::cout << "SORTED_TARGET"
                  << ",rank=" << (rank + 1)
                  << ",target=" << (sorted_indices[rank] + 1)
                  << ",bucket=" << vsat::to_string(report.sorted.bucket)
                  << ",stage=" << report.sorted.parse_stage
                  << ",label=" << report.sorted.primary_label
                  << ",group_key=" << sort_group_key(report.sorted)
                  << ",system=" << report.sorted.signal_system
                  << ",family=" << report.sorted.protocol_family
                  << ",waveform=" << report.sorted.waveform
                  << ",decode_path=" << report.sorted.decode_path
                  << ",priority=" << report.sorted.priority
                  << ",sorter=" << report.sorted.sorter_name
                  << ",confidence=" << report.sorted.confidence
                  << ",public_standard=" << (report.sorted.public_standard ? 1 : 0)
                  << ",emitter_id=" << report.emitter.emitter_id
                  << ",emitter_confidence=" << report.emitter.confidence
                  << "\n";
    }

    for (const auto& bucket_entry : parity_bucket_counts) {
        std::cout << "SORT_BUCKET_SUMMARY"
                  << ",bucket=" << bucket_entry.first
                  << ",count=" << bucket_entry.second
                  << "\n";
    }
    for (const auto& group_entry : parity_group_counts) {
        std::cout << "SORT_GROUP_SUMMARY"
                  << ",group_key=" << group_entry.first
                  << ",count=" << group_entry.second
                  << "\n";
    }
}

void print_scan_report(
    const std::vector<vsat::SpectrumFrame>& frames,
    const vsat::AnalyzerPipeline& pipeline,
    bool parity_report) {
    std::vector<vsat::FrameTargetReports> frame_reports;
    frame_reports.reserve(frames.size());

    for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
        frame_reports.push_back(
            vsat::FrameTargetReports{
                frame_index,
                frames[frame_index].timestamp_s,
                pipeline.analyze(frames[frame_index])});
    }

    const vsat::ScanMergeResult merged = vsat::merge_scan_detections(frame_reports);
    std::size_t detected_frames = 0;
    for (const auto& frame : merged.merged_frames) {
        if (!frame.reports.empty()) {
            ++detected_frames;
        }
    }

    if (parity_report) {
        for (const auto& frame : merged.merged_frames) {
            if (frame.reports.empty()) {
                continue;
            }

            for (std::size_t target_index = 0; target_index < frame.reports.size(); ++target_index) {
                const auto& report = frame.reports[target_index];
                std::cout << "FRAME_TARGET"
                          << ",frame=" << (frame.frame_index + 1)
                          << ",timestamp_s=" << std::fixed << std::setprecision(6) << frame.timestamp_s
                          << ",target=" << (target_index + 1)
                          << ",center_mhz=" << std::setprecision(2) << report.parameters.center_frequency_hz / 1.0e6
                          << ",bandwidth_mhz=" << report.parameters.bandwidth_hz / 1.0e6
                          << ",symbol_rate_msps=" << report.parameters.symbol_rate_bps / 1.0e6
                          << ",snr_db=" << report.parameters.snr_db
                          << ",mod=" << vsat::to_string(report.classification.type)
                          << "\n";
            }
        }

        for (const auto& track : merged.tracks) {
            std::cout << "TRACK_TARGET"
                      << ",track=" << track.track_id
                      << ",start_frame=" << (track.start_frame_index + 1)
                      << ",end_frame=" << (track.end_frame_index + 1)
                      << ",start_s=" << std::fixed << std::setprecision(6) << track.start_time_s
                      << ",end_s=" << track.end_time_s
                      << ",hits=" << track.hit_count
                      << ",center_mhz=" << std::setprecision(2) << track.parameters.center_frequency_hz / 1.0e6
                      << ",bandwidth_mhz=" << track.parameters.bandwidth_hz / 1.0e6
                      << ",avg_snr_db=" << track.average_snr_db
                      << ",mod=" << vsat::to_string(track.modulation_type)
                      << "\n";
        }

        std::cout << "FRAME_SUMMARY"
                  << ",frames_analyzed=" << frames.size()
                  << ",frames_with_targets=" << detected_frames
                  << ",tracks=" << merged.tracks.size()
                  << "\n";
        return;
    }

    std::cout << "Analyzed frames: " << frames.size() << "\n";
    for (const auto& frame : merged.merged_frames) {
        if (frame.reports.empty()) {
            continue;
        }

        std::cout << "Frame #" << (frame.frame_index + 1)
                  << " @ " << std::fixed << std::setprecision(6) << frame.timestamp_s
                  << " s, merged_targets=" << frame.reports.size() << "\n";
        print_report(frame.reports);
    }
    std::cout << "Frames with targets: " << detected_frames << "\n";
    std::cout << "Merged tracks: " << merged.tracks.size() << "\n";
    for (const auto& track : merged.tracks) {
        std::cout << "Track #" << track.track_id
                  << " [" << (track.start_frame_index + 1) << "-" << (track.end_frame_index + 1) << "]"
                  << " center=" << std::fixed << std::setprecision(2) << track.parameters.center_frequency_hz / 1.0e6
                  << " MHz"
                  << ", bandwidth=" << track.parameters.bandwidth_hz / 1.0e6 << " MHz"
                  << ", avg_snr=" << track.average_snr_db << " dB"
                  << ", mod=" << vsat::to_string(track.modulation_type)
                  << ", hits=" << track.hit_count
                  << "\n";
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    CommandLineOptions options;
    if (!parse_arguments(argc, argv, options)) {
        print_usage();
        return argc > 1 ? 1 : 0;
    }
    if (options.show_help) {
        print_usage();
        return 0;
    }

    try {
        vsat::AnalyzerPipeline pipeline;
        if (options.use_iq_file) {
            const vsat::IQFileLoadConfig config{
                options.iq_file_path,
                options.sample_rate_hz,
                options.center_frequency_hz,
                options.samples_per_symbol,
                0};
            const vsat::IQSlice slice = options.iq_file_is_int16
                                            ? vsat::load_iq_i16le_file(config)
                                            : vsat::load_iq_f32le_file(config);
            const vsat::SpectrumBuildConfig build_config{
                options.fft_size,
                options.frame_hop_samples,
                options.max_hold};
            if (options.scan_report) {
                const std::vector<vsat::SpectrumFrame> frames =
                    vsat::build_spectrum_frames_from_iq(slice, build_config);
                print_scan_report(frames, pipeline, options.parity_report);
                return frames.empty() ? 1 : 0;
            }

            const vsat::SpectrumFrame frame = vsat::build_spectrum_frame_from_iq(slice, build_config);
            const std::vector<vsat::TargetReport> reports = pipeline.analyze(frame);

            if (options.parity_report) {
                print_parity_report(reports);
            } else {
                print_report(reports);
            }
            return reports.empty() ? 1 : 0;
        }

        const vsat::SyntheticSpectrumConfig config = default_demo_config();
        const vsat::SpectrumFrame frame = vsat::generate_synthetic_spectrum(config);
        const std::vector<vsat::TargetReport> reports = pipeline.analyze(frame);

        if (options.parity_report) {
            print_parity_report(reports);
        } else {
            print_report(reports);
        }
        return reports.empty() ? 1 : 0;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << "\n";
        return 1;
    }
}
