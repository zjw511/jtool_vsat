#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vsat {

enum class ModulationType {
    Unknown,
    BPSK,
    QPSK,
    PSK8,
    APSK16,
    APSK32,
    QAM16,
    QAM64
};

enum class ProtocolFamily {
    Unknown,
    GenericSatcom,
    DVBS,
    DVBS2,
    DVBS2X,
    CCSDS,
    TTandC,
    BroadbandVSAT,
    OFDMBroadband,
    NavigationSpreadSpectrum,
    AnalogTransponder
};

enum class WaveformCandidateType {
    Unknown,
    OQPSK,
    PiBy4QPSK,
    GMSK,
    OFDM
};

enum class DecodePathType {
    Unknown,
    AISGMSK,
    COSPASSARSATBurst,
    DVBS2BasebandFrame,
    CCSDSTransferFrame,
    TTandCBurst,
    PluginPayloadHandoff,
    OFDMBroadbandGrid,
    NavigationSpreadAcquisition,
    AnalogNarrowbandMonitor
};

enum class FrameSyncStrategyType {
    Unknown,
    BurstPreambleCorrelation,
    ASMCorrelation,
    BBHeaderSearch,
    ProtocolHandoffWindow,
    CyclicPrefixCorrelation,
    NoncoherentBurstEnergy,
    CodePhaseSearch,
    CarrierToneSearch
};

enum class SortBucketType {
    Unknown,
    DeepDecoded,
    ParsedFrame,
    FrameSynchronized,
    ProtocolMatched,
    CatalogMatched,
    CarrierOnly
};

struct IQSlice {
    std::vector<std::complex<float>> samples;
    double sample_rate_hz = 0.0;
    double center_frequency_hz = 0.0;
    ModulationType modulation_hint = ModulationType::Unknown;
    std::size_t samples_per_symbol = 1;
};

struct SpectrumFrame {
    std::vector<float> power_db;
    double sample_rate_hz = 0.0;
    double center_frequency_hz = 0.0;
    double timestamp_s = 0.0;
    std::vector<IQSlice> iq_slices;
};

struct DetectionRegion {
    std::size_t start_bin = 0;
    std::size_t end_bin = 0;
    double freq_start_hz = 0.0;
    double freq_end_hz = 0.0;
    double center_frequency_hz = 0.0;
    double bandwidth_hz = 0.0;
    double peak_power_db = 0.0;
    double confidence = 0.0;
};

struct ParameterEstimate {
    double center_frequency_hz = 0.0;
    double bandwidth_hz = 0.0;
    double symbol_rate_bps = 0.0;
    double snr_db = 0.0;
    double confidence = 0.0;
};

struct ClassificationResult {
    ModulationType type = ModulationType::Unknown;
    double confidence = 0.0;
    std::string rationale;
};

struct ModulationFeatures {
    double peak_to_mean_db = 0.0;
    double plateau_ratio = 0.0;
    double edge_drop_db = 0.0;
    double ripple_std_db = 0.0;
    double symmetry_error_db = 0.0;
};

struct ConstellationFeatures {
    bool has_iq = false;
    double amplitude_std = 0.0;
    double amplitude_mean = 0.0;
    double phase_dispersion = 0.0;
    int amplitude_peak_count = 0;
    int frequency_order_hint = 0;
    double frequency_offset_hz = 0.0;
    double frequency_coherence = 0.0;
    int timing_phase = 0;
    int phase_order_hint = 0;
    double phase_rotation_rad = 0.0;
    double timing_metric = 0.0;
    int phase_bin_count = 0;
    int radial_bin_count = 0;
    double mse_bpsk = 0.0;
    double mse_qpsk = 0.0;
    double mse_8psk = 0.0;
    double mse_16apsk = 0.0;
    double mse_32apsk = 0.0;
    double mse_16qam = 0.0;
    double mse_64qam = 0.0;
};

struct SynchronizedIQ {
    bool valid = false;
    std::vector<std::complex<float>> symbols;
    double sample_rate_hz = 0.0;
    double center_frequency_hz = 0.0;
    int frequency_order_hint = 0;
    double frequency_offset_hz = 0.0;
    double frequency_coherence = 0.0;
    int timing_phase = 0;
    int phase_order_hint = 0;
    double phase_rotation_rad = 0.0;
    double timing_metric = 0.0;
};

struct DemodulationRun {
    std::size_t start_symbol = 0;
    std::size_t end_symbol = 0;
    std::size_t symbol_count = 0;
    std::vector<int> hard_bits;
    std::vector<float> soft_bit_metrics;
    double mean_symbol_error = 0.0;
    double mean_decision_margin = 0.0;
    double mean_symbol_confidence = 0.0;
    double mean_bit_confidence = 0.0;
};

struct FrameSyncCandidateView {
    int run_index = -1;
    std::size_t start_symbol = 0;
    std::size_t end_symbol = 0;
    std::size_t symbol_count = 0;
    std::size_t screened_bit_start = 0;
    std::size_t screened_bit_end = 0;
    std::size_t screened_soft_bit_start = 0;
    std::size_t screened_soft_bit_end = 0;
    double candidate_score = 0.0;
    double mean_symbol_confidence = 0.0;
    double mean_bit_confidence = 0.0;
};

struct DemodulationResult {
    bool success = false;
    std::vector<int> hard_bits;
    std::vector<int> screened_hard_bits;
    std::vector<float> soft_bit_metrics;
    std::vector<float> screened_soft_bit_metrics;
    std::vector<int> symbol_indices;
    std::vector<int> accepted_symbol_mask;
    std::vector<float> symbol_confidences;
    std::vector<DemodulationRun> accepted_runs;
    std::vector<FrameSyncCandidateView> frame_sync_candidates;
    int bits_per_symbol = 0;
    std::size_t decided_symbols = 0;
    std::size_t accepted_symbols = 0;
    std::size_t rejected_symbols = 0;
    std::size_t accepted_run_count = 0;
    std::size_t longest_accepted_run_symbols = 0;
    std::size_t longest_accepted_run_bits = 0;
    int recommended_run_index = -1;
    std::size_t frame_sync_candidate_count = 0;
    int recommended_frame_sync_candidate_index = -1;
    double mean_symbol_error = 0.0;
    double mean_decision_margin = 0.0;
    double evm_rms = 0.0;
    double estimated_ser = 1.0;
    double estimated_ber = 1.0;
    double mean_bit_confidence = 0.0;
    double mean_symbol_confidence = 0.0;
    double accepted_symbol_ratio = 0.0;
    double quality_score = 0.0;
    bool reliable = false;
    std::string quality_gate_reason;
    std::string note;
};

struct ProtocolField {
    std::string name;
    std::string value;
    double confidence = 0.0;
};

struct ProtocolFrameHandoff {
    bool valid = false;
    int candidate_index = -1;
    int run_index = -1;
    ModulationType modulation_type = ModulationType::Unknown;
    double center_frequency_hz = 0.0;
    double symbol_rate_bps = 0.0;
    double snr_db = 0.0;
    double candidate_score = 0.0;
    double quality_score = 0.0;
    double mean_symbol_confidence = 0.0;
    double mean_bit_confidence = 0.0;
    bool demod_reliable = false;
    std::size_t start_symbol = 0;
    std::size_t end_symbol = 0;
    std::size_t symbol_count = 0;
    std::size_t bit_count = 0;
    std::size_t preferred_sync_search_start_bit = 0;
    std::size_t preferred_sync_search_end_bit = 0;
    std::size_t preferred_payload_target_bits = 0;
    bool prefer_long_fragment = false;
    std::string handoff_profile;
    std::vector<int> hard_bits;
    std::vector<float> soft_bit_metrics;
};

struct SignalCatalogMatch {
    std::string system_name;
    std::string band_name;
    ProtocolFamily family_hint = ProtocolFamily::Unknown;
    double downlink_start_hz = 0.0;
    double downlink_end_hz = 0.0;
    double confidence = 0.0;
    std::string modulation_hint;
    std::string polarization;
    std::string application;
    std::string notes;
};

struct WaveformCandidate {
    WaveformCandidateType type = WaveformCandidateType::Unknown;
    double confidence = 0.0;
    std::string rationale;
};

struct DecodePlan {
    DecodePathType path = DecodePathType::Unknown;
    FrameSyncStrategyType frame_sync_strategy = FrameSyncStrategyType::Unknown;
    double confidence = 0.0;
    double target_symbol_rate_bps = 0.0;
    std::size_t minimum_payload_bits = 0;
    bool requires_burst_detection = false;
    bool requires_noncoherent_discriminator = false;
    bool requires_ofdm_grid_estimation = false;
    std::string sync_hint;
    std::string rationale;
};

struct FrameSyncMatch {
    DecodePathType decode_path = DecodePathType::Unknown;
    FrameSyncStrategyType frame_sync_strategy = FrameSyncStrategyType::Unknown;
    bool success = false;
    double confidence = 0.0;
    std::size_t bit_offset = 0;
    std::size_t sample_offset = 0;
    std::size_t matched_bits = 0;
    std::size_t estimated_frame_length_bits = 0;
    std::size_t estimated_symbol_span_samples = 0;
    int bit_errors = 0;
    std::string pattern_name;
    std::string note;
    std::size_t payload_bit_offset = 0;
    std::size_t payload_bit_length = 0;
    bool header_crc_valid = false;
    double payload_coverage = 0.0;
    std::string handoff_profile;
};

struct FrameSyncResult {
    bool ready_for_decode = false;
    std::vector<FrameSyncMatch> matches;
    int recommended_match_index = -1;
    std::string note;
};

struct FrameParseResult {
    bool success = false;
    DecodePathType path = DecodePathType::Unknown;
    FrameSyncStrategyType frame_sync_strategy = FrameSyncStrategyType::Unknown;
    std::size_t payload_bit_offset = 0;
    std::size_t payload_bit_length = 0;
    std::size_t payload_sample_offset = 0;
    std::vector<ProtocolField> fields;
    std::string note;
};

struct SortedSignalResult {
    bool success = false;
    SortBucketType bucket = SortBucketType::Unknown;
    int priority = 0;
    bool public_standard = false;
    std::string sorter_name;
    std::string parse_stage;
    std::string primary_label;
    std::string signal_system;
    std::string protocol_family;
    std::string waveform;
    std::string decode_path;
    double confidence = 0.0;
    std::string note;
};

struct FinalDecodeResult {
    bool success = false;
    bool terminal = false;
    bool plugin_backed = false;
    std::string stage;
    std::string result_type;
    std::string primary_label;
    std::string contract;
    std::string route_key;
    double confidence = 0.0;
    std::vector<ProtocolField> fields;
    std::string note;
};

struct ProtocolParseResult {
    bool success = false;
    ProtocolFamily family = ProtocolFamily::Unknown;
    std::string protocol_name;
    std::string parser_name;
    double confidence = 0.0;
    ProtocolFrameHandoff handoff;
    std::vector<SignalCatalogMatch> signal_matches;
    int recommended_signal_match_index = -1;
    std::vector<WaveformCandidate> waveform_candidates;
    int recommended_waveform_candidate_index = -1;
    std::vector<DecodePlan> decode_plans;
    int recommended_decode_plan_index = -1;
    std::vector<ProtocolField> summary_fields;
    std::vector<ProtocolField> parsed_fields;
    std::string note;
};

struct EmitterIdentity {
    std::string emitter_id;
    double confidence = 0.0;
};

struct TargetReport {
    DetectionRegion detection;
    ParameterEstimate parameters;
    ModulationFeatures modulation_features;
    ConstellationFeatures constellation_features;
    IQSlice iq_capture;
    ClassificationResult classification;
    DemodulationResult demodulation;
    EmitterIdentity emitter;
    ProtocolParseResult protocol;
    FrameSyncResult frame_sync;
    FrameParseResult frame_parse;
    SortedSignalResult sorted;
    FinalDecodeResult final_decode;
};

inline double bin_width_hz(const SpectrumFrame& frame) {
    if (frame.power_db.empty()) {
        return 0.0;
    }
    return frame.sample_rate_hz / static_cast<double>(frame.power_db.size());
}

inline double bin_center_frequency_hz(const SpectrumFrame& frame, std::size_t bin_index) {
    const double bin_width = bin_width_hz(frame);
    const double start_frequency = frame.center_frequency_hz - (frame.sample_rate_hz * 0.5);
    return start_frequency + (static_cast<double>(bin_index) + 0.5) * bin_width;
}

inline const char* to_string(ModulationType type) {
    switch (type) {
    case ModulationType::BPSK:
        return "BPSK";
    case ModulationType::QPSK:
        return "QPSK";
    case ModulationType::PSK8:
        return "8PSK";
    case ModulationType::APSK16:
        return "16APSK";
    case ModulationType::APSK32:
        return "32APSK";
    case ModulationType::QAM16:
        return "16QAM";
    case ModulationType::QAM64:
        return "64QAM";
    default:
        return "Unknown";
    }
}

inline const char* to_string(ProtocolFamily family) {
    switch (family) {
    case ProtocolFamily::GenericSatcom:
        return "GenericSatcom";
    case ProtocolFamily::DVBS:
        return "DVB-S";
    case ProtocolFamily::DVBS2:
        return "DVB-S2";
    case ProtocolFamily::DVBS2X:
        return "DVB-S2X";
    case ProtocolFamily::CCSDS:
        return "CCSDS";
    case ProtocolFamily::TTandC:
        return "TT&C";
    case ProtocolFamily::BroadbandVSAT:
        return "BroadbandVSAT";
    case ProtocolFamily::OFDMBroadband:
        return "OFDMBroadband";
    case ProtocolFamily::NavigationSpreadSpectrum:
        return "NavigationSpreadSpectrum";
    case ProtocolFamily::AnalogTransponder:
        return "AnalogTransponder";
    default:
        return "Unknown";
    }
}

inline const char* to_string(WaveformCandidateType type) {
    switch (type) {
    case WaveformCandidateType::OQPSK:
        return "OQPSK";
    case WaveformCandidateType::PiBy4QPSK:
        return "pi/4-QPSK";
    case WaveformCandidateType::GMSK:
        return "GMSK";
    case WaveformCandidateType::OFDM:
        return "OFDM";
    default:
        return "Unknown";
    }
}

inline const char* to_string(DecodePathType type) {
    switch (type) {
    case DecodePathType::AISGMSK:
        return "AIS_GMSK";
    case DecodePathType::COSPASSARSATBurst:
        return "COSPAS_SARSAT_Burst";
    case DecodePathType::DVBS2BasebandFrame:
        return "DVB_S2_BasebandFrame";
    case DecodePathType::CCSDSTransferFrame:
        return "CCSDS_TransferFrame";
    case DecodePathType::TTandCBurst:
        return "TTandC_Burst";
    case DecodePathType::PluginPayloadHandoff:
        return "Plugin_PayloadHandoff";
    case DecodePathType::OFDMBroadbandGrid:
        return "OFDM_BroadbandGrid";
    case DecodePathType::NavigationSpreadAcquisition:
        return "Navigation_SpreadAcquisition";
    case DecodePathType::AnalogNarrowbandMonitor:
        return "Analog_NarrowbandMonitor";
    default:
        return "Unknown";
    }
}

inline const char* to_string(FrameSyncStrategyType type) {
    switch (type) {
    case FrameSyncStrategyType::BurstPreambleCorrelation:
        return "BurstPreambleCorrelation";
    case FrameSyncStrategyType::ASMCorrelation:
        return "ASMCorrelation";
    case FrameSyncStrategyType::BBHeaderSearch:
        return "BBHeaderSearch";
    case FrameSyncStrategyType::ProtocolHandoffWindow:
        return "ProtocolHandoffWindow";
    case FrameSyncStrategyType::CyclicPrefixCorrelation:
        return "CyclicPrefixCorrelation";
    case FrameSyncStrategyType::NoncoherentBurstEnergy:
        return "NoncoherentBurstEnergy";
    case FrameSyncStrategyType::CodePhaseSearch:
        return "CodePhaseSearch";
    case FrameSyncStrategyType::CarrierToneSearch:
        return "CarrierToneSearch";
    default:
        return "Unknown";
    }
}

inline const char* to_string(SortBucketType type) {
    switch (type) {
    case SortBucketType::DeepDecoded:
        return "DeepDecoded";
    case SortBucketType::ParsedFrame:
        return "ParsedFrame";
    case SortBucketType::FrameSynchronized:
        return "FrameSynchronized";
    case SortBucketType::ProtocolMatched:
        return "ProtocolMatched";
    case SortBucketType::CatalogMatched:
        return "CatalogMatched";
    case SortBucketType::CarrierOnly:
        return "CarrierOnly";
    default:
        return "Unknown";
    }
}

}  // namespace vsat
