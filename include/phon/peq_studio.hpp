/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/phon_gatt.hpp"
#include "phon/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

inline constexpr uint8_t kPeqStudioMaxBands = PHON_PEQ_MAX_BANDS;
inline constexpr uint8_t kPeqStudioMaxLayers = 16;
inline constexpr float kPeqMinFreqHz = 5.0f;
inline constexpr float kPeqMaxFreqHz = 48000.0f;
inline constexpr float kPeqMinQ = 0.05f;
inline constexpr float kPeqMaxQ = 40.0f;
inline constexpr float kPeqMinGainDb = -40.0f;
inline constexpr float kPeqMaxGainDb = 40.0f;
inline constexpr float kPeqMinPreampDb = -36.0f;
inline constexpr float kPeqMaxPreampDb = 18.0f;

// ============================================================================
// AutoEQ Parser & Budget Fitter (ParametricEQ .txt & JSON / Squiglink)
// ============================================================================

enum class AutoEqFormat : uint8_t {
    Unknown = 0,
    ParametricTxt = 1,
    Json = 2,
};

struct AutoEqPreset {
    std::string name;
    AutoEqFormat format = AutoEqFormat::Unknown;
    bool has_preamp = false;
    float preamp_db = 0.0f;
    float recommended_preamp_db = 0.0f;
    std::vector<PhonPeqBand> bands;
    uint32_t original_band_count = 0;
    uint32_t dropped_band_count = 0;
    bool truncated_to_limit = false;
    std::vector<std::string> warnings;
};

// Auto-detects ParametricEQ .txt vs JSON / Squiglink and fits into <= max_sections (1..64).
[[nodiscard]] Result<AutoEqPreset> parse_autoeq_preset(
    std::string_view text,
    uint8_t max_sections = kPeqStudioMaxBands);

[[nodiscard]] Result<AutoEqPreset> parse_autoeq_parametric_txt(
    std::string_view text,
    uint8_t max_sections = kPeqStudioMaxBands);

[[nodiscard]] Result<AutoEqPreset> parse_autoeq_json(
    std::string_view json_text,
    uint8_t max_sections = kPeqStudioMaxBands);

// Fits an arbitrary list of PEQ bands into <= max_sections by dropping disabled/neutral
// bands first, then retaining the highest-impact sections while preserving original order.
[[nodiscard]] std::vector<PhonPeqBand> fit_peq_bands_to_limit(
    std::span<const PhonPeqBand> bands,
    uint8_t max_sections = kPeqStudioMaxBands,
    uint32_t* out_dropped = nullptr);

// Validates a single PEQ band against Phon hardware constraints.
[[nodiscard]] Result<void> validate_peq_band(const PhonPeqBand& band);

// ============================================================================
// RBJ Biquad Frequency/Phase Response & Auto-Preamp Evaluator
// ============================================================================

struct PeqResponsePoint {
    float frequency_hz = 0.0f;
    float magnitude_db = 0.0f;
    float phase_deg = 0.0f;
};

[[nodiscard]] std::vector<float> make_log_frequency_grid(
    size_t count = 128,
    float min_hz = 20.0f,
    float max_hz = 20000.0f);

[[nodiscard]] PeqResponsePoint evaluate_peq_band_response(
    const PhonPeqBand& band,
    float frequency_hz,
    float sample_rate_hz = 48000.0f) noexcept;

[[nodiscard]] std::vector<PeqResponsePoint> evaluate_peq_response(
    std::span<const PhonPeqBand> bands,
    float preamp_db,
    std::span<const float> frequencies_hz,
    float sample_rate_hz = 48000.0f);

// Scans a dense log grid + all active band center frequencies and returns
// clamp(-max_positive_peak_db, -36.0f, 0.0f) to prevent digital clipping.
[[nodiscard]] float compute_auto_preamp_db(
    std::span<const PhonPeqBand> bands,
    float sample_rate_hz = 48000.0f) noexcept;

// ============================================================================
// 64-Band Pro PEQ Studio Layer Model (Shared <=64 Pool, Live RAM, Save/Revert)
// ============================================================================

enum class PeqLayerKind : uint8_t {
    BasePreset = 0,
    UserCustom = 1,
    AutoEqImport = 2,
    TargetEmulation = 3,
    Psychoacoustic = 4,
};

struct PeqStudioBand {
    uint32_t id = 0;
    uint8_t channel_mask = 3;
    bool enabled = true;
    PhonFilterType type = PhonFilterType::Peaking;
    float frequency_hz = 1000.0f;
    float q = 1.0f;
    float gain_db = 0.0f;
};

struct PeqLayer {
    uint32_t id = 0;
    std::string name;
    PeqLayerKind kind = PeqLayerKind::UserCustom;
    bool enabled = true;
    float preamp_db = 0.0f;
    std::vector<PeqStudioBand> bands;
};

struct PeqSoloTarget {
    uint32_t layer_id = 0;
    uint32_t band_id = 0;
};

struct PeqCompiledPlan {
    std::vector<PhonPeqBand> bands;
    uint8_t active_band_count = 0;
    float preamp_left_db = 0.0f;
    float preamp_right_db = 0.0f;
    bool bypassed = false;
    bool solo_active = false;
};

class PeqStudioSession {
public:
    explicit PeqStudioSession(uint8_t max_hardware_bands = kPeqStudioMaxBands);

    // Layer management
    [[nodiscard]] Result<uint32_t> add_layer(std::string name, PeqLayerKind kind = PeqLayerKind::UserCustom);
    [[nodiscard]] Result<void> remove_layer(uint32_t layer_id);
    [[nodiscard]] Result<void> rename_layer(uint32_t layer_id, std::string name);
    [[nodiscard]] Result<void> set_layer_enabled(uint32_t layer_id, bool enabled);
    [[nodiscard]] Result<void> set_layer_preamp(uint32_t layer_id, float preamp_db);
    [[nodiscard]] const std::vector<PeqLayer>& layers() const noexcept { return live_.layers; }
    [[nodiscard]] const PeqLayer* find_layer(uint32_t layer_id) const noexcept;

    // Band management (strictly enforces shared <= max_hardware_bands budget)
    [[nodiscard]] Result<uint32_t> add_band(uint32_t layer_id, const PhonPeqBand& band);
    [[nodiscard]] Result<void> update_band(uint32_t layer_id, uint32_t band_id, const PhonPeqBand& band);
    [[nodiscard]] Result<void> remove_band(uint32_t layer_id, uint32_t band_id);

    // Imports a parsed AutoEQ preset into a new layer (or replaces existing layer of same kind),
    // automatically fitting into the remaining hardware section budget so total stays <= max_hardware_bands.
    [[nodiscard]] Result<uint32_t> import_autoeq_layer(
        std::string name,
        const AutoEqPreset& preset,
        PeqLayerKind kind = PeqLayerKind::AutoEqImport,
        bool replace_existing_of_kind = false);

    // Studio controls: Auto-Preamp, Global Bypass, Solo Band
    void set_auto_preamp(bool enabled) noexcept;
    [[nodiscard]] bool auto_preamp_enabled() const noexcept { return live_.auto_preamp_enabled; }
    void set_manual_preamp(float left_db, float right_db) noexcept;
    [[nodiscard]] float manual_preamp_left_db() const noexcept { return live_.manual_preamp_left_db; }
    [[nodiscard]] float manual_preamp_right_db() const noexcept { return live_.manual_preamp_right_db; }
    [[nodiscard]] float auto_preamp_preview_db(float sample_rate_hz = 48000.0f) const noexcept;
    [[nodiscard]] float effective_preamp_left_db(float sample_rate_hz = 48000.0f) const noexcept;
    [[nodiscard]] float effective_preamp_right_db(float sample_rate_hz = 48000.0f) const noexcept;

    void set_global_bypass(bool bypass) noexcept;
    [[nodiscard]] bool global_bypass() const noexcept { return live_.global_bypass; }

    [[nodiscard]] Result<void> set_solo_band(uint32_t layer_id, uint32_t band_id);
    void clear_solo() noexcept { solo_target_.reset(); }
    [[nodiscard]] std::optional<PeqSoloTarget> solo_target() const noexcept { return solo_target_; }

    // Budget accounting
    [[nodiscard]] uint8_t max_hardware_bands() const noexcept { return max_hardware_bands_; }
    [[nodiscard]] uint8_t total_allocated_bands() const noexcept;
    [[nodiscard]] uint8_t active_band_count() const noexcept;
    [[nodiscard]] uint8_t remaining_band_budget() const noexcept;

    // Live RAM vs Saved Flash state tracking
    [[nodiscard]] bool is_dirty() const noexcept { return dirty_; }
    void mark_saved_to_flash();
    void revert_to_saved();

    // Compilation, curve preview, and live RAM apply to PhonGattClient
    [[nodiscard]] PeqCompiledPlan compile(float sample_rate_hz = 48000.0f) const;
    [[nodiscard]] std::vector<PeqResponsePoint> evaluate_response(
        std::span<const float> frequencies_hz,
        float sample_rate_hz = 48000.0f) const;

    // Builds a minimal diff PhonPeqDeltaRequest containing ONLY bands changed since last push
    [[nodiscard]] PhonPeqDeltaRequest build_delta_request(float sample_rate_hz = 48000.0f,
                                                            bool force_full = false) const;

    // Fast single-packet live RAM apply via 0x14 (falls back to 0x10..0x12 if unsupported)
    [[nodiscard]] Result<uint32_t> apply_live_to_phon(
        PhonGattClient& client,
        uint32_t sample_rate_hz = 0,
        uint32_t timeout_ms = 3000);

    // Non-blocking Latest-Wins Conflated live RAM apply via 0x14 (zero drag queue!)
    void apply_live_conflated(PhonGattClient& client,
                              float sample_rate_hz = 48000.0f,
                              uint32_t timeout_ms = 2000);

    // Hardware Save to Flash / Revert / Reset Flat via 0x14
    [[nodiscard]] Result<PhonPeqStudioAck> save_to_flash_phon(
        PhonGattClient& client, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeqStudioAck> revert_on_phon(
        PhonGattClient& client, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeqStudioAck> reset_flat_on_phon(
        PhonGattClient& client, uint32_t timeout_ms = 3000);

private:
    struct Snapshot {
        std::vector<PeqLayer> layers;
        bool auto_preamp_enabled = true;
        float manual_preamp_left_db = 0.0f;
        float manual_preamp_right_db = 0.0f;
        bool global_bypass = false;
    };

    PeqLayer* find_layer_mut(uint32_t layer_id) noexcept;
    [[nodiscard]] std::vector<PhonPeqBand> collect_effective_active_bands() const;
    void record_pushed_plan(const PeqCompiledPlan& plan);

    uint8_t max_hardware_bands_ = kPeqStudioMaxBands;
    uint32_t next_layer_id_ = 1;
    uint32_t next_band_id_ = 1;
    Snapshot live_{};
    Snapshot saved_{};
    std::optional<PeqSoloTarget> solo_target_;
    bool dirty_ = false;
    uint8_t last_pushed_hw_slots_ = 0;
    bool has_last_pushed_ = false;
    std::array<PhonPeqBand, kPeqStudioMaxBands> last_pushed_bands_{};
};

// ============================================================================
// Psychoacoustics Model Helpers (types defined in phon_gatt.hpp)
// ============================================================================

[[nodiscard]] PsychoacousticsConfig default_psychoacoustics_config() noexcept;
[[nodiscard]] Result<void> validate_psychoacoustics_config(const PsychoacousticsConfig& config);
void apply_bs2b_preset(SpatialCrossfeedConfig& spatial, Bs2bPreset preset) noexcept;

// Generates 2 smooth ISO 226-inspired shelf sections (bass + treble compensation)
// for Fletcher-Munson curve preview or PEQ overlay injection.
[[nodiscard]] std::vector<PhonPeqBand> synthesize_fletcher_munson_bands(
    const FletcherMunsonConfig& config);

// ============================================================================
// Short Partitioned Stereo Convolver IR Parser & Normalizer (.wav / .irs, C4)
// ============================================================================

inline constexpr uint16_t kConvolverMaxTaps = 1024u;
inline constexpr uint32_t kConvolverTargetRateHz = 48000u;

struct ImpulseResponse {
    uint8_t channels = 1;            // 1 = mono, 2 = stereo
    uint16_t taps = 0;               // 1..1024
    uint32_t sample_rate_hz = kConvolverTargetRateHz;
    uint32_t source_sample_rate_hz = 0;
    uint32_t source_taps = 0;
    bool resampled = false;
    bool truncated = false;
    bool normalized = false;
    float peak_linear = 0.0f;
    std::vector<int16_t> pcm_i16;    // interleaved L[,R] length = taps * channels
    std::vector<float> samples_f32;  // interleaved normalized [-1..+1]
    uint16_t pcm_crc16_xmodem = 0;   // CRC16-XMODEM over little-endian pcm_i16 bytes
};

// Parses RIFF/WAVE (.wav / Viper4Android .irs: 8/16/24/32-bit PCM, 32/64-bit IEEE float,
// WAVE_FORMAT_EXTENSIBLE), resamples to target_sample_rate_hz (default 48 kHz),
// trims/fades to <= max_taps (default 1024), and normalizes L2/peak for safe convolution.
[[nodiscard]] Result<ImpulseResponse> parse_impulse_response_wav(
    std::span<const uint8_t> wav_or_irs_bytes,
    uint16_t max_taps = kConvolverMaxTaps,
    uint32_t target_sample_rate_hz = kConvolverTargetRateHz,
    bool normalize = true);

// Encodes an ImpulseResponse's pcm_i16 into little-endian wire bytes ready for GATT 0x16 upload.
[[nodiscard]] std::vector<uint8_t> encode_impulse_response_pcm_le16(const ImpulseResponse& ir);

} // namespace phon

#endif // __cplusplus
