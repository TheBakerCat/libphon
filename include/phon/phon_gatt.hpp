/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "phon/transport.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

enum class PhonAudioMode : uint8_t { ClassicLdac, ClassicAacSbc, LeUnicast, Auracast };
enum class PhonAncMode : uint8_t { Off, On, Transparency, Adaptive };
enum class PhonAncDepth : uint8_t { Mild = 1, Moderate = 2, Deep = 3 };
enum class PhonFilterType : uint8_t { Peaking, LowShelf, HighShelf, LowPass, HighPass, Notch, BandPass, AllPass };
enum class PhonAuracastAction : uint8_t { Stop = 0, ScanStart = 1, ScanStop = 2, Join = 3, GetSources = 4 };
enum class PhonOtaPhase : uint8_t {
    Idle = 0,
    VerifyingImage = 1,
    Beginning = 2,
    PreparingOnDevice = 3,
    Transferring = 4,
    Finalizing = 5,
    VerifyingOnDevice = 6,
    Succeeded = 7,
    Failed = 8,
};

struct PhonBeaconFlags {
    static constexpr uint8_t ConnectableReady = PHON_BEACON_FLAG_CONNECTABLE;
    static constexpr uint8_t OtaTentativePending = PHON_BEACON_FLAG_TENTATIVE;
    static constexpr uint8_t Charging = PHON_BEACON_FLAG_CHARGING;
    static constexpr uint8_t TwsDualBattery = PHON_BEACON_FLAG_TWS_DUAL_BAT;
};

struct PhonBeaconInfo {
    uint8_t beacon_version = 1;
    uint16_t model_id = static_cast<uint16_t>(ModelId::Generic);
    std::optional<ModelId> matched_model;
    uint8_t proto_version = 1;
    uint8_t beacon_flags = 0;
    std::optional<uint8_t> battery_percent;
    uint16_t feature_hint_lo16 = 0;
    uint8_t reserved = 0;
    bool has_service_uuid = false;
    bool has_manufacturer_beacon = false;
    FirmwareFlavor flavor = FirmwareFlavor::Phon;

    [[nodiscard]] bool is_connectable_ready() const noexcept {
        return has_manufacturer_beacon ? ((beacon_flags & PhonBeaconFlags::ConnectableReady) != 0) : has_service_uuid;
    }
    [[nodiscard]] bool is_ota_tentative_pending() const noexcept {
        return (beacon_flags & PhonBeaconFlags::OtaTentativePending) != 0;
    }
    [[nodiscard]] bool is_charging() const noexcept {
        return (beacon_flags & PhonBeaconFlags::Charging) != 0;
    }
    [[nodiscard]] bool is_tws_dual_battery() const noexcept {
        return (beacon_flags & PhonBeaconFlags::TwsDualBattery) != 0;
    }
};

struct PhonCodecMask {
    static constexpr uint8_t Sbc = PHON_CODEC_MASK_SBC;
    static constexpr uint8_t Aac = PHON_CODEC_MASK_AAC;
    static constexpr uint8_t Ldac = PHON_CODEC_MASK_LDAC;
    static constexpr uint8_t Lc3Cis = PHON_CODEC_MASK_LC3_CIS;
    static constexpr uint8_t Lc3Bis = PHON_CODEC_MASK_LC3_BIS;
    static constexpr uint8_t HfpMsbc = PHON_CODEC_MASK_HFP_MSBC;
    static constexpr uint8_t UacPcm = PHON_CODEC_MASK_UAC_PCM;
};

struct PhonFeatureFlags {
    uint64_t raw = 0;

    static constexpr uint64_t SingleBattery = PHON_CAP_FEAT_SINGLE_BATTERY;
    static constexpr uint64_t TwsBattery = PHON_CAP_FEAT_TWS_BATTERY;
    static constexpr uint64_t AncFixed = PHON_CAP_FEAT_ANC_FIXED;
    static constexpr uint64_t AncTransparency = PHON_CAP_FEAT_ANC_TRANSPARENCY;
    static constexpr uint64_t AncAdaptive = PHON_CAP_FEAT_ANC_ADAPTIVE;
    static constexpr uint64_t AncDepth = PHON_CAP_FEAT_ANC_DEPTH;
    static constexpr uint64_t AncWindCancel = PHON_CAP_FEAT_ANC_WIND_CANCEL;
    static constexpr uint64_t HwPeq = PHON_CAP_FEAT_HW_PEQ;
    static constexpr uint64_t IndependentLrPeq = PHON_CAP_FEAT_INDEPENDENT_LR_PEQ;
    static constexpr uint64_t FactoryCurveToggle = PHON_CAP_FEAT_FACTORY_CURVE_TOGGLE;
    static constexpr uint64_t AudioModeSwitch = PHON_CAP_FEAT_AUDIO_MODE_SWITCH;
    static constexpr uint64_t LeAudioUnicast = PHON_CAP_FEAT_LE_AUDIO_UNICAST;
    static constexpr uint64_t AuracastSink = PHON_CAP_FEAT_AURACAST_SINK;
    static constexpr uint64_t ImuGestures = PHON_CAP_FEAT_IMU_GESTURES;
    static constexpr uint64_t WearDetection = PHON_CAP_FEAT_WEAR_DETECTION;
    static constexpr uint64_t SmartSleepP11 = PHON_CAP_FEAT_SMART_SLEEP_P11;
    static constexpr uint64_t CustomCues = PHON_CAP_FEAT_CUSTOM_CUES;
    static constexpr uint64_t SignedDualbankOta = PHON_CAP_FEAT_SIGNED_DUALBANK_OTA;
    static constexpr uint64_t CrashDumpRead = PHON_CAP_FEAT_CRASH_DUMP_READ;
    static constexpr uint64_t MaskromDfuReboot = PHON_CAP_FEAT_MASKROM_DFU_REBOOT;
    static constexpr uint64_t QuietRoomAnc = PHON_CAP_FEAT_QUIET_ROOM_ANC;
    static constexpr uint64_t HoodMode = PHON_CAP_FEAT_HOOD_MODE;
    static constexpr uint64_t FitSealCalib = PHON_CAP_FEAT_FIT_SEAL_CALIB;
    static constexpr uint64_t AntiShockDrc = PHON_CAP_FEAT_ANTI_SHOCK_DRC;
    static constexpr uint64_t HumNotchTracker = PHON_CAP_FEAT_HUM_NOTCH_TRACKER;
    static constexpr uint64_t SpeakToChat = PHON_CAP_FEAT_SPEAK_TO_CHAT;
    static constexpr uint64_t TransparencyProfiles = PHON_CAP_FEAT_TRANSPARENCY_PROFILES;
    static constexpr uint64_t PeqStudioFastDelta = PHON_CAP_FEAT_PEQ_STUDIO_FAST_DELTA;
    static constexpr uint64_t Psychoacoustics = PHON_CAP_FEAT_PSYCHOACOUSTICS;
    static constexpr uint64_t Convolver48k = PHON_CAP_FEAT_CONVOLVER_48K;
    static constexpr uint64_t TouchPalmAndDualLed = PHON_CAP_FEAT_TOUCH_PALM_DUAL_LED;
    static constexpr uint64_t Multipoint = PHON_CAP_FEAT_MULTIPOINT;
    static constexpr uint64_t FastSwiftPair = PHON_CAP_FEAT_FAST_SWIFT_PAIR;
    static constexpr uint64_t FindMyBeacons = PHON_CAP_FEAT_FIND_MY_BEACONS;
    static constexpr uint64_t DeviceRename = PHON_CAP_FEAT_DEVICE_RENAME;
    static constexpr uint64_t BuildInfo = PHON_CAP_FEAT_BUILD_INFO;
    static constexpr uint64_t BankSwitch = PHON_CAP_FEAT_BANK_SWITCH;
    static constexpr uint64_t DeviceLogs = PHON_CAP_FEAT_DEVICE_LOGS;

    constexpr PhonFeatureFlags() noexcept = default;
    constexpr PhonFeatureFlags(uint64_t value) noexcept : raw(value) {}
    constexpr operator uint64_t() const noexcept { return raw; }
    [[nodiscard]] constexpr bool has(uint64_t flag) const noexcept { return (raw & flag) == flag; }
};

struct PhonCapabilities {
    uint16_t model_id = static_cast<uint16_t>(ModelId::Generic);
    uint8_t hw_rev = 1;
    uint8_t max_peq_bands = 64;
    uint8_t factory_peq_bands = 10;
    uint8_t anc_depth_levels = 3;
    uint8_t supported_codecs_mask = 0;
    uint8_t reserved = 0;
    PhonFeatureFlags feature_flags{};
    bool synthesized_fallback = false;

    [[nodiscard]] constexpr bool has_feature(uint64_t flag) const noexcept {
        return feature_flags.has(flag);
    }
    [[nodiscard]] constexpr bool supports_codec(uint8_t mask) const noexcept {
        return (supported_codecs_mask & mask) == mask;
    }
    [[nodiscard]] DeviceCapabilities to_device_capabilities() const noexcept;
};

struct PhonPeqBand {
    uint8_t index = 0;
    uint8_t channel_mask = 3;
    bool enabled = true;
    PhonFilterType type = PhonFilterType::Peaking;
    float frequency_hz = 1000;
    float q = 1;
    float gain_db = 0;
    uint8_t layer = 1; // 1=User, 2=AutoEQ, 3=Emulation (0 treated as 1=User)
};

struct PhonDeviceState {
    std::array<uint8_t, 3> firmware_version{};
    uint8_t active_bank = 0;
    uint8_t battery_percent = 0;
    uint16_t battery_mv = 0;
    uint8_t charging_flags = 0;
    PhonAudioMode audio_mode = PhonAudioMode::ClassicLdac;
    uint8_t codec = 0;
    uint32_t sample_rate_hz = 0;
    PhonAncMode anc_mode = PhonAncMode::Off;
    PhonAncDepth anc_depth = PhonAncDepth::Deep;
    bool wind_noise_cancel = true;
    uint8_t sleep_tier = 0;
    uint8_t imu_status = 0;
    uint8_t auracast_state = 0;
    uint32_t broadcast_id = 0;
};

struct PhonCueConfig {
    bool enabled = false;
    uint8_t volume_percent = 0;
    uint32_t enabled_mask = 0;
};

struct PhonAuracastStatus {
    uint8_t state = 0;
    uint32_t broadcast_id = 0;
};

struct PhonAuracastSource {
    uint32_t broadcast_id = 0;
    int8_t rssi_dbm = 0;
    bool encrypted = false;
    std::string broadcast_name;
};

struct PhonSleepGestureConfig {
    uint16_t idle_to_standby_sec = 60;
    uint16_t layflat_to_deep_sec = 1800;
    uint8_t wom_threshold_mg = 62;
    uint8_t gestures_mask = 0x0F;
};

enum class PhonQuietRoomMode : uint8_t {
    ManualGeek = 0,
    Deep = 1,
    Balanced = 2,
    QuietRoom = 3,
    Auto = 4,
};

enum class PhonWindMode : uint8_t {
    Off = 0,
    Auto = 1,
    ManualCut = 2,
};

enum class PhonHoodMode : uint8_t {
    Off = 0,
    Auto = 1,
    On = 2,
};

enum class PhonTransProfile : uint8_t {
    Natural = 0,
    VoiceBoost = 1,
    CustomGain = 2,
};

enum class PhonFitCalibAction : uint8_t {
    GetStatus = 0,
    CaptureRef = 1,
    RunCheck = 2,
    SetCompCfg = 3,
    ResetRef = 4,
};

enum class PhonFitState : uint8_t {
    Idle = 0,
    CapturingRef = 1,
    Checking = 2,
    Ready = 3,
    NoisyEnv = 4,
    AncRequired = 5,
    RefMissing = 6,
    Error = 7,
};

struct PhonSmartAncStateFlags {
    static constexpr uint8_t QuietActive = PHON_SMART_ANC_FLAG_QUIET_ACTIVE;
    static constexpr uint8_t WindMitigating = PHON_SMART_ANC_FLAG_WIND_ACTIVE;
    static constexpr uint8_t HoodMitigating = PHON_SMART_ANC_FLAG_HOOD_ACTIVE;
    static constexpr uint8_t HumActive = PHON_SMART_ANC_FLAG_HUM_ACTIVE;
    static constexpr uint8_t SpeakActive = PHON_SMART_ANC_FLAG_SPEAK_ACTIVE;
    static constexpr uint8_t FitCompActive = PHON_SMART_ANC_FLAG_FIT_COMP;
    static constexpr uint8_t FitRefValid = PHON_SMART_ANC_FLAG_FIT_REF_VALID;
    static constexpr uint8_t ShockDrcActive = PHON_SMART_ANC_FLAG_SHOCK_ACTIVE;
};

struct PhonFitResultFlags {
    static constexpr uint8_t RefValid = PHON_FIT_RSP_FLAG_REF_VALID;
    static constexpr uint8_t CompEnabled = PHON_FIT_RSP_FLAG_COMP_ENABLED;
};

struct PhonEventIds {
    static constexpr uint8_t GestureDetected = PHON_EVT_GESTURE_DETECTED;
    static constexpr uint8_t BatteryChanged = PHON_EVT_BATTERY_CHANGED;
    static constexpr uint8_t AncModeChanged = PHON_EVT_ANC_MODE_CHANGED;
    static constexpr uint8_t AudioModeChanged = PHON_EVT_AUDIO_MODE_CHANGED;
    static constexpr uint8_t AuracastState = PHON_EVT_AURACAST_STATE;
    static constexpr uint8_t SleepTierChanged = PHON_EVT_SLEEP_TIER_CHANGED;
    static constexpr uint8_t OtaWindowAck = PHON_EVT_OTA_WINDOW_ACK;
    static constexpr uint8_t SmartAncState = PHON_EVT_SMART_ANC_STATE;
    static constexpr uint8_t MultipointChanged = PHON_EVT_MULTIPOINT_CHANGED;
};

struct PhonSmartAncConfig {
    PhonQuietRoomMode quiet_room_mode = PhonQuietRoomMode::Auto;
    uint16_t manual_ff_q14 = 16384;
    uint16_t manual_fb_q14 = 16384;
    uint8_t quiet_min_fb_pct = 55;
    PhonWindMode wind_mode = PhonWindMode::Auto;
    uint8_t wind_sens = 60;
    PhonHoodMode hood_mode = PhonHoodMode::Auto;
    uint8_t hood_sens = 60;
    bool anti_shock_en = false;
    uint8_t anti_shock_sens = 65;
    bool hum_en = false;
    uint16_t hum_interval_ms = 160;
    uint8_t hum_max_boost_db_x10 = 40;
    uint8_t hum_q_x10 = 60;
    PhonTransProfile trans_profile = PhonTransProfile::Natural;
    uint16_t trans_gain_q14 = 16384;
    bool speak_to_chat_en = false;
    uint8_t speak_sens = 60;
    uint8_t speak_hold_s = 6;
    uint8_t speak_duck_pct = 70;
};

struct PhonSmartAncTelemetry {
    uint16_t eff_ff_q14 = 0;
    uint16_t eff_fb_q14 = 0;
    int8_t ambient_lf_db = -60;
    int8_t ambient_hf_db = -60;
    uint8_t wind_level_pct = 0;
    uint8_t hood_level_pct = 0;
    uint16_t hum_freq_hz = 0;
    uint8_t hum_prominence_db_x10 = 0;
    uint8_t state_flags = 0;
    uint8_t seal_score_l_pct = 0;
    uint8_t seal_score_r_pct = 0;
    int16_t leak_l_db_x10 = 0;
    int16_t leak_r_db_x10 = 0;
    uint8_t fit_comp_l_db_x10 = 0;
    uint8_t fit_comp_r_db_x10 = 0;
    uint32_t dma_frames = 0;
};

struct PhonFitCalibCommand {
    PhonFitCalibAction action = PhonFitCalibAction::GetStatus;
    bool comp_enabled = true;
    uint8_t max_boost_db_x10 = 40;
    uint8_t reserved = 0;
};

struct PhonFitCalibResult {
    PhonFitState fit_state = PhonFitState::Idle;
    uint8_t flags = 0;
    uint8_t max_boost_db_x10 = 40;
    uint8_t seal_score_l_pct = 0;
    uint8_t seal_score_r_pct = 0;
    uint8_t reserved = 0;
    int16_t leak_l_db_x10 = 0;
    int16_t leak_r_db_x10 = 0;
    uint8_t applied_comp_l_db_x10 = 0;
    uint8_t applied_comp_r_db_x10 = 0;
};

struct PhonOtaImageInfo {
    uint32_t image_size = 0;
    uint16_t encrypted_crc16 = 0;
    uint16_t plaintext_crc16 = 0;
    uint16_t chip_key = 0;
    std::array<uint8_t, 32> sha256{};
    std::array<uint8_t, 64> ecdsa_signature{};
    bool has_signature = false;
    std::vector<uint8_t> ciphertext;
};

struct PhonOtaLimits {
    uint16_t window_bytes = PHON_GATT_OTA_WINDOW_BYTES;
    uint16_t max_chunk_bytes = PHON_GATT_OTA_MAX_CHUNK_BYTES;
};

struct PhonOtaProgress {
    PhonOtaPhase phase = PhonOtaPhase::Idle;
    uint32_t bytes_transferred = 0;
    uint32_t total_bytes = 0;
    float percent = 0.0f;
    std::string message;
};

struct PhonOtaOptions {
    uint16_t max_att_write_limit = PHON_BLE_MAX_ATT_VALUE_LEN;
    uint32_t pacing_ms = 10;
    uint32_t pending_poll_ms = 250;
    uint32_t job_timeout_ms = 120000;
    uint32_t command_timeout_ms = 30000;
    uint32_t cached_read_fallback_ms = 1000;
    bool prefer_ota_stream_channel = false;
    bool verify_image = true;
    bool include_signature = true;
};

struct PhonCrashDump {
    bool present = false;
    uint16_t total_bytes = 0;
    bool crc_valid = false;
    uint32_t active_bank_base = 0;
    uint32_t uptime_ms = 0;
    std::array<uint32_t, 16> regs{};
    uint32_t reti = 0;
    uint32_t rets = 0;
    uint32_t psr = 0;
    std::string last_log;
    std::vector<uint8_t> raw_bytes;
};

struct PhonBuildInfo {
    uint8_t major = 0;
    uint8_t minor = 0;
    uint8_t patch = 0;
    bool is_release = false;
    bool is_dirty = false;
    uint8_t active_bank = 1;
    bool bank1_valid = false;
    bool bank2_valid = false;
    uint16_t bank1_seq = 0;
    uint16_t bank2_seq = 0;
    std::string version_string;
    std::string model_name;
};

struct PhonCrashSlotInfo {
    uint8_t slot_index = 0;
    uint8_t bank = 0;
    uint32_t uptime_ms = 0;
    uint32_t reti = 0;
    uint32_t rets = 0;
    uint32_t psr = 0;
    uint32_t sp = 0;
    uint16_t crc16 = 0;
    bool crc_valid = false;
    std::string reason;
    std::string log_tail;
    std::string formatted;
};

struct PhonEvent {
    uint8_t sequence = 0;
    uint8_t id = 0;
    std::vector<uint8_t> payload;
};

// ============================================================================
// Wave 2 Hardware Contracts: 0x14 PEQ Studio, 0x15 Psychoacoustics,
//                            0x16 Convolver (48 kHz), 0x20 Extended Peripherals
// ============================================================================

struct PhonPeqStudioFlags {
    static constexpr uint8_t GlobalBypass = PHON_PEQ_STUDIO_REQ_BYPASS;
    static constexpr uint8_t AutoPreamp = PHON_PEQ_STUDIO_REQ_AUTO_PREAMP;
    static constexpr uint8_t ReplaceAll = PHON_PEQ_STUDIO_REQ_REPLACE_ALL;       // In LIVE_DELTA_APPLY request
    static constexpr uint8_t Dirty = PHON_PEQ_STUDIO_RSP_DIRTY;                // In GET_STATE / ACK response
    static constexpr uint8_t ApplyPreamp = PHON_PEQ_STUDIO_REQ_APPLY_PREAMP;   // In LIVE_DELTA_APPLY request
    static constexpr uint8_t FactoryCompEnabled = PHON_PEQ_STUDIO_RSP_FACTORY_COMP; // In GET_STATE / ACK response
};

enum class PhonPeqSoloMode : uint8_t {
    Off = 0,
    Bandpass = 1,
    Isolate = 2,
};

using PhonPeqStudioBand = PhonPeqBand;

struct PhonPeqStudioState {
    uint8_t flags = 0;
    PhonPeqSoloMode solo_mode = PhonPeqSoloMode::Off;
    uint8_t solo_slot = 0;
    uint8_t active_band_count = 0;
    float preamp_left_db = 0.0f;
    float preamp_right_db = 0.0f;
    uint32_t sample_rate_hz = 48000;
    std::vector<PhonPeqBand> bands;
};

struct PhonPeqStudioAck {
    uint8_t applied_count = 0;
    uint8_t active_band_count = 0;
    uint8_t flags = 0;
    uint32_t sample_rate_hz = 48000;
};

struct PhonPeqDeltaRequest {
    uint8_t flags = PhonPeqStudioFlags::ApplyPreamp;
    PhonPeqSoloMode solo_mode = PhonPeqSoloMode::Off;
    uint8_t solo_slot = 0;
    float preamp_left_db = 0.0f;
    float preamp_right_db = 0.0f;
    std::vector<PhonPeqBand> bands;
};

enum class Bs2bPreset : uint8_t {
    Off = 0,
    Default700Hz = 1,
    Cmoy = 2,
    JMeier = 3,
    Custom = 4,
};

struct FletcherMunsonConfig {
    bool enabled = false;
    uint8_t reference_spl_db = 80;     // 60..95 dB SPL calibration
    uint8_t listening_volume_pct = 50; // 0..100 or 255 (0xFF) = follow A2DP volume
    float strength = 0.7f;             // 0.0..1.0 compensation strength
    bool auto_headroom = true;         // Attenuate digital gain by max boost in DSP
};

struct SpatialCrossfeedConfig {
    Bs2bPreset bs2b_preset = Bs2bPreset::Off;
    uint16_t crossfeed_fcut_hz = 700; // 300..2000 Hz
    float crossfeed_feed_db = 4.5f;   // 1.0..15.0 dB
    bool mid_side_enabled = false;
    float stereo_width = 1.0f;        // 0.0..2.0 (1.0 = neutral)
    bool clip_protect = true;         // Stereo-linked peak limiter on M/S widener
};

struct WarmthPsychoBassConfig {
    bool tube_warmth_enabled = false;
    float tube_drive = 0.25f;            // 0.0..1.0 soft saturation drive
    float tube_even_bias = 0.7f;         // 0.0..1.0 even (2nd) vs odd harmonic balance
    bool psycho_bass_enabled = false;
    uint16_t psycho_bass_cutoff_hz = 80; // 40..160 Hz sub-bass harmonic generator cutoff
    float psycho_bass_blend = 0.35f;     // 0.0..1.0 MaxxBass-style 2nd harmonic blend
    float tube_blend = 0.5f;             // 0.0..1.0 wet/dry mix for warm tube
    float psycho_bass_drive = 1.0f;      // 0.5..2.0 harmonic strength scalar
};

struct PsychoacousticsConfig {
    FletcherMunsonConfig loudness{};
    SpatialCrossfeedConfig spatial{};
    WarmthPsychoBassConfig harmonics{};
};

struct PhonConvolverStatus {
    bool enabled = false;
    uint8_t channels = 2;
    uint8_t wet_pct = 100;
    int8_t gain_db_x10 = 0; // -120..+60 (-12.0..+6.0 dB)
    uint16_t loaded_taps = 0;
    uint16_t max_taps = 1024;
    uint32_t sample_rate_hz = 48000;
};

struct PhonTouchFlags {
    static constexpr uint8_t TouchEnabled = PHON_TOUCH_FLAG_ENABLED;
    static constexpr uint8_t PalmTransparency = PHON_TOUCH_FLAG_PALM_TRANSPARENCY;
    static constexpr uint8_t TouchTapEnabled = PHON_TOUCH_FLAG_TAP_ENABLED;
    static constexpr uint8_t PalmDuckMedia = PHON_TOUCH_FLAG_PALM_DUCK_MEDIA;
};

enum class PhonLedMode : uint8_t {
    OffSilent = 0,
    Minimal = 1,
    Standard = 2,
    ChargingOnly = 3,
};

struct PhonLedColorMask {
    static constexpr uint8_t Red = PHON_LED_COLOR_RED;
    static constexpr uint8_t White = PHON_LED_COLOR_WHITE;
};

struct PhonImuFlags {
    static constexpr uint8_t WearDetectEnabled = PHON_IMU_FLAG_WEAR_DETECT;
    static constexpr uint8_t WearAutoPause = PHON_IMU_FLAG_WEAR_AUTO_PAUSE;
    static constexpr uint8_t WearAutoAnc = PHON_IMU_FLAG_WEAR_AUTO_ANC;
    static constexpr uint8_t HeadShakeSpeakGate = PHON_IMU_FLAG_HEAD_SHAKE_SPEAK_GATE;
};

struct PhonPeripheralConfig {
    uint16_t idle_to_standby_sec = 60;
    uint16_t layflat_to_deep_sec = 1800;
    uint8_t wom_threshold_mg = 62;
    uint8_t gestures_mask = 0x0F;
    uint8_t touch_flags = PhonTouchFlags::TouchEnabled | PhonTouchFlags::PalmTransparency |
                          PhonTouchFlags::TouchTapEnabled | PhonTouchFlags::PalmDuckMedia;
    uint8_t palm_hold_ms_x10 = 35; // 10..200 -> 100..2000 ms
    uint8_t palm_duck_pct = 70;    // 0..100
    PhonLedMode led_mode = PhonLedMode::OffSilent;
    uint8_t led_brightness_pct = 0; // 0..100
    uint8_t led_color_mask = PhonLedColorMask::Red | PhonLedColorMask::White;
    uint8_t imu_flags = PhonImuFlags::WearDetectEnabled | PhonImuFlags::WearAutoPause |
                        PhonImuFlags::WearAutoAnc | PhonImuFlags::HeadShakeSpeakGate;
    uint8_t auto_off_minutes = 0; // 0 = disabled, 1..240
};

// ============================================================================
// Wave 3 Ecosystem Contracts: 0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My
// ============================================================================

enum class PhonMultipointPolicy : uint8_t {
    CallPriority = 0,
    LastActiveWins = 1,
    ManualLock = 2,
};

struct PhonMultipointHostFlags {
    static constexpr uint8_t Connected = PHON_MP_HOST_FLAG_CONNECTED;
    static constexpr uint8_t A2dpStreaming = PHON_MP_HOST_FLAG_A2DP_STREAMING;
    static constexpr uint8_t HfpCallActive = PHON_MP_HOST_FLAG_HFP_CALL_ACTIVE;
    static constexpr uint8_t ActiveAudioSource = PHON_MP_HOST_FLAG_ACTIVE_AUDIO;
    static constexpr uint8_t PairedSlot = PHON_MP_HOST_FLAG_PAIRED_SLOT;
};

struct PhonMultipointHost {
    std::array<uint8_t, 6> mac{};
    uint8_t flags = 0;
    int8_t rssi_dbm = 0;
    std::string name;
};

struct PhonMultipointState {
    bool enabled = true;
    PhonMultipointPolicy policy = PhonMultipointPolicy::CallPriority;
    uint8_t active_slot = 0xFF; // 0, 1, or 0xFF = none
    std::vector<PhonMultipointHost> hosts;
};

struct PhonPairingProtoFlags {
    static constexpr uint8_t FastPairEnabled = PHON_PAIR_FLAG_FP_EN;
    static constexpr uint8_t SwiftPairEnabled = PHON_PAIR_FLAG_SP_EN;
    static constexpr uint8_t FastPairKeyLoaded = PHON_PAIR_FLAG_FP_KEY_LOADED;
    static constexpr uint8_t FastPairDiscoverableOnly = PHON_PAIR_FLAG_FP_DISC_ONLY;
};

enum class PhonSwiftPairIcon : uint8_t {
    Headphones = 0,
    Earbuds = 1,
};

struct PhonPairingProtoConfig {
    bool fast_pair_enabled = false;
    bool swift_pair_enabled = false;
    bool fast_pair_key_loaded = false; // Read-only status bit from device
    bool fast_pair_discoverable_only = false;
    std::array<uint8_t, 3> fast_pair_model_id{};
    int8_t fast_pair_tx_power_dbm = -60;  // -100..+20 dBm
    uint16_t swift_pair_interval_ms = 250; // 100..2000 ms
    PhonSwiftPairIcon swift_pair_icon = PhonSwiftPairIcon::Headphones;
    std::string swift_pair_name = PHON_BLE_NAME_CLASSIC;
};

struct PhonFindMyFlags {
    static constexpr uint8_t SirenActive = PHON_FINDMY_FLAG_SIREN_ON;
    static constexpr uint8_t AppleHaystackEnabled = PHON_FINDMY_FLAG_APPLE_EN;
    static constexpr uint8_t GoogleFmdnEnabled = PHON_FINDMY_FLAG_GOOGLE_EN;
    static constexpr uint8_t PeriodicWakeEnabled = PHON_FINDMY_FLAG_PERIODIC_WAKE;
    static constexpr uint8_t AppleKeyLoaded = PHON_FINDMY_FLAG_APPLE_KEY_LOADED;
    static constexpr uint8_t GoogleKeyLoaded = PHON_FINDMY_FLAG_GOOGLE_KEY_LOADED;
};

enum class PhonFindMyNetwork : uint8_t {
    AppleHaystack = 0, // 28-byte public adv key
    GoogleFmdn = 1,    // 32-byte EID / identity key
};

struct PhonFindMyBeaconConfig {
    bool apple_haystack_enabled = false;
    bool google_fmdn_enabled = false;
    bool periodic_wake_enabled = false;
    uint16_t wake_interval_s = 300; // 30..3600 s in soft_poweroff
    uint8_t burst_duration_s = 3;   // 1..15 s BLE adv burst per wake
    int8_t beacon_tx_power_dbm = 0; // -40..+8 dBm
    uint8_t key_rotation_min = 15;  // 0 = static, or 15..240 min
};

struct PhonFindMyState {
    bool siren_active = false;
    bool apple_haystack_enabled = false;
    bool google_fmdn_enabled = false;
    bool periodic_wake_enabled = false;
    bool apple_key_loaded = false;
    bool google_key_loaded = false;
    uint8_t siren_volume_pct = 90;   // 10..100
    uint16_t siren_remaining_s = 0;
    uint16_t wake_interval_s = 300;  // 30..3600
    uint8_t burst_duration_s = 3;    // 1..15
    int8_t beacon_tx_power_dbm = 0;  // -40..+8
    uint8_t key_rotation_min = 15;   // 0 or 15..240
};

struct ImpulseResponse;

enum class PhonConnectionPhase : uint8_t {
    Disconnected = 0,
    Connecting = 1,
    Connected = 2,
    Reconnecting = 3,
};

using PhonReconnectPolicy = ReconnectPolicy;

struct PhonSessionSnapshot {
    PhonConnectionPhase connection = PhonConnectionPhase::Disconnected;
    std::string address;
    bool has_device_state = false;
    PhonDeviceState device_state{};
    bool has_smart_anc_config = false;
    PhonSmartAncConfig smart_anc_config{};
    bool has_smart_anc_telemetry = false;
    PhonSmartAncTelemetry smart_anc_telemetry{};
    bool has_cue_config = false;
    PhonCueConfig cue_config{};
    bool has_peq_studio_state = false;
    PhonPeqStudioState peq_studio_state{};
    bool has_psychoacoustics = false;
    PsychoacousticsConfig psychoacoustics{};
    bool has_convolver_status = false;
    PhonConvolverStatus convolver_status{};
    bool has_peripheral_config = false;
    PhonPeripheralConfig peripheral_config{};
    bool has_multipoint_state = false;
    PhonMultipointState multipoint_state{};
    bool has_pairing_proto_config = false;
    PhonPairingProtoConfig pairing_proto_config{};
    bool has_find_my_state = false;
    PhonFindMyState find_my_state{};
    bool has_device_name = false;
    std::string device_name;
    bool has_build_info = false;
    PhonBuildInfo build_info{};
    uint64_t state_revision = 0;
    uint32_t pending_mutations = 0;
    bool last_mutation_rolled_back = false;
    ErrorCode last_error_code = ErrorCode::Ok;
    std::string last_error_message;
    uint32_t reconnect_attempt = 0;
};

using PhonOtaProgressCallback = std::function<void(const PhonOtaProgress&)>;
using PhonCachedReadFallback = std::function<void()>;
using PhonSnapshotCallback = std::function<void(const PhonSessionSnapshot&)>;

[[nodiscard]] bool is_phon_service_uuid(std::string_view uuid) noexcept;

[[nodiscard]] Result<PhonBeaconInfo> parse_phon_advertisement(
    std::span<const uint8_t> manufacturer_payload_0x464f,
    bool has_phon_service_uuid,
    std::string_view local_name = {});

[[nodiscard]] Result<PhonBeaconInfo> parse_phon_advertisement(
    std::span<const uint8_t> manufacturer_payload_0x464f,
    std::span<const std::string_view> advertised_service_uuids,
    std::string_view local_name = {});

[[nodiscard]] PhonCapabilities default_phon_capabilities(ModelId model = ModelId::Generic) noexcept;

[[nodiscard]] Result<PhonSmartAncTelemetry> decode_smart_anc_telemetry(std::span<const uint8_t> payload);
[[nodiscard]] Result<PhonMultipointState> decode_multipoint_state(std::span<const uint8_t> payload);

[[nodiscard]] Result<PhonOtaImageInfo> verify_phonota_bytes(std::span<const uint8_t> phonota_bytes);

// The transport must complete discovery and enable command notifications in
// connect(), write a complete command characteristic value in write(), and
// forward individual command and telemetry notification values to deliver_rx().
// One client owns the transport callbacks. Execute blocking commands off the
// platform thread that delivers BLE notifications.
class PhonGattClient {
public:
    explicit PhonGattClient(std::shared_ptr<ITransport> transport);
    ~PhonGattClient();
    PhonGattClient(const PhonGattClient&) = delete;
    PhonGattClient& operator=(const PhonGattClient&) = delete;

    [[nodiscard]] Result<void> connect(std::string_view device_address);
    void connect_async(std::string_view device_address, bool auto_sync = true);
    void disconnect();
    void set_adapter_available(bool available);
    [[nodiscard]] bool adapter_available() const;
    [[nodiscard]] bool is_connected() const;
    [[nodiscard]] PhonConnectionPhase connection_phase() const;
    [[nodiscard]] std::string connected_address() const;

    // Reactive cached state, background reconnect, and optimistic state projection (F5)
    void set_snapshot_callback(PhonSnapshotCallback cb);
    [[nodiscard]] PhonSessionSnapshot snapshot() const;
    [[nodiscard]] std::optional<PhonDeviceState> cached_device_state() const;
    void set_reconnect_policy(PhonReconnectPolicy policy);
    [[nodiscard]] PhonReconnectPolicy reconnect_policy() const;
    void trigger_reconnect();
    void set_optimistic_projection(bool enabled);
    [[nodiscard]] bool optimistic_projection_enabled() const;
    void sync_state_async(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonSessionSnapshot> hydrate_full_session(uint32_t timeout_ms = 3000);

    // Non-blocking optimistic mutations: project immediately into snapshot() and
    // run GATT on the background worker, rolling back automatically on timeout/error.
    void set_anc_optimistic(PhonAncMode mode, PhonAncDepth depth, bool wind, uint32_t timeout_ms = 3000);
    void set_audio_mode_optimistic(PhonAudioMode mode, uint32_t timeout_ms = 3000);
    void set_smart_anc_config_optimistic(const PhonSmartAncConfig& config, uint32_t timeout_ms = 3000);
    void set_cue_config_optimistic(const PhonCueConfig& config, uint32_t timeout_ms = 3000);
    void set_psychoacoustics_config_optimistic(const PsychoacousticsConfig& config, uint32_t timeout_ms = 3000);
    void set_convolver_params_optimistic(bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                         uint32_t timeout_ms = 3000);
    void set_peripheral_config_optimistic(const PhonPeripheralConfig& config, uint32_t timeout_ms = 3000);
    void set_multipoint_config_optimistic(bool enabled, PhonMultipointPolicy policy, uint32_t timeout_ms = 3000);
    void switch_multipoint_active_host_optimistic(uint8_t slot_index, uint32_t timeout_ms = 3000);
    void set_pairing_proto_config_optimistic(const PhonPairingProtoConfig& config, uint32_t timeout_ms = 3000);
    void set_find_my_siren_optimistic(bool active, uint8_t volume_pct = 90, uint8_t timeout_s = 0,
                                      uint32_t timeout_ms = 3000);
    void set_find_my_beacon_config_optimistic(const PhonFindMyBeaconConfig& config, uint32_t timeout_ms = 3000);

    // Latest-Wins Conflated PEQ Transmitter (0x14): at most 1 live PEQ delta in flight;
    // rapid 60/120fps drag updates merge/overwrite a single pending slot by band index.
    void submit_peq_delta_conflated(PhonPeqDeltaRequest request, uint32_t timeout_ms = 2000);
    [[nodiscard]] uint64_t peq_conflated_tx_count() const;
    void flush_pending_mutations(uint32_t timeout_ms = 3000);

    // Optional platform hook invoked if a command write completes without an
    // ATT notification within `delay_ms` (e.g., CoreBluetooth readValue fallback).
    void set_cached_read_fallback(PhonCachedReadFallback cb, uint32_t delay_ms = 450);

    [[nodiscard]] Result<PhonDeviceState> get_device_state(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonCapabilities> get_capabilities(
        uint32_t timeout_ms = 3000,
        ModelId fallback_model = ModelId::Generic,
        bool force_refresh = false);
    [[nodiscard]] std::optional<PhonCapabilities> cached_capabilities(std::string_view device_address = {}) const;
    void clear_cached_capabilities();

    [[nodiscard]] Result<std::string> get_device_name(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<std::string> set_device_name(std::string_view utf8_name, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonBuildInfo> get_build_info(uint32_t timeout_ms = 3000);

    [[nodiscard]] Result<void> set_anc(PhonAncMode mode, PhonAncDepth depth, bool wind,
                                       uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> set_audio_mode(PhonAudioMode mode, uint32_t timeout_ms = 3000);

    [[nodiscard]] Result<PhonAuracastStatus> auracast_stop(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonAuracastStatus> auracast_scan_start(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonAuracastStatus> auracast_scan_stop(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonAuracastStatus> auracast_join(
        uint32_t broadcast_id,
        std::optional<std::array<uint8_t, 16>> broadcast_code = std::nullopt,
        uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<std::vector<PhonAuracastSource>> auracast_get_sources(uint32_t timeout_ms = 3000);

    [[nodiscard]] Result<PhonCueConfig> get_cue_config(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonCueConfig> set_cue_config(const PhonCueConfig& config,
                                                         uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> set_peq_preamp(float left_db, float right_db, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> set_peq_bands(std::span<const PhonPeqBand> bands, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<uint32_t> commit_peq(uint32_t sample_rate_hz = 0, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> set_factory_compensation(bool enabled, uint32_t timeout_ms = 3000);

    // Fast single-packet 64-band PEQ Studio protocol (0x14)
    [[nodiscard]] Result<PhonPeqStudioState> get_peq_studio_state(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<std::vector<PhonPeqBand>> get_peq_studio_bands(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeqStudioAck> apply_peq_studio_delta(const PhonPeqDeltaRequest& req,
                                                                    uint32_t timeout_ms = 2000);
    [[nodiscard]] Result<PhonPeqStudioAck> save_peq_studio_to_flash(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeqStudioAck> revert_peq_studio(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeqStudioAck> reset_peq_studio_flat(uint32_t timeout_ms = 3000);

    // Live 48 kHz Psychoacoustics (0x15: C1 Fletcher-Munson, C2 BS2B+M/S, C3 Tube/Psycho-Bass)
    [[nodiscard]] Result<PsychoacousticsConfig> get_psychoacoustics_config(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PsychoacousticsConfig> set_psychoacoustics_config(
        const PsychoacousticsConfig& config, uint32_t timeout_ms = 3000);

    // Short 48 kHz Partitioned Stereo Convolver (0x16: C4, <= 1024 taps, .wav/.irs upload)
    [[nodiscard]] Result<PhonConvolverStatus> get_convolver_status(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonConvolverStatus> set_convolver_params(
        bool enabled, uint8_t wet_pct, int8_t gain_db_x10 = 0, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonConvolverStatus> upload_convolver_ir(
        const ImpulseResponse& ir, uint32_t timeout_ms = 5000);
    [[nodiscard]] Result<PhonConvolverStatus> upload_convolver_wav(
        std::span<const uint8_t> wav_or_irs_bytes,
        uint16_t max_taps = 1024,
        uint32_t timeout_ms = 5000);
    [[nodiscard]] Result<PhonConvolverStatus> clear_convolver_ir(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> load_convolver_builtin_preset(uint8_t preset_id, uint32_t timeout_ms = 2000);

    // Sleep, IMU, Touch (Palm-to-Transparency) & 2-Color LED (0x20 legacy 6B & extended 16B)
    [[nodiscard]] Result<void> set_sleep_and_gesture_config(const PhonSleepGestureConfig& config,
                                                            uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeripheralConfig> get_peripheral_config(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPeripheralConfig> set_peripheral_config(
        const PhonPeripheralConfig& config, uint32_t timeout_ms = 3000);

    // Dual-Mode Multipoint (0x25: D1, up to 2 hosts + active audio switch + 0x09 async updates)
    [[nodiscard]] Result<PhonMultipointState> get_multipoint_state(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonMultipointState> set_multipoint_config(
        bool enabled, PhonMultipointPolicy policy, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonMultipointState> switch_multipoint_active_host(
        uint8_t slot_index, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonMultipointState> disconnect_multipoint_host(
        uint8_t slot_index, uint32_t timeout_ms = 3000);

    // Google Fast Pair & Microsoft Swift Pair (0x26: D2)
    [[nodiscard]] Result<PhonPairingProtoConfig> get_pairing_proto_config(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonPairingProtoConfig> set_pairing_proto_config(
        const PhonPairingProtoConfig& config, uint32_t timeout_ms = 3000);
    // Write-only 32-byte Anti-Spoofing P-256 private key (pass empty or 32 zero bytes to clear)
    [[nodiscard]] Result<PhonPairingProtoConfig> set_fast_pair_anti_spoofing_key(
        std::span<const uint8_t> key_32_bytes, uint32_t timeout_ms = 3000);

    // Find-My Siren & Offline Beacons (0x27: D3, Apple Haystack 28B / Google FMDN 32B + soft_poweroff wakeup)
    [[nodiscard]] Result<PhonFindMyState> get_find_my_state(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonFindMyState> set_find_my_siren(
        bool active, uint8_t volume_pct = 90, uint8_t timeout_s = 0, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonFindMyState> set_find_my_beacon_config(
        const PhonFindMyBeaconConfig& config, uint32_t timeout_ms = 3000);
    // Write-only beacon key (len=0 clears, len=28 for AppleHaystack, len=32 for GoogleFmdn)
    [[nodiscard]] Result<PhonFindMyState> set_find_my_beacon_key(
        PhonFindMyNetwork network, std::span<const uint8_t> key_bytes, uint32_t timeout_ms = 3000);

    [[nodiscard]] Result<PhonSmartAncConfig> get_smart_anc_config(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonSmartAncConfig> set_smart_anc_config(const PhonSmartAncConfig& config,
                                                                    uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonSmartAncTelemetry> get_smart_anc_telemetry(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonFitCalibResult> run_fit_calibration(const PhonFitCalibCommand& cmd,
                                                                   uint32_t timeout_ms = 5000);

    [[nodiscard]] Result<PhonOtaLimits> ota_begin(
        const PhonOtaImageInfo& image,
        bool include_signature = true,
        uint32_t command_timeout_ms = 30000,
        uint32_t job_timeout_ms = 120000,
        uint32_t pending_poll_ms = 250);
    [[nodiscard]] Result<uint32_t> ota_data(
        uint32_t offset,
        std::span<const uint8_t> chunk,
        uint32_t timeout_ms = 30000);
    [[nodiscard]] Result<uint32_t> ota_finalize(
        uint32_t command_timeout_ms = 30000,
        uint32_t job_timeout_ms = 120000,
        uint32_t pending_poll_ms = 250);
    [[nodiscard]] Result<void> ota_rollback(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> reboot_maskrom_dfu(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<void> switch_bank(uint8_t target_bank, uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<std::string> read_device_logs(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<PhonCrashDump> read_crash_dump(uint32_t timeout_ms = 3000);
    [[nodiscard]] Result<std::vector<PhonCrashSlotInfo>> read_all_crash_dumps(uint32_t timeout_ms = 3000);

    [[nodiscard]] Result<uint32_t> run_ota(
        std::span<const uint8_t> phonota_bytes,
        PhonOtaProgressCallback progress_cb = {},
        PhonOtaOptions options = {});
    void cancel_ota();

    // Response data excludes the status byte. Device errors retain their
    // original status in Error::device_status. PENDING (0x0a) uses
    // ErrorCode::Pending and can be polled with a fresh request.
    [[nodiscard]] Result<std::vector<uint8_t>> command(uint8_t opcode, std::span<const uint8_t> payload = {},
                                                       uint32_t timeout_ms = 3000);
    [[nodiscard]] std::vector<PhonEvent> take_events();
    [[nodiscard]] std::optional<PhonEvent> pop_event();

private:
    void ensure_worker_started_locked();
    void worker_loop();
    Result<void> connect_internal(std::string_view device_address, bool from_reconnect);
    Result<void> execute_set_anc(PhonAncMode mode, PhonAncDepth depth, bool wind,
                                 uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<void> execute_set_audio_mode(PhonAudioMode mode, uint32_t timeout_ms,
                                        uint64_t existing_mutation_id);
    Result<PhonSmartAncConfig> execute_set_smart_anc_config(const PhonSmartAncConfig& config,
                                                              uint32_t timeout_ms,
                                                              uint64_t existing_mutation_id);
    Result<PhonCueConfig> execute_set_cue_config(const PhonCueConfig& config,
                                                   uint32_t timeout_ms,
                                                   uint64_t existing_mutation_id);
    Result<PsychoacousticsConfig> execute_set_psychoacoustics_config(const PsychoacousticsConfig& config,
                                                                     uint32_t timeout_ms,
                                                                     uint64_t existing_mutation_id);
    Result<PhonConvolverStatus> execute_set_convolver_params(bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                                               uint32_t timeout_ms,
                                                               uint64_t existing_mutation_id);
    Result<PhonPeripheralConfig> execute_set_peripheral_config(const PhonPeripheralConfig& config,
                                                                 uint32_t timeout_ms,
                                                                 uint64_t existing_mutation_id);
    Result<PhonPeqStudioAck> execute_apply_peq_delta(const PhonPeqDeltaRequest& req,
                                                       uint32_t timeout_ms,
                                                       uint64_t existing_mutation_id);
    Result<PhonMultipointState> execute_set_multipoint_config(bool enabled, PhonMultipointPolicy policy,
                                                                uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<PhonMultipointState> execute_switch_multipoint_active(uint8_t slot_index,
                                                                   uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<PhonPairingProtoConfig> execute_set_pairing_proto_config(const PhonPairingProtoConfig& config,
                                                                      uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<PhonFindMyState> execute_set_find_my_siren(bool active, uint8_t volume_pct, uint8_t timeout_s,
                                                        uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<PhonFindMyState> execute_set_find_my_beacon_config(const PhonFindMyBeaconConfig& config,
                                                                uint32_t timeout_ms, uint64_t existing_mutation_id);
    Result<std::vector<uint8_t>> command_with_fallback(
        uint8_t opcode,
        std::span<const uint8_t> payload,
        uint32_t timeout_ms,
        uint32_t cached_read_delay_ms);

    struct State;
    std::shared_ptr<State> state_;
    std::shared_ptr<ITransport> transport_;
};

} // namespace phon
