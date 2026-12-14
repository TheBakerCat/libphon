/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/proto/protocol.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

inline constexpr std::string_view kHaylouRfcommUuid = "0000fd3d-0000-1000-8000-00805f9b34fb";
inline constexpr std::string_view kT021FallbackRfcommUuid = "df21fe2c-2515-4fdb-8886-f12c4d67927c";
inline constexpr std::string_view kJieliRcspSppUuid = "00001101-0000-1000-8000-00805f9b34fb";
inline constexpr std::string_view kJieliRcspBleServiceUuid = "0000ae00-0000-1000-8000-00805f9b34fb";
inline constexpr std::string_view kJieliRcspBleWriteUuid = "0000ae01-0000-1000-8000-00805f9b34fb";
inline constexpr std::string_view kJieliRcspBleNotifyUuid = "0000ae02-0000-1000-8000-00805f9b34fb";
inline constexpr std::string_view kPhonServiceUuid = PHON_GATT_SVC_UUID_STR;
inline constexpr std::string_view kPhonCommandUuid = PHON_GATT_CMD_UUID_STR;
inline constexpr std::string_view kPhonTelemetryUuid = PHON_GATT_TELEM_UUID_STR;
inline constexpr std::string_view kPhonOtaUuid = PHON_GATT_OTA_UUID_STR;
inline constexpr std::string_view kLegacyHaylouBleServiceUuid = "0000c010-0000-1000-8000-00805f9b34fb";
inline constexpr uint16_t kHaylouBleManufacturerId = 0x534C; // Raw LE bytes on air: 4C 53
inline constexpr uint16_t kPhonBleManufacturerId = PHON_BEACON_MFG_ID; // Raw LE bytes on air: 4F 46 ("FO")
inline constexpr std::string_view kRedactedMacPlaceholder = "XX:XX:XX:XX:XX:XX";

enum class FirmwareFlavor : uint8_t {
    OpenHaylou = 0,
    Phon = 1,
};

inline constexpr std::array<uint16_t, 10> kS40EqBandFrequenciesHz = {
    31, 62, 125, 250, 500, 1000, 2000, 4000, 8000, 16000
};
inline constexpr std::array<uint16_t, 10> kStandardEqBandFrequenciesHz = kS40EqBandFrequenciesHz;

enum class ErrorCode : int32_t {
    Ok = 0,
    InvalidArgument = 1,
    NotConnected = 2,
    TransportError = 3,
    Timeout = 4,
    ProtocolError = 5,
    DeviceRejected = 6,
    UnsupportedFeature = 7,
    UfwInvalid = 8,
    OtaAuthFailed = 9,
    OtaPreconditionFailed = 10,
    OtaTransferFailed = 11,
    OtaVerificationFailed = 12,
    Cancelled = 13,
    Pending = 14,
};

struct Error {
    ErrorCode code = ErrorCode::Ok;
    uint8_t device_status = 0;
    std::string message;

    [[nodiscard]] bool ok() const noexcept { return code == ErrorCode::Ok; }
};

template <typename T>
struct Result {
    std::optional<T> value;
    Error error;

    static Result success(T v) {
        return Result{std::move(v), Error{ErrorCode::Ok, 0, {}}};
    }

    static Result failure(ErrorCode code, std::string msg, uint8_t dev_status = 0) {
        return Result{std::nullopt, Error{code, dev_status, std::move(msg)}};
    }

    [[nodiscard]] bool ok() const noexcept { return error.ok() && value.has_value(); }
};

template <>
struct Result<void> {
    Error error;

    static Result success() { return Result{Error{ErrorCode::Ok, 0, {}}}; }

    static Result failure(ErrorCode code, std::string msg, uint8_t dev_status = 0) {
        return Result{Error{code, dev_status, std::move(msg)}};
    }

    [[nodiscard]] bool ok() const noexcept { return error.ok(); }
};

// Device status codes from Haylou EarbudCmd
enum class DeviceStatus : uint8_t {
    Success = 0x00,
    Failure = 0x01,
    UnknownCommand = 0x02,
    Busy = 0x03,
    NoResponse = 0x04,
    CrcError = 0x05,
    AllDataCrcError = 0x06,
    ParameterError = 0x07,
    ResponseDataOverLimit = 0x08, // Also returned on unsupported attr/config ID
    NotSupported = 0x09,
    PartialOperationFailed = 0x0A,
    Unreachable = 0x0B,
};

enum class ConnectionState : uint8_t {
    Disconnected = 0,
    Connecting = 2,
    Connected = 3,
    FailedOrClosed = 4,
    Reconnecting = 5,
};

struct ReconnectPolicy {
    bool enabled = false;
    uint32_t initial_delay_ms = 250;
    uint32_t max_delay_ms = 5000;
    uint32_t max_attempts = 0; // 0 = unlimited until explicit disconnect()
    bool auto_sync_on_reconnect = true;
};

// Wire values for SetDeviceInfoAttr 0x04 & RunInfo ordinal 0x09
enum class AncMode : uint8_t {
    Off = 0x00,          // AncMode.NORMAL
    AncOn = 0x01,        // AncMode.ANC
    Transparency = 0x02, // AncMode.TONG_TOU
    WindResistant = 0x03,// AncMode.KANG_FENG (static only on S40)
    Adaptive = 0x04,     // AncMode.AUTO
};

// Wire values for F2/F3 config 0x000B (S40 UI reverses: visible 1->0x02 Low, 2->0x01 Medium, 3->0x00 High)
enum class AncDepthLevel : uint8_t {
    High = 0x00,   // Visible level 3 (Q14 gain 0x4000)
    Medium = 0x01, // Visible level 2 (Q14 gain 0x2000)
    Low = 0x02,    // Visible level 1 (Q14 gain 0x1000)
};

[[nodiscard]] constexpr uint8_t anc_depth_to_visible_level(AncDepthLevel level) noexcept {
    switch (level) {
        case AncDepthLevel::Low: return 1;
        case AncDepthLevel::Medium: return 2;
        case AncDepthLevel::High: return 3;
    }
    return 3;
}

[[nodiscard]] constexpr AncDepthLevel visible_level_to_anc_depth(uint8_t visible_1_to_3) noexcept {
    if (visible_1_to_3 <= 1) return AncDepthLevel::Low;
    if (visible_1_to_3 == 2) return AncDepthLevel::Medium;
    return AncDepthLevel::High;
}

// Production F2/F3 config 0x0007 EQ modes
enum class EqPreset : uint8_t {
    Default = 0x00,
    Vocal = 0x01,
    Rock = 0x02,
    Classical = 0x03,
    Pop = 0x04,
    Bass = 0x05,
    Subwoofer = 0x06,
    Soft = 0x07,
    Outdoor = 0x08,
    Custom = 0xF0,
};

// S40 v1.0.3.0 Sound Market presets selected by 0x12 N_be16 payload length
enum class SoundMarketPreset : uint8_t {
    None = 0,
    MarketMode6 = 6, // N_be16 = 219 (0x00DB), preamp -7.0 dB
    MarketMode7 = 7, // N_be16 = 242 (0x00F2), preamp -5.0 dB
    MarketMode8 = 8, // N_be16 = 279 (0x0117), preamp -9.0 dB
    MarketMode9 = 9, // N_be16 = 174 (0x00AE), preamp -7.0 dB
};

enum class EqFilterType : uint8_t {
    LowShelf = 0,
    Peak = 1,
    HighShelf = 2,
    LowPass = 3,
    HighPass = 4,
};

struct EqBand {
    EqFilterType type = EqFilterType::Peak;
    uint16_t frequency_hz = 1000;
    float gain_db = 0.0f; // UI typically -12..+12 dB; S40 parses integer dB into int8_t
    float q = 1.0f;
};

struct CustomEqConfig {
    std::string name = "Custom";
    float left_gain_db = 0.0f;
    float right_gain_db = 0.0f;
    int8_t preamp_offset_db = 0; // Optional integer offset applied per-band to compensate S40 mode 5 0 dB global_gain
    std::array<EqBand, 10> bands{};

    static CustomEqConfig neutral_s40();
    static CustomEqConfig neutral() { return neutral_s40(); }
};

// Wire values for SetDeviceInfoAttr 0x0A/0x10 & RunInfo ordinal 0x12
enum class SpatialAudioMode : uint8_t {
    Dynamic = 0x00, // Head-tracked / dynamic
    Static = 0x01,  // Fixed spatial stage
    Off = 0x02,     // DeviceAudioMode.CLOSE
};

// Wire values for SetDeviceInfoAttr 0x0B/0x11 & RunInfo ordinal 0x13
enum class SpatialAudioScene : uint8_t {
    Music = 0x00,  // MusicEq mode 12
    Cinema = 0x01, // MusicEq mode 11
    Game = 0x02,   // MusicEq mode 10
};

enum class TouchGestureTrigger : uint8_t {
    SingleTap = 0,
    DoubleTap = 1,
    TripleTap = 2,
    LongPress = 3,
};

enum class TouchGestureAction : uint8_t {
    VoiceAssistant = 0x00,
    PlayPause = 0x01,
    PreviousTrack = 0x02,
    NextTrack = 0x03,
    VolumeUp = 0x04,
    VolumeDown = 0x05,
    CycleAncMode = 0x06,
    ToggleGameMode = 0x07,
    None = 0xFF,
};

struct TouchGestureMapping {
    bool right_side = false;
    TouchGestureTrigger trigger = TouchGestureTrigger::DoubleTap;
    TouchGestureAction action = TouchGestureAction::PlayPause;
};

struct BatteryTelemetry {
    std::optional<uint8_t> single_percent; // Headset battery (S40, HD01, S35, S30)
    std::optional<uint8_t> left_percent;   // TWS left earbud
    std::optional<uint8_t> right_percent;  // TWS right earbud
    std::optional<uint8_t> case_percent;   // TWS charging case
    bool left_charging = false;
    bool right_charging = false;
    bool case_charging = false;
};

struct ConnectedPeer {
    std::string redacted_address = std::string(kRedactedMacPlaceholder);
    std::array<uint8_t, 6> raw_mac{};
    std::string name;
};

struct DeviceState {
    ConnectionState connection = ConnectionState::Disconnected;
    uint16_t pid = 0x22;
    std::string bluetooth_name = "Haylou S40";
    std::string hardware_version = "1.0";
    std::string firmware_version = "1.0.3.0";
    uint8_t comm_protocol_version = 0;

    BatteryTelemetry battery{};

    AncMode anc_mode = AncMode::Off;
    AncDepthLevel anc_depth = AncDepthLevel::High;
    bool wind_noise_reduction = false;

    EqPreset eq_preset = EqPreset::Default;
    SoundMarketPreset sound_market_preset = SoundMarketPreset::None;
    CustomEqConfig custom_eq = CustomEqConfig::neutral_s40();

    bool ldac_enabled = false;
    bool game_mode_enabled = false;
    SpatialAudioMode spatial_mode = SpatialAudioMode::Off;
    SpatialAudioScene spatial_scene = SpatialAudioScene::Music;

    bool multipoint_enabled = false;
    std::vector<ConnectedPeer> connected_peers;

    bool wear_detection_enabled = false;
    bool wearing_active = false;
    uint16_t auto_off_minutes = 0; // 0 = disabled
    bool find_my_ringing_left = false;
    bool find_my_ringing_right = false;

    std::vector<TouchGestureMapping> gestures;
    bool touch_sleep_mode_enabled = false;
    bool ldac_reboot_pending = false;

    uint64_t state_revision = 0;
    uint32_t pending_optimistic_ops = 0;
    bool last_optimistic_rolled_back = false;
    uint32_t reconnect_attempt = 0;
};

} // namespace phon

#endif // __cplusplus
