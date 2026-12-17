/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/phon_gatt.hpp"
#include "phon/crash_report.hpp"
#include "phon/peq_studio.hpp"
#include "phon/ufw.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_map>

namespace phon {
namespace {

constexpr size_t kMaxFrame = PHON_GATT_MAX_FRAME_SIZE;
constexpr size_t kMaxPayload = PHON_GATT_MAX_PAYLOAD;
constexpr size_t kMaxEvents = 64;
constexpr auto kChannel = TransportChannel::PhonGatt;
constexpr auto kOtaChannel = TransportChannel::PhonOta;

constexpr uint8_t kOpGetDeviceState = PHON_OP_GET_DEVICE_STATE;
constexpr uint8_t kOpSetAncMode = PHON_OP_SET_ANC_MODE;
constexpr uint8_t kOpSetAudioMode = PHON_OP_SET_AUDIO_MODE;
constexpr uint8_t kOpAuracastControl = PHON_OP_AURACAST_CONTROL;
constexpr uint8_t kOpGetCapabilities = PHON_OP_GET_CAPABILITIES;
constexpr uint8_t kOpDeviceName = PHON_OP_DEVICE_NAME;
constexpr uint8_t kOpGetBuildInfo = PHON_OP_GET_BUILD_INFO;
constexpr uint8_t kOpPeqSetPreamp = PHON_OP_PEQ_SET_PREAMP;
constexpr uint8_t kOpPeqSetBandsBatch = PHON_OP_PEQ_SET_BANDS_BATCH;
constexpr uint8_t kOpPeqCommit = PHON_OP_PEQ_COMMIT;
constexpr uint8_t kOpPeqDriverCompToggle = PHON_OP_PEQ_DRIVER_COMP_TOGGLE;
constexpr uint8_t kOpPeqStudioCmd = PHON_OP_PEQ_STUDIO_CMD;
constexpr uint8_t kOpPsychoCfg = PHON_OP_PSYCHO_CFG;
constexpr uint8_t kOpConvolverCmd = PHON_OP_CONVOLVER_CMD;
constexpr uint8_t kOpSleepAndGestureCfg = PHON_OP_SLEEP_AND_GESTURE_CFG;
constexpr uint8_t kOpSmartAncSetCfg = PHON_OP_SMART_ANC_SET_CFG;
constexpr uint8_t kOpSmartAncGetCfg = PHON_OP_SMART_ANC_GET_CFG;
constexpr uint8_t kOpSmartAncGetTelem = PHON_OP_SMART_ANC_GET_TELEM;
constexpr uint8_t kOpFitCalibCmd = PHON_OP_FIT_CALIB_CMD;
constexpr uint8_t kOpMultipointCmd = PHON_OP_MULTIPOINT_CMD;
constexpr uint8_t kOpPairingProtoCmd = PHON_OP_PAIRING_PROTO_CMD;
constexpr uint8_t kOpFindMyCmd = PHON_OP_FIND_MY_CMD;
constexpr uint8_t kOpOtaBegin = PHON_OP_OTA_BEGIN;
constexpr uint8_t kOpOtaData = PHON_OP_OTA_DATA;
constexpr uint8_t kOpOtaFinalize = PHON_OP_OTA_FINALIZE;
constexpr uint8_t kOpOtaRollback = PHON_OP_OTA_ROLLBACK;
constexpr uint8_t kOpRebootMaskromDfu = PHON_OP_REBOOT_MASKROM_DFU;
constexpr uint8_t kOpReadCrashDump = PHON_OP_READ_CRASH_DUMP;
constexpr uint8_t kOpSwitchBank = PHON_OP_SWITCH_BANK;
constexpr uint8_t kOpReadDeviceLogs = PHON_OP_READ_DEVICE_LOGS;
constexpr uint8_t kOpSetCueConfig = PHON_OP_SET_CUE_CONFIG;
constexpr uint8_t kOpGetCueConfig = PHON_OP_GET_CUE_CONFIG;

constexpr uint8_t kStatusOk = PHON_GATT_STATUS_OK;
constexpr uint8_t kStatusErrUnknownOp = PHON_GATT_STATUS_ERR_UNKNOWN_OP;
constexpr uint8_t kStatusErrState = PHON_GATT_STATUS_ERR_STATE;
constexpr uint8_t kStatusPending = PHON_GATT_STATUS_PENDING;

bool should_resequence_peq_slots(std::span<const PhonPeqBand> bands) {
    if (bands.size() <= 1u) {
        return false;
    }
    uint64_t seen = 0u;
    for (const auto& b : bands) {
        if (b.index >= 64u) {
            return false; // Let caller validation reject out-of-range slot indices
        }
        const uint64_t bit = (1ULL << b.index);
        if ((seen & bit) != 0u) {
            return true;
        }
        seen |= bit;
    }
    return false;
}

uint8_t normalize_peq_layer_tag(uint8_t layer) noexcept {
    return (layer >= 1u && layer <= 3u) ? layer : 1u;
}

void apply_delta_bands_to_list(std::vector<PhonPeqBand>& dst,
                               const PhonPeqDeltaRequest& req,
                               bool resequence_slots) {
    if ((req.flags & PhonPeqStudioFlags::ReplaceAll) != 0u) {
        dst.clear();
    }
    for (size_t i = 0; i < req.bands.size(); ++i) {
        PhonPeqBand b = req.bands[i];
        b.index = resequence_slots ? static_cast<uint8_t>(i) : b.index;
        b.layer = normalize_peq_layer_tag(b.layer);
        bool updated = false;
        for (auto& existing : dst) {
            if (existing.index == b.index) {
                existing = b;
                updated = true;
                break;
            }
        }
        if (!updated && dst.size() < 64u) {
            dst.push_back(b);
        }
    }
    std::sort(dst.begin(), dst.end(), [](const PhonPeqBand& a, const PhonPeqBand& b) {
        return a.index < b.index;
    });
}

constexpr uint8_t kEvtOtaWindowAck = PHON_EVT_OTA_WINDOW_ACK;

constexpr uint32_t kOtaRollbackMagicLe = PHON_OTA_ROLLBACK_MAGIC_LE;   // "RBK!"
constexpr uint32_t kMaskromDfuMagicLe = PHON_MASKROM_DFU_MAGIC_LE;    // "DFU!"
constexpr uint32_t kMaxPhonOtaSize = PHON_OTA_MAX_IMAGE_SIZE;
constexpr uint16_t kExpectedChipKey = PHON_OTA_CHIP_KEY_DEFAULT;

constexpr std::array<uint8_t, 8> kPhonOtaMagic = PHON_OTA_MAGIC_INIT;
constexpr std::array<uint8_t, 8> kPhonOtaHwId = PHON_OTA_HW_ID_JL708N_INIT;

uint16_t read16(std::span<const uint8_t> data, size_t offset) {
    return phon_wire_rd_le16(data.data() + offset);
}

uint32_t read32(std::span<const uint8_t> data, size_t offset) {
    return phon_wire_rd_le32(data.data() + offset);
}

uint64_t read64(std::span<const uint8_t> data, size_t offset) {
    uint64_t v = 0;
    for (size_t i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(data[offset + i]) << (i * 8u);
    }
    return v;
}

void append16(std::vector<uint8_t>& data, uint16_t value) {
    data.push_back(static_cast<uint8_t>(value));
    data.push_back(static_cast<uint8_t>(value >> 8u));
}

void append32(std::vector<uint8_t>& data, uint32_t value) {
    for (unsigned shift = 0; shift < 32; shift += 8) {
        data.push_back(static_cast<uint8_t>(value >> shift));
    }
}

uint16_t crc16(std::span<const uint8_t> data) {
    return phon_crc16_ccitt(data.data(), data.size());
}

std::vector<uint8_t> make_frame(uint8_t sequence, uint8_t opcode, std::span<const uint8_t> payload) {
    std::vector<uint8_t> frame{PHON_FRAME_MAGIC_0, PHON_FRAME_MAGIC_1, PHON_PROTO_VER,
                               sequence, opcode,
                               static_cast<uint8_t>(payload.size()),
                               static_cast<uint8_t>(payload.size() >> 8u)};
    frame.insert(frame.end(), payload.begin(), payload.end());
    const uint16_t crc = crc16(frame);
    frame.push_back(static_cast<uint8_t>(crc));
    frame.push_back(static_cast<uint8_t>(crc >> 8u));
    return frame;
}

bool valid_frame(std::span<const uint8_t> data) {
    return data.size() >= PHON_GATT_OVERHEAD_SIZE && data.size() <= kMaxFrame &&
           data[0] == PHON_FRAME_MAGIC_0 && data[1] == PHON_FRAME_MAGIC_1 &&
           data[2] == PHON_PROTO_VER &&
           read16(data, 5) + PHON_GATT_OVERHEAD_SIZE == data.size() &&
           crc16(data.first(data.size() - PHON_GATT_CRC_SIZE)) ==
               read16(data, data.size() - PHON_GATT_CRC_SIZE);
}

bool iequals_ascii(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

Result<PhonCueConfig> decode_cues(std::span<const uint8_t> data) {
    if (data.size() != 6 || data[0] > 1 || data[1] > 100) {
        return Result<PhonCueConfig>::failure(ErrorCode::ProtocolError, "Invalid Phon cue response");
    }
    return Result<PhonCueConfig>::success({data[0] != 0, data[1], read32(data, 2)});
}

Result<PhonAuracastStatus> decode_auracast_status(std::span<const uint8_t> data) {
    if (data.size() != 5 || data[0] > 4) {
        return Result<PhonAuracastStatus>::failure(ErrorCode::ProtocolError, "Invalid Phon Auracast status");
    }
    return Result<PhonAuracastStatus>::success({data[0], read32(data, 1)});
}

Result<PhonPeqStudioState> decode_peq_studio_state(std::span<const uint8_t> data) {
    if (data.size() != 16u || data[1] > 2u || data[2] >= 64u) {
        return Result<PhonPeqStudioState>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ studio state");
    }
    PhonPeqStudioState st{};
    st.flags = data[0];
    st.solo_mode = static_cast<PhonPeqSoloMode>(data[1]);
    st.solo_slot = data[2];
    st.active_band_count = data[3];
    st.preamp_left_db = std::bit_cast<float>(read32(data, 4u));
    st.preamp_right_db = std::bit_cast<float>(read32(data, 8u));
    st.sample_rate_hz = read32(data, 12u);
    if (!std::isfinite(st.preamp_left_db) || !std::isfinite(st.preamp_right_db)) {
        return Result<PhonPeqStudioState>::failure(ErrorCode::ProtocolError, "Non-finite Phon PEQ preamp");
    }
    return Result<PhonPeqStudioState>::success(st);
}

Result<PhonPeqStudioAck> decode_peq_studio_ack(std::span<const uint8_t> data) {
    if (data.size() != 8u) {
        return Result<PhonPeqStudioAck>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ studio ack");
    }
    PhonPeqStudioAck ack{};
    ack.applied_count = data[0];
    ack.active_band_count = data[1];
    ack.flags = data[2];
    ack.sample_rate_hz = read32(data, 4u);
    return Result<PhonPeqStudioAck>::success(ack);
}

std::array<uint8_t, 20> encode_psycho_cfg(const PsychoacousticsConfig& cfg) noexcept {
    std::array<uint8_t, 20> p{};
    uint8_t flags = 0u;
    if (cfg.loudness.enabled) { flags |= (1u << 0); }
    if (cfg.spatial.mid_side_enabled) { flags |= (1u << 1); }
    if (cfg.harmonics.tube_warmth_enabled) { flags |= (1u << 2); }
    if (cfg.harmonics.psycho_bass_enabled) { flags |= (1u << 3); }
    if (cfg.loudness.auto_headroom) { flags |= (1u << 4); }
    if (cfg.spatial.clip_protect) { flags |= (1u << 5); }
    p[0] = flags;
    p[1] = static_cast<uint8_t>(std::clamp<int>(cfg.loudness.reference_spl_db, 60, 95));
    p[2] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.loudness.strength * 100.0f), 0L, 100L));
    p[3] = static_cast<uint8_t>(cfg.spatial.bs2b_preset);
    const uint16_t fcut = std::clamp<uint16_t>(cfg.spatial.crossfeed_fcut_hz, 300u, 2000u);
    p[4] = static_cast<uint8_t>(fcut & 0xFFu);
    p[5] = static_cast<uint8_t>((fcut >> 8u) & 0xFFu);
    p[6] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.spatial.crossfeed_feed_db * 10.0f), 10L, 150L));
    p[7] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.spatial.stereo_width * 100.0f), 0L, 200L));
    p[8] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.harmonics.tube_drive * 100.0f), 0L, 100L));
    p[9] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.harmonics.tube_even_bias * 100.0f), 0L, 100L));
    p[10] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.harmonics.tube_blend * 100.0f), 0L, 100L));
    p[11] = static_cast<uint8_t>(std::clamp<uint16_t>(cfg.harmonics.psycho_bass_cutoff_hz, 40u, 160u));
    p[12] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.harmonics.psycho_bass_blend * 100.0f), 0L, 100L));
    p[13] = static_cast<uint8_t>(std::clamp<long>(std::lround(cfg.harmonics.psycho_bass_drive * 10.0f), 5L, 20L));
    p[14] = cfg.loudness.listening_volume_pct;
    return p;
}

Result<PsychoacousticsConfig> decode_psycho_cfg(std::span<const uint8_t> data) {
    if (data.size() != 20u) {
        return Result<PsychoacousticsConfig>::failure(ErrorCode::ProtocolError, "Invalid Phon psychoacoustics payload");
    }
    PsychoacousticsConfig cfg{};
    cfg.loudness.enabled = (data[0] & (1u << 0)) != 0u;
    cfg.spatial.mid_side_enabled = (data[0] & (1u << 1)) != 0u;
    cfg.harmonics.tube_warmth_enabled = (data[0] & (1u << 2)) != 0u;
    cfg.harmonics.psycho_bass_enabled = (data[0] & (1u << 3)) != 0u;
    cfg.loudness.auto_headroom = (data[0] & (1u << 4)) != 0u;
    cfg.spatial.clip_protect = (data[0] & (1u << 5)) != 0u;
    cfg.loudness.reference_spl_db = data[1];
    cfg.loudness.strength = static_cast<float>(data[2]) / 100.0f;
    cfg.spatial.bs2b_preset = static_cast<Bs2bPreset>(data[3]);
    cfg.spatial.crossfeed_fcut_hz = read16(data, 4u);
    cfg.spatial.crossfeed_feed_db = static_cast<float>(data[6]) / 10.0f;
    cfg.spatial.stereo_width = static_cast<float>(data[7]) / 100.0f;
    cfg.harmonics.tube_drive = static_cast<float>(data[8]) / 100.0f;
    cfg.harmonics.tube_even_bias = static_cast<float>(data[9]) / 100.0f;
    cfg.harmonics.tube_blend = static_cast<float>(data[10]) / 100.0f;
    cfg.harmonics.psycho_bass_cutoff_hz = data[11];
    cfg.harmonics.psycho_bass_blend = static_cast<float>(data[12]) / 100.0f;
    cfg.harmonics.psycho_bass_drive = static_cast<float>(data[13]) / 10.0f;
    cfg.loudness.listening_volume_pct = data[14];
    if (!validate_psychoacoustics_config(cfg).ok()) {
        return Result<PsychoacousticsConfig>::failure(ErrorCode::ProtocolError, "Out-of-range Phon psychoacoustics config");
    }
    return Result<PsychoacousticsConfig>::success(cfg);
}

Result<PhonConvolverStatus> decode_convolver_status(std::span<const uint8_t> data) {
    if (data.size() != 12u || data[0] > 1u || data[1] > 2u || data[2] > 100u) {
        return Result<PhonConvolverStatus>::failure(ErrorCode::ProtocolError, "Invalid Phon convolver status");
    }
    const uint16_t loaded_taps = read16(data, 4u);
    if (data[1] == 0u && loaded_taps != 0u) {
        return Result<PhonConvolverStatus>::failure(ErrorCode::ProtocolError, "Invalid Phon convolver channels");
    }
    PhonConvolverStatus st{};
    st.enabled = (data[0] != 0u);
    st.channels = data[1];
    st.wet_pct = data[2];
    st.gain_db_x10 = static_cast<int8_t>(data[3]);
    st.loaded_taps = loaded_taps;
    st.max_taps = read16(data, 6u);
    st.sample_rate_hz = read32(data, 8u);
    return Result<PhonConvolverStatus>::success(st);
}

bool valid_peripheral_cfg(const PhonPeripheralConfig& c) noexcept {
    return c.idle_to_standby_sec > 0u && c.layflat_to_deep_sec > 0u &&
           c.wom_threshold_mg > 0u && c.gestures_mask <= 0x0Fu &&
           c.palm_hold_ms_x10 >= 10u && c.palm_hold_ms_x10 <= 200u &&
           c.palm_duck_pct <= 100u &&
           static_cast<uint8_t>(c.led_mode) <= 3u &&
           c.led_brightness_pct <= 100u &&
           c.led_color_mask <= 0x03u &&
           c.auto_off_minutes <= 240u;
}

std::array<uint8_t, 16> encode_peripheral_cfg(const PhonPeripheralConfig& c) noexcept {
    std::array<uint8_t, 16> p{};
    p[0] = static_cast<uint8_t>(c.idle_to_standby_sec & 0xFFu);
    p[1] = static_cast<uint8_t>((c.idle_to_standby_sec >> 8u) & 0xFFu);
    p[2] = static_cast<uint8_t>(c.layflat_to_deep_sec & 0xFFu);
    p[3] = static_cast<uint8_t>((c.layflat_to_deep_sec >> 8u) & 0xFFu);
    p[4] = c.wom_threshold_mg;
    p[5] = c.gestures_mask;
    p[6] = c.touch_flags;
    p[7] = c.palm_hold_ms_x10;
    p[8] = c.palm_duck_pct;
    p[9] = static_cast<uint8_t>(c.led_mode);
    p[10] = c.led_brightness_pct;
    p[11] = c.led_color_mask;
    p[12] = c.imu_flags;
    p[13] = c.auto_off_minutes;
    return p;
}

Result<PhonPeripheralConfig> decode_peripheral_cfg(std::span<const uint8_t> data) {
    if (data.size() != 16u) {
        return Result<PhonPeripheralConfig>::failure(ErrorCode::ProtocolError, "Invalid Phon peripheral config payload");
    }
    PhonPeripheralConfig c{};
    c.idle_to_standby_sec = read16(data, 0u);
    c.layflat_to_deep_sec = read16(data, 2u);
    c.wom_threshold_mg = data[4];
    c.gestures_mask = data[5];
    c.touch_flags = data[6];
    c.palm_hold_ms_x10 = data[7];
    c.palm_duck_pct = data[8];
    c.led_mode = static_cast<PhonLedMode>(data[9]);
    c.led_brightness_pct = data[10];
    c.led_color_mask = data[11];
    c.imu_flags = data[12];
    c.auto_off_minutes = data[13];
    if (!valid_peripheral_cfg(c)) {
        return Result<PhonPeripheralConfig>::failure(ErrorCode::ProtocolError, "Out-of-range Phon peripheral config");
    }
    return Result<PhonPeripheralConfig>::success(c);
}

bool valid_pairing_proto_cfg(const PhonPairingProtoConfig& c) noexcept {
    return c.fast_pair_tx_power_dbm >= -100 && c.fast_pair_tx_power_dbm <= 20 &&
           c.swift_pair_interval_ms >= 100u && c.swift_pair_interval_ms <= 2000u &&
           static_cast<uint8_t>(c.swift_pair_icon) <= 1u;
}

std::array<uint8_t, 40> encode_pairing_proto_cfg(const PhonPairingProtoConfig& c) noexcept {
    std::array<uint8_t, 40> p{};
    uint8_t flags = 0u;
    if (c.fast_pair_enabled) { flags |= PhonPairingProtoFlags::FastPairEnabled; }
    if (c.swift_pair_enabled) { flags |= PhonPairingProtoFlags::SwiftPairEnabled; }
    if (c.fast_pair_key_loaded) { flags |= PhonPairingProtoFlags::FastPairKeyLoaded; }
    if (c.fast_pair_discoverable_only) { flags |= PhonPairingProtoFlags::FastPairDiscoverableOnly; }
    p[0] = flags;
    p[1] = c.fast_pair_model_id[0];
    p[2] = c.fast_pair_model_id[1];
    p[3] = c.fast_pair_model_id[2];
    p[4] = static_cast<uint8_t>(c.fast_pair_tx_power_dbm);
    p[5] = static_cast<uint8_t>(c.swift_pair_interval_ms & 0xFFu);
    p[6] = static_cast<uint8_t>((c.swift_pair_interval_ms >> 8u) & 0xFFu);
    p[7] = static_cast<uint8_t>(c.swift_pair_icon);
    const size_t n = std::min<size_t>(c.swift_pair_name.size(), 31u);
    if (n > 0u) {
        std::memcpy(p.data() + 8u, c.swift_pair_name.data(), n);
    }
    return p;
}

Result<PhonPairingProtoConfig> decode_pairing_proto_cfg(std::span<const uint8_t> data) {
    if (data.size() != 40u) {
        return Result<PhonPairingProtoConfig>::failure(
            ErrorCode::ProtocolError, "Invalid Phon pairing protocol payload");
    }
    PhonPairingProtoConfig c{};
    c.fast_pair_enabled = (data[0] & PhonPairingProtoFlags::FastPairEnabled) != 0u;
    c.swift_pair_enabled = (data[0] & PhonPairingProtoFlags::SwiftPairEnabled) != 0u;
    c.fast_pair_key_loaded = (data[0] & PhonPairingProtoFlags::FastPairKeyLoaded) != 0u;
    c.fast_pair_discoverable_only = (data[0] & PhonPairingProtoFlags::FastPairDiscoverableOnly) != 0u;
    c.fast_pair_model_id = {data[1], data[2], data[3]};
    c.fast_pair_tx_power_dbm = static_cast<int8_t>(data[4]);
    c.swift_pair_interval_ms = read16(data, 5u);
    c.swift_pair_icon = static_cast<PhonSwiftPairIcon>(data[7]);
    const char* name_ptr = reinterpret_cast<const char*>(data.data() + 8u);
    c.swift_pair_name.assign(name_ptr, ::strnlen(name_ptr, 32u));
    if (!valid_pairing_proto_cfg(c)) {
        return Result<PhonPairingProtoConfig>::failure(
            ErrorCode::ProtocolError, "Out-of-range Phon pairing protocol config");
    }
    return Result<PhonPairingProtoConfig>::success(std::move(c));
}

bool valid_find_my_beacon_cfg(const PhonFindMyBeaconConfig& c) noexcept {
    const bool valid_rot = (c.key_rotation_min == 0u) ||
                           (c.key_rotation_min >= 15u && c.key_rotation_min <= 240u);
    return c.wake_interval_s >= 30u && c.wake_interval_s <= 3600u &&
           c.burst_duration_s >= 1u && c.burst_duration_s <= 15u &&
           c.beacon_tx_power_dbm >= -40 && c.beacon_tx_power_dbm <= 8 &&
           valid_rot;
}

Result<PhonFindMyState> decode_find_my_state(std::span<const uint8_t> data) {
    if (data.size() != 16u) {
        return Result<PhonFindMyState>::failure(ErrorCode::ProtocolError, "Invalid Phon Find-My state payload");
    }
    PhonFindMyState st{};
    st.siren_active = (data[0] & PhonFindMyFlags::SirenActive) != 0u;
    st.apple_haystack_enabled = (data[0] & PhonFindMyFlags::AppleHaystackEnabled) != 0u;
    st.google_fmdn_enabled = (data[0] & PhonFindMyFlags::GoogleFmdnEnabled) != 0u;
    st.periodic_wake_enabled = (data[0] & PhonFindMyFlags::PeriodicWakeEnabled) != 0u;
    st.apple_key_loaded = (data[0] & PhonFindMyFlags::AppleKeyLoaded) != 0u;
    st.google_key_loaded = (data[0] & PhonFindMyFlags::GoogleKeyLoaded) != 0u;
    st.siren_volume_pct = data[1];
    st.siren_remaining_s = read16(data, 2u);
    st.wake_interval_s = read16(data, 4u);
    st.burst_duration_s = data[6];
    st.beacon_tx_power_dbm = static_cast<int8_t>(data[7]);
    st.key_rotation_min = data[8];
    const bool valid_rot = (st.key_rotation_min == 0u) ||
                           (st.key_rotation_min >= 15u && st.key_rotation_min <= 240u);
    if (st.siren_volume_pct < 10u || st.siren_volume_pct > 100u ||
        st.wake_interval_s < 30u || st.wake_interval_s > 3600u ||
        st.burst_duration_s < 1u || st.burst_duration_s > 15u ||
        st.beacon_tx_power_dbm < -40 || st.beacon_tx_power_dbm > 8 ||
        !valid_rot) {
        return Result<PhonFindMyState>::failure(ErrorCode::ProtocolError, "Out-of-range Phon Find-My state");
    }
    return Result<PhonFindMyState>::success(st);
}

Result<PhonCapabilities> decode_capabilities(std::span<const uint8_t> data) {
    if (data.size() != 16) {
        return Result<PhonCapabilities>::failure(ErrorCode::ProtocolError, "Invalid Phon capabilities payload");
    }
    PhonCapabilities caps{};
    caps.model_id = read16(data, 0);
    caps.hw_rev = data[2];
    caps.max_peq_bands = data[3];
    caps.factory_peq_bands = data[4];
    caps.anc_depth_levels = data[5];
    caps.supported_codecs_mask = data[6];
    caps.reserved = data[7];
    caps.feature_flags = PhonFeatureFlags{read64(data, 8)};
    caps.synthesized_fallback = false;
    return Result<PhonCapabilities>::success(caps);
}

bool valid_smart_anc_config(const PhonSmartAncConfig& cfg) noexcept {
    return static_cast<uint8_t>(cfg.quiet_room_mode) <= 4u &&
           cfg.manual_ff_q14 <= 16384u &&
           cfg.manual_fb_q14 <= 16384u &&
           cfg.quiet_min_fb_pct >= 10u && cfg.quiet_min_fb_pct <= 100u &&
           static_cast<uint8_t>(cfg.wind_mode) <= 2u &&
           cfg.wind_sens <= 100u &&
           static_cast<uint8_t>(cfg.hood_mode) <= 2u &&
           cfg.hood_sens <= 100u &&
           cfg.anti_shock_sens <= 100u &&
           cfg.hum_interval_ms >= 40u && cfg.hum_interval_ms <= 2000u &&
           cfg.hum_max_boost_db_x10 >= 10u && cfg.hum_max_boost_db_x10 <= 60u &&
           cfg.hum_q_x10 >= 20u && cfg.hum_q_x10 <= 100u &&
           static_cast<uint8_t>(cfg.trans_profile) <= 2u &&
           cfg.trans_gain_q14 <= 24576u &&
           cfg.speak_sens <= 100u &&
           cfg.speak_hold_s >= 2u && cfg.speak_hold_s <= 20u &&
           cfg.speak_duck_pct <= 90u;
}

std::vector<uint8_t> encode_smart_anc_config(const PhonSmartAncConfig& cfg) {
    std::vector<uint8_t> out;
    out.reserve(24u);
    out.push_back(static_cast<uint8_t>(cfg.quiet_room_mode));
    append16(out, cfg.manual_ff_q14);
    append16(out, cfg.manual_fb_q14);
    out.push_back(cfg.quiet_min_fb_pct);
    out.push_back(static_cast<uint8_t>(cfg.wind_mode));
    out.push_back(cfg.wind_sens);
    out.push_back(static_cast<uint8_t>(cfg.hood_mode));
    out.push_back(cfg.hood_sens);
    out.push_back(cfg.anti_shock_en ? 1u : 0u);
    out.push_back(cfg.anti_shock_sens);
    out.push_back(cfg.hum_en ? 1u : 0u);
    append16(out, cfg.hum_interval_ms);
    out.push_back(cfg.hum_max_boost_db_x10);
    out.push_back(cfg.hum_q_x10);
    out.push_back(static_cast<uint8_t>(cfg.trans_profile));
    append16(out, cfg.trans_gain_q14);
    out.push_back(cfg.speak_to_chat_en ? 1u : 0u);
    out.push_back(cfg.speak_sens);
    out.push_back(cfg.speak_hold_s);
    out.push_back(cfg.speak_duck_pct);
    return out;
}

Result<PhonSmartAncConfig> decode_smart_anc_config(std::span<const uint8_t> data) {
    if (data.size() != 24u) {
        return Result<PhonSmartAncConfig>::failure(ErrorCode::ProtocolError, "Invalid Phon Smart ANC config length");
    }
    PhonSmartAncConfig cfg{};
    cfg.quiet_room_mode = static_cast<PhonQuietRoomMode>(data[0]);
    cfg.manual_ff_q14 = read16(data, 1);
    cfg.manual_fb_q14 = read16(data, 3);
    cfg.quiet_min_fb_pct = data[5];
    cfg.wind_mode = static_cast<PhonWindMode>(data[6]);
    cfg.wind_sens = data[7];
    cfg.hood_mode = static_cast<PhonHoodMode>(data[8]);
    cfg.hood_sens = data[9];
    cfg.anti_shock_en = (data[10] != 0u);
    cfg.anti_shock_sens = data[11];
    cfg.hum_en = (data[12] != 0u);
    cfg.hum_interval_ms = read16(data, 13);
    cfg.hum_max_boost_db_x10 = data[15];
    cfg.hum_q_x10 = data[16];
    cfg.trans_profile = static_cast<PhonTransProfile>(data[17]);
    cfg.trans_gain_q14 = read16(data, 18);
    cfg.speak_to_chat_en = (data[20] != 0u);
    cfg.speak_sens = data[21];
    cfg.speak_hold_s = data[22];
    cfg.speak_duck_pct = data[23];
    if (!valid_smart_anc_config(cfg)) {
        return Result<PhonSmartAncConfig>::failure(ErrorCode::ProtocolError, "Invalid Phon Smart ANC config values");
    }
    return Result<PhonSmartAncConfig>::success(cfg);
}

Result<PhonFitCalibResult> decode_fit_calib_result(std::span<const uint8_t> data) {
    if (data.size() != 12u) {
        return Result<PhonFitCalibResult>::failure(ErrorCode::ProtocolError, "Invalid Phon Fit calibration result length");
    }
    PhonFitCalibResult res{};
    res.fit_state = static_cast<PhonFitState>(data[0]);
    res.flags = data[1];
    res.max_boost_db_x10 = data[2];
    res.seal_score_l_pct = data[3];
    res.seal_score_r_pct = data[4];
    res.reserved = data[5];
    res.leak_l_db_x10 = static_cast<int16_t>(read16(data, 6));
    res.leak_r_db_x10 = static_cast<int16_t>(read16(data, 8));
    res.applied_comp_l_db_x10 = data[10];
    res.applied_comp_r_db_x10 = data[11];
    return Result<PhonFitCalibResult>::success(res);
}

bool contains_ascii_ci(std::string_view haystack, std::string_view needle) noexcept {
    if (needle.empty() || haystack.size() < needle.size()) {
        return false;
    }
    for (size_t i = 0; i + needle.size() <= haystack.size(); ++i) {
        bool match = true;
        for (size_t j = 0; j < needle.size(); ++j) {
            if (std::tolower(static_cast<unsigned char>(haystack[i + j])) !=
                std::tolower(static_cast<unsigned char>(needle[j]))) {
                match = false;
                break;
            }
        }
        if (match) {
            return true;
        }
    }
    return false;
}

std::optional<ModelId> resolve_known_model(uint16_t raw_model_id, std::string_view local_name) noexcept {
    if (raw_model_id == PHON_BEACON_MODEL_S40) {
        return ModelId::S40;
    }
    // 0x0000 is PHON_BEACON_MODEL_GENERIC (must not collide with ModelId::S35 = 0).
    if (raw_model_id == 0x0000u || raw_model_id == static_cast<uint16_t>(ModelId::Generic)) {
        if (!local_name.empty()) {
            if (const auto* by_name = DeviceRegistry::identify_device(std::nullopt, local_name)) {
                return by_name->model_id;
            }
            if (contains_ascii_ci(local_name, "s40")) {
                return ModelId::S40;
            }
        }
        return (raw_model_id == static_cast<uint16_t>(ModelId::Generic))
            ? std::optional<ModelId>(ModelId::Generic)
            : std::nullopt;
    }
    if (const auto* by_model = DeviceRegistry::find_by_model(static_cast<ModelId>(raw_model_id))) {
        return by_model->model_id;
    }
    if (!local_name.empty()) {
        if (const auto* by_name = DeviceRegistry::identify_device(std::nullopt, local_name)) {
            return by_name->model_id;
        }
    }
    return std::nullopt;
}

} // namespace

DeviceCapabilities PhonCapabilities::to_device_capabilities() const noexcept {
    DeviceCapabilities out{};
    out.supports_single_battery = has_feature(PhonFeatureFlags::SingleBattery);
    out.supports_tws_battery = has_feature(PhonFeatureFlags::TwsBattery);
    out.supports_anc = has_feature(PhonFeatureFlags::AncFixed);
    out.supports_transparency = has_feature(PhonFeatureFlags::AncTransparency);
    out.supports_adaptive_anc = has_feature(PhonFeatureFlags::AncAdaptive);
    out.supports_anc_depth = has_feature(PhonFeatureFlags::AncDepth) && anc_depth_levels > 0;
    out.supports_wind_noise_reduction = has_feature(PhonFeatureFlags::AncWindCancel);
    out.supports_eq_presets = false;
    out.supports_custom_eq_10band = has_feature(PhonFeatureFlags::HwPeq);
    out.supports_sound_market = false;
    out.supports_ldac = supports_codec(PhonCodecMask::Ldac);
    out.supports_spatial_audio = false;
    out.supports_game_mode = false;
    out.supports_multipoint = false;
    out.supports_bluetooth_rename = has_feature(PhonFeatureFlags::DeviceRename);
    out.supports_find_device = false;
    out.supports_factory_reset = false;
    out.supports_touch_gestures = false;
    out.supports_wear_detection = has_feature(PhonFeatureFlags::WearDetection);
    out.supports_auto_off_timer = false;
    out.supports_jieli_ufw_ota = false;
    out.eq_band_count = max_peq_bands;
    return out;
}

bool is_phon_service_uuid(std::string_view uuid) noexcept {
    return iequals_ascii(uuid, kPhonServiceUuid);
}

Result<PhonBeaconInfo> parse_phon_advertisement(
    std::span<const uint8_t> manufacturer_payload_0x464f,
    bool has_phon_service_uuid,
    std::string_view local_name) {
    if (!manufacturer_payload_0x464f.empty()) {
        if (manufacturer_payload_0x464f.size() >= 9 && manufacturer_payload_0x464f[0] == 1u) {
            PhonBeaconInfo info{};
            info.beacon_version = manufacturer_payload_0x464f[0];
            info.model_id = read16(manufacturer_payload_0x464f, 1);
            info.matched_model = resolve_known_model(info.model_id, local_name);
            info.proto_version = manufacturer_payload_0x464f[3];
            info.beacon_flags = manufacturer_payload_0x464f[4];
            const uint8_t raw_bat = manufacturer_payload_0x464f[5];
            if (raw_bat <= 100u) {
                info.battery_percent = raw_bat;
            }
            info.feature_hint_lo16 = read16(manufacturer_payload_0x464f, 6);
            info.reserved = manufacturer_payload_0x464f[8];
            info.has_service_uuid = has_phon_service_uuid;
            info.has_manufacturer_beacon = true;
            info.flavor = FirmwareFlavor::Phon;
            return Result<PhonBeaconInfo>::success(info);
        }
        if (!has_phon_service_uuid) {
            return Result<PhonBeaconInfo>::failure(
                ErrorCode::InvalidArgument,
                "Invalid Phon 0x464F manufacturer beacon payload");
        }
    }

    if (has_phon_service_uuid) {
        PhonBeaconInfo info{};
        info.beacon_version = 1;
        std::optional<ModelId> resolved;
        if (!local_name.empty()) {
            if (const auto* by_name = DeviceRegistry::identify_device(std::nullopt, local_name)) {
                resolved = by_name->model_id;
            } else if (contains_ascii_ci(local_name, "s40")) {
                resolved = ModelId::S40;
            } else {
                resolved = ModelId::Generic;
            }
        } else {
            // Legacy ec817a1f compatibility when service-UUID-only scan carries no local_name
            resolved = ModelId::S40;
        }
        info.model_id = static_cast<uint16_t>(*resolved);
        info.matched_model = (*resolved == ModelId::Generic)
            ? std::optional<ModelId>(ModelId::Generic)
            : resolved;
        info.proto_version = 1;
        info.beacon_flags = PhonBeaconFlags::ConnectableReady;
        info.battery_percent = std::nullopt;
        info.feature_hint_lo16 = 0;
        info.reserved = 0;
        info.has_service_uuid = true;
        info.has_manufacturer_beacon = false;
        info.flavor = FirmwareFlavor::Phon;
        return Result<PhonBeaconInfo>::success(info);
    }

    return Result<PhonBeaconInfo>::failure(
        ErrorCode::InvalidArgument,
        "Advertisement does not contain Phon service UUID or 0x464F beacon");
}

Result<PhonBeaconInfo> parse_phon_advertisement(
    std::span<const uint8_t> manufacturer_payload_0x464f,
    std::span<const std::string_view> advertised_service_uuids,
    std::string_view local_name) {
    bool has_svc = false;
    for (const auto uuid : advertised_service_uuids) {
        if (is_phon_service_uuid(uuid)) {
            has_svc = true;
            break;
        }
    }
    return parse_phon_advertisement(manufacturer_payload_0x464f, has_svc, local_name);
}

PhonCapabilities default_phon_capabilities(ModelId model) noexcept {
    PhonCapabilities caps{};
    caps.model_id = static_cast<uint16_t>(model == ModelId::Unknown ? ModelId::Generic : model);
    caps.hw_rev = 1;
    caps.max_peq_bands = 64;
    caps.factory_peq_bands = 10;
    caps.anc_depth_levels = 3;
    caps.supported_codecs_mask =
        PhonCodecMask::Sbc |
        PhonCodecMask::Aac |
        PhonCodecMask::Ldac |
        PhonCodecMask::HfpMsbc |
        PhonCodecMask::UacPcm;
    caps.reserved = 0;
    caps.feature_flags = PhonFeatureFlags{
        PhonFeatureFlags::SingleBattery |
        PhonFeatureFlags::AncFixed |
        PhonFeatureFlags::AncTransparency |
        PhonFeatureFlags::AncDepth |
        PhonFeatureFlags::AncWindCancel |
        PhonFeatureFlags::HwPeq |
        PhonFeatureFlags::IndependentLrPeq |
        PhonFeatureFlags::FactoryCurveToggle |
        PhonFeatureFlags::AudioModeSwitch |
        PhonFeatureFlags::ImuGestures |
        PhonFeatureFlags::SmartSleepP11 |
        PhonFeatureFlags::CustomCues |
        PhonFeatureFlags::SignedDualbankOta |
        PhonFeatureFlags::CrashDumpRead |
        PhonFeatureFlags::MaskromDfuReboot
    };
    if (model != ModelId::S40 && model != ModelId::Unknown) {
        if (const auto* prof = DeviceRegistry::find_by_model(model)) {
            uint64_t f = PhonFeatureFlags::HwPeq |
                         PhonFeatureFlags::IndependentLrPeq |
                         PhonFeatureFlags::FactoryCurveToggle |
                         PhonFeatureFlags::CustomCues |
                         PhonFeatureFlags::SignedDualbankOta |
                         PhonFeatureFlags::CrashDumpRead |
                         PhonFeatureFlags::MaskromDfuReboot;
            if (prof->capabilities.supports_tws_battery) {
                f |= PhonFeatureFlags::TwsBattery;
            } else {
                f |= PhonFeatureFlags::SingleBattery;
            }
            if (prof->capabilities.supports_anc) {
                f |= PhonFeatureFlags::AncFixed;
            }
            if (prof->capabilities.supports_transparency) {
                f |= PhonFeatureFlags::AncTransparency;
            }
            if (prof->capabilities.supports_adaptive_anc) {
                f |= PhonFeatureFlags::AncAdaptive;
            }
            if (prof->capabilities.supports_anc_depth) {
                f |= PhonFeatureFlags::AncDepth;
            }
            if (prof->capabilities.supports_wind_noise_reduction) {
                f |= PhonFeatureFlags::AncWindCancel;
            }
            if (prof->capabilities.supports_wear_detection) {
                f |= PhonFeatureFlags::WearDetection;
            }
            caps.feature_flags = PhonFeatureFlags{f};
            uint8_t codecs = PhonCodecMask::Sbc | PhonCodecMask::Aac | PhonCodecMask::HfpMsbc;
            if (prof->capabilities.supports_ldac) {
                codecs |= PhonCodecMask::Ldac;
            }
            caps.supported_codecs_mask = codecs;
        }
    }
    caps.synthesized_fallback = true;
    return caps;
}

Result<PhonSmartAncTelemetry> decode_smart_anc_telemetry(std::span<const uint8_t> payload) {
    if (payload.size() != 24u) {
        return Result<PhonSmartAncTelemetry>::failure(
            ErrorCode::ProtocolError, "Invalid Phon Smart ANC telemetry payload");
    }
    PhonSmartAncTelemetry t{};
    t.eff_ff_q14 = read16(payload, 0);
    t.eff_fb_q14 = read16(payload, 2);
    t.ambient_lf_db = static_cast<int8_t>(payload[4]);
    t.ambient_hf_db = static_cast<int8_t>(payload[5]);
    t.wind_level_pct = payload[6];
    t.hood_level_pct = payload[7];
    t.hum_freq_hz = read16(payload, 8);
    t.hum_prominence_db_x10 = payload[10];
    t.state_flags = payload[11];
    t.seal_score_l_pct = payload[12];
    t.seal_score_r_pct = payload[13];
    t.leak_l_db_x10 = static_cast<int16_t>(read16(payload, 14));
    t.leak_r_db_x10 = static_cast<int16_t>(read16(payload, 16));
    t.fit_comp_l_db_x10 = payload[18];
    t.fit_comp_r_db_x10 = payload[19];
    t.dma_frames = read32(payload, 20);
    return Result<PhonSmartAncTelemetry>::success(t);
}

Result<PhonMultipointState> decode_multipoint_state(std::span<const uint8_t> payload) {
    if (payload.size() < 4u) {
        return Result<PhonMultipointState>::failure(
            ErrorCode::ProtocolError, "Truncated Phon multipoint payload");
    }
    const uint8_t en = payload[0];
    const uint8_t policy = payload[1];
    const uint8_t active_slot = payload[2];
    const uint8_t count = payload[3];
    if (en > 1u || policy > 2u || (active_slot > 1u && active_slot != 0xFFu) ||
        count > 2u || payload.size() != 4u + static_cast<size_t>(count) * 36u) {
        return Result<PhonMultipointState>::failure(
            ErrorCode::ProtocolError, "Invalid Phon multipoint state payload");
    }
    PhonMultipointState st{};
    st.enabled = (en != 0u);
    st.policy = static_cast<PhonMultipointPolicy>(policy);
    st.active_slot = active_slot;
    st.hosts.reserve(count);
    for (uint8_t i = 0; i < count; ++i) {
        const size_t base = 4u + static_cast<size_t>(i) * 36u;
        PhonMultipointHost h{};
        std::copy_n(payload.begin() + static_cast<std::ptrdiff_t>(base), 6u, h.mac.begin());
        h.flags = payload[base + 6u];
        h.rssi_dbm = static_cast<int8_t>(payload[base + 7u]);
        const char* nptr = reinterpret_cast<const char*>(payload.data() + base + 8u);
        h.name.assign(nptr, ::strnlen(nptr, 28u));
        st.hosts.push_back(std::move(h));
    }
    return Result<PhonMultipointState>::success(std::move(st));
}

Result<PhonOtaImageInfo> verify_phonota_bytes(std::span<const uint8_t> phonota_bytes) {
    if (phonota_bytes.size() <= PHON_OTA_CONTAINER_HDR_BYTES) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "PHONOTA image too short");
    }
    if (!std::equal(kPhonOtaMagic.begin(), kPhonOtaMagic.end(), phonota_bytes.begin()) ||
        !std::equal(kPhonOtaHwId.begin(), kPhonOtaHwId.end(), phonota_bytes.begin() + 8)) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA magic or hardware ID");
    }

    const uint32_t image_size = read32(phonota_bytes, 20);
    if (image_size == 0u || image_size > kMaxPhonOtaSize ||
        static_cast<size_t>(image_size) != phonota_bytes.size() - PHON_OTA_CONTAINER_HDR_BYTES) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA payload length");
    }

    const uint16_t declared_hdr_crc = read16(phonota_bytes, PHON_OTA_HDR_CRC_COVER_BYTES);
    if (crc16_xmodem(phonota_bytes.subspan(0, PHON_OTA_HDR_CRC_COVER_BYTES), 0x0000u) != declared_hdr_crc) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA header CRC");
    }

    const auto ciphertext = phonota_bytes.subspan(PHON_OTA_CONTAINER_HDR_BYTES);
    const uint16_t encrypted_crc = read16(phonota_bytes, 24);
    if (crc16_xmodem(ciphertext, 0x0000u) != encrypted_crc) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA ciphertext CRC");
    }

    const uint16_t chip_key = read16(phonota_bytes, 28);
    if (chip_key != kExpectedChipKey) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Unexpected PHONOTA flash cipher key");
    }

    const uint16_t declared_plain_crc = read16(phonota_bytes, 26);
    const auto plaintext = jl_sector_crypt(ciphertext, chip_key, 0);
    if (crc16_xmodem(plaintext, 0x0000u) != declared_plain_crc) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA plaintext CRC");
    }

    const auto digest = sha256_bytes(ciphertext);
    if (!std::equal(digest.begin(), digest.end(), phonota_bytes.begin() + 32)) {
        return Result<PhonOtaImageInfo>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA ciphertext SHA-256");
    }

    PhonOtaImageInfo info{};
    info.image_size = image_size;
    info.encrypted_crc16 = encrypted_crc;
    info.plaintext_crc16 = declared_plain_crc;
    info.chip_key = chip_key;
    info.sha256 = digest;
    std::copy_n(phonota_bytes.begin() + 64, 64, info.ecdsa_signature.begin());
    info.has_signature = std::any_of(info.ecdsa_signature.begin(), info.ecdsa_signature.end(),
                                     [](uint8_t b) { return b != 0; });
    info.ciphertext.assign(ciphertext.begin(), ciphertext.end());
    return Result<PhonOtaImageInfo>::success(std::move(info));
}

struct PhonGattClient::State {
    struct OptimisticMutation {
        enum class Kind : uint8_t {
            Anc,
            AudioMode,
            SmartAncConfig,
            CueConfig,
            PeqStudio,
            Psychoacoustics,
            ConvolverParams,
            PeripheralConfig,
            MultipointConfig,
            MultipointSwitchActive,
            PairingProtoConfig,
            FindMySiren,
            FindMyBeaconConfig,
        };
        uint64_t id = 0;
        Kind kind = Kind::Anc;
        bool superseded = false;
        bool peq_has_preamp = false;
        PhonAncMode anc_mode = PhonAncMode::Off;
        PhonAncDepth anc_depth = PhonAncDepth::Mild;
        bool anc_wind = false;
        PhonAudioMode audio_mode = PhonAudioMode::ClassicLdac;
        PhonSmartAncConfig smart_anc{};
        PhonCueConfig cue{};
        PhonPeqStudioState peq_studio{};
        PsychoacousticsConfig psycho{};
        bool conv_enabled = false;
        uint8_t conv_wet_pct = 100;
        int8_t conv_gain_db_x10 = 0;
        PhonPeripheralConfig peripheral{};
        bool mp_enabled = true;
        PhonMultipointPolicy mp_policy = PhonMultipointPolicy::CallPriority;
        uint8_t mp_active_slot = 0;
        PhonPairingProtoConfig pairing_proto{};
        bool findmy_siren_active = false;
        uint8_t findmy_siren_vol = 90;
        uint8_t findmy_siren_timeout_s = 0;
        PhonFindMyBeaconConfig findmy_beacon{};
    };

    struct AsyncJob {
        OptimisticMutation::Kind kind = OptimisticMutation::Kind::Anc;
        uint64_t mutation_id = 0;
        uint32_t timeout_ms = 3000;
        PhonAncMode anc_mode = PhonAncMode::Off;
        PhonAncDepth anc_depth = PhonAncDepth::Mild;
        bool anc_wind = false;
        PhonAudioMode audio_mode = PhonAudioMode::ClassicLdac;
        PhonSmartAncConfig smart_anc{};
        PhonCueConfig cue{};
        PsychoacousticsConfig psycho{};
        bool conv_enabled = false;
        uint8_t conv_wet_pct = 100;
        int8_t conv_gain_db_x10 = 0;
        PhonPeripheralConfig peripheral{};
        bool mp_enabled = true;
        PhonMultipointPolicy mp_policy = PhonMultipointPolicy::CallPriority;
        uint8_t mp_active_slot = 0;
        PhonPairingProtoConfig pairing_proto{};
        bool findmy_siren_active = false;
        uint8_t findmy_siren_vol = 90;
        uint8_t findmy_siren_timeout_s = 0;
        PhonFindMyBeaconConfig findmy_beacon{};
    };

    std::mutex mutex;
    std::recursive_mutex request_mutex;
    std::condition_variable response_ready;
    std::condition_variable worker_cv;
    std::condition_variable flush_cv;
    std::atomic<bool> ota_in_flight{false};
    std::atomic<bool> ota_cancel_requested{false};
    std::atomic<bool> convolver_upload_in_flight{false};

    bool connected = false;
    bool adapter_available = true;
    PhonConnectionPhase connection_phase = PhonConnectionPhase::Disconnected;
    std::string device_address;
    std::string last_device_address;
    bool user_disconnected = false;
    uint64_t epoch = 0;
    uint8_t sequence = 0;
    bool waiting = false;
    uint8_t waiting_sequence = 0;
    uint8_t waiting_opcode = 0;
    std::optional<std::vector<uint8_t>> response;
    bool invalid_response = false;
    std::deque<PhonEvent> events;
    PhonCachedReadFallback cached_read_cb;
    uint32_t cached_read_delay_ms = 1000;
    std::unordered_map<std::string, PhonCapabilities> capabilities_cache;
    bool waiting_ota_window_ack = false;
    uint32_t target_ota_window_offset = 0;
    bool ota_window_ack_seen = false;

    // Reactive cache & optimistic projection state
    bool optimistic_enabled = true;
    PhonReconnectPolicy reconnect_policy{};
    uint32_t reconnect_attempt = 0;
    bool reconnect_needed = false;
    bool reconnect_immediate = false;

    bool has_confirmed_device_state = false;
    PhonDeviceState confirmed_device_state{};
    bool has_confirmed_smart_anc = false;
    PhonSmartAncConfig confirmed_smart_anc{};
    bool has_confirmed_smart_anc_telem = false;
    PhonSmartAncTelemetry confirmed_smart_anc_telem{};
    bool has_confirmed_cue = false;
    PhonCueConfig confirmed_cue{};
    bool has_confirmed_peq_studio = false;
    PhonPeqStudioState confirmed_peq_studio{};
    bool has_confirmed_psycho = false;
    PsychoacousticsConfig confirmed_psycho{};
    bool has_confirmed_convolver = false;
    PhonConvolverStatus confirmed_convolver{};
    bool has_confirmed_peripheral = false;
    PhonPeripheralConfig confirmed_peripheral{};
    bool has_confirmed_multipoint = false;
    PhonMultipointState confirmed_multipoint{};
    bool has_confirmed_pairing_proto = false;
    PhonPairingProtoConfig confirmed_pairing_proto{};
    bool has_confirmed_find_my = false;
    PhonFindMyState confirmed_find_my{};
    bool has_confirmed_device_name = false;
    std::string confirmed_device_name;
    bool has_confirmed_build_info = false;
    PhonBuildInfo confirmed_build_info{};

    // Latest-Wins Conflated PEQ Transmitter (max 1 in-flight, 1 merged pending slot)
    bool peq_conflated_pending = false;
    PhonPeqDeltaRequest peq_conflated_slot{};
    uint32_t peq_conflated_timeout_ms = 2000;
    uint64_t peq_conflated_mutation_id = 0;
    uint64_t peq_conflated_tx_counter = 0;

    uint64_t next_mutation_id = 1;
    std::vector<OptimisticMutation> active_mutations;
    uint64_t state_revision = 0;
    bool last_mutation_rolled_back = false;
    ErrorCode last_error_code = ErrorCode::Ok;
    std::string last_error_message;
    PhonSnapshotCallback snapshot_cb;

    // Background worker (lazy-started for async connect/sync/optimistic/reconnect)
    std::thread worker_thread;
    bool worker_started = false;
    bool shutdown = false;
    bool pending_connect = false;
    std::string pending_connect_addr;
    bool pending_connect_auto_sync = true;
    bool pending_sync = false;
    uint32_t pending_sync_timeout_ms = 3000;
    std::deque<AsyncJob> pending_jobs;

    void remove_mutation_locked(uint64_t id) {
        if (id == 0u) { return; }
        active_mutations.erase(
            std::remove_if(active_mutations.begin(), active_mutations.end(),
                           [id](const OptimisticMutation& m) { return m.id == id; }),
            active_mutations.end());
    }

    void supersede_kind_locked(OptimisticMutation::Kind kind) {
        for (auto& m : active_mutations) {
            if (m.kind == kind) {
                m.superseded = true;
            }
        }
    }

    void cancel_queued_and_supersede_active_locked(OptimisticMutation::Kind kind) {
        for (auto it = pending_jobs.begin(); it != pending_jobs.end();) {
            if (it->kind == kind) {
                remove_mutation_locked(it->mutation_id);
                it = pending_jobs.erase(it);
            } else {
                ++it;
            }
        }
        supersede_kind_locked(kind);
    }

    bool pop_mutation_check_superseded_locked(uint64_t id) {
        bool was_superseded = false;
        if (id != 0u) {
            for (auto it = active_mutations.begin(); it != active_mutations.end(); ++it) {
                if (it->id == id) {
                    was_superseded = it->superseded;
                    active_mutations.erase(it);
                    break;
                }
            }
        }
        if (pending_jobs.empty() && !peq_conflated_pending && active_mutations.empty()) {
            flush_cv.notify_all();
        }
        return was_superseded;
    }

    void reset_confirmed_state_locked() {
        device_address.clear();
        capabilities_cache.clear();
        events.clear();
        pending_sync = false;
        pending_jobs.clear();
        peq_conflated_pending = false;
        peq_conflated_slot = PhonPeqDeltaRequest{};
        peq_conflated_mutation_id = 0;
        active_mutations.clear();
        last_mutation_rolled_back = false;
        waiting_ota_window_ack = false;
        target_ota_window_offset = 0;
        ota_window_ack_seen = false;

        has_confirmed_device_state = false;
        confirmed_device_state = {};
        has_confirmed_smart_anc = false;
        confirmed_smart_anc = {};
        has_confirmed_smart_anc_telem = false;
        confirmed_smart_anc_telem = {};
        has_confirmed_cue = false;
        confirmed_cue = {};
        has_confirmed_peq_studio = false;
        confirmed_peq_studio = {};
        has_confirmed_psycho = false;
        confirmed_psycho = {};
        has_confirmed_convolver = false;
        confirmed_convolver = {};
        has_confirmed_peripheral = false;
        confirmed_peripheral = {};
        has_confirmed_multipoint = false;
        confirmed_multipoint = {};
        has_confirmed_pairing_proto = false;
        confirmed_pairing_proto = {};
        has_confirmed_find_my = false;
        confirmed_find_my = {};
        has_confirmed_device_name = false;
        confirmed_device_name.clear();
        has_confirmed_build_info = false;
        confirmed_build_info = {};
    }

    bool apply_event_locked(uint8_t event_id, std::span<const uint8_t> body) {
        switch (event_id) {
            case PhonEventIds::BatteryChanged:
                if (body.size() >= 4u && body[0] <= 100u) {
                    confirmed_device_state.battery_percent = body[0];
                    confirmed_device_state.battery_mv = read16(body, 1u);
                    confirmed_device_state.charging_flags = body[3];
                    has_confirmed_device_state = true;
                    return true;
                }
                return false;
            case PhonEventIds::AncModeChanged:
                if (body.size() >= 3u && body[0] <= 3u && body[1] >= 1u && body[1] <= 3u && body[2] <= 1u) {
                    confirmed_device_state.anc_mode = static_cast<PhonAncMode>(body[0]);
                    confirmed_device_state.anc_depth = static_cast<PhonAncDepth>(body[1]);
                    confirmed_device_state.wind_noise_cancel = (body[2] != 0u);
                    has_confirmed_device_state = true;
                    return true;
                }
                return false;
            case PhonEventIds::AudioModeChanged:
                if (body.size() >= 6u && body[0] <= 3u) {
                    confirmed_device_state.audio_mode = static_cast<PhonAudioMode>(body[0]);
                    confirmed_device_state.codec = body[1];
                    confirmed_device_state.sample_rate_hz = read32(body, 2u);
                    has_confirmed_device_state = true;
                    return true;
                }
                return false;
            case PhonEventIds::AuracastState:
                if (body.size() >= 5u && body[0] <= 4u) {
                    confirmed_device_state.auracast_state = body[0];
                    confirmed_device_state.broadcast_id = read32(body, 1u);
                    has_confirmed_device_state = true;
                    return true;
                }
                return false;
            case PhonEventIds::SleepTierChanged:
                if (body.size() >= 1u) {
                    confirmed_device_state.sleep_tier = body[0];
                    has_confirmed_device_state = true;
                    return true;
                }
                return false;
            case PhonEventIds::SmartAncState: {
                auto telem = decode_smart_anc_telemetry(body);
                if (telem.ok()) {
                    confirmed_smart_anc_telem = *telem.value;
                    has_confirmed_smart_anc_telem = true;
                    return true;
                }
                return false;
            }
            case PhonEventIds::MultipointChanged: {
                auto mp = decode_multipoint_state(body);
                if (mp.ok()) {
                    confirmed_multipoint = std::move(*mp.value);
                    has_confirmed_multipoint = true;
                    return true;
                }
                return false;
            }
            default:
                return false;
        }
    }

    PhonSessionSnapshot build_snapshot_locked() const {
        PhonSessionSnapshot snap{};
        snap.connection = connection_phase;
        snap.address = !device_address.empty() ? device_address : last_device_address;
        snap.has_device_state = has_confirmed_device_state;
        snap.device_state = confirmed_device_state;
        snap.has_smart_anc_config = has_confirmed_smart_anc;
        snap.smart_anc_config = confirmed_smart_anc;
        snap.has_smart_anc_telemetry = has_confirmed_smart_anc_telem;
        snap.smart_anc_telemetry = confirmed_smart_anc_telem;
        snap.has_cue_config = has_confirmed_cue;
        snap.cue_config = confirmed_cue;
        snap.has_peq_studio_state = has_confirmed_peq_studio;
        snap.peq_studio_state = confirmed_peq_studio;
        snap.has_psychoacoustics = has_confirmed_psycho;
        snap.psychoacoustics = confirmed_psycho;
        snap.has_convolver_status = has_confirmed_convolver;
        snap.convolver_status = confirmed_convolver;
        snap.has_peripheral_config = has_confirmed_peripheral;
        snap.peripheral_config = confirmed_peripheral;
        snap.has_multipoint_state = has_confirmed_multipoint;
        snap.multipoint_state = confirmed_multipoint;
        snap.has_pairing_proto_config = has_confirmed_pairing_proto;
        snap.pairing_proto_config = confirmed_pairing_proto;
        snap.has_find_my_state = has_confirmed_find_my;
        snap.find_my_state = confirmed_find_my;
        snap.has_device_name = has_confirmed_device_name;
        snap.device_name = confirmed_device_name;
        snap.has_build_info = has_confirmed_build_info;
        snap.build_info = confirmed_build_info;

        for (const auto& m : active_mutations) {
            if (m.superseded) {
                continue;
            }
            switch (m.kind) {
                case OptimisticMutation::Kind::Anc:
                    snap.has_device_state = true;
                    snap.device_state.anc_mode = m.anc_mode;
                    snap.device_state.anc_depth = m.anc_depth;
                    snap.device_state.wind_noise_cancel = m.anc_wind;
                    break;
                case OptimisticMutation::Kind::AudioMode:
                    snap.has_device_state = true;
                    snap.device_state.audio_mode = m.audio_mode;
                    break;
                case OptimisticMutation::Kind::SmartAncConfig:
                    snap.has_smart_anc_config = true;
                    snap.smart_anc_config = m.smart_anc;
                    break;
                case OptimisticMutation::Kind::CueConfig:
                    snap.has_cue_config = true;
                    snap.cue_config = m.cue;
                    break;
                case OptimisticMutation::Kind::PeqStudio:
                    snap.has_peq_studio_state = true;
                    snap.peq_studio_state = m.peq_studio;
                    break;
                case OptimisticMutation::Kind::Psychoacoustics:
                    snap.has_psychoacoustics = true;
                    snap.psychoacoustics = m.psycho;
                    break;
                case OptimisticMutation::Kind::ConvolverParams:
                    snap.has_convolver_status = true;
                    snap.convolver_status.enabled = m.conv_enabled;
                    snap.convolver_status.wet_pct = m.conv_wet_pct;
                    snap.convolver_status.gain_db_x10 = m.conv_gain_db_x10;
                    break;
                case OptimisticMutation::Kind::PeripheralConfig:
                    snap.has_peripheral_config = true;
                    snap.peripheral_config = m.peripheral;
                    break;
                case OptimisticMutation::Kind::MultipointConfig:
                    snap.has_multipoint_state = true;
                    snap.multipoint_state.enabled = m.mp_enabled;
                    snap.multipoint_state.policy = m.mp_policy;
                    break;
                case OptimisticMutation::Kind::MultipointSwitchActive:
                    snap.has_multipoint_state = true;
                    snap.multipoint_state.active_slot = m.mp_active_slot;
                    for (size_t i = 0; i < snap.multipoint_state.hosts.size(); ++i) {
                        if (i == m.mp_active_slot) {
                            snap.multipoint_state.hosts[i].flags |= PhonMultipointHostFlags::ActiveAudioSource;
                        } else {
                            snap.multipoint_state.hosts[i].flags &=
                                static_cast<uint8_t>(~PhonMultipointHostFlags::ActiveAudioSource);
                        }
                    }
                    break;
                case OptimisticMutation::Kind::PairingProtoConfig:
                    snap.has_pairing_proto_config = true;
                    snap.pairing_proto_config = m.pairing_proto;
                    snap.pairing_proto_config.fast_pair_key_loaded = confirmed_pairing_proto.fast_pair_key_loaded;
                    break;
                case OptimisticMutation::Kind::FindMySiren:
                    snap.has_find_my_state = true;
                    snap.find_my_state.siren_active = m.findmy_siren_active;
                    snap.find_my_state.siren_volume_pct = m.findmy_siren_vol;
                    if (!m.findmy_siren_active) {
                        snap.find_my_state.siren_remaining_s = 0u;
                    } else if (m.findmy_siren_timeout_s > 0u) {
                        snap.find_my_state.siren_remaining_s = m.findmy_siren_timeout_s;
                    } else {
                        snap.find_my_state.siren_remaining_s = 60u;
                    }
                    break;
                case OptimisticMutation::Kind::FindMyBeaconConfig:
                    snap.has_find_my_state = true;
                    snap.find_my_state.apple_haystack_enabled = m.findmy_beacon.apple_haystack_enabled;
                    snap.find_my_state.google_fmdn_enabled = m.findmy_beacon.google_fmdn_enabled;
                    snap.find_my_state.periodic_wake_enabled = m.findmy_beacon.periodic_wake_enabled;
                    snap.find_my_state.wake_interval_s = m.findmy_beacon.wake_interval_s;
                    snap.find_my_state.burst_duration_s = m.findmy_beacon.burst_duration_s;
                    snap.find_my_state.beacon_tx_power_dbm = m.findmy_beacon.beacon_tx_power_dbm;
                    snap.find_my_state.key_rotation_min = m.findmy_beacon.key_rotation_min;
                    break;
            }
        }

        snap.state_revision = state_revision;
        snap.pending_mutations = static_cast<uint32_t>(active_mutations.size());
        snap.last_mutation_rolled_back = last_mutation_rolled_back;
        snap.last_error_code = last_error_code;
        snap.last_error_message = last_error_message;
        snap.reconnect_attempt = reconnect_attempt;
        return snap;
    }
};

PhonGattClient::PhonGattClient(std::shared_ptr<ITransport> transport)
    : state_(std::make_shared<State>()), transport_(std::move(transport)) {
    if (!transport_) { return; }
    std::weak_ptr<State> weak = state_;
    transport_->set_rx_callback([weak](TransportChannel channel, std::span<const uint8_t> frame) {
        auto state = weak.lock();
        if (!state || channel != kChannel) { return; }
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        bool should_emit = false;
        {
            std::lock_guard lock(state->mutex);
            if (!state->connected) { return; }
            const bool matches = frame.size() >= 5 && state->waiting &&
                                 frame[3] == state->waiting_sequence &&
                                 frame[4] == static_cast<uint8_t>(state->waiting_opcode | 0x80u);
            if (!valid_frame(frame)) {
                if (matches) {
                    state->invalid_response = true;
                    state->response_ready.notify_all();
                }
                return;
            }
            if (frame[4] == 0x7f && frame.size() >= 10) {
                if (frame[7] == kEvtOtaWindowAck && frame.size() >= 16 && state->waiting_ota_window_ack) {
                    const uint32_t rx_off = read32(frame, 8);
                    const uint8_t ack_status = frame[12];
                    if (ack_status == 0 && rx_off >= state->target_ota_window_offset) {
                        state->ota_window_ack_seen = true;
                        state->response_ready.notify_all();
                    }
                }
                if (state->events.size() == kMaxEvents) { state->events.pop_front(); }
                std::vector<uint8_t> body(frame.begin() + 8, frame.end() - 2);
                const bool cache_changed = state->apply_event_locked(frame[7], body);
                state->events.push_back({frame[3], frame[7], std::move(body)});
                if (cache_changed) {
                    ++state->state_revision;
                    if (state->snapshot_cb) {
                        snap = state->build_snapshot_locked();
                        cb = state->snapshot_cb;
                        should_emit = true;
                    }
                }
            } else if (matches && !state->response && !state->invalid_response) {
                state->response.emplace(frame.begin() + 7, frame.end() - 2);
                state->response_ready.notify_all();
            }
        }
        if (should_emit && cb) {
            cb(snap);
        }
    });
    transport_->set_state_callback([this, weak](TransportChannel channel, bool connected, std::string_view) {
        auto state = weak.lock();
        if (!state || channel != kChannel || connected) { return; }
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        bool should_emit = false;
        {
            std::lock_guard lock(state->mutex);
            const bool was_connected = state->connected;
            state->connected = false;
            ++state->epoch;
            state->ota_cancel_requested.store(true);
            state->reset_confirmed_state_locked();
            const bool should_reconnect =
                state->adapter_available && !state->shutdown && !state->user_disconnected &&
                state->reconnect_policy.enabled && !state->last_device_address.empty();
            if (should_reconnect) {
                state->connection_phase = PhonConnectionPhase::Reconnecting;
                state->reconnect_needed = true;
                state->reconnect_attempt = 0;
                ensure_worker_started_locked();
                state->worker_cv.notify_all();
            } else {
                state->connection_phase = PhonConnectionPhase::Disconnected;
            }
            if (was_connected || should_reconnect) {
                ++state->state_revision;
                if (state->snapshot_cb) {
                    snap = state->build_snapshot_locked();
                    cb = state->snapshot_cb;
                    should_emit = true;
                }
            }
        }
        state->response_ready.notify_all();
        state->flush_cv.notify_all();
        if (should_emit && cb) {
            cb(snap);
        }
    });
}

PhonGattClient::~PhonGattClient() {
    {
        std::lock_guard lock(state_->mutex);
        state_->shutdown = true;
        state_->user_disconnected = true;
        state_->reconnect_needed = false;
        state_->pending_connect = false;
        state_->pending_sync = false;
        state_->pending_jobs.clear();
        state_->peq_conflated_pending = false;
        state_->peq_conflated_slot.bands.clear();
        state_->peq_conflated_mutation_id = 0;
        state_->active_mutations.clear();
        state_->snapshot_cb = {};
    }
    state_->worker_cv.notify_all();
    state_->flush_cv.notify_all();
    disconnect();
    if (state_->worker_thread.joinable()) {
        state_->worker_thread.join();
    }
    if (transport_) {
        transport_->set_rx_callback({});
        transport_->set_state_callback({});
    }
}

void PhonGattClient::ensure_worker_started_locked() {
    if (state_->worker_started || state_->shutdown) {
        return;
    }
    state_->worker_started = true;
    state_->worker_thread = std::thread([this]() { worker_loop(); });
}

void PhonGattClient::worker_loop() {
    uint32_t backoff_ms = 250u;
    while (true) {
        bool do_connect = false;
        std::string connect_addr;
        bool connect_auto_sync = true;
        bool do_sync = false;
        uint32_t sync_timeout_ms = 3000u;
        bool do_peq_conflated = false;
        PhonPeqDeltaRequest peq_req{};
        uint32_t peq_timeout_ms = 2000u;
        uint64_t peq_mutation_id = 0;
        std::optional<State::AsyncJob> job;
        bool do_reconnect = false;
        bool auto_sync_on_reconnect = true;

        {
            std::unique_lock lock(state_->mutex);
            state_->worker_cv.wait(lock, [&]() {
                const bool mut_busy = state_->ota_in_flight.load() || state_->convolver_upload_in_flight.load();
                return state_->shutdown ||
                       (state_->adapter_available &&
                        (state_->pending_connect ||
                         (!mut_busy && (state_->peq_conflated_pending || state_->pending_sync ||
                                        !state_->pending_jobs.empty())) ||
                         state_->reconnect_needed));
            });
            if (state_->shutdown) {
                return;
            }
            if (!state_->adapter_available) {
                state_->reconnect_needed = false;
                continue;
            }
            if (state_->pending_connect) {
                do_connect = true;
                connect_addr = state_->pending_connect_addr;
                connect_auto_sync = state_->pending_connect_auto_sync;
                state_->pending_connect = false;
                state_->reconnect_needed = false;
            } else if (!state_->ota_in_flight.load() && !state_->convolver_upload_in_flight.load() &&
                       state_->peq_conflated_pending) {
                do_peq_conflated = true;
                peq_req = std::move(state_->peq_conflated_slot);
                state_->peq_conflated_slot = PhonPeqDeltaRequest{};
                peq_timeout_ms = state_->peq_conflated_timeout_ms;
                peq_mutation_id = state_->peq_conflated_mutation_id;
                state_->peq_conflated_mutation_id = 0;
                state_->peq_conflated_pending = false;
                ++state_->peq_conflated_tx_counter;
            } else if (!state_->ota_in_flight.load() && !state_->convolver_upload_in_flight.load() &&
                       !state_->pending_jobs.empty()) {
                job = std::move(state_->pending_jobs.front());
                state_->pending_jobs.pop_front();
            } else if (!state_->ota_in_flight.load() && !state_->convolver_upload_in_flight.load() &&
                       state_->pending_sync) {
                do_sync = true;
                sync_timeout_ms = state_->pending_sync_timeout_ms;
                state_->pending_sync = false;
            } else if (state_->reconnect_needed) {
                const uint32_t init_ms = std::max<uint32_t>(10u, state_->reconnect_policy.initial_delay_ms);
                const uint32_t max_ms = std::max<uint32_t>(init_ms, state_->reconnect_policy.max_delay_ms);
                if (state_->reconnect_attempt == 0u) {
                    backoff_ms = init_ms;
                }
                const bool immediate = state_->reconnect_immediate;
                state_->reconnect_immediate = false;
                if (!immediate && backoff_ms > 0u) {
                    state_->worker_cv.wait_for(lock, std::chrono::milliseconds(backoff_ms), [&]() {
                        return state_->shutdown || !state_->adapter_available || !state_->reconnect_needed ||
                               state_->reconnect_immediate || state_->pending_connect;
                    });
                }
                if (state_->shutdown) {
                    return;
                }
                if (!state_->adapter_available || !state_->reconnect_needed || state_->pending_connect) {
                    continue;
                }
                const uint32_t max_attempts = state_->reconnect_policy.max_attempts;
                if (max_attempts > 0u && state_->reconnect_attempt >= max_attempts) {
                    state_->reconnect_needed = false;
                    state_->connection_phase = PhonConnectionPhase::Disconnected;
                    ++state_->state_revision;
                    auto snap = state_->build_snapshot_locked();
                    auto cb = state_->snapshot_cb;
                    lock.unlock();
                    if (cb) { cb(snap); }
                    continue;
                }
                ++state_->reconnect_attempt;
                connect_addr = state_->last_device_address;
                auto_sync_on_reconnect = state_->reconnect_policy.auto_sync_on_reconnect;
                do_reconnect = !connect_addr.empty();
                backoff_ms = std::min<uint32_t>(max_ms, backoff_ms * 2u);
            }
        }

        if (do_connect) {
            auto r = connect_internal(connect_addr, false);
            if (r.ok() && connect_auto_sync) {
                (void)hydrate_full_session(3000u);
            }
            state_->flush_cv.notify_all();
            continue;
        }

        if (do_peq_conflated) {
            (void)execute_apply_peq_delta(peq_req, peq_timeout_ms, peq_mutation_id);
            state_->flush_cv.notify_all();
            continue;
        }

        if (job.has_value()) {
            switch (job->kind) {
                case State::OptimisticMutation::Kind::Anc:
                    (void)execute_set_anc(job->anc_mode, job->anc_depth, job->anc_wind,
                                          job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::AudioMode:
                    (void)execute_set_audio_mode(job->audio_mode, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::SmartAncConfig:
                    (void)execute_set_smart_anc_config(job->smart_anc, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::CueConfig:
                    (void)execute_set_cue_config(job->cue, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::Psychoacoustics:
                    (void)execute_set_psychoacoustics_config(job->psycho, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::ConvolverParams:
                    (void)execute_set_convolver_params(job->conv_enabled, job->conv_wet_pct,
                                                       job->conv_gain_db_x10, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::PeripheralConfig:
                    (void)execute_set_peripheral_config(job->peripheral, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::MultipointConfig:
                    (void)execute_set_multipoint_config(job->mp_enabled, job->mp_policy,
                                                        job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::MultipointSwitchActive:
                    (void)execute_switch_multipoint_active(job->mp_active_slot, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::PairingProtoConfig:
                    (void)execute_set_pairing_proto_config(job->pairing_proto, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::FindMySiren:
                    (void)execute_set_find_my_siren(job->findmy_siren_active, job->findmy_siren_vol,
                                                    job->findmy_siren_timeout_s, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::FindMyBeaconConfig:
                    (void)execute_set_find_my_beacon_config(job->findmy_beacon, job->timeout_ms, job->mutation_id);
                    break;
                case State::OptimisticMutation::Kind::PeqStudio:
                    break;
            }
            state_->flush_cv.notify_all();
            continue;
        }

        if (do_sync) {
            (void)get_device_state(sync_timeout_ms);
            state_->flush_cv.notify_all();
            continue;
        }

        if (do_reconnect) {
            {
                PhonSnapshotCallback cb;
                PhonSessionSnapshot snap;
                {
                    std::lock_guard lock(state_->mutex);
                    if (state_->shutdown || !state_->adapter_available || !state_->reconnect_needed) { continue; }
                    state_->connection_phase = PhonConnectionPhase::Reconnecting;
                    ++state_->state_revision;
                    if (state_->snapshot_cb) {
                        snap = state_->build_snapshot_locked();
                        cb = state_->snapshot_cb;
                    }
                }
                if (cb) { cb(snap); }
            }
            auto r = connect_internal(connect_addr, true);
            if (r.ok()) {
                {
                    std::lock_guard lock(state_->mutex);
                    state_->reconnect_needed = false;
                    state_->reconnect_attempt = 0;
                }
                if (auto_sync_on_reconnect) {
                    (void)hydrate_full_session(3000u);
                }
            } else {
                PhonSnapshotCallback cb;
                PhonSessionSnapshot snap;
                {
                    std::lock_guard lock(state_->mutex);
                    if (state_->adapter_available && !state_->shutdown && !state_->user_disconnected &&
                        state_->reconnect_policy.enabled) {
                        state_->last_error_code = r.error.code;
                        state_->last_error_message = r.error.message;
                        if (state_->reconnect_policy.max_attempts > 0u &&
                            state_->reconnect_attempt >= state_->reconnect_policy.max_attempts) {
                            state_->reconnect_needed = false;
                            state_->connection_phase = PhonConnectionPhase::Disconnected;
                        }
                        ++state_->state_revision;
                        if (state_->snapshot_cb) {
                            snap = state_->build_snapshot_locked();
                            cb = state_->snapshot_cb;
                        }
                    } else if (!state_->adapter_available) {
                        state_->reconnect_needed = false;
                        state_->connection_phase = PhonConnectionPhase::Disconnected;
                    }
                }
                if (cb) { cb(snap); }
            }
        }
    }
}

Result<void> PhonGattClient::connect(std::string_view device_address) {
    return connect_internal(device_address, false);
}

Result<void> PhonGattClient::connect_internal(std::string_view device_address, bool from_reconnect) {
    if (!transport_) { return Result<void>::failure(ErrorCode::NotConnected, "No BLE transport"); }
    std::lock_guard request_lock(state_->request_mutex);
    uint64_t epoch;
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            if (!state_->adapter_available) {
                return Result<void>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
            }
            if (state_->connected) { return Result<void>::failure(ErrorCode::InvalidArgument, "Already connected"); }
            epoch = ++state_->epoch;
            state_->reset_confirmed_state_locked();
            state_->user_disconnected = false;
            state_->last_device_address = std::string(device_address);
            state_->connection_phase = from_reconnect
                ? PhonConnectionPhase::Reconnecting
                : PhonConnectionPhase::Connecting;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    auto result = transport_->connect(kChannel, device_address, kPhonServiceUuid);
    if (!result.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            if (state_->epoch == epoch) {
                state_->connection_phase = state_->reconnect_needed
                    ? PhonConnectionPhase::Reconnecting
                    : PhonConnectionPhase::Disconnected;
                state_->last_error_code = result.error.code;
                state_->last_error_message = result.error.message;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
        return result;
    }
    bool cancelled;
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        cancelled = state_->epoch != epoch || state_->shutdown || state_->user_disconnected || !state_->adapter_available;
        if (!cancelled) {
            state_->connected = true;
            state_->connection_phase = PhonConnectionPhase::Connected;
            state_->device_address = std::string(device_address);
            state_->last_device_address = state_->device_address;
            state_->reconnect_needed = false;
            state_->reconnect_attempt = 0;
            state_->last_error_code = ErrorCode::Ok;
            state_->last_error_message.clear();
            state_->events.clear();
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
    }
    if (cancelled) {
        transport_->disconnect(kChannel);
        return Result<void>::failure(ErrorCode::NotConnected, "Phon connection closed during setup");
    }
    if (cb) { cb(snap); }
    return Result<void>::success();
}

void PhonGattClient::connect_async(std::string_view device_address, bool auto_sync) {
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        if (!state_->adapter_available) {
            state_->last_error_code = ErrorCode::NotConnected;
            state_->last_error_message = "Bluetooth adapter is off";
            state_->connection_phase = PhonConnectionPhase::Disconnected;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        } else {
            state_->user_disconnected = false;
            state_->pending_connect = true;
            state_->pending_connect_addr = std::string(device_address);
            state_->last_device_address = state_->pending_connect_addr;
            state_->pending_connect_auto_sync = auto_sync;
            state_->reconnect_needed = false;
            if (!state_->connected) {
                state_->connection_phase = PhonConnectionPhase::Connecting;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
            ensure_worker_started_locked();
        }
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::disconnect() {
    bool connected;
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    bool emit = false;
    {
        std::lock_guard lock(state_->mutex);
        connected = state_->connected;
        const bool was_active = connected ||
                                state_->connection_phase != PhonConnectionPhase::Disconnected ||
                                state_->has_confirmed_device_state ||
                                !state_->capabilities_cache.empty();
        state_->connected = false;
        state_->user_disconnected = true;
        state_->reconnect_needed = false;
        state_->pending_connect = false;
        state_->ota_cancel_requested.store(true);
        state_->connection_phase = PhonConnectionPhase::Disconnected;
        state_->reconnect_attempt = 0;
        ++state_->epoch;
        state_->reset_confirmed_state_locked();
        if (was_active) {
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
                emit = true;
            }
        }
    }
    state_->response_ready.notify_all();
    state_->worker_cv.notify_all();
    state_->flush_cv.notify_all();
    if (connected && transport_) {
        if (transport_->is_connected(kOtaChannel)) {
            transport_->disconnect(kOtaChannel);
        }
        transport_->disconnect(kChannel);
    }
    if (emit && cb) {
        cb(snap);
    }
}

void PhonGattClient::set_adapter_available(bool available) {
    if (available) {
        {
            std::lock_guard lock(state_->mutex);
            state_->adapter_available = true;
        }
        state_->worker_cv.notify_all();
        return;
    }

    bool connected = false;
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    bool emit = false;
    {
        std::lock_guard lock(state_->mutex);
        const bool was_active = state_->adapter_available ||
                                state_->connected ||
                                state_->connection_phase != PhonConnectionPhase::Disconnected ||
                                state_->reconnect_needed ||
                                state_->pending_connect ||
                                state_->has_confirmed_device_state;
        connected = state_->connected;
        state_->adapter_available = false;
        state_->connected = false;
        state_->reconnect_needed = false;
        state_->reconnect_immediate = false;
        state_->reconnect_attempt = 0;
        state_->pending_connect = false;
        state_->ota_cancel_requested.store(true);
        state_->connection_phase = PhonConnectionPhase::Disconnected;
        state_->last_error_code = ErrorCode::NotConnected;
        state_->last_error_message = "Bluetooth adapter is off";
        ++state_->epoch;
        state_->reset_confirmed_state_locked();
        if (was_active) {
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
                emit = true;
            }
        }
    }
    state_->response_ready.notify_all();
    state_->worker_cv.notify_all();
    state_->flush_cv.notify_all();
    if (connected && transport_) {
        if (transport_->is_connected(kOtaChannel)) {
            transport_->disconnect(kOtaChannel);
        }
        transport_->disconnect(kChannel);
    }
    if (emit && cb) {
        cb(snap);
    }
}

bool PhonGattClient::adapter_available() const {
    std::lock_guard lock(state_->mutex);
    return state_->adapter_available;
}

bool PhonGattClient::is_connected() const {
    std::lock_guard lock(state_->mutex);
    return state_->connected;
}

PhonConnectionPhase PhonGattClient::connection_phase() const {
    std::lock_guard lock(state_->mutex);
    return state_->connection_phase;
}

std::string PhonGattClient::connected_address() const {
    std::lock_guard lock(state_->mutex);
    return state_->device_address;
}

void PhonGattClient::set_snapshot_callback(PhonSnapshotCallback cb) {
    std::lock_guard lock(state_->mutex);
    state_->snapshot_cb = std::move(cb);
}

PhonSessionSnapshot PhonGattClient::snapshot() const {
    std::lock_guard lock(state_->mutex);
    return state_->build_snapshot_locked();
}

std::optional<PhonDeviceState> PhonGattClient::cached_device_state() const {
    std::lock_guard lock(state_->mutex);
    const auto snap = state_->build_snapshot_locked();
    if (!snap.has_device_state) {
        return std::nullopt;
    }
    return snap.device_state;
}

void PhonGattClient::set_reconnect_policy(PhonReconnectPolicy policy) {
    std::lock_guard lock(state_->mutex);
    state_->reconnect_policy = policy;
    if (!policy.enabled) {
        state_->reconnect_needed = false;
    }
    state_->worker_cv.notify_all();
}

PhonReconnectPolicy PhonGattClient::reconnect_policy() const {
    std::lock_guard lock(state_->mutex);
    return state_->reconnect_policy;
}

void PhonGattClient::trigger_reconnect() {
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown || !state_->adapter_available || state_->connected || state_->last_device_address.empty()) {
            return;
        }
        state_->user_disconnected = false;
        state_->reconnect_needed = true;
        state_->reconnect_immediate = true;
        state_->reconnect_attempt = 0;
        state_->connection_phase = PhonConnectionPhase::Reconnecting;
        ++state_->state_revision;
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_optimistic_projection(bool enabled) {
    std::lock_guard lock(state_->mutex);
    state_->optimistic_enabled = enabled;
}

bool PhonGattClient::optimistic_projection_enabled() const {
    std::lock_guard lock(state_->mutex);
    return state_->optimistic_enabled;
}

void PhonGattClient::sync_state_async(uint32_t timeout_ms) {
    std::lock_guard lock(state_->mutex);
    if (state_->shutdown) { return; }
    state_->pending_sync = true;
    state_->pending_sync_timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
    ensure_worker_started_locked();
    state_->worker_cv.notify_all();
}

Result<PhonSessionSnapshot> PhonGattClient::hydrate_full_session(uint32_t timeout_ms) {
    const uint32_t tmo = (timeout_ms == 0u) ? 3000u : timeout_ms;
    std::lock_guard request_lock(state_->request_mutex);

    uint64_t session_epoch = 0;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->adapter_available) {
            return Result<PhonSessionSnapshot>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!state_->connected) {
            return Result<PhonSessionSnapshot>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        session_epoch = state_->epoch;
    }

    auto still_valid_session = [&]() -> Result<void> {
        std::lock_guard lock(state_->mutex);
        if (!state_->adapter_available) {
            return Result<void>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!state_->connected || state_->epoch != session_epoch) {
            return Result<void>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        return Result<void>::success();
    };

    auto fail_hydration = [&](const Error& err) -> Result<PhonSessionSnapshot> {
        {
            std::lock_guard lock(state_->mutex);
            if (state_->epoch == session_epoch) {
                state_->last_error_code = err.code;
                state_->last_error_message = err.message;
            }
        }
        return Result<PhonSessionSnapshot>::failure(err.code, err.message, err.device_status);
    };

    auto run_required = [&](auto&& fn) {
        auto res = fn();
        if (!res.ok() && res.error.code == ErrorCode::Timeout) {
            if (auto valid = still_valid_session(); valid.ok()) {
                res = fn();
            } else {
                res.error = valid.error;
            }
        }
        return res;
    };

    auto st_res = run_required([&]() { return get_device_state(tmo); });
    if (!st_res.ok()) {
        return fail_hydration(st_res.error);
    }

    auto cap_res = run_required([&]() { return get_capabilities(tmo, ModelId::Generic, true); });
    if (!cap_res.ok()) {
        return fail_hydration(cap_res.error);
    }
    const PhonCapabilities caps = *cap_res.value;

    uint32_t consecutive_optional_timeouts = 0;
    std::optional<Error> optional_abort_err;
    auto run_optional = [&](auto&& fn) -> bool {
        if (auto valid = still_valid_session(); !valid.ok()) {
            optional_abort_err = valid.error;
            return false;
        }
        auto r = fn();
        if (r.ok()) {
            consecutive_optional_timeouts = 0;
            return true;
        }
        if (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError) {
            optional_abort_err = r.error;
            return false;
        }
        if (r.error.code == ErrorCode::Timeout) {
            if (++consecutive_optional_timeouts >= 2u) {
                optional_abort_err = Error{
                    ErrorCode::Timeout,
                    r.error.device_status,
                    "Hydration aborted after consecutive optional read timeouts: " + r.error.message
                };
                return false;
            }
            return true;
        }
        consecutive_optional_timeouts = 0;
        return true;
    };

    if (caps.has_feature(PhonFeatureFlags::CustomCues)) {
        if (!run_optional([&]() { return get_cue_config(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::QuietRoomAnc) ||
        caps.has_feature(PhonFeatureFlags::HoodMode) ||
        caps.has_feature(PhonFeatureFlags::AntiShockDrc) ||
        caps.has_feature(PhonFeatureFlags::HumNotchTracker) ||
        caps.has_feature(PhonFeatureFlags::SpeakToChat) ||
        caps.has_feature(PhonFeatureFlags::TransparencyProfiles)) {
        if (!run_optional([&]() { return get_smart_anc_config(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
        if (!run_optional([&]() { return get_smart_anc_telemetry(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::PeqStudioFastDelta)) {
        if (!run_optional([&]() { return get_peq_studio_state(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::Psychoacoustics)) {
        if (!run_optional([&]() { return get_psychoacoustics_config(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::Convolver48k)) {
        if (!run_optional([&]() { return get_convolver_status(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::TouchPalmAndDualLed) ||
        caps.has_feature(PhonFeatureFlags::SmartSleepP11) ||
        caps.has_feature(PhonFeatureFlags::ImuGestures)) {
        if (!run_optional([&]() { return get_peripheral_config(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::Multipoint)) {
        if (!run_optional([&]() { return get_multipoint_state(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::FastSwiftPair)) {
        if (!run_optional([&]() { return get_pairing_proto_config(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::FindMyBeacons)) {
        if (!run_optional([&]() { return get_find_my_state(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    if (caps.has_feature(PhonFeatureFlags::DeviceRename)) {
        if (!run_optional([&]() { return get_device_name(tmo); })) {
            return fail_hydration(*optional_abort_err);
        }
    }
    {
        Result<PhonBuildInfo> build_res = Result<PhonBuildInfo>::failure(ErrorCode::Ok, {});
        if (!run_optional([&]() {
                build_res = get_build_info(tmo);
                return build_res;
            })) {
            return fail_hydration(*optional_abort_err);
        }
        if (build_res.ok() && caps.synthesized_fallback && !build_res.value->model_name.empty()) {
            const char* slug = phon_board_slug_for_name(build_res.value->model_name.c_str());
            if (std::strcmp(slug, "s40") == 0) {
                std::lock_guard lock(state_->mutex);
                auto it = state_->capabilities_cache.find(state_->device_address);
                if (it != state_->capabilities_cache.end() && it->second.synthesized_fallback) {
                    it->second.model_id = static_cast<uint16_t>(ModelId::S40);
                }
            } else if (const auto* prof = DeviceRegistry::identify_device(std::nullopt, build_res.value->model_name)) {
                std::lock_guard lock(state_->mutex);
                auto it = state_->capabilities_cache.find(state_->device_address);
                if (it != state_->capabilities_cache.end() && it->second.synthesized_fallback) {
                    it->second.model_id = static_cast<uint16_t>(prof->model_id);
                }
            }
        }
    }

    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->adapter_available) {
            return Result<PhonSessionSnapshot>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!state_->connected || state_->epoch != session_epoch) {
            return Result<PhonSessionSnapshot>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        state_->last_error_code = ErrorCode::Ok;
        state_->last_error_message.clear();
        ++state_->state_revision;
        snap = state_->build_snapshot_locked();
        cb = state_->snapshot_cb;
    }
    if (cb) { cb(snap); }
    return Result<PhonSessionSnapshot>::success(std::move(snap));
}

void PhonGattClient::set_anc_optimistic(
    PhonAncMode mode, PhonAncDepth depth, bool wind, uint32_t timeout_ms) {
    if (static_cast<uint8_t>(mode) > 3u || static_cast<uint8_t>(depth) < 1u || static_cast<uint8_t>(depth) > 3u) {
        return;
    }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        // Coalesce any queued (not yet started) ANC job and supersede any in-flight ANC mutation
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::Anc);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::Anc;
        mut.anc_mode = mode;
        mut.anc_depth = depth;
        mut.anc_wind = wind;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::Anc;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.anc_mode = mode;
        job.anc_depth = depth;
        job.anc_wind = wind;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_audio_mode_optimistic(PhonAudioMode mode, uint32_t timeout_ms) {
    if (static_cast<uint8_t>(mode) > 3u) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::AudioMode);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::AudioMode;
        mut.audio_mode = mode;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::AudioMode;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.audio_mode = mode;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_smart_anc_config_optimistic(const PhonSmartAncConfig& config, uint32_t timeout_ms) {
    if (!valid_smart_anc_config(config)) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::SmartAncConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::SmartAncConfig;
        mut.smart_anc = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::SmartAncConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.smart_anc = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_cue_config_optimistic(const PhonCueConfig& config, uint32_t timeout_ms) {
    if (config.volume_percent > 100u) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::CueConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::CueConfig;
        mut.cue = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::CueConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.cue = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_cached_read_fallback(PhonCachedReadFallback cb, uint32_t delay_ms) {
    std::lock_guard lock(state_->mutex);
    state_->cached_read_cb = std::move(cb);
    state_->cached_read_delay_ms = delay_ms;
}

Result<std::vector<uint8_t>> PhonGattClient::command(uint8_t opcode, std::span<const uint8_t> payload,
                                                       uint32_t timeout_ms) {
    uint32_t fallback_delay = 0;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->cached_read_cb) {
            fallback_delay = state_->cached_read_delay_ms;
        }
    }
    return command_with_fallback(opcode, payload, timeout_ms, fallback_delay);
}

Result<std::vector<uint8_t>> PhonGattClient::command_with_fallback(
    uint8_t opcode,
    std::span<const uint8_t> payload,
    uint32_t timeout_ms,
    uint32_t cached_read_delay_ms) {
    if (opcode == 0 || opcode >= 0x7f || payload.size() > kMaxPayload || timeout_ms == 0) {
        return Result<std::vector<uint8_t>>::failure(ErrorCode::InvalidArgument, "Invalid Phon request");
    }
    std::lock_guard request_lock(state_->request_mutex);
    uint64_t epoch;
    uint8_t sequence;
    PhonCachedReadFallback fallback_cb;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->adapter_available) {
            return Result<std::vector<uint8_t>>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!state_->connected || !transport_) {
            return Result<std::vector<uint8_t>>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        epoch = state_->epoch;
        sequence = ++state_->sequence;
        state_->waiting = true;
        state_->waiting_sequence = sequence;
        state_->waiting_opcode = opcode;
        state_->response.reset();
        state_->invalid_response = false;
        fallback_cb = state_->cached_read_cb;
    }
    const auto encoded_req = make_frame(sequence, opcode, payload);
    auto write = transport_->write(kChannel, encoded_req);
    if (!write.ok()) {
        std::lock_guard lock(state_->mutex);
        state_->waiting = false;
        return Result<std::vector<uint8_t>>::failure(write.error.code, write.error.message, write.error.device_status);
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    const bool allow_transient_retry =
        (timeout_ms >= 1000u) &&
        (opcode < kOpOtaBegin || opcode > kOpRebootMaskromDfu) &&
        opcode != kOpSwitchBank;
    const uint32_t retry_wait_ms = allow_transient_retry
        ? std::clamp<uint32_t>(timeout_ms / 2u, 450u, 1300u)
        : timeout_ms;

    std::unique_lock lock(state_->mutex);
    auto is_ready = [&] {
        return state_->response || state_->invalid_response || !state_->connected ||
               !state_->adapter_available || state_->epoch != epoch;
    };

    bool got = false;
    if (fallback_cb && cached_read_delay_ms > 0 && cached_read_delay_ms < timeout_ms) {
        got = state_->response_ready.wait_for(lock, std::chrono::milliseconds(cached_read_delay_ms), is_ready);
        if (!got && state_->connected && state_->epoch == epoch) {
            lock.unlock();
            fallback_cb();
            lock.lock();
            got = is_ready();
        }
        if (!got && allow_transient_retry && state_->connected && state_->epoch == epoch) {
            const uint32_t extra_before_retry =
                (retry_wait_ms > cached_read_delay_ms) ? (retry_wait_ms - cached_read_delay_ms) : 150u;
            got = state_->response_ready.wait_for(lock, std::chrono::milliseconds(extra_before_retry), is_ready);
            if (!got && state_->connected && state_->epoch == epoch && transport_) {
                auto tp = transport_;
                lock.unlock();
                (void)tp->write(kChannel, encoded_req);
                lock.lock();
                got = state_->response_ready.wait_for(lock, std::chrono::milliseconds(cached_read_delay_ms), is_ready);
                if (!got && state_->connected && state_->epoch == epoch) {
                    lock.unlock();
                    fallback_cb();
                    lock.lock();
                    got = is_ready();
                }
            }
        }
        if (!got) {
            got = state_->response_ready.wait_until(lock, deadline, is_ready);
        }
    } else if (allow_transient_retry) {
        got = state_->response_ready.wait_for(lock, std::chrono::milliseconds(retry_wait_ms), is_ready);
        if (!got && state_->connected && state_->epoch == epoch && transport_) {
            auto tp = transport_;
            lock.unlock();
            (void)tp->write(kChannel, encoded_req);
            lock.lock();
            got = state_->response_ready.wait_until(lock, deadline, is_ready);
        }
    } else {
        got = state_->response_ready.wait_until(lock, deadline, is_ready);
    }

    state_->waiting = false;
    if (!state_->adapter_available) {
        return Result<std::vector<uint8_t>>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
    }
    if (!state_->connected || state_->epoch != epoch) {
        return Result<std::vector<uint8_t>>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
    }
    if (!got) { return Result<std::vector<uint8_t>>::failure(ErrorCode::Timeout, "Phon response timeout"); }
    if (state_->invalid_response || !state_->response || state_->response->empty()) {
        return Result<std::vector<uint8_t>>::failure(ErrorCode::ProtocolError, "Invalid Phon response");
    }
    auto response = std::move(*state_->response);
    if (response[0] != kStatusOk) {
        if (response[0] == kStatusPending) {
            return Result<std::vector<uint8_t>>::failure(ErrorCode::Pending, "Phon command pending", response[0]);
        }
        return Result<std::vector<uint8_t>>::failure(ErrorCode::DeviceRejected, "Phon command rejected", response[0]);
    }
    response.erase(response.begin());
    return Result<std::vector<uint8_t>>::success(std::move(response));
}

Result<PhonDeviceState> PhonGattClient::get_device_state(uint32_t timeout_ms) {
    auto response = command(kOpGetDeviceState, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PhonDeviceState>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    auto& p = *response.value;
    if (p.size() != 24 || p[3] < 1 || p[3] > 2 || p[4] > 100 || p[8] > 3 ||
        p[14] > 3 || p[15] < 1 || p[15] > 3 || p[16] > 1) {
        return Result<PhonDeviceState>::failure(ErrorCode::ProtocolError, "Invalid Phon device state");
    }
    PhonDeviceState state;
    state.firmware_version = {p[0], p[1], p[2]};
    state.active_bank = p[3];
    state.battery_percent = p[4];
    state.battery_mv = read16(p, 5);
    state.charging_flags = p[7];
    state.audio_mode = static_cast<PhonAudioMode>(p[8]);
    state.codec = p[9];
    state.sample_rate_hz = read32(p, 10);
    state.anc_mode = static_cast<PhonAncMode>(p[14]);
    state.anc_depth = static_cast<PhonAncDepth>(p[15]);
    state.wind_noise_cancel = p[16] != 0;
    state.sleep_tier = p[17];
    state.imu_status = p[18];
    state.auracast_state = p[19];
    state.broadcast_id = read32(p, 20);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_device_state = state;
            state_->has_confirmed_device_state = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return Result<PhonDeviceState>::success(state);
}

Result<PhonCapabilities> PhonGattClient::get_capabilities(
    uint32_t timeout_ms,
    ModelId fallback_model,
    bool force_refresh) {
    std::string addr;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->connected) {
            return Result<PhonCapabilities>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        addr = state_->device_address;
        if (!force_refresh) {
            const auto it = state_->capabilities_cache.find(addr);
            if (it != state_->capabilities_cache.end()) {
                return Result<PhonCapabilities>::success(it->second);
            }
        }
    }

    auto response = command(kOpGetCapabilities, {}, timeout_ms);
    if (!response.ok()) {
        if (response.error.code == ErrorCode::DeviceRejected &&
            response.error.device_status == kStatusErrUnknownOp) {
            auto fallback = default_phon_capabilities(fallback_model);
            std::lock_guard lock(state_->mutex);
            if (state_->connected && state_->device_address == addr) {
                state_->capabilities_cache[addr] = fallback;
            }
            return Result<PhonCapabilities>::success(fallback);
        }
        return Result<PhonCapabilities>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }

    auto decoded = decode_capabilities(*response.value);
    if (!decoded.ok()) {
        return decoded;
    }
    {
        std::lock_guard lock(state_->mutex);
        if (state_->connected && state_->device_address == addr) {
            state_->capabilities_cache[addr] = *decoded.value;
        }
    }
    return decoded;
}

std::optional<PhonCapabilities> PhonGattClient::cached_capabilities(std::string_view device_address) const {
    std::lock_guard lock(state_->mutex);
    const std::string key = device_address.empty() ? state_->device_address : std::string(device_address);
    const auto it = state_->capabilities_cache.find(key);
    if (it == state_->capabilities_cache.end()) {
        return std::nullopt;
    }
    return it->second;
}

void PhonGattClient::clear_cached_capabilities() {
    std::lock_guard lock(state_->mutex);
    state_->capabilities_cache.clear();
}

Result<std::string> PhonGattClient::get_device_name(uint32_t timeout_ms) {
    auto response = command(kOpDeviceName, {}, timeout_ms);
    if (!response.ok()) {
        return Result<std::string>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    const auto& bytes = *response.value;
    if (bytes.empty() || bytes.size() > PHON_DEVICE_NAME_MAX_BYTES) {
        return Result<std::string>::failure(ErrorCode::ProtocolError, "Invalid Phon device name payload");
    }
    std::string name(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    {
        std::lock_guard lock(state_->mutex);
        state_->confirmed_device_name = name;
        state_->has_confirmed_device_name = true;
    }
    return Result<std::string>::success(std::move(name));
}

Result<PhonBuildInfo> PhonGattClient::get_build_info(uint32_t timeout_ms) {
    auto response = command(kOpGetBuildInfo, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PhonBuildInfo>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    const auto& p = *response.value;
    if (p.size() < PHON_BUILD_INFO_FIXED_BYTES + 2u) {
        return Result<PhonBuildInfo>::failure(ErrorCode::ProtocolError, "Truncated Phon build info payload");
    }

    PhonBuildInfo info{};
    info.major = p[0];
    info.minor = p[1];
    info.patch = p[2];
    info.is_release = (p[3] & PHON_BUILD_FLAG_RELEASE) != 0u;
    info.is_dirty = (p[3] & PHON_BUILD_FLAG_DIRTY) != 0u;
    info.active_bank = p[4];
    info.bank1_valid = (p[5] & PHON_BANK_FLAG_BANK1_VALID) != 0u;
    info.bank2_valid = (p[5] & PHON_BANK_FLAG_BANK2_VALID) != 0u;
    info.bank1_seq = read16(p, 6u);
    info.bank2_seq = read16(p, 8u);

    size_t pos = PHON_BUILD_INFO_FIXED_BYTES;
    const uint8_t ver_len = p[pos++];
    if (ver_len > PHON_BUILD_STR_MAX_BYTES || pos + static_cast<size_t>(ver_len) + 1u > p.size()) {
        return Result<PhonBuildInfo>::failure(ErrorCode::ProtocolError, "Invalid Phon build version length");
    }
    info.version_string.assign(reinterpret_cast<const char*>(p.data() + pos), ver_len);
    pos += ver_len;

    const uint8_t model_len = p[pos++];
    if (model_len > PHON_MODEL_NAME_MAX_BYTES || pos + static_cast<size_t>(model_len) > p.size()) {
        return Result<PhonBuildInfo>::failure(ErrorCode::ProtocolError, "Invalid Phon build model name length");
    }
    info.model_name.assign(reinterpret_cast<const char*>(p.data() + pos), model_len);

    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        state_->confirmed_build_info = info;
        state_->has_confirmed_build_info = true;
        ++state_->state_revision;
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
    }
    if (cb) { cb(snap); }
    return Result<PhonBuildInfo>::success(std::move(info));
}

Result<std::string> PhonGattClient::set_device_name(std::string_view utf8_name, uint32_t timeout_ms) {
    size_t start = 0;
    while (start < utf8_name.size() &&
           (utf8_name[start] == ' ' || utf8_name[start] == '\t' ||
            utf8_name[start] == '\r' || utf8_name[start] == '\n')) {
        ++start;
    }
    size_t end = utf8_name.size();
    while (end > start &&
           (utf8_name[end - 1] == ' ' || utf8_name[end - 1] == '\t' ||
            utf8_name[end - 1] == '\r' || utf8_name[end - 1] == '\n')) {
        --end;
    }
    const std::string_view trimmed = utf8_name.substr(start, end - start);
    if (trimmed.empty() || trimmed.size() > PHON_DEVICE_NAME_MAX_BYTES) {
        return Result<std::string>::failure(
            ErrorCode::InvalidArgument, "Device name must be 1..28 UTF-8 bytes");
    }
    std::vector<uint8_t> payload(trimmed.size());
    for (size_t i = 0; i < trimmed.size(); ++i) {
        const auto ch = static_cast<uint8_t>(trimmed[i]);
        if (ch < 0x20u || ch == 0x7Fu) {
            return Result<std::string>::failure(
                ErrorCode::InvalidArgument, "Device name cannot contain control characters");
        }
        payload[i] = ch;
    }
    auto response = command(kOpDeviceName, payload, timeout_ms);
    if (!response.ok()) {
        return Result<std::string>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    const auto& bytes = *response.value;
    std::string confirmed = (!bytes.empty() && bytes.size() <= PHON_DEVICE_NAME_MAX_BYTES)
        ? std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size())
        : std::string(trimmed);
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        state_->confirmed_device_name = confirmed;
        state_->has_confirmed_device_name = true;
        ++state_->state_revision;
        if (state_->snapshot_cb) {
            cb = state_->snapshot_cb;
            snap = state_->build_snapshot_locked();
        }
    }
    if (cb) { cb(snap); }
    return Result<std::string>::success(std::move(confirmed));
}

Result<void> PhonGattClient::set_anc(PhonAncMode mode, PhonAncDepth depth, bool wind, uint32_t timeout_ms) {
    return execute_set_anc(mode, depth, wind, timeout_ms, 0u);
}

Result<void> PhonGattClient::execute_set_anc(
    PhonAncMode mode, PhonAncDepth depth, bool wind, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    const std::array<uint8_t, 3> payload{static_cast<uint8_t>(mode), static_cast<uint8_t>(depth),
                                         static_cast<uint8_t>(wind)};
    if (payload[0] > 3 || payload[1] < 1 || payload[1] > 3) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon ANC configuration");
    }

    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::Anc);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::Anc;
                mut.anc_mode = mode;
                mut.anc_depth = depth;
                mut.anc_wind = wind;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    auto response = command(kOpSetAncMode, payload, timeout_ms);
    const bool ok = response.ok() && response.value->size() == payload.size() &&
                    std::equal(payload.begin(), payload.end(), response.value->begin());
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (ok) {
                state_->confirmed_device_state.anc_mode = mode;
                state_->confirmed_device_state.anc_depth = depth;
                state_->confirmed_device_state.wind_noise_cancel = wind;
                state_->has_confirmed_device_state = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = response.ok() ? ErrorCode::ProtocolError : response.error.code;
                state_->last_error_message = response.ok() ? "Invalid Phon ANC response" : response.error.message;
            }
            if (!superseded && (ok || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    if (!response.ok()) { return Result<void>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (!ok) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon ANC response");
    }
    return Result<void>::success();
}

Result<void> PhonGattClient::set_audio_mode(PhonAudioMode mode, uint32_t timeout_ms) {
    return execute_set_audio_mode(mode, timeout_ms, 0u);
}

Result<void> PhonGattClient::execute_set_audio_mode(
    PhonAudioMode mode, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(mode)};
    if (payload[0] > 3) { return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon audio mode"); }

    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::AudioMode);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::AudioMode;
                mut.audio_mode = mode;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    auto response = command(kOpSetAudioMode, payload, timeout_ms);
    const bool ok = response.ok() && response.value->size() == 5 && (*response.value)[0] == payload[0];
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (ok) {
                state_->confirmed_device_state.audio_mode = mode;
                state_->confirmed_device_state.sample_rate_hz = read32(*response.value, 1u);
                state_->has_confirmed_device_state = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = response.ok() ? ErrorCode::ProtocolError : response.error.code;
                state_->last_error_message = response.ok() ? "Invalid Phon audio mode response" : response.error.message;
            }
            if (!superseded && (ok || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    if (!response.ok()) { return Result<void>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (!ok) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon audio mode response");
    }
    return Result<void>::success();
}

Result<PhonAuracastStatus> PhonGattClient::auracast_stop(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(PhonAuracastAction::Stop)};
    auto response = command(kOpAuracastControl, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonAuracastStatus>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    auto parsed = decode_auracast_status(*response.value);
    if (parsed.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_device_state.auracast_state = parsed.value->state;
            state_->confirmed_device_state.broadcast_id = parsed.value->broadcast_id;
            if (state_->has_confirmed_device_state) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return parsed;
}

Result<PhonAuracastStatus> PhonGattClient::auracast_scan_start(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(PhonAuracastAction::ScanStart)};
    auto response = command(kOpAuracastControl, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonAuracastStatus>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    auto parsed = decode_auracast_status(*response.value);
    if (parsed.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_device_state.auracast_state = parsed.value->state;
            state_->confirmed_device_state.broadcast_id = parsed.value->broadcast_id;
            if (state_->has_confirmed_device_state) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return parsed;
}

Result<PhonAuracastStatus> PhonGattClient::auracast_scan_stop(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(PhonAuracastAction::ScanStop)};
    auto response = command(kOpAuracastControl, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonAuracastStatus>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    auto parsed = decode_auracast_status(*response.value);
    if (parsed.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_device_state.auracast_state = parsed.value->state;
            state_->confirmed_device_state.broadcast_id = parsed.value->broadcast_id;
            if (state_->has_confirmed_device_state) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return parsed;
}

Result<PhonAuracastStatus> PhonGattClient::auracast_join(
    uint32_t broadcast_id,
    std::optional<std::array<uint8_t, 16>> broadcast_code,
    uint32_t timeout_ms) {
    if (broadcast_id == 0 || broadcast_id > 0xFFFFFFu) {
        return Result<PhonAuracastStatus>::failure(ErrorCode::InvalidArgument, "Invalid Auracast Broadcast_ID");
    }
    std::vector<uint8_t> payload;
    payload.reserve(broadcast_code ? 22u : 6u);
    payload.push_back(static_cast<uint8_t>(PhonAuracastAction::Join));
    append32(payload, broadcast_id);
    payload.push_back(broadcast_code ? 1u : 0u);
    if (broadcast_code) {
        payload.insert(payload.end(), broadcast_code->begin(), broadcast_code->end());
    }
    auto response = command(kOpAuracastControl, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonAuracastStatus>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    auto parsed = decode_auracast_status(*response.value);
    if (parsed.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_device_state.auracast_state = parsed.value->state;
            state_->confirmed_device_state.broadcast_id = parsed.value->broadcast_id;
            if (state_->has_confirmed_device_state) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return parsed;
}

Result<std::vector<PhonAuracastSource>> PhonGattClient::auracast_get_sources(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(PhonAuracastAction::GetSources)};
    auto response = command(kOpAuracastControl, payload, timeout_ms);
    if (!response.ok()) {
        return Result<std::vector<PhonAuracastSource>>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    const auto& p = *response.value;
    if (p.empty()) {
        return Result<std::vector<PhonAuracastSource>>::failure(
            ErrorCode::ProtocolError, "Empty Auracast source list response");
    }
    const uint8_t count = p[0];
    if (count > 8u || p.size() != 1u + static_cast<size_t>(count) * 32u) {
        return Result<std::vector<PhonAuracastSource>>::failure(
            ErrorCode::ProtocolError, "Invalid Auracast source list length");
    }
    std::vector<PhonAuracastSource> sources;
    sources.reserve(count);
    for (uint8_t i = 0; i < count; ++i) {
        const size_t base = 1u + static_cast<size_t>(i) * 32u;
        PhonAuracastSource src{};
        src.broadcast_id = read32(p, base);
        src.rssi_dbm = static_cast<int8_t>(p[base + 4]);
        src.encrypted = (p[base + 5] != 0u);
        const char* raw_name = reinterpret_cast<const char*>(p.data() + base + 6);
        const size_t nlen = ::strnlen(raw_name, 26u);
        src.broadcast_name.assign(raw_name, nlen);
        sources.push_back(std::move(src));
    }
    return Result<std::vector<PhonAuracastSource>>::success(std::move(sources));
}

Result<PhonCueConfig> PhonGattClient::get_cue_config(uint32_t timeout_ms) {
    auto response = command(kOpGetCueConfig, {}, timeout_ms);
    if (!response.ok()) { return Result<PhonCueConfig>::failure(response.error.code, response.error.message, response.error.device_status); }
    auto decoded = decode_cues(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_cue = *decoded.value;
            state_->has_confirmed_cue = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonCueConfig> PhonGattClient::set_cue_config(const PhonCueConfig& config, uint32_t timeout_ms) {
    return execute_set_cue_config(config, timeout_ms, 0u);
}

Result<PhonCueConfig> PhonGattClient::execute_set_cue_config(
    const PhonCueConfig& config, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (config.volume_percent > 100) {
        return Result<PhonCueConfig>::failure(ErrorCode::InvalidArgument, "Invalid Phon cue volume");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::CueConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::CueConfig;
                mut.cue = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    std::vector<uint8_t> payload{static_cast<uint8_t>(config.enabled), config.volume_percent};
    append32(payload, config.enabled_mask);
    auto response = command(kOpSetCueConfig, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_cues(*response.value)
        : Result<PhonCueConfig>::failure(response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_cue = *decoded.value;
                state_->has_confirmed_cue = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<void> PhonGattClient::set_peq_preamp(float left_db, float right_db, uint32_t timeout_ms) {
    if (!std::isfinite(left_db) || !std::isfinite(right_db) ||
        left_db < -36 || left_db > 18 || right_db < -36 || right_db > 18) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon PEQ preamp");
    }
    std::vector<uint8_t> payload;
    append32(payload, std::bit_cast<uint32_t>(left_db));
    append32(payload, std::bit_cast<uint32_t>(right_db));
    auto response = command(kOpPeqSetPreamp, payload, timeout_ms);
    if (!response.ok()) { return Result<void>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (!response.value->empty()) { return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ preamp response"); }
    return Result<void>::success();
}

Result<void> PhonGattClient::set_peq_bands(std::span<const PhonPeqBand> bands, uint32_t timeout_ms) {
    if (bands.empty() || bands.size() > 31) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon PEQ batch size");
    }
    std::vector<uint8_t> payload{static_cast<uint8_t>(bands.size())};
    for (const auto& band : bands) {
        if (band.index >= 64 || band.channel_mask < 1 || band.channel_mask > 3 ||
            static_cast<uint8_t>(band.type) > 7 || !std::isfinite(band.frequency_hz) ||
            !std::isfinite(band.q) || !std::isfinite(band.gain_db) ||
            band.frequency_hz < 5 || band.frequency_hz > 48000 || band.q <= 0.02f || band.q > 40 ||
            band.gain_db < -40 || band.gain_db > 40) {
            return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon PEQ band");
        }
        payload.push_back(band.index);
        payload.push_back(band.channel_mask);
        payload.push_back(static_cast<uint8_t>(band.enabled));
        payload.push_back(static_cast<uint8_t>(band.type));
        append32(payload, std::bit_cast<uint32_t>(band.frequency_hz));
        append32(payload, std::bit_cast<uint32_t>(band.q));
        append32(payload, std::bit_cast<uint32_t>(band.gain_db));
    }
    auto response = command(kOpPeqSetBandsBatch, payload, timeout_ms);
    if (!response.ok()) { return Result<void>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (response.value->size() != 1 || (*response.value)[0] != bands.size()) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ batch response");
    }
    return Result<void>::success();
}

Result<uint32_t> PhonGattClient::commit_peq(uint32_t sample_rate_hz, uint32_t timeout_ms) {
    if (sample_rate_hz != 0 && (sample_rate_hz < 8000 || sample_rate_hz > 192000)) {
        return Result<uint32_t>::failure(ErrorCode::InvalidArgument, "Invalid Phon PEQ sample rate");
    }
    std::vector<uint8_t> payload;
    if (sample_rate_hz != 0) { append32(payload, sample_rate_hz); }
    auto response = command(kOpPeqCommit, payload, timeout_ms);
    if (!response.ok()) { return Result<uint32_t>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (response.value->size() != 4) {
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ commit response");
    }
    const uint32_t actual_rate = read32(*response.value, 0);
    if (actual_rate < 8000 || actual_rate > 192000) {
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon PEQ render rate");
    }
    return Result<uint32_t>::success(actual_rate);
}

Result<void> PhonGattClient::set_factory_compensation(bool enabled, uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{static_cast<uint8_t>(enabled)};
    auto response = command(kOpPeqDriverCompToggle, payload, timeout_ms);
    if (!response.ok()) { return Result<void>::failure(response.error.code, response.error.message, response.error.device_status); }
    if (response.value->size() != 1 || (*response.value)[0] != payload[0]) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon factory compensation response");
    }
    return Result<void>::success();
}

Result<void> PhonGattClient::set_sleep_and_gesture_config(
    const PhonSleepGestureConfig& config,
    uint32_t timeout_ms) {
    if (config.idle_to_standby_sec == 0 || config.layflat_to_deep_sec == 0 ||
        config.wom_threshold_mg == 0 || config.gestures_mask > 0x0Fu) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Phon sleep/gesture configuration");
    }
    std::vector<uint8_t> payload;
    payload.reserve(6);
    append16(payload, config.idle_to_standby_sec);
    append16(payload, config.layflat_to_deep_sec);
    payload.push_back(config.wom_threshold_mg);
    payload.push_back(config.gestures_mask);
    auto response = command(kOpSleepAndGestureCfg, payload, timeout_ms);
    if (!response.ok()) {
        return Result<void>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (!response.value->empty()) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon sleep/gesture response");
    }
    return Result<void>::success();
}

Result<PhonSmartAncConfig> PhonGattClient::get_smart_anc_config(uint32_t timeout_ms) {
    auto response = command(kOpSmartAncGetCfg, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PhonSmartAncConfig>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_smart_anc_config(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_smart_anc = *decoded.value;
            state_->has_confirmed_smart_anc = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonSmartAncConfig> PhonGattClient::set_smart_anc_config(
    const PhonSmartAncConfig& config,
    uint32_t timeout_ms) {
    return execute_set_smart_anc_config(config, timeout_ms, 0u);
}

Result<PhonSmartAncConfig> PhonGattClient::execute_set_smart_anc_config(
    const PhonSmartAncConfig& config,
    uint32_t timeout_ms,
    uint64_t existing_mutation_id) {
    if (!valid_smart_anc_config(config)) {
        return Result<PhonSmartAncConfig>::failure(
            ErrorCode::InvalidArgument, "Invalid Phon Smart ANC configuration");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::SmartAncConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::SmartAncConfig;
                mut.smart_anc = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const auto payload = encode_smart_anc_config(config);
    auto response = command(kOpSmartAncSetCfg, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_smart_anc_config(*response.value)
        : Result<PhonSmartAncConfig>::failure(response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_smart_anc = *decoded.value;
                state_->has_confirmed_smart_anc = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonSmartAncTelemetry> PhonGattClient::get_smart_anc_telemetry(uint32_t timeout_ms) {
    auto response = command(kOpSmartAncGetTelem, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PhonSmartAncTelemetry>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_smart_anc_telemetry(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_smart_anc_telem = *decoded.value;
            state_->has_confirmed_smart_anc_telem = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonFitCalibResult> PhonGattClient::run_fit_calibration(
    const PhonFitCalibCommand& cmd,
    uint32_t timeout_ms) {
    if (static_cast<uint8_t>(cmd.action) > 4u || cmd.max_boost_db_x10 > 60u) {
        return Result<PhonFitCalibResult>::failure(
            ErrorCode::InvalidArgument, "Invalid Phon Fit calibration command");
    }
    const std::array<uint8_t, 4> payload{
        static_cast<uint8_t>(cmd.action),
        static_cast<uint8_t>(cmd.comp_enabled ? 1u : 0u),
        cmd.max_boost_db_x10,
        cmd.reserved,
    };
    const uint32_t per_cmd_timeout_ms = std::min<uint32_t>(timeout_ms, 1500u);
    auto response = command(kOpFitCalibCmd, payload, per_cmd_timeout_ms);
    if (!response.ok()) {
        return Result<PhonFitCalibResult>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto res = decode_fit_calib_result(*response.value);
    if (!res.ok()) {
        return res;
    }
    const bool expect_probe =
        (cmd.action == PhonFitCalibAction::CaptureRef || cmd.action == PhonFitCalibAction::RunCheck);
    if (!expect_probe) {
        return res;
    }
    const auto is_busy = [](PhonFitState st) {
        return st == PhonFitState::CapturingRef || st == PhonFitState::Checking;
    };
    if (!is_busy(res.value->fit_state)) {
        return res;
    }
    const uint32_t wait_budget_ms = std::max<uint32_t>(timeout_ms, 3000u);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_budget_ms);
    const std::array<uint8_t, 4> poll_payload{
        static_cast<uint8_t>(PhonFitCalibAction::GetStatus),
        static_cast<uint8_t>(cmd.comp_enabled ? 1u : 0u),
        cmd.max_boost_db_x10,
        0u,
    };
    while (is_busy(res.value->fit_state)) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return Result<PhonFitCalibResult>::failure(
                ErrorCode::Timeout, "Fit calibration timed out");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(180));
        auto poll_rsp = command(kOpFitCalibCmd, poll_payload, per_cmd_timeout_ms);
        if (!poll_rsp.ok()) {
            return Result<PhonFitCalibResult>::failure(
                poll_rsp.error.code, poll_rsp.error.message, poll_rsp.error.device_status);
        }
        res = decode_fit_calib_result(*poll_rsp.value);
        if (!res.ok()) {
            return res;
        }
    }
    return res;
}

Result<PhonOtaLimits> PhonGattClient::ota_begin(
    const PhonOtaImageInfo& image,
    bool include_signature,
    uint32_t command_timeout_ms,
    uint32_t job_timeout_ms,
    uint32_t pending_poll_ms) {
    if (image.image_size == 0 || image.image_size > kMaxPhonOtaSize) {
        return Result<PhonOtaLimits>::failure(ErrorCode::InvalidArgument, "Invalid PHONOTA image size");
    }
    std::vector<uint8_t> payload;
    const bool use_sig = include_signature && image.has_signature;
    payload.reserve(use_sig ? 103u : 39u);
    append32(payload, image.image_size);
    append16(payload, image.encrypted_crc16);
    payload.push_back(use_sig ? 1u : 0u);
    payload.insert(payload.end(), image.sha256.begin(), image.sha256.end());
    if (use_sig) {
        payload.insert(payload.end(), image.ecdsa_signature.begin(), image.ecdsa_signature.end());
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(job_timeout_ms);
    auto response = command(kOpOtaBegin, payload, command_timeout_ms);
    while (!response.ok() && response.error.code == ErrorCode::Pending) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return Result<PhonOtaLimits>::failure(ErrorCode::Timeout, "Phon OTA begin job timed out");
        }
        if (pending_poll_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(pending_poll_ms));
        }
        if (!is_connected()) {
            return Result<PhonOtaLimits>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        response = command(kOpOtaBegin, {}, command_timeout_ms);
    }

    if (!response.ok()) {
        return Result<PhonOtaLimits>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    if (response.value->size() != 4) {
        return Result<PhonOtaLimits>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA begin response");
    }
    PhonOtaLimits limits{};
    limits.window_bytes = read16(*response.value, 0);
    limits.max_chunk_bytes = read16(*response.value, 2);
    if (limits.window_bytes == 0 || limits.max_chunk_bytes == 0) {
        return Result<PhonOtaLimits>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA session limits");
    }
    return Result<PhonOtaLimits>::success(limits);
}

Result<uint32_t> PhonGattClient::ota_data(
    uint32_t offset,
    std::span<const uint8_t> chunk,
    uint32_t timeout_ms) {
    if (chunk.empty() || chunk.size() > (kMaxPayload - 4u)) {
        return Result<uint32_t>::failure(ErrorCode::InvalidArgument, "Invalid Phon OTA chunk size");
    }
    std::vector<uint8_t> payload;
    payload.reserve(4u + chunk.size());
    append32(payload, offset);
    payload.insert(payload.end(), chunk.begin(), chunk.end());
    auto response = command(kOpOtaData, payload, timeout_ms);
    if (!response.ok()) {
        return Result<uint32_t>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (response.value->size() != 4) {
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA data response");
    }
    return Result<uint32_t>::success(read32(*response.value, 0));
}

Result<uint32_t> PhonGattClient::ota_finalize(
    uint32_t command_timeout_ms,
    uint32_t job_timeout_ms,
    uint32_t pending_poll_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(job_timeout_ms);
    auto response = command(kOpOtaFinalize, {}, command_timeout_ms);
    while (!response.ok() && response.error.code == ErrorCode::Pending) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return Result<uint32_t>::failure(ErrorCode::Timeout, "Phon OTA finalize job timed out");
        }
        if (pending_poll_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(pending_poll_ms));
        }
        if (!is_connected()) {
            return Result<uint32_t>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
        }
        response = command(kOpOtaFinalize, {}, command_timeout_ms);
    }
    if (!response.ok()) {
        return Result<uint32_t>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (response.value->size() != 4) {
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA finalize response");
    }
    return Result<uint32_t>::success(read32(*response.value, 0));
}

Result<void> PhonGattClient::ota_rollback(uint32_t timeout_ms) {
    if (!is_connected()) {
        return Result<void>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
    }
    std::vector<uint8_t> payload;
    append32(payload, kOtaRollbackMagicLe);
    auto response = command(kOpOtaRollback, payload, timeout_ms);
    if (!response.ok()) {
        if (response.error.code == ErrorCode::NotConnected) {
            return Result<void>::success();
        }
        return Result<void>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (!response.value->empty()) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon rollback response");
    }
    return Result<void>::success();
}

Result<void> PhonGattClient::reboot_maskrom_dfu(uint32_t timeout_ms) {
    if (!is_connected()) {
        return Result<void>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
    }
    std::vector<uint8_t> payload;
    append32(payload, kMaskromDfuMagicLe);
    auto response = command(kOpRebootMaskromDfu, payload, timeout_ms);
    if (!response.ok()) {
        if (response.error.code == ErrorCode::NotConnected) {
            return Result<void>::success();
        }
        return Result<void>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (!response.value->empty()) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon DFU reboot response");
    }
    return Result<void>::success();
}

Result<void> PhonGattClient::switch_bank(uint8_t target_bank, uint32_t timeout_ms) {
    if (!is_connected()) {
        return Result<void>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
    }
    if (target_bank != 1u && target_bank != 2u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "target_bank must be 1 or 2");
    }
    std::vector<uint8_t> payload;
    payload.reserve(5u);
    payload.push_back(target_bank);
    append32(payload, PHON_SWITCH_BANK_MAGIC_LE);
    auto response = command(kOpSwitchBank, payload, timeout_ms);
    if (!response.ok()) {
        if (response.error.code == ErrorCode::NotConnected) {
            return Result<void>::success();
        }
        return Result<void>::failure(response.error.code, response.error.message, response.error.device_status);
    }
    if (!response.value->empty()) {
        return Result<void>::failure(ErrorCode::ProtocolError, "Invalid Phon switch_bank response");
    }
    return Result<void>::success();
}

namespace {

Result<std::vector<uint8_t>> read_paginated_blob(
    PhonGattClient& client,
    uint8_t opcode,
    uint16_t page_size,
    int max_pages,
    uint32_t timeout_ms,
    const char* label) {
    std::vector<uint8_t> out;
    uint16_t offset = 0;
    uint16_t total_expected = 0;

    for (int iter = 0; iter < max_pages; ++iter) {
        std::vector<uint8_t> req(4u);
        phon_wire_wr_le16(req.data(), offset);
        phon_wire_wr_le16(req.data() + 2u, page_size);
        auto response = client.command(opcode, req, timeout_ms);
        if (!response.ok()) {
            return Result<std::vector<uint8_t>>::failure(
                response.error.code, response.error.message, response.error.device_status);
        }
        const auto& p = *response.value;
        if (p.size() < 4u) {
            return Result<std::vector<uint8_t>>::failure(
                ErrorCode::ProtocolError, std::string("Truncated Phon ") + label + " response");
        }
        const uint16_t total = phon_wire_rd_le16(p.data());
        const uint16_t slice = phon_wire_rd_le16(p.data() + 2u);
        if (p.size() != 4u + static_cast<size_t>(slice)) {
            return Result<std::vector<uint8_t>>::failure(
                ErrorCode::ProtocolError, std::string("Mismatched Phon ") + label + " slice length");
        }
        if (total == 0u) {
            return Result<std::vector<uint8_t>>::success(std::vector<uint8_t>{});
        }
        if (iter == 0) {
            total_expected = total;
            out.reserve(total);
        }
        if (slice == 0u) {
            break;
        }
        out.insert(out.end(), p.begin() + 4, p.end());
        offset = static_cast<uint16_t>(offset + slice);
        if (offset >= total_expected) {
            break;
        }
    }
    return Result<std::vector<uint8_t>>::success(std::move(out));
}

} // namespace

Result<std::string> PhonGattClient::read_device_logs(uint32_t timeout_ms) {
    auto raw = read_paginated_blob(*this, kOpReadDeviceLogs, 480u, 256, timeout_ms, "device logs");
    if (!raw.ok()) {
        return Result<std::string>::failure(raw.error.code, raw.error.message, raw.error.device_status);
    }
    std::string text(reinterpret_cast<const char*>(raw.value->data()), raw.value->size());
    while (!text.empty() && text.back() == '\0') {
        text.pop_back();
    }
    return Result<std::string>::success(std::move(text));
}

Result<PhonCrashDump> PhonGattClient::read_crash_dump(uint32_t timeout_ms) {
    auto raw = read_paginated_blob(*this, kOpReadCrashDump, 128u, 32, timeout_ms, "crash dump");
    if (!raw.ok()) {
        return Result<PhonCrashDump>::failure(raw.error.code, raw.error.message, raw.error.device_status);
    }
    if (raw.value->empty()) {
        PhonCrashDump dump{};
        dump.present = false;
        dump.total_bytes = 0;
        return Result<PhonCrashDump>::success(dump);
    }
    auto decoded = decode_crash_dump(*raw.value);
    if (decoded.total_bytes == 0u) {
        decoded.total_bytes = static_cast<uint16_t>(std::min<size_t>(raw.value->size(), 65535u));
    }
    return Result<PhonCrashDump>::success(std::move(decoded));
}

Result<std::vector<PhonCrashSlotInfo>> PhonGattClient::read_all_crash_dumps(uint32_t timeout_ms) {
    auto raw = read_paginated_blob(*this, kOpReadCrashDump, 128u, 32, timeout_ms, "crash dump");
    if (!raw.ok()) {
        return Result<std::vector<PhonCrashSlotInfo>>::failure(
            raw.error.code, raw.error.message, raw.error.device_status);
    }
    if (raw.value->empty()) {
        return Result<std::vector<PhonCrashSlotInfo>>::success(std::vector<PhonCrashSlotInfo>{});
    }
    const auto slots = decode_crash_slots(*raw.value);
    std::vector<PhonCrashSlotInfo> out;
    out.reserve(slots.size());
    for (const auto& s : slots) {
        PhonCrashSlotInfo info{};
        info.slot_index = s.slot_index;
        info.bank = static_cast<uint8_t>(s.active_bank);
        info.uptime_ms = s.uptime_ms;
        info.reti = s.reti;
        info.rets = s.rets;
        info.psr = s.psr;
        info.sp = s.regs[15];
        info.crc16 = s.stored_crc16;
        info.crc_valid = s.crc_valid;
        info.reason = std::string(crash_reason_name(s.reason));
        info.log_tail = s.last_log;
        info.formatted = format_crash_slot_report(s, false);
        out.push_back(std::move(info));
    }
    return Result<std::vector<PhonCrashSlotInfo>>::success(std::move(out));
}

Result<uint32_t> PhonGattClient::run_ota(
    std::span<const uint8_t> phonota_bytes,
    PhonOtaProgressCallback progress_cb,
    PhonOtaOptions options) {
    auto emit = [&](PhonOtaPhase phase, uint32_t transferred, uint32_t total, std::string msg) {
        if (!progress_cb) {
            return;
        }
        const float pct = (total > 0) ? (100.0f * static_cast<float>(transferred) / static_cast<float>(total)) : 0.0f;
        progress_cb(PhonOtaProgress{phase, transferred, total, pct, std::move(msg)});
    };

    if (!is_connected() || !transport_) {
        emit(PhonOtaPhase::Failed, 0, 0, "Phon BLE disconnected");
        return Result<uint32_t>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
    }

    struct InFlightFlagGuard {
        std::atomic<bool>& flag;
        std::condition_variable& cv;
        explicit InFlightFlagGuard(std::atomic<bool>& f, std::condition_variable& c) : flag(f), cv(c) {
            flag.store(true);
        }
        ~InFlightFlagGuard() {
            flag.store(false);
            cv.notify_all();
        }
    };
    state_->ota_cancel_requested.store(false);
    InFlightFlagGuard ota_guard(state_->ota_in_flight, state_->worker_cv);
    std::lock_guard request_lock(state_->request_mutex);

    auto abort_cancelled = [&](bool begin_opened, uint32_t cancel_off, uint32_t cancel_total) {
        if (begin_opened && is_connected()) {
            const std::array<uint8_t, 1> abort_payload{PHON_OTA_ABORT_MARKER};
            (void)command_with_fallback(kOpOtaBegin, abort_payload, 500u, options.cached_read_fallback_ms);
        }
        emit(PhonOtaPhase::Failed, cancel_off, cancel_total, "OTA cancelled");
        return Result<uint32_t>::failure(ErrorCode::Cancelled, "OTA cancelled");
    };

    if (state_->ota_cancel_requested.load()) {
        return abort_cancelled(false, 0u, 0u);
    }

    emit(PhonOtaPhase::VerifyingImage, 0, 0, "Verifying .phonota package");
    PhonOtaImageInfo image{};
    if (options.verify_image) {
        auto verified = verify_phonota_bytes(phonota_bytes);
        if (!verified.ok()) {
            emit(PhonOtaPhase::Failed, 0, 0, verified.error.message);
            return Result<uint32_t>::failure(verified.error.code, verified.error.message, verified.error.device_status);
        }
        image = std::move(*verified.value);
    } else {
        if (phonota_bytes.size() <= 128u) {
            emit(PhonOtaPhase::Failed, 0, 0, "PHONOTA image too short");
            return Result<uint32_t>::failure(ErrorCode::UfwInvalid, "PHONOTA image too short");
        }
        image.image_size = read32(phonota_bytes, 20);
        if (image.image_size == 0 || image.image_size > kMaxPhonOtaSize ||
            static_cast<size_t>(image.image_size) != phonota_bytes.size() - PHON_OTA_CONTAINER_HDR_BYTES) {
            emit(PhonOtaPhase::Failed, 0, 0, "Invalid PHONOTA payload length");
            return Result<uint32_t>::failure(ErrorCode::UfwInvalid, "Invalid PHONOTA payload length");
        }
        image.encrypted_crc16 = read16(phonota_bytes, 24);
        image.plaintext_crc16 = read16(phonota_bytes, 26);
        image.chip_key = read16(phonota_bytes, 28);
        std::copy_n(phonota_bytes.begin() + 32, 32, image.sha256.begin());
        std::copy_n(phonota_bytes.begin() + 64, 64, image.ecdsa_signature.begin());
        image.has_signature = std::any_of(image.ecdsa_signature.begin(), image.ecdsa_signature.end(),
                                          [](uint8_t b) { return b != 0; });
        image.ciphertext.assign(phonota_bytes.begin() + 128, phonota_bytes.end());
    }

    const uint32_t total = image.image_size;
    emit(PhonOtaPhase::Beginning, 0, total, "Starting OTA session");

    const bool use_sig = options.include_signature && image.has_signature;
    std::vector<uint8_t> begin_payload;
    begin_payload.reserve(use_sig ? 103u : 39u);
    append32(begin_payload, image.image_size);
    append16(begin_payload, image.encrypted_crc16);
    begin_payload.push_back(use_sig ? 1u : 0u);
    begin_payload.insert(begin_payload.end(), image.sha256.begin(), image.sha256.end());
    if (use_sig) {
        begin_payload.insert(begin_payload.end(), image.ecdsa_signature.begin(), image.ecdsa_signature.end());
    }

    const auto begin_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(options.job_timeout_ms);
    bool reported_preparing = false;
    auto begin_res = command_with_fallback(
        kOpOtaBegin, begin_payload, options.command_timeout_ms, options.cached_read_fallback_ms);
    while (!begin_res.ok() && begin_res.error.code == ErrorCode::Pending) {
        if (state_->ota_cancel_requested.load()) {
            return abort_cancelled(false, 0u, total);
        }
        if (!reported_preparing) {
            emit(PhonOtaPhase::PreparingOnDevice, 0, total, "Preparing OTA on headset");
            reported_preparing = true;
        }
        if (std::chrono::steady_clock::now() >= begin_deadline) {
            emit(PhonOtaPhase::Failed, 0, total, "OTA begin job timed out");
            return Result<uint32_t>::failure(ErrorCode::Timeout, "OTA begin job timed out");
        }
        if (options.pending_poll_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(options.pending_poll_ms));
        }
        if (state_->ota_cancel_requested.load()) {
            return abort_cancelled(false, 0u, total);
        }
        begin_res = command_with_fallback(
            kOpOtaBegin, {}, options.command_timeout_ms, options.cached_read_fallback_ms);
    }
    if (!begin_res.ok()) {
        emit(PhonOtaPhase::Failed, 0, total, begin_res.error.message);
        return Result<uint32_t>::failure(begin_res.error.code, begin_res.error.message, begin_res.error.device_status);
    }
    if (begin_res.value->size() != 4) {
        emit(PhonOtaPhase::Failed, 0, total, "Invalid Phon OTA session limits");
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA session limits");
    }
    const uint16_t window_bytes = read16(*begin_res.value, 0);
    const uint16_t fw_max_chunk = read16(*begin_res.value, 2);
    if (window_bytes == 0 || fw_max_chunk == 0) {
        emit(PhonOtaPhase::Failed, 0, total, "Invalid Phon OTA session limits");
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Invalid Phon OTA session limits");
    }

    const bool use_ota_stream = options.prefer_ota_stream_channel && transport_->is_connected(kOtaChannel);
    if (use_ota_stream) {
        const size_t stream_chunk_limit = std::max<size_t>(
            1u, std::min<size_t>(fw_max_chunk, options.max_att_write_limit));
        uint32_t offset = 0;
        uint32_t window_sent = 0;
        while (offset < total) {
            if (state_->ota_cancel_requested.load()) {
                return abort_cancelled(true, offset, total);
            }
            const size_t to_send = std::min<size_t>(stream_chunk_limit, total - offset);
            const uint32_t next_offset = offset + static_cast<uint32_t>(to_send);
            const bool need_ack = (window_sent + to_send >= window_bytes) || (next_offset == total);
            if (need_ack) {
                std::lock_guard lock(state_->mutex);
                state_->waiting_ota_window_ack = true;
                state_->target_ota_window_offset = next_offset;
                state_->ota_window_ack_seen = false;
            }
            auto wr = transport_->write(
                kOtaChannel, std::span<const uint8_t>(image.ciphertext.data() + offset, to_send));
            if (!wr.ok()) {
                std::lock_guard lock(state_->mutex);
                state_->waiting_ota_window_ack = false;
                emit(PhonOtaPhase::Failed, offset, total, wr.error.message);
                return Result<uint32_t>::failure(wr.error.code, wr.error.message, wr.error.device_status);
            }
            if (need_ack) {
                std::unique_lock lock(state_->mutex);
                const bool acked = state_->response_ready.wait_for(
                    lock, std::chrono::milliseconds(options.command_timeout_ms), [&] {
                        return state_->ota_window_ack_seen || !state_->connected || state_->ota_cancel_requested.load();
                    });
                state_->waiting_ota_window_ack = false;
                if (state_->ota_cancel_requested.load()) {
                    lock.unlock();
                    return abort_cancelled(true, offset, total);
                }
                if (!state_->connected) {
                    emit(PhonOtaPhase::Failed, offset, total, "Phon BLE disconnected");
                    return Result<uint32_t>::failure(ErrorCode::NotConnected, "Phon BLE disconnected");
                }
                if (!acked) {
                    emit(PhonOtaPhase::Failed, offset, total, "Phon OTA window ACK timeout");
                    return Result<uint32_t>::failure(ErrorCode::Timeout, "Phon OTA window ACK timeout");
                }
                window_sent = 0;
            } else {
                window_sent += static_cast<uint32_t>(to_send);
            }
            offset = next_offset;
            emit(PhonOtaPhase::Transferring, offset, total, "Transferring firmware");
        }
    } else {
        if (options.max_att_write_limit < 112) {
            emit(PhonOtaPhase::Failed, 0, total, "Negotiated ATT value limit is smaller than 112");
            return Result<uint32_t>::failure(
                ErrorCode::InvalidArgument, "Negotiated ATT value limit is smaller than 112");
        }
        const size_t att_chunk_limit = std::min<size_t>(options.max_att_write_limit - 13u, 499u);
        const size_t chunk_limit = std::max<size_t>(1u, std::min<size_t>(att_chunk_limit, fw_max_chunk));

        uint32_t offset = 0;
        while (offset < total) {
            if (state_->ota_cancel_requested.load()) {
                return abort_cancelled(true, offset, total);
            }
            // Both bank payloads start 32 bytes into a 256-byte NOR page (matches ble_ota.swift).
            const size_t page_remaining = 256u - ((offset + 32u) % 256u);
            const size_t chunk_len = std::min({chunk_limit, page_remaining, static_cast<size_t>(total - offset)});
            std::vector<uint8_t> data_payload;
            data_payload.reserve(4u + chunk_len);
            append32(data_payload, offset);
            data_payload.insert(
                data_payload.end(),
                image.ciphertext.begin() + static_cast<ptrdiff_t>(offset),
                image.ciphertext.begin() + static_cast<ptrdiff_t>(offset + chunk_len));

            auto data_res = command_with_fallback(
                kOpOtaData, data_payload, options.command_timeout_ms, options.cached_read_fallback_ms);
            if (!data_res.ok()) {
                emit(PhonOtaPhase::Failed, offset, total, data_res.error.message);
                return Result<uint32_t>::failure(
                    data_res.error.code, data_res.error.message, data_res.error.device_status);
            }
            if (data_res.value->size() != 4 || read32(*data_res.value, 0) != offset + chunk_len) {
                emit(PhonOtaPhase::Failed, offset, total, "Unexpected OTA write offset");
                return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Unexpected OTA write offset");
            }
            offset += static_cast<uint32_t>(chunk_len);
            emit(PhonOtaPhase::Transferring, offset, total, "Transferring firmware");
            if (offset < total && options.pacing_ms > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(options.pacing_ms));
            }
        }
    }

    if (state_->ota_cancel_requested.load()) {
        return abort_cancelled(true, total, total);
    }

    emit(PhonOtaPhase::Finalizing, total, total, "Finalizing OTA");
    const auto fin_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(options.job_timeout_ms);
    bool reported_verifying = false;
    auto fin_res = command_with_fallback(
        kOpOtaFinalize, {}, options.command_timeout_ms, options.cached_read_fallback_ms);
    while (!fin_res.ok() && fin_res.error.code == ErrorCode::Pending) {
        if (!reported_verifying) {
            emit(PhonOtaPhase::VerifyingOnDevice, total, total, "Verifying OTA on headset");
            reported_verifying = true;
        }
        if (std::chrono::steady_clock::now() >= fin_deadline) {
            emit(PhonOtaPhase::Failed, total, total, "OTA finalize job timed out");
            return Result<uint32_t>::failure(ErrorCode::Timeout, "OTA finalize job timed out");
        }
        if (options.pending_poll_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(options.pending_poll_ms));
        }
        fin_res = command_with_fallback(
            kOpOtaFinalize, {}, options.command_timeout_ms, options.cached_read_fallback_ms);
    }
    if (!fin_res.ok()) {
        emit(PhonOtaPhase::Failed, total, total, fin_res.error.message);
        return Result<uint32_t>::failure(fin_res.error.code, fin_res.error.message, fin_res.error.device_status);
    }
    if (fin_res.value->size() != 4 || read32(*fin_res.value, 0) != total) {
        emit(PhonOtaPhase::Failed, total, total, "Unexpected OTA finalize offset");
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Unexpected OTA finalize offset");
    }

    emit(PhonOtaPhase::Succeeded, total, total, "OTA finalized. Power cycle the headset to boot the new bank.");
    return Result<uint32_t>::success(total);
}

void PhonGattClient::cancel_ota() {
    state_->ota_cancel_requested.store(true);
    state_->response_ready.notify_all();
    state_->worker_cv.notify_all();
}

std::vector<PhonEvent> PhonGattClient::take_events() {
    std::lock_guard lock(state_->mutex);
    std::vector<PhonEvent> events(state_->events.begin(), state_->events.end());
    state_->events.clear();
    return events;
}

std::optional<PhonEvent> PhonGattClient::pop_event() {
    std::lock_guard lock(state_->mutex);
    if (state_->events.empty()) { return std::nullopt; }
    PhonEvent event = std::move(state_->events.front());
    state_->events.pop_front();
    return event;
}

// ============================================================================
// Wave 2: 0x14 Fast PEQ Studio + Latest-Wins Conflated Transmitter,
//         0x15 Live Psychoacoustics, 0x16 Convolver, Extended 0x20 Peripherals
// ============================================================================

void PhonGattClient::submit_peq_delta_conflated(PhonPeqDeltaRequest request, uint32_t timeout_ms) {
    if (static_cast<uint8_t>(request.solo_mode) > 2u || request.solo_slot >= 64u ||
        !std::isfinite(request.preamp_left_db) || !std::isfinite(request.preamp_right_db)) {
        return;
    }
    if (request.bands.size() > 64u) {
        request.bands.resize(64u);
    }
    if (should_resequence_peq_slots(request.bands)) {
        for (size_t i = 0; i < request.bands.size(); ++i) {
            request.bands[i].index = static_cast<uint8_t>(i);
        }
    }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }

        if (state_->peq_conflated_pending) {
            // Merge new delta into the single pending slot (latest wins per band index),
            // preserving sticky ReplaceAll / ApplyPreamp flags and preamp values if not overridden.
            state_->remove_mutation_locked(state_->peq_conflated_mutation_id);
            if ((request.flags & PhonPeqStudioFlags::ReplaceAll) != 0u) {
                const bool prev_had_preamp =
                    (state_->peq_conflated_slot.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u;
                const float prev_l = state_->peq_conflated_slot.preamp_left_db;
                const float prev_r = state_->peq_conflated_slot.preamp_right_db;
                state_->peq_conflated_slot = std::move(request);
                if ((state_->peq_conflated_slot.flags & PhonPeqStudioFlags::ApplyPreamp) == 0u && prev_had_preamp) {
                    state_->peq_conflated_slot.flags |= PhonPeqStudioFlags::ApplyPreamp;
                    state_->peq_conflated_slot.preamp_left_db = prev_l;
                    state_->peq_conflated_slot.preamp_right_db = prev_r;
                }
            } else {
                const uint8_t sticky = static_cast<uint8_t>(
                    state_->peq_conflated_slot.flags &
                    (PhonPeqStudioFlags::ReplaceAll | PhonPeqStudioFlags::ApplyPreamp));
                state_->peq_conflated_slot.flags = static_cast<uint8_t>(request.flags | sticky);
                state_->peq_conflated_slot.solo_mode = request.solo_mode;
                state_->peq_conflated_slot.solo_slot = request.solo_slot;
                if ((state_->peq_conflated_slot.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u &&
                    (request.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u) {
                    state_->peq_conflated_slot.preamp_left_db = request.preamp_left_db;
                    state_->peq_conflated_slot.preamp_right_db = request.preamp_right_db;
                }
                for (const auto& incoming : request.bands) {
                    bool replaced = false;
                    for (auto& existing : state_->peq_conflated_slot.bands) {
                        if (existing.index == incoming.index) {
                            existing = incoming;
                            replaced = true;
                            break;
                        }
                    }
                    if (!replaced && state_->peq_conflated_slot.bands.size() < 64u) {
                        state_->peq_conflated_slot.bands.push_back(incoming);
                    }
                }
            }
        } else {
            state_->peq_conflated_slot = std::move(request);
            state_->peq_conflated_pending = true;
        }

        // Supersede any currently in-flight PeqStudio mutation, preserving its ApplyPreamp if needed.
        PhonPeqStudioState base_peq = state_->confirmed_peq_studio;
        for (auto& m : state_->active_mutations) {
            if (m.kind == State::OptimisticMutation::Kind::PeqStudio) {
                base_peq = m.peq_studio;
                if ((state_->peq_conflated_slot.flags & PhonPeqStudioFlags::AutoPreamp) == 0u &&
                    (state_->peq_conflated_slot.flags & PhonPeqStudioFlags::ApplyPreamp) == 0u &&
                    m.peq_has_preamp) {
                    state_->peq_conflated_slot.flags |= PhonPeqStudioFlags::ApplyPreamp;
                    state_->peq_conflated_slot.preamp_left_db = m.peq_studio.preamp_left_db;
                    state_->peq_conflated_slot.preamp_right_db = m.peq_studio.preamp_right_db;
                }
                m.superseded = true;
            }
        }

        state_->peq_conflated_timeout_ms = (timeout_ms == 0u) ? 2000u : timeout_ms;

        const uint64_t mid = state_->next_mutation_id++;
        state_->peq_conflated_mutation_id = mid;

        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::PeqStudio;
        mut.peq_studio = base_peq;
        mut.peq_studio.flags = static_cast<uint8_t>(
            (mut.peq_studio.flags & ~(PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
            (state_->peq_conflated_slot.flags & (PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
            PhonPeqStudioFlags::Dirty);
        mut.peq_studio.solo_mode = state_->peq_conflated_slot.solo_mode;
        mut.peq_studio.solo_slot = state_->peq_conflated_slot.solo_slot;
        if ((state_->peq_conflated_slot.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u) {
            mut.peq_has_preamp = true;
            mut.peq_studio.preamp_left_db = state_->peq_conflated_slot.preamp_left_db;
            mut.peq_studio.preamp_right_db = state_->peq_conflated_slot.preamp_right_db;
        }
        apply_delta_bands_to_list(
            mut.peq_studio.bands,
            state_->peq_conflated_slot,
            should_resequence_peq_slots(state_->peq_conflated_slot.bands));
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

uint64_t PhonGattClient::peq_conflated_tx_count() const {
    std::lock_guard lock(state_->mutex);
    return state_->peq_conflated_tx_counter;
}

void PhonGattClient::flush_pending_mutations(uint32_t timeout_ms) {
    std::unique_lock lock(state_->mutex);
    if (state_->worker_started && std::this_thread::get_id() == state_->worker_thread.get_id()) {
        return;
    }
    auto drained = [&]() {
        return state_->shutdown || (!state_->connected && !state_->pending_connect) ||
               (state_->pending_jobs.empty() && !state_->peq_conflated_pending &&
                state_->active_mutations.empty());
    };
    if (drained()) {
        return;
    }
    const uint32_t wait_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
    state_->flush_cv.wait_for(lock, std::chrono::milliseconds(wait_ms), drained);
}

void PhonGattClient::set_psychoacoustics_config_optimistic(
    const PsychoacousticsConfig& config, uint32_t timeout_ms) {
    if (!validate_psychoacoustics_config(config).ok()) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::Psychoacoustics);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::Psychoacoustics;
        mut.psycho = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::Psychoacoustics;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.psycho = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_convolver_params_optimistic(
    bool enabled, uint8_t wet_pct, int8_t gain_db_x10, uint32_t timeout_ms) {
    if (wet_pct > 100u || gain_db_x10 < -120 || gain_db_x10 > 60) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::ConvolverParams);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::ConvolverParams;
        mut.conv_enabled = enabled;
        mut.conv_wet_pct = wet_pct;
        mut.conv_gain_db_x10 = gain_db_x10;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::ConvolverParams;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.conv_enabled = enabled;
        job.conv_wet_pct = wet_pct;
        job.conv_gain_db_x10 = gain_db_x10;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_peripheral_config_optimistic(
    const PhonPeripheralConfig& config, uint32_t timeout_ms) {
    if (!valid_peripheral_cfg(config)) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::PeripheralConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::PeripheralConfig;
        mut.peripheral = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::PeripheralConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.peripheral = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

Result<std::vector<PhonPeqBand>> PhonGattClient::get_peq_studio_bands(uint32_t timeout_ms) {
    std::vector<PhonPeqBand> out;
    uint8_t start_index = 0u;
    uint8_t total_count = 0u;
    for (int iter = 0; iter < 16; ++iter) {
        const std::array<uint8_t, 2> payload{0x05u, start_index};
        auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
        if (!response.ok()) {
            return Result<std::vector<PhonPeqBand>>::failure(
                response.error.code, response.error.message, response.error.device_status);
        }
        const auto& d = *response.value;
        if (d.size() < 4u) {
            return Result<std::vector<PhonPeqBand>>::failure(
                ErrorCode::ProtocolError, "Truncated Phon PEQ studio bands response");
        }
        total_count = d[0];
        const uint8_t rsp_start = d[1];
        const uint8_t chunk_count = d[2];
        if (total_count > 64u || rsp_start != start_index ||
            d.size() != 4u + static_cast<size_t>(chunk_count) * 16u) {
            return Result<std::vector<PhonPeqBand>>::failure(
                ErrorCode::ProtocolError, "Invalid Phon PEQ studio bands chunk");
        }
        if (chunk_count == 0u) {
            break;
        }
        out.reserve(std::min<size_t>(64u, total_count));
        for (uint8_t i = 0u; i < chunk_count; ++i) {
            const size_t base = 4u + static_cast<size_t>(i) * 16u;
            PhonPeqBand b{};
            b.index = d[base + 0u];
            b.channel_mask = d[base + 1u];
            const uint8_t en_layer = d[base + 2u];
            b.enabled = (en_layer & 0x01u) != 0u;
            b.layer = normalize_peq_layer_tag(static_cast<uint8_t>((en_layer >> 4u) & 0x03u));
            const uint8_t raw_type = d[base + 3u];
            b.frequency_hz = std::bit_cast<float>(read32(d, base + 4u));
            b.q = std::bit_cast<float>(read32(d, base + 8u));
            b.gain_db = std::bit_cast<float>(read32(d, base + 12u));
            if (b.index >= 64u || b.channel_mask < 1u || b.channel_mask > 3u || raw_type > 7u ||
                !std::isfinite(b.frequency_hz) || !std::isfinite(b.q) || !std::isfinite(b.gain_db)) {
                return Result<std::vector<PhonPeqBand>>::failure(
                    ErrorCode::ProtocolError, "Invalid PEQ band entry in 0x14 GET_BANDS");
            }
            b.type = static_cast<PhonFilterType>(raw_type);
            out.push_back(b);
        }
        if (out.size() >= total_count || static_cast<unsigned>(start_index) + chunk_count >= 64u) {
            break;
        }
        start_index = static_cast<uint8_t>(start_index + chunk_count);
    }
    return Result<std::vector<PhonPeqBand>>::success(std::move(out));
}

namespace {
bool is_peq_get_bands_unsupported(const Error& err) {
    return err.code == ErrorCode::DeviceRejected &&
           (err.device_status == 0x02u || err.device_status == 0x03u || err.device_status == 0x06u);
}
} // namespace

Result<PhonPeqStudioState> PhonGattClient::get_peq_studio_state(uint32_t timeout_ms) {
    std::lock_guard request_lock(state_->request_mutex);
    const std::array<uint8_t, 1> payload{0x00u};
    auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPeqStudioState>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_peq_studio_state(*response.value);
    if (decoded.ok()) {
        if (decoded.value->active_band_count > 0u) {
            auto bands_res = get_peq_studio_bands(timeout_ms);
            if (bands_res.ok()) {
                decoded.value->bands = std::move(*bands_res.value);
            } else if (!is_peq_get_bands_unsupported(bands_res.error)) {
                return Result<PhonPeqStudioState>::failure(
                    bands_res.error.code, bands_res.error.message, bands_res.error.device_status);
            }
        }
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_peq_studio = *decoded.value;
            state_->has_confirmed_peq_studio = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPeqStudioAck> PhonGattClient::apply_peq_studio_delta(
    const PhonPeqDeltaRequest& req, uint32_t timeout_ms) {
    return execute_apply_peq_delta(req, timeout_ms, 0u);
}

Result<PhonPeqStudioAck> PhonGattClient::execute_apply_peq_delta(
    const PhonPeqDeltaRequest& req_in, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    const PhonPeqDeltaRequest& req = req_in;
    if (static_cast<uint8_t>(req.solo_mode) > 2u || req.solo_slot >= 64u ||
        req.bands.size() > 64u ||
        !std::isfinite(req.preamp_left_db) || !std::isfinite(req.preamp_right_db) ||
        req.preamp_left_db < -36.0f || req.preamp_left_db > 18.0f ||
        req.preamp_right_db < -36.0f || req.preamp_right_db > 18.0f) {
        return Result<PhonPeqStudioAck>::failure(ErrorCode::InvalidArgument, "Invalid Phon PEQ studio delta");
    }
    for (const auto& band : req.bands) {
        if (band.index >= 64u || band.channel_mask < 1u || band.channel_mask > 3u ||
            static_cast<uint8_t>(band.type) > 7u || !std::isfinite(band.frequency_hz) ||
            !std::isfinite(band.q) || !std::isfinite(band.gain_db) ||
            band.frequency_hz < 5.0f || band.frequency_hz > 48000.0f ||
            band.q <= 0.02f || band.q > 40.0f ||
            band.gain_db < -40.0f || band.gain_db > 40.0f) {
            return Result<PhonPeqStudioAck>::failure(ErrorCode::InvalidArgument, "Invalid PEQ band in 0x14 delta");
        }
    }

    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::PeqStudio);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::PeqStudio;
                mut.peq_studio = state_->confirmed_peq_studio;
                mut.peq_studio.flags = static_cast<uint8_t>(
                    (mut.peq_studio.flags & ~(PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
                    (req.flags & (PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
                    PhonPeqStudioFlags::Dirty);
                mut.peq_studio.solo_mode = req.solo_mode;
                mut.peq_studio.solo_slot = req.solo_slot;
                if ((req.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u) {
                    mut.peq_has_preamp = true;
                    mut.peq_studio.preamp_left_db = req.preamp_left_db;
                    mut.peq_studio.preamp_right_db = req.preamp_right_db;
                }
                apply_delta_bands_to_list(
                    mut.peq_studio.bands, req, should_resequence_peq_slots(req.bands));
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    // Send in <= 30-band 0x14 packets (1 packet for <= 30 bands; 2-3 packets for full 31..64 band sync)
    const bool resequence_slots = should_resequence_peq_slots(req.bands);
    constexpr size_t kMaxPerPacket = 30u;
    const size_t num_chunks = std::max<size_t>(1u, (req.bands.size() + kMaxPerPacket - 1u) / kMaxPerPacket);
    Result<PhonPeqStudioAck> decoded =
        Result<PhonPeqStudioAck>::failure(ErrorCode::ProtocolError, "Empty PEQ delta");
    uint8_t total_applied = 0;

    for (size_t chunk_idx = 0; chunk_idx < num_chunks; ++chunk_idx) {
        const size_t off = chunk_idx * kMaxPerPacket;
        const size_t cnt = (off < req.bands.size()) ? std::min(kMaxPerPacket, req.bands.size() - off) : 0u;
        uint8_t chunk_flags = req.flags;
        if ((chunk_flags & PhonPeqStudioFlags::AutoPreamp) != 0u) {
            chunk_flags &= static_cast<uint8_t>(~PhonPeqStudioFlags::ApplyPreamp);
        }
        if (chunk_idx > 0u) {
            chunk_flags &= static_cast<uint8_t>(~PhonPeqStudioFlags::ReplaceAll);
        }
        std::vector<uint8_t> payload;
        payload.reserve(13u + cnt * 16u);
        payload.push_back(0x01u); // action = LIVE_DELTA_APPLY
        payload.push_back(chunk_flags);
        payload.push_back(static_cast<uint8_t>(req.solo_mode));
        payload.push_back(req.solo_slot);
        append32(payload, std::bit_cast<uint32_t>(req.preamp_left_db));
        append32(payload, std::bit_cast<uint32_t>(req.preamp_right_db));
        payload.push_back(static_cast<uint8_t>(cnt));
        for (size_t i = 0; i < cnt; ++i) {
            const auto& band = req.bands[off + i];
            const uint8_t wire_slot = resequence_slots ? static_cast<uint8_t>(off + i) : band.index;
            const uint8_t layer_tag = normalize_peq_layer_tag(band.layer);
            const uint8_t en_layer = static_cast<uint8_t>(
                (band.enabled ? 0x01u : 0x00u) | ((layer_tag & 0x03u) << 4u));
            payload.push_back(wire_slot);
            payload.push_back(band.channel_mask);
            payload.push_back(en_layer);
            payload.push_back(static_cast<uint8_t>(band.type));
            append32(payload, std::bit_cast<uint32_t>(band.frequency_hz));
            append32(payload, std::bit_cast<uint32_t>(band.q));
            append32(payload, std::bit_cast<uint32_t>(band.gain_db));
        }

        auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
        if (!response.ok() && response.error.code == ErrorCode::DeviceRejected &&
            response.error.device_status == kStatusErrState) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            response = command(kOpPeqStudioCmd, payload, timeout_ms);
        }
        decoded = response.ok()
            ? decode_peq_studio_ack(*response.value)
            : Result<PhonPeqStudioAck>::failure(
                  response.error.code, response.error.message, response.error.device_status);
        if (!decoded.ok()) {
            break;
        }
        total_applied = static_cast<uint8_t>(std::min<unsigned>(255u, total_applied + decoded.value->applied_count));
        decoded.value->applied_count = total_applied;
    }
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_peq_studio.flags = decoded.value->flags;
                state_->confirmed_peq_studio.active_band_count = decoded.value->active_band_count;
                state_->confirmed_peq_studio.solo_mode = req.solo_mode;
                state_->confirmed_peq_studio.solo_slot = req.solo_slot;
                if ((req.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u) {
                    state_->confirmed_peq_studio.preamp_left_db = req.preamp_left_db;
                    state_->confirmed_peq_studio.preamp_right_db = req.preamp_right_db;
                }
                apply_delta_bands_to_list(
                    state_->confirmed_peq_studio.bands, req, resequence_slots);
                state_->confirmed_peq_studio.sample_rate_hz = decoded.value->sample_rate_hz;
                state_->has_confirmed_peq_studio = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPeqStudioAck> PhonGattClient::save_peq_studio_to_flash(uint32_t timeout_ms) {
    flush_pending_mutations(timeout_ms);
    const std::array<uint8_t, 1> payload{0x02u};
    auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPeqStudioAck>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_peq_studio_ack(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_peq_studio.flags = decoded.value->flags;
            state_->confirmed_peq_studio.active_band_count = decoded.value->active_band_count;
            state_->confirmed_peq_studio.sample_rate_hz = decoded.value->sample_rate_hz;
            state_->has_confirmed_peq_studio = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPeqStudioAck> PhonGattClient::revert_peq_studio(uint32_t timeout_ms) {
    flush_pending_mutations(timeout_ms);
    std::lock_guard request_lock(state_->request_mutex);
    const std::array<uint8_t, 1> payload{0x03u};
    auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPeqStudioAck>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_peq_studio_ack(*response.value);
    if (decoded.ok()) {
        std::vector<PhonPeqBand> reverted_bands;
        bool bands_updated = false;
        if (decoded.value->active_band_count == 0u) {
            bands_updated = true;
        } else {
            auto bands_res = get_peq_studio_bands(std::min<uint32_t>(timeout_ms, 1500u));
            if (bands_res.ok()) {
                reverted_bands = std::move(*bands_res.value);
                bands_updated = true;
            } else if (is_peq_get_bands_unsupported(bands_res.error)) {
                reverted_bands.clear();
                bands_updated = true;
            }
        }
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_peq_studio.flags = decoded.value->flags;
            state_->confirmed_peq_studio.active_band_count = decoded.value->active_band_count;
            state_->confirmed_peq_studio.sample_rate_hz = decoded.value->sample_rate_hz;
            if (bands_updated) {
                state_->confirmed_peq_studio.bands = std::move(reverted_bands);
            }
            state_->has_confirmed_peq_studio = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPeqStudioAck> PhonGattClient::reset_peq_studio_flat(uint32_t timeout_ms) {
    flush_pending_mutations(timeout_ms);
    const std::array<uint8_t, 1> payload{0x04u};
    auto response = command(kOpPeqStudioCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPeqStudioAck>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_peq_studio_ack(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_peq_studio.flags = decoded.value->flags;
            state_->confirmed_peq_studio.active_band_count = decoded.value->active_band_count;
            state_->confirmed_peq_studio.solo_mode = PhonPeqSoloMode::Off;
            state_->confirmed_peq_studio.preamp_left_db = 0.0f;
            state_->confirmed_peq_studio.preamp_right_db = 0.0f;
            state_->confirmed_peq_studio.sample_rate_hz = decoded.value->sample_rate_hz;
            state_->confirmed_peq_studio.bands.clear();
            state_->has_confirmed_peq_studio = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PsychoacousticsConfig> PhonGattClient::get_psychoacoustics_config(uint32_t timeout_ms) {
    auto response = command(kOpPsychoCfg, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PsychoacousticsConfig>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_psycho_cfg(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_psycho = *decoded.value;
            state_->has_confirmed_psycho = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PsychoacousticsConfig> PhonGattClient::set_psychoacoustics_config(
    const PsychoacousticsConfig& config, uint32_t timeout_ms) {
    return execute_set_psychoacoustics_config(config, timeout_ms, 0u);
}

Result<PsychoacousticsConfig> PhonGattClient::execute_set_psychoacoustics_config(
    const PsychoacousticsConfig& config, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (auto v = validate_psychoacoustics_config(config); !v.ok()) {
        return Result<PsychoacousticsConfig>::failure(v.error.code, v.error.message);
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::Psychoacoustics);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::Psychoacoustics;
                mut.psycho = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const auto payload = encode_psycho_cfg(config);
    auto response = command(kOpPsychoCfg, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_psycho_cfg(*response.value)
        : Result<PsychoacousticsConfig>::failure(response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_psycho = *decoded.value;
                state_->has_confirmed_psycho = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonConvolverStatus> PhonGattClient::get_convolver_status(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{0x00u};
    auto response = command(kOpConvolverCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonConvolverStatus>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_convolver_status(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_convolver = *decoded.value;
            state_->has_confirmed_convolver = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonConvolverStatus> PhonGattClient::set_convolver_params(
    bool enabled, uint8_t wet_pct, int8_t gain_db_x10, uint32_t timeout_ms) {
    return execute_set_convolver_params(enabled, wet_pct, gain_db_x10, timeout_ms, 0u);
}

Result<PhonConvolverStatus> PhonGattClient::execute_set_convolver_params(
    bool enabled, uint8_t wet_pct, int8_t gain_db_x10, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (wet_pct > 100u || gain_db_x10 < -120 || gain_db_x10 > 60) {
        return Result<PhonConvolverStatus>::failure(ErrorCode::InvalidArgument, "Invalid convolver params");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::ConvolverParams);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::ConvolverParams;
                mut.conv_enabled = enabled;
                mut.conv_wet_pct = wet_pct;
                mut.conv_gain_db_x10 = gain_db_x10;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const std::array<uint8_t, 4> payload{
        0x01u,
        static_cast<uint8_t>(enabled ? 1u : 0u),
        wet_pct,
        static_cast<uint8_t>(gain_db_x10),
    };
    auto response = command(kOpConvolverCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_convolver_status(*response.value)
        : Result<PhonConvolverStatus>::failure(response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_convolver = *decoded.value;
                state_->has_confirmed_convolver = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonConvolverStatus> PhonGattClient::upload_convolver_ir(
    const ImpulseResponse& ir, uint32_t timeout_ms) {
    if (ir.channels < 1u || ir.channels > 2u || ir.taps == 0u || ir.taps > kConvolverMaxTaps ||
        ir.pcm_i16.size() != static_cast<size_t>(ir.taps) * ir.channels) {
        return Result<PhonConvolverStatus>::failure(ErrorCode::InvalidArgument, "Invalid impulse response");
    }
    struct ConvUploadGuard {
        std::atomic<bool>& flag;
        std::condition_variable& cv;
        explicit ConvUploadGuard(std::atomic<bool>& f, std::condition_variable& c) : flag(f), cv(c) {
            flag.store(true);
        }
        ~ConvUploadGuard() {
            flag.store(false);
            cv.notify_all();
        }
    } conv_guard(state_->convolver_upload_in_flight, state_->worker_cv);
    std::lock_guard request_lock(state_->request_mutex);
    // 1. UPLOAD_BEGIN (9 B): [0x02, ch:u8, taps:u16, sr_hz:u32, fmt:u8 (0=int16_le)]
    std::vector<uint8_t> begin_req;
    begin_req.reserve(9u);
    begin_req.push_back(0x02u);
    begin_req.push_back(ir.channels);
    append16(begin_req, ir.taps);
    append32(begin_req, ir.sample_rate_hz);
    begin_req.push_back(0x00u); // fmt=0 int16_le
    auto begin_rsp = command(kOpConvolverCmd, begin_req, timeout_ms);
    if (!begin_rsp.ok()) {
        return Result<PhonConvolverStatus>::failure(
            begin_rsp.error.code, begin_rsp.error.message, begin_rsp.error.device_status);
    }
    auto begin_st = decode_convolver_status(*begin_rsp.value);
    if (!begin_st.ok()) {
        return begin_st;
    }

    // 2. UPLOAD_CHUNK (5 + len B, max 480 B per chunk)
    const auto raw_pcm = encode_impulse_response_pcm_le16(ir);
    constexpr size_t kMaxChunk = 480u;
    for (size_t off = 0; off < raw_pcm.size(); off += kMaxChunk) {
        const uint16_t chunk_len = static_cast<uint16_t>(std::min(kMaxChunk, raw_pcm.size() - off));
        std::vector<uint8_t> chunk_req;
        chunk_req.reserve(5u + chunk_len);
        chunk_req.push_back(0x03u);
        append16(chunk_req, static_cast<uint16_t>(off));
        append16(chunk_req, chunk_len);
        chunk_req.insert(chunk_req.end(), raw_pcm.begin() + static_cast<std::ptrdiff_t>(off),
                         raw_pcm.begin() + static_cast<std::ptrdiff_t>(off + chunk_len));
        auto chunk_rsp = command(kOpConvolverCmd, chunk_req, timeout_ms);
        if (!chunk_rsp.ok()) {
            return Result<PhonConvolverStatus>::failure(
                chunk_rsp.error.code, chunk_rsp.error.message, chunk_rsp.error.device_status);
        }
        if (chunk_rsp.value->size() != 4u || read16(*chunk_rsp.value, 0u) != static_cast<uint16_t>(off + chunk_len)) {
            return Result<PhonConvolverStatus>::failure(
                ErrorCode::ProtocolError, "Unexpected convolver chunk ack offset");
        }
    }

    // 3. UPLOAD_COMMIT (3 B): [0x04, crc16_xmodem:u16]
    std::vector<uint8_t> commit_req;
    commit_req.reserve(3u);
    commit_req.push_back(0x04u);
    append16(commit_req, ir.pcm_crc16_xmodem);
    auto commit_rsp = command(kOpConvolverCmd, commit_req, timeout_ms);
    if (!commit_rsp.ok()) {
        return Result<PhonConvolverStatus>::failure(
            commit_rsp.error.code, commit_rsp.error.message, commit_rsp.error.device_status);
    }
    auto decoded = decode_convolver_status(*commit_rsp.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_convolver = *decoded.value;
            state_->has_confirmed_convolver = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonConvolverStatus> PhonGattClient::upload_convolver_wav(
    std::span<const uint8_t> wav_or_irs_bytes, uint16_t max_taps, uint32_t timeout_ms) {
    auto parsed = parse_impulse_response_wav(wav_or_irs_bytes, max_taps, kConvolverTargetRateHz, true);
    if (!parsed.ok()) {
        return Result<PhonConvolverStatus>::failure(parsed.error.code, parsed.error.message);
    }
    return upload_convolver_ir(*parsed.value, timeout_ms);
}

Result<PhonConvolverStatus> PhonGattClient::clear_convolver_ir(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{0x05u};
    auto response = command(kOpConvolverCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonConvolverStatus>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_convolver_status(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_convolver = *decoded.value;
            state_->has_confirmed_convolver = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<void> PhonGattClient::load_convolver_builtin_preset(uint8_t preset_id, uint32_t timeout_ms) {
    if (preset_id > 2u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Convolver built-in preset_id must be 0..2");
    }
    const std::array<uint8_t, 2> payload{0x05u, preset_id};
    auto response = command(kOpConvolverCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<void>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    bool emit = false;
    {
        std::lock_guard lock(state_->mutex);
        state_->supersede_kind_locked(State::OptimisticMutation::Kind::ConvolverParams);
        if (!response.value->empty()) {
            auto decoded = decode_convolver_status(*response.value);
            if (decoded.ok()) {
                state_->confirmed_convolver = *decoded.value;
                state_->has_confirmed_convolver = true;
                emit = true;
            }
        } else {
            state_->confirmed_convolver.enabled = true;
            state_->has_confirmed_convolver = true;
            emit = true;
        }
        if (emit) {
            state_->last_mutation_rolled_back = false;
            state_->last_error_code = ErrorCode::Ok;
            state_->last_error_message.clear();
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
    }
    if (cb) { cb(snap); }
    return Result<void>::success();
}

Result<PhonPeripheralConfig> PhonGattClient::get_peripheral_config(uint32_t timeout_ms) {
    auto response = command(kOpSleepAndGestureCfg, {}, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPeripheralConfig>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_peripheral_cfg(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_peripheral = *decoded.value;
            state_->has_confirmed_peripheral = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPeripheralConfig> PhonGattClient::set_peripheral_config(
    const PhonPeripheralConfig& config, uint32_t timeout_ms) {
    return execute_set_peripheral_config(config, timeout_ms, 0u);
}

Result<PhonPeripheralConfig> PhonGattClient::execute_set_peripheral_config(
    const PhonPeripheralConfig& config, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (!valid_peripheral_cfg(config)) {
        return Result<PhonPeripheralConfig>::failure(
            ErrorCode::InvalidArgument, "Invalid Phon peripheral configuration");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::PeripheralConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::PeripheralConfig;
                mut.peripheral = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const auto payload = encode_peripheral_cfg(config);
    auto response = command(kOpSleepAndGestureCfg, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_peripheral_cfg(*response.value)
        : Result<PhonPeripheralConfig>::failure(response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_peripheral = *decoded.value;
                state_->has_confirmed_peripheral = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

// ============================================================================
// Wave 3: 0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My & Siren
// ============================================================================

void PhonGattClient::set_multipoint_config_optimistic(
    bool enabled, PhonMultipointPolicy policy, uint32_t timeout_ms) {
    if (static_cast<uint8_t>(policy) > 2u) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::MultipointConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::MultipointConfig;
        mut.mp_enabled = enabled;
        mut.mp_policy = policy;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::MultipointConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.mp_enabled = enabled;
        job.mp_policy = policy;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::switch_multipoint_active_host_optimistic(uint8_t slot_index, uint32_t timeout_ms) {
    if (slot_index > 1u) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::MultipointSwitchActive);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::MultipointSwitchActive;
        mut.mp_active_slot = slot_index;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::MultipointSwitchActive;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.mp_active_slot = slot_index;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_pairing_proto_config_optimistic(
    const PhonPairingProtoConfig& config, uint32_t timeout_ms) {
    if (!valid_pairing_proto_cfg(config)) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::PairingProtoConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::PairingProtoConfig;
        mut.pairing_proto = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::PairingProtoConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.pairing_proto = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_find_my_siren_optimistic(
    bool active, uint8_t volume_pct, uint8_t timeout_s, uint32_t timeout_ms) {
    if (volume_pct < 10u || volume_pct > 100u) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::FindMySiren);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::FindMySiren;
        mut.findmy_siren_active = active;
        mut.findmy_siren_vol = volume_pct;
        mut.findmy_siren_timeout_s = timeout_s;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::FindMySiren;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.findmy_siren_active = active;
        job.findmy_siren_vol = volume_pct;
        job.findmy_siren_timeout_s = timeout_s;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

void PhonGattClient::set_find_my_beacon_config_optimistic(
    const PhonFindMyBeaconConfig& config, uint32_t timeout_ms) {
    if (!valid_find_my_beacon_cfg(config)) { return; }
    PhonSnapshotCallback cb;
    PhonSessionSnapshot snap;
    {
        std::lock_guard lock(state_->mutex);
        if (state_->shutdown) { return; }
        state_->cancel_queued_and_supersede_active_locked(State::OptimisticMutation::Kind::FindMyBeaconConfig);
        const uint64_t mid = state_->next_mutation_id++;
        State::OptimisticMutation mut{};
        mut.id = mid;
        mut.kind = State::OptimisticMutation::Kind::FindMyBeaconConfig;
        mut.findmy_beacon = config;
        state_->active_mutations.push_back(mut);
        state_->last_mutation_rolled_back = false;
        ++state_->state_revision;

        State::AsyncJob job{};
        job.kind = State::OptimisticMutation::Kind::FindMyBeaconConfig;
        job.mutation_id = mid;
        job.timeout_ms = (timeout_ms == 0u) ? 3000u : timeout_ms;
        job.findmy_beacon = config;
        state_->pending_jobs.push_back(job);
        if (state_->snapshot_cb) {
            snap = state_->build_snapshot_locked();
            cb = state_->snapshot_cb;
        }
        ensure_worker_started_locked();
    }
    state_->worker_cv.notify_all();
    if (cb) { cb(snap); }
}

Result<PhonMultipointState> PhonGattClient::get_multipoint_state(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{0x00u};
    auto response = command(kOpMultipointCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonMultipointState>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_multipoint_state(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_multipoint = *decoded.value;
            state_->has_confirmed_multipoint = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonMultipointState> PhonGattClient::set_multipoint_config(
    bool enabled, PhonMultipointPolicy policy, uint32_t timeout_ms) {
    return execute_set_multipoint_config(enabled, policy, timeout_ms, 0u);
}

Result<PhonMultipointState> PhonGattClient::execute_set_multipoint_config(
    bool enabled, PhonMultipointPolicy policy, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (static_cast<uint8_t>(policy) > 2u) {
        return Result<PhonMultipointState>::failure(ErrorCode::InvalidArgument, "Invalid multipoint policy");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::MultipointConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::MultipointConfig;
                mut.mp_enabled = enabled;
                mut.mp_policy = policy;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    const std::array<uint8_t, 3> payload{
        0x01u,
        static_cast<uint8_t>(enabled ? 1u : 0u),
        static_cast<uint8_t>(policy),
    };
    auto response = command(kOpMultipointCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_multipoint_state(*response.value)
        : Result<PhonMultipointState>::failure(
              response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_multipoint = *decoded.value;
                state_->has_confirmed_multipoint = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonMultipointState> PhonGattClient::switch_multipoint_active_host(
    uint8_t slot_index, uint32_t timeout_ms) {
    return execute_switch_multipoint_active(slot_index, timeout_ms, 0u);
}

Result<PhonMultipointState> PhonGattClient::execute_switch_multipoint_active(
    uint8_t slot_index, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (slot_index > 1u) {
        return Result<PhonMultipointState>::failure(ErrorCode::InvalidArgument, "Multipoint slot must be 0 or 1");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::MultipointSwitchActive);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::MultipointSwitchActive;
                mut.mp_active_slot = slot_index;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    const std::array<uint8_t, 2> payload{0x02u, slot_index};
    auto response = command(kOpMultipointCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_multipoint_state(*response.value)
        : Result<PhonMultipointState>::failure(
              response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_multipoint = *decoded.value;
                state_->has_confirmed_multipoint = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonMultipointState> PhonGattClient::disconnect_multipoint_host(
    uint8_t slot_index, uint32_t timeout_ms) {
    if (slot_index > 1u) {
        return Result<PhonMultipointState>::failure(ErrorCode::InvalidArgument, "Multipoint slot must be 0 or 1");
    }
    const std::array<uint8_t, 2> payload{0x03u, slot_index};
    auto response = command(kOpMultipointCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonMultipointState>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_multipoint_state(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_multipoint = *decoded.value;
            state_->has_confirmed_multipoint = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPairingProtoConfig> PhonGattClient::get_pairing_proto_config(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{0x00u};
    auto response = command(kOpPairingProtoCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPairingProtoConfig>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_pairing_proto_cfg(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_pairing_proto = *decoded.value;
            state_->has_confirmed_pairing_proto = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPairingProtoConfig> PhonGattClient::set_pairing_proto_config(
    const PhonPairingProtoConfig& config, uint32_t timeout_ms) {
    return execute_set_pairing_proto_config(config, timeout_ms, 0u);
}

Result<PhonPairingProtoConfig> PhonGattClient::execute_set_pairing_proto_config(
    const PhonPairingProtoConfig& config, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (!valid_pairing_proto_cfg(config)) {
        return Result<PhonPairingProtoConfig>::failure(
            ErrorCode::InvalidArgument, "Invalid Fast Pair / Swift Pair configuration");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::PairingProtoConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::PairingProtoConfig;
                mut.pairing_proto = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const auto cfg_wire = encode_pairing_proto_cfg(config);
    std::vector<uint8_t> payload;
    payload.reserve(41u);
    payload.push_back(0x01u);
    payload.insert(payload.end(), cfg_wire.begin(), cfg_wire.end());
    auto response = command(kOpPairingProtoCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_pairing_proto_cfg(*response.value)
        : Result<PhonPairingProtoConfig>::failure(
              response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_pairing_proto = *decoded.value;
                state_->has_confirmed_pairing_proto = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonPairingProtoConfig> PhonGattClient::set_fast_pair_anti_spoofing_key(
    std::span<const uint8_t> key_32_bytes, uint32_t timeout_ms) {
    if (!key_32_bytes.empty() && key_32_bytes.size() != 32u) {
        return Result<PhonPairingProtoConfig>::failure(
            ErrorCode::InvalidArgument, "Fast Pair Anti-Spoofing key must be 32 bytes (or empty to clear)");
    }
    std::array<uint8_t, 33> payload{};
    payload[0] = 0x02u;
    if (key_32_bytes.size() == 32u) {
        std::copy_n(key_32_bytes.begin(), 32u, payload.begin() + 1);
    }
    auto response = command(kOpPairingProtoCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonPairingProtoConfig>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_pairing_proto_cfg(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_pairing_proto = *decoded.value;
            state_->has_confirmed_pairing_proto = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonFindMyState> PhonGattClient::get_find_my_state(uint32_t timeout_ms) {
    const std::array<uint8_t, 1> payload{0x00u};
    auto response = command(kOpFindMyCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonFindMyState>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_find_my_state(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_find_my = *decoded.value;
            state_->has_confirmed_find_my = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonFindMyState> PhonGattClient::set_find_my_siren(
    bool active, uint8_t volume_pct, uint8_t timeout_s, uint32_t timeout_ms) {
    return execute_set_find_my_siren(active, volume_pct, timeout_s, timeout_ms, 0u);
}

Result<PhonFindMyState> PhonGattClient::execute_set_find_my_siren(
    bool active, uint8_t volume_pct, uint8_t timeout_s, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (volume_pct < 10u || volume_pct > 100u) {
        return Result<PhonFindMyState>::failure(ErrorCode::InvalidArgument, "Siren volume must be 10..100%");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::FindMySiren);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::FindMySiren;
                mut.findmy_siren_active = active;
                mut.findmy_siren_vol = volume_pct;
                mut.findmy_siren_timeout_s = timeout_s;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    const std::array<uint8_t, 4> payload{
        0x01u,
        static_cast<uint8_t>(active ? 1u : 0u),
        volume_pct,
        timeout_s,
    };
    auto response = command(kOpFindMyCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_find_my_state(*response.value)
        : Result<PhonFindMyState>::failure(
              response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_find_my = *decoded.value;
                state_->has_confirmed_find_my = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonFindMyState> PhonGattClient::set_find_my_beacon_config(
    const PhonFindMyBeaconConfig& config, uint32_t timeout_ms) {
    return execute_set_find_my_beacon_config(config, timeout_ms, 0u);
}

Result<PhonFindMyState> PhonGattClient::execute_set_find_my_beacon_config(
    const PhonFindMyBeaconConfig& config, uint32_t timeout_ms, uint64_t existing_mutation_id) {
    if (!valid_find_my_beacon_cfg(config)) {
        return Result<PhonFindMyState>::failure(ErrorCode::InvalidArgument, "Invalid Find-My beacon configuration");
    }
    uint64_t mutation_id = existing_mutation_id;
    if (mutation_id == 0u) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->supersede_kind_locked(State::OptimisticMutation::Kind::FindMyBeaconConfig);
            if (state_->optimistic_enabled && state_->connected) {
                mutation_id = state_->next_mutation_id++;
                State::OptimisticMutation mut{};
                mut.id = mutation_id;
                mut.kind = State::OptimisticMutation::Kind::FindMyBeaconConfig;
                mut.findmy_beacon = config;
                state_->active_mutations.push_back(mut);
                state_->last_mutation_rolled_back = false;
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }

    uint8_t mode_flags = 0u;
    if (config.apple_haystack_enabled) { mode_flags |= PhonFindMyFlags::AppleHaystackEnabled; }
    if (config.google_fmdn_enabled) { mode_flags |= PhonFindMyFlags::GoogleFmdnEnabled; }
    if (config.periodic_wake_enabled) { mode_flags |= PhonFindMyFlags::PeriodicWakeEnabled; }
    const std::array<uint8_t, 8> payload{
        0x02u,
        mode_flags,
        static_cast<uint8_t>(config.wake_interval_s & 0xFFu),
        static_cast<uint8_t>((config.wake_interval_s >> 8u) & 0xFFu),
        config.burst_duration_s,
        static_cast<uint8_t>(config.beacon_tx_power_dbm),
        config.key_rotation_min,
        0u,
    };
    auto response = command(kOpFindMyCmd, payload, timeout_ms);
    auto decoded = response.ok()
        ? decode_find_my_state(*response.value)
        : Result<PhonFindMyState>::failure(
              response.error.code, response.error.message, response.error.device_status);
    {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            const bool superseded = state_->pop_mutation_check_superseded_locked(mutation_id);
            if (decoded.ok()) {
                state_->confirmed_find_my = *decoded.value;
                state_->has_confirmed_find_my = true;
                if (!superseded) {
                    state_->last_mutation_rolled_back = false;
                    state_->last_error_code = ErrorCode::Ok;
                    state_->last_error_message.clear();
                }
            } else if (!superseded && mutation_id != 0u) {
                state_->last_mutation_rolled_back = true;
                state_->last_error_code = decoded.error.code;
                state_->last_error_message = decoded.error.message;
            }
            if (!superseded && (decoded.ok() || mutation_id != 0u)) {
                ++state_->state_revision;
                if (state_->snapshot_cb) {
                    snap = state_->build_snapshot_locked();
                    cb = state_->snapshot_cb;
                }
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

Result<PhonFindMyState> PhonGattClient::set_find_my_beacon_key(
    PhonFindMyNetwork network, std::span<const uint8_t> key_bytes, uint32_t timeout_ms) {
    if (static_cast<uint8_t>(network) > 1u) {
        return Result<PhonFindMyState>::failure(ErrorCode::InvalidArgument, "Invalid Find-My network");
    }
    const size_t expected_len = (network == PhonFindMyNetwork::AppleHaystack) ? 28u : 32u;
    if (!key_bytes.empty() && key_bytes.size() != expected_len) {
        return Result<PhonFindMyState>::failure(
            ErrorCode::InvalidArgument, "Invalid Find-My key length (0 to clear, 28B Apple, 32B Google)");
    }
    std::vector<uint8_t> payload;
    payload.reserve(3u + key_bytes.size());
    payload.push_back(0x03u);
    payload.push_back(static_cast<uint8_t>(network));
    payload.push_back(static_cast<uint8_t>(key_bytes.size()));
    payload.insert(payload.end(), key_bytes.begin(), key_bytes.end());
    auto response = command(kOpFindMyCmd, payload, timeout_ms);
    if (!response.ok()) {
        return Result<PhonFindMyState>::failure(
            response.error.code, response.error.message, response.error.device_status);
    }
    auto decoded = decode_find_my_state(*response.value);
    if (decoded.ok()) {
        PhonSnapshotCallback cb;
        PhonSessionSnapshot snap;
        {
            std::lock_guard lock(state_->mutex);
            state_->confirmed_find_my = *decoded.value;
            state_->has_confirmed_find_my = true;
            ++state_->state_revision;
            if (state_->snapshot_cb) {
                snap = state_->build_snapshot_locked();
                cb = state_->snapshot_cb;
            }
        }
        if (cb) { cb(snap); }
    }
    return decoded;
}

} // namespace phon
