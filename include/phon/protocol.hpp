/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

namespace wire {

// Haylou Classic control sentinels: AA BB CC <inner> DD EE FF
inline constexpr std::array<uint8_t, 3> kStartSentinel = {0xAA, 0xBB, 0xCC};
inline constexpr std::array<uint8_t, 3> kEndSentinel = {0xDD, 0xEE, 0xFF};

inline constexpr uint8_t kFlagsAppRequest = 0xC0;
inline constexpr uint8_t kFlagsDeviceResponse = 0x00;
inline constexpr uint16_t kMaxInnerLength = 0x0200;

// Wire opcodes (docs/PROTOCOL.md & docs/COMMANDS.md)
enum Opcode : uint8_t {
    GetDeviceInfo = 0x02,
    FactoryReset = 0x03,
    SetDeviceInfo = 0x08,
    GetRunInfo = 0x09,
    SendFileAlias = 0x0B,
    DeviceEvent = 0x0E,
    FactoryResetAlias = 0x11,
    SendFile = 0x12,
    QueryCmdE1 = 0xE1,
    WriteDeviceConfig = 0xF2,
    ReadDeviceConfig = 0xF3,
};

// Opcode 0x02 GetDeviceInfo 32-bit BE request mask bits
enum DeviceInfoMask : uint32_t {
    AttrMaskName = 0x00000001u,
    AttrMaskVersion = 0x00000002u,
    AttrMaskSingleBattery = 0x00000004u,
    AttrMaskCommProtocolVer = 0x00000008u,
    AttrMaskPostConnectBulk = 0x0000000Fu,
    AttrMaskMultiBattery = 0x00000400u,
};

// Opcode 0x02 response ordinals
enum DeviceInfoOrdinal : uint8_t {
    InfoOrdName = 0x00,
    InfoOrdVersion = 0x01,
    InfoOrdSingleBattery = 0x02,
    InfoOrdCommProtocolVer = 0x03,
    InfoOrdMultiBattery = 0x0A,
};

// Opcode 0x09 GetRunInfo 32-bit BE request mask bits
enum RunInfoMask : uint32_t {
    RunMaskLocalMac = 0x00000001u,
    RunMaskConnectedPeers = 0x00000008u,
    RunMaskAncMode = 0x00000200u,
    RunMaskGameMode = 0x00000800u,
    RunMaskEqPreset = 0x00001000u,
    RunMaskLdac = 0x00010000u,
    RunMaskMultipoint = 0x00020000u,
    RunMaskSpatialMode = 0x00040000u,
    RunMaskSpatialScene = 0x00080000u,
    RunMaskWindNoise = 0x00100000u,
    RunMaskWearStatus = 0x00200000u,
};

// Opcode 0x09 response ordinals
enum RunInfoOrdinal : uint8_t {
    RunOrdLocalMac = 0x00,
    RunOrdConnectedPeers = 0x03,
    RunOrdAncMode = 0x09,
    RunOrdGameMode = 0x0B,
    RunOrdEqPreset = 0x0C,
    RunOrdMultipointAlt = 0x0E,
    RunOrdLdac = 0x10,
    RunOrdMultipoint = 0x11,
    RunOrdSpatialMode = 0x12,
    RunOrdSpatialScene = 0x13,
    RunOrdWindNoise = 0x14,
    RunOrdWearStatus = 0x15,
};

// Opcode 0x08 SetDeviceInfo attribute IDs
enum SetAttrId : uint8_t {
    SetAttrLegacyEq = 0x02,
    SetAttrAncMode = 0x04,
    SetAttrGameMode = 0x05,
    SetAttrLdac = 0x08,
    SetAttrMultipoint = 0x09,
    SetAttrSpatialMode = 0x0A,
    SetAttrSpatialScene = 0x0B,
    SetAttrWindNoise = 0x0C,
    SetAttrSpatialModeAlt = 0x10,
    SetAttrSpatialSceneAlt = 0x11,
    SetAttrWindNoiseAlt = 0x12,
};

// Opcode 0x0E unsolicited notification ordinals (S40 v1.0.3.0)
enum EventOrdinal : uint8_t {
    EventOrdAncMode = 0x08,
    EventOrdGameMode = 0x09,
    EventOrdLdac = 0x0B,
    EventOrdMultipoint = 0x0C,
    EventOrdSpatialMode = 0x0D,
};

// Opcode 0xF2 / 0xF3 16-bit BE device config IDs (Haylou V1.5.8 HOP_CONFIG_*)
enum ConfigId : uint16_t {
    ConfigTouchLeft = 0x0001,
    ConfigTouchGestureTable = 0x0002, // HOP_CONFIG_CUSTOMS_BUTTON: [trigger, left_action, right_action]
    ConfigWearDetection = 0x0003,
    ConfigAutoOffTimer = 0x0004,
    ConfigEarbudCompactness = 0x0006, // HOP_CONFIG_EARBUD_COMPACTNESS
    ConfigEqMode = 0x0007,
    ConfigBluetoothName = 0x0008,
    ConfigFindHeadset = 0x0009,
    ConfigAncDepthLevel = 0x000B,
    ConfigDeviceSleepMode = 0x000F,   // HOP_CONFIG_DEVICE_SLEEP (global touch-disable)
    ConfigMultipoint = 0x0010,
    ConfigLdac = 0x0012,
    ConfigWindNoise = 0x0013,
};

} // namespace wire

enum class PacketKind : uint8_t {
    Request = 0,
    Response = 1,
    UnsolicitedEvent = 2,
};

struct OpenHaylouFrame {
    uint8_t flags = 0;
    uint8_t opcode = 0;
    uint8_t status = 0; // Valid when kind == PacketKind::Response (except 0xE1)
    uint8_t sequence = 0;
    std::vector<uint8_t> payload;

    [[nodiscard]] PacketKind kind() const noexcept;
    [[nodiscard]] bool is_response() const noexcept { return (flags & 0x40u) == 0; }
};

// Sequence generator matching APK RequestManager: 0x00..0xFE, wraps to 0x00 (never emits 0xFF).
class SequenceCounter {
public:
    void reset() noexcept { next_ = 0; }
    [[nodiscard]] uint8_t next() noexcept {
        const uint8_t current = next_;
        next_ = (next_ >= 0xFEu) ? 0x00u : static_cast<uint8_t>(next_ + 1u);
        return current;
    }
    [[nodiscard]] uint8_t peek() const noexcept { return next_; }

private:
    uint8_t next_ = 0;
};

// Arbitrary chunk stream reassembler for AA BB CC ... DD EE FF frames.
class OpenHaylouStreamFramer {
public:
    void reset() noexcept { buffer_.clear(); }
    void push_bytes(std::span<const uint8_t> chunk);
    [[nodiscard]] std::optional<OpenHaylouFrame> pop_frame();
    [[nodiscard]] size_t buffered_bytes() const noexcept { return buffer_.size(); }

private:
    std::vector<uint8_t> buffer_;
};

// Stateless frame encoders & decoders
[[nodiscard]] std::vector<uint8_t> encode_request_frame(
    uint8_t opcode,
    uint8_t sequence,
    std::span<const uint8_t> payload = {});

[[nodiscard]] std::vector<uint8_t> encode_response_frame(
    uint8_t opcode,
    uint8_t status,
    uint8_t sequence,
    std::span<const uint8_t> data = {},
    uint8_t flags = wire::kFlagsDeviceResponse);

[[nodiscard]] std::vector<uint8_t> encode_unsolicited_event(
    uint8_t sequence,
    uint8_t event_ordinal,
    uint8_t value);

[[nodiscard]] Result<OpenHaylouFrame> decode_frame(std::span<const uint8_t> raw_frame);

// Typed S40 / Haylou command payload builders
namespace commands {

[[nodiscard]] std::vector<uint8_t> build_get_device_info(uint8_t seq, uint32_t attr_mask = wire::AttrMaskPostConnectBulk);
[[nodiscard]] std::vector<uint8_t> build_get_run_info(uint8_t seq, uint32_t run_mask);
[[nodiscard]] std::vector<uint8_t> build_set_device_info(uint8_t seq, uint8_t set_attr_id, uint8_t value);
[[nodiscard]] std::vector<uint8_t> build_read_config(uint8_t seq, uint16_t config_id);
[[nodiscard]] std::vector<uint8_t> build_write_config(uint8_t seq, uint16_t config_id, std::span<const uint8_t> data);

[[nodiscard]] std::vector<uint8_t> build_set_anc_mode(uint8_t seq, AncMode mode);
[[nodiscard]] std::vector<uint8_t> build_read_anc_depth(uint8_t seq);
[[nodiscard]] std::vector<uint8_t> build_set_anc_depth(uint8_t seq, AncDepthLevel level);
[[nodiscard]] std::vector<uint8_t> build_set_wind_noise(uint8_t seq, bool enabled);

[[nodiscard]] std::vector<uint8_t> build_read_eq_preset(uint8_t seq);
[[nodiscard]] std::vector<uint8_t> build_set_eq_preset(uint8_t seq, EqPreset preset);
[[nodiscard]] Result<std::string> serialize_custom_eq_csv(const CustomEqConfig& eq);
[[nodiscard]] Result<CustomEqConfig> parse_custom_eq_csv(std::string_view csv);
[[nodiscard]] Result<std::vector<uint8_t>> build_send_custom_eq(uint8_t seq, const CustomEqConfig& eq);
[[nodiscard]] std::vector<uint8_t> build_send_sound_market_preset(uint8_t seq, SoundMarketPreset preset);
[[nodiscard]] Result<std::vector<uint8_t>> build_send_file(uint8_t seq, std::span<const uint8_t> file_bytes, uint8_t selector = 0x01);

[[nodiscard]] std::vector<uint8_t> build_set_ldac(uint8_t seq, bool enabled);
[[nodiscard]] std::vector<uint8_t> build_set_game_mode(uint8_t seq, bool enabled);
[[nodiscard]] std::vector<uint8_t> build_set_spatial_mode(uint8_t seq, SpatialAudioMode mode);
[[nodiscard]] std::vector<uint8_t> build_set_spatial_scene(uint8_t seq, SpatialAudioScene scene);
[[nodiscard]] std::vector<uint8_t> build_set_multipoint(uint8_t seq, bool enabled);
[[nodiscard]] std::vector<uint8_t> build_read_connected_peers(uint8_t seq);

[[nodiscard]] Result<std::vector<uint8_t>> build_set_bluetooth_name(uint8_t seq, std::string_view utf8_name);
[[nodiscard]] std::vector<uint8_t> build_find_device(uint8_t seq, bool ring);
[[nodiscard]] std::vector<uint8_t> build_factory_reset(uint8_t seq);
[[nodiscard]] std::vector<uint8_t> build_set_auto_off_timer(uint8_t seq, uint16_t minutes);
[[nodiscard]] std::vector<uint8_t> build_set_wear_detection(uint8_t seq, bool enabled);
[[nodiscard]] std::vector<uint8_t> build_get_touch_gestures(uint8_t seq);
[[nodiscard]] std::vector<uint8_t> build_set_touch_gesture(
    uint8_t seq,
    TouchGestureTrigger trigger,
    TouchGestureAction left_action,
    TouchGestureAction right_action);
[[nodiscard]] std::vector<uint8_t> build_get_touch_sleep_mode(uint8_t seq);
[[nodiscard]] std::vector<uint8_t> build_set_touch_sleep_mode(uint8_t seq, bool enabled);

} // namespace commands

// Applies decoded response or 0x0E unsolicited event into DeviceState (pure state reducer)
[[nodiscard]] Result<bool> apply_inbound_frame_to_state(const OpenHaylouFrame& frame, DeviceState& state);

} // namespace phon

#endif // __cplusplus
