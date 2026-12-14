/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace phon {

PacketKind OpenHaylouFrame::kind() const noexcept {
    if ((flags & 0x40u) == 0) {
        return PacketKind::Response;
    }
    if (opcode == wire::DeviceEvent) {
        return PacketKind::UnsolicitedEvent;
    }
    return PacketKind::Request;
}

std::vector<uint8_t> encode_request_frame(
    uint8_t opcode,
    uint8_t sequence,
    std::span<const uint8_t> payload) {
    const uint16_t inner_len = static_cast<uint16_t>(1u + payload.size());
    std::vector<uint8_t> out;
    out.reserve(10u + payload.size());
    out.insert(out.end(), wire::kStartSentinel.begin(), wire::kStartSentinel.end());
    out.push_back(wire::kFlagsAppRequest);
    out.push_back(opcode);
    out.push_back(static_cast<uint8_t>((inner_len >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(inner_len & 0xFFu));
    out.push_back(sequence);
    out.insert(out.end(), payload.begin(), payload.end());
    out.insert(out.end(), wire::kEndSentinel.begin(), wire::kEndSentinel.end());
    return out;
}

std::vector<uint8_t> encode_response_frame(
    uint8_t opcode,
    uint8_t status,
    uint8_t sequence,
    std::span<const uint8_t> data,
    uint8_t flags) {
    const bool omit_status = (opcode == wire::QueryCmdE1);
    const uint16_t inner_len = static_cast<uint16_t>((omit_status ? 1u : 2u) + data.size());
    std::vector<uint8_t> out;
    out.reserve(9u + inner_len);
    out.insert(out.end(), wire::kStartSentinel.begin(), wire::kStartSentinel.end());
    out.push_back(flags);
    out.push_back(opcode);
    out.push_back(static_cast<uint8_t>((inner_len >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(inner_len & 0xFFu));
    if (!omit_status) {
        out.push_back(status);
    }
    out.push_back(sequence);
    out.insert(out.end(), data.begin(), data.end());
    out.insert(out.end(), wire::kEndSentinel.begin(), wire::kEndSentinel.end());
    return out;
}

std::vector<uint8_t> encode_unsolicited_event(
    uint8_t sequence,
    uint8_t event_ordinal,
    uint8_t value) {
    const std::array<uint8_t, 3> tuple = {0x02u, event_ordinal, value};
    return encode_request_frame(wire::DeviceEvent, sequence, tuple);
}

Result<OpenHaylouFrame> decode_frame(std::span<const uint8_t> raw) {
    if (raw.size() < 11u) {
        return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Haylou frame shorter than minimum 11 bytes");
    }
    if (!std::equal(wire::kStartSentinel.begin(), wire::kStartSentinel.end(), raw.begin())) {
        return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Missing AA BB CC start sentinel");
    }
    if (!std::equal(wire::kEndSentinel.begin(), wire::kEndSentinel.end(), raw.end() - 3)) {
        return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Missing DD EE FF end sentinel");
    }

    const uint8_t flags = raw[3];
    const uint8_t opcode = raw[4];
    const uint16_t inner_len = static_cast<uint16_t>((static_cast<uint16_t>(raw[5]) << 8u) | raw[6]);
    if (static_cast<size_t>(inner_len) + 10u != raw.size()) {
        return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Haylou frame inner_length mismatch");
    }
    if (inner_len == 0) {
        return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Haylou frame inner_length cannot be 0");
    }

    OpenHaylouFrame frame{};
    frame.flags = flags;
    frame.opcode = opcode;

    const bool is_resp = (flags & 0x40u) == 0;
    if (is_resp && opcode != wire::QueryCmdE1) {
        if (inner_len < 2u) {
            return Result<OpenHaylouFrame>::failure(ErrorCode::ProtocolError, "Response frame missing status/sequence");
        }
        frame.status = raw[7];
        frame.sequence = raw[8];
        frame.payload.assign(raw.begin() + 9, raw.end() - 3);
    } else {
        frame.status = 0;
        frame.sequence = raw[7];
        frame.payload.assign(raw.begin() + 8, raw.end() - 3);
    }
    return Result<OpenHaylouFrame>::success(std::move(frame));
}

void OpenHaylouStreamFramer::push_bytes(std::span<const uint8_t> chunk) {
    buffer_.insert(buffer_.end(), chunk.begin(), chunk.end());
}

std::optional<OpenHaylouFrame> OpenHaylouStreamFramer::pop_frame() {
    while (buffer_.size() >= 3u) {
        auto it = std::search(
            buffer_.begin(), buffer_.end(),
            wire::kStartSentinel.begin(), wire::kStartSentinel.end());
        if (it == buffer_.end()) {
            // Retain up to 2 trailing bytes in case AA or AA BB sits at chunk boundary
            const size_t keep = std::min<size_t>(2u, buffer_.size());
            buffer_.erase(buffer_.begin(), buffer_.end() - static_cast<std::ptrdiff_t>(keep));
            return std::nullopt;
        }
        if (it != buffer_.begin()) {
            buffer_.erase(buffer_.begin(), it);
        }
        if (buffer_.size() < 7u) {
            return std::nullopt;
        }

        const uint16_t inner_len = static_cast<uint16_t>(
            (static_cast<uint16_t>(buffer_[5]) << 8u) | buffer_[6]);
        if (inner_len == 0 || inner_len > wire::kMaxInnerLength) {
            // Invalid length header after false AA BB CC; advance past sentinel and resync
            buffer_.erase(buffer_.begin(), buffer_.begin() + 3);
            continue;
        }

        const size_t total_len = 10u + static_cast<size_t>(inner_len);
        if (buffer_.size() < total_len) {
            return std::nullopt;
        }

        if (buffer_[total_len - 3] != 0xDDu ||
            buffer_[total_len - 2] != 0xEEu ||
            buffer_[total_len - 1] != 0xFFu) {
            // Corrupted frame or false start sentinel; step forward and resync
            buffer_.erase(buffer_.begin(), buffer_.begin() + 3);
            continue;
        }

        auto decoded = decode_frame(std::span<const uint8_t>(buffer_.data(), total_len));
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total_len));
        if (decoded.ok()) {
            return std::move(*decoded.value);
        }
    }
    return std::nullopt;
}

namespace commands {

namespace {

std::array<uint8_t, 4> be32(uint32_t v) noexcept {
    return {
        static_cast<uint8_t>((v >> 24u) & 0xFFu),
        static_cast<uint8_t>((v >> 16u) & 0xFFu),
        static_cast<uint8_t>((v >> 8u) & 0xFFu),
        static_cast<uint8_t>(v & 0xFFu),
    };
}

} // namespace

std::vector<uint8_t> build_get_device_info(uint8_t seq, uint32_t attr_mask) {
    const auto mask = be32(attr_mask);
    return encode_request_frame(wire::GetDeviceInfo, seq, mask);
}

std::vector<uint8_t> build_get_run_info(uint8_t seq, uint32_t run_mask) {
    const auto mask = be32(run_mask);
    return encode_request_frame(wire::GetRunInfo, seq, mask);
}

std::vector<uint8_t> build_set_device_info(uint8_t seq, uint8_t set_attr_id, uint8_t value) {
    const std::array<uint8_t, 3> rec = {0x02u, set_attr_id, value};
    return encode_request_frame(wire::SetDeviceInfo, seq, rec);
}

std::vector<uint8_t> build_read_config(uint8_t seq, uint16_t config_id) {
    const std::array<uint8_t, 2> cfg = {
        static_cast<uint8_t>((config_id >> 8u) & 0xFFu),
        static_cast<uint8_t>(config_id & 0xFFu),
    };
    return encode_request_frame(wire::ReadDeviceConfig, seq, cfg);
}

std::vector<uint8_t> build_write_config(uint8_t seq, uint16_t config_id, std::span<const uint8_t> data) {
    std::vector<uint8_t> rec;
    rec.reserve(3u + data.size());
    rec.push_back(static_cast<uint8_t>(2u + data.size()));
    rec.push_back(static_cast<uint8_t>((config_id >> 8u) & 0xFFu));
    rec.push_back(static_cast<uint8_t>(config_id & 0xFFu));
    rec.insert(rec.end(), data.begin(), data.end());
    return encode_request_frame(wire::WriteDeviceConfig, seq, rec);
}

std::vector<uint8_t> build_set_anc_mode(uint8_t seq, AncMode mode) {
    return build_set_device_info(seq, wire::SetAttrAncMode, static_cast<uint8_t>(mode));
}

std::vector<uint8_t> build_read_anc_depth(uint8_t seq) {
    return build_read_config(seq, wire::ConfigAncDepthLevel);
}

std::vector<uint8_t> build_set_anc_depth(uint8_t seq, AncDepthLevel level) {
    const std::array<uint8_t, 2> body = {0x01u, static_cast<uint8_t>(level)};
    return build_write_config(seq, wire::ConfigAncDepthLevel, body);
}

std::vector<uint8_t> build_set_wind_noise(uint8_t seq, bool enabled) {
    return build_set_device_info(seq, wire::SetAttrWindNoise, enabled ? 0x01u : 0x00u);
}

std::vector<uint8_t> build_read_eq_preset(uint8_t seq) {
    return build_read_config(seq, wire::ConfigEqMode);
}

std::vector<uint8_t> build_set_eq_preset(uint8_t seq, EqPreset preset) {
    const std::array<uint8_t, 1> body = {static_cast<uint8_t>(preset)};
    return build_write_config(seq, wire::ConfigEqMode, body);
}

Result<std::string> serialize_custom_eq_csv(const CustomEqConfig& eq) {
    // CRITICAL S40 v1.0.3.0 firmware compatibility (docs/PROTOCOL.md §Custom EQ):
    // Firmware skips exact 0x10 bytes (2B N_be16 + 1B 0x01 + 13B prefix) and parses every 4th
    // comma token via base-10 strtol into int8_t. The first 13 bytes of R MUST be "0.0,0.0,10,1,"!
    std::string record = "0.0,0.0,10,";
    for (size_t i = 0; i < eq.bands.size(); ++i) {
        const auto& b = eq.bands[i];
        const int type_id = (i == 0) ? 1 : static_cast<int>(b.type); // Band 0 type=1 keeps exact 13-byte prefix
        const long total_int_db = std::lround(b.gain_db) + static_cast<long>(eq.preamp_offset_db);
        const long clamped_db = std::clamp<long>(total_int_db, -128L, 127L);
        char seg[64]{};
        std::snprintf(seg, sizeof(seg), "%d,%ld.0,%u,%.1f,",
                      type_id,
                      clamped_db,
                      static_cast<unsigned>(b.frequency_hz),
                      static_cast<double>(b.q));
        record += seg;
    }

    std::string full = record + "\n" + record;
    // Avoid colliding with hardcoded Sound Market lengths {174, 219, 242, 279}
    while (full.size() == 174u || full.size() == 219u || full.size() == 242u || full.size() == 279u) {
        full.push_back('\n');
    }
    if (full.size() >= 497u) {
        return Result<std::string>::failure(
            ErrorCode::InvalidArgument,
            "Serialized Custom EQ CSV exceeds S40 496-byte limit");
    }
    return Result<std::string>::success(std::move(full));
}

Result<CustomEqConfig> parse_custom_eq_csv(std::string_view csv) {
    if (csv.empty()) {
        return Result<CustomEqConfig>::failure(ErrorCode::InvalidArgument, "Empty EQ CSV");
    }
    const size_t nl = csv.find('\n');
    const std::string_view first_line = (nl == std::string_view::npos) ? csv : csv.substr(0, nl);

    std::vector<std::string> tokens;
    size_t start = 0;
    while (start <= first_line.size()) {
        const size_t comma = first_line.find(',', start);
        if (comma == std::string_view::npos) {
            if (start < first_line.size()) {
                tokens.emplace_back(first_line.substr(start));
            }
            break;
        }
        tokens.emplace_back(first_line.substr(start, comma - start));
        start = comma + 1;
    }

    if (tokens.size() < 3 + 10 * 4) {
        return Result<CustomEqConfig>::failure(
            ErrorCode::InvalidArgument,
            "EQ CSV does not contain 10 4-tuple bands");
    }

    CustomEqConfig cfg = CustomEqConfig::neutral_s40();
    cfg.left_gain_db = std::strtof(tokens[0].c_str(), nullptr);
    cfg.right_gain_db = std::strtof(tokens[1].c_str(), nullptr);
    const int count = std::atoi(tokens[2].c_str());
    if (count != 10) {
        return Result<CustomEqConfig>::failure(ErrorCode::InvalidArgument, "Expected 10 EQ bands");
    }
    for (size_t i = 0; i < 10; ++i) {
        const size_t base = 3 + i * 4;
        const int t = std::clamp(std::atoi(tokens[base + 0].c_str()), 0, 4);
        cfg.bands[i].type = static_cast<EqFilterType>(t);
        cfg.bands[i].gain_db = std::strtof(tokens[base + 1].c_str(), nullptr);
        cfg.bands[i].frequency_hz = static_cast<uint16_t>(std::strtoul(tokens[base + 2].c_str(), nullptr, 10));
        cfg.bands[i].q = std::strtof(tokens[base + 3].c_str(), nullptr);
    }
    return Result<CustomEqConfig>::success(std::move(cfg));
}

Result<std::vector<uint8_t>> build_send_file(uint8_t seq, std::span<const uint8_t> file_bytes, uint8_t selector) {
    if (file_bytes.empty() || file_bytes.size() + 4u > wire::kMaxInnerLength) {
        return Result<std::vector<uint8_t>>::failure(
            ErrorCode::InvalidArgument,
            "Opcode 0x12 file payload must be between 1 and 508 bytes");
    }
    const uint16_t n = static_cast<uint16_t>(file_bytes.size());
    std::vector<uint8_t> payload;
    payload.reserve(3u + file_bytes.size());
    payload.push_back(static_cast<uint8_t>((n >> 8u) & 0xFFu));
    payload.push_back(static_cast<uint8_t>(n & 0xFFu));
    payload.push_back(selector);
    payload.insert(payload.end(), file_bytes.begin(), file_bytes.end());
    return Result<std::vector<uint8_t>>::success(encode_request_frame(wire::SendFile, seq, payload));
}

Result<std::vector<uint8_t>> build_send_custom_eq(uint8_t seq, const CustomEqConfig& eq) {
    auto csv = serialize_custom_eq_csv(eq);
    if (!csv.ok()) {
        return Result<std::vector<uint8_t>>::failure(csv.error.code, csv.error.message);
    }
    const std::span<const uint8_t> bytes(
        reinterpret_cast<const uint8_t*>(csv.value->data()),
        csv.value->size());
    return build_send_file(seq, bytes, 0x01u);
}

std::vector<uint8_t> build_send_sound_market_preset(uint8_t seq, SoundMarketPreset preset) {
    size_t target_len = 219u;
    switch (preset) {
        case SoundMarketPreset::MarketMode6: target_len = 219u; break;
        case SoundMarketPreset::MarketMode7: target_len = 242u; break;
        case SoundMarketPreset::MarketMode8: target_len = 279u; break;
        case SoundMarketPreset::MarketMode9: target_len = 174u; break;
        case SoundMarketPreset::None: target_len = 219u; break;
    }
    std::vector<uint8_t> body(target_len, static_cast<uint8_t>('0'));
    auto built = build_send_file(seq, body, 0x01u);
    return built.ok() ? std::move(*built.value) : std::vector<uint8_t>{};
}

std::vector<uint8_t> build_set_ldac(uint8_t seq, bool enabled) {
    return build_set_device_info(seq, wire::SetAttrLdac, enabled ? 0x01u : 0x00u);
}

std::vector<uint8_t> build_set_game_mode(uint8_t seq, bool enabled) {
    return build_set_device_info(seq, wire::SetAttrGameMode, enabled ? 0x01u : 0x00u);
}

std::vector<uint8_t> build_set_spatial_mode(uint8_t seq, SpatialAudioMode mode) {
    return build_set_device_info(seq, wire::SetAttrSpatialMode, static_cast<uint8_t>(mode));
}

std::vector<uint8_t> build_set_spatial_scene(uint8_t seq, SpatialAudioScene scene) {
    return build_set_device_info(seq, wire::SetAttrSpatialScene, static_cast<uint8_t>(scene));
}

std::vector<uint8_t> build_set_multipoint(uint8_t seq, bool enabled) {
    return build_set_device_info(seq, wire::SetAttrMultipoint, enabled ? 0x01u : 0x00u);
}

std::vector<uint8_t> build_read_connected_peers(uint8_t seq) {
    return build_get_run_info(seq, wire::RunMaskConnectedPeers);
}

Result<std::vector<uint8_t>> build_set_bluetooth_name(uint8_t seq, std::string_view utf8_name) {
    if (utf8_name.empty()) {
        return Result<std::vector<uint8_t>>::failure(ErrorCode::InvalidArgument, "Bluetooth name cannot be empty");
    }
    const size_t clamped_len = std::min<size_t>(utf8_name.size(), 31u); // Firmware truncates at 31 chars in VM 0x65
    const std::span<const uint8_t> name_bytes(
        reinterpret_cast<const uint8_t*>(utf8_name.data()),
        clamped_len);
    return Result<std::vector<uint8_t>>::success(
        build_write_config(seq, wire::ConfigBluetoothName, name_bytes));
}

std::vector<uint8_t> build_find_device(uint8_t seq, bool ring) {
    const std::array<uint8_t, 1> body = {static_cast<uint8_t>(ring ? 0x01u : 0x00u)};
    return build_write_config(seq, wire::ConfigFindHeadset, body);
}

std::vector<uint8_t> build_factory_reset(uint8_t seq) {
    return encode_request_frame(wire::FactoryReset, seq, {});
}

std::vector<uint8_t> build_set_auto_off_timer(uint8_t seq, uint16_t minutes) {
    const std::array<uint8_t, 2> body = {
        static_cast<uint8_t>((minutes >> 8u) & 0xFFu),
        static_cast<uint8_t>(minutes & 0xFFu),
    };
    return build_write_config(seq, wire::ConfigAutoOffTimer, body);
}

std::vector<uint8_t> build_set_wear_detection(uint8_t seq, bool enabled) {
    const std::array<uint8_t, 1> body = {static_cast<uint8_t>(enabled ? 0x01u : 0x00u)};
    return build_write_config(seq, wire::ConfigWearDetection, body);
}

std::vector<uint8_t> build_get_touch_gestures(uint8_t seq) {
    return build_read_config(seq, wire::ConfigTouchGestureTable);
}

std::vector<uint8_t> build_set_touch_gesture(
    uint8_t seq,
    TouchGestureTrigger trigger,
    TouchGestureAction left_action,
    TouchGestureAction right_action) {
    const std::array<uint8_t, 3> body = {
        static_cast<uint8_t>(trigger),
        static_cast<uint8_t>(left_action),
        static_cast<uint8_t>(right_action),
    };
    return build_write_config(seq, wire::ConfigTouchGestureTable, body);
}

std::vector<uint8_t> build_get_touch_sleep_mode(uint8_t seq) {
    return build_read_config(seq, wire::ConfigDeviceSleepMode);
}

std::vector<uint8_t> build_set_touch_sleep_mode(uint8_t seq, bool enabled) {
    const std::array<uint8_t, 1> body = {static_cast<uint8_t>(enabled ? 0x01u : 0x00u)};
    return build_write_config(seq, wire::ConfigDeviceSleepMode, body);
}

} // namespace commands

namespace {

std::optional<uint8_t> decode_battery_byte(uint8_t raw) noexcept {
    if (raw == 0x00u || raw == 0xFFu) {
        return std::nullopt;
    }
    return std::min<uint8_t>(raw, 100u);
}

void decode_version_tuple(std::span<const uint8_t> val, DeviceState& state) {
    if (val.empty()) {
        return;
    }
    // S40 v1.0.3.0 returns 6 bytes: 10 10 30 00 00 00 -> hw "1.0", fw "1.0.3.0"
    char hw[16]{};
    std::snprintf(hw, sizeof(hw), "%u.%u",
                  static_cast<unsigned>((val[0] >> 4u) & 0x0Fu),
                  static_cast<unsigned>(val[0] & 0x0Fu));
    state.hardware_version = hw;

    if (val.size() >= 3u) {
        char fw[32]{};
        std::snprintf(fw, sizeof(fw), "%u.%u.%u.%u",
                      static_cast<unsigned>((val[1] >> 4u) & 0x0Fu),
                      static_cast<unsigned>(val[1] & 0x0Fu),
                      static_cast<unsigned>((val[2] >> 4u) & 0x0Fu),
                      static_cast<unsigned>(val[2] & 0x0Fu));
        state.firmware_version = fw;
    }
}

EqPreset map_firmware_eq_index(uint8_t idx) noexcept {
    switch (idx) {
        case 0: return EqPreset::Default;
        case 1: return EqPreset::Subwoofer;
        case 2: return EqPreset::Rock;
        case 3: return EqPreset::Soft;
        case 4: return EqPreset::Classical;
        case 5: return EqPreset::Custom;
        default: return static_cast<EqPreset>(idx);
    }
}

} // namespace

Result<bool> apply_inbound_frame_to_state(const OpenHaylouFrame& frame, DeviceState& state) {
    if (frame.kind() == PacketKind::Response && frame.status != 0) {
        return Result<bool>::failure(
            ErrorCode::DeviceRejected,
            "Device returned non-zero status in response",
            frame.status);
    }

    const auto& p = frame.payload;
    bool changed = false;

    if (frame.kind() == PacketKind::UnsolicitedEvent && frame.opcode == wire::DeviceEvent) {
        size_t pos = 0;
        while (pos + 2u <= p.size()) {
            const uint8_t tlen = p[pos];
            if (tlen < 2u || pos + 1u + tlen > p.size()) {
                break;
            }
            const uint8_t ord = p[pos + 1];
            const uint8_t val = p[pos + 2];
            switch (ord) {
                case wire::EventOrdAncMode:
                    state.anc_mode = static_cast<AncMode>(val);
                    changed = true;
                    break;
                case wire::EventOrdGameMode:
                    state.game_mode_enabled = (val != 0);
                    changed = true;
                    break;
                case wire::EventOrdLdac:
                    state.ldac_enabled = (val != 0);
                    changed = true;
                    break;
                case wire::EventOrdMultipoint:
                    state.multipoint_enabled = (val != 0);
                    changed = true;
                    break;
                case wire::EventOrdSpatialMode:
                    state.spatial_mode = static_cast<SpatialAudioMode>(std::min<uint8_t>(val, 2u));
                    changed = true;
                    break;
                default:
                    break;
            }
            pos += 1u + tlen;
        }
        return Result<bool>::success(changed);
    }

    if (frame.opcode == wire::GetDeviceInfo) {
        size_t pos = 0;
        while (pos + 2u <= p.size()) {
            const uint8_t tlen = p[pos];
            if (tlen == 0 || pos + 1u + tlen > p.size()) {
                break;
            }
            const uint8_t ord = p[pos + 1];
            const std::span<const uint8_t> val(p.data() + pos + 2, tlen - 1u);
            switch (ord) {
                case wire::InfoOrdName: {
                    std::string name(reinterpret_cast<const char*>(val.data()), val.size());
                    const auto nul = name.find('\0');
                    if (nul != std::string::npos) {
                        name.resize(nul);
                    }
                    state.bluetooth_name = std::move(name);
                    changed = true;
                    break;
                }
                case wire::InfoOrdVersion:
                    decode_version_tuple(val, state);
                    changed = true;
                    break;
                case wire::InfoOrdSingleBattery:
                    if (!val.empty()) {
                        state.battery.single_percent = decode_battery_byte(val[0]);
                        changed = true;
                    }
                    break;
                case wire::InfoOrdCommProtocolVer:
                    if (!val.empty()) {
                        state.comm_protocol_version = val[0];
                        changed = true;
                    }
                    break;
                case wire::InfoOrdMultiBattery:
                    if (val.size() >= 2u) {
                        state.battery.left_percent = decode_battery_byte(val[0]);
                        state.battery.right_percent = decode_battery_byte(val[1]);
                        if (val.size() >= 3u) {
                            state.battery.case_percent = decode_battery_byte(val[2]);
                        }
                        changed = true;
                    }
                    break;
                default:
                    break;
            }
            pos += 1u + tlen;
        }
        return Result<bool>::success(changed);
    }

    if (frame.opcode == wire::GetRunInfo) {
        size_t pos = 0;
        while (pos + 2u <= p.size()) {
            const uint8_t tlen = p[pos];
            if (tlen == 0 || pos + 1u + tlen > p.size()) {
                break;
            }
            const uint8_t ord = p[pos + 1];
            const std::span<const uint8_t> val(p.data() + pos + 2, tlen - 1u);
            switch (ord) {
                case wire::RunOrdConnectedPeers: {
                    state.connected_peers.clear();
                    if (!val.empty()) {
                        const uint8_t count = std::min<uint8_t>(val[0], 2u);
                        size_t off = 1u;
                        for (uint8_t i = 0; i < count && off + 7u <= val.size(); ++i) {
                            ConnectedPeer peer{};
                            std::memcpy(peer.raw_mac.data(), val.data() + off, 6u);
                            peer.redacted_address = std::string(kRedactedMacPlaceholder);
                            const uint8_t nlen = val[off + 6u];
                            off += 7u;
                            if (off + nlen <= val.size()) {
                                peer.name.assign(reinterpret_cast<const char*>(val.data() + off), nlen);
                                off += nlen;
                            }
                            state.connected_peers.push_back(std::move(peer));
                        }
                    }
                    changed = true;
                    break;
                }
                case wire::RunOrdAncMode:
                    if (!val.empty()) {
                        state.anc_mode = static_cast<AncMode>(val[0]);
                        changed = true;
                    }
                    break;
                case wire::RunOrdGameMode:
                    if (!val.empty()) {
                        state.game_mode_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::RunOrdEqPreset:
                    if (!val.empty()) {
                        state.eq_preset = map_firmware_eq_index(val[0]);
                        changed = true;
                    }
                    break;
                case wire::RunOrdMultipointAlt:
                case wire::RunOrdMultipoint:
                    if (!val.empty()) {
                        state.multipoint_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::RunOrdLdac:
                    if (!val.empty()) {
                        state.ldac_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::RunOrdSpatialMode:
                    if (!val.empty()) {
                        state.spatial_mode = static_cast<SpatialAudioMode>(val[0]);
                        changed = true;
                    }
                    break;
                case wire::RunOrdSpatialScene:
                    if (!val.empty()) {
                        state.spatial_scene = static_cast<SpatialAudioScene>(val[0]);
                        changed = true;
                    }
                    break;
                case wire::RunOrdWindNoise:
                    if (!val.empty()) {
                        state.wind_noise_reduction = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::RunOrdWearStatus:
                    if (!val.empty()) {
                        state.wearing_active = (val[0] != 0);
                        changed = true;
                    }
                    break;
                default:
                    break;
            }
            pos += 1u + tlen;
        }
        return Result<bool>::success(changed);
    }

    if (frame.opcode == wire::ReadDeviceConfig) {
        size_t pos = 0;
        while (pos + 3u <= p.size()) {
            const uint8_t rlen = p[pos];
            if (rlen < 2u || pos + 1u + rlen > p.size()) {
                break;
            }
            const uint16_t cfg_id = static_cast<uint16_t>(
                (static_cast<uint16_t>(p[pos + 1]) << 8u) | p[pos + 2]);
            const std::span<const uint8_t> val(p.data() + pos + 3, rlen - 2u);
            switch (cfg_id) {
                case wire::ConfigTouchGestureTable:
                    if (val.size() >= 3u && (val.size() % 3u) == 0u) {
                        auto upsert = [&](bool right_side, TouchGestureTrigger trig, TouchGestureAction act) {
                            auto it = std::find_if(state.gestures.begin(), state.gestures.end(), [&](const auto& g) {
                                return g.right_side == right_side && g.trigger == trig;
                            });
                            if (it != state.gestures.end()) {
                                it->action = act;
                            } else {
                                state.gestures.push_back(TouchGestureMapping{right_side, trig, act});
                            }
                        };
                        for (size_t i = 0; i < val.size(); i += 3u) {
                            if (val[i] <= static_cast<uint8_t>(TouchGestureTrigger::LongPress)) {
                                const auto trig = static_cast<TouchGestureTrigger>(val[i]);
                                upsert(false, trig, static_cast<TouchGestureAction>(val[i + 1u]));
                                upsert(true, trig, static_cast<TouchGestureAction>(val[i + 2u]));
                                changed = true;
                            }
                        }
                    }
                    break;
                case wire::ConfigDeviceSleepMode:
                    if (!val.empty() && val[0] != 0xFFu) {
                        state.touch_sleep_mode_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::ConfigEqMode:
                    // Handles both APK 1-byte (03 00 07 mm) and S40 v1.0.3.0 2-byte (04 00 07 mm mm)
                    if (!val.empty()) {
                        state.eq_preset = static_cast<EqPreset>(val[0]);
                        changed = true;
                    }
                    break;
                case wire::ConfigBluetoothName: {
                    std::string name(reinterpret_cast<const char*>(val.data()), val.size());
                    const auto nul = name.find('\0');
                    if (nul != std::string::npos) {
                        name.resize(nul);
                    }
                    state.bluetooth_name = std::move(name);
                    changed = true;
                    break;
                }
                case wire::ConfigAncDepthLevel:
                    // S40 returns 04 00 0B 01 vv
                    if (val.size() >= 2u) {
                        state.anc_depth = static_cast<AncDepthLevel>(val[1]);
                        changed = true;
                    } else if (val.size() == 1u) {
                        state.anc_depth = static_cast<AncDepthLevel>(val[0]);
                        changed = true;
                    }
                    break;
                case wire::ConfigMultipoint:
                    if (!val.empty()) {
                        state.multipoint_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::ConfigLdac:
                    if (!val.empty()) {
                        state.ldac_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::ConfigWindNoise:
                    if (!val.empty()) {
                        state.wind_noise_reduction = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::ConfigWearDetection:
                    if (!val.empty() && val[0] != 0xFFu) {
                        state.wear_detection_enabled = (val[0] != 0);
                        changed = true;
                    }
                    break;
                case wire::ConfigAutoOffTimer:
                    if (val.size() >= 2u) {
                        state.auto_off_minutes = static_cast<uint16_t>(
                            (static_cast<uint16_t>(val[0]) << 8u) | val[1]);
                        changed = true;
                    }
                    break;
                default:
                    break;
            }
            pos += 1u + rlen;
        }
        return Result<bool>::success(changed);
    }

    return Result<bool>::success(false);
}

} // namespace phon
