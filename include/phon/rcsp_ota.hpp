/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/types.hpp"
#include "phon/ufw.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace phon {

namespace rcsp {

inline constexpr std::array<uint8_t, 3> kMagic = {0xFE, 0xDC, 0xBA};
inline constexpr uint8_t kEndByte = 0xEF;

// Reset frame sent before RcspAuth: FE DC BA C0 06 00 02 00 01 EF
inline constexpr std::array<uint8_t, 10> kAuthResetFrame = {
    0xFE, 0xDC, 0xBA, 0xC0, 0x06, 0x00, 0x02, 0x00, 0x01, 0xEF
};

// Shared JieLi SDK default 16-byte link_key (libjl_ota_auth.so .data 0xb150 & S40 app.bin 0x040cd068)
inline constexpr std::array<uint8_t, 16> kDefaultJieliLinkKey = {
    0x06, 0x77, 0x5F, 0x87, 0x91, 0x8D, 0xD4, 0x23,
    0x00, 0x5D, 0xF1, 0xD8, 0xCF, 0x0C, 0x14, 0x2B
};

// Hardcoded 6-byte E1test salt M[0..5] verified in BOTH libjl_ota_auth.so (.data 0xb160) & S40 app.bin (0x040ccfd9 -> 0x0010ea89)
inline constexpr std::array<uint8_t, 6> kDefaultJieliAuthSalt = {
    0x11, 0x22, 0x33, 0x33, 0x22, 0x11
};

enum Opcode : uint8_t {
    CustomExtra = 0x01,
    GetTargetInfo = 0x03,
    SwitchDeviceMode = 0x06,
    SettingsMtu = 0xD1,
    ReadUpdateFileFlag = 0xE1,
    InquireDeviceCanOta = 0xE2,
    EnterUpdateMode = 0xE3,
    ExitUpdateMode = 0xE4,
    PullFirmwareBlock = 0xE5,
    QueryUpdateResult = 0xE6,
    RebootDevice = 0xE7,
    NotifyUpdateContentSize = 0xE8,
};

struct Frame {
    uint8_t flags = 0; // bit7: command(1)/response(0), bit6: response required
    uint8_t opcode = 0;
    uint8_t status = 0; // Valid when (flags & 0x80) == 0
    uint8_t sequence = 0;
    std::vector<uint8_t> params;

    [[nodiscard]] bool is_command() const noexcept { return (flags & 0x80u) != 0; }
    [[nodiscard]] bool needs_response() const noexcept { return (flags & 0x40u) != 0; }
};

[[nodiscard]] std::vector<uint8_t> encode_command(
    uint8_t opcode,
    uint8_t sequence,
    std::span<const uint8_t> params = {},
    bool require_response = true);

[[nodiscard]] std::vector<uint8_t> encode_response(
    uint8_t opcode,
    uint8_t status,
    uint8_t sequence,
    std::span<const uint8_t> params = {});

[[nodiscard]] Result<Frame> decode_frame(std::span<const uint8_t> raw);

// Two-pass SAFER+-128 (Ar / Ar') E1test transform verified bit-for-bit against libjl_ota_auth.so & S40 app.bin
[[nodiscard]] std::array<uint8_t, 16> compute_e1test(
    std::span<const uint8_t, 6> bt_mac,
    std::span<const uint8_t, 16> challenge,
    std::span<const uint8_t, 16> link_key = kDefaultJieliLinkKey) noexcept;

enum class InboundPacketType : uint8_t {
    RcspFrame = 0,
    AuthPacket = 1,
};

struct InboundPacket {
    InboundPacketType type = InboundPacketType::RcspFrame;
    std::optional<Frame> frame;
    std::vector<uint8_t> auth_bytes;
};

// Reassembles interleaved/chunked RCSP frames (FE DC BA ... EF) and raw RcspAuth packets (00/01 + 16B, 02 "pass")
class StreamParser {
public:
    void reset() noexcept { buffer_.clear(); authenticated_ = false; }
    void set_authenticated(bool auth) noexcept { authenticated_ = auth; }
    void push_bytes(std::span<const uint8_t> chunk);
    [[nodiscard]] std::optional<InboundPacket> pop_packet();

private:
    std::vector<uint8_t> buffer_;
    bool authenticated_ = false;
};

} // namespace rcsp

enum class OtaPhase : uint8_t {
    Idle = 0,
    ValidatingUfw = 1,
    PrimingSppSlot = 2,
    Authenticating = 3,
    QueryingTargetInfo = 4,
    ReadingFileOffset = 5,
    InquiringCanUpdate = 6,
    EnteringUpdateMode = 7,
    TransferringBlocks = 8,
    VerifyingOnDevice = 9,
    Rebooting = 10,
    Succeeded = 11,
    Failed = 12,
    Cancelled = 13,
};

struct OtaProgress {
    OtaPhase phase = OtaPhase::Idle;
    uint32_t bytes_transferred = 0;
    uint32_t total_bytes = 0;
    float percent = 0.0f;
    uint8_t last_e6_result = 0;
    std::string message;
};

using OtaProgressCallback = std::function<void(const OtaProgress&)>;
using OtaTxCallback = std::function<Result<void>(std::span<const uint8_t>)>;

// Deterministic, transport-agnostic JieLi RCSP OTA state machine
class RcspOtaSession {
public:
    RcspOtaSession() = default;

    [[nodiscard]] Result<UfwVerificationReport> load_and_verify_ufw(
        std::span<const uint8_t> ufw_bytes,
        uint8_t current_battery_percent = 100,
        size_t connected_host_count = 1);

    // Retained as a source/ABI-compatible no-op: real JieLi SDK & S40 firmware always use kDefaultJieliAuthSalt
    // ({0x11, 0x22, 0x33, 0x33, 0x22, 0x11}) rather than BluetoothDevice MAC. Use set_auth_salt() only for custom silicon.
    void set_device_mac(std::span<const uint8_t, 6> /*mac*/) noexcept {}
    void set_auth_salt(std::span<const uint8_t, 6> salt) noexcept {
        auth_salt_ = {salt[0], salt[1], salt[2], salt[3], salt[4], salt[5]};
    }
    void set_tx_callback(OtaTxCallback cb) { tx_ = std::move(cb); }
    void set_progress_callback(OtaProgressCallback cb) { on_progress_ = std::move(cb); }

    inline static constexpr std::array<uint8_t, 16> kDefaultClientRandom = {
        0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87,
        0x98, 0xA9, 0xBA, 0xCB, 0xDC, 0xED, 0xFE, 0x0F
    };

    // Starts RCSP auth reset + step 1 challenge after caller has primed SPP 00001101 slot.
    // When defer_initial_challenge is true, begin_handshake sends ONLY kAuthResetFrame and
    // on_timer_tick() emits [0x00, rand_A[16]] after >= 80 ms so RFCOMM never coalesces them.
    [[nodiscard]] Result<void> begin_handshake(
        std::span<const uint8_t, 16> client_random = kDefaultClientRandom,
        bool defer_initial_challenge = false);

    // Feeds raw bytes received from SPP 00001101 transport and emits automatic protocol responses
    [[nodiscard]] Result<void> on_rx_bytes(std::span<const uint8_t> chunk);

    // Advances deterministic retry & timeout timers (call periodically, e.g. every 50 ms):
    // - Emits deferred [0x00, rand_A[16]] at >= 80 ms after kAuthResetFrame (RcspAuth OP_DELAY)
    // - Retries [0x00, rand_A[16]] up to 2x every 3000 ms (RcspAuth AUTH_RETRY_COUNT = 2, DELAY_AUTH_WAITING_TIME = 3000)
    // - Enforces 3000 ms auth step timeout, 3000 ms x 2 RCSP command retries, 20000 ms E5/E6 timeout, and 500 ms E7 reboot completion
    [[nodiscard]] Result<void> on_timer_tick(uint32_t elapsed_ms);

    // Notifies session that RCSP SPP/BLE stream closed (marks Succeeded if already in Rebooting phase after E6=0, else Failed)
    [[nodiscard]] Result<void> on_transport_closed(std::string_view reason = "RCSP stream closed");

    [[nodiscard]] Result<void> request_cancel();

    [[nodiscard]] const OtaProgress& progress() const noexcept { return progress_; }
    [[nodiscard]] OtaPhase phase() const noexcept { return progress_.phase; }
    [[nodiscard]] uint32_t e5_blocks_served() const noexcept { return e5_blocks_served_; }
    [[nodiscard]] uint32_t last_e5_offset() const noexcept { return last_e5_offset_; }
    [[nodiscard]] bool is_terminal() const noexcept {
        return progress_.phase == OtaPhase::Succeeded ||
               progress_.phase == OtaPhase::Failed ||
               progress_.phase == OtaPhase::Cancelled;
    }

private:
    Result<void> send_raw(std::span<const uint8_t> bytes);
    Result<void> send_auth_step1();
    Result<void> send_rcsp_cmd(uint8_t opcode, std::span<const uint8_t> params = {});
    void update_progress(OtaPhase phase, std::string msg);
    Result<void> handle_auth_packet(std::span<const uint8_t> pkt);
    Result<void> handle_rcsp_frame(const rcsp::Frame& frame);

    std::vector<uint8_t> ufw_image_;
    UfwVerificationReport ufw_report_{};
    std::array<uint8_t, 6> auth_salt_ = rcsp::kDefaultJieliAuthSalt;
    std::array<uint8_t, 16> client_random_{};
    uint8_t seq_ = 0;
    uint32_t flag_offset_ = 0;
    uint16_t flag_len_ = 0;
    uint16_t device_receive_mtu_ = 530;
    bool double_backup_supported_ = true;

    bool auth_initial_challenge_pending_ = false;
    bool auth_step2_passed_ = false;
    uint32_t step_elapsed_ms_ = 0;
    uint8_t retry_count_ = 0;
    uint32_t e5_blocks_served_ = 0;
    uint32_t last_e5_offset_ = 0;
    std::vector<uint8_t> last_cmd_frame_;

    rcsp::StreamParser parser_;
    OtaProgress progress_{};
    OtaTxCallback tx_;
    OtaProgressCallback on_progress_;
};

} // namespace phon

#endif // __cplusplus
