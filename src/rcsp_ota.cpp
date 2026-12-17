/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/rcsp_ota.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

namespace phon {

namespace {

struct SaferTables {
    std::array<uint8_t, 256> exp45{};
    std::array<uint8_t, 256> log45{};
};

constexpr SaferTables make_safer_tables() noexcept {
    SaferTables t{};
    uint32_t val = 1u;
    for (size_t i = 0; i < 256u; ++i) {
        const uint8_t e = static_cast<uint8_t>(val & 0xFFu); // 256 mod 257 -> 0 at i = 128
        t.exp45[i] = e;
        val = (val * 45u) % 257u;
    }
    for (size_t i = 0; i < 256u; ++i) {
        t.log45[t.exp45[i]] = static_cast<uint8_t>(i);
    }
    return t;
}

inline constexpr SaferTables kSaferTables = make_safer_tables();

// SAFER+-128 key schedule (libjl_ota_auth.so 0x1964 & S40 app.bin 0x04041136)
std::array<std::array<uint8_t, 16>, 17> safer_key_expand(std::span<const uint8_t, 16> key) noexcept {
    std::array<std::array<uint8_t, 16>, 17> ks{};
    std::copy(key.begin(), key.end(), ks[0].begin());

    std::array<uint8_t, 17> ring{};
    uint8_t parity = 0;
    for (size_t i = 0; i < 16u; ++i) {
        ring[i] = key[i];
        parity ^= key[i];
    }
    ring[16] = parity;

    for (size_t p = 2u; p <= 17u; ++p) {
        for (size_t j = 0; j < 17u; ++j) {
            ring[j] = static_cast<uint8_t>((ring[j] << 3u) | (ring[j] >> 5u));
        }
        for (size_t i = 0; i < 16u; ++i) {
            const uint8_t idx = static_cast<uint8_t>((17u * p + i + 1u) & 0xFFu);
            const uint8_t bias = kSaferTables.exp45[kSaferTables.exp45[idx]];
            ks[p - 1u][i] = static_cast<uint8_t>(ring[(p - 1u + i) % 17u] + bias);
        }
    }
    return ks;
}

// SAFER+-128 8-round block function Ar (mode=0) / Ar' with round-2 input feed-forward (mode=1)
// Verified bit-for-bit against native ARM64 libjl_ota_auth.so (0x1a6c) & S40 app.bin (0x0404128a).
std::array<uint8_t, 16> safer_block(
    std::span<const uint8_t, 16> in,
    const std::array<std::array<uint8_t, 16>, 17>& ks,
    uint8_t mode) noexcept {
    static constexpr uint16_t kMask = 0x9999u;
    static constexpr std::array<uint8_t, 16> kArmeniaPerm = {
        8, 11, 12, 15, 2, 1, 6, 5, 10, 9, 14, 13, 0, 7, 4, 3
    };

    std::array<uint8_t, 16> x{};
    std::copy(in.begin(), in.end(), x.begin());

    for (size_t r = 0; r < 8u; ++r) {
        if (mode != 0u && r == 2u) {
            for (size_t i = 0; i < 16u; ++i) {
                if (((1u << i) & kMask) != 0u) {
                    x[i] ^= in[i];
                } else {
                    x[i] = static_cast<uint8_t>(x[i] + in[i]);
                }
            }
        }
        for (size_t i = 0; i < 16u; ++i) {
            if (((1u << i) & kMask) != 0u) {
                x[i] ^= ks[2u * r][i];
            } else {
                x[i] = static_cast<uint8_t>(x[i] + ks[2u * r][i]);
            }
        }
        for (size_t i = 0; i < 16u; ++i) {
            x[i] = (((1u << i) & kMask) != 0u) ? kSaferTables.exp45[x[i]] : kSaferTables.log45[x[i]];
        }
        for (size_t i = 0; i < 16u; ++i) {
            if (((1u << i) & kMask) != 0u) {
                x[i] = static_cast<uint8_t>(x[i] + ks[2u * r + 1u][i]);
            } else {
                x[i] ^= ks[2u * r + 1u][i];
            }
        }
        for (size_t layer = 0; layer < 4u; ++layer) {
            for (size_t j = 0; j < 16u; j += 2u) {
                const uint8_t a = x[j];
                const uint8_t b = x[j + 1u];
                x[j] = static_cast<uint8_t>(2u * a + b);
                x[j + 1u] = static_cast<uint8_t>(a + b);
            }
            if (layer < 3u) {
                std::array<uint8_t, 16> tmp{};
                for (size_t i = 0; i < 16u; ++i) {
                    tmp[i] = x[kArmeniaPerm[i]];
                }
                x = tmp;
            }
        }
    }

    for (size_t i = 0; i < 16u; ++i) {
        if (((1u << i) & kMask) != 0u) {
            x[i] ^= ks[16][i];
        } else {
            x[i] = static_cast<uint8_t>(x[i] + ks[16][i]);
        }
    }
    return x;
}

const char* ota_phase_name(OtaPhase phase) noexcept {
    switch (phase) {
        case OtaPhase::Idle: return "Idle";
        case OtaPhase::ValidatingUfw: return "ValidatingUfw";
        case OtaPhase::PrimingSppSlot: return "PrimingSppSlot";
        case OtaPhase::Authenticating: return "Authenticating";
        case OtaPhase::QueryingTargetInfo: return "QueryingTargetInfo";
        case OtaPhase::ReadingFileOffset: return "ReadingFileOffset";
        case OtaPhase::InquiringCanUpdate: return "InquiringCanUpdate";
        case OtaPhase::EnteringUpdateMode: return "EnteringUpdateMode";
        case OtaPhase::TransferringBlocks: return "TransferringBlocks";
        case OtaPhase::VerifyingOnDevice: return "VerifyingOnDevice";
        case OtaPhase::Rebooting: return "Rebooting";
        case OtaPhase::Succeeded: return "Succeeded";
        case OtaPhase::Failed: return "Failed";
        case OtaPhase::Cancelled: return "Cancelled";
    }
    return "Unknown";
}

// JieLi RcspOTA.convertCmdE2Error(int) result descriptions
const char* describe_e2_error(uint8_t code) noexcept {
    switch (code) {
        case 0x01u: return "device battery too low";
        case 0x02u: return "invalid firmware header/project info";
        case 0x03u: return "firmware version already up to date";
        case 0x04u: return "TWS earbuds disconnected";
        case 0x05u: return "earbuds not in charging case";
        case 0x06u: return "headphone game mode active";
        case 0x07u: return "multipoint dual-device connected";
        default: return "device refused OTA preconditions";
    }
}

// JieLi RCSP UPDATE_RESULT_* status codes returned by 0xE6 QueryUpdateResult
const char* describe_e6_error(uint8_t code) noexcept {
    switch (code) {
        case 0x80u: return "RESOURCE_DOWNLOAD_COMPLETE";
        case 0x81u: return "CRC_ERROR";
        case 0x82u: return "LOW_POWER";
        case 0x83u: return "DATA_ERROR";
        case 0x84u: return "FLASH_WRITE_ERROR";
        case 0x85u: return "SAME_FILE";
        case 0x86u: return "KEY_ERR";
        case 0x87u: return "HEAD_ERR";
        case 0x88u: return "NO_SPACE";
        case 0x89u: return "AUTH_FAIL";
        case 0x8Au: return "TWS_DISCONNECT";
        case 0x8Bu: return "NOT_SUPPORT";
        case 0x8Cu: return "TIMEOUT";
        case 0x8Du: return "FILE_ERR";
        case 0x8Eu: return "REMOTE_FILE_NOT_MATCH";
        case 0x8Fu: return "VERIFY_FAIL";
        default: return "UNKNOWN_ERROR";
    }
}

} // namespace

namespace rcsp {

std::vector<uint8_t> encode_command(
    uint8_t opcode,
    uint8_t sequence,
    std::span<const uint8_t> params,
    bool require_response) {
    const uint8_t flags = static_cast<uint8_t>(0x80u | (require_response ? 0x40u : 0x00u));
    const uint16_t body_len = static_cast<uint16_t>(1u + params.size());
    std::vector<uint8_t> out;
    out.reserve(8u + body_len);
    out.insert(out.end(), kMagic.begin(), kMagic.end());
    out.push_back(flags);
    out.push_back(opcode);
    out.push_back(static_cast<uint8_t>((body_len >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(body_len & 0xFFu));
    out.push_back(sequence);
    out.insert(out.end(), params.begin(), params.end());
    out.push_back(kEndByte);
    return out;
}

std::vector<uint8_t> encode_response(
    uint8_t opcode,
    uint8_t status,
    uint8_t sequence,
    std::span<const uint8_t> params) {
    const uint16_t body_len = static_cast<uint16_t>(2u + params.size());
    std::vector<uint8_t> out;
    out.reserve(8u + body_len);
    out.insert(out.end(), kMagic.begin(), kMagic.end());
    out.push_back(0x00u);
    out.push_back(opcode);
    out.push_back(static_cast<uint8_t>((body_len >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(body_len & 0xFFu));
    out.push_back(status);
    out.push_back(sequence);
    out.insert(out.end(), params.begin(), params.end());
    out.push_back(kEndByte);
    return out;
}

Result<Frame> decode_frame(std::span<const uint8_t> raw) {
    if (raw.size() < 9u) {
        return Result<Frame>::failure(ErrorCode::ProtocolError, "RCSP frame shorter than 9 bytes");
    }
    if (!std::equal(kMagic.begin(), kMagic.end(), raw.begin()) || raw.back() != kEndByte) {
        return Result<Frame>::failure(ErrorCode::ProtocolError, "Invalid RCSP FE DC BA ... EF delimiters");
    }
    const uint16_t len = static_cast<uint16_t>((static_cast<uint16_t>(raw[5]) << 8u) | raw[6]);
    if (static_cast<size_t>(len) + 8u != raw.size() || len == 0) {
        return Result<Frame>::failure(ErrorCode::ProtocolError, "RCSP frame length mismatch");
    }

    Frame f{};
    f.flags = raw[3];
    f.opcode = raw[4];
    if ((f.flags & 0x80u) != 0) {
        f.status = 0;
        f.sequence = raw[7];
        f.params.assign(raw.begin() + 8, raw.end() - 1);
    } else {
        if (len < 2u) {
            return Result<Frame>::failure(ErrorCode::ProtocolError, "RCSP response missing status/sequence");
        }
        f.status = raw[7];
        f.sequence = raw[8];
        f.params.assign(raw.begin() + 9, raw.end() - 1);
    }
    return Result<Frame>::success(std::move(f));
}

std::array<uint8_t, 16> compute_e1test(
    std::span<const uint8_t, 6> bt_mac,
    std::span<const uint8_t, 16> challenge,
    std::span<const uint8_t, 16> link_key) noexcept {
    // Pass 1: Bluetooth E1 SAFER+-128 Ar(challenge, link_key, mode=0)
    auto state = safer_block(challenge, safer_key_expand(link_key), 0u);

    // Mix: state[i] = ((challenge[i] ^ state[i]) + salt[i % 6]) & 0xFF
    for (size_t i = 0; i < 16u; ++i) {
        state[i] = static_cast<uint8_t>(((challenge[i] ^ state[i]) + bt_mac[i % 6u]) & 0xFFu);
    }

    // Derive K2 per libjl_ota_auth.so function_E1test (0x16c8..0x1784) & S40 app.bin (0x04041452)
    const std::array<uint8_t, 16> k2 = {
        static_cast<uint8_t>(link_key[0] - 0x17u),
        static_cast<uint8_t>(link_key[1] ^ 0xE5u),
        static_cast<uint8_t>(link_key[2] - 0x21u),
        static_cast<uint8_t>(link_key[3] ^ 0xC1u),
        static_cast<uint8_t>(link_key[4] - 0x4Du),
        static_cast<uint8_t>(link_key[5] ^ 0xA7u),
        static_cast<uint8_t>(link_key[6] - 0x6Bu),
        static_cast<uint8_t>(link_key[7] ^ 0x83u),
        static_cast<uint8_t>(link_key[8] ^ 0xE9u),
        static_cast<uint8_t>(link_key[9] - 0x1Bu),
        static_cast<uint8_t>(link_key[10] ^ 0xDFu),
        static_cast<uint8_t>(link_key[11] - 0x3Fu),
        static_cast<uint8_t>(link_key[12] ^ 0xB3u),
        static_cast<uint8_t>(link_key[13] - 0x59u),
        static_cast<uint8_t>(link_key[14] ^ 0x95u),
        static_cast<uint8_t>(link_key[15] - 0x7Du),
    };

    // Pass 2: Bluetooth E1 SAFER+-128 Ar'(state, k2, mode=1)
    return safer_block(state, safer_key_expand(k2), 1u);
}

void StreamParser::push_bytes(std::span<const uint8_t> chunk) {
    buffer_.insert(buffer_.end(), chunk.begin(), chunk.end());
}

std::optional<InboundPacket> StreamParser::pop_packet() {
    while (!buffer_.empty()) {
        // Check for RCSP frame FE DC BA ... EF
        if (buffer_.size() >= 3u &&
            buffer_[0] == 0xFEu && buffer_[1] == 0xDCu && buffer_[2] == 0xBAu) {
            if (buffer_.size() < 8u) {
                return std::nullopt;
            }
            const uint16_t len = static_cast<uint16_t>(
                (static_cast<uint16_t>(buffer_[5]) << 8u) | buffer_[6]);
            const size_t total = 8u + static_cast<size_t>(len);
            if (len == 0 || len > 2048u) {
                buffer_.erase(buffer_.begin(), buffer_.begin() + 3);
                continue;
            }
            if (buffer_.size() < total) {
                return std::nullopt;
            }
            if (buffer_[total - 1] != kEndByte) {
                buffer_.erase(buffer_.begin(), buffer_.begin() + 3);
                continue;
            }
            auto decoded = decode_frame(std::span<const uint8_t>(buffer_.data(), total));
            buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total));
            if (decoded.ok()) {
                return InboundPacket{InboundPacketType::RcspFrame, std::move(*decoded.value), {}};
            }
            continue;
        }

        // Check for raw RcspAuth packets when unauthenticated (or transitional)
        if (!authenticated_) {
            const uint8_t tag = buffer_[0];
            if (tag == 0x00u || tag == 0x01u) {
                if (buffer_.size() < 17u) {
                    return std::nullopt;
                }
                std::vector<uint8_t> auth(buffer_.begin(), buffer_.begin() + 17);
                buffer_.erase(buffer_.begin(), buffer_.begin() + 17);
                return InboundPacket{InboundPacketType::AuthPacket, std::nullopt, std::move(auth)};
            }
            if (tag == 0x02u) {
                if (buffer_.size() < 5u) {
                    return std::nullopt;
                }
                if (buffer_[1] == 'p' && buffer_[2] == 'a' && buffer_[3] == 's' && buffer_[4] == 's') {
                    std::vector<uint8_t> auth(buffer_.begin(), buffer_.begin() + 5);
                    buffer_.erase(buffer_.begin(), buffer_.begin() + 5);
                    return InboundPacket{InboundPacketType::AuthPacket, std::nullopt, std::move(auth)};
                }
            }
        }

        // Resync on unrecognized leading byte
        buffer_.erase(buffer_.begin());
    }
    return std::nullopt;
}

} // namespace rcsp

Result<UfwVerificationReport> RcspOtaSession::load_and_verify_ufw(
    std::span<const uint8_t> ufw_bytes,
    uint8_t current_battery_percent,
    size_t connected_host_count) {
    update_progress(OtaPhase::ValidatingUfw, "Validating JLUFW container and h1000 bank CRCs");

    if (current_battery_percent < 50u) {
        update_progress(OtaPhase::Failed, "Device battery below 50% safety gate");
        return Result<UfwVerificationReport>::failure(
            ErrorCode::OtaPreconditionFailed,
            "S40 OTA requires battery >= 50%");
    }
    if (connected_host_count > 1u) {
        update_progress(OtaPhase::Failed, "Multipoint dual-connection active; disconnect second host first");
        return Result<UfwVerificationReport>::failure(
            ErrorCode::OtaPreconditionFailed,
            "Disconnect second Bluetooth host before OTA (E2 SUB_ERR_DEVICE_IN_DOUBLE_CONNECTION)");
    }

    auto ver = UfwVerifier::verify_bytes(ufw_bytes);
    if (!ver.ok()) {
        update_progress(OtaPhase::Failed, "UFW validation failed: " + ver.error.message);
        return ver;
    }

    ufw_image_.assign(ufw_bytes.begin(), ufw_bytes.end());
    ufw_report_ = *ver.value;
    e5_blocks_served_ = 0;
    last_e5_offset_ = 0;
    progress_.bytes_transferred = 0;
    progress_.total_bytes = static_cast<uint32_t>(ufw_image_.size());
    progress_.percent = 0.0f;
    progress_.last_e6_result = 0;
    update_progress(OtaPhase::Idle, ufw_report_.summary);
    return ver;
}

Result<void> RcspOtaSession::send_raw(std::span<const uint8_t> bytes) {
    if (!tx_) {
        return Result<void>::failure(ErrorCode::TransportError, "OTA TX callback not configured");
    }
    return tx_(bytes);
}

Result<void> RcspOtaSession::send_auth_step1() {
    std::array<uint8_t, 17> step1{};
    step1[0] = 0x00u;
    std::copy(client_random_.begin(), client_random_.end(), step1.begin() + 1);
    return send_raw(step1);
}

Result<void> RcspOtaSession::send_rcsp_cmd(uint8_t opcode, std::span<const uint8_t> params) {
    const uint8_t s = seq_++;
    last_cmd_frame_ = rcsp::encode_command(opcode, s, params, true);
    step_elapsed_ms_ = 0;
    retry_count_ = 0;
    return send_raw(last_cmd_frame_);
}

void RcspOtaSession::update_progress(OtaPhase phase, std::string msg) {
    progress_.phase = phase;
    progress_.message = std::move(msg);
    if (on_progress_) {
        on_progress_(progress_);
    }
}

Result<void> RcspOtaSession::begin_handshake(
    std::span<const uint8_t, 16> client_random,
    bool defer_initial_challenge) {
    if (ufw_image_.empty() || !ufw_report_.valid) {
        return Result<void>::failure(ErrorCode::OtaPreconditionFailed, "Valid .ufw image must be loaded before OTA");
    }
    parser_.reset();
    seq_ = 0;
    device_receive_mtu_ = 530u;
    auth_step2_passed_ = false;
    step_elapsed_ms_ = 0;
    retry_count_ = 0;
    e5_blocks_served_ = 0;
    last_e5_offset_ = 0;
    progress_.bytes_transferred = 0;
    progress_.percent = 0.0f;
    progress_.last_e6_result = 0;
    last_cmd_frame_.clear();
    std::copy(client_random.begin(), client_random.end(), client_random_.begin());

    update_progress(OtaPhase::Authenticating, "Sending RCSP reset and RcspAuth challenge");

    // 1. Send literal reset bytes FE DC BA C0 06 00 02 00 01 EF
    if (auto r = send_raw(rcsp::kAuthResetFrame); !r.ok()) {
        update_progress(OtaPhase::Failed, r.error.message);
        return r;
    }

    // CRITICAL (STATIC_CONFIRMED in RcspAuth.java OP_DELAY=50ms & app.bin rcsp_rx_auth_gate @ 0x040418b6):
    // kAuthResetFrame (FE DC BA ...) and [0x00, rand_A[16]] MUST arrive in separate RFCOMM UIH packets!
    // If coalesced into one FE DC BA-prefixed buffer while unauthenticated, 0x040418b6 drops trailing [0x00, rand_A].
    if (defer_initial_challenge) {
        auth_initial_challenge_pending_ = true;
        return Result<void>::success();
    }

    auth_initial_challenge_pending_ = false;
    std::this_thread::sleep_for(std::chrono::milliseconds(80));

    // 2. Step 1 of RcspAuth: [0x00, rand_A[16]]
    if (auto r = send_auth_step1(); !r.ok()) {
        update_progress(OtaPhase::Failed, r.error.message);
        return r;
    }
    return Result<void>::success();
}

Result<void> RcspOtaSession::on_rx_bytes(std::span<const uint8_t> chunk) {
    parser_.push_bytes(chunk);
    while (auto pkt = parser_.pop_packet()) {
        if (pkt->type == rcsp::InboundPacketType::AuthPacket) {
            if (auto r = handle_auth_packet(pkt->auth_bytes); !r.ok()) {
                return r;
            }
        } else if (pkt->frame.has_value()) {
            if (auto r = handle_rcsp_frame(*pkt->frame); !r.ok()) {
                return r;
            }
        }
    }
    return Result<void>::success();
}

Result<void> RcspOtaSession::on_timer_tick(uint32_t elapsed_ms) {
    if (is_terminal() || progress_.phase == OtaPhase::Idle || progress_.phase == OtaPhase::ValidatingUfw) {
        return Result<void>::success();
    }

    step_elapsed_ms_ += elapsed_ms;

    if (progress_.phase == OtaPhase::Authenticating) {
        if (auth_initial_challenge_pending_) {
            if (step_elapsed_ms_ >= 80u) {
                auth_initial_challenge_pending_ = false;
                step_elapsed_ms_ = 0;
                retry_count_ = 0;
                if (auto r = send_auth_step1(); !r.ok()) {
                    update_progress(OtaPhase::Failed, r.error.message);
                    return r;
                }
            }
            return Result<void>::success();
        }

        // RcspAuth.java: DELAY_AUTH_WAITING_TIME = 3000 ms, AUTH_RETRY_COUNT = 2
        if (!auth_step2_passed_) {
            if (step_elapsed_ms_ >= 3000u) {
                step_elapsed_ms_ = 0;
                if (retry_count_ < 2u) {
                    ++retry_count_;
                    if (auto r = send_auth_step1(); !r.ok()) {
                        update_progress(OtaPhase::Failed, r.error.message);
                        return r;
                    }
                    return Result<void>::success();
                }
                // RcspOpImpl.java:251-255: on ERR_AUTH_DEVICE_TIMEOUT (40977) after 2 retries of initial [0x00, rand_A],
                // pass through to 0x03 GetTargetInfo (handles non-auth or already-authenticated RCSP links; genuinely
                // unresponsive links fail deterministically on 0x03 GetTargetInfo 3000 ms x 2 retries).
                auth_initial_challenge_pending_ = false;
                auth_step2_passed_ = true;
                parser_.set_authenticated(true);
                update_progress(
                    OtaPhase::QueryingTargetInfo,
                    "RcspAuth Step 1 unanswered (40977 pass-through); querying target info (0x03)");
                static constexpr std::array<uint8_t, 5> kTargetInfoMask = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u};
                return send_rcsp_cmd(rcsp::GetTargetInfo, kTargetInfoMask);
            }
            return Result<void>::success();
        }

        // Waiting for Step 4 ([0x00, rand_B]) or Step 5 ([0x02, "pass"]): MSG_AUTH_DEVICE_TIMEOUT = 3000 ms
        if (step_elapsed_ms_ >= 3000u) {
            update_progress(OtaPhase::Failed, "Headphones did not complete update handshake");
            return Result<void>::failure(ErrorCode::OtaAuthFailed, "RcspAuth mutual challenge timed out");
        }
        return Result<void>::success();
    }

    if (progress_.phase == OtaPhase::Rebooting) {
        // BluetoothOTAManager.java:435 sendEmptyMessageDelayed(CALLBACK_OTA_FINISH, 500L)
        if (step_elapsed_ms_ >= 500u) {
            progress_.percent = 100.0f;
            update_progress(OtaPhase::Succeeded, "Update complete; headphones restarting");
        }
        return Result<void>::success();
    }

    if (progress_.phase == OtaPhase::TransferringBlocks) {
        // BluetoothOTAManager.java:162 RECEIVE_CMD_TIMEOUT = 20000 ms between device E5 block pulls
        if (step_elapsed_ms_ >= 20000u) {
            char msg[160]{};
            std::snprintf(
                msg,
                sizeof(msg),
                "Connection stalled during firmware transfer (blocks=%u, last_off=0x%06X)",
                static_cast<unsigned>(e5_blocks_served_),
                static_cast<unsigned>(last_e5_offset_));
            update_progress(OtaPhase::Failed, msg);
            return Result<void>::failure(ErrorCode::Timeout, "Timed out waiting for device 0xE5 block pull");
        }
        return Result<void>::success();
    }

    if (progress_.phase == OtaPhase::VerifyingOnDevice) {
        // Allow up to 20s for S40 Bank 2 CRC check + h1000 commit (retransmit 0xE6 once at 10s if needed)
        if (step_elapsed_ms_ >= 10000u && retry_count_ == 0u && !last_cmd_frame_.empty()) {
            ++retry_count_;
            step_elapsed_ms_ = 0;
            return send_raw(last_cmd_frame_);
        }
        if (step_elapsed_ms_ >= 10000u) {
            update_progress(OtaPhase::Failed, "Timed out waiting for headphones to verify update");
            return Result<void>::failure(ErrorCode::Timeout, "Timed out waiting for 0xE6 verification result");
        }
        return Result<void>::success();
    }

    // Standard RCSP command phases (0x03 GetTargetInfo, 0xE1, 0xE2, 0xE3): 3000 ms x 2 retries
    if (step_elapsed_ms_ >= 3000u) {
        step_elapsed_ms_ = 0;
        if (retry_count_ < 2u && !last_cmd_frame_.empty()) {
            ++retry_count_;
            if (auto r = send_raw(last_cmd_frame_); !r.ok()) {
                update_progress(OtaPhase::Failed, r.error.message);
                return r;
            }
            return Result<void>::success();
        }
        const uint8_t timed_out_op = (last_cmd_frame_.size() >= 5u) ? last_cmd_frame_[4] : 0u;
        char msg[128]{};
        std::snprintf(
            msg,
            sizeof(msg),
            "RCSP command 0x%02X timed out after %u retries in phase %s",
            static_cast<unsigned>(timed_out_op),
            static_cast<unsigned>(retry_count_),
            ota_phase_name(progress_.phase));
        update_progress(OtaPhase::Failed, msg);
        return Result<void>::failure(ErrorCode::Timeout, msg);
    }

    return Result<void>::success();
}

Result<void> RcspOtaSession::on_transport_closed(std::string_view reason) {
    if (is_terminal()) {
        return Result<void>::success();
    }
    if (progress_.phase == OtaPhase::Rebooting) {
        // Physical S40 often drops SPP immediately on 0xE7 reboot after E6==0 committed Bank 2!
        progress_.percent = 100.0f;
        update_progress(OtaPhase::Succeeded, "Update complete; headphones restarting");
        return Result<void>::success();
    }
    const std::string msg = reason.empty() ? "Connection lost during firmware update" : std::string(reason);
    update_progress(OtaPhase::Failed, msg);
    return Result<void>::failure(ErrorCode::NotConnected, msg);
}

Result<void> RcspOtaSession::handle_auth_packet(std::span<const uint8_t> pkt) {
    if (pkt.size() == 17u && pkt[0] == 0x01u) {
        // Step 2: Device sent [0x01, enc_A[16]] -> verify E1test using kDefaultJieliAuthSalt ({0x11,0x22,0x33,0x33,0x22,0x11})
        const auto expected = rcsp::compute_e1test(auth_salt_, client_random_);
        if (!std::equal(expected.begin(), expected.end(), pkt.begin() + 1)) {
            update_progress(OtaPhase::Failed, "RcspAuth Step 2 E1test challenge response mismatch");
            return Result<void>::failure(
                ErrorCode::OtaAuthFailed,
                "RcspAuth Step 2 E1test verification failed");
        }
        auth_initial_challenge_pending_ = false;
        auth_step2_passed_ = true;
        step_elapsed_ms_ = 0;
        retry_count_ = 0;
        // Step 3: App sends [0x02, 'p', 'a', 's', 's']
        static constexpr std::array<uint8_t, 5> kPass = {0x02u, 'p', 'a', 's', 's'};
        return send_raw(kPass);
    }

    if (pkt.size() == 17u && pkt[0] == 0x00u) {
        // Step 4: Device sent [0x00, rand_B[16]] -> App replies [0x01, enc_B[16]]
        step_elapsed_ms_ = 0;
        std::span<const uint8_t, 16> rand_b(pkt.data() + 1, 16);
        const auto enc_b = rcsp::compute_e1test(auth_salt_, rand_b);
        std::array<uint8_t, 17> reply{};
        reply[0] = 0x01u;
        std::copy(enc_b.begin(), enc_b.end(), reply.begin() + 1);
        return send_raw(reply);
    }

    if (pkt.size() == 5u && pkt[0] == 0x02u) {
        // Step 5 complete: Device sent [0x02, 'p', 'a', 's', 's'] -> link authenticated!
        auth_initial_challenge_pending_ = false;
        auth_step2_passed_ = true;
        parser_.set_authenticated(true);
        update_progress(OtaPhase::QueryingTargetInfo, "RcspAuth succeeded; querying target info (0x03)");
        static constexpr std::array<uint8_t, 5> kTargetInfoMask = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u};
        return send_rcsp_cmd(rcsp::GetTargetInfo, kTargetInfoMask);
    }

    char msg[96]{};
    std::snprintf(
        msg,
        sizeof(msg),
        "Unexpected RcspAuth packet (tag=0x%02X, len=%zu)",
        pkt.empty() ? 0u : static_cast<unsigned>(pkt[0]),
        pkt.size());
    update_progress(OtaPhase::Failed, msg);
    return Result<void>::failure(ErrorCode::OtaAuthFailed, msg);
}

Result<void> RcspOtaSession::handle_rcsp_frame(const rcsp::Frame& frame) {
    // Device-originated commands during OTA (0xE5 block pull, 0xE8 progress, 0xD1 MTU, 0xE4 exit, or unsolicited status cmds)
    if (frame.is_command()) {
        if (frame.opcode == rcsp::PullFirmwareBlock) {
            step_elapsed_ms_ = 0;
            retry_count_ = 0;
            if (frame.params.size() < 6u) {
                update_progress(OtaPhase::Failed, "Malformed 0xE5 block pull request (< 6 bytes)");
                return Result<void>::failure(ErrorCode::ProtocolError, "0xE5 PullFirmwareBlock params < 6 bytes");
            }
            const uint32_t off = (static_cast<uint32_t>(frame.params[0]) << 24u) |
                                 (static_cast<uint32_t>(frame.params[1]) << 16u) |
                                 (static_cast<uint32_t>(frame.params[2]) << 8u) |
                                 static_cast<uint32_t>(frame.params[3]);
            const uint16_t len = static_cast<uint16_t>(
                (static_cast<uint16_t>(frame.params[4]) << 8u) | frame.params[5]);

            if (off == 0 && len == 0) {
                // Transfer termination sentinel -> respond empty status 0, then query E6 result
                const auto ack = rcsp::encode_response(rcsp::PullFirmwareBlock, 0x00u, frame.sequence, {});
                if (auto r = send_raw(ack); !r.ok()) {
                    return r;
                }
                if (progress_.bytes_transferred >= 16384u) {
                    progress_.percent = 99.9f;
                    update_progress(OtaPhase::VerifyingOnDevice, "All firmware blocks transferred; querying E6 verification result");
                } else {
                    update_progress(OtaPhase::VerifyingOnDevice, "Device stopped transfer early after header check; querying 0xE6 result");
                }
                return send_rcsp_cmd(rcsp::QueryUpdateResult, {});
            }

            if (static_cast<size_t>(off) + len > ufw_image_.size()) {
                const auto nak = rcsp::encode_response(rcsp::PullFirmwareBlock, 0x01u, frame.sequence, {});
                (void)send_raw(nak);
                char msg[128]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Device requested out-of-range 0xE5 slice (off=0x%06X, len=%u, total=%zu)",
                    off,
                    static_cast<unsigned>(len),
                    ufw_image_.size());
                update_progress(OtaPhase::Failed, msg);
                return Result<void>::failure(ErrorCode::OtaTransferFailed, msg);
            }

            const std::span<const uint8_t> slice(ufw_image_.data() + off, len);
            const auto resp = rcsp::encode_response(rcsp::PullFirmwareBlock, 0x00u, frame.sequence, slice);
            if (auto r = send_raw(resp); !r.ok()) {
                return r;
            }

            ++e5_blocks_served_;
            last_e5_offset_ = off;
            progress_.bytes_transferred += len;
            const uint32_t denom = std::max<uint32_t>(1u, progress_.total_bytes);
            progress_.percent = std::min(99.9f, (static_cast<float>(progress_.bytes_transferred) * 100.0f) / static_cast<float>(denom));
            char msg[128]{};
            std::snprintf(msg, sizeof(msg), "Streaming E5 block @0x%06x (%u B)", off, static_cast<unsigned>(len));
            update_progress(OtaPhase::TransferringBlocks, msg);
            return Result<void>::success();
        }

        if (frame.opcode == rcsp::NotifyUpdateContentSize) {
            step_elapsed_ms_ = 0;
            if (frame.params.size() >= 4u) {
                const uint32_t content_sz = (static_cast<uint32_t>(frame.params[0]) << 24u) |
                                            (static_cast<uint32_t>(frame.params[1]) << 16u) |
                                            (static_cast<uint32_t>(frame.params[2]) << 8u) |
                                            static_cast<uint32_t>(frame.params[3]);
                if (content_sz > 0) {
                    progress_.total_bytes = content_sz;
                }
                if (frame.params.size() >= 8u) {
                    const uint32_t cur = (static_cast<uint32_t>(frame.params[4]) << 24u) |
                                         (static_cast<uint32_t>(frame.params[5]) << 16u) |
                                         (static_cast<uint32_t>(frame.params[6]) << 8u) |
                                         static_cast<uint32_t>(frame.params[7]);
                    progress_.bytes_transferred = cur;
                    progress_.percent = std::min(
                        99.9f,
                        (static_cast<float>(cur) * 100.0f) / static_cast<float>(std::max<uint32_t>(1u, progress_.total_bytes)));
                }
            }
            if (frame.needs_response()) {
                const auto ack = rcsp::encode_response(rcsp::NotifyUpdateContentSize, 0x00u, frame.sequence, {});
                return send_raw(ack);
            }
            return Result<void>::success();
        }

        // BluetoothOTAManager.java:1633 CMD_SETTINGS_COMMUNICATION_MTU (0xD1)
        if (frame.opcode == rcsp::SettingsMtu) {
            if (!frame.needs_response()) {
                return Result<void>::success();
            }
            if (frame.params.size() < 2u) {
                const auto nak = rcsp::encode_response(rcsp::SettingsMtu, 0x01u, frame.sequence, {});
                return send_raw(nak);
            }
            const uint16_t req_mtu = static_cast<uint16_t>(
                (static_cast<uint16_t>(frame.params[0]) << 8u) | frame.params[1]);
            if (req_mtu >= 530u) {
                device_receive_mtu_ = req_mtu;
            }
            const uint16_t real_mtu = std::max<uint16_t>(req_mtu, device_receive_mtu_);
            const std::array<uint8_t, 2> mtu_resp = {
                static_cast<uint8_t>((real_mtu >> 8u) & 0xFFu),
                static_cast<uint8_t>(real_mtu & 0xFFu),
            };
            const auto ack = rcsp::encode_response(rcsp::SettingsMtu, 0x00u, frame.sequence, mtu_resp);
            return send_raw(ack);
        }

        // BluetoothOTAManager.java:1661 CMD_OTA_EXIT_UPDATE_MODE (0xE4) initiated by device
        if (frame.opcode == rcsp::ExitUpdateMode) {
            if (frame.needs_response()) {
                const auto ack = rcsp::encode_response(rcsp::ExitUpdateMode, 0x00u, frame.sequence, {});
                if (auto r = send_raw(ack); !r.ok()) {
                    return r;
                }
            }
            update_progress(OtaPhase::Cancelled, "Device exited OTA update mode (0xE4)");
            return Result<void>::success();
        }

        // Generic unsolicited command responder (RcspDataHandler.java): never stall the device RCSP TX queue!
        if (frame.needs_response()) {
            if (frame.opcode == rcsp::CustomExtra && !frame.params.empty()) {
                const std::array<uint8_t, 1> xm = {frame.params[0]};
                const auto ack = rcsp::encode_response(frame.opcode, 0x00u, frame.sequence, xm);
                return send_raw(ack);
            }
            const auto ack = rcsp::encode_response(frame.opcode, 0x00u, frame.sequence, {});
            return send_raw(ack);
        }

        return Result<void>::success();
    }

    // Device responses to our commands
    if (frame.status != 0) {
        char msg[128]{};
        std::snprintf(
            msg,
            sizeof(msg),
            "RCSP command 0x%02X rejected in phase %s (status=0x%02X)",
            static_cast<unsigned>(frame.opcode),
            ota_phase_name(progress_.phase),
            static_cast<unsigned>(frame.status));
        update_progress(OtaPhase::Failed, msg);
        return Result<void>::failure(ErrorCode::DeviceRejected, msg, frame.status);
    }

    switch (frame.opcode) {
        case rcsp::GetTargetInfo: {
            // Parse LTV 0x08 (OTASettings) and LTV 0x0D (ProtocolMTU: S40 sends [send_hi, send_lo, 0x02, 0x1C] -> 540 B)
            size_t off = 0;
            while (off < frame.params.size()) {
                const uint8_t ltv_len = frame.params[off];
                if (ltv_len == 0u || off + 1u + ltv_len > frame.params.size()) {
                    break;
                }
                const uint8_t ltv_type = frame.params[off + 1u];
                if (ltv_type == 0x08u && ltv_len >= 2u) {
                    double_backup_supported_ = (frame.params[off + 2u] == 0x01u);
                } else if (ltv_type == 0x0Du) {
                    uint16_t rx_mtu = 0u;
                    if (ltv_len >= 5u) {
                        rx_mtu = static_cast<uint16_t>(
                            (static_cast<uint16_t>(frame.params[off + 4u]) << 8u) | frame.params[off + 5u]);
                    } else if (ltv_len >= 3u) {
                        rx_mtu = static_cast<uint16_t>(
                            (static_cast<uint16_t>(frame.params[off + 2u]) << 8u) | frame.params[off + 3u]);
                    }
                    if (rx_mtu >= 530u) {
                        device_receive_mtu_ = rx_mtu;
                    }
                }
                off += 1u + ltv_len;
            }
            update_progress(OtaPhase::ReadingFileOffset, "Target info received; reading update file flag (0xE1)");
            return send_rcsp_cmd(rcsp::ReadUpdateFileFlag, {});
        }
        case rcsp::ReadUpdateFileFlag: {
            flag_offset_ = 0;
            flag_len_ = 0;
            if (frame.params.size() >= 6u) {
                flag_offset_ = (static_cast<uint32_t>(frame.params[0]) << 24u) |
                               (static_cast<uint32_t>(frame.params[1]) << 16u) |
                               (static_cast<uint32_t>(frame.params[2]) << 8u) |
                               static_cast<uint32_t>(frame.params[3]);
                flag_len_ = static_cast<uint16_t>(
                    (static_cast<uint16_t>(frame.params[4]) << 8u) | frame.params[5]);
            }
            std::vector<uint8_t> e2_payload;
            if (flag_offset_ == 0 && flag_len_ == 0) {
                e2_payload.push_back(0x01u);
            } else if (static_cast<size_t>(flag_offset_) + flag_len_ <= ufw_image_.size()) {
                e2_payload.assign(
                    ufw_image_.begin() + static_cast<std::ptrdiff_t>(flag_offset_),
                    ufw_image_.begin() + static_cast<std::ptrdiff_t>(flag_offset_ + flag_len_));
            } else {
                char msg[128]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "0xE1 flag range exceeds .ufw length (off=0x%06X, len=%u, size=%zu)",
                    flag_offset_,
                    static_cast<unsigned>(flag_len_),
                    ufw_image_.size());
                update_progress(OtaPhase::Failed, msg);
                return Result<void>::failure(ErrorCode::OtaPreconditionFailed, msg);
            }
            update_progress(OtaPhase::InquiringCanUpdate, "Inquiring whether device can OTA (0xE2)");
            return send_rcsp_cmd(rcsp::InquireDeviceCanOta, e2_payload);
        }
        case rcsp::InquireDeviceCanOta: {
            const uint8_t res = frame.params.empty() ? 0x00u : frame.params[0];
            if (res != 0x00u) {
                char msg[160]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Device rejected 0xE2 OTA inquiry (code=0x%02X: %s)",
                    static_cast<unsigned>(res),
                    describe_e2_error(res));
                update_progress(OtaPhase::Failed, msg);
                return Result<void>::failure(ErrorCode::OtaPreconditionFailed, msg, res);
            }
            update_progress(OtaPhase::EnteringUpdateMode, "Entering OTA update mode (0xE3)");
            // Verified in EnterUpdateModeCmd.java (APK V1.5.8): 0xE3 carries zero parameter bytes!
            return send_rcsp_cmd(rcsp::EnterUpdateMode, {});
        }
        case rcsp::EnterUpdateMode: {
            const uint8_t res = frame.params.empty() ? 0x00u : frame.params[0];
            if (res != 0x00u) {
                char msg[128]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Device failed to enter update mode 0xE3 (result=0x%02X)",
                    static_cast<unsigned>(res));
                update_progress(OtaPhase::Failed, msg);
                return Result<void>::failure(ErrorCode::OtaTransferFailed, msg, res);
            }
            step_elapsed_ms_ = 0;
            retry_count_ = 0;
            last_cmd_frame_.clear();
            update_progress(OtaPhase::TransferringBlocks, "Entered update mode; awaiting device E5 block pulls");
            return Result<void>::success();
        }
        case rcsp::QueryUpdateResult: {
            const uint8_t res = frame.params.empty() ? 0xFFu : frame.params[0];
            progress_.last_e6_result = res;
            if (res == 0x80u && double_backup_supported_) {
                // BluetoothOTAManager.java:398, 423-430: Dual-Bank stage-1 resource download complete -> re-enter 0xE3!
                e5_blocks_served_ = 0;
                last_e5_offset_ = 0;
                progress_.bytes_transferred = 0;
                progress_.percent = 0.0f;
                step_elapsed_ms_ = 0;
                update_progress(
                    OtaPhase::EnteringUpdateMode,
                    "Resource stage complete (0xE6=0x80); entering Stage 2 firmware update (0xE3)");
                return send_rcsp_cmd(rcsp::EnterUpdateMode, {});
            }
            if (res != 0x00u) {
                char msg[256]{};
                if (res == 0x8Eu) {
                    if (e5_blocks_served_ <= 8u) {
                        std::snprintf(
                            msg,
                            sizeof(msg),
                            "Incompatible stock flash/bank layout (0x8E REMOTE_FILE_NOT_MATCH after %u header reads; verify stock S40 v1.0.3.0)",
                            static_cast<unsigned>(e5_blocks_served_));
                    } else {
                        std::snprintf(
                            msg,
                            sizeof(msg),
                            "Transfer aborted by headphones (0x8E after %u blocks, %u bytes; RFCOMM read timeout or flash mismatch)",
                            static_cast<unsigned>(e5_blocks_served_),
                            static_cast<unsigned>(progress_.bytes_transferred));
                    }
                } else {
                    std::snprintf(
                        msg,
                        sizeof(msg),
                        "Device E6 verification failed (0x%02X %s after %u blocks, %u bytes)",
                        static_cast<unsigned>(res),
                        describe_e6_error(res),
                        static_cast<unsigned>(e5_blocks_served_),
                        static_cast<unsigned>(progress_.bytes_transferred));
                }
                update_progress(OtaPhase::Failed, msg);
                return Result<void>::failure(ErrorCode::OtaVerificationFailed, msg, res);
            }
            progress_.percent = 100.0f;
            update_progress(OtaPhase::Rebooting, "E6 verification passed (result=0); requesting reboot (0xE7)");
            static constexpr std::array<uint8_t, 1> kRebootParam = {0x00u};
            return send_rcsp_cmd(rcsp::RebootDevice, kRebootParam);
        }
        case rcsp::RebootDevice: {
            progress_.percent = 100.0f;
            update_progress(OtaPhase::Succeeded, "UPDATE_SUCCESS: S40 rebooting into updated bank");
            return Result<void>::success();
        }
        case rcsp::ExitUpdateMode: {
            const uint8_t res = frame.params.empty() ? 0x00u : frame.params[0];
            if (res == 0x00u) {
                update_progress(OtaPhase::Cancelled, "OTA cancelled cleanly via Dual-Bank rollback");
                return Result<void>::success();
            }
            char msg[128]{};
            std::snprintf(msg, sizeof(msg), "Device refused 0xE4 OTA cancel (result=0x%02X)", static_cast<unsigned>(res));
            return Result<void>::failure(ErrorCode::DeviceRejected, msg, res);
        }
        default:
            break;
    }

    return Result<void>::success();
}

Result<void> RcspOtaSession::request_cancel() {
    if (!double_backup_supported_) {
        return Result<void>::failure(ErrorCode::UnsupportedFeature, "Single-bank OTA cannot be cancelled");
    }
    return send_rcsp_cmd(rcsp::ExitUpdateMode, {});
}

} // namespace phon
