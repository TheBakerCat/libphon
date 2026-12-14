/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/phon_gatt.hpp"
#include "phon/types.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

inline constexpr size_t kCrashRecordSize = PHON_CRASH_RECORD_BYTES;
inline constexpr uint32_t kCrashRecordMagic = PHON_CRASH_MAGIC; // "PHON"
inline constexpr uint16_t kCrashRecordVersion = PHON_CRASH_RECORD_VERSION;
inline constexpr uint8_t kCrashMaxSlots = PHON_CRASH_SLOTS_PER_SECTOR;
inline constexpr uint32_t kCrashBank1Base = 0x00001000u;
inline constexpr uint32_t kCrashBank2Base = 0x000FB000u;

enum class CrashBank : uint8_t {
    Unknown = 0,
    Bank1 = 1,
    Bank2 = 2,
};

enum class CrashReason : uint8_t {
    Unknown = 0,
    Watchdog = 1,
    Assert = 2,
    Exception = 3,
    HardFault = 4,
    Panic = 5,
};

struct CrashSlotRecord {
    uint8_t slot_index = 0;
    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t stored_crc16 = 0;
    uint16_t computed_crc16 = 0;
    bool crc_valid = false;
    uint32_t active_bank_base = 0;
    CrashBank active_bank = CrashBank::Unknown;
    uint32_t uptime_ms = 0;
    std::array<uint32_t, 16> regs{};
    uint32_t reti = 0;
    uint32_t rets = 0;
    uint32_t psr = 0;
    CrashReason reason = CrashReason::Unknown;
    std::string last_log;
    std::array<uint8_t, kCrashRecordSize> raw_bytes{};
};

[[nodiscard]] CrashBank classify_crash_bank(uint32_t active_bank_base) noexcept;
[[nodiscard]] CrashReason classify_crash_reason(std::string_view last_log, uint32_t reti, uint32_t psr) noexcept;
[[nodiscard]] std::string_view crash_reason_name(CrashReason reason) noexcept;

// Encodes a 128-byte s40_crash_record_t with CRC16-XMODEM over bytes [0x08..0x7F].
[[nodiscard]] std::array<uint8_t, kCrashRecordSize> encode_crash_slot(
    uint32_t active_bank_base,
    uint32_t uptime_ms,
    const std::array<uint32_t, 16>& regs,
    uint32_t reti,
    uint32_t rets,
    uint32_t psr,
    std::string_view last_log);

// Decodes a single 128-byte crash_store slot record.
[[nodiscard]] Result<CrashSlotRecord> decode_crash_slot(
    std::span<const uint8_t> raw_128_bytes,
    uint8_t slot_index = 0);

// Scans a raw buffer of 1..32 concatenated 128-byte slots (skipping erased 0xFF / 0x00 slots).
[[nodiscard]] std::vector<CrashSlotRecord> decode_crash_slots(std::span<const uint8_t> raw_bytes);

// Decodes raw 0x35 payload (single 128-byte record or multi-slot dump) into PhonCrashDump,
// selecting the most recent valid slot (or the last non-empty slot if all CRCs fail).
[[nodiscard]] PhonCrashDump decode_crash_dump(std::span<const uint8_t> raw_bytes);

// Formats a compact, Zero-PII human-readable crash report ready for 1-click export.
[[nodiscard]] std::string format_crash_slot_report(const CrashSlotRecord& slot, bool include_raw_hex = false);
[[nodiscard]] std::string format_crash_dump_report(const PhonCrashDump& dump, bool include_raw_hex = false);

} // namespace phon

#endif // __cplusplus
