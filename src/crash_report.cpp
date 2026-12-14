/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/crash_report.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>

namespace phon {

namespace {

uint16_t rd_le16(std::span<const uint8_t> d, size_t off) noexcept {
    return static_cast<uint16_t>(d[off]) | static_cast<uint16_t>(d[off + 1] << 8u);
}

uint32_t rd_le32(std::span<const uint8_t> d, size_t off) noexcept {
    return static_cast<uint32_t>(d[off]) |
           (static_cast<uint32_t>(d[off + 1]) << 8u) |
           (static_cast<uint32_t>(d[off + 2]) << 16u) |
           (static_cast<uint32_t>(d[off + 3]) << 24u);
}

void wr_le16(uint8_t* dst, uint16_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
}

void wr_le32(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

uint16_t crc16_xmodem(std::span<const uint8_t> data) noexcept {
    return phon_crc16_xmodem(data.data(), data.size());
}

bool is_erased_slot(std::span<const uint8_t> slot) noexcept {
    bool all_ff = true;
    bool all_zero = true;
    for (uint8_t b : slot) {
        if (b != 0xFFu) { all_ff = false; }
        if (b != 0x00u) { all_zero = false; }
        if (!all_ff && !all_zero) { return false; }
    }
    return true;
}

std::string sanitize_log_tail(const uint8_t* bytes, size_t max_len) {
    size_t len = 0;
    while (len < max_len && bytes[len] != 0u) {
        ++len;
    }
    std::string out;
    out.reserve(len);
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = bytes[i];
        if (c >= 0x20u && c <= 0x7Eu) {
            out.push_back(static_cast<char>(c));
        } else if (c == '\t' || c == '\r' || c == '\n') {
            out.push_back(' ');
        } else {
            out.push_back('.');
        }
    }
    while (!out.empty() && out.back() == ' ') {
        out.pop_back();
    }
    return out;
}

bool contains_icase(std::string_view haystack, std::string_view needle) noexcept {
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

std::string format_uptime(uint32_t uptime_ms) {
    const uint32_t ms = uptime_ms % 1000u;
    const uint32_t total_sec = uptime_ms / 1000u;
    const uint32_t sec = total_sec % 60u;
    const uint32_t min = (total_sec / 60u) % 60u;
    const uint32_t hrs = total_sec / 3600u;
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%02u:%02u:%02u.%03u (%u ms)", hrs, min, sec, ms, uptime_ms);
    return buf;
}

const char* bank_label(CrashBank bank) noexcept {
    switch (bank) {
        case CrashBank::Bank1: return "Bank 1";
        case CrashBank::Bank2: return "Bank 2";
        case CrashBank::Unknown: return "Unknown";
    }
    return "Unknown";
}

} // namespace

CrashBank classify_crash_bank(uint32_t active_bank_base) noexcept {
    if (active_bank_base == kCrashBank1Base) {
        return CrashBank::Bank1;
    }
    if (active_bank_base == kCrashBank2Base) {
        return CrashBank::Bank2;
    }
    return CrashBank::Unknown;
}

CrashReason classify_crash_reason(std::string_view last_log, uint32_t reti, uint32_t psr) noexcept {
    if (contains_icase(last_log, "wdt") || contains_icase(last_log, "watchdog")) {
        return CrashReason::Watchdog;
    }
    if (contains_icase(last_log, "assert")) {
        return CrashReason::Assert;
    }
    if (contains_icase(last_log, "panic") || contains_icase(last_log, "fatal")) {
        return CrashReason::Panic;
    }
    if (contains_icase(last_log, "hardfault") || contains_icase(last_log, "busfault") ||
        contains_icase(last_log, "memfault")) {
        return CrashReason::HardFault;
    }
    if (contains_icase(last_log, "exc") || contains_icase(last_log, "trap") || reti != 0u || psr != 0u) {
        return CrashReason::Exception;
    }
    return CrashReason::Unknown;
}

std::string_view crash_reason_name(CrashReason reason) noexcept {
    switch (reason) {
        case CrashReason::Watchdog: return "Watchdog Reset";
        case CrashReason::Assert: return "Firmware Assert";
        case CrashReason::Exception: return "CPU Exception";
        case CrashReason::HardFault: return "Hard/Bus Fault";
        case CrashReason::Panic: return "System Panic";
        case CrashReason::Unknown: return "Unknown";
    }
    return "Unknown";
}

std::array<uint8_t, kCrashRecordSize> encode_crash_slot(
    uint32_t active_bank_base,
    uint32_t uptime_ms,
    const std::array<uint32_t, 16>& regs,
    uint32_t reti,
    uint32_t rets,
    uint32_t psr,
    std::string_view last_log) {
    std::array<uint8_t, kCrashRecordSize> raw{};
    wr_le32(raw.data() + 0u, kCrashRecordMagic);
    wr_le16(raw.data() + 4u, kCrashRecordVersion);
    wr_le32(raw.data() + 8u, active_bank_base);
    wr_le32(raw.data() + 12u, uptime_ms);
    for (size_t i = 0; i < 16u; ++i) {
        wr_le32(raw.data() + 16u + i * 4u, regs[i]);
    }
    wr_le32(raw.data() + 80u, reti);
    wr_le32(raw.data() + 84u, rets);
    wr_le32(raw.data() + 88u, psr);
    const size_t copy_len = std::min<size_t>(last_log.size(), 35u);
    if (copy_len > 0u) {
        std::memcpy(raw.data() + 92u, last_log.data(), copy_len);
    }
    raw[92u + copy_len] = 0u;
    const uint16_t crc = crc16_xmodem(std::span<const uint8_t>(raw).subspan(8u));
    wr_le16(raw.data() + 6u, crc);
    return raw;
}

Result<CrashSlotRecord> decode_crash_slot(std::span<const uint8_t> raw_128_bytes, uint8_t slot_index) {
    if (raw_128_bytes.size() != kCrashRecordSize) {
        return Result<CrashSlotRecord>::failure(
            ErrorCode::InvalidArgument, "Crash slot record must be exactly 128 bytes");
    }
    if (is_erased_slot(raw_128_bytes)) {
        return Result<CrashSlotRecord>::failure(
            ErrorCode::ProtocolError, "Crash slot is erased/empty");
    }

    CrashSlotRecord rec{};
    rec.slot_index = slot_index;
    rec.magic = rd_le32(raw_128_bytes, 0u);
    rec.version = rd_le16(raw_128_bytes, 4u);
    rec.stored_crc16 = rd_le16(raw_128_bytes, 6u);
    rec.computed_crc16 = crc16_xmodem(raw_128_bytes.subspan(8u));
    rec.crc_valid = (rec.magic == kCrashRecordMagic &&
                     rec.version == kCrashRecordVersion &&
                     rec.stored_crc16 == rec.computed_crc16);
    rec.active_bank_base = rd_le32(raw_128_bytes, 8u);
    rec.active_bank = classify_crash_bank(rec.active_bank_base);
    rec.uptime_ms = rd_le32(raw_128_bytes, 12u);
    for (size_t i = 0; i < 16u; ++i) {
        rec.regs[i] = rd_le32(raw_128_bytes, 16u + i * 4u);
    }
    rec.reti = rd_le32(raw_128_bytes, 80u);
    rec.rets = rd_le32(raw_128_bytes, 84u);
    rec.psr = rd_le32(raw_128_bytes, 88u);
    rec.last_log = sanitize_log_tail(raw_128_bytes.data() + 92u, 36u);
    rec.reason = classify_crash_reason(rec.last_log, rec.reti, rec.psr);
    std::copy(raw_128_bytes.begin(), raw_128_bytes.end(), rec.raw_bytes.begin());
    return Result<CrashSlotRecord>::success(std::move(rec));
}

std::vector<CrashSlotRecord> decode_crash_slots(std::span<const uint8_t> raw_bytes) {
    std::vector<CrashSlotRecord> out;
    const size_t slot_count = std::min<size_t>(raw_bytes.size() / kCrashRecordSize, kCrashMaxSlots);
    out.reserve(slot_count);
    for (size_t i = 0; i < slot_count; ++i) {
        const auto slice = raw_bytes.subspan(i * kCrashRecordSize, kCrashRecordSize);
        if (is_erased_slot(slice)) {
            continue;
        }
        auto decoded = decode_crash_slot(slice, static_cast<uint8_t>(i));
        if (decoded.ok()) {
            out.push_back(std::move(*decoded.value));
        }
    }
    return out;
}

PhonCrashDump decode_crash_dump(std::span<const uint8_t> raw_bytes) {
    PhonCrashDump dump{};
    dump.total_bytes = static_cast<uint16_t>(std::min<size_t>(raw_bytes.size(), 65535u));
    dump.raw_bytes.assign(raw_bytes.begin(), raw_bytes.end());
    if (raw_bytes.empty()) {
        dump.present = false;
        return dump;
    }

    const auto slots = decode_crash_slots(raw_bytes);
    if (slots.empty()) {
        dump.present = !is_erased_slot(raw_bytes);
        dump.crc_valid = false;
        return dump;
    }

    const CrashSlotRecord* chosen = &slots.back();
    for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
        if (it->crc_valid) {
            chosen = &(*it);
            break;
        }
    }

    dump.present = true;
    dump.crc_valid = chosen->crc_valid;
    dump.active_bank_base = chosen->active_bank_base;
    dump.uptime_ms = chosen->uptime_ms;
    dump.regs = chosen->regs;
    dump.reti = chosen->reti;
    dump.rets = chosen->rets;
    dump.psr = chosen->psr;
    dump.last_log = chosen->last_log;
    return dump;
}

std::string format_crash_slot_report(const CrashSlotRecord& slot, bool include_raw_hex) {
    std::string out;
    out.reserve(include_raw_hex ? 1100u : 640u);
    char line[512];

    std::snprintf(
        line, sizeof(line),
        "Phon Crash Report (slot %u)\n"
        "Status:   %s (magic=0x%08X v%u crc=0x%04X/0x%04X)\n"
        "Reason:   %s\n"
        "Bank:     %s (0x%08X)\n"
        "Uptime:   %s\n"
        "Fault PC: RETI=0x%08X  RETS=0x%08X  PSR=0x%08X  SP=0x%08X\n",
        static_cast<unsigned>(slot.slot_index),
        slot.crc_valid ? "VALID" : "CORRUPT",
        slot.magic,
        static_cast<unsigned>(slot.version),
        static_cast<unsigned>(slot.stored_crc16),
        static_cast<unsigned>(slot.computed_crc16),
        std::string(crash_reason_name(slot.reason)).c_str(),
        bank_label(slot.active_bank),
        slot.active_bank_base,
        format_uptime(slot.uptime_ms).c_str(),
        slot.reti,
        slot.rets,
        slot.psr,
        slot.regs[15]);
    out += line;

    out += "Log Tail: ";
    out += slot.last_log.empty() ? "(empty)" : slot.last_log;
    out += "\nRegisters:\n";
    for (size_t row = 0; row < 4u; ++row) {
        const size_t base = row * 4u;
        std::snprintf(
            line, sizeof(line),
            "  R%02zu=%08X  R%02zu=%08X  R%02zu=%08X  R%02zu=%08X\n",
            base + 0u, slot.regs[base + 0u],
            base + 1u, slot.regs[base + 1u],
            base + 2u, slot.regs[base + 2u],
            base + 3u, slot.regs[base + 3u]);
        out += line;
    }

    if (include_raw_hex) {
        out += "Raw 128B:\n";
        for (size_t off = 0; off < kCrashRecordSize; off += 16u) {
            std::snprintf(line, sizeof(line), "  %02zx:", off);
            out += line;
            for (size_t i = 0; i < 16u; ++i) {
                std::snprintf(line, sizeof(line), " %02x", static_cast<unsigned>(slot.raw_bytes[off + i]));
                out += line;
            }
            out += '\n';
        }
    }
    return out;
}

std::string format_crash_dump_report(const PhonCrashDump& dump, bool include_raw_hex) {
    if (!dump.present) {
        return "Phon Crash Report\nStatus:   NONE (no crash dump stored)\n";
    }
    if (dump.raw_bytes.size() >= kCrashRecordSize) {
        const auto slots = decode_crash_slots(dump.raw_bytes);
        if (!slots.empty()) {
            const CrashSlotRecord* chosen = &slots.back();
            for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
                if (it->crc_valid) {
                    chosen = &(*it);
                    break;
                }
            }
            return format_crash_slot_report(*chosen, include_raw_hex);
        }
    }

    CrashSlotRecord synthetic{};
    synthetic.magic = dump.crc_valid ? kCrashRecordMagic : 0u;
    synthetic.version = kCrashRecordVersion;
    synthetic.crc_valid = dump.crc_valid;
    synthetic.active_bank_base = dump.active_bank_base;
    synthetic.active_bank = classify_crash_bank(dump.active_bank_base);
    synthetic.uptime_ms = dump.uptime_ms;
    synthetic.regs = dump.regs;
    synthetic.reti = dump.reti;
    synthetic.rets = dump.rets;
    synthetic.psr = dump.psr;
    synthetic.last_log = dump.last_log;
    synthetic.reason = classify_crash_reason(dump.last_log, dump.reti, dump.psr);
    const size_t n = std::min<size_t>(dump.raw_bytes.size(), kCrashRecordSize);
    std::copy_n(dump.raw_bytes.begin(), n, synthetic.raw_bytes.begin());
    return format_crash_slot_report(synthetic, include_raw_hex && n == kCrashRecordSize);
}

} // namespace phon
