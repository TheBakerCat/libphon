/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/ufw.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>

namespace phon {

namespace {

uint16_t le16(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8u);
}

uint32_t le32(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8u) |
           (static_cast<uint32_t>(p[2]) << 16u) |
           (static_cast<uint32_t>(p[3]) << 24u);
}

std::string extract_cstr(const uint8_t* p, size_t max_len) {
    size_t len = 0;
    while (len < max_len && p[len] != 0) {
        ++len;
    }
    return std::string(reinterpret_cast<const char*>(p), len);
}

Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>> verify_flash_bank(
    std::string_view bank_name,
    std::span<const uint8_t> raw_flash,
    uint16_t chip_key) {
    if (raw_flash.size() < 0x1060u) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid,
            std::string(bank_name) + " too small for JLFS headers + h1000");
    }

    UfwFlashBankReport rep{};
    rep.name = std::string(bank_name);

    // 1. Root header [0x00:0x20]
    const auto rh = jl_crypt(raw_flash.subspan(0x00, 0x20), 0xFFFFu);
    const uint16_t rh_hcrc = le16(rh.data());
    rep.root_header_valid = (rh_hcrc == crc16_xmodem(std::span<const uint8_t>(rh).subspan(2, 0x1E)));
    if (!rep.root_header_valid) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " root JLFS header CRC mismatch");
    }

    // 2. 5 Root directory entries [0x20:0xC0]
    rep.root_entries_valid = true;
    for (size_t off = 0x20; off < 0xC0; off += 0x20) {
        const auto rent = jl_crypt(raw_flash.subspan(off, 0x20), 0xFFFFu);
        const uint16_t eh = le16(rent.data());
        if (eh != crc16_xmodem(std::span<const uint8_t>(rent).subspan(2, 0x1E))) {
            rep.root_entries_valid = false;
            return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
                ErrorCode::UfwInvalid, rep.name + " root JLFS entry CRC mismatch");
        }
    }

    // 3. Decrypt bank payload raw_flash[0x1020:] with jl_sector_crypt(chip_key, base_addr=0)
    auto bank = jl_sector_crypt(raw_flash.subspan(0x1020), chip_key, 0u);

    // 4. Validate h1000 Bank Image Descriptor at raw_flash[0x1000:0x1020] (STATIC_CONFIRMED root cause of 0xE6!)
    const auto h1000 = jl_crypt(raw_flash.subspan(0x1000, 0x20), 0xFFFFu);
    rep.h1000.header_crc16 = le16(h1000.data() + 0x00);
    rep.h1000.plaintext_crc16 = le16(h1000.data() + 0x02);
    rep.h1000.ciphertext_crc16 = le16(h1000.data() + 0x04);
    rep.h1000.sequence = le16(h1000.data() + 0x06);
    rep.h1000.bank_length = le32(h1000.data() + 0x08);

    rep.h1000.header_crc_valid = (
        rep.h1000.header_crc16 == crc16_xmodem(std::span<const uint8_t>(h1000).subspan(2, 0x1E)));
    if (!rep.h1000.header_crc_valid) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " h1000 header CRC (eh) mismatch");
    }
    if (rep.h1000.bank_length == 0 || rep.h1000.bank_length > bank.size() ||
        raw_flash.size() < 0x1020u || rep.h1000.bank_length > raw_flash.size() - 0x1020u) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " h1000 bank_length out of bounds");
    }

    const uint16_t calc_ed = crc16_xmodem(std::span<const uint8_t>(bank).subspan(0, rep.h1000.bank_length));
    const uint16_t calc_ecrc = crc16_xmodem(raw_flash.subspan(0x1020, rep.h1000.bank_length));
    rep.h1000.plaintext_crc_valid = (rep.h1000.plaintext_crc16 == calc_ed);
    rep.h1000.ciphertext_crc_valid = (rep.h1000.ciphertext_crc16 == calc_ecrc);

    if (!rep.h1000.plaintext_crc_valid || !rep.h1000.ciphertext_crc_valid) {
        char msg[192]{};
        std::snprintf(msg, sizeof(msg),
                      "%s h1000 bank CRC mismatch (ed=0x%04x expected 0x%04x, ecrc=0x%04x expected 0x%04x)",
                      rep.name.c_str(),
                      rep.h1000.plaintext_crc16, calc_ed,
                      rep.h1000.ciphertext_crc16, calc_ecrc);
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, msg);
    }

    // 5. Validate app_area_head @ bank[0x00:0x20] and app.bin @ bank[0x20:0x40]
    if (bank.size() < 0x40u) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " bank too small for app_area_head");
    }

    const uint16_t ah_hcrc = le16(bank.data() + 0x00);
    const uint16_t ah_dcrc = le16(bank.data() + 0x02);
    const uint32_t ah_len = le32(bank.data() + 0x08);
    const std::string ah_name = extract_cstr(bank.data() + 0x10, 16);
    if (ah_name != "app_area_head" || ah_len <= 0x20u || ah_len > bank.size()) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " invalid app_area_head");
    }
    rep.app_area_length = ah_len;
    rep.app_area_dcrc = ah_dcrc;
    rep.app_area_valid = (
        ah_hcrc == crc16_xmodem(std::span<const uint8_t>(bank).subspan(0x02, 0x1E)) &&
        ah_dcrc == crc16_xmodem(std::span<const uint8_t>(bank).subspan(0x20, ah_len - 0x20u)));
    if (!rep.app_area_valid) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " app_area_head CRC mismatch");
    }

    const uint16_t ap_hcrc = le16(bank.data() + 0x20);
    const uint16_t ap_dcrc = le16(bank.data() + 0x22);
    const uint32_t ap_addr = le32(bank.data() + 0x24);
    const uint32_t ap_len = le32(bank.data() + 0x28);
    const std::string ap_name = extract_cstr(bank.data() + 0x30, 16);
    if (ap_name != "app.bin" || ap_addr > bank.size() || ap_len > bank.size() - ap_addr) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " invalid app.bin JLFS descriptor");
    }
    rep.app_bin_length = ap_len;
    rep.app_bin_dcrc = ap_dcrc;
    rep.app_bin_valid = (
        ap_hcrc == crc16_xmodem(std::span<const uint8_t>(bank).subspan(0x22, 0x1E)) &&
        ap_dcrc == crc16_xmodem(std::span<const uint8_t>(bank).subspan(ap_addr, ap_len)));
    if (!rep.app_bin_valid) {
        return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
            ErrorCode::UfwInvalid, rep.name + " app.bin CRC mismatch");
    }

    // 6. Walk inline tail JLFS entries starting right after app_area_head (e.g. tone_en, ALIGN_DIR, cfg_tool.bin, p11_code.bin, stream.bin, config.dat)
    rep.inline_jlfs_valid = true;
    size_t cursor = ah_len;
    while (cursor + 0x20u <= rep.h1000.bank_length) {
        const auto hdr = std::span<const uint8_t>(bank).subspan(cursor, 0x20u);
        const uint16_t hcrc = le16(hdr.data() + 0x00);
        const uint16_t dcrc = le16(hdr.data() + 0x02);
        const uint32_t rel_addr = le32(hdr.data() + 0x04);
        const uint32_t length = le32(hdr.data() + 0x08);
        const std::string jname = extract_cstr(hdr.data() + 0x10, 16);

        if (hcrc != crc16_xmodem(hdr.subspan(2, 0x1Eu))) {
            rep.inline_jlfs_valid = false;
            return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
                ErrorCode::UfwInvalid, rep.name + " inline JLFS header CRC mismatch");
        }
        if (jname == "ALIGN_DIR") {
            cursor += (length >= 0x20u) ? length : 0x20u;
            continue;
        }
        if (length < rel_addr || cursor > bank.size() || length > bank.size() - cursor) {
            rep.inline_jlfs_valid = false;
            return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
                ErrorCode::UfwInvalid, rep.name + " inline JLFS entry bounds invalid: " + jname);
        }
        const auto payload = std::span<const uint8_t>(bank).subspan(cursor + rel_addr, length - rel_addr);
        if (dcrc != crc16_xmodem(payload)) {
            rep.inline_jlfs_valid = false;
            return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::failure(
                ErrorCode::UfwInvalid, rep.name + " inline JLFS payload CRC mismatch: " + jname);
        }
        cursor += length;
    }

    return Result<std::pair<UfwFlashBankReport, std::vector<uint8_t>>>::success(
        {std::move(rep), std::move(bank)});
}

} // namespace

Result<UfwVerificationReport> UfwVerifier::verify_bytes(std::span<const uint8_t> ufw) {
    if (ufw.size() < 0x80u) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "File too small to be a JLUFW container");
    }

    UfwVerificationReport report{};
    report.file_size = ufw.size();
    report.sha256 = sha256_hex(ufw);
    report.md5 = md5_hex(ufw);

    // 1. Outer header [0x00:0x40]
    const auto h0 = jl_crypt(ufw.subspan(0, 0x40), 0xFFFFu);
    const uint16_t hcrc0 = le16(h0.data() + 0);
    const uint16_t dir_crc = le16(h0.data() + 2);
    const uint32_t flen = le32(h0.data() + 4);
    const uint16_t n_ent = le16(h0.data() + 8);
    const uint16_t ver = le16(h0.data() + 10);

    report.header_crc16 = hcrc0;
    report.directory_crc16 = dir_crc;
    report.ufw_version = ver;
    report.chip_name = extract_cstr(h0.data() + 16, 16);

    if (hcrc0 != crc16_xmodem(std::span<const uint8_t>(h0).subspan(2, 0x3E))) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "UFW outer header CRC16 mismatch");
    }
    if (flen != ufw.size()) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "UFW outer file_len mismatch");
    }
    if (0x40u + static_cast<size_t>(n_ent) * 0x50u > ufw.size()) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "UFW directory exceeds file size");
    }
    if (dir_crc != crc16_xmodem(ufw.subspan(0x40, static_cast<size_t>(n_ent) * 0x50u))) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "UFW directory CRC16 mismatch");
    }

    static constexpr std::array<uint8_t, 6> kTrailer = {'J', 'L', 'U', 'F', 'W', 0x00};
    report.has_jlufw_trailer = (ufw.size() >= 16u &&
        std::equal(kTrailer.begin(), kTrailer.end(), ufw.end() - 16));
    if (!report.has_jlufw_trailer) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "Missing JLUFW trailer");
    }

    // 2. Parse directory & derive chip_key from tail.bin
    uint16_t chip_key = 0;
    bool found_tail = false;
    bool any_ancif_overwrite = false;

    for (uint16_t i = 0; i < n_ent; ++i) {
        const auto ent = jl_crypt(ufw.subspan(0x40u + static_cast<size_t>(i) * 0x50u, 0x50u), 0xFFFFu);
        UfwEntryInfo info{};
        info.type = ent[0];
        info.index = le16(ent.data() + 2);
        info.declared_crc16 = le16(ent.data() + 4);
        info.data_offset = le32(ent.data() + 8);
        info.data_length = le32(ent.data() + 12);
        info.padded_length = le32(ent.data() + 16);
        info.enc_offset = le32(ent.data() + 20);
        info.enc_length = le32(ent.data() + 24);
        info.flash_addr = le32(ent.data() + 28);
        info.name = extract_cstr(ent.data() + 0x40, 16);

        if (static_cast<uint64_t>(info.data_offset) + info.padded_length > ufw.size() ||
            info.data_length > info.padded_length) {
            return Result<UfwVerificationReport>::failure(
                ErrorCode::UfwInvalid, "UFW entry out of bounds: " + info.name);
        }

        if ((info.name == "ANCIF" || info.name == "ANCIF1") && info.type == 0x32u) {
            any_ancif_overwrite = true;
        }

        if (info.type == 0xFFu && info.name == "tail.bin") {
            if (info.data_length < 0x36u) {
                return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "tail.bin too short");
            }
            const auto tail = ufw.subspan(info.data_offset, info.data_length);
            static constexpr std::array<uint8_t, 6> kTailMagic = {0x13, 0x92, 0x65, 0x36, 0x73, 0x42};
            if (!std::equal(kTailMagic.begin(), kTailMagic.end(), tail.begin() + 0x22)) {
                return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "tail.bin magic mismatch");
            }
            chip_key = derive_jieli_chip_key(tail.subspan(0, 32));
            found_tail = true;
        }
        report.entries.push_back(std::move(info));
    }

    if (!found_tail || chip_key == 0) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "Failed to derive chip_key from tail.bin");
    }
    report.derived_chip_key = chip_key;
    report.preserves_ancif = !any_ancif_overwrite;

    // 3. Verify every entry CRC16 and collect flash.bin / flash2.bin
    std::span<const uint8_t> flash1_raw{};
    std::span<const uint8_t> flash2_raw{};

    for (auto& info : report.entries) {
        std::vector<uint8_t> buf(
            ufw.begin() + static_cast<std::ptrdiff_t>(info.data_offset),
            ufw.begin() + static_cast<std::ptrdiff_t>(info.data_offset + info.padded_length));
        if (info.enc_length > 0) {
            if (static_cast<uint64_t>(info.enc_offset) + info.enc_length > buf.size()) {
                return Result<UfwVerificationReport>::failure(
                    ErrorCode::UfwInvalid, "Encrypted slice exceeds entry bounds: " + info.name);
            }
            const auto dec = jl_sector_crypt(
                std::span<const uint8_t>(buf).subspan(info.enc_offset, info.enc_length),
                chip_key,
                info.data_offset);
            std::copy(dec.begin(), dec.end(), buf.begin() + static_cast<std::ptrdiff_t>(info.enc_offset));
        }
        info.computed_crc16 = crc16_xmodem(std::span<const uint8_t>(buf).subspan(0, info.data_length));
        info.crc_valid = (info.computed_crc16 == info.declared_crc16);
        if (!info.crc_valid) {
            return Result<UfwVerificationReport>::failure(
                ErrorCode::UfwInvalid, "Entry CRC16 mismatch on " + info.name);
        }
        if (info.name == "flash.bin") {
            flash1_raw = ufw.subspan(info.data_offset, info.data_length);
        } else if (info.name == "flash2.bin") {
            flash2_raw = ufw.subspan(info.data_offset, info.data_length);
        }
    }

    if (flash1_raw.empty()) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "Missing flash.bin in JLUFW");
    }

    auto b1 = verify_flash_bank("flash.bin", flash1_raw, chip_key);
    if (!b1.ok()) {
        return Result<UfwVerificationReport>::failure(b1.error.code, b1.error.message);
    }
    report.flash_banks.push_back(b1.value->first);

    if (!flash2_raw.empty()) {
        auto b2 = verify_flash_bank("flash2.bin", flash2_raw, chip_key);
        if (!b2.ok()) {
            return Result<UfwVerificationReport>::failure(b2.error.code, b2.error.message);
        }
        report.flash_banks.push_back(b2.value->first);

        const uint32_t el = b1.value->first.h1000.bank_length;
        if (b2.value->first.h1000.bank_length == el &&
            std::equal(b1.value->second.begin(), b1.value->second.begin() + el, b2.value->second.begin())) {
            report.flash_banks_identical = true;
        } else {
            return Result<UfwVerificationReport>::failure(
                ErrorCode::UfwInvalid, "flash.bin and flash2.bin decrypted bank images differ");
        }
    } else {
        report.flash_banks_identical = true;
    }

    report.valid = true;
    char sum[256]{};
    const auto& h1 = report.flash_banks.front().h1000;
    std::snprintf(sum, sizeof(sum),
                  "Verified %s JLUFW v%u (%zu B, key=0x%04x, %zu entries, h1000 len=0x%06x ed=0x%04x ecrc=0x%04x%s)",
                  report.chip_name.c_str(),
                  static_cast<unsigned>(report.ufw_version),
                  report.file_size,
                  static_cast<unsigned>(report.derived_chip_key),
                  report.entries.size(),
                  static_cast<unsigned>(h1.bank_length),
                  static_cast<unsigned>(h1.plaintext_crc16),
                  static_cast<unsigned>(h1.ciphertext_crc16),
                  report.preserves_ancif ? ", preserve_ancif" : "");
    report.summary = sum;
    return Result<UfwVerificationReport>::success(std::move(report));
}

Result<UfwVerificationReport> UfwVerifier::verify_file(std::string_view file_path) {
    std::ifstream ifs(std::string(file_path), std::ios::binary | std::ios::ate);
    if (!ifs) {
        return Result<UfwVerificationReport>::failure(
            ErrorCode::InvalidArgument, "Unable to open .ufw file: " + std::string(file_path));
    }
    const auto size = ifs.tellg();
    if (size <= 0) {
        return Result<UfwVerificationReport>::failure(ErrorCode::UfwInvalid, "Empty .ufw file");
    }
    std::vector<uint8_t> data(static_cast<size_t>(size));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char*>(data.data()), size)) {
        return Result<UfwVerificationReport>::failure(ErrorCode::TransportError, "Failed reading .ufw bytes");
    }
    return verify_bytes(data);
}

} // namespace phon
