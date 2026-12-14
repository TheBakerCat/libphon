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
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

[[nodiscard]] uint16_t crc16_xmodem(std::span<const uint8_t> data, uint16_t init = 0x0000) noexcept;
[[nodiscard]] std::vector<uint8_t> jl_crypt(std::span<const uint8_t> data, uint16_t key = 0xFFFF);
[[nodiscard]] std::vector<uint8_t> jl_sector_crypt(std::span<const uint8_t> data, uint16_t chip_key, uint32_t base_addr = 0);
[[nodiscard]] uint16_t derive_jieli_chip_key(std::span<const uint8_t> tail_32) noexcept;

[[nodiscard]] std::array<uint8_t, 32> sha256_bytes(std::span<const uint8_t> data);
[[nodiscard]] std::string sha256_hex(std::span<const uint8_t> data);
[[nodiscard]] std::string md5_hex(std::span<const uint8_t> data);

struct UfwEntryInfo {
    uint16_t index = 0;
    uint8_t type = 0;
    uint16_t declared_crc16 = 0;
    uint16_t computed_crc16 = 0;
    uint32_t data_offset = 0;
    uint32_t data_length = 0;
    uint32_t padded_length = 0;
    uint32_t enc_offset = 0;
    uint32_t enc_length = 0;
    uint32_t flash_addr = 0;
    std::string name;
    bool crc_valid = false;
};

// Decrypted raw_flash[0x1000:0x1020] Bank Image Descriptor (h1000)
struct UfwBankDescriptorH1000 {
    uint16_t header_crc16 = 0;      // +0x00: eh == crc16_xmodem(h1000[2:0x20])
    uint16_t plaintext_crc16 = 0;   // +0x02: ed == crc16_xmodem(bank[0:bank_length])
    uint16_t ciphertext_crc16 = 0;  // +0x04: ecrc == crc16_xmodem(raw_flash[0x1020:0x1020+bank_length])
    uint16_t sequence = 0;          // +0x06: seq (e.g. 0xFFFF in stock .ufw)
    uint32_t bank_length = 0;       // +0x08: el (0x000EB594 = 963,988 B on S40)
    bool header_crc_valid = false;
    bool plaintext_crc_valid = false;
    bool ciphertext_crc_valid = false;
};

struct UfwFlashBankReport {
    std::string name;
    bool root_header_valid = false;
    bool root_entries_valid = false;
    UfwBankDescriptorH1000 h1000{};
    uint32_t app_area_length = 0;
    uint16_t app_area_dcrc = 0;
    bool app_area_valid = false;
    uint32_t app_bin_length = 0;
    uint16_t app_bin_dcrc = 0;
    bool app_bin_valid = false;
    bool inline_jlfs_valid = false;
};

struct UfwVerificationReport {
    bool valid = false;
    size_t file_size = 0;
    std::string sha256;
    std::string md5;
    std::string chip_name;
    uint16_t ufw_version = 0;
    uint16_t header_crc16 = 0;
    uint16_t directory_crc16 = 0;
    uint16_t derived_chip_key = 0;
    bool has_jlufw_trailer = false;
    bool preserves_ancif = false; // True when ANCIF/ANCIF1 type byte is cleared (0x00) instead of 0x32
    bool flash_banks_identical = false;
    std::vector<UfwEntryInfo> entries;
    std::vector<UfwFlashBankReport> flash_banks;
    std::string summary;
};

class UfwVerifier {
public:
    [[nodiscard]] static Result<UfwVerificationReport> verify_bytes(std::span<const uint8_t> ufw_bytes);
    [[nodiscard]] static Result<UfwVerificationReport> verify_file(std::string_view file_path);
};

} // namespace phon

#endif // __cplusplus
