/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <array>
#include <cstdint>
#include <span>

namespace phon::detail {

void aes128_encrypt_block(
    std::span<const uint8_t, 16> key,
    std::span<const uint8_t, 16> in,
    std::span<uint8_t, 16> out) noexcept;

} // namespace phon::detail
