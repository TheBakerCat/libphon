/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "crypto_hash.hpp"
#include "phon/ufw.hpp"
#include "phon/proto/gatt_wire.h"

#include <array>
#include <cstring>

namespace phon {

uint16_t crc16_xmodem(std::span<const uint8_t> data, uint16_t init) noexcept {
    return phon_crc16_xmodem_update(init, data.data(), data.size());
}

std::vector<uint8_t> jl_crypt(std::span<const uint8_t> data, uint16_t key) {
    std::vector<uint8_t> out(data.size());
    uint16_t k = key;
    for (size_t i = 0; i < data.size(); ++i) {
        out[i] = static_cast<uint8_t>(data[i] ^ (k & 0xFFu));
        k = static_cast<uint16_t>((k << 1u) ^ (((k & 0x8000u) != 0) ? 0x1021u : 0u));
    }
    return out;
}

std::vector<uint8_t> jl_sector_crypt(std::span<const uint8_t> data, uint16_t chip_key, uint32_t base_addr) {
    std::vector<uint8_t> out(data.size());
    for (size_t off = 0; off < data.size(); off += 0x20u) {
        const size_t chunk_len = (off + 0x20u <= data.size()) ? 0x20u : (data.size() - off);
        const uint16_t k0 = static_cast<uint16_t>(
            (chip_key ^ (((base_addr + static_cast<uint32_t>(off)) >> 2u) & 0xFFFFu)) & 0xFFFFu);
        uint16_t k = k0;
        for (size_t i = 0; i < chunk_len; ++i) {
            out[off + i] = static_cast<uint8_t>(data[off + i] ^ (k & 0xFFu));
            k = static_cast<uint16_t>((k << 1u) ^ (((k & 0x8000u) != 0) ? 0x1021u : 0u));
        }
    }
    return out;
}

uint16_t derive_jieli_chip_key(std::span<const uint8_t> tail_32) noexcept {
    if (tail_32.size() < 32) {
        return 0;
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < 16; ++i) {
        sum += tail_32[i];
    }
    const uint8_t low = static_cast<uint8_t>(sum & 0xFFu);
    uint8_t thr = low;
    if (low > 0xDFu) {
        thr = 0xAAu;
    } else if (low < 0x11u) {
        thr = 0x55u;
    }

    uint16_t res = 0;
    for (size_t i = 0; i < 16; ++i) {
        if (thr > static_cast<uint8_t>(tail_32[i] ^ tail_32[31 - i])) {
            res |= static_cast<uint16_t>(1u << (15u - i));
        }
    }
    return res;
}

namespace {

std::string bytes_to_hex(std::span<const uint8_t> bytes) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(bytes.size() * 2);
    for (const uint8_t b : bytes) {
        out.push_back(kHex[(b >> 4u) & 0x0Fu]);
        out.push_back(kHex[b & 0x0Fu]);
    }
    return out;
}

constexpr uint32_t rotr32(uint32_t x, uint32_t n) noexcept {
    return (x >> n) | (x << (32u - n));
}

constexpr uint32_t rotl32(uint32_t x, uint32_t n) noexcept {
    return (x << n) | (x >> (32u - n));
}

} // namespace

std::array<uint8_t, 32> sha256_bytes(std::span<const uint8_t> data) {
    static constexpr std::array<uint32_t, 64> kK = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfc,  0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
    };

    std::array<uint32_t, 8> h = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };

    auto process_block = [&](const uint8_t block[64]) {
        std::array<uint32_t, 64> w{};
        for (size_t i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24u) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16u) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8u) |
                   static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (size_t i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3u);
            const uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10u);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
        for (size_t i = 0; i < 64; ++i) {
            const uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = hh + S1 + ch + kK[i] + w[i];
            const uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = S0 + maj;
            hh = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    };

    size_t offset = 0;
    while (offset + 64 <= data.size()) {
        process_block(data.data() + offset);
        offset += 64;
    }

    uint8_t tail[128]{};
    const size_t rem = data.size() - offset;
    if (rem > 0) {
        std::memcpy(tail, data.data() + offset, rem);
    }
    tail[rem] = 0x80u;
    const size_t pad_blocks = (rem < 56) ? 1 : 2;
    const uint64_t bit_len = static_cast<uint64_t>(data.size()) * 8ull;
    for (size_t i = 0; i < 8; ++i) {
        tail[pad_blocks * 64 - 8 + i] = static_cast<uint8_t>((bit_len >> (56u - i * 8u)) & 0xFFu);
    }
    process_block(tail);
    if (pad_blocks == 2) {
        process_block(tail + 64);
    }

    std::array<uint8_t, 32> digest{};
    for (size_t i = 0; i < 8; ++i) {
        digest[i * 4] = static_cast<uint8_t>((h[i] >> 24u) & 0xFFu);
        digest[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16u) & 0xFFu);
        digest[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8u) & 0xFFu);
        digest[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFFu);
    }
    return digest;
}

std::string sha256_hex(std::span<const uint8_t> data) {
    return bytes_to_hex(sha256_bytes(data));
}

std::string md5_hex(std::span<const uint8_t> data) {
    static constexpr std::array<uint32_t, 64> kS = {
        7,12,17,22, 7,12,17,22, 7,12,17,22, 7,12,17,22,
        5, 9,14,20, 5, 9,14,20, 5, 9,14,20, 5, 9,14,20,
        4,11,16,23, 4,11,16,23, 4,11,16,23, 4,11,16,23,
        6,10,15,21, 6,10,15,21, 6,10,15,21, 6,10,15,21
    };
    static constexpr std::array<uint32_t, 64> kT = {
        0xd76aa478u,0xe8c7b756u,0x242070dbu,0xc1bdceeeu,0xf57c0fafu,0x4787c62au,0xa8304613u,0xfd469501u,
        0x698098d8u,0x8b44f7afu,0xffff5bb1u,0x895cd7beu,0x6b901122u,0xfd987193u,0xa679438eu,0x49b40821u,
        0xf61e2562u,0xc040b340u,0x265e5a51u,0xe9b6c7aau,0xd62f105du,0x02441453u,0xd8a1e681u,0xe7d3fbc8u,
        0x21e1cde6u,0xc33707d6u,0xf4d50d87u,0x455a14edu,0xa9e3e905u,0xfcefa3f8u,0x676f02d9u,0x8d2a4c8au,
        0xfffa3942u,0x8771f681u,0x6d9d6122u,0xfde5380cu,0xa4beea44u,0x4bdecfa9u,0xf6bb4b60u,0xbebfbc70u,
        0x289b7ec6u,0xeaa127fau,0xd4ef3085u,0x04881d05u,0xd9d4d039u,0xe6db99e5u,0x1fa27cf8u,0xc4ac5665u,
        0xf4292244u,0x432aff97u,0xab9423a7u,0xfc93a039u,0x655b59c3u,0x8f0ccc92u,0xffeff47du,0x85845dd1u,
        0x6fa87e4fu,0xfe2ce6e0u,0xa3014314u,0x4e0811a1u,0xf7537e82u,0xbd3af235u,0x2ad7d2bbu,0xeb86d391u
    };

    uint32_t a0 = 0x67452301u;
    uint32_t b0 = 0xefcdab89u;
    uint32_t c0 = 0x98badcfeu;
    uint32_t d0 = 0x10325476u;

    auto process_block = [&](const uint8_t block[64]) {
        std::array<uint32_t, 16> m{};
        for (size_t i = 0; i < 16; ++i) {
            m[i] = static_cast<uint32_t>(block[i * 4]) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 8u) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 16u) |
                   (static_cast<uint32_t>(block[i * 4 + 3]) << 24u);
        }
        uint32_t A = a0, B = b0, C = c0, D = d0;
        for (uint32_t i = 0; i < 64; ++i) {
            uint32_t F = 0;
            uint32_t g = 0;
            if (i < 16) {
                F = (B & C) | ((~B) & D);
                g = i;
            } else if (i < 32) {
                F = (D & B) | ((~D) & C);
                g = (5u * i + 1u) % 16u;
            } else if (i < 48) {
                F = B ^ C ^ D;
                g = (3u * i + 5u) % 16u;
            } else {
                F = C ^ (B | (~D));
                g = (7u * i) % 16u;
            }
            F = F + A + kT[i] + m[g];
            A = D;
            D = C;
            C = B;
            B = B + rotl32(F, kS[i]);
        }
        a0 += A; b0 += B; c0 += C; d0 += D;
    };

    size_t offset = 0;
    while (offset + 64 <= data.size()) {
        process_block(data.data() + offset);
        offset += 64;
    }

    uint8_t tail[128]{};
    const size_t rem = data.size() - offset;
    if (rem > 0) {
        std::memcpy(tail, data.data() + offset, rem);
    }
    tail[rem] = 0x80u;
    const size_t pad_blocks = (rem < 56) ? 1 : 2;
    const uint64_t bit_len = static_cast<uint64_t>(data.size()) * 8ull;
    for (size_t i = 0; i < 8; ++i) {
        tail[pad_blocks * 64 - 8 + i] = static_cast<uint8_t>((bit_len >> (i * 8u)) & 0xFFu);
    }
    process_block(tail);
    if (pad_blocks == 2) {
        process_block(tail + 64);
    }

    const std::array<uint32_t, 4> words = {a0, b0, c0, d0};
    std::array<uint8_t, 16> digest{};
    for (size_t i = 0; i < 4; ++i) {
        digest[i * 4] = static_cast<uint8_t>(words[i] & 0xFFu);
        digest[i * 4 + 1] = static_cast<uint8_t>((words[i] >> 8u) & 0xFFu);
        digest[i * 4 + 2] = static_cast<uint8_t>((words[i] >> 16u) & 0xFFu);
        digest[i * 4 + 3] = static_cast<uint8_t>((words[i] >> 24u) & 0xFFu);
    }
    return bytes_to_hex(digest);
}

namespace detail {

namespace {

static constexpr std::array<uint8_t, 256> kSbox = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

constexpr uint8_t xtime(uint8_t x) noexcept {
    return static_cast<uint8_t>((x << 1u) ^ (((x & 0x80u) != 0) ? 0x1Bu : 0x00u));
}

} // namespace

void aes128_encrypt_block(
    std::span<const uint8_t, 16> key,
    std::span<const uint8_t, 16> in,
    std::span<uint8_t, 16> out) noexcept {
    static constexpr std::array<uint8_t, 10> kRcon = {
        0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1B, 0x36
    };

    std::array<uint8_t, 176> round_keys{};
    std::memcpy(round_keys.data(), key.data(), 16);

    for (size_t i = 4; i < 44; ++i) {
        uint8_t temp[4] = {
            round_keys[(i - 1) * 4 + 0],
            round_keys[(i - 1) * 4 + 1],
            round_keys[(i - 1) * 4 + 2],
            round_keys[(i - 1) * 4 + 3]
        };
        if (i % 4 == 0) {
            const uint8_t t = temp[0];
            temp[0] = kSbox[temp[1]] ^ kRcon[i / 4 - 1];
            temp[1] = kSbox[temp[2]];
            temp[2] = kSbox[temp[3]];
            temp[3] = kSbox[t];
        }
        for (size_t j = 0; j < 4; ++j) {
            round_keys[i * 4 + j] = round_keys[(i - 4) * 4 + j] ^ temp[j];
        }
    }

    std::array<uint8_t, 16> s{};
    for (size_t i = 0; i < 16; ++i) {
        s[i] = in[i] ^ round_keys[i];
    }

    for (size_t round = 1; round <= 10; ++round) {
        for (size_t i = 0; i < 16; ++i) {
            s[i] = kSbox[s[i]];
        }
        // ShiftRows
        uint8_t t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;

        if (round < 10) {
            for (size_t col = 0; col < 4; ++col) {
                const size_t idx = col * 4;
                const uint8_t a0 = s[idx], a1 = s[idx + 1], a2 = s[idx + 2], a3 = s[idx + 3];
                const uint8_t xr = a0 ^ a1 ^ a2 ^ a3;
                s[idx + 0] ^= xr ^ xtime(a0 ^ a1);
                s[idx + 1] ^= xr ^ xtime(a1 ^ a2);
                s[idx + 2] ^= xr ^ xtime(a2 ^ a3);
                s[idx + 3] ^= xr ^ xtime(a3 ^ a0);
            }
        }
        for (size_t i = 0; i < 16; ++i) {
            s[i] ^= round_keys[round * 16 + i];
        }
    }

    std::memcpy(out.data(), s.data(), 16);
}

} // namespace detail

} // namespace phon
