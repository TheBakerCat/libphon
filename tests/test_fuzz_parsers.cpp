/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "cphon/c_api.h"
#include "phon/phon.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

void link_fuzz_parser_tests() {}

using namespace phon;

namespace {

struct Rng64 {
    uint64_t state;
    uint64_t next() {
        uint64_t x = state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state = x;
        return x * 2685821657736338717ULL;
    }
    uint32_t u32() { return static_cast<uint32_t>(next() >> 32); }
};

void fill_rand(Rng64& r, std::vector<uint8_t>& v) {
    for (auto& b : v) {
        b = static_cast<uint8_t>(r.u32() & 0xFFu);
    }
}

} // namespace

PHON_TEST(fuzz_haylou_stream_framer_10k) {
    Rng64 r{0x9E3779B97F4A7C15ULL};
    OpenHaylouStreamFramer framer;
    DeviceState state{};

    for (uint32_t it = 0; it < 10000; ++it) {
        if ((it % 25u) == 0u) {
            framer.reset();
        }
        const size_t n = static_cast<size_t>(r.u32() % 640u);
        std::vector<uint8_t> chunk(n);
        fill_rand(r, chunk);

        if (n >= 16u && (it & 3u) == 0u) {
            // Valid AA BB CC / DD EE FF framing with fuzzed opcode/inner_len/payload
            chunk[0] = 0xAA; chunk[1] = 0xBB; chunk[2] = 0xCC;
            const uint16_t inner = static_cast<uint16_t>(r.u32() % 1024u);
            chunk[5] = static_cast<uint8_t>((inner >> 8) & 0xFFu);
            chunk[6] = static_cast<uint8_t>(inner & 0xFFu);
            chunk[n - 3] = 0xDD; chunk[n - 2] = 0xEE; chunk[n - 1] = 0xFF;
        }

        // Random small splits
        size_t off = 0;
        while (off < chunk.size()) {
            size_t step = static_cast<size_t>((r.u32() % 17u) + 1u);
            if (step > chunk.size() - off) step = chunk.size() - off;
            framer.push_bytes(std::span<const uint8_t>(chunk.data() + off, step));
            off += step;
            while (auto frame = framer.pop_frame()) {
                (void)apply_inbound_frame_to_state(*frame, state);
            }
        }
        (void)decode_frame(chunk);
        PHON_CHECK(framer.buffered_bytes() < 65536u);
    }
}

PHON_TEST(fuzz_autoeq_and_peq_parsers_10k) {
    Rng64 r{0xA5A55A5AF0F00F0FULL};
    static const char* kTokens[] = {
        "Name: FuzzEq\n", "Preamp: NaN dB\n", "Preamp: inf dB\n", "Preamp: -999 dB\n",
        "Filter 1: ON PK Fc 1000 Hz Gain 3.5 dB Q 1.41\n",
        "Filter 2: ON LSC Fc 0 Hz Gain nan dB Q -inf\n",
        "Filter 3: OFF HPQ Fc 999999 Hz Q 0.0\n",
        "{", "}", "\"filters\": [", "{\"frequency\": 1000, \"gain\": 2.0, \"q\": 1.0, \"type\": \"PK\"},",
        "\"preamp\": \"NaN\"", "[]", ",,,,", "\x00\x01\xff", "Filter 99: ON PK Fc 100 Hz Gain 1 dB Q 1\n"
    };

    for (uint32_t it = 0; it < 10000; ++it) {
        std::string text;
        const uint32_t pieces = (r.u32() % 24u) + 1u;
        for (uint32_t p = 0; p < pieces; ++p) {
            if ((r.u32() & 3u) == 0u) {
                char num[32];
                std::snprintf(num, sizeof(num), " %d.%u ", static_cast<int>(r.u32() % 2000) - 1000, r.u32() % 100u);
                text += num;
            } else {
                text += kTokens[r.u32() % (sizeof(kTokens) / sizeof(kTokens[0]))];
            }
        }
        if ((it % 200u) == 0u) {
            // > 64 valid AutoEQ lines
            text = "Preamp: -3.0 dB\n";
            for (int b = 1; b <= 96; ++b) {
                text += "Filter " + std::to_string(b) + ": ON PK Fc " + std::to_string(20 + b * 150) +
                        " Hz Gain 2.5 dB Q 2.0\n";
            }
        }
        auto res = parse_autoeq_preset(text, kPeqStudioMaxBands);
        if (res.ok()) {
            PHON_CHECK(res.value->bands.size() <= kPeqStudioMaxBands);
            PHON_CHECK(std::isfinite(res.value->preamp_db));
            PHON_CHECK(std::isfinite(res.value->recommended_preamp_db));
            const float auto_pre = compute_auto_preamp_db(res.value->bands, 48000.0f);
            PHON_CHECK(std::isfinite(auto_pre));
        }
        (void)parse_autoeq_parametric_txt(text, kPeqStudioMaxBands);
        (void)parse_autoeq_json(text, kPeqStudioMaxBands);
        (void)commands::parse_custom_eq_csv(text);
    }
}

PHON_TEST(fuzz_phon_adv_telem_crash_ufw_10k) {
    Rng64 r{0x0123456789ABCDEFULL};
    for (uint32_t it = 0; it < 10000; ++it) {
        const size_t n = static_cast<size_t>(r.u32() % 512u);
        std::vector<uint8_t> buf(n);
        fill_rand(r, buf);

        (void)parse_phon_advertisement(buf, (it & 1u) != 0u, (it & 2u) ? "Phon-S40" : "");
        (void)decode_smart_anc_telemetry(buf);
        (void)decode_multipoint_state(buf);
        (void)decode_crash_slot(buf, static_cast<uint8_t>(it));
        if ((it & 7u) == 0u) {
            if (n >= 8u && (it & 16u) == 0u) {
                const uint32_t magic = kCrashRecordMagic;
                std::memcpy(buf.data(), &magic, 4);
            }
            (void)decode_crash_slots(buf);
            (void)decode_crash_dump(buf);
        }
        (void)verify_phonota_bytes(buf);
        (void)UfwVerifier::verify_bytes(buf);
    }
}

PHON_TEST(stage1_c_api_error_thread_safety_and_null_guards) {
    phon_transport_t* tp = phon_transport_create_simulated_s40();
    PHON_REQUIRE(tp != nullptr);
    phon_openhaylou_client_t* client = phon_openhaylou_client_create(tp);
    PHON_REQUIRE(client != nullptr);
    PHON_CHECK(std::strcmp(phon_openhaylou_client_last_error(nullptr), "Null client handle") == 0);
    PHON_CHECK(phon_gatt_connect(nullptr, nullptr) == PHON_ERR_INVALID_ARG);

    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([client]() {
            for (int i = 0; i < 100; ++i) {
                (void)phon_openhaylou_client_connect(client, nullptr, 0, false);
                const char* err = phon_openhaylou_client_last_error(client);
                PHON_CHECK(err != nullptr);
            }
        });
    }
    for (auto& th : threads) th.join();

    phon_openhaylou_client_destroy(client);
    phon_transport_destroy(tp);
}
