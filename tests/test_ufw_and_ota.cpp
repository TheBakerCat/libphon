/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "phon/phon.hpp"

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>

void link_ufw_ota_tests() {}

using namespace phon;

namespace {

void write_le16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
}

void write_le32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

// Constructs a self-consistent minimal JLUFW v4 container with valid flash.bin + h1000 + tail.bin
std::vector<uint8_t> build_synthetic_valid_ufw() {
    // 1. Build 64-byte tail.bin with magic 13 92 65 36 73 42 @ +0x22 and "JLUFW\0" @ +0x30
    std::vector<uint8_t> tail(0x40, 0x11u);
    for (size_t i = 0; i < 16; ++i) {
        tail[i] = static_cast<uint8_t>(0x30u + i);
        tail[31 - i] = static_cast<uint8_t>((i % 2 == 0) ? 0x30u : 0xFFu);
    }
    const std::array<uint8_t, 6> magic = {0x13, 0x92, 0x65, 0x36, 0x73, 0x42};
    std::memcpy(tail.data() + 0x22, magic.data(), 6);
    std::memcpy(tail.data() + 0x30, "JLUFW\0", 6);
    const uint16_t chip_key = derive_jieli_chip_key(std::span<const uint8_t>(tail.data(), 32));

    // 2. Build plaintext bank (0x100 bytes): app_area_head [0x00:0x20], app.bin hdr [0x20:0x40], code [0x40:0x100]
    std::vector<uint8_t> bank_plain(0x100, 0xA5u);
    std::memset(bank_plain.data(), 0, 0x40);
    // app.bin JLFS descriptor @ 0x20
    write_le32(bank_plain.data() + 0x24, 0x40u); // ap_addr
    write_le32(bank_plain.data() + 0x28, 0xC0u); // ap_len
    std::memcpy(bank_plain.data() + 0x30, "app.bin", 7);
    const uint16_t ap_dcrc = crc16_xmodem(std::span<const uint8_t>(bank_plain).subspan(0x40, 0xC0));
    write_le16(bank_plain.data() + 0x22, ap_dcrc);
    write_le16(bank_plain.data() + 0x20, crc16_xmodem(std::span<const uint8_t>(bank_plain).subspan(0x22, 0x1E)));

    // app_area_head @ 0x00
    write_le32(bank_plain.data() + 0x08, 0x100u); // ah_len
    std::memcpy(bank_plain.data() + 0x10, "app_area_head", 13);
    const uint16_t ah_dcrc = crc16_xmodem(std::span<const uint8_t>(bank_plain).subspan(0x20, 0xE0));
    write_le16(bank_plain.data() + 0x02, ah_dcrc);
    write_le16(bank_plain.data() + 0x00, crc16_xmodem(std::span<const uint8_t>(bank_plain).subspan(0x02, 0x1E)));

    const auto bank_enc = jl_sector_crypt(bank_plain, chip_key, 0u);

    // 3. Build raw flash.bin (0x1020 + 0x100 = 0x1120 bytes)
    std::vector<uint8_t> raw_flash(0x1120, 0xFFu);
    // Root header [0x00:0x20] + 5 root entries [0x20:0xC0]
    for (size_t off = 0; off < 0xC0; off += 0x20) {
        std::vector<uint8_t> blk(0x20, 0);
        if (off >= 0x20) {
            std::memcpy(blk.data() + 16, "entry", 5);
        }
        write_le16(blk.data(), crc16_xmodem(std::span<const uint8_t>(blk).subspan(2, 0x1E)));
        const auto enc_blk = jl_crypt(blk, 0xFFFFu);
        std::copy(enc_blk.begin(), enc_blk.end(), raw_flash.begin() + static_cast<std::ptrdiff_t>(off));
    }

    // Copy encrypted bank @ 0x1020
    std::copy(bank_enc.begin(), bank_enc.end(), raw_flash.begin() + 0x1020);

    // Populate h1000 @ [0x1000:0x1020]
    std::vector<uint8_t> h1000(0x20, 0xFFu);
    write_le16(h1000.data() + 0x02, crc16_xmodem(bank_plain)); // ed
    write_le16(h1000.data() + 0x04, crc16_xmodem(bank_enc));   // ecrc
    write_le16(h1000.data() + 0x06, 0xFFFFu);                  // seq
    write_le32(h1000.data() + 0x08, static_cast<uint32_t>(bank_plain.size())); // el
    write_le16(h1000.data() + 0x00, crc16_xmodem(std::span<const uint8_t>(h1000).subspan(2, 0x1E))); // eh
    const auto raw_h1000 = jl_crypt(h1000, 0xFFFFu);
    std::copy(raw_h1000.begin(), raw_h1000.end(), raw_flash.begin() + 0x1000);

    // 4. Assemble JLUFW with 2 entries: [0] flash.bin @ 0x200, [1] tail.bin @ 0x1320
    const uint32_t flash_off = 0x200u;
    const uint32_t tail_off = flash_off + static_cast<uint32_t>(raw_flash.size());
    const uint32_t total_len = tail_off + static_cast<uint32_t>(tail.size());
    std::vector<uint8_t> ufw(total_len, 0u);
    std::copy(raw_flash.begin(), raw_flash.end(), ufw.begin() + flash_off);
    std::copy(tail.begin(), tail.end(), ufw.begin() + tail_off);

    auto write_dir_entry = [&](size_t idx, uint8_t type, uint32_t doff, const std::vector<uint8_t>& blob, const char* name) {
        std::vector<uint8_t> e(0x50, 0u);
        e[0] = type;
        write_le16(e.data() + 2, static_cast<uint16_t>(idx));
        write_le16(e.data() + 4, crc16_xmodem(blob));
        write_le32(e.data() + 8, doff);
        write_le32(e.data() + 12, static_cast<uint32_t>(blob.size()));
        write_le32(e.data() + 16, static_cast<uint32_t>(blob.size()));
        std::memcpy(e.data() + 0x40, name, std::strlen(name));
        const auto enc_e = jl_crypt(e, 0xFFFFu);
        std::copy(enc_e.begin(), enc_e.end(), ufw.begin() + 0x40 + static_cast<std::ptrdiff_t>(idx * 0x50u));
    };
    write_dir_entry(0, 0x00, flash_off, raw_flash, "flash.bin");
    write_dir_entry(1, 0xFF, tail_off, tail, "tail.bin");

    std::vector<uint8_t> hdr(0x40, 0u);
    write_le16(hdr.data() + 2, crc16_xmodem(std::span<const uint8_t>(ufw).subspan(0x40, 2 * 0x50u)));
    write_le32(hdr.data() + 4, total_len);
    write_le16(hdr.data() + 8, 2u);
    write_le16(hdr.data() + 10, 4u);
    write_le32(hdr.data() + 12, flash_off);
    std::memcpy(hdr.data() + 16, "JL708N", 6);
    write_le16(hdr.data() + 0, crc16_xmodem(std::span<const uint8_t>(hdr).subspan(2, 0x3E)));
    const auto enc_hdr = jl_crypt(hdr, 0xFFFFu);
    std::copy(enc_hdr.begin(), enc_hdr.end(), ufw.begin());
    return ufw;
}

} // namespace

PHON_TEST(real_s40_stock_ufw_read_only_verification) {
    const char* ufw_dir = std::getenv("PHON_TEST_UFW_DIR");
    if (!ufw_dir || ufw_dir[0] == '\0') {
        return; // Optional stock .ufw verification when PHON_TEST_UFW_DIR is configured
    }
    const std::filesystem::path base_dir(ufw_dir);
    const std::filesystem::path stock_path = base_dir / "update_s40_1030.ufw";
    if (!std::filesystem::exists(stock_path)) {
        return; // Read-only check when stock firmware file is present
    }

    auto res = UfwVerifier::verify_file(stock_path.string());
    PHON_REQUIRE(res.ok());
    const auto& rep = *res.value;
    PHON_CHECK(rep.valid);
    PHON_CHECK(rep.file_size == 2131168u);
    PHON_CHECK(rep.md5 == "b3c4f50edf84426144fa1689de76e76b");
    PHON_CHECK(rep.sha256 == "af3d0f9e6abe6c05d72fdf1bc2e6c3175ee607bd07311ceaaeca88da2a59b92c");
    PHON_CHECK(rep.chip_name == "JL708N");
    PHON_CHECK(rep.derived_chip_key == 0x3496u);
    PHON_CHECK(rep.entries.size() == 13u);
    PHON_CHECK(rep.flash_banks.size() == 2u);
    PHON_CHECK(rep.flash_banks_identical);
    PHON_CHECK(!rep.preserves_ancif); // Stock has ANCIF type 0x32

    // Verify exact STATIC_CONFIRMED stock h1000 values from brief!
    const auto& h1000 = rep.flash_banks[0].h1000;
    PHON_CHECK(h1000.header_crc16 == 0x55dfu);
    PHON_CHECK(h1000.plaintext_crc16 == 0xc40cu);
    PHON_CHECK(h1000.ciphertext_crc16 == 0x0f37u);
    PHON_CHECK(h1000.bank_length == 0x000eb594u);
    PHON_CHECK(h1000.header_crc_valid && h1000.plaintext_crc_valid && h1000.ciphertext_crc_valid);

    // Also read-only verify patched preserve_ancif .ufw if present
    const std::filesystem::path patched_path =
        base_dir / "patched/update_s40_1030_eqfix_preserve_ancif.ufw";
    if (std::filesystem::exists(patched_path)) {
        auto pres = UfwVerifier::verify_file(patched_path.string());
        PHON_REQUIRE(pres.ok());
        PHON_CHECK(pres.value->valid);
        PHON_CHECK(pres.value->preserves_ancif);
        PHON_CHECK(pres.value->flash_banks_identical);
        const auto& ph = pres.value->flash_banks[0].h1000;
        PHON_CHECK(ph.bank_length == 0x000eb594u);
        PHON_CHECK(ph.header_crc_valid && ph.plaintext_crc_valid && ph.ciphertext_crc_valid);
    }
}

PHON_TEST(ufw_tamper_rejection_and_rcsp_ota_with_spp_slot_priming) {
    auto mini_ufw = build_synthetic_valid_ufw();
    auto ok_ver = UfwVerifier::verify_bytes(mini_ufw);
    PHON_REQUIRE(ok_ver.ok());

    // Corrupt a bank ciphertext byte without updating h1000 (reproducing the exact E6 result=1 failure mode!)
    auto bad_ufw = mini_ufw;
    bad_ufw[0x200 + 0x1040] ^= 0xFFu;
    // Even if outer UFW entry CRC were updated, h1000 ecrc catches it; and outer CRC catches raw corruption too
    auto bad_ver = UfwVerifier::verify_bytes(bad_ufw);
    PHON_CHECK(!bad_ver.ok());
    PHON_CHECK(bad_ver.error.code == ErrorCode::UfwInvalid);

    // Full RCSP OTA over SimulatedS40Transport WITH stale _DAT_00441550 + 0x1b bug armed!
    auto sim = std::make_shared<SimulatedS40Transport>();
    sim->set_simulate_stale_spp_slot_bug(true);
    OpenHaylouClient client(sim);
    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());

    // 1. Precondition check: battery < 50% must block OTA before touching flash!
    sim->set_battery_levels(40, 40, 40, 90);
    PHON_REQUIRE(client.refresh_battery().ok());
    auto low_batt_ota = client.run_rcsp_ota(mini_ufw);
    PHON_CHECK(!low_batt_ota.ok());
    PHON_CHECK(low_batt_ota.error.code == ErrorCode::OtaPreconditionFailed);

    // 2. Restore battery to 85% and run full OTA (primes 00001101 SPP slot -> RcspAuth E1test -> 0x03 -> E1..E7!)
    sim->set_battery_levels(85, 85, 85, 95);
    PHON_REQUIRE(client.refresh_battery().ok());

    bool saw_priming = false;
    bool saw_transfer = false;
    auto ota_res = client.run_rcsp_ota(mini_ufw, [&](const OtaProgress& p) {
        if (p.phase == OtaPhase::PrimingSppSlot) saw_priming = true;
        if (p.phase == OtaPhase::TransferringBlocks) saw_transfer = true;
    });
    PHON_REQUIRE(ota_res.ok());
    PHON_CHECK(saw_priming);
    PHON_CHECK(saw_transfer);
    PHON_CHECK(ota_res.value->phase == OtaPhase::Succeeded);
    PHON_CHECK(ota_res.value->last_e6_result == 0x00u);
    PHON_CHECK(ota_res.value->percent >= 99.9f);
}

PHON_TEST(rcsp_auth_salt_coalescing_retry_and_timeout_fidelity) {
    // 1. Verify kDefaultJieliAuthSalt = {0x11, 0x22, 0x33, 0x33, 0x22, 0x11} (libjl_ota_auth.so 0xb160 & app.bin 0x040ccfd9)
    //    AND ground-truth SAFER+-128 (Ar / Ar') E1test vectors verified bit-for-bit against native ARM64 libjl_ota_auth.so!
    const std::array<uint8_t, 6> expected_salt = {0x11, 0x22, 0x33, 0x33, 0x22, 0x11};
    PHON_CHECK(rcsp::kDefaultJieliAuthSalt == expected_salt);

    const std::array<uint8_t, 16> ch_seq = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F
    };
    const std::array<uint8_t, 16> expected_e1_seq = {
        0xE5, 0x80, 0x7E, 0x88, 0x7B, 0xDE, 0x07, 0x63,
        0x0B, 0x4D, 0x0E, 0x71, 0x5B, 0x3E, 0x89, 0x91
    };
    PHON_CHECK(rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, ch_seq) == expected_e1_seq);

    const std::array<uint8_t, 16> expected_e1_default_rand = {
        0x8D, 0xEB, 0xFD, 0xDF, 0x97, 0x92, 0x6E, 0xD3,
        0xBE, 0x22, 0x02, 0xCD, 0x98, 0xE2, 0xF3, 0x73
    };
    PHON_CHECK(
        rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, RcspOtaSession::kDefaultClientRandom) ==
        expected_e1_default_rand);

    // 2. Verify SimulatedS40Transport faithfully reproduces app.bin 0x040418b6:
    //    coalesced [kAuthResetFrame || 0x00 || rand_A] in a single write MUST drop trailing [0x00, rand_A]!
    {
        auto sim = std::make_shared<SimulatedS40Transport>();
        int rx_packets = 0;
        sim->set_rx_callback([&](TransportChannel, std::span<const uint8_t>) { ++rx_packets; });
        PHON_REQUIRE(sim->connect(TransportChannel::JieliRcspSpp, kRedactedMacPlaceholder, kJieliRcspSppUuid).ok());

        std::vector<uint8_t> coalesced(rcsp::kAuthResetFrame.begin(), rcsp::kAuthResetFrame.end());
        coalesced.push_back(0x00u);
        coalesced.insert(coalesced.end(), RcspOtaSession::kDefaultClientRandom.begin(), RcspOtaSession::kDefaultClientRandom.end());
        PHON_REQUIRE(sim->write(TransportChannel::JieliRcspSpp, coalesced).ok());
        PHON_CHECK(rx_packets == 0); // Trailing [0x00, rand_A] dropped just like S40 0x040418b6!

        // Separate 17-byte [0x00, rand_A] write succeeds immediately!
        std::vector<uint8_t> separate_step1 = {0x00u};
        separate_step1.insert(separate_step1.end(), RcspOtaSession::kDefaultClientRandom.begin(), RcspOtaSession::kDefaultClientRandom.end());
        PHON_REQUIRE(sim->write(TransportChannel::JieliRcspSpp, separate_step1).ok());
        PHON_CHECK(rx_packets == 1);
    }

    // 3. Verify RcspOtaSession deferred 80ms challenge, set_device_mac immunity, 3000ms x 2 retries, and bounded timeout
    const auto mini_ufw = build_synthetic_valid_ufw();
    {
        RcspOtaSession sess;
        // Passing arbitrary Bluetooth MAC into legacy set_device_mac MUST NOT clobber {0x11,0x22,0x33,0x33,0x22,0x11}!
        const std::array<uint8_t, 6> bogus_mac = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
        sess.set_device_mac(bogus_mac);

        std::vector<std::vector<uint8_t>> tx_log;
        sess.set_tx_callback([&](std::span<const uint8_t> bytes) {
            tx_log.emplace_back(bytes.begin(), bytes.end());
            return Result<void>::success();
        });
        PHON_REQUIRE(sess.load_and_verify_ufw(mini_ufw, 85u, 1u).ok());
        PHON_REQUIRE(sess.begin_handshake(RcspOtaSession::kDefaultClientRandom, /*defer_initial_challenge=*/true).ok());

        // At t = 0 ms: ONLY 10-byte kAuthResetFrame has been emitted (never coalesced!)
        PHON_REQUIRE(tx_log.size() == 1u);
        PHON_CHECK(tx_log[0].size() == 10u);

        // At t = 50 ms (< 80 ms): still waiting
        PHON_CHECK(sess.on_timer_tick(50u).ok());
        PHON_CHECK(tx_log.size() == 1u);

        // At t = 80 ms: initial 17-byte [0x00, rand_A] emitted separately!
        PHON_CHECK(sess.on_timer_tick(30u).ok());
        PHON_REQUIRE(tx_log.size() == 2u);
        PHON_CHECK(tx_log[1].size() == 17u && tx_log[1][0] == 0x00u);

        // Unanswered Step 1 -> Retry #1 at +3000 ms, Retry #2 at +6000 ms, 40977 pass-through to 0x03 at +9000 ms (RcspOpImpl.java:252),
        // then 0x03 retries at +12000 ms & +15000 ms and fails cleanly at +18000 ms (never hangs!)
        PHON_CHECK(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(tx_log.size() == 3u);
        PHON_CHECK(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(tx_log.size() == 4u);
        PHON_CHECK(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(sess.phase() == OtaPhase::QueryingTargetInfo);
        PHON_CHECK(tx_log.size() == 5u);

        PHON_CHECK(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(tx_log.size() == 6u);
        PHON_CHECK(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(tx_log.size() == 7u);
        const auto timeout_res = sess.on_timer_tick(3000u);
        PHON_CHECK(!timeout_res.ok());
        PHON_CHECK(timeout_res.error.code == ErrorCode::Timeout);
        PHON_CHECK(sess.phase() == OtaPhase::Failed);
    }

    // 4. Verify 0xE3 (EnterUpdateMode) has 0 parameter bytes & SPP drop during 0xE7 Rebooting marks Succeeded
    {
        RcspOtaSession sess;
        std::vector<std::vector<uint8_t>> tx_log;
        sess.set_tx_callback([&](std::span<const uint8_t> bytes) {
            tx_log.emplace_back(bytes.begin(), bytes.end());
            return Result<void>::success();
        });
        PHON_REQUIRE(sess.load_and_verify_ufw(mini_ufw, 85u, 1u).ok());
        PHON_REQUIRE(sess.begin_handshake(RcspOtaSession::kDefaultClientRandom, true).ok());
        PHON_REQUIRE(sess.on_timer_tick(80u).ok());

        // Complete E1test handshake using kDefaultJieliAuthSalt
        const auto enc_a = rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, RcspOtaSession::kDefaultClientRandom);
        std::vector<uint8_t> step2 = {0x01u};
        step2.insert(step2.end(), enc_a.begin(), enc_a.end());
        PHON_REQUIRE(sess.on_rx_bytes(step2).ok());

        std::vector<uint8_t> step4(17, 0x42u);
        step4[0] = 0x00u;
        PHON_REQUIRE(sess.on_rx_bytes(step4).ok());
        PHON_REQUIRE(sess.on_rx_bytes(std::array<uint8_t, 5>{0x02u, 'p', 'a', 's', 's'}).ok());
        PHON_CHECK(sess.phase() == OtaPhase::QueryingTargetInfo);

        // Reply 0x03 -> unsolicited 0xD1 SettingsMtu & 0x01 CustomExtra & generic cmd -> 0xE1 -> 0xE2 -> 0xE3 (0 params) -> E5 -> E6 -> E7 -> SPP drop!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::GetTargetInfo, 0, 0, std::array<uint8_t, 2>{0, 1})).ok());

        // Device sends unsolicited 0xD1 SettingsMtuCmd requesting 500 (0x01F4) -> app clamps to 530 (0x0212) and ACKs!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::SettingsMtu, 9, std::array<uint8_t, 2>{0x01, 0xF4}, true)).ok());
        auto d1_resp = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(d1_resp.ok());
        PHON_CHECK(!d1_resp.value->is_command());
        PHON_CHECK(d1_resp.value->opcode == rcsp::SettingsMtu);
        PHON_CHECK(d1_resp.value->status == 0x00u);
        PHON_CHECK(d1_resp.value->sequence == 9u);
        PHON_REQUIRE(d1_resp.value->params.size() == 2u);
        PHON_CHECK(d1_resp.value->params[0] == 0x02u && d1_resp.value->params[1] == 0x12u);

        // Device sends unsolicited 0x01 CustomExtra (xmOpCode = 0xAA) and 0x07 status notify requiring ACK -> both ACKed cleanly!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::CustomExtra, 10, std::array<uint8_t, 2>{0xAA, 0x01}, true)).ok());
        auto c1_resp = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(c1_resp.ok());
        PHON_CHECK(c1_resp.value->opcode == rcsp::CustomExtra && c1_resp.value->status == 0x00u);
        PHON_REQUIRE(c1_resp.value->params.size() == 1u && c1_resp.value->params[0] == 0xAAu);

        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(0x07u, 11, std::array<uint8_t, 1>{0x00}, true)).ok());
        auto gen_resp = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(gen_resp.ok());
        PHON_CHECK(gen_resp.value->opcode == 0x07u && gen_resp.value->status == 0x00u && gen_resp.value->params.empty());

        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::ReadUpdateFileFlag, 0, 1, std::array<uint8_t, 6>{0,0,0,0,0,0x40})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::InquireDeviceCanOta, 0, 2, std::array<uint8_t, 1>{0x00})).ok());
        PHON_CHECK(sess.phase() == OtaPhase::EnteringUpdateMode);
        auto e3_dec = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(e3_dec.ok());
        PHON_CHECK(e3_dec.value->opcode == rcsp::EnterUpdateMode);
        PHON_CHECK(e3_dec.value->params.empty()); // Exact 0-byte EnterUpdateModeCmd!

        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::EnterUpdateMode, 0, 3, std::array<uint8_t, 1>{0x00})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 0, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 4, std::array<uint8_t, 1>{0x00})).ok());
        PHON_CHECK(sess.phase() == OtaPhase::Rebooting);

        // Simulate S40 rebooting immediately upon receiving 0xE7 before sending 0xE7 ACK
        PHON_CHECK(sess.on_transport_closed("Remote reboot closed SPP").ok());
        PHON_CHECK(sess.phase() == OtaPhase::Succeeded);
    }

    // 5. Verify diagnostic E2 rejection detail & device-initiated 0xE4 ExitUpdateMode cancellation
    {
        RcspOtaSession sess;
        sess.set_tx_callback([](std::span<const uint8_t>) { return Result<void>::success(); });
        PHON_REQUIRE(sess.load_and_verify_ufw(mini_ufw, 85u, 1u).ok());
        PHON_REQUIRE(sess.begin_handshake(RcspOtaSession::kDefaultClientRandom, true).ok());
        PHON_REQUIRE(sess.on_timer_tick(80u).ok());
        const auto enc_a = rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, RcspOtaSession::kDefaultClientRandom);
        std::vector<uint8_t> step2 = {0x01u};
        step2.insert(step2.end(), enc_a.begin(), enc_a.end());
        PHON_REQUIRE(sess.on_rx_bytes(step2).ok());
        PHON_REQUIRE(sess.on_rx_bytes(std::array<uint8_t, 5>{0x02u, 'p', 'a', 's', 's'}).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::GetTargetInfo, 0, 0, std::array<uint8_t, 2>{0, 1})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::ReadUpdateFileFlag, 0, 1, std::array<uint8_t, 6>{0,0,0,0,0,0x40})).ok());

        const auto e2_rej = sess.on_rx_bytes(rcsp::encode_response(rcsp::InquireDeviceCanOta, 0, 2, std::array<uint8_t, 1>{0x03}));
        PHON_CHECK(!e2_rej.ok());
        PHON_CHECK(e2_rej.error.code == ErrorCode::OtaPreconditionFailed);
        PHON_CHECK(e2_rej.error.device_status == 0x03u);
        PHON_CHECK(e2_rej.error.message.find("0x03") != std::string::npos);
    }

    // 6. Verify S40 LTV 0x0D (ProtocolMTU = 540 B / 0x021C), 0xE6 == 0x80 Dual-Bank Stage-2 0xE3 re-entry,
    //    and FD3D HaylouControlRfcomm quiescing during run_rcsp_ota (#142)
    {
        RcspOtaSession sess;
        std::vector<std::vector<uint8_t>> tx_log;
        sess.set_tx_callback([&](std::span<const uint8_t> bytes) {
            tx_log.emplace_back(bytes.begin(), bytes.end());
            return Result<void>::success();
        });
        PHON_REQUIRE(sess.load_and_verify_ufw(mini_ufw, 85u, 1u).ok());
        PHON_REQUIRE(sess.begin_handshake(RcspOtaSession::kDefaultClientRandom, true).ok());
        PHON_REQUIRE(sess.on_timer_tick(80u).ok());
        // Pass-through 40977 -> 0x03 directly (verifies non-auth / pre-auth firmware path succeeds!)
        PHON_REQUIRE(sess.on_timer_tick(3000u).ok());
        PHON_REQUIRE(sess.on_timer_tick(3000u).ok());
        PHON_REQUIRE(sess.on_timer_tick(3000u).ok());
        PHON_CHECK(sess.phase() == OtaPhase::QueryingTargetInfo);

        // S40 LTV 0x08 ([0x04, 0x08, 0x01, 0x00, 0x00]) + LTV 0x0D ([0x05, 0x0D, 0x02, 0x12, 0x02, 0x1C] -> 540 B)
        const std::array<uint8_t, 11> s40_target_ltvs = {
            0x04, 0x08, 0x01, 0x00, 0x00,
            0x05, 0x0D, 0x02, 0x12, 0x02, 0x1C
        };
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::GetTargetInfo, 0, 0, s40_target_ltvs)).ok());

        // 0xD1 with req_mtu = 500 (0x01F4) now clamps to LTV 0x0D's 540 B (0x021C)!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::SettingsMtu, 12, std::array<uint8_t, 2>{0x01, 0xF4}, true)).ok());
        auto d1_540 = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(d1_540.ok() && d1_540.value->params.size() == 2u);
        PHON_CHECK(d1_540.value->params[0] == 0x02u && d1_540.value->params[1] == 0x1Cu);

        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::ReadUpdateFileFlag, 0, 1, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::InquireDeviceCanOta, 0, 2, std::array<uint8_t, 1>{0x00})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::EnterUpdateMode, 0, 3, std::array<uint8_t, 1>{0x00})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 0, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());

        // Stage 1 E6 returns 0x80 (resource download finished) -> session must re-enter 0xE3 instead of failing!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 4, std::array<uint8_t, 1>{0x80})).ok());
        PHON_CHECK(sess.phase() == OtaPhase::EnteringUpdateMode);
        auto stage2_e3 = rcsp::decode_frame(tx_log.back());
        PHON_REQUIRE(stage2_e3.ok() && stage2_e3.value->opcode == rcsp::EnterUpdateMode && stage2_e3.value->params.empty());

        // Stage 2 completes cleanly -> 0xE6 == 0x00 -> 0xE7 -> Succeeded!
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::EnterUpdateMode, 0, 5, std::array<uint8_t, 1>{0x00})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 1, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
        PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 6, std::array<uint8_t, 1>{0x00})).ok());
        PHON_CHECK(sess.on_timer_tick(500u).ok());
        PHON_CHECK(sess.phase() == OtaPhase::Succeeded);
    }

    // 7. Verify OpenHaylouClient quiesces FD3D HaylouControlRfcomm while run_rcsp_ota is active
    {
        auto sim = std::make_shared<SimulatedS40Transport>();
        OpenHaylouClient client(sim);
        PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());

        bool checked_quiesce = false;
        auto ota_res = client.run_rcsp_ota(mini_ufw, [&](const OtaProgress& p) {
            if (!checked_quiesce && p.phase == OtaPhase::TransferringBlocks) {
                checked_quiesce = true;
                const auto blocked = client.refresh_battery();
                PHON_CHECK(!blocked.ok());
                PHON_CHECK(blocked.error.code == ErrorCode::OtaPreconditionFailed);
            }
        });
        PHON_REQUIRE(ota_res.ok());
        PHON_CHECK(checked_quiesce);
        // Once OTA finishes, FD3D control commands resume working immediately
        PHON_CHECK(client.refresh_battery().ok());
    }

    // 8. Verify 0xE5(0,0) premature-stop percent/message guard & 0xE6 UPDATE_RESULT_* decoding (0x8E <=8 vs >8 blocks)
    {
        auto drive_to_transfer = [&](RcspOtaSession& sess) {
            sess.set_tx_callback([](std::span<const uint8_t>) { return Result<void>::success(); });
            PHON_REQUIRE(sess.load_and_verify_ufw(mini_ufw, 85u, 1u).ok());
            PHON_REQUIRE(sess.begin_handshake(RcspOtaSession::kDefaultClientRandom, true).ok());
            PHON_REQUIRE(sess.on_timer_tick(80u).ok());
            const auto enc_a = rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, RcspOtaSession::kDefaultClientRandom);
            std::vector<uint8_t> step2 = {0x01u};
            step2.insert(step2.end(), enc_a.begin(), enc_a.end());
            PHON_REQUIRE(sess.on_rx_bytes(step2).ok());
            PHON_REQUIRE(sess.on_rx_bytes(std::array<uint8_t, 5>{0x02u, 'p', 'a', 's', 's'}).ok());
            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::GetTargetInfo, 0, 0, std::array<uint8_t, 2>{0, 1})).ok());
            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::ReadUpdateFileFlag, 0, 1, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::InquireDeviceCanOta, 0, 2, std::array<uint8_t, 1>{0x00})).ok());
            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_response(rcsp::EnterUpdateMode, 0, 3, std::array<uint8_t, 1>{0x00})).ok());
        };

        // Case A: Pre-transfer header mismatch (3 <= 8 0xE5 header reads, < 16384 B) + 0xE6 = 0x8E
        {
            RcspOtaSession sess;
            drive_to_transfer(sess);
            for (uint8_t seq = 0; seq < 3u; ++seq) {
                const std::array<uint8_t, 6> p{0, 0, 0, 0, 0x02u, 0x00u}; // off=0, len=512
                PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, seq, p)).ok());
            }
            PHON_CHECK(sess.e5_blocks_served() == 3u);
            PHON_CHECK(sess.progress().bytes_transferred == 1536u);

            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 3u, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
            PHON_CHECK(sess.phase() == OtaPhase::VerifyingOnDevice);
            PHON_CHECK(sess.progress().percent < 99.0f);
            PHON_CHECK(sess.progress().message == "Device stopped transfer early after header check; querying 0xE6 result");

            const auto e6 = sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 4u, std::array<uint8_t, 1>{0x8Eu}));
            PHON_CHECK(!e6.ok());
            PHON_CHECK(e6.error.code == ErrorCode::OtaVerificationFailed);
            PHON_CHECK(e6.error.device_status == 0x8Eu);
            PHON_CHECK(sess.progress().last_e6_result == 0x8Eu);
            PHON_CHECK(sess.progress().message.find("Incompatible stock flash/bank layout (0x8E REMOTE_FILE_NOT_MATCH after 3 header reads; verify stock S40 v1.0.3.0)") != std::string::npos);
        }

        // Case B: Mid-transfer stall (9 > 8 0xE5 block reads, >= 16384 B) + 0xE6 = 0x8E
        {
            RcspOtaSession sess;
            drive_to_transfer(sess);
            for (uint8_t seq = 0; seq < 9u; ++seq) {
                const std::array<uint8_t, 6> p{0, 0, 0, 0, 0x08u, 0x00u}; // off=0, len=2048
                PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, seq, p)).ok());
            }
            PHON_CHECK(sess.e5_blocks_served() == 9u);
            PHON_CHECK(sess.progress().bytes_transferred == 18432u);

            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 9u, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
            PHON_CHECK(sess.progress().percent >= 99.8f);

            const auto e6 = sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 4u, std::array<uint8_t, 1>{0x8Eu}));
            PHON_CHECK(!e6.ok());
            PHON_CHECK(e6.error.code == ErrorCode::OtaVerificationFailed);
            PHON_CHECK(sess.progress().message.find("Transfer aborted by headphones (0x8E after 9 blocks, 18432 bytes; RFCOMM read timeout or flash mismatch)") != std::string::npos);
        }

        // Case C: Other UPDATE_RESULT_* codes decode cleanly (0x81 CRC_ERROR, 0x82 LOW_POWER, 0x8A TWS_DISCONNECT, 0x8F VERIFY_FAIL)
        for (const auto& [code, label] : std::array<std::pair<uint8_t, const char*>, 4>{
                 std::pair<uint8_t, const char*>{0x81u, "CRC_ERROR"},
                 std::pair<uint8_t, const char*>{0x82u, "LOW_POWER"},
                 std::pair<uint8_t, const char*>{0x8Au, "TWS_DISCONNECT"},
                 std::pair<uint8_t, const char*>{0x8Fu, "VERIFY_FAIL"},
             }) {
            RcspOtaSession sess;
            drive_to_transfer(sess);
            PHON_REQUIRE(sess.on_rx_bytes(rcsp::encode_command(rcsp::PullFirmwareBlock, 0u, std::array<uint8_t, 6>{0,0,0,0,0,0})).ok());
            const auto e6 = sess.on_rx_bytes(rcsp::encode_response(rcsp::QueryUpdateResult, 0, 4u, std::array<uint8_t, 1>{code}));
            PHON_CHECK(!e6.ok());
            PHON_CHECK(e6.error.code == ErrorCode::OtaVerificationFailed);
            PHON_CHECK(sess.progress().last_e6_result == code);
            PHON_CHECK(sess.progress().message.find(label) != std::string::npos);
        }
    }
}
