/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "cphon/c_api.h"
#include "phon/phon.hpp"
#include "phon/ufw.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

void link_sync_reconcile_tests() {}

using namespace phon;

namespace {

uint16_t frame_crc16(std::span<const uint8_t> data) {
    uint16_t crc = 0xffffu;
    for (uint8_t byte : data) {
        crc ^= static_cast<uint16_t>(byte) << 8u;
        for (int i = 0; i < 8; ++i) {
            crc = static_cast<uint16_t>((crc & 0x8000u) ? ((crc << 1u) ^ 0x1021u) : (crc << 1u));
        }
    }
    return crc;
}

std::vector<uint8_t> build_frame_bytes(uint8_t seq, uint8_t op, std::span<const uint8_t> payload) {
    std::vector<uint8_t> out{PHON_FRAME_MAGIC_0, PHON_FRAME_MAGIC_1, PHON_PROTO_VER, seq, op,
                             static_cast<uint8_t>(payload.size() & 0xFFu),
                             static_cast<uint8_t>((payload.size() >> 8u) & 0xFFu)};
    out.insert(out.end(), payload.begin(), payload.end());
    const uint16_t crc = frame_crc16(out);
    out.push_back(static_cast<uint8_t>(crc & 0xFFu));
    out.push_back(static_cast<uint8_t>((crc >> 8u) & 0xFFu));
    return out;
}

std::vector<uint8_t> make_synthetic_phonota(std::span<const uint8_t> ciphertext) {
    const uint16_t chip_key = 0x3496u;
    const uint16_t ecrc = crc16_xmodem(ciphertext, 0x0000u);
    const auto plaintext = jl_sector_crypt(ciphertext, chip_key, 0);
    const uint16_t pcrc = crc16_xmodem(plaintext, 0x0000u);
    const auto digest = sha256_bytes(ciphertext);

    std::vector<uint8_t> img(PHON_OTA_CONTAINER_HDR_BYTES + ciphertext.size(), 0);
    const std::array<uint8_t, 8> magic = PHON_OTA_MAGIC_INIT;
    const std::array<uint8_t, 8> hwid = PHON_OTA_HW_ID_JL708N_INIT;
    std::copy(magic.begin(), magic.end(), img.begin());
    std::copy(hwid.begin(), hwid.end(), img.begin() + 8);
    const uint32_t sz = static_cast<uint32_t>(ciphertext.size());
    img[20] = static_cast<uint8_t>(sz);
    img[21] = static_cast<uint8_t>(sz >> 8u);
    img[22] = static_cast<uint8_t>(sz >> 16u);
    img[23] = static_cast<uint8_t>(sz >> 24u);
    img[24] = static_cast<uint8_t>(ecrc);
    img[25] = static_cast<uint8_t>(ecrc >> 8u);
    img[26] = static_cast<uint8_t>(pcrc);
    img[27] = static_cast<uint8_t>(pcrc >> 8u);
    img[28] = static_cast<uint8_t>(chip_key);
    img[29] = static_cast<uint8_t>(chip_key >> 8u);
    const uint16_t hcrc = crc16_xmodem(std::span<const uint8_t>(img.data(), 30), 0x0000u);
    img[30] = static_cast<uint8_t>(hcrc);
    img[31] = static_cast<uint8_t>(hcrc >> 8u);
    std::copy(digest.begin(), digest.end(), img.begin() + 32);
    for (size_t i = 0; i < 64; ++i) {
        img[64 + i] = static_cast<uint8_t>(i + 1u);
    }
    std::copy(ciphertext.begin(), ciphertext.end(), img.begin() + 128);
    return img;
}

class FaultInjectingTransport final : public ITransport {
public:
    explicit FaultInjectingTransport(std::shared_ptr<SimulatedS40Transport> inner)
        : inner_(std::move(inner)) {}

    using WriteInterceptor = std::function<std::optional<Result<void>>(
        TransportChannel, std::span<const uint8_t>, ITransport&)>;

    void set_write_interceptor(WriteInterceptor fn) {
        std::lock_guard<std::mutex> lk(mu_);
        interceptor_ = std::move(fn);
    }

    std::vector<uint8_t> opcodes_seen() const {
        std::lock_guard<std::mutex> lk(mu_);
        return seen_ops_;
    }

    void clear_opcodes_seen() {
        std::lock_guard<std::mutex> lk(mu_);
        seen_ops_.clear();
    }

    void inject_rx(TransportChannel ch, std::span<const uint8_t> bytes) {
        TransportRxCallback cb;
        {
            std::lock_guard<std::mutex> lk(mu_);
            cb = rx_cb_;
        }
        if (cb) { cb(ch, bytes); }
    }

    void inject_state(TransportChannel ch, bool connected, std::string_view reason) {
        TransportStateCallback cb;
        {
            std::lock_guard<std::mutex> lk(mu_);
            cb = state_cb_;
        }
        if (cb) { cb(ch, connected, reason); }
    }

    std::string backend_name() const override { return "FaultInjectingSim"; }

    Result<void> connect(TransportChannel channel, std::string_view addr, std::string_view uuid) override {
        return inner_->connect(channel, addr, uuid);
    }
    void disconnect(TransportChannel channel) override {
        inner_->disconnect(channel);
    }
    bool is_connected(TransportChannel channel) const override {
        return inner_->is_connected(channel);
    }
    Result<void> write(TransportChannel channel, std::span<const uint8_t> data) override {
        WriteInterceptor fn;
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (channel == TransportChannel::PhonGatt && data.size() >= 5u) {
                seen_ops_.push_back(data[4]);
            }
            fn = interceptor_;
        }
        if (fn) {
            if (auto custom = fn(channel, data, *this); custom.has_value()) {
                return *custom;
            }
        }
        return inner_->write(channel, data);
    }
    void set_rx_callback(TransportRxCallback cb) override {
        {
            std::lock_guard<std::mutex> lk(mu_);
            rx_cb_ = cb;
        }
        inner_->set_rx_callback([this](TransportChannel ch, std::span<const uint8_t> bytes) {
            inject_rx(ch, bytes);
        });
    }
    void set_state_callback(TransportStateCallback cb) override {
        {
            std::lock_guard<std::mutex> lk(mu_);
            state_cb_ = cb;
        }
        inner_->set_state_callback([this](TransportChannel ch, bool connected, std::string_view reason) {
            inject_state(ch, connected, reason);
        });
    }

private:
    std::shared_ptr<SimulatedS40Transport> inner_;
    mutable std::mutex mu_;
    WriteInterceptor interceptor_;
    TransportRxCallback rx_cb_;
    TransportStateCallback state_cb_;
    std::vector<uint8_t> seen_ops_;
};

} // namespace

// Scenario 1: Superseded / out-of-order rapid mutations never lose confirmed state
PHON_TEST(sync_reconcile_superseded_commits_confirmed_before_rollback) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    auto fault = std::make_shared<FaultInjectingTransport>(sim);
    PhonGattClient client(fault);
    PHON_REQUIRE(client.connect("sim-fault").ok());
    PHON_REQUIRE(client.hydrate_full_session(3000).ok());

    std::atomic<int> anc_writes{0};
    fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
        if (ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == 0x02u) {
            const int n = ++anc_writes;
            if (n == 2) {
                // Fail second write after first succeeded while superseded
                fault->inject_rx(ch, build_frame_bytes(frame[3], 0x82u, std::array<uint8_t, 1>{0x08u}));
                return Result<void>::success();
            }
        }
        return std::nullopt;
    });

    // Mutation #1 succeeds (Transparency / Deep); then Mutation #2 supersedes and fails:
    // Confirmed state MUST retain Transparency (not pre-#1 Off) after #2 rolls back!
    client.set_anc_optimistic(PhonAncMode::Transparency, PhonAncDepth::Deep, true, 1500);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    client.set_anc_optimistic(PhonAncMode::Adaptive, PhonAncDepth::Mild, false, 1500);
    client.flush_pending_mutations(3000);

    const auto snap = client.snapshot();
    PHON_CHECK(snap.last_mutation_rolled_back);
    PHON_CHECK(snap.device_state.anc_mode == PhonAncMode::Transparency);
    PHON_CHECK(snap.device_state.anc_depth == PhonAncDepth::Deep);
}

// Scenario 2: Failed GET_BANDS must not wipe confirmed bands; AutoPreamp strips ApplyPreamp
PHON_TEST(sync_reconcile_transient_fail_nonwipe_and_preamp_norm) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    auto fault = std::make_shared<FaultInjectingTransport>(sim);
    PhonGattClient client(fault);
    PHON_REQUIRE(client.connect("sim-peq-nonwipe").ok());

    PhonPeqDeltaRequest init_req{};
    init_req.flags = PhonPeqStudioFlags::AutoPreamp | PhonPeqStudioFlags::ApplyPreamp | PhonPeqStudioFlags::ReplaceAll;
    init_req.preamp_left_db = -9.5f;
    init_req.preamp_right_db = -9.5f;
    init_req.bands.push_back(PhonPeqBand{0, 3, true, PhonFilterType::Peaking, 1000.0f, 1.4f, 4.0f, 1});

    uint8_t seen_wire_flags = 0xFFu;
    std::atomic<bool> fail_get_bands{false};
    fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
        if (ch == TransportChannel::PhonGatt && frame.size() >= 9u && frame[4] == 0x14u) {
            if (frame[7] == 0x01u) {
                seen_wire_flags = frame[8];
            } else if (fail_get_bands.load() && frame[7] == 0x05u) {
                fault->inject_rx(ch, build_frame_bytes(frame[3], 0x94u, std::array<uint8_t, 1>{0x08u}));
                return Result<void>::success();
            }
        }
        return std::nullopt;
    });

    auto apply_res = client.apply_peq_studio_delta(init_req);
    PHON_REQUIRE(apply_res.ok());
    PHON_CHECK((seen_wire_flags & PhonPeqStudioFlags::AutoPreamp) != 0u);
    PHON_CHECK((seen_wire_flags & PhonPeqStudioFlags::ApplyPreamp) == 0u);

    auto hydrated = client.hydrate_full_session(3000);
    PHON_REQUIRE(hydrated.ok());
    PHON_CHECK(hydrated.value->peq_studio_state.bands.size() == 1u);

    fail_get_bands.store(true);
    auto st_fail = client.get_peq_studio_state(1500);
    PHON_CHECK(!st_fail.ok());
    const auto after_fail = client.snapshot();
    PHON_CHECK(after_fail.peq_studio_state.bands.size() == 1u);
}

// Scenario 3: Mid-flight disconnect purges pending mutations & reconnect re-hydrates all domains
PHON_TEST(sync_reconcile_disconnect_purge_and_reconnect_rehydrate) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    auto fault = std::make_shared<FaultInjectingTransport>(sim);
    PhonGattClient client(fault);
    PHON_REQUIRE(client.connect("sim-disc").ok());

    std::atomic<bool> drop_on_anc{true};
    fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
        if (drop_on_anc.load() && ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == 0x02u) {
            drop_on_anc.store(false);
            sim->disconnect(ch);
            fault->inject_state(ch, false, "link_loss");
            return Result<void>::failure(ErrorCode::NotConnected, "link lost");
        }
        return std::nullopt;
    });

    client.set_anc_optimistic(PhonAncMode::Adaptive, PhonAncDepth::Moderate, false, 1500);
    client.flush_pending_mutations(1500);

    const auto disconnected_snap = client.snapshot();
    PHON_CHECK(disconnected_snap.pending_mutations == 0u);
    PHON_CHECK(disconnected_snap.connection == PhonConnectionPhase::Disconnected);

    PHON_REQUIRE(client.connect("sim-disc").ok());
    auto rehydrated = client.hydrate_full_session(3000);
    PHON_REQUIRE(rehydrated.ok());
    PHON_CHECK(rehydrated.value->has_device_state);
    PHON_CHECK(rehydrated.value->has_cue_config);
    PHON_CHECK(rehydrated.value->has_peq_studio_state);
    PHON_CHECK(rehydrated.value->has_psychoacoustics);
    PHON_CHECK(rehydrated.value->has_convolver_status);
    PHON_CHECK(rehydrated.value->has_peripheral_config);
    PHON_CHECK(rehydrated.value->has_multipoint_state);
    PHON_CHECK(rehydrated.value->has_pairing_proto_config);
    PHON_CHECK(rehydrated.value->has_find_my_state);
}

// Scenario 4: Concurrent OTA gating & cooperative cancel_ota() (0xAB abort, no 0x33 rollback)
PHON_TEST(sync_reconcile_ota_gating_and_cooperative_cancel) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    auto fault = std::make_shared<FaultInjectingTransport>(sim);
    PhonGattClient client(fault);
    PHON_REQUIRE(client.connect("sim-ota-cancel").ok());
    PHON_REQUIRE(client.hydrate_full_session(3000).ok());

    std::vector<uint8_t> payload(4096, 0x5Cu);
    const auto phonota = make_synthetic_phonota(payload);

    std::atomic<bool> saw_transfer{false};
    std::atomic<bool> queued_during_ota{false};
    std::atomic<uint32_t> anc_sent_while_ota{0};

    fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
        if (ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == 0x02u && saw_transfer.load()) {
            anc_sent_while_ota.fetch_add(1u);
        }
        return std::nullopt;
    });

    PhonOtaOptions opts{};
    opts.pacing_ms = 25;
    opts.pending_poll_ms = 5;

    std::thread ota_thread([&]() {
        auto r = client.run_ota(phonota, [&](const PhonOtaProgress& p) {
            if (p.phase == PhonOtaPhase::Transferring && !saw_transfer.exchange(true)) {
                client.set_anc_optimistic(PhonAncMode::Transparency, PhonAncDepth::Moderate, true, 1500);
                queued_during_ota.store(true);
                client.cancel_ota();
            }
        }, opts);
        PHON_CHECK(!r.ok() && r.error.code == ErrorCode::Cancelled);
    });
    ota_thread.join();

    // Cooperative cancel must abort via 0x30 {0xAB} (NEVER 0x33 bank rollback)
    PHON_CHECK(queued_during_ota.load());
    PHON_CHECK(sim->phon_active_bank() == 1);
    const auto ops = fault->opcodes_seen();
    PHON_CHECK(std::find(ops.begin(), ops.end(), 0x33u) == ops.end());

    // After cancel, deferred optimistic mutation drains and commits cleanly!
    client.flush_pending_mutations(3000);
    const auto snap = client.snapshot();
    PHON_CHECK(snap.pending_mutations == 0u);
    PHON_CHECK(snap.device_state.anc_mode == PhonAncMode::Transparency);
}

// Scenario 5: Device-originated unsolicited 0x7F telemetry updates snapshot & callback
PHON_TEST(sync_reconcile_unsolicited_telemetry_updates_snapshot) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    auto fault = std::make_shared<FaultInjectingTransport>(sim);
    PhonGattClient client(fault);
    PHON_REQUIRE(client.connect("sim-unsolicited").ok());
    PHON_REQUIRE(client.hydrate_full_session(3000).ok());

    std::atomic<uint64_t> last_rev{0};
    PhonAudioMode last_mode = PhonAudioMode::ClassicLdac;
    uint32_t last_rate = 0;
    client.set_snapshot_callback([&](const PhonSessionSnapshot& s) {
        last_rev.store(s.state_revision);
        if (s.has_device_state) {
            last_mode = s.device_state.audio_mode;
            last_rate = s.device_state.sample_rate_hz;
        }
    });

    // Inject unsolicited AudioModeChanged (0x04): mode=2 (LE Unicast), codec=4 (LC3_CIS), rate=48000 Hz
    const std::array<uint8_t, 7> evt_body{0x04u, 2u, 4u, 0x80u, 0xBBu, 0x00u, 0x00u};
    fault->inject_rx(TransportChannel::PhonGatt, build_frame_bytes(0x21u, 0x7Fu, evt_body));

    const auto snap = client.snapshot();
    PHON_CHECK(snap.device_state.audio_mode == PhonAudioMode::LeUnicast);
    PHON_CHECK(snap.device_state.codec == 4u);
    PHON_CHECK(snap.device_state.sample_rate_hz == 48000u);
    PHON_CHECK(last_rev.load() > 0u);
    PHON_CHECK(last_mode == PhonAudioMode::LeUnicast && last_rate == 48000u);

    // Also verify C API phon_gatt_hydrate_full_session + phon_gatt_cancel_ota smoke
    phon_session_snapshot_t c_snap{};
    PHON_REQUIRE(phon_gatt_hydrate_full_session(nullptr, 1000, &c_snap, nullptr) != PHON_OK);
    phon_gatt_cancel_ota(nullptr);
}
