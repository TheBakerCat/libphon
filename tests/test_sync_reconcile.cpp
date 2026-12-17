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

// Scenario 6: hydrate_full_session() retries transient Timeout once, aborts on persistent core timeout or
//             >= 2 consecutive optional timeouts / transport drops (never falls back to Generic)
PHON_TEST(sync_reconcile_hydration_retry_and_abort_on_timeout_or_drop) {
    // Part A: 1 transient timeout on core read (0x01 or 0x05) recovers cleanly on retry
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        auto fault = std::make_shared<FaultInjectingTransport>(sim);
        PhonGattClient client(fault);
        PHON_REQUIRE(client.connect("sim-hydrate-retry").ok());

        std::atomic<int> cap_writes{0};
        fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
            if (ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == PHON_OP_GET_CAPABILITIES) {
                // command_with_fallback does 1 internal write + 1 internal retry when timeout >= 1000, or 1 write when < 1000.
                // Using timeout_ms = 80u guarantees first get_capabilities() fails with Timeout, and run_required() retries it!
                if (++cap_writes == 1) {
                    return Result<void>::success(); // Drop first 0x05 -> Timeout
                }
            }
            return std::nullopt;
        });

        auto res = client.hydrate_full_session(80u);
        PHON_REQUIRE(res.ok());
        PHON_CHECK(cap_writes.load() == 2);
        auto caps = client.cached_capabilities("sim-hydrate-retry");
        PHON_REQUIRE(caps.has_value());
        PHON_CHECK(caps->model_id == static_cast<uint16_t>(ModelId::S40));
        PHON_CHECK(!caps->synthesized_fallback);
    }

    // Part B: Persistent core timeout on 0x05 (get_capabilities) MUST abort hydrate_full_session() (never fall back to Generic!)
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        auto fault = std::make_shared<FaultInjectingTransport>(sim);
        PhonGattClient client(fault);
        PHON_REQUIRE(client.connect("sim-hydrate-fail-cap").ok());

        fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
            if (ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == PHON_OP_GET_CAPABILITIES) {
                return Result<void>::success(); // Blackhole all 0x05 requests -> persistent Timeout
            }
            return std::nullopt;
        });

        auto res = client.hydrate_full_session(60u);
        PHON_CHECK(!res.ok());
        PHON_CHECK(res.error.code == ErrorCode::Timeout);
        PHON_CHECK(!client.cached_capabilities("sim-hydrate-fail-cap").has_value());
    }

    // Part C: >= 2 consecutive optional read timeouts abort immediately without burning through remaining reads
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        auto fault = std::make_shared<FaultInjectingTransport>(sim);
        PhonGattClient client(fault);
        PHON_REQUIRE(client.connect("sim-hydrate-opt-stall").ok());

        fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
            if (ch == TransportChannel::PhonGatt && frame.size() >= 8u) {
                const uint8_t op = frame[4];
                if (op != PHON_OP_GET_DEVICE_STATE && op != PHON_OP_GET_CAPABILITIES) {
                    return Result<void>::success(); // Blackhole all optional reads
                }
            }
            return std::nullopt;
        });

        auto res = client.hydrate_full_session(60u);
        PHON_CHECK(!res.ok());
        PHON_CHECK(res.error.code == ErrorCode::Timeout);
        const auto ops = fault->opcodes_seen();
        // Should have stopped right after 2 optional timeouts (not issued all ~11 optional reads!)
        PHON_CHECK(ops.size() <= 5u);
    }

    // Part D: Optional read TransportError aborts hydration immediately
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        auto fault = std::make_shared<FaultInjectingTransport>(sim);
        PhonGattClient client(fault);
        PHON_REQUIRE(client.connect("sim-hydrate-tp-err").ok());

        fault->set_write_interceptor([&](TransportChannel ch, std::span<const uint8_t> frame, ITransport&) -> std::optional<Result<void>> {
            if (ch == TransportChannel::PhonGatt && frame.size() >= 8u && frame[4] == PHON_OP_GET_CUE_CONFIG) {
                return Result<void>::failure(ErrorCode::TransportError, "ATT write failed");
            }
            return std::nullopt;
        });

        auto res = client.hydrate_full_session(200u);
        PHON_CHECK(!res.ok());
        PHON_CHECK(res.error.code == ErrorCode::TransportError);
    }
}

// Scenario 7: disconnect(), state_callback(false), and set_adapter_available(false) reset ALL confirmed state
//             and halt reconnect spinning on both PhonGattClient and OpenHaylouClient (+ C API)
PHON_TEST(sync_reconcile_disconnect_and_adapter_off_reset_state_and_stop_reconnect) {
    // Part A: PhonGattClient disconnect() clears all has_confirmed_* and capabilities_cache
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        auto fault = std::make_shared<FaultInjectingTransport>(sim);
        PhonGattClient client(fault);
        PHON_REQUIRE(client.connect("sim-reset").ok());
        auto hyd = client.hydrate_full_session(3000u);
        PHON_REQUIRE(hyd.ok());
        PHON_REQUIRE(hyd.value->has_device_state);
        PHON_REQUIRE(hyd.value->has_cue_config);
        PHON_REQUIRE(hyd.value->has_peq_studio_state);
        PHON_REQUIRE(hyd.value->has_build_info);
        PHON_REQUIRE(client.cached_capabilities("sim-reset").has_value());

        client.disconnect();
        const auto after_disc = client.snapshot();
        PHON_CHECK(after_disc.connection == PhonConnectionPhase::Disconnected);
        PHON_CHECK(!after_disc.has_device_state);
        PHON_CHECK(!after_disc.has_smart_anc_config);
        PHON_CHECK(!after_disc.has_smart_anc_telemetry);
        PHON_CHECK(!after_disc.has_cue_config);
        PHON_CHECK(!after_disc.has_peq_studio_state);
        PHON_CHECK(!after_disc.has_psychoacoustics);
        PHON_CHECK(!after_disc.has_convolver_status);
        PHON_CHECK(!after_disc.has_peripheral_config);
        PHON_CHECK(!after_disc.has_multipoint_state);
        PHON_CHECK(!after_disc.has_pairing_proto_config);
        PHON_CHECK(!after_disc.has_find_my_state);
        PHON_CHECK(!after_disc.has_device_name);
        PHON_CHECK(!after_disc.has_build_info);
        PHON_CHECK(!client.cached_capabilities("sim-reset").has_value());
    }

    // Part B: PhonGattClient state_callback(false) clears confirmed cache, and set_adapter_available(false) stops reconnect spinning
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        std::atomic<int> connect_attempts{0};
        std::atomic<bool> block_connect{false};
        std::shared_ptr<CallbackTransport> bridge;
        CallbackTransport::Hooks hooks{};
        hooks.name = "AdapterAwarePhonBridge";
        hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) -> Result<void> {
            ++connect_attempts;
            if (block_connect.load()) {
                return Result<void>::failure(ErrorCode::TransportError, "Link unreachable");
            }
            return sim->connect(ch, addr, uuid);
        };
        hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
        hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
        hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) {
            return sim->write(ch, data);
        };
        bridge = std::make_shared<CallbackTransport>(std::move(hooks));
        sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) {
            bridge->deliver_rx(ch, bytes);
        });
        sim->set_state_callback([&](TransportChannel ch, bool connected, std::string_view reason) {
            bridge->deliver_state(ch, connected, reason);
        });

        PhonGattClient client(bridge);
        PHON_REQUIRE(client.connect("sim-bt-off").ok());
        PHON_REQUIRE(client.hydrate_full_session(3000u).ok());
        PHON_REQUIRE(client.snapshot().has_device_state);

        PhonReconnectPolicy policy{};
        policy.enabled = true;
        policy.initial_delay_ms = 20u;
        policy.max_delay_ms = 40u;
        policy.max_attempts = 0u; // Unlimited while BT is on
        client.set_reconnect_policy(policy);

        block_connect.store(true);
        sim->disconnect(TransportChannel::PhonGatt);
        bridge->deliver_state(TransportChannel::PhonGatt, false, "Link lost");

        // state_callback(false) immediately clears confirmed state even while entering Reconnecting!
        const auto reconnecting_snap = client.snapshot();
        PHON_CHECK(reconnecting_snap.connection == PhonConnectionPhase::Reconnecting);
        PHON_CHECK(!reconnecting_snap.has_device_state);
        PHON_CHECK(!reconnecting_snap.has_build_info);
        PHON_CHECK(!client.cached_capabilities("sim-bt-off").has_value());

        // Turn Bluetooth adapter OFF -> must immediately halt reconnect spinning & transition to Disconnected
        client.set_adapter_available(false);
        PHON_CHECK(!client.adapter_available());
        const auto bt_off_snap = client.snapshot();
        PHON_CHECK(bt_off_snap.connection == PhonConnectionPhase::Disconnected);
        PHON_CHECK(bt_off_snap.last_error_code == ErrorCode::NotConnected);
        PHON_CHECK(bt_off_snap.last_error_message == "Bluetooth adapter is off");

        const int attempts_at_bt_off = connect_attempts.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        PHON_CHECK(connect_attempts.load() == attempts_at_bt_off);

        // Connects and trigger_reconnect are rejected/ignored while adapter is off
        auto rejected_conn = client.connect("sim-bt-off");
        PHON_CHECK(!rejected_conn.ok());
        PHON_CHECK(rejected_conn.error.code == ErrorCode::NotConnected);
        client.trigger_reconnect();
        PHON_CHECK(client.connection_phase() == PhonConnectionPhase::Disconnected);

        // Turn adapter back ON -> stays Disconnected until caller explicitly reconnects
        block_connect.store(false);
        client.set_adapter_available(true);
        PHON_CHECK(client.adapter_available());
        PHON_CHECK(client.connection_phase() == PhonConnectionPhase::Disconnected);
        PHON_REQUIRE(client.connect("sim-bt-off").ok());
        PHON_REQUIRE(client.hydrate_full_session(3000u).ok());
        PHON_CHECK(client.snapshot().has_device_state);
    }

    // Part C: OpenHaylouClient + C API set_adapter_available(false) stops reconnect and resets state
    {
        auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
        std::atomic<int> connect_attempts{0};
        std::atomic<bool> block_connect{false};
        std::shared_ptr<CallbackTransport> bridge;
        CallbackTransport::Hooks hooks{};
        hooks.name = "AdapterAwareClassicBridge";
        hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) -> Result<void> {
            ++connect_attempts;
            if (block_connect.load()) {
                return Result<void>::failure(ErrorCode::TransportError, "Link unreachable");
            }
            return sim->connect(ch, addr, uuid);
        };
        hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
        hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
        hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) {
            return sim->write(ch, data);
        };
        bridge = std::make_shared<CallbackTransport>(std::move(hooks));
        sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) {
            bridge->deliver_rx(ch, bytes);
        });
        sim->set_state_callback([&](TransportChannel ch, bool connected, std::string_view reason) {
            bridge->deliver_state(ch, connected, reason);
        });

        OpenHaylouClient client(bridge);
        PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());
        PHON_CHECK(client.state().battery.single_percent.has_value());

        ReconnectPolicy rp{};
        rp.enabled = true;
        rp.initial_delay_ms = 20u;
        rp.max_delay_ms = 40u;
        rp.max_attempts = 0u;
        client.set_reconnect_policy(rp);

        block_connect.store(true);
        sim->disconnect(TransportChannel::OpenHaylouControlRfcomm);
        bridge->deliver_state(TransportChannel::OpenHaylouControlRfcomm, false, "RFCOMM lost");
        PHON_CHECK(client.state().connection == ConnectionState::Reconnecting);

        client.set_adapter_available(false);
        PHON_CHECK(!client.adapter_available());
        PHON_CHECK(client.state().connection == ConnectionState::Disconnected);
        PHON_CHECK(!client.state().battery.single_percent.has_value());

        const int attempts_at_off = connect_attempts.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        PHON_CHECK(connect_attempts.load() == attempts_at_off);
        PHON_CHECK(!client.connect(kRedactedMacPlaceholder, ModelId::S40, false).ok());

        client.set_adapter_available(true);
        block_connect.store(false);
        PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());
        PHON_CHECK(client.is_connected());

        // C API bindings check
        phon_transport_t* c_sim = phon_transport_create_simulated_s40();
        phon_gatt_client_t* c_gatt = phon_gatt_client_create(c_sim);
        PHON_CHECK(phon_gatt_client_is_adapter_available(c_gatt));
        phon_gatt_client_set_adapter_available(c_gatt, false);
        PHON_CHECK(!phon_gatt_client_is_adapter_available(c_gatt));
        PHON_CHECK(phon_gatt_connect(c_gatt, "C-BT-OFF") == PHON_ERR_NOT_CONNECTED);
        phon_gatt_client_set_adapter_available(c_gatt, true);
        PHON_CHECK(phon_gatt_client_is_adapter_available(c_gatt));
        phon_gatt_client_destroy(c_gatt);

        phon_openhaylou_client_t* c_oh = phon_openhaylou_client_create(c_sim);
        PHON_CHECK(phon_openhaylou_client_is_adapter_available(c_oh));
        phon_openhaylou_client_set_adapter_available(c_oh, false);
        PHON_CHECK(!phon_openhaylou_client_is_adapter_available(c_oh));
        PHON_CHECK(phon_openhaylou_client_connect(c_oh, PHON_REDACTED_MAC, PHON_MODEL_S40, false) == PHON_ERR_NOT_CONNECTED);
        phon_openhaylou_client_set_adapter_available(c_oh, true);
        PHON_CHECK(phon_openhaylou_client_is_adapter_available(c_oh));
        phon_openhaylou_client_destroy(c_oh);
        phon_transport_destroy(c_sim);
    }
}
