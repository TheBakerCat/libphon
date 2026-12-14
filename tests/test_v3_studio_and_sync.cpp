/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "cphon/c_api.h"
#include "phon/phon.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

void link_v3_studio_and_sync_tests() {}

using namespace phon;

namespace {

bool wait_until(std::chrono::milliseconds timeout, const std::function<bool()>& pred) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
}

} // namespace

// 1. AutoEQ ParametricEQ .txt & JSON/Squiglink parsing, validation, and 64-band smart auto-fit
PHON_TEST(v3_autoeq_parser_txt_json_and_64_band_fit) {
    const std::string txt = R"(
# AutoEQ ParametricEQ export
Name: Reference Over-Ear Target
Preamp: -6.4 dB
Filter 1: ON LSC Fc 105 Hz Gain 5.5 dB Q 0.71
Filter 2: ON PK Fc 240 Hz Gain -2.3 dB Q 1.40
Filter 3: ON HSC Fc 10000 Hz Gain 2.8 dB Q 0.70
Filter 4: OFF PK Fc 4000 Hz Gain 1.5 dB Q 2.00
Filter 5: ON HPQ Fc 18 Hz Q 0.707
Filter 6: ON PK Fc 1500 Hz Gain 3.0 dB BW Oct 1.0
Filter 7: ON UNKNOWN Fc 500 Hz Gain 1.0 dB Q 1.0
)";

    auto parsed_txt = parse_autoeq_preset(txt);
    PHON_REQUIRE(parsed_txt.ok());
    PHON_CHECK(parsed_txt.value->format == AutoEqFormat::ParametricTxt);
    PHON_CHECK(parsed_txt.value->name == "Reference Over-Ear Target");
    PHON_CHECK(parsed_txt.value->has_preamp);
    PHON_CHECK(std::fabs(parsed_txt.value->preamp_db - (-6.4f)) < 0.01f);
    PHON_CHECK(parsed_txt.value->bands.size() == 6u);
    PHON_CHECK(parsed_txt.value->bands[0].type == PhonFilterType::LowShelf);
    PHON_CHECK(parsed_txt.value->bands[1].type == PhonFilterType::Peaking);
    PHON_CHECK(parsed_txt.value->bands[2].type == PhonFilterType::HighShelf);
    PHON_CHECK(!parsed_txt.value->bands[3].enabled);
    PHON_CHECK(parsed_txt.value->bands[4].type == PhonFilterType::HighPass);
    // BW Oct 1.0 => Q = sqrt(2) / (2 - 1) ~= 1.4142
    PHON_CHECK(std::fabs(parsed_txt.value->bands[5].q - 1.4142f) < 0.01f);
    PHON_CHECK(!parsed_txt.value->warnings.empty()); // Unknown filter warned

    // JSON / Squiglink format (both object and bare array)
    const std::string json_obj = R"({
        "name": "Squiglink Studio",
        "preamp_db": -4.2,
        "filters": [
            {"type": "LSQ", "fc": 80, "gain": 4.2, "q": 0.71, "enabled": true},
            {"type": "PK", "frequency": 3200, "gain_db": -3.1, "q": 2.4},
            {"type": "Notch", "freq": 60, "q": 10.0}
        ]
    })";
    auto parsed_json = parse_autoeq_preset(json_obj);
    PHON_REQUIRE(parsed_json.ok());
    PHON_CHECK(parsed_json.value->format == AutoEqFormat::Json);
    PHON_CHECK(parsed_json.value->name == "Squiglink Studio");
    PHON_CHECK(parsed_json.value->bands.size() == 3u);
    PHON_CHECK(parsed_json.value->bands[0].type == PhonFilterType::LowShelf);
    PHON_CHECK(parsed_json.value->bands[1].type == PhonFilterType::Peaking);
    PHON_CHECK(parsed_json.value->bands[2].type == PhonFilterType::Notch);

    // 80-band stress input -> auto-fit into <= 64 sections, keeping strongest bands and dropping disabled/tiny ones
    std::string huge = "Name: 80-Band Stress\n";
    for (int i = 0; i < 80; ++i) {
        const float freq = 25.0f * std::pow(1.08f, static_cast<float>(i));
        const bool enabled = (i < 75);
        const float gain = (i < 64) ? (2.0f + static_cast<float>(i % 7)) : 0.02f;
        huge += "Filter " + std::to_string(i + 1) + ": " + (enabled ? "ON" : "OFF") +
                " PK Fc " + std::to_string(static_cast<int>(freq)) +
                " Hz Gain " + std::to_string(gain) + " dB Q 2.0\n";
    }
    auto fitted = parse_autoeq_preset(huge, 64);
    PHON_REQUIRE(fitted.ok());
    PHON_CHECK(fitted.value->original_band_count == 80u);
    PHON_CHECK(fitted.value->bands.size() == 64u);
    PHON_CHECK(fitted.value->dropped_band_count == 16u);
    PHON_CHECK(fitted.value->truncated_to_limit);
    PHON_CHECK(fitted.value->recommended_preamp_db < -1.0f);
    for (size_t i = 0; i < fitted.value->bands.size(); ++i) {
        PHON_CHECK(fitted.value->bands[i].index == i);
        PHON_CHECK(fitted.value->bands[i].enabled);
        PHON_CHECK(std::fabs(fitted.value->bands[i].gain_db) >= 1.9f);
    }

    // Invalid inputs rejected cleanly
    PHON_CHECK(!parse_autoeq_preset("").ok());
    PHON_CHECK(!parse_autoeq_preset("{bad json").ok());
    PHON_CHECK(!parse_autoeq_preset("Filter 1: ON BADTYPE Fc 100 Hz").ok());
}

// 2. 64-Band Pro PEQ Studio layers, RBJ curve math, Auto-Preamp, Bypass, Solo, Save/Revert & Live Phon apply
PHON_TEST(v3_peq_studio_layers_math_solo_bypass_and_live_apply) {
    PeqStudioSession studio(64);
    PHON_CHECK(studio.max_hardware_bands() == 64u);
    PHON_CHECK(studio.remaining_band_budget() == 64u);
    PHON_CHECK(!studio.is_dirty());

    auto base_res = studio.add_layer("Base 10-Band", PeqLayerKind::BasePreset);
    PHON_REQUIRE(base_res.ok());
    const uint32_t base_id = *base_res.value;

    PhonPeqBand peak{};
    peak.type = PhonFilterType::Peaking;
    peak.frequency_hz = 1000.0f;
    peak.q = 1.414f;
    peak.gain_db = 6.0f;
    auto b1_res = studio.add_band(base_id, peak);
    PHON_REQUIRE(b1_res.ok());
    const uint32_t b1_id = *b1_res.value;

    PhonPeqBand shelf{};
    shelf.type = PhonFilterType::LowShelf;
    shelf.frequency_hz = 100.0f;
    shelf.q = 0.707f;
    shelf.gain_db = 4.0f;
    auto b2_res = studio.add_band(base_id, shelf);
    PHON_REQUIRE(b2_res.ok());
    const uint32_t b2_id = *b2_res.value;

    PHON_CHECK(studio.total_allocated_bands() == 2u);
    PHON_CHECK(studio.remaining_band_budget() == 62u);
    PHON_CHECK(studio.is_dirty());

    // RBJ accuracy check: +6 dB peak at 1000 Hz => Auto-Preamp ~= -6 dB
    const float auto_pre = studio.auto_preamp_preview_db(48000.0f);
    PHON_CHECK(auto_pre <= -5.8f && auto_pre >= -6.5f);

    // Evaluate curve at 1000 Hz with Auto-Preamp ON: peak should land near 0 dB (no clipping!)
    const std::vector<float> probe = {30.0f, 1000.0f, 15000.0f};
    const auto resp = studio.evaluate_response(probe, 48000.0f);
    PHON_REQUIRE(resp.size() == 3u);
    PHON_CHECK(resp[1].magnitude_db <= 0.15f && resp[1].magnitude_db >= -0.3f);

    // Save to Flash -> dirty clears; edit -> dirty becomes true; Revert -> restores saved snapshot
    studio.mark_saved_to_flash();
    PHON_CHECK(!studio.is_dirty());
    PhonPeqBand edited = peak;
    edited.gain_db = 12.0f;
    PHON_REQUIRE(studio.update_band(base_id, b1_id, edited).ok());
    PHON_CHECK(studio.is_dirty());
    PHON_CHECK(studio.auto_preamp_preview_db(48000.0f) < -11.5f);
    studio.revert_to_saved();
    PHON_CHECK(!studio.is_dirty());
    PHON_CHECK(std::fabs(studio.auto_preamp_preview_db(48000.0f) - auto_pre) < 0.05f);

    // Solo Band isolates ONLY b2 (100 Hz +4 dB LowShelf), non-destructively
    PHON_REQUIRE(studio.set_solo_band(base_id, b2_id).ok());
    auto solo_plan = studio.compile(48000.0f);
    PHON_CHECK(solo_plan.solo_active);
    PHON_CHECK(solo_plan.active_band_count == 1u);
    PHON_CHECK(std::fabs(solo_plan.bands[0].frequency_hz - 100.0f) < 0.1f);
    studio.clear_solo();
    PHON_CHECK(studio.active_band_count() == 2u);

    // Global Bypass zeroes compiled active bands & preamp without losing layers
    studio.set_global_bypass(true);
    auto bypass_plan = studio.compile(48000.0f);
    PHON_CHECK(bypass_plan.bypassed);
    PHON_CHECK(bypass_plan.active_band_count == 0u);
    PHON_CHECK(std::fabs(bypass_plan.preamp_left_db) < 1e-4f);
    studio.set_global_bypass(false);

    // Import an AutoEQ layer with 70 bands -> auto-fitted into remaining 62 slots so total == 64
    std::string autoeq_70;
    for (int i = 0; i < 70; ++i) {
        autoeq_70 += "Filter " + std::to_string(i + 1) + ": ON PK Fc " +
                     std::to_string(40 + i * 200) + " Hz Gain 1.5 dB Q 3.0\n";
    }
    auto parsed70 = parse_autoeq_preset(autoeq_70, 64);
    PHON_REQUIRE(parsed70.ok());
    auto imp_res = studio.import_autoeq_layer("AutoEQ Target", *parsed70.value, PeqLayerKind::AutoEqImport, false);
    PHON_REQUIRE(imp_res.ok());
    PHON_CHECK(studio.total_allocated_bands() == 64u);
    PHON_CHECK(studio.remaining_band_budget() == 0u);

    // Adding a 65th band must be rejected cleanly
    PHON_CHECK(!studio.add_band(base_id, peak).ok());

    // Apply all 64 bands live to SimulatedS40Transport via PhonGattClient (tests >31 batch splitting!)
    // Note: S40 reserves 10 of 64 hardware biquads when factory driver compensation is enabled,
    // so disabling factory compensation unlocks all 64 user sections.
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("S40-Studio-Sim").ok());
    PHON_CHECK(!studio.apply_live_to_phon(client, 48000u, 3000u).ok()); // 64 > 54 while factory comp ON
    PHON_REQUIRE(client.set_factory_compensation(false, 2000u).ok());
    auto applied = studio.apply_live_to_phon(client, 48000u, 3000u);
    PHON_REQUIRE(applied.ok());
    PHON_CHECK(*applied.value == 48000u);

    // Removing the AutoEQ layer and re-applying clears stale hardware slots cleanly
    PHON_REQUIRE(studio.remove_layer(*imp_res.value).ok());
    PHON_CHECK(studio.total_allocated_bands() == 2u);
    auto plan_after_remove = studio.compile(48000.0f);
    PHON_CHECK(plan_after_remove.active_band_count == 2u);
    PHON_CHECK(plan_after_remove.bands.size() == 64u); // 2 active + 62 disabled slots to clear HW
    PHON_CHECK(!plan_after_remove.bands[2].enabled);
    PHON_REQUIRE(studio.apply_live_to_phon(client, 48000u, 3000u).ok());
}

// 3. Psychoacoustics model (C1 Fletcher-Munson, C2 BS2B + M/S, C3 Warm Tube / Psycho-Bass)
PHON_TEST(v3_psychoacoustics_model_and_loudness_synthesis) {
    auto cfg = default_psychoacoustics_config();
    PHON_CHECK(validate_psychoacoustics_config(cfg).ok());

    apply_bs2b_preset(cfg.spatial, Bs2bPreset::Default700Hz);
    PHON_CHECK(cfg.spatial.crossfeed_fcut_hz == 700u);
    PHON_CHECK(std::fabs(cfg.spatial.crossfeed_feed_db - 4.5f) < 0.01f);

    apply_bs2b_preset(cfg.spatial, Bs2bPreset::JMeier);
    PHON_CHECK(cfg.spatial.crossfeed_fcut_hz == 650u);
    PHON_CHECK(std::fabs(cfg.spatial.crossfeed_feed_db - 9.5f) < 0.01f);

    // Fletcher-Munson band synthesis scales inversely with listening volume
    cfg.loudness.enabled = true;
    cfg.loudness.strength = 0.8f;
    cfg.loudness.listening_volume_pct = 20u;
    const auto low_vol_bands = synthesize_fletcher_munson_bands(cfg.loudness);
    PHON_REQUIRE(low_vol_bands.size() == 2u);
    PHON_CHECK(low_vol_bands[0].type == PhonFilterType::LowShelf);
    PHON_CHECK(low_vol_bands[1].type == PhonFilterType::HighShelf);
    PHON_CHECK(low_vol_bands[0].gain_db > 4.0f);

    cfg.loudness.listening_volume_pct = 75u;
    const auto high_vol_bands = synthesize_fletcher_munson_bands(cfg.loudness);
    PHON_REQUIRE(high_vol_bands.size() == 2u);
    PHON_CHECK(high_vol_bands[0].gain_db < low_vol_bands[0].gain_db);

    // Validation catches out-of-range fields
    auto bad = cfg;
    bad.spatial.stereo_width = 3.5f;
    PHON_CHECK(!validate_psychoacoustics_config(bad).ok());
    bad = cfg;
    bad.harmonics.psycho_bass_cutoff_hz = 20u;
    PHON_CHECK(!validate_psychoacoustics_config(bad).ok());
}

// 4. Crash Store 0x35 decoder (single + multi-slot, CRC validation, reason classification, Zero-PII report)
PHON_TEST(v3_crash_store_decoder_and_report_export) {
    std::array<uint32_t, 16> regs{};
    for (uint32_t i = 0; i < 16u; ++i) {
        regs[i] = 0x10000000u + i * 0x1111u;
    }
    const auto slot0 = encode_crash_slot(
        kCrashBank1Base, 123456u, regs, 0x04012340u, 0x04012300u, 0x00000007u, "WDT timeout in audio_task");
    const auto slot1 = encode_crash_slot(
        kCrashBank2Base, 654321u, regs, 0x04098760u, 0x04098720u, 0x00000003u, "ASSERT peq_commit\n\x01\x7F");

    auto dec0 = decode_crash_slot(slot0, 0);
    PHON_REQUIRE(dec0.ok());
    PHON_CHECK(dec0.value->crc_valid);
    PHON_CHECK(dec0.value->active_bank == CrashBank::Bank1);
    PHON_CHECK(dec0.value->reason == CrashReason::Watchdog);

    // Multi-slot buffer with an erased slot in between
    std::vector<uint8_t> multi;
    multi.insert(multi.end(), slot0.begin(), slot0.end());
    multi.insert(multi.end(), kCrashRecordSize, 0xFFu); // Erased slot skipped
    multi.insert(multi.end(), slot1.begin(), slot1.end());

    const auto slots = decode_crash_slots(multi);
    PHON_REQUIRE(slots.size() == 2u);
    PHON_CHECK(slots[0].slot_index == 0u);
    PHON_CHECK(slots[1].slot_index == 2u);
    PHON_CHECK(slots[1].reason == CrashReason::Assert);
    PHON_CHECK(slots[1].active_bank == CrashBank::Bank2);

    // decode_crash_dump selects latest valid slot (slot1)
    const auto latest = decode_crash_dump(multi);
    PHON_CHECK(latest.present);
    PHON_CHECK(latest.crc_valid);
    PHON_CHECK(latest.active_bank_base == kCrashBank2Base);
    PHON_CHECK(latest.uptime_ms == 654321u);

    // Corrupt CRC detected cleanly
    auto corrupt = slot0;
    corrupt[20] ^= 0xFFu;
    auto dec_corrupt = decode_crash_slot(corrupt, 0);
    PHON_REQUIRE(dec_corrupt.ok());
    PHON_CHECK(!dec_corrupt.value->crc_valid);

    // Read over simulated 0x35 GATT and format human-readable Zero-PII report
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    sim->set_simulated_crash_dump(slot1);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("S40-Crash-Sim").ok());
    auto dump_res = client.read_crash_dump(2000u);
    PHON_REQUIRE(dump_res.ok());
    PHON_CHECK(dump_res.value->present);
    PHON_CHECK(dump_res.value->crc_valid);
    const std::string report = format_crash_dump_report(*dump_res.value, true);
    PHON_CHECK(report.find("VALID") != std::string::npos);
    PHON_CHECK(report.find("Bank 2") != std::string::npos);
    PHON_CHECK(report.find("Firmware Assert") != std::string::npos);
    PHON_CHECK(report.find("RETI=0x04098760") != std::string::npos);
    PHON_CHECK(report.find("Raw 128B:") != std::string::npos);
    const std::string pii_prefix = std::string("/") + "Users" + "/";
    PHON_CHECK(report.find(pii_prefix) == std::string::npos);
}

// 5. PhonGattClient F5: Reactive Cache, Optimistic State Projection + Rollback on Timeout, and Fast Background Reconnect
PHON_TEST(v3_phon_optimistic_projection_rollback_and_background_reconnect) {
    // Part A: Optimistic state projection & automatic rollback on GATT timeout
    std::atomic<bool> drop_writes{false};
    std::atomic<int> connect_attempts{0};
    std::atomic<bool> fail_next_connect{false};

    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "FaultInjectedPhonBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) -> Result<void> {
        ++connect_attempts;
        if (fail_next_connect.exchange(false)) {
            return Result<void>::failure(ErrorCode::TransportError, "Simulated transient link error");
        }
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (drop_writes.load()) {
            return Result<void>::success(); // Blackhole packet -> triggers real GATT timeout!
        }
        return sim->write(ch, data);
    };
    bridge = std::make_shared<CallbackTransport>(std::move(hooks));
    sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) {
        bridge->deliver_rx(ch, bytes);
    });
    sim->set_state_callback([&](TransportChannel ch, bool connected, std::string_view reason) {
        bridge->deliver_state(ch, connected, reason);
    });

    std::mutex snap_mu;
    std::vector<PhonSessionSnapshot> history;
    PhonGattClient client(bridge);
    client.set_snapshot_callback([&](const PhonSessionSnapshot& s) {
        std::lock_guard<std::mutex> lk(snap_mu);
        history.push_back(s);
    });

    PHON_REQUIRE(client.connect("S40-F5-Sim").ok());
    auto initial = client.get_device_state(2000u);
    PHON_REQUIRE(initial.ok());
    const PhonAncMode baseline_anc = initial.value->anc_mode;
    PHON_CHECK(client.snapshot().has_device_state);
    PHON_CHECK(client.snapshot().device_state.anc_mode == baseline_anc);

    // Enable blackhole to force a real GATT timeout, then issue non-blocking optimistic ANC change
    drop_writes.store(true);
    const PhonAncMode target_anc = (baseline_anc == PhonAncMode::Transparency)
        ? PhonAncMode::Adaptive
        : PhonAncMode::Transparency;

    client.set_anc_optimistic(target_anc, PhonAncDepth::Deep, true, 120u);

    // IMMEDIATELY (zero blocking!) the cached snapshot reflects the optimistic projection!
    const auto immediate = client.snapshot();
    PHON_CHECK(immediate.device_state.anc_mode == target_anc);
    PHON_CHECK(immediate.pending_mutations >= 1u);
    PHON_CHECK(!immediate.last_mutation_rolled_back);

    // After the 120 ms GATT timeout, core automatically rolls back cleanly to baseline_anc!
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1000), [&]() {
        const auto s = client.snapshot();
        return s.pending_mutations == 0u && s.last_mutation_rolled_back;
    }));
    const auto rolled_back = client.snapshot();
    PHON_CHECK(rolled_back.device_state.anc_mode == baseline_anc);
    PHON_CHECK(rolled_back.last_error_code == ErrorCode::Timeout);

    // Restore link: optimistic mutation confirms cleanly without rollback
    drop_writes.store(false);
    client.set_anc_optimistic(target_anc, PhonAncDepth::Deep, true, 1000u);
    PHON_CHECK(client.snapshot().device_state.anc_mode == target_anc);
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1000), [&]() {
        const auto s = client.snapshot();
        return s.pending_mutations == 0u && !s.last_mutation_rolled_back;
    }));
    PHON_CHECK(client.snapshot().device_state.anc_mode == target_anc);

    // Part B: Fast background reconnect without blocking UI
    PhonReconnectPolicy policy{};
    policy.enabled = true;
    policy.initial_delay_ms = 30u;
    policy.max_delay_ms = 120u;
    policy.max_attempts = 5u;
    policy.auto_sync_on_reconnect = true;
    client.set_reconnect_policy(policy);

    // Simulate an unexpected link drop + 1 transient failure before succeeding
    fail_next_connect.store(true);
    const int attempts_before = connect_attempts.load();
    sim->disconnect(TransportChannel::PhonGatt);
    bridge->deliver_state(TransportChannel::PhonGatt, false, "Link supervision timeout");

    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        return client.connection_phase() == PhonConnectionPhase::Connected &&
               connect_attempts.load() >= attempts_before + 2;
    }));
    PHON_CHECK(client.is_connected());
    PHON_CHECK(client.snapshot().has_device_state);
}

// 6. OpenHaylouClient F5: Optimistic update + rollback on timeout & background reconnect
PHON_TEST(v3_phon_openhaylou_client_optimistic_rollback_and_reconnect) {
    std::atomic<bool> blackhole{false};
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "FaultInjectedClassicBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) {
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (blackhole.load()) {
            return Result<void>::failure(ErrorCode::Timeout, "Injected write timeout");
        }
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
    std::mutex mu;
    bool saw_optimistic_projection = false;
    bool saw_rollback = false;
    client.set_state_changed_callback([&](const DeviceState& st) {
        std::lock_guard<std::mutex> lk(mu);
        if (st.pending_optimistic_ops > 0u && st.game_mode_enabled) {
            saw_optimistic_projection = true;
        }
        if (st.last_optimistic_rolled_back && !st.game_mode_enabled) {
            saw_rollback = true;
        }
    });

    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());
    PHON_CHECK(!client.state().game_mode_enabled);

    blackhole.store(true);
    auto res = client.set_game_mode(true);
    PHON_CHECK(!res.ok());
    PHON_CHECK(!client.state().game_mode_enabled);
    PHON_CHECK(client.state().last_optimistic_rolled_back);
    PHON_CHECK(client.state().pending_optimistic_ops == 0u);
    {
        std::lock_guard<std::mutex> lk(mu);
        PHON_CHECK(saw_optimistic_projection);
        PHON_CHECK(saw_rollback);
    }

    // Background reconnect after drop
    blackhole.store(false);
    ReconnectPolicy rp{};
    rp.enabled = true;
    rp.initial_delay_ms = 25u;
    rp.max_delay_ms = 100u;
    rp.max_attempts = 4u;
    rp.auto_sync_on_reconnect = true;
    client.set_reconnect_policy(rp);

    sim->disconnect(TransportChannel::OpenHaylouControlRfcomm);
    bridge->deliver_state(TransportChannel::OpenHaylouControlRfcomm, false, "RFCOMM link lost");

    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        return client.is_connected();
    }));
}

// 7. C99 API round-trip for v3 Studio, AutoEQ, Psychoacoustics, Crash Report, and Reactive Snapshot
PHON_TEST(v3_c_api_studio_psycho_crash_and_snapshot) {
    // AutoEQ C API
    const char* txt = "Preamp: -3.5 dB\nFilter 1: ON PK Fc 1000 Hz Gain 3.5 dB Q 1.4\n";
    phon_autoeq_preset_t preset{};
    PHON_REQUIRE(phon_autoeq_parse(txt, std::strlen(txt), 64u, &preset) == PHON_OK);
    PHON_CHECK(preset.band_count == 1u);
    PHON_CHECK(preset.format == PHON_AUTOEQ_FMT_PARAMETRIC_TXT);

    // PEQ Studio C API
    phon_peq_studio_t* studio = phon_peq_studio_create(64u);
    PHON_REQUIRE(studio != nullptr);
    uint32_t layer_id = 0;
    PHON_REQUIRE(phon_peq_studio_import_autoeq(
        studio, "C-API Layer", txt, std::strlen(txt),
        PHON_PEQ_LAYER_AUTOEQ_IMPORT, false, &layer_id) == PHON_OK);
    phon_peq_studio_status_t st{};
    PHON_REQUIRE(phon_peq_studio_get_status(studio, 48000.0f, &st) == PHON_OK);
    PHON_CHECK(st.active_band_count == 1u);
    PHON_CHECK(st.remaining_band_budget == 63u);
    PHON_CHECK(st.is_dirty);

    const float freqs[2] = {100.0f, 1000.0f};
    phon_peq_response_point_t pts[2]{};
    PHON_CHECK(phon_peq_studio_evaluate_response(studio, freqs, 2u, 48000.0f, pts) == 2u);
    PHON_CHECK(pts[1].magnitude_db <= 0.15f);

    phon_peq_studio_mark_saved(studio);
    PHON_REQUIRE(phon_peq_studio_get_status(studio, 48000.0f, &st) == PHON_OK);
    PHON_CHECK(!st.is_dirty);
    phon_peq_studio_destroy(studio);

    // Psychoacoustics C API
    phon_psychoacoustics_config_t psy{};
    phon_psychoacoustics_defaults(&psy);
    PHON_CHECK(phon_psychoacoustics_validate(&psy) == PHON_OK);
    phon_psychoacoustics_apply_bs2b_preset(&psy, PHON_BS2B_CMOY);
    PHON_CHECK(psy.crossfeed_fcut_hz == 700u);
    psy.loudness_enabled = true;
    psy.loudness_volume_pct = 25u;
    phon_peq_band_t fm_bands[4]{};
    PHON_CHECK(phon_psychoacoustics_synthesize_loudness_bands(&psy, fm_bands, 4u) == 2u);

    // Crash dump C API + 2-slot multi-slot regression + Simulator injection + Zero-PII report
    std::array<uint32_t, 16> regs{};
    const auto old_slot = encode_crash_slot(
        kCrashBank1Base, 1500u, regs, 0x04001111u, 0x04001000u, 0x1u, "WDT old crash");
    const auto new_slot = encode_crash_slot(
        kCrashBank2Base, 9000u, regs, 0x04002222u, 0x04002000u, 0x2u, "ASSERT latest crash");
    std::vector<uint8_t> two_slots;
    two_slots.insert(two_slots.end(), old_slot.begin(), old_slot.end());
    two_slots.insert(two_slots.end(), new_slot.begin(), new_slot.end());

    phon_crash_dump_t c_dump{};
    PHON_REQUIRE(phon_decode_crash_dump(two_slots.data(), two_slots.size(), &c_dump) == PHON_OK);
    PHON_CHECK(c_dump.present && c_dump.crc_valid);
    PHON_CHECK(c_dump.total_bytes == 256u);
    PHON_CHECK(c_dump.uptime_ms == 9000u);
    PHON_CHECK(c_dump.reti == 0x04002222u);
    char report_buf[1024]{};
    const size_t rlen = phon_format_crash_report(&c_dump, false, report_buf, sizeof(report_buf));
    PHON_CHECK(rlen > 50u);
    PHON_CHECK(std::strstr(report_buf, "Firmware Assert") != nullptr);
    PHON_CHECK(std::strstr(report_buf, "Bank 2") != nullptr);
    PHON_CHECK(std::strstr(report_buf, "RETI=0x04002222") != nullptr);
    PHON_CHECK(std::strstr(report_buf, "RETI=0x04001111") == nullptr);

    // Phon reactive snapshot + async connect + 2-slot 0x35 read C API
    phon_transport_t* sim_tp = phon_transport_create_simulated_s40();
    PHON_REQUIRE(sim_tp != nullptr);
    phon_simulated_set_crash_dump(sim_tp, two_slots.data(), two_slots.size());
    phon_gatt_client_t* ofw = phon_gatt_client_create(sim_tp);
    PHON_REQUIRE(ofw != nullptr);

    std::atomic<int> snap_cb_count{0};
    phon_gatt_set_snapshot_callback(ofw, [](const phon_session_snapshot_t*, void* ud) {
        static_cast<std::atomic<int>*>(ud)->fetch_add(1);
    }, &snap_cb_count);

    phon_gatt_connect_async(ofw, "S40-CAPI-Sim", true);
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        phon_session_snapshot_t snap{};
        return phon_gatt_get_snapshot(ofw, &snap) == PHON_OK &&
               snap.connection == PHON_CONN_CONNECTED &&
               snap.has_device_state;
    }));
    PHON_CHECK(snap_cb_count.load() >= 2);

    // Read 2-slot crash dump over 0x35 via C API and verify report matches latest slot
    phon_crash_dump_t wire_dump{};
    uint8_t dev_status = 0;
    PHON_REQUIRE(phon_gatt_read_crash_dump(ofw, &wire_dump, 2000u, &dev_status) == PHON_OK);
    PHON_CHECK(wire_dump.present && wire_dump.crc_valid && wire_dump.reti == 0x04002222u);
    char wire_report[1024]{};
    PHON_CHECK(phon_format_crash_report(&wire_dump, false, wire_report, sizeof(wire_report)) > 50u);
    PHON_CHECK(std::strstr(wire_report, "RETI=0x04002222") != nullptr);
    PHON_CHECK(std::strstr(wire_report, "RETI=0x04001111") == nullptr);

    phon_gatt_set_anc_optimistic(ofw, 2u, 3u, true, 1500u);
    phon_session_snapshot_t snap{};
    PHON_REQUIRE(phon_gatt_get_snapshot(ofw, &snap) == PHON_OK);
    PHON_CHECK(snap.device_state.anc_mode == 2u);

    phon_gatt_client_destroy(ofw);
    phon_transport_destroy(sim_tp);
}

namespace {

std::vector<uint8_t> make_test_wav_pcm16(uint16_t channels, uint32_t sample_rate,
                                         const std::vector<int16_t>& interleaved) {
    const uint32_t data_bytes = static_cast<uint32_t>(interleaved.size() * 2u);
    const uint32_t riff_size = 36u + data_bytes;
    std::vector<uint8_t> w;
    w.reserve(44u + data_bytes);
    auto push_str = [&](const char* s) { w.insert(w.end(), s, s + 4); };
    auto push16 = [&](uint16_t v) {
        w.push_back(static_cast<uint8_t>(v & 0xFFu));
        w.push_back(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    };
    auto push32 = [&](uint32_t v) {
        for (int i = 0; i < 4; ++i) { w.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu)); }
    };
    push_str("RIFF");
    push32(riff_size);
    push_str("WAVE");
    push_str("fmt ");
    push32(16u);
    push16(1u); // PCM
    push16(channels);
    push32(sample_rate);
    push32(sample_rate * channels * 2u);
    push16(static_cast<uint16_t>(channels * 2u));
    push16(16u);
    push_str("data");
    push32(data_bytes);
    for (int16_t s : interleaved) {
        push16(static_cast<uint16_t>(s));
    }
    return w;
}

std::vector<uint8_t> make_test_wav_f32(uint16_t channels, uint32_t sample_rate,
                                       const std::vector<float>& interleaved) {
    const uint32_t data_bytes = static_cast<uint32_t>(interleaved.size() * 4u);
    const uint32_t riff_size = 36u + data_bytes;
    std::vector<uint8_t> w;
    w.reserve(44u + data_bytes);
    auto push_str = [&](const char* s) { w.insert(w.end(), s, s + 4); };
    auto push16 = [&](uint16_t v) {
        w.push_back(static_cast<uint8_t>(v & 0xFFu));
        w.push_back(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    };
    auto push32 = [&](uint32_t v) {
        for (int i = 0; i < 4; ++i) { w.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu)); }
    };
    push_str("RIFF");
    push32(riff_size);
    push_str("WAVE");
    push_str("fmt ");
    push32(16u);
    push16(3u); // IEEE float
    push16(channels);
    push32(sample_rate);
    push32(sample_rate * channels * 4u);
    push16(static_cast<uint16_t>(channels * 4u));
    push16(32u);
    push_str("data");
    push32(data_bytes);
    for (float f : interleaved) {
        uint32_t bits = 0;
        std::memcpy(&bits, &f, 4u);
        push32(bits);
    }
    return w;
}

} // namespace

// 8. Wave 2: Latest-Wins Conflated PEQ Transmitter (50 rapid drags -> <= 2 BLE transactions!)
PHON_TEST(v3_wave2_peq_conflated_50_drags_collapse) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::atomic<int> peq_0x14_writes{0};
    std::mutex last_mu;
    float last_sent_band0_gain = 0.0f;
    float last_sent_band1_gain = 0.0f;

    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "DelayedConflationBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) {
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        // S4 frame: [53 34 01 seq opcode len_lo len_hi payload... crc_lo crc_hi]
        if (ch == TransportChannel::PhonGatt && data.size() >= 10u && data[4] == 0x14u && data[7] == 0x01u) {
            ++peq_0x14_writes;
            const uint8_t cnt = data[7u + 12u];
            {
                std::lock_guard<std::mutex> lk(last_mu);
                for (uint8_t i = 0; i < cnt; ++i) {
                    const size_t base = 7u + 13u + static_cast<size_t>(i) * 16u;
                    if (base + 16u <= data.size() - 2u) {
                        uint32_t gbits = static_cast<uint32_t>(data[base + 12u]) |
                                         (static_cast<uint32_t>(data[base + 13u]) << 8u) |
                                         (static_cast<uint32_t>(data[base + 14u]) << 16u) |
                                         (static_cast<uint32_t>(data[base + 15u]) << 24u);
                        float g = 0.0f;
                        std::memcpy(&g, &gbits, 4u);
                        if (data[base] == 0u) { last_sent_band0_gain = g; }
                        if (data[base] == 1u) { last_sent_band1_gain = g; }
                    }
                }
            }
            // Simulate realistic ~35 ms BLE connection interval RTT so rapid UI drags overlap in-flight!
            std::this_thread::sleep_for(std::chrono::milliseconds(35));
        }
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
    PHON_REQUIRE(client.connect("S40-Conflate-Sim").ok());
    auto caps = client.get_capabilities(2000u);
    PHON_REQUIRE(caps.ok());
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::PeqStudioFastDelta));

    // Fire 50 rapid 120fps-style slider drag mutations in a tight loop!
    for (int step = 1; step <= 50; ++step) {
        PhonPeqDeltaRequest req{};
        req.flags = PhonPeqStudioFlags::ApplyPreamp | PhonPeqStudioFlags::AutoPreamp;
        req.preamp_left_db = -0.1f * static_cast<float>(step);
        req.preamp_right_db = -0.1f * static_cast<float>(step);

        PhonPeqBand b0{};
        b0.index = 0u;
        b0.channel_mask = 3u;
        b0.enabled = true;
        b0.type = PhonFilterType::Peaking;
        b0.frequency_hz = 1000.0f;
        b0.q = 1.4f;
        b0.gain_db = 0.1f * static_cast<float>(step); // Final = +5.0 dB
        req.bands.push_back(b0);

        if (step == 25) {
            PhonPeqBand b1{};
            b1.index = 1u;
            b1.channel_mask = 3u;
            b1.enabled = true;
            b1.type = PhonFilterType::LowShelf;
            b1.frequency_hz = 90.0f;
            b1.q = 0.707f;
            b1.gain_db = -2.5f; // Must NOT be lost when steps 26..50 only move band 0!
            req.bands.push_back(b1);
        }
        client.submit_peq_delta_conflated(std::move(req), 2000u);
    }

    // Immediate optimistic snapshot reflects step 50 right away
    PHON_CHECK(std::fabs(client.snapshot().peq_studio_state.preamp_left_db - (-5.0f)) < 0.05f);

    // Wait for worker to drain
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        return client.snapshot().pending_mutations == 0u && peq_0x14_writes.load() >= 1;
    }));

    // 50 rapid drags MUST collapse into <= 2 BLE 0x14 transactions!
    PHON_CHECK(peq_0x14_writes.load() <= 2);
    PHON_CHECK(client.peq_conflated_tx_count() <= 2u);
    {
        std::lock_guard<std::mutex> lk(last_mu);
        PHON_CHECK(std::fabs(last_sent_band0_gain - 5.0f) < 0.05f);
        PHON_CHECK(std::fabs(last_sent_band1_gain - (-2.5f)) < 0.05f);
    }

    // Verify 0x14 Save to Flash, Revert, and Reset Flat
    auto save_ack = client.save_peq_studio_to_flash(2000u);
    PHON_REQUIRE(save_ack.ok());
    PHON_CHECK((save_ack.value->flags & PhonPeqStudioFlags::Dirty) == 0u);
    PHON_CHECK(save_ack.value->active_band_count == 2u);

    auto reset_ack = client.reset_peq_studio_flat(2000u);
    PHON_REQUIRE(reset_ack.ok());
    PHON_CHECK(reset_ack.value->active_band_count == 0u);

    auto revert_ack = client.revert_peq_studio(2000u);
    PHON_REQUIRE(revert_ack.ok());
    PHON_CHECK(revert_ack.value->active_band_count == 2u);

    // Verify PeqStudioSession::apply_live_to_phon uses 1 single 0x14 packet for a single-band edit
    PeqStudioSession studio(54);
    auto lid = studio.add_layer("Live", PeqLayerKind::UserCustom);
    PHON_REQUIRE(lid.ok());
    PhonPeqBand b{};
    b.type = PhonFilterType::Peaking;
    b.frequency_hz = 2000.0f;
    b.q = 1.2f;
    b.gain_db = 3.0f;
    auto bid = studio.add_band(*lid.value, b);
    PHON_REQUIRE(bid.ok());
    const int before = peq_0x14_writes.load();
    auto applied = studio.apply_live_to_phon(client, 0u, 2000u);
    PHON_REQUIRE(applied.ok());
    PHON_CHECK(peq_0x14_writes.load() == before + 1);
}

// 9. Wave 2: Live Psychoacoustics (0x15) wire round-trip + optimistic rollback on timeout
PHON_TEST(v3_wave2_psychoacoustics_wire_and_optimistic_rollback) {
    std::atomic<bool> blackhole{false};
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "PsychoBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) {
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (blackhole.load()) { return Result<void>::success(); }
        return sim->write(ch, data);
    };
    bridge = std::make_shared<CallbackTransport>(std::move(hooks));
    sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) { bridge->deliver_rx(ch, bytes); });
    sim->set_state_callback([&](TransportChannel ch, bool c, std::string_view r) { bridge->deliver_state(ch, c, r); });

    PhonGattClient client(bridge);
    PHON_REQUIRE(client.connect("S40-Psycho-Sim").ok());
    auto caps = client.get_capabilities(2000u);
    PHON_REQUIRE(caps.ok());
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::Psychoacoustics));

    auto cfg = default_psychoacoustics_config();
    cfg.loudness.enabled = true;
    cfg.loudness.reference_spl_db = 82u;
    cfg.loudness.listening_volume_pct = 0xFFu; // Follow real A2DP volume step
    cfg.loudness.strength = 0.85f;
    apply_bs2b_preset(cfg.spatial, Bs2bPreset::Cmoy);
    cfg.spatial.mid_side_enabled = true;
    cfg.spatial.stereo_width = 1.35f;
    cfg.harmonics.tube_warmth_enabled = true;
    cfg.harmonics.tube_drive = 0.55f;
    cfg.harmonics.tube_even_bias = 0.80f;
    cfg.harmonics.tube_blend = 0.65f;
    cfg.harmonics.psycho_bass_enabled = true;
    cfg.harmonics.psycho_bass_cutoff_hz = 95u;
    cfg.harmonics.psycho_bass_blend = 0.45f;
    cfg.harmonics.psycho_bass_drive = 1.2f;

    auto set_res = client.set_psychoacoustics_config(cfg, 2000u);
    PHON_REQUIRE(set_res.ok());
    PHON_CHECK(set_res.value->loudness.enabled);
    PHON_CHECK(set_res.value->loudness.listening_volume_pct == 0xFFu);
    PHON_CHECK(set_res.value->spatial.bs2b_preset == Bs2bPreset::Cmoy);
    PHON_CHECK(std::fabs(set_res.value->spatial.stereo_width - 1.35f) < 0.02f);
    PHON_CHECK(set_res.value->harmonics.tube_warmth_enabled);
    PHON_CHECK(set_res.value->harmonics.psycho_bass_cutoff_hz == 95u);

    // Inject timeout -> optimistic toggle projects immediately, then rolls back cleanly!
    blackhole.store(true);
    auto next = cfg;
    next.harmonics.tube_warmth_enabled = false;
    client.set_psychoacoustics_config_optimistic(next, 120u);
    PHON_CHECK(!client.snapshot().psychoacoustics.harmonics.tube_warmth_enabled);
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1000), [&]() {
        const auto s = client.snapshot();
        return s.pending_mutations == 0u && s.last_mutation_rolled_back;
    }));
    PHON_CHECK(client.snapshot().psychoacoustics.harmonics.tube_warmth_enabled);
}

// 10. Wave 2: Convolver .wav/.irs parser, resampler, normalizer & 0x16 chunked upload
PHON_TEST(v3_wave2_convolver_wav_parser_and_upload) {
    // 44.1 kHz stereo 16-bit PCM with 2048 frames -> resampled to 48 kHz & truncated to 1024 taps
    std::vector<int16_t> pcm_44k(2048u * 2u, 0);
    pcm_44k[0] = 28000;
    pcm_44k[1] = 24000;
    for (size_t i = 1; i < 2048u; ++i) {
        const float decay = std::exp(-static_cast<float>(i) / 300.0f) * 8000.0f;
        pcm_44k[i * 2u + 0u] = static_cast<int16_t>(decay * std::sin(0.1f * static_cast<float>(i)));
        pcm_44k[i * 2u + 1u] = static_cast<int16_t>(decay * std::cos(0.1f * static_cast<float>(i)));
    }
    const auto wav_44k = make_test_wav_pcm16(2u, 44100u, pcm_44k);
    auto parsed = parse_impulse_response_wav(wav_44k, 1024u, 48000u, true);
    PHON_REQUIRE(parsed.ok());
    PHON_CHECK(parsed.value->channels == 2u);
    PHON_CHECK(parsed.value->taps == 1024u);
    PHON_CHECK(parsed.value->sample_rate_hz == 48000u);
    PHON_CHECK(parsed.value->resampled);
    PHON_CHECK(parsed.value->truncated);
    PHON_CHECK(parsed.value->normalized);
    PHON_CHECK(parsed.value->peak_linear > 0.05f && parsed.value->peak_linear <= 0.99f);
    PHON_CHECK(parsed.value->pcm_i16.size() == 2048u);

    // 48 kHz mono 32-bit IEEE float (512 taps)
    std::vector<float> f32_mono(512u, 0.0f);
    f32_mono[0] = 0.5f;
    f32_mono[10] = -0.25f;
    const auto wav_f32 = make_test_wav_f32(1u, 48000u, f32_mono);
    auto parsed_mono = parse_impulse_response_wav(wav_f32, 1024u, 48000u, true);
    PHON_REQUIRE(parsed_mono.ok());
    PHON_CHECK(parsed_mono.value->channels == 1u);
    PHON_CHECK(parsed_mono.value->taps == 512u);
    PHON_CHECK(!parsed_mono.value->resampled);
    PHON_CHECK(!parsed_mono.value->truncated);

    // Reject silent & non-RIFF inputs
    const std::vector<int16_t> silent(128u, 0);
    PHON_CHECK(!parse_impulse_response_wav(make_test_wav_pcm16(1u, 48000u, silent)).ok());
    const std::vector<uint8_t> junk(64u, 0xAAu);
    PHON_CHECK(!parse_impulse_response_wav(junk).ok());

    // Upload over 0x16 GATT to SimulatedS40Transport
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("S40-Conv-Sim").ok());
    auto up = client.upload_convolver_wav(wav_44k, 1024u, 3000u);
    PHON_REQUIRE(up.ok());
    PHON_CHECK(up.value->enabled);
    PHON_CHECK(up.value->channels == 2u);
    PHON_CHECK(up.value->loaded_taps == 1024u);
    PHON_CHECK(up.value->sample_rate_hz == 48000u);

    auto params = client.set_convolver_params(true, 65u, -15, 2000u);
    PHON_REQUIRE(params.ok());
    PHON_CHECK(params.value->wet_pct == 65u);
    PHON_CHECK(params.value->gain_db_x10 == -15);

    auto cleared = client.clear_convolver_ir(2000u);
    PHON_REQUIRE(cleared.ok());
    PHON_CHECK(!cleared.value->enabled);
    PHON_CHECK(cleared.value->loaded_taps == 0u);
}

// 11. Wave 2: Extended 0x20 Peripherals (Touch Palm-to-Transparency, 2-Color LED, IMU, Sleep) + C99 API
PHON_TEST(v3_wave2_peripherals_and_c_api) {
    phon_transport_t* sim_tp = phon_transport_create_simulated_s40();
    PHON_REQUIRE(sim_tp != nullptr);
    phon_gatt_client_t* ofw = phon_gatt_client_create(sim_tp);
    PHON_REQUIRE(ofw != nullptr);
    PHON_REQUIRE(phon_gatt_connect(ofw, "S40-Wave2-CAPI") == PHON_OK);

    // Extended 0x20 Peripherals
    phon_peripheral_config_t pcfg{};
    phon_peripheral_config_defaults(&pcfg);
    pcfg.touch_flags = PHON_TOUCH_FLAG_ENABLED | PHON_TOUCH_FLAG_PALM_TRANSPARENCY | PHON_TOUCH_FLAG_PALM_DUCK_MEDIA;
    pcfg.palm_hold_ms_x10 = 40u; // 400 ms
    pcfg.palm_duck_pct = 80u;
    pcfg.led_mode = PHON_LED_MODE_OFF_SILENT;
    pcfg.led_brightness_pct = 0u;
    pcfg.led_color_mask = PHON_LED_COLOR_WHITE;
    pcfg.imu_flags = PHON_IMU_FLAG_WEAR_DETECT | PHON_IMU_FLAG_HEAD_SHAKE_SPEAK_GATE;
    pcfg.auto_off_minutes = 30u;

    phon_peripheral_config_t p_out{};
    uint8_t dev_st = 0;
    PHON_REQUIRE(phon_gatt_set_peripheral_config(ofw, &pcfg, &p_out, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(p_out.palm_hold_ms_x10 == 40u);
    PHON_CHECK(p_out.led_mode == PHON_LED_MODE_OFF_SILENT);
    PHON_CHECK(p_out.auto_off_minutes == 30u);

    // Live Psychoacoustics C API (0x15)
    phon_psychoacoustics_config_t psy{};
    phon_psychoacoustics_defaults(&psy);
    psy.loudness_enabled = true;
    psy.loudness_volume_pct = 0xFFu;
    psy.tube_warmth_enabled = true;
    psy.tube_drive = 0.4f;
    phon_psychoacoustics_config_t psy_out{};
    PHON_REQUIRE(phon_gatt_set_psychoacoustics(ofw, &psy, &psy_out, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(psy_out.loudness_enabled && psy_out.tube_warmth_enabled);

    // Convolver C API (0x16)
    std::vector<int16_t> impulse(256u, 0);
    impulse[0] = 30000;
    const auto wav = make_test_wav_pcm16(1u, 48000u, impulse);
    phon_ir_info_t info{};
    PHON_REQUIRE(phon_convolver_parse_wav(wav.data(), wav.size(), 1024u, &info) == PHON_OK);
    PHON_CHECK(info.taps == 256u && info.channels == 1u);
    phon_convolver_status_t cst{};
    PHON_REQUIRE(phon_gatt_upload_convolver_wav(ofw, wav.data(), wav.size(), 1024u, &cst, 3000u, &dev_st) == PHON_OK);
    PHON_CHECK(cst.enabled && cst.loaded_taps == 256u);

    // Wave 2 snapshot C API
    phon_wave2_snapshot_t w2{};
    PHON_REQUIRE(phon_gatt_get_wave2_snapshot(ofw, &w2) == PHON_OK);
    PHON_CHECK(w2.has_psychoacoustics && w2.psychoacoustics.tube_warmth_enabled);
    PHON_CHECK(w2.has_convolver_status && w2.convolver_status.loaded_taps == 256u);
    PHON_CHECK(w2.has_peripheral_config && w2.peripheral_config.auto_off_minutes == 30u);

    phon_gatt_client_destroy(ofw);
    phon_transport_destroy(sim_tp);
}

// 12. Wave 2 edge-case regressions (#177): sticky conflation flags/preamp, >30-band conflated chunking,
//     and empty convolver channels==0 when loaded_taps==0
PHON_TEST(v3_wave2_edge_regressions_conflation_45bands_and_empty_convolver) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::atomic<bool> hold_first_write{true};
    std::mutex mu;
    std::vector<uint8_t> seen_flags;
    std::vector<float> seen_preamp_l;

    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "EdgeRegressionBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) {
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (ch == TransportChannel::PhonGatt && data.size() >= 19u && data[4] == 0x14u && data[7] == 0x01u) {
            uint32_t pl_bits = static_cast<uint32_t>(data[11]) | (static_cast<uint32_t>(data[12]) << 8u) |
                               (static_cast<uint32_t>(data[13]) << 16u) | (static_cast<uint32_t>(data[14]) << 24u);
            float pl = 0.0f;
            std::memcpy(&pl, &pl_bits, 4u);
            {
                std::lock_guard<std::mutex> lk(mu);
                seen_flags.push_back(data[8]);
                seen_preamp_l.push_back(pl);
            }
            if (hold_first_write.exchange(false)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
            }
        }
        return sim->write(ch, data);
    };
    bridge = std::make_shared<CallbackTransport>(std::move(hooks));
    sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) { bridge->deliver_rx(ch, bytes); });
    sim->set_state_callback([&](TransportChannel ch, bool c, std::string_view r) { bridge->deliver_state(ch, c, r); });

    PhonGattClient client(bridge);
    PHON_REQUIRE(client.connect("S40-Edge-Sim").ok());

    // 1) First request triggers in-flight 40 ms wait
    PhonPeqDeltaRequest req0{};
    req0.flags = PhonPeqStudioFlags::ApplyPreamp;
    req0.preamp_left_db = -1.0f;
    req0.preamp_right_db = -1.0f;
    client.submit_peq_delta_conflated(req0, 2000u);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    // 2) Pending slot gets ReplaceAll + ApplyPreamp (-4.5 dB), then incremental delta WITHOUT ReplaceAll/ApplyPreamp (0 dB)
    PhonPeqDeltaRequest req1{};
    req1.flags = PhonPeqStudioFlags::ReplaceAll | PhonPeqStudioFlags::ApplyPreamp;
    req1.preamp_left_db = -4.5f;
    req1.preamp_right_db = -4.5f;
    PhonPeqBand b0{};
    b0.index = 0u; b0.frequency_hz = 100.0f; b0.gain_db = 4.5f;
    req1.bands.push_back(b0);
    client.submit_peq_delta_conflated(req1, 2000u);

    PhonPeqDeltaRequest req2{};
    req2.flags = 0u; // No ReplaceAll, no ApplyPreamp, preamp_left_db = 0.0f
    PhonPeqBand b1{};
    b1.index = 1u; b1.frequency_hz = 2000.0f; b1.gain_db = 2.0f;
    req2.bands.push_back(b1);
    client.submit_peq_delta_conflated(req2, 2000u);

    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        return client.snapshot().pending_mutations == 0u;
    }));
    {
        std::lock_guard<std::mutex> lk(mu);
        PHON_REQUIRE(seen_flags.size() >= 2u);
        PHON_CHECK((seen_flags.back() & PhonPeqStudioFlags::ReplaceAll) != 0u);
        PHON_CHECK((seen_flags.back() & PhonPeqStudioFlags::ApplyPreamp) != 0u);
        PHON_CHECK(std::fabs(seen_preamp_l.back() - (-4.5f)) < 0.05f);
    }

    // 3) >30 bands (45 bands) via PeqStudioSession::apply_live_conflated must deliver ALL 45 bands!
    PeqStudioSession studio(54);
    auto lid = studio.add_layer("AutoEQ-45", PeqLayerKind::AutoEqImport);
    PHON_REQUIRE(lid.ok());
    for (int i = 0; i < 45; ++i) {
        PhonPeqBand b{};
        b.type = PhonFilterType::Peaking;
        b.frequency_hz = 50.0f + static_cast<float>(i) * 300.0f;
        b.q = 2.0f;
        b.gain_db = 1.5f;
        PHON_REQUIRE(studio.add_band(*lid.value, b).ok());
    }
    studio.apply_live_conflated(client, 48000.0f, 2000u);
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1500), [&]() {
        return client.snapshot().pending_mutations == 0u &&
               client.snapshot().peq_studio_state.active_band_count == 45u;
    }));
    auto st = client.get_peq_studio_state(2000u);
    PHON_REQUIRE(st.ok());
    PHON_CHECK(st.value->active_band_count == 45u);

    // 4) Empty convolver status with channels==0 && loaded_taps==0 must decode cleanly
    std::shared_ptr<CallbackTransport> conv_tp;
    CallbackTransport::Hooks chooks{};
    chooks.name = "EmptyConvolverMock";
    chooks.connect_fn = [](TransportChannel, std::string_view, std::string_view) { return Result<void>::success(); };
    chooks.disconnect_fn = [](TransportChannel) {};
    chooks.is_connected_fn = [](TransportChannel) { return true; };
    chooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (ch == TransportChannel::PhonGatt && data.size() >= 10u && data[4] == 0x16u) {
            // Reply with status=OK + 12B convolver status where channels=0, loaded_taps=0, max_taps=1024, sr=48000
            std::vector<uint8_t> frame{PHON_FRAME_MAGIC_0, PHON_FRAME_MAGIC_1, PHON_PROTO_VER,
                                       data[3], static_cast<uint8_t>(0x16u | PHON_RSP_FLAG), 13u, 0u,
                                       0x00u, /* status OK */
                                       0x00u, /* enabled=0 */
                                       0x00u, /* channels=0 (empty IR!) */
                                       100u,  /* wet_pct */
                                       0u,    /* gain_db_x10 */
                                       0u, 0u, /* loaded_taps=0 */
                                       0x00u, 0x04u, /* max_taps=1024 */
                                       0x80u, 0xBBu, 0x00u, 0x00u}; /* sr=48000 */
            uint16_t crc = 0xFFFFu;
            for (uint8_t byte : frame) {
                crc ^= static_cast<uint16_t>(byte) << 8u;
                for (int bit = 0; bit < 8; ++bit) {
                    crc = static_cast<uint16_t>((crc & 0x8000u) ? ((crc << 1u) ^ 0x1021u) : (crc << 1u));
                }
            }
            frame.push_back(static_cast<uint8_t>(crc & 0xFFu));
            frame.push_back(static_cast<uint8_t>((crc >> 8u) & 0xFFu));
            conv_tp->deliver_rx(ch, frame);
        }
        return Result<void>::success();
    };
    conv_tp = std::make_shared<CallbackTransport>(std::move(chooks));
    PhonGattClient conv_client(conv_tp);
    PHON_REQUIRE(conv_client.connect("S40-EmptyConv").ok());
    auto cst = conv_client.get_convolver_status(2000u);
    PHON_REQUIRE(cst.ok());
    PHON_CHECK(!cst.value->enabled);
    PHON_CHECK(cst.value->channels == 0u);
    PHON_CHECK(cst.value->loaded_taps == 0u);
    PHON_CHECK(cst.value->max_taps == 1024u);
}

// 13. Wave 3 D1: Dual-Mode Multipoint (0x25) host list, active switch, 0x09 async event, optimistic rollback
PHON_TEST(v3_wave3_multipoint_events_and_optimistic_rollback) {
    std::atomic<bool> blackhole{false};
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    std::shared_ptr<CallbackTransport> bridge;
    CallbackTransport::Hooks hooks{};
    hooks.name = "MultipointBridge";
    hooks.connect_fn = [&](TransportChannel ch, std::string_view addr, std::string_view uuid) {
        return sim->connect(ch, addr, uuid);
    };
    hooks.disconnect_fn = [&](TransportChannel ch) { sim->disconnect(ch); };
    hooks.is_connected_fn = [&](TransportChannel ch) { return sim->is_connected(ch); };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) -> Result<void> {
        if (blackhole.load()) { return Result<void>::success(); }
        return sim->write(ch, data);
    };
    bridge = std::make_shared<CallbackTransport>(std::move(hooks));
    sim->set_rx_callback([&](TransportChannel ch, std::span<const uint8_t> bytes) { bridge->deliver_rx(ch, bytes); });
    sim->set_state_callback([&](TransportChannel ch, bool c, std::string_view r) { bridge->deliver_state(ch, c, r); });

    PhonGattClient client(bridge);
    PHON_REQUIRE(client.connect("S40-MP-Sim").ok());
    auto caps = client.get_capabilities(2000u);
    PHON_REQUIRE(caps.ok());
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::Multipoint));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::FastSwiftPair));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::FindMyBeacons));

    auto mp = client.get_multipoint_state(2000u);
    PHON_REQUIRE(mp.ok());
    PHON_CHECK(mp.value->enabled);
    PHON_CHECK(mp.value->hosts.size() == 2u);
    PHON_CHECK(mp.value->active_slot == 0u);
    PHON_CHECK(mp.value->hosts[0].name == "Studio Laptop");
    PHON_CHECK(mp.value->hosts[1].name == "Mobile Phone");

    // Switch active source to slot 1 -> confirms and emits 0x7F evt 0x09
    auto sw = client.switch_multipoint_active_host(1u, 2000u);
    PHON_REQUIRE(sw.ok());
    PHON_CHECK(sw.value->active_slot == 1u);
    PHON_CHECK((sw.value->hosts[1].flags & PhonMultipointHostFlags::ActiveAudioSource) != 0u);
    PHON_CHECK((sw.value->hosts[0].flags & PhonMultipointHostFlags::ActiveAudioSource) == 0u);
    auto evts = client.take_events();
    bool saw_0x09 = false;
    for (const auto& e : evts) {
        if (e.id == PhonEventIds::MultipointChanged) {
            auto dec = decode_multipoint_state(e.payload);
            PHON_CHECK(dec.ok() && dec.value->active_slot == 1u);
            saw_0x09 = true;
        }
    }
    PHON_CHECK(saw_0x09);

    // Optimistic switch back to slot 0 under timeout -> projects slot 0 immediately, then rolls back to slot 1!
    blackhole.store(true);
    client.switch_multipoint_active_host_optimistic(0u, 120u);
    PHON_CHECK(client.snapshot().multipoint_state.active_slot == 0u);
    PHON_REQUIRE(wait_until(std::chrono::milliseconds(1000), [&]() {
        const auto s = client.snapshot();
        return s.pending_mutations == 0u && s.last_mutation_rolled_back;
    }));
    PHON_CHECK(client.snapshot().multipoint_state.active_slot == 1u);

    // Restore link & test policy + disconnect slot 1 (fallback active to slot 0)
    blackhole.store(false);
    auto pol = client.set_multipoint_config(true, PhonMultipointPolicy::ManualLock, 2000u);
    PHON_REQUIRE(pol.ok());
    PHON_CHECK(pol.value->policy == PhonMultipointPolicy::ManualLock);

    auto disc = client.disconnect_multipoint_host(1u, 2000u);
    PHON_REQUIRE(disc.ok());
    PHON_CHECK((disc.value->hosts[1].flags & PhonMultipointHostFlags::Connected) == 0u);
    PHON_CHECK(disc.value->active_slot == 0u);
}

// 14. Wave 3 D2: Google Fast Pair & Microsoft Swift Pair (0x26) + write-only Anti-Spoofing 32B key
PHON_TEST(v3_wave3_fast_swift_pair_and_key_security) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("S40-Pair-Sim").ok());

    PhonPairingProtoConfig cfg{};
    cfg.fast_pair_enabled = true;
    cfg.swift_pair_enabled = true;
    cfg.fast_pair_discoverable_only = true;
    cfg.fast_pair_model_id = {0x5A, 0x3C, 0x19};
    cfg.fast_pair_tx_power_dbm = -58;
    cfg.swift_pair_interval_ms = 320u;
    cfg.swift_pair_icon = PhonSwiftPairIcon::Headphones;
    cfg.swift_pair_name = "S40 Studio Pro";

    auto set_res = client.set_pairing_proto_config(cfg, 2000u);
    PHON_REQUIRE(set_res.ok());
    PHON_CHECK(set_res.value->fast_pair_enabled);
    PHON_CHECK(set_res.value->swift_pair_enabled);
    PHON_CHECK(!set_res.value->fast_pair_key_loaded);
    PHON_CHECK(set_res.value->fast_pair_model_id == cfg.fast_pair_model_id);
    PHON_CHECK(set_res.value->swift_pair_name == "S40 Studio Pro");

    // Reject wrong key size
    std::array<uint8_t, 16> short_key{};
    PHON_CHECK(!client.set_fast_pair_anti_spoofing_key(short_key, 2000u).ok());

    // Provision 32B private key (write-only -> sets fast_pair_key_loaded=true)
    std::array<uint8_t, 32> key32{};
    for (size_t i = 0; i < 32u; ++i) { key32[i] = static_cast<uint8_t>(i + 1u); }
    auto provisioned = client.set_fast_pair_anti_spoofing_key(key32, 2000u);
    PHON_REQUIRE(provisioned.ok());
    PHON_CHECK(provisioned.value->fast_pair_key_loaded);

    // Clear key with empty span -> fast_pair_key_loaded=false
    auto cleared = client.set_fast_pair_anti_spoofing_key({}, 2000u);
    PHON_REQUIRE(cleared.ok());
    PHON_CHECK(!cleared.value->fast_pair_key_loaded);
}

// 15. Wave 3 D3: Find-My Siren + MaclessHaystack / Google FMDN periodic-wakeup beacons (0x27) + Wave 3 C99 API
PHON_TEST(v3_wave3_find_my_siren_beacons_and_c_api) {
    phon_transport_t* sim_tp = phon_transport_create_simulated_s40();
    PHON_REQUIRE(sim_tp != nullptr);
    phon_gatt_client_t* ofw = phon_gatt_client_create(sim_tp);
    PHON_REQUIRE(ofw != nullptr);
    PHON_REQUIRE(phon_gatt_connect(ofw, "S40-Wave3-CAPI") == PHON_OK);

    uint8_t dev_st = 0;

    // D1 Multipoint via C API
    phon_multipoint_state_t mp{};
    PHON_REQUIRE(phon_gatt_get_multipoint_state(ofw, &mp, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(mp.enabled && mp.host_count == 2u && mp.active_slot == 0u);
    PHON_REQUIRE(phon_gatt_switch_multipoint_active(ofw, 1u, &mp, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(mp.active_slot == 1u);

    // D2 Fast/Swift Pair via C API
    phon_pairing_proto_config_t pcfg{};
    phon_pairing_proto_defaults(&pcfg);
    pcfg.swift_pair_enabled = true;
    pcfg.fast_pair_enabled = true;
    pcfg.fast_pair_model_id[0] = 0x11u;
    pcfg.fast_pair_model_id[1] = 0x22u;
    pcfg.fast_pair_model_id[2] = 0x33u;
    phon_pairing_proto_config_t pout{};
    PHON_REQUIRE(phon_gatt_set_pairing_proto_config(ofw, &pcfg, &pout, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(pout.swift_pair_enabled && pout.fast_pair_enabled);
    uint8_t fp_key[32];
    std::memset(fp_key, 0x42, sizeof(fp_key));
    PHON_REQUIRE(phon_gatt_set_fast_pair_key(ofw, fp_key, sizeof(fp_key), &pout, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(pout.fast_pair_key_loaded);

    // D3 Find-My Siren + Apple 28B & Google 32B keys + soft_poweroff periodic wakeup via C API
    phon_find_my_state_t fm{};
    PHON_REQUIRE(phon_gatt_set_find_my_siren(ofw, true, 95u, 45u, &fm, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(fm.siren_active && fm.siren_volume_pct == 95u && fm.siren_remaining_s == 45u);

    phon_find_my_beacon_config_t bcfg{};
    phon_find_my_beacon_defaults(&bcfg);
    bcfg.apple_haystack_enabled = true;
    bcfg.google_fmdn_enabled = true;
    bcfg.periodic_wake_enabled = true;
    bcfg.wake_interval_s = 600u;
    bcfg.burst_duration_s = 4u;
    bcfg.beacon_tx_power_dbm = 4;
    bcfg.key_rotation_min = 30u;
    PHON_REQUIRE(phon_gatt_set_find_my_beacon_config(ofw, &bcfg, &fm, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(fm.apple_haystack_enabled && fm.google_fmdn_enabled && fm.periodic_wake_enabled);
    PHON_CHECK(fm.wake_interval_s == 600u && fm.burst_duration_s == 4u && fm.key_rotation_min == 30u);

    // Wrong key length rejected
    uint8_t bad_apple_key[20];
    std::memset(bad_apple_key, 0x77, sizeof(bad_apple_key));
    PHON_CHECK(phon_gatt_set_find_my_beacon_key(
        ofw, PHON_FINDMY_NET_APPLE, bad_apple_key, sizeof(bad_apple_key), &fm, 2000u, &dev_st) == PHON_ERR_INVALID_ARG);

    uint8_t apple_key[28];
    uint8_t google_key[32];
    std::memset(apple_key, 0xA1, sizeof(apple_key));
    std::memset(google_key, 0xB2, sizeof(google_key));
    PHON_REQUIRE(phon_gatt_set_find_my_beacon_key(
        ofw, PHON_FINDMY_NET_APPLE, apple_key, sizeof(apple_key), &fm, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(fm.apple_key_loaded && !fm.google_key_loaded);
    PHON_REQUIRE(phon_gatt_set_find_my_beacon_key(
        ofw, PHON_FINDMY_NET_GOOGLE, google_key, sizeof(google_key), &fm, 2000u, &dev_st) == PHON_OK);
    PHON_CHECK(fm.apple_key_loaded && fm.google_key_loaded);

    // Stop siren optimistically
    phon_gatt_set_find_my_siren_optimistic(ofw, false, 95u, 0u, 2000u);
    phon_wave3_snapshot_t w3{};
    PHON_REQUIRE(phon_gatt_get_wave3_snapshot(ofw, &w3) == PHON_OK);
    PHON_CHECK(w3.has_multipoint_state && w3.multipoint_state.active_slot == 1u);
    PHON_CHECK(w3.has_pairing_proto_config && w3.pairing_proto_config.fast_pair_key_loaded);
    PHON_CHECK(w3.has_find_my_state && !w3.find_my_state.siren_active && w3.find_my_state.wake_interval_s == 600u);

    phon_gatt_client_destroy(ofw);
    phon_transport_destroy(sim_tp);
}

PHON_TEST(v3_peq_auto_preamp_no_double_count_and_autoeq_edge_cases) {
    // 1. Preamp double-counting guard in PeqStudioSession::build_delta_request
    PeqStudioSession studio(54);
    auto lid = studio.add_layer("AutoEQ", PeqLayerKind::AutoEqImport);
    PHON_REQUIRE(lid.ok());

    PhonPeqBand peak{};
    peak.enabled = true;
    peak.type = PhonFilterType::Peaking;
    peak.frequency_hz = 3150.0f;
    peak.q = 8.0f;
    peak.gain_db = 6.5f;
    PHON_REQUIRE(studio.add_band(*lid.value, peak).ok());

    studio.set_auto_preamp(true);
    const float preview_db = studio.auto_preamp_preview_db(48000.0f);
    PHON_CHECK(preview_db <= -6.2f && preview_db >= -7.0f);

    const auto auto_req = studio.build_delta_request(48000.0f, true);
    PHON_CHECK((auto_req.flags & PhonPeqStudioFlags::AutoPreamp) != 0u);
    PHON_CHECK((auto_req.flags & PhonPeqStudioFlags::ApplyPreamp) == 0u);
    PHON_CHECK(std::fabs(auto_req.preamp_left_db) < 1.0e-5f);
    PHON_CHECK(std::fabs(auto_req.preamp_right_db) < 1.0e-5f);

    // Switching to manual preamp sets ApplyPreamp, clears AutoPreamp, and sends manual gains
    studio.set_auto_preamp(false);
    studio.set_manual_preamp(-3.5f, -4.0f);
    const auto manual_req = studio.build_delta_request(48000.0f, true);
    PHON_CHECK((manual_req.flags & PhonPeqStudioFlags::AutoPreamp) == 0u);
    PHON_CHECK((manual_req.flags & PhonPeqStudioFlags::ApplyPreamp) != 0u);
    PHON_CHECK(std::fabs(manual_req.preamp_left_db - (-3.5f)) < 1.0e-4f);
    PHON_CHECK(std::fabs(manual_req.preamp_right_db - (-4.0f)) < 1.0e-4f);

    // 2. Comprehensive AutoEQ .txt parsing: OFF None, ON None, bare None, OFF Fc 0 Hz,
    //    full filter names, two-word names, BW Oct, attached units, Preamp, shelf default Q=0.7071
    constexpr const char* kComplexTxt =
        "Preamp: -6.2dB\n"
        "Filter 1: OFF None\n"
        "Filter 2: ON None\n"
        "Filter 3: None\n"
        "Filter 4: OFF PK Fc 0 Hz Gain 0.0 dB Q 1.00\n"
        "Filter 5: ON PEAKING Fc 105Hz Gain +4.2dB BW Oct 1.0\n"
        "Filter 6: ON LOWSHELF Fc 80 Hz Gain 3.0 dB\n"
        "Filter 7: ON High Shelf Fc 10000 Hz Gain -2.0 dB\n"
        "Filter 8: ON LPF Fc 16000 Hz\n"
        "Filter 9: ON HPF Fc 22 Hz Q 0.707\n"
        "Filter 10: ON NOTCH Fc 6000 Hz Q 6.0\n"
        "Filter 11: ON BANDPASS Fc 1000 Hz BW 0.5 Oct\n"
        "Filter 12: ON ALLPASS Fc 2500 Hz Q 1.2\n";

    auto parsed_txt = parse_autoeq_preset(kComplexTxt, 64u);
    PHON_REQUIRE(parsed_txt.ok());
    const auto& p = *parsed_txt.value;
    PHON_CHECK(p.has_preamp && std::fabs(p.preamp_db - (-6.2f)) < 0.01f);
    PHON_CHECK(p.warnings.empty());
    PHON_REQUIRE(p.bands.size() == 8u);
    PHON_CHECK(p.bands[0].type == PhonFilterType::Peaking &&
                std::fabs(p.bands[0].frequency_hz - 105.0f) < 0.01f &&
                std::fabs(p.bands[0].gain_db - 4.2f) < 0.01f &&
                std::fabs(p.bands[0].q - 1.4142f) < 0.01f);
    PHON_CHECK(p.bands[1].type == PhonFilterType::LowShelf &&
                std::fabs(p.bands[1].q - 0.7071f) < 0.005f);
    PHON_CHECK(p.bands[2].type == PhonFilterType::HighShelf &&
                std::fabs(p.bands[2].q - 0.7071f) < 0.005f);
    PHON_CHECK(p.bands[3].type == PhonFilterType::LowPass &&
                std::fabs(p.bands[3].q - 0.7071f) < 0.005f);
    PHON_CHECK(p.bands[4].type == PhonFilterType::HighPass);
    PHON_CHECK(p.bands[5].type == PhonFilterType::Notch && std::fabs(p.bands[5].gain_db) < 1e-4f);
    PHON_CHECK(p.bands[6].type == PhonFilterType::BandPass &&
                std::fabs(p.bands[6].q - 2.8709f) < 0.02f);
    PHON_CHECK(p.bands[7].type == PhonFilterType::AllPass);

    // 3. JSON "type": "None" skipped cleanly + fit_peq_bands_to_limit(54) preserves structural & high-gain bands
    constexpr const char* kJsonWithNone = R"({
        "Name": "Edge-JSON",
        "PreampDb": -4.5,
        "Filters": [
            {"type": "None", "fc": 0, "gain": 0},
            {"type": "LOWSHELF", "fc": 95, "gain": 3.5},
            {"type": "PEAKING", "fc": 4200, "gain": 5.0, "bw": 1.0}
        ]
    })";
    auto parsed_json = parse_autoeq_preset(kJsonWithNone, 54u);
    PHON_REQUIRE(parsed_json.ok());
    PHON_CHECK(parsed_json.value->warnings.empty());
    PHON_REQUIRE(parsed_json.value->bands.size() == 2u);
    PHON_CHECK(parsed_json.value->bands[0].type == PhonFilterType::LowShelf &&
                std::fabs(parsed_json.value->bands[0].q - 0.7071f) < 0.005f);
    PHON_CHECK(parsed_json.value->bands[1].type == PhonFilterType::Peaking &&
                std::fabs(parsed_json.value->bands[1].q - 1.4142f) < 0.01f);

    std::vector<PhonPeqBand> many_bands;
    many_bands.reserve(70u);
    for (size_t i = 0; i < 70u; ++i) {
        PhonPeqBand b{};
        b.channel_mask = 3u;
        b.enabled = (i >= 6u); // first 6 disabled -> must drop first
        b.type = (i == 69u) ? PhonFilterType::HighPass : PhonFilterType::Peaking;
        b.frequency_hz = 30.0f + static_cast<float>(i) * 200.0f;
        b.q = 1.5f;
        b.gain_db = (i < 16u) ? 0.01f : (1.0f + static_cast<float>(i % 10u));
        many_bands.push_back(b);
    }
    uint32_t dropped = 0u;
    auto fitted54 = fit_peq_bands_to_limit(many_bands, 54u, &dropped);
    PHON_CHECK(fitted54.size() == 54u);
    PHON_CHECK(dropped == 16u);
    PHON_CHECK(fitted54.back().type == PhonFilterType::HighPass);
    for (size_t i = 0; i < fitted54.size(); ++i) {
        PHON_CHECK(fitted54[i].index == static_cast<uint8_t>(i));
        PHON_CHECK(fitted54[i].enabled);
    }
}

// End-to-End Stage 4 Matrix: 64-band 0x14 ACT_GET_BANDS chunking, layers, Save/Revert,
// USB-C UAC (codec=7), LE Audio CIS + encrypted Auracast BIS broadcast_code, Smart ANC + Fit + STC,
// Convolver + Psychoacoustics, Crash Dump (0x35), LED/Touch/IMU/Sleep, Fast Pair / Find-My.
PHON_TEST(v3_full_phon_e2e_simulated_matrix) {
    auto transport = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(transport);
    PHON_REQUIRE(client.connect("Phon-S40-Sim").ok());

    // 1. Multi-chunk 0x14 ACT_GET_BANDS (40 bands > 28-band single-MTU chunk) across 3 layers + Save/Revert
    PHON_REQUIRE(client.set_factory_compensation(true).ok());
    std::vector<PhonPeqBand> batch_a, batch_b;
    for (uint8_t i = 0; i < 40u; ++i) {
        PhonPeqBand b{};
        b.index = i;
        b.channel_mask = 3u;
        b.enabled = true;
        b.layer = static_cast<uint8_t>(1u + (i % 3u)); // User=1, AutoEQ=2, Emulation=3
        b.type = (i % 4u == 0u) ? PhonFilterType::LowShelf : PhonFilterType::Peaking;
        b.frequency_hz = 40.0f + static_cast<float>(i) * 350.0f;
        b.q = 1.414f;
        b.gain_db = (i % 2u == 0u) ? 2.5f : -1.5f;
        if (i < 20u) { batch_a.push_back(b); } else { batch_b.push_back(b); }
    }
    PhonPeqDeltaRequest req_a{};
    req_a.flags = PhonPeqStudioFlags::ReplaceAll | PhonPeqStudioFlags::AutoPreamp | PhonPeqStudioFlags::ApplyPreamp;
    req_a.preamp_left_db = -3.5f;
    req_a.preamp_right_db = -3.5f;
    req_a.bands = batch_a;
    auto apply_a = client.apply_peq_studio_delta(req_a);
    PHON_REQUIRE(apply_a.ok());
    PhonPeqDeltaRequest req_b{};
    req_b.flags = PhonPeqStudioFlags::AutoPreamp;
    req_b.preamp_left_db = -3.5f;
    req_b.preamp_right_db = -3.5f;
    req_b.bands = batch_b;
    auto apply_b = client.apply_peq_studio_delta(req_b);
    PHON_REQUIRE(apply_b.ok());
    PHON_CHECK(apply_b.value->active_band_count == 40u);

    auto readback = client.get_peq_studio_bands();
    PHON_REQUIRE(readback.ok());
    PHON_REQUIRE(readback.value->size() == 40u);
    for (size_t i = 0; i < 40u; ++i) {
        PHON_CHECK((*readback.value)[i].index == static_cast<uint8_t>(i));
        PHON_CHECK((*readback.value)[i].layer == static_cast<uint8_t>(1u + (i % 3u)));
        PHON_CHECK(std::fabs((*readback.value)[i].frequency_hz - (40.0f + static_cast<float>(i) * 350.0f)) < 0.01f);
    }

    // Save to flash, mutate in RAM, then Revert -> must restore exact 40 bands
    PHON_REQUIRE(client.save_peq_studio_to_flash().ok());
    PHON_REQUIRE(client.reset_peq_studio_flat().ok());
    auto flat_rb = client.get_peq_studio_bands();
    PHON_REQUIRE(flat_rb.ok() && flat_rb.value->empty());
    PHON_REQUIRE(client.revert_peq_studio().ok());
    auto reverted_rb = client.get_peq_studio_bands();
    PHON_REQUIRE(reverted_rb.ok() && reverted_rb.value->size() == 40u);

    // 2. USB-C UAC live telemetry (codec=7 UAC_PCM @ 96 kHz)
    transport->set_simulated_uac_active(true, 96000u);
    auto uac_state = client.get_device_state();
    PHON_REQUIRE(uac_state.ok());
    PHON_CHECK(uac_state.value->codec == 7u);
    PHON_CHECK(uac_state.value->sample_rate_hz == 96000u);
    PHON_CHECK((uac_state.value->charging_flags & 0x02u) != 0u);
    transport->set_simulated_uac_active(false);

    // 3. LE Audio CIS + Auracast BIS scan + encrypted broadcast_code verification
    auto lea_mode = client.set_audio_mode(PhonAudioMode::LeUnicast);
    PHON_REQUIRE(lea_mode.ok());
    auto bis_mode = client.set_audio_mode(PhonAudioMode::Auracast);
    PHON_REQUIRE(bis_mode.ok());
    auto srcs = client.auracast_get_sources();
    PHON_REQUIRE(srcs.ok() && srcs.value->size() == 2u);
    PHON_CHECK((*srcs.value)[1].encrypted);

    // All-zero broadcast_code for encrypted stream must be rejected
    std::array<uint8_t, 16> zero_code{};
    PHON_CHECK(!client.auracast_join(0x445566u, zero_code).ok());
    std::array<uint8_t, 16> secret_code{
        'O','p','e','n','F','W','B','r','o','a','d','c','a','s','t','!'
    };
    auto joined = client.auracast_join(0x445566u, secret_code);
    PHON_REQUIRE(joined.ok());
    PHON_CHECK(joined.value->state == 4u && joined.value->broadcast_id == 0x445566u);
    PHON_CHECK(transport->phon_auracast_broadcast_code() == secret_code);
    PHON_REQUIRE(client.auracast_stop().ok());

    // 4. Smart ANC v2 + Fit + Speak-to-Chat + Psychoacoustics + Convolver builtin
    auto sanc = client.get_smart_anc_config();
    PHON_REQUIRE(sanc.ok());
    sanc.value->speak_to_chat_en = true;
    sanc.value->wind_mode = PhonWindMode::Auto;
    PHON_REQUIRE(client.set_smart_anc_config(*sanc.value).ok());
    PhonFitCalibCommand fit_cmd{};
    fit_cmd.action = PhonFitCalibAction::RunCheck;
    auto fit = client.run_fit_calibration(fit_cmd);
    PHON_REQUIRE(fit.ok());
    auto psycho = client.get_psychoacoustics_config();
    PHON_REQUIRE(psycho.ok());
    psycho.value->harmonics.psycho_bass_enabled = true;
    PHON_REQUIRE(client.set_psychoacoustics_config(*psycho.value).ok());
    PHON_REQUIRE(client.load_convolver_builtin_preset(1u).ok());
    auto conv_st = client.get_convolver_status();
    PHON_REQUIRE(conv_st.ok() && conv_st.value->loaded_taps > 0u);

    // 5. Crash Dump (0x35) + LED/Touch/IMU/Sleep (0x20) + Fast Pair (0x26) + Find-My (0x27)
    std::vector<uint8_t> fake_dump(128u, 0xA5u);
    fake_dump[0] = 'C'; fake_dump[1] = 'R'; fake_dump[2] = 'S'; fake_dump[3] = 'H';
    transport->set_simulated_crash_dump(fake_dump);
    auto dump_res = client.read_crash_dump();
    PHON_REQUIRE(dump_res.ok() && dump_res.value->raw_bytes.size() == 128u);
    PHON_CHECK(dump_res.value->raw_bytes[0] == 'C' && dump_res.value->raw_bytes[3] == 'H');

    auto periph = client.get_peripheral_config();
    PHON_REQUIRE(periph.ok());
    periph.value->led_mode = PhonLedMode::OffSilent;
    PHON_REQUIRE(client.set_peripheral_config(*periph.value).ok());

    auto fp = client.get_pairing_proto_config();
    PHON_REQUIRE(fp.ok());
    fp.value->swift_pair_enabled = true;
    PHON_REQUIRE(client.set_pairing_proto_config(*fp.value).ok());

    auto fm = client.set_find_my_siren(true, 80u, 10u);
    PHON_REQUIRE(fm.ok() && fm.value->siren_active);
    PHON_REQUIRE(client.set_find_my_siren(false, 80u, 0u).ok());

    client.disconnect();
}
