/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "phon/phon.hpp"

#include <cmath>

void link_registry_sim_tests() {}

using namespace phon;

PHON_TEST(multi_model_registry_and_ble_discovery) {
    // 22 APK V1.5.8 EarbudModel entries + 4 EarbudLeControl GATT entries + 11 extended Haylou audio models = 37 profiles
    PHON_CHECK(DeviceRegistry::all_profiles().size() >= 37u);
    PHON_CHECK(DeviceRegistry::release_catalog_profiles().size() >= 34u);

    // V1.5.8 TW01 (0x30) & OW06 (0x31) + legacy GATT T16 (0x02)
    const auto* p30 = DeviceRegistry::find_by_pid(0x30);
    PHON_REQUIRE(p30 != nullptr);
    PHON_CHECK(p30->model_id == ModelId::Flowbuds10);
    PHON_CHECK(p30->form_factor == DeviceFormFactor::TwsInEar);

    const auto* p31 = DeviceRegistry::find_by_pid(0x31);
    PHON_REQUIRE(p31 != nullptr);
    PHON_CHECK(p31->model_id == ModelId::FlowclipC50);
    PHON_CHECK(p31->form_factor == DeviceFormFactor::OpenEarHookOrClip);

    const auto* t16 = DeviceRegistry::find_by_pid(0x02);
    PHON_REQUIRE(t16 != nullptr);
    PHON_CHECK(t16->model_id == ModelId::T16);
    PHON_CHECK(t16->ble_service_uuid == kLegacyHaylouBleServiceUuid);

    // Longest-substring advertised-name disambiguation ("Haylou S30 Pro" != "Haylou S30", "Haylou W1 ANC" != "Haylou W1")
    const auto* s30_pro = DeviceRegistry::identify_device(std::nullopt, "HAYLOU S30 Pro-LE");
    PHON_REQUIRE(s30_pro != nullptr);
    PHON_CHECK(s30_pro->model_id == ModelId::S30Pro);

    const auto* w1_anc = DeviceRegistry::identify_device(std::nullopt, "Haylou W1 ANC");
    PHON_REQUIRE(w1_anc != nullptr);
    PHON_CHECK(w1_anc->model_id == ModelId::W1Anc);

    const auto* w1_plain = DeviceRegistry::identify_device(std::nullopt, "Haylou W1");
    PHON_REQUIRE(w1_plain != nullptr);
    PHON_CHECK(w1_plain->model_id == ModelId::W1);

    const auto* moripods = DeviceRegistry::identify_device(std::nullopt, "Haylou MoriPods ANC");
    PHON_REQUIRE(moripods != nullptr);
    PHON_CHECK(moripods->model_id == ModelId::MoriPodsAnc);

    // PID collision rules from docs/DEVICE_MATRIX.md
    const auto* p10 = DeviceRegistry::find_by_pid(0x10);
    PHON_REQUIRE(p10 != nullptr);
    PHON_CHECK(p10->model_id == ModelId::S35);

    const auto* p17 = DeviceRegistry::find_by_pid(0x17);
    PHON_REQUIRE(p17 != nullptr);
    PHON_CHECK(p17->model_id == ModelId::S35Jl);

    const auto* p22 = DeviceRegistry::find_by_pid(0x22);
    PHON_REQUIRE(p22 != nullptr);
    PHON_CHECK(p22->model_id == ModelId::S40);
    PHON_CHECK(p22->capabilities.supports_wind_noise_reduction);
    PHON_CHECK(p22->capabilities.supports_custom_eq_10band);
    PHON_CHECK(p22->capabilities.supports_ldac);
    PHON_CHECK(p22->capabilities.supports_jieli_ufw_ota);
    PHON_CHECK(DeviceRegistry::derive_project_no(*p22, "V1.0.3.0.0.0.0.0.0.0") == "S4001");
    PHON_CHECK(DeviceRegistry::derive_device_code(*p22) == "01_22");
    PHON_CHECK(p22->phon_board_slug == "s40");
    PHON_CHECK(p30->phon_board_slug.empty());
    PHON_CHECK(std::string(phon_board_slug_for_model(ModelId::S40)) == "s40");
    PHON_CHECK(std::string(phon_board_slug_for_model(ModelId::S35)).empty());
    PHON_CHECK(std::string(phon_board_slug_for_name("Phon-Generic-BR28")) == "generic-br28");
    PHON_CHECK(std::string(phon_board_slug_for_name("Haylou S30 Pro")).empty());

    // T021 fallback UUID check
    const auto* t021 = DeviceRegistry::find_by_pid(0x25);
    PHON_REQUIRE(t021 != nullptr);
    PHON_CHECK(t021->primary_rfcomm_uuid == kHaylouRfcommUuid);
    PHON_CHECK(t021->fallback_rfcomm_uuid == kT021FallbackRfcommUuid);

    // Name fallback discovery when PID is absent
    const auto* by_name = DeviceRegistry::identify_device(std::nullopt, "haylou s40");
    PHON_REQUIRE(by_name != nullptr);
    PHON_CHECK(by_name->model_id == ModelId::S40);

    // BLE 24-byte manufacturer payload (pType=1, pId=0x22)
    std::array<uint8_t, 24> adv{};
    adv[1] = 0x01;
    adv[2] = 0x22;
    adv[4] = 0x02; // Black color bit
    adv[8] = 0x32; // Captured byte 50
    auto parsed_adv = DeviceRegistry::parse_ble_manufacturer_data(adv, "CustomEarbuds");
    PHON_REQUIRE(parsed_adv.ok());
    PHON_REQUIRE(parsed_adv.value->matched_model.has_value());
    PHON_CHECK(*parsed_adv.value->matched_model == ModelId::S40);
    PHON_CHECK(parsed_adv.value->device_color == 1u);
}

PHON_TEST(simulated_s40_full_feature_round_trip) {
    auto sim = std::make_shared<SimulatedS40Transport>();
    OpenHaylouClient client(sim);

    int callback_fires = 0;
    client.set_state_changed_callback([&](const DeviceState&) {
        ++callback_fires;
    });

    auto conn = client.connect(kRedactedMacPlaceholder, ModelId::S40, true);
    PHON_REQUIRE(conn.ok());
    PHON_CHECK(client.is_connected());
    PHON_CHECK(callback_fires > 0);

    auto st = client.state();
    PHON_CHECK(st.firmware_version == "1.0.3.0");
    PHON_CHECK(st.battery.single_percent.value_or(0) == 85u);

    // ANC modes, depth & wind noise reduction
    PHON_CHECK(client.set_anc_mode(AncMode::AncOn).ok());
    PHON_CHECK(client.set_anc_depth(AncDepthLevel::Low).ok());
    PHON_CHECK(client.set_wind_noise_reduction(false).ok());
    st = client.sync_full_state().value.value();
    PHON_CHECK(st.anc_mode == AncMode::AncOn);
    PHON_CHECK(st.anc_depth == AncDepthLevel::Low);
    PHON_CHECK(!st.wind_noise_reduction);

    // Built-in EQ, Custom 10-band EQ & Sound Market
    PHON_CHECK(client.set_eq_preset(EqPreset::Subwoofer).ok());
    PHON_CHECK(client.sync_full_state().value->eq_preset == EqPreset::Subwoofer);

    CustomEqConfig custom = CustomEqConfig::neutral_s40();
    custom.bands[0].gain_db = 5.0f;
    custom.bands[9].gain_db = -4.0f;
    PHON_CHECK(client.set_custom_eq(custom).ok());
    PHON_CHECK(client.sync_full_state().value->eq_preset == EqPreset::Custom);
    PHON_CHECK(std::fabs(sim->snapshot_hardware_state().custom_eq.bands[0].gain_db - 5.0f) < 0.01f);

    PHON_CHECK(client.set_sound_market_preset(SoundMarketPreset::MarketMode8).ok());
    PHON_CHECK(sim->snapshot_hardware_state().sound_market_preset == SoundMarketPreset::MarketMode8);

    // Multipoint vs LDAC mutual exclusion + unsolicited 0x0E events!
    PHON_CHECK(client.set_ldac(true).ok());
    PHON_CHECK(client.state().ldac_enabled);
    PHON_CHECK(client.set_multipoint(true).ok());
    // Enabling Multipoint on S40 v1.0.3.0 automatically clears LDAC via 0x0E ord 0x0B!
    st = client.state();
    PHON_CHECK(st.multipoint_enabled);
    PHON_CHECK(!st.ldac_enabled);
    PHON_CHECK(st.connected_peers.size() == 2u);
    PHON_CHECK(st.connected_peers[0].redacted_address == kRedactedMacPlaceholder);

    // Spatial Audio & Game mode
    PHON_CHECK(client.set_spatial_audio(SpatialAudioMode::Dynamic, SpatialAudioScene::Cinema).ok());
    PHON_CHECK(client.state().spatial_mode == SpatialAudioMode::Dynamic);
    PHON_CHECK(client.state().spatial_scene == SpatialAudioScene::Cinema);

    PHON_CHECK(client.set_game_mode(true).ok());
    // Enabling Game mode on S40 forces Spatial Audio off via 0x0E ord 0x0D!
    PHON_CHECK(client.state().game_mode_enabled);
    PHON_CHECK(client.state().spatial_mode == SpatialAudioMode::Off);

    // Rename, Find Device, Auto-Off, Wear Detection, Touch Gestures
    PHON_CHECK(client.set_bluetooth_name("Studio S40").ok());
    PHON_CHECK(client.sync_full_state().value->bluetooth_name == "Studio S40");
    PHON_CHECK(client.find_device(true).ok());
    PHON_CHECK(client.state().find_my_ringing_left);
    PHON_CHECK(client.set_auto_off_timer(45).ok());
    PHON_CHECK(client.set_wear_detection(false).ok());
    PHON_CHECK(client.set_touch_gesture({true, TouchGestureTrigger::TripleTap, TouchGestureAction::VoiceAssistant}).ok());

    // Simulated physical ANC button press pushes unsolicited 0x0E ord 0x08 to client!
    const AncMode before_btn = client.state().anc_mode;
    sim->simulate_hardware_anc_button_cycle();
    PHON_CHECK(client.state().anc_mode != before_btn);

    // Factory reset restores defaults
    PHON_CHECK(client.factory_reset().ok());
    PHON_CHECK(client.state().bluetooth_name == "HAYLOU S40");

    // Swapping transport while old sim is still connected clears old callbacks cleanly (zero dangling this)
    const int before_swap = callback_fires;
    client.set_transport(std::make_shared<SimulatedS40Transport>());
    sim->simulate_hardware_anc_button_cycle();
    PHON_CHECK(callback_fires == before_swap);
}

PHON_TEST(stock_anc_busy_and_swallowed_switch_recovery_and_phon_name_guard) {
    // 1. Name-only stock registry identification must NEVER misclassify "Phon-S40" or "Phon-S40 LE" as OpenHaylou
    PHON_CHECK(DeviceRegistry::identify_device(std::nullopt, "Phon-S40") == nullptr);
    PHON_CHECK(DeviceRegistry::identify_device(std::nullopt, "Phon-S40 LE") == nullptr);
    PHON_CHECK(DeviceRegistry::identify_device(0x0022u, "Phon-S40") != nullptr);
    PHON_CHECK(DeviceRegistry::identify_device(std::nullopt, "Haylou S40") != nullptr);

    // 2. Stock Haylou ANC switching recovers when first 0x08 returns Busy (0x03) or swallows mode during voice prompt
    std::shared_ptr<CallbackTransport> mock_tp;
    int set_anc_calls = 0;
    AncMode hw_anc = AncMode::AncOn;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.is_connected_fn = [](auto) { return true; };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> raw) -> Result<void> {
        auto parsed = decode_frame(raw);
        PHON_CHECK(parsed.ok());
        if (!parsed.ok()) {
            return Result<void>::failure(ErrorCode::ProtocolError, "decode failed");
        }
        const auto& req = *parsed.value;
        if (req.opcode == wire::SetDeviceInfo && req.payload.size() >= 3u && req.payload[1] == wire::SetAttrAncMode) {
            ++set_anc_calls;
            // Stale out-of-sequence 0x08 ACK must be ignored!
            const uint8_t stale_seq = static_cast<uint8_t>(req.sequence + 9u);
            mock_tp->deliver_rx(ch, encode_response_frame(wire::SetDeviceInfo, 0x00u, stale_seq, {}));

            if (set_anc_calls == 1) {
                // First attempt: Busy (0x03) while previous prompt tone plays
                mock_tp->deliver_rx(
                    ch,
                    encode_response_frame(wire::SetDeviceInfo, static_cast<uint8_t>(DeviceStatus::Busy), req.sequence, {}));
            } else if (set_anc_calls == 2) {
                // Second attempt: returns 0x00 ACK, but firmware still reports old hw_anc in GetRunInfo!
                mock_tp->deliver_rx(ch, encode_response_frame(wire::SetDeviceInfo, 0x00u, req.sequence, {}));
            } else {
                // Third attempt (post-GetRunInfo verification retry): actually switches hardware mode!
                hw_anc = static_cast<AncMode>(req.payload[2]);
                mock_tp->deliver_rx(ch, encode_response_frame(wire::SetDeviceInfo, 0x00u, req.sequence, {}));
            }
        } else if (req.opcode == wire::GetRunInfo) {
            const std::array<uint8_t, 3> body = {0x02u, 0x09u, static_cast<uint8_t>(hw_anc)};
            mock_tp->deliver_rx(ch, encode_response_frame(wire::GetRunInfo, 0x00u, req.sequence, body));
        } else if (req.opcode == wire::ReadDeviceConfig) {
            const std::array<uint8_t, 4> body = {0x00u, 0x0Bu, 0x01u, 0x01u};
            mock_tp->deliver_rx(ch, encode_response_frame(wire::ReadDeviceConfig, 0x00u, req.sequence, body));
        }
        return Result<void>::success();
    };
    mock_tp = std::make_shared<CallbackTransport>(std::move(hooks));
    OpenHaylouClient client(mock_tp);
    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, false).ok());

    auto res = client.set_anc_mode(AncMode::Transparency);
    PHON_REQUIRE(res.ok());
    PHON_CHECK(set_anc_calls == 3);
    PHON_CHECK(hw_anc == AncMode::Transparency);
    PHON_CHECK(client.state().anc_mode == AncMode::Transparency);

    // 3. If hardware stubbornly ignores BOTH the initial 0x08 and the post-settle retry,
    //    set_anc_mode must report failure and roll state.anc_mode back to actual hardware mode!
    std::shared_ptr<CallbackTransport> stubborn_tp;
    CallbackTransport::Hooks stubborn_hooks;
    stubborn_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    stubborn_hooks.is_connected_fn = [](auto) { return true; };
    stubborn_hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> raw) -> Result<void> {
        auto parsed = decode_frame(raw);
        if (!parsed.ok()) {
            return Result<void>::failure(ErrorCode::ProtocolError, "decode failed");
        }
        const auto& req = *parsed.value;
        if (req.opcode == wire::SetDeviceInfo) {
            stubborn_tp->deliver_rx(ch, encode_response_frame(wire::SetDeviceInfo, 0x00u, req.sequence, {}));
        } else if (req.opcode == wire::GetRunInfo) {
            const std::array<uint8_t, 3> body = {0x02u, 0x09u, static_cast<uint8_t>(AncMode::Off)};
            stubborn_tp->deliver_rx(ch, encode_response_frame(wire::GetRunInfo, 0x00u, req.sequence, body));
        }
        return Result<void>::success();
    };
    stubborn_tp = std::make_shared<CallbackTransport>(std::move(stubborn_hooks));
    OpenHaylouClient stubborn_client(stubborn_tp);
    PHON_REQUIRE(stubborn_client.connect(kRedactedMacPlaceholder, ModelId::S40, false).ok());
    PHON_CHECK(!stubborn_client.set_anc_mode(AncMode::AncOn).ok());
    PHON_CHECK(stubborn_client.state().anc_mode == AncMode::Off);

    // 4. Models that ignore 0x09 GetRunInfo latch run_info_supported=false after first probe
    //    so subsequent set_anc_mode calls complete immediately without 450ms timeouts!
    std::shared_ptr<CallbackTransport> no09_tp;
    int no09_get_run_calls = 0;
    CallbackTransport::Hooks no09_hooks;
    no09_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    no09_hooks.is_connected_fn = [](auto) { return true; };
    no09_hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> raw) -> Result<void> {
        auto parsed = decode_frame(raw);
        if (!parsed.ok()) {
            return Result<void>::failure(ErrorCode::ProtocolError, "decode failed");
        }
        const auto& req = *parsed.value;
        if (req.opcode == wire::SetDeviceInfo) {
            no09_tp->deliver_rx(ch, encode_response_frame(wire::SetDeviceInfo, 0x00u, req.sequence, {}));
        } else if (req.opcode == wire::GetRunInfo) {
            ++no09_get_run_calls;
            no09_tp->deliver_rx(
                ch,
                encode_response_frame(wire::GetRunInfo, 0x08u, req.sequence, {}));
        }
        return Result<void>::success();
    };
    no09_tp = std::make_shared<CallbackTransport>(std::move(no09_hooks));
    OpenHaylouClient no09_client(no09_tp);
    PHON_REQUIRE(no09_client.connect(kRedactedMacPlaceholder, ModelId::W1Anc, false).ok());
    PHON_REQUIRE(no09_client.set_anc_mode(AncMode::AncOn).ok());
    PHON_CHECK(no09_get_run_calls == 1);
    PHON_REQUIRE(no09_client.set_anc_mode(AncMode::Transparency).ok());
    PHON_CHECK(no09_get_run_calls == 1); // Zero extra 0x09 queries!
    PHON_CHECK(no09_client.state().anc_mode == AncMode::Transparency);

    // 5. Generic SimulatedPhonTransport + CustomEqConfig::neutral() alias smoke
    auto generic_sim = std::make_shared<SimulatedPhonTransport>(ModelId::Generic);
    PHON_CHECK(generic_sim->simulated_model() == ModelId::Generic);
    PHON_CHECK(CustomEqConfig::neutral().bands[0].frequency_hz == 31u);
}
