/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "phon/phon.hpp"

#include <array>
#include <cmath>
#include <vector>

void link_protocol_tests() {}

using namespace phon;

PHON_TEST(verified_s40_wire_vectors) {
    // 1. Exact post-connect bulk GetDeviceInfo request: AA BB CC C0 02 00 05 00 00 00 00 0F DD EE FF
    const auto req02 = commands::build_get_device_info(0x00, wire::AttrMaskPostConnectBulk);
    const std::vector<uint8_t> expected02 = {
        0xAA, 0xBB, 0xCC, 0xC0, 0x02, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(req02 == expected02);

    // 2. Captured S40 0x02 response decode (14-byte name "Haylou S40 Dev")
    const std::vector<uint8_t> resp02_raw = {
        0xAA, 0xBB, 0xCC, 0x00, 0x02, 0x00, 0x23, 0x00, 0x00,
        0x0F, 0x00, 'H','a','y','l','o','u',' ','S','4','0',' ','D','e','v',
        0x07, 0x01, 0x10, 0x10, 0x30, 0x00, 0x00, 0x00,
        0x02, 0x02, 0x32,
        0x05, 0x03, 0x00, 0x00, 0x00, 0x00,
        0xDD, 0xEE, 0xFF
    };
    auto dec02 = decode_frame(resp02_raw);
    PHON_REQUIRE(dec02.ok());
    DeviceState st{};
    auto app02 = apply_inbound_frame_to_state(*dec02.value, st);
    PHON_REQUIRE(app02.ok());
    PHON_CHECK(st.bluetooth_name == "Haylou S40 Dev");
    PHON_CHECK(st.hardware_version == "1.0");
    PHON_CHECK(st.firmware_version == "1.0.3.0");
    PHON_REQUIRE(st.battery.single_percent.has_value());
    PHON_CHECK(*st.battery.single_percent == 50);
    PHON_CHECK(st.comm_protocol_version == 0);

    // 3. ANC, LDAC, Wind, and ANC Depth exact verified frames
    const auto ldac_off = commands::build_set_ldac(0x0D, false);
    const std::vector<uint8_t> exp_ldac_off = {
        0xAA, 0xBB, 0xCC, 0xC0, 0x08, 0x00, 0x04, 0x0D, 0x02, 0x08, 0x00, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(ldac_off == exp_ldac_off);

    const auto depth_read = commands::build_read_anc_depth(0x09);
    const std::vector<uint8_t> exp_depth_read = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF3, 0x00, 0x03, 0x09, 0x00, 0x0B, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(depth_read == exp_depth_read);

    // Visible level 1 -> wire 0x02 (LOW), visible 3 -> wire 0x00 (HIGH)
    PHON_CHECK(visible_level_to_anc_depth(1) == AncDepthLevel::Low);
    PHON_CHECK(visible_level_to_anc_depth(2) == AncDepthLevel::Medium);
    PHON_CHECK(visible_level_to_anc_depth(3) == AncDepthLevel::High);
    const auto depth_set_low = commands::build_set_anc_depth(0x0A, AncDepthLevel::Low);
    const std::vector<uint8_t> exp_depth_low = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF2, 0x00, 0x06, 0x0A, 0x04, 0x00, 0x0B, 0x01, 0x02, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(depth_set_low == exp_depth_low);

    // S40 v1.0.3.0 5-byte duplicated EQ F3 response: 04 00 07 F0 F0
    const std::vector<uint8_t> f3_eq_resp = {
        0xAA, 0xBB, 0xCC, 0x00, 0xF3, 0x00, 0x07, 0x00, 0x05, 0x04, 0x00, 0x07, 0xF0, 0xF0, 0xDD, 0xEE, 0xFF
    };
    auto dec_eq = decode_frame(f3_eq_resp);
    PHON_REQUIRE(dec_eq.ok());
    PHON_CHECK(apply_inbound_frame_to_state(*dec_eq.value, st).ok());
    PHON_CHECK(st.eq_preset == EqPreset::Custom);
}

PHON_TEST(sequence_wrap_and_stream_fragmentation) {
    SequenceCounter seq;
    for (int i = 0; i < 255; ++i) {
        const uint8_t v = seq.next();
        PHON_CHECK(v != 0xFFu);
    }
    // After 255 increments (0x00..0xFE), wraps cleanly to 0x00
    PHON_CHECK(seq.next() == 0x00u);

    // Build 3 frames including one whose binary payload contains literal 0xDD, 0xEE, 0xFF!
    const std::vector<uint8_t> embedded_payload = {0x01, 0xDD, 0xEE, 0xFF, 0x42};
    const auto f1 = encode_response_frame(0x28, 0x00, 0x01, embedded_payload);
    const auto f2 = encode_unsolicited_event(0x02, wire::EventOrdAncMode, static_cast<uint8_t>(AncMode::AncOn));
    const auto f3 = commands::build_set_wind_noise(0x03, true);

    std::vector<uint8_t> stream = {0x99, 0xAA, 0xBB, 0x00}; // Garbage prefix with partial sentinel
    stream.insert(stream.end(), f1.begin(), f1.end());
    stream.insert(stream.end(), f2.begin(), f2.end());
    stream.insert(stream.end(), f3.begin(), f3.end());

    OpenHaylouStreamFramer framer;
    std::vector<OpenHaylouFrame> out;
    // Feed 1 byte at a time
    for (uint8_t b : stream) {
        framer.push_bytes(std::span<const uint8_t>(&b, 1));
        while (auto f = framer.pop_frame()) {
            out.push_back(std::move(*f));
        }
    }
    PHON_REQUIRE(out.size() == 3u);
    PHON_CHECK(out[0].opcode == 0x28u);
    PHON_CHECK(out[0].payload == embedded_payload);
    PHON_CHECK(out[1].kind() == PacketKind::UnsolicitedEvent);
    PHON_CHECK(out[2].opcode == wire::SetDeviceInfo);
}

PHON_TEST(s40_10band_custom_eq_and_sound_market_codec) {
    CustomEqConfig eq = CustomEqConfig::neutral_s40();
    eq.bands[0].gain_db = 4.0f;   // 31 Hz
    eq.bands[4].gain_db = -3.0f;  // 500 Hz
    eq.bands[9].gain_db = 6.0f;   // 16000 Hz
    eq.preamp_offset_db = -6;     // Compensate S40 mode 5 0 dB global_gain

    auto csv_res = commands::serialize_custom_eq_csv(eq);
    PHON_REQUIRE(csv_res.ok());
    const std::string& csv = *csv_res.value;

    // Verify exact 13-byte prefix required by S40 firmware haylou_cmd_dispatch case 9 (pcVar30 + 0x10)
    PHON_CHECK(csv.substr(0, 13) == "0.0,0.0,10,1,");
    PHON_CHECK(csv.size() < 497u);
    PHON_CHECK(csv.size() != 174u && csv.size() != 219u && csv.size() != 242u && csv.size() != 279u);

    auto parsed = commands::parse_custom_eq_csv(csv);
    PHON_REQUIRE(parsed.ok());
    PHON_CHECK(std::fabs(parsed.value->bands[0].gain_db - (-2.0f)) < 0.01f); // +4 + (-6) = -2 dB
    PHON_CHECK(std::fabs(parsed.value->bands[4].gain_db - (-9.0f)) < 0.01f); // -3 + (-6) = -9 dB
    PHON_CHECK(std::fabs(parsed.value->bands[9].gain_db - 0.0f) < 0.01f);    // +6 + (-6) = 0 dB
    PHON_CHECK(parsed.value->bands[9].frequency_hz == 16000u);

    // Sound market exact N_be16 lengths
    const auto sm6 = commands::build_send_sound_market_preset(0x10, SoundMarketPreset::MarketMode6);
    auto sm6_dec = decode_frame(sm6);
    PHON_REQUIRE(sm6_dec.ok());
    const uint16_t n_sm6 = static_cast<uint16_t>((sm6_dec.value->payload[0] << 8u) | sm6_dec.value->payload[1]);
    PHON_CHECK(n_sm6 == 219u);
    PHON_CHECK(sm6_dec.value->payload[2] == 0x01u);
}

PHON_TEST(stock_touch_gesture_0x0002_and_sleep_mode_0x000f) {
    // 1. Exact V1.5.8 TouchGestureAction wire values
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::None) == 0xFFu);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::VoiceAssistant) == 0x00u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::PlayPause) == 0x01u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::PreviousTrack) == 0x02u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::NextTrack) == 0x03u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::VolumeUp) == 0x04u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::VolumeDown) == 0x05u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::CycleAncMode) == 0x06u);
    PHON_CHECK(static_cast<uint8_t>(TouchGestureAction::ToggleGameMode) == 0x07u);

    // 2. 0xF2 / 0x0002 exact 3-byte tuple [length=5, 0x00, 0x02, trigger, left_action, right_action]
    const auto set_gest = commands::build_set_touch_gesture(
        0x11,
        TouchGestureTrigger::DoubleTap,
        TouchGestureAction::PreviousTrack,
        TouchGestureAction::NextTrack);
    const std::vector<uint8_t> exp_set_gest = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF2, 0x00, 0x07, 0x11,
        0x05, 0x00, 0x02, 0x01, 0x02, 0x03,
        0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(set_gest == exp_set_gest);

    const auto get_gest = commands::build_get_touch_gestures(0x12);
    const std::vector<uint8_t> exp_get_gest = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF3, 0x00, 0x03, 0x12, 0x00, 0x02, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(get_gest == exp_get_gest);

    // 3. 0xF2 / 0x000F & 0xF3 / 0x000F Sleep Mode exact wire frames
    const auto set_sleep_on = commands::build_set_touch_sleep_mode(0x13, true);
    const std::vector<uint8_t> exp_set_sleep = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF2, 0x00, 0x05, 0x13,
        0x03, 0x00, 0x0F, 0x01,
        0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(set_sleep_on == exp_set_sleep);

    const auto get_sleep = commands::build_get_touch_sleep_mode(0x14);
    const std::vector<uint8_t> exp_get_sleep = {
        0xAA, 0xBB, 0xCC, 0xC0, 0xF3, 0x00, 0x03, 0x14, 0x00, 0x0F, 0xDD, 0xEE, 0xFF
    };
    PHON_CHECK(get_sleep == exp_get_sleep);

    // 4. Parse 0xF3 / 0x0002 multi-tuple response & 0xF3 / 0x000F sleep mode response
    DeviceState st{};
    const std::vector<uint8_t> f3_gest_data = {
        0x08, 0x00, 0x02,
        0x00, 0xFF, 0x01, // SingleTap: Left=None(0xFF), Right=PlayPause(0x01)
        0x03, 0x06, 0x07  // LongPress: Left=AncCycle(0x06), Right=GameMode(0x07)
    };
    auto gest_resp = decode_frame(encode_response_frame(wire::ReadDeviceConfig, 0x00, 0x12, f3_gest_data));
    PHON_REQUIRE(gest_resp.ok());
    auto gest_applied = apply_inbound_frame_to_state(*gest_resp.value, st);
    PHON_REQUIRE(gest_applied.ok() && *gest_applied.value);
    PHON_REQUIRE(st.gestures.size() == 4u);
    PHON_CHECK(!st.gestures[0].right_side && st.gestures[0].trigger == TouchGestureTrigger::SingleTap &&
               st.gestures[0].action == TouchGestureAction::None);
    PHON_CHECK(st.gestures[1].right_side && st.gestures[1].trigger == TouchGestureTrigger::SingleTap &&
               st.gestures[1].action == TouchGestureAction::PlayPause);
    PHON_CHECK(!st.gestures[2].right_side && st.gestures[2].trigger == TouchGestureTrigger::LongPress &&
               st.gestures[2].action == TouchGestureAction::CycleAncMode);
    PHON_CHECK(st.gestures[3].right_side && st.gestures[3].trigger == TouchGestureTrigger::LongPress &&
               st.gestures[3].action == TouchGestureAction::ToggleGameMode);

    const std::vector<uint8_t> f3_sleep_on = {0x03, 0x00, 0x0F, 0x01};
    auto sleep_resp = decode_frame(encode_response_frame(wire::ReadDeviceConfig, 0x00, 0x14, f3_sleep_on));
    PHON_REQUIRE(sleep_resp.ok());
    auto sleep_applied = apply_inbound_frame_to_state(*sleep_resp.value, st);
    PHON_REQUIRE(sleep_applied.ok() && *sleep_applied.value);
    PHON_CHECK(st.touch_sleep_mode_enabled);

    // Unsupported 0xFF sentinel must NOT toggle touch_sleep_mode_enabled
    st.touch_sleep_mode_enabled = false;
    const std::vector<uint8_t> f3_sleep_unavail = {0x03, 0x00, 0x0F, 0xFF};
    auto unavail_resp = decode_frame(encode_response_frame(wire::ReadDeviceConfig, 0x00, 0x15, f3_sleep_unavail));
    PHON_REQUIRE(unavail_resp.ok());
    auto unavail_applied = apply_inbound_frame_to_state(*unavail_resp.value, st);
    PHON_REQUIRE(unavail_applied.ok() && !*unavail_applied.value);
    PHON_CHECK(!st.touch_sleep_mode_enabled);

    // 5. Capability matrix checks (S35/S40/S30/HD01 vs TWS/OpenEar)
    const auto* s35 = DeviceRegistry::find_by_model(ModelId::S35);
    PHON_REQUIRE(s35 != nullptr);
    PHON_CHECK(!s35->capabilities.supports_touch_gestures);
    PHON_CHECK(!s35->capabilities.supports_touch_sleep_mode);

    const auto* s40 = DeviceRegistry::find_by_model(ModelId::S40);
    PHON_REQUIRE(s40 != nullptr);
    PHON_CHECK(!s40->capabilities.supports_touch_gestures);
    PHON_CHECK(!s40->capabilities.supports_touch_sleep_mode);

    const auto* x1 = DeviceRegistry::find_by_model(ModelId::X1_2023);
    PHON_REQUIRE(x1 != nullptr);
    PHON_CHECK(x1->capabilities.supports_touch_gestures);
    PHON_CHECK(x1->capabilities.supports_touch_sleep_mode);

    const auto* t021 = DeviceRegistry::find_by_model(ModelId::FlowbudsN55);
    PHON_REQUIRE(t021 != nullptr);
    PHON_CHECK(t021->capabilities.supports_touch_gestures);
    PHON_CHECK(!t021->capabilities.supports_touch_sleep_mode);

    // 6. Simulated TWS client round-trip: opposite-ear preservation + sleep mode sync
    OpenHaylouClient tws_client;
    PHON_REQUIRE(tws_client.connect_simulated_model(ModelId::X1_2023, true).ok());
    PHON_CHECK(tws_client.set_touch_gesture(false, TouchGestureTrigger::DoubleTap, TouchGestureAction::PreviousTrack).ok());
    PHON_CHECK(tws_client.set_touch_sleep_mode(true).ok());
    auto synced = tws_client.sync_full_state();
    PHON_REQUIRE(synced.ok());
    PHON_CHECK(synced.value->touch_sleep_mode_enabled);
    bool saw_left_prev = false;
    bool saw_right_next = false;
    for (const auto& g : synced.value->gestures) {
        if (g.trigger == TouchGestureTrigger::DoubleTap && !g.right_side &&
            g.action == TouchGestureAction::PreviousTrack) {
            saw_left_prev = true;
        }
        if (g.trigger == TouchGestureTrigger::DoubleTap && g.right_side &&
            g.action == TouchGestureAction::NextTrack) {
            saw_right_next = true;
        }
    }
    PHON_CHECK(saw_left_prev && saw_right_next);
}
