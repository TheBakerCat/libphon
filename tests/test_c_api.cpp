/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "cphon/c_api.h"
#include "phon/protocol.hpp"

#include <cmath>
#include <cstring>
#include <vector>

void link_c_api_tests() {}

PHON_TEST(c99_ffi_full_lifecycle_and_callback_transport) {
    PHON_CHECK(std::string(phon_version_string()) == "0.1.1");
    PHON_CHECK(std::string(phon_model_ota_board_slug(PHON_MODEL_S40)) == "s40");
    PHON_CHECK(std::string(phon_model_ota_board_slug(PHON_MODEL_S35)).empty());
    PHON_CHECK(std::string(phon_model_ota_board_slug(PHON_MODEL_X1_2023)).empty());
    PHON_CHECK(std::string(phon_model_ota_board_slug(PHON_MODEL_GENERIC)).empty());
    PHON_CHECK(std::string(phon_model_ota_board_slug(PHON_MODEL_UNKNOWN)).empty());
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name("Haylou S40")) == "s40");
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name("Phon-S40")) == "s40");
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name("Haylou S35 ANC")).empty());
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name("Phon-Generic-BR28")) == "generic-br28");
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name("generic-br28")) == "generic-br28");
    PHON_CHECK(std::string(phon_model_ota_board_slug_for_name(nullptr)).empty());
    PHON_CHECK(phon_registry_count() >= 23u);

    phon_device_profile_t s40_prof{};
    PHON_REQUIRE(phon_registry_find_by_pid(0x22, &s40_prof) == PHON_OK);
    PHON_CHECK(s40_prof.model_id == PHON_MODEL_S40);
    PHON_CHECK(s40_prof.capabilities.supports_wind_noise_reduction);
    PHON_CHECK(!s40_prof.capabilities.supports_touch_gestures);
    PHON_CHECK(!s40_prof.capabilities.supports_touch_sleep_mode);
    PHON_CHECK(s40_prof.capabilities.eq_band_count == 10u);

    phon_device_profile_t x1_prof{};
    PHON_REQUIRE(phon_registry_find_by_model(PHON_MODEL_X1_2023, &x1_prof) == PHON_OK);
    PHON_CHECK(x1_prof.capabilities.supports_touch_gestures);
    PHON_CHECK(x1_prof.capabilities.supports_touch_sleep_mode);

    uint16_t freqs[PHON_EQ_BAND_COUNT]{};
    phon_s40_band_frequencies(freqs);
    PHON_CHECK(freqs[0] == 31u);
    PHON_CHECK(freqs[9] == 16000u);

    uint16_t generic_freqs[PHON_EQ_BAND_COUNT]{};
    phon_eq_band_frequencies(generic_freqs);
    PHON_CHECK(generic_freqs[0] == 31u);
    PHON_CHECK(generic_freqs[9] == 16000u);

    // Client + Simulated S40 via C99 API
    phon_transport_t* sim_tp = phon_transport_create_simulated_s40();
    PHON_REQUIRE(sim_tp != nullptr);
    phon_openhaylou_client_t* client = phon_openhaylou_client_create(sim_tp);
    PHON_REQUIRE(client != nullptr);

    int state_events = 0;
    auto on_state = [](const phon_openhaylou_state_t* st, void* ud) {
        if (st && ud) {
            ++(*static_cast<int*>(ud));
        }
    };
    phon_openhaylou_client_set_state_callback(client, on_state, &state_events);

    PHON_REQUIRE(phon_openhaylou_client_connect(client, PHON_REDACTED_MAC, PHON_MODEL_S40, true) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_is_connected(client));
    PHON_CHECK(state_events > 0);

    PHON_CHECK(phon_openhaylou_client_set_anc_mode(client, PHON_OH_ANC_ON) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_set_anc_depth(client, PHON_OH_ANC_DEPTH_MEDIUM) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_set_wind_noise_reduction(client, true) == PHON_OK);

    phon_eq_config_t eq{};
    phon_eq_config_init_s40_neutral(&eq);
    eq.gains_db[0] = 3.0f;
    eq.gains_db[5] = -2.0f;
    PHON_CHECK(phon_openhaylou_client_set_custom_eq(client, &eq) == PHON_OK);

    phon_openhaylou_state_t st{};
    PHON_REQUIRE(phon_openhaylou_client_get_state(client, &st) == PHON_OK);
    PHON_CHECK(st.anc_mode == PHON_OH_ANC_ON);
    PHON_CHECK(st.anc_depth == PHON_OH_ANC_DEPTH_MEDIUM);
    PHON_CHECK(st.eq_preset == PHON_EQ_CUSTOM);
    PHON_CHECK(std::fabs(st.custom_eq.gains_db[0] - 3.0f) < 0.01f);

    phon_simulated_s40_set_batteries(sim_tp, 72, 70, 75, 90);
    PHON_CHECK(phon_openhaylou_client_refresh_battery(client) == PHON_OK);
    PHON_REQUIRE(phon_openhaylou_client_get_state(client, &st) == PHON_OK);
    PHON_CHECK(st.single_battery_pct == 72);

    phon_openhaylou_client_disconnect(client);
    // Re-open channel via temporary client, destroy client directly, and trigger simulated S40 event
    // while sim_tp is still connected to prove zero dangling callbacks / zero UAF!
    PHON_REQUIRE(phon_openhaylou_client_connect(client, PHON_REDACTED_MAC, PHON_MODEL_S40, false) == PHON_OK);
    phon_openhaylou_client_destroy(client);
    const int events_after_destroy = state_events;
    phon_simulated_s40_press_anc_button(sim_tp);
    PHON_CHECK(state_events == events_after_destroy);
    phon_transport_destroy(sim_tp);

    // Custom C callback transport loopback test (mirrors JNI / Swift CoreBluetooth bridge)
    struct LoopbackCtx {
        phon_transport_t* handle = nullptr;
        bool open = false;
    } ctx;

    phon_transport_callbacks_t cbs{};
    cbs.user_data = &ctx;
    cbs.connect = [](void* ud, uint8_t, const char*, const char*) -> int32_t {
        static_cast<LoopbackCtx*>(ud)->open = true;
        return PHON_OK;
    };
    cbs.disconnect = [](void* ud, uint8_t) {
        static_cast<LoopbackCtx*>(ud)->open = false;
    };
    cbs.is_connected = [](void* ud, uint8_t) -> bool {
        return static_cast<LoopbackCtx*>(ud)->open;
    };
    cbs.write = [](void* ud, uint8_t ch, const uint8_t* data, size_t len) -> int32_t {
        auto* c = static_cast<LoopbackCtx*>(ud);
        auto req = phon::decode_frame(std::span<const uint8_t>(data, len));
        if (!req.ok()) return PHON_ERR_PROTOCOL;
        // Echo generic status-zero ACK in 2 fragments to verify C callback RX reassembly
        auto ack = phon::encode_response_frame(req.value->opcode, 0x00, req.value->sequence, {});
        const size_t half = ack.size() / 2;
        phon_transport_deliver_rx(c->handle, ch, ack.data(), half);
        phon_transport_deliver_rx(c->handle, ch, ack.data() + half, ack.size() - half);
        return PHON_OK;
    };

    ctx.handle = phon_transport_create_callbacks("TestLoopback", cbs);
    phon_openhaylou_client_t* cb_client = phon_openhaylou_client_create(ctx.handle);
    PHON_REQUIRE(phon_openhaylou_client_connect(cb_client, PHON_REDACTED_MAC, PHON_MODEL_S40, false) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_set_game_mode(cb_client, true) == PHON_OK);
    phon_openhaylou_client_destroy(cb_client);
    phon_transport_destroy(ctx.handle);

    // TWS sleep mode C API round-trip
    phon_transport_t* x1_sim = phon_transport_create_simulated_by_model_id(PHON_MODEL_X1_2023);
    phon_openhaylou_client_t* x1_client = phon_openhaylou_client_create(x1_sim);
    PHON_REQUIRE(phon_openhaylou_client_connect(x1_client, PHON_REDACTED_MAC, PHON_MODEL_X1_2023, true) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_set_touch_sleep_mode(x1_client, true) == PHON_OK);
    phon_openhaylou_state_t x1_st{};
    PHON_REQUIRE(phon_openhaylou_client_sync_full_state(x1_client, &x1_st) == PHON_OK);
    PHON_CHECK(x1_st.touch_sleep_mode_enabled);
    phon_openhaylou_client_destroy(x1_client);
    phon_transport_destroy(x1_sim);

    // Generic Phon C API aliases
    phon_eq_config_t generic_eq{};
    phon_eq_config_init_neutral(&generic_eq);
    PHON_CHECK(generic_eq.frequencies_hz[0] == 31u);
    PHON_CHECK(std::string(generic_eq.name) == "Neutral");

    phon_transport_t* phon_sim = phon_transport_create_simulated_phon();
    PHON_REQUIRE(phon_sim != nullptr);
    phon_openhaylou_client_t* phon_client = phon_openhaylou_client_create(phon_sim);
    PHON_REQUIRE(phon_client != nullptr);
    PHON_REQUIRE(phon_openhaylou_client_connect(phon_client, PHON_REDACTED_MAC, PHON_MODEL_S40, true) == PHON_OK);
    phon_simulated_set_batteries(phon_sim, 66, 66, 66, 90);
    PHON_CHECK(phon_openhaylou_client_refresh_battery(phon_client) == PHON_OK);
    phon_openhaylou_state_t phon_st{};
    PHON_REQUIRE(phon_openhaylou_client_get_state(phon_client, &phon_st) == PHON_OK);
    PHON_CHECK(phon_st.single_battery_pct == 66);
    phon_simulated_press_anc_button(phon_sim);
    phon_openhaylou_client_destroy(phon_client);
    phon_transport_destroy(phon_sim);

    phon_openhaylou_client_t* one_shot_phon = phon_openhaylou_client_create(nullptr);
    PHON_REQUIRE(one_shot_phon != nullptr);
    PHON_REQUIRE(phon_openhaylou_client_connect_simulated_phon(one_shot_phon, true) == PHON_OK);
    PHON_CHECK(phon_openhaylou_client_is_connected(one_shot_phon));
    phon_openhaylou_client_destroy(one_shot_phon);
}
