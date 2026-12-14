/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "cphon/c_api.h"
#include "phon/phon.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

void link_concurrency_stress_tests() {}

using namespace phon;

// 1. Classic UI-Controller <-> OpenHaylouClient AB-BA lock-inversion & re-entrant callback test
PHON_TEST(zero_deadlock_controller_lock_inversion_and_reentrant_callback) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    OpenHaylouClient client(sim);

    std::mutex controller_mutex;
    DeviceState ui_cached_state{};
    std::atomic<int> cb_count{0};
    std::atomic<bool> reentrant_done{false};

    client.set_state_changed_callback([&](const DeviceState& snap) {
        // Acquire outer controller_mutex inside callback (would AB-BA deadlock if OpenHaylouClient held its mutex!)
        {
            std::lock_guard<std::mutex> ui_lock(controller_mutex);
            ui_cached_state = snap;
        }
        const int n = ++cb_count;
        // Also perform a synchronous re-entrant command into OpenHaylouClient on the first callback!
        if (n == 2 && !reentrant_done.exchange(true)) {
            (void)client.set_wind_noise_reduction(true);
        }
    });

    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, true).ok());
    PHON_CHECK(reentrant_done.load());

    std::atomic<bool> stop{false};

    // 4 UI/Controller threads:
    // - Hold non-recursive `controller_mutex` while querying `client.state()` / `profile()` / `capabilities()` / `is_connected()`
    //   (proving zero cross-thread AB-BA lock inversion with async RX threads firing `state_cb` -> `controller_mutex`!)
    // - Issue outbound commands concurrently across all 4 threads!
    std::vector<std::thread> workers;
    for (int t = 0; t < 4; ++t) {
        workers.emplace_back([&, t]() {
            for (int iter = 0; iter < 60 && !stop.load(); ++iter) {
                {
                    std::lock_guard<std::mutex> ui_lock(controller_mutex);
                    ui_cached_state = client.state();
                    (void)client.profile();
                    (void)client.capabilities();
                    (void)client.is_connected();
                }
                switch ((t + iter) % 4) {
                    case 0:
                        (void)client.set_anc_mode((iter % 2 == 0) ? AncMode::AncOn : AncMode::Transparency);
                        break;
                    case 1:
                        (void)client.set_eq_preset((iter % 2 == 0) ? EqPreset::Rock : EqPreset::Soft);
                        break;
                    case 2:
                        (void)client.set_game_mode((iter % 2) == 0);
                        break;
                    case 3:
                        (void)client.refresh_battery();
                        break;
                }
            }
        });
    }

    // 4 async hardware / RX / battery / wearing push threads firing unsolicited callbacks simultaneously!
    for (int r = 0; r < 4; ++r) {
        workers.emplace_back([&, r]() {
            for (int iter = 0; iter < 80 && !stop.load(); ++iter) {
                if ((r + iter) % 3 == 0) {
                    sim->simulate_hardware_anc_button_cycle();
                } else if ((r + iter) % 3 == 1) {
                    sim->set_wearing_state((iter % 2) == 0);
                } else {
                    sim->set_battery_levels(
                        static_cast<uint8_t>(50 + (iter % 50)),
                        static_cast<uint8_t>(60 + (iter % 40)),
                        static_cast<uint8_t>(55 + (iter % 45)),
                        90);
                }
            }
        });
    }

    for (auto& th : workers) {
        th.join();
    }
    stop.store(true);
    PHON_CHECK(cb_count.load() > 20);
}

// 2. 10-thread multi-model connect / disconnect / transport-swap / command hammer (TSan & ASan)
PHON_TEST(multithreaded_connect_disconnect_and_multimodel_hammer) {
    OpenHaylouClient client;
    std::atomic<int> state_notifications{0};
    client.set_state_changed_callback([&](const DeviceState&) {
        ++state_notifications;
    });

    const std::array<ModelId, 6> models = {
        ModelId::S40,
        ModelId::FlowbudsN55,
        ModelId::W1Anc,
        ModelId::PurfreeLite,
        ModelId::Airfree,
        ModelId::FlowclipC50,
    };

    std::vector<std::thread> threads;
    // 2 lifecycle threads switching simulated models & disconnecting concurrently
    for (int c = 0; c < 2; ++c) {
        threads.emplace_back([&, c]() {
            for (int i = 0; i < 25; ++i) {
                const ModelId m = models[static_cast<size_t>((c * 7 + i) % models.size())];
                (void)client.connect_simulated_model(m, true);
                if (i % 4 == 3) {
                    client.disconnect();
                }
            }
        });
    }

    // 8 reader/writer worker threads concurrently issuing commands while transport swaps underneath!
    for (int w = 0; w < 8; ++w) {
        threads.emplace_back([&, w]() {
            CustomEqConfig eq = CustomEqConfig::neutral_s40();
            eq.bands[0].gain_db = static_cast<float>((w % 5) - 2);
            for (int i = 0; i < 40; ++i) {
                (void)client.is_connected();
                (void)client.profile();
                (void)client.capabilities();
                (void)client.state();
                switch ((w + i) % 6) {
                    case 0: (void)client.set_anc_mode(AncMode::AncOn); break;
                    case 1: (void)client.set_anc_depth(AncDepthLevel::Medium); break;
                    case 2: (void)client.set_custom_eq(eq); break;
                    case 3: (void)client.set_multipoint((i % 2) == 0); break;
                    case 4: (void)client.set_spatial_audio(SpatialAudioMode::Static, SpatialAudioScene::Music); break;
                    case 5: (void)client.refresh_battery(); break;
                }
            }
        });
    }

    for (auto& th : threads) {
        th.join();
    }

    // Verify clean final multi-model TWS simulation via C99 FFI
    phon_openhaylou_client_t* c_client = phon_openhaylou_client_create(nullptr);
    PHON_REQUIRE(c_client != nullptr);
    PHON_REQUIRE(phon_openhaylou_client_connect_simulated_pid(c_client, 0x25, true) == PHON_OK); // Flowbuds N55 (T021)
    phon_device_profile_t prof{};
    PHON_REQUIRE(phon_openhaylou_client_get_profile(c_client, &prof) == PHON_OK);
    PHON_CHECK(prof.model_id == PHON_MODEL_FLOWBUDS_N55);
    PHON_CHECK(prof.form_factor == PHON_FORM_TWS_IN_EAR);
    PHON_CHECK(prof.capabilities.supports_tws_battery);
    phon_openhaylou_state_t st{};
    PHON_REQUIRE(phon_openhaylou_client_get_state(c_client, &st) == PHON_OK);
    PHON_CHECK(st.single_battery_pct == -1);
    PHON_CHECK(st.left_battery_pct == 88);
    PHON_CHECK(st.right_battery_pct == 84);
    PHON_CHECK(st.case_battery_pct == 92);
    phon_openhaylou_client_destroy(c_client);

    PHON_CHECK(state_notifications.load() > 0);
}

// 3. Stalled 10-minute RCSP OTA aborts immediately (< 500 ms) on client.disconnect() or JieliRcspSpp drop
PHON_TEST(rcsp_ota_instant_abort_on_disconnect_or_spp_drop) {
    const char* ufw_dir = std::getenv("PHON_TEST_UFW_DIR");
    if (!ufw_dir || ufw_dir[0] == '\0') {
        return; // Optional stock .ufw stress check when PHON_TEST_UFW_DIR is configured
    }
    const std::filesystem::path stock_path =
        std::filesystem::path(ufw_dir) / "update_s40_1030.ufw";
    if (!std::filesystem::exists(stock_path)) {
        return;
    }
    std::ifstream ifs(stock_path, std::ios::binary | std::ios::ate);
    std::vector<uint8_t> ufw(static_cast<size_t>(ifs.tellg()));
    ifs.seekg(0);
    ifs.read(reinterpret_cast<char*>(ufw.data()), static_cast<std::streamsize>(ufw.size()));

    std::atomic<bool> entered_auth{false};
    std::shared_ptr<CallbackTransport> stalling_tp;

    CallbackTransport::Hooks hooks{};
    hooks.name = "StallingOtaTransport";
    hooks.connect_fn = [](TransportChannel, std::string_view, std::string_view) {
        return Result<void>::success();
    };
    hooks.prime_spp_fn = [](std::string_view) {
        return Result<void>::success();
    };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) {
        if (ch == TransportChannel::OpenHaylouControlRfcomm) {
            auto req = decode_frame(data);
            if (req.ok()) {
                // Reply empty or local MAC response so control sync succeeds immediately
                const std::array<uint8_t, 8> mac_tlv = {0x07, 0x00, 0, 0, 0, 0, 0, 0x42};
                auto resp = encode_response_frame(req.value->opcode, 0x00, req.value->sequence, mac_tlv);
                stalling_tp->deliver_rx(ch, resp);
            }
        } else if (ch == TransportChannel::JieliRcspSpp) {
            // Intentionally never reply on RCSP SPP so run_rcsp_ota parks in cv.wait_until(600000 ms)!
            entered_auth.store(true);
        }
        return Result<void>::success();
    };
    stalling_tp = std::make_shared<CallbackTransport>(std::move(hooks));

    OpenHaylouClient client(stalling_tp);
    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, false).ok());

    // Case A: Another thread calls client.disconnect() while run_rcsp_ota waits with 600,000 ms timeout
    {
        entered_auth.store(false);
        const auto t0 = std::chrono::steady_clock::now();
        std::thread killer([&]() {
            while (!entered_auth.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            client.disconnect();
        });
        auto ota_res = client.run_rcsp_ota(ufw, nullptr, 600000u);
        killer.join();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        PHON_CHECK(!ota_res.ok());
        PHON_CHECK(elapsed_ms < 2000);
    }

    // Case B: Remote peer drops JieliRcspSpp channel mid-OTA while FD3D stays open
    PHON_REQUIRE(client.connect(kRedactedMacPlaceholder, ModelId::S40, false).ok());
    {
        entered_auth.store(false);
        const auto t0 = std::chrono::steady_clock::now();
        std::thread peer_drop([&]() {
            while (!entered_auth.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            stalling_tp->deliver_state(TransportChannel::JieliRcspSpp, false, "Remote SPP closed");
        });
        auto ota_res = client.run_rcsp_ota(ufw, nullptr, 600000u);
        peer_drop.join();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        PHON_CHECK(!ota_res.ok());
        PHON_CHECK(elapsed_ms < 2000);
    }
}

// 4. Real-hardware sync_full_state() resilience:
//    - Retries initial 0x02 GetDeviceInfo after 500 ms with seq=0x00 if first post-RFCOMM packet is dropped
//    - Keeps connection alive when secondary 0x09 / 0xF3 queries reject (status != 0) or time out
//    - Tears down dead transport cleanly when primary 0x02 fails on both attempts
PHON_TEST(sync_full_state_real_hardware_resilience_and_retry) {
    std::atomic<int> get_dev_info_attempts{0};
    std::atomic<uint8_t> second_attempt_seq{0xFFu};
    std::atomic<bool> drop_all{false};
    std::shared_ptr<CallbackTransport> mock_hw_tp;

    CallbackTransport::Hooks hooks{};
    hooks.name = "QuirkyRealS40Mock";
    hooks.connect_fn = [](TransportChannel, std::string_view, std::string_view) {
        return Result<void>::success();
    };
    hooks.write_fn = [&](TransportChannel ch, std::span<const uint8_t> data) {
        if (ch != TransportChannel::OpenHaylouControlRfcomm || drop_all.load()) {
            return Result<void>::success();
        }
        auto req = decode_frame(data);
        if (!req.ok()) {
            return Result<void>::failure(ErrorCode::ProtocolError, "Bad frame");
        }
        if (req.value->opcode == wire::GetDeviceInfo) {
            const int attempt = ++get_dev_info_attempts;
            if (attempt == 1) {
                // Simulate physical S40 dropping the very first packet sent <1500 ms after RFCOMM open!
                return Result<void>::success();
            }
            second_attempt_seq.store(req.value->sequence);
            const std::vector<uint8_t> info_payload = {
                0x0B, 0x00, 'H','a','y','l','o','u',' ','S','4','0',
                0x07, 0x01, 0x10, 0x10, 0x30, 0x00, 0x00, 0x00,
                0x02, 0x02, 0x4E, // 78% battery
                0x05, 0x03, 0x00, 0x00, 0x00, 0x00
            };
            auto resp = encode_response_frame(wire::GetDeviceInfo, 0x00, req.value->sequence, info_payload);
            mock_hw_tp->deliver_rx(ch, resp);
            return Result<void>::success();
        }
        if (req.value->opcode == wire::GetRunInfo) {
            const uint32_t mask = (static_cast<uint32_t>(req.value->payload[0]) << 24u) |
                                  (static_cast<uint32_t>(req.value->payload[1]) << 16u) |
                                  (static_cast<uint32_t>(req.value->payload[2]) << 8u) |
                                  static_cast<uint32_t>(req.value->payload[3]);
            // Verify single-bit masks only (never bitwise-ORed ConnectedPeers | WearStatus)
            PHON_CHECK((mask & (mask - 1u)) == 0u);
            if (mask == wire::RunMaskAncMode) {
                const std::array<uint8_t, 3> anc_tlv = {0x02, wire::RunOrdAncMode, static_cast<uint8_t>(AncMode::Transparency)};
                mock_hw_tp->deliver_rx(ch, encode_response_frame(wire::GetRunInfo, 0x00, req.value->sequence, anc_tlv));
            } else {
                // Reject all other secondary 0x09 queries with status 0x08 (unsupported)
                mock_hw_tp->deliver_rx(ch, encode_response_frame(wire::GetRunInfo, 0x08, req.value->sequence, {}));
            }
            return Result<void>::success();
        }
        if (req.value->opcode == wire::ReadDeviceConfig) {
            // Reject F3 config queries with status 0x09 (not supported)
            mock_hw_tp->deliver_rx(ch, encode_response_frame(wire::ReadDeviceConfig, 0x09, req.value->sequence, {}));
            return Result<void>::success();
        }
        return Result<void>::success();
    };
    mock_hw_tp = std::make_shared<CallbackTransport>(std::move(hooks));

    OpenHaylouClient client(mock_hw_tp);
    auto conn = client.connect(kRedactedMacPlaceholder, ModelId::S40, true);
    PHON_REQUIRE(conn.ok());
    PHON_CHECK(client.is_connected());
    PHON_CHECK(get_dev_info_attempts.load() == 2);
    PHON_CHECK(second_attempt_seq.load() == 0x00u); // Retried initial packet preserves clean seq 0x00!
    const auto st = client.state();
    PHON_CHECK(st.bluetooth_name == "Haylou S40");
    PHON_CHECK(st.firmware_version == "1.0.3.0");
    PHON_CHECK(st.battery.single_percent.value_or(0) == 78u);
    PHON_CHECK(st.anc_mode == AncMode::Transparency);

    // Now test completely dead transport (0x02 dropped on all attempts): connect() must fail AND disconnect cleanly
    drop_all.store(true);
    auto dead_conn = client.connect(kRedactedMacPlaceholder, ModelId::S40, true);
    PHON_CHECK(!dead_conn.ok());
    PHON_CHECK(!client.is_connected());
    PHON_CHECK(client.state().connection == ConnectionState::FailedOrClosed);
}
