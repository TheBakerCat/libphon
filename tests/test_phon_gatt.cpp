/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"
#include "phon/crash_report.hpp"
#include "phon/phon_gatt.hpp"
#include "cphon/c_api.h"
#include "phon/ufw.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <limits>
#include <mutex>
#include <thread>

void link_phon_gatt_tests() {}

using namespace phon;

namespace {
uint16_t test_crc(std::span<const uint8_t> data) {
    return phon_crc16_ccitt(data.data(), data.size());
}

std::vector<uint8_t> response(uint8_t seq, uint8_t op, std::vector<uint8_t> payload) {
    std::vector<uint8_t> bytes{PHON_FRAME_MAGIC_0, PHON_FRAME_MAGIC_1, PHON_PROTO_VER,
                               seq, op, static_cast<uint8_t>(payload.size()),
                               static_cast<uint8_t>(payload.size() >> 8)};
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    auto crc = test_crc(bytes);
    bytes.push_back(static_cast<uint8_t>(crc));
    bytes.push_back(static_cast<uint8_t>(crc >> 8));
    return bytes;
}
} // namespace

PHON_TEST(phon_gatt_state_controls_and_events) {
    std::shared_ptr<CallbackTransport> transport;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto channel, auto, auto service) {
        return channel == TransportChannel::PhonGatt && service == kPhonServiceUuid
                   ? Result<void>::success()
                   : Result<void>::failure(ErrorCode::InvalidArgument, "Wrong service");
    };
    unsigned writes = 0;
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        ++writes;
        PHON_CHECK(channel == TransportChannel::PhonGatt);
        PHON_CHECK(req.size() >= PHON_GATT_OVERHEAD_SIZE &&
                   req[0] == PHON_FRAME_MAGIC_0 && req[1] == PHON_FRAME_MAGIC_1 &&
                   req[2] == PHON_PROTO_VER);
        PHON_CHECK(test_crc(req.first(req.size() - 2)) ==
                    (static_cast<uint16_t>(req[req.size() - 2]) | static_cast<uint16_t>(req.back()) << 8));
        if (req[4] == 1) {
            PHON_CHECK(req.size() == 9);
            const uint16_t exp_crc = test_crc(req.first(7));
            PHON_CHECK(req[3] == 1 &&
                       req[7] == static_cast<uint8_t>(exp_crc & 0xFFu) &&
                       req[8] == static_cast<uint8_t>((exp_crc >> 8u) & 0xFFu));
            const std::vector<uint8_t> payload{0, 1, 2, 3, 2, 76, 0x70, 0x0f, 3, 0, 3,
                                               0x00, 0x77, 0x01, 0x00, 2, 3, 1, 0, 0x73, 0,
                                               0x56, 0x34, 0x12, 0x00};
            auto event = response(9, 0x7f, {2, 76});
            auto wrong_seq = response(static_cast<uint8_t>(req[3] - 1), 0x81, payload);
            auto right = response(req[3], 0x81, payload);
            transport->deliver_rx(channel, event);
            transport->deliver_rx(channel, wrong_seq);
            transport->deliver_rx(channel, right);
        } else if (req[4] == 2) {
            PHON_CHECK(req.size() == 12);
            auto reply = response(req[3], 0x82, {0, req[7], req[8], req[9]});
            transport->deliver_rx(channel, reply);
        } else if (req[4] == 3) {
            auto reply = response(req[3], 0x83, {0, req[7], 0x80, 0xbb, 0, 0});
            transport->deliver_rx(channel, reply);
        } else if (req[4] == 0x42) {
            auto reply = response(req[3], 0xc2, {0, req[7], req[8], req[9], req[10], req[11], req[12]});
            transport->deliver_rx(channel, reply);
        } else if (req[4] == 0x43) {
            auto reply = response(req[3], 0xc3, {0, 1, 50, 0x34, 0x12, 0, 0});
            transport->deliver_rx(channel, reply);
        } else if (req[4] == 0x10) {
            PHON_CHECK(req.size() == 17 && req[7] == 0 && req[8] == 0 &&
                        req[9] == 0xc0 && req[10] == 0xbf);
            transport->deliver_rx(channel, response(req[3], 0x90, {0}));
        } else if (req[4] == 0x11) {
            PHON_CHECK(req.size() == 26 && req[7] == 1 && req[8] == 63 && req[9] == 2 &&
                        req[10] == 1 && req[11] == 7 && req[12] == 0 && req[13] == 0 &&
                        req[14] == 0x7a && req[15] == 0x44);
            transport->deliver_rx(channel, response(req[3], 0x91, {0, 1}));
        } else if (req[4] == 0x12) {
            PHON_CHECK(req.size() == 13 && req[7] == 0 && req[8] == 0x77 && req[9] == 1);
            transport->deliver_rx(channel, response(req[3], 0x92, {0, 0x80, 0xbb, 0, 0}));
        } else if (req[4] == 0x13) {
            transport->deliver_rx(channel, response(req[3], 0x93, {0, req[7]}));
        }
        return Result<void>::success();
    };
    transport = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(transport);
    PHON_REQUIRE(client.connect("test").ok());
    PHON_CHECK(transport->is_connected(TransportChannel::PhonGatt));
    auto state = client.get_device_state();
    PHON_REQUIRE(state.ok());
    PHON_CHECK(state.value->firmware_version == (std::array<uint8_t, 3>{1, 2, 3}));
    PHON_CHECK(state.value->active_bank == 2 && state.value->battery_percent == 76);
    PHON_CHECK(state.value->battery_mv == 3952 && state.value->sample_rate_hz == 96000);
    PHON_CHECK(state.value->anc_mode == PhonAncMode::Transparency && state.value->wind_noise_cancel);
    PHON_CHECK(state.value->broadcast_id == 0x123456u && state.value->imu_status == 0x73);
    auto events = client.take_events();
    PHON_REQUIRE(events.size() == 1);
    PHON_CHECK(events[0].sequence == 9 && events[0].id == 2 && events[0].payload == std::vector<uint8_t>{76});
    PHON_CHECK(client.take_events().empty());
    PHON_CHECK(client.set_anc(PhonAncMode::Adaptive, PhonAncDepth::Deep, true).ok());
    PHON_CHECK(client.set_audio_mode(PhonAudioMode::ClassicLdac).ok());
    auto cues = client.get_cue_config();
    PHON_REQUIRE(cues.ok());
    PHON_CHECK(cues.value->enabled && cues.value->volume_percent == 50 && cues.value->enabled_mask == 0x1234);
    cues = client.set_cue_config({true, 70, 0x12345678});
    PHON_REQUIRE(cues.ok());
    PHON_CHECK(cues.value->enabled_mask == 0x12345678);
    PHON_CHECK(client.set_peq_preamp(-1.5f, 0).ok());
    PhonPeqBand band{63, 2, true, PhonFilterType::AllPass, 1000, 1, 0};
    PHON_CHECK(client.set_peq_bands(std::span<const PhonPeqBand>(&band, 1)).ok());
    auto committed = client.commit_peq(96000);
    PHON_CHECK(committed.ok() && *committed.value == 48000);
    PHON_CHECK(client.set_factory_compensation(false).ok());
    const auto count = writes;
    PHON_CHECK(!client.set_cue_config({true, 101, 0}).ok());
    PHON_CHECK(!client.set_anc(PhonAncMode::Off, static_cast<PhonAncDepth>(0), false).ok());
    band.q = std::numeric_limits<float>::quiet_NaN();
    PHON_CHECK(!client.set_peq_bands(std::span<const PhonPeqBand>(&band, 1)).ok());
    PHON_CHECK(writes == count);
    client.disconnect();
    PHON_CHECK(!transport->is_connected(TransportChannel::PhonGatt));
    PHON_CHECK(client.get_device_state(10).error.code == ErrorCode::NotConnected);
}

PHON_TEST(phon_gatt_failures_disconnect_and_reconnect) {
    std::shared_ptr<CallbackTransport> transport;
    std::mutex mutex;
    std::condition_variable cv;
    bool written = false;
    uint8_t mode = 0;
    uint8_t old_seq = 0;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        if (mode == 0) {
            auto pending = response(req[3], static_cast<uint8_t>(req[4] | 0x80), {0x0a});
            transport->deliver_rx(channel, pending);
        } else if (mode == 1) {
            auto corrupt = response(req[3], static_cast<uint8_t>(req[4] | 0x80), {0});
            corrupt.back() ^= 1;
            transport->deliver_rx(channel, corrupt);
        } else if (mode == 2) {
            std::lock_guard lock(mutex);
            old_seq = req[3];
            written = true;
            cv.notify_all();
        } else if (mode == 3) {
            auto stale = response(old_seq, static_cast<uint8_t>(req[4] | 0x80), {0, 9});
            auto current = response(req[3], static_cast<uint8_t>(req[4] | 0x80), {0, 7});
            transport->deliver_rx(channel, stale);
            transport->deliver_rx(channel, current);
        }
        return Result<void>::success();
    };
    transport = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(transport);
    PHON_REQUIRE(client.connect("test").ok());
    auto pending = client.command(0x30);
    PHON_CHECK(!pending.ok() && pending.error.code == ErrorCode::Pending && pending.error.device_status == 0x0a);
    mode = 1;
    PHON_CHECK(client.command(1).error.code == ErrorCode::ProtocolError);
    mode = 2;
    Result<std::vector<uint8_t>> blocked;
    std::thread request([&] { blocked = client.command(1, {}, 3000); });
    {
        std::unique_lock lock(mutex);
        cv.wait_for(lock, std::chrono::seconds(1), [&] { return written; });
    }
    PHON_CHECK(written);
    transport->deliver_state(TransportChannel::PhonGatt, false);
    request.join();
    PHON_CHECK(blocked.error.code == ErrorCode::NotConnected);
    mode = 3;
    PHON_REQUIRE(client.connect("test").ok());
    auto reply = client.command(1, {}, 100);
    PHON_REQUIRE(reply.ok());
    PHON_CHECK(*reply.value == std::vector<uint8_t>{7});
    mode = 4;
    PHON_CHECK(client.command(1, {}, 5).error.code == ErrorCode::Timeout);
}

PHON_TEST(phon_gatt_c_api_callback_transport) {
    struct Context {
        phon_transport_t* transport = nullptr;
    } context;
    phon_transport_callbacks_t callbacks{};
    callbacks.user_data = &context;
    callbacks.connect = [](void*, uint8_t channel, const char*, const char* service) -> int32_t {
        if (channel != PHON_CHANNEL_PHON_GATT || std::string_view(service) != PHON_GATT_SVC_UUID_STR) {
            return PHON_ERR_INVALID_ARG;
        }
        return PHON_OK;
    };
    callbacks.write = [](void* user, uint8_t channel, const uint8_t* data, size_t len) -> int32_t {
        auto* context = static_cast<Context*>(user);
        if (len < 9) { return PHON_ERR_PROTOCOL; }
        if (data[4] == 1) {
            auto event = response(1, 0x7f, {2, 90});
            phon_transport_deliver_rx(context->transport, channel, event.data(), event.size());
            auto state = response(data[3], 0x81,
                {0, 1, 0, 0, 1, 90, 0x70, 0x0f, 2, 0, 3, 0x80, 0xbb, 0, 0,
                 0, 3, 0, 0, 0, 0, 0, 0, 0, 0});
            phon_transport_deliver_rx(context->transport, channel, state.data(), state.size());
        } else {
            auto rejected = response(data[3], static_cast<uint8_t>(data[4] | 0x80), {6});
            phon_transport_deliver_rx(context->transport, channel, rejected.data(), rejected.size());
        }
        return PHON_OK;
    };
    context.transport = phon_transport_create_callbacks("Phon test", callbacks);
    auto* client = phon_gatt_client_create(context.transport);
    PHON_REQUIRE(client != nullptr);
    PHON_REQUIRE(phon_gatt_connect(client, "test") == PHON_OK);
    phon_device_state_t state{};
    uint8_t status = 255;
    PHON_REQUIRE(phon_gatt_get_state(client, &state, 100, &status) == PHON_OK);
    PHON_CHECK(state.battery_percent == 90 && state.sample_rate_hz == 48000 && status == 0);
    phon_event_t event{};
    PHON_CHECK(phon_gatt_pop_event(client, &event) && event.id == 2 && event.payload[0] == 90);
    PHON_CHECK(!phon_gatt_pop_event(client, &event));
    PHON_CHECK(phon_gatt_set_audio_mode(client, 0, 100, &status) == PHON_ERR_DEVICE_REJECTED);
    PHON_CHECK(status == 6);
    phon_response_t raw{};
    PHON_CHECK(phon_gatt_command(client, 0x30, nullptr, 0, 100, &raw, &status) == PHON_ERR_DEVICE_REJECTED);
    PHON_CHECK(status == 6 && raw.payload_len == 0);
    phon_gatt_client_destroy(client);
    phon_transport_destroy(context.transport);
}

namespace {
std::vector<uint8_t> build_synthetic_phonota(std::span<const uint8_t> ciphertext) {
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
} // namespace

PHON_TEST(phon_beacon_capabilities_and_cache) {
    // 1. Service-UUID-only compatibility with ec817a1f (no 0x464F payload)
    const std::array<std::string_view, 1> uuids = {kPhonServiceUuid};
    auto svc_only = parse_phon_advertisement({}, uuids, "Phon-S40");
    PHON_REQUIRE(svc_only.ok());
    PHON_CHECK(svc_only.value->model_id == static_cast<uint16_t>(ModelId::S40));
    PHON_CHECK(svc_only.value->matched_model == ModelId::S40);
    PHON_CHECK(svc_only.value->has_service_uuid && !svc_only.value->has_manufacturer_beacon);
    PHON_CHECK(svc_only.value->is_connectable_ready());
    PHON_CHECK(!svc_only.value->battery_percent.has_value());

    // 2. Full "OF" v1 manufacturer beacon (9 bytes)
    const std::array<uint8_t, 9> beacon = {
        0x01,       // beacon_version = 1
        0x12, 0x00, // model_id = 18 (S40)
        0x01,       // proto_version = 1
        0x07,       // flags: CONNECTABLE_READY | OTA_TENTATIVE_PENDING | CHARGING
        73,         // battery = 73%
        0xAA, 0x55, // feature_hint_lo16 = 0x55AA
        0x00        // reserved
    };
    auto parsed = parse_phon_advertisement(beacon, false, "Phon-S40");
    PHON_REQUIRE(parsed.ok());
    PHON_CHECK(parsed.value->matched_model == ModelId::S40);
    PHON_CHECK(parsed.value->is_connectable_ready());
    PHON_CHECK(parsed.value->is_ota_tentative_pending());
    PHON_CHECK(parsed.value->is_charging());
    PHON_CHECK(!parsed.value->is_tws_dual_battery());
    PHON_CHECK(parsed.value->battery_percent == 73);
    PHON_CHECK(parsed.value->feature_hint_lo16 == 0x55AAu);

    // 3. Unknown battery (0xFF)
    auto unknown_bat = beacon;
    unknown_bat[5] = 0xFF;
    auto parsed_unk = parse_phon_advertisement(unknown_bat, true);
    PHON_REQUIRE(parsed_unk.ok());
    PHON_CHECK(!parsed_unk.value->battery_percent.has_value());
    PHON_CHECK(parsed_unk.value->has_service_uuid && parsed_unk.value->has_manufacturer_beacon);

    // 3b. Generic Phon beacon (0x0000) & generic service-UUID-only name do NOT falsely resolve to S35 or S40
    const std::array<uint8_t, 9> generic_beacon = {
        0x01,       // beacon_version = 1
        0x00, 0x00, // PHON_BEACON_MODEL_GENERIC (0x0000)
        0x01,       // proto_version = 1
        0x01,       // flags: CONNECTABLE_READY
        88,         // battery = 88%
        0x00, 0x00,
        0x00
    };
    auto parsed_generic = parse_phon_advertisement(generic_beacon, true, "Phon-Generic-BR28");
    PHON_REQUIRE(parsed_generic.ok());
    PHON_CHECK(!parsed_generic.value->matched_model.has_value());
    PHON_CHECK(parsed_generic.value->battery_percent == 88);

    auto svc_generic = parse_phon_advertisement({}, uuids, "Phon-Generic-BR28");
    PHON_REQUIRE(svc_generic.ok());
    PHON_CHECK(svc_generic.value->model_id == static_cast<uint16_t>(ModelId::Generic));
    PHON_CHECK(svc_generic.value->matched_model == ModelId::Generic);

    // 4. Reject unrelated advertisement
    PHON_CHECK(!parse_phon_advertisement({}, false, "Other").ok());

    // 5. Capability exchange + caching + ERR_UNKNOWN_OP (0x05) graceful fallback via SimulatedS40Transport
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("PHON_S40_SIM").ok());

    auto caps = client.get_capabilities();
    PHON_REQUIRE(caps.ok());
    PHON_CHECK(!caps.value->synthesized_fallback);
    PHON_CHECK(caps.value->model_id == 18);
    PHON_CHECK(caps.value->max_peq_bands == 64);
    PHON_CHECK(caps.value->factory_peq_bands == 10);
    PHON_CHECK(caps.value->anc_depth_levels == 3);
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::HwPeq));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::SignedDualbankOta));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::AuracastSink));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::AncAdaptive));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::AncWindCancel));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::QuietRoomAnc));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::HoodMode));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::FitSealCalib));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::AntiShockDrc));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::HumNotchTracker));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::SpeakToChat));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::TransparencyProfiles));
    PHON_CHECK(caps.value->has_feature(PhonFeatureFlags::DeviceRename));
    PHON_CHECK(caps.value->to_device_capabilities().supports_bluetooth_rename);
    PHON_CHECK(caps.value->supports_codec(PhonCodecMask::Ldac | PhonCodecMask::Aac));

    // Device rename via PHON_OP_DEVICE_NAME (0x06)
    auto init_name = client.get_device_name();
    PHON_REQUIRE(init_name.ok());
    PHON_CHECK(!init_name.value->empty());
    PHON_CHECK(!client.set_device_name("   ").ok());
    PHON_CHECK(!client.set_device_name(std::string(29, 'A')).ok());
    auto renamed = client.set_device_name("  Studio Phon S40  ");
    PHON_REQUIRE(renamed.ok());
    PHON_CHECK(*renamed.value == "Studio Phon S40");
    auto readback = client.get_device_name();
    PHON_REQUIRE(readback.ok());
    PHON_CHECK(*readback.value == "Studio Phon S40");
    PHON_CHECK(client.snapshot().has_device_name);
    PHON_CHECK(client.snapshot().device_name == "Studio Phon S40");

    // Cached lookup survives even if firmware would reject refresh
    sim->set_simulate_phon_capabilities_unknown_op(true);
    auto cached_hit = client.get_capabilities();
    PHON_REQUIRE(cached_hit.ok());
    PHON_CHECK(!cached_hit.value->synthesized_fallback);

    // force_refresh queries firmware -> receives ERR_UNKNOWN_OP (0x05) -> synthesizes fallback
    auto fallback = client.get_capabilities(3000, ModelId::S40, true);
    PHON_REQUIRE(fallback.ok());
    PHON_CHECK(fallback.value->synthesized_fallback);
    PHON_CHECK(fallback.value->max_peq_bands == 64);
    PHON_CHECK(fallback.value->has_feature(PhonFeatureFlags::CustomCues));
    auto cached_opt = client.cached_capabilities("PHON_S40_SIM");
    PHON_REQUIRE(cached_opt.has_value());
    PHON_CHECK(cached_opt->synthesized_fallback);

    // C API advertisement & capabilities check
    phon_beacon_info_t c_beacon{};
    PHON_REQUIRE(phon_parse_advertisement(
        beacon.data(), beacon.size(), true, "Phon-S40", &c_beacon) == PHON_OK);
    PHON_CHECK(c_beacon.model_id == 18 && c_beacon.battery_percent == 73);
    PHON_CHECK(c_beacon.firmware_flavor == PHON_FLAVOR_PHON);
    PHON_CHECK(phon_is_service_uuid("50484F4E-5334-3000-0001-000000000000"));
}

PHON_TEST(phon_sim_auracast_sleep_cues_crash_and_ota_fsm) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);
    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("PHON_S40_SIM").ok());

    // Auracast 0x04
    auto st = client.auracast_scan_start();
    PHON_REQUIRE(st.ok());
    PHON_CHECK(st.value->state == 1);
    auto sources = client.auracast_get_sources();
    PHON_REQUIRE(sources.ok());
    PHON_CHECK(sources.value->size() == 2);
    PHON_CHECK((*sources.value)[0].broadcast_id == 0x112233u);
    auto joined = client.auracast_join(0x112233u);
    PHON_REQUIRE(joined.ok());
    PHON_CHECK(joined.value->state == 4 && joined.value->broadcast_id == 0x112233u);
    std::array<uint8_t, 16> code{};
    code.fill(0x5A);
    auto joined_enc = client.auracast_join(0x445566u, code);
    PHON_REQUIRE(joined_enc.ok());
    PHON_CHECK(joined_enc.value->state == 4 && joined_enc.value->broadcast_id == 0x445566u);
    auto stopped = client.auracast_stop();
    PHON_REQUIRE(stopped.ok());
    PHON_CHECK(stopped.value->state == 0 && stopped.value->broadcast_id == 0);

    // Sleep & gesture config 0x20
    PHON_CHECK(client.set_sleep_and_gesture_config({90, 1200, 50, 0x0D}).ok());
    PHON_CHECK(!client.set_sleep_and_gesture_config({0, 1200, 50, 0x0D}).ok());

    // Cues 0x42/0x43
    auto cues = client.set_cue_config({true, 80, 0x0000000Fu});
    PHON_REQUIRE(cues.ok());
    PHON_CHECK(cues.value->enabled && cues.value->volume_percent == 80 && cues.value->enabled_mask == 0x0Fu);

    // Crash dump 0x35 (empty then seeded)
    auto clean_dump = client.read_crash_dump();
    PHON_REQUIRE(clean_dump.ok());
    PHON_CHECK(!clean_dump.value->present && clean_dump.value->total_bytes == 0);

    std::vector<uint8_t> crash_rec(PHON_CRASH_RECORD_BYTES, 0);
    phon_wire_wr_le32(crash_rec.data(), PHON_CRASH_MAGIC); // "PHON" LE
    crash_rec[4] = 1; crash_rec[5] = 0;
    crash_rec[8] = 0x00; crash_rec[9] = 0x10; // bank base 0x1000
    std::memcpy(crash_rec.data() + 92, "panic:test_vector", 17);
    const uint16_t crash_crc = crc16_xmodem(std::span<const uint8_t>(crash_rec.data() + 8, 120), 0x0000u);
    crash_rec[6] = static_cast<uint8_t>(crash_crc);
    crash_rec[7] = static_cast<uint8_t>(crash_crc >> 8u);
    sim->set_simulated_crash_dump(crash_rec);

    auto loaded_dump = client.read_crash_dump();
    PHON_REQUIRE(loaded_dump.ok());
    PHON_CHECK(loaded_dump.value->present && loaded_dump.value->crc_valid);
    PHON_CHECK(loaded_dump.value->active_bank_base == 0x1000u);
    PHON_CHECK(loaded_dump.value->last_log == "panic:test_vector");

    // .phonota verifier + page-aligned OTA FSM (0x0A pending + 10ms pacing + bank flip)
    std::vector<uint8_t> payload(1100, 0);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37u + 11u) & 0xFFu);
    }
    const auto phonota = build_synthetic_phonota(payload);
    auto verified = verify_phonota_bytes(phonota);
    PHON_REQUIRE(verified.ok());
    PHON_CHECK(verified.value->image_size == payload.size());

    auto bad_ota = phonota;
    bad_ota.back() ^= 0xFFu;
    PHON_CHECK(!verify_phonota_bytes(bad_ota).ok());

    PHON_CHECK(sim->phon_active_bank() == 1);
    PhonOtaOptions ota_opts{};
    ota_opts.pacing_ms = 1;
    ota_opts.pending_poll_ms = 1;
    bool saw_preparing = false;
    bool saw_verifying = false;
    bool saw_succeeded = false;
    auto ota_res = client.run_ota(phonota, [&](const PhonOtaProgress& p) {
        if (p.phase == PhonOtaPhase::PreparingOnDevice) { saw_preparing = true; }
        if (p.phase == PhonOtaPhase::VerifyingOnDevice) { saw_verifying = true; }
        if (p.phase == PhonOtaPhase::Succeeded) { saw_succeeded = true; }
    }, ota_opts);
    PHON_REQUIRE(ota_res.ok());
    PHON_CHECK(*ota_res.value == payload.size());
    PHON_CHECK(saw_preparing && saw_verifying && saw_succeeded);
    PHON_CHECK(sim->phon_active_bank() == 2);

    // 0004 OTA stream channel mode + window ACK
    PHON_REQUIRE(sim->connect(TransportChannel::PhonOta, "PHON_S40_SIM", kPhonOtaUuid).ok());
    std::vector<uint8_t> big_payload(5000, 0xA5u);
    const auto big_phonota = build_synthetic_phonota(big_payload);
    ota_opts.prefer_ota_stream_channel = true;
    auto stream_res = client.run_ota(big_phonota, {}, ota_opts);
    PHON_REQUIRE(stream_res.ok());
    PHON_CHECK(*stream_res.value == big_payload.size());
    PHON_CHECK(sim->phon_active_bank() == 1);

    // Rollback flips bank back to 2
    PHON_CHECK(client.ota_rollback().ok());
    PHON_CHECK(sim->phon_active_bank() == 2);
}

PHON_TEST(phon_page_alignment_and_cached_read_fallback) {
    std::shared_ptr<CallbackTransport> transport;
    std::vector<uint32_t> write_offsets;
    std::vector<uint16_t> write_lengths;
    std::vector<uint8_t> cached_reply;
    std::atomic<bool> suppress_first_notify{true};
    std::atomic<int> fallback_calls{0};

    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        std::vector<uint8_t> rsp;
        if (op == 0x30) {
            rsp = response(seq, 0xb0, {0, 0x00, 0x10, 0xf3, 0x01}); // window=4096, max_chunk=499
        } else if (op == 0x31) {
            const uint32_t off = static_cast<uint32_t>(req[7]) |
                                 (static_cast<uint32_t>(req[8]) << 8u) |
                                 (static_cast<uint32_t>(req[9]) << 16u) |
                                 (static_cast<uint32_t>(req[10]) << 24u);
            const uint16_t chunk_len = static_cast<uint16_t>(req.size() - 13u);
            write_offsets.push_back(off);
            write_lengths.push_back(chunk_len);
            const uint32_t next = off + chunk_len;
            rsp = response(seq, 0xb1, {
                0,
                static_cast<uint8_t>(next),
                static_cast<uint8_t>(next >> 8u),
                static_cast<uint8_t>(next >> 16u),
                static_cast<uint8_t>(next >> 24u),
            });
            if (off == 0 && suppress_first_notify.exchange(false)) {
                cached_reply = rsp;
                return Result<void>::success();
            }
        } else if (op == 0x32) {
            rsp = response(seq, 0xb2, {0, 0xf4, 0x01, 0x00, 0x00}); // 500
        }
        transport->deliver_rx(channel, rsp);
        return Result<void>::success();
    };
    transport = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(transport);
    client.set_cached_read_fallback([&]() {
        ++fallback_calls;
        if (!cached_reply.empty()) {
            transport->deliver_rx(TransportChannel::PhonGatt, cached_reply);
        }
    }, 5);
    PHON_REQUIRE(client.connect("test").ok());

    std::vector<uint8_t> payload(500, 0x3Cu);
    const auto img = build_synthetic_phonota(payload);
    PhonOtaOptions opts{};
    opts.pacing_ms = 0;
    opts.cached_read_fallback_ms = 5;
    auto res = client.run_ota(img, {}, opts);
    PHON_REQUIRE(res.ok());
    PHON_CHECK(fallback_calls == 1);
    // Page alignment: at offset 0 (+32 into page), page_remaining = 256 - 32 = 224!
    // Next offset 224 (+32 = 256 -> %256 == 0), page_remaining = 256!
    // Final offset 480 -> remaining = 20!
    PHON_REQUIRE(write_offsets.size() == 3);
    PHON_CHECK(write_offsets[0] == 0 && write_lengths[0] == 224);
    PHON_CHECK(write_offsets[1] == 224 && write_lengths[1] == 256);
    PHON_CHECK(write_offsets[2] == 480 && write_lengths[2] == 20);
}

PHON_TEST(phon_smart_anc_wire_and_fit_calib) {
    // 1. Exact bit-for-bit wire layout verification on a mock CallbackTransport
    std::shared_ptr<CallbackTransport> mock_tp;
    std::vector<uint8_t> last_set_cfg_payload;
    std::vector<uint8_t> last_fit_cmd_payload;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        if (op == 0x21) {
            PHON_CHECK(payload.size() == 24u);
            last_set_cfg_payload.assign(payload.begin(), payload.end());
            std::vector<uint8_t> rsp_body{0x00};
            rsp_body.insert(rsp_body.end(), payload.begin(), payload.end());
            mock_tp->deliver_rx(channel, response(seq, 0xA1u, rsp_body));
        } else if (op == 0x22) {
            PHON_CHECK(payload.empty());
            std::vector<uint8_t> rsp_body{0x00};
            rsp_body.insert(rsp_body.end(), last_set_cfg_payload.begin(), last_set_cfg_payload.end());
            mock_tp->deliver_rx(channel, response(seq, 0xA2u, rsp_body));
        } else if (op == 0x23) {
            PHON_CHECK(payload.empty());
            const std::vector<uint8_t> telem{
                0x00, 0x38, // eff_ff_q14 = 0x3800 = 14336
                0x80, 0x25, // eff_fb_q14 = 0x2580 = 9600
                0xCE,       // ambient_lf_db = -50
                0xC4,       // ambient_hf_db = -60
                33,         // wind_level_pct
                44,         // hood_level_pct
                0x78, 0x00, // hum_freq_hz = 120
                55,         // hum_prominence_db_x10 = 5.5 dB
                0xAB,       // state_flags
                89, 77,     // seal L/R
                0xF4, 0xFF, // leak_l_db_x10 = -12
                0xE2, 0xFF, // leak_r_db_x10 = -30
                12, 30,     // fit_comp_l/r_db_x10
                0x78, 0x56, 0x34, 0x12 // dma_frames = 0x12345678
            };
            std::vector<uint8_t> rsp_body{0x00};
            rsp_body.insert(rsp_body.end(), telem.begin(), telem.end());
            mock_tp->deliver_rx(channel, response(seq, 0xA3u, rsp_body));
        } else if (op == 0x24) {
            PHON_CHECK(payload.size() == 4u);
            last_fit_cmd_payload.assign(payload.begin(), payload.end());
            mock_tp->deliver_rx(channel, response(seq, 0xA4u, {
                0x00,       // status OK
                3,          // Ready
                0x03,       // RefValid | CompEnabled
                40,         // max_boost_db_x10
                91, 82, 0,  // seal L/R, reserved
                0xF6, 0xFF, // leak_l_db_x10 = -10
                0xEC, 0xFF, // leak_r_db_x10 = -20
                10, 20      // applied_comp L/R
            }));
        }
        return Result<void>::success();
    };
    mock_tp = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient mock_client(mock_tp);
    PHON_REQUIRE(mock_client.connect("MOCK_SMART_ANC").ok());

    PhonSmartAncConfig cfg{};
    cfg.quiet_room_mode = PhonQuietRoomMode::QuietRoom;
    cfg.manual_ff_q14 = 12345;
    cfg.manual_fb_q14 = 9876;
    cfg.quiet_min_fb_pct = 25;
    cfg.wind_mode = PhonWindMode::ManualCut;
    cfg.wind_sens = 80;
    cfg.hood_mode = PhonHoodMode::On;
    cfg.hood_sens = 70;
    cfg.anti_shock_en = true;
    cfg.anti_shock_sens = 75;
    cfg.hum_en = true;
    cfg.hum_interval_ms = 320;
    cfg.hum_max_boost_db_x10 = 45;
    cfg.hum_q_x10 = 65;
    cfg.trans_profile = PhonTransProfile::CustomGain;
    cfg.trans_gain_q14 = 20000;
    cfg.speak_to_chat_en = true;
    cfg.speak_sens = 55;
    cfg.speak_hold_s = 10;
    cfg.speak_duck_pct = 85;

    auto set_res = mock_client.set_smart_anc_config(cfg);
    PHON_REQUIRE(set_res.ok());
    PHON_REQUIRE(last_set_cfg_payload.size() == 24u);
    PHON_CHECK(last_set_cfg_payload[0] == 3u);
    PHON_CHECK(last_set_cfg_payload[1] == (12345u & 0xFFu) && last_set_cfg_payload[2] == (12345u >> 8u));
    PHON_CHECK(last_set_cfg_payload[3] == (9876u & 0xFFu) && last_set_cfg_payload[4] == (9876u >> 8u));
    PHON_CHECK(last_set_cfg_payload[5] == 25u);
    PHON_CHECK(last_set_cfg_payload[6] == 2u && last_set_cfg_payload[7] == 80u);
    PHON_CHECK(last_set_cfg_payload[8] == 2u && last_set_cfg_payload[9] == 70u);
    PHON_CHECK(last_set_cfg_payload[10] == 1u && last_set_cfg_payload[11] == 75u);
    PHON_CHECK(last_set_cfg_payload[12] == 1u);
    PHON_CHECK(last_set_cfg_payload[13] == (320u & 0xFFu) && last_set_cfg_payload[14] == (320u >> 8u));
    PHON_CHECK(last_set_cfg_payload[15] == 45u && last_set_cfg_payload[16] == 65u);
    PHON_CHECK(last_set_cfg_payload[17] == 2u);
    PHON_CHECK(last_set_cfg_payload[18] == (20000u & 0xFFu) && last_set_cfg_payload[19] == (20000u >> 8u));
    PHON_CHECK(last_set_cfg_payload[20] == 1u && last_set_cfg_payload[21] == 55u &&
                last_set_cfg_payload[22] == 10u && last_set_cfg_payload[23] == 85u);

    auto get_res = mock_client.get_smart_anc_config();
    PHON_REQUIRE(get_res.ok());
    PHON_CHECK(get_res.value->quiet_room_mode == PhonQuietRoomMode::QuietRoom);
    PHON_CHECK(get_res.value->hum_interval_ms == 320u && get_res.value->trans_gain_q14 == 20000u);
    PHON_CHECK(get_res.value->speak_to_chat_en && get_res.value->speak_duck_pct == 85u);

    auto telem_res = mock_client.get_smart_anc_telemetry();
    PHON_REQUIRE(telem_res.ok());
    PHON_CHECK(telem_res.value->eff_ff_q14 == 14336u && telem_res.value->eff_fb_q14 == 9600u);
    PHON_CHECK(telem_res.value->ambient_lf_db == -50 && telem_res.value->ambient_hf_db == -60);
    PHON_CHECK(telem_res.value->hum_freq_hz == 120u && telem_res.value->hum_prominence_db_x10 == 55u);
    PHON_CHECK(telem_res.value->leak_l_db_x10 == -12 && telem_res.value->leak_r_db_x10 == -30);
    PHON_CHECK(telem_res.value->dma_frames == 0x12345678u);

    auto fit_res = mock_client.run_fit_calibration({PhonFitCalibAction::RunCheck, true, 40, 0});
    PHON_REQUIRE(fit_res.ok());
    PHON_REQUIRE(last_fit_cmd_payload.size() == 4u);
    PHON_CHECK(last_fit_cmd_payload[0] == 2u && last_fit_cmd_payload[1] == 1u && last_fit_cmd_payload[2] == 40u);
    PHON_CHECK(fit_res.value->fit_state == PhonFitState::Ready);
    PHON_CHECK(fit_res.value->leak_l_db_x10 == -10 && fit_res.value->leak_r_db_x10 == -20);
    PHON_CHECK(fit_res.value->applied_comp_l_db_x10 == 10 && fit_res.value->applied_comp_r_db_x10 == 20);

    // Client-side validation rejects out-of-range fields without hitting wire
    auto bad_cfg = cfg;
    bad_cfg.quiet_min_fb_pct = 5;
    PHON_CHECK(mock_client.set_smart_anc_config(bad_cfg).error.code == ErrorCode::InvalidArgument);
    bad_cfg = cfg;
    bad_cfg.hum_interval_ms = 10;
    PHON_CHECK(mock_client.set_smart_anc_config(bad_cfg).error.code == ErrorCode::InvalidArgument);
    bad_cfg = cfg;
    bad_cfg.trans_gain_q14 = 25000;
    PHON_CHECK(mock_client.set_smart_anc_config(bad_cfg).error.code == ErrorCode::InvalidArgument);
    bad_cfg = cfg;
    bad_cfg.speak_duck_pct = 95;
    PHON_CHECK(mock_client.set_smart_anc_config(bad_cfg).error.code == ErrorCode::InvalidArgument);
    PHON_CHECK(mock_client.run_fit_calibration({PhonFitCalibAction::CaptureRef, true, 61, 0}).error.code ==
                ErrorCode::InvalidArgument);

    // Async CaptureRef -> GetStatus polling in PhonGattClient::run_fit_calibration
    int async_fit_polls = 0;
    std::shared_ptr<CallbackTransport> async_tp;
    CallbackTransport::Hooks async_hooks;
    async_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    async_hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        if (op == 0x24) {
            const uint8_t action = payload[0];
            uint8_t state = 3u;
            if (action == 1u) {
                state = 1u; // CapturingRef immediately
            } else if (action == 0u) {
                ++async_fit_polls;
                state = (async_fit_polls < 2) ? 1u : 3u; // CapturingRef once, then Ready
            }
            async_tp->deliver_rx(channel, response(seq, 0xA4u, {
                0x00, state, 0x03, 40, 94, 92, 0, 0xFC, 0xFF, 0xFA, 0xFF, 0, 0
            }));
        }
        return Result<void>::success();
    };
    async_tp = std::make_shared<CallbackTransport>(std::move(async_hooks));
    PhonGattClient async_client(async_tp);
    PHON_REQUIRE(async_client.connect("ASYNC_FIT").ok());
    auto async_fit = async_client.run_fit_calibration({PhonFitCalibAction::CaptureRef, true, 40, 0}, 3000);
    PHON_REQUIRE(async_fit.ok());
    PHON_CHECK(async_fit_polls == 2);
    PHON_CHECK(async_fit.value->fit_state == PhonFitState::Ready);

    PhonCapabilities test_caps{};
    test_caps.feature_flags = PhonFeatureFlags::AncFixed | PhonFeatureFlags::ImuGestures |
                              PhonFeatureFlags::SmartSleepP11 | PhonFeatureFlags::FitSealCalib;
    const auto dev_caps = test_caps.to_device_capabilities();
    PHON_CHECK(!dev_caps.supports_spatial_audio && !dev_caps.supports_game_mode &&
                !dev_caps.supports_multipoint && !dev_caps.supports_touch_gestures &&
                !dev_caps.supports_auto_off_timer && !dev_caps.supports_factory_reset);

    // 2. End-to-end SimulatedS40Transport + C API verification
    auto* raw_sim = phon_transport_create_simulated_s40();
    auto* c_client = phon_gatt_client_create(raw_sim);
    PHON_REQUIRE(phon_gatt_connect(c_client, "S40_SMART_ANC_SIM") == PHON_OK);

    phon_capabilities_t c_caps{};
    PHON_REQUIRE(phon_gatt_get_capabilities(c_client, PHON_MODEL_S40, false, 1000, &c_caps, nullptr) == PHON_OK);
    PHON_CHECK((c_caps.feature_flags & PHON_CAP_FEAT_QUIET_ROOM_ANC) != 0);
    PHON_CHECK((c_caps.feature_flags & PHON_CAP_FEAT_TRANSPARENCY_PROFILES) != 0);

    // Initial simulated ANC is Transparency -> Fit CaptureRef requires ANC_ON
    phon_fit_calib_command_t c_fit_cmd{PHON_FIT_ACT_CAPTURE_REF, true, 40, 0};
    phon_fit_calib_result_t c_fit_res{};
    PHON_REQUIRE(phon_gatt_run_fit_calibration(c_client, &c_fit_cmd, &c_fit_res, 1000, nullptr) == PHON_OK);
    PHON_CHECK(c_fit_res.fit_state == PHON_FIT_STATE_ANC_REQUIRED);

    // Switch to Adaptive ANC -> RunCheck before ref gives RefMissing, then CaptureRef -> RunCheck
    PHON_REQUIRE(phon_gatt_set_anc(c_client, 3 /* Adaptive */, 3, true, 1000, nullptr) == PHON_OK);
    c_fit_cmd.action = PHON_FIT_ACT_RUN_CHECK;
    PHON_REQUIRE(phon_gatt_run_fit_calibration(c_client, &c_fit_cmd, &c_fit_res, 1000, nullptr) == PHON_OK);
    PHON_CHECK(c_fit_res.fit_state == PHON_FIT_STATE_REF_MISSING);

    c_fit_cmd.action = PHON_FIT_ACT_CAPTURE_REF;
    PHON_REQUIRE(phon_gatt_run_fit_calibration(c_client, &c_fit_cmd, &c_fit_res, 1000, nullptr) == PHON_OK);
    PHON_CHECK(c_fit_res.fit_state == PHON_FIT_STATE_READY);
    PHON_CHECK((c_fit_res.flags & PHON_FIT_RSP_FLAG_REF_VALID) != 0);

    c_fit_cmd.action = PHON_FIT_ACT_RUN_CHECK;
    PHON_REQUIRE(phon_gatt_run_fit_calibration(c_client, &c_fit_cmd, &c_fit_res, 1000, nullptr) == PHON_OK);
    PHON_CHECK(c_fit_res.fit_state == PHON_FIT_STATE_READY);
    PHON_CHECK(c_fit_res.seal_score_l_pct > 0 && c_fit_res.seal_score_r_pct > 0);
    PHON_CHECK(c_fit_res.applied_comp_r_db_x10 > 0);

    phon_smart_anc_config_t c_cfg{};
    phon_smart_anc_config_defaults(&c_cfg);
    c_cfg.quiet_room_mode = PHON_QUIET_MODE_QUIET_ROOM;
    c_cfg.hum_en = true;
    phon_smart_anc_config_t c_cfg_echo{};
    PHON_REQUIRE(phon_gatt_set_smart_anc_config(c_client, &c_cfg, &c_cfg_echo, 1000, nullptr) == PHON_OK);
    PHON_CHECK(c_cfg_echo.quiet_room_mode == PHON_QUIET_MODE_QUIET_ROOM);

    phon_smart_anc_telemetry_t c_telem{};
    PHON_REQUIRE(phon_gatt_get_smart_anc_telemetry(c_client, &c_telem, 1000, nullptr) == PHON_OK);
    PHON_CHECK((c_telem.state_flags & PHON_SMART_ANC_FLAG_QUIET_ACTIVE) != 0);
    PHON_CHECK((c_telem.state_flags & PHON_SMART_ANC_FLAG_HUM_ACTIVE) != 0);
    PHON_CHECK(c_telem.hum_freq_hz == 120u);

    // Pop async 0x7F event 0x08 emitted by simulator and decode via C API
    bool saw_smart_anc_evt = false;
    phon_event_t evt{};
    while (phon_gatt_pop_event(c_client, &evt)) {
        if (evt.id == PHON_EVT_SMART_ANC_STATE) {
            phon_smart_anc_telemetry_t decoded_evt{};
            PHON_REQUIRE(phon_decode_smart_anc_telemetry(
                evt.payload, evt.payload_len, &decoded_evt) == PHON_OK);
            PHON_CHECK(decoded_evt.dma_frames > 0u);
            saw_smart_anc_evt = true;
        }
    }
    PHON_CHECK(saw_smart_anc_evt);

    phon_gatt_client_destroy(c_client);
    phon_transport_destroy(raw_sim);
}

PHON_TEST(phon_peq_chunking_flush_superseded_and_err_state_retry) {
    // 1. >30-band (45-band) chunked submit_peq_delta_conflated + wire slot resequencing 0..44
    //    + transient ERR_STATE (0x07) single retry + save/revert/reset flush ordering.
    std::mutex mu;
    std::condition_variable cv;
    struct PeqTxRecord {
        uint8_t action = 0;
        uint8_t flags = 0;
        uint8_t solo_mode = 0;
        uint8_t solo_slot = 0;
        uint8_t count = 0;
        std::vector<uint8_t> slots;
    };
    std::vector<PeqTxRecord> peq_tx;
    bool inject_chunk1_err_state = true;
    bool delay_delta_write = false;
    std::array<bool, 64> sim_slots{};
    uint8_t sim_flags = 0;

    std::shared_ptr<CallbackTransport> peq_tp;
    CallbackTransport::Hooks peq_hooks;
    peq_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    peq_hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        if (op == 0x14u && !payload.empty()) {
            const uint8_t action = payload[0];
            if (action == 0x01u) {
                bool should_delay = false;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    should_delay = delay_delta_write;
                }
                if (should_delay) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(45));
                }
                PeqTxRecord rec{};
                rec.action = action;
                rec.flags = payload[1];
                rec.solo_mode = payload[2];
                rec.solo_slot = payload[3];
                rec.count = payload[12];
                for (uint8_t i = 0; i < rec.count; ++i) {
                    const size_t base = 13u + static_cast<size_t>(i) * 16u;
                    rec.slots.push_back(payload[base]);
                }
                bool reject_err_state = false;
                uint8_t active_cnt = 0;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    peq_tx.push_back(rec);
                    if (inject_chunk1_err_state && (rec.flags & PhonPeqStudioFlags::ReplaceAll) == 0u &&
                        rec.count == 15u) {
                        inject_chunk1_err_state = false;
                        reject_err_state = true;
                    } else {
                        if ((rec.flags & PhonPeqStudioFlags::ReplaceAll) != 0u) {
                            sim_slots.fill(false);
                        }
                        for (uint8_t i = 0; i < rec.count; ++i) {
                            const size_t base = 13u + static_cast<size_t>(i) * 16u;
                            if (payload[base] < 64u) {
                                sim_slots[payload[base]] = (payload[base + 2u] != 0u);
                            }
                        }
                        sim_flags = static_cast<uint8_t>(
                            (rec.flags & (PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
                            PhonPeqStudioFlags::Dirty);
                        for (bool en : sim_slots) {
                            if (en) { ++active_cnt; }
                        }
                    }
                }
                if (reject_err_state) {
                    // Status 0x07 = S40_GATT_STATUS_ERR_STATE
                    peq_tp->deliver_rx(channel, response(seq, 0x94u, {0x07u}));
                } else {
                    peq_tp->deliver_rx(channel, response(seq, 0x94u, {
                        0x00u, rec.count, active_cnt, sim_flags, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                    }));
                }
            } else if (action == 0x02u || action == 0x03u || action == 0x04u) {
                uint8_t active_cnt = 0;
                uint8_t out_flags = 0;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    PeqTxRecord rec{};
                    rec.action = action;
                    peq_tx.push_back(rec);
                    if (action == 0x04u) {
                        sim_slots.fill(false);
                    }
                    sim_flags &= static_cast<uint8_t>(~PhonPeqStudioFlags::Dirty);
                    out_flags = sim_flags;
                    for (bool en : sim_slots) {
                        if (en) { ++active_cnt; }
                    }
                }
                peq_tp->deliver_rx(channel, response(seq, 0x94u, {
                    0x00u, 0x00u, active_cnt, out_flags, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                }));
            }
        }
        return Result<void>::success();
    };
    peq_tp = std::make_shared<CallbackTransport>(std::move(peq_hooks));
    PhonGattClient peq_client(peq_tp);
    PHON_REQUIRE(peq_client.connect("PEQ-CHUNK-SIM").ok());

    PhonPeqDeltaRequest req45{};
    req45.flags = static_cast<uint8_t>(
        PhonPeqStudioFlags::ReplaceAll | PhonPeqStudioFlags::ApplyPreamp | PhonPeqStudioFlags::AutoPreamp);
    req45.solo_mode = PhonPeqSoloMode::Isolate;
    req45.solo_slot = 35u;
    req45.preamp_left_db = -3.5f;
    req45.preamp_right_db = -3.5f;
    for (size_t i = 0; i < 45u; ++i) {
        PhonPeqBand b{};
        b.index = 0u; // Intentionally unset to verify 0..44 wire slot normalization
        b.channel_mask = 3u;
        b.enabled = true;
        b.type = PhonFilterType::Peaking;
        b.frequency_hz = 40.0f + static_cast<float>(i) * 200.0f;
        b.q = 1.4f;
        b.gain_db = 1.5f;
        req45.bands.push_back(b);
    }

    peq_client.submit_peq_delta_conflated(req45, 2000u);
    peq_client.flush_pending_mutations(3000u);

    {
        const auto snap = peq_client.snapshot();
        PHON_CHECK(snap.pending_mutations == 0u);
        PHON_CHECK(!snap.last_mutation_rolled_back);
        PHON_CHECK(snap.has_peq_studio_state);
        PHON_CHECK(snap.peq_studio_state.active_band_count == 45u);
        PHON_CHECK(snap.peq_studio_state.solo_mode == PhonPeqSoloMode::Isolate);
        PHON_CHECK(snap.peq_studio_state.solo_slot == 35u);
    }
    {
        std::lock_guard<std::mutex> lk(mu);
        // Chunk 0 (30 bands), Chunk 1 attempt 1 (ERR_STATE 0x07), Chunk 1 retry (15 bands, OK)
        PHON_REQUIRE(peq_tx.size() == 3u);
        PHON_CHECK(peq_tx[0].action == 0x01u);
        PHON_CHECK(peq_tx[0].count == 30u);
        PHON_CHECK((peq_tx[0].flags & PhonPeqStudioFlags::ReplaceAll) != 0u);
        PHON_CHECK(peq_tx[0].slots.front() == 0u && peq_tx[0].slots.back() == 29u);

        PHON_CHECK(peq_tx[1].action == 0x01u);
        PHON_CHECK(peq_tx[1].count == 15u);
        PHON_CHECK((peq_tx[1].flags & PhonPeqStudioFlags::ReplaceAll) == 0u);
        PHON_CHECK(peq_tx[1].slots.front() == 30u && peq_tx[1].slots.back() == 44u);

        PHON_CHECK(peq_tx[2].action == 0x01u);
        PHON_CHECK(peq_tx[2].count == 15u);
        PHON_CHECK((peq_tx[2].flags & PhonPeqStudioFlags::ReplaceAll) == 0u);
        PHON_CHECK(peq_tx[2].slots.front() == 30u && peq_tx[2].slots.back() == 44u);
        peq_tx.clear();
        delay_delta_write = true;
    }

    // 2. save_peq_studio_to_flash / revert_peq_studio / reset_peq_studio_flat MUST flush pending conflated delta first
    PhonPeqDeltaRequest small_req{};
    small_req.flags = PhonPeqStudioFlags::ApplyPreamp;
    small_req.preamp_left_db = -2.0f;
    small_req.preamp_right_db = -2.0f;
    PhonPeqBand sb{};
    sb.index = 2u;
    sb.channel_mask = 3u;
    sb.enabled = true;
    sb.frequency_hz = 500.0f;
    sb.q = 1.0f;
    sb.gain_db = 3.0f;
    small_req.bands.push_back(sb);

    peq_client.submit_peq_delta_conflated(small_req, 2000u);
    auto save_res = peq_client.save_peq_studio_to_flash(3000u);
    PHON_REQUIRE(save_res.ok());
    peq_client.submit_peq_delta_conflated(small_req, 2000u);
    auto rev_res = peq_client.revert_peq_studio(3000u);
    PHON_REQUIRE(rev_res.ok());
    peq_client.submit_peq_delta_conflated(small_req, 2000u);
    auto rst_res = peq_client.reset_peq_studio_flat(3000u);
    PHON_REQUIRE(rst_res.ok());
    {
        std::lock_guard<std::mutex> lk(mu);
        PHON_REQUIRE(peq_tx.size() == 6u);
        PHON_CHECK(peq_tx[0].action == 0x01u);
        PHON_CHECK(peq_tx[1].action == 0x02u); // SAVE strictly after conflated delta
        PHON_CHECK(peq_tx[2].action == 0x01u);
        PHON_CHECK(peq_tx[3].action == 0x03u); // REVERT strictly after conflated delta
        PHON_CHECK(peq_tx[4].action == 0x01u);
        PHON_CHECK(peq_tx[5].action == 0x04u); // RESET strictly after conflated delta
    }

    // 3. Superseded in-flight mutation suppression (both failure rollback & stale success overwrite)
    std::mutex sup_mu;
    std::condition_variable sup_cv;
    bool m1_in_flight = false;
    bool release_m1 = false;
    int anc_call = 0;
    int audio_call = 0;
    bool audio_m1_in_flight = false;
    bool release_audio_m1 = false;

    std::shared_ptr<CallbackTransport> sup_tp;
    CallbackTransport::Hooks sup_hooks;
    sup_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    sup_hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        if (op == 0x01u) {
            // GET_DEVICE_STATE (status + 24B): AudioMode=ClassicLdac (0), Anc=Off (0), Depth=Mild (1), Wind=0
            sup_tp->deliver_rx(channel, response(seq, 0x81u, {
                0x00, 1, 2, 3, 2, 85, 0x64, 0x0F, 0x00,
                0x00, 0x00, 0x80, 0xBB, 0x00, 0x00, 0x00, 0x01,
                0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00
            }));
        } else if (op == 0x02u) {
            int call_idx = 0;
            {
                std::unique_lock<std::mutex> lk(sup_mu);
                call_idx = ++anc_call;
                if (call_idx == 1) {
                    m1_in_flight = true;
                    sup_cv.notify_all();
                    sup_cv.wait_for(lk, std::chrono::seconds(2), [&]() { return release_m1; });
                }
            }
            if (call_idx == 1) {
                // Superseded m1 FAILS with ERR_STATE: must NOT trigger rollback callback!
                sup_tp->deliver_rx(channel, response(seq, 0x82u, {0x07u}));
            } else {
                // Superseding m2 SUCCEEDS
                sup_tp->deliver_rx(channel, response(seq, 0x82u, {0x00u, payload[0], payload[1], payload[2]}));
            }
        } else if (op == 0x03u) {
            int call_idx = 0;
            {
                std::unique_lock<std::mutex> lk(sup_mu);
                call_idx = ++audio_call;
                if (call_idx == 1) {
                    audio_m1_in_flight = true;
                    sup_cv.notify_all();
                    sup_cv.wait_for(lk, std::chrono::seconds(2), [&]() { return release_audio_m1; });
                }
            }
            if (call_idx == 1) {
                // Superseded m1 SUCCEEDS with Auracast: updates confirmed_device_state silently without emitting intermediate snapshot
                sup_tp->deliver_rx(channel, response(seq, 0x83u, {0x00u, payload[0], 0x80u, 0xBBu, 0x00u, 0x00u}));
            } else {
                // Superseding m2 FAILS with ERR_HW_FAIL: rollback restores last confirmed device state (Auracast)!
                sup_tp->deliver_rx(channel, response(seq, 0x83u, {0x08u}));
            }
        }
        return Result<void>::success();
    };
    sup_tp = std::make_shared<CallbackTransport>(std::move(sup_hooks));
    PhonGattClient sup_client(sup_tp);
    PHON_REQUIRE(sup_client.connect("SUP-SIM").ok());
    PHON_REQUIRE(sup_client.get_device_state(1000u).ok());

    std::mutex cb_mu;
    bool saw_anc_rollback = false;
    bool saw_stale_auracast_after_supersede = false;
    bool track_anc = false;
    bool track_audio = false;
    sup_client.set_snapshot_callback([&](const PhonSessionSnapshot& snap) {
        std::lock_guard<std::mutex> lk(cb_mu);
        if (track_anc && (snap.last_mutation_rolled_back || snap.device_state.anc_mode == PhonAncMode::Off)) {
            saw_anc_rollback = true;
        }
        if (track_audio && snap.pending_mutations > 0u && snap.device_state.audio_mode == PhonAudioMode::Auracast) {
            saw_stale_auracast_after_supersede = true;
        }
    });

    // 3a: m1 (On) in flight -> superseded by m2 (Transparency) -> m1 fails -> zero rollback!
    sup_client.set_anc_optimistic(PhonAncMode::On, PhonAncDepth::Deep, false, 2000u);
    {
        std::unique_lock<std::mutex> lk(sup_mu);
        PHON_REQUIRE(sup_cv.wait_for(lk, std::chrono::seconds(2), [&]() { return m1_in_flight; }));
    }
    {
        std::lock_guard<std::mutex> lk(cb_mu);
        track_anc = true;
    }
    sup_client.set_anc_optimistic(PhonAncMode::Transparency, PhonAncDepth::Mild, true, 2000u);
    {
        std::lock_guard<std::mutex> lk(sup_mu);
        release_m1 = true;
    }
    sup_cv.notify_all();
    sup_client.flush_pending_mutations(3000u);
    {
        std::lock_guard<std::mutex> lk(cb_mu);
        track_anc = false;
        PHON_CHECK(!saw_anc_rollback);
    }
    {
        const auto snap = sup_client.snapshot();
        PHON_CHECK(snap.pending_mutations == 0u);
        PHON_CHECK(!snap.last_mutation_rolled_back);
        PHON_CHECK(snap.device_state.anc_mode == PhonAncMode::Transparency);
        PHON_CHECK(snap.device_state.anc_depth == PhonAncDepth::Mild);
        PHON_CHECK(snap.device_state.wind_noise_cancel);
    }

    // 3b: m1 (Auracast) in flight -> superseded by m2 (ClassicAacSbc) -> m1 succeeds, m2 fails ->
    //     m1 must NOT emit intermediate Auracast snapshot while m2 is pending; rollback restores confirmed Auracast!
    sup_client.set_audio_mode_optimistic(PhonAudioMode::Auracast, 2000u);
    {
        std::unique_lock<std::mutex> lk(sup_mu);
        PHON_REQUIRE(sup_cv.wait_for(lk, std::chrono::seconds(2), [&]() { return audio_m1_in_flight; }));
    }
    {
        std::lock_guard<std::mutex> lk(cb_mu);
        track_audio = true;
    }
    sup_client.set_audio_mode_optimistic(PhonAudioMode::ClassicAacSbc, 2000u);
    {
        std::lock_guard<std::mutex> lk(sup_mu);
        release_audio_m1 = true;
    }
    sup_cv.notify_all();
    sup_client.flush_pending_mutations(3000u);
    {
        std::lock_guard<std::mutex> lk(cb_mu);
        track_audio = false;
        PHON_CHECK(!saw_stale_auracast_after_supersede);
    }
    {
        const auto snap = sup_client.snapshot();
        PHON_CHECK(snap.pending_mutations == 0u);
        PHON_CHECK(snap.last_mutation_rolled_back);
        PHON_CHECK(snap.device_state.audio_mode == PhonAudioMode::Auracast);
    }
}

PHON_TEST(phon_convolver_builtin_preset_wire_and_c_api) {
    // 1. C++ PhonGattClient::load_convolver_builtin_preset wire verification
    std::vector<std::pair<uint8_t, std::vector<uint8_t>>> seen_tx;
    std::shared_ptr<CallbackTransport> tp;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        seen_tx.emplace_back(op, std::vector<uint8_t>(payload.begin(), payload.end()));
        if (op == 0x16u && payload.size() == 2u && payload[0] == 0x05u) {
            const uint8_t preset_id = payload[1];
            const uint16_t taps = (preset_id == 1u) ? 384u : 256u;
            // 0x96 response: status(0) + 12B PhonConvolverStatus
            // [enabled=1, channels=2, wet=70, gain=0, loaded_taps:u16, max_taps=1024:u16, sr=48000:u32]
            tp->deliver_rx(channel, response(seq, 0x96u, {
                0x00u, 1u, 2u, 70u, 0x00u,
                static_cast<uint8_t>(taps & 0xFFu), static_cast<uint8_t>((taps >> 8u) & 0xFFu),
                0x00u, 0x04u,
                0x80u, 0xBBu, 0x00u, 0x00u
            }));
        }
        return Result<void>::success();
    };
    tp = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(tp);
    PHON_REQUIRE(client.connect("CONV-PRESET-SIM").ok());

    int cb_hits = 0;
    client.set_snapshot_callback([&](const PhonSessionSnapshot&) { ++cb_hits; });

    for (uint8_t id = 0u; id <= 2u; ++id) {
        auto r = client.load_convolver_builtin_preset(id, 2000u);
        PHON_REQUIRE(r.ok());
        const auto snap = client.snapshot();
        PHON_CHECK(snap.has_convolver_status);
        PHON_CHECK(snap.convolver_status.enabled);
        PHON_CHECK(snap.convolver_status.loaded_taps == ((id == 1u) ? 384u : 256u));
    }
    PHON_CHECK(cb_hits == 3);
    PHON_REQUIRE(seen_tx.size() == 3u);
    for (uint8_t id = 0u; id <= 2u; ++id) {
        PHON_CHECK(seen_tx[id].first == 0x16u);
        PHON_REQUIRE(seen_tx[id].second.size() == 2u);
        PHON_CHECK(seen_tx[id].second[0] == 0x05u);
        PHON_CHECK(seen_tx[id].second[1] == id);
    }

    // Invalid preset_id == 3 rejected locally without sending over BLE
    auto bad = client.load_convolver_builtin_preset(3u, 2000u);
    PHON_CHECK(!bad.ok());
    PHON_CHECK(bad.error.code == ErrorCode::InvalidArgument);
    PHON_CHECK(seen_tx.size() == 3u);

    // 2. C99 FFI phon_gatt_load_convolver_builtin_preset verification
    PHON_CHECK(phon_gatt_load_convolver_builtin_preset(nullptr, 0u, 2000u) == PHON_ERR_INVALID_ARG);

    struct Ctx {
        phon_transport_t* transport = nullptr;
        std::vector<std::vector<uint8_t>> payloads;
    } c_ctx{};

    phon_transport_callbacks_t cbs{};
    cbs.user_data = &c_ctx;
    cbs.connect = [](void*, uint8_t, const char*, const char*) -> int32_t { return PHON_OK; };
    cbs.disconnect = [](void*, uint8_t) {};
    cbs.is_connected = [](void*, uint8_t) -> bool { return true; };
    cbs.write = [](void* ud, uint8_t ch, const uint8_t* data, size_t len) -> int32_t {
        auto* ctx = static_cast<Ctx*>(ud);
        if (len >= 9u && data[4] == 0x16u) {
            ctx->payloads.emplace_back(data + 7u, data + (len - 2u));
            auto rsp = response(data[3], 0x96u, {
                0x00u, 1u, 2u, 65u, 0x00u,
                0x00u, 0x01u, 0x00u, 0x04u,
                0x80u, 0xBBu, 0x00u, 0x00u
            });
            phon_transport_deliver_rx(ctx->transport, ch, rsp.data(), rsp.size());
        }
        return PHON_OK;
    };

    c_ctx.transport = phon_transport_create_callbacks("ConvPresetC99Mock", cbs);
    auto* c_client = phon_gatt_client_create(c_ctx.transport);
    PHON_REQUIRE(phon_gatt_connect(c_client, "C99-CONV-PRESET") == PHON_OK);
    PHON_CHECK(phon_gatt_load_convolver_builtin_preset(c_client, 0u, 2000u) == PHON_OK);
    PHON_CHECK(phon_gatt_load_convolver_builtin_preset(c_client, 1u, 2000u) == PHON_OK);
    PHON_CHECK(phon_gatt_load_convolver_builtin_preset(c_client, 2u, 2000u) == PHON_OK);
    PHON_CHECK(phon_gatt_load_convolver_builtin_preset(c_client, 3u, 2000u) == PHON_ERR_INVALID_ARG);
    PHON_REQUIRE(c_ctx.payloads.size() == 3u);
    PHON_CHECK(c_ctx.payloads[0] == (std::vector<uint8_t>{0x05u, 0x00u}));
    PHON_CHECK(c_ctx.payloads[1] == (std::vector<uint8_t>{0x05u, 0x01u}));
    PHON_CHECK(c_ctx.payloads[2] == (std::vector<uint8_t>{0x05u, 0x02u}));

    phon_gatt_client_destroy(c_client);
    phon_transport_destroy(c_ctx.transport);
}

PHON_TEST(phon_peq_studio_get_bands_chunking_layers_and_legacy_fallback) {
    // 1. Multi-chunk 0x14 ACT_GET_BANDS (35 bands -> 28 + 7) + User/AutoEQ/Emulation layer tags
    std::vector<PhonPeqBand> device_bands;
    std::vector<PhonPeqBand> saved_bands;
    std::vector<uint8_t> seen_en_layer_bytes;
    std::vector<uint8_t> seen_get_bands_starts;
    bool reject_get_bands = false;

    auto append_f32 = [](std::vector<uint8_t>& out, float v) {
        uint32_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        out.push_back(static_cast<uint8_t>(bits & 0xFFu));
        out.push_back(static_cast<uint8_t>((bits >> 8u) & 0xFFu));
        out.push_back(static_cast<uint8_t>((bits >> 16u) & 0xFFu));
        out.push_back(static_cast<uint8_t>((bits >> 24u) & 0xFFu));
    };
    auto read_f32 = [](std::span<const uint8_t> buf, size_t off) -> float {
        uint32_t bits = static_cast<uint32_t>(buf[off]) |
                        (static_cast<uint32_t>(buf[off + 1u]) << 8u) |
                        (static_cast<uint32_t>(buf[off + 2u]) << 16u) |
                        (static_cast<uint32_t>(buf[off + 3u]) << 24u);
        float v = 0.0f;
        std::memcpy(&v, &bits, sizeof(v));
        return v;
    };

    std::shared_ptr<CallbackTransport> tp;
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        const auto payload = req.subspan(7, req.size() - 9u);
        if (op == 0x14u && !payload.empty()) {
            const uint8_t act = payload[0];
            if (act == 0x00u) { // GET_STATE (16B)
                uint8_t active_cnt = 0;
                for (const auto& b : device_bands) {
                    if (b.enabled) { ++active_cnt; }
                }
                std::vector<uint8_t> rsp{0x00u, 0x0Au, 0x00u, 0x00u, active_cnt};
                append_f32(rsp, -2.5f);
                append_f32(rsp, -2.5f);
                rsp.insert(rsp.end(), {0x80u, 0xBBu, 0x00u, 0x00u});
                tp->deliver_rx(channel, response(seq, 0x94u, std::move(rsp)));
            } else if (act == 0x01u) { // LIVE_DELTA_APPLY
                const uint8_t flags = payload[1];
                const uint8_t cnt = payload[12];
                if ((flags & PhonPeqStudioFlags::ReplaceAll) != 0u) {
                    device_bands.clear();
                }
                for (uint8_t i = 0; i < cnt; ++i) {
                    const size_t base = 13u + static_cast<size_t>(i) * 16u;
                    seen_en_layer_bytes.push_back(payload[base + 2u]);
                    PhonPeqBand b{};
                    b.index = payload[base + 0u];
                    b.channel_mask = payload[base + 1u];
                    b.enabled = (payload[base + 2u] & 0x01u) != 0u;
                    const uint8_t ltag = static_cast<uint8_t>((payload[base + 2u] >> 4u) & 0x03u);
                    b.layer = (ltag == 0u) ? 1u : ltag;
                    b.type = static_cast<PhonFilterType>(payload[base + 3u]);
                    b.frequency_hz = read_f32(payload, base + 4u);
                    b.q = read_f32(payload, base + 8u);
                    b.gain_db = read_f32(payload, base + 12u);
                    device_bands.push_back(b);
                }
                uint8_t active_cnt = 0;
                for (const auto& b : device_bands) {
                    if (b.enabled) { ++active_cnt; }
                }
                tp->deliver_rx(channel, response(seq, 0x94u, {
                    0x00u, cnt, active_cnt, 0x0Eu, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                }));
            } else if (act == 0x02u) { // SAVE_TO_FLASH
                saved_bands = device_bands;
                tp->deliver_rx(channel, response(seq, 0x94u, {
                    0x00u, 0x00u, static_cast<uint8_t>(saved_bands.size()), 0x0Au, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                }));
            } else if (act == 0x03u) { // REVERT_SAVED
                device_bands = saved_bands;
                uint8_t active_cnt = 0;
                for (const auto& b : device_bands) {
                    if (b.enabled) { ++active_cnt; }
                }
                tp->deliver_rx(channel, response(seq, 0x94u, {
                    0x00u, 0x00u, active_cnt, 0x0Au, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                }));
            } else if (act == 0x04u) { // RESET_FLAT
                device_bands.clear();
                tp->deliver_rx(channel, response(seq, 0x94u, {
                    0x00u, 0x00u, 0x00u, 0x0Au, 0x00u, 0x80u, 0xBBu, 0x00u, 0x00u
                }));
            } else if (act == 0x05u && payload.size() == 2u) { // GET_BANDS
                const uint8_t start = payload[1];
                seen_get_bands_starts.push_back(start);
                if (reject_get_bands) {
                    tp->deliver_rx(channel, response(seq, 0x94u, {0x06u})); // ERR_INVALID_ARG on legacy fw
                } else {
                    const uint8_t total = static_cast<uint8_t>(device_bands.size());
                    const uint8_t rem = (start < total) ? static_cast<uint8_t>(total - start) : 0u;
                    const uint8_t chunk = std::min<uint8_t>(28u, rem);
                    std::vector<uint8_t> rsp{0x00u, total, start, chunk, 0x00u};
                    for (uint8_t i = 0; i < chunk; ++i) {
                        const auto& b = device_bands[start + i];
                        rsp.push_back(b.index);
                        rsp.push_back(b.channel_mask);
                        // Also test legacy layer==0 on index 0 decoding to User (1)
                        const uint8_t ltag = (start + i == 0u) ? 0u : b.layer;
                        rsp.push_back(static_cast<uint8_t>((b.enabled ? 0x01u : 0x00u) | ((ltag & 0x03u) << 4u)));
                        rsp.push_back(static_cast<uint8_t>(b.type));
                        append_f32(rsp, b.frequency_hz);
                        append_f32(rsp, b.q);
                        append_f32(rsp, b.gain_db);
                    }
                    tp->deliver_rx(channel, response(seq, 0x94u, std::move(rsp)));
                }
            }
        }
        return Result<void>::success();
    };
    tp = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(tp);
    PHON_REQUIRE(client.connect("PEQ-GETBANDS-SIM").ok());

    PhonPeqDeltaRequest req{};
    req.flags = PhonPeqStudioFlags::ReplaceAll | PhonPeqStudioFlags::AutoPreamp;
    for (uint8_t i = 0; i < 35u; ++i) {
        PhonPeqBand b{};
        b.index = i;
        b.channel_mask = static_cast<uint8_t>((i % 3u) + 1u);
        b.enabled = (i != 5u);
        b.layer = static_cast<uint8_t>((i % 3u) + 1u); // 1=User, 2=AutoEQ, 3=Emulation
        b.type = (i == 0u) ? PhonFilterType::LowShelf : PhonFilterType::Peaking;
        b.frequency_hz = 60.0f + static_cast<float>(i) * 250.0f;
        b.q = 1.25f;
        b.gain_db = -3.0f + static_cast<float>(i % 7u);
        req.bands.push_back(b);
    }
    PHON_REQUIRE(client.apply_peq_studio_delta(req, 2000u).ok());
    PHON_REQUIRE(seen_en_layer_bytes.size() == 35u);
    PHON_CHECK(seen_en_layer_bytes[0] == 0x11u); // enabled=1, layer=1 (User)
    PHON_CHECK(seen_en_layer_bytes[1] == 0x21u); // enabled=1, layer=2 (AutoEQ)
    PHON_CHECK(seen_en_layer_bytes[2] == 0x31u); // enabled=1, layer=3 (Emulation)
    PHON_CHECK(seen_en_layer_bytes[5] == 0x30u); // enabled=0, layer=3 (Emulation)

    PHON_REQUIRE(client.save_peq_studio_to_flash(2000u).ok());

    // Fetch via get_peq_studio_state -> auto-fetches 2 chunks (start=0 and start=28)
    auto st = client.get_peq_studio_state(2000u);
    PHON_REQUIRE(st.ok());
    PHON_REQUIRE(seen_get_bands_starts.size() == 2u);
    PHON_CHECK(seen_get_bands_starts[0] == 0u && seen_get_bands_starts[1] == 28u);
    PHON_REQUIRE(st.value->bands.size() == 35u);
    PHON_CHECK(st.value->bands[0].layer == 1u && st.value->bands[0].type == PhonFilterType::LowShelf);
    PHON_CHECK(st.value->bands[1].layer == 2u && st.value->bands[1].channel_mask == 2u);
    PHON_CHECK(st.value->bands[2].layer == 3u && st.value->bands[2].channel_mask == 3u);
    PHON_CHECK(!st.value->bands[5].enabled && st.value->bands[5].layer == 3u);
    PHON_CHECK(st.value->bands[34].index == 34u && st.value->bands[34].layer == 2u);

    // Reset flat clears cached snapshot bands; Revert re-hydrates all 35 saved bands
    PHON_REQUIRE(client.reset_peq_studio_flat(2000u).ok());
    PHON_CHECK(client.snapshot().peq_studio_state.bands.empty());
    PHON_REQUIRE(client.revert_peq_studio(2000u).ok());
    PHON_CHECK(client.snapshot().peq_studio_state.bands.size() == 35u);

    // Legacy firmware fallback: 0x05 rejected -> get_peq_studio_state still succeeds with empty bands
    reject_get_bands = true;
    auto legacy_st = client.get_peq_studio_state(2000u);
    PHON_REQUIRE(legacy_st.ok());
    PHON_CHECK(legacy_st.value->active_band_count == 34u);
    PHON_CHECK(legacy_st.value->bands.empty());
}

PHON_TEST(phon_transient_dropped_write_retries_under_a2dp_load) {
    std::shared_ptr<CallbackTransport> tp;
    std::atomic<int> writes{0};
    CallbackTransport::Hooks hooks;
    hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const int n = ++writes;
        if (n == 1) {
            // Simulate first GATT write/notify dropped during A2DP slot contention
            return Result<void>::success();
        }
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        PHON_CHECK(op == 0x02u);
        tp->deliver_rx(channel, response(seq, 0x82u, {0x00u, req[7], req[8], req[9]}));
        return Result<void>::success();
    };
    tp = std::make_shared<CallbackTransport>(std::move(hooks));
    PhonGattClient client(tp);
    PHON_REQUIRE(client.connect("A2DP-RETRY-SIM").ok());

    auto res = client.set_anc(PhonAncMode::Off, PhonAncDepth::Deep, false, 1200u);
    PHON_REQUIRE(res.ok());
    PHON_CHECK(writes.load() == 2);
}

PHON_TEST(phon_build_info_bank_switch_logs_and_multislot_crash) {
    auto sim = std::make_shared<SimulatedS40Transport>(ModelId::S40);

    // Seed 2 valid crash slots into 0x35 store
    std::array<uint32_t, 16> regs1{};
    regs1[15] = 0x00124000u;
    auto slot0 = encode_crash_slot(kCrashBank1Base, 1234u, regs1, 0x00011111u, 0x00011120u, 0x10u, "wdt reset slot0");
    std::array<uint32_t, 16> regs2{};
    regs2[15] = 0x00125000u;
    auto slot1 = encode_crash_slot(kCrashBank2Base, 5678u, regs2, 0x000FB200u, 0x000FB220u, 0x20u, "assert fail slot1");
    std::vector<uint8_t> two_slots;
    two_slots.insert(two_slots.end(), slot0.begin(), slot0.end());
    two_slots.insert(two_slots.end(), slot1.begin(), slot1.end());
    sim->set_simulated_crash_dump(two_slots);

    PhonGattClient client(sim);
    PHON_REQUIRE(client.connect("PHON-DIAG-SIM").ok());

    auto snap_res = client.hydrate_full_session(3000u);
    PHON_REQUIRE(snap_res.ok());
    PHON_REQUIRE(snap_res.value->has_build_info);
    PHON_CHECK(snap_res.value->build_info.major == 0u);
    PHON_CHECK(snap_res.value->build_info.minor == 2u);
    PHON_CHECK(snap_res.value->build_info.patch == 0u);
    PHON_CHECK(!snap_res.value->build_info.is_release);
    PHON_CHECK(snap_res.value->build_info.active_bank == 1u);
    PHON_CHECK(snap_res.value->build_info.bank1_valid && snap_res.value->build_info.bank2_valid);
    PHON_CHECK(snap_res.value->build_info.bank1_seq == 3u);
    PHON_CHECK(snap_res.value->build_info.bank2_seq == 2u);
    PHON_CHECK(snap_res.value->build_info.version_string == "0.2.0-sim");
    PHON_CHECK(snap_res.value->build_info.model_name == "Haylou S40");

    // 0x37 bank switch updates active_bank and increments seq
    PHON_REQUIRE(client.switch_bank(2u, 2000u).ok());
    auto binfo2 = client.get_build_info(2000u);
    PHON_REQUIRE(binfo2.ok());
    PHON_CHECK(binfo2.value->active_bank == 2u);
    PHON_CHECK(binfo2.value->bank2_seq > 2u);
    PHON_CHECK(client.snapshot().build_info.active_bank == 2u);

    // 0x38 paginated runtime device logs (> 480 bytes -> multi-page fetch)
    auto logs = client.read_device_logs(2000u);
    PHON_REQUIRE(logs.ok());
    PHON_CHECK(logs.value->size() > 480u);
    PHON_CHECK(logs.value->find("Phon-S40 JL708N") != std::string::npos);

    // Multi-slot 0x35 crash dump parsing
    auto all_crashes = client.read_all_crash_dumps(2000u);
    PHON_REQUIRE(all_crashes.ok());
    PHON_REQUIRE(all_crashes.value->size() == 2u);
    PHON_CHECK((*all_crashes.value)[0].slot_index == 0u);
    PHON_CHECK((*all_crashes.value)[0].bank == 1u);
    PHON_CHECK((*all_crashes.value)[0].sp == 0x00124000u);
    PHON_CHECK((*all_crashes.value)[0].crc_valid);
    PHON_CHECK((*all_crashes.value)[0].log_tail == "wdt reset slot0");
    PHON_CHECK((*all_crashes.value)[1].slot_index == 1u);
    PHON_CHECK((*all_crashes.value)[1].bank == 2u);
    PHON_CHECK((*all_crashes.value)[1].sp == 0x00125000u);
    PHON_CHECK((*all_crashes.value)[1].log_tail == "assert fail slot1");
    PHON_CHECK(!(*all_crashes.value)[1].formatted.empty());

    // Tolerate older firmware returning ERR_UNKNOWN_OP on 0x07 during hydrate_full_session()
    std::shared_ptr<CallbackTransport> legacy_tp;
    CallbackTransport::Hooks legacy_hooks;
    legacy_hooks.connect_fn = [](auto, auto, auto) { return Result<void>::success(); };
    legacy_hooks.write_fn = [&](auto channel, std::span<const uint8_t> req) {
        const uint8_t seq = req[3];
        const uint8_t op = req[4];
        if (op == PHON_OP_GET_DEVICE_STATE) {
            std::vector<uint8_t> st(1u + PHON_DEVICE_STATE_WIRE_BYTES, 0u);
            st[0] = PHON_GATT_STATUS_OK;
            st[1] = 1;
            st[4] = 1;  // active_bank = 1
            st[5] = 80; // battery_pct = 80
            st[16] = 1; // anc_depth = 1..3
            legacy_tp->deliver_rx(channel, response(seq, static_cast<uint8_t>(op | 0x80u), st));
        } else if (op == PHON_OP_GET_CAPABILITIES) {
            std::vector<uint8_t> caps(1u + PHON_CAPABILITIES_WIRE_BYTES, 0u);
            caps[0] = PHON_GATT_STATUS_OK;
            caps[1] = 18;
            legacy_tp->deliver_rx(channel, response(seq, static_cast<uint8_t>(op | 0x80u), caps));
        } else if (op == PHON_OP_SWITCH_BANK) {
            // Simulate immediate reboot disconnect on 0x37
            legacy_tp->deliver_state(channel, false, "rebooting");
        } else {
            legacy_tp->deliver_rx(channel, response(seq, static_cast<uint8_t>(op | 0x80u), {PHON_GATT_STATUS_ERR_UNKNOWN_OP}));
        }
        return Result<void>::success();
    };
    legacy_tp = std::make_shared<CallbackTransport>(std::move(legacy_hooks));
    PhonGattClient legacy_client(legacy_tp);
    PHON_REQUIRE(legacy_client.connect("LEGACY-SIM").ok());
    auto legacy_snap = legacy_client.hydrate_full_session(2000u);
    PHON_REQUIRE(legacy_snap.ok());
    PHON_CHECK(!legacy_snap.value->has_build_info);
    PHON_CHECK(legacy_client.switch_bank(2u, 2000u).ok());

    // C API bindings for 0x07, 0x37, 0x38, multi-slot 0x35, and action constants
    PHON_CHECK(PHON_ACTION_NONE == 0xFF);
    PHON_CHECK(PHON_ACTION_VOICE_ASSISTANT == 0x00);
    PHON_CHECK(PHON_ACTION_PREV_TRACK == 0x02);
    PHON_CHECK(PHON_ACTION_NEXT_TRACK == 0x03);
    PHON_CHECK(PHON_ACTION_CYCLE_ANC == 0x06);
    PHON_CHECK(PHON_ACTION_TOGGLE_GAME_MODE == 0x07);

    auto* c_sim = phon_transport_create_simulated_s40();
    phon_simulated_set_crash_dump(c_sim, two_slots.data(), two_slots.size());
    auto* c_client = phon_gatt_client_create(c_sim);
    PHON_REQUIRE(phon_gatt_connect(c_client, "C-DIAG-SIM") == PHON_OK);

    phon_session_snapshot_t c_snap{};
    PHON_REQUIRE(phon_gatt_hydrate_full_session(c_client, 2000u, &c_snap, nullptr) == PHON_OK);
    PHON_REQUIRE(c_snap.has_build_info);
    PHON_CHECK(std::string(c_snap.build_info.version_string) == "0.2.0-sim");

    PHON_REQUIRE(phon_gatt_switch_bank(c_client, 2u, 2000u, nullptr) == PHON_OK);
    phon_build_info_t c_binfo{};
    PHON_REQUIRE(phon_gatt_get_build_info(c_client, &c_binfo, 2000u, nullptr) == PHON_OK);
    PHON_CHECK(c_binfo.active_bank == 2u);

    char log_buf[1024]{};
    size_t log_len = 0;
    PHON_REQUIRE(phon_gatt_read_device_logs(c_client, log_buf, sizeof(log_buf), &log_len, 2000u, nullptr) == PHON_OK);
    PHON_CHECK(log_len > 480u);
    PHON_CHECK(std::string(log_buf).find("Phon-S40 JL708N") != std::string::npos);

    phon_crash_slot_t c_slots[4]{};
    size_t slot_count = 0;
    PHON_REQUIRE(phon_gatt_read_all_crash_dumps(c_client, c_slots, 4u, &slot_count, 2000u, nullptr) == PHON_OK);
    PHON_REQUIRE(slot_count == 2u);
    PHON_CHECK(c_slots[1].slot_index == 1u);
    PHON_CHECK(c_slots[1].bank == 2u);
    PHON_CHECK(std::string(c_slots[1].log_tail) == "assert fail slot1");

    phon_gatt_client_destroy(c_client);
    phon_transport_destroy(c_sim);

    // Generic Phon board hydration preserves ModelId::Generic (does not label as Haylou S40)
    auto gen_sim = std::make_shared<SimulatedPhonTransport>(ModelId::Generic);
    PhonGattClient gen_client(gen_sim);
    PHON_REQUIRE(gen_client.connect("PHON_GENERIC_SIM").ok());
    auto gen_snap = gen_client.hydrate_full_session(2000u);
    PHON_REQUIRE(gen_snap.ok());
    PHON_REQUIRE(gen_snap.value->has_build_info);
    PHON_CHECK(gen_snap.value->build_info.model_name == "Phon");
    auto gen_caps = gen_client.cached_capabilities("PHON_GENERIC_SIM");
    PHON_REQUIRE(gen_caps.has_value());
    PHON_CHECK(gen_caps->model_id == static_cast<uint16_t>(ModelId::Generic));
}
