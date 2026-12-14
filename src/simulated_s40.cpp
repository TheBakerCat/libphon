/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/transport.hpp"
#include "phon/device_registry.hpp"
#include "phon/phon_gatt.hpp"
#include "phon/protocol.hpp"
#include "phon/rcsp_ota.hpp"
#include "phon/ufw.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <mutex>

namespace phon {

struct SimulatedS40Transport::Impl {
    mutable std::mutex mutex;
    TransportRxCallback rx_cb;
    TransportStateCallback state_cb;

    ModelId model = ModelId::S40;
    DeviceProfile profile{};
    bool connected[5] = {false, false, false, false, false};
    bool require_spp_priming = false;
    bool stale_spp_flag = false;
    bool simulate_phon_caps_unknown_op = false;

    DeviceState hw{};
    uint8_t last_rx_seq = 0;
    OpenHaylouStreamFramer control_framer;
    rcsp::StreamParser rcsp_parser;

    bool rcsp_authenticated = false;
    std::array<uint8_t, 6> sim_mac = {0x00, 0x00, 0x00, 0x00, 0x00, 0x42};
    std::array<uint8_t, 16> server_rand = {
        0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18,
        0x29, 0x3A, 0x4B, 0x5C, 0x6D, 0x7E, 0x8F, 0x90
    };
    std::vector<uint8_t> ota_received_buf;
    uint32_t ota_pull_offset = 0;
    uint32_t ota_total_target = 0;
    uint8_t ota_dev_seq = 1;

    // Phon GATT state
    uint8_t phon_active_bank = 1;
    uint16_t phon_bank1_seq = 3;
    uint16_t phon_bank2_seq = 2;
    std::string phon_device_logs =
        "[00:00:00.012] I/boot: Phon-S40 JL708N dual-bank loader active_bank=1 seq=3\n"
        "[00:00:00.085] I/audio: 48kHz DSP pipeline online (PEQ=64, convolver=1024taps)\n"
        "[00:00:00.214] I/anc: FF/FB hybrid ANC calibrated, quiet_room=auto, wind=auto\n"
        "[00:00:01.040] I/bt: Classic A2DP LDAC 96kHz + LE Audio PACS/ASCS/BASS registered\n"
        "[00:00:01.490] I/ble: Phon GATT v1 service online, ATT MTU=517, DLE=251/2120us\n"
        "[00:00:02.310] I/imu: QMI8658 6-axis IMU active, P11 smart sleep armed\n"
        "[00:00:04.105] I/power: VBAT=3980mV (85%), VBUS=0, charger=idle\n"
        "[00:00:08.640] I/mp: Multipoint policy=call_priority, connected_hosts=2\n"
        "[00:00:12.005] I/kv: CRC32 2-sector KV store healthy (wear_seq=42, 0 errors)\n"
        "[00:00:15.220] I/sync: Runtime telemetry stream nominal; zero dropped DMA frames\n";
    uint16_t phon_battery_mv = 3980;
    uint8_t phon_charging_flags = 0;
    PhonAudioMode phon_audio_mode = PhonAudioMode::ClassicLdac;
    uint8_t phon_active_codec = 3; // LDAC
    uint32_t phon_sample_rate_hz = 96000;
    uint8_t phon_sleep_tier = 0;
    uint8_t phon_imu_status = 0xF3; // IMU online + INT wired + 0x0F gestures mask
    uint8_t phon_auracast_state = 0;
    uint32_t phon_auracast_bid = 0;
    std::array<uint8_t, 16> phon_auracast_bcode{};
    PhonCueConfig phon_cues{true, 60, 0x0000FFFFu};
    PhonSleepGestureConfig phon_sleep_cfg{60, 1800, 62, 0x0F};
    std::array<uint8_t, 16> phon_peripheral_wire{
        60, 0, 0x08, 0x07, 62, 0x0F, 0x0F, 35, 70, 0, 0, 0x03, 0x0F, 0, 0, 0
    };
    uint8_t phon_peq_studio_flags = 0;
    uint8_t phon_peq_solo_mode = 0;
    uint8_t phon_peq_solo_slot = 0;
    float phon_peq_preamp_l = 0.0f;
    float phon_peq_preamp_r = 0.0f;
    std::array<bool, 64> phon_saved_peq_l{};
    std::array<bool, 64> phon_saved_peq_r{};
    float phon_saved_preamp_l = 0.0f;
    float phon_saved_preamp_r = 0.0f;
    std::array<uint8_t, 20> phon_psycho_wire{
        0x30, 80, 70, 0, 0xBC, 0x02, 45, 100, 25, 70, 50, 80, 35, 10, 50, 0, 0, 0, 0, 0
    };
    PhonConvolverStatus phon_convolver{};
    std::vector<uint8_t> phon_conv_staging;
    uint8_t phon_conv_pending_ch = 2;
    uint16_t phon_conv_pending_taps = 0;
    uint32_t phon_conv_pending_sr = 48000;
    uint16_t phon_conv_expected_bytes = 0;

    // Wave 3 Ecosystem simulator state (Zero-PII synthetic MACs)
    PhonMultipointState phon_mp_state{
        true,
        PhonMultipointPolicy::CallPriority,
        0u,
        {
            PhonMultipointHost{{0x02, 0x00, 0x00, 0x00, 0x00, 0x01},
                                 PhonMultipointHostFlags::Connected | PhonMultipointHostFlags::A2dpStreaming |
                                     PhonMultipointHostFlags::ActiveAudioSource | PhonMultipointHostFlags::PairedSlot,
                                 -52, "Studio Laptop"},
            PhonMultipointHost{{0x02, 0x00, 0x00, 0x00, 0x00, 0x02},
                                 PhonMultipointHostFlags::Connected | PhonMultipointHostFlags::PairedSlot,
                                 -61, "Mobile Phone"},
        },
    };
    PhonPairingProtoConfig phon_pairing_cfg{};
    PhonFindMyState phon_find_my{};
    PhonSmartAncConfig phon_smart_anc_cfg{};
    bool phon_fit_ref_valid = false;
    bool phon_fit_comp_enabled = true;
    uint8_t phon_fit_max_boost_db_x10 = 40;
    PhonFitState phon_fit_state = PhonFitState::Idle;
    uint8_t phon_fit_seal_l_pct = 0;
    uint8_t phon_fit_seal_r_pct = 0;
    int16_t phon_fit_leak_l_db_x10 = 0;
    int16_t phon_fit_leak_r_db_x10 = 0;
    uint8_t phon_fit_comp_l_db_x10 = 0;
    uint8_t phon_fit_comp_r_db_x10 = 0;
    uint32_t phon_smart_anc_dma_frames = 0;
    std::array<bool, 64> phon_peq_left_enabled{};
    std::array<bool, 64> phon_peq_right_enabled{};
    std::array<bool, 64> phon_peq_band_used{};
    std::array<PhonPeqBand, 64> phon_peq_bands{};
    std::array<bool, 64> phon_saved_peq_band_used{};
    std::array<PhonPeqBand, 64> phon_saved_peq_bands{};
    bool phon_driver_comp_enabled = true;
    uint8_t phon_evt_seq = 1;

    // Phon OTA state
    bool phon_ota_prepare_pending = false;
    bool phon_ota_active = false;
    bool phon_ota_finalize_pending = false;
    bool phon_ota_ready_to_finalize = false;
    uint32_t phon_ota_expected_size = 0;
    uint16_t phon_ota_expected_crc = 0;
    std::array<uint8_t, 32> phon_ota_expected_sha256{};
    std::vector<uint8_t> phon_ota_buf;
    uint32_t phon_ota_window_accum = 0;
    std::vector<uint8_t> phon_crash_dump;

    explicit Impl(ModelId target_model)
        : model(target_model) {
        if (const auto* found = DeviceRegistry::find_by_model(target_model)) {
            profile = *found;
        } else if (target_model == ModelId::Generic) {
            if (const auto* s40 = DeviceRegistry::find_by_model(ModelId::S40)) {
                profile = *s40;
            }
            profile.model_id = ModelId::Generic;
            profile.pid = 0;
            profile.ble_pid = 0;
            profile.enum_name = "GENERIC";
            profile.display_name = "Phon";
            profile.project_name = "PHON";
            profile.phon_board_slug = "generic";
            model = ModelId::Generic;
        } else if (const auto* s40 = DeviceRegistry::find_by_model(ModelId::S40)) {
            profile = *s40;
            model = ModelId::S40;
        }
        init_from_profile();
    }

    void init_from_profile() {
        reset_to_factory_defaults();
        hw.pid = profile.pid;
        hw.bluetooth_name = profile.display_name;
        hw.hardware_version = "1.0";
        hw.firmware_version = "1.0.3.0";
        hw.comm_protocol_version = 0;

        if (profile.capabilities.supports_tws_battery) {
            hw.battery.single_percent = std::nullopt;
            hw.battery.left_percent = 88;
            hw.battery.right_percent = 84;
            hw.battery.case_percent = 92;
        } else {
            hw.battery.single_percent = 85;
            hw.battery.left_percent = 85;
            hw.battery.right_percent = 85;
            hw.battery.case_percent = 95;
        }

        hw.anc_mode = profile.capabilities.supports_transparency
            ? AncMode::Transparency
            : (profile.capabilities.supports_anc ? AncMode::AncOn : AncMode::Off);
        hw.anc_depth = AncDepthLevel::High;
        hw.wind_noise_reduction = profile.capabilities.supports_wind_noise_reduction;
        hw.ldac_enabled = profile.capabilities.supports_ldac;
        hw.multipoint_enabled = false;
        hw.spatial_mode = SpatialAudioMode::Off;
        hw.spatial_scene = SpatialAudioScene::Music;
        hw.wear_detection_enabled = profile.capabilities.supports_wear_detection;
        hw.wearing_active = true;
        hw.auto_off_minutes = profile.capabilities.supports_auto_off_timer ? 30 : 0;

        hw.gestures = {
            {false, TouchGestureTrigger::DoubleTap, TouchGestureAction::PlayPause},
            {true, TouchGestureTrigger::DoubleTap, TouchGestureAction::NextTrack},
            {false, TouchGestureTrigger::LongPress,
             profile.capabilities.supports_anc ? TouchGestureAction::CycleAncMode : TouchGestureAction::VoiceAssistant},
            {true, TouchGestureTrigger::TripleTap, TouchGestureAction::ToggleGameMode},
        };
        hw.connected_peers = {
            ConnectedPeer{std::string(kRedactedMacPlaceholder), {0x00, 0x00, 0x00, 0x00, 0x00, 0x01}, "Primary Host"},
        };
    }

    void reset_to_factory_defaults() {
        hw.bluetooth_name = (profile.model_id == ModelId::S40) ? "HAYLOU S40" : profile.display_name;
        hw.ldac_enabled = false;
        hw.multipoint_enabled = false;
        hw.eq_preset = EqPreset::Default;
        hw.sound_market_preset = SoundMarketPreset::None;
        hw.custom_eq = CustomEqConfig::neutral_s40();
        hw.anc_mode = profile.capabilities.supports_anc ? AncMode::AncOn : AncMode::Off;
        hw.anc_depth = AncDepthLevel::High;
        hw.wind_noise_reduction = false;
        hw.game_mode_enabled = false;
        hw.spatial_mode = SpatialAudioMode::Off;
        hw.spatial_scene = SpatialAudioScene::Music;
        hw.find_my_ringing_left = false;
        hw.find_my_ringing_right = false;
        hw.auto_off_minutes = 0;
        hw.touch_sleep_mode_enabled = false;
    }

    uint8_t map_eq_preset_to_vm_idx(EqPreset p) const noexcept {
        switch (p) {
            case EqPreset::Default: return 0;
            case EqPreset::Subwoofer: return 1;
            case EqPreset::Rock: return 2;
            case EqPreset::Soft: return 3;
            case EqPreset::Classical: return 4;
            case EqPreset::Custom: return 5;
            default: return static_cast<uint8_t>(p);
        }
    }

    std::vector<uint8_t> handle_control_frame(const OpenHaylouFrame& req, std::vector<std::vector<uint8_t>>& extra_events) {
        last_rx_seq = req.sequence;
        const uint8_t op = req.opcode;
        const auto& p = req.payload;

        if (op == wire::QueryCmdE1) {
            static constexpr std::array<uint8_t, 7> kE1 = {0x00, 0x00, 0x01, 0x00, 0x02, 0x10, 0x10};
            return encode_response_frame(wire::QueryCmdE1, 0x00, req.sequence, kE1);
        }

        if (op == wire::FactoryReset || op == wire::FactoryResetAlias) {
            reset_to_factory_defaults();
            return encode_response_frame(op, 0x00, req.sequence, {});
        }

        if (op == wire::GetDeviceInfo) {
            if (p.size() < 4u) {
                return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
            }
            const uint32_t mask = (static_cast<uint32_t>(p[0]) << 24u) |
                                  (static_cast<uint32_t>(p[1]) << 16u) |
                                  (static_cast<uint32_t>(p[2]) << 8u) |
                                  static_cast<uint32_t>(p[3]);
            std::vector<uint8_t> out;
            if ((mask & wire::AttrMaskName) != 0) {
                out.push_back(static_cast<uint8_t>(1u + hw.bluetooth_name.size()));
                out.push_back(wire::InfoOrdName);
                out.insert(out.end(), hw.bluetooth_name.begin(), hw.bluetooth_name.end());
            }
            if ((mask & wire::AttrMaskVersion) != 0) {
                const std::array<uint8_t, 8> ver = {0x07, 0x01, 0x10, 0x10, 0x30, 0x00, 0x00, 0x00};
                out.insert(out.end(), ver.begin(), ver.end());
            }
            if ((mask & wire::AttrMaskSingleBattery) != 0 && profile.capabilities.supports_single_battery) {
                out.push_back(0x02u);
                out.push_back(wire::InfoOrdSingleBattery);
                out.push_back(hw.battery.single_percent.value_or(85u));
            }
            if ((mask & wire::AttrMaskCommProtocolVer) != 0) {
                const std::array<uint8_t, 6> pv = {0x05, 0x03, 0x00, 0x00, 0x00, 0x00};
                out.insert(out.end(), pv.begin(), pv.end());
            }
            if ((mask & wire::AttrMaskMultiBattery) != 0) {
                out.push_back(0x04u);
                out.push_back(wire::InfoOrdMultiBattery);
                out.push_back(hw.battery.left_percent.value_or(88u));
                out.push_back(hw.battery.right_percent.value_or(84u));
                out.push_back(hw.battery.case_percent.value_or(92u));
            }
            return encode_response_frame(op, 0x00, req.sequence, out);
        }

        if (op == wire::GetRunInfo) {
            if (p.size() < 4u) {
                return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
            }
            const uint32_t mask = (static_cast<uint32_t>(p[0]) << 24u) |
                                  (static_cast<uint32_t>(p[1]) << 16u) |
                                  (static_cast<uint32_t>(p[2]) << 8u) |
                                  static_cast<uint32_t>(p[3]);
            std::vector<uint8_t> out;
            auto append_u8 = [&](uint8_t ord, uint8_t val) {
                out.push_back(0x02u);
                out.push_back(ord);
                out.push_back(val);
            };
            if ((mask & wire::RunMaskLocalMac) != 0) {
                out.push_back(0x07u);
                out.push_back(wire::RunOrdLocalMac);
                out.insert(out.end(), sim_mac.begin(), sim_mac.end());
            }
            if ((mask & wire::RunMaskConnectedPeers) != 0) {
                std::vector<uint8_t> peers_blob;
                const uint8_t cnt = static_cast<uint8_t>(std::min<size_t>(hw.connected_peers.size(), 2u));
                peers_blob.push_back(cnt);
                for (size_t i = 0; i < cnt; ++i) {
                    const auto& peer = hw.connected_peers[i];
                    peers_blob.insert(peers_blob.end(), peer.raw_mac.begin(), peer.raw_mac.end());
                    const uint8_t nlen = static_cast<uint8_t>(std::min<size_t>(peer.name.size(), 32u));
                    peers_blob.push_back(nlen);
                    peers_blob.insert(peers_blob.end(), peer.name.begin(), peer.name.begin() + nlen);
                }
                out.push_back(static_cast<uint8_t>(1u + peers_blob.size()));
                out.push_back(wire::RunOrdConnectedPeers);
                out.insert(out.end(), peers_blob.begin(), peers_blob.end());
            }
            if ((mask & wire::RunMaskAncMode) != 0) {
                append_u8(wire::RunOrdAncMode, static_cast<uint8_t>(hw.anc_mode));
            }
            if ((mask & wire::RunMaskGameMode) != 0) {
                append_u8(wire::RunOrdGameMode, hw.game_mode_enabled ? 1u : 0u);
            }
            if ((mask & wire::RunMaskEqPreset) != 0) {
                append_u8(wire::RunOrdEqPreset, map_eq_preset_to_vm_idx(hw.eq_preset));
            }
            if ((mask & wire::RunMaskLdac) != 0) {
                append_u8(wire::RunOrdLdac, hw.ldac_enabled ? 1u : 0u);
            }
            if ((mask & wire::RunMaskMultipoint) != 0) {
                append_u8(wire::RunOrdMultipoint, hw.multipoint_enabled ? 1u : 0u);
            }
            if ((mask & wire::RunMaskSpatialMode) != 0) {
                append_u8(wire::RunOrdSpatialMode, static_cast<uint8_t>(hw.spatial_mode));
            }
            if ((mask & wire::RunMaskSpatialScene) != 0) {
                append_u8(wire::RunOrdSpatialScene, static_cast<uint8_t>(hw.spatial_scene));
            }
            if ((mask & wire::RunMaskWindNoise) != 0) {
                append_u8(wire::RunOrdWindNoise, hw.wind_noise_reduction ? 1u : 0u);
            }
            if ((mask & wire::RunMaskWearStatus) != 0) {
                append_u8(wire::RunOrdWearStatus, hw.wearing_active ? 1u : 0u);
            }
            return encode_response_frame(op, 0x00, req.sequence, out);
        }

        if (op == wire::SetDeviceInfo) {
            size_t pos = 0;
            while (pos + 3u <= p.size()) {
                const uint8_t rlen = p[pos];
                if (rlen < 2u || pos + 1u + rlen > p.size()) {
                    return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
                }
                const uint8_t attr = p[pos + 1];
                const uint8_t val = p[pos + 2];
                const uint8_t ev_seq = static_cast<uint8_t>(req.sequence + 1u);

                switch (attr) {
                    case 0x01:
                    case 0x03:
                        break;
                    case wire::SetAttrLegacyEq:
                        hw.eq_preset = static_cast<EqPreset>(val);
                        break;
                    case wire::SetAttrAncMode:
                        hw.anc_mode = static_cast<AncMode>(val);
                        break;
                    case wire::SetAttrGameMode:
                        hw.game_mode_enabled = (val != 0);
                        if (hw.game_mode_enabled && hw.spatial_mode != SpatialAudioMode::Off) {
                            hw.spatial_mode = SpatialAudioMode::Off;
                            extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdSpatialMode, 0x02u));
                        }
                        break;
                    case wire::SetAttrLdac:
                        hw.ldac_enabled = (val != 0);
                        if (hw.ldac_enabled) {
                            hw.game_mode_enabled = false;
                            hw.multipoint_enabled = false;
                            hw.spatial_mode = SpatialAudioMode::Off;
                            if (hw.connected_peers.size() > 1u) {
                                hw.connected_peers.resize(1u);
                            }
                            extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdGameMode, 0x00u));
                            extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdMultipoint, 0x00u));
                            extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdSpatialMode, 0x02u));
                        }
                        break;
                    case wire::SetAttrMultipoint:
                        hw.multipoint_enabled = (val != 0);
                        if (hw.multipoint_enabled) {
                            if (hw.ldac_enabled) {
                                hw.ldac_enabled = false;
                                extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdLdac, 0x00u));
                            }
                            if (hw.connected_peers.size() < 2u) {
                                hw.connected_peers.push_back(ConnectedPeer{
                                    std::string(kRedactedMacPlaceholder),
                                    {0x00, 0x00, 0x00, 0x00, 0x00, 0x02},
                                    "Secondary Device"});
                            }
                        } else if (hw.connected_peers.size() > 1u) {
                            hw.connected_peers.resize(1u);
                        }
                        break;
                    case wire::SetAttrSpatialMode:
                    case wire::SetAttrSpatialModeAlt:
                        hw.spatial_mode = static_cast<SpatialAudioMode>(val);
                        if (hw.spatial_mode != SpatialAudioMode::Off) {
                            hw.game_mode_enabled = false;
                            hw.multipoint_enabled = false;
                            if (hw.ldac_enabled) {
                                hw.ldac_enabled = false;
                                extra_events.push_back(encode_unsolicited_event(ev_seq, wire::EventOrdLdac, 0x00u));
                            }
                        }
                        break;
                    case wire::SetAttrSpatialScene:
                    case wire::SetAttrSpatialSceneAlt:
                        hw.spatial_scene = static_cast<SpatialAudioScene>(val);
                        break;
                    case wire::SetAttrWindNoise:
                    case wire::SetAttrWindNoiseAlt:
                        hw.wind_noise_reduction = (val != 0);
                        break;
                    default:
                        return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ResponseDataOverLimit), req.sequence, {});
                }
                pos += 1u + rlen;
            }
            return encode_response_frame(op, 0x00, req.sequence, {});
        }

        if (op == wire::ReadDeviceConfig) {
            std::vector<uint8_t> out;
            for (size_t pos = 0; pos + 2u <= p.size(); pos += 2u) {
                const uint16_t cfg = static_cast<uint16_t>((static_cast<uint16_t>(p[pos]) << 8u) | p[pos + 1]);
                switch (cfg) {
                    case wire::ConfigEqMode: {
                        const uint8_t mm = static_cast<uint8_t>(hw.eq_preset);
                        const std::array<uint8_t, 5> rec = {0x04, 0x00, 0x07, mm, mm};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigBluetoothName: {
                        out.push_back(static_cast<uint8_t>(2u + hw.bluetooth_name.size()));
                        out.push_back(0x00u);
                        out.push_back(0x08u);
                        out.insert(out.end(), hw.bluetooth_name.begin(), hw.bluetooth_name.end());
                        break;
                    }
                    case wire::ConfigAncDepthLevel: {
                        const std::array<uint8_t, 5> rec = {
                            0x04, 0x00, 0x0B, 0x01, static_cast<uint8_t>(hw.anc_depth)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigMultipoint: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, 0x00, 0x10, static_cast<uint8_t>(hw.multipoint_enabled ? 1 : 0)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigLdac: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, 0x00, 0x12, static_cast<uint8_t>(hw.ldac_enabled ? 1 : 0)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigWindNoise: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, 0x00, 0x13, static_cast<uint8_t>(hw.wind_noise_reduction ? 1 : 0)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigWearDetection: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, 0x00, 0x03, static_cast<uint8_t>(hw.wear_detection_enabled ? 1 : 0)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigAutoOffTimer: {
                        const std::array<uint8_t, 5> rec = {
                            0x04, 0x00, 0x04,
                            static_cast<uint8_t>((hw.auto_off_minutes >> 8u) & 0xFFu),
                            static_cast<uint8_t>(hw.auto_off_minutes & 0xFFu)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    case wire::ConfigTouchGestureTable: {
                        std::vector<uint8_t> tuples;
                        for (uint8_t t = 0; t <= static_cast<uint8_t>(TouchGestureTrigger::LongPress); ++t) {
                            const auto trig = static_cast<TouchGestureTrigger>(t);
                            bool found = false;
                            TouchGestureAction left = TouchGestureAction::None;
                            TouchGestureAction right = TouchGestureAction::None;
                            for (const auto& g : hw.gestures) {
                                if (g.trigger == trig) {
                                    found = true;
                                    if (g.right_side) {
                                        right = g.action;
                                    } else {
                                        left = g.action;
                                    }
                                }
                            }
                            if (found) {
                                tuples.push_back(t);
                                tuples.push_back(static_cast<uint8_t>(left));
                                tuples.push_back(static_cast<uint8_t>(right));
                            }
                        }
                        if (!tuples.empty()) {
                            out.push_back(static_cast<uint8_t>(2u + tuples.size()));
                            out.push_back(0x00u);
                            out.push_back(0x02u);
                            out.insert(out.end(), tuples.begin(), tuples.end());
                        }
                        break;
                    }
                    case wire::ConfigDeviceSleepMode: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, 0x00, 0x0F, static_cast<uint8_t>(hw.touch_sleep_mode_enabled ? 1 : 0)};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                    default: {
                        const std::array<uint8_t, 4> rec = {
                            0x03, static_cast<uint8_t>((cfg >> 8u) & 0xFFu), static_cast<uint8_t>(cfg & 0xFFu), 0xFFu};
                        out.insert(out.end(), rec.begin(), rec.end());
                        break;
                    }
                }
            }
            return encode_response_frame(op, 0x00, req.sequence, out);
        }

        if (op == wire::WriteDeviceConfig) {
            size_t pos = 0;
            while (pos + 3u <= p.size()) {
                const uint8_t rlen = p[pos];
                if (rlen < 2u || pos + 1u + rlen > p.size()) {
                    return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
                }
                const uint16_t cfg = static_cast<uint16_t>(
                    (static_cast<uint16_t>(p[pos + 1]) << 8u) | p[pos + 2]);
                const std::span<const uint8_t> val(p.data() + pos + 3, rlen - 2u);
                switch (cfg) {
                    case wire::ConfigAutoOffTimer:
                        if (val.size() >= 2u) {
                            hw.auto_off_minutes = static_cast<uint16_t>(
                                (static_cast<uint16_t>(val[0]) << 8u) | val[1]);
                        } else if (val.size() == 1u) {
                            hw.auto_off_minutes = val[0];
                        }
                        break;
                    case wire::ConfigWearDetection:
                        if (!val.empty()) {
                            hw.wear_detection_enabled = (val[0] != 0);
                        }
                        break;
                    case wire::ConfigTouchGestureTable:
                        if (val.size() < 3u || (val.size() % 3u) != 0u) {
                            return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
                        }
                        for (size_t i = 0; i < val.size(); i += 3u) {
                            const auto trig = static_cast<TouchGestureTrigger>(val[i]);
                            auto upsert = [&](bool right, TouchGestureAction act) {
                                auto it = std::find_if(hw.gestures.begin(), hw.gestures.end(), [&](const auto& g) {
                                    return g.right_side == right && g.trigger == trig;
                                });
                                if (it != hw.gestures.end()) {
                                    it->action = act;
                                } else {
                                    hw.gestures.push_back(TouchGestureMapping{right, trig, act});
                                }
                            };
                            upsert(false, static_cast<TouchGestureAction>(val[i + 1u]));
                            upsert(true, static_cast<TouchGestureAction>(val[i + 2u]));
                        }
                        break;
                    case wire::ConfigDeviceSleepMode:
                        if (val.empty()) {
                            return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
                        }
                        hw.touch_sleep_mode_enabled = (val[0] != 0);
                        break;
                    case wire::ConfigEqMode:
                        if (!val.empty()) {
                            hw.eq_preset = static_cast<EqPreset>(val[0]);
                            hw.sound_market_preset = SoundMarketPreset::None;
                        }
                        break;
                    case wire::ConfigBluetoothName: {
                        const size_t nlen = std::min<size_t>(val.size(), 31u);
                        hw.bluetooth_name.assign(reinterpret_cast<const char*>(val.data()), nlen);
                        break;
                    }
                    case wire::ConfigFindHeadset:
                        if (!val.empty()) {
                            const bool ring = (val[0] != 0);
                            hw.find_my_ringing_left = ring;
                            hw.find_my_ringing_right = ring;
                        }
                        break;
                    case wire::ConfigAncDepthLevel:
                        if (val.size() >= 2u) {
                            hw.anc_depth = static_cast<AncDepthLevel>(val[1]);
                        } else if (val.size() == 1u) {
                            hw.anc_depth = static_cast<AncDepthLevel>(val[0]);
                        }
                        break;
                    case wire::ConfigMultipoint:
                    case wire::ConfigLdac:
                    case wire::ConfigWindNoise:
                        break;
                    default:
                        return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ResponseDataOverLimit), req.sequence, {});
                }
                pos += 1u + rlen;
            }
            return encode_response_frame(op, 0x00, req.sequence, {});
        }

        if (op == wire::SendFile || op == wire::SendFileAlias) {
            if (p.size() < 3u) {
                return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
            }
            const uint16_t n_be16 = static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8u) | p[1]);
            if (p.size() < 3u + n_be16) {
                return encode_response_frame(op, static_cast<uint8_t>(DeviceStatus::ParameterError), req.sequence, {});
            }
            if (n_be16 == 219u) {
                hw.eq_preset = EqPreset::Custom;
                hw.sound_market_preset = SoundMarketPreset::MarketMode6;
            } else if (n_be16 == 242u) {
                hw.eq_preset = EqPreset::Custom;
                hw.sound_market_preset = SoundMarketPreset::MarketMode7;
            } else if (n_be16 == 279u) {
                hw.eq_preset = EqPreset::Custom;
                hw.sound_market_preset = SoundMarketPreset::MarketMode8;
            } else if (n_be16 == 174u) {
                hw.eq_preset = EqPreset::Custom;
                hw.sound_market_preset = SoundMarketPreset::MarketMode9;
            } else if (n_be16 < 497u && p.size() > 0x10u) {
                const std::string_view csv(reinterpret_cast<const char*>(p.data() + 3), n_be16);
                auto parsed = commands::parse_custom_eq_csv(csv);
                if (parsed.ok()) {
                    hw.custom_eq = *parsed.value;
                    hw.eq_preset = EqPreset::Custom;
                    hw.sound_market_preset = SoundMarketPreset::None;
                }
            }
            return encode_response_frame(op, 0x00, req.sequence, {});
        }

        return encode_response_frame(op, 0x00, req.sequence, {});
    }

    void handle_rcsp_chunk(std::span<const uint8_t> data, std::vector<std::vector<uint8_t>>& replies) {
        // Faithfully reproduce S40 app.bin rcsp_rx_auth_gate (0x04041890..0x040418b6):
        // When unauthenticated, any incoming RFCOMM packet starting with RCSP header FE DC BA
        // (such as kAuthResetFrame) resets auth state and discards the ENTIRE buffer!
        // Thus coalescing kAuthResetFrame + [0x00, rand_A] in one write drops [0x00, rand_A] just like real S40.
        if (!rcsp_authenticated && data.size() >= 9u &&
            data[0] == 0xFEu && data[1] == 0xDCu && data[2] == 0xBAu) {
            rcsp_authenticated = false;
            rcsp_parser.reset();
            return;
        }

        rcsp_parser.push_bytes(data);
        while (auto pkt = rcsp_parser.pop_packet()) {
            if (pkt->type == rcsp::InboundPacketType::AuthPacket) {
                const auto& a = pkt->auth_bytes;
                if (a.size() == 17u && a[0] == 0x00u) {
                    std::span<const uint8_t, 16> rand_a(a.data() + 1, 16);
                    // S40 app.bin (0x040415c2 -> 0x0010ea89) & libjl_ota_auth.so (.data 0xb160)
                    // both use kDefaultJieliAuthSalt = {0x11, 0x22, 0x33, 0x33, 0x22, 0x11}!
                    const auto enc_a = rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, rand_a);
                    std::vector<uint8_t> r(17);
                    r[0] = 0x01u;
                    std::copy(enc_a.begin(), enc_a.end(), r.begin() + 1);
                    replies.push_back(std::move(r));
                } else if (a.size() == 5u && a[0] == 0x02u) {
                    std::vector<uint8_t> r(17);
                    r[0] = 0x00u;
                    std::copy(server_rand.begin(), server_rand.end(), r.begin() + 1);
                    replies.push_back(std::move(r));
                } else if (a.size() == 17u && a[0] == 0x01u) {
                    const auto expected = rcsp::compute_e1test(rcsp::kDefaultJieliAuthSalt, server_rand);
                    if (std::equal(expected.begin(), expected.end(), a.begin() + 1)) {
                        rcsp_authenticated = true;
                        rcsp_parser.set_authenticated(true);
                        replies.push_back({0x02u, 'p', 'a', 's', 's'});
                    }
                }
                continue;
            }

            if (!pkt->frame.has_value()) {
                continue;
            }
            const auto& f = *pkt->frame;
            if (f.is_command() && f.opcode == rcsp::SwitchDeviceMode) {
                rcsp_authenticated = false;
                rcsp_parser.set_authenticated(false);
                continue;
            }
            if (!rcsp_authenticated) {
                continue;
            }
            if (require_spp_priming && stale_spp_flag) {
                continue;
            }

            if (f.is_command()) {
                switch (f.opcode) {
                    case rcsp::GetTargetInfo: {
                        const std::array<uint8_t, 8> info = {0x00, 0x01, 0x03, 0x00, 0x02, 0x12, 0x01, 0x00};
                        replies.push_back(rcsp::encode_response(rcsp::GetTargetInfo, 0x00, f.sequence, info));
                        break;
                    }
                    case rcsp::ReadUpdateFileFlag: {
                        const std::array<uint8_t, 6> flag_range = {0x00, 0x00, 0x00, 0x00, 0x00, 0x40};
                        replies.push_back(rcsp::encode_response(rcsp::ReadUpdateFileFlag, 0x00, f.sequence, flag_range));
                        break;
                    }
                    case rcsp::InquireDeviceCanOta: {
                        const uint8_t status_byte = (hw.multipoint_enabled && hw.connected_peers.size() > 1u) ? 0x07u : 0x00u;
                        const std::array<uint8_t, 1> res = {status_byte};
                        replies.push_back(rcsp::encode_response(rcsp::InquireDeviceCanOta, 0x00, f.sequence, res));
                        break;
                    }
                    case rcsp::EnterUpdateMode: {
                        ota_received_buf.clear();
                        ota_pull_offset = 0;
                        ota_total_target = 0;
                        const std::array<uint8_t, 1> ok_res = {0x00u};
                        replies.push_back(rcsp::encode_response(rcsp::EnterUpdateMode, 0x00, f.sequence, ok_res));

                        const std::array<uint8_t, 6> req0 = {0x00, 0x00, 0x00, 0x00, 0x00, 0x40};
                        replies.push_back(rcsp::encode_command(rcsp::PullFirmwareBlock, ota_dev_seq++, req0, true));
                        break;
                    }
                    case rcsp::QueryUpdateResult: {
                        auto ver = UfwVerifier::verify_bytes(ota_received_buf);
                        const uint8_t e6_res = ver.ok() ? 0x00u : 0x01u;
                        const std::array<uint8_t, 1> body = {e6_res};
                        replies.push_back(rcsp::encode_response(rcsp::QueryUpdateResult, 0x00, f.sequence, body));
                        break;
                    }
                    case rcsp::RebootDevice: {
                        const std::array<uint8_t, 1> body = {0x00u};
                        replies.push_back(rcsp::encode_response(rcsp::RebootDevice, 0x00, f.sequence, body));
                        break;
                    }
                    case rcsp::ExitUpdateMode: {
                        const std::array<uint8_t, 1> body = {0x00u};
                        replies.push_back(rcsp::encode_response(rcsp::ExitUpdateMode, 0x00, f.sequence, body));
                        break;
                    }
                    default:
                        break;
                }
            } else {
                if (f.opcode == rcsp::PullFirmwareBlock && f.status == 0) {
                    if (!f.params.empty()) {
                        ota_received_buf.insert(ota_received_buf.end(), f.params.begin(), f.params.end());
                        ota_pull_offset = static_cast<uint32_t>(ota_received_buf.size());

                        if (ota_total_target == 0 && ota_received_buf.size() >= 0x40u) {
                            const auto h0 = jl_crypt(std::span<const uint8_t>(ota_received_buf.data(), 0x40u), 0xFFFFu);
                            ota_total_target = static_cast<uint32_t>(h0[4]) |
                                               (static_cast<uint32_t>(h0[5]) << 8u) |
                                               (static_cast<uint32_t>(h0[6]) << 16u) |
                                               (static_cast<uint32_t>(h0[7]) << 24u);
                        }

                        if (ota_total_target > ota_pull_offset) {
                            const uint32_t rem = ota_total_target - ota_pull_offset;
                            const uint16_t chunk = static_cast<uint16_t>(std::min<uint32_t>(rem, 512u));
                            const std::array<uint8_t, 6> next_pull = {
                                static_cast<uint8_t>((ota_pull_offset >> 24u) & 0xFFu),
                                static_cast<uint8_t>((ota_pull_offset >> 16u) & 0xFFu),
                                static_cast<uint8_t>((ota_pull_offset >> 8u) & 0xFFu),
                                static_cast<uint8_t>(ota_pull_offset & 0xFFu),
                                static_cast<uint8_t>((chunk >> 8u) & 0xFFu),
                                static_cast<uint8_t>(chunk & 0xFFu),
                            };
                            replies.push_back(rcsp::encode_command(rcsp::PullFirmwareBlock, ota_dev_seq++, next_pull, true));
                        } else {
                            const std::array<uint8_t, 6> done_pull = {0, 0, 0, 0, 0, 0};
                            replies.push_back(rcsp::encode_command(rcsp::PullFirmwareBlock, ota_dev_seq++, done_pull, true));
                        }
                    }
                }
            }
        }
    }

    static uint16_t s4_crc16(std::span<const uint8_t> data) noexcept {
        return phon_crc16_ccitt(data.data(), data.size());
    }

    static uint16_t rd_le16(const uint8_t* p) noexcept {
        return phon_wire_rd_le16(p);
    }

    static uint32_t rd_le32(const uint8_t* p) noexcept {
        return phon_wire_rd_le32(p);
    }

    static void wr_le16(std::vector<uint8_t>& out, uint16_t v) {
        out.push_back(static_cast<uint8_t>(v));
        out.push_back(static_cast<uint8_t>(v >> 8u));
    }

    static void wr_le32(std::vector<uint8_t>& out, uint32_t v) {
        for (unsigned s = 0; s < 32; s += 8) {
            out.push_back(static_cast<uint8_t>(v >> s));
        }
    }

    static void wr_le64(std::vector<uint8_t>& out, uint64_t v) {
        for (unsigned s = 0; s < 64; s += 8) {
            out.push_back(static_cast<uint8_t>(v >> s));
        }
    }

    static std::vector<uint8_t> build_s4_frame(uint8_t seq, uint8_t opcode, std::span<const uint8_t> payload) {
        std::vector<uint8_t> frame{
            PHON_FRAME_MAGIC_0, PHON_FRAME_MAGIC_1, PHON_PROTO_VER, seq, opcode,
            static_cast<uint8_t>(payload.size()),
            static_cast<uint8_t>(payload.size() >> 8u)
        };
        frame.insert(frame.end(), payload.begin(), payload.end());
        const uint16_t crc = s4_crc16(frame);
        frame.push_back(static_cast<uint8_t>(crc));
        frame.push_back(static_cast<uint8_t>(crc >> 8u));
        return frame;
    }

    uint8_t phon_anc_wire() const noexcept {
        switch (hw.anc_mode) {
            case AncMode::Off: return 0;
            case AncMode::AncOn: return 1;
            case AncMode::Transparency: return 2;
            case AncMode::Adaptive: return 3;
            case AncMode::WindResistant: return 1;
        }
        return 0;
    }

    uint8_t phon_anc_depth_wire() const noexcept {
        switch (hw.anc_depth) {
            case AncDepthLevel::Low: return 1;
            case AncDepthLevel::Medium: return 2;
            case AncDepthLevel::High: return 3;
        }
        return 3;
    }

    std::vector<uint8_t> make_phon_event(uint8_t event_id, std::span<const uint8_t> body) {
        std::vector<uint8_t> payload;
        payload.reserve(1u + body.size());
        payload.push_back(event_id);
        payload.insert(payload.end(), body.begin(), body.end());
        return build_s4_frame(phon_evt_seq++, 0x7Fu, payload);
    }

    static bool valid_smart_anc_cfg_wire(std::span<const uint8_t> p) noexcept {
        if (p.size() != 24u) { return false; }
        const uint16_t ff = rd_le16(p.data() + 1);
        const uint16_t fb = rd_le16(p.data() + 3);
        const uint16_t hum_ms = rd_le16(p.data() + 13);
        const uint16_t trans_q14 = rd_le16(p.data() + 18);
        return p[0] <= 4u && ff <= 16384u && fb <= 16384u &&
               p[5] >= 10u && p[5] <= 100u &&
               p[6] <= 2u && p[7] <= 100u &&
               p[8] <= 2u && p[9] <= 100u &&
               p[10] <= 1u && p[11] <= 100u &&
               p[12] <= 1u && hum_ms >= 40u && hum_ms <= 2000u &&
               p[15] >= 10u && p[15] <= 60u &&
               p[16] >= 20u && p[16] <= 100u &&
               p[17] <= 2u && trans_q14 <= 24576u &&
               p[20] <= 1u && p[21] <= 100u &&
               p[22] >= 2u && p[22] <= 20u &&
               p[23] <= 90u;
    }

    static void append_smart_anc_cfg(std::vector<uint8_t>& out, const PhonSmartAncConfig& cfg) {
        out.push_back(static_cast<uint8_t>(cfg.quiet_room_mode));
        wr_le16(out, cfg.manual_ff_q14);
        wr_le16(out, cfg.manual_fb_q14);
        out.push_back(cfg.quiet_min_fb_pct);
        out.push_back(static_cast<uint8_t>(cfg.wind_mode));
        out.push_back(cfg.wind_sens);
        out.push_back(static_cast<uint8_t>(cfg.hood_mode));
        out.push_back(cfg.hood_sens);
        out.push_back(cfg.anti_shock_en ? 1u : 0u);
        out.push_back(cfg.anti_shock_sens);
        out.push_back(cfg.hum_en ? 1u : 0u);
        wr_le16(out, cfg.hum_interval_ms);
        out.push_back(cfg.hum_max_boost_db_x10);
        out.push_back(cfg.hum_q_x10);
        out.push_back(static_cast<uint8_t>(cfg.trans_profile));
        wr_le16(out, cfg.trans_gain_q14);
        out.push_back(cfg.speak_to_chat_en ? 1u : 0u);
        out.push_back(cfg.speak_sens);
        out.push_back(cfg.speak_hold_s);
        out.push_back(cfg.speak_duck_pct);
    }

    void recompute_fit_applied_comp() noexcept {
        if (!phon_fit_ref_valid || !phon_fit_comp_enabled) {
            phon_fit_comp_l_db_x10 = 0;
            phon_fit_comp_r_db_x10 = 0;
            return;
        }
        const int32_t need_l = phon_fit_leak_l_db_x10 < 0 ? -phon_fit_leak_l_db_x10 : 0;
        const int32_t need_r = phon_fit_leak_r_db_x10 < 0 ? -phon_fit_leak_r_db_x10 : 0;
        phon_fit_comp_l_db_x10 = static_cast<uint8_t>(std::min<int32_t>(need_l, phon_fit_max_boost_db_x10));
        phon_fit_comp_r_db_x10 = static_cast<uint8_t>(std::min<int32_t>(need_r, phon_fit_max_boost_db_x10));
    }

    void append_fit_calib_result(std::vector<uint8_t>& out) const {
        uint8_t flags = 0;
        if (phon_fit_ref_valid) { flags |= PhonFitResultFlags::RefValid; }
        if (phon_fit_comp_enabled) { flags |= PhonFitResultFlags::CompEnabled; }
        out.push_back(static_cast<uint8_t>(phon_fit_state));
        out.push_back(flags);
        out.push_back(phon_fit_max_boost_db_x10);
        out.push_back(phon_fit_seal_l_pct);
        out.push_back(phon_fit_seal_r_pct);
        out.push_back(0u);
        wr_le16(out, static_cast<uint16_t>(phon_fit_leak_l_db_x10));
        wr_le16(out, static_cast<uint16_t>(phon_fit_leak_r_db_x10));
        out.push_back(phon_fit_comp_l_db_x10);
        out.push_back(phon_fit_comp_r_db_x10);
    }

    std::vector<uint8_t> build_smart_anc_telemetry_bytes() {
        const bool anc_active = (hw.anc_mode == AncMode::AncOn || hw.anc_mode == AncMode::Adaptive);
        const bool trans_active = (hw.anc_mode == AncMode::Transparency);
        if (anc_active || trans_active) {
            phon_smart_anc_dma_frames += 768u;
        }
        uint16_t eff_ff = 0;
        uint16_t eff_fb = 0;
        int8_t lf_db = -54;
        int8_t hf_db = -58;
        uint8_t wind_pct = 0;
        uint8_t hood_pct = 0;
        uint16_t hum_hz = 0;
        uint8_t hum_prom = 0;
        uint8_t flags = 0;

        if (phon_fit_ref_valid) { flags |= PhonSmartAncStateFlags::FitRefValid; }

        if (anc_active) {
            switch (phon_smart_anc_cfg.quiet_room_mode) {
                case PhonQuietRoomMode::ManualGeek:
                    eff_ff = phon_smart_anc_cfg.manual_ff_q14;
                    eff_fb = phon_smart_anc_cfg.manual_fb_q14;
                    break;
                case PhonQuietRoomMode::Deep:
                    eff_ff = 16384u;
                    eff_fb = 16384u;
                    lf_db = -36;
                    hf_db = -42;
                    break;
                case PhonQuietRoomMode::Balanced:
                    eff_ff = 13500u;
                    eff_fb = 13000u;
                    lf_db = -44;
                    hf_db = -48;
                    break;
                case PhonQuietRoomMode::QuietRoom: {
                    const uint16_t min_fb = static_cast<uint16_t>(
                        (static_cast<uint32_t>(phon_smart_anc_cfg.quiet_min_fb_pct) * 16384u) / 100u);
                    eff_ff = 11200u;
                    eff_fb = std::max<uint16_t>(min_fb, 5734u);
                    lf_db = -64;
                    hf_db = -62;
                    flags |= PhonSmartAncStateFlags::QuietActive;
                    break;
                }
                case PhonQuietRoomMode::Auto: {
                    const uint16_t min_fb = static_cast<uint16_t>(
                        (static_cast<uint32_t>(phon_smart_anc_cfg.quiet_min_fb_pct) * 16384u) / 100u);
                    eff_ff = 14800u;
                    eff_fb = std::max<uint16_t>(min_fb, 12800u);
                    lf_db = -48;
                    hf_db = -52;
                    if (phon_smart_anc_cfg.quiet_min_fb_pct <= 45u) {
                        flags |= PhonSmartAncStateFlags::QuietActive;
                    }
                    break;
                }
            }

            if (phon_smart_anc_cfg.wind_mode == PhonWindMode::ManualCut) {
                wind_pct = 48u;
                eff_ff = static_cast<uint16_t>((static_cast<uint32_t>(eff_ff) * 70u) / 100u);
                flags |= PhonSmartAncStateFlags::WindMitigating;
            } else if (phon_smart_anc_cfg.wind_mode == PhonWindMode::Auto) {
                wind_pct = 14u;
            }

            if (phon_smart_anc_cfg.hood_mode == PhonHoodMode::On) {
                hood_pct = 64u;
                eff_ff = static_cast<uint16_t>((static_cast<uint32_t>(eff_ff) * 78u) / 100u);
                flags |= PhonSmartAncStateFlags::HoodMitigating;
            } else if (phon_smart_anc_cfg.hood_mode == PhonHoodMode::Auto) {
                hood_pct = 10u;
            }

            if (phon_smart_anc_cfg.hum_en) {
                hum_hz = 120u;
                hum_prom = 74u;
                flags |= PhonSmartAncStateFlags::HumActive;
            }
            if (phon_smart_anc_cfg.anti_shock_en) {
                flags |= PhonSmartAncStateFlags::ShockDrcActive;
            }
            if (phon_fit_comp_enabled && phon_fit_ref_valid &&
                (phon_fit_comp_l_db_x10 > 0u || phon_fit_comp_r_db_x10 > 0u)) {
                flags |= PhonSmartAncStateFlags::FitCompActive;
            }
        } else if (trans_active) {
            if (phon_smart_anc_cfg.trans_profile == PhonTransProfile::CustomGain) {
                eff_ff = phon_smart_anc_cfg.trans_gain_q14;
            } else if (phon_smart_anc_cfg.trans_profile == PhonTransProfile::VoiceBoost) {
                eff_ff = 18000u;
            } else {
                eff_ff = 16384u;
            }
        }

        std::vector<uint8_t> out;
        out.reserve(24u);
        wr_le16(out, eff_ff);
        wr_le16(out, eff_fb);
        out.push_back(static_cast<uint8_t>(lf_db));
        out.push_back(static_cast<uint8_t>(hf_db));
        out.push_back(wind_pct);
        out.push_back(hood_pct);
        wr_le16(out, hum_hz);
        out.push_back(hum_prom);
        out.push_back(flags);
        out.push_back(phon_fit_seal_l_pct);
        out.push_back(phon_fit_seal_r_pct);
        wr_le16(out, static_cast<uint16_t>(phon_fit_leak_l_db_x10));
        wr_le16(out, static_cast<uint16_t>(phon_fit_leak_r_db_x10));
        out.push_back(phon_fit_comp_l_db_x10);
        out.push_back(phon_fit_comp_r_db_x10);
        wr_le32(out, phon_smart_anc_dma_frames);
        return out;
    }

    void handle_phon_gatt_frame(
        std::span<const uint8_t> frame,
        std::vector<std::vector<uint8_t>>& replies) {
        if (frame.size() < PHON_GATT_OVERHEAD_SIZE || frame.size() > PHON_GATT_MAX_FRAME_SIZE ||
            frame[0] != PHON_FRAME_MAGIC_0 || frame[1] != PHON_FRAME_MAGIC_1 ||
            frame[2] != PHON_PROTO_VER) {
            return;
        }
        const uint8_t seq = frame[3];
        const uint8_t op = frame[4];
        const uint16_t plen = rd_le16(frame.data() + 5);
        if (static_cast<size_t>(plen) + PHON_GATT_OVERHEAD_SIZE != frame.size() ||
            s4_crc16(frame.first(frame.size() - PHON_GATT_CRC_SIZE)) !=
                rd_le16(frame.data() + frame.size() - PHON_GATT_CRC_SIZE)) {
            const std::array<uint8_t, 1> err{PHON_GATT_STATUS_ERR_BAD_CRC};
            replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | PHON_RSP_FLAG), err));
            return;
        }
        const auto p = frame.subspan(7, plen);
        std::vector<uint8_t> rsp{0x00};

        switch (op) {
            case 0x01: { // GET_DEVICE_STATE
                if (!p.empty()) { rsp[0] = 0x06; break; }
                rsp.push_back(1); rsp.push_back(0); rsp.push_back(0);
                rsp.push_back(phon_active_bank);
                const uint8_t bat = hw.battery.single_percent.value_or(
                    hw.battery.left_percent.value_or(85));
                rsp.push_back(bat);
                wr_le16(rsp, phon_battery_mv);
                rsp.push_back(phon_charging_flags);
                rsp.push_back(static_cast<uint8_t>(phon_audio_mode));
                rsp.push_back(phon_active_codec);
                wr_le32(rsp, phon_sample_rate_hz);
                rsp.push_back(phon_anc_wire());
                rsp.push_back(phon_anc_depth_wire());
                rsp.push_back(hw.wind_noise_reduction ? 1u : 0u);
                rsp.push_back(phon_sleep_tier);
                rsp.push_back(phon_imu_status);
                rsp.push_back(phon_auracast_state);
                wr_le32(rsp, phon_auracast_bid);
                break;
            }
            case 0x02: { // SET_ANC_MODE
                if (p.size() != 3u || p[0] > 3u || p[1] < 1u || p[1] > 3u) {
                    rsp[0] = 0x06;
                    break;
                }
                switch (p[0]) {
                    case 0: hw.anc_mode = AncMode::Off; break;
                    case 1: hw.anc_mode = AncMode::AncOn; break;
                    case 2: hw.anc_mode = AncMode::Transparency; break;
                    case 3: hw.anc_mode = AncMode::Adaptive; break;
                }
                hw.anc_depth = visible_level_to_anc_depth(p[1]);
                hw.wind_noise_reduction = (p[2] != 0u);
                rsp.push_back(p[0]);
                rsp.push_back(p[1]);
                rsp.push_back(hw.wind_noise_reduction ? 1u : 0u);
                break;
            }
            case 0x03: { // SET_AUDIO_MODE
                if (p.size() != 1u || p[0] > 3u) { rsp[0] = 0x06; break; }
                phon_audio_mode = static_cast<PhonAudioMode>(p[0]);
                switch (phon_audio_mode) {
                    case PhonAudioMode::ClassicLdac:
                        phon_active_codec = 3;
                        phon_sample_rate_hz = 96000;
                        break;
                    case PhonAudioMode::ClassicAacSbc:
                        phon_active_codec = 2;
                        phon_sample_rate_hz = 48000;
                        break;
                    case PhonAudioMode::LeUnicast:
                        phon_active_codec = 4;
                        phon_sample_rate_hz = 48000;
                        break;
                    case PhonAudioMode::Auracast:
                        phon_active_codec = 5;
                        phon_sample_rate_hz = 48000;
                        break;
                }
                rsp.push_back(static_cast<uint8_t>(phon_audio_mode));
                wr_le32(rsp, phon_sample_rate_hz);
                break;
            }
            case 0x04: { // AURACAST_CONTROL
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t act = p[0];
                if (act == 0x00) {
                    phon_auracast_state = 0;
                    phon_auracast_bid = 0;
                } else if (act == 0x01) {
                    phon_auracast_state = 1;
                } else if (act == 0x02) {
                    if (phon_auracast_state == 1) { phon_auracast_state = 0; }
                } else if (act == 0x03) {
                    if (p.size() != 6u && p.size() != 22u) { rsp[0] = 0x06; break; }
                    const uint32_t bid = rd_le32(p.data() + 1);
                    const bool enc = (p[5] != 0u);
                    if (bid == 0 || bid > 0xFFFFFFu || (enc && p.size() < 22u)) {
                        rsp[0] = 0x06;
                        break;
                    }
                    if (enc) {
                        bool any_nonzero = false;
                        for (size_t i = 0; i < 16u; ++i) {
                            if (p[6u + i] != 0u) { any_nonzero = true; break; }
                        }
                        if (!any_nonzero) {
                            rsp[0] = 0x06;
                            break;
                        }
                        std::memcpy(phon_auracast_bcode.data(), p.data() + 6u, 16u);
                    } else {
                        phon_auracast_bcode.fill(0u);
                    }
                    phon_auracast_bid = bid;
                    phon_auracast_state = 4; // BIG_SYNCED
                } else if (act == 0x04) {
                    rsp.push_back(2u); // 2 simulated sources
                    auto push_src = [&](uint32_t bid, int8_t rssi, uint8_t enc, const char* name) {
                        wr_le32(rsp, bid);
                        rsp.push_back(static_cast<uint8_t>(rssi));
                        rsp.push_back(enc);
                        std::array<char, 26> buf{};
                        std::strncpy(buf.data(), name, 25u);
                        rsp.insert(rsp.end(), buf.begin(), buf.end());
                    };
                    push_src(0x112233u, -54, 0, "Phon Stage Cast");
                    push_src(0x445566u, -67, 1, "Encrypted Lounge");
                    replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | 0x80u), rsp));
                    return;
                } else {
                    rsp[0] = 0x06;
                    break;
                }
                rsp.push_back(phon_auracast_state);
                wr_le32(rsp, phon_auracast_bid);
                break;
            }
            case 0x05: { // GET_CAPABILITIES
                if (!p.empty()) { rsp[0] = 0x06; break; }
                if (simulate_phon_caps_unknown_op) {
                    rsp[0] = 0x05; // ERR_UNKNOWN_OP
                    break;
                }
                auto caps = default_phon_capabilities(model);
                caps.feature_flags = PhonFeatureFlags{
                    caps.feature_flags.raw |
                    PhonFeatureFlags::AncAdaptive |
                    PhonFeatureFlags::AncWindCancel |
                    PhonFeatureFlags::LeAudioUnicast |
                    PhonFeatureFlags::AuracastSink |
                    PhonFeatureFlags::QuietRoomAnc |
                    PhonFeatureFlags::HoodMode |
                    PhonFeatureFlags::FitSealCalib |
                    PhonFeatureFlags::AntiShockDrc |
                    PhonFeatureFlags::HumNotchTracker |
                    PhonFeatureFlags::SpeakToChat |
                    PhonFeatureFlags::TransparencyProfiles |
                    PhonFeatureFlags::PeqStudioFastDelta |
                    PhonFeatureFlags::Psychoacoustics |
                    PhonFeatureFlags::Convolver48k |
                    PhonFeatureFlags::TouchPalmAndDualLed |
                    PhonFeatureFlags::Multipoint |
                    PhonFeatureFlags::FastSwiftPair |
                    PhonFeatureFlags::FindMyBeacons |
                    PhonFeatureFlags::DeviceRename |
                    PhonFeatureFlags::BuildInfo |
                    PhonFeatureFlags::BankSwitch |
                    PhonFeatureFlags::DeviceLogs
                };
                caps.supported_codecs_mask |= PhonCodecMask::Lc3Cis | PhonCodecMask::Lc3Bis;
                wr_le16(rsp, caps.model_id);
                rsp.push_back(caps.hw_rev);
                rsp.push_back(caps.max_peq_bands);
                rsp.push_back(caps.factory_peq_bands);
                rsp.push_back(caps.anc_depth_levels);
                rsp.push_back(caps.supported_codecs_mask);
                rsp.push_back(caps.reserved);
                wr_le64(rsp, caps.feature_flags.raw);
                break;
            }
            case 0x06: { // PHON_OP_DEVICE_NAME (0B=GET, 1..28B=SET)
                if (p.empty()) {
                    const std::string cur = hw.bluetooth_name.empty()
                        ? std::string(PHON_BLE_NAME_CLASSIC)
                        : hw.bluetooth_name.substr(0, std::min<size_t>(hw.bluetooth_name.size(), PHON_DEVICE_NAME_MAX_BYTES));
                    rsp.insert(rsp.end(), cur.begin(), cur.end());
                    break;
                }
                if (p.size() > PHON_DEVICE_NAME_MAX_BYTES) {
                    rsp[0] = 0x06;
                    break;
                }
                bool has_non_space = false;
                bool valid = true;
                for (uint8_t ch : p) {
                    if (ch < 0x20u || ch == 0x7Fu) { valid = false; break; }
                    if (ch != 0x20u) { has_non_space = true; }
                }
                if (!valid || !has_non_space) {
                    rsp[0] = 0x06;
                    break;
                }
                hw.bluetooth_name.assign(reinterpret_cast<const char*>(p.data()), p.size());
                rsp.insert(rsp.end(), hw.bluetooth_name.begin(), hw.bluetooth_name.end());
                break;
            }
            case PHON_OP_GET_BUILD_INFO: {
                if (!p.empty()) { rsp[0] = PHON_GATT_STATUS_ERR_INVALID_ARG; break; }
                rsp.push_back(0u); // major
                rsp.push_back(2u); // minor
                rsp.push_back(0u); // patch
                rsp.push_back(0u); // build_flags (non-release, clean)
                rsp.push_back(phon_active_bank);
                rsp.push_back(PHON_BANK_FLAG_BANK1_VALID | PHON_BANK_FLAG_BANK2_VALID);
                wr_le16(rsp, phon_bank1_seq);
                wr_le16(rsp, phon_bank2_seq);
                const std::string ver = "0.2.0-sim";
                const std::string mdl = profile.display_name.substr(
                    0, std::min<size_t>(profile.display_name.size(), PHON_MODEL_NAME_MAX_BYTES));
                rsp.push_back(static_cast<uint8_t>(ver.size()));
                rsp.insert(rsp.end(), ver.begin(), ver.end());
                rsp.push_back(static_cast<uint8_t>(mdl.size()));
                rsp.insert(rsp.end(), mdl.begin(), mdl.end());
                break;
            }
            case 0x10: { // PEQ_SET_PREAMP
                if (p.size() != 8u) { rsp[0] = 0x06; break; }
                const float l = std::bit_cast<float>(rd_le32(p.data()));
                const float r = std::bit_cast<float>(rd_le32(p.data() + 4));
                if (!std::isfinite(l) || !std::isfinite(r) || l < -36.0f || l > 18.0f || r < -36.0f || r > 18.0f) {
                    rsp[0] = 0x06;
                }
                break;
            }
            case 0x11: { // PEQ_SET_BANDS_BATCH
                if (p.size() < 17u) { rsp[0] = 0x06; break; }
                const uint8_t cnt = p[0];
                if (cnt == 0 || cnt > 31 || p.size() != 1u + static_cast<size_t>(cnt) * 16u) {
                    rsp[0] = 0x06;
                    break;
                }
                for (uint8_t i = 0; i < cnt; ++i) {
                    const uint8_t* b = p.data() + 1u + static_cast<size_t>(i) * 16u;
                    const float fc = std::bit_cast<float>(rd_le32(b + 4));
                    const float q = std::bit_cast<float>(rd_le32(b + 8));
                    const float g = std::bit_cast<float>(rd_le32(b + 12));
                    if (b[0] >= 64 || b[1] < 1 || b[1] > 3 || b[3] > 7 ||
                        !std::isfinite(fc) || !std::isfinite(q) || !std::isfinite(g) ||
                        fc < 5.0f || fc > 48000.0f || q <= 0.02f || q > 40.0f || g < -40.0f || g > 40.0f) {
                        rsp[0] = 0x06;
                        break;
                    }
                    if ((b[1] & 1u) != 0) { phon_peq_left_enabled[b[0]] = ((b[2] & 0x01u) != 0); }
                    if ((b[1] & 2u) != 0) { phon_peq_right_enabled[b[0]] = ((b[2] & 0x01u) != 0); }
                    PhonPeqBand rec{};
                    rec.index = b[0];
                    rec.channel_mask = b[1];
                    rec.enabled = (b[2] & 0x01u) != 0u;
                    const uint8_t ltag = static_cast<uint8_t>((b[2] >> 4u) & 0x03u);
                    rec.layer = (ltag >= 1u && ltag <= 3u) ? ltag : 1u;
                    rec.type = static_cast<PhonFilterType>(b[3]);
                    rec.frequency_hz = fc;
                    rec.q = q;
                    rec.gain_db = g;
                    phon_peq_bands[b[0]] = rec;
                    phon_peq_band_used[b[0]] = true;
                }
                if (rsp[0] == 0x00) { rsp.push_back(cnt); }
                break;
            }
            case 0x12: { // PEQ_COMMIT
                if (p.size() != 0u && p.size() != 4u) { rsp[0] = 0x06; break; }
                uint32_t sr = (p.size() == 4u) ? rd_le32(p.data()) : 0u;
                if (sr == 0u) { sr = phon_sample_rate_hz; }
                if (sr < 8000u || sr > 192000u) { rsp[0] = 0x06; break; }
                const size_t l_cnt = static_cast<size_t>(std::count(phon_peq_left_enabled.begin(), phon_peq_left_enabled.end(), true));
                const size_t r_cnt = static_cast<size_t>(std::count(phon_peq_right_enabled.begin(), phon_peq_right_enabled.end(), true));
                if (phon_driver_comp_enabled && (l_cnt > 54u || r_cnt > 54u)) {
                    rsp[0] = 0x06;
                    break;
                }
                phon_sample_rate_hz = sr;
                wr_le32(rsp, sr);
                break;
            }
            case 0x13: { // PEQ_DRIVER_COMP_TOGGLE
                if (p.size() != 1u) { rsp[0] = 0x06; break; }
                const bool en = (p[0] != 0u);
                if (en) {
                    const size_t l_cnt = static_cast<size_t>(std::count(phon_peq_left_enabled.begin(), phon_peq_left_enabled.end(), true));
                    const size_t r_cnt = static_cast<size_t>(std::count(phon_peq_right_enabled.begin(), phon_peq_right_enabled.end(), true));
                    if (l_cnt > 54u || r_cnt > 54u) { rsp[0] = 0x06; break; }
                }
                phon_driver_comp_enabled = en;
                rsp.push_back(en ? 1u : 0u);
                break;
            }
            case 0x14: { // PEQ_STUDIO_CMD (single-packet live delta + save/revert/reset)
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t action = p[0];
                auto active_cnt = [&]() -> uint8_t {
                    size_t n = 0;
                    for (size_t i = 0; i < 64u; ++i) {
                        if (phon_peq_left_enabled[i] || phon_peq_right_enabled[i]) { ++n; }
                    }
                    return static_cast<uint8_t>(n);
                };
                auto status_flags = [&]() -> uint8_t {
                    uint8_t f = static_cast<uint8_t>(phon_peq_studio_flags & 0x07u);
                    if (phon_driver_comp_enabled) { f |= PhonPeqStudioFlags::FactoryCompEnabled; }
                    return f;
                };
                if (action == 0x00u && p.size() == 1u) { // GET_STATE (16 B)
                    rsp.push_back(status_flags());
                    rsp.push_back(phon_peq_solo_mode);
                    rsp.push_back(phon_peq_solo_slot);
                    rsp.push_back(active_cnt());
                    wr_le32(rsp, std::bit_cast<uint32_t>(phon_peq_preamp_l));
                    wr_le32(rsp, std::bit_cast<uint32_t>(phon_peq_preamp_r));
                    wr_le32(rsp, phon_sample_rate_hz);
                } else if (action == 0x01u && p.size() >= 13u) { // LIVE_DELTA_APPLY
                    const uint8_t req_flags = p[1];
                    const uint8_t solo_mode = p[2];
                    const uint8_t solo_slot = p[3];
                    const float pre_l = std::bit_cast<float>(rd_le32(p.data() + 4u));
                    const float pre_r = std::bit_cast<float>(rd_le32(p.data() + 8u));
                    const uint8_t cnt = p[12];
                    if (solo_mode > 2u || solo_slot >= 64u || cnt > 30u ||
                        p.size() != 13u + static_cast<size_t>(cnt) * 16u ||
                        !std::isfinite(pre_l) || !std::isfinite(pre_r) ||
                        pre_l < -36.0f || pre_l > 18.0f || pre_r < -36.0f || pre_r > 18.0f) {
                        rsp[0] = 0x06;
                        break;
                    }
                    auto next_l = phon_peq_left_enabled;
                    auto next_r = phon_peq_right_enabled;
                    auto next_used = phon_peq_band_used;
                    auto next_bands = phon_peq_bands;
                    if ((req_flags & PhonPeqStudioFlags::ReplaceAll) != 0u) {
                        next_l.fill(false);
                        next_r.fill(false);
                        next_used.fill(false);
                    }
                    for (uint8_t i = 0; i < cnt; ++i) {
                        const uint8_t* b = p.data() + 13u + static_cast<size_t>(i) * 16u;
                        const float fc = std::bit_cast<float>(rd_le32(b + 4));
                        const float q = std::bit_cast<float>(rd_le32(b + 8));
                        const float g = std::bit_cast<float>(rd_le32(b + 12));
                        if (b[0] >= 64u || b[1] < 1u || b[1] > 3u || b[3] > 7u ||
                            !std::isfinite(fc) || !std::isfinite(q) || !std::isfinite(g) ||
                            fc < 5.0f || fc > 48000.0f || q <= 0.02f || q > 40.0f || g < -40.0f || g > 40.0f) {
                            rsp[0] = 0x06;
                            break;
                        }
                        const bool en = (b[2] & 0x01u) != 0u;
                        const uint8_t ltag = static_cast<uint8_t>((b[2] >> 4u) & 0x03u);
                        if ((b[1] & 1u) != 0u) { next_l[b[0]] = en; }
                        if ((b[1] & 2u) != 0u) { next_r[b[0]] = en; }
                        PhonPeqBand rec{};
                        rec.index = b[0];
                        rec.channel_mask = b[1];
                        rec.enabled = en;
                        rec.layer = (ltag >= 1u && ltag <= 3u) ? ltag : 1u;
                        rec.type = static_cast<PhonFilterType>(b[3]);
                        rec.frequency_hz = fc;
                        rec.q = q;
                        rec.gain_db = g;
                        next_bands[b[0]] = rec;
                        next_used[b[0]] = true;
                    }
                    if (rsp[0] != 0x00u) { break; }
                    const size_t l_cnt = static_cast<size_t>(std::count(next_l.begin(), next_l.end(), true));
                    const size_t r_cnt = static_cast<size_t>(std::count(next_r.begin(), next_r.end(), true));
                    if (phon_driver_comp_enabled && (l_cnt > 54u || r_cnt > 54u)) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_peq_left_enabled = next_l;
                    phon_peq_right_enabled = next_r;
                    phon_peq_band_used = next_used;
                    phon_peq_bands = next_bands;
                    phon_peq_solo_mode = solo_mode;
                    phon_peq_solo_slot = solo_slot;
                    if ((req_flags & PhonPeqStudioFlags::ApplyPreamp) != 0u) {
                        phon_peq_preamp_l = pre_l;
                        phon_peq_preamp_r = pre_r;
                    }
                    phon_peq_studio_flags = static_cast<uint8_t>(
                        (req_flags & (PhonPeqStudioFlags::GlobalBypass | PhonPeqStudioFlags::AutoPreamp)) |
                        PhonPeqStudioFlags::Dirty);
                    rsp.push_back(cnt);
                    rsp.push_back(active_cnt());
                    rsp.push_back(status_flags());
                    rsp.push_back(0u);
                    wr_le32(rsp, phon_sample_rate_hz);
                } else if (action == 0x02u && p.size() == 1u) { // SAVE_TO_FLASH
                    phon_saved_peq_l = phon_peq_left_enabled;
                    phon_saved_peq_r = phon_peq_right_enabled;
                    phon_saved_peq_band_used = phon_peq_band_used;
                    phon_saved_peq_bands = phon_peq_bands;
                    phon_saved_preamp_l = phon_peq_preamp_l;
                    phon_saved_preamp_r = phon_peq_preamp_r;
                    phon_peq_studio_flags &= static_cast<uint8_t>(~PhonPeqStudioFlags::Dirty);
                    rsp.push_back(0u);
                    rsp.push_back(active_cnt());
                    rsp.push_back(status_flags());
                    rsp.push_back(0u);
                    wr_le32(rsp, phon_sample_rate_hz);
                } else if (action == 0x03u && p.size() == 1u) { // REVERT_SAVED
                    phon_peq_left_enabled = phon_saved_peq_l;
                    phon_peq_right_enabled = phon_saved_peq_r;
                    phon_peq_band_used = phon_saved_peq_band_used;
                    phon_peq_bands = phon_saved_peq_bands;
                    phon_peq_preamp_l = phon_saved_preamp_l;
                    phon_peq_preamp_r = phon_saved_preamp_r;
                    phon_peq_solo_mode = 0u;
                    phon_peq_studio_flags &= static_cast<uint8_t>(~PhonPeqStudioFlags::Dirty);
                    rsp.push_back(0u);
                    rsp.push_back(active_cnt());
                    rsp.push_back(status_flags());
                    rsp.push_back(0u);
                    wr_le32(rsp, phon_sample_rate_hz);
                } else if (action == 0x04u && p.size() == 1u) { // RESET_FLAT
                    phon_peq_left_enabled.fill(false);
                    phon_peq_right_enabled.fill(false);
                    phon_peq_band_used.fill(false);
                    phon_peq_preamp_l = 0.0f;
                    phon_peq_preamp_r = 0.0f;
                    phon_peq_solo_mode = 0u;
                    phon_peq_studio_flags = static_cast<uint8_t>(
                        (phon_peq_studio_flags & ~(PhonPeqStudioFlags::Dirty | PhonPeqStudioFlags::GlobalBypass)) |
                        PhonPeqStudioFlags::AutoPreamp);
                    rsp.push_back(0u);
                    rsp.push_back(0u);
                    rsp.push_back(status_flags());
                    rsp.push_back(0u);
                    wr_le32(rsp, phon_sample_rate_hz);
                } else if (action == 0x05u && p.size() == 2u) { // ACT_GET_BANDS (chunked <= 28 bands)
                    const uint8_t start_idx = p[1];
                    std::vector<PhonPeqBand> live_bands;
                    live_bands.reserve(64u);
                    for (size_t i = 0; i < 64u; ++i) {
                        if (phon_peq_band_used[i]) {
                            live_bands.push_back(phon_peq_bands[i]);
                        }
                    }
                    const uint8_t total = static_cast<uint8_t>(live_bands.size());
                    const uint8_t chunk = (start_idx < total)
                        ? static_cast<uint8_t>(std::min<size_t>(28u, live_bands.size() - start_idx))
                        : 0u;
                    rsp.push_back(total);
                    rsp.push_back(start_idx);
                    rsp.push_back(chunk);
                    rsp.push_back(0u);
                    for (uint8_t i = 0; i < chunk; ++i) {
                        const auto& b = live_bands[static_cast<size_t>(start_idx) + i];
                        rsp.push_back(b.index);
                        rsp.push_back(b.channel_mask);
                        const uint8_t ltag = (b.layer >= 1u && b.layer <= 3u) ? b.layer : 1u;
                        rsp.push_back(static_cast<uint8_t>((b.enabled ? 0x01u : 0x00u) | ((ltag & 0x03u) << 4u)));
                        rsp.push_back(static_cast<uint8_t>(b.type));
                        wr_le32(rsp, std::bit_cast<uint32_t>(b.frequency_hz));
                        wr_le32(rsp, std::bit_cast<uint32_t>(b.q));
                        wr_le32(rsp, std::bit_cast<uint32_t>(b.gain_db));
                    }
                } else {
                    rsp[0] = 0x06;
                }
                break;
            }
            case 0x15: { // PSYCHO_CFG (0B GET, 20B SET -> 20B rsp)
                if (p.size() == 20u) {
                    const uint16_t fcut = rd_le16(p.data() + 4u);
                    if (p[1] < 60u || p[1] > 95u || p[2] > 100u || p[3] > 4u ||
                        fcut < 300u || fcut > 2000u || p[6] < 10u || p[6] > 150u ||
                        p[7] > 200u || p[8] > 100u || p[9] > 100u || p[10] > 100u ||
                        p[11] < 40u || p[11] > 160u || p[12] > 100u || p[13] < 5u || p[13] > 20u ||
                        (p[14] > 100u && p[14] != 0xFFu)) {
                        rsp[0] = 0x06;
                        break;
                    }
                    std::copy_n(p.begin(), 20u, phon_psycho_wire.begin());
                } else if (!p.empty()) {
                    rsp[0] = 0x06;
                    break;
                }
                rsp.insert(rsp.end(), phon_psycho_wire.begin(), phon_psycho_wire.end());
                break;
            }
            case 0x16: { // CONVOLVER_CMD
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t action = p[0];
                auto append_conv_status = [&]() {
                    rsp.push_back(phon_convolver.enabled ? 1u : 0u);
                    rsp.push_back(phon_convolver.channels);
                    rsp.push_back(phon_convolver.wet_pct);
                    rsp.push_back(static_cast<uint8_t>(phon_convolver.gain_db_x10));
                    wr_le16(rsp, phon_convolver.loaded_taps);
                    wr_le16(rsp, phon_convolver.max_taps);
                    wr_le32(rsp, phon_convolver.sample_rate_hz);
                };
                if (action == 0x00u && p.size() == 1u) { // GET_STATUS
                    append_conv_status();
                } else if (action == 0x01u && p.size() == 4u) { // SET_PARAMS
                    const int8_t gdb = static_cast<int8_t>(p[3]);
                    if (p[1] > 1u || p[2] > 100u || gdb < -120 || gdb > 60) { rsp[0] = 0x06; break; }
                    phon_convolver.enabled = (p[1] != 0u);
                    phon_convolver.wet_pct = p[2];
                    phon_convolver.gain_db_x10 = gdb;
                    append_conv_status();
                } else if (action == 0x02u && p.size() == 9u) { // UPLOAD_BEGIN
                    const uint8_t ch = p[1];
                    const uint16_t taps = rd_le16(p.data() + 2u);
                    const uint32_t sr = rd_le32(p.data() + 4u);
                    const uint8_t fmt = p[8];
                    if (ch < 1u || ch > 2u || taps == 0u || taps > 1024u || sr != 48000u || fmt > 1u) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_conv_pending_ch = ch;
                    phon_conv_pending_taps = taps;
                    phon_conv_pending_sr = sr;
                    phon_conv_expected_bytes = static_cast<uint16_t>(taps * ch * 2u);
                    phon_conv_staging.clear();
                    phon_conv_staging.reserve(phon_conv_expected_bytes);
                    append_conv_status();
                } else if (action == 0x03u && p.size() >= 5u) { // UPLOAD_CHUNK
                    const uint16_t off = rd_le16(p.data() + 1u);
                    const uint16_t len = rd_le16(p.data() + 3u);
                    if (len == 0u || len > 480u || p.size() != 5u + static_cast<size_t>(len) ||
                        off != phon_conv_staging.size() ||
                        static_cast<size_t>(off) + len > phon_conv_expected_bytes) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_conv_staging.insert(phon_conv_staging.end(), p.begin() + 5, p.end());
                    wr_le16(rsp, static_cast<uint16_t>(phon_conv_staging.size()));
                    wr_le16(rsp, phon_conv_expected_bytes);
                } else if (action == 0x04u && p.size() == 3u) { // UPLOAD_COMMIT
                    const uint16_t exp_crc = rd_le16(p.data() + 1u);
                    uint16_t calc = 0x0000u;
                    for (uint8_t byte : phon_conv_staging) {
                        calc ^= static_cast<uint16_t>(byte) << 8u;
                        for (int bit = 0; bit < 8; ++bit) {
                            calc = static_cast<uint16_t>((calc & 0x8000u) ? ((calc << 1u) ^ 0x1021u) : (calc << 1u));
                        }
                    }
                    if (phon_conv_staging.size() != phon_conv_expected_bytes ||
                        phon_conv_expected_bytes == 0u || calc != exp_crc) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_convolver.channels = phon_conv_pending_ch;
                    phon_convolver.loaded_taps = phon_conv_pending_taps;
                    phon_convolver.sample_rate_hz = phon_conv_pending_sr;
                    phon_convolver.enabled = true;
                    append_conv_status();
                } else if (action == 0x05u && p.size() == 1u) { // CLEAR_IR
                    phon_conv_staging.clear();
                    phon_conv_expected_bytes = 0u;
                    phon_convolver.enabled = false;
                    phon_convolver.loaded_taps = 0u;
                    append_conv_status();
                } else if ((action == 0x05u || action == 0x06u) && p.size() == 2u) { // LOAD_PRESET (0..2)
                    const uint8_t preset_id = p[1];
                    if (preset_id > 2u) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_conv_staging.clear();
                    phon_conv_expected_bytes = 0u;
                    phon_convolver.channels = 2u;
                    phon_convolver.loaded_taps = (preset_id == 0u) ? 512u : 1024u;
                    phon_convolver.sample_rate_hz = 48000u;
                    phon_convolver.enabled = true;
                    append_conv_status();
                } else {
                    rsp[0] = 0x06;
                }
                break;
            }
            case 0x20: { // SLEEP_AND_GESTURE_CFG (6B legacy SET, 0B GET ext, 16B SET ext)
                if (p.empty()) {
                    rsp.insert(rsp.end(), phon_peripheral_wire.begin(), phon_peripheral_wire.end());
                    break;
                }
                if (p.size() == 6u) {
                    const uint16_t idle_s = rd_le16(p.data());
                    const uint16_t deep_s = rd_le16(p.data() + 2);
                    const uint8_t wom = p[4];
                    const uint8_t gmask = p[5];
                    if (idle_s == 0 || deep_s == 0 || wom == 0 || gmask > 0x0F) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_sleep_cfg = {idle_s, deep_s, wom, gmask};
                    std::copy_n(p.begin(), 6u, phon_peripheral_wire.begin());
                    phon_imu_status = static_cast<uint8_t>((phon_imu_status & 0x0Fu) | (gmask << 4u));
                    break;
                }
                if (p.size() == 16u) {
                    const uint16_t idle_s = rd_le16(p.data());
                    const uint16_t deep_s = rd_le16(p.data() + 2);
                    if (idle_s == 0u || deep_s == 0u || p[4] == 0u || p[5] > 0x0Fu ||
                        p[7] < 10u || p[7] > 200u || p[8] > 100u || p[9] > 3u ||
                        p[10] > 100u || p[11] > 0x03u || p[13] > 240u) {
                        rsp[0] = 0x06;
                        break;
                    }
                    std::copy_n(p.begin(), 16u, phon_peripheral_wire.begin());
                    phon_sleep_cfg = {idle_s, deep_s, p[4], p[5]};
                    phon_imu_status = static_cast<uint8_t>((phon_imu_status & 0x0Fu) | (p[5] << 4u));
                    rsp.insert(rsp.end(), phon_peripheral_wire.begin(), phon_peripheral_wire.end());
                    break;
                }
                rsp[0] = 0x06;
                break;
            }
            case 0x21: { // SMART_ANC_SET_CFG
                if (!valid_smart_anc_cfg_wire(p)) { rsp[0] = 0x06; break; }
                phon_smart_anc_cfg.quiet_room_mode = static_cast<PhonQuietRoomMode>(p[0]);
                phon_smart_anc_cfg.manual_ff_q14 = rd_le16(p.data() + 1);
                phon_smart_anc_cfg.manual_fb_q14 = rd_le16(p.data() + 3);
                phon_smart_anc_cfg.quiet_min_fb_pct = p[5];
                phon_smart_anc_cfg.wind_mode = static_cast<PhonWindMode>(p[6]);
                phon_smart_anc_cfg.wind_sens = p[7];
                phon_smart_anc_cfg.hood_mode = static_cast<PhonHoodMode>(p[8]);
                phon_smart_anc_cfg.hood_sens = p[9];
                phon_smart_anc_cfg.anti_shock_en = (p[10] != 0u);
                phon_smart_anc_cfg.anti_shock_sens = p[11];
                phon_smart_anc_cfg.hum_en = (p[12] != 0u);
                phon_smart_anc_cfg.hum_interval_ms = rd_le16(p.data() + 13);
                phon_smart_anc_cfg.hum_max_boost_db_x10 = p[15];
                phon_smart_anc_cfg.hum_q_x10 = p[16];
                phon_smart_anc_cfg.trans_profile = static_cast<PhonTransProfile>(p[17]);
                phon_smart_anc_cfg.trans_gain_q14 = rd_le16(p.data() + 18);
                phon_smart_anc_cfg.speak_to_chat_en = (p[20] != 0u);
                phon_smart_anc_cfg.speak_sens = p[21];
                phon_smart_anc_cfg.speak_hold_s = p[22];
                phon_smart_anc_cfg.speak_duck_pct = p[23];
                hw.wind_noise_reduction = (phon_smart_anc_cfg.wind_mode != PhonWindMode::Off);
                append_smart_anc_cfg(rsp, phon_smart_anc_cfg);
                replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | 0x80u), rsp));
                replies.push_back(make_phon_event(0x08u, build_smart_anc_telemetry_bytes()));
                return;
            }
            case 0x22: { // SMART_ANC_GET_CFG
                if (!p.empty()) { rsp[0] = 0x06; break; }
                append_smart_anc_cfg(rsp, phon_smart_anc_cfg);
                break;
            }
            case 0x23: { // SMART_ANC_GET_TELEM
                if (!p.empty()) { rsp[0] = 0x06; break; }
                const auto telem = build_smart_anc_telemetry_bytes();
                rsp.insert(rsp.end(), telem.begin(), telem.end());
                break;
            }
            case 0x24: { // FIT_CALIB_CMD
                if (p.size() != 4u || p[0] > 4u || p[2] > 60u) { rsp[0] = 0x06; break; }
                const auto action = static_cast<PhonFitCalibAction>(p[0]);
                const bool comp_en = (p[1] != 0u);
                const uint8_t max_boost = p[2];
                const bool anc_active = (hw.anc_mode == AncMode::AncOn || hw.anc_mode == AncMode::Adaptive);
                if (action == PhonFitCalibAction::CaptureRef) {
                    phon_fit_comp_enabled = comp_en;
                    phon_fit_max_boost_db_x10 = max_boost;
                    if (!anc_active) {
                        phon_fit_state = PhonFitState::AncRequired;
                    } else {
                        phon_fit_ref_valid = true;
                        phon_fit_state = PhonFitState::Ready;
                        phon_fit_seal_l_pct = 98u;
                        phon_fit_seal_r_pct = 96u;
                        phon_fit_leak_l_db_x10 = -2;
                        phon_fit_leak_r_db_x10 = -3;
                        recompute_fit_applied_comp();
                    }
                } else if (action == PhonFitCalibAction::RunCheck) {
                    phon_fit_comp_enabled = comp_en;
                    phon_fit_max_boost_db_x10 = max_boost;
                    if (!anc_active) {
                        phon_fit_state = PhonFitState::AncRequired;
                    } else if (!phon_fit_ref_valid) {
                        phon_fit_state = PhonFitState::RefMissing;
                    } else {
                        phon_fit_state = PhonFitState::Ready;
                        phon_fit_seal_l_pct = 91u;
                        phon_fit_seal_r_pct = 78u;
                        phon_fit_leak_l_db_x10 = -9;
                        phon_fit_leak_r_db_x10 = -24;
                        recompute_fit_applied_comp();
                    }
                } else if (action == PhonFitCalibAction::SetCompCfg) {
                    phon_fit_comp_enabled = comp_en;
                    phon_fit_max_boost_db_x10 = max_boost;
                    recompute_fit_applied_comp();
                } else if (action == PhonFitCalibAction::ResetRef) {
                    phon_fit_ref_valid = false;
                    phon_fit_state = PhonFitState::Idle;
                    phon_fit_seal_l_pct = 0u;
                    phon_fit_seal_r_pct = 0u;
                    phon_fit_leak_l_db_x10 = 0;
                    phon_fit_leak_r_db_x10 = 0;
                    phon_fit_comp_l_db_x10 = 0;
                    phon_fit_comp_r_db_x10 = 0;
                }
                append_fit_calib_result(rsp);
                replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | 0x80u), rsp));
                replies.push_back(make_phon_event(0x08u, build_smart_anc_telemetry_bytes()));
                return;
            }
            case 0x25: { // MULTIPOINT_CMD (D1)
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t action = p[0];
                auto build_mp_body = [&]() -> std::vector<uint8_t> {
                    std::vector<uint8_t> body;
                    const size_t cnt = std::min<size_t>(phon_mp_state.hosts.size(), 2u);
                    body.reserve(4u + cnt * 36u);
                    body.push_back(phon_mp_state.enabled ? 1u : 0u);
                    body.push_back(static_cast<uint8_t>(phon_mp_state.policy));
                    body.push_back(phon_mp_state.active_slot);
                    body.push_back(static_cast<uint8_t>(cnt));
                    for (size_t i = 0; i < cnt; ++i) {
                        const auto& h = phon_mp_state.hosts[i];
                        body.insert(body.end(), h.mac.begin(), h.mac.end());
                        body.push_back(h.flags);
                        body.push_back(static_cast<uint8_t>(h.rssi_dbm));
                        std::array<uint8_t, 28> nb{};
                        const size_t n = std::min<size_t>(h.name.size(), 27u);
                        if (n > 0u) { std::memcpy(nb.data(), h.name.data(), n); }
                        body.insert(body.end(), nb.begin(), nb.end());
                    }
                    return body;
                };
                bool emit_evt = false;
                if (action == 0x00u && p.size() == 1u) {
                    // GET_STATE
                } else if (action == 0x01u && p.size() == 3u) {
                    if (p[1] > 1u || p[2] > 2u) { rsp[0] = 0x06; break; }
                    phon_mp_state.enabled = (p[1] != 0u);
                    phon_mp_state.policy = static_cast<PhonMultipointPolicy>(p[2]);
                    emit_evt = true;
                } else if (action == 0x02u && p.size() == 2u) {
                    const uint8_t slot = p[1];
                    if (slot >= phon_mp_state.hosts.size() ||
                        (phon_mp_state.hosts[slot].flags & PhonMultipointHostFlags::Connected) == 0u) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_mp_state.active_slot = slot;
                    for (size_t i = 0; i < phon_mp_state.hosts.size(); ++i) {
                        if (i == slot) {
                            phon_mp_state.hosts[i].flags |=
                                PhonMultipointHostFlags::ActiveAudioSource | PhonMultipointHostFlags::A2dpStreaming;
                        } else {
                            phon_mp_state.hosts[i].flags &= static_cast<uint8_t>(
                                ~(PhonMultipointHostFlags::ActiveAudioSource | PhonMultipointHostFlags::A2dpStreaming));
                        }
                    }
                    emit_evt = true;
                } else if (action == 0x03u && p.size() == 2u) {
                    const uint8_t slot = p[1];
                    if (slot >= phon_mp_state.hosts.size()) { rsp[0] = 0x06; break; }
                    phon_mp_state.hosts[slot].flags &= static_cast<uint8_t>(
                        ~(PhonMultipointHostFlags::Connected | PhonMultipointHostFlags::A2dpStreaming |
                          PhonMultipointHostFlags::HfpCallActive | PhonMultipointHostFlags::ActiveAudioSource));
                    if (phon_mp_state.active_slot == slot) {
                        phon_mp_state.active_slot = 0xFFu;
                        for (size_t i = 0; i < phon_mp_state.hosts.size(); ++i) {
                            if ((phon_mp_state.hosts[i].flags & PhonMultipointHostFlags::Connected) != 0u) {
                                phon_mp_state.active_slot = static_cast<uint8_t>(i);
                                phon_mp_state.hosts[i].flags |= PhonMultipointHostFlags::ActiveAudioSource;
                                break;
                            }
                        }
                    }
                    emit_evt = true;
                } else {
                    rsp[0] = 0x06;
                    break;
                }
                const auto body = build_mp_body();
                rsp.insert(rsp.end(), body.begin(), body.end());
                if (emit_evt) {
                    replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | 0x80u), rsp));
                    replies.push_back(make_phon_event(PhonEventIds::MultipointChanged, body));
                    return;
                }
                break;
            }
            case 0x26: { // PAIRING_PROTO_CMD (D2: Google Fast Pair + Microsoft Swift Pair)
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t action = p[0];
                auto append_pairing_cfg = [&]() {
                    uint8_t flags = 0u;
                    if (phon_pairing_cfg.fast_pair_enabled) { flags |= PhonPairingProtoFlags::FastPairEnabled; }
                    if (phon_pairing_cfg.swift_pair_enabled) { flags |= PhonPairingProtoFlags::SwiftPairEnabled; }
                    if (phon_pairing_cfg.fast_pair_key_loaded) { flags |= PhonPairingProtoFlags::FastPairKeyLoaded; }
                    if (phon_pairing_cfg.fast_pair_discoverable_only) {
                        flags |= PhonPairingProtoFlags::FastPairDiscoverableOnly;
                    }
                    rsp.push_back(flags);
                    rsp.push_back(phon_pairing_cfg.fast_pair_model_id[0]);
                    rsp.push_back(phon_pairing_cfg.fast_pair_model_id[1]);
                    rsp.push_back(phon_pairing_cfg.fast_pair_model_id[2]);
                    rsp.push_back(static_cast<uint8_t>(phon_pairing_cfg.fast_pair_tx_power_dbm));
                    wr_le16(rsp, phon_pairing_cfg.swift_pair_interval_ms);
                    rsp.push_back(static_cast<uint8_t>(phon_pairing_cfg.swift_pair_icon));
                    std::array<uint8_t, 32> nb{};
                    const size_t n = std::min<size_t>(phon_pairing_cfg.swift_pair_name.size(), 31u);
                    if (n > 0u) { std::memcpy(nb.data(), phon_pairing_cfg.swift_pair_name.data(), n); }
                    rsp.insert(rsp.end(), nb.begin(), nb.end());
                };
                if (action == 0x00u && p.size() == 1u) {
                    append_pairing_cfg();
                } else if (action == 0x01u && p.size() == 41u) {
                    const int8_t tx = static_cast<int8_t>(p[5]);
                    const uint16_t iv = rd_le16(p.data() + 6u);
                    if (tx < -100 || tx > 20 || iv < 100u || iv > 2000u || p[8] > 1u) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_pairing_cfg.fast_pair_enabled = (p[1] & PhonPairingProtoFlags::FastPairEnabled) != 0u;
                    phon_pairing_cfg.swift_pair_enabled = (p[1] & PhonPairingProtoFlags::SwiftPairEnabled) != 0u;
                    phon_pairing_cfg.fast_pair_discoverable_only =
                        (p[1] & PhonPairingProtoFlags::FastPairDiscoverableOnly) != 0u;
                    phon_pairing_cfg.fast_pair_model_id = {p[2], p[3], p[4]};
                    phon_pairing_cfg.fast_pair_tx_power_dbm = tx;
                    phon_pairing_cfg.swift_pair_interval_ms = iv;
                    phon_pairing_cfg.swift_pair_icon = static_cast<PhonSwiftPairIcon>(p[8]);
                    const char* nptr = reinterpret_cast<const char*>(p.data() + 9u);
                    phon_pairing_cfg.swift_pair_name.assign(nptr, ::strnlen(nptr, 32u));
                    append_pairing_cfg();
                } else if (action == 0x02u && p.size() == 33u) {
                    const bool any_nonzero = std::any_of(p.begin() + 1, p.end(), [](uint8_t b) { return b != 0u; });
                    phon_pairing_cfg.fast_pair_key_loaded = any_nonzero;
                    append_pairing_cfg();
                } else {
                    rsp[0] = 0x06;
                }
                break;
            }
            case 0x27: { // FIND_MY_CMD (D3: Siren + MaclessHaystack / Apple & Google FMDN)
                if (p.empty()) { rsp[0] = 0x06; break; }
                const uint8_t action = p[0];
                auto append_find_my = [&]() {
                    uint8_t flags = 0u;
                    if (phon_find_my.siren_active) { flags |= PhonFindMyFlags::SirenActive; }
                    if (phon_find_my.apple_haystack_enabled) { flags |= PhonFindMyFlags::AppleHaystackEnabled; }
                    if (phon_find_my.google_fmdn_enabled) { flags |= PhonFindMyFlags::GoogleFmdnEnabled; }
                    if (phon_find_my.periodic_wake_enabled) { flags |= PhonFindMyFlags::PeriodicWakeEnabled; }
                    if (phon_find_my.apple_key_loaded) { flags |= PhonFindMyFlags::AppleKeyLoaded; }
                    if (phon_find_my.google_key_loaded) { flags |= PhonFindMyFlags::GoogleKeyLoaded; }
                    rsp.push_back(flags);
                    rsp.push_back(phon_find_my.siren_volume_pct);
                    wr_le16(rsp, phon_find_my.siren_remaining_s);
                    wr_le16(rsp, phon_find_my.wake_interval_s);
                    rsp.push_back(phon_find_my.burst_duration_s);
                    rsp.push_back(static_cast<uint8_t>(phon_find_my.beacon_tx_power_dbm));
                    rsp.push_back(phon_find_my.key_rotation_min);
                    for (int i = 0; i < 7; ++i) { rsp.push_back(0u); }
                };
                if (action == 0x00u && p.size() == 1u) {
                    append_find_my();
                } else if (action == 0x01u && p.size() == 4u) {
                    if (p[1] > 1u || p[2] < 10u || p[2] > 100u) { rsp[0] = 0x06; break; }
                    phon_find_my.siren_active = (p[1] != 0u);
                    phon_find_my.siren_volume_pct = p[2];
                    phon_find_my.siren_remaining_s = phon_find_my.siren_active ? (p[3] > 0u ? p[3] : 60u) : 0u;
                    append_find_my();
                } else if (action == 0x02u && p.size() == 8u) {
                    const uint16_t wake_s = rd_le16(p.data() + 2u);
                    const uint8_t burst_s = p[4];
                    const int8_t tx_dbm = static_cast<int8_t>(p[5]);
                    const uint8_t rot_min = p[6];
                    const bool valid_rot = (rot_min == 0u) || (rot_min >= 15u && rot_min <= 240u);
                    if (wake_s < 30u || wake_s > 3600u || burst_s < 1u || burst_s > 15u ||
                        tx_dbm < -40 || tx_dbm > 8 || !valid_rot) {
                        rsp[0] = 0x06;
                        break;
                    }
                    phon_find_my.apple_haystack_enabled = (p[1] & PhonFindMyFlags::AppleHaystackEnabled) != 0u;
                    phon_find_my.google_fmdn_enabled = (p[1] & PhonFindMyFlags::GoogleFmdnEnabled) != 0u;
                    phon_find_my.periodic_wake_enabled = (p[1] & PhonFindMyFlags::PeriodicWakeEnabled) != 0u;
                    phon_find_my.wake_interval_s = wake_s;
                    phon_find_my.burst_duration_s = burst_s;
                    phon_find_my.beacon_tx_power_dbm = tx_dbm;
                    phon_find_my.key_rotation_min = rot_min;
                    append_find_my();
                } else if (action == 0x03u && p.size() >= 3u) {
                    const uint8_t net = p[1];
                    const uint8_t klen = p[2];
                    const uint8_t req_len = (net == 0u) ? 28u : 32u;
                    if (net > 1u || (klen != 0u && klen != req_len) || p.size() != 3u + static_cast<size_t>(klen)) {
                        rsp[0] = 0x06;
                        break;
                    }
                    const bool loaded = (klen > 0u) &&
                                        std::any_of(p.begin() + 3, p.end(), [](uint8_t b) { return b != 0u; });
                    if (net == 0u) { phon_find_my.apple_key_loaded = loaded; }
                    else { phon_find_my.google_key_loaded = loaded; }
                    append_find_my();
                } else {
                    rsp[0] = 0x06;
                }
                break;
            }
            case 0x30: { // OTA_BEGIN
                if (p.size() == 1u && p[0] == 0xABu) {
                    phon_ota_active = false;
                    phon_ota_prepare_pending = false;
                    phon_ota_finalize_pending = false;
                    phon_ota_ready_to_finalize = false;
                    phon_ota_expected_size = 0;
                    phon_ota_window_accum = 0;
                    phon_ota_buf.clear();
                    break;
                }
                if (p.size() != 0u && p.size() != 39u && p.size() != 103u) { rsp[0] = 0x06; break; }
                if (!p.empty()) {
                    const uint32_t sz = rd_le32(p.data());
                    if (sz == 0 || sz > 0x0F7000u) { rsp[0] = 0x06; break; }
                    phon_ota_expected_size = sz;
                    phon_ota_expected_crc = rd_le16(p.data() + 4);
                    std::copy_n(p.begin() + 7, 32, phon_ota_expected_sha256.begin());
                    phon_ota_buf.clear();
                    phon_ota_buf.reserve(sz);
                    phon_ota_window_accum = 0;
                    phon_ota_active = false;
                    phon_ota_ready_to_finalize = false;
                    phon_ota_finalize_pending = false;
                    phon_ota_prepare_pending = true;
                    rsp[0] = 0x0A; // PENDING
                    break;
                }
                if (phon_ota_prepare_pending) {
                    phon_ota_prepare_pending = false;
                    phon_ota_active = true;
                    wr_le16(rsp, 4096u);
                    wr_le16(rsp, 508u);
                } else {
                    rsp[0] = 0x07;
                }
                break;
            }
            case 0x31: { // OTA_DATA
                if (p.size() <= 4u || !phon_ota_active) { rsp[0] = 0x07; break; }
                const uint32_t off = rd_le32(p.data());
                if (off != phon_ota_buf.size() ||
                    phon_ota_buf.size() + (p.size() - 4u) > phon_ota_expected_size) {
                    rsp[0] = 0x07;
                    break;
                }
                phon_ota_buf.insert(phon_ota_buf.end(), p.begin() + 4, p.end());
                wr_le32(rsp, static_cast<uint32_t>(phon_ota_buf.size()));
                break;
            }
            case 0x32: { // OTA_FINALIZE
                if (!p.empty()) { rsp[0] = 0x06; break; }
                if (phon_ota_expected_size == 0 || phon_ota_buf.size() != phon_ota_expected_size) {
                    rsp[0] = 0x07;
                    break;
                }
                if (phon_ota_active) {
                    if (crc16_xmodem(phon_ota_buf, 0x0000u) != phon_ota_expected_crc ||
                        sha256_bytes(phon_ota_buf) != phon_ota_expected_sha256) {
                        phon_ota_active = false;
                        rsp[0] = 0x08;
                        break;
                    }
                    phon_ota_active = false;
                    phon_ota_finalize_pending = true;
                    rsp[0] = 0x0A; // PENDING
                    break;
                }
                if (phon_ota_finalize_pending) {
                    phon_ota_finalize_pending = false;
                    phon_active_bank = (phon_active_bank == 1u) ? 2u : 1u;
                    wr_le32(rsp, static_cast<uint32_t>(phon_ota_buf.size()));
                } else {
                    rsp[0] = 0x07;
                }
                break;
            }
            case PHON_OP_OTA_ROLLBACK: { // OTA_ROLLBACK
                if (p.size() != 4u || rd_le32(p.data()) != PHON_OTA_ROLLBACK_MAGIC_LE) { rsp[0] = PHON_GATT_STATUS_ERR_INVALID_ARG; break; }
                phon_active_bank = (phon_active_bank == 1u) ? 2u : 1u;
                break;
            }
            case PHON_OP_REBOOT_MASKROM_DFU: { // REBOOT_MASKROM_DFU
                if (p.size() != 4u || rd_le32(p.data()) != PHON_MASKROM_DFU_MAGIC_LE) { rsp[0] = PHON_GATT_STATUS_ERR_INVALID_ARG; break; }
                break;
            }
            case 0x35: { // READ_CRASH_DUMP
                if (p.size() != 0u && p.size() != 4u) { rsp[0] = 0x06; break; }
                const uint16_t off = (p.size() == 4u) ? rd_le16(p.data()) : 0u;
                uint16_t req = (p.size() == 4u) ? rd_le16(p.data() + 2) : 256u;
                if (req > 498u) { req = 498u; }
                const uint16_t total = static_cast<uint16_t>(phon_crash_dump.size());
                const uint16_t slice = (off < total) ? static_cast<uint16_t>(std::min<size_t>(total - off, req)) : 0u;
                wr_le16(rsp, total);
                wr_le16(rsp, slice);
                if (slice > 0) {
                    rsp.insert(rsp.end(), phon_crash_dump.begin() + off, phon_crash_dump.begin() + off + slice);
                }
                break;
            }
            case PHON_OP_SWITCH_BANK: {
                if (p.size() != 5u || (p[0] != 1u && p[0] != 2u) ||
                    rd_le32(p.data() + 1u) != PHON_SWITCH_BANK_MAGIC_LE) {
                    rsp[0] = PHON_GATT_STATUS_ERR_INVALID_ARG;
                    break;
                }
                phon_active_bank = p[0];
                const uint16_t next_seq = static_cast<uint16_t>(std::max(phon_bank1_seq, phon_bank2_seq) + 1u);
                if (phon_active_bank == 1u) {
                    phon_bank1_seq = next_seq;
                } else {
                    phon_bank2_seq = next_seq;
                }
                break;
            }
            case PHON_OP_READ_DEVICE_LOGS: {
                if (p.size() != 0u && p.size() != 4u) { rsp[0] = PHON_GATT_STATUS_ERR_INVALID_ARG; break; }
                const uint16_t off = (p.size() == 4u) ? rd_le16(p.data()) : 0u;
                uint16_t req = (p.size() == 4u) ? rd_le16(p.data() + 2) : 498u;
                if (req > 498u) { req = 498u; }
                const uint16_t total = static_cast<uint16_t>(phon_device_logs.size());
                const uint16_t slice = (off < total) ? static_cast<uint16_t>(std::min<size_t>(total - off, req)) : 0u;
                wr_le16(rsp, total);
                wr_le16(rsp, slice);
                if (slice > 0) {
                    rsp.insert(rsp.end(), phon_device_logs.begin() + off, phon_device_logs.begin() + off + slice);
                }
                break;
            }
            case 0x42: { // SET_CUE_CONFIG
                if (p.size() != 6u || p[1] > 100u) { rsp[0] = 0x06; break; }
                phon_cues.enabled = (p[0] != 0u);
                phon_cues.volume_percent = p[1];
                phon_cues.enabled_mask = rd_le32(p.data() + 2);
                rsp.push_back(phon_cues.enabled ? 1u : 0u);
                rsp.push_back(phon_cues.volume_percent);
                wr_le32(rsp, phon_cues.enabled_mask);
                break;
            }
            case 0x43: { // GET_CUE_CONFIG
                if (!p.empty()) { rsp[0] = 0x06; break; }
                rsp.push_back(phon_cues.enabled ? 1u : 0u);
                rsp.push_back(phon_cues.volume_percent);
                wr_le32(rsp, phon_cues.enabled_mask);
                break;
            }
            default:
                rsp[0] = 0x05; // ERR_UNKNOWN_OP
                break;
        }

        replies.push_back(build_s4_frame(seq, static_cast<uint8_t>(op | 0x80u), rsp));
    }

    void handle_phon_ota_stream_chunk(
        std::span<const uint8_t> data,
        std::vector<std::vector<uint8_t>>& gatt_events) {
        if (!phon_ota_active || data.empty() ||
            phon_ota_buf.size() + data.size() > phon_ota_expected_size) {
            return;
        }
        phon_ota_buf.insert(phon_ota_buf.end(), data.begin(), data.end());
        phon_ota_window_accum += static_cast<uint32_t>(data.size());
        const uint32_t rx_off = static_cast<uint32_t>(phon_ota_buf.size());
        if (phon_ota_window_accum >= 4096u || rx_off == phon_ota_expected_size) {
            phon_ota_window_accum = 0;
            const uint8_t pct = (phon_ota_expected_size > 0)
                ? static_cast<uint8_t>((rx_off * 100u) / phon_ota_expected_size)
                : 0u;
            std::vector<uint8_t> body;
            wr_le32(body, rx_off);
            body.push_back(0x00u);
            body.push_back(pct);
            gatt_events.push_back(make_phon_event(0x07u, body));
        }
    }
};

SimulatedS40Transport::SimulatedS40Transport()
    : impl_(std::make_unique<Impl>(ModelId::S40)) {}

SimulatedS40Transport::SimulatedS40Transport(ModelId model)
    : impl_(std::make_unique<Impl>(model)) {}

std::shared_ptr<SimulatedS40Transport> SimulatedS40Transport::for_pid(uint16_t pid) {
    if (const auto* prof = DeviceRegistry::find_by_pid(pid)) {
        return std::make_shared<SimulatedS40Transport>(prof->model_id);
    }
    if (const auto* by_model = DeviceRegistry::find_by_model(static_cast<ModelId>(pid))) {
        return std::make_shared<SimulatedS40Transport>(by_model->model_id);
    }
    return std::make_shared<SimulatedS40Transport>(ModelId::S40);
}

SimulatedS40Transport::~SimulatedS40Transport() = default;

ModelId SimulatedS40Transport::simulated_model() const noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->model;
}

Result<void> SimulatedS40Transport::connect(
    TransportChannel channel,
    std::string_view /*device_address*/,
    std::string_view /*service_uuid*/) {
    TransportStateCallback cb;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        const auto idx = static_cast<size_t>(channel);
        if (idx >= std::size(impl_->connected)) {
            return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid transport channel");
        }
        impl_->connected[idx] = true;
        if (channel == TransportChannel::OpenHaylouControlRfcomm) {
            impl_->control_framer.reset();
        } else if (channel == TransportChannel::JieliRcspSpp || channel == TransportChannel::JieliRcspBle) {
            impl_->rcsp_parser.reset();
            impl_->rcsp_authenticated = false;
        }
        cb = impl_->state_cb;
    }
    if (cb) {
        cb(channel, true, "Simulated Haylou connected");
    }
    return Result<void>::success();
}

void SimulatedS40Transport::disconnect(TransportChannel channel) {
    TransportStateCallback cb;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        const auto idx = static_cast<size_t>(channel);
        if (idx >= std::size(impl_->connected) || !impl_->connected[idx]) {
            return;
        }
        impl_->connected[idx] = false;
        if (channel == TransportChannel::OpenHaylouControlRfcomm) {
            impl_->stale_spp_flag = true;
        } else if (channel == TransportChannel::JieliRcspSpp) {
            impl_->stale_spp_flag = false;
            impl_->rcsp_authenticated = false;
        }
        cb = impl_->state_cb;
    }
    if (cb) {
        cb(channel, false, "Simulated Haylou disconnected");
    }
}

bool SimulatedS40Transport::is_connected(TransportChannel channel) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto idx = static_cast<size_t>(channel);
    return idx < std::size(impl_->connected) && impl_->connected[idx];
}

Result<void> SimulatedS40Transport::prime_rcsp_spp_slot(std::string_view /*device_address*/) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->stale_spp_flag = false;
    return Result<void>::success();
}

Result<void> SimulatedS40Transport::write(TransportChannel channel, std::span<const uint8_t> data) {
    TransportRxCallback rx;
    std::vector<std::vector<uint8_t>> outbound_packets;
    TransportChannel rx_channel = channel;

    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        const auto idx = static_cast<size_t>(channel);
        if (idx >= std::size(impl_->connected) || !impl_->connected[idx]) {
            return Result<void>::failure(ErrorCode::NotConnected, "Simulated channel not connected");
        }
        rx = impl_->rx_cb;

        if (channel == TransportChannel::OpenHaylouControlRfcomm) {
            impl_->control_framer.push_bytes(data);
            while (auto frame = impl_->control_framer.pop_frame()) {
                std::vector<std::vector<uint8_t>> events;
                auto resp = impl_->handle_control_frame(*frame, events);
                if (!resp.empty()) {
                    outbound_packets.push_back(std::move(resp));
                }
                for (auto& ev : events) {
                    outbound_packets.push_back(std::move(ev));
                }
            }
        } else if (channel == TransportChannel::PhonGatt) {
            impl_->handle_phon_gatt_frame(data, outbound_packets);
        } else if (channel == TransportChannel::PhonOta) {
            impl_->handle_phon_ota_stream_chunk(data, outbound_packets);
            rx_channel = TransportChannel::PhonGatt;
        } else {
            impl_->handle_rcsp_chunk(data, outbound_packets);
        }
    }

    if (rx) {
        for (const auto& pkt : outbound_packets) {
            rx(rx_channel, pkt);
        }
    }
    return Result<void>::success();
}

void SimulatedS40Transport::set_rx_callback(TransportRxCallback cb) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->rx_cb = std::move(cb);
}

void SimulatedS40Transport::set_state_callback(TransportStateCallback cb) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->state_cb = std::move(cb);
}

void SimulatedS40Transport::set_simulate_stale_spp_slot_bug(bool require_priming) noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->require_spp_priming = require_priming;
    if (require_priming) {
        impl_->stale_spp_flag = true;
    }
}

void SimulatedS40Transport::set_simulate_phon_capabilities_unknown_op(bool unknown_op) noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->simulate_phon_caps_unknown_op = unknown_op;
}

void SimulatedS40Transport::set_simulated_crash_dump(std::span<const uint8_t> raw_dump) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->phon_crash_dump.assign(raw_dump.begin(), raw_dump.end());
}

void SimulatedS40Transport::set_simulated_uac_active(bool active, uint32_t sample_rate_hz) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (active) {
        impl_->phon_active_codec = 7u; // UAC_PCM
        impl_->phon_sample_rate_hz = (sample_rate_hz >= 44100u && sample_rate_hz <= 96000u)
            ? sample_rate_hz
            : 48000u;
        impl_->phon_charging_flags |= 0x02u; // USB VBUS attached
    } else {
        impl_->phon_active_codec = (impl_->phon_audio_mode == PhonAudioMode::ClassicLdac) ? 3u : 2u;
        impl_->phon_sample_rate_hz = (impl_->phon_audio_mode == PhonAudioMode::ClassicLdac) ? 96000u : 48000u;
        impl_->phon_charging_flags &= static_cast<uint8_t>(~0x02u);
    }
}

std::array<uint8_t, 16> SimulatedS40Transport::phon_auracast_broadcast_code() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->phon_auracast_bcode;
}

void SimulatedS40Transport::set_battery_levels(
    uint8_t single_pct,
    uint8_t left_pct,
    uint8_t right_pct,
    uint8_t case_pct) {
    TransportRxCallback rx;
    std::vector<uint8_t> phon_evt;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->profile.capabilities.supports_single_battery) {
            impl_->hw.battery.single_percent = std::min<uint8_t>(single_pct, 100u);
        }
        impl_->hw.battery.left_percent = std::min<uint8_t>(left_pct, 100u);
        impl_->hw.battery.right_percent = std::min<uint8_t>(right_pct, 100u);
        impl_->hw.battery.case_percent = std::min<uint8_t>(case_pct, 100u);
        if (impl_->connected[static_cast<size_t>(TransportChannel::PhonGatt)]) {
            rx = impl_->rx_cb;
            const uint8_t bat = impl_->hw.battery.single_percent.value_or(
                impl_->hw.battery.left_percent.value_or(85));
            std::vector<uint8_t> body{bat};
            Impl::wr_le16(body, impl_->phon_battery_mv);
            body.push_back(impl_->phon_charging_flags);
            phon_evt = impl_->make_phon_event(0x02u, body);
        }
    }
    if (rx && !phon_evt.empty()) {
        rx(TransportChannel::PhonGatt, phon_evt);
    }
}

void SimulatedS40Transport::set_charging_states(bool left_charging, bool right_charging, bool case_charging) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->hw.battery.left_charging = left_charging;
    impl_->hw.battery.right_charging = right_charging;
    impl_->hw.battery.case_charging = case_charging;
}

void SimulatedS40Transport::set_wearing_state(bool wearing) {
    TransportRxCallback rx;
    std::vector<uint8_t> resp;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->hw.wearing_active = wearing;
        if (impl_->connected[static_cast<size_t>(TransportChannel::OpenHaylouControlRfcomm)]) {
            rx = impl_->rx_cb;
            const std::array<uint8_t, 3> tuple = {0x02u, wire::RunOrdWearStatus, static_cast<uint8_t>(wearing ? 1u : 0u)};
            resp = encode_response_frame(wire::GetRunInfo, 0x00u, impl_->last_rx_seq, tuple);
        }
    }
    if (rx && !resp.empty()) {
        rx(TransportChannel::OpenHaylouControlRfcomm, resp);
    }
}

void SimulatedS40Transport::simulate_hardware_anc_button_cycle() {
    TransportRxCallback rx;
    std::vector<uint8_t> event_frame;
    std::vector<uint8_t> phon_evt;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        switch (impl_->hw.anc_mode) {
            case AncMode::Off:
                impl_->hw.anc_mode = AncMode::AncOn;
                break;
            case AncMode::AncOn:
                impl_->hw.anc_mode = AncMode::Transparency;
                break;
            default:
                impl_->hw.anc_mode = AncMode::Off;
                break;
        }
        const uint8_t ev_seq = static_cast<uint8_t>(impl_->last_rx_seq + 1u);
        event_frame = encode_unsolicited_event(
            ev_seq,
            wire::EventOrdAncMode,
            static_cast<uint8_t>(impl_->hw.anc_mode));
        if (impl_->connected[static_cast<size_t>(TransportChannel::OpenHaylouControlRfcomm)]) {
            rx = impl_->rx_cb;
        }
        if (impl_->connected[static_cast<size_t>(TransportChannel::PhonGatt)]) {
            rx = impl_->rx_cb;
            const std::array<uint8_t, 3> body{
                impl_->phon_anc_wire(),
                impl_->phon_anc_depth_wire(),
                static_cast<uint8_t>(impl_->hw.wind_noise_reduction ? 1u : 0u)
            };
            phon_evt = impl_->make_phon_event(0x03u, body);
        }
    }
    if (rx && !event_frame.empty() && is_connected(TransportChannel::OpenHaylouControlRfcomm)) {
        rx(TransportChannel::OpenHaylouControlRfcomm, event_frame);
    }
    if (rx && !phon_evt.empty() && is_connected(TransportChannel::PhonGatt)) {
        rx(TransportChannel::PhonGatt, phon_evt);
    }
}

DeviceState SimulatedS40Transport::snapshot_hardware_state() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->hw;
}

uint8_t SimulatedS40Transport::phon_active_bank() const noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->phon_active_bank;
}

} // namespace phon
