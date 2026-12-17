/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/device_registry.hpp"
#include "phon/protocol.hpp"
#include "phon/rcsp_ota.hpp"
#include "phon/transport.hpp"
#include "phon/types.hpp"
#include "phon/ufw.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>

namespace phon {

using StateChangedCallback = std::function<void(const DeviceState&)>;

class OpenHaylouClient {
public:
    explicit OpenHaylouClient(std::shared_ptr<ITransport> transport = nullptr);
    ~OpenHaylouClient();

    OpenHaylouClient(const OpenHaylouClient&) = delete;
    OpenHaylouClient& operator=(const OpenHaylouClient&) = delete;

    void set_transport(std::shared_ptr<ITransport> transport);
    [[nodiscard]] std::shared_ptr<ITransport> transport() const;

    void set_state_changed_callback(StateChangedCallback cb);

    // Reactive seamlessness: fast background reconnect & optimistic state projection (F5)
    void set_reconnect_policy(ReconnectPolicy policy);
    [[nodiscard]] ReconnectPolicy reconnect_policy() const;
    void set_optimistic_updates(bool enabled);
    [[nodiscard]] bool optimistic_updates_enabled() const;
    void trigger_reconnect();

    // Connects control session (0000fd3d-..., with automatic fallback UUID for T021) and performs initial S40/model sync
    [[nodiscard]] Result<void> connect(
        std::string_view device_address = kRedactedMacPlaceholder,
        ModelId model_hint = ModelId::S40,
        bool auto_sync = true);

    // Non-blocking background connect (returns immediately; delivers state transitions via StateChangedCallback)
    void connect_async(
        std::string_view device_address = kRedactedMacPlaceholder,
        ModelId model_hint = ModelId::S40,
        bool auto_sync = true);

    // One-call connection to built-in SimulatedOpenHaylouTransport / SimulatedPhonTransport for live UI/testing
    [[nodiscard]] Result<void> connect_simulated_phon(bool auto_sync = true);
    [[nodiscard]] Result<void> connect_simulated_s40(bool auto_sync = true);
    [[nodiscard]] Result<void> connect_simulated_model(ModelId model, bool auto_sync = true);
    [[nodiscard]] Result<void> connect_simulated_pid(uint16_t pid, bool auto_sync = true);

    void disconnect();
    void set_adapter_available(bool available);
    [[nodiscard]] bool adapter_available() const;
    [[nodiscard]] bool is_connected() const;

    [[nodiscard]] DeviceState state() const;
    [[nodiscard]] DeviceProfile profile() const;
    [[nodiscard]] DeviceCapabilities capabilities() const;

    // Synchronizes device info (0x02), all run-info attributes (0x09), ANC depth (0xF3/0x000B), and EQ preset (0xF3/0x0007)
    [[nodiscard]] Result<DeviceState> sync_full_state();

    // Device Info & System Controls
    [[nodiscard]] Result<void> refresh_battery();
    [[nodiscard]] Result<void> set_bluetooth_name(std::string_view utf8_name);
    [[nodiscard]] Result<void> find_device(bool ring);
    [[nodiscard]] Result<void> set_auto_off_timer(uint16_t minutes);
    [[nodiscard]] Result<void> set_wear_detection(bool enabled);
    [[nodiscard]] Result<void> factory_reset();

    // ANC & Ambient Controls
    [[nodiscard]] Result<void> set_anc_mode(AncMode mode);
    [[nodiscard]] Result<void> set_anc_depth(AncDepthLevel depth);
    [[nodiscard]] Result<void> set_wind_noise_reduction(bool enabled);

    // Equalizer & Sound Market
    [[nodiscard]] Result<void> set_eq_preset(EqPreset preset);
    [[nodiscard]] Result<void> set_custom_eq(const CustomEqConfig& eq);
    [[nodiscard]] Result<void> set_sound_market_preset(SoundMarketPreset preset);
    [[nodiscard]] Result<void> send_sound_market_data(std::span<const uint8_t> payload);

    // Audio Modes, Connectivity & Gestures
    [[nodiscard]] Result<void> set_ldac(bool enabled);
    [[nodiscard]] Result<void> set_spatial_audio(SpatialAudioMode mode, SpatialAudioScene scene = SpatialAudioScene::Music);
    [[nodiscard]] Result<void> set_game_mode(bool enabled);
    [[nodiscard]] Result<void> set_multipoint(bool enabled);
    [[nodiscard]] Result<std::vector<ConnectedPeer>> refresh_connected_peers();
    [[nodiscard]] Result<void> set_touch_gesture(const TouchGestureMapping& mapping);
    [[nodiscard]] Result<void> set_touch_gesture(
        bool right_side,
        TouchGestureTrigger trigger,
        TouchGestureAction action);
    [[nodiscard]] Result<void> set_touch_sleep_mode(bool enabled);

    // Raw command escape hatch (returns decoded response frame)
    [[nodiscard]] Result<OpenHaylouFrame> send_command(
        uint8_t opcode,
        std::span<const uint8_t> payload = {},
        uint32_t timeout_ms = 3000);

    // JieLi .ufw verification & RCSP OTA execution (primes 00001101 SPP slot automatically before RcspAuth!)
    [[nodiscard]] Result<OtaProgress> run_rcsp_ota(
        std::span<const uint8_t> ufw_bytes,
        OtaProgressCallback on_progress = nullptr,
        uint32_t timeout_ms = 300000);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace phon

#endif // __cplusplus
