/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/device_registry.hpp"
#include "phon/types.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

enum class TransportChannel : uint8_t {
    OpenHaylouControlRfcomm = 0, // UUID 0000fd3d-0000-1000-8000-00805f9b34fb (Classic SPP ch 10 on S40)
    JieliRcspSpp = 1,        // UUID 00001101-0000-1000-8000-00805f9b34fb (OTA session)
    JieliRcspBle = 2,        // GATT AE00 / AE01 / AE02
    PhonGatt = 3,       // S40 Phon command/telemetry characteristic (...0002/...0003)
    PhonOta = 4,        // S40 Phon raw OTA stream characteristic (...0004)
};

using TransportRxCallback = std::function<void(TransportChannel channel, std::span<const uint8_t> bytes)>;
using TransportStateCallback = std::function<void(TransportChannel channel, bool connected, std::string_view reason)>;

class ITransport {
public:
    virtual ~ITransport() = default;

    [[nodiscard]] virtual std::string backend_name() const = 0;
    [[nodiscard]] virtual Result<void> connect(TransportChannel channel, std::string_view device_address, std::string_view service_uuid) = 0;
    virtual void disconnect(TransportChannel channel) = 0;
    [[nodiscard]] virtual bool is_connected(TransportChannel channel) const = 0;

    // Firmware RCSP SPP Slot Priming (VERIFIED fix for GetTargetInfoCmd 0x03 & 0xE5 SPP state):
    // Opens RFCOMM SPP 00001101 for ~150 ms and closes (~1000 ms settle) while keeping FD3D open and silent,
    // clearing stale firmware _DAT_00441550 + 0x1b and retiring async SPP_USER_ST_DISCONN before RcspAuth.
    [[nodiscard]] virtual Result<void> prime_rcsp_spp_slot(std::string_view device_address);

    [[nodiscard]] virtual Result<void> write(TransportChannel channel, std::span<const uint8_t> data) = 0;

    virtual void set_rx_callback(TransportRxCallback cb) = 0;
    virtual void set_state_callback(TransportStateCallback cb) = 0;
};

// Pluggable callback-based transport for Android BluetoothSocket JNI, iOS CoreBluetooth/ExternalAccessory, or custom bridges.
class CallbackTransport final : public ITransport {
public:
    struct Hooks {
        std::string name = "CallbackTransport";
        std::function<Result<void>(TransportChannel, std::string_view, std::string_view)> connect_fn;
        std::function<void(TransportChannel)> disconnect_fn;
        std::function<bool(TransportChannel)> is_connected_fn;
        std::function<Result<void>(std::string_view)> prime_spp_fn;
        std::function<Result<void>(TransportChannel, std::span<const uint8_t>)> write_fn;
    };

    explicit CallbackTransport(Hooks hooks);

    [[nodiscard]] std::string backend_name() const override { return hooks_.name; }
    [[nodiscard]] Result<void> connect(TransportChannel channel, std::string_view device_address, std::string_view service_uuid) override;
    void disconnect(TransportChannel channel) override;
    [[nodiscard]] bool is_connected(TransportChannel channel) const override;
    [[nodiscard]] Result<void> prime_rcsp_spp_slot(std::string_view device_address) override;
    [[nodiscard]] Result<void> write(TransportChannel channel, std::span<const uint8_t> data) override;

    void set_rx_callback(TransportRxCallback cb) override;
    void set_state_callback(TransportStateCallback cb) override;

    // Invoked by platform host (JNI / Swift / ObjC++) when bytes or connection events arrive:
    void deliver_rx(TransportChannel channel, std::span<const uint8_t> bytes);
    void deliver_state(TransportChannel channel, bool connected, std::string_view reason = {});

private:
    Hooks hooks_;
    mutable std::mutex cb_mutex_;
    TransportRxCallback rx_cb_;
    TransportStateCallback state_cb_;
    bool ch_connected_[5] = {};
};

// Platform native RFCOMM transport factory (Linux BlueZ AF_BLUETOOTH, Windows Winsock AF_BTH, macOS IOBluetooth C hook)
[[nodiscard]] std::unique_ptr<ITransport> create_platform_rfcomm_transport();

// Built-in deterministic Haylou hardware simulator (S40 Over-Ear + any official TWS / Open-Ear model)
// speaking genuine AA BB CC ... DD EE FF and JieLi RCSP FE DC BA ... EF + RcspAuth wire frames!
class SimulatedS40Transport final : public ITransport {
public:
    SimulatedS40Transport();
    explicit SimulatedS40Transport(ModelId model);
    static std::shared_ptr<SimulatedS40Transport> for_pid(uint16_t pid);
    ~SimulatedS40Transport() override;

    [[nodiscard]] ModelId simulated_model() const noexcept;
    [[nodiscard]] std::string backend_name() const override { return "SimulatedOpenHaylouTransport"; }
    [[nodiscard]] Result<void> connect(TransportChannel channel, std::string_view device_address, std::string_view service_uuid) override;
    void disconnect(TransportChannel channel) override;
    [[nodiscard]] bool is_connected(TransportChannel channel) const override;
    [[nodiscard]] Result<void> prime_rcsp_spp_slot(std::string_view device_address) override;
    [[nodiscard]] Result<void> write(TransportChannel channel, std::span<const uint8_t> data) override;

    void set_rx_callback(TransportRxCallback cb) override;
    void set_state_callback(TransportStateCallback cb) override;

    // Test & UI simulation inspection/injection helpers
    void set_simulate_stale_spp_slot_bug(bool require_priming) noexcept;
    void set_simulate_phon_capabilities_unknown_op(bool unknown_op) noexcept;
    void set_simulated_crash_dump(std::span<const uint8_t> raw_dump);
    void set_simulated_uac_active(bool active, uint32_t sample_rate_hz = 48000u);
    [[nodiscard]] std::array<uint8_t, 16> phon_auracast_broadcast_code() const;
    void set_battery_levels(uint8_t single_pct, uint8_t left_pct, uint8_t right_pct, uint8_t case_pct);
    void set_charging_states(bool left_charging, bool right_charging, bool case_charging);
    void set_wearing_state(bool wearing);
    void simulate_hardware_anc_button_cycle();
    [[nodiscard]] DeviceState snapshot_hardware_state() const;
    [[nodiscard]] uint8_t phon_active_bank() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

using SimulatedOpenHaylouTransport = SimulatedS40Transport;
using SimulatedPhonTransport = SimulatedS40Transport;

} // namespace phon

#endif // __cplusplus
