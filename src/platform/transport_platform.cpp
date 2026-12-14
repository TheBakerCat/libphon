/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/transport.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#if defined(__linux__) && !defined(__ANDROID__)
#include <sys/socket.h>
#include <unistd.h>
// Minimal BlueZ RFCOMM definitions so builds succeed even without libbluetooth-dev headers installed
#ifndef AF_BLUETOOTH
#define AF_BLUETOOTH 31
#endif
#ifndef BTPROTO_RFCOMM
#define BTPROTO_RFCOMM 3
#endif
namespace {
struct PhonBdAddr {
    uint8_t b[6];
} __attribute__((packed));
struct PhonSockAddrRc {
    sa_family_t rc_family;
    PhonBdAddr rc_bdaddr;
    uint8_t rc_channel;
};
} // namespace
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2bth.h>
#endif

namespace phon {

Result<void> ITransport::prime_rcsp_spp_slot(std::string_view device_address) {
    // Default implementation: open 00001101 SPP for 150 ms and close with 1000 ms settle
    // so S40's async (3, 8, 1) SPP_USER_ST_DISCONN -> 0x0400b3e8 retires completely before otaSocket connects.
    auto r = connect(TransportChannel::JieliRcspSpp, device_address, kJieliRcspSppUuid);
    if (!r.ok()) {
        return r;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    disconnect(TransportChannel::JieliRcspSpp);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return Result<void>::success();
}

CallbackTransport::CallbackTransport(Hooks hooks)
    : hooks_(std::move(hooks)) {}

Result<void> CallbackTransport::connect(
    TransportChannel channel,
    std::string_view device_address,
    std::string_view service_uuid) {
    if (!hooks_.connect_fn) {
        return Result<void>::failure(ErrorCode::TransportError, "CallbackTransport missing connect hook");
    }
    auto res = hooks_.connect_fn(channel, device_address, service_uuid);
    if (res.ok()) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        const auto idx = static_cast<size_t>(channel);
        if (idx < std::size(ch_connected_)) {
            ch_connected_[idx] = true;
        }
    }
    return res;
}

void CallbackTransport::disconnect(TransportChannel channel) {
    {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        const auto idx = static_cast<size_t>(channel);
        if (idx < std::size(ch_connected_)) {
            ch_connected_[idx] = false;
        }
    }
    if (hooks_.disconnect_fn) {
        hooks_.disconnect_fn(channel);
    }
}

bool CallbackTransport::is_connected(TransportChannel channel) const {
    if (hooks_.is_connected_fn) {
        return hooks_.is_connected_fn(channel);
    }
    std::lock_guard<std::mutex> lock(cb_mutex_);
    const auto idx = static_cast<size_t>(channel);
    return idx < std::size(ch_connected_) && ch_connected_[idx];
}

Result<void> CallbackTransport::prime_rcsp_spp_slot(std::string_view device_address) {
    if (hooks_.prime_spp_fn) {
        return hooks_.prime_spp_fn(device_address);
    }
    return ITransport::prime_rcsp_spp_slot(device_address);
}

Result<void> CallbackTransport::write(TransportChannel channel, std::span<const uint8_t> data) {
    if (!hooks_.write_fn) {
        return Result<void>::failure(ErrorCode::TransportError, "CallbackTransport missing write hook");
    }
    return hooks_.write_fn(channel, data);
}

void CallbackTransport::set_rx_callback(TransportRxCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    rx_cb_ = std::move(cb);
}

void CallbackTransport::set_state_callback(TransportStateCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    state_cb_ = std::move(cb);
}

void CallbackTransport::deliver_rx(TransportChannel channel, std::span<const uint8_t> bytes) {
    TransportRxCallback cb;
    {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        cb = rx_cb_;
    }
    if (cb) {
        cb(channel, bytes);
    }
}

void CallbackTransport::deliver_state(TransportChannel channel, bool connected, std::string_view reason) {
    TransportStateCallback cb;
    {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        const auto idx = static_cast<size_t>(channel);
        if (idx < 4u) {
            ch_connected_[idx] = connected;
        }
        cb = state_cb_;
    }
    if (cb) {
        cb(channel, connected, reason);
    }
}

namespace {

[[maybe_unused]] bool parse_bt_mac_bytes(std::string_view text, std::array<uint8_t, 6>& out_be) noexcept {
    if (text.size() != 17u) {
        return false;
    }
    for (size_t i = 0; i < 6u; ++i) {
        const size_t pos = i * 3u;
        if (i < 5u && text[pos + 2] != ':') {
            return false;
        }
        char hex[3] = {text[pos], text[pos + 1], '\0'};
        char* end = nullptr;
        const unsigned long val = std::strtoul(hex, &end, 16);
        if (end != hex + 2 || val > 0xFFul) {
            return false;
        }
        out_be[i] = static_cast<uint8_t>(val);
    }
    return true;
}

#if defined(__linux__) && !defined(__ANDROID__)

class LinuxBluezRfcommTransport final : public ITransport {
public:
    ~LinuxBluezRfcommTransport() override {
        disconnect(TransportChannel::OpenHaylouControlRfcomm);
        disconnect(TransportChannel::JieliRcspSpp);
    }

    std::string backend_name() const override { return "LinuxBluezRfcommTransport"; }

    Result<void> connect(TransportChannel channel, std::string_view device_address, std::string_view /*service_uuid*/) override {
        const size_t idx = static_cast<size_t>(channel);
        if (idx >= 2u) {
            return Result<void>::failure(ErrorCode::UnsupportedFeature, "Channel unsupported by BlueZ RFCOMM socket");
        }
        std::array<uint8_t, 6> mac_be{};
        if (!parse_bt_mac_bytes(device_address, mac_be)) {
            return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Bluetooth MAC format");
        }

        disconnect(channel);

        const int fd = ::socket(AF_BLUETOOTH, SOCK_STREAM, BTPROTO_RFCOMM);
        if (fd < 0) {
            return Result<void>::failure(ErrorCode::TransportError, "Failed creating AF_BLUETOOTH RFCOMM socket");
        }

        PhonSockAddrRc addr{};
        addr.rc_family = AF_BLUETOOTH;
        // BlueZ bdaddr_t is little-endian (reversed byte order)
        for (size_t i = 0; i < 6u; ++i) {
            addr.rc_bdaddr.b[i] = mac_be[5u - i];
        }
        // S40 VERIFIED SDP layout: channel 10 for FD3D control, channel 1 for RCSP 00001101
        addr.rc_channel = (channel == TransportChannel::OpenHaylouControlRfcomm) ? 10u : 1u;

        if (::connect(fd, reinterpret_cast<const struct sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(fd);
            return Result<void>::failure(ErrorCode::TransportError, "BlueZ RFCOMM connect failed");
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            fds_[idx] = fd;
            running_[idx] = true;
            readers_[idx] = std::thread([this, channel, idx, fd]() { reader_loop(channel, idx, fd); });
        }
        // Physical S40 requires ~1500 ms post-RFCOMM staging before accepting vendor AA BB CC frames (docs/CONNECTION.md)
        if (channel == TransportChannel::OpenHaylouControlRfcomm) {
            for (int slice = 0; slice < 30 && running_[idx].load(); ++slice) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_[idx].load() || fds_[idx] < 0) {
                return Result<void>::failure(ErrorCode::Cancelled, "Disconnected during RFCOMM staging");
            }
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_[idx].load() || fds_[idx] < 0) {
                return Result<void>::failure(ErrorCode::Cancelled, "Disconnected during RFCOMM connect");
            }
        }
        notify_state(channel, true, "Connected");
        return Result<void>::success();
    }

    void disconnect(TransportChannel channel) override {
        const size_t idx = static_cast<size_t>(channel);
        if (idx >= 2u) {
            return;
        }
        std::thread to_join;
        bool was_open = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_[idx] = false;
            if (fds_[idx] >= 0) {
                ::shutdown(fds_[idx], SHUT_RDWR);
                ::close(fds_[idx]);
                fds_[idx] = -1;
                was_open = true;
            }
            if (readers_[idx].joinable()) {
                to_join = std::move(readers_[idx]);
            }
        }
        if (to_join.joinable()) {
            to_join.join();
        }
        if (was_open) {
            notify_state(channel, false, "Disconnected");
        }
    }

    bool is_connected(TransportChannel channel) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const size_t idx = static_cast<size_t>(channel);
        return idx < 2u && fds_[idx] >= 0 && running_[idx];
    }

    Result<void> write(TransportChannel channel, std::span<const uint8_t> data) override {
        int fd = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const size_t idx = static_cast<size_t>(channel);
            if (idx < 2u) {
                fd = fds_[idx];
            }
        }
        if (fd < 0) {
            return Result<void>::failure(ErrorCode::NotConnected, "RFCOMM socket not open");
        }
        size_t sent = 0;
        while (sent < data.size()) {
            const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, 0);
            if (n <= 0) {
                return Result<void>::failure(ErrorCode::TransportError, "BlueZ RFCOMM send failed");
            }
            sent += static_cast<size_t>(n);
        }
        return Result<void>::success();
    }

    void set_rx_callback(TransportRxCallback cb) override {
        std::lock_guard<std::mutex> lock(mutex_);
        rx_cb_ = std::move(cb);
    }

    void set_state_callback(TransportStateCallback cb) override {
        std::lock_guard<std::mutex> lock(mutex_);
        state_cb_ = std::move(cb);
    }

private:
    void reader_loop(TransportChannel channel, size_t idx, int fd) {
        uint8_t buf[1024];
        while (running_[idx]) {
            const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            TransportRxCallback cb;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                cb = rx_cb_;
            }
            if (cb) {
                cb(channel, std::span<const uint8_t>(buf, static_cast<size_t>(n)));
            }
        }
        running_[idx].store(false);
        notify_state(channel, false, "Remote peer closed RFCOMM stream");
    }

    void notify_state(TransportChannel ch, bool conn, std::string_view reason) {
        TransportStateCallback cb;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cb = state_cb_;
        }
        if (cb) {
            cb(ch, conn, reason);
        }
    }

    mutable std::mutex mutex_;
    int fds_[2] = {-1, -1};
    std::atomic<bool> running_[2] = {false, false};
    std::thread readers_[2];
    TransportRxCallback rx_cb_;
    TransportStateCallback state_cb_;
};

#elif defined(_WIN32)

class WindowsWinsockRfcommTransport final : public ITransport {
public:
    WindowsWinsockRfcommTransport() {
        WSADATA wsa{};
        (void)WSAStartup(MAKEWORD(2, 2), &wsa);
    }

    ~WindowsWinsockRfcommTransport() override {
        disconnect(TransportChannel::OpenHaylouControlRfcomm);
        disconnect(TransportChannel::JieliRcspSpp);
        WSACleanup();
    }

    std::string backend_name() const override { return "WindowsWinsockRfcommTransport"; }

    Result<void> connect(TransportChannel channel, std::string_view device_address, std::string_view service_uuid) override {
        const size_t idx = static_cast<size_t>(channel);
        if (idx >= 2u) {
            return Result<void>::failure(ErrorCode::UnsupportedFeature, "Unsupported channel on Winsock AF_BTH");
        }
        std::array<uint8_t, 6> mac_be{};
        if (!parse_bt_mac_bytes(device_address, mac_be)) {
            return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid Bluetooth MAC format");
        }

        disconnect(channel);

        SOCKET s = ::socket(AF_BTH, SOCK_STREAM, BTHPROTO_RFCOMM);
        if (s == INVALID_SOCKET) {
            return Result<void>::failure(ErrorCode::TransportError, "Winsock AF_BTH socket creation failed");
        }

        SOCKADDR_BTH bth{};
        bth.addressFamily = AF_BTH;
        BTH_ADDR addr_val = 0;
        for (uint8_t b : mac_be) {
            addr_val = (addr_val << 8u) | b;
        }
        bth.btAddr = addr_val;
        bth.port = BT_PORT_ANY;

        // Standard Bluetooth Base UUID: XXXXXXXX-0000-1000-8000-00805F9B34FB
        const uint32_t short_uuid = (service_uuid.find("1101") != std::string_view::npos) ? 0x00001101u : 0x0000FD3Du;
        bth.serviceClassId.Data1 = short_uuid;
        bth.serviceClassId.Data2 = 0x0000;
        bth.serviceClassId.Data3 = 0x1000;
        const std::array<uint8_t, 8> tail = {0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB};
        std::memcpy(bth.serviceClassId.Data4, tail.data(), 8);

        if (::connect(s, reinterpret_cast<const sockaddr*>(&bth), sizeof(bth)) == SOCKET_ERROR) {
            ::closesocket(s);
            return Result<void>::failure(ErrorCode::TransportError, "Winsock AF_BTH RFCOMM connect failed");
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            socks_[idx] = s;
            running_[idx] = true;
            readers_[idx] = std::thread([this, channel, idx, s]() { reader_loop(channel, idx, s); });
        }
        // Physical S40 requires ~1500 ms post-RFCOMM staging before accepting vendor AA BB CC frames (docs/CONNECTION.md)
        if (channel == TransportChannel::OpenHaylouControlRfcomm) {
            for (int slice = 0; slice < 30 && running_[idx].load(); ++slice) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_[idx].load() || socks_[idx] == INVALID_SOCKET) {
                return Result<void>::failure(ErrorCode::Cancelled, "Disconnected during RFCOMM staging");
            }
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_[idx].load() || socks_[idx] == INVALID_SOCKET) {
                return Result<void>::failure(ErrorCode::Cancelled, "Disconnected during RFCOMM connect");
            }
        }
        notify_state(channel, true, "Connected");
        return Result<void>::success();
    }

    void disconnect(TransportChannel channel) override {
        const size_t idx = static_cast<size_t>(channel);
        if (idx >= 2u) {
            return;
        }
        std::thread to_join;
        bool was_open = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_[idx] = false;
            if (socks_[idx] != INVALID_SOCKET) {
                ::shutdown(socks_[idx], SD_BOTH);
                ::closesocket(socks_[idx]);
                socks_[idx] = INVALID_SOCKET;
                was_open = true;
            }
            if (readers_[idx].joinable()) {
                to_join = std::move(readers_[idx]);
            }
        }
        if (to_join.joinable()) {
            to_join.join();
        }
        if (was_open) {
            notify_state(channel, false, "Disconnected");
        }
    }

    bool is_connected(TransportChannel channel) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const size_t idx = static_cast<size_t>(channel);
        return idx < 2u && socks_[idx] != INVALID_SOCKET && running_[idx];
    }

    Result<void> write(TransportChannel channel, std::span<const uint8_t> data) override {
        SOCKET s = INVALID_SOCKET;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const size_t idx = static_cast<size_t>(channel);
            if (idx < 2u) {
                s = socks_[idx];
            }
        }
        if (s == INVALID_SOCKET) {
            return Result<void>::failure(ErrorCode::NotConnected, "Winsock AF_BTH socket not open");
        }
        size_t sent = 0;
        while (sent < data.size()) {
            const int n = ::send(s, reinterpret_cast<const char*>(data.data() + sent), static_cast<int>(data.size() - sent), 0);
            if (n <= 0) {
                return Result<void>::failure(ErrorCode::TransportError, "Winsock AF_BTH send failed");
            }
            sent += static_cast<size_t>(n);
        }
        return Result<void>::success();
    }

    void set_rx_callback(TransportRxCallback cb) override {
        std::lock_guard<std::mutex> lock(mutex_);
        rx_cb_ = std::move(cb);
    }

    void set_state_callback(TransportStateCallback cb) override {
        std::lock_guard<std::mutex> lock(mutex_);
        state_cb_ = std::move(cb);
    }

private:
    void reader_loop(TransportChannel channel, size_t idx, SOCKET s) {
        uint8_t buf[1024];
        while (running_[idx]) {
            const int n = ::recv(s, reinterpret_cast<char*>(buf), sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            TransportRxCallback cb;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                cb = rx_cb_;
            }
            if (cb) {
                cb(channel, std::span<const uint8_t>(buf, static_cast<size_t>(n)));
            }
        }
        running_[idx].store(false);
        notify_state(channel, false, "Remote peer closed Winsock RFCOMM stream");
    }

    void notify_state(TransportChannel ch, bool conn, std::string_view reason) {
        TransportStateCallback cb;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cb = state_cb_;
        }
        if (cb) {
            cb(ch, conn, reason);
        }
    }

    mutable std::mutex mutex_;
    SOCKET socks_[2] = {INVALID_SOCKET, INVALID_SOCKET};
    std::atomic<bool> running_[2] = {false, false};
    std::thread readers_[2];
    TransportRxCallback rx_cb_;
    TransportStateCallback state_cb_;
};

#else

// macOS (IOBluetooth ObjC++ bridge), iOS (CoreBluetooth/ExternalAccessory), and Android (BluetoothSocket JNI)
// inject platform socket streams through CallbackTransport / phon_transport_create_callbacks().
class HostCallbackRequiredTransport final : public ITransport {
public:
    std::string backend_name() const override { return "HostPlatformAdapterRequired"; }

    Result<void> connect(TransportChannel, std::string_view, std::string_view) override {
        return Result<void>::failure(
            ErrorCode::TransportError,
            "On Apple/Android platforms, bind IOBluetooth/CoreBluetooth/BluetoothSocket via CallbackTransport or use SimulatedS40Transport");
    }

    void disconnect(TransportChannel) override {}
    bool is_connected(TransportChannel) const override { return false; }

    Result<void> write(TransportChannel, std::span<const uint8_t>) override {
        return Result<void>::failure(ErrorCode::NotConnected, "No host Bluetooth adapter bound");
    }

    void set_rx_callback(TransportRxCallback cb) override {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        rx_cb_ = std::move(cb);
    }
    void set_state_callback(TransportStateCallback cb) override {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        state_cb_ = std::move(cb);
    }

private:
    mutable std::mutex cb_mutex_;
    TransportRxCallback rx_cb_;
    TransportStateCallback state_cb_;
};

#endif

} // namespace

std::unique_ptr<ITransport> create_platform_rfcomm_transport() {
#if defined(__linux__) && !defined(__ANDROID__)
    return std::make_unique<LinuxBluezRfcommTransport>();
#elif defined(_WIN32)
    return std::make_unique<WindowsWinsockRfcommTransport>();
#else
    return std::make_unique<HostCallbackRequiredTransport>();
#endif
}

} // namespace phon
