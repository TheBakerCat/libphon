/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/client.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>

namespace phon {

// Ironclad zero-deadlock invariant:
// `mutex` is a strict LEAF lock. NEVER call any `ITransport` method or invoke any user callback
// (`state_cb`, `on_progress`) while `mutex` is held, and NEVER invoke `state_cb` while
// `request_in_flight` is owned by the current thread.
struct OpenHaylouClient::Impl {
    mutable std::mutex mutex;
    std::condition_variable cv;     // Signals inbound frames, state changes, or teardown
    std::condition_variable req_cv; // Serializes FIFO in-flight requests without holding a mutex across I/O

    std::shared_ptr<ITransport> transport;
    std::string current_address = std::string(kRedactedMacPlaceholder);
    DeviceProfile profile;
    DeviceState state{};
    SequenceCounter seq_counter;
    OpenHaylouStreamFramer control_framer;

    bool request_in_flight = false;
    uint64_t session_epoch = 0;
    bool run_info_supported = true;
    std::thread::id active_write_thread{};
    bool deferred_unsolicited_notify = false;
    bool ota_in_flight = false;
    bool rcsp_channel_closed = false;

    std::optional<uint8_t> waiting_opcode;
    std::optional<uint8_t> waiting_sequence;
    std::optional<OpenHaylouFrame> matched_response;
    std::deque<std::vector<uint8_t>> rcsp_rx_queue;

    StateChangedCallback state_cb;

    // Reactive seamlessness: optimistic projection & background reconnect
    bool optimistic_enabled = true;
    ReconnectPolicy reconnect_policy{};
    ModelId last_model_hint = ModelId::S40;
    bool user_disconnected = false;
    bool adapter_available = true;
    bool shutdown = false;
    bool reconnect_needed = false;
    bool reconnect_immediate = false;
    bool pending_async_connect = false;
    std::string pending_connect_addr;
    ModelId pending_connect_model = ModelId::S40;
    bool pending_connect_auto_sync = true;
    std::condition_variable bg_cv;
    std::thread bg_thread;
    bool bg_started = false;
    OpenHaylouClient* owner = nullptr;

    Impl() {
        if (const auto* s40 = DeviceRegistry::find_by_model(ModelId::S40)) {
            profile = *s40;
        }
    }

    void ensure_bg_started_locked() {
        if (bg_started || shutdown || !owner) {
            return;
        }
        bg_started = true;
        bg_thread = std::thread([this]() { bg_worker_loop(); });
    }

    void bg_worker_loop() {
        uint32_t backoff_ms = 250u;
        while (true) {
            bool do_connect = false;
            std::string addr;
            ModelId model = ModelId::S40;
            bool auto_sync = true;
            bool do_reconnect = false;

            {
                std::unique_lock<std::mutex> lock(mutex);
                bg_cv.wait(lock, [this]() {
                    return shutdown || (adapter_available && (pending_async_connect || reconnect_needed));
                });
                if (shutdown) {
                    return;
                }
                if (!adapter_available) {
                    reconnect_needed = false;
                    continue;
                }
                if (pending_async_connect) {
                    do_connect = true;
                    addr = pending_connect_addr;
                    model = pending_connect_model;
                    auto_sync = pending_connect_auto_sync;
                    pending_async_connect = false;
                    reconnect_needed = false;
                } else if (reconnect_needed) {
                    const uint32_t init_ms = std::max<uint32_t>(10u, reconnect_policy.initial_delay_ms);
                    const uint32_t max_ms = std::max<uint32_t>(init_ms, reconnect_policy.max_delay_ms);
                    if (state.reconnect_attempt == 0u) {
                        backoff_ms = init_ms;
                    }
                    const bool immediate = reconnect_immediate;
                    reconnect_immediate = false;
                    if (!immediate && backoff_ms > 0u) {
                        bg_cv.wait_for(lock, std::chrono::milliseconds(backoff_ms), [this]() {
                            return shutdown || !adapter_available || !reconnect_needed ||
                                   reconnect_immediate || pending_async_connect;
                        });
                    }
                    if (shutdown) {
                        return;
                    }
                    if (!adapter_available || !reconnect_needed || pending_async_connect) {
                        continue;
                    }
                    if (reconnect_policy.max_attempts > 0u &&
                        state.reconnect_attempt >= reconnect_policy.max_attempts) {
                        reconnect_needed = false;
                        state.connection = ConnectionState::FailedOrClosed;
                        ++state.state_revision;
                        auto snap = state;
                        auto cb = state_cb;
                        lock.unlock();
                        if (cb) { cb(snap); }
                        continue;
                    }
                    ++state.reconnect_attempt;
                    state.connection = ConnectionState::Reconnecting;
                    ++state.state_revision;
                    addr = current_address;
                    model = last_model_hint;
                    auto_sync = reconnect_policy.auto_sync_on_reconnect;
                    do_reconnect = true;
                    backoff_ms = std::min<uint32_t>(max_ms, backoff_ms * 2u);
                    auto snap = state;
                    auto cb = state_cb;
                    lock.unlock();
                    if (cb) { cb(snap); }
                }
            }

            if (do_connect && owner) {
                (void)owner->connect(addr, model, auto_sync);
                continue;
            }
            if (do_reconnect && owner) {
                auto r = owner->connect(addr, model, auto_sync);
                if (r.ok()) {
                    std::lock_guard<std::mutex> lock(mutex);
                    reconnect_needed = false;
                    state.reconnect_attempt = 0;
                } else {
                    StateChangedCallback cb;
                    DeviceState snap;
                    bool emit = false;
                    {
                        std::lock_guard<std::mutex> lock(mutex);
                        if (adapter_available && !shutdown && !user_disconnected && reconnect_policy.enabled) {
                            if (reconnect_policy.max_attempts > 0u &&
                                state.reconnect_attempt >= reconnect_policy.max_attempts) {
                                reconnect_needed = false;
                                state.connection = ConnectionState::FailedOrClosed;
                            } else {
                                state.connection = ConnectionState::Reconnecting;
                                reconnect_needed = true;
                            }
                            ++state.state_revision;
                            snap = state;
                            cb = state_cb;
                            emit = static_cast<bool>(cb);
                        } else if (!adapter_available) {
                            reconnect_needed = false;
                            state.connection = ConnectionState::Disconnected;
                        }
                    }
                    if (emit && cb) { cb(snap); }
                }
            }
        }
    }

    // Must be called OUTSIDE `mutex` so transport's internal callback mutex never nests inside `mutex`.
    void bind_transport_unlocked(const std::shared_ptr<ITransport>& tp) {
        if (!tp) {
            return;
        }
        tp->set_rx_callback([this](TransportChannel ch, std::span<const uint8_t> bytes) {
            on_transport_rx(ch, bytes);
        });
        tp->set_state_callback([this](TransportChannel ch, bool connected, std::string_view /*reason*/) {
            if (ch == TransportChannel::JieliRcspSpp || ch == TransportChannel::JieliRcspBle) {
                if (!connected) {
                    std::lock_guard<std::mutex> lock(mutex);
                    rcsp_channel_closed = true;
                }
                cv.notify_all();
                return;
            }
            if (ch != TransportChannel::OpenHaylouControlRfcomm) {
                return;
            }
            StateChangedCallback cb;
            DeviceState snap;
            bool invoke_now = false;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (connected) {
                    state.connection = ConnectionState::Connected;
                } else {
                    seq_counter.reset();
                    control_framer.reset();
                    const bool should_reconnect =
                        adapter_available && !shutdown && !user_disconnected && reconnect_policy.enabled && !current_address.empty();
                    if (should_reconnect) {
                        state.connection = ConnectionState::Reconnecting;
                        state.reconnect_attempt = 0;
                        reconnect_needed = true;
                        ensure_bg_started_locked();
                        bg_cv.notify_all();
                    } else {
                        state.connection = ConnectionState::FailedOrClosed;
                    }
                }
                ++state.state_revision;
                if (active_write_thread == std::this_thread::get_id()) {
                    deferred_unsolicited_notify = true;
                } else {
                    snap = state;
                    cb = state_cb;
                    invoke_now = static_cast<bool>(cb);
                }
            }
            cv.notify_all();
            req_cv.notify_all();
            if (invoke_now && cb) {
                cb(snap);
            }
        });
    }

    void on_transport_rx(TransportChannel ch, std::span<const uint8_t> bytes) {
        if (ch == TransportChannel::JieliRcspSpp || ch == TransportChannel::JieliRcspBle) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                rcsp_rx_queue.emplace_back(bytes.begin(), bytes.end());
            }
            cv.notify_all();
            return;
        }
        if (ch != TransportChannel::OpenHaylouControlRfcomm) { return; }

        StateChangedCallback notify_cb;
        DeviceState notify_snap;
        bool should_notify_now = false;

        {
            std::lock_guard<std::mutex> lock(mutex);
            const bool is_sync_write_reentry = (active_write_thread == std::this_thread::get_id());
            control_framer.push_bytes(bytes);
            while (auto frame = control_framer.pop_frame()) {
                if (frame->kind() == PacketKind::UnsolicitedEvent) {
                    auto applied = apply_inbound_frame_to_state(*frame, state);
                    if (applied.ok() && *applied.value) {
                        if (is_sync_write_reentry) {
                            deferred_unsolicited_notify = true;
                        } else {
                            should_notify_now = true;
                            notify_snap = state;
                            notify_cb = state_cb;
                        }
                    }
                    continue;
                }

                if (frame->kind() == PacketKind::Response) {
                    const bool seq_ok = !waiting_sequence.has_value() ||
                                        frame->sequence == *waiting_sequence ||
                                        frame->sequence == 0u;
                    const bool is_match = waiting_opcode.has_value() &&
                                          *waiting_opcode == frame->opcode &&
                                          seq_ok;
                    if (is_match || !waiting_opcode.has_value()) {
                        (void)apply_inbound_frame_to_state(*frame, state);
                    }
                    if (is_match) {
                        matched_response = std::move(*frame);
                        waiting_opcode.reset();
                        waiting_sequence.reset();
                    } else if (!is_sync_write_reentry && !waiting_opcode.has_value()) {
                        // Standalone device-pushed response tuple (e.g. simulated wearing push)
                        should_notify_now = true;
                        notify_snap = state;
                        notify_cb = state_cb;
                    }
                }
            }
        }
        cv.notify_all();

        if (should_notify_now && notify_cb) {
            notify_cb(notify_snap);
        }
    }

    void publish_state_change() {
        StateChangedCallback cb;
        DeviceState snap;
        {
            std::lock_guard<std::mutex> lock(mutex);
            ++state.state_revision;
            snap = state;
            cb = state_cb;
        }
        if (cb) {
            cb(snap);
        }
    }

    template <typename ApplyFn, typename RollbackFn, typename SendFn>
    Result<void> run_optimistic(ApplyFn&& apply_fn, RollbackFn&& rollback_fn, SendFn&& send_fn) {
        bool projected = false;
        uint64_t start_epoch = 0;
        StateChangedCallback cb;
        DeviceState snap;
        {
            std::lock_guard<std::mutex> lock(mutex);
            start_epoch = session_epoch;
            if (optimistic_enabled && state.connection == ConnectionState::Connected) {
                apply_fn(state);
                ++state.pending_optimistic_ops;
                state.last_optimistic_rolled_back = false;
                ++state.state_revision;
                projected = true;
                snap = state;
                cb = state_cb;
            }
        }
        if (projected && cb) {
            cb(snap);
        }

        auto r = send_fn();
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (projected && state.pending_optimistic_ops > 0u) {
                --state.pending_optimistic_ops;
            }
            if (r.ok()) {
                apply_fn(state);
                state.last_optimistic_rolled_back = false;
            } else if (projected && session_epoch == start_epoch) {
                rollback_fn(state);
                state.last_optimistic_rolled_back = true;
            }
        }
        if (r.ok() || projected) {
            publish_state_change();
        }
        return r;
    }

    Result<OpenHaylouFrame> transact_raw_frame(
        uint8_t opcode,
        std::span<const uint8_t> encoded_frame,
        uint32_t timeout_ms = 3000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        std::shared_ptr<ITransport> tp;
        uint64_t my_epoch = 0;

        {
            std::unique_lock<std::mutex> lock(mutex);
            if (ota_in_flight) {
                return Result<OpenHaylouFrame>::failure(
                    ErrorCode::OtaPreconditionFailed,
                    "Control channel quiesced during active firmware update");
            }
            if (!req_cv.wait_until(lock, deadline, [this]() {
                    return !request_in_flight || ota_in_flight || !adapter_available ||
                           state.connection != ConnectionState::Connected;
                })) {
                return Result<OpenHaylouFrame>::failure(ErrorCode::Timeout, "Timed out waiting for previous command");
            }
            if (ota_in_flight) {
                return Result<OpenHaylouFrame>::failure(
                    ErrorCode::OtaPreconditionFailed,
                    "Control channel quiesced during active firmware update");
            }
            if (!adapter_available) {
                return Result<OpenHaylouFrame>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
            }
            if (!transport || state.connection != ConnectionState::Connected) {
                return Result<OpenHaylouFrame>::failure(ErrorCode::NotConnected, "Control transport not connected");
            }
            request_in_flight = true;
            my_epoch = session_epoch;
            active_write_thread = std::this_thread::get_id();
            deferred_unsolicited_notify = false;
            waiting_opcode = opcode;
            if (encoded_frame.size() >= 11u &&
                (encoded_frame[3] & 0x40u) != 0u &&
                opcode != wire::QueryCmdE1) {
                waiting_sequence = encoded_frame[7];
            } else {
                waiting_sequence.reset();
            }
            matched_response.reset();
            tp = transport;
        }

        // Write completely outside `mutex`!
        auto wr = tp->write(TransportChannel::OpenHaylouControlRfcomm, encoded_frame);

        StateChangedCallback deferred_cb;
        DeviceState deferred_snap;
        bool fire_deferred = false;

        if (!wr.ok()) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                waiting_opcode.reset();
                waiting_sequence.reset();
                active_write_thread = std::thread::id{};
                request_in_flight = false;
                if (deferred_unsolicited_notify && state_cb) {
                    deferred_cb = state_cb;
                    deferred_snap = state;
                    fire_deferred = true;
                }
                deferred_unsolicited_notify = false;
            }
            req_cv.notify_all();
            if (fire_deferred && deferred_cb) {
                deferred_cb(deferred_snap);
            }
            return Result<OpenHaylouFrame>::failure(wr.error.code, wr.error.message);
        }

        Result<OpenHaylouFrame> final_res = Result<OpenHaylouFrame>::failure(ErrorCode::Timeout, "Haylou command response timeout");
        {
            std::unique_lock<std::mutex> lock(mutex);
            active_write_thread = std::thread::id{};
            const bool got = cv.wait_until(
                lock,
                deadline,
                [this, my_epoch]() {
                    return matched_response.has_value() ||
                           session_epoch != my_epoch ||
                           !adapter_available ||
                           !transport ||
                           state.connection != ConnectionState::Connected;
                });

            waiting_opcode.reset();
            waiting_sequence.reset();
            if (got && matched_response.has_value() && session_epoch == my_epoch && adapter_available) {
                OpenHaylouFrame resp = std::move(*matched_response);
                matched_response.reset();
                if (resp.status != 0) {
                    final_res = Result<OpenHaylouFrame>::failure(
                        ErrorCode::DeviceRejected,
                        "Device returned non-zero status code",
                        resp.status);
                } else {
                    final_res = Result<OpenHaylouFrame>::success(std::move(resp));
                }
            } else if (!adapter_available) {
                matched_response.reset();
                final_res = Result<OpenHaylouFrame>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
            } else if (session_epoch != my_epoch || state.connection != ConnectionState::Connected) {
                matched_response.reset();
                final_res = Result<OpenHaylouFrame>::failure(ErrorCode::NotConnected, "Disconnected while awaiting response");
            }

            request_in_flight = false;
            if (deferred_unsolicited_notify && state_cb) {
                deferred_cb = state_cb;
                deferred_snap = state;
                fire_deferred = true;
            }
            deferred_unsolicited_notify = false;
        }
        req_cv.notify_all();

        if (fire_deferred && deferred_cb) {
            deferred_cb(deferred_snap);
        }
        return final_res;
    }

    uint8_t next_seq() {
        std::lock_guard<std::mutex> lock(mutex);
        return seq_counter.next();
    }

    // Interruptible delay that wakes immediately (0 ms) if the session disconnects or epochs change.
    bool sleep_interruptible(uint64_t expected_epoch, uint32_t delay_ms) {
        std::unique_lock<std::mutex> lock(mutex);
        const bool aborted = cv.wait_for(
            lock,
            std::chrono::milliseconds(delay_ms),
            [this, expected_epoch]() {
                return session_epoch != expected_epoch ||
                       !adapter_available ||
                       !transport ||
                       state.connection != ConnectionState::Connected;
            });
        return !aborted;
    }
};

OpenHaylouClient::OpenHaylouClient(std::shared_ptr<ITransport> transport)
    : impl_(std::make_unique<Impl>()) {
    impl_->owner = this;
    if (transport) {
        set_transport(std::move(transport));
    }
}

OpenHaylouClient::~OpenHaylouClient() {
    std::shared_ptr<ITransport> old_tp;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->shutdown = true;
        impl_->user_disconnected = true;
        impl_->reconnect_needed = false;
        impl_->pending_async_connect = false;
        ++impl_->session_epoch;
        impl_->state_cb = nullptr;
        impl_->state.connection = ConnectionState::Disconnected;
        impl_->seq_counter.reset();
        impl_->control_framer.reset();
        old_tp = impl_->transport;
    }
    impl_->cv.notify_all();
    impl_->req_cv.notify_all();
    impl_->bg_cv.notify_all();
    if (old_tp) {
        old_tp->disconnect(TransportChannel::OpenHaylouControlRfcomm);
        old_tp->disconnect(TransportChannel::JieliRcspSpp);
    }
    if (impl_->bg_thread.joinable()) {
        impl_->bg_thread.join();
    }
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        old_tp = std::move(impl_->transport);
    }
    if (old_tp) {
        old_tp->set_rx_callback(nullptr);
        old_tp->set_state_callback(nullptr);
    }
}

void OpenHaylouClient::set_transport(std::shared_ptr<ITransport> transport) {
    std::shared_ptr<ITransport> old_tp;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        ++impl_->session_epoch;
        old_tp = std::move(impl_->transport);
        impl_->transport = transport;
        impl_->state.connection = ConnectionState::Disconnected;
    }
    impl_->cv.notify_all();
    impl_->req_cv.notify_all();
    if (old_tp) {
        old_tp->set_rx_callback(nullptr);
        old_tp->set_state_callback(nullptr);
    }
    impl_->bind_transport_unlocked(transport);
}

std::shared_ptr<ITransport> OpenHaylouClient::transport() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->transport;
}

void OpenHaylouClient::set_state_changed_callback(StateChangedCallback cb) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->state_cb = std::move(cb);
}

void OpenHaylouClient::set_reconnect_policy(ReconnectPolicy policy) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->reconnect_policy = policy;
    if (!policy.enabled) {
        impl_->reconnect_needed = false;
    }
    impl_->bg_cv.notify_all();
}

ReconnectPolicy OpenHaylouClient::reconnect_policy() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->reconnect_policy;
}

void OpenHaylouClient::set_optimistic_updates(bool enabled) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->optimistic_enabled = enabled;
}

bool OpenHaylouClient::optimistic_updates_enabled() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->optimistic_enabled;
}

void OpenHaylouClient::trigger_reconnect() {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->shutdown || !impl_->adapter_available || impl_->state.connection == ConnectionState::Connected ||
            impl_->current_address.empty()) {
            return;
        }
        impl_->user_disconnected = false;
        impl_->reconnect_needed = true;
        impl_->reconnect_immediate = true;
        impl_->state.reconnect_attempt = 0;
        impl_->state.connection = ConnectionState::Reconnecting;
        impl_->ensure_bg_started_locked();
    }
    impl_->bg_cv.notify_all();
    impl_->publish_state_change();
}

void OpenHaylouClient::connect_async(
    std::string_view device_address,
    ModelId model_hint,
    bool auto_sync) {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->shutdown || !impl_->adapter_available) {
            return;
        }
        impl_->user_disconnected = false;
        impl_->reconnect_needed = false;
        impl_->pending_async_connect = true;
        impl_->pending_connect_addr = device_address.empty()
            ? std::string(kRedactedMacPlaceholder)
            : std::string(device_address);
        impl_->pending_connect_model = model_hint;
        impl_->pending_connect_auto_sync = auto_sync;
        impl_->state.connection = ConnectionState::Connecting;
        impl_->ensure_bg_started_locked();
    }
    impl_->bg_cv.notify_all();
    impl_->publish_state_change();
}

Result<void> OpenHaylouClient::connect(
    std::string_view device_address,
    ModelId model_hint,
    bool auto_sync) {
    std::shared_ptr<ITransport> tp;
    bool created_new_tp = false;
    DeviceProfile prof;
    const std::string addr_copy = device_address.empty()
        ? std::string(kRedactedMacPlaceholder)
        : std::string(device_address);

    uint64_t connect_epoch = 0;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (!impl_->adapter_available) {
            return Result<void>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!impl_->transport) {
            impl_->transport = create_platform_rfcomm_transport();
            created_new_tp = true;
        }
        tp = impl_->transport;
        if (const auto* found = DeviceRegistry::find_by_model(model_hint)) {
            impl_->profile = *found;
        } else if (const auto* by_pid = DeviceRegistry::find_by_pid(static_cast<uint16_t>(model_hint))) {
            impl_->profile = *by_pid;
        } else {
            impl_->profile = DeviceProfile{};
            impl_->profile.model_id = model_hint;
            impl_->profile.display_name = "Phon";
            impl_->profile.enum_name = "GENERIC";
            impl_->profile.project_name = "PHON";
        }
        prof = impl_->profile;
        connect_epoch = ++impl_->session_epoch;
        impl_->run_info_supported = true;
        impl_->user_disconnected = false;
        impl_->last_model_hint = model_hint;
        impl_->current_address = addr_copy;
        impl_->seq_counter.reset();
        impl_->control_framer.reset();
        impl_->state = DeviceState{};
        impl_->state.connection = ConnectionState::Connecting;
        impl_->state.pid = prof.pid;
        impl_->state.bluetooth_name = prof.display_name;
    }
    impl_->cv.notify_all();
    impl_->req_cv.notify_all();

    if (created_new_tp) {
        impl_->bind_transport_unlocked(tp);
    }

    auto r = tp->connect(TransportChannel::OpenHaylouControlRfcomm, addr_copy, prof.primary_rfcomm_uuid);
    if (!r.ok() && prof.fallback_rfcomm_uuid != prof.primary_rfcomm_uuid) {
        r = tp->connect(TransportChannel::OpenHaylouControlRfcomm, addr_copy, prof.fallback_rfcomm_uuid);
    }
    if (!r.ok()) {
        {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            if (impl_->session_epoch == connect_epoch) {
                impl_->state.connection = ConnectionState::FailedOrClosed;
            }
        }
        impl_->cv.notify_all();
        impl_->req_cv.notify_all();
        impl_->publish_state_change();
        return r;
    }

    bool cancelled = false;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        cancelled = impl_->session_epoch != connect_epoch || impl_->shutdown ||
                    impl_->user_disconnected || !impl_->adapter_available;
        if (!cancelled) {
            impl_->state.connection = ConnectionState::Connected;
        }
    }
    if (cancelled) {
        tp->disconnect(TransportChannel::OpenHaylouControlRfcomm);
        return Result<void>::failure(ErrorCode::NotConnected, "Connection closed during setup");
    }
    impl_->publish_state_change();

    if (auto_sync) {
        auto synced = sync_full_state();
        if (!synced.ok()) {
            {
                std::lock_guard<std::mutex> lock(impl_->mutex);
                ++impl_->session_epoch;
                impl_->state.connection = ConnectionState::FailedOrClosed;
                impl_->seq_counter.reset();
                impl_->control_framer.reset();
            }
            impl_->cv.notify_all();
            impl_->req_cv.notify_all();
            tp->disconnect(TransportChannel::OpenHaylouControlRfcomm);
            impl_->publish_state_change();
            return Result<void>::failure(synced.error.code, synced.error.message, synced.error.device_status);
        }
    }
    return Result<void>::success();
}

Result<void> OpenHaylouClient::connect_simulated_phon(bool auto_sync) {
    return connect_simulated_s40(auto_sync);
}

Result<void> OpenHaylouClient::connect_simulated_s40(bool auto_sync) {
    return connect_simulated_model(ModelId::S40, auto_sync);
}

Result<void> OpenHaylouClient::connect_simulated_model(ModelId model, bool auto_sync) {
    const auto* prof = DeviceRegistry::find_by_model(model);
    const ModelId resolved = prof
        ? prof->model_id
        : ((model == ModelId::Generic) ? ModelId::Generic : ModelId::S40);
    set_transport(std::make_shared<SimulatedS40Transport>(resolved));
    return connect(kRedactedMacPlaceholder, resolved, auto_sync);
}

Result<void> OpenHaylouClient::connect_simulated_pid(uint16_t pid, bool auto_sync) {
    auto sim = SimulatedS40Transport::for_pid(pid);
    const ModelId resolved = sim->simulated_model();
    set_transport(std::move(sim));
    return connect(kRedactedMacPlaceholder, resolved, auto_sync);
}

void OpenHaylouClient::disconnect() {
    std::shared_ptr<ITransport> tp;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->user_disconnected = true;
        impl_->reconnect_needed = false;
        impl_->pending_async_connect = false;
        ++impl_->session_epoch;
        tp = impl_->transport;
        impl_->state.connection = ConnectionState::Disconnected;
        impl_->state.reconnect_attempt = 0;
        impl_->seq_counter.reset();
        impl_->control_framer.reset();
    }
    impl_->cv.notify_all();
    impl_->req_cv.notify_all();
    impl_->bg_cv.notify_all();
    if (tp) {
        tp->disconnect(TransportChannel::OpenHaylouControlRfcomm);
        tp->disconnect(TransportChannel::JieliRcspSpp);
    }
    impl_->publish_state_change();
}

void OpenHaylouClient::set_adapter_available(bool available) {
    if (available) {
        {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            impl_->adapter_available = true;
        }
        impl_->bg_cv.notify_all();
        return;
    }

    std::shared_ptr<ITransport> tp;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->adapter_available = false;
        impl_->reconnect_needed = false;
        impl_->reconnect_immediate = false;
        impl_->pending_async_connect = false;
        ++impl_->session_epoch;
        impl_->rcsp_channel_closed = true;
        impl_->rcsp_rx_queue.clear();
        impl_->seq_counter.reset();
        impl_->control_framer.reset();
        impl_->waiting_opcode.reset();
        impl_->waiting_sequence.reset();
        impl_->matched_response.reset();
        const uint64_t rev = impl_->state.state_revision;
        impl_->state = DeviceState{};
        impl_->state.connection = ConnectionState::Disconnected;
        impl_->state.state_revision = rev;
        tp = impl_->transport;
    }
    impl_->cv.notify_all();
    impl_->req_cv.notify_all();
    impl_->bg_cv.notify_all();
    if (tp) {
        tp->disconnect(TransportChannel::OpenHaylouControlRfcomm);
        tp->disconnect(TransportChannel::JieliRcspSpp);
    }
    impl_->publish_state_change();
}

bool OpenHaylouClient::adapter_available() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->adapter_available;
}

bool OpenHaylouClient::is_connected() const {
    std::shared_ptr<ITransport> tp;
    ConnectionState cs;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        tp = impl_->transport;
        cs = impl_->state.connection;
    }
    return (cs == ConnectionState::Connected) && tp && tp->is_connected(TransportChannel::OpenHaylouControlRfcomm);
}

DeviceState OpenHaylouClient::state() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->state;
}

DeviceProfile OpenHaylouClient::profile() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->profile;
}

DeviceCapabilities OpenHaylouClient::capabilities() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->profile.capabilities;
}

Result<DeviceState> OpenHaylouClient::sync_full_state() {
    uint64_t sync_epoch = 0;
    bool is_initial_sync = false;
    DeviceCapabilities caps{};
    DeviceProfile prof{};
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (!impl_->adapter_available) {
            return Result<DeviceState>::failure(ErrorCode::NotConnected, "Bluetooth adapter is off");
        }
        if (!impl_->transport || impl_->state.connection != ConnectionState::Connected) {
            return Result<DeviceState>::failure(ErrorCode::NotConnected, "Control transport not connected");
        }
        sync_epoch = impl_->session_epoch;
        is_initial_sync = (impl_->seq_counter.peek() == 0u);
        prof = impl_->profile;
        caps = impl_->profile.capabilities;
    }

    // 1. Primary post-connect bulk GetDeviceInfo (opcode 0x02):
    //    On S40 (Headset): mask = 0x0000000F (NAME | VERSION | BATTERY | COMM_PROTOCOL_VER),
    //    emitting exact VERIFIED wire frame AA BB CC C0 02 00 05 00 00 00 00 0F DD EE FF.
    uint32_t info_mask = wire::AttrMaskName | wire::AttrMaskVersion | wire::AttrMaskCommProtocolVer;
    if (caps.supports_single_battery) {
        info_mask |= wire::AttrMaskSingleBattery;
    }
    if (prof.group == DeviceGroup::Tws || caps.supports_tws_battery) {
        info_mask |= wire::AttrMaskMultiBattery;
    }
    {
        const uint8_t s1 = impl_->next_seq();
        auto r = impl_->transact_raw_frame(
            wire::GetDeviceInfo,
            commands::build_get_device_info(s1, info_mask),
            1500u);

        // Physical S40 requires ~1500 ms post-RFCOMM staging before accepting its first vendor frame.
        // If the very first post-connect GetDeviceInfo packet times out, wait 500 ms and retry once!
        if (!r.ok() && r.error.code == ErrorCode::Timeout) {
            if (!impl_->sleep_interruptible(sync_epoch, 500u)) {
                return Result<DeviceState>::failure(
                    ErrorCode::NotConnected, "Disconnected while retrying initial GetDeviceInfo");
            }
            if (is_initial_sync) {
                std::lock_guard<std::mutex> lock(impl_->mutex);
                if (impl_->session_epoch == sync_epoch) {
                    impl_->seq_counter.reset();
                    impl_->control_framer.reset();
                }
            }
            const uint8_t s2 = impl_->next_seq();
            r = impl_->transact_raw_frame(
                wire::GetDeviceInfo,
                commands::build_get_device_info(s2, info_mask),
                2000u);
        }

        // If a TWS firmware rejects combined AttrMaskMultiBattery in 0x02, fall back to 0x0000000F + standalone 0x0400
        if (!r.ok() && r.error.code == ErrorCode::DeviceRejected && info_mask != wire::AttrMaskPostConnectBulk) {
            const uint8_t s_fb = impl_->next_seq();
            r = impl_->transact_raw_frame(
                wire::GetDeviceInfo,
                commands::build_get_device_info(s_fb, wire::AttrMaskPostConnectBulk),
                1500u);
            if (r.ok() && (prof.group == DeviceGroup::Tws || caps.supports_tws_battery)) {
                const uint8_t s_tws = impl_->next_seq();
                (void)impl_->transact_raw_frame(
                    wire::GetDeviceInfo,
                    commands::build_get_device_info(s_tws, wire::AttrMaskMultiBattery),
                    1000u);
            }
        }

        if (!r.ok()) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        }
    }

    // 2. Primary GetDeviceInfo succeeded -> live Haylou protocol link is proven!
    //    Issue single-bit GetRunInfo (0x09) queries in exact captured S40 post-connect order (seq 0x01..0x07),
    //    followed by optional single-bit ConnectedPeers / WearStatus and F3 config reads.
    //    Best-effort resilience: non-zero status or unsupported-selector timeouts NEVER tear down the link!
    std::vector<uint32_t> run_masks;
    if (caps.supports_game_mode) {
        run_masks.push_back(wire::RunMaskGameMode);       // S40 seq 0x01: 00 00 08 00
    }
    if (caps.supports_multipoint) {
        run_masks.push_back(wire::RunMaskMultipoint);     // S40 seq 0x02: 00 02 00 00
    }
    if (caps.supports_ldac) {
        run_masks.push_back(wire::RunMaskLdac);           // S40 seq 0x03: 00 01 00 00
    }
    if (caps.supports_wind_noise_reduction) {
        run_masks.push_back(wire::RunMaskWindNoise);      // S40 seq 0x04: 00 10 00 00
    }
    if (caps.supports_anc || caps.supports_transparency) {
        run_masks.push_back(wire::RunMaskAncMode);        // S40 seq 0x05: 00 00 02 00
    }
    if (caps.supports_spatial_audio) {
        run_masks.push_back(wire::RunMaskSpatialMode);    // S40 seq 0x06: 00 04 00 00
        run_masks.push_back(wire::RunMaskSpatialScene);   // S40 seq 0x07: 00 08 00 00
    }
    if (caps.supports_multipoint) {
        run_masks.push_back(wire::RunMaskConnectedPeers); // Single-bit 00 00 00 08
    }
    if (caps.supports_wear_detection) {
        run_masks.push_back(wire::RunMaskWearStatus);     // Single-bit 00 20 00 00
    }

    uint32_t consecutive_timeouts = 0;
    for (uint32_t m : run_masks) {
        const uint8_t s = impl_->next_seq();
        auto r = impl_->transact_raw_frame(
            wire::GetRunInfo,
            commands::build_get_run_info(s, m),
            1200u);
        if (r.ok()) {
            consecutive_timeouts = 0;
        } else if (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        } else if (r.error.code == ErrorCode::Timeout) {
            if (++consecutive_timeouts >= 2u) {
                std::lock_guard<std::mutex> lock(impl_->mutex);
                if (impl_->session_epoch == sync_epoch) {
                    impl_->run_info_supported = false;
                }
                break; // Firmware ignores 0x09 run-info queries; skip remaining to keep connect instant
            }
        }
    }

    // 3. Best-effort F3 ReadDeviceConfig reads for ANC depth (0x000B), EQ preset (0x0007),
    //    touch gesture table (0x0002), and device sleep mode (0x000F)
    if (consecutive_timeouts < 2u && caps.supports_anc_depth) {
        const uint8_t s = impl_->next_seq();
        auto r = impl_->transact_raw_frame(wire::ReadDeviceConfig, commands::build_read_anc_depth(s), 1200u);
        if (!r.ok() && (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError)) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        }
    }
    if (consecutive_timeouts < 2u && caps.supports_eq_presets) {
        const uint8_t s = impl_->next_seq();
        auto r = impl_->transact_raw_frame(wire::ReadDeviceConfig, commands::build_read_eq_preset(s), 1200u);
        if (!r.ok() && (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError)) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        }
    }
    if (consecutive_timeouts < 2u && caps.supports_touch_gestures) {
        const uint8_t s = impl_->next_seq();
        auto r = impl_->transact_raw_frame(wire::ReadDeviceConfig, commands::build_get_touch_gestures(s), 1200u);
        if (!r.ok() && (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError)) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        }
    }
    if (consecutive_timeouts < 2u && caps.supports_touch_sleep_mode) {
        const uint8_t s = impl_->next_seq();
        auto r = impl_->transact_raw_frame(wire::ReadDeviceConfig, commands::build_get_touch_sleep_mode(s), 1200u);
        if (!r.ok() && (r.error.code == ErrorCode::NotConnected || r.error.code == ErrorCode::TransportError)) {
            return Result<DeviceState>::failure(r.error.code, r.error.message, r.error.device_status);
        }
    }

    impl_->publish_state_change();
    return Result<DeviceState>::success(state());
}

Result<void> OpenHaylouClient::refresh_battery() {
    const auto prof = profile();
    const uint32_t mask = (prof.group == DeviceGroup::Tws || prof.capabilities.supports_tws_battery)
        ? wire::AttrMaskMultiBattery
        : wire::AttrMaskSingleBattery;
    const uint8_t s = impl_->next_seq();
    auto r = impl_->transact_raw_frame(wire::GetDeviceInfo, commands::build_get_device_info(s, mask));
    if (!r.ok()) {
        return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
    }
    impl_->publish_state_change();
    return Result<void>::success();
}

Result<void> OpenHaylouClient::set_bluetooth_name(std::string_view utf8_name) {
    const uint8_t s = impl_->next_seq();
    auto frame = commands::build_set_bluetooth_name(s, utf8_name);
    if (!frame.ok()) {
        return Result<void>::failure(frame.error.code, frame.error.message);
    }
    const std::string truncated(utf8_name.substr(0, std::min<size_t>(utf8_name.size(), 31u)));
    std::string prev;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (prev.empty()) { prev = st.bluetooth_name; }
            st.bluetooth_name = truncated;
        },
        [&](DeviceState& st) { st.bluetooth_name = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, *frame.value);
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::find_device(bool ring) {
    const uint8_t s = impl_->next_seq();
    bool prev_l = false, prev_r = false;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_l = st.find_my_ringing_left;
                prev_r = st.find_my_ringing_right;
                captured = true;
            }
            st.find_my_ringing_left = ring;
            st.find_my_ringing_right = ring;
        },
        [&](DeviceState& st) {
            st.find_my_ringing_left = prev_l;
            st.find_my_ringing_right = prev_r;
        },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_find_device(s, ring));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_auto_off_timer(uint16_t minutes) {
    const uint8_t s = impl_->next_seq();
    uint16_t prev = 0;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.auto_off_minutes; captured = true; }
            st.auto_off_minutes = minutes;
        },
        [&](DeviceState& st) { st.auto_off_minutes = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_set_auto_off_timer(s, minutes));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_wear_detection(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev = false;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.wear_detection_enabled; captured = true; }
            st.wear_detection_enabled = enabled;
        },
        [&](DeviceState& st) { st.wear_detection_enabled = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_set_wear_detection(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::factory_reset() {
    const uint8_t s = impl_->next_seq();
    auto r = impl_->transact_raw_frame(wire::FactoryReset, commands::build_factory_reset(s));
    if (!r.ok()) {
        return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
    }
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->state.bluetooth_name = (impl_->profile.model_id == ModelId::S40)
            ? "HAYLOU S40"
            : impl_->profile.display_name;
        impl_->state.ldac_enabled = false;
        impl_->state.multipoint_enabled = false;
        impl_->state.eq_preset = EqPreset::Default;
        impl_->state.sound_market_preset = SoundMarketPreset::None;
        impl_->state.anc_mode = impl_->profile.capabilities.supports_anc ? AncMode::AncOn : AncMode::Off;
        impl_->state.anc_depth = AncDepthLevel::High;
        impl_->state.wind_noise_reduction = false;
        impl_->state.game_mode_enabled = false;
        impl_->state.spatial_mode = SpatialAudioMode::Off;
        impl_->state.touch_sleep_mode_enabled = false;
    }
    impl_->publish_state_change();
    return Result<void>::success();
}

Result<void> OpenHaylouClient::set_anc_mode(AncMode mode) {
    const auto caps = capabilities();
    if (mode == AncMode::AncOn && !caps.supports_anc) {
        return Result<void>::failure(ErrorCode::UnsupportedFeature, "ANC is not supported by this model");
    }
    if (mode == AncMode::Transparency && !caps.supports_transparency) {
        return Result<void>::failure(ErrorCode::UnsupportedFeature, "Transparency is not supported by this model");
    }
    if (mode == AncMode::Adaptive && !caps.supports_adaptive_anc) {
        return Result<void>::failure(ErrorCode::UnsupportedFeature, "Adaptive ANC is not supported by this model");
    }

    AncMode prev = AncMode::Off;
    bool captured = false;
    uint64_t call_epoch = 0;
    bool check_run_info = true;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        call_epoch = impl_->session_epoch;
        check_run_info = impl_->run_info_supported;
    }
    auto res = impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.anc_mode; captured = true; }
            st.anc_mode = mode;
        },
        [&](DeviceState& st) { st.anc_mode = prev; },
        [&]() {
            const uint8_t s1 = impl_->next_seq();
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_anc_mode(s1, mode));
            const bool transient_busy_or_timeout =
                !r.ok() &&
                ((r.error.code == ErrorCode::DeviceRejected &&
                  r.error.device_status == static_cast<uint8_t>(DeviceStatus::Busy)) ||
                 r.error.code == ErrorCode::Timeout);
            if (transient_busy_or_timeout && impl_->sleep_interruptible(call_epoch, 240u)) {
                const uint8_t s_retry = impl_->next_seq();
                r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_anc_mode(s_retry, mode));
            }
            if (!r.ok()) {
                return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
            }
            if (!check_run_info) {
                return Result<void>::success();
            }
            // Stock JieLi firmware can return 0x00 ACK while ignoring an ANC switch if its
            // previous ~1.0s ANC voice prompt is still playing. Confirm via GetRunInfo(RunMaskAncMode)
            // and re-apply once after prompt settle if hardware remained on the old mode.
            auto verify = impl_->transact_raw_frame(
                wire::GetRunInfo,
                commands::build_get_run_info(impl_->next_seq(), wire::RunMaskAncMode),
                450u);
            if (!verify.ok()) {
                if (verify.error.code == ErrorCode::Timeout || verify.error.code == ErrorCode::DeviceRejected) {
                    std::lock_guard<std::mutex> lock(impl_->mutex);
                    if (impl_->session_epoch == call_epoch) {
                        impl_->run_info_supported = false;
                    }
                }
                return Result<void>::success();
            }
            AncMode observed = mode;
            {
                std::lock_guard<std::mutex> lock(impl_->mutex);
                observed = impl_->state.anc_mode;
            }
            if (observed != mode) {
                if (!impl_->sleep_interruptible(call_epoch, 520u)) {
                    return Result<void>::failure(ErrorCode::NotConnected, "Disconnected during ANC mode retry");
                }
                const uint8_t s_fix = impl_->next_seq();
                auto r2 = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_anc_mode(s_fix, mode));
                if (!r2.ok()) {
                    return Result<void>::failure(r2.error.code, r2.error.message, r2.error.device_status);
                }
                auto verify2 = impl_->transact_raw_frame(
                    wire::GetRunInfo,
                    commands::build_get_run_info(impl_->next_seq(), wire::RunMaskAncMode),
                    450u);
                if (verify2.ok()) {
                    AncMode observed2 = mode;
                    {
                        std::lock_guard<std::mutex> lock(impl_->mutex);
                        observed2 = impl_->state.anc_mode;
                    }
                    if (observed2 != mode) {
                        prev = observed2;
                        return Result<void>::failure(
                            ErrorCode::DeviceRejected,
                            "Headset remained on previous ANC mode after retry");
                    }
                }
            }
            return Result<void>::success();
        });
    if (res.ok() && check_run_info && mode == AncMode::AncOn && caps.supports_anc_depth) {
        const uint8_t s2 = impl_->next_seq();
        (void)impl_->transact_raw_frame(wire::ReadDeviceConfig, commands::build_read_anc_depth(s2), 800u);
        impl_->publish_state_change();
    }
    return res;
}

Result<void> OpenHaylouClient::set_anc_depth(AncDepthLevel depth) {
    const uint8_t s = impl_->next_seq();
    AncDepthLevel prev = AncDepthLevel::High;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.anc_depth; captured = true; }
            st.anc_depth = depth;
        },
        [&](DeviceState& st) { st.anc_depth = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_set_anc_depth(s, depth));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_wind_noise_reduction(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev = false;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.wind_noise_reduction; captured = true; }
            st.wind_noise_reduction = enabled;
        },
        [&](DeviceState& st) { st.wind_noise_reduction = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_wind_noise(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_eq_preset(EqPreset preset) {
    const uint8_t s = impl_->next_seq();
    EqPreset prev_eq = EqPreset::Default;
    SoundMarketPreset prev_market = SoundMarketPreset::None;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_eq = st.eq_preset;
                prev_market = st.sound_market_preset;
                captured = true;
            }
            st.eq_preset = preset;
            st.sound_market_preset = SoundMarketPreset::None;
        },
        [&](DeviceState& st) {
            st.eq_preset = prev_eq;
            st.sound_market_preset = prev_market;
        },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_set_eq_preset(s, preset));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_custom_eq(const CustomEqConfig& eq) {
    const uint8_t s = impl_->next_seq();
    auto frame = commands::build_send_custom_eq(s, eq);
    if (!frame.ok()) {
        return Result<void>::failure(frame.error.code, frame.error.message);
    }
    CustomEqConfig prev_custom{};
    EqPreset prev_eq = EqPreset::Default;
    SoundMarketPreset prev_market = SoundMarketPreset::None;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_custom = st.custom_eq;
                prev_eq = st.eq_preset;
                prev_market = st.sound_market_preset;
                captured = true;
            }
            st.custom_eq = eq;
            st.eq_preset = EqPreset::Custom;
            st.sound_market_preset = SoundMarketPreset::None;
        },
        [&](DeviceState& st) {
            st.custom_eq = prev_custom;
            st.eq_preset = prev_eq;
            st.sound_market_preset = prev_market;
        },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SendFile, *frame.value, 5000);
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_sound_market_preset(SoundMarketPreset preset) {
    if (preset == SoundMarketPreset::None) {
        return set_eq_preset(EqPreset::Default);
    }
    const uint8_t s = impl_->next_seq();
    EqPreset prev_eq = EqPreset::Default;
    SoundMarketPreset prev_market = SoundMarketPreset::None;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_eq = st.eq_preset;
                prev_market = st.sound_market_preset;
                captured = true;
            }
            st.eq_preset = EqPreset::Custom;
            st.sound_market_preset = preset;
        },
        [&](DeviceState& st) {
            st.eq_preset = prev_eq;
            st.sound_market_preset = prev_market;
        },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SendFile, commands::build_send_sound_market_preset(s, preset), 5000);
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::send_sound_market_data(std::span<const uint8_t> payload) {
    const uint8_t s = impl_->next_seq();
    auto frame = commands::build_send_file(s, payload, 0x01u);
    if (!frame.ok()) {
        return Result<void>::failure(frame.error.code, frame.error.message);
    }
    auto r = impl_->transact_raw_frame(wire::SendFile, *frame.value, 5000);
    if (!r.ok()) {
        return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
    }
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->state.eq_preset = EqPreset::Custom;
    }
    impl_->publish_state_change();
    return Result<void>::success();
}

Result<void> OpenHaylouClient::set_ldac(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev_ldac = false, prev_reboot = false, prev_game = false, prev_mp = false;
    SpatialAudioMode prev_spatial = SpatialAudioMode::Off;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_ldac = st.ldac_enabled;
                prev_reboot = st.ldac_reboot_pending;
                prev_game = st.game_mode_enabled;
                prev_mp = st.multipoint_enabled;
                prev_spatial = st.spatial_mode;
                captured = true;
            }
            st.ldac_enabled = enabled;
            st.ldac_reboot_pending = true;
            if (enabled) {
                st.game_mode_enabled = false;
                st.multipoint_enabled = false;
                st.spatial_mode = SpatialAudioMode::Off;
            }
        },
        [&](DeviceState& st) {
            st.ldac_enabled = prev_ldac;
            st.ldac_reboot_pending = prev_reboot;
            st.game_mode_enabled = prev_game;
            st.multipoint_enabled = prev_mp;
            st.spatial_mode = prev_spatial;
        },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_ldac(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_spatial_audio(SpatialAudioMode mode, SpatialAudioScene scene) {
    SpatialAudioMode prev_mode = SpatialAudioMode::Off;
    SpatialAudioScene prev_scene = SpatialAudioScene::Music;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) {
                prev_mode = st.spatial_mode;
                prev_scene = st.spatial_scene;
                captured = true;
            }
            st.spatial_mode = mode;
            st.spatial_scene = scene;
        },
        [&](DeviceState& st) {
            st.spatial_mode = prev_mode;
            st.spatial_scene = prev_scene;
        },
        [&]() {
            const uint8_t s = impl_->next_seq();
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_spatial_mode(s, mode));
            if (!r.ok()) {
                return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
            }
            if (mode != SpatialAudioMode::Off) {
                const uint8_t s2 = impl_->next_seq();
                auto r2 = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_spatial_scene(s2, scene));
                if (!r2.ok()) {
                    return Result<void>::failure(r2.error.code, r2.error.message, r2.error.device_status);
                }
            }
            return Result<void>::success();
        });
}

Result<void> OpenHaylouClient::set_game_mode(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev = false;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.game_mode_enabled; captured = true; }
            st.game_mode_enabled = enabled;
        },
        [&](DeviceState& st) { st.game_mode_enabled = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_game_mode(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<void> OpenHaylouClient::set_multipoint(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev = false;
    bool captured = false;
    auto res = impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.multipoint_enabled; captured = true; }
            st.multipoint_enabled = enabled;
        },
        [&](DeviceState& st) { st.multipoint_enabled = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::SetDeviceInfo, commands::build_set_multipoint(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
    if (res.ok()) {
        (void)refresh_connected_peers();
        impl_->publish_state_change();
    }
    return res;
}

Result<std::vector<ConnectedPeer>> OpenHaylouClient::refresh_connected_peers() {
    const uint8_t s = impl_->next_seq();
    auto r = impl_->transact_raw_frame(wire::GetRunInfo, commands::build_read_connected_peers(s));
    if (!r.ok()) {
        return Result<std::vector<ConnectedPeer>>::failure(r.error.code, r.error.message, r.error.device_status);
    }
    impl_->publish_state_change();
    return Result<std::vector<ConnectedPeer>>::success(state().connected_peers);
}

Result<void> OpenHaylouClient::set_touch_gesture(
    bool right_side,
    TouchGestureTrigger trigger,
    TouchGestureAction action) {
    return set_touch_gesture(TouchGestureMapping{right_side, trigger, action});
}

Result<void> OpenHaylouClient::set_touch_gesture(const TouchGestureMapping& mapping) {
    TouchGestureAction left_action = TouchGestureAction::None;
    TouchGestureAction right_action = TouchGestureAction::None;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        for (const auto& g : impl_->state.gestures) {
            if (g.trigger == mapping.trigger) {
                if (g.right_side) {
                    right_action = g.action;
                } else {
                    left_action = g.action;
                }
            }
        }
    }
    if (mapping.right_side) {
        right_action = mapping.action;
    } else {
        left_action = mapping.action;
    }

    const uint8_t s = impl_->next_seq();
    auto r = impl_->transact_raw_frame(
        wire::WriteDeviceConfig,
        commands::build_set_touch_gesture(s, mapping.trigger, left_action, right_action));
    if (!r.ok()) {
        return Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
    }
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        auto& gs = impl_->state.gestures;
        auto it = std::find_if(gs.begin(), gs.end(), [&](const auto& g) {
            return g.right_side == mapping.right_side && g.trigger == mapping.trigger;
        });
        if (it != gs.end()) {
            it->action = mapping.action;
        } else {
            gs.push_back(mapping);
        }
    }
    impl_->publish_state_change();
    return Result<void>::success();
}

Result<void> OpenHaylouClient::set_touch_sleep_mode(bool enabled) {
    const uint8_t s = impl_->next_seq();
    bool prev = false;
    bool captured = false;
    return impl_->run_optimistic(
        [&](DeviceState& st) {
            if (!captured) { prev = st.touch_sleep_mode_enabled; captured = true; }
            st.touch_sleep_mode_enabled = enabled;
        },
        [&](DeviceState& st) { st.touch_sleep_mode_enabled = prev; },
        [&]() {
            auto r = impl_->transact_raw_frame(wire::WriteDeviceConfig, commands::build_set_touch_sleep_mode(s, enabled));
            return r.ok() ? Result<void>::success()
                          : Result<void>::failure(r.error.code, r.error.message, r.error.device_status);
        });
}

Result<OpenHaylouFrame> OpenHaylouClient::send_command(
    uint8_t opcode,
    std::span<const uint8_t> payload,
    uint32_t timeout_ms) {
    const uint8_t s = impl_->next_seq();
    return impl_->transact_raw_frame(opcode, encode_request_frame(opcode, s, payload), timeout_ms);
}

Result<OtaProgress> OpenHaylouClient::run_rcsp_ota(
    std::span<const uint8_t> ufw_bytes,
    OtaProgressCallback on_progress,
    uint32_t timeout_ms) {
    std::shared_ptr<ITransport> tp;
    std::string addr;
    DeviceState snap;
    uint64_t ota_epoch = 0;
    {
        std::unique_lock<std::mutex> lock(impl_->mutex);
        if (!impl_->transport) {
            return Result<OtaProgress>::failure(ErrorCode::NotConnected, "No transport configured for RCSP OTA");
        }
        if (impl_->ota_in_flight) {
            return Result<OtaProgress>::failure(ErrorCode::OtaPreconditionFailed, "Another OTA session is already active");
        }
        // Quiesce FD3D immediately (S40 app.bin 0x040103f8 stores dangling rx_node_of_E2 + 0x214 in [0x00110420+0xe0];
        // zero FD3D AA BB allocations may occur during OTA) and drain any already-dispatched FD3D command first.
        impl_->ota_in_flight = true;
        ota_epoch = impl_->session_epoch;
        impl_->req_cv.notify_all();
        if (impl_->request_in_flight) {
            (void)impl_->req_cv.wait_for(lock, std::chrono::milliseconds(3100), [&]() {
                return !impl_->request_in_flight ||
                       impl_->session_epoch != ota_epoch ||
                       !impl_->transport;
            });
        }
        if (impl_->session_epoch != ota_epoch || !impl_->transport) {
            impl_->ota_in_flight = false;
            impl_->req_cv.notify_all();
            return Result<OtaProgress>::failure(ErrorCode::NotConnected, "Disconnected before RCSP OTA start");
        }
        tp = impl_->transport;
        addr = impl_->current_address;
        snap = impl_->state;
        impl_->rcsp_rx_queue.clear();
    }

    struct OtaGuard {
        Impl* impl;
        ~OtaGuard() {
            {
                std::lock_guard<std::mutex> lock(impl->mutex);
                impl->ota_in_flight = false;
            }
            impl->req_cv.notify_all();
        }
    } ota_guard{impl_.get()};

    RcspOtaSession session;
    session.set_progress_callback(on_progress);
    session.set_tx_callback([tp](std::span<const uint8_t> out_bytes) {
        return tp->write(TransportChannel::JieliRcspSpp, out_bytes);
    });

    const uint8_t batt = snap.battery.single_percent.value_or(
        snap.battery.left_percent.value_or(100u));
    const size_t host_count = std::max<size_t>(1u, snap.connected_peers.size());

    auto loaded = session.load_and_verify_ufw(ufw_bytes, batt, host_count);
    if (!loaded.ok()) {
        return Result<OtaProgress>::failure(loaded.error.code, loaded.error.message);
    }

    if (on_progress) {
        on_progress(OtaProgress{OtaPhase::PrimingSppSlot, 0, static_cast<uint32_t>(ufw_bytes.size()), 0.0f, 0, "Priming RCSP SPP 00001101 slot"});
    }
    if (auto pr = tp->prime_rcsp_spp_slot(addr); !pr.ok()) {
        return Result<OtaProgress>::failure(pr.error.code, pr.error.message);
    }

    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->session_epoch != ota_epoch || !impl_->transport) {
            return Result<OtaProgress>::failure(ErrorCode::Cancelled, "OTA cancelled before SPP connect");
        }
        impl_->rcsp_channel_closed = false;
    }

    if (auto cr = tp->connect(TransportChannel::JieliRcspSpp, addr, kJieliRcspSppUuid); !cr.ok()) {
        return Result<OtaProgress>::failure(cr.error.code, cr.error.message);
    }

    // Post-00001101-connect settle (interruptible 100 ms) so S40 RFCOMM channel 1 stream is ready before kAuthResetFrame
    {
        std::unique_lock<std::mutex> lock(impl_->mutex);
        const bool cancelled_settle = impl_->cv.wait_for(
            lock,
            std::chrono::milliseconds(100),
            [&]() {
                return impl_->session_epoch != ota_epoch ||
                       impl_->rcsp_channel_closed ||
                       !impl_->transport;
            });
        if (cancelled_settle) {
            lock.unlock();
            tp->disconnect(TransportChannel::JieliRcspSpp);
            return Result<OtaProgress>::failure(ErrorCode::NotConnected, "RCSP OTA aborted during SPP settle");
        }
    }

    auto drain_rx = [&]() -> Result<void> {
        for (;;) {
            std::vector<uint8_t> chunk;
            {
                std::lock_guard<std::mutex> lock(impl_->mutex);
                if (impl_->rcsp_rx_queue.empty()) {
                    break;
                }
                chunk = std::move(impl_->rcsp_rx_queue.front());
                impl_->rcsp_rx_queue.pop_front();
            }
            if (auto r = session.on_rx_bytes(chunk); !r.ok()) {
                return r;
            }
        }
        return Result<void>::success();
    };

    // Defer initial [0x00, rand_A] by >= 80 ms via on_timer_tick() so kAuthResetFrame and [0x00, rand_A]
    // are guaranteed to flush as separate RFCOMM packets AND disconnect() stays instant (< 50 ms)!
    if (auto hr = session.begin_handshake(RcspOtaSession::kDefaultClientRandom, /*defer_initial_challenge=*/true); !hr.ok()) {
        tp->disconnect(TransportChannel::JieliRcspSpp);
        return Result<OtaProgress>::failure(hr.error.code, hr.error.message, hr.error.device_status);
    }

    const auto start_tp = std::chrono::steady_clock::now();
    const auto deadline = start_tp + std::chrono::milliseconds(timeout_ms);
    auto last_tick = start_tp;

    while (!session.is_terminal()) {
        if (auto dr = drain_rx(); !dr.ok()) {
            tp->disconnect(TransportChannel::JieliRcspSpp);
            return Result<OtaProgress>::failure(dr.error.code, dr.error.message, dr.error.device_status);
        }
        if (session.is_terminal()) {
            break;
        }

        const auto now_before_wait = std::chrono::steady_clock::now();
        if (now_before_wait >= deadline) {
            tp->disconnect(TransportChannel::JieliRcspSpp);
            return Result<OtaProgress>::failure(ErrorCode::Timeout, "RCSP OTA session timed out");
        }
        const uint32_t pre_dt = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(now_before_wait - last_tick).count());
        if (pre_dt >= 40u) {
            last_tick = now_before_wait;
            if (auto tr = session.on_timer_tick(pre_dt); !tr.ok()) {
                tp->disconnect(TransportChannel::JieliRcspSpp);
                return Result<OtaProgress>::failure(tr.error.code, tr.error.message, tr.error.device_status);
            }
            if (session.is_terminal()) {
                break;
            }
        }

        bool client_aborted = false;
        bool spp_closed = false;
        bool rx_empty = false;
        {
            std::unique_lock<std::mutex> lock(impl_->mutex);
            client_aborted = (impl_->session_epoch != ota_epoch) || !impl_->transport;
            spp_closed = impl_->rcsp_channel_closed;
            if (!client_aborted && !spp_closed && impl_->rcsp_rx_queue.empty()) {
                const auto next_wake = std::min(deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(40));
                (void)impl_->cv.wait_until(lock, next_wake, [&]() {
                    return !impl_->rcsp_rx_queue.empty() ||
                           impl_->session_epoch != ota_epoch ||
                           impl_->rcsp_channel_closed ||
                           !impl_->transport;
                });
                client_aborted = (impl_->session_epoch != ota_epoch) || !impl_->transport;
                spp_closed = impl_->rcsp_channel_closed;
            }
            rx_empty = impl_->rcsp_rx_queue.empty();
        }

        if (client_aborted) {
            tp->disconnect(TransportChannel::JieliRcspSpp);
            return Result<OtaProgress>::failure(ErrorCode::NotConnected, "RCSP OTA aborted due to client disconnect");
        }
        if (spp_closed && rx_empty) {
            // If SPP closed during 0xE7 Rebooting after E6==0 committed Bank 2, on_transport_closed marks Succeeded!
            const auto closed_res = session.on_transport_closed("Remote SPP closed");
            tp->disconnect(TransportChannel::JieliRcspSpp);
            if (!closed_res.ok()) {
                return Result<OtaProgress>::failure(closed_res.error.code, closed_res.error.message);
            }
            break;
        }

        const auto now_after_wait = std::chrono::steady_clock::now();
        const uint32_t dt = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(now_after_wait - last_tick).count());
        if (dt > 0u) {
            last_tick = now_after_wait;
            if (auto tr = session.on_timer_tick(dt); !tr.ok()) {
                tp->disconnect(TransportChannel::JieliRcspSpp);
                return Result<OtaProgress>::failure(tr.error.code, tr.error.message, tr.error.device_status);
            }
        }
    }

    tp->disconnect(TransportChannel::JieliRcspSpp);
    if (session.phase() != OtaPhase::Succeeded) {
        const ErrorCode ec = (session.phase() == OtaPhase::Cancelled)
            ? ErrorCode::DeviceRejected
            : ErrorCode::OtaTransferFailed;
        return Result<OtaProgress>::failure(ec, session.progress().message);
    }
    return Result<OtaProgress>::success(session.progress());
}

} // namespace phon
