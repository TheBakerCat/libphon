/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "cphon/sim_peer.h"
#include "phon/phon.hpp"

struct cphon_sim_peer {
    phon::SimulatedS40Transport sim;
};

extern "C" {

cphon_sim_peer_t* cphon_sim_peer_create(cphon_sim_peer_rx_fn on_rx, void* user_data) {
    auto* peer = new cphon_sim_peer{};
    peer->sim.set_rx_callback([on_rx, user_data](phon::TransportChannel ch, std::span<const uint8_t> bytes) {
        if (on_rx && !bytes.empty()) {
            on_rx(static_cast<uint8_t>(ch), bytes.data(), bytes.size(), user_data);
        }
    });
    (void)peer->sim.connect(phon::TransportChannel::OpenHaylouControlRfcomm, phon::kRedactedMacPlaceholder, phon::kHaylouRfcommUuid);
    (void)peer->sim.prime_rcsp_spp_slot(phon::kRedactedMacPlaceholder);
    (void)peer->sim.connect(phon::TransportChannel::JieliRcspSpp, phon::kRedactedMacPlaceholder, phon::kJieliRcspSppUuid);
    return peer;
}

cphon_sim_peer_t* cphon_sim_peer_create_phon(cphon_sim_peer_rx_fn on_rx, void* user_data) {
    auto* peer = new cphon_sim_peer{};
    peer->sim.set_rx_callback([on_rx, user_data](phon::TransportChannel ch, std::span<const uint8_t> bytes) {
        if (on_rx && !bytes.empty()) {
            on_rx(static_cast<uint8_t>(ch), bytes.data(), bytes.size(), user_data);
        }
    });
    (void)peer->sim.connect(phon::TransportChannel::PhonGatt, phon::kRedactedMacPlaceholder, phon::kPhonServiceUuid);
    (void)peer->sim.connect(phon::TransportChannel::PhonOta, phon::kRedactedMacPlaceholder, phon::kPhonOtaUuid);
    return peer;
}

void cphon_sim_peer_destroy(cphon_sim_peer_t* peer) {
    if (!peer) {
        return;
    }
    peer->sim.set_rx_callback(nullptr);
    delete peer;
}

int32_t cphon_sim_peer_write(cphon_sim_peer_t* peer, uint8_t channel, const uint8_t* data, size_t len) {
    if (!peer || (!data && len > 0)) {
        return PHON_ERR_INVALID_ARG;
    }
    const auto ch = static_cast<phon::TransportChannel>(channel);
    if (!peer->sim.is_connected(ch)) {
        if (ch == phon::TransportChannel::JieliRcspSpp) {
            (void)peer->sim.prime_rcsp_spp_slot(phon::kRedactedMacPlaceholder);
            (void)peer->sim.connect(ch, phon::kRedactedMacPlaceholder, phon::kJieliRcspSppUuid);
        } else if (ch == phon::TransportChannel::PhonGatt) {
            (void)peer->sim.connect(ch, phon::kRedactedMacPlaceholder, phon::kPhonServiceUuid);
        } else if (ch == phon::TransportChannel::PhonOta) {
            (void)peer->sim.connect(ch, phon::kRedactedMacPlaceholder, phon::kPhonOtaUuid);
        } else {
            (void)peer->sim.connect(ch, phon::kRedactedMacPlaceholder, phon::kHaylouRfcommUuid);
        }
    }
    auto res = peer->sim.write(ch, std::span<const uint8_t>(data, len));
    return res.ok() ? PHON_OK : static_cast<int32_t>(res.error.code);
}

} // extern "C"
