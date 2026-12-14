/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef CPHON_SIM_PEER_H
#define CPHON_SIM_PEER_H

#include "c_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Byte-stream peer harness wrapping phon::SimulatedS40Transport for Swift/C transport integration tests */
typedef struct cphon_sim_peer cphon_sim_peer_t;
typedef void (*cphon_sim_peer_rx_fn)(uint8_t channel, const uint8_t* data, size_t len, void* user_data);

cphon_sim_peer_t* cphon_sim_peer_create(cphon_sim_peer_rx_fn on_rx, void* user_data);
cphon_sim_peer_t* cphon_sim_peer_create_phon(cphon_sim_peer_rx_fn on_rx, void* user_data);
void cphon_sim_peer_destroy(cphon_sim_peer_t* peer);
int32_t cphon_sim_peer_write(cphon_sim_peer_t* peer, uint8_t channel, const uint8_t* data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* CPHON_SIM_PEER_H */
