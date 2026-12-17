/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * nr_transport_common_proto.h: Stand-in for OAI's header of the same name.
 */
#ifndef R5O_NR_TRANSPORT_COMMON_PROTO_H
#define R5O_NR_TRANSPORT_COMMON_PROTO_H
#include <stdint.h>
uint32_t nr_get_G(uint16_t nb_rb, uint16_t nb_symb_sch, uint8_t nb_re_dmrs, uint16_t length_dmrs, uint32_t unav_res, uint8_t Qm, uint8_t Nl);
int nr_get_E(uint32_t G, uint8_t C, uint8_t Qm, uint8_t Nl, uint8_t r);
int nr_get_R_ldpc_decoder(int rvidx, int E, int BG, int Z, int *llrLen, int round);
#endif
