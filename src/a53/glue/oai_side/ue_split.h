/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_split.h: Optional PHY / MAC process split: interface.
 */
/* ue_split.h -- PHY / MAC process split of the OAI nrUE (see ue_split.c). */
#ifndef UE_SPLIT_H
#define UE_SPLIT_H
#include <stdint.h>
int ue_split_mode(void);                   /* 0 = unsplit, 1 = PHY process, 2 = MAC process */
void ue_split_mac_start(void);              /* MAC process: start the receiver after init */
void ue_split_rrc_tick(int mod, int hfn, int frame, int gnb);
void ue_split_tm_tick(uint64_t count, uint64_t per_s);
void ue_split_mac_stats(int mod, int frame, int slot);
int ue_split_wait_mib(int mod);
#endif
