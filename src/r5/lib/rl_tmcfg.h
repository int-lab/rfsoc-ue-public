/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rl_tmcfg.h: Record type that carries the PDCCH template configuration in the configuration log.
 */
#ifndef RL_TMCFG_H
#define RL_TMCFG_H
#include <stdint.h>
#include "r5c_pccfg.h"
#include "r5t_cfg.h"

enum { RL_T_TMCFG = 8 };
#define RL_TM_MAGIC 0x4C524D54u   /* 'TMRL' */
enum { RL_TM_W_START = 1, RL_TM_W_MACCFG = 2, RL_TM_W_POLL = 4, RL_TM_W_PERIODIC = 8, /* why the glue took the snapshot */
       RL_TM_W_REFRESH = 16 }; /* the newest generation logged again unchanged (same gen; every UE_FAB_R5TM_REFRESH_MS, default 1 s) */
typedef struct {
  uint32_t magic, gen, act_abs, why;  /* gen = pc.gen = tm.gen; act_abs = tm.act_abs */
  uint32_t poll_key, n_poll, mac_applies, pad;  /* the polled MAC state word at the snapshot, the glue's poll-triggered count */
  r5c_pccfg_t pc;
  r5t_cfg_t tm;
} rl_tmcfg_t;
_Static_assert(sizeof(rl_tmcfg_t) == 32 + 1124 + 508, "rl_tmcfg_t layout");

/* the polled MAC state (glue, every slot, no lock: plain reads of ints OAI's MAC thread writes): any change -> a snapshot now.
   state | ra_state << 4 | get_sib1 << 8 | update_pdcch_config << 9 | any get_otherSI << 10 | crnti << 16 */
static inline uint32_t rl_tm_key(uint32_t state, uint32_t ra_state, uint32_t sib1, uint32_t upd, uint32_t osi, uint32_t crnti)
{
  return (state & 15u) | (ra_state & 15u) << 4 | (sib1 & 1u) << 8 | (upd & 1u) << 9 | (osi & 1u) << 10 | (crnti & 0xFFFFu) << 16;
}
#endif
