/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ulcfg.h: The HARQ-ACK / PUCCH configuration record that the A53 publishes to the R5.
 */
/* Same bytes on A53 / R5 / x86 (fixed-width, static-asserted), word FNV-1a checksum like r5c_dlcfg_t. The A53 fills
 * it from OAI's live MAC under mac->if_mutex (r5c_ulcfg_a53.h, the ONLY writer); it travels over the CTL ring like
 * r5c_dlcfg_t (generation + activation slot: r5c_cfgx.h's mechanism, a second record kind). The values are
 * ASN.1-level (the R5 rebuilds reduced ASN.1 objects and runs OAI's own text on them); -1 = OPTIONAL absent. */
#ifndef R5C_ULCFG_H
#define R5C_ULCFG_H
#include <stdint.h>

#define R5C_ULCFG_MAGIC 0x5543464Bu /* "KFCU" */
#define R5C_ULCFG_VER 1u
#define R5C_UL_NRES 16 /* PUCCH resources (resourceToAddModList; OAI's maxNrofPUCCH-Resources = 128: more -> refuse) */
#define R5C_UL_NSET 4  /* resource sets */
#define R5C_UL_SETN 8  /* resources per set (set 0 may have 32 in 38.331: more -> refuse) */

/* A53 filler's scope reasons (r5c_ulcfg_t.refuse; nonzero = the R5 serves no occasion: the A53 path) */
enum {
  R5C_UL_NO_BWP = 1, R5C_UL_NO_PUCCHCOMMON = 2, R5C_UL_RES = 4, R5C_UL_SET = 8, R5C_UL_CODEBOOK = 16, R5C_UL_CBG = 32,
  R5C_UL_TWOCW = 64, R5C_UL_FBDIS = 128, R5C_UL_NOT_CONNECTED = 256, R5C_UL_SPF = 512, R5C_UL_UCIPUSCH = 1024
};

typedef struct {
  int16_t id, start_prb, second_hop; /* second_hop -1 = absent */
  int8_t intra_hop;                  /* 1 = intraSlotFrequencyHopping present (enabled) */
  uint8_t fmt;                       /* NR_PUCCH_Resource__format_PR: 1..5 = format0..4 */
  int8_t ics, nsym, s0, occ;         /* initialCyclicShift (F0/F1), nrofSymbols, startingSymbolIndex, timeDomainOCC (F1) */
  int8_t nprb, occ_len, occ_idx, pad; /* nrofPRBs (F2/F3), occ_Length / occ_Index (F4) */
} r5c_ulres_t; /* 16 B */

typedef struct {
  int16_t set_id, max_payload; /* pucch-ResourceSetId; maxPayloadSize (-1 absent) */
  int16_t n, pad;
  int16_t res_id[R5C_UL_SETN];
} r5c_ulset_t; /* 24 B */

typedef struct {
  int8_t present;      /* format2 / 3 / 4 (or 1) PUCCH-FormatConfig setup present */
  int8_t max_code_rate, simul_csi, add_dmrs, pi2bpsk, inter_hop, nrof_slots, pad; /* -1 = absent */
} r5c_ulfmt_t; /* 8 B */

typedef struct {
  uint32_t magic, ver, size, gen;
  uint32_t csum;   /* FNV-1a over the 32-bit words after this one (csum itself excluded) */
  int32_t refuse;  /* R5C_UL_* (A53 scope) */
  uint32_t mac_applies; /* the A53's count of MAC config applies (as r5c_dlcfg_t) */
  int32_t maxpos;  /* UE_HARQ_ACK_MAXPOS as OAI read it (ackfix_maxpos; 0 = none) */
  /* the MAC */
  uint16_t pci, crnti;
  uint16_t ul_bwp_size, ul_bwp_start;
  int8_t ul_scs, spf, codebook, spatial_bundling; /* spf = slots per frame; codebook = pdsch_HARQ_ACK_Codebook */
  int8_t cbg, max_cw, nharq_ie, nharq_v1700;      /* cbg: pdsch_CGB_Transmission present; max_cw -1 absent; nharq_ie -1 absent */
  int8_t fbdis_present, state, ul_cfg_ok, pad0;   /* downlinkHARQ_FeedbackDisabled_r17 present; mac->state (UE_CONNECTED ...) */
  uint8_t fbdis[4];                               /* its bit string (32 HARQ ids) */
  /* PUCCH-ConfigCommon */
  int16_t res_common, group_hop;                  /* pucch_ResourceCommon (-1 absent), pucch_GroupHopping */
  int32_t hopping_id;                             /* -1 absent */
  /* PUSCH-Config scrambling (nr_ue_configure_pucch's F2 ids) */
  int32_t pusch_data_scr;                         /* dataScramblingIdentityPUSCH, -1 absent */
  int32_t dmrs_a_present, dmrs_a_tpd, dmrs_a_scr0; /* MappingTypeA setup present / transformPrecodingDisabled present / scramblingID0 (-1) */
  int32_t dmrs_b_present, dmrs_b_tpd, dmrs_b_scr0;
  int32_t has_pusch_cfg, uci_on_pusch;            /* uci_OnPUSCH present (tested cell: never) */
  /* PUCCH-Config (dedicated) */
  int8_t has_pucch_cfg, has_sets, nsets, nres;
  r5c_ulset_t set[R5C_UL_NSET];
  r5c_ulres_t res[R5C_UL_NRES];
  r5c_ulfmt_t fmt[4];                             /* format1, format2, format3, format4 */
  uint32_t rsv[4];
} r5c_ulcfg_t;
_Static_assert(sizeof(r5c_ulres_t) == 16 && sizeof(r5c_ulset_t) == 24 && sizeof(r5c_ulfmt_t) == 8, "ulcfg parts");
_Static_assert(sizeof(r5c_ulcfg_t) == 504, "ulcfg layout");

static inline uint32_t r5c_ulcfg_csum(const r5c_ulcfg_t *c)
{
  const uint32_t *w = (const uint32_t *)c;
  uint32_t h = 2166136261u;
  for (unsigned i = 5; i < sizeof(*c) / 4; i++) h = (h ^ w[i]) * 16777619u;
  return h;
}
static inline void r5c_ulcfg_seal(r5c_ulcfg_t *c, uint32_t gen)
{
  c->magic = R5C_ULCFG_MAGIC, c->ver = R5C_ULCFG_VER, c->size = sizeof(*c), c->gen = gen;
  c->csum = r5c_ulcfg_csum(c);
}
static inline int r5c_ulcfg_ok(const r5c_ulcfg_t *c)
{
  return c->magic == R5C_ULCFG_MAGIC && c->ver == R5C_ULCFG_VER && c->size == sizeof(*c) && c->csum == r5c_ulcfg_csum(c);
}
#endif
