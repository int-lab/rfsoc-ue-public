/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_pccfg.h: The PDCCH (search space) configuration record that the A53 publishes to the R5.
 */
/* Plain fixed-width C (A53 LP64 = R5 ILP32 = x86 LP64: naturally aligned, no pointers / enums / long): the SAME bytes on all
 * three, static-asserted. Written ONLY by the A53 (r5c_pccfg_a53.h: the ASN.1 part from OAI's live MAC; r5c_pc_learn: the
 * per-search-space templates = OAI's OWN config_dci_pdu output, learned and re-checked every slot). The R5 adds per slot what
 * changes per slot (which search spaces, the candidates through the USS hashing, the DMRS / scrambling Gold c_inits).
 *
 * Scope (anything else: scope != 0 -> the R5 issues nothing, the A53 keeps the PDCCH job): RRC connected, C-RNTI search spaces
 * only (no SIB1 / other-SI acquisition, no RA in progress, no pending update_pdcch_config), = ue_dci_configuration's
 * "mac->state == UE_CONNECTED" branch. */
#ifndef R5C_PCCFG_H
#define R5C_PCCFG_H
#include <stdint.h>
#include <stddef.h>

#define R5C_PC_MAGIC 0x43503552u /* 'R5PC' */
#define R5C_PC_VER 1u
#define R5C_PC_MAXSS 16          /* list_SS (<= FAPI_NR_MAX_SS_PER_BWP 10) + the common ones the fallback may use + SS0 */
#define R5C_PC_MAXCAND 64        /* fapi_nr_dl_config_dci_dl_pdu_rel15_t CCE[64] / L[64] */

/* scope bits (0 = the R5 may issue the PDCCH job) */
enum {
  R5C_PCS_NOT_CONNECTED = 1 << 0, /* mac->state != UE_CONNECTED */
  R5C_PCS_SIB1 = 1 << 1,          /* mac->get_sib1 (SI-RNTI on SS0 before the C-RNTI search spaces) */
  R5C_PCS_OTHERSI = 1 << 2,       /* any mac->get_otherSI[] */
  R5C_PCS_RA = 1 << 3,            /* mac->ra.ra_state == nrRA_WAIT_RAR (config_dci_pdu would fill one DCI option only) */
  R5C_PCS_NO_MIB = 1 << 4,        /* mac->mib == NULL (ue_dci_configuration returns) */
  R5C_PCS_UPDATE = 1 << 5,        /* mac->update_pdcch_config pending (coreset0 / SS0 rebuilt at the next slot) */
  R5C_PCS_LIST = 1 << 6,          /* more search spaces than R5C_PC_MAXSS / a CSS id OAI cannot find (OAI asserts) */
  R5C_PCS_PERIOD = 1 << 7,        /* a monitoringSlotPeriodicityAndOffset OAI asserts on / ASN.1 member missing */
  R5C_PCS_NO_CELL = 1 << 8,       /* the fabric cell (symbols per slot) not valid */
  R5C_PCS_NO_SS0 = 1 << 9,        /* fallback to SS0 needed but mac->search_space_zero == NULL */
  R5C_PCS_SCS = 1 << 10,          /* slots per frame outside 10..80 */
};

/* the static part of one DCI-config PDU = fapi_nr_dl_config_dci_dl_pdu_rel15_t's members config_dci_pdu writes, flat */
typedef struct {
  uint16_t rnti, BWPSize, BWPStart, StartSymbolBitmap;
  uint16_t pdcch_dmrs_scrambling_id, scrambling_rnti;
  uint32_t rb_offset;
  uint8_t fdr[6];                 /* coreset.frequency_domain_resource */
  uint8_t SubcarrierSpacing, duration, CceRegMappingType, RegBundleSize, InterleaverSize, ShiftIndex, CoreSetType,
      precoder_granularity;
  uint8_t num_dci_options, dci_length[2], ss_type[2], pad;
  uint32_t dci_format[2];         /* nfapi_nr_dci_formats_e */
} r5c_pcstat_t;                   /* 44 B */

/* one OAI DCI-config PDU as the PHY got it (static part + candidates): the A53's learning input and the log record entry */
typedef struct {
  r5c_pcstat_t s;
  uint8_t ncand, pad[3];
  uint8_t L[R5C_PC_MAXCAND];
  uint16_t CCE[R5C_PC_MAXCAND];
} r5c_pcrel_t;                    /* 240 B */

/* one search space as OAI's ASN.1 holds it (the members is_ss_monitor_occasion / get_Y / find_aggregation_candidates read) */
typedef struct {
  int32_t id;                     /* searchSpaceId */
  int32_t cset_id;                /* *controlResourceSetId */
  uint8_t type;                   /* searchSpaceType->present (1 common, 2 ue_Specific) */
  uint8_t po_present;             /* monitoringSlotPeriodicityAndOffset->present (NR_..._PR_sl1 .. sl2560) */
  uint16_t po_value;              /* ->choice.slN (sl1: 0) */
  uint8_t has_dur, ncand_present, msym_ok, tmpl_ok;
  uint16_t duration;              /* *duration */
  uint8_t ncand[5];               /* nrofCandidates->aggregationLevel1/2/4/8/16 (ASN.1 enum values, as OAI uses them) */
  uint8_t pad;
  r5c_pcstat_t tmpl;              /* tmpl_ok: OAI's own config_dci_pdu output for this search space (learned by the A53) */
} r5c_pcss_t;                     /* 68 B */

typedef struct {
  uint32_t magic, ver, gen;
  uint32_t csum;                  /* word FNV-1a over the struct with csum = 0 (r5c_pccfg_csum) */
  uint32_t scope;                 /* R5C_PCS_* (0 = in scope) */
  uint32_t mac_applies;           /* the glue's count of MAC config applies when the ASN.1 part was taken */
  uint16_t crnti;                 /* mac->crnti */
  uint16_t spf;                   /* slots per frame of the current DL BWP's scs */
  uint16_t sym;                   /* the fabric cell's symbols per slot (ue_pdcch_job_compile) */
  uint8_t n_uss;                  /* pdcch_config->list_SS.count: ss[0 .. n_uss) in OAI's order */
  uint8_t n_ss;                   /* entries used in ss[] */
  int8_t css_ra, css_osi, css_pag;/* ss[] index of get_common_search_space(ra / otherSI / paging SS id), -1 = id -1 */
  int8_t ss0;                     /* ss[] index of mac->search_space_zero (-1: NULL) */
  r5c_pcss_t ss[R5C_PC_MAXSS];
} r5c_pccfg_t;                    /* 36 + 16 * 68 = 1124 B */

_Static_assert(sizeof(r5c_pcstat_t) == 44, "r5c_pcstat_t layout");
_Static_assert(sizeof(r5c_pcrel_t) == 240, "r5c_pcrel_t layout");
_Static_assert(sizeof(r5c_pcss_t) == 68, "r5c_pcss_t layout");
_Static_assert(offsetof(r5c_pccfg_t, ss) == 36, "r5c_pccfg_t header");
_Static_assert(sizeof(r5c_pccfg_t) == 36 + R5C_PC_MAXSS * 68, "r5c_pccfg_t layout");

static inline uint32_t r5c_pccfg_csum(const r5c_pccfg_t *c)
{
  const uint32_t *w = (const uint32_t *)c;
  uint32_t h = 2166136261u;
  for (unsigned i = 0; i < sizeof(*c) / 4; i++)
    h = (h ^ (i == 3 ? 0u : w[i])) * 16777619u; /* word 3 = csum */
  return h;
}
#endif
