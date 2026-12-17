/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u7_jobc.h: Uplink job compiler: interface.
 */
/* the uplink job compiler in C.
 *
 * In plain words: once per UL slot, OAI's UE MAC hands its PHY a list of PDUs (fapi_nr_ul_config_request_t: PUSCH /
 * PUCCH / PRACH / SRS, nfapi/open-nFAPI/nfapi/public_inc/fapi_nr_ue_interface.h:182-419) plus the PUSCH TB. In OAI
 * the PHY turns them into a time-domain slot (phy_procedures_nrUE_TX, phy_procedures_nr_ue.c:323 / :337). This
 * library builds those words from OAI's own structs. It is the C form of Python compilers and is checked word for
 * word against them.
 *
 * Derived values come from OAI's own functions, linked from OAI v3.0.0's libraries with OAI's compile flags:
 *   PUSCH G           nr_get_G (nr_tbs_tools.c), with the inputs nr_ue_ulsch_procedures uses (nr_ulsch_ue.c:832-865)
 *   PRACH K, k_bar    get_prach_K, get_PRACH_k_bar (common/utils/nr/nr_common.c:1191, :1167) SRS first k, M_sc
 *   generate_srs_nr (nr_phy_common_srs.c:127) run on a scratch grid, k_0_p read back (as gen_srs_table.c), get_m_srs
 *   (nr_common.c:1293); also gives the per-k table for the config upload Transcribed from OAI (no callable function
 *   exists; file:line cited at each place): the PRACH preamble -> root slot / cyclic shift and Ncp / dftlen / copies
 *   / prach_start arithmetic of generate_nr_prach (nr_prach.c:28-340).
 *
 * Scope: no UCI on PUSCH, no transform precoding, PT-RS, DMRS type 2, hopping, >1 layer; PUCCH F0 / F1 / F2 (<= 11
 * bits); PRACH short sequences, unrestricted set; SRS 1 port, no hopping. Anything else is refused with a U7C_* code
 * (the host then keeps that slot in OAI's software path and counts it); a field that does not fit its bits is
 * refused, never truncated. */
#ifndef U7_JOBC_H
#define U7_JOBC_H
#include <stdint.h>
#include "u9_words.h"
#include "fapi_nr_ue_interface.h"

/* descriptor types (ue_u7_ul.h) */
enum { U7C_HDR = 0x40, U7C_CW = 0x41, U7C_MAP = 0x42, U7C_PUCCH = 0x43, U7C_PRACH = 0x44, U7C_SRS = 0x45 };

/* compiler verdicts: 0 = compiled; else why the PDU cannot go to the fabric */
enum {
  U7C_OK = 0,
  U7C_REJ_FIELD = 1,      /* a value does not fit its descriptor bits / is out of the fabric's range */
  U7C_REJ_UCI = 2,
  U7C_REJ_TP = 3,         /* transform precoding */
  U7C_REJ_PTRS = 4,       /* PT-RS (pdu_bit_map bit) */
  U7C_REJ_LAYERS = 5,     /* nrOfLayers != 1 or DMRS port other than 1000 */
  U7C_REJ_DMRS = 6,       /* DMRS type 2 */
  U7C_REJ_HOP = 7,        /* PUSCH frequency hopping / SRS hopping / PUCCH group or sequence hopping */
  U7C_REJ_ALLOC = 8,      /* PUSCH type-0 allocation or interleaved VRB */
  U7C_REJ_NOTB = 9,       /* PUSCH without TB bytes, or TB size 0 */
  U7C_REJ_PUCCH_FMT = 10, /* PUCCH format 3 / 4 */
  U7C_REJ_F2_BITS = 11,
  U7C_REJ_PRACH_LONG = 12,/* long sequence (839) or a dftlen other than 4096 / 2048 / 1024 */
  U7C_REJ_PRACH_RS = 13,  /* restricted set */
  U7C_REJ_SRS_PORTS = 14, /* more than 1 SRS port */
  U7C_REJ_SRS_OAI = 15,   /* OAI's generate_srs_nr refused the configuration */
  U7C_REJ_LIMIT = 16,     /* more PDUs of a kind than the fabric takes per slot (1 PUSCH, 2 PUCCH, 1 PRACH, 1 SRS) */
  U7C_REJ_BUF = 17,       /* output buffer too small */
};
const char *u7c_rej_name(int code);

/* the cell, as OAI's UE PHY has it (NR_DL_FRAME_PARMS + fapi_nr_config_request_t), filled once per CONFIG */
#define U7C_MAX_FD 8
typedef struct {
  int fft;                  /* fp->ofdm_symbol_size */
  int n_rb_ul;              /* fp->N_RB_UL */
  int mu;                   /* fp->numerology_index (the PUSCH SCS) */
  int samples_per_subframe; /* fp->samples_per_subframe */
  int slots_per_subframe;   /* fp->slots_per_subframe */
  int nb_prefix_samples, nb_prefix_samples0; /* fp-> (prach_start for a start symbol != 0) */
  /* nrUE_config.prach_config (generate_nr_prach reads these, nr_prach.c:35-40) */
  int prach_sequence_length; /* 0 = 839, 1 = 139 */
  int prach_mu;              /* prach_sub_c_spacing */
  int n_fd;                  /* num_prach_fd_occasions */
  int k1[U7C_MAX_FD];        /* num_prach_fd_occasions_list[i].k1 (msg1-FrequencyStart, PRBs) */
} u7c_cell_t;

/* one UL slot: what the header descriptor carries besides the PDUs */
typedef struct {
  int frame, slot;
  int burst_start, burst_end; /* header [28], [29] */
  int ta_target;              /* header [30] */
  uint16_t n_ta_offset;       /* samples, header [47:32] */
  int32_t ta;                 /* samples, signed, header p1 */
  uint16_t seq;               /* host sequence number, header [63:48] */
} u7c_slot_t;

/* host choices per PDU (not in OAI's PDU) */
typedef struct {
  uint16_t gain;
  uint16_t pdu_index;     /* PUSCH: dlsch_front's pdu index (pairs CW and MAP in the chain) */
  uint8_t srs_table_slot; /* SRS: which of the 4 downloaded sequence tables (host cache) */
} u7c_opt_t;

/* compiler context: cell + OAI scratch for generate_srs_nr + a one-entry SRS cache */
typedef struct {
  u7c_cell_t cell;
  int16_t *srs_scratch;  /* 14 x fft c16, for generate_srs_nr */
  uint8_t srs_key[sizeof(fapi_nr_ul_config_srs_pdu)];
  int srs_key_valid;
  int srs_rej;
  int srs_first, srs_ktc, srs_msc, srs_l0, srs_nsym;
  /* counters (the host's stats) */
  uint32_t n_slots, n_desc, n_rej[32], n_dropped_prach_slot;
} u7c_ctx_t;

/* init: allocates the SRS scratch grid; gen_ul_refsig = 1 when OAI's generate_ul_reference_signal_sequences has not
 * run in this process yet (unit tests; nr-uesoftmodem has run it at init) */
int u7c_init(u7c_ctx_t *c, const u7c_cell_t *cell, int gen_ul_refsig);
void u7c_free(u7c_ctx_t *c);

/* single descriptors: payload words only (the H word {type, len} and TLAST are added by u7c_desc / u7c_slot).
 * Each returns U7C_OK or a U7C_REJ_* code; on a reject the words are still filled where the fields allow (for
 * diagnostics), *fab_rej (optional) = 1 when the fabric's own parser check would refuse them (ue_ul_job rules). */
int u7c_pusch(const u7c_ctx_t *c, const nfapi_nr_ue_pusch_pdu_t *p, const uint8_t *tb, const u7c_opt_t *o, int slot,
              int frame, uint64_t cw[2], uint64_t map[4], uint32_t *G_out);
int u7c_pucch(const u7c_ctx_t *c, const fapi_nr_ul_config_pucch_pdu *p, const u7c_opt_t *o, int slot, uint64_t w[3],
              int *fab_rej);
int u7c_prach(const u7c_ctx_t *c, const fapi_nr_ul_config_prach_pdu *p, const u7c_opt_t *o, int slot, uint64_t w[3],
              int *dftlen_out);
int u7c_srs(u7c_ctx_t *c, const fapi_nr_ul_config_srs_pdu *p, const u7c_opt_t *o, uint64_t w[2]);
/* the SRS per-k table for the config upload (ue_srs): M_sc words {Q [31:16], I [15:0]} at amp; returns
 * M_sc or < 0 */
int u7c_srs_table(u7c_ctx_t *c, const fapi_nr_ul_config_srs_pdu *p, int amp, uint32_t *tab, int cap);

/* one whole UL slot: header + descriptors in the fabric's order (PRACH first; then PUSCH_CW, PUSCH_MAP, SRS, PUCCH in
 * OAI's PDU order). pdus = OAI's list (ul_config->ul_config_list, up to FAPI_NR_END), opt[i] per PDU, tb = the PUSCH
 * TB. In a PRACH slot only the PRACH goes; refused PDUs are left out and counted. Returns the number of descriptors
 * written, < 0 on a buffer overflow; rej[i] = verdict per PDU. */
int u7c_slot(u7c_ctx_t *c, const u7c_slot_t *s, const fapi_nr_ul_config_request_pdu_t *pdus, int n_pdus,
             const u7c_opt_t *opt, const uint8_t *tb, u9w_buf_t *out, int *rej);

/* framing helpers (u7_harness.py desc / hdr_desc) */
void u7c_desc(u9w_buf_t *b, int type, const uint64_t *payload, int n);
void u7c_hdr(u9w_buf_t *b, const u7c_slot_t *s, int n_desc, int n_rb, int prach);
/* the slot's burst flags (header [28] / [29]; ue_ultime2 trims the unused symbols before the first used one of a
  START slot and after the last used one of an END slot, and puts START / END on the first / last symbol it sends)
  from the TDD pattern, OAI's RU_write rule (nr-ue.c): a UL / mixed slot after a DL slot starts a burst, one before
  a DL slot ends it (a lone UL slot both). A DL slot (cur_dl) or FDD (all 0): none. prev_dl / cur_dl / next_dl: the
  previous / this / the next slot is a full DL slot. */
void u7c_burst_tdd(u7c_slot_t *s, int prev_dl, int cur_dl, int next_dl);

/*   ue_prach_xu_ctl X_u rows, 139 words per row, row r at word 139 r (ue_prach.cpp: base = root * 139)
 *   ue_prach_ru_ctl  the 139-entry phasor table (one table for every cyclic shift); window 4 KB
 *   ue_srs_seq_ctl   4 table slots x 1632 words (ue_srs.cpp: base = slot * 1632); window 32 KB
 * Word format of all three: {Q [31:16], I [15:0]} (int16 each), little-endian in the MEMW hex. */
#define U7C_NZC 139
#define U7C_XU_ROWS 64
#define U7C_SRS_SLOTS 4
#define U7C_SRS_MAXSC 1632
/* X_u: row r = OAI's ue->X_u[r][0 .. 138] as generate_nr_prach computes it (compute_nr_prach_seq(prach_sequence_length,
 * num_root_sequences, prach_root_sequence_index), nr_prach.c:49-54). Writes min(num_sequences, cap_words / 139) whole
 * rows; returns the number of rows (< 0: bad input, U7C_REJ_PRACH_LONG for the 839 sequence) */
int u7c_prach_xu_table(int prach_sequence_length, int num_sequences, int root_seq_idx, uint32_t *w, int cap_words);
/* the phasor table ru[offset2] = ((int16)floor(32767 cos w), (int16)floor(32767 sin w)), w = 2 pi offset2 / 139 in
 * double, OAI's expression (nr_prach.c:313-314) */
void u7c_prach_ru_table(uint32_t ru[U7C_NZC]);
/* the X_u row (= the descriptor's root slot [5:0]) a PRACH PDU reads: preamble_offset of nr_prach.c:85-90 (unrestricted
 * set; first_nonzero_root_idx is 0 there). < 0: the fabric cannot make it (restricted set / long sequence / bad N_CS) */
int u7c_prach_row(const fapi_nr_ul_config_prach_pdu *p);

/* the loader. ctl(ctx, line, reply, size): one ue_radiod command line, 0 when the reply starts with "OK" (the reply
 * is always read whole). The plugin's ue_fab_tp_ctl is such a function. */
typedef int (*u7c_ctl_fn)(void *ctx, const char *cmd, char *rep, int rsz);
typedef struct {
  int memw_lines, memr_lines, words; /* commands sent, words read back and compared */
  int bad_word;                      /* first differing word (index from 0 in w), -1 none */
  uint32_t got, want;                /* at bad_word */
  char reply[160];                   /* the daemon's reply of a failed command (cut) */
} u7c_load_st_t;
enum { U7C_LD_OK = 0, U7C_LD_BOUNDS = -1, U7C_LD_MEMW = -2, U7C_LD_MEMR = -3, U7C_LD_DIFF = -4, U7C_LD_ARG = -5 };
#define U7C_LD_MAXCHUNK 256 /* words per MEMW / MEMR line (MEMR's own limit; 256 words = 2 kB of hex) */
/* MEMW w[0 .. n-1] to words first .. first + n - 1 of seg (chunk words per line), then MEMR all of it back and
 * compare word by word. seg_words = the segment's size in words: a load outside it is refused HERE and nothing is
 * sent (ue_radiod switches TX off on a refused command, safety rule). Returns U7C_LD_OK or a U7C_LD_* code (st says
 * where). */
int u7c_mem_load(u7c_ctl_fn ctl, void *ctx, const char *seg, int first, const uint32_t *w, int n, int seg_words, int chunk,
                 u7c_load_st_t *st);
const char *u7c_ld_name(int code);
#endif
