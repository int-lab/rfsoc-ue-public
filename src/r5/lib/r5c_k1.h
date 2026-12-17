/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_k1.h: HARQ-ACK / PUCCH job of a slot on the R5: interface.
 */
/* Design: the HYBRID - the fabric's ue_fack decides every ACK / NACK value at bind time; the R5 builds the UCI_JOB
 * from its own DL decisions (the K1 / PRI / DAI / TPC / CCE of every DCI, r5c_dci_dl's r5c_pdu_t) with OAI's own
 * codebook / PUCCH code; the A53 supplies only what needs OAI's MAC state and is known rx2tx slots ahead: the SR bit
 * (scheduling state) and the periodic CSI payload (measurements) of each UL slot.
 *
 * r5c_k1.c compiles OAI's set_harq_status + nr_ue_harq_dai_cumul, nr_ue_pucch_scheduler (get_downlink_ack with the
 * F-ACK claim hooks, the common-HARQ rule, multiplex_pucch_resource, nr_ue_configure_pucch) and the glue's u7c_pucch
 * + fkh_* (UCI_JOB codebook bookkeeping / packer) verbatim against a reduced MAC rebuilt from r5c_ulcfg_t. Same
 * source on the R5 and x86. */
#ifndef R5C_K1_H
#define R5C_K1_H
#include <stdint.h>
#include "r5c_ulcfg.h"

/* set_harq_status's inputs of one DL DCI (r5c_pdu_t's pri / k1 / dai / tpc / n_cce / N_cce) */
typedef struct {
  int32_t pri, k1, dai, tpc, n_cce, N_cce;
} r5c_k1_dci_t;

/* the A53's part of PUCCH occasion (frame, slot) = what OAI's own trigger_periodic_scheduling_request /
   nr_get_csi_measurements gave for it on the A53 (posted at its build-ahead), + the TX timing of the slot (fkh_off) */
typedef struct {
  int16_t frame, slot;
  int8_t sr_on, sr_payload, csi_n, pusch_overlap; /* SR occasion (true return); its payload; CSI reports (0 / 1); a PUSCH of
                                                     this slot overlaps a PUCCH symbol (the R5 refuses: UCI on PUSCH = A53) */
  int16_t sr_res_id, csi_res_id;                  /* PUCCH resource ids (pucch_ResourceId) */
  int32_t n_sr, p1_bits, p2_bits, nta, ta;        /* nta / ta: N_TA_offset / timing_advance in samples at fs_hz */
  uint32_t fs_hz, gain, seq, pad;                 /* samples_per_subframe * 1000; u7c_opt_t gain (the glue's ul_gain()); UCI_JOB seq */
  uint64_t p1, p2;
} r5c_ucipart_t; /* 64 B */

/* the PUCCH PDU fields (fapi_nr_ul_config_pucch_pdu, all but pucch_tx_power: the fabric does not take it, see the note) */
#define R5C_PUCCH_FIELDS(X)                                                                                                    \
  X(rnti) X(bwp_size) X(bwp_start) X(format_type) X(start_symbol_index) X(nr_of_symbols) X(prb_start) X(prb_size) X(hopping_id) \
  X(freq_hop_flag) X(group_hop_flag) X(sequence_hop_flag) X(second_hop_prb) X(initial_cyclic_shift) X(time_domain_occ_idx)      \
  X(add_dmrs_flag) X(dmrs_scrambling_id) X(data_scrambling_id) X(dmrs_cyclic_shift) X(pi_2bpsk) X(mcs) X(pre_dft_occ_idx)       \
  X(pre_dft_occ_len) X(n_bit)
#define R5C_K1_X(f) uint32_t f;
typedef struct {
  R5C_PUCCH_FIELDS(R5C_K1_X)
  uint32_t pad;
  uint64_t payload;
} r5c_pucch_t;

enum {
  R5C_K1_NONE = 0,    /* no PUCCH in this slot (nothing to send) */
  R5C_K1_UCI = 1,     /* one PUCCH: the UCI_JOB words are in out->w (F-ACK path) */
  R5C_K1_REFUSE = 2,  /* outside the R5's scope (reason in out->refuse): the A53 path serves this occasion */
  R5C_K1_ASSERT = 3,  /* OAI's code hit an AssertFatal (OAI would abort): nothing sent */
  R5C_K1_NO_CFG = 4,
};
enum { R5C_K1_RF_CFG = 1, R5C_K1_RF_PUSCH = 2, R5C_K1_RF_NPDU = 4, R5C_K1_RF_U7C = 8, R5C_K1_RF_F0 = 16, R5C_K1_RF_FKH = 32,
       R5C_K1_RF_RAPUCCH = 64, R5C_K1_RF_PRI = 128 };

typedef struct {
  int rc, refuse, assert_line;
  uint32_t log_w, log_e;
  int n_pdu;                  /* PUCCH PDUs OAI's scheduler made (0..3) */
  r5c_pucch_t pdu[3];
  int n_harq, n_pend;         /* the codebook size, pending (bound) positions */
  int nw;                     /* UCI_JOB words (5 + nb) */
  uint64_t w[13];             /* the UCI_JOB (fkh_uci_pack) */
} r5c_k1_out_t;

int r5c_k1_apply_cfg(const r5c_ulcfg_t *c); /* 0 or the refuse reasons; keeps the HARQ-ACK table */
void r5c_k1_flush(void);                    /* OAI's HARQ epoch (flush_harq_buffers): the HARQ-ACK table cleared */
/* one DL DCI at (frame, slot) for HARQ id pid / codeword cw: OAI's set_harq_status on the R5's table; tag != 0 = the PDSCH job's
   handle (the fabric decodes it: its bit is bound, F-ACK); tag 0 = no board job (its bit is OAI's constant NACK) */
int r5c_k1_dl(int frame, int slot, int pid, int cw, const r5c_k1_dci_t *d, uint32_t tag);
/* the PUCCH occasion (frame, slot) of a UL slot: OAI's nr_ue_pucch_scheduler + the F-ACK UCI_JOB */
int r5c_k1_occasion(const r5c_ucipart_t *a, r5c_k1_out_t *o);
/* the HARQ-ACK table entry (pid, cw) as OAI's NR_UE_DL_HARQ_STATUS_t K1 fields (host test: compared with OAI's mac) */
void r5c_k1_harq(int pid, int cw, int32_t v[12]);
/* constants of the shim (host test compares them with OAI's headers) */
extern const char *const r5c_k1_const_names[];
int r5c_k1_consts(long *v, int n);
#endif
