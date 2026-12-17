/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_hooks.h: The hook functions that the patched OAI files call (weak symbols: inactive without the glue).
 */
/* ue_fab_hooks.h -- the OAI side of the fabric stages. Everything is inactive unless the environment has UE_FAB or
 * UE_FAB_SHADOW != 0 AND the radio plugin exports the transport (ue_fab_tp_open, plugin 2.0). The functions are WEAK
 * references, so the PHY / MAC libraries that are also linked into the simulators (nr_dlsim, nr_ulsim) link without
 * ue_fab.c: always call through the ue_fab_m() test (0 = off). */
#ifndef UE_FAB_HOOKS_H
#define UE_FAB_HOOKS_H
#include <stdint.h>
/* UE_FAB bits: 1 PDSCH, 2 MEAS, 4 UL, 8 PDCCH, 16 early slot start, 32 SSB-only REs; returns (authority | shadow) */
int ue_fab_mode(void) __attribute__((weak));
/* the glue's one-time init, called ONCE by UE_thread after the device is loaded and started; before it ue_fab_mode()
 * answers 0 (off) to every hook (OAI's MAC init / RRC run hooks before the radio plugin is loaded) */
void ue_fab_start(void) __attribute__((weak));
/* every function returns "not F-ACK" / does nothing unless UE_FAB has bit 64 and F-ACK is in force. nowait: 1 = skip
 * this RX slot's tx_wait_for_dlsch increment (the core skips the matching join). cb_*: get_downlink_ack's codebook
 * (begin, claim an entry without decode result, the claimed position, a doubled position, end with the final size).
 * f0: nr_ue_configure_pucch's F0 m_CS inputs. msg4_skip: 1 = do not build OAI's late Msg4 PUCCH (ra_pucch) for
 * an occasion get_downlink_ack already served */
int ue_fab_fack_nowait(int frame, int slot) __attribute__((weak));
void ue_fab_fack_cb_begin(int frame, int slot) __attribute__((weak));
int ue_fab_fack_cb_claim(int frame, int slot, int cw, int pid, int *ack) __attribute__((weak));
void ue_fab_fack_cb_pos(int frame, int slot, int idx) __attribute__((weak));
void ue_fab_fack_cb_drop(int frame, int slot, int idx) __attribute__((weak));
void ue_fab_fack_cb_end(int frame, int slot, int n_harq, int two_tb) __attribute__((weak));
void ue_fab_fack_f0(int frame, int slot, int n_harq, int n_sr, int ack_payload, int sr_payload) __attribute__((weak));
int ue_fab_fack_msg4_skip(void) __attribute__((weak));
int ue_fab_fack_dlv_ok(int ul_frame, int ul_slot) __attribute__((weak));
/* OAI's rx2tx split into the UL build-ahead B (= rx2tx) and the K1 floor k1_min. Off (no UE_FAB_B6D_K1MIN, or
 * refused): relief 0, noinc / nojoin / in_pass / msg4_late 0, main_pucch 1, the rest no-ops. k1_relief: B - k1_min
 * (OAI's K1 asserts use rx2tx - relief); noinc / nojoin: 1 = a PDSCH with K1 < B (no tx_wait increment, no PHY
 * barrier join: one rule on the TB's own K1; site 2 = the normal decode end, 0 / 1 / 3 the error exits)
 * tx_created: UE_thread created TX slot (frame, slot) with TX stamp ts; main_pucch: 0 = the main build leaves OAI's PUCCH
 * scheduler to the UCI pass; uci_pass: UE_thread after the RX slot's DCIs (TX slot n + k1_min); pass_decided: the pass's PUCCH
 * decision is taken (under if_mutex); in_pass: 1 inside the pass (no UCI on PUSCH there); msg4_late: 1 = the Msg4's occasion is
 * already decided (no ra_pucch); dci: set_harq_status's DCI (K1, occasion) */
long ue_fab_b6d_k1_relief(void) __attribute__((weak));
/* UE_FAB_TBLOG: nr_ue_configure_pucch built a PUCCH that carries CSI part 1 (p1_bits > 0): HARQ bits + payload, SR,
 * the CSI part-1 payload as put on air, and the RI index / i2 sent / i2 measured / CQI of the last RI-PMI-CQI payload
 * (-1: none) */
void ue_fab_tblog_uci(int frame, int slot, int fmt, int n_harq, uint32_t ack, int n_sr, int sr, int p1_bits, uint64_t p1, int ri,
                      int i2, int i2_meas, int cqi) __attribute__((weak));
int ue_fab_b6d_noinc(int k1) __attribute__((weak));
int ue_fab_b6d_nojoin(int k1, int site) __attribute__((weak));
void ue_fab_b6d_tx_created(int frame, int slot, int tx_slot_type, int64_t ts) __attribute__((weak));
int ue_fab_b6d_main_pucch(int frame, int slot) __attribute__((weak));
void ue_fab_b6d_uci_pass(void *ue, const void *proc) __attribute__((weak));
void ue_fab_b6d_pass_decided(int frame, int slot) __attribute__((weak));
int ue_fab_b6d_in_pass(void) __attribute__((weak));
int ue_fab_b6d_msg4_late(int ul_frame, int ul_slot) __attribute__((weak));
void ue_fab_b6d_dci(int cw, int pid, int k1, int ul_frame, int ul_slot) __attribute__((weak));
/* OAI's MAC: the UCI pass's PUCCH scheduler run; out = fapi_nr_ul_config_pucch_pdu[cap] */
typedef struct {
  int other;            /* non-PUCCH PDUs left in the slot's ul_config */
  int pusch_s, pusch_l; /* the first PUSCH PDU still in it (l = 0: none) */
  int64_t ifm_ns;       /* the wait for mac->if_mutex */
} ue_fab_b6d_pass_info_t;
int nr_ue_b6d_pucch_pass(int mod_id, int frame, int slot, void *out, int cap, ue_fab_b6d_pass_info_t *info);
/* P6 / P13: once per slot in UE_thread before the radio read (slot boundary: watchdog, SIGUSR1 masks, SLOT_TICK mode) */
void ue_fab_slot(void *ue, int frame, int slot) __attribute__((weak));
/* P9 / P12 job sends: UE_dl_preprocessing right after the MAC's dl_indication (search spaces and CSI PDUs known) */
void ue_fab_pre(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* P7: UE_dl_preprocessing right after pdcch_processing (the PDSCH PDU is known): job + owner + registration */
void ue_fab_p7(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* UE_dl_preprocessing's PBCH. UE_FAB_PBCH_ASYNC=1 (C6 armed): an SSB slot's PBCH runs on a helper thread, the slot's
  dlsch init stays here, OAI's sampleShift is taken at a later DL slot of the frame; off: = pbch_processing */
int ue_fab_pbch(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* P8: pdsch_processing, per codeword: 1 = the board (or an immediate NACK) handles it, skip OAI's PDSCH */
int ue_fab_p8(void *ue, const void *proc, void *phy_data, int cw) __attribute__((weak));
/* P8 shadow: OAI's own result of a TB, after nr_dlsch_decoding */
void ue_fab_p8_oai(int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len) __attribute__((weak));
/* P9: 1 = skip OAI's CSI-IM (res = -1) / CSI-RS resource res of this slot (the board measures it) */
int ue_fab_p9(void *ue, const void *proc, void *phy_data, int res) __attribute__((weak));
/* P9 shadow: OAI's own result of one CSI occasion, compared per occasion with the board's record (through the finisher).
 * kind 1 = CSI-RS resource res (csi_rx.c nr_ue_csi_rs_procedures, right before its report); kind 2 = CSI-IM (res -1;
 * phy_procedures_nr_ue.c right after nr_ue_csi_im_procedures, only im_power set) */
typedef struct {
  int bitmap;
  uint32_t rsrp, noise, noise_used, im_power;
  int rsrp_dBm, gain_term, log2_maxh, ri, i11, i12, i13, i2, sinr, cqi;
} ue_fab_p9_oai_t;
/* returns 1 = do not send OAI's own report of this CSI-RS occasion; csi_rx.c then returns right after the hook (never
 * for TRS, csi_type 0) */
int ue_fab_p9_oai(int frame, int slot, int kind, int res, const ue_fab_p9_oai_t *v) __attribute__((weak));
/* SLOT_TX(s) starts (processSlotTX, before the MAC's ul_indication): the MEAS order check of P9 */
void ue_fab_txs(int frame, int slot) __attribute__((weak));
/* P10: 1 = the board generates this UL slot (skip OAI's ULSCH / PUCCH / SRS / PRACH and OFDM) */
int ue_fab_p10(void *ue, const void *proc, void *phy_data_tx) __attribute__((weak));
/* P11: 1 = send nothing for this TX slot (UL authority: the job carries the time stamp) */
int ue_fab_p11(int frame, int slot) __attribute__((weak));
/* P12: 1 = the DCIs of this slot came from the board and were handed to the MAC (OAI's pdcch_processing is skipped) */
int ue_fab_p12(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* SSB-only REs: a symbol without board REs; 1 = zero-filled here (counted) */
int ue_fab_p14(int slot, int symbol, int n_re, void *rxdataF_sym) __attribute__((weak));
/* pbch_process after OAI's PBCH decode: ok = CRC ok, UE->freq_offset, the SSB RSRP (dBm) of that SSB (read-only
 * counters); the MAC applied a new cell-group configuration */
void ue_fab_c6_pbch(int ok, double freq_offset, int rsrp_dBm) __attribute__((weak));
void ue_fab_c6_maccfg(void) __attribute__((weak));
/* resync (nr-ue.c after the TX barriers were reset) */
void ue_fab_resync_hook(void) __attribute__((weak));
void ue_fab_si_stash(int si) __attribute__((weak));
/* MAC (nr_ue_scheduler.c, before init_RA): 1 = do not start the random access yet (the UL shadow / authority is not
  on: tables, FABSRC, FAB_EN UL); bounded in the glue (UE_FAB_RA_HOLD_MS, default 3000) */
int ue_fab_ra_hold(int frame, int slot) __attribute__((weak));
/* OAI's own DCI list of the slot, right before nr_pdcch_dci_indication's dl_indication (dci_nr.c); goes to the
 *       PDCCH comparator. Returns 1 = skip OAI's dl_indication; never waits. */
int ue_fab_p12s(const void *proc, void *phy_data, const void *dci_ind) __attribute__((weak));
/* UE_dl_preprocessing right after P7: OAI's own pdcch_processing on the saved search spaces of a slot whose
 *       DCIs came from the board; its list goes to the comparator only */
void ue_fab_p12a(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* the MAC's if_mutex wait in nr_ue_dl_indication (ns), for P12's histogram */
void ue_fab_ifm(int64_t wait_ns) __attribute__((weak));
/* nr-ue.c right after the read's clock_gettime: for a slot read early (or caught up), the TX deadline's reference
 *       becomes the clock model's wall time of rx_end = rx_timestamp + readBlockSize (board time); ts = struct timespec *
 *       (CLOCK_REALTIME, OAI's), changed in place */
void ue_fab_p13c(int frame, int slot, void *ts, int64_t rx_end) __attribute__((weak));
/* RU_write: OAI's "Deadline missed" (logged 1 in 1000): every miss counted (tx_deadline_missed) */
void ue_fab_txdl_miss(int frame, int slot) __attribute__((weak));
/* UE_dl_processing (the DL actor) before pdsch_processing: an early slot with a software RE consumer waits for its
 *       REs (bounded: T + slot + re_timeout, wall backstop) */
void ue_fab_p13d(void *ue, const void *proc, void *phy_data) __attribute__((weak));
/* pdcch_processing before OAI's own decode: an early slot waits for its CORESET symbols (bounded: T + (last +
 *       1) x 35.68 + 300 us, wall backstop) */
void ue_fab_p13e(void *ue, const void *proc, int last_symb) __attribute__((weak));
/* pbch_processing before OAI starts a known-neighbour measurement task: 1 = skip it (the slot was read early or
 *       caught up: its time-domain samples are not in); EARLY off -> 0 */
int ue_fab_p13n(const void *proc) __attribute__((weak));
/* ue_ta_procedures: a TA command applied N slots after its target (ta_apply_lag) */
void ue_fab_ta_lag(int slots) __attribute__((weak));
/* every function returns OAI's value / does nothing unless UE_FAB has bit 128 (and 64) AND F-PUSCH is in force (armed for
 * the slot). */

typedef struct {       /* H2: OAI's PUSCH PDU of a C-RNTI grant (nr_config_pusch_pdu's result), plain types */
  int dl_frame, dl_slot, ul_frame, ul_slot;
  int pid, ndi, newdata, rv, mcs, qm, start_symbol, nr_symbols, rb_start, rb_size;
  uint32_t tbs;
  int tx_power, pcmax;
} ue_fab_fp_pdu_t;
int ue_fab_fp_k2ok(int frame, int slot, long k2) __attribute__((weak));         /* H1: 1 = do not skip a k2 < rx2tx grant */
int ue_fab_fp_pusch(const ue_fab_fp_pdu_t *p) __attribute__((weak));            /* H2: 1 = fabric-served: take the PDU out */
uint32_t ue_fab_fp_staged(int lcid) __attribute__((weak));                      /* H3: staged-unsent bytes of this LCID */
int ue_fab_fp_bsrsent(int frame, int slot) __attribute__((weak));               /* H4: TX slot carries a fabric-served grant */
void ue_fab_fp_stage(void *mac, int frame, int slot) __attribute__((weak));     /* H5: the staging step (MAC TX context) */
void ue_fab_fp_harq_flush(void) __attribute__((weak));                          /* H6: OAI flushed its HARQ state */
int ue_fab_fp_tb(void *mac, int frame, int slot, int pid, uint32_t tbs, uint8_t *buf) __attribute__((weak)); /* H10: mode 3's TB: > 0 buf filled, < 0 DTX, 0 OAI */
void ue_fab_fp_pl(void *mac, int frame, int slot) __attribute__((weak));     /* H11: OAI's MAC stored a new own-SSB RSRP */
/* UE_FAB_UL2S - nr_ue_get_sdu's start (before nr_update_bsr) and end (OAI's MAC PDU built) */
void ue_fab_ul2s_pre(void *mac, int frame, int slot) __attribute__((weak));
void ue_fab_ul2s_post(void *mac, int frame, int slot, const uint8_t *tb, uint32_t tbs, int tx_power, int pcmax) __attribute__((weak));
void ue_fab_fp_cfg_pre(void) __attribute__((weak));                             /* H9: before OAI applies a CellGroupConfig */
void ue_fab_fp_cfg_post(int kind, long key) __attribute__((weak));              /* a MAC config apply ended (under if_mutex): kind 0 other, 1 CellGroupConfig, 2 MIB (key = its table-relevant fields) */
/* MAC helpers: H5's RLC pull as fill_mac_sdu does it (Bj decremented); H7: OAI's "BSR sent" (bsr_type: 0 none, 1
  long, 2 short, 3 long trunc, 4 short trunc) and "PHR sent" actions for a served ULG_REC, under if_mutex */
int nr_ue_fp_pull(void *mac, int lcid, uint8_t *buf, int max);
void nr_ue_fp_ce_sent(int mod_id, int bsr_type, int phr);
static inline int ue_fab_m(void)
{
  return ue_fab_mode ? ue_fab_mode() : 0;
}
/* UE_thread's per-slot CPU timer, UE_FAB_SLOT_CPU=1 (read once by ue_fab_start, also with the UE_FAB gate closed).
 * CLOCK_THREAD_CPUTIME_ID at the slot body's start and end (nr-ue.c, "absolute_slot++" .. the TX barrier update) and
 * at every segment switch: the slot's on-CPU time split into OAI MAC / RRC (slot and DL indications, RRC timers, the
 * MAC's DCI delivery from P12), the glue (ue_re / ue_fab hooks, P12's wait and checks), PBCH, OAI's PDCCH
 * (pdcch_processing minus P12), the radio read, and the rest. Histograms (1 us bins to 2 ms + overflow) in the STATS
 * line (10-s window) and END (whole run). Off (default): one load + branch per mark, nothing else. Only nr-ue.c
 * (nr-uesoftmodem with ue_fab.c) uses these. */
enum { UE_FAB_CT_OTHER = 0, UE_FAB_CT_MAC, UE_FAB_CT_GLUE, UE_FAB_CT_PBCH, UE_FAB_CT_PDCCH, UE_FAB_CT_READ, UE_FAB_CT_N };
extern int ue_fab_ct_on;
void ue_fab_ct_begin(void);
int ue_fab_ct_sw(int seg); /* switch to seg, return the previous segment */
void ue_fab_ct_end(void);
#define UE_FAB_CT_BEGIN() do { if (ue_fab_ct_on) ue_fab_ct_begin(); } while (0)
#define UE_FAB_CT(seg) (ue_fab_ct_on ? ue_fab_ct_sw(seg) : 0)
#define UE_FAB_CT_END() do { if (ue_fab_ct_on) ue_fab_ct_end(); } while (0)
#endif
