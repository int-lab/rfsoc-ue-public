// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant.h: Reference model of ue_ulgrant: interface.
#ifndef UE_ULGRANT_H
#define UE_ULGRANT_H
#include <stdint.h>
#include "ue_fpusch.h"

/* OAI enum values as they reach the fabric in the DCI record (r3) - the bench checks them against OAI's headers */
#define FP_NFAPI_00 0 /* NFAPI_NR_FORMAT_0_0_AND_1_0 */
#define FP_NFAPI_01 1 /* NFAPI_NR_FORMAT_0_1_AND_1_1 */
#define FP_SS_COMMON 1 /* NR_SearchSpace__searchSpaceType_PR_common */
#define FP_SS_USS 2    /* NR_SearchSpace__searchSpaceType_PR_ue_Specific */
#define FP_CSET_0 0    /* NFAPI_NR_CSET_CONFIG_MIB_SIB1 (CORESET 0) */

#define FP_NSLOT 20480 /* 1024 frames x 20 slots */
#define FP_NPID 16
#define FP_DIR 256     /* staging directory entries per queue (seq & 255) */
#define FP_WIN 32      /* entries per queue one TB plan may look at (ULG_REC map width) */
#define FP_TB_MAX 32768

typedef struct {
  uint16_t frame;
  uint8_t slot, fmt, ss_type, cset, psize;
  uint16_t rnti;
  uint64_t pl;
} fp_dci_t;

typedef struct {
  int8_t last_ndi;     /* OAI mirror (ul_harq_info.last_ndi): -1 none */
  uint32_t m_tbs;      /* OAI mirror: ul_harq_info.TBS (bytes) */
  uint16_t m_r;        /* OAI mirror: ul_harq_info.R */
  uint8_t st_valid;    /* TB store: holds this pid's latest new transmission (stored-TB rule) */
  uint8_t st_pending;  /* TB store write response outstanding */
  uint8_t st_epoch;
  uint32_t st_tbs;
  uint32_t st_crc;     /* model only: CRC of the stored TB (the bench's stale-TB check) */
  uint32_t st_gen;     /* model only: the pid's new-data generation the stored TB belongs to */
  uint32_t gen;        /* model only: new-data DCIs seen for this pid (OAI's view) */
  uint8_t m_unknown;   /* OAI's TBS entry is not mirrored (a DCI 0_1 antenna-port value OAI decodes into an odd DMRS) */
} fp_harq_t;

typedef struct {       /* one staging directory entry */
  uint16_t seq, len;
  uint8_t lcid, lcg, used, sent;
  uint32_t off;        /* byte offset in the queue's ring */
} fp_dent_t;

typedef struct {
  fp_dent_t d[FP_DIR];
  uint16_t base;       /* oldest seq not yet released (the ring's read side) */
  uint16_t next;       /* next seq expected from the host */
  uint32_t rd, wr, size; /* ring bytes (8-byte padded entries) */
  uint32_t used_bytes;
} fp_queue_t;

typedef struct {       /* the counters (STATS) */
  uint32_t dci_seen, dci_ours, off, srv_new, srv_retx, srv_nodata, retx_no_tb, frm_hdr, frm_tmo;
  uint32_t ref[FR_N];
  uint32_t inv_all, inv_fork, dfork_drop;
  uint32_t stg_msgs, stg_gap, stg_full, stg_epoch, stg_fmt, stg_dfull;
  uint32_t bytes_sdu, bytes_pad, bsr_sent, phr_sent, phr_noroom;
  uint32_t frm_miss, flush; /* v0.4: framer slots reached too late (no job); FLUSH words (epoch changes) */
} fp_cnt_t;

/* v0.4: the core's timing / framer registers. NOT in fp_cfg_t: fp_cfg_t is stored in the reference vectors
 * (ref/fp_vec.h fpv_cfg_t), so its layout must not change. All zero = the v0.2 rules (late = target slot <= now slot only). */
typedef struct {
  uint8_t frm_off[20];   /* per slot of the 20-slot period: k2 of the DL slot whose slot record decides this UL slot */
  uint16_t sym_tick[14]; /* start tick of symbol l inside the slot (122.88 MHz grid) */
  int32_t ta_off;        /* N_TA,offset + TA in ticks (air = grid - ta_off) */
  uint32_t d_dec;        /* a grant is refused late (FR_LATE) when its lead at the decision is below this (ticks) */
  uint32_t d_frm;        /* the framer frames a slot header-only (time-out) once its lead is <= this (d_ul_f + 246) */
  uint32_t d_hmin;       /* ... but only while the lead is >= this (d_ul_f): later, no job at all (FR_MISS) */
  uint32_t g_tmo;
  uint16_t n_ta_off;     /* job header N_TA_offset [47:32] */
  uint16_t tab_gen;      /* v0.8: table word FPT_GEN = 1023 (the committed table generation; 0 = none) */
  uint8_t gen_chk;       /* v0.8: 1 = the core compares c0's gen with tab_gen */
  uint8_t slot_ndl[20];  /* 0 = a no-UL slot is all-DL, true for every pattern whose mixed slots carry UL symbols (DDDSU). Burst rule: DL slot
       = 14 DL symbols = type 0 and not slot_ndl (fp_slot_dl) */
} fp_tcfg_t;
#define FP_SLOT_TICKS 61440u /* 0.5 ms at 122.88 MHz */

/* Kept by fp_reset (registers). */
typedef struct {
  uint8_t prio[FP_MAX_LC]; /* LC row priority (4 bit): rows are served in ascending prio, equal values in row order
                              (all 0 = row order = OAI's lc_ordered_list); also the order of "the highest-priority LC with
                              data" (short BSR's LCG) */
  uint32_t r0[FP_MAX_LC];  /* round-0 cap per LC row (24 bit, bytes per TB = OAI's PBR target, lc_info->pbr as OAI uses it;
                              0 = infinite: the LC is served in one round). Any cap != 0 -> OAI's two-round LCP (round 1 on
                              the room left, priority order, for the capped LCs) */
  uint8_t excl;            /* bit r: LC row r takes no part in the LCP (OAI: Bj <= 0 or suspended, select_logical_channels);
                              its bytes still count in the BSR */
  uint8_t pol;             /* FPO_* switches */
  uint8_t pad_byte;        /* the padding bytes after the LCID-63 subheader (OAI: 0) */
} fp_pcfg_t;
#define FPO_NOREG 1  /* no regular-BSR reservation on every TB; a BSR is reserved only on the host's trigger flag (c1 bsr_per) */
#define FPO_NOPER 2  /* the host's periodic / trigger flag is ignored */
#define FPO_NOPAD 4  /* no padding BSR: a BSR only when one was reserved in _pre */
#define FPO_NOPHR 8  /* never a PHR (phr_pend stays pending, not counted as no-room) */
#define FPO_SKIP 16  /* an entry that does not fit does not end its LC: the LC's next entries are still tried */

typedef struct {
  fp_harq_t h[FP_NPID];
  uint8_t epoch;
  uint8_t arm_v, dis_v; /* armed from s_arm on (target slots), disarmed from s_dis on */
  uint16_t s_arm, s_dis;
  uint8_t tat_valid;
  uint16_t tat_end;
  uint8_t phr_pend, phr_seq, bsr_per, bsr_seq;
  int16_t ta_cur;
  uint16_t ta_slot;
  uint16_t taken_tag[64]; /* DUP rule: target slot + 1 of the fabric job already emitted for slot & 63 */
  int32_t lc_base[FP_MAX_LC];
  fp_queue_t q[2];      /* 0 = Q_hi, 1 = Q_lo */
  uint16_t rec_seq;
  fp_cnt_t c;
  /* v0.4 */
  fp_tcfg_t tc;          /* registers (kept by fp_reset) */
  fp_pcfg_t pc;          /* v0.5: packing policy registers (kept by fp_reset; zero = OAI) */
  uint16_t now_tick;     /* the tick of `now` at the decision (fp_decide's late rule) */
  uint8_t fr_v;          /* framer running (set at arm, cleared at FLUSH / when it reaches s_dis) */
  uint16_t fr_next;      /* the next slot the framer looks at */
  uint16_t arm_gen;      /* v0.8: the gen of the arm taken last (armed only while tc.tab_gen equals it) */
} fp_state_t;

typedef struct {        /* the big memories (PL DDR / URAM on the board), owned by the bench */
  uint8_t *ring[2];     /* staging rings */
  uint8_t *store;       /* HARQ TB store: 16 x 32 kB */
} fp_mem_t;

enum { FS_NONE = 0, FS_NEW = 1, FS_RETX = 2, FS_RETX_NO_TB = 3 };

typedef struct {
  uint8_t ours;          /* a C-RNTI UL DCI of this UE (format, RNTI, identifier) */
  uint8_t ctx, reason, oai_pdu, ndi_upd, newdata, serve;
  uint16_t dl_abs, ul_abs; /* frame * 20 + slot */
  uint8_t pid, ndi, rv, mcs, qm, tda, S, L, cdm, scid, tpc, bg, C;
  uint16_t rb_start, n_prb, bwp_start, dmrs, r, data_scr, dmrs_scr;
  uint32_t tbs, G;
  int16_t tx_power, pcmax;
  uint8_t ph, pcmax_b;   /* the PHR bytes this grant would carry */
  uint8_t odd;           /* bit 0: a DCI 0_1 antenna-port value OAI decodes into an odd DMRS (not mirrored, refused);
                            bit 1: a reserved-MCS retransmission on such a pid (OAI's TBS unknown, refused) */
} fp_dec_t;

typedef struct {         /* one packed TB (the plan and what the record reports) */
  uint32_t len;          /* = TBS */
  uint16_t base[2];      /* queue base seq at plan time */
  uint32_t map[2];       /* entries packed (bit i = seq base + i) */
  uint32_t qbytes[2];    /* SDU bytes per queue */
  uint32_t n_sdu, sdu_bytes, pad;
  uint8_t bsr_type, bsr_lcg, bsr_idx, phr, ph, pcmax_b;
  uint8_t lcg_idx[8];
  uint32_t crc;
} fp_pack_t;

#ifdef __cplusplus
extern "C" {
#endif
/* arithmetic (exported for the exhaustive benches) */
uint32_t fp_get(uint64_t pl, fp_fld_t f);
int fp_riv(uint32_t riv, uint32_t N, uint16_t *start, uint16_t *size); /* OAI's NRRIV2BW / NRRIV2PRBOFFSET + validity */
uint32_t fp_tbs_bytes(uint32_t qm, uint32_t R, uint32_t nprb, uint32_t L, uint32_t n_dmrs_re);
uint32_t fp_G(uint32_t nprb, uint32_t L, uint32_t cdm, uint32_t ndmrs, uint32_t qm);
uint8_t fp_bg(uint32_t tbs_bytes, uint32_t R);
uint8_t fp_C(uint32_t tbs_bytes, uint8_t bg);
uint8_t fp_bsr_idx(uint32_t value, int is_long);
void fp_power(const fp_cfg_t *cfg, uint32_t qm, uint32_t nprb, uint32_t start, int16_t *tx, int16_t *pcmax, uint8_t *ph,
              uint8_t *pcmax_b);
void fp_phr_bytes(int pcmax, int tx, uint8_t *ph, uint8_t *pcmax_b);
/* state */
void fp_reset(fp_state_t *s);
void fp_inv_all(fp_state_t *s);                  /* every TB-store entry invalid (stored-TB rule: at arm, epoch, dfork_drop, inv_all) */
uint16_t fp_abs(uint16_t frame, uint8_t slot);
/* ue_ulgrant: the decision for one DCI record */
void fp_decide(const fp_cfg_t *cfg, fp_state_t *s, const fp_dci_t *in, uint16_t now_abs, fp_dec_t *out);
/* the outcome of a decided grant: served (1) or not (0, any later reason: late, DDR, ...) - applies the stored-TB rule and the store */
void fp_commit(fp_state_t *s, const fp_dec_t *d, int served, uint32_t tb_crc);
void fp_bresp(fp_state_t *s, uint8_t pid);      /* the TB-store write response of pid's new TB */
/* the packer: plan + TB bytes from the staging directory; the ring is released only by fp_release */
void fp_pack(const fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const fp_dec_t *d, uint8_t *tb, fp_pack_t *p);
void fp_release(fp_state_t *s, const fp_pack_t *p);
/* the job words of a served grant */
int fp_job(const fp_cfg_t *cfg, const fp_state_t *s, const fp_dec_t *d, const uint8_t *tb, uint16_t gain, uint64_t *w,
           uint8_t *last, int cap);
/* ULG_REC */
void fp_rec(fp_state_t *s, const fp_dec_t *d, const fp_pack_t *p, int kind, int32_t lead, uint32_t gather, uint64_t w[FP_REC_WORDS]);
uint64_t fp_rec_get(const uint64_t w[FP_REC_WORDS], int f);
/* ue_ulstage: one UL_STAGE message (UQ1 0x1E payload words); returns 0 when taken, else the stg_* reason (1 gap, 2 epoch,
 * 3 format, 4 full, 5 directory full) - a refused message changes nothing */
int fp_stage_rx(fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const uint64_t *w, uint32_t n, uint16_t now_abs);

int fp_rate_bad(uint32_t tbs_bytes, uint32_t G);            /* (8 TBS + TB CRC) / G > 0.95 */
void fp_flush(fp_state_t *s, uint8_t epoch);
/* v0.8: an arm c0 is refused (FR_GEN, state unchanged) when its gen [47:32] is 0, the table word is 0 or they differ
 * (only on a gen-checking core, tc->gen_chk). */
static inline int fp_gen_refused(uint64_t c0, const fp_tcfg_t *tc)
{
  const uint16_t g = (uint16_t)(c0 >> 32);
  return tc->gen_chk && (g == 0 || tc->tab_gen == 0 || g != tc->tab_gen);
}
int fp_ctl_apply(fp_cfg_t *cfg, fp_state_t *s, int b, uint64_t c); /* one control word c<b> (1 = an arm-state change) */
int32_t fp_tleft(const fp_state_t *s, uint16_t now_abs, uint16_t now_tick, uint16_t t, uint8_t sym); /* ticks to air */
int fp_job_hdr(const fp_cfg_t *cfg, const fp_state_t *s, uint16_t ul_abs, uint64_t *w, uint8_t *last); /* header-only */
uint32_t fp_crc32(const uint8_t *b, uint32_t n);

#define FPM_JOBW 4096
#define FPM_RECS 8
typedef struct {           /* the model of one ue_ulgrant (+ the PL DDR it uses), event by event */
  fp_cfg_t cfg;
  fp_state_t s;
  fp_mem_t mem;            /* rings (as ue_ulstage wrote them) + TB store 16 x 32 kB */
  uint8_t mode;            /* 0 off, 1 shadow (empty staging, no job), 2 authority, 3 mirror shadow (no job) */
  uint16_t gain;           /* job 0x42 gain (gain_q610) */
  uint8_t ep_v;            /* ue_ulstage has an epoch (else its first message FLUSHes) */
  /* outputs of the last event */
  uint64_t job[FPM_JOBW];
  uint8_t jl[FPM_JOBW];
  int njob;
  uint64_t rec[FPM_RECS][FP_REC_WORDS];
  int nrec;
  uint8_t tb[FP_TB_MAX];
} fpm_t;
void fpm_init(fpm_t *m);                                     /* after a FAB_RST UL (registers kept) */
int fpm_stage(fpm_t *m, uint8_t epoch, const uint64_t *w, uint32_t n, uint16_t now_abs); /* ue_ulstage + the dir words */
void fpm_dci(fpm_t *m, const fp_dci_t *in, uint16_t now_abs, uint16_t now_tick, uint32_t gather_ticks);
void fpm_slotrec(fpm_t *m, uint16_t dl_abs, uint16_t now_abs, uint16_t now_tick);
void fpm_idle(fpm_t *m, uint16_t now_abs, uint16_t now_tick);
void fpm_drop(fpm_t *m, uint32_t n);
#ifdef __cplusplus
}
#endif
#endif
