/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_b6d.h: Separate limits for the uplink processing time (K2) and the HARQ-ACK delay (K1): interface.
 */
/* The K1/K2 split, host side.
 *
 * In plain words: OAI's UE uses one number, rx2tx, for two different things: how many slots ahead it builds an uplink
 * slot (the PUSCH needs 4 on this host) and the smallest K1 it accepts. The K1/K2 split separates the two
 *   - build-ahead B = rx2tx (4): TX slot n + B is still created in RX iteration n; PUSCH, PRACH, SRS, Msg3, RAR timing, TA and
 *     the k2 floor stay on B (OAI's own rules);
 *   - K1 floor k1_min (2): OAI's two "K1 >= rx2tx" asserts use k1_min instead;
 *   - every PUCCH of an uplink slot s that was created while F-ACK was in force is decided by a "UCI pass" in RX iteration
 *     s - k1_min, after that iteration's DCIs (OAI's own PUCCH scheduler: HARQ-ACK codebook, SR, periodic CSI); the main build
 *     of slot s (at s - B) leaves the PUCCH out and sends a header-only main job if nothing else is in the slot; the pass sends
 *     the UCI_JOB (F-ACK binds the board-decoded bits);
 *   - a PDSCH with K1 < B never holds the TX barrier: its TX slot was created before its DCI. This file is the pure-C
 *     part, testable without OAI: the per-TX-slot ownership records, the UCI pass's decisions (b6d_pass_run: the glue
 *     only supplies thin adapters to OAI's MAC / the transport), the "F-ACK out of force" policy, the counters and
 *     histograms. Inert unless b6d_init() switched it on (the glue: UE_FAB_B6D_K1MIN with F-ACK asked for). */
#ifndef UE_B6D_H
#define UE_B6D_H
#include <stdint.h>
#include <pthread.h>

#define B6D_N 64    /* TX-slot records, index = absolute slot % 64 (1024 * 20 slots wrap is a multiple of 64) */
#define B6D_HB 400  /* histogram bins */
enum { B6D_MAIN_UNKNOWN = 0, B6D_MAIN_SENT = 1, B6D_MAIN_NOTSENT = 2 };
/* b6d_init's refusals (0 = on) */
enum { B6D_E_OK = 0, B6D_E_K1, B6D_E_K2, B6D_E_MU };
/* counters (b6d_text prints them in this order). Identities
 *   pass = pass_none + pass_multi + pass_pucch
 *   pass_pucch = uci_sent + uci_fmt + uci_sendfail + uci_lost + uci_nomain + uci_premain_late + uci_late_host
 *   tok_own = main_skip (+ owned slots whose main build has not run yet)
 *   b6d_join_skip (core) + phyjoin <= noinc <= b6d_join_skip + phyjoin + phyjoin_err + TBs still pending */
enum {
  B6D_C_TOK_OWN,     /* UL slots (UL symbols > 0) created with F-ACK in force: the UCI pass decides their PUCCH */
  B6D_C_TOK_OAI,     /* UL slots created with F-ACK NOT in force: OAI's main build decides (K1 < B positions lost) */
  B6D_C_MAIN_SKIP,   /* main builds that left the PUCCH scheduler to the pass */
  B6D_C_MAIN_RUN,    /* main builds that ran OAI's PUCCH scheduler (slot not owned) */
  B6D_C_PASS,        /* UCI passes run */
  B6D_C_PASS_PUCCH,  /* ... with exactly one PUCCH (the normal case when a UCI is due) */
  B6D_C_PASS_NONE,   /* ... with no PUCCH (nothing due: the slot's header-only main job composes zeros) */
  B6D_C_PASS_MULTI,  /* ... with more than one PUCCH (never in the tested cell: OAI multiplexes one per slot) - not sent */
  B6D_C_PASS_OTHER,  /* non-PUCCH PDUs still in the slot's ul_config at the pass (the main build had not run yet; left there) */
  B6D_C_UCI_SENT,    /* UCI_JOBs sent by the pass */
  B6D_C_UCI_SENDFAIL,/* ... send failed */
  B6D_C_UCI_FMT,     /* ... refused by the host's own check (u7c / F0 inputs / fkh_uci_check): PUCCH lost (DTX), counted */
  B6D_C_UCI_LOST,
  B6D_C_UCI_NOMAIN,  /* a PUCCH due but the slot's main job was not sent (the board would not air the slot) */
  B6D_C_UCI_PREMAIN, /* the pass came before the slot's P10 (TX build delayed): TA from the UE, PUSCH from ul_config */
  B6D_C_UCI_OVL,     /* the PUCCH overlaps the slot's PUSCH in time: SENT anyway (OAI's rule without uci_OnPUSCH) */
  B6D_C_HDRONLY,     /* header-only main jobs of owned slots (nothing but the PUCCH-to-be in the slot) */
  B6D_C_NOINC,       /* nr-ue.c: tx_wait_for_dlsch increments skipped (K1 < B, C-/RA-RNTI, not an F-ACK TB; once per RX slot) */
  B6D_C_PHYJOIN,     /* PHY: barrier joins skipped at the normal decode end (C-/RA-RNTI, K1 < B) */
  B6D_C_SWSHORT,     /* codebook entries without a decode result at the pass that F-ACK does not bind, K1 < B (OAI's NACK) */
  B6D_C_MSG4_LATE,   /* a Msg4 TB for an occasion already decided: no ra_pucch (it could never go out) */
  B6D_C_UCI_TIGHT,   /* UCI_JOBs sent with < 100 us margin to t_b - d_uci */
  B6D_C_PHYJOIN_ERR, /* PHY: barrier joins skipped at the 3 error sites (any RNTI, K1 < B) */
  B6D_C_SWLONG,      /* as swshort, K1 >= B (a software TB into an owned slot, decode not done at the pass) */
  B6D_C_SHORT_DCI,   /* DCIs with K1 < B (set_harq_status) */
  B6D_C_SHORT_UNOWNED, /* ... whose occasion is not owned: the position cannot go out (DTX) - LOG_E, rate-limited */
  B6D_C_UCI_LATE_HOST, /* a PUCCH due but already later than t_b - d_uci at the pass: not sent (the board would refuse it) */
  B6D_C_UCI_PREMAIN_LATE, /* pre-P10 pass whose main job will surely be refused by P10's late guard: not sent */
  B6D_C_MAIN_NOREC,  /* a main build without a record whose index holds another slot's record: nothing written */
  B6D_C_FACK_IN,     /* F-ACK came into force (seen at TX slot creation) */
  B6D_C_FACK_OUT,    /* F-ACK went out of force */
  B6D_C_LOSS_ACT,    /* "out of force" sustained beyond loss_ms: the policy acted */
  B6D_C_N
};
enum { B6D_H_START, B6D_H_IFM, B6D_H_SEND, B6D_H_MARGIN, B6D_NH };
/* b6d_pass_run's outcome */
enum { B6D_P_NOTHING = 0, B6D_P_SENT, B6D_P_NONE, B6D_P_MULTI, B6D_P_LOST, B6D_P_NOMAIN, B6D_P_PREMAIN_LATE, B6D_P_LATE_HOST,
       B6D_P_FMT, B6D_P_SENDFAIL };
typedef struct {
  int lo, w;                /* value of bin 0's low edge, bin width */
  uint32_t n[B6D_HB], under, over, tot;
  int mn, mx;
} b6d_hist_t;
typedef struct {
  int abs1;                 /* 1 + absolute slot ((frame & 1023) * spf + slot); 0 = empty */
  uint8_t own;              /* the UCI pass decides this slot's PUCCH */
  uint8_t decided;          /* the slot's PUCCH decision was taken (pass or main build): a later Msg4 TB gets no ra_pucch */
  uint8_t main;             /* B6D_MAIN_*: the slot's P10 outcome */
  uint8_t passed;           /* the UCI pass took the slot */
  int nta, ta;              /* N_TA_offset and TA (samples) the slot's main job was built with */
  int pusch_s, pusch_l;     /* the slot's PUSCH symbols in its main job (l = 0: none) */
  int64_t ts;               /* the slot's TX stamp (OAI samples) from its creation (= the stamp P10 uses), -1 = unknown */
} b6d_slot_t;
/* what OAI's PUCCH scheduler run of the pass left (the glue's adapter around nr_ue_b6d_pucch_pass) */
typedef struct {
  int np;                   /* PUCCH PDUs made for the slot (taken out of its ul_config) */
  int s_b, l_b;             /* the first one's start symbol and number of symbols */
  int other;                /* other PDUs left in the slot's ul_config */
  int pusch_s, pusch_l;     /* a PUSCH still in the slot's ul_config (l = 0: none) */
  int64_t ifm_ns;           /* OAI's if_mutex wait of the pass, -1 = unknown */
} b6d_pass_res_t;
/* the glue's adapters (tests supply their own) */
typedef struct {
  void *ctx;
  void (*pucch_pass)(void *ctx, int frame, int slot, b6d_pass_res_t *r); /* OAI's PUCCH scheduler for the slot */
  int (*fack_on)(void *ctx);
  void (*ta_now)(void *ctx, int *nta, int *ta);         /* the UE's N_TA_offset / TA now (what P10 will use) */
  int (*lead_us)(void *ctx, int64_t ts, int *lead);     /* 1 = known: lead of TX stamp ts to the board's now (us) */
  int (*uci_build)(void *ctx, int frame, int slot, int nta, int ta); /* 0 = ready (takes the occasion's binds) */
  int (*uci_send)(void *ctx);                           /* 1 = sent */
  void (*release)(void *ctx, int frame, int slot);      /* nothing goes out: the occasion's binds are dropped */
  int64_t (*now_ns)(void *ctx);
} b6d_io_t;
typedef struct {
  int on, build, k1_min, spf, k2_min;
  pthread_mutex_t mu;
  b6d_slot_t s[B6D_N];
  uint32_t c[B6D_C_N];
  int lead_min_us;          /* smallest margin (us) to t_b - d_uci of a sent UCI_JOB, INT32_MAX = none */
  int bind_lead_us, d_uci_us, guard_us; /* the board's bind_lead / d_uci (REGR) and P10's late guard (us) */
  int loss_ms;              /* F-ACK out of force this long (continuously) = sustained loss; 0 = never */
  int in_now, ever_in, acted, out_max_ms;
  int64_t out_since_us;     /* -1 = in force (or not started) */
  uint8_t k1[2][32];        /* K1 of the last DCI per (cw, HARQ id): swshort / swlong */
  b6d_hist_t h[B6D_NH];
} b6d_t;

/* on when 2 <= k1_min < build <= k2_min <= 8 and spf == 20 (mu 1, as F-ACK). k2_min = the DU's smallest K2: the k2
  floor stays on build (OAI's rule), so build > k2_min would skip every grant. Returns B6D_E_* (0 = on) */
int b6d_init(b6d_t *b, int build, int k1_min, int spf, int k2_min);
void b6d_off(b6d_t *b);   /* cell_init's real mu check failed: every hook gives OAI's answer from now on */
void b6d_clear(b6d_t *b); /* resync: every record dropped (counters kept) */
static inline int b6d_short(const b6d_t *b, int k1) { return b->on && k1 > 0 && k1 < b->build; }
static inline long b6d_k1_relief(const b6d_t *b) { return b->on ? b->build - b->k1_min : 0; }
static inline void b6d_count(b6d_t *b, int c) { __atomic_add_fetch(&b->c[c], 1, __ATOMIC_RELAXED); }
int b6d_short_count(b6d_t *b, int k1, int c); /* b6d_short + count c when 1 */
void b6d_set_timing(b6d_t *b, int bind_lead_us, int d_uci_us, int guard_us); /* < 0 = keep */
/* UE_thread, TX slot creation (iteration s - B): ul = the slot carries UL symbols, own = ul and F-ACK in force, ts = its stamp */
void b6d_tx_created(b6d_t *b, int frame, int slot, int ul, int own, int64_t ts);
/* MAC main build of slot s (under OAI's if_mutex): 1 = run OAI's PUCCH scheduler (and mark the slot decided), 0 = the pass does */
int b6d_main_pucch(b6d_t *b, int frame, int slot);
int b6d_owned(b6d_t *b, int frame, int slot);
/* P10: 1 = the slot is owned (its PUCCH is the pass's; the main job goes even with n == 0 PDUs: counted hdronly) */
int b6d_p10_own(b6d_t *b, int frame, int slot, int n);
/* P10 of an owned slot: the main job's fate and the TX values the UCI_JOB must use (the values the job was built with) */
void b6d_main_note(b6d_t *b, int frame, int slot, int sent, int nta, int ta, int pusch_s, int pusch_l);
int b6d_main_get(b6d_t *b, int frame, int slot, int *nta, int *ta, int *pusch_s, int *pusch_l);
int64_t b6d_slot_ts(b6d_t *b, int frame, int slot);
/* UE_thread, RX iteration n (after its DCIs): 1 = run the UCI pass for slot n + k1_min (owned, not yet passed) */
int b6d_pass_take(b6d_t *b, int frame_rx, int slot_rx, int *frame_s, int *slot_s);
/* the whole UCI pass of RX iteration n (take, OAI's PUCCH scheduler, the send rules, build, send, counters, histograms);
   returns B6D_P_* and the slot in *fs / *ss (may be NULL) */
int b6d_pass_run(b6d_t *b, const b6d_io_t *io, int frame_rx, int slot_rx, int *fs, int *ss);
/* inside the pass, under OAI's if_mutex, right after OAI's PUCCH scheduler ran for the slot */
void b6d_pass_decided(b6d_t *b, int frame, int slot);
/* OAI's update_harq_status (under if_mutex), Msg4: 1 = the occasion was already decided (no ra_pucch) */
int b6d_msg4_late(b6d_t *b, int ul_frame, int ul_slot);
/* OAI's set_harq_status (DCI, under if_mutex): 1 = K1 < B and the occasion is not owned (the position cannot go out) */
int b6d_dci(b6d_t *b, int cw, int pid, int k1, int ul_frame, int ul_slot);
/* a codebook entry of the pass without decode result that F-ACK does not bind: counted swshort / swlong by its K1 */
void b6d_sw_claim(b6d_t *b, int cw, int pid);
/* UE_thread, every TX slot creation: F-ACK in force or not; returns 1 once when "not in force" reached loss_ms */
int b6d_force(b6d_t *b, int in_force, int64_t now_us);
void b6d_hist_init(b6d_hist_t *h, int lo, int w);
void b6d_hist_add(b6d_hist_t *h, int v);
int b6d_hist_q(const b6d_hist_t *h, double q); /* the bin's upper edge holding quantile q (min / max at 0 / 1) */
int b6d_text(const b6d_t *b, char *out, int n);
#endif
