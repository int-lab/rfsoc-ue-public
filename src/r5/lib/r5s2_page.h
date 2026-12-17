/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s2_page.h: Shared page of the claim protocol for downlink jobs (R5 writes, A53 reads).
 */
/* Design
 *
 * In plain words:
 *  - The R5 SENDS the PDSCH job (after the slot's DCI record) and the PDCCH job (at the strobe of the slot before)
 *    itself, into ue_ringr's second software->board ring ("ring S" here = ue_ringr ring R in the HLS names). The
 *    fabric already has two separate rings with their own producer / consumer indices (ue_ringr.cpp: base_a / base_r,
 *    prod_a / prod_r, R first): the A53 keeps ring A (prod_a) for everything it sends, the R5 is the ONLY writer of
 *    prod_r. No shared producer index, no handover: the "ring B" race cannot happen by construction. No bitstream
 *    change.
 *  - Who sends a slot's job is decided PER SLOT and PER JOB TYPE with a two-sided claim (Dekker):
 *      R5:  write the slot's table entry "CLAIM n" -> full barrier + visibility wait -> read the A53's "steal" word -> send only
 *           if the A53 has not stolen n (and the window / permits still hold), then mark the entry SENT (or WITHDRAWN).
 *      A53: write "steal = n" -> full barrier + visibility wait -> read the R5's entry of n: CLAIM / SENT -> the R5
 *           owns n (the A53 registers the R5's tag and sends nothing); WITHDRAWN / REFUSED / no entry -> the A53 owns
 *           n and sends its own job. At least one side sees the other, so a slot is never sent twice; at worst (both
 *           see each other) nobody sends it (counted).
 *  - Tags are deterministic: tag = epoch [31:24] | 1 [23] | (a20 * 2 + class) [22:0], a20 = sfn * 20 + slot (0..20479). The A53's own
 *    tags keep bit 23 = 0 (the glue's tag split, ue_fab_next_tag). So the A53 can register the R5's tag even before the R5 has
 *    written it, and a record of an R5 job can never be mistaken for an A53 job.
 *  - The A53 (glue) owns the window: auth_want / auth_gen / auth_from (a20) / epoch / parts. The daemon owns the quiesce words:
 *    before ANY bitstream load or ring clear it raises q_req and waits for q_ack (then stops the R5 with remoteproc anyway);
 *    the R5 checks q_req before every PL register access and never touches the PL again once it has acked.
 * Layout: at R5S2_OFF of the 256-KiB carve-out (after the r5s1 extension, which ends at 0x3A800). Fixed-width types only (R5 ILP32 =
 * A53 LP64 = x86). One writer per 64-byte line. */
#ifndef R5S2_PAGE_H
#define R5S2_PAGE_H
#include <stdint.h>
#include <stddef.h>

#define R5S2_OFF 0x3C000u
#define R5S2_BYTES 0x4000u
#define R5S2_MAGIC 0x32533552u      /* "R5S2" */
#define R5S2_VERSION 1u
#define R5S2_FW_ID 0x5302u          /* r5c_ctl_t.r5_fw_id of ue_r5_s2 */
#define R5S2_GLUE_MAGIC 0x55453253u /* "S2EU": the glue attached */
#define R5S2_A20 20480u             /* sfn * 20 + slot period (mu 1) */
#define R5S2_NTAB 64u               /* outcome table entries per class (20480 = 320 x 64: the index is lap-consistent) */
#define R5S2_TAB_OFF (R5S2_OFF + 0x200u)
#define R5S2_STAT_OFF (R5S2_OFF + 0x1000u)
#define R5S2_STAT_BYTES 0x2000u

/* job classes */
enum { R5S2_C_PD = 0, R5S2_C_PC = 1, R5S2_NC = 2 };
#define R5S2_P_PD 1u                /* parts bits (glue line) */
#define R5S2_P_PC 2u

/* outcome entry states (w0 [18:16]) */
enum { R5S2_E_NONE = 0, R5S2_E_CLAIM = 1, R5S2_E_SENT = 2, R5S2_E_WITHDRAWN = 3, R5S2_E_REFUSED = 4 };
/* withdraw / refuse reasons (info [31:24]) */
enum { R5S2_W_STEAL = 1, R5S2_W_REVOKE = 2, R5S2_W_QUIESCE = 3, R5S2_W_FULL = 4, R5S2_W_RING = 5, R5S2_W_STALE = 6,
       R5S2_R_OFF = 16, R5S2_R_VERDICT = 17, R5S2_R_SCOPE = 18, R5S2_R_EMPTY = 19, R5S2_R_PAST = 20, R5S2_R_ORDER = 21,
       R5S2_R_STOLEN = 22, R5S2_R_NOWIN = 23, R5S2_R_NOOK = 24,
       R5S2_R_GSTALE = 25, /* armed but the glue's heartbeat is stale (UE_thread stalled / the UE out of sync): not counted against the R5's
            share (the A53 is not deciding either) */
       R5S2_R_ULSLOT = 26  /* a PDCCH job of an UL-only slot (the glue's mask, pad2[1]): the A53 never sends those (OAI's RX processing skips
            NR_UPLINK_SLOT): not a job, not counted against the share */ };
/* glue line pad2[1] = R5S2_V | bit s (s = a20 % 20, mu 1) set = slot s is UL-only (OAI nr_ue_slot_select: all 14
  symbols UL); 0 = unknown (the R5 skips nothing). Published with every window generation (the R5 takes it with the
  window). */
#define R5S2_ULMASK_W 1

typedef struct {
  volatile uint32_t w0;   /* state << 16 | a20 (written LAST by the R5; the A53 reads it first and last: seqlock) */
  volatile uint32_t r5abs;/* the R5's unwrapped absolute slot of the entry (freshness vs r5c_ctl_t.r5_abs) */
  volatile uint32_t tag;  /* the tag the job carries (R5S2 formula) */
  volatile uint32_t info; /* [31:24] reason, [23:16] verdict (int8), [15:8] pid, [7] ndi, [6:0] spare */
} r5s2_ent_t;
_Static_assert(sizeof(r5s2_ent_t) == 16, "r5s2_ent_t");

typedef struct {
  /* line 0: R5, once at boot (magic last) */
  volatile uint32_t magic, version, bytes, caps;       /* caps: R5S2_P_PD | R5S2_P_PC */
  volatile uint32_t tab_off, stat_off, stat_bytes, boot_id; /* boot_id: a random-ish value per boot (the glue re-attaches on change) */
  volatile uint32_t ringr_va, prod_off, cons_off, pad0[5];
  /* line 1: R5 only */
  volatile uint32_t r5_hb;          /* +1 per main-loop pass with the r5s2 step */
  volatile uint32_t auth_state;     /* 0 off, 1 ring S ready (no window), 2 armed (window acked), 3 quiesced (no PL access ever again) */
  volatile uint32_t auth_gen_ack;   /* = glue auth_gen once the R5 has taken the window over */
  volatile uint32_t rs_state;       /* ring S: 0 none, 1 ok, 2 refused (bad config / MPU / prod-cons mismatch) */
  volatile uint32_t rs_prod;        /* frames the R5 published (= what it wrote into ue_ringr.prod_r) */
  volatile uint32_t done[R5S2_NC];  /* per class: 1 << 31 | a20 of the newest slot the R5 decided (any outcome) */
  volatile uint32_t q_ack;          /* = q_req once the R5 stopped every PL access (daemon handshake) */
  volatile uint32_t n_sent[R5S2_NC], n_wd[R5S2_NC]; /* quick counters (exact ones: the export) */
  volatile uint32_t pl_writes;      /* ue_ringr.prod_r writes */
  volatile uint32_t pad1[3];
  /* line 2: the UE glue only */
  volatile uint32_t g_magic;        /* R5S2_GLUE_MAGIC while attached */
  volatile uint32_t g_pid, g_hb;    /* +1 per UE slot (UE_thread) */
  volatile uint32_t auth_want;      /* 1 = the R5 may send in the window */
  volatile uint32_t auth_gen;       /* +1 per window change */
  volatile uint32_t auth_from;      /* 1 << 31 | a20: the window starts here (circular, +-10240 slots) */
  volatile uint32_t parts;          /* R5S2_P_PD | R5S2_P_PC */
  volatile uint32_t epoch;          /* the glue's tag epoch (ue_fab_epoch & 0xFF) */
  volatile uint32_t steal[R5S2_NC]; /* 1 << 31 | a20: the newest slot the A53 took (claimed) for itself, per class */
  volatile uint32_t g_t_lo, g_t_hi; /* r5mb_now() at the last g_hb */
  volatile uint32_t pad2[4];
  /* line 3: the daemon / stage only (quiesce) */
  volatile uint32_t q_req;          /* +1 per quiesce request (bitstream load, ring clear, stage stop) */
  volatile uint32_t q_why;          /* 1 load, 2 clear, 3 stage, 4 exit */
  volatile uint32_t q_pid;
  volatile uint32_t pad3[13];
  /* line 4: the UE glue only - the exact double counter + its arm-gate result (the probe itself is the agent's) */
  volatile uint32_t pad4a[4];
  volatile uint32_t n_dbl[R5S2_NC];
  volatile uint32_t n_audit[R5S2_NC];
  volatile uint32_t pad4b[4];
  volatile uint32_t vis_refused;    /* the glue refused to arm: the agent's measured bound does not fit the wait */
  volatile uint32_t pad4[3];
  /* line 5: the R5 only - its side of the agent's store-to-visible probe (r5s2_probe_idle, the R5's idle time only) */
  volatile uint32_t pr_pong;        /* R5 -> A53: +1 per R5 probe store (the A53 agent's spinning reader stamps when it sees it) */
  volatile uint32_t pr_t2_lo, pr_t2_hi; /* R5 -> A53: r5mb_now() right AFTER that store + DSB + read-back (= where a wait starts) */
  volatile uint32_t pr_t2_seq;      /* = pr_pong whose pr_t2 is valid (written last) */
  volatile uint32_t pr_seen_lo, pr_seen_hi; /* A53 -> R5: r5mb_now() right after the R5's read that first returned the agent's ping */
  volatile uint32_t pr_gap;         /* ticks since the previous read of the ping word (the store became visible inside this window) */
  volatile uint32_t pr_seen_seq;    /* = the ping seq seen (written last) */
  volatile uint32_t pr_over_max;    /* the longest probe call past its idle budget (ticks): the most it can delay a job */
  volatile uint32_t pr_emit, pr_seen_n; /* R5 probe stores, pings seen */
  volatile uint32_t pad5[5];
} r5s2_hdr_t;
#define R5S2_PROBE_ON 0x50524F42u   /* "PROB" */
_Static_assert(sizeof(r5s2_hdr_t) == 384, "six 64-byte lines");
_Static_assert(offsetof(r5s2_hdr_t, r5_hb) == 64 && offsetof(r5s2_hdr_t, g_magic) == 128 && offsetof(r5s2_hdr_t, q_req) == 192 &&
               offsetof(r5s2_hdr_t, n_dbl) == 272 && offsetof(r5s2_hdr_t, pr_pong) == 320, "one writer per line");
_Static_assert(R5S2_OFF + sizeof(r5s2_hdr_t) <= R5S2_TAB_OFF, "header before the tables");
/* the agent's validity of ring S: rs_valid = 1 << 31 | json_gen while the daemon that owns the ring-S buffer
  is alive and its hand-over unchanged; agent_t = r5mb_now() of its last 1-ms tick. The R5 writes a ring-S frame
  only while both hold (fresh < R5S2_AGENT_FRESH_TICKS). */
#define R5S2_AGENT_FRESH_TICKS 2000000u /* 20 ms */
#define R5S2_AGENT_VALID_OFF (0x10000u + 152u) /* r5s_page_t at the carve-out + 0x10000, pad2[0] of line 2 */
/* The agent's probe thread (pinned, short windows) sets ON, stores PING (+1), DSB, read-back, stamps t_done; the R5
  reads PING only in its idle time (r5s2_probe_idle, which replaces the idle loop's 1-us busy wait) and stamps the
  read that first returned it + the gap since its previous read. The R5 also stores PONG (+1) at most every
  R5S2_PROBE_EMIT_TICKS of idle time, DSB, read-back, t_done; the agent's spinning reader stamps first-seen + gap.
  Upper bound of a store's visibility delay = first-seen - t_done (both stamps on the same 100-MHz system counter);
  samples with a gap > the limit are discarded. The claim protocol is double-free when its wait V >= (D_a2r +
  D_r2a) / 2 (both sides: store, DSB, read-back, wait V from there, then read): a clock offset between the two
  sides cancels in that sum; the gate keeps a 2x margin: V >= p99.99(a2r) + p99.99(r2a). */
#define R5S2_AGENT_PROBE_OFF (R5S2_AGENT_VALID_OFF + 12u) /* pad2[3..9] */
enum { R5S2_AP_ON = 0, R5S2_AP_PING, R5S2_AP_A2R, R5S2_AP_R2A, R5S2_AP_N, R5S2_AP_DISC, R5S2_AP_DONE, R5S2_AP_WORDS };
/* A2R / R2A: p99.99 of the upper bound in ticks, signed (int32); N: min(kept a2r, kept r2a); DONE: 1 = >= R5S2_PROBE_MIN_N each way */
#define R5S2_PROBE_EMIT_TICKS 10000u    /* the R5 stores PONG at most every 100 us (was 200) */
#define R5S2_PROBE_PING_TICKS 5000u     /* the agent stores PING at most every 50 us, one outstanding (1 in 3 is kept on the board) */
#define R5S2_PROBE_MIN_N 10000u
#define R5S2_PROBE_GAP_R5 300u          /* 3 us: an R5-side sample is kept when its read gap is <= this */
#define R5S2_PROBE_GAP_A53 200u         /* 2 us: the agent's reader */
#define R5S2_GLUE_FRESH_TICKS 500000u   /* 5 ms: the glue's time stamp g_t must be this fresh for any R5 claim (time-based, so an
                                           R5 resuming after a stall never takes an old heartbeat for a live glue) */

/* CTL2 message (agent -> R5): where ring S is (ue_ringr ring R) + the 42-byte Ethernet / IPv4 / UDP header of A53 -> board frames */
#define R5S2_T_RINGS 10u
typedef struct {
  uint32_t slots_pa, desc_pa;       /* one daemon buffer: slots at +0, descriptors right after (4 KiB aligned) */
  uint32_t buf_pa, buf_log2;        /* the whole buffer: one naturally aligned power-of-two region (MPU RW Normal-NC) */
  uint32_t n_log2;                  /* 2^n slots of 8 KiB */
  uint32_t p0;                      /* ue_ringr prod_r = cons_r when the daemon armed ring S (0 after its clear) */
  uint32_t json_gen;                /* the daemon's ring generation */
  uint32_t pad;
  uint8_t hdr[42];                  /* ring_hdr_template (the handover's "wire") */
  uint8_t pad2[6];
} r5s2_rings_cfg_t;
_Static_assert(sizeof(r5s2_rings_cfg_t) == 80, "r5s2_rings_cfg_t");

/* ue_ringr registers: the ONLY PL addresses of the image (prod_r W, cons_r R). MPU: two 32-B Device
  regions, 0xA00E0040 read-write (prod_r) and 0xA00E0060 read-only (cons_r). */
#define R5S2_RINGR_BASE 0xA00E0000u
#define R5S2_RINGR_PROD_R 0xA00E0058u
#define R5S2_RINGR_CONS_R 0xA00E0078u

/* ------------------------------------------------------------------ protocol helpers (both sides) */
#define R5S2_V 0x80000000u
static inline uint32_t r5s2_a20(int frame, int slot) { return ((uint32_t)(frame & 1023) * 20u + (uint32_t)slot) % R5S2_A20; }
/* circular difference a - b in [-10240, 10239] */
static inline int32_t r5s2_cd(uint32_t a, uint32_t b)
{
  int32_t d = (int32_t)((a % R5S2_A20) + R5S2_A20 - (b % R5S2_A20)) % (int32_t)R5S2_A20;
  return d >= (int32_t)(R5S2_A20 / 2u) ? d - (int32_t)R5S2_A20 : d;
}
/* is slot n at or before the stored mark (valid bit + a20)? (circular) */
static inline int r5s2_le_mark(uint32_t n, uint32_t mark) { return (mark & R5S2_V) && r5s2_cd(n, mark & 0x7FFFFFFFu) <= 0; }
static inline uint32_t r5s2_tag(uint32_t epoch, uint32_t a20, int cls)
{
  return ((epoch & 0xFFu) << 24) | 0x800000u | (((a20 % R5S2_A20) * 2u + (uint32_t)(cls & 1)) & 0x7FFFFFu);
}
static inline int r5s2_is_r5_tag(uint32_t tag) { return (tag & 0x800000u) != 0; }
static inline uint32_t r5s2_w0(int st, uint32_t a20) { return ((uint32_t)st << 16) | (a20 % R5S2_A20); }
static inline uint32_t r5s2_ent_a20(uint32_t w0) { return w0 & 0xFFFFu; }
static inline int r5s2_ent_st(uint32_t w0) { return (int)((w0 >> 16) & 7u); }
static inline r5s2_ent_t *r5s2_tab(uint8_t *shm, int cls) { return (r5s2_ent_t *)(shm + R5S2_TAB_OFF + (uint32_t)cls * R5S2_NTAB * 16u); }
_Static_assert(R5S2_TAB_OFF + R5S2_NC * R5S2_NTAB * 16u <= R5S2_STAT_OFF, "s2 layout");
_Static_assert(R5S2_STAT_OFF + R5S2_STAT_BYTES <= R5S2_OFF + R5S2_BYTES, "s2 layout");
_Static_assert(R5S2_OFF + R5S2_BYTES <= 0x40000u, "inside the 256-KiB carve-out");

/* ------------------------------------------------------------------ statistics (r5mb_export at R5S2_STAT_OFF) */
/* miss_pd / miss_pc: sendable jobs (verdict 0, in the window) the R5 did NOT send - withdrawn, stolen, too late, glue stale,
   ring full, agent gone: the R5's share = sent / (sent + miss) */
enum {
  R5S2_K_SENT_PD = 0, R5S2_K_SENT_PC, R5S2_K_WD_STEAL, R5S2_K_WD_REVOKE, R5S2_K_WD_QUIESCE, R5S2_K_WD_FULL, R5S2_K_WD_RING,
  R5S2_K_REF_OFF, R5S2_K_REF_VERDICT, R5S2_K_REF_SCOPE, R5S2_K_REF_EMPTY, R5S2_K_REF_PAST, R5S2_K_REF_ORDER, R5S2_K_REF_STOLEN,
  R5S2_K_REF_NOWIN, R5S2_K_REF_NOOK, R5S2_K_RS_CFG, R5S2_K_RS_BAD, R5S2_K_RS_FULL_SEEN, R5S2_K_PL_WRITES, R5S2_K_PL_READS,
  R5S2_K_QUIESCE, R5S2_K_ARM, R5S2_K_DISARM, R5S2_K_GLUE_STALE, R5S2_K_A53_STALE, R5S2_K_LATE_PD, R5S2_K_LATE_PC,
  R5S2_K_CYC_SEND_MAX, R5S2_K_REF_AGENT, R5S2_K_PROBE_CALLS, R5S2_K_MISS_PD, R5S2_K_MISS_PC, R5S2_K_REF_GSTALE,
  R5S2_K_REF_ULSLOT, R5S2_K_N
};
#define R5S2_K_NAMES                                                                                                            \
  "sent_pd", "sent_pc", "wd_steal", "wd_revoke", "wd_quiesce", "wd_full", "wd_ring", "ref_off", "ref_verdict", "ref_scope",       \
  "ref_empty", "ref_past", "ref_order", "ref_stolen", "ref_nowin", "ref_nook", "rs_cfg", "rs_bad", "rs_full_seen", "pl_writes",   \
  "pl_reads", "quiesce", "arm", "disarm", "glue_stale", "a53_stale", "late_pd", "late_pc", "cyc_send_max", "ref_agent", "probe_calls", "miss_pd", "miss_pc", "ref_gstale", "ref_ulslot"
enum {
  R5S2_L_OUT_PD = 0,  /* T(n) -> prod_r write of slot n's PDSCH job */
  R5S2_L_SLACK_PD,    /* prod_r write -> D_job = T(n) + 1.3 ms */
  R5S2_L_LEAD_PC,     /* prod_r write of slot n + 1's PDCCH job -> T(n + 1) */
  R5S2_L_SEND,        /* claim -> prod_r written (Dekker + visibility wait + ring write) */
  R5S2_L_VIS_A2R,     /* the R5's probe calls past their idle budget (ticks over; information) */
  R5S2_NLAT
};
#define R5S2_LAT_NAMES "out_pd", "slack_pd", "lead_pc", "send", "probe_over"
#endif
