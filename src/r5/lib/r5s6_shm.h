/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_shm.h: Layout of the shared memory of the R5's uplink data path.
 */
#ifndef R5S6_SHM_H
#define R5S6_SHM_H
#include <stdint.h>
#include <stddef.h>

#define R5S6_SHM_BYTES 0x100000u
/* invalidate before every read, r5s6_ul2.c R5U2_R5_INV; everything the R5 writes or the A53 re-writes in place (the
  header with its seqlocks + the pull ring, the r5u2 A53 block with its control / fence words, the R5 block, the
  scratch frames) moved to [0x80000, ...) = region 6's Normal-NC. Q_lo grew 128 -> 192 KiB (with 128 KiB: staging
  full 2 921 times at 20 Mbit/s UL with the slow R5). */
#define R5S6_UL2_OFF 0x40000u    /* UL-2 area start ([0, 0x40000) belongs to the other parts) */
#define R5S6_QHI_OFF 0x40000u    /* staging ring Q_hi (SRBs: lcid 1..3) - write-back on the R5 */
#define R5S6_QHI_BYTES 0x10000u
#define R5S6_QLO_OFF 0x50000u    /* staging ring Q_lo (DRBs) - write-back on the R5 */
#define R5S6_QLO_BYTES 0x30000u
#define R5S6_WB_OFF 0x40000u     /* the R5's write-back read-only window [R5S6_WB_OFF, + R5S6_WB_BYTES) = exactly the two rings */
#define R5S6_WB_BYTES 0x40000u
#define R5S6_WB_LOG2 18u
#define R5S6_HDR_OFF 0x80000u    /* r5s6_hdr_t (A53-written) - Normal-NC */
#define R5S6_A53_OFF 0x81000u    /* r5u2_a53_t (A53-written) - Normal-NC */
#define R5S6_R5_OFF 0x84000u     /* r5u2_r5_t (R5-written) */
#define R5S6_R5X_OFF 0x86000u    /* r5s6_r5x_t (R5-written) */
#define R5S6_SCR_OFF 0x88000u    /* scratch frames (R5 only; NEVER published): R5S6_NSCR x 8 KiB */
#define R5S6_NSCR 4u
#define R5S6_SCR_STRIDE 0x2000u
#define R5S6_SEG_PAY0 8000u      /* TB bytes in segment 0 (frame 0 also carries the 0x40 / 0x41 / 0x42 words) */
#define R5S6_SEG_PAY 8064u       /* TB bytes in every later segment (8 KiB frame - 128 B) */
#define R5S7_DBOX_AREA 0x90000u  /* the descriptor box (r5s7_dfwd.h; prepared, unused) */
#define R5S6_STORE_OFF 0x94000u  /* TB store 16 x R5U2_TB_MAX (QEMU image only: the board's store is r5tbs) */
#define R5S6_MAP_BYTES 0x50000u  /* what the glue maps: [R5S6_UL2_OFF, + 0x50000) (rings, header, A53 block, R5 block, scratch) */

#define R5S6_HDR_MAGIC 0x36533552u /* "R5S6" */
#define R5S6_VERSION 1u
#define R5S6_NPULL 16u

/* one PULL record (A53 -> R5): OAI built the new TB of TX slot tx_u; its SDUs are staged at [pub_before, pub_after) per queue */
typedef struct {
  uint32_t seq;              /* pull number (slot = seq % R5S6_NPULL); the record is valid iff chk matches */
  uint32_t tx_u;             /* TX slot (U numbering) */
  uint32_t tbs;              /* OAI's TBS (bytes) */
  uint32_t stg_epoch;        /* r5u2 staging epoch the positions belong to */
  uint32_t pub_before[2], pub_after[2];
  int32_t lc_base[8];        /* per LC row (fp_cfg_t order): OAI's buffer bytes NOT staged (LCID_buffer_remain before - pulled) */
  uint32_t r0[8];            /* per LC row: OAI's round-0 PBR target (lc_info->pbr as OAI's get_num_bytes_to_reqlc uses it, 24 bit;
                                0 = infinite) -> the packer's pc.r0 (OAI's two-round LCP + its request sizes = subheader widths) */
  uint8_t excl, rsv8[3];     /* bit r: LC row r takes no part in OAI's LCP (Bj <= 0 or suspended: select_logical_channels) */
  int16_t tx_power, pcmax;   /* OAI's per-grant tx_power / P_CMAX (nr_ue_ul_scheduler's values): the R5 computes the PHR bytes */
  uint8_t phr_pend, bsr_per; /* OAI's triggers at the start of nr_ue_get_sdu (phr_reporting, BSR_reporting_active & PERIODIC) */
  uint8_t n_sdu, flags;      /* flags: R5S6_PF_* */
  uint32_t sdu_bytes;        /* MAC SDU bytes OAI put into the TB */
  uint32_t oai_fnv;          /* FNV-1a of OAI's TB, zero padded to 8 bytes (= RL_T_ULJOB tb_fnv) */
  uint32_t cfg_gen;          /* the LC table generation in force */
  uint32_t ctl_gen;          /* the r5u2 control generation published with this pull */
  uint32_t t_us;             /* A53 monotonic us (low 32 bits) when published */
  uint32_t chk;
} r5s6_pull_t;
enum { R5S6_PF_PARSE = 1, R5S6_PF_PUT = 2, R5S6_PF_NOCFG = 4, R5S6_PF_WIN = 8 /* > FP_WIN (32) SDUs of one queue in the TB: the packer's window (named) */ };

typedef struct {
  uint32_t magic, version, bytes, a53_pid;
  volatile uint32_t arm;        /* 1 = the glue runs the shadow */
  volatile uint32_t cfg_seq;    /* seqlock over cfg (odd while written) */
  uint32_t cfg_gen;
  uint8_t cfg[32];              /* the packer's part of fp_cfg_t: lc[8] x {used, lcid, lcg} (OAI's lc_ordered_list order), phr_cfg */
  uint32_t cfg_chk;
  volatile uint32_t ref_seq;    /* seqlock over ref_u / ref_a20 */
  uint32_t ref_u, ref_a20;      /* slot numbering: the U of a recent slot a20 (frame * 20 + slot) */
  uint32_t horizon;
  volatile uint32_t pull_wr;    /* pulls published */
  uint32_t rsv[5];
  r5s6_pull_t pull[R5S6_NPULL];
} r5s6_hdr_t;

typedef struct {                /* R5 -> A53: progress words */
  volatile uint32_t magic, pull_rd, ul_frames_written, rsv;
} r5s6_r5x_t;

static inline uint32_t r5s6_fnv_init(void) { return 2166136261u; }
static inline uint32_t r5s6_fnv_run(uint32_t h, const uint8_t *b, uint32_t n)
{
  for (uint32_t i = 0; i < n; i++)
    h = (h ^ b[i]) * 16777619u;
  return h;
}
/* the RL_T_ULJOB tb_fnv of a TB of tbs bytes: FNV-1a over the TB zero padded to a multiple of 8 (u7c's TB words) */
static inline uint32_t r5s6_fnv_pad(uint32_t h, uint32_t tbs)
{
  for (uint32_t i = tbs; i & 7u; i++)
    h = h * 16777619u; /* (h ^ 0) * P */
  return h;
}
static inline uint32_t r5s6_pull_chk(const r5s6_pull_t *p)
{
  uint32_t h = 0x811C9DC5u;
  const uint8_t *b = (const uint8_t *)p;
  for (size_t i = 0; i < offsetof(r5s6_pull_t, chk); i++)
    h = (h ^ b[i]) * 16777619u;
  return h ^ 0x5A5A0006u;
}
static inline uint32_t r5s6_cfg_chk(const uint8_t *c, uint32_t gen)
{
  uint32_t h = 0x811C9DC5u ^ gen;
  for (int i = 0; i < 32; i++)
    h = (h ^ c[i]) * 16777619u;
  return h;
}
/* the U slot whose value mod 20480 is a20, nearest to the reference (r_u, r_a20) */
static inline uint32_t r5s6_u_of(uint32_t a20, uint32_t r_u, uint32_t r_a20)
{
  int32_t d = (int32_t)(a20 % 20480u) - (int32_t)(r_a20 % 20480u);
  if (d > 10240) d -= 20480;
  if (d < -10240) d += 20480;
  return r_u + (uint32_t)d;
}

/* the shadow record (R5 -> agent, SHD2 R5C_T_UL2_SHADOW 52), 160 B */
enum { R5S6_ACT_PACKED = 0, R5S6_ACT_SKIP = 1 };
enum { /* why a grant was not packed exactly (bit mask in r5s6_shd_t.cause) */
  R5S6_C_NOPULL = 1u << 0,     /* new data: no PULL for the TX slot came (OAI did not build a TB, or the A53's pull was lost) */
  R5S6_C_LATE = 1u << 1,       /* the pull's staging was not the R5's staging (epoch / positions) */
  R5S6_C_LEFTOVER = 1u << 2,   /* staging older than the pull was discarded first (a previous no-data decision) */
  R5S6_C_PUTFAIL = 1u << 3,    /* the A53 could not stage the TB (parse / ring full / no LC table) */
  R5S6_C_REFUSED = 1u << 4,    /* r5u2_r5_grant refused (range / oversize / TBS / gen / fenced / busy) */
  R5S6_C_BUDGET = 1u << 5,     /* deferred by the budget guard at least once */
  R5S6_C_NOSTORE = 1u << 6,    /* retransmission without a valid store TB (no-data / NODATA_RETX) */
  R5S6_C_HIST = 1u << 7,       /* a newer DCI of the pid came before the pack (the grant's history entry moved) */
  R5S6_C_NOREF = 1u << 8,      /* no slot numbering reference / no LC table yet */
  R5S6_C_EXPIRED = 1u << 9,    /* waited past the TX slot for a pull */
};
typedef struct {
  uint16_t frame_tx, slot_tx;
  uint8_t pid, kind, act, newdata;   /* kind = R5U2_K_* (0 = not packed), newdata = the R5's NDI call */
  uint8_t bsr_type, bsr_lcg, bsr_idx, phr;
  uint8_t ph, pcmax_b, ndi, k2;
  uint32_t tx_u, tbs, fnv;           /* the R5's TB check word = the RL_T_ULJOB tb_fnv rule */
  uint32_t oai_fnv, pull_seq;        /* OAI's TB check word as the glue staged it (0 = no pull) */
  uint32_t n_sdu, sdu_bytes, pad;
  uint32_t cause;                    /* R5S6_C_* */
  uint32_t a_rc;                     /* r5u2_r5_grant's return */
  uint32_t t_pack_ticks, t_copy_ticks, t_fnv_ticks; /* durations (100 MHz system counter) */
  uint32_t cyc_pack, cyc_copy;       /* R5 cycles */
  int32_t slack3_us, slack2_us;      /* projected slack at K2 = 3 / K2 = 2: T(DCI) + 837 / 337 us - (t_dci + pack + copy) */
  int32_t slack_k2_us;               /* to the real K2 UL job deadline (T + K2 x 500 - 1300 us) at the real pack end */
  uint32_t t_dci_lo, t_pull_lo;      /* R5 system-counter time (low 32) of the DCI group / of the pull's import */
  uint32_t nseg, defer;
  uint32_t hol;                      /* staged-but-not-packed LC rows (head-of-line evidence) */
  uint32_t rsv[5];
} r5s6_shd_t;
_Static_assert(sizeof(r5s6_shd_t) == 128, "r5s6_shd_t");

#define R5S6_K2_3_OFF_US 837 /* T + 837 us (K2 = 3), T + 337 us (K2 = 2), D_ul 650 */
#define R5S6_K2_2_OFF_US 337
#endif
