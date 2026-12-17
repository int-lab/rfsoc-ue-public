/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_core.c: F-PUSCH host core: staging of uplink SDUs, the mirror of the fabric's state, grant records.
 */
#include <string.h>
#include <stdio.h>
#include "fph_core.h"
#include "fph_h5.h"
#include "fph_kmin.h" /* UE_FAB_FP_KMIN */
#ifdef __ARM_FEATURE_CRC32
#include <arm_acle.h> /* __crc32d */
#endif

#define FPH_REQ_LEAD 24 /* the c0 slot = now + 24: the board checks >= its now + 20 at intake (the host's now lags the air) */
#define FPH_LATE 4      /* slots after the target slot before an unpaired hook / record is judged */
#define FPH_MSG_WORDS 1000 /* one message in one 8-kB UQ1 frame */
#define FPH_LAG 16      /* records with the board's expected seq stuck behind the mirror before a resend */

/* ------------------------------------------------------------------------------------------------ 0 TB CRC */
/* slicing-by-8 tables of the reflected CRC-32 0xEDB88320 (fph_core.h); built once before main (no lazy init on the MAC thread) */
static uint32_t fph_crc_t[8][256];
__attribute__((constructor)) static void fph_crc_init(void)
{
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++)
      c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    fph_crc_t[0][i] = c;
  }
  for (uint32_t i = 0; i < 256; i++)
    for (int t = 1; t < 8; t++)
      fph_crc_t[t][i] = (fph_crc_t[t - 1][i] >> 8) ^ fph_crc_t[0][fph_crc_t[t - 1][i] & 0xFF];
}
uint32_t fph_crc32(const uint8_t *b, uint32_t n)
{
#if defined(__ARM_FEATURE_CRC32) && !defined(FPH_CRC_TABLE) /* the A53's own CRC-32 instructions (the same reflected 0xEDB88320; the UE is built with +crc): the table loop cost
     ~5 instructions per byte, twice per TB in shadow. FPH_CRC_TABLE keeps the table loop (the test) */
  uint32_t c = 0xFFFFFFFFu;
  for (; n && ((uintptr_t)b & 7); n--)
    c = __crc32b(c, *b++);
  for (; n >= 8; n -= 8, b += 8) {
    uint64_t v;
    memcpy(&v, b, 8);
    c = __crc32d(c, v);
  }
  while (n--)
    c = __crc32b(c, *b++);
  return ~c;
#else
  uint32_t c = 0xFFFFFFFFu;
  for (; n && ((uintptr_t)b & 7); n--)
    c = (c >> 8) ^ fph_crc_t[0][(c ^ *b++) & 0xFF];
  for (; n >= 8; n -= 8, b += 8) {
    uint32_t lo, hi;
    memcpy(&lo, b, 4);
    memcpy(&hi, b + 4, 4);
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "fph_crc32: little-endian hosts only"
#endif
    lo ^= c;
    c = fph_crc_t[7][lo & 0xFF] ^ fph_crc_t[6][(lo >> 8) & 0xFF] ^ fph_crc_t[5][(lo >> 16) & 0xFF] ^ fph_crc_t[4][lo >> 24] ^
        fph_crc_t[3][hi & 0xFF] ^ fph_crc_t[2][(hi >> 8) & 0xFF] ^ fph_crc_t[1][(hi >> 16) & 0xFF] ^ fph_crc_t[0][hi >> 24];
  }
  while (n--)
    c = (c >> 8) ^ fph_crc_t[0][(c ^ *b++) & 0xFF];
  return ~c;
#endif
}

/* the model's ring copies without a % per byte: byte i goes to / comes from ring[(off + i) % size], exactly as the
  model's loops (any off, any len; size > 0 as there). fph_ring_put's source is the message's payload words in
  memory: byte i of a little-endian word array = (w[i / 8] >> 8 * (i % 8)) & 0xFF, the model's expression
  (big-endian hosts refused above). */
void fph_ring_put(uint8_t *ring, uint32_t size, uint32_t off, const uint8_t *src, uint32_t len)
{
  while (len) {
    const uint32_t s = off % size, n = len < size - s ? len : size - s;
    memcpy(ring + s, src, n);
    off += n, src += n, len -= n;
  }
}
void fph_ring_get(uint8_t *dst, const uint8_t *ring, uint32_t size, uint32_t off, uint32_t len)
{
  while (len) {
    const uint32_t s = off % size, n = len < size - s ? len : size - s;
    memcpy(dst, ring + s, n);
    off += n, dst += n, len -= n;
  }
}

/* ------------------------------------------------------------------------------------------------ 1 switch */
int fph_switch(unsigned bits, int fack_in_force, int mode, const char **why)
{
  const char *w = NULL;
  if (!(bits & FPH_BIT_FPUSCH))
    w = "UE_FAB bit 128 (FPUSCH) not set";
  else if (!(bits & FPH_BIT_FACK))
    w = "FPUSCH needs FACK (UE_FAB bit 64)";
  else if (!fack_in_force)
    w = "F-ACK not in force (UL_SRC 1 / ue_fack.en not acknowledged)";
  else if (mode != FPH_MODE_AUTH && mode != FPH_MODE_SHADOW)
    w = "u9.fpusch_mode is not 2 (authority) or 3 (mirror shadow)";
  if (why)
    *why = w ? w : "on";
  return w == NULL;
}

/* ------------------------------------------------------------------------------------------------ 2 arm hand-over */
#define DIS_FLUSH_AFTER(a) ((int32_t)(a)->rx2tx + 2)
void fph_arm_init(fph_arm_t *a, int rx2tx)
{
  memset(a, 0, sizeof *a);
  a->arm_lead = 20;
  a->rx2tx = (uint8_t)rx2tx;
}
static void fph_c0(const fph_arm_t *a, fph_ctl_t *c, int arm, uint16_t s, uint16_t crnti)
{
  c->ctl |= 1;
  c->arm = arm;
  c->frame = (uint16_t)(s / 20);
  c->slot = (uint8_t)(s % 20);
  c->crnti = crnti;
  c->gen = a->gen16;
}
int fph_arm_req(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c)
{
  if (a->st != FPA_OFF)
    return 0;
  if (a->dis_v && fph_sd(now, a->s_dis) >= 0) /* a disarm still in force on the board: re-arm after s_dis only */
    return 0;
  a->st = FPA_REQ;
  a->now_last = now;
  a->dis_v = 0, a->dis_ok = 0;
  a->s_arm = (uint16_t)((now + FPH_REQ_LEAD) % FPH_NSLOT);
  a->n_req++;
  fph_c0(a, c, 1, a->s_arm, crnti);
  return 1;
}
int fph_disarm_req(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c)
{
  if (a->st == FPA_OFF || a->st == FPA_FLUSH || a->dis_v)
    return 0;
  /* the board takes a c0 only for a slot >= its now + 20: s_dis = now + 24 always; the board keeps the slots before it
    (an unacknowledged request: the host keeps out of [s_arm, s_dis), DTX at worst) */
  a->dis_v = 1, a->dis_ok = 0;
  a->s_dis = (uint16_t)((now + FPH_REQ_LEAD) % FPH_NSLOT);
  if (a->st == FPA_REQ)
    a->st = FPA_WDRAW;
  a->n_dis++;
  fph_c0(a, c, 0, a->s_dis, crnti);
  return 1;
}
static int32_t ack_lead(const fph_arm_t *a) /* the REQ deadline: s_arm - now must stay above it */
{
  const int32_t r = (int32_t)a->rx2tx + 2;
  const int32_t k = (int32_t)a->k2max + 2;
  return k > r ? k : r;
}
void fph_arm_ack(fph_arm_t *a, int arm, uint16_t s)
{
  if (arm) {
    if (a->st == FPA_REQ && s == a->s_arm && fph_sd(a->now_last, a->s_arm) > ack_lead(a))
      a->st = FPA_ARMED, a->n_ack++;
    else if (a->st == FPA_REQ && s == a->s_arm)
      a->n_ack_late++; /* stays REQ: the next tick withdraws (the host may have built a grant for a slot >= s_arm) */
    else
      a->n_stale++; /* a late acknowledgement after a withdraw (the withdraw's disarm follows it on the board) / an old one */
  } else {
    if (a->dis_v && s == a->s_dis)
      a->dis_ok = 1, a->n_dis_ack++;
    else
      a->n_stale++;
  }
}
int fph_arm_gen_ref(fph_arm_t *a, uint16_t s)
{
  if ((a->st != FPA_REQ && a->st != FPA_WDRAW) || s != a->s_arm) {
    a->n_stale++; /* an old one (a former request's) */
    return 0;
  }
  a->n_gen_ref++;
  if (a->st == FPA_REQ)
    a->st = FPA_OFF; /* the board stays off: the host already builds every slot until an acknowledgement */
  return 1;
}
int fph_arm_gen_drop(fph_arm_t *a)
{
  if (a->st != FPA_ARMED && a->st != FPA_WDRAW) {
    a->n_stale++;
    return 0;
  }
  a->n_gen_drop++;
  a->st = FPA_OFF, a->dis_v = 0;
  return 1;
}
int fph_arm_tick(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c)
{
  a->now_last = now;
  if (a->st == FPA_REQ && fph_sd(now, a->s_arm) <= ack_lead(a)) {
    /* no acknowledgement by s_arm - rx2tx - 2: withdraw. The board may still have taken the arm: the disarm names now +
      24 and the host keeps out of [s_arm, s_dis) until the board confirms */
    a->n_late++;
    a->st = FPA_WDRAW;
    a->dis_v = 1, a->dis_ok = 0;
    a->s_dis = (uint16_t)((now + FPH_REQ_LEAD) % FPH_NSLOT);
    a->n_dis++;
    fph_c0(a, c, 0, a->s_dis, crnti);
    return FPA_DO_C0;
  }
  if ((a->st == FPA_ARMED || a->st == FPA_WDRAW) && a->dis_v) {
    if (a->dis_ok && fph_sd(a->s_dis, now) >= DIS_FLUSH_AFTER(a)) {
      /* confirmed and past: the host's again (it is from s_dis on already: fph_served); flush what stayed staged only after
        the board's last jobs before s_dis aired */
      a->st = FPA_OFF, a->dis_v = 0;
      a->dis_done_v = 1, a->dis_done = a->s_dis; /* the board's arm_v stays until s_dis + 64 (or its FLUSH) */
      return FPA_DO_EPOCH;
    }
    if (!a->dis_ok && fph_sd(now, a->s_dis) <= (int32_t)a->rx2tx + 2) {
      a->st = FPA_FLUSH, a->flush_age = 0; /* no confirmation in time: a new epoch disarms the board for sure */
      return FPA_DO_EPOCH;
    }
  }
  if (a->st == FPA_FLUSH && ++a->flush_age > 400) {
    /* another epoch (the driver gives up after a few with a FAB_RST UL) */
    a->flush_age = 0, a->n_flush_tmo++, a->flush_tmo = 1;
    return FPA_DO_EPOCH;
  }
  if ((a->st == FPA_ARMED || a->st == FPA_FLUSH) && fph_sd(a->s_arm, now) > 64)
    a->s_arm = (uint16_t)((now + FPH_NSLOT - 64) % FPH_NSLOT); /* keep s_arm within reach of the signed distance */
  if (a->st == FPA_OFF && a->dis_v && fph_sd(a->s_dis, now) > 64)
    a->dis_v = 0;
  if (a->dis_done_v && fph_sd(a->dis_done, now) > FPH_DIS_DONE_SLOTS(a))
    a->dis_done_v = 0; /* the core's arm tick has cleared state [8] by now (now = the TX slot: + rx2tx margin) */
  return 0;
}
int fph_served(const fph_arm_t *a, uint16_t t)
{
  if (a->st == FPA_FLUSH)
    return fph_sd(a->s_arm, t) >= 0;
  if ((a->st != FPA_ARMED && a->st != FPA_WDRAW) || fph_sd(a->s_arm, t) < 0)
    return 0;
  return !(a->dis_v && fph_sd(a->s_dis, t) >= 0);
}
int fph_owned(const fph_arm_t *a, uint16_t t)
{
  return a->st == FPA_ARMED && fph_served(a, t);
}

int fph_arm_check(const fp_cfg_t *cfg, const fph_armcfg_t *a, char *why, int why_len)
{
  const char *w = NULL;
  if (!a->connected)
    w = "not connected (RA not done / no C-RNTI)";
  else if (!a->tables_acked)
    w = "tables not acknowledged by the daemon";
  else if (!a->fack_in_force)
    w = "F-ACK not in force";
  else if (a->mode != FPH_MODE_AUTH && a->mode != FPH_MODE_SHADOW)
    w = "fpusch_mode not 2 / 3";
  else if (a->srs_configured)
    w = "SRS configured (out of scope)";
  else if (a->uci_on_pusch)
    w = "uci-OnPUSCH configured";
  else if (a->delta_mcs)
    w = "deltaMCS enabled (Delta_TF per TBS)";
  else if (a->cbg || a->ptrs || a->sri || a->tp_enabled)
    w = "CBG / PT-RS / SRI / transform precoding configured";
  else if (!a->selftest_ok)
    w = "arm-time self-test not passed (field maps vs OAI's extraction on the live config)";
  else if (a->pwr_other)
    w = "PUSCH power config outside the c2 model (no p0-AlphaSets / no p0-NominalWithGrant / tpc-Accumulation disabled)";
  else if (a->pucch_first_sym <= a->pusch_last_sym)
    w = "a dedicated PUCCH overlaps the PUSCH symbols (UCI on PUSCH would be needed)";
  if (!w && a->rx2tx > 0) {
    int k2m = 0;
    for (int x = 0; x < FP_N_CTX; x++)
      for (int i = 0; i < cfg->ctx[x].n_tda && i < 16; i++)
        if (cfg->ctx[x].valid && cfg->ctx[x].tda[i].valid && cfg->ctx[x].tda[i].k2 > k2m)
          k2m = cfg->ctx[x].tda[i].k2;
    if (k2m + 2 + 4 >= FPH_REQ_LEAD)
      w = "a TDA k2 too large for the arm lead (k2 + 6 >= 24: no time for the acknowledgement)";
  }
  if (!w && a->mode == FPH_MODE_SHADOW) { /* in mode 3 the HOST airs every grant, so OAI's own rule "k2 < rx2tx skipped" stays (H1 is not lifted). The board
       would still decide such a grant and consume staged data the host never
       airs: arming needs every TDA k2 >= rx2tx */
    for (int x = 0; x < FP_N_CTX && !w; x++)
      for (int i = 0; i < cfg->ctx[x].n_tda && i < 16; i++)
        if (cfg->ctx[x].valid && cfg->ctx[x].tda[i].valid && cfg->ctx[x].tda[i].k2 >= fph_get_kmin() /* an entry the gNB cannot grant */
            && (a->rx2tx <= 0 || cfg->ctx[x].tda[i].k2 < a->rx2tx)) {
          w = "mode 3 (shadow): a TDA k2 < rx2tx (the host builds every PUSCH itself; the board would take staged data for a "
              "grant OAI skips)";
          break;
        }
  }
  if (w) {
    if (why)
      snprintf(why, (size_t)why_len, "%s", w);
    return 0;
  }
  return fph_arm_order_ok(cfg, why, why_len);
}

void fph_tat_ctl(uint16_t now, int running, int infinite, uint16_t end, fph_ctl_t *c)
{
  c->ctl |= 8;
  c->tat_end = end;
  /* a running timer ends in the future: the FORWARD distance (a signed one would call 12 000 slots ahead "past") */
  c->tat_inf = infinite || (running && ((uint32_t)end + FPH_NSLOT - now) % FPH_NSLOT > FPH_TAT_REACH);
  if (!running && !infinite)
    c->tat_end = now; /* not running: expired now (the c1 tat_valid 0 refuses every grant anyway) */
}
int fph_tat_due(uint16_t now, int running, int infinite, uint16_t end, int sent_inf)
{
  return sent_inf && running && !infinite && ((uint32_t)end + FPH_NSLOT - now) % FPH_NSLOT <= FPH_TAT_REACH;
}

/* ------------------------------------------------------------------------------------------------ 5 plan helpers */
uint32_t fph_chunk(uint32_t typ, uint32_t max_tbs)
{
  uint32_t c = typ ? typ / ((typ + 1499) / 1500) : 1500;
  const uint32_t w = (max_tbs + FP_WIN - 1) / FP_WIN;
  if (c < w)
    c = w;
  if (c < FPH_CHUNK_MIN)
    c = FPH_CHUNK_MIN;
  if (c > FP_STG_MAX_LEN)
    c = FP_STG_MAX_LEN;
  return c;
}
uint32_t fph_target(uint32_t max_tbs, uint32_t ring)
{
  uint32_t t = 2 * max_tbs;
  if (t < 4096)
    t = 4096;
  if (t > ring / 2)
    t = ring / 2;
  return t;
}
int fph_queue_of(int lc_queue, int rlc_am, uint8_t b0)
{
  if (rlc_am && !(b0 & 0x80))
    return 0; /* AM control PDU (status report): Q_hi */
  return lc_queue & 1;
}

/* ------------------------------------------------------------------------------------------------ instance */
int fph_init(fph_t *h, const fp_cfg_t *cfg, const fp_pcfg_t *pc, uint32_t size_hi, uint32_t size_lo, uint8_t epoch, int rx2tx)
{
  if (!size_hi || !size_lo || size_hi > FPH_RING_MAX || size_lo > FPH_RING_MAX || (size_hi & 7) || (size_lo & 7))
    return -1;
  const uint8_t md = h->mode == FPH_MODE_SHADOW ? FPH_MODE_SHADOW : FPH_MODE_AUTH; /* a set mode survives a re-init */
  memset(h, 0, sizeof *h);
  h->mode = md;
  h->cfg = *cfg;
  fp_reset(&h->sh);
  if (pc)
    h->sh.pc = *pc;
  h->sh.q[0].size = size_hi, h->sh.q[1].size = size_lo;
  h->sh.epoch = epoch;
  h->epoch = epoch;
  h->mem.ring[0] = h->ring[0], h->mem.ring[1] = h->ring[1];
  h->mem.store = NULL;
  fph_arm_init(&h->arm, rx2tx);
  for (int x = 0; x < FP_N_CTX; x++)
    for (int i = 0; i < cfg->ctx[x].n_tda && i < 16; i++)
      if (cfg->ctx[x].valid && cfg->ctx[x].tda[i].valid && cfg->ctx[x].tda[i].k2 > h->arm.k2max)
        h->arm.k2max = cfg->ctx[x].tda[i].k2;
  return 0;
}
int fph_set_mode(fph_t *h, int mode)
{
  if (h->on || h->arm.st != FPA_OFF || (mode != FPH_MODE_AUTH && mode != FPH_MODE_SHADOW))
    return -1;
  h->mode = (uint8_t)mode;
  return 0;
}
int fph_set_rings(fph_t *h, uint32_t size_hi, uint32_t size_lo)
{
  if (h->on || h->arm.st != FPA_OFF || h->arm.dis_v)
    return -1;
  if (size_hi < FPH_RING_MIN || size_lo < FPH_RING_MIN || size_hi > FPH_RING_MAX || size_lo > FPH_RING_MAX || (size_hi & 7) ||
      (size_lo & 7))
    return -1;
  if (h->sh.q[0].used_bytes || h->sh.q[1].used_bytes)
    return -1;
  h->sh.q[0].size = size_hi, h->sh.q[1].size = size_lo;
  return 0;
}
int fph_set_cfg(fph_t *h, const fp_cfg_t *cfg)
{
  if (h->arm.st != FPA_OFF || h->arm.dis_v)
    return -1;
  h->cfg = *cfg;
  h->arm.k2max = 0;
  for (int x = 0; x < FP_N_CTX; x++)
    for (int i = 0; i < cfg->ctx[x].n_tda && i < 16; i++)
      if (cfg->ctx[x].valid && cfg->ctx[x].tda[i].valid && cfg->ctx[x].tda[i].k2 > h->arm.k2max)
        h->arm.k2max = cfg->ctx[x].tda[i].k2;
  return 0;
}
static uint32_t g_chk_n = 1, g_chk_i, g_chk_skip; /* i = new TBs of this epoch */
void fph_set_chk_n(int n) { g_chk_n = n < 1 || n > 64 ? 1 : (uint32_t)n; }
uint32_t fph_chk_skipped(void) { return g_chk_skip; }
static int chk_this(const fph_t *h)
{
  const uint32_t i = g_chk_i++;
  if (h->mode == FPH_MODE_SHADOW)
    return 1;
  if (g_chk_n <= 1 || i < FPH_CHK_FIRST || i % g_chk_n == 0)
    return 1;
  g_chk_skip++;
  return 0;
}
static struct { uint8_t v, own, n; uint16_t ul; uint32_t tbs, crc; } g_rtx_st[16]; /* n = transmissions so far */
/* the last new TB per HARQ process in this epoch; own = compared with the A53's copy */
static fph_rtx_t g_rtx;
const fph_rtx_t *fph_rtx_n(void) { return &g_rtx; }
static void rtx_clear(void) { memset(g_rtx_st, 0, sizeof g_rtx_st); }
static void rtx_new(const fph_rec_t *r, uint16_t ul, int own)
{
  const unsigned p = r->v[RF_PID] & 15;
  g_rtx_st[p].n = 1;
  g_rtx_st[p].v = 1, g_rtx_st[p].own = (uint8_t)own, g_rtx_st[p].ul = ul, g_rtx_st[p].tbs = r->v[RF_TBS], g_rtx_st[p].crc = r->crc;
}
static void rtx_again(const fph_rec_t *r, uint16_t ul)
{
  const unsigned p = r->v[RF_PID] & 15;
  if (g_rtx_st[p].v && g_rtx_st[p].n < 4 && ++g_rtx_st[p].n >= 3)
    g_rtx.slot[g_rtx_st[p].n - 3][g_rtx_st[p].ul % 20 / 5 * 2 + (g_rtx_st[p].ul % 5 == 4)]++;
  if (!g_rtx_st[p].v)
    g_rtx.nochk++;
  else if (g_rtx_st[p].tbs == r->v[RF_TBS] && g_rtx_st[p].crc == r->crc)
    g_rtx.eq++, g_rtx.eq_own += !g_rtx_st[p].own;
  else {
    g_rtx.diff++;
    g_rtx.pid = (uint8_t)p, g_rtx.ul_new = g_rtx_st[p].ul, g_rtx.ul_re = ul, g_rtx.tbs_new = g_rtx_st[p].tbs, g_rtx.tbs_re = r->v[RF_TBS];
    g_rtx.crc_new = g_rtx_st[p].crc, g_rtx.crc_re = r->crc;
  }
}
void fph_epoch(fph_t *h, uint8_t epoch)
{
  g_chk_i = 0;
  rtx_clear(); /* the fabric drops its stored TBs with the epoch */
  fp_flush(&h->sh, epoch);
  h->epoch = epoch;
  const int was = h->arm.st;
  const uint16_t sa = h->arm.s_arm;
  const uint8_t rx = h->arm.rx2tx, k2m = h->arm.k2max, ddv = h->arm.dis_done_v;
  const uint16_t dd = h->arm.dis_done;
  fph_arm_init(&h->arm, rx);
  h->arm.k2max = k2m;
  h->arm.dis_done_v = ddv, h->arm.dis_done = dd; /* the board keeps arm_v until this epoch's FLUSH (FR_OFF) or s_dis + 64 */
  if (was != FPA_OFF)
    h->arm.st = FPA_FLUSH, h->arm.s_arm = sa;
  h->c.epoch_req++;
  memset(h->lag_cnt, 0, sizeof h->lag_cnt), memset(h->lag_resends, 0, sizeof h->lag_resends);
  memset(h->hk_v, 0, sizeof h->hk_v);
  memset(h->rk_v, 0, sizeof h->rk_v);
  memset(h->srv_v, 0, sizeof h->srv_v);
  memset(h->snap, 0, sizeof h->snap);
  h->rec_seq_v = 0;
  h->froff_ep = 0;
  /* board TBs already reported stay (the board consumed their entries; airing them keeps the data) */
}

/* ------------------------------------------------------------------------------------------------ 3 SR / BSR view */
static uint32_t staged(const fph_t *h, int q, int lcid)
{
  const fp_queue_t *Q = &h->sh.q[q];
  uint32_t b = 0;
  for (uint16_t s = Q->base; s != Q->next; s++) {
    const fp_dent_t *e = &Q->d[s & (FP_DIR - 1)];
    if (e->used && !e->sent && (lcid < 0 || e->lcid == lcid))
      b += e->len;
  }
  return b;
}
uint32_t fph_staged_lcid(const fph_t *h, int lcid)
{
  return staged(h, 0, lcid) + staged(h, 1, lcid);
}
uint32_t fph_staged_q(const fph_t *h, int q)
{
  return staged(h, q & 1, -1);
}
uint32_t fph_buffer_remain(const fph_t *h, int lcid, uint32_t rlc_bytes)
{
  return rlc_bytes + fph_staged_lcid(h, lcid);
}
uint32_t fph_room(const fph_t *h, int q)
{
  const fp_queue_t *Q = &h->sh.q[q & 1];
  const uint32_t keep = FP_STG_MAX_LEN + 8;
  if ((uint16_t)(Q->next - Q->base) + 2 > FP_DIR)
    return 0;
  const uint32_t free_b = Q->size - Q->used_bytes;
  return free_b > keep ? free_b - keep : 0;
}

/* ------------------------------------------------------------------------------------------------ 4 / 5 messages */
int fph_send(fph_t *h, uint64_t *w, int cap, int q, const fph_ent_t *e, int n_ent, uint8_t lc_rows, const int32_t *lc_base,
             const fph_ctl_t *c, uint16_t now)
{
  fph_ctl_t cc;
  if (c)
    cc = *c;
  else
    memset(&cc, 0, sizeof cc);
  if ((h->inv_pend || h->ndi_pend) && (cc.ctl & 2)) {
    /* pending until then */
    cc.inv_all |= h->inv_pend;
    cc.ndi_reset |= h->ndi_pend;
  }
  const int n = fph_stage(w, cap, q, h->epoch, h->sh.q[q & 1].next, e, n_ent, lc_rows, lc_base, &cc);
  if (n < 0)
    return -1;
  const int rc = fp_stage_rx(&h->cfg, &h->sh, &h->mem, w, (uint32_t)n, now);
  if (rc) {
    h->c.stg_refused++;
    return 0;
  }
  if (cc.inv_all)
    h->inv_pend = 0;
  if (cc.ndi_reset)
    h->ndi_pend = 0;
  if (lc_rows) { /* a new lc_base: the board may plan with this or (in flight) an earlier one */
    h->snap_i = (uint8_t)((h->snap_i + 1) % FPH_SNAP);
    fph_snap_t *sn = &h->snap[h->snap_i];
    sn->v = 1;
    sn->next[0] = h->sh.q[0].next, sn->next[1] = h->sh.q[1].next;
    memcpy(sn->lc_base, h->sh.lc_base, sizeof sn->lc_base);
  }
  h->c.stg_msgs++;
  for (int k = 0; k < n_ent; k++)
    h->c.stg_bytes += e[k].len;
  return n;
}
int fph_resend(fph_t *h, uint64_t *w, int cap, int q, uint16_t from)
{
  const fp_queue_t *Q = &h->sh.q[q & 1];
  if ((uint16_t)(from - Q->base) >= (uint16_t)(Q->next - Q->base) || from == Q->next)
    return 0;
  fph_ent_t e[FP_STG_MAX_ENT];
  static uint8_t buf[FP_STG_MAX_ENT][FP_STG_MAX_LEN]; /* the glue's thread only */
  int n = 0;
  uint32_t words = 2 + 4; /* header + the lc_base words (8 rows) */
  if (cap > FPH_MSG_WORDS)
    cap = FPH_MSG_WORDS; /* one 8-kB frame */
  for (uint16_t s = from; s != Q->next && n < FP_STG_MAX_ENT; s++) {
    const fp_dent_t *d = &Q->d[s & (FP_DIR - 1)];
    if (!d->used)
      break;
    const uint32_t nw = 1 + (d->len + 7u) / 8u;
    if (words + nw > (uint32_t)cap)
      break;
    for (uint32_t i = 0; i < d->len; i++)
      buf[n][i] = h->ring[q & 1][(d->off + i) % Q->size];
    e[n].len = d->len, e[n].lcid = d->lcid, e[n].lcg = d->lcg, e[n].bytes = buf[n];
    words += nw;
    n++;
  }
  if (!n)
    return 0;
  /* already in the mirror: build only (the board takes it at `from`); with the newest lc_base (the board missed the lost
     messages' bases too) */
  uint8_t rows = 0;
  for (int k = 0; k < FP_MAX_LC; k++)
    rows |= (uint8_t)(h->cfg.lc[k].used << k);
  const int r = fph_stage(w, cap, q, h->epoch, from, e, n, rows, h->sh.lc_base, NULL);
  if (r > 0)
    h->c.stg_resend++;
  return r;
}

/* ------------------------------------------------------------------------------------------------ 5 the staging step */
static int g_h5_one; /* h5 (fph_h5.h): both 0 = the step of before */
static uint32_t g_h5_cap_pct, g_h5_left = UINT32_MAX; /* left = bytes this pass may still pull */
static uint8_t g_h5_full;
static fph_h5_t g_h5_n;
const fph_h5_t *fph_h5_n(void) { return &g_h5_n; }
/* h5 fit: the TBS of the last new TB per UL slot of the frame, and the last UL slot the board reported = what the next TBs will be */
static int g_h5_fit;
static struct { uint32_t tbs[20]; uint16_t at[20], last, u; uint8_t v[20], last_v; uint32_t room; } g_fit;
void fph_set_h5_fit(int on) { g_h5_fit = on != 0, memset(&g_fit, 0, sizeof g_fit); }
void fph_h5_note(uint16_t ul, uint32_t tbs)
{
  if (tbs)
    g_fit.tbs[ul % 20] = tbs, g_fit.at[ul % 20] = ul, g_fit.v[ul % 20] = 1;
  if (!g_fit.last_v || fph_sd(g_fit.last, ul) > 0 || fph_sd(g_fit.last, ul) < -64) /* < -64: more than 5 s without a report */
    g_fit.last = ul, g_fit.last_v = 1;
}
static int fit_next(void) /* the next UL slot whose TBS is known (a grant in it within the last 3 frames): its room for PDUs; 0 = none */
{
  int u = g_fit.u, i = u % 20;
  for (int k = 1; k <= 20; k++) {
    if (++i == 20)
      i = 0;
    if (++u == (int)FPH_NSLOT)
      u = 0;
    if (!g_fit.v[i])
      continue;
    const int d = u - g_fit.at[i], age = d < 0 ? d + (int)FPH_NSLOT : d;
    if (age > 60)
      g_fit.v[i] = 0; /* (no grant in this slot for 3 frames) */
    else if (age && g_fit.tbs[i] > 5 + 3 + FPH_FIT_MIN) {
      g_fit.u = (uint16_t)u, g_fit.room = g_fit.tbs[i] - 5; /* a BSR and a PHR may ride in every TB (2 + 3) */
      return 1;
    }
  }
  g_fit.room = 0;
  return 0;
}
static int fit_take(uint32_t len) /* a PDU of this length in the order of the queue: it goes into the first TB it fits */
{
  const uint32_t n = len + (len < 256 ? 2 : 3);
  for (int k = 0; k < 8 && n > g_fit.room; k++)
    if (!fit_next())
      return 0;
  if (n > g_fit.room)
    return 0;
  g_fit.room -= n;
  return 1;
}
static int fit_start(const fph_t *h) /* what is staged already, put into the TBs to come; 0 = nothing known: the old rule */
{
  if (!g_h5_fit || !g_fit.last_v)
    return 0;
  g_fit.u = g_fit.last, g_fit.room = 0;
  if (!fit_next())
    return 0;
  for (int q = 0; q < 2; q++)
    for (uint16_t s = h->sh.q[q].base; s != h->sh.q[q].next; s++) {
      const fp_dent_t *e = &h->sh.q[q].d[s & (FP_DIR - 1)];
      if (e->used && !e->sent && !fit_take(e->len))
        return 0;
    }
  return 1;
}
/* The old rule asks for exactly the TB size when a TB is below 1 500 B: 657 B for a 657-B TB, + 3 B header = it never
  fits, and everything behind it waits for ever */
/* A larger one would wait for a higher MCS with everything behind it. */
static uint32_t fit_floor(const fph_t *h)
{
  static uint32_t prb, b;
  const uint32_t n = h->cfg.n_rb_ul ? h->cfg.n_rb_ul : 273;
  if (n != prb)
    b = fp_tbs_bytes(2, 1200, n, 13, 24), b = b > 5 + 3 + FPH_FIT_MIN ? b - 8 : FPH_FIT_MIN, prb = n;
  return b;
}
static uint32_t fit_old(const fph_t *h, uint32_t old)
{
  uint32_t m = 0;
  for (int i = 0; i < 20; i++)
    if (g_fit.v[i] && g_fit.tbs[i] > m)
      m = g_fit.tbs[i];
  m = m > 5 + 3 + FPH_FIT_MIN ? m - 8 : fit_floor(h);
  return m < old ? m : old;
}
static uint32_t fit_want(uint32_t chunk, uint32_t old) /* the largest PDU to ask RLC for: what is left of the TB that is being filled */
{
  if (g_fit.room < FPH_FIT_MIN + 3 && !fit_next())
    return old; /* nothing known any more: the old rule */
  return g_fit.room - 3 < chunk ? g_fit.room - 3 : chunk;
}
void fph_set_h5(int one, int cap_pct)
{
  g_h5_one = one != 0, g_h5_cap_pct = cap_pct >= 50 && cap_pct <= 400 ? (uint32_t)cap_pct : 0;
}
static int stage_once(fph_t *h, const fph_io_t *io, uint16_t now, uint32_t chunk, uint32_t max_tbs, const fph_ctl_t *c,
                      int first, int *pulled)
{
  static uint8_t buf[2][FP_STG_MAX_ENT][FP_STG_MAX_LEN];
  static uint64_t w[FPH_MSG_WORDS + 64];
  fph_ent_t e[2][FP_STG_MAX_ENT];
  const uint32_t old = g_h5_fit ? fit_old(h, chunk) : chunk;
  int ne[2] = {0, 0}, fit = fit_start(h);
  if (fit && chunk < FPH_FIT_CHUNK) /* the TBs' ends cut the PDUs now, so whole SDUs may be asked for */
    chunk = FPH_FIT_CHUNK;
  uint32_t bytes[2] = {0, 0}, words[2] = {2 + 4 + 4, 2 + 4 + 4}; /* header, lc_base (8 rows), control words */
  uint32_t room[2], dfree[2], target[2], have[2];
  for (int q = 0; q < 2; q++) {
    room[q] = fph_room(h, q);
    dfree[q] = FP_DIR - 1 - (uint16_t)(h->sh.q[q].next - h->sh.q[q].base);
    /* the board's BSR counts only the FP_WIN oldest entries of each queue (its plan window, from the base): stage at most
      FP_WIN entries per queue, so every staged byte is in the window and the rest stays in lc_base - the board's
      BSR then equals OAI's LCID_buffer_remain */
    {
      const uint16_t inq = (uint16_t)(h->sh.q[q].next - h->sh.q[q].base);
      if (dfree[q] > (inq < FP_WIN ? FP_WIN - inq : 0u))
        dfree[q] = inq < FP_WIN ? FP_WIN - inq : 0u;
    }
    target[q] = fph_target(max_tbs, h->sh.q[q].size);
    have[q] = fph_staged_q(h, q);
  }
  for (int r = 0; r < FP_MAX_LC; r++) {
    if (!h->cfg.lc[r].used)
      continue;
    const int lq = io->lc_queue[r] & 1;
    for (;;) {
      /* a pulled PDU may land in either queue (AM control -> Q_hi): both must have room for one chunk */
      int ok = have[lq] + bytes[lq] < target[lq];
      for (int q = 0; q < 2 && ok; q++)
        ok = ne[q] < FP_STG_MAX_ENT && (uint32_t)ne[q] + 1 <= dfree[q] && bytes[q] + chunk + 8 <= room[q] &&
             words[q] + 1 + (chunk + 7) / 8 <= FPH_MSG_WORDS;
      if (ok && !g_h5_left) { /* this pass has staged its share (UINT32_MAX = no limit); the last PDU may go over it */
        g_h5_n.capped++;
        break;
      }
      if (!ok) {
        for (int q = 0; q < 2; q++) /* not the target, the ring or the window, but the end of this message: another one may help */
          g_h5_full |= have[lq] + bytes[lq] < target[lq] && (ne[q] >= FP_STG_MAX_ENT || words[q] + 1 + (chunk + 7) / 8 > FPH_MSG_WORDS);
        break;
      }
      uint8_t tmp[FP_STG_MAX_LEN];
      const uint32_t want = fit ? fit_want(chunk, old) : old; /* the PDU ends where the TB ends */
      const int n = io->pull(io->ctx, h->cfg.lc[r].lcid, tmp, (int)want);
      if (n <= 0)
        break;
      if (fit)
        fit = fit_take((uint32_t)n);
      const int q = fph_queue_of(lq, io->lc_am[r], tmp[0]);
      if (q != lq)
        h->c.ctl_q_hi++;
      memcpy(buf[q][ne[q]], tmp, (size_t)n);
      e[q][ne[q]] = (fph_ent_t){(uint16_t)n, h->cfg.lc[r].lcid, h->cfg.lc[r].lcg, buf[q][ne[q]]};
      ne[q]++, bytes[q] += (uint32_t)n, words[q] += 1 + ((uint32_t)n + 7) / 8;
      if (g_h5_left != UINT32_MAX)
        g_h5_left -= (uint32_t)n < g_h5_left ? (uint32_t)n : g_h5_left;
    }
  }
  if (g_h5_one && !first && !ne[0] && !ne[1]) { /* nothing pulled, nothing to send: no RLC status calls */
    *pulled = 0;
    return 0;
  }
  int32_t base[FP_MAX_LC];
  uint8_t rows = 0;
  for (int r = 0; r < FP_MAX_LC; r++) {
    base[r] = h->cfg.lc[r].used ? (int32_t)io->rlc_bytes(io->ctx, h->cfg.lc[r].lcid) : 0;
    rows |= (uint8_t)(h->cfg.lc[r].used << r);
  }
  int sent = 0;
  const fph_ctl_t *cc = c;
  /* every message carries lc_base (RLC after this step's pulls so far) so the board's BSR never counts pulled bytes
    twice or not at all for longer than one message */
  for (int qi = 0; qi < 2; qi++) {
    const int q = 1 - qi;
    if ((q == 1 || !first) && !ne[q])
      continue;
    const int ride = g_h5_one && q == 1 && !ne[0] && !h->inv_pend && !h->ndi_pend;
    /* Q_hi has nothing: the controls ride on the data message, no second message; never the one-shot inv_all / ndi_reset:
      the board drops a whole message behind a lost one */
    const int n = fph_send(h, w, FPH_MSG_WORDS + 64, q, e[q], ne[q], rows, base, q == 0 || ride ? cc : NULL, now);
    if (n <= 0) {
      h->c.stg_lost += (uint32_t)ne[q]; /* must never happen: the room was checked before each pull */
      continue;
    }
    if (io->send(io->ctx, w, n))
      h->c.stg_send_err++; /* the mirror has it: the board will report stg_gap and the host resends (fph_resend) */
    sent++;
    if (ride)
      break;
  }
  *pulled = ne[0] + ne[1];
  return sent;
}
/* up to 4 messages per queue per slot (a 27-kB U-slot grant needs ~4 frames of 8 kB); the controls ride on the first */
int fph_stage_step(fph_t *h, const fph_io_t *io, uint16_t now, uint32_t typ_tbs, uint32_t max_tbs, const fph_ctl_t *c)
{
  const uint32_t chunk = fph_chunk(typ_tbs, max_tbs);
  int sent = 0;
  g_h5_left = UINT32_MAX;
  if (g_h5_cap_pct) {
    const uint32_t cap = (uint32_t)((uint64_t)max_tbs * g_h5_cap_pct / 100);
    g_h5_left = cap < 4096 ? 4096 : cap;
  }
  g_h5_n.pass++;
  for (int it = 0; it < 4; it++) {
    int pulled = 0;
    g_h5_full = 0;
    sent += stage_once(h, io, now, chunk, max_tbs, it ? NULL : c, !it, &pulled);
    if (!pulled)
      break;
    if (g_h5_one && !g_h5_full) /* the step ended at the target, at the cap or with RLC empty: once more would pull nothing */
      break;
    g_h5_n.rep++;
  }
  g_h5_n.msgs += (uint32_t)sent;
  return sent;
}

/* ------------------------------------------------------------------------------------------------ 7 pairing */
/* a chain event for the glue's log (diagnostics only); k = the hook when there is one */
static void ev_push(fph_t *h, int kind, int pid, uint16_t ul, const fph_hook_t *k, int w)
{
  fph_ev_t *e = &h->ev[h->ev_n % FPH_EV];
  memset(e, 0, sizeof *e);
  e->kind = (uint8_t)kind, e->pid = (uint8_t)(pid & 15), e->ul = ul, e->w = (uint8_t)w;
  if (k) {
    e->dl_v = 1, e->dl = k->dl, e->fb = k->fb, e->ndi = k->ndi, e->newdata = k->newdata;
    e->p_v = k->p_v, e->p_dl = k->p_dl, e->p_ul = k->p_ul;
  }
  h->ev_n++;
  h->ev_cnt[kind]++;
}
static fph_nh_t g_nh;
static int (*g_nh_f)(uint16_t dl);
static uint16_t g_nh_pid; /* bit pid: OAI never saw this process's last new TB */
const fph_nh_t *fph_nh(void) { return &g_nh; }
void fph_nh_p12(int (*f)(uint16_t dl)) { g_nh_f = f; }
static void nh_note(const fph_rec_t *r)
{
  const uint16_t dl = fph_abs((int)r->v[RF_DLF], (int)r->v[RF_DLS]);
  const int fb = g_nh_f ? g_nh_f(dl) : FPH_FB_UNKNOWN;
  g_nh.n++, g_nh.dl = dl, g_nh.ul = fph_abs((int)r->v[RF_ULF], (int)r->v[RF_ULS]), g_nh.fb = (uint8_t)fb;
  g_nh.pid = (uint8_t)(r->v[RF_PID] & 15), g_nh.ndi = (uint8_t)r->v[RF_NDI], g_nh.retx = r->v[RF_KIND] == FK_RETX;
  if (fb != FPH_FB_MISSING)
    return;
  g_nh.miss++;
  if (r->v[RF_KIND] == FK_NEW)
    g_nh_pid |= (uint16_t)(1u << g_nh.pid);
}
static void pair(fph_t *h, const fph_hook_t *k, const fph_rec_t *r)
{
  const int kind = (int)r->v[RF_KIND];
  h->c.paired++;
  if (kind == FK_REFUSED) {
    /* FR_OFF means the board was not armed where the host thought it was */
    const unsigned rs = r->v[RF_REASON];
    if (rs == FR_FMT || rs == FR_RNTI || rs == FR_SIZE || rs == FR_TDA || rs == FR_LAYERS || rs == FR_ULSCH0)
      h->c.cons_ref++;
    if (rs == FR_OFF)
      h->c.cons_arm++;
    return; /* otherwise a board-only refusal: the gNB sees DTX and retransmits (reason counted) */
  }
  if (kind != FK_NEW && kind != FK_RETX)
    return;
  const int b_retx = (int)r->v[RF_RETX];
  {
    const uint16_t pb = (uint16_t)(1u << (k->pid & 15));
    if ((g_nh_pid & pb) && r->v[RF_PID] == k->pid && r->v[RF_NDI] == k->ndi && b_retx && k->newdata)
      g_nh.harq++; /* counted in cons_harq too */
    g_nh_pid &= (uint16_t)~pb; /* OAI has this process's NDI again */
  }
  if (r->v[RF_PID] != k->pid || r->v[RF_NDI] != k->ndi || (b_retx && k->newdata))
    h->c.cons_harq++; /* (board NEW, OAI retx) = retx_no_tb: the board's safe rule, not an inconsistency */
  if (kind == FK_NEW) { /* ULG_REC v0.7 RF_RNT tells retx_no_tb from an NDI divergence */
    if ((int)r->v[RF_RNT] == (k->newdata ? 1 : 0)) {
      h->c.cons_ndi++;
      ev_push(h, FPH_EV_NDI, k->pid, k->ul, k, 0);
    }
    else if (r->v[RF_RNT])
      h->c.rnt++;
  }
  if (r->v[RF_TBS] != k->tbs)
    h->c.cons_tbs++;
  if (r->v[RF_NRB] != k->n_prb || r->v[RF_RBS] != k->rb_start || r->v[RF_S] != k->S || r->v[RF_L] != k->L)
    h->c.cons_geo++;
  if (r->v[RF_RV] != k->rv)
    h->c.cons_rv++;
  if (r->v[RF_PHR]) {
    uint8_t ph, pc;
    fp_phr_bytes(k->pcmax, k->tx_power, &ph, &pc);
    const int d = (int)r->v[RF_PH] - (int)ph;
    if (r->v[RF_PCMAX] != pc || (d && !(h->ph_tol && (d == 1 || d == -1)))) {
      h->c.cons_ph++;
      h->phx.k = *k, h->phx.ul = k->ul; /* the event for the glue's log line (diagnostics only) */
      h->phx.b_ph = (uint8_t)r->v[RF_PH], h->phx.b_pc = (uint8_t)r->v[RF_PCMAX], h->phx.o_ph = ph, h->phx.o_pc = pc;
      h->phx.b_nprb = (uint16_t)r->v[RF_NRB], h->phx.b_rbs = (uint16_t)r->v[RF_RBS];
      h->phx_n++;
    }
    else if (d)
      h->c.ph_pm1++;
  }
}
static uint16_t hook_slot(uint16_t ul)
{
  return ul;
}
void fph_hook(fph_t *h, const fph_hook_t *k0)
{
  /* the pid's previous hooked grant rides with the hook (diagnostics: a cons_ndi event names it) */
  fph_hook_t kk = *k0;
  const fph_hook_t *k = &kk;
  const int pp = k0->pid & 15;
  kk.p_v = h->pid_v[pp], kk.p_dl = h->pid_dl[pp], kk.p_ul = h->pid_ul[pp];
  h->pid_v[pp] = 1, h->pid_dl[pp] = k0->dl, h->pid_ul[pp] = k0->ul;
  const uint16_t ul = hook_slot(k->ul);
  const int i = ul & (FPH_PAIR - 1);
  h->srv_slot[k->ul & (FPH_PAIR - 1)] = k->ul, h->srv_v[k->ul & (FPH_PAIR - 1)] = 1;
  h->srv_S[k->ul & (FPH_PAIR - 1)] = k->S, h->srv_L[k->ul & (FPH_PAIR - 1)] = k->L;
  if (h->mode != FPH_MODE_SHADOW) /* in mode 3 the host airs the TB itself (H10), its PHY holds it */
    h->pid_fab[k->pid & 15] = 1;
  if (h->rk_v[i] && fph_abs((int)h->rk[i].v[RF_ULF], (int)h->rk[i].v[RF_ULS]) == ul) {
    h->rk_v[i] = 0;
    pair(h, k, &h->rk[i]);
    return;
  }
  h->hk[i] = *k;
  h->hk[i].ul = ul;
  h->hk_v[i] = 1;
}

/* the mirror-shadow packer: fp_pack on the mirror with the record's base / next; lc_base from the newest message, else the
 * older ones the board may still have planned with (messages in flight); the PHR / periodic-BSR inputs as the record shows */
static int shadow_check(fph_t *h, const fph_rec_t *r)
{
  fp_state_t *const tp = &h->tmp;
#define t (*tp)
  fp_dec_t d;
  memset(&d, 0, sizeof d);
  d.tbs = r->v[RF_TBS];
  d.ph = (uint8_t)r->v[RF_PH], d.pcmax_b = (uint8_t)r->v[RF_PCMAX];
  if (d.tbs == 0 || d.tbs > FP_TB_MAX)
    return -1;
  const uint16_t base[2] = {(uint16_t)r->v[RF_HI_BASE], (uint16_t)r->v[RF_LO_BASE]};
  const uint16_t next[2] = {(uint16_t)r->v[RF_HI_NEXT], (uint16_t)r->v[RF_LO_NEXT]};
  for (int q = 0; q < 2; q++) {
    const fp_queue_t *Q = &h->sh.q[q];
    if (base[q] != Q->base || (uint16_t)(next[q] - Q->base) > (uint16_t)(Q->next - Q->base))
      return -1; /* the mirror lost step (a lost record): not checkable */
  }
  for (int cand = 0; cand <= FPH_SNAP; cand++) {
    const fph_snap_t *sn = cand ? &h->snap[(h->snap_i + FPH_SNAP + 1 - cand) % FPH_SNAP] : NULL;
    if (cand && !sn->v)
      continue;
    if (sn && (sn->next[0] != next[0] || sn->next[1] != next[1]))
      continue;
    for (int per = 0; per < 2; per++) {
      t = h->sh;
      t.q[0].next = next[0], t.q[1].next = next[1];
      if (sn)
        memcpy(t.lc_base, sn->lc_base, sizeof t.lc_base);
      t.phr_pend = (uint8_t)r->v[RF_PHR];
      t.bsr_per = (uint8_t)(per ? !h->sh.bsr_per : h->sh.bsr_per);
      fp_pack_t p;
      fp_pack(&h->cfg, &t, &h->mem, &d, h->tb, &p);
      if (p.crc == r->crc && p.map[0] == r->v[RF_HI_MAP] && p.map[1] == r->v[RF_LO_MAP] && p.bsr_type == r->v[RF_BSR_T] &&
          p.pad == r->v[RF_PAD])
        return cand || per ? 1 : 0;
    }
  }
#ifdef FPH_DBG_SH
  {
    printf("DBGSH ul %u tbs %u base %u/%u next %u/%u map %x/%x bsr_t %u bsr %016llx pad %u phr %u crc %08x | mirror base %u/%u next %u/%u "
           "lc_base", fph_abs((int)r->v[RF_ULF], (int)r->v[RF_ULS]), d.tbs, base[0], base[1], next[0], next[1], r->v[RF_HI_MAP],
           r->v[RF_LO_MAP], r->v[RF_BSR_T], (unsigned long long)r->bsr, r->v[RF_PAD], r->v[RF_PHR], r->crc, h->sh.q[0].base,
           h->sh.q[1].base, h->sh.q[0].next, h->sh.q[1].next);
    for (int i = 0; i < FP_MAX_LC; i++)
      printf(" %d", h->sh.lc_base[i]);
    printf(" bsr_per %u lag %u/%u res %u/%u\n", h->sh.bsr_per, h->lag_cnt[0], h->lag_cnt[1], h->lag_resends[0], h->lag_resends[1]);
    for (int cand = 0; cand <= FPH_SNAP; cand++) {
      const fph_snap_t *sn = cand ? &h->snap[(h->snap_i + FPH_SNAP + 1 - cand) % FPH_SNAP] : NULL;
      if (cand && !sn->v)
        continue;
      t = h->sh;
      t.q[0].next = next[0], t.q[1].next = next[1];
      if (sn)
        memcpy(t.lc_base, sn->lc_base, sizeof t.lc_base);
      t.phr_pend = (uint8_t)r->v[RF_PHR];
      fp_pack_t p;
      fp_pack(&h->cfg, &t, &h->mem, &d, h->tb, &p);
      printf("DBGSH   cand %d crc %08x map %x/%x bsr_t %u idx %u lcg %u pad %u lcg_idx %u %u %u %u lc_base %d %d %d %d\n", cand, p.crc,
             p.map[0], p.map[1], p.bsr_type, p.bsr_idx, p.bsr_lcg, p.pad, p.lcg_idx[0], p.lcg_idx[1], p.lcg_idx[2], p.lcg_idx[3],
             t.lc_base[0], t.lc_base[1], t.lc_base[2], t.lc_base[3]);
    }
  }
#endif
  /* a staging message was lost and not yet re-sent: the board planned with an lc_base the mirror never had in a snapshot */
  const int lagging = h->lag_cnt[0] || h->lag_cnt[1] || h->lag_resends[0] || h->lag_resends[1];
  if (h->mode == FPH_MODE_SHADOW) { /* the TB to air = candidate 0 (the record's SDU set - base / next / maps agree -, the newest control state: only the
       BSR / PHR bytes can differ from the board's) */
    t = h->sh;
    t.q[0].next = next[0], t.q[1].next = next[1];
    t.phr_pend = (uint8_t)r->v[RF_PHR];
    fp_pack_t p;
    fp_pack(&h->cfg, &t, &h->mem, &d, h->tb, &p);
  }
  return lagging ? -2 : 2;
#undef t
}
/* tb = h->tb when has_tb */
static void shtb_put(fph_t *h, const fph_rec_t *r, uint16_t ul, int has_tb, int lag)
{
  fph_shtb_t *s = &h->shtb[ul & (FPH_SHTB - 1)];
  if (s->v && s->kind == 255 && s->ul == ul) {
    s->v = 0;
    h->c.sh_late++;
    return;
  }
  if (s->v && s->kind == FK_NEW && s->ul != ul) { /* an older slot's TB never asked for (its tick has not run yet) */
    if (s->rnt)
      h->c.sh_rnt++;
    else {
      h->c.sh_lost++;
      ev_push(h, FPH_EV_LOST, s->pid, s->ul, NULL, 0);
    }
  }
  s->v = 1, s->ul = ul, s->kind = (uint8_t)r->v[RF_KIND], s->pid = (uint8_t)r->v[RF_PID], s->rnt = (uint8_t)r->v[RF_RNT];
  s->tbs = r->v[RF_TBS], s->crc = r->crc;
  s->has_tb = (uint8_t)(has_tb && s->tbs && s->tbs <= FP_TB_MAX);
  s->lag = (uint8_t)lag;
  s->bsr_type = (uint8_t)r->v[RF_BSR_T], s->phr = (uint8_t)r->v[RF_PHR];
  if (s->has_tb)
    memcpy(s->tb, h->tb, s->tbs);
}

int fph_rec(fph_t *h, const uint64_t *w, int n, int ns, fph_act_t *act)
{
  memset(act, 0, sizeof *act);
  act->kind = 255;
  if (ns != 18) { /* a fragment after a FAB_RST RECORDS */
    h->c.rec_frag++;
    return 1;
  }
  fph_rec_t r;
  if (fph_rec_parse(w, n, &r)) {
    h->c.rec_bad++;
    return 1;
  }
  if (r.v[RF_EPOCH] != h->epoch) {
    h->c.rec_epoch++;
    return 1;
  }
  /* its first record is the FLUSH's FR_OFF (the keeper's epoch write), the epoch's SECOND FR_OFF = the driver's
    board-reset sign (n_froff_extra, which starts a new epoch itself): re-base the seq there instead of counting a
    ~65 000-record gap */
  const int froff = r.v[RF_KIND] == FK_ARM && r.v[RF_REASON] == FR_OFF;
  if (froff && h->froff_ep && h->rec_seq_v && (uint16_t)r.v[RF_SEQ] != h->rec_seq && r.v[RF_SEQ] == 0) {
    h->c.rec_rebase++;
    h->rec_seq = (uint16_t)r.v[RF_SEQ];
  }
  if (froff)
    h->froff_ep = 1;
  if (h->rec_seq_v && (uint16_t)r.v[RF_SEQ] != h->rec_seq) {
    h->c.rec_gap += (uint16_t)((uint16_t)r.v[RF_SEQ] - h->rec_seq);
    rtx_clear(); /* the lost report may have been a new TB: what is kept may be old */
    act->resync = 1; /* the packed entries of a lost record are unknown: new epoch */
  }
  h->rec_seq = (uint16_t)(r.v[RF_SEQ] + 1), h->rec_seq_v = 1;
  /* messages in flight make it lag for a few records only. Stuck behind for FPH_LAG records: resend from it (twice),
    then a new epoch */
  for (int q = 0; q < 2; q++) {
    const uint16_t bn = (uint16_t)(q ? r.v[RF_LO_NEXT] : r.v[RF_HI_NEXT]);
    const uint16_t lag = (uint16_t)(h->sh.q[q].next - bn);
    if (!lag || lag > FP_DIR) {
      h->lag_cnt[q] = 0, h->lag_resends[q] = 0, h->lag_next[q] = bn;
      continue;
    }
    if (bn != h->lag_next[q]) { /* progress (a resend healed, or messages in flight arrived): a new episode if it lags again */
      h->lag_next[q] = bn, h->lag_cnt[q] = 1, h->lag_resends[q] = 0;
      continue;
    }
    if (++h->lag_cnt[q] >= FPH_LAG) {
      h->c.stg_lag++;
      h->lag_cnt[q] = 0;
      if (h->lag_resends[q]++ < 2)
        act->stg_resend |= (uint8_t)(1u << q), act->resend_from[q] = bn;
      else
        act->resync = 1;
    }
  }
  const int kind = (int)r.v[RF_KIND];
  act->kind = (uint8_t)kind;
  act->reason = (uint8_t)r.v[RF_REASON];
  act->ul = fph_abs((int)r.v[RF_ULF], (int)r.v[RF_ULS]);
  h->c.rec_ok++;
  if (kind <= FK_ARM)
    h->c.rec_kind[kind]++;
  if (kind == FK_ARM) {
    act->arm_change = 1;
    if (r.v[RF_REASON] == FPH_FR_GEN) { /* NDI 0 = the board dropped its live arm (its table word changed) */
      act->gen_ref = (uint8_t)(r.v[RF_NDI] ? fph_arm_gen_ref(&h->arm, act->ul) : fph_arm_gen_drop(&h->arm));
      return 0;
    }
    if (r.v[RF_REASON] == FR_OFF) { /* the board flushed (this epoch's first message): disarmed for sure */
      h->arm.dis_done_v = 0;        /* a FLUSH clears ue_ulgrant's arm_v at once */
      if (h->arm.st == FPA_FLUSH || h->arm.st == FPA_ARMED || h->arm.st == FPA_WDRAW)
        h->arm.st = FPA_OFF, h->arm.dis_v = 0;
    } else
      fph_arm_ack(&h->arm, (int)r.v[RF_NDI], act->ul);
    return 0;
  }
  if (kind == FK_HDR)
    return 0;
  if (kind == FK_REFUSED && r.v[RF_REASON] < FR_N)
    h->c.ref_exp[r.v[RF_REASON]]++;
  if (g_h5_fit && (kind == FK_NEW || kind == FK_RETX))
    fph_h5_note(act->ul, kind == FK_NEW ? r.v[RF_TBS] : 0);
  if (kind == FK_NEW) {
    act->served = 1;
    h->c.pad_bytes += r.v[RF_PAD], h->c.tb_bytes += r.v[RF_TBS];
    int sc = -1;
    if (!act->resync && !chk_this(h)) { /* not compared by choice (UE_FAB_FP_CHK_N): no counter but fph_chk_skipped */
    } else if (!act->resync) {
      sc = shadow_check(h, &r);
      if (sc == -2)
        h->c.tb_lag_unchecked++;
      else if (sc < 0)
        h->c.tb_unchecked++;
      else if (sc == 2)
        h->c.cons_tb++;
      else
        h->c.tb_checked++, h->c.tb_snap_old += sc == 1;
    } else
      h->c.tb_unchecked++;
    rtx_new(&r, act->ul, sc == 0 || sc == 1);
    if (h->mode == FPH_MODE_SHADOW)
      shtb_put(h, &r, act->ul, sc >= 0 || sc == -2, sc == -2); /* before the release (the TB is made from the entries it releases); -2 = not checkable while staging lags: aired,
           named */
    fp_pack_t p; /* release by the record's maps: mirror = ring */
    memset(&p, 0, sizeof p);
    p.base[0] = (uint16_t)r.v[RF_HI_BASE], p.base[1] = (uint16_t)r.v[RF_LO_BASE];
    p.map[0] = r.v[RF_HI_MAP], p.map[1] = r.v[RF_LO_MAP];
    p.qbytes[0] = r.v[RF_HI_BYTES], p.qbytes[1] = r.v[RF_LO_BYTES];
    p.sdu_bytes = p.qbytes[0] + p.qbytes[1];
    p.n_sdu = (uint32_t)__builtin_popcount(p.map[0]) + (uint32_t)__builtin_popcount(p.map[1]);
    p.pad = r.v[RF_PAD];
    p.bsr_type = (uint8_t)r.v[RF_BSR_T];
    p.phr = (uint8_t)r.v[RF_PHR];
    fp_release(&h->sh, &p);
    act->bsr_type = p.bsr_type;
    act->bsr_trunc = p.bsr_type == FB_LONG_TRUNC || p.bsr_type == FB_SHORT_TRUNC;
    act->phr = p.phr;
    act->sdu = p.n_sdu > 0;
  } else if (kind == FK_RETX) {
    act->served = 1; /* the stored TB again: no staging, no CE actions (OAI's retransmission builds no new TB either) */
    rtx_again(&r, act->ul);
  }
  if (h->mode == FPH_MODE_SHADOW && kind != FK_NEW && kind != FK_HDR)
    shtb_put(h, &r, act->ul, 0, 0); /* a refusal / retransmission record: OAI's own PDU goes out for this slot */
  /* pairing */
  const int i = act->ul & (FPH_PAIR - 1);
  if (h->hk_v[i] && h->hk[i].ul == act->ul) {
    h->hk_v[i] = 0;
    pair(h, &h->hk[i], &r);
  } else {
    if (h->rk_v[i] && (h->rk[i].v[RF_KIND] == FK_NEW || h->rk[i].v[RF_KIND] == FK_RETX))
      g_nh.ovr++;
    h->rk[i] = r;
    h->rk_v[i] = 1;
  }
  return 0;
}

/* The old rule (UL slot + FPH_LATE against the TX slot) left FPH_LATE - (rx2tx - k2) slots of slack: 2 at rx2tx 4 /
  k2 2, 0 at rx2tx 6 */
static int late(const fph_t *h, uint16_t dl, uint16_t ul, uint16_t now)
{
  const uint16_t rx = (uint16_t)((now + FPH_NSLOT - h->arm.rx2tx) % FPH_NSLOT);
  return fph_sd(dl, rx) > FPH_LATE && fph_sd(ul, now) > 0;
}
int fph_tick(fph_t *h, uint16_t now, uint16_t crnti, fph_ctl_t *c)
{
  for (int i = 0; i < FPH_SHTB; i++) { /* OAI's build of the slot is over (H5 runs after it in the same pass) */
    fph_shtb_t *s = &h->shtb[i];
    if (s->v && s->kind == 255 && fph_sd(s->ul, now) > FPH_LATE + (int32_t)h->arm.rx2tx)
      s->v = 0; /* a given-up slot whose record never came (unseen counts it) */
    else if (s->v && s->kind != 255 && fph_sd(s->ul, now) >= 0) {
      s->v = 0;
      if (s->kind == FK_NEW && s->rnt)
        h->c.sh_rnt++; /* retx_no_tb while OAI retransmitted: shadow airs OAI's retransmission; explained, reported */
      else if (s->kind == FK_NEW) {
        h->c.sh_lost++; /* the board consumed staged entries for this slot, they never went on air */
        ev_push(h, FPH_EV_LOST, s->pid, s->ul, NULL, 0);
      }
    }
  }
  for (int i = 0; i < FPH_PAIR; i++) {
    if (h->srv_v[i] && fph_sd(h->srv_slot[i], now) > FPH_LATE)
      h->srv_v[i] = 0;
    if (h->hk_v[i] && late(h, h->hk[i].dl, h->hk[i].ul, now)) {
      h->hk_v[i] = 0;
      h->c.unseen++; /* OAI decoded a grant the board never reported: the stored TBs may be stale */
      ev_push(h, FPH_EV_UNSEEN, h->hk[i].pid, h->hk[i].ul, &h->hk[i], 0);
      h->inv_pend = 1;
      h->c.inv_req++;
    }
    if (h->rk_v[i] && late(h, fph_abs((int)h->rk[i].v[RF_DLF], (int)h->rk[i].v[RF_DLS]),
                           fph_abs((int)h->rk[i].v[RF_ULF], (int)h->rk[i].v[RF_ULS]), now)) {
      h->rk_v[i] = 0;
      if (h->rk[i].v[RF_KIND] == FK_NEW || h->rk[i].v[RF_KIND] == FK_RETX) {
        h->c.nohook++; /* the board served a grant OAI's MAC never configured */
        nh_note(&h->rk[i]);
      }
    }
  }
  return fph_arm_tick(&h->arm, now, crnti, c);
}
/* the board may decide target slot t in this epoch (mode 3: a FLUSH's old-epoch records are dropped, never wait
  there) */
static int sh_air(fph_t *h, fph_shtb_t *s, int pid, uint32_t tbs, uint8_t *buf);
static int sh_may(const fph_t *h, uint16_t t)
{
  return (h->arm.st == FPA_ARMED || h->arm.st == FPA_WDRAW) && fph_served(&h->arm, t);
}
int fph_shadow_build(fph_t *h, uint16_t ul, int pid, uint32_t tbs, uint8_t *buf, uint32_t cap)
{
  if (h->mode != FPH_MODE_SHADOW)
    return FPH_SB_OAI;
  fph_shtb_t *s = &h->shtb[ul & (FPH_SHTB - 1)];
  if (s->v && s->ul == ul && s->kind == 255)
    return FPH_SB_DTX; /* given up already (a second build of the slot) */
  if (s->v && s->ul == ul) {
    s->v = 0;
    if (s->kind != FK_NEW) {
      h->c.sh_oai++; /* refused (or a retransmission record for a new-data PDU: the pairing counts that one) */
      return FPH_SB_OAI;
    }
    if (!s->has_tb || s->tbs != tbs || (s->pid & 15) != (pid & 15) || tbs > cap) {
      if (s->has_tb)
        h->c.cons_air++; /* OAI's PDU is not the grant the board built */
      h->c.sh_dtx++;
      h->pid_fab[pid & 15] = 1; /* OAI's PHY keeps an older payload for pid: its retransmissions are DTX'd too */
      return FPH_SB_DTX;
    }
    return sh_air(h, s, pid, tbs, buf);
  }
  if (sh_may(h, ul))
    return FPH_SB_WAIT;
  return FPH_SB_OAI;
}
/* the aired-bytes compare of a board TB (shared by the new-data and the retransmission PDU) */
static int sh_air(fph_t *h, fph_shtb_t *s, int pid, uint32_t tbs, uint8_t *buf)
{
  memcpy(buf, s->tb, tbs);
  if (fph_crc32(buf, tbs) != s->crc) { /* table CRC (was the model's bit loop, ~6.9 ns/B on the MAC TX path) */
    if (s->lag)
      h->c.sh_air_lag++; /* not checkable (the staging lagged: the board may have planned with a control state the mirror lost) */
    else
      h->c.cons_air++; /* the bytes going on air are not the board's TB */
  }
  h->c.sh_air++;
  h->pid_fab[pid & 15] = 0;
  h->sh_ce_bsr = s->bsr_type, h->sh_ce_phr = s->phr;
  return FPH_SB_TB;
}
void fph_shadow_ce(const fph_t *h, uint8_t *bsr_type, uint8_t *phr)
{
  *bsr_type = h->sh_ce_bsr, *phr = h->sh_ce_phr;
}
int fph_shadow_giveup(fph_t *h, uint16_t ul, int pid)
{
  if (h->arm.st == FPA_ARMED)
    h->c.sh_norec++;
  else
    h->c.sh_norec_w++;
  { /* the event, with the slot's hook (its DCI slot / P12 outcome) when OAI's grant is still waiting for its record */
    const int i = ul & (FPH_PAIR - 1);
    ev_push(h, FPH_EV_NOREC, pid, ul, h->hk_v[i] && h->hk[i].ul == ul ? &h->hk[i] : NULL, h->arm.st != FPA_ARMED);
  }
  h->pid_fab[pid & 15] = 1;
  /* the record may still come: marked given up, so it counts sh_late (not sh_lost a second time); its staged entries never go on air */
  fph_shtb_t *s = &h->shtb[ul & (FPH_SHTB - 1)];
  s->v = 1, s->ul = ul, s->kind = 255, s->has_tb = 0;
  return FPH_SB_DTX;
}
int fph_guard(const fph_t *h, const char **why)
{
  const char *w = NULL;
  if (!h->c.paired)
    w = "paired = 0: nothing was compared (NOT a pass)";
  else if (h->mode == FPH_MODE_SHADOW && !h->c.sh_air)
    w = "shadow: no board TB went on air (sh_air = 0): nothing compared byte for byte (NOT a pass)";
  if (why)
    *why = w ? w : "ok";
  return w == NULL;
}
int fph_host_retx_dtx(fph_t *h, int pid, int newdata)
{
  if (newdata) {
    h->pid_fab[pid & 15] = 0; /* OAI builds this pid's new TB itself again */
    return 0;
  }
  if (h->pid_fab[pid & 15]) {
    h->c.retx_dtx++; /* OAI's PHY would resend an OLDER payload with a valid CRC: DTX, the gNB retransmits */
    return 1;
  }
  return 0;
}
int fph_srv_sl(const fph_t *h, uint16_t t, int *S, int *L)
{
  const int i = t & (FPH_PAIR - 1);
  if (!h->srv_v[i] || h->srv_slot[i] != t)
    return 0;
  *S = h->srv_S[i], *L = h->srv_L[i];
  return 1;
}
int fph_bsrsent(const fph_t *h, uint16_t t)
{
  return h->srv_v[t & (FPH_PAIR - 1)] && h->srv_slot[t & (FPH_PAIR - 1)] == t;
}
void fph_harq_flush(fph_t *h)
{
  h->inv_pend = 1, h->ndi_pend = 1;
  h->c.inv_req++;
}
static int fph_summary_core(const fph_t *h, char *b, int n);
const char *fph_fr_name(unsigned r)
{
  static const char *const nm[] = {"OK", "OFF", "FMT", "RNTI", "SIZE", "CSI", "ULSCH0", "SRS", "HOP", "AP", "TDA", "RIV", "TBS",
                                   "RETX_TBS", "DUP", "LATE", "DDR", "MCS", "RETX_EARLY", "SANE", "TAT", "LAYERS", "SLOT", "EARLY",
                                   "UNSUP", "RATE", "TMO", "MISS", "GMAX", "OVR", "GEN"};
  typedef char fr_names_match_the_enum[(sizeof nm / sizeof nm[0] == FR_N) ? 1 : -1];
  (void)sizeof(fr_names_match_the_enum);
  return r < FR_N ? nm[r] : "?";
}
int fph_summary(const fph_t *h, char *b, int n)
{
  const fph_cnt_t *c = &h->c;
  int k = fph_summary_core(h, b, n);
  /* (fs_judge_au.py refusals()): fp_ref=<FR name>:<n>,... (every reason counted, none: fp_ref=none) and fp_pad=<padding
    bytes>/<TB bytes> of the board's new TBs */
  if (k < 0 || k >= n - 1)
    return k;
  k += snprintf(b + k, (size_t)(n - k), " fp_ref=");
  int any = 0;
  for (unsigned r = 0; r < FR_N && k < n - 1; r++)
    if (c->ref_exp[r])
      k += snprintf(b + k, (size_t)(n - k), "%s%s:%u", any++ ? "," : "", fph_fr_name(r), c->ref_exp[r]);
  if (!any && k < n - 1)
    k += snprintf(b + k, (size_t)(n - k), "none");
  if (k < n - 1)
    k += snprintf(b + k, (size_t)(n - k), " fp_pad=%llu/%llu", (unsigned long long)c->pad_bytes, (unsigned long long)c->tb_bytes);
  return k;
}
static int fph_summary_core(const fph_t *h, char *b, int n)
{
  const fph_cnt_t *c = &h->c;
  return snprintf(b, (size_t)n,
                  "fp_on=%d fp_arm=%d fp_cons=%u/%u/%u/%u/%u/%u fp_unseen=%u fp_rec_gap=%u fp_nohook=%u fp_rec=%u/%u/%u/%u/%u "
                  "fp_frag=%u fp_tb=%u/%u/%u fp_stg=%u/%u/%u/%u fp_ndi=%u/%u fp_mode=%u fp_paired=%u fp_cons_air=%u "
                  "fp_sh=%u/%u/%u/%u/%u/%u/%u fp_shlag=%u/%u fp_rebase=%u fp_guard=%s",
                  h->on, h->arm.st, c->cons_tbs, c->cons_geo, c->cons_harq, c->cons_rv, c->cons_tb, c->cons_ph, c->unseen,
                  c->rec_gap, c->nohook, c->rec_kind[0], c->rec_kind[1], c->rec_kind[2], c->rec_kind[3], c->rec_kind[4],
                  c->rec_frag, c->tb_checked, c->tb_snap_old, c->tb_unchecked, c->stg_msgs, c->stg_bytes, c->stg_refused,
                  c->stg_resend, c->cons_ndi, c->rnt, h->mode, c->paired, c->cons_air, c->sh_air, c->sh_dtx, c->sh_norec,
                  c->sh_norec_w, c->sh_lost, c->sh_oai, c->sh_rnt, c->sh_air_lag, c->tb_lag_unchecked, c->rec_rebase, fph_guard(h, NULL) ? "ok" : "NOPAIR");
}
