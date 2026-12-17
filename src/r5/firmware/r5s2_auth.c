/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s2_auth.c: R5: sends the downlink jobs to the fabric: claims, deadlines, ring writes.
 */
#include <string.h>
#include "r5s2_auth.h"

const char *const r5s2_k_names[R5S2_K_N] = {R5S2_K_NAMES};

#if defined(R5MB_R5)
#define R5S2_FULLMB() __asm__ volatile("dmb" ::: "memory")
#define R5S2_DSB() __asm__ volatile("dsb" ::: "memory")
#else
#include <stdatomic.h>
#define R5S2_FULLMB() atomic_thread_fence(memory_order_seq_cst)
#define R5S2_DSB() atomic_thread_fence(memory_order_seq_cst)
#endif
#ifndef R5S2_HOOK
#define R5S2_HOOK(w, c, n) do { if (x->p->test_hook) x->p->test_hook((w), (c), (n)); } while (0)
#endif

static inline void kinc(r5s2_t *x, int k) { x->st.k[k]++; }
static inline void st16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8); }
static inline void st32(uint8_t *p, uint32_t v) { st16(p, (uint16_t)v), st16(p + 2, (uint16_t)(v >> 16)); }

void r5s2_init(r5s2_t *x, const r5s2_plat_t *p, uint8_t *shm, uint32_t boot_id)
{
  memset(x, 0, sizeof *x);
  x->p = p, x->shm = shm;
  x->h = (r5s2_hdr_t *)(shm + R5S2_OFF);
  x->ctl = (r5c_ctl_t *)shm;
  for (int c = 0; c < R5S2_NC; c++)
    x->tab[c] = r5s2_tab(shm, c);
  memset(shm + R5S2_OFF, 0, R5S2_BYTES);
  for (int i = 0; i < R5S2_NLAT; i++)
    r5mb_lat_init(&x->st.lat[i]);
  r5mb_lat_init(&x->st.vis_g2r);
  x->st.version = R5S2_VERSION;
  x->vis_ticks = R5S2_VIS_TICKS_DEF;
  r5s2_hdr_t *h = x->h;
  h->version = R5S2_VERSION, h->bytes = R5S2_BYTES, h->caps = R5S2_P_PD | R5S2_P_PC;
  h->tab_off = R5S2_TAB_OFF, h->stat_off = R5S2_STAT_OFF, h->stat_bytes = R5S2_STAT_BYTES, h->boot_id = boot_id;
  h->ringr_va = R5S2_RINGR_BASE, h->prod_off = R5S2_RINGR_PROD_R - R5S2_RINGR_BASE, h->cons_off = R5S2_RINGR_CONS_R - R5S2_RINGR_BASE;
  x->ctl->r5_fw_id = R5S2_FW_ID;
  R5MB_WMB();
  h->magic = R5S2_MAGIC;
  R5MB_WMB();
}

/* ------------------------------------------------------------------ ring S (the R5's software -> board ring) */
int r5s2_rings(r5s2_t *x, const r5s2_rings_cfg_t *c)
{
  kinc(x, R5S2_K_RS_CFG);
  if (x->rs_ok || x->quiesced) { /* one configuration per boot (a second one would need the daemon's clear: refuse) */
    kinc(x, R5S2_K_RS_BAD);
    return -1;
  }
  const uint32_t n = 1u << c->n_log2, sb = n * 8192u, db = n * 16u;
  if (c->n_log2 < 2 || c->n_log2 > 6 || c->buf_log2 < 12 || c->buf_log2 > 22 || (c->buf_pa & ((1u << c->buf_log2) - 1u)) ||
      c->slots_pa != c->buf_pa || c->desc_pa < c->slots_pa + sb || c->desc_pa + db > c->buf_pa + (1u << c->buf_log2) ||
      (c->desc_pa & 15u)) {
    kinc(x, R5S2_K_RS_BAD);
    x->h->rs_state = 2;
    return -2;
  }
  uint8_t *b = x->p->map_rs(c->buf_pa, c->buf_log2);
  if (!b) {
    kinc(x, R5S2_K_RS_BAD);
    x->h->rs_state = 2;
    return -3;
  }
  /* the fabric's view must be "empty at p0": cons_r = p0 (the daemon armed ring S with prod_r = cons_r = p0; nobody else writes
     prod_r). A different cons_r = another producer was here or a clear happened since: refuse (no PL write at all). */
  if (x->q_seen != x->h->q_req) {
    kinc(x, R5S2_K_RS_BAD);
    return -4;
  }
  const uint32_t cr = x->p->rd(R5S2_RINGR_CONS_R);
  kinc(x, R5S2_K_PL_READS);
  if (cr != c->p0) {
    kinc(x, R5S2_K_RS_BAD);
    x->h->rs_state = 2;
    return -5;
  }
  x->rs_slots = b, x->rs_desc = b + (c->desc_pa - c->buf_pa), x->rs_n = n, x->rs_p = c->p0, x->rs_seq = c->p0, x->rs_gen = c->json_gen;
  memcpy(x->hdr42, c->hdr, 42);
  x->rs_ok = 1;
  x->h->rs_prod = x->rs_p;
  x->h->rs_state = 1;
  if (x->h->auth_state == 0)
    x->h->auth_state = 1;
  return 0;
}

/* one frame = the 42-byte template + the UQ1 header + the job bytes (ring_sw.c's ring_tx_send, R5 path: no cache ops, dsb +
   descriptor read-back before prod). Returns 0 = written (NOT yet published), -1 = ring full. */
static int rs_write(r5s2_t *x, int cls, uint32_t a20, uint32_t tag, const void *words, uint32_t nbytes)
{
  if (x->q_seen != x->h->q_req) /* no PL access at all once a quiesce is requested (checked right before) */
    return -2;
  const uint32_t cr = x->p->rd(R5S2_RINGR_CONS_R);
  kinc(x, R5S2_K_PL_READS);
  if (x->rs_p - cr >= x->rs_n) {
    kinc(x, R5S2_K_RS_FULL_SEEN);
    return -1;
  }
  const uint32_t s = x->rs_p & (x->rs_n - 1u);
  uint8_t *f = x->rs_slots + (size_t)s * 8192u, *d = x->rs_desc + (size_t)s * 16u;
  const uint32_t plen = 38u + nbytes, len = 42u + plen;
  memcpy(f, x->hdr42, 42);
  const uint32_t ipl = 28u + plen, ul = 8u + plen;
  f[16] = (uint8_t)(ipl >> 8), f[17] = (uint8_t)ipl;
  f[24] = 0, f[25] = 0;
  uint32_t sum = 0;
  for (int k = 14; k < 34; k += 2)
    sum += (k == 24) ? 0u : (uint32_t)(f[k] << 8 | f[k + 1]);
  while (sum >> 16)
    sum = (sum & 0xFFFFu) + (sum >> 16);
  sum = ~sum & 0xFFFFu;
  f[24] = (uint8_t)(sum >> 8), f[25] = (uint8_t)sum;
  f[38] = (uint8_t)(ul >> 8), f[39] = (uint8_t)ul, f[40] = 0, f[41] = 0;
  /* UQ1 header (rfsoc_ue_wire.h uq1_hdr_t, the plugin's fab_build for a one-frame job) */
  uint8_t *u = f + 42;
  memset(u, 0, 38);
  st16(u + 0, 0x5155u);                                     /* magic */
  u[2] = 1u;                                                /* version */
  u[3] = (uint8_t)(cls == R5S2_C_PD ? 0x12u : 0x14u);       /* PDSCH_JOB / PDCCH_JOB */
  st16(u + 4, 0x3u);                                        /* FIRST | LAST */
  st16(u + 6, (uint16_t)(nbytes / 4u));                     /* nsamps = payload / 4 */
  st32(u + 8, x->uq1_seq[cls]++);                           /* per type (ue_rxp / ue_jobdmx do not check job seq) */
  st32(u + 12, (a20 / 20u) | (a20 % 20u) << 10);            /* aux0 frame | slot << 10 */
  /* ts (16..23) 0 for DL jobs; aux1 (24) offset 0 */
  st32(u + 28, nbytes & 0xFFFFFFu);                         /* aux2 total job bytes */
  st32(u + 32, tag);                                        /* aux3 tag */
  memcpy(u + 38, words, nbytes);
  st16(d, (uint16_t)len), st16(d + 2, 0), st32(d + 4, x->rs_seq);
  const uint64_t t = x->p->now();
  st32(d + 8, (uint32_t)t), st32(d + 12, (uint32_t)(t >> 32));
  R5S2_DSB();
  (void)*(volatile const uint32_t *)(d + 12);                /* read-back of the descriptor's last word (ring_sw.c R5 path) */
  R5S2_DSB();
  return 0;
}

/* ------------------------------------------------------------------ permits */
static inline uint64_t rd64(volatile const uint32_t *lo, volatile const uint32_t *hi)
{
  uint32_t h, l, h2;
  do { h = *hi; R5MB_RMB(); l = *lo; R5MB_RMB(); h2 = *hi; } while (h != h2);
  return ((uint64_t)h << 32) | l;
}
/* the glue is alive iff ITS time stamp (written every slot) is < 5 ms old - never "the heartbeat changed since I last looked"
   (an R5 resuming after a stall would take an old change for a live glue) */
static int glue_fresh(const r5s2_t *x, uint64_t now)
{
  const uint64_t g = rd64(&x->h->g_t_lo, &x->h->g_t_hi);
  /* the glue's stamp is the A53 counter, `now` the R5's: a stamp up to 1 ms "ahead" (a counter offset) is still fresh */
  return g && (int64_t)(now - g) > -100000 && (int64_t)(now - g) < (int64_t)R5S2_GLUE_FRESH_TICKS;
}
/* ring S is the daemon's buffer: write into it only while the agent says the daemon that owns it is alive (its validity word
   = 1 << 31 | the ring generation of our configuration, its tick < 20 ms old) */
static int agent_valid(const r5s2_t *x, uint64_t now)
{
  volatile const uint32_t *v = (volatile const uint32_t *)(x->shm + R5S2_AGENT_VALID_OFF);
  if (v[0] != (R5S2_V | x->rs_gen))
    return 0;
  const uint64_t t = rd64(&v[1], &v[2]);
  return t && (int64_t)(now - t) > -100000 && (int64_t)(now - t) < (int64_t)R5S2_AGENT_FRESH_TICKS; /* +-offset tolerant */
}
int r5s2_active(const r5s2_t *x, int cls)
{
  return x->armed && !x->quiesced && x->rs_ok && !x->glue_stale && (x->parts & (cls == R5S2_C_PD ? R5S2_P_PD : R5S2_P_PC));
}
int r5s2_probe_idle(r5s2_t *x, uint32_t budget)
{
  volatile const uint32_t *ag = (volatile const uint32_t *)(x->shm + R5S2_AGENT_PROBE_OFF);
  /* outside a window the ON word is read only every 16th idle call: < 1 extra DDR read per 16 us of idle time */
  if (x->quiesced || (!x->pr_win && ((++x->pr_skip) & 15u)) || ag[R5S2_AP_ON] != R5S2_PROBE_ON) {
    x->pr_win = 0; /* the read chain is kept: a sample across a window edge carries its long gap and the agent drops it */
    return 0;
  }
  x->pr_win = 1;
  r5s2_hdr_t *h = x->h;
  const uint64_t t0 = x->p->now(), tend = t0 + budget;
  kinc(x, R5S2_K_PROBE_CALLS);
  if (t0 - x->pr_last_emit >= R5S2_PROBE_EMIT_TICKS) { /* R5 -> A53: store, DSB, read-back, then the stamp (where a wait starts) */
    x->pr_last_emit = t0;
    const uint32_t q = (++x->pr_emit_seq) & 0x7FFFFFFFu;
    h->pr_pong = q;
    R5S2_DSB();
    (void)h->pr_pong;
    const uint64_t td = x->p->now();
    h->pr_t2_lo = (uint32_t)td, h->pr_t2_hi = (uint32_t)(td >> 32);
    R5MB_WMB();
    h->pr_t2_seq = q;
    h->pr_emit = h->pr_emit + 1u;
  }
  /* A53 -> R5: per iteration ONE read of PING and ONE read of the counter's low word (two full 64-bit
    counter reads per iteration made an iteration 1-3 us on the board, the 2-iteration window > 3 us, every a2r
    sample discarded). The read that first returns a new PING sampled after the previous iteration's counter read
    (lo[-1]); the one before it, which did not see it, sampled after lo[-2]: the store became visible in (lo[-2],
    lo[0]] -> gap = lo[0] - lo[-2], upper bound stamp = lo[0]. */
#ifdef R5S2_PROBE_OLDLOOP
  uint64_t t = t0;
  do {
    const uint64_t ta = x->p->now();
    const uint32_t v = ag[R5S2_AP_PING];
    const uint64_t tb = x->p->now();
    if (v != x->last_ping) {
      if (x->pr_have_prev) {
        const uint64_t g = tb - x->pr_ta_prev;
        h->pr_seen_lo = (uint32_t)tb, h->pr_seen_hi = (uint32_t)(tb >> 32);
        h->pr_gap = g > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)g;
        R5MB_WMB();
        h->pr_seen_seq = v;
        h->pr_seen_n = h->pr_seen_n + 1u;
      }
      x->last_ping = v;
    }
    x->pr_ta_prev = ta, x->pr_have_prev = 1;
    t = tb;
  } while (t < tend);
#else
  const uint32_t lo0 = (uint32_t)t0, bud = budget;
  /* the chain of counter reads continues across calls (the previous PING read may be the last of the previous idle call; the
     window then includes the work in between, and the agent's gap filter decides) */
  uint32_t l1 = x->pr_have_prev ? x->pr_l1 : lo0, l2 = x->pr_have_prev ? x->pr_l2 : lo0, lo = lo0;
  int nk = x->pr_have_prev ? 2 : 0;
  do {
    const uint32_t v = ag[R5S2_AP_PING];
    lo = x->p->now_lo ? x->p->now_lo() : (uint32_t)x->p->now();
    if (v != x->last_ping) {
      if (nk >= 1) {                              /* l2 = the counter read before the previous PING read (or the call's t0) */
        const uint64_t tb = (t0 & ~0xFFFFFFFFull) + lo + (lo < lo0 ? 0x100000000ull : 0u);
        h->pr_seen_lo = (uint32_t)tb, h->pr_seen_hi = (uint32_t)(tb >> 32);
        h->pr_gap = lo - l2;
        R5MB_WMB();
        h->pr_seen_seq = v;
        h->pr_seen_n = h->pr_seen_n + 1u;
      }
      x->last_ping = v;
    }
    l2 = l1, l1 = lo, nk++;
  } while ((uint32_t)(lo - lo0) < bud);
  x->pr_l1 = l1, x->pr_l2 = l2, x->pr_have_prev = 1;
  const uint64_t t = (t0 & ~0xFFFFFFFFull) + lo + (lo < lo0 ? 0x100000000ull : 0u);
#endif
  if (t - tend > h->pr_over_max) h->pr_over_max = (uint32_t)(t - tend);
  r5mb_lat_add(&x->st.lat[R5S2_L_VIS_A2R], tend, t);   /* overrun past the budget */
  return 1;
}
uint32_t r5s2_tag_for(const r5s2_t *x, uint32_t a20, int cls)
{
  return x->armed ? r5s2_tag(x->epoch, a20, cls) : 0u;
}

void r5s2_step(r5s2_t *x)
{
  r5s2_hdr_t *h = x->h;
  const uint64_t now = x->p->now();
  h->r5_hb = h->r5_hb + 1u;
  /* quiesce (daemon / stage): stop every PL access for good, then ack. Never undone in this boot (the daemon stops the R5). */
  const uint32_t q = h->q_req;
  if (q != x->q_seen) {
    x->q_seen = q;
    x->quiesced = 1, x->armed = 0;
    kinc(x, R5S2_K_QUIESCE);
    h->auth_state = 3;
    R5S2_FULLMB();
    h->q_ack = q;
  }
  /* the glue heartbeat's visibility stamp (g_t written before g_hb; information) + the glue's freshness by its time stamp */
  const uint32_t ghb = h->g_hb;
  if (x->have_ghb && ghb != x->last_ghb) {
    R5MB_RMB();
    const uint64_t gt = rd64(&h->g_t_lo, &h->g_t_hi);
    if (gt)
      r5mb_lat_add(&x->st.vis_g2r, gt, now);
  }
  x->have_ghb = 1, x->last_ghb = ghb;
  {
    const int st = !glue_fresh(x, now);
    if (st && !x->glue_stale) kinc(x, R5S2_K_GLUE_STALE);
    x->glue_stale = (uint32_t)st;
  }
  if (x->quiesced)
    return;
  /* the window (glue line): take a new generation over */
  const uint32_t g = h->auth_gen;
  if (g != x->gen_seen) {
    R5MB_RMB();
    const uint32_t want = h->auth_want, from = h->auth_from, ep = h->epoch, parts = h->parts, vis = h->pad2[0];
    const uint32_t ulm = h->pad2[R5S2_ULMASK_W];
    R5MB_RMB();
    if (h->auth_gen == g) { /* a consistent snapshot (the glue writes the fields, WMB, then auth_gen) */
      x->gen_seen = g;
      const int arm = want == 1 && (from & R5S2_V) && h->g_magic == R5S2_GLUE_MAGIC && x->rs_ok;
      if (arm && !x->armed) kinc(x, R5S2_K_ARM);
      if (!arm && x->armed) kinc(x, R5S2_K_DISARM);
      x->armed = (uint32_t)arm, x->from = from, x->epoch = ep & 0xFFu, x->parts = parts;
      x->from_pending = 1; /* the window's start in the R5's unwrapped numbering is fixed at the next decision (a20 + r5abs pair) */
      x->vis_ticks = vis ? (vis > 100000u ? 100000u : vis) : R5S2_VIS_TICKS_DEF;
      x->ulmask = (ulm & R5S2_V) ? ulm : 0u;
      h->auth_state = arm ? 2u : (x->rs_ok ? 1u : 0u);
      R5MB_WMB();
      h->auth_gen_ack = g;
    }
  }
}

/* ------------------------------------------------------------------ decisions */
static void ent_write(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs, int st, uint32_t tag, uint32_t info)
{
  r5s2_ent_t *e = &x->tab[cls][a20 % R5S2_NTAB];
  e->w0 = r5s2_w0(R5S2_E_NONE, a20);   /* invalidate first: a reader that saw the old entry re-checks w0 */
  R5MB_WMB();
  e->r5abs = r5abs, e->tag = tag, e->info = info;
  R5MB_WMB();
  e->w0 = r5s2_w0(st, a20);
}
static void done_mark(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs)
{
  x->last[cls] = a20, x->last_abs[cls] = r5abs, x->have_last[cls] = 1;
  x->h->done[cls] = R5S2_V | a20;
}
void r5s2_refuse(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs, int reason)
{
  a20 %= R5S2_A20;
  if (!x->armed)
    return; /* no window: the R5 writes no entries at all */
  if (x->have_last[cls] && (int32_t)(r5abs - x->last_abs[cls]) <= 0) { /* never touch a slot decided before (a duplicate group) */
    kinc(x, R5S2_K_REF_ORDER);
    return;
  }
  ent_write(x, cls, a20, r5abs, R5S2_E_REFUSED, r5s2_tag(x->epoch, a20, cls), (uint32_t)reason << 24);
  done_mark(x, cls, a20, r5abs);
  if (reason == R5S2_R_OFF || reason == R5S2_R_PAST || reason == R5S2_R_STOLEN) /* sendable, not sent (counts in the share) */
    kinc(x, cls == R5S2_C_PD ? R5S2_K_MISS_PD : R5S2_K_MISS_PC);
  kinc(x, reason == R5S2_R_VERDICT ? R5S2_K_REF_VERDICT : reason == R5S2_R_SCOPE ? R5S2_K_REF_SCOPE
          : reason == R5S2_R_EMPTY ? R5S2_K_REF_EMPTY : reason == R5S2_R_PAST ? R5S2_K_REF_PAST
          : reason == R5S2_R_NOWIN ? R5S2_K_REF_NOWIN : reason == R5S2_R_STOLEN ? R5S2_K_REF_STOLEN
          : reason == R5S2_R_NOOK ? R5S2_K_REF_NOOK : reason == R5S2_R_GSTALE ? R5S2_K_REF_GSTALE
          : reason == R5S2_R_ULSLOT ? R5S2_K_REF_ULSLOT : R5S2_K_REF_OFF);
}

int r5s2_job(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs, const void *words, uint32_t nbytes, uint64_t T, int have_T,
             int verdict, uint32_t ndi, uint32_t pid)
{
  a20 %= R5S2_A20;
  r5s2_hdr_t *h = x->h;
  if (!x->armed)
    return 0;
  if (x->have_last[cls] && (int32_t)(r5abs - x->last_abs[cls]) <= 0) { /* claims only move forward: one decision per slot */
    kinc(x, R5S2_K_REF_ORDER);
    return 0;
  }
  if (cls == R5S2_C_PC && (x->ulmask & R5S2_V) && ((x->ulmask >> (a20 % 20u)) & 1u)) { /* an UL-only slot: no PDCCH job */
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_ULSLOT);
    return 0;
  }
  { /* the glue's freshness checked HERE by its time stamp: an R5 resuming after a stall never claims for a gone glue */
    const int st = !glue_fresh(x, x->p->now());
    if (st && !x->glue_stale) kinc(x, R5S2_K_GLUE_STALE);
    x->glue_stale = (uint32_t)st;
  }
  if (!r5s2_active(x, cls)) { /* a stale glue (nobody decides for the A53 either) is told apart from a real OFF */
    r5s2_refuse(x, cls, a20, r5abs, x->armed && !x->quiesced && x->rs_ok && x->glue_stale ? R5S2_R_GSTALE : R5S2_R_OFF);
    return 0;
  }
  if (verdict != 0) {
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_VERDICT);
    return 0;
  }
  if (x->from_pending) { /* the window's start in the R5's own unwrapped numbering: a circular a20 compare would close the window
                            again 10240 slots later; the pair (a20, r5abs) of this decision maps the glue's a20 */
    x->from_abs = r5abs + (uint32_t)r5s2_cd(x->from & 0x7FFFFFFFu, a20);
    x->from_pending = 0;
  }
  if ((int32_t)(r5abs - x->from_abs) < 0) {               /* before the window's start (unwrapped: no 10240-slot flip) */
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_NOWIN);
    return 0;
  }
  if (r5s2_le_mark(a20, h->steal[cls])) {                  /* the A53 has already taken this slot (or a later one) */
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_STOLEN);
    return 0;
  }
  const uint64_t t0 = x->p->now();
  if (cls == R5S2_C_PD && have_T && t0 > T + R5S2_PD_SEND_TICKS) { /* too late for the fabric: the A53's own late rule applies */
    kinc(x, R5S2_K_LATE_PD);
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_PAST);
    return 0;
  }
  const uint32_t c0 = x->p->cyc ? x->p->cyc() : 0u;
  const uint32_t tag = r5s2_tag(x->epoch, a20, cls);
  const uint32_t info0 = ((uint32_t)(verdict & 0xFF) << 16) | ((pid & 0xFFu) << 8) | ((ndi & 1u) << 7);
  if (!agent_valid(x, t0)) {                               /* the daemon owning ring S may be gone */
    kinc(x, R5S2_K_REF_AGENT);
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_OFF);
    return 0;
  }
  /* the frame into ring S first (not published: prod_r is written only after the claim's re-check) */
  if (rs_write(x, cls, a20, tag, words, nbytes)) {
    kinc(x, R5S2_K_WD_FULL);
    r5s2_refuse(x, cls, a20, r5abs, R5S2_R_OFF);
    return 0;
  }
  /* CLAIM (intent first) */
  r5s2_ent_t *e = &x->tab[cls][a20 % R5S2_NTAB];
  e->w0 = r5s2_w0(R5S2_E_NONE, a20);
  R5MB_WMB();
  e->r5abs = r5abs, e->tag = tag, e->info = info0;
  R5MB_WMB();
  e->w0 = r5s2_w0(R5S2_E_CLAIM, a20);
  done_mark(x, cls, a20, r5abs);
  R5S2_FULLMB();
  R5S2_DSB();
  (void)e->w0;                                             /* read-back */
  if (x->vis_ticks) {
    const uint64_t tv = x->p->now();
    while (x->p->now() - tv < x->vis_ticks) { }
  }
  R5S2_HOOK(1, cls, a20);
  const uint32_t s_irq = x->p->irq_save ? x->p->irq_save() : 0u;
  /* ... then the fresh check: the steal word, the window, the quiesce request */
  const uint32_t stl = h->steal[cls];
  R5MB_RMB();
  const uint32_t g = h->auth_gen, want = h->auth_want, q = h->q_req;
  int why = 0;
  if (r5s2_le_mark(a20, stl)) why = R5S2_W_STEAL;
  else if (g != x->gen_seen || want != 1) why = R5S2_W_REVOKE;
  else if (q != x->q_seen) why = R5S2_W_QUIESCE;
  if (why) {
    if (x->p->irq_restore) x->p->irq_restore(s_irq);
    e->info = info0 | (uint32_t)why << 24;
    R5MB_WMB();
    e->w0 = r5s2_w0(R5S2_E_WITHDRAWN, a20);
    kinc(x, why == R5S2_W_STEAL ? R5S2_K_WD_STEAL : why == R5S2_W_REVOKE ? R5S2_K_WD_REVOKE : R5S2_K_WD_QUIESCE);
    h->n_wd[cls] = h->n_wd[cls] + 1u;
    kinc(x, cls == R5S2_C_PD ? R5S2_K_MISS_PD : R5S2_K_MISS_PC);
    return 0;
  }
  /* publish: the frame is in DDR (dsb + read-back in rs_write); prod_r is the R5's register alone */
  x->rs_p++, x->rs_seq++;
  x->p->wr(R5S2_RINGR_PROD_R, x->rs_p);
  if (x->p->irq_restore) x->p->irq_restore(s_irq);
  const uint64_t t1 = x->p->now();
  kinc(x, R5S2_K_PL_WRITES);
  h->pl_writes = x->st.k[R5S2_K_PL_WRITES];
  h->rs_prod = x->rs_p;
  R5MB_WMB();
  e->w0 = r5s2_w0(R5S2_E_SENT, a20);
  h->n_sent[cls] = h->n_sent[cls] + 1u;
  kinc(x, cls == R5S2_C_PD ? R5S2_K_SENT_PD : R5S2_K_SENT_PC);
  r5mb_lat_add(&x->st.lat[R5S2_L_SEND], t0, t1);
  if (have_T) {
    if (cls == R5S2_C_PD) {
      r5mb_lat_add(&x->st.lat[R5S2_L_OUT_PD], T, t1);
      r5mb_lat_add(&x->st.lat[R5S2_L_SLACK_PD], t1, T + R5S2_D_JOB_TICKS);
    } else {
      r5mb_lat_add(&x->st.lat[R5S2_L_LEAD_PC], t1, T + 50000u); /* T(n + 1) */
      if (t1 > T + 50000u) kinc(x, R5S2_K_LATE_PC);
    }
  }
  const uint32_t c = (x->p->cyc ? x->p->cyc() : 0u) - c0;
  if (c > x->st.k[R5S2_K_CYC_SEND_MAX]) x->st.k[R5S2_K_CYC_SEND_MAX] = c;
  return 1;
}

void r5s2_export(r5s2_t *x)
{
  x->st.auth_state = x->h->auth_state, x->st.auth_gen_ack = x->h->auth_gen_ack, x->st.abs_now = x->ctl->r5_abs;
  r5mb_export(x->shm + R5S2_STAT_OFF, &x->st, sizeof x->st);
}
