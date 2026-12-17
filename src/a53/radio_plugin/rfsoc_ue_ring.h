/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_ring.h: Plugin part for the shared-memory rings between the fabric and the A53 (used on the board).
 */
/*  Included at the END of rfsoc_ue_lib.c (after rfsoc_ue_fab.h). Ring layout and rules: ring_sw.{c,h} and
 * ring_defs.h in this directory. The radio daemon sets the rings up (ring_v20.py) and describes them in
 * /dev/shm/ue_ring.json.
 *
 * In plain words:
 *  - Selected by RFSOC_UE_TRANSPORT=ring.
 *  - The daemon (ue_radiod + ring_v20.py) owns the ring buffers and the two cores; this process only MAPS them, from the
 *    hand-over file /dev/shm/ue_ring.json (physical addresses, sizes, register bases and offsets): buffers through
 *    /dev/mem WITHOUT O_SYNC (cached, rule 1: device memory would fault on the UQ1 header at +42), registers with O_SYNC.
 *  - ONE ring thread ("rfsoc_rx") replaces the RX-stream thread (port 50130) and the record thread (port 50132): it
 *    blocks on the fabric IRQ (/dev/uio4: read = wait, write 1 = re-enable; never mmap), drains ring A (ring R is the R5's), and
 *    hands each frame's UDP payload to the SAME handler the socket thread called, chosen by the
 *    frame's UDP destination port. cons is advanced only past frames whose handler returned (ring_sw.c).
 *    Level semantics: irq_a = prod != cons (with hold-off); the line is re-enabled only after cons was written, so a
 *    frame that landed during the drain keeps the line high and fires again (no lost wake-up). A 10-ms poll timeout is
 *    only a safety net (and counted: a timeout drain that finds frames would be a lost wake-up).
 *  - ONE sender thread ("rfsoc_rtx") is the only writer of the A53 -> board ring ( (4)). Every producer thread (OAI's
 *    slot threads through fab_send / REG writes, the pacer "rfsoc_tx", the UL sender "rfsoc_ultx", control) pushes
 *    into its OWN lock-free single-producer queue; the sender writes the items into the ring in CALL ORDER. Full
 *    rules ( (3)), decided on the PRODUCER's thread before anything is queued, so the caller gets the answer at once:
 *    ring room is reserved per call (all frames of a job or none); jobs and keep-alives on a full ring (or a full
 *    queue) are dropped and counted (tx_full_job / tx_full_ka); REG_WRITE / UL_STAGE wait <= 200 us, spinning on
 *    cons, then return an error (tx_full_wait / tx_full_err).
 *  - Pointer lifetime ( rule 2 (a)): handlers get a pointer into the ring slot, valid only during the call; the
 *    plugin's handlers copy (ring_put, re_dl_packet, fab_packet -> the glue's rx_u5 memcpy). Test switch
 *    RFSOC_UE_RING_BOUNCE=1: every frame is first copied into a malloc'ed buffer that is freed when the handler
 *    returns, so ASan reports any handler that keeps the pointer (test_ringsw.c).
 *  - TB completeness (rule 2 (c)): ring_tb (count only) follows TB_REC + payload segments with the per-type payload seq
 *    and counts ring_tb_partial; the glue never delivers a TB whose byte intervals are incomplete (ue_fab.c pl_complete:
 *    deadline NACK, fack_pl_lost), so a partial TB never reaches OAI as whole.
 *  - RING_GAP ( (5) (a), (d)): DROP_BEFORE or a seq jump = counted, the t_pl range logged (<= 1 / s), > 3 gaps in 1 s
 *    = a gap storm (counted, logged). (b) early expiry of pending jobs and (c) are glue / R5 actions: not here.
 *
 * Environment (read once at rtp_start):
 *   RFSOC_UE_TRANSPORT  udp | ring
 *   RFSOC_UE_RING_JSON  hand-over file (default /dev/shm/ue_ring.json)
 *   RFSOC_UE_RING_MEM   file mapped for the ring buffers, offsets = physical addresses (default /dev/mem, no O_SYNC)
 *   RFSOC_UE_RING_REGS  file mapped for the core registers (default /dev/mem, O_SYNC)
 *   RFSOC_UE_RING_UIO IRQ node
 *   RFSOC_UE_RING_KPUB  cons written every K frames (default 8) and at the end of every drain
 *   RFSOC_UE_RING_CORE / RFSOC_UE_RING_TX_CORE  CPUs of the ring thread / sender (default rx_core / tx_core)
 *   RFSOC_UE_RING_BOARD_MAC dst MAC of the A53 -> board frames if the hand-over file has no "wire" (default the
 *                       value of the daemon's configuration); dst IP / port = data_ip / board_port RFSOC_UE_RING_BOUNCE 1
 *                       = test switch (above): RFSOC_UE_RING_RECFIRST 1 = records (port 50132) are handed out before
 *                       the bulk RX-stream frames of the same drain, also those landing while the bulk is handled
 *                       (rtp_rx_drain_rf) RFSOC_UE_RING_ISOLATE 1 = every other thread of the process off the ring
 *                       thread's CPU; 2 = only threads below SCHED_FIFO / RR RFSOC_UE_RING_ISOLATE_PRIO (default 90)
 *                       - PREEMPT_NONE kernel RFSOC_UE_RING_REC_TFAB 1 = policy switch: TB / MEAS records get the
 *                       receive time t_pl + off + RFSOC_UE_RING_REC_TFAB_US (default 100) when earlier: the glue's
 *                       late-record checks judge the fabric, not the A53 drain: RFSOC_UE_RING_IRQ_CPU=N moves the
 *                       fabric IRQ (the uio device's line in /proc/interrupts, or RFSOC_UE_RING_IRQ_NUM) to CPU N
 *                       while the ring runs rfsoc_ue_irqaff.h; root needed; the old affinity is written back at the
 *                       stop */
#include "rfsoc_ue_irqaff.h"
#include <fcntl.h>
#include <poll.h>
#include <semaphore.h>
#include <sys/un.h>
#include <dirent.h>
#include <sys/syscall.h>
#include "ring_sw.c" /* ring_sw.h, ring_defs.h: the reference reader / writer, copied */

#define RTP_MAXQ 32                /* producer queues (threads); more threads share one queue under a mutex */
#define RTP_QBYTES (256u << 10)    /* bytes per producer queue (>= 30 maximal frames) */
#define RTP_IH 24u                 /* item header */
#define RTP_WRAP 0xFFFFFFFFu
#define RTP_CFG_WAIT_NS 200000     /* (3): config class bounded wait */
#define RTP_LH_N 250               /* lag histogram bins (+ 1 overflow) */
#define RTP_LH_US 20               /* bin width, us (250 x 20 = 5 ms) */

typedef struct {
  uint64_t ticket, t_push;
  uint32_t len;
  uint16_t cls, pad;
} rtp_ih_t;

typedef struct {
  _Atomic uint32_t head; /* consumer (sender thread) */
  char pad0[60];
  _Atomic uint32_t tail; /* producer (the owning thread) */
  char pad1[60];
  _Atomic int state;     /* 0 free, 1 owned, 2 orphaned (owner exited; recycled once empty) */
  uint8_t *_Atomic buf;
  _Atomic uint32_t max_used;
} rtp_q_t;

typedef struct {
  int on, started, have_dev;
  rfsoc_t *r;
  /* mapping */
  void *mw, *mr, *mrw, *mrr;           /* mmap bases (for munmap) */
  size_t lw, lr, lrw, lrr;
  uint8_t *w_slots, *w_desc, *r_slots, *r_desc;
  volatile uint32_t *regw, *regr;
  uint32_t nb, ns, gen;
  unsigned o_w_prod, o_w_cons, o_r_prod, o_r_cons; /* register offsets used on the hot path */
  unsigned o_w[16], o_r[8];            /* counters printed (see rtp_print) */
  int uio_fd;
  int kpub, bounce, rx_core, tx_core;
  uint16_t host_port, rec_port, cap_port;
  /* board -> A53 */
  ring_rx_t rx;
  ring_tb_t tb;
  pthread_t rx_thr, tx_thr;
  _Atomic int run, tx_run, fab_busy;
  rx_seq_t sq;
  bool clk_src, any_stream;
  uint64_t t_drain;
  uint64_t t_pass; /* start of the current pass (every frame of it landed before): the records' receive time */
  uint64_t prev_tpl, gap_t_log, gap_win_t;
  int gap_win_n;
  _Atomic uint64_t f_stream, f_rec, f_cap, f_other, f_nofab, f_nodev, gaps, gap_lost, gap_storms, irq_reads, irq_tmo,
      tmo_data, drains, drain_max, hwm, skipped_open, spurious, dt_max_ns, tpl_bad, drain_ns, uio_err;
  /* A53 -> board */
  ring_tx_t tx;
  uint8_t hdr[42];
  _Atomic uint32_t resv, cons_seen;
  _Atomic uint64_t ticket;
  rtp_q_t q[RTP_MAXQ + 1];             /* [RTP_MAXQ] = the shared queue (mutex) */
  _Atomic int nq;
  pthread_mutex_t shared_mtx;
  pthread_key_t key;
  sem_t sem;
  _Atomic uint64_t tx_frames, tx_calls, tx_full_job, tx_full_ka, tx_full_wait, tx_full_err, tx_qfull, tx_unexp, tx_shared,
      tx_lat_max_ns, tx_lat_over50, tx_bad, tx_off, q_regs, q_recycled;
  _Atomic uint64_t tx_lat_h[24];        /* push -> ring write, log2 bins of 0.25 us: [0] < 0.25 us, [k] < 0.25 * 2^k us */
  /* where a record's host lag comes from. The fabric stamps every frame with t_pl (ring_tcnt at ring_hz, the moment
    ue_ringw wrote it); off = min(t_host - t_pl) over two 0.5-s blocks (= the clock offset + the smallest transit),
    so t_pl + off is the host time the frame would have been handled with no host lag. Histograms (RTP_LH_N bins of
    RTP_LH_US us + overflow): [0] record lag = handler start - (t_pl + off), [1] wake lag = drain start - (t_pl +
    off) of the drain's first frame (IRQ / wake-up / scheduling), [2] record queue = handler start - max(drain
    start, t_pl + off) (head-of-line behind other frames of the same drain). */
  double tpl_ns_per_tick;
  int lag_have;
  int64_t lag_off, lag_blk[2];
  uint64_t lag_blk_t;
  _Atomic uint64_t lag_h[3][RTP_LH_N + 1], lag_max[3], lag_wmax[3], lag_n[3], rec_hdl_ns, rec_hdl_max, rec_hdl_wmax,
      rec_hdl_over200, rec_hdl_n;
  int recfirst, iso, iso_prio, rec_tfab, first_in_drain, rf_phase;
  int64_t rec_tfab_allow_ns;
  uint8_t *rf_done;
  _Atomic int rx_tid;
  pthread_t iso_thr;
  int iso_started;
  int irq_cpu, irq_num, irq_set; /* RFSOC_UE_RING_IRQ_CPU (-1 off), the IRQ moved, 1 = moved (restore at the stop) */
  char irq_old[64];
  _Atomic uint64_t rf_ahead, rf_passes, tfab_n, tfab_max_ns, iso_moved, iso_kept, iso_sweeps, iso_err;
} rtp_t;

static rtp_t g_rtp;
static pthread_mutex_t g_rtp_mtx = PTHREAD_MUTEX_INITIALIZER;
static int g_rtp_mode = -1;
/* test hook (test_ringsw.c): every frame handed out by the drain, before it is dispatched */
static void (*rtp_test_tap)(const ring_frame_t *fr, int port, const uint8_t *pl, unsigned plen);
static int64_t rtp_test_tx_delay_ns; /* test only: the sender spends this long per item (queues build up) */

static int rtp_on(void)
{
  int m = __atomic_load_n(&g_rtp_mode, __ATOMIC_ACQUIRE);
  if (m < 0) {
    const char *e = getenv("RFSOC_UE_TRANSPORT");
    m = e && !strcmp(e, "ring") ? 1 : 0;
    if (e && strcmp(e, "ring") && strcmp(e, "udp"))
      plog("RFSOC_UE_TRANSPORT '%s' unknown: udp\n", e);
    __atomic_store_n(&g_rtp_mode, m, __ATOMIC_RELEASE);
  }
  return m;
}

/* ------------------------------------------------------------------ hand-over file (a tolerant reader for ring_v20.py's
   json.dump: keys are unique inside each object we read) */
static const char *rtp_jkey(const char *s, const char *e, const char *key)
{
  char k[64];
  const int n = snprintf(k, sizeof k, "\"%s\"", key);
  for (const char *p = s; p && p + n <= e; p++) {
    p = memmem(p, (size_t)(e - p), k, (size_t)n);
    if (!p)
      return NULL;
    const char *c = p + n;
    while (c < e && (*c == ' ' || *c == '\n' || *c == '\t' || *c == '\r'))
      c++;
    if (c < e && *c == ':')
      return c + 1;
  }
  return NULL;
}
static int rtp_jobj(const char *s, const char *e, const char *key, const char **os, const char **oe)
{
  const char *c = rtp_jkey(s, e, key);
  if (!c)
    return -1;
  while (c < e && *c != '{')
    c++;
  if (c >= e)
    return -1;
  int d = 0;
  for (const char *p = c; p < e; p++) {
    if (*p == '{')
      d++;
    else if (*p == '}' && --d == 0) {
      *os = c, *oe = p + 1;
      return 0;
    }
  }
  return -1;
}
static int rtp_jint(const char *s, const char *e, const char *key, long long *v)
{
  const char *c = rtp_jkey(s, e, key);
  if (!c)
    return -1;
  char *end;
  const long long x = strtoll(c, &end, 0);
  if (end == c)
    return -1;
  *v = x;
  return 0;
}
static int rtp_jstr(const char *s, const char *e, const char *key, char *out, size_t on)
{
  const char *c = rtp_jkey(s, e, key);
  if (!c)
    return -1;
  while (c < e && *c != '"')
    c++;
  const char *q = c < e ? memchr(c + 1, '"', (size_t)(e - c - 1)) : NULL;
  if (!q || (size_t)(q - c - 1) >= on)
    return -1;
  memcpy(out, c + 1, (size_t)(q - c - 1));
  out[q - c - 1] = 0;
  return 0;
}

static int rtp_parse_mac(const char *s, uint8_t m[6])
{
  unsigned x[6];
  if (sscanf(s, "%x:%x:%x:%x:%x:%x", &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]) != 6)
    return -1;
  for (int i = 0; i < 6; i++)
    m[i] = (uint8_t)x[i];
  return 0;
}

static void *rtp_map(const char *path, int osync, uint64_t phys, size_t len, void **base, size_t *mlen)
{
  const int fd = open(path, O_RDWR | (osync ? O_SYNC : 0));
  if (fd < 0) {
    plog("ring: open %s: %s\n", path, strerror(errno));
    return NULL;
  }
  const uint64_t pg = (uint64_t)sysconf(_SC_PAGESIZE), off = phys & ~(pg - 1), delta = phys - off;
  *mlen = (size_t)((len + delta + pg - 1) & ~(pg - 1));
  void *p = mmap(NULL, *mlen, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)off);
  close(fd);
  if (p == MAP_FAILED) {
    plog("ring: mmap %s at %#" PRIx64 " + %zu: %s\n", path, phys, len, strerror(errno));
    return NULL;
  }
  *base = p;
  return (uint8_t *)p + delta;
}

static int rtp_uio_open(const char *spec)
{
  if (!strncmp(spec, "fd:", 3))
    return atoi(spec + 3);
  if (!strncmp(spec, "unix:", 5)) {
    const int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    struct sockaddr_un a = {.sun_family = AF_UNIX};
    snprintf(a.sun_path, sizeof a.sun_path, "%s", spec + 5);
    if (fd < 0 || connect(fd, (struct sockaddr *)&a, sizeof a) < 0) {
      plog("ring: IRQ emulator %s: %s\n", spec + 5, strerror(errno));
      if (fd >= 0)
        close(fd);
      return -1;
    }
    return fd;
  }
  return open(spec, O_RDWR);
}

static inline void rtp_irq_enable(void)
{
  const uint32_t one = 1;
  if (write(g_rtp.uio_fd, &one, sizeof one) != (ssize_t)sizeof one)
    atomic_fetch_add(&g_rtp.spurious, 1u << 20); /* visible in the counters; never expected */
}

/* ------------------------------------------------------------------ board -> A53: the ring thread */
static void rtp_gap(rtp_t *g, const ring_frame_t *fr)
{
  atomic_fetch_add(&g->gaps, 1);
  atomic_fetch_add(&g->gap_lost, fr->lost);
  ring_tb_gap(&g->tb);
  const uint64_t t = g->t_drain;
  if (t - g->gap_win_t > 1000000000ull) {
    g->gap_win_t = t;
    g->gap_win_n = 0;
  }
  if (++g->gap_win_n == 4) { /* (5) (d): > 3 gaps in 1 s */
    atomic_fetch_add(&g->gap_storms, 1);
    plog("ring: RING_GAP storm (> 3 gaps within 1 s): resync wanted (flagged run)\n");
  }
  if (t - g->gap_t_log > 1000000000ull) {
    g->gap_t_log = t;
    plog("ring: RING_GAP seq %u flags %#x lost %u t_pl %" PRIu64 " .. %" PRIu64 " (gaps %" PRIu64 ")\n", fr->seq, fr->flags,
         fr->lost, g->prev_tpl, fr->t_pl, atomic_load(&g->gaps));
  }
}

/* ------------------------------------------------------------------ record host-lag instrumentation */
static inline int64_t rtp_tpl_ns(const rtp_t *g, uint64_t tpl) { return (int64_t)((double)tpl * g->tpl_ns_per_tick); }
/* the fabric -> host offset: minimum of (host time a frame was certainly in - its t_pl) over two 0.5-s blocks */
static inline void rtp_off_obs(rtp_t *g, int64_t d, uint64_t t)
{
  if (!g->lag_have) {
    g->lag_blk[0] = g->lag_blk[1] = d;
    g->lag_blk_t = t;
    g->lag_have = 1;
  } else if (t - g->lag_blk_t > 500000000ull) {
    g->lag_blk[1] = g->lag_blk[0];
    g->lag_blk[0] = d;
    g->lag_blk_t = t;
    g->lag_have = 2; /* two blocks seen: the minimum is a settled one */
  } else if (d < g->lag_blk[0])
    g->lag_blk[0] = d;
  g->lag_off = g->lag_blk[0] < g->lag_blk[1] ? g->lag_blk[0] : g->lag_blk[1];
}
static inline void rtp_amax(_Atomic uint64_t *m, uint64_t v)
{
  if (v > atomic_load_explicit(m, memory_order_relaxed))
    atomic_store_explicit(m, v, memory_order_relaxed);
}
static void rtp_lag_add(rtp_t *g, int k, int64_t ns)
{
  if (ns < 0)
    ns = 0;
  uint64_t b = (uint64_t)ns / (RTP_LH_US * 1000ull);
  if (b > RTP_LH_N)
    b = RTP_LH_N;
  atomic_fetch_add_explicit(&g->lag_h[k][b], 1, memory_order_relaxed);
  atomic_fetch_add_explicit(&g->lag_n[k], 1, memory_order_relaxed);
  rtp_amax(&g->lag_max[k], (uint64_t)ns);
  rtp_amax(&g->lag_wmax[k], (uint64_t)ns);
}
static double rtp_lag_pct(rtp_t *g, int k, double p)
{
  uint64_t n = 0, acc = 0;
  for (int i = 0; i <= RTP_LH_N; i++)
    n += atomic_load(&g->lag_h[k][i]);
  if (!n)
    return -1;
  for (int i = 0; i <= RTP_LH_N; i++) {
    acc += atomic_load(&g->lag_h[k][i]);
    if (acc >= p * n)
      return i == RTP_LH_N ? (double)atomic_load(&g->lag_max[k]) / 1e3 : (double)(i + 1) * RTP_LH_US; /* upper bin edge */
  }
  return -1;
}

static void rtp_frame(void *ctx, const ring_frame_t *fr)
{
  rtp_t *g = ctx;
  int64_t tpl_h = INT64_MIN; /* t_pl + off = this frame's host time without host lag (INT64_MIN: no model) */
  if (g->tpl_ns_per_tick > 0) {
    const int64_t tp = rtp_tpl_ns(g, fr->t_pl);
    rtp_off_obs(g, (int64_t)g->t_pass - tp, g->t_pass); /* every frame of the pass landed before t_pass */
    tpl_h = tp + g->lag_off;
    if (g->first_in_drain) {
      g->first_in_drain = 0;
      rtp_lag_add(g, 1, (int64_t)g->t_drain - tpl_h);
    }
  }
  if (fr->gap && !g->rf_phase)
    rtp_gap(g, fr);
  const uint8_t *f = fr->frame;
  uint8_t *bb = NULL;
  if (g->bounce) { /* test: the handler's pointer dies with the call (ASan) */
    bb = malloc(fr->len);
    memcpy(bb, f, fr->len);
    f = bb;
  }
  uint16_t dport = 0;
  const uint8_t *pl = NULL;
  unsigned plen = 0;
  const int udp = ring_udp(f, fr->len, &dport, &pl, &plen) == 0;
  if (rtp_test_tap)
    rtp_test_tap(fr, udp ? dport : -1, pl, plen);
  if (!udp)
    atomic_fetch_add(&g->f_other, 1);
  else if (dport == g->host_port) {
    rfsoc_t *dv = __atomic_load_n(&g->r, __ATOMIC_ACQUIRE);
    if (dv) {
      rx_stream_pkt(dv, pl, plen, &g->sq, &g->clk_src);
      g->any_stream = true;
    } else
      atomic_fetch_add(&g->f_nodev, 1);
    atomic_fetch_add(&g->f_stream, 1);
  } else if (dport == g->rec_port) {
    const uint64_t t_h = now_ns(); /* handler start */
    if (tpl_h != INT64_MIN) {
      rtp_lag_add(g, 0, (int64_t)t_h - tpl_h);
      rtp_lag_add(g, 2, (int64_t)t_h - ((int64_t)g->t_drain > tpl_h ? (int64_t)g->t_drain : tpl_h)); /* after the drain began or it landed */
    }
    if (plen > 3 && pl[3] == RING_T_TB_REC)
      ring_tb_msg(&g->tb, pl, plen);
    int64_t krx = (int64_t)g->t_pass; /* was t_drain (before frames of passes 2-4 landed) */
    /* Bounded (< 50 ms) against a model jump. */
    if (g->rec_tfab && tpl_h != INT64_MIN && g->lag_have > 1 && plen > 3 && (pl[3] == 0x13 || pl[3] == 0x19)) {
      const int64_t tf = tpl_h + g->rec_tfab_allow_ns;
      if (tf < krx && krx - tf < 50000000) {
        rtp_amax(&g->tfab_max_ns, (uint64_t)(krx - tf));
        krx = tf;
        atomic_fetch_add_explicit(&g->tfab_n, 1, memory_order_relaxed);
      }
    }
    atomic_store(&g->fab_busy, 1); /* seq_cst pair with ue_fab_tp_close: g_fab NULL, then wait for fab_busy 0 */
    fab_t *fb = __atomic_load_n(&g_fab, __ATOMIC_SEQ_CST);
    if (fb)
      fab_packet(fb, pl, (int)plen, krx);
    else
      atomic_fetch_add(&g->f_nofab, 1);
    atomic_store(&g->fab_busy, 0);
    atomic_fetch_add(&g->f_rec, 1);
    const uint64_t dh = now_ns() - t_h; /* the record handler's own time (the glue's mutex wait included) */
    atomic_fetch_add_explicit(&g->rec_hdl_ns, dh, memory_order_relaxed);
    atomic_fetch_add_explicit(&g->rec_hdl_n, 1, memory_order_relaxed);
    rtp_amax(&g->rec_hdl_max, dh);
    rtp_amax(&g->rec_hdl_wmax, dh);
    if (dh > 200000)
      atomic_fetch_add_explicit(&g->rec_hdl_over200, 1, memory_order_relaxed);
  } else if (dport == g->cap_port)
    atomic_fetch_add(&g->f_cap, 1); /* counted */
  else
    atomic_fetch_add(&g->f_other, 1);
  free(bb);
  if (!g->rf_phase) {
    if (fr->t_pl < g->prev_tpl)
      atomic_fetch_add(&g->tpl_bad, 1);
    g->prev_tpl = fr->t_pl;
  }
}

/* The window [cons, prod) is SCANNED in ring order (descriptor + frame cache invalidation, RING_GAP / t_pl-order
  bookkeeping) and every RECORD frame (UDP port 50132: SLOT_TICK, DCI, TB + payload, MEAS, UL status) is handed to
  its handler as soon as it is scanned. The other frames (RX stream: RE_DL / STATUS / RX_IQ; cap / other) are
  handed out behind, in ring order, one at a time; after each of them prod is read again and newly landed frames
  are scanned first. The re-scan stops once RTP_RF_PEEK frames were scanned in this call (the clock-model sample
  and the reader wake-up come at the end of the drain). cons moves only past handled frames (records: when scanned;
  bulk: in order), every k_pub frames and at the end. Order WITHIN each port is kept; between the two ports it was
  never defined; the TB tracker sees every gap in ring order before any later record. */
#define RTP_RF_PEEK 1024u
static inline void rtp_rf_scan(rtp_t *g, uint32_t pos, int *bulk_before)
{
  ring_rx_t *r = &g->rx;
  const uint32_t s = pos & (r->n - 1);
  const uint8_t *d = r->desc + (size_t)s * RING_DESC_B, *f = r->slots + (size_t)s * RING_SLOT_B;
  ring_frame_t fr;
  RING_INVAL(d, RING_DESC_B);
  fr.len = ld16(d), fr.flags = ld16(d + 2), fr.seq = ld32(d + 4), fr.t_pl = ld64(d + 8);
  fr.frame = f, fr.gap = 0, fr.lost = 0;
  if (fr.len == 0 || fr.len > RING_MAX_LEN) {
    r->bad_desc++;
    fr.len = 0;
  } else
    RING_INVAL(f, fr.len);
  if (fr.flags & RING_DF_DROP_BEFORE) {
    fr.gap = 1;
    r->drop_before++;
  }
  if (r->seq_valid && fr.seq != r->exp_seq) {
    fr.gap = 1;
    fr.lost = fr.seq - r->exp_seq;
    r->seq_lost += fr.lost;
  }
  r->exp_seq = fr.seq + 1, r->seq_valid = 1;
  if (fr.gap) {
    r->gaps++;
    rtp_gap(g, &fr);
  }
  if (fr.t_pl < g->prev_tpl)
    atomic_fetch_add(&g->tpl_bad, 1);
  g->prev_tpl = fr.t_pl;
  if (g->first_in_drain && g->tpl_ns_per_tick > 0) { /* the wake lag on the ring's oldest frame */
    const int64_t tp = rtp_tpl_ns(g, fr.t_pl);
    rtp_off_obs(g, (int64_t)g->t_pass - tp, g->t_pass);
    g->first_in_drain = 0;
    rtp_lag_add(g, 1, (int64_t)g->t_drain - (tp + g->lag_off));
  }
  uint16_t dport = 0;
  const uint8_t *pl = NULL;
  unsigned plen = 0;
  const int rec = fr.len && ring_udp(f, fr.len, &dport, &pl, &plen) == 0 && dport == g->rec_port;
  g->rf_done[s] = (uint8_t)(rec | (fr.gap << 1));
  if (rec) {
    if (*bulk_before)
      atomic_fetch_add_explicit(&g->rf_ahead, 1, memory_order_relaxed); /* a record handed out before older bulk frames */
    rtp_frame(g, &fr);
  } else if (fr.len)
    *bulk_before = 1;
}
static unsigned rtp_rx_drain_rf(rtp_t *g)
{
  ring_rx_t *r = &g->rx;
  uint32_t p = RING_RD(r->prod);
  RING_DMB_LD(); /* nothing below is read before prod */
  const uint32_t c0 = r->c;
  if (p == c0)
    return 0;
  uint32_t scan = c0;
  unsigned k = 0;
  int bulk_before = 0;
  g->rf_phase = 1;
  for (;;) {
    while (scan != p) /* scan: records out at once */
      rtp_rf_scan(g, scan++, &bulk_before);
    if (r->c == scan)
      break;
    /* the oldest frame not handed out yet */
    const uint32_t s = r->c & (r->n - 1);
    if (!(g->rf_done[s] & 1)) {
      const uint8_t *d = r->desc + (size_t)s * RING_DESC_B; /* invalidated by the scan; the core does not rewrite it before cons */
      ring_frame_t fr;
      fr.len = ld16(d), fr.flags = ld16(d + 2), fr.seq = ld32(d + 4), fr.t_pl = ld64(d + 8);
      fr.frame = r->slots + (size_t)s * RING_SLOT_B, fr.gap = (g->rf_done[s] >> 1) & 1, fr.lost = 0;
      if (fr.len && fr.len <= RING_MAX_LEN)
        rtp_frame(g, &fr);
    }
    r->c++, r->frames++, k++;
    if (r->c - r->c_pub >= r->k_pub) { /* only past returned handlers */
      RING_WR(r->cons, r->c);
      r->c_pub = r->c;
    }
    if (scan - c0 < RTP_RF_PEEK) { /* newly landed frames: their records before the next bulk frame */
      const uint32_t p2 = RING_RD(r->prod);
      if (p2 != p) {
        RING_DMB_LD();
        p = p2;
        g->t_pass = now_ns(); /* after the prod read: every frame it shows landed before */
      }
    }
  }
  if (r->c != r->c_pub) {
    RING_WR(r->cons, r->c);
    r->c_pub = r->c;
  }
  g->rf_phase = 0;
  atomic_fetch_add_explicit(&g->rf_passes, 1, memory_order_relaxed);
  return k;
}

/* drain ring A until prod stops moving (at most 4 passes); returns the frames handed out */
static unsigned rtp_drain(rtp_t *g)
{
  unsigned k = 0;
  g->t_drain = now_ns();
  g->clk_src = g->any_stream = false;
  g->first_in_drain = 1; /* the wake lag is taken at the drain's first frame */
  for (int pass = 0; pass < 4; pass++) {
    const uint32_t used = RING_RD(g->rx.prod) - g->rx.c;
    if ((uint64_t)used > atomic_load(&g->hwm))
      atomic_store(&g->hwm, used);
    g->t_pass = pass ? now_ns() : g->t_drain;
    const unsigned n = g->recfirst ? rtp_rx_drain_rf(g) : ring_rx_drain(&g->rx, rtp_frame, g, 0);
    k += n;
    if (!n)
      break;
  }
  if (k) {
    (void)RING_RD(g->rx.cons); /* the last cons write has reached the core before the IRQ line is re-enabled */
    atomic_fetch_add(&g->drains, 1);
    if (k > atomic_load(&g->drain_max))
      atomic_store(&g->drain_max, k);
    /* the clock model's sample is rx_head NOW (after the last pass) against the host clock NOW, as the UDP thread does
      (tnow after recvmmsg: every packet of the batch arrived before it). It was t_drain = the drain's START:
      frames landing during passes 2-4 advanced rx_head while the host time stayed at the start, so clk_off came
      out too large by up to the drain's length (0.5 ms at IQ rate, several ms with a backlog), held 50-100 ms by
      the two-block max: board_now() / ew_board_at() ran AHEAD, every EARLY tick wait hit D_tick = T before the
      tick was in -> tick_lost each slot -> the glue's EARLY watchdog right after the RE-only state began */
    const uint64_t t_end = now_ns();
    if (g->any_stream && g->r)
      rx_stream_batch_end(g->r, t_end, g->clk_src);
    const uint64_t dt = t_end - g->t_drain;
    atomic_fetch_add(&g->drain_ns, dt);
    if (dt > atomic_load(&g->dt_max_ns))
      atomic_store(&g->dt_max_ns, dt);
  }
  return k;
}

static void *rtp_rx_thread(void *arg)
{
  rtp_t *g = arg;
  set_rt("rfsoc_rx", g->rx_core, g->r ? g->r->rt_prio : 80);
  atomic_store(&g->rx_tid, (int)syscall(SYS_gettid)); /* the isolation sweep never touches this thread */
  int tmo = 0, first = 1;
  while (atomic_load(&g->run)) {
    const unsigned k = rtp_drain(g);
    if (tmo && k)
      atomic_fetch_add(&g->tmo_data, 1); /* a 10-ms timeout found frames: a missed IRQ (expected 0) */
    if (!tmo && !k && !first)
      atomic_fetch_add(&g->spurious, 1); /* an IRQ with nothing to drain (a stale line before the cons write landed) */
    first = 0;
    rtp_irq_enable();
    struct pollfd pf = {.fd = g->uio_fd, .events = POLLIN};
    const int pr = poll(&pf, 1, 10);
    tmo = pr <= 0;
    if (pr > 0) {
      uint32_t cnt;
      if (read(g->uio_fd, &cnt, sizeof cnt) == (ssize_t)sizeof cnt)
        atomic_fetch_add(&g->irq_reads, 1);
      else { /* not a UIO node (or it went away): never spin on it - fall back to the 1-ms poll, counted */
        atomic_fetch_add(&g->uio_err, 1);
        usleep(1000);
      }
    } else
      atomic_fetch_add(&g->irq_tmo, 1);
  }
  return NULL;
}

/* 1 = every other thread whose mask holds rx_core and another CPU loses rx_core; 2 = only threads that are not
  SCHED_FIFO / RR at >= RFSOC_UE_RING_ISOLATE_PRIO (default 90; OAI's slot / actor threads at 97 stay, the OTHER /
  low-priority ones - PDCP / TUN / timers / RRC / NAS / log writers - move). Threads pinned to rx_core alone are
  left as they are (counted "kept"). A non-RT helper ("rfsoc_iso", never on rx_core) sweeps /proc/self/task every
  second for the first 60 s, then every 5 s, so threads OAI creates later are caught too (they inherit their
  creator's mask). */
static int rtp_iso_sweep(rtp_t *g)
{
  DIR *dp = opendir("/proc/self/task");
  if (!dp) {
    atomic_fetch_add(&g->iso_err, 1);
    return 0;
  }
  const int me = (int)syscall(SYS_gettid), rx = atomic_load(&g->rx_tid);
  int kept = 0, moved = 0;
  struct dirent *de;
  while ((de = readdir(dp))) {
    const int tid = atoi(de->d_name);
    if (tid <= 0 || tid == me || tid == rx)
      continue;
    cpu_set_t m;
    CPU_ZERO(&m);
    if (sched_getaffinity(tid, sizeof m, &m) || !CPU_ISSET(g->rx_core, &m))
      continue; /* gone, or not on rx_core */
    if (CPU_COUNT(&m) == 1) {
      kept++;
      continue;
    }
    if (g->iso == 2) {
      const int pol = sched_getscheduler(tid);
      struct sched_param sp = {0};
      if ((pol == SCHED_FIFO || pol == SCHED_RR) && !sched_getparam(tid, &sp) && sp.sched_priority >= g->iso_prio)
        continue;
    }
    CPU_CLR(g->rx_core, &m);
    if (sched_setaffinity(tid, sizeof m, &m)) {
      atomic_fetch_add(&g->iso_err, 1);
      continue;
    }
    moved++;
    if (atomic_fetch_add(&g->iso_moved, 1) < 64) {
      char pth[64], comm[32] = "?";
      snprintf(pth, sizeof pth, "/proc/self/task/%d/comm", tid);
      FILE *fp = fopen(pth, "r");
      if (fp) {
        if (fgets(comm, sizeof comm, fp))
          comm[strcspn(comm, "\n")] = 0;
        fclose(fp);
      }
      plog("ring: isolate %d: thread %d (%s) moved off CPU %d\n", g->iso, tid, comm, g->rx_core);
    }
  }
  closedir(dp);
  atomic_store(&g->iso_kept, (uint64_t)kept);
  atomic_fetch_add(&g->iso_sweeps, 1);
  return moved;
}
static void *rtp_iso_thread(void *arg)
{
  rtp_t *g = arg;
  prctl(PR_SET_NAME, "rfsoc_iso");
  cpu_set_t m;
  CPU_ZERO(&m);
  if (!sched_getaffinity(0, sizeof m, &m)) {
    CPU_CLR(g->rx_core, &m);
    if (CPU_COUNT(&m))
      sched_setaffinity(0, sizeof m, &m);
  }
  for (int i = 0; i < 200 && !atomic_load(&g->rx_tid) && atomic_load(&g->run); i++)
    usleep(1000);
  const uint64_t t0 = now_ns();
  while (atomic_load(&g->run)) {
    rtp_iso_sweep(g);
    const int period_ms = now_ns() - t0 < 60000000000ull ? 1000 : 5000;
    for (int k = 0; k < period_ms / 50 && atomic_load(&g->run); k++)
      usleep(50000);
  }
  return NULL;
}

/* ------------------------------------------------------------------ A53 -> board: producers */
static void rtp_q_orphan(void *v)
{
  const int i = (int)(intptr_t)v - 1;
  if (i >= 0 && i < RTP_MAXQ)
    atomic_store(&g_rtp.q[i].state, 2);
}

static __thread int t_rtp_q = -1;
static rtp_q_t *rtp_myq(int *shared)
{
  rtp_t *g = &g_rtp;
  *shared = 0;
  if (t_rtp_q >= 0)
    return &g->q[t_rtp_q];
  const int n = atomic_load(&g->nq);
  for (int i = 0; i < n; i++) { /* a free (recycled) queue first */
    int z = 0;
    if (atomic_load(&g->q[i].buf) && atomic_compare_exchange_strong(&g->q[i].state, &z, 1)) {
      t_rtp_q = i;
      pthread_setspecific(g->key, (void *)(intptr_t)(i + 1));
      return &g->q[i];
    }
  }
  const int i = atomic_fetch_add(&g->nq, 1);
  if (i >= RTP_MAXQ) {
    atomic_store(&g->nq, RTP_MAXQ);
    *shared = 1;
    return &g->q[RTP_MAXQ];
  }
  uint8_t *b = malloc(RTP_QBYTES);
  memset(b, 0, RTP_QBYTES); /* touched now (mlockall: no first-touch fault later) */
  atomic_store(&g->q[i].state, 1);
  atomic_store(&g->q[i].buf, b);
  t_rtp_q = i;
  pthread_setspecific(g->key, (void *)(intptr_t)(i + 1));
  atomic_fetch_add(&g->q_regs, 1);
  return &g->q[i];
}

static int rtp_cls_of(const uint8_t *uq, unsigned len)
{
  const unsigned t = len > 3 ? uq[3] : 0;
  if ((t >= 0x05 && t <= 0x0F) || t == 0x1E) /* REG_WRITE ids, UL_STAGE: the config class */
    return RING_TXC_CFG;
  if (t == UQ1_T_TX_IQ && len == UQ1_HDR_LEN) /* TX_IQ without samples = keep-alive */
    return RING_TXC_KA;
  return RING_TXC_JOB;
}

static inline uint32_t rtp_need(uint32_t len) { return RTP_IH + ((len + 7u) & ~7u); }

/* do k frames of these lengths fit into q behind tail t (head h)? -> the tail after them, or 0 + *ok 0 */
static int rtp_q_fits(const rtp_q_t *q, uint32_t t, uint32_t h, const uint32_t *len, int k)
{
  for (int i = 0; i < k; i++) {
    const uint32_t need = rtp_need(len[i]), rem = RTP_QBYTES - t % RTP_QBYTES;
    if (rem < need)
      t += rem;
    t += need;
  }
  return t - h <= RTP_QBYTES;
}

/* ring room for k frames (reserve) - 1 = reserved */
static int rtp_ring_room(rtp_t *g, uint32_t k)
{
  const uint32_t n = g->tx.n;
  uint32_t r0 = atomic_load(&g->resv);
  for (;;) {
    uint32_t c = atomic_load(&g->cons_seen);
    if (r0 + k - c > n) {
      const uint32_t c2 = RING_RD(g->tx.cons);
      uint32_t o = atomic_load(&g->cons_seen);
      while ((int32_t)(c2 - o) > 0 && !atomic_compare_exchange_weak(&g->cons_seen, &o, c2))
        ;
      c = c2;
      r0 = atomic_load(&g->resv);
      if (r0 + k - c > n)
        return 0;
    }
    if (atomic_compare_exchange_weak(&g->resv, &r0, r0 + k))
      return 1;
  }
}

/* the frames (UDP payloads, each gathered from iovecs) of one call -> the caller's queue; all or none */
static int rtp_push(struct iovec *const *iovs, const int *niov, const uint32_t *len, int k, int cls)
{
  rtp_t *g = &g_rtp;
  if (!atomic_load(&g->tx_run)) {
    atomic_fetch_add(&g->tx_off, 1);
    return -1;
  }
  for (int i = 0; i < k; i++)
    if (len[i] + 42u > RING_MAX_LEN || len[i] < UQ1_HDR_LEN) {
      atomic_fetch_add(&g->tx_bad, 1);
      return -3;
    }
  int shared;
  rtp_q_t *q = rtp_myq(&shared);
  if (shared) {
    pthread_mutex_lock(&g->shared_mtx);
    atomic_fetch_add(&g->tx_shared, 1);
  }
  atomic_fetch_add(&g->tx_calls, 1);
  int rc = 0, waited = 0;
  uint64_t t0 = 0;
  for (;;) {
    const uint32_t t = atomic_load_explicit(&q->tail, memory_order_relaxed), h = atomic_load_explicit(&q->head, memory_order_acquire);
    const int qok = rtp_q_fits(q, t, h, len, k);
    if (qok && rtp_ring_room(g, (uint32_t)k))
      break;
    if (cls != RING_TXC_CFG) {
      atomic_fetch_add(cls == RING_TXC_KA ? &g->tx_full_ka : &g->tx_full_job, 1);
      if (!qok)
        atomic_fetch_add(&g->tx_qfull, 1);
      rc = -1;
      goto out;
    }
    if (!waited) {
      waited = 1;
      t0 = now_ns();
      atomic_fetch_add(&g->tx_full_wait, 1);
    } else if (now_ns() - t0 > RTP_CFG_WAIT_NS) {
      atomic_fetch_add(&g->tx_full_err, 1);
      if (!qok)
        atomic_fetch_add(&g->tx_qfull, 1);
      rc = -2;
      goto out;
    }
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__)
    __builtin_ia32_pause();
#endif
  }
  {
    const uint64_t tk = atomic_fetch_add(&g->ticket, (uint64_t)k), tp = now_ns();
    uint32_t t = atomic_load_explicit(&q->tail, memory_order_relaxed);
    uint8_t *b = atomic_load(&q->buf);
    for (int i = 0; i < k; i++) {
      const uint32_t need = rtp_need(len[i]), rem = RTP_QBYTES - t % RTP_QBYTES;
      if (rem < need) {
        if (rem >= RTP_IH) {
          rtp_ih_t w = {.len = RTP_WRAP};
          memcpy(b + t % RTP_QBYTES, &w, sizeof w);
        }
        t += rem;
      }
      rtp_ih_t ih = {.ticket = tk + (uint64_t)i, .t_push = tp, .len = len[i], .cls = (uint16_t)cls};
      uint8_t *d = b + t % RTP_QBYTES;
      memcpy(d, &ih, sizeof ih);
      d += RTP_IH;
      for (int v = 0; v < niov[i]; v++) {
        memcpy(d, iovs[i][v].iov_base, iovs[i][v].iov_len);
        d += iovs[i][v].iov_len;
      }
      t += need;
    }
    const uint32_t used = t - atomic_load_explicit(&q->head, memory_order_relaxed);
    if (used > atomic_load_explicit(&q->max_used, memory_order_relaxed))
      atomic_store_explicit(&q->max_used, used, memory_order_relaxed);
    atomic_store_explicit(&q->tail, t, memory_order_release);
    rc = k;
  }
out:
  if (shared)
    pthread_mutex_unlock(&g->shared_mtx);
  if (rc > 0)
    sem_post(&g->sem);
  return rc;
}

static int rtp_send1(const void *udp, unsigned len)
{
  struct iovec v = {.iov_base = (void *)udp, .iov_len = len};
  struct iovec *pv = &v;
  const int one = 1;
  const uint32_t l = len;
  return rtp_push(&pv, &one, &l, 1, rtp_cls_of(udp, len)) == 1 ? 0 : -1;
}

static int rtp_sendmmsg(struct mmsghdr *m, int n)
{
  if (n <= 0)
    return 0;
  if (n > 16)
    return -1;
  struct iovec *iv[16];
  int ni[16];
  uint32_t len[16];
  for (int i = 0; i < n; i++) {
    iv[i] = m[i].msg_hdr.msg_iov;
    ni[i] = (int)m[i].msg_hdr.msg_iovlen;
    len[i] = 0;
    for (int v = 0; v < ni[i]; v++)
      len[i] += (uint32_t)iv[i][v].iov_len;
  }
  uint8_t h4[4] = {0};
  { /* the class from the first message's UQ1 type (its first iovec holds the header) */
    const struct iovec *v0 = &iv[0][0];
    memcpy(h4, v0->iov_base, v0->iov_len < 4 ? v0->iov_len : 4);
  }
  const int cls = h4[3] == UQ1_T_TX_IQ && len[0] == UQ1_HDR_LEN ? RING_TXC_KA
                  : ((h4[3] >= 0x05 && h4[3] <= 0x0F) || h4[3] == 0x1E) ? RING_TXC_CFG : RING_TXC_JOB;
  const int rc = rtp_push(iv, ni, len, n, cls);
  if (rc == n)
    for (int i = 0; i < n; i++)
      m[i].msg_len = len[i];
  return rc;
}

/* ------------------------------------------------------------------ A53 -> board: the sender thread */
/* the queue whose head item has the smallest ticket; scans until two scans agree (call order across producers) */
static int rtp_scan(rtp_t *g, uint64_t *tk)
{
  int best = -1;
  uint64_t bt = UINT64_MAX;
  const int n = atomic_load(&g->nq);
  for (int i = 0; i <= RTP_MAXQ; i++) {
    if (i == n && i < RTP_MAXQ)
      i = RTP_MAXQ; /* jump to the shared queue */
    rtp_q_t *q = &g->q[i];
    uint8_t *b = atomic_load(&q->buf);
    if (!b)
      continue;
    uint32_t h = atomic_load_explicit(&q->head, memory_order_relaxed);
    const uint32_t t = atomic_load_explicit(&q->tail, memory_order_acquire);
    while (h != t) { /* skip a wrap marker */
      const uint32_t rem = RTP_QBYTES - h % RTP_QBYTES;
      rtp_ih_t ih;
      if (rem < RTP_IH) {
        h += rem;
        continue;
      }
      memcpy(&ih, b + h % RTP_QBYTES, sizeof ih);
      if (ih.len == RTP_WRAP) {
        h += rem;
        continue;
      }
      if (ih.ticket < bt)
        bt = ih.ticket, best = i;
      break;
    }
    if (h != atomic_load_explicit(&q->head, memory_order_relaxed))
      atomic_store_explicit(&q->head, h, memory_order_release); /* consumed wrap markers */
  }
  *tk = bt;
  return best;
}

static int rtp_pick(rtp_t *g)
{
  uint64_t t1, t2;
  int b = rtp_scan(g, &t1);
  while (b >= 0) {
    const int b2 = rtp_scan(g, &t2);
    if (b2 == b && t2 == t1)
      break;
    b = b2, t1 = t2;
  }
  return b;
}

static void rtp_recycle(rtp_t *g)
{
  const int n = atomic_load(&g->nq);
  for (int i = 0; i < n && i < RTP_MAXQ; i++) {
    rtp_q_t *q = &g->q[i];
    int two = 2;
    if (atomic_load(&q->state) == 2 && atomic_load(&q->head) == atomic_load(&q->tail) &&
        atomic_compare_exchange_strong(&q->state, &two, 0))
      atomic_fetch_add(&g->q_recycled, 1);
  }
}

static void *rtp_tx_thread(void *arg)
{
  rtp_t *g = arg;
  set_rt("rfsoc_rtx", g->tx_core, g->r ? (g->r->rt_prio > 1 ? g->r->rt_prio - 1 : 0) : 79);
  for (;;) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += 10000000;
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    sem_timedwait(&g->sem, &ts);
    int b;
    while ((b = rtp_pick(g)) >= 0) {
      rtp_q_t *q = &g->q[b];
      uint8_t *qb = atomic_load(&q->buf);
      const uint32_t h = atomic_load_explicit(&q->head, memory_order_relaxed);
      rtp_ih_t ih;
      memcpy(&ih, qb + h % RTP_QBYTES, sizeof ih);
      if (rtp_test_tx_delay_ns) {
        const uint64_t te = now_ns() + (uint64_t)rtp_test_tx_delay_ns;
        while (now_ns() < te)
          ;
      }
      const int rc = ring_tx_send(&g->tx, qb + h % RTP_QBYTES + RTP_IH, ih.len, ih.cls, ih.t_push);
      atomic_store_explicit(&q->head, h + rtp_need(ih.len), memory_order_release);
      if (rc == 0) {
        atomic_fetch_add(&g->tx_frames, 1);
        const uint64_t lat = now_ns() - ih.t_push;
        int lb = 0;
        for (uint64_t v = lat / 250; v && lb < 23; v >>= 1)
          lb++;
        atomic_fetch_add(&g->tx_lat_h[lb], 1);
        if (lat > atomic_load(&g->tx_lat_max_ns))
          atomic_store(&g->tx_lat_max_ns, lat);
        if (lat > 50000)
          atomic_fetch_add(&g->tx_lat_over50, 1);
      } else
        atomic_fetch_add(&g->tx_unexp, 1); /* the reservation makes this unreachable */
    }
    rtp_recycle(g);
    if (!atomic_load(&g->tx_run))
      break;
  }
  return NULL;
}

/* ------------------------------------------------------------------ open / close */
static int rtp_regoff(const char *js, const char *je, const char *core, const char *name, unsigned def, unsigned *out)
{
  const char *rs, *re, *cs, *ce;
  long long v;
  if (!rtp_jobj(js, je, "regs", &rs, &re) && !rtp_jobj(rs, re, core, &cs, &ce) && !rtp_jint(cs, ce, name, &v)) {
    if ((unsigned)v != def)
      plog("ring: %s.%s at %#llx in the hand-over file, %#x compiled in: using the file's\n", core, name, v, def);
    *out = (unsigned)v;
    return 0;
  }
  *out = def;
  return -1;
}

static const char *const rtp_w_names[] = {"prod_a", "frames_a", "drop_full_a", "drop_len", "drop_off", "irqs_a", "wd_cnt",
                                          "fifo_hwm", "state", "cons_a"};
static const unsigned rtp_w_def[] = {0x98, 0xB8, 0xD8, 0xF8, 0x108, 0x118, 0x138, 0x148, 0x158, 0x50};
static const char *const rtp_r_names[] = {"prod_a", "cons_a", "frames_a", "bad_len_a", "seq_gap_a", "state"};
static const unsigned rtp_r_def[] = {0x50, 0x68, 0x88, 0xA8, 0xC8, 0xE8};
#define RTP_NW 10
#define RTP_NR 6

static int rtp_start(rfsoc_t *r)
{
  rtp_t *g = &g_rtp;
  pthread_mutex_lock(&g_rtp_mtx);
  if (g->started) {
    if (r && !g->r) { /* the device came after the fab transport: the stream handler is live from now on */
      g->host_port = (uint16_t)r->host_port, g->cap_port = (uint16_t)r->cap_port;
      __atomic_store_n(&g->r, r, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&g_rtp_mtx);
    return 0;
  }
  const char *e;
  const char *jp = (e = getenv("RFSOC_UE_RING_JSON")) ? e : "/dev/shm/ue_ring.json";
  const char *memp = (e = getenv("RFSOC_UE_RING_MEM")) ? e : "/dev/mem";
  const char *regp = (e = getenv("RFSOC_UE_RING_REGS")) ? e : "/dev/mem";
  const char *uiop = (e = getenv("RFSOC_UE_RING_UIO")) ? e : "/dev/uio4";
  g->kpub = (e = getenv("RFSOC_UE_RING_KPUB")) ? atoi(e) : 8;
  if (g->kpub < 1)
    g->kpub = 1;
  g->bounce = (e = getenv("RFSOC_UE_RING_BOUNCE")) ? atoi(e) : 0;
  g->rx_core = (e = getenv("RFSOC_UE_RING_CORE")) ? atoi(e) : r ? r->rx_core : -1;
  g->tx_core = (e = getenv("RFSOC_UE_RING_TX_CORE")) ? atoi(e) : r ? r->tx_core : -1;
  /* knobs */
  g->recfirst = (e = getenv("RFSOC_UE_RING_RECFIRST")) ? atoi(e) : 0;
  g->iso = (e = getenv("RFSOC_UE_RING_ISOLATE")) ? atoi(e) : 0;
  g->iso_prio = (e = getenv("RFSOC_UE_RING_ISOLATE_PRIO")) ? atoi(e) : 90;
  g->rec_tfab = (e = getenv("RFSOC_UE_RING_REC_TFAB")) ? atoi(e) : 0;
  g->rec_tfab_allow_ns = 1000ll * ((e = getenv("RFSOC_UE_RING_REC_TFAB_US")) ? atoi(e) : 100);
  g->irq_cpu = (e = getenv("RFSOC_UE_RING_IRQ_CPU")) && *e ? atoi(e) : -1;
  g->irq_num = (e = getenv("RFSOC_UE_RING_IRQ_NUM")) && *e ? atoi(e) : -1;
  g->irq_set = 0;
  g->r = r;
  g->host_port = r ? (uint16_t)r->host_port : UQ1_HOST_PORT;
  g->cap_port = r ? (uint16_t)r->cap_port : UQ1_CAP_PORT;
  g->rec_port = P2_REC_PORT;
  g->uio_fd = -1;
  /* the hand-over file */
  char js[16384];
  FILE *fp = fopen(jp, "r");
  if (!fp) {
    plog("ring: no hand-over file %s (%s): is ue_radiod running?\n", jp, strerror(errno));
    goto fail;
  }
  const size_t jn = fread(js, 1, sizeof js - 1, fp);
  fclose(fp);
  js[jn] = 0;
  const char *je = js + jn, *ps, *pe, *bs, *be;
  long long nb, ns, sb, db, gen = -1, w_slots, w_desc, r_slots, r_desc, bw, br;
  if (rtp_jint(js, je, "n_log2_b2s", &nb) || rtp_jint(js, je, "n_log2_s2b", &ns) || rtp_jint(js, je, "slot_b", &sb) ||
      rtp_jint(js, je, "desc_b", &db) || rtp_jobj(js, je, "phys", &ps, &pe) || rtp_jint(ps, pe, "w_slots", &w_slots) ||
      rtp_jint(ps, pe, "w_desc", &w_desc) || rtp_jint(ps, pe, "r_slots", &r_slots) || rtp_jint(ps, pe, "r_desc", &r_desc) ||
      rtp_jobj(js, je, "bases", &bs, &be) || rtp_jint(bs, be, "ue_ringw", &bw) || rtp_jint(bs, be, "ue_ringr", &br)) {
    plog("ring: hand-over file %s incomplete\n", jp);
    goto fail;
  }
  rtp_jint(js, je, "gen", &gen);
  if (sb != RING_SLOT_B || db != RING_DESC_B || nb < 4 || nb > 16 || ns < 4 || ns > 16) {
    plog("ring: hand-over file layout slot_b %lld desc_b %lld n_log2 %lld / %lld not this plugin's\n", sb, db, nb, ns);
    goto fail;
  }
  g->nb = 1u << nb, g->ns = 1u << ns, g->gen = (uint32_t)gen;
  { /* the t_pl clock (ring_tcnt = ue_ringw's ap_clk): ring_hz, else tick_us ticks per us, else 100 MHz */
    long long hz = 0, tu = 0;
    if (!rtp_jint(js, je, "ring_hz", &hz) && hz > 1000000)
      g->tpl_ns_per_tick = 1e9 / (double)hz;
    else if (!rtp_jint(js, je, "tick_us", &tu) && tu > 0)
      g->tpl_ns_per_tick = 1e3 / (double)tu;
    else
      g->tpl_ns_per_tick = 10.0;
  }
  if (g->recfirst && !(g->rf_done = calloc(g->nb, 1))) {
    plog("ring: RECFIRST: no memory\n");
    goto fail;
  }
  for (int i = 0; i < RTP_NW; i++)
    rtp_regoff(js, je, "ue_ringw", rtp_w_names[i], rtp_w_def[i], &g->o_w[i]);
  for (int i = 0; i < RTP_NR; i++)
    rtp_regoff(js, je, "ue_ringr", rtp_r_names[i], rtp_r_def[i], &g->o_r[i]);
  g->o_w_prod = g->o_w[0], g->o_w_cons = g->o_w[9], g->o_r_prod = g->o_r[0], g->o_r_cons = g->o_r[1];
  /* the wire header of A53 -> board frames: dst = the board (ue_rxp checks MAC / IP / port), src = the old host values */
  uint8_t bmac[6] = {0x02, 0x0a, 0x35, 0x00, 0x00, 0x30}, hmac[6] = {0xe8, 0xeb, 0xd3, 0x6a, 0x92, 0x1a};
  char sbuf[64], bip_s[64] = "", hip_s[64] = "";
  long long bport = r ? r->board_port : UQ1_BOARD_PORT, hport = g->host_port;
  const char *ws, *we;
  const int have_wire = !rtp_jobj(js, je, "wire", &ws, &we);
  if (have_wire) {
    if (!rtp_jstr(ws, we, "board_mac", sbuf, sizeof sbuf))
      rtp_parse_mac(sbuf, bmac);
    if (!rtp_jstr(ws, we, "host_mac", sbuf, sizeof sbuf))
      rtp_parse_mac(sbuf, hmac);
    rtp_jstr(ws, we, "board_ip", bip_s, sizeof bip_s);
    rtp_jstr(ws, we, "host_ip", hip_s, sizeof hip_s);
    rtp_jint(ws, we, "board_port", &bport);
    rtp_jint(ws, we, "host_port", &hport);
  }
  if ((e = getenv("RFSOC_UE_RING_BOARD_MAC")) && rtp_parse_mac(e, bmac))
    plog("ring: RFSOC_UE_RING_BOARD_MAC '%s' not a MAC\n", e);
  if (!bip_s[0])
    snprintf(bip_s, sizeof bip_s, "%s", r ? r->data_ip : "192.168.10.130");
  if (!hip_s[0])
    snprintf(hip_s, sizeof hip_s, "192.168.10.1");
  struct in_addr ba, ha;
  if (inet_pton(AF_INET, bip_s, &ba) != 1 || inet_pton(AF_INET, hip_s, &ha) != 1) {
    plog("ring: board / host IP '%s' / '%s' not IPv4\n", bip_s, hip_s);
    goto fail;
  }
  ring_hdr_template(g->hdr, bmac, hmac, ntohl(ba.s_addr), ntohl(ha.s_addr), (uint16_t)bport, (uint16_t)hport);
  /* map */
  const size_t lws = (size_t)g->nb * RING_SLOT_B, lwd = (size_t)g->nb * RING_DESC_B, lrs = (size_t)g->ns * RING_SLOT_B,
               lrd = (size_t)g->ns * RING_DESC_B;
  void *b0, *b1, *b2, *b3;
  size_t m0, m1, m2, m3;
  g->w_slots = rtp_map(memp, 0, (uint64_t)w_slots, lws, &b0, &m0);
  g->w_desc = rtp_map(memp, 0, (uint64_t)w_desc, lwd, &b1, &m1);
  g->r_slots = rtp_map(memp, 0, (uint64_t)r_slots, lrs, &b2, &m2);
  g->r_desc = rtp_map(memp, 0, (uint64_t)r_desc, lrd, &b3, &m3);
  void *rb0, *rb1;
  size_t rm0, rm1;
  g->regw = rtp_map(regp, 1, (uint64_t)bw, 0x10000, &rb0, &rm0);
  g->regr = rtp_map(regp, 1, (uint64_t)br, 0x10000, &rb1, &rm1);
  if (!g->w_slots || !g->w_desc || !g->r_slots || !g->r_desc || !g->regw || !g->regr)
    goto fail; /* (a failed start leaves the mappings; the process is about to fail anyway) */
  g->mw = b0, g->lw = m0, g->mr = b2, g->lr = m2, g->mrw = rb0, g->lrw = rm0, g->mrr = rb1, g->lrr = rm1;
  (void)b1, (void)b3, (void)m1, (void)m3;
  g->uio_fd = rtp_uio_open(uiop);
  if (g->uio_fd < 0) {
    plog("ring: IRQ node %s: %s\n", uiop, strerror(errno));
    goto fail;
  }
  if (g->irq_cpu >= 0) { /* the fabric IRQ beside the ring thread (rfsoc_ue_irqaff.h) */
    const char *root = (e = getenv("RFSOC_UE_RING_IRQ_ROOT")) ? e : "";
    const int irq = g->irq_num >= 0 ? g->irq_num : irqaff_find(root, uiop);
    char want[16];
    snprintf(want, sizeof want, "%d", g->irq_cpu);
    if (irq < 0)
      plog("ring: RFSOC_UE_RING_IRQ_CPU=%d: the IRQ of %s not found in /proc/interrupts (set RFSOC_UE_RING_IRQ_NUM): unchanged\n",
           g->irq_cpu, uiop);
    else if (irqaff_get(root, irq, g->irq_old, sizeof g->irq_old))
      plog("ring: RFSOC_UE_RING_IRQ_CPU=%d: IRQ %d affinity unreadable: unchanged\n", g->irq_cpu, irq);
    else if (irqaff_set(root, irq, want))
      plog("ring: RFSOC_UE_RING_IRQ_CPU=%d: IRQ %d affinity write / read-back failed (root?): stays %s\n", g->irq_cpu, irq, g->irq_old);
    else {
      g->irq_num = irq;
      g->irq_set = 1;
      plog("ring: fabric IRQ %d (%s) affinity %s -> %s (the ring thread's wake no longer depends on CPU %s)\n", irq, uiop,
           g->irq_old, want, g->irq_old);
    }
  }
  /* board -> A53: start at prod (what an earlier session left is not ours: a fresh socket would not have it either) */
  volatile uint32_t *wp = g->regw + g->o_w_prod / 4, *wc = g->regw + g->o_w_cons / 4;
  ring_rx_init(&g->rx, g->w_slots, g->w_desc, g->nb, wp, wc, (unsigned)g->kpub);
  const uint32_t p0 = RING_RD(wp);
  atomic_store(&g->skipped_open, (uint64_t)(uint32_t)(p0 - g->rx.c));
  if (p0 != g->rx.c) {
    g->rx.c = g->rx.c_pub = p0;
    RING_WR(wc, p0);
  }
  ring_tb_init(&g->tb, NULL, NULL);
  g->tb.count_only = 1;
  /* A53 -> board: continue the core's index and sequence */
  volatile uint32_t *rp = g->regr + g->o_r_prod / 4, *rc = g->regr + g->o_r_cons / 4;
  ring_tx_init(&g->tx, g->r_slots, g->r_desc, g->ns, rp, rc, g->hdr);
  if (g->tx.p) { /* the core expects the previous writer's seq + 1 (ue_ringr seq_gap_a otherwise) */
    const uint8_t *d = g->r_desc + (size_t)((g->tx.p - 1) & (g->ns - 1)) * RING_DESC_B;
    RING_INVAL(d, RING_DESC_B);
    g->tx.seq = ld32(d + 4) + 1;
  }
  atomic_store(&g->resv, g->tx.p);
  atomic_store(&g->cons_seen, g->tx.c_cache);
  pthread_mutex_init(&g->shared_mtx, NULL);
  pthread_key_create(&g->key, rtp_q_orphan);
  sem_init(&g->sem, 0, 0);
  g->q[RTP_MAXQ].buf = calloc(1, RTP_QBYTES);
  atomic_store(&g->q[RTP_MAXQ].state, 1);
  atomic_store(&g->run, 1);
  atomic_store(&g->tx_run, 1);
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setstacksize(&at, 1 << 20); /* the ring thread runs fab_packet -> the glue's record side + finisher */
  if (pthread_create(&g->rx_thr, &at, rtp_rx_thread, g) || pthread_create(&g->tx_thr, &at, rtp_tx_thread, g)) {
    pthread_attr_destroy(&at);
    plog("ring: cannot start the ring threads\n");
    goto fail;
  }
  pthread_attr_destroy(&at);
  if (g->iso && g->rx_core >= 0) /* the isolation sweep (non-RT, never on rx_core) */
    g->iso_started = !pthread_create(&g->iso_thr, NULL, rtp_iso_thread, g);
  else if (g->iso)
    plog("ring: RFSOC_UE_RING_ISOLATE=%d ignored: the ring thread has no CPU (rx_core / RFSOC_UE_RING_CORE unset)\n", g->iso);
  g->started = g->on = 1;
  pthread_mutex_unlock(&g_rtp_mtx);
  plog("ring: knobs: recfirst %d, isolate %d (prio < %d moves in mode 2), rec_tfab %d (allowance %lld us), t_pl clock "
       "%.3f ns/tick\n", g->recfirst, g->iso_started ? g->iso : 0, g->iso_prio, g->rec_tfab, (long long)(g->rec_tfab_allow_ns / 1000),
       g->tpl_ns_per_tick);
  plog("ring transport: gen %u, board->A53 %u x 8 KiB at %#llx (desc %#llx), A53->board %u x 8 KiB at %#llx (desc %#llx), "
       "regs ue_ringw %#llx ue_ringr %#llx (%s), IRQ %s, kpub %d, skipped at open %u, tx prod %u seq %u, wire %s -> "
       "%02x:%02x:%02x:%02x:%02x:%02x %s:%lld (%s)%s\n",
       g->gen, g->nb, w_slots, w_desc, g->ns, r_slots, r_desc, bw, br, regp, uiop, g->kpub, (unsigned)atomic_load(&g->skipped_open),
       g->tx.p, g->tx.seq, hip_s, bmac[0], bmac[1], bmac[2], bmac[3], bmac[4], bmac[5], bip_s, bport,
       have_wire ? "hand-over file" : "plugin options", g->bounce ? " BOUNCE (test)" : "");
  return 0;
fail:
  pthread_mutex_unlock(&g_rtp_mtx);
  return -1;
}

static void rtp_fab_quiesce(void)
{
  while (atomic_load(&g_rtp.fab_busy))
    sched_yield();
}

static void rtp_end(void)
{
  rtp_t *g = &g_rtp;
  pthread_mutex_lock(&g_rtp_mtx);
  if (!g->started) {
    pthread_mutex_unlock(&g_rtp_mtx);
    return;
  }
  atomic_store(&g->tx_run, 0); /* new sends refused; the sender writes what is queued, then ends */
  sem_post(&g->sem);
  pthread_join(g->tx_thr, NULL);
  atomic_store(&g->run, 0);
  pthread_join(g->rx_thr, NULL);
  if (g->iso_started)
    pthread_join(g->iso_thr, NULL);
  rtp_print("RING_END");
  g->iso_started = 0; /* threads stopped, mappings still valid */
  ring_tb_free(&g->tb);
  free(g->rf_done);
  g->rf_done = NULL;
  g->started = 0;
  pthread_mutex_unlock(&g_rtp_mtx);
  munmap(g->mw, g->lw);
  munmap(g->mr, g->lr);
  munmap(g->mrw, g->lrw);
  munmap(g->mrr, g->lrr);
  /* (the descriptor arrays were mapped separately; their small mappings go with the process) */
  if (g->irq_set) { /* the IRQ's affinity back */
    const char *e = getenv("RFSOC_UE_RING_IRQ_ROOT");
    const int rc = irqaff_set(e ? e : "", g->irq_num, g->irq_old);
    plog("ring: fabric IRQ %d affinity back to %s (%s)\n", g->irq_num, g->irq_old, rc ? "FAILED" : "ok");
    g->irq_set = 0;
  }
  if (g->uio_fd >= 0)
    close(g->uio_fd);
}

static double rtp_lat_pct(rtp_t *g, double p)
{
  uint64_t n = 0, acc = 0;
  for (int i = 0; i < 24; i++)
    n += atomic_load(&g->tx_lat_h[i]);
  if (!n)
    return NAN;
  for (int i = 0; i < 24; i++) {
    acc += atomic_load(&g->tx_lat_h[i]);
    if (acc >= p * n)
      return 0.25 * (double)(1u << i); /* upper bin edge, us */
  }
  return NAN;
}

static void rtp_print(const char *tag)
{
  rtp_t *g = &g_rtp;
  if (!g->on)
    return;
  uint32_t w[RTP_NW] = {0}, rr[RTP_NR] = {0};
  const int live = g->started;
  if (live) {
    for (int i = 0; i < RTP_NW; i++)
      w[i] = RING_RD(g->regw + g->o_w[i] / 4);
    for (int i = 0; i < RTP_NR; i++)
      rr[i] = RING_RD(g->regr + g->o_r[i] / 4);
    if (g->r)
      atomic_store(&g->r->sock_drops, w[2]); /* sock_drops -> drop_full_a */
  }
  int nq = atomic_load(&g->nq);
  uint32_t qmax = 0;
  for (int i = 0; i < nq && i < RTP_MAXQ; i++)
    if (atomic_load(&g->q[i].max_used) > qmax)
      qmax = atomic_load(&g->q[i].max_used);
  plog("%s RING rx frames=%" PRIu64 " stream=%" PRIu64 " rec=%" PRIu64 " cap=%" PRIu64 " other=%" PRIu64 " nofab=%" PRIu64
       " nodev=%" PRIu64 " gaps=%" PRIu64 " drop_before=%" PRIu64 " seq_lost=%" PRIu64 " gap_storms=%" PRIu64 " bad_desc=%" PRIu64
       " ring_tb_partial=%" PRIu64 " tb_rec=%" PRIu64 " tb_done=%" PRIu64 " tb_orphan=%" PRIu64 " tb_overflow=%" PRIu64
       " irq_reads=%" PRIu64 " uio_err=%" PRIu64 " irq_tmo=%" PRIu64 " tmo_with_data=%" PRIu64 " spurious=%" PRIu64 " drains=%" PRIu64
       " drain_max=%" PRIu64 " drain_max_us=%.0f hwm=%" PRIu64 " skipped_open=%" PRIu64 " t_pl_back=%" PRIu64
       " | tx frames=%" PRIu64 " calls=%" PRIu64 " tx_full_job=%" PRIu64 " tx_full_ka=%" PRIu64 " tx_full_wait=%" PRIu64
       " tx_full_err=%" PRIu64 " qfull=%" PRIu64 " unexpected=%" PRIu64 " bad=%" PRIu64 " off=%" PRIu64 " shared=%" PRIu64
       " queues=%d recycled=%" PRIu64 " q_max_B=%u lat_us p50/p99/max<=%.2f/<=%.2f/%.1f over50=%" PRIu64 " prod=%u seq=%u"
       " | ue_ringw prod_a=%u cons_a=%u frames_a=%u drop_full_a=%u drop_len=%u drop_off=%u irqs_a=%u wd_cnt=%u fifo_hwm=%u"
       " state=%#x | ue_ringr prod_a=%u cons_a=%u frames_a=%u bad_len_a=%u seq_gap_a=%u state=%#x\n",
       tag, g->rx.frames, atomic_load(&g->f_stream), atomic_load(&g->f_rec), atomic_load(&g->f_cap), atomic_load(&g->f_other),
       atomic_load(&g->f_nofab), atomic_load(&g->f_nodev), g->rx.gaps, g->rx.drop_before, g->rx.seq_lost,
       atomic_load(&g->gap_storms), g->rx.bad_desc, g->tb.ring_tb_partial, g->tb.tb_rec, g->tb.tb_done, g->tb.tb_orphan,
       g->tb.tb_overflow, atomic_load(&g->irq_reads), atomic_load(&g->uio_err), atomic_load(&g->irq_tmo), atomic_load(&g->tmo_data),
       atomic_load(&g->spurious), atomic_load(&g->drains), atomic_load(&g->drain_max), atomic_load(&g->dt_max_ns) / 1e3,
       atomic_load(&g->hwm), atomic_load(&g->skipped_open), atomic_load(&g->tpl_bad), atomic_load(&g->tx_frames),
       atomic_load(&g->tx_calls), atomic_load(&g->tx_full_job), atomic_load(&g->tx_full_ka), atomic_load(&g->tx_full_wait),
       atomic_load(&g->tx_full_err), atomic_load(&g->tx_qfull), atomic_load(&g->tx_unexp), atomic_load(&g->tx_bad),
       atomic_load(&g->tx_off), atomic_load(&g->tx_shared), nq, atomic_load(&g->q_recycled), qmax, rtp_lat_pct(g, 0.5),
       rtp_lat_pct(g, 0.99), atomic_load(&g->tx_lat_max_ns) / 1e3, atomic_load(&g->tx_lat_over50), g->tx.p, g->tx.seq,
       w[0], w[9], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], rr[0], rr[1], rr[2], rr[3], rr[4], rr[5]);
  /* one more line (the RING line's format is unchanged). us; p = upper edges of 20-us bins; wmax = since the last line.
    rec_lag = record handler start - (t_pl + off); wake = drain start - (t_pl + off) of its first frame
    recq = record handler start - max(drain start, t_pl + off); rec_hdl = the record handler itself (fab_packet -> glue, its mutex
    included); stream_us_per_frame = (all drain time - record handler time) / stream frames */
  const uint64_t nrec = atomic_load(&g->rec_hdl_n), nst = atomic_load(&g->f_stream), dns = atomic_load(&g->drain_ns),
                 rns = atomic_load(&g->rec_hdl_ns);
  plog("%s RINGLAG model=%d off_us=%.1f rec_lag_us=%.0f/%.0f/%.0f/%.0f(n%" PRIu64 ",wmax %.0f) wake_us=%.0f/%.0f/%.0f/%.0f(n%" PRIu64
       ",wmax %.0f) recq_us=%.0f/%.0f/%.0f/%.0f(wmax %.0f) rec_hdl_us=%.1f/%.0f(wmax %.0f,over200 %" PRIu64 ") stream_us_per_frame=%.2f"
       " recfirst=%d rf_ahead=%" PRIu64 " rf_passes=%" PRIu64 " rec_tfab=%d tfab_n=%" PRIu64 " tfab_max_us=%.0f isolate=%d"
       " iso_moved=%" PRIu64 " iso_kept=%" PRIu64 " iso_sweeps=%" PRIu64 " iso_err=%" PRIu64 "\n",
       tag, g->lag_have, g->lag_have ? (double)g->lag_off / 1e3 : 0.0, rtp_lag_pct(g, 0, 0.5), rtp_lag_pct(g, 0, 0.99),
       rtp_lag_pct(g, 0, 0.999), atomic_load(&g->lag_max[0]) / 1e3, atomic_load(&g->lag_n[0]),
       atomic_exchange(&g->lag_wmax[0], 0) / 1e3, rtp_lag_pct(g, 1, 0.5), rtp_lag_pct(g, 1, 0.99), rtp_lag_pct(g, 1, 0.999),
       atomic_load(&g->lag_max[1]) / 1e3, atomic_load(&g->lag_n[1]), atomic_exchange(&g->lag_wmax[1], 0) / 1e3,
       rtp_lag_pct(g, 2, 0.5), rtp_lag_pct(g, 2, 0.99), rtp_lag_pct(g, 2, 0.999), atomic_load(&g->lag_max[2]) / 1e3,
       atomic_exchange(&g->lag_wmax[2], 0) / 1e3, nrec ? (double)rns / nrec / 1e3 : 0.0, atomic_load(&g->rec_hdl_max) / 1e3,
       atomic_exchange(&g->rec_hdl_wmax, 0) / 1e3, atomic_load(&g->rec_hdl_over200),
       nst ? (double)(dns > rns ? dns - rns : 0) / nst / 1e3 : 0.0, g->recfirst, atomic_load(&g->rf_ahead),
       atomic_load(&g->rf_passes), g->rec_tfab, atomic_load(&g->tfab_n), atomic_load(&g->tfab_max_ns) / 1e3,
       g->iso_started ? g->iso : 0, atomic_load(&g->iso_moved), atomic_load(&g->iso_kept), atomic_load(&g->iso_sweeps),
       atomic_load(&g->iso_err));
}
