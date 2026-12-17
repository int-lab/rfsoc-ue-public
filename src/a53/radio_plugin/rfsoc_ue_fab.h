/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_fab.h: Plugin part that carries jobs to the fabric and records from it.
 */
/* rfsoc_ue_fab.h - librfsoc_ue.so 2.0: the host transport ("plugin 2.0"). Included at the END of rfsoc_ue_lib.c, so
 * it sees rfsoc_t, g_r, plog, set_rt, re_reg_write.
 *
 * In plain words:
 *  - NOTHING here runs unless OAI's glue calls ue_fab_tp_open (it does so only with UE_FAB / UE_FAB_SHADOW != 0): no
 *    socket, no thread, no option is even read. With the transport closed, plugin 2.0 is plugin 1.1.
 *  - Jobs (send): a compiled job (lane words + TLAST, ue_fab_jobs.h) becomes UQ1 frames of type 0x12 / 0x14 / 0x16 /
 *    0x18; a UL job is cut into segments of <= 8064 B (never 1 word before a descriptor's end). The frames go out on
 *    the device's data socket under the same lock as plugin 1.1's REG_WRITE frames (re_reg_write), so REG writes and
 *    jobs reach the board in the order they were called. Without a device (tests) the transport has its own socket.
 *  - Records (receive): one socket on the host's record port 50132 with its own thread ("rfsoc_rec"). Each packet is
 *    checked (magic, version, length rule, known type), its per-type sequence number is followed (gaps, duplicates /
 *    reordering counted; TB payload packets have their own count), and records (0x13 / 0x15 / 0x17 / 0x19) are handed
 *    to ue_fab's record side through the callback. SLOT_TICK (0x1A) and STATS (0x1B) stay in the plugin (latest copy
 *    + counters; ue_fab_tp_tick / ue_fab_tp_stats_words).
 *  - REG helpers for the ids (STREAM2, HOSTMASK, TICKLEAD, FAB_EN, FAB_RST, STATS), range-checked.
 *
 * Options (RFSOC_UE_OPTS or --rfsoc_ue.<name>, read at ue_fab_tp_open only):
 *   fab_board   "ip:port" of the board's job port (default: the device's data_ip:board_port, else 192.168.10.130:50131)
 *   fab_bind    local address of the record socket (default: the device's bind_ip, else 0.0.0.0)
 *   the buffers in front hold ~20 kB, so a 27 kB UL job at line rate overflows and ue_rxp drops a segment. With a gap
 *   > 0 the UL frames go out paced: >= gap us after a non-last segment of a multi-segment job, and gap * bytes / 8064
 *   us after any other UL frame (a burst of single-segment jobs is paced too). The waits happen on the plugin's own
 *   sender thread "rfsoc_ultx", never on the caller (OAI's slot thread): fab_send sends a UL job's first frame at
 *   once when nothing is waiting, and hands the rest to the thread. PDSCH / PDCCH / MEAS jobs are sent at once by the
 *   caller, between UL segments (ue_jobdmx keeps per-lane state, so frames of different job types may interleave).
 *   Order kept: UL jobs in call order; a REG_WRITE issued while UL frames wait goes behind them, and later non-UL
 *   jobs go behind that REG ("barrier", counted) so a FAB_RST / FAB_EN never overtakes or is overtaken. 0 = the old
 *   path (one sendmmsg per job, no thread). fab_ul_spin 0 (1: the sender thread busy-waits the gap instead
 *   of clock_nanosleep - one CPU at 100 % while pacing) fab_tx_core -1 (CPU of the sender thread; -1 = inherited)
 *   fab_q_len 32 (queued jobs; full = the job is refused, fab_send -1, counted q_full: OAI then keeps the slot) */
#include "rfsoc_ue_fab_abi.h"
#include <sys/uio.h>
/* rfsoc_ue_early.h (included after this file) */
static void ew_tick_in(const uint32_t w[16], int64_t krx);
static void ew_rec_drx(uint64_t bts, int64_t krx);
static void ew_init(void);

#define FAB_NRS 9
#define FAB_HIST 4000      /* 1-us bins */
#define FAB_BATCH 32
#define FAB_PKT 9216

typedef struct {
  uint32_t next;
  int valid;
  uint64_t pkts, gaps, lost, old;
} fab_seq_t;

typedef struct {
  _Atomic uint64_t n[FAB_HIST + 1];
  _Atomic uint64_t max_ns;
} fab_hist_t;

/* one queued item of the UL sender: a job's frames (built at enqueue) or a REG_WRITE */
typedef struct {
  int kind;                     /* 0 job, 1 REG */
  int ti, nf, k, nbytes;        /* job: type index, frames, next frame to send, job bytes */
  int len[16];                  /* frame lengths (header included), frames back to back in buf */
  uint8_t *buf;
  uint16_t id;                  /* REG */
  uint64_t a0, a1;
  int64_t t_enq;                /* CLOCK_MONOTONIC ns of the fab_send / REG call */
  int fr, sl;                   /* a UL job's slot (the tail report) */
} fab_qi_t;
/* the glue registers a callback that gets, for every UL job, the moment its LAST frame left (CLOCK_MONOTONIC us): the TX
  pacer then knows whether the board could have the whole job in time when its verdict is missing. Called on
  the UL sender thread (q_mtx held) or the P10 caller: must not block (a lock-free store). */
typedef void (*ue_fab_ultail_cb_t)(int frame, int slot, int64_t t_us);
static ue_fab_ultail_cb_t g_ultail_cb;
__attribute__((visibility("default"))) void ue_fab_tp_set_ultail(ue_fab_ultail_cb_t cb) { g_ultail_cb = cb; }
static inline void fab_ul_tail(int frame, int slot, int64_t t_ns)
{
  const ue_fab_ultail_cb_t cb = g_ultail_cb;
  if (cb)
    cb(frame, slot, t_ns / 1000);
}

typedef struct {
  /* options */
  char board[96], bind[96];
  int rec_port, rec_core, rt_prio, rcvbuf, log, rec_spin;
  int ul_gap_us, ul_spin, tx_core, q_len;
  /* UL sender: ring of q_len items under q_mtx; lock order q_mtx -> the send lock */
  pthread_mutex_t q_mtx;
  pthread_cond_t q_cv, q_done;
  fab_qi_t *q;
  uint8_t *qbuf;
  int q_head, q_n, q_nonul;     /* q_nonul: REG + non-UL jobs in the ring (later non-UL jobs queue behind them) */
  pthread_t tx_thr;
  int tx_on;
  _Atomic int tx_run;
  int64_t ul_next_ns, ul_prev_ns; /* earliest send time of the next UL frame; send time of the previous UL frame */
  int ul_prev_full;             /* the previous UL frame was a non-last segment (the next one must wait the full gap) */
  /* send side */
  int own_sock;                 /* -1: the device's tx_sock is used */
  struct sockaddr_in baddr;
  pthread_mutex_t own_mtx;
  uint32_t own_reg_seq, own_wseq;
  uint32_t tx_seq[6];
  uint8_t *fbuf;                /* frames of one job (under the send lock) */
  /* record side */
  int rec_sock;
  pthread_t rec_thr;
  _Atomic int run;
  p2_fab_rx_cb_t rx;
  void *rx_ctx;
  fab_seq_t rs[FAB_NRS];        /* record thread only */
  _Atomic int64_t cur_rx_ns;    /* kernel receive time (CLOCK_MONOTONIC ns) of the packet being delivered */
  _Atomic uint64_t cur_bts;     /* its board stamp (UQ1 header ts; ue_fab_tp_rx_bts) */
  /* latest SLOT_TICK / STATS */
  pthread_mutex_t tk_mtx;
  uint32_t tick[P2_TK_WORDS], stats[P2_ST_WORDS_MAX]; /* 64 or 70 words (stats_nw) */
  int stats_nw;
  int64_t tick_rx_ns, stats_rx_ns;
  /* counters */
  _Atomic uint64_t job_ok[5], job_frames, job_bytes, job_rej, job_send_err, job_seg_moved, reg_sent, reg_rej;
  _Atomic uint64_t rec_pkts, rec_bytes, rec_bad, rec_unknown, rec_loss_flag, rec_cb, rec_tick, rec_stats, rec_trunc,
      rec_seq_gap, rec_seq_lost, rec_seq_old;
  fab_hist_t h_send, h_deliver; /* job send call (us); kernel arrival -> callback return (us) */
  /* UL sender counters */
  _Atomic uint64_t ul_seg_paced, ul_jobs_q, ul_direct, ul_wait_max_ns, ul_gap_min_ns, q_full, q_reg, q_barrier, q_bar_max_ns,
      q_depth_max, q_send_err;
  fab_hist_t h_ulq;             /* UL job: fab_send call -> its last frame sent (us), queued jobs only */
} fab_t;

static fab_t *g_fab;
static pthread_mutex_t g_fab_mtx = PTHREAD_MUTEX_INITIALIZER;

static void fab_hist_add(fab_hist_t *h, int64_t ns)
{
  if (ns < 0)
    ns = 0;
  int64_t us = ns / 1000;
  atomic_fetch_add(&h->n[us < FAB_HIST ? us : FAB_HIST], 1);
  uint64_t m = atomic_load(&h->max_ns);
  while ((uint64_t)ns > m && !atomic_compare_exchange_weak(&h->max_ns, &m, (uint64_t)ns))
    ;
}
/* percentile in us (bin upper edge); -1 when empty */
static double fab_hist_pct(const fab_hist_t *h, double p)
{
  uint64_t tot = 0, acc = 0;
  for (int i = 0; i <= FAB_HIST; i++)
    tot += atomic_load(&h->n[i]);
  if (!tot)
    return -1;
  for (int i = 0; i <= FAB_HIST; i++) {
    acc += atomic_load(&h->n[i]);
    if (acc >= p * tot)
      return i + 1;
  }
  return FAB_HIST;
}

static int64_t fab_mono_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

/* ------------------------------------------------------------------ send side */

/* the send lock and socket: the device's (shared with plugin 1.1's REG_WRITE and TX frames) or our own */
static int fab_dev_live(void)
{
  return g_r && atomic_load(&g_r->started) && g_r->tx_sock > 0;
}
static void fab_lock(fab_t *f, int dev)
{
  pthread_mutex_lock(dev ? &g_r->re.send_mtx : &f->own_mtx);
}
static void fab_unlock(fab_t *f, int dev)
{
  pthread_mutex_unlock(dev ? &g_r->re.send_mtx : &f->own_mtx);
}

static int fab_type_of(int stage, int *ti)
{
  switch (stage) {
    case P2_FAB_PDSCH: *ti = 0; return P2_T_PDSCH_JOB;
    case P2_FAB_PDCCH: *ti = 1; return P2_T_PDCCH_JOB;
    case P2_FAB_UL: *ti = 2; return P2_T_UL_JOB;
    case P2_FAB_MEAS: *ti = 3; return P2_T_MEAS_JOB;
    case P2_FAB_UCI: *ti = 4; return P2_T_UCI_JOB;
    case P2_FAB_STG: *ti = 5; return P2_T_STG;
  }
  return -1;
}

/* the job's byte length and the per-type size rule of ue_jobdmx (ue_u9msg.h); -1 = refused (never sent) */
static int fab_job_bytes(const p2_fab_job_t *j, int type)
{
  const int bpw = j->lane_bits == 32 ? 4 : 8;
  if ((type == P2_T_PDCCH_JOB) != (bpw == 4) || j->w.n <= 0 || j->w.overflow || j->verdict)
    return -1;
  const int n = j->w.n * bpw;
  switch (type) {
    case P2_T_PDSCH_JOB: return n == P2_PDSCH_JOB_B ? n : -1;
    case P2_T_MEAS_JOB: return n == P2_MEAS_JOB_B ? n : -1;
    case P2_T_PDCCH_JOB:
      return n >= 16 && n <= P2_PDCCH_JOB_MAXB && (uint32_t)j->w.v[0].w == P2_U6_MAGIC && (uint32_t)j->w.v[3].w == (uint32_t)j->w.n ? n : -1;
    case P2_T_UL_JOB: return n >= 24 && n <= P2_UL_JOB_MAXB ? n : -1;
    case P2_T_UCI_JOB: return n >= P2_UCI_JOB_MINB && n <= P2_UCI_JOB_MAXB ? n : -1; /* one frame */
    case P2_T_STG: /* one UL_STAGE message in one frame; its header magic */
      return n >= 16 && n <= P2_STG_MAXB && (j->w.v[0].w & 0xFF) == 0x47 ? n : -1;
  }
  return -1;
}

/* Jobs OAI compiles before that (RAR / Msg4 / RRC in the 60-80 ms between sync and the ALIGN, or after a lost sync
  until the new grid) would wait in the board (ue_rarb WAIT on 1.1) and with 5 of them the PDSCH lane died. So such
  a job is not sent: fab_send returns -1, which the glue already treats as "not sent" (shadow: not registered, so
  no record is expected, counted in pdsch_v[1]; authority: round 0 stays with OAI; UL: OAI transmits; MEAS: OAI
  measures). Refused when, with a running device and fab_pregrid on: the RE state is not ON / RE-only (OFF: no ALIGN yet
  or sync lost; ALIGN: sent, grid not started), or - in the first 100 frames of the grid (the UE thread's current
  frame h_frame within align_frame .. + 100) - the job's frame lies in the 100 frames before align_frame (a job of
  the time before the grid, posted after the grid came on). The h_frame window matters: frames repeat every 1024
  (10.24 s), so "100 frames before align_frame" alone would refuse good jobs again 10 s later. Without a device
  (tests, the e2e) nothing is refused. Counted per stage in rfsoc_t.fab_pregrid_n. */
static int fab_pregrid_refuse(const p2_fab_job_t *j, int ti)
{
  rfsoc_t *r = g_r;
  if (!r || !r->fab_pregrid || !atomic_load(&r->started))
    return 0;
  const int st = __atomic_load_n(&r->re.state, __ATOMIC_ACQUIRE);
  int why = 0;
  if (st != RE_ST_ON && st != RE_ST_S2)
    why = 1;
  else {
    const int af = __atomic_load_n(&r->re.align_frame, __ATOMIC_ACQUIRE);
    const int dj = (af - (j->frame & 1023) + 1024) & 1023;                                  /* job before the ALIGN frame */
    const int dc = (__atomic_load_n(&r->re.h_frame, __ATOMIC_ACQUIRE) - af + 1024) & 1023;  /* grid age in frames */
    if (dj >= 1 && dj <= 100 && dc <= 100)
      why = 2;
  }
  if (!why)
    return 0;
  if (atomic_fetch_add(&r->fab_pregrid_n[ti], 1) == 0)
    plog("fab: first %s job refused before the board's grid (%s; frame %d slot %d, RE state %d, align_frame %d): OAI keeps it\n",
         ti == 0 ? "PDSCH" : ti == 1 ? "PDCCH" : ti == 2 ? "UL" : ti == 3 ? "MEAS" : "UCI", why == 1 ? "grid not on" : "frame before the ALIGN frame",
         j->frame, j->slot, st, r->re.align_frame);
  return 1;
}

static int fab_reg_now(fab_t *f, uint16_t id, uint64_t arg0, uint64_t arg1);
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "fab_build copies little-endian words with memcpy");

/* the job's frames into b (back to back), len[k] = frame length; tx_seq is taken here, so the caller holds the lock
   that orders this job type's sends (the send lock on the old path, q_mtx on the paced path) */
static void fab_build(fab_t *f, const p2_fab_job_t *j, int type, int ti, int nbytes, int bpw, const int *cut, int ns, uint8_t *b, int *len)
{
  int s = 0;
  for (int k = 0; k < ns; k++) {
    const int nwk = cut[k] - s, pl = nwk * bpw;
    uq1_hdr_t h;
    memset(&h, 0, sizeof h);
    h.magic = UQ1_MAGIC;
    h.version = UQ1_VERSION;
    h.type = (uint8_t)type;
    h.flags = (k == 0 ? P2_F_FIRST : 0) | (k == ns - 1 ? P2_F_LAST : 0);
    h.nsamps = (uint16_t)(pl / 4);
    h.seq = f->tx_seq[ti]++;
    h.aux0 = (uint32_t)(j->frame & 0x3FF) | (uint32_t)(j->slot & 0x1F) << 10;
    h.ts = type == P2_T_UL_JOB ? j->ts : 0;
    h.aux1 = (uint32_t)(s * bpw) & 0xFFFFFF;
    h.aux2 = (uint32_t)nbytes & 0xFFFFFF;
    h.aux3 = j->tag;
    h.aux4 = 0; /* hfn: not known to the job layer (ue_fab_job_t has none); jobdmx does not use it */
    memcpy(b, &h, UQ1_HDR_LEN);
    uint8_t *p = b + UQ1_HDR_LEN;
    /* little-endian words (the wire format); memcpy of the low bpw bytes = the old byte loop on this little-endian host
      (the byte loop took ~50 us for a 27 kB UL job, on the caller's thread) */
    if (bpw == 8) {
      for (int i = s; i < cut[k]; i++, p += 8)
        memcpy(p, &j->w.v[i].w, 8);
    } else {
      for (int i = s; i < cut[k]; i++, p += 4) {
        const uint32_t v = (uint32_t)j->w.v[i].w;
        memcpy(p, &v, 4);
      }
    }
    len[k] = UQ1_HDR_LEN + pl;
    b += len[k];
    s = cut[k];
  }
}

/* frames k0 .. k1-1 of b (lengths len) as one sendmmsg under the send lock; returns the frames sent */
static int fab_xmit(fab_t *f, uint8_t *b, const int *len, int k0, int k1)
{
  const int dev = fab_dev_live();
  const int sock = dev ? g_r->tx_sock : f->own_sock;
  struct sockaddr_in *dst = dev ? &g_r->board_addr : &f->baddr;
  struct mmsghdr msgs[16];
  struct iovec iov[16];
  for (int k = 0; k < k0; k++)
    b += len[k];
  for (int k = k0; k < k1; k++) {
    iov[k - k0].iov_base = b;
    iov[k - k0].iov_len = len[k];
    memset(&msgs[k - k0], 0, sizeof msgs[0]);
    msgs[k - k0].msg_hdr.msg_iov = &iov[k - k0];
    msgs[k - k0].msg_hdr.msg_iovlen = 1;
    msgs[k - k0].msg_hdr.msg_name = dst;
    msgs[k - k0].msg_hdr.msg_namelen = sizeof *dst;
    b += len[k];
  }
  int sent = 0;
  fab_lock(f, dev);
  if (rtp_on()) { /* the frames of one call as one unit (all or none) */
    const int r = rtp_sendmmsg(msgs, k1 - k0);
    sent = r > 0 ? r : 0;
  } else
    while (sent < k1 - k0) {
      const int r = sendmmsg(sock, msgs + sent, k1 - k0 - sent, 0);
      if (r <= 0)
        break;
      sent += r;
    }
  fab_unlock(f, dev);
  return sent;
}

static void fab_max(_Atomic uint64_t *m, uint64_t v)
{
  uint64_t o = atomic_load(m);
  while (v > o && !atomic_compare_exchange_weak(m, &o, v))
    ;
}

/* the pacing rule: after a UL frame of `bytes` sent at t: the next UL frame not before t + gap (a non-last segment of
  a multi-segment job) or t + gap * bytes / P2_MAXP (any other UL frame) */
static void fab_ul_sent(fab_t *f, int64_t t, int bytes, int more)
{
  int64_t g = (int64_t)f->ul_gap_us * 1000;
  f->ul_next_ns = t + (more ? g : g * (bytes - (int)UQ1_HDR_LEN) / P2_MAXP);
  f->ul_prev_ns = t;
  f->ul_prev_full = more;
}

/* a measured gap before a UL frame that had to wait the full gap (checked by the tests: never below the option) */
static void fab_ul_gap_seen(fab_t *f, int64_t t_send)
{
  if (!f->ul_prev_full || !f->ul_prev_ns)
    return;
  const uint64_t gap = (uint64_t)(t_send - f->ul_prev_ns);
  uint64_t o = atomic_load(&f->ul_gap_min_ns);
  while ((o == 0 || gap < o) && !atomic_compare_exchange_weak(&f->ul_gap_min_ns, &o, gap))
    ;
}

static void fab_done_job(fab_t *f, int ti, int nf, int nbytes)
{
  atomic_fetch_add(&f->job_ok[ti], 1);
  atomic_fetch_add(&f->job_frames, nf);
  atomic_fetch_add(&f->job_bytes, nbytes);
}

/* the UL sender thread: sends the ring's head, waiting (outside q_mtx) until a UL frame is due */
static void *fab_tx_thread(void *arg)
{
  fab_t *f = arg;
  set_rt("rfsoc_ultx", f->tx_core, f->rt_prio);
  { /* where the UL sender runs (fab_tx_core -1 = the creator's affinity: c5s9h's one 2.1-ms job delay) */
    cpu_set_t cs;
    CPU_ZERO(&cs);
    const int e = pthread_getaffinity_np(pthread_self(), sizeof cs, &cs);
    int first = -1;
    for (int c = 0; c < CPU_SETSIZE && first < 0; c++)
      if (CPU_ISSET(c, &cs))
        first = c;
    plog("rfsoc_ultx: UL sender on CPU %d, affinity %d CPU(s) from %d%s (fab_tx_core %d)\n", sched_getcpu(), e ? -1 : CPU_COUNT(&cs),
         first, e ? " (affinity not read)" : "", f->tx_core);
  }
  pthread_mutex_lock(&f->q_mtx);
  while (atomic_load(&f->tx_run) || f->q_n) {
    if (!f->q_n) {
      struct timespec ts;
      clock_gettime(CLOCK_REALTIME, &ts);
      ts.tv_nsec += 100000000;
      if (ts.tv_nsec >= 1000000000) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000;
      }
      pthread_cond_timedwait(&f->q_cv, &f->q_mtx, &ts);
      continue;
    }
    fab_qi_t *it = &f->q[f->q_head];
    const int ul = it->kind == 0 && it->ti == 2;
    if (ul) {
      const int64_t due = f->ul_next_ns, now = fab_mono_ns();
      if (now < due) {
        atomic_fetch_add(&f->ul_seg_paced, 1); /* this frame waited for its gap */
        pthread_mutex_unlock(&f->q_mtx);
        if (f->ul_spin) {
          while (fab_mono_ns() < due)
            ;
        } else {
          struct timespec ts = {.tv_sec = due / 1000000000, .tv_nsec = due % 1000000000};
          while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR)
            ;
        }
        pthread_mutex_lock(&f->q_mtx);
        continue; /* the head is still ours (only this thread pops); look again */
      }
    }
    int done = 0;
    if (it->kind == 1) {
      fab_reg_now(f, it->id, it->a0, it->a1);
      f->q_nonul--;
      done = 1;
    } else {
      const int64_t t_s = fab_mono_ns();
      if (ul)
        fab_ul_gap_seen(f, t_s);
      const int n = fab_xmit(f, it->buf, it->len, it->k, ul ? it->k + 1 : it->nf); /* UL: one frame per turn */
      const int64_t t_e = fab_mono_ns();
      if (n <= 0) {
        atomic_fetch_add(&f->job_send_err, 1);
        atomic_fetch_add(&f->q_send_err, 1);
        done = 1; /* the rest of this job is dropped: a cut UL job is closed by ue_jobdmx as a format-error slot */
      } else {
        if (ul)
          fab_ul_sent(f, t_e, it->len[it->k], it->k + 1 < it->nf);
        it->k += n;
        if (it->k >= it->nf) {
          done = 1;
          fab_done_job(f, it->ti, it->nf, it->nbytes);
          if (ul) {
            fab_ul_tail(it->fr, it->sl, t_e);
            fab_hist_add(&f->h_ulq, t_e - it->t_enq);
            fab_max(&f->ul_wait_max_ns, (uint64_t)(t_e - it->t_enq));
          } else {
            fab_max(&f->q_bar_max_ns, (uint64_t)(t_e - it->t_enq));
          }
        }
      }
      if (done && !ul)
        f->q_nonul--;
    }
    if (done) {
      f->q_head = (f->q_head + 1) % f->q_len;
      f->q_n--;
      pthread_cond_broadcast(&f->q_done);
    }
  }
  pthread_mutex_unlock(&f->q_mtx);
  return NULL;
}

/* the paced path (fab_ul_seg_gap_us > 0). Under q_mtx (which also orders tx_seq on this path): a UL job, or a non-UL
   job while a REG / non-UL job waits in the ring, goes into the ring - except that a UL job's first frame is sent at
   once when the ring is empty and no gap is due; any other job is sent at once on the caller's thread.
   0 = sent or queued, -1 = refused (ring full: q_full, OAI keeps the slot) or send error */
static int fab_send_paced(fab_t *f, const p2_fab_job_t *j, int type, int ti, int nbytes, int bpw, const int *cut, int ns, int64_t t0)
{
  const int ul = type == P2_T_UL_JOB;
  int len[16];
  pthread_mutex_lock(&f->q_mtx);
  if (!ul && !f->q_nonul) { /* nothing it must stay behind: at once */
    fab_build(f, j, type, ti, nbytes, bpw, cut, ns, f->fbuf, len);
    const int n = fab_xmit(f, f->fbuf, len, 0, ns);
    pthread_mutex_unlock(&f->q_mtx);
    if (n < ns) {
      atomic_fetch_add(&f->job_send_err, 1);
      return -1;
    }
    fab_done_job(f, ti, ns, nbytes);
    return 0;
  }
  if (f->q_n >= f->q_len) {
    pthread_mutex_unlock(&f->q_mtx);
    atomic_fetch_add(&f->q_full, 1);
    return -1;
  }
  fab_qi_t *it = &f->q[(f->q_head + f->q_n) % f->q_len];
  it->kind = 0;
  it->ti = ti;
  it->nf = ns;
  it->k = 0;
  it->nbytes = nbytes;
  it->t_enq = t0;
  it->fr = j->frame;
  it->sl = j->slot;
  fab_build(f, j, type, ti, nbytes, bpw, cut, ns, it->buf, it->len);
  if (ul && !f->q_n && fab_mono_ns() >= f->ul_next_ns) { /* first frame now, on this thread (no wait involved) */
    const int64_t t_s = fab_mono_ns();
    fab_ul_gap_seen(f, t_s);
    const int n = fab_xmit(f, it->buf, it->len, 0, 1);
    const int64_t t_e = fab_mono_ns();
    if (n < 1) {
      pthread_mutex_unlock(&f->q_mtx);
      atomic_fetch_add(&f->job_send_err, 1);
      return -1;
    }
    fab_ul_sent(f, t_e, it->len[0], ns > 1);
    it->k = 1;
    if (ns == 1) {
      fab_ul_tail(j->frame, j->slot, t_e); /* the whole job is out */
      pthread_mutex_unlock(&f->q_mtx);
      atomic_fetch_add(&f->ul_direct, 1);
      fab_done_job(f, ti, 1, nbytes);
      return 0;
    }
  }
  if (!ul) {
    f->q_nonul++;
    atomic_fetch_add(&f->q_barrier, 1);
  } else {
    atomic_fetch_add(&f->ul_jobs_q, 1);
  }
  f->q_n++;
  fab_max(&f->q_depth_max, (uint64_t)f->q_n);
  pthread_cond_signal(&f->q_cv);
  pthread_mutex_unlock(&f->q_mtx);
  return 0;
}

/* tp->send: one compiled job -> UQ1 frame(s). 0 = sent (paced path: or queued), -1 = refused / not sent (counted), -2
  = refused before the board's slot grid */
static int fab_send(p2_fab_tp_t *tp, const p2_fab_job_t *j)
{
  fab_t *f = tp->ctx;
  const int64_t t0 = fab_mono_ns();
  int ti, type = fab_type_of(j->stage, &ti);
  const int nbytes = type < 0 ? -1 : fab_job_bytes(j, type);
  if (nbytes < 0) {
    atomic_fetch_add(&f->job_rej, 1);
    return -1;
  }
  if (fab_pregrid_refuse(j, ti))
    return -2; /* counted in fab_pregrid_n (not in job_rej: the job itself is fine) */
  const int bpw = j->lane_bits == 32 ? 4 : 8, nw = j->w.n, maxw = P2_MAXP / bpw;
  /* segment boundaries (word indices): <= maxw words; never end a segment exactly one word before a descriptor's end
     (the next word carries TLAST and this one does not), so a lost segment always leaves >= 2 missing words */
  int cut[16], ns = 0, s = 0;
  while (s < nw) {
    int e = s + maxw < nw ? s + maxw : nw;
    if (e < nw && j->w.v[e].last && !j->w.v[e - 1].last) {
      e--;
      atomic_fetch_add(&f->job_seg_moved, 1);
    }
    if (ns >= 16 || e <= s) {
      atomic_fetch_add(&f->job_rej, 1);
      return -1;
    }
    cut[ns++] = e;
    s = e;
  }
  int r;
  if (f->tx_on) {
    r = fab_send_paced(f, j, type, ti, nbytes, bpw, cut, ns, t0);
  } else { /* fab_ul_seg_gap_us 0: the old path, every frame of the job in one sendmmsg */
    int len[16];
    const int dev = fab_dev_live();
    fab_lock(f, dev);
    fab_build(f, j, type, ti, nbytes, bpw, cut, ns, f->fbuf, len);
    r = 0;
    {
      const int sock = dev ? g_r->tx_sock : f->own_sock;
      struct sockaddr_in *dst = dev ? &g_r->board_addr : &f->baddr;
      struct mmsghdr msgs[16];
      struct iovec iov[16];
      uint8_t *b = f->fbuf;
      for (int k = 0; k < ns; k++) {
        iov[k].iov_base = b;
        iov[k].iov_len = len[k];
        memset(&msgs[k], 0, sizeof msgs[k]);
        msgs[k].msg_hdr.msg_iov = &iov[k];
        msgs[k].msg_hdr.msg_iovlen = 1;
        msgs[k].msg_hdr.msg_name = dst;
        msgs[k].msg_hdr.msg_namelen = sizeof *dst;
        b += len[k];
      }
      int sent = 0;
      if (rtp_on()) { /* the whole job or nothing (a full ring drops the job, counted: tx_full_job) */
        const int x = rtp_sendmmsg(msgs, ns);
        sent = x > 0 ? x : 0;
      } else
        while (sent < ns) {
          const int x = sendmmsg(sock, msgs + sent, ns - sent, 0);
          if (x <= 0)
            break;
          sent += x;
        }
      if (sent < ns)
        r = -1;
    }
    fab_unlock(f, dev);
    if (r < 0)
      atomic_fetch_add(&f->job_send_err, 1);
    else {
      fab_done_job(f, ti, ns, nbytes);
      if (type == P2_T_UL_JOB)
        fab_ul_tail(j->frame, j->slot, fab_mono_ns());
    }
  }
  if (r == 0)
    fab_hist_add(&f->h_send, fab_mono_ns() - t0);
  return r;
}

/* one REG_WRITE: through plugin 1.1's sender when the device runs (same lock, wseq and socket as its own writes),
   else on the transport's socket in plugin 1.1's frame format */
static int fab_reg_now(fab_t *f, uint16_t id, uint64_t arg0, uint64_t arg1)
{
  if (fab_dev_live()) {
    re_reg_write(g_r, id, arg0, arg1);
  } else {
    struct __attribute__((packed)) {
      uq1_hdr_t h;
      uq1_reg_t g;
    } p;
    memset(&p, 0, sizeof p);
    p.h.magic = UQ1_MAGIC;
    p.h.version = UQ1_VERSION;
    p.h.type = UQ1_T_REG_WRITE;
    /* nsamps 0, as plugin 1.1 (ue_rxp 1.2: REG_WRITE = nsamps 0, IPv4 length 98) */
    p.g.n = 1;
    p.g.id = id;
    p.g.arg0 = arg0;
    p.g.arg1 = arg1;
    pthread_mutex_lock(&f->own_mtx);
    p.h.seq = f->own_reg_seq++;
    p.g.wseq = ++f->own_wseq;
    const ssize_t r = rtp_on() ? (rtp_send1(&p, sizeof p) < 0 ? -1 : (ssize_t)sizeof p)
                               : sendto(f->own_sock, &p, sizeof p, 0, (struct sockaddr *)&f->baddr, sizeof f->baddr);
    pthread_mutex_unlock(&f->own_mtx);
    if (r < 0) {
      atomic_fetch_add(&f->job_send_err, 1);
      return -1;
    }
  }
  atomic_fetch_add(&f->reg_sent, 1);
  return 0;
}

/* a REG_WRITE in call order with the jobs: on the paced path, behind the UL frames still waiting in the ring (q_reg),
  else at once. A full ring makes the caller wait for one free item (<= one gap); after 50 ms it is sent at once
  (counted q_full) - a REG is never dropped */
static int fab_reg(fab_t *f, uint16_t id, uint64_t arg0, uint64_t arg1)
{
  if (!f->tx_on)
    return fab_reg_now(f, id, arg0, arg1);
  pthread_mutex_lock(&f->q_mtx);
  if (f->q_n) {
    const int64_t t_end = fab_mono_ns() + 50000000;
    while (f->q_n >= f->q_len && fab_mono_ns() < t_end) {
      struct timespec ts;
      clock_gettime(CLOCK_REALTIME, &ts);
      ts.tv_nsec += 1000000;
      if (ts.tv_nsec >= 1000000000) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000;
      }
      pthread_cond_timedwait(&f->q_done, &f->q_mtx, &ts);
    }
    if (f->q_n && f->q_n < f->q_len) {
      fab_qi_t *it = &f->q[(f->q_head + f->q_n) % f->q_len];
      it->kind = 1;
      it->id = id;
      it->a0 = arg0;
      it->a1 = arg1;
      it->t_enq = fab_mono_ns();
      f->q_n++;
      f->q_nonul++;
      atomic_fetch_add(&f->q_reg, 1);
      fab_max(&f->q_depth_max, (uint64_t)f->q_n);
      pthread_cond_signal(&f->q_cv);
      pthread_mutex_unlock(&f->q_mtx);
      return 0;
    }
    if (f->q_n)
      atomic_fetch_add(&f->q_full, 1);
  }
  const int r = fab_reg_now(f, id, arg0, arg1);
  pthread_mutex_unlock(&f->q_mtx);
  return r;
}

/* All-off defaults of the switches. Written by the device at CONFIG (before START) and again once the RX stream is
  up, before OAI or ue_fab_tp_open can enable anything: FAB_EN 0 first (stops the stages), then STREAM2 =
  RE_HOST_EN only (ring, replay, SSB-only off), then HOSTMASK = all 40 slots to the host. This is the state
  ue_radiod.py's U9STATE calls all_off (with UL_SRC / PRACH_SRC, which the daemon itself zeroes at CONFIG).
  0 = never; 2 = always (also with no_ctrl). */
static void fab_defaults_write(rfsoc_t *r, const char *where)
{
  if (r->fab_defaults == 0 || (r->fab_defaults == 1 && !r->u9_board))
    return;
  re_reg_write(r, P2_REG_FAB_EN, 0, 0);
  re_reg_write(r, P2_REG_STREAM2, 1, 0); /* b0 RE_HOST_EN 1, b1 RING 0, b2 REPLAY 0, b3 SSB_ONLY 0 */
  re_reg_write(r, P2_REG_HOSTMASK, (1ull << 40) - 1, 0);
  atomic_fetch_add(&r->fab_def_frames, 3);
  c6_defaults_written_now(r, 0); /* the second STREAM2 / HOSTMASK writer: all-ones, the C6 timeline + cause */
  const uint64_t n = atomic_fetch_add(&r->fab_def_sets, 1) + 1;
  plog("fab: all-off defaults written at %s (#%" PRIu64 "): FAB_EN 0, STREAM2 0x1 (RE_HOST only), HOSTMASK 0xffffffffff%s\n",
       where, n, r->u9_board ? "" : " (fab_defaults=2, board type unknown)");
}

/* ------------------------------------------------------------------ record side */

static int fab_rs_index(int type, int flags)
{
  switch (type) {
    case P2_T_TB_REC: return (flags & P2_F_PAYLOAD) ? 1 : 0;
    case P2_T_DCI_REC: return 2;
    case P2_T_UL_STAT: return 3;
    case P2_T_MEAS_REC: return 4;
    case P2_T_SLOT_TICK: return 5;
    case P2_T_STATS: return 6;
    case P2_T_ULG_REC: return 7;
  }
  return FAB_NRS - 1;
}

static void fab_seq(fab_t *f, int i, uint32_t seq)
{
  fab_seq_t *s = &f->rs[i];
  s->pkts++;
  if (!s->valid) {
    s->valid = 1;
    s->next = seq + 1;
    return;
  }
  const int32_t d = (int32_t)(seq - s->next);
  if (d == 0) {
    s->next = seq + 1;
  } else if (d > 0) { /* packets lost (or reordered: a late one counts as old below) */
    s->gaps++;
    s->lost += (uint64_t)d;
    s->next = seq + 1;
    atomic_fetch_add(&f->rec_seq_gap, 1);
    atomic_fetch_add(&f->rec_seq_lost, (uint64_t)d);
    if (f->log && s->gaps <= 20)
      plog("fab: seq gap on stream %d: expected %u got %u (%d lost)\n", i, s->next - 1 - d, seq, d);
  } else { /* duplicate or reordered: delivered anyway, ue_fab drops duplicates (fab_rec_dup) */
    s->old++;
    atomic_fetch_add(&f->rec_seq_old, 1);
  }
}

static void fab_packet(fab_t *f, const uint8_t *b, int len, int64_t krx)
{
  atomic_fetch_add(&f->rec_pkts, 1);
  atomic_fetch_add(&f->rec_bytes, (uint64_t)len);
  uq1_hdr_t h;
  if (len < (int)UQ1_HDR_LEN) {
    atomic_fetch_add(&f->rec_bad, 1);
    return;
  }
  memcpy(&h, b, sizeof h);
  if (h.magic != UQ1_MAGIC || h.version != UQ1_VERSION || len != (int)(UQ1_HDR_LEN + 4u * h.nsamps)) {
    atomic_fetch_add(&f->rec_bad, 1);
    if (f->log && atomic_load(&f->rec_bad) <= 20)
      plog("fab: bad record packet (len %d, magic %04x, type %02x, nsamps %u)\n", len, h.magic, h.type, h.nsamps);
    return;
  }
  const int ri = fab_rs_index(h.type, h.flags);
  if (ri == FAB_NRS - 1) {
    atomic_fetch_add(&f->rec_unknown, 1);
    return;
  }
  fab_seq(f, ri, h.seq);
  const uint8_t *p = b + UQ1_HDR_LEN;
  const int pl = len - (int)UQ1_HDR_LEN;
  if (h.type == P2_T_SLOT_TICK || h.type == P2_T_STATS) {
    /* a STATS record has 64 words, 72 or 70 */
    const int nw = h.type == P2_T_SLOT_TICK ? P2_TK_WORDS : pl >= 4 * P2_ST_WORDS_MAX ? P2_ST_WORDS_MAX : pl >= 4 * 72 ? 72
                   : pl >= 4 * 70 ? 70 : P2_ST_WORDS; /* 84 (ue_recmux 1.4) */
    if (pl < 4 * nw) {
      atomic_fetch_add(&f->rec_trunc, 1);
      return;
    }
    pthread_mutex_lock(&f->tk_mtx);
    memcpy(h.type == P2_T_SLOT_TICK ? f->tick : f->stats, p, 4 * nw);
    if (h.type == P2_T_STATS) {
      if (nw < P2_ST_WORDS_MAX)
        memset(f->stats + nw, 0, 4 * (P2_ST_WORDS_MAX - nw));
      f->stats_nw = nw;
    }
    if (h.type == P2_T_SLOT_TICK)
      f->tick_rx_ns = krx;
    else
      f->stats_rx_ns = krx;
    pthread_mutex_unlock(&f->tk_mtx);
    atomic_fetch_add(h.type == P2_T_SLOT_TICK ? &f->rec_tick : &f->rec_stats, 1);
    if (h.type == P2_T_SLOT_TICK) {
      uint32_t tw[P2_TK_WORDS];
      memcpy(tw, p, sizeof tw);
      ew_tick_in(tw, krx);
    }
    return;
  }
  if (h.flags & P2_F_LOSS)
    atomic_fetch_add(&f->rec_loss_flag, 1);
  atomic_store(&f->cur_rx_ns, krx);
  atomic_store(&f->cur_bts, h.ts);
  if (h.type == P2_T_DCI_REC)
    ew_rec_drx(h.ts, krx); /* the group's delta_rx */
  if (f->rx)
    f->rx(f->rx_ctx, h.type, h.flags, h.aux0, h.aux1, p, pl);
  atomic_fetch_add(&f->rec_cb, 1);
  fab_hist_add(&f->h_deliver, fab_mono_ns() - krx);
}

static void *fab_rec_thread(void *arg)
{
  fab_t *f = arg;
  set_rt("rfsoc_rec", f->rec_core, f->rt_prio);
  uint8_t *buf = malloc((size_t)FAB_BATCH * FAB_PKT);
  struct mmsghdr m[FAB_BATCH];
  struct iovec iov[FAB_BATCH];
  char ctl[FAB_BATCH][64];
  while (atomic_load(&f->run)) {
    for (int i = 0; i < FAB_BATCH; i++) {
      iov[i].iov_base = buf + (size_t)i * FAB_PKT;
      iov[i].iov_len = FAB_PKT;
      memset(&m[i], 0, sizeof m[i]);
      m[i].msg_hdr.msg_iov = &iov[i];
      m[i].msg_hdr.msg_iovlen = 1;
      m[i].msg_hdr.msg_control = ctl[i];
      m[i].msg_hdr.msg_controllen = sizeof ctl[i];
    }
    const int n = recvmmsg(f->rec_sock, m, FAB_BATCH, f->rec_spin ? MSG_DONTWAIT : MSG_WAITFORONE, NULL);
    if (n <= 0)
      continue; /* SO_RCVTIMEO (or nothing there with fab_rec_spin): look at run again */
    /* kernel stamps are CLOCK_REALTIME: move them to CLOCK_MONOTONIC with an offset taken now */
    struct timespec rt, mt;
    clock_gettime(CLOCK_REALTIME, &rt);
    clock_gettime(CLOCK_MONOTONIC, &mt);
    const int64_t off = ((int64_t)rt.tv_sec - mt.tv_sec) * 1000000000 + (rt.tv_nsec - mt.tv_nsec);
    for (int i = 0; i < n; i++) {
      int64_t krx = fab_mono_ns();
      for (struct cmsghdr *c = CMSG_FIRSTHDR(&m[i].msg_hdr); c; c = CMSG_NXTHDR(&m[i].msg_hdr, c))
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) {
          struct timespec ts;
          memcpy(&ts, CMSG_DATA(c), sizeof ts);
          krx = (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec - off;
        }
      if (m[i].msg_hdr.msg_flags & MSG_TRUNC) {
        atomic_fetch_add(&f->rec_trunc, 1);
        continue;
      }
      fab_packet(f, (const uint8_t *)iov[i].iov_base, (int)m[i].msg_len, krx);
    }
  }
  free(buf);
  return NULL;
}

/* ------------------------------------------------------------------ exports */

static int fab_parse_addr(const char *s, struct sockaddr_in *a, int defport)
{
  char ip[96];
  snprintf(ip, sizeof ip, "%s", s);
  int port = defport;
  char *c = strchr(ip, ':');
  if (c) {
    *c = 0;
    port = atoi(c + 1);
  }
  memset(a, 0, sizeof *a);
  a->sin_family = AF_INET;
  a->sin_port = htons(port);
  return inet_pton(AF_INET, ip, &a->sin_addr) == 1 ? 0 : -1;
}

/* plugin 2.0 entry: open the transport. 0 = ok (tp->send set), -1 = failed (the glue then switches every stage off) */
__attribute__((visibility("default"))) int ue_fab_tp_open(p2_fab_tp_t *tp, p2_fab_rx_cb_t rx, void *ctx)
{
  pthread_mutex_lock(&g_fab_mtx);
  if (g_fab) {
    pthread_mutex_unlock(&g_fab_mtx);
    plog("fab: ue_fab_tp_open called twice\n");
    return -1;
  }
  fab_t *f = calloc(1, sizeof *f);
  f->fbuf = malloc(16 * (UQ1_HDR_LEN + P2_MAXP));
  pthread_mutex_init(&f->own_mtx, NULL);
  pthread_mutex_init(&f->tk_mtx, NULL);
  f->own_sock = f->rec_sock = -1;
  opt_t o[] = {
      {"fab_board", 's', f->board, sizeof f->board, "", 0},
      {"fab_bind", 's', f->bind, sizeof f->bind, "", 0},
      {"fab_rec_port", 'i', &f->rec_port, 0, NULL, P2_REC_PORT},
      {"fab_rec_core", 'i', &f->rec_core, 0, NULL, -1},
      {"fab_rt_prio", 'i', &f->rt_prio, 0, NULL, 70},
      {"fab_rcvbuf", 'i', &f->rcvbuf, 0, NULL, 8 << 20},
      {"fab_log", 'i', &f->log, 0, NULL, 0},
      {"fab_rec_spin", 'i', &f->rec_spin, 0, NULL, 0},
      {"fab_ul_seg_gap_us", 'i', &f->ul_gap_us, 0, NULL, 45},
      {"fab_ul_spin", 'i', &f->ul_spin, 0, NULL, 0},
      {"fab_tx_core", 'i', &f->tx_core, 0, NULL, -1},
      {"fab_q_len", 'i', &f->q_len, 0, NULL, 32},
  };
  const int no = sizeof o / sizeof o[0];
  opts_defaults(NULL, o, no);
  opts_from_env(o, no);
  opts_from_oai(o, no);
  if (!f->board[0]) {
    if (g_r)
      snprintf(f->board, sizeof f->board, "%s:%d", g_r->data_ip, g_r->board_port);
    else
      snprintf(f->board, sizeof f->board, "192.168.10.130:%d", UQ1_BOARD_PORT);
  }
  if (!f->bind[0])
    snprintf(f->bind, sizeof f->bind, "%s", g_r ? g_r->bind_ip : "0.0.0.0");
  struct sockaddr_in la;
  if (fab_parse_addr(f->board, &f->baddr, UQ1_BOARD_PORT) || fab_parse_addr(f->bind, &la, f->rec_port)) {
    plog("fab: bad address fab_board '%s' / fab_bind '%s'\n", f->board, f->bind);
    goto fail;
  }
  la.sin_port = htons(f->rec_port);
  int got = 0;
  if (rtp_on()) {
    /* no record socket and no record thread - the ring thread hands port-50132 frames to fab_packet once g_fab is
      published below; jobs / REG_WRITE go to the ring sender (rtp_sendmmsg / rtp_send1). Without a device (tests)
      the ring is opened here. */
    if (rtp_start(NULL)) {
      plog("fab: ring transport not available\n");
      goto fail;
    }
    ew_init();
    f->rx = rx;
    f->rx_ctx = ctx;
    atomic_store(&f->run, 1);
    goto rec_up;
  }
  f->own_sock = socket(AF_INET, SOCK_DGRAM, 0);
  f->rec_sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (f->own_sock < 0 || f->rec_sock < 0)
    goto fail;
  int one = 1;
  setsockopt(f->rec_sock, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof one);
  if (setsockopt(f->rec_sock, SOL_SOCKET, SO_RCVBUFFORCE, &f->rcvbuf, sizeof f->rcvbuf) < 0)
    setsockopt(f->rec_sock, SOL_SOCKET, SO_RCVBUF, &f->rcvbuf, sizeof f->rcvbuf);
  struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
  setsockopt(f->rec_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  if (bind(f->rec_sock, (struct sockaddr *)&la, sizeof la) < 0) {
    plog("fab: cannot bind the record port %s:%d (%s)\n", f->bind, f->rec_port, strerror(errno));
    goto fail;
  }
  socklen_t sl = sizeof got;
  getsockopt(f->rec_sock, SOL_SOCKET, SO_RCVBUF, &got, &sl);
  ew_init(); /* the early module's options, read here (OAI's config, the caller's thread) before the record thread starts */
  f->rx = rx;
  f->rx_ctx = ctx;
  atomic_store(&f->run, 1);
  if (pthread_create(&f->rec_thr, NULL, fab_rec_thread, f)) {
    plog("fab: cannot start the record thread\n");
    goto fail;
  }
rec_up:
  /* the UL sender: ring + thread only when pacing is on */
  if (f->ul_gap_us < 0 || f->ul_gap_us > 10000)
    f->ul_gap_us = 45;
  if (f->q_len < 2 || f->q_len > 1024)
    f->q_len = 32;
  pthread_mutex_init(&f->q_mtx, NULL);
  pthread_cond_init(&f->q_cv, NULL);
  pthread_cond_init(&f->q_done, NULL);
  if (f->ul_gap_us > 0) {
    const size_t qb = P2_UL_JOB_MAXB + 16 * UQ1_HDR_LEN + 64;
    f->q = calloc((size_t)f->q_len, sizeof *f->q);
    f->qbuf = malloc((size_t)f->q_len * qb);
    memset(f->qbuf, 0, (size_t)f->q_len * qb); /* touch every page now: a first-touch fault on the caller's thread costs ~30 us per job */
    for (int i = 0; i < f->q_len; i++)
      f->q[i].buf = f->qbuf + (size_t)i * qb;
    atomic_store(&f->tx_run, 1);
    /* 512 kB (the plugin's rule): opened on OAI's UE thread right after the resync, where a default 8 MB stack costs 2.5
      ms of pre-faulting under mlockall with nobody draining the RX ring. fab_tx_thread is shallow (worst path
      fab_reg_now -> re_reg_write -> plog, 1.8 kB; fab_xmit 1.4 kB; no callbacks). fab_rec_thread above keeps the
      default: it runs the core's ue_fab_rx and the finisher. */
    pthread_attr_t txa;
    pthread_attr_init(&txa);
    pthread_attr_setstacksize(&txa, 512 << 10);
    const int txrc = pthread_create(&f->tx_thr, &txa, fab_tx_thread, f);
    pthread_attr_destroy(&txa);
    if (txrc) {
      plog("fab: cannot start the UL sender thread: UL pacing off\n");
      atomic_store(&f->tx_run, 0);
    } else {
      f->tx_on = 1;
    }
  }
  tp->ctx = f;
  tp->send = fab_send;
  __atomic_store_n(&g_fab, f, __ATOMIC_SEQ_CST); /* the ring thread reads g_fab without the mutex */
  pthread_mutex_unlock(&g_fab_mtx);
  plog("fab: plugin 2.0 transport open: jobs -> %s (%s socket), records <- %s:%d (rcvbuf %d), rec core %d prio %d%s; "
       "UL pacing %s (fab_ul_seg_gap_us %d, %s, tx core %d, ring %d)\n",
       f->board, fab_dev_live() ? "device" : "own", f->bind, f->rec_port, got, f->rec_core, f->rt_prio, f->rec_spin ? " (busy-poll)" : "",
       f->tx_on ? "on" : "OFF", f->ul_gap_us, f->ul_spin ? "spin" : "sleep", f->tx_core, f->q_len);
  return 0;
fail:
  atomic_store(&f->run, 0);
  if (f->own_sock >= 0)
    close(f->own_sock);
  if (f->rec_sock >= 0)
    close(f->rec_sock);
  free(f->fbuf);
  free(f);
  pthread_mutex_unlock(&g_fab_mtx);
  return -1;
}

/* plugin 2.0 entry: one REG_WRITE (any id), in order with the jobs. 0 = sent */
__attribute__((visibility("default"))) int ue_fab_tp_reg(int id, uint64_t arg0, uint64_t arg1)
{
  fab_t *f = g_fab;
  if (!f || id < 0 || id > 0xFFFF)
    return -1;
  const int rc = fab_reg(f, (uint16_t)id, arg0, arg1);
  if (rc == 0 && id == P2_REG_TICKLEAD)
    ew_ticklead_written();
  return rc;
}

/* one ue_radiod control line (MEMW / MEMR / FABSRC / U9STATE ...) over the plugin's 1G control link, serialised with
  the plugin's own commands and heartbeats (ctl_cmd, ctl_io_mtx). It WAITS for the daemon's reply (ms): never call
  it from OAI's slot threads (the glue's rfsoc_fabctl thread does). The reply line is always read whole (a reply
  longer than rsz is cut here, never left in the socket). 0 = "OK ..." reply; -1 otherwise (reply in rep). */
__attribute__((visibility("default"))) int ue_fab_tp_ctl(const char *cmd, char *rep, int rsz)
{
  rfsoc_t *r = g_r;
  if (!rep || rsz < 2)
    return -1;
  rep[0] = 0;
  if (!r || !cmd || strchr(cmd, '\n') || strlen(cmd) > 2400) /* ctl_cmd's line buffer is 2500 */
    return -1;
  static char line[16384];
  static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER; /* one caller at a time for the static buffer */
  pthread_mutex_lock(&m);
  const int e = ctl_cmd(r, cmd, line, sizeof line);
  snprintf(rep, (size_t)rsz, "%s", line);
  pthread_mutex_unlock(&m);
  return e;
}

/* REG helpers for the ids (ue_u9msg.h); -1 = argument outside the field (refused, counted reg_rej) */
static int fab_reg_chk(int ok, int id, uint64_t a0, uint64_t a1)
{
  if (!ok) {
    if (g_fab)
      atomic_fetch_add(&g_fab->reg_rej, 1);
    return -1;
  }
  return ue_fab_tp_reg(id, a0, a1);
}
__attribute__((visibility("default"))) int ue_fab_tp_fab_en(int bits) /* b0 PDSCH b1 PDCCH b2 MEAS b3 UL b4 PRACH_SRC */
{
  return fab_reg_chk(bits >= 0 && bits < 32, P2_REG_FAB_EN, (uint64_t)bits, 0);
}
__attribute__((visibility("default"))) int ue_fab_tp_fab_rst(int bits) /* b0 PDSCH b1 PDCCH b2 MEAS b3 UL b4 RING b5 RECORDS */
{
  return fab_reg_chk(bits > 0 && bits < 64, P2_REG_FAB_RST, (uint64_t)bits, 0);
}
__attribute__((visibility("default"))) int ue_fab_tp_stream2(int host, int ring, int replay, int ssb_only)
{
  const uint64_t a = (uint64_t)(host != 0) | (uint64_t)(ring != 0) << 1 | (uint64_t)(replay != 0) << 2 | (uint64_t)(ssb_only != 0) << 3;
  return fab_reg_chk(1, P2_REG_STREAM2, a, 0);
}
__attribute__((visibility("default"))) int ue_fab_tp_hostmask(uint64_t mask40) /* bit 20 (sfn & 1) + slot */
{
  return fab_reg_chk(mask40 < (1ull << 40), P2_REG_HOSTMASK, mask40, 0);
}
__attribute__((visibility("default"))) int ue_fab_tp_ticklead(int samples)
{
  return fab_reg_chk(samples >= 0 && samples < (1 << 17), P2_REG_TICKLEAD, (uint64_t)samples, 0);
}
__attribute__((visibility("default"))) int ue_fab_tp_stats_cfg(int period_ms, int once)
{
  return fab_reg_chk(period_ms >= 0 && period_ms < 65536, P2_REG_STATS, (uint64_t)period_ms, once ? 1 : 0);
}

/* the latest SLOT_TICK (16 words) and its kernel receive time; 0 = none yet */
__attribute__((visibility("default"))) int ue_fab_tp_tick(uint32_t w[16], int64_t *rx_ns)
{
  fab_t *f = g_fab;
  if (!f || !atomic_load(&f->rec_tick))
    return 0;
  pthread_mutex_lock(&f->tk_mtx);
  memcpy(w, f->tick, sizeof f->tick);
  if (rx_ns)
    *rx_ns = f->tick_rx_ns;
  pthread_mutex_unlock(&f->tk_mtx);
  return 1;
}
__attribute__((visibility("default"))) int ue_fab_tp_stats_words(uint32_t w[64])
{
  fab_t *f = g_fab;
  if (!f || !atomic_load(&f->rec_stats))
    return 0;
  pthread_mutex_lock(&f->tk_mtx);
  memcpy(w, f->stats, 4 * P2_ST_WORDS); /* the first 64 words, as before (f->stats now holds up to 70) */
  pthread_mutex_unlock(&f->tk_mtx);
  return 1;
}
/* F-PUSCH: this plugin moves UL_STAGE (stage P2_FAB_STG -> UQ1 0x1E) and delivers ULG_REC (0x1F) to the
  glue: the glue's "transport" input of the F-PUSCH switch (a plugin without this symbol keeps F-PUSCH off) */
__attribute__((visibility("default"))) int ue_fab_tp_fp_ok(void) { return P2_FAB_STG; }
/* the whole last STATS record (64, 70 or 72 words; at most cap); returns its word count (0 = none yet) */
__attribute__((visibility("default"))) int ue_fab_tp_stats_wordsn(uint32_t *w, int cap)
{
  fab_t *f = g_fab;
  if (!f || !atomic_load(&f->rec_stats) || cap < P2_ST_WORDS)
    return 0;
  pthread_mutex_lock(&f->tk_mtx);
  const int nw = f->stats_nw < cap ? f->stats_nw : cap;
  memcpy(w, f->stats, 4 * nw);
  pthread_mutex_unlock(&f->tk_mtx);
  return nw;
}
/* kernel receive time (CLOCK_MONOTONIC ns) of the record being delivered: valid inside the rx callback */
__attribute__((visibility("default"))) int64_t ue_fab_tp_rx_ns(void)
{
  return g_fab ? atomic_load(&g_fab->cur_rx_ns) : 0;
}

/* counters as "key=value" text (for logs and the tests) */
/* T(n) of the slot the UE thread is reading (the last re_slot_hint) on the host's CLOCK_MONOTONIC in us,
  through the clock model (board_now's inverse: host_samps + clk_off + rx_delay = T). 0 = *t_us set; -1 = unknown
  (no RE stream, another slot, clock model off or not valid: the 5-ms fallback of board_now is NOT a valid model) */
__attribute__((visibility("default"))) int ue_fab_tp_slot_T(int frame, int slot, int64_t *t_us)
{
  rfsoc_t *r = g_r;
  if (!r || !t_us || !r->re.mode || !r->re.synced || !r->clk_model || !atomic_load(&r->clk_valid))
    return -1;
  if (r->re.h_frame != (frame & 1023) || r->re.h_slot != slot)
    return -1;
  const int64_t T = r->re.h_slot_start, off = atomic_load(&r->clk_off);
  const double d = r->rx_delay_us * 1e-6 * r->fs;
  *t_us = (int64_t)(((double)r->clk_t0 + ((double)(T - off) - d) * 1e9 / r->fs) / 1000.0);
  return 0;
}

__attribute__((visibility("default"))) int ue_fab_tp_counters(char *out, int n)
{
  fab_t *f = g_fab;
  if (!f)
    return snprintf(out, n, "fab=closed");
  uint64_t lost[FAB_NRS], gaps[FAB_NRS], old[FAB_NRS], pk[FAB_NRS];
  for (int i = 0; i < FAB_NRS; i++)
    lost[i] = f->rs[i].lost, gaps[i] = f->rs[i].gaps, old[i] = f->rs[i].old, pk[i] = f->rs[i].pkts;
  int k = snprintf(out, n,
                  "job_pdsch=%" PRIu64 " job_pdcch=%" PRIu64 " job_ul=%" PRIu64 " job_meas=%" PRIu64 " job_frames=%" PRIu64
                  " job_bytes=%" PRIu64 " job_rej=%" PRIu64 " send_err=%" PRIu64 " seg_moved=%" PRIu64 " reg_sent=%" PRIu64
                  " reg_rej=%" PRIu64 " rec_pkts=%" PRIu64 " rec_bytes=%" PRIu64 " rec_bad=%" PRIu64 " rec_unknown=%" PRIu64
                  " rec_trunc=%" PRIu64 " rec_cb=%" PRIu64 " rec_tick=%" PRIu64 " rec_stats=%" PRIu64 " loss_flag=%" PRIu64
                  " seq_gaps=%" PRIu64 " seq_lost=%" PRIu64 " seq_old=%" PRIu64
                  " pk_tb=%" PRIu64 " pk_pl=%" PRIu64 " pk_dci=%" PRIu64 " pk_ul=%" PRIu64 " pk_meas=%" PRIu64 " pk_tick=%" PRIu64
                  " pk_stats=%" PRIu64 " lost_tb=%" PRIu64 " lost_pl=%" PRIu64 " lost_dci=%" PRIu64 " lost_ul=%" PRIu64
                  " lost_meas=%" PRIu64 " lost_tick=%" PRIu64 " lost_stats=%" PRIu64 " gaps_tick=%" PRIu64 " old_tb=%" PRIu64
                  " old_pl=%" PRIu64 " old_dci=%" PRIu64 " old_ul=%" PRIu64 " old_meas=%" PRIu64
                  " send_us_p50=%.0f send_us_p99=%.0f send_us_p999=%.0f send_us_max=%.1f"
                  " deliver_us_p50=%.0f deliver_us_p99=%.0f deliver_us_p999=%.0f deliver_us_max=%.1f"
                  " job_pregrid=%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64
                  " ul_gap_us=%d ul_seg_paced=%" PRIu64 " ul_jobs_q=%" PRIu64 " ul_direct=%" PRIu64 " ul_gap_min_us=%.1f"
                  " ulq_us_p50=%.0f ulq_us_p99=%.0f ulq_us_max=%.1f q_full=%" PRIu64 " q_reg=%" PRIu64 " q_barrier=%" PRIu64
                  " q_bar_max_us=%.1f q_depth_max=%" PRIu64 " q_send_err=%" PRIu64,
                  atomic_load(&f->job_ok[0]), atomic_load(&f->job_ok[1]), atomic_load(&f->job_ok[2]), atomic_load(&f->job_ok[3]),
                  atomic_load(&f->job_frames), atomic_load(&f->job_bytes), atomic_load(&f->job_rej), atomic_load(&f->job_send_err),
                  atomic_load(&f->job_seg_moved), atomic_load(&f->reg_sent), atomic_load(&f->reg_rej), atomic_load(&f->rec_pkts),
                  atomic_load(&f->rec_bytes), atomic_load(&f->rec_bad), atomic_load(&f->rec_unknown), atomic_load(&f->rec_trunc),
                  atomic_load(&f->rec_cb), atomic_load(&f->rec_tick), atomic_load(&f->rec_stats), atomic_load(&f->rec_loss_flag),
                  atomic_load(&f->rec_seq_gap), atomic_load(&f->rec_seq_lost), atomic_load(&f->rec_seq_old), pk[0], pk[1], pk[2],
                  pk[3], pk[4], pk[5], pk[6], lost[0], lost[1], lost[2], lost[3], lost[4], lost[5], lost[6], gaps[5], old[0],
                  old[1], old[2], old[3], old[4], fab_hist_pct(&f->h_send, 0.5), fab_hist_pct(&f->h_send, 0.99),
                  fab_hist_pct(&f->h_send, 0.999), atomic_load(&f->h_send.max_ns) / 1e3, fab_hist_pct(&f->h_deliver, 0.5),
                  fab_hist_pct(&f->h_deliver, 0.99), fab_hist_pct(&f->h_deliver, 0.999), atomic_load(&f->h_deliver.max_ns) / 1e3,
                  g_r ? atomic_load(&g_r->fab_pregrid_n[0]) : 0, g_r ? atomic_load(&g_r->fab_pregrid_n[1]) : 0,
                  g_r ? atomic_load(&g_r->fab_pregrid_n[2]) : 0, g_r ? atomic_load(&g_r->fab_pregrid_n[3]) : 0,
                  f->tx_on ? f->ul_gap_us : 0, atomic_load(&f->ul_seg_paced), atomic_load(&f->ul_jobs_q), atomic_load(&f->ul_direct),
                  atomic_load(&f->ul_gap_min_ns) / 1e3, fab_hist_pct(&f->h_ulq, 0.5), fab_hist_pct(&f->h_ulq, 0.99),
                  atomic_load(&f->h_ulq.max_ns) / 1e3, atomic_load(&f->q_full), atomic_load(&f->q_reg), atomic_load(&f->q_barrier),
                  atomic_load(&f->q_bar_max_ns) / 1e3, atomic_load(&f->q_depth_max), atomic_load(&f->q_send_err));
  if (g_ulown_cb && g_r && k >= 0 && k < n) {
    const re_t *e = &g_r->re;
    k += snprintf(out + k, n - k,
                  " c4a_drop_pkts=%" PRIu64 " c4a_drop_syms=%" PRIu64 " c4a_host_syms=%" PRIu64 " c4a_start=%" PRIu64 " c4a_end=%" PRIu64
                  " c4a_noend=%" PRIu64 " c4a_iq_bursts=%" PRIu64 " c4a_iq_drop=%" PRIu64,
                  atomic_load(&e->own_drop), atomic_load(&e->own_syms_drop), atomic_load(&e->own_host_syms), atomic_load(&e->own_start),
                  atomic_load(&e->own_end), atomic_load(&e->own_noend), atomic_load(&e->own_iq_bursts), atomic_load(&e->own_iq_drop));
  }
  return k;
}

/* wait until the UL sender's ring is empty (tests; the close path). Returns the items still queued (0 = drained) */
__attribute__((visibility("default"))) int ue_fab_tp_drain(int timeout_ms)
{
  fab_t *f = g_fab;
  if (!f || !f->tx_on)
    return 0;
  const int64_t t_end = fab_mono_ns() + (int64_t)timeout_ms * 1000000;
  pthread_mutex_lock(&f->q_mtx);
  while (f->q_n && fab_mono_ns() < t_end) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += 1000000;
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    pthread_cond_timedwait(&f->q_done, &f->q_mtx, &ts);
  }
  const int n = f->q_n;
  pthread_mutex_unlock(&f->q_mtx);
  return n;
}

/* close the transport (the glue's exit path; tests) */
__attribute__((visibility("default"))) void ue_fab_tp_close(void)
{
  pthread_mutex_lock(&g_fab_mtx);
  fab_t *f = g_fab;
  if (f) {
    if (f->tx_on) { /* the UL sender: send what is queued (<= 200 ms), then stop it */
      pthread_mutex_unlock(&g_fab_mtx);
      const int left = ue_fab_tp_drain(200);
      pthread_mutex_lock(&g_fab_mtx);
      if (left)
        plog("fab: %d queued UL sender items not sent at close\n", left);
      atomic_store(&f->tx_run, 0);
      pthread_mutex_lock(&f->q_mtx);
      f->q_n = 0;
      pthread_cond_broadcast(&f->q_cv);
      pthread_mutex_unlock(&f->q_mtx);
      pthread_join(f->tx_thr, NULL);
    }
    atomic_store(&f->run, 0);
    if (!rtp_on())
      pthread_join(f->rec_thr, NULL);
    char c[4096];
    ue_fab_tp_counters(c, sizeof c);
    plog("fab: transport closed: %s\n", c);
    __atomic_store_n(&g_fab, NULL, __ATOMIC_SEQ_CST);
    if (rtp_on())
      rtp_fab_quiesce(); /* g_fab is NULL now; wait until the ring thread is out of fab_packet before f is freed */
    if (f->rec_sock >= 0)
      close(f->rec_sock);
    if (f->own_sock >= 0)
      close(f->own_sock);
    free(f->fbuf);
    free(f->q);
    free(f->qbuf);
    free(f);
  }
  pthread_mutex_unlock(&g_fab_mtx);
}
