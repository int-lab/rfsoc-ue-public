/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_ts.h: Optional time-stamp log of the Ethernet link.
 */
#include <ifaddrs.h>
#include <linux/errqueue.h>
#include <linux/net_tstamp.h>
#include <linux/sockios.h>
#include <net/if.h>
#include <sys/ioctl.h>

typedef struct {
  _Atomic uint8_t kind; /* 0 = slot free / not yet written; set last */
  uint8_t sub;
  uint16_t bn, bi, aux;
  int64_t bts; /* board counter */
  int64_t hw;  /* packets: NIC hardware stamp, ns (adapter clock); READ / GET: clock-model offset (samples) */
  int64_t sw;  /* packets: kernel software stamp, ns (CLOCK_REALTIME); READ: nsamps; GET: 0 */
  int64_t um;  /* CLOCK_MONOTONIC ns of the host event (RX thread after recvmmsg; OAI thread in read / re_get) */
  int64_t m;   /* packets: CLOCK_REALTIME ns at the same moment; READ / GET: clock-model counter now (-1 invalid) */
} ts_rec_t;
_Static_assert(sizeof(ts_rec_t) == 48, "ts_rec_t");

enum { TSK_REDL0 = 1, TSK_STATUS = 2, TSK_IQB = 3, TSK_READ = 4, TSK_GET = 5, TSK_OTHER = 6, TSK_MISS = 7 };
#define TS_RING (1u << 20)

static struct {
  _Atomic int on;
  char ifname[IF_NAMESIZE];
  struct hwtstamp_config old;
  bool restore;
  int hw_ok;
  ts_rec_t *ring;
  _Atomic uint64_t head, tail, drops, written;
  FILE *f;
  pthread_t thr;
  _Atomic int run;
  int64_t iq_last_k;
  _Atomic int get_last;
} g_ts;

static inline uint64_t rt_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}

static inline void ts_put(uint8_t kind, uint8_t sub, uint16_t bn, uint16_t bi, uint16_t aux, int64_t bts, int64_t hw,
                          int64_t sw, int64_t um, int64_t m)
{
  uint64_t h = atomic_fetch_add(&g_ts.head, 1);
  if (h - atomic_load(&g_ts.tail) >= TS_RING) {
    atomic_fetch_add(&g_ts.drops, 1);
    return; /* the slot stays reserved but never written: the writer skips it after a while (see ts_thread) */
  }
  ts_rec_t *x = &g_ts.ring[h & (TS_RING - 1)];
  x->sub = sub, x->bn = bn, x->bi = bi, x->aux = aux, x->bts = bts, x->hw = hw, x->sw = sw, x->um = um, x->m = m;
  atomic_store_explicit(&x->kind, kind, memory_order_release);
}

static void *ts_thread(void *arg)
{
  (void)arg;
  pthread_setname_np(pthread_self(), "rfsoc_ts");
  cpu_set_t cs; /* never on the isolated CPUs */
  CPU_ZERO(&cs);
  for (int c = 0; c < 8; c++)
    CPU_SET(c, &cs);
  pthread_setaffinity_np(pthread_self(), sizeof cs, &cs);
  int idle = 0;
  for (;;) {
    bool running = atomic_load(&g_ts.run);
    uint64_t t = atomic_load(&g_ts.tail), h = atomic_load(&g_ts.head);
    while (t < h) {
      ts_rec_t *x = &g_ts.ring[t & (TS_RING - 1)];
      uint8_t k = atomic_load_explicit(&x->kind, memory_order_acquire);
      if (!k) { /* reserved, not written yet (or dropped on a full ring): wait a little, then skip */
        if (++idle < 20 && running)
          break;
      } else {
        fwrite(x, sizeof *x, 1, g_ts.f);
        atomic_fetch_add(&g_ts.written, 1);
      }
      idle = 0;
      atomic_store_explicit(&x->kind, 0, memory_order_relaxed);
      atomic_store(&g_ts.tail, ++t);
    }
    if (!running && t >= atomic_load(&g_ts.head))
      break;
    usleep(20000);
  }
  fflush(g_ts.f);
  return NULL;
}

/* rfsoc_start, after the RX socket is bound and before the stream starts */
static void ts_init(rfsoc_t *r)
{
  if (!r->ts_log)
    return;
  g_ts.ring = calloc(TS_RING, sizeof(ts_rec_t)); /* g_ts.on is set last: the RX thread already runs */
  g_ts.f = fopen(r->ts_file, "wb");
  if (!g_ts.ring || !g_ts.f) {
    plog("TS: cannot open %s or allocate the ring (%s): time stamps off\n", r->ts_file, strerror(errno));
    r->ts_log = 0;
    return;
  }
  memset(g_ts.ring, 0, TS_RING * sizeof(ts_rec_t)); /* pre-fault */
  g_ts.iq_last_k = -1;
  g_ts.get_last = -1;
  /* the interface that carries bind_ip */
  struct ifaddrs *ifa0 = NULL;
  in_addr_t want = inet_addr(r->bind_ip);
  if (!getifaddrs(&ifa0)) {
    for (struct ifaddrs *a = ifa0; a; a = a->ifa_next)
      if (a->ifa_addr && a->ifa_addr->sa_family == AF_INET && ((struct sockaddr_in *)a->ifa_addr)->sin_addr.s_addr == want) {
        snprintf(g_ts.ifname, sizeof g_ts.ifname, "%s", a->ifa_name);
        break;
      }
    freeifaddrs(ifa0);
  }
  struct ifreq ifr;
  memset(&ifr, 0, sizeof ifr);
  snprintf(ifr.ifr_name, sizeof ifr.ifr_name, "%s", g_ts.ifname);
  struct hwtstamp_config cfg = {0};
  ifr.ifr_data = (char *)&cfg;
  if (g_ts.ifname[0] && !ioctl(r->rx_sock, SIOCGHWTSTAMP, &ifr)) {
    g_ts.old = cfg;
    if (cfg.rx_filter != HWTSTAMP_FILTER_ALL) {
      cfg.rx_filter = HWTSTAMP_FILTER_ALL;
      if (!ioctl(r->rx_sock, SIOCSHWTSTAMP, &ifr)) {
        g_ts.restore = true;
        g_ts.hw_ok = cfg.rx_filter == HWTSTAMP_FILTER_ALL;
      } else
        plog("TS: SIOCSHWTSTAMP on %s refused (%s): software stamps only\n", g_ts.ifname, strerror(errno));
    } else
      g_ts.hw_ok = 1;
  } else
    plog("TS: SIOCGHWTSTAMP on '%s' failed (%s): software stamps only\n", g_ts.ifname, strerror(errno));
  int fl = SOF_TIMESTAMPING_RX_HARDWARE | SOF_TIMESTAMPING_RAW_HARDWARE | SOF_TIMESTAMPING_RX_SOFTWARE |
           SOF_TIMESTAMPING_SOFTWARE;
  if (setsockopt(r->rx_sock, SOL_SOCKET, SO_TIMESTAMPING, &fl, sizeof fl))
    plog("TS: SO_TIMESTAMPING refused (%s)\n", strerror(errno));
  plog("TS: ts_log %d -> %s; interface %s, hwtstamp rx_filter was %d, now %s (hardware stamps %s)\n", r->ts_log,
       r->ts_file, g_ts.ifname[0] ? g_ts.ifname : "?", g_ts.old.rx_filter, g_ts.restore ? "ALL (restored at the end)" : "unchanged",
       g_ts.hw_ok ? "on" : "OFF");
  atomic_store(&g_ts.run, 1);
  pthread_create(&g_ts.thr, NULL, ts_thread, NULL);
  atomic_thread_fence(memory_order_seq_cst);
  g_ts.on = r->ts_log;
}

static void ts_end(rfsoc_t *r)
{
  if (!g_ts.on)
    return;
  atomic_store(&g_ts.run, 0);
  pthread_join(g_ts.thr, NULL);
  fclose(g_ts.f);
  if (g_ts.restore) {
    struct ifreq ifr;
    memset(&ifr, 0, sizeof ifr);
    snprintf(ifr.ifr_name, sizeof ifr.ifr_name, "%s", g_ts.ifname);
    ifr.ifr_data = (char *)&g_ts.old;
    int e = ioctl(r->rx_sock, SIOCSHWTSTAMP, &ifr);
    plog("TS: hwtstamp of %s restored to rx_filter %d: %s\n", g_ts.ifname, g_ts.old.rx_filter, e ? strerror(errno) : "ok");
  }
  plog("TS: %" PRIu64 " records written, %" PRIu64 " dropped (ring full)\n", atomic_load(&g_ts.written),
       atomic_load(&g_ts.drops));
}

/* RX thread, one received packet (i of n in this recvmmsg batch); tu = CLOCK_MONOTONIC after the call, tr = REALTIME */
static inline void ts_rx(rfsoc_t *r, struct msghdr *mh, int i, int n, const uint8_t *b, unsigned len, uint64_t tu,
                         uint64_t tr)
{
  if (len < UQ1_HDR_LEN)
    return;
  uq1_hdr_t h;
  memcpy(&h, b, sizeof h);
  uint8_t kind = 0, sub = 0;
  uint16_t aux = 0;
  if (h.type == UQ1_T_RE_DL) {
    int sym = (h.aux0 >> 15) & 15;
    if (sym == 0 || g_ts.on >= 2) {
      kind = sym == 0 ? TSK_REDL0 : TSK_OTHER;
      sub = (uint8_t)(((h.aux1 & 0xffff) ? 1 : 0) | (((h.aux0 >> 10) & 31) << 1) | (sym == 0 ? 0 : 0x80));
      aux = (uint16_t)((h.aux0 & 1023) | (sym << 11));
    }
  } else if (h.type == UQ1_T_STATUS)
    kind = TSK_STATUS;
  else if (h.type == UQ1_T_RX_IQ) {
    if (atomic_load(&r->started)) {
      int64_t k = ((int64_t)h.ts + h.nsamps - 1 - r->first_ts) / 61440;
      if (k != g_ts.iq_last_k) {
        kind = TSK_IQB;
        g_ts.iq_last_k = k;
      } else if (g_ts.on >= 2)
        kind = TSK_OTHER;
      aux = h.nsamps;
    }
  } else if (g_ts.on >= 2)
    kind = TSK_OTHER;
  if (!kind)
    return;
  int64_t hw = 0, sw = 0;
  for (struct cmsghdr *cm = CMSG_FIRSTHDR(mh); cm; cm = CMSG_NXTHDR(mh, cm))
    if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SO_TIMESTAMPING) {
      struct scm_timestamping st;
      memcpy(&st, CMSG_DATA(cm), sizeof st);
      sw = (int64_t)st.ts[0].tv_sec * 1000000000ll + st.ts[0].tv_nsec;
      hw = (int64_t)st.ts[2].tv_sec * 1000000000ll + st.ts[2].tv_nsec;
    }
  ts_put(kind, sub, (uint16_t)n, (uint16_t)i, aux, (int64_t)h.ts, hw, sw, (int64_t)tu, (int64_t)tr);
}

static inline int64_t ts_model(rfsoc_t *r, uint64_t tu)
{
  return atomic_load(&r->clk_valid) ? host_samps(r, tu) + atomic_load(&r->clk_off) : -1;
}

/* trx_read returns (OAI's UE thread) */
static inline void ts_read(rfsoc_t *r, int64_t ts0, int nsamps)
{
  if (!g_ts.on)
    return;
  uint64_t tu = now_ns();
  ts_put(TSK_READ, (uint8_t)r->re.state, 0, 0, 0, ts0, atomic_load(&r->clk_off), nsamps, (int64_t)tu, ts_model(r, tu));
}

/* first re_get of a slot (OAI's nr_slot_fep; any thread) */
static inline void ts_get(rfsoc_t *r, int frame, int slot, int symbol, int64_t wts)
{
  if (!g_ts.on)
    return;
  int key = ((frame & 1023) << 5) | slot;
  if (atomic_exchange(&g_ts.get_last, key) == key)
    return;
  uint64_t tu = now_ns();
  ts_put(TSK_GET, (uint8_t)symbol, 0, 0, (uint16_t)key, wts, atomic_load(&r->clk_off), 0, (int64_t)tu, ts_model(r, tu));
}

/* re_get found no complete symbol (OAI zero-fills it): one record per missing symbol */
static inline void ts_miss(rfsoc_t *r, int frame, int slot, int symbol)
{
  if (!g_ts.on)
    return;
  uint64_t tu = now_ns();
  ts_put(TSK_MISS, (uint8_t)symbol, 0, 0, (uint16_t)(((frame & 1023) << 5) | slot), 0, atomic_load(&r->clk_off), 0,
         (int64_t)tu, ts_model(r, tu));
}
