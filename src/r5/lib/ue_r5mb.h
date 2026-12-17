/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_r5mb.h: Single-writer message rings between the A53 and the R5.
 */
/* Plain C, no allocation, no libc beyond memcpy / memset, no locks, NO atomic read-modify-write instructions.
 *
 * In plain words: a ring is a row of fixed-size message boxes in memory both CPUs see. Exactly one side writes messages
 * (the producer) and moves "prod" forward; exactly one side reads them (the consumer) and moves "cons" forward. Each
 * side only ever WRITES its own index, so no lock and no atomic instruction is needed. Every message carries the time it
 * was posted (the system counter both CPUs read), so the consumer measures every hand-over's latency into a histogram.
 *
 * Memory: the R5's remoteproc carve-out (r5shm, CMA, dma_alloc_coherent). R5: MPU region Normal non-cacheable (no cache
 * maintenance on the R5). A53: /dev/mem mmap WITH O_SYNC of the carve-out = Normal-NC on arm64 (CMA is in the linear map:
 * phys_mem_access_prot -> pgprot_writecombine). Normal-NC is weakly ordered:
 *   producer: payload + header stores -> WMB -> prod store;       consumer: prod load -> RMB -> message loads;
 *   consumer: message loads (copied out) -> RMB -> cons store;    producer: cons load -> (slot reuse)
 * WMB / RMB are outer-shareable barriers on the A53 (the R5 is not in the APU's inner-shareable domain) and dmb on the
 * R5. Exclusive / atomic RMW instructions are NOT used: they are not guaranteed on Normal-NC memory between APU and RPU.
 * Indices are 32-bit (single-copy atomic on both CPUs; a 64-bit LDRD on the R5 is not). 64-bit fields inside a message
 * are protected by the prod publication (never read before prod passes them).
 *
 * Message = 24-byte header {type, flags, len, seq, t_post (64 bit, system-counter ticks), csum} + payload (<= msg - 24).
 * csum = word-wise FNV-1a over header (csum = 0) + payload: a torn / stale message is counted and skipped, never used.
 * seq = +1 per message of this ring (the consumer counts gaps). t_post = r5mb_now() at post. */
#ifndef UE_R5MB_H
#define UE_R5MB_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#ifdef __cplusplus
extern "C" {
#endif

#define R5MB_MAGIC 0x424D3552u /* "R5MB" */
#define R5MB_VERSION 1u
#define R5MB_HDR 128u          /* ring header: line P (producer) + line C (consumer) */
#define R5MB_MSG_HDR 24u

/* ------------------------------------------------------------------ platform: barriers + clock */
#if defined(R5MB_R5)
/* R5 build: Normal-NC MPU region; r5mb_now() = IOU_SCNTRS (the A53's CNTVCT source, 99.999 MHz) - provided by the fw */
#define R5MB_WMB() __asm__ volatile("dmb" ::: "memory")
#define R5MB_RMB() __asm__ volatile("dmb" ::: "memory")
uint64_t r5mb_now(void);
#elif defined(__aarch64__) && !defined(R5MB_HOSTCLOCK)
#define R5MB_WMB() __asm__ volatile("dmb oshst" ::: "memory")
#define R5MB_RMB() __asm__ volatile("dmb oshld" ::: "memory")
static inline uint64_t r5mb_now(void)
{
    uint64_t v;
    __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v)::"memory");
    return v;
}
#else
/* clock = CLOCK_MONOTONIC in 10-ns ticks (= 100 MHz, the board's system counter rate) so the histograms read the same */
#include <stdatomic.h>
#include <time.h>
#define R5MB_WMB() atomic_thread_fence(memory_order_release)
#define R5MB_RMB() atomic_thread_fence(memory_order_acquire)
static inline uint64_t r5mb_now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return ((uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec) / 10u;
}
#endif
#define R5MB_TICKS_PER_US 100u /* IOU_SCNTRS / CNTFRQ 99.999 MHz (hwh PS config; the fw reads BASE_FREQUENCY_ID) */

/* ------------------------------------------------------------------ shared layout of one ring */
typedef struct {
    /* line P: written by the producer only */
    volatile uint32_t magic, version, msg_log2, n_log2;
    volatile uint32_t prod;        /* free-running message count */
    volatile uint32_t n_post, n_full, hwm; /* producer statistics (posted, refused because full, max used) */
    uint32_t pad_p[8];
    /* line C: written by the consumer only */
    volatile uint32_t cons;        /* free-running message count */
    volatile uint32_t n_take, n_bad, n_gap; /* consumer statistics (taken, bad csum / type / len, seq gaps) */
    uint32_t pad_c[12];
} r5mb_ring_hdr_t;
_Static_assert(sizeof(r5mb_ring_hdr_t) == R5MB_HDR, "ring header = two 64-byte lines");
_Static_assert(offsetof(r5mb_ring_hdr_t, cons) == 64, "line C at +64");

typedef struct {
    uint8_t type, flags;
    uint16_t len;                  /* payload bytes */
    uint32_t seq;                  /* +1 per message of this ring */
    uint32_t t_lo, t_hi;           /* r5mb_now() at post */
    uint32_t csum;                 /* FNV-1a (word-wise) over header (csum = 0) + payload */
    uint32_t aux;                  /* free for the message type (e.g. The target absolute slot) */
} r5mb_msg_hdr_t;
_Static_assert(sizeof(r5mb_msg_hdr_t) == R5MB_MSG_HDR, "message header = 24 bytes");

static inline uint32_t r5mb_fnv(uint32_t h, const void *p, unsigned nbytes)
{
    const uint32_t *w = (const uint32_t *)p; /* payloads are 4-byte aligned in the ring; tail bytes beyond len are 0 */
    for (unsigned i = 0; i < (nbytes + 3u) / 4u; i++) {
        h ^= w[i];
        h *= 16777619u;
    }
    return h;
}

/* ------------------------------------------------------------------ latency histogram (one per hand-over) */
/* bins: 0..255 us at 1 us, then 16 octaves (256 us .. 16.7 s), the last = overflow; min / max / sum in ticks */
#define R5MB_LAT_LIN 256u
#define R5MB_LAT_BINS (R5MB_LAT_LIN + 16u)
typedef struct {
    uint32_t n, n_neg;             /* n_neg: t_take < t_post (clock mismatch: must stay 0) */
    uint32_t min_t, max_t;         /* ticks */
    uint32_t sum_lo, sum_hi;       /* ticks (64-bit split, no 64-bit RMW in shared memory) */
    uint32_t bins[R5MB_LAT_BINS];
} r5mb_lat_t;

static inline void r5mb_lat_init(r5mb_lat_t *l)
{
    memset(l, 0, sizeof *l);
    l->min_t = 0xFFFFFFFFu;
}
static inline void r5mb_lat_add(r5mb_lat_t *l, uint64_t t_post, uint64_t t_take)
{
    if (t_take < t_post) {
        l->n_neg++;
        return;
    }
    uint64_t d = t_take - t_post;
    const uint32_t dt = d > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)d;
    const uint32_t us = dt / R5MB_TICKS_PER_US;
    uint32_t b;
    if (us < R5MB_LAT_LIN) b = us;
    else {
        uint32_t o = 0, v = us >> 8;
        while (v > 1u && o < 15u) { v >>= 1; o++; }
        b = R5MB_LAT_LIN + o;
    }
    l->bins[b]++;
    l->n++;
    if (dt < l->min_t) l->min_t = dt;
    if (dt > l->max_t) l->max_t = dt;
    const uint32_t s = l->sum_lo + dt;
    l->sum_hi += s < l->sum_lo;
    l->sum_lo = s;
}
/* percentile p (0..1000 = per mille) in us (upper edge of the bin; octave bins report their upper edge) */
static inline uint32_t r5mb_lat_pct(const r5mb_lat_t *l, uint32_t permille)
{
    if (!l->n) return 0;
    const uint64_t want = ((uint64_t)l->n * permille + 999u) / 1000u;
    uint64_t acc = 0;
    for (uint32_t b = 0; b < R5MB_LAT_BINS; b++) {
        acc += l->bins[b];
        if (acc >= want) return b < R5MB_LAT_LIN ? b + 1u : (256u << (b - R5MB_LAT_LIN + 1u));
    }
    return 0xFFFFFFFFu;
}

/* ------------------------------------------------------------------ producer */
typedef struct {
    r5mb_ring_hdr_t *h;
    uint8_t *msgs;
    uint32_t n, msg, p, c_cache, seq;
} r5mb_tx_t;

/* the ring's OWNER-side init (the side that creates the layout; here the R5 at boot, or a test): zeroes header + boxes */
static inline void r5mb_ring_format(void *base, unsigned msg_log2, unsigned n_log2)
{
    r5mb_ring_hdr_t *h = (r5mb_ring_hdr_t *)base;
    memset(base, 0, R5MB_HDR + ((size_t)1u << (msg_log2 + n_log2)));
    h->msg_log2 = msg_log2;
    h->n_log2 = n_log2;
    h->version = R5MB_VERSION;
    R5MB_WMB();
    h->magic = R5MB_MAGIC;
    R5MB_WMB();
}
static inline size_t r5mb_ring_bytes(unsigned msg_log2, unsigned n_log2) { return R5MB_HDR + ((size_t)1u << (msg_log2 + n_log2)); }

/* attach (either side): 0 = ok, -1 = not formatted / wrong version */
static inline int r5mb_ring_ok(const void *base)
{
    const r5mb_ring_hdr_t *h = (const r5mb_ring_hdr_t *)base;
    return h->magic == R5MB_MAGIC && h->version == R5MB_VERSION && h->msg_log2 >= 6u && h->msg_log2 <= 12u && h->n_log2 <= 12u ? 0 : -1;
}
static inline int r5mb_tx_attach(r5mb_tx_t *t, void *base)
{
    if (r5mb_ring_ok(base)) return -1;
    t->h = (r5mb_ring_hdr_t *)base;
    t->msgs = (uint8_t *)base + R5MB_HDR;
    t->n = 1u << t->h->n_log2;
    t->msg = 1u << t->h->msg_log2;
    t->p = t->h->prod;     /* a producer re-attaching continues (restart: the layout owner re-formats instead) */
    t->seq = t->p;
    t->c_cache = t->h->cons;
    return 0;
}
/* claim the next box: payload pointer (len <= max_len()) or NULL = full (counted n_full; JOB class: the caller drops it) */
static inline uint32_t r5mb_tx_max_len(const r5mb_tx_t *t) { return t->msg - R5MB_MSG_HDR; }
static inline void *r5mb_tx_claim(r5mb_tx_t *t)
{
    if (t->p - t->c_cache >= t->n) {
        t->c_cache = t->h->cons;
        R5MB_RMB(); /* the consumer's cons store came after its last read of the box we will reuse */
        if (t->p - t->c_cache >= t->n) {
            t->h->n_full++;
            return NULL;
        }
    }
    return t->msgs + (size_t)(t->p & (t->n - 1u)) * t->msg + R5MB_MSG_HDR;
}
/* publish the claimed box (payload already written into it): returns the message's seq */
static inline uint32_t r5mb_tx_post(r5mb_tx_t *t, unsigned type, unsigned len, uint32_t aux)
{
    uint8_t *box = t->msgs + (size_t)(t->p & (t->n - 1u)) * t->msg;
    r5mb_msg_hdr_t *m = (r5mb_msg_hdr_t *)box;
    if (len > t->msg - R5MB_MSG_HDR) len = t->msg - R5MB_MSG_HDR; /* never past the box (caller bug; csum still covers it) */
    if (len & 3u) memset(box + R5MB_MSG_HDR + len, 0, 4u - (len & 3u)); /* fnv is word-wise */
    const uint64_t now = r5mb_now();
    r5mb_msg_hdr_t h;
    h.type = (uint8_t)type, h.flags = 0, h.len = (uint16_t)len, h.seq = t->seq, h.t_lo = (uint32_t)now, h.t_hi = (uint32_t)(now >> 32);
    h.csum = 0, h.aux = aux;
    h.csum = r5mb_fnv(r5mb_fnv(2166136261u, &h, sizeof h), box + R5MB_MSG_HDR, len);
    memcpy(m, &h, sizeof h);
    R5MB_WMB(); /* box (payload + header) before prod */
    t->p++;
    t->seq++;
    t->h->prod = t->p;
    const uint32_t used = t->p - t->c_cache;
    if (used > t->h->hwm) t->h->hwm = used;
    t->h->n_post++;
    return h.seq;
}

/* ------------------------------------------------------------------ consumer */
typedef struct {
    r5mb_ring_hdr_t *h;
    const uint8_t *msgs;
    uint32_t n, msg, c, p_cache, seq;
    int seq_valid;
    r5mb_lat_t lat;                /* the hand-over's latency (consumer's private copy; exported by the owner) */
} r5mb_rx_t;

static inline int r5mb_rx_attach(r5mb_rx_t *r, void *base)
{
    if (r5mb_ring_ok(base)) return -1;
    r->h = (r5mb_ring_hdr_t *)base;
    r->msgs = (const uint8_t *)base + R5MB_HDR;
    r->n = 1u << r->h->n_log2;
    r->msg = 1u << r->h->msg_log2;
    r->c = r->h->cons;
    r->p_cache = r->c;
    r->seq_valid = 0;
    r5mb_lat_init(&r->lat);
    return 0;
}
/* take the next message: copies header + payload (<= cap bytes) into the caller's memory (pointer-lifetime rule: never
   keep a ring pointer), releases the box, returns the payload length; -1 = empty; -2 = a bad box (csum / len) was skipped
   (counted, released). Latency: t_take - t_post into r->lat. */
static inline int r5mb_rx_take(r5mb_rx_t *r, r5mb_msg_hdr_t *hdr, void *payload, unsigned cap)
{
    if (r->c == r->p_cache) {
        r->p_cache = r->h->prod;
        R5MB_RMB(); /* prod before the box */
        if (r->c == r->p_cache) return -1;
    }
    const uint64_t t_take = r5mb_now();
    const uint8_t *box = r->msgs + (size_t)(r->c & (r->n - 1u)) * r->msg;
    memcpy(hdr, box, sizeof *hdr);
    int rc;
    if (hdr->len > r->msg - R5MB_MSG_HDR || hdr->len > cap) rc = -2;
    else {
        memcpy(payload, box + R5MB_MSG_HDR, hdr->len);
        r5mb_msg_hdr_t h0 = *hdr;
        h0.csum = 0;
        rc = r5mb_fnv(r5mb_fnv(2166136261u, &h0, sizeof h0), box + R5MB_MSG_HDR, hdr->len) == hdr->csum ? (int)hdr->len : -2;
    }
    R5MB_RMB(); /* every read of the box before the cons store that frees it */
    r->c++;
    r->h->cons = r->c;
    if (rc == -2) {
        r->h->n_bad++;
        r->seq_valid = 0; /* counted as bad, not again as a gap: re-sync the seq check on the next good message */
        return -2;
    }
    if (r->seq_valid && hdr->seq != r->seq) r->h->n_gap++;
    r->seq = hdr->seq + 1u;
    r->seq_valid = 1;
    r->h->n_take++;
    r5mb_lat_add(&r->lat, ((uint64_t)hdr->t_hi << 32) | hdr->t_lo, t_take);
    return rc;
}
/* messages waiting (consumer view; reads prod) */
static inline uint32_t r5mb_rx_pending(r5mb_rx_t *r)
{
    r->p_cache = r->h->prod;
    R5MB_RMB();
    return r->p_cache - r->c;
}

/* ------------------------------------------------------------------ statistics export (seqlock, single writer) */
/* the owner of a private struct (e.g. a latency histogram) publishes a copy into shared memory; readers retry while
   the sequence is odd or changed. Plain stores only. */
typedef struct {
    volatile uint32_t seq;
    uint32_t len;
} r5mb_export_hdr_t;
static inline void r5mb_export(void *dst, const void *src, uint32_t len)
{
    r5mb_export_hdr_t *e = (r5mb_export_hdr_t *)dst;
    const uint32_t s = e->seq;
    e->seq = s + 1u;
    R5MB_WMB();
    memcpy((uint8_t *)dst + sizeof *e, src, len);
    e->len = len;
    R5MB_WMB();
    e->seq = s + 2u;
}
static inline int r5mb_import(const void *src, void *dst, uint32_t cap, int tries)
{
    const r5mb_export_hdr_t *e = (const r5mb_export_hdr_t *)src;
    while (tries-- > 0) {
        const uint32_t s0 = e->seq;
        R5MB_RMB();
        if (s0 & 1u) continue;
        const uint32_t len = e->len < cap ? e->len : cap;
        memcpy(dst, (const uint8_t *)src + sizeof *e, len);
        R5MB_RMB();
        if (e->seq == s0) return (int)len;
    }
    return -1;
}

#ifdef __cplusplus
}
#endif
#endif
