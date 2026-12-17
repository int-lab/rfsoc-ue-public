/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ring_sw.c: Software side of the shared-memory rings: implementation.
 */
#define _POSIX_C_SOURCE 200809L
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include "ring_sw.h"

#if defined(RING_SW_TEST)
void (*ring_hook_inval)(const void *p, size_t n);
void (*ring_hook_clean)(const void *p, size_t n);
void (*ring_hook_barrier)(int kind);
uint32_t (*ring_hook_mmio_rd)(volatile const uint32_t *a);
void (*ring_hook_mmio_wr)(volatile uint32_t *a, uint32_t v);
#endif

static inline uint16_t ld16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t ld32(const uint8_t *p) { return ld16(p) | ((uint32_t)ld16(p + 2) << 16); }
static inline uint64_t ld64(const uint8_t *p) { return ld32(p) | ((uint64_t)ld32(p + 4) << 32); }
static inline void st16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void st32(uint8_t *p, uint32_t v) { st16(p, (uint16_t)v); st16(p + 2, (uint16_t)(v >> 16)); }
static inline void st64(uint8_t *p, uint64_t v) { st32(p, (uint32_t)v); st32(p + 4, (uint32_t)(v >> 32)); }

/* ------------------------------------------------------------------ board -> software */
void ring_rx_init(ring_rx_t *r, const void *slots, const void *desc, uint32_t n, volatile const uint32_t *prod,
                  volatile uint32_t *cons, unsigned k_pub)
{
    memset(r, 0, sizeof *r);
    r->slots = (const uint8_t *)slots, r->desc = (const uint8_t *)desc, r->n = n, r->prod = prod, r->cons = cons;
    r->k_pub = k_pub ? k_pub : 1;
    r->c = r->c_pub = RING_RD(cons);
}

unsigned ring_rx_drain(ring_rx_t *r, ring_rx_fn fn, void *ctx, unsigned max)
{
    const uint32_t p = RING_RD(r->prod);
    RING_DMB_LD();                                     /* nothing below is read before prod */
    unsigned k = 0;
    while (r->c != p && (max == 0 || k < max)) {
        const uint32_t s = r->c & (r->n - 1);
        const uint8_t *d = r->desc + (size_t)s * RING_DESC_B, *f = r->slots + (size_t)s * RING_SLOT_B;
        RING_INVAL(d, RING_DESC_B);
        ring_frame_t fr;
        fr.len = ld16(d), fr.flags = ld16(d + 2), fr.seq = ld32(d + 4), fr.t_pl = ld64(d + 8);
        fr.frame = f, fr.gap = 0, fr.lost = 0;
        if (fr.len == 0 || fr.len > RING_MAX_LEN) { r->bad_desc++; fr.len = 0; }
        else RING_INVAL(f, fr.len);
        if (fr.flags & RING_DF_DROP_BEFORE) { fr.gap = 1; r->drop_before++; }
        if (r->seq_valid && fr.seq != r->exp_seq) { fr.gap = 1; fr.lost = fr.seq - r->exp_seq; r->seq_lost += fr.lost; }
        if (fr.gap) r->gaps++;
        r->exp_seq = fr.seq + 1, r->seq_valid = 1;
        if (fr.len) fn(ctx, &fr);
        r->c++, r->frames++, k++;
        if (r->c - r->c_pub >= r->k_pub) { RING_WR(r->cons, r->c); r->c_pub = r->c; }   /* only past returned handlers */
    }
    if (r->c != r->c_pub) { RING_WR(r->cons, r->c); r->c_pub = r->c; }
    return k;
}

int ring_udp(const uint8_t *f, unsigned len, uint16_t *dport, const uint8_t **pl, unsigned *plen)
{
    if (len < 42 || f[12] != 0x08 || f[13] != 0x00 || (f[14] >> 4) != 4 || f[23] != 17) return -1;
    const unsigned ihl = (f[14] & 15) * 4u, uo = 14 + ihl;
    if (ihl < 20 || len < uo + 8) return -1;
    const unsigned ul = (unsigned)(f[uo + 4] << 8 | f[uo + 5]);
    if (ul < 8 || uo + ul > len) return -1;
    *dport = (uint16_t)(f[uo + 2] << 8 | f[uo + 3]);
    *pl = f + uo + 8, *plen = ul - 8;
    return 0;
}

/* ------------------------------------------------------------------ TB completeness */
void ring_tb_init(ring_tb_t *t, ring_tb_fn deliver, void *ctx)
{
    memset(t, 0, sizeof *t);
    t->deliver = deliver, t->ctx = ctx;
}
static void tb_drop(ring_tb_ent_t *e) { free(e->buf); e->buf = NULL; e->used = 0; }
void ring_tb_free(ring_tb_t *t)
{
    for (int i = 0; i < RING_TB_PEND; i++) if (t->e[i].used) tb_drop(&t->e[i]);
}
/* A RING_GAP: frames were lost here. Whether a TB lost a segment is decided at the next payload packet by the UQ1
 * per-type seq of TB payload packets (ue_recmux counts them separately, +1 per packet): a jump = a payload packet was
 * lost, and every TB whose record came BEFORE the gap is partial (a payload never precedes its record, so TBs opened
 * after the gap are intact). Without a payload seq reference yet, the gap alone condemns the older TBs. The 30
 * 000-frame bench showed 150 needless partials from other frames' drops. */
void ring_tb_gap(ring_tb_t *t)
{
    t->gen++;
    t->gap_pending = 1;
    t->b1 = 0;
}
static uint32_t bits(const uint8_t *b, unsigned hi, unsigned lo)     /* little-endian bit field of a record beat */
{
    uint32_t v = 0;
    for (unsigned k = hi + 1; k-- > lo;) v = (v << 1) | ((b[k >> 3] >> (k & 7)) & 1);
    return v;
}
void ring_tb_msg(ring_tb_t *t, const uint8_t *uq, unsigned ulen)
{
    if (ulen < RING_UQ1_HDR || ld16(uq) != RING_UQ1_MAGIC || uq[3] != RING_T_TB_REC) return;
    const unsigned flags = ld16(uq + 4), nb = 4u * ld16(uq + 6);
    if (RING_UQ1_HDR + nb > ulen) return;
    const uint8_t *pl = uq + RING_UQ1_HDR;
    if (!(flags & RING_F_PAYLOAD)) {
        t->b1 = 0;                                      /* ue_recmux 1.1+: a record packet starts with a record */
        for (unsigned o = 0; o + 32 <= nb; o += 32) {
            const uint8_t *b = pl + o;
            if (t->b1) { t->b1 = 0; continue; }
            const unsigned kind = b[0] & 3;
            if (kind == 1) {
                const int ack = !((b[70 >> 3] >> (70 & 7)) & 1);
                const uint32_t len = bits(b, 138, 119), h = bits(b, 48, 17);
                t->tb_rec++;
                if (ack && len) {
                    int k = -1;
                    for (int i = 0; i < RING_TB_PEND; i++) if (t->e[i].used && t->e[i].handle == h) { k = i; break; }
                    if (k >= 0) { t->ring_tb_partial++; tb_drop(&t->e[k]); }          /* an older one never finished */
                    for (int i = 0; i < RING_TB_PEND && k < 0; i++) if (!t->e[i].used) k = i;
                    if (k < 0) { t->tb_overflow++; }
                    else {
                        ring_tb_ent_t *e = &t->e[k];
                        e->used = 1, e->handle = h, e->len = len, e->got = 0, e->gen = t->gen;
                        e->buf = t->count_only ? NULL : (uint8_t *)malloc(len + 4);
                        if (!e->buf && !t->count_only) { e->used = 0; t->tb_overflow++; }
                    }
                }
            }
            t->b1 = kind == 1 || kind == 3;
        }
        return;
    }
    /* a payload segment: aux0 = offset, aux1 = handle; bytes = nb (the last one padded to 4) */
    const uint32_t off = ld32(uq + 12), h = ld32(uq + 24), pseq = ld32(uq + 8);
    const int lost = t->pay_seq_valid ? pseq != t->pay_seq + 1 : t->gap_pending;
    if (lost) {
        for (int i = 0; i < RING_TB_PEND; i++)
            if (t->e[i].used && (!t->gap_pending || t->e[i].gen != t->gen)) { t->ring_tb_partial++; tb_drop(&t->e[i]); }
        t->pay_lost++;
    }
    t->gap_pending = 0, t->pay_seq = pseq, t->pay_seq_valid = 1;
    ring_tb_ent_t *e = NULL;
    for (int i = 0; i < RING_TB_PEND; i++) if (t->e[i].used && t->e[i].handle == h) { e = &t->e[i]; break; }
    if (!e) { t->tb_orphan++; return; }                 /* its record was lost (or it was dropped as partial) */
    if (off != e->got) { t->ring_tb_partial++; tb_drop(e); return; }   /* a missing / repeated segment */
    unsigned n = nb;
    if (e->got + n > e->len) n = e->len - e->got;       /* padding of the last segment */
    if (!t->count_only) memcpy(e->buf + e->got, pl, n);  /* copy out: the ring slot is reused after the handler */
    e->got += n;
    if (e->got >= e->len) {
        t->tb_done++;
        if (t->deliver && !t->count_only) t->deliver(t->ctx, e->handle, e->buf, e->len);
        tb_drop(e);
    }
}

/* ------------------------------------------------------------------ software -> board */
void ring_hdr_template(uint8_t h[42], const uint8_t board_mac[6], const uint8_t host_mac[6], uint32_t board_ip,
                       uint32_t host_ip, uint16_t board_port, uint16_t host_port)
{
    memset(h, 0, 42);
    memcpy(h, board_mac, 6), memcpy(h + 6, host_mac, 6);
    h[12] = 0x08, h[13] = 0x00;
    h[14] = 0x45, h[20] = 0x40, h[22] = 64, h[23] = 17;          /* DF, TTL 64, UDP (as u9_build_hdr) */
    for (int k = 0; k < 4; k++) h[26 + k] = (uint8_t)(host_ip >> (24 - 8 * k)), h[30 + k] = (uint8_t)(board_ip >> (24 - 8 * k));
    h[34] = (uint8_t)(host_port >> 8), h[35] = (uint8_t)host_port, h[36] = (uint8_t)(board_port >> 8), h[37] = (uint8_t)board_port;
}

void ring_tx_init(ring_tx_t *t, void *slots, void *desc, uint32_t n, volatile uint32_t *prod,
                  volatile const uint32_t *cons, const uint8_t hdr[42])
{
    memset(t, 0, sizeof *t);
    t->slots = (uint8_t *)slots, t->desc = (uint8_t *)desc, t->n = n, t->prod = prod, t->cons = cons;
    memcpy(t->hdr, hdr, 42);
    t->wait_us = 200;
    t->p = RING_RD(prod);
    t->c_cache = RING_RD(cons);
}

static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}

int ring_tx_send(ring_tx_t *t, const uint8_t *udp, unsigned plen, int cls, uint64_t stamp)
{
    const unsigned len = 42 + plen;
    if (len > RING_MAX_LEN) return -3;
    if (t->p - t->c_cache >= t->n) {
        t->c_cache = RING_RD(t->cons);
        if (t->p - t->c_cache >= t->n) {
            if (cls == RING_TXC_JOB) { t->tx_full_job++; return -1; }   /* the slot's job is late / missing, as a lost UDP packet */
            if (cls == RING_TXC_KA) { t->tx_full_ka++; return -1; }
            t->tx_full_wait++;                                           /* CFG: bounded wait, then a visible error */
            uint64_t (*now)(void) = t->now_ns ? t->now_ns : mono_ns;
            const uint64_t t0 = now();
            do t->c_cache = RING_RD(t->cons);
            while (t->p - t->c_cache >= t->n && now() - t0 < (uint64_t)t->wait_us * 1000u);
            if (t->p - t->c_cache >= t->n) { t->tx_full_err++; return -2; }
        }
    }
    const uint32_t s = t->p & (t->n - 1);
    uint8_t *f = t->slots + (size_t)s * RING_SLOT_B, *d = t->desc + (size_t)s * RING_DESC_B;
    memcpy(f, t->hdr, 42);
    const unsigned ipl = 28 + plen, ul = 8 + plen;
    f[16] = (uint8_t)(ipl >> 8), f[17] = (uint8_t)ipl;
    uint32_t sum = 0;
    for (int k = 14; k < 34; k += 2) sum += (k == 24) ? 0 : (uint32_t)(f[k] << 8 | f[k + 1]);
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    sum = ~sum & 0xFFFF;
    f[24] = (uint8_t)(sum >> 8), f[25] = (uint8_t)sum;
    f[38] = (uint8_t)(ul >> 8), f[39] = (uint8_t)ul, f[40] = 0, f[41] = 0;
    memcpy(f + 42, udp, plen);
    st16(d, (uint16_t)len), st16(d + 2, 0), st32(d + 4, t->seq), st64(d + 8, stamp);
    RING_CLEAN(f, len);
    RING_CLEAN(d, RING_DESC_B);
#if defined(RING_SW_R5)
    RING_DSB();
    (void)*(volatile const uint32_t *)(d + 12);        /* read-back of the descriptor's last word */
#endif
    RING_DSB();                                        /* frame + descriptor in DDR before prod (two paths, no order) */
    t->p++, t->seq++, t->frames++;
    RING_WR(t->prod, t->p);
    return 0;
}
