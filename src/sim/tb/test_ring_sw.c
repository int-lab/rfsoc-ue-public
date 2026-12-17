/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * test_ring_sw.c: Test of the software side of the rings (ring_sw.c) against a model of the fabric side.
 */
/* Every cache / barrier / MMIO operation goes through the RING_SW_TEST hooks, which log them, so the rules are
 * checked as rules: (1) board -> software: frames delivered byte-exact and in order; every byte a handler is given
 * (frame) and the descriptor it came from were invalidated AFTER the prod read and a dmb ld; RING_GAP on drops. (2)
 * pointer lifetime: inside the handler the "core" keeps writing into every slot software has released; the frame
 * being handled must stay intact (catches cons written before the handler returns); copies survive slot reuse, kept
 * pointers do not (control: TEST_KEEPPTR must FAIL). (3) a seq jump without DROP_BEFORE (an overrun) is a RING_GAP
 * with the right lost count. (4) software -> board: the reference writer's frames read by the ue_ringr model = the
 * frames ue_rxp expects (header template, IPv4 length / checksum, UDP length); before every prod write the frame and
 * descriptor were cleaned (dc cvac) and a dsb followed the last clean; full-ring classes: JOB dropped, KA dropped,
 * CFG waits <= 200 us then errors (and succeeds if the consumer frees a slot during the wait). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ring_sw.h"
#include "ring_model.h"

static long fails = 0;
#define FAIL(...) do { fails++; if (fails < 20) { printf("FAIL "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static uint32_t rs = 3;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

#define MEMB (4u << 20)
static uint8_t *mem;
static const uint64_t BA = 0x100000, DA = 0x0F0000;

/* ---------------------------------------------------------------- hook log */
typedef struct { const uint8_t *p; size_t n; } rng_t;
static rng_t inv[64]; static int ninv = 0, after_prod = 0, dmb_after_prod = 0;
static rng_t cln[64]; static int ncln = 0, dsb_after_clean = 0;
static volatile uint32_t *prod_reg_w = NULL;     /* the producer's prod register (test 4) */
static volatile const uint32_t *prod_reg_r = NULL; /* the consumer's prod register (tests 1-3) */
static void (*on_cons_rd)(void) = NULL;
static volatile const uint32_t *cons_reg_r = NULL;
static void h_inval(const void *p, size_t n) { if (!dmb_after_prod) FAIL("invalidate before dmb ld after the prod read"); if (ninv < 64) inv[ninv++] = (rng_t){p, n}; }
static void h_clean(const void *p, size_t n) { if (ncln < 64) cln[ncln++] = (rng_t){p, n}; dsb_after_clean = 0; }
static void h_bar(int k) { if (k == 0 && after_prod) dmb_after_prod = 1; if (k == 1) dsb_after_clean = 1; }
static uint32_t h_rd(volatile const uint32_t *a)
{
    if (a == prod_reg_r) { after_prod = 1; dmb_after_prod = 0; ninv = 0; }
    if (a == cons_reg_r && on_cons_rd) on_cons_rd();
    return *a;
}
static int covered(const rng_t *l, int n, const uint8_t *p, size_t len)
{
    for (size_t o = 0; o < len; o += 64) {                       /* every 64-byte line of [p, p+len) */
        const uint8_t *x = p + o; int ok = 0;
        for (int i = 0; i < n && !ok; i++) {
            uintptr_t a = (uintptr_t)l[i].p & ~(uintptr_t)63, e = (uintptr_t)l[i].p + l[i].n;
            ok = (uintptr_t)x >= a && (uintptr_t)x < e;
        }
        if (!ok) return 0;
    }
    const uint8_t *last = p + len - 1; int ok = 0;
    for (int i = 0; i < n && !ok; i++) ok = last >= l[i].p && last < l[i].p + l[i].n;
    return ok;
}
static void h_wr(volatile uint32_t *a, uint32_t v)
{
    if (a == prod_reg_w) {   /* producer: the slot just filled was cleaned, then a dsb */
        uint32_t s = (v - 1) & ((1u << 5) - 1);
        const uint8_t *f = mem + BA + (size_t)s * RING_SLOT_B, *d = mem + DA + (size_t)s * RING_DESC_B;
        unsigned len = d[0] | d[1] << 8;
        if (!covered(cln, ncln, f, len) || !covered(cln, ncln, d, 16)) FAIL("prod %u written before the frame / descriptor were cleaned", v);
        if (!dsb_after_clean) FAIL("prod %u written without a dsb after the last clean", v);
        ncln = 0;
    }
    *a = v;
}

/* ---------------------------------------------------------------- tests 1 / 2 / 3: board -> software */
static ringw_model_t W;
static uint8_t frames[400][RING_SLOT_B]; static unsigned flen[400]; static int nfr = 0;   /* by seq (mod 400) */
static uint32_t exp_seq = 0, delivered = 0, gaps = 0;
static const uint8_t *kept[64]; static uint8_t kept_copy[64][128]; static int nkept = 0;
static int produce_in_handler = 0;
static uint64_t T = 1000;

static void mkframe(uint8_t *f, unsigned len, uint32_t tag)
{
    memset(f, 0, 80);
    f[12] = 0x08; f[14] = 0x45; f[23] = 17; f[42] = 0x55; f[43] = 0x51; f[44] = 1; f[45] = 0x1A;
    for (unsigned i = 46; i < len; i++) f[i] = (uint8_t)(rnd() ^ tag);
}
static void core_frame(void)   /* the ue_ringw model receives the next frame */
{
    unsigned len = 60 + rnd() % 7700;
    uint32_t seq = W.seq_a;
    mkframe(frames[seq % 400], len, seq); flen[seq % 400] = len;
    ringw_model_frame(&W, mem, frames[seq % 400], len, T++);
    nfr++;
}
static void handler(void *ctx, const ring_frame_t *f)
{
    (void)ctx;
    if (!covered(inv, ninv, f->frame, f->len)) FAIL("seq %u: frame bytes handed out without dc civac after the prod read", f->seq);
    const uint8_t *d = mem + DA + (size_t)((f->frame - (mem + BA)) / RING_SLOT_B) * RING_DESC_B;
    if (!covered(inv, ninv, d, 16)) FAIL("seq %u: descriptor read without dc civac after the prod read", f->seq);
    if (f->seq != exp_seq && !f->gap) FAIL("seq %u (expected %u) without RING_GAP", f->seq, exp_seq);
    if (f->gap && f->seq > exp_seq && f->lost != f->seq - exp_seq && !(f->flags & RING_DF_DROP_BEFORE)) FAIL("seq %u: lost %u, expected %u", f->seq, f->lost, f->seq - exp_seq);
    if (f->gap) gaps++;
    exp_seq = f->seq + 1;
    if (f->len != flen[f->seq % 400] || memcmp(f->frame, frames[f->seq % 400], f->len)) FAIL("seq %u: bytes differ", f->seq);
#ifdef TEST_KEEPPTR
    if (nkept < 64) { kept[nkept] = f->frame; memcpy(kept_copy[nkept], frames[f->seq % 400], 128); nkept++; }   /* WRONG: a ring pointer kept */
#else
    if (nkept < 64) { kept[nkept] = NULL; memcpy(kept_copy[nkept], f->frame, 128); nkept++; }                   /* right: a copy */
#endif
    if (produce_in_handler) {   /* the core runs now: fills every slot the software has released (W.cons_a = register) */
        W.cons_a = *(volatile uint32_t *)((uint8_t *)ctx);
        while ((uint32_t)(W.prod_a - W.cons_a) < (1u << W.n_log2_a)) core_frame();
        if (memcmp(f->frame, frames[f->seq % 400], f->len)) FAIL("seq %u: slot overwritten while its handler ran (cons released early)", f->seq);
    }
    delivered++;
}

static void t_b2s(void)
{
    memset(&W, 0, sizeof W);
    W.base_a = BA, W.desc_a = DA, W.n_log2_a = 4, W.ctl = RING_CTL_EN_A, W.cls_urgent = RING_CLS_URGENT_DEF, W.holdoff = 50, W.tick_us = 100, W.n_max = 16;
    ringw_model_clear(&W, 0);
    uint32_t prod = 0, cons = 0;
    prod_reg_r = &prod;
    ring_rx_t r; ring_rx_init(&r, mem + BA, mem + DA, 16, &prod, &cons, 3);
    /* test 1: random production / draining, with stalls (drops) */
    for (int it = 0; it < 3000; it++) {
        W.cons_a = cons;
        int n = rnd() % 6;
        for (int k = 0; k < n; k++) core_frame();
        prod = W.prod_a;
        if (rnd() % 4) ring_rx_drain(&r, handler, &cons, rnd() % 3 ? 0 : 1 + rnd() % 4);
        if (cons != r.c) FAIL("cons register %u != consumer index %u after a drain", cons, r.c);
    }
    printf("T1 frames %d delivered %u drops %u gaps %u (consumer: gaps %lu seq_lost %lu)\n", nfr, delivered, W.drop_full_a, gaps,
           (unsigned long)r.gaps, (unsigned long)r.seq_lost);
    if (W.drop_full_a == 0 || gaps == 0) FAIL("T1: the stalls produced no drops / gaps");
    /* test 2: pointer lifetime - the ring full, the core refills every released slot from inside the handler */
    W.cons_a = cons;
    while ((uint32_t)(W.prod_a - W.cons_a) < 16) core_frame();
    prod = W.prod_a;
    produce_in_handler = 1; nkept = 0;
    ring_rx_drain(&r, handler, &cons, 8);
    produce_in_handler = 0;
    W.cons_a = cons;
    for (int k = 0; k < 40; k++) {                               /* every slot reused again, consumed in step */
        W.cons_a = cons; core_frame(); prod = W.prod_a;
        int nk = nkept; ring_rx_drain(&r, handler, &cons, 0); nkept = nk;
    }
    for (int i = 0; i < nkept; i++) {
        const uint8_t *now = kept[i] ? kept[i] : kept_copy[i];
        if (memcmp(now, kept_copy[i], 128)) { FAIL("T2: data kept from handler %d changed after its slot was reused", i); break; }
    }
    /* test 3: an overrun (seq jump without DROP_BEFORE) */
    prod = W.prod_a; cons = r.c; W.cons_a = cons;
    ring_rx_drain(&r, handler, &cons, 0);
    W.cons_a = cons;
    core_frame(); W.seq_a += 5; core_frame();
    prod = W.prod_a;
    uint32_t g0 = gaps;
    uint64_t lost0 = r.seq_lost;
    exp_seq = W.seq_a - 7;   /* handler's own expectation: the frame before the jump */
    ring_rx_drain(&r, handler, &cons, 0);
    if (gaps != g0 + 1 || r.seq_lost != lost0 + 5) FAIL("T3: seq jump of 5 without DROP_BEFORE: gaps +%u lost +%lu (expected +1 / +5)", gaps - g0, (unsigned long)(r.seq_lost - lost0));
    printf("T2/T3 done: kept %d, gaps %u, seq_lost %lu\n", nkept, gaps, (unsigned long)r.seq_lost);
}

/* ---------------------------------------------------------------- test 4: software -> board */
static ringr_model_t RM;
static uint32_t s_prod = 0, s_cons = 0;
static uint64_t fake_ns = 0;
static uint64_t fake_now(void) { fake_ns += 10000; return fake_ns; }   /* 10 us per call */
static int free_on_rd = -1;
static void cons_rd_hook(void)
{
    if (free_on_rd > 0 && --free_on_rd == 0) {   /* the core takes one frame during the CFG wait */
        uint8_t o[RING_SLOT_B]; unsigned ol; int q;
        RM.prod_a = s_prod; ringr_model_step(&RM, mem, o, &ol, &q); s_cons = RM.cons_a;
    }
}
static void t_s2b(void)
{
    static const uint8_t bm[6] = {2, 0x0a, 0x35, 0, 0, 0x30}, hm[6] = {0xe8, 0xeb, 0xd3, 0x6a, 0x92, 0x1a};
    uint8_t hdr[42];
    ring_hdr_template(hdr, bm, hm, 0xC0A80A82u, 0xC0A80A01u, 50131, 50130);
    memset(&RM, 0, sizeof RM);
    RM.base_a = BA, RM.desc_a = DA, RM.n_log2_a = 5, RM.ctl = RING_CTL_EN_A;
    prod_reg_w = &s_prod; cons_reg_r = &s_cons; on_cons_rd = cons_rd_hook;
    ring_tx_t t; ring_tx_init(&t, mem + BA, mem + DA, 32, &s_prod, &s_cons, hdr);
    t.now_ns = fake_now;
    static uint8_t u[RING_SLOT_B], o[RING_SLOT_B];
    long ok = 0;
    for (int it = 0; it < 4000; it++) {
        unsigned ns = rnd() % 2000, plen = 38 + 4 * ns;
        memset(u, 0, 38); u[0] = 0x55; u[1] = 0x51; u[2] = 1; u[3] = 0x12 + 2 * (rnd() % 4); u[6] = ns; u[7] = ns >> 8;
        for (unsigned i = 38; i < plen; i++) u[i] = rnd();
        if (ring_tx_send(&t, u, plen, RING_TXC_JOB, it) != 0) { FAIL("T4: send refused on a ring with room"); continue; }
        RM.prod_a = s_prod;
        unsigned ol; int q;
        int rc = ringr_model_step(&RM, mem, o, &ol, &q);
        s_cons = RM.cons_a;
        if (rc != 1) { FAIL("T4: the ue_ringr model refused frame %d (rc %d)", it, rc); continue; }
        /* what ue_rxp checks: MACs, IPs, ports, IPv4 / UDP length rule, the IPv4 header checksum */
        uint32_t sum = 0;
        for (int k = 14; k < 34; k += 2) sum += (o[k] << 8) | o[k + 1];
        while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
        if (ol != 42 + plen || memcmp(o, bm, 6) || memcmp(o + 6, hm, 6) || ((o[16] << 8) | o[17]) != 66 + 4 * ns ||
            ((o[38] << 8) | o[39]) != 46 + 4 * ns || ((o[36] << 8) | o[37]) != 50131 || o[30] != 0xC0 || o[33] != 0x82 ||
            sum != 0xFFFF || memcmp(o + 42, u, plen)) FAIL("T4: frame %d header / payload wrong", it);
        else ok++;
    }
    if (RM.seq_gap_a || RM.bad_len_a) FAIL("T4: seq_gap %u bad_len %u", RM.seq_gap_a, RM.bad_len_a);
    /* full ring: nothing consumed */
    for (int k = 0; k < 32; k++) ring_tx_send(&t, u, 80, RING_TXC_KA, 0);
    int r1 = ring_tx_send(&t, u, 80, RING_TXC_JOB, 0), r2 = ring_tx_send(&t, u, 80, RING_TXC_KA, 0);
    uint64_t t0 = fake_ns;
    int r3 = ring_tx_send(&t, u, 80, RING_TXC_CFG, 0);
    uint64_t waited = fake_ns - t0;
    free_on_rd = 3;
    int r4 = ring_tx_send(&t, u, 80, RING_TXC_CFG, 0);
    printf("T4 frames %ld ok; full ring: JOB %d KA %d CFG %d (waited %lu us) CFG-with-a-free %d | counters job %lu ka %lu wait %lu err %lu\n",
           ok, r1, r2, r3, (unsigned long)(waited / 1000), r4, (unsigned long)t.tx_full_job, (unsigned long)t.tx_full_ka,
           (unsigned long)t.tx_full_wait, (unsigned long)t.tx_full_err);
    if (r1 != -1 || r2 != -1 || r3 != -2 || r4 != 0 || waited < 200000 || waited > 230000 || t.tx_full_job != 1 || t.tx_full_ka != 1 ||
        t.tx_full_err != 1 || t.tx_full_wait != 2) FAIL("T4: full-ring class rules");
}

int main(void)
{
    mem = calloc(MEMB, 1);
    ring_hook_inval = h_inval; ring_hook_clean = h_clean; ring_hook_barrier = h_bar; ring_hook_mmio_rd = h_rd; ring_hook_mmio_wr = h_wr;
    t_b2s();
    t_s2b();
    printf("TEST_SW %s (%ld failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
