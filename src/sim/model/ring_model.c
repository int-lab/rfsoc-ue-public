/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ring_model.c: Model of the fabric side of the rings: implementation.
 */
/*  */
#include <string.h>
#include "ring_model.h"

static unsigned nl_clamp(unsigned n) { return n > RING_NLOG2_MAX ? RING_NLOG2_MAX : n; }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static void put64(uint8_t *p, uint64_t v) { put32(p, (uint32_t)v); put32(p + 4, (uint32_t)(v >> 32)); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

/* ------------------------------------------------------------------ ue_ringw */
void ringw_model_clear(ringw_model_t *m, uint64_t tnow)
{
    m->prod_a = m->prod_r = m->seq_a = m->seq_r = m->urg_end = 0;
    m->cl_a = m->cons_a;
    m->dba = m->dbr = m->armed = m->irq_a = m->irq_r = m->wd_flag = 0;
    m->t_arm = m->t_wd = tnow;
    m->hwm = 0;
    m->frames_a = m->frames_r = m->drop_full_a = m->drop_full_r = m->drop_len = m->drop_off = 0;
    m->irqs_a = m->irqs_r = m->wd_cnt = 0;
}

static void put_frame(uint8_t *mem, uint64_t base, unsigned slot, const uint8_t *fr, unsigned len)
{
    uint8_t *s = mem + base + (uint64_t)slot * RING_SLOT_B;
    unsigned nw = (len + 15) / 16;
    memcpy(s, fr, len);
    memset(s + len, 0, nw * 16 - len);        /* bytes past the frame inside its last word: 0 */
}
static void put_desc(uint8_t *mem, uint64_t desc, unsigned slot, unsigned len, unsigned flags, uint32_t seq, uint64_t t)
{
    uint8_t *d = mem + desc + (uint64_t)slot * RING_DESC_B;
    put16(d, (uint16_t)len); put16(d + 2, (uint16_t)flags); put32(d + 4, seq); put64(d + 8, t);
}

void ringw_model_frame(ringw_model_t *m, uint8_t *mem, const uint8_t *fr, unsigned len, uint64_t tnow)
{
    const int en_a = (m->ctl & RING_CTL_EN_A) != 0, en_r = (m->ctl & RING_CTL_EN_R) != 0;
    if (m->ctl & RING_CTL_CLR) return;                        /* discarded */
    unsigned type = 0xFF;
    int isuq = len >= 46 && fr[12] == 0x08 && fr[13] == 0x00 && get16(fr + 42) == RING_UQ1_MAGIC && fr[45] < 32;
    if (isuq) type = fr[45];
    const int cls = isuq && ((m->cls_r >> type) & 1);
    const int isr = en_r && cls;
    const int urg = isuq && ((m->cls_urgent >> type) & 1);
    const int over = len > RING_MAX_LEN || len == 0;
    const uint32_t NA = 1u << nl_clamp(m->n_log2_a), NR = 1u << nl_clamp(m->n_log2_r);
    const int full_a = (uint32_t)(m->prod_a - m->cons_a) >= NA;
    const int full_r = (uint32_t)(m->prod_r - m->cons_r) >= NR;
    const int do_r = isr && !over && !full_r;
    const int do_a = en_a && !over && !full_a;
    if (!en_a && !isr) m->drop_off++;
    if (over) m->drop_len++;
    else {
        if (en_a && full_a) m->drop_full_a++;
        if (isr && full_r) m->drop_full_r++;
    }
    if (do_r) {
        unsigned s = m->prod_r & (NR - 1);
        put_frame(mem, m->base_r, s, fr, len);
        put_desc(mem, m->desc_r, s, len, (m->dbr ? RING_DF_DROP_BEFORE : 0) | RING_DF_CLASS_R | (do_a ? 0 : RING_DF_NOT_IN_A),
                 m->seq_r, tnow);
        m->prod_r++; m->frames_r++;
    }
    if (do_a) {
        unsigned s = m->prod_a & (NA - 1);
        put_frame(mem, m->base_a, s, fr, len);
        put_desc(mem, m->desc_a, s, len, (m->dba ? RING_DF_DROP_BEFORE : 0) | (cls ? RING_DF_CLASS_R : 0), m->seq_a, tnow);
        m->prod_a++; m->frames_a++;
        if (urg) m->urg_end = m->prod_a;
    }
    if (en_a) { m->seq_a++; m->dba = !do_a; }
    if (isr) { m->seq_r++; m->dbr = !do_r; }
}

void ringw_model_tick(ringw_model_t *m, uint64_t tnow, unsigned fifo_cnt)
{
    if (m->ctl & RING_CTL_CLR) { ringw_model_clear(m, tnow); return; }
    const int en_a = (m->ctl & RING_CTL_EN_A) != 0, en_r = (m->ctl & RING_CTL_EN_R) != 0;
    const uint64_t tn = tnow & 0xFFFFFFFFFFull, M40 = 0xFFFFFFFFFFull;
    const uint32_t pend = m->prod_a - m->cons_a;
    if (m->cons_a != m->cl_a || pend == 0) { m->cl_a = m->cons_a; m->armed = 0; m->t_wd = tn; }
    if (pend != 0 && !m->armed) { m->armed = 1; m->t_arm = tn; }
    const uint32_t ue = m->urg_end - m->cons_a;
    const int urg = ue != 0 && ue <= pend;
    const uint64_t ho = (uint64_t)m->holdoff * m->tick_us;
    const int la = en_a && pend != 0 && (urg || ((tn - m->t_arm) & M40) >= ho || pend >= m->n_max);
    const int lr = en_r && m->prod_r != m->cons_r;
    if (la && !m->irq_a) m->irqs_a++;
    if (lr && !m->irq_r) m->irqs_r++;
    m->irq_a = la; m->irq_r = lr;
    const uint64_t wdt = (uint64_t)m->wd_ms * 1000u * m->tick_us;
    const int wd = m->wd_ms != 0 && pend != 0 && ((tn - m->t_wd) & M40) > wdt;
    if (wd && !m->wd_flag) m->wd_cnt++;
    m->wd_flag = wd;
    if (fifo_cnt > m->hwm) m->hwm = fifo_cnt;
}

/* ------------------------------------------------------------------ ue_ringr */
void ringr_model_clear(ringr_model_t *m)
{
    m->cons_a = m->cons_r = m->exp_a = m->exp_r = 0;
    m->frames_a = m->frames_r = m->bad_len_a = m->bad_len_r = m->seq_gap_a = m->seq_gap_r = 0;
}

int ringr_model_step(ringr_model_t *m, const uint8_t *mem, uint8_t *out, unsigned *olen, int *ring)
{
    if (m->ctl & RING_CTL_CLR) { ringr_model_clear(m); return 0; }
    const int av_r = (m->ctl & RING_CTL_EN_R) && m->prod_r != m->cons_r;
    const int av_a = (m->ctl & RING_CTL_EN_A) && m->prod_a != m->cons_a;
    if (!av_r && !av_a) return 0;
    const int q = av_r;
    const unsigned N = 1u << nl_clamp(q ? m->n_log2_r : m->n_log2_a);
    uint32_t *c = q ? &m->cons_r : &m->cons_a, *e = q ? &m->exp_r : &m->exp_a;
    const unsigned slot = *c & (N - 1);
    const uint8_t *d = mem + (q ? m->desc_r : m->desc_a) + (uint64_t)slot * RING_DESC_B;
    const uint8_t *f = mem + (q ? m->base_r : m->base_a) + (uint64_t)slot * RING_SLOT_B;
    const unsigned len = get16(d);
    const uint32_t seq = get32(d + 4);
    if (seq != *e) { if (q) m->seq_gap_r++; else m->seq_gap_a++; }
    *e = seq + 1;
    int ok = len >= RING_MIN_LEN_S2B && len <= RING_MAX_LEN && (unsigned)((f[16] << 8) | f[17]) + RING_ETH_HDR == len;
    (*c)++;
    *ring = q;
    if (!ok) { if (q) m->bad_len_r++; else m->bad_len_a++; *olen = 0; return 2; }
    if (q) m->frames_r++; else m->frames_a++;
    memcpy(out, f, len);
    *olen = len;
    return 1;
}
