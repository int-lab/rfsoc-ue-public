// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ringw.cpp: Fabric -> software: writes frames into the shared-memory rings of the A53 and the R5.
// Output: the frames, byte for byte, in ring A (every frame, for the A53) and ring R (frames whose UQ1 type bit is set
// in cls_r, for the R5) in PS DDR through one 128-bit AXI4 master (S_AXI_HP0_FPD).
//
// In plain words: the core copies one frame into an 8 KiB buffer, then (if there is room) writes it into ring R and
// into ring A, then writes the descriptors, then moves the producer indices; the A53's interrupt line is high while
// frames are waiting (after a short hold-off unless an urgent type waits). It never back-pressures the radio side for
// lack of ring space: a frame that does not fit is read and dropped whole and the next frame written to that ring
// carries DROP_BEFORE (and the per-ring seq jumps). A DDR stall back-pressures ring_tx_fifo -> ue_txmux, as a busy MAC did.
//
// One call per step (ap_ctrl_none: the core restarts itself), a phase register spans calls (the ue_ulstage pattern):
//   phase 0: idle or one frame: read it whole into lb, decide, burst-write ring R and ring A from lb. Every write of
//   the call is answered (BRESP) before the call ends (m_axi write-response wait at the end). phase 1: the
//   descriptors (R, then A), t_pl = tnow of this call (the frame is complete in DDR by now). phase 2: prod_r / prod_a
//   += 1. Every call ends in the same tail: IRQ A / R levels, the ring-A watchdog, the FIFO high-water mark, all
//   outputs.
//
// IRQ A: irq_a = en_a AND prod_a != cons_a AND (an urgent frame (cls_urgent) is unconsumed OR the hold-off (holdoff
// us) since the ring last became non-empty / cons_a last moved has passed OR prod_a - cons_a >= n_max). IRQ R = en_r
// AND prod_r != cons_r (no coalescing). Both are level outputs. Watchdog (ring A only, flag only): wd_flag (state b2)
// while frames are pending and cons_a has not moved for > wd_ms ms; wd_cnt counts its rising edges. It never stops
// the writer (ring R keeps going). C sim sees only the IRQ timing change; RTL ORDER still held in 2025.2: HLS
// publishes the call's registered outputs after the call's write responses - the phase split is kept as the explicit
// rule.
#include "../common/ue_ring.h"
#ifndef __SYNTHESIS__
bool ringw_csim_reset = false;
#endif

static inline ap_uint<4> rw_pc8(ap_uint<8> k) {
#pragma HLS INLINE
    ap_uint<4> c = 0;
    for (int i = 0; i < 8; i++) c += k[i];
    return c;
}
static inline ap_uint<64> rw_kmask(ap_uint<8> k) {
#pragma HLS INLINE
    ap_uint<64> m = 0;
    for (int i = 0; i < 8; i++) m(8 * i + 7, 8 * i) = k[i] ? 0xFF : 0x00;
    return m;
}
static inline ap_uint<5> rw_nl(ap_uint<8> n) {
#pragma HLS INLINE
    return n > RING_NLOG2_MAX ? ap_uint<5>(RING_NLOG2_MAX) : ap_uint<5>(n);
}

void ue_ringw(hls::stream<rpkt64_t> &in, ap_uint<128> *ddr, ap_uint<64> tnow, ap_uint<1> rst, ap_uint<16> fifo_cnt,
              ap_uint<64> base_a, ap_uint<64> base_r, ap_uint<64> desc_a, ap_uint<64> desc_r, ap_uint<8> n_log2_a,
              ap_uint<8> n_log2_r, ap_uint<32> cons_a, ap_uint<32> cons_r, ap_uint<32> cls_r, ap_uint<32> cls_urgent,
              ap_uint<16> holdoff, ap_uint<16> n_max, ap_uint<8> tick_us, ap_uint<16> wd_ms, ap_uint<8> ctl,
              ap_uint<32> &prod_a, ap_uint<32> &prod_r, ap_uint<1> &irq_a, ap_uint<1> &irq_r,
              ap_uint<32> &frames_a, ap_uint<32> &frames_r, ap_uint<32> &drop_full_a, ap_uint<32> &drop_full_r,
              ap_uint<32> &drop_len, ap_uint<32> &drop_off, ap_uint<32> &irqs_a, ap_uint<32> &irqs_r,
              ap_uint<32> &wd_cnt, ap_uint<32> &fifo_hwm, ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=in
#pragma HLS INTERFACE mode=m_axi port=ddr offset=off bundle=gmem max_write_burst_length=64 num_write_outstanding=8 max_read_burst_length=2 num_read_outstanding=1 depth=4194304
#pragma HLS INTERFACE mode=ap_none port=tnow
#pragma HLS INTERFACE mode=ap_none port=rst
#pragma HLS INTERFACE mode=ap_none port=fifo_cnt
#pragma HLS INTERFACE mode=ap_none port=irq_a register
#pragma HLS INTERFACE mode=ap_none port=irq_r register
#pragma HLS INTERFACE mode=s_axilite port=base_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=base_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=desc_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=desc_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_log2_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_log2_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cons_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cons_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cls_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cls_urgent bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=holdoff bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tick_us bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wd_ms bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ctl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=prod_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=prod_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=frames_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=frames_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=drop_full_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=drop_full_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=drop_len bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=drop_off bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=irqs_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=irqs_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wd_cnt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fifo_hwm bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
    static ap_uint<128> lb[RING_SLOT_W];       // one frame (2 BRAM36)
    static ap_uint<2> ph = 0;
    static ap_uint<32> pa = 0, pr = 0, sa = 0, sr = 0, urg_end = 0, cl_a = 0;
    static bool dba = false, dbr = false, wa = false, wr = false, urgp = false;
    static ap_uint<36> dwa = 0, dwr = 0;
    static ap_uint<16> dlen = 0, dfa = 0, dfr = 0;
    static ap_uint<32> dsa = 0, dsr = 0;
    static bool armed = false, irqa_q = false, irqr_q = false, wd_f = false, clr_q = false;
    static ap_uint<40> t_arm = 0, t_wd = 0;
    static ap_uint<16> hwm = 0;
    static ap_uint<2> en_q = 0;
    static ap_uint<32> k_fa = 0, k_fr = 0, k_dfa = 0, k_dfr = 0, k_len = 0, k_off = 0, k_ia = 0, k_ir = 0, k_wd = 0;
#pragma HLS RESET variable=ph
#pragma HLS RESET variable=pa
#pragma HLS RESET variable=pr
#pragma HLS RESET variable=sa
#pragma HLS RESET variable=sr
#pragma HLS RESET variable=urg_end
#pragma HLS RESET variable=cl_a
#pragma HLS RESET variable=dba
#pragma HLS RESET variable=dbr
#pragma HLS RESET variable=wa
#pragma HLS RESET variable=wr
#pragma HLS RESET variable=urgp
#pragma HLS RESET variable=armed
#pragma HLS RESET variable=irqa_q
#pragma HLS RESET variable=irqr_q
#pragma HLS RESET variable=wd_f
#pragma HLS RESET variable=clr_q
#pragma HLS RESET variable=t_arm
#pragma HLS RESET variable=t_wd
#pragma HLS RESET variable=hwm
#pragma HLS RESET variable=en_q
#pragma HLS RESET variable=k_fa
#pragma HLS RESET variable=k_fr
#pragma HLS RESET variable=k_dfa
#pragma HLS RESET variable=k_dfr
#pragma HLS RESET variable=k_len
#pragma HLS RESET variable=k_off
#pragma HLS RESET variable=k_ia
#pragma HLS RESET variable=k_ir
#pragma HLS RESET variable=k_wd
#ifndef __SYNTHESIS__
    if (ringw_csim_reset) {
        ph = 0, pa = pr = sa = sr = urg_end = cl_a = 0, dba = dbr = wa = wr = urgp = false, armed = irqa_q = irqr_q = wd_f = false;
        clr_q = false, t_arm = t_wd = 0, hwm = 0, en_q = 0;
        k_fa = k_fr = k_dfa = k_dfr = k_len = k_off = k_ia = k_ir = k_wd = 0;
        ringw_csim_reset = false;
    }
#endif
    // the registers, read once at the call's start
    const bool clr = ctl[2] == 1 || rst == 1;
    const bool en_a = ctl[0] == 1, en_r = ctl[1] == 1;
    const ap_uint<40> tn = tnow(39, 0);
    const ap_uint<32> c_a = cons_a, c_r = cons_r;
    const ap_uint<5> nla = rw_nl(n_log2_a), nlr = rw_nl(n_log2_r);
    const ap_uint<17> NA = ap_uint<17>(1) << nla, NR = ap_uint<17>(1) << nlr;

    if (clr) {
        // ---- clear: everything to 0; a frame arriving now is read and discarded (never back-pressure the radio)
        ph = 0, pa = pr = sa = sr = urg_end = 0, cl_a = c_a, dba = dbr = wa = wr = urgp = false;
        armed = irqa_q = irqr_q = wd_f = false, t_arm = t_wd = tn, hwm = 0;
        k_fa = k_fr = k_dfa = k_dfr = k_len = k_off = k_ia = k_ir = k_wd = 0;
        if (!in.empty()) {
            bool l = false;
        cdrain:
            while (!l) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT max=1024
                rpkt64_t b = in.read();
                l = b.last;
            }
        }
    } else if (ph == 1) {
        // ---- phase 1: the descriptors (the frame's data write responses came in before the frame call ended)
        if (wr) ddr[dwr] = (ap_uint<64>(tnow), dsr, dfr, dlen);
        if (wa) ddr[dwa] = (ap_uint<64>(tnow), dsa, dfa, dlen);
        ph = 2;
    } else if (ph == 2) {
        // ---- phase 2: publish (the descriptors' write responses came in before the phase-1 call ended)
        if (wr) { pr++; k_fr++; }
        if (wa) { pa++; k_fa++; if (urgp) urg_end = pa; }   // urg_end = index of the urgent frame + 1
        ph = 0;
    } else if (!in.empty()) {
        // ---- phase 0: one frame, read whole into lb (64-bit beats -> 128-bit words, bytes past TKEEP zeroed)
        ap_uint<16> len = 0;
        ap_uint<10> nw = 0;
        ap_uint<16> et = 0, mg = 0;
        ap_uint<8> ty = 0xFF;
        bool last = false;
    rd:
        do {
#pragma HLS PIPELINE II=2
#pragma HLS LOOP_TRIPCOUNT max=511
            rpkt64_t b0 = in.read();
            ap_uint<64> d0 = b0.data & rw_kmask(b0.keep), d1 = 0;
            ap_uint<4> k0 = rw_pc8(b0.keep), k1 = 0;
            last = b0.last;
            if (!last) {
                rpkt64_t b1 = in.read();
                d1 = b1.data & rw_kmask(b1.keep);
                k1 = rw_pc8(b1.keep);
                last = b1.last;
            }
            if (nw < RING_SLOT_W) lb[nw(8, 0)] = (d1, d0);
            if (nw == 0) et = (d1(39, 32), d1(47, 40));                 // bytes 12, 13 (big-endian ethertype)
            if (nw == 2) { mg = (d1(31, 24), d1(23, 16)); ty = d1(47, 40); }  // bytes 42-43 (LE magic), 45 (type)
            if (len < 0xF000) len += k0 + k1;
            if (nw < 1023) nw++;
        } while (!last);

        const bool isuq = len >= 46 && et == 0x0800 && mg == RING_UQ1_MAGIC && ty < 32;
        const bool cls = isuq && cls_r[ty(4, 0)] == 1;
        const bool isr = en_r && cls;
        const bool isurg = isuq && cls_urgent[ty(4, 0)] == 1;
        const bool over = len > RING_MAX_LEN || len == 0;
        const bool full_a = ap_uint<33>(ap_uint<32>(pa - c_a)) >= NA;
        const bool full_r = ap_uint<33>(ap_uint<32>(pr - c_r)) >= NR;
        const bool do_r = isr && !over && !full_r;
        const bool do_a = en_a && !over && !full_a;
        if (!en_a && !isr) k_off++;
        if (over) k_len++;
        else {
            if (en_a && full_a) k_dfa++;
            if (isr && full_r) k_dfr++;
        }
        const ap_uint<10> nwr = nw > (RING_MAX_LEN + 15) / 16 ? ap_uint<10>((RING_MAX_LEN + 15) / 16) : nw;
        const ap_uint<32> slot_r = pr & ap_uint<32>(NR - 1), slot_a = pa & ap_uint<32>(NA - 1);
        // ring R first (the R5 is the latency-critical reader), then ring A
        if (do_r) {
            const ap_uint<36> ar = base_r(39, 4) + (ap_uint<36>(slot_r) << 9);
        wr_r:
            for (ap_uint<10> i = 0; i < nwr; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT max=511
                ddr[ar + i] = lb[i(8, 0)];
            }
        }
        if (do_a) {
            const ap_uint<36> aa = base_a(39, 4) + (ap_uint<36>(slot_a) << 9);
        wr_a:
            for (ap_uint<10> i = 0; i < nwr; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT max=511
                ddr[aa + i] = lb[i(8, 0)];
            }
        }
        dlen = len;
        dfr = ap_uint<16>(dbr ? RING_DF_DROP_BEFORE : 0) | RING_DF_CLASS_R | (do_a ? 0 : RING_DF_NOT_IN_A);
        dfa = ap_uint<16>(dba ? RING_DF_DROP_BEFORE : 0) | (cls ? RING_DF_CLASS_R : 0);
        dsr = sr, dsa = sa;
        dwr = desc_r(39, 4) + slot_r(15, 0);
        dwa = desc_a(39, 4) + slot_a(15, 0);
        wr = do_r, wa = do_a, urgp = isurg;
        if (en_a) sa++;
        if (isr) sr++;
        if (en_a) dba = !do_a;
        if (isr) dbr = !do_r;
        ph = (do_a || do_r) ? 1 : 0;
    }

    // ---- tail (every call): IRQ levels, watchdog, high-water mark, outputs
    if (!clr) {
        const ap_uint<32> pend_a = pa - c_a;
        if (c_a != cl_a || pend_a == 0) { cl_a = c_a; armed = false; t_wd = tn; }
        if (pend_a != 0 && !armed) { armed = true; t_arm = tn; }
        const ap_uint<32> ue = urg_end - c_a;
        const bool urg = ue != 0 && ue <= pend_a;      // the newest urgent frame is not consumed yet
        const ap_uint<40> ho = ap_uint<40>(holdoff) * tick_us;
        const bool lvl_a = en_a && pend_a != 0 && (urg || ap_uint<40>(tn - t_arm) >= ho || pend_a >= n_max);
        const bool lvl_r = en_r && ap_uint<32>(pr - c_r) != 0;
        if (lvl_a && !irqa_q) k_ia++;
        if (lvl_r && !irqr_q) k_ir++;
        irqa_q = lvl_a, irqr_q = lvl_r;
        const ap_uint<40> wdt = ap_uint<40>(ap_uint<26>(wd_ms) * 1000) * tick_us;
        const bool wdn = wd_ms != 0 && pend_a != 0 && ap_uint<40>(tn - t_wd) > wdt;
        if (wdn && !wd_f) k_wd++;
        wd_f = wdn;
        if (fifo_cnt > hwm) hwm = fifo_cnt;
    }
    clr_q = clr;
    en_q = (ap_uint<1>(en_r), ap_uint<1>(en_a));
    prod_a = pa, prod_r = pr;
    irq_a = irqa_q, irq_r = irqr_q;
    frames_a = k_fa, frames_r = k_fr, drop_full_a = k_dfa, drop_full_r = k_dfr, drop_len = k_len, drop_off = k_off;
    irqs_a = k_ia, irqs_r = k_ir, wd_cnt = k_wd, fifo_hwm = hwm;
    state = (ap_uint<24>(ph), ap_uint<1>(clr_q), ap_uint<1>(wd_f), en_q);
}
