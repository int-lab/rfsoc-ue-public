// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdcch_cbrd.cpp: PDCCH: reads a CORESET symbol from the CORESET buffer.
// In plain words. ue_pdcch_ctl asks for the resource elements of one CORESET symbol with one read command (frame, slot, symbol,
// first RB, number of RBs). This block looks at the bank of that slot and at the writer's tag of that bank:
//   - the bank holds this slot and the symbol is complete: it sends the elements, lowest first, to ue_pdcch_est;
//   - the bank holds an older slot (the job came before its samples, the normal case): it waits. A job more than 8 slots ahead of
//     the bank's label is not waited for;
//   - the bank already holds a newer slot, the symbol is above 2, the wait reached the time-out `tmo`, or an earlier command of
//     the same slot timed out: it sends zeros and counts a miss.
// A slot that timed out is marked for `tmo` clocks, so one missing slot costs one time-out, not one per symbol.
// Timing: every clock, one register stage takes the tag of the selected bank, a second one the three comparisons; the wait
// decides on these registers, so a tag is 2 clocks old when it is judged.
// Ports: rd_cmd (axis), re_out, rd_sts (one status word per command, written when it is decided), mem (ap_memory, latency 1),
// tag0 / tag1 / tmo / re_afull / rs_afull (ap_none, read every clock). Counters: n_rd, n_miss = n_late ("newer slot") + n_tmo
// (time-outs) + reads of a symbol > 2.
#include "../common/ue_u6_cbuf.h"

static inline ap_uint<10> cb_idx(ap_uint<5> fr, ap_uint<5> sl) { return ap_uint<10>((ap_uint<10>(fr) << 4) + (ap_uint<10>(fr) << 2) + sl); }

void ue_pdcch_cbrd(hls::stream<u6_w32> &rd_cmd, hls::stream<u6_re_t> &re_out, ap_uint<32> mem[CB_DEPTH], ap_uint<32> tag0,
                   ap_uint<32> tag1, ap_uint<20> tmo, ap_uint<1> re_afull, ap_uint<32> &n_miss, ap_uint<32> &n_rd,
                   ap_uint<32> &n_late, hls::stream<u6_w32> &rd_sts, ap_uint<1> rs_afull, ap_uint<32> &n_tmo) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=rd_cmd
#pragma HLS INTERFACE mode=axis port=re_out
#pragma HLS INTERFACE mode=ap_memory port=mem storage_type=ram_1p latency=1
#pragma HLS INTERFACE mode=ap_none port=tag0
#pragma HLS INTERFACE mode=ap_none port=tag1
#pragma HLS INTERFACE mode=ap_none port=tmo
#pragma HLS INTERFACE mode=ap_none port=re_afull
#pragma HLS INTERFACE mode=ap_none port=n_miss
#pragma HLS INTERFACE mode=ap_none port=n_rd
#pragma HLS INTERFACE mode=ap_none port=n_late
#pragma HLS INTERFACE mode=axis port=rd_sts
#pragma HLS INTERFACE mode=ap_none port=rs_afull
#pragma HLS INTERFACE mode=ap_none port=n_tmo
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<2> st = 0;                 // 0 idle, 1 wait, 2 send
    static ap_uint<2> c_sym = 0;
    static ap_uint<4> c_s4 = 0;               // the command's symbol (4 bits) for its status word
    static ap_uint<5> c_slot = 0, c_fr = 0;
    static ap_uint<1> c_bk = 0;
    static ap_uint<15> ra = 0;
    static ap_uint<13> left = 0;
    static bool rdy = false;
    static ap_uint<10> mk = 0;                // the slot (index) that last timed out
    static bool mk_v = false;
    static ap_uint<20> mk_tl = 0;             // clocks left before the mark expires
    static ap_uint<20> tl = 0;                // wait clocks left (count-down from tmo)
    static ap_uint<2> wv = 0;                 // clocks since the command (flags valid at 2)
    static ap_uint<32> cq = 0;                // the command word (address / length computed one clock later)
    static bool c_skip = false;               // the command's symbol is not buffered (> 2)
    static ap_uint<10> ic_r = 0;              // the command's index (frame x 20 + slot), taken with the command
    static ap_uint<10> ig_r = 0;              // first register stage: the selected tag's index ...
    static bool gv_r = false, gs_r = false;   //             ... its valid bit, and "the command's symbol is complete"
    static bool same_r = false, newer_r = false, mkh_r = false, cpl_r = false;   // second register stage
#pragma HLS reset variable=st
#pragma HLS reset variable=mk_v
#pragma HLS reset variable=mk_tl
    static ap_uint<32> c_miss = 0, c_rd = 0, c_late = 0, c_tmo = 0;
    bool sv = false;                          // one status word this clock (one write site, at the end)
    ap_uint<5> sc = 0;                        //      its cause bits

    // ---- the registered compare (start-of-tick copies first: the wait below sees last clock's flags)
    const bool same0 = same_r, newer0 = newer_r, mkh0 = mkh_r, cpl0 = cpl_r;
    const ap_uint<2> wv0 = wv;
    {   // stage B: from stage A's registers and the command's index
        const ap_uint<11> dd = ap_uint<11>(ig_r) + 640 - ic_r;          // (tag - command) mod 640, in 0 .. 1279
        const ap_uint<10> d = dd >= 640 ? ap_uint<10>(dd - 640) : ap_uint<10>(dd);
        same_r = gv_r && d == 0;
        newer_r = gv_r && d != 0 && d < 640 - CB_LEAD_MAX;            // F-a: "older" only if <= 8 slots ahead
        cpl_r = gs_r;
        mkh_r = mk_v && mk == ic_r;
    }
    {   // stage A: the bank's tag, read every clock
        const ap_uint<32> g = c_bk ? tag1 : tag0;
        const ap_uint<5> gfr = g(9, 5);
        ig_r = cb_idx(gfr, g(4, 0));
        gv_r = g[31];
        gs_r = g[16 + c_sym];
    }
    if (mk_v) { if (mk_tl == 0) mk_v = false; else mk_tl--; }   // P2: the mark expires tmo clocks after it was set

    if (st == 0) {
        u6_w32 c;
        if (rd_cmd.read_nb(c)) {
            const ap_uint<4> sym = c(3, 0);
            cq = c;                                                    // address and length one clock later (st 1)
            c_slot = c(26, 22);
            c_fr = c(31, 27);
            c_sym = sym(1, 0);
            c_s4 = sym;
            c_bk = c_slot[0];
            tl = tmo; wv = 0; c_skip = sym > 2;
            c_rd++;
            const ap_uint<10> icn = cb_idx(c(31, 27), c(26, 22));
            ic_r = icn;
            if (mk != icn) mk_v = false;   // the "timed out" mark is for this slot's commands only
            st = 1;
        }
    } else if (st == 1) {
        if (wv0 == 0) {   // the command's RE address and count (from the registered command word)
            const ap_uint<9> frb = cq(12, 4), nrb = cq(21, 13);
            // bank * 9 828 + symbol * 3 276 + 12 * first RB (constants and shifts, as ue_cbtap)
            const ap_uint<15> so = c_sym == 0 ? ap_uint<15>(0) : c_sym == 1 ? ap_uint<15>(CB_NRE) : ap_uint<15>(2 * CB_NRE);
            const ap_uint<13> ln = (ap_uint<13>(nrb) << 3) + (ap_uint<13>(nrb) << 2);
            ra = (c_bk ? ap_uint<15>(CB_BANK) : ap_uint<15>(0)) + so + (ap_uint<15>(frb) << 3) + (ap_uint<15>(frb) << 2);
            left = ln;
            if (c_skip) {                                              // symbol > 2: not buffered, zeros at once
                if (!rs_afull) { rdy = false; c_miss++; st = ln != 0 ? 2 : 0; sv = true; sc = CB_ST_ZERO | CB_ST_SKIP; }
            }                                                          // (rs_afull: the same again next clock)
            else wv = 1;
        } else if (wv0 != 2) wv = 2;                                   // the registers still hold the last command's
        else if (rs_afull) { }                                         // no room for the status word: decide later
        else if (same0 && cpl0) { rdy = true; mk_v = false; st = left != 0 ? 2 : 0; sv = true; sc = 0; }
        else if (newer0 || tl == 0 || mkh0) {
            rdy = false; c_miss++;
            if (newer0) { c_late++; sc = CB_ST_ZERO | CB_ST_LATE; }
            else {
                c_tmo++;
                sc = mkh0 && tl != 0 ? ap_uint<5>(CB_ST_ZERO | CB_ST_TMO | CB_ST_MARK) : ap_uint<5>(CB_ST_ZERO | CB_ST_TMO);
                if (!mk_v || mk != ic_r) mk_tl = tmo; mk = ic_r; mk_v = true;   // a new mark lives tmo clocks (a
            }                                                                   // miss on the marked slot does not renew it)
            sv = true;
            st = left != 0 ? 2 : 0;
        } else tl--;
    } else {
        if (!re_afull) {
            const ap_uint<32> v = mem[ra];
            re_out.write(rdy ? v : ap_uint<32>(0));
            ra++;
            if (left == 1) st = 0;
            left--;
        }
    }
    if (sv) {                                                          // the command's status word (rs_afull was 0)
        u6_w32 w = 0;
        w(31, 24) = CB_ST_MAGIC; w(21, 12) = ic_r; w(11, 8) = c_s4; w(4, 0) = sc;
        rd_sts.write(w);
    }
    n_miss = c_miss; n_rd = c_rd; n_late = c_late; n_tmo = c_tmo;
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: Vitis co-simulation of the top)
void ue_pdcch_cbrd(hls::stream<u6_w32> &rd_cmd, hls::stream<u6_re_t> &re_out, ap_uint<32> mem[CB_DEPTH], ap_uint<32> tag0,
                   ap_uint<32> tag1, ap_uint<20> tmo, ap_uint<1> re_afull, ap_uint<32> &n_miss, ap_uint<32> &n_rd,
                   ap_uint<32> &n_late) {
    static hls::stream<u6_w32> sts("cbrd_compat_sts");
    ap_uint<32> nt;
    ue_pdcch_cbrd(rd_cmd, re_out, mem, tag0, tag1, tmo, re_afull, n_miss, n_rd, n_late, sts, 0, nt);
    while (!sts.empty()) (void)sts.read();
}
#endif
