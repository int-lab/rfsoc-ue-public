// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdsch_rd.cpp: PDSCH: reads a job's resource elements from the resource-element ring.
// ue_pdsch_rd: reads one PDSCH job's REs from the RE ring bank. OAI reference: nr_dlsch_extract_rbs
// (NR_UE_TRANSPORT/nr_dlsch_demodulation.c:153-253) for the order of the data REs; the removed REs come from the
// job's mask rectangles (the standard's CSI-RS / SSB rules, computed by the job compiler), not from OAI's
// csi_res_bitmap.
//
// In plain words. The slot's REs sit in a memory (one bank of the RE ring): symbol l, subcarrier k from point A at
// address l * 3276 + k. For one job this block
//   pass 1: sends the pilot REs of every DMRS symbol (every second RE of the allocation, shifted by the port's delta)
//           to ue_chest;
//   pass 2: walks every PDSCH symbol, drops the DMRS REs and the rate-matched REs, and sends the data REs to
//           ue_pdsch_eq with their index k inside the allocation (the channel estimate's index).
// OAI's LLR kernels treat the last nb_re mod 4 REs of a symbol differently (scalar tail). nb_re is known only at the
// symbol's end, so pass 2 holds the last 3 data REs back and marks the tail when the symbol ends. After each symbol a
// marker beat carries nb_re.
// Sequential block (ap_ctrl_hs), one start per job; loops at II = 1.
#include "../common/ue_u5.h"

// the removed REs of common RB crb in one symbol: the DMRS pattern and every rectangle that covers the RB
static ap_uint<12> rb_pat(const ue_job_t &job, const ap_uint<1> mv[U5_NMASK], ap_uint<12> dpat, ap_uint<10> crb) {
#pragma HLS INLINE
    ap_uint<12> p = dpat;
    for (int m = 0; m < U5_NMASK; m++) {
#pragma HLS UNROLL
        const bool par_ok = job.mask[m].par == 0 || (job.mask[m].par == 1 && crb[0] == 0) ||
                            (job.mask[m].par == 2 && crb[0] == 1);
        if (mv[m] && crb >= job.mask[m].rb0 && crb <= job.mask[m].rb1 && par_ok) p |= job.mask[m].pat;
    }
    return p;
}

void ue_pdsch_rd(ue_jobw_t jobw, const ap_uint<32> grid[U5_GRID], hls::stream<u5_p1_t> &p1,
                 hls::stream<u5_p2_t> &p2, ap_uint<32> &n_p1, ap_uint<32> &n_p2) {
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#pragma HLS INTERFACE mode=ap_none port=jobw
#pragma HLS INTERFACE mode=ap_memory port=grid storage_type=ram_1p latency=3   // "latency=2" alone was ignored (= 1)
#pragma HLS INTERFACE mode=axis port=p1
#pragma HLS INTERFACE mode=axis port=p2
#pragma HLS INTERFACE mode=ap_vld port=n_p1
#pragma HLS INTERFACE mode=ap_vld port=n_p2
    const ue_job_t job = ue_job_unpack(jobw);
    if (job.rej != 0) { n_p1 = 0; n_p2 = 0; return; }   // part 2: a rejected job reads nothing
    const ap_uint<10> crb0 = ap_uint<10>(job.bwp_start) + job.rb_start;      // first common RB of the allocation
    const ap_uint<13> k0 = ap_uint<13>(crb0) * 12;                           // its first subcarrier from point A
    const ap_uint<13> nre = ap_uint<13>(job.rb_size) * 12;
    const ap_uint<12> npil = ap_uint<12>(job.rb_size) * 6;
    const ap_uint<5> sym_end = ap_uint<5>(job.start_sym) + job.n_sym;        // one past the last PDSCH symbol
    ap_uint<32> c1 = 0, c2 = 0;

    // ---------------------------------------------------------------- pass 1: pilots of the DMRS symbols
P1_SYM:
    for (int s = 0; s < U5_NSYM; s++) {
        if (!(job.dmrs_mask[s] && s >= job.start_sym && s < sym_end)) continue;
        const ap_uint<16> base = ap_uint<16>(s) * U5_NRE + k0 + (job.port >> 1);
    P1_RE:
        for (ap_uint<12> i = 0; i < npil; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=636 max=1638
            u5_p1_t b;
            b.data = grid[ap_uint<16>(base + (ap_uint<16>(i) << 1))];
            b.user = s; b.keep = -1; b.strb = -1; b.last = (i == npil - 1);
            p1.write(b);
            c1++;
        }
    }

    // ---------------------------------------------------------------- pass 2: data REs
    // the last symbol that sends a marker (TLAST): the last PDSCH symbol that is not a DMRS-only symbol
    ap_uint<4> last_s = 0;
    for (int s = 0; s < U5_NSYM; s++)
        if (s >= job.start_sym && s < sym_end && !(job.dmrs_mask[s] && job.cdm == 2)) last_s = s;
P2_SYM:
    for (int s = 0; s < U5_NSYM; s++) {
        if (!(s >= job.start_sym && s < sym_end)) continue;
        const bool is_dmrs = job.dmrs_mask[s];
        if (is_dmrs && job.cdm == 2) continue;                     // DMRS on every RE: no data, no call in OAI
        const ap_uint<12> dpat = is_dmrs ? ap_uint<12>(0x555) : ap_uint<12>(0);
        ap_uint<1> mv[U5_NMASK];                                   // rectangles that cover this symbol
        for (int m = 0; m < U5_NMASK; m++) mv[m] = job.mask[m].valid && job.mask[m].sym[s];
        const ap_uint<16> base = ap_uint<16>(s) * U5_NRE + k0;
        ap_uint<10> crb = crb0;
        ap_uint<12> pat_cur = rb_pat(job, mv, dpat, crb0);
        ap_uint<10> crb_n = crb0 + 1;                              // the next RB
        ap_uint<1> hb[U5_NMASK];
#pragma HLS ARRAY_PARTITION variable=hb complete
        for (int m = 0; m < U5_NMASK; m++) hb[m] = 0;
        ap_uint<12> pn = dpat;
        ap_uint<4> re = 0;
        ap_uint<12> cnt = 0;                                       // data REs of the symbol so far
        ap_uint<2> np = 0;                                         // held REs (0..3)
        ap_uint<44> h0 = 0, h1 = 0, h2 = 0;                        // held {k [43:32], RE [31:0]}, h0 = oldest
    P2_RE:
        for (ap_uint<13> t = 0; t < nre + 4; t++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=1276 max=3280
            const bool scan = t < nre;
            const ap_uint<32> d = grid[ap_uint<16>(base + (scan ? ap_uint<16>(t) : ap_uint<16>(0)))];
            // the removed REs of the current RB are a register (pat_cur); the next RB's pattern is prepared while
            // the RB's 12 REs pass (compare chain off the data path)
            const bool rem = pat_cur[re];
            // two register stages, far from the data path: which rectangles cover the next RB (hb), then their OR (pn)
            ap_uint<12> pn_new = dpat;
            for (int m = 0; m < U5_NMASK; m++) {
#pragma HLS UNROLL
                if (hb[m]) pn_new |= job.mask[m].pat;
                const bool par_ok = job.mask[m].par == 0 || (job.mask[m].par == 1 && crb_n[0] == 0) ||
                                    (job.mask[m].par == 2 && crb_n[0] == 1);
                hb[m] = mv[m] && crb_n >= job.mask[m].rb0 && crb_n <= job.mask[m].rb1 && par_ok;
            }
            const ap_uint<12> pat_nxt = pn;       // ready from the RB's third RE on, used at its 12th
            pn = pn_new;
            u5_p2_t b;
            b.keep = -1; b.strb = -1; b.last = 0; b.user = 0; b.data = 0;
            b.user(15, 12) = s;
            bool wr = false;
            if (scan) {
                if (!rem) {
                    const ap_uint<44> nw = (ap_uint<12>(t), d);
                    if (np == 3) {                                 // the oldest has 3 followers: not in the tail
                        b.data = h0(31, 0); b.user(11, 0) = h0(43, 32); wr = true;
                        h0 = h1; h1 = h2; h2 = nw;
                    } else {
                        if (np == 0) h0 = nw;
                        else if (np == 1) h1 = nw;
                        else h2 = nw;
                        np++;
                    }
                    cnt++;
                }
                if (re == 11) { re = 0; crb++; crb_n++; pat_cur = pat_nxt; } else re++;
            } else if (np != 0) {                                  // flush: the symbol's last 1..3 REs
                const ap_uint<12> idx = cnt - np;
                b.data = h0(31, 0); b.user(11, 0) = h0(43, 32);
                b.user[16] = idx >= (cnt & ap_uint<12>(0xFFC));
                wr = true;
                h0 = h1; h1 = h2; np--;
            } else if (t == nre + 3) {                             // marker
                b.data = cnt; b.user[17] = 1; b.last = (s == last_s);
                wr = true;
            }
            if (wr) { p2.write(b); c2++; }
        }
    }
    n_p1 = c1; n_p2 = c2;
}
