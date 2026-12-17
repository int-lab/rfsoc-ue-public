// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ul_fbuf.cpp: Buffer of encoded PUSCH bits between the encoder and the mapper.
// In plain words. The encoder delivers the coded bits of a slot's PUSCH before the mapper needs them. This buffer keeps them:
// 4 banks of 4096 words (64 bits), one codeword per bank, at most one codeword per slot.
// Streams  desc  from dlsch_front: {words [15:0], offset [31:16] (must be 0), slot tag = frame * 20 + slot [46:32], last [47],
//                valid [48]}
//          f     from ue_ulsch_back: the words, TLAST on the last
//          req   from ue_pusch_map: {offset [15:0], words [31:16], slot tag [46:32], field valid [47], first symbol [51:48],
//                PDU [63:52]}
//          resp  one status word (bit 0 = 1: hit), then on a hit the words
// Rules
//   - A free bank is taken in ring order and freed after its codeword was read, or when its slot has passed unread (expired).
//   - A codeword that the encoder refused (valid = 0) takes a bank marked "no data": its request is answered "miss" at once.
//   - A request whose codeword is not there yet waits. It is answered "miss" when the frame clock is closer than one slot to the
//     slot's first PUSCH symbol (limited by the register fsym_cap, in samples; 0 = measured from the slot start).
//   - Reset of the uplink stage: write state, read state and all banks are cleared.
// Counters: cws_in, busy (no free bank), overflow, reqs, miss, freed, expired; state = the state machines.
// Free-running (ap_ctrl_none), II 1.
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

typedef ap_axiu<64, 0, 0, 0> b64_t;
typedef ap_uint<64> fw_t;
static const int NB = 4, BW = 4096;
static const int FRAME_SLOTS = 20480;

void ul_fbuf(hls::stream<fw_t> &desc, hls::stream<b64_t> &f, hls::stream<fw_t> &req, hls::stream<fw_t> &resp,
             ap_uint<1> resp_afull, ap_uint<32> now, ap_uint<32> &cws_in, ap_uint<32> &busy, ap_uint<32> &overflow,
             ap_uint<32> &reqs, ap_uint<32> &miss, ap_uint<32> &freed, ap_uint<32> &expired, ap_uint<32> &state
             , ap_uint<16> fsym_cap
             )
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=desc
#pragma HLS INTERFACE mode=axis port=f
#pragma HLS INTERFACE mode=axis port=req
#pragma HLS INTERFACE mode=axis port=resp
#pragma HLS INTERFACE mode=ap_none port=resp_afull
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=s_axilite port=cws_in bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=busy bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=overflow bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=reqs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=miss bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=freed bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=expired bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fsym_cap bundle=ctrl
#pragma HLS PIPELINE II = 2 style = flp   // the URAM read latency inside the output loop

    static fw_t mem[NB * BW];
#pragma HLS BIND_STORAGE variable = mem type = ram_s2p impl = uram
#pragma HLS DEPENDENCE variable = mem inter false
    static ap_uint<15> tag[NB];
    static ap_uint<2> st[NB];            // 0 free, 1 writing, 2 ready, 3 ready without data (rejected codeword)
#pragma HLS ARRAY_PARTITION variable = tag complete
#pragma HLS ARRAY_PARTITION variable = st complete
#pragma HLS RESET variable = st
    static ap_uint<2> nxt = 0;           // ring pointer: the next bank to take
    // the diagnostic output `state` is a snapshot of the registers at the START of the tick. With the new give-up logic
    // HLS fed parts of the end-of-tick value from uninitialised pipeline phi registers ('bx) in some ticks (XSI: X on
    // state [13:0] only; counters, handshakes and every data beat clean, all benches PASS); plain register reads have no
    // such path.
    const ap_uint<2> nxt_r = nxt;
    ap_uint<8> st_r = 0;
    for (int b = 0; b < NB; b++) {
#pragma HLS UNROLL
        st_r(2 * b + 1, 2 * b) = st[b];
    }
    static ap_uint<32> c_in = 0, c_busy = 0, c_ovf = 0, c_req = 0, c_miss = 0, c_free = 0, c_exp = 0;

    const ap_uint<15> cur = ap_uint<15>(now(30, 21)) * 20 + now(20, 16);
    bool set_w = false, set_r = false, set_x = false, set_f = false;
    ap_uint<2> sb = 0, fbk = 0; ap_uint<15> stag = 0;

    // ---------------------------------------------------------------- write side
    static ap_uint<2> ws = 0;            // 0 wait descriptor, 1 copy words, 2 drain words
#pragma HLS RESET variable = ws
    const ap_uint<2> ws_r = ws;          // state snapshot (see nxt_r)
    static ap_uint<2> wb = 0;
    static ap_uint<14> waddr = 0;
    static ap_uint<16> wleft = 0;
    if (ws == 0) {
        fw_t d;
        if (desc.read_nb(d)) {
            const ap_uint<16> nw = d(15, 0), off = d(31, 16);
            const ap_uint<15> t = d(46, 32);
            const bool valid = d[48];
            // the first free bank from the ring pointer on (banks normally free in ring order; a miss or an expiry
            // can free one out of order)
            ap_uint<2> b = nxt; bool ok = false;
            for (int i = 3; i >= 0; i--) {
#pragma HLS UNROLL
                const ap_uint<2> c = nxt + i;
                if (st[c] == 0) { b = c; ok = true; }
            }
            const bool fits = off == 0 && nw <= BW;
            if (valid) c_in++;
            if (valid && nw != 0) {
                if (ok && fits) { set_w = true; sb = b; stag = t; ws = 1; wb = b; waddr = ap_uint<14>(b) * BW; wleft = nw; nxt = b + 1; }
                else { if (!ok) c_busy++; else c_ovf++; ws = 2; wleft = nw; }
            } else if (ok) { set_x = true; sb = b; stag = t; nxt = b + 1; }
            else c_busy++;
        }
    } else {
        b64_t x;
        if (f.read_nb(x)) {
            if (ws == 1) mem[waddr] = x.data;
            waddr++; wleft--;
            if (wleft == 0 || x.last) {
                if (ws == 1) { set_r = true; sb = wb; stag = tag[wb]; }
                ws = 0;
            }
        }
    }

    // ---------------------------------------------------------------- read side
    static ap_uint<2> rs = 0;            // 0 wait request, 1 send words, 3 request pending
    static ap_uint<14> raddr = 0;
    static ap_uint<16> rleft = 0;
    static ap_uint<2> rb = 0;
    static fw_t r_pend = 0; static bool r_pv = false;
#pragma HLS RESET variable = rs
#pragma HLS RESET variable = r_pv
    const ap_uint<2> rs_r = rs;          // state snapshot (see nxt_r)
    if (r_pv && resp.write_nb(r_pend)) r_pv = false;
    bool r_en = false; fw_t r_val = 0;
    static bool afull_r = true;
    const bool can = !afull_r;
    afull_r = resp_afull;
    const bool room = !r_pv && can;
    static fw_t pq = 0;
    if (rs == 0) {
        fw_t q;
        if (req.read_nb(q)) { pq = q; rs = 3; c_req++; }
    } else if (rs == 3) {
        const ap_uint<16> off = pq(15, 0), nw = pq(31, 16);
        const ap_uint<15> t = pq(46, 32);
        bool hit = false, nod = false; ap_uint<2> hb = 0;
        for (int b = 0; b < NB; b++) {
#pragma HLS UNROLL
            if (tag[b] == t && st[b] == 2) { hit = true; hb = b; }
            if (tag[b] == t && st[b] == 3) { nod = true; hb = b; }
        }
        hit = hit && off == 0 && nw <= BW;
        const ap_int<17> dd = ap_int<17>(t) - ap_int<17>(cur);
        const ap_uint<16> d = dd < 0 ? ap_uint<16>(dd + FRAME_SLOTS) : ap_uint<16>(dd);
        // "<= 1 slot before the first PUSCH symbol" (see the header). SL from req [51:48] when req [47] = 1.
        const ap_uint<4> sl = pq[47] ? ap_uint<4>(pq(51, 48)) : ap_uint<4>(0);
        const ap_uint<16> so = ap_uint<16>(sl) * 4384 + (sl != 0 ? 64 : 0);   // <= 13 * 4384 + 64 = 57 056
        const ap_uint<16> soc = so < fsym_cap ? so : fsym_cap;
        const ap_uint<16> tk = now(15, 0);
        const bool near = d == 0 || (d == 1 && tk >= soc);
        const bool give_up = nod || near ||
                             d >= FRAME_SLOTS / 2 || off != 0 || nw > BW;
        if (room && (hit || give_up)) {
            r_en = true; r_val = hit ? 1 : 0;
            if (hit && nw != 0) { raddr = ap_uint<14>(hb) * BW; rleft = nw; rb = hb; rs = 1; }
            else {
                rs = 0;
                if (hit || nod) { set_f = true; fbk = hb; }   // nothing to read: the bank is done
            }
            if (!hit) c_miss++;
        }
    } else if (rs == 1 && room) {
        r_en = true; r_val = mem[raddr];
        raddr++; rleft--;
        if (rleft == 0) { rs = 0; set_f = true; fbk = rb; }
    }
    if (r_en) { r_pend = r_val; r_pv = true; }

    // ---------------------------------------------------------------- expiry: one bank per tick, round-robin
    static ap_uint<2> eb = 0;
    const ap_int<17> dlt = ap_int<17>(cur) - ap_int<17>(tag[eb]);
    const ap_uint<16> age = dlt < 0 ? ap_uint<16>(dlt + FRAME_SLOTS) : ap_uint<16>(dlt);
    const bool do_exp = (st[eb] == 2 || st[eb] == 3) &&
                        age >= 1 &&
                        age < FRAME_SLOTS / 2 && !(rs == 1 && rb == eb) &&
                        !(set_f && fbk == eb);
    for (int b = 0; b < NB; b++) {
#pragma HLS UNROLL
        if (set_w && sb == b) { st[b] = 1; tag[b] = stag; }
        if (set_x && sb == b) { st[b] = 3; tag[b] = stag; }
        if (set_r && sb == b) { st[b] = 2; }
        if (set_f && fbk == b) st[b] = 0;
        if (do_exp && eb == b) st[b] = 0;
    }
    if (set_f) c_free++;
    if (do_exp) c_exp++;
    eb++;

    cws_in = c_in; busy = c_busy; overflow = c_ovf; reqs = c_req; miss = c_miss; freed = c_free; expired = c_exp;
    ap_uint<32> s = 0;
    s(7, 0) = st_r; s(9, 8) = ws_r; s(11, 10) = rs_r; s(13, 12) = nxt_r;
    state = s;
}

#if defined(ULFB_OLDSIG_SHIM)
#include <cstdlib>
// bench only (old 14-argument benches: unit bench, e2e): fsym_cap from env ULFB_CAP (default 65535 = the live value)
unsigned ulfb_shim_cap = getenv("ULFB_CAP") ? (unsigned)atoi(getenv("ULFB_CAP")) : 65535u;
void ul_fbuf(hls::stream<fw_t> &desc, hls::stream<b64_t> &f, hls::stream<fw_t> &req, hls::stream<fw_t> &resp,
             ap_uint<1> resp_afull, ap_uint<32> now, ap_uint<32> &cws_in, ap_uint<32> &busy, ap_uint<32> &overflow,
             ap_uint<32> &reqs, ap_uint<32> &miss, ap_uint<32> &freed, ap_uint<32> &expired, ap_uint<32> &state)
{
    ul_fbuf(desc, f, req, resp, resp_afull, now, cws_in, busy, overflow, reqs, miss, freed, expired, state,
            ap_uint<16>(ulfb_shim_cap));
}
#endif
