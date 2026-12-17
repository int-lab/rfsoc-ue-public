// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_fack.cpp: F-ACK: puts the HARQ-ACK of a just-decoded PDSCH into the PUCCH at the last moment.
// In plain words. The host sends each PUCCH early with its HARQ-ACK bits open; each open bit names the PDSCH job
// (tag) whose CRC decides it.
//
// Per tick, in this order
//   1. bind engine: decides at most one bind bit (one ACK-table read) - it sees TB events of EARLIER ticks only
//   2. TB event in (read_nb): one ACK-table read (old handle / ok of the same index) and one write
//   3. request intake (read_nb when no request is held), entry search on the start-of-tick entries
//   4. UCI parser: one word per tick (read_nb); after the last word two verdict ticks (VA: format, VB: act) in which
//      no word is read
//   5. expiry scan: one entry per tick
//   6. One write site per output stream: pc (bind engine), ba (held request's answer), st (status queue);
//      each only while its afull bit is 0 (the core never waits on an output)
//
//   - Time: every "ticks until t_b" is (T_e - Gb) wrapped into [-M/2, M/2), M = 20480 slots x spslot ticks: T_e = air
//     of the entry's S_b in grid ticks mod M (computed once at parse), Gb = now in grid ticks + bind_lead mod M (one
//     product per tick from the 'now' port, no state). Same value except for entries half a hyperframe away.
//   Both copies are declared DEPENDENCE inter false; a 3-entry bypass (the last 3 writes, newest first) makes every
//     read see all writes of earlier ticks whatever the RAM's write stage (proof = schedule stage check + the
//     C-sim RAM model below, which delays every RAM write by FK_CSIM_RAM_DLY ticks so that only the bypass makes the
//     bench pass).
//   - Sections read start-of-tick state: request intake runs before the parser, expiry skips a tick in which a
//     request is taken.
//   - Verdict: the time / dup flags are taken at the last word; the format check and the verdict priority run in the
//     next tick (VA), the entry becomes valid / the refusal record is queued in the tick after (VB). The parser reads
//     no word in VA / VB.
//   - New format rule: off outside [-spslot, spslot) -> FMT.
//   - Counters: event bits per tick, one add per counter at the end. Reset (FAB_RST UL, stage reset): every piece of
// state has a RESET pragma; the counters do not.
//
//   (a) The valid bit lives in the RAM word ([85] / [33]); a reset or an en 0 -> 1 edge starts a SWEEP that writes
//     256 invalid words (one per tick, 2.1 us) through the event's write port; during the sweep TB events are dropped
//     (ev_drop) and every bound bit is NACK-default (safe). (b) The bind read of ack_m needs no bypass: the schedule
//     gate requires its write stage = read stage (D 0: a write lands one clock before the next tick's read); the
//     event's own read of ack_k keeps a 2-deep bypass (gate D 0..2). The C-sim RAM model delays ack_k writes by 2
//     ticks (only the bypass passes) and ack_m writes by 0. (c) The descriptor words are three 4-entry LUTRAMs with
//     one read site each (bind go, bind end, pc w2); the format check (VA) uses fields latched while parsing (p_w0,
//     p_w1lo), not the stored words.
//   F1 (L >= 4) is therefore always refused.
//   - ex_i (expiry scan index) has a RESET pragma (C / RTL identical after a reset; the RTL replay compares them).
//   - FK_XSI: the AXI-Lite scalars become ap_none ports (RTL replay build only; the datapath is the production one).
//
//   t_adv = a register, the largest expected N_TA_offset + TA.
//     Why: in a slot whose first used symbol is S_b after idle air (a PUCCH-only U slot after DL slots, an S slot)
//     the composer reads the slot out right after composing it, up to the UL job's lead (ms) before air and before
//     the host's UCI_JOB (~1 ms before air) exists
//   - Every tick of the hold the start-of-tick entries are searched again (the intake's comparators; the key is the
//     held request's): an entry with S_b = l -> the request goes to the bind exactly as at intake (far -> reason 4),
//     counted n_wait_bind; an entry with S_b != l -> answered at once (as at intake: one entry per (frame, slot), DUP);
//     en 0 -> answered "off". At t_h the hold ends with n_pdu 0, reason 1; a hold whose t_h lies more than FK_HOLD_SLOTS
//     (16) slots ahead ends with reason 4 (the composer's requests come from jobs ue_ul_job accepted: <= its early_max
//     10 slots ahead; w_max stays the guard of the entry path).
//   While rq_tt < 0 every hold tick adds spslot and steps rq_ta back one slot (<= 19 steps for bind_lead < 2^20; at
//     most 31, then taken as is); once normalised, t_h has come when the grid is past (rq_ta, rq_tt): slot distance <
//     0, or = 0 and tick >= rq_tt. A request that comes after t_h is answered 3 ticks + the normalisation steps after
//     it (checked in the test bench).
//   - Unchanged: a request that finds its entry; the bind; every other section. The expiry scan never expires the entry
//     that a held request picks up in the same tick.
#include "ue_fack.h"

#ifndef __SYNTHESIS__
bool fk_bench_rst = false;
#ifndef FK_CSIM_DLY_K
#define FK_CSIM_DLY_K 2     // C-sim only: an ack_k write reaches the array this many ticks later (= the bypass depth)
#endif
#ifndef FK_CSIM_DLY_M
#define FK_CSIM_DLY_M 0     // the bind read needs D 0 (schedule gate)
#endif
#endif
#define FK_NBYP 2           // ack_k bypass depth: covers a write stage up to 2 stages after the read stage (gate)

typedef ap_uint<86> fkw_t;  // ACK word: [31:0] handle, [51:32] id (frame [19:10] slot [9:5] pid [4:0]), [52] ok, [84:53] t_arr, [85] valid
typedef ap_uint<34> fkk_t;  // event copy: [31:0] handle, [32] ok, [33] valid

#define FK_OK_EXPR(ev) (ev[60] && !ev[52] && !ev[53] && ev(57, 54) == 0 && !ev[58] && !ev[59])
// an event is kept only for a TB record (kind 1) of the current epoch
#define FK_EV_KEEP(ev) (ev[60] && ap_uint<8>(ev(31, 24)) == epoch)

// C-sim model of the RAM writes (synthesis: plain stores; the bypass registers are updated in both)
#ifndef __SYNTHESIS__
#define FK_RAM_WRITE(x, w, k) fk_csim_write(x, w, k, ack_m, ack_k)
struct FkPend { int x; fkw_t w; fkk_t k; int age; bool m; };
static FkPend fk_pend[16];
static int fk_npend = 0;
static void fk_csim_write(ap_uint<8> x, fkw_t w, fkk_t k, fkw_t *am, fkk_t *ak) {
    if (FK_CSIM_DLY_M == 0) am[x] = w; else fk_pend[fk_npend++] = FkPend{(int)x, w, k, FK_CSIM_DLY_M + 1, true};
    if (FK_CSIM_DLY_K == 0) ak[x] = k; else fk_pend[fk_npend++] = FkPend{(int)x, w, k, FK_CSIM_DLY_K + 1, false};
}
static void fk_csim_age(fkw_t *am, fkk_t *ak) {   // at the start of a tick: writes whose delay has run out land
    int n = 0;
    for (int i = 0; i < fk_npend; i++) {
        if (--fk_pend[i].age <= 0) { if (fk_pend[i].m) am[fk_pend[i].x] = fk_pend[i].w; else ak[fk_pend[i].x] = fk_pend[i].k; }
        else fk_pend[n++] = fk_pend[i];
    }
    fk_npend = n;
}
#else
#define FK_RAM_WRITE(x, w, k) do { ack_m[x] = w; ack_k[x] = k; } while (0)
#endif

// 2. TB event in (or one sweep write): read the old (handle, ok, valid) at the index from ack_k (+ bypass), decide
// ok, write both copies (one write site), push the bypass.
#define FK_BYP_HIT(i, x) (by_v[i] && by_x[i] == (x))
#define FK_TBEV_BLOCK \
    { \
        fk64_t ev; \
        bool wr = false; \
        ap_uint<8> wx = sw_i; \
        fkw_t w = 0; \
        fkk_t kw = 0; \
        if (tbev.read_nb(ev)) { \
            i_tbev = 1; \
            const ap_uint<8> x = ev(7, 0); \
            if (FK_EV_KEEP(ev) && !sw0) { \
                fkk_t k = ack_k[x]; \
                for (int i = FK_NBYP - 1; i >= 0; i--) \
                    if (FK_BYP_HIT(i, x)) k = by_k[i]; \
                const bool again = k[33] && k(31, 0) == ap_uint<32>(ev(31, 0)); \
                const bool okn = FK_OK_EXPR(ev); \
                const bool okw = again ? bool(k[32] && okn) : okn; \
                w(31, 0) = ev(31, 0); \
                w(51, 32) = (ap_uint<20>(ev(41, 32)) << 10) | (ap_uint<20>(ev(46, 42)) << 5) | ap_uint<20>(ev(51, 47)); \
                w[52] = okw; \
                w(84, 53) = tk; \
                w[85] = 1; \
                kw = (ap_uint<34>(1) << 33) | (ap_uint<34>(okw) << 32) | ap_uint<34>(ev(31, 0)); \
                wx = x; wr = true; \
            } else i_evdrop = 1; \
        } \
        if (sw0) { wr = true; sw_i = sw_i + 1; if (sw_i == ap_uint<8>(0)) sw_on = false; }   /* w, kw = 0: invalid */ \
        if (wr) { \
            FK_RAM_WRITE(wx, w, kw); \
            for (int i = FK_NBYP - 1; i > 0; i--) { by_v[i] = by_v[i - 1]; by_x[i] = by_x[i - 1]; by_k[i] = by_k[i - 1]; } \
            by_v[0] = true; by_x[0] = wx; by_k[0] = kw; \
        } \
    }

// sym_start(l) in 122.88 MHz ticks (mu = 1): 0, then 4448 + 4384 (l - 1); a mux of constants, no ROM / product
static inline ap_uint<16> sym_tab(ap_uint<4> l) {
#pragma HLS INLINE
    ap_uint<16> r = 0;
    switch (l) {
        case 1: r = 4448; break;   case 2: r = 8832; break;   case 3: r = 13216; break;  case 4: r = 17600; break;
        case 5: r = 21984; break;  case 6: r = 26368; break;  case 7: r = 30752; break;  case 8: r = 35136; break;
        case 9: r = 39520; break;  case 10: r = 43904; break; case 11: r = 48288; break; case 12: r = 52672; break;
        case 13: r = 57056; break; case 14: r = 61440; break; case 15: r = 65535; break; default: r = 0; break;
    }
    return r;
}
static inline ap_uint<15> abs_slot(ap_uint<10> f, ap_uint<5> s) {
#pragma HLS INLINE
    return ap_uint<15>(f) * 20 + s;
}
// signed slot distance target - now in [-10240, 10240)
static inline ap_int<16> sdist(ap_uint<15> a_t, ap_uint<15> a_n) {
#pragma HLS INLINE
    ap_int<17> d = ap_int<17>(a_t) - ap_int<17>(a_n);
    if (d < 0) d += 20480;
    if (d >= 10240) d -= 20480;
    return ap_int<16>(d);
}
// ticks from now until t_b, wrapped into [-half, half): T = the entry's air time mod M, Gb = now + bind_lead mod M
static inline ap_int<34> twrap(ap_uint<32> T, ap_uint<33> Gb, ap_uint<33> M, ap_uint<33> half) {
#pragma HLS INLINE
    const ap_int<35> d = ap_int<35>(T) - ap_int<35>(Gb);
    const ap_int<35> r = d >= ap_int<35>(half) ? ap_int<35>(d - ap_int<35>(M)) : d < -ap_int<35>(half) ? ap_int<35>(d + ap_int<35>(M)) : d;
    return ap_int<34>(r);
}

void ue_fack(hls::stream<fk64_t> &tbev, hls::stream<u7w_t> &uci, hls::stream<fk32_t> &breq, hls::stream<u7w_t> &pc,
             hls::stream<fk64_t> &ba, hls::stream<fk64_t> &st, ap_uint<32> now, ap_uint<3> afull, ap_uint<1> en,
             ap_uint<17> spslot, ap_uint<20> bind_lead, ap_uint<20> d_uci, ap_uint<5> early_max, ap_uint<4> res_sym,
             ap_uint<32> &n_tbev, ap_uint<32> &n_uci, ap_uint<32> &n_late, ap_uint<32> &n_early, ap_uint<32> &n_dup,
             ap_uint<32> &n_fmt, ap_uint<32> &n_full, ap_uint<32> &n_off, ap_uint<32> &n_bind, ap_uint<32> &n_ack,
             ap_uint<32> &n_nack, ap_uint<32> &n_dflt, ap_uint<32> &n_idmm, ap_uint<32> &n_const, ap_uint<32> &n_req,
             ap_uint<32> &n_req_none, ap_uint<32> &n_expired, ap_uint<32> &n_hold, ap_uint<32> &n_st_drop,
             ap_uint<32> &state, ap_uint<8> epoch, ap_uint<20> w_max, ap_uint<32> &n_req_early, ap_uint<32> &n_ev_drop,
             ap_uint<1> &en_o, ap_uint<16> t_adv, ap_uint<32> &n_wait_bind)
{
#pragma HLS INTERFACE mode=ap_none port=en_o
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=tbev
#pragma HLS INTERFACE mode=axis port=uci
#pragma HLS INTERFACE mode=axis port=breq
#pragma HLS INTERFACE mode=axis port=pc
#pragma HLS INTERFACE mode=axis port=ba
#pragma HLS INTERFACE mode=axis port=st
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=ap_none port=afull
#ifdef FK_XSI   // RTL replay build (tb/xsi): scalars as plain ports, no AXI-Lite block (as U7_XSI)
#pragma HLS INTERFACE mode=ap_none port=en
#pragma HLS INTERFACE mode=ap_none port=spslot
#pragma HLS INTERFACE mode=ap_none port=bind_lead
#pragma HLS INTERFACE mode=ap_none port=d_uci
#pragma HLS INTERFACE mode=ap_none port=early_max
#pragma HLS INTERFACE mode=ap_none port=res_sym
#pragma HLS INTERFACE mode=ap_none port=n_tbev
#pragma HLS INTERFACE mode=ap_none port=n_uci
#pragma HLS INTERFACE mode=ap_none port=n_late
#pragma HLS INTERFACE mode=ap_none port=n_early
#pragma HLS INTERFACE mode=ap_none port=n_dup
#pragma HLS INTERFACE mode=ap_none port=n_fmt
#pragma HLS INTERFACE mode=ap_none port=n_full
#pragma HLS INTERFACE mode=ap_none port=n_off
#pragma HLS INTERFACE mode=ap_none port=n_bind
#pragma HLS INTERFACE mode=ap_none port=n_ack
#pragma HLS INTERFACE mode=ap_none port=n_nack
#pragma HLS INTERFACE mode=ap_none port=n_dflt
#pragma HLS INTERFACE mode=ap_none port=n_idmm
#pragma HLS INTERFACE mode=ap_none port=n_const
#pragma HLS INTERFACE mode=ap_none port=n_req
#pragma HLS INTERFACE mode=ap_none port=n_req_none
#pragma HLS INTERFACE mode=ap_none port=n_expired
#pragma HLS INTERFACE mode=ap_none port=n_hold
#pragma HLS INTERFACE mode=ap_none port=n_st_drop
#pragma HLS INTERFACE mode=ap_none port=state
#pragma HLS INTERFACE mode=ap_none port=epoch
#pragma HLS INTERFACE mode=ap_none port=w_max
#pragma HLS INTERFACE mode=ap_none port=n_req_early
#pragma HLS INTERFACE mode=ap_none port=n_ev_drop
#pragma HLS INTERFACE mode=ap_none port=t_adv
#pragma HLS INTERFACE mode=ap_none port=n_wait_bind
#else
#pragma HLS INTERFACE mode=s_axilite port=en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=spslot bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=bind_lead bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=d_uci bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=early_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=res_sym bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_tbev bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_uci bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_late bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_early bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_dup bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_fmt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_full bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_off bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_bind bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_ack bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_nack bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_dflt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_idmm bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_const bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_req bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_req_none bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_expired bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_hold bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_st_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=epoch bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=w_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_req_early bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_ev_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=t_adv bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_wait_bind bundle=ctrl
#endif
#pragma HLS PIPELINE II = 1 style = flp

    // ---------------------------------------------------------------- state
    // ACK table: the bind word and the event's copy (each 1 read + 1 write per tick); the valid bits are a register so
    // that a reset / en edge clears them at once. DEPENDENCE inter false: the RAM may deliver a word written up to
    // FK_NBYP ticks earlier late; the bypass (the last FK_NBYP writes, registers) overrides it, so every read sees the
    // writes of all earlier ticks and none of its own tick (bind read before the event write in the source). The stage
    // distance (write stage - read stage) of both RAMs is checked after every csynth.
    static fkw_t ack_m[FK_NT];
    static fkk_t ack_k[FK_NT];
#pragma HLS DEPENDENCE variable = ack_m type = inter false
#pragma HLS DEPENDENCE variable = ack_k type = inter false
    static bool sw_on = true;          // the clearing sweep (after a reset and an en 0 -> 1 edge)
    static ap_uint<8> sw_i = 0;
#pragma HLS RESET variable = sw_on
#pragma HLS RESET variable = sw_i
    static bool by_v[FK_NBYP] = {false, false};
    static ap_uint<8> by_x[FK_NBYP];
    static fkk_t by_k[FK_NBYP];
#pragma HLS ARRAY_PARTITION variable = by_v complete
#pragma HLS ARRAY_PARTITION variable = by_x complete
#pragma HLS ARRAY_PARTITION variable = by_k complete
#pragma HLS RESET variable = by_v
    // UCI entries
    static ap_uint<FK_NE> e_v = 0;
#pragma HLS RESET variable = e_v
    static ap_uint<10> e_fr[FK_NE];
    static ap_uint<5> e_sl[FK_NE];
    static ap_uint<15> e_a[FK_NE];      // abs slot = 20 frame + slot
    static ap_uint<4> e_sb[FK_NE];
    static ap_uint<16> e_seq[FK_NE];
    static ap_uint<32> e_T[FK_NE];      // air time of S_b in grid ticks mod M (= 20 frame + slot) spslot + off
    static ap_uint<16> e_lut[FK_NE];
    // the descriptor words in LUTRAM, one read site each (DEPENDENCE inter false: written only while the entry is free,
    // read by the bind >= 5 ticks after the entry's last word)
    static ap_uint<64> e_w0[FK_NE], e_w1[FK_NE], e_w2[FK_NE];
#pragma HLS BIND_STORAGE variable = e_w0 type = ram_s2p impl = lutram
#pragma HLS BIND_STORAGE variable = e_w1 type = ram_s2p impl = lutram
#pragma HLS BIND_STORAGE variable = e_w2 type = ram_s2p impl = lutram
#pragma HLS DEPENDENCE variable = e_w0 type = inter false
#pragma HLS DEPENDENCE variable = e_w1 type = inter false
#pragma HLS DEPENDENCE variable = e_w2 type = inter false
    static ap_uint<4> e_nb[FK_NE];
#pragma HLS ARRAY_PARTITION variable = e_fr complete
#pragma HLS ARRAY_PARTITION variable = e_sl complete
#pragma HLS ARRAY_PARTITION variable = e_a complete
#pragma HLS ARRAY_PARTITION variable = e_sb complete
#pragma HLS ARRAY_PARTITION variable = e_seq complete
#pragma HLS ARRAY_PARTITION variable = e_T complete
#pragma HLS ARRAY_PARTITION variable = e_lut complete
#pragma HLS ARRAY_PARTITION variable = e_nb complete
    // bind words (LUTRAM). DEPENDENCE inter false: the parser writes an entry's words only while the entry is free, and
    // the bind engine reads them only after the entry became valid (VB, >= 2 ticks after the last write) and a request
    // found it (>= 1 more tick): a gap of >= 3 ticks.
    static ap_uint<64> e_b[FK_NE * FK_NB];
#pragma HLS DEPENDENCE variable = e_b type = inter false
    // parser
    static ap_uint<4> ps = 0;          // 0 h0, 1 h1, 2..4 w0..w2, 5 bind words, 6 skip to TLAST, 7 VA, 8 VB
#pragma HLS RESET variable = ps
    static ap_uint<2> p_k = 0;
    static ap_uint<4> p_nb = 0, p_i = 0;
    static ap_uint<8> p_nw = 0;
    static bool p_bad = false, p_full = false, p_offbad = false;
    static ap_uint<4> p_bpos_max = 0;   // checked in VA against the format
    static bool p_srcbad = false;
    static ap_uint<16> p_posm = 0;
    static ap_uint<32> p_ta = 0;        // (20 frame + slot) spslot of the message being parsed (from h0)
    static bool p_frok = false, p_last = false, p_late = false, p_early = false, p_dup = false;
    static ap_uint<3> p_vd = 0;
    // request / bind engine
    static bool rq_v = false;
#pragma HLS RESET variable = rq_v
    static ap_uint<10> rq_fr;
    static ap_uint<5> rq_sl;
    static ap_uint<4> rq_l;
    static ap_uint<2> rq_e;
    static bool rq_bind = false;       // the held request waits for its entry's bind
    static bool rq_ans = false;        // the answer is ready to be written
    static ap_uint<2> rq_n = 0;
    static ap_uint<3> rq_rsn = 0;
#pragma HLS RESET variable = rq_bind
#pragma HLS RESET variable = rq_ans
    static bool rq_wait = false;       // the held request has no entry yet and waits for one or for t_h
#pragma HLS RESET variable = rq_wait
    static ap_uint<15> rq_ta = 0;      // the held request's t_h as (abs slot, tick) - set at intake, normalised in the hold
    static ap_int<22> rq_tt = 0;
    static bool rq_nrm = false;        // rq_tt in [0, spslot) (or 31 steps taken)
    static ap_uint<5> rq_k = 0;        // normalisation steps taken
    static ap_uint<3> bs = 0;          // 0 wait / idle, 1 deciding bits, 2..4 pc w0..w2
#pragma HLS RESET variable = bs
    static ap_uint<4> b_i = 0;
    static ap_uint<32> b_pay = 0;
    static ap_uint<24> b_src = 0, b_marg = 0;
    static ap_uint<16> b_late = 0;
    static ap_int<34> b_t = 0;         // ticks to t_b at the bind tick (<= 0); lateness = -b_t
    static ap_uint<64> b_w0 = 0;
    static ap_uint<32> b_w1hi = 0;     // w1 [63:32] of the bound entry (read once, at the bind's go)
    static ap_uint<24> b_kb = 0, rq_kb = 0;
    static ap_uint<64> p_w0 = 0;       // w0 and w1 [1:0] of the message being parsed (for VA)
    static ap_uint<2> p_w1lo = 0;
    // status queue (4 x 2 words)
    static ap_uint<64> sq0[4], sq1[4];
#pragma HLS ARRAY_PARTITION variable = sq0 complete
#pragma HLS ARRAY_PARTITION variable = sq1 complete
    static ap_uint<2> sq_h = 0;
    static ap_uint<3> sq_n = 0;
    static bool sq_w1 = false;         // the head's w0 is out, w1 next
#pragma HLS RESET variable = sq_n
#pragma HLS RESET variable = sq_w1
    static ap_uint<2> ex_i = 0;
#pragma HLS RESET variable = ex_i
    static ap_uint<32> tk = 0;
    // counters (not reset)
    static ap_uint<32> c_tbev = 0, c_uci = 0, c_late = 0, c_early = 0, c_dup = 0, c_fmt = 0, c_full = 0, c_off = 0,
                       c_bind = 0, c_ack = 0, c_nack = 0, c_dflt = 0, c_idmm = 0, c_const = 0, c_req = 0, c_req_none = 0,
                       c_exp = 0, c_hold = 0, c_stdrop = 0, c_rqearly = 0, c_evdrop = 0, c_wbind = 0;
    static ap_uint<1> en_d = 0;   // en of the previous tick: a 0 -> 1 edge clears both tables
#pragma HLS RESET variable = en_d

#ifndef __SYNTHESIS__
    if (fk_bench_rst) {   // model of the RESET pragmas above (stage reset)
        sw_on = true; sw_i = 0;   // after a reset restarts the sweep a second time
        en_d = 0;
        e_v = 0; ps = 0; rq_v = false; rq_bind = false; rq_ans = false; rq_wait = false; bs = 0; sq_n = 0; sq_w1 = false; ex_i = 0;
        for (int i = 0; i < FK_NBYP; i++) by_v[i] = false;
        return;   // RAM writes in flight still land (worst case for the clear: only the sweep makes them invisible)
    }
    fk_csim_age(ack_m, ack_k);
#endif
    // per-tick event bits (one add per counter at the end)
    ap_uint<1> i_tbev = 0, i_uci = 0, i_late = 0, i_early = 0, i_dup = 0, i_fmt = 0, i_full = 0, i_off = 0, i_bind = 0,
               i_ack = 0, i_nack = 0, i_dflt = 0, i_idmm = 0, i_const = 0, i_req = 0, i_req_none = 0, i_exp = 0,
               i_stdrop = 0, i_rqearly = 0, i_evdrop = 0, i_wbind = 0;
    ap_uint<2> i_hold = 0;

    tk++;
    const ap_uint<32> tk0 = tk;
    const bool en_rise = en && !en_d;
    en_d = en;
    const bool sw0 = sw_on;   // start-of-tick: sweeping (events dropped, bound bits default)
    // start-of-tick copies: each later section decides from these
    const ap_uint<FK_NE> ev0 = e_v;
    const bool rq_v0 = rq_v, rq_bind0 = rq_bind, rq_ans0 = rq_ans, rq_wait0 = rq_wait;
    const ap_uint<2> rq_e0 = rq_e, pk0 = p_k;
    const ap_uint<3> bs0 = bs;
    const ap_uint<32> b_pay0 = b_pay;
    const ap_uint<64> b_w00 = b_w0;
    const ap_uint<24> b_src0 = b_src, b_marg0 = b_marg;
    const ap_uint<16> b_late0 = b_late;
    const ap_uint<32> b_w1hi0 = b_w1hi;
    const ap_uint<24> rq_kb0 = rq_kb;   // the ba write reads the start-of-tick value (stored by the bind engine)
    // ---------------------------------------------------------------- time (from the 'now' port and registers only)
    // bind_lead below 100 us cannot work (ue_ulsrc hold + read-out): clamped, so 0 is never "bind at air"
    const ap_uint<20> bl = bind_lead < 12288 ? ap_uint<20>(12288) : bind_lead;
    const ap_int<22> khb = ap_int<22>(t_adv) + ap_int<22>(bl);   // the held request's t_h = sym_start(l) - khb (ports only)
    const ap_uint<10> n_fr = now(30, 21);
    const ap_uint<5> n_sl = now(20, 16);
    const ap_uint<16> n_tk = now(15, 0);
    const ap_uint<15> a_now = abs_slot(n_fr, n_sl);
    const ap_uint<33> M = ap_uint<33>(spslot) * 20480, half = ap_uint<33>(spslot) * 10240;
    const ap_uint<34> g = ap_uint<34>(ap_uint<32>(a_now * spslot)) + n_tk + bl;
    const ap_uint<33> Gb = g >= ap_uint<34>(M) ? ap_uint<33>(g - M) : ap_uint<33>(g);
    ap_int<34> tt[FK_NE];   // ticks from now until each entry's t_b (<= 0: t_b has come)
#pragma HLS ARRAY_PARTITION variable = tt complete
    bool far[FK_NE];
#pragma HLS ARRAY_PARTITION variable = far complete
    for (int j = 0; j < FK_NE; j++) {
        tt[j] = twrap(e_T[j], Gb, M, half);
        far[j] = tt[j] > ap_int<34>(w_max);
    }
    // the held request's t_h against the grid (no product: slot distance + tick compare)
    const ap_int<16> dh = sdist(rq_ta, a_now);
    const bool h_due = dh < 0 || (dh == 0 && ap_int<22>(n_tk) >= rq_tt);
    const bool h_far = dh > ap_int<16>(FK_HOLD_SLOTS);
    const bool rq_nrm0 = rq_nrm;
    // the message being parsed (entry p_k): lateness, earliness and duplicate as of this tick, latched at its last word
    const bool tk_late = tt[pk0] < ap_int<34>(d_uci);
    const bool tk_early = sdist(e_a[pk0], a_now) > ap_int<16>(early_max);
    bool tk_dup = false;
    for (int j = 0; j < FK_NE; j++)
        if (ev0[j] && j != pk0 && e_fr[j] == e_fr[pk0] && e_sl[j] == e_sl[pk0]) tk_dup = true;
    bool sq_push = false;
    ap_uint<64> sq_in0 = 0, sq_in1 = 0;

    // ---------------------------------------------------------------- 1. bind engine
    if (bs == 0 && rq_v0 && rq_bind0 && !rq_ans) {
        const ap_uint<2> e = rq_e0;
        const bool go = tt[e] <= 0;
        if (go) { const ap_uint<64> w1 = e_w1[e]; bs = 1; b_i = 0; b_pay = w1(31, 0); b_w1hi = w1(63, 32); b_src = 0; b_marg = 0xFFFFFF; b_t = tt[e]; }
    } else if (bs == 1) {
        const ap_uint<2> e = rq_e0;
        if (b_i < e_nb[e]) {
            const ap_uint<64> b = e_b[ap_uint<5>(e) * FK_NB + b_i];
            const ap_uint<32> tag = b(31, 0);
            const ap_uint<20> id = (ap_uint<20>(b(41, 32)) << 10) | (ap_uint<20>(b(46, 42)) << 5) | ap_uint<20>(b(51, 47));
            const ap_uint<4> pos = b(55, 52);
            const ap_uint<2> src = b(57, 56);
            const ap_uint<8> x = tag(7, 0);
            const fkw_t w = ack_m[x];   // no bypass: schedule gate ack_m D 0
            ap_uint<3> code;
            bool bit;
            if (src == 0) { code = FKS_CNACK; bit = false; i_const = 1; }
            else if (src == 1) { code = FKS_CACK; bit = true; i_const = 1; }
            else {
                const bool v = w[85] && !sw0;
                const ap_uint<32> h = w(31, 0);
                const ap_uint<20> rid = w(51, 32);
                const bool ok = w[52];
                const bool hm = v && h == tag && ap_uint<8>(tag(31, 24)) == epoch, im = rid == id;
                if (!hm) { code = FKS_DFLT; bit = false; i_dflt = 1; }
                else if (!im) { code = FKS_IDMM; bit = false; i_idmm = 1; }
                else {
                    code = ok ? FKS_ACK : FKS_NACK; bit = ok;
                    i_ack = ok; i_nack = !ok;
                    const ap_uint<32> m = tk0 - ap_uint<32>(w(84, 53));
                    const ap_uint<24> ms = m >= 0xFFFFFF ? ap_uint<24>(0xFFFFFE) : ap_uint<24>(m);
                    if (ms < b_marg) b_marg = ms;
                }
            }
            b_pay[pos] = bit;
            b_src(3 * b_i + 2, 3 * b_i) = code;
            b_i++;
        } else {
            ap_uint<64> w0 = e_w0[e];
            if (w0(1, 0) == 0) {
                const ap_uint<2> li = b_pay(1, 0);
                w0(25, 22) = e_lut[e](4 * li + 3, 4 * li);
            }
            b_w0 = w0;
            const ap_uint<12> p0 = w0(42, 34), p1 = w0(51, 43);
            const ap_uint<12> kb0 = (p0 << 3) + (p0 << 2);
            const ap_uint<12> kh = (p1 << 3) + (p1 << 2);
            const ap_uint<12> kb1 = w0(1, 0) == 0 && w0[15] ? kh : kb0;
            b_kb = (ap_uint<24>(kb1) << 12) | ap_uint<24>(kb0);
            rq_kb = b_kb;   // stored here (read by the ba write only after rq_ans, >= 3 ticks later); was at pc w2 (forwarded)
            const ap_int<34> lt = -b_t;
            b_late = lt >= (ap_int<34>(0xFFFF) << 4) ? ap_uint<16>(0xFFFF) : lt < 0 ? ap_uint<16>(0) : ap_uint<16>(lt >> 4);
            bs = 2;
        }
    }

    FK_TBEV_BLOCK

    bool rq_taken = false, srch = false;
    ap_uint<10> kf = rq_fr;
    ap_uint<5> ks = rq_sl;
    ap_uint<4> kl = rq_l;
    if (!rq_v0) {
        fk32_t r;   // breq stays 32 bit
        if (breq.read_nb(r)) {
            rq_taken = true; srch = true;
            i_req = 1;
            kf = r(9, 0); ks = r(14, 10); kl = r(18, 15);
            rq_v = true; rq_fr = kf; rq_sl = ks; rq_l = kl; rq_bind = false; rq_ans = false; rq_wait = false;
            // t_h = (abs slot, sym_start(l) - t_adv - bind_lead), normalised during the hold sym_start(l) from a constant mux;
            // t_adv + bind_lead (khb) is computed from the ports at the top of the tick
            const ap_uint<16> sy = sym_tab(kl);
            rq_ta = abs_slot(kf, ks);
            rq_tt = ap_int<22>(sy) - khb;
            rq_nrm = false; rq_k = 0;
        }
    }
    else if (rq_wait0) srch = true;
    bool found = false;
    ap_uint<2> fe = 0;
    for (int j = 0; j < FK_NE; j++)
        if (ev0[j] && e_fr[j] == kf && e_sl[j] == ks) { found = true; fe = j; }
    found = found && srch;
    if (srch) {
        rq_e = fe;
        rq_wait = false;
        if (!en) { rq_ans = true; rq_n = 0; rq_rsn = FKR_OFF; i_req_none = 1; }
        else if (found && e_sb[fe] == kl) {
            if (far[fe]) { rq_ans = true; rq_n = 0; rq_rsn = FKR_EARLYREQ; i_rqearly = 1; i_req_none = 1; }
            else { rq_bind = true; i_wbind = !rq_taken; }
        }
        else if (found) { rq_ans = true; rq_n = 0; rq_rsn = e_sb[fe] > kl ? FKR_LATER : FKR_NONE; i_req_none = 1; }
        else if (rq_taken) rq_wait = true;   // no entry: hold (t_h is evaluated once normalised)
        else if (!rq_nrm0) rq_wait = true;
        else if (h_due) { rq_ans = true; rq_n = 0; rq_rsn = FKR_NONE; i_req_none = 1; }
        else if (h_far) { rq_ans = true; rq_n = 0; rq_rsn = FKR_EARLYREQ; i_rqearly = 1; i_req_none = 1; }
        else rq_wait = true;
    }
    // normalisation of the held request's t_h, one step per hold tick
    if (rq_v0 && rq_wait0 && !rq_nrm0) {
        if (rq_tt < 0 && rq_k != 31) { rq_tt = rq_tt + ap_int<22>(spslot); rq_ta = rq_ta == 0 ? ap_uint<15>(20479) : ap_uint<15>(rq_ta - 1); rq_k++; }
        else rq_nrm = true;
    }

    // ---------------------------------------------------------------- 4. UCI parser
    if (ps == 7) {   // VA: format check and verdict from the registers of the message (all latched by now)
        const ap_uint<2> k = pk0;
        const ap_uint<64> w0 = p_w0;   // latched while parsing (the stored words have one read site each)
        const ap_uint<2> fmt = w0(1, 0);
        const ap_uint<4> S = w0(10, 7), L = w0(14, 11);
        const ap_uint<5> nbit = w0(33, 29), nprb = w0(56, 52);
        bool fok = p_frok && !p_bad && !p_srcbad && !p_full;
        fok = fok && !p_offbad;
        fok = fok && fmt <= 2 && L >= 1 && ap_uint<5>(S) + L <= 14 && S == e_sb[k] && S >= res_sym;
        fok = fok && L <= 2;   // F1 (L >= 4) refused
        if (fmt == 0) fok = fok && L <= 2 && p_bpos_max <= 1 && w0(25, 22) == e_lut[k](4 * p_w1lo + 3, 4 * p_w1lo);
        if (fmt == 1) fok = fok && L >= 4 && nbit <= 2 && (p_nb == 0 || p_bpos_max < nbit);
        if (fmt == 2) fok = fok && nbit >= 3 && nbit <= 11 && nprb >= 1 && nprb <= 16 && L <= 2 && (p_nb == 0 || p_bpos_max < nbit);
        ap_uint<3> v = FKV_SENT;
        if (p_full) v = FKV_FULL;
        else if (!fok) v = FKV_FMT;
        else if (!en) v = FKV_OFF;
        else if (p_early) v = FKV_EARLY;
        else if (p_late) v = FKV_LATE;
        else if (p_dup) v = FKV_DUP;
        p_vd = v;
        ps = 8;
    } else if (ps == 8) {   // VB: act on the verdict
        const ap_uint<2> k = pk0;
        const ap_uint<3> v = p_vd;
        if (v == FKV_SENT) { e_v[k] = 1; i_uci = 1; }
        else {
            i_full = v == FKV_FULL; i_fmt = v == FKV_FMT; i_off = v == FKV_OFF; i_early = v == FKV_EARLY;
            i_late = v == FKV_LATE; i_dup = v == FKV_DUP;
            sq_push = true;
            sq_in0 = p_full ? ap_uint<64>(FK_ST_W0(0, 0, 0, v, 0, 0, 0))   // not stored: no header
                            : ap_uint<64>(FK_ST_W0(e_fr[k], e_sl[k], e_seq[k], v, 0, 0, e_nb[k]));
            sq_in1 = ap_uint<64>(0xFFFFFF) << 24;
        }
        ps = p_last ? ap_uint<4>(0) : ap_uint<4>(6);
    } else {
        u7w_t w;
        if (uci.read_nb(w)) {
            const ap_uint<64> d = w.data;
            const bool last = w.last;
            const ap_uint<2> k = pk0;
            bool endw = false;   // the message's last expected word was consumed
            if (ps == 0) {
                p_bad = d(7, 0) != 0x46 || d(19, 16) > FK_NB || d(15, 8) != ap_uint<8>(4) + d(19, 16) || d(34, 30) >= 20;
                p_nb = d(19, 16); p_nw = d(15, 8); p_i = 0; p_srcbad = false; p_bpos_max = 0; p_posm = 0; p_offbad = false;
                // target = the first free entry (written in place; valid only at a good end)
                p_full = ev0 == ap_uint<FK_NE>((1 << FK_NE) - 1);
                ap_uint<2> f = 0;
                for (int j = FK_NE - 1; j >= 0; j--)
                    if (!ev0[j]) f = j;
                p_k = f;
                const ap_uint<15> a = abs_slot(d(29, 20), d(34, 30));
                p_ta = ap_uint<32>(a * spslot);
                if (!p_full) { e_fr[f] = d(29, 20); e_sl[f] = d(34, 30); e_a[f] = a; e_sb[f] = d(38, 35); e_seq[f] = d(54, 39); e_nb[f] = d(19, 16); }
                if (last) { endw = true; p_bad = true; }   // a one-word message ends here (format error)
                else ps = 1;
            } else if (ps == 1) {
                const ap_int<32> off = d(31, 0);
                p_offbad = off < -ap_int<32>(spslot) || off >= ap_int<32>(spslot);
                // T = (p_ta + off) mod M; exact for |off| < spslot (else FMT)
                const ap_int<35> s = ap_int<35>(p_ta) + off;
                const ap_int<35> sr = s < 0 ? ap_int<35>(s + ap_int<35>(M)) : s >= ap_int<35>(M) ? ap_int<35>(s - ap_int<35>(M)) : s;
                if (!p_full) { e_T[k] = ap_uint<32>(sr); e_lut[k] = d(47, 32); }
                ps = 2;
            } else if (ps <= 4) {
                if (!p_full) {
                    if (ps == 2) e_w0[k] = d;
                    else if (ps == 3) e_w1[k] = d;
                    else e_w2[k] = d;
                }
                if (ps == 2) p_w0 = d;
                if (ps == 3) p_w1lo = d(1, 0);
                if (ps == 4 && p_nb == 0) endw = true;
                else ps = ps == 4 ? ap_uint<4>(5) : ap_uint<4>(ps + 1);
            } else if (ps == 5) {
                if (!p_full && p_i < FK_NB) e_b[ap_uint<5>(k) * FK_NB + p_i] = d;
                if (d(57, 56) == 3 || p_posm[d(55, 52)]) p_srcbad = true;
                p_posm[d(55, 52)] = 1;
                if (d(55, 52) > p_bpos_max) p_bpos_max = d(55, 52);
                const ap_uint<4> pi1 = p_i + 1;
                p_i = pi1;
                if (pi1 == p_nb) endw = true;
            }
            // the message ends at its last expected word (must carry TLAST) or at an early TLAST; ps 6 = skipping a bad
            // message to its TLAST
            if (endw || (last && ps >= 1 && ps <= 5)) {
                p_frok = last && endw;
                p_last = last;
                p_late = tk_late; p_early = tk_early; p_dup = tk_dup;
                ps = 7;
            } else if (ps == 6 && last) {
                ps = 0;
            }
        }
    }

    // ---------------------------------------------------------------- 5. expiry scan (one entry per tick)
    {
        const ap_uint<2> j = ex_i;
        ex_i++;
        if (ev0[j] && !(rq_v0 && rq_bind0 && rq_e0 == j) && !rq_taken && !(found && fe == j) && tt[j] < -ap_int<34>(spslot) && !sq_push) {
            e_v[j] = 0; i_exp = 1;
            sq_push = true;
            sq_in0 = FK_ST_W0(e_fr[j], e_sl[j], e_seq[j], FKV_EXPIRED, 0, 0, e_nb[j]);
            sq_in1 = ap_uint<64>(0xFFFFFF) << 24;
        }
    }

    // ---------------------------------------------------------------- 6. outputs (one write site each)
    // pc: the bound descriptor (all three words only after the bits are decided). The two sections never write bs in the
    // same tick
    if (bs0 >= 2 && bs0 <= 4) {
        if (afull[0]) i_hold = 1;
        else if (bs0 == 4 && sq_push) {
            /* one tick: another status record took this tick's queue write */ }
        else {
            const ap_uint<2> e = rq_e0;
            u7w_t o; o.keep = -1; o.strb = -1;
            if (bs0 == 2) { o.data = b_w00; o.last = 0; }
            else if (bs0 == 3) { o.data = (ap_uint<64>(b_w1hi0) << 32) | ap_uint<64>(b_pay0); o.last = 0; }
            else { o.data = e_w2[e]; o.last = 1; }
            pc.write(o);
            if (bs0 == 4) {
                bs = 0; rq_ans = true; rq_n = 1; rq_rsn = FKR_BOUND; i_bind = 1;
                sq_push = true;
                sq_in0 = FK_ST_W0(e_fr[e], e_sl[e], e_seq[e], FKV_SENT, b_pay0(10, 0), b_w00(25, 22), e_nb[e]);
                sq_in1 = ap_uint<64>(b_src0) | (ap_uint<64>(b_marg0) << 24) | (ap_uint<64>(b_late0) << 48);
                e_v[e] = 0;
            } else bs = bs0 + 1;
        }
    }
    // ba: the held request's answer
    if (rq_v0 && rq_ans0) {
        if (afull[1]) i_hold = i_hold + 1;
        else {
            const bool kbv = rq_n != 0;
            ba.write(fk64_t(rq_fr) | (fk64_t(rq_sl) << 10) | (fk64_t(rq_l) << 15) | (fk64_t(rq_n) << 19) | (fk64_t(rq_rsn) << 21)
                     | (kbv ? fk64_t((fk64_t(1) << 56) | (fk64_t(rq_kb0) << 32)) : fk64_t(0)));
            rq_v = false; rq_ans = false; rq_bind = false;
        }
    }
    // st: the status queue
    ap_uint<3> sqn = sq_n;
    if (sqn != 0 && !afull[2]) {
        const ap_uint<2> h = sq_h;
        if (!sq_w1) { st.write(sq0[h]); sq_w1 = true; }
        else { st.write(sq1[h]); sq_w1 = false; sq_h++; sqn--; }
    }
    if (sq_push) {
        if (sqn < 4) {   // sqn may have just been decremented: the slot freed this tick is reusable
            const ap_uint<2> t = sq_h + ap_uint<2>(sqn);
            sq0[t] = sq_in0; sq1[t] = sq_in1; sqn++;
        } else i_stdrop = 1;
    }
    sq_n = sqn;

    if (en_rise) { sw_on = true; sw_i = 0; e_v = 0; }
    c_tbev += i_tbev; c_uci += i_uci; c_late += i_late; c_early += i_early; c_dup += i_dup; c_fmt += i_fmt;
    c_full += i_full; c_off += i_off; c_bind += i_bind; c_ack += i_ack; c_nack += i_nack; c_dflt += i_dflt;
    c_idmm += i_idmm; c_const += i_const; c_req += i_req; c_req_none += i_req_none; c_exp += i_exp; c_hold += i_hold;
    c_stdrop += i_stdrop; c_rqearly += i_rqearly; c_evdrop += i_evdrop; c_wbind += i_wbind;
    n_req_early = c_rqearly; n_ev_drop = c_evdrop; n_wait_bind = c_wbind;
    n_tbev = c_tbev; n_uci = c_uci; n_late = c_late; n_early = c_early; n_dup = c_dup; n_fmt = c_fmt; n_full = c_full;
    n_off = c_off; n_bind = c_bind; n_ack = c_ack; n_nack = c_nack; n_dflt = c_dflt; n_idmm = c_idmm; n_const = c_const;
    n_req = c_req; n_req_none = c_req_none; n_expired = c_exp; n_hold = c_hold; n_st_drop = c_stdrop;
    en_o = en;
    state = ap_uint<32>(ps) | (ap_uint<32>(bs) << 4) | (ap_uint<32>(rq_v) << 7) | (ap_uint<32>(rq_bind) << 8)
            | (ap_uint<32>(rq_ans) << 9) | (ap_uint<32>(e_v) << 12) | (ap_uint<32>(sq_n) << 16) | (ap_uint<32>(sw_on) << 20)
            | (ap_uint<32>(rq_wait) << 21);
}
