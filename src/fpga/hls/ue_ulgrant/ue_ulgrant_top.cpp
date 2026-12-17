// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant_top.cpp: F-PUSCH: turns an uplink grant (DCI) into a MAC PDU and a PUSCH job without software.
#include <string.h>
#include "ue_ulgrant_top.h"
#include "oai_tables.h"
#include "ue_ulgrant_plan_core.h"
#include "fp_crc32_mat.h"
#include "hls_fence.h"
#include "ue_fpusch_g16.h"
// Model: ue_ulgrant.cpp fp_slot_dl.
#define UG_DL(r) ((r)(2, 0) == 0)
#include "fp_arith.h" // the model's pure arithmetic, shared source (was: the whole model inside namespace fpm)

#ifndef __SYNTHESIS__
uint32_t ug_csim_gather = 0;
bool ug_csim_reset = false;
#endif

// v0.5: the padding bytes of TB word k: pad_byte at byte positions [p1, T) (after the LCID-63 subheader), else 0
static ap_uint<64> padmask(ap_uint<13> k, ap_uint<20> p1, ap_uint<20> T, ap_uint<8> pb)
{
#pragma HLS INLINE
  ap_uint<64> v = 0;
  for (int b = 0; b < 8; b++) {
#pragma HLS UNROLL
    const ap_uint<20> x = (ap_uint<20>(k) << 3) + b;
    if (x >= p1 && x < T)
      v(8 * b + 7, 8 * b) = pb;
  }
  return v;
}

#define NS 20480
#define HALF 10240

struct rfd_t {
  unsigned char word, lsb, width;
  const char *name;
};
static constexpr rfd_t RFD[RF_N] = {FP_REC_FIELDS};
template <int F> static inline void rput(ap_uint<64> w[FP_REC_WORDS], ap_uint<64> v)
{
#pragma HLS INLINE
  constexpr unsigned W = RFD[F].word, L = RFD[F].lsb, N = RFD[F].width;
  w[W](L + N - 1, L) = v(N - 1, 0);
}

static ap_uint<15> uabs(ap_uint<10> f, ap_uint<5> s)
{
#pragma HLS INLINE
  return ap_uint<15>(f) * 20 + s;
}
static ap_uint<15> udist(ap_uint<15> a, ap_uint<15> b)
{
#pragma HLS INLINE
  return b >= a ? ap_uint<15>(b - a) : ap_uint<15>(ap_uint<16>(b) + NS - a);
}
static ap_uint<15> uadd(ap_uint<15> a, ap_uint<16> k)
{
#pragma HLS INLINE
  const ap_uint<17> x = ap_uint<17>(a) + k;
  return x >= NS ? ap_uint<15>(x - NS) : ap_uint<15>(x);
}
static ap_uint<5> umod20(ap_uint<15> a)
{
#pragma HLS INLINE
  return a % 20;
}

// the decision as the model's fp_dec_t (only what the job / record / store need)
struct ugdec_t {
  bool ours, ndi_upd, newdata;
  ap_uint<2> ctx, serve;
  ap_uint<6> reason;
  ap_uint<15> dl_abs, ul_abs;
  ap_uint<4> pid, qm, tda, S, L;
  ap_uint<1> ndi, scid, bg2;
  ap_uint<2> rv, cdm, tpc;
  ap_uint<5> mcs;
  ap_uint<6> C;
  ap_uint<9> rb_start, n_prb, bwp_start;
  ap_uint<14> dmrs;
  ap_uint<16> r, data_scr, dmrs_scr;
  ap_uint<20> tbs;
  ap_uint<24> G;
  ap_uint<6> ph, pcmax_b;
};

#define UG_STKV(v) (v)
static ap_uint<32> crc8(ap_uint<32> c, ap_uint<64> v)
{
#pragma HLS INLINE
  ap_uint<32> n;
  for (int i = 0; i < 32; i++) {
#pragma HLS UNROLL
    n[i] = (c & ap_uint<32>(FPC_C8[i])).xor_reduce() ^ (v & ap_uint<64>(FPC_D8[i])).xor_reduce();
  }
  return n;
}
static ap_uint<32> crc1(ap_uint<32> c, ap_uint<8> b)
{
#pragma HLS INLINE
  ap_uint<32> n;
  for (int i = 0; i < 32; i++) {
#pragma HLS UNROLL
    n[i] = (c & ap_uint<32>(FPC_C1[i])).xor_reduce() ^ (b & ap_uint<8>(FPC_D1[i])).xor_reduce();
  }
  return n;
}

void ue_ulgrant(hls::stream<ugf_t> &fork, hls::stream<dirw_t> &dir, hls::stream<ugw_t> &job, hls::stream<ugw_t> &rec,
                ap_uint<64> *ddr, const ap_uint<32> tab[FPT_WORDS], hls::stream<ap_uint<32> > &now, volatile ap_uint<16> *g_base0,
                volatile ap_uint<16> *g_base1, volatile ap_uint<18> *g_rd0, volatile ap_uint<18> *g_rd1, volatile ap_uint<9> *g_ack,
                ap_uint<32> cnt[FPC_N], ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=fork
#pragma HLS INTERFACE mode=axis port=dir
#pragma HLS INTERFACE mode=axis port=job
#pragma HLS INTERFACE mode=axis port=rec
// The board's DDR path starts with a shared-access (SASD) crossbar that carries ONE transaction at a time, so every
// burst paid a full round trip (~33 rf clocks): 1.53 clocks per 64-bit word measured on the board, ~1.13 with
// 256-beat bursts. 2 outstanding x 256 = the same 512-beat read / write buffers as 8 x 64 (no BRAM change), and
// enough in flight to hide ~4 us of DDR latency behind a SAMD crossbar.
#pragma HLS INTERFACE mode=m_axi port=ddr offset=off bundle=gmem max_read_burst_length=256 max_write_burst_length=256 num_read_outstanding=2 num_write_outstanding=2 depth=1048576
// Block design: now_dout = the time bus, now_empty_n tied 1, now_read open (a pop of a wire).
#pragma HLS INTERFACE mode=ap_fifo port=now
// the wires to ue_ulstage are `register`ed - a plain ap_none output with two write sites (reset pass, end of pass) is
// 'bx between its writes in the generated RTL (synthesis may then drive anything), and ue_ulstage samples them at any
// time.
#pragma HLS INTERFACE mode=ap_none port=g_base0 register
#pragma HLS INTERFACE mode=ap_none port=g_base1 register
#pragma HLS INTERFACE mode=ap_none port=g_rd0 register
#pragma HLS INTERFACE mode=ap_none port=g_rd1 register
#pragma HLS INTERFACE mode=ap_none port=g_ack register
#pragma HLS INTERFACE mode=s_axilite port=tab bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cnt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
  // ---------------------------------------------------------------------------------------------- state
  static bool inited = false;
#pragma HLS RESET variable=inited
  // HARQ (per pid): OAI's last NDI (-1 none) and TBS / R mirror, the TB-store entry
  static ap_int<2> h_last[16];
  static ap_uint<20> h_mtbs[16];
  static ap_uint<16> h_mr[16];
  static bool h_munk[16], h_stv[16];
  static ap_uint<8> h_step[16];
  static ap_uint<20> h_sttbs[16];
#pragma HLS ARRAY_PARTITION variable=h_last type=complete
#pragma HLS ARRAY_PARTITION variable=h_munk type=complete
#pragma HLS ARRAY_PARTITION variable=h_stv type=complete
  static ap_uint<16> tag[64];        // DUP / framed: slot + 1 of the job already sent for slot & 63
  static ap_uint<44> dent[2][256];   // directory: len [15:0], lcid [21:16], lcg [24:22], off [42:25], sent [43]
#pragma HLS ARRAY_PARTITION variable=dent type=complete dim=1
  static ap_uint<16> q_base[2], q_next[2];
  static ap_uint<18> q_rd[2];
#pragma HLS ARRAY_PARTITION variable=q_base type=complete
#pragma HLS ARRAY_PARTITION variable=q_next type=complete
#pragma HLS ARRAY_PARTITION variable=q_rd type=complete
  static ap_int<33> lc_base[8];
#pragma HLS ARRAY_PARTITION variable=lc_base type=complete
  static ap_uint<8> epoch;
  static bool arm_v, dis_v, fr_v, crnti_v, tat_valid, phr_pend, bsr_per, a_nonint;
  static ap_uint<15> s_arm, s_dis, fr_next;
  static ap_uint<16> tat_end, crnti, rec_seq;
  static ap_uint<16> arm_gen; // v0.2: the gen of the arm taken last
  static ap_uint<8> phr_seq, bsr_seq;
  static ap_int<16> ta_cur, a_pl;
  static ap_uint<10> ta_slot;
  static ap_int<8> p_o, f_pc;
  static ap_uint<32> cn[FPC_N];      // counters
  static ap_uint<64> tbuf[FPT_STORE_W]; // the TB buffer
#pragma HLS BIND_STORAGE variable=tbuf type=ram_2p impl=uram

#ifndef __SYNTHESIS__
  if (ug_csim_reset) {
    inited = false;
    ug_csim_reset = false;
  }
#endif
  // ---------------------------------------------------------------------------------------------- reset pass
  if (!inited) {
  ini:
    for (int i = 0; i < 64; i++) {
#pragma HLS PIPELINE II = 1
      tag[i] = 0;
      if (i < 16) {
        h_last[i] = -1, h_mtbs[i] = 0, h_mr[i] = 0, h_munk[i] = false, h_stv[i] = false, h_step[i] = 0, h_sttbs[i] = 0;
      }
      if (i < 8)
        lc_base[i] = 0;
      if (i < 2)
        q_base[i] = 0, q_next[i] = 0, q_rd[i] = 0;
    }
    epoch = 0, arm_v = false, dis_v = false, fr_v = false, crnti_v = false, tat_valid = false, phr_pend = false;
    bsr_per = false, a_nonint = false, s_arm = 0, s_dis = 0, fr_next = 0, tat_end = 0, crnti = 0, rec_seq = 0;
    arm_gen = 0;
    phr_seq = 0, bsr_seq = 0, ta_cur = 0, a_pl = 0, ta_slot = 0, p_o = 0, f_pc = 0;
    *g_base0 = 0, *g_base1 = 0, *g_rd0 = 0, *g_rd1 = 0, *g_ack = 0;
    inited = true;
    state = 0;
    return;
  }

  // sample 1 of `now`: taken in the event branch below, AFTER a fork record has been read whole; a dir pass takes none
  ap_uint<32> n0 = 0;
  ap_uint<15> now_abs = 0;
  ap_uint<16> now_tick = 0;
  const ap_uint<32> wmode = tab[FPT_MODE];
  const ap_uint<2> mode = wmode(9, 8);
  // v0.2: the table generation; the arm holds only while it equals the arm's gen (model gen_ok)
  const ap_uint<16> wgen = tab[FPT_GEN](15, 0);
  const bool gen_ok = wgen == arm_gen;
  const bool gen_srv = gen_ok;

  ap_uint<64> rw[FP_REC_WORDS]; // the record of this pass
#pragma HLS ARRAY_PARTITION variable=rw type=complete
  bool have_rec = false;
  for (int i = 0; i < FP_REC_WORDS; i++) {
#pragma HLS UNROLL
    rw[i] = 0;
  }
  // a record's common head (fp_rec): magic, kind, epoch, seq, DL / UL slot, reason; queue next seqs
#define REC_HEAD(kind_, dl_, ul_, reason_)                                                                                \
  do {                                                                                                                  \
    rput<RF_MAGIC>(rw, FP_REC_MAGIC);                                                                                   \
    rput<RF_KIND>(rw, kind_);                                                                                           \
    rput<RF_EPOCH>(rw, epoch);                                                                                          \
    rput<RF_SEQ>(rw, rec_seq);                                                                                          \
    rec_seq++;                                                                                                          \
    rput<RF_DLF>(rw, ap_uint<15>(dl_) / 20);                                                                            \
    rput<RF_DLS>(rw, ap_uint<15>(dl_) % 20);                                                                            \
    rput<RF_ULF>(rw, ap_uint<15>(ul_) / 20);                                                                            \
    rput<RF_ULS>(rw, ap_uint<15>(ul_) % 20);                                                                            \
    rput<RF_REASON>(rw, reason_);                                                                                       \
    rput<RF_HI_NEXT>(rw, q_next[0]);                                                                                    \
    rput<RF_LO_NEXT>(rw, q_next[1]);                                                                                    \
    have_rec = true;                                                                                                    \
  } while (0)
#define INC(i, d)                                                                                                       \
  do {                                                                                                                  \
    cn[i] += (d);                                                                                                       \
    cnt[i] = cn[i];                                                                                                     \
  } while (0)
  // the TB-store entries all invalid (stored-TB rule: at arm, inv_all, drop marker, FLUSH)
#define INV_ALL()                                                                                                       \
  do {                                                                                                                  \
    for (int p_ = 0; p_ < 16; p_++) {                                                                                   \
      _Pragma("HLS UNROLL") h_stv[p_] = false;                                                                          \
    }                                                                                                                   \
  } while (0)

  // write the record of this pass to `rec` (9 words, TLAST on the last) and clear it for the next one
#define REC_OUT()                                                                                                       \
  do {                                                                                                                  \
    INC(FPC_RECS, 1);                                                                                                   \
    for (int i_ = 0; i_ < FP_REC_WORDS; i_++) {                                                                         \
      _Pragma("HLS PIPELINE II = 1") ugw_t x_;                                                                          \
      x_.data = rw[i_], x_.keep = -1, x_.strb = -1, x_.last = i_ == FP_REC_WORDS - 1;                                   \
      rec.write(x_);                                                                                                    \
    }                                                                                                                   \
    /* cleared AFTER the loop - cleared inside it, csynth gave the loop module an rw input AND output per */  \
    /* word; the parent took the cleared value at once and a stalled stage (rec back-pressure) re-read it: 0 words */  \
    for (int i_ = 0; i_ < FP_REC_WORDS; i_++) {                                                                         \
      _Pragma("HLS UNROLL") rw[i_] = 0;                                                                                 \
    }                                                                                                                   \
    have_rec = false;                                                                                                   \
  } while (0)

  if (!dir.empty()) {
    // ============================================================================================ 1. a dir word
    const dirw_t d = dir.read();
    const ap_uint<4> k = d(71, 68);
    if (k == DK_FLUSH) { // NDI kept
      epoch = d(7, 0);
      q_base[0] = 0, q_base[1] = 0, q_next[0] = 0, q_next[1] = 0, q_rd[0] = 0, q_rd[1] = 0;
      INV_ALL();
      arm_v = false, dis_v = false, fr_v = false;
      INC(FPC_FLUSH, 1);
      REC_HEAD(FK_ARM, 0, 0, FR_OFF);
    } else if (k == DK_BASE) {
      lc_base[d(34, 32)] = ap_int<32>(d(31, 0));
    } else if (k == DK_CTL) { // fp_ctl_apply
      const ap_uint<2> b = d(65, 64);
      const ap_uint<64> c = d(63, 0);
      if (b == 0) {
        const ap_uint<15> sa = uabs(c(10, 1), c(15, 11));
        const ap_uint<16> cg = c(47, 32);
        const bool gref = c[0] && (cg == 0 || wgen == 0 || cg != wgen); // v0.2: state unchanged
        if (gref) {
          INC(FPC_REF0 + FR_GEN, 1);
        } else if (c[0]) {
          arm_gen = cg;
          arm_v = true, s_arm = sa, dis_v = false;
          crnti = c(31, 16), crnti_v = true;
          INV_ALL();
          INC(FPC_INV_ALL, 1);
          fr_v = true, fr_next = sa;
        clr:
          for (int i = 0; i < 64; i++) {
#pragma HLS PIPELINE II = 1
            tag[i] = 0;
          }
        } else
          dis_v = true, s_dis = sa;
        REC_HEAD(FK_ARM, 0, sa, gref ? FR_GEN : FR_OK);
        rput<RF_NDI>(rw, c[0]);
      } else if (b == 1) {
        if (c[0])
          bsr_per = true, bsr_seq = c(15, 8);
        if (c[16])
          phr_pend = true, phr_seq = c(31, 24);
        ta_cur = ap_int<16>(c(47, 32));
        ta_slot = c(57, 48);
        if (c[58]) {
          INV_ALL();
          INC(FPC_INV_ALL, 1);
        }
        tat_valid = c[59];
        if (c[60]) { // ndi_reset (fp_ndi_reset: the TBS mirror's "unknown" flags stay)
          for (int p = 0; p < 16; p++) {
#pragma HLS UNROLL
            h_last[p] = -1, h_mtbs[p] = 0, h_mr[p] = 0;
          }
        }
      } else if (b == 2) {
        p_o = ap_int<8>(c(7, 0));
        a_pl = ap_int<16>(c(23, 8));
        a_nonint = c[24];
        f_pc = ap_int<8>(c(39, 32));
      } else {
        tat_end = c[20] ? ap_uint<16>(0xFFFF) : ap_uint<16>(ap_uint<20>(c(19, 0)) % NS);
      }
    } else if (k == DK_ENT) {
      const ap_uint<1> q = d[59];
      const ap_uint<16> sq = d(58, 43);
      ap_uint<44> e = 0;
      e(15, 0) = d(42, 27);
      e(21, 16) = d(26, 21);
      e(24, 22) = d(20, 18);
      e(42, 25) = d(17, 0);
      dent[q][sq(7, 0)] = e;
      q_next[q] = sq + 1;
    }
  } else {
    // then the framer's walk runs - in an idle pass as before, and before a slot / DCI record of DL slot n with the
    // overdue rule (an open UL slot whose deciding DL slot, t - frm_off[t], lies before n is framed now, FR_OVR: its slot
    // record never came and no DCI for it can come any more) - and then the record. One walk instance for both (area).
    const bool fk = !fork.empty();
    ugf_t fr[16];
#pragma HLS ARRAY_PARTITION variable=fr type=complete
    ap_uint<8> mg = 0;
    bool ovd = false;
    ap_uint<15> ovd_dl = 0;
    if (fk) {
      fr[0] = fork.read();
      mg = fr[0](31, 24);
      if (mg == 0x51 || mg == 0xD0) {
      rdf:
        for (int i = 1; i < 16; i++) {
#pragma HLS PIPELINE II = 1
          if (i < (mg == 0xD0 ? 16 : 8))
            fr[i] = fork.read();
        }
        ovd = true;
        ovd_dl = uabs(fr[1](25, 16), fr[1](15, 8));
      }
    }
    n0 = now.read(); // sample 1: after the record
    now_abs = uabs(n0(30, 21), n0(20, 16));
    now_tick = n0(15, 0);
    if (!fk || ovd) { // v0.7 fp_arm_tick, found by keep s_arm / s_dis within half range of now
      const ap_uint<15> da = udist(s_arm, now_abs), dz = udist(s_dis, now_abs);
      if (arm_v && da > 64 && da < HALF)
        s_arm = now_abs >= 64 ? ap_uint<15>(now_abs - 64) : ap_uint<15>(now_abs + NS - 64);
      if (dis_v && dz > 64 && dz < HALF)
        arm_v = false, dis_v = false;
      if (tat_valid && tat_end != 0xFFFF && udist(ap_uint<15>(tat_end), now_abs) < HALF)
        tat_valid = false; // the TA timer has expired (sticky until the host's next TA state)
    }
    if (!fk && arm_v && !gen_ok) { // v0.2: the table changed under a live arm: disarmed, kind 4 FR_GEN NDI 0
      arm_v = false, dis_v = false, fr_v = false;
      INC(FPC_REF0 + FR_GEN, 1);
      REC_HEAD(FK_ARM, 0, now_abs, FR_GEN);
    }
    if (mode != 0 && fr_v && gen_srv && (!fk || ovd)) {
      // ========================================================================================== 3. The framer's walk
    walk:
      for (int it = 0; it < 4; it++) {
#pragma HLS PIPELINE off
        const ap_uint<15> t = fr_next;
        if (dis_v && udist(s_dis, t) < HALF) {
          fr_v = false;
          break;
        }
        const ap_uint<32> so = tab[FPT_SLOT + umod20(t)];
        bool stop = false;
        if (so(1, 0) != 0 && tag[t(5, 0)] != ap_uint<16>(t + 1)) {
          const ap_uint<4> s0 = so(1, 0) == 1 ? ap_uint<4>(tab[FPT_MISC](15, 12)) : ap_uint<4>(0);
          const ap_uint<15> dd = udist(now_abs, t);
          const ap_uint<32> sy = tab[FPT_SYM + (s0 >> 1)];
          const ap_int<32> stk = s0[0] ? ap_int<32>(sy(31, 16)) : ap_int<32>(sy(15, 0));
          const ap_int<32> lead = dd >= HALF ? ap_int<32>(-(1 << 30)) : dd > 64 ? ap_int<32>(1 << 30)
                                  : ap_int<32>(ap_int<32>(dd) * 61440 - now_tick + stk - ap_int<32>(tab[FPT_TAOFF]));
          const ap_uint<4> fo = so(7, 4);
          const ap_uint<15> dec = t >= fo ? ap_uint<15>(t - fo) : ap_uint<15>(t + NS - fo); // the deciding DL slot
          const ap_uint<15> ddv = udist(dec, ovd_dl);
          const bool over = ovd && ddv != 0 && ddv < HALF;
          const bool due = !(lead > ap_int<32>(ap_uint<32>(tab[FPT_DFRM])));
          if (!due && !over) {
            stop = true;
          } else {
            tag[t(5, 0)] = t + 1;
            if (lead < ap_int<32>(ap_uint<32>(tab[FPT_DHMIN]))) {
              INC(FPC_FRM_MISS, 1);
              REC_HEAD(FK_HDR, 0, t, FR_MISS);
            } else {
              INC(FPC_FRM_TMO, 1);
              if (mode == 2) {
                const ap_uint<5> sl = umod20(t);
                const ap_uint<32> prw = tab[FPT_SLOT + (sl == 0 ? 19 : int(sl) - 1)], nrw = tab[FPT_SLOT + (sl == 19 ? 0 : int(sl) + 1)];
                const bool cur_dl = UG_DL(so), prev_dl = UG_DL(prw), next_dl = UG_DL(nrw);
                ap_uint<64> p0 = 0;
                p0(9, 0) = t / 20, p0(14, 10) = sl, p0(27, 19) = tab[FPT_CRNTI](24, 16);
                p0[28] = !cur_dl && prev_dl, p0[29] = !cur_dl && next_dl, p0(47, 32) = tab[FPT_NTAO](15, 0);
                ugw_t x;
                x.keep = -1, x.strb = -1;
                x.data = 0x40 | (2 << 8), x.last = 0;
                job.write(x);
                x.data = p0;
                job.write(x);
                x.data = (ap_uint<64>(ap_uint<16>(UG_STKV(stk))) << 48) | (ap_uint<64>(1) << 32) | ap_uint<32>(ap_int<32>(ta_cur)), x.last = 1; // p1: stk [63:48], FAB [32], TA
                job.write(x);
                INC(FPC_JOBS, 1);
              }
              REC_HEAD(FK_HDR, 0, t, due ? FR_TMO : FR_OVR);
            }
            rput<RF_LEAD>(rw, ap_uint<24>(lead(23, 0)));
            REC_OUT();
          }
        }
        if (stop)
          break;
        tag[ap_uint<6>(t + 40)] = 0; // defensive (as the model): never decides in a continuous run
        fr_next = uadd(t, 1);
      }
    }
    if (fk) {
    // ============================================================================================ 2. a fork record
    const ugf_t r0 = fr[0];
    if (mg == FP_DROP_MAGIC) { // fpm_drop: a lost DCI record may have been a new-data DCI (stored-TB rule)
      INV_ALL();
      INC(FPC_DFORK_DROP, r0(7, 0));
      INC(FPC_INV_FORK, 1);
    } else if (mg == 0x51) { // ------------------------------------------------------------ slot record: framer
      const ap_uint<15> dl = ovd_dl; // (the record was read whole before the walk)
      if (mode != 0 && fr_v) {
        // fpm_slotrec: every UL slot t = dl + k with frm_off[t] = k that no job took yet, in k order
      frk:
        for (int kk = 1; kk < 16; kk++) {
#pragma HLS PIPELINE off
          const ap_uint<15> t = uadd(dl, kk);
          const ap_uint<32> so = tab[FPT_SLOT + umod20(t)];
          if (so(7, 4) != kk)
            continue;
          const bool armed = arm_v && gen_srv && udist(s_arm, t) < HALF && !(dis_v && udist(s_dis, t) < HALF);
          if (so(1, 0) == 0 || !armed || tag[t(5, 0)] == ap_uint<16>(t + 1) || udist(fr_next, t) >= HALF)
            continue;
          // fpm_frame(t, dl, FR_OK, lead)
          const ap_uint<4> s0 = so(1, 0) == 1 ? ap_uint<4>(tab[FPT_MISC](15, 12)) : ap_uint<4>(0);
          const ap_uint<15> dd = udist(now_abs, t);
          const ap_uint<32> sy = tab[FPT_SYM + (s0 >> 1)];
          const ap_int<32> stk = s0[0] ? ap_int<32>(sy(31, 16)) : ap_int<32>(sy(15, 0));
          const ap_int<32> lead = dd >= HALF ? ap_int<32>(-(1 << 30)) : dd > 64 ? ap_int<32>(1 << 30)
                                  : ap_int<32>(ap_int<32>(dd) * 61440 - now_tick + stk - ap_int<32>(tab[FPT_TAOFF]));
          tag[t(5, 0)] = t + 1;
          if (lead < ap_int<32>(ap_uint<32>(tab[FPT_DHMIN]))) {
            INC(FPC_FRM_MISS, 1);
            REC_HEAD(FK_HDR, dl, t, FR_MISS);
          } else {
            INC(FPC_FRM_HDR, 1);
            if (mode == 2) { // fp_job_hdr
              const ap_uint<5> sl = umod20(t);
              const ap_uint<32> prw = tab[FPT_SLOT + (sl == 0 ? 19 : int(sl) - 1)], nrw = tab[FPT_SLOT + (sl == 19 ? 0 : int(sl) + 1)];
              const bool cur_dl = UG_DL(so), prev_dl = UG_DL(prw), next_dl = UG_DL(nrw);
              ap_uint<64> p0 = 0;
              p0(9, 0) = t / 20, p0(14, 10) = sl, p0(27, 19) = tab[FPT_CRNTI](24, 16);
              p0[28] = !cur_dl && prev_dl, p0[29] = !cur_dl && next_dl, p0(47, 32) = tab[FPT_NTAO](15, 0);
              ugw_t x;
              x.keep = -1, x.strb = -1;
              x.data = 0x40 | (2 << 8), x.last = 0;
              job.write(x);
              x.data = p0;
              job.write(x);
              x.data = (ap_uint<64>(ap_uint<16>(UG_STKV(stk))) << 48) | (ap_uint<64>(1) << 32) | ap_uint<32>(ap_int<32>(ta_cur)), x.last = 1; // p1: stk [63:48], FAB [32], TA
              job.write(x);
              INC(FPC_JOBS, 1);
            }
            REC_HEAD(FK_HDR, dl, t, FR_OK);
          }
          rput<RF_LEAD>(rw, ap_uint<24>(lead(23, 0)));
          REC_OUT(); // one record per framed slot
        }
      }
    } else if (mg == 0xD0) { // ------------------------------------------------------------ DCI record
      ugf_t dr[16]; // (the record was read whole before the walk)
      for (int i = 0; i < 16; i++) {
#pragma HLS UNROLL
        dr[i] = fr[i];
      }
      if (mode == 0) {
        INC(FPC_OFF, 1);
      } else {
        // =================================================================== fp_decide (the model's steps 1-6)
        ugdec_t o;
        o.ours = false, o.ndi_upd = false, o.newdata = false, o.ctx = 0, o.serve = FS_NONE, o.reason = FR_OK, o.dl_abs = 0;
        o.ul_abs = 0, o.pid = 0, o.qm = 0, o.tda = 0, o.S = 0, o.L = 0, o.ndi = 0, o.scid = 0, o.bg2 = 0, o.rv = 0, o.cdm = 0;
        o.tpc = 0, o.mcs = 0, o.C = 0, o.rb_start = 0, o.n_prb = 0, o.bwp_start = 0, o.dmrs = 0, o.r = 0, o.data_scr = 0;
        o.dmrs_scr = 0, o.tbs = 0, o.G = 0, o.ph = 0, o.pcmax_b = 0;
        const ap_uint<3> fmt = dr[3](2, 0);
        const ap_uint<3> sst = dr[3](5, 3);
        const ap_uint<4> cst = dr[3](9, 6);
        const ap_uint<7> psize = dr[3](16, 10);
        const ap_uint<16> rnti = dr[2](15, 0);
        const ap_uint<64> pl = (ap_uint<64>(dr[6]) << 32) | dr[5];
        const ap_uint<32> wcr = tab[FPT_CRNTI];
        const ap_uint<16> my = crnti_v ? crnti : ap_uint<16>(wcr(15, 0));
        INC(FPC_DCI_SEEN, 1);
        bool go = !(rnti != my || (fmt != FP_NFAPI_00 && fmt != FP_NFAPI_01) || psize == 0 || psize > 64);
        if (go && pl[psize - 1])
          go = false; // a DL format
        ap_uint<6> rsn = FR_OK;
        bool cnt_sane = false, rate_bad = false;
        ap_uint<16> rr = 0;
        ap_uint<4> qi = 0;
        bool apodd = false;
        if (go) {
          o.ours = true;
          INC(FPC_DCI_OURS, 1);
          const ap_uint<2> x = fmt == FP_NFAPI_01 ? FP_CTX_01 : sst == FP_SS_COMMON ? (cst == FP_CSET_0 ? FP_CTX_00_CSS0 : FP_CTX_00_CSS) : FP_CTX_00_USS;
          o.ctx = x;
          const int cb = FPT_CTX(int(x));
          o.dl_abs = uabs(dr[1](25, 16), dr[1](15, 8));
          const ap_uint<32> chdr = tab[cb + FPT_C_HDR];
          if (!chdr[0]) {
            rsn = FR_FMT;
          } else if (psize != chdr(7, 1)) {
            rsn = FR_SIZE;
          }
          ap_uint<24> v[FF_N];
          ap_uint<5> fw[FF_N];
#pragma HLS ARRAY_PARTITION variable=v type=complete
#pragma HLS ARRAY_PARTITION variable=fw type=complete
        fld:
          for (int f = 0; f < FF_N; f++) {
#pragma HLS PIPELINE II = 1
            const ap_uint<32> m = tab[cb + FPT_C_FLD + f];
            const ap_uint<6> off = m(5, 0);
            const ap_uint<5> w = m(12, 8);
            const ap_uint<64> sh = pl >> off;
            const ap_uint<25> mk = (ap_uint<25>(1) << w) - 1;
            v[f] = ap_uint<24>(ap_uint<25>(sh(24, 0)) & mk);
            fw[f] = w;
          }
          ap_uint<32> tdw = 0, apw = 0;
          ap_uint<32> wmisc = tab[FPT_MISC];
          if (rsn == FR_OK) {
            o.pid = v[FF_HARQ], o.ndi = v[FF_NDI], o.rv = v[FF_RV], o.mcs = v[FF_MCS], o.tda = v[FF_TDRA], o.tpc = v[FF_TPC];
            // group (a): OAI's rejects before its NDI update
            tdw = tab[cb + FPT_C_TDA + int(v[FF_TDRA](3, 0))];
            apw = tab[FPT_AP + int(v[FF_AP](3, 0))];
            const ap_uint<6> prv = v[FF_PREC](5, 0);
            const ap_uint<32> pbad = tab[FPT_PREC + 2 + (prv >> 5)];
            if (v[FF_TDRA] >= chdr(12, 8) || !tdw[0]) {
              rsn = FR_TDA;
            } else {
              const ap_uint<6> k2 = tdw(6, 1);
              o.ul_abs = uadd(o.dl_abs, k2);
              const ap_uint<2> ty = tab[FPT_SLOT + umod20(o.ul_abs)](1, 0);
              const bool armed = arm_v && gen_srv && udist(s_arm, o.ul_abs) < HALF && !(dis_v && udist(s_dis, o.ul_abs) < HALF);
              if (ty == 0)
                rsn = FR_SLOT;
              else if (k2 < wmisc(31, 24) && !armed)
                rsn = FR_OFF;
              else if (x == FP_CTX_01 && pbad[prv(4, 0)])
                rsn = FR_LAYERS;
              else if (x == FP_CTX_01 && fw[FF_ULSCH] != 0 && v[FF_ULSCH] == 0 && v[FF_CSI] == 0)
                rsn = FR_ULSCH0;
              else {
                const ap_uint<32> wriv = tab[cb + FPT_C_RIV];
                uint16_t st16 = 0, sz16 = 0;
                const int ok = fpa_riv(uint32_t(v[FF_FDRA]), uint32_t(wriv(15, 0)), &st16, &sz16);
                o.rb_start = st16, o.n_prb = sz16;
                if (!ok)
                  rsn = FR_RIV;
              }
            }
            if (rsn != FR_OK)
              cnt_sane = rsn == FR_TDA || rsn == FR_RIV;
          }
          if (rsn == FR_OK) {
            // NDI (OAI's rule); the stored-TB rule at the decision
            const ap_uint<4> p = o.pid;
            o.ndi_upd = true;
            o.newdata = h_last[p] < 0 || ap_int<2>(o.ndi) != h_last[p];
            if (o.newdata) {
              h_mtbs[p] = 0, h_mr[p] = 0, h_munk[p] = false;
              h_stv[p] = false;
            }
            h_last[p] = ap_int<2>(o.ndi);
            // geometry, MCS, TBS
            o.S = tdw(10, 7), o.L = tdw(14, 11), o.dmrs = tdw(30, 17);
            const ap_uint<32> wriv = tab[cb + FPT_C_RIV], wscr = tab[cb + FPT_C_SCR], wscr1 = tab[cb + FPT_C_SCR1];
            o.bwp_start = wriv(24, 16);
            o.scid = x == FP_CTX_01 ? ap_uint<1>(v[FF_DMRSID][0]) : ap_uint<1>(0);
            o.cdm = x == FP_CTX_01 ? ap_uint<2>(apw(2, 1)) : ap_uint<2>(tdw(16, 15));
            o.data_scr = wscr(15, 0);
            o.dmrs_scr = o.scid ? ap_uint<16>(wscr1(15, 0)) : ap_uint<16>(wscr(31, 16));
            const ap_uint<32> wm = tab[cb + FPT_C_MCS + int(o.mcs)];
            o.qm = wm(3, 0);
            rr = wm(31, 16);
            ap_uint<4> ndm = 0;
            for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
              if (l >= o.S && l < o.S + o.L && o.dmrs[l])
                ndm++;
            }
            const ap_uint<2> cdm_ok = o.cdm ? o.cdm : ap_uint<2>(2);
            apodd = x == FP_CTX_01 && !apw[3];
            bool stop = false;
            if (rr > 0) {
              o.r = rr;
              o.tbs = fpa_tbs_bytes(uint32_t(o.qm), uint32_t(rr), uint32_t(o.n_prb), uint32_t(o.L), 6 * uint32_t(cdm_ok) * uint32_t(ndm));
              h_mtbs[p] = o.tbs, h_mr[p] = rr, h_munk[p] = apodd;
            } else if (h_munk[p]) {
              rsn = FR_MCS;
              stop = true;
            } else {
              o.r = h_mr[p];
              o.tbs = h_mtbs[p];
            }
            if (!stop && o.tbs == 0) {
              rsn = FR_MCS;
              stop = true;
            }
            if (!stop) {
              o.G = fpa_G(uint32_t(o.n_prb), uint32_t(o.L), uint32_t(cdm_ok), uint32_t(ndm), uint32_t(o.qm));
              const uint8_t bg = fpa_bg(uint32_t(o.tbs), uint32_t(o.r));
              o.bg2 = bg == 2;
              o.C = fpa_C(uint32_t(o.tbs), bg);
              // power -> the PHR bytes (fp_power)
              const int N = ap_uint<9>(wmisc(8, 0)), nprb = o.n_prb, start = o.rb_start;
              const int rb_low = nprb / 2 > 1 ? nprb / 2 : 1, rb_high = N - rb_low - nprb;
              const bool inner = start >= rb_low && start <= rb_high && nprb <= (N / 2) + (N & 1);
              qi = ap_uint<4>((o.qm >> 1) - 1);
              const int pc = ap_int<8>(tab[FPT_PCMAX + 2 * int(qi(1, 0)) + (inner ? 1 : 0)](7, 0));
              const int M = ap_uint<8>(tab[FPT_MROM + (nprb < 276 ? nprb : 275)](7, 0));
              int Sp = int(p_o) + M + int(a_pl) + int(f_pc);
              if (a_nonint && Sp < 0)
                Sp += 1;
              const int t = pc < Sp ? pc : Sp;
              uint8_t ph8 = 0, pcb8 = 0;
              fpa_phr_bytes(pc, t, &ph8, &pcb8);
              o.ph = ph8, o.pcmax_b = pcb8;
              // group (b): the board's own refusals
              const ap_uint<5> sl = umod20(o.ul_abs);
              const ap_uint<2> ty = tab[FPT_SLOT + sl](1, 0);
              const bool armed = arm_v && gen_srv && udist(s_arm, o.ul_abs) < HALF && !(dis_v && udist(s_dis, o.ul_abs) < HALF);
              const ap_uint<64> padm = (ap_uint<64>(tab[cb + FPT_C_PADHI]) << 32) | tab[cb + FPT_C_PADLO];
              const ap_uint<6> prv = v[FF_PREC](5, 0);
              const ap_uint<32> pl1 = tab[FPT_PREC + (prv >> 5)];
              const ap_uint<24> ulsch = (x == FP_CTX_01 && fw[FF_ULSCH] != 0) ? v[FF_ULSCH] : ap_uint<24>(1);
              if (!armed)
                rsn = FR_OFF;
              else if ((pl & padm) != 0)
                rsn = FR_SANE;
              else if (v[FF_CSI] != 0)
                rsn = FR_CSI;
              else if (ulsch == 0)
                rsn = FR_ULSCH0;
              else if (v[FF_SRS] != 0)
                rsn = FR_SRS;
              else if (v[FF_HOP] != 0)
                rsn = FR_HOP;
              else if (x == FP_CTX_01 && !apw[0])
                rsn = FR_AP;
              else if (x == FP_CTX_01 && !pl1[prv(4, 0)])
                rsn = FR_LAYERS;
              else if (ty == 1 && o.S < wmisc(15, 12))
                rsn = FR_SLOT;
              else if (o.tbs > tab[FPT_TBSMAX])
                rsn = FR_TBS;
              else if (((o.G + 63) >> 6) > 4096)
                rsn = FR_GMAX; // v0.7: G limit (ue_ul_job refuses a larger PUSCH_MAP)
              else if (!tat_valid || (tat_end != 0xFFFF && udist(ap_uint<15>(tat_end), o.ul_abs) < HALF))
                rsn = FR_TAT;
              else {
                const ap_uint<15> dd = udist(now_abs, o.ul_abs);
                const ap_uint<32> sy = tab[FPT_SYM + (o.S >> 1)];
                const ap_int<32> stk = o.S[0] ? ap_int<32>(sy(31, 16)) : ap_int<32>(sy(15, 0));
                const ap_int<32> tl = ap_int<32>(dd) * 61440 - now_tick + stk - ap_int<32>(tab[FPT_TAOFF]);
                const bool lt = dd <= 64 && tl < ap_int<32>(ap_uint<32>(tab[FPT_DDEC]));
                if (dd >= HALF || dd == 0 || lt)
                  rsn = FR_LATE;
                else if (dd > wmisc(23, 16))
                  rsn = FR_EARLY;
                else if (tag[o.ul_abs(5, 0)] == ap_uint<16>(o.ul_abs + 1))
                  rsn = FR_DUP;
              }
              if (rsn == FR_OK) {
                rate_bad = fpa_rate_bad(uint32_t(o.tbs), uint32_t(o.G));
                if (o.newdata && rate_bad)
                  rsn = FR_RATE;
                else if (o.newdata)
                  o.serve = FS_NEW;
                else if (h_stv[p] && h_step[p] == epoch) {
                  if (h_sttbs[p] != o.tbs)
                    rsn = FR_RETX_TBS;
                  else
                    o.serve = FS_RETX;
                } else if (rr == 0)
                  rsn = FR_MCS;
                else if (rate_bad)
                  rsn = FR_RATE;
                else
                  o.serve = FS_RETX_NO_TB;
              }
            }
          }
          o.reason = rsn;
          if (rsn != FR_OK) {
            o.serve = FS_NONE;
            INC(FPC_REF0 + int(rsn), 1);
            if (cnt_sane)
              INC(FPC_REF0 + FR_SANE, 1);
            if (rsn == FR_OFF && o.ndi_upd)
              INC(FPC_OFF, 1); // the model counts `off` only for the group-(b) refusal
          }
        }
        // ======================================================================= serve
        if (o.ours && o.serve == FS_NONE && o.reason != FR_OFF) {
          REC_HEAD(FK_REFUSED, o.dl_abs, o.ul_abs, o.reason);
        } else if (o.ours && o.serve != FS_NONE) {
          const ap_uint<4> p = o.pid;
          const ap_uint<20> T = o.tbs;
          const ap_uint<13> nw = (T + 7) >> 3, nfull = T >> 3;
          const ap_uint<3> tailb = T(2, 0);
          const ap_uint<29> sb = ap_uint<29>(tab[FPT_TBSB]) + (ap_uint<29>(p) << 12);
          ap_uint<32> crc = 0xFFFFFFFF;
          ap_uint<13> wend = 0;
          ap_uint<20> p1 = T; // v0.5: the first padding byte after the LCID-63 subheader (new TBs); [p1, T) = pad_byte
          const ap_uint<8> pbyte = tab[FPT_POL](15, 8);
          // plan outputs (new TBs)
          ap_uint<7> n_step = 0;
          ap_uint<32> map0 = 0, map1 = 0;
          ap_uint<18> cur_o = 0, sdu_b = 0, padn = 0;
          ap_uint<3> bsr_t = 0, bsr_l = 0;
          ap_uint<5> bsr_i = 0;
          ap_uint<64> lcgi = 0;
          ap_uint<1> phr = 0, noroom = 0;
          ap_uint<18> qb[2] = {0, 0};
          const ap_uint<16> pbase0 = q_base[0], pbase1 = q_base[1];
          const ap_uint<32> wring0 = tab[FPT_RING + 0], wring1 = tab[FPT_RING + 1], wsz0 = tab[FPT_RING + 2], wsz1 = tab[FPT_RING + 3];
          fpp_step_t step[FPP_STEPS];
          ap_uint<16> wlen[2][FPP_WIN];
          ap_uint<6> wlcid[2][FPP_WIN];
          ap_uint<18> woff[2][FPP_WIN];
#pragma HLS ARRAY_PARTITION variable=wlen type=complete dim=1
#pragma HLS ARRAY_PARTITION variable=wlcid type=complete dim=1
#pragma HLS ARRAY_PARTITION variable=woff type=complete dim=1
          bool retx = o.serve == FS_RETX;
          if (retx) {
            // the TB from the store into the TB buffer (complete before any job word)
          rdst:
            for (ap_uint<13> k = 0; k < nw; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 3393
              const ap_uint<64> v = ddr[sb + k];
              tbuf[k] = v;
              if (k < nfull)
                crc = crc8(crc, v);
            }
            wend = nw;
          } else {
            // ---- the window: the 32 oldest entries of each queue, live = staged and not yet packed
            fpp_went_t win0[FPP_WIN], win1[FPP_WIN];
            ap_uint<16> lct[FPP_ROWS];
            ap_int<33> lcb[FPP_ROWS];
            ap_uint<32> lcp[FPP_ROWS];
#pragma HLS ARRAY_PARTITION variable=lcp type=complete
#pragma HLS ARRAY_PARTITION variable=win0 type=complete
#pragma HLS ARRAY_PARTITION variable=win1 type=complete
#pragma HLS ARRAY_PARTITION variable=lct type=complete
#pragma HLS ARRAY_PARTITION variable=lcb type=complete
          win:
            for (int i = 0; i < FPP_WIN; i++) {
#pragma HLS PIPELINE II = 1
              for (int q = 0; q < 2; q++) {
#pragma HLS UNROLL
                const ap_uint<16> b = q ? pbase1 : pbase0, n = q_next[q];
                const ap_uint<16> sq = b + i;
                const ap_uint<44> e = dent[q][sq(7, 0)];
                const bool live = ap_uint<16>(i) < ap_uint<16>(n - b) && !e[43];
                fpp_went_t we = 0;
                we[31] = live;
                we(29, 24) = e(21, 16);
                we(22, 20) = e(24, 22);
                we(15, 0) = e(15, 0);
                if (q)
                  win1[i] = we;
                else
                  win0[i] = we;
                wlen[q][i] = e(15, 0), wlcid[q][i] = e(21, 16), woff[q][i] = e(42, 25);
              }
            }
          lct_l:
            for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS PIPELINE II = 1
              lct[r] = tab[FPT_LC + r](15, 0);
              lcb[r] = lc_base[r];
            }
          lcp_l: // v0.5 policy rows (own loop: one table read per clock)
            for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS PIPELINE II = 1
              lcp[r] = tab[FPT_LCP + r];
            }
            const ap_uint<1> phr_on = wmode[0] && phr_pend;
            fpp_plan(win0, win1, lct, lcb, lcp, ap_uint<8>(tab[FPT_POL](7, 0)), ap_uint<18>(T), ap_uint<1>(bsr_per), phr_on, step, n_step, map0, map1, cur_o, sdu_b,
                     bsr_t, bsr_l, bsr_i, lcgi, phr, noroom);
            if (noroom)
              INC(FPC_PHR_NOROOM, 1);
            ap_uint<128> acc = 0;
            ap_uint<4> fill = 0;
            ap_uint<13> wp = 0;
#define APPEND(val_, nb_)                                                                                               \
  do {                                                                                                                  \
    const ap_uint<4> nb__ = (nb_);                                                                                      \
    const ap_uint<64> vm__ = nb__ >= 8 ? ap_uint<64>(val_) : ap_uint<64>(ap_uint<64>(val_) & ((ap_uint<64>(1) << (8 * nb__)) - 1)); \
    const ap_uint<128> a2__ = acc | (ap_uint<128>(vm__) << (8 * fill));                                                \
    const ap_uint<5> f2__ = ap_uint<5>(fill) + nb__;                                                                    \
    if (f2__ >= 8) {                                                                                                    \
      tbuf[wp] = a2__(63, 0);                                                                                           \
      wp++;                                                                                                             \
      acc = a2__ >> 64;                                                                                                 \
      fill = f2__ - 8;                                                                                                  \
    } else {                                                                                                            \
      acc = a2__;                                                                                                       \
      fill = f2__;                                                                                                      \
    }                                                                                                                   \
  } while (0)
          gst:
            for (ap_uint<7> s = 0; s < n_step; s++) {
#pragma HLS LOOP_TRIPCOUNT max = 64
              const fpp_step_t st = step[s(5, 0)];
              const ap_uint<1> q = st[5];
              const ap_uint<5> i = st(4, 0);
              const ap_uint<16> len = wlen[q][i];
              const ap_uint<6> lcid = wlcid[q][i];
              const ap_uint<18> off = woff[q][i];
              qb[q] += len;
              { // the subheader (one APPEND for both widths)
                const ap_uint<24> s3 = (ap_uint<24>(len(7, 0)) << 16) | (ap_uint<24>(len(15, 8)) << 8) | (0x40 | lcid);
                const ap_uint<24> s2 = (ap_uint<16>(len(7, 0)) << 8) | lcid;
                APPEND(st[6] ? s3 : s2, st[6] ? ap_uint<4>(3) : ap_uint<4>(2));
              }
              const ap_uint<18> sz = q ? ap_uint<18>(wsz1(17, 0)) : ap_uint<18>(wsz0(17, 0));
              const ap_uint<29> bw = q ? ap_uint<29>(wring1(28, 0)) : ap_uint<29>(wring0(28, 0));
              const ap_uint<11> nwd = (len + 7) >> 3;
              const ap_uint<19> room = ap_uint<19>(sz) - off;
              const ap_uint<11> n1 = ap_uint<19>(nwd) < room ? nwd : ap_uint<11>(room), n2 = nwd - n1;
              const ap_uint<4> lastb = ap_uint<4>((len - 1)(2, 0)) + 1;
            g1:
              for (ap_uint<11> k = 0; k < n1; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 992
                const ap_uint<64> v = ddr[bw + off + k];
                APPEND(v, k == nwd - 1 ? lastb : ap_uint<4>(8));
              }
            g2:
              for (ap_uint<11> k = 0; k < n2; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 992
                const ap_uint<64> v = ddr[bw + k];
                APPEND(v, n1 + k == nwd - 1 ? lastb : ap_uint<4>(8));
              }
            }
            // ---- the CEs (nr_write_ce_ulsch_pdu: PHR, then BSR) and the padding subheader: up to 4 items through one APPEND:
            //      PHR, the BSR header, the long BSR's index bytes, LCID 63
            ap_uint<18> pos = cur_o;
            ap_uint<64> civ[4];
            ap_uint<4> cin[4];
#pragma HLS ARRAY_PARTITION variable=civ type=complete
#pragma HLS ARRAY_PARTITION variable=cin type=complete
            for (int it = 0; it < 4; it++) {
#pragma HLS UNROLL
              civ[it] = 0, cin[it] = 0;
            }
            if (phr) {
              civ[0] = ap_uint<24>(0x39 | (ap_uint<24>(o.ph) << 8) | (ap_uint<24>(o.pcmax_b) << 16)), cin[0] = 3;
              pos += 3;
            }
            if (bsr_t == FB_SHORT || bsr_t == FB_SHORT_TRUNC) {
              civ[1] = ap_uint<16>((bsr_t == FB_SHORT ? 0x3D : 0x3B) | (ap_uint<16>(bsr_i | (ap_uint<8>(bsr_l) << 5)) << 8)), cin[1] = 2;
              pos += 2;
            } else if (bsr_t == FB_LONG || bsr_t == FB_LONG_TRUNC) {
              ap_uint<18> pp = pos + 3;
              ap_uint<8> bm = 0;
              ap_uint<64> ib = 0;
              ap_uint<4> ni = 0;
              for (int g = 0; g < 8; g++) {
#pragma HLS UNROLL
                const ap_uint<8> ix = lcgi(8 * g + 7, 8 * g);
                if (ix != 0 && pp < T) {
                  bm[g] = 1;
                  ib(8 * ni + 7, 8 * ni) = ix;
                  ni++;
                  pp++;
                }
              }
              civ[1] = ap_uint<24>((bsr_t == FB_LONG ? 0x3E : 0x3C) | (ap_uint<24>(ni + 1) << 8) | (ap_uint<24>(bm) << 16)), cin[1] = 3;
              civ[2] = ib, cin[2] = ni;
              pos = pp;
            }
            padn = T - pos;
            if (T > pos) {
              civ[3] = 0x3F, cin[3] = 1;
              p1 = pos + 1;
            }
          ce:
            for (int it = 0; it < 4; it++) {
#pragma HLS PIPELINE off
              if (cin[it] != 0)
                APPEND(civ[it], cin[it]);
            }
            if (fill != 0) {
              tbuf[wp] = acc(63, 0);
              wp++;
            }
            wend = wp;
          }
          ap_uint<32> n1w = now.read();
#ifndef __SYNTHESIS__
          {
            const uint32_t x = uint32_t(n1w(15, 0)) + ug_csim_gather;
            const ap_uint<15> a1 = uadd(uabs(n1w(30, 21), n1w(20, 16)), ap_uint<16>(x / 61440));
            n1w = (ap_uint<32>(a1 / 20) << 21) | (ap_uint<32>(a1 % 20) << 16) | ap_uint<32>(x % 61440);
          }
#endif
          const ap_uint<15> a1 = uabs(n1w(30, 21), n1w(20, 16));
          const ap_uint<32> gat = ap_uint<32>(udist(now_abs, a1)) * 61440 + n1w(15, 0) - now_tick;
          const ap_uint<16> gat16 = gat > 0xFFFF ? ap_uint<16>(0xFFFF) : ap_uint<16>(gat(15, 0)); // 16 bits, saturated
#define UG_GAT_REC gat16
          if (gat > cn[FPC_GATHER_MAX])
            INC(FPC_GATHER_MAX, gat - cn[FPC_GATHER_MAX]);
          if (gat > tab[FPT_GTMO]) {
            o.reason = FR_DDR;
            o.serve = FS_NONE;
            INC(FPC_REF0 + FR_DDR, 1);
            REC_HEAD(FK_REFUSED, o.dl_abs, o.ul_abs, FR_DDR);
            rput<RF_GATHER>(rw, UG_GAT_REC);
          } else {
            const ap_uint<15> dd = udist(a1, o.ul_abs);
            const ap_uint<32> sy = tab[FPT_SYM + (o.S >> 1)];
            const ap_int<32> stk = o.S[0] ? ap_int<32>(sy(31, 16)) : ap_int<32>(sy(15, 0));
            const ap_int<32> lead = dd >= HALF ? ap_int<32>(-(1 << 30)) : dd > 64 ? ap_int<32>(1 << 30)
                                    : ap_int<32>(ap_int<32>(dd) * 61440 - ap_int<32>(n1w(15, 0)) + stk - ap_int<32>(tab[FPT_TAOFF]));
            // ---- the job (fp_job): only now, with the whole TB in the TB buffer
            if (mode == 2) {
              const ap_uint<5> sl = umod20(o.ul_abs);
              const ap_uint<32> crw = tab[FPT_SLOT + sl], prw = tab[FPT_SLOT + (sl == 0 ? 19 : int(sl) - 1)],
                                nrw = tab[FPT_SLOT + (sl == 19 ? 0 : int(sl) + 1)];
              const bool cur_dl = UG_DL(crw), prev_dl = UG_DL(prw), next_dl = UG_DL(nrw);
              const ap_uint<32> wcr2 = tab[FPT_CRNTI];
              const ap_uint<9> nrb = wcr2(24, 16);
              ugw_t x;
              x.keep = -1, x.strb = -1, x.last = 0;
              ap_uint<64> p0 = 0;
              p0(9, 0) = o.ul_abs / 20, p0(14, 10) = sl, p0(18, 15) = 2, p0(27, 19) = nrb;
              p0[28] = !cur_dl && prev_dl, p0[29] = !cur_dl && next_dl, p0(47, 32) = tab[FPT_NTAO](15, 0);
              x.data = 0x40 | (2 << 8);
              job.write(x);
              x.data = p0;
              job.write(x);
              x.data = (ap_uint<64>(ap_uint<16>(UG_STKV(stk))) << 48) | (ap_uint<64>(1) << 32) | ap_uint<32>(ap_int<32>(ta_cur)), x.last = 1; // p1: stk [63:48], FAB [32], TA
              job.write(x);
              x.last = 0;
              x.data = ap_uint<64>(0x41) | (ap_uint<64>(2 + nw) << 8);
              job.write(x);
              ap_uint<64> c1 = 0;
              c1(19, 0) = o.tbs, c1[20] = o.bg2, c1(22, 21) = o.rv, c1(26, 23) = o.qm;
              x.data = c1;
              job.write(x);
              ap_uint<64> c2 = 0;
              c2(23, 0) = o.G, c2[48] = 1;
              x.data = c2, x.last = nw == 0;
              job.write(x);
            }
            // ---- the TB words: to the job (mode 2) and, for a new TB, to the TB store with its CRC, in one pass (was two loops,
            //      emt then wst - one padmask / TB-buffer read instance, nw clocks less)
            if (mode == 2 || !retx) {
            tbw:
              for (ap_uint<13> k = 0; k < nw; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 3393
                const ap_uint<64> v = (k < wend ? tbuf[k] : ap_uint<64>(0)) | padmask(k, p1, T, pbyte);
                if (mode == 2) {
                  ugw_t y;
                  y.keep = -1, y.strb = -1, y.data = v, y.last = k == nw - 1;
                  job.write(y);
                }
                if (!retx) {
                  ddr[sb + k] = v;
                  if (k < nfull)
                    crc = crc8(crc, v);
                }
              }
            }
            if (mode == 2) {
              const ap_uint<32> wcr2 = tab[FPT_CRNTI];
              const ap_uint<9> nrb = wcr2(24, 16);
              ugw_t x;
              x.keep = -1, x.strb = -1, x.last = 0;
              x.data = 0x42 | (4 << 8);
              job.write(x);
              ap_uint<64> m1 = 0;
              m1(15, 0) = crnti_v ? crnti : ap_uint<16>(wcr2(15, 0)), m1(31, 16) = o.data_scr, m1(47, 32) = o.dmrs_scr;
              x.data = m1;
              job.write(x);
              ap_uint<64> m2 = 0;
              m2(8, 0) = o.bwp_start, m2(17, 9) = ap_uint<9>(nrb - o.bwp_start), m2(26, 18) = o.rb_start, m2(35, 27) = o.n_prb;
              m2(39, 36) = o.S, m2(43, 40) = o.L, m2(57, 44) = o.dmrs, m2(59, 58) = o.cdm;
              x.data = m2;
              job.write(x);
              ap_uint<64> m3 = 0;
              m3(23, 0) = o.G, m3[40] = o.scid, m3(44, 42) = ap_uint<3>(o.qm >> 1), m3[47] = 1;
              x.data = m3;
              job.write(x);
              x.data = ap_uint<16>(tab[FPT_GAIN](15, 0)), x.last = 1;
              job.write(x);
              INC(FPC_JOBS, 1);
            }
            // ---- the CRC's tail bytes (the TB store and the CRC's whole words: loop tbw above)
            if (tailb != 0) {
              const ap_uint<64> v = (nfull < wend ? tbuf[nfull] : ap_uint<64>(0)) | padmask(nfull, p1, T, pbyte);
            ctl:
              for (ap_uint<3> b = 0; b < tailb; b++) {
#pragma HLS PIPELINE off
                crc = crc1(crc, v(8 * b + 7, 8 * b));
              }
            }
            crc = ~crc;
            hls::fence({ddr}, {rec}); // the store's write responses before the record
            // ---- fp_commit / fp_bresp
            tag[o.ul_abs(5, 0)] = o.ul_abs + 1;
            if (retx) {
              INC(FPC_SRV_RETX, 1);
            } else {
              INC(o.serve == FS_NEW ? FPC_SRV_NEW : FPC_RETX_NO_TB, 1);
              h_stv[p] = true, h_step[p] = epoch, h_sttbs[p] = o.tbs;
              // ---- fp_release: the packed entries are sent; each queue's base moves over its sent head
              for (int q = 0; q < 2; q++) {
#pragma HLS UNROLL
                const ap_uint<32> mp = q ? map1 : map0;
                const ap_uint<16> pb = q ? pbase1 : pbase0;
              mk:
                for (int i = 0; i < FPP_WIN; i++) {
#pragma HLS PIPELINE off // read-modify-write of the directory RAM (<= 32 x 3 clocks)
                  if (mp[i]) {
                    const ap_uint<8> ix = ap_uint<16>(pb + i)(7, 0);
                    ap_uint<44> e = dent[q][ix];
                    e[43] = 1;
                    dent[q][ix] = e;
                  }
                }
                const ap_uint<18> sz = q ? ap_uint<18>(wsz1(17, 0)) : ap_uint<18>(wsz0(17, 0));
                bool go2 = true;
              adv:
                for (int i = 0; i < FPP_WIN; i++) {
#pragma HLS PIPELINE off // the next read address is this iteration's q_base
                  if (go2 && q_base[q] != q_next[q]) {
                    const ap_uint<44> e = dent[q][q_base[q](7, 0)];
                    if (e[43]) {
                      const ap_uint<19> r2 = ap_uint<19>(q_rd[q]) + ((ap_uint<19>(e(15, 0)) + 7) >> 3);
                      q_rd[q] = r2 >= sz ? ap_uint<18>(r2 - sz) : ap_uint<18>(r2);
                      q_base[q]++;
                    } else
                      go2 = false;
                  }
                }
              }
              if (phr)
                phr_pend = false;
              if (bsr_t != FB_NONE)
                bsr_per = false;
              INC(FPC_BYTES_SDU, sdu_b);
              INC(FPC_BYTES_PAD, padn);
              if (bsr_t != FB_NONE)
                INC(FPC_BSR_SENT, 1);
              if (phr)
                INC(FPC_PHR_SENT, 1);
              if (n_step == 0)
                INC(FPC_SRV_NODATA, 1);
            }
            // ---- ULG_REC (fp_rec)
            REC_HEAD(retx ? FK_RETX : FK_NEW, o.dl_abs, o.ul_abs, FR_OK);
            rput<RF_LEAD>(rw, ap_uint<24>(lead(23, 0)));
            rput<RF_GATHER>(rw, UG_GAT_REC);
            if (!retx) {
              rput<RF_HI_BASE>(rw, pbase0);
              rput<RF_HI_MAP>(rw, map0);
              rput<RF_HI_BYTES>(rw, qb[0]);
              rput<RF_LO_BASE>(rw, pbase1);
              rput<RF_LO_MAP>(rw, map1);
              rput<RF_LO_BYTES>(rw, qb[1]);
              rput<RF_BSR_T>(rw, bsr_t);
              rput<RF_BSR_SEQ>(rw, bsr_seq);
              rput<RF_PHR>(rw, phr);
              rput<RF_PH>(rw, phr ? o.ph : ap_uint<6>(0));
              rput<RF_PCMAX>(rw, phr ? o.pcmax_b : ap_uint<6>(0));
              rput<RF_PHR_SEQ>(rw, phr_seq);
              rput<RF_PAD>(rw, padn);
              ap_uint<64> bv = 0;
              if (bsr_t == FB_SHORT || bsr_t == FB_SHORT_TRUNC)
                bv = ap_uint<64>(bsr_l) | (ap_uint<64>(bsr_i) << 3);
              else
                bv = lcgi;
              rput<RF_BSR_V>(rw, bv);
            }
            rput<RF_CRC>(rw, crc);
          }
        }
        if (have_rec) { // the decision fields (fp_rec): every kind-0 / 1 / 2 record of a DCI
          rput<RF_PID>(rw, o.pid);
          rput<RF_NDI>(rw, o.ndi);
          rput<RF_RETX>(rw, o.serve == FS_RETX);
          rput<RF_RNT>(rw, o.serve == FS_RETX_NO_TB); // v0.7: retx_no_tb in the record
          rput<RF_RV>(rw, o.rv);
          rput<RF_MCS>(rw, o.mcs);
          rput<RF_QM>(rw, o.qm);
          rput<RF_TDA>(rw, o.tda);
          rput<RF_RBS>(rw, o.rb_start);
          rput<RF_NRB>(rw, o.n_prb);
          rput<RF_S>(rw, o.S);
          rput<RF_L>(rw, o.L);
          rput<RF_CDM>(rw, o.cdm);
          rput<RF_SCID>(rw, o.scid);
          rput<RF_CTX>(rw, o.ctx);
          rput<RF_TPC>(rw, o.tpc);
          rput<RF_R>(rw, o.r);
          rput<RF_TBS>(rw, o.tbs);
          rput<RF_C>(rw, o.C);
          rput<RF_BG>(rw, o.bg2);
          rput<RF_DMRS>(rw, o.dmrs);
          rput<RF_G>(rw, o.G);
        }
      }
    } else {
      INC(FPC_BADW, 1); // not a record start: skipped (dcifork frames whole records; never expected)
    }
    } // if (fk)
  }
  // ---------------------------------------------------------------------------------------------- the record, the wires
  if (have_rec)
    REC_OUT();
  *g_base0 = q_base[0], *g_base1 = q_base[1], *g_rd0 = q_rd[0], *g_rd1 = q_rd[1];
  *g_ack = (ap_uint<9>(1) << 8) | epoch; // FLUSH acknowledged once its epoch is here (ue_ulstage compares the epoch)
  state = (ap_uint<32>(rec_seq) << 16) | (ap_uint<32>(fr_v) << 10) | (ap_uint<32>(arm_v) << 8) | epoch;
}
