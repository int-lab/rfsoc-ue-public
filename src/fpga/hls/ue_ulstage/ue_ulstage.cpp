// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulstage.cpp: F-PUSCH: receives the uplink data that the software stages ahead of a grant.
// The C bench tb/tb_ulstage.cpp compares the two message by message: n < 2 / magic / n_ent > 64 -> fmt; epoch ->
// epoch; length != header + entry table + payload words -> fmt; an entry with length 0 or > 7 936, reserved bits, an
// LCID not in the LC table or another LCG -> fmt; payload words != the padded entry lengths -> fmt; c0 arm slot <
// arm_lead (20) slots ahead -> fmt; and for n_ent > 0: seq != the queue's next -> gap; ring space -> full; directory
// space (256 per queue) -> dfull. Nothing of a refused message becomes visible: the payload is written into the ring
// only after the checks that the header allows (all but the length), and only a message whose length is right is
// committed; a refused one leaves its words beyond the write pointer, which the next message overwrites. The commit
// (BASE, CTL, ENT words on `dir`, in the message's order) is issued after hls::fence({ddr}, {dir}): every payload
// write of the message, write responses included, is done first. The RTL bench (d9/../rtl/tb_ulstage_rtl.sv) checks
// it per message against a DDR model with delayed write responses. An epoch change (also the first message after a
// reset) is a FLUSH on `dir`; the core waits for ue_ulgrant's acknowledgement (g_ack = that epoch) before it restarts
// both queues at seq 0, word 0.
#include "ue_ulstage.h"
#include <etc/ap_utils.h> // ap_wait()
#include "hls_fence.h"
#ifndef __SYNTHESIS__
void (*us_csim_ack_hook)(void) = 0;
bool us_csim_reset = false;
#endif

static ap_uint<15> sabs(ap_uint<10> f, ap_uint<5> s)
{
#pragma HLS INLINE
  return ap_uint<15>(f) * 20 + s;
}

void ue_ulstage(hls::stream<stg_t> &stg, hls::stream<dirw_t> &dir, ap_uint<64> *ddr, volatile ap_uint<32> *now,
                ap_uint<8> epoch, ap_uint<29> base_w0, ap_uint<29> base_w1, ap_uint<18> size_w0, ap_uint<18> size_w1,
                ap_uint<64> lc_lo, ap_uint<64> lc_hi, volatile ap_uint<16> *g_base0, volatile ap_uint<16> *g_base1,
                volatile ap_uint<18> *g_rd0, volatile ap_uint<18> *g_rd1, volatile ap_uint<9> *g_ack,
                ap_uint<32> &c_msgs, ap_uint<32> &c_gap, ap_uint<32> &c_full, ap_uint<32> &c_epoch, ap_uint<32> &c_fmt,
                ap_uint<32> &c_dfull, ap_uint<32> &c_flush, ap_uint<32> &c_words, ap_uint<32> &nextq, ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=stg
#pragma HLS INTERFACE mode=axis port=dir
#pragma HLS INTERFACE mode=m_axi port=ddr offset=off bundle=gmem max_write_burst_length=64 num_write_outstanding=8 depth=65536
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=ap_none port=g_base0
#pragma HLS INTERFACE mode=ap_none port=g_base1
#pragma HLS INTERFACE mode=ap_none port=g_rd0
#pragma HLS INTERFACE mode=ap_none port=g_rd1
#pragma HLS INTERFACE mode=ap_none port=g_ack
#pragma HLS INTERFACE mode=s_axilite port=epoch bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=base_w0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=base_w1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=size_w0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=size_w1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lc_lo bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lc_hi bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_msgs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_gap bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_full bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_epoch bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_fmt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_dfull bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_flush bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c_words bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nextq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
  static ap_uint<16> nxt[2] = {0, 0};
  static ap_uint<18> wr[2] = {0, 0};
  static ap_uint<8> ep_l = 0;
  static bool ep_v = false;
  static ap_uint<32> k_msgs = 0, k_gap = 0, k_full = 0, k_epoch = 0, k_fmt = 0, k_dfull = 0, k_flush = 0, k_words = 0;
  static ap_uint<4> last_rc = 0;
  // FLUSH wait across calls: the header word read before the FLUSH is held here while the core waits for g_ack; every
  // call samples g_ack afresh (a do-while on the ap_none wire was read once by csynth: hang).
  static bool fl_hold = false;
  static ap_uint<64> fl_h0 = 0;
  static bool fl_last = false;
  static ap_uint<8> fl_ep = 0;
#pragma HLS RESET variable=fl_hold
#pragma HLS RESET variable=nxt
#pragma HLS RESET variable=wr
#pragma HLS RESET variable=ep_l
#pragma HLS RESET variable=ep_v
#pragma HLS RESET variable=k_msgs
#pragma HLS RESET variable=k_gap
#pragma HLS RESET variable=k_full
#pragma HLS RESET variable=k_epoch
#pragma HLS RESET variable=k_fmt
#pragma HLS RESET variable=k_dfull
#pragma HLS RESET variable=k_flush
#pragma HLS RESET variable=k_words
#pragma HLS RESET variable=last_rc
#pragma HLS ARRAY_PARTITION variable=nxt type=complete
#pragma HLS ARRAY_PARTITION variable=wr type=complete
#ifndef __SYNTHESIS__
  if (us_csim_reset) { // C-sim only (tb_ulgrant): what rstn_ul does to the RESET variables above
    nxt[0] = nxt[1] = 0, wr[0] = wr[1] = 0, ep_l = 0, ep_v = false, last_rc = 0, fl_hold = false;
    k_msgs = k_gap = k_full = k_epoch = k_fmt = k_dfull = k_flush = k_words = 0;
    us_csim_reset = false;
  }
#endif

  // the RTL replay found messages checked against the previous message's `now`
  if (!fl_hold && stg.empty()) {
    c_msgs = k_msgs, c_gap = k_gap, c_full = k_full, c_epoch = k_epoch, c_fmt = k_fmt, c_dfull = k_dfull, c_flush = k_flush;
    c_words = k_words;
    nextq = (ap_uint<32>(nxt[1]) << 16) | nxt[0];
    state = (ap_uint<32>(ep_l) << 8) | last_rc;
    return;
  }
  // ---- h0, or the one held over a FLUSH wait
  stg_t x;
  if (fl_hold) {
    x.data = fl_h0, x.last = fl_last;
  } else {
    x = stg.read();
  }
  const ap_uint<64> h0 = x.data;
  bool lst = x.last;
  ap_uint<32> n = 1;
  // ---- epoch change: FLUSH, wait for ue_ulgrant's acknowledgement, restart both queues. The wait spans calls: one
  // sample of g_ack per call (ap_ctrl_none restarts the core at once); without the ack the call ends with h0 held.
  if (!ep_v || epoch != ep_l) {
    if (!fl_hold) {
      dir.write((dirw_t(DK_FLUSH) << 68) | dirw_t(epoch));
      fl_ep = epoch;
    }
    ap_uint<9> a = *g_ack;
#ifndef __SYNTHESIS__
    // C simulation of both cores (tb/tb_ulgrant.cpp): ue_ulgrant cannot run while this call waits, so the bench's hook
    // runs it once (it reads the FLUSH and acknowledges). C-sim only; the RTL samples the wire once per call.
    if (!(a[8] == 1 && a(7, 0) == fl_ep) && us_csim_ack_hook) {
      us_csim_ack_hook();
      a = *g_ack;
    }
#endif
    if (!(a[8] == 1 && a(7, 0) == fl_ep)) {
      fl_hold = true, fl_h0 = h0, fl_last = lst;
      c_msgs = k_msgs, c_gap = k_gap, c_full = k_full, c_epoch = k_epoch, c_fmt = k_fmt, c_dfull = k_dfull, c_flush = k_flush;
      c_words = k_words;
      nextq = (ap_uint<32>(nxt[1]) << 16) | nxt[0];
      state = (ap_uint<32>(ep_l) << 8) | last_rc;
      return;
    }
    fl_hold = false;
    nxt[0] = 0, nxt[1] = 0, wr[0] = 0, wr[1] = 0;
    ep_l = fl_ep, ep_v = true;
    k_flush++;
  }
  const ap_uint<1> q = h0[8];
  const ap_uint<7> ne = h0(15, 9);
  const ap_uint<16> seq = h0(39, 24);
  const ap_uint<24> pw = h0(63, 40);
  const bool f_hdr = h0(7, 0) != 0x47 || ne > US_MAX_ENT;
  const bool f_ep = h0(23, 16) != epoch;
  // ---- h1, the LC bases, the control words, the entry table
  ap_uint<64> h1 = 0;
  if (!lst) {
    x = stg.read();
    h1 = x.data, lst = x.last, n++;
  }
  const ap_uint<8> rows = h1(7, 0);
  const ap_uint<4> ctl = h1(11, 8);
  ap_uint<4> nrows = 0;
  for (int r = 0; r < 8; r++)
    nrows += rows[r];
  const ap_uint<3> nc = ap_uint<3>(ctl[0]) + ctl[1] + ctl[2] + ctl[3];
  const ap_uint<3> nb = (nrows + 1) >> 1;
  const ap_uint<8> nhdr = ap_uint<8>(nb) + nc + (f_hdr ? ap_uint<7>(0) : ne);
  ap_uint<64> bw[4], cw[4];
  ap_uint<25> ent[US_MAX_ENT];
  bool f_ent = false;
  ap_uint<24> need_w = 0;
hdr:
  for (ap_uint<8> i = 0; i < nhdr; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 72
    if (!lst) {
      x = stg.read();
      lst = x.last, n++;
      const ap_uint<64> v = x.data;
      if (i < nb)
        bw[i(1, 0)] = v;
      else if (i < ap_uint<8>(nb) + nc)
        cw[ap_uint<2>(i - nb)] = v;
      else {
        ent[ap_uint<6>(i - nb - nc)] = v(24, 0);
        const ap_uint<16> len = v(15, 0);
        const ap_uint<6> lcid = v(21, 16);
        const ap_uint<3> lcg = v(24, 22);
        bool found = false, lcg_ok = true;
        for (int r = 0; r < 8; r++) {
          const ap_uint<16> row = r < 4 ? ap_uint<16>(lc_lo(16 * r + 15, 16 * r)) : ap_uint<16>(lc_hi(16 * (r - 4) + 15, 16 * (r - 4)));
          if (row[15] && row(13, 8) == lcid) {
            found = true;
            lcg_ok = lcg_ok && row(2, 0) == lcg;
          }
        }
        if (len < 1 || len > US_MAX_LEN || v(63, 25) != 0 || !found || !lcg_ok)
          f_ent = true;
        need_w += (len + 7) >> 3;
      }
    }
  }
  const ap_uint<32> pay0 = 2 + ap_uint<32>(nb) + nc + ne;
  const bool f_words = !f_hdr && need_w != pw;
  // c0 (arm): the slot must leave the board arm_lead = 20 slots
  bool f_arm = false;
  if (!f_hdr && ctl[0]) {
    const ap_uint<64> c0 = cw[0];
    const ap_uint<32> nw = *now;
    const ap_uint<15> na = sabs(nw(30, 21), nw(20, 16));
    const ap_uint<15> sa = sabs(c0(10, 1), c0(15, 11));
    const ap_uint<15> dd = sa >= na ? ap_uint<15>(sa - na) : ap_uint<15>(sa + 20480 - na);
    f_arm = c0(15, 11) >= 20 || dd < 20 || dd >= 10240;
  }
  // gap / ring / directory (entries only)
  const ap_uint<16> gb = q ? *g_base1 : *g_base0;
  const ap_uint<18> grd = q ? *g_rd1 : *g_rd0;
  const ap_uint<18> size = q ? size_w1 : size_w0;
  const ap_uint<29> base = q ? base_w1 : base_w0;
  const ap_uint<18> w0 = wr[q];
  const ap_uint<16> dcnt = nxt[q] - gb;
  ap_uint<19> used = w0 >= grd ? ap_uint<19>(w0 - grd) : ap_uint<19>(ap_uint<19>(w0) + size - grd);
  if (dcnt != 0 && used == 0)
    used = size;
  if (dcnt == 0)
    used = 0;
  const bool f_gap = seq != nxt[q];
  const bool f_full = ap_uint<25>(need_w) > ap_uint<25>(size) - used;
  const bool f_dfull = ap_uint<17>(dcnt) + ne > 256;
  const bool pre_ok = !f_hdr && !f_ep && !f_ent && !f_words && !f_arm && !(ne != 0 && (f_gap || f_full || f_dfull));
  // ---- the payload: into the ring at the write pointer (two linear bursts at most), only when the checks allow
  if (pre_ok) {
    const ap_uint<24> room = size - w0;
    const ap_uint<24> n1 = pw < room ? pw : room, n2 = pw - n1;
    ap_uint<64> v = 0;
  pay1:
    for (ap_uint<24> i = 0; i < n1; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1024
      if (!lst) {
        x = stg.read();
        v = x.data, lst = x.last, n++;
      }
      ddr[base + w0 + i] = v;
    }
  pay2:
    for (ap_uint<24> i = 0; i < n2; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1024
      if (!lst) {
        x = stg.read();
        v = x.data, lst = x.last, n++;
      }
      ddr[base + i] = v;
    }
  }
  // ---- whatever is left of the message (a refused one, or one longer than its header says)
drain:
  while (!lst) {
#pragma HLS PIPELINE II = 1
    x = stg.read();
    lst = x.last, n++;
  }
  hls::fence({ddr}, {dir}); // every payload write above, responses included, before the commit words below
  // ---- the verdict, in fp_stage_rx's order
  ap_uint<4> rc;
  if (n < 2 || f_hdr)
    rc = 3;
  else if (f_ep)
    rc = 2;
  else if (n != pay0 + pw || f_ent || f_words || f_arm)
    rc = 3;
  else if (ne != 0 && f_gap)
    rc = 1;
  else if (ne != 0 && f_full)
    rc = 4;
  else if (ne != 0 && f_dfull)
    rc = 5;
  else
    rc = 0;
  if (rc == 0) {
    // the commit: LC bases, control words, entries
    ap_uint<3> k = 0;
  cb:
    for (int r = 0; r < 8; r++) {
#pragma HLS PIPELINE II = 1
      if (rows[r]) {
        const ap_uint<64> b = bw[k >> 1];
        const ap_uint<32> val = k[0] ? ap_uint<32>(b(63, 32)) : ap_uint<32>(b(31, 0));
        dir.write((dirw_t(DK_BASE) << 68) | (dirw_t(r) << 32) | dirw_t(val));
        k++;
      }
    }
    ap_uint<3> kc = 0;
  cc:
    for (int b = 0; b < 4; b++) {
#pragma HLS PIPELINE II = 1
      if (ctl[b]) {
        dir.write((dirw_t(DK_CTL) << 68) | (dirw_t(b) << 64) | dirw_t(cw[kc(1, 0)]));
        kc++;
      }
    }
    ap_uint<18> off = w0;
  ce:
    for (ap_uint<7> e = 0; e < ne; e++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 64
      const ap_uint<25> t = ent[e(5, 0)];
      const ap_uint<16> len = t(15, 0);
      dirw_t d = dirw_t(DK_ENT) << 68;
      d[59] = q;
      d(58, 43) = ap_uint<16>(nxt[q] + e);
      d(42, 27) = len;
      d(26, 21) = t(21, 16);
      d(20, 18) = t(24, 22);
      d(17, 0) = off;
      dir.write(d);
      const ap_uint<19> o2 = ap_uint<19>(off) + ((len + 7) >> 3);
      off = o2 >= size ? ap_uint<18>(o2 - size) : ap_uint<18>(o2);
    }
    nxt[q] += ne;
    wr[q] = off;
    k_msgs++;
    k_words += pw;
  } else if (rc == 1)
    k_gap++;
  else if (rc == 2)
    k_epoch++;
  else if (rc == 3)
    k_fmt++;
  else if (rc == 4)
    k_full++;
  else
    k_dfull++;
  last_rc = rc;
  c_msgs = k_msgs, c_gap = k_gap, c_full = k_full, c_epoch = k_epoch, c_fmt = k_fmt, c_dfull = k_dfull, c_flush = k_flush;
  c_words = k_words;
  nextq = (ap_uint<32>(nxt[1]) << 16) | nxt[0];
  state = (ap_uint<32>(ep_l) << 8) | last_rc;
}
