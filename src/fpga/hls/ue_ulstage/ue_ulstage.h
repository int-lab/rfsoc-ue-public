// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulstage.h: Interface between ue_ulstage and ue_ulgrant.
/*   dir  (ue_ulstage -> ue_ulgrant, 72 bit, in message order, every word AFTER the DDR write responses of its message):
 *        [71:68] kind   1 FLUSH  [7:0] epoch: drop the directory, base / rd to 0, then acknowledge on g_ack
 *                       2 BASE   [34:32] LC row, [31:0] lc_base (OAI's LCID_buffer_remain after the host's pull)
 *                       3 CTL    [65:64] control word index (0 c0 arm, 1 c1, 2 c2, 3 c3), [63:0] the word as staged
 *                       4 ENT    [59] queue, [58:43] seq, [42:27] length, [26:21] lcid, [20:18] lcg, [17:0] ring word offset
 *   wires from ue_ulgrant (ap_none, read whenever used; an older value only makes the checks more conservative):
 *        g_base[q] 16 bit: the queue's oldest unreleased seq (= ue_ulgrant's directory base)
 *        g_rd[q]   18 bit: ring word offset of that entry (= the end of the last released one when the queue is empty)
 *        g_ack [8] valid, [7:0] the epoch of the last FLUSH it processed A ring word is 8 bytes; every entry starts
 * on a word. The ring of queue q is the DDR word range [base_w[q], base_w[q] + size_w[q]); m_axi offset=off (word
 * index into the PL DDR window, as du_pl_wr). */
#ifndef UE_ULSTAGE_H
#define UE_ULSTAGE_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

typedef ap_axiu<64, 0, 0, 0> stg_t;
typedef ap_uint<72> dirw_t;
enum { DK_FLUSH = 1, DK_BASE = 2, DK_CTL = 3, DK_ENT = 4 };
#define US_MAX_ENT 64
#define US_MAX_LEN 7936

void ue_ulstage(hls::stream<stg_t> &stg, hls::stream<dirw_t> &dir, ap_uint<64> *ddr, volatile ap_uint<32> *now,
                ap_uint<8> epoch, ap_uint<29> base_w0, ap_uint<29> base_w1, ap_uint<18> size_w0, ap_uint<18> size_w1,
                ap_uint<64> lc_lo, ap_uint<64> lc_hi, volatile ap_uint<16> *g_base0, volatile ap_uint<16> *g_base1,
                volatile ap_uint<18> *g_rd0, volatile ap_uint<18> *g_rd1, volatile ap_uint<9> *g_ack,
                ap_uint<32> &c_msgs, ap_uint<32> &c_gap, ap_uint<32> &c_full, ap_uint<32> &c_epoch, ap_uint<32> &c_fmt,
                ap_uint<32> &c_dfull, ap_uint<32> &c_flush, ap_uint<32> &c_words, ap_uint<32> &nextq, ap_uint<32> &state);
#ifndef __SYNTHESIS__
extern void (*us_csim_ack_hook)(void); /* C-sim only (tb_ulgrant): runs ue_ulgrant while the FLUSH waits */
extern bool us_csim_reset;              /* C-sim only (tb_ulgrant): the next call starts as after rstn_ul */
#endif
#endif
