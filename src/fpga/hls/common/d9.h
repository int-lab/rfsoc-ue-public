// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// d9.h: Shared types and constants of the PDSCH decoder cores.
#ifndef D9_H
#define D9_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

#define NDEC 2          // SD-FEC decode engines
#define NCTX_MAX 48     // contexts built (register nctx, default 32)
#ifndef MAXC
#define MAXC 64         // code blocks per TB, 2 layers at 273 PRB, Qm <= 6 (C <= 57); C stays 6 bit (<= 63)
#endif
#define MAXC_ID 0xD9C0003Fu   // maxc_id at ctrl 0xF0: [31:16] magic 0xD9C0, [15:8] 0, [7:0] 63 = largest C at 2 layers
#define RING 10240      // du_descr reorder ring, 256-bit beats
#define EB_W 2312       // e-buffer words per bank (E <= 36 864 -> 2304 words, + Qm row starts)
#define E_MAX 36864
#define DB_W 1632       // d-buffer words (Kc*Zc_max = 26 112 int16 / 16)
#define KCZ_W(kc, z) (((kc) * (z)) >> 4)
#define BANK_W (MAXC * 1632)   // DDR words (32 B) per context bank: MAXC * 68 * 384 int16 / 16 (OAI's CB stride)
#define FWD 6           // d-buffer forwarding depth
#define WDLY 4          // d-buffer write delay (ticks between compute and array write; > the run-setup gap so that forwarding stays exercised)

// ---- LLR stream from the equaliser to the decoder: TUSER 1 header / 0 body / 2 trailer, TID job index, TLAST on trailer
typedef ap_axiu<256, 2, 3, 0> llr_t;
//   header : [15:0] 0xD08A, [25:16] frame, [30:26] slot, [63:32] handle, [79:64] rnti, [83:80] Qm, [86:84] layers,
//            [91:87] harq_id, [115:92] G, [119:116] num_sp_streams, [123:120] rej, [127:124] job index,
//            [143:128] data_scrambling_id
//   trailer: [15:0] 0xD08B, [16] dtx, [17] below_thres, [18] valid, [19] count_err, [27:20] ul_cqi, [47:32] ta,
//            [63:48] rssi, [79:64] est_delay, [111:88] beat count, [123:120] rej, [127:124] job index
#define H_TAG 0xD08A
#define T_TAG 0xD08B

typedef ap_axiu<256, 2, 0, 0> ev_t;    // du_descr -> ctl: header (TUSER 1) / trailer (TUSER 2) beats, unchanged
typedef ap_axiu<256, 0, 0, 0> w256_t;  // body beats, d words, DDR data; TLAST at job / CB / burst end
typedef ap_axiu<128, 0, 0, 0> w128_t;  // DIN / DOUT / payload beats
typedef ap_uint<64> job_t;             // PUSCH_DEC job words (below)

// ---- PUSCH_DEC job, 4 words: w0 [7:0] 10, [20:16] slot, [30:21] frame, [35:32] job index in the slot, [39:36] jobs
//   in the slot - 1 w1 [19:0] tb_size bytes, [20] BG2, [22:21] rv, [26:23] Qm, [28:27] Nl - 1, [29] ndi ("new
//   transmission"), [34:30] pid, [50:35] rnti w2 [31:0] handle, [47:32] data_scrambling_id, [55:48] num_cb, [63:56]
//   pdu_bit_map w3 [23:0] G, [47:24] Tbslbrm (bits, or bytes with lbrm_bytes, as dlsch_front), [56:48] rb_size
#define JOB_TYPE 10

// ---- ctl -> du_deint, one per TB that has a body (64 bit):
//   [0] discard (drain nbeats, no CBs), [4:1] Qm, [10:5] C, [26:11] E1, [42:27] E2, [48:43] first_rE2 (= C when
//   E1 = E2 for all), [63:49] nbeats
typedef ap_uint<64> dcmd_t;

// ---- code-block descriptor cbd (256 bit): ctl -> du_harq_comb -> du_ldpc_feed -> du_ldpc_out
typedef ap_uint<256> cbd_t;
#define CB_SEQ(x) (x).range(7, 0)       // TB sequence number (mod 256)
#define CB_R(x) (x).range(13, 8)
#define CB_C(x) (x).range(19, 14)
#define CB_BG2(x) (x)[20]
#define CB_Z(x) (x).range(29, 21)
#define CB_K0(x) (x).range(44, 30)
#define CB_NCB(x) (x).range(59, 45)
#define CB_F(x) (x).range(73, 60)
#define CB_FOFF(x) (x).range(88, 74)
#define CB_E(x) (x).range(104, 89)
#define CB_EXO(x) (x).range(119, 105)   // extent before this job (prefetch [0, exo))
#define CB_EXN(x) (x).range(134, 120)   // extent after (write-back [0, exn))
#define CB_CLR(x) (x)[135]              // clear: no prefetch
#define CB_RDA(x) (x).range(160, 136)   // DDR word address (32 B) of this CB in the read bank
#define CB_WRA(x) (x).range(185, 161)   // ... in the write bank
#define CB_KP(x) (x).range(199, 186)    // K'
#define CB_MB(x) (x).range(205, 200)
#define CB_LAST(x) (x)[206]
#define CB_CRCT(x) (x).range(209, 208)  // 0 CRC24B (C > 1), 1 CRC24A, 2 CRC16 (C = 1: the TB CRC)
#define CB_ENG(x) (x).range(213, 212)   // engine (set by du_ldpc_feed)
#define CB_SKIP(x) (x)[214]             // not decoded (abort_tb after an earlier failure; set by du_ldpc_feed)
#define CB_ID(x) (x).range(222, 215)    // SD-FEC CTRL id (set by du_ldpc_feed)
#define CB_STALE(x) (x)[223]
#define CB_ZF(x) (x).range(255, 250)     // z_set [5:3] z_j [2:0] of the CTRL word

// ---- ctl -> du_ldpc_out, one per decoded TB (128 bit):
//   [7:0] seq, [13:8] C, [31:14] A (bits), [52:32] payload byte address in the ring, [63:53] seg_len bytes,
//   [64] abort_tb
typedef ap_uint<128> ocmd_t;
// ---- du_ldpc_out -> ctl, one per decoded TB (128 bit):
//   [7:0] seq, [8] tb_crc_ok, [14:9] CB fails, [20:15] first failed CB (63: none), [32:21] sum dec_iter,
//   [38:33] max dec_iter, [44:39] pass=1 & CRC fail, [50:45] pass=0 & CRC ok, [51] id mismatch seen, [83:52] t_done
typedef ap_uint<128> tbres_t;

// ---- ctl -> du_pusch_ind (256 bit): [1:0] kind (0 slot open, 1 record), record fields: [11:2] sfn, [16:12] slot,
//   [48:17] handle, [64:49] rnti, [69:65] harq_id, [70] tb_crc_status, [78:71] num_cb, [86:79] ul_cqi, [102:87] ta,
//   [118:103] rssi, [138:119] pdu_length, [159:139] payload address (bytes, ring), [160] skip_dtx, [161] below_thres,
//   [165:162] reject reason, [166] abort, [172:167] C, [178:173] CB fails, [184:179] max dec_iter, [196:185] sum
//   dec_iter, [197] class (0 skipped DTX, 1 decoded / rejected), [201:198] rank (job index in the slot), [233:202]
//   t_done; slot open: [11:2] sfn, [16:12] slot, [20:17] n_jobs - 1
typedef ap_uint<256> rec_t;
enum { RJ_NONE = 0, RJ_D8 = 1, RJ_NOJOB = 2, RJ_G = 3, RJ_SEG = 4, RJ_E = 5, RJ_QM = 6, RJ_A = 7,
       RJ_GW = 8 };   // RJ_GW: G > 524 272, the body's beat count does not fit 15 bits
#define G_W15 524272   // largest G whose beat count (G + 15) >> 4 fits 15 bits (32 767)

// ---- DDR command words (64 bit): [24:0] word address (32 B words, or 16 B for du_pl_wr), [40:25] words
typedef ap_uint<64> dcm_t;

// ---- SD-FEC: CTRL and STATUS 40 bit
//   CTRL  max_schedule[39:38]=0 | mb[37:32] | id[31:24] | max_iterations[23:18] | term_on_no_change[17] |
//         term_on_pass[16] | include_parity_op[15]=0 | hard_op[14]=1 | sc_idx[12:9] | bg[8:6] | z_set[5:3] | z_j[2:0]
//   STATUS mb[37:32] | id[31:24] | dec_iter[23:18] | term_no_change[17] | term_pass[16] | pass[15] | hard_op[14] ...
typedef ap_uint<40> fec40_t;
//   DIN : (Kb + mb) Zc LLR bytes, LLR n in byte n % 16 of beat n / 16, TLAST on the last beat
//   DOUT: Kb Zc hard bits, bit n in bit n % 128 of beat n / 128, LSB-first in each byte (measured)

// ---- decoder settings register dec_cfg of du_ldpc_feed: 0 (the reset value) = the defaults:
// sc_idx 12, max_iterations 63, term_on_no_change 1, term_on_pass 1, abort_tb 1, NDEC engines. With [31] = 1:
// [3:0] sc_idx, [9:4] max_iterations, [10] term_on_no_change, [11] term_on_pass, [12] abort_tb, [14:13] engines.
#define DEF_SC 12
#define DEF_MAXIT 63
// The LLR LUT's reset contents are the default q = sign(-l) floor((|l| + 2)/4), clamped to +-31; lut_w
// overwrites one entry when its sequence field [31:16] changes ([7:0] index, [15:8] value).

// ---- cores
void du_descr(hls::stream<llr_t> &llr_in, hls::stream<ev_t> &ev_out, hls::stream<w256_t> &body_out,
              ap_uint<1> body_afull, ap_uint<1> ev_afull, ap_uint<1> &llr_hold, ap_uint<32> clr_seq,
              ap_uint<32> &n_hdr, ap_uint<32> &n_beats, ap_uint<32> &ring_hw, ap_uint<32> &fmt_err,
              ap_uint<32> &cnt_err, ap_uint<32> &n_ilv);
void du_pusch_dec_ctl(hls::stream<job_t> &job_in, hls::stream<ev_t> &ev_in, hls::stream<tbres_t> &tbres_in,
                      hls::stream<dcmd_t> &dcmd, hls::stream<cbd_t> &cbd, hls::stream<ocmd_t> &ocmd,
                      hls::stream<rec_t> &rec, ap_uint<1> dcmd_afull, ap_uint<1> cbd_afull, ap_uint<1> ocmd_afull,
                      ap_uint<1> rec_afull, ap_uint<16> now_slot, ap_uint<6> nctx, ap_uint<1> lbrm_bytes,
                      ap_uint<32> now_clk, ap_uint<32> clr_seq, ap_uint<32> &n_jobs, ap_uint<32> &n_tb,
                      ap_uint<32> &n_rej, ap_uint<32> &n_drop, ap_uint<32> &n_stale, ap_uint<32> &n_wait,
                      ap_uint<32> &n_rel, ap_uint<32> &st_dbg, ap_uint<32> &maxc_id);
void du_deint(hls::stream<dcmd_t> &dcmd, hls::stream<w256_t> &body_in, hls::stream<w256_t> &e_out,
              ap_uint<1> e_afull, ap_uint<32> clr_seq, ap_uint<32> &n_cb, ap_uint<32> &n_disc, ap_uint<32> &err);
void du_harq_comb(hls::stream<cbd_t> &cbd_in, hls::stream<w256_t> &e_in, hls::stream<dcm_t> &rd_cmd,
                  hls::stream<w256_t> &rd_data, hls::stream<w256_t> &drain_out, hls::stream<cbd_t> &cbd_out,
                  ap_uint<1> drain_afull, ap_uint<1> rdcmd_afull, ap_uint<32> clr_seq, ap_uint<32> &n_cb,
                  ap_uint<32> &n_fwd, ap_uint<32> &n_pref_w, ap_uint<32> &err);
void du_ldpc_feed(hls::stream<cbd_t> &cbd_in, hls::stream<w256_t> &drain_in, hls::stream<dcm_t> &wr_cmd,
                  hls::stream<w256_t> &wr_data, hls::stream<fec40_t> ctrl[NDEC], hls::stream<w128_t> din[NDEC],
                  hls::stream<cbd_t> &cbd_out, ap_uint<1> wr_afull, ap_uint<NDEC> din_afull, ap_uint<1> cbo_afull,
                  ap_uint<8> abort_seq, ap_uint<1> abort_valid, ap_uint<32> dec_cfg, ap_uint<32> lut_w,
                  ap_uint<32> clr_seq, ap_uint<32> &n_cb, ap_uint<32> &n_skip, ap_uint<32> &n_din, ap_uint<32> &err);
void du_ldpc_out(hls::stream<cbd_t> &cbd_in, hls::stream<ocmd_t> &ocmd, hls::stream<fec40_t> status[NDEC],
                 hls::stream<w128_t> dout[NDEC], hls::stream<dcm_t> &pl_cmd, hls::stream<w128_t> &pl_data,
                 hls::stream<tbres_t> &tbres, ap_uint<1> pl_afull, ap_uint<1> tbres_afull, ap_uint<32> now_clk,
                 ap_uint<32> pl_base, ap_uint<8> &abort_seq, ap_uint<1> &abort_valid, ap_uint<32> clr_seq,
                 ap_uint<32> &n_cb, ap_uint<32> &n_tb, ap_uint<32> &n_crc_fail, ap_uint<32> &n_id_mis,
                 ap_uint<32> &n_pass_ne);
void du_pusch_ind(hls::stream<rec_t> &rec_in, hls::stream<w256_t> &rec_out, ap_uint<1> out_afull, ap_uint<32> clr_seq,
                  ap_uint<32> &n_rec, ap_uint<32> &n_eos, ap_uint<32> &err);
void du_sbuf_rd(hls::stream<dcm_t> &cmd, hls::stream<w256_t> &data, ap_uint<256> *mem, ap_uint<64> base_w);
void du_sbuf_wr(hls::stream<dcm_t> &cmd, hls::stream<w256_t> &data, ap_uint<256> *mem, ap_uint<64> base_w);
void du_pl_wr(hls::stream<dcm_t> &cmd, hls::stream<w128_t> &data, ap_uint<128> *mem, ap_uint<64> base_w,
              hls::stream<dcm_t> &done);

#ifndef __SYNTHESIS__
// C-sim probes (no hardware): descrambled beats, e words, DIN bytes are checked from the streams themselves
#include <vector>
extern long d9_probe_fwd;   // forwarding hits (du_harq_comb)
#endif
#endif
