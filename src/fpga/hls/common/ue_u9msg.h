// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u9msg.h: Message formats between the fabric and the software, shared by all cores.
// ONE header for every byte format of the UQ1 messages and for the wires / streams between the new cores. Notes
//
// Cores (all free-running tick functions, ap_ctrl_none, II = 1, one call = one clock; every one has a soft reset):
//   rf_clk 122.88 MHz: ue_refork after UNCHANGED ue_fft: RE fork host / ring, host mask, STREAM2, the shadow slot
//   grid -> SLOT_TICK events and the slot counter for d8_clk
//                       FAB_EN, FAB_RST, STREAM2 REPLAY_MODE, STATS control; store-and-forward per frame (whole-frame
//                       checks)
//                       STATS packets Clock-domain crossings are AXI-Stream FIFOs in the block design, plus one
//                                    xpm_cdc_gray for the slot counter.
#ifndef UE_U9MSG_H
#define UE_U9MSG_H
#include <ap_int.h>
#include <ap_axi_sdata.h>
#include <hls_stream.h>

// ---------------------------------------------------------------- UQ1 types
#define U9_T_REG 0x05         // REG_WRITE, host -> board
#define U9_T_RE_DL 0x10       // RE_DL, board -> host 50130 and -> ring
#define U9_T_PDSCH_JOB 0x12   // h->b job: front descriptor (80 B, ue_u5.h ue_jobw_t LE) + 4 back words (32 B) = 112 B
#define U9_T_TB_REC 0x13      // b->h records (ue_pdsch_ind beats, 32 B each) or, flag PAYLOAD, TB payload bytes
#define U9_T_PDCCH_JOB 0x14   // h->b job: sw/ue_pdcch_job.h 32-bit words, LE (H3 = total words)
#define U9_T_DCI_REC 0x15     // b->h records of one slot: 0..10 DCI records (16 words) + the slot record (8 words)
#define U9_T_UL_JOB 0x16      // h->b UL slot: ue_u7_ul.h descriptors as 64-bit LE words (header 0x40 first)
#define U9_T_UL_STAT 0x17     // b->h status record (64-bit words; ul_rec_words per slot, default 2)
#define U9_T_MEAS_JOB 0x18    // h->b job word (ue_u8.h u8_jobw_t, 16 B LE)
#define U9_T_MEAS_REC 0x19    // b->h record (64-bit words to the core's TLAST)
#define U9_T_SLOT_TICK 0x1A   // b->h  64 B, see U9_TK_*
#define U9_T_STATS 0x1B       // b->h  counters, see U9_ST_*
#define U9_T_RE_REPLAY 0x1C   // h->b  an RE_DL packet (UQ1 header fields as RE_DL, type 0x1C) for the ring (replay)
static inline bool u9_is_job_type(ap_uint<8> t) {
#pragma HLS INLINE
    return t(7, 4) == 1 && t(3, 0) >= 2;
}

// ---------------------------------------------------------------- host -> board job frames (0x12 0x14 0x16 0x18)
// length rule unchanged: nsamps = payload length in 32-bit words, IPv4 length = 66 + 4 nsamps, frame = 80 + 4 nsamps.
// flags: b0 FIRST (segment 0 of a job), b1 LAST (the job's last segment).  A one-frame job has FIRST | LAST.
// seq   : host counter per type, +1 per frame (for captures; jobdmx does not check it: a lost UL segment shows in the
//         offsets, a lost one-frame job as a missing record)
// aux0  : target slot {sfn [9:0], slot [14:10]} (information; the stage cores take frame / slot from the job words)
// ts    : UL_JOB: the 64-bit TX time stamp of the slot (board counter, RE_UL semantics); 0 otherwise
// aux1  : byte offset of this segment's payload inside the job [23:0]
// aux2  : total job length in bytes [23:0]
// aux3: host job tag (echoed nowhere; for captures) aux4: hfn Segment rules: every segment except the last carries a
// multiple of 8 bytes; a job's bytes are its words in order. Limits (jobdmx rejects anything else, counted per lane):
// PDSCH 112 B, one frame · PDCCH 16..2048 B, multiple of 4, one frame, word 0 = 0x55360001, word 3 = words · MEAS 16
// B, one frame · UL 24..65528 B, multiple of 8, 1..n frames, first descriptor = header 0x40 len 2, n_desc <= 8
// Per-frame payload limit: U9_MAXP bytes (jobdmx's frame buffer).
#define U9_F_FIRST 0x1
#define U9_F_LAST 0x2
#define U9_MAXP 8064          // payload bytes per frame (504 beats of 16 B); frame <= 8144 B
#define U9_PDSCH_JOB_B 112
#define U9_MEAS_JOB_B 16
#define U9_PDCCH_JOB_MAXB 2048
#define U9_UL_JOB_MAXB 65528
#define U9_U6_MAGIC 0x55360001u
// UL lane framing (jobdmx): TLAST from each descriptor's header word H {type [7:0], len [23:8]}: TLAST on the len-th
// payload word (on H when len = 0). A job cut by a lost segment is CLOSED: an early TLAST on one zero word ends the
// open descriptor (ue_ul_job: TLAST before len -> fmt), then one filler descriptor {type 0, len 0} with TLAST per
// missing (not yet started) descriptor (ue_ul_job: unknown type -> rejected; a cut header after p0 gets the zero
// word as p1, then n_desc fillers) so ue_ul_job's n_desc count closes the slot as a format
// error and the next slot starts clean. Host rule: never end a segment exactly 1 word before a descriptor's end
// (an early TLAST needs >= 2 missing words to stay "early").

// ---------------------------------------------------------------- REG_WRITE ids The REG_WRITE frame is (one entry
// {u16 id, u16 flags, u64 arg0, u64 arg1}).
#define U9_REG_STREAM 0x15    // arg0 b0 IQ_EN, b1 RE_EN. ue_refork passes it to ue_fft with RE_EN |= RING_EN
#define U9_REG_STREAM2 0x16   // arg0 b0 RE_HOST_EN (default 1), b1 RING_EN (0), b2 REPLAY_MODE (0), b3 SSB_ONLY (0)
#define U9_REG_HOSTMASK 0x17  // arg0 [39:0] host-RE slot mask over 2 frames (bit = 20 (sfn & 1) + slot), used when SSB_ONLY
#define U9_REG_TICKLEAD 0x18  // arg0 [16:0] TICK_LEAD in samples (default 0 = tick at T(n)); clamped to slot length - 1
#define U9_REG_FAB_EN 0x19    // arg0 b0 PDSCH, b1 PDCCH, b2 MEAS, b3 UL (= UL_SRC 1), b4 PRACH_SRC; at a slot boundary
#define U9_REG_FAB_RST 0x1A   // arg0 b0 PDSCH, b1 PDCCH, b2 MEAS, b3 UL, b4 RING, b5 RECORDS: reset pulse + drop queued
#define U9_REG_STATS 0x1B     // arg0 [15:0] STATS period in ms (0 = off; default 1000); arg1 b0 = send one now
// STREAM2 / HOSTMASK / FAB_EN take effect at the next slot start (at once while there is no grid). FAB_RST at once.
#define U9_S2_HOST 0
#define U9_S2_RING 1
#define U9_S2_REPLAY 2
#define U9_S2_SSB 3
enum { U9_L_PDSCH = 0, U9_L_PDCCH = 1, U9_L_MEAS = 2, U9_L_UL = 3, U9_L_RING = 4, U9_L_REC = 5 };

// ---------------------------------------------------------------- board -> host record packets (host port 50132)
// Ethernet / IPv4 / UDP from board_ip:rec_port (default 50133) to host_ip:50132, then UQ1:
// flags: b0 FIRST (this packet starts a record group), b1 LAST (it ends one), b2 PAYLOAD (0x13: TB payload bytes),
//        b3 LANE_LOSS (records of this lane were dropped since the previous packet of the lane), b4 TS_EST (ts valid)
// nsamps: payload words of 32 bit (payload is a multiple of 4 bytes, length rule)
// seq   : per type (TB payload packets have their own count), +1 per packet (a lost packet shows as a gap)
// aux0  : byte offset of this packet's payload inside the record group (PAYLOAD: inside the TB)
// ts    : board sample counter when the packet was started (estimate: last tick + d8 clocks; flag TS_EST)
// aux1  : PAYLOAD: TB handle (record bits [48:17]); otherwise the group's {sfn [9:0], slot [14:10]} when known
// aux2  : d8_clk cycle counter [31:0] at the packet start (exact board time)
// aux3  : [15:0] records dropped on this lane (cumulative), [31:16] job frames dropped by ue_jobdmx (cumulative)
// <= U9_RSEG B per packet. Then, for each TB record with ACK and pdu_length > 0: its payload (read at pl_base +
// pl_addr, pdu_length bytes, padded to 4 with the next ring bytes) in packets of <= U9_PLSEG bytes, flag PAYLOAD,
// aux0 = offset
//            aux1 = handle; a packet never crosses the ring's end (pl_ring); pl_addr must be a multiple of 16 (no
//   DRE).
#define U9_F_PAYLOAD 0x4
#define U9_F_LOSS 0x8
#define U9_F_TSEST 0x10
#define U9_PLSEG 6400         // TB payload bytes per packet
#define U9_RSEG 6400          // record bytes per packet (LS blocks reach 8.7 kB at 273 RB x 8 ports)
#define U9_REC_PORT 50132
// SLOT_TICK (0x1A) payload: 16 x u32 LE 0-1 c_T: board counter at T(n) (predicted, includes a pending slip, flag b0)
//   2-3 c_emit: counter when sent 4 sfn [9:0] | slot [14:10] | hfn [25:16]   5 flags: b0 slip included, b1 first slot
//   after ALIGN, b2 grid mismatch seen since the last tick   6 tick count   7 host RE packets dropped (FIFO full)   8
//   host RE packets masked 9 ring RE packets dropped   10 grid mismatches (shadow grid vs ue_fft's packets)   11
//   jobdmx frames dropped 12 jobdmx stage resets   13 recmux records dropped   14 xc0   15 xc1
#define U9_TK_WORDS 16
// STATS (0x1B) payload: U9_ST_WORDS x u32 LE, in this order: 0 version 1 | words << 16   1 d8 cycles low   2 ticks
//   3 last tick sfn|slot|hfn 4.. 9  rf side (last tick): host pkts sent, host full drops, host masked, ring pkts,
//   ring drops, grid mismatches 10..15 jobdmx: frames in, frames bad (length / bad flag / buffer), REG frames, replay
//   frames, unknown types, resets 16..39 jobdmx per lane L (PDSCH, PDCCH, MEAS, UL): jobs forwarded, dropped (lane
//   off), dropped (reset / dead), format errors (rejected), segment errors (lost / closed), watchdog aborts   (6 x 4,
//   lane-major) 40..55 recmux per lane: packets, records, dropped, bytes / 4    (4 x 4) 56 payload packets  57
//   payload bytes / 4  58 tick packets  59 stats packets  60..63 xc0..xc3
#define U9_ST_WORDS 64

// ---------------------------------------------------------------- streams between the cores
typedef ap_axiu<64, 0, 0, 0> u9_b64_t;      // pkt_t: frame beat byte 0 in bits 7:0; also the 64-bit job lanes
typedef ap_axiu<32, 0, 0, 0> u9_b32_t;      // job lane (32-bit words, TLAST on the job's last word)
typedef ap_axiu<128, 1, 0, 0> u9_j128_t;
                                            // TLAST; TUSER = 1 on the last beat if the frame failed length rule
typedef ap_axiu<128, 0, 0, 0> u9_t128_t;    // tick events (ue_refork -> ue_recmux, 3 beats, TLAST on beat 2) and
                                            // TB payload data (DataMover MM2S -> ue_recmux)
typedef ap_axiu<256, 0, 0, 0> u9_r256_t;    // ue_pdsch_ind output beats
// tick event (3 beats of 128 bit, TLAST on beat 2) = one 384-bit word x, beat k = x[128k+127 : 128k]:
//   [63:0] c_T  [127:64] c_emit  [137:128] sfn  [142:138] slot  [153:144] hfn  [154] slip included  [155] first slot
//   after ALIGN  [156] grid mismatch since the last tick  [191:160] host full drops  [223:192] host masked
//   [255:224] ring drops  [287:256] grid mismatches  [319:288] host pkts  [351:320] ring pkts  [383:352] tick count
// DataMover MM2S command (72 bit, AXI DataMover format): BTT [22:0], type [23] = 1, DSA [29:24] 0, EOF [30] = 1,
//   DRR [31] 0, SADDR [63:32], TAG [67:64], 0 [71:68]
static inline ap_uint<72> u9_dm_cmd(ap_uint<32> addr, ap_uint<23> btt, ap_uint<4> tag) {
#pragma HLS INLINE
    ap_uint<72> c = 0;
    c(22, 0) = btt; c[23] = 1; c[30] = 1; c(63, 32) = addr; c(67, 64) = tag;
    return c;
}

// ---------------------------------------------------------------- Ethernet / IPv4 / UDP / UQ1 header (80 bytes)
static inline void u9_put8(ap_uint<640> &h, int j, ap_uint<8> v) {
#pragma HLS INLINE
    h(8 * j + 7, 8 * j) = v;
}
static inline void u9_put16be(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    u9_put8(h, j, v(15, 8)); u9_put8(h, j + 1, v(7, 0));
}
static inline void u9_put16le(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    u9_put8(h, j, v(7, 0)); u9_put8(h, j + 1, v(15, 8));
}
static inline void u9_put32le(ap_uint<640> &h, int j, ap_uint<32> v) {
#pragma HLS INLINE
    u9_put16le(h, j, v(15, 0)); u9_put16le(h, j + 2, v(31, 16));
}
// the same bytes as ue_fft's build_hdr (IPv4 header checksum, UDP checksum 0)
static inline ap_uint<640> u9_build_hdr(ap_uint<48> bmac, ap_uint<48> hmac, ap_uint<32> bip, ap_uint<32> hip,
                                        ap_uint<16> bport, ap_uint<16> hport, ap_uint<8> type, ap_uint<16> flags,
                                        ap_uint<16> ns, ap_uint<32> seq, ap_uint<32> aux0, ap_uint<64> ts,
                                        ap_uint<32> aux1, ap_uint<32> aux2, ap_uint<32> aux3, ap_uint<16> aux4) {
#pragma HLS INLINE
    ap_uint<640> h = 0;
    for (int k = 0; k < 6; k++) { u9_put8(h, k, hmac(47 - 8 * k, 40 - 8 * k)); u9_put8(h, 6 + k, bmac(47 - 8 * k, 40 - 8 * k)); }
    u9_put16be(h, 12, 0x0800);
    ap_uint<16> iplen = 66 + 4 * ns, udplen = 46 + 4 * ns;
    u9_put8(h, 14, 0x45); u9_put8(h, 15, 0);
    u9_put16be(h, 16, iplen); u9_put16be(h, 18, 0); u9_put16be(h, 20, 0x4000); u9_put8(h, 22, 64); u9_put8(h, 23, 17);
    ap_uint<20> sum = ap_uint<20>(0x4500) + iplen + 0x4000 + 0x4011 + bip(31, 16) + bip(15, 0) + hip(31, 16) + hip(15, 0);
    ap_uint<17> s1 = ap_uint<17>(sum(15, 0)) + sum(19, 16);
    ap_uint<16> s2 = s1(15, 0) + s1[16];
    u9_put16be(h, 24, ~s2);
    for (int k = 0; k < 4; k++) { u9_put8(h, 26 + k, bip(31 - 8 * k, 24 - 8 * k)); u9_put8(h, 30 + k, hip(31 - 8 * k, 24 - 8 * k)); }
    u9_put16be(h, 34, bport); u9_put16be(h, 36, hport); u9_put16be(h, 38, udplen); u9_put16be(h, 40, 0);
    u9_put16le(h, 42, 0x5155); u9_put8(h, 44, 1); u9_put8(h, 45, type); u9_put16le(h, 46, flags);
    u9_put16le(h, 48, ns); u9_put32le(h, 50, seq); u9_put32le(h, 54, aux0);
    u9_put32le(h, 58, ts(31, 0)); u9_put32le(h, 62, ts(63, 32));
    u9_put32le(h, 66, aux1); u9_put32le(h, 70, aux2); u9_put32le(h, 74, aux3); u9_put16le(h, 78, aux4);
    return h;
}
#endif
