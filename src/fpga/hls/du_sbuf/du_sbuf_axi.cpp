// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_sbuf_axi.cpp: PDSCH decoder: AXI masters to the DDR4 (soft-bit reader, soft-bit writer, payload writer).
// The AXI4 masters (from the author's O-DU) toward the PL DDR4 MIG: the soft-buffer reader, the soft-buffer writer and the payload writer.
// DMA engines, not tick functions: each call takes one command {word address [24:0], words [40:25]} and moves its
// words in one pipelined burst loop (II 1; Vitis splits it into AXI bursts of up to 64 beats); ap_ctrl_none, so the
// core restarts at once. They may wait on the AXI bus: the free-running cores never wait on them (FIFOs with
// prog_full in between). base_w (ap_none, a constant in the block design) is the word address of the region (soft
// buffers: PL DDR4 0x10_0000_0000 / 32; payload ring: its base / 16). Data words: the soft buffer 256 bit (16 int16),
// the payload 128 bit (16 bytes), little-endian lanes (lane / byte 0 at the lowest address). du_sbuf_rd / du_sbuf_wr
// below are the O-DU's text unchanged. After a command's last burst the writer waits for the write responses (BRESP)
// and only then echoes the command word on a new AXI-Stream `done` (64 bit). Bits [63:41] of a command are not used by the
// writer.
#include "../common/d9.h"
#include "hls_fence.h"

void du_sbuf_rd(hls::stream<dcm_t> &cmd, hls::stream<w256_t> &data, ap_uint<256> *mem, ap_uint<64> base_w)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cmd
#pragma HLS INTERFACE mode=axis port=data
#pragma HLS INTERFACE mode=m_axi port=mem offset=off bundle=gmem max_read_burst_length=64 num_read_outstanding=8 depth=4096
#pragma HLS INTERFACE mode=ap_none port=base_w
    const dcm_t c = cmd.read();
    const ap_uint<64> a = base_w + ap_uint<64>(c.range(24, 0));
    const ap_uint<16> n = c.range(40, 25);
rd:
    for (ap_uint<17> i = 0; i < n; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1632
        w256_t o;
        o.data = mem[a + i];
        o.keep = -1; o.strb = -1;
        o.last = i == n - 1;
        data.write(o);
    }
}

void du_sbuf_wr(hls::stream<dcm_t> &cmd, hls::stream<w256_t> &data, ap_uint<256> *mem, ap_uint<64> base_w)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cmd
#pragma HLS INTERFACE mode=axis port=data
#pragma HLS INTERFACE mode=m_axi port=mem offset=off bundle=gmem max_write_burst_length=64 num_write_outstanding=8 depth=4096
#pragma HLS INTERFACE mode=ap_none port=base_w
    const dcm_t c = cmd.read();
    const ap_uint<64> a = base_w + ap_uint<64>(c.range(24, 0));
    const ap_uint<16> n = c.range(40, 25);
wr:
    for (ap_uint<17> i = 0; i < n; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1632
        mem[a + i] = data.read().data;
    }
}

void du_pl_wr(hls::stream<dcm_t> &cmd, hls::stream<w128_t> &data, ap_uint<128> *mem, ap_uint<64> base_w,
              hls::stream<dcm_t> &done)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cmd
#pragma HLS INTERFACE mode=axis port=data
#pragma HLS INTERFACE mode=axis port=done
#pragma HLS INTERFACE mode=m_axi port=mem offset=off bundle=gmem max_write_burst_length=64 num_write_outstanding=8 depth=4096
#pragma HLS INTERFACE mode=ap_none port=base_w
    const dcm_t c = cmd.read();
    const ap_uint<64> a = base_w + ap_uint<64>(c.range(24, 0));
    const ap_uint<16> n = c.range(40, 25);
pl:
    for (ap_uint<17> i = 0; i < n; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1858
        mem[a + i] = data.read().data;
    }
    hls::fence({mem}, {done});
    done.write(c);
}
