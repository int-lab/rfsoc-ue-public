/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_wire.h: Packet header of the link between the fabric and the software.
 */
/* Ethernet / IPv4 / UDP + a 38-byte little-endian header + nsamps c16 samples (int16 I, int16 Q, I first). */
#ifndef RFSOC_UE_WIRE_H
#define RFSOC_UE_WIRE_H

#include <stdint.h>
#include <string.h>

#define UQ1_MAGIC 0x5155u /* bytes 'U' 'Q' on the wire (little-endian) */
#define UQ1_VERSION 1u
#define UQ1_HDR_LEN 38u
#define UQ1_MAX_SAMPS 1920u                                   /* RX / CAP packets carry exactly this */
#define UQ1_MAX_PAYLOAD (UQ1_HDR_LEN + 4u * UQ1_MAX_SAMPS)    /* 7718 B UDP payload */
#define UQ1_FRAME_OVERHEAD (14u + 20u + 8u + 4u)              /* Eth + IPv4 + UDP + FCS = 46 B */
#define UQ1_WIRE_EXTRA 20u                                    /* preamble + inter-frame gap */

/* types */
#define UQ1_T_RX_IQ 0x01u  /* board -> host */
#define UQ1_T_TX_IQ 0x02u  /* host -> board; nsamps 0 = keepalive */
#define UQ1_T_CAP_IQ 0x03u /* board -> host */
#define UQ1_T_STATUS 0x04u /* board -> host, no samples, while the RX stream is stopped */
#define UQ1_T_REG_WRITE 0x05u /* host -> board: u32 wseq, u16 n (= 1), u16 0, {u16 id, u16 flags, u64 arg0, u64 arg1} */
#define UQ1_T_RE_DL 0x10u     /* board -> host: N_RE/2 resource elements of one symbol half */
#define UQ1_T_RE_UL 0x11u     /* host -> board */
#define UQ1_REG_LEN 32u       /* REG_WRITE payload after the header */

/* RE_DL flags */
#define UQ1_REF_GAP_BEFORE 0x0001u
#define UQ1_REF_RATE_61 0x0002u
#define UQ1_REF_SEG_UPPER 0x0004u
#define UQ1_REF_LAST 0x0008u
#define UQ1_REF_SLIP_APPLIED 0x0010u
#define UQ1_REF_NCO_CHANGED 0x0020u
#define UQ1_REF_FFT_OVF 0x0040u
#define UQ1_REF_ALIGNED 0x0080u
#define UQ1_REF_SLIP_LATE 0x0400u
/* RE_UL flags (b0 BURST_START, b1 BURST_END as TX_IQ) */
#define UQ1_REU_SEG_UPPER 0x0004u
#define UQ1_REU_LAST 0x0008u
#define UQ1_REU_ZERO 0x0010u
/* in-band registers */
#define UQ1_REG_ALIGN 0x10u
#define UQ1_REG_FRAME_SET 0x11u
#define UQ1_REG_SLIP 0x12u
#define UQ1_REG_NCO_RX 0x13u
#define UQ1_REG_NCO_TX 0x14u
#define UQ1_REG_STREAM 0x15u
#define UQ1_STREAM_IQ_EN 1u
#define UQ1_STREAM_RE_EN 2u
#define UQ1_STREAM_UL_RE_EN 4u

typedef struct __attribute__((packed)) {
  uint32_t wseq;
  uint16_t n, zero;
  uint16_t id, flags;
  uint64_t arg0, arg1;
  uint32_t pad; /* the entry is 24 bytes on the wire: 20 bytes of fields + 4 bytes of zero */
} uq1_reg_t;

/* RX flags */
#define UQ1_RXF_GAP_BEFORE 0x0001u
#define UQ1_RXF_RATE_61 0x0002u
#define UQ1_RXF_TX_ENABLED 0x0004u
#define UQ1_RXF_PPS_SEEN 0x0008u
#define UQ1_RXF_LOOP 0x0010u
/* TX flags */
#define UQ1_TXF_BURST_START 0x0001u
#define UQ1_TXF_BURST_END 0x0002u
#define UQ1_TXF_NO_GATE 0x0004u    /* test mode only */
#define UQ1_TXF_FORCE_GATE 0x0008u /* test mode only */
/* CAP flags */
#define UQ1_CAPF_FIRST 0x0001u
#define UQ1_CAPF_LAST 0x0002u

/* default ports */
#define UQ1_HOST_PORT 50130
#define UQ1_BOARD_PORT 50131
#define UQ1_CAP_PORT 50134
#define UQ1_CTRL_PORT 50120

/* the header, as it sits in the UDP payload (packed; always access through these helpers) */
typedef struct __attribute__((packed)) {
  uint16_t magic;   /* 0  */
  uint8_t version;  /* 2  */
  uint8_t type;     /* 3  */
  uint16_t flags;   /* 4  */
  uint16_t nsamps;  /* 6  */
  uint32_t seq;     /* 8  */
  uint32_t aux0;    /* 12 RX/STATUS: [15:0] TX late pkts, [31:16] TX underflow events. TX: burst id. CAP: capture id */
  uint64_t ts;      /* 16 board sample counter of the first sample */
  uint32_t aux1;    /* 24 RX/STATUS: TX buffer fill (samples). CAP: offset in capture */
  uint32_t aux2;    /* 28 RX/STATUS: [15:0] RX pkts dropped on board, [31:16] TX dropped order/overflow/too early */
  uint32_t aux3;    /* 32 RX/STATUS: [15:0] mac_rx overflows, [31:16] rx_bad_len */
  uint16_t aux4;    /* 36 RX/STATUS: gate_closed_no_end */
} uq1_hdr_t;

_Static_assert(sizeof(uq1_hdr_t) == UQ1_HDR_LEN, "UQ1 header must be 38 bytes");
_Static_assert(sizeof(uq1_reg_t) == UQ1_REG_LEN, "REG_WRITE payload must be 32 bytes");

typedef struct {
  int16_t r, i;
} uq1_c16_t;

/* the RX pattern of the emulator: I = c[15:0], Q = c[31:16] */
static inline uint32_t uq1_pattern(uint64_t c)
{
  return (uint32_t)(c & 0xffffffffu); /* as a c16 word: low half = I, high half = Q (little-endian) */
}

/* the test program's TX content for a sample written at tag t (never zero, so trimming never bites) */
static inline uint32_t uq1_txfun(uint64_t t)
{
  uint32_t x = (uint32_t)(t * 2654435761u) ^ 0x5a5a0000u;
  if ((x & 0xffffu) == 0)
    x |= 1;
  return x;
}

/* length rule applied to a UDP payload of len bytes; returns nsamps or -1 */
static inline int uq1_check(const void *payload, size_t len, uint8_t want_type)
{
  if (len < UQ1_HDR_LEN)
    return -1;
  uq1_hdr_t h;
  memcpy(&h, payload, sizeof h);
  if (h.magic != UQ1_MAGIC || h.version != UQ1_VERSION || h.type != want_type)
    return -1;
  if (h.nsamps > UQ1_MAX_SAMPS)
    return -1;
  if (len != UQ1_HDR_LEN + 4u * h.nsamps)
    return -1;
  return h.nsamps;
}

static inline uint64_t uq1_wire_bytes(unsigned nsamps)
{
  return UQ1_HDR_LEN + 4ull * nsamps + UQ1_FRAME_OVERHEAD + UQ1_WIRE_EXTRA;
}

#endif
