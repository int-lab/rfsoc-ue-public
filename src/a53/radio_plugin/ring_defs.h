/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ring_defs.h: Layout of the shared-memory rings between the fabric and the CPUs.
 */
/* Plain C (no HLS types), so the A53 plugin and the R5 firmware can include it as is.
 *
 * Ring layout in PS DDR (both directions, both rings A and R; one buffer per ring, 4 KiB aligned):
 *   slots : N = 2^n_log2 slots x 8 KiB at `base`; a frame starts at slot offset 0 (byte 0 of the Ethernet frame, no
 *           preamble, no FCS), so the UQ1 header sits at +42 exactly as in a socket buffer. Bytes past `len` inside the
 *           last 16-byte word are 0 (ue_ringw masks them with TKEEP); past that word the slot holds stale bytes.
 *   desc  : N x 16 B at `desc` (separate array), little-endian:
 *             +0 u16 len (frame bytes), +2 u16 flags, +4 u32 seq, +8 u64 t_pl
 *           flags (board -> software): b0 DROP_BEFORE (frames meant for this ring were dropped since its previous
 *           frame), b1 CLASS_R (the frame's UQ1 type is set in cls_r), b2 NOT_IN_A (ring R only: the ring-A copy of
 *           this frame was dropped, the A53 never sees it).
 *           seq (board -> software): per ring, +1 for EVERY frame offered to the ring, written or dropped, so a jump of
 *           k means k - 1 frames lost (drop_full / drop_len); ring A counts every frame (while en_a), ring R every
 *           class-R frame (while en_r).
 *           t_pl (board -> software): ue_ringw's `tnow` input when the descriptor is written (after the frame's data
 *           write responses), i.e. The time the frame became complete in DDR; ring_tcnt.v = pl_clk0 cycles.
 *           software -> board: len, seq (+1 per frame from 0 after a clear: ue_ringr counts seq_gap), flags / t_pl
 *           free (ue_ringr ignores them; the reference writer puts 0 / its own time stamp).
 *   index : prod / cons are free-running 32-bit FRAME counts (not slot numbers); slot = index & (N - 1);
 *           used = prod - cons (mod 2^32); full = used >= N. The producer owns prod, the consumer owns cons:
 *           board -> software: prod_a / prod_r = ue_ringw registers (RO), cons_a / cons_r = ue_ringw registers
 *           written by software; software -> board: prod_* written by software into ue_ringr, cons_* RO there. */
#ifndef RING_DEFS_H
#define RING_DEFS_H

#define RING_SLOT_B 8192u          /* bytes per slot */
#define RING_SLOT_W 512u           /* 16-byte words per slot */
#define RING_MAX_LEN 8176u         /* longest frame */
#define RING_MIN_LEN_S2B 80u       /* ue_ringr: shortest frame = 42 B Ethernet / IPv4 / UDP + 38 B UQ1 header */
#define RING_DESC_B 16u
#define RING_NLOG2_MAX 16u         /* cores clamp n_log2 to 16 (65 536 slots = 512 MiB) */

#define RING_DF_DROP_BEFORE 0x1u
#define RING_DF_CLASS_R 0x2u
#define RING_DF_NOT_IN_A 0x4u

/* ctl register of both cores */
#define RING_CTL_EN_A 0x1u
#define RING_CTL_EN_R 0x2u
#define RING_CTL_CLR 0x4u          /* while set: indices, seq, flags, counters = 0; frames arriving are discarded */

/* state register (RO) of both cores: b0 en_a, b1 en_r as sampled by the last FINISHED call (halt handshake: write
 * ctl = 0, then wait until state & 3 == 0: no DDR access of the core is in flight or will start), b2 ue_ringw wd_flag,
 * b3 clr seen, [7:4] phase (ue_ringw: 0 frame / idle, 1 descriptors, 2 publish) */
#define RING_ST_EN_A 0x1u
#define RING_ST_EN_R 0x2u
#define RING_ST_WD 0x4u
#define RING_ST_CLR 0x8u

/* UQ1 fields the cores and the software use */
#define RING_ETH_HDR 14u
#define RING_UDP_OFF 42u           /* UQ1 header = UDP payload start */
#define RING_UQ1_HDR 38u
#define RING_UQ1_MAGIC 0x5155u
#define RING_T_TB_REC 0x13u
#define RING_T_DCI_REC 0x15u
#define RING_T_ULG_REC 0x1Fu
#define RING_T_MEAS_REC 0x19u
#define RING_T_SLOT_TICK 0x1Au
#define RING_F_PAYLOAD 0x4u        /* UQ1 flags b2 on 0x13: TB payload bytes, aux0 = offset, aux1 = TB handle */

/* default register values */
#define RING_CLS_URGENT_DEF ((1u << 0x15) | (1u << 0x1A) | (1u << 0x13) | (1u << 0x1F))
#define RING_CLS_R_V3 ((1u << 0x15) | (1u << 0x1A) | (1u << 0x19) | (1u << 0x1F))   /* default of cls_r: the types the R5 gets too */
#define RING_HOLDOFF_US_DEF 50u
#define RING_NMAX_DEF 16u
#define RING_TICK_US_DEF 100u      /* tnow ticks per us: ring_tcnt on pl_clk0 (99.999 MHz) */
#define RING_WD_MS_DEF 100u

#endif
