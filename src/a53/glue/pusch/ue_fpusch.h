/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fpusch.h: Bit formats shared by the host and the fabric: UL_STAGE messages and ULG_REC records.
 */
#ifndef UE_FPUSCH_H
#define UE_FPUSCH_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------------------------------ message types */
#define FP_UQ1_STAGE 0x1E   /* host -> board UL_STAGE */
#define FP_UQ1_ULGREC 0x1F  /* board -> host ULG_REC (UDP 50132) */
#define FP_STAGE_MAGIC 0x47 /* h0 [7:0] */
#define FP_REC_MAGIC 0x5A   /* ULG_REC w0 [7:0] */
#define FP_REC_WORDS 9

/* ------------------------------------------------------------------------------------------------ DCI contexts
 * OAI picks the TDA list, the RIV's N, the MCS table, the data scrambling id and the DMRS rules per (format, ss_type,
 * CORESET): get_ul_tdalist (C-RNTI: common list only in a CSS on CORESET 0), get_rb_bwp_dci / nr_config_pusch_pdu
 * (0_0 in a CSS: the initial UL BWP size), get_pusch_mcs_table (qam256 only for 0_1, qam64LowSE only in a USS),
 * nr_config_pusch_pdu (data scrambling id: physCellId for 0_0 in a CSS; DMRS of 0_0: add_pos 2 / 1 CDM group for
 * L < 3 whatever the dedicated DMRS config says). The host writes one context per case with OAI's own functions. */
enum { FP_CTX_00_CSS0 = 0, FP_CTX_00_CSS = 1, FP_CTX_00_USS = 2, FP_CTX_01 = 3, FP_N_CTX = 4 };

/* the DCI fields ue_ulgrant cuts out of the payload (offset = LSB position in the 64-bit payload value, as OAI's
 * readBits: the first field ends at bit payloadSize - 1). Width 0 = the field is absent and reads 0. */
enum {
  FF_IDENT = 0, FF_CARRIER, FF_ULSUL, FF_BWPI, FF_FDRA, FF_TDRA, FF_HOP, FF_MCS, FF_NDI, FF_RV, FF_HARQ, FF_DAI1,
  FF_DAI2, FF_TPC, FF_SRI, FF_PREC, FF_AP, FF_SRS, FF_CSI, FF_CBGTI, FF_PTRS, FF_BETA, FF_DMRSID, FF_ULSCH, FF_N
};

typedef struct {
  uint8_t off; /* 0..63 */
  uint8_t w;   /* 0..24 */
} fp_fld_t;

typedef struct {
  uint8_t valid;   /* TDA index < list size and L != 0 (OAI's get_ul_tda_info / the "nrOfSymbols == 0" test) */
  uint8_t k2;      /* slots */
  uint8_t S, L;    /* first symbol, symbols */
  uint8_t cdm00;   /* DCI 0_0 only: CDM groups without data (L < 3 -> 1, else 2) */
  uint16_t dmrs;   /* DMRS symbol bitmap (bit l = symbol l), OAI's get_l_prime for this context's DMRS rule */
} fp_tda_t;

typedef struct {
  uint8_t qm;  /* nr_get_Qm_ul */
  uint16_t r;  /* nr_get_code_rate_ul (x 10240); 0 = reserved row (TBS from the HARQ entry) */
} fp_mcs_t;

typedef struct {
  uint8_t valid;       /* 1 = context configured */
  uint8_t psize;       /* DCI payload size in bits (r3 [16:10]) */
  fp_fld_t f[FF_N];
  uint64_t pad_mask;   /* payload bits below psize that no field covers (padding, OAI-unextracted bits): must be 0 */
  uint16_t n_riv;      /* N of the RIV decode = the PUSCH PDU's bwp_size */
  uint16_t bwp_start;  /* PUSCH PDU bwp_start */
  uint8_t n_tda;
  fp_tda_t tda[16];
  fp_mcs_t mcs[32];
  uint8_t mcs_table;   /* OAI table index (ULG_REC / pairing only) */
  uint16_t data_scr_id;
  uint16_t dmrs_scr_id[2]; /* by n_SCID */
} fp_ctx_t;

typedef struct {         /* DCI 0_1 antenna-ports value -> OAI's decode_dci_antenna_ports_val (ul_ports_config) */
  uint8_t valid;         /* the board serves it: OAI decodes it, 1 port, port 0, front-load length 1 */
  uint8_t cdm;           /* num_dmrs_cdm_grps_no_data (every value OAI decodes) */
  uint8_t mirror;        /* OAI's PDU for this value has the TDA's length-1 DMRS: the board can mirror OAI's TBS */
} fp_ap_t;

#define FP_MAX_LC 8
typedef struct {         /* LC table row (host-written; row order = OAI's lc_ordered_list order = priority order) */
  uint8_t used;
  uint8_t lcid;          /* 1..32 */
  uint8_t lcg;           /* 0..7 */
} fp_lc_t;

typedef struct {
  /* static tables (1G REGW before arming) */
  fp_ctx_t ctx[FP_N_CTX];
  fp_ap_t ap[16];
  uint64_t prec_l1;      /* DCI 0_1 precoding value v: bit v = OAI gives 1 layer */
  uint64_t prec_bad;     /* bit v = OAI gives < 1 layer (OAI rejects the DCI before its NDI update) */
  uint16_t crnti;
  uint16_t n_rb_ul;      /* carrier N_RB_UL (job 0x42 BWP size = n_rb_ul - bwp_start, as u7_jobc) */
  uint16_t n_rb_mpr;     /* OAI's current UL BWPSize (nr_get_Pcmax's N_RB_UL) */
  int8_t pcmax_tab[4][2];/* [Qm/2 - 1][inner]: (int) nr_get_Pcmax */
  uint8_t m_rom[276];    /* [n_PRB]: (int)(10 log10(2^mu n_PRB)), OAI's own expression (get_pusch_tx_power_ue) */
  uint8_t ul_slot_type[20]; /* 0 no UL, 1 S slot (UL from s_ul_first), 2 U slot */
  uint8_t s_ul_first;    /* first UL symbol of an S slot (10 in the tested cell) */
  uint8_t early_max;     /* slots */
  uint8_t k2_skip;       /* OAI host copy's "k2 < rx2tx skipped" rule while disarmed (0 = none) */
  uint32_t tbs_max;      /* bytes (27141) */
  fp_lc_t lc[FP_MAX_LC];
  uint8_t phr_cfg;       /* PHR configured */
  /* dynamic state (UL_STAGE control words) */
  int16_t p_o_pusch;     /* P_O_NOMINAL + P_O_UE (dBm) */
  int16_t a_pl;          /* floor(alpha * PL + Delta_TF) (dB) */
  uint8_t a_nonint;      /* alpha * PL + Delta_TF was not an integer */
  int16_t f_pc;          /* OAI's f_b_f_c (dB) */
} fp_cfg_t;

/* refusal / outcome reasons (ULG_REC reason, 6 bits) */
enum {
  FR_OK = 0, FR_OFF, FR_FMT, FR_RNTI, FR_SIZE, FR_CSI, FR_ULSCH0, FR_SRS, FR_HOP, FR_AP, FR_TDA, FR_RIV, FR_TBS,
  FR_RETX_TBS, FR_DUP, FR_LATE, FR_DDR, FR_MCS, FR_RETX_EARLY, FR_SANE, FR_TAT, FR_LAYERS, FR_SLOT, FR_EARLY,
  FR_UNSUP,
  FR_RATE,  /* v0.4: a new TB whose effective code rate (TBS + TB CRC) / G > 0.95 (38.214 lets the UE skip it) */
  FR_TMO,   /* v0.4: kind-3 record of a slot framed by the time-out (no deciding slot record in time) */
  FR_MISS,  /* v0.4: kind-3 record of a slot the framer reached after its last useful moment (no job sent) */
  FR_GMAX,  /* v0.7: G above limit, (G + 63) / 64 > 4 096 words (ue_ul_job refuses the PUSCH_MAP and the host's u7_jobc refuses
       the PDU: qam256 on > ~217 PRB); found by the C chain ue_ulgrant -> ue_ul_job 1.4 */
  FR_OVR,   /* v0.7: kind-3 record of a slot framed before a record of a LATER DL slot than its deciding one (its own slot record
       never came): keeps the jobs in slot order (counted with the time-outs, frm_tmo) */
  FR_GEN,   /* v0.8: kind-4 record. NDI 1 = an arm refused: c0 [47:32] = 0, table word FPT_GEN (1023) = 0 or c0 gen != word 1023
       (state unchanged); Counted in FPC_REF0 + FR_GEN */
  FR_N
};
#define FP_DROP_MAGIC 0xDF /* v0.4: dcifork's 1-word drop marker on the fork stream: [31:24] 0xDF, [7:0] records dropped */

/* ------------------------------------------------------------------------------------------------ UL_STAGE (0x1E)
 * One message = h0, h1, the present lc_base words (2 per word), the present control words c0..c3 (in that order),
 * n_ent entry words, the payload (each entry padded to 8 bytes). */
#define FP_STG_MAX_ENT 64
#define FP_STG_MAX_LEN 7936
/* h0 */
#define FP_H0_MAGIC(h) ((unsigned)((h) & 0xFF))
#define FP_H0_QUEUE(h) ((unsigned)(((h) >> 8) & 1))
#define FP_H0_NENT(h) ((unsigned)(((h) >> 9) & 0x7F))
#define FP_H0_EPOCH(h) ((unsigned)(((h) >> 16) & 0xFF))
#define FP_H0_SEQ(h) ((unsigned)(((h) >> 24) & 0xFFFF))
#define FP_H0_PWORDS(h) ((unsigned)(((h) >> 40) & 0xFFFFFF))
/* h1 */
#define FP_H1_LCROWS(h) ((unsigned)((h) & 0xFF))
#define FP_H1_CTL(h) ((unsigned)(((h) >> 8) & 0xF))
/*     FPT_GEN = 1023, non-zero, for an arm to be taken; a disarm ignores it) */
/* bsr periodic [0], its seq [15:8], phr_pend [16], its seq [31:24], ta_cur [47:32] (int16), TA slot [57:48], inv_all
 *     [58], tat_valid [59] */
/* c2: P_O_PUSCH [7:0] (int8), floor(alpha PL + Delta_TF) [23:8] (int16), non-integer [24], f [39:32] (int8) */
/* c3: tat_end [19:0] (frame * 20 + slot, mod 20480) */
/* entry: length [15:0], lcid [21:16], lcg [24:22] */

/* ------------------------------------------------------------------------------------------------ ULG_REC (0x1F)
 * 9 x 64-bit words, one per decision. Field table = the reference (host parser and board packer use it; the layout
 * gate in the bench checks that no two fields overlap and that each field holds its range). */
typedef enum {
  RF_MAGIC = 0, RF_KIND, RF_EPOCH, RF_SEQ, RF_DLF, RF_DLS, RF_ULF,
  RF_ULS, RF_REASON, RF_PID, RF_NDI, RF_RETX, RF_RV, RF_MCS, RF_QM, RF_TDA, RF_RBS, RF_NRB, RF_S, RF_L, RF_CDM, RF_SCID,
  RF_CTX, RF_TPC,
  RF_R, RF_TBS, RF_C, RF_BG, RF_DMRS,
  RF_G, RF_LEAD, RF_GATHER,
  RF_HI_BASE, RF_HI_MAP, RF_HI_BYTES,
  RF_LO_BASE, RF_LO_MAP, RF_LO_BYTES,
  RF_HI_NEXT, RF_LO_NEXT, RF_BSR_T, RF_BSR_SEQ, RF_PHR, RF_PH, RF_PCMAX, RF_PHR_SEQ, RF_PAD,
  RF_BSR_V,
  RF_CRC,
  RF_RNT, /* v0.7: 1 = served as retx_no_tb (OAI's DCI said retransmission, the board had no stored TB and built a new one: the
       NDI tables of OAI and the board may have diverged) */
  RF_N
} fp_rf_t;
typedef struct {
  uint8_t word, lsb, width;
  const char *name;
} fp_rfdef_t;
#define FP_REC_PAD_LSB 32
#define FP_REC_FIELDS                                                                                                    \
  {0, 0, 8, "magic"}, {0, 8, 4, "kind"}, {0, 12, 8, "epoch"}, {0, 20, 16, "seq"}, {0, 36, 10, "dl_frame"},             \
  {0, 46, 5, "dl_slot"}, {0, 51, 10, "ul_frame"},                                                                       \
  {1, 0, 5, "ul_slot"}, {1, 5, 6, "reason"}, {1, 11, 4, "pid"}, {1, 15, 1, "ndi"}, {1, 16, 1, "retx"},                  \
  {1, 17, 2, "rv"}, {1, 19, 5, "mcs"}, {1, 24, 4, "qm"}, {1, 28, 4, "tda"}, {1, 32, 9, "rb_start"},                     \
  {1, 41, 9, "n_prb"}, {1, 50, 4, "S"}, {1, 54, 4, "L"}, {1, 58, 2, "cdm"}, {1, 60, 1, "scid"}, {1, 61, 2, "ctx"},      \
  {2, 0, 2, "tpc"},                                                                                                     \
  {2, 2, 16, "R"}, {2, 18, 20, "tbs"}, {2, 38, 6, "C"}, {2, 44, 1, "bg2"}, {2, 45, 14, "dmrs"},                         \
  {3, 0, 24, "G"}, {3, 24, 24, "lead"}, {3, 48, 12, "gather"},                                                           \
  {4, 0, 16, "hi_base"}, {4, 16, 32, "hi_map"}, {4, 48, 16, "hi_bytes"},                                                \
  {5, 0, 16, "lo_base"}, {5, 16, 32, "lo_map"}, {5, 48, 16, "lo_bytes"},                                                \
  {6, 0, 16, "hi_next"}, {6, 16, 16, "lo_next"}, {6, 32, 3, "bsr_type"}, {6, 35, 8, "bsr_seq"}, {6, 43, 1, "phr"},      \
  {6, 44, 6, "ph"}, {6, 50, 6, "pcmax"}, {6, 56, 8, "phr_seq"}, {8, FP_REC_PAD_LSB, 16, "pad"},                                    \
  {7, 0, 64, "bsr"},                                                                                                    \
  {8, 0, 32, "crc"}, {1, 63, 1, "retx_no_tb"}
/* ULG_REC kinds */
enum { FK_NEW = 0, FK_RETX = 1, FK_REFUSED = 2, FK_HDR = 3, FK_ARM = 4 };
/* BSR types in ULG_REC (= OAI's type_bsr_t order: b_none, b_long, b_short, b_long_trunc, b_short_trunc) */
enum { FB_NONE = 0, FB_LONG = 1, FB_SHORT = 2, FB_LONG_TRUNC = 3, FB_SHORT_TRUNC = 4 };
/* RF_BSR_V: short / short truncated: [2:0] LCG, [7:3] index; long / long truncated: byte g = index of LCG g.
 * RF_HI_MAP / RF_LO_MAP: bit i = the entry with seq (base + i) was packed into this TB; RF_*_BASE = the queue's
 * oldest unsent seq when the plan was made. */

#ifdef __cplusplus
}
#endif
#endif
