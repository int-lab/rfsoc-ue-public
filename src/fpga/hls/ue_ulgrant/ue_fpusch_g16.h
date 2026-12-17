// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_fpusch_g16.h: Field table of the ULG_REC record.
/* Without the define it only includes ue_fpusch.h (no change). */
#ifndef UE_FPUSCH_G16_H
#define UE_FPUSCH_G16_H
#include "ue_fpusch.h"
#undef FP_REC_FIELDS
#define FP_REC_FIELDS                                                                                                    \
  {0, 0, 8, "magic"}, {0, 8, 4, "kind"}, {0, 12, 8, "epoch"}, {0, 20, 16, "seq"}, {0, 36, 10, "dl_frame"},             \
  {0, 46, 5, "dl_slot"}, {0, 51, 10, "ul_frame"},                                                                       \
  {1, 0, 5, "ul_slot"}, {1, 5, 6, "reason"}, {1, 11, 4, "pid"}, {1, 15, 1, "ndi"}, {1, 16, 1, "retx"},                  \
  {1, 17, 2, "rv"}, {1, 19, 5, "mcs"}, {1, 24, 4, "qm"}, {1, 28, 4, "tda"}, {1, 32, 9, "rb_start"},                     \
  {1, 41, 9, "n_prb"}, {1, 50, 4, "S"}, {1, 54, 4, "L"}, {1, 58, 2, "cdm"}, {1, 60, 1, "scid"}, {1, 61, 2, "ctx"},      \
  {2, 0, 2, "tpc"},                                                                                                     \
  {2, 2, 16, "R"}, {2, 18, 20, "tbs"}, {2, 38, 6, "C"}, {2, 44, 1, "bg2"}, {2, 45, 14, "dmrs"},                         \
  {3, 0, 24, "G"}, {3, 24, 24, "lead"}, {3, 48, 16, "gather"},                                                           \
  {4, 0, 16, "hi_base"}, {4, 16, 32, "hi_map"}, {4, 48, 16, "hi_bytes"},                                                \
  {5, 0, 16, "lo_base"}, {5, 16, 32, "lo_map"}, {5, 48, 16, "lo_bytes"},                                                \
  {6, 0, 16, "hi_next"}, {6, 16, 16, "lo_next"}, {6, 32, 3, "bsr_type"}, {6, 35, 8, "bsr_seq"}, {6, 43, 1, "phr"},      \
  {6, 44, 6, "ph"}, {6, 50, 6, "pcmax"}, {6, 56, 8, "phr_seq"}, {8, FP_REC_PAD_LSB, 16, "pad"},                                    \
  {7, 0, 64, "bsr"},                                                                                                    \
  {8, 0, 32, "crc"}, {1, 63, 1, "retx_no_tb"}
#endif
