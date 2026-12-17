/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * oai_k1_types.inc: Extract of OAI's MAC: types of the HARQ-ACK / PUCCH code.
 */
#define cmax(a,b) ({ __typeof__ (a) _a = (a); \
                     __typeof__ (b) _b = (b); \
                     _a > _b ? _a : _b; })

#define cmin(a,b) ({ __typeof__ (a) _a = (a); \
                     __typeof__ (b) _b = (b); \
                     _a < _b ? _a : _b; })

#define max(a,b) cmax(a,b)

#define min(a,b) cmin(a,b)

#define sizeofArray(a) (sizeof(a)/sizeof(*(a)))

#define NR_MAX_HARQ_PROCESSES 32

#define NR_MAX_SLOTS_PER_FRAME 160

#define MAX_FRAME_NUMBER 0x400

#define NR_DL_MAX_NB_CW                          (2)                      /* number of downlink code word */

#define MAX_NB_CYCLIC_SHIFT (4)

typedef enum {
  pucch_format0_nr  = 1,
  pucch_format1_nr  = 2,
  pucch_format2_nr  = 3,
  pucch_format3_nr  = 4,
  pucch_format4_nr  = 5
} pucch_format_nr_t;

typedef struct {
  pucch_format_nr_t format;
  uint8_t startingSymbolIndex;
  uint8_t nrofSymbols;
  uint16_t PRB_offset;
  uint8_t nb_CS_indexes;
  uint8_t initial_CS_indexes[MAX_NB_CYCLIC_SHIFT];
} initial_pucch_resource_t;

typedef struct {
  uint16_t rnti;
  uint16_t bwp_size;
  uint16_t bwp_start;
  uint8_t format_type;
  uint8_t start_symbol_index;
  uint8_t nr_of_symbols;
  uint16_t prb_start;
  uint16_t prb_size;
  uint32_t hopping_id;
  uint8_t freq_hop_flag;
  uint8_t group_hop_flag;
  uint8_t sequence_hop_flag;
  uint16_t second_hop_prb;
  uint16_t initial_cyclic_shift;
  uint8_t time_domain_occ_idx;
  uint8_t add_dmrs_flag;
  uint16_t dmrs_scrambling_id;
  uint16_t data_scrambling_id;
  uint8_t dmrs_cyclic_shift;
  uint8_t pi_2bpsk;
  uint8_t mcs;
  uint8_t pre_dft_occ_idx;
  uint8_t pre_dft_occ_len;
  int16_t pucch_tx_power;
  uint32_t n_bit;
  uint64_t payload;
} fapi_nr_ul_config_pucch_pdu;

typedef struct csi_payload {
  uint64_t part1_payload;
  uint64_t part2_payload;
  int p1_bits;
  int p2_bits;
} nfapi_nr_ue_csi_payload_t;

typedef struct {
  /* when present, dedicated PUCCH-Resource (9.2.3/9.2.5), else Table 9.2.1-1 common HARQ-ACK */
  NR_PUCCH_Resource_t *pucch_resource;
  uint32_t ack_payload;
  int harq_ack_pucch_res_ind;
  uint8_t sr_payload;
  nfapi_nr_ue_csi_payload_t csi_payload;
  int n_sr;
  int n_harq;
  int n_CCE;
  int N_CCE;
  /* r_PUCCH from TS 38.213 9.2.1 (resource index 0..15), -1 if unused */
  int initial_pucch_id;
  /* ASN.1 pucch-ResourceCommon set (row index of Table 9.2.1-1) */
  int pucch_ResourceCommon;
} PUCCH_sched_t;

typedef struct {
  bool active;
  bool ack_received;
  uint8_t  pucch_resource_indicator;
  /* -1: dedicated PUCCH-Config (38.213 9.2.3)
   * else: ASN.1 pucch-ResourceCommon Table 9.2.1-1 row 0..15, fixed at the DCI */
  int pucch_ResourceCommon;
  frame_t ul_frame;
  int ul_slot;
  uint8_t ack;
  int n_CCE;
  int N_CCE;
  int dai_cumul;
  bool fb_done;
  int dci_abs_slot;
  bool dai_conflict;
  int8_t delta_pucch;
  uint32_t R;
  uint32_t TBS;
  int last_ndi;
  int round;
} NR_UE_DL_HARQ_STATUS_t;

static inline int u9_fit(uint64_t v, int hi, int lo)
{
  const int n = hi - lo + 1;
  return n >= 64 || v < (1ull << n);
}

static inline uint64_t u9_f(uint64_t v, int lo)
{
  return v << lo;
}

#define FKH_NB 8         /* bind words per UCI_JOB (ue_fack FK_NB) */

#define FKH_UCI_MAXW (5 + FKH_NB)

#define FKH_UCI_H0 0x46   /* h0 [7:0] */

enum { FKH_SRC_NACK = 0, FKH_SRC_ACK = 1, FKH_SRC_BOUND = 2, FKH_SRC_INVALID = 3 };

typedef struct {
  uint32_t tag;
  int frame, slot, pid, pos, src;
} fkh_bind_t;

typedef struct {
  int frame, slot, s_b, seq;
  int32_t off;      /* rf ticks: sym_start(S_b) - N_TA_offset - TA (122.88 MHz ticks) */
  uint16_t lut;     /* F0 LUT, 0 for F1 / F2 */
  uint64_t w[3];    /* the 0x43 descriptor (u7c_pucch) with every bound bit 0 */
  int nb;
  fkh_bind_t b[FKH_NB];
} fkh_uci_t;

static inline int fkh_pos(int n_harq, int idx) { return n_harq - 1 - idx; }

static inline int32_t fkh_sym_start(int l) { return l <= 0 ? 0 : 4448 + 4384 * (l - 1); }

enum { FKH_FMT_OK = 0, FKH_FMT_NB, FKH_FMT_SB, FKH_FMT_SRC, FKH_FMT_POS, FKH_FMT_POSDUP, FKH_FMT_PUCCH, FKH_FMT_OFF,
       FKH_FMT_BOUNDBIT, FKH_FMT_FIELD };

#define FKH_NOCC 80      /* codebook occasions kept: (frame & 3) * 20 + slot (4 frames = 40 ms) */

#define FKH_NPEND 16     /* pending positions per occasion (more = constant NACK, counted) */

typedef struct {
  int idx;       /* codebook index i (o_ACK bit i): dai_cumul - 1 (one TB) or 2 (dai_cumul - 1) + cw (two TBs) */
  uint32_t tag;  /* PDSCH job handle (epoch [31:24] / sequence [23:0]) */
  int frame, slot, pid; /* the PDSCH's frame / slot / HARQ id (the board's TB record carries the same) */
} fkh_pend_t;

typedef struct {
  int used, frame, slot, closed; /* closed = get_downlink_ack finished the codebook (n_harq final) */
  int n_harq, two_tb, n;
  int overflow;                  /* more pending positions than FKH_NPEND: the rest became constant NACKs */
  fkh_pend_t p[FKH_NPEND];
} fkh_occ_t;

typedef struct {
  pthread_mutex_t mu;
  fkh_occ_t occ[FKH_NOCC];
  /* counters */
  uint64_t n_pend, n_drop_dup, n_overflow, n_taken, n_stale, n_untaken;
} fkh_cb_t;

enum {
  U7C_OK = 0,
  U7C_REJ_FIELD = 1,      /* a value does not fit its descriptor bits / is out of the fabric's range */
  U7C_REJ_UCI = 2,
  U7C_REJ_TP = 3,         /* transform precoding */
  U7C_REJ_PTRS = 4,       /* PT-RS (pdu_bit_map bit) */
  U7C_REJ_LAYERS = 5,     /* nrOfLayers != 1 or DMRS port other than 1000 */
  U7C_REJ_DMRS = 6,       /* DMRS type 2 */
  U7C_REJ_HOP = 7,        /* PUSCH frequency hopping / SRS hopping / PUCCH group or sequence hopping */
  U7C_REJ_ALLOC = 8,      /* PUSCH type-0 allocation or interleaved VRB */
  U7C_REJ_NOTB = 9,       /* PUSCH without TB bytes, or TB size 0 */
  U7C_REJ_PUCCH_FMT = 10, /* PUCCH format 3 / 4 */
  U7C_REJ_F2_BITS = 11,
  U7C_REJ_PRACH_LONG = 12,/* long sequence (839) or a dftlen other than 4096 / 2048 / 1024 */
  U7C_REJ_PRACH_RS = 13,  /* restricted set */
  U7C_REJ_SRS_PORTS = 14, /* more than 1 SRS port */
  U7C_REJ_SRS_OAI = 15,   /* OAI's generate_srs_nr refused the configuration */
  U7C_REJ_LIMIT = 16,     /* more PDUs of a kind than the fabric takes per slot (1 PUSCH, 2 PUCCH, 1 PRACH, 1 SRS) */
  U7C_REJ_BUF = 17,       /* output buffer too small */
};

typedef struct {
  uint16_t gain;
  uint16_t pdu_index;     /* PUSCH: dlsch_front's pdu index (pairs CW and MAP in the chain) */
  uint8_t srs_table_slot; /* SRS: which of the 4 downloaded sequence tables (host cache) */
} u7c_opt_t;

