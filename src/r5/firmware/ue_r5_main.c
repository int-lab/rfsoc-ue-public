/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_r5_main.c: R5: main program of the firmware ue_r5_s10c.elf: start-up, memory map, slot interrupt, main
 *   loop.
 */
#include <stdint.h>
#include "r5_hw.h"
#include "r5_mpu.h"
#include "r5_log.h"
#include "r5_gic.h"
#include "r5s_core.h"
#include "r5s1_ext.h"
#include "r5s2_auth.h"
#include "r5s3_tm.h"
#include "r5s4_dmir.h"
#include "r5s5_ul.h"
#include "r5s6_ul2.h"
#include "r5f_mem.h" /* the FIXED boot-time reserved regions (no CMA carve-out) */
#ifdef R5S10C_A4
#include "r5s10c_a4.h"
#endif

#define RSC_CARVEOUT 0
#define RSC_TRACE 2
#define FW_ADDR_ANY 0xFFFFFFFFu
#define STATUS_LEN 256
#define IOU_SCNTRS_CNT_LO 0xFF260008u 
#define IOU_SCNTRS_CNT_HI 0xFF26000Cu
#define IOU_SCNTRS_FREQ 0xFF260020u
#define GICD_ISPENDR(n) (GICD_BASE + 0x200 + 4 * (n))
#define IRQ_BIT(id) (1u << ((id) % 32))
#define IRQ_REG(id) ((id) / 32)
#define CYC_PER_US 500u
#define DEDUP_CYC (20u * CYC_PER_US)
#define STORM_WIN_CYC (1000u * CYC_PER_US)
#define STORM_N 32u
#define REG_SHM 6          /* the FIXED r5shm, one 1-MiB region (the 1-MiB CMA carve-out; same number / attributes) */
#define REG_TBS 4          /* r5tbs */
#define R5S7_MB_MHZ 500u  /* the R5 clock for the micro-benchmark's ns (the r5s2 logs convert cycles at 500 MHz) */
#define REG_STG 7
#define REG_RR0 8          /* ring R slots: regions 8..11; descriptors 12 (13 = ring S, 14 = ue_ringr registers) */
#define REG_RS 13
#define REG_PL 14          /* + 15 (board; the QEMU image's stack guard is 15, it maps no PL) */
#ifdef R5S10C_A4
#define REG_A4W 11         /* ring R's slots now take regions 8..10 */
#define RR_SLOT_REGS 3u
#endif

struct fw_rsc_trace { uint32_t type, da, len, reserved; char name[32]; };
struct fw_rsc_carveout { uint32_t type, da, pa, len, flags, reserved; char name[32]; };
struct r5_rsc_table { /* the two trace buffers only - NO carve-out (r5shm is fixed boot-time reserved memory, r5f_mem.h) */
  uint32_t ver, num, reserved[2];
  uint32_t offset[2];
  struct fw_rsc_trace log, status;
};
__attribute__((section(".trace"), aligned(64))) char r5_status[STATUS_LEN];
__attribute__((section(".resource_table"), used, aligned(8))) struct r5_rsc_table r5_rsc_table = {
    .ver = 1, .num = 2,
    .offset = {__builtin_offsetof(struct r5_rsc_table, log), __builtin_offsetof(struct r5_rsc_table, status)},
    .log = {.type = RSC_TRACE, .da = (uint32_t)(uintptr_t)r5_trace_buf, .len = R5_TRACE_LEN, .name = "r5_log"},
    .status = {.type = RSC_TRACE, .da = (uint32_t)(uintptr_t)r5_status, .len = STATUS_LEN, .name = "r5_status"},
};

static r5s_t S;
static r5s1_t X;
static uint32_t g_tcm_ok, g_sg_on; /* the TCM self-check passed / the stack guard is armed (status line) */
static volatile uint32_t g_armed, g_have_shm;
static struct { uint32_t n_irq, n_dup, n_storm, win_cyc, win_n, last_cyc, have_last, isr_max; } g_isr;
volatile uint32_t r5o_assert_n;
void r5o_assert(int line) { r5o_assert_n++; r5_log("ue_r5_s2: shim assert line %d\n", line); }

/* ------------------------------------------------------------------ platform */
static uint64_t now_fn(void)
{
  uint32_t h, l, h2;
  do {
    h = mmio_r32(IOU_SCNTRS_CNT_HI);
    l = mmio_r32(IOU_SCNTRS_CNT_LO);
    h2 = mmio_r32(IOU_SCNTRS_CNT_HI);
  } while (h != h2);
  return ((uint64_t)h << 32) | l;
}
uint64_t r5mb_now(void) { return now_fn(); }
static uint32_t now_lo_fn(void) { return mmio_r32(IOU_SCNTRS_CNT_LO); } /* one read (the probe's inner loop) */

/* cover [pa, pa + len) with naturally aligned power-of-two MPU regions r0 .. r0 + nmax - 1 (read-only Normal-NC on the board) */
static int mpu_cover(uint32_t pa, uint32_t len, unsigned r0, unsigned nmax)
{
  unsigned r = r0;
  while (len) {
    unsigned k = 31;
    while (k > 5 && (((pa & ((1u << k) - 1u)) != 0) || (1u << k) > len))
      k--;
    if (k <= 5 || r >= r0 + nmax)
      return -1;
    r5_mpu_region(r, pa, k, R5_MPU_NORMAL_NC_RO);
    r++, pa += 1u << k, len -= 1u << k;
  }
  return (int)(r - r0);
}
static const volatile uint8_t *map_fn(uint32_t pa, uint32_t len, int idx)
{
  if (pa >= 0x80000000u || len > 0x10000000u || pa + len > 0x80000000u)
    return 0;
  if (pa < R5F_RES_HI && R5F_RES_LO < pa + len)    /* never alias any FIXED reserved region (r5tbs, r5fw, r5shm) */
    return 0;
  if (pa < 0x00040000u)                             /* never over the TCM's local addresses */
    return 0;
#ifdef R5S10C_A4
  const int n = idx == 0 ? mpu_cover(pa, len, REG_RR0, RR_SLOT_REGS) : mpu_cover(pa, len, REG_RR0 + 4, 1);
#else
  const int n = idx == 0 ? mpu_cover(pa, len, REG_RR0, 4) : mpu_cover(pa, len, REG_RR0 + 4, 1);
#endif
  if (n < 0) {
    r5_log("ue_r5_s2: ring R %s at %08x + %x: not coverable by MPU regions -> refused\n", idx ? "desc" : "slots", pa, len);
    return 0;
  }
  r5_log("ue_r5_s2: ring R %s at %08x + %x: %d read-only Normal-NC region(s)\n", idx ? "desc" : "slots", pa, len, n);
  return (const volatile uint8_t *)pa;
}
static void gic_slot_off(void)
{
  mmio_w32(GICD_ICENABLER(IRQ_REG(IRQ_ID_SLOT)), IRQ_BIT(IRQ_ID_SLOT));
  mmio_w32(GICD_ICPENDR(IRQ_REG(IRQ_ID_SLOT)), IRQ_BIT(IRQ_ID_SLOT));
  dsb();
}
static void quiesce_fn(void)
{
  r5_irq_disable();
  if (g_armed) {
    g_armed = 0;
    gic_slot_off();
    mmio_w32(GICC_CTLR, 0);
    mmio_w32(GICD_CTLR, 0);
    dsb();
  }
}
static uint32_t cyc_fn(void) { return r5_cycles(); }

/* ------------------------------------------------------------------ platform of r5s2_auth.c: the two ue_ringr registers, ring S, IRQ mask */
__attribute__((section(".bss_s2z"), aligned(8))) static r5s2_t Z; /* BTCM1 (r5_tcm4_s2.ld); written only after the TCM self-check */
static r5s3_t T3; /* the computed-template part (BTCM0) */
/* the full address in a register (no base + offset addressing: the build's PL address scan sees every address the image forms) */
static uint32_t pl_rd(uint32_t pa)
{
  if (pa != R5S2_RINGR_CONS_R) return 0u;
  uint32_t a = R5S2_RINGR_CONS_R;
  __asm__ volatile("" : "+r"(a));
  return *(volatile const uint32_t *)a;
}
static void pl_wr(uint32_t pa, uint32_t v)
{
  if (pa != R5S2_RINGR_PROD_R) return;
  uint32_t a = R5S2_RINGR_PROD_R;
  __asm__ volatile("" : "+r"(a));
  *(volatile uint32_t *)a = v;
  __asm__ volatile("dsb" ::: "memory");
}
static uint8_t *rs_map(uint32_t pa, uint32_t log2)
{
  if (log2 < 12 || log2 > 22 || (pa & ((1u << log2) - 1u)) || pa < 0x00040000u || pa >= 0x80000000u || pa + (1u << log2) > 0x80000000u)
    return 0;
  if (pa < R5F_RES_HI && R5F_RES_LO < pa + (1u << log2)) /* never over a FIXED reserved region */
    return 0;
  r5_mpu_region(REG_RS, pa, log2, R5_MPU_NORMAL_NC); /* RW, XN: the R5 writes frames + descriptors, the fabric reads */
  r5_log("ue_r5_s2: ring S buffer %08x + %x: RW Normal-NC region %u\n", pa, 1u << log2, REG_RS);
  return (uint8_t *)pa;
}
static uint32_t irq_save_fn(void)
{
  uint32_t c;
  __asm__ volatile("mrs %0, cpsr\n cpsid i" : "=r"(c)::"memory");
  return c;
}
static void irq_restore_fn(uint32_t c) { if (!(c & 0x80u)) __asm__ volatile("cpsie i" ::: "memory"); }
static const r5s2_plat_t PLAT2 = {.now = now_fn, .rd = pl_rd, .wr = pl_wr, .map_rs = rs_map, .irq_save = irq_save_fn,
                                  .irq_restore = irq_restore_fn, .cyc = cyc_fn
                                  , .now_lo = now_lo_fn
};
static void quiesce_s2_fn(void)
{
  Z.quiesced = 1, Z.armed = 0; /* the agent's STOP: no PL access from here on (before the GIC goes off) */
  quiesce_fn();
}
static const r5s_plat_t PLAT = {now_fn, map_fn, quiesce_s2_fn};
#ifdef R5S10C_A4
/* The address is formed in a register (no base + offset addressing: the build's PL scan sees it; --store 0xa00d0058
  is the only use it allows in region 11's window). All code of r5s10c_a4.h lives in ATCM1 (section .r5s10c_text ->
  .text_b of the linker script): ATCM0 has no room left. */
   
#define A4T __attribute__((noinline, section(".r5s10c_text")))
static r5s10c_r5_t A4R;
static A4T void ringw_cons_wr(uint32_t v)
{
  uint32_t a = R5S10C_RINGW_CONS_R;
  __asm__ volatile("" : "+r"(a));
  *(volatile uint32_t *)a = v;
  __asm__ volatile("dsb" ::: "memory");
}
/* the one evaluation (wr = 1: after a consumed frame; 0: the main loop's step). No PL access once a quiesce is requested */
static A4T void a4_eval(uint32_t c, int wr)
{
  r5s10c_r5_eval(&A4R, c, wr, now_fn(), !Z.quiesced && Z.q_seen == Z.h->q_req, S.ring_ok && S.mode != R5C_MODE_OFF);
}
A4T void r5s10c_core_cons(uint32_t c) { a4_eval(c, 1); }
/* boot: the magic (the agent asks only an image that has it) + region 11 = ue_ringw 0xA00D0040..5F, one 32-B Device region READ-WRITE
   (cons_r 0x58; the window also holds n_log2_a 0x40, n_log2_r 0x48 and cons_a 0x50 - the build's PL scan refuses any store into it
   other than 0x58, with a planted-store control); ring R's slots now take regions 8..10 only (RR_SLOT_REGS) */
static A4T void a4_setup(uint8_t *shm)
{
  r5s10c_r5_init(&A4R, shm, ringw_cons_wr);
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_A4W));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(R5S10C_RINGW_WIN));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (3u << 8) | (2u << 3))); /* XN, AP RW, TEX 010 device (as region 14) */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((5u - 1u) << 1) | 1u));               /* 32 B, enabled */
  __asm__ volatile("dsb\n isb" ::: "memory"); /* no log line: ATCM1 keeps its 1-KB margin; the agent prints the state */
}
#endif
/* the hooks: the tag each job is built with, the send / refuse decision right after the build */
static uint32_t pd_handle_fn(void *ctx, uint32_t a20) { (void)ctx; return r5s2_active(&Z, R5S2_C_PD) ? r5s2_tag_for(&Z, a20, R5S2_C_PD) : 0u; }
static void pd_job_fn(void *ctx, uint32_t a20, uint32_t abs, int got, int v, const r5c_job_out_t *jo, int ndi, int pid, uint64_t T, int have_T)
{
  (void)ctx;
  if (got < 0 || !jo)
    r5s2_refuse(&Z, R5S2_C_PD, a20, abs, R5S2_R_NOOK);
  else if (v != 0)
    r5s2_refuse(&Z, R5S2_C_PD, a20, abs, R5S2_R_VERDICT);
  else
    (void)r5s2_job(&Z, R5S2_C_PD, a20, abs, jo->w, 8u * R5C_PDSCH_W, T, have_T, v, (uint32_t)ndi, (uint32_t)pid);
}
static uint32_t pc_tag_fn(void *ctx, uint32_t a20)
{
  (void)ctx;
  return r5s2_active(&Z, R5S2_C_PC) ? r5s2_tag_for(&Z, a20, R5S2_C_PC) : 0u;
}
static void pc_job_fn(void *ctx, uint32_t a20, uint32_t abs, int nw, int v, const uint32_t *w, uint64_t T)
{
  (void)ctx;
  r5s3_pc_issued(&T3, abs); /* the issue frontier (late generations) */
  if (nw <= 0)
    r5s2_refuse(&Z, R5S2_C_PC, a20, abs, nw == 0 ? R5S2_R_EMPTY : R5S2_R_SCOPE);
  else if (v != 0)
    r5s2_refuse(&Z, R5S2_C_PC, a20, abs, R5S2_R_VERDICT);
  else
    (void)r5s2_job(&Z, R5S2_C_PC, a20, abs, w, 4u * (uint32_t)nw, T, 1, 0, 0, 0);
}
/* the OCM part (r5s5_ul.c + r5c_ul.c) is called only after the OCM check passed (g_ocm_ok); otherwise counted,
  nothing else */
static uint32_t g_ocm_ok;
static uint32_t g_shm_map = 0x40000u; /* the carve-out bytes MPU region 6 covers */
static uint8_t *g_tbs;
static uint32_t g_tbs_wb; /* 1 = region 4 programmed */
static const r5s6_plat_t PLAT6 = {.now = now_fn, .cyc = cyc_fn};
static r5s5_page_t *g_s5pg;
static const r5s5_plat_t PLAT5 = {.now = now_fn, .cyc = cyc_fn};
void r5s5_core_group(uint32_t abs, int sfn, int sl, const r5c_dci_in_t *din, int nd, uint32_t mode, uint64_t T, int have_T)
{
  if (g_ocm_ok)
    r5s5_group(abs, sfn, sl, din, nd, mode, T, have_T);
  else if (g_s5pg)
    g_s5pg->k[R5S5_K_GROUP_OFF]++;
}
static void ctl2_other_fn(void *ctx, uint32_t type, const void *pl, int n)
{
  (void)ctx;
  if (r5s3_ctl2(&T3, type, pl, n)) /* TMCFG chunks / ACTIVE (main loop: r5s1_poll -> ctl2_drain) */
    return;
  if (type == R5C_T_UL1CFG_CHUNK || type == R5C_T_UL1CFG_ACTIVE || type == R5C_T_ULTA) {
    if (g_ocm_ok)
      (void)r5s5_ctl2(type, pl, n);
    else if (g_s5pg)
      g_s5pg->k[R5S5_K_CTL2_OFF]++;
    return;
  }
  if (type == R5S2_T_RINGS && n == (int)sizeof(r5s2_rings_cfg_t)) {
    const int rc = r5s2_rings(&Z, (const r5s2_rings_cfg_t *)pl);
    r5_log("ue_r5_s2: ring S configuration -> %d (rs_state %u, p0 %u)\n", rc, Z.h->rs_state, ((const r5s2_rings_cfg_t *)pl)->p0);
  }
}
static const r5s1_plat_t PLAT1 = {.cyc = cyc_fn, .s2_ctx = 0, .pc_tag = pc_tag_fn, .pc_job = pc_job_fn, .ctl2_other = ctl2_other_fn};

/* ------------------------------------------------------------------ the strobe ISR */
static void slot_isr(void *ctx, unsigned id)
{
  (void)ctx, (void)id;
  const uint32_t c0 = r5_cycles();
  const uint64_t t = now_fn();
  g_isr.n_irq++;
  if ((uint32_t)(c0 - g_isr.win_cyc) > STORM_WIN_CYC)
    g_isr.win_cyc = c0, g_isr.win_n = 0;
  if (++g_isr.win_n > STORM_N) { /* storm: ID 123 off for good (the main loop keeps running, strobes stop) */
    gic_slot_off();
    g_isr.n_storm++;
    S.st.k[R5S_K_STROBE_STORM] = g_isr.n_storm;
    return;
  }
  if (g_isr.have_last && (uint32_t)(c0 - g_isr.last_cyc) < DEDUP_CYC) {
    g_isr.n_dup++;
    S.st.k[R5S_K_STROBE_DUP] = g_isr.n_dup;
    return;
  }
  g_isr.have_last = 1, g_isr.last_cyc = c0;
  r5s_strobe_isr(&S, t);
  const uint32_t d = r5_cycles() - c0;
  if (d > g_isr.isr_max)
    g_isr.isr_max = d;
}

void r5_fault(uint32_t kind, uint32_t lr, uint32_t dfsr, uint32_t dfar)
{
  static int in_fault;
  if (!in_fault) {
    in_fault = 1;
    Z.quiesced = 1, Z.armed = 0;
    if (g_armed) { g_armed = 0; gic_slot_off(); }
  }
  if (g_have_shm) {
    S.pg->fault[0] = kind, S.pg->fault[1] = lr, S.pg->fault[2] = dfsr, S.pg->fault[3] = dfar;
    S.ctl->r5_flags = S.ctl->r5_flags | R5C_RF_FAULT;
    S.ctl->fault_code = kind;
    dsb();
  }
  r5_log("FAULT kind %u lr %08x dfsr %08x dfar %08x\n", kind, lr, dfsr, dfar);
  for (;;)
    __asm__ volatile("wfi");
}

/* ------------------------------------------------------------------ status line (the agent reads its tokens) */
static char *put_s(char *p, const char *s) { while (*s) *p++ = *s++; return p; }
static char *put_d(char *p, uint32_t v)
{
  char b[10];
  int n = 0;
  do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v);
  while (n) *p++ = b[--n];
  return p;
}
static char *put_x(char *p, uint32_t v)
{
  for (int i = 7; i >= 0; i--) { const unsigned d = (v >> (4 * i)) & 0xF; *p++ = (char)(d < 10 ? '0' + d : 'a' + d - 10); }
  return p;
}
static void status_line(const char *st, uint32_t cnt)
{
  char *p = r5_status;
  p = put_s(p, "ue_r5_s2 "), p = put_s(p, st);
  p = put_s(p, " cnt="), p = put_d(p, cnt);
  p = put_s(p, " shm="), p = put_x(p, g_have_shm ? R5F_SHM_PA : 0); /* the fixed pa (r5s2_board.sh's shm_pa() unchanged) */
  p = put_s(p, " mode="), p = put_d(p, S.mode);
  p = put_s(p, " ring="), p = put_d(p, g_have_shm ? S.pg->ring_state : 0);
  p = put_s(p, " fr="), p = put_d(p, S.st.k[R5S_K_FRAMES]);
  p = put_s(p, " jobs="), p = put_d(p, S.st.k[R5S_K_JOBS]);
  p = put_s(p, " irq="), p = put_d(p, g_isr.n_irq);
  p = put_s(p, " gaps="), p = put_d(p, S.st.k[R5S_K_GAPS]);
  p = put_s(p, " late="), p = put_d(p, S.st.k[R5S_K_LATE]);
  p = put_s(p, " pc="), p = put_d(p, X.st.k[R5S1_K_PC_JOBS]);
  p = put_s(p, " k1="), p = put_d(p, X.st.k[R5S1_K_K1_OCC]);
  p = put_s(p, " tcm="), p = put_d(p, g_tcm_ok);
  p = put_s(p, " sg="), p = put_d(p, g_sg_on);
  p = put_s(p, " s2="), p = put_d(p, g_have_shm ? Z.h->auth_state : 0);
  p = put_s(p, " rs="), p = put_d(p, g_have_shm ? Z.h->rs_state : 0);
  p = put_s(p, " spd="), p = put_d(p, Z.st.k[R5S2_K_SENT_PD]);
  p = put_s(p, " spc="), p = put_d(p, Z.st.k[R5S2_K_SENT_PC]);
  p = put_s(p, " wd="), p = put_d(p, Z.st.k[R5S2_K_WD_STEAL] + Z.st.k[R5S2_K_WD_REVOKE] + Z.st.k[R5S2_K_WD_QUIESCE]);
  p = put_s(p, " q="), p = put_d(p, Z.quiesced);
  /* the computed-template image's token = its newest computed generation (the r5s3 page has the rest). Worst case of the
    whole line with every number at 10 digits: 248 of STATUS_LEN 256 */
  p = put_s(p, " s3="), p = put_d(p, g_have_shm ? T3.pg->k[R5S3_K_GEN_LAST] : 0);
  *p++ = '\n';
  *p = 0;
  dsb();
}

extern uint8_t __atcm0_bss_start[], __atcm0_bss_end[], __atcm1_bss_start[], __atcm1_bss_end[], __stack_irq_top[];

/* the boot-time TCM self-check. r5_tcm4.ld puts one marker pair at the END of ATCM1 (0x1FFF8, const) and one at the END
   of BTCM1 (0x3FFF8, data); both arrive through remoteproc's load of their own segment. If the R5's local 0x10000 / 0x30000 were not
   the second banks (no lockstep / no TCM_COMB, or an alias of bank 0), the R5 reads 0 (the unused tail of bank 0) instead of the
   marker. Checked FIRST in main(), before any write into ATCM1 / BTCM1 and before any call into code there (r5c_k1, r5c_pdcch,
   the r5s1 extension): on a mismatch the image idles with the status line "TCMBAD" and arms nothing. */
#define TCMCHK_A1 0x31435441u /* "ATC1" */
#define TCMCHK_B1 0x31435442u /* "BTC1" */
__attribute__((section(".tcmchk_a1"), used, aligned(8))) const uint32_t g_tcmchk_a1[2] = {TCMCHK_A1, ~TCMCHK_A1};
__attribute__((section(".tcmchk_b1"), used, aligned(8))) volatile uint32_t g_tcmchk_b1[2] = {TCMCHK_B1, ~TCMCHK_B1};
#ifdef R5S1_TCMCHK_FORCE_BAD
#define TCMCHK_WANT_A1 (TCMCHK_A1 ^ 1u)
#else
#define TCMCHK_WANT_A1 TCMCHK_A1
#endif
static int tcm_selfcheck(void)
{
  const volatile uint32_t *a1 = (const volatile uint32_t *)(uintptr_t)g_tcmchk_a1;
  volatile uint32_t *b1 = g_tcmchk_b1;
  const volatile uint32_t *a0x = (const volatile uint32_t *)((uintptr_t)a1 - 0x10000u), *b0x = (const volatile uint32_t *)((uintptr_t)b1 - 0x10000u);
  const uint32_t va0 = a1[0], va1 = a1[1], vb0 = b1[0], vb1 = b1[1], xb = b0x[1];
  int ok = (uintptr_t)a1 >= 0x10000u && (uintptr_t)a1 < 0x20000u && (uintptr_t)b1 >= 0x30000u && (uintptr_t)b1 < 0x40000u;
  ok = ok && va0 == TCMCHK_WANT_A1 && va1 == ~TCMCHK_A1 && vb0 == TCMCHK_B1 && vb1 == ~TCMCHK_B1;
  if (ok) { /* BTCM1 is RAM: a write must read back there and must NOT show up 64 KiB lower (bank 0) */
    b1[1] = 0x5AA5C33Cu;
    __asm__ volatile("dsb" ::: "memory");
    ok = b1[1] == 0x5AA5C33Cu && b0x[1] == xb;
    b1[1] = ~TCMCHK_B1;
  }
  r5_log("ue_r5_s2: TCM self-check %s: ATCM1 %08x %08x @%08x (bank-0 alias %08x), BTCM1 %08x %08x @%08x (bank-0 alias %08x)\n",
         ok ? "OK" : "FAILED", va0, va1, (uint32_t)(uintptr_t)a1, a0x[0], vb0, vb1, (uint32_t)(uintptr_t)b1, b0x[0]);
  return ok;
}
/* a 32-B no-access MPU region at the bottom of the SYS stack (r5_tcm4.ld: .stacks 32-B aligned; the IRQ stack's top is the
   SYS stack's bottom): an overflow faults (r5_fault: FAULT in the status / log, the A53 sees the heartbeat stop) instead of silently
   overwriting the IRQ / SVC / ABT stacks. Region 7 on the board (free: ring R uses 8-15, the carve-out 6), 15 in the QEMU image. */
#define REG_SGUARD 3u /* region 3 = RPU_GLBL_CNTL, read ONCE before this in main - nothing reads it later; the guard (TCM, inside region 0)
     still wins over region 0: 3 > 0 */
static void stack_guard(void)
{
  const uint32_t base = (uint32_t)(uintptr_t)__stack_irq_top;
  if (base & 31u)
    return;
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_SGUARD));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(base));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (1u << 3))); /* XN, AP 000 = no access, TEX 001 Normal NC */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((5u - 1u) << 1) | 1u)); /* 32 B, enabled */
  __asm__ volatile("dsb\n isb" ::: "memory");
  g_sg_on = 1;
}
#ifdef R5S1_STACK_PROBE
__attribute__((noinline)) static uint32_t stack_eat(uint32_t n)
{
  volatile uint32_t buf[64];
  for (int i = 0; i < 64; i++) buf[i] = n + (uint32_t)i;
  if (!n)
    return 0;
  const uint32_t r = stack_eat(n - 1u); /* buf is read AFTER the call: every frame stays on the stack */
  return r + buf[(n + 1u) & 63u];
}
#endif

/* the OCM window. r5_tcm4_s5.ld puts r5c_ul.o + r5s5_ul.o (code, rodata, data, bss) at 0xFFFC0000; remoteproc loads
  that segment through the overlay's `sram` node (r5fss_lockstep_ocm.dtbo). The MPU has no OCM region before this
  (BR = 0: any access faults), so: region 5 = 128 KiB Normal WB RW executable, then the loaded bytes [__ocm_start,
  __ocm_load_end) against the build's FNV (build_s5.sh: 2-pass link, --defsym r5s5_ocm_fnv=), then the OCM bss is
  zeroed (word writes) and r5s5_init runs. A mismatch no `sram` node: the segment was never loaded */
#define REG_OCM 5u
#define OCM_BASE 0xFFFC0000u
#define OCM_LOG2 17u
#define OCM_END_BAD(e) ((e) > OCM_BASE + 0x20000u)
extern uint8_t __ocm_start[], __ocm_load_end[], __ocm_bss_start[], __ocm_bss_end[], __ocm_end[];
extern const uint8_t r5s5_ocm_fnv[]; /* --defsym r5s5_ocm_fnv=0x... (its ADDRESS is the value) */
static void ocm_setup(uint8_t *shm)
{
  r5s5_page_t *pg = (r5s5_page_t *)(shm + R5S5_OFF);
  for (uint32_t *z = (uint32_t *)(void *)pg; z < (uint32_t *)(void *)(shm + R5S5_OFF + R5S5_BYTES); z++) *(volatile uint32_t *)z = 0;
  pg->magic = R5S5_MAGIC, pg->version = R5S5_VERSION, pg->bytes = R5S5_BYTES, pg->n_k = R5S5_K_N;
  g_s5pg = pg;
  const uint32_t want = (uint32_t)(uintptr_t)r5s5_ocm_fnv, n = (uint32_t)(__ocm_load_end - __ocm_start);
  pg->k[R5S5_K_OCM_FNV_EXP] = want, pg->k[R5S5_K_OCM_BYTES] = n;
  if ((uint32_t)(uintptr_t)__ocm_start != OCM_BASE || OCM_END_BAD((uint32_t)(uintptr_t)__ocm_end) || !n) {
    pg->k[R5S5_K_OCM] = R5S5_OCM_BAD;
    r5_log("ue_r5_s5: OCM layout unexpected (%08x..%08x): UL-1 shadow OFF\n", (uint32_t)(uintptr_t)__ocm_start, (uint32_t)(uintptr_t)__ocm_end);
    return;
  }
  r5_mpu_region(REG_OCM, OCM_BASE, OCM_LOG2, R5_MPU_NORMAL_WB);
  uint32_t h = 2166136261u;
  for (const volatile uint8_t *b = __ocm_start; b < __ocm_load_end; b++) h = (h ^ *b) * 16777619u;
  pg->k[R5S5_K_OCM_FNV_GOT] = h;
  if (h != want) {
    pg->k[R5S5_K_OCM] = R5S5_OCM_BAD;
    r5_log("ue_r5_s5: OCM check FAILED (fnv %08x, build %08x, %u B at %08x): UL-1 shadow OFF (no `sram` node in the overlay?)\n", h, want, n, OCM_BASE);
    return;
  }
  for (uint32_t *z = (uint32_t *)(void *)__ocm_bss_start; z < (uint32_t *)(void *)__ocm_bss_end; z++) *(volatile uint32_t *)z = 0;
  __asm__ volatile("dsb" ::: "memory");
  r5s5_init(&PLAT5, pg, &X.shd2);
  { /* the UL-2 shadow (OCM code too; its page R5S6 at + R5S6_OFF; OFF when the carve-out is not the 1-MiB one) */
    const int st6 = r5s6_init(&PLAT6, shm, g_shm_map, g_tbs, &X.shd2); /* the TB store (r5tbs on the board) */
    r5_log("ue_r5_s7: UL-2 shadow %s (r5shm mapped %x of %x B; page R5S6 at +0x%x; TB store %08x %s)\n", st6 == R5S6_ST_ON ? "ready" : "OFF (no room)",
           g_shm_map, R5F_SHM_LEN, R5S6_OFF, (uint32_t)(uintptr_t)g_tbs, g_tbs_wb ? "r5tbs Normal-WB region 4" : "in r5shm (QEMU)");
    if (st6 == R5S6_ST_ON) { /* the boot-time micro-benchmark (once, before arming; r5s6 page s7_mb_*: the agent prints it) */
      r5s6_mbench(R5S7_MB_MHZ);
      const volatile uint32_t *k6 = (const volatile uint32_t *)(shm + R5S6_OFF + 16u);
      r5_log("ue_r5_s7: MBENCH ns/KiB @%u MHz: NC rd w %u b %u wr %u | inv %u ps/line | staging WB cold w %u b %u warm w %u | store wr %u rd %u | "
             "copy store->NC %u | fnv store %u chk store %u\n", R5S7_MB_MHZ, k6[R5S6_K_S7_MB_NC_RD_W], k6[R5S6_K_S7_MB_NC_RD_B],
             k6[R5S6_K_S7_MB_NC_WR], k6[R5S6_K_S7_MB_INV_LINE_PS], k6[R5S6_K_S7_MB_WB_COLD_W], k6[R5S6_K_S7_MB_WB_COLD_B],
             k6[R5S6_K_S7_MB_WB_WARM_W], k6[R5S6_K_S7_MB_ST_WR], k6[R5S6_K_S7_MB_ST_RD], k6[R5S6_K_S7_MB_CP_ST_NC],
             k6[R5S6_K_S7_MB_FNV_ST], k6[R5S6_K_S7_MB_CHK_ST]);
    }
  }
  g_ocm_ok = 1;
  pg->k[R5S5_K_OCM] = R5S5_OCM_OK;
  r5_log("ue_r5_s5: OCM OK (%u B loaded, fnv %08x; bss %u B zeroed; MPU region %u): UL-1 shadow ready, page R5S5 at +0x%x\n", n, h,
         (uint32_t)(__ocm_bss_end - __ocm_bss_start), REG_OCM, R5S5_OFF);
}

int main(void)
{
  if (!tcm_selfcheck()) {
    for (uint32_t c = 0;; c++)
      if ((c & 0xFFFFF) == 0) status_line("TCMBAD", c);
  }
  g_tcm_ok = 1;
  const uint32_t rpu_glbl = mmio_r32(RPU_GLBL_CNTL); /* before stack_guard() takes region 3 */
  stack_guard();
#ifdef R5S1_STACK_PROBE
  r5_log("R5S1 stack probe: guard %u at %08x\n", g_sg_on, (uint32_t)(uintptr_t)__stack_irq_top);
  r5_log("R5S1 stack probe: %u (must not be reached)\n", stack_eat(100000u));
#endif
  /* r5_tcm4.ld: the bss placed in ATCM (r5c_dci / r5c_rect / r5c_jobb / r5_gic) is outside r5_start.S's zero range: zero it before
     anything uses it (word writes: TCM ECC) */
  for (uint32_t *z = (uint32_t *)__atcm0_bss_start; z < (uint32_t *)__atcm0_bss_end; z++) *(volatile uint32_t *)z = 0;
  for (uint32_t *z = (uint32_t *)__atcm1_bss_start; z < (uint32_t *)__atcm1_bss_end; z++) *(volatile uint32_t *)z = 0;
  const uint32_t pa = R5F_SHM_PA, len = R5F_SHM_LEN; /* FIXED, no carve-out */
  r5_pmu_init();
  r5_log("ue_r5_s2: up; RPU_GLBL_CNTL %08x; r5shm pa %08x len %x\n", rpu_glbl, pa, len); /* read before the guard */
  _Static_assert(R5F_SHM_LEN >= R5S1_SHM_BYTES && R5F_SHM_LEN == R5S6_SHM_BYTES, "r5shm holds s5's 256-KiB page + the UL-2 area");
  r5_mpu_region(REG_SHM, pa, R5F_SHM_LOG2, R5_MPU_NORMAL_NC); /* the whole 1 MiB, Normal-NC */
  { /* CMA's dma_alloc_coherent handed out a ZEROED page; the fixed region keeps the previous run's bytes -> zero it all
       before anything reads or publishes it (the agent / glue / daemon find the page only after the status line) */
    const uint32_t c0 = r5_cycles();
    for (volatile uint32_t *z = (volatile uint32_t *)pa; z < (volatile uint32_t *)(pa + len); z += 4) z[0] = 0, z[1] = 0, z[2] = 0, z[3] = 0;
    __asm__ volatile("dsb" ::: "memory");
    r5_log("ue_r5_s2: r5shm FIXED %08x + %x (boot-time reserved-memory, MPU region %u Normal-NC 2^%u): zeroed in %u cycles\n", pa, len,
           (unsigned)REG_SHM, (unsigned)R5F_SHM_LOG2, (unsigned)(r5_cycles() - c0));
  }
  g_shm_map = R5F_SHM_LEN; /* always the whole fixed 1 MiB */
  /* r5tbs = MPU region 4: Normal WRITE-BACK write-allocate (TEX 001 C 1 B 1), AP RW, XN; 512 KiB at 0x3EC80000 no-map
    in the r5f
    DTB: Linux never touches it; no PL master; the A53 never maps it). The store is R5-private: no cache maintenance is needed for
    correctness (nobody else reads it; a restarted R5 never trusts the old store: r5u2 starts every pid untrusted, store invalid) */
  _Static_assert(R5F_TBS_LEN == 0x80000u && 16u * 27648u <= R5F_TBS_LEN, "r5tbs holds 16 x 27 KiB (r5s6_ul2.c asserts R5U2_NPID x R5U2_TB_MAX)");
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_TBS));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(R5F_TBS_PA_BOARD));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (3u << 8) | (1u << 3) | (1u << 1) | (1u << 0))); /* XN, AP RW, WB WA */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((19u - 1u) << 1) | 1u));                                   /* 2^19 = 512 KiB, enabled */
  __asm__ volatile("dsb\n isb" ::: "memory");
  g_tbs = (uint8_t *)R5F_TBS_PA_BOARD, g_tbs_wb = 1;
  /* the R5 invalidates each byte range before reading it (r5s6_ul2.c). Nothing else of r5shm is in this window
    (r5s6_shm.h static asserts). */
  _Static_assert(R5S6_WB_OFF + R5S6_WB_BYTES <= R5F_SHM_LEN && R5S6_WB_LOG2 == 18u, "s7: staging window inside r5shm");
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_STG));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(pa + R5S6_WB_OFF));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (6u << 8) | (1u << 3) | (1u << 1) | (1u << 0))); /* XN, AP RO, WB WA */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((18u - 1u) << 1) | 1u));                                   /* 2^18 = 256 KiB */
  __asm__ volatile("dsb\n isb" ::: "memory");
  r5_log("ue_r5_s7: UL-2 staging %08x + %x: MPU region %u Normal-WB read-only XN (invalidate before read)\n", pa + R5S6_WB_OFF,
         R5S6_WB_BYTES, REG_STG);
  r5_log("ue_r5_s7: r5tbs %08x + %x: MPU region %u Normal-WB RW XN (the UL-2 TB store)\n", R5F_TBS_PA_BOARD, R5F_TBS_LEN, REG_TBS);
  const uint32_t fid = mmio_r32(IOU_SCNTRS_FREQ);
  (void)now_fn(); /* the system counter BEFORE any GIC write */
  r5s_init(&S, &PLAT, (void *)pa, fid, 0
  );
  r5s1_init(&X, &S, &PLAT1);
  r5s2_init(&Z, &PLAT2, (uint8_t *)pa, pa ^ r5_cycles() ^ 0x5352u);
  r5s3_init(&T3, &X, (uint8_t *)pa, cyc_fn); /* the r5s3 page (magic R5S3 at + R5S3_OFF) before any CTL2 message is read */
  r5s4_dmir_init((void *)pa, Z.h->boot_id); /* the mirror table (magic 4DMR at + R5S4_DMIR_OFF) before any ring-R frame */
  ocm_setup((uint8_t *)pa); /* the OCM check + the r5s5 page, before any ring-R frame / CTL2 message */
  X.hk.pd_handle = pd_handle_fn, X.hk.pd_job = pd_job_fn;
  /* ue_ringr's registers through two 32-B Device regions (the R5 MPU's smallest): region 14 = 0xA00E0040..5F READ-WRITE
     (prod_r 0x58; also holds n_log2_r 0x48 / prod_a 0x50, which the code never forms: build scan), region 15 = 0xA00E0060..7F
     READ-ONLY (cons_r 0x78; ctl 0x60 / cons_a 0x68 cannot be written by the R5 at all). Nothing else of the PL is mapped. */
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_PL));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(R5S2_RINGR_BASE + 0x40u));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (3u << 8) | (2u << 3))); /* XN, AP RW, TEX 010 device (as r5_mpu) */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((5u - 1u) << 1) | 1u));               /* 32 B, enabled */
  __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(REG_PL + 1u));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(R5S2_RINGR_BASE + 0x60u));
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"((1u << 12) | (6u << 8) | (2u << 3))); /* XN, AP read-only, TEX 010 device */
  __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((5u - 1u) << 1) | 1u));
  __asm__ volatile("dsb\n isb" ::: "memory");
  r5_log("ue_r5_s2: ue_ringr registers: Device regions %u (+0x40, RW) and %u (+0x60, RO), 32 B each\n", REG_PL, REG_PL + 1u);
#ifdef R5S10C_A4
  a4_setup((uint8_t *)pa); /* before the main loop's first ring-R frame */
#endif
  g_have_shm = 1;
  r5_gic_init();
  if (r5_gic_attach(IRQ_ID_SLOT, 1, 0xA0, slot_isr, 0) == 0) {
    g_armed = 1;
    r5_irq_enable();
    r5_log("ue_r5_s2: GIC armed (ID %u only, edge); page magic R5S0 at %08x, S1 extension R5S1 at +0x20000, S2 at +0x%x; waiting for the agent's RINGR / RINGS + mode and the glue's window\n", IRQ_ID_SLOT,
           pa + R5S_PAGE_OFF, R5S2_OFF);
  }
  status_line(g_armed ? "RUN" : "NOARM", 0);
  uint32_t cnt = 0;
  for (uint32_t it = 1;; it++) {
    int n;
    if ((it & 7u) == 0) {
      r5s2_step(&Z);
      r5s4_dmir_hb(now_fn()); /* the mirror's heartbeat (the glue's 5-ms freshness rule) */
#ifdef R5S10C_A4
      a4_eval(0, 0);
#endif
    }
    if ((it & 31u) == 0) {
      n = r5s_poll(&S, 16);
      r5s1_poll(&X);
    } else
      n = r5s_poll_ring(&S, 16);
    if (!n && g_ocm_ok && !Z.pr_win) /* ONE bounded UL-2 shadow step, only when ring R had nothing (DL frames first); never inside the agent's probe window */
      (void)r5s6_idle();
    if (!n && !r5s2_probe_idle(&Z, 100u)) { /* idle: ~1 us between descriptor reads (DDR load ~1 M reads / s); during the agent's probe windows that idle
         microsecond reads its ping instead */
      const uint32_t c0 = r5_cycles();
      while ((uint32_t)(r5_cycles() - c0) < CYC_PER_US)
        ;
    }
    if ((it & 0x3FFFu) == 0) {
      cnt++;
      r5s2_export(&Z);
      status_line(S.pg->ack == R5S_ACK_STOPPED ? "STOPPED" : g_armed ? "RUN" : "NOARM", cnt);
    }
  }
}
