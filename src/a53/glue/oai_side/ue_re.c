/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_re.c: Resource elements from / to the fabric instead of OAI's software FFT / IFFT: implementation.
 */
/* ue_re.c -- the glue between OAI's UE and the RE API of the radio plugin librfsoc_ue.so 1.1. See
 * ue_re.h. Gate:
 *  environment UE_RE=1. Without it nothing is looked up and every hook returns 0 at once. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "PHY/defs_nr_UE.h"
#include "executables/nr-uesoftmodem.h"
#include "common/utils/LOG/log.h"
#include "executables/ue_re.h"

static int (*p_mode)(void);
static void (*p_tables)(int, int, int, int, int, const int16_t *, const int16_t *, const int16_t *);
static void (*p_sync)(int, int);
static void (*p_slip)(int, int);
static void (*p_cfo)(double, double, double, int, double);
static void (*p_hint)(int, int, int, int);
static int (*p_get)(int, int, int, int16_t *, int);
static void (*p_park)(int, int, const int16_t *, int, const uint8_t *);
static void (*p_note)(int64_t, int, int, int, int, int);
static int g_state; /* 0 not looked up, 1 active, -1 off */
static __thread int t_frame = -1;
static __thread int t_park_frame = -1, t_park_slot = -1;
static __thread int16_t t_re[2 * 3300];
static __thread int t_re_ok;

/* shadow compare fabric vs OAI's own FFT, [0, N_RE) only */
#define CMP_BINS 16 /* 5-dB bins from -75 dB */
static _Atomic uint64_t c_cmp, c_cmp_low, c_cmp_bad, c_fallback, c_zero, c_ovf, c_used, h_cmp[CMP_BINS];
static double s_cmp_num, s_cmp_den, s_cmp_worst = -200, s_cmp_n, s_fit_num, s_fit_den, s_fit_worst = -200;
static pthread_mutex_t cmp_mtx = PTHREAD_MUTEX_INITIALIZER;
static _Atomic uint64_t c_last_log;
static double g_fo_rx; /* the RX compensation frequency of the current slot (diagnostic) */

static void ue_re_lookup(void)
{
  const char *e = getenv("UE_RE");
  if (!e || atoi(e) != 1) {
    g_state = -1;
    return;
  }
  p_mode = dlsym(RTLD_DEFAULT, "re_mode");
  p_tables = dlsym(RTLD_DEFAULT, "re_tables");
  p_sync = dlsym(RTLD_DEFAULT, "re_sync_state");
  p_slip = dlsym(RTLD_DEFAULT, "re_slip");
  p_cfo = dlsym(RTLD_DEFAULT, "re_cfo");
  p_hint = dlsym(RTLD_DEFAULT, "re_slot_hint");
  p_get = dlsym(RTLD_DEFAULT, "re_get");
  p_park = dlsym(RTLD_DEFAULT, "re_tx_park");
  p_note = dlsym(RTLD_DEFAULT, "re_tx_note");
  if (!p_mode || !p_tables || !p_sync || !p_slip || !p_cfo || !p_hint || !p_get || !p_park || !p_note) {
    LOG_E(PHY, "UE_RE=1 but the radio plugin has no RE API (librfsoc_ue.so 1.1 needed): RE path off\n");
    g_state = -1;
    return;
  }
  g_state = 1;
  LOG_A(PHY, "UE_RE=1: RE API of the radio plugin found (plugin re_mode decides what is used)\n");
}

int ue_re_mode(void)
{
  if (g_state <= 0) {
    if (g_state < 0)
      return 0;
    ue_re_lookup();
    if (g_state < 0)
      return 0;
  }
  return p_mode();
}

void ue_re_set_frame(int frame)
{
  t_frame = frame;
}

static void cmp_log(void)
{
  pthread_mutex_lock(&cmp_mtx);
  char hs[256];
  int n = 0;
  for (int i = 0; i < CMP_BINS; i++)
    n += snprintf(hs + n, sizeof hs - n, "%s%lu", i ? "," : "", (unsigned long)atomic_load(&h_cmp[i]));
  LOG_A(PHY,
        "UE_RE shadow: %lu symbols compared, EVM fabric vs OAI mean %.1f dB, worst %.1f dB, worse than -35 dB: %lu, "
        "difference rms %.2f LSB at RE rms %.0f LSB (per I / Q); with one complex scale per symbol fitted: mean %.1f dB, "
        "worst %.1f dB; low-level symbols skipped %lu; hist(5 dB from -75)=[%s]; used %lu fallback %lu zero-filled %lu fft_ovf_dl %lu\n",
        (unsigned long)atomic_load(&c_cmp), s_cmp_den > 0 ? 10 * log10(s_cmp_num / s_cmp_den) : 0.0, s_cmp_worst,
        (unsigned long)atomic_load(&c_cmp_bad), s_cmp_n > 0 ? sqrt(s_cmp_num / s_cmp_n) : 0.0,
        s_cmp_n > 0 ? sqrt(s_cmp_den / s_cmp_n) : 0.0, s_fit_den > 0 ? 10 * log10(s_fit_num / s_fit_den + 1e-12) : 0.0,
        s_fit_worst, (unsigned long)atomic_load(&c_cmp_low), hs,
        (unsigned long)atomic_load(&c_used), (unsigned long)atomic_load(&c_fallback), (unsigned long)atomic_load(&c_zero),
        (unsigned long)atomic_load(&c_ovf));
  pthread_mutex_unlock(&cmp_mtx);
}

static __thread uint64_t t_zero_n;
uint64_t ue_re_zero_count(void)
{
  return t_zero_n;
}
int ue_re_fep(int mode, int slot, int symbol, int n_re, void *rxdataF_sym)
{
  if (!(mode & 5) || n_re > 3300)
    return 0;
  t_re_ok = p_get(t_frame, slot, symbol, t_re, n_re);
  if (t_re_ok == 2)
    atomic_fetch_add(&c_ovf, 1);
  if (mode & 2)
    return 0; /* shadow: OAI's FFT runs too, ue_re_fep_post compares and (use mode) overwrites */
  if (t_re_ok) {
    memcpy(rxdataF_sym, t_re, 4u * n_re);
    atomic_fetch_add(&c_used, 1);
    return 1;
  }
  if (mode & 4) { /* RE only: no software FFT on stale samples */
    memset(rxdataF_sym, 0, 4u * n_re);
    atomic_fetch_add(&c_zero, 1);
    t_zero_n++;
    return 1;
  }
  atomic_fetch_add(&c_fallback, 1);
  return 0;
}

void ue_re_fep_post(int mode, int slot, int symbol, int n_re, void *rxdataF_sym)
{
  if (!(mode & 2) || n_re > 3300)
    return;
  if (!(mode & 5)) /* shadow-observe: the fabric REs were not fetched yet */
    t_re_ok = p_get(t_frame, slot, symbol, t_re, n_re);
  if (!t_re_ok) {
    atomic_fetch_add(&c_fallback, 1);
    return;
  }
  const int16_t *o = rxdataF_sym;
  double num = 0, den = 0, cr = 0, ci = 0, pa = 0;
  for (int i = 0; i < n_re; i++) {
    const double ar = t_re[2 * i], ai = t_re[2 * i + 1], br = o[2 * i], bi = o[2 * i + 1];
    num += (ar - br) * (ar - br) + (ai - bi) * (ai - bi);
    den += br * br + bi * bi;
    pa += ar * ar + ai * ai;
    cr += ar * br + ai * bi; /* sum a conj(b) */
    ci += ai * br - ar * bi;
  }
  /* one complex scale per symbol fitted (EVM_fit): |a - c b|^2 = |a|^2 - |sum a conj(b)|^2 / |b|^2. With --cont-fo-comp
    the two paths differ by a constant phase per symbol by design. */
  const double fit_num = den > 0 ? pa - (cr * cr + ci * ci) / den : 0, fit_den = den > 0 ? (cr * cr + ci * ci) / den : 0;
  if (den < 2.0 * n_re * 400.0) /* rms below 20 LSB per component: quantisation noise only */
    atomic_fetch_add(&c_cmp_low, 1);
  else {
    double db = 10 * log10(num / den + 1e-12);
    int b = (int)floor((db + 75) / 5);
    b = b < 0 ? 0 : b >= CMP_BINS ? CMP_BINS - 1 : b;
    atomic_fetch_add(&h_cmp[b], 1);
    pthread_mutex_lock(&cmp_mtx);
    s_cmp_num += num;
    s_cmp_den += den;
    s_cmp_n += 2.0 * n_re;
    s_fit_num += fit_num > 0 ? fit_num : 0;
    s_fit_den += fit_den;
    const double fdb = 10 * log10((fit_num > 0 ? fit_num : 0) / (fit_den + 1e-12) + 1e-12);
    if (fdb > s_fit_worst)
      s_fit_worst = fdb;
    if (db > s_cmp_worst)
      s_cmp_worst = db;
    pthread_mutex_unlock(&cmp_mtx);
    if (db > -35) {
      uint64_t nb = atomic_fetch_add(&c_cmp_bad, 1);
      if (nb < 10)
        LOG_W(PHY, "UE_RE shadow: frame %d slot %d symbol %d EVM %.1f dB (fabric vs OAI)\n", t_frame, slot, symbol, db);
    }
    /* diagnostic for the NCO sign (UE_RE_PHASE=1): the fitted phase of fabric vs OAI must not change from symbol
       to symbol inside a slot when both derotate in the same direction */
    static int ph_log = -1;
    if (ph_log < 0)
      ph_log = getenv("UE_RE_PHASE") ? 1 : 0;
    if (ph_log && g_fo_rx != 0 && (t_frame & 31) == 5)
      LOG_A(PHY, "UE_RE phase: %d.%d sym %d fo %.1f Hz fit phase %.2f deg evm_fit %.1f dB\n", t_frame, slot, symbol, g_fo_rx,
            atan2(ci, cr) * 180 / M_PI, fdb);
    uint64_t n = atomic_fetch_add(&c_cmp, 1) + 1;
    if (n - atomic_load(&c_last_log) >= 5000) {
      atomic_store(&c_last_log, n);
      cmp_log();
    }
  }
  if (mode & 1) {
    memcpy(rxdataF_sym, t_re, 4u * n_re);
    atomic_fetch_add(&c_used, 1);
  }
}

void ue_re_sync(void *ue, int synced, int frame)
{
  if (!ue_re_mode())
    return;
  PHY_VARS_NR_UE *UE = ue;
  if (synced) {
    const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
    p_tables(fp->N_RB_DL, fp->ofdm_symbol_size, fp->nb_prefix_samples0, fp->nb_prefix_samples,
             fp->nb_prefix_samples / fp->ofdm_offset_divisor, (const int16_t *)fp->symbol_rotation[link_type_dl],
             (const int16_t *)fp->symbol_rotation[link_type_ul], (const int16_t *)fp->timeshift_symbol_rotation);
  } else if (atomic_load(&c_cmp))
    cmp_log();
  p_sync(synced, frame);
}

void ue_re_slot(void *ue, int frame, int slot, int first_sym_samp, int slot_off)
{
  if (!ue_re_mode())
    return;
  PHY_VARS_NR_UE *UE = ue;
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  p_cfo(UE->freq_offset, UE->dl_Doppler_shift, UE->ul_Doppler_shift, get_nrUE_params()->cont_fo_comp,
        (double)fp->ul_CarrierFreq / (double)fp->dl_CarrierFreq);
  g_fo_rx = get_nrUE_params()->cont_fo_comp ? UE->dl_Doppler_shift + UE->freq_offset : 0;
  p_hint(frame, slot, first_sym_samp, slot_off);
  t_frame = frame;
}

void ue_re_shift(int shift, int target_frame)
{
  if (ue_re_mode())
    p_slip(shift, target_frame);
}

int ue_re_tx_park(int frame, int slot, const void *txdataF, int stride, const bool *used)
{
  if (!(ue_re_mode() & 8))
    return 0;
  uint8_t u[14];
  for (int i = 0; i < 14; i++)
    u[i] = used[i];
  p_park(frame, slot, txdataF, stride, u);
  t_park_frame = frame;
  t_park_slot = slot;
  return 1;
}

int ue_re_tx_parked(int frame, int slot)
{
  return g_state == 1 && t_park_frame == frame && t_park_slot == slot;
}

void ue_re_tx_note(int64_t ts_rel, int n, int kind, int frame, int slot, int off)
{
  if (g_state == 1)
    p_note(ts_rel, n, kind, frame, slot, off);
}
