/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_jobb.c: PDSCH parameters -> the fabric's job words.
 */
/* The packing below mirrors ue_fab_pdsch_rects (ue_fab_jobs.c:76-104) line by line.
 * Compiler: r5c_jobc_r5 (default; = u5_jobc_g20's output at ~1/10 of its R5 cost) or, -DR5C_JOBC_G20, u5_jobc_g20 itself. */
#include <string.h>
#include "u5_jobc_g20.h"
#include "r5c_jobc_r5.h"
#include "r5c_jobb.h"
#include "r5o_log.h"

static void put64(r5c_job_out_t *o, int k, uint64_t w)
{
  o->w[2 * k] = (uint32_t)w;
  o->w[2 * k + 1] = (uint32_t)(w >> 32);
}

int r5c_pdsch_build(const r5c_pdsch_req_t *rq, r5c_job_out_t *o)
{
  memset(o, 0, sizeof *o);
  o->abs_slot = rq->abs_slot;
  o->handle = rq->handle;
  /* ue_fab_pdsch_rects: job_init, then the cell / n_rect checks (the words stay empty) */
  if (!rq->cell_valid) return o->verdict = R5C_V_NO_CELL;
  if (rq->n_rect > 16) return o->verdict = R5C_V_BAD_INPUT;
  static fapi_nr_dl_config_dlsch_pdu_rel15_t p; /* static: ~250 B, off the R5's small stacks; one builder (one thread) */
  memset(&p, 0, sizeof p);
  p.BWPSize = rq->BWPSize;
  p.BWPStart = rq->BWPStart;
  p.resource_alloc = rq->resource_alloc;
  memcpy(p.rb_bitmap, rq->rb_bitmap, sizeof p.rb_bitmap);
  p.number_rbs = rq->number_rbs;
  p.start_rb = rq->start_rb;
  p.number_symbols = rq->number_symbols;
  p.start_symbol = rq->start_symbol;
  p.refPoint = rq->refPoint;
  p.dlDmrsSymbPos = rq->dlDmrsSymbPos;
  p.rate_matching_ind = rq->rate_matching_ind;
  p.zp_csi_rs_trigger = rq->zp_csi_rs_trigger;
  p.cw_info[0].qamModOrder = rq->qamModOrder;
  p.cw_info[0].Nl = rq->Nl;
  p.cw_info[0].rv = rq->rv;
  p.cw_info[0].ldpcBaseGraph = rq->ldpcBaseGraph;
  p.cw_info[0].TBS = rq->TBS;
  p.harq_process_nbr = rq->harq_process_nbr;
  p.vrb_to_prb_mapping = (vrb_to_prb_mapping_t)rq->vrb_to_prb_mapping;
  p.n_dmrs_cdm_groups = rq->n_dmrs_cdm_groups;
  p.dmrs_ports = rq->dmrs_ports;
  p.tbslbrm = rq->tbslbrm;
  p.nscid = rq->nscid;
  p.dlDmrsScramblingId = rq->dlDmrsScramblingId;
  p.dlDataScramblingId = rq->dlDataScramblingId;
  p.pduBitmap = rq->pduBitmap;
  static u5_jobc_in_t in;
  memset(&in, 0, sizeof in);
  in.frame = rq->frame;
  in.slot = rq->slot;
  in.fft = rq->fft2048 ? 2048 : 4096;
  in.ctx = rq->ctx;
  in.ndi = rq->ndi;
  in.rnti = rq->rnti;
  in.handle = rq->handle;
  in.n_rect = rq->n_rect;
  for (int i = 0; i < rq->n_rect; i++) {
    in.rect[i].sym = rq->rect[i].sym;
    in.rect[i].rb0 = rq->rect[i].rb0;
    in.rect[i].rb1 = rq->rect[i].rb1;
    in.rect[i].pat = rq->rect[i].pat;
    in.rect[i].par = rq->rect[i].par;
  }
  static u5_jobc_out_t jo;
#ifdef R5C_JOBC_G20
  u5_jobc_g20(&p, &in, &jo);   /* the glue's compiler, unchanged */
#else
  r5c_jobc_r5(&p, &in, &jo);   /* the same output, R5-cheap (r5c_jobc_r5.h) */
#endif
  for (int k = 0; k < 10; k++) {
    uint64_t w = 0;
    for (int b = 0; b < 8; b++) w |= (uint64_t)jo.desc[8 * k + b] << (8 * b);
    put64(o, k, w);
  }
  for (int k = 0; k < 4; k++) put64(o, 10 + k, jo.w[k]);
  o->tbs = jo.TBS;
  return o->verdict = jo.rej;
}

/* OAI's crc24b is referenced by nr_segmentation's buffer path, never taken by the job compiler (NULL buffers) */
uint32_t crc24b(uint8_t *inPtr, int32_t bitlen)
{
  (void)inPtr; (void)bitlen;
  r5o_assert(-1);
  return 0;
}
