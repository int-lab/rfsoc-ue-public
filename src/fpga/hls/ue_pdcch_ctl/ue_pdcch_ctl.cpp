// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdcch_ctl.cpp: PDCCH: runs a slot's search spaces and candidates and writes the DCI records.
// ue_pdcch_ctl: the per-slot PDCCH job runner: search spaces, occasions, candidates, OAI's skip rules, DCI records.
// OAI reference: nr_pdcch_generate_llr, nr_dci_decoding_procedure, nr_pdcch_dci_indication
// (NR_UE_TRANSPORT/dci_nr.c:389-600). Job layout: sw/ue_pdcch_job.h.
//
// In plain words. One start = one slot's job. For every search space of the job (OAI's order: search space, occasion):
//   - rejected by the compiler (coreset.rb_offset != 0, gapped bitmap, ...): counted, nothing decoded;
//   - unless the job says "same LLRs as the previous search space": for each symbol of the occasion one read command
//     (symbol, first RB, n_rb) to the CORESET buffer, one command to ue_pdcch_est, one LOAD to ue_pdcch_cand;
//   - for each candidate, for each DCI size (OAI's loop):
//       skip the size if a DCI with this RNTI and this size was already found in the slot (not for SI-RNTI);
//       else one decode: DEC to ue_pdcch_cand, a request to ue_polar_ctl, wait for the result;
//       found if crc ^ rxcrc == RNTI: a DCI record goes out and the candidate's other size is not tried.
//   At most 10 DCIs per slot (OAI's list; OAI would stop with an assertion at the 11th: the fabric stops decoding
//   and sets "list full") and at most 64 decodes per slot (the rest is counted as overflow).
//   Records are 32-bit words: a DCI record of 16 words per DCI (in OAI's order), then one slot record of 8 words.
// Sequential block (ap_ctrl_hs), one job per start.
//   DCI record : r0 0xD0 [31:24] | ss [3:0] | occasion [7:4] | decode number [15:8] | DCI number [19:16]
//                r1 = job H1 (nss, slot, sfn); r2 rnti [15:0] | n_CCE [23:16] | L [28:24] r3 format [2:0] | ss_type
//                [5:3] | coreset_type [9:6] | payloadSize [16:10]; r4 cset_start r5, r6 payload (bits 31:0, 63:32);
//                r7 crc ^ rxcrc; r8 job id; format in ue_u6_cbuf.h, read after the symbol's est_sts, so the job knows
//                which of its CORESET reads were zeros
//   F-c  slot record flag bit 3 "reader miss" when any read of the job was zero-filled (bank gone, time-out, symbol > 2);
//        marked [23:16] | symbol > 2 [31:24] (each saturates at 255).
//   F-b the first read whose status says "late" (the bank holds a newer slot: the CORESET is gone; NOT "the slot has
//        started") ends the job's work: no further read, no decode; the rest of the job's words are read and dropped;
//        the slot record has flags bit 3 + bit 4 "rejected late" (0 DCIs when the job was late at intake: its first
//        read is the one that finds the bank gone; a long job whose bank is overwritten mid-job keeps the DCIs it
//        found before - the host discards any flagged group). A late burst after a host stall then costs one short
//        read per job (not 64 decodes of zeros). Flag bit 5 "reader status out of step": a status
//        word that is not for this read (marker, symbol or slot index differ); the read counts as zero-filled. Not
//        expected (one status per command, ue_pdcch_cbrd and the FIFO between them are on the same stage reset as
//        this core). The host treats any flag as "slot to OAI".
#include "../common/ue_u6_cbuf.h"   // the reader status word (CB_ST_*)

#ifndef __SYNTHESIS__
void (*upx_hook)(int what) = 0;   // C simulation: 1 = one symbol's commands are out, 2 = one decode's commands are out
static bool u6_ctl_compat = false;
#endif

void ue_pdcch_ctl(hls::stream<u6_w32> &job_in, hls::stream<u6_w32> &rd_cmd, hls::stream<u6_w32> &est_cmd,
                  hls::stream<u6_w32> &est_sts, hls::stream<u6_w32> &cand_cmd, hls::stream<u6_w32> &polar_req,
                  hls::stream<u6_res_t> &polar_res, hls::stream<u6_w32> &rec_out, hls::stream<u6_w32> &rd_sts) {
#pragma HLS INTERFACE axis port = job_in
#pragma HLS INTERFACE axis port = rd_cmd
#pragma HLS INTERFACE axis port = est_cmd
#pragma HLS INTERFACE axis port = est_sts
#pragma HLS INTERFACE axis port = cand_cmd
#pragma HLS INTERFACE axis port = polar_req
#pragma HLS INTERFACE axis port = polar_res
#pragma HLS INTERFACE axis port = rec_out
#pragma HLS INTERFACE axis port = rd_sts
    ap_uint<16> f_rnti[10];                 // DCIs found in this slot: RNTI and size
    ap_uint<7> f_len[10];
#pragma HLS ARRAY_PARTITION variable = f_rnti complete
#pragma HLS ARRAY_PARTITION variable = f_len complete
    u6_w32 candw[32];                       // the search space's candidates, two per word
    u6_w32 occw[14 * 4];                    // per occasion: start symbol, up to 3 DMRS c_init

    const u6_w32 h0 = job_in.read();        // magic (checked by the host)
    const u6_w32 h1 = job_in.read();
    const u6_w32 h2 = job_in.read();
    (void)job_in.read();
    const ap_uint<4> nss = h1(3, 0);
    ap_uint<4> ndci = 0;
    ap_uint<8> ndec = 0, nskip = 0, nbrk = 0, ncut = 0;
    ap_uint<4> nrej = 0;
    ap_uint<30> rejw = 0;
    ap_uint<24> l2w = 0;
    ap_uint<3> nl2 = 0;
    bool ovf = false, full = false;
    bool late = false, sbad = false;        // F-b (a read found its bank gone), status out of step
    ap_uint<8> nz = 0, nzl = 0, nzt = 0, nzs = 0;   // zero-filled reads: all, bank gone, time-out, symbol > 2
    // the job's slot index as ue_pdcch_cbrd computes it from the read command (frame [4:0] x 20 + slot, mod 640)
    const ap_uint<10> jix = ap_uint<10>((ap_uint<10>(h1(20, 16)) << 4) + (ap_uint<10>(h1(20, 16)) << 2) + h1(12, 8));

SS:
    for (int s = 0; s < 10; s++) {
        if (s >= nss) break;
        const u6_w32 s0 = job_in.read(), s1 = job_in.read(), s2 = job_in.read(), s3 = job_in.read(), s4 = job_in.read(),
                     s5 = job_in.read();
        const ap_uint<16> rnti = s0(15, 0);
        const ap_uint<7> ncand = s0(22, 16);
        const ap_uint<2> nopt = s0(25, 24);
        const bool is_si = s0[26];
        const ap_uint<4> rej = s0(30, 27);
        const bool share = s0[31];
        const ap_uint<9> n_rb = s1(8, 0), pil_rb = s1(17, 9);
        const ap_uint<2> dur = s1(19, 18);
        const ap_uint<3> Lb = s1(22, 20), R = s1(25, 23);
        const ap_uint<4> nocc = s1(29, 26);
        const ap_uint<10> nshift = s2(9, 0);
        const ap_uint<9> first_rb = s2(18, 10);
        const ap_uint<4> ctype = s2(22, 19);
        rejw(3 * s + 2, 3 * s) = rej(2, 0);
        if (rej != 0) nrej++;
        // occasions and candidates of this search space
    RDO:
        for (int i = 0; i < 14 * 4; i++) {
#pragma HLS PIPELINE II = 1
            if (i >= nocc * (dur + 1)) break;
            occw[i] = job_in.read();
        }
    RDC:
        for (int i = 0; i < 32; i++) {
#pragma HLS PIPELINE II = 1
            if (2 * i >= ncand) break;
            candw[i] = job_in.read();
        }
        ap_uint<6> oi = 0;
    OCC:
        for (int m = 0; m < 14; m++) {
            if (m >= nocc) break;
            const ap_uint<4> sym0 = occw[oi](3, 0);
            // ---- LLRs of the occasion (unless the previous search space's are the same)
        SYM:
            for (int d = 0; d < 3; d++) {
                if (d >= dur) break;
                const u6_w32 ci = occw[oi + 1 + d];
                if (!share && !late) {
                    u6_w32 rc = 0;
                    rc(3, 0) = ap_uint<4>(sym0 + d); rc(12, 4) = first_rb; rc(21, 13) = n_rb; rc(26, 22) = h1(12, 8);   // + slot
                    rc(31, 27) = h1(20, 16);
                    u6_w32 e0 = 0;
                    e0(8, 0) = n_rb; e0(24, 16) = pil_rb;
                    u6_w32 lc = 0;
                    lc(31, 28) = U6_CAND_LOAD; lc(13, 0) = ap_uint<14>(n_rb * 9); lc(17, 16) = ap_uint<2>(d);
                    // the status words exist only after ue_pdcch_est has all 3 command words and the REs (rd_cmd). Without a data
                    // dependence HLS reads est_sts before the last command words are out: a deadlock. So every command word goes out in CMDW, which counts them in a volatile; the status
                    // loop's trip count is read from it, so it starts only after CMDW.
                    volatile int nw_v = 0;
                CMDW:
                    for (int k = 0; k < 5; k++) {
#pragma HLS PIPELINE II = 1
                        if (k == 0) rd_cmd.write(rc);
                        else if (k < 4) est_cmd.write(k == 1 ? e0 : k == 2 ? ci : u6_w32(0));
                        else cand_cmd.write(lc);
                        nw_v = k + 1;
                    }
#ifndef __SYNTHESIS__
                    if (upx_hook) upx_hook(1);
#endif
                    const int nsts = nw_v - 2;                       // 3: avg (probe), log2_maxh
                    u6_w32 l2 = 0, rs = 0;
                STSR:
                    for (int k = 0; k < nsts; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 3 max = 3
                        if (k < 2) {
                            const u6_w32 x = est_sts.read();
                            if (k == 1) l2 = x;
                        } else {
#ifndef __SYNTHESIS__
                            if (u6_ctl_compat) { rs = 0; rs(31, 24) = CB_ST_MAGIC; rs(21, 12) = jix; rs(11, 8) = rc(3, 0); } else
#endif
                            rs = rd_sts.read();                      // ue_pdcch_cbrd's status of this read
                        }
                    }
                    if (nl2 < 4) { l2w(6 * nl2 + 5, 6 * nl2) = l2(5, 0); nl2++; }
                    // F-c / F-b from the status (the read's own symbol and slot index, else "out of step")
                    const bool own = ap_uint<8>(rs(31, 24)) == CB_ST_MAGIC && ap_uint<4>(rs(11, 8)) == ap_uint<4>(rc(3, 0)) && ap_uint<10>(rs(21, 12)) == jix;
                    const bool zf = !own || rs[0];
                    if (!own) sbad = true;
                    if (zf && nz != 255) nz++;
                    if (own && rs[1] && nzl != 255) nzl++;
                    if (own && rs[2] && nzt != 255) nzt++;
                    if (own && rs[3] && nzs != 255) nzs++;
                    if (own && rs[1]) late = true;
                }
            }
            oi += dur + 1;
            // ---- candidates (nr_dci_decoding_procedure)
        CAND:
            for (int j = 0; j < 64; j++) {
                if (j >= ncand || late) break;
                const u6_w32 cw2 = candw[j >> 1];
                const ap_uint<16> cw = (j & 1) ? cw2(31, 16) : cw2(15, 0);
                const ap_uint<3> alc = cw(2, 0);
                const ap_uint<8> cce = cw(10, 3);
                bool hit = false;
            OPT:
                for (int k = 0; k < 2; k++) {
                    if (k >= nopt) break;
                    const ap_uint<7> len = k ? s4(22, 16) : s4(6, 0);
                    if (hit) {                                       // OAI's break after a hit
                        nbrk++;
                        continue;
                    }
                    bool seen = false;
                    for (int i = 0; i < 10; i++) {
#pragma HLS UNROLL
                        if (i < ndci && f_rnti[i] == rnti && f_len[i] == len) seen = true;
                    }
                    if (seen && !is_si) {
                        nskip++;
                        continue;
                    }
                    if (ndci == 10) { full = true; ncut++; continue; }
                    if (ndec == 64) { ovf = true; ncut++; continue; }
                    u6_w32 d0 = 0, d1 = 0;
                    d0(31, 28) = U6_CAND_DEC; d0(2, 0) = alc; d0(15, 8) = cce; d0(22, 16) = len;
                    d1(8, 0) = n_rb; d1(11, 10) = dur; d1(14, 12) = Lb; d1(18, 16) = R; d1(28, 19) = nshift;
                    // the same ordering rule for the polar round trip
                    const u6_w32 pq = u6_polar_req(len, alc);
                    volatile int nd_v = 0;
                DECW:
                    for (int k = 0; k < 5; k++) {
#pragma HLS PIPELINE II = 1
                        if (k < 4) cand_cmd.write(k == 0 ? d0 : k == 1 ? d1 : k == 2 ? s3 : u6_w32(0));
                        else polar_req.write(pq);
                        nd_v = k + 1;
                    }
#ifndef __SYNTHESIS__
                    if (upx_hook) upx_hook(2);
#endif
                    const int nres = nd_v - 4;                       // 1
                    u6_res_t res = 0;
                RESR:
                    for (int k = 0; k < nres; k++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 1 max = 1
                        res = polar_res.read();
                    }
                    const ap_uint<24> syn = res(87, 64);
                    const bool found = syn == ap_uint<24>(rnti);
                    if (found) {
                        u6_w32 r[16];
#pragma HLS ARRAY_PARTITION variable = r complete
                        for (int i = 0; i < 16; i++) {
#pragma HLS UNROLL
                            r[i] = 0;
                        }
                        r[0](31, 24) = 0xD0; r[0](3, 0) = ap_uint<4>(s); r[0](7, 4) = ap_uint<4>(m); r[0](15, 8) = ndec; r[0](19, 16) = ndci;
                        r[1] = h1;
                        r[2](15, 0) = rnti; r[2](23, 16) = cce; r[2](28, 24) = ap_uint<5>(ap_uint<5>(1) << alc);
                        r[3](2, 0) = k ? s4(26, 24) : s4(10, 8); r[3](5, 3) = k ? s4(29, 27) : s4(13, 11); r[3](9, 6) = ctype; r[3](16, 10) = len;
                        r[4] = s5(15, 0);
                        r[5] = res(31, 0); r[6] = res(63, 32);
                        r[7] = syn;
                        r[8] = h2;
                    REC:
                        for (int i = 0; i < 16; i++) {
#pragma HLS PIPELINE II = 1
                            rec_out.write(r[i]);
                        }
                        f_rnti[ndci] = rnti; f_len[ndci] = len;
                        ndci++;
                        hit = true;
                    }
                    ndec++;
                }
            }
        }
    }
    u6_w32 q[8];
#pragma HLS ARRAY_PARTITION variable = q complete
    for (int i = 0; i < 8; i++) {
#pragma HLS UNROLL
        q[i] = 0;
    }
    q[0](31, 24) = 0x51; q[0](3, 0) = ndci; q[0][8] = nrej != 0; q[0][9] = ovf; q[0][10] = full;
    q[0][11] = nz != 0; q[0][12] = late && nz != 0; q[0][13] = sbad;
    q[1] = h1;
    q[2](7, 0) = ndec; q[2](15, 8) = nskip; q[2](23, 16) = nbrk; q[2](27, 24) = nrej;
    q[3] = l2w;
    q[4] = h2;
    q[5] = rejw;
    q[6] = ncut;
    q[7](7, 0) = nz; q[7](15, 8) = nzl; q[7](23, 16) = nzt; q[7](31, 24) = nzs;
SREC:
    for (int i = 0; i < 8; i++) {
#pragma HLS PIPELINE II = 1
        rec_out.write(q[i]);
    }
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: Vitis co-simulation of the top)
void ue_pdcch_ctl(hls::stream<u6_w32> &job_in, hls::stream<u6_w32> &rd_cmd, hls::stream<u6_w32> &est_cmd,
                  hls::stream<u6_w32> &est_sts, hls::stream<u6_w32> &cand_cmd, hls::stream<u6_w32> &polar_req,
                  hls::stream<u6_res_t> &polar_res, hls::stream<u6_w32> &rec_out) {
    static hls::stream<u6_w32> none("ctl_compat_sts");
    u6_ctl_compat = true;
    ue_pdcch_ctl(job_in, rd_cmd, est_cmd, est_sts, cand_cmd, polar_req, polar_res, rec_out, none);
    u6_ctl_compat = false;
}
#endif
