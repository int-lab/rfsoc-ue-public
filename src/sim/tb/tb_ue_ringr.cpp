// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_ringr.cpp: Test of ue_ringr with the software side of the ring and the packet parser ue_rxp.
// The software reference writer (sw/ring_sw.c ring_tx_send, header template) fills rings A and R in DDR; the core
// reads them
// Checks: every frame the core emits = the C model's (model/ring_model.c) and = the bytes the writer sent (ring, seq);
// beat format (TKEEP all ones but on the last beat, contiguous there, TLAST only there); ring R before ring A whenever
// both have a frame; nothing emitted while out_afull; counters / cons / drop16 = model; ue_rxp counts the frames as
// jobs / REG_WRITEs / keep-alives with 0 rx_bad_len for good frames; refused frames (descriptor length 79 / 8 177 /
// != IPv4 length + 14) never reach ue_rxp; seq gaps counted.
//   tb_ringr [n_steps] [seed]
#include "ue_ring.h"
#include "ring_model.h"
#include "ring_sw.h"
#include "tb_common.h"

typedef ap_axiu<128, 1, 0, 0> j128_t;   // = u9_j128_t
void ue_rxp(hls::stream<rpkt128_t> &in, ap_uint<48> board_mac, ap_uint<32> board_ip, ap_uint<16> board_port,
            ap_uint<11> re_half, ap_uint<1> test_mode, ap_uint<130> &pw, ap_uint<130> &rw, ap_uint<137> &rg,
            ap_uint<81> &arp, ap_uint<16> &bad16, ap_uint<32> &rx_re_ul, ap_uint<32> &rx_reg,
            ap_uint<32> &rx_frames, ap_uint<32> &rx_tx_iq, ap_uint<32> &rx_bad_len, ap_uint<32> &rx_keepalive,
            ap_uint<32> &rx_arp, ap_uint<32> &rx_other, ap_uint<32> &cycles,
            hls::stream<j128_t> &job, ap_uint<1> job_afull, ap_uint<32> &rx_job, ap_uint<32> &rx_job_drop,
            ap_uint<32> &jdrop);

static const uint64_t MEMB = 4u << 20;
static const uint64_t BASE_A = 0x100000, BASE_R = 0x200000, DESC_A = 0x0F0000, DESC_R = 0x0F8000;
static const unsigned NL_A = 5, NL_R = 3;
static const uint16_t BPORT = 50131, HPORT = 50130;
static ap_uint<128> *H;
static uint8_t *MH;
static long fails = 0;
#define FAIL(...) do { fails++; if (fails < 25) { printf("FAIL "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void b2h(uint64_t a, unsigned n)
{
    for (uint64_t w = a / 16; w < (a + n + 15) / 16; w++) {
        ap_uint<128> v = 0;
        for (int k = 0; k < 16; k++) v(8 * k + 7, 8 * k) = MH[w * 16 + k];
        H[w] = v;
    }
}

static uint32_t v_prod_a, v_prod_r, v_cons_a, v_cons_r;
static uint8_t *last_slot = NULL; static unsigned last_len = 0;
static void h_inval(const void *, size_t) {}
static void h_clean(const void *p, size_t n) { b2h((const uint8_t *)p - MH, n); }   // dc cvac = "now visible to the core"
static void h_bar(int) {}
static uint32_t h_rd(volatile const uint32_t *a) { return *a; }
static void h_wr(volatile uint32_t *a, uint32_t v) { *a = v; }

struct Sent { frame_t f; bool good; int kind; };   // kind 0 job, 1 REG_WRITE, 2 keep-alive
static std::vector<Sent> sentA, sentR;              // by seq... in send order per ring
static size_t gotA = 0, gotR = 0;

// a host -> board UQ1 message (UDP payload) of one of the classes the A53 / R5 send
static frame_t msg(int &kind)
{
    frame_t f;
    unsigned r = rnd() % 10;
    if (r < 2) { f = mk_uq1(0x12, 3, 28, rnd(), false, HPORT, BPORT); kind = 0; }                     // PDSCH_JOB 112 B
    else if (r < 4) { f = mk_uq1(0x14, 3, urange(4, 512), rnd(), false, HPORT, BPORT); kind = 0; }     // PDCCH_JOB
    else if (r < 5) { f = mk_uq1(0x16, urange(0, 3), 2 * urange(3, 1008), rnd(), false, HPORT, BPORT); kind = 0; } // UL_JOB
    else if (r < 6) { f = mk_uq1(0x18, 3, 4, rnd(), false, HPORT, BPORT); kind = 0; }                // MEAS_JOB
    else if (r < 7) { f = mk_uq1(0x1E, 3, urange(2, 2016), rnd(), false, HPORT, BPORT); kind = 0; }   // UL_STAGE (up to 8 144 B)
    else if (r < 9) {                                                                                 // REG_WRITE 112 B
        f = mk_uq1(0x05, 0, 8, rnd(), false, HPORT, BPORT);
        f[48] = f[49] = 0;                                  // nsamps 0, payload u32 wseq, u16 n = 1, u16 0, entry
        put32le(&f[80], rnd()); put16le(&f[84], 1); put16le(&f[86], 0); put16le(&f[88], 0x19);
        kind = 1;
    } else { f = mk_uq1(0x02, 0, 0, rnd(), false, HPORT, BPORT); kind = 2; }                         // keep-alive 80 B
    return frame_t(f.begin() + 42, f.end());               // the UDP payload (the writer adds the 42-byte header)
}

int main(int argc, char **argv)
{
    long nsteps = argc > 1 ? atol(argv[1]) : 6000;
    tb_rs = argc > 2 ? atoi(argv[2]) : 7;
    ring_hook_inval = h_inval; ring_hook_clean = h_clean; ring_hook_barrier = h_bar; ring_hook_mmio_rd = h_rd; ring_hook_mmio_wr = h_wr;
    H = new ap_uint<128>[MEMB / 16]; MH = (uint8_t *)calloc(MEMB, 1);
    for (uint64_t i = 0; i < MEMB / 16; i++) H[i] = 0;
    uint8_t hdr[42];
    ring_hdr_template(hdr, BMAC, HMAC, BIP, HIP, BPORT, HPORT);
    ring_tx_t ta, tr;
    ring_tx_init(&ta, MH + BASE_A, MH + DESC_A, 1u << NL_A, &v_prod_a, &v_cons_a, hdr);
    ring_tx_init(&tr, MH + BASE_R, MH + DESC_R, 1u << NL_R, &v_prod_r, &v_cons_r, hdr);
    ringr_model_t M; memset(&M, 0, sizeof M);
    M.base_a = BASE_A, M.base_r = BASE_R, M.desc_a = DESC_A, M.desc_r = DESC_R, M.n_log2_a = NL_A, M.n_log2_r = NL_R;
    ringr_csim_reset = true;
    hls::stream<rpkt128_t> OUT("out");
    hls::stream<j128_t> JOB("job");
    ap_uint<32> o_ca = 0, o_cr = 0, o_fa, o_fr, o_ba, o_br, o_ga, o_gr, o_st;
    ap_uint<16> o_d16;
    // ue_rxp
    ap_uint<48> bm = 0; for (int k = 0; k < 6; k++) bm = (bm << 8) | BMAC[k];
    ap_uint<130> pw, rw; ap_uint<137> rg; ap_uint<81> arp; ap_uint<16> bad16;
    ap_uint<32> x_re, x_reg = 0, x_fr = 0, x_tx, x_bad = 0, x_keep = 0, x_arp, x_oth = 0, x_cyc, x_job = 0, x_jdrop = 0, x_jd;
    long exp_job = 0, exp_reg = 0, exp_keep = 0, emitted = 0, refused = 0, afull_steps = 0, both_avail = 0;
    unsigned ctl = RING_CTL_EN_A | RING_CTL_EN_R;
    bool afull = false;
    for (long st = 0; st < nsteps; st++) {
        // ---- the producers: 0..3 frames per ring, sometimes a bad descriptor / IPv4 length / seq jump
        for (int q = 0; q < 2; q++) {
            ring_tx_t &t = q ? tr : ta;
            int nf = rnd() % (q ? 3 : 4);
            for (int i = 0; i < nf; i++) {
                int kind; frame_t u = msg(kind);
                unsigned fault = rnd() % 60;                  // 0 len 79, 1 len 8 177, 2 IPv4 length off, 3 seq jump
                if (fault == 3) t.seq++;
                if (ring_tx_send(&t, u.data(), u.size(), RING_TXC_JOB, st) != 0) break;   // full: the slot's job is lost
                uint32_t s = (t.p - 1) & (t.n - 1);
                uint8_t *f = t.slots + (size_t)s * RING_SLOT_B, *d = t.desc + (size_t)s * RING_DESC_B;
                bool good = true;
                if (fault == 0) { put16le(d, 79); good = false; }
                else if (fault == 1) { put16le(d, 8177); good = false; }
                else if (fault == 2) { f[17] ^= 0x04; good = false; }
                if (fault <= 2) { b2h(f - MH, 32); b2h(d - MH, 16); }
                frame_t whole(f, f + 42 + u.size());
                (q ? sentR : sentA).push_back({whole, good, kind});
            }
        }
        if (rnd() % 1000 == 0) ctl = (rnd() % 2) ? RING_CTL_EN_A : RING_CTL_EN_R;       // one ring paused for a while
        else if (rnd() % 200 == 0) ctl = RING_CTL_EN_A | RING_CTL_EN_R;
        // ---- the core: a few calls, out_afull toggling
        for (int c = 0; c < 6; c++) {
            if (rnd() % 10 == 0) afull = !afull;
            if (afull) afull_steps++;
            const uint32_t ca0 = o_ca, cr0 = o_cr;
            const bool av_r = (ctl & RING_CTL_EN_R) && v_prod_r != cr0, av_a = (ctl & RING_CTL_EN_A) && v_prod_a != ca0;
            if (av_r && av_a && !afull) both_avail++;
            ue_ringr(H, OUT, afull, 0, BASE_A, BASE_R, DESC_A, DESC_R, NL_A, NL_R, v_prod_a, v_prod_r, ctl, o_ca, o_cr, o_d16,
                     o_fa, o_fr, o_ba, o_br, o_ga, o_gr, o_st);
            v_cons_a = o_ca, v_cons_r = o_cr;
            const bool took = o_ca != ca0 || o_cr != cr0;
            if (afull && (took || !OUT.empty())) FAIL("step %ld: the core took / emitted a frame while out_afull", st);
            if (!took) { if (!OUT.empty()) FAIL("step %ld: output without a consumed frame", st); continue; }
            // the model: the same step
            M.ctl = ctl, M.prod_a = v_prod_a, M.prod_r = v_prod_r;
            static uint8_t mo[RING_SLOT_B]; unsigned mlen = 0; int mring = -1;
            int mr = ringr_model_step(&M, MH, mo, &mlen, &mring);
            const int cring = o_cr != cr0 ? 1 : 0;
            if (mr == 0 || mring != cring) FAIL("step %ld: core took ring %c, model %d ring %d", st, cring ? 'R' : 'A', mr, mring);
            // the core's beats
            std::vector<uint8_t> got; bool fmt = true; int nb = 0;
            std::vector<rpkt128_t> beats;
            while (!OUT.empty()) {
                rpkt128_t b = OUT.read(); beats.push_back(b); nb++;
                unsigned kb = 0; ap_uint<16> k = b.keep;
                while (kb < 16 && k[kb]) kb++;
                for (unsigned j = kb; j < 16; j++) if (k[j]) fmt = false;           // TKEEP contiguous from byte 0
                if (!b.last && kb != 16) fmt = false;
                for (unsigned j = 0; j < kb; j++) got.push_back((uint8_t)b.data(8 * j + 7, 8 * j));
                if (b.last && !OUT.empty()) fmt = false;
            }
            if (nb && !beats.back().last) fmt = false;
            if (!fmt) FAIL("step %ld: beat format (TKEEP / TLAST)", st);
            std::vector<Sent> &sv = cring ? sentR : sentA; size_t &gi = cring ? gotR : gotA;
            if (gi >= sv.size()) { FAIL("step %ld: ring %c frame never sent", st, cring ? 'R' : 'A'); continue; }
            const Sent &sx = sv[gi++];
            if (mr == 1) {
                emitted++;
                if (got.size() != mlen || memcmp(got.data(), mo, mlen)) FAIL("step %ld: core output != model output (%zu / %u B)", st, got.size(), mlen);
                if (!sx.good || got != sx.f) FAIL("step %ld: ring %c frame %zu != the bytes the writer sent", st, cring ? 'R' : 'A', gi - 1);
                if (sx.kind == 0) exp_job++; else if (sx.kind == 1) exp_reg++; else exp_keep++;
            } else {
                refused++;
                if (!got.empty()) FAIL("step %ld: a refused frame reached the output", st);
                if (sx.good) FAIL("step %ld: a good frame was refused", st);
            }
            // ue_rxp: one call per beat (it never back-pressures), then idle ticks
            for (auto &b : beats) {
                hls::stream<rpkt128_t> one; one.write(b);
                ue_rxp(one, bm, BIP, BPORT, 636, 0, pw, rw, rg, arp, bad16, x_re, x_reg, x_fr, x_tx, x_bad, x_keep, x_arp, x_oth,
                       x_cyc, JOB, 0, x_job, x_jdrop, x_jd);
                while (!JOB.empty()) JOB.read();
            }
            for (int k = 0; k < 4; k++) {
                hls::stream<rpkt128_t> none;
                ue_rxp(none, bm, BIP, BPORT, 636, 0, pw, rw, rg, arp, bad16, x_re, x_reg, x_fr, x_tx, x_bad, x_keep, x_arp, x_oth,
                       x_cyc, JOB, 0, x_job, x_jdrop, x_jd);
                while (!JOB.empty()) JOB.read();
            }
        }
        // ---- compare counters
        if (o_fa != M.frames_a || o_fr != M.frames_r || o_ba != M.bad_len_a || o_br != M.bad_len_r || o_ga != M.seq_gap_a ||
            o_gr != M.seq_gap_r || o_d16 != ringr_model_drop16(&M) || o_ca != M.cons_a || o_cr != M.cons_r)
            FAIL("step %ld: counters core fa %u fr %u ba %u br %u ga %u gr %u d16 %u / model %u %u %u %u %u %u %u", st,
                 (unsigned)o_fa, (unsigned)o_fr, (unsigned)o_ba, (unsigned)o_br, (unsigned)o_ga, (unsigned)o_gr, (unsigned)o_d16,
                 M.frames_a, M.frames_r, M.bad_len_a, M.bad_len_r, M.seq_gap_a, M.seq_gap_r, ringr_model_drop16(&M));
    }
    if ((uint64_t)x_job != (uint64_t)(exp_job + exp_reg)) FAIL("ue_rxp rx_job %u, expected %ld (jobs + REG_WRITEs)", (unsigned)x_job, exp_job + exp_reg);
    if ((uint64_t)x_reg != (uint64_t)exp_reg) FAIL("ue_rxp rx_reg %u, expected %ld", (unsigned)x_reg, exp_reg);
    if ((uint64_t)x_keep != (uint64_t)exp_keep) FAIL("ue_rxp rx_keepalive %u, expected %ld", (unsigned)x_keep, exp_keep);
    if (x_bad != 0 || x_oth != 0) FAIL("ue_rxp rx_bad_len %u rx_other %u (expected 0)", (unsigned)x_bad, (unsigned)x_oth);
    if (x_fr != (uint64_t)emitted) FAIL("ue_rxp rx_frames %u, emitted %ld", (unsigned)x_fr, emitted);
    printf("COUNTS steps %ld sent A %zu R %zu emitted %ld refused %ld (bad_len A %u R %u) seq_gap A %u R %u drop16 %u both-ready "
           "steps %ld afull calls %ld tx_full_job A %lu R %lu | ue_rxp frames %u jobs %u reg %u keepalive %u bad %u other %u\n",
           nsteps, sentA.size(), sentR.size(), emitted, refused, M.bad_len_a, M.bad_len_r, M.seq_gap_a, M.seq_gap_r,
           ringr_model_drop16(&M), both_avail, afull_steps, (unsigned long)ta.tx_full_job, (unsigned long)tr.tx_full_job,
           (unsigned)x_fr, (unsigned)x_job, (unsigned)x_reg, (unsigned)x_keep, (unsigned)x_bad, (unsigned)x_oth);
    printf("TB_RINGR %s (%ld failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
