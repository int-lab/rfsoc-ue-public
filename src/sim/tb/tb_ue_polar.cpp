// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_polar.cpp: Test of the polar decoder cores against results of OAI (data/polar_cases.bin).
// Two ways to run:
//   native (g++ -DU6_OAI_LIB, linked with work/libu6oai.so = OAI's libpolar.a): every case is decoded by OAI's real
//     polar_decoder_int16 / generic_polar_decoder in the same process. Arguments:
//       tb_polar <cases per (A, AL) pair> <seed> [--dump FILE] [--pairs all|std]
//     --dump FILE n writes the first n cases per pair with OAI's answers to FILE (for the Vitis C simulation, which
//       cannot link OAI). --sdiv d: an S case only every d-th round (default 1). --fast n: after the first n rounds
//       of a pair the C case takes only d~ from the probe copy (u^ is then not compared; payload and crc ^ rxcrc,
//       from the real polar_decoder_int16, always are). --out FILE: one result line per pair, written as it ends
//       (events and syndromes identical; rate of "upper 8 bits zero" and chi-square of the upper byte).
//   file (no U6_OAI_LIB; Vitis HLS csim): tb_polar FILE replays the dumped cases.
// Three checks per (A, AL):
//   P  parameters: N and the information set of ue_polar_ctl == OAI's nr_polar_params (native only; all A 12..64)
//   S  ue_polar_sc alone on arbitrary d~ (full int16 range, special values -32768 / 32767 / 0 / +-1, all-equal and
//      alternating patterns): u^ == OAI's tree on the same d~. This is where the five saturation rules are hit.
//   C the chain on E PDCCH-like LLRs in [-32, 31] (three scales + all -32, all 31, all 0, alternating): d~ by OAI's
//      own rate recovery, then ue_polar_ctl + ue_polar_sc: u^, payload and crc ^ rxcrc == OAI's. Last line: U6_POLAR
//      PASS / FAIL.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>
#include "ue_u6.h"

void ue_polar_sc(hls::stream<u6_w32> &cfg_in, hls::stream<u6_d8_t> &d_in, hls::stream<u6_w32> &u_out);
void ue_polar_ctl(hls::stream<u6_w32> &req_in, hls::stream<u6_w32> &cfg_out, hls::stream<u6_w32> &u_in, hls::stream<u6_res_t> &res_out);
extern long usc_cycles, upc_cycles;
extern ap_uint<512> upc_info;
extern int upc_n, upc_K;
extern void (*upc_sc_hook)();

#ifdef U6_OAI_LIB
extern "C" {
uint32_t u6_oai_decode(const int16_t *in, int A, int L, uint64_t out[2]);
int u6_oai_probe(const int16_t *input, int A, int L, int16_t *d_out, uint8_t *u_out);
int u6_oai_sc(const int16_t *d, int A, int L, uint8_t *u_out);
int u6_oai_dtilde(const int16_t *input, int A, int L, int16_t *d_out);
int u6_oai_params(int A, int L, int *K, int *E, uint8_t *info, uint16_t *rmp, uint16_t *ilp, int *flags);
}
#endif

struct rec_t {
    int32_t type, A, alc, N, E, cat;
    int16_t in[1728];      // S: d~ (N values); C: e (E values)
    int16_t dt[512];       // C: OAI's d~
    uint8_t info[512], u[512];
    uint64_t payload;
    uint32_t syn;
};

static hls::stream<u6_w32> s_req("req"), s_cfg("cfg"), s_u("u");
static hls::stream<u6_d8_t> s_d("d");
static hls::stream<u6_res_t> s_res("res");
static void sc_hook() { ue_polar_sc(s_cfg, s_d, s_u); }

static uint64_t rs = 88172645463325252ULL;
static inline uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 16); }
static int gaussish(int scale) {   // sum of 4 uniforms, about +-scale
    int s = 0;
    for (int i = 0; i < 4; i++) s += (int)(rnd() % (2 * scale + 1)) - scale;
    return s / 2;
}

static void push_d(const int16_t *d, int N) {
    for (int b = 0; b < N / 8; b++) {
        u6_d8_t v = 0;
        for (int j = 0; j < 8; j++) v(16 * j + 15, 16 * j) = ap_uint<16>((uint16_t)d[8 * b + j]);
        s_d.write(v);
    }
}
static long n_s, n_c, bad_s, bad_c, bad_p, n_p, fa, cyc_max[5], cyc_sum[5], cyc_n[5], ctl_max, ctl_miss_max;

// S: sc alone, info given
static bool run_s(const rec_t &r) {
    const int nb = r.N / 32, n = r.N == 512 ? 9 : r.N == 256 ? 8 : 7;
    s_cfg.write(n);
    for (int b = 0; b < nb; b++) {
        ap_uint<32> w = 0;
        for (int i = 0; i < 32; i++) w[i] = r.info[32 * b + i];
        s_cfg.write(w);
    }
    push_d(r.in, r.N);
    ue_polar_sc(s_cfg, s_d, s_u);
    bool ok = true;
    for (int b = 0; b < nb; b++) {
        ap_uint<32> w = s_u.read();
        for (int i = 0; i < 32; i++) if ((int)w[i] != r.u[32 * b + i]) ok = false;
    }
    if (usc_cycles > cyc_max[r.alc]) cyc_max[r.alc] = usc_cycles;
    cyc_sum[r.alc] += usc_cycles; cyc_n[r.alc]++;
    return ok;
}
// C: ctl + sc, d~ given
static bool run_c(const rec_t &r, bool chk_info) {
    s_req.write(u6_polar_req(r.A, r.alc));
    push_d(r.dt, r.N);
    upc_sc_hook = sc_hook;
    ue_polar_ctl(s_req, s_cfg, s_u, s_res);
    const u6_res_t res = s_res.read();
    bool ok = (uint64_t)res(63, 0) == r.payload && (uint32_t)res(87, 64) == r.syn;
    if (!ok && getenv("U6_DBG")) printf("DBG A %d alc %d payload %llx / %llx syn %x / %x n %d\n", r.A, r.alc, (unsigned long long)(uint64_t)res(63, 0), (unsigned long long)r.payload, (unsigned)res(87, 64), r.syn, upc_n);
    if (chk_info) {
        if (upc_n != (r.N == 512 ? 9 : r.N == 256 ? 8 : 7)) ok = false;
        for (int q = 0; q < r.N; q++) if ((int)upc_info[q] != r.info[q]) ok = false;
    }
    if (res[88]) { if (upc_cycles > ctl_miss_max) ctl_miss_max = upc_cycles; }
    else if (upc_cycles > ctl_max) ctl_max = upc_cycles;
    if (usc_cycles > cyc_max[r.alc]) cyc_max[r.alc] = usc_cycles;
    cyc_sum[r.alc] += usc_cycles; cyc_n[r.alc]++;
    if ((r.syn >> 16) == 0) fa++;
    return ok;
}

#ifdef U6_OAI_LIB
static bool fast_c = false;
static long hist[256];
static void fill_ref(rec_t &r) {
    const int L = 1 << r.alc;
    int K, E, fl;
    static uint16_t rmp[1728], ilp[128];
    r.N = u6_oai_params(r.A, L, &K, &E, r.info, rmp, ilp, &fl);
    r.E = E;
    if (r.type == 0) {
        u6_oai_sc(r.in, r.A, L, r.u);
    } else {
        uint64_t out[2];
        r.syn = u6_oai_decode(r.in, r.A, L, out);
        r.payload = out[0];
        if (fast_c) u6_oai_dtilde(r.in, r.A, L, r.dt);
        else u6_oai_probe(r.in, r.A, L, r.dt, r.u);
        if (r.cat <= 2) hist[(r.syn >> 16) & 255]++;
    }
}
static void gen_s(rec_t &r, int cat) {
    static const int16_t sp[8] = {-32768, -32767, -1, 0, 1, 32767, 0, -32768};
    r.type = 0; r.cat = cat;
    for (int i = 0; i < 512; i++) {
        int16_t v;
        switch (cat) {
        case 0: v = (int16_t)rnd(); break;
        case 1: v = (rnd() & 3) ? sp[rnd() & 7] : (int16_t)rnd(); break;
        case 2: v = (int16_t)gaussish(128); break;
        case 3: v = 0; break;
        case 4: v = -32768; break;
        case 5: v = 32767; break;
        case 6: v = (i & 1) ? -32768 : 0; break;
        case 7: v = (rnd() & 1) ? sp[rnd() & 7] : (int16_t)gaussish(40); break;
        default: v = (i & 1) ? 32767 : -32768; break;
        }
        r.in[i] = v;
    }
}
static void gen_c(rec_t &r, int cat) {
    r.type = 1; r.cat = cat;
    const int E = 108 << r.alc;
    for (int i = 0; i < E; i++) {
        int v;
        switch (cat) {
        case 0: v = gaussish(8); break;
        case 1: v = gaussish(40); break;
        case 2: v = gaussish(200); break;
        case 3: v = -32; break;
        case 4: v = 31; break;
        case 5: v = 0; break;
        case 6: v = (i & 1) ? -32 : 31; break;
        default: v = (rnd() & 1) ? -32 : 31; break;     // random hard bits at full scale
        }
        r.in[i] = (int16_t)(v > 31 ? 31 : v < -32 ? -32 : v);
    }
}
#endif

int main(int argc, char **argv) {
    upc_sc_hook = sc_hook;
#ifdef U6_OAI_LIB
    const long per = argc > 1 ? atol(argv[1]) : 2000;
    if (argc > 2) rs ^= (uint64_t)atol(argv[2]) * 0x9E3779B97F4A7C15ULL;
    FILE *fd = 0;
    long dump_per = 0;
    bool all = false, j1 = false;
    long sdiv = 1, fastn = -1;
    FILE *fo = 0;
    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "--sdiv") && i + 1 < argc) sdiv = atol(argv[++i]);
        else if (!strcmp(argv[i], "--fast") && i + 1 < argc) fastn = atol(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) fo = fopen(argv[++i], "a");
        else
        if (!strcmp(argv[i], "--dump") && i + 2 < argc) { fd = fopen(argv[i + 1], "wb"); dump_per = atol(argv[i + 2]); i += 2; }
        else if (!strcmp(argv[i], "--pairs") && i + 1 < argc) { all = !strcmp(argv[i + 1], "all"); j1 = !strcmp(argv[i + 1], "j1"); i++; }
    }
    static const int stdA[] = {12, 23, 24, 39, 41, 45, 57, 64};
    std::vector<int> As;
    if (all) for (int a = 12; a <= 64; a++) As.push_back(a);
    else if (j1) for (int a : {45, 39, 41, 12, 24, 57, 64}) As.push_back(a);
    else for (int a : stdA) As.push_back(a);
    static const int alo_std[5] = {0, 1, 2, 3, 4}, alo_j1[5] = {1, 2, 0, 3, 4};
    const int *alo = j1 ? alo_j1 : alo_std;
    rec_t r;
    // P: all A, all AL (265 pairs through a 16-entry cache)
    for (int A = 12; A <= 64; A++)
        for (int alc = 0; alc < 5; alc++) {
            memset(&r, 0, sizeof(r));
            r.A = A; r.alc = alc;
            gen_c(r, 1);
            fill_ref(r);
            n_p++;
            if (!run_c(r, true)) { bad_p++; if (bad_p < 5) printf("P mismatch A %d AL %d\n", A, 1 << alc); }
        }
    for (int A : As)
        for (int ai = 0; ai < 5; ai++) {
            const int alc = alo[ai];
            long b0 = bad_s + bad_c, s0 = n_s, c0 = n_c, f0 = fa;
            memset(hist, 0, sizeof(hist));
            for (long t = 0; t < per; t++) {
                const int sel = t < 18 ? (int)(t % 9) : (int)(rnd() % 100);
                fast_c = fastn >= 0 && t >= fastn;
                if (t < 18 || t % sdiv == 0) {
                memset(&r, 0, sizeof(r));
                r.A = A; r.alc = alc;
                gen_s(r, t < 18 ? sel : (sel < 35 ? 0 : sel < 70 ? 1 : sel < 85 ? 7 : 2));
                fill_ref(r);
                n_s++;
                if (!run_s(r)) { bad_s++; if (bad_s < 5) printf("S mismatch A %d AL %d cat %d t %ld\n", A, 1 << alc, r.cat, t); }
                if (fd && t < dump_per) fwrite(&r, sizeof(r), 1, fd);
                }
                memset(&r, 0, sizeof(r));
                r.A = A; r.alc = alc;
                gen_c(r, t < 16 ? (int)(t % 8) : (sel < 30 ? 0 : sel < 60 ? 1 : sel < 90 ? 2 : 7));
                fill_ref(r);
                n_c++;
                if (fast_c) memset(r.u, 0, sizeof(r.u));
                if (!run_c(r, false)) { bad_c++; if (bad_c < 5) printf("C mismatch A %d AL %d cat %d t %ld\n", A, 1 << alc, r.cat, t); }
                if (fd && t < dump_per) fwrite(&r, sizeof(r), 1, fd);
            }
            if (bad_s + bad_c != b0) printf("pair A %d AL %d: %ld mismatches\n", A, 1 << alc, bad_s + bad_c - b0);
            if (fo) {
                long nh = 0;
                for (int i = 0; i < 256; i++) nh += hist[i];
                double chi = 0;
                for (int i = 0; i < 256; i++) { const double ex = nh / 256.0; chi += (hist[i] - ex) * (hist[i] - ex) / (ex > 0 ? ex : 1); }
                fprintf(fo, "A %2d AL %2d: S %ld C %ld mismatches %ld | J1 events (upper 8 bits zero, all C cases) %ld | J2 random LLR cases %ld: zero-byte rate %.6f (1/256 = 0.003906), chi2(255) %.1f\n",
                        A, 1 << alc, n_s - s0, n_c - c0, bad_s + bad_c - b0, fa - f0, nh, nh ? (double)hist[0] / nh : 0.0, chi);
                fflush(fo);
            }
        }
    if (fd) fclose(fd);
#else
    FILE *fi = argc > 1 ? fopen(argv[1], "rb") : 0;
    if (!fi) { printf("no case file\nU6_POLAR FAIL\n"); return 1; }
    static rec_t r;
    while (fread(&r, sizeof(r), 1, fi) == 1) {
        if (r.type == 0) { n_s++; if (!run_s(r)) bad_s++; }
        else { n_c++; if (!run_c(r, true)) bad_c++; }
    }
    fclose(fi);
#endif
    printf("P (parameters, all A 12..64 x AL): %ld pairs, %ld mismatches\n", n_p, bad_p);
    printf("S (decoder alone, arbitrary d~): %ld cases, %ld mismatches\n", n_s, bad_s);
    printf("C (chain on LLRs): %ld cases, %ld mismatches; decodes with crc^rxcrc upper 8 bits zero: %ld\n", n_c, bad_c, fa);
    for (int a = 0; a < 5; a++)
        if (cyc_n[a]) printf("ue_polar_sc clocks (model) AL %2d: max %ld, mean %.0f\n", 1 << a, cyc_max[a], (double)cyc_sum[a] / cyc_n[a]);
    printf("ue_polar_ctl clocks (model): max %ld on a cache hit, max %ld on a miss\n", ctl_max, ctl_miss_max);
    const bool pass = bad_s == 0 && bad_c == 0 && bad_p == 0 && n_s + n_c > 0;
    printf("U6_POLAR %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
