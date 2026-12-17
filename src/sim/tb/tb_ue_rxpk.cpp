// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_rxpk.cpp: Test of ue_rxpk with the samples in data/rxpk.
// Prints RXPK_CSIM PASS / FAIL.
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include "ue3_common.h"
#ifndef VEC_DIR
#define VEC_DIR "rxpk"
#endif
void ue_rxpk(ap_uint<33> rxo, ap_uint<1> run, ap_uint<1> rate61, ap_uint<1> tx_en, ap_uint<1> loop, ap_uint<16> pps_ev,
             ap_uint<96> st, ap_uint<16> bad16, ap_uint<16> macovf16, ap_uint<1> rx_afull, ap_uint<1> iq_en,
             ap_uint<48> board_mac, ap_uint<48> host_mac, ap_uint<32> board_ip, ap_uint<32> host_ip,
             ap_uint<16> board_port, ap_uint<16> host_port, ap_uint<1> stat_en, ap_uint<1> pattern,
             hls::stream<pkt_t> &out, ap_uint<32> &rx_pkts, ap_uint<32> &rx_drops, ap_uint<32> &stat_pkts,
             ap_uint<64> &rx_count, ap_uint<32> &cycles);

static unsigned smp_in(unsigned long long t) { return (unsigned)((t * 2654435761ull) ^ 0x13579BDFull); }
struct Run { long a, b; int r61, pat; };
struct St { long t; long v[10]; };

int main() {
    FILE *fi = fopen(VEC_DIR "/rxpk_in.txt", "r"), *fe = fopen(VEC_DIR "/rxpk_exp.txt", "r");
    if (!fi || !fe) { printf("RXPK_CSIM FAIL: no vectors\n"); return 1; }
    long T = 0; int sten = 0; char tag[8];
    std::vector<Run> runs; std::vector<std::pair<long, long>> af; std::vector<St> sts;
    while (fscanf(fi, "%7s", tag) == 1) {
        if (!strcmp(tag, "T")) fscanf(fi, "%ld %d", &T, &sten);
        else if (!strcmp(tag, "R")) { Run r; fscanf(fi, "%ld %ld %d %d", &r.a, &r.b, &r.r61, &r.pat); runs.push_back(r); }
        else if (!strcmp(tag, "A")) { long a, b; fscanf(fi, "%ld %ld", &a, &b); af.push_back({a, b}); }
        else if (!strcmp(tag, "S")) { St s; fscanf(fi, "%ld", &s.t); for (int k = 0; k < 10; k++) fscanf(fi, "%ld", &s.v[k]); sts.push_back(s); }
    }
    int nexp; fscanf(fe, "%7s %d", tag, &nexp);
    std::vector<std::string> exp(nexp);
    for (int k = 0; k < nexp; k++) { int len; static char buf[20000]; fscanf(fe, "%d %19999s", &len, buf); exp[k] = buf; }
    long cexp[3]; fscanf(fe, "%7s %ld %ld %ld", tag, &cexp[0], &cexp[1], &cexp[2]);

    hls::stream<pkt_t> out;
    ap_uint<32> rp, rd, sp, cy; ap_uint<64> rc;
    std::vector<std::string> got; std::string cur; long beats = 0, maxburst = 0, bad = 0;
    static const char *hx = "0123456789abcdef";
    for (long t = 0; t < T; t++) {
        int ri = 0; for (size_t k = 0; k < runs.size(); k++) if (runs[k].a <= t) ri = (int)k;
        const Run &r = runs[ri];
        bool run = t >= r.a && t < r.b;
        bool ce = r.r61 ? ((t - r.a) % 2 == 0) : true;
        ap_uint<33> rxo = 0;
        if (run && ce) { rxo[32] = 1; rxo(31, 0) = smp_in(t); } else rxo(31, 0) = smp_in(t) ^ 0xDEADBEEFu;   // data is garbage while not valid
        bool afull = false; for (auto &x : af) if (t >= x.first && t < x.second) afull = true;
        const St *s = &sts[0]; for (auto &x : sts) if (x.t <= t) s = &x;
        // (late, unf, fill, txdrops, gcne, bad16, macovf16, pps_ev, tx_en, loop)
        ap_uint<96> st = 0;
        st(15, 0) = s->v[0]; st(31, 16) = s->v[1]; st(63, 32) = s->v[2]; st(79, 64) = s->v[3]; st(95, 80) = s->v[4];
        ue_rxpk(rxo, run, r.r61, s->v[8], s->v[9], s->v[7], st, s->v[5], s->v[6], afull, 1,
                0x020a35000030ull, 0xb8cef6123456ull, 0xC0A80A82u, 0xC0A80A01u, 50131, 50130, sten, r.pat,
                out, rp, rd, sp, rc, cy);
        long nb = 0;
        while (!out.empty()) {
            pkt_t o = out.read(); nb++; beats++;
            for (int j = 0; j < 8; j++) {
                if (!o.keep[j]) { bad++; continue; }
                unsigned v = (unsigned)o.data(8 * j + 7, 8 * j);
                cur += hx[v >> 4]; cur += hx[v & 15];
            }
            if (o.last) { got.push_back(cur); cur.clear(); }
        }
        if (nb > maxburst) maxburst = nb;
    }
    if (maxburst > 1) { printf("more than one beat in a tick\n"); bad++; }
    if (!cur.empty()) { printf("unterminated frame (%zu bytes)\n", cur.size() / 2); bad++; }
    size_t n = got.size() < exp.size() ? got.size() : exp.size();
    for (size_t k = 0; k < n; k++) {
        if (got[k] != exp[k]) {
            size_t j = 0; while (j < got[k].size() && j < exp[k].size() && got[k][j] == exp[k][j]) j++;
            if (bad < 20) printf("frame %zu differs at byte %zu (len got %zu exp %zu) got %.16s exp %.16s\n", k, j / 2, got[k].size() / 2, exp[k].size() / 2, got[k].c_str() + (j & ~1), exp[k].c_str() + (j & ~1));
            bad++;
        }
    }
    if (got.size() != exp.size()) { printf("frames: got %zu exp %zu\n", got.size(), exp.size()); bad++; }
    long cg[3] = {(long)(unsigned)rp, (long)(unsigned)rd, (long)(unsigned)sp};
    const char *cn[3] = {"rx_pkts", "rx_drops", "stat_pkts"};
    for (int k = 0; k < 3; k++) {
        printf("  %-9s fabric %6ld model %6ld %s\n", cn[k], cg[k], cexp[k], cg[k] == cexp[k] ? "" : "<-- MISMATCH");
        if (cg[k] != cexp[k]) bad++;
    }
    // iq_en = 0 for ticks [OFF, ON) of a new run.
    {
        for (int k = 0; k < 2000; k++) ue_rxpk(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0x020a35000030ull, 0xb8cef6123456ull, 0xC0A80A82u, 0xC0A80A01u, 50131, 50130, 0, 0, out, rp, rd, sp, rc, cy);
        while (!out.empty()) out.read();
        const long OFF = 5000, ON = 5000 + 400000, TT = ON + 20000;
        std::vector<std::vector<unsigned char> > fr; std::vector<unsigned char> cf; std::vector<long> ft;
        unsigned sp0 = sp;
        for (long tt = 0; tt < TT; tt++) {
            ap_uint<33> rxo = 0; rxo[32] = 1; rxo(31, 0) = (unsigned)(tt * 2654435761u);
            ue_rxpk(rxo, 1, 0, 0, 0, 0, 0, 0, 0, 0, !(tt >= OFF && tt < ON), 0x020a35000030ull, 0xb8cef6123456ull, 0xC0A80A82u, 0xC0A80A01u, 50131, 50130, 1, 0, out, rp, rd, sp, rc, cy);
            while (!out.empty()) { pkt_t o = out.read(); for (int j = 0; j < 8; j++) if (o.keep[j]) cf.push_back((unsigned char)(unsigned)o.data(8 * j + 7, 8 * j)); if (o.last) { fr.push_back(cf); ft.push_back(tt); cf.clear(); } }
        }
        long nrx = 0, nst = 0, u4bad = 0; long last_ts = -1920; long st_prev = -1; unsigned seq_prev = 0; bool first = true;
        for (size_t k = 0; k < fr.size(); k++) {
            auto &f = fr[k]; int type = f[45]; unsigned fl = f[46] | f[47] << 8;
            unsigned long long ts = 0; for (int j = 7; j >= 0; j--) ts = ts << 8 | f[58 + j];
            unsigned seq = f[50] | f[51] << 8 | f[52] << 16 | (unsigned)f[53] << 24;
            if (type == 1) {
                nrx++;
                if (ts % 1920 || f.size() != 7760 || (fl & 1)) { printf("U4 rx frame ts %llu len %zu flags %x\n", ts, f.size(), fl); u4bad++; }
                if ((long)ts >= OFF && (long)ts + 1920 <= ON - 1920 + 1 && (long)ts > OFF) { printf("U4 RX_IQ packet opened while iq_en = 0 (ts %llu)\n", ts); u4bad++; }
                if (!first && seq != seq_prev + 1) { printf("U4 seq jump %u -> %u\n", seq_prev, seq); u4bad++; }
                seq_prev = seq; first = false;
                for (int i = 0; i < 1920; i += 479) { unsigned v = f[80 + 4 * i] | f[81 + 4 * i] << 8 | f[82 + 4 * i] << 16 | (unsigned)f[83 + 4 * i] << 24;
                    if (v != (unsigned)((ts + i) * 2654435761u)) { printf("U4 sample mismatch ts %llu i %d\n", ts, i); u4bad++; } }
                last_ts = ts;
            } else if (type == 4) {
                nst++;
                if (f.size() != 80) u4bad++;
                if (st_prev >= 0 && ft[k] - st_prev != 122880) { printf("U4 STATUS spacing %ld\n", ft[k] - st_prev); u4bad++; }
                if ((long)ts < ft[k] - 40 || (long)ts > ft[k] + 2) { printf("U4 STATUS ts %llu at tick %ld\n", ts, ft[k]); u4bad++; }
                st_prev = ft[k];
            } else u4bad++;
        }
        // expected: packets 0..2 (the one open at OFF completes), then from the first packet boundary >= ON
        long exp_rx = 3 + (TT - ((ON + 1919) / 1920) * 1920) / 1920;
        printf("  U4 iq_en: RX_IQ %ld (exp %ld), STATUS %ld (exp 4), drops counted %u, bad %ld\n", nrx, exp_rx, nst, (unsigned)rd, u4bad);
        if (nrx != exp_rx || nst != 4 || (long)(unsigned)rd != cexp[1]) u4bad++;
        bad += u4bad;
    }
    printf("RXPK_CSIM %s: %ld ticks, %zu frames, %ld beats, %ld mismatches\n", bad ? "FAIL" : "PASS", T, got.size(), beats, bad);
    return bad ? 1 : 0;
}
