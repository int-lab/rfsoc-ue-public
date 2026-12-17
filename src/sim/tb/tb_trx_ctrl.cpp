// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_trx_ctrl.cpp: Test of trx_ctrl: the control lines of several TDD patterns against a reference.
// C simulation: trx_ctrl against a brute-force model over full frames.
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <ap_int.h>

#define NSLOT 20
#define SLOT 61440
#define FRAME (NSLOT * SLOT)

void trx_ctrl(ap_uint<32> now, ap_uint<1> raw_tx, ap_uint<1> raw_ul, ap_uint<1> raw_fp, ap_uint<6> &pins,
              ap_uint<1> en, ap_uint<32> tbl_wseq, ap_uint<6> tbl_widx, ap_uint<14> tbl_wval, ap_uint<4> wsel,
              ap_int<18> lo0, ap_int<18> hi0, ap_int<18> lo1, ap_int<18> hi1,
              ap_int<18> lo2, ap_int<18> hi2, ap_int<18> lo3, ap_int<18> hi3, ap_uint<30> pin_cfg,
              ap_uint<32> &state, ap_uint<32> &frames,
              ap_uint<32> &hw0, ap_uint<32> &hw1, ap_uint<32> &hw2, ap_uint<32> &hw3,
              ap_uint<32> &hp0, ap_uint<32> &hp1, ap_uint<32> &hp2, ap_uint<32> &hp3, ap_uint<32> &hp4, ap_uint<32> &hp5,
              ap_uint<32> &hconf,
              ap_uint<32> &ne0, ap_uint<32> &ne1, ap_uint<32> &ne2, ap_uint<32> &ne3,
              ap_uint<32> &rise0, ap_uint<32> &rise1, ap_uint<32> &rise2, ap_uint<32> &rise3,
              ap_uint<32> &fall0, ap_uint<32> &fall1, ap_uint<32> &fall2, ap_uint<32> &fall3);

struct Out { ap_uint<6> pins; ap_uint<32> st, fr, hw[4], hp[6], hc, ne[4], ri[4], fa[4]; };
struct Cfg { int en; unsigned wsel; int lo[4], hi[4]; unsigned pin_cfg; };
static unsigned wseq = 0;

static void call(unsigned now, int rtx, int rul, int rfp, const Cfg &c, Out &o, int widx = 0, int wval = 0, bool wr = false)
{
    if (wr) wseq++;
    trx_ctrl(now, rtx, rul, rfp, o.pins, c.en, wseq, widx, wval, c.wsel, c.lo[0], c.hi[0], c.lo[1], c.hi[1], c.lo[2], c.hi[2],
             c.lo[3], c.hi[3], c.pin_cfg, o.st, o.fr, o.hw[0], o.hw[1], o.hw[2], o.hw[3], o.hp[0], o.hp[1], o.hp[2], o.hp[3],
             o.hp[4], o.hp[5], o.hc, o.ne[0], o.ne[1], o.ne[2], o.ne[3], o.ri[0], o.ri[1], o.ri[2], o.ri[3], o.fa[0], o.fa[1],
             o.fa[2], o.fa[3]);
}

static int sym_of(int i) { return i < 4448 ? 0 : 1 + (i - 4448) / 4384; }
static unsigned enc(int frame, int t) { return ((unsigned)frame << 21) | ((unsigned)(t / SLOT) << 16) | (unsigned)(t % SLOT); }

int main()
{
    int fails = 0, checks = 0;
    srand(13);
    struct Pat { const char *name; unsigned dl[NSLOT], ul[NSLOT]; } pats[3];
    // DDDSU with special (6 DL, 4 UL) and (10 DL, 2 UL); alternating single symbols (DL even symbols, UL odd)
    int sp[2][2] = {{6, 4}, {10, 2}};
    for (int p = 0; p < 2; p++) {
        pats[p].name = p ? "DDDSU 10/2/2" : "DDDSU 6/4/4";
        for (int n = 0; n < NSLOT; n++) {
            char k = "DDDSU"[n % 5];
            pats[p].dl[n] = k == 'D' ? 0x3FFF : k == 'S' ? (1u << sp[p][0]) - 1 : 0;
            pats[p].ul[n] = k == 'U' ? 0x3FFF : k == 'S' ? (((1u << sp[p][1]) - 1) << (14 - sp[p][1])) : 0;
        }
    }
    pats[2].name = "single-symbol runs";
    for (int n = 0; n < NSLOT; n++) { pats[2].dl[n] = 0x1555; pats[2].ul[n] = 0x2AAA; }

    std::vector<unsigned char> dlf(FRAME), ulf(FRAME);
    std::vector<int> pre[2];
    for (int p = 0; p < 3; p++) {
        for (int t = 0; t < FRAME; t++) {
            int s = t / SLOT, y = sym_of(t % SLOT);
            dlf[t] = (pats[p].dl[s] >> y) & 1; ulf[t] = (pats[p].ul[s] >> y) & 1;
        }
        for (int b = 0; b < 2; b++) {
            pre[b].assign(2 * FRAME + 1, 0);
            for (int t = 0; t < 2 * FRAME; t++) pre[b][t + 1] = pre[b][t] + (b ? ulf[t % FRAME] : dlf[t % FRAME]);
        }
        // write the tables (control disabled)
        Cfg c0 = {0, 0, {0}, {0}, 0}; Out o;
        for (int n = 0; n < NSLOT; n++) {
            call(enc(0, 0), 0, 0, 0, c0, o, n, pats[p].dl[n], true);
            call(enc(0, 0), 0, 0, 0, c0, o, 32 | n, pats[p].ul[n], true);
        }
        for (int r = 0; r < 4; r++) {
            Cfg c; c.en = 1; c.wsel = (r == 3) ? 0x5 : 0xA;      // r 0-2: windows 0, 2 on DL, 1, 3 on UL; r 3: swapped
            for (int w = 0; w < 4; w++) {
                int len = (r == 0 && w == 0) ? 4383 : (r == 0 && w == 1) ? 0 : rand() % 4384;
                int lo = (r == 1 && w == 0) ? -61439 : (r == 1 && w == 1) ? 61439 - len : rand() % 40001 - 20000;
                c.lo[w] = lo; c.hi[w] = lo + len;
            }
            unsigned src[6] = {1, 2, 5, 8, 9, (unsigned)(3 + r % 2)}, inv[6] = {0, (unsigned)(r & 1), 0, 0, 0, 1};
            c.pin_cfg = 0;
            for (int k = 0; k < 6; k++) c.pin_cfg |= (src[k] | (inv[k] << 4)) << (5 * k);

            // model per tick
            auto win = [&](int w, int t) {
                int b = (c.wsel >> w) & 1, a = t + c.lo[w], e = t + c.hi[w];
                a = ((a % FRAME) + FRAME) % FRAME; int len = e - (t + c.lo[w]);
                return (pre[b][a + len + 1] - pre[b][a]) > 0;
            };
            long mw[4] = {0}, mp[6] = {0}, mc = 0; int mne[4] = {0}; long mri[4], mfa[4];
            for (int w = 0; w < 4; w++) { mri[w] = mfa[w] = -1; }
            Out ofr0, olast; bool have0 = false;
            for (int f = 0; f < 2; f++) {
                for (int t = 0; t < FRAME; t++) {
                    call(enc(7 + f, t), dlf[t], ulf[t], t == 0, c, o);
                    if (f == 1 && t == 0) { ofr0 = o; have0 = true; }
                    if (f == 1 && t == FRAME - 1) olast = o;
                    bool wvm[4]; for (int w = 0; w < 4; w++) wvm[w] = win(w, t);
                    bool conf = wvm[0] && wvm[1];
                    unsigned wv = (o.st >> 8) & 0xF; bool cf = (o.st >> 12) & 1;
                    for (int w = 0; w < 4; w++)
                        if (((wv >> w) & 1) != (unsigned)wvm[w]) { if (fails < 20) printf("FAIL pat %d run %d w%d t %d core %d model %d\n", p, r, w, t, (wv >> w) & 1, wvm[w]); fails++; }
                    if (cf != conf) { if (fails < 20) printf("FAIL conflict pat %d run %d t %d\n", p, r, t); fails++; }
                    for (int k = 0; k < 6; k++) {
                        unsigned s = src[k]; bool v = s == 1 ? wvm[0] : s == 2 ? wvm[1] : s == 3 ? wvm[2] : s == 4 ? wvm[3] : s == 5 ? dlf[t]
                                   : s == 6 ? ulf[t] : s == 7 ? (t == 0) : s == 8 ? conf : s == 9 ? (!wvm[0] && !wvm[1]) : false;
                        v ^= inv[k];
                        if (((o.st >> k) & 1) != (unsigned)v) { if (fails < 20) printf("FAIL pin %d pat %d run %d t %d\n", k, p, r, t); fails++; }
                        if (f == 1) mp[k] += v;
                    }
                    checks++;
                    if (f == 1) {
                        for (int w = 0; w < 4; w++) {
                            mw[w] += wvm[w];
                            bool prev = win(w, (t + FRAME - 1) % FRAME);
                            if (wvm[w] && !prev) { mne[w]++; mri[w] = enc(8, t); }
                            if (!wvm[w] && prev) mfa[w] = enc(8, t);
                        }
                        mc += conf;
                    }
                }
            }
            call(enc(9, 0), dlf[0], ulf[0], 1, c, o);          // latches frame 8's counts
            for (int w = 0; w < 4; w++) {
                if ((long)o.hw[w] != mw[w]) { printf("FAIL hw%d pat %d run %d core %u model %ld\n", w, p, r, (unsigned)o.hw[w], mw[w]); fails++; }
                {   // edges counted in frame 8 after its tick 0 (ofr0 already includes an edge at tick 0)
                    int dn = (int)(olast.ne[w] - ofr0.ne[w]);
                    bool e0 = win(w, 0) && !win(w, FRAME - 1);
                    if (!have0 || dn != mne[w] - (e0 ? 1 : 0)) { printf("FAIL ne%d pat %d run %d core %d model %d\n", w, p, r, dn, mne[w]); fails++; }
                }
                if (mri[w] >= 0 && (long)olast.ri[w] != mri[w]) { printf("FAIL rise%d pat %d run %d core %x model %lx\n", w, p, r, (unsigned)olast.ri[w], mri[w]); fails++; }
                if (mfa[w] >= 0 && (long)olast.fa[w] != mfa[w]) { printf("FAIL fall%d pat %d run %d core %x model %lx\n", w, p, r, (unsigned)olast.fa[w], mfa[w]); fails++; }
            }
            for (int k = 0; k < 6; k++)
                if ((long)o.hp[k] != mp[k]) { printf("FAIL hp%d pat %d run %d core %u model %ld\n", k, p, r, (unsigned)o.hp[k], mp[k]); fails++; }
            if ((long)o.hc != mc) { printf("FAIL hconf pat %d run %d core %u model %ld\n", p, r, (unsigned)o.hc, mc); fails++; }
            printf("A1 %-20s run %d lo/hi %d/%d %d/%d %d/%d %d/%d: hw %u %u %u %u conf %u edges %d %d %d %d\n", pats[p].name, r,
                   c.lo[0], c.hi[0], c.lo[1], c.hi[1], c.lo[2], c.hi[2], c.lo[3], c.hi[3], (unsigned)o.hw[0], (unsigned)o.hw[1],
                   (unsigned)o.hw[2], (unsigned)o.hw[3], (unsigned)o.hc, mne[0], mne[1], mne[2], mne[3]);
        }
        // safe state
        Cfg cs = {0, 0x6, {0}, {0}, 0};
        unsigned src[6] = {1, 2, 3, 4, 8, 9};
        for (int k = 0; k < 6; k++) cs.pin_cfg |= (src[k] | ((k == 5) << 4)) << (5 * k);
        for (int t = 0; t < 3 * SLOT; t += 997) {
            call(enc(3, t), dlf[t], ulf[t], 0, cs, o);
            unsigned wv = (o.st >> 8) & 0xF, pv = o.st & 0x3F;
            unsigned want_pv = (0 << 0) | (1 << 1) | (1 << 2) | (0 << 3) | (0 << 4) | (1 << 5);   // w0=0 w1=1 w2=1 w3=0; conf 0; guard 0 inverted -> 1
            if (wv != 0x6 || pv != want_pv) { if (fails < 40) printf("FAIL A2 safe state t %d wv %x pv %x\n", t, wv, pv); fails++; }
        }
        printf("A2 %-20s safe state checked\n", pats[p].name);
    }
    printf("%s: %d ticks compared, %d failures\n", fails ? "FAIL" : "PASS", checks, fails);
    return fails ? 1 : 0;
}
