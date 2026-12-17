// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_fack.cpp: Test of ue_fack against PUCCH symbols of OAI (data/fack_vec.bin).
// Also per case: all-constant binds, and "no TB result" (every bound bit NACK-default -> OAI's all-NACK grid). An
// independent spec oracle (TS 38.213 Tables 9.2.3-3/4, 9.2.5-1/2 with the codebook bit order) checks OAI's F0 LUT.
// Part B: timing / identity / format / reset / back-pressure cases on a dense tick timeline. The bench's "now" is the
// grid clock of the board (frame, slot, tick in 122.88 MHz ticks, 61440 per slot), never the job's own slot; it
// crosses frame 1023 -> 0.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <map>
#include <vector>
#include <string>
#include "ue_fack.h"
#include "fack_vec.h"
void ue_pucch(hls::stream<u7w_t> &jin, hls::stream<re_t> &re_out, ap_uint<16> amp, ap_uint<32> &pdus, ap_uint<32> &rejected);

static const int SPS = 61440, NTA = 1600, BIND_LEAD = 24576, D_UCI = 1229, EARLY_MAX = 8, RES_SYM = 12, W_MAX = 12288;
static int fails = 0, checks = 0;
static bool quiet = false;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ------------------------------------------------------------------ golden records
struct Rec { fack_vec_t v; std::vector<fack_re_t> re; };
static std::map<std::pair<int, int>, Rec> recs;   // (case, combo) -> record (combo includes sr in bit 16)
static std::map<int, std::vector<int>> case_combos;
static int key_combo(const fack_vec_t &v) { return (int)v.combo | ((int)v.sr << 16); }

// ------------------------------------------------------------------ host packer
static uint64_t u7w0(const fack_vec_t &p) {
    return (uint64_t)p.fmt | ((uint64_t)p.slot << 2) | ((uint64_t)p.start << 7) | ((uint64_t)p.nsym << 11) | ((uint64_t)p.freq_hop << 15)
        | ((uint64_t)p.group_hop << 16) | ((uint64_t)p.seq_hop << 17) | ((uint64_t)p.m0 << 18) | ((uint64_t)p.mcs << 22)
        | ((uint64_t)p.occ << 26) | ((uint64_t)(p.n_bit < 31 ? p.n_bit : 31) << 29) | ((uint64_t)p.prb0 << 34)
        | ((uint64_t)p.prb1 << 43) | ((uint64_t)(p.prb_size < 31 ? p.prb_size : 31) << 52);
}
static uint64_t u7w1(const fack_vec_t &p) { return (uint64_t)p.payload_lo | ((uint64_t)p.hopping_id << 32) | ((uint64_t)p.rnti << 42); }
static uint64_t u7w2(const fack_vec_t &p) { return (uint64_t)p.dsid | ((uint64_t)p.msid << 16) | ((uint64_t)0x400 << 32); }
static int sym_start(int l) { return l == 0 ? 0 : 4448 + 4384 * (l - 1); }
struct Bind { uint32_t tag; int fr, sl, pid, pos, src; };
static std::vector<uint64_t> pack_uci(const fack_vec_t &ph, int frame, int seq, const std::vector<Bind> &b, int ta = 0) {
    std::vector<uint64_t> w;
    const int nb = (int)b.size();
    w.push_back(0x46 | ((uint64_t)(4 + nb) << 8) | ((uint64_t)nb << 16) | ((uint64_t)frame << 20) | ((uint64_t)ph.slot << 30)
                | ((uint64_t)ph.start << 35) | ((uint64_t)(seq & 0xFFFF) << 39));
    const int32_t off = sym_start(ph.start) - NTA - ta;
    w.push_back((uint64_t)(uint32_t)off | ((uint64_t)(ph.lut & 0xFFFF) << 32));
    w.push_back(u7w0(ph)); w.push_back(u7w1(ph)); w.push_back(u7w2(ph));
    for (auto &x : b)
        w.push_back((uint64_t)x.tag | ((uint64_t)x.fr << 32) | ((uint64_t)x.sl << 42) | ((uint64_t)x.pid << 47) | ((uint64_t)x.pos << 52)
                    | ((uint64_t)x.src << 56));
    return w;
}
static uint64_t tb_event(uint32_t tag, int fr, int sl, int pid, bool nack, int flags = 0) {
    // flags: 1 stale, 2 reason 5, 4 abort, 8 all-zero, 16 kind != 1
    return (uint64_t)tag | ((uint64_t)fr << 32) | ((uint64_t)sl << 42) | ((uint64_t)pid << 47) | ((uint64_t)nack << 52)
        | ((uint64_t)((flags & 1) != 0) << 53) | ((uint64_t)((flags & 2) ? 5 : 0) << 54) | ((uint64_t)((flags & 4) != 0) << 58)
        | ((uint64_t)((flags & 8) != 0) << 59) | ((uint64_t)((flags & 16) == 0) << 60);
}

// ------------------------------------------------------------------ the board model around ue_fack
struct Board {
    hls::stream<fk64_t> tbev; hls::stream<u7w_t> uci; hls::stream<fk32_t> breq; hls::stream<u7w_t> pc; hls::stream<fk64_t> ba;
    hls::stream<fk64_t> st;
    int64_t T = 0;                 // absolute tick (grid clock)
    int en = 1, afull = 0, res_sym = RES_SYM, epoch = 1;
    int w_max = W_MAX, t_adv = NTA, bl = BIND_LEAD;
    ap_uint<32> c[23], c0[23];     // c: the core's counters; c0: their values when this board was made (cnt() = delta)
    ap_uint<1> en_o = 0;           // the single enable output
    Board() { for (auto &x : c) x = 0; reset(); tick(); T = 0; for (int i = 0; i < 23; i++) c0[i] = c[i]; pcw.clear(); baw.clear(); stw.clear(); pc_last.clear(); }
    unsigned cnt(int i) const { return (unsigned)(c[i] - c0[i]); }
    std::vector<std::pair<int64_t, uint64_t>> pcw;   // (tick, word) as written
    std::vector<std::pair<int64_t, uint64_t>> baw;   // ba is 64 bit
    std::vector<uint64_t> stw;
    int64_t last_pc_tick = -1;
    ap_uint<32> now() const {
        const int64_t s = T / SPS; const int fr = (int)((s / 20) % 1024), sl = (int)(s % 20), tk = (int)(T % SPS);
        return ap_uint<32>(((uint32_t)fr << 21) | ((uint32_t)sl << 16) | (uint32_t)tk);
    }
    void tick() {
        ue_fack(tbev, uci, breq, pc, ba, st, now(), ap_uint<3>(afull), ap_uint<1>(en), SPS, ap_uint<20>(bl), D_UCI, EARLY_MAX, res_sym,
                c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15], c[16], c[17], c[18], c[19],
                ap_uint<8>(epoch), ap_uint<20>(w_max), c[20], c[21], en_o, ap_uint<16>(t_adv), c[22]);
        if (en_o != (unsigned)en && !fk_bench_rst) CHECK(false, "en_o %u != en %d", (unsigned)en_o, en);   // checked every tick, counted only on failure
        while (!pc.empty()) { u7w_t x = pc.read(); pcw.push_back({T, (uint64_t)x.data | ((uint64_t)x.last << 63 & 0)}); pc_last.push_back(x.last); last_pc_tick = T; }
        while (!ba.empty()) {
            const uint64_t a = (uint64_t)ba.read();
            // n_pdu 0 -> [63:24] zero; n_pdu 1 -> [56] set, [31:24] and [63:57] zero
            if (((a >> 19) & 3) == 0) CHECK((a >> 24) == 0, "answer n_pdu 0 with bases %016llx", (unsigned long long)a);
            else CHECK(((a >> 56) & 1) == 1 && ((a >> 24) & 0xFF) == 0 && (a >> 57) == 0, "bound answer layout %016llx", (unsigned long long)a);
            baw.push_back({T, a});
        }
        while (!st.empty()) stw.push_back((uint64_t)st.read());
        T++;
    }
    std::vector<int> pc_last;
    void run(int n) { for (int i = 0; i < n; i++) tick(); }
    void jump(int64_t t) { if (t > T) T = t; }
    void send_uci(const std::vector<uint64_t> &w, bool tlast_ok = true, int drop_last_tlast = 0) {
        for (size_t i = 0; i < w.size(); i++) { u7w_t x; x.data = w[i]; x.keep = -1; x.strb = -1; x.last = tlast_ok ? (i + 1 == w.size()) : (drop_last_tlast ? false : (i + 1 == w.size())); uci.write(x); }
    }
    // after a reset the ACK table is cleared by a 256-tick sweep: wait for it (events in it are dropped; there is a case for it)
    void reset() { fk_bench_rst = true; tick(); fk_bench_rst = false; while (!tbev.empty()) tbev.read(); while (!uci.empty()) uci.read(); while (!breq.empty()) breq.read(); run(FK_NT + 8); }
    // composer stub: ask for symbol l of (frame, slot), wait for the answer (max n ticks); returns n_pdu or -1
    int request(int fr, int sl, int l, int maxw = 200000) {
        const size_t b0 = baw.size();
        breq.write(fk32_t((uint32_t)fr | ((uint32_t)sl << 10) | ((uint32_t)l << 15)));
        for (int i = 0; i < maxw && baw.size() == b0; i++) tick();
        if (baw.size() == b0) return -1;
        const uint64_t a = baw.back().second;
        CHECK((int)(a & 1023) == fr && (int)((a >> 10) & 31) == sl && (int)((a >> 15) & 15) == l, "answer for another request %08llx", (unsigned long long)a);
        return (int)((a >> 19) & 3);
    }
    uint64_t last_answer() const { return baw.empty() ? 0 : baw.back().second; }
};
static int64_t slot_start(int64_t abs_slot) { return abs_slot * SPS; }

static bool pucch_equal(const std::vector<uint64_t> &d, const Rec &r, const char *what) {
    hls::stream<u7w_t> jin; hls::stream<re_t> ro; ap_uint<32> np = 0, nr = 0;
    for (int i = 0; i < 3; i++) { u7w_t x; x.data = d[i]; x.keep = -1; x.strb = -1; x.last = i == 2; jin.write(x); }
    ue_pucch(jin, ro, ap_uint<16>(r.v.amp), np, nr);
    std::map<std::pair<int, int>, std::pair<int, int>> got;
    while (!ro.empty()) { re_t v = ro.read(); got[{(int)v(47, 44), (int)v(43, 32)}] = {(int16_t)(ap_uint<16>)v(15, 0), (int16_t)(ap_uint<16>)v(31, 16)}; }
    int bad = 0, cov = 0;
    std::map<std::pair<int, int>, std::pair<int, int>> exp;
    for (auto &x : r.re) exp[{x.l, x.k}] = {x.re, x.im};
    for (auto &g : got) { auto e = exp.find(g.first); const std::pair<int, int> ev = e == exp.end() ? std::make_pair(0, 0) : e->second; if (ev != g.second) bad++; }
    for (auto &e : exp) { if (!got.count(e.first)) bad++; else cov++; }
    if (nr != 0) bad++;
    if (bad && !quiet) printf("  %s: case %u combo %u: %d REs differ (%zu got, %zu OAI)\n", what, r.v.case_id, r.v.combo, bad, got.size(), exp.size());
    return bad == 0 && cov == (int)exp.size();
}

static int n_win = 0;
static bool window_ok(const std::vector<uint64_t> &d, uint64_t a, const fack_vec_t &p) {
    const int kb0 = (int)((a >> 32) & 0xFFF), kb1 = (int)((a >> 44) & 0xFFF);
    const int e0 = 12 * (int)p.prb0, e1 = (p.fmt == 0 && p.freq_hop) ? 12 * (int)p.prb1 : e0;
    bool ok = kb0 == e0 && kb1 == e1;
    hls::stream<u7w_t> jin; hls::stream<re_t> ro; ap_uint<32> np = 0, nr = 0;
    for (int i = 0; i < 3; i++) { u7w_t x; x.data = d[i]; x.keep = -1; x.strb = -1; x.last = i == 2; jin.write(x); }
    ue_pucch(jin, ro, ap_uint<16>(p.amp), np, nr);
    int nre = 0;
    while (!ro.empty()) {
        const re_t v = ro.read(); const int l = (int)v(47, 44), k = (int)v(43, 32); nre++;
        const int b = l == (int)p.start ? kb0 : l == (int)p.start + 1 ? kb1 : -100000;
        if (k - b < 0 || k - b >= 256) ok = false;
    }
    if (!ok && !quiet) printf("  window: case %u fmt %u hop %u prb %u/%u: bases %d/%d expected %d/%d\n", p.case_id, p.fmt, p.freq_hop, p.prb0, p.prb1, kb0, kb1, e0, e1);
    n_win++;
    return ok && nre > 0;
}

// ------------------------------------------------------------------ spec oracle for the F0 LUT (TS 38.213)
static int spec_f0(int n_harq, int sr_pos, int b0, int b1) {   // b0 = first codebook bit
    if (!sr_pos) { if (n_harq == 1) return b0 ? 6 : 0; const int t[2][2] = {{0, 3}, {9, 6}}; return t[b0][b1]; }   // 9.2.3-3/4
    if (n_harq == 1) return b0 ? 9 : 3;   // 9.2.5-1
    const int t[2][2] = {{1, 4}, {10, 7}}; return t[b0][b1];   // 9.2.5-2: {0,0} 1, {0,1} 4, {1,1} 7, {1,0} 10
}

static uint32_t g_seq = 0x01000001;   // tag = epoch 1 | sequence
static uint32_t next_tag() { uint32_t t = g_seq++; if ((t & 0xFFFFFF) == 0) t = g_seq++; return t; }

// one full bind of a record with chosen per-bit behaviour; returns the emitted 3 words (empty if none)
struct Opt { int mode = 0; /* 0 decoded per combo, 1 constants per combo, 2 no TB result */ int frame = 100; int tb_first = 0; };
static std::vector<uint64_t> bind_once(Board &B, const Rec &ph, unsigned combo, const Opt &o, std::vector<uint64_t> *st_out = nullptr) {
    const fack_vec_t &p = ph.v;
    const int n = (int)p.n_harq;
    B.res_sym = p.start < RES_SYM ? (int)p.start : RES_SYM;   // F1 (not used in the tested cell): the composer asks from S_b on
    // the next occurrence of (frame, slot) at least 3 slots after the board's present time (time only moves forward)
    int64_t s_abs = B.T / SPS + 3;
    const int64_t want = (int64_t)(o.frame % 1024) * 20 + p.slot;
    s_abs += ((want - s_abs) % 20480 + 20480) % 20480;
    const int64_t s0 = slot_start((int64_t)s_abs);
    B.jump(s0 - 2 * SPS + 3000);
    std::vector<Bind> bs;
    std::vector<uint64_t> evs;
    for (int i = 0; i < n; i++) {
        const int bit = (combo >> i) & 1;
        const uint32_t tag = next_tag();
        const int pfr = (int)(((s_abs - 2) / 20) % 1024), psl = (int)((s_abs - 2) % 20), pid = (i * 5 + 3) & 31;
        Bind b{tag, pfr, psl, pid, n - 1 - i, o.mode == 1 ? bit : 2};  // pos = reverse_bits (get_downlink_ack)
        bs.push_back(b);
        if (o.mode == 0) evs.push_back(tb_event(tag, pfr, psl, pid, !bit));
    }
    const auto w = pack_uci(p, o.frame % 1024, (int)p.case_id, bs);
    if (o.tb_first) { for (auto e : evs) B.tbev.write(e); B.run(4 + n); }
    B.send_uci(w);
    B.run((int)w.size() + 4);
    if (!o.tb_first) { for (auto e : evs) B.tbev.write(e); B.run(4 + n); }
    const int64_t tb = s0 + sym_start(p.start) - NTA - BIND_LEAD;
    B.jump(tb - 40);
    const size_t pc0 = B.pcw.size(), st0 = B.stw.size();
    std::vector<uint64_t> out;
    for (int l = B.res_sym; l <= 13; l++) {
        const int fr = (int)((s_abs / 20) % 1024), sl = (int)(s_abs % 20);
        const int np = B.request(fr, sl, l);
        CHECK(np >= 0, "no answer case %u l %d", p.case_id, l);
        if (l < (int)p.start) CHECK(np == 0, "PDU at symbol %d before S_b %u", l, p.start);
        if (l == (int)p.start) {
            CHECK(np == 1, "no PDU at S_b case %u (answer %08x)", p.case_id, B.last_answer());
            if (B.pcw.size() >= pc0 + 3) {
                for (size_t i = pc0; i < pc0 + 3; i++) out.push_back(B.pcw[i].second);
                CHECK(B.pcw[pc0].first >= tb, "bound before t_b (%lld < %lld)", (long long)B.pcw[pc0].first, (long long)tb);
                CHECK(B.pc_last[pc0 + 2] == 1 && B.pc_last[pc0] == 0, "pc TLAST");
                std::vector<uint64_t> d3(out.end() - 3, out.end());
                CHECK(window_ok(d3, B.last_answer(), p), "Q8 window bases case %u", p.case_id);
            }
        }
        if (l > (int)p.start) CHECK(np == 0, "second PDU");
    }
    B.run(8);
    if (st_out) st_out->assign(B.stw.begin() + st0, B.stw.end());
    return out;
}

int main(int argc, char **argv) {
    if (argc < 2) { printf("usage: tb_fack VEC.bin [-q]\n"); return 2; }
    quiet = argc > 2 && !strcmp(argv[2], "-q");
    FILE *f = fopen(argv[1], "rb"); if (!f) { perror(argv[1]); return 2; }
    fack_vec_t v; int nrec = 0;
    while (fread(&v, sizeof v, 1, f) == 1) {
        if (v.magic != FACK_VEC_MAGIC) { printf("bad magic\n"); return 2; }
        Rec r; r.v = v; r.re.resize(v.n_re);
        if (v.n_re && fread(r.re.data(), sizeof(fack_re_t), v.n_re, f) != v.n_re) { printf("short file\n"); return 2; }
        const int k = key_combo(v);
        recs[{(int)v.case_id, k}] = r; case_combos[(int)v.case_id].push_back(k); nrec++;
    }
    fclose(f);
    printf("loaded %d OAI records, %zu cases\n", nrec, case_combos.size());

    // ---------------------------------------------------------------- spec oracle vs OAI's F0 LUT and m_CS
    int n_lut = 0;
    for (auto &kv : recs) {
        const fack_vec_t &p = kv.second.v;
        if (p.fmt != 0) continue;
        const int n = p.n_harq, sr = p.n_sr ? p.sr : 0;
        const int b0 = p.combo & 1, b1 = (p.combo >> 1) & 1;   // codebook order
        CHECK((int)p.mcs == spec_f0(n, sr, b0, b1), "OAI F0 m_CS %u != 38.213 (n %d sr %d b %d%d)", p.mcs, n, sr, b0, b1);
        for (int i = 0; i < 4; i++) {   // the LUT the host sends: index = payload & 3 = reverse_bits(o_ACK)
            const int pb0 = n == 1 ? (i & 1) : ((i >> 1) & 1), pb1 = n == 1 ? 0 : (i & 1);
            CHECK((int)((p.lut >> (4 * i)) & 15) == spec_f0(n, sr, pb0, pb1), "LUT[%d]", i);
        }
        n_lut++;
    }
    printf("SPEC F0: %d OAI F0 records match TS 38.213 Tables 9.2.3-3/4, 9.2.5-1/2 (m_CS and the 4-entry LUT)\n", n_lut);

    // ---------------------------------------------------------------- Part A: bit-exact sweep
    Board B;
    int a_cmp = 0, a_ok = 0, a_const = 0, a_dflt = 0, a_first = 0, a_q7 = 0;
    int frames[] = {100, 1023, 0, 517};
    int fi = 0;
    for (auto &cc : case_combos) {
        const int cid = cc.first;
        for (int k : cc.second) {
            const Rec &r = recs[{cid, k}];
            const int sr16 = k & 0x10000;
            const Rec &ph = recs[{cid, sr16}];                 // the all-NACK record = what the host sends
            if (r.v.nsym > 2) {   // a PUCCH longer than 2 symbols (F1) is refused (FMT), nothing is bound
                Board g; g.res_sym = (int)r.v.start;
                const int64_t s_abs = (int64_t)200 * 20 + r.v.slot, s0 = slot_start(s_abs);
                g.jump(s0 - SPS);
                std::vector<Bind> b1 = {{next_tag(), 1, 1, 1, (int)r.v.n_harq - 1, 2}};
                g.send_uci(pack_uci(ph.v, 200, 90, b1)); g.run(16);
                CHECK(g.stw.size() == 2 && ((g.stw[0] >> 34) & 7) == FKV_FMT, "Q7 case %d (fmt %u, L %u) refused", cid, r.v.fmt, r.v.nsym);
                g.jump(s0 + sym_start(r.v.start) - NTA - BIND_LEAD);
                CHECK(g.request(200, (int)r.v.slot, (int)r.v.start) == 0 && g.pcw.empty(), "Q7 case %d: no PUCCH", cid);
                a_q7++;
                continue;
            }
            Opt o; o.frame = frames[fi++ & 3]; o.mode = 0; o.tb_first = (a_cmp & 3) == 1;
            std::vector<uint64_t> sts;
            auto d = bind_once(B, ph, r.v.combo, o, &sts);
            a_cmp++; a_first += o.tb_first;
            bool ok = d.size() == 3 && pucch_equal(d, r, "decoded");
            // status record: sent payload and per-bit sources
            bool stok = sts.size() == 2 && ((sts[0] >> 34) & 7) == FKV_SENT && ((sts[0] >> 37) & 0x7FF) == (r.v.payload_lo & 0x7FF);
            for (unsigned i = 0; stok && i < r.v.n_harq; i++) stok = ((sts[1] >> (3 * i)) & 7) == (((r.v.combo >> i) & 1) ? FKS_ACK : FKS_NACK);
            CHECK(stok, "status record case %d combo %u", cid, r.v.combo);
            a_ok += ok && stok;
            CHECK(ok, "bit-exact (decoded) case %d combo %u", cid, r.v.combo);
            o.mode = 1; o.frame = frames[fi++ & 3];
            d = bind_once(B, ph, r.v.combo, o);
            CHECK(d.size() == 3 && pucch_equal(d, r, "const"), "bit-exact (constants) case %d combo %u", cid, r.v.combo);
            a_const++;
        }
        // no TB result: every bound bit NACK-default -> OAI's all-NACK grid
        const auto &k0 = cc.second.front();
        const Rec &ph = recs[{cid, k0 & 0x10000}];
        if (ph.v.nsym > 2) continue;
        Opt o; o.mode = 2; o.frame = frames[fi++ & 3];
        std::vector<uint64_t> sts;
        auto d = bind_once(B, ph, (1u << ph.v.n_harq) - 1, o, &sts);
        CHECK(d.size() == 3 && pucch_equal(d, ph, "default"), "bit-exact (NACK-default) case %d", cid);
        bool sd = sts.size() == 2;
        for (unsigned i = 0; sd && i < ph.v.n_harq; i++) sd = ((sts[1] >> (3 * i)) & 7) == FKS_DFLT;
        CHECK(sd, "default source codes case %d", cid);
        a_dflt++;
    }
    printf("PART A: %d/%d bound PUCCHs bit-exact with OAI v3.0.0 (%d with the TB result before the UCI entry), %d all-constant, %d NACK-default; "
           "%d F1 records (L > 2) refused (Q7); %d window-base checks (Q8); counters bind %u ack %u nack %u dflt %u const %u\n", a_ok, a_cmp, a_first, a_const, a_dflt,
           a_q7, n_win, (unsigned)B.c[8], (unsigned)B.c[9], (unsigned)B.c[10], (unsigned)B.c[11], (unsigned)B.c[13]);

    // ---------------------------------------------------------------- Part B: timing and identity cases
    // pick representative records: F0 2 bits no SR, F2 with SR + CSI, the common F0 (Msg4, S_b 12)
    int c_f0 = -1, c_f2 = -1, c_m4 = -1;
    for (auto &cc : case_combos) {
        const fack_vec_t &p = recs[{cc.first, cc.second.front()}].v;
        if (c_f0 < 0 && p.fmt == 0 && !p.common && p.n_harq == 2 && p.n_sr == 0) c_f0 = cc.first;
        if (c_f2 < 0 && p.fmt == 2 && p.n_harq == 2 && p.n_sr == 1 && p.csi_bits >= 4) c_f2 = cc.first;
        if (c_m4 < 0 && p.fmt == 0 && p.common) c_m4 = cc.first;
    }
    CHECK(c_f0 >= 0 && c_f2 >= 0 && c_m4 >= 0, "representative cases");
    const Rec &P0 = recs[{c_f0, 0}];
    int nb_cases = 0;
    auto bit_of = [](const std::vector<uint64_t> &d, int pos) { return (int)((d[1] >> pos) & 1); };

    // event at the last visible tick vs one tick later, per bit (bit i is read at t_bind + 1 + i and sees events
    //     written at ticks <= t_bind + i)
    for (int late = 0; late <= 1; late++)
        for (int bi = 0; bi < 2; bi++) {
            Board b; const int frame = 200; const int64_t s_abs = (int64_t)frame * 20 + P0.v.slot, s0 = slot_start((int64_t)s_abs);
            b.jump(s0 - SPS);
            const uint32_t t0 = next_tag(), t1 = next_tag();
            std::vector<Bind> bs = {{t0, 1, 2, 3, 1, 2}, {t1, 1, 2, 4, 0, 2}};
            b.send_uci(pack_uci(P0.v, frame, 1, bs)); b.run(12);
            if (bi == 1) { b.tbev.write(tb_event(t0, 1, 2, 3, false)); b.run(3); }
            if (bi == 0) { b.tbev.write(tb_event(t1, 1, 2, 4, false)); b.run(3); }
            const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
            b.jump(tb - 10);
            b.breq.write(fk32_t((uint32_t)frame | ((uint32_t)P0.v.slot << 10) | (12u << 15))); b.run(5);   // 12: later
            b.breq.write(fk32_t((uint32_t)frame | ((uint32_t)P0.v.slot << 10) | (13u << 15)));
            while (b.T < tb) b.tick();                    // the bind starts at tick tb (t_bind)
            // the event of bit bi must be written at tick tb + bi (visible) or tb + bi + 1 (not)
            const int64_t te = tb + bi + late;
            while (b.T < te) b.tick();
            b.tbev.write(tb_event(bi == 0 ? t0 : t1, 1, 2, bi == 0 ? 3 : 4, false));
            b.run(20);
            CHECK(b.pcw.size() == 3, "B2 no bind");
            if (b.pcw.size() == 3) {
                std::vector<uint64_t> d = {b.pcw[0].second, b.pcw[1].second, b.pcw[2].second};
                const int pos = bi == 0 ? 1 : 0;
                CHECK(bit_of(d, pos) == (late ? 0 : 1), "B2 bit %d event at t_bind+%d: got %d", bi, bi + late, bit_of(d, pos));
                CHECK(bit_of(d, 1 - pos) == 1, "B2 other bit");
            }
            nb_cases++;
        }

    // CRC fail and every failure flag -> NACK decoded; alias -> default; identity mismatch; old epoch
    {
        struct T { const char *nm; int nack, flags, alias, fr_off, sl_off, pid_off, epoch; int exp_bit, exp_code; };
        const T ts[] = {{"crc_ok", 0, 0, 0, 0, 0, 0, 0, 1, FKS_ACK}, {"crc_fail", 1, 0, 0, 0, 0, 0, 0, 0, FKS_NACK},
                        {"stale", 0, 1, 0, 0, 0, 0, 0, 0, FKS_NACK}, {"reject", 0, 2, 0, 0, 0, 0, 0, 0, FKS_NACK},
                        {"abort", 0, 4, 0, 0, 0, 0, 0, 0, FKS_NACK}, {"allzero", 0, 8, 0, 0, 0, 0, 0, 0, FKS_NACK},
                        {"kind", 0, 16, 0, 0, 0, 0, 0, 0, FKS_DFLT}, {"alias+256", 0, 0, 1, 0, 0, 0, 0, 0, FKS_DFLT},
                        {"frame", 0, 0, 0, 1, 0, 0, 0, 0, FKS_IDMM}, {"slot", 0, 0, 0, 0, 1, 0, 0, 0, FKS_IDMM},
                        {"pid", 0, 0, 0, 0, 0, 1, 0, 0, FKS_IDMM}, {"epoch", 0, 0, 0, 0, 0, 0, 1, 0, FKS_DFLT}};
        for (auto &t : ts) {
            Board b; const int frame = 300; const int64_t s_abs = (int64_t)frame * 20 + P0.v.slot, s0 = slot_start((int64_t)s_abs);
            b.jump(s0 - SPS);
            const uint32_t tag = next_tag(), tag1 = next_tag();
            std::vector<Bind> bs = {{tag, 7, 8, 9, 1, 2}, {tag1, 7, 8, 10, 0, 1}};
            b.send_uci(pack_uci(P0.v, frame, 2, bs)); b.run(12);
            uint32_t etag = tag;
            if (t.alias) etag = tag + 256;
            if (t.epoch) etag = (tag & 0xFFFFFF) | 0x02000000;
            b.tbev.write(tb_event(etag, 7 + t.fr_off, 8 + t.sl_off, 9 + t.pid_off, t.nack, t.flags)); b.run(3);
            const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
            b.jump(tb - 5);
            const int np = b.request(frame, P0.v.slot, 13);
            CHECK(np == 1 && b.pcw.size() == 3, "B3 %s no bind", t.nm);
            if (b.pcw.size() == 3) {
                std::vector<uint64_t> d = {b.pcw[0].second, b.pcw[1].second, b.pcw[2].second};
                CHECK(bit_of(d, 1) == t.exp_bit, "B3 %s bit %d", t.nm, bit_of(d, 1));
                CHECK(bit_of(d, 0) == 1, "B3 %s const ACK", t.nm);
                // m_CS from the LUT for the decided payload
                const int li = (int)(d[1] & 3);
                CHECK((int)((d[0] >> 22) & 15) == (int)((P0.v.lut >> (4 * li)) & 15), "B3 %s m_CS", t.nm);
                b.run(6);
                CHECK(b.stw.size() >= 2 && (int)(b.stw[b.stw.size() - 1] & 7) == t.exp_code, "B3 %s source code %d", t.nm, b.stw.empty() ? -1 : (int)(b.stw.back() & 7));
            }
            nb_cases++;
        }
    }

    // late, early, no entry, duplicate, full, format errors, off
    {
        Board b; const int frame = 400; const int64_t s_abs = (int64_t)frame * 20 + P0.v.slot, s0 = slot_start((int64_t)s_abs);
        const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
        b.jump(tb - D_UCI + 2);                                    // arrives inside d_uci of t_b -> LATE
        std::vector<Bind> bs = {{next_tag(), 1, 1, 1, 0, 1}};
        b.send_uci(pack_uci(P0.v, frame, 7, bs)); b.run(12);
        CHECK(b.stw.size() == 2 && ((b.stw[0] >> 34) & 7) == FKV_LATE, "B7 late verdict");
        CHECK(b.request(frame, P0.v.slot, 13) == 0 && ((b.last_answer() >> 21) & 7) == FKR_NONE && b.pcw.empty(), "B7 late -> no PUCCH");
        nb_cases++;
        Board e; e.jump(s0 - 9 * SPS);
        e.send_uci(pack_uci(P0.v, frame, 8, bs)); e.run(12);
        CHECK(e.stw.size() == 2 && ((e.stw[0] >> 34) & 7) == FKV_EARLY, "B8 early verdict");
        nb_cases++;
        Board n; n.jump(tb + 5);
        CHECK(n.request(frame, P0.v.slot, 13) == 0 && ((n.last_answer() >> 21) & 7) == FKR_NONE, "B14 no entry -> 0");
        nb_cases++;
        Board d; d.jump(s0 - SPS);
        d.send_uci(pack_uci(P0.v, frame, 9, bs)); d.send_uci(pack_uci(P0.v, frame, 10, bs)); d.run(30);
        CHECK(d.stw.size() == 2 && ((d.stw[0] >> 34) & 7) == FKV_DUP && ((d.stw[0] >> 19) & 0xFFF) == 10, "B9 dup verdict on the second");
        d.jump(tb);
        CHECK(d.request(frame, P0.v.slot, 13) == 1, "B9 the first is bound");
        nb_cases++;
        Board fu; fu.jump(s0 - 3 * SPS);
        for (int i = 0; i < 5; i++) { fack_vec_t q = P0.v; q.slot = (P0.v.slot + i) % 20; fu.send_uci(pack_uci(q, frame + (P0.v.slot + i) / 20, 20 + i, bs)); }
        fu.run(80);
        CHECK(fu.stw.size() == 2 && ((fu.stw[0] >> 34) & 7) == FKV_FULL, "B10 the 5th is FULL (%zu st words)", fu.stw.size());
        nb_cases++;
        // format errors, each followed by a good message that must still be accepted (parser resync)
        struct FE { const char *nm; int kind; };
        const FE fes[] = {{"type", 0}, {"n_words", 1}, {"tlast_early", 2}, {"no_tlast", 3}, {"src3", 4}, {"pos", 5}, {"S_b", 6},
                          {"res_sym", 7}, {"lut", 8}, {"nb>8", 9}, {"f2_nbit12", 10}, {"one_word", 11}, {"pos_twice", 12},
                          {"off=spslot", 13}, {"off=-spslot-1", 14}};
        for (auto &fe : fes) {
            Board g; g.jump(s0 - SPS);
            auto w = pack_uci(P0.v, frame, 30, bs);
            std::vector<uint64_t> wb = w;
            bool tl = true; int drop = 0;
            switch (fe.kind) {
                case 0: wb[0] = (wb[0] & ~0xFFull) | 0x45; break;
                case 1: wb[0] += 1ull << 8; break;
                case 2: wb.pop_back(); break;
                case 3: tl = false; drop = 1; break;
                case 4: wb[5] |= 3ull << 56; break;
                case 5: wb[5] = (wb[5] & ~(15ull << 52)) | (2ull << 52); break;
                case 6: wb[0] = (wb[0] & ~(15ull << 35)) | (12ull << 35); break;
                case 7: { fack_vec_t q = recs[{c_f0, 0}].v; q.start = 11; wb = pack_uci(q, frame, 30, bs); } break;
                case 8: wb[1] ^= 1ull << 32; break;
                case 9: { std::vector<Bind> nine(9, bs[0]); wb = pack_uci(P0.v, frame, 30, nine); } break;
                case 10: { const fack_vec_t &q2 = recs[{c_f2, 0}].v; wb = pack_uci(q2, frame, 30, bs); wb[2] = (wb[2] & ~(31ull << 29)) | (12ull << 29); } break;
                case 11: wb.resize(1); break;
                case 12: { std::vector<Bind> two = {bs[0], bs[0]}; wb = pack_uci(P0.v, frame, 30, two); } break;
                case 13: wb[1] = (wb[1] & ~0xFFFFFFFFull) | (uint64_t)(uint32_t)SPS; break;
                case 14: wb[1] = (wb[1] & ~0xFFFFFFFFull) | (uint64_t)(uint32_t)(-SPS - 1); break;
            }
            g.send_uci(wb, tl, drop);
            if (fe.kind == 3) { u7w_t x; x.data = 0; x.keep = -1; x.strb = -1; x.last = 1; g.uci.write(x); }   // the next TLAST ends it
            g.run(40);
            const auto good = pack_uci(P0.v, frame, 31, bs);
            g.send_uci(good); g.run(20);
            const bool fmt = g.stw.size() >= 2 && ((g.stw[0] >> 34) & 7) == FKV_FMT;
            CHECK(fmt, "B11 %s -> FMT (st %zu words, verdict %d)", fe.nm, g.stw.size(), g.stw.empty() ? -1 : (int)((g.stw[0] >> 34) & 7));
            g.jump(tb);
            CHECK(g.request(frame, P0.v.slot, 13) == 1, "B11 %s: the next good message is accepted", fe.nm);
            nb_cases++;
        }
        Board o; o.en = 0; o.jump(s0 - SPS);
        o.send_uci(pack_uci(P0.v, frame, 40, bs)); o.run(12);
        CHECK(o.stw.size() == 2 && ((o.stw[0] >> 34) & 7) == FKV_OFF, "B20 off verdict");
        o.jump(tb);
        CHECK(o.request(frame, P0.v.slot, 13) == 0 && ((o.last_answer() >> 21) & 7) == FKR_OFF && o.pcw.empty(), "B20 off answer");
        nb_cases++;
    }

    // request before t_b waits for t_b; request after t_b binds at once. Msg4 (S_b 12). Expiry. Reset. Wrap. 600 events.
    // Output full (afull).
    {
        Board b; const int frame = 500; const int64_t s_abs = (int64_t)frame * 20 + P0.v.slot, s0 = slot_start((int64_t)s_abs);
        const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
        b.jump(s0 - SPS);
        std::vector<Bind> bs = {{next_tag(), 1, 1, 1, 0, 1}};
        b.send_uci(pack_uci(P0.v, frame, 50, bs)); b.run(12);
        b.jump(tb - 3000);
        CHECK(b.request(frame, P0.v.slot, 13) == 1, "B12 early request bound");
        CHECK(!b.pcw.empty() && b.pcw[0].first >= tb && b.pcw[0].first <= tb + 4, "B12 bound at t_b (%lld vs %lld)", b.pcw.empty() ? 0LL : (long long)b.pcw[0].first, (long long)tb);
        nb_cases++;
        Board a; a.jump(s0 - SPS);
        a.send_uci(pack_uci(P0.v, frame, 51, bs)); a.run(12);
        a.jump(tb + 20000);
        const int64_t rq = a.T;
        CHECK(a.request(frame, P0.v.slot, 13) == 1 && a.pcw[0].first <= rq + 4, "B12 late request bound at once");
        a.run(6);
        CHECK(a.stw.size() == 2 && ((a.stw[1] >> 48) & 0xFFFF) >= 20000 / 16 - 1, "B12 bind lateness reported (%llu)", (unsigned long long)((a.stw.empty() ? 0 : a.stw[1] >> 48) & 0xFFFF));
        nb_cases++;
        // Msg4: the common F0 starts at 12
        const Rec &M = recs[{c_m4, 0}];
        Board m; const int64_t ms_abs = (int64_t)frame * 20 + M.v.slot, ms0 = slot_start((int64_t)ms_abs);
        m.jump(ms0 - SPS);
        const uint32_t mt = next_tag();
        std::vector<Bind> mb = {{mt, 3, 4, 0, 0, 2}};
        m.send_uci(pack_uci(M.v, frame, 52, mb)); m.run(12);
        m.tbev.write(tb_event(mt, 3, 4, 0, false)); m.run(3);
        const int64_t mtb = ms0 + sym_start(12) - NTA - BIND_LEAD;
        m.jump(mtb - 100);
        CHECK(m.request(frame, M.v.slot, 12) == 1, "B13 Msg4 bound at symbol 12");
        CHECK(m.request(frame, M.v.slot, 13) == 0, "B13 nothing at 13");
        if (m.pcw.size() == 3) {
            std::vector<uint64_t> d = {m.pcw[0].second, m.pcw[1].second, m.pcw[2].second};
            CHECK(pucch_equal(d, recs[{c_m4, 1}], "msg4"), "B13 Msg4 ACK grid = OAI");
        }
        nb_cases++;
        int c3 = -1, c4 = -1;
        for (auto &cc : case_combos) {
            const fack_vec_t &p = recs[{cc.first, cc.second.front()}].v;
            if (p.fmt == 0 && !p.common && p.n_harq == 1 && p.n_sr == 0 && p.hopping_id == P0.v.hopping_id && p.m0 == P0.v.m0) {
                if (p.slot == 3 && c3 < 0) c3 = cc.first;
                if (p.slot == 4 && c4 < 0) c4 = cc.first;
            }
        }
        CHECK(c3 >= 0 && c4 >= 0, "S3/U4 cases");
        Board su; const int64_t a3 = (int64_t)frame * 20 + 3;
        su.jump(slot_start((int64_t)a3) - SPS);
        const uint32_t g3 = next_tag(), g4 = next_tag();
        su.send_uci(pack_uci(recs[{c3, 0}].v, frame, 53, {{g3, 0, 0, 0, 0, 2}}));
        su.send_uci(pack_uci(recs[{c4, 0}].v, frame, 54, {{g4, 0, 0, 1, 0, 2}})); su.run(30);
        su.tbev.write(tb_event(g3, 0, 0, 0, false)); su.tbev.write(tb_event(g4, 0, 0, 1, true)); su.run(5);
        su.jump(slot_start((int64_t)a3) + sym_start(13) - NTA - BIND_LEAD);
        CHECK(su.request(frame, 3, 12) == 0 && su.request(frame, 3, 13) == 1, "B16 S3 bound");
        su.jump(slot_start((int64_t)a3 + 1) + sym_start(13) - NTA - BIND_LEAD);
        CHECK(su.request(frame, 4, 12) == 0 && su.request(frame, 4, 13) == 1, "B16 U4 bound");
        if (su.pcw.size() == 6) {
            CHECK(pucch_equal({su.pcw[0].second, su.pcw[1].second, su.pcw[2].second}, recs[{c3, 1}], "S3"), "B16 S3 ACK grid");
            CHECK(pucch_equal({su.pcw[3].second, su.pcw[4].second, su.pcw[5].second}, recs[{c4, 0}], "U4"), "B16 U4 NACK grid");
        } else CHECK(false, "B16 %zu pc words", su.pcw.size());
        nb_cases++;
        // expiry: an entry nobody asks for
        Board x; x.jump(s0 - SPS);
        x.send_uci(pack_uci(P0.v, frame, 55, bs)); x.run(12);
        x.jump(tb + SPS - 10); x.run(8);    // up to t_b + 1 slot - 2 ticks
        CHECK(x.stw.empty(), "B15 not expired before t_b + 1 slot (verdict %d)", x.stw.empty() ? -1 : (int)((x.stw[0] >> 34) & 7));
        x.jump(tb + SPS + 10); x.run(20);
        CHECK(x.stw.size() == 2 && ((x.stw[0] >> 34) & 7) == FKV_EXPIRED && x.cnt(16) == 1, "B15 expired");
        CHECK(x.request(frame, P0.v.slot, 13) == 0, "B15 after expiry: none");
        nb_cases++;
        // reset mid-entry: the decoded TB must NOT be ACKed afterwards (ACK table cleared), the entry is gone
        Board r; r.jump(s0 - SPS);
        const uint32_t rt = next_tag();
        std::vector<Bind> rb = {{rt, 1, 1, 1, 0, 2}};
        r.send_uci(pack_uci(P0.v, frame, 56, rb)); r.run(12);
        r.tbev.write(tb_event(rt, 1, 1, 1, false)); r.run(3);
        r.reset();
        r.jump(tb);
        CHECK(r.request(frame, P0.v.slot, 13) == 0, "B17 entry cleared by the reset");
        r.jump(tb + 18 * SPS);
        r.send_uci(pack_uci(P0.v, frame + 1, 57, rb)); r.run(12);   // the same binding again, one frame later
        r.jump(tb + 20 * SPS);
        { const int np = r.request(frame + 1, P0.v.slot, 13);
          CHECK(np == 1 && r.pcw.size() == 3 && ((r.pcw[1].second >> 0) & 1) == 0, "B17 after reset: NACK-default, not ACK (np %d, pc %zu, st %zu v %d)", np, r.pcw.size(), r.stw.size(), r.stw.empty() ? -1 : (int)((r.stw[0] >> 34) & 7)); }
        nb_cases++;
        // wrap: entry in frame 0, now in frame 1023
        Board wr; const int64_t w_abs = 1024LL * 20 + P0.v.slot;   // frame 0 of the next hyperframe
        wr.jump(slot_start((int64_t)w_abs) - 2 * SPS);
        const uint32_t wt = next_tag();
        wr.send_uci(pack_uci(P0.v, 0, 58, {{wt, 1023, 19, 2, 1, 2}})); wr.run(12);
        CHECK(wr.stw.empty(), "B18 accepted across the wrap");
        wr.tbev.write(tb_event(wt, 1023, 19, 2, false)); wr.run(3);
        wr.jump(slot_start((int64_t)w_abs) + sym_start(13) - NTA - BIND_LEAD);
        CHECK(wr.request(0, P0.v.slot, 13) == 1 && wr.pcw.size() == 3 && ((wr.pcw[1].second >> 1) & 1) == 1, "B18 bound across the wrap, ACK");
        nb_cases++;
        // 600 TB events through the 256-entry table
        Board t6; t6.jump(s0 - SPS);
        std::vector<uint32_t> tags;
        for (int i = 0; i < 600; i++) { tags.push_back(next_tag()); t6.tbev.write(tb_event(tags.back(), 2, 2, i & 31, false)); t6.tick(); }
        t6.send_uci(pack_uci(P0.v, frame, 59, {{tags[599], 2, 2, 599 & 31, 1, 2}, {tags[599 - 256], 2, 2, (599 - 256) & 31, 0, 2}})); t6.run(14);
        t6.jump(tb);
        CHECK(t6.request(frame, P0.v.slot, 13) == 1 && t6.pcw.size() == 3 && ((t6.pcw[1].second >> 1) & 1) == 1 && ((t6.pcw[1].second) & 1) == 0,
              "B19 newest ACK, 256-older default");
        t6.run(6);
        CHECK(t6.stw.size() == 2 && ((t6.stw[1] >> 3) & 7) == FKS_DFLT, "B19 overwritten -> default");
        nb_cases++;
        // afull: hold pc / ba / st; nothing is written while held
        Board h; h.jump(s0 - SPS);
        h.send_uci(pack_uci(P0.v, frame, 60, bs)); h.run(12);
        h.jump(tb);
        h.afull = 7;
        h.breq.write(fk32_t((uint32_t)frame | ((uint32_t)P0.v.slot << 10) | (13u << 15)));
        h.run(100);
        CHECK(h.pcw.empty() && h.baw.empty() && h.stw.empty(), "B21 wrote while afull");
        h.afull = 0; h.run(20);
        CHECK(h.pcw.size() == 3 && h.baw.size() == 1 && h.stw.size() == 2 && h.cnt(17) > 0, "B21 completes after release (hold %u)", h.cnt(17));
        nb_cases++;
        // status queue overflow: 6 refusals with st held -> 4 queued, 2 dropped and counted
        Board q; q.jump(s0 - SPS); q.afull = 4;
        for (int i = 0; i < 6; i++) { auto w = pack_uci(P0.v, frame, 70 + i, bs); w[0] = (w[0] & ~0xFFull) | 0x45; q.send_uci(w); }
        q.run(60);
        CHECK(q.stw.empty() && q.cnt(18) == 2, "B22 st drop counted (%u)", q.cnt(18));
        q.afull = 0; q.run(20);
        CHECK(q.stw.size() == 8, "B22 4 queued records delivered (%zu words)", q.stw.size());
        nb_cases++;
    }
    {
        const int frame = 600; const int64_t s_abs = (int64_t)frame * 20 + P0.v.slot, s0 = slot_start((int64_t)s_abs);
        const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
        auto one = [&](Board &b, uint32_t tag, int ev_kind, int en_toggle, int64_t req_at, int afl) -> int {
            b.jump(s0 - SPS);
            if (ev_kind == 1) { b.tbev.write(tb_event(tag, 1, 1, 1, false)); b.tbev.write(tb_event(tag, 1, 1, 1, true)); }
            if (ev_kind == 2) { b.tbev.write(tb_event(tag, 1, 1, 1, true)); b.tbev.write(tb_event(tag, 1, 1, 1, false)); }
            if (ev_kind == 3) b.tbev.write(tb_event(tag, 1, 1, 1, false));
            b.run(4);
            if (en_toggle) { b.en = 0; b.run(2); b.en = 1; b.run(2); }
            b.send_uci(pack_uci(P0.v, frame, 80, {{tag, 1, 1, 1, 1, 2}})); b.run(12);
            b.jump(req_at); b.afull = afl;
            const int np = b.request(frame, P0.v.slot, 13, 40000);
            if (np != 1 || b.pcw.size() != 3) return -1;
            return (int)((b.pcw[1].second >> 1) & 1);
        };
        { Board b; CHECK(one(b, next_tag(), 3, 0, tb, 0) == 1, "R0 control: ACK"); }
        { Board b; CHECK(one(b, next_tag(), 3, 1, tb, 0) == 0, "R8 en 0->1 clears the ACK table"); }
        // the sweep after an en 0 -> 1 edge: an event inside it is dropped (counted), one after it is kept
        for (int after = 0; after <= 1; after++) {
            Board b; const uint32_t t = next_tag(); b.jump(s0 - SPS);
            b.en = 0; b.run(2); b.en = 1; b.run(after ? FK_NT + 4 : 100);
            const unsigned d0 = b.cnt(21);
            b.tbev.write(tb_event(t, 1, 1, 1, false)); b.run(3);
            b.send_uci(pack_uci(P0.v, frame, 82, {{t, 1, 1, 1, 1, 2}})); b.run(12); b.jump(tb);
            CHECK(b.request(frame, P0.v.slot, 13) == 1 && b.pcw.size() == 3 && (int)((b.pcw[1].second >> 1) & 1) == after
                  && b.cnt(21) - d0 == (unsigned)(after ? 0 : 1), "R8s event %s the sweep (bit %d, ev_drop %u)", after ? "after" : "inside",
                  b.pcw.size() == 3 ? (int)((b.pcw[1].second >> 1) & 1) : -1, b.cnt(21) - d0);
            nb_cases++;
        }
        { Board b; CHECK(one(b, next_tag(), 1, 0, tb, 0) == 0, "R11 ok then nack -> NACK"); }
        { Board b; CHECK(one(b, next_tag(), 2, 0, tb, 0) == 0, "R11 nack then ok -> NACK"); }
        { Board b; b.epoch = 2; CHECK(one(b, next_tag(), 3, 0, tb, 0) == 0 && b.cnt(21) == 1, "R8 event of another epoch dropped (%u)", b.cnt(21)); }
        { Board b; b.epoch = 1; const uint32_t t = next_tag(); b.jump(s0 - SPS); b.tbev.write(tb_event(t, 1, 1, 1, false)); b.run(3);
          b.epoch = 2;   // the host's resync bumped the epoch after the record: an old-epoch tag is never ACKed
          b.send_uci(pack_uci(P0.v, frame, 81, {{t, 1, 1, 1, 1, 2}})); b.run(12); b.jump(tb);
          CHECK(b.request(frame, P0.v.slot, 13) == 1 && b.pcw.size() == 3 && ((b.pcw[1].second >> 1) & 1) == 0, "R8 bound tag of an old epoch -> NACK"); }
        { Board b; const int r = one(b, next_tag(), 3, 0, tb - W_MAX - 100, 0);
          CHECK(r == -1 && ((b.last_answer() >> 21) & 7) == FKR_EARLYREQ && b.cnt(20) == 1, "R4 request more than w_max before t_b -> 0"); }
        { Board b; const int r = one(b, next_tag(), 3, 0, tb - W_MAX + 100, 0);
          CHECK(r == 1 && b.pcw[0].first >= tb, "R4 request inside w_max waits for t_b"); }
        { Board b; const int r = one(b, next_tag(), 3, 0, tb, 4);
          CHECK(r == 1 && b.stw.empty(), "R3 st held: the bind still completes (pc %zu)", b.pcw.size());
          b.afull = 0; b.run(10); CHECK(b.stw.size() == 2, "R3 status record delivered later"); }
        nb_cases += 10;
    }
    printf("PART B: %d timing / identity / format / reset / back-pressure cases\n", nb_cases);
    // ---------------------------------------------------------------- Part C: the held request. The composer reads a
    // PUCCH-only slot out right after composing it (up to the UL job's lead before air), i.e. It asks for symbol l BEFORE
    // the host's UCI_JOB exists. An entry arriving meanwhile is handled as at intake.
    int nc_cases = 0;
    struct CBoard : Board { CBoard() { w_max = 737280; } };
    {
        auto send_req = [](Board &b, int fr, int sl, int l) { b.breq.write(fk32_t((uint32_t)fr | ((uint32_t)sl << 10) | ((uint32_t)l << 15))); };
        auto wait_ans = [](Board &b, size_t n0, int maxw) { for (int i = 0; i < maxw && b.baw.size() == n0; i++) b.tick(); return b.baw.size() > n0; };
        auto rsn = [](uint64_t a) { return (int)((a >> 21) & 7); };
        auto npd = [](uint64_t a) { return (int)((a >> 19) & 3); };
        auto held = [](const Board &b) { return (((unsigned)b.c[19] >> 21) & 1) == 1; };   // state [21]
        // one PUCCH through the hold, bit-exact with OAI. first_l = the composer's first request (res_sym); the
        // request is held, the UCI_JOB and the TB results arrive ~1 ms before air, the PUCCH is bound at t_b; every later
        // symbol's request is held until its own t_h and answered 0
        auto hold_once = [&](Board &B, const Rec &ph, unsigned combo, int frame, int first_l, const char *nm, bool tb_late) -> std::vector<uint64_t> {
            const fack_vec_t &p = ph.v; const int n = (int)p.n_harq;
            int64_t s_abs = B.T / SPS + 6;
            const int64_t want = (int64_t)(frame % 1024) * 20 + p.slot;
            s_abs += ((want - s_abs) % 20480 + 20480) % 20480;
            const int64_t s0 = slot_start(s_abs);
            const int fr = (int)((s_abs / 20) % 1024), sl = (int)(s_abs % 20);
            const int64_t tb = s0 + sym_start(p.start) - NTA - BIND_LEAD;
            B.jump(s0 - 4 * SPS);                  // the read-out comes 2 ms before air: no entry yet
            const size_t a0 = B.baw.size(), pc0 = B.pcw.size(); const unsigned wb0 = B.cnt(22), rn0 = B.cnt(15);
            send_req(B, fr, sl, first_l); B.run(40);
            CHECK(B.baw.size() == a0 && held(B), "H1 %s: request %d held without an entry (answers %zu)", nm, first_l, B.baw.size() - a0);
            std::vector<Bind> bs; std::vector<uint64_t> evs;
            for (int i = 0; i < n; i++) {
                const int bit = (combo >> i) & 1; const uint32_t tag = next_tag();
                const int pfr = (int)(((s_abs - 2) / 20) % 1024), psl = (int)((s_abs - 2) % 20), pid = (i * 7 + 1) & 31;
                bs.push_back(Bind{tag, pfr, psl, pid, n - 1 - i, 2}); evs.push_back(tb_event(tag, pfr, psl, pid, !bit));
            }
            const auto w = pack_uci(p, fr, 90 + (int)combo, bs);
            B.jump(s0 - 2 * SPS - 18000);          // the UCI_JOB: ~1.15 ms before air, while the request is held
            B.send_uci(w); B.run((int)w.size() + 8);
            if (!tb_late) { for (auto e : evs) B.tbev.write(e); B.run(4 + n); }
            if (first_l < (int)p.start) {          // the entry starts later: answered at once, then the composer asks on
                CHECK(B.baw.size() == a0 + 1 && npd(B.last_answer()) == 0 && rsn(B.last_answer()) == FKR_LATER && !held(B),
                      "H1 %s: held request %d answered 'later' once the entry is there (%zu answers, reason %d)", nm, first_l, B.baw.size() - a0, rsn(B.last_answer()));
                for (int l = first_l + 1; l < (int)p.start; l++) CHECK(B.request(fr, sl, l) == 0, "H1 %s: l %d", nm, l);
                send_req(B, fr, sl, p.start); B.run(20);
            }
            CHECK(B.pcw.size() == pc0, "H1 %s: bound before t_b", nm);
            B.jump(tb - 30);
            const size_t a1 = B.baw.size();
            if (tb_late) { while (B.T < tb + 40) B.tick(); for (auto e : evs) B.tbev.write(e); }
            CHECK(wait_ans(B, a1, 400) && npd(B.last_answer()) == 1, "H1 %s: bound (answer %016llx)", nm, (unsigned long long)B.last_answer());
            std::vector<uint64_t> out;
            if (B.pcw.size() >= pc0 + 3) {
                for (size_t i = pc0; i < pc0 + 3; i++) out.push_back(B.pcw[i].second);
                CHECK(B.pcw[pc0].first >= tb && B.pcw[pc0].first <= tb + 4 + n, "H1 %s: bound at t_b (%lld vs %lld)", nm, (long long)B.pcw[pc0].first, (long long)tb);
                CHECK(window_ok(out, B.last_answer(), p), "H1 %s: Q8 window bases", nm);
            }
            CHECK(B.cnt(22) - wb0 == (first_l == (int)p.start ? 1u : 0u), "H1 %s: n_wait_bind %u", nm, B.cnt(22) - wb0);
            for (int l = p.start + 1; l <= 13; l++) {   // e.g. Msg4 at 12: symbol 13's request is held until its t_h
                const int64_t th = s0 + sym_start(l) - B.t_adv - BIND_LEAD;
                const size_t a2 = B.baw.size(); send_req(B, fr, sl, l);
                CHECK(wait_ans(B, a2, 3 * SPS) && npd(B.last_answer()) == 0 && rsn(B.last_answer()) == FKR_NONE
                      && B.baw.back().first >= th && B.baw.back().first <= th + 3, "H1 %s: l %d after the PUCCH: 0 at t_h (%lld vs %lld)", nm, l,
                      B.baw.empty() ? -1LL : (long long)B.baw.back().first, (long long)th);
            }
            CHECK(B.cnt(15) - rn0 == (unsigned)(first_l < (int)p.start) + (unsigned)(13 - p.start) + (unsigned)((int)p.start - 1 - first_l > 0 ? (int)p.start - 1 - first_l : 0),
                  "H1 %s: req_none %u", nm, B.cnt(15) - rn0);
            B.run(8);
            return out;
        };
        // S_b 13 (F0, 2 bits), the composer asks for 12 first: every ACK combination bit-exact
        for (int cmb = 0; cmb < 4; cmb++) {
            CBoard b; auto d = hold_once(b, P0, (unsigned)cmb, 700 + cmb, 12, "F0 S_b 13 from 12", false);
            CHECK(d.size() == 3 && pucch_equal(d, recs[{c_f0, cmb}], "hold F0"), "H1a bit-exact combo %d", cmb);
            nc_cases++;
        }
        // the same PUCCH with res_sym 13: the request for S_b itself is held and picks up the entry (n_wait_bind)
        for (int cmb = 0; cmb < 4; cmb++) {
            CBoard b; b.res_sym = 13; auto d = hold_once(b, P0, (unsigned)cmb, 710 + cmb, 13, "F0 S_b 13 held at 13", false);
            CHECK(d.size() == 3 && pucch_equal(d, recs[{c_f0, cmb}], "hold F0 13"), "H1b bit-exact combo %d", cmb);
            nc_cases++;
        }
        // Msg4: the request for 12 is held, picks up the entry, symbol 13 waits for its t_h
        {   const Rec &M4 = recs[{c_m4, 0}];
            for (int cmb = 0; cmb < 2; cmb++) {
                CBoard b; auto d = hold_once(b, M4, (unsigned)cmb, 720 + cmb, 12, "Msg4 F0 12-13", false);
                CHECK(d.size() == 3 && pucch_equal(d, recs[{c_m4, cmb}], "hold msg4"), "H1c Msg4 bit-exact combo %d", cmb);
                nc_cases++;
            } }
        // F2 with SR + CSI (the PUCCH-only F2 slot of the chain), held at 12 and at 13
        {   const Rec &F2 = recs[{c_f2, 0}];
            for (int first = 12; first <= 13; first++)
                for (int cmb : {1, 2}) {
                    CBoard b; b.res_sym = first;
                    const int sr16 = case_combos[c_f2].front() & 0x10000;
                    const Rec &ph = recs[{c_f2, sr16}];
                    auto d = hold_once(b, ph, (unsigned)cmb, 730 + first * 3 + cmb, first, "F2", false);
                    CHECK(d.size() == 3 && pucch_equal(d, recs[{c_f2, cmb | sr16}], "hold F2"), "H1d F2 bit-exact first %d combo %d", first, cmb);
                    nc_cases++;
                }
            (void)F2; }
        // held, entry picked up, the TB results come only after t_b -> NACK-default (the source codes say so)
        {   CBoard b; b.res_sym = 13; const size_t s0n = b.stw.size();
            auto d = hold_once(b, P0, 3u, 740, 13, "TB after t_b", true);
            CHECK(d.size() == 3 && pucch_equal(d, recs[{c_f0, 0}], "hold dflt"), "H1e NACK-default grid = OAI all-NACK");
            CHECK(b.stw.size() >= s0n + 2 && ((b.stw[s0n + 1] & 7) == FKS_DFLT) && (((b.stw[s0n + 1] >> 3) & 7) == FKS_DFLT), "H1e source codes NACK-default");
            nc_cases++; }
        // no entry at all: answered 0 (reason 1) exactly at t_h, never before; t_adv 1600 / 0 / 5000, symbols 12 / 13
        for (int ta : {NTA, 0, 5000})
            for (int l = 12; l <= 13; l++) {
                CBoard b; b.t_adv = ta; const int frame = 750; const int64_t s_abs = (int64_t)frame * 20 + 7, s0 = slot_start(s_abs);
                const int64_t th = s0 + sym_start(l) - ta - BIND_LEAD;
                b.jump(s0 - 3 * SPS); send_req(b, frame, 7, l); b.run(40);
                const bool h0 = b.baw.empty() && held(b);
                b.jump(th - 40); const bool h1 = b.baw.empty();
                wait_ans(b, 0, 200);
                CHECK(h0 && h1 && b.baw.size() == 1 && b.baw[0].first >= th && b.baw[0].first <= th + 3 && npd(b.baw[0].second) == 0
                      && rsn(b.baw[0].second) == FKR_NONE && b.cnt(15) == 1 && b.cnt(20) == 0 && !held(b),
                      "H2 t_adv %d l %d: answered 0 at t_h (%lld vs %lld, held %d/%d)", ta, l, b.baw.empty() ? -1LL : (long long)b.baw[0].first, (long long)th, h0, h1);
                // the next request (a later slot) works as before: a request after its t_h is answered within 3 ticks
                b.jump(th + SPS + 100); const int64_t rq = b.T; send_req(b, frame, 8, l); wait_ans(b, 1, 50);
                CHECK(b.baw.size() == 2 && b.baw[1].first <= rq + 3 && rsn(b.baw[1].second) == FKR_NONE, "H2 t_adv %d l %d: a request after t_h answered at once", ta, l);
                nc_cases++;
            }
        // the hold bound: t_h more than 16 slots ahead -> reason 4 at once; 15 slots ahead -> held to t_h (w_max 12288:
        // the entry path's guard does not apply to holds)
        for (int inside = 0; inside <= 1; inside++) {
            Board b; b.w_max = 12288; const int frame = 760; const int64_t s0 = slot_start((int64_t)frame * 20 + 9);
            const int64_t th = s0 + sym_start(13) - NTA - BIND_LEAD;
            b.jump(s0 - (inside ? 15 : 17) * SPS - 100); const int64_t rq = b.T;
            send_req(b, frame, 9, 13); b.run(40);
            if (inside) { const bool h0 = b.baw.empty() && held(b); b.jump(th - 30); wait_ans(b, 0, 100);
                          CHECK(h0 && b.baw.size() == 1 && b.baw[0].first >= th && b.baw[0].first <= th + 3 && rsn(b.baw[0].second) == FKR_NONE && b.cnt(20) == 0,
                                "H3 15 slots ahead: held to t_h (%lld vs %lld)", b.baw.empty() ? -1LL : (long long)b.baw[0].first, (long long)th); }
            else CHECK(b.baw.size() == 1 && b.baw[0].first <= rq + 4 && rsn(b.baw[0].second) == FKR_EARLYREQ && b.cnt(20) == 1,
                       "H3 17 slots ahead: reason 4 at once (tick %lld, request %lld)", b.baw.empty() ? -1LL : (long long)b.baw[0].first, (long long)rq);
            nc_cases++;
        }
        // bind_lead 122880 (2 slots: t_h two slots before the symbol, the normalisation takes 2 steps), symbols 0 / 12 / 13;
        // the same in frame 0 slot 0 (t_h in frame 1023 of the previous hyperframe: the normalisation wraps the slot)
        for (int wrapc = 0; wrapc <= 1; wrapc++)
            for (int l : {0, 12, 13}) {
                Board b; b.bl = 122880; const int64_t s_abs = wrapc ? 1024LL * 20 : (int64_t)770 * 20 + 11, s0 = slot_start(s_abs);
                const int fr = (int)((s_abs / 20) % 1024), sl = (int)(s_abs % 20);
                const int64_t th = s0 + sym_start(l) - NTA - 122880;
                b.jump(s0 - 6 * SPS); send_req(b, fr, sl, l); b.run(40);
                const bool h0 = b.baw.empty() && held(b);
                b.jump(th - 30); wait_ans(b, 0, 100);
                CHECK(h0 && b.baw.size() == 1 && b.baw[0].first >= th && b.baw[0].first <= th + 3 && rsn(b.baw[0].second) == FKR_NONE,
                      "H2%c bind_lead 122880 l %d: answered 0 at t_h (%lld vs %lld)", wrapc ? 'c' : 'b', l, b.baw.empty() ? -1LL : (long long)b.baw[0].first, (long long)th);
                // a request after t_h: answered 3 ticks + the normalisation steps after it (intake, steps, closing step, decision, ba)
                const int tt0 = sym_start(l) - NTA - 122880, steps = tt0 < 0 ? (-tt0 + SPS - 1) / SPS : 0;
                b.jump(th + SPS + 10); const int64_t rq = b.T; send_req(b, (int)(((s_abs + 1) / 20) % 1024), (int)((s_abs + 1) % 20), l); wait_ans(b, 1, 50);
                CHECK(b.baw.size() == 2 && b.baw[1].first == rq + 3 + steps, "H2%c l %d: a request after t_h answered (%lld, request %lld)", wrapc ? 'c' : 'b', l,
                      b.baw.size() < 2 ? -1LL : (long long)b.baw[1].first, (long long)rq);
                nc_cases++;
            }
        // t_adv larger than the real advance (t_h = t_b - 3000): an entry that comes after t_h but in time for its t_b
        // is accepted, but the request has gone: no PUCCH, the entry expires (counted). The cost of a too large t_adv.
        {   CBoard b; b.t_adv = NTA + 3000; b.res_sym = 13; const int frame = 770; const int64_t s0 = slot_start((int64_t)frame * 20 + P0.v.slot);
            const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD, th = tb - 3000;
            b.jump(s0 - 3 * SPS); send_req(b, frame, P0.v.slot, 13); b.run(20);
            b.jump(th - 20); wait_ans(b, 0, 100);
            CHECK(b.baw.size() == 1 && b.baw[0].first >= th && b.baw[0].first <= th + 3 && npd(b.baw[0].second) == 0, "H4 answered 0 at t_h");
            b.jump(th + 500); b.send_uci(pack_uci(P0.v, frame, 95, {{next_tag(), 1, 1, 1, 0, 1}})); b.run(20);
            CHECK(b.stw.empty() && b.pcw.empty(), "H4 entry accepted, nothing bound");
            b.jump(tb + SPS + 10); b.run(20);
            CHECK(b.stw.size() == 2 && ((b.stw[0] >> 34) & 7) == FKV_EXPIRED && b.pcw.empty(), "H4 the entry expires (st %zu)", b.stw.size());
            nc_cases++; }
        // FAB_RST UL during a hold: the held request is gone (no answer, ever); the next request works
        {   CBoard b; const int frame = 780; const int64_t s0 = slot_start((int64_t)frame * 20 + 5);
            const int64_t th = s0 + sym_start(13) - NTA - BIND_LEAD;
            b.jump(s0 - 3 * SPS); send_req(b, frame, 5, 13); b.run(20);
            const bool h0 = held(b);
            b.reset();
            b.jump(th + 10); b.run(50);
            CHECK(h0 && b.baw.empty() && !held(b), "H5 no answer for a request held across a reset (%zu)", b.baw.size());
            send_req(b, frame, 6, 13); b.run(10);
            b.jump(th + SPS - 20); wait_ans(b, 0, 100);
            CHECK(b.baw.size() == 1 && b.baw[0].first >= th + SPS && b.baw[0].first <= th + SPS + 3, "H5 the next request is held to its t_h");
            nc_cases++; }
        // two consecutive PUCCH-only slots: both read out before their UCI_JOBs; both bound at their t_b with the right
        // bits
        {   int c3 = -1, c4 = -1;
            for (auto &cc : case_combos) {
                const fack_vec_t &p = recs[{cc.first, cc.second.front()}].v;
                if (p.fmt == 0 && !p.common && p.n_harq == 1 && p.n_sr == 0 && p.hopping_id == P0.v.hopping_id && p.m0 == P0.v.m0) {
                    if (p.slot == 3 && c3 < 0) c3 = cc.first;
                    if (p.slot == 4 && c4 < 0) c4 = cc.first;
                }
            }
            CHECK((c3 >= 0 && c4 >= 0 && recs[std::make_pair(c3, 0)].v.start == 13 && recs[std::make_pair(c4, 0)].v.start == 13), "H6 S3/U4 cases");
            CBoard b; const int frame = 790; const int64_t a3 = (int64_t)frame * 20 + 3;
            const int64_t tb3 = slot_start(a3) + sym_start(13) - NTA - BIND_LEAD, tb4 = tb3 + SPS;
            b.jump(slot_start(a3) - 4 * SPS);
            send_req(b, frame, 3, 12); b.run(30);
            CHECK(b.baw.empty() && held(b), "H6 S3 request held");
            const uint32_t g3 = next_tag(), g4 = next_tag();
            b.jump(slot_start(a3) - 2 * SPS - 18000);
            b.send_uci(pack_uci(recs[{c3, 0}].v, frame, 96, {{g3, 0, 0, 0, 0, 2}})); b.run(16);
            b.send_uci(pack_uci(recs[{c4, 0}].v, frame, 97, {{g4, 0, 0, 1, 0, 2}})); b.run(16);
            b.tbev.write(tb_event(g3, 0, 0, 0, false)); b.tbev.write(tb_event(g4, 0, 0, 1, true)); b.run(6);
            CHECK(b.baw.size() == 1 && rsn(b.baw[0].second) == FKR_LATER, "H6 S3 symbol 12: 'later' once the entry is there");
            CHECK(b.request(frame, 3, 13, 4 * SPS) == 1 && b.pcw.size() == 3 && b.pcw[0].first >= tb3 && b.pcw[0].first <= tb3 + 4, "H6 S3 bound at t_b");
            // the composer moves on to at once (the next bank): 12 -> 'later', 13 waits for t_b
            CHECK(b.request(frame, 4, 12, 100) == 0 && rsn(b.last_answer()) == FKR_LATER, "H6 U4 symbol 12 'later'");
            CHECK(b.request(frame, 4, 13, 4 * SPS) == 1 && b.pcw.size() == 6 && b.pcw[3].first >= tb4 && b.pcw[3].first <= tb4 + 4, "H6 U4 bound at its t_b");
            if (b.pcw.size() == 6) {
                CHECK(pucch_equal({b.pcw[0].second, b.pcw[1].second, b.pcw[2].second}, recs[{c3, 1}], "H6 S3"), "H6 S3 ACK grid = OAI");
                CHECK(pucch_equal({b.pcw[3].second, b.pcw[4].second, b.pcw[5].second}, recs[{c4, 0}], "H6 U4"), "H6 U4 NACK grid = OAI");
            }
            nc_cases++; }
        // a hold across the frame wrap (now in frame 1023, the request for frame 0); en 0 during a hold -> 'off'
        {   CBoard b; b.res_sym = 13; const int64_t s_abs = 1024LL * 20 + 1, s0 = slot_start(s_abs);
            const int64_t tb = s0 + sym_start(13) - NTA - BIND_LEAD;
            b.jump(s0 - 4 * SPS); send_req(b, 0, 1, 13); b.run(20);
            CHECK(b.baw.empty() && held(b) && ((b.now() >> 21) & 1023) == 1023, "H7 held in frame 1023");
            fack_vec_t q = P0.v; q.slot = 1; const uint32_t t = next_tag();
            b.jump(s0 - 2 * SPS - 18000);
            b.send_uci(pack_uci(q, 0, 98, {{t, 1023, 19, 4, 1, 2}, {next_tag(), 1023, 19, 5, 0, 0}})); b.run(16);
            b.tbev.write(tb_event(t, 1023, 19, 4, false)); b.run(4);
            b.jump(tb - 20); wait_ans(b, 0, 200);
            CHECK(b.baw.size() == 1 && npd(b.baw[0].second) == 1 && b.pcw.size() == 3 && b.pcw[0].first >= tb && ((b.pcw[1].second >> 1) & 3) == 1
                  && b.cnt(22) == 1, "H7 bound across the wrap, ACK + const NACK");
            nc_cases++; }
        {   CBoard b; const int frame = 800; const int64_t s0 = slot_start((int64_t)frame * 20 + 2);
            b.jump(s0 - 3 * SPS); send_req(b, frame, 2, 13); b.run(20);
            const bool h0 = held(b);
            b.en = 0; wait_ans(b, 0, 10);
            CHECK(h0 && b.baw.size() == 1 && rsn(b.baw[0].second) == FKR_OFF && npd(b.baw[0].second) == 0, "H8 en 0 during a hold: 'off'");
            nc_cases++; }
    }
    printf("PART C (0.6 hold, Q17): %d cases\n", nc_cases);

    printf("TB_FACK %s: %d checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
    return fails ? 1 : 0;
}
