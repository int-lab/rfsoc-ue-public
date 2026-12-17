// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_jobdmx.cpp: Test of ue_jobdmx with the messages in data/jobdmx.
// l_stg empty, jd_scnt 0 tb_ue_jobdmx <stim dir> stg the same scenario with UL_STAGE frames (jd_lane_gen.py stg): lane
//   l_stg, afull b6
//                               dead = state b21, counters jd_scnt (exp_cnt lane 5); l_uci empty, jd_ucnt 0; Checks
//  1. l_uci, l_ul, l_pd words + TLAST bit for bit against the generator; l_pc, l_ms, l_rp stay empty
//  2. Every counter (jd_cnt common + 4 lanes, jd_ucnt), the reset pulses (rst_o rising edges);
//  3. rules: no l_uci word in a call whose lane_afull b5 is 1; no l_uci word in a call that starts with the UL reset
//     pulse (rst_o b3) high; state b20 (UCI dead) seen during the watchdog case and 0 at the end;
//  4. consumer model (what ue_fack + the CDC FIFO on rstn_ul would see): words collect into a message until TLAST; a
//     rising UL reset pulse discards the words since the last TLAST (FIFO + ue_fack reset). Each TLAST group is valid
//     (h0 [7:0] 0x46, nb <= 8, n_words = 4 + nb = group length - 1) or a fragment; counts must equal the generator's.
// Prints JD_UCI PASS / FAIL.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <map>
#include "ue_u9msg.h"
#include "ue3_common.h"

void ue_rxp(hls::stream<pkt128_t> &in, ap_uint<48> board_mac, ap_uint<32> board_ip, ap_uint<16> board_port,
            ap_uint<11> re_half, ap_uint<1> test_mode, ap_uint<130> &pw, ap_uint<130> &rw, ap_uint<137> &rg,
            ap_uint<81> &arp, ap_uint<16> &bad16, ap_uint<32> &rx_re_ul, ap_uint<32> &rx_reg,
            ap_uint<32> &rx_frames, ap_uint<32> &rx_tx_iq, ap_uint<32> &rx_bad_len, ap_uint<32> &rx_keepalive,
            ap_uint<32> &rx_arp, ap_uint<32> &rx_other, ap_uint<32> &cycles,
            hls::stream<u9_j128_t> &job, ap_uint<1> job_afull, ap_uint<32> &rx_job, ap_uint<32> &rx_job_drop);
void ue_jobdmx(hls::stream<u9_j128_t> &in, ap_uint<1> grid_v, ap_uint<8> slot_g,
               hls::stream<u9_b64_t> &l_pd, hls::stream<u9_b32_t> &l_pc, hls::stream<u9_b64_t> &l_ul,
               hls::stream<u9_b64_t> &l_ms, hls::stream<u9_b64_t> &l_rp, hls::stream<u9_b64_t> &l_uci,
               hls::stream<u9_b64_t> &l_stg,
               ap_uint<5> &fab_en, ap_uint<6> &rst_o, ap_uint<1> &replay_mode, ap_uint<64> &ul_ts,
               ap_uint<32> &stats_ctl, ap_uint<960> &jd_cnt, ap_uint<32> wd_lim, ap_uint<32> srst_seq,
               ap_uint<32> &state, ap_uint<7> lane_afull, ap_uint<192> &jd_ucnt, ap_uint<192> &jd_scnt);

static std::vector<unsigned char> slurp(const std::string &p) { std::ifstream f(p, std::ios::binary); return std::vector<unsigned char>((std::istreambuf_iterator<char>(f)), {}); }
struct W { unsigned long long w; bool last; };
static std::vector<W> rdexp(const std::string &p) {
    std::vector<unsigned char> b = slurp(p); std::vector<W> v; if (b.size() < 4) return v;
    unsigned n; memcpy(&n, &b[0], 4);
    for (unsigned i = 0; i < n; i++) { W w; memcpy(&w.w, &b[4 + 9 * i], 8); w.last = b[4 + 9 * i + 8]; v.push_back(w); }
    return v;
}
static long cmp_lane(const char *nm, const std::vector<W> &got, const std::vector<W> &ex) {
    size_t n = got.size() < ex.size() ? got.size() : ex.size(); long nd = 0, first = -1;
    for (size_t i = 0; i < n; i++) if (got[i].w != ex[i].w || got[i].last != ex[i].last) { nd++; if (first < 0) first = i; }
    bool bad = nd || got.size() != ex.size();
    printf("  lane %s: %zu words (expected %zu), %ld differ", nm, got.size(), ex.size(), nd);
    if (first >= 0) printf(", first at %ld: got %016llx/%d exp %016llx/%d", first, got[first].w, got[first].last, ex[first].w, ex[first].last);
    printf(" %s\n", bad ? "<-- MISMATCH" : "ok");
    return bad ? 1 : 0;
}

int main(int argc, char **argv) {
    std::string D = argc > 1 ? argv[1] : "jobdmx";
    const bool STG = argc > 2 && std::string(argv[2]) == "stg";
    const int AFB = STG ? 0x40 : 0x20, DEADB = STG ? 21 : 20;
    std::vector<unsigned char> in = slurp(D + "/uci_in.bin");
    std::map<std::string, long> ec; std::vector<int> rst_ev; long wd_lim = 3000;
    { std::ifstream f(D + "/exp_cnt.txt"); std::string ln;
      while (std::getline(f, ln)) { std::istringstream s(ln); std::string k; s >> k;
        if (k == "rst_events") { int x; while (s >> x) rst_ev.push_back(x); } else if (k == "wd_lim") s >> wd_lim; else { long v; s >> v; ec[k] = v; } } }
    long bad = 0;
    hls::stream<pkt128_t> rin; hls::stream<u9_j128_t> jq;
    hls::stream<u9_b64_t> l_pd, l_ul, l_ms, l_rp, l_uc0, l_sg0; hls::stream<u9_b32_t> l_pc;
    hls::stream<u9_b64_t> &l_uc = STG ? l_sg0 : l_uc0, &l_oth = STG ? l_uc0 : l_sg0;   // the lane under test / the other one
    long oth_words = 0;
    std::vector<W> got[6];
    ap_uint<130> pw, rw; ap_uint<137> rg; ap_uint<81> arp; ap_uint<16> b16; ap_uint<32> rc[12];
    ap_uint<5> fen; ap_uint<6> rst = 0; ap_uint<1> rpm; ap_uint<64> ults; ap_uint<32> stc, jst = 0; ap_uint<960> jc; ap_uint<192> ju_u, ju_s; ap_uint<192> &ju = STG ? ju_s : ju_u, &ju_oth = STG ? ju_u : ju_s;
    std::vector<int> rst_seen; int rst_prev = 0;
    int base = 0;                                   // lane_afull base mask (S entries)
    long uwords = 0;                                // l_uci words so far
    struct Trig { long k, hold, bump; }; std::vector<Trig> trig; long hold_left = 0, bump_in = -1;
    int grid_v = 0, slot_g = 0;
    long v_af = 0, v_rst = 0, dead_seen = 0;
    std::vector<W> cur; long m_valid = 0, m_frag = 0, m_flushed = 0;
    auto d8 = [&]() {
        const int af = base | (hold_left != 0 ? AFB : 0);
        const bool rst_hi = (int)rst & 0x8;
        ue_jobdmx(jq, grid_v, slot_g, l_pd, l_pc, l_ul, l_ms, l_rp, l_uc0, l_sg0, fen, rst, rpm, ults, stc, jc, wd_lim, 0, jst, af, ju_u, ju_s);
        while (!l_oth.empty()) { l_oth.read(); oth_words++; }
        if (hold_left > 0 && hold_left != 0x7FFFFFFFL) hold_left--;
        if (bump_in > 0 && --bump_in == 0) { slot_g = (slot_g + 1) & 255; bump_in = -1; }
        int r = (int)rst; if (r && !rst_prev) rst_seen.push_back(r);
        if (((unsigned)jst >> DEADB) & 1) dead_seen++;
        while (!l_pd.empty()) { u9_b64_t x = l_pd.read(); got[0].push_back({(unsigned long long)x.data, (bool)x.last}); }
        while (!l_pc.empty()) { u9_b32_t x = l_pc.read(); got[1].push_back({(unsigned long long)x.data, (bool)x.last}); }
        while (!l_ul.empty()) { u9_b64_t x = l_ul.read(); got[2].push_back({(unsigned long long)x.data, (bool)x.last}); }
        while (!l_ms.empty()) { u9_b64_t x = l_ms.read(); got[3].push_back({(unsigned long long)x.data, (bool)x.last}); }
        while (!l_rp.empty()) { u9_b64_t x = l_rp.read(); got[4].push_back({(unsigned long long)x.data, (bool)x.last}); }
        int nuc = 0;
        while (!l_uc.empty()) {
            u9_b64_t x = l_uc.read(); W w{(unsigned long long)x.data, (bool)x.last}; got[5].push_back(w); nuc++; uwords++;
            cur.push_back(w);
            if (w.last) {
                const unsigned long long h0 = cur[0].w; const unsigned nb = (h0 >> 16) & 15, nw = (h0 >> 8) & 255;
                const bool v = STG ? ((h0 & 255) == 0x47 && cur.size() == (h0 >> 40))
                                   : ((h0 & 255) == 0x46 && nb <= 8 && nw == 4 + nb && cur.size() == nw + 1);
                if (v) m_valid++; else m_frag++;
                cur.clear();
            }
        }
        if (nuc && (af & AFB)) { v_af++; if (v_af < 4) printf("  RULE: %d words of the lane under test written while its lane_afull bit = 1\n", nuc); }
        if (nuc && rst_hi) { v_rst++; if (v_rst < 4) printf("  RULE: %d words of the lane under test written during the UL reset pulse\n", nuc); }
        if ((r & 0x8) && !(rst_prev & 0x8)) { m_flushed += cur.size(); cur.clear(); }      // FIFO + ue_fack reset
        rst_prev = r;
        // triggers (in order): the next one arms once l_uci has carried k words
        if (!trig.empty() && uwords >= trig[0].k) {
            hold_left = trig[0].hold == 0xFFFFFFFFL ? 0x7FFFFFFFL : trig[0].hold;
            if (trig[0].bump != 0xFFFFFFFFL) bump_in = trig[0].bump;
            trig.erase(trig.begin());
        }
    };
    double credit = 0; size_t o = 0; long idle = 0; std::vector<unsigned char> fr; size_t fo = 0; int tail = 0;
    int barrier = 0; int b_kind = 0, b_val = 0; int quiet = 0;     // b_kind: 1 S, 2 G, 3 B
    while (true) {
        if (barrier) {
            if (jq.empty() && rin.empty() && ((unsigned)jst & 7) == 0) quiet++; else quiet = 0;
            if (quiet >= 8) {
                if (b_kind == 1) { base = b_val & 0x3F; hold_left = 0; trig.clear(); }
                else if (b_kind == 2) grid_v = b_val;
                else slot_g = (slot_g + 1) & 255;
                barrier = 0; quiet = 0;
            }
        }
        if (fo >= fr.size() && idle == 0 && !barrier) {
            if (o >= in.size()) { if (jq.empty() && ++tail > 20000) break; }
            else {
                unsigned char k = in[o];
                if (k == 'F') { unsigned n; memcpy(&n, &in[o + 1], 4); fr.assign(in.begin() + o + 5, in.begin() + o + 5 + n); fo = 0; o += 5 + n; }
                else if (k == 'I') { unsigned n; memcpy(&n, &in[o + 1], 4); idle = n; o += 5; }
                else if (k == 'S') { barrier = 1; b_kind = 1; b_val = in[o + 1]; o += 2; }
                else if (k == 'G') { barrier = 1; b_kind = 2; b_val = in[o + 1]; o += 2; }
                else if (k == 'B') { barrier = 1; b_kind = 3; o += 1; }
                else if (k == 'T') { unsigned a[3]; memcpy(a, &in[o + 1], 12); trig.push_back({(long)a[0], (long)a[1], (long)a[2]}); o += 13; }
                else { printf("bad entry %c\n", k); return 2; }
            }
        }
        if (fo < fr.size() && fo == 0 && credit < 0) { credit += 10.17; }
        else if (fo < fr.size() && credit >= 0) {
            if (fo == 0) credit -= 24;
            credit -= 16;
            pkt128_t b; b.data = 0; b.keep = 0; b.strb = 0;
            for (int j = 0; j < 16 && fo < fr.size(); j++, fo++) { b.data(8 * j + 7, 8 * j) = fr[fo]; b.keep[j] = 1; }
            b.strb = b.keep; b.last = fo >= fr.size(); rin.write(b);
            credit += 10.17;
        } else if (fo < fr.size()) credit += 10.17;
        else if (idle > 0) { idle--; if (credit < 0) credit += 10.17; }
        ue_rxp(rin, 0x020a35000030ull, 0xC0A80A82u, 50131, 1638, 0, pw, rw, rg, arp, b16, rc[0], rc[1], rc[2], rc[3], rc[4], rc[5], rc[6], rc[7], rc[8], jq, 0, rc[9], rc[10]);
        d8(); d8();
    }
    printf("ue_rxp 1.2: frames %u, job frames copied %u, job drops %u, bad length %u, REG %u\n", (unsigned)rc[2], (unsigned)rc[9], (unsigned)rc[10], (unsigned)rc[4], (unsigned)rc[1]);
    bad += cmp_lane(STG ? "stg" : "uci", got[5], rdexp(D + "/exp_uci.bin"));
    if (oth_words) { printf("  the other new lane (%s) carried %ld words <-- MISMATCH\n", STG ? "l_uci" : "l_stg", oth_words); bad++; }
    if (ju_oth != 0) { printf("  the other new lane's counters are not 0 <-- MISMATCH\n"); bad++; }
    bad += cmp_lane("ul", got[2], rdexp(D + "/exp_ul.bin"));
    bad += cmp_lane("pd", got[0], rdexp(D + "/exp_pd.bin"));
    if (got[1].size() || got[3].size() || got[4].size()) { printf("  lanes pc / ms / rp not empty <-- MISMATCH\n"); bad++; }
    const char *gn[6] = {"in", "bad", "reg", "rp", "unk", "rst"};
    std::string cl;
    for (int i = 0; i < 6; i++) { long g = (long)(unsigned)jc(32 * i + 31, 32 * i); if (g != ec[gn[i]]) { printf("  counter %s %ld expected %ld <-- MISMATCH\n", gn[i], g, ec[gn[i]]); bad++; } cl += std::string(gn[i]) + "=" + std::to_string(g) + " "; }
    const char *pn[6] = {"fwd", "off", "dead", "fmt", "seg", "wd"};
    for (int l = 0; l < 6; l++) { cl += "|"; for (int k = 0; k < 6; k++) {
        long g = l < 4 ? (long)(unsigned)jc(192 + 192 * l + 32 * k + 31, 192 + 192 * l + 32 * k)
                       : (long)(unsigned)(l == 4 ? ju_u : ju_s)(32 * k + 31, 32 * k);
        std::string key = std::string(pn[k]) + std::to_string(l);
        if (g != ec[key]) { printf("  counter %s %ld expected %ld <-- MISMATCH\n", key.c_str(), g, ec[key]); bad++; }
        if (g) cl += " " + key + "=" + std::to_string(g);
    } }
    printf("  counters: %s\n", cl.c_str());
    std::string rs; for (int r : rst_seen) rs += std::to_string(r) + " ";
    std::string re; for (int r : rst_ev) re += std::to_string(r) + " ";
    if (rs != re) { printf("  reset pulses %s expected %s <-- MISMATCH\n", rs.c_str(), re.c_str()); bad++; }
    printf("  reset pulses: %s\n", rs.c_str());
    printf("  rules: words under afull %ld, words during the UL reset pulse %ld, calls with UCI dead %ld, state at end %08x\n", v_af, v_rst, dead_seen, (unsigned)jst);
    bad += v_af + v_rst;
    if (ec[STG ? "wd5" : "wd4"] && !dead_seen) { printf("  UCI dead never seen in state b20 <-- MISMATCH\n"); bad++; }
    if (((unsigned)jst >> DEADB) & 1) { printf("  UCI lane still dead at the end <-- MISMATCH\n"); bad++; }
    printf("  consumer model: valid messages %ld (expected %ld), fragments %ld (expected %ld), words flushed by resets %ld (expected %ld), open at end %zu\n",
           m_valid, ec["model_valid"], m_frag, ec["model_frag"], m_flushed, ec["model_flushed"], cur.size());
    if (m_valid != ec["model_valid"] || m_frag != ec["model_frag"] || m_flushed != ec["model_flushed"] || cur.size()) { printf("  consumer model <-- MISMATCH\n"); bad++; }
    printf("JD_LANE %s %s: %ld errors\n", STG ? "stg" : "uci", bad ? "FAIL" : "PASS", bad);
    return bad ? 1 : 0;
}
