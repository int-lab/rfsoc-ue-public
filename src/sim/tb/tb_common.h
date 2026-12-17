/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * tb_common.h: Helpers of the ring tests.
 */
#ifndef TB_COMMON_H
#define TB_COMMON_H
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>
#include <string>

typedef std::vector<uint8_t> frame_t;

static uint32_t tb_rs = 1;
static inline uint32_t rnd() { tb_rs ^= tb_rs << 13; tb_rs ^= tb_rs >> 17; tb_rs ^= tb_rs << 5; return tb_rs; }
static inline uint32_t urange(uint32_t a, uint32_t b) { return a + rnd() % (b - a + 1); }

static const uint8_t BMAC[6] = {0x02, 0x0a, 0x35, 0x00, 0x00, 0x30}, HMAC[6] = {0xe8, 0xeb, 0xd3, 0x6a, 0x92, 0x1a};
static const uint32_t BIP = 0xC0A80A82u, HIP = 0xC0A80A01u;   // 192.168.10.130 / .1 (addresses of the test frames)

static inline void put16be(uint8_t *p, unsigned v) { p[0] = v >> 8; p[1] = v; }
static inline void put16le(uint8_t *p, unsigned v) { p[0] = v; p[1] = v >> 8; }
static inline void put32le(uint8_t *p, uint32_t v) { put16le(p, v & 0xFFFF); put16le(p + 2, v >> 16); }

// a UQ1 frame (the bytes of u9_build_hdr) of `ns` 32-bit payload words; b2h: board -> host, else host -> board
static frame_t mk_uq1(unsigned type, unsigned flags, unsigned ns, uint32_t seq, bool b2h, uint16_t sport, uint16_t dport)
{
    frame_t f(80 + 4 * ns);
    uint8_t *h = f.data();
    const uint8_t *dm = b2h ? HMAC : BMAC, *sm = b2h ? BMAC : HMAC;
    uint32_t sip = b2h ? BIP : HIP, dip = b2h ? HIP : BIP;
    memcpy(h, dm, 6); memcpy(h + 6, sm, 6); put16be(h + 12, 0x0800);
    unsigned ipl = 66 + 4 * ns, ul = 46 + 4 * ns;
    h[14] = 0x45; put16be(h + 16, ipl); put16be(h + 20, 0x4000); h[22] = 64; h[23] = 17;
    for (int k = 0; k < 4; k++) { h[26 + k] = sip >> (24 - 8 * k); h[30 + k] = dip >> (24 - 8 * k); }
    uint32_t s = 0;
    for (int k = 14; k < 34; k += 2) s += (h[k] << 8) | h[k + 1];
    while (s >> 16) s = (s & 0xFFFF) + (s >> 16);
    put16be(h + 24, ~s & 0xFFFF);
    put16be(h + 34, sport); put16be(h + 36, dport); put16be(h + 38, ul);
    put16le(h + 42, 0x5155); h[44] = 1; h[45] = type; put16le(h + 46, flags); put16le(h + 48, ns); put32le(h + 50, seq);
    for (unsigned i = 54; i < 80; i++) h[i] = rnd();
    for (unsigned i = 80; i < f.size(); i++) f[i] = rnd();
    return f;
}

static bool load_cap(const char *fn, std::vector<frame_t> &out, size_t maxn)
{
    FILE *f = fopen(fn, "rb");
    if (!f) return false;
    uint32_t n;
    while (out.size() < maxn && fread(&n, 4, 1, f) == 1) {
        frame_t x(n);
        if (fread(x.data(), 1, n, f) != n) break;
        out.push_back(x);
    }
    fclose(f);
    return true;
}

// synthetic TB record packet and its payload segments (flag PAYLOAD, aux0 = offset, aux1 = handle)
static inline void setbits(uint8_t *b, unsigned hi, unsigned lo, uint32_t v)
{
    for (unsigned k = lo; k <= hi; k++) { if ((v >> (k - lo)) & 1) b[k >> 3] |= 1 << (k & 7); else b[k >> 3] &= ~(1 << (k & 7)); }
}
static frame_t mk_tb_rec(uint32_t handle, uint32_t len, uint32_t seq)
{
    frame_t f = mk_uq1(0x13, 3, 16, seq, true, 50133, 50132);
    uint8_t *b = f.data() + 80;
    memset(b, 0, 64);
    setbits(b, 1, 0, 1); setbits(b, 70, 70, 0); setbits(b, 138, 119, len); setbits(b, 48, 17, handle);
    return f;
}
static frame_t mk_tb_pay(uint32_t handle, uint32_t off, uint32_t n, uint32_t seq)
{
    frame_t f = mk_uq1(0x13, 4, (n + 3) / 4, seq, true, 50133, 50132);
    put32le(f.data() + 54, off); put32le(f.data() + 66, handle);
    return f;
}
#endif
