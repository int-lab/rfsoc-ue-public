/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s8_cpy.h: R5: fast word copies and the on-chip mirror of staged SDUs.
 */
/* the pack of a 20-kB TB took ~100 us because it re-read the staging from DDR.
 *   r5s8_cpy      copy, any alignment: head bytes to an 8-B destination, then 32-B LDM / STM bursts (R5, word-aligned
 *                 source) or unaligned 32-bit loads + aligned stores (R5, misaligned source: ARMv7-R Normal memory,
 *                 SCTLR.A = 0 - newlib's memcpy relies on the same), tail words + bytes. x86: memcpy. Byte-exact by
 *                 construction.
 *   r5s8_fnv_run  = r5s6_fnv_run (FNV-1a over bytes, the RL_T_ULJOB tb_fnv rule - NOT a new definition: the glue / RECLOG / agent keep
 *                 theirs) with aligned 64-bit loads and the 8 byte steps from registers (test: equal to r5s6_fnv_run on random data,
 *                 every alignment / length).
 *   r5s8_mir_t the staging MIRROR (R5: in the OCM, bss): per queue a power-of-two byte buffer indexed by ring offset
 *                 mod its size (it divides the ring size), holding the VERIFIED bytes of a PREFIX of the queue's live
 *                 entries: [lo, lo + span) in ring offsets, lo = the offset of the oldest live entry. The packer's
 *                 SDU copy (R5U2_RING_COPY, r5u2_pack.c) takes an entry from the mirror iff it lies inside that
 *                 interval, else from the ring - so a missing / stale / reset mirror can only cost time, never bytes
 *                 (the interval is the only thing that says "valid"). Maintained by r5s6_ul2.c (import hooks
 *                 R5U2_IMP_* + the background pull + the front sync before every pack). */
#ifndef R5S8_CPY_H
#define R5S8_CPY_H
#include <stdint.h>
#include <string.h>

typedef struct {
  uint8_t *ring[2];   /* the staging rings (the identity of RING_COPY's source) */
  uint8_t *buf[2];    /* the mirror buffers (NULL = no mirror for that queue) */
  uint32_t msz[2];    /* mirror size: a power of two dividing the ring size */
  uint32_t qsz[2];    /* the ring sizes */
  uint32_t lo[2];     /* ring offset of the interval start (= the oldest live entry's offset after a front sync) */
  uint32_t span[2];   /* verified mirrored bytes from lo (8-B padded entries, <= msz) */
  uint32_t hit_b, miss_b; /* SDU bytes the packer took from the mirror / from the ring (cumulative) */
} r5s8_mir_t;
extern r5s8_mir_t *r5s8_mir; /* r5u2_pack.c (R5U2_FAST); NULL = no mirror: every SDU from the ring */

#if defined(__arm__) && defined(__ARM_ARCH_7R__) && !defined(R5S8_PLAIN_CPY) /* the Cortex-R5 */
#define R5S8_ARM 1
#endif

#ifdef R5S8_ARM
static void __attribute__((noinline, unused)) r5s8_cpy(uint8_t *d, const uint8_t *s, uint32_t n) /* one copy per object (OCM room) */
#else
static inline void r5s8_cpy(uint8_t *d, const uint8_t *s, uint32_t n)
#endif
{
#ifdef R5S8_ARM
  if (n >= 40u) {
    while ((uintptr_t)d & 7u) /* head: the destination to 8 B (<= 7 bytes) */
      *d++ = *s++, n--;
    uint32_t k = n >> 5;
    if (!((uintptr_t)s & 3u)) { /* both word aligned: 32-B LDM / STM (64-bit beats on the R5's AXI / TCM / cache) */
      if (k)
        __asm__ volatile("1: ldmia %1!, {r3, r4, r5, r6, r8, r9, r10, r12}\n"
                         "   stmia %0!, {r3, r4, r5, r6, r8, r9, r10, r12}\n"
                         "   subs %2, %2, #1\n"
                         "   bne 1b\n"
                         : "+r"(d), "+r"(s), "+r"(k)
                         :
                         : "r3", "r4", "r5", "r6", "r8", "r9", "r10", "r12", "cc", "memory");
    } else { /* misaligned source: 8 unaligned 32-bit loads (Normal memory) + one aligned 32-B STM */
      if (k)
        __asm__ volatile("1: ldr r3, [%1]\n"
                         "   ldr r4, [%1, #4]\n"
                         "   ldr r5, [%1, #8]\n"
                         "   ldr r6, [%1, #12]\n"
                         "   ldr r8, [%1, #16]\n"
                         "   ldr r9, [%1, #20]\n"
                         "   ldr r10, [%1, #24]\n"
                         "   ldr r12, [%1, #28]\n"
                         "   adds %1, %1, #32\n"
                         "   stmia %0!, {r3, r4, r5, r6, r8, r9, r10, r12}\n"
                         "   subs %2, %2, #1\n"
                         "   bne 1b\n"
                         : "+r"(d), "+r"(s), "+r"(k)
                         :
                         : "r3", "r4", "r5", "r6", "r8", "r9", "r10", "r12", "cc", "memory");
    }
    n &= 31u;
    for (; n >= 4u; n -= 4u, s += 4, d += 4) {
      uint32_t w;
      __builtin_memcpy(&w, s, 4);
      *(uint32_t *)(void *)d = w;
    }
  }
  while (n--)
    *d++ = *s++;
#else
  memcpy(d, s, n);
#endif
}

/* FNV-1a over bytes (= r5s6_fnv_run), 8 bytes per aligned 64-bit load */
#define R5S8_FNVP 16777619u
static inline uint32_t r5s8_fnv_run(uint32_t h, const uint8_t *b, uint32_t n)
{
  while (n && ((uintptr_t)b & 7u))
    h = (h ^ *b++) * R5S8_FNVP, n--;
  typedef uint32_t __attribute__((may_alias, aligned(4))) w32_t;
  for (; n >= 8u; n -= 8u, b += 8) {
    const uint32_t w0 = ((const w32_t *)(const void *)b)[0], w1 = ((const w32_t *)(const void *)b)[1]; /* little endian: byte i = bits 8i */
    h = (h ^ (w0 & 0xFFu)) * R5S8_FNVP, h = (h ^ ((w0 >> 8) & 0xFFu)) * R5S8_FNVP;
    h = (h ^ ((w0 >> 16) & 0xFFu)) * R5S8_FNVP, h = (h ^ (w0 >> 24)) * R5S8_FNVP;
    h = (h ^ (w1 & 0xFFu)) * R5S8_FNVP, h = (h ^ ((w1 >> 8) & 0xFFu)) * R5S8_FNVP;
    h = (h ^ ((w1 >> 16) & 0xFFu)) * R5S8_FNVP, h = (h ^ (w1 >> 24)) * R5S8_FNVP;
  }
  while (n--)
    h = (h ^ *b++) * R5S8_FNVP;
  return h;
}

/* the packer's SDU copy (R5U2_RING_COPY of r5u2_pack.c, -DR5U2_FAST): from the mirror when [off, off + len) lies inside the queue's
   verified interval, else from the ring (wrap at size) - both through r5s8_cpy */
static inline void r5s8_ring_copy(uint8_t *d, const uint8_t *s, uint32_t off, uint32_t len, uint32_t size)
{
  r5s8_mir_t *m = r5s8_mir;
  off %= size;
  if (m) {
    const int q = s == m->ring[0] ? 0 : s == m->ring[1] ? 1 : -1;
    if (q >= 0 && m->buf[q] && m->qsz[q] == size) {
      const uint32_t rel = (off + size - m->lo[q]) % size;
      if (rel <= m->span[q] && len <= m->span[q] - rel) {
        const uint32_t ms = m->msz[q], mo = off & (ms - 1u);
        uint32_t a = ms - mo;
        if (a > len)
          a = len;
        r5s8_cpy(d, m->buf[q] + mo, a);
        if (len > a)
          r5s8_cpy(d + a, m->buf[q], len - a);
        m->hit_b += len;
        return;
      }
      m->miss_b += len;
    }
  }
  uint32_t a = size - off;
  if (a > len)
    a = len;
  r5s8_cpy(d, s + off, a);
  if (len > a)
    r5s8_cpy(d + a, s, len - a);
}
#endif
