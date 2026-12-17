#!/usr/bin/env python3
"""r5_shm_read.py - read-only helper of r5_board.sh. Root only.

  r5_shm_read.py regs          power and clock state of the R5 (PMU_GLOBAL.PWR_STATE, RPU_GLBL_CNTL, RPU0_CFG, CRL_APB.RST_LPD_TOP)
  r5_shm_read.py shm PA        the shared page twice, 0.5 s apart: magic number, is the counter moving?

Only aligned 32-bit reads of /dev/mem, one page mapped at a time. Exit 0 = read (the caller judges the values), 2 = could not map."""
import mmap
import os
import struct
import sys
import time

REGS = [("PMU_GLOBAL.PWR_STATE", 0xFFD80100), ("RPU_GLBL_CNTL", 0xFF9A0000), ("RPU0_CFG", 0xFF9A0100),
        ("CRL_APB.RST_LPD_TOP", 0xFF5E023C)]
PWR_BITS = {10: "R5_0", 11: "R5_1", 12: "TCM0A", 13: "TCM0B", 14: "TCM1A", 15: "TCM1B"}
SHM_FIELDS = ["magic", "version", "counter", "heartbeat", "cycles", "sc_lo", "sc_hi", "glbl", "rpu0_cfg",
              "status_updates", "pa", "len", "fault0", "fault1", "fault2", "fault3"]
PAGE = mmap.PAGESIZE


def read_words(pa, n):
    base = pa & ~(PAGE - 1)
    off = pa - base
    if off + 4 * n > PAGE:
        raise ValueError("crosses a page")
    fd = os.open(os.environ.get("R5UP_MEM", "/dev/mem"), os.O_RDONLY | os.O_SYNC)
    try:
        m = mmap.mmap(fd, PAGE, mmap.MAP_SHARED, mmap.PROT_READ, offset=base)
    finally:
        os.close(fd)
    mv = None
    try:
        mv = memoryview(m).cast("I")          # 4-byte element reads
        return [mv[off // 4 + i] for i in range(n)]
    finally:
        if mv is not None:
            mv.release()
        m.close()


def regs():
    for name, pa in REGS:
        try:
            v = read_words(pa, 1)[0]
        except (OSError, ValueError) as e:
            print("REG %-22s 0x%08x = n/a (%s)" % (name, pa, e))
            continue
        extra = ""
        if name.endswith("PWR_STATE"):
            on = [s for b, s in sorted(PWR_BITS.items()) if v >> b & 1]
            extra = "  RPU/TCM on: %s" % (",".join(on) if on else "none")
        elif name == "RPU_GLBL_CNTL":
            extra = "  SLSPLIT %d SLCLAMP %d TCM_COMB %d" % (v >> 3 & 1, v >> 4 & 1, v >> 6 & 1)
        print("REG %-22s 0x%08x = 0x%08x%s" % (name, pa, v, extra))


def shm(pa):
    snaps = []
    for k in range(2):
        try:
            w = read_words(pa, len(SHM_FIELDS))
        except (OSError, ValueError) as e:
            print("SHM n/a (%s)" % e)
            return 2
        snaps.append(dict(zip(SHM_FIELDS, w)))
        if k == 0:
            time.sleep(0.5)
    a, b = snaps
    print("SHM pa 0x%08x magic 0x%08x (%s) version %d" % (pa, b["magic"], "R5H0 ok" if b["magic"] == 0x30483552 else "BAD",
                                                        b["version"]))
    print("SHM counter %d -> %d (delta %d in 0.5 s)  status_updates %d -> %d" % (
        a["counter"], b["counter"], (b["counter"] - a["counter"]) & 0xFFFFFFFF, a["status_updates"], b["status_updates"]))
    print("SHM pa_field 0x%08x len 0x%x glbl 0x%08x rpu0_cfg 0x%08x sc 0x%08x%08x fault %s" % (
        b["pa"], b["len"], b["glbl"], b["rpu0_cfg"], b["sc_hi"], b["sc_lo"],
        [hex(b["fault%d" % i]) for i in range(4)]))
    ok = b["magic"] == 0x30483552 and b["counter"] != a["counter"] and b["fault0"] == 0 and b["pa"] == pa
    print("SHM_VERDICT %s" % ("PASS" if ok else "FAIL"))
    return 0


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "regs":
        regs()
        sys.exit(0)
    if len(sys.argv) >= 3 and sys.argv[1] == "shm":
        sys.exit(shm(int(sys.argv[2], 16)))
    print(__doc__)
    sys.exit(1)
