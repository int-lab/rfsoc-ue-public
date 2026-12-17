#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""add_r5_memory.py IN.dtb OUT.dtb - copy a device tree and add three reserved-memory regions for the R5.
  add_r5_memory.py --check FILE.dtb   are the three regions in this file? exit 0 = yes

    r5tbs@3ec80000   512 KiB   no-map   private to the R5
    r5fw@3ed00000    256 KiB   no-map   load area of Linux's remoteproc driver
    r5shm@3ef00000     1 MiB   mapped   shared page between the R5 and the A53

Linux must not use these addresses, and it decides that only at boot. Only the Python standard library is used (no dtc needed).
Nothing else in the tree changes. If one of the nodes is there already, the file is refused."""
import struct, sys

REGIONS = (("r5tbs@3ec80000", 0x3EC80000, 0x80000, True), ("r5fw@3ed00000", 0x3ED00000, 0x40000, True), ("r5shm@3ef00000", 0x3EF00000, 0x100000, False))
MAGIC, BEGIN, END, PROP, NOP, FIN = 0xD00DFEED, 1, 2, 3, 4, 9


def header(d):
    h = list(struct.unpack_from(">10I", d))      # magic totalsize off_struct off_strings off_rsvmap version last_comp boot_cpu size_strings size_struct
    if h[0] != MAGIC or h[5] < 17: raise ValueError("not a device tree file (version 17 or newer)")
    return h


def walk(d, h):
    """yields (offset in the struct block, token, path of the node, name, value)"""
    o, path = h[2], []
    while True:
        at = o; tok = struct.unpack_from(">I", d, o)[0]; o += 4
        if tok == BEGIN:
            e = d.index(b"\0", o); path.append(d[o:e].decode()); o = (e + 4) & ~3; yield at, tok, tuple(path), "", b""
        elif tok == END: yield at, tok, tuple(path), "", b""; path.pop()
        elif tok == PROP:
            n, s = struct.unpack_from(">II", d, o); a = h[3] + s; v = d[o + 8:o + 8 + n]; o = (o + 8 + n + 3) & ~3
            yield at, tok, tuple(path), d[a:d.index(b"\0", a)].decode(), v
        elif tok == NOP: continue
        elif tok == FIN: return
        else: raise ValueError("damaged device tree at offset %d" % at)


def regions(d, h):
    """the regions that are there: {node name: [reg, no-map?]}"""
    r = {}
    for _, tok, path, name, v in walk(d, h):
        if len(path) == 3 and path[1] == "reserved-memory":
            e = r.setdefault(path[2], [None, False])
            if tok == PROP and name == "reg": e[0] = v
            if tok == PROP and name == "no-map": e[1] = True
    return r


def complete(d):
    r = regions(d, header(d)); return all(r.get(n) == [struct.pack(">4I", 0, a, 0, s), m] for n, a, s, m in REGIONS)


def add(d):
    h = header(d); at = None; cells = {}
    for o, tok, path, name, v in walk(d, h):
        if path == ("", "reserved-memory"):
            if tok == END and at is None: at = o
            if tok == PROP and name in ("#address-cells", "#size-cells"): cells[name] = struct.unpack(">I", v)[0]
        if len(path) == 3 and path[1] == "reserved-memory" and tok == BEGIN:
            if at is None: at = o                                 # before the first region that is there already
            if path[2] in [r[0] for r in REGIONS]: raise ValueError(path[2] + " is already there")
            a = path[2].partition("@")[2]
            if a and any(x[1] <= int(a, 16) < x[1] + x[2] for x in REGIONS): raise ValueError("another region lies inside ours: " + path[2])
    if at is None or cells != {"#address-cells": 2, "#size-cells": 2}: raise ValueError("no /reserved-memory node with 2 + 2 cells: this is not the PYNQ device tree of the RFSoC 4x2")
    strings = d[h[3]:h[3] + h[8]]; s_reg = len(strings); strings += b"reg\0no-map\0"; s_nomap = s_reg + 4
    new = b""
    for n, a, s, nomap in reversed(REGIONS):
        b = n.encode() + b"\0"; new += struct.pack(">I", BEGIN) + b + b"\0" * (-len(b) % 4)
        new += struct.pack(">III4I", PROP, 16, s_reg, 0, a, 0, s)
        if nomap: new += struct.pack(">III", PROP, 0, s_nomap)
        new += struct.pack(">I", END)
    block = d[h[2]:at] + new + d[at:h[2] + h[9]]
    pad = h[1] - max(h[2] + h[9], h[3] + h[8])                    # the free space at the end stays: U-Boot writes into it
    head = d[:h[2]]
    if h[3] < h[2]: raise ValueError("unexpected order of the blocks")
    out = head + block + strings; out += b"\0" * pad
    h[1], h[3], h[8], h[9] = len(out), len(head) + len(block), len(strings), len(block)
    out = struct.pack(">10I", *h) + out[40:]
    if not complete(out): raise ValueError("internal error: the new file is not as intended")
    return out


def main():
    a = sys.argv[1:]
    try:
        if len(a) == 2 and a[0] == "--check":
            ok = complete(open(a[1], "rb").read()); print("the R5's memory regions are " + ("in " if ok else "NOT in ") + a[1]); return 0 if ok else 1
        if len(a) != 2: print(__doc__); return 2
        d = add(open(a[0], "rb").read()); open(a[1], "wb").write(d); print("%s: %d bytes, 3 regions added" % (a[1], len(d))); return 0
    except (ValueError, OSError, struct.error, IndexError) as e: print("add_r5_memory.py: %s" % e); return 1


if __name__ == "__main__":
    sys.exit(main())
