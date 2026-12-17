#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
"""ocm_checksum.py ELF: the 32-bit FNV-1a checksum of the firmware's segment in the on-chip memory (0xFFFC0000).

The firmware computes the same value at start over the bytes that Linux loaded, and does not use the code there if the
values differ. The segment is padded to 8 bytes with zeros, as the linker script and the loader do."""
import struct
import sys


def main():
    b = open(sys.argv[1], "rb").read()
    if b[:4] != b"\x7fELF" or b[4] != 1:
        sys.exit("not a 32-bit ELF file")
    phoff, = struct.unpack_from("<I", b, 28)
    phentsize, phnum = struct.unpack_from("<HH", b, 42)
    for i in range(phnum):
        kind, offset, _, paddr, filesz, _ = struct.unpack_from("<IIIIII", b, phoff + i * phentsize)
        if kind == 1 and paddr == 0xFFFC0000 and filesz:
            h = 2166136261
            for x in b[offset:offset + filesz] + bytes((8 - filesz % 8) % 8):
                h = ((h ^ x) * 16777619) & 0xFFFFFFFF
            print("0x%08x" % h)
            return
    sys.exit("no segment at 0xFFFC0000")


main()
