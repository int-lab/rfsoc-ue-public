#!/usr/bin/env python3
"""Check a bitstream's hardware description (.hwh) against the daemon's address and register tables.

ue_radiod uses it at load time; a difference stops the start, because the daemon would write the wrong registers. By hand:

    python3 u9_hwh.py ue_20bc.hwh            (tables: ue_9a_regs.py next to this file)

For every core in the table the .hwh must have the same base address, and every register that the table names must be in the core's register list at the same
offset ("name", or "name_1" for the low word of a 48 / 64-bit value, or "Memory_name" for an array). A register that only the .hwh knows is just listed."""
import sys
import xml.etree.ElementTree as ET


def parse_hwh(path):
    """-> {instance: {'base': int | None, 'high': int | None, 'regs': {name: offset}}}"""
    root = ET.parse(path).getroot()
    out = {}
    for m in root.iter("MODULE"):
        inst = m.get("INSTANCE")
        if not inst:
            continue
        regs = {}
        for r in m.iter("REGISTER"):
            pr = {p.get("NAME"): p.get("VALUE") for p in r.findall("PROPERTY")}
            if "ADDRESS_OFFSET" in pr:
                regs[r.get("NAME")] = int(pr["ADDRESS_OFFSET"], 0)
        out.setdefault(inst, dict(base=None, high=None, regs={}))["regs"].update(regs)
    # PS view: MEMRANGEs under the PS module (the master whose MEMORYMAP lists every slave)
    for m in root.iter("MODULE"):
        mm = m.find("MEMORYMAP")
        if mm is None:
            continue
        for r in mm.findall("MEMRANGE"):
            inst = r.get("INSTANCE")
            if not inst or not (r.get("MASTERBUSINTERFACE") or "").startswith("M_AXI_HPM"):
                continue
            b, h = int(r.get("BASEVALUE"), 16), int(r.get("HIGHVALUE"), 16)
            e = out.setdefault(inst, dict(base=None, high=None, regs={}))
            if e["base"] is None or (r.get("MEMTYPE") == "REGISTER" and b != e["base"]):
                e["base"], e["high"] = b, h
    return out


def check(hwh, bases, regs, cores=None):
    """bases: {core: base or (base, size, kind)}; regs: {core: {name: (off, bits)}} -> (problems, notes)"""
    probs, notes = [], []
    cores = sorted(set(regs) | set(bases)) if cores is None else cores
    for c in cores:
        if c not in hwh:
            probs.append(f"{c}: not in the .hwh")
            continue
        e = hwh[c]
        b = bases.get(c)
        if isinstance(b, tuple):
            b = b[0]
        if b is not None and e["base"] != b:
            probs.append(f"{c}: base {e['base'] if e['base'] is None else hex(e['base'])} in the .hwh, {b:#x} in the table")
        if c not in regs:
            continue
        if not e["regs"]:
            notes.append(f"{c}: the .hwh lists no registers (offsets not checkable)")
            continue
        for n, (off, bits) in regs[c].items():
            got = None
            for k in (n, n + "_1", "Memory_" + n) + (("CTRL",) if n == "ap_ctrl" else ()):   # ap_ctrl: the .hwh name is CTRL
                if k in e["regs"]:
                    got = e["regs"][k]
                    break
            if got is None:
                probs.append(f"{c}.{n}: not in the .hwh register list")
            elif got != off:
                probs.append(f"{c}.{n}: offset {got:#x} in the .hwh, {off:#x} in the table")
            if bits > 32 and got is not None and e["regs"].get(n + "_2") not in (None, off + 4):
                probs.append(f"{c}.{n}: high word at {e['regs'][n + '_2']:#x}, expected {off + 4:#x}")
        known = set()
        for n in regs[c]:
            known |= {n, n + "_1", n + "_2", "Memory_" + n, n + "_ctrl"}
            if n == "ap_ctrl":
                known |= {"CTRL"}
        extra = sorted(k for k in e["regs"] if k not in known)
        if extra:
            notes.append(f"{c}: registers not in the table (unused by the daemon): {extra}")
    return probs, notes


def main():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    hw = parse_hwh(sys.argv[1])
    if "--u4" in sys.argv:
        sys.path.insert(0, os.path.join(here, "../../u4/board"))
        import ue_radiod as U4
        bases = {k: v for k, v in U4.BASE.items() if v is not None}
        regs = {k: v for k, v in U4.REG.items() if v and k in bases}
    else:
        sys.path.insert(0, here)
        import ue_9a_regs as R      # noqa: E402
        bases, regs = dict(R.BASE_9A), dict(R.REG_9A)
        # a .hwh with the DMA ring has no 10G GPIOs; check the ring cores instead
        if "ue_ringw" in hw and "ue_ringr" in hw:
            import ring_v20      # noqa: E402
            for c in ("gpio_eth", "gpio_mtx", "gpio_mrx", "gpio_mrx2"):
                bases.pop(c, None); regs.pop(c, None)
            det = ring_v20.detect(sys.argv[1])
            for c, t in ring_v20.RING_REGS.items():
                bases[c], regs[c] = det["bases"].get(c), t
            print(f"note: DMA ring path: 10G GPIOs not expected; ring cores {det['versions']} at "
                  f"{ {c: hex(b) for c, b in det['bases'].items()} }, ring clock {det['ring_hz']} Hz (tick_us {det['tick_us']}), 10G {'present' if det['has_xg'] else 'absent'}")
    probs, notes = check(hw, bases, regs)
    for n in notes:
        print("note:", n)
    for p in probs:
        print("MISMATCH:", p)
    print(f"U9_HWH_CHECK {'PASS' if not probs else 'FAIL'}: {len(bases)} cells, {sum(len(v) for v in regs.values())} registers, "
          f"{len(probs)} mismatches")
    return 0 if not probs else 1


if __name__ == "__main__":
    sys.exit(main())
