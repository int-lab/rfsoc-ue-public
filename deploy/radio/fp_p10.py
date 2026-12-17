"""The daemon's side of F-PUSCH: the fabric makes and sends the uplink data block for a grant (cores ue_ulgrant and ue_ulstage).

  * A bitstream without ue_ulgrant: detect() returns None and nothing here is used.
  * The register offsets of the new cores come from the .hwh, the widths are fixed here.
  * The daemon writes ITS rows of ue_ulgrant's 1024-word table (mode, gain, retransmission-store base, deadlines, timing-advance offsets, staging rings,
    symbol ticks, packing policy), ue_ulstage's DDR windows and ue_ul_job.d_ul_f. They are written again after every reset of the uplink part.
  * The UE program writes the other 847 rows with FPTAB lines (only those, only while ue_ulgrant is not armed), then a commit with the CRC-32 of the rows.
    The daemon reads every row back, compares the CRC and only then sets the last word (1023, the table's generation number). A new load writes that word 0
    first, so a half-written table can never be used.
  * ue_ulstage.epoch: 0 at CONFIG, then the value of the UE program.
DDR: one region at +3 GB of the fabric's DDR4, away from the HARQ soft buffers (+0), the downlink payload ring (+1 GB) and the top 64 MB."""
import zlib

FPT_WORDS = 1024
FPT_G = 512
FP_N_CTX = 4
FP_MAX_LC = 8
FPT_CRNTI, FPT_MISC, FPT_TBSMAX, FPT_MODE = FPT_G + 0, FPT_G + 1, FPT_G + 2, FPT_G + 3
FPT_PREC, FPT_PCMAX, FPT_AP, FPT_LC, FPT_SLOT = FPT_G + 4, FPT_G + 8, FPT_G + 16, FPT_G + 32, FPT_G + 40
FPT_GAIN, FPT_TBSB, FPT_DDEC, FPT_DFRM, FPT_DHMIN, FPT_GTMO = (FPT_G + 60 + i for i in range(6))
FPT_TAOFF, FPT_NTAO, FPT_RING, FPT_SYM, FPT_MROM = FPT_G + 66, FPT_G + 67, FPT_G + 68, FPT_G + 72, FPT_G + 80
FPT_POL, FPT_LCP = FPT_G + 360, FPT_G + 361
FPT_GEN = 1023                 # tab_gen = table word 1023, bits [15:0] (c0 [47:32] must equal it; 0 = not armable)
GEN_MIN_VERSION = (0, 2)       # the ue_ulgrant core version that compares c0's gen with word 1023
D_TR = 246                     # ticks: the 2-us transit ue_ulgrant -> ue_ul_job
D_UL_F_MIN = 49152
TBS_PIDS, TBS_PID_W = 16, 4096  # HARQ TB store: pid p at TBSB + 4096 p words (32 KiB each)
GiB, MiB = 1 << 30, 1 << 20
PL_DDR = 4 * GiB
# PL DDR users the F-PUSCH region must not touch (byte offsets): the payload ring comes from the config
DDR_RESERVED = (("soft buffers", 0, GiB), ("B0 area", 2 * GiB, 2 * GiB + 256 * MiB), ("B0 top", PL_DDR - 64 * MiB, PL_DDR))

DEFAULTS = {
    "fpusch_en": 0,            # 0 = F-PUSCH off (mode row 0 whatever fpusch_mode says); the host needs en 1, mode 2
    "fpusch_mode": 2,          # ue_ulgrant mode when en: 1 shadow, 2 authority, 3 mirror shadow
    "fpusch_ddr_base": 3 * GiB,  # PL DDR byte offset of the F-PUSCH region (rings + TB store)
    "fpusch_stg_hi": 64 * 1024,  # staging ring bytes, queue 0 = Q_hi (= the host's fph_init size_hi)
    "fpusch_stg_lo": 256 * 1024,  # queue 1 = Q_lo (size_lo); <= FPH_RING_MAX 256 KiB
    "fpusch_d_hmin": 75776,    # ticks (617 us): framer's latest header-only lead; d_ul_f = d_hmin - 246
    "fpusch_g_tmo": 6144,      # ticks (50 us): gather / TB-store read time-out (FR_DDR)
    "fpusch_gain_q610": 1024,
    "fpusch_ta_off": 1600,     # ticks: N_TA,offset 25600 Tc = 13.02 us (TA 0); the host updates it per TA (c1)
    "fpusch_fsym_cap": 65535,  # ul_fbuf 1.2's fsym_cap (rf_clk ticks): a held f request
                              # gives up when the frame clock is in the slot before its target slot AND at tick >=
                              # min(the PDU's first-symbol offset, fsym_cap); 65535 = no cap, 0 = the 1.1 rule (give-up
                              # at the target slot start - 500 us). Written only when the bitstream's ul_fbuf has the
                              # register (1.2+); kept over FAB_RST UL.
    "fpusch_n_ta_off": 1600,   # job header N_TA_offset in SAMPLES at 122.88 MS/s (25600 Tc = 13.02 us): ue_ul_job 1.4 subtracts
                              # it from the lead as is
}

# widths of the new registers (the HLS ports; offsets come from the .hwh)
WIDTH = {
    "ue_ulgrant": {"state": 32, "tab": 32, "cnt": 32},
    "ue_ulstage": {"epoch": 8, "base_w0": 29, "base_w1": 29, "size_w0": 18, "size_w1": 18, "lc_lo": 64, "lc_hi": 64,
                   "c_msgs": 32, "c_gap": 32, "c_full": 32, "c_epoch": 32, "c_fmt": 32, "c_dfull": 32, "c_flush": 32,
                   "c_words": 32, "nextq": 32, "state": 32},
    "ue_ul_job": {"d_ul_f": 20},     # ue_ul_job 1.4 (driver header BITS 20)
    "ul_fbuf": {"fsym_cap": 16},     # ul_fbuf 1.2 (driver header BITS 16); OPTIONAL (not in NEED): 1.1 has no register
}
NEED = {"ue_ulgrant": ("state", "tab"), "ue_ulstage": ("epoch", "base_w0", "base_w1", "size_w0", "size_w1", "lc_lo", "lc_hi"),
        "ue_ul_job": ("d_ul_f",)}
# daemon-owned registers: a client REGW is refused (ue_ulstage.epoch stays the host's)
DAEMON_REGS = {("ue_ulstage", r) for r in ("base_w0", "base_w1", "size_w0", "size_w1", "lc_lo", "lc_hi")} | \
              {("ue_ul_job", "d_ul_f")}


def host_rows():
    """the 847 rows the host owns (= fph_tab_host's own[]): 4 contexts, CRNTI, MISC, TBSMAX, PREC, PCMAX, AP, LC, SLOT, MROM"""
    s = set()
    for x in range(FP_N_CTX):
        s |= set(range(128 * x, 128 * x + 128))
    s |= {FPT_CRNTI, FPT_MISC, FPT_TBSMAX}
    for a, n in ((FPT_PREC, 4), (FPT_PCMAX, 8), (FPT_AP, 16), (FPT_LC, FP_MAX_LC), (FPT_SLOT, 20), (FPT_MROM, 276)):
        s |= set(range(a, a + n))
    return frozenset(s)


HOST_ROWS = host_rows()
HOST_LIST = tuple(sorted(HOST_ROWS))


def crc_rows(words):
    """CRC-32 (IEEE, as fph_tab_crc): the rows' little-endian bytes in row order"""
    return zlib.crc32(b"".join((int(w) & 0xFFFFFFFF).to_bytes(4, "little") for w in words)) & 0xFFFFFFFF


def gen16(gen):
    """the 16-bit table generation c0 [47:32] carries = the host's gen, low 16 bits, 0 mapped to 1"""
    return (int(gen) & 0xFFFF) or 1


def hwh_cores(path):
    """{instance: (version tuple, {register: SIZE property})} for ue_ulgrant (VLNV unl.edu:ue:ue_ulgrant:<v>)"""
    import xml.etree.ElementTree as ET
    out = {}
    for m in ET.parse(path).getroot().iter("MODULE"):
        if m.get("INSTANCE") != "ue_ulgrant":
            continue
        try:
            ver = tuple(int(x) for x in (m.get("VLNV") or "").split(":")[-1].split("."))
        except ValueError:
            ver = ()
        sz = {}
        for rg in m.iter("REGISTER"):
            pr = {q.get("NAME"): q.get("VALUE") for q in rg.findall("PROPERTY")}
            if "SIZE" in pr:
                sz[rg.get("NAME")] = int(pr["SIZE"], 0)
        out["ue_ulgrant"] = (ver, sz)
    return out


def detect(hwh, cores=None):
    """hwh = u9_hwh.parse_hwh(...), cores = hwh_cores(path) -> None (no ue_ulgrant: F-PUSCH absent, the daemon unchanged)
    or {regs: {core: {name: (off, bits)}}, bases: {core: base}, tab: bool (FPTAB possible), tab_gen: bool (the core
    compares c0's gen with table word 1023: version >= 0.2 and a tab of >= 1024 words), missing: [...]}"""
    if "ue_ulgrant" not in hwh:
        return None
    regs, bases, missing = {}, {}, []
    for core, w in WIDTH.items():
        e = hwh.get(core)
        if e is None:
            if core != "ul_fbuf":                        # optional
                missing.append(core)
            continue
        if core not in ("ue_ul_job", "ul_fbuf"):
            bases[core] = e["base"]
        d = {}
        for name, bits in w.items():
            for k in (name, name + "_1", "Memory_" + name):
                if k in e["regs"]:
                    d[name] = (e["regs"][k], bits)
                    break
        regs[core] = d
    for core, names in NEED.items():
        missing += [f"{core}.{n}" for n in names if n not in regs.get(core, {})]
    ver, sz = (cores or {}).get("ue_ulgrant", ((), {}))
    gen_ok = not missing and tuple(ver) >= GEN_MIN_VERSION and sz.get("Memory_tab", 0) >= 4 * (FPT_GEN + 1)
    fsym = "fsym_cap" in regs.get("ul_fbuf", {})        # ul_fbuf 1.2: the S-slot give-up register
    if not regs.get("ul_fbuf"):
        regs.pop("ul_fbuf", None)
    return dict(regs=regs, bases=bases, missing=missing, tab=not missing, tab_gen=gen_ok, version=".".join(map(str, ver)),
                fsym_cap=fsym)


def ddr_map(u, pl_base, pl_ring):
    """the F-PUSCH region in PL DDR (byte offsets; registers take 64-bit word indices). Raises ValueError on a bad map."""
    b, hi, lo = int(u["fpusch_ddr_base"]), int(u["fpusch_stg_hi"]), int(u["fpusch_stg_lo"])
    for n, v in (("fpusch_ddr_base", b), ("fpusch_stg_hi", hi), ("fpusch_stg_lo", lo)):
        if v % 8 or v < 0:
            raise ValueError(f"F-PUSCH DDR map: u9.{n} {v:#x} not a multiple of 8")
    if not (8 <= hi <= MiB and 8 <= lo <= MiB) or hi // 8 >= (1 << 18) or lo // 8 >= (1 << 18):
        raise ValueError(f"F-PUSCH DDR map: staging ring sizes {hi} / {lo} B outside 8 B .. 1 MiB")
    w0, w1, tbs = b, b + MiB, b + 2 * MiB
    end = tbs + TBS_PIDS * TBS_PID_W * 8
    regions = [("stg_hi", w0, w0 + hi), ("stg_lo", w1, w1 + lo), ("tb_store", tbs, end)]
    if end > PL_DDR or (end - 8) // 8 >= (1 << 29):
        raise ValueError(f"F-PUSCH DDR map: region end {end:#x} beyond the PL DDR4 ({PL_DDR:#x}) / 29-bit word index")
    for name, a, z in DDR_RESERVED + (("payload ring", int(pl_base), int(pl_base) + int(pl_ring)),):
        for rn, ra, rz in regions:
            if ra < z and a < rz:
                raise ValueError(f"F-PUSCH DDR map: {rn} [{ra:#x}, {rz:#x}) overlaps the {name} [{a:#x}, {z:#x})")
    return dict(base_w0=w0 // 8, base_w1=w1 // 8, size_w0=hi // 8, size_w1=lo // 8, tbs_base_w=tbs // 8, regions=regions)


def sym_ticks():
    """start tick of symbol l in a 30 kHz slot on the 122.88 MHz grid (l 0: CP 352, then CP 288; 61 440 per slot)"""
    return [0 if l == 0 else 4448 + (l - 1) * 4384 for l in range(14)]


def mode_word(u, phr):
    m = int(u["fpusch_mode"]) & 3 if int(u["fpusch_en"]) else 0
    return (int(phr) & 1) | m << 8


def daemon_rows(u, ddr, phr=0, gen=None, fs=122.88e6):
    """{row: value} of every row the daemon owns (never in a host line), as fpt_pack / fpt_pack_pol lay them out"""
    d_hmin, g_tmo = int(u["fpusch_d_hmin"]), int(u["fpusch_g_tmo"])
    if d_hmin - D_TR < D_UL_F_MIN:
        raise ValueError(f"F-PUSCH: u9.fpusch_d_hmin {d_hmin} gives d_ul_f {d_hmin - D_TR} < {D_UL_F_MIN} ticks (400 us)")
    rows = {FPT_MODE: mode_word(u, phr), FPT_GAIN: int(u["fpusch_gain_q610"]) & 0xFFFF, FPT_TBSB: ddr["tbs_base_w"],
            FPT_DDEC: d_hmin + g_tmo, FPT_DFRM: d_hmin + D_TR, FPT_DHMIN: d_hmin, FPT_GTMO: g_tmo,
            FPT_TAOFF: int(u["fpusch_ta_off"]) & 0xFFFFFFFF, FPT_NTAO: round(int(u["fpusch_n_ta_off"]) * fs / 122.88e6) & 0xFFFF,   # in samples of the running rate
            FPT_RING + 0: ddr["base_w0"], FPT_RING + 1: ddr["base_w1"], FPT_RING + 2: ddr["size_w0"], FPT_RING + 3: ddr["size_w1"],
            FPT_POL: 0}
    st = sym_ticks()
    for i in range(7):
        rows[FPT_SYM + i] = st[2 * i] | st[2 * i + 1] << 16
    for r in range(FP_MAX_LC):
        rows[FPT_LCP + r] = 0          # packing policy: all zero = OAI
    if gen is not None:                # word 1023 = the committed tab_gen, 0 = none; highest row
        rows[FPT_GEN] = int(gen) & 0xFFFF   # so it is also written last when the rows are written in order
    assert not set(rows) & HOST_ROWS
    return rows


def lc_regs(lc_rows):
    """ue_ulstage lc_lo / lc_hi from the 8 committed LC rows (rows 0-3 / 4-7, 16 bits each: used, lcid, lcg)"""
    lo = sum((int(lc_rows[r]) & 0xFFFF) << (16 * r) for r in range(4))
    hi = sum((int(lc_rows[4 + r]) & 0xFFFF) << (16 * r) for r in range(4))
    return lo, hi


class FpState:
    """the daemon's F-PUSCH state (one per load of a bitstream with ue_ulgrant)"""

    def __init__(self, det):
        self.det = det
        self.ddr = None
        self.rows = {}             # daemon rows as written
        self.loading = False       # an FPTAB load is in progress (word 1023 = 0 written, no commit yet)
        self.committed = None      # dict(gen, crc, phr, tg) of the table the board holds, or None
        self.phr = 0
        self.n_lines = self.n_commit = self.n_refused = 0
        self.row_restores = self.tab_lost = 0


# ---- the Radio side (r = ue_radiod.Radio; hw.wr / rd by register name, the table by row) ----

def tab_wr(r, row, v):
    off = r.REG["ue_ulgrant"]["tab"][0]
    r.hw._w32("ue_ulgrant", off + 4 * row, int(v) & 0xFFFFFFFF)
    r.hw.trace.ev("w", core="ue_ulgrant", reg=f"tab[{row}]", val=int(v) & 0xFFFFFFFF)


def tab_rd(r, row):
    return r.hw._r32("ue_ulgrant", r.REG["ue_ulgrant"]["tab"][0] + 4 * row)


def armed(r):
    """ue_ulgrant may serve: state [8] arm_v (an arm taken at intake, pending or in force)"""
    return bool(r.hw.rd("ue_ulgrant", "state") >> 8 & 1)


def scalar_regs(r):
    """(core, reg, value) the daemon writes at CONFIG and keeps over FAB_RST UL. ue_ulstage.epoch: 0 at CONFIG, then the
    host's REGW value (the REGW handler updates the kept value), as ue_fack.epoch: FAB_RST UL clears it, and every
    UL_STAGE with another epoch is refused (stg_epoch)"""
    f, u = r.fp, r.cfg["u9"]
    lo, hi = (0, 0)
    if f.committed:
        lo, hi = lc_regs(f.committed["lc"])
    out = [("ue_ulstage", "base_w0", f.ddr["base_w0"]), ("ue_ulstage", "base_w1", f.ddr["base_w1"]),
           ("ue_ulstage", "size_w0", f.ddr["size_w0"]), ("ue_ulstage", "size_w1", f.ddr["size_w1"]),
           ("ue_ulstage", "lc_lo", lo), ("ue_ulstage", "lc_hi", hi),
           ("ue_ul_job", "d_ul_f", int(u["fpusch_d_hmin"]) - D_TR), ("ue_ulstage", "epoch", 0)]
    if f.det.get("fsym_cap"):         # ul_fbuf 1.2 - CONFIG + keeper (ul_fbuf sits on rstn_ul: FAB_RST UL clears it to
                                      # 0 = 1.1)
        cap = int(u.get("fpusch_fsym_cap", DEFAULTS["fpusch_fsym_cap"]))
        if not 0 <= cap <= 0xFFFF:
            raise ValueError(f"F-PUSCH: u9.fpusch_fsym_cap {cap} outside 0..65535")
        out.append(("ul_fbuf", "fsym_cap", cap))
    return out


def gen_word(f):
    """the daemon's value of word 1023 (None = the core has no tab_gen: the word is never written)"""
    if not f.det["tab_gen"]:
        return None
    return f.committed["tg"] if f.committed else 0


def set_gen(r, v):
    """write word 1023 (gen-capable core only), read back; the keeper keeps it as a daemon row"""
    f = r.fp
    if not f.det["tab_gen"]:
        return
    f.rows[FPT_GEN] = int(v) & 0xFFFF
    tab_wr(r, FPT_GEN, f.rows[FPT_GEN])
    if tab_rd(r, FPT_GEN) != f.rows[FPT_GEN]:
        raise r.Fault(f"ue_ulgrant tab word {FPT_GEN} (tab_gen) read-back {tab_rd(r, FPT_GEN):#x} != {f.rows[FPT_GEN]:#x}")


def write_cfg(r, why, new_load):
    """at write_u9_regs: the DDR map, d_ul_f, the daemon rows (+ MODE with the committed phr bit); read back. A new
    bitstream load (new_load) has an all-zero table: nothing committed. Returns the (core, reg, value) list to keep."""
    f, u = r.fp, r.cfg["u9"]
    f.ddr = ddr_map(u, u["pl_base"], u["pl_ring"])
    if new_load:
        f.committed, f.loading, f.phr = None, False, 0
    elif f.committed and host_crc(r) != f.committed["crc"]:
        r.log.error("F-PUSCH (%s): the board's host rows no longer match the committed table gen %08x: invalidated",
                    why, f.committed["gen"])
        f.committed, f.tab_lost = None, f.tab_lost + 1
    f.rows = daemon_rows(u, f.ddr, f.committed["phr"] if f.committed else 0, gen_word(f), r.fs)
    for row, v in sorted(f.rows.items()):
        tab_wr(r, row, v)
    bad = [(row, v, tab_rd(r, row)) for row, v in sorted(f.rows.items()) if tab_rd(r, row) != v]
    if bad:
        raise r.Fault(f"ue_ulgrant daemon rows read-back mismatch: {bad[:4]}")
    return scalar_regs(r)


def host_crc(r):
    return crc_rows(tab_rd(r, row) for row in HOST_LIST)


def keep_rows(r):
    """keeper pass (every 2 ms, after the register keeper): one sentinel row; if it differs, every daemon row that
    differs is written back; then the committed host rows are checked (CRC of the read-back): lost -> invalidated
    (tab_gen 0, the host must load again). Returns the number of rows restored."""
    f = r.fp
    if not f.rows or tab_rd(r, FPT_DHMIN) == f.rows[FPT_DHMIN]:
        return 0
    n = 0
    with r.lock:
        if f.committed and host_crc(r) != f.committed["crc"]:      # first: a lost table must never get its gen back
            f.committed, f.tab_lost = None, f.tab_lost + 1
            if FPT_GEN in f.rows:
                f.rows[FPT_GEN] = 0
            r.log.error("F-PUSCH keeper: the host rows were lost too: table invalidated (tab_gen 0; the host loads again)")
        for row, v in sorted(f.rows.items()):          # in row order: word 1023 (tab_gen) last
            if tab_rd(r, row) != v:
                tab_wr(r, row, v)
                n += 1
    f.row_restores += 1
    k = f.row_restores
    if k <= 20 or k % 100 == 0:
        r.log.info("fp_keeper: %d daemon rows of ue_ulgrant's table were reset: restored (%d times)", n, k)
    return n


def fptab(r, line, p):
    """FPTAB first=<row> hex=<LE words> | FPTAB commit gen=<8 hex> crc=<8 hex> phr_cfg=<0|1> -> reply text.
    Raises r.Refused for a protocol problem (the table is then not acknowledged)."""
    f = r.fp
    w = line.split()
    if not f.det["tab"]:
        raise r.Refused(f"FPTAB: this bitstream has no ue_ulgrant table ports ({', '.join(f.det['missing'][:4])})")
    with r.lock:
        if armed(r):
            f.n_refused += 1
            raise r.Refused("FPTAB: ue_ulgrant is armed (may serve): tables change only while disarmed")
        if len(w) > 1 and w[1].lower() == "commit":
            try:
                gen, crc, phr = int(p["gen"], 16), int(p["crc"], 16), int(p.get("phr_cfg", "0"), 0)
            except (KeyError, ValueError):
                f.n_refused += 1
                raise r.Refused("FPTAB commit gen=<8 hex> crc=<8 hex> phr_cfg=<0|1>")
            if not 0 <= gen <= 0xFFFFFFFF or phr not in (0, 1):
                f.n_refused += 1
                raise r.Refused("FPTAB commit: gen 32 bit, phr_cfg 0 | 1")
            got = host_crc(r)
            if got != crc:
                f.n_refused += 1
                f.loading = True                       # tab_gen 0: not armable until a commit matches
                if f.committed:
                    f.committed = None
                    set_gen(r, 0)
                raise r.Refused(f"FPTAB commit: CRC of the board's host rows {got:08x} != {crc:08x} (gen {gen:08x} not acknowledged)")
            lc = [tab_rd(r, FPT_LC + i) for i in range(FP_MAX_LC)]
            f.phr = phr
            f.rows[FPT_MODE] = mode_word(r.cfg["u9"], phr)
            tab_wr(r, FPT_MODE, f.rows[FPT_MODE])
            lo, hi = lc_regs(lc)
            vals = [("ue_ulstage", "lc_lo", lo), ("ue_ulstage", "lc_hi", hi)]
            tg = gen16(gen)
            for c, reg, v in vals:
                r.hw.wr(c, reg, v)
            bad = [(c, reg) for c, reg, v in vals if r.hw.rd(c, reg) != v] + \
                  ([("tab", FPT_MODE)] if tab_rd(r, FPT_MODE) != f.rows[FPT_MODE] else [])
            if bad:
                raise r.Fault(f"FPTAB commit: read-back mismatch {bad}")
            for c, reg, v in vals:
                r.keep[(c, reg)] = v
            set_gen(r, tg)                             # LAST: word 1023, after read-back + CRC + MODE + LC
            f.committed = dict(gen=gen, crc=crc, phr=phr, tg=tg, lc=lc)
            f.loading = False
            f.n_commit += 1
            r.log.info("FPTAB commit gen %08x crc %08x phr %d: %d host rows match; LC rows -> ue_ulstage; tab_gen %s",
                       gen, crc, phr, len(HOST_LIST), f"{tg:#06x} (word {FPT_GEN})" if f.det["tab_gen"] else f"not used (ue_ulgrant {f.det.get('version')})")
            tgs = f"{tg:04x}" if f.det["tab_gen"] else "none"
            return f"OK FPTAB gen={gen:08x} tab_gen={tgs} crc={crc:08x}"
        try:
            first = int(p["first"], 0)
            raw = bytes.fromhex(p["hex"])
        except (KeyError, ValueError):
            f.n_refused += 1
            raise r.Refused("FPTAB first=<row> hex=<8 hex digits per LE word> | FPTAB commit gen= crc= phr_cfg=")
        nw = len(raw) // 4
        if len(raw) % 4 or not 1 <= nw <= 64:
            f.n_refused += 1
            raise r.Refused(f"FPTAB: {len(raw)} bytes = not 1..64 whole words")
        rows = range(first, first + nw)
        out = [x for x in rows if x not in HOST_ROWS]
        if out:
            f.n_refused += 1
            raise r.Refused(f"FPTAB: rows {out[0]}..{out[-1]} are not host rows (daemon-owned or outside 0..{FPT_WORDS - 1})")
        if not f.loading:                              # a new load: nothing armable until its commit
            f.loading, f.committed = True, None
            set_gen(r, 0)                              # FIRST: word 1023 = 0 before any row
        vals = [int.from_bytes(raw[4 * i:4 * i + 4], "little") for i in range(nw)]
        for x, v in zip(rows, vals):
            tab_wr(r, x, v)
        bad = [x for x, v in zip(rows, vals) if tab_rd(r, x) != v]
        if bad:
            raise r.Fault(f"FPTAB: read-back of rows {bad[:4]} differs")
        f.n_lines += 1
        return f"OK FPTAB first={first} n={nw}"


def state_keys(r):
    """U9STATE keys (only with ue_ulgrant in the bitstream; absent = 0 for the host)"""
    f, u = r.fp, r.cfg["u9"]
    s = dict(fpusch_en=int(u["fpusch_en"]) if f.det["tab"] else 0,
             fpusch_mode=(int(u["fpusch_mode"]) & 3 if int(u["fpusch_en"]) else 0) if f.det["tab"] else 0,
             fpusch_tab=int(f.det["tab"]), fpusch_tab_reg=int(f.det["tab_gen"]),
             fpusch_tab_gen=f"{f.committed['gen']:08x}" if f.committed else "0")
    if f.det["tab"]:
        s["fpusch_armed"] = int(armed(r))
        s["fpusch_stg_hi"], s["fpusch_stg_lo"] = int(u["fpusch_stg_hi"]), int(u["fpusch_stg_lo"])
    return s
