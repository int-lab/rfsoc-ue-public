"""The DMA ring between the fabric and the processors, as the radio daemon sets it up. This is the module WITH R5 support (ring R and ring S).

The daemon
  1. finds the two ring cores ue_ringw (board -> software) and ue_ringr (software -> board) in the .hwh and adds their registers to its tables,
  2. halts both, allocates the buffers (pynq.allocate: physically contiguous, cached), writes addresses, sizes and interrupt settings into the cores and writes
     the hand-over file /dev/shm/ue_ring.json, so that the UE program can map the rings,
  3. switches software -> board on at once and board -> software at START,
  4. halts both cores at STOP, at exit, before a bitstream load and on a fault, and only then frees the buffers,
  5. checks the width of the memory port HP0 (128 bit) at every CONFIG.
Ring A is the A53's. Ring R (the R5's receive ring: control-channel records and slot ticks) is opened only when the flag file /dev/shm/ue_ring_r5.json exists
and carries "approval": "R5S1_APPROVED_A1=yes"; ring S (the R5's jobs to the fabric) only when it also carries "approval_a2": "R5S1_APPROVED_A2=yes".
r5s2_board.sh arm_a2 writes that file. Before the daemon halts the rings it asks the R5 to stop using the fabric (quiesce) and waits for the answer.
The ring cores are reached only by address, never as attributes of the PYNQ overlay object: that would open the interrupt device that the UE program needs."""
import json
import logging
import os
import time
import xml.etree.ElementTree as ET

log = logging.getLogger("ue_radiod")

# register tables (offset, bits): x ue_ringw_hw.h / x ue_ringr_hw.h
REG_RINGW = dict(base_a=(0x10, 64), base_r=(0x1C, 64), desc_a=(0x28, 64), desc_r=(0x34, 64), n_log2_a=(0x40, 8),
                 n_log2_r=(0x48, 8), cons_a=(0x50, 32), cons_r=(0x58, 32), cls_r=(0x60, 32), cls_urgent=(0x68, 32),
                 holdoff=(0x70, 16), n_max=(0x78, 16), tick_us=(0x80, 8), wd_ms=(0x88, 16), ctl=(0x90, 8),
                 prod_a=(0x98, 32), prod_r=(0xA8, 32), frames_a=(0xB8, 32), frames_r=(0xC8, 32), drop_full_a=(0xD8, 32),
                 drop_full_r=(0xE8, 32), drop_len=(0xF8, 32), drop_off=(0x108, 32), irqs_a=(0x118, 32), irqs_r=(0x128, 32),
                 wd_cnt=(0x138, 32), fifo_hwm=(0x148, 32), state=(0x158, 32))
REG_RINGR = dict(base_a=(0x10, 64), base_r=(0x1C, 64), desc_a=(0x28, 64), desc_r=(0x34, 64), n_log2_a=(0x40, 8),
                 n_log2_r=(0x48, 8), prod_a=(0x50, 32), prod_r=(0x58, 32), ctl=(0x60, 8), cons_a=(0x68, 32),
                 cons_r=(0x78, 32), frames_a=(0x88, 32), frames_r=(0x98, 32), bad_len_a=(0xA8, 32), bad_len_r=(0xB8, 32),
                 seq_gap_a=(0xC8, 32), seq_gap_r=(0xD8, 32), state=(0xE8, 32))
RING_REGS = {"ue_ringw": REG_RINGW, "ue_ringr": REG_RINGR}
# bit widths = the drivers' BITS_*_DATA defines (tick_us 8 bit: 150 MHz still fits); a width only masks the read-back
RINGW_COUNTERS = ("prod_a", "frames_a", "drop_full_a", "drop_len", "drop_off", "irqs_a", "wd_cnt", "fifo_hwm", "state",
                  "prod_r", "frames_r", "drop_full_r", "irqs_r")
RINGR_COUNTERS = ("cons_a", "frames_a", "bad_len_a", "seq_gap_a", "state", "cons_r", "frames_r", "bad_len_r", "seq_gap_r")
CTL_EN_A, CTL_EN_R, CTL_CLR = 0x1, 0x2, 0x4
SLOT_B, DESC_B = 8192, 16
CLS_URGENT_DEF = (1 << 0x15) | (1 << 0x1A) | (1 << 0x13) | (1 << 0x1F)     # DCI_REC, SLOT_TICK, TB_REC, ULG_REC
AFIFM2 = 0xFD380000            # S_AXI_HP0_FPD = AFIFM2 (UG1087): RDCTRL +0x00, WRCTRL +0x14, bits [1:0] 0 = 128 bit
DEFAULTS = dict(n_log2_b2s=11,         # ring A board -> A53: 2 048 x 8 KiB = 16 MiB
                n_log2_s2b=9,          # ring A A53 -> board: 512 x 8 KiB = 4 MiB
                holdoff_us=50, n_max=16, wd_ms=100, cls_urgent=CLS_URGENT_DEF, cls_r=0,
                handover="/dev/shm/ue_ring.json", halt_timeout_s=0.2,
                r5_flag="/dev/shm/ue_ring_r5.json", n_log2_r=8)   # ring R request file, 256 x 8 KiB by default
R5_APPROVAL = "R5S1_APPROVED_A1=yes"
R5_APPROVAL_A2 = "R5S1_APPROVED_A2=yes"   # ring S (ue_ringr ring R) + the R5 quiesce
RS_BUF_LOG2 = 18                          # ring S buffer 256 KiB: slots (<= 16 x 8 KiB) at +0, descriptors at +128 KiB
R5S2_PA_FILE = "/dev/shm/ue_r5s2_pa.json"
R5S2_FW = "ue_r5_s2.elf"
R5S2_OFF, R5S2_MAGIC = 0x3C000, 0x32533552
CLS_R_ALLOWED = (1 << 0x15) | (1 << 0x1A) | (1 << 0x19) | (1 << 0x1F)  # RING_CLS_R_V3: DCI_REC, SLOT_TICK, MEAS_REC, ULG_REC
CLS_R_DEF = (1 << 0x15) | (1 << 0x1A)                                   # DCI_REC | SLOT_TICK
CLS_R_PLUMB = 1 << 0x1B   # STATS (1 / s, also without a cell): 1 in the flag file


def mpu_regions(pa, n):
    k_list = []
    while n > 0:
        k = 31
        while k > 5 and (pa & ((1 << k) - 1) or (1 << k) > n):
            k -= 1
        if k <= 5:
            return None
        k_list.append(k)
        pa, n = pa + (1 << k), n - (1 << k)
    return k_list


def detect(hwh_path):
    """-> None (no .hwh) or dict(has_ring, has_xg, bases{core: base}, ring_hz, tick_us, versions). has_ring = ue_ringw AND
    ue_ringr present; ring_hz = ue_ringw's clock in the .hwh; tick_us = clock ticks per us (the time base of its
    hold-off and watchdog)."""
    if not hwh_path or not os.path.exists(hwh_path):
        return None
    root = ET.parse(hwh_path).getroot()
    mods = {m.get("INSTANCE"): m for m in root.iter("MODULE")}
    has_xg = "gpio_eth" in mods
    has_ring = "ue_ringw" in mods and "ue_ringr" in mods
    ring_hz, vers = None, {}
    for c in ("ue_ringw", "ue_ringr"):
        if c in mods:
            vers[c] = (mods[c].get("VLNV") or "").split(":")[-1]
    if "ue_ringw" in mods:
        for p in mods["ue_ringw"].iter("PORT"):
            if p.get("NAME") == "ap_clk" and p.get("CLKFREQUENCY"):
                ring_hz = int(p.get("CLKFREQUENCY"))
    bases = {}
    for m in root.iter("MODULE"):
        mm = m.find("MEMORYMAP")
        if mm is None:
            continue
        for r in mm.findall("MEMRANGE"):
            if r.get("INSTANCE") in RING_REGS and (r.get("MASTERBUSINTERFACE") or "").startswith("M_AXI_HPM"):
                bases[r.get("INSTANCE")] = int(r.get("BASEVALUE"), 16)
    return dict(has_ring=has_ring, has_xg=has_xg, bases=bases, ring_hz=ring_hz,
                tick_us=int(round(ring_hz / 1e6)) if ring_hz else 100, versions=vers)


class RingDaemon:
    """ownership of the ring buffers + the two cores' control registers (one instance per daemon, created at load)."""

    def __init__(self, radio, det, cfg):
        self.r, self.hw, self.det = radio, radio.hw, det
        self.c = dict(DEFAULTS, **(cfg or {}))
        self.buf = {}                  # name -> pynq buffer (board) or dict(phys) (sim)
        self.gen = 0                   # +1 at every clear: the UE process re-syncs its indices when it changes
        self.w_en = False
        self.rr = None                 # ring R (dict(n_log2, cls) once requested + allocated), None = off
        self.rs = None                 # ring S, None = off

    def _a2_requested(self):
        p = self.c.get("r5_flag")
        try:
            with open(p) as f:
                return json.load(f).get("approval_a2") == R5_APPROVAL_A2
        except (OSError, ValueError, TypeError):
            return False

    # ---------------- ring R request ----
    def ring_r_request(self):
        """the flag file -> dict(n_log2, cls) or None (off). Every refusal is logged + traced"""
        p = self.c.get("r5_flag")
        if not p or not os.path.exists(p):
            return None
        try:
            with open(p) as f:
                req = json.load(f)
        except (OSError, ValueError) as e:
            log.error("ring R: flag file %s unreadable (%r): ring R stays OFF", p, e)
            self.hw.trace.ev("ring_r_refused", why="unreadable")
            return None
        if req.get("approval") != R5_APPROVAL:
            log.error("ring R: flag file %s without the approval token %s: ring R stays OFF", p, R5_APPROVAL)
            self.hw.trace.ev("ring_r_refused", why="no approval")
            return None
        n = int(req.get("n_log2_r", self.c["n_log2_r"]))
        cls = int(req.get("cls_r", CLS_R_DEF))
        allowed = CLS_R_ALLOWED
        if req.get("plumb_stats") == 1:          # + STATS (0x1B, 1 / s) = real frames for the R5
            allowed |= CLS_R_PLUMB
            cls |= CLS_R_PLUMB
        if not 4 <= n <= 12 or not cls or cls & ~allowed:
            log.error("ring R: n_log2_r %d (4..12) / cls_r %#x (subset of %#x) refused: ring R stays OFF", n, cls, CLS_R_ALLOWED)
            self.hw.trace.ev("ring_r_refused", why="bad size / class")
            return None
        a2 = req.get("approval_a2") == R5_APPROVAL_A2
        rsn = int(req.get("n_log2_s", 4))
        if a2 and not 2 <= rsn <= 4:
            log.error("ring S: n_log2_s %d (2..4) refused: ring S stays OFF", rsn)
            self.hw.trace.ev("ring_s_refused", why="bad size")
            a2 = False
        return dict(n_log2=n, cls=cls, a2=a2, rs_n_log2=rsn)

    # ---------------- the R5 quiesce ----
    def r5_quiesce(self, why):
        """before every halt (= before a bitstream load / ring clear / exit): the R5 stops every access to the fabric (q_req
        -> q_ack, <= 20 ms). The UE program may still have the R5's page mapped, so it is told first ("detach": 1
        in its file; it also sees q_req), and the R5 is stopped ONLY when it has left the page (g_magic 0, <= 300
        ms) or no UE program runs; otherwise the R5 stays loaded but quiet until the UE is gone."""
        c = self.c
        if self.hw.sim and not c.get("r5q_test"):
            self.hw.trace.ev("r5_quiesce", why=why)
            return
        import glob
        running = []
        for d in sorted(glob.glob(c.get("r5q_rproc", "/sys/class/remoteproc/remoteproc*"))):
            try:
                fw = open(os.path.join(d, "firmware")).read().strip()
                st = open(os.path.join(d, "state")).read().strip()
            except OSError:
                continue
            if fw == R5S2_FW and st == "running":
                running.append(d)
        if not running:
            return
        gf = c.get("r5q_glue_file", "/dev/shm/ue_r5s2.json")
        try:   # the glue's stop request (it polls its file every 200 ms; the page's q_req below is faster)
            with open(gf) as f:
                txt = f.read()
            if '"detach": 0' in txt:
                with open(gf + ".tmp", "w") as f:
                    f.write(txt.replace('"detach": 0', '"detach": 1'))
                os.replace(gf + ".tmp", gf)
        except OSError:
            pass
        ue_running = c.get("r5q_ue_running") or (lambda: os.system("pidof nr-uesoftmodem > /dev/null 2>&1") == 0)
        acked = glue_ok = None
        try:
            with open(c.get("r5q_pa_file", R5S2_PA_FILE)) as f:
                pa = int(json.load(f)["pa"])
            import mmap, struct
            fd = os.open(c.get("r5q_mem", "/dev/mem"), os.O_RDWR | os.O_SYNC)
            try:
                m = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=pa + R5S2_OFF)
                if struct.unpack_from("<I", m, 0)[0] == R5S2_MAGIC:
                    q = (struct.unpack_from("<I", m, 192)[0] + 1) & 0xFFFFFFFF
                    struct.pack_into("<II", m, 196, {"load": 1, "clear": 2}.get(why, 4), os.getpid())
                    struct.pack_into("<I", m, 192, q)
                    t0 = time.time()
                    while time.time() - t0 < 0.02:
                        if struct.unpack_from("<I", m, 92)[0] == q:
                            acked = (time.time() - t0) * 1e3
                            break
                        time.sleep(0.0005)
                    if ue_running():   # the glue's ack: its last write (g_magic = 0)
                        t1 = time.time()
                        while time.time() - t1 < float(c.get("r5q_glue_wait_s", 0.3)):
                            if struct.unpack_from("<I", m, 128)[0] == 0:
                                glue_ok = True
                                break
                            time.sleep(0.002)
                        glue_ok = bool(glue_ok)
                    else:
                        glue_ok = True
                else:
                    log.error("r5 quiesce: no R5 page magic at %#x: nothing written", pa + R5S2_OFF)
                m.close()
            finally:
                os.close(fd)
        except (OSError, ValueError, KeyError) as e:
            log.error("r5 quiesce: page handshake skipped (%r)", e)
            glue_ok = not ue_running()
        stopped = []
        if glue_ok:
            for d in running:
                try:
                    with open(os.path.join(d, "state"), "w") as f:
                        f.write("stop")
                    stopped.append(os.path.basename(d))
                except OSError as e:
                    log.error("r5 quiesce: remoteproc stop of %s failed (%r)", d, e)
        self.hw.trace.ev("r5_quiesce", why=why, acked_ms=acked, glue=glue_ok, stopped=len(stopped))
        log.warning("r5 quiesce (%s): q_ack %s; glue %s; remoteproc %s", why, "in %.2f ms" % acked if acked is not None else "NOT seen",
                    "left the page" if glue_ok else "did NOT ack (UE runs)",
                    ("stopped " + ",".join(stopped)) if stopped else "NOT stopped: the R5 stays loaded + quiesced (no PL access), its "
                    "memory stays the R5's until the UE is gone")

    def _alloc_nc(self, name, nbytes):
        """ring R buffers: non-cacheable (the kernel cleans + invalidates at allocation; the A53 never maps them cached),
        zeroed (a zero descriptor = no frame: the R5's first-lap rule)"""
        if self.hw.sim:
            return self._alloc(name, nbytes)
        from pynq import allocate
        b = allocate(shape=(nbytes,), dtype="u1", cacheable=False)
        b[:] = 0
        self.buf[name] = b
        phys = int(b.device_address)
        if phys % 4096 or phys + nbytes > 0x80000000:
            raise RuntimeError(f"ring R buffer {name} at {phys:#x} + {nbytes}: not 4 KiB aligned or above 2 GiB")
        return phys

    def _free_one(self, name):
        b = self.buf.pop(name, None)
        if b is not None and hasattr(b, "freebuffer"):
            b.freebuffer()

    # ---------------- registers ----------------
    def wr(self, core, name, v):
        self.hw.wr(core, name, int(v))

    def rd(self, core, name):
        return self.hw.rd(core, name)

    def halt(self, core, why, timeout=None):
        """ctl = 0, then wait until state & 3 == 0 (no DDR access in flight or to start); True when idle"""
        self.wr(core, "ctl", 0)
        t0, to = time.time(), self.c["halt_timeout_s"] if timeout is None else timeout
        while True:
            st = self.rd(core, "state")
            if st & 3 == 0:
                self.hw.trace.ev("ring_halt", core=core, why=why, state=st)
                return True
            if time.time() - t0 > to or self.hw.sim:
                log.error("ring: %s did not go idle within %.0f ms (state %#x): buffers are NOT freed", core, to * 1e3, st)
                self.hw.trace.ev("ring_halt_fail", core=core, why=why, state=st)
                return False
            time.sleep(0.001)

    def halt_all(self, why):
        if self.rs is not None or self._a2_requested():
            self.r5_quiesce(why)                  # the R5 off the PL BEFORE the ring cores halt / clear / a load
        ok = self.halt("ue_ringw", why) & self.halt("ue_ringr", why)
        self.w_en = False
        return ok

    # ---------------- buffers ----------------
    def _alloc(self, name, nbytes):
        if self.hw.sim:
            phys = 0x30000000 + 0x02000000 * len(self.buf)          # fake, 32 MiB apart (only for the register trace)
            self.buf[name] = dict(phys=phys, size=nbytes)
            return phys
        from pynq import allocate
        b = allocate(shape=(nbytes,), dtype="u1", cacheable=True)
        self.buf[name] = b
        phys = int(b.device_address)
        if phys % 4096 or phys + nbytes > 0x80000000:
            raise RuntimeError(f"ring buffer {name} at {phys:#x} + {nbytes}: not 4 KiB aligned or above HP0_DDR_LOW (2 GiB)")
        return phys

    def free(self, why):
        """only after a successful halt of both cores"""
        if not self.buf:
            return
        if not self.halt_all(why):
            log.error("ring: %d buffers kept allocated (a core did not halt): the daemon must not load another overlay", len(self.buf))
            return
        for b in self.buf.values():
            if hasattr(b, "freebuffer"):
                b.freebuffer()
        self.buf = {}
        self.rr = None                            # ring R freed with the rest
        self.rs = None
        try:
            os.remove(self.c["handover"])
        except OSError:
            pass

    def setup(self, why):
        """bring-up (after the overlay load + rf_clk lock): halt, clear, allocate, program; ue_ringr ring A enabled"""
        self.halt_all(why)
        nb, ns = int(self.c["n_log2_b2s"]), int(self.c["n_log2_s2b"])
        if not (4 <= nb <= 16 and 4 <= ns <= 16):
            raise ValueError(f"ring sizes n_log2_b2s {nb} / n_log2_s2b {ns} outside 4..16")
        if not self.buf:
            a = dict(w_slots=self._alloc("w_slots", SLOT_B << nb), w_desc=self._alloc("w_desc", max(4096, DESC_B << nb)),
                     r_slots=self._alloc("r_slots", SLOT_B << ns), r_desc=self._alloc("r_desc", max(4096, DESC_B << ns)))
            self.phys = a
            req = self.ring_r_request()                            # ring R only with the flag file
            if req:
                n = req["n_log2"]
                rs, rd = SLOT_B << n, max(4096, DESC_B << n)
                ps, pd = self._alloc_nc("r5_slots", rs), self._alloc_nc("r5_desc", rd)
                ks, kd = mpu_regions(ps, rs), mpu_regions(pd, rd)
                ms, md = (4, 1) if req.get("a2") else (6, 2)
                if ks is None or kd is None or len(ks) > ms or len(kd) > md:
                    log.error("ring R: buffers %#x + %#x / %#x + %#x need %s / %s R5 MPU regions (max 6 / 2): ring R stays OFF",
                              ps, rs, pd, rd, ks, kd)
                    self.hw.trace.ev("ring_r_refused", why="mpu cover")
                    self._free_one("r5_slots"), self._free_one("r5_desc")
                else:
                    self.rr = dict(n_log2=n, cls=req["cls"], slots=ps, desc=pd, mpu=(len(ks), len(kd)))
                    if req.get("a2"):
                        pb = self._alloc_nc("r5_rings", 1 << RS_BUF_LOG2)
                        if pb % (1 << RS_BUF_LOG2):
                            log.error("ring S: buffer %#x not 256-KiB aligned (one R5 MPU region): ring S stays OFF", pb)
                            self.hw.trace.ev("ring_s_refused", why="alignment")
                            self._free_one("r5_rings")
                        else:
                            self.rs = dict(n_log2=req["rs_n_log2"], buf=pb, buf_log2=RS_BUF_LOG2, slots=pb, desc=pb + (1 << (RS_BUF_LOG2 - 1)))
        a = self.phys
        rr, rs = self.rr, self.rs
        tick = int(self.det["tick_us"])
        for core in ("ue_ringw", "ue_ringr"):
            self.wr(core, "ctl", CTL_CLR)                          # indices, seq, counters = 0
        regs = [("ue_ringw", "base_a", a["w_slots"]), ("ue_ringw", "desc_a", a["w_desc"]), ("ue_ringw", "n_log2_a", nb),
                ("ue_ringw", "base_r", rr["slots"] if rr else 0), ("ue_ringw", "desc_r", rr["desc"] if rr else 0),
                ("ue_ringw", "n_log2_r", rr["n_log2"] if rr else 0),
                ("ue_ringw", "cls_r", rr["cls"] if rr else int(self.c["cls_r"])), ("ue_ringw", "cls_urgent", int(self.c["cls_urgent"])),
                ("ue_ringw", "holdoff", int(self.c["holdoff_us"])), ("ue_ringw", "n_max", int(self.c["n_max"])),
                ("ue_ringw", "tick_us", tick), ("ue_ringw", "wd_ms", int(self.c["wd_ms"])),
                ("ue_ringw", "cons_a", 0), ("ue_ringw", "cons_r", 0),
                ("ue_ringr", "base_a", a["r_slots"]), ("ue_ringr", "desc_a", a["r_desc"]), ("ue_ringr", "n_log2_a", ns),
                ("ue_ringr", "base_r", rs["slots"] if rs else 0), ("ue_ringr", "desc_r", rs["desc"] if rs else 0),
                ("ue_ringr", "n_log2_r", rs["n_log2"] if rs else 0),
                ("ue_ringr", "prod_a", 0), ("ue_ringr", "prod_r", 0)]
        for c, n, v in regs:
            self.wr(c, n, v)
        bad = [(c, n, v, self.rd(c, n)) for c, n, v in regs if self.rd(c, n) != v & ((1 << RING_REGS[c][n][1]) - 1)]
        for core in ("ue_ringw", "ue_ringr"):
            self.wr(core, "ctl", 0)                                # leave clear
        if bad:
            raise RuntimeError(f"ring register read-back mismatch: {bad}")
        self.wr("ue_ringr", "ctl", CTL_EN_A | (CTL_EN_R if rs else 0))  # software -> board from bring-up on (REGW before START);
        # + ring S (the R5's jobs; empty until the R5 publishes)
        self.gen += 1
        self.handover(why)
        self.hw.trace.ev("ring_setup", why=why, gen=self.gen, tick_us=tick, n_log2_b2s=nb, n_log2_s2b=ns, **{k: hex(v) for k, v in a.items()})
        log.info("ring (%s): board->A53 %d x 8 KiB at %#x (desc %#x), A53->board %d x 8 KiB at %#x (desc %#x), tick_us %d "
                 "(ring clock %s Hz), holdoff %d us, n_max %d, wd %d ms, cls_urgent %#x, cls_r %#x (ring R off), gen %d",
                 why, 1 << nb, a["w_slots"], a["w_desc"], 1 << ns, a["r_slots"], a["r_desc"], tick, self.det["ring_hz"],
                 self.c["holdoff_us"], self.c["n_max"], self.c["wd_ms"], self.c["cls_urgent"], self.c["cls_r"], self.gen)
        if rs:
            self.hw.trace.ev("ring_s_on", n_log2=rs["n_log2"], buf=hex(rs["buf"]), desc=hex(rs["desc"]))
            log.warning("ring S ON: ue_ringr ring R %d x 8 KiB at %#x (desc %#x), one 256-KiB buffer; ctl EN_A|EN_R; "
                        "the R5 quiesce runs before every halt", 1 << rs["n_log2"], rs["slots"], rs["desc"])
        if rr:
            self.hw.trace.ev("ring_r_on", n_log2=rr["n_log2"], cls=hex(rr["cls"]), slots=hex(rr["slots"]), desc=hex(rr["desc"]))
            log.warning("ring R ON (%s): %d x 8 KiB at %#x (desc %#x), cls_r %#x, R5 MPU regions %s; EN_R at START",
                        self.c["r5_flag"], 1 << rr["n_log2"], rr["slots"], rr["desc"], rr["cls"], rr["mpu"])

    def handover_dict(self, why):
        """the UE process's view: physical addresses, sizes, the cores' register bases and offsets, the generation"""
        d = dict(gen=self.gen, why=why, t=time.time(), tick_us=self.det["tick_us"], ring_hz=self.det["ring_hz"],
                 slot_b=SLOT_B, desc_b=DESC_B, n_log2_b2s=int(self.c["n_log2_b2s"]), n_log2_s2b=int(self.c["n_log2_s2b"]),
                 phys={k: v for k, v in self.phys.items()}, bases=self.det["bases"],
                 regs={c: {n: o for n, (o, _) in t.items()} for c, t in RING_REGS.items()},
                 uio="/dev/uio4 (read / write only, never mmap: its reg is 0xA0000000)")
        n = getattr(self.r, "net", None)          # the A53 -> board frames' header (ue_rxp checks dst MAC / IP / port)
        if n:
            d["wire"] = {k: n[k] for k in ("board_mac", "board_ip", "board_port", "host_mac", "host_ip", "host_port") if k in n}
        if self.rr:                               # last key, names the plugin never searches for (rr_*)
            d["ring_r"] = dict(rr_on=1, rr_n_log2=self.rr["n_log2"], rr_slots=self.rr["slots"], rr_desc=self.rr["desc"],
                               rr_cls=self.rr["cls"], rr_approval="A1")
            if self.rs:                           # ring S for the agent's R5S2_T_RINGS (p0 = prod_r = cons_r after the
                                                  # clear)
                d["ring_r"].update(rs_on=1, rs_n_log2=self.rs["n_log2"], rs_buf=self.rs["buf"], rs_buf_log2=self.rs["buf_log2"],
                                   rs_slots=self.rs["slots"], rs_desc=self.rs["desc"], rs_p0=0, rr_approval="A1+A2")
        return d

    def handover(self, why):
        d = self.handover_dict(why)
        if self.hw.sim:
            self.hw.trace.ev("ring_handover", **{k: v for k, v in d.items() if k in ("gen", "tick_us", "n_log2_b2s", "n_log2_s2b")})
            return
        tmp = self.c["handover"] + ".tmp"
        with open(tmp, "w") as f:
            json.dump(d, f, indent=1)
        os.replace(tmp, self.c["handover"])

    # ---------------- run control ----------------
    def start(self):
        """START: board -> software ring A on. Indices continue (the UE process keeps its cons_a)."""
        self.wr("ue_ringw", "ctl", CTL_EN_A | (CTL_EN_R if self.rr else 0))   # EN_R only with ring R
        self.w_en = True
        self.hw.trace.ev("ring_en", core="ue_ringw")

    def stop(self, why):
        self.halt("ue_ringw", why)
        self.w_en = False

    # ---------------- checks / stats ----------------
    def afi_guard(self, fix=True):
        """HP0 (AFIFM2) fabric width must read 0 (128 bit) in RDCTRL / WRCTRL bits [1:0] (PYNQ sets it from the .hwh's
        C_SAXIGP2_DATA_WIDTH at the load; a wrong width corrupts every ring beat silently)."""
        if self.hw.sim:
            self.hw.trace.ev("afi_hp0", rdctrl="sim", wrctrl="sim", ok="True")
            return dict(rdctrl="sim", wrctrl="sim", ok=True)
        from pynq import MMIO
        m = MMIO(AFIFM2, 0x1000)
        rd, wr = m.read(0x00), m.read(0x14)
        d = dict(rdctrl=hex(rd), wrctrl=hex(wr), ok=(rd & 3) == 0 and (wr & 3) == 0)
        if fix and not d["ok"]:
            m.write(0x00, rd & ~3)
            m.write(0x14, wr & ~3)
            d.update(fixed=True, rdctrl_after=hex(m.read(0x00)), wrctrl_after=hex(m.read(0x14)))
            log.warning("ring: HP0 (AFIFM2) width was not 128 bit: %s", d)
        self.hw.trace.ev("afi_hp0", **{k: str(v) for k, v in d.items()})
        return d

    def stats(self):
        c = {"ringw_" + k: self.rd("ue_ringw", k) for k in RINGW_COUNTERS}
        c.update({"ringr_" + k: self.rd("ue_ringr", k) for k in RINGR_COUNTERS})
        c["ring_gen"], c["ring_w_en"] = self.gen, int(self.w_en)
        c["ring_wd_flag"] = int(c["ringw_state"] >> 2 & 1)
        return c
