"""c1_stats.py - turns the UE program's STATS line into numbers and holds the limits. Used by c1_watch.py.
Keys: the uplink path in the fabric (fp_*), its driver, the UE program's connection to it, c1_* = the standalone UE's own counters, the uplink job core's verdicts."""
import json, os, re, sys

def kv(line):
    return dict(re.findall(r"(?:^|\s)([A-Za-z_][A-Za-z_0-9]*)=(\S+)", line))

def nums(f, k, n=0):
    v = []
    for x in f.get(k, "").split("/"):
        try:
            v.append(float(x) if "." in x else int(x))
        except ValueError:
            break
    return v + [0] * (n - len(v))

def parse(line):
    f = kv(line)
    if "fp_on" not in f:
        return None
    g = lambda k, d=0: nums(f, k, 1)[0] if k in f else d
    c = nums(f, "fp_cons", 6); sh = nums(f, "fp_sh", 7); rec = nums(f, "fp_rec", 5); pad = nums(f, "fp_pad", 2)
    u = nums(f, "c1_uci", 5); cp = nums(f, "c1_pad", 4); ref = {}
    for x in f.get("fp_ref", "none").split(","):
        if ":" in x:
            n, v = x.split(":"); ref[n] = int(v)
    m = re.search(r"drv live=(\d+) .*? st=(\d+) ep_n=(\d+) arm=(\d+) dis=(\d+)\(ra (\d+) cfg (\d+) chk (\d+) stop (\d+)\)", line)
    d = dict(zip("live st ep_n arm dis dis_ra dis_cfg dis_chk dis_stop".split(), [int(x) for x in m.groups()])) if m else {}
    r = dict(on=g("fp_on"), arm_st=g("fp_arm"), mode=g("fp_mode"), cons_tbs=c[0], cons_geo=c[1], cons_harq=c[2], cons_rv=c[3], cons_tb=c[4], cons_ph=c[5],
             unseen=g("fp_unseen"), rec_gap=g("fp_rec_gap"), nohook=g("fp_nohook"), nh=nums(f, "c1_nh", 3) if "c1_nh" in f else None, dcimiss=g("dci_missing"), new=rec[0], retx=rec[1], refused=rec[2], framed=rec[3],
             ndi=nums(f, "fp_ndi", 2)[0], rnt=nums(f, "fp_ndi", 2)[1], paired=g("fp_paired"), cons_air=g("fp_cons_air"), sh_air=sh[0], sh_dtx=sh[1],
             sh_norec=sh[2] + sh[3], sh_lost=sh[4], sh_oai=sh[5], sh_rnt=sh[6], sh_lag=nums(f, "fp_shlag", 2)[0], guard=f.get("fp_guard", "?"), ref=ref,
             pad=pad[0], tb=pad[1], served_slots=nums(f, "fp_glue", 2)[0], host_in_served=nums(f, "fp_glue", 2)[1], shwait=nums(f, "fp_shwait", 2),
             tb_checked=nums(f, "fp_tb", 3)[0], tb_unchecked=nums(f, "fp_tb", 3)[2], stg_refused=nums(f, "fp_stg", 4)[2], armwhy=f.get("fp_armwhy", "?"), drv=d,
             gave_up=g("gave_up"), gen_off=g("gen_off"), send_err=g("send_err"), unseen_rs=g("unseen_rs"), froff_extra=g("froff_extra"),
             ul_kept=g("ul_kept"), ul_late=g("ul_late"), ul_rej=g("ul_rej"), ul_dup=g("ul_dup"), ul_fmt=0, guard_us=g("ul_guard_us"), hold_us=g("ul_hold_us"),
             c1=nums(f, "c1", 4), low=g("c1_low"), skip=nums(f, "c1_skip", 2), h5=nums(f, "c1_h5us", 6), h10=nums(f, "c1_h10us", 6), uci=u, cpad=cp,
             r5=nums(f, "r5s2", 6), pre=nums(f, "k32_pre", 4) if "k32_pre" in f else None, epe=nums(f, "k32_ep", 3), h5sw=nums(f, "h5", 2), back=sum(nums(f, "h5back", 2)) if "h5back" in f else None,
             armms=nums(f, "c1_armms", 3), probe=nums(f, "c1_probe", 4), fpoff=g("c1_fpoff"), ep=nums(f, "c1_ep", 4), chk_skip=g("c1_chk"), rtx=nums(f, "c1_rtx", 4) if "c1_rtx" in f else None, rtx4=dict(zip((3, 4, 8, 9, 13, 14, 18, 19), nums(f, "c1_rtx4", 8))) if "c1_rtx4" in f else None, s7=nums(f, "s7", 7) if "s7" in f else None, cons_rtx=nums(f, "c1_rtx", 4)[1], rtxd=f.get("c1_rtxd", ""), sdtx=g("c1_sdtx"), fk_st=nums(f, "fack_st", 8), fk_sent=g("fack_uci_sent"), fk_bad=g("fack_cons_bad"))
    d = lambda *k: sum(int(g(x)) for x in k)   # the downlink in shadow + the A53's own uplink, from the same line
    r["dl"] = dict(slots=d("dci_slots"), lost=d("dci_late", "dci_missing"), unsent=d("pdcch_unsent"), tb=d("tb_done"), nack=d("tb_nack"),
                   fb=d("tb_fallback", "tb_rec_late", "tb_nack_late"), txdl=d("tx_deadline_missed"), mtfb=d("mt_fb"), mtok=d("mt_ok"), ulst=d("ul_stat"), ulkept=d("ul_kept"), ulbad=d("ul_late", "ul_rej"), uldup=d("ul_dup"))
    m = re.search(r"slotcpu win cpu=(\d+)/([0-9.]+)/\d+/(\d+)/(\d+)/(\d+)", line)
    r["cpu"] = [float(m.group(2)), int(m.group(3)), int(m.group(4))] if m else [0, 0, 0]
    return r

REF = dict(lost="mean 0.2, largest 4", unsent="mean 0, largest 1", fb="mean 0, largest 20", txdl="0", ulkept="mean 0.2, largest 4", nack="mean 3.7, largest 291", tb="11 200-14 400", cpu="220-233 us, p99 452-519")
def reports(r):
    """UL slots the fabric reports as sent by itself: new TB + retransmission + header-only (a refused grant's slot gets a header-only report of its own)"""
    return r["new"] + r["retx"] + r["framed"]
MISS_MAX = 20
KEEP = ("dl", "h5", "h10", "cpu", "new", "retx", "framed", "arm_st", "drv", "fk_st", "cpad", "back")
# ---- the limits of a run below K2 4 and the early-warning limits, each with its reason ----
SKIP_MAX = 250      # K2 < rx2tx: grants in a row nobody could serve (the attach). 250, not 70: the first table load
                    # alone makes up to 141, the gNB gives up at 400 (the new confs' pusch_FailureThres), and the UE
                    # itself starts a random access after 64 SRs x 5 ms = 320 ms = ~256 grants
ARMGAP = {True: (60, 20), False: (150, 40)}
def preloaded(r):
    """the fabric's tables were on the board before the random access, from a file of the same K2: pre-load done, and the file needed no rewrite"""
    return bool(r and r["pre"] and r["pre"][0] > 0 and r["pre"][2] == 0 and r["pre"][3] == 0)
def r5win(r):
    """the R5's PDCCH window was armed once"""
    return len(r["r5"]) > 5 and r["r5"][5] > 0
PREWIN_MAX = 150    # ... but never more than this many (3 x the worst estimate): then something else is wrong
PREWIN_LOOKS = 9    # ... and ue20 waits ~90 s for the window, no longer
def prewin_free(k2):
    """K2 2 only: before the R5 sends the PDCCH jobs, the A53's downlink records must be there within 320 us of the slot
    and 2-6 % are not: reported, not judged. With K2 3 it is 820 us: judged from the start"""
    return k2 == 2
def window(p, q):
    """p, q = two parse() results -> the differences of the ~10 s between them; None if it is the same line"""
    w = {k: q["dl"][k] - p["dl"][k] for k in q["dl"]}
    if w["slots"] <= 0:
        return None
    n = q["h5"][0] - p["h5"][0]
    w["h5n"] = n; w["h5"] = (q["h5"][0] * q["h5"][1] - p["h5"][0] * p["h5"][1]) / n if n > 0 else 0.0; w["h5o"] = q["h5"][5] - p["h5"][5]
    n = q["h10"][0] - p["h10"][0]
    w["h10"] = (q["h10"][0] * q["h10"][1] - p["h10"][0] * p["h10"][1]) / n if n > 0 else 0.0
    w["cpu"] = q["cpu"]
    own = p["arm_st"] == q["arm_st"] == 2 and all(p["drv"].get(k) == q["drv"].get(k) for k in ("ep_n", "arm", "dis"))
    w["miss"] = reports(q) - reports(p) - w["ulst"] if own else None
    a, b = p.get("fk_st"), q.get("fk_st"); w["ucilate"], w["uci"] = (b[1] - a[1], sum(b[:7]) - sum(a[:7])) if a and b else (0, 0)   # the fabric's own count of late PUCCH
                                                                                                                                    # jobs
    w["new"] = q["new"] - p["new"]; c, d = p.get("cpad"), q.get("cpad"); w["empty"] = d[3] - c[3] if c and d else 0; w["lock"] = False
    if c and d and w["new"] >= LOCK_MIN and w["empty"] > LOCK_EMPTY * w["new"]:
        if p.get("back") is not None and q.get("back") is not None: w["lock"] = p["back"] > 0 and q["back"] >= 0.98 * p["back"]
        else: w["lock"] = d[1] - c[1] > 0.5 * sum(y - x for x, y in zip(c[:3], d[:3]))
    return w
MACERR = r"residual UL MAC PDU|unknown LCID|invalid LCID|MAC PDU|nr_process_mac_pdu|wrong.*(lcid|length)"
MACERR += r"|Invalid PDU|unknown MAC header|LCID [0-9a-fA-F]+ not handled yet|PHR not supported"
RNTI = re.compile(r"(?:RNTI|UE)[ :=]*(?:0x)?([0-9a-fA-F]{1,4})\b(?!-)")
def mac_complaints(txt, ours):
    """complaints about uplink MAC PDUs -> (ours or without an RNTI, {rnti of another UE: count}, the first of ours). ours = every RNTI our UE had.
    OAI prints two lines per bad PDU and only one of them names the UE: 'Residual UL MAC PDU' belongs to the 'Invalid PDU' line before it, 'LCID x not
    handled yet' to the 'RNTI y .. unknown MAC header (LCID = 0xx)' line after it. A line that cannot be tied to another UE counts as ours."""
    our = {int(x, 16) for x in ours if x}; n, other, first, owner = 0, {}, "", None   # owner: whose hex line comes next
    L = [l for l in txt.split("\n") if re.search(MACERR, l) and "sch_rounds" not in l]
    for i, l in enumerate(L):
        m = RNTI.search(l); who = int(m.group(1), 16) if m else None
        if "Residual UL MAC PDU" in l: who, owner = owner, None
        elif "Invalid PDU" in l: owner = who
        k = re.search(r"LCID ([0-9a-fA-F]+) not handled yet", l)
        if k and i + 1 < len(L):
            q = re.search(r"unknown MAC header \(LCID = 0x([0-9a-fA-F]+)\)", L[i + 1]); m = RNTI.search(L[i + 1])
            if q and m and int(q.group(1), 16) == int(k.group(1), 16): who = int(m.group(1), 16)
        if who is None or who in our: n += 1; first = first or l.strip()[:160]
        else: other["%04x" % who] = other.get("%04x" % who, 0) + 1
    return n, other, first
def ue_rntis(uelog):
    """every RNTI our UE had in this run (its own log)"""
    return set(re.findall(r"RNTI (?:0x)?([0-9a-f]{4})\b", uelog)) - {"0000"}
def win_after(uelog):
    """seconds from our UE's first connection to the start of the R5's PDCCH window, from the UE's own log (None: no window, or no times in the log)"""
    s = lambda m: int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3)) if m else None
    a = s(re.search(r"^\[(\d\d):(\d\d):(\d\d\.\d+)\][^\n]*State = NR_RRC_CONNECTED", uelog, re.M)); b = s(re.search(r"^\[(\d\d):(\d\d):(\d\d\.\d+)\][^\n]*" + WINTXT, uelog, re.M))
    return None if a is None or b is None else (b - a) % 86400
WINTXT = r"r5s2: window armed from"
GNB_PER = 1.28      # s between two counter lines of the gNB for one UE (every 128 frames)
def gnb(txt, rnti, ours=(), win=None):
    """win = seconds from the attach to the R5's window: windtx / winerr = the counters of the gNB's first line after it"""
    """the newest counters of UE rnti in du.log text -> dict(ul=[r0, r1, r2, r3], dl=[..], uerr, derr, udtx, pdtx, mac, mcs) or None"""
    o = {}
    for k, d in (("ul", "ulsch"), ("dl", "pucch0")):
        m = re.findall(r"UE %s: %ssch_rounds ([0-9/]+), %ssch_errors (\d+), %s_DTX (\d+)" % (rnti, k, k, d), txt)
        if not m: return None
        o[k] = [int(x) for x in m[-1][0].split("/")]; o[k[0] + "err"] = int(m[-1][1]); o[("u" if k == "ul" else "p") + "dtx"] = int(m[-1][2])
    u = re.findall(r"UE %s: ulsch_rounds [0-9/]+, ulsch_errors (\d+), ulsch_DTX (\d+)" % rnti, txt); a = u[min(2, len(u) - 1)]
    o["armdtx"], o["armerr"] = int(a[1]), int(a[0])
    w = u[min(int(win / GNB_PER) + 1, len(u) - 1)] if win is not None else a; o["windtx"], o["winerr"] = max(int(w[1]), int(a[1])), max(int(w[0]), int(a[0]))
    o["mac"], o["mac_other"], o["mac1"] = mac_complaints(txt, set(ours) | {rnti}); o["mcs"] = ul_mcs(txt, rnti)
    return o
def ul_mcs(txt, rnti):
    """the uplink MCS of the loaded half of the gNB's 1.28-s lines (median), None without MCS text"""
    v = [(int(a), int(m)) for a, m in re.findall(r"UE %s: ulsch_rounds (\d+)/[^\n]*? MCS \(\d\) (\d+)" % rnti, txt)]
    d = [(b[0] - a[0], b[1]) for a, b in zip(v, v[1:]) if b[0] > a[0]]
    if len(d) < 4: return None
    top = max(x[0] for x in d); m = sorted(x[1] for x in d if x[0] > 0.5 * top); return m[len(m) // 2]
R1_MAX = 5.0; R1_REF_HARD = 2.0; R1_REF_GOAL = 1.5
def ul_ref(x):
    """--ul-ref: a number in %, or the report directory of a reference run -> dict(r1, n, mcs)"""
    try: v = float(x); return dict(r1=v, n=0, mcs=None) if 0 < v < 20 else None
    except ValueError: pass
    try: j = open(x + "/c1_judge.txt", errors="replace").read()
    except OSError: return None
    m = re.search(r"C1_GNB ([0-9a-f]{4}) UL: rounds (\d+)/(\d+)/", j)
    if not m or int(m.group(2)) < 1000: return None
    try: mcs = ul_mcs(open(x + "/du_ours.txt", errors="replace").read(), m.group(1))
    except OSError: mcs = None
    return dict(r1=100.0 * int(m.group(3)) / int(m.group(2)), n=int(m.group(2)), mcs=mcs)
def r1_bad(q, ref=None):
    """authority: (hard, goal) on the uplink's round-0 repeats"""
    n = max(q["ul"][0], 1); r1 = q["ul"][1]; s = 100.0 * r1 / n; h, g = [], []
    lim = min(R1_MAX, R1_REF_HARD * ref["r1"]) if ref else R1_MAX
    if s > lim and r1 > 100: h.append("%d of %d new uplink TBs = %.2f %% needed a repeat (<= %.2f %%%s)" % (r1, n, s, lim, ", %.1f x the reference's %.2f" % (R1_REF_HARD, ref["r1"]) if ref and lim < R1_MAX else ""))
    elif ref and s > R1_REF_GOAL * ref["r1"] and r1 > 100: g.append("uplink round-0 repeats %.2f %%, the reference %.2f %%" % (s, ref["r1"]))
    if ref and ref["mcs"] is not None and q["mcs"] is not None and q["mcs"] < ref["mcs"] - 3: g.append("the gNB lowered the uplink MCS to %d, the reference %d (a weaker uplink hides there)" % (q["mcs"], ref["mcs"]))
    return h, g
UL_LOSS = (0.3, 0.1); DL_LOSS = (5.0, 2.5); UL_RATE = 0.97; DL_RATE = 0.95; PAD_MAX = 80.0; UNDER = (50.0, 10.0)
def data(run):
    """the iperf3 UDP results of the run -> (text lines, hard, goal, number of uplink results)"""
    o, h, g, nu = [], [], [], 0; b = run + "/board/"
    try: T = open(b + "traffic.txt", errors="replace").read()
    except OSError: T = ""
    F = {}
    for s in re.findall(r"=== step (\S+)", T):
        w = s.split(":")
        if w[0] == "bidi" and len(w) == 4: F["bidi_dl_%s_%s.json" % (w[1], w[2])] = int(w[1]); F["bidi_ul_%s_%s.json" % (w[1], w[3])] = int(w[1])
        if w[0] in ("udl", "uul") and len(w) == 3: F["%s_%s.json" % (w[0], w[1])] = int(w[1])
    for f in sorted(F):
        up = f.startswith(("bidi_ul", "uul")); k = "UL" if up else "DL"
        try:
            j = json.load(open(b + f)); r = j["end"]["sum_received"]; a = j["start"]["test_start"]["target_bitrate"]; sec, rate, lost, n = r["seconds"], r["bits_per_second"], r["lost_packets"], r["packets"]
            if (j["start"]["test_start"]["reverse"] == 0) != up: raise ValueError("direction")
        except (OSError, ValueError, KeyError, TypeError) as e: h.append("%s: no usable result (%s)" % (f, type(e).__name__)); continue
        p = 100.0 * lost / max(n, 1); lim, fl = (UL_LOSS, UL_RATE) if up else (DL_LOSS, DL_RATE); nu += up
        o.append("%s %.2f of %.0f Mbit/s for %.0f s, lost %d of %d packets = %.4f %%" % (k, rate / 1e6, a / 1e6, sec, lost, n, p))
        if n < 100 or rate < fl * a: h.append("%s user data: only %.2f of %.0f Mbit/s arrived (>= %.0f %%)" % (k, rate / 1e6, a / 1e6, 100 * fl))
        if sec < 0.95 * F[f]: h.append("%s user data for %.0f of %d s only" % (k, sec, F[f]))
        if p > lim[0] and lost > 30: h.append("%s user data: %d of %d packets lost = %.3f %% (<= %.1f %%)" % (k, lost, n, p, lim[0]))
        elif p > lim[1] and lost > 30: g.append("%s user data: %.3f %% of the packets lost (<= %.1f %%)" % (k, p, lim[1]))
    return o, h, g, nu
def pad_bad(busy, under):
    """busy = padding in %% of the block bytes in the busier half of the windows; under = padding although the A53 still
    had data, in %% of all block bytes"""
    h, g = [], []
    if busy > PAD_MAX: h.append("the TBs are %.0f %% padding even in the busier windows (<= %.0f %%): no user data" % (busy, PAD_MAX))
    if under > UNDER[0]: h.append("%.0f %% of the TB bytes are padding while the A53 had data waiting (<= %.0f %%)" % (under, UNDER[0]))
    elif under > UNDER[1]: g.append("%.1f %% of the TB bytes are padding while the A53 had data waiting (<= %.0f %%)" % (under, UNDER[1]))
    return h, g
# uplink TBs lost after 4 rounds, split by the UL slot of their first transmission. In slots 8 / 9 / 18 / 19 an outside
# transmitter may hit the UE in bursts: reported, and a failure only above a clear limit. In slots 3 / 4 / 13 / 14
# nothing is known that could explain it: a failure.
INTF_HARD = (10, 0.0005); INTF_GOAL = (2, 0.0001)
UNCL = (10, 2)
UNCL_LIKE = 10
BURST = 0.5
UNCL_RATE = 3.0
def ul_lost(o):
    T, h, g = [], [], []; n4 = o["n4"]; s = lambda S: " ".join("%d:%d" % (k, n4[k]) for k in sorted(n4) if k in S) or "none"
    C4, I4 = (3, 4, 13, 14), (8, 9, 18, 19); ni = sum(n4.get(k, 0) for k in I4); clean, intf, nochain = o.get("clean", 0), o.get("intf", 0), o.get("nochain", 0)
    if o["part"] <= 0: T.append("C1_ULLOST %d uplink TBs lost after 4 rounds of %d; NO RECLOG with uplink grants: they cannot be split by slot, the old limit counts (> %d = FAIL)" % (o["lost"], o["new"], UNCL[0]))
    else:
        T.append("C1_ULLOST %d uplink TBs lost after 4 rounds of %d = %.4f %%; the RECLOG covers the last %.0f s = %.0f %% of the TBs, %d of the lost ones. TBs with 4 transmissions there, by the UL slot of the first: clean slots %s | interference slots %s%s" % (
            o["lost"], o["new"], 100.0 * o["lost"] / max(o["new"], 1), o["s"], o["part"], o["cov"], s(C4), s(I4), " | first one not seen %d" % o["first"] if o["first"] else ""))
        if o["unc"]: T.append("C1_ULLOST %d of the %d lost TBs fell BEFORE the time the RECLOG covers: their slot is unknown" % (o["unc"], o["lost"]))
        if nochain: T.append("C1_ULLOST %d lost TBs have no 4-transmission chain in the RECLOG (a DCI the UE did not decode): their slot is unknown" % nochain)
    if clean: h.append("uplink TBs lost after 4 rounds: up to %d of %d were first sent in a clean slot (%s): not the interference" % (clean, o["cov"], s(C4)))
    o["open"] = []; nb = o.get("burst", 0); bu = nb >= BURST * max(ni, 1); unk = o["unc"] + nochain; un0 = o["unc"]
    r4 = o.get("rtx4")
    if r4 and un0:
        e = {k: max(r4.get(k, 0) - n4.get(k, 0), 0) for k in C4 + I4}; ec, ei = (sum(e[k] for k in S) for S in (C4, I4)); bad = min(un0, ec)
        T.append("C1_ULLOST the UE's own count of TBs with 4 transmissions before that time, by slot: clean slots %s | interference slots %s" % tuple(" ".join("%d:%d" % (k, e[k]) for k in S if e[k]) or "none" for S in (C4, I4)))
        if bad: h.append("uplink TBs lost after 4 rounds before the RECLOG's time: up to %d of %d were first sent in a clean slot: not the interference" % (bad, un0)); unk -= bad; un0 -= bad
        if un0 and ei >= un0 and ni >= UNCL_LIKE and bu and not any(n4.get(k) for k in C4): intf += un0; unk -= un0; un0 = 0
    if ni: T.append("C1_ULLOST %d of the %d 4-transmission TBs in the interference slots have another failure there within 6 ms (>= %.0f %% = bursts, as the interference makes them)" % (nb, ni, 100 * BURST))
    if intf and not bu: unk += intf; intf = 0
    n_c = o["part"] * o["new"] / 100; fit = un0 * n_c <= UNCL_RATE * o["cov"] * max(o["new"] - n_c, 0)
    if un0 and ni >= UNCL_LIKE and bu and fit and not any(n4.get(k) for k in C4):   # (a lost TB without a chain is a DCI the UE missed: never interference)
        unk -= un0
        if un0 <= UNCL[0]: intf += un0; T.append("C1_ULLOST the %d before the RECLOG's time are counted as interference: all %d 4-transmission TBs in the covered time are in the interference slots" % (un0, ni))
        else: o["open"].append("%d uplink TBs were lost before the time the RECLOG covers: their slot is unknown; they look like the interference (all %d covered ones are), but one in a clean slot would be a failure" % (un0, ni))
    if unk > UNCL[0]: h.append("%d uplink TBs lost after 4 rounds, slot unknown (<= %d)" % (unk, UNCL[0]))
    elif unk > UNCL[1]: g.append("%d uplink TBs lost, slot unknown" % unk)
    if intf:
        T.append("C1_ULLOST %d counted as INTERFERENCE in UL slots 8 / 9 / 18 / 19 = %.4f %% of the new TBs (> %d and > %.2f %% = FAIL; > %d and > %.2f %% = GOAL missed); RLC sends their data again" % (
            intf, 100.0 * intf / max(o["new"], 1), INTF_HARD[0], 100 * INTF_HARD[1], INTF_GOAL[0], 100 * INTF_GOAL[1]))
        if intf > max(INTF_HARD[0], INTF_HARD[1] * o["new"]): h.append("%d uplink TBs = %.3f %% lost to interference in slots 8 / 9 / 18 / 19 (<= %.2f %%)" % (intf, 100.0 * intf / max(o["new"], 1), 100 * INTF_HARD[1]))
        elif intf > max(INTF_GOAL[0], INTF_GOAL[1] * o["new"]): g.append("%d uplink TBs = %.3f %% lost to interference (<= %.2f %%)" % (intf, 100.0 * intf / max(o["new"], 1), 100 * INTF_GOAL[1]))
    return T, h, g
PHR_LAG = 40
def phr_explained(txt, n, v11):
    """n power-headroom differences -> (how many the UE's own log explains, text). The UE re-computes OAI's power headroom
    with the pathloss it sent last and with the one before: equal to the board's = the board was still on the value
    before (a lag of a few slots)."""
    e = re.findall(r"\[fpusch\] PHR differences (\d+): board = OAI with the last pathloss sent (\d+), with the one before (\d+), unexplained (\d+), tx clamped (\d+)", txt)
    if not n or v11 >= n: return min(v11, n), ""
    if not e: return v11, "the UE's log has no end line about them"
    t, a, b, u, c = (int(x) for x in e[-1])
    L = re.findall(r"\[fpusch\] PHR differs #\d+ UL \d+ \(DCI (\d+)\): board PH (\d+) PCMAX (\d+), OAI PH \d+ PCMAX (\d+) .*?\(TX slot (\d+)\) / before -?\d+ -> OAI's PH with them (-?\d+) / (-?\d+): ", txt)
    ok = [(int(d) - int(s) + 10240) % 20480 - 10240 for d, bp, bc, oc, s, ps, pp in L if bc == oc and bp in (ps, pp)]   # slots from the sending of the newest pathloss to the grant
    if t != n or a + b + u + c != n: return v11, "the UE's log counts %d" % t
    if len(L) != min(n, 40) or len(ok) < len(L) - u - c: return v11, "%d of %d events in the log are explained by their numbers" % (len(ok), len(L))
    if ok and max(ok) > PHR_LAG: return v11, "the newest pathloss was sent %d slots before the grant (> %d): too long for a lag" % (max(ok), PHR_LAG)
    return max(v11, a + b), "the board was still on the pathloss before (the new one sent %s slots before the grant); unexplained %d, not decidable %d" % ("%d .. %d" % (min(ok), max(ok)) if ok else "?", u, c)
def gnb_bad(q, new, k2=4, pre=True, uls=None):
    """authority: (hard reasons, goal reasons) of the gNB's view; new = new TBs the fabric reported; pre = the tables were pre-loaded (ARMGAP); uls = ul_lost()'s (hard, goal): the lost uplink TBs by slot"""
    h, g = [], []
    if k2 < 4:
        x, y = ARMGAP[bool(pre)]
        if q["armdtx"] > x or q["armerr"] > y: h.append("the arm gap: %d ulsch_DTX, %d uplink TBs lost in the first ~4 s (<= %d, <= %d %s)" % (q["armdtx"], q["armerr"], x, y, "with the tables pre-loaded" if pre else "without a pre-load"))
        if prewin_free(k2) and q.get("windtx", 0) - q["armdtx"] > PREWIN_MAX: h.append("%d ulsch_DTX between the arm gap and the R5's PDCCH window (<= %d)" % (q["windtx"] - q["armdtx"], PREWIN_MAX))
        a, b = ("windtx", "winerr") if prewin_free(k2) else ("armdtx", "armerr"); q = dict(q, udtx=q["udtx"] - q.get(a, q["armdtx"]), uerr=q["uerr"] - q.get(b, q["armerr"]))
    n, d = max(q["ul"][0], 1), max(q["dl"][0], 1); pu, pd = 100.0 * q["udtx"] / n, 100.0 * q["pdtx"] / d
    if q["ul"][0] < 0.95 * new: h.append("the gNB counted %d new uplink TBs, the fabric reports %d: not this run's log, or cut" % (q["ul"][0], new))
    if q["udtx"] > max(20, 0.001 * n): h.append("ulsch_DTX %d = %.3f %% of the uplink TBs (<= 0.10 %%)" % (q["udtx"], pu))
    elif q["udtx"] > max(20, 0.0002 * n): g.append("ulsch_DTX %d = %.3f %% (<= 0.02 %%)" % (q["udtx"], pu))
    if q["pdtx"] > max(20, 0.005 * d): h.append("pucch0_DTX %d = %.3f %% of the downlink TBs (<= 0.50 %%)" % (q["pdtx"], pd))
    elif q["pdtx"] > max(20, 0.001 * d): g.append("pucch0_DTX %d = %.3f %% (<= 0.10 %%)" % (q["pdtx"], pd))
    if uls is not None: h += uls[0]; g += uls[1]
    elif q["uerr"] > 10: h.append("%d uplink TBs lost after 4 rounds" % q["uerr"])
    elif q["uerr"] > 2: g.append("%d uplink TBs lost" % q["uerr"])
    if q["derr"] > 20: h.append("%d downlink TBs lost after 4 rounds" % q["derr"])
    elif q["derr"] > 2: g.append("%d downlink TBs lost" % q["derr"])
    if q["mac"]: h.append("%d complaints of the gNB about uplink MAC PDUs of our UE or of no named UE: %s" % (q["mac"], q["mac1"]))
    return h, g
# H5 (the A53's uplink staging step, mean over a ~10-s window, us): a brake only, two windows in a row (RUN); what it must protect has its own, faster counters below.
H5_MAX = dict(shadow=200.0,
              authority=250.0)
H5_GATE = 150.0
H5_TAIL = 0.005
H5_TAIL_NOTE = 0.002
# a lock-up of the uplink: a staged PDU that fits no TB blocks everything behind it: nearly every TB is empty although
# data waits and does not get less. One window is enough. Normal: half of the TBs are empty at MCS 5 (the S slots), 0.3
# at higher MCS; an idle UE gets ~130 TBs in a window and has no backlog
LOCK_MIN = 200; LOCK_EMPTY = 0.9
RUN = 2             # windows in a row above a limit before it stops (one alone = a burst of the board)
UCI_LATE = (20, 0.005)
DCI_LATE = (32, 0.002)   # late + missing DCIs: 0-4 per window without F-PUSCH; at K2 2 a DCI after T + 320 us is a lost uplink grant; 4x this in one window stops at once
TB_LATE = (60, 0.005)    # downlink TBs late / decoded in software: mean 0, at most 20 per window without F-PUSCH; H5 holds the MAC lock the DL path waits for
def limits(mode):
    return "H5 mean > %.0f us, > %.1f %% of its passes over 500 us, > %d and > %.1f %% late / missing DCIs, > %d and > %.1f %% late DL TBs%s: each %d windows in a row; the uplink locked up (> 90 %% of the new TBs empty while data waits and does not get less): one window" % (H5_MAX[mode], 100 * H5_TAIL, DCI_LATE[0], 100 * DCI_LATE[1], TB_LATE[0], 100 * TB_LATE[1],
        ", > %d and > %.1f %% of the PUCCH jobs late at the fabric" % (UCI_LATE[0], 100 * UCI_LATE[1]) if mode == "authority" else " (ul_kept = the A53's own late UL jobs is printed)", RUN)
LOADED = 5000
def win_bad(w, mode="shadow"):
    """the stop rules of one window: the A53's computing time and harm to the downlink"""
    b = []
    if w["h5n"] >= 1000 and w["h5"] > H5_MAX[mode]: b.append(("h5", "H5 (staging + driver) mean %.0f us in this window > %.0f%s" % (w["h5"], H5_MAX[mode], " (the A53's UL jobs too late in it: ul_kept %d)" % w["ulkept"] if mode == "shadow" else "")))
    if w["h5n"] >= 1000 and w["h5o"] > H5_TAIL * w["h5n"]: b.append(("tail", "%d of %d H5 passes of this window took more than 500 us (<= %.1f %%)" % (w["h5o"], w["h5n"], 100 * H5_TAIL)))
    if mode == "authority" and w["ucilate"] > max(UCI_LATE[0], UCI_LATE[1] * w["uci"]): b.append(("uci", "%d of %d PUCCH jobs came too late at the fabric in this window" % (w["ucilate"], w["uci"])))
    if w["lost"] > max(DCI_LATE[0], DCI_LATE[1] * w["slots"]): b.append(("dci", "%d of %d DCI slots late / missing (without F-PUSCH: %s)" % (w["lost"], w["slots"], REF["lost"])))
    if w["unsent"] > 40: b.append(("unsent", "%d PDCCH jobs not sent in time (without F-PUSCH: %s)" % (w["unsent"], REF["unsent"])))
    if w["fb"] > max(TB_LATE[0], TB_LATE[1] * w["tb"]): b.append(("tb", "%d downlink TBs late / decoded in software (without F-PUSCH: %s)" % (w["fb"], REF["fb"])))
    if w["txdl"] > 5: b.append(("txdl", "OAI missed %d TX deadlines (without F-PUSCH: 0)" % w["txdl"]))
    if w["cpu"][0] > 420: b.append(("cpu", "the slot thread uses %.0f of 500 us per slot (without F-PUSCH: %s)" % (w["cpu"][0], REF["cpu"])))
    return b

MUST0 = ("cons_tbs", "cons_geo", "cons_harq", "cons_rv", "cons_tb", "cons_rtx", "cons_air", "nohook")
ODD_MAX = 3
def odd(r):
    """the single events with a known harmless cause: {counter: text}. The A53 stalled for 1-2 ms, OAI's MAC did not get
    the DCI list of that slot (dci_missing), the fabric had decoded it and sent the grant's data: nohook. If the
    gNB then asks for that data again, OAI takes it for new data: cons_harq. without it: not more of them than
    lists were missing. Everything else in MUST0 stays a fault at the first event."""
    o = {}; n, h = r["nohook"], r["cons_harq"]; miss = r["nh"][0] if r["nh"] else r["dcimiss"]
    if 0 < n <= min(miss, ODD_MAX):
        o["nohook"] = "nohook %d (OAI did not get the DCI list of that slot: %s; the fabric did and sent the data)" % (n, "named by the UE" if r["nh"] else "dci_missing %d" % miss)
        if 0 < h <= (r["nh"][2] if r["nh"] else n): o["cons_harq"] = "cons_harq %d (the repeat of such a TB)" % h
    return o
def uci_bad(r):
    """the fabric's own verdicts on the A53's uplink control jobs: 1 late, 2 early, 3 dup, 4 full, 5 bad, 6 expired (no
    main job), 7 cleared. A PUSCH whose control job is late or missing still goes out; its last symbol stays empty
    (the gNB then sends the PDSCH again), never a false ACK"""
    return sum(r["fk_st"][1:7])

WHAT = dict(cons_tbs="TB size", cons_geo="PRBs / symbols", cons_harq="pid / NDI / retransmission", cons_rv="rv", cons_tb="TB bytes (the A53's rebuild)", cons_rtx="retransmissions whose bytes are not those of the first transmission",
            cons_air="aired bytes != the board's CRC", nohook="a board TB for a grant OAI did not have", sh_lost="a board TB never aired (shadow)")

if __name__ == "__main__":
    if sys.argv[1:] == ["macerr"]: print(MACERR)
    elif len(sys.argv) == 3 and sys.argv[1] == "limits": print(limits(sys.argv[2]))
    elif len(sys.argv) == 3 and sys.argv[1] == "ulref":
        u = ul_ref(sys.argv[2])
        if not u: sys.exit("no usable uplink reference in " + sys.argv[2])
        print("%.2f %%%s" % (u["r1"], " of %d TBs, MCS %s" % (u["n"], u["mcs"]) if u["n"] else ""))
    else: sys.exit("c1_stats.py macerr | ulref X | limits shadow|authority")
