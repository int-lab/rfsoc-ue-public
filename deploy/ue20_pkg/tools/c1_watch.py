#!/usr/bin/env python3
"""c1_watch.py STATE --mode shadow|authority --k2 K [--rx2tx R] < STATS line - the safety rules of a running UE. ue20 asks every ~10 s.
Prints ONE line: 'STOP_RULE <reason>' or 'WATCH ...'.
It stops at: a difference between the fabric's and OAI's uplink decision or block; an uplink job of OAI in a slot that the fabric sends; lost reports of the
fabric; the fabric's uplink switched off and not on again; too many lost grants, refused control jobs, missed deadlines or late / missing downlink records in
a window; a random access while the fabric sends; new uplink blocks that stay empty although data waits. The limits are in c1_stats.py.
Overload reasons are only written down by ue20; see ue20's own text.
mode authority = the fabric sends the uplink data (the normal case); shadow = it only computes them, OAI sends."""
import json, re, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import c1_stats as C

def main():
    a = sys.argv[1:]; st = a[0]; mode = a[a.index("--mode") + 1]; k2 = int(a[a.index("--k2") + 1]); rx = int(a[a.index("--rx2tx") + 1]) if "--rx2tx" in a else 7
    r = C.parse(sys.stdin.read())
    if not r:
        print("BLIND no F-PUSCH STATS line"); return
    try: s = json.load(open(st))
    except (OSError, ValueError): s = {}
    odd = C.odd(r); bad = ["%s %d (%s)" % (k, r[k], C.WHAT[k]) for k in C.MUST0 if r[k] > 0 and k not in odd]
    want = 2 if mode == "authority" else 3
    if r["on"] and r["mode"] != want: bad.append("fp_mode %d, want %d" % (r["mode"], want))
    armed = r["arm_st"] == 2
    if armed and "armed" not in s: s.update(armed=1, host0=r["host_in_served"], ra0=r["drv"].get("dis_ra", 0))
    free = C.prewin_free(k2) and not s.get("win") and s.get("looks", 0) < C.PREWIN_LOOKS   # at the last look the R5's window was not
                                                                                           # armed yet: this interval is reported,
                                                                                           # not judged
    lost = r["sh_dtx"] + r["sh_norec"] + sum(v for k, v in r["ref"].items() if k not in ("OFF",) and not (k == "DUP" and v <= r["low"]))
    free = free and lost <= C.PREWIN_MAX
    if "armed" in s:
        s["looks"] = s.get("looks", 0) + 1
        if r["host_in_served"] > s["host0"] + 5: bad.append("%d OAI jobs in slots the fabric sends" % (r["host_in_served"] - s["host0"]))
        if r["drv"].get("dis_ra", 0) > s["ra0"]: bad.append("a random access after the arm")
        if r["rec_gap"]: bad.append("rec_gap %d (lost reports)" % r["rec_gap"])
        if r["sh_lost"] - s.get("shl", 0) > 10: bad.append("sh_lost +%d in one window (board TBs never aired)" % (r["sh_lost"] - s.get("shl", 0)))
        s["shl"] = r["sh_lost"]
        if r["unseen"] - s.get("uns", 0) > 10: bad.append("unseen +%d in one window (grants the fabric never reported)" % (r["unseen"] - s.get("uns", 0)))
        s["uns"] = r["unseen"]
        dp, dl = r["paired"] - s.get("paired", r["paired"]), lost - s.get("lost", lost)
        if dl > 10 and dl > 0.02 * max(dp, 1) and not free: bad.append("%d of %d grants of this window lost" % (dl, dp))
        ub, us = C.uci_bad(r), r["fk_st"][0]; db, du = ub - s.get("ub", ub), us - s.get("us", us); s.update(ub=ub, us=us)
        if db > 20 and db > 0.03 * max(db + du, 1): bad.append("UCI_JOB: %d of %d of this window late / refused (PUCCH lost)" % (db, db + du))
        if r["dl"]["uldup"]: bad.append("ul_dup %d: two senders for one UL slot (0 in every run without F-PUSCH)" % r["dl"]["uldup"])
        s["off"] = 0 if armed else s.get("off", 0) + 1
        if s["off"] > 2: bad.append("not armed any more: %s" % r["armwhy"])
    if r["gave_up"] or r["gen_off"]: bad.append("the driver gave up (gave_up %d gen_off %d)" % (r["gave_up"], r["gen_off"]))
    if r["send_err"] > 20: bad.append("send_err %d (the plugin refused staging messages, or the ring was full)" % r["send_err"])
    if k2 < rx and r["skip"][1] > C.SKIP_MAX: bad.append("%d grants in a row skipped before the arm (> %d; the gNB drops the UE at 400, the UE itself starts a random access after ~256)" % (r["skip"][1], C.SKIP_MAX))
    dl = re.search(r"ulsch_rounds (\d+)/(\d+)/\d+/\d+, ulsch_errors \d+, ulsch_DTX (\d+)", a[a.index("--du-line") + 1]) if "--du-line" in a else None; gl = ""
    if dl:
        q = [int(x) for x in dl.groups()]; p = s.get("gnb") if "armed" in s else None; gfree = C.prewin_free(k2) and not s.get("gwin") and s.get("looks", 0) <= C.PREWIN_LOOKS and q[2] <= C.PREWIN_MAX and q[1] <= C.PREWIN_MAX
        if p and q[0] - p[0] >= 200:
            n, r1, dx = (x - y for x, y in zip(q, p))
            if dx > max(5, 0.01 * n) and not gfree: bad.append("the gNB misses the uplink: ulsch_DTX +%d in %d new TBs" % (dx, n))
            if r1 > 0.1 * n and not gfree: bad.append("the gNB cannot decode the uplink: %d of %d new TBs repeated" % (r1, n))
            gl = " | gNB since the last look: new UL TBs %d, repeated %d, ulsch_DTX %d" % (n, r1, dx)
        if not p or q[0] - p[0] >= 200 or q[0] < p[0] or gfree: s["gnb"] = q; s["gwin"] = C.r5win(r)
    w = C.window(s["last"], r) if "last" in s else None
    if w and "armed" in s:
        if w["ulbad"] > 20 and w["ulbad"] > 0.01 * w["ulst"]: bad.append("%d of %d UL jobs of this window late / refused at the fabric's TX (never on the air)" % (w["ulbad"], w["ulst"]))
        if k2 >= 7 and w["ulkept"] > 20 and w["ulkept"] > 0.02 * w["ulst"]: bad.append("the A53 was too late for %d of %d UL jobs of this window (without F-PUSCH: %s)" % (w["ulkept"], w["ulst"], C.REF["ulkept"]))
        wb = C.win_bad(w, mode); run = s.get("wbad", {})
        bad += [t for k, t in wb if run.get(k, 0) >= C.RUN - 1 or (k == "dci" and w["lost"] > 4 * C.DCI_LATE[0])]
        s["wbad"] = {k: run.get(k, 0) + 1 for k, _ in wb}
        if w["lock"]: bad.append("the uplink is locked up: %d of %d new TBs of this window empty although data waits (%s)" % (w["empty"], w["new"], "backlog %d -> %d B" % (s["last"]["back"], r["back"]) if r["back"] is not None and s["last"].get("back") is not None else "staged data fits no TB"))
        if mode == "authority" and w["miss"] is not None and w["miss"] > C.MISS_MAX: bad.append("%d UL jobs the fabric reports as sent never reached the transmitter in this window (ul_stat +%d)" % (w["miss"], w["ulst"]))
    stale = "last" in s and not w
    if w or "last" not in s: s["last"] = {k: r[k] for k in C.KEEP}
    s.update(paired=r["paired"], lost=lost, win=C.r5win(r)); json.dump(s, open(st, "w"))
    if bad: print("STOP_RULE " + "; ".join(bad)); return
    if stale: print("BLIND the same STATS line as before"); return
    print("WATCH armwhy %s paired %d new %d retx %d refused %s lost %d pad %.1f %% held %d h5 mean %.0f max %d us uci late %d of %d (P10 lead min %d us) armms %s" % (
        r["armwhy"], r["paired"], r["new"], r["retx"], r["ref"] or 0, lost, 100.0 * r["pad"] / max(r["tb"], 1), r["c1"][3], r["h5"][1], r["h5"][2], C.uci_bad(r), r["fk_st"][0], r["uci"][1], r["armms"]) +
        (" | window: H5 mean %.0f us (> 500 us: %d of %d) H10 %.0f us; A53 UL jobs too late (ul_kept) %d, at the fabric late + refused %d of %d; PUCCH jobs late %d of %d; DL: DCI late / missing %d of %d, unsent %d, TBs %d late %d nack %d, "
         "CSI in software %.0f %%, TX deadlines %d, slot CPU %.0f p99 %d us; resyncs %d (longest asked -> acknowledged %.1f ms); TBs almost empty %d of %d, backlog %s B%s" % (
        w["h5"], w["h5o"], w["h5n"], w["h10"], w["ulkept"], w["ulbad"], w["ulst"], w["ucilate"], w["uci"], w["lost"], w["slots"], w["unsent"], w["tb"], w["fb"], w["nack"], 100.0 * w["mtfb"] / max(w["mtfb"] + w["mtok"], 1),
        w["txdl"], w["cpu"][0], w["cpu"][1], r["ep"][0], r["ep"][1] / 1000.0, w["empty"], w["new"], r["back"] if r["back"] is not None else "?", "; H5 TAIL above 0.2 %" if w["h5n"] >= 1000 and w["h5o"] > C.H5_TAIL_NOTE * w["h5n"] else "") if w else "") + gl + (" | K2 2, before the R5's PDCCH window: lost grants and ulsch_DTX not judged (so far %d lost)" % lost if free else "") + (" | NOTED, not a stop: " + "; ".join(odd.values()) if odd else ""))
main()
