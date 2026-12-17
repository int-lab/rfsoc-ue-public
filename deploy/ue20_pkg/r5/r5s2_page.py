#!/usr/bin/env python3
"""r5s2_page.py - reads the R5's shared page (256 KiB at the address the R5 reports; this part starts at +0x3C000) and asks the R5 to stop using the fabric. Root only.
  r5s2_page.py PA snap               read-only: state of the R5's job ring, of the UE program's connection, counters
  r5s2_page.py PA quiesce [WHY]      asks the R5 to stop using the fabric, waits <= 100 ms for its answer and, while a UE runs, <= 0.5 s until the UE program
                                     has left the page. Exit 0 done (the R5 may be stopped), 1 no answer, 2 no page, 3 the UE program did not leave (do NOT stop the R5)
  r5s2_page.py PA glue_wait SECS     waits until the UE program has left the page or no UE runs; exit 0 / 1
Nothing is written unless the page has its magic number AND the R5 runs ue_r5_s2.elf."""
import glob, mmap, os, struct, subprocess, sys, time

OFF, MAGIC = 0x3C000, 0x32533552


def r5s2_running():
    for d in glob.glob("/sys/class/remoteproc/remoteproc*"):
        try:
            if open(d + "/firmware").read().strip() == "ue_r5_s2.elf" and open(d + "/state").read().strip() == "running":
                return True
        except OSError:
            pass
    return False


def page(pa, rw):
    fd = os.open("/dev/mem", (os.O_RDWR if rw else os.O_RDONLY) | os.O_SYNC)
    try:
        return mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | (mmap.PROT_WRITE if rw else 0), offset=pa + OFF)
    finally:
        os.close(fd)


def u32(m, o):
    return struct.unpack_from("<I", m, o)[0]


def main():
    pa, op = int(sys.argv[1], 16), sys.argv[2]
    if pa & 0x3FFFF:
        print("R5S2PAGE FAIL: PA %#x not 256-KiB aligned" % pa); return 2
    if not r5s2_running():
        print("R5S2PAGE FAIL: no remoteproc runs ue_r5_s2.elf: the address is not the R5's (nothing read / written)"); return 2
    m = page(pa, op == "quiesce")
    if u32(m, 0) != MAGIC:
        print("R5S2PAGE FAIL: no magic number at %#x" % (pa + OFF)); return 2
    if op == "snap":
        names = ["r5_hb", "auth_state", "auth_gen_ack", "rs_state", "rs_prod", "done_pd", "done_pc", "q_ack", "sent_pd", "sent_pc", "wd_pd",
                 "wd_pc", "pl_writes"]
        print("R5S2PAGE " + " ".join("%s=%d" % (n, u32(m, 64 + 4 * i)) for i, n in enumerate(names)) +
              " | g_magic=%#x g_pid=%d g_hb=%d auth_want=%d auth_gen=%d auth_from=%#x parts=%d epoch=%d | q_req=%d q_why=%d" % tuple(
                  [u32(m, 128 + 4 * i) for i in range(8)] + [u32(m, 192), u32(m, 196)]))
        return 0
    if op == "quiesce":
        q = (u32(m, 192) + 1) & 0xFFFFFFFF
        struct.pack_into("<II", m, 196, 3, os.getpid())
        struct.pack_into("<I", m, 192, q)
        t0 = time.time()
        r5 = None
        while time.time() - t0 < 0.1:
            if u32(m, 92) == q:
                r5 = (time.time() - t0) * 1e3
                break
            time.sleep(0.0005)
        if r5 is None:
            print("R5S2PAGE QUIESCE NOT ACKED within 100 ms (q %d, ack %d)" % (q, u32(m, 92))); return 1
        # a running UE glue must have left the page (g_magic 0) before anybody stops the remoteproc (its memory ->
        # Linux)
        ue = subprocess.run(["pidof", "nr-uesoftmodem"], capture_output=True).returncode == 0
        t1 = time.time()
        while ue and u32(m, 128) != 0 and time.time() - t1 < 0.5:
            time.sleep(0.005)
        if ue and u32(m, 128) != 0:
            print("R5S2PAGE QUIESCE ACKED by the R5 in %.2f ms (q %d) but the UE glue did NOT leave the page: do NOT stop the remoteproc while "
                  "the UE runs" % (r5, q)); return 3
        print("R5S2PAGE QUIESCE ACKED in %.2f ms (q %d): the R5 accesses no PL register any more; the glue %s" % (
            r5, q, "left the page" if ue else "is not running")); return 0
    if op == "glue_wait":
        t0, secs = time.time(), float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
        while time.time() - t0 < secs:
            if u32(m, 128) == 0:
                print("R5S2PAGE GLUE DETACHED (g_magic 0) after %.2f s" % (time.time() - t0)); return 0
            if subprocess.run(["pidof", "nr-uesoftmodem"], capture_output=True).returncode != 0:
                print("R5S2PAGE GLUE GONE (no nr-uesoftmodem)"); return 0
            time.sleep(0.05)
        print("R5S2PAGE GLUE STILL ATTACHED after %.1f s (g_magic %#x)" % (secs, u32(m, 128))); return 1
    print("R5S2PAGE FAIL: op?"); return 2


sys.exit(main())
