#!/usr/bin/env python3
"""ue20_oled.py STATEDIR - the RFSoC 4x2's display (2 x 16 characters) for ue20: line 1 = state, line 2 = the UE's IP, the reason of an error, or the board's IP for ssh.
It uses PYNQ's libNHD0216AWSB3.so on SPI bus 1 (/dev/spidev1.0). The clock chips are on spidev0.x and are never touched. The display is written on a change and
every 30 s (PYNQ's boot script writes it too). About one look per second."""
import ctypes, fcntl, os, socket, struct, sys, time, subprocess
LIB = os.environ.get("UE20_OLED_LIB", "/usr/local/share/pynq-venv/lib/python3.12/site-packages/rfsoc4x2/libNHD0216AWSB3.so")
WHY = [("KEY or OPC", "KEY/OPC WRONG"), ("refuses the registration", "IMSI REFUSED"), ("data session", "DNN/SLICE WRONG"), ("10-MHz", "NO 10 MHz REF"), ("no cell", "NO CELL FOUND"), ("PRBs", "CELL BANDWIDTH"),
       ("MHz wide", "CELL BANDWIDTH"), ("R5's memory", "BOOT LABEL R5F?"), ("CPUs", "CPUs: POWER CYCL"), ("settings", "CHECK SETTINGS"), ("bitstream", "WRONG BITSTREAM"), ("test run", "BOARD IN USE"), ("cell was lost", "CELL LOST"),
       ("stop rule", "STOP RULE"), ("radio daemon", "RADIO DAEMON"), ("R5", "R5 FAULT")]


def lines(state, ue_ip, ssh_ip, tick=0):
    """the two lines, at most 16 characters each (a pure function)"""
    w, _, rest = state.partition(" ")
    ssh = ("ssh " + ssh_ip) if ssh_ip and len(ssh_ip) <= 12 else (ssh_ip or "no network")
    bw = next((a for a, b in zip(rest.split(), rest.split()[1:]) if b.startswith("MHz")), "")
    if w == "READY": a = ("5G ON " + bw + "MHz", ue_ip or "no IP")
    elif w == "ATTACHED": a = ("5G ATTACHED", ue_ip or "no IP")
    elif w == "SEARCHING": a = ("SEARCHING " + (bw + "MHz" if bw else ""), ssh)
    elif w == "STARTING": a = ("5G STARTING", ssh)
    elif w == "AIRPLANE": a = ("AIRPLANE MODE", ssh)
    elif w == "OFF": a = ("SHUTTING DOWN", "wait 10s, switch") if "shutting down" in rest else ("5G OFF", ssh)
    else:
        r = "REBOOT NEEDED" if w == "HUNG" else next((s for k, s in WHY if k in rest), "see ue20 status")
        a = ("5G ERROR", ssh if tick % 10 >= 7 else r)      # the reason, and now and then the address to log in
    return a[0].strip()[:16], a[1][:16]


def router(l, st, tick):
    """CPE=on: 10 s of every 30 the router's two lines instead of the normal ones (l = DIR/cpe/state); not more often, every change is a write to the display"""
    w, _, rest = l.partition(" ")
    if not st.startswith(("READY", "AIRPLANE", "SEARCHING", "ATTACHED")) or tick % 30 < 20: return None
    if w == "ROUTER": return "ROUTER " + ("+INTERNET" if "internet through" in rest else "no 5G"), rest.split()[0][:16]
    return {"CHECKING": ("ROUTER", "checking cable"), "NOCABLE": ("ROUTER", "no cable"), "REFUSED": ("ROUTER OFF:", "OTHER NETWORK"), "FAILED": ("ROUTER ERROR", "see ue20 status")}.get(w)


def ip(dev):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try: return socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", dev.encode()[:15]))[20:24])
    except OSError: return ""
    finally: s.close()


def pick(out):
    """the board's address for ssh from 'ip -4 -o addr show eth0': the one from the network first; PYNQ gives every board the fixed 192.168.2.99 too"""
    best = ("", -1)
    for l in out.splitlines():
        w = l.split()
        if "inet" in w:
            a = w[w.index("inet") + 1].split("/")[0]; r = 2 if " dynamic" in l else 0 if a == "192.168.2.99" else 1
            if r > best[1]: best = (a, r)
    return best[0]


def ssh_ip():
    try: return pick(subprocess.run(["ip", "-4", "-o", "addr", "show", "eth0"], capture_output=True, text=True, timeout=5).stdout)
    except (OSError, subprocess.SubprocessError): return ip("eth0")


def main():
    d = sys.argv[1]; lib = ctypes.CDLL(LIB); lib.send_oled_str.argtypes = [ctypes.c_char_p]; lib.init()
    last, t, n = None, -99.0, 0
    while True:
        try: st = open(d + "/state").read().strip() or "OFF"
        except OSError: st = "OFF"
        if n % 30 == 0: eth = ssh_ip()
        try: cpe = open(d + "/cpe/state").read().strip()
        except OSError: cpe = ""
        new = router(cpe, st, n) or lines(st, ip("oaitun_ue1"), eth, n)
        if new != last or time.monotonic() - t >= 30: lib.send_oled_str("\n".join(new).encode()); last, t = new, time.monotonic()
        n += 1; time.sleep(1)


if __name__ == "__main__":
    main()
