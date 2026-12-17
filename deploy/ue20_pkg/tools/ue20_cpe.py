#!/usr/bin/env python3
"""ue20_cpe.py - the router part of ue20 (CPE=on): a device on the board's network port gets an address by DHCP and reaches the internet through the UE.
  ue20_cpe.py run DIR --port eth0 --net 192.168.50.1/24 --dns 8.8.8.8,1.1.1.1 [--devices 1] [--tun oaitun_ue1] [--rps 1]   until SIGTERM, then everything is taken back
  ue20_cpe.py undo DIR        take back what a killed helper left (does nothing if there is nothing)
  ue20_cpe.py check NET DNS   are these settings usable? prints the complaints
DIR (memory, /dev/shm/ue20/cpe): state (one line, for status + display), undo.json (what to take back), leases.json, bin/ (iptables), log.  Nothing is written to the SD card here.
The rule above all: never answer in a network that has its own DHCP server. The port is a router only after NOBODY on the cable looked like a network (a DHCP server, a router this port
knows from earlier leases, a switch that says so, more machines than CPE_DEVICES), and it stops at the first such sign. This process IS the DHCP server: if it dies, nobody answers."""
import ctypes, fcntl, glob, ipaddress, json, os, re, select, signal, socket, struct, subprocess, sys, time

SRV, CLI, MAGIC = 67, 68, b"\x63\x82\x53\x63"
DISCOVER, OFFER, REQUEST, DECLINE, ACK, NAK, RELEASE, INFORM = range(1, 9)
TAKEN = ["10.45.0.0/16", "192.168.2.0/24", "192.168.3.0/24", "192.168.10.0/24"]
LEASE_S = 600
T = {"check": 9.0, "look": 30.0, "quick": 2.5, "fresh": 5.0, "silent": 120.0}    # seconds; the tests shorten some
for _k in T: T[_k] = float(os.environ.get("CPE_T_" + _k.upper(), T[_k]))
ROOT = os.environ.get("CPE_ROOT", "")
LEASEFILES = ROOT + "/var/lib/dhcp/dhclient*.leases"
mono = time.monotonic


def check(net, dns):
    bad = []
    try:
        i = ipaddress.ip_interface(net)
        if i.version != 4 or i.network.prefixlen != 24 or "/" not in net: bad.append("CPE_NET: the router's own address with /24, e.g. 192.168.50.1/24")
        elif not any(i.network.subnet_of(ipaddress.ip_network(p)) for p in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")): bad.append("CPE_NET: not a private network")
        elif not (1 <= int(i.ip) & 255 <= 99): bad.append("CPE_NET: the last number must be 1 to 99 (.100 to .199 are for the devices)")
        else: bad += ["CPE_NET: %s is already used (%s)" % (i.network, t) for t in TAKEN if i.network.overlaps(ipaddress.ip_network(t))]
    except ValueError: bad.append("CPE_NET: the router's own address with /24, e.g. 192.168.50.1/24")
    try:
        d = [ipaddress.IPv4Address(x) for x in dns.split(",")]
        if not 1 <= len(d) <= 3 or any(x.is_loopback or x.is_multicast or x.is_unspecified for x in d): raise ValueError
    except ValueError: bad.append("CPE_DNS: one to three IPv4 addresses with a comma between, e.g. 8.8.8.8,1.1.1.1")
    return bad


# ------------------------------------------------------------------------------------------------ packets
def csum(b):
    s = sum(struct.unpack("!%dH" % ((len(b) + 1) // 2), b + b"\0" * (len(b) & 1)))
    while s >> 16: s = (s & 0xffff) + (s >> 16)
    return ~s & 0xffff


def udp_frame(dmac, smac, sip, dip, sport, dport, data):
    u = struct.pack("!HHHH", sport, dport, 8 + len(data), 0); ps = sip.packed + dip.packed + struct.pack("!BBH", 0, 17, 8 + len(data))
    u = u[:6] + struct.pack("!H", csum(ps + u + data) or 0xffff)
    h = struct.pack("!BBHHHBBH4s4s", 0x45, 0x10, 28 + len(data), 0, 0, 64, 17, 0, sip.packed, dip.packed); h = h[:10] + struct.pack("!H", csum(h)) + h[12:]
    return dmac + smac + b"\x08\x00" + h + u + data


def bootp(op, xid, mac, flags=0, ciaddr=None, yiaddr=None, siaddr=None, opts=()):
    z = ipaddress.IPv4Address(0); b = struct.pack("!BBBBIHH4s4s4s4s16s192x", op, 1, 6, 0, xid, 0, flags, (ciaddr or z).packed, (yiaddr or z).packed, (siaddr or z).packed, z.packed, mac) + MAGIC
    for k, v in opts: b += bytes([k, len(v)]) + v
    return (b + b"\xff").ljust(300, b"\0")


class Dhcp:
    """a DHCP packet taken apart; raises ValueError / IndexError / struct.error on rubbish"""
    def __init__(s, f):
        ihl = (f[14] & 15) * 4; u = 14 + ihl; s.smac = f[6:12]; s.sip = ipaddress.IPv4Address(f[26:30]); s.sport, s.dport = struct.unpack("!HH", f[u:u + 4]); d = f[u + 8:]
        if len(d) < 240 or d[236:240] != MAGIC or d[1] != 1 or d[2] != 6: raise ValueError("not DHCP over Ethernet")
        s.op = d[0]; s.xid, s.secs, s.flags = struct.unpack("!IHH", d[4:12]); s.ci, s.yi, s.si, s.gi = (ipaddress.IPv4Address(d[i:i + 4]) for i in (12, 16, 20, 24)); s.mac = d[28:34]; s.o = {}; i = 240
        while i < len(d) and d[i] != 255:
            if d[i] == 0: i += 1; continue
            n = d[i + 1]; v = d[i + 2:i + 2 + n]
            if len(v) != n: raise ValueError("cut option")
            s.o[d[i]] = v; i += 2 + n
        s.type = s.o[53][0]; a = lambda k: ipaddress.IPv4Address(s.o[k]) if len(s.o.get(k, b"")) == 4 else None
        s.want, s.server = a(50), a(54)


def arp(op, smac, sip, tmac, tip): return (b"\xff" * 6 if op == 1 else tmac) + smac + b"\x08\x06" + struct.pack("!HHBBH6s4s6s4s", 1, 0x800, 6, 4, op, smac, sip.packed, b"\0" * 6 if op == 1 else tmac, tip.packed)


def raw_sock(port, proto, filt=None, groups=()):
    s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, 0)
    if filt:
        b = ctypes.create_string_buffer(b"".join(struct.pack("HBBI", *x) for x in filt)); s.setsockopt(socket.SOL_SOCKET, 26, struct.pack("HL", len(filt), ctypes.addressof(b)))
    s.bind((port, proto))
    for m in groups: s.setsockopt(263, 1, struct.pack("iHH8s", socket.if_nametoindex(port), 0, 6, m))
    s.setblocking(False); return s


# UDP (no fragment) to port 67 or 68; the kernel drops everything else before it costs us anything
F_DHCP = [(0x30, 0, 0, 23), (0x15, 0, 8, 17), (0x28, 0, 0, 20), (0x45, 6, 0, 0x1fff), (0xb1, 0, 0, 14), (0x48, 0, 0, 16), (0x15, 1, 0, SRV), (0x15, 0, 2, CLI), (0x06, 0, 0, 0xffff), (0x06, 0, 0, 0), (0x06, 0, 0, 0)]
STP, NEAR = bytes.fromhex("0180c2000000"), [bytes.fromhex(x) for x in ("0180c2000000", "0180c200000e", "0180c2000003", "01000ccccccc", "01000ccccccd")]


def lldp_is_switch(f):
    """a switch / router says so in its capabilities; a PC (Windows sends LLDP too) says 'station' or nothing"""
    i = 14
    while i + 2 <= len(f):
        h, = struct.unpack("!H", f[i:i + 2]); t, n = h >> 9, h & 511
        if t == 0: break
        if t == 7 and n >= 4: return bool(struct.unpack("!H", f[i + 4:i + 6])[0] & 0x14)
        i += 2 + n
    return False


# ------------------------------------------------------------------------------------------------ the board's own settings
def run(*a, ok=True, inp=None, env=None):
    r = subprocess.run(a, capture_output=True, text=True, input=inp, timeout=20, env=env)
    if ok and r.returncode: raise RuntimeError("%s: %s" % (" ".join(a[:6]), (r.stderr or r.stdout).strip()[:160]))
    return r.stdout


def rd(p, d=""):
    try: return open(p).read().strip()
    except OSError: return d


def wr(p, v):
    with open(p, "w") as f: f.write(str(v))


class Board:
    """every change of the board's network, and the way back. The way back is written down BEFORE the change."""
    def __init__(b, d, o=None): b.d, b.o, b.u = d, o, {}

    def log(b, *a):
        l = time.strftime("%T", time.gmtime()) + " router: " + " ".join(str(x) for x in a)
        try:
            if os.path.exists(b.d + "/log") and os.path.getsize(b.d + "/log") > 200000: os.replace(b.d + "/log", b.d + "/log.1")
            with open(b.d + "/log", "a") as f: f.write(l + "\n")
        except OSError: pass

    def load(b):
        try: b.u = json.load(open(b.d + "/undo.json"))
        except (OSError, ValueError): b.u = {}
        return b.u

    def save(b): wr(b.d + "/undo.json.new", json.dumps(b.u)); os.replace(b.d + "/undo.json.new", b.d + "/undo.json")

    def sysctl(b, p, v):
        p = ROOT + "/proc/sys/net/" + p; old = rd(p)
        if old != str(v): b.u.setdefault("sysctl", {}).setdefault(p, old); b.save(); wr(p, v)

    def back(b, p):
        p = ROOT + "/proc/sys/net/" + p; v = b.u.get("sysctl", {}).pop(p, None)
        if v not in (None, ""): wr(p, v); b.save()

    # --- firewall and address translation: there from the start (before the UE), whether the port is a router or not; the names of the interfaces need not exist yet
    def ipt(b, tool, *a, inp=None):
        e = dict(os.environ, LD_LIBRARY_PATH=b.d + "/bin", XTABLES_LIBDIR=b.d + "/bin/xtables"); return run(b.d + "/bin/xtables-legacy-multi", tool, *a, inp=inp, env=e)

    def fw_on(b):
        o = b.o; net = str(ipaddress.ip_interface(o.net).network)
        for m in ("iptable_nat", "iptable_filter", "xt_MASQUERADE", "xt_conntrack"): run("modprobe", m)
        have = [l for t in ("filter", "nat") for l in b.ipt("iptables-save", "-t", t).splitlines() if l.startswith("-A")]
        if have and not b.u.get("fw"): raise RuntimeError("there are firewall rules already that are not ours (%s ...): not touched" % have[0][:60])
        b.u["fw"] = 1; b.save()
        b.ipt("iptables-restore", inp="""*filter
:INPUT ACCEPT [0:0]
:FORWARD DROP [0:0]
:OUTPUT ACCEPT [0:0]
-A INPUT -i {t} -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
-A INPUT -i {t} -p icmp -m icmp --icmp-type 8 -j ACCEPT
-A INPUT -i {t} -j DROP
-A FORWARD -i {p} -o {t} -s {n} -j ACCEPT
-A FORWARD -i {t} -o {p} -d {n} -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
COMMIT
*nat
:PREROUTING ACCEPT [0:0]
:INPUT ACCEPT [0:0]
:OUTPUT ACCEPT [0:0]
:POSTROUTING ACCEPT [0:0]
-A POSTROUTING -s {n} -o {t} -j MASQUERADE
COMMIT
""".format(t=o.tun, p=o.port, n=net))
        if "MASQUERADE" not in b.ipt("iptables-save", "-t", "nat") or ":FORWARD DROP" not in b.ipt("iptables-save", "-t", "filter"): raise RuntimeError("the firewall rules did not arrive in the kernel")

    def fw_off(b):
        if not b.u.get("fw"): return
        b.ipt("iptables-restore", inp="*filter\n:INPUT ACCEPT [0:0]\n:FORWARD ACCEPT [0:0]\n:OUTPUT ACCEPT [0:0]\nCOMMIT\n*nat\n:PREROUTING ACCEPT [0:0]\n:INPUT ACCEPT [0:0]\n:OUTPUT ACCEPT [0:0]\n:POSTROUTING ACCEPT [0:0]\nCOMMIT\n")
        run("modprobe", "-r", "iptable_nat", "iptable_filter", "xt_MASQUERADE", "xt_conntrack", ok=False); del b.u["fw"]; b.save()   # if one is in use by somebody it stays: harmless without rules

    # --- the port: router <-> ordinary network port
    def clients(b, port):   # the DHCP clients that look after this port: [(pid, argv)]
        r = []
        for p in glob.glob(ROOT + "/proc/[0-9]*/cmdline"):
            a = rd(p).split("\0"); a = a[:-1] if a and a[-1] == "" else a
            if a and os.path.basename(a[0]) == "dhclient" and port in a[1:]: r.append((int(p.split("/")[-2]), a))
        return r

    def router_on(b):
        o = b.o; i = ipaddress.ip_interface(o.net); c = b.clients(o.port)
        b.u.update(router=1, port=o.port, addr=o.net, tun=o.tun, routes=[l.strip() for l in run("ip", "-4", "route", "show", "default").splitlines() if " dev %s" % o.tun not in l]); b.u["client"] = c[0][1] if c else b.u.get("client"); b.save()
        for pid, _ in c: os.kill(pid, signal.SIGKILL)      # not SIGTERM: no script of its own may run now. Its lease stays in its file
        for l in run("ip", "-4", "-o", "addr", "show", "dev", o.port).splitlines():   # the address of the network that is no longer there. 192.168.2.99 (PYNQ, fixed) stays: the second way to the board
            w = l.split()
            if "dynamic" in w: run("ip", "addr", "del", w[w.index("inet") + 1], "dev", o.port)
        for r in b.u["routes"]: run("ip", "route", "del", *r.replace("linkdown", "").split(), ok=False)
        run("ip", "addr", "replace", o.net, "brd", str(i.network.broadcast_address), "dev", o.port); b.sysctl("ipv4/ip_forward", 1); b.route()

    def router_off(b):
        u = b.u
        if not u.get("router"): return
        b.back("ipv4/ip_forward"); run("ip", "addr", "del", u["addr"], "dev", u["port"], ok=False); run("ip", "route", "del", "default", "dev", u["tun"], ok=False)
        for r in u.get("routes", []):
            if " dev %s" % u["port"] not in r: run("ip", "route", "replace", *r.replace("linkdown", "").split(), ok=False)
        del u["router"]; b.save(); b.client_on(u["port"])

    def client_on(b, port):
        """the port's usual DHCP client again (its own command line, but without 'try once': it must also find a network that comes later)"""
        if not b.u.get("client") or b.clients(port): return
        a = [x for x in b.u["client"] if x not in ("-1", "-v", "-d")]; a[1:1] = [] if "-nw" in a else ["-nw"]
        try: subprocess.Popen(a, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True); b.log("the port is an ordinary network port again (" + " ".join(a[:3]) + " ...)")
        except OSError as e: b.log("the DHCP client did not start:", e)

    def route(b):
        if b.u.get("router") and b.tun_up(): run("ip", "route", "replace", "default", "dev", b.o.tun, ok=False)

    def tun_up(b):
        try: return bool(int(rd(ROOT + "/sys/class/net/%s/flags" % b.o.tun, "0"), 16) & 1)
        except ValueError: return False

    def undo(b):
        b.load()
        for f in (b.router_off, b.fw_off):
            try: f()
            except (RuntimeError, OSError, subprocess.SubprocessError) as e: b.log("taking back:", e); b.u["failed"] = str(e)
        for p in list(b.u.get("sysctl", {})): b.back(p.replace(ROOT + "/proc/sys/net/", "", 1))
        e = b.u.pop("failed", None)
        if e: b.save(); return e
        try: os.unlink(b.d + "/undo.json")
        except OSError: pass
        return ""


# ------------------------------------------------------------------------------------------------ the router
class Router:
    def __init__(s, d, o):
        s.d, s.o, s.b = d, o, Board(d, o); s.ip = ipaddress.ip_interface(o.net); s.net = s.ip.network; s.dns = b"".join(ipaddress.IPv4Address(x).packed for x in o.dns.split(","))
        s.st = ""; s.socks = {}; s.seen = {}; s.macs = set(); s.netsign = ""; s.changes = None; s.t_up = 0; s.next = 0; s.clean = -1e9; s.looking = None; s.pend = {}; s.badip = {}; s.xid = int.from_bytes(os.urandom(4), "big"); s.tunix = None; s.text = ""; s.lasterr = ""
        try: s.leases = {bytes.fromhex(k): v for k, v in json.load(open(d + "/leases.json")).items() if ipaddress.IPv4Address(v[0]) in s.net}
        except (OSError, ValueError): s.leases = {}

    def say(s, st, text=""):
        new = (st + " " + text).strip()
        if new != s.text: wr(s.d + "/state.new", new + "\n"); os.replace(s.d + "/state.new", s.d + "/state"); s.b.log("STATE", new); s.text = new
        s.st = st

    def sysnet(s, f, d=""): return rd(ROOT + "/sys/class/net/%s/%s" % (s.o.port, f), d)

    def known(s):
        """the routers and DHCP servers of the networks this port has been in (dhclient's lease files)"""
        r = set()
        for f in glob.glob(LEASEFILES):
            for m in re.finditer(r"option (?:routers|dhcp-server-identifier) ([0-9., ]+);", rd(f)[-20000:]): r |= {x.strip() for x in m.group(1).split(",")}
        return r - {str(s.ip.ip), ""}

    def open(s):
        for x in s.socks.values(): x.close()
        p = s.o.port; s.mac = bytes.fromhex(s.sysnet("address").replace(":", "")); s.kn = s.known()
        s.socks = {"dhcp": raw_sock(p, 0x0800, F_DHCP), "arp": raw_sock(p, 0x0806), "lldp": raw_sock(p, 0x88cc, groups=NEAR), "llc": raw_sock(p, 0x0004)}

    def tx(s, f):
        try: s.socks["dhcp"].send(f)
        except OSError as e: s.b.log("send:", e)

    def probe(s, extra=()):
        """is anybody else in charge here? One DHCP question with the port's own address and ARP for the routers we know"""
        any4, z = ipaddress.IPv4Address("255.255.255.255"), ipaddress.IPv4Address(0); s.xid = (s.xid + 1) & 0xffffffff
        s.tx(udp_frame(b"\xff" * 6, s.mac, z, any4, CLI, SRV, bootp(1, s.xid, s.mac, 0x8000, opts=[(53, bytes([DISCOVER])), (55, b"\x01\x03\x06")])))
        for x in sorted(s.kn)[:8] + [str(y) for y in extra]: s.tx(arp(1, s.mac, z, b"", ipaddress.IPv4Address(x)))

    def look(s, secs, extra=()): s.looking = (mono(), mono() + secs); s.probe(extra)

    def sign(s, what, sticky=False):
        """somebody else runs a network on this cable"""
        s.seen[what] = mono()
        if sticky: s.netsign = what
        s.pend.clear()
        if s.st in ("ROUTER", "CHECKING"): s.client(what)

    def machine(s, mac):
        if mac == s.mac or mac[0] & 1 or mac == b"\0" * 6 or mac in s.macs: return
        s.macs.add(mac)
        if len(s.macs) > s.o.devices: s.sign("%d machines on the cable, CPE_DEVICES=%d" % (len(s.macs), s.o.devices), True)

    def client(s, why):
        if s.b.u.get("router"): s.b.router_off()
        else: s.b.client_on(s.o.port)
        s.say("REFUSED", why + ": this is a network of its own, the port stays an ordinary network port"); s.next = mono() + T["look"]

    def router(s):
        for l in run("ip", "-4", "-o", "addr", "show").splitlines():
            w = l.split(); n = ipaddress.ip_interface(w[w.index("inet") + 1] if "peer" not in w else w[w.index("peer") + 1]).network
            if w[1] != s.o.port and n.overlaps(s.net): raise RuntimeError("CPE_NET %s is in use on %s" % (s.net, w[1]))
        s.b.router_on(); s.next = mono() + T["look"]; s.clean = mono(); s.show()

    def show(s):
        if s.st not in ("ROUTER", "CHECKING", "REFUSED"): return
        d = [v for v in s.leases.values() if v[1] > time.time()]; s.say("ROUTER", "%s | %s | %s" % (s.ip.ip, "devices: " + ", ".join(v[0] + (" (%s)" % v[2] if v[2] else "") for v in d[:4]) + (" and %d more" % (len(d) - 4) if len(d) > 4 else "") if d else "no device has an address yet", "internet through the UE" if s.b.tun_up() else "no internet: the UE is not connected"))

    def down(s):
        if s.b.u.get("router"): s.b.router_off()
        s.seen.clear(); s.macs.clear(); s.netsign = ""; s.pend.clear(); s.looking = None

    def link(s):
        """called for every link message and every tick. carrier_changes counts also a cable that was swapped faster than we look"""
        ch, up = s.sysnet("carrier_changes"), s.sysnet("carrier", "0") == "1" and os.path.exists(ROOT + "/sys/class/net/" + s.o.port)
        if (ch, up) != s.changes:
            s.changes = (ch, up); s.down()
            if up: s.open(); s.t_up = mono(); s.plan = [mono() + x * T["check"] for x in (0.1, 0.35, 0.7)]; s.say("CHECKING", "looking for another DHCP server on the cable (%d s)" % T["check"])
            else: s.say("NOCABLE", "nothing is plugged in at " + s.o.port)
        ix = rd(ROOT + "/sys/class/net/%s/ifindex" % s.o.tun) if s.b.tun_up() else None
        if ix != s.tunix:
            s.tunix = ix
            if ix:
                if s.o.rps: wr(ROOT + "/sys/class/net/%s/queues/rx-0/rps_cpus" % s.o.tun, "1")      # the kernel's work for a downlink packet (forwarding, address translation, sending) on CPU 0 and not in the UE's PDCP thread
                wr(ROOT + "/proc/sys/net/ipv6/conf/%s/disable_ipv6" % s.o.tun, "1"); s.b.route()       # the rules above are IPv4: no second door
            if s.st == "ROUTER": s.show()

    def tick(s):
        t = mono()
        if s.st == "CHECKING":
            while s.plan and t >= s.plan[0]: s.plan.pop(0); s.probe([s.ip.ip])
            if t >= s.t_up + T["check"]: s.router()
        elif s.st == "ROUTER":
            if s.looking and t >= s.looking[1]:
                s.clean = s.looking[0]; s.looking = None
                for m in list(s.pend): s.reply(s.pend.pop(m))
            if t >= s.next and not s.looking: s.next = t + T["look"]; s.look(T["quick"])
            if any(v[1] <= time.time() for v in s.leases.values()): s.leases = {k: v for k, v in s.leases.items() if v[1] > time.time()}; s.store(); s.show()
        elif s.st == "REFUSED" and t >= s.next:
            s.next = t + T["look"]
            if not s.netsign and t - max(s.seen.values(), default=-1e9) > T["silent"]: s.seen.clear(); s.t_up = t; s.plan = [t + x * T["check"] for x in (0, 0.35, 0.7)]; s.say("CHECKING", "nothing heard of the other network for %d s: looking again" % T["silent"])
            else: s.probe()

    def store(s): wr(s.d + "/leases.json.new", json.dumps({k.hex(): v for k, v in s.leases.items()})); os.replace(s.d + "/leases.json.new", s.d + "/leases.json")

    def pick(s, mac, want):
        v = s.leases.get(mac)
        if v: return ipaddress.IPv4Address(v[0])
        used = {x[0] for k, x in s.leases.items()} | {str(k) for k, v in s.badip.items() if v > mono()} | {str(p.offer) for p in s.pend.values()}; h = sum(mac) % 100; pool = [s.net.network_address + 100 + (h + i) % 100 for i in range(100)]
        if want in pool: pool.insert(0, want)
        return next((p for p in pool if str(p) not in used), None)

    def reply(s, q):
        yi = q.offer; typ = OFFER if q.type == DISCOVER else ACK; o = [(53, bytes([typ])), (54, s.ip.ip.packed)]
        if q.type != INFORM:
            name = re.sub(r"[^A-Za-z0-9_.-]", "", q.o.get(12, b"").decode("ascii", "ignore"))[:24]; s.leases[q.mac] = [str(yi), time.time() + (60 if typ == OFFER else LEASE_S + 30), name]
            o.append((51, struct.pack("!I", LEASE_S)))
        o += [(1, s.net.netmask.packed), (28, s.net.broadcast_address.packed), (3, s.ip.ip.packed), (6, s.dns)]; mtu = int(rd(ROOT + "/sys/class/net/%s/mtu" % s.o.tun, "1500"))
        if 576 <= mtu < 1500: o.append((26, struct.pack("!H", mtu)))
        s.send(q, bootp(2, q.xid, q.mac, q.flags, q.ci, None if q.type == INFORM else yi, s.ip.ip, o), q.ci if q.type == INFORM else yi)
        if typ == ACK: s.store(); s.show()

    def send(s, q, data, to):
        bc = ipaddress.IPv4Address("255.255.255.255"); b = to is None or (q.flags & 0x8000 and int(q.ci) == 0); s.tx(udp_frame(b"\xff" * 6 if b else q.mac, s.mac, s.ip.ip, bc if b else to, SRV, CLI, data))

    def dhcp(s, f):
        q = Dhcp(f)
        if q.op == 2 or q.sport == SRV and q.type in (OFFER, ACK, NAK): return s.sign("a DHCP server answers: %s" % (q.server or q.sip))
        if int(q.gi): return s.sign("a DHCP relay: %s" % q.gi, True)
        s.machine(q.smac)
        if q.type == REQUEST and q.server and q.server != s.ip.ip: return s.sign("a machine uses the DHCP server %s" % q.server)
        if s.st != "ROUTER": return
        if q.type in (RELEASE, DECLINE):
            v = s.leases.pop(q.mac, None)
            if q.type == DECLINE and v: s.badip[ipaddress.IPv4Address(v[0])] = mono() + 600
            s.store(); s.show(); return
        if q.type == INFORM: q.offer = q.ci; return s.reply(q) if q.ci in s.net else None
        mine = s.leases.get(q.mac); have = ipaddress.IPv4Address(mine[0]) if mine else None
        if q.type == DISCOVER:
            q.offer = s.pick(q.mac, q.want)
            if q.offer is None: return s.b.log("no free address")
            if mono() - s.clean <= T["fresh"]: return s.reply(q)
            s.pend[q.mac] = q       # first ask once more whether another server is there: somebody may have put this device and the board into a real network through a small switch
            if not s.looking: s.look(T["quick"], [q.offer] if not mine else [])
        elif q.type == REQUEST:
            ip = q.want or (q.ci if int(q.ci) else None)
            if ip is None or ip not in s.net: return            # another network's address: silent, never a NAK (we are not the authority of any other network)
            if have is None and int(q.ci) and str(ip) not in {v[0] for v in s.leases.values()} and 100 <= int(ip) & 255 < 200: have = ip      # a renewal from before our restart
            if ip == have: q.offer = ip; return s.reply(q)
            s.send(q, bootp(2, q.xid, q.mac, q.flags, None, None, None, [(53, bytes([NAK])), (54, s.ip.ip.packed)]), None)

    def arp_in(s, f):
        op, smac, sip = struct.unpack("!6xH6s4s", f[14:32]); sip = ipaddress.IPv4Address(sip)
        if smac == s.mac: return
        s.machine(smac)
        if str(sip) in s.kn: s.sign("the router %s of an earlier network is there" % sip)
        elif sip == s.ip.ip: s.sign("another machine has the address %s" % sip)
        else:
            for m, q in list(s.pend.items()):
                if sip == q.offer and smac != q.mac: s.badip[sip] = mono() + 600; del s.pend[m]

    def rx(s, n):
        for _ in range(64):
            try: f = s.socks[n].recv(2048)
            except BlockingIOError: return
            except OSError: return                   # the port went away: link() sees it
            try:
                if n == "dhcp": s.dhcp(f)
                elif n == "arp": s.arp_in(f)
                elif n == "lldp":
                    if lldp_is_switch(f): s.sign("a managed switch is on the cable", True)
                elif f[:6] == STP or f[:5] == NEAR[3][:5]: s.sign("a managed switch is on the cable", True)
            except (ValueError, IndexError, KeyError, struct.error): pass      # not a packet we understand: nothing

    def run(s):
        o = s.o; b = s.b; lk = open(s.d + "/lock", "w")
        try: fcntl.flock(lk, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError: print("already running"); return 3
        r, w = socket.socketpair(); w.setblocking(False); signal.set_wakeup_fd(w.fileno()); stop = []
        for g in (signal.SIGTERM, signal.SIGINT): signal.signal(g, lambda *a: stop.append(1))
        b.load()
        if b.u: e = b.undo(); b.log("took back what an earlier helper left", e)
        b.u.setdefault("client", next((a for _, a in b.clients(o.port)), ["/sbin/dhclient", "-4", "-pf", "/run/dhclient.%s.pid" % o.port, "-lf", "/var/lib/dhcp/dhclient.%s.leases" % o.port, o.port] if o.port == "eth0" else None))
        nl = socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, 0); nl.bind((0, 1)); nl.setblocking(False); rc = 0; n = 0
        try:
            b.fw_on()
            for k, v in (("netdev_max_backlog", 4000), ("dev_weight", 16), ("netdev_budget", 32)): b.sysctl("core/" + k, v)
            # CPU 0 also takes the fabric's interrupt, which wakes the UE's receive thread: 3.6 ms without it have cost
            # the cell once. Linux may forward up to 300 packets in one go (several ms here) before that thread's turn:
            # now 16 to 32. And ~0.2 s of downlink at 200 Mbit/s may wait for CPU 0 instead of 1000 packets
            while not stop:
                s.link(); s.tick()
                fds = {x.fileno(): k for k, x in s.socks.items()}; up = s.changes[1]
                ready, _, _ = select.select([nl, r] + (list(fds) if up else []), [], [], 0.5 if s.st == "CHECKING" or s.looking or s.pend else 2.0)
                if nl in ready:
                    try:
                        while nl.recv(65536): pass
                    except OSError: pass
                    s.link()                   # first the cable, then what came over it
                for x in ready:
                    if x in fds and s.socks and fds[x] in s.socks: s.rx(fds[x])
        except Exception as e:                 # anything unforeseen: no router, everything back, and say so
            b.log("ERROR", repr(e)); rc = 1; s.lasterr = str(e)[:200] or repr(e)
        for x in s.socks.values(): x.close()
        e = b.undo(); s.say("FAILED" if rc or e else "OFF", (s.lasterr or e) + (" (not everything could be taken back: %s)" % e if e else "") if rc or e else ""); return rc


def main(a):
    if len(a) == 3 and a[0] == "check": b = check(a[1], a[2]); print("\n".join(b)); return 1 if b else 0
    if len(a) == 2 and a[0] == "undo":
        if not os.path.exists(a[1] + "/undo.json"): return 0
        e = Board(a[1]).undo(); print(e or "taken back"); return 1 if e else 0
    if len(a) < 2 or a[0] != "run": print(__doc__); return 2
    import argparse
    p = argparse.ArgumentParser(); p.add_argument("--port", default="eth0"); p.add_argument("--net", default="192.168.50.1/24"); p.add_argument("--dns", default="8.8.8.8,1.1.1.1"); p.add_argument("--devices", type=int, default=1); p.add_argument("--tun", default="oaitun_ue1"); p.add_argument("--rps", type=int, default=1)
    o = p.parse_args(a[2:]); os.umask(0o022); os.makedirs(a[1], exist_ok=True); return Router(a[1], o).run()


if __name__ == "__main__": sys.exit(main(sys.argv[1:]))
