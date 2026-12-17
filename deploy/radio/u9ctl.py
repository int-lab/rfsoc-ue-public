#!/usr/bin/env python3
"""u9ctl.py - send commands to the radio daemon ue_radiod and print the replies.
The daemon serves ONE client, so this works only while no UE program is connected.

  sudo python3 u9ctl.py U9STATE
  sudo python3 u9ctl.py "REGR core=ue_recmux reg=ms_div" U9STATS
Commands that change nothing: U9STATE, U9STATS, STATS, GATES, REGR, MEMR. Anything else is sent as given."""
import argparse
import socket
import sys

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--board", default="127.0.0.1")
ap.add_argument("--port", type=int, default=50120)
ap.add_argument("cmds", nargs="+")
a = ap.parse_args()
s = socket.create_connection((a.board, a.port), timeout=5)
f = s.makefile("rw")
rc = 0
for c in a.cmds:
    f.write(c + "\n")
    f.flush()
    rep = f.readline().strip()
    if rep.startswith("OK ") and len(rep) > 300:
        head, *kv = rep.split()
        print(head, kv[0] if kv and "=" not in kv[0] else "")
        for t in kv:
            if "=" in t:
                print("  ", t)
    else:
        print(rep)
    rc |= 0 if rep.startswith("OK") else 1
f.write("BYE\n")
f.flush()
s.close()
sys.exit(rc)
