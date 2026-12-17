#!/bin/bash
# r5s_board.sh STEP - the steps around the R5 program and its helper ("agent") on the A53. Runs ON THE BOARD as root, one step per call; ue20 calls it.
#   pre, irqchk, state, snap, check    read-only checks
#   apply | load | stop | remove       device-tree overlay and R5 program (through r5_board.sh)
#   agent | agent_stop | agent_wait    the helper process that gives the R5 its configuration; log on tmpfs
#   r5stop | rollback                  stop everything in the right order, also after an error
#   arm_a1 | disarm_a1                 allow / forbid that the radio daemon opens the R5's receive ring at its next start
# Two switches protect the hardware: R5S1_APPROVED_A1=yes (the R5 side may consume its receive ring) and R5S1_APPROVED_A2=yes (the R5 may send jobs to the fabric).
# ue20 sets both. Environment: R5S_FW / R5S_AGENT (program pair, here ue_r5_s2.elf / r5s2_agent), R5S_AGENT_ARGS, R5S_RUNID (name of the run, first line of the log).
# Prints "STEP <name> OK" or "STEP <name> FAIL: why" last; exit 0 / 1.
set -u
D=$(cd "$(dirname "$0")" && pwd)
STEP=${1:?step}
FW=${R5S_FW:-ue_r5_s0.elf}; DTBO=r5fss_lockstep_h0.dtbo; MODE=lockstep
AG=${R5S_AGENT:-r5s_agent}; FWN=${FW%.elf}
case "$FW:$AG" in ue_r5_s0.elf:r5s_agent|ue_r5_s1.elf:r5s1_agent|ue_r5_s2.elf:r5s2_agent) ;; *) echo "STEP $STEP FAIL: image / agent pair $FW / $AG unknown"; exit 1 ;; esac
FLAG=/dev/shm/ue_ring_r5.json
U20=/home/xilinx/ue_20a
DBG=/sys/kernel/debug
exec < /dev/null
ok() { echo "STEP $STEP OK${1:+: $1}"; exit 0; }
fail() { echo "STEP $STEP FAIL: $*"; exit 1; }
say() { echo "[$STEP] $*"; }
rb() { bash "$D/r5_board.sh" "$1" "$FW" "$DTBO" "$MODE"; }
RUNID=${R5S_RUNID:-}
case "$RUNID" in *[!A-Za-z0-9_.-]*) echo "STEP $STEP FAIL: R5S_RUNID '$RUNID' (only A-Za-z0-9_.-)"; exit 1 ;; esac
# the agent's stdout goes to tmpfs ($AL, /dev/shm); $D/agent.log is a symlink to it: a real-time loop never writes files on the SD card
AL=/dev/shm/r5s_alog_$(basename "$D").log
alog_rotate() { if [ -e "$D/agent.log" ]; then rm -f "$D/agent.log.prev" && cp -fL "$D/agent.log" "$D/agent.log.prev" && rm -f "$D/agent.log"; elif [ -L "$D/agent.log" ]; then rm -f "$D/agent.log"; fi; [ ! -e "$D/agent.log" ] && [ ! -L "$D/agent.log" ]; }   # the log may be a symlink to tmpfs; rm -f the old .prev first
alog_id() { head -1 "$D/agent.log" 2>/dev/null | awk '$1 == "R5S_RUNID" {print $2}'; }
alog_show() {   # the verdict lines of agent.log, only if it is this run's
  [ -f "$D/agent.log" ] || { say "no agent.log (no agent started in this run)"; return 0; }
  if [ -n "$RUNID" ] && [ "$(alog_id)" != "$RUNID" ]; then
    say "agent.log is NOT this run's (its id '$(alog_id)', this run $RUNID): its verdict lines are not shown"; return 0; fi
  /usr/bin/grep -E 'R5S_VERDICT|R5S_FINAL|R5S_RECLOG|FENCE|REFUSED|exited' "$D/agent.log" | sed 's/^/    /'
}
# before any remoteproc stop of ue_r5_s2: its quiesce + the UE glue's leave; exit 3 = the glue still has the page mapped while a UE runs -> the R5 must
# NOT be stopped (its memory would go back to Linux under the glue)
s2_quiesce_ok() {
  local R pa; R=$(rp0); [ -n "$R" ] || return 0
  [ "$(cat /sys/class/remoteproc/$R/firmware 2>/dev/null)" = ue_r5_s2.elf ] && [ "$(cat /sys/class/remoteproc/$R/state 2>/dev/null)" = running ] || return 0
  pa=$(shm_pa); [ -n "$pa" ] || return 0
  [ -f "$D/r5s2_page.py" ] || { [ -z "$(pidof nr-uesoftmodem)" ]; return; }   # no helper shipped: stop only without a UE
  python3 -I "$D/r5s2_page.py" "$pa" quiesce | sed 's/^/    /'
  [ "${PIPESTATUS[0]}" != 3 ]
}
rp0() { local r of; for r in /sys/class/remoteproc/remoteproc*; do [ -e "$r" ] || continue; of=$(readlink -f "$r/device/of_node" 2>/dev/null)
        case "$of" in */remoteproc@ffe00000/r5f@0) echo "${r##*/}"; return ;; esac; done; }
shm_pa() { local R l; R=$(rp0); [ -n "$R" ] || return 0; l=$(head -c 255 "$DBG/remoteproc/$R/trace1" 2>/dev/null | head -1)
           l=$(echo "$l" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p'); [ -n "$l" ] && [ "$l" != 00000000 ] && echo "$l"; }
a1_state() {
  say "flag file $FLAG: $([ -f "$FLAG" ] && cat "$FLAG" | tr -d '\n' || echo absent)"
  say "~/ue_20a/ring_v20.py md5 $(md5sum < $U20/ring_v20.py 2>/dev/null | cut -c1-32) (frozen backup: $([ -f $U20/ring_v20.py.before_r5s1 ] && md5sum < $U20/ring_v20.py.before_r5s1 | cut -c1-32 || echo none))"
  say "bundle ring_v20.py md5 $(md5sum < "$D/ring_v20.py" | cut -c1-32)"
  if [ -f /dev/shm/ue_ring.json ]; then
    say "hand-over: $(python3 -I -c 'import json;j=json.load(open("/dev/shm/ue_ring.json"));print("gen",j.get("gen"),"ring_r",j.get("ring_r","absent (ring R off)"))')"
  else say "hand-over /dev/shm/ue_ring.json absent (no radio daemon)"; fi
  say "GIC 121/122/123 lines: $(/usr/bin/grep -E ' (121|122|123):| GIC.* (121|122|123) ' /proc/interrupts | tr -s ' ' | tr '\n' ';' || echo none)"
}

irq122() { # 0 = no Linux handler on GIC SPI 122 (hwirq 122 = pl_ps_irq0[1] = ue_ringw.irq_r)
  local l; l=$(/usr/bin/grep -E 'GIC[^ ]* +122 ' /proc/interrupts)
  [ -z "$l" ] && { say "GIC 122 (IRQ R): no Linux handler (as designed: enabled in neither GIC)"; return 0; }
  say "GIC 122 line: $l"; return 1
}

case "$STEP" in
state)
  say "STATE bit_9a=$(cat /home/xilinx/ue_9a/bit_name 2>/dev/null) bit_20a=$(cat $U20/bit_name 2>/dev/null) json9a_md5=$(md5sum < /home/xilinx/ue_9a/ue_radiod.json 2>/dev/null | cut -c1-8)"
  say "STATE daemon=$(ps -eo args | /usr/bin/grep -E '[u]e_radiod.py' | /usr/bin/grep -oE '/home/xilinx/ue_[0-9a-z]+' | head -1) ue=$(pidof nr-uesoftmodem | wc -w) probe=$(pidof ring_probe | wc -w) agent=$(pidof r5s_agent r5s1_agent r5s2_agent | wc -w)"
  # rt_iso: a signature WITHOUT counts: wq mask, distinct IRQ masks, distinct thread masks, and the script's own "irqs differing from saved"
  RTS=absent
  if [ -x /dev/shm/rt_iso.sh ]; then
    RTS=$(bash /dev/shm/rt_iso.sh show 2>&1 | awk '/^wq /{w=$2} /^irq masks:/{for(i=4;i<=NF;i+=2) m=m","$i} /^tid masks:/{for(i=4;i<=NF;i+=2) t=t","$i} /^irqs differing/{d=$NF} END{print "wq" w "/irq" m "/tid" t "/diff" d}' | tr -d ' ')
  fi
  say "STATE rt_iso=$RTS nproc=$(nproc --all) boot=$(cat /proc/sys/kernel/random/boot_id) up=$(cut -d' ' -f1 /proc/uptime)"
  say "STATE cma_free_kb=$(awk '/CmaFree/{print $2}' /proc/meminfo) handover=$([ -f /dev/shm/ue_ring.json ] && echo present || echo absent) flag=$([ -f "$FLAG" ] && echo present || echo absent)"
  ok
  ;;
ringregs) # read-only MMIO of ue_ringw (bases from the hand-over file): ring R registers vs the hand-over, counters
  # a stale hand-over file + another bitstream = an undecoded PL read (hang risk)
  ps -eo args= | /usr/bin/grep -qE '[p]ython3 .*/home/xilinx/ue_20a/ue_radiod.py' || fail "no radio daemon runs: no PL read"
  python3 -I - <<'PY' || fail "ring R registers differ from the hand-over file (or no hand-over)"
import json, mmap, os, struct, sys
j = json.load(open("/dev/shm/ue_ring.json"))
rr = j.get("ring_r")
base = j["bases"]["ue_ringw"]
fd = os.open("/dev/mem", os.O_RDONLY | os.O_SYNC)
m = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED, mmap.PROT_READ, offset=base)
rd = lambda o: struct.unpack_from("<I", m, o)[0]
regs = dict(base_r=rd(0x1C), desc_r=rd(0x34), n_log2_r=rd(0x48) & 0xFF, cls_r=rd(0x60), ctl=rd(0x90) & 0xFF, state=rd(0x158),
            prod_r=rd(0xA8), cons_r=rd(0x58), frames_r=rd(0xC8), drop_full_r=rd(0xE8), irqs_r=rd(0x128), prod_a=rd(0x98), cons_a=rd(0x50))
print("[ringregs] " + " ".join("%s=%#x" % (k, v) for k, v in regs.items()))
print("[ringregs] hand-over ring_r: %s" % rr)
ok = rr is not None and regs["base_r"] == rr["rr_slots"] and regs["desc_r"] == rr["rr_desc"] and regs["n_log2_r"] == rr["rr_n_log2"] and regs["cls_r"] == rr["rr_cls"]
sys.exit(0 if ok else 1)
PY
  ok "ring R registers = the hand-over (read-only)"
  ;;
irqwatch) # read-only: /proc/interrupts + /proc/stat over R5S_IRQ_S s: per-IRQ rates, the A53 CPU load, GIC 122 handler
  S_=${R5S_IRQ_S:-30}
  cp /proc/interrupts "$D/.irq0"; head -1 /proc/stat > "$D/.cpu0"; sleep "$S_"; cp /proc/interrupts "$D/.irq1"; head -1 /proc/stat > "$D/.cpu1"
  python3 -I - "$D/.irq0" "$D/.irq1" "$D/.cpu0" "$D/.cpu1" "$S_" "${R5S_IRQ_MAX:-100000}" <<'PY' || fail "interrupt storm / IRQ 122 handler (see above)"
import sys
def irqs(p):
    d = {}
    for l in open(p).read().splitlines()[1:]:
        w = l.split()
        if not w or not w[0].endswith(":"):
            continue
        n = [int(x) for x in w[1:5] if x.isdigit()]
        d[w[0][:-1]] = (sum(n), " ".join(w[5:])[:60])
    return d
a, b, s, mx = irqs(sys.argv[1]), irqs(sys.argv[2]), float(sys.argv[5]), float(sys.argv[6])
rates = sorted(((b[k][0] - a.get(k, (0, ""))[0]) / s, k, b[k][1]) for k in b)[::-1]
print("[irqwatch] top IRQ rates /s over %.0f s: %s" % (s, "; ".join("%s %.0f (%s)" % (k, r, n) for r, k, n in rates[:6])))
c0 = [int(x) for x in open(sys.argv[3]).read().split()[1:]]; c1 = [int(x) for x in open(sys.argv[4]).read().split()[1:]]
d = [y - x for x, y in zip(c0, c1)]; tot = sum(d) or 1
print("[irqwatch] A53 CPU over the window: busy %.1f %% (user %.1f sys %.1f irq %.1f softirq %.1f)" % (
    100.0 * (tot - d[3] - d[4]) / tot, 100.0 * d[0] / tot, 100.0 * d[2] / tot, 100.0 * d[5] / tot, 100.0 * d[6] / tot))
g122 = [k for k in b if " 122 " in " %s " % b[k][1]]
print("[irqwatch] GIC 122 lines: %s" % (g122 or "none"))
sys.exit(1 if g122 or rates[0][0] > mx else 0)
PY
  ok "no IRQ above ${R5S_IRQ_MAX:-100000}/s, no handler on GIC 122"
  ;;
stats) # the daemon's STATS (one-shot client; only while no probe holds the control link)
  cd $U20 && timeout 20 python3 u9ctl.py --board 127.0.0.1 STATS 2>&1 | tr ' ,' '\n\n' | /usr/bin/grep -E '^(ringw_|ringr_|ring_)' | tr '\n' ' '; echo
  ok
  ;;
probe_dev)   # ring_probe dev: START -> EN_A | EN_R, the RX stream through ring A, STATS
           # through ring R; background, CPU 1, log $D/probe.log
  [ -x $U20/ring_probe ] || fail "$U20/ring_probe missing"
  [ -n "$(pidof ring_probe)" ] && fail "a ring_probe runs already"
  # fully detached: stdin / stdout / stderr of the backgrounded shell are NOT the caller's
  setsid nohup bash -c "cd $U20 && taskset -c 1 timeout -k 5 $(( ${R5S_DEV_S:-60} + 40 )) ./ring_probe dev ${R5S_DEV_S:-60} 3700020000 61440000; echo PROBE_RC \$?" \
    > "$D/probe.log" 2>&1 < /dev/null &
  sleep 3
  pidof ring_probe > /dev/null || { tail -5 "$D/probe.log"; fail "ring_probe exited at once"; }
  ok "ring_probe dev ${R5S_DEV_S:-60} s running"
  ;;
probe_wait)
  for i in $(seq 1 $(( (${R5S_DEV_S:-60} + 60) * 2 ))); do [ -z "$(pidof ring_probe)" ] && break; sleep 0.5; done
  [ -n "$(pidof ring_probe)" ] && { pkill -x ring_probe; sleep 1; }
  /usr/bin/grep -E 'types:|stream:|RING|PROBE_RC|cost:' "$D/probe.log" | cut -c1-300 | sed 's/^/    /'
  /usr/bin/grep -q 'PROBE_RC 0' "$D/probe.log" || fail "ring_probe rc != 0"
  ok
  ;;
irqchk) # read-only, also while ring R runs: IRQ R must have no handler on the A53
  irq122 || fail "GIC 122 has a Linux handler"
  ok
  ;;
pre)
  rb pre | sed '$d'; [ "${PIPESTATUS[0]}" = 0 ] || fail "r5_board.sh pre failed (see above)"
  a1_state
  for f in "$FW" "$AG" ring_v20.py r5_board.sh r5_shm_read.py "$DTBO"; do [ -f "$D/$f" ] || fail "bundle: $f missing"; done
  say "bundle md5: $(cd "$D" && md5sum "$FW" "$AG" ring_v20.py | tr -s ' ' | tr '\n' ';')"
  [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && fail "an r5s_agent runs already (pid $(pidof r5s_agent r5s1_agent r5s2_agent))"
  irq122 || fail "GIC 122 (IRQ R, a LEVEL line that stays high while ring R holds unread frames) has a Linux handler: ring R would storm the A53"
  ok "read-only checks done"
  ;;
arm_a1)
  [ "${R5S1_APPROVED_A1:-}" = yes ] || fail "REFUSED: opening the R5's receive ring needs R5S1_APPROVED_A1=yes"
  python3 -I -c "import ast;ast.parse(open('$D/ring_v20.py').read())" || fail "bundle ring_v20.py does not parse"
  /usr/bin/grep -q 'R5S1_APPROVED_A1=yes' "$D/ring_v20.py" || fail "bundle ring_v20.py is not the ring-R-capable module"
  [ -f $U20/ring_v20.py ] || fail "$U20/ring_v20.py missing"
  if ! [ -f $U20/ring_v20.py.before_r5s1 ]; then
    /usr/bin/grep -q 'R5S1_APPROVED_A1' $U20/ring_v20.py && fail "$U20/ring_v20.py already has R5 support but its original is not there: restore by hand"
    cp -p $U20/ring_v20.py $U20/ring_v20.py.before_r5s1 || fail "backup"
  fi
  install -m 0644 -o "$(stat -c %U $U20/ring_v20.py)" -g "$(stat -c %G $U20/ring_v20.py)" "$D/ring_v20.py" $U20/ring_v20.py || fail "install ring_v20.py"
  printf '{"approval": "R5S1_APPROVED_A1=yes", "n_log2_r": %d, "cls_r": %d, "plumb_stats": %d, "by": "r5s_stage.sh", "t": "%s"}\n' \
    "${R5S_NLOG2:-8}" $(( (1 << 0x15) | (1 << 0x1A) )) "$([ "${R5S_PLUMB:-0}" = 1 ] && echo 1 || echo 0)" "$(date -Is)" > "$FLAG.tmp" && mv "$FLAG.tmp" "$FLAG" || fail "flag file"
  a1_state
  ok "A1 armed: ring R comes on at the next start of the radio daemon (n_log2_r ${R5S_NLOG2:-8}, DCI_REC | SLOT_TICK)"
  ;;
disarm_a1)
  rm -f "$FLAG"
  if [ -f $U20/ring_v20.py.before_r5s1 ]; then
    cp -p $U20/ring_v20.py.before_r5s1 $U20/ring_v20.py && rm -f $U20/ring_v20.py.before_r5s1 || fail "restore ring_v20.py"
  fi
  /usr/bin/grep -q 'R5S1_APPROVED_A1' $U20/ring_v20.py && fail "$U20/ring_v20.py still has R5 support"
  a1_state
  ok "A1 disarmed: no flag file, the frozen ring_v20.py back (a running daemon keeps its ring R until it exits)"
  ;;
agent)
  [ "${R5S1_APPROVED_A1:-}" = yes ] || fail "REFUSED: the agent writes ue_ringw.cons_r : needs R5S1_APPROVED_A1=yes"
  pa=$(shm_pa); [ -n "$pa" ] || fail "no R5 carve-out address (R5 not running ue_r5_s0?)"
  [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && fail "an r5s_agent runs already"
  rm -f /dev/shm/r5s_stop
  DP=$(ps -eo pid=,args= | /usr/bin/grep -E '[p]ython3 .*/home/xilinx/ue_20a/ue_radiod.py' | awk '{print $1}' | head -1)
  [ -n "$DP" ] || fail "no radio daemon (python3 /home/xilinx/ue_20a/ue_radiod.py) runs: no ring to attach to"
  UP=$(pidof nr-uesoftmodem | awk '{print $1}')
  RL=${R5S_RECLOG:-/dev/shm/v10/run/dl_reclog.bin}; RLO=""; [ -f "$RL" ] && [ "${R5S_MODE:-}" != plumb ] && RLO="--reclog $RL"
  say "agent: PA $pa mode ${R5S_MODE:-observe} secs ${R5S_SECS:-0} ue-pid ${UP:-none} reclog $([ -n "$RLO" ] && echo "$RL" || echo none) cpu ${R5S_CPU:-0}"
  alog_rotate || fail "cannot rotate the old $D/agent.log"   # never append to / show an earlier run's log
  rm -f "$AL"; echo "R5S_RUNID ${RUNID:-unset} $(date -Is)" > "$AL" || fail "cannot write $AL"
  ln -sfn "$AL" "$D/agent.log" || fail "cannot link $D/agent.log -> $AL"
  R5S1_APPROVED_A1=yes setsid nohup taskset -c "${R5S_CPU:-0}" nice -n 5 "$D/$AG" "$pa" "${R5S_MODE:-observe}" "${R5S_SECS:-0}" \
    ${UP:+--ue-pid $UP} --daemon-pid "$DP" $RLO --print "${R5S_PRINT:-10}" --cpu -1 ${R5S_AGENT_ARGS:-} >> "$AL" 2>&1 &
  sleep 2
  head -5 "$D/agent.log" | sed 's/^/    /'
  pidof r5s_agent r5s1_agent r5s2_agent > /dev/null || { tail -5 "$D/agent.log"; fail "agent exited at once (see its log)"; }
  ok "agent running (pid $(pidof r5s_agent r5s1_agent r5s2_agent)), log $D/agent.log"
  ;;
agent_wait|agent_stop)
  [ "$STEP" = agent_stop ] && touch /dev/shm/r5s_stop
  for i in $(seq 1 $(( ${R5S_WAIT:-30} * 2 ))); do [ -z "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && break; sleep 0.5; done
  if [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ]; then say "agent still running after ${R5S_WAIT:-30} s: SIGTERM"; kill -TERM $(pidof r5s_agent r5s1_agent r5s2_agent); sleep 2; fi
  rm -f /dev/shm/r5s_stop
  alog_show   # only this run's log
  [ -z "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] || fail "agent does not exit"
  ok "agent ended"
  ;;
alog_reset)   # at the stage start (before anything can fail): the previous run's agent.log -> agent.log.prev
  [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && fail "an r5s_agent runs: its log is not rotated"
  alog_rotate || fail "cannot rotate $D/agent.log"
  ok "agent.log rotated (previous one: $([ -f "$D/agent.log.prev" ] && echo "agent.log.prev, id '$(head -1 "$D/agent.log.prev" | awk '$1 == "R5S_RUNID" {print $2}')'" || echo none)); this run ${RUNID:-unset}"
  ;;
r5stop|snap)
  pa=$(shm_pa); [ -n "$pa" ] || fail "no R5 carve-out address"
  if [ "$STEP" = r5stop ]; then out=$(R5S1_APPROVED_A1=yes "$D/$AG" "$pa" stop); else out=$("$D/$AG" "$pa" snap); fi
  echo "$out" | sed 's/^/    /'
  [ "$STEP" = r5stop ] && { echo "$out" | /usr/bin/grep -q 'R5S_VERDICT STOP ACKED' || fail "no stop ack"; }
  ok
  ;;
check)
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  [ "$(cat /sys/class/remoteproc/$R/state)" = running ] || fail "$R not running"
  T=$DBG/remoteproc/$R
  l1=$(head -c 255 "$T/trace1" | head -1); sleep 1; l2=$(head -c 255 "$T/trace1" | head -1)
  say "status t0: $l1"; say "status t1: $l2"
  c1=$(echo "$l1" | sed -n 's/.* cnt=\([0-9]*\).*/\1/p'); c2=$(echo "$l2" | sed -n 's/.* cnt=\([0-9]*\).*/\1/p')
  say "log (trace0):"; head -c 2000 "$T/trace0" | tr -d '\0' | sed 's/^/    /'
  case "$l2" in "$FWN "*) ;; *) fail "not the $FWN status line" ;; esac
  case "$l2" in *FAULT*|*NOSHM*|*TCMBAD*) fail "R5 reports: $l2" ;; esac
  if [ "$FWN" = ue_r5_s1 ] || [ "$FWN" = ue_r5_s2 ]; then   # the boot-time TCM self-check + the stack guard + the lockstep / combined-TCM mode
    case "$l2" in *" tcm=1 "*) ;; *) fail "ue_r5_s1: TCM self-check not passed ($l2)" ;; esac
    case "$l2" in *" sg=1"*) ;; *) fail "ue_r5_s1: stack guard not armed ($l2)" ;; esac
    head -c 2000 "$T/trace0" | tr -d '\0' | /usr/bin/grep -q 'RPU_GLBL_CNTL 00000050' || fail "ue_r5_s1: RPU_GLBL_CNTL is not 0x50 (lockstep + TCM_COMB) in its log"
    head -c 2000 "$T/trace0" | tr -d '\0' | /usr/bin/grep -q 'TCM self-check OK' || fail "ue_r5_s1: no 'TCM self-check OK' in its log"
  fi
  sp=$(echo "$l2" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p')
  al=$([ "$FWN" = ue_r5_s1 ] || [ "$FWN" = ue_r5_s2 ] && echo 262143 || echo 131071)
  [ -n "$sp" ] && [ "$sp" != 00000000 ] && [ $(( 0x$sp & al )) = 0 ] || fail "carve-out PA '$sp' missing or not aligned to $((al + 1)) B"
  [ -n "$c1" ] && [ -n "$c2" ] && [ "$((10#$c2))" -gt "$((10#$c1))" ] || fail "counter not moving ($c1 -> $c2)"
  pa=$(shm_pa); [ -n "$pa" ] || fail "no carve-out address"
  out=$("$D/$AG" "$pa" snap 2>&1); echo "$out" | head -3 | sed 's/^/    /'
  echo "$out" | /usr/bin/grep -q 'page OK' || fail "the R5S0 page / r5c control block not readable at $pa"
  ok "R5 running $FWN: counter $c1 -> $c2 in 1 s, page R5C1 + R5S0 at $pa (read-only snap)"
  ;;
apply|load|remove|diag)
  rb "$STEP"; exit $?
  ;;
stop)
  [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && fail "the agent still runs: agent_stop first"
  s2_quiesce_ok || fail "GLUE_ATTACHED: ue_r5_s2 quiesced but the UE glue has not left its page: not stopped while the UE runs"
  pa=$(shm_pa); [ -n "$pa" ] && R5S1_APPROVED_A1=yes "$D/$AG" "$pa" stop | /usr/bin/grep -E 'R5S_VERDICT' | sed 's/^/    /'
  rb stop; exit $?
  ;;
rollback)
  if [ -f "$D/probe.log" ] && [ -n "$(pidof ring_probe)" ]; then pkill -x ring_probe; sleep 1; say "our ring_probe stopped"; fi
  if [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ]; then touch /dev/shm/r5s_stop; sleep 1; [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] && kill -TERM $(pidof r5s_agent r5s1_agent r5s2_agent); sleep 1; fi
  rm -f /dev/shm/r5s_stop
  s2_quiesce_ok || fail "GLUE_ATTACHED: ue_r5_s2 quiesced but the UE glue has not left its page: rollback after the UE run ends"
  pa=$(shm_pa)
  if [ -n "$pa" ] && [ "$(cat /sys/class/remoteproc/$(rp0)/state 2>/dev/null)" = running ]; then
    for a in "$AG" r5s_agent r5s1_agent r5s2_agent; do   # whichever image runs (each agent refuses the other's page)
      [ -x "$D/$a" ] || continue
      out=$(R5S1_APPROVED_A1=yes timeout 5 "$D/$a" "$pa" stop 2>&1); echo "$out" | /usr/bin/grep -E 'R5S_VERDICT' | sed 's/^/    /'
      echo "$out" | /usr/bin/grep -q 'R5S_VERDICT STOP ACKED' && break
    done
  fi
  rb rollback | sed '$d'
  rm -f /lib/firmware/$FW /lib/firmware/ue_r5_s0.elf /lib/firmware/ue_r5_s1.elf /lib/firmware/ue_r5_s2.elf
  [ -n "$(rp0)" ] && fail "remoteproc still present"
  ok "R5 stopped, overlay removed, firmware file deleted, no agent (A1 arm state unchanged: use disarm_a1)"
  ;;
*) fail "unknown step" ;;
esac
