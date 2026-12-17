#!/bin/bash
# r5f_mem_board.sh STEP - is the R5's memory reserved? Runs ON THE BOARD as root. READ-ONLY.
#   memchk     before the R5 is loaded: the board was started with the boot label "r5f" (device tree /boot/system-r5f.dtb) and Linux keeps three regions free:
#                r5tbs 0x3EC80000 + 512 KiB and r5fw 0x3ED00000 + 256 KiB (not mapped by Linux), r5shm 0x3EF00000 + 1 MiB (reserved, mapped).
#              It looks at the live device tree, /proc/iomem and the kernel log. Without this the R5 program must NOT be loaded: it would write into Linux's memory.
#   memchk_pa  after the R5 is loaded: it uses the fixed page and nothing came from Linux's contiguous memory pool
# The variables R5F_DT, R5F_IOMEM, R5F_KLOG, R5F_MEMINFO, R5F_DBG and R5F_SYSRP point at other files for tests.
set -u
STEP=${1:?step}
DT=${R5F_DT:-/sys/firmware/devicetree/base}
IOMEM=${R5F_IOMEM:-/proc/iomem}
MEMINFO=${R5F_MEMINFO:-/proc/meminfo}
DBG=${R5F_DBG:-/sys/kernel/debug}
SYSRP=${R5F_SYSRP:-/sys/class/remoteproc}
exec < /dev/null
ok() { echo "STEP $STEP OK${1:+: $1}"; exit 0; }
fail() { echo "STEP $STEP FAIL: $*"; exit 1; }
say() { echo "[$STEP] $*"; }
# r5f_mem.h (checked against the header by tools/r5f_memmap_check.py board-script mode)
NODES="r5tbs@3ec80000:3ec80000:80000:nomap r5fw@3ed00000:3ed00000:40000:nomap r5shm@3ef00000:3ef00000:100000:map"
SHM_PA=3ef00000; SHM_LEN=100000
CMA_KB=524288
klog() { # the CURRENT boot's kernel log (journal first: the ring buffer wraps after days of zocl lines)
  if [ -n "${R5F_KLOG:-}" ]; then cat "$R5F_KLOG"; return; fi
  journalctl -k -b 0 --no-pager -o cat 2>/dev/null | head -400 | /usr/bin/grep -q 'Machine model' && { journalctl -k -b 0 --no-pager -o cat 2>/dev/null | head -400; return; }
  dmesg 2>/dev/null | head -400
}
case "$STEP" in
memchk)
  F=""
  [ -d "$DT/reserved-memory" ] || fail "no $DT/reserved-memory"
  for n in $NODES; do
    IFS=: read -r name base len kind <<< "$n"
    d="$DT/reserved-memory/$name"
    if [ ! -d "$d" ]; then F="$F no-node:$name"; say "MISSING $name (this boot did not use the r5f DTB?)"; continue; fi
    want=$(printf '%016x%016x' $((0x$base)) $((0x$len)))
    have=$(od -An -v -tx1 "$d/reg" 2>/dev/null | tr -d ' \n')
    [ "$have" = "$want" ] || F="$F reg:$name($have)"
    if [ "$kind" = nomap ]; then [ -e "$d/no-map" ] || F="$F not-nomap:$name"; else [ -e "$d/no-map" ] && F="$F nomap:$name"; fi
    [ -e "$d/compatible" ] && F="$F compatible:$name"
    [ -e "$d/status" ] && [ "$(tr -d '\0' < "$d/status")" != okay ] && F="$F disabled:$name"
    say "DT $name reg $have $([ -e "$d/no-map" ] && echo no-map || echo mapped)"
  done
  [ -n "$F" ] && fail "DT:$F (start the board with the boot label r5f; never load the R5 program without it)"
  # (2) /proc/iomem (root: real addresses; a non-root read shows zeros -> refused)
  python3 -I - "$IOMEM" <<'PY' || F="$F iomem"
import sys
top, cur = [], None
for l in open(sys.argv[1]):
    ind = len(l) - len(l.lstrip(" "))
    rng, _, name = l.strip().partition(" : ")
    a, b = (int(x, 16) for x in rng.split("-"))
    e = [a, b, name, ind]
    if ind == 0: top.append(e); cur = e; e.append([])
    elif cur is not None: cur[4].append(e)
if not top or all(t[0] == 0 and t[1] == 0 for t in top): print("[memchk] /proc/iomem shows no addresses (not root?)"); sys.exit(1)
bad = 0
def cover(lo, hi, lst, nm): return [x for x in lst if x[2] == nm and x[0] <= lo and x[1] >= hi - 1]
def over(lo, hi, lst): return [x for x in lst if x[0] < hi and x[1] >= lo]
NM = (0x3ec80000, 0x3ed40000); SH = (0x3ef00000, 0x3f000000)
r = cover(*NM, top, "reserved"); ram = [x for x in over(*NM, top) if x[2] == "System RAM"]
print("[memchk] iomem no-map r5tbs+r5fw %08x-%08x: top-level %s; System RAM over it: %s" % (NM[0], NM[1] - 1, ["%08x-%08x %s" % (x[0], x[1], x[2]) for x in over(*NM, top)], len(ram)))
if not r or ram: bad = 1; print("[memchk] FAIL: r5tbs / r5fw not a top-level reserved (no-map) range")
for x in over(*NM, top):
    for c in x[4]:
        if c[0] < NM[1] and c[1] >= NM[0]: bad = 1; print("[memchk] FAIL: %08x-%08x %s inside the no-map range" % (c[0], c[1], c[2]))
ramS = cover(*SH, top, "System RAM")
kids = [c for x in ramS for c in x[4] if c[0] < SH[1] and c[1] >= SH[0]]
print("[memchk] iomem r5shm %08x-%08x: in System RAM %s; children over it %s" % (SH[0], SH[1] - 1, len(ramS) == 1, ["%08x-%08x %s" % (c[0], c[1], c[2]) for c in kids]))
if len(ramS) != 1 or not any(c[2] == "reserved" and c[0] <= SH[0] and c[1] >= SH[1] - 1 for c in kids): bad = 1; print("[memchk] FAIL: r5shm not a reserved child of System RAM")
if any(c[2] != "reserved" for c in kids): bad = 1; print("[memchk] FAIL: something else claims r5shm")
sys.exit(bad)
PY
  # (3) the kernel log of this boot + CMA
  K=$(klog)
  for n in $NODES; do IFS=: read -r name base len kind <<< "$n"
    l=$(printf '%s\n' "$K" | /usr/bin/grep -m1 "OF: reserved mem: 0x0*$base\.\..*$name")
    if [ -n "$l" ]; then say "klog: ${l#*OF: }"; else say "WARN: no 'OF: reserved mem' line for $name in this boot's kernel log (DT + iomem are authoritative)"; fi
  done
  e=$(printf '%s\n' "$K" | /usr/bin/grep -iE 'reserved mem.*(fail|overlap|error)|r5(tbs|fw|shm)@.*(fail|overlap)' | head -3)
  [ -n "$e" ] && { say "klog: $e"; F="$F klog-error"; }
  c=$(printf '%s\n' "$K" | sed -n 's/.*created CMA memory pool at 0x\([0-9a-f]*\), size \([0-9]*\) MiB.*/\1 \2/p' | head -1)
  if [ -n "$c" ]; then set -- $c; cb=$((0x$1)); ce=$((cb + $2 * 1048576))
    say "klog: CMA pool 0x$1 + $2 MiB"
    [ $cb -lt $((0x3f000000)) ] && [ $ce -gt $((0x3ec80000)) ] && F="$F cma-overlap"
  else say "WARN: no CMA pool line in the kernel log"; fi
  ct=$(awk '/^CmaTotal:/ {print $2}' "$MEMINFO"); say "CmaTotal ${ct:-?} kB, CmaFree $(awk '/^CmaFree:/ {print $2}' "$MEMINFO") kB"
  [ "${ct:-0}" = $CMA_KB ] || F="$F cma-total:${ct:-none}"
  [ -n "$F" ] && fail "$F"
  ok "R5F_MEMCHK PASS: r5tbs 3ec80000+80000 + r5fw 3ed00000+40000 no-map (outside System RAM), r5shm 3ef00000+100000 reserved in System RAM; CMA untouched"
  ;;
memchk_pa)
  R=""; for r in "$SYSRP"/remoteproc*; do [ -e "$r" ] || continue; of=$(readlink -f "$r/device/of_node" 2>/dev/null)
    case "$of" in */remoteproc@ffe00000/r5f@0) R=${r##*/} ;; esac; done
  [ -n "$R" ] || fail "no remoteproc for r5f@0"
  T=$DBG/remoteproc/$R
  l=$(head -c 255 "$T/trace1" 2>/dev/null | head -1); say "status: $l"
  pa=$(echo "$l" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p')
  [ "$pa" = $SHM_PA ] || fail "the R5 says shm=${pa:-none}, not the fixed $SHM_PA (another R5 program?)"
  lg=$(head -c 4000 "$T/trace0" 2>/dev/null | tr -d '\0' | /usr/bin/grep -m1 'r5shm FIXED')
  say "log: $lg"
  case "$lg" in *"r5shm FIXED $SHM_PA + $SHM_LEN"*"zeroed"*) ;; *) fail "no 'r5shm FIXED $SHM_PA + $SHM_LEN ... zeroed' in the R5 log" ;; esac
  if [ -r "$T/carveout_memories" ]; then
    cm=$(cat "$T/carveout_memories"); say "carveouts: $(echo "$cm" | /usr/bin/grep -E 'Name|Dma' | tr -s ' \t' ' ' | tr '\n' ';' | cut -c1-300)"
    echo "$cm" | /usr/bin/grep -q 'r5shm' && fail "remoteproc still lists an r5shm carve-out (CMA)"
  else say "carveout_memories not readable (debugfs): skipped"; fi
  ok "the R5 uses the FIXED r5shm $SHM_PA (+$SHM_LEN), zeroed at its start; no CMA carve-out"
  ;;
*) fail "unknown step" ;;
esac
