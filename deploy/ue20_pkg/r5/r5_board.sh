#!/bin/bash
# r5_board.sh STEP FWNAME DTBO MODE - start and stop a program on the Cortex-R5 with Linux's remoteproc driver. Runs ON THE BOARD as root, one step per call.
#   STEP = pre | regs | apply | load | check | stop | remove | rollback | diag       (h1read, quiesce: only for the timer test image ue_r5_h1.elf, not in this package)
#   MODE = lockstep | split          ue20 uses lockstep
# It prints "STEP <name> OK" or "STEP <name> FAIL: why" as its last line; exit 0 / 1. pre, regs, check and diag only read.
# What it touches (nothing survives a reboot except the firmware file, which remove / rollback delete):
#   /sys/kernel/config/device-tree/overlays/r5up   (device-tree overlay: mkdir + write / rmdir)
#   /sys/class/remoteproc/remoteprocN/{firmware,state} of our own node only (/remoteproc@ffe00000/r5f@0)
#   /lib/firmware/$FWNAME
#   debugfs: mounted only if it is not mounted yet, and unmounted again by remove
set -u
D=$(cd "$(dirname "$0")" && pwd)
STEP=${1:?step}; FWNAME=${2:-ue_r5_h0.elf}; DTBO=${3:-r5fss_lockstep_h0.dtbo}; MODE=${4:-lockstep}
OVL_DIR=/sys/kernel/config/device-tree/overlays
OVL=$OVL_DIR/r5up
NODE=/proc/device-tree/remoteproc@ffe00000
DBG=/sys/kernel/debug
MARK=$D/.debugfs_mounted_by_r5up
DM0=$D/.dmesg_lines
SHM_LEN_H1=131072
exec < /dev/null
is_h1() {   # by name, or (rollback without --fw h1) by the running R5's own status line
  case "$FWNAME" in ue_r5_h1*) return 0 ;; esac
  local r; r=$(rp0 2>/dev/null); [ -n "$r" ] || return 1
  case "$(head -c 16 "$DBG/remoteproc/$r/trace1" 2>/dev/null)" in ue_r5_h1*) return 0 ;; esac; return 1
}

ok() { echo "STEP $STEP OK${1:+: $1}"; exit 0; }
fail() { echo "STEP $STEP FAIL: $*"; exit 1; }
say() { echo "[$STEP] $*"; }

# our remoteproc instance(s): the ones whose device is a child of /remoteproc@ffe00000 (never anybody else's)
our_rprocs() {
  local r of
  for r in /sys/class/remoteproc/remoteproc*; do
    [ -e "$r" ] || continue
    of=$(readlink -f "$r/device/of_node" 2>/dev/null)
    case "$of" in */remoteproc@ffe00000/r5f@*) echo "${r##*/}" ;; esac
  done
}
rp0() { # the R5_0 instance
  local r of
  for r in $(our_rprocs); do
    of=$(readlink -f "/sys/class/remoteproc/$r/device/of_node")
    case "$of" in */r5f@0) echo "$r"; return ;; esac
  done
}
dmesg_delta() { # kernel lines since pre (or the last 30), filtered to what this work can cause
  local n0=0
  [ -f "$DM0" ] && n0=$(cat "$DM0")
  [ "$(dmesg | wc -l)" -lt "$n0" ] && n0=0   # ring buffer wrapped: show the filtered tail instead
  dmesg | tail -n +"$((n0 + 1))" | grep -i -E "remoteproc|r5|rproc|overlay|OF:|zynqmp|tcm|rpu|firmware|error|warn|bug|oops|serror" | tail -40 | sed 's/^/  dmesg: /'
}
shm_pa() { # the carve-out address from the R5's status line (trace1), "" if none / not readable
  local R l; R=$(rp0); [ -n "$R" ] || return 0
  l=$(head -c 255 "$DBG/remoteproc/$R/trace1" 2>/dev/null | head -1)
  l=$(echo "$l" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p'); [ -n "$l" ] && [ "$l" != 00000000 ] && echo "$l"
}
h1() { # $1 mode (snap | stats | lat | quiesce), $2 secs: the reader on the shared page
  local pa; pa=$(shm_pa); [ -n "$pa" ] || { say "H1: no shared page address in the status line"; return 2; }
  [ -x "$D/r5_h1_read" ] || chmod +x "$D/r5_h1_read" 2>/dev/null
  taskset -c "${R5H1_CPU:-0}" nice -n 5 "$D/r5_h1_read" "$pa" "$1" ${2:+"$2"} | sed "s/^/[$STEP] /"
  return "${PIPESTATUS[0]}"
}
ring_overlap() { # read-only: the ring's hand-over file vs. our carve-out (both CMA, dynamic; an overlap = a STALE json)
  local pa=$1 j=${R5H1_RING_JSON:-/dev/shm/ue_ring.json}
  [ -f "$j" ] || { say "ring hand-over file $j absent (no radio daemon): nothing to compare"; return 0; }
  python3 -I - "$j" "$pa" "$SHM_LEN_H1" <<'PY'
import json, sys
j = json.load(open(sys.argv[1])); pa = int(sys.argv[2], 16); n = int(sys.argv[3])
nb, ns, sb, db = 1 << j["n_log2_b2s"], 1 << j["n_log2_s2b"], j["slot_b"], j["desc_b"]
size = dict(w_slots=nb * sb, w_desc=max(4096, nb * db), r_slots=ns * sb, r_desc=max(4096, ns * db))
bad = [k for k, v in j["phys"].items() if v < pa + n and pa < v + size.get(k, 0)]
print("[check] ring gen %s buffers: %s; r5shm %#x + %#x: %s" % (j.get("gen"), ", ".join("%s %#x+%#x" % (k, v, size.get(k, 0))
      for k, v in sorted(j["phys"].items())), pa, n, "OVERLAP with " + ",".join(bad) + " (stale hand-over file!)" if bad else "no overlap"))
sys.exit(1 if bad else 0)
PY
}
regs() { # $1 = expect: on | off | "" (just print). Soft check (WARN only): the kernel's own state is the hard check.
  [ "${R5UP_NO_REGS:-0}" = 1 ] && { say "regs skipped (R5UP_NO_REGS=1)"; return; }
  local out; out=$(python3 -I "$D/r5_shm_read.py" regs); echo "$out" | sed "s/^/[$STEP] /"
  local on; on=$(echo "$out" | sed -n 's/.*RPU\/TCM on: //p')
  case "${1:-}" in
  on) case "$on" in *R5_0*TCM0A*TCM0B*) say "power bits: R5_0 + TCM0A + TCM0B ON (as expected)" ;; *) say "WARN power bits (informational; lockstep also powers TCM1A / TCM1B) '$on' (expected R5_0, TCM0A, TCM0B on)" ;; esac ;;
  off) [ "$on" = none ] && say "power bits: RPU + TCM all OFF again (as before)" || say "WARN power bits '$on' still on after release" ;;
  esac
}
facts() {
  say "uptime $(cut -d' ' -f1 /proc/uptime) s, nproc $(nproc --all), boot_id $(cat /proc/sys/kernel/random/boot_id)"
  say "ue processes: $(ps -eo pid=,comm= | grep -E 'ue_radiod|nr-uesoftmodem|python3' | tr -s ' ' | tr '\n' ';')"
}

case "$STEP" in
pre) # read-only
  facts
  say "kernel $(uname -r)"
  [ -d "$OVL_DIR" ] || fail "no configfs overlay dir $OVL_DIR"
  say "existing overlays: $(ls "$OVL_DIR" | tr '\n' ' ')"
  [ -e "$OVL" ] && fail "$OVL already exists (left over?) -> run --rollback first"
  [ -d /sys/bus/platform/drivers/zynqmp_r5_remoteproc ] || fail "driver zynqmp_r5_remoteproc not registered"
  [ -n "$(ls /sys/class/remoteproc 2>/dev/null)" ] && fail "remoteproc instances already exist: $(ls /sys/class/remoteproc) (not ours, stop)"
  [ -e "$NODE" ] && fail "$NODE already in the live tree"
  FWP=$(tr -d '\0' < /proc/device-tree/__symbols__/zynqmp_firmware 2>/dev/null) || fail "no __symbols__/zynqmp_firmware label"
  PDC=$(od -An -tx1 "/proc/device-tree$FWP/#power-domain-cells" 2>/dev/null | tr -d ' \n')
  say "zynqmp_firmware = $FWP, #power-domain-cells = $PDC"
  [ "$PDC" = 00000001 ] || fail "#power-domain-cells is not 1"
  RAC=$(od -An -tx1 "/proc/device-tree/#address-cells" | tr -d ' \n'); [ "$RAC" = 00000002 ] || fail "root #address-cells $RAC != 2"
  [ -f "$D/$FWNAME" ] && [ -f "$D/$DTBO" ] && [ -f "$D/r5_shm_read.py" ] || fail "bundle incomplete in $D"
  if is_h1; then [ -f "$D/r5_h1_read" ] || fail "H1: r5_h1_read missing in $D"; say "H1 reader md5 $(md5sum < "$D/r5_h1_read" | cut -c1-32)"; fi
  [ -f /dev/shm/ue_ring.json ] && say "DMA ring hand-over file present (the radio daemon runs): ring CMA buffers allocated; the r5shm carve-out will get another CMA block (both dynamic)"
  say "bundle md5: $(cd "$D" && md5sum "$FWNAME" "$DTBO" r5_shm_read.py | tr -s ' ' | tr '\n' ';')"
  say "CmaFree $(awk '/CmaFree/{print $2, $3}' /proc/meminfo) (the r5shm carve-out comes from CMA)"
  mountpoint -q "$DBG" && say "debugfs mounted" || say "debugfs NOT mounted (apply mounts it, remove unmounts it)"
  [ -e "/lib/firmware/$FWNAME" ] && say "NOTE /lib/firmware/$FWNAME exists already (will be overwritten, removed at the end)"
  dmesg | wc -l > "$DM0"; say "dmesg mark $(cat "$DM0") lines"
  regs
  ok "board ready for the R5 overlay ($MODE)"
  ;;
regs) regs; ok ;;
apply)
  [ -e "$OVL" ] && fail "$OVL exists"
  if ! mountpoint -q "$DBG"; then mount -t debugfs none "$DBG" && touch "$MARK" && say "debugfs mounted"; fi
  mkdir "$OVL" || fail "mkdir $OVL"
  say "writing $DTBO ($(stat -c %s "$D/$DTBO") B) to $OVL/dtbo"
  # linux-xlnx drivers/of/configfs.c: the blob is applied when the file is CLOSED and an apply error is NOT returned to
  # the writer -> judge by `status` below. Likewise rmdir always succeeds even if of_overlay_remove refused -> remove
  # checks the node and the remoteproc instance explicitly.
  cat "$D/$DTBO" > "$OVL/dtbo" || { say "dtbo write failed"; dmesg_delta; rmdir "$OVL"; fail "overlay not applied (removed again)"; }
  st=$(cat "$OVL/status" 2>/dev/null); say "overlay status: $st"
  [ "$st" = applied ] || { dmesg_delta; rmdir "$OVL"; fail "overlay status '$st' (removed again)"; }
  for i in $(seq 1 50); do [ -n "$(rp0)" ] && break; sleep 0.1; done
  R=$(rp0)
  dmesg_delta
  [ -n "$R" ] || fail "overlay applied but no remoteproc for r5f@0 after 5 s (leave it to rollback)"
  for r in $(our_rprocs); do say "$r: name $(cat /sys/class/remoteproc/$r/name) state $(cat /sys/class/remoteproc/$r/state) dev $(readlink -f /sys/class/remoteproc/$r/device | sed 's,.*/,,')"; done
  [ "$(cat /sys/class/remoteproc/$R/state)" = offline ] || fail "$R state is not offline"
  regs
  ok "overlay applied, $R offline"
  ;;
load)
  case "$FWNAME" in ue_r5_h0.elf|ue_r5_h0t.elf|ue_r5_h1.elf|ue_r5_h1ns.elf|ue_r5_s0.elf|ue_r5_s1.elf) ;;
    ue_r5_s2.elf) [ "${R5S1_APPROVED_A2:-}" = yes ] || fail "refused: ue_r5_s2.elf writes ue_ringr.prod_r : needs R5S1_APPROVED_A2=yes" ;;
    *) fail "refused: $FWNAME is not a board image (allowed: ue_r5_h0 / h0t / h1 / h1ns / s0 / s1 / s2 .elf; *_qemu*, *_sim*, tcmprobe are for tests on a PC)" ;; esac
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  S=/sys/class/remoteproc/$R
  [ "$(cat $S/state)" = offline ] || fail "$R state $(cat $S/state), expected offline"
  install -m 0644 "$D/$FWNAME" "/lib/firmware/$FWNAME" || fail "install firmware"
  echo "$FWNAME" > "$S/firmware" || fail "set firmware name"
  say "starting $R with $FWNAME"
  if ! echo start > "$S/state" 2> "$D/.start_err"; then
    say "start refused: $(cat "$D/.start_err")"; dmesg_delta; fail "remoteproc start failed (EEMI refused? see dmesg)"
  fi
  sleep 1
  st=$(cat $S/state); say "$R state: $st"
  dmesg_delta
  [ "$st" = running ] || fail "$R not running"
  ok "$R running $FWNAME"
  ;;
check) # read-only: is the R5 really running and writing the shared page?
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  [ "$(cat /sys/class/remoteproc/$R/state)" = running ] || fail "$R not running"
  T=$DBG/remoteproc/$R
  [ -r "$T/trace1" ] || fail "no $T/trace1 (debugfs / resource table?)"
  l1=$(head -c 255 "$T/trace1" | head -1); sleep 1; l2=$(head -c 255 "$T/trace1" | head -1)
  say "status t0: $l1"; say "status t1: $l2"
  c1=$(echo "$l1" | sed -n 's/.* cnt=\([0-9]*\).*/\1/p'); c2=$(echo "$l2" | sed -n 's/.* cnt=\([0-9]*\).*/\1/p')
  shm=$(echo "$l2" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p')
  say "log (trace0):"; head -c 2000 "$T/trace0" | tr -d '\0' | sed 's/^/    /'
  [ -r "$T/carveout_memories" ] && { say "carveouts:"; sed 's/^/    /' "$T/carveout_memories"; }
  case "$l2" in *FAULT*) fail "R5 reports a FAULT: $l2" ;; esac
  [ -n "$c1" ] && [ -n "$c2" ] && [ "$((10#$c2))" -gt "$((10#$c1))" ] || fail "counter not moving ($c1 -> $c2)"
  if [ -n "$shm" ] && [ "$shm" != 00000000 ] && is_h1; then
    h1 snap; rc=$?
    ring_overlap "$shm" || fail "r5shm $shm overlaps the ring's hand-over addresses (stale /dev/shm/ue_ring.json): stop the UE / plugin from using it"
    [ $rc = 0 ] || fail "H1 reader could not read the shared page (rc $rc)"
    case "$l2" in *NOARM*) fail "H1 not armed (no usable shared page: see the log)" ;; esac
  elif [ -n "$shm" ] && [ "$shm" != 00000000 ]; then
    python3 -I "$D/r5_shm_read.py" shm "$shm" | sed "s/^/[$STEP] /"
  else
    say "R5 reports no shared page (BTCM only) - trace counter shows that it runs"
  fi
  regs on
  ok "R5 running: counter $c1 -> $c2 in 1 s, shm ${shm:-none}"
  ;;
stop)
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  st=$(cat /sys/class/remoteproc/$R/state)
  if [ "$st" = running ] && is_h1; then
    h1 quiesce | tail -3 | sed 's/^/  /'
    q=$(h1 snap 2>/dev/null | /usr/bin/grep -c 'ack QUIESCED\|ack STORM'); [ "${q:-0}" -ge 1 ] && say "H1 quiesced (ID 123 off) before stop" || say "WARN H1 did not ack the quiesce: stopping anyway (the next image's gic_init clears the RPU GIC)"
  fi
  if [ "$st" = running ]; then echo stop > /sys/class/remoteproc/$R/state || fail "stop refused"; fi
  sleep 0.5; st=$(cat /sys/class/remoteproc/$R/state); say "$R state: $st"
  dmesg_delta
  regs off
  [ "$st" = offline ] || fail "$R state $st after stop"
  ok "$R offline (R5 + TCM released to the PMU firmware)"
  ;;
remove)
  [ -e "$OVL" ] || say "no $OVL (nothing to remove)"
  [ -n "$(rp0)" ] && [ "$(cat /sys/class/remoteproc/$(rp0)/state)" = running ] && fail "still running: stop first"
  if [ -e "$OVL" ]; then rmdir "$OVL" || fail "rmdir $OVL refused (overlay not topmost? see dmesg)"; fi
  for i in $(seq 1 50); do [ -z "$(our_rprocs)" ] && break; sleep 0.1; done
  rm -f "/lib/firmware/$FWNAME"
  [ -f "$MARK" ] && { umount "$DBG" && rm -f "$MARK" && say "debugfs unmounted (was not mounted before)"; }
  dmesg_delta
  regs off
  [ -z "$(our_rprocs)" ] || fail "remoteproc still present: $(our_rprocs)"
  [ -e "$NODE" ] && fail "$NODE still in the live tree"
  facts
  ok "overlay removed, no remoteproc, node gone, firmware file deleted"
  ;;
rollback) # best effort, idempotent: stop -> rmdir -> delete; each only if needed
  for r in $(our_rprocs); do
    st=$(cat /sys/class/remoteproc/$r/state); say "$r state $st"
    if [ "$st" = running ] && is_h1; then h1 quiesce | tail -2 | sed 's/^/  /'; fi
    [ "$st" = running ] && { echo stop > /sys/class/remoteproc/$r/state && say "$r stopped" || say "$r stop FAILED"; }
  done
  [ -e "$OVL" ] && { rmdir "$OVL" && say "overlay removed" || say "rmdir $OVL FAILED"; }
  rm -f "/lib/firmware/ue_r5_h0.elf" "/lib/firmware/ue_r5_h0t.elf" "/lib/firmware/ue_r5_h1.elf" "/lib/firmware/ue_r5_h1ns.elf"
  [ -f "$MARK" ] && { umount "$DBG" && rm -f "$MARK"; }
  dmesg_delta
  regs
  facts
  [ -z "$(our_rprocs)" ] && [ ! -e "$OVL" ] && [ ! -e "$NODE" ] || fail "rollback incomplete: rprocs '$(our_rprocs)' ovl $([ -e "$OVL" ] && echo present) node $([ -e "$NODE" ] && echo present)"
  ok "rolled back (no overlay, no remoteproc, no firmware file)"
  ;;
h1read)
  is_h1 || fail "h1read needs the H1 firmware (ue_r5_h1*.elf)"
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  [ "$(cat /sys/class/remoteproc/$R/state)" = running ] || fail "$R not running"
  say "status: $(head -c 255 "$DBG/remoteproc/$R/trace1" | head -1)"
  h1 "${R5H1_MODE:-stats}" "${R5H1_SECS:-10}"; rc=$?
  say "R5 log tail:"; head -c 4096 "$DBG/remoteproc/$R/trace0" | tr -d '\0' | tail -5 | sed 's/^/    /'
  [ $rc = 0 ] || fail "reader rc $rc"
  ok "H1 read ${R5H1_MODE:-stats} ${R5H1_SECS:-10}"
  ;;
quiesce) # the one write: ctl_req = STOP -> the R5 disables ID 123 and acks; the R5 keeps running (heartbeat)
  is_h1 || fail "quiesce needs the H1 firmware (ue_r5_h1*.elf)"
  R=$(rp0); [ -n "$R" ] || fail "no remoteproc for r5f@0"
  [ "$(cat /sys/class/remoteproc/$R/state)" = running ] || fail "$R not running"
  out=$(h1 quiesce); echo "$out"
  case "$out" in *"H1_VERDICT QUIESCED"*|*"H1_VERDICT STORM"*) ok "ID 123 disabled on the RPU GIC" ;; *) fail "no quiesce ack" ;; esac
  ;;
diag) # read-only, for a suspected hang: never writes anything. Only /proc + dmesg by default: if a configfs / sysfs write
      # is stuck in the kernel, reading configfs or the remoteproc sysfs could block on the same lock. DEEP=1 adds them,
      # each in a background reader that is abandoned (not waited for) after 2 s.
  facts
  say "D-state tasks (pid stat wchan comm):"; ps -eo pid=,stat=,wchan:32=,comm= | awk '$2 ~ /D/' | sed 's/^/    /'
  for p in $(ps -eo pid=,stat= | awk '$2 ~ /D/ {print $1}'); do say "stack of $p:"; head -20 /proc/$p/stack 2>/dev/null | sed 's/^/    /'; done
  say "dmesg tail:"; dmesg | tail -40 | sed 's/^/    /'
  if [ "${DEEP:-0}" = 1 ]; then
    peek() { ( "$@" > "$D/.peek" 2>&1 ) & local pid=$!; sleep 2; if kill -0 $pid 2>/dev/null; then say "BLOCKED: $*"; else sed 's/^/    /' "$D/.peek"; fi; }
    say "configfs overlays:"; peek ls "$OVL_DIR"
    say "r5up status:"; peek cat "$OVL/status"
    say "remoteproc:"; peek sh -c 'for r in /sys/class/remoteproc/*; do echo "$r $(cat $r/state)"; done'
  fi
  ok
  ;;
*) fail "unknown step" ;;
esac
