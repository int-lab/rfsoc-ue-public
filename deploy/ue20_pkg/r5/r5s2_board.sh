#!/bin/bash
# r5s2_board.sh STEP - the steps that let the R5 send the downlink jobs to the fabric. Runs ON THE BOARD as root, one step per call; ue20 calls it.
#   arm_a2     puts the daemon's ring module with R5 support (ring_v20.py of this folder) into ~/ue_20a and writes the flag file /dev/shm/ue_ring_r5.json;
#              in force from the next start of the radio daemon on. Needs R5S1_APPROVED_A1=yes and R5S1_APPROVED_A2=yes
#   disarm     takes both back (may be called at any time)
#   s2_files   after the R5 runs: tells the daemon and the UE program where the R5's shared page is
#   detach     asks the UE program to leave the page
#   quiesce    asks the R5 to stop using the fabric (<= 100 ms); only then may the R5 or the daemon be stopped
#   s2snap     read-only: the state of the page
#   uemark / uehealth   a mark in the UE's log / did the UE keep the cell since then?
#   s2stale    removes what a broken start left, if no UE runs;   s2pre   read-only check of the files
# Prints "STEP <name> OK" or "STEP <name> FAIL: why" last; exit 0 / 1.
set -u
D=$(cd "$(dirname "$0")" && pwd)
STEP=${1:?step}
FLAG=/dev/shm/ue_ring_r5.json; GF=/dev/shm/ue_r5s2.json; PF=/dev/shm/ue_r5s2_pa.json
U20=/home/xilinx/ue_20a
DBG=/sys/kernel/debug
exec < /dev/null
ok() { echo "STEP $STEP OK${1:+: $1}"; exit 0; }
fail() { echo "STEP $STEP FAIL: $*"; exit 1; }
say() { echo "[$STEP] $*"; }
rp0() { local r of; for r in /sys/class/remoteproc/remoteproc*; do [ -e "$r" ] || continue; of=$(readlink -f "$r/device/of_node" 2>/dev/null)
        case "$of" in */remoteproc@ffe00000/r5f@0) echo "${r##*/}"; return ;; esac; done; }
shm_pa() { local R l; R=$(rp0); [ -n "$R" ] || return 0; l=$(head -c 255 "$DBG/remoteproc/$R/trace1" 2>/dev/null | head -1)
           l=$(echo "$l" | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p'); [ -n "$l" ] && [ "$l" != 00000000 ] && echo "$l"; }
s2_running() { local R; R=$(rp0); [ -n "$R" ] && [ "$(cat /sys/class/remoteproc/$R/state 2>/dev/null)" = running ] \
               && [ "$(cat /sys/class/remoteproc/$R/firmware 2>/dev/null)" = ue_r5_s2.elf ]; }
case "$STEP" in
s2pre)
  for f in ring_v20.py r5s2_page.py r5s_board.sh r5_board.sh ue_r5_s2.elf r5s2_agent; do [ -f "$D/$f" ] || fail "bundle: $f missing"; done
  /usr/bin/grep -q 'R5S1_APPROVED_A2=yes' "$D/ring_v20.py" || fail "bundle ring_v20.py is not the module with R5 support"
  python3 -I -c "import ast;ast.parse(open('$D/ring_v20.py').read())" || fail "bundle ring_v20.py does not parse"
  s2_running && fail "ue_r5_s2 already runs (rollback first)"
  for f in $GF $PF; do [ -e "$f" ] && say "left over: $f (removed)" && rm -f "$f"; done
  say "bundle md5: $(cd "$D" && md5sum ring_v20.py ue_r5_s2.elf r5s2_agent r5s2_page.py | tr -s ' ' | tr '\n' ';')"
  ok "files complete, the R5 does not run"
  ;;
arm_a2)
  [ "${R5S1_APPROVED_A1:-}" = yes ] && [ "${R5S1_APPROVED_A2:-}" = yes ] || fail "REFUSED: needs R5S1_APPROVED_A1=yes AND R5S1_APPROVED_A2=yes"
  /usr/bin/grep -q 'R5S1_APPROVED_A2=yes' "$D/ring_v20.py" || fail "bundle ring_v20.py is not the module with R5 support"
  [ -f $U20/ring_v20.py ] || fail "$U20/ring_v20.py missing"
  if ! [ -f $U20/ring_v20.py.before_r5s1 ]; then
    /usr/bin/grep -q 'R5S1_APPROVED_A1' $U20/ring_v20.py && fail "$U20/ring_v20.py already has R5 support but its original is not there: restore by hand"
    cp -p $U20/ring_v20.py $U20/ring_v20.py.before_r5s1 || fail "backup"
  fi
  install -m 0644 -o "$(stat -c %U $U20/ring_v20.py)" -g "$(stat -c %G $U20/ring_v20.py)" "$D/ring_v20.py" $U20/ring_v20.py || fail "install ring_v20.py"
  printf '{"approval": "R5S1_APPROVED_A1=yes", "approval_a2": "R5S1_APPROVED_A2=yes", "n_log2_r": %d, "cls_r": %d, "n_log2_s": %d, "by": "r5s2_stage.sh", "t": "%s"}\n' \
    "${R5S_NLOG2:-8}" $(( (1 << 0x15) | (1 << 0x1A) )) "${R5S_NLOG2_S:-4}" "$(date -Is)" > "$FLAG.tmp" && mv "$FLAG.tmp" "$FLAG" || fail "flag file"
  say "flag: $(cat $FLAG)"
  say "~/ue_20a/ring_v20.py md5 $(md5sum < $U20/ring_v20.py | cut -c1-32)"
  ok "armed: both R5 rings come on at the next start of the radio daemon"
  ;;
disarm)
  rm -f "$FLAG" "$GF" "$PF"
  if [ -f $U20/ring_v20.py.before_r5s1 ]; then
    cp -p $U20/ring_v20.py.before_r5s1 $U20/ring_v20.py && rm -f $U20/ring_v20.py.before_r5s1 || fail "restore ring_v20.py"
  fi
  /usr/bin/grep -q 'R5S1_APPROVED_A1' $U20/ring_v20.py && fail "$U20/ring_v20.py still has R5 support"
  ok "disarmed: no flag file, the original ring_v20.py back (a running daemon keeps its rings until it exits)"
  ;;
s2_files)
  s2_running || fail "no ue_r5_s2 running"
  pa=$(shm_pa); [ -n "$pa" ] || fail "no carve-out address in the status line"
  python3 -I "$D/r5s2_page.py" "$pa" snap || fail "no R5 page at $pa"
  printf '{"pa": %d, "by": "r5s2_stage.sh", "t": "%s"}\n' "$((0x$pa))" "$(date -Is)" > "$PF.tmp" && mv "$PF.tmp" "$PF" || fail "pa file"
  printf '{"approval": "R5S1_APPROVED_A2=yes", "pa": %d, "detach": 0, "by": "r5s2_stage.sh", "t": "%s"}\n' "$((0x$pa))" "$(date -Is)" > "$GF.tmp" \
    && mv "$GF.tmp" "$GF" || fail "glue file"
  ok "pa file (daemon quiesce) + glue file (UE_FAB_R5S2 attach) written for PA 0x$pa"
  ;;
detach)
  if [ -f "$GF" ]; then sed 's/"detach": 0/"detach": 1/' "$GF" > "$GF.tmp" && mv "$GF.tmp" "$GF"; fi
  pa=$(shm_pa)
  if [ -n "$pa" ] && s2_running; then
    python3 -I "$D/r5s2_page.py" "$pa" glue_wait "${R5S_WAIT:-3}" || fail "the glue did not leave the page"
  else say "no ue_r5_s2 running: nothing to wait for"; fi
  ok "glue detached (or gone)"
  ;;
quiesce)
  pa=$(shm_pa)
  if [ -n "$pa" ] && s2_running; then
    python3 -I "$D/r5s2_page.py" "$pa" quiesce; r=$?
    [ $r = 3 ] && { echo "STEP $STEP FAIL: GLUE_ATTACHED: the R5 is quiesced but the UE glue did not leave its page: do not stop it while the UE runs"; exit 1; }
    [ $r = 0 ] || fail "no quiesce ack"
  else say "no ue_r5_s2 running"; fi
  ok "the R5 accesses no PL register any more (or does not run); stopping it is safe"
  ;;
s2stale)
  if [ -n "$(pidof nr-uesoftmodem)" ] || [ -n "$(pidof r5s_agent r5s1_agent r5s2_agent)" ]; then ok "a UE / agent runs: nothing touched"; fi
  st=""
  [ -f "$FLAG" ] && st="$st flag"
  [ -f $U20/ring_v20.py ] && /usr/bin/grep -q 'R5S1_APPROVED_A' $U20/ring_v20.py && st="$st module"
  [ -f "$GF" ] && st="$st gluefile"; [ -f "$PF" ] && st="$st pafile"
  [ -z "$st" ] && ok "nothing left over"
  say "left over from an earlier stage:$st -> disarm"
  rm -f "$FLAG" "$GF" "$PF"
  if [ -f $U20/ring_v20.py.before_r5s1 ]; then cp -p $U20/ring_v20.py.before_r5s1 $U20/ring_v20.py && rm -f $U20/ring_v20.py.before_r5s1 || fail "restore ring_v20.py"; fi
  /usr/bin/grep -q 'R5S1_APPROVED_A' $U20/ring_v20.py && fail "$U20/ring_v20.py still has R5 support (its original is not there): restore by hand"
  ok "cleaned:$st"
  ;;
uemark)   # the UE log's size before the R5 is loaded (uehealth scans from here)
  UL=${R5S2_UE_LOG:-/dev/shm/v10/run/ue.log}
  [ -f "$UL" ] || fail "no UE log $UL"
  stat -c %s "$UL" > "$D/.ue_mark" && ok "UE log mark $(cat "$D/.ue_mark") B"
  ;;
uehealth|uehealth0)   # did the UE keep the cell through the R5 load?
  # uehealth0 = the whole UE log from its start (the R5 is loaded BEFORE the UE now): no RLF / IDLE since the UE started
  UL=${R5S2_UE_LOG:-/dev/shm/v10/run/ue.log}
  m=$(cat "$D/.ue_mark" 2>/dev/null || echo 0); [ "$STEP" = uehealth0 ] && m=0
  sleep "${R5S2_UEH_WAIT:-8}"
  [ -f "$UL" ] || fail "no UE log $UL"
  T=$(tail -c +$((m + 1)) "$UL")
  pb=$(printf '%s\n' "$T" | /usr/bin/grep -c 'Error decoding PBCH'); rl=$(printf '%s\n' "$T" | /usr/bin/grep -cE 'T310 expired|T311 expired|RRC moved into IDLE')
  tun=0; ip -4 addr show oaitun_ue1 2>/dev/null | /usr/bin/grep -q inet && tun=1
  [ -n "${R5S2_UEH_DESK_TUN:-}" ] && tun=$R5S2_UEH_DESK_TUN
  W=$([ "$STEP" = uehealth0 ] && echo "since the UE start" || echo "since the R5 load")
  echo "UEHEALTH pbch_err=$pb rlf=$rl tun=$tun (UE log $W, +${R5S2_UEH_WAIT:-8} s)"
  [ "$rl" = 0 ] && [ $tun = 1 ] || fail "UE_LOST_CELL: the UE lost the cell $W (PBCH errors $pb, RLF / idle lines $rl, tunnel $tun)"
  ok "the UE kept the cell $W (PBCH errors $pb)"
  ;;
s2snap)
  pa=$(shm_pa); [ -n "$pa" ] && s2_running || fail "no ue_r5_s2 running"
  python3 -I "$D/r5s2_page.py" "$pa" snap; ok
  ;;
*) fail "unknown step" ;;
esac
