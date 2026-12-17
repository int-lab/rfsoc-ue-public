#!/bin/bash
# ue_radiod_wrapper.sh - runs the radio daemon ue_radiod.py in the foreground and cleans up after it. ue20 starts it; by hand:
#   sudo ./ue_radiod_wrapper.sh --rf=off [-- ue_radiod.py options]     no external power amplifier / front end under control of the board (the normal case)
#   sudo ./ue_radiod_wrapper.sh --rf=fe  [-- ue_radiod.py options]     a front end is switched by the board on purpose: adds --fe (TX gate on PmodA pin 1)
#   sudo ./ue_radiod_wrapper.sh --rf=env [-- ...]                      from the environment: UE_RF_CONFIRM=off|fe and UE_RF_CONFIRM_DATE=<today, UTC, YYYY-MM-DD>
# The RF choice must be given every time; without it the wrapper refuses before it touches anything.
# Connectors: 10 MHz -> J14 (CLK IN), 1PPS (optional) -> J7, NOTHING on J13 (SYNC IN). DAC outputs always into an antenna, a load or an attenuator that fits.
# AGENT_UNIT (environment, empty by default): the systemd unit of another radio application on this board; it is then stopped first and always started again at the end.
# For tests: SYSTEMCTL, UE_RADIOD_CMD, AGENT_LOG, UE_WRAPPER_NO_ROOT=1, AGENT_WAIT_S.
set -u
H=$(cd "$(dirname "$0")" && pwd)
SYSTEMCTL=${SYSTEMCTL:-systemctl}
AGENT=${AGENT_UNIT:-}
AGENT_LOG=${AGENT_LOG:-/dev/null}
AGENT_WAIT_S=${AGENT_WAIT_S:-600}
AGENT_PRESENT=1
if [ "${UE_NO_AGENT:-0}" = 1 ]; then AGENT_PRESENT=0
elif [ "$SYSTEMCTL" = systemctl ] && ! systemctl cat "$AGENT" >/dev/null 2>&1; then AGENT_PRESENT=0; fi
LOGDIR=${UE_LOGDIR:-$H/logs}
mkdir -p "$LOGDIR"
WLOG=$LOGDIR/wrapper_$(date -u +%Y%m%d_%H%M%S).log
say() { echo "$(date -u +%FT%TZ) wrapper: $*" | tee -a "$WLOG" >&2; }

RF=""; DARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --rf=*) RF=${1#--rf=}; shift ;;
    --) shift; DARGS=("$@"); break ;;
    *) say "unknown option $1 (daemon options go after --)"; exit 2 ;;
  esac
done

# ---------------- more ----
if [ "$RF" = env ]; then
  today=$(date -u +%F)
  if [ "${UE_RF_CONFIRM_DATE:-}" != "$today" ]; then
    say "REFUSED: UE_RF_CONFIRM_DATE='${UE_RF_CONFIRM_DATE:-}' is not today ($today UTC): confirm the RF wiring again"
    exit 2
  fi
  RF=${UE_RF_CONFIRM:-}
fi
case "$RF" in
  off) say "RF confirmed: no front end switched by the board; the PmodA control pins stay low" ;;
  fe)  say "RF confirmed: front end IN USE on purpose: TX gate -> PmodA pin 1 (--fe)"; DARGS=(--fe "${DARGS[@]}") ;;
  *)   say "REFUSED: RF wiring not confirmed. The TX and RX connectors must see an antenna, a load or an attenuator that fits.
       Give --rf=off (no front end switched by the board) or --rf=fe (a front end is switched by the board on purpose).
       10 MHz reference -> J14, 1PPS -> J7, nothing on J13 (SYNC IN), ever."
       exit 2 ;;
esac
for a in "${DARGS[@]}"; do
  if [ "$a" = "--fe" ] && [ "$RF" != fe ]; then say "REFUSED: --fe in the daemon options without --rf=fe"; exit 2; fi
done
if [ "${UE_WRAPPER_NO_ROOT:-0}" != 1 ] && [ "$(id -u)" != 0 ]; then say "REFUSED: run as root (sudo)"; exit 2; fi

# ---------------- agent stop + ALWAYS restart ----------------
DPID=""; CLEANED=0
agent_restart() {
  [ "$CLEANED" = 1 ] && return
  CLEANED=1
  trap '' INT TERM HUP
  if [ -n "$DPID" ] && kill -0 "$DPID" 2>/dev/null; then
    say "stopping ue_radiod (pid $DPID)"
    kill -TERM "$DPID" 2>/dev/null
    for _ in $(seq 1 150); do kill -0 "$DPID" 2>/dev/null || break; sleep 0.1; done
    kill -0 "$DPID" 2>/dev/null && { say "ue_radiod did not stop in 15 s: KILL (fabric left as is; TX enable was last written by the daemon)"; kill -KILL "$DPID"; }
    wait "$DPID" 2>/dev/null
  fi
  if [ "$AGENT_PRESENT" = 0 ]; then say "no other radio service to restart"; return; fi
  l0=$(wc -l < "$AGENT_LOG" 2>/dev/null || echo 0)
  if [ -n "${INVOCATION_ID:-}" ]; then
    $SYSTEMCTL start --no-block "$AGENT"; rcs=$?       # inside a systemd stop: never wait for a job (deadlock)
  else
    $SYSTEMCTL start "$AGENT"; rcs=$?
  fi
  say "systemctl start $AGENT -> rc $rcs, now $($SYSTEMCTL is-active "$AGENT" 2>&1)"
  # a NEW "agent start" line after our action, then a sync check result written after it
  s=""; r=""; end=$(( $(date +%s) + AGENT_WAIT_S ))
  while [ "$(date +%s)" -lt "$end" ]; do
    s=$(awk -v n="$l0" 'NR>n && /agent start/ {print NR; exit}' "$AGENT_LOG" 2>/dev/null)
    [ -n "$s" ] && break; sleep 2
  done
  if [ -n "$s" ]; then
    while [ "$(date +%s)" -lt "$end" ]; do
      r=$(awk -v n="$s" 'NR>n && /sync check:/' "$AGENT_LOG" 2>/dev/null | tail -1)
      [ -n "$r" ] && break; sleep 5
    done
  fi
  say "agent: new start line ${s:-NONE}; sync check after it: ${r:-NONE within ${AGENT_WAIT_S} s}"
  echo "$r" | grep -q LOCKED && say "OK: $AGENT restarted, sync check LOCKED" \
    || say "WARNING: no 'sync check: LOCKED' after the restart - look at $AGENT_LOG (10 MHz reference, clock chip) before it runs again"
}
on_signal() { say "signal $1: shutting down"; exit 130; }
trap agent_restart EXIT
trap 'on_signal INT' INT
trap 'on_signal TERM' TERM
trap 'on_signal HUP' HUP

if [ "$AGENT_PRESENT" = 0 ]; then
  say "no other radio service to stop"
else
before=$($SYSTEMCTL is-active "$AGENT" 2>&1)
say "$AGENT was: $before; stopping it"
$SYSTEMCTL stop "$AGENT"
st=$($SYSTEMCTL is-active "$AGENT" 2>&1)
if [ "$st" = active ] || [ "$st" = activating ] || [ "$st" = deactivating ]; then
  say "REFUSED: $AGENT still $st after stop"; exit 3
fi
say "$AGENT is $st"
fi

if [ -n "${UE_RADIOD_CMD:-}" ]; then
  read -r -a CMD <<< "$UE_RADIOD_CMD"
else
  CMD=(python3 "$H/ue_radiod.py" --log "$LOGDIR/ue_radiod_$(date -u +%Y%m%d_%H%M%S).log")
fi
say "running: ${CMD[*]} ${DARGS[*]}"
"${CMD[@]}" "${DARGS[@]}" &
DPID=$!
wait "$DPID"; rc=$?
say "ue_radiod exited with rc $rc"
exit "$rc"
