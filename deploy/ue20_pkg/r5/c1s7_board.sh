#!/bin/bash
# c1s7_board.sh STEP - keeps the start tables of the uplink path. Runs ON THE BOARD as root, one step per call; ue20 calls it.
# The tables (4112 bytes) tell the fabric how the gNB grants uplink slots. With the tables of the last session the fabric can send right after the attach.
#   ptab_in    before the UE starts: /dev/shm/ue_fptab_k<K2>.bin if it has this run's key, else the copy on the SD card, else none
#   ptab_out   after the UE has ended and only if the tables were acknowledged in this session: names the file with the key and keeps it on the SD card
#   r5probe    a timing measurement with the program r5_probe (not in this package)
# Key (C1_PTKEY) = K2 + a checksum of the configuration's name. A file with another key or size, or a damaged one, is never used. A wrong one could only cost time:
# the fabric takes no table before its checksum is right. The SD card is written only here, with no UE running.
set -u
D=$(cd "$(dirname "$0")" && pwd); STEP=${1:?step}; exec < /dev/null
ok() { echo "STEP $STEP OK${1:+: $1}"; exit 0; }
fail() { echo "STEP $STEP FAIL: $*"; exit 1; }
K=${C1_PTKEY:-}; SZ=4112; SHM=${C1_TEST_SHM:-/dev/shm}; FL=${C1_TEST_FLASH:-/home/xilinx/ue_fptab}
kn() { echo "$K" | sed -nE 's/^K2=([2-7]) conf=[0-9a-f]{32}$/\1/p'; }
whole() { [ -f "$1" ] && [ "$(stat -c %s "$1")" = $SZ ] && [ "$(head -c 8 "$1")" = K32TAB01 ]; }
mine() { whole "$1" && [ -f "$1.key" ] && [ "$(cat "$1.key")" = "$K md5=$(md5sum < "$1" | cut -c1-32)" ]; }
put() { cp "$1" "$2.new_" && sync "$2.new_" && mv "$2.new_" "$2" && echo "$K md5=$(md5sum < "$2" | cut -c1-32)" > "$2.key.new_" && sync "$2.key.new_" && mv "$2.key.new_" "$2.key"; }
noue() { [ -n "${C1_TEST_SHM:-}" ] || [ -z "$(pidof nr-uesoftmodem)" ] || fail "a UE runs"; }
case "$STEP" in
r5probe)
  noue; [ -z "$(pidof r5s_agent r5s1_agent r5s2_agent)" ] || fail "an agent runs"
  pa=""; for r in /sys/class/remoteproc/remoteproc*; do case "$(readlink -f "$r/device/of_node" 2>/dev/null)" in */remoteproc@ffe00000/r5f@0)
    [ "$(cat "$r/state")" = running ] && [ "$(cat "$r/firmware")" = ue_r5_s2.elf ] && pa=$(head -c 255 "/sys/kernel/debug/remoteproc/${r##*/}/trace1" | head -1 | sed -n 's/.* shm=\([0-9a-f]*\).*/\1/p') ;; esac; done
  [ -n "$pa" ] && [ "$pa" != 00000000 ] || fail "no running ue_r5_s2"
  chmod +x "$D/r5_probe"
  R5S1_APPROVED_A1=yes nice -n 5 "$D/r5_probe" "$pa" 25 4 || fail "no finished probe"
  ok ;;
ptab_in)
  n=$(kn); [ -n "$n" ] || fail "no key"; noue; F=$SHM/ue_fptab_k$n.bin; P=$FL/ue_fptab_k$n.bin
  if mine "$F"; then echo "C1_PTAB ok in memory"; ok; fi
  if [ -e "$F" ]; then
    if [ "${C1_PTANY:-0}" = 1 ] && whole "$F"; then echo "C1_PTAB any: a whole file without this run's key is used on request (--ptab-any)"; ok; fi
    mv -f "$F" "$F.not_ours"; rm -f "$F.key"; echo "moved aside: $F (another configuration, no key, or damaged)"; fi
  if mine "$P"; then put "$P" "$F" && mine "$F" && { echo "C1_PTAB ok from flash"; ok; }; fail "copy from $P"; fi
  [ ! -e "$P" ] || echo "the copy on flash is not for this run's configuration (or damaged): not used"
  echo "C1_PTAB none"; ok ;;
ptab_out)
  n=$(kn); [ -n "$n" ] || fail "no key"; noue; F=$SHM/ue_fptab_k$n.bin; P=$FL/ue_fptab_k$n.bin
  whole "$F" || fail "no whole table file $F"
  mine "$F" || { echo "$K md5=$(md5sum < "$F" | cut -c1-32)" > "$F.key" && mine "$F" || fail "key of $F"; }
  if mine "$P" && cmp -s "$F" "$P"; then echo "C1_PTAB kept: the copy on flash is the same"; ok; fi
  mkdir -p "$FL" && put "$F" "$P" && mine "$P" && cmp -s "$F" "$P" || fail "copy to $P"
  echo "C1_PTAB kept: written to $P"; ok ;;
*) fail "unknown step" ;; esac
