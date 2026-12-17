#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# install.sh STEP - install the RFSoC UE on an RFSoC 4x2 with the PYNQ v4.0.0 image. Run it ON THE BOARD with sudo, from the unpacked package.
#   check     read-only: is this the right board and image, is everything complete, what is installed already?
#   all       (or install) check, boot, radio, ue20 - then reboot once
#   boot      the boot entry "r5f": /boot/system-r5f.dtb (made from this board's own /boot/system.dtb) and a new default label in /boot/extlinux/extlinux.conf
#   radio     the folder /home/xilinx/ue_20a: bitstream and radio daemon
#   ue20      /opt/ue20, the command ue20 and its systemd unit (switched off)
#   undo      take everything back: boot entry, folders, command. The settings file with the SIM's key stays unless you add --settings
# Nothing else on the board is changed: no packages, no kernel, no system settings.
# If the board does not start any more after "boot": put the SD card into a PC and write "default pynq" into the first line of extlinux/extlinux.conf on its small partition.
set -u
D=$(cd "$(dirname "$0")" && pwd); T=${UE_ROOT:-}; BOOT=$T/boot; EXT=$BOOT/extlinux/extlinux.conf; U=$T/home/xilinx/ue_20a; PK=$D/ue20_pkg    # UE_ROOT: only for tests on a PC
say() { echo "install: $*"; }
die() { echo "install: FAILED: $*"; exit 1; }
need_root() { [ -n "$T" ] || [ "$(id -u)" = 0 ] || die "run it with sudo"; }
idle() { [ -n "$T" ] || { [ -z "$(pidof nr-uesoftmodem)" ] && ! ps -eo args= | grep -q '[u]e_radiod.py'; } || die "the UE or its radio daemon runs: sudo ue20 stop first"; }
put() { cp "$1" "$2.new" && sync "$2.new" && mv "$2.new" "$2" && sync -f "$(dirname "$2")"; }      # complete on the card before it gets its name

complete() { # are all files of the package here and unchanged?
  local f; for f in radio/ue_20bc.bit radio/ue_20bc.hwh ue20_pkg/ue/oaib_arm/nr-uesoftmodem ue20_pkg/r5/ue_r5_s2.elf ue20_pkg/MANIFEST.md5; do
    [ -s "$D/$f" ] || { echo "  missing: $f (the git repository has no binaries: use the release file rfsoc-ue-2.0-deploy.zip)"; return 1; }; done
  (cd "$D" && [ ! -f SHA256SUMS ] || sha256sum -c --quiet SHA256SUMS) && (cd "$PK" && md5sum -c --quiet MANIFEST.md5) && (cd "$D/radio" && sha256sum -c --quiet "$PK/run/ue_20a.sha256"); }

check() { local bad=0 x; ok() { echo "  ok    $*"; }; no() { echo "  NO    $*"; bad=1; }; note() { echo "  note  $*"; }
  echo "the board:"
  x=$(uname -m); [ "$x" = aarch64 ] && ok "processor $x" || no "this is not the board: processor $x"
  x=$(head -1 "$BOOT/REVISION" 2>/dev/null || echo "no $BOOT/REVISION"); case "$x" in "Release 4.0.0"*) ok "image: PYNQ $x" ;; *) no "image: '$x'; needed: PYNQ v4.0.0 for the RFSoC 4x2" ;; esac
  x=$(uname -r); case "$x" in 6.12.40-xilinx*) ok "kernel $x" ;; *) note "kernel $x; tested with 6.12.40-xilinx" ;; esac
  x=$(nproc --all); [ "$x" = 4 ] && ok "4 CPUs" || no "only $x of 4 CPUs came up: switch the power off and on (a reboot is not enough)"
  if [ "$(md5sum < "$BOOT/system.dtb" 2>/dev/null | cut -c1-32)" = 48791a1b0866b60b6243c6d6ffa03533 ]; then ok "device tree: the one of the tested image"; else note "device tree: not the one of the tested image (the boot step works on your own one and checks it)"; fi
  echo "what the image must bring:"
  [ -d /sys/kernel/config/device-tree/overlays ] && ok "device-tree overlays" || no "no device-tree overlays in this kernel (/sys/kernel/config/device-tree/overlays)"
  [ -d /sys/bus/platform/drivers/zynqmp_r5_remoteproc ] && ok "R5 remoteproc driver" || no "no driver zynqmp_r5_remoteproc in this kernel"
  modinfo tun > /dev/null 2>&1 && ok "module tun" || no "no kernel module tun"
  for x in iptable_nat xt_MASQUERADE xt_conntrack; do modinfo $x > /dev/null 2>&1 || note "no kernel module $x: the router mode will not work"; done
  grep -q lmk04828 /sys/bus/spi/devices/spi0.0/of_node/compatible 2>/dev/null && ok "clock chip LMK04828 on spi0.0" || no "no LMK04828 on spi0.0"
  ( set +u; for x in /etc/profile.d/*.sh; do . "$x"; done 2>/dev/null; python3 -c 'import pynq, xrfdc, xrfclk, cffi' ) > /dev/null 2>&1 && ok "Python: pynq, xrfdc, xrfclk, cffi" || no "Python cannot load pynq, xrfdc, xrfclk or cffi"
  [ -e /usr/local/share/pynq-venv/lib/python3.12/site-packages/rfsoc4x2/libNHD0216AWSB3.so ] && ok "display library" || note "no display library: the display stays as it is (set OLED=no)"
  x=$(df -k --output=avail "$T/opt" 2>/dev/null | tail -1 | tr -d ' '); [ "${x:-0}" -ge 300000 ] && ok "$((${x:-0} / 1024)) MB free on the card" || no "less than 300 MB free on the card"
  x=$(df -k --output=avail /dev/shm | tail -1 | tr -d ' '); [ "${x:-0}" -ge 600000 ] && ok "$((x / 1024)) MB free in /dev/shm" || no "less than 600 MB free in /dev/shm"
  echo "the package:"; if x=$(complete 2>&1); then ok "complete, all checksums right"; else no "not complete or damaged:"; echo "$x" | head -5; fi
  echo "installed so far:"
  if [ ! -f "$BOOT/system-r5f.dtb" ]; then note "boot entry r5f: not yet (step boot)"; elif python3 -I "$D/boot/add_r5_memory.py" --check "$BOOT/system-r5f.dtb" > /dev/null && grep -qx 'default r5f' "$EXT"; then ok "boot entry r5f is there and the default"; else note "boot entry r5f is there, but not complete or not the default (step boot)"; fi
  if [ ! -d "$U" ]; then note "$U: not yet (step radio)"; elif (cd "$U" && sha256sum -c --quiet "$PK/run/ue_20a.sha256") > /dev/null 2>&1; then ok "$U is there and complete"; else note "$U is there, but not the one of this package (step radio)"; fi
  [ -x "$T/opt/ue20/ue20" ] && ok "ue20: $(cat "$T/opt/ue20/VERSION")" || note "ue20: not yet (step ue20)"
  if [ -d /proc/device-tree/reserved-memory/r5shm@3ef00000 ]; then ok "this boot has reserved the R5's memory"; else note "this boot has not reserved the R5's memory: reboot after the step boot"; fi
  [ $bad = 0 ] && echo "RESULT: ready to install" || echo "RESULT: NOT ready, see NO above"; return $bad; }

boot() { need_root; idle; local t
  [ -f "$EXT" ] && [ -f "$BOOT/system.dtb" ] && grep -q '^label pynq' "$EXT" && grep -q 'fdt /system.dtb' "$EXT" || die "$EXT is not the one of the PYNQ image: nothing changed"
  t=$(df -k --output=avail "$BOOT" | tail -1 | tr -d ' '); [ "${t:-0}" -ge 1000 ] || die "no space on $BOOT"
  [ -f "$EXT.stock" ] || put "$EXT" "$EXT.stock" || die "cannot save $EXT"
  t=$(mktemp) || die "no temporary file"; python3 -I "$D/boot/add_r5_memory.py" "$BOOT/system.dtb" "$t" && python3 -I "$D/boot/add_r5_memory.py" --check "$t" || { rm -f "$t"; die "no device tree made: nothing changed"; }
  put "$t" "$BOOT/system-r5f.dtb" || { rm -f "$t"; die "cannot write $BOOT/system-r5f.dtb"; }
  grep -v '^default ' "$EXT" | awk '/^label r5f$/ {skip = 1; next} /^label / {skip = 0} !skip' > "$t.b"
  { echo "default r5f"; cat "$t.b"; [ -z "$(tail -c 1 "$t.b")" ] || echo; cat "$D/boot/extlinux.label"; } > "$t"
  grep -qx 'label pynq' "$t" && grep -qx 'label r5f' "$t" && put "$t" "$EXT" || { rm -f "$t" "$t.b"; die "cannot write $EXT"; }
  rm -f "$t" "$t.b"; sync; say "boot entry r5f is the default now (the old file: $EXT.stock). In force after a reboot. Do not switch the power off within the next 10 seconds."; }

radio() { need_root; idle; complete || die "the package is not complete: nothing installed"; local n=$U.new
  rm -rf "${n:?}"; mkdir -p "$n" && cp "$D"/radio/* "$n/" || die "cannot copy to $n"; chmod 644 "$n"/*; chmod 755 "$n"/*.sh; [ -n "$T" ] || chown -R xilinx:xilinx "$n"; sync -f "$n"
  (cd "$n" && sha256sum -c --quiet "$PK/run/ue_20a.sha256") || die "the copy in $n is not right"
  rm -rf "${U:?}.prev"; [ ! -d "$U" ] || mv "$U" "$U.prev"; mv "$n" "$U" && sync -f "$(dirname "$U")"; say "bitstream and radio daemon are in $U"; }

ue20() { need_root; complete || die "the package is not complete: nothing installed"; UE20_ROOT=$T bash "$PK/ue20" install || die "ue20 install"; }

undo() { need_root; idle; local x
  if [ -x "$T/opt/ue20/ue20" ]; then UE20_ROOT=$T bash "$T/opt/ue20/ue20" uninstall || die "ue20 uninstall (sudo ue20 stop first?)"; fi
  if [ -f "$EXT.stock" ]; then put "$EXT.stock" "$EXT" && rm -f "$EXT.stock" "$BOOT/system-r5f.dtb" && sync && say "the boot file is as before; reboot to leave the entry r5f"; fi
  rm -rf "${U:?}" "${U:?}.prev" "${U:?}.new" "$T/home/xilinx/ue_fptab"; say "$U is removed"
  if [ "${1:-}" = --settings ]; then rm -rf "$T/etc/ue20"; say "the settings are removed"; elif [ -d "$T/etc/ue20" ]; then say "the settings stay in /etc/ue20 (they hold the SIM's key): sudo rm -r /etc/ue20"; fi; }

A=${1:-}; A=${A#--}      # "--check" and "check" are the same
case "$A" in
check) check ;;
all|install) need_root; check || die "not ready: nothing installed"; boot; radio; ue20; echo; say "done. Next: sudo reboot; then sudo ue20 config edit; then sudo ue20 start" ;;
boot) boot ;; radio) radio ;; ue20) ue20 ;; undo) undo "${2:-}" ;;
*) sed -n '3,11p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
