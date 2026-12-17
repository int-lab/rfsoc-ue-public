#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Synthesises the HLS cores and packages them as Vivado IP.
#   build_hls.sh [-o OUTPUT] [CORE...]     default: all 57 cores -> ../../build/hls/{work,ip,logs}
# JOBS=n runs n cores at the same time (default 2; a core needs 0.3 to 2 GB of memory and 15 s to some minutes).
# A core that is already in OUTPUT/ip is skipped: remove its directory to build it again.
set -uo pipefail
H=$(cd "$(dirname "$0")" && pwd); O=$H/../../build/hls
[ "${1:-}" = -o ] && { mkdir -p "$2"; O=$2; shift 2; }
mkdir -p "$O"/{work,ip,logs}; O=$(cd "$O" && pwd)
command -v v++ > /dev/null && command -v vitis-run > /dev/null || { echo "source <Xilinx>/2025.2/Vitis/settings64.sh first"; exit 2; }
export LC_ALL=C.UTF-8
one() {
  local cfg=$1 n; n=$(basename "$cfg" .cfg)
  [ -f "$O/ip/$n/component.xml" ] && { echo "have $n"; return 0; }
  rm -rf "${O:?}/work/$n"
  if (cd "$(dirname "$cfg")" && v++ -c --mode hls --config "$n.cfg" --work_dir "$O/work/$n" &&
      vitis-run --mode hls --package --config "$n.cfg" --work_dir "$O/work/$n") > "$O/logs/$n.log" 2>&1 && [ -f "$O/work/$n/hls/impl/ip/component.xml" ]
  then rm -rf "${O:?}/ip/$n"; cp -r "$O/work/$n/hls/impl/ip" "$O/ip/$n"; echo "built $n"
  else echo "FAILED $n: see $O/logs/$n.log"; return 1; fi
}
export -f one; export O
if [ $# -gt 0 ]; then L=$(for c in "$@"; do ls "$H"/*/"$c".cfg || exit 1; done) || exit 1; else L=$(ls "$H"/*/*.cfg); fi
echo "$L" | xargs -P "${JOBS:-2}" -I{} bash -c 'one {}'; rc=$?
echo "$(ls -d "$O"/ip/*/ 2> /dev/null | wc -l) cores in $O/ip"
exit $rc
