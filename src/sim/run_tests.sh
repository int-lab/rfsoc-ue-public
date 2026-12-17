#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# C simulation of cores of the fabric against their reference models, on a PC: no board, no licence, no Vivado run.
#   run_tests.sh [NAME...]     default: all (about two minutes, most of it compiling)
# Needs g++ and the header files of Vitis HLS (ap_int.h, hls_stream.h, ...): HLS_INCLUDE=<directory>
set -uo pipefail
HLS_INCLUDE=${HLS_INCLUDE:-/tools/Xilinx/2025.2/Vitis/include}
[ -f "$HLS_INCLUDE/ap_int.h" ] || { echo "no Vitis HLS headers in $HLS_INCLUDE: set HLS_INCLUDE"; exit 2; }
D=$(cd "$(dirname "$0")" && pwd); H=$D/../fpga/hls; G=$D/../a53/glue/pusch; P=$D/../a53/radio_plugin
W=${WORK:-$D/../build/sim}; mkdir -p "$W"
CXX="g++ -O2 -std=c++17 -w -I$HLS_INCLUDE -I$H/common"; CC="gcc -O2 -std=gnu11 -w"
pass=0; fail=0
test() { # name, arguments of the test, then the compiler's arguments
  local n=$1 args=$2; shift 2
  if ! $CXX -o "$W/$n" "$@" 2> "$W/$n.err"; then echo "FAIL $n: does not compile, see $W/$n.err"; fail=$((fail+1)); return; fi
  (cd "$D/data" && "$W/$n" $args) > "$W/$n.log" 2>&1
  local rc=$?; local l; l=$(/usr/bin/grep -E 'PASS|FAIL' "$W/$n.log" | tail -1)
  if [ $rc -eq 0 ] && [[ $l == *PASS* ]]; then echo "PASS $n: $l"; pass=$((pass+1)); else echo "FAIL $n (exit $rc): $l; see $W/$n.log"; fail=$((fail+1)); fi
}
want() { [ ${#SEL[@]} -eq 0 ] || [[ " ${SEL[*]} " == *" $1 "* ]]; }
SEL=("$@")
want ue_time      && test ue_time "" "$D/tb/tb_ue_time.cpp" "$H/ue_time/ue_time.cpp"
want trx_ctrl     && test trx_ctrl "" "$D/tb/tb_trx_ctrl.cpp" "$H/trx_ctrl/trx_ctrl.cpp"
want ue_rxpk      && test ue_rxpk "" "$D/tb/tb_ue_rxpk.cpp" "$H/ue_rxpk/ue_rxpk.cpp"
want ue_jobdmx    && test ue_jobdmx "jobdmx stg" "$D/tb/tb_ue_jobdmx.cpp" "$H/ue_jobdmx/ue_jobdmx.cpp" "$H/ue_rxp/ue_rxp.cpp"
want ue_polar     && test ue_polar "polar_cases.bin" "$D/tb/tb_ue_polar.cpp" "$H/ue_polar_sc/ue_polar_sc.cpp" "$H/ue_polar_ctl/ue_polar_ctl.cpp"
want ue_fack      && test ue_fack "fack_vec.bin -q" -I"$H/ue_fack" "$D/tb/tb_ue_fack.cpp" "$H/ue_fack/ue_fack.cpp" "$H/ue_pucch/ue_pucch.cpp"
want ul_fbuf      && test ul_fbuf "" "$D/tb/tb_ul_fbuf.cpp" "$H/ul_fbuf/ul_fbuf.cpp"
if want ue_ulstage; then
  for f in fp_host fph_core; do $CC -I"$G" -c "$G/$f.c" -o "$W/$f.o" || exit 1; done
  test ue_ulstage "" -I"$H/ue_ulstage" -I"$H/ue_ulgrant" -I"$G" "$D/tb/tb_ue_ulstage.cpp" "$H/ue_ulstage/ue_ulstage.cpp" "$D/model/ue_ulgrant.cpp" "$W/fp_host.o" "$W/fph_core.o"
fi
want ue_ulgrant_plan && test ue_ulgrant_plan "" -I"$H/ue_ulgrant" "$D/tb/tb_ue_ulgrant_plan.cpp" "$D/model/ue_ulgrant_plan.cpp" "$D/model/ue_ulgrant.cpp"
if want ue_ringr || want ring_sw; then
  $CC -DRING_SW_TEST -I"$P" -c "$P/ring_sw.c" -o "$W/ring_sw.o" && $CC -I"$P" -c "$D/model/ring_model.c" -o "$W/ring_model.o" || exit 1
fi
want ue_ringr     && test ue_ringr "6000 7" -DRING_SW_TEST -I"$D/model" -I"$P" "$D/tb/tb_ue_ringr.cpp" "$H/ue_ringr/ue_ringr.cpp" "$H/ue_rxp/ue_rxp.cpp" "$W/ring_sw.o" "$W/ring_model.o"
want ring_sw      && { $CC -DRING_SW_TEST -I"$P" -I"$D/model" -c "$D/tb/test_ring_sw.c" -o "$W/test_ring_sw.o"; test ring_sw "" "$W/test_ring_sw.o" "$W/ring_sw.o" "$W/ring_model.o"; }
echo "$pass passed, $fail failed"
[ $fail -eq 0 ]
