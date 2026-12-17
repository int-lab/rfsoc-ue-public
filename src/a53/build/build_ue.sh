#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Cross-builds the A53 programs of the UE: nr-uesoftmodem with its libraries, the radio plugin, the R5 agent.
#   build_ue.sh [STAGE...]     default: native ue plugin agent install check
#     native   configure OAI for this computer and build the two generators that the cross build needs
#     ue       configure and build nr-uesoftmodem + libldpc, libdfts, libparams_libconfig, librfsimulator for aarch64
#     plugin   the radio plugin librfsoc_ue.so
#     agent    the R5 agent (a static program; installed on the board as r5s2_agent)
#     install  everything into $WORK/install/oaib_arm, stripped, with RUNPATH $ORIGIN
#     check    architecture, needed libraries, library versions, no instruction that the Cortex-A53 lacks
# Before: fetch_sysroot.sh and get_oai.sh. Settings: env.sh. Needs cmake, ninja, patchelf and about 6 GB of memory.
set -euo pipefail
. "$(dirname "$0")/env.sh"
export SYSROOT NATIVE CROSS CPM_SOURCE_CACHE=${CPM_SOURCE_CACHE:-$WORK/cpm}
TARGETS="nr-uesoftmodem ldpc dfts params_libconfig rfsimulator"
OUT=$WORK/install/oaib_arm; mkdir -p "$WORK/logs"
for st in ${@:-native ue plugin agent install check}; do
  echo "== $st $(date +%T)"
  case $st in
  native) cmake -S "$OAI" -B "$NATIVE" -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DT_TRACER=ON -DRFSOC_UE_SRC="$SRC" > "$WORK/logs/cmake_native.log"
    ninja -C "$NATIVE" -j"$JOBS" genids _check_vcd > "$WORK/logs/ninja_native.log" ;;
  ue) cmake -S "$OAI" -B "$BUILD" -GNinja -DCMAKE_TOOLCHAIN_FILE="$SRC/a53/build/aarch64-rfsoc4x2.cmake" -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DOAI_SIMU=ON -DT_TRACER=ON -DRFSOC_UE_SRC="$SRC" > "$WORK/logs/cmake_ue.log"
    ninja -C "$BUILD" -j"$JOBS" $TARGETS > "$WORK/logs/ninja_ue.log" || { tail -30 "$WORK/logs/ninja_ue.log"; exit 1; } ;;
  plugin) mkdir -p "$WORK/plugin"
    "$CROSS/aarch64-linux-gnu-gcc" $A53_CFLAGS -O2 -g -fno-math-errno -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers \
      -fPIC -shared -DMAX_NUM_CCs=1 -I"$OAI/radio/COMMON" -I"$OAI" -I"$OAI/common" -I"$BUILD/common" -I"$OAI/common/utils" -I"$OAI/openair2/COMMON" \
      -I"$SRC/a53/glue/fabric" -o "$WORK/plugin/librfsoc_ue.so" "$SRC/a53/radio_plugin/rfsoc_ue_lib.c" $A53_LDFLAGS -lpthread -lm ;;
  agent) mkdir -p "$WORK/agent"; R="$SRC/r5"
    AF="$A53_CFLAGS -L$GD -L$MA -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-missing-field-initializers -DR5S_HOOKS"
    INC="-I$SRC/a53/r5_agent -I$R/lib -I$R/firmware -I$SRC/a53/glue/pusch -I$SRC/a53/glue/fabric"
    "$CROSS/aarch64-linux-gnu-gcc" $AF $INC -c "$R/lib/r5c_pdcch.c" -o "$WORK/agent/r5c_pdcch.o"
    "$CROSS/aarch64-linux-gnu-gcc" $AF -Wno-return-type -Wno-clobbered $INC -c "$R/lib/r5t_tmpl.c" -o "$WORK/agent/r5t_tmpl.o"
    "$CROSS/aarch64-linux-gnu-gcc" $AF -static $INC "$SRC/a53/r5_agent/r5s6_agent.c" "$WORK/agent/r5c_pdcch.o" "$WORK/agent/r5t_tmpl.o" -lpthread -o "$WORK/agent/r5s2_agent" ;;
  install) rm -rf "$OUT"; mkdir -p "$OUT"
    cp "$BUILD/nr-uesoftmodem" "$BUILD"/lib{ldpc,dfts,params_libconfig,rfsimulator}.so "$WORK/plugin/librfsoc_ue.so" "$OUT/"
    [ ! -f "$BUILD/libldpc_orig.so" ] || cp "$BUILD/libldpc_orig.so" "$OUT/"
    cp -L "$MA/libconfig.so.9" "$MA/libsctp.so.1" "$OUT/"      # the board's image does not have these two
    for f in "$OUT"/nr-uesoftmodem "$OUT"/lib{ldpc,dfts,params_libconfig,rfsimulator,rfsoc_ue}*.so; do
      "$CROSS/aarch64-linux-gnu-strip" --strip-debug "$f"
      [[ $f == *librfsoc_ue.so ]] || patchelf --set-rpath '$ORIGIN' "$f"; done
    cp "$WORK/agent/r5s2_agent" "$WORK/install/"; ls -l "$WORK/install" "$OUT" ;;
  check) bash "$SRC/a53/build/check_binaries.sh" "$OUT" "$SYSROOT" ;;
  *) echo "unknown stage $st"; exit 2 ;;
  esac
done
