#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Builds the firmware of the Cortex-R5F pair (ue_r5_s10c.elf) and its device-tree overlay.
#   build_r5.sh [OUTPUT_DIRECTORY]     default: ../build/r5
# Needs the bare-metal arm-none-eabi gcc of Vitis 2025.2 and dtc. Takes a few seconds.
# The image is linked twice: the firmware checks its on-chip memory segment at start against a checksum
# that the first link yields and the second link stores as the symbol r5s5_ocm_fnv.
set -euo pipefail
XILINX=${XILINX:-/tools/Xilinx/2025.2}
R5_GNU=${R5_GNU:-$XILINX/gnu/armr5/lin/gcc-arm-none-eabi/bin}
CC=$R5_GNU/armr5-none-eabi-gcc; DTC=${DTC:-$(command -v dtc || echo "$XILINX/Vitis/bin/dtc")}
R=$(cd "$(dirname "$0")" && pwd); F=$R/firmware; L=$R/lib; G=$R/../a53/glue
O=${1:-$R/../build/r5}; mkdir -p "$O/obj"; rm -f "$O"/obj/*.o
NAME=ue_r5_s10c
BASE="-mcpu=cortex-r5 -mfloat-abi=hard -mfpu=vfpv3-d16 -mthumb -O2 -g -ffunction-sections -fdata-sections -ffreestanding -fno-common
  -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -std=gnu11 -DR5S10C_A4 ${R5_EXTRA:-}"
INC="-I$L -I$F -I$G/pusch"
INCO="-include $R/oai/shim/r5o_names.h $INC -I$R/oai -I$R/oai/shim -I$G/fabric"    # units that contain OAI code
MAIN="-DR5_MPU_MIN -DR5MB_R5 -DR5S_HOOKS -DR5S_S2 -DR5S_DMIR -DR5S_UL1 -DR5S_ULF -Wno-return-type -Wno-missing-field-initializers"
cc() { local s=$1; shift; "$CC" $BASE "$@" -c "$s" -o "$O/obj/$(basename "${s%.*}").o"; }
for s in "$F"/{r5_start.S,r5_mpu.c,r5_gic.c,r5_log.c,ue_r5_main.c,r5s_core.c,r5s1_ext.c,r5s2_auth.c,r5s3_tm.c,r5s3_stubs.c,r5s4_dmir.c} \
         "$L"/{r5c_dci.c,r5c_rect.c,r5c_jobb.c,r5o_glue.c}; do cc "$s" $MAIN $INCO; done
cc "$L/r5c_ul.c"      -Wno-unused-function -Wno-unused-but-set-variable -Wno-return-type -Wno-type-limits $INC
cc "$F/r5s5_ul.c"     -DR5MB_R5 -DR5S_UL2 $INC
cc "$F/r5s6_ul2.c"    -DR5MB_R5 $INC
cc "$F/r5u2_pack.c"   -Wno-unused-function -Wno-unused-variable -DR5U2_FAST -DR5U2_NOCRC $INC
cc "$L/r5c_k1.c"      -Wno-return-type $INC
cc "$L/r5c_pdcch.c"   $INC
cc "$L/r5t_tmpl.c"    -Wno-return-type -Wno-clobbered $INC
link() { # checksum, output
  (cd "$O/obj" && "$CC" $BASE *.o -T "$F/r5_tcm4.ld" -nostartfiles -Wl,--build-id=none -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
    -Wl,--orphan-handling=error -Wl,--defsym=r5s5_ocm_fnv="$1" -lm -Wl,-Map="$O/$NAME.map" -o "$2"); }
link 0 "$O/$NAME.pass1.elf"; SUM=$(python3 "$R/ocm_checksum.py" "$O/$NAME.pass1.elf")
link "$SUM" "$O/$NAME.elf"
[ "$(python3 "$R/ocm_checksum.py" "$O/$NAME.elf")" = "$SUM" ] || { echo "the on-chip segment changed between the two links"; exit 1; }
rm "$O/$NAME.pass1.elf"
"$DTC" -q -I dts -O dtb -o "$O/r5fss_lockstep_ocm.dtbo" "$R/overlay/r5fss_lockstep_ocm.dtso"
"$R5_GNU/armr5-none-eabi-size" "$O/$NAME.elf"; ls -l "$O/$NAME.elf" "$O/r5fss_lockstep_ocm.dtbo"
