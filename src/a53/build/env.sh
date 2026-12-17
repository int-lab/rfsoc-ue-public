# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Settings of the A53 build scripts; every value can be set in the environment. Source this file.
XILINX=${XILINX:-/tools/Xilinx/2025.2}                        # Vitis 2025.2: the cross compilers
CROSS=${CROSS:-$XILINX/gnu/aarch64/lin/aarch64-linux/bin}     # aarch64-linux-gnu-gcc 13
SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)        # src/ of this repository
WORK=${WORK:-$SRC/build/a53}                                   # everything the build writes; about 3 GB
SYSROOT=${SYSROOT:-$WORK/sysroot}                              # headers and libraries of the board
OAI=${OAI:-$WORK/oai}                                          # OAI v3.0.0 + our patch
BUILD=${BUILD:-$WORK/build-aarch64}                            # OAI's cross build directory
NATIVE=${NATIVE:-$WORK/build-native}                           # two host tools of OAI's build
JOBS=${JOBS:-$(nproc)}
MA=$SYSROOT/usr/lib/aarch64-linux-gnu; GD=$SYSROOT/usr/lib/gcc/aarch64-linux-gnu/13
# The Cortex-A53 is ARMv8.0-A: no LSE atomics. The board's Ubuntu libraries are used, so the paths are explicit.
A53_CPU="-march=armv8-a+crc -mtune=cortex-a53 -mfix-cortex-a53-835769 -mfix-cortex-a53-843419"
A53_CFLAGS="--sysroot=$SYSROOT $A53_CPU -isystem $SYSROOT/usr/include/aarch64-linux-gnu -B$GD -B$MA"
A53_LDFLAGS="-L$GD -L$MA -Wl,-rpath-link,$MA -Wl,--dynamic-linker=/lib/ld-linux-aarch64.so.1"
