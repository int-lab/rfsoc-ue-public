# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# CMake toolchain file: OAI for the Cortex-A53 of the RFSoC 4x2 (PYNQ v4.0 = Ubuntu 24.04, glibc 2.39).
# Compiler: the aarch64 gcc 13 of Vitis 2025.2, pointed at a copy of the board's headers and libraries. That compiler
# does not know the directory layout of Ubuntu, hence the explicit include, library and -B paths.
# It is used instead of OAI's cmake_targets/cross-arm.cmake. SYSROOT, NATIVE and CROSS come from env.sh.
set(BOARD_SYSROOT "$ENV{SYSROOT}" CACHE PATH "copy of the board's /usr")
set(CROSS_BIN "$ENV{CROSS}" CACHE PATH "directory of aarch64-linux-gnu-gcc")
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_SYSROOT ${BOARD_SYSROOT})
set(CMAKE_C_COMPILER   ${CROSS_BIN}/aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER ${CROSS_BIN}/aarch64-linux-gnu-g++)
set(CMAKE_LIBRARY_ARCHITECTURE aarch64-linux-gnu)
set(MA ${BOARD_SYSROOT}/usr/lib/aarch64-linux-gnu)
# the board's own gcc 13 runtime files (crtbegin*, libgcc*, libstdc++.so)
set(GD ${BOARD_SYSROOT}/usr/lib/gcc/aarch64-linux-gnu/13)
set(CXXI "-isystem ${BOARD_SYSROOT}/usr/include/c++/13 -isystem ${BOARD_SYSROOT}/usr/include/aarch64-linux-gnu/c++/13 -isystem ${BOARD_SYSROOT}/usr/include/c++/13/backward")
# The A53 is ARMv8.0-A. OAI's cross build adds -march=armv8.2-a (its atomics would be illegal instructions here);
# CMAKE_<LANG>_FLAGS come after OAI's flags, so this -march wins.
set(A53_CPU "-march=armv8-a+crc -mtune=cortex-a53 -mfix-cortex-a53-835769 -mfix-cortex-a53-843419")
set(A53_SYS "-isystem ${BOARD_SYSROOT}/usr/include/aarch64-linux-gnu -B${GD} -B${MA}")
set(CMAKE_C_FLAGS_INIT   "${A53_CPU} ${A53_SYS}")
set(CMAKE_CXX_FLAGS_INIT "${A53_CPU} ${CXXI} ${A53_SYS}")
set(A53_LD "-B${GD} -B${MA} -L${GD} -L${MA} -Wl,-rpath-link,${MA} -Wl,--dynamic-linker=/lib/ld-linux-aarch64.so.1")
set(CMAKE_EXE_LINKER_FLAGS_INIT    "${A53_LD}")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "${A53_LD}")
set(CMAKE_MODULE_LINKER_FLAGS_INIT "${A53_LD}")
set(CMAKE_FIND_ROOT_PATH ${BOARD_SYSROOT})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
set(ENV{PKG_CONFIG_LIBDIR} "${MA}/pkgconfig:${BOARD_SYSROOT}/usr/share/pkgconfig")
set(ENV{PKG_CONFIG_SYSROOT_DIR} "${BOARD_SYSROOT}")
set(ENV{PKG_CONFIG_PATH} "")
# OAI's switches for a cross build: two generators (genids, _check_vcd) come from the native build directory
set(CROSS_COMPILE 1)
set(genids_DIR     "$ENV{NATIVE}")
set(_check_vcd_DIR "$ENV{NATIVE}")
