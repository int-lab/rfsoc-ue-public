#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Static checks of the aarch64 programs before they go to the board:
#   check_binaries.sh INSTALL_DIR SYSROOT
# - architecture and interpreter of every ELF file
# - every needed library is in INSTALL_DIR or on the board
# - no newer glibc / libstdc++ symbol version than the board has
# - no ARMv8.1+ instruction (the Cortex-A53 would stop with an illegal instruction)
set -uo pipefail
D=${1:?install dir}; S=${2:?sysroot}
. "$(dirname "$0")/env.sh"; G=$CROSS
MA=$S/usr/lib/aarch64-linux-gnu
fail=0
maxv() { sed -n "s/.*\b$1_\([0-9][0-9.]*\).*/\1/p" | sort -uV | tail -1; }
BOARD_GLIBC=$("$G/aarch64-linux-gnu-objdump" -T "$MA/libc.so.6" | maxv GLIBC)
BOARD_CXX=$("$G/aarch64-linux-gnu-objdump" -T "$MA/libstdc++.so.6" | maxv GLIBCXX)
BOARD_GCC=$("$G/aarch64-linux-gnu-objdump" -T "$MA/libgcc_s.so.1" | maxv GCC)
echo "board defines: GLIBC_$BOARD_GLIBC GLIBCXX_$BOARD_CXX GCC_$BOARD_GCC"
for f in "$D"/*; do
  file -b "$f" | /usr/bin/grep -q ELF || continue
  b=$(basename "$f")
  echo "--- $b  $(du -h "$f" | cut -f1)  $(file -b "$f" | cut -d, -f1-2)"
  "$G/aarch64-linux-gnu-readelf" -h "$f" | /usr/bin/grep -q 'AArch64' || { echo "  FAIL not AArch64"; fail=1; }
  ip=$("$G/aarch64-linux-gnu-readelf" -l "$f" | sed -n 's/.*Requesting program interpreter: \(.*\)]/\1/p')
  [ -n "$ip" ] && { echo "  interpreter $ip"; [ -e "$S$ip" ] || { echo "  FAIL interpreter missing in sysroot"; fail=1; }; }
  rp=$("$G/aarch64-linux-gnu-readelf" -d "$f" | sed -n 's/.*\(RUNPATH\|RPATH\).*\[\(.*\)\]/\1 \2/p'); [ -n "$rp" ] && echo "  $rp"
  for n in $("$G/aarch64-linux-gnu-readelf" -d "$f" | sed -n 's/.*NEEDED.*\[\(.*\)\]/\1/p'); do
    if [ -e "$D/$n" ]; then w="(install dir)"; elif [ -e "$MA/$n" ]; then w="(board)"; else w="MISSING"; fail=1; fi
    echo "  NEEDED $n $w"
  done
  syms=$("$G/aarch64-linux-gnu-objdump" -T "$f" 2>/dev/null)
  g=$(echo "$syms" | /usr/bin/grep -o 'GLIBC_[0-9.]*' | maxv GLIBC); c=$(echo "$syms" | /usr/bin/grep -o 'GLIBCXX_[0-9.]*' | maxv GLIBCXX)
  echo "  max GLIBC_${g:-none} GLIBCXX_${c:-none}"
  [ -n "$g" ] && [ "$(printf '%s\n%s\n' "$g" "$BOARD_GLIBC" | sort -V | tail -1)" != "$BOARD_GLIBC" ] && { echo "  FAIL needs newer glibc"; fail=1; }
  [ -n "$c" ] && [ "$(printf '%s\n%s\n' "$c" "$BOARD_CXX" | sort -V | tail -1)" != "$BOARD_CXX" ] && { echo "  FAIL needs newer libstdc++"; fail=1; }
  # A53 = ARMv8.0-A: LSE atomics (v8.1) and v8.2 extras would SIGILL
  # libgcc's outline-atomics helpers (__aarch64_cas4_acq_rel, __aarch64_ldadd8_sync, ...) hold LSE instructions behind a
  # run-time check (__aarch64_have_lse_atomics, from HWCAP): on the A53 they take the LL/SC path - excluded from the count
  k=$("$G/aarch64-linux-gnu-objdump" -d --no-show-raw-insn "$f" 2>/dev/null | awk '/^[0-9a-f]+ <.*>:$/ {fn=$2} {print fn, $2}' | \
      /usr/bin/grep -v '^<__aarch64_' | awk '{print $2}' | \
      /usr/bin/grep -cE '^(cas|casa|casal|casl|casp|caspal|ldadd[a-z]*|ldclr[a-z]*|ldeor[a-z]*|ldset[a-z]*|ldsmax[a-z]*|ldsmin[a-z]*|ldumax[a-z]*|ldumin[a-z]*|swp[a-z]*|sdot|udot|ldapr|fcmla|fcadd)(b|h)?$')
  echo "  ARMv8.1+ instructions: $k"; [ "$k" -eq 0 ] || fail=1
done
[ $fail -eq 0 ] && echo "CHECK PASS" || echo "CHECK FAIL"
exit $fail
