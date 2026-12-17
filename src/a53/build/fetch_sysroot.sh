#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Copies the headers and libraries of the board into the cross-build sysroot, then adds what the board's image lacks.
#   BOARD=xilinx@<address of the board> fetch_sysroot.sh     (key-based ssh login; the board is only read)
# Large libraries that OAI does not need, and most static archives, are left out. Result: about 1.1 GB.
set -euo pipefail
. "$(dirname "$0")/env.sh"
B=${BOARD:?set BOARD=user@address}; S=$SYSROOT
mkdir -p "$S/usr/lib/gcc/aarch64-linux-gnu/13" "$S/usr/share" "$S/usr/include"
OPT=(-a --rsync-path="nice -n 19 ionice -c3 rsync")
rsync "${OPT[@]}" "$B:/usr/include/" "$S/usr/include/"
rsync "${OPT[@]}" --exclude='/dri/' --exclude='/perl/' --exclude='/perl5/' --exclude='/samba/' --exclude='/gconv/' \
  --exclude='/libLLVM*' --exclude='/libnode*' --exclude='/libgdal*' --exclude='/libgs.so*' --exclude='/libicudata*' \
  --exclude='/libclang*' --exclude='/libmfx*' --exclude='/libopencv*' --exclude='/libQt*' --exclude='/libavcodec*' \
  --include='/libc_nonshared.a' --include='/libpthread.a' --include='/libdl.a' --include='/librt.a' --include='/libm.a' \
  --include='/libmvec.a' --include='/libutil.a' --include='/libresolv.a' --include='/libanl.a' --include='/libg.a' \
  --include='/libc.a' --exclude='*.a' "$B:/usr/lib/aarch64-linux-gnu/" "$S/usr/lib/aarch64-linux-gnu/"
rsync "${OPT[@]}" --exclude='/cc1*' --exclude='/lto1' --exclude='/lto-wrapper' --exclude='/plugin/' \
  "$B:/usr/lib/gcc/aarch64-linux-gnu/13/" "$S/usr/lib/gcc/aarch64-linux-gnu/13/"
rsync "${OPT[@]}" "$B:/usr/share/pkgconfig/" "$S/usr/share/pkgconfig/"
# the board's layout: /lib -> usr/lib, the dynamic loader in usr/lib
ln -sfn usr/lib "$S/lib"; ln -sfn usr/lib "$S/lib64"
[ -e "$S/usr/lib/ld-linux-aarch64.so.1" ] || rsync "${OPT[@]}" -l "$B:/usr/lib/ld-linux-aarch64.so.1" "$S/usr/lib/"
# packages of Ubuntu 24.04 (arm64) that the image lacks; unpacked into the sysroot, nothing is installed on the board
deb() { # name, path in the archive, sha256
  local f; f=$WORK/dl/$(basename "$2"); mkdir -p "$WORK/dl"
  [ -f "$f" ] || curl -sSf -o "$f" "http://ports.ubuntu.com/ubuntu-ports/$2"
  echo "$3  $f" | sha256sum -c - > /dev/null || { echo "wrong sha256: $f"; exit 1; }
  dpkg-deb -x "$f" "$S/"; echo "unpacked $1"
}
deb libconfig9    pool/universe/libc/libconfig/libconfig9_1.5-0.4build2_arm64.deb    84f8eff61f307fa8dd983668bfa3c6f350d46dc7fa03d7d359732c394a2c0fa0
deb libconfig-dev pool/universe/libc/libconfig/libconfig-dev_1.5-0.4build2_arm64.deb 62936ac16fc1c8d12d9d5d165b235c17402fa07f65ec06d6c61af6eda3fc5127
deb libsctp1      pool/main/l/lksctp-tools/libsctp1_1.0.19+dfsg-2build1_arm64.deb     6aeadec1ce3fa4f64482bbaf65d45ae6055aca2f1ff7f1e28bd79a10e1dcc857
deb libsctp-dev   pool/main/l/lksctp-tools/libsctp-dev_1.0.19+dfsg-2build1_arm64.deb  530819e1ae6caeccd026dbf4a5d99ff08c60545f7b80e5a340186d18c513a15a
# SIMDE (headers only: x86 SIMD on NEON), as installed by OAI's own "build_oai -I"
[ -d "${SIMDE:-/usr/include/simde}" ] || { echo "no SIMDE headers: run OAI's cmake_targets/build_oai -I, or set SIMDE"; exit 1; }
mkdir -p "$S/usr/include/simde"; cp -r "${SIMDE:-/usr/include/simde}/." "$S/usr/include/simde/"
du -sh "$S"
