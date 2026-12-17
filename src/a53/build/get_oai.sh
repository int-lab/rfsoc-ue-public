#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Fetches OpenAirInterface v3.0.0 and makes the UE's source tree from it:
#   get_oai.sh [TARBALL]     TARBALL: a tar file of the v3.0.0 tree, instead of the download
# 1. clone the tag v3.0.0 (its licence: CSSL v1.0, see LICENSE in that tree), check the commit
# 2. keep the original csi_rx.c beside the patched one (the CSI measurement finisher compiles it)
# 3. apply ../oai/rfsoc-ue.patch
# 4. copy our files that OAI's own sources include: ../oai/new/ and ../glue/oai_side/ (-> executables/)
set -euo pipefail
. "$(dirname "$0")/env.sh"
URL=${OAI_URL:-https://gitlab.eurecom.fr/oai/openairinterface5g.git}; COMMIT=6f89078b
[ -e "$OAI" ] && { echo "$OAI exists: remove it first"; exit 1; }
mkdir -p "$(dirname "$OAI")"
if [ $# -ge 1 ]; then mkdir "$OAI"; tar -xf "$1" -C "$OAI"
else
  git clone --depth 1 --branch v3.0.0 "$URL" "$OAI"
  got=$(git -C "$OAI" rev-parse HEAD); case $got in $COMMIT*) ;; *) echo "v3.0.0 is at $got, expected $COMMIT"; exit 1 ;; esac
fi
cp "$OAI/openair1/PHY/NR_UE_TRANSPORT/csi_rx.c" "$OAI/openair1/PHY/NR_UE_TRANSPORT/csi_rx_oai.c"
patch -d "$OAI" -p1 --no-backup-if-mismatch < "$SRC/a53/oai/rfsoc-ue.patch"
cp -r "$SRC/a53/oai/new/." "$OAI/"
cp "$SRC"/a53/glue/oai_side/* "$OAI/executables/"
echo "OAI v3.0.0 + RFSoC UE in $OAI"
