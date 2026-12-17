#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# make_package.sh - packs deploy/ with the licence texts into release/rfsoc-ue-2.0-deploy.zip + release/SHA256SUMS. Runs on a PC; needs the binaries in deploy/.
set -euo pipefail
D=$(cd "$(dirname "$0")" && pwd); R=$(dirname "$D"); V=2.0; N=rfsoc-ue-$V-deploy; O=$R/release
for f in radio/ue_20bc.bit radio/ue_20bc.hwh ue20_pkg/ue/oaib_arm/nr-uesoftmodem ue20_pkg/r5/ue_r5_s2.elf ue20_pkg/r5/r5s2_agent ue20_pkg/cpe/xtables-legacy-multi; do
  [ -s "$D/$f" ] || { echo "missing: deploy/$f (take it from the release file or build it: docs/building.md)"; exit 1; }; done
(cd "$D/radio" && sha256sum -c --quiet "$D/ue20_pkg/run/ue_20a.sha256") || { echo "deploy/radio does not fit ue20_pkg/run/ue_20a.sha256"; exit 1; }
(cd "$D/ue20_pkg" && md5sum -c --quiet MANIFEST.md5) || { echo "a file was changed: make the list new with  cd deploy/ue20_pkg; find . -type f ! -name MANIFEST.md5 | LC_ALL=C sort | xargs md5sum > MANIFEST.md5"; exit 1; }
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT; mkdir -p "$W/$N" "$O"
cp -r "$D"/{README.md,install.sh,boot,radio,ue20_pkg} "$R"/{LICENSE,NOTICE,LICENSES,THIRD-PARTY-NOTICES.md} "$W/$N/"
find "$W" -name __pycache__ -type d -prune -exec rm -rf {} +
(cd "$W/$N" && find . -type f ! -name SHA256SUMS | LC_ALL=C sort | xargs sha256sum > SHA256SUMS)
rm -f "$O/$N.zip"; python3 - "$W" "$N" "$O/$N.zip" <<'PY'
import os, sys, zipfile
w, n, out = sys.argv[1:]
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
    for d, ds, fs in os.walk(os.path.join(w, n)):
        ds.sort()
        for f in sorted(fs):
            p = os.path.join(d, f); i = zipfile.ZipInfo(os.path.relpath(p, w), (2026, 1, 1, 0, 0, 0)); i.external_attr = (os.stat(p).st_mode & 0xFFFF) << 16; i.compress_type = zipfile.ZIP_DEFLATED
            z.writestr(i, open(p, "rb").read())
PY
(cd "$O" && for f in *.zip *.tar; do [ ! -f "$f" ] || sha256sum "$f"; done > SHA256SUMS && ls -l "$N.zip" && cat SHA256SUMS)
