#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Make firmware/open8030-analog-dmafuse.patch: Open8030 at the pinned commit + open8030-analog-dmadiv.patch +
# firmware/dmafuse/mkfuse.py (STREAM mode 61 and the guarded bus clock, firmware/dmafuse/fuse.inc), as one patch.
#
#   firmware/dmafuse/mkfuse.sh [TREE]     (default TREE: build/dmafuse-tree in this repository; a clone, reused)
#
# Run it after any change to fuse.inc or mkfuse.py, then build the image (firmware/README.md, "The pair-stream
# variant") and put its sha256 into firmware/analogascention-dmafuse.img.sha256. OPEN8030_URL as for build.sh.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
fw=$(cd "$here/.." && pwd)
work=${1:-$fw/../build/dmafuse-tree}
commit=61f4dc7093f61049491fa8732141c7b1a8f32ad5
url=${OPEN8030_URL:-https://github.com/gehee/Open8030.git}
if [ ! -d "$work/.git" ]; then
    mkdir -p "$(dirname "$work")"
    git clone --quiet "$url" "$work"
fi
cd "$work"
git cat-file -e "$commit^{commit}" 2> /dev/null || git fetch --quiet origin
git checkout --quiet --force --detach "$commit"
git apply "$fw/open8030-analog-dmadiv.patch"
python3 -I "$here/mkfuse.py" "$work"
git diff > "$fw/open8030-analog-dmafuse.patch"
echo "patch: $fw/open8030-analog-dmafuse.patch ($(wc -l < "$fw/open8030-analog-dmafuse.patch") lines)"
