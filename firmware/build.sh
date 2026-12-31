#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the analog radio image: Open8030 at the commit the patch was made on, plus firmware/open8030-analog.patch.
#
#   firmware/build.sh [WORKDIR]        (default: build/open8030 in this repository)
#     -> firmware/analogascention.img, and its sha256 checked against firmware/analogascention.img.sha256
#
# What it needs and what it fetches: firmware/README.md. In short: Linux x86_64 (Open8030's pinned compiler is
# only published for it), git, Python 3.12 with venv, CMake 3.20, the device tree compiler, and on the first run
# network access: Open8030's own "prepare" step downloads its pinned Zephyr SDK, RISC-V compiler and Zephyr
# source into WORKDIR/.local (about 500 MB to download, 3 GB unpacked), once.
#
# Environment:
#   AA_SDIO=1                        the image for an AR8030 on SDIO (BetaFPV P1 HD VRX Nano, VR04 HD): the DMA stream's
#                                    patch, open8030-analog-sdio.patch on top -> firmware/analogascention-sdio.img
#   AA_PROFILE=profiles/<board>.c    Open8030 board profile (default: the VRX Pro's; with AA_SDIO=1 the Nano's)
#   OPEN8030_URL=<git url>           a mirror or fork of Open8030 (it must contain the pinned commit)
#   AA_NO_DOWNLOAD=1                 never download: fail if the toolchain is not prepared yet
#   AA_ZEPHYR=<dir> AA_TOOLCHAIN=<dir> AA_PYTHON=<python>
#                                    use a Zephyr tree, riscv64-zephyr-elf directory and Python (with Open8030's
#                                    requirements-build.txt) that are already on this machine instead of
#                                    preparing WORKDIR/.local; all three or none
#
# The image is only ever loaded into the radio's RAM (see analogascention-ctl); nothing here writes to a device.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
work=${1:-$here/../build/open8030}
commit=61f4dc7093f61049491fa8732141c7b1a8f32ad5
url=${OPEN8030_URL:-https://github.com/gehee/Open8030.git}
if [ "${AA_SDIO:-0}" = 1 ]; then
    name=analogascention-sdio; patches="open8030-analog-dmadiv.patch open8030-analog-sdio.patch"
    profile=${AA_PROFILE:-profiles/betafpv-p1-nano-vrx.c}; cflags=-DAR_FACTORY_OPTIONAL
else
    name=analogascention; patches=open8030-analog.patch
    profile=${AA_PROFILE:-profiles/ascent-vrx-pro.c}; cflags=-DAR_FORCE_USB
fi
out=$here/$name.img

die() { echo "firmware/build.sh: $*" >&2; exit 1; }
need() { command -v "$1" > /dev/null 2>&1 || die "$1 not found: $2"; }

# --- what the machine must have (Open8030's README lists the same) ---
[ "$(uname -s)" = Linux ] && [ "$(uname -m)" = x86_64 ] ||
    die "needs Linux on x86_64 (Open8030's pinned RISC-V compiler is published for that only); on Windows use WSL"
need git "install git"
need python3 "install Python 3.12 or newer"
python3 -c 'import sys; sys.exit(sys.version_info < (3, 12))' ||
    die "Python $(python3 -c 'import platform; print(platform.python_version())') is too old: Open8030's build needs 3.12 or newer"
need cmake "install CMake 3.20 or newer (Debian/Ubuntu: cmake)"
cmake_v=$(cmake --version | sed -n '1s/[^0-9]*\([0-9][0-9]*\.[0-9][0-9]*\).*/\1/p')
[ "${cmake_v%%.*}" -gt 3 ] || { [ "${cmake_v%%.*}" -eq 3 ] && [ "${cmake_v#*.}" -ge 20 ]; } ||
    die "CMake $cmake_v is too old: Zephyr needs 3.20 or newer"
need dtc "install the device tree compiler (Debian/Ubuntu: device-tree-compiler)"

# --- Open8030 at the pinned commit, with the patch ---
if [ ! -d "$work/.git" ]; then
    mkdir -p "$(dirname "$work")"
    git clone --quiet "$url" "$work" || die "could not clone $url"
fi
cd "$work"
# A re-run reuses the clone (and its prepared toolchain in .local, which git ignores); the patch only changes
# tracked files, so a forced checkout of the commit undoes an earlier application.
git cat-file -e "$commit^{commit}" 2> /dev/null || git fetch --quiet origin || die "could not fetch $url"
git cat-file -e "$commit^{commit}" 2> /dev/null || die "commit $commit is not in $url"
git checkout --quiet --force --detach "$commit"
rm -f profiles/betafpv-p1-nano-vrx.c        # (a file the SDIO patch adds: the checkout leaves it)
for p in $patches; do
    git apply --check "$here/$p" 2> /dev/null ||
        die "$p does not apply to $commit in $work (local changes? try a fresh WORKDIR)"
    git apply "$here/$p"
done
[ -f "$profile" ] || die "board profile $profile not found in Open8030 $commit"

# --- the RISC-V toolchain and Zephyr: given, already prepared, or prepared now by Open8030's own pinned procedure ---
set -- --profile "$profile" --output ".local/$name.img" "--cflags=$cflags"
if [ -n "${AA_ZEPHYR:-}${AA_TOOLCHAIN:-}${AA_PYTHON:-}" ]; then
    [ -n "${AA_ZEPHYR:-}" ] && [ -n "${AA_TOOLCHAIN:-}" ] && [ -n "${AA_PYTHON:-}" ] ||
        die "AA_ZEPHYR, AA_TOOLCHAIN and AA_PYTHON go together"
    [ -f "$AA_ZEPHYR/CMakeLists.txt" ] || die "AA_ZEPHYR=$AA_ZEPHYR is not a Zephyr tree"
    [ -x "$AA_TOOLCHAIN/bin/riscv64-zephyr-elf-gcc" ] || die "AA_TOOLCHAIN=$AA_TOOLCHAIN has no bin/riscv64-zephyr-elf-gcc"
    "$AA_PYTHON" -c 'import elftools, yaml, west' 2> /dev/null ||
        die "AA_PYTHON=$AA_PYTHON lacks Open8030's build requirements (pip install -r $work/requirements-build.txt)"
    set -- "$@" --zephyr "$AA_ZEPHYR" --toolchain "$AA_TOOLCHAIN" --python "$AA_PYTHON"
else
    sdk=$(python3 -c 'import json; print(json.load(open("toolchain.json"))["sdk"]["directory"])')
    if [ ! -x ".local/tools/$sdk/riscv64-zephyr-elf/bin/riscv64-zephyr-elf-gcc" ] ||
       [ ! -x .local/zephyr-venv/bin/python ] || [ ! -d .local/zephyr ] || [ ! -d .local/.west ]; then
        [ "${AA_NO_DOWNLOAD:-0}" = 1 ] &&
            die "the toolchain in $work/.local is not prepared and AA_NO_DOWNLOAD=1 (see firmware/README.md)"
        echo "Preparing Open8030's pinned toolchain in $work/.local (first run only: downloads about 500 MB, 3 GB on disk)"
        python3 -c 'import sys; sys.path.insert(0, "tools"); import build; build.prepare()' ||
            die "Open8030's toolchain preparation failed (network? python3-venv installed?)"
    fi
fi

# --- build ---
mkdir -p .local
rm -f ".local/$name.img"
python3 ./open8030 image "$@"
cp ".local/$name.img" "$out"
echo "radio image: $out"
if (cd "$here" && sha256sum -c --quiet "$name.img.sha256" 2> /dev/null); then
    echo "sha256 matches firmware/$name.img.sha256: $(cut -d' ' -f1 "$here/$name.img.sha256")"
else
    echo "sha256 $(sha256sum "$out" | cut -d' ' -f1) differs from the reference in firmware/$name.img.sha256"
    echo "(expected after a change to the patch, the profile or the toolchain; otherwise see firmware/README.md)"
    exit 2
fi
