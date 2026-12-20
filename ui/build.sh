#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the UI library and its test (x86-64), compile-check the library for aarch64, run the test.
#   bash build.sh [OUTDIR]       (OUTDIR defaults to ./out; renders go there)
set -e -o pipefail
cd "$(dirname "$0")"
OUT="${1:-out}"
mkdir -p build build/arm "$OUT"

CFLAGS="-std=c11 -O2 -Wall -Wextra"
SRCS="ui.c ui_draw.c osd.c settings.c chan.c stbtt_impl.c"

echo "== x86-64: library + ui_test"
gcc $CFLAGS -o build/ui_test ui_test.c $SRCS -lm

echo "== aarch64: library objects + libaaui.a"
OBJS=""
for f in $SRCS; do
    o="build/arm/${f%.c}.o"
    aarch64-linux-gnu-gcc $CFLAGS -c "$f" -o "$o"
    OBJS="$OBJS $o"
done
aarch64-linux-gnu-ar rcs build/arm/libaaui.a $OBJS
aarch64-linux-gnu-gcc $CFLAGS -o build/arm/ui_test ui_test.c $SRCS -lm
ls -l build/arm/libaaui.a build/arm/ui_test

echo "== run ui_test"
./build/ui_test "$OUT" test_ref_hashes.txt

echo "== safe_test (ui_safe_output: ESC held for 10 s)"
gcc $CFLAGS -D_POSIX_C_SOURCE=200809L -o build/safe_test safe_test.c $SRCS -lm
./build/safe_test

echo "== fusion_row_test (SIGNAL > Antennas: the row, its key and values, the settings file)"
gcc $CFLAGS -D_POSIX_C_SOURCE=200809L -o build/fusion_row_test fusion_row_test.c $SRCS -lm
./build/fusion_row_test

echo "== ui_adv_test (SYSTEM > Advanced settings: the basic menu and the advanced one)"
gcc $CFLAGS -o build/ui_adv_test ui_adv_test.c $SRCS -lm
./build/ui_adv_test "$OUT" test_adv_hashes.txt

if command -v qemu-aarch64-static >/dev/null; then
    echo "== run the aarch64 ui_test under qemu-aarch64-static (behaviour only; timings are emulated)"
    qemu-aarch64-static -L /usr/aarch64-linux-gnu ./build/arm/ui_test build/out_arm test_ref_hashes.txt | grep -E "FAIL|checks"
fi
