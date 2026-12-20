#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Put AnalogAscention onto an fpvOS card that is already running. Run on the box, as root, from a directory that
# holds the four files (analogascention, analogascention-ctl, S75analogascention, analogascention.img), or from a
# copy of the repository after "make" and "firmware/build.sh". The radio images for the DMA sample path (the default),
# analogascention-dmadiv.img (antenna diversity) and analogascention-dmawide.img, are installed too when they are there
# (without them the receiver runs the standard path on analogascention.img), and so is the pair-stream image
# analogascention-dmafuse.img (the menu shows SIGNAL > RECEPTION > Antennas only with it; FUSION is off by default). The radio config is not among them: it is made from
# the box's own HD radio config each time analog mode starts (analogascention-ctl); this checks that it can be.
# Only the card is written: /usr/bin, /usr/sbin, /etc/init.d, /lib/firmware. Remove with: install-addon.sh remove
# (the receiver's settings, /etc/analogascention.conf, are kept). AA_ROOT=/some/dir installs below that directory
# instead of / (for a card mounted on a PC, or for tests).
set -e
here=$(cd "$(dirname "$0")" && pwd)
top=$here/../..
R=${AA_ROOT:-}

# find_file NAME: where it is, next to this script or in the repository's layout
find_file() {
    for f in "$here/$1" "$top/build/$1" "$top/packaging/fpvos/$1" "$top/firmware/$1"; do
        [ -f "$f" ] && { echo "$f"; return 0; }
    done
    echo "$1 not found next to this script (nor in a repository layout around it)" >&2
    return 1
}

# Analog mode on: its scripts and state belong to the version that started it.
running() { [ -x "$R/usr/sbin/analogascention-ctl" ] && "$R/usr/sbin/analogascention-ctl" status > /dev/null 2>&1; }

if [ "$1" = remove ]; then
    if running; then "$R/usr/sbin/analogascention-ctl" stop; fi
    rm -f "$R/usr/bin/analogascention" "$R/usr/sbin/analogascention-ctl" "$R/etc/init.d/S75analogascention" \
        "$R/lib/firmware/analogascention.img" "$R/lib/firmware/analogascention-dmawide.img" "$R/lib/firmware/analogascention-dmadiv.img" "$R/lib/firmware/analogascention-dmafuse.img" \
        "$R/lib/firmware/analogascention.json" "$R/etc/analogascention.mode"
    echo "removed (settings kept in /etc/analogascention.conf)"
    exit 0
fi

if running; then
    echo "the analog receiver is running: leave it first (analogascention-ctl stop), then install again"
    exit 1
fi
bin=$(find_file analogascention)
ctl=$(find_file analogascention-ctl)
initd=$(find_file S75analogascention)
img=$(find_file analogascention.img)
imgd=$(find_file analogascention-dmawide.img 2> /dev/null) || imgd=
imgv=$(find_file analogascention-dmadiv.img 2> /dev/null) || imgv=
imgf=$(find_file analogascention-dmafuse.img 2> /dev/null) || imgf=
# Copied under a temporary name and renamed: a full card or a pulled cable leaves the old file, not half a new one.
put() {
    cp "$2" "$R$3.new"
    chmod "$1" "$R$3.new"
    mv -f "$R$3.new" "$R$3"
}
mkdir -p "$R/usr/bin" "$R/usr/sbin" "$R/etc/init.d" "$R/lib/firmware"
put 0755 "$bin" /usr/bin/analogascention
put 0755 "$ctl" /usr/sbin/analogascention-ctl
put 0755 "$initd" /etc/init.d/S75analogascention
put 0644 "$img" /lib/firmware/analogascention.img
[ -z "$imgd" ] || put 0644 "$imgd" /lib/firmware/analogascention-dmawide.img
# (the DMA stream with antenna diversity, when the bundle has it: the ctl takes it before the one above)
[ -z "$imgv" ] || put 0644 "$imgv" /lib/firmware/analogascention-dmadiv.img
# (the two-antenna pair stream, loaded only when the menu's Antennas is FUSION)
[ -z "$imgf" ] || put 0644 "$imgf" /lib/firmware/analogascention-dmafuse.img
# A radio config of its own from an earlier version would be found by the firmware loader after the one that is
# made: taken away, so that nothing but the made one can be loaded.
rm -f "$R/lib/firmware/analogascention.json"
sync
# The radio config analog mode will load, made once now as a check (into a temporary file, then deleted).
check=$(mktemp)
src=${AA_CFG_SRC:-$R/lib/firmware/bb_config_gnd_open8030.json}
if AA_CFG_SRC=$src "$R/usr/sbin/analogascention-ctl" config "$check" > "$check.out" 2>&1; then
    cat "$check.out"
else
    cat "$check.out"
    echo "WARNING: analog mode will not start on this card until the radio config can be made (it stays in HD)."
fi
rm -f "$check" "$check.out"
echo "installed. Start with: analogascention-ctl start    back to HD: analogascention-ctl stop (or the menu, or a reboot)"
echo "Start-up mode (the receiver's SYSTEM > Start-up: REMEMBER) is handled by /etc/init.d/S75analogascention."
