#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Desk test of the mode switch's side of SIGNAL > Antennas (SELECT / FUSION): analogascention-ctl loads the pair
# stream's radio image for "fusion: 1" in the settings file, tells the receiver AA_FUSION_LOADED / AA_FUSION_AVAIL,
# switches with a restart (no HD, no reboot in between), and goes on with today's DMA image - not the standard path -
# where the pair stream does not start (the receiver's exit 6) or fails twice ("fusionoff"), until the next stop or
# restart. The fake fpvOS is desktest.sh's (its set-up part, up to its first test, is run here unchanged); the fake
# receiver is this file's own. Run as desktest.sh:
#   bash packaging/fpvos/desktest_fusion.sh [ash|dash]
# Needs: busybox, util-linux (flock, setsid), procps (pgrep, pkill).
set -u
SHELLNAME=${1:-ash}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
# desktest.sh's fakes, helpers and variables (everything before its first test)
eval "$(sed -n '1,/^echo "== \$SHELLNAME: 1 /p' "$REPO/packaging/fpvos/desktest.sh" | sed '$d')"
[ -n "${H:-}" ] && [ -d "$H" ] || { echo "the set-up of desktest.sh did not run"; exit 2; }

# this file's receiver: the variables it is given; FUSEMODE: fusefail (exit 6 with the pair image: the pair stream does
# not start), fusedie (a pair-image run that dies at once)
cat > $H/bin/analogascention <<'EOF'
#!/bin/sh
echo "receiver $$ up" >> $H/calls
env | grep -E '^(AA_RADIO_IMAGE|AA_PATH_|AA_FUSION_)' | sort > $H/receiver.env
trap 'echo "receiver $$ TERM" >> $H/calls; exit 0' TERM
case "$(cat $H/receiver_mode 2> /dev/null)" in
    fusefail) [ "$AA_FUSION_LOADED" = 1 ] && exit 6 ;;
    fusedie) [ "$AA_FUSION_LOADED" = 1 ] && exit 1 ;;
esac
while :; do usleep 100000; done
EOF
chmod +x $H/bin/analogascention
fw() { cat $H/sys/module/arlink/parameters/fw_name; }
renv() { grep -qx "$1" $H/receiver.env; }
CONFF=$H/etc/aa.conf

echo "== $SHELLNAME: F1 the menu's Antennas FUSION loads the pair image; SELECT, or no image, today's"
fresh_box
touch $H/fw/analogascention-dmadiv.img $H/fw/analogascention-dmafuse.img
printf 'settings_version: 9\nsample_path: 1\nfusion: 1\n' > $CONFF
AA_CONF=$CONFF $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
wait_for receiver_up
ok "fusion: 1: the pair image, the receiver told LOADED=1 and AVAIL=1" '[ "$(fw)" = analogascention-dmafuse.img ] && renv AA_FUSION_LOADED=1 && renv AA_FUSION_AVAIL=1 && renv AA_PATH_LOADED=dma'
ok "the log says why" 'grep -q "radio image analogascention-dmafuse.img (the pair stream, the menu.s Antennas FUSION" $H/aa.log'
ok "the pair stream: the radio's USB interrupt on core 0" '[ "$(irq 45)" = 1 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
printf 'settings_version: 9\nsample_path: 1\nfusion: 0\n' > $CONFF
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "fusion: 0: today's DMA image, LOADED=0, the row still offered (AVAIL=1)" '[ "$(fw)" = analogascention-dmadiv.img ] && renv AA_FUSION_LOADED=0 && renv AA_FUSION_AVAIL=1'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
printf 'settings_version: 9\nsample_path: 1\n' > $CONFF
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "a file without fusion (older): SELECT" '[ "$(fw)" = analogascention-dmadiv.img ] && renv AA_FUSION_LOADED=0'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
rm -f $H/fw/analogascention-dmafuse.img
printf 'settings_version: 9\nsample_path: 1\nfusion: 1\n' > $CONFF
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "FUSION without the pair image: today's image, LOADED=0, AVAIL=0 (the row hidden)" '[ "$(fw)" = analogascention-dmadiv.img ] && renv AA_FUSION_LOADED=0 && renv AA_FUSION_AVAIL=0'
ok "the log says so" 'grep -q "but no $H/fw/analogascention-dmafuse.img: the default image, antennas as SELECT" $H/aa.log'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
touch $H/fw/analogascention-dmafuse.img
printf 'settings_version: 9\nsample_path: 0\nfusion: 1\n' > $CONFF
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "FUSION with Sample path STANDARD: the standard image, LOADED=0" '[ "$(fw)" = analogascention.img ] && renv AA_FUSION_LOADED=0 && renv AA_PATH_LOADED=cpu'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
printf 'settings_version: 9\nsample_path: 1\nfusion: 1\n' > $CONFF
AA_FUSION_STREAM=0 AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "AA_FUSION_STREAM=0 (a test setting) over the menu's FUSION: today's image" '[ "$(fw)" = analogascention-dmadiv.img ] && renv AA_FUSION_LOADED=0'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: F2 SELECT <-> FUSION by a restart (as the menu asks), no HD in between"
fresh_box
printf 'settings_version: 9\nsample_path: 1\nfusion: 0\n' > $CONFF
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
for i in 1 2 3; do
    printf 'settings_version: 9\nsample_path: 1\nfusion: 1\n' > $CONFF
    AA_CONF=$CONFF $CTL restart > /dev/null 2>&1
    wait_for '[ "$(fw)" = analogascention-dmafuse.img ] && receiver_up && renv AA_FUSION_LOADED=1' 100
    ok "switch $i: SELECT -> FUSION" '[ "$(fw)" = analogascention-dmafuse.img ] && receiver_up && renv AA_FUSION_LOADED=1'
    printf 'settings_version: 9\nsample_path: 1\nfusion: 0\n' > $CONFF
    AA_CONF=$CONFF $CTL restart > /dev/null 2>&1
    wait_for '[ "$(fw)" = analogascention-dmadiv.img ] && receiver_up && renv AA_FUSION_LOADED=0' 100
    ok "switch $i: FUSION -> SELECT" '[ "$(fw)" = analogascention-dmadiv.img ] && receiver_up && renv AA_FUSION_LOADED=0'
done
ok "no HD in between, one supervisor" '! kestrel_up && ! grep -q "S70 start" $H/calls && [ $(pgrep -f "analogascention-ctl _supervise" | wc -l) = 1 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: F3 the pair stream does not start (exit 6), or dies twice: today's DMA image, not the standard path"
fresh_box
printf 'settings_version: 9\nsample_path: 1\nfusion: 1\n' > $CONFF
echo fusefail > $H/receiver_mode
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for '[ -f $H/run/nofusion ] && [ "$(fw)" = analogascention-dmadiv.img ] && receiver_up' 100
sleep 0.5
ok "today's DMA image after the pair image, the receiver running" '[ "$(fw)" = analogascention-dmadiv.img ] && receiver_up && grep -q "bringup analogascention-dmafuse.img" $H/calls'
ok "the receiver told: DMA, no pair stream, no fallback" 'renv AA_PATH_LOADED=dma && renv AA_FUSION_LOADED=0 && ! grep -q AA_PATH_FALLBACK $H/receiver.env && [ ! -f $H/run/fallback ]'
ok "the log says why" 'grep -q "Antennas FUSION: the pair stream did not start: to the standard DMA image (fusionoff)" $H/aa.log.prev && grep -q "but the pair stream failed (the pair stream did not start)" $H/aa.log'
ok "no HD in between, one supervisor" '! kestrel_up && ! grep -q "S70 start" $H/calls && [ $(pgrep -f "analogascention-ctl _supervise" | wc -l) = 1 ]'
AA_CONF=$CONFF $CTL restart > /dev/null 2>&1
wait_for '[ $(grep -c "bringup analogascention-dmafuse.img" $H/calls) = 2 ] && [ -f $H/run/nofusion ] && [ "$(fw)" = analogascention-dmadiv.img ] && receiver_up' 100
ok "a restart (the menu's step): the pair stream tried again (and left again)" '[ $(grep -c "bringup analogascention-dmafuse.img" $H/calls) = 2 ] && receiver_up'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
ok "stop: the mark gone" '[ ! -f $H/run/nofusion ]'
fresh_box
echo fusedie > $H/receiver_mode
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for '[ -f $H/run/nofusion ] && [ "$(fw)" = analogascention-dmadiv.img ] && receiver_up' 150
sleep 0.5
ok "two failed pair-stream runs: today's DMA image" '[ "$(fw)" = analogascention-dmadiv.img ] && receiver_up && renv AA_FUSION_LOADED=0 && grep -q "2 failed runs in a row, the last exit 1" $H/aa.log.prev'
ok "and not HD, not the standard path" '! kestrel_up && renv AA_PATH_LOADED=dma'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
rm -f $H/receiver_mode
fresh_box
AA_CONF=$CONFF $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "after a stop: the pair stream again" '[ "$(fw)" = analogascention-dmafuse.img ] && renv AA_FUSION_LOADED=1'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

pkill -f "$H/bin/kestrel-gnd" 2> /dev/null
echo "== $SHELLNAME: $pass passed, $fail failed"
if [ $fail = 0 ]; then rm -rf "$H"; else echo "   (left for a look: $H)"; fi
[ $fail = 0 ]
