#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Desk test of analogascention-ctl, S75analogascention and install-addon.sh on a PC, against a fake fpvOS: fake
# sysfs and interrupt files, fake init scripts (S60ar8030, S70kestrel, S12splash), a fake radio bring-up and a fake
# receiver. The scripts under test run under BusyBox ash, as on the box (or dash: a second opinion on portability),
# with BusyBox's applets first in PATH. Nothing outside a temporary directory is touched.
#   bash packaging/fpvos/desktest.sh [ash|dash]
# Needs: busybox, util-linux (flock, setsid), procps (pgrep, pkill). It takes about a minute.
# What it cannot show: the real init scripts, radio, display and kernel: packaging/fpvos/README.md lists the tests
# that need a box.
set -u
SHELLNAME=${1:-ash}
BB=$(command -v busybox) || { echo "busybox is needed (Debian/Ubuntu: apt install busybox)"; exit 2; }
command -v flock > /dev/null && command -v pgrep > /dev/null || { echo "flock and pgrep are needed"; exit 2; }
case $SHELLNAME in
    ash) SHEBANG="#!$BB ash" ;;
    dash) SHEBANG="#!$(command -v dash)" ;;
    *) echo "usage: $0 [ash|dash]"; exit 2 ;;
esac
REPO=$(cd "$(dirname "$0")/../.." && pwd)
H=$(mktemp -d "${TMPDIR:-/tmp}/aa-desktest.XXXXXX")
mkdir -p $H/bin $H/bb $H/initd $H/fw $H/run $H/etc $H/sys/module/firmware_class/parameters \
    $H/sys/module/arlink/parameters $H/sys/devices/system/cpu/cpufreq/policy0 $H/proc
export H
# BusyBox's applets first; flock (not in every BusyBox build) is the system's
for a in setsid usleep killall pidof sed grep tr cut mv sync cat kill sleep ls rm cp chmod mkdir awk wc ln rmdir; do
    ln -s "$BB" $H/bb/$a
done
export PATH=$H/bin:$H/bb:/usr/bin:/bin:/usr/sbin:/sbin

# the scripts under test, with the shell of this pass
for f in analogascention-ctl S75analogascention install-addon.sh; do
    { echo "$SHEBANG"; tail -n +2 "$REPO/packaging/fpvos/$f"; } > $H/bin/$f
    chmod +x $H/bin/$f
done
CTL=$H/bin/analogascention-ctl

# --- fakes ---
cat > $H/bin/kestrel-gnd <<'EOF'
#!/bin/sh
ls -l /proc/$$/fd > $H/kestrel.fds 2>&1
trap 'exit 0' TERM
while :; do usleep 100000; done
EOF
cat > $H/initd/S70kestrel <<'EOF'
#!/bin/sh
case $1 in
start) echo "S70 start" >> $H/calls; pidof kestrel-gnd > /dev/null || { setsid kestrel-gnd < /dev/null > /dev/null 2>&1 & } ;;
stop) echo "S70 stop" >> $H/calls; p=$(pidof kestrel-gnd) && kill $p ;;
esac
exit 0
EOF
cat > $H/initd/S60ar8030 <<'EOF'
#!/bin/sh
echo "S60 $1" >> $H/calls
[ -e /proc/$$/fd/8 ] && echo "LEAK fd8 in S60" >> $H/calls
echo open8030.img > $H/sys/module/arlink/parameters/fw_name
echo open8030.json > $H/sys/module/arlink/parameters/cfg_name
exit 0
EOF
cat > $H/initd/S12splash <<'EOF'
#!/bin/sh
echo "S12 $1" >> $H/calls
EOF
# The radio bring-up, with the kernel's firmware loader as far as it matters here: each name is looked up in the
# one extra directory (firmware_class.path), then in /lib/firmware ($H/libfw); a name not found fails, as there.
cat > $H/bb_only.sh <<'EOF'
#!/bin/sh
echo "bringup $BB_FW $BB_CFG" >> $H/calls
[ -e /proc/$$/fd/8 ] && echo "LEAK fd8 in bringup" >> $H/calls
sleep "$(cat $H/bringup_delay 2> /dev/null || echo 0)"
[ -f $H/bringup_fail ] && exit 1
extra=$(cat $H/sys/module/firmware_class/parameters/path)
for n in "$BB_FW" "$BB_CFG"; do
    f=
    for d in "$extra" $H/libfw; do [ -n "$d" ] && [ -f "$d/$n" ] && { f=$d/$n; break; }; done
    [ -n "$f" ] || { echo "loader: $n not found" >> $H/calls; exit 1; }
    echo "loaded $n from $f" >> $H/calls
    [ "$n" = "$BB_CFG" ] && cp "$f" $H/loaded.json
done
echo "$BB_FW" > $H/sys/module/arlink/parameters/fw_name
echo "$BB_CFG" > $H/sys/module/arlink/parameters/cfg_name
exit 0
EOF
cat > $H/bin/analogascention <<'EOF'
#!/bin/sh
echo "receiver $$ up" >> $H/calls
env | grep -E '^(ARDSP_|AA_DIVERSITY|AA_TESTX|AA_RADIO_IMAGE|AA_PATH_)' | sort > $H/receiver.env
ls -l /proc/$$/fd > $H/receiver.fds 2>&1
trap 'echo "receiver $$ TERM" >> $H/calls; exit 0' TERM
case "$(cat $H/receiver_mode 2> /dev/null)" in
    crash) exit 1 ;;
    noradio) exit 3 ;;
    # the DMA path does not start (the receiver's exit 5), or a DMA run that dies at once; the standard path runs
    dmafail) [ "$AA_PATH_LOADED" = dma ] && exit 5 ;;
    dmadie) [ "$AA_PATH_LOADED" = dma ] && exit 1 ;;
    # the menu's "Back to HD", as the application does it: system("analogascention-ctl stop > /dev/null 2>&1 &")
    backtohd) rm -f $H/receiver_mode; usleep 300000; sh -c "analogascention-ctl stop > /dev/null 2>&1 &" ;;
    # the same with a caller that waits (system() without &): the receiver is blocked while stop kills it
    backtohd_sync) rm -f $H/receiver_mode; usleep 300000; sh -c "analogascention-ctl stop > /dev/null 2>&1" ;;
esac
while :; do usleep 100000; done
EOF
chmod +x $H/bin/* $H/initd/* $H/bb_only.sh

# The box's own HD radio config, made up here in the shape of fpvOS's (the real one is the radio vendor's, and
# not part of this repository): nested objects, other lists, strings with spaces, and the channel list over lines.
source_config() {
    cat <<'EOF'
{
 "system": {},
 "baseband": {
  "basic": {
   "role": "dev",
   "ap": {
    "mac": "66000000",
    "candidate": { "slot": [], "help": "user name: slot0..slot7 and slot match all" },
    "mcs_tab": [ { "mcs": -1, "snr_up": 58 }, { "mcs": 0, "snr_up": 111 } ]
   },
   "channel": {
    "band_hop": "manu",
    "freq": [
     4915000,
     4945000,
     5839000
    ],
    "subchan": { "enable": true, "list": [ 1, 2, 3 ] }
   }
  }
 }
}
EOF
}
# what the analog config made from it has to be, exactly
expected_config() {
    cat <<'EOF'
{
 "system": {},
 "baseband": {
  "basic": {
   "role": "dev",
   "ap": {
    "mac": "66000000",
    "candidate": { "slot": [], "help": "user name: slot0..slot7 and slot match all" },
    "mcs_tab": [ { "mcs": -1, "snr_up": 58 }, { "mcs": 0, "snr_up": 111 } ]
   },
   "channel": {
    "band_hop": "manu",
    "freq": [5737000],
    "subchan": { "enable": true, "list": [ 1, 2, 3 ] }
   }
  }
 }
}
EOF
}

fresh_box() {   # HD running, defaults everywhere
    printf '/orig/fw' > $H/sys/module/firmware_class/parameters/path
    echo open8030.img > $H/sys/module/arlink/parameters/fw_name
    echo open8030.json > $H/sys/module/arlink/parameters/cfg_name
    echo schedutil > $H/sys/devices/system/cpu/cpufreq/policy0/scaling_governor
    cat > $H/proc/interrupts <<'EOF'
           CPU0       CPU1       CPU2       CPU3
 17:          0          0          0          0     GICv3  29 Level     arch_timer
 45:     123456          0          0          0     GICv3 162 Level     ehci_hcd:usb1
 46:        100          0          0          0     GICv3 163 Level     ohci_hcd:usb2
 52:       5000          0          0          0     GICv3 130 Level     dw-mci
 60:         10          0          0          0     GICv3 122 Level     rga2
 61:         10          0          0          0     GICv3 172 Level     rkvenc
 62:         10          0          0          0     GICv3 171 Level     vdpu
 70:          0          0          0          0     GICv3 135 Level     dwc3
IPI0:      1000       1000       1000       1000       Rescheduling interrupts
EOF
    for i in 17 45 46 52 60 61 62 70; do mkdir -p $H/proc/irq/$i; echo f > $H/proc/irq/$i/smp_affinity; done
    touch $H/fw/analogascention.img
    source_config > $AA_CFG_SRC
    rm -f $H/receiver_mode $H/bringup_fail $H/bringup_delay $H/calls $H/loaded.json $H/aa.log
    touch $H/calls
    pidof kestrel-gnd > /dev/null || { setsid kestrel-gnd < /dev/null > /dev/null 2>&1 & }
    sleep 0.3
}
export AA_BIN=$H/bin/analogascention AA_FWDIR=$H/fw AA_LOG=$H/aa.log AA_INITD=$H/initd AA_BRINGUP=$H/bb_only.sh \
    AA_RADIOLOG=$H/radio.log AA_SYS=$H/sys AA_PROC=$H/proc AA_STATE=$H/run AA_MARK=$H/etc/analogascention.mode \
    AA_CFG_SRC=$H/libfw/bb_config_gnd_open8030.json AA_TESTENV=$H/none.env AA_DVRENV=$H/none2.env
mkdir -p $H/libfw

pass=0; fail=0
ok() { if eval "$2"; then echo "  PASS $1"; pass=$((pass + 1)); else echo "  FAIL $1   [$2]"; fail=$((fail + 1)); fi; }
show() { sed 's/^/    | /' "$1"; }
irq() { cat $H/proc/irq/$1/smp_affinity; }
gov() { cat $H/sys/devices/system/cpu/cpufreq/policy0/scaling_governor; }
receiver_up() { [ -n "$(pgrep -f "$H/bin/analogascention\$")" ]; }
kestrel_up() { pidof kestrel-gnd > /dev/null; }
wait_for() { n=0; while ! eval "$1" && [ $n -lt ${2:-100} ]; do sleep 0.1; n=$((n + 1)); done; eval "$1"; }
analog_ok() {
    ok "receiver running" receiver_up
    ok "kestrel stopped" '! kestrel_up'
    ok "radio has the analog image" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ]'
    ok "governor performance" '[ "$(gov)" = performance ]'
    ok "USB irqs to core 3" '[ "$(irq 45)" = 8 ] && [ "$(irq 70)" = 8 ]'
    ok "card/RGA/codec irqs to core 1" '[ "$(irq 52)$(irq 60)$(irq 61)$(irq 62)" = 2222 ]'
    ok "other irqs untouched" '[ "$(irq 17)$(irq 46)" = ff ]'
    if [ -z "${AA_CFG:-}" ]; then
        ok "firmware path: the made config's directory" '[ "$(cat $H/sys/module/firmware_class/parameters/path)" = $H/run/fw ]'
        ok "radio got the made config" 'grep -q "loaded analogascention.json from $H/run/fw/" $H/calls && expected_config | cmp -s - $H/loaded.json'
        ok "radio got the image (through the link)" 'grep -q "loaded analogascention.img from $H/run/fw/" $H/calls && [ -L $H/run/fw/analogascention.img ]'
    else
        ok "firmware path: AA_FWDIR" '[ "$(cat $H/sys/module/firmware_class/parameters/path)" = $H/fw ]'
        ok "radio got the ready-made config" 'grep -q "loaded $AA_CFG from $H/fw/" $H/calls'
    fi
    ok "marker says analog" '[ "$(cat $AA_MARK 2>/dev/null)" = analog ]'
    ok "no lock fd in the receiver" '! grep -q " 8 -> " $H/receiver.fds'
    ok "no fd 8 leaks" '! grep -q LEAK $H/calls'
}
hd_ok() {
    wait_for '[ -z "$(ls $H/run | grep "\.out$")" ]' 50    # the caller of the last stop has its answer
    ok "receiver gone" '! receiver_up'
    ok "kestrel running" kestrel_up
    ok "S60 restart called" 'grep -q "S60 restart" $H/calls'
    ok "governor restored" '[ "$(gov)" = schedutil ]'
    ok "irqs restored" '[ "$(irq 17)$(irq 45)$(irq 46)$(irq 52)$(irq 60)$(irq 61)$(irq 62)$(irq 70)" = ffffffff ]'
    ok "firmware path restored" '[ "$(cat $H/sys/module/firmware_class/parameters/path)" = /orig/fw ]'
    ok "marker removed" '[ ! -e $AA_MARK ]'
    ok "no saved state left" '[ -z "$(ls $H/run | grep -v -e "^lock$")" ]'
    ok "no supervisor left" '[ -z "$(pgrep -f "analogascention-ctl _supervise")" ]'
    ok "no fd 8 leaks" '! grep -q LEAK $H/calls'
    ok "kestrel holds no lock" '! grep -q "run/lock" $H/kestrel.fds'
}

echo "== $SHELLNAME: 1 start / stop from a shell"
fresh_box
$CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start exit 0" '[ $rc = 0 ]'
analog_ok
ok "splash stopped" 'grep -q "S12 stop" $H/calls'
$CTL status > $H/out; show $H/out
$CTL stop > $H/out 2>&1; rc=$?
show $H/out
ok "stop exit 0" '[ $rc = 0 ]'
sleep 0.3
hd_ok

echo "== $SHELLNAME: 2 Back to HD from the receiver's own menu (system with &)"
fresh_box
echo backtohd > $H/receiver_mode
$CTL start > /dev/null 2>&1
wait_for 'kestrel_up && ! receiver_up' 80
sleep 0.5
hd_ok
ok "receiver got TERM (clean exit)" 'grep -q "receiver .* TERM" $H/calls'

echo "== $SHELLNAME: 3 Back to HD from the receiver, caller blocked in system()"
fresh_box
echo backtohd_sync > $H/receiver_mode
$CTL start > /dev/null 2>&1
wait_for 'kestrel_up && ! receiver_up' 120
sleep 0.5
hd_ok

echo "== $SHELLNAME: 4 receiver dies three times in a row"
fresh_box
echo crash > $H/receiver_mode
$CTL start > /dev/null 2>&1
wait_for 'kestrel_up' 150
sleep 0.5
ok "three receiver starts" '[ $(grep -c "receiver .* up" $H/calls) = 3 ]'
ok "log says why" 'grep -q "three times" $H/aa.log'
hd_ok
fresh_box
echo noradio > $H/receiver_mode
$CTL start > /dev/null 2>&1
wait_for 'kestrel_up' 150
sleep 0.5
ok "no radio (exit 3) three runs in a row: HD, and the log says so" '[ $(grep -c "receiver .* up" $H/calls) = 3 ] && grep -q "no radio for three runs" $H/aa.log'
hd_ok

echo "== $SHELLNAME: 5 radio image missing: HD untouched"
fresh_box
mv $H/fw/analogascention.img $H/fw/x.img
$CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start fails" '[ $rc != 0 ]'
ok "kestrel never stopped" '! grep -q "S70 stop" $H/calls && kestrel_up'
ok "no bring-up" '! grep -q bringup $H/calls'
mv $H/fw/x.img $H/fw/analogascention.img

echo "== $SHELLNAME: 6 radio does not come up with the analog image: back to HD"
fresh_box
touch $H/bringup_fail
$CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start fails" '[ $rc != 0 ]'
sleep 0.3
hd_ok

echo "== $SHELLNAME: 7 start twice: originals saved once"
fresh_box
$CTL start > /dev/null 2>&1
$CTL start > $H/out 2>&1
show $H/out
ok "second start: already running" 'grep -q "already running" $H/out'
ok "one bring-up only" '[ $(grep -c bringup $H/calls) = 1 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: 8 stop during a slow start (waits for it, ends in HD)"
fresh_box
echo 2 > $H/bringup_delay
$CTL start > /dev/null 2>&1 &
sleep 0.5
$CTL stop > $H/out 2>&1
wait
sleep 0.3
show $H/out
hd_ok

echo "== $SHELLNAME: 9 the caller of start is killed halfway (kestrel's menu dying): the switch completes"
fresh_box
echo 1 > $H/bringup_delay
$CTL start > /dev/null 2>&1 &
cpid=$!
sleep 0.4; kill -9 $cpid 2> /dev/null; wait $cpid 2> /dev/null
wait_for receiver_up 50
analog_ok
$CTL stop > /dev/null 2>&1; sleep 0.3

echo "== $SHELLNAME: 10 stop when nothing runs"
fresh_box
$CTL stop > $H/out 2>&1
show $H/out
ok "says not running, HD left alone" 'grep -q "not running" $H/out && ! grep -q S60 $H/calls'

echo "== $SHELLNAME: 11 stale pid files after a power cut (the pids now belong to other processes)"
fresh_box
sleep 300 & other=$!
echo $other > $H/run/pid; echo $other > $H/run/supervisor
$CTL status > $H/out 2>&1; rc=$?
ok "status: not running" '[ $rc = 1 ] && grep -q "not running" $H/out'
$CTL start > /dev/null 2>&1
ok "start works over stale files" receiver_up
ok "the unrelated process was not killed" 'kill -0 $other'
$CTL stop > /dev/null 2>&1; sleep 0.3
kill $other

echo "== $SHELLNAME: 12 S75analogascention at boot"
export AA_CONF=$H/etc/analogascention.conf AA_CTLBIN=$CTL AA_BOOTLOG=$H/boot.log
for case in "1 analog yes" "0 analog no" "none analog no" "1 none no" "1 analog-missing-image no" \
            "1 analog-missing-hd-config no"; do
    set -- $case
    fresh_box
    case $1 in
        none) rm -f $AA_CONF ;;
        *) printf '# AnalogAscention settings\nfrequency_mhz: 5740\nstartup: %s\nlook: 0\n' $1 > $AA_CONF ;;
    esac
    case $2 in
        none) rm -f $AA_MARK ;;
        analog) echo analog > $AA_MARK ;;
        analog-missing-image) echo analog > $AA_MARK; mv $H/fw/analogascention.img $H/fw/x.img ;;
        analog-missing-hd-config) echo analog > $AA_MARK; rm -f $AA_CFG_SRC ;;
    esac
    $H/bin/S75analogascention start > /dev/null
    if [ $3 = yes ]; then
        wait_for receiver_up 50
        ok "startup=$1 marker=$2: analog" 'receiver_up && ! kestrel_up'
        ok "  marker written again" '[ "$(cat $AA_MARK)" = analog ]'
        $CTL stop > /dev/null 2>&1; sleep 0.3
    else
        sleep 1.5
        ok "startup=$1 marker=$2: HD" '! receiver_up && kestrel_up'
    fi
    [ -f $H/fw/x.img ] && mv $H/fw/x.img $H/fw/analogascention.img
done
ok "S75 stop keeps the marker" 'echo analog > $AA_MARK; $H/bin/S75analogascention stop; [ -f $AA_MARK ]'

echo "== $SHELLNAME: 13 install-addon.sh into a staging root"
R=$H/root; mkdir -p $R $H/kit
fresh_box
touch $H/kit/analogascention.img
cp $H/bin/analogascention-ctl $H/bin/S75analogascention $H/bin/install-addon.sh $H/bin/analogascention $H/kit/
# an earlier version installed a radio config of its own: it goes
mkdir -p $R/lib/firmware; echo '{}' > $R/lib/firmware/analogascention.json
AA_ROOT=$R sh $H/kit/install-addon.sh > $H/out 2>&1; rc=$?
show $H/out
ok "install exit 0" '[ $rc = 0 ]'
ok "four files in place" '[ -x $R/usr/bin/analogascention ] && [ -x $R/usr/sbin/analogascention-ctl ] && [ -x $R/etc/init.d/S75analogascention ] && [ -f $R/lib/firmware/analogascention.img ]'
ok "no DMA image in the kit: none installed" '[ ! -e $R/lib/firmware/analogascention-dmawide.img ]'
touch $H/kit/analogascention-dmawide.img
AA_ROOT=$R sh $H/kit/install-addon.sh > $H/out 2>&1; rc=$?
ok "with the DMA image in the kit: installed too" '[ $rc = 0 ] && [ -f $R/lib/firmware/analogascention-dmawide.img ]'
rm -f $H/kit/analogascention-dmawide.img
touch $H/kit/analogascention-dmadiv.img
AA_ROOT=$R sh $H/kit/install-addon.sh > $H/out 2>&1; rc=$?
ok "with the diversity DMA image in the kit: installed too" '[ $rc = 0 ] && [ -f $R/lib/firmware/analogascention-dmadiv.img ]'
rm -f $H/kit/analogascention-dmadiv.img $R/lib/firmware/analogascention-dmadiv.img
touch $H/kit/analogascention-dmafuse.img
AA_ROOT=$R sh $H/kit/install-addon.sh > $H/out 2>&1; rc=$?
ok "with the pair-stream image in the kit: installed too" '[ $rc = 0 ] && [ -f $R/lib/firmware/analogascention-dmafuse.img ]'
rm -f $H/kit/analogascention-dmafuse.img
ok "the old radio config removed" '[ ! -e $R/lib/firmware/analogascention.json ]'
ok "it checked the radio config can be made" 'grep -q "radio config OK" $H/out'
ok "no temporary files" '[ -z "$(find $R -name "*.new")" ]'
rm -f $AA_CFG_SRC
AA_ROOT=$R sh $H/kit/install-addon.sh > $H/out 2>&1; rc=$?
show $H/out
ok "without the box's HD config: installs, and warns" '[ $rc = 0 ] && grep -q "WARNING" $H/out'
AA_ROOT=$R sh $H/kit/install-addon.sh remove > /dev/null 2>&1
ok "remove" '[ -z "$(find $R -type f)" ]'

echo "== $SHELLNAME: 14 the supervisor was killed, its receiver still runs"
fresh_box
$CTL start > /dev/null 2>&1
kill -9 $(cat $H/run/supervisor); sleep 0.3
$CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start refuses a second receiver" '[ $rc != 0 ] && [ $(pgrep -f -c "$H/bin/analogascention\$") = 1 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: 15 the firmware path was empty before"
fresh_box
: > $H/sys/module/firmware_class/parameters/path
$CTL start > /dev/null 2>&1
$CTL stop > /dev/null 2>&1; sleep 0.3
ok "path written back as empty (a newline)" '[ "$(od -An -c $H/sys/module/firmware_class/parameters/path | tr -d " ")" = "\\n" ]'

# A start the radio config stops before HD is touched: refused, said in the output and in the log, HD as it was.
refused() {   # refused NAME WORDS: start must fail before touching HD, saying WORDS
    why=$2
    $CTL start > $H/out 2>&1; rc=$?
    show $H/out
    ok "$1: start refused" '[ $rc != 0 ] && grep -q -- "$why" $H/out && grep -q "staying in HD" $H/out'
    ok "$1: the reason in the log" 'grep -q -- "$why" $H/aa.log'
    ok "$1: HD untouched" '! grep -q "S70 stop" $H/calls && ! grep -q bringup $H/calls && kestrel_up'
    ok "$1: nothing left in the state directory" '[ -z "$(ls $H/run | grep -v -e "^lock$")" ]'
}

echo "== $SHELLNAME: 16 the radio config is made from the box's own"
fresh_box
$CTL config > $H/out 2>&1; rc=$?
show $H/out
ok "config: OK, exit 0" '[ $rc = 0 ] && grep -q "radio config OK" $H/out'
$CTL config $H/made.json > /dev/null 2>&1
ok "config OUT: exactly the source with [5737000] as its channel list" 'expected_config | cmp -s - $H/made.json'
ok "config leaves nothing behind" '[ -z "$(ls $H/run | grep -v -e "^lock$")" ]'

echo "== $SHELLNAME: 17 the box's HD config is missing"
fresh_box
rm -f $AA_CFG_SRC
refused "missing" "not found"

echo "== $SHELLNAME: 18 the box's HD config is not what is expected"
fresh_box
source_config | sed 's/"system": {}/"system": { "freq": [ 1 ] }/' > $AA_CFG_SRC
refused "two freq keys" "more than one"
source_config | sed 's/"freq"/"frequencies"/' > $AA_CFG_SRC
refused "no freq key" "no \"freq\""
source_config | sed 's/"freq": \[/"freq": "4915000", "old": [/' > $AA_CFG_SRC
refused "freq not a list" "not a list of numbers"
source_config | sed '/5839000/,$d' > $AA_CFG_SRC
refused "list cut off" "not a list of numbers"
source_config | sed 's/4945000/"4945000"/' > $AA_CFG_SRC
refused "a string in the list" "not a list of numbers"
: > $AA_CFG_SRC
refused "empty file" "no \"freq\""

echo "== $SHELLNAME: 19 the same config written differently (one line; CRLF and tabs)"
for form in oneline crlf; do
    fresh_box
    case $form in
        oneline) source_config | tr -d '\n' > $AA_CFG_SRC ;;
        crlf) tab=$(printf '\t'); cr=$(printf '\r'); source_config | sed "s/^ /$tab/; s/\$/$cr/" > $AA_CFG_SRC ;;
    esac
    $CTL config $H/made.json > $H/out 2>&1; rc=$?
    show $H/out
    ok "$form: made" '[ $rc = 0 ]'
    ok "$form: only the list changed (same as the expected one, whitespace aside)" \
        '[ "$(tr -d " \t\r\n" < $H/made.json)" = "$(expected_config | tr -d " \t\r\n")" ]'
done

echo "== $SHELLNAME: 20 a config maker that changes more than the list is caught"
fresh_box
mkdir -p $H/badawk
cat > $H/badawk/awk <<EOF
#!/bin/sh
"$BB" awk "\$@" | sed 's/"role": "dev"/"role": "ap"/'
EOF
chmod +x $H/badawk/awk
PATH=$H/badawk:$PATH $CTL config > $H/out 2>&1; rc=$?
show $H/out
ok "refused" '[ $rc != 0 ] && grep -q "more than the channel list" $H/out'

echo "== $SHELLNAME: 21 development: a ready-made config in AA_FWDIR (AA_CFG)"
fresh_box
rm -f $AA_CFG_SRC
echo '{ "freq": [5737000] }' > $H/fw/bb_cfg_a5737000.json
export AA_CFG=bb_cfg_a5737000.json
$CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start exit 0 without the box's HD config" '[ $rc = 0 ]'
analog_ok
ok "nothing made" '[ ! -e $H/run/fw ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
unset AA_CFG

# kestrel-gnd's menu starts the script from its key thread, SCHED_FIFO 10: a fake chrt that reports that policy
# (and records every call into the call log, so the order shows), a fake taskset, four cores.
mkdir -p $H/schedbin
cat > $H/schedbin/chrt <<'EOF'
#!/bin/sh
if [ "$1" = -p ]; then
    if [ -f $H/sched_fifo ]; then echo "pid $2's current scheduling policy: SCHED_FIFO"; echo "pid $2's current scheduling priority: 10"
    else echo "pid $2's current scheduling policy: SCHED_OTHER"; echo "pid $2's current scheduling priority: 0"; fi
    exit 0
fi
echo "chrt $*" >> $H/calls
[ -f $H/sched_fail ] && exit 1
exit 0
EOF
cat > $H/schedbin/taskset <<'EOF'
#!/bin/sh
echo "taskset $*" >> $H/calls
EOF
chmod +x $H/schedbin/*
printf 'processor\t: 0\n\nprocessor\t: 1\n\nprocessor\t: 2\n\nprocessor\t: 3\n' > $H/proc/cpuinfo
first_line() { grep -n -m1 -- "$1" $H/calls | cut -d: -f1; }

echo "== $SHELLNAME: 22 started from a real-time thread (kestrel-gnd's menu): normal scheduling, all cores"
fresh_box
touch $H/sched_fifo
PATH=$H/schedbin:$PATH $CTL start > $H/out 2>&1; rc=$?
show $H/out
ok "start exit 0" '[ $rc = 0 ]'
ok "the script itself back to the normal class" 'grep -qE "^chrt -o -p 0 [0-9]+$" $H/calls'
ok "and on all four cores" 'grep -qE "^taskset -p f [0-9]+$" $H/calls'
ok "before anything is stopped or started" '[ "$(first_line "chrt -o")" -lt "$(first_line "S70 stop")" ] && [ "$(first_line "taskset -p")" -lt "$(first_line bringup)" ]'
ok "the log says what it was started with" 'grep -q "started with SCHED_FIFO: normal now" $H/aa.log'
analog_ok
PATH=$H/schedbin:$PATH $CTL stop > /dev/null 2>&1; sleep 0.3
ok "stop does the same (it restarts kestrel-gnd: that must not inherit a policy either)" '[ $(grep -c "^chrt -o -p 0" $H/calls) = 2 ]'
hd_ok

echo "== $SHELLNAME: 23 chrt there but refusing: the switch works all the same, and the log says so"
fresh_box
touch $H/sched_fifo $H/sched_fail
PATH=$H/schedbin:$PATH $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
ok "the log says it could not" 'grep -q "could not make it normal" $H/aa.log'
analog_ok
PATH=$H/schedbin:$PATH $CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: 24 already normal: nothing changed, nothing logged"
fresh_box
rm -f $H/sched_fifo $H/sched_fail
PATH=$H/schedbin:$PATH $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
ok "no chrt call that sets anything" '! grep -q "^chrt -o" $H/calls'
ok "nothing about scheduling in the log" '! grep -q "started with" $H/aa.log'
PATH=$H/schedbin:$PATH $CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
rm -f $H/proc/cpuinfo

echo "== $SHELLNAME: 25 test settings from the env files: only AA_ / ARDSP_ names with plain values"
fresh_box
mkdir -p $H/etc $H/dvr
printf '%s\n' '# comment' 'ARDSP_WEAK=1' 'AA_DIVERSITY=2' 'ARDSP_BAD=1;rm' 'ARDSP_SPACE=a b' 'PATH=/nowhere' 'LD_PRELOAD=x.so' 'ARDSP_lower=1' > $H/etc/analogascention.env
printf 'ARDSP_HOLD=250\r\nAA_TESTX=$(id)\r\n' > $H/dvr/analogascention.env
AA_TESTENV=$H/etc/analogascention.env AA_DVRENV=$H/dvr/analogascention.env $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
wait_for receiver_up
show $H/receiver.env
ok "good settings taken (also from a file with CR LF line ends)" 'grep -qx ARDSP_WEAK=1 $H/receiver.env && grep -qx AA_DIVERSITY=2 $H/receiver.env && grep -qx ARDSP_HOLD=250 $H/receiver.env'
ok "bad values and names left out" '! grep -q -e ARDSP_BAD -e ARDSP_SPACE -e ARDSP_lower -e AA_TESTX $H/receiver.env'
ok "what was taken is in the log" 'grep -q "test setting from $H/etc/analogascention.env: ARDSP_WEAK=1" $H/aa.log'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: 26 Sample path DMA (the menu's setting): the 16 MHz image, else the older one, named to the receiver"
fresh_box
mkdir -p $H/etc
printf 'antenna: 0\nsample_path: 1\n' > $H/etc/aa.conf
touch $H/fw/analogascention-dmawide.img $H/fw/analogascention-dmastream.img
AA_CONF=$H/etc/aa.conf $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
wait_for receiver_up
ok "radio has the 16 MHz DMA image" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmawide.img ]'
ok "the log says which and why" 'grep -q "from the menu.s setting" $H/aa.log && grep -q "radio image analogascention-dmawide.img (16 MHz stream)" $H/aa.log'
ok "the receiver is told the image" 'grep -qx AA_RADIO_IMAGE=analogascention-dmawide.img $H/receiver.env'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
touch $H/fw/analogascention-dmadiv.img
AA_CONF=$H/etc/aa.conf $CTL start > $H/out 2>&1; rc=$?
wait_for receiver_up
ok "with the diversity DMA image there: that one, named to the receiver" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmadiv.img ] && grep -q "radio image analogascention-dmadiv.img (16 MHz stream, antenna diversity)" $H/aa.log && grep -qx AA_RADIO_IMAGE=analogascention-dmadiv.img $H/receiver.env'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
rm -f $H/fw/analogascention-dmawide.img $H/fw/analogascention-dmadiv.img
AA_CONF=$H/etc/aa.conf $CTL start > $H/out 2>&1; rc=$?
wait_for receiver_up
ok "without it: the older DMA image" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmastream.img ] && grep -q "the older radio image analogascention-dmastream.img (narrow filter only)" $H/aa.log'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
printf 'settings_version: 8\nsample_path: 0\n' > $H/etc/aa.conf
AA_CONF=$H/etc/aa.conf $CTL start > $H/out 2>&1; rc=$?
wait_for receiver_up
ok "sample path standard: the analog image, named so" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && grep -qx AA_RADIO_IMAGE=analogascention.img $H/receiver.env && grep -qx AA_PATH_LOADED=cpu $H/receiver.env'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
rm -f $H/fw/analogascention-dmastream.img

echo "== $SHELLNAME: 27 DMA is the default: no settings file, an older one, STANDARD chosen in version 8"
fresh_box
touch $H/fw/analogascention-dmadiv.img
rm -f $H/etc/aa.conf
AA_CONF=$H/etc/aa.conf $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
wait_for receiver_up
ok "no settings file: the diversity DMA image, the receiver told DMA" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmadiv.img ] && grep -qx AA_PATH_LOADED=dma $H/receiver.env && grep -q "sample path DMA: the default" $H/aa.log'
ok "DMA: the radio's USB interrupt on core 2" '[ "$(irq 45)" = 4 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
touch $H/fw/analogascention-dmadiv.img $H/fw/analogascention-dmafuse.img
rm -f $H/etc/aa.conf
AA_FUSION_STREAM=1 AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "the pair stream (AA_FUSION_STREAM=1): its image, the radio's USB interrupt on core 0" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmafuse.img ] && [ "$(irq 45)" = 1 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
ok "the pair stream: interrupts restored" '[ "$(irq 45)" = f ]'
rm -f $H/fw/analogascention-dmafuse.img
fresh_box
printf 'settings_version: 7\nsample_path: 0\n' > $H/etc/aa.conf
AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "a version 7 file's STANDARD (the old default): DMA" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmadiv.img ] && grep -qx AA_PATH_LOADED=dma $H/receiver.env'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
printf 'settings_version: 8\nsample_path: 0\n' > $H/etc/aa.conf
AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "STANDARD chosen in a version 8 file: the standard image" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && grep -qx AA_PATH_LOADED=cpu $H/receiver.env && grep -q "sample path standard: from the menu" $H/aa.log'
ok "standard path: the radio's USB interrupt on core 3" '[ "$(irq 45)" = 8 ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
rm -f $H/etc/aa.conf
AA_SAMPLE_PATH=cpu AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "AA_SAMPLE_PATH=cpu: the standard image" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && grep -qx AA_PATH_LOADED=cpu $H/receiver.env'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

echo "== $SHELLNAME: 28 fallback to the standard path: DMA does not start (exit 5), or fails twice; DMA again after restart / stop"
fresh_box
rm -f $H/etc/aa.conf
echo dmafail > $H/receiver_mode
AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for '[ -f $H/run/fallback ] && [ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && receiver_up' 100
sleep 0.5
ok "the standard image after the DMA one, the receiver running" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && receiver_up && grep -q "bringup analogascention-dmadiv.img" $H/calls'
ok "the receiver told: standard path, a fallback" 'grep -qx AA_PATH_LOADED=cpu $H/receiver.env && grep -qx AA_PATH_FALLBACK=1 $H/receiver.env'
ok "the fallback: the radio's USB interrupt back on core 3" '[ "$(irq 45)" = 8 ]'
ok "the log says why" 'grep -q "the fallback after DMA failed (the DMA stream did not start)" $H/aa.log && grep -q "the DMA stream did not start: to the standard path (fallback)" $H/aa.log.prev'
ok "no HD in between" '! kestrel_up && ! grep -q "S70 start" $H/calls'
ok "one supervisor" '[ $(pgrep -f "analogascention-ctl _supervise" | wc -l) = 1 ]'
AA_CONF=$H/etc/aa.conf $CTL restart > /dev/null 2>&1
wait_for '[ $(grep -c "bringup analogascention-dmadiv.img" $H/calls) = 2 ] && [ -f $H/run/fallback ] && [ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && receiver_up' 100
ok "restart: DMA tried again (and fell back again)" '[ $(grep -c "bringup analogascention-dmadiv.img" $H/calls) = 2 ] && receiver_up'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
echo dmadie > $H/receiver_mode
AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for '[ -f $H/run/fallback ] && [ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && receiver_up' 150
sleep 0.5
ok "two failed DMA runs: the standard path" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention.img ] && receiver_up && grep -q "2 failed runs in a row, the last exit 1" $H/aa.log'
ok "and not HD" '! kestrel_up'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
fresh_box
rm -f $H/receiver_mode
mkdir -p $H/sys/bus/usb/devices/2-1; echo 1d6b > $H/sys/bus/usb/devices/2-1/idVendor; echo 8030 > $H/sys/bus/usb/devices/2-1/idProduct; echo 2 > $H/sys/bus/usb/devices/2-1/busnum
AA_CONF=$H/etc/aa.conf $CTL start > /dev/null 2>&1
wait_for receiver_up
ok "after a stop: DMA again" '[ "$(cat $H/sys/module/arlink/parameters/fw_name)" = analogascention-dmadiv.img ] && grep -qx AA_PATH_LOADED=dma $H/receiver.env'
ok "the radio on bus 2 at this boot: that bus's interrupt to core 2, usb1's left alone" '[ "$(irq 46)" = 4 ] && [ "$(irq 45)" = f ]'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok
ok "interrupts restored" '[ "$(irq 45)$(irq 46)" = ff ]'
rm -rf $H/sys/bus/usb/devices/2-1
rm -f $H/fw/analogascention-dmadiv.img

echo "== $SHELLNAME: 29 the fast decoder's switches (AAF_) from the env files reach the receiver"
fresh_box
mkdir -p $H/etc $H/dvr
printf '%s\n' 'AAF_FLUID=3' 'AAF_BAD=1;rm' > $H/dvr/analogascention.env
AA_TESTENV=$H/none.env AA_DVRENV=$H/dvr/analogascention.env $CTL start > $H/out 2>&1; rc=$?
ok "start exit 0" '[ $rc = 0 ]'
wait_for receiver_up
p=$(pgrep -f "$H/bin/analogascention\$" | head -n 1)
ok "AAF_FLUID=3 in the receiver's environment" '[ -n "$p" ] && tr "\000" "\n" < /proc/$p/environ | grep -qx AAF_FLUID=3'
ok "a bad value left out" '! tr "\000" "\n" < /proc/$p/environ | grep -q "^AAF_BAD="'
ok "what was taken is in the log" 'grep -q "test setting from $H/dvr/analogascention.env: AAF_FLUID=3" $H/aa.log'
$CTL stop > /dev/null 2>&1; sleep 0.3
hd_ok

pkill -f "$H/bin/kestrel-gnd" 2> /dev/null
echo "== $SHELLNAME: $pass passed, $fail failed"
if [ $fail = 0 ]; then rm -rf "$H"; else echo "   (left for a look: $H)"; fi
[ $fail = 0 ]
