# AnalogAscention on fpvOS

**Where fpvOS is now (2026-12-18).** Much of this page describes how this project's own receiver was put into fpvOS,
and how this project's SD card image is still built (on fpvOS `fe52988`). fpvOS's `next` branch has since taken a
different shape:

- The receiver in `next` is **kestrel-gnd's own**: gehee/kestrel-gnd#21 vendors this project's engine
  (`engine/` into kestrel-gnd's `third_party/analogascention`) and gives it kestrel-gnd's menu: RADIO > Receiver
  switches between HD and ANALOG in place. kestrel-gnd does what `analogascention-ctl` does (the radio reload, the
  governors, the interrupts, the firmware path) itself, in `analog/analog_system.cpp`, and offers ANALOG when
  `/lib/firmware/analogascention.img` (or `-dmadiv.img`), `/lib/firmware/bb_config_gnd_open8030.json` and
  `/ar8030soc/bb_only.sh` are there.
- The **launcher row** of section 3 (RADIO > Analog Receiver, gehee/kestrel-gnd#16) is gone from `next`: #21 removed
  it. `kestrel-gnd-analog-receiver-row.patch` and `PR-kestrel.md` are kept for this project's own image only.
- fpvOS's **package** is fpvOS's own now (`br-external/package/analogascention` and `analogascention-radio`): it
  takes the release's source tarball, builds the three radio images from Open8030 at the commit `firmware/build.sh`
  pins plus this project's patches, and checks each against its `firmware/*.img.sha256`. It no longer matches
  `../buildroot/analogascention/` (which downloads the prebuilt images) or what `fpvos-pr.sh` makes. A new release
  there is the version line and the tarball's hash.
- What that build relies on, so keep it stable: the image names (`analogascention.img`, `analogascention-dmadiv.img`,
  `analogascention-dmawide.img`), the patch names (`firmware/open8030-analog*.patch`), the line
  `commit=<Open8030 commit>` in `firmware/build.sh`, the `firmware/*.img.sha256` names, and the engine's API
  (`engine/aa_engine.h`: additions only).
- `install-addon.sh` is not for a card built from `next` since 2026-12-18: it would put a second receiver next to
  kestrel-gnd's (`docs/INSTALL.md`).

| File | What |
|---|---|
| `analogascention-ctl` | the mode switch: `start` (HD to analog), `stop` (back to HD), `status` |
| `S75analogascention` | init script for the start-up mode (the receiver's SYSTEM > Start-up: REMEMBER) |
| `install-addon.sh` | puts everything onto an fpvOS card that is already running |
| `kestrel-gnd-analog-receiver-row.patch` | a launcher row, RADIO > Analog Receiver, for fpvOS's own program kestrel-gnd (a `git format-patch` commit); merged as gehee/kestrel-gnd#16, removed again in `next` by #21: this project's own image only |
| `desktest.sh` | a test of the three scripts on a PC, against a fake fpvOS |
| `fpvos-pr.sh` | makes the fpvOS pull request's branch in a clone of fpvOS (the package, the defconfig line); used for the first pull request, gehee/fpvOS#19 (fpvOS's package has diverged since: see above) |
| `PR-fpvos.md`, `PR-kestrel.md` | the texts of the two first pull requests (gehee/fpvOS#19, gehee/kestrel-gnd#16) |
| `BOX-TESTS.md`, `boxtest.sh` | the tests that need the box, for one sitting, and the script for the scriptable part |

The Buildroot package is in `../buildroot/analogascention/`. Everything here is written for fpvOS on the Caddx
Ascent VRX Pro: its init scripts `S12splash`, `S60ar8030` and `S70kestrel`, and its radio bring-up
`/ar8030soc/bb_only.sh`. Another system needs its own version of those few places (`docs/PORTING.md`).

## 1. In an fpvOS build

fpvOS (https://github.com/gehee/fpvOS, branch `main`, GPL-3.0) is a Buildroot external tree (`br-external/`, name
`FPVOS`) whose `external.mk` already includes every `package/*/*.mk`; its board defconfigs choose the packages.
kestrel-gnd is its own repository, built at the commit `br-external/package/kestrel/kestrel.mk` pins
(`KESTREL_PIN`); a change on screen is a pull request to kestrel-gnd, then a one-line pin move in fpvOS (fpvOS's
`CONTRIBUTING.md`). Adding the package takes one directory and two lines (`fpvos-pr.sh` does exactly this, as two
commits):

1. Copy `packaging/buildroot/analogascention/` to `br-external/package/analogascention/`.
2. In `br-external/Config.in`, next to the other `source` lines:

   ```
   source "$BR2_EXTERNAL_FPVOS_PATH/package/analogascention/Config.in"
   ```

3. In `br-external/configs/ascentvrxpro_defconfig`:

   ```
   BR2_PACKAGE_ANALOGASCENTION=y
   ```

The VRX Pro's defconfig already has `BR2_PACKAGE_ROCKCHIP_MPP=y`, so the receiver is built with recording and
playback (linked against `librockchip_mpp.so.1`); without MPP it is built static, without them.

### Where the source comes from

The package downloads three assets of its release (`ANALOGASCENTION_VERSION`, e.g. `v0.1.0-beta4`) of
https://github.com/abdukir/AnalogAscention: the source (`analogascention-0.1.0-beta4.tar.gz`, made by `git archive`),
the radio image (`analogascention.img`, the standard path's) and its DMA-stream variants:
`analogascention-dmadiv.img` (stream mode 59 with antenna diversity, the default sample path from the release
after 0.1.0-beta4 on; set `ANALOGASCENTION_NO_DMADIV=y` for an older release, which does not have it) and
`analogascention-dmawide.img` (mode 43; beta4 had the older `analogascention-dmastream.img`, which it replaces). The
radio images are not in git because they are built with Open8030's own RISC-V toolchain, see `firmware/README.md`.
All of them are checked against `analogascention.hash`.

### Which sample path runs

`analogascention-ctl start` runs the DMA path unless something asks for the standard path: `AA_SAMPLE_PATH=cpu` in
the environment or a test-settings file, or `sample_path: 0` in a settings file of version 8 or newer (older files
held 0 for everybody, so it is read as DMA there). It loads the first DMA image it finds (dmadiv, dmawide,
dmastream), else the standard image, and tells the receiver which path it loaded (`AA_PATH_LOADED`). The fallback:
when the receiver ends with exit 5 (the DMA stream did not start) or two DMA runs in a row fail within 5 minutes
each, the supervisor runs `analogascention-ctl fallback`, which reloads the radio with the standard image (no HD in
between) and marks `/run/analogascention/fallback`; the standard path stays until `stop` or `restart` (the menu's
Sample path row) and is shown in MENU > INFO as "(DMA fallback)". `desktest.sh` sections 27 and 28 check all of
this against the fake fpvOS.
A later release changes the version line and the hash file only.

The hashes are in `analogascention.hash` (the tarball's since the release, `docs/RELEASING.md` part 3). To build
a local checkout instead of the release:

```sh
cd /path/to/AnalogAscention && firmware/build.sh      # the radio image, into firmware/
# in the Buildroot output directory (or the file BR2_PACKAGE_OVERRIDE_FILE names):
echo 'ANALOGASCENTION_OVERRIDE_SRCDIR = /path/to/AnalogAscention' >> local.mk
```

The install step stops with a message if the checkout has no `firmware/analogascention.img`. The DMA-stream variant
is installed only if the checkout has `firmware/analogascention-dmawide.img` (`firmware/README.md`, "Build it").

### In any other Buildroot system

A `BR2_EXTERNAL` of its own does it, three small files next to `package/analogascention/`:

```
external.desc:  name: ANALOGASCENTION
Config.in:      source "$BR2_EXTERNAL_ANALOGASCENTION_PATH/package/analogascention/Config.in"
external.mk:    include $(sort $(wildcard $(BR2_EXTERNAL_ANALOGASCENTION_PATH)/package/*/*.mk))
```

then `make BR2_EXTERNAL=/path/to/that/dir menuconfig` (External options > analogascention). The control and init
scripts still assume fpvOS's init scripts.

### What the package installs

| Path | From |
|---|---|
| `/usr/bin/analogascention` | the reference application (`make`, board file `BR2_PACKAGE_ANALOGASCENTION_BOARD`, default `ascent_vrx_pro`) |
| `/usr/sbin/analogascention-ctl` | `packaging/fpvos/analogascention-ctl` |
| `/etc/init.d/S75analogascention` | `packaging/fpvos/S75analogascention` (with BusyBox or SysV init) |
| `/lib/firmware/analogascention.img` | the radio image (source tree, or the release asset) |
| `/lib/firmware/analogascention-dmawide.img` | its 16 MHz DMA-stream variant (the release asset, or the source tree if built there; `install-addon.sh` installs it when the bundle has it) |

No radio config: it is made on the box at each start (section 5); its source,
`/lib/firmware/bb_config_gnd_open8030.json`, comes with fpvOS's `open8030` package.

`LICENSE` is GPL-3.0-or-later, `LICENSE_FILES` is `LICENSE` (checked by `legal-info`).

### What has been checked

With Buildroot 2025.11.3 (the version fpvOS pins), Bootlin's aarch64 glibc toolchain, Cortex-A55, BusyBox init;
only this package and what it depends on were built (`make analogascention`), not a whole image (2026-11-26):

| Build | Result |
|---|---|
| fpvOS's `analogascention` branch (made by `fpvos-pr.sh` from fpvOS `fe52988`, 2026-11-28), with MPP, local checkout; and `make ascentvrxpro_defconfig` there | builds `libdrm`, `rockchip-mpp`, then the receiver: dynamic, `NEEDED librockchip_mpp.so.1`; the four files installed, no radio config |
| in an external tree of its own, without MPP, local checkout (`ANALOGASCENTION_OVERRIDE_SRCDIR`) | builds; static aarch64 binary; the four files installed; image SHA-256 as built (`04095dd7...` then; the current image is `bec5f9a9...`, see the download row) |
| in its own external tree next to fpvOS's (for `rockchip-mpp`), with MPP | as the first row; built with `-DAA_DVR -I.../staging/usr/include/rockchip` |
| download (a local web server standing in for the release: both assets fetched from `ANALOGASCENTION_SITE`) | the image's hash is checked (`analogascention.img: OK`), the tarball is let through; builds and installs as above; licence files hashed by `legal-info` |
| `utils/check-package` | no findings besides "file does not need to be executable" (the copies came from a Windows drive) |
| `make analogascention-legal-info` | `GPL-3.0-or-later`, `LICENSE` hash checked |

Not checked: a complete fpvOS image built with the package (its own toolchain, kernel and the rest), and that
image on a box. (fpvOS's checkout on Windows has CRLF line ends, which Buildroot rejects in `external.desc`; the
copy used here had them converted. A checkout on Linux has none.)

## 2. Onto a card that is already running

Copy the four files to the box (`build/analogascention`, `packaging/fpvos/analogascention-ctl`,
`packaging/fpvos/S75analogascention`, `firmware/analogascention.img`) next to `install-addon.sh`, or the whole
repository after `make` and `firmware/build.sh`, then on the box:

```sh
sh install-addon.sh              # into /usr/bin, /usr/sbin, /etc/init.d, /lib/firmware; checks the radio config
sh install-addon.sh remove       # takes it all away again (the receiver's settings stay)
```

It refuses while the analog receiver runs, and writes each file under a temporary name first, so a full card or a
pulled cable leaves the old file rather than half a new one.

## 3. The launcher row in kestrel-gnd

Merged as gehee/kestrel-gnd#16 and removed from fpvOS's `next` by gehee/kestrel-gnd#21, which builds the receiver
into kestrel-gnd instead (see the top of this page). What follows describes the row as this project's own image
still has it.

`kestrel-gnd-analog-receiver-row.patch` (one commit, against kestrel-gnd `73df162`, the commit fpvOS pins on
2026-11-28; 39 added lines in four files; rebased from `3bd50d1`, where it had item id 17, which Link Profile has
taken since: now 18) adds one action row, RADIO > Analog Receiver, right after VRX Radio Firmware, linked or not. The row is
listed only when `/usr/sbin/analogascention-ctl` is installed (checked once per kestrel-gnd start). Enter runs

```sh
setsid /usr/sbin/analogascention-ctl start </dev/null >/dev/null 2>&1 &
```

through kestrel's own `run_shell` (no descriptors handed down, no signal blocked), and does not wait for it: the
script stops kestrel-gnd itself (`S70kestrel stop`, SIGINT and after 6 s SIGKILL), so it must outlive kestrel-gnd,
and kestrel-gnd must not be sitting in a wait under its menu lock when the SIGINT comes. Like DVR > Format, the row
refuses while the aircraft is armed ("DISARM FIRST") and while recording ("STOP RECORDING FIRST"); otherwise the
row says STARTING until kestrel-gnd is stopped.

Where it goes: a pull request to kestrel-gnd (`PR-kestrel.md`), as fpvOS's rules ask for anything on screen;
fpvOS then takes it by moving its pin. For a test image before that: `git am` it in a kestrel-gnd checkout and
build fpvOS with `KESTREL_OVERRIDE_SRCDIR` pointing there (`BOX-TESTS.md`).

Checked: it applies to `73df162`, and the two changed source files compile (`g++ -std=c++17 -fsyntax-only -Wall`,
on a PC, without warnings from the new lines). Not checked: a build for the box, the row on screen, Enter on the
box. If `analogascention-ctl start` fails before it touches HD (a missing file), kestrel-gnd keeps running and the
row keeps saying STARTING; the reason is in what `analogascention-ctl start` prints when run by hand. The patch
does not touch kestrel's other menu front end (`hud/lvgl`).

## 4. Start-up mode

The receiver's menu has SYSTEM > Start-up: ALWAYS HD (the default) or REMEMBER, kept as `startup: 0` / `startup: 1`
in `/etc/analogascention.conf`. `analogascention-ctl` keeps a marker, `/etc/analogascention.mode` (one line,
`analog`): written once analog mode has come up (to a temporary file, then renamed over the marker, then `sync`),
removed by `stop`. A power cut while in analog mode leaves it there; leaving analog mode removes it.

`S75analogascention` runs after `S60ar8030` (radio bring-up, in the background) and `S70kestrel` (which waits for
the radio in the background). With `startup: 1` and the marker present, it removes the marker and starts
`analogascention-ctl start` in the background; otherwise it does nothing and the box comes up in HD as always. Its
`stop` does nothing, so an orderly reboot keeps the mode in use.

Why it cannot leave the box without HD:

- No receiver, image, config or bring-up script: `start` notices before it touches HD and stays in HD.
- The radio does not come up with the analog image (`bb_only.sh` fails, or the driver reports another image):
  `start` goes back to HD at once.
- The receiver dies three times within 10 s each: the supervisor goes back to HD.
- The marker is taken away before the switch and written again only after the radio is up with the analog image,
  so a boot that dies in analog mode (power cut, hang during the switch) is followed by a boot in HD.
- Not covered: a receiver that runs but shows nothing usable (no display, keys not working). Then the box would
  come up in analog mode again at the next boot. The ways out: the receiver's SYSTEM > Back to HD if its menu
  can be seen; over ssh, `analogascention-ctl stop`; or, with the card in a PC, deleting `/etc/analogascention.mode`
  (or setting `startup: 0` in `/etc/analogascention.conf`) on its root partition.

The time to a picture at boot: HD's radio bring-up runs first (S60), `bb_only.sh` makes the analog one wait for it
(a lock), then loads the analog image, so expect it later than HD's. Not measured.

## 5. What analogascention-ctl does

`start`, as one locked step (a `stop` during a `start` waits for it):

1. Checks the files and makes the radio config (below); a missing file or a config that cannot be made stops it
   here, with HD untouched and the reason in its output and in `/var/log/analogascention.log`.
2. Stops kestrel-gnd (`S70kestrel stop`) and the splash (`S12splash stop`), and waits for kestrel-gnd to be gone
   (the radio's driver can only be reloaded once nothing holds it).
3. Saves the firmware loader's extra directory (`/sys/module/firmware_class/parameters/path`) and sets it to
   `/run/analogascention/fw`.
4. Runs `BB_FW=analogascention.img BB_CFG=analogascention.json /ar8030soc/bb_only.sh` and checks that the driver now
   holds that image; if not, back to HD.
5. Saves and sets the CPU governors (`performance`) and the interrupt affinities: the radio's USB (the host controller of the
   bus the radio is on, found in sysfs at each start: the two EHCI buses are not numbered the same way at every
   boot; and `dwc3`) to core 3, or to core 2 when a DMA radio image is loaded (the path actually loaded: after a
   fallback to the standard path it is core 3 again; `AA_RADIO_IRQ_MASK`: another core mask); the memory card, 2D engine and video codec (`dw-mci`, `rga2`, `rkvenc`, `rkvdec`, `vepu`,
   `vdpu`) to core 1. Each value is saved once, before it is first changed, so a second `start` cannot record
   `performance` as the original.
6. Starts the supervisor (in a session of its own, without the lock), which runs the receiver and restarts it.
7. Writes the start-up marker.

`stop` stops the supervisor and then the receiver (SIGTERM, after 3 s SIGKILL, and waits until it is gone), writes
back every saved governor, interrupt affinity and the firmware path, removes the saved state, the made config and
the marker, then
`S60ar8030 restart` (the normal radio firmware, as at boot) and `S70kestrel start`.

### The radio config

The radio driver uploads a JSON config with the image. Its content is the radio vendor's, so it is not shipped
(`docs/THIRD_PARTY.md`): `start` makes it each time from the box's own HD config,
`/lib/firmware/bb_config_gnd_open8030.json` (fpvOS's), into `/run/analogascention/fw/analogascention.json`:

- The one `"freq"` list (the channel catalogue, perhaps over many lines) becomes `[5737000]`, the frequency the
  receiver starts on (5740 MHz less its 3 MHz LO offset; it retunes by itself afterwards). Nothing else is changed.
  BusyBox `awk`, `sed`, `tr`, `grep` and `wc` are all it needs (fpvOS has `jq`, but this does not rely on it).
- It refuses, and the box stays in HD, when the file is missing or empty, has no `"freq"` or more than one, or its
  `"freq"` is not a list of numbers (a cut-off file, strings in the list).
- Then it checks the result independently of how it was made: with all whitespace removed from both files and both
  lists emptied, the two must be the same text, and the new list must be exactly `[5737000]`; and it must fit the
  16 KiB the radio image keeps for its config. Otherwise it refuses too.
- The kernel's firmware loader looks for both names (`request_firmware` in the arlink driver) first in its one extra
  directory, then in `/lib/firmware`; so `/run/analogascention/fw` holds the made config and, if the image is not in
  `/lib/firmware` (`AA_FWDIR`), a link to it. `stop` removes the directory and puts the loader's directory back.

`analogascention-ctl config` makes it and says whether that works (`install-addon.sh` asks it after installing);
`analogascention-ctl config FILE` keeps the result in FILE.

Checked on a PC with BusyBox 1.36 against the copy of fpvOS 2026.10.beta4's file taken from the box on 2026-11-24:
the result is the same JSON as the config used on the box until now (the former `firmware/analogascention.json`),
and so are the results from that file written again on one line, with indent 2, and with tabs and CRLF line ends;
written with indent 4 it is refused as larger than 16 KiB (as it would be for HD); copies with two `"freq"`, none,
a string for it, strings in it, or cut off in the list are refused.

For development, `AA_CFG=<name>` uses a ready-made config `<name>` from `AA_FWDIR` instead (as before: the
loader's directory is then `AA_FWDIR`), and `AA_CFG_SRC` names another HD config to start from.

Both run in a session of their own (`setsid`), with stdin, stdout and stderr not the caller's; the caller waits for
the result and gets its output and exit status. That is what lets the receiver's menu run `stop` (which kills the
receiver), and kestrel-gnd's row run `start` (which stops kestrel-gnd): the caller dying halfway cannot leave the
box half switched, and nothing started from the script (the receiver, kestrel-gnd, the radio bring-up) holds the
script's lock or the caller's terminal.

State lives in `/run/analogascention` (`/run` is a tmpfs in Buildroot's init skeleton, so a power cut or reboot
clears it; a stale pid file is never trusted: a pid counts only if its command line still is the receiver's or the
supervisor's). Logs: `/var/log/analogascention.log` (the receiver; `.prev` the run before),
`/var/log/ar8030-boot.log` (the radio bring-up), `/var/log/analogascention-boot.log` (the start at boot).

### Kernel timer tick

The VRX Pro's stock kernel config has 300 timer ticks a second (`CONFIG_HZ=300`). The receiver's three workers
share cores 1 and 2, and a worker that becomes runnable behind another waits until a tick ends the other's slice:
steps of 3.3 ms, about twice a second for each worker. Display LOW DELAY has to leave room for the longest of
them. `fpvos-pr.sh` therefore adds a third commit that sets `CONFIG_HZ_1000=y` in the VRX Pro's `linux.fragment`
(nothing else: no boot argument, no device tree change, no preemption model change, stock CPU clock and voltages).
Measured on a VRX Pro, mode 59 (DMA, Antenna AUTO), Display LOW DELAY, 60 - 190 s runs, 0 dropped frames in all:

| kernel | radio's USB interrupt | LOW DELAY margin | capture to HDMI, median | core 3 idle |
|---|---|---|---|---|
| 300 Hz (stock) | core 3 | 8.85 ms | 11.0 ms | 4 - 5 % |
| 1000 Hz | core 3 | 6.15 ms | 8.8 ms | 4 % |
| 1000 Hz | core 2 | 3.3 - 3.45 ms | 5.3 - 5.5 ms | 10 % |

Total CPU is the same within 3 % (the two kernels account time by sampling at the tick, so their figures are not
directly comparable). A card set up with `install-addon.sh` keeps the kernel it has: there the interrupt's
placement helps the reader's core, and LOW DELAY keeps the larger margin (it measures the margin itself).
The kernel and its modules (`rtl8xxxu`, `panfrost`, `gpu-sched`, `drm_shmem_helper` and the out-of-tree
`arlink.ko`) are one set: Buildroot builds them together, never mix them by hand.

## 6. Tests

`bash packaging/fpvos/desktest.sh ash` (and `dash`) runs the three scripts on a PC against a fake fpvOS: fake
sysfs, interrupt files and init scripts, a fake radio bring-up and a fake receiver, all in a temporary directory.
It needs `busybox`, `flock` and `pgrep`. 24 scenarios, 278 checks; on 2026-11-28 all passed under BusyBox 1.36
ash and under dash:

1. start and stop from a shell; 2. Back to HD from the receiver's own menu (`system("... &")`); 3. the same with
the caller blocked in `system()`; 4. a receiver that dies three times; 5. a missing radio image (HD untouched);
6. a radio that does not come up with the analog image; 7. start twice; 8. stop during a slow start; 9. the
caller of start killed halfway; 10. stop when nothing runs; 11. stale pid files naming other processes; 12. the
start-up script with each combination of setting and marker, with a missing image and with a missing HD config;
13. install-addon.sh into a staging root (with and without the box's HD config; an old `analogascention.json`
removed) and `remove`; 14. a receiver left without its supervisor; 15. an empty firmware path; 16. the radio
config made from a made-up HD config shaped like fpvOS's (the real one is the vendor's and not in the repository),
compared byte for byte with the expected result, and found by the fake firmware loader together with the image;
17. the HD config missing; 18. six broken HD configs (two `"freq"`, none, a string, cut off, a string in the list,
empty); 19. the same config on one line, and with tabs and CRLF; 20. a config maker that changes more than the
list (caught by the check); 21. a ready-made config through `AA_CFG`; 22. a start and a stop from a real-time
caller (a fake `chrt` reporting SCHED_FIFO, as kestrel-gnd's menu thread hands on): the script resets itself to
the normal class and all cores before it stops or starts anything, and logs it; 23. the same with a `chrt` that
refuses (the switch works, the log says so); 24. a normal caller (nothing changed, nothing logged).

Each checks what the scripts leave behind: governors, interrupt affinities and firmware path restored, no saved
state or made config, no supervisor, no leaked lock descriptor in the receiver, kestrel-gnd or the radio bring-up.
Every refused start is checked to have left HD untouched and written its reason into the log.

Still to be done on a box: `BOX-TESTS.md`, planned for one sitting (part A on the owner's card without a reboot,
with `boxtest.sh` for what a script can check; part B on a second SD card with a complete fpvOS test image: the
launcher row, the start-up mode across reboots and power cuts). Nothing of it has run on a box yet in this form.
