# Installing AnalogAscention

AnalogAscention runs on a **Caddx Ascent VRX Pro** with **[fpvOS](https://github.com/gehee/fpvOS)**, the open
system for these receivers. The box keeps its HD mode; analog is a second mode you switch to from the menu.

| Way | For | What you need |
|---|---|---|
| [SD card image](#sd-card-image-recommended) | everyone | a microSD card you can erase |
| [Add-on](#add-on-for-an-fpvos-card-you-already-use) | fpvOS users who want to keep their card | ssh access to the box |
| [fpvOS build with the package](#fpvos-build-with-the-package) | people who build fpvOS | a Buildroot build of fpvOS |

**AnalogAscention and fpvOS.** AnalogAscention is developed in its own repository and goes into fpvOS as a
package. In fpvOS's `next` branch (since 2026-12-18) the analog receiver is built into fpvOS's own program,
kestrel-gnd: RADIO > Receiver switches between HD and ANALOG, with kestrel-gnd's own menu and this project's engine
inside it (gehee/kestrel-gnd#21). The package there (gehee/fpvOS#19) supplies the radio images. The RADIO > Analog
Receiver row that started this project's own receiver (gehee/kestrel-gnd#16) is no longer in `next`. Until an fpvOS
release includes it, this project publishes the SD card image below: it is an older fpvOS snapshot with this
project's own receiver and menu, started with RADIO > Analog Receiver.

## Before you start

- A Caddx Ascent VRX Pro. Other boxes are not supported ([PORTING.md](PORTING.md) says what another board needs).
- A screen or goggles with an HDMI input.
- An analog 5.8 GHz video transmitter to receive. Use pit mode or low power on the bench.
- Your normal antennas on both of the box's ports: analog mode uses both.

## SD card image (recommended)

The image is fpvOS with AnalogAscention built in, made by this project. Everything lives on the SD card: nothing
is written to the box itself, and with the card taken out the box boots its original firmware again.

1. **Download** the image from the [latest release](https://github.com/abdukir/AnalogAscention/releases/latest).
   It is the file named `fpvOS-vrxpro-snapshot-<fpvOS commit>-analogascention-<version>.img.xz` (about 65 MB).
2. **Flash** it to a microSD card with [balenaEtcher](https://etcher.balena.io/): "Flash from file", choose the
   `.img.xz` as it is (no need to unpack it), choose the card, "Flash!". Writing a card erases it, with any fpvOS
   settings and recordings on it: use a spare card if you can.
3. **Insert** the card into the VRX Pro and **power on**. The box comes up in HD, as fpvOS always does. The first
   boot on a new card takes a little longer.
4. **Switch to analog:** fpvOS's menu > RADIO > Analog Receiver, OK. The radio firmware is reloaded, which takes
   about 15 to 20 seconds; then the analog picture appears.
5. **Find your transmitter:** OK opens the channel panel; pick a channel, or AUTO SEARCH to scan all 88.

**Back to HD:** the receiver's menu, SYSTEM > Back to HD, OK twice. Or switch the box off and on.

**Back to your old setup:** take the card out (the box boots its original firmware), put your old card back, or
flash an official fpvOS release.

**Updating:** flash the newer image the same way. To keep your recordings, copy them off the card first.

Notes:

- Optional check of the download: `SHA256SUMS-image` on the release page lists the image's checksum
  (`sha256sum -c SHA256SUMS-image --ignore-missing`).
- The image is a development snapshot of fpvOS, not an official fpvOS release: report problems here, not to fpvOS.
- Air units bound under the stock firmware are picked up again at boot; one bound only under fpvOS needs a new
  bind.
- The image's kernel runs at 1000 timer ticks a second (`CONFIG_HZ_1000`, the only kernel change; it makes
  Display LOW DELAY's delay smaller). The add-on keeps the card's own kernel.

## Add-on for an fpvOS card you already use

For fpvOS 2026.10.beta4 and later on the VRX Pro. It adds four files to the card and changes nothing else.

1. From the [Releases page](https://github.com/abdukir/AnalogAscention/releases), download
   `analogascention-<version>-fpvos-addon.tar.gz` (for 0.1.0-beta10:
   `analogascention-0.1.0-beta10-fpvos-addon.tar.gz`) and, if you like, `SHA256SUMS` to check it.
2. Copy it to the box and unpack it there. `<box address>` is how you reach the box over ssh (see fpvOS's
   documentation); the box has no sftp, so `scp` needs `-O`, and its BusyBox `tar` has no `-z`, so the bundle is
   unpacked through `gunzip`.
   ```sh
   scp -O analogascention-0.1.0-beta10-fpvos-addon.tar.gz root@<box address>:/tmp/
   ssh root@<box address>
   cd /tmp && gunzip -c analogascention-0.1.0-beta10-fpvos-addon.tar.gz | tar xf - && cd analogascention-0.1.0-beta10-fpvos-addon
   sh install-addon.sh
   ```
   `install-addon.sh` copies `analogascention` to `/usr/bin`, `analogascention-ctl` to `/usr/sbin`,
   `S75analogascention` to `/etc/init.d` and the radio image `analogascention.img` to `/lib/firmware`. It then
   checks that the radio config for analog mode can be made from the box's own HD config, and says so. The DMA
   radio images (`analogascention-dmadiv.img`, `analogascention-dmawide.img`, and from 0.1.0-beta10 the pair stream's
   `analogascention-dmafuse.img` for SIGNAL > RECEPTION > Antennas) are installed too when they are in
   the directory; from 0.1.0-beta5 on the add-on carries them, and the receiver then runs the DMA
   path with antenna diversity by default. Without them it runs the standard path.
3. Start analog mode:
   - from fpvOS's menu, RADIO > Analog Receiver, if your fpvOS build has that row (fpvOS's `next` branch from
     2026-11-28 to 2026-12-17, and this project's SD card images);
   - otherwise over ssh: `analogascention-ctl start`.

   **Not for an fpvOS card built from `next` since 2026-12-18.** There, kestrel-gnd has the analog receiver itself
   (RADIO > Receiver) and offers it as soon as `/lib/firmware/analogascention.img` is there. The add-on would put a
   second receiver next to it, and the two are not made to share the radio. On such a card use RADIO > Receiver;
   the fpvOS package already installs the radio images it needs.

Over ssh:

```sh
analogascention-ctl start        # HD stops, the analog radio image is loaded, the receiver starts
analogascention-ctl stop         # back to HD (also: SYSTEM > Back to HD, or a reboot)
analogascention-ctl status       # which mode is running
sh install-addon.sh remove       # removes the four files again (your settings stay in /etc/analogascention.conf)
```

To update, run `install-addon.sh` from a newer add-on bundle (leave analog mode first: it refuses while the
receiver runs).

## fpvOS build with the package

The Buildroot package is in [`packaging/buildroot/analogascention/`](../packaging/buildroot/analogascention). In an
fpvOS tree it takes one directory and two lines (`BR2_PACKAGE_ANALOGASCENTION=y` in the board's defconfig);
fpvOS's `next` branch has it already. Details, including building from a local checkout instead of a release:
[packaging/fpvos/README.md](../packaging/fpvos/README.md). For other Linux systems: [INTEGRATION.md](INTEGRATION.md).

fpvOS's own package has moved on from the copy in this repository: it builds the radio images from Open8030 and the
patches in this project's source (its package `analogascention-radio`), and in `next` the receiver that runs is
kestrel-gnd's, with this project's engine vendored in kestrel-gnd (`third_party/analogascention`).

## Start-up mode

SYSTEM > Start-up decides what the box starts in after power-on:

- **ALWAYS HD** (default): it always starts in HD; analog is one menu row away.
- **REMEMBER**: a box switched off in analog mode starts in analog mode again (about 12 to 13 seconds from power to
  the analog picture, measured once on the test image).

If the box would start in analog mode and you cannot use its menu: over ssh `analogascention-ctl stop`; or with
the card in a PC, delete `/etc/analogascention.mode` on its root partition (or set `startup: 0` in
`/etc/analogascention.conf`).

## If it does not work

| What you see | What to do |
|---|---|
| Analog Receiver does nothing, the box stays in HD | Analog mode refused to start before touching HD (a missing file, or a radio config it could not make). The reason is in `/var/log/analogascention.log`, or run `analogascention-ctl start` over ssh to see it. |
| The box goes back to HD by itself | The radio did not come up with the analog image, or the receiver stopped three times. Send `/var/log/analogascention.log` and `/var/log/ar8030-boot.log` ([TESTING.md](TESTING.md)). |
| NO SIGNAL | Check the channel (CHANNEL tab or the panel) or run AUTO SEARCH. Check the transmitter's power and both antennas. |
| The picture rolls or has no colour | Set CHANNEL > Standard to the camera's system (NTSC or PAL) by hand. |
| Black screen on the monitor | SIGNAL > Resolution and Refresh rate: AUTO. A mode you set is undone after 10 s unless you confirm it. |
| Anything else in the picture | SYSTEM > Diagnostic capture with the problem on screen, then [report it](TESTING.md#how-to-report). |

## Safety

- The analog radio image is only ever loaded into the radio's RAM. Nothing is written to the radio's flash or the
  box's internal memory; everything lives on the SD card.
- HD mode is not changed. Leaving analog mode restarts the normal radio firmware and fpvOS's program as at boot.
- Keep both antennas on. Analog mode only receives, but in HD mode the box also transmits.
- Do not switch modes in flight: the picture is gone for the seconds the switch takes. The fpvOS menu row refuses
  while the aircraft is armed.
