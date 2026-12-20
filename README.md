# AnalogAscention

**Analog FPV on the Caddx Ascent VRX Pro.** A complete analog 5.8 GHz video receiver, running in software on a
digital HD ground station.

[![Latest release](https://img.shields.io/github/v/release/abdukir/AnalogAscention?label=release)](https://github.com/abdukir/AnalogAscention/releases/latest)
[![Build](https://github.com/abdukir/AnalogAscention/actions/workflows/build.yml/badge.svg)](https://github.com/abdukir/AnalogAscention/actions/workflows/build.yml)
[![Licence: GPL v3](https://img.shields.io/badge/licence-GPL--3.0--or--later-blue)](LICENSE)

<p align="center">
  <img src="docs/images/dvr-flight.jpg" width="640"
       alt="An analog FPV picture with the flight controller's OSD, received by AnalogAscention on a Caddx Ascent VRX Pro">
  <br>
  <sub>A frame from a tester's DVR recording: a whoop flown indoors, received on a Caddx Ascent VRX Pro.</sub>
</p>

The Ascent VRX Pro is built for digital HD video. Its radio has no analog receiver. AnalogAscention adds one:
the radio sends its raw samples to the box's processor, and everything an analog receiver chip does is done in
software. You get your analog quads on the same box, the same antennas and the same HDMI screen as your HD ones,
and you switch between HD and analog from the menu.

**It works today.** Testers fly with it. In side-by-side comparisons it performs on par with dedicated analog
receivers, with about **20 ms median glass-to-glass latency**, and both are still improving.

**It is part of [fpvOS](https://github.com/gehee/fpvOS).** AnalogAscention is developed in this repository and goes
into fpvOS as a package. In fpvOS's `next` branch the receiver is built into fpvOS's own program (RADIO > Receiver,
with fpvOS's menu and this project's engine). Until an fpvOS release includes it, you install it with the SD card
image from this page, which has this project's own receiver and menu.

## What it does

- **All analog 5.8 GHz channels**: 88 channels in 11 bands, or any frequency from 4900 to 6000 MHz.
- **Auto search**: scans all 88 channels in about 8 seconds and lists only the ones with a real picture.
- **NTSC and PAL in colour**, detected automatically.
- **Two-antenna diversity**: the better antenna is chosen for every video line.
- **About 20 ms median latency**, glass to glass.
- **Light on the box**: the whole receiver uses about a sixth of the box's processor (the fast decoder, the default
  since 0.1.0-beta8).
- **HDMI output** at your screen's own resolution, 4:3, 16:9 or zoom. The receiver reads what your screen or AR
  glasses support and picks the mode with the least delay by itself.
- **DVR**: H.264 recording to the SD card, with playback on the box.
- **On-screen menu**: channels, picture controls, signal readouts for both antennas.
- **HD stays**: analog is a second mode next to fpvOS's HD mode. Nothing on the box is flashed.
- **USB webcam output** over USB-C (experimental).
- **Analog audio** (experimental, off by default): the decoder is built in but not yet tested with a real
  transmitter's sound.

## Install

You need a **Caddx Ascent VRX Pro**, a microSD card, and a screen or goggles with HDMI input.

1. **Download** the SD card image (`fpvOS-vrxpro-...-analogascention-<version>.img.xz`) from the
   **[latest release](https://github.com/abdukir/AnalogAscention/releases/latest)**.
2. **Flash** it to the microSD card with [balenaEtcher](https://etcher.balena.io/). Select the `.img.xz` file as
   it is, no need to unpack it. Flashing erases the card, so use a spare one.
3. **Insert** the card into the VRX Pro and power it on. It starts in HD mode, as fpvOS always does.
4. **Switch to analog**: open the menu, then RADIO > Analog Receiver. The analog picture appears after about 15
   seconds.
5. **Find your quad**: press OK to open the channel panel, then pick a channel or run AUTO SEARCH.

Back to HD: SYSTEM > Back to HD in the analog menu, or switch the box off and on.

**Nothing is changed on the box itself.** Everything lives on the SD card. Take the card out and the VRX Pro
boots its original firmware again.

Already running fpvOS and want to keep your card? Use the add-on instead:
[docs/INSTALL.md](docs/INSTALL.md#add-on-for-an-fpvos-card-you-already-use).

## How it works

<p align="center">
  <img src="docs/images/signal-chain.svg" width="900"
       alt="Signal chain: two antennas, the radio's receive chains and sample stream, USB, then the software demodulator, sync tracker, colour decoder, display and DVR">
</p>

A small patch to the open radio firmware [Open8030](https://github.com/gehee/Open8030) makes the radio stream its
raw receive samples to the box's processor. The patched firmware is loaded into the radio's memory only while
analog mode runs. The processor then does the receiving:

- **Fast sample stream.** The radio's own DMA hardware reads the samples about 16 million times a second, without
  pauses. That is wide enough for a full-colour picture.
- **Software FM demodulation.** The video is recovered from the samples using their exact timing, then split into
  brightness and colour.
- **Diversity inside the radio.** Before every video line the radio compares both antennas and switches to the
  stronger one during the sync pulse, where a switch cannot be seen.
- **Automatic tuning.** Every transmitter sits slightly off its channel. The receiver follows it and keeps it
  clear of the radio's own blind spot.
- **Weak-signal help.** At the edge of range a narrower filter cuts the noise, a more robust decoder takes over,
  and the sync timing keeps running through short fades instead of losing the picture.
- **Refresh Sync.** The HDMI refresh is locked to the camera's frame rate, so every picture is shown with the
  same short delay and no stutter.
- **Safety net.** Watchdogs restart the receiver if anything stalls. If analog mode cannot run, the box goes back
  to HD by itself.

The full technical description, with measurements, is in [docs/OVERVIEW.md](docs/OVERVIEW.md) and
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

<p align="center">
  <img src="docs/images/ui-channels.png" width="400" alt="The channel panel: 11 bands of 8 channels">
  &nbsp;
  <img src="docs/images/ui-menu-picture.png" width="294" alt="The menu's PICTURE tab">
  <br>
  <sub>The channel panel and the picture menu.</sub>
</p>

## What is next

- Testing analog audio with real transmitters.
- Reports from more screens and AR glasses for the automatic HDMI mode.
- More range at the edge of reception, and lower latency.
- Shipping inside an fpvOS release.

The full list is in [docs/ROADMAP.md](docs/ROADMAP.md). Every release's changes are in the
[changelog](CHANGELOG.md).

## Testing and reporting

Reports from pilots are what moves this project forward.

- **Something does not work?** [Open a bug report](https://github.com/abdukir/AnalogAscention/issues/new/choose).
  The form asks for your setup and a **diagnostic capture**: with the problem on screen, choose SYSTEM >
  Diagnostic capture. It saves one second of the raw radio signal as a `.zip` on the card, so the problem can be
  replayed and fixed without your hardware.
- **Flew with it?** Send a [test report](https://github.com/abdukir/AnalogAscention/issues/new/choose) with your
  DVR recording, also when everything was fine.
- The checklist for testers is [docs/TESTING.md](docs/TESTING.md).

## Contributing

Pull requests are welcome. The short version:

- `main` holds the released code. `develop` holds the next release.
- Start your branch from `develop` (`feature/...` or `fix/...`) and open the pull request against `develop`.
- `make test` and `make apptest` run without a box.

Building, testing and the code style are described in [CONTRIBUTING.md](CONTRIBUTING.md).

## Documentation

| Document | What |
|---|---|
| [docs/INSTALL.md](docs/INSTALL.md) | all ways to install, start-up mode, first aid |
| [docs/FEATURES.md](docs/FEATURES.md) | every menu setting |
| [docs/OVERVIEW.md](docs/OVERVIEW.md) | technical overview: status of each part, how it works, measured results, limits |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | the whole system in detail |
| [docs/HARDWARE.md](docs/HARDWARE.md) | the AR8030 radio as this project uses it |
| [docs/DIVERSITY.md](docs/DIVERSITY.md) | two-antenna reception |
| [docs/LATENCY.md](docs/LATENCY.md) | latency, stage by stage |
| [docs/README.md](docs/README.md) | index of all documentation |

## Credits and licence

AnalogAscention is free software under the **GNU General Public License v3.0 or later** ([LICENSE](LICENSE)).
Third-party parts and their licences: [docs/THIRD_PARTY.md](docs/THIRD_PARTY.md).

It stands on other people's open work:

- [Open8030](https://github.com/gehee/Open8030), the open radio firmware for the AR8030;
- [ar_libre](https://github.com/gehee/ar_libre), the open AR8030 host driver and client library;
- [fpvOS](https://github.com/gehee/fpvOS) and [kestrel-gnd](https://github.com/gehee/kestrel-gnd), the open system
  and HD receiver it runs next to;
- [stb_truetype](https://github.com/nothings/stb) by Sean Barrett, and the
  [Chakra Petch](https://fonts.google.com/specimen/Chakra+Petch) font.

Thanks to everyone who tests, reports and sends fixes.

Caddx, Ascent, Artosyn and the other product names are names of their owners; this project is not affiliated with
them.
