# Testing AnalogAscention

AnalogAscention has been developed on one Caddx Ascent VRX Pro and tried by a few testers. Every report from
another box, camera, transmitter or screen helps. This page says where the test builds are, what to try, and
what to send.

## Where the test images are

| Build | Where | Notes |
|---|---|---|
| Public releases (0.1.0-beta1 to beta10; up to beta6 and beta10 marked *Pre-release*) | [Releases](https://github.com/abdukir/AnalogAscention/releases) | the test image `fpvOS-vrxpro-snapshot-<fpvOS commit>-analogascention-<version>.img.xz`, its `SHA256SUMS-image` and `INSTALL-image.txt`; also the fpvOS add-on |
| The newest release, 0.1.0-beta10 (a pre-release) | [`fpvOS-vrxpro-snapshot-fe52988-analogascention-0.1.0-beta10.img.xz`](https://github.com/abdukir/AnalogAscention/releases/download/v0.1.0-beta10/fpvOS-vrxpro-snapshot-fe52988-analogascention-0.1.0-beta10.img.xz) on [its release page](https://github.com/abdukir/AnalogAscention/releases/tag/v0.1.0-beta10) | its session plan: [TESTERS.txt](TESTERS.txt) |
| Test builds between releases (for example 0.1.0-beta4-test1 and -test2, before 0.1.0-beta4) | a private download link from the maintainer | may come with their own session plan |

Install as in [INSTALL.md](INSTALL.md), part A. A spare SD card is best: you can go back to your normal setup by
swapping cards.

Check what you are running: SYSTEM > About (the version), SYSTEM > Radio image (the radio firmware).

## Quick checklist

About 30 minutes on the bench, plus a few flights if you can. Transmitter in pit mode or on low power on the
bench. Note anything odd with the time it happened; a recording or a diagnostic capture is worth more than a
description.

**On the bench**

1. [ ] Boot in HD, then fpvOS's menu > RADIO > Analog Receiver. Note how long until the picture appears.
2. [ ] CHANNEL > Auto search (or OK > AUTO SEARCH). Is your transmitter found, on the right channel?
3. [ ] Picture and OSD: colours, the flight controller's lettering, any flicker, rolling or lines. If you can,
   compare with your usual goggles or receiver on the same transmitter.
4. [ ] Change channels from the panel and back. Does the picture come back at once?
5. [ ] Cover both antennas with your hand for 1 to 3 seconds, then take it away, five times. Expected: NO SIGNAL
   after half a second, and at release the picture back at once, in place and in colour.
6. [ ] Leave the transmitter off for a minute. Expected: black-and-white static and NO SIGNAL, never a false
   picture.
7. [ ] DVR: press REC, record a minute, then DVR > Recordings: play it, pause, seek. A `.csv` reception log should
   sit next to the `.mp4` on the card.
8. [ ] SYSTEM > Back to HD (OK twice). Does HD come back with your air unit?
9. [ ] Optional: SYSTEM > Start-up REMEMBER, switch to analog, power off and on: does it come back in analog?
   Then set ALWAYS HD again.

**In the field**

10. [ ] Fly out in a straight line until the picture breaks up, then back; once behind an obstacle (trees, a
    building). Same quad, power and antennas each time. Record each flight (REC before take-off).
11. [ ] Note where the picture starts to break up and where it is lost, and how that compares with your usual
    receiver if you know it.
12. [ ] At the edge of range, with SIGNAL > Narrow filter AUTO (the default): did the picture hold further than with
    OFF? (On the DMA path, the default from 0.1.0-beta5, AUTO is a tracking filter in the box and the radio's
    filter stays wide; on the standard path it is the radio's narrow filter: a short disturbance, then a softer,
    paler picture, colour back when the signal recovers.)
13. [ ] Optional: SIGNAL > Sample path STANDARD once (0.1.0-beta4's path; the receiver restarts, about 30 s),
    compare, then DMA again. Report a picture or a fallback, SYSTEM > Radio image "(DMA fallback)", that looks
    wrong. (In 0.1.0-beta4 it was the other way round: STANDARD the default, DMA an experiment.)

Do not switch between HD and analog in flight.

## What to send

| What | Where it is | Why |
|---|---|---|
| **Diagnostic capture** | SYSTEM > Diagnostic capture, OK, with the problem on screen. After a few seconds the row says SAVED and names the file: `AnalogAscention_diag_<date>_<time>.zip` in the card's recordings folder (`/media/dvr`, the `dvr` drive in a PC). About 18 MB. | 1 s of the raw radio signal, the receiver's measurements and settings, the end of its log and of the radio bring-up log: the problem can be replayed and fixed without your hardware |
| **Recording and reception log** | `AnalogAscention_<date>_<time>.mp4` and the `.csv` of the same name, same folder | what you saw, and the signal level, lock and antenna use for every field |
| **Receiver log** | `/var/log/analogascention.log` and `/var/log/analogascention.log.prev` (the run before) | what the receiver did and why it lost a lock |
| **Radio bring-up log** | `/var/log/ar8030-boot.log` | when switching between HD and analog went wrong |
| **Start-at-boot log** | `/var/log/analogascention-boot.log` | only with Start-up REMEMBER |
| **Versions** | SYSTEM > About; `cat /etc/fpvos-version`; `sha256sum /lib/firmware/analogascention*.img` | |
| **Your setup** | camera, VTX and power, flight controller and its OSD, antennas on both sides, screen and its mode, NTSC or PAL | transmitters differ, and that is often the cause |

The logs under `/var/log` may not survive a reboot: copy them before you power off, or make a diagnostic capture,
which holds the end of the first two. To copy them over ssh (`<box address>` as in [INSTALL.md](INSTALL.md)):

```sh
scp -O root@<box address>:/var/log/analogascention.log root@<box address>:/var/log/ar8030-boot.log .
```

## How to report

Open an issue on [this repository](https://github.com/abdukir/AnalogAscention/issues/new/choose), not on fpvOS.
The forms ask for the details above:

- **Bug report**: the picture, the menu,
  recording, or the switch between HD and analog.
- **Test report**: results of a test build's sessions.
- **Other hardware**: trying it on hardware other than the VRX Pro.

GitHub takes `.zip` files up to 25 MB; for recordings, a link to a cloud folder is fine.
