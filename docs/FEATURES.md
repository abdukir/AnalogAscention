# Features and menu reference

Every setting in the receiver's menu, what it does and what it starts at. The descriptions follow the help line the
receiver shows under each row (`ui/ui.c`); the defaults and ranges come from `ui/settings.c`. This page describes
0.1.0-beta4. Rows that are new since 0.1.0-beta3 are marked *new*.

On `main` (not in a release yet) a few rows differ: Sample path is DMA by default (the DMA path with antenna
diversity; STANDARD is the fallback), Refresh Sync is AUTO by default (on where the screen's EDID allows it; the
output mode is chosen from the screen's EDID, 0.1.0-beta7), Display has LOW DELAY (experimental), and
SIGNAL has Audio and PICTURE has DMA detail (both shown with Sample path DMA). The rows below say so where they
differ; [ROADMAP.md](ROADMAP.md) has the details.

Settings are kept on the card in `/etc/analogascention.conf` (one `key: value` line each; the *Key* column). They
are saved a moment after each change and survive a power cut. A key missing from the file takes its default.

- [Keys](#keys)
- [Basic and advanced menu](#basic-and-advanced-menu)
- [CHANNEL](#channel)
- [PICTURE](#picture)
- [SIGNAL](#signal)
- [DVR](#dvr)
- [SYSTEM](#system)
- [What is always on](#what-is-always-on-no-menu-row)

## Keys

The Caddx Ascent VRX Pro has seven front keys: UP, DOWN, LEFT, RIGHT, OK, ESC and REC.

| Where | Key | Does |
|---|---|---|
| Live picture | OK | opens the channel panel (88 channels, AUTO SEARCH, FREQUENCY, MENU) |
| Live picture | ESC | shows the channel banner |
| Anywhere | ESC held for 10 s | **safe HDMI output**, for a screen that stays dark: Refresh Sync OFF, Display TEAR-FREE, and 1280x720 at 60 Hz (else 59.94 / 50 Hz, 720x480, 640x480, automatic: the first the screen lists). Kept in the settings; change them back in the menu. Needs no picture: hold the key and count to ten |
| Live picture | REC | starts or stops a recording (also from the panel and the menu) |
| Live picture | arrows | nothing, on purpose: a bumped key never changes the channel in flight |
| Channel panel | arrows, OK | move, tune the channel under the cursor; ESC closes the panel |
| Menu | LEFT / RIGHT | tabs |
| Menu | UP / DOWN, OK | rows; OK edits a row, UP / DOWN change it, OK keeps, ESC undoes |
| Menu, editing a number | LEFT / RIGHT, held UP / DOWN | the row's big step (for example 10 for Brightness) |
| Playing a recording | OK, LEFT / RIGHT, UP / DOWN, ESC | pause, 10 s back / forward, 60 s back / forward, stop |

When the menu opens, the cursor is never left on a row where a single OK would change the picture or the channel
(Auto search, Reset picture, the presets).

## Basic and advanced menu

*On `develop`, after 0.1.0-beta9.* The menu starts with the everyday rows only. **SYSTEM > Advanced settings** (OFF,
ON; default OFF; key `advanced_settings`) shows every row below: the radio, decoder and picture fine-tuning and the
test tools, in the same places as before. Hiding a row changes nothing about it: a hidden setting keeps its value
and keeps acting (a Fade hold or a Gamma set before still applies), and Reset picture still resets every picture
row, hidden ones included. A settings file without the key (0.1.0-beta9 and older) starts with Advanced settings OFF
and keeps all its values.

| Tab | Rows of the basic menu (Advanced settings OFF) |
|---|---|
| CHANNEL | Band, Channel, Frequency, *SEARCH* Auto search, Search bands, *VIDEO* Standard |
| PICTURE | Brightness, Contrast, Saturation, Sharpness, *SCREEN* Aspect, Mirror, Flip, *PRESETS* Goggle look, Reset picture |
| SIGNAL | *ON SCREEN* Banner, Signal readout, Without signal, *OUTPUT* Display, Resolution, Refresh rate, Signal details |
| DVR | Record, Recordings, Quality, When signal is lost, Space left, Recording mark |
| SYSTEM | Back to HD, Start-up, Menu side, Advanced settings, *INFO* About, Temperature |

Every other row is an advanced row: Fine tune; Hue, Gamma, Black level, White level, Highlights, Colour temp, Tint,
Level colour fix (ON by default: it works hidden), DMA detail, Noise reduction, Colour, Negative, Field display, Preset
slot, Save to slot, Load slot; Antenna, Gain, HDMI test, Refresh Sync, the whole RECEPTION section (Diversity, Antennas,
Weak signal assist, Narrow filter, Fade hold, Audio, Sample path); Format, Reception log; Look, Debug log, USB video,
Diagnostic capture, Radio image, Screen. A section header with no row left under it is hidden too (SIGNAL's
RECEPTION). The rows' own conditions still apply in both menus (Antenna only with a radio that can hold one, Hue
only off PAL, and so on). The safe HDMI output (ESC held for 10 s) works the same in both.

## CHANNEL

| Row | Choices or range | Default | Key | What it does |
|---|---|---|---|---|
| Band | A, B, E, F, R, L, D, U, O, H, X | F | `band` | The band of the channel you watch; changing it keeps the channel number. |
| Channel | 1 to 8 | 1 | `channel` | Channel 1 to 8 in the band; the picture follows as you step. |
| Frequency | 4900 to 6000 MHz, 1 MHz steps | 5740 MHz | `frequency_mhz` | Any frequency; while editing, LEFT and RIGHT jump 10 MHz. |
| Fine tune | AUTO, -3 to +3 MHz | AUTO | `fine_tune` | AUTO follows a transmitter that is a little off its channel; or set the offset by hand. |
| *SEARCH* | | | | |
| Auto search | action | | | Checks every channel and lists the ones that show a picture. |
| Search bands | ALL 88, COMMON 48 | ALL 88 | `search_bands` | ALL checks 88 channels; COMMON only bands A, B, E, F, R and L. |
| *VIDEO* | | | | |
| Standard | AUTO, NTSC, PAL | AUTO | `standard` | AUTO detects NTSC or PAL from the camera; set it by hand if the picture rolls. |

The channel table has 11 bands of 8 channels: A (Boscam A), B (Boscam B), E (Boscam E), F (Fatshark), R (Raceband),
L (Lowrace), D (Low 2), U, O, H and X (extended bands, X from 4990 MHz). The channel panel shows it as a grid; the
channels the last search found are underlined.

## PICTURE

All picture controls work in the decoder's tables and per-line constants: they cost no time per pixel, add no delay,
and recordings get them too. With every row at its default the picture is the TV standard's decode and nothing
else ([COLOUR.md](COLOUR.md)).

| Row | Choices or range | Default | Key | What it does |
|---|---|---|---|---|
| Brightness | -100 to +100 | 0 | `brightness_levels` | Lifts or lowers the picture; 0 is the camera's own. |
| Contrast | 0 to 300 % | 100 % | `contrast_pct` | Stretches or squeezes dark to light, and the colour with it. |
| Saturation | 0 to 400 % | 100 % | `saturation_pct` | How strong the colours are: 100 % is what the camera sends, 0 % is black and white. |
| Hue | -180 to +180 degrees | 0 | `hue_deg` | Turns all colours; 0 follows the colour burst. NTSC only: hidden while a PAL picture is locked. |
| Gamma | 0.30 to 3.00 | 1.00 | `gamma` | Above 1.00 lighter mid-tones, below darker; black and white stay where they are. |
| Black level | AUTO, -5.0 to +20.0 IRE | AUTO | `black_level` | The camera's black: AUTO is 7.5 IRE on NTSC, 0 on PAL. Lower it if shadows look crushed. |
| White level *new* | 50 to 150 IRE | 100 IRE | `white_level_ire` | The level shown as white. Higher if bright parts blow out. |
| Highlights | CUT AT 100, ROLL OFF, STRONG | ROLL OFF | `highlights` | Above white: ROLL OFF keeps detail in bright parts and OSD text, CUT AT 100 clips them. |
| Colour temp *new* | -50 to +50 | 0 | `colour_temp` | White balance: minus warmer (amber), plus cooler (blue). |
| Tint *new* | -50 to +50 | 0 | `tint` | White balance: minus greener, plus more magenta. |
| Level colour fix *new* | OFF, ON | ON (on `develop`; OFF up to 0.1.0-beta9) | `level_colour_fix` | Corrects the colour the radio loses and turns in bright parts (pale or pink walls), NTSC and PAL, in the fast decoder (the default one; the classic decoder no longer takes the row). ON is the model refitted on a known test source; it fades out on a weak signal, so a noisy picture gets no extra colour noise. An advanced row. Settings version 10: a card's OFF from beta9 or older (the default then) becomes ON; a card set to OFF on this version stays OFF. [COLOUR.md](COLOUR.md#the-picture-tab) |
| Sharpness | OFF, LOW, MEDIUM, HIGH, PEAK 1 to 4 | MEDIUM | `sharpness` | Sharpens edges; PEAK 1 to 4 boost them further and show more noise. |
| Noise reduction | OFF, ON | ON | `noise_reduction` | Smooths the grain of a weak picture at the cost of some detail. |
| Colour | OFF, ON | ON | `colour` | OFF shows black and white, which can look cleaner on a weak signal. |
| *SCREEN* | | | | |
| Aspect | 4:3, 16:9, ZOOM | 4:3 | `aspect` | 4:3 shows the picture undistorted with bars at the sides; 16:9 stretches it to fill the screen; ZOOM fills the screen and cuts off top and bottom. |
| Mirror | OFF, ON | OFF | `mirror` | Swaps left and right, for a camera that is mounted mirrored. |
| Flip | OFF, ON | OFF | `flip` | Turns the picture upside down. |
| Negative | OFF, ON | OFF | `negative` | Swaps light and dark. |
| Field display *new* | STEADY, STEADY OSD, STEADY PICTURE | STEADY | `field_display` | STEADY keeps picture and OSD still (the newest field woven with the one before, no added delay). STEADY OSD / STEADY PICTURE show one field at a time. |
| *PRESETS* | | | | |
| Preset slot | 1, 2, 3 | 1 | `picture_slot` | Which of the three presets Save and Load use. |
| Save to slot | action | | | Keeps Brightness ... Colour in the chosen slot, for this camera or this light. |
| Load slot | action | | | Sets Brightness ... Colour from the chosen slot. |
| Goggle look *new* | action | | | Sets the rows above to a goggle-like look: colour fix on, richer colour, crisper. Measured against two analog receivers, an ImmersionRC rapidFIRE and an RX5808 EVO ([COLOUR.md](COLOUR.md)). |
| Reset picture | action | | | Puts every setting on this tab back to its starting value; the slots stay. |

## SIGNAL

### Antenna and gain

| Row | Choices or range | Default | Key | What it does |
|---|---|---|---|---|
| Antenna | AUTO, A, B | AUTO | `antenna` | AUTO uses the stronger antenna (diversity); A or B keeps one fixed. Shown only with a radio image that supports it. |
| Gain | AUTO, 1 to 10 | AUTO | `gain` | AUTO sets the receiver gain itself; a fixed level can help very close to the transmitter. |

Chain A is the box's right antenna port, chain B the left one (the side of the power input).

### On screen

| Row | Choices | Default | Key | What it does |
|---|---|---|---|---|
| Banner | OFF, BRIEF, ALWAYS | BRIEF | `banner` | When the channel banner shows: never, for 4 seconds after a change, or all the time. Starting or stopping a recording always shows it. |
| Signal readout | BARS, dB, BARS + dB | BARS + dB | `signal_readout` | How the banner shows the signal: bars, a dB number (carrier to noise), or both. |
| Without signal | STATIC, BLACK, LAST PICTURE | STATIC | `without_signal` | What the screen shows when the picture is lost. The NO SIGNAL marker always shows. |

### Output

| Row | Choices | Default | Key | What it does |
|---|---|---|---|---|
| Display | TEAR-FREE, LOW DELAY, LOWEST DELAY | TEAR-FREE | `display` | TEAR-FREE waits for whole frames; LOW DELAY (experimental) puts rows on the screen as they come, a few ms ahead of the scan-out, and needs Refresh Sync ([LATENCY.md](LATENCY.md#low-delay-rows-ahead-of-the-beam)); LOWEST DELAY shows them sooner still and may tear ([latency](../README.md#latency)). **By the screen** (since 2026-12-17): while no Display was ever picked in the menu (the stored value stays TEAR-FREE), the receiver uses LOW DELAY where Refresh Sync runs at the camera's rate, TEAR-FREE elsewhere (a fixed output rate such as 120 Hz, no EDID, Refresh Sync OFF, glasses with fixed rates); the menu's hint line says `AUTO: ...`. A Display picked in the menu is kept from then on. `AA_DISPLAY_AUTO=0`: TEAR-FREE as before ([LATENCY.md](LATENCY.md#display-by-the-screen-and-low-delays-margin-2026-12-17)). |
| Resolution | AUTO, the screen's modes | AUTO | `out_w`, `out_h` | AUTO picks from the modes the screen's EDID lists (since 0.1.0-beta7; below), at most 1080p on the VRX Pro. The list shows the modes the screen lists (plus 59.94 / 119.88 Hz where it lists 60 / 120). A new mode is undone after 10 s unless you press OK. |
| Refresh rate | AUTO, the screen's rates | AUTO | `out_millihz` | Frames per second sent to the screen. AUTO: the lowest-delay rate the screen's EDID says it takes (the camera's own 59.94 / 50 Hz with Refresh Sync, twice that where listed, else an exact listed 120 / 90 / 60 Hz; [LATENCY.md](LATENCY.md#hdmi-screens-the-mode-from-the-edid-2026-12-08)). Undone after 10 s unless you press OK. |
| Refresh Sync | AUTO, ON, OFF | AUTO | `vsync_lock` | Keeps the screen in step with the camera for a steady, lower delay (TEAR-FREE: the field goes up ~2.5 ms after it is complete instead of 0 .. 16.7 ms). AUTO (since settings version 9, 0.1.0-beta7): on where the screen's EDID says it follows a changing frame length (a VRR / FreeSync range, a 50-and-60 Hz range, or a detailed timing at the camera's own rate), off on screens with fixed rates (AR glasses went blank with it); a stored ON from version 8 and older (the default then) becomes AUTO, OFF stays. ON / OFF: as set. Since 2026-12-05 evening the lock moves the frame gently (one line at a time, rarely; `AA_VSYNC_STYLE=0`: as before, docs/LATENCY.md). `AA_VSYNC_LOCK_MENU=0`: hidden and off, as before. |
| HDMI test | action | | | Tries the modes the receiver would choose for this screen, best first, 10 s each ("HDMI test 2 of 5: keep this one?"); OK keeps the one on the screen (stored as Resolution / Refresh rate), RIGHT the next at once, ESC stops; after the last the mode before comes back by itself. For a screen that stays dark in the automatic mode. |
| Signal details | action | | | Shows the signal level, the lock, how much each antenna is used, and the drops. |

### Reception

The RECEPTION rows (settings version 6; a version 5 file keeps its values, and OFF in Narrow filter, Weak signal
assist and Fade hold becomes the new default once):

| Row | Choices | Default | Key | What it does |
|---|---|---|---|---|
| Diversity *new* | FRAME, LAST-LINE PROBE, PER LINE | PER LINE | `diversity` | How Antenna AUTO picks: FRAME once per frame, LAST-LINE PROBE decides later, PER LINE in every line. |
| Weak signal assist *new* | OFF, AUTO | AUTO | `weak_assist` | AUTO smooths noise and sparkles on a weak signal (stronger noise filter over time, softer luma filter); a strong picture is unchanged. |
| Narrow filter *new* | OFF, AUTO, ALWAYS | AUTO | `narrow_filter` | AUTO narrows the receive filter while the wide one fails and goes back for colour at once; ALWAYS keeps it narrow. |
| Fade hold *new* | OFF, 0.25 s, 0.5 s, 1 s | 1 s | `fade_hold_ms` | Keeps the last picture through a short fade instead of noise or static. The fast decoder (since the weak-signal stutter fix): makes fades of up to 12 rows again from the rows around them and never freezes the picture - longer fades and the moment after a lost lock show the signal as it comes (`AAF_FLUID=0`: the last picture as before; docs/FAST.md). |
| Sample path *new* | STANDARD, DMA (on `main`; 0.1.0-beta4: DMA (EXPERIMENTAL)) | DMA on `main` (settings version 8); STANDARD in 0.1.0-beta4 | `sample_path` | On `main`: DMA reads every sample of the radio's tap by DMA, with antenna diversity per line (radio image `analogascention-dmadiv.img`); STANDARD is the radio CPU's line reads, also the automatic fallback when DMA fails. A settings file older than version 8 holds STANDARD as the old default and is read as DMA. A change restarts the receiver, about 30 s. (0.1.0-beta4's DMA was narrow-only.) |
| Antennas (on `main`, experimental) | SELECT, FUSION | SELECT | `fusion` | Shown on Sample path DMA when the pair-stream radio image `analogascention-dmafuse.img` is installed (the package and the add-on install it since 0.1.0-beta10). SELECT: today's antenna choice per line. FUSION: both antennas read and decoded together, staying on both through a dip of one (rule 1, the default on `develop`; AA_FUSION_AUTO_RULE=0 gives the older rule that leaves for one antenna 20 ms into a dip): less frame-to-frame noise with both antennas up (about 0.65x); after the weak-stage fixes rule 1 matches SELECT on emulated alternating fades and on bars, but still has more break-ups than SELECT on a pastel picture's random fades (2.3 against 1.3 % of the frames); about 3.5 times the CPU and +0.02-0.04 ms decode delay. An advanced row. A change restarts the receiver, about 16 s; if the pair stream does not start the receiver runs as SELECT. [FAST.md](FAST.md) has the measurements. |
| Audio (on `main`) | OFF, ON (6.5 MHz), ON (6.0 MHz) | OFF | `audio` | Shown with Sample path DMA. The transmitter's FM sound subcarrier over HDMI; tried only with a synthetic subcarrier so far. |

The weak-signal decoder (robust levels, click repair, low-signal sync) and colour with the narrow filter are always
on; they were menu rows under RECEPTION TESTS until settings version 6 (the keys `narrow_colour`, `robust_levels`,
`click_repair` and `low_signal_sync` in an older file are ignored).

What the reception rows do, in more detail:

- **Narrow filter.** The radio's channel filter is cut to about half its width (from about ±8.7 MHz; the radio
  has only these two steps). That lets about 3 dB less noise through at the edge of range, at the cost of a softer picture with
  pale colour, and with some transmitters dark patches on bright OSD lettering. AUTO looks every 10 ms and goes
  narrow when the wide filter fails: 40 ms without a steady picture, the sync edges mostly lost, the lock lost, or a
  fade the receiver coasts through while a carrier is still there (each for 20 ms), or at once when the level falls
  fast. It goes back to wide 30 ms after the level is 2 dB above where wide failed. A fade with nothing received (a
  hand over the antennas) keeps the wide filter, so the picture comes back in colour. The radio takes the change
  10 - 25 ms after the decision (measured on the box); the picture settles in about 50 - 200 ms. The channel search
  always measures with the wide filter.
- **Weak-signal decoder** (robust levels, click repair, low-signal sync; always on). Each part acts only
  below its signal threshold (about 16 dB, 15 dB and 11 dB of C/N), so a strong picture is the same bit for bit.
  In an offline benchmark (the owner's recordings with added noise) the three together gave +0.4 to +6.1 dB of
  picture quality (luma PSNR) at 10 to 4 dB of C/N, and held the lock down to 4 dB instead of 6.
- **Diversity.** The box has two receive chains. The radio measures both antennas in each line's pause and
  takes the next stretch of picture from the stronger one (selection diversity; the two signals are not
  combined). Up to and including 0.1.0-beta3 the analog mode received on one antenna only; see the
  [changelog](../CHANGELOG.md).

## DVR

| Row | Choices | Default | Key | What it does |
|---|---|---|---|---|
| Record | action | | | Starts or stops recording, the same as the REC key. |
| Recordings | list | | | Plays or deletes the recordings on the card (OK plays, REC twice deletes). Shown when the build has recording. |
| Quality | 4, 6, 8 Mbit/s | 6 Mbit/s | `dvr_quality` | A higher bit rate looks better and fills the card faster. |
| Format | info | | | Recordings are H.264 video in MP4 files (640 x 480, 59.94 pictures a second for NTSC, 50 for PAL). |
| When signal is lost | KEEP, PAUSE | KEEP | `dvr_on_loss` | KEEP goes on recording the static; PAUSE waits until the picture comes back. |
| Space left | info | | | Free space on the card. |
| Reception log *new* | OFF, WITH DVR, ALWAYS | WITH DVR | `reception_log` | Writes a small signal log (.csv, one line per field: lock, C/N, both antennas, settings in use) next to each recording, or always. About 0.3 to 0.45 MB a minute. |
| Recording mark | OFF, ON | ON | `rec_mark` | ON shows REC and the time in a corner of the picture while recording; OFF keeps it clean. |

Recordings are files named `AnalogAscention_<date>_<time>.mp4` on the card's recordings partition (`/media/dvr` on
the box, the `dvr` drive with the card in a PC). Recording needs the build with the Rockchip video codec, which the
test images and the fpvOS add-on have.

## SYSTEM

| Row | Choices | Default | Key | What it does |
|---|---|---|---|---|
| Back to HD | action | | | Restarts the radio in HD digital mode; press OK twice. |
| Start-up | ALWAYS HD, REMEMBER | ALWAYS HD | `startup` | What the box starts in after power-on: ALWAYS HD is its normal HD mode, REMEMBER the mode in use last. |
| Look | FPVOS | FPVOS | `look` | The colour theme; this version has the fpvOS look only. |
| Menu side | LEFT, RIGHT | LEFT | `menu_side` | Puts the menu and the channel panel on the left or the right edge. |
| Debug log | OFF, ON | OFF | `debug_log` | Meant to write a log file for reporting problems. In this version the receiver writes `/var/log/analogascention.log` whatever this row says. |
| USB video (experimental) | OFF, ON | OFF | `usb_video` | Sends the picture as a USB webcam over the box's USB-C port, next to its USB network, for a phone or a PC. See below. |
| Diagnostic capture | action | | | Saves 1 s of the raw radio signal and the receiver's state to the card as one .zip, for a bug report. |
| Advanced settings (on `develop`) | OFF, ON | OFF | `advanced_settings` | OFF shows the everyday rows only; ON shows every row ([Basic and advanced menu](#basic-and-advanced-menu)). Hidden rows keep their values and their effect. |
| *INFO* | | | | |
| About | info | | | AnalogAscention and its version. Free software, GPL-3.0. |
| Radio image | info | | | The radio firmware in use; it is loaded into memory only, nothing is flashed. |
| Temperature | info | | | Temperature inside the box. |
| Screen | info | | | The screen's name from its EDID; the help line says the mode in use and why, and whether Refresh Sync is on and why ("AUTO 1920x1080 120 Hz (listed; fixed rates). Refresh Sync off (AUTO)."). |

### USB video (experimental, from 0.1.0-beta6)

SYSTEM > USB video ON adds a webcam (USB Video Class) to the box's USB-C port, so a phone (a USB camera app on
Android) or a PC (any camera app) shows the analog picture next to the HDMI screen. Nothing is installed on the
other side: the webcam is the standard class every system has a driver for.

- **What the other side gets:** 640 x 480 (4:3), the receiver's picture as it is decoded (the menu, the banner and
  the recording mark are not in it; Mirror and Flip are). Two formats: **MJPEG** at the camera's field rate (59.94
  or 50 pictures a second), made by the box's hardware JPEG encoder, which camera apps take by default; and
  uncompressed **YUY2** at 29.97 / 25 pictures a second for programs that want raw video.
- **The USB network stays.** fpvOS's own USB function (network and serial port) is kept; the webcam is added next
  to it. Switching USB video on or off takes the USB link down for about a second (the other side sees the device
  plugged in again). If the receiver stops in any way, a small guard process takes the webcam out again and puts
  the USB port back as fpvOS had it; nothing is written to the card for this, and a reboot always gives fpvOS's own
  USB setup.
- **Cost:** the receiver goes first: the webcam's work runs only on CPU time nothing else wants. Tested on the
  bench with the Windows Camera app: smooth, 0 fields skipped, about 2.8 ms of CPU a picture. Whether the HDMI
  picture drops frames while the webcam streams has not been measured yet: turn USB video OFF if HDMI stutters.

## What is always on (no menu row)

- **Fade flywheel.** When the signal disappears for a moment (a hand over the antennas, the quad turning), the
  receiver keeps its line and field timing, levels and colour lock running at the camera's rate instead of
  locking onto the noise. When the signal returns within 5 s, the picture continues in place and in colour. On
  the box (fades of 0.3 to 3 s, HDMI capture at 60 frames a second) the live picture was back in the first frame
  after the signal; before this change there were 100 to 650 ms of grey, torn or rolling frames. NO SIGNAL shows
  after 0.5 s without a picture.
- **Fast acquisition.** Measured offline on the owner's recordings (medians, from the moment the signal is there
  to the first right picture): cold start 79 to 136 ms, a transmitter switched on 67 to 113 ms, a retune to a live
  channel 69 ms. On the box: 79 and 110 ms after two channel hops.
- **No false lock on an empty channel.** On the box, 10 minutes each on an empty channel with wide, narrow and
  AUTO filters: no picture lock in any second.
- **Automatic frequency control.** The receiver follows a transmitter that drifts (for example when the picture
  goes dark), without a visible step.
- **Display mode from the screen**, hot-plug included: plug a different screen in while it runs.
- **HDMI sound** is digital silence, except with SIGNAL > Audio ON on Sample path DMA (experimental): the
  transmitter's 6.5 / 6.0 MHz FM sound subcarrier, decoded from the wide DMA stream and played with the picture
  (a VTX with a microphone; silence when there is no subcarrier, and with the narrow filter).
