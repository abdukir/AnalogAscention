# Changelog

## Unreleased

- **The radio image and the decoder for an AR8030 on SDIO with two Cortex-A53** (BetaFPV P1 HD VRX Nano and VR04 HD,
  Artosyn AR9311): `firmware/open8030-analog-sdio.patch` (`AA_SDIO=1 firmware/build.sh`, mode 59 over SDIO) and the
  fast decoder in two stages on two threads. The engine only: the application is not ported to these units. The two
  stages, the hole handling and the quicker kernels are from PandoraOS.
- **No bend at the top of the picture** (fast decoder, strong signal): a line starts where its sync edge is half way
  (at worst 0.43 us off before, 0.03 us after, VRX Pro). Below 23 dB as before.
- **No dashes where the decoder's window moves inside a line** (fast decoder): the rest of such a line came out about
  2 levels darker or brighter.
- **Level colour fix costs less** (VRX Pro, NTSC, 36 dB): the decoder 168 us a frame instead of 191 - 194, the receiver
  76 % of a core instead of 85 %.

## 0.1.0-beta10 (2026-12-20)

A test release (a GitHub pre-release) with a simpler menu, stronger bright colours in the fast decoder (PAL and
NTSC), no picture jump at a weak signal, and the two-antenna FUSION mode as an experimental option. Tested on the PC
(the full test suite) and on the bench unit (VRX Pro, PAL test patterns, HDMI capture card) with this release's own
receiver; not yet flown.

Upgrading: a card keeps its settings (settings version 10). One value changes by itself, once: Level colour fix
was OFF in every settings file of beta9 and older (the default then), and becomes ON. To turn it off: SYSTEM >
Advanced settings ON, then PICTURE > Level colour fix OFF; it stays OFF after that. Advanced settings starts OFF,
so the menu shows the everyday rows only; every other row is still there when you switch it ON, and a hidden row
keeps its value and keeps working.

- **Level colour fix ON by default** (PICTURE > Level colour fix, an advanced row): bright colours come out the
  camera's (pale walls, pink skin, yellow no longer orange) in the fast decoder, NTSC and PAL. ON is now a model
  refitted on a known test source (a Raspberry Pi's PAL and NTSC test patterns through the bench's VTX): on those
  patterns PAL saturation within 10 % from black to the brightest parts but one narrow band, NTSC hue errors cut from
  21 - 38 to 0 - 13 degrees; the first model's over-saturated bright parts (1.4 - 1.7 times) are gone. On a weak
  signal it fades out by itself sooner than before: at pit-mode level the colour noise with it ON is within 7 % of
  OFF. It costs the decoder 15-20 us a frame at a strong signal (about +12 % of a core; no display delay), none at
  pit-mode level. The classic decoder no longer takes the row (its own NTSC table stays OFF as before). Built on
  CapnBry's level colour fix for the fast decoder (PR #16).
- **A shorter menu: SYSTEM > Advanced settings** (OFF by default, key `advanced_settings`). The menu shows the everyday
  rows only: channel, search and standard; Brightness, Contrast, Saturation, Sharpness, Aspect, Mirror, Flip, Goggle
  look, Reset picture; Banner, Signal readout, Without signal, Display, Resolution, Refresh rate, Signal details; the
  DVR rows but Format and Reception log; Back to HD, Start-up, Menu side, About, Temperature. ON shows every row again,
  where it was: the radio, decoder and picture fine-tuning (Sample path, Diversity, Antennas, Narrow filter, Fade hold,
  Gamma, levels, white balance, Level colour fix ...) and the test tools (HDMI test, Diagnostic capture ...). A hidden
  setting keeps its value and keeps acting; Reset picture still resets every picture row. A card from beta9 or older
  starts with Advanced settings OFF. The list is in [docs/FEATURES.md](docs/FEATURES.md#basic-and-advanced-menu).
- **No picture jump after a deep dip** (fast decoder): the weak-signal stage that comes in below about 10 dB moved the
  whole picture two rows down while it was on; now it does not (on the unit: frames after a dip two rows off 7.2 % ->
  0.0 %). The weak-signal level rule also follows a transmitter whose carrier moves with the picture's brightness
  (bright pictures at a weak signal no longer banded).
- **SIGNAL > RECEPTION > Antennas: FUSION (experimental, off by default; advanced)**: both antennas read and decoded
  together (the two-antenna pair stream). Shown on Sample path DMA when the pair-stream radio image
  `analogascention-dmafuse.img` is in `/lib/firmware` (built from `firmware/open8030-analog-dmafuse.patch`; from
  this release on a release asset, in the add-on bundle and installed by the package). A change restarts the
  receiver (about 16 s to the picture); where the pair stream does not start, the receiver goes on as SELECT.
  Its automatic choice stays on both antennas through a dip of one (rule 1;
  `AA_FUSION_AUTO_RULE=0` gives the old rule that leaves for one antenna after 20 ms). Each antenna's figures are its
  own, the gain control follows the stronger chain (no chain at a rail at 25 mW). To try it: SYSTEM > Advanced
  settings ON, then SIGNAL > RECEPTION > Antennas FUSION. On the unit with emulated fades: about 0.65 times
  SELECT's frame-to-frame noise with both antennas up; as few break-ups as SELECT on alternating fades and on bars;
  on a pastel picture's random fades more break-ups than SELECT in three earlier rounds (2.3 against 1.3 % of the
  frames) and fewer in one round with this release (1.6 against 4.9 %): not yet shown to be better than SELECT.
  About 3 to 3.5 times the CPU, +0.02-0.04 ms decode delay. Not flown. docs/FAST.md has what it does and does not do.
- Carrier placement that follows the picture's brightness (`AA_PLACE=1`, opt-in, off by default): the field's mean
  sync tip held at +0.65 MHz from the LO with whole-way moves, the fast decoder told of each move. Not yet a default:
  waiting for a check with a camera wired straight to a VTX.
- Measured on the bench unit (PAL test patterns at 25 mW, the receiver's own stream decoded with the Level colour
  fix OFF and ON): colour strength in the mid-bright parts 0.32 -> 0.61 of the test pattern's; on 75 % colour bars
  yellow 0.70 -> 1.21, cyan 0.57 -> 1.10 and green 0.97 -> 1.13, magenta, red and blue within 6 % of the pattern;
  PAL hue unchanged. In pit mode (about 11 dB) the fix is faded out completely: the same picture as OFF. 10-minute
  steady runs against beta9: no lock lost; the decoder takes 26 us a frame more at 25 mW (148 -> 174 us; 15-20 us
  of it the colour fix) and 8 us more in pit mode; the delay to the screen is unchanged (the same display margin, no
  late rows). Pit-mode dips: frames two rows off after a dip 0.0 - 0.6 % (7.6 % with the old weak stage).
- Known limits: with the Level colour fix, yellow comes out about 1.2 times too strong on 75 % colour bars, while
  the mid-bright parts are still under the pattern's colour. NTSC colour was measured with test patterns, not yet
  with a real NTSC camera. On 14 real recordings decoded offline, 29 figures are better than beta9's decoder and 1
  is worse (a pit-mode recording on one antenna: more broken-up frames, 63.4 -> 70.1). In a 10-minute pit-mode run
  the Fade hold repaired about 51 % more rows than beta9's; not traced (the offline weak-signal figures all
  improve). The Level colour fix row now shows with a PAL picture too (it was hidden there), and the classic decoder
  no longer takes the row (its own NTSC table stays OFF as before). Carrier placement (`AA_PLACE=1`) stays opt-in.
  FUSION is experimental: not flown, not yet better than SELECT, about 3 times the CPU, and its radio image runs the
  radio chip's bus clock at 300 MHz instead of 200 while it streams (lowered again for any other mode and by a
  timer if the receiver stops renewing it). Every fade so far is the bench's fade emulator, not real flight. Not run
  on the regular Ascent VRX or the goggles.
- Credits: the level colour fix for the fast decoder started from CapnBry's pull request #16; his commit is in this
  release under his name. Its table was replaced by one derived from a measured radio response and checked against
  a colour-bar generator: on NTSC the first table made colour 1.3 - 1.8 times too strong at every level and turned
  bright hues by +10 to +20 degrees, and it had no PAL part.

The beta10 test guide (docs/TESTERS.txt): fly as usual and say what is worse or better than beta9. We ask especially
for: the colour on your camera compared with beta9, PAL and NTSC (a recording of the same scene with Level colour fix
ON and OFF helps most); the picture at a weak signal and at the edge of range; and, if you try SIGNAL > RECEPTION >
Antennas FUSION, what you see compared with SELECT.

## 0.1.0-beta9 (2026-12-18)

**Re-issued on 2026-12-18 with the fix for the stutter at a weak signal** (below). The first beta9 of the same day
did not have it: if you downloaded beta9 before, download it again (SYSTEM > About says 0.1.0-beta9 for both; the
files of the re-issue have new checksums).

The fixes for what pilots saw on beta8, less delay on screens that follow the camera's rate, and a way back to a
working HDMI picture without seeing one. Settings version 9 as in beta7 and beta8: a card keeps its settings. Tested
on the PC (the full test suite) and on the bench unit (VRX Pro, PAL camera, HDMI capture card) with this release's own
receiver; not yet flown as a whole.

- **No more stutter on a weak signal** (fast decoder): the picture keeps the camera's pace and keeps moving when the
  signal is low. The Fade hold no longer freezes the picture: a long fade (more than 12 rows) and the moment after a
  lost lock show the live, noisy picture (in black and white) instead of the last picture, which stood still for up
  to the hold time (on the bench: up to 0.6 s at a drop of the signal). Fields are no longer late at a weak signal:
  when the picture's vertical sync was found again a field came up to 105 ms late (2 - 3 a second in testers' beta8
  flights, each one a repeated picture on screen). Short fades are still made again from the rows around them, and
  the lock still rides through a drop-out for the Fade hold time. The switch `AAF_FLUID`, a line in
  `analogascention.env` on the recordings card: 7 the default, 3 the old hold look with the timing fix, 0 the old
  behaviour (`analogascention-ctl` now takes `AAF_` names from that file). On the bench unit, pit mode switched on
  and off every 5 s: no picture stood still for 100 ms or more (before: 2 to 9 times in 24 s, up to 0.6 s).
- **Safe HDMI output**: hold ESC for 10 s and the output goes back to what every screen shows: Refresh Sync OFF,
  Display TEAR-FREE, 1280x720 at 60 Hz (or the first of 59.94 / 50 Hz, 720x480, 640x480 and automatic the screen
  lists). For a screen that went dark on a resolution, a refresh rate or Refresh Sync: no picture is needed.
  The settings are stored (`AA_SAFE_HOLD_MS`: the hold in ms, 0 = never).
- **Display by the screen**: on a fresh install (no Display picked in the menu yet; the stored setting stays
  TEAR-FREE) the receiver uses LOW DELAY where Refresh Sync runs at the camera's rate, and TEAR-FREE everywhere else
  (a fixed output rate such as 120 Hz, no EDID, Refresh Sync OFF, glasses with fixed rates). Measured on the bench
  (one HDMI capture card, PAL camera, 1080p50, the fast decoder): 2.2 ms median / 2.6 ms p99 from a row on the air to
  the HDMI port, against 22.7 ms for TEAR-FREE, with no torn frames. LOWEST DELAY (1.7 ms, a rare frame mixing two
  fields) stays a menu choice. A Display picked in the menu is never changed. `AA_DISPLAY_AUTO=0`: as before.
  A card from beta8 or earlier whose Display was never changed in the menu gets it too (those versions did not note a
  Display picked by hand): to keep TEAR-FREE, pick another Display in SIGNAL > OUTPUT and then TEAR-FREE again.
  Not yet tried: an NTSC camera, a real TV, real 120 Hz glasses.
- **LOW DELAY's margin sized for the fast decoder** (`AA_LOW_FAST`, on; `AA_LOW_FAST=0`: as before): floor 1 ms
  instead of 2, a start window that follows the margin, 3 ms to start from, following after 100 fields. Only a
  steady picture's lateness counts now: a channel change, pit mode, a lost signal, a mode change or Refresh Sync
  pulling in no longer leave the margin at up to 10 ms for 72 s, and a real stall lifts it for 30 s, not 72
  (`AA_LOW_WIN`, `AA_LOW_HOLD`, `AA_LOW_JUMP_US`, `AA_LOW_QUIET_MS`, `AA_LOW_MIN_US`, `AA_LOW_START_US`,
  `AA_LOW_INIT_US`, `AA_LOW_NMIN`; docs/LATENCY.md "Display by the screen, and LOW DELAY's margin").
- **No more torn bands after a sync drop-out in flight**: the fast decoder no longer loses its lock in every field
  after one loss when a stretch of 25 or more lines of each field has no sync pulse found: the bands of torn, shifted
  rows that came for up to 2 s at a time.
- **No more bursts of white sparkles twice a second** (by CapnBry, pull request #7, brought onto `develop` in #13):
  the fast decoder follows the read phase's drift between its checks, while the picture has its vertical lock (the
  lock condition was added in #13: without it, on a recording of pit mode coming back, the lock was lost 50 times
  instead of 18).
- The fast decoder takes the field parity right from the first field after a lock: the fields were swapped (a line of
  vertical bob) for the first 60 ms after most locks, and after a gap in the stream or a lock taken again in the other
  field for as long as the lock held. After a channel change a lock with wrong levels gets the right ones sooner.
- **Fade hold fill** (by CapnBry, pull request #8): Do not drop entire lines where the signal fades, leaving the
  previous frame's line and a jagged appearance. Fades now need 8dB C/N instead of -6dB relative, and the sections of
  low signal are patched from adjacent lines to fill the gap.
- The reception log has three more columns for the fast decoder: `held_rows` (rows the fade hold had in the
  field), `sync_miss_run` (the field's longest run of lines without a sync pulse found) and `sync_miss_line` (where
  that run began); `tools/rxlog_stats.py` sums them up. Its `coasted` column no longer shows 2^64 values.
- Known limits: the stutter fix was measured on the bench unit and on recordings, not yet in flight; a long fade now
  shows noise where the old Fade hold showed the last picture (`AAF_FLUID=3` for the old look). At a weak signal the
  fast decoder still shows more small specks than the classic one. Display by the screen has not been tried with an
  NTSC camera, a real TV or real 120 Hz glasses. The safe HDMI output was tested on the bench unit with the key hold
  simulated, not with a screen that really went dark. Not run on the regular Ascent VRX or the goggles.

The beta9 test guide (docs/TESTERS.txt): fly as usual and say what is worse or better than beta8; watch for stutter,
frozen pictures, torn bands, sparkles and line drops at the edge of range; say whether the delay feels lower; try ESC
held for 10 s once.

## 0.1.0-beta8 (2026-12-12)

A new decoder for the DMA stream, the fast decoder, is the default. It decodes the radio's frames as they are read,
on one thread, where the classic decoder planned, searched and decoded on five. Measured on the bench box (VRX Pro,
live PAL camera, the two decoders in turn): the whole receiver takes 57 to 66 % of the box's 400 % CPU instead of
336 to 338 %, no frame is dropped, and a field is ready 4.4 ms after its last row was on air instead of 5.5 ms (the
vblank that shows it: 6.3 ms median instead of 8.4 to 11.7 ms, by where the classic's display lock settles). The picture was compared on the HDMI capture card
with a PAL and an NTSC camera. How everything was measured: docs/FAST.md.

- **The fast decoder** (`engine/aaf.c`, `engine/aa_fast.c`) decodes stream mode 59 (Sample path DMA with its
  diversity, the default path). Lock, colour, the picture settings, Sharpness, DMA detail, Noise reduction, Fade hold,
  the colour gate, snow without a signal and the reception log work as before. The classic decoder is still in the
  build: it decodes the other stream modes (the narrow filter, the other Diversity schemes, the Standard path), and a
  line `AA_DECODER=classic` in `analogascention.env` on the recordings card (read at each start of the receiver)
  gives it for mode 59 too. The receiver's log says which one runs (`aa: decoder: FAST` or `classic`).
- What was checked on the bench, both decoders: all 36 channels of bands A, B, E, F and R with pit mode on each,
  PAL and NTSC (all lock); a channel change (40 to 42 frames of 121 without the picture, classic 41); antenna
  changes forced by the radio's gain (0 frames with a faulty row); 12 starts (locked within the first second);
  27 minutes without a dropped frame or a lost picture. In NTSC pit mode the fast decoder shows NO SIGNAL in 7 of
  40 frames where the classic shows it in 21. The owner flew the test images of the branch, also with an antenna
  covered.
- **Weak signal**: at 10 to 11 dB C/N the fast picture still has about twice the classic's single-field specks
  (median 99 to 116 a field against 50 to 51). At the weakest pit-mode level neither decoder shows a picture.
- **Colour gate, a second pair of thresholds on a strong signal** (by CapnBry, branch `colorgate`; both decoders).
  The gate that keeps false colour off OSD letters and sharp edges also took pale, textured colours away on a strong
  signal. Above 11 to 12 dB the thresholds are now 0.05 / 0.15 instead of 0.2 / 0.35: 91 to 92 % of the pale colours
  are kept where 50 to 53 % were (two recordings), at the price of more colour on letters and edges (3.4 to 4.3
  levels from 1.1 to 1.5; without a gate 6.9 to 7.3). Below that the gate is as before. Lab command
  `dmagate LO HI [SLO SHI]`. Measured on recordings; not yet looked at on the capture card.
- **Engine fixes that help both decoders**: after a channel change or leaving pit mode the picture could take 3 to
  7 s to come back (the slow watchdog was needed in 4 of 40 channel changes, now in none); the radio's sampling
  mode is repaired within about 40 ms when the switch after a tune fails; the gain control was fed the wrong
  antenna's amplitude; the classic's worker threads no longer wake every 2 ms while they are not used.
- **Sound** (SIGNAL > Audio, experimental, off by default): the fast decoder makes its own block sums for the sound
  reader (25 us a frame more when on, nothing when off). Checked with a synthetic subcarrier only (23.9 to 40.9 dB
  on eight recordings, the classic 9.7 to 38.0 dB); still not heard from a real VTX's sound. `AA_FAST_AUDIO=0`
  hands the frames to the classic while Audio is on, as the test images did at first.
- **Tests**: `make fasttest` runs the fast decoder against a synthetic camera, transmitter and radio stream (22
  cases: lock, the standard, levels, colour against BT.601, geometry, stretched reads, units without a time stamp,
  antenna changes, weak and no signal, a drop-out, a change of standard, the picture settings, sound, and how soon
  a row comes out); `make fasttest-a64` proves the NEON kernels against the plain C reference byte for byte under
  qemu. Both run in CI.
- Not done: the regular Ascent VRX and the goggles (not run there); 20 times less decoder time, the aim, is not
  reached (6 to 10 times on the decoder, 5 to 6 on the whole receiver); with an NTSC camera whose subcarrier is off
  frequency the hue drifts along the line (1.9 degrees at the right edge for 100 Hz).
- Not verified on the bench box: this release's own binary (the box was not connected when the decoder became the
  default; the same decoder ran there as the test image 0.1.0-beta7-fast2 with `AA_DECODER=fast`).

The beta8 test guide (docs/TESTERS.txt): fly as usual and say what is worse or better than beta7; at the edge of
range and in pit mode compare with the classic decoder (`AA_DECODER=classic`); try your channels, both antennas, and
a camera with a microphone if you have one.

## 0.1.0-beta7 (2026-12-10)

HDMI screens that only take certain modes (AR glasses) get a picture without costing anyone delay: the receiver
reads the screen's EDID and picks the mode with the least delay among the modes the screen lists, with Refresh Sync
only where the screen says it follows a changing frame length. Settings version 9. Tested on the PC (the full test
suite with 17 real EDIDs: 13 of AR glasses, 2 ASUS monitors, a Sony HMD, the bench capture card) and on the bench
box with the HDMI capture card and a PAL camera; strict screens only simulated there (their EDIDs, below). Not yet
tried with real glasses.

- **The output mode from the screen's EDID** (tester reports: Thinkrar Aria and XREAL Air 2 dark with Refresh Sync;
  an XREAL that shows only exactly 60, 90 or 120 Hz, dark at the 59.94 / 50 Hz the receiver sent for the camera).
  New `app/edid.c` reads the EDID (base block, CTA-861 with detailed timings, VICs, HDMI / HDMI Forum blocks,
  FreeSync, DisplayID) from the connector, again after every hot-plug, and sorts the screen into VRR (a FreeSync /
  HDMI 2.1 VRR range), multisync (a 50-to-60 Hz range with both families listed: TVs, monitors, capture cards) or
  fixed rates. AUTO (Resolution / Refresh rate) then takes:
  - VRR and multisync screens: the camera's rate with Refresh Sync as before, or twice it where the screen lists
    that (119.88 / 100 Hz with Refresh Sync on every second refresh: 20.1 ms instead of 25.5 ms mean, PAL,
    measured), so these screens lose nothing and some gain;
  - screens with fixed rates: only rates they list, the fastest first: 120 Hz (about 19.5 ms NTSC / 21 ms PAL),
    then 90, then exactly 60; never 59.94 Hz unless listed. Exactly 60 Hz only on screens that list nothing else.
  The latency model behind the order was measured on the box (docs/LATENCY.md "HDMI screens"). `AA_HDMI_AUTO=0`:
  the choice as in 0.1.0-beta6.
- **Refresh Sync: AUTO** (new default; ON / OFF as before). On where the EDID says the screen follows a changing
  frame length (a VRR range, a multisync range, or a detailed timing at the camera's own rate), off on screens with
  fixed rates. A stored ON (the default until now) becomes AUTO once (settings version 9); a stored OFF stays.
- **SIGNAL > HDMI test** (new): tries the modes the receiver would choose for this screen, best first, 10 s each
  ("HDMI test 2 of 5: keep this one?"); OK keeps the one on the screen (stored as Resolution / Refresh rate),
  RIGHT skips ahead, ESC stops; after the last the mode before comes back by itself. For a screen that stays dark.
- **SYSTEM > Screen** (new): the screen's name from its EDID; the help line says the mode in use and why, and
  whether Refresh Sync runs ("AUTO 1920x1080 120 Hz (listed; fixed rates). Refresh Sync off (AUTO).").
- **Diagnostic capture**: the .zip has edid.bin (the screen's EDID, its serial numbers removed) and edid.txt (what
  it lists, the kernel's modes with how the EDID lists them and the modelled delay, the mode in use and why); info.txt
  has the display mode line.
- The Resolution / Refresh rate lists show the modes the screen lists (plus the 59.94 / 119.88 Hz twins of its
  60 / 120 Hz modes); Refresh rate's help says what AUTO does now.
- Bench: `AA_EDID_FILE=PATH` runs the receiver as if the screen had that EDID (the fpvOS kernel's HDMI driver
  ignores the debugfs edid_override). Not for flying.
- Real VRR signalling (FreeSync infoframe, HDMI 2.1 VRR) is not available on the RK3568's HDMI output with this
  kernel; not done.
- Docs: a shorter README and install guide, issue forms for bug and test reports, a pull request template, and
  branch rules (`main` holds releases, work goes to `develop`; docs/RELEASING.md, CONTRIBUTING.md). From this one on,
  betas are published as normal releases, so the newest is the repository's Latest release.

The beta7 test guide (docs/TESTERS.txt): pilots with AR glasses or a screen that stayed dark, please (1) try the
default AUTO and say whether the picture shows, (2) if not, run SIGNAL > HDMI test and say which mode they kept,
(3) send a SYSTEM > Diagnostic capture taken with the glasses plugged in (its edid.bin tells us what the glasses
list) and what SYSTEM > Screen says.

## 0.1.0-beta6 (2026-12-08)

The testers' release: beta5 with the fixes for what pilots reported on it. The tuning correction (AFC) keeps a VTX
on its own side of the receiver's blind spot (the shifted picture, black streaks and colour bands that "a rescan
fixes and distance brings back"); Without signal = LAST PICTURE no longer restarts the receiver (an outside
contributor's fix); USB video comes as an EXPERIMENTAL setting, OFF by default; the reception log shows where the
receiver keeps the VTX. Settings version 8 as in beta5 (the new USB video setting starts OFF in every file).
Tested on the PC (the full test suite) and on one Caddx Ascent VRX Pro on the bench (the owner's VTX, also tuned off
so that it sits below the receiver like the testers' VTXs; pit-mode fades; a tester's recorded flight replayed
through the new rules); not yet in flight. The open item is field confirmation from the testers who reported the
problem.

- **The AFC keeps the VTX on its side of the receiver's notch** (tester reports on 0.1.0-beta5, 2026-12-07/08:
  "image distortion, a rescan fixes it, flying away brings it back for good"; DVR: the picture pushed down, black
  streaks and torn lines in the lower part, bands of wrong colour across the picture, the OSD partly mangled, at a
  strong signal). The receiver has a notch at its LO (about -23 dB at 0, -3 dB at +-0.15 MHz). The AFC put the
  sync tip 0.65 MHz above it for every VTX. The three testers' VTXs sit 0.76 - 0.9 MHz BELOW the LO at AFC 0; the
  AFC moved them up across the notch (a whoop VTX was walked onto it and left there for 34 s), and once above, the
  blanking level, 1.31 MHz below the tip, swung onto the notch with the picture (back porch, colour burst and the
  clamp reference notched: colour bands, torn lines, a vertical shift); a fade's dip of the tip reading could also
  fire a correction into that place. Now:
  - **Side of the LO.** After a start, a tune and the return from narrow, the median of 10 tip readings at AFC 0
    picks the target: +0.65 MHz when the VTX is above the LO, -0.8 MHz when it is below. Normal steps never cross
    the LO; a tip that stays on the other side for 3 s makes that side the target (no move).
  - **Notch trap, fade-proof.** A tip within 0.35 MHz of the LO is moved to the target in one step after 1 s in
    that zone at a normal C/N (within 3 dB of the level outside it) or 3 s at any C/N, from the median of those
    readings (one bad reading no longer moves it); the counts leak rather than restart.
  - **Blanking zone.** With the target above the LO, a tip at +0.96 .. +1.66 MHz (blanking on the notch) steps back
    to the target, picture flag or not.
  - A 300 kHz step that would end on the notch goes the whole way at once; the range is +-2.5 MHz (was 1.5).
  Bench (2026-12-08, the exact build): owner's VTX "sync tip at AFC 0 +0.59: target +0.65, above the LO", 0 moves,
  0 lock losses; tuned off to -0.39 / -1.37 MHz: kept below the LO (one or two steps to about -0.7 / -0.8), never
  across; pit-mode fades: no trap jumps (the first version of the trap: 3). A tester's tip track (165 s, his C/N)
  replayed through the rules: tip or blanking on the notch 0.1 s (beta5's rule and the first trap: 23.6 s).
  engine/tests/afc_test.c (make apptest) models the loop: the field VTXs, fades, starts on the notch, VTXs far
  above or below, a carrier moving into the blanking zone or across. `AA_AFC_SIDE=0` gives the single +0.65 MHz
  target again; `AA_AFC_ZONE=0 AA_AFC_MAX=1500` beta5's steps. Testers who used `AA_AFC_WIDE=-0.8` in
  `analogascention.env` as a workaround should remove it.
- **Without signal = LAST PICTURE no longer restarts the receiver** (pull request #1 by @CapnBry). LAST PICTURE
  stopped the free-running raster, so without a lock no field came out at all; since beta5's engine watchdog (no
  field for 5 s ends the run) the receiver restarted every few seconds without signal and went back to HD after
  three. LAST PICTURE is now the fade hold without its end: fields keep going out with the last picture's rows.
  engine/tests/nosignal_test.c (make apptest): fields without signal in every Without signal mode, and LAST
  PICTURE's picture kept through a restart of the acquisition.
- **USB video, EXPERIMENTAL, OFF by default** (SYSTEM > USB video, settings key `usb_video`). ON adds a USB webcam
  (UVC) to the box's USB-C port, next to fpvOS's USB network and serial port: a phone or PC plugged in there gets
  the analog picture (the flight controller's OSD is in it; the receiver's menu, banner and recording mark are not
  yet), MJPEG 640 x 480 from the box's hardware JPEG encoder at the field rate (59.94 / 50 a second), and YUY2 at
  29.97 / 25. Bench: the Windows Camera app, smooth, 0 fields skipped, about 2.8 ms of CPU a picture. Not measured
  yet: frames dropped on HDMI while it streams; turn it OFF if HDMI stutters. Switching it takes the USB link down
  for about a second; a guard process takes the webcam out and puts fpvOS's USB setup back however the receiver
  ends (`analogascention-ctl` cleans up a left-over one); OFF changes nothing on the USB port. A bulk endpoint
  (`AA_UVC_BULK=1`) is a lab switch that must not be used (on the box it left the USB port off the bus).
  app/tests/usbvideo_test.c (make apptest): levels, geometry, mirror / flip of the conversion.
- The app's test command `afc W N` (debug hooks) accepts targets below the LO (negative values, e.g. -80 for
  -0.8 MHz), as `AA_AFC_WIDE` did; 0 keeps a target.
- Reception log: two more columns, `sync_tip_mhz` (the tracked sync tip from the LO) and `afc_khz` (the AFC's
  correction); tools/rxlog_stats.py reports the share of fields with the tip on the notch. The diagnostic
  capture's AFC line counts the moves made at once.

## 0.1.0-beta5 (2026-12-07)

The DMA release: the radio's DMA controller reads its sample tap without pauses, the radio picks the better antenna
before every video line, and that path (Sample path DMA, stream mode 59, radio image `analogascention-dmadiv.img`)
is now the default; the standard path of 0.1.0-beta4 is the automatic fallback and a menu choice. With it: the
endless receive step and tuning corrections without a restart, Refresh Sync on, a heat warning on screen, and the
flight-safety fixes below (a silent radio, a stuck thread, a radio lost on USB, long recordings, counters and
clocks over long runs). The test image's kernel runs at 1000 timer ticks a second. Settings version 8: a settings
file of an earlier version is read with Sample path DMA once; STANDARD chosen from then on is kept. Tested on the
PC (the full test suite) and on one Caddx Ascent VRX Pro with the HDMI capture card (an NTSC camera, one VTX):
60 minutes with recording, 3.2 hours unattended, the release check started the product's way, a forced DMA failure;
on the bench, not yet in flight. Specks: far fewer than in the earlier candidates (radio image tb1 and the hole
fix below); some remain at a medium to weak signal, from the FM signal's own noise. Still open: frames are dropped when the box is hot enough for the kernel to cap the CPU at 1104 MHz (a HOT warning is shown
from 70 °C); Display LOW DELAY stays experimental and off; PAL on the DMA path was checked live with a PAL camera
on the bench (LOCK PAL, 50 Hz display, colour right, DVR at 50 fps), not yet in flight.

- **Fewer specks on the DMA path: radio image tb1, and hole runs keep the same-parity field** (2026-12-06). The
  specks are single dots (one row, 2 - 3 pixels, mostly one sign, never in the same place twice) at a medium signal
  (C/N 25 - 34 dB). Most came from two places. (1) The radio's read timeline: its USB core fetched each stream frame
  from RAM 512 bytes at a time while the box drained it, and the radio's main loop ran anywhere in a unit, so the
  stream DMA's reads jumped inside a unit where the receiver could not place them. `analogascention-dmadiv.img` is
  now development image tb1: r7 with a USB FIFO that holds a whole stream frame (fetched in one train), the main loop
  held to the unit-change window in mode 59, and smaller HD packet buffers (firmware/README.md). Still RAM only.
  (2) The tracker's hole runs (once a frame) were filled from the field before, i.e. the other field's rows: now from
  the field two before (same parity) where the picture is still. The rest is the FM discriminator's own noise and
  stays. Measured on the box with paired decodes of the same live recordings: PAL camera at 27 - 30 dB about 5 x
  fewer specks with tb1 than with r7 (60 - 90 -> 6 - 9 a still field); NTSC at 31 - 33 dB the cluster at the start of
  each radio unit is gone (70 -> 5 in 30 fields) and the hole fix takes another 25 - 50 % off; in the VTX's pit mode
  (about 9 dB) tb1 and r7 are equal. Lock, lost / dropped frames (0 / 0), colour and the box's CPU unchanged. Also:
  the tracking filter (Narrow AUTO at a weak signal, ALWAYS) gives its loss of sharpness back in the luma taps;
  tracking at every signal level is a lab switch (`ARDSP_DMAW_TKALL=1`; the box has no CPU room for it yet).
- **PICTURE > DMA detail stays STANDARD by default.** FINE (less dot crawl on colour edges) was considered as the
  default, but measured about 17 % more single-frame specks than STANDARD on the same recordings (CRISP about twice
  as many); FINE and CRISP stay in the menu.
- **Release check of the add-on** (0.1.0-beta5 candidate with radio image tb1, on the box, its card's kernel at
  1000 Hz, a PAL camera at C/N 26 - 31 dB): the bundle installed with `install-addon.sh` into a fresh directory, no
  settings file, started with `analogascention-ctl start`: DMA mode 59 chosen by default, the radio loaded
  `analogascention-dmadiv.img` = tb1 (its SHA-256 checked on the box), LOCK PAL in colour for 169 of 169 s, 0 lost
  frames, 17 frames dropped in the first second while the display changed to 50 Hz and none after, capture-card
  frames clean. The candidate before (radio image r7, NTSC): 0 lost / 0 dropped frames over 165 s; SYSTEM > About
  0.1.0-beta5; a forced DMA start failure fell back to the standard path without HD (Radio image
  "analogascention.img (DMA fallback)"). docs/INSTALL.md: the bundle is unpacked through `gunzip` (BusyBox `tar`
  on fpvOS has no `-z`).
- **AFC moves without a restart** (2026-12-06). In the endless receive step of mode 59 a tuning correction (AFC
  move) now writes the radio's synthesizer fraction directly (baseband register 0x004, timed to a line of the
  vertical interval, the host's channel shift moved at the same line) instead of a held restart of the receive
  step; the line loop keeps its lock. Measured on the box: 20 moves (10 forced +-300 kHz, 10 AFC corrections),
  all direct, 0 line-loop re-acquisitions, 0 lost / 0 dropped frames (the held restart lost the line loop for
  about 0.1 s in 5 of 12 forced moves); on the capture card one frame with 20 torn rows in about 560 frames. The
  new frequency is there within 1 - 2 us and within 50 kHz after about 5 us. A move that changes the
  synthesizer's integer part, or lies more than 3 MHz from the last restart's frequency, still takes the held
  restart; `AA_ES_LODIRECT=0` restores the old behaviour. The status line counts direct and held moves.
- **Heat warning on screen; earlier load shedding while the CPU clock is capped** (2026-12-06). From 70 °C (off
  below 67 °C) the live picture shows "HOT 72 °C" top left, and "CPU 1104 MHz" whenever the kernel caps the CPU
  clock (the SoC throttles at 75 °C); the log notes every cap. While capped, the DMA path sheds optional work
  earlier. Measured with the clock capped by hand: at 1416 MHz the picture stays locked with 0 dropped frames; at
  1104 MHz it stays locked but the line tracker cannot keep up (about 9000 dropped frames in 30 s, torn capture
  frames); it recovers within about 1 s after the clock returns. The tracker has no optional stage to shed.
- **The radio's channel filter without a restart: a lab switch, not tied to Narrow** (2026-12-06). The filter
  select of baseband register 0x010 can be written in the endless step without a restart (`AA_ES_FLT`, debug
  hook `esflt`). At a real weak signal (VTX pit mode, C/N 11 - 12 dB) the +-5 MHz select made the white OSD
  lettering break up and the colour paler with the same line lock; +-2.5 MHz lost the picture. Narrow AUTO in
  mode 59 stays the host tracking filter, as in the release; the radio filter stays wide.
- **Radio line-time guard (development image r8): built and tested, not shipped.** It refuses line times far from
  the radio's clock, caps the deferred wait and checks the swap target. On the box r8 ran clean (lost 0, drop 0,
  up to 419 antenna changes a second), but garbage line times (300 ms ahead, or 0) did not stall r7 either, so the
  fault it guards against is not reproduced; r8 is not shipped (the shipped image is tb1, above, without the guard).

- **The DMA sample path with antenna diversity is the default; the standard path is the fallback** (2026-12-06).
  What runs: the radio's DMA controller reads the sample tap without pauses (stream mode 59, radio image
  `analogascention-dmadiv.img` = development image r7, since replaced by tb1 above), the radio decides the antenna before every video line and
  swaps its two chains at the tap inside the sync tip, and its receive step runs endless (no restart hole once a
  field). Why: it reads about twice as many of the radio's samples, without pauses and at known times, and now
  has every feature of the standard path (diversity per line, colour, recording) within the box's CPU. Measured on the box:
  3.2 h antenna AUTO unattended with the picture locked 11650 of 11650 s and 0 lost / 0 dropped frames; 97.6 % of
  forced antenna changes inside the sync tip; host CPU 324 - 328 % of 400 % (333 - 340 % recording; the standard
  path about 306 %); capture to HDMI out 23.9 ms median TEAR-FREE with Refresh Sync (21 ms on the standard path);
  recording to the SD card at 60 pictures a second for 10.6 min with every field taken; in a fading simulation at
  14 dB C/N the picture is lost 2.3 / 2.6 / 3.5 % of the time at 3 / 10 / 30 m/s (standard path 2.1 / 2.0 / 2.7 %,
  one antenna 14 - 15 %). Release check, started the product's way (analogascention-ctl start with an existing
  settings file, kernel at 1000 Hz): DMA mode 59 chosen; 10.9 min antenna AUTO with recording, 0 lost / 0
  dropped frames, 39303 pictures, none skipped, capture-card frames clean; a forced DMA start failure fell back to
  the standard path without HD; STANDARD from the menu restarted onto the standard path.
  How it is chosen: SIGNAL > Sample path is DMA by default (settings version 8). A settings file of version 7 or
  older holds STANDARD for everybody, because that was the default, and is read as DMA (once: the next save writes
  version 8); STANDARD chosen from now on is kept. `analogascention-ctl` loads `analogascention-dmadiv.img`, else
  `analogascention-dmawide.img`, else the older DMA image, else the standard image, and tells the receiver what it
  loaded. The fallback: if the DMA stream does not start (the receiver ends with exit 5) or two DMA runs in a row
  fail within 5 minutes each, the mode switch reloads the radio with the standard image without going through HD,
  and the standard path runs until analog mode is stopped or the menu asks for DMA again; MENU > INFO shows
  "(DMA fallback)". SIGNAL > Sample path STANDARD chooses the standard path (a restart, about 30 s). The Buildroot
  package and the release workflow now build, check and ship `analogascention-dmadiv.img`. Every other new feature
  keeps its default: LOW DELAY off, Audio off, per-antenna gain off.
- **Kernel at 1000 timer ticks a second in the image build; the radio's interrupt off the reader's core**
  (sessions/2026-12-06/boot/NOTES.md; packaging/fpvos/README.md "Kernel timer tick"). `fpvos-pr.sh` adds a third
  commit that sets `CONFIG_HZ_1000=y` in the VRX Pro's kernel fragment (nothing else: no boot argument, no device
  tree change, stock clock and voltages); an existing card keeps its kernel. `analogascention-ctl` finds the bus the
  radio is on at this boot (the EHCI buses are not numbered the same at every boot) and puts its interrupt on core 2
  when a DMA image is loaded, on core 3 with the standard path (a fallback included). Measured, mode 59, LOW DELAY:
  margin 8.85 -> 3.3 ms, capture to HDMI 11.0 -> 5.4 ms, 0 dropped frames. On the 1000 Hz kernel the interrupt must
  not stay on core 3 with DMA: there the reader lost about 3 % of the radio's reads (seen in the release check).
  LOW DELAY stays experimental and off by default.
- **Flight safety** (sessions/2026-12-06/safety/NOTES.md). A silent radio shows NO SIGNAL after 150 ms instead of
  a frozen picture with the lock flag up, and the stream is asked for again; an engine thread stuck for 5 s ends the
  run and the supervisor restarts it (about 8 s back to a picture); no picture at C/N 15 dB or more retunes; the
  radio lost on USB in flight is waited for 15 s, and the mode switch goes to HD only after three runs without a
  radio; recordings split at 3.5 GiB (a FAT32 card stops at 4 GiB), never overwrite, stop cleanly below 16 MB free
  and stop within 3 s; the standard path's NTSC colour phase past 20 minutes; the DMA narrow layer after 2^32
  reads (262 s); counters that overflowed after 3 to 146 h; waits on the monotonic clock; line times checked before
  they go to the radio. 20 rounds each of recording, tuning, antenna, menu and display probe showed no leak.
- **Weak signal in mode 59** (sessions/2026-12-06/range/NOTES.md). The Narrow filter setting drives a host-side
  tracking filter on the wide stream (OFF / AUTO at low C/N / ALWAYS): +2.5 - 3 dB of threshold on recordings with
  added noise, the picture held at 4 dB C/N where it was lost; it costs about 0.4 core, so live it runs on 5 - 12 %
  of the weak frames. Load shedding drops a frame's weak-signal stage instead of letting the queue grow (0 drops at
  weak-signal load).
- **CPU on the DMA path** (sessions/2026-12-06/cpu/NOTES.md, cpu2/NOTES.md): the timeline's loops in NEON, the
  sync template's search once per template change, the plan in the reader's thread, the timeline's sums by place;
  350 -> 325 % of 400 % in mode 59, recording no longer loses fields (it lost 16 - 20 %). All bit-exact
  (dmaperf checksums identical on 13 recordings, x86 / A55 NEON / A55 scalar).
- **Still open**: a watchdog inside the radio image (a line-time guard is built and tested, not shipped); frames
  lost at a deep CPU clock cap (1104 MHz); a narrow mode that combines both antennas' samples is in development
  (not in this release); LOW DELAY stays experimental and off. Done since: the 60-minute soak of the release build
  with recording to the SD card (3656 s locked, 0 lost / 0 dropped frames, memory, threads and files flat, the
  recording split into four files), and a simulated hand-cover test (one antenna's gain turned down by about 48 dB
  and 20 dB in the radio: the radio moved to the other antenna, the picture stayed locked, 0 lost / 0 dropped).

- **Display: LOW DELAY** (experimental; docs/LATENCY.md "Low delay: rows ahead of the beam"). Between TEAR-FREE and
  LOWEST DELAY: rows go to the screen as they come, with Refresh Sync holding them a measured margin ahead of the
  scan-out, so every refresh still shows one whole field; whole fields (as TEAR-FREE) whenever that cannot be
  guaranteed. Capture to HDMI output on Sample path DMA with diversity: 12 ms against 26 ms (TEAR-FREE). TEAR-FREE
  stays the default. `AA_FIELD_MARK=1` (a test): a bar whose level counts the fields, for capture-card checks.
- **Sample path DMA with antenna diversity: the endless step** (mode 59; sessions/2026-12-06/step/NOTES.md). The
  radio's receive step restarted once a field: 45 us of dark stream (the "sweep hole", parked in the vertical
  blanking by the hole control) and a reload of gain and tuning. On the raw stream half of those holes were followed by
  an antenna change of the radio's AUTO (54 % of all its changes fell within 0.3 ms after a hole, 2 % of the time), which
  then stayed on the other antenna until the rule let it back. Now the step is made endless once the gain has settled
  (BB+0x980 written to 1 behind the running count, and back to the field's length 30 ms later: the count is past it and
  is never matched again): no holes, no reloads. The receiver takes over what the restart did: the automatic gain
  writes the two chains' gain words itself (BB+0x014, one byte an antenna: A = byte 1, B = byte 0; a change in the
  field's blanking by the line timing when there is one), a tune / AFC move is one restart with the engines held,
  timed to the vertical blanking (the wait's end at a real-time priority; the receive-filter change of the demodulator
  at that restart's hole; the AFC's dead band is 150 kHz for 2 s here, every move being a hole), and a watch
  makes the step endless again if holes come back at a field's rate. The hole control and the step guard idle. A
  channel search and the stop leave it with a held restart. `AA_ESTEP=0`: the restarting step as before. Status line
  "step | endless on: ...". Each antenna's own gain is prepared (`AA_PG=1` "floor", `AA_PG=2` "equal",
  `AA_PG_FLOOR`, `AA_PG_MAX`) and stays off: the radio's AUTO compares the levels as read, so the antenna given more
  gain wins, and that is the weaker one (VTX in pit mode: C/N 21.6 dB off, 19 dB "floor", 17.0 dB "equal").
- **The radio's temperature** in MENU > INFO ("Temperature 52 °C, radio 49 °C"): the NTC at the radio's RF front end
  (its aux ADC, channel 4, with the stock table), read every 30 s with the DMA sample path, where a request costs the
  stream nothing (`AA_RTEMP=seconds`; with the standard path only when set: a reply interrupts that stream for
  ~0.2 ms). `aa_radio_temp_c()`; "aa: radio temperature ..." in the log.
- Fix: "measurement step stalled" (the radio's receive step stopped restarting: gain and tuning frozen until the
  guard's restart, up to 3 s later; radio lab 2026-12-06, sessions/2026-12-06/fwdeep/NOTES.md). The step ends when its
  tick counter equals the length register and the counter does not wrap, so a shorter length that the radio takes in
  the last ticks before a restart is never matched. The hole control (sweepctl) wrote its lengths at any moment:
  d / 25912 a write for d ticks shorter (0.6 % for a walk's 150 counts, 20 % for a change from PAL to NTSC). A shorter
  length now goes out only where the step is known to be clear of those ticks (the last hole's place against the
  stream's head, and its field line against the radio's main-loop moment at field line 10); where that is not known
  (no hole seen in the last 40 ms, no vertical lock) it goes out with the radio's engines held, which cannot stall
  (POKE flags 3: held, no reply; the hole is then walked back to its place as usual). Longer lengths as before.
  engine/tests/restart_test.c checks the plan (step_len_plan). The guard stays.
- **Sound on Sample path DMA** (experimental, off by default; sessions/2026-12-06/audio/NOTES.md). SIGNAL > Audio
  (shown with Sample path DMA): OFF / ON (6.5 MHz) / ON (6.0 MHz). ON decodes the transmitter's FM sound subcarrier
  from DMA wide's 22.4 MS/s frequency samples (engine/dma_audio.inc: the subcarrier mixed down in blocks in
  the demodulator threads, then on the sound thread a channel filter, fine tuning that follows the subcarrier within
  +-80 kHz, a squelch, the discriminator, 48 kHz, 50 us de-emphasis) and plays it on both HDMI channels, the output
  buffer held near 15 ms so that it stays with the picture. Without a subcarrier (a VTX without a microphone) the
  squelch stays closed: silence, as before. Not with the narrow filter (it cuts the subcarrier off) and not on the
  standard path. With the setting OFF nothing of it runs: dmaperf's grid and field checksums are those of before.
  Not yet heard from a real transmitter: the bench VTX sends no subcarrier; tested with a synthetic one put into
  recorded and live samples (`ARDSP_AUDIO_INJ`). `AA_AUDIO_KHZ` holds over the menu for a run; `ARDSP_AUDIO_FS`,
  `_DEEMPH`, `_SQ`, `_AFC`, `AA_AUDIO_LEAD_MS`: level, de-emphasis, squelch, fine tuning, buffer.
  On the box (mode 59): the sound thread 5-8 % of a core at real-time priority 1 (`AA_AUDIO_RT=0`: ordinary, it
  starves), the workers a few % more; no frame dropped in 3 x 80 s, the test tone clean on the capture card.
- **Sample path DMA with antenna diversity** (experimental; sessions/2026-12-06/divfinal/NOTES.md). With the radio
  image `analogascention-dmadiv.img` installed (firmware/README.md; `analogascention-ctl` takes it before
  `analogascention-dmawide.img`), SIGNAL > Sample path DMA runs STREAM mode 59: one 16-bit tap read on an exact
  24-cycle grid, both antennas through it (the radio swaps its chains at the taps). Antenna AUTO is decided in the
  radio before every line (the other antenna probed once a unit; symmetric rule, 1.5 dB), and the change is written
  into the line sync from the receiver's line timing (LSYNC 0x0c5a004b, ten times a second), so the antenna step is
  not in the picture; Antenna A / B hold one; the Narrow filter setting is not used in this mode (wide always). Without that image, or when the mode is refused, the receiver runs
  mode 43 as before. `AA_DMA_DIV59=0`: mode 43 even with the image; `AA_RDIV=0`: changes at the unit change;
  `AA_RDIV_PL=0`: one decision a unit; `AA_RDIV_HY` (41): the rule's hysteresis in percent over 100;
  `AA_RDIV_PE=0`: a probe every 8th unit. The status lines say "mode 59" and "antenna AUTO / A / B".
- **Refresh Sync is gentle with the screen** (docs/LATENCY.md "the lock's styles"). An Adaptive-Sync monitor (ASUS
  VG27AQ5A) flickered over its whole screen with it: the lock changed the frame length on ~15-18 % of refreshes, by up
  to 4 lines and in jumps of up to 8 when pulling in, and let go at once. Now (style gentle, AA_VSYNC_STYLE=1, the
  default): in step the frame is the rate's own whole lines (at 1080p59.94 the mode's own) while the phase error is
  within a 0.45 ms band, then one line more or less until it is back (model: ~40 changes a minute instead of ~900);
  never more than one line of change from one refresh to the next; pulling in within +-2 lines of the rate's frame;
  with nothing to follow the rate is kept 3 s (a channel change is not a release and a new start); letting go is a
  line a refresh. The vblank sits ~0.15 ms later on average. AA_VSYNC_STYLE=0: the classic lock; 2: smooth (every
  refresh, one-line steps). AA_VSYNC_SLEW / _STEPLINES / _PULLLINES / _HOLD_MS / _BAND_US; debug hook `lockstyle`.
- **No display mode change after lock on NTSC, and the DMA picture bridges a stall** (sessions/2026-12-04/dma16/NOTES.md,
  RESUME 29).
  - The menu's stored mode (rate automatic), applied ~1 s after the start, picked 60.000 Hz from an early camera-rate
    fit (30 - 60 fields, reading ~0.05 - 0.1 % fast) and changed the 59.94 display to 60: a modeset of ~220 - 245 ms
    while receiving. The camera's rate is now taken only from a fit over 100 fields or more (AA_CAM_FIT_MIN), and a
    display rate in the camera's class within 45 mHz of it is kept (AA_CAM_KEEP_MHZ).
  - A modeset no longer runs on the DMA plan thread's core: the display thread moves to core 2 only (AA_MODESET_CPUS,
    was "12"). Receiver frames lost per 59.94 <-> 60 modeset: ~240 on core 0, 38 - 96 on core 2.
  - DMA: after lost frames the tracker coasts the hole at its measured line spacing (ARDSP_GAPLL) and the wide
    timeline keeps its offset (ARDSP_DMAW_GAPKEEP); narrow came back ~52 samples off after 400 lost frames and
    re-acquired. The app logs each modeset with its time, the camera's rate and the frames the receiver dropped.
- **Refresh Sync on by default and in the menu again** (docs/LATENCY.md, 2026-12-05). Without it a field waited
  p50 15.6 ms for its vblank on the box (1080p59.94, DMA wide): the slow 59.94 beat left the phase at its worst. With
  it: about 2.5-4.5 ms, capture -> HDMI out about 21-23 ms instead of 34. A settings file of version 6 or older with
  Refresh Sync OFF is turned ON once (version 7); `AA_VSYNC_LOCK_MENU=0` keeps it hidden and off. If a screen
  flickers or blanks with it, turn it OFF in SIGNAL > Display.
- The lock's margin follows how late the fields come (99.9th percentile over the last minute + 0.25 ms; lowest
  delay the 99th): DMA wide dropped 1.1 % of its fields with the fixed 1.8 ms. `AA_VSYNC_ADAPT=0` or a given
  `AA_VSYNC_MARGIN_US` / `AA_VSYNC_FLIP_MARGIN_US`: fixed margins.
- `AA_FLIP_ROWS=1` (off): flip mode STEADY writes a field's rows as they come; no net gain on DMA wide.

- **Sample path DMA from the menu is the 16 MHz wide stream** (sessions/2026-12-04/dma16/NOTES.md, RESUME 14).
  - SIGNAL > Sample path DMA makes `analogascention-ctl` load `analogascention-dmawide.img` (new:
    `firmware/open8030-analog-dmawide.patch`, image `3a295a1c...`, the development image "zi"; reproducible with
    `build.sh`). The receiver asks for STREAM mode 43 and decodes the wide filter on the timeline (ARDSP_DMAW on),
    the Narrow filter setting as on the standard path. Before, the menu loaded the mode-29 image, narrow only; that
    image (`analogascention-dmastream.img`) is still taken when the new one is missing, and mode 29 then as before.
    Test switches: AA_DMA_MODE=29 / 37 / 41 / 43 (that mode only), AA_DMA_WIDE=0 (narrow only).
  - Antenna on mode 43: the stream carries antenna A. Antenna B (held) restarts the stream as mode 29 on chain B
    with the narrow filter; A or AUTO goes back to mode 43. AUTO stays on A (no per-field switching on this
    stream). The Antenna row shows on the DMA path, with "DMA: AUTO stays on antenna A; B uses the narrow filter"
    under it. Diversity stays hidden.
  - Narrow filter OFF after narrow (ALWAYS / AUTO, or antenna B on DMA) writes the wide filter code again; it stayed
    at code 3 (both paths).
  - Diagnostic capture on DMA: the DMA frames as AADR records (`stream.aadr`, 2600 frames = 0.65 s); it was empty.
  - Status: a second DMA line per status interval (stream mode, antenna, picture MS/s against the 8.40 MS/s grid:
    ~8.35 = all of it on the 16 MHz stream; chain B's level against A from mode 43's probes). Reception log: the
    lock column is the picture flag on DMA too; the options line names the stream mode and chain.
  - The ctl tells the receiver the image it loaded (AA_RADIO_IMAGE: SYSTEM > Radio image, the diagnostic capture),
    and its choice of image now stays in the receiver's log (it went to the `.prev` log). The release, the Buildroot
    package and the add-on carry `analogascention-dmawide.img` instead of `analogascention-dmastream.img`.
- **Sample path DMA, narrow codes: a sample timeline layer** (`engine/dma_tl.[ch]`, contract in
  docs/DECODER_INTERFACE.md, measurements in sessions/2026-12-04/dmadata/NOTES.md).
  - What it does:
    - turns the AAD1 frames into one record per native sample read, with its native index, the samples missing
      before it, and a confidence;
    - works on any radio image (1024- or 4094-item blocks, with or without stamps);
    - decides each block reload without the colour burst, so it works on dark scenes.
  - **It is now the narrow hold count** (`ARDSP_DMATL=0`: the counts before). On the radio's dark clips, edge sd drops
    from 1.15-2.57 to 0.90-1.51 holds and fewer lines are lost. On the owner corpus it is on a par.
  - The samples put in at a reload are no longer used for frequency (`ARDSP_DMAGAPMASK=0`: as before).
  - Perfect reload decisions (an offline ground truth, `tools/dmagt.c`) do not bring the DMA-N edge sd near the
    standard path's 0.41. The remaining error is the decoder's own, for the new decoder to fix.
  - The standard path is unchanged.
- Sample path DMA, narrow codes: colour (sessions/2026-12-04/dmacolour/NOTES.md).
  - Cause of the jittery verticals and the missing colour: the radio's DMA reads the tap in blocks of 1024 items, and
    between two blocks the reads stop for a time that varies with the bus (3.06 holds sd 0.74 on the owner's VTX).
    The first read of a block is always a new hold, so nothing in the reads shows the gap; the read-by-read count lost
    or doubled a hold at about a third of the block starts, once a line. The colour burst jumped 115 degrees on 27 % of
    the lines, and the colour killer kept the picture black and white.
  - New block-aware count (frame_dma.inc dma_narrow_blk; ARDSP_DMABLK=0 = the read-by-read count). The block size is
    found from the reads (1024, or dmaradio's 4094-item images). The holds inside a block are counted, the time is the
    count itself (250/7 cycles a hold), and 2 holds are put in at each block start. The colour burst then corrects
    each block start: a line's burst against the line before's moves 115 degrees a hold (NTSC; 142.5 PAL, which also
    needs the V-switch parity). 87 % of the block starts are decided this way; the mean gap is learnt from them.
  - Used from C/N 13 dB down to 11 dB; below that, the read-by-read count, whose sync held better at C/N 7.
  - Owner's VTX (colour scene, C/N 19, replayed): burst line to line sd 59.5 -> 24.2 degrees (standard path 24.4).
    Lines with a jump over 45 degrees: 26.7 % -> 2.8 % (standard 6.3 %). Mean chroma 0.29 -> 4-5.7 (standard narrow
    10.2, wide 8.4). The picture is in colour. Sync is a little worse in the replays: edge sd 1.12 -> 1.2 samples,
    hsync 87 % -> 85 %, more lines lost. On the box (dark scene, 55 s): hsync 62 -> 80 %, vertical resyncs 22 -> 0,
    lines lost 522 -> 1403. Weak (C/N 7): unchanged. The short dark clips from dmaradio acquire worse (open).
  - The DMA header's format level 2 (dmaradio's stamped images) is parsed: a 54-byte header with the block stamp.
    The stamp is not used yet. The reader thread keeps up on the box (0 frames lost).
  - Test switches: ARDSP_DMABLK, _DMABLKDEC (0 = no burst decisions), _DMABLKG0, _DMABLKCN, _DMABLKRES, _DMABLKLATE,
    _DMABLKB (block size), _DMABLKDBG, _DMABLKGRID; AA_LO_OFF (LO offset, kHz).
- DMA radio lab (sessions/2026-12-04/dmaradio; lab image only, not the product image). `firmware/dmalab/`: the DLAB
  request (DMA programs from the host with every source, LLI and handshake checked on the radio), a clock log, and
  the DMA stream with a hardware stamp per 1024-item block (BB+0xe90 read by the DMA; AAD1 format level 2, 54-byte
  header). `tools/dmaradio/`: the box drivers (aalab, aadmarec2) and the analysis scripts. Measured:
  - no BB DMA request line exists (handshake scan 0x00-0xff): the DMA free-runs;
  - with no other bus traffic the read timing is exact: 24 cycles a read, a longer spacing every 15 reads, 96 cycles
    per block boundary (the stream's -3.6-sample steps);
  - native tap rates locked to the radio clock: 11.2 MS/s (codes 0-3), 22.4 (code 4), 44.8 (code 5);
  - code 4's channel filter is +-8.85 MHz at -6 dB (the 15-18 MHz analog IF); code 5 is noise-dominated;
  - BB+0xe90 is a 100 MHz frame timer that resets every 17.039 ms;
  - two DMA channels share the bus in 16-read runs (8.3 MS/s a chain).
  - stream images (lab): n4094 (4094-item blocks: 4x fewer reloads, 16.19 MS/s), s4094 / s1024 (a BB+0xe90 stamp
    LLI after every block, AAD1 level 2); all streamed clean on the box. The stamp fixes each block's first read to
    +-0.5 hold (95 %), without accumulation.

- Fix: transmitters without a clamp, and with a pre-shoot before the sync edge, locked slowly, rolled and froze (a
  tester's whoops on 0.1.0-beta4: "long to lock, loses the lock when I shake or invert the whoop, the C03 and the Air
  camera whoop do not lock at all"; sessions/2026-12-04/testerfix/NOTES.md). Their two diagnostic captures (C/N 25 and
  33 dB) replayed with the receiver's settings: beta4 saw 43 "fades" a second on a strong signal (each one held the
  picture; 3 lock losses a second), never found the vertical interval (the picture rolled; beta3 too), and its line
  loop fell back to the template ~50 times a second, so the picture flag (LOCK, AUTO's input) was almost never on.
  Not a low deviation (the sync is 0.86 of the owner's).
  - Line DC offset (ARDSP_LDC=0: off). Without a clamp the whole line moves with the picture's brightness, by up to
    0.9 of the sync height within a few dozen lines. Each line's offset is now followed (tip against the lock's level,
    from lines whose tip and back porch have the sync's height), and the tests that want the tip at the lock's level
    (the loop's edge test, the fade flywheel's vote, the vertical interval, the mid-line pulses) take it into account.
  - Pre-shoot (ARDSP_PRESHOOT=0, ARDSP_PRESKIP=0: off). A dip of up to 7 MHz in the samples just before the sync edge
    read as the edge 6 - 14 samples late. Above ~14 dB of C/N a line with such a dip before its edge (a sample 0.3
    sync heights below the porch) is neither measured nor counted against the loop (its edge does come later on that
    radio path); on a line whose DC offset is at work, a tip overshoot of over half a height is held at the tip.
  - A fade starts only while the signal is gone or weak: the last frame's C/N estimate, or the running one, below 16 dB,
    or nothing received (ARDSP_FADECN=dB; 0: on any signal, as before). Missing pulses on a strong signal are the
    tracker's own trouble and are left to the line loop, as before the fade flywheel; a hand over the antenna or a turn
    of the quad still starts one.
  - Offline, the tester's captures (beta4 -> now): hsync 98 / 76 % -> 98 / 91 %, lock losses 0 / 3 -> 0 / 0, fades 0 /
    43 -> 0 / 0, vertical interval found 145 / 0 -> 145 / 100 lines, fall-backs to the template 52 / 31 -> 0 / 2 a
    second, colour burst 0.50 / 0.04 -> 0.50 / 0.33 MHz, picture flag first on never / 260 ms -> 72 / 100 ms (on 0 / 2 % -> 93 / 68 % of the time). The owner's
    recordings unchanged or better (dmacorpus std / stdf / cpuw / cpun: same hsync within 0.01 %, a false fade and lock
    loss fewer on f_std_1); acqtest, snowtest (0 % on snow) as before.
  - make whooptest (engine/tests/whoops.py): the two captures against those limits; skipped without them
    (AA_TESTER_DIR, a local directory outside the repository). rxfile RX_FADES=1: the fade and fade-hold counts.

## 0.1.0-beta4 (2026-12-04, pre-release)

The reception release: both antennas used (diversity per line), the narrow filter with AUTO, the weak-signal decoder,
fast sync after a fade, PAL lock and colour, Field display STEADY, the wider picture controls, and a reception log
next to every recording. The defaults are the settings the owner flew with on 2026-12-04 (settings version 6). Tested
on the PC (the full test suite) and on one Caddx Ascent VRX Pro with the HDMI capture card (an NTSC and a PAL camera,
one VTX), and flown by the owner with these defaults. Not measured yet: range against a standard analog receiver.
Still open: DVR recordings are clamped to 16..235 while tagged full range; a few dots at the picture's left edge in
Diversity PER LINE; the narrow filter can leave dark patches on bright OSD lettering with some transmitters; Sample
path DMA (experimental) gives a grainier black-and-white picture and uses far more CPU than the standard path.

- Packaging: the Buildroot package and the release carry the radio image's DMA-stream variant too
  (`analogascention-dmastream.img`, `121c035b...`, installed next to `analogascention.img`), so SIGNAL > Sample path
  DMA works on an fpvOS image; with a local checkout it is installed when `firmware/` has it. The add-on bundle keeps
  the default image only (Sample path DMA falls back to the standard path there).
- Narrow filter AUTO, faster (sessions/2026-12-04/narrowfast/NOTES.md).
  - Decided every 10 ms on the gain thread (was 50 ms), and the gain's 150 ms pause after a change no longer stops it:
    that pause made 11 of the owner's 66 takeovers 205 - 235 ms. Box: request -> filter taken 10 - 21 ms (was 50 - 61,
    up to 235).
  - Wide -> narrow when the wide filter fails: no picture flag for 40 ms (was 0.2 s), the lock lost, fewer than 30 %
    of the last ~64 lines with their sync edge in place (new ardsp_stats_t.edgeq), or a fade coasted with a carrier
    there, each for 20 ms; 1 s when there was no picture in the last 5 s. Offline (four recordings x 3 seeds, C/N 3 -
    14 dB): no 40 ms gap in the picture flag at 9 dB and above. The level used is the lower of the amplitude C/N and
    the envelope's C/N. Narrow -> wide unchanged in rule (2 dB above where wide failed, falling 0.2 dB/s), held 30 ms.
    The log counts switches in the last minute and times each one ("AUTO: narrow picture N ms after the decision").
  - The tracker takes a filter change at the radio's next sweep hole when it is seen (hole-exact), and pulls the line
    loop in on the template at every filter change (ARDSP_RFPULL, 2; 0 = before): box, narrow <-> wide every 1.5 s at
    a good signal: lock losses 23 -> 3, fade restarts 344 -> 10, disturbed HDMI frames 148 -> 92 per 20 s.
  - Test switches: AA_NARROW_Q / _Q_MS / _FADE_FLOOR / _STRONG, AA_NARROW_TOGGLE=S (narrow <-> wide every S s).
- Settings version 6: the owner's flown reception settings are the defaults (Narrow filter AUTO, Weak signal assist
  AUTO, Fade hold 1 s; narrow colour, robust levels, click repair and low-signal sync always on, ARDSP_* overrides
  for tests). The RECEPTION TESTS rows Narrow colour, Robust levels, Click repair and Low-signal sync are gone; the
  section is RECEPTION; Sample path stays, last, "DMA (EXPERIMENTAL)". A version 5 file keeps its values; OFF in
  Narrow filter, Weak signal assist and Fade hold becomes the new default once.
- Click repair: a variant gated on weak samples (ARDSP_CR=4) and the across-line repair (ARDSP_CI=1) measured against
  the current rule (rxbench, NTSC/PAL and the narrow recordings, 4 - 12 dB, 2 seeds): no gain (within 0.1 dB, worse in
  narrow), not adopted. rxbench prints white / black clicks per field (runs of |error| >= 64).
- rxfile RX_QLOG (per frame: sync vote and edge quality, picture flag, fade, C/N), RX_SWITCH=FRAME:N:MHZ:1 (at the
  next sweep hole).

- Faster sync: the picture after a fade, a VTX switched on, a retune and a cold start comes back much sooner
  (sessions/2026-12-04/fastsync/NOTES.md). Offline times: make acqbench (tools/acqbench.py, the owner's four wide
  recordings, medians, ms from the moment the signal is there to the first right field), old -> new.
  - Fade flywheel (ARDSP_FADE=0: off). A hand over the antenna or a turn of the quad: before, the tracker took the
    noise for sync pulses for up to ~0.5 s, its levels followed the noise, and when the carrier came back the lock was
    lost and acquired from cold, often twice. Now ~32 lines without sync pulses where the lock has them (tip and back
    porch at the lock's levels; a line with next to no samples, as with nothing received, counts as none) start a
    fade: levels and template go back to the last good stretch, lines and fields coast at the camera's rate, nothing
    is learned from the noise and no loss counter runs; 16 of 32 lines with pulses in place end it with the vertical
    and colour lock it had. A pulse elsewhere (another transmitter) is acquired at once; after ARDSP_FADEMS (5000) ms
    the lock is given up. The receiver reports no lock while it coasts (NO SIGNAL after 0.5 s as before). Carrier gone
    300 ms: 39 / 71 / 125 -> 29 / 25 / 36 ms (clean / 12 / 8 dB); 1.5 s: 124 / never in half the runs / 151 -> 29 /
    25 / 45; colour back 1 - 2 ms after (was 6 - 21); locked on noise 300 - 475 ms -> 2 - 40. On the box (gain held
    at 0 for 0.3 - 3 s, capture card at 60 fps): the picture is back in the first frame, in place and in colour (was
    100 - 650 ms of grey, torn and rolling black-and-white frames).
  - Boot check on in the receiver (ARDSP_BOOTCHK; was on only offline): a VTX switched on / back in range after
    noise locked within 2 ms on the noise's stale window and lost it again: never (in half the runs) / 479 ms -> 67 /
    99 - 113 ms.
  - Provisional vertical anchor (ARDSP_VPROV=0: off): the first start of the equalising pulses after a lock sets the
    field line at once instead of after the loop has settled and three readings agree: first field 106 -> 60 ms; right
    picture cold start 129 / 223 / 185 -> 79 / 99 / 136, retune to a live channel 139 -> 69, channel away 150 ms and
    back 129 -> 55. The first fields may be a line off until the exact anchor (no vertical lock until then).
  - Gain in a fade: the automatic gain goes at most 6 counts above the lock's while the tracker coasts (it would
    follow the noise up and the returning carrier clip for a few steps; not yet seen on the box); clipping over 10 %
    is acted on at the first reading.
  - The log says per acquisition "ardsp: picture N ms after the <loss|retune|start> (lock M ms, ...)" and per fade
    "ardsp: fade of N ms bridged" (stream time).
  - make acqbench / make acqtest: time to picture per event (rxbench event: cold, retune, drop, appear, chan;
    RXB_DEAD=1 nothing received instead of noise) and its regression limits. snowtest: 0.0 % locked on snow in every
    kind; rxbench: lock held without loss down to 4 dB (before: none), PSNR +0.05 .. +3.5 dB.
- Menu settings for the reception tests (SIGNAL, after Narrow filter; sessions/2026-12-04/settings/NOTES.md). Their
  defaults are the receiver as it was before the weak-signal work: wide filter, colour, the older decoder. Each one
  takes effect at once, except Sample path (a restart of the receiver, ~4 s after the last change).
  - Narrow colour ON (default) / OFF (narrow_colour): colour with the narrow filter, with its own colour killer on
    the burst. The filter passes one of the two chroma sidebands over most levels, so the colour comes out at half
    saturation and turned by ~38 deg; now turned back (ARDSP_NHUE = -38) and at 0.7 of the gain. Scored against the
    wide filter on s_narrow_1 (chroma rms error, black-and-white = 13.2): 12.5 / 14.8 / 18.4 clean / 10 / 7 dB of C/N
    (was 17.4 clean): as good as no colour on a clean signal, noisier when weak.
  - Robust levels OFF (default) / AUTO (robust_levels), Click repair OFF (default) / AUTO (click_repair), Low-signal
    sync NARROW ONLY (default) / ALWAYS (low_signal_sync): the three weak-signal demodulator changes below, one by
    one; OFF = as before them (click repair with the weak-signal assist's older rule).
  - Sample path STANDARD (default) / DMA (TEST) (sample_path): DMA needs the radio image 121c035b in the receiver's
    firmware directory; the receiver restarts itself (analogascention-ctl restart) to change it.
  - Narrow filter AUTO, rewritten for colour first and fast switching: narrow when the wide filter has had no picture
    for 0.2 s (1 s if it had none in the last 5 s) while the level is below 15 dB, or when the level falls by 6 dB
    within 0.25 s to below 9 dB (a hand over the antenna), or below 4 dB for 0.1 s; wide again as soon as the level
    is 2 dB over the level the wide filter failed at (at least 9 dB; that memory fades by 0.2 dB/s) for 0.1 s; 0.2 s
    between changes. The filter itself goes over in 50 ms (next sweep hole), without a lost line: AUTO used to need
    0.3 s to go narrow and 3 s or more to come back. AA_NARROW_AUTO=1: the earlier rule; AA_NARROW_LOSS_MS, _MARGIN,
    _DROP: the thresholds. The log says when a filter was taken over and why AUTO switched.
  - Narrow filter: no colour on and next to bright OSD lettering (cells reaching 180 of 255, or a step of over 50
    within 4 pixels: ARDSP_NOSDC / _EDGE), where the filter's edge made magenta and green letters.
  - Sample path DMA: the picture flag (NO SIGNAL panel, AUTO) follows the line loop's tracking instead of its
    steadiness on the sync edge; the owner's test showed NO SIGNAL over a locked picture. A log line says when the
    loop tracks without the picture flag, and why.
  - rxfile / rxbench: RX_WEAKDEC=rlev,cr,lowsync and RX_NCOLOUR=0/1 set these as the menu does. Debug hook commands
    ncolour, rlev, cr, lowsync, afc WIDE NARROW (10 kHz). analogascention-ctl restart; it reads sample_path from
    /etc/analogascention.conf when no test setting names one.
  - CPU path byte-identical to before on the eight recordings (rxfile luma, chroma and stats), with and without the
    menu's defaults.
- Fix: Sample path DMA never synced with Narrow filter AUTO (sessions/2026-12-04/dmafix/NOTES.md). On a good signal
  AUTO keeps the wide filter, and on the DMA path wide is DMA-W, decoded at ~1.6 of 16 MS/s (~80 % of frames dropped):
  the lock was lost all the time and the screen stayed black. The DMA path now always receives with the narrow filter
  (code 3), the channel search included, whatever the Narrow filter setting (log: "aa: sample path DMA: receive filter
  NARROW"; AA_DMA_WIDE=1: the setting as on the CPU path, a test). On the box: LOCK within ~60 ms, 8.4 MS/s.
  - DMA time base: the radio's frame stamps jitter far more on the box than the reads do (1063 cycles sd in a +-2000
    swing every ~30 frames, against ~32 cycles for the reads by the hold count); settled, the anchor now follows them
    at 1/128 a frame and the rate critically damped (ARDSP_DMATB=0: the earlier smoothing). The owner's live DMA
    recordings replayed: lock losses 4 / 3 -> 1 / 5, fades 9 / 21 -> 1 / 0, sync edge sd 1.38 / 1.43 -> 1.11 / 1.08
    samples; live ~3.7 -> ~0.5 losses a second. The synthetic DMA streams unchanged (edge sd 0.22).
  - Still worse than the standard path on the owner's VTX: the sync edge 1.1 samples sd against 0.3 - 0.4 on the CPU
    path (steps of ~3.6 samples once a line or so, not found), no colour, grainier picture; the reader thread uses
    85 - 89 % of core 3. The Sample path setting stays an experiment; the standard path is the one to use.
- DMA-N (sample path DMA, narrow code; still the expert option, off by default) runs in real time on the box, and its
  picture no longer stops at ~31 dB (sessions/2026-12-04/dmaopt/NOTES.md).
  - Timing from the hold count: kept sample j is at tc + j Th on the radio's 35.85-cycle hold clock instead of at its
    read's time (the DMA's reads wander by tens of cycles). Where the count can go wrong (each equal read, each end of
    the receiver's off time) the step in the reads' mean offset from the count says by how many holds; those are
    undone largest first. rxbench, luma PSNR against the ideal reference: 33.1 -> 38.5 dB (NTSC) and 33.2 -> 38.8
    (PAL) at 20 dB C/N; over the CPU path (wide) +6.3 / +6.9 dB at 4 dB, +3.2 / +4.7 at 8, +4.7 / +5.0 at 12, -0.9 /
    +1.3 at 20 (NTSC / PAL). Known limit: a stream with no noise at all (synthetic, quantisation only) loses the count
    on NTSC (28 dB); fine at 50 dB C/N.
  - Speed on the box (A55, us for 250 us of signal, strong / noise): plan (reader) 256 / 250 -> 162 / 166, work 1003 /
    1216 -> 311 / 374. NEON and ARDSP_SCALAR give the same bits. With the DMA path the third worker runs on core 0
    (with the tracker) instead of core 3 (with the reader), where it held up every frame after its own
    (AA_DMA_W3CORE3=1: as before).
  - On the box, noise only (VTX off), 11 min: 8.38 of 8.4 MS/s decoded (0.1 % of the frames dropped, 0.15 % lost on
    USB; before: 1.8 MS/s), workers 64 / 66 / 42 %, tracker 38 %, the reader (all plans, core 3) 86 %, box 77 %, SoC
    62 C; read -> consumed p50 / p90 / p99 1.16 / 1.67 / 2.15 ms (CPU path 1.44 / 1.91 / 2.40); LOCK on snow 0 of
    672 s. The reader is the limit (aim was 80 %).
  - Fix: false LOCK on snow while the decoder drops frames (seen live: DMA-W, overloaded, LOCK in 221 of 361 s;
    DMA-N before this change in 19 %). A dropped frame's time is filled with empty samples, so acquire()'s fold had
    a fraction of its samples and its noise passed the sync test now and then. A fold whose span is less than 70 %
    samples is now made longer (up to 3.4x) to about a full fold's samples. rxfile RX_DMADROP=P drops P % of the
    DMA frames before the plan (offline: 21 - 56 % locked at 77 % drops -> 0 %). Unchanged otherwise (CPU path
    byte-identical; ARDSP_ACQFULL=0: as before).
  - DMA-W stays below the CPU path in picture and needs ~6 cores (work 1.45-1.59 ms a 250-us frame): narrow is the
    DMA mode (NOTES, section 5).
  - make dmaperf: the DMA stage 1's cost per pass on AADR recordings (build/dmaperf, build/dmaperf-a64 for the box).
  - CPU path byte-identical (7 recordings).

- Fix: LOCK on snow (no transmitter) with the low-C/N sync acquisition (sessions/2026-12-04/snowlock/NOTES.md). On the
  box with the VTX off, the receiver showed LOCK in 74 % of the status seconds wide, 55 % narrow ALWAYS and 56 % AUTO
  (32 % in the first measurement): the no-signal screen came and went, and a "PAL" lock could change the display mode.
  Cause: the acquisition's folded line has an empty stretch where the line-synchronous capture pauses (the same place
  in every line once the radio has been given a line timing); it was filled in from the bins either side, and on snow
  the samples just before and after a pause stand up to +5 MHz off the mean, so the fill became a 2.7 us "sync pulse"
  2 - 3 MHz high that passed the "is there a sync pulse" test. Each false lock sent its line timing to the radio, which
  keeps the pauses on that lattice: a loop. The low-C/N sync acquisition did not accept the snow itself, it kept each
  false lock on the pause lattice long enough (with ARDSP_LOWSYNC=0 the pauses drifted through the fold and the box
  showed 1.3 %). Now the test counts only bins with samples of their own, at least 3 bins from a pause (ardsp.c
  acquire(); ARDSP_ACQREAL=0: as before; ARDSP_ACQDUMP: every attempt's folded line). On the box, 10 min each on
  snow: LOCK in 0 of 661 s wide, 0 of 661 narrow ALWAYS, 0 of 663 AUTO (not one acquisition); CPU unchanged. Offline
  on 66 snow recordings (5.3 GB: 300 s CPU wide / narrow ALWAYS / AUTO from the box, 24 s DMA narrow / wide): locked
  45.7 / 56.5 / 56.3 % of the time before, 0.0 % after, in every kind. Still open: DMA-N (expert option) shows LOCK
  in 19 % of the seconds live while its decoder is overloaded; not reproduced offline (0 %), a different mechanism
  (the DMA stream has no line pauses). Weak signal unchanged: make rxbench,
  wide and narrow, every one of 372 runs identical to before except two narrow cold starts at 3 dB (one better, one
  worse); lock held to 4 dB and cold acquisition from 4 dB as in the weak-signal entry below. Byte-identical at strong
  signal (13 recordings). ARDSP_LOWSYNC stays on.
  - make snowtest (engine/tests/snowlock.py): the snow recordings through build/rxfile, at most 2 % locked per kind;
    the corpus is too large for the repository (AA_SNOW_CORPUS, a local directory outside the
    repository): skipped without it. rxfile with RX_LOCKLOG prints a lock summary (locked time, status seconds).

- Sample path DMA (expert option, off by default; sessions/2026-12-04/dmaengine/NOTES.md). `aa_config_t.sample_path` /
  `AA_SAMPLE_PATH=cpu|dma`: with the radio image's DMA-stream variant (`firmware/open8030-analog-dmastream.patch`,
  loaded by the ctl as `analogascention-dmastream.img` from AA_FWDIR when the setting asks for it; not packaged yet)
  the engine reads one chain's tap at 16.15 MS/s without line pauses. New stage 1 `engine/frame_dma.inc`: AAD1 frames
  (holes, lost counts, chain switches), time base from the frame stamps, the wide code's native index per read (k = 1
  / 2, told from the step and a tracked read phase), de-duplication of the narrow codes' held values, rate-agnostic
  demod on a 16.8 MS/s grid, the same 8.4 MS/s output for the unchanged tracker. Diversity in DMA mode is per field,
  timed into the vertical blanking (a switch loses ~816 reads). An image without the DMA stream (no 'AAD1' frame
  within 0.5 s of the request) makes the engine use the CPU path. rxfile replays AADR recordings; rxbench `syn` /
  `runf` model the DMA sampling with the box's measured read jitter. The CPU path is byte-identical to before (7
  recordings).
  - Picture (rxbench, synthetic): DMA-N (narrow code, de-duplicated) +5.7 / +6.2 dB luma PSNR at 4 dB C/N and
    +1.3 / +2.7 dB at 8 dB over the CPU path (NTSC / PAL); DMA-W is worse than the CPU path (k decisions); above
    ~12 dB both DMA paths are below the CPU path (residual timing).
  - **Not usable yet on the box: the decoder does not keep up** (see NOTES: CPU per mode). Diversity model: per-field
    switching keeps only the slow (shadowing) part of the two-antenna gain; per-line selection on the CPU path is far
    ahead in fading. The CPU path stays the default.
  - Found on the box (noise only, VTX off; not from this change): with the low-C/N sync acquisition on for the wide
    filter (ARDSP_LOWSYNC, default since the weak-signal change) the CPU path shows LOCK on the snow in 32 % of the
    seconds (147 of 460); with ARDSP_LOWSYNC=0 in 1.3 % (2 of 149). rxbench's synthetic noise does not show it.
    (Fixed: see "Fix: LOCK on snow" above.)
  - Engine threads are named (`aa-reader`, `aa-worker1..3`, `aa-track`, ...) for per-thread CPU figures.

- Weak signal: three demodulator changes, on by default and only below their C/N thresholds (byte-identical above them
  and on every strong recording; no added latency, all per line). make rxbench, the four wide recordings, luma PSNR
  against before: +0.4 / +1.0 / +1.8 / +3.5 / +5.1 / +6.1 dB at 10 / 8 / 7 / 6 / 5 / 4 dB of C/N (6 dB: 17.3 -> 20.7 dB,
  OSD errors 27 -> 13 %); lock held down to 4 dB (was 6), picture usable down to 4 (was 6), and a cold lock acquired
  down to 4 dB (was 7, 740 ms; now 147 / 179 / 581 / 681 ms at 8 / 6 / 5 / 4 dB). Narrow filter: +1.2 dB and +10
  points of lines kept at 6 dB, lock held down to 3 dB (was 7); a 0.63x-deviation VTX: +5.0 dB at 6 dB. CPU: none at
  strong signal; while weak +9 % of the decoder's time on the host (the click repair, in the workers).
  - Robust tracker levels (ARDSP_RLEV: 2 default, below ARDSP_RLEV_CN = 16 dB; 1 always; 0 off): the sync tip,
    blanking and black are means of only the samples within ARDSP_RLEV_X = 0.75 sync heights of their last value
    (ardsp.c rlev_mean). Before, near the threshold the back porch's clicks wrapped whitewards and pulled blanking up
    by ~25 IRE at 6 dB: a dark picture with crushed blacks was the largest error at low C/N.
  - Click repair ARDSP_CR=3 (the new default; 1 the older rule, 0 off): a step more than half an alias from the median
    of the four around it takes the alias nearest that median, if within ARDSP_CR_NEAR = 0.4 of it (frame_v3.inc pass
    3b). Active below 15 dB of video SNR with or without the weak-signal assist; with the narrow filter only below
    ARDSP_NCR_CN = 10.5 dB (it costs 0.5 dB at 12 there). +0.3 .. +0.8 dB on top of the levels, more lines kept narrow.
  - Low-C/N sync acquisition (ARDSP_LOWSYNC) now on with the wide filter too (it was narrow only); no false lock on
    noise alone (rxbench -3 .. -20 dB).
  - The weak-signal assist (menu, AUTO) keeps the stronger noise filter and L5LOW; click repair is no longer its own.
    Together: +5.5 dB at 6 dB (was +2.0).
  - Tried and left off (sessions/2026-12-04/demod/NOTES.md): impulse concealment ARDSP_CI (fewer lines kept), leaving
    a click's sample out (OSD strokes lost; removed), noise-adaptive temporal NR tables (within 0.5 dB of the assist's,
    motion smear the same).
  - rxbench: big= / big_mse= (share and error of pixels 64 or more levels off).
- Weak-signal benchmark: make rxbench replays the owner's NTSC and PAL recordings (camera and OSD) with complex
  Gaussian noise on the radio's I/Q, 20 .. 0 dB C/N, and prints lines kept, fields locked, lock losses and relock
  time, luma PSNR and OSD glyph errors per step (tools/rxbench.c, tools/rxbench.py; --dev scales the FM deviation,
  --variant compares receiver settings). Today: lock held down to 6 dB (PAL 5), lost below 3 - 4, OSD illegible from
  5 dB; a lock is acquired only from about 8 dB.
- Weak signal assist AUTO acts on video SNR, the C/N estimate plus 0.7 x 20 log(deviation / 1.9 MHz per 40 IRE), below
  15 dB with 1 dB of hysteresis (was: C/N below 16). A BetaFPV-like VTX (1.19) gets it ~2.8 dB of C/N earlier: +0.4 ..
  +0.9 dB more PSNR at 15 .. 17 dB; the owner's VTX as before (within 0.1 dB, never worse). ARDSP_RXSNR=0: the old
  test. Byte-identical with the defaults and at strong signal.
- ARDSP_LOWSYNC (prototype): sync acquisition at low C/N, below 11 dB of estimated C/N (ardsp.c lowsync_on()). On
  by default with the narrow filter's picture only (holds the lock 1 dB further down there); off otherwise.
- SIGNAL > RECEPTION TESTS > Narrow filter OFF (default) / AUTO / ALWAYS (settings key narrow_filter; the file stays
  version 5). The radio's measurement step takes a +-4.3 MHz channel filter instead of +-8.7 MHz (BB+0x9f8[10:8] = 3)
  with the LO 1 MHz instead of 3 MHz below the channel: about 3 dB more C/N at the range edge (in pit mode a picture
  where the wide filter gives snow), but a black-and-white, softer picture. AUTO: narrow while the level says less
  than 9 dB of C/N, wide again above 13 dB; the level is each antenna chain's amplitude against that chain's own
  noise, which the receiver measures while there is no signal. The switch is glitch-free: filter and LO go out in
  one write right after a sweep hole and the decoder moves its levels by the LO step at the line where the signal
  shows it (emulated on the 2026-12-03 recordings, both directions: no line lost, no lock loss; the retune it
  replaces lost 1000 - 3500 lines). The narrow picture: luma ranges kept inside the filter's band, the softer luma
  filter, no colour (+12 .. +22 points of lines kept at 5 - 6 dB of C/N against the prototype's decoding, +0.4 ..
  +1.2 dB luma PSNR). The channel search measures in the wide filter. Wide-filter pictures are byte-identical.
  Test switches: AA_NARROW (1 always, 2 AUTO, 0 off; over the menu), AA_NARROW_DN / _UP, ARDSP_NPROFILE=0 (the
  prototype's picture), ARDSP_NCOLOUR=1, ARDSP_NLUMA, ARDSP_NBAND. make rxbench RXBENCH="--recs ntsc-n1,ntsc-n2
  --self-ref" benchmarks it; rxbench shift and rxfile RX_SWITCH emulate a switch.
- LO AFC: the tracked sync tip steers the LO (0.65 MHz above it, 2.65 with the narrow filter; +-50 kHz dead band,
  300 kHz a step, +-1.5 MHz in all), so a dark picture's sync tips stay off the receiver's notch at the LO; each
  step is the same level shift (no visible step; the old retune lost ~1000 lines). AA_AFC=0: off.
- Gain: the automatic gain stops at hint 97 (above it the radio's gain word is 0 anyway).
- Stalled measurement step guard (deep dive G1): no sweep hole for a second on a strong signal, or a gain change
  without effect, is checked once against the live gain word; if the step has stopped, one write with the radio's
  engines held restarts it (logged; at most every 3 s; AA_G1GUARD=0: off).

- PICTURE: wide ranges - Brightness -100 .. +100, Contrast 0 .. 300 %, Saturation 0 .. 400 %, Hue +-180 degrees, Gamma
  0.30 .. 3.00 (a real gamma), Black level AUTO or -5.0 .. +20.0 IRE in 0.5 IRE steps, and new rows White level
  (50 .. 150 IRE), Colour temp and Tint (white balance, -50 .. +50), Level colour fix (the level table against the
  radio's LO notch, OFF by default until checked on the HDMI capture), Sharpness PEAK 1 .. 4 (up to 1.6x at 2 MHz).
  All of it a table or per-line constants: with the defaults the output is byte-identical to 0.1.0-beta3.
- PICTURE > PRESETS > Goggle look: the picture rows set to a look measured against an ImmersionRC rapidFIRE and an
  RX5808 EVO on a tester's side-by-side recording (docs/COLOUR.md).
- PICTURE > SCREEN > Field display: STEADY (new default: the newest field woven with the one before, the newest alone
  where they disagree; picture and OSD still, no added delay), STEADY OSD (as before) or STEADY PICTURE (bob). PAL: the
  long field a row lower in STEADY OSD and in recordings, as camera and OSD chip count (it jumped 2.5 px); the decoder's
  PAL end-of-pulses anchor read the fields swapped (docs/LATENCY.md, "Field display").
- Keys: while a number is edited LEFT / RIGHT take the row's big step, and a held UP / DOWN goes over to it.
- Settings file version 5 (version 4's field_display left out: STEADY; version 3's gamma and Black level AUTO
  converted, in the slots too).
- Reception tests (research/reception/REPORT.txt; test build 0.1.0-beta4-test1), all OFF by default unless noted:
  SIGNAL > RECEPTION TESTS > Diversity FRAME (as before) / LAST-LINE PROBE / PER LINE (needs the new radio image,
  feature level 2: the antenna decided in every line's pause; replays with emulated fading, 15 dB, 3 .. 30 m/s: luma
  PSNR 27.4 .. 28.0 dB, FRAME 27.6 falling to 22.3, ideal 28.1; untested on a box); Weak signal assist AUTO (below about 16 dB of estimated C/N:
  softer luma filter, stronger noise filter over time, repair of alias clicks; +1.2 .. +2.1 dB PSNR at 14 .. 9 dB,
  byte-identical above); Fade hold 0.25 / 0.5 / 1 s (the last picture through a deep fade or a lost lock; on the owner's
  recorded fade in ls9 at 11 dB: 18.3 -> 23.8 dB). DVR > Reception log WITH DVR (default) / ALWAYS / OFF: a CSV line
  per field next to each recording (lock, C/N, sync, both antennas' probe levels and fades, losses, options; about
  0.3-0.45 MB a minute, written by an idle-class thread), read by tools/rxlog_stats.py. Raw recordings and diagnostic
  captures keep the radio's antenna probe in record word 7 (AA_REC_PROBE=0: as before). Expert switches through
  /etc/analogascention.env or analogascention.env on the recordings card (AA_ / ARDSP_ names only), e.g.
  AA_BWCODE=3 (10 MHz radio filter). Chain B is now read where it really is (the high half of a 32-bit read of BB+0xe74): every earlier analog image read
  chain A twice, so the analog mode received on one antenna. Withdrawn images: cbc47579... (slow per-line read loop), 92513f2a... (moved the sample buffer, noise band in every mode), e75291cc... (one antenna).
- Two-antenna diversity, measured on the box (2026-12-03, NTSC, shadow moved over the antennas by hand): radio image
  33b712bc... (reproducible) gives the chain-B and per-line read loops their own line lattice, so their pause no longer
  covers the colour burst; the per-line decision follows over about two pauses; odd stream lines of 48-cycle frames are
  placed right (ARDSP_ODDLINE, on). Fields locked under the moving shadow: PER LINE 88.6 %, FRAME 73.7 %, one antenna
  20.5 %. Diversity PER LINE is now the default.
- Chain B / PER LINE: the samples of the 1-2 stream lines right after each line pause (the radio's loop runs long
  there) feed the sync only, not the picture (ARDSP_POSTPAUSE): the dotted strip at the picture's left edge is mostly
  gone (speckled pixels on the HDMI capture, PER LINE 0.99 % -> 0.41 %, chain A 0.36 %). A rest remains in PER LINE.
- PAL, checked with a real PAL camera on the HDMI capture: the lock held (it was lost every 1-3 s: the camera's short
  front porch, the sync edge's porch now read nearer the edge) and the colour is back (the burst taken past a long line
  pause, the V switch kept by a flip-flop, the 4.43 MHz image term removed); colours match a reference receiver.
- Dark picture (lens covered): the picture no longer drops out. A black picture moves the VTX's carrier by about
  0.8 MHz and the sync tips onto the radio's LO notch; the sweep-hole detector no longer takes the broad pulses for the
  hole, acquisition fills the empty fold bins, and the line loop keeps the measured line length through missing edges.
  The log says why a lock was lost ("aa: at Ns: N fall-back(s) ..., N lock loss(es) (last: reason)").
- Radio image, optional DMA-stream variant (`firmware/open8030-analog-dmastream.patch`, image `121c035b...`, beside
  the unchanged default `33b712bc...`).
  - **New stream modes.** STREAM modes 29 / 31 (and 35, a USB test) stream one chain's sample tap read by the AR8030's
    DMA controller. A circular linked list fills a 40 KiB ring, and the frames are sent zero-copy.
  - **Rate.** 16.15 MS/s, every 24.77 radio cycles, with no line or request pauses. 32.5 MB/s over USB, against a
    44.6 MB/s ceiling.
  - **Chains.** Chain A or B is chosen by tap address and can be switched without a stop.
  - **Narrow codes 0-3.** The tap's repeats are left in the stream for the host to drop by timing
    (`sessions/2026-12-04/dmastream/ENGINE_INTERFACE.md`).
  - **Safety.** The DMA's source, destinations and list items are checked in the code before the channel is enabled
    and at every frame. Any error or stop switches the DMA controller off.
  - **Layout.** Every function and data object keeps its address and size from `33b712bc...`.
  - **Removed.** CAPTURE 0x43 / 0x44 / 0x49 are gone in this variant.
  - **Engine.** The engine does not use the variant yet.

## 0.1.0-beta3 (2026-11-30, pre-release)

The OSD fix for BetaFPV Air / C03 cameras, confirmed by a tester on his BetaFPV quad with the test build of this
version. Still open: DVR recordings are clamped to 16..235 while tagged full range (players show crushed blacks and
clipped whites); dropouts with PAL; PAL untested with a real PAL camera; a slow Back to HD seen once on the test card.

- OSD of BetaFPV Air / C03 cameras on BetaFPV AIO flight controllers (field report and diagnostic captures of
  2026-11-30): that VTX runs a small deviation (40 IRE = 1.19 MHz, the owner's 1.90) and the OSD white sits at 175 IRE
  (strokes up to 190; the camera's white about 110). The FM step decision's ranges were multiples of the deviation and
  ended at 178 IRE (two-sample steps) and 144 IRE (three-sample steps), so the lettering's white was read as its
  alias, blacker than black: black bars, flicker, rainbow colour. The ranges now reach as far as the aliases allow
  (fixed in MHz), and where that is not enough (larger deviations) the source's own white extent, learned from the
  unambiguous steps, widens the three-sample range (`ARDSP_OSDWIN`, 3 = both, the default; 0 as before). Glyph pixels
  decoded black on the tester's captures: 30 % / 27 % -> 0; the owner's recordings: byte-identical output. Worker cost
  +0.08 % instructions. Confirmed on the tester's BetaFPV quad.
- SYSTEM > Diagnostic capture always finishes its file as a complete `.zip` (written, synced, then renamed).

## 0.1.0-beta2 (2026-11-30, pre-release)

The second pre-release, for testers. Tested on the PC (all tests below) and in the specific checks on the one Caddx
Ascent VRX Pro that `docs/` names; the colour controls are verified on the HDMI capture by measurement only. Not
verified: PAL with a real PAL camera; the receiver's load with the new tracker on the box over a long run. Not fixed:
the OSD defect seen with a BetaFPV Air / C03 camera, and the dropouts seen with PAL.

- Picture: decoded by the TV standard and nothing else - no number taken from one camera or another receiver. Black at
  blanking plus the setup (Black level AUTO: 7.5 IRE NTSC, 0 PAL), white at 100 IRE from the sync height, highlights
  above it rolled off (100 IRE at 245, the OSD's 120 IRE at 254), colour against every line's own burst (0.1.0
  averaged the burst over lines and lagged behind it by 40 - 70 degrees whenever the camera's subcarrier is a few ppm
  off the receiver's clock, which it always is: colours turned with the camera, and above about 250 Hz off they
  went), the colour's amplitude from the burst's plateau, BT.601 full range. PAL: V switch decoded (0.1.0 lost the V
  axis). PICTURE tab: Brightness -30..30, Contrast 50..150 %, Saturation 0..200 %, Hue (NTSC), Gamma, Black level,
  Highlights, Sharpness, Noise reduction, Colour, and three preset slots (Save to slot / Load slot). All in the
  decoder's tables and per-line constants: no cost per pixel, no delay, the recordings get it too; the HDMI
  connector's own controls (0.1.0's only path, which testers saw do nothing at their screens' native modes) are set to
  neutral. 0.1.0's look is only an environment switch now (ARDSP_PICMODE=2). `docs/COLOUR.md`, `make colourtest`.
- Status line: `sc` (the camera's subcarrier against the receiver's clock, Hz) and `cg` (burst against the sync).
- Colour: a fix to the burst lock's gate (`burst_lock`).
- From field reports of 2026-11-29: the camera's OSD lettering decoded with levels for both its dark and its white
  side (`ARDSP_OSDFIX`, on by default, only above 12 dB C/N; `0` as before); the PAL / NTSC choice no longer carries
  the previous lock's average over a channel change or lock loss, which showed 3 fields of the old standard
  (`ARDSP_STDRESET`, on by default; `0` as before).
- SYSTEM > Diagnostic capture: saves 1 s of the raw radio signal and the receiver's state to the card
  (`/media/dvr`) as one `.zip`, to attach to a bug report.
- Display: AUTO stops at 1920x1080 on the VRX Pro (2560x1440's 241.5 MHz HDMI link was unreliable on the tested
  monitor; 1440p stays in the menu); the menu is drawn at most at 1280x720 and scaled by its plane, which removes
  the glitches every menu update caused at high resolutions. With both, 0 dropped blocks at high resolution where
  0.1.0-beta1 dropped about 1400 in 200 s at 1440p. Refresh Sync stays hidden (experimental).
- Tracker in NEON: 55 % fewer instructions.
- Settings file version 3 (older files are read; Vivid / Legacy picture modes are gone from the menu).

## 0.1.0-beta1 (2026-11-28, pre-release)

A first pre-release, tested on one Caddx Ascent VRX Pro. What ran on that box and what did not: "Status" in
`README.md`.

The first version as a project of its own, split out of the research tree it was developed in.

- Receiver (`engine/`): the AR8030's sample tap streamed by an analog radio image, FM demodulation on three worker
  threads (NEON; about 60 % of a core each), horizontal and vertical lock, NTSC colour, antenna diversity, line-locked capture, gain control, auto
  search over 88 channels and free frequencies, retuning without reloading the radio, black-and-white snow and a
  NO SIGNAL marker without a signal. PAL is decoded but untested.
- Menu (`ui/`): a library with no dependencies (channel panel, banner, five tabs, settings file, themes), with its
  own test that renders every screen.
- Reference application (`app/`): HDMI output through two DRM planes at 59.94 Hz for NTSC (50 Hz for PAL), three
  picture buffers committed before each vblank (no bursts of dropped or repeated fields), SIGNAL > Display LOWEST
  DELAY, Refresh Sync (the display held in step with the camera; experimental, see below), front keys, recording and
  playback (H.264 in fragmented MP4 through Rockchip MPP and RGA, optional at build time), digital silence on the
  HDMI sound output.
- Radio image (`firmware/`): one patch against Open8030 `61f4dc7`; `build.sh` builds it from a fresh clone, Open8030's
  pinned toolchain included, to the same bytes as the tested image (SHA-256 `04095dd7...`; with the antenna hold
  below, `bec5f9a9...`).
- Display mode (`app/`): chosen from the screen's own list (native size at the camera's rate, else 1080p, else 720p)
  instead of a fixed 1280x720; SIGNAL > Resolution / Refresh rate; changed at run time without restarting the
  receiver; hot-plug (kernel events, and the screen's identity over DDC for a re-plug the kernel missed, with a
  re-detect through sysfs); the menu buffer at most 1920x1080, scaled up by its plane; zoom cropped for the screen's
  shape. The display lock works in any mode (it could hold itself at a wrong camera period and never get in step: seen
  at 1440p), at 120 Hz in flip mode too, logs and lets go when it cannot pull in (experimental: see below). Tested on the
  box on 2026-11-28 with a 1440p monitor and the capture stick (all modes, re-plugging); a start with no screen was
  not tried.
- Antenna: SIGNAL > Antenna holds chain A or B (or AUTO, diversity) without restarting the stream; the radio image
  says in its frames that it can (feature level 1), and the row is hidden with an image that cannot.
- Quiet by default: the status line and the demodulator's debug messages only with `-v` / `AA_VERBOSE=1`; lock
  acquired / lost is always reported. The test hooks are now `/tmp/analogascention-*` and only active with
  `AA_DEBUG_HOOKS=1`.
- fpvOS (`packaging/fpvos/`): `analogascention-ctl` switches between HD and analog and back (detached from its
  caller, with a fallback to HD when the radio or the receiver fails; the radio config made on the box from the
  box's own, so that no vendor data is shipped); `S75analogascention`, the start-up mode;
  `install-addon.sh`; a patch for kestrel-gnd that adds RADIO > Analog Receiver; `desktest.sh`, a PC test of the
  scripts.
- Buildroot package (`packaging/buildroot/analogascention/`), downloading the release's source and radio image,
  built with Buildroot 2025.11.3 inside fpvOS's tree; the fpvOS pull request's branch (`fpvos-pr.sh`) and its text,
  the kestrel-gnd pull request's commit and text, the box tests for both (`packaging/fpvos/BOX-TESTS.md`).
- CI (`build`: tests, static and DVR cross builds) and a release workflow that makes a draft release (off until
  turned on); `docs/RELEASING.md`.

- Refresh Sync is experimental: off by default and not in the menu (`AA_VSYNC_LOCK_MENU=1` shows the row,
  `AA_VSYNC_LOCK=1` turns it on for a run), as it makes the picture and the menu flicker on the one monitor it was
  looked at with (ASUS VG27AQ5A).
- Fixed before release (found when the fpvOS image with the package was first booted, 2026-11-28): started from
  kestrel-gnd's menu row the receiver inherited the menu's key thread's real-time scheduling (SCHED_FIFO 10,
  handed on by `posix_spawn`), its demodulator threads ran into the kernel's real-time limit, and the picture was
  damaged once a second (3 % of the fields dropped). The receiver now starts in the normal class, nice 0, on all
  cores (one log line when it had to change that); `analogascention-ctl` does the same for itself and so for the
  radio bring-up, the supervisor and kestrel-gnd when it restarts it (with `chrt` / `taskset` where they exist);
  the kestrel-gnd row spawns the script with ordinary scheduling.

Known gaps: see "Status" and "Limitations" in `README.md`. Tested on one Ascent VRX Pro.
