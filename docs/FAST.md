# The fast decoder

The decoder of the DMA sample path (mode 59 frames), written for speed: `engine/aaf.c`, behind the engine's row and
field callbacks through `engine/aa_fast.c`. It is the receiver's default decoder since 0.1.0-beta8 (the owner's
decision of 2026-12-12: work goes on here, the classic decoder and the modes of the learning months are taken out
step by step). The classic decoder (`ardsp.c`, `dma_tl4.c`) is still in the build: it decodes every stream that is
not mode 59 (the narrow filter, the other Diversity schemes, the standard sample path), it is the fallback where the
fast one does not start, its sound reader plays the fast decoder's sound, and `AA_DECODER=classic` chooses it for
mode 59 too.

On an installed unit: a line `AA_DECODER=classic` in `analogascention.env` on the recordings card
(`/media/dvr/analogascention.env`, or `/etc/analogascention.env`), read by `analogascention-ctl` at each start of the
receiver, gives the classic decoder; the receiver's log says `aa: decoder: FAST` or `aa: decoder: classic`. Without
the line (or with `AA_DECODER=fast`, which the fast20 test images had) it is the fast one. The menu's Sharpness, DMA
detail and Noise reduction act on both, and both have the colour gate. The build flag is `-DAA_FAST` (the
application's Makefile sets it; a build without it has the classic only).

Its tests in the repository: `make fasttest` and `make fasttest-a64` ("The default decoder, and its tests" below).

Everything below was measured on 2026-12-10 on a Caddx Ascent VRX Pro (RK3568, 4 x Cortex-A55 at 1.992 GHz,
performance governor), branch `fast20`.

## What it costs: the whole receiver, live

The same live PAL camera signal (5740 MHz, 25 mW), one run after the other, 20 s of per-thread CPU time from
`/proc/<pid>/task/*/stat`.

| | classic | fast |
|---|---|---|
| whole receiver, of 400 % | 337.6 % | 57.4 % (5.9 x less) |
| of it the decoding | reader 88, tracker 69, workers 63 + 60 + 51 | reader 50.7 (reads and decodes) |
| idle per core | 26 / 11 / 8 / 5 % | 97 / 99 / 91 / 42 % |
| frames dropped | 12 | 0 |
| line lock | hsync 92 % | hsync 100 % |

An 11 minute run of the fast decoder: 0 frames dropped, read -> decoded 108 .. 121 us mean, under 0.9 ms worst.

The decoding call takes 108 .. 142 us a frame live, depending on the stream (see "units with jumps" below).

## What it costs: the decoder alone, on recordings

Recordings of the stream replayed on the box, best of three runs of 2500 frames. A frame is 271.8 us of signal, so
271.8 us a frame is one core at real time. Classic: `tools/dmaperf.c` (plan + evidence + workers + tracker).
Fast: `tools/aafbench.c`.

| recording | classic | fast, ARMv8.2 build | fast, ARMv8.0 build |
|---|---|---|---|
| NTSC, 6 % of units with jumps | 784 us | 79.2 us (9.9 x) | 89.9 us (8.7 x) |
| PAL, 4 % of units with jumps | 783 us | 91.4 us (8.6 x) | 102.1 us (7.7 x) |
| PAL, 48 % of units with jumps | 795 us | 127.1 us (6.3 x) | 137.5 us (5.8 x) |

The ARMv8.0 build (`-mcpu=cortex-a53`, `-DAAF_PH32`) is the code path for SoCs without the half-precision and
rounding-multiply instructions. It was run on this box, not on such a SoC.

The aim was 20 x. It is not reached: about 10 x on the decoder, 5.9 x on the whole receiver.

### Units with jumps

The radio stretches its reads by a few steps of 5 ns at some places (in these recordings mostly near burst 223 of
a unit, sometimes one more near burst 22). The stamps of two units say how many steps; where they are has to be
found in the signal, from evidence over all 2016 reads of the unit, and that costs about as much as decoding the
unit. How many units have jumps depends on what the radio is doing, and it changes within a session. A shortcut
that tried the last unit's places first with evidence from small windows was tested and dropped: a one-step jump
cannot be told from none over a few bursts, and it disagreed with the full search in up to 36 % of its answers.

## Latency

`AA_LATDBG=1`, stamps inside the box (the radio's stamp of a read, moved to the host's clock by the least transfer
time seen, as `docs/LATENCY.md` does), 1080p50, the display settings as installed. 73 s classic, 96 s fast, the first 5 s left
out. Script: `fast20/py/lat_e2e.py`.

| | classic, median / p99 | fast, median / p99 |
|---|---|---|
| a picture row's end on air -> the row handed out | 1.53 / 3.20 ms | 0.42 / 0.55 ms |
| last row on air -> the field handed to the application | 4.90 / 6.46 ms | 3.75 / 3.89 ms |
| field ready -> the vblank that shows it | 3.97 / 5.27 ms | 1.89 / 2.60 ms |
| last row on air -> the vblank that shows the field | 9.48 / 10.43 ms | 6.28 / 6.96 ms |

The fast decoder is not later anywhere. Rows come out sooner and more evenly, so the display lock, which follows
when fields become ready, sits 3.2 ms closer.

The wait the decoder itself adds (a row's end on air to the newest read it had been given when it handed the row
out; transfer and computing time are not in it), offline on two recordings, `fast20/exp3/rowlag.c`: 280 us median,
146 - 417 us (1st percentile - maximum), the same to the microsecond for the commits a721eff, 85a9df4 and this
one: the changes of 2026-12-10 do not hold a row back.

Measured again on 2026-12-11 after the weak-signal work, the two decoders in turn, twice each, 25 s each on the
live strong signal (sh/lat2.sh, out/lat_v32_*): fast 6.30 and 6.32 ms median (p99 7.07 and 7.21), classic 9.33 and
10.08 ms (p99 9.57 and 10.38).

And once more the same day with the picture settings below (noise reduction and the classic's luma response in the
fast decoder; out/lat_v42_*): fast 6.33 and 6.29 ms median (p99 7.30 and 6.90), classic 9.21 and 9.71 ms (p99 9.47
and 9.96). A row's end on air to the row handed out: 0.45 and 0.44 ms median. Nothing moved.

With the colour gate (below; out/lat_v50*, sh/lat3.sh), six starts with the gate: 6.35, 6.31, 6.27, 6.30, 6.39 and
6.29 ms median (p99 6.86 - 7.15); four starts of the same build without it: 6.29, 6.28, 6.30, 6.32 ms (p99 6.93 -
7.11). A row's end on air to the row handed out: 0.43 - 0.45 ms median in all ten. The classic that night: 11.71 and
8.36 ms (its display lock settles at a different phase from start to start). Three of these starts first read 0.7
to 1.6 ms later, and it was the analysis: where the first second after the start has a stall, its least transfer
time lies 6 to 13 ms above the others', and the straight line `lat_e2e.py` fitted through every second's least time
(the two clocks' drift) came out at -53 to -116 us/s for a true -8.5. The fit now uses the seconds after the first
five; the earlier runs' figures do not change with it (they had no such second).

## The same picture?

Checked on the HDMI capture card, same scene, one decoder after the other: the colours agree, no torn rows.
Known differences: a few short specks on the fast picture, and a fine diagonal pattern in strongly coloured areas
(subcarrier left in the luma) that the classic decoder does not show. It has no sound.

For the engine's hold on the radio the fast decoder reports what the classic one does: the line timing on the
radio's clock (within 0.1 us of the classic's on the same recordings) and the receiver-off holes of the radio's
measurement step (48 found where the classic finds 46, 45 where it finds 46, 0 where it finds 0). Live, the engine
stopped the holes within 2 s and they stayed away.

### Without a signal

Measured on 2026-12-10 after the owner saw the menu freeze when changing to an empty channel. Without a line lock
the decoder searched every 20 lines for sync pulses, with a division for every place, and searched for the reads'
jumps in noise. On the box that came to more time than a frame lasts, so the reader thread fell behind, the radio
dropped half the reads and the key thread on the same core stalled for up to a second at a time.

| Without a signal, on the box | before | now |
|---|---|---|
| Decoder bench, recording of an empty channel (2000 frames) | 450 .. 494 us a frame | 90 .. 101 |
| Live, VTX moved off the channel: decoder | 470 .. 571 us a frame | 76 .. 124 |
| Live: reads kept | 7.96 of 16.67 MS/s | all (8.32 MS/s picture rate, lost count unchanged) |
| Live: key thread stalls logged | 43 in 190 s | 0 |
| Live: whole receiver | not measured | 53.2 % of 400 %, reader thread 44.6 % |

(Bench figures taken while the receiver was running on the same box, one run each.) What changed: the search folds
the same sums in the same order without the divisions (every bin proved equal, x86 and box); after eight searches
without a find only every fourth stretch is searched, so a signal that appears is found at most 3.8 ms later than
it could be; the jump and phase searches stop while there is no line lock and the phase is taken afresh in the
first unit with one; the highlight curve's fit is kept instead of being redone at every false lock. With a signal
the fields differ from the build before in at most a few bytes after a lock (0 .. 46 of 450 000 in two live
recordings), and the NTSC recording's checksum is unchanged.

### Without a lock: snow, not grey (2026-12-10)

The owner saw the screen flash flat grey on an empty channel and asked that a fading signal keep showing its noisy
picture. Until then the fast decoder painted grey rows whenever it had no line lock or no vertical lock, and it gave
a lock up after 24 lines without a sync pulse (1.5 ms). Now:

- Without a lock the rows show the demodulated signal on a free-running raster, as the classic decoder and an analog
  receiver do: snow on an empty channel, a black-and-white picture when a signal is there but its sync is not found.
  The raster carries on from the lost lock's line timing and row, so the picture stays where it was.
- A lock that has held for 4000 lines rides out 200 lines without a sync pulse (13 ms) before it is given up.
- A new lock draws its lines at once on the raster's rows, before the first vertical sync is seen, once 40 of its
  sync pulses were found and its levels hold. A lock made by noise does not get that far: it ends at its 48th line
  if fewer than 20 had a pulse, and the timeline searches wait for the 40 pulses.
- The vertical lock takes a reading within two lines of the field's start as agreeing, and moves only for two
  readings at the same new place (three once readings have agreed three times). Before, any two disagreeing readings
  in a row moved the picture: recording pR1 (7 dB C/N) sat half a field off in a quarter of its fields and now holds.

Checked: 64 recordings, 62 lock with no lock losses (the two empty-channel ones do not lock); NEON equals the C
reference on the box for t1, p5, j1 and the empty channel; app tests unchanged, 0 failed. Decode time on the box
(governor fixed, best of 3): empty channel 76.6 us a frame (52.5 before, with grey rows), t1 87.8, p5 90.6, j1 125.1.
Capture card, VTX moved off the channel: snow under the NO SIGNAL panel.

(Closed on 2026-12-11, "A weak signal against the classic" below: the fast picture was more speckled than the
classic's - no click repair, wider luma filter, the plain noise filter over time.) Still open here: the noise-made
locks on an empty channel still cost time (live 143 us a frame before
the early end of such locks; not measured again after it).

### A delay left over at a unit's end lies in the next unit (2026-12-10)

The radio's stamps count the delay steps from one unit's stamped read (a few bursts in: read 16, 24, 32 or 40) to the
next unit's. What the search did not find inside a unit was put at the unit change. On recording RO1 (one unit in
five has such a rest) the raw reads show it three bursts into the next unit, right before its stamped read: that
unit's first three to five bursts were decoded with their reads' places off by the whole delay, a row of black and
white dots 24 - 40 pixels long. A rest of under a slot (12 steps) is now carried into the next unit, which places it
at the unit change or before one of its bursts up to the stamped one, wherever its steps' evidence fits best. The
two such spots looked at in RO1 are clean now. A rest of a slot or more still goes to the unit change (carried the
same way it made RO1 worse; where those lie is not known yet), and a second kind of damage, several rows of dots
at one place, is not explained yet.

### A picture that stayed split after the signal came back (2026-12-10)

The owner's test: transmitter into pit mode and out again; sometimes the picture came back split in the middle and
stayed so, with the signal strong, until the lock happened to be lost. On the capture card, 14 returns from pit
mode each: the build before 4 stuck (correlation with the locked picture 0.13 - 0.45), this one 0
(0.95 - 0.97); frames in `fast20/live/pit_aa12`, `pit_aa13`, script `fast20/sh/pitcycle.sh`, `py/pitcmp.py`.

Cause: the lock's levels. A line counted for the levels only within 0.3 of the sync's depth of the ones the lock
held, and those followed a drift line by line. A lock made on the noise or in the moment the carrier returns holds
levels that are off by more (seen: sync tip -0.57 MHz held, 0.4 - 0.6 MHz true): the sync edge was still found, on
93 % of the lines for 1.3 s, but no line counted ever again, so the lock drew nothing and found no field start, and
the picture stayed on the raster without a lock, wherever that stood. Now twelve lines in a row whose pulse is
found and whose tip and porch agree with each other give the levels anew (counted in `relevel`). Offline on the
recording of such a return (`fast20/rec/pit1.bin`, the path that got stuck, `fast20/out/pit/level_fix.png`):
before, no vertical lock for the remaining 20000 lines; after, levels renewed 220 lines into the lock, vertical
lock at line 280 (18 ms).

Also: a vertical lock that had been called sure took no reading that was not trusted (a field after the last
reading and exactly a frame after the one before); it now moves on three readings at the same new place.

### The gain control was given the wrong antenna's amplitude (2026-12-10)

Seen on the capture card after some returns from pit mode: the picture covered in short dashes for about 10 s
(2 of 14 returns, `fast20/live/pit_aa13/c6.png`). The receiver's log of one: gain 0, the reads 2 - 3 of 127 in
size, the amplitude given to the gain control 150 and not moving. `aaf_stats` named as the antenna in use the one
read more since the start; with the radio on A after a long time mostly on B, the gain control saw B's last
envelope (150, from the moment of clipping when the carrier returned) for as long as B was not read, and took the
gain down to nothing. Now the antenna in use is the one the radio reads now (the share of B over the last 7 ms),
and the amplitude given is the two antennas' weighted by that share. The decoded picture is the same byte for
byte (five recordings).

After the change, 24 returns from pit mode with a capture-card frame every second for 9 s (`fast20/sh/dashtime.sh`,
`live/dt_aa14`): the gain never below 30 (before: 0), 1 of 216 frames with raised speckle (2.16 against 1.4; before
8 of 90, up to 3.05), none with a wrong picture.

A fade is reported to the gain control as ardsp reports one: a lock that had held for a quarter of a second with
good levels is gone; for 5 s, or until a lock has its levels again, the gain may rise 6 counts at most (the
engine's rule, unchanged). Checked offline (`fast20/exp3/fadechk.c`: a clean recording, an empty channel for 0.5 s
and for 6 s, the clean recording again): the fade is reported 17 ms after the signal ends, for 5 s, and the
picture is back 0.8 - 1.1 ms after the signal returns. A transmitter in pit mode is not a fade (its sync is still
found): there the gain goes up as with the classic decoder.

### Slot boundaries from four reads (2026-12-10)

The phase at a slot boundary was taken on a straight line between the two reads around it. For the colour subcarrier
that gives a gain that depends on the slot (PAL carrier 3.4 dB low) and aliases at 2.6, 1.3, 3.0 and 0.7 MHz at
-14 dB in all: the diagonal hatch in coloured areas. The boundary now takes four reads, with weights fitted per
standard (tables GI*, `AAF_INTERP=0` gives the straight line back, bit for bit). On the decoder's own tables with a
synthetic carrier: PAL aliases -14.4 -> -28.5 dB, NTSC -15.6 -> -44.4 dB. On recording RO1: burst noise 0.078 ->
0.033, cell noise 10.2 -> 5.7; the luma peaks at 2.60 and 2.95 MHz in a coloured area fall (3.88 -> 3.36, 3.35 ->
2.04 rms units) but the luma above 1.5 MHz is still about twice the classic's. Cost on the box: +7.8 us a frame.

## Weak signals (2026-12-10 / 11)

Asked by the owner after a pit-mode test: "sometimes when the signal is low it locks to a weird mid frame", and the
weak picture was harsh black-and-white noise under a NO SIGNAL panel where the classic decoder kept a picture.
What was wrong, and what the decoder does now (all of it acts only below about 11 dB of true C/N; recordings of a
strong signal decode bit for bit as before, see Checks):

| What | Before | Now |
|---|---|---|
| A line's sync on a weak signal | plain means; one FM click in the window and the pulse is not found | the same, then once more with every slot held to the sync's range |
| Field start | one 16-slot pulse in the middle of a line, none in the 100 lines before: at 2 dB noise makes such pulses every few lines; the picture stood split in the middle for 28 fields of 32 | the broad pulses: 2.5 lines at sync level (2 000 slots), read every field at 2 dB |
| Dots | every click a black or white dot | median of 5 along the row (stage 1); below about 7 dB also the median with the two rows above and (1 2 1)/4 (stage 2). Only rows already there: no row waits |
| Brightness | scaled by the sync depth as read, which shrinks under the FM threshold (0.94 MHz for 1.85): the picture came out white | the depth this channel had while it was strong |
| A lock made on noise | lasted: after 4000 lines only 200 lines in a row without a pulse end it | ends when nothing bears it out: no field start in six fields and a pulse on fewer than 55 lines in 100 |
| The demodulator's window | followed any lock's sync tip - a noise lock took it 2 MHz away and the picture was never found again | only a lock that is surely a picture's moves it |
| Colour after a weak spell | the subcarrier loop's rate walked off in the noise (5.4 kHz) and the colour stayed away | the rate is held within 2 kHz, the loop stays quick while there is no colour |
| NO SIGNAL panel | shown over any weak picture | not shown while field starts are being read (an empty channel has none) |
| AFC | - | does not act on a weak lock's levels (they are 1 - 2 MHz off the carrier's) |

`AAF_WEAK=0` switches the row filter off, `2` / `3` force stage 1 / 2.

White noise added to a recording of a still scene (rec/nz, py/addnoise.py), the picture's correlation with the
clean decode (py/wkscore.py; 1 = the same picture):

| C/N | classic, offline tool | fast before | fast now |
|---|---|---|---|
| 12 dB | 0.81 | 0.92 | 0.92 |
| 10 dB | 0.79 | 0.87 | 0.91 |
| 8 dB | 0.77 | 0.77 | 0.85 |
| 6 dB | 0.54 | 0.55 | 0.81 |
| 4 dB | 0.50 | 0.41 | 0.73 |
| 2 dB | 0.38 | 0.29 | 0.61 |

(The offline classic tool is not the live classic receiver; it is here as a reference only.)

On the capture card, VTX in pit mode: with a pit-mode signal that still carries a picture (live/weak_b) the fast
decoder shows a whole, steady frame with the on-screen text readable, the classic a torn, rolling one in colour
noise. With the weakest pit-mode signal (the same samples for both: the stream recorded while the classic's frames
were captured, rec/same_a, out/same_a/sheet.png) neither shows a picture; the fast decoder's locks lost in those
4.3 s: 188 -> 60 with the last change. The pit-mode signal's strength differs from run to run by more than the
difference between the decoders, so single live runs do not compare them.

Cost on the box (us a frame, three runs each, receiver stopped): strong t1 108.2 before, 108.1 now; empty channel
113 / 113; many jumps 146 / 146; weak (4 dB) 110 -> 132. The weak stage costs 22 us a frame while it is on.

## Rows of dots after some starts (2026-12-11)

The owner saw rows of black and white dots "time to time" on a good signal. Caught on the capture card right after
a receiver start (live/still_a: 13 frames of 20 dotted) and recorded (rec/dots1.bin). What it is: after some starts
the radio stretches every frame by 2 or 3 steps of 2 cycles at the same place, the 24th burst of the frame's first
unit. The decoder takes its read phase once, from a whole unit (tl_acquire); on a unit with a stretch in it the
larger part's phase wins, the stamps' stretch is added on top, and the decoder is one stretch ahead of the reads.
From there it did not get back: the search in the first unit started 2 steps late and found nothing, the stretch
was carried to the second unit, and that unit was decoded 4 cycles (10 ns) off, frame after frame - every other
pair of lines covered in dots, until something else moved the phase.

Now, when a unit's stretch is not found inside it, the unit's first 48 bursts are tried against the start one
stretch earlier; if they fit it, the search runs once more from there, and its place is taken when all of the
stretch is then found inside (not in the first 8 bursts), the unit fits its signal, and the fit is better by four
jumps' price. The three conditions are from recordings where a looser rule made things worse (r7a, pR1, RO1).

Pixels more than 50 levels from the still scene's median, a field (py/tmed.py):

| Recording | before | after |
|---|---|---|
| dots1 (the dotted state) | 14 405 | 560 |
| st_live (the same state, another start, 3 steps) | 1 648 | 577 |
| a1 (two antennas, NTSC) | 3 815 | 1 739 |
| RO1, pR1, pR3, b1, TO2, r7a, still7, live5 | | the same |

Live, the fixed build: 8 starts, 192 capture-card frames over the first 40 s of each, none dotted (dot measure at
most 1.70; a dotted frame has 3.3); and a start found in the stretching state (the decoder's time a frame shows it:
150 us against 120), 20 frames, measure 1.33 - 1.44. Cost: none where the radio does not stretch (t1 108.4 -> 109.4
us a frame on the box, within the runs' spread; j1 147 -> 146); in the stretching state 155 -> 145.

## The classic's picture settings (2026-12-11)

On a strong signal the fast picture was grainier than the classic's on the capture card: 20 frames a second apart
of a still scene, each decoder in turn (sh/stillab.sh, py/abstat.py), the frame-to-frame deviation of the luma in a
still area 6.80 and 6.85 levels against 4.81. Two things the classic does and the fast decoder did not:

- **Noise reduction** (the menu's setting, on by default): a recursive filter over the fields, a pixel moves 6/16 of
  the way to its new value while the change is small (up to 6 levels), all the way from 18. The fast decoder ignored
  the setting. It has the filter now, with the classic's rule, in the 780 -> 720 column step of `aa_fast.c`, where
  the row of the field before is the row about to be overwritten: no second copy of the picture, 1.4 us a frame
  live (in the decoder itself, with a copy of its own, it cost 8 to 11). The colour rows get the same rule.
  `AA_FAST_NRCHK=1` checks every row against the plain rule: 368 453 rows live, none differ. `AA_FAST_NR=0`: off
  whatever the menu says.
- **The luma response.** At the same Sharpness the classic's picture is softer: its five-tap response (0.70 to 1.6
  times at 2 MHz for Sharpness 0 to 7, a null at the subcarrier) times the loss of its tracker's linear
  interpolation (sinc^2(f / 8.4 MHz): 0.83 at 2 MHz, 0.64 at 3 MHz), and its window design lets the band fall a
  little earlier still. The fast decoder's response was flat to the band's edge: 1.7 to 2 times the classic's
  amplitude at 2 - 3.5 MHz, the picture's detail and the noise alike. It now follows the menu's **DMA detail**:
  STANDARD and FINE the classic's on-screen response (the five taps, the interpolation loss, and the early fall as
  measured against the classic on the capture card), CRISP the five taps alone. `AA_FAST_DETAIL=3`: the response
  as it was (the widest; decodes to the same checksum as before this change).

The same scene after each step, luma deviation fast (two runs) / classic:

| | fast | classic |
|---|---|---|
| before | 6.80, 6.85 | 4.81 |
| noise reduction | 6.23, 5.83 | 4.77 |
| and the classic's response | 4.85, 5.14 | 4.61 |
| and the early fall, the filter on the colour rows | 4.68, 4.67 | 4.53 |

Picture amplitude fast / classic by band, the last step: 0.99 (0 - 0.5 MHz), 1.03 - 1.06 (0.5 - 1), 1.06 - 1.09
(1 - 1.5), 1.04 - 1.10 (1.5 - 2), 1.01 - 1.05 (2 - 2.5), 1.04 - 1.06 (2.5 - 3), 1.08 - 1.11 (3 - 3.5), 0.98 - 1.06
(3.5 - 4). The colour of the 40-pixel blocks, fast against classic over the picture: Cr 0.96 - 0.97 times, Cb 1.02
times, correlation 0.96 - 0.98: the same saturation.

What is left, and it is the classic's **colour gate**: the classic lets a colour through only where the subcarrier
band holds one tone (dma_wide.inc dmaw_gate), which takes away the colour that small bright things and sharp edges
leave in the band (and a real colour that is small or on a textured surface). In this scene two small lights and an
edge come and go in colour with the fast decoder; with the classic they are white. Pixels whose colour is more
than 12 levels from the still scene's median, a frame: fast 1 825, classic 250, and the classic with its gate
switched off (`ARDSP_DMAW_GTH=0,0`) 10 074 - the colour is in the signal, the fast decoder's averages over lines,
cells and fields take most of it, the gate the rest. The mean colour size of the picture: 11.0 fast, 11.5 classic
without the gate, 7.5 with it. A gate over three lines was tried and did not do it (these colours are the same on
the lines; fast20 exp3/aaf_gate3.c). The gate itself is the next section.

Checks of this step: decoder time on the box, receiver stopped, 111.5 - 111.8 us a frame (110.0 - 112.0 before);
the 84 recordings, no result line changed; NEON against the C reference on the box with the filter on and off;
`make apptest` 0 failed; latency as above.

## The colour gate (2026-12-11)

The fast decoder now has the classic's gate, by its own means (`aaf.c`, `cgate_row`):

- **What the band holds.** Per burst (nine slots) the energy of the second differences two slots apart, a band-pass
  about 4.17 MHz, one a slot: the cell kernel has these samples in its registers already.
- **The tone.** Two cells next to each other (their raised-cosine windows add up to a flat one, 1.07 us, the length
  of the classic's window) and the two lines of a colour row as one: the tone they share, squared, against the band's
  energy under them. A lasting colour gives the largest ratio there is; a glyph's edge, a small light, noise or a
  colour that fills only a part of the window give less.
- **The gate.** Closed below the lower threshold, open from the upper one, a straight ramp between, one value for
  the two cells' four colour samples of the row; applied before the row's smoothing across cells and over fields.
- **Weak signals.** How much of the gate is applied follows the noise the band holds at the line's burst (smoothed
  over lines): all of it up to a noise share of 0.1, none from 0.5. On the weak recordings the gate changes nothing
  (pit1, pitc, same_a, dash1: the same colour to the hundredth of a level), so a noisy picture keeps its colour.

The thresholds are the engine's (`aa_set_dma_chroma_gate`, the lab command `dmagate LO HI`, 20 and 35 by default,
`hi <= lo`: no gate), mapped to this gate's measure where the capture card showed the two decoders alike.
`AA_FAST_CGATE=0`: no gate in the fast decoder; `AA_FAST_CGATE=LO,HI`: these thresholds.

On the capture card (sh/gatesweep.sh, py/gateab.py: 20 frames a second apart, each setting in turn; the room was
dark that night, so the camera's own noise is in every figure - they compare the settings, not this scene with the
lit one above). Two runs each of the classic and the fast decoder with its gate:

| | classic | fast, gate | fast, no gate |
|---|---|---|---|
| colour on the OSD's glyphs and sharp edges, mean (levels) | 1.43, 1.46 | 1.81, 1.93 | 4.91 |
| steady colour elsewhere, mean (levels) | 9.10, 7.81 | 7.22, 6.90 | 10.04 |
| pixels whose colour is > 12 levels from the median, a frame | 37 387, 26 684 | 18 581, 23 981 | 27 397 |
| area where the colour moves > 16 levels in 20 s (pixels) | 592 542, 463 208 | 304 832, 317 716 | 436 159 |
| chroma deviation frame to frame, Cr / Cb | 1.91 / 2.81, 1.75 / 2.39 | 1.62 / 2.14, 1.68 / 2.01 | 2.18 / 2.57 |

An earlier sweep the same night (live/gate_b) with the thresholds one step tighter and looser gave glyph colour 0.64
- 0.85 against the classic's 0.81, 0.82 and steady colour 6.1 - 7.7 against 7.1, 8.2: the two gates are not the same
measure, and this one keeps a little less colour for the same glyph colour. Offline on the lit recording (dots1,
py/cgm2.py): glyph-edge colour 6.29 -> 2.06 levels, the 600 strongest-coloured pixels keep 100 %, pale colours (6 -
14 levels) 73 %.

Cost on the box, receiver stopped: 112.6 - 113.0 -> 117.8 - 119.7 us a frame (t1), 146.8 -> 153.7 - 154.3 (dots1):
5 to 7 us a frame. With the gate off the decoder's output is the same checksum as before on ns, t1, p5, j1, n4 and
dots1; with it on, NEON and the C reference agree on all six. The 84 recordings: no result line changed, gate off
or on. `make apptest`: 0 failed.

## The colour gate on a strong signal: branch colorgate merged (2026-12-12)

The branch `colorgate` (two commits on the classic decoder, merged here) gives the classic two gates: the old one (0.2,
0.35) on a weak signal, where noise is what it is for, and a lower one (0.05, 0.15) from 11 dB of video SNR up (12 to
open again), because the old gate took the pale, textured colours of a scene (foliage grey, dark tape rolls).

The fast decoder had the same fault: its gate was set where it showed like the classic's old one. It now has the two
gates too (`aaf_set_colour_gates`; the engine's `aa_set_dma_chroma_gates` and the lab command `dmagate LO HI SLO SHI`
reach both decoders; `dmagate LO HI`: one gate at every level, as before). The strong signal's thresholds apply
above 13.5 dB C/N by the envelope, the weak signal's below 12.5; this gate's own measure for the classic's 5 and 15 is
0.11 and 0.35, where the two decoders show alike (`cg_map` in `aaf.c`). `AA_FAST_CGATE=LO,HI,SLO,SHI` for a test.

Measured offline, each decoder against its own picture without a gate (py/cgm2.py; the classic by `rxfile` with
`ARDSP_DMAW=1`). "Glyph edges": the colour the OSD's letters and other sharp edges get, which the gate is there to
hold back; "pale colours": how much is kept of colours 6 to 14 levels strong.

| recording | | classic, old gate | classic, colorgate | fast, old gate | fast, now |
|---|---|---|---|---|---|
| dots1 (PAL, lit bench) | glyph edges, levels (no gate: 7.3 / 6.9) | 1.07 | 3.44 | 2.28 | 3.57 |
| | pale colours kept | 50 % | 92 % | 74 % | 91 % |
| live5 (PAL, live) | glyph edges, levels (no gate: 7.8 / 6.3) | 1.54 | 4.30 | 2.40 | 3.50 |
| | pale colours kept | 53 % | 91 % | 77 % | 91 % |

So both decoders keep nine tenths of the pale colours now, for more colour on letters and sharp edges than before
(still half of what no gate gives). Not yet seen on the capture card: the unit was in the owner's hands.

Checks: the old thresholds at every level (`AAF_CGATE=20,35`) give the old picture bit for bit (dots1); the weak
recordings (pit1, pitc, same_a, npcut_5745) are the same with the two gates as with one; the classic on pit1 is
unchanged and on npcut_5745 (10 - 11 dB) its colour noise is the same (mean 1.70 / 1.71 levels); NEON equals the C
reference under qemu (the unit was not used); the 112 recordings give the same result lines (the bench has no gate
by default). `make test` 732 checks, `make colourtest` 22 cases, `make apptest`, `desktest.sh` 455: 0 failed.

## The antenna held: the menu's Antenna A and B (2026-12-11)

Found by the live antenna comparison (sh/divab.sh, py/divab.py: the classic and the fast decoder in turn with the
antenna A, B and AUTO, 12 capture-card frames each, the strong signal): with the antenna held the fast decoder had
no picture to speak of.

| before | classic A | fast A | classic B | fast B | classic AUTO | fast AUTO |
|---|---|---|---|---|---|---|
| line lock (hsync) | 98 % | 60 % | 98 % | 63 % | 98 % | 100 % |
| the still scene in the frames (luma correlation) | 0.90 | 0.29 | 0.90 | 0.14 | 0.90 - 0.97 | 0.87 |
| decoder, us a frame | | 773 | | 618 | | 134 - 148 |

The stream with the antenna held (the request's patterns 4 and 5) carries no stamps: the radio stamps a unit only
where it picks the antenna itself. The stretches are there all the same - recordings antA and antB, made with the
classic running: 2 steps at the 23rd burst of every frame's first unit, in antA another step near the 227th burst of
one frame in three - and the fast decoder searched every such unit with every count open, then took the next
unit's phase from all 125: 653 and 658 us a frame on the box for a frame that lasts 272. Live the reader fell
behind and the radio dropped two reads in three (5.1 of 8.35 MS/s read).

Now the count the stamps would give is read from the unit's tail: its last 32 bursts fit the phase the unit began
with, or one a number of steps on (0 to 6), or 1 or 2 back; only that tail's evidence is worked out
(`tl_evidence_tail`), the whole unit's and the search only where there is a stretch to place. The tail also follows
the phase by a bin or two (the search over all phases did that before). `AAF_NSTAIL=0`: the search as it was.

- On the box, receiver stopped: antA 653 -> 180 - 182 us a frame, antB 658 -> 187; NEON and the C reference agree
  on both. Stamped streams are untouched: t1, p5, j1, ns, dots1, live5, pit1 decode to the same checksum, the 84
  recordings give the same result lines.
- The picture of the two recordings, speckle (mean |luma - 3 x 3 median|) per field: antA 5.90 -> 5.02 (worst field
  6.28 -> 5.43), antB 5.62 -> 4.66: the search every unit started a unit with a stretch in it at the later phase,
  and its first 23 bursts came out as a dash.
- Live after the fix (live/div_s2):

| after | classic A | fast A | classic B | fast B | classic AUTO | fast AUTO |
|---|---|---|---|---|---|---|
| line lock (hsync) | 98 % | 100 % | 98 % | 100 % | 98 % | 100 % |
| the still scene in the frames (luma correlation) | 0.93 | 0.88 | 0.89 | 0.90 | 0.98, 0.89 | 0.90 |
| luma change frame to frame, mean / median (levels) | 9.7 / 4.7 | 10.4 / 4.9 | 8.8 / 4.1 | 10.2 / 4.7 | 9.1 / 4.3, 9.8 / 4.6 | 10.3 / 4.6 |
| rows standing out, a frame | 41.5 | 43.0 | 50.8 | 48.0 | 44.9, 51.9 | 47.4 |
| decoder, us a frame; reads dropped | | 186; 0 | | 195; 0 | | 135 - 150; 0 |

  (The room was dark: the camera's noise is most of the frame-to-frame change, and the rows that stand out are the
  OSD's glyph rows, the same count for both decoders.) With AUTO the radio changed antenna 2 to 36 times a second
  in these runs, under both decoders.
- The same comparison with the VTX in pit mode (live/div_p1): that night's pit level gave neither decoder a
  picture on any antenna setting - NO SIGNAL over snow in all eight runs, no frame flat grey (luma deviation inside
  a frame 80 - 87 levels), classic hsync 0 %, fast 22 - 23 % (what noise gives). It does not tell the two apart.
- With the antenna held the decoder costs more than with AUTO (186 - 195 against 135 - 150 us a frame live): the
  stretch in every frame has to be found without a stamp.

## The antenna setting changed: the stream asked for anew (2026-12-11)

Found by changing the menu's Antenna every 0.8 s (A, B, AUTO, ... through the application's cmd hook, as the menu
does) with the capture card running: the classic kept its picture, the fast decoder showed torn and half black
frames. Every capture-card frame of 21 s with 25 changes (sh/antsw2.sh, py/capstream_an.py; the frame's match with
the still scene = luma correlation with the median untouched frame; the room dark, the OSD blinking):

| | classic (two runs) | fast before | fast now (two runs) |
|---|---|---|---|
| match, median | 0.926, 0.910 | 0.910 | 0.921, 0.893 |
| match, worst frame | 0.617, 0.690 | 0.053 | 0.860, 0.794 |
| frames under 0.8 / under 0.5, of 211 | 1 / 0, 1 / 0 | 35 / 24 | 0 / 0, 1 / 0 |
| luma change frame to frame, 99 % / worst (levels) | 17.0 / 26.8, 18.3 / 20.2 | 73.8 / 82.0 | 15.2 / 17.9, 16.2 / 16.5 |
| untouched (AUTO, no changes): match median / worst | 0.960 / 0.932, 0.960 / 0.879 | 0.961 / 0.933 | 0.968 / 0.944, 0.963 / 0.927 |

Two causes, both in what the radio sends when the engine asks for the stream anew (recordings antsw1, made with the
fast decoder running, and antsw2, with the classic: the setting changed six times in each):

1. The new stream's first frame is there 0.6 ms after the last one of the old, its count at 0. The decoder dropped
   its line and vertical lock and the raster without a lock began at row 0 wherever the picture was: the line lock
   was back after 1.6 ms and the vertical after 2.9, but the first whole field with a vertical lock only 28 ms later
   on average, up to 37 (bin/restart_t on live5), and a field or two before it were torn, half of one black.
2. After AUTO is asked for again the radio stamps one unit in eight for a while (22 ms in one case of antsw2, 42 %
   of the units of 744 frames in another). Every unit without a stamp beside a stamped one got the search with
   every count open and the next unit's phase from all 125 - more than real time: live the reader fell behind and
   frames were lost (antsw1: 759 breaks in the frame count, the picture broken for 0.7 s).

Now:

- `aaf_restart_soft` (the bridge calls it for a stream asked for anew; the decoder itself where the frame count
  starts again from 0): the picture's rows go on where they were. How long the break was the frames say
  themselves: the header's word at 16 is the radio's clock (400 MHz, 24 cycles a slot) a fixed time after the
  frame's first read - 110 100 cycles, 98 % of 35 000 stamped frames of five recordings between 110 079 and
  110 205 - and it runs on
  through a new request (antsw2: 251 502 and 247 866 cycles from the last frame of one stream to the first of the
  next, 108 964 between neighbours). The raster without a lock is set to the row and the time the lock was at, the
  break taken off; it counts its rows and draws none until the lock is back (the first reads of a new stream are
  not the signal's: they drew grey and white bars) or 12 ms have passed; the lock then draws on those rows until
  the first vertical sync says exactly. A break of 8 ms or more, or a decoder that had no vertical lock: as before.
- The count from the unit's tail (the section before) also where a unit without a stamp stands beside a stamped
  one, if 16 of the last 64 units had none. A single unit without a stamp among stamped ones keeps the search
  (the tail's count there was worse: worst field's speckle 6.1 for 4.7 on dots1, 8.8 for 4.8 on live5).

Checks:

- antsw2 decoded offline, field by field against the still scene (py/fldcor.py): the three fields with 223 to 243
  of 272 rows off (correlation 0.07 to 0.23) are gone; the fields after a change now differ in 24 to 56 rows, and
  those are the OSD's blinking text and the camera's noise (the rows match the reference best with no shift up,
  down or sideways).
- On the box, receiver stopped: the stretch of antsw2 where AUTO comes back (300 frames) 179.9 -> 152.9 us a
  frame, 4000 frames with two changes 168.6 -> 167.9; NEON and the C reference agree on both and on antA, t1, p5,
  j1, ns, which decode to the same checksum as before at the same cost (t1 109.7 / 109.9, p5 110.5 / 110.8, j1
  147.8 / 149.1, ns 114.0 / 115.1, antA 182.4 / 180.1 us a frame before / now).
- The 86 recordings give the same result lines; the four new ones (antsw1, antsw2 and the two cuts) lock with a
  vertical lock. A join of unrelated recordings (the count from 0 again, another signal, the clock elsewhere)
  decodes to the same checksum as before. `make apptest`, the tests unchanged: 0 failed.
- Latency (sh/lat3.sh, 25 s each, the builds in turn): the last picture row on air -> the field ready for the
  display 4.40 to 4.43 ms median in each of 12 starts of this build and 4.39 to 4.44 in each of 9 of the one
  before. The wait for the vblank that shows it is 1.6 to 2.8 ms in most runs of both (p1 to max; single later
  frames in five runs) and its median moves from start to start (1.87 to 2.31 ms now, 1.88 to 2.05 before): row
  on air -> shown 6.27 to 6.32 ms median in 8 of 12 starts now (the others 6.42, 6.47, 6.52, 6.75), 6.28 to 6.33
  in 8 of 9 before (the other 6.45). The classic that night: 9.35 ms.

## The signal gone and back, and 25 starts (2026-12-11, overnight)

- **Pit mode on for 3 s and off, 20 times, each decoder** (sh/pitcycle2.sh, py/pitcycle_an.py: every capture-card
  frame for 7 s from the switch back; the match with the still scene over the picture's rows above the receiver's
  channel bar, which is shown for 4 s after a signal comes back):

| | fast | classic |
|---|---|---|
| cycles with snow, then the picture | 19 | 19 |
| last frame of snow -> the picture whole for good, median / worst | 0.10 s / 0.30 s | 0.20 s / 0.70 s |
| frames between the two that were neither | 8 | 17 |
| the picture not whole at the end of a cycle | 0 | 0 |
| worst frame after it was whole, median / worst (match) | 0.79 / 0.77 | 0.82 / 0.78 |

  (The capture card gives 10 frames a second here, so 0.1 s is one frame. In one cycle of each run, the 3rd and the
  11th, the picture was there from the first captured frame. The match after the return is under the untouched 0.92 - 0.95 because
  the flight controller's OSD shows a VTX message then.) No cycle came back split or shifted.
- **25 starts of the receiver** with this build (sh/dashhunt4.sh: after each start eight stream recordings of 4 s with
  capture-card frames at 1, 2 and 3 s): 600 frames, speckle 1.09 to 2.22 (median 1.19); the hunt's rule for the
  dotted picture of "Rows of dots after some starts" is over 2.4. None.

## Around the decoder: what the engine did for the classic only (2026-12-11)

Every menu setting and every engine safety net was checked for whether it reaches the fast decoder.

- **The lock watchdog** (no picture for 3 s while the signal is strong: the picture lock starts afresh; doubling
  waits up to 30 s) only told the classic. Now `aa_fast_retune` -> `aaf_retune` on the decoder's thread: line lock,
  vertical lock and levels afresh, the reads' places kept. Test `AA_FAST_LWTEST=22` (the status says "no lock"
  from 22 s until the decoder was told): "picture lost at 22.1s", "lock watchdog: no picture for 3 s at C/N 33 dB:
  the picture lock starts afresh (1)", "picture locked at 26.1s" (the check is once a second); on the capture card
  the picture stayed through it (worst frame 0.75: the NO SIGNAL panel the false status put up).
- **Sound** (the menu's Audio, off by default): the classic takes the transmitter's sound subcarrier from its own
  22.4 MS/s frequency samples (dma_audio.inc); the fast decoder has no sound. With Audio on it would have been
  silent. Now, while the sound is on, the reader hands the frames to the classic (picture and sound, as before the
  fast decoder existed) and back when it is switched off; the change is made between two frames, the plan and the
  fast decoder start as on a new stream. What the classic draws before its lock is not shown (it was one bright,
  torn capture-card frame): the last picture stays until its lock, 250 ms at most. Capture card, "audio 6500" and
  "audio 0" through the cmd hook, two runs: worst frame 0.79 and 0.84 across the hand-over (the flash before, two
  runs: -0.12 and -0.07, luma change 120 levels in one frame; now 17 at most), 0.79 and 0.84 back to the fast
  decoder. This bench
  transmitter has no sound subcarrier ("none found (silence)"), so the sound itself was not heard. With Audio on
  the latency and the CPU are the classic's.
- **Weak signal assist** (menu, AUTO / OFF): OFF now also switches the fast decoder's weak-signal stages off
  (`aaf_set_weak`; `AAF_WEAK` holds for tests). AUTO, the default, is what it did.
- `aa_colour_info` gives the fast decoder's burst lock and subcarrier offset while it decodes.
- **Fade hold** (menu, default 1 s): applied since the antenna test below. Until then the fast decoder showed the
  noisy picture or snow at once. Short runs of held rows are made again from the field's own rows since 2026-12-15 (the
  last section).
- Reaching it already: the picture settings, Sharpness, DMA detail, Noise reduction, Colour, Standard, Without
  signal, the colour gate, Antenna (the radio's), Gain (the engine's control, from the fast decoder's amplitudes),
  Fine tune and the AFC, the DMA watchdog and its fallback (they act on a plan that produces no samples: the fast
  decoder has no such state). Diversity scheme and Narrow filter act on other stream modes than this one.

Checks of this step: NEON and the C reference agree on the box (asw_mix, t1, p5, j1, ns: the checksums of the
commit before, 110.9 to 155.0 us a frame against 110.5 to 154.3); the 90 recordings, no result line changed;
`make apptest` 0 failed; latency, three starts: row on air -> field ready 4.41, 4.42, 4.44 ms, shown 6.31, 6.32,
6.52 ms median.

## The radio made to change antenna, live (2026-12-11, night)

There was no way to weaken one antenna from the bench until this: the engine's test hook
`/tmp/analogascention-esd` ("dA dB", with `AA_DEBUG_HOOKS=1`) lowers one antenna's gain, and the radio's AUTO then
takes the other. Lowering both does nothing, the gain control undoes it. `sh/divloop.sh` on the box runs 22 s of
it: 8 s with 30 dB taken off A and B in turn every 0.5 s, 8 s of A stepped from -8 to +8 and back, 6 s of the
first again every 0.1 s (109 gain writes; the recordings show 8, 15 and 42 antenna changes in 4.1 s of the three
parts). `sh/divdyn.sh BUILD TAG` captures every capture-card frame for 6 s before and 24 s during it, the classic
decoder then the fast one; `py/caprows2.py` counts rows that stand out from the rows two above and below by more
than that row usually does (the OSD's blinking message left out), `py/capmatch.py` the match with the still scene.

Measured on the capture card, frames with such a row among the 241 of the 24 s:

| build | classic | fast |
|---|---|---|
| 8c23258 (the one pushed before) | 0 | 8 (20 rows) |
| 035f9c9, three runs | 1, 0, 1 (2, 0, 1 rows) | 0, 0, 0 |
| this one (causes 5 and 6 below) | 0 | 0 |

Match with the still scene in those three runs, median / worst frame: classic 0.984 / 0.939, 0.986 / 0.952,
0.985 / 0.948; fast 0.982 / 0.938, 0.978 / 0.938, 0.968 / 0.931. No lock lost and no frame dropped by either.
Offline, ten recordings of 4.1 s made while the loop ran (rec/dd, `py/fldsum.py`, the first five fields of each
left out), fields with a standout row / with eight or more / rows in all, of 1987 fields: 155 / 31 / 1155 with
the build pushed before, 10 / 0 / 20 with 035f9c9, 8 / 0 / 11 with this one.

A steady signal for 150 s, every capture frame (1501 a decoder): no frame with such a row from either decoder;
luma change frame to frame, median, 4.19 classic and 4.32 fast.

Six causes, each found on a recording and fixed:

1. **One unit without a stamp about every 100 ms**, on every stream (0.12 to 0.19 % of the units of all
   recordings). The radio delays its reads there: 2 steps on a quiet radio, 6 to 14 while the gain is written,
   twice 74 and 80. The search with every count open found part of it and the next unit's phase hid the rest
   within a native sample: a dashed row. Now the stamps on either side give the two units' total: the first is
   searched for up to that much, the second for exactly the rest (`tl_place2`, `stamp_C2`). The first unit of a
   frame has to wait a frame for the stamp after its pair; that is done mid-field only (field line 2 to 14 before
   the end), so a field is ready when it was. At a field's end the first unit is searched without the total, up
   to 24 steps, and what it found is taken off when the second is placed (steady pictures only: on the weak
   recording same_a the open search counted noise, 68 locks lost for 57). After a pair the next unit's phase is
   still taken from its own signal, but moved by at most 12 bins: without that the weakest recording lost its
   check (pit1: 37 locks lost for 18).
2. **A step back.** The stamps sometimes count one step less than nominal: the reads came 5 ns early, and stayed so
   for 11 to 18 units until the radio stretched again. The decoder kept such a count for the next stretch to
   cancel, as if the stamp had been read a cycle out, and drew a band of 23 to 38 rows of dashes. Three in the
   41 s of the test recordings, and three in the 49 s of stamped units of all earlier recordings (t1, dash1,
   pit1): about one in 16 s on an ordinary strong signal. This is a band of dots on a good picture, seen "from
   time to time". Now each burst of the unit is fitted at the phase it has and at the one a step back; where the
   early phase wins by a jump's price from some burst on, the step is put at the unit's start or end, whichever
   is nearer. In the five cases with a line lock (pit1's had none) the step lay at the unit change, and the unit
   after the count fitted the early phase with 25 000 to 42 500 evidence units to spare (a jump's price: 612).
   Recording t1, field 38: 25 rows of dashes before, none after.
3. **The antenna in use fades.** The radio takes 1 to 1.5 units to change, and the new unit's first 36 to 72 bursts
   are still low: 2 to 3 rows of noise at each change. The classic hides them with its Fade hold; the fast decoder
   had none. It has now: per eighth of a unit (17 us) the power of 32 reads and its spread; a stretch counts as a
   fade when the spread is over half the mean (or there is next to nothing there) and the power under a quarter
   of the level the carrier had, for at most the menu's hold time in a row. A line that runs into such a stretch
   is not drawn, its row stays the field before's. The scan runs one unit ahead of the drawing, so nothing waits.
   After a lost lock the last picture stays for the hold time, then snow. The engine's gain control is told (as
   the classic tells it), else the gain followed the noise up and ended the hold after 0.4 s. Menu Fade hold OFF:
   as before, noise at once.
4. **A step back in a unit that has a stretch too.** The stamps count the two together: 3 steps at the 30th burst
   and a step back at the unit's end read as 2, the search put 2 at the 30th burst and the unit was a step off
   from there on, 3 rows (dd/r2, field 25). A unit that fits less than a quarter as well as its antenna's units
   before it (-1649 there against a mean of -39 587) is searched once more with a step more; better by two jumps'
   price (-39 807), that is taken and the step back put at the unit's end. The second search ran for 96 of
   15 000 such units on dots1, 2 on live5.
5. **Nine steps are a native sample.** 9 x 14 = 126 bins against 125: a unit's reads fit a count and that count
   and nine alike. In the first unit of a pair, where the total is only a limit, 2 steps at the 207th burst were
   read as 11, nothing was left for the second unit, and that one, with 9 steps of its own in three pieces, was
   not searched: 4 and 5 rows (dd/r2 field 146, dd/r10 field 177). The smaller count is taken now unless the
   larger fits better by a jump's price.
6. Left: 11 rows in 8 of the 1987 fields, single rows but one of 3 (dd/r10, field 177: the pieces of that stretch
   read 9, 4 and 5 clock cycles by the bursts' fit, and the search places whole steps of 2).

(What looked like a seventh, one step missing wherever the antenna changes after an unstamped unit - 35 of 37
such pairs fitted badly and the unit after stood 14 bins on - is the fade itself: that unit is the one read while
the old antenna was gone, and the 14 bins are the next unit's own stretch. Searching it with a step more made
the count worse, 20 rows to 38, and was taken out.)

The lock watchdog (above) fired every 3 s in pit mode: reads under 4 in size leave the C/N figure as it was, 33 dB
of the signal before. The fast decoder now reports no C/N for an antenna with nothing to measure.

Pit mode on for 4 s and off, every capture frame (`sh/pitin.sh`, `py/pitin_an.py`), frames of 101 without the
picture: the classic 66 and 59 in two runs, the fast decoder 53, 57 and 51 in three (the last with this build:
no frame of something else between picture and snow).

Cost, on the box, receiver stopped, best of three, us a frame, the build before / 035f9c9 with Fade hold 1 s:
t1 88.8 / 92.4, p5 89.1 / 92.1, j1 126.3 / 132.2, ns 76.2 / 79.5, asw_mix 139.6 / 141.4; this one against
035f9c9, both with the hold: t1 93.3 / 93.4, p5 93.0 / 92.7, j1 134.3 / 130.5, ns 78.4 / 78.1, asw_mix 142.0 /
141.5. Live 140 us a frame on a steady signal, nothing dropped. Latency, three starts each: row on air -> field
ready 4.41, 4.42, 4.44 ms before, 4.41, 4.45, 4.44 ms with 035f9c9, 4.45, 4.40, 4.43 ms now; shown 6.31, 6.32,
6.52 before, 6.30, 6.33, 6.33, then 6.35, 6.28, 6.33 ms.

Checks of this step, both builds: NEON and the C reference agree on the box with the hold off and on (t1, p5, j1,
ns, asw_mix, one of rec/dd); the 90 recordings of the corpus, no result line changed, the 13 new ones all lock
with no lock lost;
weak recordings at full length as before (pit1 18 locks lost, 50 814 lines; same_a 57, 65 976; topit 60, 44 968;
pitc 0, 25 535); `make apptest` 0 failed.

Switches for tests: `AAF_PAIR` 0 off / 1 mid-field only / 2 (default), `AAF_PAIRACQ` bins, `AAF_EARLY=0`,
`AAF_HOLD` ms (the engine passes the menu's value).

## A channel change, pit mode left (2026-12-11, morning)

`sh/chansw.sh` (scratch): the receiver tuned to an empty channel (5800 MHz) and back (5740 MHz) 4 s later, every
capture-card frame, each decoder in turn; `sh/chloop.sh` on the box: the same N times, the log read for how each
lock came back; `sh/tuneloop.sh`: the endless step's repairs counted.

Found, the build of the section above:

- of 40 changes back to the channel the picture was there within the first second 36 times and 4 times only after
  the engine's lock watchdog had started the lock afresh, 3 s late (2 of 6 capture runs: no picture for 6.2 s and
  7.5 s where the classic's was back 0.2 s after the tune). The same out of pit mode once: 5 s;
- on the way out the channel left stayed on the screen for the Fade hold's second (15 equal frames; the classic:
  snow at once);
- back on the channel, a streaked, rolling picture for 0.1 to 0.4 s in 3 of 4 capture runs before the clean one
  (the classic: clean from its first frame).

Three causes:

1. **The fast decoder was not told of a tune.** The engine called `ardsp_retune` only; `aa_fast_retune` was the
   watchdog's alone. A lock made on the empty channel's noise - NTSC, a pulse on one line in five - lived on into
   the channel tuned to, and the fade hold took the new channel for a fade of the old one. Now the engine tells
   both, and `aaf_retune` forgets the hold's reference level.
2. **A lock at the wrong line length did not end on a strong signal.** The line length is held within 0.3 % of the
   standard's, a PAL picture's pulses pass the place an NTSC lock looks at every 250 lines, and a lock 4000 lines
   old ends only after 200 lines without one; the picture's field sync is found all the same, so the vertical
   lock says nothing. Such a lock now ends (`unconf` in `line_begin`) when it is 1000 lines old with a pulse on
   fewer than 35 lines in a hundred and the envelope says 23 dB of C/N or more with reads of 4 or more in size.
   Under that level it is left alone: ending it there cost recordings pit1 and topit 18 -> 52 and 60 -> 88 locks.
   With the limits every weak recording decodes as before but pit1 (50 814 -> 50 812 lines, 18 locks lost both).
   The rule alone, the engine's call taken out again in a test build: 0 slow of 40 changes, a lock on noise seen
   in 4 of that run's status lines.
3. **The endless step did not survive a tune** (engine, both decoders). `es_restart` restarts the step with the
   engines held and then writes the length 1 that makes it endless; that write has to find the step past its
   first tick, and it came 0.2 - 0.6 ms behind the restart's reply. The step then restarted every 77 us - a third
   of every line dark, recording `rec/chback1.bin`, 0.8 s of it - until the length was back (30 ms later, or
   0.35 - 0.5 s when the threads were held up by the tune), then at every field until the watch made it endless
   again a second later: after 18 of 26 tunes back to a channel. The six restarts whose write happened to take
   2.7 - 3.9 ms all held. Now 3 ms are waited between the two writes: 2 repairs in 45 tunes (8 ms: no better).
   The classic conceals such holes; the fast decoder drew them.
   And the step repairs itself (`es_tick`): where the length went back to a field's 30 ms after the restart, the
   length 1 is written once more 10 ms later and the field's again 30 ms after that, no restart. A step caught on
   tick 0 runs on as an ordinary step from the first of these and is endless from the second; one that was endless
   takes no notice. Without the 3 ms (`AA_ES_GAP=0`), repairs by the watch in 13 tunes back: 7 with
   `AA_ES_FIX2=0`, 1 with it on. Both on: 1 in 81 tunes.

After, capture card, frames of 121 without the picture, three runs: classic 40, 41, 41, fast 40, 40, 40, none
streaked, no frame of the channel left. On the box, changes back whose lock needed the watchdog: 0 of 40 with 4 s
on the empty channel (this build; the endless step repaired once in its 80 tunes) and 0 of 60 with 1 s there (the
build with causes 1 and 2 only), before 4 of 40.

Pit mode in and out (`sh/pitin.sh`), frames of 101 without the picture: fast 60, 51, 56, 53, 57, no watchdog line
(the classic 65 and 59 in the last two runs, 59 and 66 before); 20 more toggles by `sh/pitloop.sh`, the picture back within 3 s of the command every
time.

Cost and latency of this build: the decoder as before on the box (t1 92.4, p5 92.9, j1 132.8, ns 79.4, asw_mix
140.7 us a frame against 92.5, 93.6, 133.9, 78.5, 141.4), NEON and the C reference agree with the hold off and
on; row on air -> field ready 4.43, 4.42, 4.42 ms, shown 6.31, 6.26, 6.31 ms. App tests unchanged, 0 failed.
The forced antenna changes once more, frames of 241 with a standout row: classic 1 and 0, fast 1 and 0 (one row
each; the light in the room changed during the first run).

A steady signal for 240 s, every capture frame (2401 a decoder, the fast decoder first, then the classic): no
frame with a standout row from either; luma change frame to frame, median, classic 3.13, fast 2.77; the fast
decoder 141 us a frame, nothing dropped, no picture lost.

The same build under the classic decoder (the engine's two changes run there too): 40 changes back to the channel,
none needing the watchdog, the picture 145 ms after the retune (median of 41, longest 257 ms), no repair of the
endless step in 80 tunes; row on air -> field ready 5.53 and 5.59 ms, shown 8.70 and 10.51 ms (5.57 ms before;
the shown figure follows the start's phase against the screen: 9.33 to 11.71 ms before). The fast decoder on it:
0 of 40 changes late, 4.45 and 4.44 ms, shown 6.67 and 6.33 ms; channel change, frames of 121 without the
picture, classic 41 and 40, fast 40 and 40, none streaked; forced antenna changes, frames with a standout row,
0 and 0; pit mode in and out, 54 and 57 frames of 101 without the picture.

The whole receiver on this build, 30 s, same signal, of 400 %: classic 335.9 %, fast 66.5 % (the decoder 140 us a
frame on this signal, 51.6 % of a core; 57.4 % with the decoder at 110 us a frame on 2026-12-10).

Audio switched on and off live: the classic takes over and hands back (the log's two lines), one capture frame
disturbed at the change, the picture otherwise unbroken.

## Before handing it out (2026-12-11, midday)

What can be checked at the bench without a hand at the antennas, both decoders on the same build, capture card:

| | classic | fast |
|---|---|---|
| other channels and power: 5658 and 5917 MHz at 25 mW, 5800 and 5740 MHz at 200 mW; frames of 81 each with a standout row | 0, 0, 0, 0 | 0, 0, 0, 0 |
| twelve starts of the receiver, the picture locked | - | all in the first second |
| the same, 6 s of frames after each start, frames with a standout row | - | 0 of 731 (14 frames flagged in one start are the flight controller's "PREARM" text) |
| pit mode in and out, five runs, frames of 101 without the picture | 54, 55, 59, 60, 52 | 57, 58, 48, 52, 54 |
| the lock watchdog in those runs | 0 | 0 |

The fast decoder left running 27 minutes (`sh/soak.sh`), read every 2 minutes: memory 33 828 kB at every reading,
the decoder 137 to 142 us a frame, frames dropped 0, pictures lost 0, the lock watchdog 0, the endless step
repaired 0 times, the SoC 50 to 52.5 C; 60 s of capture frames at the start and 60 s at the end: 0 frames of 601
with a standout row in each.

The endless step's watch, and the "1 repair in 81 tunes" above: a false alarm. With the hole count logged every
20 ms after each restart (300 tunes, 2 s apart): all 28 repairs came after a tune to the empty channel, 0 of 151
after a tune to the one with a picture. While the level settles on an empty channel the fast decoder reports
dark stretches in bursts (20 in 40 ms, then none), and the watch counted a second's holes without asking how they
lay. It now wants a field's rate through the whole second (5 or more in each fifth, 30 in all). The same 300
tunes: 0 repairs, the picture locked after every one of the 150 returns, nothing dropped. A step that really
restarts is still caught (`AA_ES_GAP=0 AA_ES_FIX2=0`): 6 repairs in 26 tunes with the fast decoder, 5 in 24 with
the classic; the classic as shipped, 0 in 40. Latency on this build: fast 4.41 and 4.45 ms (shown 6.31 and
6.37 ms), classic 5.50 ms (shown 8.53 ms). Channel change, frames of 121 without the picture: classic 41, fast 40.

All 36 channels of the flight controller's table (bands A, B, E, F, R; 25 mW), each decoder in turn, on every
channel 3 s of capture and then pit mode on for 4 s and off again (`sh/sweep.sh`, `py/sweep_an.py`; build aa53):

| | classic | fast |
|---|---|---|
| channels locked | 36 of 36 | 36 of 36 |
| frames with a standout row (30 a channel) | 0 | 0 |
| pit mode in and out: frames without the picture of 101, median (range) | 54 (21 - 61) | 52 (2 - 60) |
| picture back for good after pit mode ends, median (longest) | 1.8 s (2.4 s) | 1.4 s (3.6 s, on 5843 MHz) |
| lock watchdog, endless step made again | 0, 0 | 0, 0 |

The luma's change from frame to frame was 10 % higher for the fast decoder in the sweep (median 3.12 against
2.82, highest ratio 1.45 on 5828 MHz), but the scene moved during its pass (its match with the first channel's
picture wandered between 0.88 and 1.00, the classic's pass an hour later stayed at 0.97 - 1.00). The three
channels with the largest difference again, the decoders one after the other (`sh/band.sh`): 5828 MHz classic
3.09 / fast 2.96, 5705 MHz 2.63 / 2.83, 5665 MHz 2.80 / 2.88; no frame with a standout row (81 each).

Every field of the output for 4 minutes each (720x576 at 50 a second, `sh/fullrate.sh`; the 1080p capture takes 10
of the 50): no frame with a standout row in 12 004 frames for either decoder; pixels there for one field only:
fast median 11 a frame, classic 11 - 23.

The watch on the endless step has an upper bound as well now (5 to 16 holes in each fifth of a second): a
flickering signal at the band's edge gave 184 a second and one needless repair. With the 3 ms wait off it still
catches the fault it is for (7 repairs in 26 tunes).

Sound: the fast decoder makes its own now, see "Sound in the fast decoder" below.

Not checkable here: an antenna covered or unplugged by hand (the forced changes above lower one antenna's gain;
the signal stays strong), the regular VRX and the goggles. (An NTSC camera: live since the evening, below.)

A data point for slower devices, not the hardware itself: the VRX Pro held to 2 of its 4 cores and a lower clock,
the fast decoder built for ARMv8.0 (`AAF_CFLAGS=-mcpu=cortex-a53`: the kernels a Cortex-A53 would run), live, from
the status lines (the picture was not captured in this state):

| 2 cores at | decoder, a frame | idle of 200 % | dropped | picture lock |
|---|---|---|---|---|
| 1416 MHz | 174 us | 100 % | 0 | held |
| 1104 MHz | 197 us | 85 % | 0 | held |
| 816 MHz | does not keep up | | | lost 3 times in 12 s |

An A53 does less per MHz than these A55 cores, and the regular VRX and the goggles read the radio over SDIO, not
USB: neither is in this figure.

## Sound in the fast decoder (2026-12-11, afternoon)

Until now the classic decoder took over while Audio was on. The fast decoder makes the sound itself now
(`au_group` in `engine/aaf.c`; off by default as before, menu SIGNAL > Audio; `AA_FAST_AUDIO=0` gives the old
hand-over back).

How: the slot rows are the carrier's frequency at 16.67 MS/s, so the FM sound subcarrier (6.5 or 6.0 MHz) is in
them. A burst's slots times the subcarrier's conjugate - the 9 turns inside a burst are the same for every burst,
so the rows are summed lane by lane; each burst's sum is turned to its group's first slot by a fixed turn, and
each block's part of a group once by that slot's phase (slot count and slip, as the colour reference) - into
blocks of 81 slots (9 bursts, 205.8 kHz complex). A block that ends inside a burst takes that burst's rows before
its end, exactly. The blocks go into the
classic's sound ring (`ardsp_audio_ext`), and its reader does the rest unchanged, set up for that block rate:
notch, fine tuning, channel filter, squelch, discriminator, 48 kHz, de-emphasis. So the squelch, the search for
an off-frequency subcarrier and the player are the same code for both decoders.

Two things decided the quality (a 1 kHz tone, +-25 kHz, on a synthetic subcarrier that deviates the carrier by
300 kHz, put into the recordings' reads at each read's own time: `AAF_AUDIO_INJ`, as `ARDSP_AUDIO_INJ` does for
the classic; `micro/aafaud.c`, `py/asnr.py`, tone against everything else from 50 Hz to 12 kHz):

- The two slots of the read gap are left out and the burst's edges tapered (weights 0.4 0.9 1 1 1 0.9 0.4 0 0).
  All nine alike: 34.0 / 28.0 / 29.6 dB on three recordings; the gap's two out: 36.6 / 35.1 / 36.5; with the
  taper 39.5 / 36.4 / 38.9. The gap's slots hold a step of 2 or 3 native samples: next to nothing of the
  subcarrier, all of the step's noise.
- Blocks of 81 slots, not 100: with 100 (166.7 kHz) the reader's discriminator had +-41.7 kHz, and a subcarrier
  30 kHz off its place with +-25 kHz of sound on it folded over and took 0.9 s to be caught. 81 is 9 whole bursts
  (every block the same sum of weights) and gives +-51.4 kHz.

Against the classic's sound, same recordings and same synthetic subcarrier (dB; 4000 frames each):

| recording | 6.5 MHz, 300 kHz: classic | fast | 6.5 MHz, 150 kHz: classic | fast | 6.0 MHz, 300 kHz: classic | fast |
|---|---|---|---|---|---|---|
| live5 | 29.9 | 39.3 | 16.0 | 27.3 | 37.7 | 38.1 |
| box_t1 | 38.0 | 40.9 | 27.4 | 32.6 | 41.4 | 38.5 |
| dots1 | 31.4 | 39.3 | 14.5 | 23.8 | 33.8 | 35.0 |
| live3c | 30.2 | 39.1 | 9.8 | 13.2 | 34.4 | 37.7 |
| live1 | 9.7 | 23.9 | silent | 14.7 | 19.5 | 24.3 |
| live2 | 23.2 | 25.8 | 13.7 | 19.7 | 23.0 | 23.9 |
| st_live | 32.3 | 39.9 | 15.7 | 26.6 | 38.8 | 35.8 |
| divdyn_p1 | 29.6 | 36.3 | 17.1 | 30.2 | 31.7 | 32.5 |

Better in 22 of the 24, 3 dB under the classic in two (6.0 MHz on box_t1 and st_live, both above 35 dB). Without
a subcarrier the squelch stays shut on all eight. A subcarrier off its place (dots1, 9000 frames, from the first
sound on): 6440 kHz 34.4 dB (classic 28.6), 6470 kHz 36.4 (30.0), 6530 kHz 36.8 (32.2), 6565 kHz 20.0 (24.9).

Sound off: nothing of it runs and the fields' checksums are what they were (seven recordings). With the sound on the
picture is the same too (the fields' checksums, nine recordings), and the corpus' 104 result lines are those of
the build before. NEON and the C reference give the same sound, byte for byte (three recordings on the box).

Cost, on the box: the decoder takes 25 us a frame more with the sound on (92 -> 117, 91 -> 116, 133 -> 158 us on
three recordings), the reader 15 us in its own thread, as it does for the classic. `au_group` itself is 413 cycles
a group (`micro/aubench.c`): the rows' sums and the 8 turns in vectors, then 2 or 3 turns by table for the
blocks' parts; what was tried and did not pay is in the code's comments. Off, it costs nothing.

Live on the VRX Pro (build aa54; the bench transmitter sends no subcarrier, so the reader says "none found" and
stays silent, as it does with the classic):

| | Audio off | Audio on |
|---|---|---|
| fast: the unit's busy CPU (of 400 %, 30 s) | 80 % | 99 % |
| classic: the unit's busy CPU | 348 % | 359 % |
| fast: decoder, a frame | about 140 us | 164 - 177 us, dropped 0 |
| fast: row on air -> field ready (two starts each) | 4.41 / 4.43 ms | 4.45 / 4.41 ms |
| fast: row on air -> shown | 6.28 / 6.44 ms | 6.48 / 6.30 ms |
| fast: every field for 60 s, frames with a standout row | 0 of 3001, twice | 0 of 3001, three times |
| the same, frames with a row of 8 or more pixels there for one field | 61, 96 | 75, 80 (253 in the minute after a restart) |

Audio switched on and off eight times in 24 s: no frame with a standout row (1201), no picture lost, no decoder
change (the log has the one "decoder: FAST" line). `AA_FAST_AUDIO=0`: the hand-over to the classic and back, as
before. The classic's own sound, reader changed for the block rate: its output is the same bytes as before the
change (two recordings).

Not checked: a real sound subcarrier. The bench transmitter has none; everything above about the sound itself is
the synthetic one.

## An NTSC camera, live; pit mode's gain (2026-12-11, evening)

The bench camera switched to NTSC by the owner. Everything here is measured on the VRX Pro, on the capture card
where it says frames, both decoders in turn in the same build.

The running fast decoder followed the change from PAL to NTSC by itself (262 lines, 59.8 fields a second, no
restart). The picture has a magenta and green tint in low light under both decoders alike: the camera's.

### What the sweep found: a signal that drops and stays low did not get its gain

36 channels (the flight controller's table), on each one 3 s on the channel, then pit mode for 4 s and out again.
Pit mode on this bench leaves a weak carrier, 7 to 12 dB C/N: a picture deep in noise is possible. In the first
sweep (build 4cdf9a4) the classic showed that picture after about 2 s and the fast decoder mostly not at all:
its NO SIGNAL panel was up in 24 of the 40 frames of pit mode (median; the classic 19), and the picture came back
1.7 s after pit mode ended (the classic 0.8 s).

Cause, from the status lines: the gain stayed 21 counts (22 dB) under what the weak carrier needed, the reads 4 or
5 counts high, for as long as pit mode lasted. Two things held it there. After a lost lock the gain control is
told "a fade" (so that it does not follow the receiver's noise up) for 5 s; the classic's watchdog frees its gain
after 0.75 s. And the fade hold's detector, which compares each stretch with the running level, took the weak
carrier for a fade again and again: a stretch that passed as clean ended one fade, the next began a new one, each
with its second of "a fade" for the gain control and its rows kept from the tracker.

The change (`aaf.c`): one fade lasts one hold time and no longer; its time runs from the first low stretch on,
recoveries of under 50 ms included, and when it is up the level there is becomes the reference. The gain hold
after a lost lock is 0.8 s (`FADE_GAIN_S`). Nothing else: all 111 recordings decode to the same checksum as
before (3000 frames each), the pit-mode and fade recordings over their whole length with the hold at 1 s too,
NEON = C = the build before on the box (t1, p5, j1).

### The sweep again (build adc4b9f), 36 channels, both decoders

| | Classic | Fast |
|---|---|---|
| Channels locked as NTSC | 36 (5780 at the repeat: the test's tune command had not arrived) | 36 |
| On the channel: frames with the NO SIGNAL panel | 0 (but for that 5780) | 0 |
| Pit mode, 40 frames: NO SIGNAL panel up, median (range) | 21 (0 - 40) | 7 (0 - 16) |
| After pit mode: the picture back, median / longest | 0.1 s / 2.4 s | 0.1 s / 2.3 s |
| Lock watchdog, sampling mode repaired | 1, 1 | 0, 0 |

(The panel is read from the frames themselves, `py/sweep_an3.py` in the scratch tree: someone was in the camera's
view, and the flight controller's OSD prints messages, so a comparison with a still scene does not work here.)
In pit mode the fast decoder's picture at 10 dB C/N had more specks than the classic's (taken up in the next
section), and on a channel where the classic shows NO SIGNAL (5865, 7 dB) it shows a picture in noise.

### Every field, the antennas, a channel change, latency

| | Classic | Fast |
|---|---|---|
| Every field for 2 minutes (720x480 at 59.8 a second, 7182 fields): fields with a row that stands out | 0 | 0 |
| The same: lost pictures, dropped frames | 0, - | 0, 0 |
| The radio made to change antenna (24 s, 241 frames): frames with such a row | 0 | 0 |
| The antenna setting changed every 0.8 s (20 s, 211 frames): frames with such a row / rows in all | 14 / 62 | 14 / 27 |
| A channel change to an empty channel and back: frames without the picture, of 121 | 41 | 42 |
| Latency, row 180 on air -> field ready, two starts | 7.34 / 7.36 ms | 6.11 / 6.13 ms |
| Latency, row 180 on air -> shown | 11.60 / 11.82 ms | 8.00 / 8.38 ms |

(NTSC fields have no row 259; row 180 is 59 rows before the field's last, 3.75 ms on air: from the last row the
fast decoder's field is ready after about 2.4 ms, as with PAL's 2.6 ms. These latency figures and the three rows
above them are from the test image's own receiver binary, below.)

## A weak signal against the classic (2026-12-11, night)

Pit mode on this bench leaves a steady carrier of 10 - 11 dB C/N: the same channel, antenna (B), gain (77 / 78) and
receive filter for both decoders, a still scene, every field on the capture card for 8 s (`sh/pitq.sh`,
`py/pitdist.py`: a pixel against the median of five fields of its parity; `py/rowjit.py`: a row's sideways shift
against the still picture). The fast decoder's picture had 2.5 times the classic's change from field to field and
5 times its dots. What the classic does under 15 dB C/N (off again over 16) and the fast decoder did not:

| The classic, weak signal | The fast decoder before | Now |
|---|---|---|
| Noise reduction takes its strong table with the Weak signal assist: 2/16 of a difference up to 10 levels, all of one from 48 on | the plain table always (6/16 up to 6, all from 18) | the same strong table, under the same test of the signal (`aaf_nr_strong`, the receiver's `luma_720`; the colour rows keep the plain one) |
| Click repair (`ARDSP_CR=3`): a step far from the median of the steps around it takes the nearest turn | none | the same rule on the fast decoder's steps (`demod_c`, `demod_neon`), switched by the menu's Click repair |
| A softer luma filter with the assist (half the gain at 2 MHz) | the median of five along the row | then two passes of (1 2 1)/4 (`AAF_WSOFT`) |
| - | the line loop takes 0.15 of each sync edge | 0.03 while the weak stage is on (`AAF_WLOOP=0`: as before) |

Why the dots (measured; `py/fderr.py`, a clean recording with white noise added, the clean decode as the truth): at
10 dB C/N the fast decoder lost or gained a whole turn 0.99 times in 1000 slots, about once a line, where a
discriminator at that level should hardly ever. 73 % of those were at the gap between two bursts. A step of two or
three native samples is put on the turn nearest what its two neighbours say; a read taken in an amplitude dip is
off by e, the neighbour that shares it is off by e too, and from e = a quarter turn on the step lands a whole turn
away. With the repair: on flat picture (swing under 3 MHz around the burst) 3.70 -> 0.29 bursts in 1000 with a
slip at 10 dB, 26.6 -> 3.9 at 8 dB; at edges 37 -> 18.5 and 83 -> 40. What is left is at edges, where the median
of the neighbours is no guide; telling a damaged read from the edge needs the carrier's amplitude (not done).

The same signal on the capture card, classic against fast (two runs each with the final rule; before: one run):

| | Classic | Fast before | Fast now |
|---|---|---|---|
| Mean change against the median of five fields (levels) | 2.00, 1.92 | 4.95 | 1.58, 1.78 |
| Pixels more than 30 levels off | 0.34, 0.30 % | 1.73 % | 0.38, 0.48 % |
| Pixels more than 60 levels off | 0.117, 0.104 % | 0.53 % | 0.134, 0.172 % |
| Dots (connected, over 30) a field | 90, 91 | 385 | 90, 98 |
| Pixels off for one field only, median field (`py/specks.py`) | 51, 50 | 212 | 99, 116 |
| Fields with over 200 of those (of 475) | 46, 35 | 261 | 18, 36 |
| A row's sideways shift, rms (captured pixels, 340 a row) | 0.095, 0.091 | 0.196 | 0.088, 0.087 |
| Rows more than half a pixel off | 0.59, 0.54 % | 1.57 % | 0.06, 0.07 % |

So: the classic's level in noise and in dots a field, steadier rows, and still about twice the single-field specks
in a median field (they sit at edges). Colour frames a second apart (`sh/weakab2.sh`, 14 each): the colour
planes' mean change 1.10 / 1.77 levels (Cr / Cb) for the classic, 0.47 / 1.23 for the fast decoder; both show the
camera's colour. Pit mode switched on and off in a capture at 10 frames a second (`sh/pitin.sh`): frames without
the picture, of about 100: classic 21, fast 2.

What it costs and what it leaves alone:
- Decode time on the box, receiver stopped, three runs: strong t1 114.5 -> 111.2 us a frame, many jumps j1 155.8 ->
  152.9 (no slower); weak n10 131 -> 144, n4 136 -> 144, the pit-mode recording 134 -> 145: about 11 us a frame
  while the signal is weak. No row waits for anything new: the filters use rows and fields already there.
- Latency, NTSC, two starts each: a row handed out 448 / 467 us after its end on air before, 453 / 468 now; the
  field ready 1.09 / 1.11 ms after its last row before, 1.10 / 1.12 ms now.
- The 111 recordings: the 80 over 16 dB C/N (or without a picture) decode to the same checksum as before; the 31
  that change are all under 16 dB. Lock losses as before except two of the weakest: chback1 18 -> 23 with 26 %
  more lines decoded, and np_5785 (7 dB, an NTSC camera), which ended unlocked as "PAL" after 1385 lines and now
  holds an NTSC lock over 4998.
- NEON against the C reference on the box with all of it active (n10, n8, n4, the pit-mode recording, j1, t1): the
  same checksums. Strong signal live, every field for 60 s: 0 fields with a faulty row in 3591, 0 dropped. A
  channel change: 40 frames without the picture (classic 42). Application tests unchanged: 0 failed (7 suites);
  the packaging script's: 455 passed, 0 failed.
- An NTSC camera only (the bench's is on NTSC now); PAL by its recordings.

### Whole fields of noise on the weak signal: a phase left late

Longer captures of the same pit-mode signal (40 s a decoder, alternating, `sh/pitq.sh` with `CAPS=40`,
`py/evcount.py`: fields whose mean change is over 5 times the capture's median) showed something the 8 s ones had
mostly missed: with the fast decoder one to four fields in a row came out as noise all over, a few times in 40 s;
with the classic never.

| 40 s captures, pit mode, 10 - 11 dB C/N | Classic | Fast before | Fast now |
|---|---|---|---|
| Runs | 7 | 5 | 3 (+ 1 of 60 s) |
| Events (fields over 5 times the median, in a row) | 0 | 9, 0, 6, 3, 0 | 0, 0, 0 (0) |
| Largest field (levels; the median is 1.5 - 1.9) | 5.2 | 25.0 | 6.1 |

(The 0.1.0-beta7-fast1 image's binary had them too: 5 events in 40 s, largest field 44. With the new rule switched
off, `AAF_BACKW=0`, in the same build: 1 event in 60 s.)

They came only while the decoder cost 180 - 200 us a frame live, not at 156 - 170: the radio's state with a stretch
in every frame (3 steps at the 30th burst of each frame's first unit here). Caught in a recording (`sh/evrec2.sh`,
rec/ev_c.bin: the raw signal of that field is as steady as its neighbours', no unit from the other antenna, no
gap), and the same offline: field 122 of it 22.0 levels against 2.0 around it. The trace (`AAF_TLSTAT`): a unit
comes without its count, the search places a stretch too many in it, and from the next frame on the phase is 3
steps late - every frame's stretch is not found in its unit (rest 3) and is carried into the next, which is decoded
3 steps off: half the lines noise. The check that exists for exactly this (the earlier start, 2026-12-11, recording
dots1) found the right answer every time - all of the stretch inside, at burst 29 - 31 - and was refused: it asks
for a unit cost under 0, which no unit has at 10 dB C/N (here +14 000 to +40 000), and for four jumps' price of
evidence, which a single step does not give on such a signal. So the phase stayed late until the 64-unit checks
walked it back: 24 frames 3 steps off, 24 more 1 step off.

Now the same finding in a row decides where the cost cannot: the same count and the same rest in this unit of the
frame before, the earlier start placing all of it inside within 3 bursts of where it did then and fitting better by
one jump's price - the third time running it is taken (`aaf.c`, the timeline's "back" check; `AAF_BACKW=0`: as
before). In that recording the phase is right again after 3 frames (0.8 ms) and field 122 reads 2.0. A unit of
noise does not put a stretch at the same burst three frames running. The rule works only while the signal is weak
by its envelope (under 13 dB C/N) and the unit's cost is not below 0, and searches at most six frames in a row for
the same rest, so that a strong signal never pays for it. (Live, a strong signal costs 135 or 160 - 172 us a
frame from one start to the next, with the rule and with `AAF_BACKW=0` alike: the radio's state, not the rule.)
With the limits the recordings above give the same pictures as without them.

The bench's pit-mode signal itself moved during the night: later runs had 7 - 10 dB C/N with the radio mixing the
antennas (B in 39 - 86 % of the units). There both decoders show fields of noise; one alternating 40 s round with
the final build: median field change 14.0 levels for the classic, 8.7 for the fast decoder.

- The 112 recordings (first 3000 frames): every checksum as before. The 35 longest in full: 33 as before, ev_c
  (above), and npf_5745 (pit mode, the antennas mixing), where one field goes from 8.8 to 3.2 levels.
- NEON against the C reference on the box (the event's cut, n10, n8, the pit-mode cut, j1, t1): the same checksums.
- Decode time on the box: t1 112.7 -> 111.1 us a frame, j1 153.0 -> 154.1, n10 144.6 -> 143.0, the event's cut
  167.5 -> 165.3 (three runs each: no change). Latency, two starts: a row handed out 467 / 447 us after its end on
  air, the field ready 1.11 / 1.08 ms after its last row (before 453 / 468 us, 1.10 / 1.12 ms).
- Application tests unchanged: 0 failed; the packaging script's: 455 passed, 0 failed.

What both decoders show alike on this signal, and is the radio's doing: when the two antennas read level the radio
takes units from the noisier one (its choice goes by power). With antenna B's gain lowered by the test hook until
B is taken in 97 % and 90 % of the units (`sh/evdiv.sh`), the median field changes 4.3 and 5.7 levels with the
classic, 4.6 and 5.2 with the fast decoder (1.9 and 1.8 with B alone).

(A first try at the dots, replacing a slot that sticks out from both neighbours by their mean, made it worse: 2.4 -> 3.4 % of
the pixels off. The error of a bad read is in two steps with opposite signs and cancels in the picture's filter;
taking one of the two away leaves the other.)

## The test image (2026-12-11, evening)

`fpvOS-vrxpro-snapshot-fe52988-analogascention-0.1.0-beta7-fast3.img.xz`: the 0.1.0-beta7 test image with the
receiver of this branch (main's 0.1.0-beta7 merged in: documentation and the version; the code of beta7 was in
the branch already), version `0.1.0-beta7-fast3`, commit 7493128 (fast1, of 600bc8c, came before the weak-signal work; fast2, of 14a5a77, before the merge of colorgate: its binary is the one run on the unit below), and `/etc/analogascention.env` with
`AA_DECODER=fast` (the package's new `ANALOGASCENTION_TEST_ENV`, empty in a release). Made in the beta7 image's
build tree with only the receiver's package built again: the kernel is the beta7 image's, byte for byte.

- Offline (the beta7 image's checks, with the settings file and the kernel's identity added): 74 passed, 0 failed.
  No PC name or personal string in the card image, its files or its kernel (0 hits).
- On the bench unit, the image's own receiver binary (Buildroot's build, linked against the codec library)
  started the product's way with the image's `analogascention-ctl` and a settings file as the image has it: it
  says 0.1.0-beta7-fast2 and `decoder: FAST`, locks NTSC after 1.0 s, 0 dropped frames (fast1's binary also recorded: 8 s, 8 MB, in the
  recordings list afterwards), and a recordings-card file with `AA_DECODER=classic` gives the classic. The figures in the
  table above are this binary's.
- Not done: the image written to a card and booted (the bench unit runs an older fpvOS from its own card; the
  0.1.0-beta7 image was not booted before its release either). The application tests and the packaging script's
  tests pass on the merged branch (0 failed; 455 passed, 0 failed).

## The default decoder, and its tests in the repository (2026-12-12)

The fast decoder is the default: `aa_start` takes it for the DMA stream unless `AA_DECODER` says `classic` (or
`ardsp`). Nothing else of the engine changed with that. Until now it had no test in the repository (the checks of
this file are scripts and recordings outside it); `engine/tests/aaf_test.c` is one that needs no recording:

- **The signal**: a camera's composite signal by the standard (75 % colour bars under a white band; NTSC with setup,
  PAL with the V switch; sync, equalising and broad pulses, burst), frequency-modulated as the bench transmitter
  does it (sync tip 0.60 MHz above the LO, 1.88 MHz a sync height), read as the radio reads it in mode 59: the
  22.4 MS/s samples in bursts of 8 on the 24-cycle grid, two units a frame, the 'AAD1' header with the units'
  stamps. On top, what recordings of the radio show: the grid stretched by 1 to 3 steps of 2 radio cycles in 30 %
  of the units and 10 % of the unit changes (the radio: 4 to 50 % of the units), one unit in 150 without a stamp
  and with its 2-step stretch (the radio: one in 740, never two in a row, 158 in 147 058 units of nine
  recordings), the antenna changed every few units (half the amplitude, another carrier phase and DC offset),
  the receiver's noise (band-limited), the carrier gone and back, the camera's standard changed, an FM sound
  subcarrier.
- **`make fasttest`** (PC, the C reference of every kernel; 22 cases, 235 checks, 90 s) and what it measures now:

  | Case | Result (limit) |
  |---|---|
  | NTSC, PAL bars: lock after the stream's start | 4 ms, 20 ms (100) |
  | Bars' luma against BT.601, every bar | within 0.0 levels (1.0) |
  | Hue; saturation | within 0.5 / 0.7 degrees (1.5); 1.4 / 1.8 % low (3 %) |
  | White bar, pixels over 24 levels from the row above | 0 (0) |
  | A row handed out after its line's end on air (offline: the wait the decoder adds) | 280 us median, 417 longest (330, 480) |
  | Camera's subcarrier 150 Hz off, NTSC; 200 Hz, PAL | hue within 3.6 degrees (4.3); 0.7 (1.5) |
  | Stretched grid, NTSC / PAL: such pixels of the white bar | 0.14 % / 0.07 % (0.33 %) |
  | Units without a stamp; two antennas in turn; all three together, PAL | 0.11 %; 0.01 %; 0.07 % |
  | 10 dB C/N, NTSC: luma, hue, saturation | 0.9 levels, 4.3 degrees, 13 % low (4, 6, 15) |
  | 8 dB C/N, PAL | 1.4 levels, 6.4 degrees, 28 % low (8, 10, 35) |
  | No carrier | no picture lock, 60 fields a second of snow (luma spread 94 levels; never a flat picture) |
  | Carrier gone 0.31 s and back, NTSC / PAL | locked again after 4 / 7 ms (150), the picture at the same row |
  | Camera changed NTSC to PAL and back | the other standard within 20 ms (1 s), bars as above |
  | Brightness +30 and contrast 80 %; saturation 50 %; hue +45 degrees | bars within 1.5 levels, 1.5 degrees, 3 % of what the settings define |
  | Sound subcarrier 6.5 / 6.0 MHz, 1 kHz tone, 25 kHz deviation | deviation within 10 %, tone 22 / 24 dB over the rest below 15 kHz (18), picture as above |

- **`make fasttest-a64`**: the same file built for the receiver's CPU; every case runs with the C reference and
  again with the NEON kernels, and both must give the same fields byte for byte. Under qemu's user emulation it
  runs four cases (both standards, the stretches and antenna changes, a weak signal, sound: 8 minutes on the PC,
  longer on CI's runner); CI runs both targets on every push.
- The row-delay check is the latency guard: a change that makes the decoder wait longer for a row fails it.

What writing it showed (none of it changed the decoder):

- **NTSC hue with a camera off frequency.** The burst loop sets each line's phase at its burst; the decoder's
  subcarrier runs at the nominal frequency from there. A camera df off drifts 360 x df x t along the line: 2.9 to
  3.6 degrees at the right edge for 150 Hz (measured), 1.4 for the 72 Hz of the bench PAL camera's crystal if it
  were NTSC. PAL pairs cancel it. Small, and known now; the fix is the loop's frequency in the line's phase step.
- **An unstamped unit without a stretch.** The radio's unstamped units always carry one (it was busy), and the
  decoder counts on that: made without one, and with 2 or 3 steps in the unit after it, the synthetic stream gave
  dashes until the next unstamped unit (20 ms). Not a case the radio makes; the test models the radio.
- **Stretches anywhere.** On the synthetic stream 0.1 % of a flat area's pixels carry a mark of a stretch placed a
  burst or two off; the radio's stretches leave none on the capture card (0 faulty rows in 2401 frames, above).
  The limits here are regression limits on a stream harder than the radio's.

Not verified with this change: the bench unit was not connected when it was made, so the binary with the fast
decoder as the default was not run on it (the same decoder with `AA_DECODER=fast` was, as 0.1.0-beta7-fast2; the
colour gate of fast3 only offline).

## A lock lost in flight came back only to be lost in every field (2026-12-15)

A tester's beta8 flights (NTSC, 147 s and 107 s, C/N 27 - 28 dB median) showed bands of torn, sideways-shifted rows
for single frames, often in runs. The reception logs and the DVR [measured]:

- In about half of the locked fields 18 - 36 lines had no sync pulse found (the bench: about 1 % of status lines).
  A lock older than 4000 lines rides out 200 such lines; a younger one ended after 24. Once a lock was lost, every
  new one died in the next field's stretch: a lock loss in every field for 0.1 - 2.2 s at a time (1401 losses with
  the picture up in the 147 s flight, 914 fields in runs of five or more), each field with a band from the raster
  without a lock, the fade hold's old rows in it for the first second (torn under yaw), then black and white.
- The fade hold did not cause it (the log's `held_frames` is the classic decoder's counter and stays 0 with this
  one; the status line's `held rows` count the hold's rows: one second of holding is about 14 700 of them).
- Where the sync-less stretch comes from in flight is not known: multipath alone did not make it in the generator.

The change: a lock that has shown itself (150 pulses found, on 60 % or more of its lines, its levels good) rides out
200 lines without a pulse as an old one does. Noise finds a pulse on about one line in five, a lock at the wrong line
length on about one in ten, so neither qualifies; weak signals (30 - 45 % pulses) behave as before; the fade hold
after a loss still needs the old lock. New test case "a stretch of 31 lines without sync in every field, the lock
lost once": 30 losses in 0.5 s before, 0 after. All 23 cases pass (x86 C reference, NEON under qemu), 14 bench
recordings decode byte for byte as before. One comparison a line, no buffering: no latency change (not measured on
the box).

## Sound on the pair stream (2026-12-15)

The pair stream (two antennas, `AA_FUSION_STREAM=1`) feeds the same slot rows to the same sound code as mode 59
(`au_group`), so Audio on (menu SIGNAL > Audio, off by default) gives sound there too, through the same reader and
player. What changed: a burst's rows' weights. Mode 59 leaves out the two slots of its read gap and tapers the
edges; the pair stream's grid is uniform (20 MS/s, A and B in turn), so all nine rows count alike
(`au_weights` in `engine/aaf.c`, picked when pair frames start and back when mode 59 frames come; mode 59's sound
and fields unchanged, `cmp2L`: 24 of 24 cases the same as `develop`).

Synthetic streams (`engine/tests/aaf_test.c`, a 1 kHz tone at +-25 kHz on a subcarrier that deviates the carrier
by 400 kHz, colour bars, tone against everything else below 15 kHz):

| stream | combined | one chain alone | mode 59 on the same bars |
|---|---|---|---|
| PAL, 6.5 MHz, C/N 30 | 21.4 dB (with mode 59's weights 9.1) | 0.5 dB | 12.8 dB |
| PAL, 6.5 MHz, C/N 14 | 13.0 dB | -2.4 dB | 7.6 dB |
| NTSC, 4.5 MHz, C/N 14 | 19.5 dB | 13.6 dB | |
| PAL, 6.0 MHz, Rayleigh 20 m/s, C/N 20 | -6.6 dB | -11.8 dB | |
| NTSC, 6.5 MHz, C/N 14, `r_sig14s` (box bench recording) | 9.6 dB | | |

- One chain alone is 10 MS/s: under the 6.0 / 6.5 MHz subcarriers' Nyquist rate. Only the combined stream carries
  them; the "stronger chain" is not an option for sound at 6 MHz and up (4.5 MHz: yes, 6 dB under the combined).
- Fast fading: where the combiner leaves a chain out (a block more than 3 dB under the other), that block is
  10 MS/s and the subcarrier is gone from it, so the sound clicks in every fade. At C/N 20 never leaving a chain
  out (`AAF_PFDROP=0`) gave 9.8 dB instead of -6.6; at C/N 14 dropping only 10 dB under (`AAF_PFD=10`) gave 1.2 dB
  instead of -7.9, the picture's white bar 2.7 dB noisier. Not changed: the picture first.
- Cost on the A55: box bench `run.sh`, `r_sig14s` with `PF_AUDIO=6500` / `FD_AUDIO=6500` (Audio off / on). Mode 59
  measured 25 us a frame for the decoder's part; the sound reader is ~15 us on its own thread.
- NEON = the reference: the sound blocks are in the checksum of the pair sound case that `make fasttest-a64` runs.

Not checked: a real sound subcarrier (the bench VTX has none), the box's figures (to be measured).

## Checks

- NEON against the C reference of every kernel (`AAF_REF=1`): the same field checksum on the box, on strong, empty
  and weak recordings (ns, t1, p5, j1, n10, n4, n2, sw_n2; after the dots fix ns, t1, p5, j1, n4, dots1).
- 82 recordings of the stream (67 as before, 14 new weak ones, the dotted one): 79 lock with a vertical lock; the two of an empty
  channel do not lock; lock losses only in the two pit-mode recordings that have stretches without a signal. Of the
  67 earlier recordings one result line changed (pit1, its stretch of snow).
- Strong recordings decode to the same checksum as before the weak-signal work (live5, RO1, t1, p5, ns).
- `make apptest`, the tests unchanged: 0 failed.
- `make fasttest`: 0 of 22 cases failed; `make fasttest-a64` under qemu: the NEON kernels' fields equal the
  reference's.

## Not done

- A real sound subcarrier: the fast decoder's sound was checked with a synthetic one (the bench VTX sends none).
- The antennas with a real obstacle (one covered or unplugged) were tried by the owner on the fast20 test image
  (2026-12-12, no fault reported); the bench test above only lowers the gain.
- The classic decoder's removal: it still decodes the other stream modes and carries the sound reader (the intro).

- The regular Ascent VRX (2 x Cortex-A53, radio over SDIO): not run there. On the BetaFPV P1 HD VRX Nano and VR04 HD,
  with the same cores and bus, the decoder runs since 2026-12-30 on both cores (`engine/aaf_split.inc`): SDIO carries
  the stream at 100 MHz (41 MB/s measured), not at the usual 50 (21 MB/s).
- The 780 -> 720 column step costs 15 us a frame live. The Cortex-A55 runs 128-bit NEON on a 64-bit datapath, so
  a rewrite gains little; decoding at 720 columns from the start would remove it.

## Fade hold: the rows it keeps made again (2026-12-15)

In flight the owner saw bands in the middle of the picture where every other row or two showed the picture as it was
a field earlier, moved sideways against the rows around them. The fade hold did it: a line that runs into a fade
(`fade_scan`: an eighth of a unit under a quarter of the running level, and noisy) is not drawn, so its row keeps
the field before's - the other field, 1/60 s older and half a row off. On a still picture that cannot be seen; with
the quad moving it is the picture as it was. Fades of a line or two at a time (an antenna change takes one to two
units; nulls while flying) leave such rows between this field's own, a band of them. On the bench box with a still
camera the hold kept 711 rows in 2.5 minutes (669 of them in the first second, at the start's AFC move), so it
happens there too, unseen.

Now (`held_fill` in `aaf.c`) a run of up to 12 held rows (`HF_MAX`) is made again when the row
below it is drawn, from this field's rows above and below it, as STEADY's weave decides (`app/fieldout.c`): a pixel
of the field before stays where it lies within 6 levels of the range of the two rows around the run (still: its
detail kept), beyond that it fades over 16 levels to the line between them (moving: this field's picture). Longer
runs - the picture gone - stay held, as the hold is meant to. The colour comes from the row pairs around the run.
The rows go to the line call then, in order, just before the row below them (a few lines late; the application's
own copy of the rows, `aa_fast.c`, is made there, so this matters). Status line: `held rows N (M filled)`. (Since
the same day only the fade's columns of such rows: below.)

Measured on a recording of the quad's camera (1.4 s, C/N 37 dB) with 1127 fades of 252 to 4032 reads and two of
40 000 put into its reads (`tools/devloop/fadeinj.py`, decoded with `aafbench`), against the same recording without them, rows 20 - 255:

| | rows from the field before, field buffer painted between fields (everything moved; a development option of `aafbench`, since removed) | luma error, mean | the still picture, buffer not painted: luma error, mean |
|---|---|---|---|
| hold as before | 2348 | 16.8 | 1.42 |
| rows made again | 88 (the two long fades) | 2.45 | 1.39 |

`make fasttest` has a new case (`fade hold: ...`): short fades in colour bars, the buffer painted after each field;
made again, no painted row may be left and the line call must have every row in order (while the fill could be
turned off, a second case checked that without it the painted rows show). Live on the box: held rows 321, 283 of them filled at the start, nothing else changed (hsync
100 %, no frame dropped, decoder time as before).

**The detector fired on a strong signal (same day, a flight).** A raw recording of 12 s of flight indoors (C/N 29
to 32 dB) had 978 rows held. Decoded again with the hold off, matched to the eighths that set them off:

| eighth's power / running level | rows held | specks a row (median) | rows with > 5 specks |
|---|---|---|---|
| under 0.003 (-25 dB) | 5 | 139 | 100 % |
| 0.003 - 0.01 | 12 | 2 | 25 % |
| 0.01 - 0.26 (-20 to -6 dB) | 819 | 0 | 16 - 30 % (rows not held: 11 %) |

So a quarter of the running level (6 dB) was far too little: multipath dips the carrier 6 to 20 dB while the
signal is still 10 to 24 dB over the noise, and the line decodes clean; the hold put the field before's row there.
The classic decoder never did this: its rule is a frame's own C/N under 8 dB. Now the fast decoder's is the same
(`fade_scan`, `FD_CN`): an eighth is a fade where its power is under
10^(8/10) x 2 rip^2 of the running level (the antenna's C/N by its envelope ripple, less the dip), and under a
quarter as before. The flight recording: 978 rows held -> 10, those 10 as bad with the hold off (131 specks a row,
every one speckled). The recording with put-in fades: 2565 -> 2444 held (the rest: eighths only partly in a fade,
79 rows more than 6 levels off of 17464); `make fasttest` unchanged. A field of the flight with the old rule shows
the owner's bands; with the new it is the hold-off picture.

**Only the fade's columns, and a still test (same day, a flight with the quarter rule and the fill).** On the DVR
the fill made whole rows again where a third of each was in a fade, and wiped an OSD's letters: with a run of held
rows through white text, dark rows above and below it, the range test took the text for something that moved and
put the line between the rows there (77.9 s: the `45` and `27:97` gone in the middle). The decoder knows the fade
to the read: a held line is now drawn as any other, and only its columns in the fade (`held_span`: the fade's
stretches by the pixels' times, 10 columns more each side) are made again. In the flight recording the median held
line had 19 % of its picture in a fade (real dropouts, the 8 dB rule: 32 %); made again: 26 % of the width. Those
columns are kept as the field before left them just before the line is drawn over them (`pvh`: the fade is known at
the line's start), and the row below the run likewise (`pvb`) - nothing else is copied. The field before's pixel is
kept where it is in range, as before, or where the row below the run is still as the field before left it (within
10 levels, the most of 5 columns): an OSD's letters, still while the picture moves. Longer runs than `HF_MAX` get
the field before's in their columns only.

Measured on the 12 s flight recording with the quarter rule (940 rows held), against the line decoded with the hold
off, rows where that one is clean; the OSD's rows are 205 - 240:

| | whole rows: luma error, mean | in the columns made again: mean / 99th % | bright pixels (> 200) of the OSD's rows (17 rows) |
|---|---|---|---|
| field before's row (the hold as it was) | 12.2 - 13.8 | 13.2 / 62 | 19.5 |
| whole row made again (first fill) | 6.4 - 6.9 | 6.6 / 18 | 45.4 |
| fade's columns, range test only | | 6.6 / 18 | 45.3 |
| fade's columns, still below the run (this) | 1.4 - 1.7 | 6.8 / 18 | 24.4 |
| fade's columns, history of every row: still at the pixel and around the run (tried) | 1.6 - 2.0 | 8.0 / 21 | 16.3 |

The history (each row as the last two fields left it) bought the OSD's letters back further, but kept more of the
field before where the picture had moved, and cost 4 - 5 us a frame on the box whether anything faded or not -
copied before the drawing or after it, prefetched, with non-temporal stores, or as a change map per 4 columns, all
alike or worse. Dropped.

**Near white kept (a second flight, two raw recordings of 12 s, 4936 rows held, the same day).** Scored the same way:
the fill beat the field before's row everywhere (short runs 1.8 - 3.1 against 9.3 - 12.1; the fade's columns 7.8 -
8.1 against 11.2 - 15.8) but for the OSD's bright pixels, 49 - 58 levels off against 16 - 18. The worst: the `S`
icon's bottom stroke, one row of a field thick, in a fade; the field before and the one before it both had it (255),
but the rows around it are dark (the range test) and the row below, of the other parity, half a row off, differs
from the field before's even when still (the still test). So a pixel of the field before at 240 or more is kept too
(`KB`): 0.5 % of the pixels made again change, 85 % of them nearer the line as decoded with the hold off, the error
removed 10 times the error added, most of them outside the OSD (highlights); the OSD's bright pixels 16 - 29. 215 ..
245 alike. One indoor flight: a moving bright sky or glint outdoors may keep more of the field before; not measured.
`make fasttest` paints the buffer at 1, darker than the picture's black (a paint of 255 is now kept, as meant).
A third flight (three recordings of 12 s, 6436 rows held, the quarter rule; not looked at before the rule was made):
short runs 1.8 - 3.6 levels off against 9.2 - 15.1, the fade's columns 7.6 - 8.6 against 10.7 - 15.0; the OSD's
bright pixels 14.6 - 24.4 (without `KB` 22.9 - 62.3, the field before's row 18.6 - 22.9); of the pixels `KB` changed
86 - 94 % nearer, the error removed 8 to 45 times the error added.

What the fill does not do: a fade over more than `HF_MAX` rows. In that flight one took rows 126 - 193 of a field
nearly across (64 rows held; with the hold off the band is noise): its columns are the field before's, and on the
DVR that is the old band of rows moved sideways (30 s). The 8 dB rule holds 30 rows of it, still a band. A long run
could show the line as received instead (noise, not moved); not done.

The development switches used for all this (`AAF_FDCN`, the quarter rule back; `AAF_HFILL`, the longest run filled,
0 none; `AAF_FDLOG` in an `AAF_DEBUG` build, every fade eighth and held row; `aafbench`'s `AAF_POISON`) are gone: the
8 dB rule and 12 rows are fixed.

Decoder time on the box (A55, receiver stopped, median of 7, us a frame of 271.8 us of signal):

| | quad camera, no fades | 12 s of flight, quarter rule (137 rows held) | camera with put-in fades (2528 held, 2440 made again) |
|---|---|---|---|
| before: the held line not drawn, its row the field before's | 110 - 112 | 125 - 126 | 109 - 110 |
| history of every row (tried) | 117 - 118 | 130 - 131 | 132 |
| in place (this) | 113 | 126 - 127 | 118 |

With fades a line is now drawn where before it was not, then made again. `make fasttest`'s fade cases paint the
buffer after each field and check that only the fades' columns are made again; without the fill the paint must
show in the kept columns.

Known limit, not changed: a fade that straddles two of `fade_scan`'s eighths is under its threshold in both (each is
only half faded), so the lines it hits are not held at all and show part of a line of noise. Fades that start on an
eighth (an antenna change: whole units) are found.


## The field parity, and levels after a channel change (2026-12-16)

A sync scorecard over the 66 recordings of the corpus (`fast20/rec`, `rec/dd`, `rec/nz`, two of
`bandwidth/fusiondec/pic/p13`): every line the tracker draws, its place against a straight line through the measured
sync edges around it, and its field line against the vertical intervals (the two fields' clusters of mid-line pulses,
312 and 313 lines apart, NTSC 262 and 263). Lock, jitter and the noise ladder were as expected [measured]: clean
signals 7.5 - 13 ns rms, the ladder rec/nz 10.7 ns (clean) to 29 ns (2 dB) with no lock lost at any step. The
vertical count was not:

- **The field parity** (which field of the frame a field is: the callback's parity, and the half line its rows are
  drawn at) was wrong on 138 809 of the 1.84 million drawn lines (7.5 %), a line of vertical bob. The first field
  start read after a lock has no field before it to count from, and it kept the parity the lock began with: wrong
  by chance, for the first three fields (about 60 ms) of most recordings. After a gap in the stream or a lock taken
  again in the other field it stayed wrong for the whole lock: the readings then alternated between one that
  disagrees and a trusted one that agrees a line off, and the agreeing one cleared the count of disagreeing ones
  before it reached two. Recordings antA 48 % of their drawn lines, antsw2 55 %, antsw1 35 %, synclip 42 %, chback1
  all of its locked ones.
- **Levels after a channel change**: on chback1 a lock taken in the moment after the change had its levels 1 - 1.9 MHz
  off for 0.73 s. New levels need twelve lines in a row with a pulse whose tip and porch agree; one receive chain
  still settling gave stray lines (two lines in three), and each started the count over.

The changes (`engine/aaf.c`, `line_begin`):

- A field start with no field before it to count from takes its parity from its first line's sync pulse: a line's
  (4.7 us: the slots 3.0 - 4.2 us after the edge still at sync level) or an equalising pulse's. On clean recordings
  that agreed with the parity the lock settled on at 201 of 204 PAL and 233 of 245 NTSC field starts.
- A trusted reading clears the count of parity disagreements only when it also agrees in place.
- While twelve agreeing lines are collected for new levels, up to three stray lines for each agreeing one no
  longer start the count over (not on a weak signal: there the levels follow a tenth as fast, and the change made
  pitc's pulses found 61 -> 55 %).

On the corpus [measured]: drawn lines with a wrong field line 144 542 -> 7 020, of them with the wrong parity
138 809 -> 1 419 (none left on the clean, antenna and NTSC recordings; synclip 7 903 -> 1 095 on its stretch of clipped
sync); lock losses 286 -> 282 (chback1 35 -> 31, jitter there 52.2 -> 46.5 ns rms, p99.9 259 -> 232 ns), every other
recording's losses and jitter as before. The level change alters only antB, antsw1, chback1, synclip and topit.
One mean of 20 slots a line more, no buffering: no latency change.

New `make fasttest` cases (the generator's camera can mark its first field, `gen_t.mark`, and start in the second,
`gen_t.t0`): "field parity from the first field" (PAL, NTSC; a start in either field) and "field parity after a gap
in the stream" (frames lost: NTSC 30 and 40, PAL 80 and 100). On the decoder before the change all four fail (the
NTSC start in the second field: 17 of 17 fields swapped; every gap: all fields after it swapped); with it they pass.
The level case was not made in the generator: a carrier step on a running lock is followed by the levels as they
are, and the stuck state needs a lock taken during the step.

Still open: the real pit-mode recordings at about 7 dB C/N (same_a: 72 locks lost in 4.3 s; np_5785, NTSC: no right
lock in 4 s; pitc: 47.5 ns rms, p99.9 273 ns), which the white-noise ladder does not show.

## Stutter on a weak signal: late fields and frozen rows (2026-12-18)

Testers on beta8 and earlier: the picture stutters when the signal is low, which makes low-signal flying impossible.
What a stutter is here, measured per field handed out (`explore/stutter`: the decoder over recordings and the
simulator, each field's time on the stream's clock and each visible row compared with what the application's copy of
it held at the field before): a field handed out later than the raster's pace (the screen shows the field before
again for one refresh or more), and rows that are not made new (byte for byte the field before's: a frozen band, or a
frozen picture).

**Late fields** [measured]. The tester's beta8 reception logs (147 s and 108 s of flight): while the signal was weak
(C/N under 14 dB or no lock) 3.4 - 4.7 % of the fields came late - up to 82 and 105 ms, 2 - 3 a second - and the
display repeated the field before 5.6 - 6.0 times a second there, against 0.2 - 0.95 with a strong signal. Two causes
in `line_begin`, both unchanged from beta8 to a87ac19:

- A vertical move (a field start read elsewhere than the lock had it) ends the field in hand only past its 201st
  line; before that the field went on from the new start, so the field handed out was late by the lines it had drawn
  (up to 201 + a whole field). The worst case is a lock's first field start: field line 0, while the raster without a
  lock had been drawing that field - its rows were never handed out.
- A lock that never had a vertical lock, ending (on a weak signal noise makes and ends such locks every few fields),
  started the raster without a lock again at row 0: the field it was drawing was never handed out.

Now (`AAF_FLUID` bits 1 and 2, on): where going on would make the field longer than 1.25 fields since the last one,
the field as it stands is handed out at the move (`field_early`, its rows not drawn since are the field before's) and
the new one starts there; and the raster keeps its rows when such a lock ends (the lock's line, standard and time as
before, from the row the raster is at). Pit-mode recordings: same_a 14.1 % of fields late (48 ms) -> 0 (24 ms
longest), np_5785 21.7 % (53 ms) -> 0, pit1 2.6 % (47 ms) -> 0, topit 11.3 % (130 ms) -> 1.0 % (47 ms, stream
restarts in the recording). The lock itself is the same line for line (lines, sync pulses found and lock losses equal
on every recording); only fields that were dropped are handed out.

**Frozen rows** [measured]. The fade hold (the menu's Fade hold, 1 s since 0.1.0-beta4) kept the field before's rows
for as long as a fade lasted, up to the hold time, and the whole last picture after a lost lock. A signal gone for a
moment froze the whole picture (generator: 227 of 240 rows the field before's in a field, signal gone 0.12 - 0.37 s;
recording synclip: a picture frozen for up to 1 s); on fading signals the hold kept bands of rows (hybrid simulator,
mean C/N 6 - 14 dB, fading 20 - 386 Hz: 0.8 - 9 % of the rows, bands in up to 15 refreshes a second, a row frozen for
up to 100 ms; beta8 6 - 16 %, up to 180 ms; this build: 0 %, bands in at most 0.7 refreshes a second, no row frozen). Now (`AAF_FLUID` bit 4): a run of fade rows longer than `HF_MAX` (12) shows
its lines as received - the fade's noise, no colour - and after a lost lock the raster shows the signal as it comes;
short runs are made again from the rows around them as before. synclip: rows frozen 37.4 % -> 0.2 %, the longest
frozen picture 998 -> 140 ms.

On the bench unit [measured, capture card at 60/s, static camera, PAL, VTX 25 mW in pit mode; the installed beta8,
a87ac19 and this build in turn, three rounds each, 24 s a run; `explore/stutter`]: with the signal stepped (pit mode
off and on every 5 s) beta8 and a87ac19 froze the whole picture at the steps, about 1 s in all each time (the Fade hold's
time, in one or two pictures of 0.4 - 0.6 s; 2 - 9 pictures held 100 ms or longer a run), this build never (longest picture 50 ms at 1080p50, 33 ms at 1080p60); the decoder's
fields a second in its worst second fell to 24 - 44 (beta8), 29 - 45 (a87ac19), 48 - 50 (this build). With the VTX
left in pit mode (C/N 7 dB, sync found on 40 % of the lines) no build froze, and the worst second had 40 - 44 / 42 - 46
/ 48 - 50 fields. Decoder time a frame (median of a run): a87ac19 172 - 215 us, this build 199 - 215 us (the same
within the runs' spread); read -> decoded 182 - 215 us mean (a87ac19), 197 - 214 us (this build). Nothing waits for more of the signal than before: no latency
change.

`AAF_FLUID=0` gives the decoder of a87ac19 field for field (69 recordings). Strong recordings decode byte for byte as
before from 0.5 s on (57 of 69 recordings identical in every field; the 12 that differ are the pit-mode, channel-change,
antenna-switch and stream-restart ones); in the first field after the lock a field can come early instead of late.
`make fasttest` has seven new cases (the signal gone, jammed and found at another phase; long fades).

On an installed receiver the switch is a line in `analogascention.env` on the recordings card (or
`/etc/analogascention.env`): `AAF_FLUID=7` the default, `AAF_FLUID=3` the hold look of before with the fields on
time, `AAF_FLUID=0` as before. `analogascention-ctl` takes `AAF_` names from these files since this fix (before, only
`AA_` and `ARDSP_` names: an `AAF_` line was left out); `desktest.sh` case 29.

## Two antennas decoded together: SIGNAL > Antennas FUSION (2026-12-20, experimental)

**What it is.** A menu row, SIGNAL > RECEPTION > Antennas: SELECT (the default, today's path: the radio picks the better
antenna before every line, mode 59) or FUSION. FUSION loads a second radio image, `analogascention-dmafuse.img`
(`firmware/open8030-analog-dmafuse.patch`, sha256 `fb31be88...`; a release asset since 0.1.0-beta10, installed by
the package and the add-on), which streams both
antennas' samples to the box (stream mode 61, the "pair stream"); the fast decoder's pair branch combines them
(`engine/aaf_pairs.inc`), and the host chooses per 225 us unit what the radio reads (`engine/aa_fusion.c`). The row
shows only on the DMA path with that image installed; a change restarts the receiver (on the unit: the picture back
16.0-16.4 s after the confirming OK, 15 switches, none stuck; no reboot, no HD in between). Where the pair stream does
not start, or fails twice, the mode switch goes on with today's image (SELECT) until the next stop or restart; the
menu still says FUSION.

**What it does (measured on the unit, 2026-12-20, capture card at 60/s, the fade emulator, pit mode, both antennas
about 12.5 dB C/N).** With both antennas up it has less frame-to-frame noise than SELECT: 1.9 against 3.0 levels on a
static picture (0.65x), err 2.3 against 3.2. With one antenna held down for 9 s it goes to the other antenna (after
20 ms) and is as clean as SELECT. Short single-antenna dips of 20-120 ms (script wrand): break-ups 5.2 % of the frames
in the dips (4.4-6.0, 4 rounds, pastel picture) and 3.8 % (75 % bars, one round), against SELECT's 2.0 % (1.6-2.4) and
1.8 %. Antennas down by turns for 0.5-2 s (walt): 1.3 % (0.7-2.2) and 0.2 %, against SELECT's 0.1 % and 0 %.

**What it does not do.** It does not beat SELECT on break-ups in any fade test of that night: SELECT's per-line choice
is quicker than the host's. It does not make a steady signal better than the better antenna alone (the radio reads
the two antennas in turn, each at half rate, about 1.2 dB). It does not help when both antennas fade at once. It
costs CPU and delay: on the unit about 2.4-2.8 cores against 0.7 for SELECT, decode delay 170-196 us mean against
145-156 us (+0.02-0.04 ms). **Known fault: the dual itself (both antennas combined) breaks the picture while antenna A
is faded on a bright picture** (a pastel ladder: 86-89 % of those frames, the picture bent; antenna B faded: 1-3 %;
75 % bars: 0 %). Rule 0 escapes it by leaving for B within 20 ms; anything that stays on both antennas through such a
fade (forced dual, rule 1) does not. Cause not found (not the weak-signal stage: capping it changed nothing). The
fades are the emulator's (one depth, one antenna at a time, a 10 ms grid); real fading has not been flown with it.

**The choice of what to read.** Rule 0 (`AA_FUSION_AUTO_RULE=0`; the default until 2026-12-20): one antenna alone 20 ms
after the other is under 3 dB and 3 dB below it, back to both at 4.5 dB / within 1.5 dB, with probes; the
decoder-health rule (a dual the decoder cannot hold under echoes: the decoder's per-block selection, then one
antenna). Rule 1 (the default since the owner's decision of 2026-12-20; fuseprod): both
antennas through a dip, one antenna only for an antenna under 3 dB for 2 s (`AA_FUSION_AUTO_DIP_MS`) or for 0.3 s while
the dual fails (two lock losses or re-levels), then probes every 100 ms for 2 s. Offline (the bench1219 fade scripts
replayed through the real choice code, and the closed-loop simulator) rule 1 matched forced dual and beat rule 0
(e.g. a 12 dB weaker antenna with fading: 1.5-1.9 % against 8.6-9.5 %); on the unit it lost to rule 0 (walt, pastel:
45.9 % against 1.3 %) because of the fault above. After the weak-stage fixes below (explore/weakstage, 3 rounds x 2
pictures x 2 scripts on the unit) rule 1 beat rule 0 in every script on both pictures (break-ups pastel wrand 2.3 against
5.3 %, walt 0.0 against 1.6 %; bars 1.6 against 4.5 %, 0.0 against 0.9 %) and matched SELECT except on the pastel
picture's random fades (2.3 against SELECT's 1.3 %): rule 1 is the default since then, FUSION itself stays OFF.

**The weak stages without a step, and the pair stream's figures (fusion-weakstage, 2026-12-20).** (1) Stage 2's
vertical median took this row and the two above it: every edge moved two frame rows down whenever the C/N crossed
stage 2's 9.8 / 10.8 dB (after a deep dip). Now (`AAF_WKC`, default 1 since the owner's decision of 2026-12-20; 0 =
the old median) its third row is the field before's row just below this one, a centred median: on the unit the frames
after a dip at the 2-row offset went from 7.2 % to 0.0 %; weak_now gets a hysteresis (on under 12 dB, off over 13).
It changes the fields of every synthetic weak-signal case that runs stage 2 (aaf_test checksums; thin OSD strokes in
stage-2 frames a little rougher in the simulator, 0.241 -> 0.303 share off). (2) The weak level rule follows a carrier
that moves with the picture's brightness (`AAF_WKLF` 12 sigma, default; 0 = the old rule). (3) The pair stream rates
its stages by each chain's own envelope figure, the better chain's (`AAF_PFENV` 2), and its gain control follows the
larger chain (chain B off the rail at 25 mW).
