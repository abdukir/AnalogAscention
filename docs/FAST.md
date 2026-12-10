# The fast decoder (`AA_DECODER=fast`)

A second decoder for the DMA sample path (mode 59 frames), written for speed: `engine/aaf.c`, behind the engine's
row and field callbacks through `engine/aa_fast.c`. The classic decoder (`ardsp.c`, `dma_tl4.c`) stays the default;
the fast one is chosen with the environment variable `AA_DECODER=fast` and needs the build flag `-DAA_FAST` (the
application's Makefile sets it; the test builds do not, and compile unchanged).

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

## Checks

- NEON against the C reference of every kernel (`AAF_REF=1`): the same field checksum on the box, both builds.
- 61 recordings of the stream: all lock, 0 lock losses; holes reported only in the two that have them. The
  recording of an empty channel does not lock.
- `make apptest`, the tests unchanged: 0 failed.

## Not done

- The regular Ascent VRX and the goggles (2 x Cortex-A53, radio over SDIO): not run there. Whether SDIO carries
  the 33 MB/s stream is not known.
- The 780 -> 720 column step costs 15 us a frame live. The Cortex-A55 runs 128-bit NEON on a 64-bit datapath, so
  a rewrite gains little; decoding at 720 columns from the start would remove it.
