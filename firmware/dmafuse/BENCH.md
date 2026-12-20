# dmafuse on the bench (VRX Pro, 2026-12-16, RAM-loaded image fad0062e..., no RF signal: noise only)

Session g1 (`fuse.sh` stages; the unit back in HD after the session):
- F1: HCLK 400 refused (-22); clock words stock.
- F2: STREAM mode 61 HW at stock clock: 7.576 M pairs/s, 10 s, 0 errors.
- F3: hclk 300 + 0x20c 0x30000000 + w20a taps: 9.836 M pairs/s, 39.7 MB/s, 120 s, 0 errors; the clock read stock
  right after the stream stopped (lowered by the image).
- F4: policies, 10 s each, 0 errors: A held = 1225/1225 units A; B held = 1225/1225 B; dual = 1225/1225 dual;
  auto = 930 dual / 293 A+tail / 2 B+tail (402 changes; noise levels A 38, B 13). No single unit read a native sample
  twice. 9.70-9.92 M pairs/s.
- F5: dead man 2 s without renewal: error frame code 85 at ~2 s, clock back at stock.
Not yet run: F6 (engine end to end with AA_FUSION_STREAM=1) and anything with a picture.
- F6: this branch's receiver (static aarch64 build), RAM-staged, `AA_FUSION_STREAM=1 AA_FIELD_WD=0`, image dmafuse:
  the engine started mode 61 with hclk 300 + 20 MS/s + w20a, 9.81-9.83 M pairs/s, 39.2-39.3 MB/s, 4865-4875
  frames/s, 0 seq/unit gaps, restarts, broken, bad or error frames over 25 s; whole receiver 9.8 % CPU of 400
  (reader thread 7.0 %; no decoder hooked, so no picture). `analogascention-ctl stop` returned the unit to HD.

# Image 271f0342... (chained units, the order stamps, HCLK op 10): bench 2026-12-16

Session g2run (`bandwidth/fusionradio/bench/run/fuse2.sh` stages g1-g7, records in `bench/run/rec/g2run`; the unit back
in HD after it). Analysis: `bench/order.py`, `bench/order2.py` (stamps against the counter source), `replay/replay.c`
(the engine's parser on the records). [measured] unless marked.
- g1: op 10 with a bad option refused (-22), the defaults taken; clock words unchanged.
- g2 (taps, chained, hclk 300 + 20 MS/s + w20a, 120 s): 9.968 M pairs/s (fad0062e: 9.836), 40.26 MB/s, 0 error,
  seq or unit gaps; every unit but the first chained in; the clock at stock after the stop.
- Between units, chained, per channel: 150-200 cycles (mostly 152-160 and 192-200), against ~1345 for a CPU arm.
- g4 (counter source, not chained, every unit armed by the CPU): o = 0 / 1 / 2 in 633 / 474 / 3 of 1110 units; one
  o over the whole unit in 1106. Start stamps B - A = 5 ticks whatever o (useless for o: channel 1's stamp -> data
  delay is 21 ticks for o = 0 and 28 for o = 1, and only the data show it). End stamps B - A: 6 (o = 0) vs 12
  (o = 1), with outliers.
- g3 / g5 (counter source, chained): o does NOT stay bounded. With n0 = n1 (defaults, priority 0 or 1) it does a
  random walk from unit to unit (82 % of steps 0, the rest +-1 .. 5): after 1225 units |o| reached 42-74, by the
  default over 20 s up to 503. With n0 != n1 it drifts by n1 - n0 a unit (n1 2: +1, n1 3: +2, n0 2: -1) up to
  ~880. The g5 runs "o = -1 in every unit" (n0 2, priority 1) were an artefact of the first order.py (its o stopped
  at -1): channel 1 runs AHEAD by a growing amount, not a fixed order. No setting keeps o constant while chained.
- o is constant inside a chained unit while |o| <= 8 (all such units but one: >= 99 % of their pairs at one o); with
  larger |o| it shifts inside the unit (the other channel's unit border falls inside it), e.g. default g3: one o
  in only 191 of 1110 units.
- g6 (policy 1, chained, taps): 798 dual / 423 A+tail / 4 B+tail, no single unit read a native sample twice,
  9.97 M pairs/s.
- g7 (dead man while chained): error frame 85, the clock back at stock.

## The order estimate (engine/aa_fusion.c: order, order_conf)

order = floor(dE / 10), dE = end stamp B - end stamp A (header 60 - 16, e90 ticks). Against the counter-source truth
(the unit's majority o), through the engine's own parser:
- CPU-armed units (g4): right in 1081 of 1110 (97.4 %); flagged sure (order_conf 2: dE mod 10 in 1 .. 8) 1095, right
  1073 (98.0 %); the other 15 (dE mod 10 = 9 / 0) right 8.
- Chained units with |o| <= 8 (order_conf 1): right 89.6 % (g3), 92.8 % (priority 0), 88.5 % (priority 1).
- Chained units with |o| > 8: order_conf 0 (the order moves inside the unit).
- The start stamps tell nothing at a CPU arm; for chained units they are the unit before's end stamps (o moves at
  the border: start rule 84-92 %).
- Fitted alternatives (round((dE - 6) / 9.5): 97.7 % on g4) are no better and fail for large o.

For a decoder that needs the pairing, the measured choice is no chaining (op 10 a 1, AA_FUSION_OPT=1): o in
{0, 1} (99.7 %), constant in 99.6 % of units, known from the end stamps in 98 % of them, for a ~1.6 % time gap.
A chain length of 3-4 (op 10 a [15:8]) would keep |o| <= 8 in > 99.9 % of units [inferred from the measured steps]
with ~0.6 % gap, but its chained units are only ~90 % right. Not yet run: chain lengths, policies with the counter
source, the end-stamp rule for probe-tail units (order_conf 0 for them).

## The rate word 0x20c = 0x30000000 is not used (bench 2026-12-16, VTX on)

[measured, coordinator's session]
- **Not a native-rate change.** With a real signal, the pair data at 0x30000000 show a ~22.7 MS/s timebase with
  irregular ~2-sample skips (inner step 0.88), although the header's rate word reads 0x30000000.
- **Not an engine or latch effect.** The same happens in the lab's own order: the ordinary periodic sweep step, the
  rate POKE with its held restart, aaprec -W. The word thins the 22.4 MS/s-grid stream instead of resampling it.
- **Not visible in the earlier tests.** F3, F6 and g2 ran with the noise floor or the counter source. The earlier
  "every native sample read once" (lab mr2) rests on the x7 duplicate test, which cannot tell resampling from thinning.
- **The default rate word (0x276db6dc) gives a clean, deterministic beat** against the reads: one skip every
  8.18 reads.
- **Decision:** the pair stream moves to the radio's own rate word and taps. No radio change is needed: the image
  never writes 0x20c or the taps.
- **Open:** the engine (`engine/aa_fusion.c`) still writes 0x30000000 and w20a by default. AA_FUSION_RATE=0
  AA_FUSION_TAPS=0 turns both off.

## Image 8bc01654... (quiet units): to run (2026-12-16)

Why [measured, the coordinator's VTX-on record `fusiondec/pic/p6/rec_fusedual_r0.bin`, image 271f0342 not chained,
3000 units]: 85132 cycles unit to unit (9.47 M pairs/s), 4228 of them between a unit's end stamp and the next start
stamp; the reads on the 20-cycle grid for the first ~875-1000 pairs of every unit, then late with jumps (slips.py:
11 / 29 / 46 cycles behind at the end); start stamp A against t0 -9 .. +2 cycles (p1 .. p99, `usb/quiet.py`). The
header's pack time (66) is ~28800 cycles (~720 pairs) and the frame was queued after it [source: fuse.inc]: the
grid holds while the CPU packs from RAM and breaks where the USB core's fetch of the frame and the loop's register
polling begin [inferred from the timing].

What changed [source]: with op 10 a = 1 the units are quiet (fuse.inc, "QUIET UNITS"; README). In a unit the CPU
packs the unit before and writes it back (RAM, caches), then reads mcycle only (disassembly reviewed: the spin loop
is `csrr mcycle / sub / bgtz`; the enable is `fence rw,rw / csrr mcycle / sw` to ChEnReg), then polls the stamp words
in RAM; everything else is in the gap. Header 52 = the quiet word (bits in fuse.inc). Simulated [make fusiontest]:
no register access, USB queue work or USB fetch inside any unit's reads; 0x41: no cache work either.

Recipe (`bandwidth/fusionradio/bench/run/fuse3.sh`, stages as fuse2.sh; image 8bc01654 in /tmp/aafuse/img, req/ the
bench/req files incl. the new opt_quiet / opt_strict / opt_gapwb / opt_legacy / opt_counter_quiet / opt_quiet_bad):
VTX on, `sh fuse3.sh start`, `q0` (op 10 refusals, 10 s), `q1` (quiet, 5 s), `q2` (the old timing in the same session),
`q5` (counter source, quiet), `restore`. About 2 minutes. Then on the PC:
- `python usb/quiet.py r_q1.bin r_q2.bin r_q5.bin`: quiet units = all, flag 16 / 32 ~0, flag 8 = host packets (the
  dead-man renewals: expect a few a second); the unit-to-unit time and M pairs/s (the cost of the gap against q2);
  the gap; start stamp - t0 spread; q5: the first data read - t0 spread (4 values wide = exact to e90's 4 cycles) and
  o per unit.
- `python fusiondec/real/slips.py r_q1.bin 60` and `natrate.py r_q1.bin`: reads before the grid moves = all 4020,
  drift at the end ~0 (q2: as p6). If q1 is still late: `q3` (0x41, no CPU RAM work in a unit), then `q4` (0x81).

### Bench q1run of 8bc01654 (the coordinator, VTX on, TUNE code=4 lo=5737000 gain=30 wait=200) [measured]

- q1 quiet: 8.815 M pairs/s (t0 step median 91484 cycles; gap 9936-12176), P 40.055; q2 the old timing 9.479 M, P
  40.141. slips.py: most units 0 drift to the end, some a one-native jump partway.
- quiet.py: flag 16 (the USB IN DMA address moved inside the unit) in 4901 of 4903 units (q5 4900); the USB wait
  1088 cycles (p1-p50), 2176 (p90-p99): it ended by the 1000-cycle stillness rule, so the core was fetching
  packet by packet as the host took them, not in one train at the transfer's start [inferred]. Host packets 0.
- Start stamp A - t0: -2.2 .. +1.4 cycles (p1 .. p90; p99 11). q5 first data read - t0: -5.7 .. -0.4 (p1 .. p90, one
  e90 tick wide: t0 + a constant is the start for ~98 % of units; p99 130); first data read - start stamp A 19 ticks
  (20 at p90). o (counter source) 0 / 1 / 2-4: 2924 / 1943 / 36: still random at a two-channel enable.
- q0 exit 4: aalab4 stops at the first refused request (0x60 first: the later options were not sent there).

### Image 46d1a267... (the USB wait to the frame's end; channel 1's enable delay): to run

The wait before the enable now ends only when the IN endpoint is idle after the queue was served, or the frame in
flight has been fetched to its end; any other transfer is waited for until complete; at most 120000 cycles (flag
32). Header 68 (quiet units) gives the USB IN DMA address as the offset in its frame at the enable and at the end
(0xffff: not a stream frame); the quiet word's wait field is now in units of 512 cycles. 0x4000 gives 8bc01654's
wait back. op 10 [13:8] enables channel 1 that many x 4 cycles after channel 0. If the core fetches only as the
host takes packets, the wait lasts most of a frame's transfer and the pairs/s drop (simulated with a paced USB: up to
~71000 cycles a gap) [inferred]: q1 measures it, q6 shows with 8bc01654's wait where the fetch stood.
Stages (fuse3.sh): start, q0 (op 10 taken / 0x8001 refused, exit 4 expected), q1 (quiet, 5 s), q6 (0x4001, 5 s), q7
(counter source, channel 1 4 / 8 / 12 / 20 / 40 / 80 cycles later, 2 s each), restore. Then `usb/quiet.py r_q1.bin
r_q6.bin r_q7_d*.bin` (flags 16 / 32, wait, header 68, M pairs/s; q7: o per delay) and `slips.py r_q1.bin 60`.

### Bench q2run of 46d1a267 (the coordinator) [measured]

q1 (the new wait): flag 16 = 0, IN DMA offset 8164 at every enable, slips.py 0 drift in every unit shown, but
6.45 M pairs/s (t0 steps 125020 median; gap ~43900 cycles, of which the USB wait ~33800 = 84 us). q6 (0x4001, the
old wait): 8.755 M, the fetch at 3584-4608 of 8164 at the enable, moved in 4901 of 4903 units. q7 (counter source):
channel 1 4 cycles later: o = 0 in 4902 of 4903 units; 8 cycles: 4901 of 4903; 40: o = 2 (4821); 80: o = 3 / 4.
Reading [inferred]: the core keeps only ~4 KiB of a transfer fetched ahead (the IN FIFO it really fills; tb1 asked for
0x840 words) and fetches the rest as the host takes packets (~48 MB/s: 4 KiB in 84 us). A frame of 8161 bytes can be
fetched whole only after the host has taken ~4 KiB of it. The fixed part of the gap is ~9900 cycles.

### Image 525537a6... (split frames, planned window, channel 1 +4 cycles, main's loop period): to run

Choices [inferred, to measure]: (1) split frames, U 2016: the second half's fetch in one planned window per unit,
the gap back to ~10000 cycles: ~8.8 M pairs/s, ~8.9 % of the time in gaps of ~25 us; (2) the same with main's loop
once in 4 units: ~4000 cycles less in 3 of 4 gaps (the bench measures main's loop: header 72 [31:24]); (3) U 992, no
window, every USB fetch in the gap: ~7.8 M pairs/s, gaps of ~25 us every ~100 us. (12-bit packing: lossy, still a
window or a long wait above 4 KiB; host-side drain: the wait is the host's 48 MB/s, already near the bus's.)
Stages (fuse3.sh): start, s0 (op 10 accepted / b 0x1100 refused, exit 4 expected), s1 (split, 5 s), s2 (split, main's
loop every 4, 5 s), s3 (U 992, 5 s), s4 (counter source, the default delay, 2 s), restore. Then `usb/quiet.py r_s*.bin`
(M pairs/s, gap, window time and reads, main's loop time, flag 32 / 8; s4: o and first read - t0) and
`fusiondec/real/slips.py r_s1.bin 60` / `r_s3.bin`: jumps, if any, only near the window's pair (header 72 / 40).

### Bench s1run of 525537a6 (the coordinator) [measured]

s1 split 8.872 M pairs/s (quiet.py: t0 step median 90460, gap 9344 median of which main's loop ~4600 cycles; window
at pair ~845, 1 read, in every unit); s2 (main's loop every 4) 8.964 M; s3 U 992 7.936 M (gap 9856, main's loop
~4350, no window, flag 16 0); 0 seq gaps / error frames. slips.py: s1 one step at the window (30-195 cycles), flat
otherwise. s3's steady "drift" was the tool: slips.py reads 2016 pairs a record, so on U 992 records half of each
"unit" is the next unit after a gap; a copy that takes k from the header (`fusionradio/usb/slipsk.py`) gives 0 drift
in 59 of 59 U-992 units (one unit 5 bins) [measured]. s4 (counter source, channel 1 +4 cycles): o = 1 in 4885 of
4903 (q2run's d1: o = 0 in 4902): fixed within an image, not across builds (the store-to-store time moves with the
code) [inferred]: take o from the stamps (engine order estimate) or the counter-source bench of the image in use.

### Why only ~4 KiB fetched ahead (offline) [inferred unless marked]

- Stock dump (chipdump/radio usb_hi, the stock FIFO1 0x300 words) [measured]: during a transfer DTXFSTS1 = 0 with
  13 packets still to send: the core fills the IN FIFO completely; the FIFO size is the fetch-ahead there.
- GHWCFG2 0x238e6850: internal DMA, dynamic FIFO sizing; GHWCFG4 0xebf0aa20: dedicated TX FIFOs, descriptor DMA
  supported; GSNPSID 0x4f54400a (core 4.00a); DTHRCTL 0x0c100020 (thresholding off); GAHBCFG 0x2e (INCR16, DMA)
  [measured]. Nothing among these limits the fetch to 4 KiB.
- tb1 programs FIFO1 = 0x840 words from 0x240 (RX 0x200, EP0 0x40, FIFO2-10 0x10, EP info at 0xb10 of 0xba8). The
  measured lead (~4 KiB = 1024 words = 8 packets of 512) then points at (a) FIFO1's synthesised maximum depth being
  1024 words (a deeper request not taking effect), or (b) a limit of 8 packets in an IN FIFO. Header 68 [31:16]
  (DTXFSTS1 at each enable) tells them apart: with split frames (piece 1 just fetched) (a) gives a few hundred words
  at most, (b) ~0x440 more; with 0xc001 (whole frames, the stall rule) (a) gives ~0 where the fetch stalls, (b) a lot.
- Neither (a) nor (b) has a register fix: no other FIFO is known to be deeper, and MPS is 512 at high speed. If
  DTXFSTS1 shows a deeper FIFO than 4 KiB that is not used, that changes. Without a fix, a unit whose frame is
  <= 4096 bytes (U 992) never needs a fetch in a unit; main's loop once in 4-8 units buys back most of the gap.

Stages (fuse3.sh, image f3fa98c0): start, p0 (PEEKs, no stream), s1b (split: DTXFSTS1 at the enables), s7 (0xc001),
s6 (U 992, main's loop every 4), s8 (U 992, every 8), [p1: PEEKs beside a running stream, only if aalab4 may run
beside aaprec], restore. `usb/quiet.py` prints the FIFO field; `usb/slipsk.py` for U 992 records.

### Chain B's level and the endless step (2026-12-16, coordinator's findings) [measured unless marked]

- Lab gain 68 clipped both chains (usb/amp.py: s1a / q1a / q6a |z| median ~136, 33-37 % of reads at a rail; A and B
  equal there because both sit at the rails). fuse3.sh now tunes with gain LG (default 48).
- Live record p7 rec_fusedual.bin (engine AGC, unclipped): |A| median 38-69 per unit, |B| 5-37, the B / A ratio moving
  from -21 to -6 dB over the record: not a fixed scale (a fixed tap shift would give one ratio) [measured]; a weaker
  or fading antenna B, or a scale plus fading [inferred]. Stage b1 decides: mode 61 plain and with the chain swap
  (BB+0x208 bit 2) at the same gain: if B's small level moves to e78 with the swap it is the antenna (or its chain),
  if it stays at e74 it is the tap.
- Either way the remedy that needs no new radio code is each chain's own gain: BB+0x014 byte 0 is the e74 chain's code,
  byte 1 the e78 chain's (KB REGISTERS, fwdeep); on the ordinary step every restart reloads both from the one hint,
  on the endless step the written bytes stay. The engine now runs mode 61 on the endless step (es_want) and counts
  each antenna's level from the AAP1 frames (aa_fusion_amp -> pa_sum), so AA_PG=1 (floor) / 2 (equal) give antenna B
  its own counts in mode 61 as in mode 59 [source; untested on the unit].
- Stages e0 / e1: mode 61 on the ordinary step (control) and on the endless step entered by hand (0x980 = 1 un-held,
  30-50 ms, 0x980 = 0x6538 un-held; a held 0x980 write ends it). The image needs nothing for it: STREAM 61's start does
  no held restart (no hold_engines / 0x980 in fuse.inc) and POKE is served between units [source].

### Image f3c67b69: a shorter quiet gap (2026-12-16)

The coordinator's u0 [measured]: mode 35 44.60 MB/s at stock and at hclk 300 (host, driver and URBs not the limit);
mode 61 old timing 0x21 38.30 MB/s (9.484 M pairs/s); quiet split 35.64 MB/s (8.825 M). The gap (~9.3-9.6k cycles, of
which main's loop ~4.6-4.9k) is the lever. Changes (quiet units only; chained units and the default dmadiv image as
before):
- the next unit's slot (its LLIs and stamp area, written back and rule-checked) prepared in the unit before, after the
  window (RAM only, as the pack already is); the gap checks slot and kind (a policy change re-prepares). Not with
  0x40 / 0x80 (no cache work in units) or policy 1 (the kind is decided at the unit's end);
- the rate word (BB+0x20c, a BB read of ~400 cycles) read only after main's loop ran (a host POKE comes only there)
  and at the first unit;
- main's loop once in 4 units by default (op 10 b [15:8] 0 = 4; 1 = every unit as before);
- the DTXFSTS1 read dropped; header 68 = the gap by phase (52 bit 7; usb/quiet.py prints it);
- op 10 b bit 16 = the old gap (main's loop every unit with b 0x10100), for the A / B on one image.
Simulator (USB register read 60, BB read 384, DMAC read 200, main's loop 3000 cycles, paced USB 8161 B in 68000
cycles) [simulated]: old gap 4606 cycles (main's loop 2816, slot / LLIs / rate word 384, USB wait 0), new 3813
(main's loop 704, slot 96, USB wait 1920): the time saved turns into USB wait once the host is the limit.
Expected on the unit [predicted]: the host drains ~38 MB/s while active (old timing 38.3; piece 1 sent ~108 us
after it starts), so a frame takes ~86k cycles of USB; P = 80.8k + gap; the gap can fall to ~5k before USB waits
take over: about 9.2-9.35 M pairs/s (37.3-37.9 MB/s) against 8.83, with the USB-wait phase growing. Stages g0 (old gap)
g1 (new default) g2 (new gap, main's loop every unit) g3 (new, U 992); usb/quiet.py and slips.py on g1.

### Image fb31be88: policy 4 'sel', the gain-corrected comparison, the dual probe tail (2026-12-16)

Starting point (the coordinator's p12 / p13 [measured]): fast single-antenna units are the primary mode (dual 31.1 dB,
B-only kind units 41.8, mode 59 41.3); with AA_PG=2 the chains are regulated apart (gains A 34 / B 39), so raw
levels no longer compare the antennas.

THE PROBE TAIL BEFORE (f3c67b69) [source]: kinds 3 / 4 read, after the U data pairs, 16 more 32-bit items on BOTH
channels, all of the OTHER antenna (T0 / T1, before the end stamps; 32 reads, ~1.6 us, no reads of the unit's own
antenna then); the level (mean I^2 + Q^2) used channel 1's 16 only, the unit's own antenna its last 16 reads of
channel 0; policy 1 compared the raw levels (hy 3 dB).
IS IT GOOD ENOUGH AT C/N ~10 dB? (offline, sel/probevar*.py on dual-unit records; truth = the NEXT unit's whole-unit
dB(B/A)) [measured]: rec_w_dual (p13 weak, M2M4 C/N A 5.6 / B 7.4 dB): the old geometry (32 reads of B against 64 of A
just before them) sd 1.15 dB, 9.8 % of units off by more than 1.5 dB; longer contiguous probes hardly help (B 64 /
128 / 256 reads: 0.93 / 0.81 / 0.74 dB); A over its whole unit 1.06 dB. Both antennas over the SAME 32 pairs:
0.71 dB, 2.7 %; with a running mean over units (1/2 a step) 0.43 dB, 0.2 %. p10 PG2 (B 6 dB down): old 2.96 dB,
same-instant 0.40 (0.23 with the mean); strong records: 0.37 -> 0.14. Reads spread over the unit (s32 / s64) are as
good (0.68 / 0.50 weak), which is what a selection inside a unit could give (below). Why: the envelope moves with the
video inside a unit (the FM through non-flat responses), the same way for both antennas at the same instant.

CHANGES [source]:
- the probe tail is a DUAL block of FU_TAIL = 32 pairs: T0 (channel 0) reads the unit's own antenna, T1 the other
  (32-bit items; the bus pattern of dual units). Cost per unit: 32 pair times (3.2 us at 9.85 M pairs/s) instead of
  16 (1.6 us); the unit's own antenna is read at half rate there instead of not at all (32 own-antenna reads missing
  per unit as before; the unit 16 pair times longer: -0.8 % pairs/s) [inferred]. The tail is not in the payload.
- the comparison (policies 1 / 4): per unit qA - qB from both antennas over the same 32 pairs (kind 0: its last 32
  pairs), q = 10 log10(level) - gain + S/N loss (fu_gq16, KB REGISTERS.md 1.3: attenuation 1.00 dB a count; LNA mid
  -15.5, low -39.8; S/N at the same input mid -3, low -22.5, state 1 -1.8 dB), dB x 16 by an integer log2 (within
  0.1 dB [measured in the simulator]); d = running mean (1 / 2^avg of each new value, avg default 1).
- the gain codes: BB+0x014 read at a STREAM 61 start (the DMA idle) and the read-back of every host POKE that writes it
  (ar_aa_poke -> ar_fu_poked: the engine's gain writes, exact and immediate; no BB read while streaming).
- policy 4 SEL (op 9 a 4, b hys 0.1 dB (default 15), c [15:0] dwell units, c [18:16] avg code): always kind 3 / 4;
  the other antenna only when better by more than hys and no antenna change in the last dwell units (at most the slots
  - 2); A while d is unknown. Policy 1 keeps hy (percent -> dB) and the floor on the raw level, now on d.
- header 76 [3] = the kind was chosen from the unit just before; [6:4] the policy (3 bits: 4 = sel). op 12: the
  gain codes as seen, their source, d, the last levels, POKEs seen.
- policies 1 / 4 with quiet units: the next unit's slot prepared in the unit for every kind they may give (0 / 3 / 4),
  so the gap does not grow.
THE TIMELINE [source]: a unit's d is known when it is done (quiet: in the gap after its end stamps; chained: in main's
loop). Quiet units (and every CPU arm): the next unit's kind is chosen after that -> unit n's levels apply to n + 1
(bit 3 set); the lag from the tail to the next unit's first read is the gap (~10 us; the tail itself is the last
3.2 us of unit n). Chained units: n + 1 is linked while n runs, at least FU_MARG items before n's end and so before
n's tail -> n - 1's levels apply to n + 1 ("n + 2", bit 3 clear; lag ~1 unit, 205 us). The engine therefore runs auto
and sel with quiet units unless AA_FUSION_OPT says otherwise (AA_FUSION_POLICY=auto / sel without AA_FUSION_OPT -> op
10 a 1). Chained n + 1 needs the probe before the link point: the study below.
ENGINE: AA_FUSION_POLICY=sel (4); AA_FUSION_SEL_HYS (0.1 dB), AA_FUSION_SEL_DWELL (units), AA_FUSION_AVG (0 .. 3);
the parser reads bit 3 and the 3-bit policy; aa_fusion_amp gives the other antenna of a tail unit its level from the
header (|I| + |Q| ~ 1.2 sqrt(level), 16 samples' weight) so AA_PG keeps regulating the antenna not on the channels;
the 5 s log adds antenna switches and units chosen from the unit before.
CHECKS [measured]: simulator PASS (sel chained and quiet, hysteresis against the gain codes, dwell, op 12, the rule
checker on every frame with the levels in dB, bit 3 against chaining, the tail's levels against the payload's);
mutations 54 of 54 (12 new); make test / apptest / fasttest; dmadiv control 62af3c59; fb31be88 twice; CLKSCAN OK;
hdrcheck; patchcheck.

### Study: selection inside a unit (no build) [inferred unless marked]

Idea: a unit as several LLI blocks; the CPU patches the next blocks' SAR in RAM while the unit runs (decided from the
reads already in RAM, timed by mcycle, no register reads), with sparse single-read probes of the other antenna.
- What a block boundary costs: within a chain the DMAC fetches the next LLI between blocks: the KB's LLI boundary
  ~96 cycles a block change, auto-reload 52-56 [measured, earlier lab]; mode 61's chained units show 184-217 cycles
  between units a channel in the simulator with fetches of 50-70 [simulated], and on the unit the units' reads stay
  on the 20-cycle grid within a unit [measured] while the gaps between blocks are not on it. Each channel fetches its
  own LLI, so after a boundary the two channels can come back in either order: the step is NOT fixed by design; it
  is fixed only if both channels hit their boundaries at the same item and the arbitration repeats (the unit start
  shows this: o = 0 in 4902 of 4903 units with quiet arms [measured q2run], but that is a CPU-armed start, not an LLI
  fetch). So a boundary should be treated as a hole of ~100-250 cycles (5-12 pair times) whose length the decoder must
  be told: an e90 stamp read (one 32-bit item) by each channel at each boundary costs one more read and gives it.
- A sparse probe: a 1-item block of the other antenna between two data blocks costs the same LLI fetches (~2 x 100
  cycles) for one read: a probe of 32 reads spread over a unit costs ~32 x 200 cycles = 6400 cycles (~8 % of an 82k
  cycle unit) [inferred] — expensive. Cheaper: 4 probe blocks of 8 dual pairs each (both channels, as the tail now):
  ~4 x (8 x 40 + 200) = 2100 cycles (~2.5 %), and the offline numbers say spread reads are what make the estimate
  good (s32 0.68 dB vs the tail's 0.71 at the same count, s64 0.50).
- Decision lag: the CPU sees a block's data once the DAR is past it (the DMA writes RAM; the CPU polls mcycle against
  the learnt grid, invalidates the lines, computes the level: ~200 reads x few cycles ~ 2-4 us), then patches the SAR
  of a block at least one block + the LLI prefetch ahead (the DMAC reads the LLI at the boundary, so a block not yet
  reached can be changed until its fetch) -> with blocks of 256 pairs (26 us) the lag is ~30-55 us, with 128 pairs
  ~15-30 us; the patch itself is a RAM write + cache clean (no register access, so quiet units allow it). Against
  today's 205 us (quiet n + 1) or ~410 us (chained n + 2).
- What the header needs: per block the source (2 bits: dual / A / B, a 16-block unit fits in 32 bits), the probe
  blocks' positions (or a fixed plan id), and per boundary the hole length (the stamps above; or 16 x 8-bit
  "cycles / 4" in 16 bytes); the payload stays U pairs with probe pairs either dropped (as the tail now) or kept with
  their source marked. The decoder must treat each boundary as a time gap and each source change as a phase /
  level step (both antennas differ in phase; a short dual block at each change would let it align them).
- Risk: the bench showed late reads at unit ends when main's loop ran (the reason for quiet units); every boundary is
  such a point; and a SAR patched while the DMAC is fetching that LLI is a race — patch only blocks >= 2 ahead.
