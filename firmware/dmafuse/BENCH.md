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
