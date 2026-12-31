# The analog radio image

`analogascention.img` is the firmware the AR8030 radio runs while the box is in analog mode. It is
[Open8030](https://github.com/gehee/Open8030) (open radio firmware for the AR8030, built on Zephyr) at commit
`61f4dc7093f61049491fa8732141c7b1a8f32ad5`, plus one patch, `open8030-analog.patch`. The patch changes four files
(`include/ar_usb_device.h`, `src/main.c`, `src/rf_device.c`, `src/usb_device.c`): the radio reads its receiver's
sample tap in a loop and streams the samples over USB, with the pauses of the capture loop placed in the video's
horizontal blanking; tuning and gain are register writes from the host. `docs/ARCHITECTURE.md` has the details.

The image is only ever loaded into the radio's RAM: the box's radio driver uploads it at each radio start-up
(fpvOS: `bb_only.sh` with `BB_FW=analogascention.img`). Nothing is written to the radio's or the box's flash, and
the next radio start-up (leaving analog mode, or a reboot) loads the normal firmware again.

The image is not kept in git. Build it (below), or take it from a release and check it.

## Check an image

The image built from this patch has this SHA-256 (2026-12-03, diversity: built by `build.sh` in two fresh workdirs,
byte-identical):

    33b712bcfa24776fe8aa79ed62e0fceb2a9e0387e3cdf0613ecfd18b0f13fc64  analogascention.img

What changed against the image before, `85d221dc...` (sessions/2026-12-03/diversity has the measurements):

- The lattice of chain B's and the per-line loops (`AA_LAT_B`): the host's lattice (697 cycles) is chain A's stream
  line; these loops take 730 a line (727 + 733 for their two lines a turn, 48 cycles a read). On the 697 lattice their
  pauses started ~1.5 us late and ended a lattice step later, over the colour burst: no colour, or colour coming and
  going, in hold B, PER LINE and FRAME's B frames (box run D1: hole 3.75 .. 7.25 us after the line start, the burst
  window never learnt). A host lattice below 715 now gets 33 cycles added in those loops (box run D2, the host sending
  730: hole 2.6 .. 6.25 us, burst window learnt, per-field chroma sd 4.3 -> 0.11 in PER LINE, colour back in hold B).
- PER LINE decision: the levels follow over about two pauses (IIR 1/2 instead of 1/4) and chain B's level counts 3/2 x
  (3.5 dB): chain B's noise floor is 2.4 - 5 dB below chain A's at the same gain (recordings of both days, each
  chain's level against its own C/N), so on levels alone B was taken only when its C/N was ~6 dB better.
- Layout: every function and all data keep the addresses and sizes of `85d221dc...`; 5000 bytes differ, all inside
  `aa_capture_sync_b`, `_bl` and `aa_capture_sync_pl` (padding adjusted), and their read loops are instruction for
  instruction those of `85d221dc...` (registers renamed at most). The chain A functions are byte-identical.

Before: `85d221dc...` (2026-12-02, chain-B fix). What changed against the image before it, `e75291cc...`
(research/diversity/REPORT.txt has the finding):

- Receive chain B is read as BB+0xe74's high half, with a 32-bit load, everywhere: hold B, the B frames of FRAME and
  LAST-LINE diversity, PER LINE, the probes (FRAME / LAST-LINE, mode 25) and the four-line loop of the modes without line
  sync. Every image before read "chain B" as a 16-bit read of BB+0xe76, which returns chain A: diversity and hold B were
  chain A.
- B's read is load, shift, store where A's is load, store. Whatever that costs on the bus, the host takes each frame's read
  period from the stamps (696/698 a stream line: 46 cycles a read; 726/728: 48). PER LINE reads both chains the same way
  (load, shift by a register, store), so a frame's reads all take the same time.
- PER LINE: the chain is decided in each line pause from levels averaged over about four pauses (|I| + |Q|: the current
  chain's last two samples, two reads of the other one), 1.25 x hysteresis; the decision is made after the pause's end
  is fixed by the lattice (inside the wait when 300 cycles are left, else right after it), and the two reads come after
  the wait. The image before decided before the wait: its pauses were one lattice step (697 cycles) longer, 4.2 instead
  of 2.6 us, and covered the colour burst: no colour on the box. Header byte 40: the chain after each pause the host can
  see, the first one too (bit k: the (k+1)-th pause); bytes 36..39: the two chains' levels.
- Layout: every function and all data keep the addresses and sizes of `e75291cc...`. Changed are `aa_capture_sync_a`,
  `_al` (the probe's B read only: their read loops are at the same offsets, instruction for instruction, the registers
  renamed), `_b`, `_bl`, `aa_capture_sync_pl`, `aa_capture_lines_b` and `main` (mode 25's probe); each is padded to its
  old size, as assembled and as relaxed by the linker (jumped-over padding with the relocations the old code had), so that
  the linker lays everything else out as before: 13904 bytes differ, all inside those seven functions.

Before: `e75291cc...` (byte 40 chains, the per-line loop with the FRAME timing; chain B was chain A, PER LINE without
colour), `92513f2a...` (code and data moved: dashes in every mode), `cbc47579...` (0.1.0-beta4-test1: per-line loop 10-12
cycles a line slow), `bec5f9a9...` (0.1.0-beta3, antenna hold), `04095dd7...` (the first picture).

It is also in `analogascention.img.sha256`, so in this directory:

```sh
sha256sum -c analogascention.img.sha256        # prints "analogascention.img: OK"
```

On the box (BusyBox has `sha256sum` too): `sha256sum /lib/firmware/analogascention.img`.

## Build it

```sh
firmware/build.sh [WORKDIR]        # default WORKDIR: build/open8030 in this repository
```

It clones Open8030 into WORKDIR (or reuses the clone there), checks out the pinned commit, applies the patch, and
builds with Open8030's own `./open8030 image --profile profiles/ascent-vrx-pro.c --cflags=-DAR_FORCE_USB`. The
result is copied to `firmware/analogascention.img` and its SHA-256 compared with `analogascention.img.sha256`
(exit status 2 if it differs).

### What the machine needs

| Needs | Why | Debian / Ubuntu package |
|---|---|---|
| Linux on x86_64 (WSL 2 works) | Open8030 pins a RISC-V compiler that is published for Linux x86_64 only | |
| git | the Open8030 clone, the Zephyr source | `git` |
| Python 3.12 or newer, with `venv` | Open8030's build tool, and a virtual environment for Zephyr's Python requirements | `python3`, `python3-venv` |
| CMake 3.20 or newer | Zephyr | `cmake` |
| The device tree compiler | Zephyr | `device-tree-compiler` |
| Network access on the first run, about 500 MB | Open8030's toolchain preparation, see below | |
| About 3 GB of disk in WORKDIR | the toolchain and Zephyr | |

`build.sh` checks each of these first and names what is missing. Nothing has to be installed system-wide besides
the packages above, and no root is needed.

### What the first run fetches

A fresh Open8030 clone has no toolchain. `build.sh` runs Open8030's own pinned preparation (`prepare()` in its
`tools/build.py`, the same as `./open8030 build --prepare` without the build), which puts everything into
`WORKDIR/.local` and checks every archive against the SHA-256 in Open8030's `toolchain.json`:

- Zephyr SDK 1.0.1, minimal (71 MB download) and its host tools;
- the `riscv64-zephyr-elf` compiler of that SDK (152 MB download);
- a Python virtual environment with Open8030's `requirements-build.txt` (west, ninja, pyelftools, PyYAML, ...);
- Zephyr v4.3.0 (commit `3568e1b6d5cd`), a shallow clone, and a `west` workspace around it.

Later runs reuse all of it. Variables:

| Variable | Effect |
|---|---|
| `AA_NO_DOWNLOAD=1` | never download: stop with a message if `WORKDIR/.local` is not prepared |
| `AA_ZEPHYR=<dir> AA_TOOLCHAIN=<dir> AA_PYTHON=<python>` | use a Zephyr tree, a `riscv64-zephyr-elf` directory and a Python with Open8030's requirements that are already on the machine (for example another Open8030 checkout's `.local/zephyr`, `.local/tools/zephyr-sdk-1.0.1/riscv64-zephyr-elf`, `.local/zephyr-venv/bin/python`, or a distribution build's own) |
| `OPEN8030_URL=<url>` | a mirror or fork of Open8030; it must contain the pinned commit |
| `AA_PROFILE=profiles/<board>.c` | another Open8030 board profile (another board; the SHA-256 then differs) |

### Reproducibility

The image is byte-for-byte reproducible. Checked on 2026-11-26 on Ubuntu 24.04 (WSL 2):

| Patch | Build | Result |
|---|---|---|
| current (2026-12-03, diversity: B / per-line lattice, per-line decision; layout of 85d221dc) | `build.sh` in two fresh workdirs, the same toolchain | `33b712bc...`, identical both times; against `85d221dc...` 5000 bytes differ, all inside `aa_capture_sync_b`, `_bl`, `_pl`, no symbol moved or resized |
| 2026-12-02, chain-B fix: B = BB+0xe74's high half; layout of e75291cc | `build.sh` in two fresh workdirs, the same toolchain | `85d221dc...`, identical both times; against `e75291cc...` 13904 bytes differ, all inside the seven changed functions, no symbol moved or resized |
| 2026-12-02, night (cbc47579 byte for byte but for the per-line function, which has the FRAME loop's timing) | `build.sh` in two fresh workdirs, the same toolchain | `e75291cc...`, identical both times; against `cbc47579...` 3318 bytes differ, all inside `aa_capture_sync_pl` (0x2069aa .. 0x20772f) |
| 2026-12-02, evening (per-line read loop fixed, chains in byte 42; code and data moved: dashes in every mode on the box) | the same | `92513f2a...` |
| 0.1.0-beta4-test1 (feature level 2, the diversity schemes) | `build.sh` in two fresh workdirs, toolchain through `AA_ZEPHYR` / `AA_TOOLCHAIN` / `AA_PYTHON` | `cbc47579...`, identical both times; the patch before it still gives `bec5f9a9...` with the same toolchain |
| 0.1.0-beta3 (with the antenna hold) | `build.sh` in a fresh clone in a new directory | `bec5f9a9...`, identical to the image built from the development tree |
| earlier (without the antenna hold) | fresh clone in a new directory, toolchain prepared from nothing (3 minutes in all) | `04095dd7...`, identical to the image the picture was tested with on the box |
| earlier | the same directory again | identical |
| earlier | another clone in another directory, with the first one's toolchain through `AA_ZEPHYR` / `AA_TOOLCHAIN` / `AA_PYTHON` | identical |

So neither the build directory nor the build time ends up in the image (Zephyr maps the source paths in its
macros, and Open8030's packer writes only lengths and checksums into the header). A different result means a
different input: the patch, the profile, or the toolchain.

A newer Open8030 needs the patch rebased; a system that builds Open8030 itself (fpvOS does, in its `open8030`
package) can apply `open8030-analog.patch` in that build instead of running this script.

## The DMA-stream variant (optional, for development)

`open8030-analog-dmastream.patch` replaces `open8030-analog.patch`. It is the same patch plus a sample stream read
by the chip's DMA controller instead of the CPU loop. Its image:

    121c035be4b29a95ae727ea091024d87c25e29511ad5f43014fc500daf1ea989  analogascention.img   (DMA-stream variant)

This is also in `analogascention-dmastream.img.sha256`. The default image, its patch and its checksum above are
unchanged; the receiver uses the default.

### What it does

- **The stream.** STREAM (0x0c5a0045) gains three modes:
  - 29: DMA stream of one chain's tap. BB+0xe78 is chain A; BB+0xe74 (its high half) is chain B.
  - 31: the same, marked for the narrow filter codes 0-3, where the host drops the tap's repeats.
  - 35: a USB test, frames without samples.
- **How it reads.** One DW_ahb_dmac channel reads the tap every 24.77 radio cycles (16.15 MS/s), without end, into a
  ring of 10 blocks of 1024 words in `aa_buf`. The blocks are chained by a circular linked list.
- **Sending.** The main loop packs the ring into "AAD1" frames of 4032 16-bit I/Q samples and sends them zero-copy.
  - The capture never pauses: no line pause, no request pause.
  - Lost samples are counted and shown in the frame's sample index.
- **Chain switch.** The same mode with the other tap switches the chain at a block boundary, without a stop.
- **CPU modes.** All CPU modes (AAS3) are as in the default image, so the receiver runs on it unchanged.
- **Removed requests.** CAPTURE 0x43, 0x44 and 0x49 are not in this image; their code space holds the DMA code. 0x42
  is refused while a DMA mode runs.
- **The frame format and the host's side** are in `sessions/2026-12-04/dmastream/ENGINE_INTERFACE.md`.

### Safety

- **Checked in the code before the channel is enabled, and again at every frame:**
  - the DMA reads only BB+0xe78 or BB+0xe74, at a fixed address;
  - it writes only its ring inside `aa_buf`, within [0x204000, 0x2b0000);
  - its list items lie in `aa_cmd` and link only to each other.
- **Anything else** (an error, a stall, a stop, a mode change) switches the channel and the controller off.
- **Register accesses.** Only the DW_ahb_dmac registers named in the patch are accessed, at constant offsets.
- **Receive only.** Nothing is transmitted.

### Layout

- Every function and data object keeps the address and size it has in `33b712bc...`.
- The DMA code takes the places of the unused `ar_aa_capture2`/`3` and `ar_aa_capture4`, padded to their sizes as
  assembled and as linked. `receive` and `main` are padded back to theirs.
- Bytes differ only inside those functions and in two read-only tables (`receive`'s jump table, the 28-byte constant
  table).

### Measured on the box

No signal; `sessions/2026-12-04/dmastream/NOTES.md`.

| Measurement | Result |
|---|---|
| Sample rate, chains A and B | 16.15 MS/s, 32.49 MB/s over USB |
| USB ceiling (mode 35) | 44.6 MB/s |
| Radio CPU in the stream service | 82 % chain A, 91 % chain B |
| 21 minutes of chain A | 20.35 G samples: 0 gaps, 0 lost, 0 driver drops, DMA off after the stop |
| Line pauses (index gaps) | none in any DMA run; only at requested chain switches (~0.8k samples) |
| CPU modes (default) | same rate and pause share as `33b712bc` |

### Build it

```sh
mkdir -p /tmp/dms && cp build.sh /tmp/dms/
cp open8030-analog-dmastream.patch /tmp/dms/open8030-analog.patch
cp analogascention-dmastream.img.sha256 /tmp/dms/analogascention.img.sha256
bash /tmp/dms/build.sh            # -> /tmp/dms/analogascention.img, checked against the variant's sha256
```

The build is reproducible: `build.sh` in a fresh workdir gave the same bytes.

## The 16 MHz DMA-stream variant (SIGNAL > Sample path DMA)

`open8030-analog-dmawide.patch` replaces `open8030-analog.patch` (it is the DMA-stream patch above plus the
zero-copy stream). Its image, installed as `analogascention-dmawide.img` and loaded by `analogascention-ctl` when
the receiver's Sample path is DMA:

    3a295a1cd0c14167bad760f1279629dd481102812702d8392435ac5548f84e2b  analogascention.img   (16 MHz DMA-stream variant)

This is also in `analogascention-dmawide.img.sha256`. It was the development image "zi" (2026-12-04,
`sessions/2026-12-04/dma16/radio`, FINDINGS section 5); rebuilt from this patch with `build.sh` in a fresh workdir
on 2026-12-05: the same bytes.

- **STREAM mode 43 (the receiver's default on the DMA path).** The DMA reads chain A's tap BB+0xe78 as 16-bit
  items and writes them straight into the USB frame slots (no CPU copy): 16.42 MS/s, frames 'AAD1' of 4032 reads
  with the level-3 header (78 bytes). The block change is guarded (96 cycles), and each block carries four CPU
  probes of chain B (header bytes 72 / 74: chain B's and chain A's power). Radio service CPU ~17 %.
- **Modes 41 / 37 / 39**: the same without the probes / without the guard / marked for the narrow codes (tests).
- **Modes 29 / 31**: the 32-bit ring of the DMA-stream variant above, any tap. The receiver reads antenna B
  (held) this way (tap BB+0xe74, the narrow filter), and falls back to mode 29 on the older image.
- **Chain B in the zero-copy stream is not possible**: its I/Q is the high half of a 32-bit tap, and a 16-bit
  read cannot reach it; whole B slots at 32 bits (lab modes 47 / 49) are more than the USB takes.
- **CPU modes (AAS3)** as in the default image. Safety and layout rules as for the DMA-stream variant.
- **Development requests still in it**: DLAB / CLKL (0x0c5a004c, the DMA lab: one bounded DMA program from the
  sample taps or the BB counter into `aa_buf`, rules checked before a register is touched, receive only; refused
  while a stream runs) and the counter-source tap BB+0xe90. The receiver never sends them. A patch without them is a
  radio-side follow-up (the image's bytes, and so its sha256, would change).

```sh
mkdir -p /tmp/dmw && cp build.sh /tmp/dmw/
cp open8030-analog-dmawide.patch /tmp/dmw/open8030-analog.patch
cp analogascention-dmawide.img.sha256 /tmp/dmw/analogascention.img.sha256
bash /tmp/dmw/build.sh            # -> /tmp/dmw/analogascention.img; install it as analogascention-dmawide.img
```

## The DMA-stream variant with antenna diversity (the default sample path)

The image the receiver runs by default from the release after 0.1.0-beta4 on (`main` since 2026-12-06): the release
workflow rebuilds it from this patch, checks the sha256 below and ships it, and the Buildroot package installs it.

`open8030-analog-dmadiv.patch` replaces `open8030-analog.patch` in the same way. Its image, installed as
`analogascention-dmadiv.img`; `analogascention-ctl` takes it before `analogascention-dmawide.img` when it is there,
and the receiver then asks for STREAM mode 59 (on an image without it the request is refused and the receiver runs
mode 43 as before):

    62af3c59ca690f50fa6e02c769949a304534c42177a8e2f2571014367c204e73  analogascention.img   (DMA-stream variant with antenna diversity)

This is also in `analogascention-dmadiv.img.sha256`. It is the development image "tb1" (2026-12-06), built from
this patch byte for byte as tested on the box: the image "r7" (sources `sessions/2026-12-06/divfinal/tools/p_r7.py`
on radiodiv's r6, gridw2's g9 and grid's g7; measurements in `sessions/2026-12-06/divfinal/NOTES.md`) plus the
USB and main-loop timing below (`sessions/2026-12-06/fwre3/NOTES.md`, `twoant/NOTES.md` G, `specks/NOTES.md`).
The 0.1.0-beta5 candidates before tb1 carried r7 (e34ce9a9...).

- **STREAM mode 59, the one-channel grid.** One DMA channel reads the 16-bit tap BB+0xe78 in bursts of 16 reads at
  exactly 24 cycles (paced by the UART TX request, which is always asserted; the mux word is put back at stop), units
  of 2016 reads, two a frame ('AAD1', level-5 header with a time stamp a unit). At the radio's default resampler ratio
  the receiver's timeline is locked to that grid.
- **Both antennas through the one tap.** BB+0x208 bit 2 swaps the two receive chains at the taps, so antenna B is read
  exactly as antenna A is (request bit 28). Header byte 25: bit 3 = swap frames, bits 0 / 1 = the units' antennas. The
  bit is written back to 0 at stop.
- **Antenna AUTO is decided in the radio.** The other antenna is probed once a unit (the unit stamp's bus read, request
  bit 26); the antenna in use is measured from its own last 16 samples before every line; the rule is symmetric (change
  when the other reads over 1.41 x, i.e. 1.5 dB; the receiver sets the factor), never to an antenna that reads under 48.
- **The change is timed into the line sync.** The receiver sends its line timing ten times a second (LSYNC 0x0c5a004b:
  a time on the radio's cycle counter, the line period, options); the radio writes the swap bit at the next line target, so
  the antenna step (1.8 us after the write) falls in the sync tip and is not in the picture. Without line timing (none
  sent yet, withdrawn by the receiver, or older than 0.5 s) the change is made at the unit change.
- **A whole stream frame in the USB bulk-IN FIFO** (tb1). The FIFO layout gives bulk IN endpoint 1 0x840 words
  (8448 bytes, one 8161-byte mode-59 frame; RX 0x200, EP0 IN 0x40, the unused FIFOs 0x10 each), so the USB core's
  buffer DMA fetches a frame from RAM in one short train right after it is queued, not 512 bytes each time the host
  takes a packet. Those fetches competed with the stream DMA for RAM and moved its reads inside a unit, which the
  receiver could not place: a main source of the single-frame specks at a medium signal.
- **The main loop waits for the unit-change window in mode 59** (tb1, `ar_aa_zs_gate`). Between windows the loop
  spins on the cycle counter only (the AUTO line decision still runs, touching the bus only at its line targets);
  USB, `ar_rf_poll`, sockets, host requests and the stream service run from the guard's time (about 200 reads
  before a unit's end) until one pass is made, so their RAM and bus traffic falls where the receiver expects jumps.
  Not when the window is far off or stale (another mode, a stopped stream).
- **Receive buffers for HD packets 4 x 4 KiB** (as the air build; the analog image takes no HD packets, a longer
  one is refused by `receive_event()`'s length check). This gives back the RAM the DMA lab request needs.
- **Modes 43 / 41 / 37 / 29 and the CPU modes** as in the 16 MHz variant above. The DMA lab request (DLAB) is
  answered again (r7 left it out for RAM), and as everywhere refused (-16) while a stream runs; CLKL and the counter
  tap are there.

```sh
mkdir -p /tmp/dmv && cp build.sh /tmp/dmv/
cp open8030-analog-dmadiv.patch /tmp/dmv/open8030-analog.patch
cp analogascention-dmadiv.img.sha256 /tmp/dmv/analogascention.img.sha256
bash /tmp/dmv/build.sh            # -> /tmp/dmv/analogascention.img; install it as analogascention-dmadiv.img
```

## The pair-stream variant (test setting AA_FUSION_STREAM=1; not the default)

`open8030-analog-dmafuse.patch` replaces `open8030-analog.patch` in the same way. It is the dmadiv patch above
(mode 59 and everything else as there; only hooks added: `ar_aa_dms` hands mode 61 on, main's loop calls the mode-61
gate and the dead man, STREAM lowers a raised clock for any other mode, the HCLK request) plus
`dmafuse/fuse.inc`, appended to `src/rf_device.c` by `dmafuse/mkfuse.py` (`dmafuse/mkfuse.sh` makes the patch). Its
image, `analogascention-dmafuse.img` (a release asset since 0.1.0-beta10; the package and the add-on install it):

    fb31be88a8bf07b5461d7e66e2e26166ddd97c01153822b549acf30f1efd9327  analogascention.img   (pair-stream variant)

This is also in `analogascention-dmafuse.img.sha256`. Built by `build.sh` in two fresh workdirs on 2026-12-16 with
the same toolchain that reproduced the dmadiv image `62af3c59...` byte for byte: the same bytes. The default
image, its patch and its checksum are unchanged. (Before: `f3c67b69...` the same without policy 4 (sel), the gain-corrected
comparison and the dual probe tail of 16 pairs that read only the other antenna; `f3fa98c0...` the same with the longer quiet gap and
header 68 = the IN DMA offset / DTXFSTS1, bench e1run; `525537a6...` split frames, bench s1run, the same but header
68 [31:16]; `46d1a267...` quiet units with the whole frame fetched in
the gap, bench q2run; `8bc01654...` the first quiet units, bench q1run;
`271f0342...` chained units and stamps, bench g1-g7 and
the VTX-on records; `fad0062e...` before chained units, bench F1-F6. HCLK op 10 a = 0x21 gives 271f0342's
unchained timing back.)

- **STREAM mode 61, the two-antenna pair stream**: two DMA channels on the hardware handshake (the UART TX requests,
  mux 0x0604, put back at the stop) read chain A (BB+0xe78) and chain B (BB+0xe74) in turn, units of 2016 pairs,
  frames 'AAP1' (the lab image mr2's 78-byte header, so its tools and the fast decoder's pair branch read them). Per
  unit the sources: both antennas, or one antenna on both channels (then every native sample of that antenna is
  read), by the host's policy: always both, the radio's choice per unit from the levels of a unit before (within
  3 dB both, else the stronger; a 16-read probe of the other antenna on both channels after a single unit), or A / B
  held. Only the lab's hardware-handshake variant: no software pacing, no probes of the lab.
- **Chained units**: while a unit's data are read, the radio links the next unit's LLIs to it (with the interrupts
  off, only while both channels are at least 256 reads from the end of the data, then checked by the channels' LLP),
  so the DMA goes from unit to unit without the CPU: per channel one end-stamp read of BB+0xe90 and two LLI fetches
  between units, where the CPU arm took about 1000-1250 cycles. No free slot in time: the chain ends, the CPU arms
  the next unit (a gap, flagged in the header). A unit is done when the DMA has written its end stamps.
- **Quiet units** (HCLK op 10 a = 1, not chained; 2026-12-16): nothing but the two stream channels on the bus while a
  unit's data are read. The VTX-on record of `271f0342` (not chained) had every unit's reads on the 20-cycle grid for
  its first ~875-1000 pairs, then late with jumps (11 / 29 / 46 cycles behind at the end, p10 / median / p90): its
  main loop packed the unit before from the arm on (RAM only, ~29000 cycles: the reads stayed on the grid), then
  queued that frame, so the USB core's one-train fetch of it and from then on the loop's polling of USB and radio
  registers fell inside the unit (mode 59's disturbance, fixed there by tb1's whole-frame FIFO and loop gate). Now
  the CPU holds main's loop for the whole unit: after the enable it packs the unit before and writes it back (RAM and
  caches only), then reads mcycle only until the end time it has learnt, then polls the stamp words in RAM. In the
  gap after the unit: the DMAC, the frames queued for USB (the fetch starts), main's loop once (host requests,
  replies, sockets, rf_poll, the dead man), the next unit's LLIs, a wait until the USB core's fetch is over (the IN
  endpoint idle, or the frame in flight fetched to its end; `8bc01654` also stopped at an address still for 1000
  cycles, and on the bench the core then fetched on inside 4901 of 4903 units: it fetches as the host takes
  packets), the enable (channel 1 4 cycles after channel 0 by default: the order o = 0 in 4902 of 4903 units on
  the bench; op 10 [13:8] another delay);
- **Split frames with a planned window** (quiet units, frames over 4096 bytes; bench q2run: the core fetches only
  ~4 KiB ahead, so waiting in the gap for a whole 8161-byte frame cost 84 us a unit, 6.45 M pairs/s): each frame goes
  to USB as two transfers, 4096 bytes (8 full packets, so the host's transfer goes on) and the rest; the first is
  fetched whole in the gap, the second in one planned window inside the next unit (the CPU reads the IN endpoint's
  control word every 1600 cycles from the time it has learnt until the first is sent, then starts the second; the
  core fetches it in one train). Header 72 gives the window's time and reads; it is the only other bus traffic in a
  unit. op 10 a 0x8000: whole frames in the gap (46d1a267); U 992 (a 4065-byte frame) needs no window. op 10 b
  [15:8]: main's loop once in that many units (shorter gaps; host requests wait longer). Header 68 [31:16]: the
  bulk-IN TxFIFO's free words (DTXFSTS1) at each enable, to find what limits the fetch to ~4 KiB (since f3c67b69:
  header 68 = the gap by phase, 52 bit 7). Since f3c67b69 a shorter quiet gap: the next unit's slot prepared in the unit
  before (RAM only, after the window; not with 0x40 / 0x80; policies 1 / 4: every kind they may give), the rate word read only after main's loop
  ran, main's loop once in 4 units unless b [15:8] says (b bit 16: the old gap, for comparison); header 20 (t0) is the mcycle read one instruction before the enable store. The gap costs pairs (about 6-10 %
  expected; the bench measures it from t0); header 52 (the quiet word, 0 before) flags host packets written while a
  unit ran (the one bus master the CPU cannot hold off) and USB fetches that moved into a unit, and gives the gap.
  Options: 0x41 the pack and write-back in the gap too (no CPU RAM traffic in a unit; ~30000 cycles more a gap),
  0x81 the write-back in the gap, 0x21 the old timing. Chained units have no gap and keep the old timing.
- **Stamps for the order of the channels**: per unit and channel the e90 read just before its first data read and
  just after its last (header 40 / 44 and 16 / 60); the DMA cannot mark exactly which channel read first (fuse.inc,
  "THE ORDER OF THE CHANNELS"). HCLK op 10: no chaining, the counter source (both channels read e90 as data: the
  bench's truth for the order), the stamp reads a block (1-3) and the channel priorities, for the bench.
- **HCLK (request 0x0c5a004e, the lab's 'MRCK' layout)**: the bus clock hclk to 300 MHz for mode 61, refused unless
  both clock words hold this image's boot values; a dead man (the host renews it; at its end the stream stops and
  the clock goes back); the clock goes back at every stop of mode 61, at any other STREAM request and on error,
  always after the DMA channels are off. The only clock words written: 0x14001101, 0x94001101, 0x12001101.
- **The rate word is not used** (bench 2026-12-16, VTX on, `dmafuse/BENCH.md`): BB+0x20c = 0x30000000 does not make
  a 20.0 MS/s native stream. With the real signal the pairs show a ~22.7 MS/s timebase with irregular ~2-sample
  skips (inner step 0.88), also in the lab's own order (periodic sweep step, the rate POKE with its held restart,
  aaprec -W): the word thins the 22.4 MS/s-grid stream instead of resampling it. Not a latch. The earlier
  "every native sample read once" result came from the x7 duplicate test, which cannot tell the two apart. The
  pair stream runs at the radio's own rate word (0x276db6dc) and its own taps. At the default rate the reads beat
  cleanly against the 22.4 MS/s grid: one skip every 8.18 reads, deterministic. No radio change was needed.
  `engine/aa_fusion.c` can still write the rate word and the taps w20a (AA_FUSION_RATE / AA_FUSION_TAPS), with
  the radio's read-back, and puts the radio's own back at the end.
- **Checked offline**: `make fusiontest` (the radio code against a simulated DMA controller, clock block and USB
  queue; the host side against a simulated radio); `dmafuse/clkscan.py` on the image's disassembly (clock-block
  stores only in `ar_fu_ck_up` / `ar_fu_ck_down` with the three words, and stock boot code; no BB store by the new
  code; no BB+0xa20 store but the stock `configure_monitor`). The images before ran on the bench
  (`dmafuse/BENCH.md`); this one (quiet units) not yet.

```sh
dmafuse/mkfuse.sh                          # after a change to fuse.inc or mkfuse.py: the patch again
mkdir -p /tmp/dmf && cp build.sh /tmp/dmf/
cp open8030-analog-dmafuse.patch /tmp/dmf/open8030-analog.patch
cp analogascention-dmafuse.img.sha256 /tmp/dmf/analogascention.img.sha256
bash /tmp/dmf/build.sh            # -> /tmp/dmf/analogascention.img; install it as analogascention-dmafuse.img
```

## The image for an AR8030 on SDIO (BetaFPV P1 HD VRX Nano, VR04 HD)

The images above talk USB. On the Artosyn AR9311 receivers the radio is on SDIO: `open8030-analog-sdio.patch` goes on
top of `open8030-analog-dmadiv.patch` and gives the same STREAM mode 59 there. Build it with

    AA_SDIO=1 firmware/build.sh        # -> firmware/analogascention-sdio.img

    d901ad0879d8dfa78cac145f9edff3f8642ff19277c9ac6b1d71d64bb21e30e3  analogascention-sdio.img

This is also in `analogascention-sdio.img.sha256`. The other images, their patches and checksums are unchanged. The
patch:

- adds Open8030's own `profiles/betafpv-p1-nano-vrx.c`, which is newer than the pinned commit;
- sends eight frames a packet (64 KB, each frame on its own 8 KB), copied into two buffers that go out as they are:
  the bus carries 41 MB/s in packets of 48 KB and under 30 in packets of 8, the stream needs 33;
- reads both units of a frame with one entry of the DMA's list (header byte 25 bit 7), fetched over the DMA's second
  bus master: with one entry a unit, a fetch waited for the SDIO controller at 5 - 7 % of the unit changes;
- refuses every stream but mode 59 when the host is on SDIO.

The host needs an SDIO clock of 100 MHz (at 50 MHz the bus carries 24 MB/s) and a driver that takes the packets apart.

## The radio config is not here

The radio driver uploads a JSON config together with the image (`BB_CFG`). That config's content is the radio
vendor's (`docs/THIRD_PARTY.md`), so this repository does not carry one: `analogascention-ctl start` makes it on the
box, each time, from the box's own HD config (`/lib/firmware/bb_config_gnd_open8030.json`, which fpvOS installs),
with its channel list (`baseband.basic.channel.freq`) replaced by the one frequency the receiver starts on,
`5737000` (5740 MHz less the receiver's 3 MHz LO offset; the receiver retunes by itself afterwards).
`packaging/fpvos/README.md` says how, and what is checked. `analogascention-ctl config` shows whether it can be made
on a box. During development the repository had the made file as `firmware/analogascention.json`; made from fpvOS
2026.10.beta4's config the new way, the result is the same JSON (only the whitespace differs). A board with
another RF front end needs its own HD config to start from.

## Licence

Open8030 is MIT-licensed; the patch is part of this repository and GPL-3.0-or-later. A built image also contains
Zephyr (Apache-2.0) and the compiler's runtime (GPL-3.0 with the GCC runtime library exception), as Open8030's
`THIRD_PARTY.md` lists. Everything needed to rebuild the image (the commit, the patch, the pinned toolchain) is
public, and `build.sh` rebuilds it to the same bytes.
