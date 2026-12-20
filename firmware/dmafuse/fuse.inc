
/* ---- AscentAnalog dmafuse (radio image analogascention-dmafuse.img): the two-antenna pair stream ----
 * Appended to src/rf_device.c by firmware/dmafuse/mkfuse.py; the image is the dmadiv image (STREAM mode 59 and
 * everything else of open8030-analog-dmadiv.patch, unchanged) plus this file. Built from the lab image mr2
 * (bandwidth lab2, fw/pairs.inc, fw/mrck.inc), measured on the VRX Pro on 2026-12-15/16; only its hardware-handshake
 * variant is here (no software pacing, no probes, no lab sources, no DLAB clock flags, no E9RS).
 *
 * 1. HCLK (request 0x0c5a004e, payload u32 magic 'MRCK' (0x4b43524d), op, a, b, c; the lab tools' request): the system
 *    bus clock hclk (0x0a104004) raised to 300 MHz for a bounded time, with a dead man. Reply 16 u32 (frame status =
 *    the op's result): [0] hclk register now, [1] CPU clock register now, [2] 0x0a104000, [3] MHz in force (300 or 0),
 *    [4] armed, [5] ms left before the dead man, [6] raises, [7] dead-man reverts, [8] / [9] op 1: word written / read
 *    back, [10] lowerings (all causes), [11] mode 61's last stop code, [12] mode 61 running, [13] its units, [14] its
 *    chain ends (a link too late: the CPU armed the unit after), [15] 'FUS1'.
 *      op 0 status.
 *      op 1 raise: a = 300 (nothing else), b = dead man in ms (100 .. 120000), c = 0. Refused -16 while any STREAM
 *           mode runs or already raised; -1 unless hclk = 0x12001101 and the CPU clock = 0x11001100 (what this image's
 *           boot leaves: hclk low half 200 MHz active, high half the ROM's 150; CPU 400 MHz). Writes 0x14001101 (the
 *           inactive high half: source 4 / 1 = 300 MHz), then 0x94001101 (bit 31: select it); a read-back other than
 *           0x94001101 lowers at once (-5).
 *      op 2 renew: the dead man gets b ms (100 .. 120000) from now; -1 if not raised.
 *      op 3 lower now: mode 61 is stopped first if it runs (stop code 84), then the clock is lowered.
 *    Lowering writes 0x14001101 (bit 31 cleared: back to the low half, 200 MHz), then 0x12001101 (the high half as
 *    the ROM left it); only if the register holds 0x94001101 or 0x14001101 (one of this file's own words): any other
 *    value is left alone (-5). These three constants are the only clock words this file ever writes.
 *    The clock is lowered: by the dead man (main's loop, the loop's own mtime read: the host must renew in time),
 *    when mode 61 stops for any reason (the host's STREAM 0 or another mode, an error stop, the dead man), by op 3,
 *    and by any STREAM request for a mode other than 61. The DMA channels are always off before the clock word is
 *    written. If the radio's CPU or bus hangs, only a power cycle helps (analogascention-ctl stop does one); the image
 *    is in RAM only.
 * 2. STREAM mode 61, the pair stream (both antennas, A and B read in turn by two DMA channels): STREAM 0x0c5a0045
 *    {61, tap 0, n}. n: [5:0] U / 32 (2 .. 63: 64 .. 2016 pairs a frame), [7] must be 1 (the hardware-handshake
 *    variant, the only one here), [6] and [31:28] must be 0; [27:8] are ignored (the lab image's software-pacing,
 *    stamp and lag-check options: the lab tools send them). Tap 0 only.
 *    Both channels run on the hardware handshake of the always-asserted UART TX requests 4 / 6 (mux word 0x01a00040
 *    low half 0x0604, saved at the start and put back at the stop): each reads as soon as the bus lets it, so the
 *    reads alternate channel 0, channel 1. Measured with the dual sources (mr2, bandwidth lab2 records n11 / n13): at
 *    hclk 300 the reads alternate on an exact 20-cycle grid, 9.85 M pairs/s, 39.4 MB/s over USB, 0 errors in 4
 *    minutes under load; at the stock hclk 7.57 M pairs/s (24 / 28-cycle steps). With the host's rate word 0x30000000
 *    (BB+0x20c, code 4: native 20.0 MS/s) every native sample is read exactly once, the two channels on alternate
 *    native samples.
 *    Per unit the sources (bandwidth report 12, receiver U4), the unit's kind: 0 dual: channel 0 chain A (BB+0xe78,
 *    16-bit items), channel 1 chain B (BB+0xe74, 32-bit items, I/Q in the high half), the measured stream; 1 single A:
 *    channel 1 reads e78 too (32-bit, I/Q in the low half, as mode 29's 32-bit ring); 2 single B: channel 0 reads e74
 *    too (32-bit); 3 / 4: 1 / 2 with a probe tail: after their data, channel 0 reads FU_TAIL (32) more items of the
 *    unit's antenna and channel 1 FU_TAIL of the other (e74 / e78): a dual block, both antennas at the same instants
 *    (32-bit items), for the comparison. So one antenna is read at every native sample in a single unit.
 *    The policy (HCLK op 9, below; kept across streams, from the next unit on): 0 always dual (the default); 1 the
 *    radio decides per unit: dual, or the stronger antenna on both channels with the probe tail (kind 3 / 4) when
 *    the antennas' QUALITIES differ by more than hy (percent, default 200 = 3 dB), never single on an antenna whose
 *    raw level is under the floor (default 48); 4 SEL: always the stronger antenna with the probe tail (kind 3 / 4),
 *    never dual: the other one only when it is better by more than hys (0.1 dB, default 15 = 1.5 dB) and the antenna
 *    has not changed in the last dwell units (default 0); 2 single A; 3 single B (the host's choice; no tail).
 *    THE COMPARISON (policies 1 / 4; 2026-12-16): per unit, both antennas over the same FU_TAIL pairs (kind 0: the
 *    unit's last FU_TAIL pairs, channel 0 A and channel 1 B; kinds 3 / 4: the dual probe tail): the levels (mean
 *    I^2 + Q^2, mode 59's measure), each made a quality q = 10 log10(level) - gain(chain) + S/N loss(LNA state)
 *    (fu_gq16: the gain codes in BB+0x014 as the radio last saw them, KB REGISTERS.md 1.3), dB x 16; d = qA - qB,
 *    then a running mean over units (1 / 2^avg of each new d, avg default 1). Why the same instants (offline, p13 /
 *    p10 records of dual units, d against the next unit's whole-unit B/A at a weak signal, rec_w_dual: 32 reads of
 *    one antenna against 64 of the other just before them (the old tail's geometry) sd 1.15 dB, 9.8 % of units off
 *    by more than 1.5 dB, the main antenna over its whole unit 1.06 dB; both over the same 32 pairs 0.71 dB, 2.7 %;
 *    with the running mean (avg 1) 0.43 dB, 0.2 %: the envelope moves with the video inside a unit, the same for
 *    both antennas). Gain codes: BB+0x014 read at a STREAM 61 start (the DMA idle) and the read-back of every host
 *    POKE that writes it (ar_fu_poked); never read while streaming. Unknown d (the first unit; after a policy
 *    change): policy 1 dual, policy 4 A (or the antenna of the unit before).
 *    THE TIMELINE: a unit's d is known when the unit is done (its end stamps seen: in the gap with quiet units, in
 *    main's loop when chained). Quiet units and every CPU arm (no chaining, a chain's end): the next unit's kind is
 *    chosen after that, from it: unit n's levels -> unit n + 1 (header 76 bit 3 set; the lag from the tail to the
 *    next unit's first read is the gap, ~10 us). CHAINED units: unit n + 1 is linked while unit n runs (at least
 *    FU_MARG items before its end, before its tail): its kind comes from unit n - 1's levels -> n + 2 (bit 3 clear;
 *    lag ~1 unit + the tail). For n + 1 with chaining the probe would have to sit before the link point (a probe block
 *    inside the unit: BENCH.md, "selection inside a unit"); the engine runs policies 1 / 4 with quiet units.
 *    Per unit the LLIs: channel 0: S0 (the start stamps: n0 reads of BB+0xe90, 32-bit) -> D0 (the U data items) ->
 *    [T0] -> E0 (the end stamps: n0 reads of e90); channel 1: S1 (n1) -> D1 -> [T1] -> E1 (n1); n0 = n1 = 1 unless
 *    op 10 says otherwise. T0 / T1 (kinds 3 / 4 only): the probe tail, 16 reads (32-bit) of the antenna the unit
 *    does not read, on BOTH channels, so that both spend the same time between their data blocks and a chained
 *    unit after a tail unit starts as aligned as any other (the level uses channel 1's). An E block without a link
 *    ends its channel.
 *    CHAINED UNITS: while a unit's data are read, the radio links the next unit to it (E0's / E1's link to the next
 *    unit's D0 / D1; the next unit's LLIs written fresh and checked first), so the DMA goes on without the CPU: per
 *    channel, between its last data read of a unit and its first of the next: an LLI fetch, the E reads, an LLI
 *    fetch (the CPU arm and the S blocks are gone; the E reads are the next unit's start stamps). A link is written
 *    only while both channels are at least 256 items before the end of that unit's data (their DAR, read with the
 *    interrupts off, the link written and cleaned to RAM in the same section), then checked: both channels' LLP not 0
 *    (an E block fetched before the link would have loaded its old 0); a failed check stops with code 86. The unit
 *    after needs a free slot: when none is free in time (or the CPU comes too late), the chain ends with that unit,
 *    its channels stop after its E blocks, and the next unit is armed by the CPU (S blocks, one ChEnReg write) as
 *    soon as a slot is free: a time gap (header 64 bit 0 clear), never an overwrite. A chained unit is done when
 *    the last E words of both channels are written (each slot's stamp words hold 0xffffffff, never an e90 value,
 *    until the DMA writes them); the chain's last unit when both channels are off as well.
 *    Nothing here writes a BB register (the DMA and the CPU only READ BB+0xe74 / e78 / e90 and the CPU BB+0x20c at a
 *    CPU arm, with the DMA idle), flash or OTP. DMA destinations: aa_buf only; LLIs: aa_buf only, every one checked
 *    (source a tap or e90, the whole block inside one of its slot's areas, a link only into the LLI table) at the
 *    start and again whenever a unit's LLIs are written, before any enable or link.
 *    Error stops (the channels off, the mux back, the clock lowered, one header-only error frame: flags 4, the code
 *    in the cycles field @32): 73 a DMA error (RawErr), 74 a unit did not end in time, 81 a channel still enabled at
 *    an arm, 84 the clock lowered by op 3, 85 the dead man, 86 a link checked wrong, 91 an LLI failed its check.
 *    HCLK op 9 (any time): a = policy 0 .. 4; policy 0 .. 3: b = hy (101 .. 1000; 0 = 200), c [15:0] = floor (0 =
 *    48, up to 16384); policy 4: b = hys (0.1 dB, up to 300; 0 = 15), c [15:0] = dwell (units, 0 .. 1000; at most the
 *    slots - 2 are looked at); c [18:16] the running mean: 0 = the default (avg 1), 1 .. 4 = avg 0 .. 3; reply [8]
 *    policy | avg << 8, [9] hy | floor << 16 (policy 4: hys | dwell << 16). A change starts the running mean anew.
 *    HCLK op 12 (any time, read only): reply [8] the gain codes (BB+0x014 [15:0] as last seen) | source << 16 (1 the
 *    start's read, 2 a POKE's read-back) | d known << 20, [9] d (int32, dB x 16, A over B), [10] the last levels
 *    A | B << 16 (saturating), [11] POKEs of 0x014 seen.
 *    HCLK op 10 (while mode 61 is off; for the next STREAM 61; kept): a = options: 1 no chaining (every unit armed by
 *    the CPU, as the image before), 2 the COUNTER SOURCE (a test: both channels read e90 as data, channel 0 its low
 *    half in 16-bit items, channel 1 all of it in 32-bit items, the bus pattern of dual; payload word = channel 0's
 *    e90[15:0] | channel 1's e90[15:0] << 16, the read times of every pair; sources code 3; the policy is not used),
 *    4 channel 0 at CH_PRIOR 1, 8 channel 1 at CH_PRIOR 1 (the arbitration where the channels meet at a data start),
 *    16 no LLP check after a link, [15:8] the chain's length (units in a row after a CPU arm, the armed one
 *    included; 0 = no limit): then the CPU arms the next unit, the channels start together again; with 1 (no
 *    chaining) the units are QUIET (below) unless 0x20 (the image 271f0342's timing: main's loop free during the
 *    units); 0x40 quiet and the pack in the gap too; 0x80 quiet and the frame's write-back in the gap (0x20 / 0x40 /
 *    0x80: one at most, only with 1); quiet: [13:8] channel 1 enabled this many x 4 cycles after channel 0 (0: 4
 *    cycles, the default: bench q2run, counter source: o = 0 in 4902 of 4903 units; 63: both in one store, o 0 / 1
 *    at random), 0x4000 the USB wait of image 8bc01654 (also ended by a DMA address still for 1000 cycles), 0x8000
 *    a frame as one USB transfer fetched in the gap (image 46d1a267: no window); b [7:0] = n0, [15:8] quiet: main's
 *    loop once in that many units (1 .. 16; 0 = FU_MLP, 4, since image f3fa98c0's successor; before: every unit),
 *    [16] quiet: the gap of image f3fa98c0 (no slot prepared in the unit before, the rate word read every gap), for
 *    comparison; reply [9] bit 23; c = n1 (stamp reads a block, 1 .. 3; 0 = 1). Reply [8] a [15:0] |
 *    n0 << 16 | n1 << 20 | (chain ends & 0xff) << 24, [9] links made. Defaults: 0, 1, 1 (chained without a limit,
 *    taps).
 *    QUIET UNITS (2026-12-16; the VTX-on record p6 of the image 271f0342, not chained: every unit's reads on the
 *    20-cycle grid for its first ~875 .. 1000 pairs, then late, with jumps, by 11 / 29 / 46 cycles at its end; the
 *    unit-start stamps against the enable +-10 cycles. Its main loop packed the unit before from the arm on (~29000
 *    cycles, RAM only: the reads stayed on the grid), then queued the frame: the USB core's fetch of it (one train,
 *    ~11 us, from the whole-frame FIFO of tb1) and from then on main's loop polling USB / radio registers fell in
 *    the unit's reads; mode 59's disturbance (KB SAMPLE_PATH, fwre3)). Now the CPU holds main's loop for the whole
 *    unit: after the enable it packs the unit before and writes its frame back (RAM and caches only), then reads
 *    mcycle only until the unit's end time it has learnt (the first unit: from 2000 cycles before its estimated
 *    length), then polls the stamp words in RAM every 48 cycles (the start of the poll that saw them is the time
 *    learnt; seen at the first poll: 2 cycles earlier next time, so the polls come after the last data read).
 *    Everything else falls in the gap after the unit: the DMAC (channels off, RawErr), the unit done, the USB queue
 *    served and the packed frames queued (the fetch starts), main's loop once (host requests and their replies,
 *    sockets, rf_poll, the dead man), then the next unit's LLIs, the rate word read, the wait for the USB core's
 *    fetch to end (the IN endpoint not enabled after the queue was served, or the transfer in flight a stream frame
 *    whose DMA address has reached its end; any other transfer waited for until complete; at most 120000 cycles;
 *    image 8bc01654 also stopped at an address still for 1000 cycles: on the bench the core then went on fetching
 *    inside the unit, in 4901 of 4903 units, as the host took packets), the registers and the enable (t0 = the mcycle read one
 *    instruction before the ChEnReg store; channel 1's store 4 cycles later by default).
 *    SPLIT FRAMES (the default when a frame is longer than 4096 bytes; bench q2run of 46d1a267: the core fetches only
 *    ~4 KiB ahead (the IN FIFO it really fills), the rest as the host takes packets, so a whole frame fetched in the gap
 *    cost an 84-us wait a unit: 6.45 M pairs/s): a frame goes to USB as two transfers, 4096 bytes (8 packets, no short
 *    packet: the host's transfer goes on) and the rest. The first is started in the gap and fetched there whole; the
 *    second in a PLANNED WINDOW inside the next unit: from the time learnt the CPU reads the IN endpoint's control
 *    word every 1600 cycles until the first is sent, then serves the queue once (the second starts and is fetched in
 *    one train, the FIFO empty). The window's time is in header 72; it is the only bus traffic but the stream's in
 *    that unit. A unit is armed only with a free slot (else main's loop runs on, no
 *    unit, until the USB has taken a frame). The gap costs pairs: the unit-to-unit time in the header (20). After an
 *    error stop the frames already packed are queued before the error frame. Not with chaining (no gap).
 *    THE ORDER OF THE CHANNELS: inside a unit the reads alternate, so channel 1's data read i follows channel 0's
 *    read i + o, one o per unit (the lab's counter-source record n6, 1225 units: o = 0 in 71 %, 1 in 29 %, 2 or more
 *    in 0.7 %; the same o over the whole unit in 98.5 % of them). This DMAC cannot mark o exactly: a block reads one
 *    fixed address (a stamp and the data are separate blocks, with an LLI fetch of varying length between them; o is
 *    decided where the channels meet after it: in n6 the same start stamps gave o = 0 in 841 units and o = 1 in
 *    161), the two taps are not latched together, the DMAC has no status write-back, and a CPU read of a DMAC
 *    register costs about 200 cycles (5 reads of the grid). The header gives per channel the e90 at the read just
 *    before its first data read and just after its last (40 / 44 start, 16 / 60 end); the counter source gives the
 *    truth, for the bench to calibrate o against these stamps and to look for options (n0, n1, priority) that give
 *    one o in every unit. Between CHAINED units each channel's own LLI fetches decide where the two meet again, so o
 *    may change at every unit border (in a CPU arm both start together); the chain length of op 10 bounds that.
 * Frame "AAP1" (after the 18-byte frame header; 78 bytes, little endian; the lab image mr2's layout, so that its
 *   tools (prana.py, aaprec) and the fast decoder's pair branch read it unchanged; the bytes mr2 used for its
 *   software variant (16, 42, 56 .. 64, 76) carry this image's own fields): 0 'AAP1', 4 seq, 8 k pairs, 12 unit index,
 *   16 u32 END STAMP of channel 0 (e90 at its first read after its last data read: E0's first), 20 mcycle at the
 *   unit's start (a CPU arm: the enable (quiet: the mcycle read one instruction before the ChEnReg store, the bus
 *   otherwise idle, so the first reads follow it by a fixed time: the bench's to measure); a chained unit: the unit
 *   before's start + its cycles), 24 mode 61, 25 flags
 *   (2 error / stopped, 6 the HW variant: always set; mr2's 0 / 1 / 3 / 4 / 5 / 7 never), 26 level 1, 27 format 16,
 *   28 P x 256 (cycles a pair: the unit's cycles / k), 32 cycles of the unit (4 x e90 ticks from channel 0's start
 *   stamp to its next start stamp, E0's last: the data, the E reads and two LLI fetches; error frame: the error
 *   code), 36 BB+0x20c read at the last CPU arm, 40 u32 START STAMP of channel 0 (e90 at its last read before its
 *   first data read: S0's last, or the unit before's E0 last when chained in; e90 < 2^21, so 40 u16 is mr2's 16-bit
 *   stamp and 42 its high half), 44 u32 START STAMP of channel 1 (the same: S1's or the unit before's E1 last), 48 u16
 *   / 50 u16 items of channel 0 / 1 (always k: a unit is only done whole), 52 u32 the QUIET WORD (0: not a quiet
 *   unit): [0] 1, [1] the pack in the gap (0x40), [2] the write-back in the gap (0x40 / 0x80), [3] a host packet was
 *   written to RAM by the USB core while this unit ran (bulk OUT DMA address moved: the one bus master the CPU cannot
 *   hold off), [4] the USB core's IN DMA address moved while it ran (a fetch in the unit: with split frames the
 *   window's), [5] the wait for the USB
 *   fetch before the arm ran out (120000 cycles), [6] the first unit (no end time learnt: early end polls), [15:8] the
 *   cycles of that wait / 512 (255: more; image 8bc01654: / 64), [31:16] the gap before the unit: cycles from the unit before's end (seen)
 *   to this unit's enable / 16 (0xffff: the first unit, or more), [7] header 68 holds the gap's phases (images after
 *   f3fa98c0), 56 u16 / 58 u16 the levels of A / B over the same FU_TAIL pairs at this unit's end (policies 1 / 4: kind 0 its last pairs, kinds 3 / 4 the probe tail; 0 = not measured), 60 u32 END
 *   STAMP of channel 1 (E1's first; kinds 3 / 4: both end stamps come after the probe tails), 64 u8 chain and
 *   stamps: [0] chained in (no CPU arm before it: its start stamps are the unit before's E reads), [1] chained out
 *   (the next unit linked), [2] the counter source, [3] the end stamps after the probe tails, [5:4] n1 - 1, [7:6]
 *   n0 - 1, 65 u8 misa
 *   bits (0 'P', 1 'X'), 66 u16 pack cycles / 16, 68 u32 service cycles total (quiet units, 52 bit 7: the phases of
 *   the gap before the unit, each saturating at 255: [7:0] the end seen (the stamp poll) to both channels off / 16,
 *   [15:8] then the unit done and the frames queued (to main's loop or the next gap) / 32, [23:16] the gap's work
 *   before the USB wait (the slot, its LLIs unless prepared in the unit before, the rate word) / 32, [31:24] the USB
 *   wait's end to the enable (DMA addresses, the channel registers) / 16; main's loop: 72 [31:24], the wait: 52 [15:8];
 *   image f3fa98c0: [15:0] the USB IN DMA address at the enable as the offset in its slot, [31:16] DTXFSTS1 then;
 *   image 525537a6: [31:16] the offset at the unit's end),
 *   72 u32 gate calls that found no free slot for a CPU arm (quiet units: the planned window: [15:0] its time after
 *   the enable / 16 (0: none in this unit), [23:16] the IN endpoint reads it made, [31:24] main's loop before this
 *   unit / 256 cycles (0: not run just before it)), 76 u8 the unit's sources: [1:0] 0 dual (channel 0 A, channel 1 B), 1 A on both, 2 B on both,
 *   3 the counter source; [2] the probe tail; [3] the kind was chosen from the unit just before (policies 1 / 4: n + 1); [6:4] the policy in force (error frame: the policy only), 77 u8 255.
 *   Error frame: 40 / 44 0xffffffff, 16 / 60 / 64 0.
 *   Payload: k words, channel 0's read [15:0] | channel 1's read [31:16] (bytes I Q I Q): dual A | B, then the 0xbb
 *   trailer byte. */
#ifndef FU_HOST
#define FU_DR(o) aa_dr(o)
#define FU_DW(o, v) aa_dw((o), (v))
#define FU_CYC() aa_dcyc()
#define FU_BB(o) (*(volatile const uint32_t *)(uintptr_t)(UINT32_C(0x0a110000) + (o)))
#define FU_MUXR() (*(volatile const uint32_t *)(uintptr_t)UINT32_C(0x01a00040))
#define FU_MUXW(v) (*(volatile uint32_t *)(uintptr_t)UINT32_C(0x01a00040) = (v))
#define FU_RD(a) (*(volatile const uint32_t *)(uintptr_t)(a))
#define FU_DC(p, l, op) ar_aa_dms_dc((p), (l), (op))
#define FU_MEM ((uint8_t *)aa_buf)
#define FU_MEMB (4u * AA_BUF_WORDS)
#define FU_BUS(off) ((uint32_t)(uintptr_t)aa_buf + (uint32_t)(off))
#define FU_TXROOM() ar_usb_tx_room()
#define FU_TXPOLL() ar_usb_tx_poll()
#define FU_ZCBUSY(p) ar_usb_zc_busy(p)
#define FU_SEND(p, l) do { ar_usb_zc_mark_cleaned(); (void)ar_usb_send_zc((p), (l)); } while (0)
#define FU_OPT __attribute__((noinline, optimize("O2")))
#define FU_CKOPT __attribute__((noinline))
extern unsigned ar_usb_tx_room(void);
extern void ar_usb_tx_poll(void);
extern int ar_usb_zc_busy(const uint8_t *data);
extern int ar_usb_send_zc(const uint8_t *data, size_t length);
extern void ar_usb_zc_mark_cleaned(void);
static inline __attribute__((always_inline)) uint32_t FU_MISA(void) { uint32_t m; __asm__ volatile("csrr %0, misa" : "=r"(m)); return m; }
#define FU_CKW(a, v) (*(volatile uint32_t *)(uintptr_t)(a) = (v))
#define FU_SPIN() do { for (volatile unsigned k_ = 0; k_ < 1000u; k_++) { } } while (0)
#define FU_MTIME() FU_RD(UINT32_C(0xe000bff8))
/* interrupts off / back as they were (as the dmadiv code's own critical sections) */
static inline __attribute__((always_inline)) uint32_t FU_IRQOFF(void) { uint32_t m; __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(m) :: "memory"); return m; }
#define FU_IRQON(m) do { if ((m) & 8u) { __asm__ volatile("csrsi mstatus, 8" ::: "memory"); } } while (0)
/* a quiet arm's enable: the ChEnReg store one instruction after the mcycle read that the header carries (a fence
   first: every LLI write-back and register write before it is out) */
static inline __attribute__((always_inline)) uint32_t FU_ENA(uint32_t v)
{
	uint32_t t;
	__asm__ volatile("fence rw, rw\n\tcsrr %0, mcycle\n\tsw %1, 0(%2)" : "=&r"(t) : "r"(v), "r"(AA_DMAC + UINT32_C(0x3a0)) : "memory");
	return t;
}
/* wait for an mcycle time: the CPU reads mcycle only (no load, no store, nothing on the bus) */
#define FU_SPINTO(t) do { const uint32_t t_ = (t); while ((int32_t)(t_ - aa_dcyc()) > 0) { } } while (0)
extern const uint8_t *ar_usb_tx_cur(size_t *length);
#define FU_TXCUR(l) ar_usb_tx_cur(l)                 /* the bulk-IN transfer in flight (usb_device.c, added by mkfuse.py) */
#define FU_PBUS(p) ((uint32_t)(uintptr_t)(p))        /* a buffer's bus address (DIEPDMA1's) */
#define FU_WIN(on) ((void)0)                          /* (the host test marks the window's accesses) */
#endif
#define FU_UDIEPCTL1 UINT32_C(0x04000920)   /* the USB core (DWC2): bulk IN endpoint 1's control (bit 31 EPENA) */
#define FU_UDIEPDMA1 UINT32_C(0x04000934)   /* its DMA address: moves as the core fetches the frame from RAM */
#define FU_UDOEPDMA1 UINT32_C(0x04000b34)
#define FU_UDTXFSTS1 UINT32_C(0x04000938)   /* bulk IN endpoint 1's TxFIFO space available (words) */   /* bulk OUT endpoint 1's DMA address: moves as a host packet is written */
#define FU_HCK UINT32_C(0x0a104004)
#define FU_CCK UINT32_C(0x0a104014)
#define FU_CLK0 UINT32_C(0x0a104000)
#define FU_HCK_STOCK UINT32_C(0x12001101)
#define FU_HCK_HALF UINT32_C(0x14001101)
#define FU_HCK_300 UINT32_C(0x94001101)
#define FU_CCK_STOCK UINT32_C(0x11001100)
#define FU_CTL_A (UINT32_C(1) << 1 | UINT32_C(1) << 4 | UINT32_C(2) << 9 | UINT32_C(2) << 20 | UINT32_C(1) << 25 | UINT32_C(1) << 27 | UINT32_C(1) << 28)
#define FU_CTL_B (UINT32_C(2) << 1 | UINT32_C(2) << 4 | UINT32_C(2) << 9 | UINT32_C(2) << 20 | UINT32_C(1) << 25 | UINT32_C(1) << 27 | UINT32_C(1) << 28)
#define FU_E90 UINT32_C(0x0a110e90)
#define FU_TA UINT32_C(0x0a110e78)
#define FU_TB UINT32_C(0x0a110e74)
#define FU_HDR 78u
#define FU_SOFF 96u

/* the only two functions that store to the clock block (reviewed in the image's disassembly: firmware/dmafuse/
   clkscan.py); each writes two constant words, with a short wait after each as the ROM and Open8030 do */
FU_CKOPT void ar_fu_ck_up(void)
{
	FU_CKW(FU_HCK, FU_HCK_HALF); FU_SPIN();   /* the inactive high half: source 4 / 1 = 300 MHz */
	FU_CKW(FU_HCK, FU_HCK_300); FU_SPIN();    /* bit 31: select it */
}
FU_CKOPT void ar_fu_ck_down(void)
{
	FU_CKW(FU_HCK, FU_HCK_HALF); FU_SPIN();   /* bit 31 cleared: back to the low half (200 MHz) */
	FU_CKW(FU_HCK, FU_HCK_STOCK); FU_SPIN();  /* the high half as the ROM left it (150 MHz, inactive) */
}

#define FU_TAIL 32u                   /* the probe tail: a dual block of this many pairs after a single unit's data */
#define FU_KINDS 5u                   /* unit kinds (sources): 0 dual, 1 A, 2 B, 3 A + probe of B, 4 B + probe of A */
#define FU_NQ 8u                      /* one kind's LLIs: channel 0 S, D, T, E; channel 1 S, D, T, E */
#define FU_LLS (32u * FU_NQ)
#define FU_LPS (FU_KINDS * FU_LLS)    /* a slot's LLIs */
#define FU_STA 64u                    /* a slot's stamp area, before channel 0's data: S0 +0, E0 +16, S1 +32, E1 +48 (3 words at most each) */
#define FU_MARG 256u                  /* a link only with both channels this many items before the end of the unit's data */
#define FU_NONE UINT32_C(0xffffffff)  /* a stamp word not written yet (e90 < 2^21) */
#define FU_W 1703937u                 /* e90's period (ticks) */
#define FU_O_NOCHAIN 1u               /* op 10 a: every unit armed by the CPU */
#define FU_O_LEGACY 0x20u             /* op 10 a: with 1, the loop free during the units (image 271f0342), not quiet */
#define FU_O_STRICT 0x40u             /* op 10 a: with 1, quiet and the pack in the gap too */
#define FU_O_GAPWB 0x80u              /* op 10 a: with 1, quiet and the frame's write-back in the gap */
#define FU_MLP 4u                     /* quiet: main's loop once in this many units unless op 10 b [15:8] says (bench s2: +1 %) */
#define FU_O_STILL 0x4000u            /* op 10 a, quiet: also end the USB wait when the DMA address is still for FU_STILL (image 8bc01654's rule) */
#define FU_O_WHOLE 0x8000u            /* op 10 a, quiet: a frame as one USB transfer, fetched in the gap (image 46d1a267) */
#define FU_SETTLE 120000u             /* quiet: the longest wait for the USB core's fetch before an arm (cycles, 300 us) */
#define FU_STILL 1000u
#define FU_PIECE 4096u                /* quiet, split: a frame's first USB transfer (8 packets: the host's transfer goes on) */
#define FU_TW0 24000u                 /* quiet, split: the first window's time after the enable (then learnt) */
#define FU_TWMIN 4000u
#define FU_WSTEP 1600u                /* quiet, split: the window's IN endpoint reads, this far apart */
#define FU_WEND 4000u                 /* quiet, split: no window in the unit's last cycles */
#define FU_POLL 48u                   /* quiet: the end polls' period (cycles) */
struct fu_lli { uint32_t sar, dar, llp, ctl, cth, pad[3]; };
/* st: 0 free, 1 read, 2 queued, 3 DMA, 4 packed (quiet: queued in the next gap); ch: [0] chained in, [1] chained out;
   late: too late to link the next one; q: the quiet word (header 52); cl: the frame written back */
struct fu_slot { uint32_t st, unit, t0, tl, cyc, fl, P256, w20, kind, pol, la, lb, sa, sb, ea, eb, ch, late, q, cl, u68, w72, near; };
static struct {
	uint32_t on, err, errsent, U, n, S, SS, AOFF, TOFF, LOFF;
	uint32_t ur, uz, us, seq, busy, full, misa, w20c, w20, mux0, muxset, est256, lasterr, nkind[3];
	uint32_t o, chain, ctr, n0, n1, links, ends, waits, climit, crun, cuts;
	uint32_t quiet, uq, lend, tend, tendv, dI, dO, settles, cd, split, tw, mlp, mln, tret, tretv;
	uint32_t oldgap, pre, prem, pres, w20ok, ph1, ph2;   /* (quiet gap: b bit 16; the next slot prepared in the unit, its kinds (mask); phases) */
} fu;   /* units ur .. uz - 1 are with the DMA (ur the oldest; ur + 1 linked to it when uz - ur = 2) */
static struct fu_slot fu_sl[8];
/* the source policy (HCLK op 9; kept across streams): 0 both antennas alternating, 1 the radio decides per unit (dual or
   the stronger), 2 A on both channels, 3 B on both, 4 always the stronger (sel); hy: the quality ratio (percent)
   above which policy 1 reads only the stronger antenna (hyd: the same in dB x 16); floor: policy 1 never single on
   an antenna whose raw level is under it; hys (0.1 dB) / dwell (units): policy 4; avg: the running mean of d (1 /
   2^avg). opt, n0, n1: HCLK op 10 */
static struct { uint32_t policy, hy, floor, opt, n0, n1, mlp, oldgap, hys, dwell, avg, hyd; } fu_cfg = {0u, 200u, 48u, 0u, 1u, 1u, FU_MLP, 0u, 15u, 0u, 1u, 48u};
/* the comparison's state (kept across streams; d anew at a policy change): d = qA - qB (dB x 16, running mean), known;
   the last raw levels; BB+0x014 as last seen (src 1: read at a STREAM 61 start, 2: a POKE's read-back) */
static struct { int32_t d; uint32_t dv, la, lb, code, src, pokes; } fu_q;
/* rf_device.c's ar_aa_poke, after its writes: every word it wrote, read back */
void ar_fu_poked(uint32_t off, uint32_t v) { if (off == 0x014u) { fu_q.code = v & 0xffffu; fu_q.src = 2u; fu_q.pokes++; } }
/* 16 x 10 log10(x) (x >= 1; 0 as 1): log2 from 4 bits after the leading one, interpolated (error < 0.01 dB) */
static int32_t fu_db16(uint32_t x)
{
	static const uint16_t t[17] = {0u, 22u, 44u, 63u, 82u, 100u, 118u, 134u, 150u, 165u, 179u, 193u, 207u, 220u, 232u, 244u, 256u};   /* 256 log2(1 + i / 16) */
	uint32_t n = 31u;
	if (!x) { x = 1u; }
	while (!(x >> n)) { n--; }
	const uint32_t m = n >= 12u ? x >> (n - 12u) : x << (12u - n), f = m - 4096u, i = f >> 8, r = f & 255u;
	const uint32_t l2 = (n << 8) + t[i] + (((uint32_t)(t[i + 1u] - t[i]) * r) >> 8);   /* 256 log2(x) */
	return (int32_t)((l2 * 771u) >> 12);                                               /* x 10 log10(2) x 16 / 256 */
}
/* chain c's (0: A, the e78 chain, BB+0x014 byte 1; 1: B, the e74 chain, byte 0) gain less its S/N loss, dB x 16, as
   subtracted from the level's dB for the quality: KB REGISTERS.md 1.3 (measured): attenuation [5:0] 1.00 dB a count;
   LNA [7:6] 0 high, 2 mid (-15.5 dB), 3 low (a further -24.3 dB; codes 0 - 8 a floor), 1 (+3.9 dB signal, +5.7 dB
   noise); S/N at the same input: high 0, mid -3, low -21 .. -24 (-22.5 here), state 1 -1.8 dB */
static int32_t fu_gq16(uint32_t c)
{
	static const int16_t g[4] = {0, 62, -248, -637}, sn[4] = {0, -29, -48, -360};
	const uint32_t b = (fu_q.code >> (c ? 0u : 8u)) & 0xffu, l = b >> 6;
	uint32_t at = b & 63u;
	if (l == 3u && at < 8u) { at = 8u; }
	return (int32_t)g[l] - (int32_t)(16u * at) - (int32_t)sn[l];
}
/* the clock: raised (300) or not, the dead man's time left in mtime ticks (40 MHz) */
volatile uint32_t aa_fu_armed;
static uint32_t fu_mhz, fu_last, fu_raises, fu_reverts, fu_lowers;
static uint64_t fu_left;
int ar_fu_stop(uint32_t why, unsigned lower);

/* ---- 1. the bus clock ---- */
static int fu_ck_lower(void)
{
	const uint32_t v = FU_RD(FU_HCK);
	int r = 0;
	if (v == FU_HCK_300 || v == FU_HCK_HALF) { ar_fu_ck_down(); fu_lowers++; }
	else if (v != FU_HCK_STOCK) { r = -5; }                 /* (not a word of ours: left alone) */
	aa_fu_armed = 0; fu_mhz = 0;
	return r ? r : FU_RD(FU_HCK) == FU_HCK_STOCK ? 0 : -5;
}
/* the clock lowered, mode 61 stopped first if it runs (the DMA off before the clock changes) */
static int fu_ck_drop(uint32_t why)
{
	if (fu.on) { (void)ar_fu_stop(why, 0u); }
	return aa_fu_armed || FU_RD(FU_HCK) != FU_HCK_STOCK ? fu_ck_lower() : 0;
}
static int fu_ck_raise(uint32_t ms, uint32_t out[16])
{
	if (aa_fu_armed || fu_mhz) { return -16; }
	if (FU_RD(FU_HCK) != FU_HCK_STOCK || FU_RD(FU_CCK) != FU_CCK_STOCK) { return -1; }
	ar_fu_ck_up();
	const uint32_t rb = FU_RD(FU_HCK);
	out[8] = FU_HCK_300; out[9] = rb;
	if (rb != FU_HCK_300) { (void)fu_ck_lower(); return -5; }
	fu_mhz = 300u; fu_raises++;
	fu_left = (uint64_t)ms * 40000u; fu_last = FU_MTIME(); aa_fu_armed = 1;
	return 0;
}
/* main's loop, top, with the loop's own mtime read: the dead man */
void ar_fu_tick(uint32_t now)
{
	if (!aa_fu_armed) { return; }
	const uint32_t d = now - fu_last; fu_last = now;
	if ((uint64_t)d < fu_left) { fu_left -= d; return; }
	fu_reverts++;
	if (fu.on) { (void)ar_fu_stop(85u, 1u); } else { (void)fu_ck_lower(); }
}
/* any STREAM request for a mode other than 61 (main.c, before the stream changes): nothing runs at the raised clock
   but mode 61 */
void ar_fu_stream_other(void) { (void)fu_ck_drop(0u); }
/* request 0x0c5a004e; streaming: a STREAM mode is on (main.c's aa_stream_on) */
__attribute__((noinline)) int ar_fu_hclk(const uint32_t *w, uint32_t out[16], unsigned streaming)
{
	for (unsigned i = 0; i < 16; i++) { out[i] = 0; }
	int st = -22;
	if (w[0] == UINT32_C(0x4b43524d)) {
		const uint32_t op = w[1], a = w[2], b = w[3], c = w[4];
		if (op == 0u) { st = 0; }
		else if (op == 1u) { st = a != 300u || b < 100u || b > 120000u || c ? -22 : streaming ? -16 : fu_ck_raise(b, out); }
		else if (op == 2u) {
			if (!aa_fu_armed) { st = -1; }
			else if (b < 100u || b > 120000u) { st = -22; }
			else { fu_left = (uint64_t)b * 40000u; fu_last = FU_MTIME(); st = 0; }
		}
		else if (op == 3u) { st = fu_ck_drop(84u); }
		else if (op == 12u) { st = 0; }   /* (the comparison's state: the reply) */
		else if (op == 9u) {   /* the pair stream's source policy (any time; from the next unit on) */
			const uint32_t cl = c & 0xffffu, av = (c >> 16) & 7u;
			if (a > 4u || (c >> 19) || av > 4u || (a < 4u && ((b && (b < 101u || b > 1000u)) || cl > 16384u)) || (a == 4u && (b > 300u || cl > 1000u))) { st = -22; }
			else {
				if (a == 4u) { fu_cfg.hys = b ? b : 15u; fu_cfg.dwell = cl; }
				else { fu_cfg.hy = b ? b : 200u; fu_cfg.floor = cl ? cl : 48u; fu_cfg.hyd = (uint32_t)(fu_db16(fu_cfg.hy) - fu_db16(100u)); }
				fu_cfg.policy = a; fu_cfg.avg = av ? av - 1u : 1u; fu_q.dv = 0u; st = 0;
			}
		}
		else if (op == 10u) {  /* the pair stream's options (mode 61 off; from its next start) */
			const uint32_t qb = a & (FU_O_LEGACY | FU_O_STRICT | FU_O_GAPWB);
			if ((a & ~UINT32_C(0xffff)) || (b & 0xffu) > 3u || ((b >> 8) & 0xffu) > 16u || (b >> 17) || c > 3u || (qb && !(a & FU_O_NOCHAIN)) || (qb & (qb - 1u))) { st = -22; }
			else if (fu.on) { st = -16; }
			else { fu_cfg.opt = a; fu_cfg.n0 = (b & 0xffu) ? (b & 0xffu) : 1u; fu_cfg.n1 = c ? c : 1u; fu_cfg.mlp = (b >> 8) & 0xffu ? (b >> 8) & 0xffu : FU_MLP; fu_cfg.oldgap = (b >> 16) & 1u; st = 0; }
		}
	}
	out[0] = FU_RD(FU_HCK); out[1] = FU_RD(FU_CCK); out[2] = FU_RD(FU_CLK0); out[3] = fu_mhz; out[4] = aa_fu_armed;
	out[5] = aa_fu_armed ? (uint32_t)(fu_left / 40000u) : 0u; out[6] = fu_raises; out[7] = fu_reverts;
	if (w[0] == UINT32_C(0x4b43524d) && w[1] == 9u) { out[8] = fu_cfg.policy | fu_cfg.avg << 8; out[9] = fu_cfg.policy == 4u ? fu_cfg.hys | fu_cfg.dwell << 16 : fu_cfg.hy | fu_cfg.floor << 16; }
	if (w[0] == UINT32_C(0x4b43524d) && w[1] == 10u) { out[8] = fu_cfg.opt | fu_cfg.n0 << 16 | fu_cfg.n1 << 20 | (fu.ends & 0xffu) << 24; out[9] = fu.links | fu_cfg.mlp << 24 | fu_cfg.oldgap << 23; }
	out[10] = fu_lowers; out[11] = fu.lasterr; out[12] = fu.on; out[13] = fu.ur; out[14] = fu.ends; out[15] = UINT32_C(0x31535546);
	if (w[0] == UINT32_C(0x4b43524d) && w[1] == 12u) {   /* (op 12: the comparison's state, instead of [8] .. [11]) */
		out[8] = fu_q.code | fu_q.src << 16 | fu_q.dv << 20; out[9] = (uint32_t)fu_q.d;
		out[10] = (fu_q.la > 0xffffu ? 0xffffu : fu_q.la) | (fu_q.lb > 0xffffu ? 0xffffu : fu_q.lb) << 16; out[11] = fu_q.pokes;
	}
	return st;
}

/* ---- 2. STREAM mode 61 ---- */
static inline __attribute__((always_inline)) uint32_t fu_sb(uint32_t j) { return j * fu.SS; }
static inline __attribute__((always_inline)) uint32_t fu_ao(uint32_t j) { return j * fu.SS + fu.AOFF; }
static inline __attribute__((always_inline)) uint32_t fu_lo(uint32_t j, uint32_t k) { return fu.LOFF + j * FU_LPS + k * FU_LLS; }
static inline __attribute__((always_inline)) void fu_wait(uint32_t n) { const uint32_t t = FU_CYC(); while (FU_CYC() - t < n) { } }
/* a kind's sources: channel 0's data, channel 1's data, channel 1's tail (0: none); channel 0 reads chain B (e74)
   with 32-bit items (its I/Q in the high half), chain A (e78) with 16-bit items; channel 1 always 32-bit (A: the low
   half of e78's word, as mode 29's 32-bit ring reads it). The counter source: e90 on both (channel 0 16-bit). */
static uint32_t fu_s0(uint32_t k) { return fu.ctr ? FU_E90 : k == 2u || k == 4u ? FU_TB : FU_TA; }
static uint32_t fu_s1(uint32_t k) { return fu.ctr ? FU_E90 : k == 0u || k == 2u || k == 4u ? FU_TB : FU_TA; }
static uint32_t fu_st(uint32_t k) { return fu.ctr ? 0u : k == 3u ? FU_TB : k == 4u ? FU_TA : 0u; }
static uint32_t fu_w0(uint32_t k) { return fu_s0(k) == FU_TB ? 4u : 2u; }

static void fu_l(struct fu_lli *l, uint32_t sar, uint32_t dar, uint32_t llp, uint32_t ctl, uint32_t n)
{
	l->sar = sar; l->dar = FU_BUS(dar); l->llp = llp ? FU_BUS(llp) : 0u; l->ctl = ctl; l->cth = n; l->pad[0] = l->pad[1] = l->pad[2] = 0u;
}
/* slot j, kind k: its LLIs, not linked on (both E blocks end their channel) */
static void fu_lli_one(uint32_t j, uint32_t k)
{
	const uint32_t lo = fu_lo(j, k), a = fu_ao(j), st = fu_st(k);
	struct fu_lli *const l = (struct fu_lli *)(void *)(FU_MEM + lo);
	const uint32_t ts = st ? st : FU_E90, t = fu_sb(j) + fu.TOFF, tm = st ? (k == 3u ? FU_TA : FU_TB) : FU_E90;   /* (T1 the other antenna, T0 the unit's own) */
	fu_l(&l[0], FU_E90, a, lo + 32u, FU_CTL_B, fu.n0);                                              /* S0 */
	fu_l(&l[1], fu_s0(k), a + FU_STA, st ? lo + 64u : lo + 96u, fu_w0(k) == 4u ? FU_CTL_B : FU_CTL_A, fu.U);   /* D0 */
	fu_l(&l[2], tm, t + 4u * FU_TAIL, lo + 96u, FU_CTL_B, FU_TAIL);                                 /* T0 (kinds 0 - 2: not linked) */
	fu_l(&l[3], FU_E90, a + 16u, 0u, FU_CTL_B, fu.n0);                                              /* E0 */
	fu_l(&l[4], FU_E90, a + 32u, lo + 160u, FU_CTL_B, fu.n1);                                       /* S1 */
	fu_l(&l[5], fu_s1(k), fu_sb(j) + FU_SOFF, st ? lo + 192u : lo + 224u, FU_CTL_B, fu.U);          /* D1 */
	fu_l(&l[6], ts, t, lo + 224u, FU_CTL_B, FU_TAIL);                                               /* T1 (kinds 0 - 2: not linked) */
	fu_l(&l[7], FU_E90, a + 48u, 0u, FU_CTL_B, fu.n1);                                              /* E1 */
}
static void fu_lli_build(void)
{
	for (uint32_t j = 0; j < fu.S; j++) { for (uint32_t k = 0; k < FU_KINDS; k++) { fu_lli_one(j, k); } }
}
/* one LLI of slot j against the rules, as the DMA will read it: a tap or e90 as its source, CTL_A or CTL_B, 1 .. U
   items, the whole block inside one of the slot's own areas (the payload, the four stamp parts, channel 0's data,
   the tail), a link 0 or to an LLI of the table */
static int fu_rule(uint32_t j, const struct fu_lli *l)
{
	const uint32_t w = l->ctl == FU_CTL_A ? 2u : l->ctl == FU_CTL_B ? 4u : 0u, n = l->cth, d = l->dar - FU_BUS(fu_sb(j));
	if (!w || (l->sar != FU_E90 && l->sar != FU_TA && l->sar != FU_TB) || !n || n > fu.U) { return 0; }
	if (l->llp && (l->llp < FU_BUS(fu.LOFF) || l->llp >= FU_BUS(fu.LOFF + FU_LPS * fu.S) || ((l->llp - FU_BUS(fu.LOFF)) & 31u))) { return 0; }
	const uint32_t ar[7][2] = {{FU_SOFF, FU_SOFF + 4u * fu.U}, {fu.AOFF, fu.AOFF + 12u}, {fu.AOFF + 16u, fu.AOFF + 28u},
	                           {fu.AOFF + 32u, fu.AOFF + 44u}, {fu.AOFF + 48u, fu.AOFF + 60u},
	                           {fu.AOFF + FU_STA, fu.AOFF + FU_STA + 4u * fu.U}, {fu.TOFF, fu.TOFF + 8u * FU_TAIL}};
	for (uint32_t i = 0; i < 7u; i++) { if (d >= ar[i][0] && d <= ar[i][1] && w * n <= ar[i][1] - d) { return 1; } }
	return 0;
}
/* the layout and every LLI of the table (read from RAM), at the start */
static int fu_lli_ok(void)
{
	if (fu.LOFF + FU_LPS * fu.S > FU_MEMB || fu.S < 3u || fu.S > 8u || fu.U < 64u || fu.U > 2016u ||
	    fu.n0 < 1u || fu.n0 > 3u || fu.n1 < 1u || fu.n1 > 3u) { return 0; }
	FU_DC(FU_MEM + fu.LOFF, FU_LPS * fu.S, 0);
	for (uint32_t j = 0; j < fu.S; j++) {
		const uint32_t a = fu_ao(j), b = fu_sb(j) + FU_SOFF, t = fu_sb(j) + fu.TOFF;
		if (b + 4u * fu.U + 32u > a || a + FU_STA + 4u * fu.U > t || t + 8u * FU_TAIL > fu_sb(j) + fu.SS || fu_sb(j) + fu.SS > fu.LOFF) { return 0; }
		for (uint32_t k = 0; k < FU_KINDS; k++) {
			const struct fu_lli *const l = (const struct fu_lli *)(const void *)(FU_MEM + fu_lo(j, k));
			for (uint32_t q = 0; q < FU_NQ; q++) { if (!fu_rule(j, &l[q])) { return 0; } }
		}
	}
	return 1;
}
/* a unit's slot made ready (the slot free, the DMA not on it): its kind's LLIs written fresh (not linked on) and
   checked as the DMA will read them; the stamp area filled with FU_NONE */
static int fu_prep(uint32_t j, uint32_t k)
{
	uint8_t *const lp = FU_MEM + fu_lo(j, k);
	uint32_t *const a = (uint32_t *)(void *)(FU_MEM + fu_ao(j));
	fu_lli_one(j, k);
	for (uint32_t i = 0; i < FU_STA / 4u; i++) { a[i] = FU_NONE; }
	FU_DC(lp, FU_LLS, 2); FU_DC(a, FU_STA, 2);
	const struct fu_lli *const l = (const struct fu_lli *)(const void *)lp;
	for (uint32_t q = 0; q < FU_NQ; q++) { if (!fu_rule(j, &l[q])) { return -91; } }
	return 0;
}
static uint32_t fu_ant(uint32_t k) { return k == 0u ? 2u : k == 1u || k == 3u ? 0u : 1u; }   /* a kind's antenna: 0 A, 1 B, 2 both */
/* unit y's kind as the policy gives it now (policies 1 / 4: from d as known now; 4: about unit y - 1's antenna) */
static uint32_t fu_kind(uint32_t y)
{
	const uint32_t p = fu_cfg.policy;
	if (fu.ctr || p == 0u) { return 0u; }
	if (p == 2u || p == 3u) { return p - 1u; }
	const int32_t d = fu_q.d;
	if (p == 1u) {
		const uint32_t hi = d >= 0 ? fu_q.la : fu_q.lb;
		return fu_q.dv && (d > (int32_t)fu_cfg.hyd || -d > (int32_t)fu_cfg.hyd) && hi >= fu_cfg.floor ? (d > 0 ? 3u : 4u) : 0u;
	}
	const uint32_t b = y ? fu_ant(fu_sl[(y - 1u) % fu.S].kind) : 2u, h = (fu_cfg.hys * 8u + 2u) / 5u;   /* (hys 0.1 dB -> dB x 16) */
	if (!fu_q.dv) { return b == 1u ? 4u : 3u; }
	if (b == 2u) { return d >= 0 ? 3u : 4u; }
	const uint32_t want = b == 0u ? (-d > (int32_t)h ? 1u : 0u) : (d > (int32_t)h ? 0u : 1u);
	if (want != b) {   /* the dwell: no change while any of units y - dwell .. y - 1 changed the antenna */
		const uint32_t dw = fu_cfg.dwell < fu.S - 2u ? fu_cfg.dwell : fu.S - 2u;
		for (uint32_t i = 1u; i <= dw && i + 1u <= y; i++) {
			if (fu_ant(fu_sl[(y - i) % fu.S].kind) != fu_ant(fu_sl[(y - i - 1u) % fu.S].kind)) { return b == 0u ? 3u : 4u; }
		}
	}
	return want == 0u ? 3u : 4u;
}
static void fu_take(struct fu_slot *sl, uint32_t k, uint32_t ch)
{
	sl->st = 3u; sl->kind = k; sl->pol = fu.ctr ? 0u : fu_cfg.policy; sl->ch = ch; sl->late = 0u; sl->w20 = fu.w20;
	sl->near = !ch && fu_q.dv && (sl->pol == 1u || sl->pol == 4u);   /* (armed by the CPU after the unit before was done: n + 1) */
	sl->sa = sl->sb = sl->ea = sl->eb = 0u;
	fu.nkind[k == 0u ? 0u : k == 1u || k == 3u ? 1u : 2u]++;
}
static void fu_times(struct fu_slot *sl, uint32_t t0) { sl->t0 = t0; sl->tl = t0 + 4u * ((fu.U * fu.est256) >> 8) + 200000u; }
/* unit u's E blocks linked on to unit u + 1's D blocks (slot jn, kind kn); written back to RAM */
static void fu_wlink(uint32_t u, uint32_t jn, uint32_t kn)
{
	const uint32_t j = u % fu.S;
	struct fu_lli *const l = (struct fu_lli *)(void *)(FU_MEM + fu_lo(j, fu_sl[j].kind));
	l[3].llp = FU_BUS(fu_lo(jn, kn) + 32u); l[7].llp = FU_BUS(fu_lo(jn, kn) + 160u);
	FU_DC(&l[3], 32u, 1); FU_DC(&l[7], 32u, 1);
}
/* channel c (DAR: where it writes next) has not come within FU_MARG items of the end of unit u's data: it is in u's
   start stamps, in the unit before's end stamps, or in u's data with FU_MARG items or more to go */
static int fu_safe(uint32_t c, uint32_t u)
{
	const uint32_t d = FU_DR(c ? 0x60u : 0x08u), j = u % fu.S, a = FU_BUS(fu_ao(j)), ap = FU_BUS(fu_ao((u + fu.S - 1u) % fu.S));
	const uint32_t ds = c ? FU_BUS(fu_sb(j) + FU_SOFF) : a + FU_STA, w = c ? 4u : fu_w0(fu_sl[j].kind), s = c ? 32u : 0u;
	return (d >= ds && d <= ds + w * (fu.U - FU_MARG)) || (d >= a + s && d <= a + s + 12u) || (d >= ap + s + 16u && d <= ap + s + 28u);
}
/* the chain one unit longer: unit uz linked to uz - 1 (the one the DMA is on), if uz's slot is free and both channels
   are far enough from the end of uz - 1's data that neither can have fetched its E blocks; the check, the link and
   its write-back with the interrupts off; then both LLPs checked (not 0: no E block fetched with its old end) */
static void fu_link(void)
{
	const uint32_t u = fu.uz - 1u, jn = fu.uz % fu.S;
	struct fu_slot *const st = &fu_sl[u % fu.S], *const sn = &fu_sl[jn];
	if (!fu.chain || fu.uz - fu.ur != 1u || st->late) { return; }
	if (sn->st) { fu.waits++; return; }
	if (fu.climit && fu.crun >= fu.climit) { st->late = 1u; fu.cuts++; return; }   /* (op 10's chain length: the CPU arms the next) */
	const uint32_t k = fu_kind(fu.uz);
	if (fu_prep(jn, k)) { (void)ar_fu_stop(91u, 1u); return; }
	uint32_t ok = 0u, post = 1u;
	const uint32_t m = FU_IRQOFF();
	if (fu_safe(0u, u) && fu_safe(1u, u)) {
		fu_wlink(u, jn, k); ok = 1u;
		if (!(fu.o & 16u)) { post = FU_DR(0x10) != 0u && FU_DR(0x68) != 0u; }
	}
	FU_IRQON(m);
	if (!ok) { st->late = 1u; fu.ends++; return; }
	if (!post) { (void)ar_fu_stop(86u, 1u); return; }
	st->ch |= 2u;
	fu_take(sn, k, 1u); fu_times(sn, st->t0 + ((fu.U * fu.est256) >> 8));
	fu.uz++; fu.links++; fu.crun++;
}
/* program both channels for slot j, kind k (SAR / DAR / LLP / CTL from S0 / S1) and enable them at once */
static int fu_regs(uint32_t j, uint32_t k)
{
	const uint32_t l0 = fu_lo(j, k), l1 = l0 + 128u;
	const struct fu_lli *const a = (const struct fu_lli *)(const void *)(FU_MEM + l0), *const b = (const struct fu_lli *)(const void *)(FU_MEM + l1);
	if (FU_DR(0x3a0) & 3u) { return -16; }
	FU_DW(0x00, a->sar); FU_DW(0x08, a->dar); FU_DW(0x10, FU_BUS(l0)); FU_DW(0x18, a->ctl); FU_DW(0x1c, a->cth);
	FU_DW(0x58, b->sar); FU_DW(0x60, b->dar); FU_DW(0x68, FU_BUS(l1)); FU_DW(0x70, b->ctl); FU_DW(0x74, b->cth);
	return 0;
}
static int fu_arm(uint32_t j, uint32_t k)
{
	if (fu_regs(j, k)) { return -16; }
	FU_DW(0x3a0, 0x0303u);
	return 0;
}
/* both channels' last end-stamp words of slot j written */
static int fu_seen(uint32_t j)
{
	const uint32_t *const a = (const uint32_t *)(const void *)(FU_MEM + fu_ao(j));
	FU_DC(a, FU_STA, 0);
	return ((const volatile uint32_t *)a)[4u + fu.n0 - 1u] != FU_NONE && ((const volatile uint32_t *)a)[12u + fu.n1 - 1u] != FU_NONE;
}
/* mean I^2 + Q^2 of FU_TAIL reads (mode 59's level measure, zs_pow): 16-bit items, or the low / high half of 32-bit ones */
static uint32_t fu_lev(const uint8_t *p, uint32_t w, uint32_t hi)
{
	uint32_t s = 0;
	FU_DC(p, FU_TAIL * w, 0);
	for (uint32_t i = 0; i < FU_TAIL; i++) {
		const uint8_t *const x = p + w * i + (hi ? 2u : 0u);
		const int32_t vi = (int8_t)x[0], vq = (int8_t)x[1];
		s += (uint32_t)(vi * vi + vq * vq);
	}
	return s / FU_TAIL;
}
/* unit ur done (both channels past its E blocks): the stamps (its start stamps were the unit before's E reads when
   chained in; the next unit's are this one's E reads when chained out), its cycles (channel 0: start stamp to the
   next start stamp), with policies 1 / 4 the levels of both antennas over the same FU_TAIL pairs (kind 0: its last
   pairs; 3 / 4: the probe tail, channel 0 the unit's antenna (T0), channel 1 the other (T1)) and d (fu_kind uses it) */
static void fu_done(uint32_t j, struct fu_slot *sl, uint32_t linked)
{
	if (FU_DR(0x2e0) & 3u) { (void)ar_fu_stop(73u, 1u); return; }
	const uint32_t U = fu.U, k = sl->kind, w0 = fu_w0(k);
	const uint32_t *const a = (const uint32_t *)(const void *)(FU_MEM + fu_ao(j));
	FU_DC(a, FU_STA, 0);
	const uint32_t e0 = a[4u + fu.n0 - 1u], e1 = a[12u + fu.n1 - 1u];
	if (!(sl->ch & 1u)) { sl->sa = a[fu.n0 - 1u]; sl->sb = a[8u + fu.n1 - 1u]; }
	sl->ea = a[4]; sl->eb = a[12];
	sl->cyc = 4u * ((e0 + FU_W - sl->sa % FU_W) % FU_W);
	sl->P256 = sl->cyc / U * 256u + ((sl->cyc % U) << 8) / U;
	fu.est256 = (7u * fu.est256 + sl->P256) >> 3;
	if (linked) { struct fu_slot *const sn = &fu_sl[(fu.ur + 1u) % fu.S]; sn->sa = e0; sn->sb = e1; fu_times(sn, sl->t0 + sl->cyc); }
	sl->fl = 0x40u; sl->la = 0; sl->lb = 0;
	if ((sl->pol == 1u || sl->pol == 4u) && (k == 0u || k >= 3u)) {
		const uint8_t *const A = FU_MEM + fu_ao(j) + FU_STA + w0 * (U - FU_TAIL), *const B = FU_MEM + fu_sb(j) + FU_SOFF + 4u * (U - FU_TAIL);
		const uint8_t *const T1 = FU_MEM + fu_sb(j) + fu.TOFF, *const T0 = T1 + 4u * FU_TAIL;
		uint32_t la, lb;
		if (k == 0u) { la = fu_lev(A, 2u, 0u); lb = fu_lev(B, 4u, 1u); }
		else if (k == 3u) { la = fu_lev(T0, 4u, 0u); lb = fu_lev(T1, 4u, 1u); }   /* (e78: A in the low half; e74: B in the high half) */
		else { lb = fu_lev(T0, 4u, 1u); la = fu_lev(T1, 4u, 0u); }
		sl->la = la; sl->lb = lb; fu_q.la = la; fu_q.lb = lb;
		const int32_t d = (fu_db16(la) - fu_gq16(0u)) - (fu_db16(lb) - fu_gq16(1u));
		if (!fu_q.dv) { fu_q.d = d; fu_q.dv = 1u; }
		else { fu_q.d += (d - fu_q.d) >> fu_cfg.avg; }   /* (an arithmetic shift: rounds down) */
	}
	sl->unit = fu.ur++; sl->st = 1u;
}
static void fu_free(void)
{
	for (uint32_t j = 0; j < fu.S; j++) {
		if (fu_sl[j].st == 2u && !FU_ZCBUSY(FU_MEM + fu_sb(j)) && !(fu.split && FU_ZCBUSY(FU_MEM + fu_sb(j) + FU_PIECE))) { fu_sl[j].st = 0; }
	}
}
/* main's loop, top: the oldest unit with the DMA is left to it while main's loop runs (USB, packing). Chained on: done
   when its end stamps are in (a RAM read). The chain's last: polled near its end (mcycle only before), done when both
   channels are off. Meanwhile the unit after it is linked when its slot is free (fu_link). With nothing at the DMA,
   the CPU arms the next unit as soon as its slot is free, with the next one linked to it at once when that slot is
   free too; the sources the policy gives (policy 1: the kind fu_done chose from the last unit done). */
FU_OPT static void fu_qgate(void);
FU_OPT void ar_fu_gate(void)
{
	if (!fu.on) { return; }
	if (fu.quiet) { fu_qgate(); return; }
	if (fu.uz != fu.ur) {
		const uint32_t j = fu.ur % fu.S;
		struct fu_slot *const sl = &fu_sl[j];
		if (fu.uz - fu.ur > 1u) {
			if (!fu_seen(j)) {
				if ((int32_t)(FU_CYC() - sl->tl) > 0) { (void)ar_fu_stop(74u, 1u); }
				return;
			}
			fu_done(j, sl, 1u);
			if (fu.on) { fu_link(); }
			return;
		}
		fu_link();
		if (!fu.on || fu.uz - fu.ur > 1u) { return; }
		const uint32_t te = sl->t0 + ((fu.U * fu.est256) >> 8);
		if ((int32_t)(FU_CYC() - (te - 1500u)) < 0) { return; }
		uint32_t en = 3u;
		for (;;) {
			en = FU_DR(0x3a0) & 3u;
			if (!en || (int32_t)(FU_CYC() - sl->tl) > 0) { break; }
			fu_wait(300u);
		}
		if (en || !fu_seen(j)) { (void)ar_fu_stop(74u, 1u); return; }
		fu_done(j, sl, 0u);
		if (!fu.on) { return; }
	}
	fu_free();
	const uint32_t j = fu.ur % fu.S;
	struct fu_slot *const sl = &fu_sl[j];
	if (sl->st) { fu.full++; return; }
	const uint32_t k = fu_kind(fu.ur);
	if (fu_prep(j, k)) { (void)ar_fu_stop(91u, 1u); return; }
	fu.w20 = FU_BB(0x20c);
	fu_take(sl, k, 0u);
	fu.uz = fu.ur + 1u; fu.crun = 1u;
	struct fu_slot *sn = (struct fu_slot *)0;
	if (fu.chain && !fu_sl[fu.uz % fu.S].st && fu.climit != 1u) {   /* the next one linked to it before the enable: nothing runs */
		const uint32_t jn = fu.uz % fu.S, kn = fu_kind(fu.uz);
		if (fu_prep(jn, kn)) { (void)ar_fu_stop(91u, 1u); return; }
		fu_wlink(fu.ur, jn, kn);
		sn = &fu_sl[jn]; fu_take(sn, kn, 1u); sl->ch |= 2u;
		fu.uz++; fu.links++; fu.crun = 2u;
	}
	if (fu_arm(j, k)) { (void)ar_fu_stop(81u, 1u); return; }
	fu_times(sl, FU_CYC());
	if (sn) { fu_times(sn, sl->t0 + ((fu.U * fu.est256) >> 8)); }
}

/* in place into channel 1's area: word i = channel 0's read i [15:0] | channel 1's read i [31:16] (bytes I Q I Q);
   kind 0: A (16-bit) | B (e74's high half); 1 / 3 (and the counter source): A (16-bit) | A (e78's low half, moved
   up); 2 / 4: B (e74's high half, moved down) | B (high half). np is even (U is a multiple of 32); two pairs a pass. */
FU_OPT static void fu_pack(uint32_t *b, const uint32_t *a32, uint32_t np, uint32_t k)
{
	uint32_t *const e = b + np;
	if (k == 0u) {
		while (b < e) { const uint32_t a = *a32++; b[0] = (a & 0xffffu) | (b[0] & UINT32_C(0xffff0000)); b[1] = (a >> 16) | (b[1] & UINT32_C(0xffff0000)); b += 2; }
	} else if (k == 1u || k == 3u) {
		while (b < e) { const uint32_t a = *a32++; b[0] = (a & 0xffffu) | b[0] << 16; b[1] = (a >> 16) | b[1] << 16; b += 2; }
	} else {
		while (b < e) { b[0] = (a32[0] >> 16) | (b[0] & UINT32_C(0xffff0000)); b[1] = (a32[1] >> 16) | (b[1] & UINT32_C(0xffff0000)); a32 += 2; b += 2; }
	}
}
static void fu_put(uint8_t *h, uint32_t o, uint32_t v, uint32_t n) { for (uint32_t i = 0; i < n; i++) { h[o + i] = (uint8_t)(v >> (8u * i)); } }
/* header, frame header, trailer; the frame's length. sl = 0: an error frame (no payload, the code in the cycles field) */
FU_OPT static uint32_t fu_head(uint8_t *f, const struct fu_slot *sl, uint32_t k, uint32_t fl, uint32_t pk)
{
	uint8_t *const h = f + 18;
	const uint32_t seq = fu.seq++, L = FU_HDR + 4u * k;
	for (uint32_t q = 0; q < FU_HDR; q++) { h[q] = 0; }
	fu_put(h, 0, UINT32_C(0x31504141), 4); fu_put(h, 4, seq, 4); fu_put(h, 8, k, 4);
	fu_put(h, 12, sl ? sl->unit : fu.ur, 4); fu_put(h, 16, sl ? sl->ea : 0u, 4); fu_put(h, 20, sl ? sl->t0 : FU_CYC(), 4);
	h[24] = 61u; h[25] = (uint8_t)fl; h[26] = 1u; h[27] = 16u;
	fu_put(h, 28, sl ? sl->P256 : 0u, 4); fu_put(h, 32, sl ? sl->cyc : fu.err, 4); fu_put(h, 36, sl ? sl->w20 : fu.w20c, 4);
	fu_put(h, 40, sl ? sl->sa : FU_NONE, 4); fu_put(h, 44, sl ? sl->sb : FU_NONE, 4);
	fu_put(h, 48, k, 2); fu_put(h, 50, k, 2);
	if (sl) {
		const uint32_t tl = fu_st(sl->kind) != 0u;
		fu_put(h, 56, sl->la > 0xffffu ? 0xffffu : sl->la, 2); fu_put(h, 58, sl->lb > 0xffffu ? 0xffffu : sl->lb, 2);
		fu_put(h, 60, sl->eb, 4); fu_put(h, 52, sl->q, 4);
		h[64] = (uint8_t)((sl->ch & 3u) | fu.ctr << 2 | tl << 3 | (fu.n1 - 1u) << 4 | (fu.n0 - 1u) << 6);
		h[76] = (uint8_t)((fu.ctr ? 3u : sl->kind == 0u ? 0u : sl->kind == 1u || sl->kind == 3u ? 1u : 2u) | tl << 2 | sl->near << 3 | sl->pol << 4);
	} else { h[76] = (uint8_t)(fu_cfg.policy << 4); }
	h[65] = (uint8_t)(((fu.misa >> 15) & 1u) | ((fu.misa >> 22) & 2u));
	fu_put(h, 66, pk >> 4 > 0xffffu ? 0xffffu : pk >> 4, 2); fu_put(h, 68, sl && sl->q ? sl->u68 : fu.busy, 4); fu_put(h, 72, sl && sl->q ? sl->w72 : fu.full, 4);
	h[77] = 255u;
	f[0] = 0xaa; f[1] = (uint8_t)L; f[2] = (uint8_t)(L >> 8); f[3] = (uint8_t)(L >> 16); f[4] = (uint8_t)(L >> 24);
	const uint32_t fw[3] = {UINT32_C(0x0402075a), seq, UINT32_C(0x12345678)};
	uint8_t x = 0xff;
	for (unsigned q = 0; q < 17; q++) { if (q >= 5) { f[q] = (uint8_t)(fw[(q - 5) >> 2] >> (24 - 8 * ((q - 5) & 3))); } x ^= f[q]; }
	f[17] = x;
	f[18 + L] = 0xbb;
	return 18u + L + 1u;
}
/* the same, written back and queued */
FU_OPT static void fu_send(uint8_t *f, const struct fu_slot *sl, uint32_t k, uint32_t fl, uint32_t pk)
{
	const uint32_t n = fu_head(f, sl, k, fl, pk);
	FU_DC(f, n, 1);
	FU_SEND(f, n);
}
/* one unit's frame: invalidate (the DMA wrote it), pack in place, header, queue */
FU_OPT static void fu_frame(uint32_t j, struct fu_slot *sl)
{
	uint8_t *const f = FU_MEM + fu_sb(j), *const A = FU_MEM + fu_ao(j) + FU_STA;
	uint32_t *const B = (uint32_t *)(void *)(f + FU_SOFF);
	const uint32_t U = fu.U, t0 = FU_CYC();
	FU_DC(A, fu_w0(sl->kind) * U, 0); FU_DC(B, 4u * U, 0);
	fu_pack(B, (const uint32_t *)(const void *)A, U, fu.ctr ? 1u : sl->kind);
	fu_send(f, sl, U, sl->fl, FU_CYC() - t0);
}

/* ---- quiet units (op 10 a 1, not 0x20): nothing but the two channels on the bus while a unit's data are read ----
   The CPU holds main's loop for the whole unit and, while the DMA reads, runs from RAM and its caches only: it packs
   the unit before (not with 0x40) and writes its frame back (not with 0x40 / 0x80), then waits on mcycle. Everything
   else (the USB core's fetch of a frame, which it does in one train at the transfer's start; every USB, DMAC, BB,
   mux and clock register access; host requests, sockets, rf_poll) falls in the gap between two units: the end polled
   in RAM (the stamp words), the unit done, the frames queued for USB, main's loop once, the USB fetch waited out, the
   next unit's LLIs, the arm. */

/* the oldest unit read and not packed: packed in place, its header; written back unless 0x80 (then in the gap) */
FU_OPT static void fu_qpack(void)
{
	const uint32_t j = fu.us % fu.S;
	struct fu_slot *const sl = &fu_sl[j];
	if (sl->st != 1u) { return; }
	uint8_t *const f = FU_MEM + fu_sb(j), *const A = FU_MEM + fu_ao(j) + FU_STA;
	const uint32_t U = fu.U, t0 = FU_CYC();
	FU_DC(A, fu_w0(sl->kind) * U, 0); FU_DC(f + FU_SOFF, 4u * U, 0);
	fu_pack((uint32_t *)(void *)(f + FU_SOFF), (const uint32_t *)(const void *)A, U, fu.ctr ? 1u : sl->kind);
	const uint32_t n = fu_head(f, sl, U, sl->fl, FU_CYC() - t0);
	sl->cl = 0u;
	if (!(fu.o & FU_O_GAPWB)) { FU_DC(f, n, 1); sl->cl = 1u; }
	sl->st = 4u; fu.us++;
}
/* in the gap: the USB queue served (a finished transfer completed, the next one started) and the packed frames queued
   in order, each written back first if it is not yet */
FU_OPT static void fu_qsend(void)
{
	FU_TXPOLL();
	for (uint32_t rep = 0; rep < fu.S; rep++) {
		const uint32_t j = fu.uq % fu.S;
		struct fu_slot *const sl = &fu_sl[j];
		if (sl->st != 4u || FU_TXROOM() < (fu.split ? 3u : 2u)) { break; }
		uint8_t *const f = FU_MEM + fu_sb(j);
		const uint32_t n = 18u + FU_HDR + 4u * fu.U + 1u;
		if (!sl->cl) { FU_DC(f, n, 1); sl->cl = 1u; }
		if (fu.split) { FU_SEND(f, FU_PIECE); FU_SEND(f + FU_PIECE, n - FU_PIECE); }   /* (one host transfer: the first piece ends on a full packet) */
		else { FU_SEND(f, n); }
		sl->st = 2u; fu.uq++;
	}
}
/* before an arm: no USB IN fetch left to come. Done when the IN endpoint is not enabled after the queue was served
   (no transfer left, or none started), or when the transfer in flight is a stream frame whose DMA address has
   reached its end (fetched whole; the host may still be taking it from the FIFO). Otherwise wait: a stream frame
   being fetched (bench 2026-12-16, image 8bc01654: the address was still for over 1000 cycles partway and moved on
   inside the unit in 4901 of 4903 units: the core fetches as the host takes packets), any other transfer until it
   is complete, then the queue served again (a finished transfer completed, the next started) and that one waited
   for in turn. With 0x4000 also a transfer whose address is still for FU_STILL cycles (8bc01654's rule). 1 when
   FU_SETTLE ran out first */
static uint32_t fu_settle(uint32_t *spent)
{
	const uint32_t t0 = FU_CYC();
	uint32_t d = FU_RD(FU_UDIEPDMA1), ts = t0, r = 0;
	for (;;) {
		const uint32_t t = FU_CYC();
		if (t - t0 >= FU_SETTLE) { r = 1u; fu.settles++; break; }
		if (!(FU_RD(FU_UDIEPCTL1) & UINT32_C(0x80000000))) {
			FU_TXPOLL();
			if (!(FU_RD(FU_UDIEPCTL1) & UINT32_C(0x80000000))) { break; }
			d = FU_RD(FU_UDIEPDMA1); ts = FU_CYC();
			continue;
		}
		size_t ln = 0;
		const uint8_t *const p = FU_TXCUR(&ln);
		if (!p || d - FU_PBUS(p) >= ((uint32_t)ln & ~3u)) { break; }   /* (the transfer in flight fetched to its end) */
		if ((fu.o & FU_O_STILL) && t - ts >= FU_STILL) { break; }
		fu_wait(100u);
		const uint32_t d2 = FU_RD(FU_UDIEPDMA1);
		if (d2 != d) { d = d2; ts = FU_CYC(); }
	}
	*spent = FU_CYC() - t0;
	return r;
}
/* split frames, in a unit: the planned window. From the time learnt (the first unit: FU_TW0 after the enable) the IN
   endpoint is read every FU_WSTEP cycles until no transfer is enabled (the piece in flight sent), then the USB queue
   is served once: the next piece starts and the core fetches it (one train, the FIFO empty). Seen at the first read:
   256 cycles earlier next time; else at the read that saw it. Given up FU_WEND cycles before the end polls. Header 72
   [15:0] the window's time after the enable / 16 (0: none), [23:16] the reads */
static void fu_window(struct fu_slot *sl, uint32_t lim)
{
	uint32_t tp = sl->t0 + fu.tw, np = 0;
	if ((int32_t)(tp - lim) >= 0) { return; }
	FU_SPINTO(tp);
	FU_WIN(1);
	for (;;) {
		tp = FU_CYC(); np++;
		if (!(FU_RD(FU_UDIEPCTL1) & UINT32_C(0x80000000))) { FU_TXPOLL(); break; }
		if ((int32_t)(tp + FU_WSTEP - lim) >= 0) { FU_WIN(0); sl->w72 |= (np > 255u ? 255u : np) << 16; return; }
		FU_SPINTO(tp + FU_WSTEP);
	}
	FU_WIN(0);
	const uint32_t w = tp - sl->t0;
	sl->w72 |= (w >> 4 > 0xffffu ? 0xffffu : (w >> 4 ? w >> 4 : 1u)) | (np > 255u ? 255u : np) << 16;
	fu.tw = np == 1u ? (fu.tw >= FU_TWMIN + 256u ? fu.tw - 256u : FU_TWMIN) : w;
}
/* in a unit, after the window (RAM only, as the pack): the next unit's slot prepared (its LLIs, its stamp area, both
   written back and checked) when it is free: for the kind the policy gives now, or with policies 1 / 4 (that unit's
   kind comes from this unit's levels) for every kind they may give; the gap then only checks that it was this slot
   and one of these kinds. Not with 0x40 / 0x80 (no cache work in
   the unit) or op 10 b bit 16 (the gap of image f3fa98c0) */
static void fu_early(void)
{
	fu.pre = 0u;
	if (fu.oldgap || (fu.o & (FU_O_STRICT | FU_O_GAPWB))) { return; }
	fu_free();
	const uint32_t jn = (fu.ur + 1u) % fu.S;
	if (fu_sl[jn].st) { return; }
	const uint32_t p = fu.ctr ? 0u : fu_cfg.policy;
	const uint32_t m = p == 1u ? 0x19u : p == 4u ? 0x18u : 1u << fu_kind(fu.ur + 1u);   /* (1 / 4: every kind the unit's levels may give) */
	for (uint32_t k = 0u; k < FU_KINDS; k++) {
		if (((m >> k) & 1u) && fu_prep(jn, k)) { return; }   /* (prepared again in the gap, which then stops) */
	}
	fu.pre = jn + 1u; fu.prem = m;
}
/* quiet units: the gap's end (the next unit's slot, LLIs, the USB fetch over, the arm), the unit (the pack, split:
   the window, the end), the gap's start (the unit done, frames queued); returns in the gap (op 10 b [15:8] = m > 1:
   after every m-th unit only: main's loop then runs once in m gaps) */
FU_OPT static void fu_qgate(void)
{
	for (;;) {
		fu_free();
		const uint32_t j = fu.ur % fu.S;
		struct fu_slot *const sl = &fu_sl[j];
		if (fu.uz == fu.ur) {
			if (sl->st) { fu.full++; fu_qpack(); fu_qsend(); return; }   /* no free slot: no unit; the USB served */
			const uint32_t tg = FU_CYC(), k = fu_kind(fu.ur);
			const uint32_t ml = fu.tretv ? tg - fu.tret : 0u, mlr = fu.tretv;   /* (main's loop since the gate returned) */
			fu.tretv = 0u;
			if (fu.pre == j + 1u && ((fu.prem >> k) & 1u)) { fu.pres++; }   /* (prepared in the unit before: fu_early) */
			else if (fu_prep(j, k)) { (void)ar_fu_stop(91u, 1u); return; }
			fu.pre = 0u;
			/* the rate word: a host POKE is served in main's loop only, so read after main's loop ran (and at the first
			   unit; image f3fa98c0 and b bit 16: every unit): a BB read (~400 cycles) less in the other gaps */
			if (fu.oldgap || mlr || !fu.w20ok) { fu.w20 = FU_BB(0x20c); fu.w20ok = 1u; }
			fu_take(sl, k, 0u);
			fu.uz = fu.ur + 1u; fu.crun = 1u;
			uint32_t sp;
			const uint32_t ts = FU_CYC(), to = fu_settle(&sp);
			fu.dI = FU_RD(FU_UDIEPDMA1); fu.dO = FU_RD(FU_UDOEPDMA1);
			if (fu_regs(j, k)) { (void)ar_fu_stop(81u, 1u); return; }
			uint32_t t0;
			if (fu.cd) { t0 = FU_ENA(0x0101u); FU_SPINTO(t0 + fu.cd); FU_DW(0x3a0, 0x0202u); }   /* (channel 1 later: op 10 [13:8]) */
			else { t0 = FU_ENA(0x0303u); }
			fu_times(sl, t0);
			const uint32_t p4 = (ts - tg) >> 5, p6 = (t0 - ts - sp) >> 4;
			const uint32_t gap = fu.tendv && t0 - fu.tend < UINT32_C(0xffff0) ? (t0 - fu.tend) >> 4 : 0xffffu;
			sl->q = 1u | (fu.o & FU_O_STRICT ? 2u : 0u) | (fu.o & (FU_O_STRICT | FU_O_GAPWB) ? 4u : 0u) | to << 5 | (fu.lend ? 0u : 64u) |
			        (sp >> 9 > 255u ? 255u : sp >> 9) << 8 | gap << 16 | 128u;
			sl->u68 = (fu.ph1 > 255u ? 255u : fu.ph1) | (fu.ph2 > 255u ? 255u : fu.ph2) << 8 | (p4 > 255u ? 255u : p4) << 16 | (p6 > 255u ? 255u : p6) << 24;
			sl->w72 = (ml >> 8 > 255u ? 255u : ml >> 8) << 24;
			if (!(fu.o & FU_O_STRICT)) { fu_qpack(); }          /* the unit before's frame: RAM only */
		}
		/* the end: mcycle until the time learnt, then the stamp words in RAM every FU_POLL cycles (no estimate yet:
		   from 2000 cycles before the unit's estimated length); split frames: the window first */
		const uint32_t est = (fu.U * fu.est256) >> 8, t0 = sl->t0, lg = fu.lend ? fu.lend : est > 4000u ? est - 2000u : est / 2u;
		if (fu.split) { fu_window(sl, t0 + lg - FU_WEND); }
		fu_early();
		FU_SPINTO(t0 + lg);
		uint32_t np = 0, tp;
		for (;;) {
			tp = FU_CYC();
			if (fu_seen(j)) { break; }
			if ((int32_t)(tp - sl->tl) > 0) { (void)ar_fu_stop(74u, 1u); return; }
			np++;
			FU_SPINTO(tp + FU_POLL);
		}
		/* seen at the first poll: start 2 cycles earlier next time; else at the poll that saw it */
		fu.lend = !np && fu.lend ? fu.lend - 2u : tp - t0;
		for (;;) {
			if (!(FU_DR(0x3a0) & 3u)) { break; }
			if ((int32_t)(FU_CYC() - sl->tl) > 0) { (void)ar_fu_stop(74u, 1u); return; }
		}
		fu.tend = FU_CYC(); fu.tendv = 1u; fu.ph1 = (fu.tend - tp) >> 4;
		if (FU_RD(FU_UDOEPDMA1) != fu.dO) { sl->q |= 8u; }
		if (FU_RD(FU_UDIEPDMA1) != fu.dI) { sl->q |= 16u; }
		fu_done(j, sl, 0u);
		if (!fu.on) { return; }
		if (fu.o & FU_O_STRICT) { fu_qpack(); }
		fu_qsend();
		fu.ph2 = (FU_CYC() - fu.tend) >> 5;
		if (fu.mlp <= 1u || !(++fu.mln % fu.mlp)) { fu.tret = FU_CYC(); fu.tretv = 1u; return; }
	}
}

FU_OPT int ar_fu_service(void)
{
	const uint32_t t_in = FU_CYC();
	fu_free();
	if (!fu.on) {   /* an error stop: one header-only frame (flags 4, the code in its cycles field); quiet: after the frames packed */
		if (fu.quiet && fu.S && fu_sl[fu.uq % fu.S].st == 4u) { fu_qsend(); return 0; }
		if (fu.err && !fu.errsent && fu.S && FU_TXROOM() >= 2u && !FU_ZCBUSY(FU_MEM)) {
			FU_DC(FU_MEM, 128u, 2);
			fu_send(FU_MEM, (const struct fu_slot *)0, 0u, 0x44u, 0u);
			fu.errsent = 1u;
		}
		return 0;
	}
	if (fu.quiet) { return 0; }   /* (quiet: the gate packs and queues, in its own times) */
	for (uint32_t rep = 0; rep < fu.S; rep++) {
		const uint32_t j = fu.us % fu.S;
		struct fu_slot *const sl = &fu_sl[j];
		if (sl->st != 1u) { break; }
		FU_TXPOLL();
		if (FU_TXROOM() < 2u || FU_ZCBUSY(FU_MEM + fu_sb(j))) { break; }
		fu_frame(j, sl);
		sl->st = 2u; fu.us++;
	}
	FU_TXPOLL();
	fu.busy += FU_CYC() - t_in;
	return 0;
}
/* the channels off, the mux and the controller as found; why != 0: an error stop (its frame follows); lower: the
   clock lowered too (every stop but mode 61's own restart and fu_ck_drop, which lowers it itself), after the
   channels are off */
FU_OPT int ar_fu_stop(uint32_t why, unsigned lower)
{
	int r = 0;
	FU_DW(0x3a0, 0x0300u);                                   /* ChEnReg: channels 0 and 1 off */
	for (unsigned w = 0; w < 100000u && (FU_DR(0x3a0) & 3u); w++) { }
	if (FU_DR(0x3a0) & 3u) { r = -5; }
	if (fu.muxset) { FU_MUXW(fu.mux0); fu.muxset = 0; }     /* the handshake mux as found */
	for (uint32_t o = 0x338; o <= 0x358; o += 8) { FU_DW(o, 0xffu); }
	if (!(FU_DR(0x3a0) & 0xffu)) { FU_DW(0x398, 0u); }      /* DmaCfgReg: the controller off, as found */
	if (why) { fu.err = why; fu.errsent = 0; fu.lasterr = why; }
	fu.on = 0; fu.uz = fu.ur;
	if (lower) { (void)fu_ck_lower(); }                      /* (also after a channel that would not stop: stock is the goal) */
	return r;
}
FU_OPT int ar_fu_start(uint32_t tap, uint32_t n)
{
	if (fu.on) { (void)ar_fu_stop(0u, 0u); }
	if (FU_DR(0x3a0) & 0xffu) { return -16; }
	const uint32_t U = (n & 63u) * 32u;
	if (U < 64u || tap || !((n >> 7) & 1u) || ((n >> 6) & 1u) || (n >> 28)) { return -22; }
	{   /* zero-copy frames of the stream before still in the USB queue: let them go first (at most 100 ms) */
		const uint32_t t0 = FU_CYC();
		while (FU_TXROOM() < 4u && FU_CYC() - t0 < 40000000u) { FU_TXPOLL(); }
	}
	const uint32_t lasterr = fu.lasterr;
	{ uint32_t *w = (uint32_t *)(void *)&fu; for (uint32_t i = 0; i < sizeof fu / 4u; i++) { w[i] = 0; } }
	{ uint32_t *w = (uint32_t *)(void *)fu_sl; for (uint32_t i = 0; i < sizeof fu_sl / 4u; i++) { w[i] = 0; } }
	fu.lasterr = lasterr; fu.n = n; fu.U = U;
	fu.o = fu_cfg.opt; fu.n0 = fu_cfg.n0; fu.n1 = fu_cfg.n1; fu.ctr = (fu.o >> 1) & 1u; fu.climit = (fu.o >> 8) & 0xffu;
	fu.AOFF = (FU_SOFF + 4u * U + 32u + 31u) & ~31u; fu.TOFF = (fu.AOFF + FU_STA + 4u * U + 31u) & ~31u; fu.SS = fu.TOFF + 8u * FU_TAIL;
	fu.S = FU_MEMB / (fu.SS + FU_LPS); if (fu.S > 8u) { fu.S = 8u; }
	fu.LOFF = fu.S * fu.SS;
	if (fu.S < 3u) { return -22; }
	fu.chain = !(fu.o & 1u) && fu.S >= 4u && U >= 2u * FU_MARG;   /* (slots: the unit linked, the one at the DMA, two for the USB) */
	fu.quiet = (fu.o & FU_O_NOCHAIN) && !(fu.o & FU_O_LEGACY);
	{ const uint32_t v = (fu.o >> 8) & 0x3fu; fu.cd = !fu.quiet ? 0u : !v ? 4u : v == 63u ? 0u : 4u * v; }   /* (channel 1's delay: 0 = 4 cycles, 63 = none) */
	fu.split = fu.quiet && !(fu.o & FU_O_WHOLE) && 18u + FU_HDR + 4u * U + 1u > FU_PIECE;
	fu.tw = FU_TW0; fu.mlp = fu.quiet ? fu_cfg.mlp : 1u; fu.oldgap = fu_cfg.oldgap;
	FU_DC(FU_MEM, FU_MEMB, 2);                               /* no dirty line may land on the DMA's data */
	fu_lli_build();
	FU_DC(FU_MEM + fu.LOFF, FU_LPS * fu.S, 2);
	if (!fu_lli_ok()) { return -91; }
	fu.w20c = FU_BB(0x20c); fu.w20 = fu.w20c; fu.misa = FU_MISA();
	fu_q.code = FU_BB(0x014) & 0xffffu; fu_q.src = 1u;   /* (the gain codes: the DMA idle) */
	FU_DW(0x398, 1u);                                        /* DmaCfgReg: controller on */
	FU_DW(0x3a0, 0x0300u);
	for (uint32_t o = 0x310; o <= 0x330; o += 8) { FU_DW(o, 0xff00u); FU_DW(o + 0x28u, 0xffu); }   /* Mask*: all; Clear*: all */
	FU_DW(0x40, UINT32_C(1) << 10 | ((fu.o >> 2) & 1u) << 5); FU_DW(0x44, 4u | 8u << 7);             /* channel 0: hardware handshake, request 4 */
	FU_DW(0x98, UINT32_C(1) << 10 | ((fu.o >> 3) & 1u) << 5); FU_DW(0x9c, 4u | 9u << 7 | 1u << 11);   /* channel 1: request 6 */
	fu.mux0 = FU_MUXR(); fu.muxset = 1u; FU_MUXW((fu.mux0 & ~UINT32_C(0xffff)) | UINT32_C(0x0604));   /* UART TX requests 4 / 6 */
	fu.est256 = UINT32_C(40) << 8;
	fu.on = 1u;
	return 0;
}
/* from ar_aa_dms (rf_device.c): op 0 stop, 1 start (a = mode), 2 service; *hd = 1 when this mode took it */
int ar_fu_dms(uint32_t op, uint32_t a, uint32_t b, uint32_t c, int *hd)
{
	if (op == 0u) {
		if (fu.on || (fu.err && !fu.errsent)) { *hd = 1; const int r = fu.on ? ar_fu_stop(0u, 1u) : (fu_ck_lower(), 0); fu.err = 0; fu.errsent = 1u; return r; }
		return 0;
	}
	if (op == 1u && a == 61u) { *hd = 1; return ar_fu_start(b, c); }
	if (op == 1u && fu.on) { (void)ar_fu_stop(0u, 1u); return 0; }
	if (op == 2u && (fu.on || (fu.err && !fu.errsent))) { *hd = 1; return ar_fu_service(); }
	return 0;
}
