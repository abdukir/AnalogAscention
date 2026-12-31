// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// aaf: the lean decoder for the DMA stream of mode 59 (AAD1 level 5: 4032 reads a frame in two units of 2016, antenna
// per unit). One thread, fixed point, no intermediate sample grid at the native rate:
//   reads -> phase (a table look-up per read) -> the reads' places in time (the units' stamps give the stretch total,
//   a search places it only in units that have one) -> frequency on a uniform grid of 24-cycle slots (16.67 MS/s)
//   -> line tracker -> per line one filter pass to 720 luma pixels and one to 180 colour cells -> fields.
// The fields have the layout of ardsp's (rows x 720 luma; rows x 720 chroma: 360 (Cb, Cr) pairs, even rows).
// docs/FAST.md has the design, the proofs and the measurements.
#ifndef AAF_H
#define AAF_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AAF_COLS 780
#define AAF_MAX_FIELD_LINES 320

typedef struct aaf aaf_t;
// Called once per finished field (rows not received keep the last field's).
typedef void (*aaf_field_cb)(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us,
                             int parity, uint64_t field_no);
// The picture settings: the same fields and ranges as ardsp_picture_t (ardsp.h)
typedef struct { int mode, setup, brightness, contrast, saturation, hue, gamma, highlights, white, temp, tint, levelfix; } aaf_picture_t;
// Called once per finished row (the lowest-delay way out): its luma, the colour of its row pair (the even row's), on
// the decoding thread; the pointers are rows of the field's buffers.
typedef void (*aaf_line_cb)(void *user, int row, const uint8_t *luma, const uint8_t *chroma, int pal);

aaf_t *aaf_new(aaf_field_cb cb, void *user);
void aaf_free(aaf_t *d);
// One stream frame as the radio sends it ('AAD1' header of 78 bytes + 4032 reads). 0 = taken, -1 = not a mode 59 frame.
// The frame's memory must stay as it is until the next call of aaf_frame returns (or aaf_free): its second half is
// decoded then, when the next frame's time stamp closes it. Two read buffers used in turn do it; nothing is copied.
int aaf_frame(aaf_t *d, const uint8_t *p, size_t len);
// The pair stream (a prototype: the radio's side is not built yet; the format is this decoder's assumption): both
// antennas read at once. A frame as mode 59's ('AAD1', the same 78-byte header, two units) but byte 24 = AAF_PAIR_MODE,
// byte 26 = G, the radio cycles from one pair to the next (36, 32 or 52), byte 27 = 8, the word at 8 = the pairs in the
// frame (2 N), and each unit N pairs of 4 bytes: A's I, Q then B's I, Q (int8), all on one grid of G cycles; the units'
// stamps (44 / 46, 50 / 54) as mode 59's, r the stamped pair; int16 at 70 / 72 (unit 0) and 74 / 76 (unit 1): chain A's
// and B's gain in 1/16 dB (0 if the radio does not say: both chains taken alike). aaf_frame takes these frames too: the
// two chains are combined into one sample a pair (weights from the 2 x 2 covariance per 8 us block, aaf_pairs.inc) and
// the decoder runs on that stream. Mode 59 frames are decoded as before, byte for byte.
#define AAF_PAIR_MODE 61
// what the pair stream gives the decoder: 0 both combined (default), 1 chain A only, 2 chain B only, 3 the better
// chain per block (selection, for comparisons)
void aaf_set_fusion(aaf_t *d, int mode);
// The radio's pair stream ('AAP1', mr2 HW variant) one unit at a time, for an engine that reads the frames itself:
// n pairs (int8 A I, A Q, B I, B Q each; n a multiple of 16, at most 4096) and the unit's header figures. Returns 0,
// or -1 for a unit not taken. aaf_frame() takes whole 'AAP1' frames the same way.
typedef struct {
    uint32_t seq;          // the frame's number (a gap: frames lost)
    uint32_t t0;           // the radio's cycle count at the unit's start (32 bits)
    uint16_t e90_a;        // channel A's e90 stamp (cycles / 4, 16 bits)
    uint32_t e90_b;        // channel B's (not used yet)
    uint32_t p256;         // cycles a pair x 256 (40: hclk 300; 52: stock)
    uint32_t rate_word;    // BB+0x20c: 0x30000000 = 20.0 MS/s, every read its own native sample (the target); else 22.4 MS/s
    uint8_t flags;         // 4: an error frame
    uint8_t kind;          // header byte 76 [1:0] (fusion-radio): 0 A and B; 1 A on both channels, 2 B on both (each pair two consecutive native samples of one antenna)
    int order, order_conf;  // the channels' order from the end stamps (aa_fusion.c's rule): B's read i after A's i + order; conf 2 sure, 1 likely, 0 none (no stamps)
    uint32_t span;         // header 32: cycles from t0 to the unit's end (n pairs x cycles a pair, and the time the reads stood still)
    uint16_t win;          // header 72 [15:0]: the radio's USB window in the unit (cycles after t0 / 16; 0 none) - the reads after it later by span - n x cycles a pair
} aaf_pair_unit_t;
int aaf_pair_unit(aaf_t *d, const uint8_t *pairs, int n, const aaf_pair_unit_t *u);
void aaf_pair_prepare(aaf_t *d);
// Time per stage, live (AA_PAIR_STAGES): 0 frame entry, 5 line end (fill, colour row, noise reduction, weak stages),
// 7 groups, 8 tracker (sync, levels, the raster without a lock), 9 luma, 10 chroma, 11 field / the caller's callbacks
// (aaf_stage_mark from them), 12 pair fusion (16 of it B's place, 17 the blocks), 13 phases, 14 steps / unwrap, 15 slots,
// 18 B's turn / places / the grid's phase / weak-signal figures, 19 gap fill; mode 59: 1 - 4, 6
#define AAF_STAGES 26
void aaf_stages(aaf_t *d, int on);
int  aaf_stage_mark(aaf_t *d, int stage);                   // from here on the time is the stage's; returns the one before
void aaf_stage_get(const aaf_t *d, double us[AAF_STAGES], uint64_t *frames);   // since aaf_stages: us per stage, frames   // the pair branch's tables now (the phase table, the slots' weights of the 20 MS/s grids), not at the first frames
void aaf_set_picture(aaf_t *d, const aaf_picture_t *p);
void aaf_set_colour(aaf_t *d, int on);
void aaf_set_sharpness(aaf_t *d, int level);          // 0 soft .. 7 (2)
void aaf_set_detail(aaf_t *d, int mode);              // the luma response (the menu's DMA detail): 0, 1 the classic decoder's picture, 2 its Sharpness response as designed (CRISP), 3 flat to the pass edge (tests)
void aaf_set_standard(aaf_t *d, int mode);            // 0 automatic, 1 NTSC, 2 PAL
void aaf_set_prof(aaf_t *d, int on);                  // stage timing (clock calls per unit and line)
void aaf_set_ref(aaf_t *d, int on);                   // 1 = the kernels in plain C (the reference the NEON ones are checked against)
// development: with colour on (NTSC), every second pixel from the filter and the ones between from those
void aaf_set_half(aaf_t *d, int on);
// Colour smoothing (on by default): each cell averaged with its neighbours on the line and, where the colour
// hardly changes, with the fields before. Takes out colour speckle (noise, fine luma detail read as colour).
void aaf_set_csmooth(aaf_t *d, int on);
void aaf_set_line_cb(aaf_t *d, aaf_line_cb cb);
// The filter tables of both standards for a colour and sharpness setting, worked out ahead (50 ms each on a
// Cortex-A55; any thread): the decoder then takes them from a store instead of holding the stream up for it.
void aaf_prepare(int colour, int sharpness, int detail);
// For the engine's hold on the radio, as ardsp gives them (ardsp.h: ardsp_line_timing, ardsp_hole); these three may be
// called from another thread. Line timing: the start of the tracker's last line on the radio's cycle counter (the
// units' stamps, made 64-bit), cycles a line, the line's number in its field (-1: no vertical lock); returns 0 while
// the line lock is not steady, else a count that goes up with every new value. Holes: how many receiver-off holes
// were seen (the radio's measurement step restarting), and for the last one its field line (valid with vertical
// lock) and its place in slots (16.67 million a second; aaf_head: the place decoded up to).
int aaf_line_timing(const aaf_t *d, double *t, double *per, int *field_line, int *pal);
int aaf_hole(const aaf_t *d, float *field_line, int *valid, int *pal, double *pos);
double aaf_head(const aaf_t *d);
// For latency records (the decoding thread only). Inside the line callback: the start of the row's line, a line's
// length and the place decoded up to, in cycles of the radio's clock; returns 0 unknown, 1 a locked line, 2 none.
// aaf_mc64: a 32-bit stamp near the last unit's, on the same 64-bit count (0: no stamp seen yet).
int aaf_row_time(const aaf_t *d, double *start, double *per, double *head);
uint64_t aaf_mc64(const aaf_t *d, uint32_t mc);
// The reads' I / Q balance, per antenna: 0 off, 1 the built-in numbers, 2 (default) they follow what a clean carrier
// shows, slowly and near the built-in ones.
void aaf_set_iqbal(aaf_t *d, int mode);
// the pair stream (alternating): each chain's samples with its own I / Q balance taken off - mode 59's numbers (aaf_set_iqbal's,
// built in and as measured), A's and B's per sample; 0 off (the default), 1 on (aa_fast: on, AA_FAST_PIQ=0 off)
void aaf_set_pair_iqbal(aaf_t *d, int on);
// the pair stream at the default rate: B's antenna path a fraction of a native sample off A's, measured from the
// signal (the steps' alternating part against the frequency) and taken off each step between the chains. Off by default.
void aaf_set_pair_bdelay(aaf_t *d, int on);
// the pair stream at the default rate: the native samples' rates through a 13-tap lowpass, flat to 5 MHz, before
// the slots (a step of one native sample alone lets the FM noise through to 11 MHz). Off by default.
void aaf_set_pair_lowpass(aaf_t *d, int on);
void aaf_set_pair_edges(aaf_t *d, double slots);   /* the pair stream's weak loop: a sync edge counts at most max(slots, its edges' 70 % quantile) off; 0 off (default 1.0, AAF_PFEC) */
// the cost governor's call (aa_fast, before each frame): on, the frame's two-antenna unit is decoded as one chain - the one
// with the better C/N by each chain's own noise (M2M4), not its level - the steps and slots of a kind unit's cost, no B
// delay. A unit the decoder takes as one chain anyway (a chain left out) is not counted. 0: as the decoder chooses.
// (A weak-signal class needs no call: both chains under AAF_GOVW C/N, linear - one chain, the better; off by default.)
void aaf_pair_cheap(aaf_t *d, int on);
// the pair stream at the default rate in two stages on two threads: this one places the reads and turns them into
// steps (the fit, the natives, the steps, the turns); a second thread, on core cpu (-1: any; -2: no thread - the
// second stage called in turn, for the tests), makes the slots from them and everything after (the fill, the
// slots, the line tracker, luma, chroma, the field callbacks - on that thread then). A unit later at most. Off by
// default (cpu < -3). -2: in turn on this thread, as serially (the tests: the split itself); -3: in turn with the lag
// the thread has (the same numbers as threaded: the second stage.s lock, carrier and I / Q balance after the unit two
// before). aaf_pipe_sync: the second stage.s units all done (before settings change from this thread).
void aaf_set_pair_pipeline(aaf_t *d, int cpu);
// mode 59 on two threads (aaf_split.inc): this one up to the slot rows, a second one on core cpu (-1: any;
// -2: none, both in turn - the same picture bit for bit, for the tests) from the line tracker on; every callback comes on
// that thread. packs: units a hand-over (a unit is 136 us; 4), 0: off. start: called on that thread as it starts (its
#define AAF_STALE_PCT 60                          // a field with this many of its lines in holes of the stream is the one before's, not a new one
int aaf_field_holes(const aaf_t *d);               // % of the lines of the field being handed out (in its callback) that lay in holes: the field before's
uint64_t aaf_fresh_fields(const aaf_t *d);         // ... fields handed out so far that were not stale
int aaf_pal_now(const aaf_t *d);
int aaf_picture_now(const aaf_t *d);               // ... on the first stage's thread: 2 line and field lock, 1 lines only, 0 neither
int64_t aaf_split_cpu_ns(const aaf_t *d);          // ... the second thread's CPU time since it started
double aaf_split_cpu_us(aaf_t *d);                 // the second thread's CPU time since the last call, us
// priority). 0: done. aaf_split_sync: the second stage done with all it has.
int aaf_set_split(aaf_t *d, int packs, int cpu, void (*start)(int cpu));
// The scratch of that many threads about to call aaf_frame is put by (aa_work.h); -1: no memory for it.
int aaf_reserve(int threads);
void aaf_split_sync(aaf_t *d);
void aaf_split_stats(const aaf_t *d, uint64_t *packs, uint64_t *waits, uint64_t *naps);
// with it (call this first): a middle stage between the two - the first stage then only combines the chains, takes
// the phases and fits the grid; the middle one makes the native samples, the steps, their turns, the late-read check,
// B's delay, the line anchor, the per-sample combining and the fill; the second the slots and after. Its own thread
// on core cpu when the second stage has one (-1: any core), else in turn (-2, -3: as aaf_set_pair_pipeline's). The
// first stage then takes the second's I / Q balance and carrier after the unit three before (the middle one: two).
// Off by default (cpu < -3). Not with AA_PAIR_BD2 (B's delay on the middle stage).
void aaf_set_pair_mid(aaf_t *d, int cpu);
// the frame about to be given to aaf_frame was read at t_rd_us (CLOCK_MONOTONIC, us; 0 unknown): its units' read ->
// slots done is counted (aaf_stats_t pf_e2e_*: piped units)
void aaf_set_frame_time(aaf_t *d, double t_rd_us);
// a function the second stage's thread calls as it starts, on its core (its priority, say); set before the pipeline
void aaf_set_pair_pipeline_hook(aaf_t *d, void (*start)(int cpu));
// threaded: a stage that finds no unit waits for one up to us microseconds on its core (a bounded spin, no sleep) before
// it sleeps: the unit's hand-on then takes no wake-up (no IPI, no idle exit). 0 (the default): it sleeps at once
void aaf_set_pair_spin(aaf_t *d, int us);
void aaf_pipe_sync(aaf_t *d);
// the second stage's own stage times (aaf_stage_get gives both threads' sums)
void aaf_stage_get_back(const aaf_t *d, double *us);
void aaf_stage_get_mid(const aaf_t *d, double *us);         // (the middle stage's, aaf_set_pair_mid)
// its units over 200 us alone: their stages summed, how many, the fields they ended (with the stage timer on)
void aaf_stage_get_back_slow(const aaf_t *d, double *us, uint64_t *n, uint64_t *fields);
// What goes out while there is no picture (rows and fields at the standard's pace): 0 flat grey, 1 black, 2 the last
// picture as it is.
void aaf_set_colour_gates(aaf_t *d, int lo, int hi, int slo, int shi);   // ... the weak signal's (20, 35) and the strong one's (5, 15) apart
void aaf_set_colour_gate(aaf_t *d, int lo, int hi);  // the colour gate (the classic decoder's dmaw_gate): its thresholds in hundredths, 20 and 35 the default; hi <= lo: off. Off in a new decoder (AAF_CGATE=1 on)
void aaf_set_noise_reduction(aaf_t *d, int on);      // the classic decoder's noise filter over time, on the decoder's own rows (default off, AAF_NR=1 on: the receiver filters in aa_fast.c)
const uint8_t *aaf_nr_table(int rest);                // its rule: 0: the step towards the new value for a difference of -128 .. 127 (index + 128, int8); 1: |difference| 0 .. 31 less that step
                                                      // 2 / 3: the same two for a weak signal (3: |difference| 0 .. 47)
int aaf_nr_strong(const aaf_t *d);                    // inside the line callback: 1 while the row at hand takes the weak signal's table
void aaf_set_nosignal(aaf_t *d, int mode);
void aaf_set_fade_hold(aaf_t *d, int ms);              // the longest fade (ms) through which the last picture's rows stay; 0 (default): off
// an LO move (MHz, the levels' way: vt = LO - f) about to land (field_line: where it is aimed, not relied on): the levels
// and the sync windows move with it where the lines show it, as ardsp's rf_apply (the receiver's carrier placement, AA_PLACE; nothing else calls it)
void aaf_lo_shift(aaf_t *d, double mhz, int field_line);
// the tells read by the decoder line by line: a count bumped (release) after each move is added to the sum (MHz)
void aaf_set_lo_tell(aaf_t *d, const volatile int *gen, const volatile double *sum);
void aaf_set_click_repair(aaf_t *d, int on);         // the click repair of a weak signal (under 15 dB C/N): 1 (default) on, 0 off
void aaf_set_weak(aaf_t *d, int mode);                // the weak-signal stages: 0 never, 1 by the signal (default)
// Sound: the FM sound subcarrier (khz: 6500, 6000 ...; 0 off, the default). The decoder's frequency samples (one a
// read slot, 16.67 MS/s) times the subcarrier's conjugate, summed over blocks of AAF_AU_SLOTS slots (9 bursts,
// 4.86 us: 205 761 blocks a second, complex); fn gets each finished block, in order (blk: the absolute slot count / AAF_AU_SLOTS; it
// starts afresh when the stream does). What turns the blocks into sound (channel filter, squelch, discriminator,
// 48 kHz) is the caller's: the engine gives them to ardsp's reader (dma_audio.inc). Off: nothing of it runs.
#define AAF_AU_SLOTS 81
#define AAF_AU_RATE (400e6 / 24 / AAF_AU_SLOTS)
typedef void (*aaf_audio_fn)(void *ctx, int64_t blk, int32_t re, int32_t im);
void aaf_set_audio(aaf_t *d, int khz, aaf_audio_fn fn, void *ctx);   // (the decoding thread)
// The stream was started again (aaf_frame does it itself when the frame count goes back).
void aaf_restart(aaf_t *d);
void aaf_retune(aaf_t *d);                          // the picture lock afresh (line, vertical, levels), the stream as it is
void aaf_restart_soft(aaf_t *d);                    // the stream starts again a moment after it stopped, the same signal behind it (asked for anew): the picture's rows go on where they were, by the radio's clock in the frames' headers

typedef struct {
    int locked, vlock, pal, colour_locked, weak_stage;      // weak_stage: the weak-signal row filter's stage now (0 off, 1, 2)
    uint64_t frames, units, lines, fields, lock_losses, hsyncs, nosig_fields, restarts, retunes;   // hsyncs: lines whose sync edge was found; fields put out without a picture
    uint64_t tl_dp, tl_acq, tl_slip, tl_drift, tl_drscr, tl_drchk, tl_nostamp, seq_gaps, lost, tl_head, relevel, unconf, tl_back, tl_pair, tl_early, tl_backw;   // timeline: units searched, acquisitions, slips, drift steps, units whose tail was looked at for a drift step, and those of them that asked for the whole unit's check, units without a stamp
    double share_b;                                // the share of the units read on antenna B, over the last 7 ms
    int fade;                                      // a lock that held is gone, for up to 5 s (what ardsp calls a fade)
    double line_us, sync_mhz, blank_mhz, tip_noise_mhz, snr_db;             // levels above the LO; noise on the sync tip (rms, a slot); video SNR from it (dB, white - black over rms)
    uint64_t holes;                                                         // receiver-off holes seen
    uint64_t held_rows;                                                     // rows whose line ran into a fade (the fade hold)
    uint64_t held_filled;                                                   // ... of them made again from this field's rows around them (a short run)
    uint64_t held_px;                                                       // ... their pixels made again or kept from the field before (the fade's columns)
    uint64_t early_fields;                                                  // fields handed out early at a vertical move, rather than late (AAF_FLUID)
    uint64_t kept_rows;                                                     // rows whose picture was gone, shown as the field before left them (AAF_KEEP: for two fields at most)
    uint64_t held_live;                                                     // rows of a fade's run too long to make again, shown as received (AAF_FLUID; else the field before's)
    double fs_tip_hi, fs_tip_mean; uint64_t fs_no, lo_shifts, lo_dropped;                          // the field handed out last: its highest and its mean tracked sync tip over the picture's rows (MHz from the LO, the levels' own track), and a count of the fields with them (the carrier placement: aa_engine.c, AA_PLACE)
    int miss_run, miss_run_line;                                            // the field handed out last (as its callback runs): the most lines in a row whose sync pulse was not found (the fade hold's lines neither count nor break a run), and the field line that run began on (-1: no run, or no vertical lock then); a run still going at the field's end counts in both fields
    double chroma_noise;                                                    // the colour cells' noise as the smoothing takes it (levels)
    double sc_hz, burst_gain, burst_noise;                                  // subcarrier against the receiver's clock; burst / half the sync height; the burst's noise over its size (rms, a line)
    double amp_a, amp_b; uint64_t units_b;                                  // carrier amplitude per antenna (running), units read from antenna B
    double iq_a[2], iq_b[2], iq_ratio[2], iq_corr[2];                       // the I / Q balance in use per antenna (Q' = Q + a Q + b I); measured: power ratio I / Q, correlation
    double cn_db, cn_db_a, cn_db_b, env_a, env_b, clip_pct; int lev_ok;     // carrier to noise from the envelope's spread (of the antenna read more; each); mean read size; % of reads at a rail; sync and porch at their levels
    double ns_ang, ns_tl, ns_dem, ns_trk, ns_luma, ns_chroma;               // with aaf_set_prof: time spent, ns
    // the pair stream (aaf_frame with an AAF_PAIR_MODE frame; 0 otherwise): pairs taken, the combining's last state
    uint64_t pf_units, pf_pairs, pf_blocks, pf_gaps, pf_acq, pf_fallbacks;
    uint64_t pf_slot_skip;               // (slot boundaries passed before a unit's first sample: 0 unless the slots' count is stale)
    uint64_t pf_wbins, pf_wunits;        // (the slots' weight tables: bins made in the units, those units - aaf_pair_prepare's not counted)
    int pf_on, pf_g, pf_fallback, pf_phi, pf_alt, pf_am;   // (alt 2: B after A's read pf_am pairs on)
    uint64_t pf_stamp_units, pf_stamp_checks, pf_stamp_disagree, pf_stamp_off, pf_am_changes, pf_slips, pf_fills, pf_kind_units, pf_nsteps, pf_vsteps, pf_vunwrap, pf_nslots, pf_vslots, pf_psi_exact;   // (the steps / slots made, of them by the NEON kernels 8 / 20 at a time)   // (kind units: one antenna on both channels)                                   // pair frames seen; cycles a pair; single antenna because the pairs are not simultaneous; the grid's native phase (bins)
    double pf_wa, pf_rho, pf_rho_lag, pf_lag_ev, pf_snr_a, pf_snr_b, pf_ns_fuse, pf_ns_dem, pf_psi, pf_drop_share;   // (alternating: B's turn onto A, degrees; the share of blocks with one chain left out)
      // A's share of the weights (|wA|^2 / |w|^2); |rho| at lag 0 and the larger of lags +-1 pair (smoothed); per chain C/N (dB) from the pairs; with aaf_set_prof: ns in the combining and in the pair grid's slots
    // (the default rate: the 22.4 MS/s samples read on the 20-cycle grid) units so decoded; blocks of 64 steps off the
    // unit's grid (reads come late); units whose rest was placed again block by block; the last unit's stamp error (bins)
    uint64_t pf_beat_units, pf_beat_flagged, pf_beat_refits, pf_beat_phase; int pf_beat_dl;   // (pf_beat_phase: the grid's phase moved by a bin)
    uint64_t pf_pipe_spun, pf_pipe_slept;   // (aaf_set_pair_spin: the second stage's waits for a unit ended by the spin / those that slept)
    uint64_t pf_pipe_units, pf_pipe_waits; double pf_pipe_lat_us, pf_pipe_lat_max_us, pf_pipe_back_us, pf_pipe_lat_p99_us, pf_pipe_back_p99_us, pf_pipe_back_max_us;   // (the pipeline: units through the second stage, the first stage's waits for room; enqueued -> done, mean and largest; the second stage's time a unit)
    // (piped: read -> slots done a unit, mean / largest since the start and the last ~5 s window's p99 (aaf_set_frame_time);
    // the second / middle stage's time a unit over the last ~5 s window: mean, p99, largest; units through the middle
    // stage, the first stage's waits for the second's unit three before)
    double pf_e2e_us, pf_e2e_max_us, pf_e2e_p99_us, pf_e2e_wus; uint64_t pf_e2e_n; double pf_back_wus, pf_back_wp99_us, pf_back_wmax_us;
    uint64_t pf_mid_units, pf_mid_waits; double pf_mid_us, pf_mid_p99_us, pf_mid_max_us;
    uint64_t pf_la_units, pf_la_moves; double pf_la_rms;   // (pf_line_anchor: units with a line start's edge measured, units moved whole by native samples; the unit mean's scatter, bins)
    uint64_t pf_ca_moves;                                                   // (pf_colour_anchor: units moved a native sample by their class's bursts)
    uint64_t pf_comb_units;              // (pf_comb: dual units whose worse chain was drawn toward the better)
    uint64_t pf_gap_bursts, pf_beat_split, pf_beat_quick, pf_beat_alias; double pf_bdel; int pf_beat_jump, pf_beat_e2;   // (quick: units the off-grid look passed without the full check)   // (units read in two parts, a USB window between: their number; the last one's wait (cycles, from the header) and its second part's fit (cycles more))   // (alias: second parts placed by the units before's shift, the header's a native sample off)
    uint64_t pf_beat_kweak;              // (kind units whose off-grid check was left out: the envelope's C/N under AAF_KBMC)
    uint64_t pf_gov_units, pf_gov_weak;  // (two-antenna units decoded as one chain: by aaf_pair_cheap (the cost governor), of them by the weak-signal class)
    uint64_t pf_gr_rows, pf_gr_still, pf_gr_moved;   // (gap_row: gap runs in rows drawn; their pixels taken from the row two fields before, from the row above)
    uint64_t pf_tc_wrong, pf_tc_held, pf_tw_rec, pf_tw_top;   // (the pair stream's level check, line_begin: looks that found the signal's top off the lock's sync, window moves held for want of a passed look, windows put back to their start with the lock ended - of them by the look)
    uint64_t wk_lvmove;                  // (the weak level rule: lines on which both levels were moved by more than the lines' noise makes - AAF_WKLF)
    double clip_a, clip_b;               // (the pair stream, AAF_PFENV 2: % of each chain's reads at a rail - clip_pct is the larger; mode 59: both the same as clip_pct)
    uint64_t gap_placed, gap_second, gap_moved;   // (units behind a hole placed by their own stamp; by the one of the unit after them; units whose signal said otherwise by far)
    int agc_ch;                          // (the chain the receiver's gain control takes its read size from: the pair stream's larger one; mode 59 the antenna read now)
    double pf_m2m4_a, pf_m2m4_b;         // (the pair stream: each chain's C/N by M2M4 from the pairs - what cn_db_a / cn_db_b held before AAF_PFENV 2; the envelope's figures there now, as mode 59's)
} aaf_stats_t;
void aaf_stats(const aaf_t *d, aaf_stats_t *st);
// the decoder's health events, a running count: lock losses + re-levels (two loads, any thread - the pair stream's
// automatic choice reads it every 2 ms, aa_fusion.h)
uint64_t aaf_health_events(const aaf_t *d);

#ifdef __cplusplus
}
#endif
#endif
