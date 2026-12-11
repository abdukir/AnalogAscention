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
    uint64_t tl_dp, tl_acq, tl_slip, tl_drift, tl_nostamp, seq_gaps, lost, tl_head, relevel, unconf, tl_back, tl_pair, tl_early, tl_backw;   // timeline: units searched, acquisitions, slips, drift steps, units without a stamp
    double share_b;                                // the share of the units read on antenna B, over the last 7 ms
    int fade;                                      // a lock that held is gone, for up to 5 s (what ardsp calls a fade)
    double line_us, sync_mhz, blank_mhz, tip_noise_mhz, snr_db;             // levels above the LO; noise on the sync tip (rms, a slot); video SNR from it (dB, white - black over rms)
    uint64_t holes;                                                         // receiver-off holes seen
    uint64_t held_rows;                                                     // rows kept from the field before by the fade hold
    double chroma_noise;                                                    // the colour cells' noise as the smoothing takes it (levels)
    double sc_hz, burst_gain, burst_noise;                                  // subcarrier against the receiver's clock; burst / half the sync height; the burst's noise over its size (rms, a line)
    double amp_a, amp_b; uint64_t units_b;                                  // carrier amplitude per antenna (running), units read from antenna B
    double iq_a[2], iq_b[2], iq_ratio[2], iq_corr[2];                       // the I / Q balance in use per antenna (Q' = Q + a Q + b I); measured: power ratio I / Q, correlation
    double cn_db, cn_db_a, cn_db_b, env_a, env_b, clip_pct; int lev_ok;     // carrier to noise from the envelope's spread (of the antenna read more; each); mean read size; % of reads at a rail; sync and porch at their levels
    double ns_ang, ns_tl, ns_dem, ns_trk, ns_luma, ns_chroma;               // with aaf_set_prof: time spent, ns
} aaf_stats_t;
void aaf_stats(const aaf_t *d, aaf_stats_t *st);

#ifdef __cplusplus
}
#endif
#endif
