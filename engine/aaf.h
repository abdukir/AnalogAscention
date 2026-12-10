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
void aaf_set_standard(aaf_t *d, int mode);            // 0 automatic, 1 NTSC, 2 PAL
void aaf_set_prof(aaf_t *d, int on);                  // stage timing (clock calls per unit and line)
void aaf_set_ref(aaf_t *d, int on);                   // 1 = the kernels in plain C (the reference the NEON ones are checked against)
// development: with colour on (NTSC), every second pixel from the filter and the ones between from those
void aaf_set_half(aaf_t *d, int on);
// Colour smoothing (on by default): each cell averaged with its neighbours on the line and, where the colour
// hardly changes, with the fields before. Takes out colour speckle (noise, fine luma detail read as colour).
void aaf_set_csmooth(aaf_t *d, int on);
void aaf_set_line_cb(aaf_t *d, aaf_line_cb cb);
// The reads' I / Q balance, per antenna: 0 off, 1 the built-in numbers, 2 (default) they follow what a clean carrier
// shows, slowly and near the built-in ones.
void aaf_set_iqbal(aaf_t *d, int mode);
// What goes out while there is no picture (rows and fields at the standard's pace): 0 flat grey, 1 black, 2 the last
// picture as it is.
void aaf_set_nosignal(aaf_t *d, int mode);
// The stream was started again (aaf_frame does it itself when the frame count goes back).
void aaf_restart(aaf_t *d);

typedef struct {
    int locked, vlock, pal, colour_locked;
    uint64_t frames, units, lines, fields, lock_losses, hsyncs, nosig_fields, restarts;   // hsyncs: lines whose sync edge was found; fields put out without a picture
    uint64_t tl_dp, tl_acq, tl_slip, tl_drift, tl_nostamp, seq_gaps, lost;   // timeline: units searched, acquisitions, slips, drift steps, units without a stamp
    double line_us, sync_mhz, blank_mhz, tip_noise_mhz, snr_db;             // levels above the LO; noise on the sync tip (rms, a slot); video SNR from it (dB, white - black over rms)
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
