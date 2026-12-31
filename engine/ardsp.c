// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// ardsp.c - streaming analog-video receiver core, v3 (see ardsp.h for the design).
#include "ardsp.h"
#include "aa_latdbg.h"
#include "aa_work.h"
#include <limits.h>
int ardsp_run_debug, ardsp_run_sweep, ardsp_run_dmaw;   // see ardsp.h
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
static int ardsp_bigcap(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_BIGDBG") ? atoi(getenv("ARDSP_BIGDBG")) : 400; return v; }   // (the "big edge error" debug lines: at most this many)
#if defined(__aarch64__) && !defined(ARDSP_SCALAR) && !defined(ARDSP_TRK_SCALAR)
#include <arm_neon.h>
#endif

#define RING 262144               // grid-sample history, power of two: the acquisition's 57 lines + ARDSP_RING_AHEAD
#define RTAIL 8192                // room after the ring so a block can be written in one piece (then copied round)
#define LPV 3                     // phasor average length, video path (raw samples)
#define LPA 5                     // tracking path: mean of the last LPA video angles
#define TMAX 512
#define NFOLD 56

enum { ST_BOOT, ST_SETTLE, ST_ACQ, ST_TRACK };

// DMA wide's native sample (dma_wide.inc): the tap's own 22.4 MS/s, or the matched rate (ardsp_set_dma_native: the
// engine set the radio's ratio word BB+0x20c so that the tap runs at the DMA's read rate, ~16.43 MS/s; AA_DMA_RATE).
// Its period in cycles (float, as V3_NATIVE_CYC below) and its rate in MHz (float and double, as the literals 22.4f / 22.4
// they replace: the default's arithmetic is unchanged). dmaw_mt: matched (dma_wide.inc's own timeline, dmaw_mrec).
static float dmaw_tnf = 125.0f / 7.0f, dmaw_fsf = 22.4f; static double dmaw_fsd = 22.4, dmaw_tnd = 125.0 / 7.0; static int dmaw_mt;

// DMA wide, detail mode 5 (dma_wide.inc dmaw_cmb_t, cmb_line): the line comb's ring (two int16 a grid sample: the
// subcarrier band's envelope against the ring's reference, -32768 without; written by the workers as the samples) and
// the tracker's last lines (per pixel: the envelope, the luma, the chroma, data), made on the first request for mode 5
// and kept
#define CMB_SL 4
struct ardsp_cmb {
    int16_t x[2 * (RING + RTAIL)];
    volatile float cg; volatile double kap;               // (from the plan: the comb path's gain, the subcarrier's turns a grid sample)
    uint64_t id[CMB_SL]; int r0[CMB_SL]; double st[CMB_SL]; float Br[CMB_SL], Bi[CMB_SL];   // (st: the line's first pixel, ring index; Br, Bi: its burst in D)
    float th[4];                                          // (ARDSP_DMAW_CMBT: luma and chroma line differences where the comb fades, IRE)
    float core[3];                                        // (ARDSP_DMAW_CMBC: the comb luma's coring: a floor (IRE), a part of the chroma's size, times its noise)
    float nlev; double qb, qt; uint64_t qf;              // (the comb luma's noise: its lower quartile of |re| + |im|, D units, kept field by field from the share below it)
    uint64_t n_lines, n_comb;                             // (statistics: lines in mode 5, lines with a comb line before)
};
struct ardsp {
    double fs;                                   // grid rate (Hz)
    struct ardsp_cmb *cmb;                       // (DMA wide, detail mode 5: the line comb; NULL until asked for)
    const int16_t *cmb_side;                     // (... a frame decoded off the ring (ardsp_frame_dma): its envelope, for ardsp_push_block)
    int cmb_bur;                                 // (... the comb line turned by the bursts (ARDSP_DMAW_CMBB=1; off by default: no gain on the test pattern, the turn is ~0.03 rad of noise))
    volatile int32_t Ct, Cv;                     // window centres, angle units (65536 = one wrap)
    volatile float unit_mhz;                     // MHz per angle unit (raw rate / 65536)
    float wrap_mhz;                              // one wrap in MHz (= raw sample rate)
    ardsp_smp_t rb[RING + RTAIL];                // the grid samples, interleaved (one stream to write and read; 12 bytes each)
    // (the samples' pc: valid samples of their block so far, the writer's count; pb_end, pb_c: push()'s blocks of 4096)
    int64_t w_n, pb_end; unsigned pb_c;
    int64_t n;
    int state, boot_try; double bc, bs; int64_t bn, settle_until, acq_from, acq_xfrom, acq_wait; double acq_ext;
    // horizontal
    double line_len, Ls, next_sync, avg_line_us; int64_t line_start; int misses, avg_n;
    float T[TMAX], Tv[TMAX]; int TL, TPRE; float cref;
    // levels (MHz, "flipped" domain: sync tip is the highest value)
    double Sc, g; int lev_init, lev_good, lev_bad; float S, B, Bv; int bv_init;
    // vertical
    int field_line, field_parity, pal; uint64_t fields;
    int vbi_run, vbi_fire; int64_t vbi_last; int vlock, vgood, lexp_toggle, vmiss, vmiss_off; float voff, voff2[2]; int vcnt, vswap_wait; int vbig, vbig_off, tdump, noedge; double edge_nom, tip_avg; int tip_n; double ldc, ldc_acc; int ldc_n, ldc_on, hd_pre, pre_skip; volatile int retune_req, nosig_mode; double fr_next; int fr_row; int acq_fail, ne_lines, ne_ok, ne_bad; int prof; int64_t p_track, p_emit, p_push, p_t0; int64_t track_at; int steady, linear; FILE *hlog; double last_err; float ampgate, recgate; int64_t stepdbg; int pixdbg[3]; double r_lo, r_hi, k3_lo, k3_hi; volatile double pub_ls; volatile int pub_fl, pub_tg; double zlead, ztop, yup; int coldbg, colrows; unsigned colbad[72]; volatile double lt_t, lt_per; volatile int lt_fl, lt_n; int holekeep, holemot; int edgedir; int csm; int despeck; uint64_t s_despeck; int sweep, bigdbg, hole_run, hole_new; int64_t hole_t0, hole_last; volatile float hole_fl; volatile double hole_pos; volatile int hole_cnt, hole_valid; int wavdbg, nozone; uint8_t knee[384], knee_inv[256]; int16_t tnr[512]; int tnr_on; uint8_t rowstale[ARDSP_MAX_FIELD_LINES]; float clut_c[64], clut_s[64], clut_black, clut_k8; int clut_on;
    uint32_t wl[5], wl_seen[5]; int wl_hit, wl_hold;   // the source's white extent (frame_v3.inc, ARDSP_OSDWIN): worker counts, the plan's state
    int64_t p_acq, p_fr, p_fcb; int n_acq, n_acqfail, n_boot, n_fr;     // profiler (ARDSP_PROF): the unlocked path
    volatile int pal_out;             // the standard of the lines and fields last handed out (snow: NTSC): what is on screen
    volatile int std_req; int std_force;   // standard: 0 automatic, 1 NTSC, 2 PAL (std_req: set by any thread, taken over by the tracker)
    int rc_last;                                 // the read period of the last frame (frame_v3.inc)
    int odd_d;                                   // (ARDSP_ODDLINE) odd lines of 48-cycle frames: their reads end this much earlier
    double boot_mu, bootchk_mhz; int bootchk, bootchk_done; int hl_flags, vprov;
    int64_t ev_n0; const char *ev_why; double ev_lock; uint64_t ev_f0;   // acquisition timing for the log (ardsp: picture ... after ...)
    // fade flywheel (track_fade): the carrier gone under a lock; the last good levels and template (snapshot)
    int fade, fade_on, fd_n, fd_good; uint32_t fd_hist; int64_t fade_n0, fade_max, fd_acq_from; uint64_t s_fades, s_fade_back;
    int fd_pull, fd_conf, fd_oth; double fd_oth_dp; uint64_t s_fd_pull, s_fd_oth;   // (ARDSP_FADEPULL / ARDSP_FADECONF, see acquire)
    // sync quality (ardsp_stats_t.syncq): the share of the last ~64 voting lines with their sync pulse where the lock says
    float sq, eq; uint64_t sq_n;   // (eq: the share of the last ~64 picture lines whose sync edge was measured in place)
    struct { double Sc, g, line_len, toff, tedge, tip_avg, ldc; float S, B, cref; int TL, TPRE, ok; float T[TMAX]; } fsnap;   // the boot's circular mean; stale-window check (acquire())
    int64_t hole_qt[8]; int hole_qn[8], hole_qk;   // sweep-hole candidates of the frame being planned: start, sampled lines
    int ll_ok; double tmpl_e;                       // line length learnt on the sync edge (since the last lock loss); template error, averaged
    // (a hole in the stream, the DMA plan: grid samples [gap_ps, gap_pe) filled empty after lost frames, published by
    // gap_gen; the tracker coasts it at ll_slow, the lines' spacing averaged over ~16384 lines: see gap_coast)
    volatile unsigned gap_gen; volatile int64_t gap_ps, gap_pe; unsigned gap_seen; int64_t gap_s, gap_e; int gap_have, gapll, gap_rec, gaprec_on;
    double ll_slow, ll_prev; uint64_t ll_slow_n, s_gapll;
    uint64_t s_fallback; const char *lost_why;      // (for the log: fall-backs to the template, reason of the last lock loss)
    int linedbg, blankstale; int hd_mid, mp_quiet, mp_age, mp_mis, mp_prevclear, mp_ever, mp_run, mp_prevp, wd_lines, wd_found; int64_t mp_last, mp_last2, mp_hist[2][2]; int pll_fast, pll_big, pll_age, pll_noedge, tfix, useedge, hd_scan, hump_ok, hump_c; double toff, hd_c0, hd_h0, hd_terr; uint64_t s_edge; double ls_exact, le_exact, tedge, tedge_sum; int tedge_ok, tedge_n; double edge_cur, edge_rel, edge_sum, edge_sq; int edge_cur_ok, edge_rel_ok, edge_n; int vdbg, bad_run, fzA_blank, vrun, vrun_blank, vrun_len, vrun_p, inv_age; int64_t fzA_start, last_fz, fz_fire_line;
    uint8_t field[ARDSP_MAX_FIELD_LINES][ARDSP_COLS];
    uint8_t fieldc[ARDSP_MAX_FIELD_LINES][ARDSP_COLS];   // 360 (Cb, Cr) pairs per row
    uint8_t field2[ARDSP_MAX_FIELD_LINES][ARDSP_COLS]; uint64_t field2_no[ARDSP_MAX_FIELD_LINES]; int hole2;   // (hole_motion's same-parity field: each row as the field two before showed it, and that field's number)
    int16_t fcs[ARDSP_MAX_FIELD_LINES][ARDSP_COLS / 2];  // running chroma per 4-pixel cell (U, V), 1/16 level
    int colour, vsign; float sat, core, hue_c, hue_s, bur_re, bur_im, bur_amp; double burst_us;
    // picture (ardsp_set_picture): asked for by any thread, taken over by the tracker at its next line (pic_apply)
    ardsp_picture_t pic, pic_req; volatile int pic_gen_req; int pic_gen, pic_pal, legacy, knee_kn;
    double black_ire_legacy, hue_legacy, black_g, span_g, setup_ire; float sat_legacy, cg_u, cg_v; double hue_user, burst_cal, wknee; int clut_std;
    // the standard decode's burst lock (burst_lock): loop phase (rad), turn per line, amplitude (projection on the
    // loop), line of the last burst, the line before's burst; burst window (us after the line start) and its envelope
    int bl_on, pal_sw, pal_ph, palcol, benv_n; float pal_vote; double bl_ph, bl_om; float bl_A; uint64_t bl_line; float bl_prev_re, bl_prev_im; uint64_t bl_prev_line;
    float bw0, bw1, benv[20];
    // DMA wide on the timeline (dma_wide.inc; w4live: set by the plan): the native samples a line is miscounted by, from
    // its burst (burst_kq): on (ARDSP_BKQ), this line's (bkq, for line bkq_line), the line before's, the bursts' rest
    // a line against the loop (mean square, rad^2)
    volatile uint64_t s_dmawd;                   // the DMA plan's watchdog: restarts (ardsp_dma_plan_ev; ardsp_stats_t.dma_restarts)
    volatile int w4live, w4cg; int bkq_on, bkq, bkq_prev, bkq_run, bkq_l, bkq_edge, edge_use; uint64_t bkq_line; float bkq_v; double bkq_er;
    // stats / options
    uint64_t s_samples, s_lines, s_hsync, s_coast, s_broad, s_hlost, s_vresync, s_vshift; int last_field_lines;
    int rlev; float rlev_x, rlev_rip;            // low-C/N level estimation (rlev_mean, rlev_on)
    int dbg, fullline; FILE *lf; double hofs, gain, black_ire, pgain; float last_corr, last_vfrac; int last_found;
    double err_sum; int err_n;
    volatile float amp, clip, ripple, rip_fr; float fade_rip;                    // signal level diagnostics (reader thread)
    int vsmooth;                                 // v3 front end: light smoothing of the video path
    float dci, dcq, dcx[2][2], iq_a, iq_b; double iq_r, iq_x; int iqbal; int dc_off; double hic;      // hic: relative extra length of every 16th sample interval                  // running I/Q DC offset (removed before the discriminator)
    ardsp_field_cb fcb; ardsp_line_cb lcb; void *user;
    int8_t tnr8[256];                 // tnr[] for differences -128 .. 127 (index + 128), for the NEON line loop
    int clut_env; float off_u, off_v;  // picture: ARDSP_CLUT=1 (the level table always); the Cb / Cr offsets (pic_apply)
    // reception options (research/reception): while weak (lowsnr_now, the plan's v3_rx_weak()) a stronger noise filter
    // (ARDSP_NRAUTO, or the weak-signal assist); below ARDSP_RXCN dB of C/N the speck filter (ARDSP_SPRK = its margin; not
    // recommended)
    int16_t tnr_s[512]; int8_t tnr8_s[256]; int nrauto, sprk; float rip_on;
    // weak-signal assist (menu; 1 = AUTO), fade hold (ms; plan: amp_ref, hold_us; tracker: lost_n = where the lock was
    // lost, the hold after it), counters
    volatile int weak_assist, weak_active, hold_ms; int lowsnr, cglow; volatile int lowsnr_now; float amp_ref; double hold_us; uint64_t held_frames; int64_t lost_n; int hold_fields;
    // receive filter / LO moves (ardsp_set_rxfilter): the request (any thread: generation, narrow, shift); taken over by
    // the tracker (rf_done = the generation in force; rf_seq odd while it moves the levels, for the plan's snapshot);
    // the tracker's search for the moment (rf_seen: a request is being looked for, rf_cnt: lines on the new level in a
    // row, rf_old: on the old one since field line 19, rf_lines: lines since, rf_pass / rf_need: passages of field line
    // 19, rf_n0: sample at the request when not tracking); narrow: the profile in force (the plan reads it)
    volatile int rf_gen, rf_narrow_req, rf_done, rf_seq; volatile double rf_dmhz; volatile int narrow;
    // (ardsp_set_rxfilter_at: the sweep hole the radio takes the change at, by its count; its place in the stream once
    // the plan has seen it, -1 before)
    volatile int rf_hole_want, rf_at_rd; volatile int64_t rf_hole_at;   // (rf_at_rd: rf_hole_at is where the plan saw the new filter's reads start)
    volatile int rf_line_want;                                           // (ardsp_set_rxfilter_line: field line + 1 the change is taken at, 0 = none)
    int nprof, ncol, nosdc, nosde; float ncore, nsat, ncoh, nhue;               // (the narrow filter's chroma profile: see ardsp_new)
    int ncol_low; float ncol_rip_on, ncol_rip_off;                              // (the narrow filter's colour killed below ARDSP_NCOL_CN: see ardsp_new)
    int rf_seen, rf_cnt, rf_old, rf_lines, rf_pass, rf_need; int64_t rf_n0; uint64_t rf_moves; const char *rf_how;
    int64_t rf_at_n; int rf_pull;   // (the sample count at the last filter change; ARDSP_RFPULL, see acquire)
    volatile float amp_ch[2];                    // mean amplitude per receive chain (plan, every other stream line)
    // the weak-signal decoder's parts as the receiver's menu sets them (ardsp_set_weak_decoder; -1 = the built-in
    // default or the ARDSP_ variable): ws_cr click repair (0 the older rule, only with the assist; 3 the median rule),
    // ws_lowsync (0 narrow filter only, 1 both filters)
    volatile int ws_cr, ws_lowsync;
};

static inline int64_t prof_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec; }
static float CL[1024];            // cos table, 1024 steps per turn
static uint8_t gamma_lut[1024];

#define NL "\n"
static inline int R(int64_t i) { return (int)(i & (RING - 1)); }
// mean of the valid vt in [a, b) (MHz), their count in *cnt: summed in the ring's integer units (exact; the windows
// are a few samples, at most a line)
static inline int32_t wsum(const ardsp_t *d, int64_t a, int64_t b, int *cnt) {   // (the samples with data in [a, b): their count, the sum of their vt)
    int32_t s = 0; int c = 0;
    const int r0 = R(a);
    if (b > a && r0 + (b - a) <= RING) {                                    // (no wrap: one pointer)
        const ardsp_smp_t *const p = d->rb + r0; const int n = (int)(b - a); int k = 0;
#if defined(__aarch64__) && !defined(ARDSP_SCALAR) && !defined(ARDSP_TRK_SCALAR)
        if (n >= 4) {                                                       // (four a time: ld3 of (vt | vv), (cu | cv), (ok | pc))
            int32x4_t vs = vdupq_n_s32(0), vc = vdupq_n_s32(0); const uint32x4_t okb = vdupq_n_u32(0xffffu);
            for (; k + 4 <= n; k += 4) {
                const uint32x4x3_t w = vld3q_u32((const uint32_t *)(const void *)(p + k));
                const int32x4_t m = vreinterpretq_s32_u32(vtstq_u32(w.val[2], okb));
                vs = vaddq_s32(vs, vandq_s32(vshrq_n_s32(vshlq_n_s32(vreinterpretq_s32_u32(w.val[0]), 16), 16), m)); vc = vsubq_s32(vc, m);
            }
            s = vaddvq_s32(vs); c = vaddvq_s32(vc);
        }
#endif
        for (; k < n; k++) { const int v = p[k].ok != 0; s += v ? p[k].vt : 0; c += v; }
    } else for (int64_t k = a; k < b; k++) { const ardsp_smp_t *p = &d->rb[R(k)]; if (p->ok) { s += p->vt; c++; } }
    *cnt = c;
    return s;
}
static inline double wmean(const ardsp_t *d, int64_t a, int64_t b, int *cnt) {
    const int32_t s = wsum(d, a, b, cnt); const int c = *cnt;
    return c ? (double)s / ((double)ARDSP_KV * c) : 0;
}
static inline double wrapdiff(const ardsp_t *d, double x) { return x - d->wrap_mhz * floor(x / d->wrap_mhz + 0.5); }
// the sync tip level where this line's is expected: the lock's (Sc) plus the line's own offset (ldc: the picture's DC
// wander on a transmitter without a clamp, see line_dc() in track())
static inline double sc_line(const ardsp_t *d) { return d->Sc + d->ldc; }
// wrap-invariant mean of vt over [a, b): the angle of the summed phasors
static double circ_mean(const ardsp_t *d, int64_t a, int64_t b, int *cnt) {
    float sc = 0, ss = 0, k = 1024.0f / d->wrap_mhz; int c = 0;
    for (int64_t i = a; i < b; i++) {
        int r = R(i); if (!d->rb[r].ok) continue;
        int ix = (int)lrintf(ardsp_vt(&d->rb[r]) * k) & 1023;
        sc += CL[ix]; ss += CL[(ix - 256) & 1023]; c++;
    }
    *cnt = c;
    return c ? atan2((double)ss, (double)sc) / (2 * M_PI) * d->wrap_mhz : 0;
}
static double vmean(const ardsp_t *d, int64_t a, int64_t b, int *cnt) {     // linear mean of vv (video window)
    double s = 0; int c = 0;
    for (int64_t i = a; i < b; i++) { int r = R(i); if (d->rb[r].ok) { s += ardsp_vv(&d->rb[r]); c++; } }
    *cnt = c;
    return c ? s / c : 0;
}
// Level estimation at low C/N (ARDSP_RLEV; see rlev_on()): the mean of the valid samples (vt, or vv) of [a, b) that lie
// within +-x of the level expected there (ref). Near the FM threshold a step's phase noise carries it past the end of
// its frequency range now and then, and it comes out one alias (7.47 or 11.2 MHz) away: on the back porch, whose
// blanking level sits 1.7 MHz under the picture range's top, often (the colour burst's peaks are closer still). Those
// steps pulled the plain mean of the porch whitewards: at 6 dB of C/N by 1.2 MHz (25 IRE), and with it the black
// level of every line and the sync height (40 IRE read 6 % high) - a picture far too dark, its blacks clipped. Returns
// the plain mean when fewer than half the samples are near ref (the level has really moved: an LO step, a new scene's
// carrier offset) or there are none; *cnt counts all valid samples, as vmean / circ_mean do.
static double rlev_mean(const ardsp_t *d, int64_t a, int64_t b, double ref, double x, int vv, int *cnt) {
    double s = 0, si = 0; int c = 0, ci = 0;
    for (int64_t i = a; i < b; i++) {
        const int r = R(i); if (!d->rb[r].ok) continue;
        const double v = vv ? ardsp_vv(&d->rb[r]) : ardsp_vt(&d->rb[r]);
        s += v; c++;
        if (v >= ref - x && v <= ref + x) { si += v; ci++; }
    }
    *cnt = c;
    return 2 * ci >= c && ci ? si / ci : c ? s / c : 0;
}
static inline int rlev_on(const ardsp_t *d) { return d->lev_init && d->g > 0.5 && (d->rlev == 1 || (d->rlev == 2 && d->ripple > d->rlev_rip)); }

// angle of (x, y) in units of 1/65536 turn, [-32768, 32768)
static inline int32_t atan2_u(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y), mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0) return 0;
    float a = mn / mx, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0) r = 3.14159274f - r;
    if (y < 0) r = -r;
    return (int32_t)(r * (32768.0f / 3.14159274f));
}

// ---------------------------------------------------------------- picture settings and the colour reference
// The picture settings in force (ardsp_set_picture): the luma curve knee[] (from the line's linear value, 0 = black and
// 255 = white, to the output byte; knee_inv[] is its inverse for the colour table), the black level and the white in
// sync heights, the colour gains and the hue. Run by the tracker when a new setting came in or the standard changed
// (and once at the start). LEGACY with no adjustments gives exactly the tables and numbers of version 0.1.0.
static void pic_apply(ardsp_t *d) {
    const ardsp_picture_t *p = &d->pic;
    const int legacy = p->mode == ARDSP_PIC_LEGACY;
#define CLAMP_(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
    const int ub = CLAMP_(p->brightness, -100, 100), uc = CLAMP_(p->contrast, 0, 300), us_ = CLAMP_(p->saturation, 0, 400);
    const int uh = CLAMP_(p->hue, -180, 180), ug = p->gamma <= 0 ? 100 : CLAMP_(p->gamma, 30, 300), hl = CLAMP_(p->highlights, 0, 2);
    const int uw = p->white <= 0 ? 100 : CLAMP_(p->white, 50, 150), ut = CLAMP_(p->temp, -50, 50), un = CLAMP_(p->tint, -50, 50);
    const int ust = p->setup == -1 ? -1 : CLAMP_(p->setup, -100, 200);
#undef CLAMP_
    const int neutral_y = !ub && uc == 100 && ug == 100 && uw == 100, neutral_c = us_ == 100 && uc == 100 && uw == 100;
    const double con = uc / 100.0, sat = us_ / 100.0, ge = 100.0 / ug;
    // black (the setup) and the White level: the table's input is the line's value from black (0) to 100 IRE (255);
    // White level W takes W IRE to 255 instead (kw = (100 - setup) / (W - setup)), the highlights rolling off above it
    const double setup = ust < 0 ? (d->pal ? 0.0 : 7.5) : ust / 10.0, kw = (100.0 - setup) / (uw - setup);
    d->legacy = legacy;
    // Luma table: y = the line's linear value, 0 = black, 255 = white (100 IRE / 700 mV), up to 383 (150 %).
    // Highlights. The standard puts white at 100 IRE; FPV signals go above it: cameras' highlights at 105 - 110 IRE,
    // the flight controller's OSD lettering at 120 IRE (its chip's brightest white level; 120 - 121 IRE measured on the
    // recordings). Cut at 100 IRE all of that is one white; so by default the curve is straight up to K and then rolls
    // off towards 255 (K + (255 - K)(1 - e^-((y - K) / (255 - K))), the slope continuous at K), with K = 255 - 10 e =
    // 227.8 (89 IRE with setup): 100 IRE at 245, 110 IRE at 251, 120 IRE at 254 - white close to the top, the
    // super-whites still apart, as studio coding keeps headroom above 100 IRE. 0: straight, cut at 100 IRE; 2: K = 180,
    // 100 IRE at 227. ARDSP_WKNEE sets K by hand. LEGACY: 0.1.0's knee (from 160, ARDSP_KNEE).
    // Then gamma (y^(100/g) between black and white), contrast (a gain around black) and brightness (an offset).
    static const double kk[3] = {255.0, 255.0 - 10.0 * 2.718281828459045, 180.0};
    const double wk = d->wknee > 0 ? d->wknee : kk[hl];
    for (int y = 0; y < 384; y++) {
        const double yw = uw == 100 ? (double)y : y * kw;
        double o = legacy ? (d->knee_kn && yw > 160 ? 160.0 + 75.0 * tanh((yw - 160) / 75.0) : yw)
                          : yw <= wk || wk >= 255 ? yw : wk + (255.0 - wk) * (1.0 - exp(-(yw - wk) / (255.0 - wk)));
        if (legacy && neutral_y) { d->knee[y] = (uint8_t)(o > 255 ? 255 : o + 0.5); continue; }   // (exactly 0.1.0's table)
        if (ug != 100) o = 255.0 * pow((o > 255 ? 255 : o) / 255.0, ge);
        o = o * con + ub;
        d->knee[y] = (uint8_t)(o < 0 ? 0 : o > 255 ? 255 : o + 0.5);
    }
    for (int o = 0, y = 0; o < 256; o++) { while (y < 383 && d->knee[y] < o) y++; d->knee_inv[o] = (uint8_t)(y > 255 ? 255 : y); }
    d->clut_k8 = 0;                                              // (the colour table, if used, is made again for the new curve)
    // black and white. Sync = 40 IRE (NTSC) / 300 mV (PAL); white is 100 IRE / 700 mV above blanking, so 2.5 / 2.33 sync
    // heights; black is blanking plus the setup (NTSC-M: 7.5 IRE, SMPTE 170M; NTSC-J and PAL: none), and the luma
    // between black and white is spread over 0..255 (full range, as the display plane is set up)
    const double wg = d->pal ? 7.0 / 3.0 : 2.5;
    if (legacy) { d->black_ire = d->black_ire_legacy; d->setup_ire = d->black_ire_legacy; }
    else { d->black_g = setup / 100.0 * wg; d->span_g = wg - d->black_g; d->setup_ire = setup; }
    // colour
    if (legacy) {
        d->sat = neutral_c ? d->sat_legacy : (float)(d->sat_legacy * sat * con);
        const double hue = (d->hue_legacy + uh) * M_PI / 180; d->hue_c = (float)cos(hue); d->hue_s = (float)sin(hue);
    } else {
        // chroma / burst times the burst's amplitude in % of white (20 IRE; 150 of 700 mV) is U and V in % of white
        // (scaled like the luma when there is setup: SMPTE 170M scales the whole signal above it by 0.925, not the
        // burst); then Cb = (B - Y) / 1.772 and Cr = (R - Y) / 1.402 at 255 per 100 %, with U = 0.492111 (B - Y),
        // V = 0.877283 (R - Y). The burst is -U: hence the signs.
        double cg = (d->pal ? 150.0 / 7.0 : 20.0) * 255.0 / (100.0 - setup) * sat * con;
        if (uw != 100) cg *= kw;                                     // (the White level scales the colour with the luma)
        d->cg_u = (float)(-cg / (1.772 * 0.492111)); d->cg_v = (float)(-cg / (1.402 * 0.877283));
        // (PAL: phase errors cancel between the lines, they only cost a little saturation: no hue, no calibration)
        d->hue_user = d->pal ? 0.0 : (uh + d->burst_cal) * M_PI / 180;
    }
    // Colour temperature and tint: offsets of Cb and Cr (levels, 255 per 100 %) added to every colour cell, as the
    // decoder chips' Cb / Cr offset registers do (so dark areas take the tint too; colour OFF and the colour killer
    // stay neutral). Directions from a white point shift in RGB: blue up and red down (cooler) is Cb : Cr =
    // 0.67 : -0.58, green down (magenta) 0.33 : 0.42. Per-line constants.
    d->off_u = 0.30f * (float)ut + 0.20f * (float)un; d->off_v = -0.26f * (float)ut + 0.25f * (float)un;
    // the level table (docs/COLOUR.md): on by the setting, or for every picture with ARDSP_CLUT=1
    d->clut_std = d->clut_env || p->levelfix != 0;
}

// DMA wide on the timeline: the native samples (k) this line's picture is miscounted by, told by its burst. The
// timeline (dma_tl4.c) can lose count where the radio's CPU takes bus slots in bursts (once or twice a field), and the
// frame stamps put it right only one or two frames later (dma_wide.inc): 4 - 10 lines with the picture k x 44.6 ns
// early or late and its chroma turned by k dn, dn = 2 pi fsc / 22.4 MHz = 1.004 rad (58 degrees), up to 3 dn. On the
// box at 33 - 36 dB C/N that was the "rainbow": bands of false colour, and the burst loop pulled off by them (its
// amplitude down, the colour killer on: walls and a green chair grey for 50 lines and more). Against the loop's
// prediction a burst lies within 0.1 - 0.2 rad of a whole k dn on a usable signal (zi43_w4 recording: 0.2 rad rms with
// steps of 1.0, 1.9, 2.9 rad at the stamps' corrections, one native sample each), so: k = the nearest whole number,
// taken where the burst lies within 0.35 rad of it (or within 0.75 of the line before's k, which is kept), |k| <= 3,
// for 20 lines at most; and only while the bursts' distance to the nearest k dn stays under 0.2 rad rms (otherwise
// k = 0, as before). The line's colour reference is turned by k dn (burst_lock), the loop follows e - k dn, the picture
// is taken k native samples earlier (emit_line_body), and the chroma is not averaged with the line before where that
// line's k differs. NTSC, the STANDARD decode only (PAL's burst swings 90 degrees line to line). The same lines' luma,
// k x 0.6 px aside (measured live: -1 +0.6, -2 +1.2, -3 +1.9 px), was the owner's "small horizontal lines when the
// camera pans" and the rows of dots on stills (14 % of the lines of a live 36 dB recording more than 0.7 px off the
// field before, 5 % with this). ARDSP_BKQ=0: off. Before the luma, from the burst's own samples; keeps k for burst_lock (bkq_line), returns the
// picture's k (below).
#define BKQ_DN (2.0 * M_PI * 3.579545 / 22.4)
static int burst_kq(ardsp_t *d, int64_t a, double us, int synced) {
    const uint64_t n = d->s_lines;
    int k = d->bkq; d->bkq_prev = d->bkq;
    if (!d->bl_on || n - d->bl_line > 60) k = 0;
    else {
        double sr = 0, si = 0; int bc = 0;
        for (int64_t q = a + (int64_t)(d->bw0 * us), qe = a + (int64_t)(d->bw1 * us); q < qe; q++) {
            const int r = R(q); if (d->rb[r].ok) { sr += ardsp_cu(&d->rb[r]); si += ardsp_cv(&d->rb[r]); bc++; }
        }
        if (bc >= 6 && synced) {
            const float br = (float)(sr / bc), bi = (float)(si / bc), am = sqrtf(br * br + bi * bi);
            if (am > 0.5f * d->bur_amp) {
                const double e = remainder(atan2(bi, br) - (d->bl_ph + d->bl_om * (double)(n - d->bl_line)), 2 * M_PI);
                int kn; double rn, rk;
                if (dmaw_mt) {   // (the matched native rate: dn = 2 pi fsc / fs, 1.37 rad at 16.43 MS/s, so |k| <= 2 is unique)
                    const double dn = 2.0 * M_PI * 3.579545 / dmaw_fsd; const int km = (int)(M_PI / dn);
                    kn = (int)lrint(e / dn); kn = kn < -km ? -km : kn > km ? km : kn;
                    rn = e - kn * dn; rk = e - k * dn;
                } else {
                    kn = (int)lrint(e / BKQ_DN); kn = kn < -3 ? -3 : kn > 3 ? 3 : kn;
                    rn = e - kn * BKQ_DN; rk = e - k * BKQ_DN;
                }
                if (kn != k && (fabs(rn) < 0.35 || fabs(rk) > 0.75)) k = kn;
                const float r2 = (float)(rn * rn);
                d->bkq_v += 0.02f * ((r2 < 1.0f ? r2 : 1.0f) - d->bkq_v);
            }
        }
    }
    if (d->bkq_v >= 0.04f) k = 0;
    // (a k held for 20 lines is no miscount the stamps will put right: the count has moved for good, or was put right
    // after the loop had settled on the wrong one. The loop takes it as its phase, k is 0 from here)
    d->bkq_run = k && k == d->bkq_prev ? d->bkq_run + 1 : 0;
    if (d->bkq_run >= 20) { if (dmaw_mt) d->bl_ph = remainder(d->bl_ph + k * (2.0 * M_PI * 3.579545 / dmaw_fsd), 2 * M_PI); else d->bl_ph = remainder(d->bl_ph + k * BKQ_DN, 2 * M_PI); k = 0; d->bkq_run = 0; }
    d->bkq = k; d->bkq_line = n;
    // (the picture's k: k and k -+ 6 turn the burst alike to 0.26 rad (6 dn = 2 pi + 0.26), so a k 4 or more from the
    // line before's picture k is taken for its twin on the other side. Live at 36 dB the count went -1, -2, -3, -4,
    // and -4 reads as +2: the picture moved 3.7 px the wrong way. The colour takes k as it is: the same turn)
    int kl = k;
    // (the twin by the line's sync edge, where it was measured: a count k natives off moves the edge by ~0.85 k natives
    // against the loop (live36_fix: -0.09 - 0.317 k grid samples at 8.4 MS/s, sd 0.13 - 0.17), and the twins lie 6
    // natives apart (2.25 samples). Taken from the line before's picture k instead, the rule above chained: a k of 3 at
    // the first line after the sweep step made the next lines' -3 / -2 into +3 / +4, the top lines of the picture 3.5
    // px aside in ~8 % of the fields. k itself is kept unless the edge is clearly off it (1.5 natives) and on its twin
    // (within 1): a line where the count fix lands mid-line reads its end's edge. ARDSP_BKQ_EDGE=0: the rule above)
    if (dmaw_mt) { }                                               // (the matched rate: |k| <= 2, no twin)
    else if (d->bkq_edge && synced && d->edge_use && !d->fullline) {
        const double D = 0.85 * (125.0 / 7.0 / 400.0) * us, e = d->last_err;
        if (k == 0 && fabs(e - d->bkq_er) < 2.0 * D) d->bkq_er += 0.02 * (e - d->bkq_er);   // (the edge's own place on a right count)
        const double ek = fabs(e - (d->bkq_er - k * D));
        if (k && ek > 1.5 * D)                                     // (k 0: no twin taken, as before - nor in noise)
            for (int c = k - 6; c <= k + 6; c += 12) if (abs(c) <= 6 && fabs(e - (d->bkq_er - c * D)) < 1.0 * D) kl = c;
    } else if (k && abs(k - d->bkq_l) >= 4) { const int ka = k - (k > 0 ? 6 : -6); if (abs(ka) <= 4) kl = ka; }
    d->bkq_l = kl;
    return kl;
}

// The standard decode's colour reference for this line (a = line start, us = samples per microsecond). The burst is
// measured on its plateau (the window follows the burst's envelope, learnt from the signal) and followed by a
// second-order loop: phase and the turn per line. Against the receiver's clock the camera's subcarrier is never
// exactly 3.579545 MHz (two crystals, some ppm each: 20 ppm turns the burst by 1.6 degrees a line), and a plain mean over
// lines, as LEGACY has it, lags behind such a turning burst (40 - 70 degrees with the camera of the recordings, its
// length cut to 0.45 - 0.6). The loop has no lag for any steady turn. Amplitude: the bursts projected on the loop's
// phase, averaged (automatic colour control). PAL: the burst lies 45 degrees to one side of -U or the other (the V
// switch): the side gives the line's switch, the loop follows the axis. Returns 1 when the line can have colour, with
// the reference's phasor scaled by 1 / amplitude in *kr, *ki (hue applied), as the LEGACY path makes them, for the
// picture's middle (pic_mid_us after the line start), and in *dk the turn over a quarter of the picture (pic_w_us wide).
static int burst_lock(ardsp_t *d, int64_t a, double us, int synced, double pic_mid_us, double pic_w_us, float *kr, float *ki, float *dk) {
    double sr = 0, si = 0; int bc = 0;
    // (no burst taken for 600 lines although the loop had one: the learnt window may be the cause - back to the
    // default window, from which the envelope is learnt again)
    if (d->bl_on && d->s_lines - d->bl_line > 600 && (d->bw0 != 5.75f || d->bw1 != 7.1f)) { d->bw0 = 5.75f; d->bw1 = 7.1f; d->benv_n = 0; }
    for (int64_t k = a + (int64_t)(d->bw0 * us), ke = a + (int64_t)(d->bw1 * us); k < ke; k++) {
        const int r = R(k); if (d->rb[r].ok) { sr += ardsp_cu(&d->rb[r]); si += ardsp_cv(&d->rb[r]); bc++; }
    }
    // PAL: the burst beside the radio's line pause. With 48 cycles a read (hold B, PER LINE) and the 730-cycle lattice
    // a PAL line leaves 50 cycles over, and the pause runs a lattice step longer: by the timing of NTSC's and the
    // old image's pauses (stamps of E1, X1) to about 6.5 us after the sync edge. The window (5.75 .. 7.1 us, and the
    // learnt one) then has fewer than 6 samples on every line, no burst is ever taken, and the killer keeps the
    // picture black and white for good, although 6.5 .. 7.85 us of the burst are there. So, when the window comes
    // short, the valid samples of the burst's whole extent count instead (enough up to a pause ending at 7.0 us).
    if ((d->palcol & 2) && d->pal && bc < 6) {
        sr = si = 0; bc = 0;
        for (int64_t k = a + (int64_t)(5.9 * us), ke = a + (int64_t)(7.7 * us); k < ke; k++) {
            const int r = R(k); if (d->rb[r].ok) { sr += ardsp_cu(&d->rb[r]); si += ardsp_cv(&d->rb[r]); bc++; }
        }
    }
    const uint64_t n = d->s_lines;
    // PAL: the V switch is a flip-flop, inverted every line (pal_ph: its phase against the line count). The burst only
    // votes on the phase; before, the switch was taken from each line's own burst, and a line without a burst sample
    // (two in six with the 46-cycle reads: the USB frame's own gap) kept the line before's - its V inverted, red for
    // green in bands of two rows, also wherever noise or the image (below) turned a burst by more than 45 degrees.
    const int ff = (d->palcol & 1) && d->pal, par = (n & 1) ? -1 : 1;
    if (ff) d->pal_sw = d->pal_ph * par;
    if (bc >= 6 && synced) {
        const float br = (float)(sr / bc), bi = (float)(si / bc), am = sqrtf(br * br + bi * bi);
        if (am > 0.5f * d->bur_amp || d->bur_amp < 0.02f) {                // a line with a burst (not the vertical interval)
            const double ph = atan2(bi, br), gap = (double)(n - d->bl_line);
            if (d->coldbg == 3) fprintf(stderr, "bph %llu %.4f %.4f %.3f %d %d %.4f %d %llu" NL, (unsigned long long)n, ph, am, d->ls_exact, bc, d->bkq_line == n ? d->bkq : 0, d->bl_A, d->field_line - 1 - d->lexp_toggle, (unsigned long long)d->fields);
            double e = 0;
            if (!d->bl_on || gap > 60) {                                    // (re)start the loop on this burst
                d->bl_ph = ph; d->bl_om = 0; d->bl_A = am; d->bl_on = 1; d->pal_sw = 1; d->pal_ph = par; d->pal_vote = 0;
                if (d->pal && n - d->bl_prev_line == 1) d->bl_ph = atan2(bi + d->bl_prev_im, br + d->bl_prev_re);   // (PAL: between two lines' bursts)
            } else {
                const double pred = d->bl_ph + d->bl_om * gap;
                e = remainder(ph - pred, 2 * M_PI);
                if (ff) {                                                   // (the burst's side votes; 7 lines against it flip it)
                    d->pal_vote += 0.15f * ((float)((e > 0 ? -1 : 1) * par) - d->pal_vote);
                    if ((float)d->pal_ph * d->pal_vote < -0.25f) { d->pal_ph = -d->pal_ph; d->pal_sw = -d->pal_sw; }
                    e += d->pal_sw * (M_PI / 4);
                } else if (d->pal) { d->pal_sw = e > 0 ? -1 : 1; e += d->pal_sw * (M_PI / 4); }   // (burst at -45 deg: V not inverted)
                else if (d->bkq_line == n && d->bkq) { if (dmaw_mt) e -= d->bkq * (2.0 * M_PI * 3.579545 / dmaw_fsd); else e -= d->bkq * BKQ_DN; }       // (DMA wide: the line's miscount, burst_kq)
                // gains: phase 0.06 a line (as the 0.1.0 mean), turn critically damped; noise of 5 degrees a line in the
                // recordings leaves about 1 degree on the reference
                d->bl_ph = remainder(pred + 0.06 * e, 2 * M_PI); d->bl_om += 0.0009 * e;
                d->bl_A += 0.06f * ((float)(am * cos(e)) - d->bl_A);
            }
            d->bl_line = n;
            // the burst's envelope, every fourth burst line: each 0.25 us from 4.5 us projected on this line's burst,
            // averaged; every 64th time the window is set to the plateau: between the half-amplitude points, less 0.65 us
            // on each side (the workers' colour box is 1.04 us wide, and the burst has a rise time of its own)
            if ((n & 3) == 0) {
                const float ur = br / am, ui = bi / am;
                for (int j = 0; j < 20; j++) {
                    float s = 0; int c = 0;
                    for (int64_t k = a + (int64_t)((4.5 + 0.25 * j) * us), ke = a + (int64_t)((4.75 + 0.25 * j) * us); k < ke; k++) {
                        const ardsp_smp_t *q = &d->rb[R(k)]; if (q->ok) { s += ardsp_cu(q) * ur + ardsp_cv(q) * ui; c++; }
                    }
                    if (c) d->benv[j] += (s / (float)c - d->benv[j]) * (1.0f / 32);
                }
                if (++d->benv_n % 64 == 0 && d->benv_n >= 256) {
                    int jm = 0; for (int j = 1; j < 20; j++) if (d->benv[j] > d->benv[jm]) jm = j;
                    const float pk = d->benv[jm], h = 0.5f * pk;
                    int lo = jm, hi = jm;
                    while (lo > 0 && d->benv[lo - 1] > h) lo--;
                    while (hi < 19 && d->benv[hi + 1] > h) hi++;
                    if (pk > 0.3f * d->bl_A && lo > 0 && hi < 19) {
                        // (bin j covers 4.5 + 0.25 j .. + 0.25: its centre 4.625 + 0.25 j; the crossing interpolated)
                        const float t0 = 4.625f + 0.25f * (lo - 1) + 0.25f * (h - d->benv[lo - 1]) / (d->benv[lo] - d->benv[lo - 1]);
                        const float t1 = 4.625f + 0.25f * hi + 0.25f * (d->benv[hi] - h) / (d->benv[hi] - d->benv[hi + 1]);
                        float w0 = t0 + 0.65f, w1 = t1 - 0.65f;
                        // (at least 1 us: the measurement below needs 6 valid samples, 8.4 to the us. A 0.5 us window
                        // held 4 at most: no burst line was ever accepted again, the envelope that set it was never
                        // measured again, and the colour killer kept the picture black and white for good - seen on the
                        // box, 2026-11-30, the window learnt at 6.00 .. 6.50 us within the first second)
                        if (w1 - w0 < 1.0f) { const float m = 0.5f * (t0 + t1); w0 = m - 0.5f; w1 = m + 0.5f; }
                        if (w0 > 4.8f && w1 < 9.0f) { d->bw0 = w0; d->bw1 = w1; }
                    }
                }
            }
        }
        d->bl_prev_re = br; d->bl_prev_im = bi; d->bl_prev_line = n;
        d->bur_amp += 0.06f * (am - d->bur_amp);
        d->bur_re = d->bl_A * (float)cos(d->bl_ph); d->bur_im = d->bl_A * (float)sin(d->bl_ph);   // (for the statistics)
    }
    // colour killer: a burst followed for a while (within the last 60 lines) whose projection on the loop is at least
    // half its length (on noise, or a black-and-white camera, the projection averages out)
    if (!d->bl_on || n - d->bl_line > 60 || d->bur_amp < 0.04f || d->bl_A < 0.5f * d->bur_amp) return 0;
    // the chroma of a cell is the mean of this line and the line before (half a line's turn back), at the picture's
    // middle (the turn from the burst to there): the reference is turned the same way
    const double L = d->line_len / us, tb = 0.5 * (d->bw0 + d->bw1);
    const double phu = d->bl_ph + d->bl_om * ((pic_mid_us - tb) / L - 0.5) - d->hue_user - (d->narrow && d->nprof ? d->nhue : 0.0)
                     + (d->bkq_line == n ? (dmaw_mt ? d->bkq * (2.0 * M_PI * 3.579545 / dmaw_fsd) : d->bkq * BKQ_DN) : 0.0);
    *kr = (float)(cos(phu) / d->bl_A); *ki = (float)(sin(phu) / d->bl_A);
    *dk = (float)(d->bl_om * 0.25 * pic_w_us / L);                    // (the turn over a quarter of the picture's width)
    return 1;
}

static int dmaw_on(void); static int dmaw_lmode(void);
static void cmb_alloc(ardsp_t *d) {                                     // (detail mode 5: the comb's memory, once)
    if (__atomic_load_n(&d->cmb, __ATOMIC_ACQUIRE)) return;
    struct ardsp_cmb *c = calloc(1, sizeof *c); if (!c) return;
    for (int i = 0; i < RING + RTAIL; i++) c->x[2 * i] = -32768;
    const float th0[4] = {3, 9, 3, 9};
    for (int i = 0; i < 4; i++) c->th[i] = th0[i];
    c->core[0] = 1.0f; c->core[1] = 0.1f; c->core[2] = 4.0f;
    if (getenv("ARDSP_DMAW_CMBC")) sscanf(getenv("ARDSP_DMAW_CMBC"), "%f,%f,%f", &c->core[0], &c->core[1], &c->core[2]);
    if (getenv("ARDSP_DMAW_CMBT")) sscanf(getenv("ARDSP_DMAW_CMBT"), "%f,%f,%f,%f", &c->th[0], &c->th[1], &c->th[2], &c->th[3]);
    for (int i = 0; i < CMB_SL; i++) c->id[i] = ~0ull;
    struct ardsp_cmb *e = NULL;
    if (!__atomic_compare_exchange_n(&d->cmb, &e, c, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) free(c);
}
ardsp_t *ardsp_new(double fs, ardsp_field_cb fcb, ardsp_line_cb lcb, void *user) {
    ardsp_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    if (getenv("ARDSP_DMAW_TN")) ardsp_set_dma_native(atof(getenv("ARDSP_DMAW_TN")));   // (replays of the matched rate: its native period)
    if (dmaw_on() && dmaw_lmode() == 5) cmb_alloc(d);
    d->cmb_bur = getenv("ARDSP_DMAW_CMBB") ? atoi(getenv("ARDSP_DMAW_CMBB")) : 0;
    for (int i = 0; i < 1024; i++) CL[i] = (float)cos(2 * M_PI * i / 1024.0);
    for (int i = 0; i < 1024; i++) gamma_lut[i] = (uint8_t)lrint(255.0 * i / 1023.0);
    d->fs = fs; d->fcb = fcb; d->lcb = lcb; d->user = user;
    d->unit_mhz = (float)(8.04e6 / 65536 / 1e6); d->wrap_mhz = 8.04f;
    d->Ls = 4.7e-6 * fs; d->line_len = 63.556e-6 * fs;
    d->wl_hit = -1;
    d->mp_age = 1000000; d->g = 2.2; d->field_line = -1000; d->fzA_start = -1; d->fz_fire_line = -100000; d->vdbg = getenv("ARDSP_VDBG") != NULL; d->tdump = getenv("ARDSP_TDUMP") != NULL; d->noedge = getenv("ARDSP_NOEDGE") != NULL;
    // edge_nom: usual place (samples) of the sync template's 50% leading edge relative to its alignment point
    d->edge_nom = getenv("ARDSP_EDGE") ? atof(getenv("ARDSP_EDGE")) : -1.0;
    d->prof = getenv("ARDSP_PROF") != NULL;
    aa_lat_init();                                                    // AA_LATDBG=1: latency records (aa_latdbg.h)
    d->nozone = getenv("ARDSP_NOZONE") != NULL;
    d->linedbg = getenv("ARDSP_LINEDBG") != NULL;
    d->rf_pull = getenv("ARDSP_RFPULL") ? atoi(getenv("ARDSP_RFPULL")) : 2; d->rf_at_n = -1000000000;
    d->fd_pull = getenv("ARDSP_FADEPULL") ? atoi(getenv("ARDSP_FADEPULL")) : 2; d->fd_conf = getenv("ARDSP_FADECONF") ? atoi(getenv("ARDSP_FADECONF")) : 2;
    d->gapll = getenv("ARDSP_GAPLL") ? atoi(getenv("ARDSP_GAPLL")) : 1;
    d->blankstale = getenv("ARDSP_BLANKSTALE") != NULL;
    // Highlights of the LEGACY look: straight up to 160, then a soft knee (white, 250, comes out near 222; 150 IRE
    // near 232), as the reference receiver showed them. ARDSP_KNEE=0: straight, clipped at 255. (The curve itself is
    // made by pic_apply.)
    {
        d->knee_kn = getenv("ARDSP_KNEE") ? atoi(getenv("ARDSP_KNEE")) : 1;
        d->clut_on = getenv("ARDSP_NOCLUT") == NULL; d->clut_k8 = 0;
        // Noise reduction over time, as every capture device does it: where a pixel differs little from what the
        // field before showed there (both fields hold the same picture rows), it moves only part of the way; from
        // a difference of ARDSP_TNR_HI levels on it is taken as it comes, so that movement is not smeared.
        // ARDSP_TNR = share taken of a small difference in 1/16 (default 6; 16 = off), _LO / _HI = thresholds.
        {
            const int kq = getenv("ARDSP_TNR") ? atoi(getenv("ARDSP_TNR")) : 6;
            const int lo = getenv("ARDSP_TNR_LO") ? atoi(getenv("ARDSP_TNR_LO")) : 6, hi = getenv("ARDSP_TNR_HI") ? atoi(getenv("ARDSP_TNR_HI")) : 18;
            d->tnr_on = kq < 16;
            for (int i = 0; i < 512; i++) {
                const int df = i - 256, a = df < 0 ? -df : df;
                double k = a <= lo ? kq / 16.0 : a >= hi ? 1.0 : kq / 16.0 + (1.0 - kq / 16.0) * (a - lo) / (double)(hi - lo);
                double o = k * df; int oi = (int)(o < 0 ? o - 0.5 : o + 0.5);
                if (df != 0 && oi == 0) oi = df < 0 ? -1 : 1;                    // always creep towards the new value
                d->tnr[i] = (int16_t)(a > 127 ? df : oi < -128 ? -128 : oi > 127 ? 127 : oi);   // (past +-127: all of it, no test in the pixel loop)
            }
            for (int i = 0; i < 256; i++) d->tnr8[i] = (int8_t)d->tnr[i + 128];   // (-128 .. 127: all within an int8)
        }
        {   // (reception experiment) the strong table: ARDSP_NRK / _NRLO / _NRHI, defaults 2 / 10 / 48 (also the weak-signal assist)
            const int kq = getenv("ARDSP_NRK") ? atoi(getenv("ARDSP_NRK")) : 2;
            const int lo = getenv("ARDSP_NRLO") ? atoi(getenv("ARDSP_NRLO")) : 10, hi = getenv("ARDSP_NRHI") ? atoi(getenv("ARDSP_NRHI")) : 48;
            for (int i = 0; i < 512; i++) {
                const int df = i - 256, a = df < 0 ? -df : df;
                double k = a <= lo ? kq / 16.0 : a >= hi ? 1.0 : kq / 16.0 + (1.0 - kq / 16.0) * (a - lo) / (double)(hi - lo);
                double o = k * df; int oi = (int)(o < 0 ? o - 0.5 : o + 0.5);
                if (df != 0 && oi == 0) oi = df < 0 ? -1 : 1;
                d->tnr_s[i] = (int16_t)(a > 127 ? df : oi < -128 ? -128 : oi > 127 ? 127 : oi);
            }
            for (int i = 0; i < 256; i++) d->tnr8_s[i] = (int8_t)d->tnr_s[i + 128];
            d->nrauto = getenv("ARDSP_NRAUTO") ? atoi(getenv("ARDSP_NRAUTO")) : 0;
            d->weak_assist = getenv("ARDSP_WEAK") ? atoi(getenv("ARDSP_WEAK")) != 0 : 0;
            d->hold_ms = getenv("ARDSP_HOLD") ? atoi(getenv("ARDSP_HOLD")) : 0; d->lost_n = -1; d->ev_n0 = -2; d->ev_why = "start"; d->ev_lock = -1;
            d->sprk = getenv("ARDSP_SPRK") ? atoi(getenv("ARDSP_SPRK")) : 0;
            // levels at low C/N (rlev_mean): ARDSP_RLEV 0 off, 1 always, 2 below ARDSP_RLEV_CN dB of estimated C/N;
            // ARDSP_RLEV_X: how far from the expected level a sample still counts, in sync heights (40 IRE)
            d->rlev = getenv("ARDSP_RLEV") ? atoi(getenv("ARDSP_RLEV")) : 2;
            d->rlev_x = getenv("ARDSP_RLEV_X") ? (float)atof(getenv("ARDSP_RLEV_X")) : 0.75f;
            d->rlev_rip = (float)pow(10.0, -((getenv("ARDSP_RLEV_CN") ? atof(getenv("ARDSP_RLEV_CN")) : 16.0) + 3.0) / 20.0);
            d->rip_on = (float)pow(10.0, -((getenv("ARDSP_RXCN") ? atof(getenv("ARDSP_RXCN")) : 16.0) + 3.0) / 20.0);
        }
    }
    if (getenv("ARDSP_STEPDBG")) d->stepdbg = atoll(getenv("ARDSP_STEPDBG"));
    if (getenv("ARDSP_PIXDBG")) sscanf(getenv("ARDSP_PIXDBG"), "%d,%d,%d", &d->pixdbg[0], &d->pixdbg[1], &d->pixdbg[2]);
    d->ampgate = getenv("ARDSP_AMPGATE") ? (float)atof(getenv("ARDSP_AMPGATE")) : 0.0f;
    d->recgate = getenv("ARDSP_RECGATE") ? (float)atof(getenv("ARDSP_RECGATE")) : 0.28f;
    d->k3_lo = getenv("ARDSP_K3LO") ? atof(getenv("ARDSP_K3LO")) : 4.6; d->k3_hi = getenv("ARDSP_K3HI") ? atof(getenv("ARDSP_K3HI")) : 0.1;
    d->wavdbg = getenv("ARDSP_WAVDBG") ? atoi(getenv("ARDSP_WAVDBG")) : 0;
    d->r_lo = getenv("ARDSP_RLO") ? atof(getenv("ARDSP_RLO")) : 4.7; d->r_hi = getenv("ARDSP_RHI") ? atof(getenv("ARDSP_RHI")) : 1.1;
    if (getenv("ARDSP_HLOG")) d->hlog = fopen(getenv("ARDSP_HLOG"), "w");
    d->dbg = ardsp_run_debug || getenv("ARDSP_DEBUG") != NULL;
    d->fullline = getenv("ARDSP_FULLLINE") != NULL;
    if (getenv("ARDSP_LINES")) d->lf = fopen(getenv("ARDSP_LINES"), "w");
    d->hofs = getenv("ARDSP_HOFS") ? atof(getenv("ARDSP_HOFS")) : 0;       // 0 = standard (9.4 / 10.5 us)
    d->gain = getenv("ARDSP_GAIN") ? atof(getenv("ARDSP_GAIN")) : 1.0;
    d->black_ire_legacy = getenv("ARDSP_BLACK") ? atof(getenv("ARDSP_BLACK")) : 2.8;   // LEGACY: IRE above blanking shown as 0 (with 0 the picture was 7 - 10 levels brighter than the reference receiver over the whole range)
    d->pgain = getenv("ARDSP_PGAIN") ? atof(getenv("ARDSP_PGAIN")) : 0.004;
    d->tfix = getenv("ARDSP_TFIX") ? atoi(getenv("ARDSP_TFIX")) : 0; d->hump_c = getenv("ARDSP_HUMPC") ? atoi(getenv("ARDSP_HUMPC")) != 0 : 1; d->useedge = getenv("ARDSP_USEEDGE") != NULL;
    d->dc_off = getenv("ARDSP_NODC") != NULL;
    d->colour = getenv("ARDSP_COLOR") ? atoi(getenv("ARDSP_COLOR")) : 1;
    d->zlead = getenv("ARDSP_ZLEAD") ? atof(getenv("ARDSP_ZLEAD")) : 1.0;   // us before the predicted sync edge where the sync range starts
    d->ztop = getenv("ARDSP_ZTOP") ? atof(getenv("ARDSP_ZTOP")) : 2.2; d->yup = getenv("ARDSP_YUP") ? atof(getenv("ARDSP_YUP")) : 0.4;   // head room above the sync tip around the sync pulses: with echoes on the signal the edge overshoots well past the 58 IRE allowed before (one step wrapped: a burst of mis-read edges)
    d->coldbg = getenv("ARDSP_COLDBG") ? atoi(getenv("ARDSP_COLDBG")) : 0;
    d->holekeep = getenv("ARDSP_HOLEKEEP") ? atoi(getenv("ARDSP_HOLEKEEP")) : 20;   // 0: always take the filled-in value
    d->holemot = getenv("ARDSP_HOLEMOT") ? atoi(getenv("ARDSP_HOLEMOT")) : 6;       // (DMA wide: hole_motion; 0: holekeep's rule)
    d->hole2 = getenv("ARDSP_HOLE2") ? atoi(getenv("ARDSP_HOLE2")) : 1;            // (hole_motion keeps the field two before's, of the same parity; 0: the field before's)
    d->edgedir = getenv("ARDSP_EDGEDIR") ? atoi(getenv("ARDSP_EDGEDIR")) : 1;
    d->csm = getenv("ARDSP_CSM") ? atoi(getenv("ARDSP_CSM")) : 1;
    d->bkq_on = getenv("ARDSP_BKQ") ? atoi(getenv("ARDSP_BKQ")) : 1; d->bkq_v = 1.0f;
    d->bkq_edge = getenv("ARDSP_BKQ_EDGE") ? atoi(getenv("ARDSP_BKQ_EDGE")) : 1;
    d->gaprec_on = getenv("ARDSP_GAPREC") ? atoi(getenv("ARDSP_GAPREC")) : 1;   // (1: the edges by 1 / k; N > 1: N lines of the fast loop first, mixed results)
    d->despeck = getenv("ARDSP_DESPECK") ? atoi(getenv("ARDSP_DESPECK")) : 0;    // off: with line-synchronous capture it took more thin strokes than specks (40 places per field against 18)
    d->iqbal = getenv("ARDSP_IQBAL") ? atoi(getenv("ARDSP_IQBAL")) : 2;
    d->iq_r = 1.0733; d->iq_x = 0.0738;                         // measured: I/Q power ratio, correlation
    { const double g = sqrt(d->iq_r), cc = sqrt(1.0 - d->iq_x * d->iq_x); d->iq_a = (float)(g / cc - 1.0); d->iq_b = (float)(-d->iq_x / cc); }
    d->sweep = getenv("ARDSP_SWEEP") != NULL ? atoi(getenv("ARDSP_SWEEP")) != 0 : ardsp_run_sweep;   // the radio runs the measurement-step program
    // LEGACY colour trim (against the reference receiver; see docs/COLOUR.md for what it made up for)
    d->sat_legacy = getenv("ARDSP_SAT") ? (float)atof(getenv("ARDSP_SAT")) : d->sweep ? 0.64f : 0.80f;
    d->vsign = getenv("ARDSP_VSIGN") ? atoi(getenv("ARDSP_VSIGN")) : 1;
    d->core = getenv("ARDSP_CORE") ? (float)atof(getenv("ARDSP_CORE")) : 6.0f;
    // narrow receive filter's chroma (ardsp_set_rxfilter). The filter passes one of the subcarrier's FM sidebands at
    // most levels: against the wide filter's picture of the same scene (2026-12-03, s_wide / s_narrow, temporal means)
    // the colour comes out at 0.55 - 0.6 of its saturation, turned by +36 .. +41 deg, with field-to-field noise of 13
    // (Cb/Cr units) even on a strong signal, 20 at 10 dB and 27 at 7 dB of C/N: its error against the true colour (17,
    // 22, 29) is larger than leaving the colour out (13 - 14), and no coring, saturation or burst gate brought it
    // below that. So the narrow filter's picture is black and white by default (ARDSP_NCOLOUR=1: colour, with
    // ARDSP_NCORE coring, ARDSP_NSAT saturation, ARDSP_NCOH the colour killer's burst coherence - the averaged burst
    // phasor's length against the averaged length, squared). ARDSP_NPROFILE=0: none of the narrow profile (the
    // prototype's picture). The receiver's menu (SIGNAL > Narrow colour, ardsp_set_narrow_colour) can ask for the
    // colour: the turn taken out (ARDSP_NHUE, -38 deg: then -3 .. +4 deg left on s_narrow_1, clean / 10 / 7 dB) and the
    // saturation at 0.7 (ARDSP_NSAT; gain 0.32 - 0.36 of the wide picture's, field-to-field noise 8.6 / 13.5 / 18.6,
    // error 13.3 / 16.5 / 20.9 against black and white's 13.2 / 13.3 / 13.3: pale, noisy, but the right colours;
    // settings/NOTES.md 2026-12-04). Killed, as with the wide filter, only by the burst (ARDSP_NCOH).
    d->nprof = !getenv("ARDSP_NPROFILE") || atoi(getenv("ARDSP_NPROFILE")) != 0;
    d->ncore = getenv("ARDSP_NCORE") ? (float)atof(getenv("ARDSP_NCORE")) : 6.0f;
    d->nsat = getenv("ARDSP_NSAT") ? (float)atof(getenv("ARDSP_NSAT")) : 0.7f;
    d->ncoh = getenv("ARDSP_NCOH") ? (float)atof(getenv("ARDSP_NCOH")) : 0.25f;
    d->nosdc = getenv("ARDSP_NOSDC") ? atoi(getenv("ARDSP_NOSDC")) : 180;
    d->nosde = getenv("ARDSP_NOSDC_EDGE") ? atoi(getenv("ARDSP_NOSDC_EDGE")) : 50;
    d->nhue = (float)((getenv("ARDSP_NHUE") ? atof(getenv("ARDSP_NHUE")) : -38.0) * M_PI / 180.0);
    d->ncol = getenv("ARDSP_NCOLOUR") && atoi(getenv("ARDSP_NCOLOUR")) != 0;
    // The narrow filter's colour at a weak signal: the burst outlives the picture's chroma there (the killer wants the
    // averaged burst only half as long as its lines' mean: a burst at a third of the noise's power per line), so the
    // narrow picture filled with rainbow streaks of noise (box, test noise 22, status 8 dB, 2026-12-05), where the wide
    // filter's went grey. Its error against black and white is larger from 10 dB down anyway (13.3 / 16.5 / 20.9 against
    // 13.2 / 13.3 / 13.3 clean / 10 / 7 dB, above). So below ARDSP_NCOL_CN dB of the envelope's C/N (12; it is measured
    // behind the narrow filter) the narrow picture is black and white, back above 1.5 dB more. 0: off (the burst alone).
    {
        const double cn = getenv("ARDSP_NCOL_CN") ? atof(getenv("ARDSP_NCOL_CN")) : 12.0;
        d->ncol_rip_on = cn > 0 ? (float)pow(10.0, -(cn + 3.0) / 20.0) : 1e9f; d->ncol_rip_off = cn > 0 ? (float)pow(10.0, -(cn + 4.5) / 20.0) : 1e9f;
    }
    d->hue_legacy = getenv("ARDSP_HUE") ? atof(getenv("ARDSP_HUE")) : d->sweep ? -8.5 : -6.5;
    d->burst_us = getenv("ARDSP_BURST") ? atof(getenv("ARDSP_BURST")) : 5.3;
    d->bw0 = 5.75f; d->bw1 = 7.1f;                              // standard decode's burst window until the burst's envelope is known
    // PAL colour (docs/COLOUR.md, "PAL"): bit 1 the V switch as a flip-flop, bit 2 the burst found beside the radio's line
    // pause, bit 4 the subcarrier's image taken out of the chroma. 7 (all) by default; 0 is the decode before 2026-12-03.
    d->palcol = getenv("ARDSP_PALCOL") ? atoi(getenv("ARDSP_PALCOL")) : 7;
    // A turn of the colour at the burst's level (STANDARD, NTSC; degrees): 0 - the burst is the reference. (The burst sits
    // at blanking, 1.1 MHz from the receiver's LO; whether the notch there turns it against the picture's colour can
    // only be measured with colour bars or an LO sweep, docs/COLOUR.md. Not taken from any camera.)
    d->burst_cal = getenv("ARDSP_BURSTCAL") ? atof(getenv("ARDSP_BURSTCAL")) : 0.0;
    d->wknee = getenv("ARDSP_WKNEE") ? atof(getenv("ARDSP_WKNEE")) : 0.0;     // (> 0: STANDARD's highlight knee point by hand, pic_apply)
    // the level table (tr_s / tg) in STANDARD: an expert switch, off - its shape was fitted against captures of one camera
    d->clut_env = getenv("ARDSP_CLUT") && atoi(getenv("ARDSP_CLUT")) != 0;
    d->pic.setup = -1; d->pic.contrast = 100; d->pic.saturation = 100; d->pic.highlights = 1; d->pic.gamma = 100; d->pic.white = 100;
    d->pic.mode = getenv("ARDSP_PICMODE") ? atoi(getenv("ARDSP_PICMODE")) : ARDSP_PIC_STANDARD;
    d->pic_req = d->pic; d->pic_pal = d->pal;
    pic_apply(d);
    memset(d->fieldc, 128, sizeof d->fieldc);
    d->vsmooth = getenv("ARDSP_VSMOOTH") ? atoi(getenv("ARDSP_VSMOOTH")) : 2;   // 2: five-tap luma filter (frame_v3.inc), 1: [1 2 1], 0: none (subcarrier subtracted)
    d->hic = getenv("ARDSP_HIC") ? atof(getenv("ARDSP_HIC")) : 0.31;
    if (getenv("ARDSP_STD")) ardsp_set_standard(d, atoi(getenv("ARDSP_STD")));   // (start-up value for tests; the menu's setting replaces it)
    d->bootchk = getenv("ARDSP_BOOTCHK") ? atoi(getenv("ARDSP_BOOTCHK")) : 1;   // (on since 2026-12-04: VTX on / back in range after noise, 0.5 s -> 0.14 s)
    d->fade_on = getenv("ARDSP_FADE") ? atoi(getenv("ARDSP_FADE")) != 0 : 1;
    d->rip_fr = -1; d->fade_rip = getenv("ARDSP_FADECN") && atof(getenv("ARDSP_FADECN")) <= 0 ? -2.0f : (float)pow(10.0, -((getenv("ARDSP_FADECN") ? atof(getenv("ARDSP_FADECN")) : 16.0) + 3.0) / 20.0);
    d->pre_skip = getenv("ARDSP_PRESKIP") ? atoi(getenv("ARDSP_PRESKIP")) != 0 : 1;
    d->ldc_on = getenv("ARDSP_LDC") ? atoi(getenv("ARDSP_LDC")) != 0 : 1;   // (the line DC offset, line_dc(); 0 = as before)
    d->fade_max = (int64_t)((getenv("ARDSP_FADEMS") ? atof(getenv("ARDSP_FADEMS")) : 5000.0) * 1e-3 * fs);
    // (12 recordings with a picture from the start, boot and attempt on the same signal: -0.80 .. +0.20 MHz apart; the
    // demodulator's output depends a little on the window it ran with. A stale boot is anywhere in +-4.35 MHz.)
    d->bootchk_mhz = getenv("ARDSP_BOOTCHK_MHZ") ? atof(getenv("ARDSP_BOOTCHK_MHZ")) : 1.5;
    d->narrow = getenv("ARDSP_NARROW") && atoi(getenv("ARDSP_NARROW")) > 0;   // (replays of a narrow-filter recording: its profile from the start)
    d->ws_cr = d->ws_lowsync = -1;                                  // (ardsp_set_weak_decoder: none asked)
    return d;
}
void ardsp_free(ardsp_t *d) { if (d) free(d->cmb); free(d); }

// ---------------------------------------------------------------- stage 1: demod + time base (reader thread)
static uint64_t unwrap_t(ardsp_tb_t *tb, uint32_t t) {
    if (t < tb->raw_last && tb->raw_last - t > 0x80000000u) tb->hi += 1ull << 32;
    tb->raw_last = t;
    return tb->hi | t;
}

int ardsp_frame_knots(ardsp_t *d, ardsp_tb_t *tb, const uint16_t *s, int n, const uint32_t *knots,
                      const int *kidx, int nk, float *restrict vt, float *restrict vv, uint8_t *restrict ok, int cap) {
    static float nt[8192], nv[8192], ts[8200], tinv[8200]; static uint8_t nok[8192]; static double kt[16];
    if (n > 8192 || n < 2 || nk < 2 || nk > 16) return 0;
    for (int k = 0; k < nk; k++) kt[k] = (double)unwrap_t(tb, knots[k]);
    for (int k = 1; k < nk; k++) if (kt[k] <= kt[k - 1]) return 0;
    double t0 = kt[0], t1 = kt[nk - 1];
    // Sample times. The firmware's capture loop stalls once per 32-byte cache line of its buffer: the
    // interval ending at every 16th sample (frame index % 16 == 0) is (1 + hic) times the normal one.
    const double hic = d->hic;
    double T0sum = 0;
    for (int seg = 0; seg < nk - 1; seg++) {
        int a = kidx[seg], b = kidx[seg + 1];
        int h = (b >> 4) - (a >> 4);                              // long intervals inside (a, b]
        double T0 = (kt[seg + 1] - kt[seg]) / ((b - a) + hic * h), Tl = T0 * (1 + hic), t = kt[seg] - t0;
        float in = (float)(1.0 / T0), il = (float)(1.0 / Tl);
        T0sum += T0;
        for (int i = a; i < b && i < n; i++) {                    // ts[i] = time of sample i, tinv[i] = 1 / (ts[i+1] - ts[i])
            int lg = ((i + 1) & 15) == 0;
            ts[i] = (float)t; tinv[i] = lg ? il : in; t += lg ? Tl : T0;
        }
    }
    // angle unit -> MHz: one turn per NORMAL sample interval
    float unit = (float)(40e6 / (T0sum / (nk - 1)) / 65536.0 / 1e6);
    float u = d->unit_mhz + 0.02f * (unit - d->unit_mhz);
    d->unit_mhz = u; d->wrap_mhz = u * 65536.0f;
    const int32_t Ct = d->Ct, Cv = d->Cv;
    {   // level diagnostics and I/Q DC offset on every 16th sample (frozen and very weak samples excluded)
        int cl = 0, cnt = 0, dn = 0; float am = 0, si = 0, sq = 0, thr = 0.4f * d->amp;
        for (int i = 8; i < n; i += 16) {
            int I = (int8_t)(s[i] & 0xff), Q = (int8_t)(s[i] >> 8), ai = abs(I), aq = abs(Q);
            float a = (ai > aq ? ai + 0.4f * aq : aq + 0.4f * ai);
            cl += (ai >= 126 || aq >= 126); am += a; cnt++;
            if (s[i] != s[i - 1] && a > thr) { si += I; sq += Q; dn++; }
        }
        d->amp += 0.05f * (am / cnt - d->amp); d->clip += 0.05f * (100.0f * cl / cnt - d->clip);
        if (dn > 50) { d->dci += 0.02f * (si / dn - d->dci); d->dcq += 0.02f * (sq / dn - d->dcq); }
    }
    const int dI = d->dc_off ? 0 : (int)lrintf(16.0f * d->dci), dQ = d->dc_off ? 0 : (int)lrintf(16.0f * d->dcq);
    const int skip_long = hic != 0;
    // Demodulate. Frames never join seamlessly, so all filter state is local to the frame.
    {
        int have_prev = 0, rn = 0, an = 0, pi = 0, pq = 0;
        int32_t re1 = 0, re2 = 0, im1 = 0, im2 = 0, a1 = 0, a2 = 0, a3 = 0, a4 = 0, at_prev = 0;
        uint16_t last = tb->last_s; const int havelast = tb->have;
        memset(nok, 0, (size_t)n);
        for (int i = 0; i < n; i++) {
            uint16_t x = s[i];
            if (x == last && (i > 0 || havelast)) { have_prev = 0; continue; }   // tap did not update
            last = x;
            int I = 16 * (int8_t)(x & 0xff) - dI, Q = 16 * (int8_t)(x >> 8) - dQ;  // x16 fixed point, DC removed
            if (!have_prev) { pi = I; pq = Q; have_prev = 1; rn = 0; an = 0; continue; }
            // z = Q + jI; flipped domain (sync tip highest): angle of conj(z[n] * conj(z[n-1]))
            int32_t re = Q * pq + I * pi, im = Q * pi - I * pq;
            pi = I; pq = Q;
            if (skip_long && (i & 15) == 0) { re = 0; im = 0; }     // the long interval: wrong scale, drop it
            int32_t sre = re + re1 + re2, sim = im + im1 + im2;     // LPV = 3 phasor products
            re2 = re1; re1 = re; im2 = im1; im1 = im;
            if (++rn < LPV) continue;
            int32_t av = atan2_u((float)sim, (float)sre);           // video angle
            if (!an) at_prev = av;
            if (++an < LPA) { a4 = a3; a3 = a2; a2 = a1; a1 = av; continue; }
            // tracking angle: mean of the last LPA = 5 video angles, unwrapped around the previous value
            int32_t ref = at_prev;
            int32_t sum = (int16_t)(av - ref) + (int16_t)(a1 - ref) + (int16_t)(a2 - ref) + (int16_t)(a3 - ref) + (int16_t)(a4 - ref);
            int32_t at = (int16_t)(ref + sum / LPA);
            at_prev = at;
            int32_t avd = a2;                                       // video angle at the centre of that mean
            a4 = a3; a3 = a2; a2 = a1; a1 = av;
            int c = i - ((LPV - 1) / 2 + LPA / 2);                  // values belong to the centre of their filters
            if (c < 0) continue;
            nt[c] = (float)((int16_t)(at - Ct) + Ct) * u;
            nv[c] = (float)((int16_t)(avd - Cv) + Cv) * u;
            nok[c] = 1;
        }
        tb->last_s = last;
    }
    // resample onto the fixed grid using the per-sample times
    double step = 40e6 / d->fs;
    if (!tb->have) tb->t_next = t0;
    if (t0 - tb->t_next > 40e6 * 0.004) tb->t_next = t0 - 40e6 * 0.004;
    int m = 0, i = 0;
    double t = tb->t_next;
    while (t < t0 && m < cap) { vt[m] = vv[m] = 0; ok[m] = 0; m++; t += step; }
    float tr = (float)(t - t0), fstep = (float)step, tend = ts[n - 1];
    while (tr < tend && m < cap) {
        while (i + 2 < n && ts[i + 1] <= tr) i++;
        if (nok[i] && nok[i + 1]) {
            float f = (tr - ts[i]) * tinv[i];
            vt[m] = nt[i] + (nt[i + 1] - nt[i]) * f;
            vv[m] = nv[i] + (nv[i + 1] - nv[i]) * f;
            ok[m] = 1;
        } else { vt[m] = vv[m] = 0; ok[m] = 0; }
        m++; tr += fstep; t += step;
    }
    tb->t_next = t;
    tb->have = 1; tb->last_t1 = (uint64_t)t1;
    return m;
}

// ---------------------------------------------------------------- stage 1, stream v3: exact timing, hold-aware demod
// The I/Q register holds the latest sample of a 22.4 MS/s stream; a read every 46 CPU cycles (115 ns) therefore
// advances by k = 2 or 3 native samples (4..6 across a line boundary). The step's phase advance is k times the
// per-native advance. The register clock is locked to the CPU clock (7 samples per 125 cycles), so k follows from
// the read time and ONE phase constant c: sample index = floor((7 t + c) / 125). c changes only when the tap
// freezes (one of four positions); it is found per freeze-free stretch by letting the steps that can tell their
// own k from the data vote. Stretches too short to vote fall back to the per-step decision.
// Split in two so several threads can share the work: ardsp_v3_plan() is cheap and must run in frame order (time
// base, level statistics); ardsp_v3_work() does the demodulation and touches nothing shared.
#define V3_READ_CYC 46.0f
#define V3_NATIVE_CYC (125.0f / 7.0f)             // CPU cycles (400 MHz) per native sample: exactly 7 per 125
#define V3_FS_MHZ (400.0f / V3_NATIVE_CYC)        // 22.4 exactly
#define V3_FR_MHZ (400.0f / V3_READ_CYC)          // 8.696: one turn of the mean step angle
#define V3_MAXS (253 * 15 + 16)
#define V3_NONE INT32_MIN
#define V3_SEGS 4

// worker profile (nanoseconds per pass, summed over all workers; ARDSP_PROF)
int64_t v3prof[8]; int v3prof_on = -1; int64_t v3prof_frames;
static int v3dbg_hk, v3_kdata, v3_smoothc, v3_bdbg, v3_adbg, v3_kdbg;
static float v3_holeflat = 0.45f; static int v3_holek = 4, v3_stallk = 6, v3_noacqfill, v3_noc4;
// Reception options (research/reception; active only while the signal is weak: the video SNR below ARDSP_RXCN dB, default
// 15; 99 = always; see v3_rx_weak()):
//   ARDSP_CR=3   (the default) click repair: a step far from the median of the steps around it takes the alias nearest
//                that median, if one is near it (pass 3b); 1: the older rule (a step an alias away from where both
//                neighbours agree; the weak-signal assist's until 2026-12-04), 0: off
//   ARDSP_CI=1   impulse concealment: an isolated outlier step whose carrier was weak takes its neighbours' mean (off)
static int v3_cr = -1, v3_ci; static float v3_cr_near = 0.4f, v3_cr_big = 0.55f, v3_cr_agree = 0.25f, v3_ci_big = 2.0f, v3_ci_w = 0.35f, v3_ci_agree = 1.0f;
// (the menu's Weak signal assist = AUTO, ardsp_set_weak_assist(): L5LOW = 0.5 unless the variables say otherwise;
// the tracker's part, the stronger noise filter, in ardsp.c)
static float v3_l5a, v3_l5b, v3_l5c;                       // luma filter of ARDSP_VSMOOTH=2 (see v3 init)
static void v3_set_l5(double G) {                          // G = its gain at 2 MHz (sharpness)
    const double fsr = 400.0 / V3_READ_CYC, w0 = 2 * M_PI * 3.579545 / fsr, w1 = 2 * M_PI * 2.0 / fsr;
    // c + 2b + 2a = 1;  c + 2b cos w0 + 2a cos 2w0 = 0;  c + 2b cos w1 + 2a cos 2w1 = G
    const double p0 = 2 - 2 * cos(w0), q0 = 2 - 2 * cos(2 * w0), p1 = 2 - 2 * cos(w1), q1 = 2 - 2 * cos(2 * w1);
    const double a = ((1 - G) * p0 - p1) / (q1 * p0 - q0 * p1), b = (1 - q0 * a) / p0;
    v3_l5a = (float)a; v3_l5b = (float)b; v3_l5c = (float)(1 - 2 * a - 2 * b);
}
// (reception experiment) ARDSP_L5LOW = the luma filter's gain at 2 MHz below the C/N threshold (0 = unchanged)
static float v3_l5low[3]; static int v3_l5low_on, v3_l5low_env, v3_rx_done; static float v3_rip_on;
static float v3_cg_on, v3_cg_off;                 // the DMA wide colour gate's own weak test (v3_cg_weak): its ripple levels
static int v3_rxsnr = 1; static float v3_rip_off, v3_rxg = 1.9f, v3_rxgw = 0.7f;   // the weak test: on video SNR (C/N and deviation), its hysteresis, the nominal deviation and its weight
static float v3_hold_db = 6.0f, v3_hold_rip;             // fade hold: how far below its running level the carrier must fall; ripple above which a frame is unusable
static void v3_calc_l5(double G, float *o) {
    const double fsr = 400.0 / V3_READ_CYC, w0 = 2 * M_PI * 3.579545 / fsr, w1 = 2 * M_PI * 2.0 / fsr;
    const double p0 = 2 - 2 * cos(w0), q0 = 2 - 2 * cos(2 * w0), p1 = 2 - 2 * cos(w1), q1 = 2 - 2 * cos(2 * w1);
    const double a = ((1 - G) * p0 - p1) / (q1 * p0 - q0 * p1), b = (1 - q0 * a) / p0;
    o[0] = (float)a; o[1] = (float)b; o[2] = (float)(1 - 2 * a - 2 * b);
}
static float v3_l5g = 0.85f, v3_l5lowg = 0.5f;            // (the gains the two filters were made with)
// the luma filter's taps for a frame whose read period is rc cycles (the null stays on the subcarrier); cached per rc
static const float *v3_l5_rc(int rc, int low) {
    static float tab[2][16][3]; static uint8_t done[2][16];
    const int k = rc - 40; if (k < 0 || k >= 16) return NULL;
    if (!__atomic_load_n(&done[low][k], __ATOMIC_ACQUIRE)) {
        const double G = low ? v3_l5lowg : v3_l5g, fsr = 400.0 / rc, w0 = 2 * M_PI * 3.579545 / fsr, w1 = 2 * M_PI * 2.0 / fsr;
        const double p0 = 2 - 2 * cos(w0), q0 = 2 - 2 * cos(2 * w0), p1 = 2 - 2 * cos(w1), q1 = 2 - 2 * cos(2 * w1);
        const double a = ((1 - G) * p0 - p1) / (q1 * p0 - q0 * p1), b = (1 - q0 * a) / p0;
        tab[low][k][0] = (float)a; tab[low][k][1] = (float)b; tab[low][k][2] = (float)(1 - 2 * a - 2 * b);
        __atomic_store_n(&done[low][k], 1, __ATOMIC_RELEASE);
    }
    return tab[low][k];
}
static void v3_rx_init(void) {                            // the reception options' variables, once
    if (__atomic_load_n(&v3_rx_done, __ATOMIC_ACQUIRE)) return;
    const double l5 = getenv("ARDSP_L5LOW") ? atof(getenv("ARDSP_L5LOW")) : 0;
    v3_l5low_env = getenv("ARDSP_L5LOW") != NULL; v3_calc_l5(l5 > 0 ? l5 : 0.5, v3_l5low); v3_l5low_on = l5 > 0; v3_l5lowg = (float)(l5 > 0 ? l5 : 0.5);
    if (getenv("ARDSP_CR")) v3_cr = atoi(getenv("ARDSP_CR"));
    if (getenv("ARDSP_CR_BIG")) v3_cr_big = (float)atof(getenv("ARDSP_CR_BIG"));
    if (getenv("ARDSP_CR_AGREE")) v3_cr_agree = (float)atof(getenv("ARDSP_CR_AGREE"));
    if (getenv("ARDSP_CR_NEAR")) v3_cr_near = (float)atof(getenv("ARDSP_CR_NEAR"));
    if (getenv("ARDSP_CI")) v3_ci = atoi(getenv("ARDSP_CI"));
    if (getenv("ARDSP_CI_BIG")) v3_ci_big = (float)atof(getenv("ARDSP_CI_BIG"));
    if (getenv("ARDSP_CI_W")) v3_ci_w = (float)atof(getenv("ARDSP_CI_W"));
    if (getenv("ARDSP_CI_AGREE")) v3_ci_agree = (float)atof(getenv("ARDSP_CI_AGREE"));
    if (getenv("ARDSP_HOLD_DB")) v3_hold_db = (float)atof(getenv("ARDSP_HOLD_DB"));
    v3_hold_rip = (float)pow(10.0, -((getenv("ARDSP_HOLD_CN") ? atof(getenv("ARDSP_HOLD_CN")) : 8.0) + 3.0) / 20.0);
    if (getenv("ARDSP_RXSNR")) v3_rxsnr = atoi(getenv("ARDSP_RXSNR"));
    if (getenv("ARDSP_RXG")) v3_rxg = (float)atof(getenv("ARDSP_RXG"));
    if (getenv("ARDSP_RXGW")) v3_rxgw = (float)atof(getenv("ARDSP_RXGW"));
    v3_rip_on = (float)pow(10.0, -((getenv("ARDSP_RXCN") ? atof(getenv("ARDSP_RXCN")) : v3_rxsnr ? 15.0 : 16.0) + 3.0) / 20.0);
    v3_rip_off = v3_rip_on * (float)pow(10.0, -(getenv("ARDSP_RXHYST") ? atof(getenv("ARDSP_RXHYST")) : 1.0) / 20.0);
    {   // (the colour gate: ARDSP_CGCN dB of video SNR, default 11, open again above it + ARDSP_CGHYST, 1: v3_cg_weak)
        const double cg = getenv("ARDSP_CGCN") ? atof(getenv("ARDSP_CGCN")) : 11.0, h = getenv("ARDSP_CGHYST") ? atof(getenv("ARDSP_CGHYST")) : 1.0;
        v3_cg_on = (float)pow(10.0, -(cg + 3.0) / 20.0); v3_cg_off = v3_cg_on * (float)pow(10.0, -h / 20.0);
    }
    __atomic_store_n(&v3_rx_done, 1, __ATOMIC_RELEASE);
}
// Is the signal weak (the weak-signal assist and the reception experiments act)? Above the FM threshold the picture's
// noise goes with C/N and with the deviation squared: at the same C/N a VTX of 1.19 MHz / 40 IRE (BetaFPV) has
// 20 log(1.9 / 1.19) = 4.1 dB less video SNR than one of 1.9 (the owner's). So the test is on the video SNR,
//   cn + ARDSP_RXGW x 20 log(G / ARDSP_RXG)
// cn: the envelope-ripple estimate (-20 log ripple - 3); G: the measured 40 IRE in MHz once the levels are known
// (ARDSP_RXG, 1.9: the owner's VTX); on below ARDSP_RXCN (15) dB, off again above ARDSP_RXCN + ARDSP_RXHYST (1) dB.
// Measured (make rxbench, deviation scaled x1 / 0.8 / 0.63, assist always on against off): the assist starts to pay at
// 13.75 / 15.5 / 17.45 dB of true C/N, 1.75 and 3.7 dB apart (20 log: 1.9 and 4.0), i.e. at 15.4 / 16.7 / 18.1 dB of
// the estimate, which reads high there (about 0.7 dB per dB): ARDSP_RXGW 0.7 puts all three at 15.3. Above that point
// the assist costs about 0.9 dB of PSNR per dB, hence the narrow hysteresis. ARDSP_RXSNR=0: the C/N test without
// hysteresis, as until 0.1.0-beta4 (estimated C/N below ARDSP_RXCN, then 16). Called once per frame by the plan, in
// frame order.
static int v3_rx_weak(ardsp_t *d) {
    if (!v3_rxsnr) return d->ripple > v3_rip_on;
    float q = 1.0f;
    if (d->lev_init && d->g > 0.8) { q = powf(v3_rxg / (float)d->g, v3_rxgw); q = q < 0.5f ? 0.5f : q > 2.0f ? 2.0f : q; }
    const float r = d->ripple * q;
    if (r > v3_rip_on) d->lowsnr = 1; else if (r < v3_rip_off) d->lowsnr = 0;
    return d->lowsnr;
}
// Weak for the DMA wide colour gate (dma_wide.inc): the same video SNR as v3_rx_weak (the envelope's C/N less ARDSP_RXGW x
// 20 log(ARDSP_RXG / G)), its own level: the weak gate (0.2, 0.35) below ARDSP_CGCN (11) dB, the strong one (0.05,
// 0.15) again above 12. Measured (2026-12-10, box recording book.bin, envelope C/N 21 dB, G 1.47 MHz: video SNR =
// envelope - 1.56 dB; white noise added to the reads, RX_DMANOISE 0 .. 22): chroma error against the clean picture
// (rms, Cb / Cr levels; black and white 12.7), weak gate / strong gate: 21.1 dB 6.2 / 2.4, 17.1 7.2 / 3.7, 14.7 7.7 /
// 5.0, 12.9 8.1 / 6.6, 11.4 8.6 / 8.6, 10.1 9.4 / 11.1, 8.8 11.0 / 14.7 (envelope C/N). At 11.4 the strong gate's
// noise colour shows as speckle, at 12.9 hardly: so the strong gate down to 12.6 dB of envelope C/N for that VTX.
// One transmitter only; whether the deviation's weight fits the colour as it fits the luma is not measured.
static int v3_cg_weak(ardsp_t *d) {
    float q = 1.0f;
    if (v3_rxsnr && d->lev_init && d->g > 0.8) { q = powf(v3_rxg / (float)d->g, v3_rxgw); q = q < 0.5f ? 0.5f : q > 2.0f ? 2.0f : q; }
    const float r = d->ripple * q;
    if (r > v3_cg_on) d->cglow = 1; else if (r < v3_cg_off) d->cglow = 0;
    return d->cglow;
}
static volatile int v3_clast = -1;      // the phase of the last long stretch (any worker): fixes the four possible values
#define V3P(k) do { if (v3prof_on) { int64_t tn_ = prof_ns(); v3prof[k] += tn_ - tp_; tp_ = tn_; } } while (0)
// This CPU's caches are small (32 KB, then straight to a shared 512 KB), and a whole frame's working data is far
// larger: passes over the whole frame ran at memory speed. So the frame is worked through in chunks of V3_CL lines,
// every stage following right behind the one before it, and the per-step working data lives in small circular
// windows that stay in the first-level cache. Only what the phase vote needs is kept for the whole frame.
#define V3_CL 12                                  // lines per chunk (even); 180 steps
#define V3_WIN 512                                // working window in steps (power of two, > chunk + stage lags)
#define W_(i) ((i) & (V3_WIN - 1))
struct v3step { float fs3, fv, cu, cv; uint32_t ok; };
struct v3pre { float r, i, w, e; };
struct ardsp_v3scratch {
    // whole frame: written in the first sweep, read in the second
    int32_t th[V3_MAXS], A[V3_MAXS];
    float tm[V3_MAXS], dtx[256];
    uint8_t stv[V3_MAXS], ph[V3_MAXS], sg[V3_MAXS], kk[V3_MAXS], zn[V3_MAXS], la[V3_MAXS];
    uint8_t hf[V3_MAXS];                                    // step filled in across a pause (see the hole policy)
    uint16_t sidx[V3_MAXS];                                 // colour notch: table index per step
    float a2s[V3_MAXS];                                     // (ARDSP_CR / ARDSP_CI) |z|^2 of each sample / the mean's
    int hk[V3_SEGS][2][125];
    // working windows
    float pre[V3_CL * 15], pim[V3_CL * 15];
    float f1[V3_WIN];
    struct v3step st[V3_WIN];
    struct v3pre pz[V3_WIN];                                // prefix sums of the chroma products
    float qr[V3_WIN], qi[V3_WIN];                           // PAL: prefix sums of e^(-2j theta) of the same steps (v3_palimg)
};
ardsp_v3scratch_t *ardsp_v3_scratch_new(void) { return calloc(1, sizeof(struct ardsp_v3scratch)); }

int ardsp_v3_plan(ardsp_t *d, ardsp_tb3_t *tb, const uint16_t *lines, int nl, uint32_t endstamp,
                  ardsp_v3plan_t *pl, int cap) {
    if (nl < 2 || nl > 253) return 0;
    v3_rx_init();
    if (tb->perline) {   // per-line antenna selection: each stream line's chain (pl->chl)
        if (tb->plmask & 0x100) {   // from the header: the chain after each line pause (a stamp jump of over 1000 cycles)
            // A line's stamp is taken before its pause and its reads come after it, so the jump shows between the stamp
            // of the line that paused and the next stamp: that line already has the new chain. (Counted from the jump
            // before it, as until 0.1.0-beta4-test1+perlinefix2, every chain change was one line late.)
            int k = 0;
            for (int L = 0; L < nl; L++) {
                if ((uint16_t)((L + 1 < nl ? lines[16 * (L + 1)] : (uint16_t)endstamp) - lines[16 * L]) > 1000) k++;
                pl->chl[L] = (uint8_t)(k == 0 ? tb->ant & 1 : k <= 8 ? (tb->plmask >> (k - 1)) & 1 : (tb->plmask >> 7) & 1);
            }
        } else for (int L = 0; L < nl; L++) pl->chl[L] = (uint8_t)(lines[16 * L] & 1);   // (the first per-line image)
    }
    // 64-bit end stamp, then line stamps backwards: nxt = stamp of the following line (or the end stamp)
    if (tb->have && endstamp < tb->raw_last) tb->hi += 1ull << 32;
    tb->raw_last = endstamp;
    {
        int64_t cur = (int64_t)(tb->hi | endstamp);
        for (int L = nl - 1; L >= 0; L--) { pl->nxt[L] = cur; cur -= (int64_t)((uint32_t)(cur - lines[16 * L]) & 0xffffu); }
    }
    // The register reads run on the 200 MHz bus clock: they complete on every second CPU cycle only, always the
    // same ones, while the time stamps (mcycle) are taken on whatever cycle the instruction lands on. A line whose
    // period is odd therefore changes the distance between the stamp and the reads it refers to by one cycle (7/125
    // of a native sample). Rounding every stamp to the bus clock removes that: nxt[] becomes the reads' reference.
    // (Measured on constant-frequency stretches: with the plain stamps one line in four of the burst firmware, whose
    // loop has an odd period there, had its 2-or-3-sample decisions wrong at 14 of the 125 read phases.)
    {
        static int par = -1;
        if (par < 0) { const char *e = getenv("ARDSP_PAR"); par = e ? atoi(e) : 0; }
        if (par < 2) for (int L = 0; L < nl; L++) pl->nxt[L] -= (pl->nxt[L] ^ par) & 1;
    }
    // This frame's read period in cycles (rc): a line is 15 reads and 7 cycles of its own (696 / 698: 46). Chain B's
    // read (BB+0xe74's high half: load, shift, store, where A's is load, store) may take longer on the bus; whatever it
    // takes, the stamps tell: the most common period of the lines without a pause. Every step of a frame with rc != 46
    // goes through the plain C paths (the vector ones assume 46); with rc = 46 nothing changes. ARDSP_RC: fixed value.
    {
        static int rcf = -1;
        if (rcf < 0) { const char *e = getenv("ARDSP_RC"); rcf = e ? atoi(e) : 0; }
        int rh[16] = {0}, rn = 0;
        for (int L = 1; L < nl; L++) {
            const int64_t dd = pl->nxt[L] - pl->nxt[L - 1];
            if (dd < 600 || dd > 900) continue;
            const int r = (int)lrint((double)(dd - 7) / 15.0) - 40;
            if (r >= 0 && r < 16) { rh[r]++; rn++; }
        }
        int rb = 6; for (int r = 0; r < 16; r++) if (rh[r] > rh[rb]) rb = r;
        pl->rc = rcf >= 40 && rcf <= 55 ? rcf : rn >= 8 ? 40 + rb : (d->rc_last ? d->rc_last : 46);
        d->rc_last = pl->rc;
    }
    const int rc = pl->rc;
    {   // ARDSP_ODDLINE (on by default since the 2026-12-03 box test; =0 for the old timing): the radio reads chain B, and both chains per line, two stream
        // lines a turn of its loop (aa_capture_sync_b, _bl, _pl), and the turn's own instructions (4) come after the
        // second line's reads, before the next stamp: that line is 6 cycles longer (727 / 733 at 48 cycles a read) and
        // its reads end that much earlier before the stamp that follows them. Taken as ending at that stamp (as every
        // line was), every other line of such a frame had its 2-or-3-sample decisions made at a phase ~45 / 125 off:
        // twice the luma noise of chain A's frames (hold B, FRAME's B frames and every PER LINE frame). The difference
        // is measured per frame from the stamps (the commonest period of each line parity); chain A's frames (46
        // cycles, four lines a turn, 696 .. 698) are left as they are.
        static int ol = -1;
        if (ol < 0) { const char *e = getenv("ARDSP_ODDLINE"); ol = e ? atoi(e) : 1; }
        if (ol == 1 && rc != 46) {
            int hc[2][32]; memset(hc, 0, sizeof hc);
            for (int L = 1; L + 1 < nl; L++) {
                const int r = (int)(uint16_t)(lines[16 * (L + 1)] - lines[16 * L]) - 15 * rc;
                if (r >= 0 && r < 32) hc[L & 1][r]++;
            }
            int be = 0, bo = 0;
            for (int r = 1; r < 32; r++) { if (hc[0][r] > hc[0][be]) be = r; if (hc[1][r] > hc[1][bo]) bo = r; }
            if (hc[0][be] >= 8 && hc[1][bo] >= 8 && bo - be >= -12 && bo - be <= 12) d->odd_d = bo - be;
            if (d->odd_d) for (int L = 1; L < nl; L += 2) pl->nxt[L] -= d->odd_d;
        }
    }
    {   // ARDSP_CHDLY: chain B's samples this many cycles later than chain A's (0, the default: the two chains share the
        // receiver's sample clock). For the box test of per-line diversity's colour; a line of chain B is read as
        // having been taken that much earlier.
        static int chd = -99999;
        if (chd == -99999) { const char *e = getenv("ARDSP_CHDLY"); chd = e ? atoi(e) : 0; }
        if (chd) for (int L = 0; L < nl; L++) if (tb->perline ? pl->chl[L] : (tb->ant & 1)) pl->nxt[L] -= chd;
    }
    const int64_t t0 = pl->nxt[0] - 14 * rc;                       // read time of the frame's first sample
    d->unit_mhz = V3_FR_MHZ / 65536.0f; d->wrap_mhz = V3_FR_MHZ;
    float fr_amp = 0, fr_rip = -1;                                 // this frame's carrier level and envelope ripple (fade hold)
    {   // level diagnostics and I/Q DC offset
        int cl = 0, cnt = 0, dn = 0, dnb = 0, cntc[2] = {0, 0}; float am = 0, amc[2] = {0, 0}, si = 0, sq = 0, sib = 0, sqb = 0, thr = 0.4f * d->amp;
        const float off = 0.25f * d->amp;
        for (int L = 0; L < nl; L += 2) {
            int weak = 0; const int chl = tb->perline ? pl->chl[L] : tb->ant & 1;
            for (int j = 3; j < 16; j += 6) {
                uint16_t x = lines[16 * L + j];
                int I = (int8_t)(x & 0xff), Q = (int8_t)(x >> 8), ai = abs(I), aq = abs(Q);
                float a = (ai > aq ? ai + 0.4f * aq : aq + 0.4f * ai);
                cl += (ai >= 126 || aq >= 126); am += a; cnt++; weak += a < off; amc[chl] += a; cntc[chl]++;
                if (x != lines[16 * L + j - 1] && a > thr) { si += I; sq += Q; dn++; if (chl) { sib += I; sqb += Q; dnb++; } }
            }
            // Sweep mode: the receiver switches off for about a line when its measurement step restarts. Six
            // sampled stream lines in a row (22 us) without signal = such a hole; its start time is kept and turned
            // into a place in the field below (for the caller's control of the step length, ardsp_hole()).
            // (A candidate is taken when its run ends, or at nine sampled lines; the place decides below whether it
            // is one: see "broad pulses".)
            if (weak == 3) {
                if (d->hole_run++ == 0) d->hole_t0 = pl->nxt[L];
                if (d->hole_run == 9 && d->hole_qk < 8) { d->hole_qt[d->hole_qk] = d->hole_t0; d->hole_qn[d->hole_qk++] = 9; }
            } else {
                if (d->hole_run >= 6 && d->hole_run < 9 && d->hole_qk < 8) { d->hole_qt[d->hole_qk] = d->hole_t0; d->hole_qn[d->hole_qk++] = d->hole_run; }
                d->hole_run = 0;
            }
        }
        d->amp += 0.05f * (am / cnt - d->amp); d->clip += 0.05f * (100.0f * cl / cnt - d->clip);
        for (int c = 0; c < 2; c++) if (cntc[c] >= 6) d->amp_ch[c] += 0.05f * (amc[c] / cntc[c] - d->amp_ch[c]);   // (each chain on its own lines)
        // (one offset per receive chain: with antenna diversity, stream mode 25, the chain changes from frame to frame)
        if (!tb->perline) { if (dn > 50) { float *o = d->dcx[tb->ant & 1]; o[0] += 0.02f * (si / dn - o[0]); o[1] += 0.02f * (sq / dn - o[1]); } }
        else {   // (per-line chains: each chain's own lines)
            const int dna = dn - dnb;
            if (dna > 25) { float *o = d->dcx[0]; o[0] += 0.02f * ((si - sib) / dna - o[0]); o[1] += 0.02f * ((sq - sqb) / dna - o[1]); }
            if (dnb > 25) { float *o = d->dcx[1]; o[0] += 0.02f * (sib / dnb - o[0]); o[1] += 0.02f * (sqb / dnb - o[1]); }
        }
        fr_amp = cnt ? am / cnt : 0;
    }
    {   // carrier-to-noise estimate: FM has a constant envelope, so the amplitude ripple inside one 15-sample line is
        // additive noise wherever the picture is flat. Take the 20th percentile over every 4th line.
        // I/Q balance. The tap's I is 3.6 % larger than its Q and the two are 4.2 deg short of a right angle (the same
        // on both receive chains, at every gain; measured on raw stream recordings, offsets removed, as the power
        // ratio and the correlation of I and Q, which are 1 and 0 for a clean FM carrier). On an FM carrier that is
        // an image 27.7 dB down: a phase error of +-0.04 rad turning at twice the carrier's own rate, which the
        // 2-or-3-sample steps turn into a fine pattern of several grey levels - the grain that did not depend on the
        // signal level. Q is put right
        // before anything else: Q' = Q + a Q + b I. The two numbers are also measured as it runs (I and Q of a
        // constant-envelope signal must have the same power and no correlation), slowly, and kept close to the
        // measured ones; ARDSP_IQBAL=0: off, 1: the fixed numbers.
        int hist[64] = {0}, tot = 0;
        const float qa = d->iqbal ? d->iq_a : 0, qb = d->iqbal ? d->iq_b : 0;
        double sii = 0, sqq = 0, siq = 0; int sn = 0;
        for (int L = 1; L < nl; L += 4) {
            const uint16_t *p = lines + 16 * L; float s1 = 0, s2 = 0, li = 0, lq = 0, lx = 0; int frozen = 0, clipd = 0;
            const int chr = tb->perline ? pl->chl[L] : tb->ant & 1; const float oi = d->dcx[chr][0], oq = d->dcx[chr][1];
            for (int j = 1; j < 16; j++) {
                const int ri = (int8_t)(p[j] & 0xff), rq = (int8_t)(p[j] >> 8);
                float I = (float)ri - oi, Q0 = (float)rq - oq, Q = Q0 + qa * Q0 + qb * I, a = sqrtf(I * I + Q * Q);
                s1 += a; s2 += a * a; frozen |= (j > 1 && p[j] == p[j - 1]);
                li += I * I; lq += Q0 * Q0; lx += I * Q0; clipd |= (ri >= 126 || ri <= -126 || rq >= 126 || rq <= -126);
            }
            float mean = s1 * (1.0f / 15), var = s2 * (1.0f / 15) - mean * mean;
            if (frozen || mean < 4) continue;
            if (!clipd && mean > 0.6f * d->amp) { sii += li; sqq += lq; siq += lx; sn += 15; }
            int b = (int)(sqrtf(var > 0 ? var : 0) / mean * 200.0f); if (b > 63) b = 63;
            hist[b]++; tot++;
        }
        d->rip_fr = -1;                                                  // (too few groups to tell: see fade_vote)
        if (tot >= 20) {
            int acc = 0, b = 0;
            while (b < 63 && (acc += hist[b]) * 5 < tot) b++;
            d->ripple += 0.02f * (((float)b + 0.5f) / 200.0f - d->ripple); fr_rip = ((float)b + 0.5f) / 200.0f; d->rip_fr = fr_rip;
        }
        if (d->iqbal == 2 && sn >= 300 && sqq > 0 && sii > 0) {
            const double r = sii / sqq, x = siq / sqrt(sii * sqq);          // this frame's power ratio and correlation
            if (r > 0.8 && r < 1.3 && x > -0.2 && x < 0.2) {
                d->iq_r += 0.002 * (r - d->iq_r); d->iq_x += 0.002 * (x - d->iq_x);
                const double g = sqrt(d->iq_r), c = sqrt(1.0 - d->iq_x * d->iq_x);
                d->iq_a = (float)(g / c - 1.0); d->iq_b = (float)(-d->iq_x / c);
            }
        }
    }
    {   // ARDSP_LHOLD=C/N dB (diversity option, 0 = off, the default): a stream line whose own carrier-to-noise estimate
        // (envelope ripple of its 15 samples, the estimate above) is below that, or whose carrier is under a quarter of
        // the running level, gives no samples: the picture keeps the field before there (the pixels without samples
        // do already). With per-line diversity both chains were bad at that moment: the last good picture of that
        // place is shown instead of noise. No delay (the field before is in the field store anyway).
        static float lh = -1; static float lhr;
        if (lh < 0) { const char *e = getenv("ARDSP_LHOLD"); lh = e ? (float)atof(e) : 0; lhr = (float)pow(10.0, -(lh + 3.0) / 20.0); }
        pl->nbad = 0;
        if (lh > 0 && d->lev_init) {
            const float amin = 0.25f * d->amp;
            for (int L = 0; L < nl; L++) {
                const uint16_t *p = lines + 16 * L; const int chr = tb->perline ? pl->chl[L] : tb->ant & 1;
                const float oi = d->dcx[chr][0], oq = d->dcx[chr][1]; float s1 = 0, s2 = 0;
                for (int j = 1; j < 16; j++) {
                    const float I = (float)(int8_t)(p[j] & 0xff) - oi, Q = (float)(int8_t)(p[j] >> 8) - oq, a = sqrtf(I * I + Q * Q);
                    s1 += a; s2 += a * a;
                }
                const float mean = s1 * (1.0f / 15), var = s2 * (1.0f / 15) - mean * mean;
                pl->lbad[L] = (uint8_t)(mean < amin || sqrtf(var > 0 ? var : 0) > lhr * mean);
            }
            // (the sync stays: the lines around each pause, which start 2.2 us after the sync edge, are always kept -
            // the pause line and the three before it (~5 us), and the frame's last three, before its end gap)
            for (int L = 0; L < nl; L++) {
                const int pause = (uint16_t)((L + 1 < nl ? lines[16 * (L + 1)] : (uint16_t)endstamp) - lines[16 * L]) > 1000;
                if (pause || L + 1 >= nl) for (int k = L - 3; k <= L; k++) if (k >= 0) pl->lbad[k] = 0;
            }
            for (int L = 0; L < nl; L++) pl->nbad += pl->lbad[L];
        }
    }
    {   // ARDSP_POSTPAUSE = cycles (9, the default; 0 = off): the first stream lines after a line pause, in frames of chain B's
        // and per-line diversity's loops (48-cycle reads). Field report 2026-12-03: a strip of isolated bright and
        // coloured dots in the picture's first ~25 columns, a row of them every few lines, with PER LINE (worst), hold B
        // and FRAME's B frames, never with chain A. On the radio these loops' first stream lines after a pause are often
        // 20 - 45 cycles longer than their others (727 / 733 -> 753 .. 773; chain A's loop: 3 - 5 at most): the loop is
        // held up for a while after the pause's cache and USB work, and the delays fall inside the line (on hold B at
        // the 32-byte boundaries of the loop's code; not at the same reads in every line or loop). The stamps tell only
        // the total: the reads were taken as evenly spaced up to the next stamp, and some of their 2-or-3-sample
        // decisions came out wrong - one bright or dark dot each (and its colour). Such a line (one of the four after a
        // pause, longer than its parity's commonest period by this many cycles or more) still feeds the line timing
        // (left out, the sync was found on 91 instead of 98 % of the lines), but gives the picture nothing: its pixels
        // keep the field before, brightness and colour (output samples' ok bit 2). Replays of the 2026-12-03 stream recordings, share of
        // speckled pixels in the picture's first 32 columns: hold B 0.57 -> 0.14 %, FRAME 0.59 -> 0.15 %, PER LINE
        // 1.18 -> 0.47 % (chain A alone 0.13 %, the picture's middle 0.7 %). Chain A's frames are left as they are.
        static int pp = -1;
        if (pp < 0) { const char *e = getenv("ARDSP_POSTPAUSE"); pp = e ? atoi(e) : 9; }
        pl->npb = 0;
        if (pp > 0 && rc != 46 && (tb->perline || (tb->ant & 1))) {
            int hc[2][32]; memset(hc, 0, sizeof hc);
            for (int L = 1; L + 1 < nl; L++) {
                const int r = (int)(uint16_t)(lines[16 * (L + 1)] - lines[16 * L]) - 15 * rc;
                if (r >= 0 && r < 32) hc[L & 1][r]++;
            }
            int bm[2] = {0, 0};
            for (int q = 0; q < 2; q++) for (int r = 1; r < 32; r++) if (hc[q][r] > hc[q][bm[q]]) bm[q] = r;
            if (hc[0][bm[0]] >= 8 && hc[1][bm[1]] >= 8) {
                int since = 99;
                for (int L = 0; L < nl; L++) {
                    pl->ppb[L] = 0;
                    if (L + 1 >= nl) continue;
                    const int g = (int)(uint16_t)(lines[16 * (L + 1)] - lines[16 * L]);
                    if (g > 1000) { since = 0; continue; }
                    if (++since <= 4 && g - 15 * rc - bm[L & 1] >= pp) { pl->ppb[L] = 1; pl->npb++; }
                }
            }
        }
    }
    {   // fade hold (ardsp_set_fade_hold): a frame whose own C/N estimate is below ARDSP_HOLD_CN (8 dB) while its carrier
        // is more than ARDSP_HOLD_DB (6) dB below its running level (followed slowly, and not while faded) is a fade:
        // for at most the hold time in a row such frames give no samples at all; the picture keeps the field before
        // there and the line timing coasts. (Both tests: a dip of the carrier alone, with the picture still good, is
        // not held; nor is a signal that is weak all the time.)
        pl->hold = 0;
        if (d->hold_ms > 0) {
            if (d->amp_ref <= 0) d->amp_ref = fr_amp;
            const double us = (double)(pl->nxt[nl - 1] - pl->nxt[0]) / 400.0 + 4.0;   // (the frame's span, us)
            const int bad = fr_rip > v3_hold_rip || (fr_rip < 0 && fr_amp < 0.1f * d->amp_ref);   // (fr_rip < 0: too few lines to tell)
            if (d->lev_init && bad && fr_amp < d->amp_ref * (float)pow(10.0, -v3_hold_db / 20.0)) {
                d->hold_us += us; pl->hold = d->hold_us <= 1000.0 * d->hold_ms; d->held_frames += (uint64_t)pl->hold;
            } else { d->hold_us = 0; if (!bad) d->amp_ref += 0.002f * (fr_amp - d->amp_ref); }
        } else d->amp_ref = 0;
    }
    // The levels and the window centre as one snapshot: the tracker may be moving them for a receive filter / LO change
    // (ardsp_set_rxfilter, rf_apply in ardsp.c). While such a change is pending, its shift (rf_dl) widens the ranges below.
    double Sc_; int32_t Ct_; int rf_pend, nar; double rf_dl;
    for (;;) {
        const int s0 = __atomic_load_n(&d->rf_seq, __ATOMIC_ACQUIRE);
        if (s0 & 1) continue;
        Sc_ = d->Sc; Ct_ = d->Ct; nar = d->narrow;
        rf_pend = __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE) != __atomic_load_n(&d->rf_done, __ATOMIC_ACQUIRE);
        rf_dl = rf_pend ? d->rf_dmhz : 0;
        if (__atomic_load_n(&d->rf_seq, __ATOMIC_ACQUIRE) == s0) break;
    }
    if (rf_pend) Ct_ += (int32_t)lrint(0.5 * rf_dl / d->unit_mhz);       // (the coarse window halfway)
    {   // (ARDSP_NPROFILE=0: the narrow filter's samples decoded as the wide filter's - the prototype's picture, for A/B)
        static int np = -1; if (np < 0) np = getenv("ARDSP_NPROFILE") ? atoi(getenv("ARDSP_NPROFILE")) != 0 : 1;
        nar = nar && np;
    }
    pl->narrow = nar;
    pl->nl = nl; pl->t0 = t0; pl->Ct = rc == 46 ? Ct_ : (int32_t)lrint(Ct_ * (rc / 46.0)); pl->vsmooth = d->vsmooth;   // (Ct: per 46-cycle step)
    pl->g = (float)d->g; pl->edgedir = d->edgedir;
    pl->qa = d->iqbal ? (int)lrintf(4096.0f * d->iq_a) : 0; pl->qb = d->iqbal ? (int)lrintf(4096.0f * d->iq_b) : 0;
    pl->lev_ok = d->lev_init && d->lev_good >= 60 && d->g > 0.8;
    {   // reception experiments: while the signal is weak (v3_rx_weak(): video SNR below ARDSP_RXCN dB)
        v3_rx_init();
        const int wk = d->weak_assist, weak = v3_rx_weak(d);
        d->lowsnr_now = weak;                                      // (the tracker's part, the stronger noise filter, follows it)
        pl->cr = v3_cr >= 0 ? v3_cr : 3;                          // (click repair: on while weak, assist or not)
        if (v3_cr < 0 && d->ws_cr == 0) pl->cr = wk;               // (the menu's Click repair OFF: the older rule, assist only)
        {   // (the narrow filter's picture: from a lower C/N on. make rxbench --recs ntsc-n1,ntsc-n2, 2026-12-04: CR=3 costs
            // 0.5 dB of PSNR at 12 dB of C/N and 0.2 at 10, gains from 8 down: +4 .. +10 points of lines kept at 6 - 4 dB.
            // ARDSP_NCR_CN: below this estimated C/N, 10.5 dB, the plan's envelope-ripple estimate)
            static float ncr_rip = -1;
            if (ncr_rip < 0) ncr_rip = (float)pow(10.0, -((getenv("ARDSP_NCR_CN") ? atof(getenv("ARDSP_NCR_CN")) : 10.5) + 3.0) / 20.0);
            if (nar && v3_cr < 0 && d->ws_cr != 0 && !(d->ripple > ncr_rip)) pl->cr = 0;
        }
        const int l5on = v3_l5low_env ? v3_l5low_on : wk;
        pl->lowcn = (pl->cr || v3_ci || l5on || d->nrauto || wk) && weak; pl->amp2 = d->amp * d->amp;
        pl->l5x = l5on && pl->lowcn; d->weak_active = pl->lowcn;
        {   // narrow filter (ARDSP_NLUMA): its luma filter, 0 = the usual one, 1 = the weak-signal assist's softer one always
            // (default), 2 = that one while weak. make rxbench on the narrow recordings (ntsc-n1, ntsc-n2), 2026-12-03:
            // +0.4 .. +1.2 dB of luma PSNR from 12 down to 3 dB of C/N, lines and lock as with the usual filter; against
            // the wide filter's picture of the same scene the luma error drops 9 - 14 % (clean, 10 and 7 dB).
            static int nl5 = -1; if (nl5 < 0) nl5 = getenv("ARDSP_NLUMA") ? atoi(getenv("ARDSP_NLUMA")) : 1;
            if (nar && (nl5 == 1 || (nl5 == 2 && weak))) pl->l5x = 1;
        }
    }
    { float t = d->ampgate * d->amp * 16.0f; pl->a2thr = (int32_t)(t * t); }
    { float t = d->recgate * d->amp * 16.0f; pl->a2rec = (int32_t)(t * t); }
    pl->f_lo = (float)(Sc_ - d->r_lo * d->g); pl->f_hi = (float)(Sc_ + d->r_hi * d->g);
    {   // colour subcarrier: cycles per native sample as a 32-bit phase step; gain lost by a step that averages
        // k native samples (Dirichlet kernel), compensated when it is not too deep
        double x = (d->pal ? 4.43361875 : 3.579545) / 22.4;
        pl->chroma = d->colour; pl->kn = (uint32_t)(x * 4294967296.0);
        pl->palimg = d->pal && !d->legacy && (d->palcol & 4);      // (v3_palimg; LEGACY keeps 0.1.0's chroma)
        for (int k = 0; k < 8; k++) {
            double dk = k >= 1 ? sin(M_PI * x * k) / (k * sin(M_PI * x)) : 0;
            pl->gk[k] = dk > 0.3 ? (float)(1.0 / dk) : 0;
        }
    }
    {   // unwrap helpers, in angle units: `over` = height of the top band that can be wrapped over-white (from just
        // above the sync tip to the window top), `bright` = distance from the window bottom to mid grey
        double u = d->unit_mhz, g = d->g > 0.5 ? d->g : 1.8;
        double tip_top = d->lev_init ? Sc_ + 0.35 * g : 1e9;                     // no sync levels yet: feature off
        double top = Ct_ * u + V3_FR_MHZ / 2, bot = Ct_ * u - V3_FR_MHZ / 2;
        double mid = d->lev_init ? Sc_ - g - 1.25 * g : -1e9;                    // 50 IRE
        pl->over = top > tip_top ? (int32_t)((top - tip_top) / u) : 0;
        pl->bright = mid > bot ? (int32_t)((mid - bot) / u) : 0;
        if (rc != 46) { pl->over = (int32_t)lrint(pl->over * (rc / 46.0)); pl->bright = (int32_t)lrint(pl->bright * (rc / 46.0)); }
    }
    pl->dI = d->dc_off ? 0 : (int)lrintf(16.0f * d->dcx[tb->ant & 1][0]); pl->dQ = d->dc_off ? 0 : (int)lrintf(16.0f * d->dcx[tb->ant & 1][1]);
    pl->perline = tb->perline;
    for (int c = 0; c < 2; c++) { pl->dIc[c] = d->dc_off ? 0 : (int)lrintf(16.0f * d->dcx[c][0]); pl->dQc[c] = d->dc_off ? 0 : (int)lrintf(16.0f * d->dcx[c][1]); }
    // grid bookkeeping: first step mid time is 23 cycles after t0, the last one 23 before the last sample
    const double step = 400e6 / d->fs, tm1 = 0.5 * rc, tend = (double)(pl->nxt[nl - 1] - t0) - 0.5 * rc;
    // The output grid continues exactly from the frame before. After a hole in the stream (frames lost on the way or
    // dropped because the receiver was behind) the missing stretch is NOT cut out: pl->fill tells the caller how
    // many empty grid samples to put in front of this frame, so that the line and field timing downstream stay
    // right. (Cutting it out shifted every sync pulse by a fraction of a line: lock lost for no reason.) Only after
    // a very long hole (100 ms) the grid starts afresh.
    double tg = tb->have ? tb->t_next : (double)t0;
    pl->fill = 0;
    {
        const double need = ((double)t0 - tg) / step;
        if (need > 840000.0 || need < -64.0) tg = (double)t0;
        else if (need > 1024.0) { pl->fill = (int)need - 32; tg += (double)pl->fill * step; }
    }
    int m_pre = (int)ceil(((double)t0 + tm1 - tg) / step); if (m_pre < 0) m_pre = 0; if (m_pre > cap) m_pre = cap;
    double tr0 = tg + m_pre * step - (double)t0;
    int m_main = (int)ceil((tend - tr0) / step); if (m_main < 0) m_main = 0; if (m_main > cap - m_pre) m_main = cap - m_pre;
    pl->m_pre = m_pre; pl->m_main = m_main; pl->tr0 = (float)tr0; pl->fstep = (float)step;
    pl->dbg_m = -1;
    if (d->stepdbg > 0 && d->stepdbg >= d->w_n && d->stepdbg < d->w_n + m_pre + m_main) pl->dbg_m = (int)(d->stepdbg - d->w_n);
    // The allowed frequency range is 0.2 MHz short of the 11.2 MHz a two-sample step can tell apart, and two things
    // want room outside the nominal sync tip .. white span: the overshoot of the sync's leading edge (above the
    // tip) and the overshoot of white lettering (below white). They never happen in the same place, so the range
    // sits high around the sync pulses and in the vertical interval, and low in the picture. The tracker's
    // flywheel says where the sync pulses are (to a fraction of a sample once it runs on the sync edge).
    pl->nsz = 0;
    {
        const double G = d->g, span = 5.8 * G < 11.0 ? 5.8 * G : 11.0;
        // Reach of the ranges (field report 2026-11-30; ARDSP_OSDWIN: bit 1 the reach, bit 2 the learned white extent;
        // 3 = both, the default; 0 = as before). The ranges were multiples of G, while the aliases they must keep apart
        // are fixed in MHz (11.2 for two samples, 7.47 for three). With a small deviation (G = 1.19 MHz measured on a
        // BetaFPV VTX, 1.9 on the owner's) the picture's ranges then ended at 178 / 144 IRE although the aliases
        // allowed 320 / 210, and that source's OSD white (175 IRE, up to 190 at the strokes) came out black. Now each
        // range reaches from its black end as far white-ward as its alias allows, and never less far than before (for
        // G of about 1.87 and more nothing changes): two samples 11.2 MHz from 0.2 MHz + 18 IRE above the sync tip,
        // three samples 7.47 MHz from the tip; without zones the same from that range's top (1.1 x 40 IRE above it).
        // Where a three-sample step cannot reach that far with one candidate (G above ~1.45 for an OSD white of 150
        // IRE), the source's own white extent decides: the workers note, on every 32nd stream line, whether the whitest
        // two-sample step outside the sync zones lies beyond 145 / 160 / 175 / 190 IRE (those steps are unique over
        // 11.2 MHz); where one of these is passed on 0.4 % of the lines or more (OSD lettering: 2 % on the BetaFPV
        // source; the owner's three recordings, camera white and OSD: 0.07 % at most), the three-sample ranges reach 30
        // IRE beyond it, at most as far as the two-sample ones. What lies beyond the alias there has two candidates,
        // settled by the neighbours in pass 3b as at the range's other end. Taken back after ~2 s without (20 counts
        // of 2000 lines); forgotten with the levels (lock lost, another channel).
        static int osdwin = -1;
        if (osdwin < 0) osdwin = getenv("ARDSP_OSDWIN") ? atoi(getenv("ARDSP_OSDWIN")) : 3;
        const double P3d = V3_FS_MHZ / 3.0;
        double zb = 5.45 * G, yb = d->k3_lo * G;                                       // picture: how far below Sc
        if (osdwin & 1) { if (11.0 - 0.44 * G > zb) zb = 11.0 - 0.44 * G; if (P3d - 0.01 > yb) yb = P3d - 0.01; }
        double wr = 0;                                                                 // learned reach below Sc (MHz)
        static const float wire[4] = {145, 160, 175, 190};
        pl->wl = NULL;
        for (int j = 0; j < 4; j++) pl->wt[j] = (float)(Sc_ - (1.0 + wire[j] / 40.0) * G);
        if (osdwin & 2) {
            uint32_t c[5]; for (int j = 0; j < 5; j++) c[j] = __atomic_load_n(&d->wl[j], __ATOMIC_RELAXED);
            if (!pl->lev_ok) { d->wl_hit = -1; d->wl_hold = 0; memcpy(d->wl_seen, c, sizeof c); }
            else {
                pl->wl = d->wl;
                const uint32_t n = c[4] - d->wl_seen[4];
                if (n >= 2000) {
                    int hit = -1;
                    for (int j = 0; j < 4; j++) if ((uint64_t)(c[j] - d->wl_seen[j]) * 250u >= n) hit = j;
                    const int was = d->wl_hit;
                    if (hit >= d->wl_hit) { d->wl_hit = hit; d->wl_hold = 0; }
                    else if (++d->wl_hold >= 20) { d->wl_hit = hit; d->wl_hold = 0; }
                    if (d->dbg && d->wl_hit != was)
                        fprintf(stderr, "dbg: white extent %d -> %d IRE (lines beyond 145 / 160 / 175 / 190 IRE: %.2f / %.2f / %.2f / %.2f %% of %u)" NL,
                                was >= 0 ? (int)wire[was] : 0, d->wl_hit >= 0 ? (int)wire[d->wl_hit] : 0, 100.0 * (c[0] - d->wl_seen[0]) / n,
                                100.0 * (c[1] - d->wl_seen[1]) / n, 100.0 * (c[2] - d->wl_seen[2]) / n, 100.0 * (c[3] - d->wl_seen[3]) / n, n);
                    memcpy(d->wl_seen, c, sizeof c);
                }
                if (d->wl_hit >= 0) wr = (1.0 + (wire[d->wl_hit] + 30.0) / 40.0) * G;
            }
        }
        if (wr > yb) yb = wr < zb ? wr : zb;
        pl->zlo[0] = (float)(Sc_ - zb); pl->zhi[0] = pl->zlo[0] + (float)span;            // picture
        pl->zlo[1] = (float)(Sc_ + d->ztop * G - span); pl->zhi[1] = (float)(Sc_ + d->ztop * G); // sync, vertical interval
        // Steps over three or more native samples can only tell frequencies 7.47 MHz (157 IRE) or less apart, so
        // for them the range is cut down to what can really occur at that place. Picture: 4 IRE above the sync
        // tip's level .. 44 IRE over white; only the extremes of edge overshoot (deeper than 13 IRE below blanking
        // against more than 21 IRE over white) are then still two-valued. Around the sync pulse and in the
        // vertical interval: 56 IRE below blanking .. 58 IRE above the tip, which is always single-valued. (The
        // picture's white end reaches further with ARDSP_OSDWIN, above.)
        pl->ylo[0] = (float)(Sc_ - yb); pl->yhi[0] = (float)(Sc_ - d->k3_hi * G);
        {   // OSD lettering (field report 2026-11-29, ARDSP_OSDFIX, 1 = on, the default; 0 = as before): levels for the
            // two-candidate rule in pass 3b. 20 IRE below blanking, and 80 IRE (white side). Only above a C/N of
            // ARDSP_OSDFIX_CN dB (12; the plan's envelope-ripple estimate): far below it, noise dips taken for strokes
            // made more white specks (synthetic, 9 dB estimated: 1.3 -> 1.6 % of the pixels).
            static int osdfix = -1; static float rip_max = 0;
            if (osdfix < 0) {
                osdfix = getenv("ARDSP_OSDFIX") ? atoi(getenv("ARDSP_OSDFIX")) != 0 : 1;
                rip_max = (float)pow(10.0, -((getenv("ARDSP_OSDFIX_CN") ? atof(getenv("ARDSP_OSDFIX_CN")) : 12.0) + 3.0) / 20.0);
            }
            pl->osdfix = osdfix && !(d->ripple > rip_max); pl->osd_b20 = (float)(Sc_ - 0.5 * G); pl->osd_w30 = (float)(Sc_ - 3.0 * G);
        }
        pl->ylo[1] = (float)(Sc_ - (2.4 - d->yup) * G); pl->yhi[1] = (float)(Sc_ + (1.45 + d->yup) * G);
        pl->ylo[2] = pl->f_lo; pl->yhi[2] = pl->f_hi;
        if (osdwin & 1) {   // no zones (one range for all): the same from its top, 1.1 x 40 IRE above the tip
            const double top = d->r_hi * G;
            if (10.8 - top > d->r_lo * G) pl->f_lo = (float)(Sc_ + top + 0.4 - 11.2);
            if (P3d - 0.01 - top > d->r_lo * G) pl->ylo[2] = (float)(Sc_ + top + 0.01 - P3d);
        }
        if (wr > 0) {       // (and the learned white extent, at most as far as its two-sample range)
            const double w2 = wr < Sc_ - pl->f_lo ? wr : Sc_ - pl->f_lo;
            if (Sc_ - w2 < pl->ylo[2]) pl->ylo[2] = (float)(Sc_ - w2);
        }
        // Only with a fresh vertical anchor (its pulses were seen in the last ~15 fields): with a stale one the
        // vertical interval would be taken for picture, its pulses cut off by the picture range and never found again.
        if (pl->lev_ok && !d->nozone && d->state == ST_TRACK && d->pll_fast == 0 && d->pll_age > 400 && d->line_len > 100
            && d->vlock && d->mp_age < 4000) {
            // (pub_*: the tracker's last line start, that line's number in its field, and whether that field is the
            // long one; written together at the end of every line)
            const double ns = d->pub_ls, ll = d->line_len, s0 = (double)d->w_n + pl->fill, s1 = s0 + m_pre + m_main;   // (+ fill: the empty samples the caller puts in front of this frame after a hole)
            const int fl0 = d->pub_fl, base = (d->pal ? 312 : 262), len0 = base + (d->pub_tg & 1), len1 = 2 * base + 1 - len0;
            double k = ceil((s0 - 2 * ll - ns) / ll);
            for (double e = ns + k * ll; e < s1 + ll && pl->nsz < 16; e += ll, k += 1) {
                // number of the line that starts at this edge; fields are alternately len0 and len1 lines long
                int fl = fl0 + (int)k;
                if (fl < 0) fl += len1; else if (fl >= len0) fl -= len0;
                if (fl < 0 || fl >= len0 + 1) continue;                                   // more than a field away: no zone
                const int vbi = fl < 19;                                                  // (the picture runs to the field's last line)
                const double t = tr0 + (e - (s0 + m_pre)) * step;                          // cycles from t0
                pl->zt0[pl->nsz] = (float)(t - d->zlead * 400.0);              // (lead-in: most of the front porch)
                pl->zt1[pl->nsz] = (float)(t + (vbi ? ll * step : 5.6e-6 * 400e6));        // the whole sync pulse
                pl->nsz++;
            }
        }
    }
    if (rf_pend) {
        // A receive filter / LO change is on its way (ardsp_set_rxfilter): this frame's samples may be on either side of
        // it, so every range covers both (each level shifted by rf_dl or not). The two-sample ranges (11.2 MHz) hold the
        // signal either way; the three-sample ones become two-valued where they overlap, settled by the neighbours.
        const float lo_ = (float)(rf_dl < 0 ? rf_dl : 0), hi_ = (float)(rf_dl > 0 ? rf_dl : 0);
        for (int z = 0; z < 3; z++) { pl->ylo[z] += lo_; pl->yhi[z] += hi_; }
        pl->f_hi += hi_; pl->osdfix = 0;
    } else if (nar) {
        // (make rxbench, ntsc-n1 / ntsc-n2 with noise, against the same samples decoded as the wide filter's - the
        // prototype: lines kept +12 .. +22 points at 5 - 6 dB of C/N, fields locked +16 .. +60 points at 4 - 5 dB; a
        // band of 5.5 MHz or none was worse in lines kept.)
        // Narrow receive filter (aa_engine.c): nothing reaches the demodulator from beyond the filter's edges, +-4.35 MHz
        // from the LO (-3 dB at +-4.3; vt is measured from the LO). Each three-sample range is cut to that band (and
        // the sync range moved down into it), so that it is single-valued: the plain phase step, no two candidates,
        // no OSD edge rule (its overshoots are not there: the filter took them).
        static float bh = -1;
        if (bh < 0) bh = getenv("ARDSP_NBAND") ? (float)atof(getenv("ARDSP_NBAND")) : 4.75f;   // (the band's half-width for the ranges, MHz)
        const float P3f = V3_FS_MHZ / 3.0f - 0.01f;
        for (int z = 0; z < 3 && bh > 0; z++) {                       // (ARDSP_NBAND=0: the ranges as in the wide filter)
            if (pl->yhi[z] > bh) pl->yhi[z] = bh;
            if (pl->ylo[z] < -bh) pl->ylo[z] = -bh;
            if (pl->yhi[z] - pl->ylo[z] > P3f) pl->ylo[z] = pl->yhi[z] - P3f;
        }
        static int nosd = -1; if (nosd < 0) nosd = getenv("ARDSP_NOSDFIX") ? atoi(getenv("ARDSP_NOSDFIX")) : 0;   // (1: keep the OSD edge rule)
        if (!nosd) pl->osdfix = 0;
    }
    // Where in the field did the receiver switch off? Broad pulses: with a dark picture the FM transmitter's carrier
    // (AC-coupled: the picture's mean moves it, here 0.78 MHz between the owner's scene and a covered lens) puts the
    // sync tip right on the receiver's notch at its LO (0 MHz; the sync tip is otherwise 0.5 - 0.6 MHz from it). The
    // 27 us broad pulses of the vertical interval then come out at 5 - 7 % of the carrier level, as weak as the
    // hole, 6 - 7 sampled lines each (22 us), and the first of them was taken for the hole: reported at field line 4
    // - 6 (8.6 - 9.6 lines before the parked place) and the real one, 10 lines later, not seen (one hole per 2 ms).
    // The step-length control then walked the real hole through the picture (box 2026-12-03, block_log2.txt: 74 length
    // writes in 53 s with the lens covered against 5 in 80 s open, the picture lost 5 times). So a run inside the broad pulses' lines (2 .. 7 after the start of
    // the pulses, NTSC and PAL) counts only if it lasts nine sampled lines (29 us; holes are 9 - 13 as a rule, broad
    // pulses never more than 7); elsewhere six, as before.
    for (int k = 0; k < d->hole_qk; k++) {
        const int64_t ht = d->hole_qt[k];
        if (ht - d->hole_last <= 800000 && ht - d->hole_last > -800000) continue;   // (both ways: the time base may have started afresh)
        int valid = 0; float pos = 0;
        const double e = ((double)(ht - t0) - tr0) / step + (double)d->w_n + pl->fill + m_pre;   // grid sample
        if (d->state == ST_TRACK && d->vlock && d->line_len > 100) {
            const double ll = d->line_len;
            const int base = (d->pal ? 312 : 262); int len0 = base + (d->pub_tg & 1), len1 = 2 * base + 1 - len0;
            double p = (e - d->pub_ls) / ll + d->pub_fl;                             // lines from the start of the tracker's field
            for (int it = 0; it < 4 && p >= len0; it++) { p -= len0; const int t = len0; len0 = len1; len1 = t; }
            if (p < 0) p += len1;
            if (p >= 0 && p < base + 1) { pos = (float)p; valid = 1; }
        }
        if (valid && pos >= 2.0f && pos < 7.0f && d->hole_qn[k] < 9) continue;     // broad pulses
        d->hole_last = ht; d->hole_pos = e;
        d->hole_fl = pos; d->hole_valid = valid; d->hole_cnt++;
        if (d->rf_hole_want > 0 && d->hole_cnt == d->rf_hole_want) d->rf_hole_at = (int64_t)e;   // (a filter / LO change taken there)
    }
    d->hole_qk = 0;
    // For line-synchronous capture (stream mode 27): the tracker's last line start as a time on the radio's cycle
    // counter, the line period in cycles and that line's number in its field.
    // (Given as soon as lines are being tracked at all, also while the loop still runs on the template: the radio's
    // pauses sit wherever its last timing left them - after another channel, or a restart, possibly right on the
    // sync edge. Then no edge can be measured, the loop never becomes steady, and with timing only from a steady
    // loop the pauses stayed there for good: "no sync edge" for ever, one start in ten. The template finds the
    // line with the edge missing, to a few tenths of a microsecond: enough to move the pauses off it.)
    if (d->state == ST_TRACK && d->line_len > 100) {
        const int steady = d->pll_fast == 0 && d->pll_age > 400;
        d->lt_t = (double)t0 + tr0 + (d->pub_ls - ((double)d->w_n + pl->fill + m_pre)) * step;
        d->lt_per = d->line_len * step; d->lt_fl = steady && d->vlock ? d->pub_fl : -1; d->lt_n++;
    } else d->lt_fl = -2;
    tb->t_next = tg + (m_pre + m_main) * step; tb->have = 1;
    return m_pre + m_main;
}

// NEON paths of the worker's regular passes (aarch64). Each NEON loop has the plain C it replaces next to it, and
// -DARDSP_SCALAR builds that C instead (also what every other machine builds). The NEON loops do the same operations
// per element in the same order as the C, including the multiply-adds gcc fuses there (-ffast-math, aarch64), so the
// two builds give the same bits; tests: AnalogAscention/docs/LATENCY.md, "NEON in the worker".
#if defined(__aarch64__) && !defined(ARDSP_SCALAR)
#define V3_NEON 1
#include <arm_neon.h>
// (-ffast-math lets gcc regroup a chain of multiplications or of additions, also when written with NEON intrinsics -
// vmulq_f32 is a plain `*` to it; only the fused multiply-adds are left alone. V3_KEEP(x) makes x be computed as
// written, so such a chain is evaluated in the order the plain C is compiled to.)
#define V3_KEEP(x) __asm__("" : "+w"(x))
#elif defined(__SSE2__) && !defined(ARDSP_SCALAR)
#include <emmintrin.h>
#endif
#include <stddef.h>

// One grid sample's values into the ring's units (ardsp_smp_t: vt, vv x ARDSP_KV, cu, cv x ARDSP_KC, rounded to nearest
// even, held at the int16 ends), the four at once where the machine has it (NEON: vcvtnq + vqmovn; SSE2: cvtps2dq under
// the default rounding + packssdw), else ardsp_qv / ardsp_qc: the same values (the ring's are never near 2^31 units).
static inline void smp_put4(ardsp_smp_t *restrict o, const float vt, const float vv, const float cu, const float cv) {
#ifdef V3_NEON
    const float32x4_t x = {vt * ARDSP_KV, vv * ARDSP_KV, cu * ARDSP_KC, cv * ARDSP_KC};
    vst1_s16(&o->vt, vqmovn_s32(vcvtnq_s32_f32(x)));
#elif defined(__SSE2__) && !defined(ARDSP_SCALAR)
    const __m128i q = _mm_cvtps_epi32(_mm_setr_ps(vt * ARDSP_KV, vv * ARDSP_KV, cu * ARDSP_KC, cv * ARDSP_KC));
    _mm_storel_epi64((__m128i *)(void *)&o->vt, _mm_packs_epi32(q, q));
#else
    o->vt = ardsp_qv(vt); o->vv = ardsp_qv(vv); o->cu = ardsp_qc(cu); o->cv = ardsp_qc(cv);
#endif
}
// n values x k into int16 as ardsp_q16 (round to nearest even, held at the ends): four at a time with NEON, the same values
static inline void smp_q16n(const float *restrict x, const float k, int16_t *restrict q, const int n) {
    int i = 0;
#ifdef V3_NEON
    for (; i + 4 <= n; i += 4) vst1_s16(q + i, vqmovn_s32(vcvtnq_s32_f32(vmulq_n_f32(vld1q_f32(x + i), k))));
#endif
    for (; i < n; i++) q[i] = ardsp_q16(x[i] * k);
}

// angle of (x, y) for whole arrays, 1/65536 turn units (the same polynomial as atan2_u), four at a time on ARM
#ifdef V3_NEON
static void v3_angles(const float *restrict y, const float *restrict x, int32_t *restrict out, int n) {
    const float32x4_t c1 = vdupq_n_f32(-0.0464964749f), c2 = vdupq_n_f32(0.15931422f), c3 = vdupq_n_f32(-0.327622764f);
    const float32x4_t hp = vdupq_n_f32(1.57079637f), pi = vdupq_n_f32(3.14159274f), sc = vdupq_n_f32(32768.0f / 3.14159274f);
    const float32x4_t tiny = vdupq_n_f32(1e-30f), zero = vdupq_n_f32(0);
    int i = 0;
    for (; i + 4 <= n; i += 4) {
        const float32x4_t xx = vld1q_f32(x + i), yy = vld1q_f32(y + i), ax = vabsq_f32(xx), ay = vabsq_f32(yy);
        const float32x4_t q = vdivq_f32(vminq_f32(ax, ay), vaddq_f32(vmaxq_f32(ax, ay), tiny)), s = vmulq_f32(q, q);
        float32x4_t r = vmlaq_f32(c2, c1, s);
        r = vmlaq_f32(c3, r, s);
        r = vmlaq_f32(q, vmulq_f32(r, s), q);
        r = vbslq_f32(vcgtq_f32(ay, ax), vsubq_f32(hp, r), r);
        r = vbslq_f32(vcltq_f32(xx, zero), vsubq_f32(pi, r), r);
        r = vbslq_f32(vcltq_f32(yy, zero), vnegq_f32(r), r);
        vst1q_s32(out + i, vcvtq_s32_f32(vmulq_f32(r, sc)));
    }
    for (; i < n; i++) {
        float xx = x[i], yy = y[i], ax = fabsf(xx), ay = fabsf(yy);
        float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        float q = mn / (mx + 1e-30f), s = q * q;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * q + q;
        r = ay > ax ? 1.57079637f - r : r;
        r = xx < 0 ? 3.14159274f - r : r;
        r = yy < 0 ? -r : r;
        out[i] = (int32_t)(r * (32768.0f / 3.14159274f));
    }
}
#else
// (the plain C. On aarch64 it gives the NEON function's bits: vmlaq_f32 is a multiply and a separate add, so the groups
// of four are computed without fused multiply-adds here too - the empty asm keeps gcc from fusing or reordering -
// and the last n % 4 as the NEON function's own tail loop. Elsewhere the expression below evaluates in the same order.)
#if defined(__aarch64__)
static inline float v3_nofuse(float x) { __asm__("" : "+w"(x)); return x; }
#endif
static void v3_angles(const float *restrict y, const float *restrict x, int32_t *restrict out, int n) {
    int i = 0;
#if defined(__aarch64__)
    for (const int n4 = n & ~3; i < n4; i++) {
        const float xx = x[i], yy = y[i], ax = fabsf(xx), ay = fabsf(yy);
        const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const float q = mn / (mx + 1e-30f), s = q * q;
        float r = 0.15931422f + v3_nofuse(-0.0464964749f * s);
        r = -0.327622764f + v3_nofuse(r * s);
        r = q + v3_nofuse(v3_nofuse(r * s) * q);
        r = ay > ax ? 1.57079637f - r : r;
        r = xx < 0 ? 3.14159274f - r : r;
        r = yy < 0 ? -r : r;
        out[i] = (int32_t)(r * (32768.0f / 3.14159274f));
    }
#endif
    for (; i < n; i++) {
        float xx = x[i], yy = y[i], ax = fabsf(xx), ay = fabsf(yy);
        float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        float q = mn / (mx + 1e-30f), s = q * q;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * q + q;
        r = ay > ax ? 1.57079637f - r : r;
        r = xx < 0 ? 3.14159274f - r : r;
        r = yy < 0 ? -r : r;
        out[i] = (int32_t)(r * (32768.0f / 3.14159274f));
    }
}
#endif

#ifdef V3_NEON
// pass 1, one stream line p[1..15] (steps i .. i+14) in the usual case, all fifteen samples at once: the receiver is
// not recovering (rec = 0, the caller checks), no sample repeats the one before it (no frozen tap) and none is below
// the off-time level a2off. The scalar loop's state machine then changes nothing but frun = lowrun = 0 (the caller
// sets those), and per sample it stores what this does: ph = 7 t mod 125, sg, la (weak at either end), stv (1; the
// first as the scalar loop: also by the gap dx), tm, and the phasor products with the sample before (I/Q with the DC
// offsets and the balance, integer arithmetic, exact). Returns 0, having written nothing, when the line is not like that.
// *pi, *pq, *plow: the last sample's I, Q, weak flag, as the scalar loop leaves them (it leaves pv = 1, last = p[15]).
static inline int v3p1_line(const uint16_t *restrict p, const uint16_t last, const int i, float *restrict pre, float *restrict pim,
                            uint8_t *restrict ph, uint8_t *restrict sg, uint8_t *restrict la, uint8_t *restrict stv, float *restrict tm,
                            const int p7, const int segid, const float tl, const float dx, const int pv, const int dI, const int dQ,
                            const int qa, const int qb, const int32_t a2thr, const int32_t a2off, int *pi, int *pq, int *plow,
                            const uint8_t *restrict dinc, const float *restrict tj) {   // (per read period: see the work)
    static const uint16_t first15[8] = {0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0};
    const uint16x8_t x0 = vld1q_u16(p), x1 = vld1q_u16(p + 8);                       // p[0]: the line's stamp
    const uint16x8_t X0 = vextq_u16(x0, x1, 1), X1 = vextq_u16(x1, vdupq_n_u16(0), 1); // lane k: sample k+1 (X1 lane 7: none)
    // a repeat of the sample before (lane 0: of the previous line's last)?
    const uint16x8_t rep = vorrq_u16(vceqq_u16(X0, vextq_u16(vdupq_n_u16(last), X0, 7)),
                                     vandq_u16(vceqq_u16(X1, vextq_u16(X0, X1, 7)), vld1q_u16(first15)));
    if (vmaxvq_u16(rep)) return 0;
    // I and Q: the low and the high byte, times 16, less the offsets; then Q += (qa Q + qb I) >> 12
    const int8x16_t bI = vuzp1q_s8(vreinterpretq_s8_u16(X0), vreinterpretq_s8_u16(X1));
    const int8x16_t bQ = vuzp2q_s8(vreinterpretq_s8_u16(X0), vreinterpretq_s8_u16(X1));
    const int16x8_t hI0 = vmovl_s8(vget_low_s8(bI)), hI1 = vmovl_high_s8(bI), hQ0 = vmovl_s8(vget_low_s8(bQ)), hQ1 = vmovl_high_s8(bQ);
    const int16x4_t hI[4] = {vget_low_s16(hI0), vget_high_s16(hI0), vget_low_s16(hI1), vget_high_s16(hI1)};
    const int16x4_t hQ[4] = {vget_low_s16(hQ0), vget_high_s16(hQ0), vget_low_s16(hQ1), vget_high_s16(hQ1)};
    int32x4_t I[4], Q[4], a2[4];
    uint32x4_t weak = vdupq_n_u32(0), low[4];
    for (int g = 0; g < 4; g++) {
        I[g] = vsubq_s32(vshll_n_s16(hI[g], 4), vdupq_n_s32(dI));
        const int32x4_t q0 = vsubq_s32(vshll_n_s16(hQ[g], 4), vdupq_n_s32(dQ));
        Q[g] = vaddq_s32(q0, vshrq_n_s32(vmlaq_n_s32(vmulq_n_s32(q0, qa), I[g], qb), 12));
        a2[g] = vmlaq_s32(vmulq_s32(I[g], I[g]), Q[g], Q[g]);
        uint32x4_t wk = vcltq_s32(a2[g], vdupq_n_s32(a2off));
        if (g == 3) wk = vsetq_lane_u32(0, wk, 3);                    // (k = 15: not a sample)
        weak = vorrq_u32(weak, wk);
        low[g] = vcltq_s32(a2[g], vdupq_n_s32(a2thr));
    }
    if (vmaxvq_u32(weak)) return 0;
    // the products with the sample before (lane 0: the previous line's last, pi / pq)
    int32x4_t pI = vdupq_n_s32(*pi), pQ = vdupq_n_s32(*pq);
    for (int g = 0; g < 4; g++) {
        const int32x4_t bi = vextq_s32(pI, I[g], 3), bq = vextq_s32(pQ, Q[g], 3);        // the sample before each
        const float32x4_t re = vcvtq_f32_s32(vmlaq_s32(vmulq_s32(Q[g], bq), I[g], bi));   // Q pq + I pi
        const float32x4_t im = vcvtq_f32_s32(vmlsq_s32(vmulq_s32(Q[g], bi), I[g], bq));   // Q pi - I pq
        if (g < 3) { vst1q_f32(pre + 4 * g, re); vst1q_f32(pim + 4 * g, im); }
        else { vst1_f32(pre + 12, vget_low_f32(re)); vst1q_lane_f32(pre + 14, re, 2); vst1_f32(pim + 12, vget_low_f32(im)); vst1q_lane_f32(pim + 14, im, 2); }
        pI = I[g]; pQ = Q[g];
    }
    *pi = vgetq_lane_s32(I[3], 2); *pq = vgetq_lane_s32(Q[3], 2);
    // weak flags as bytes (lane k: sample k+1), at either end of each step
    const uint8x16_t lw = vcombine_u8(vmovn_u16(vcombine_u16(vmovn_u32(low[0]), vmovn_u32(low[1]))),
                                      vmovn_u16(vcombine_u16(vmovn_u32(low[2]), vmovn_u32(low[3]))));
    const uint8x16_t lo1 = vandq_u8(lw, vdupq_n_u8(1));
    uint8_t lt[16]; vst1q_u8(lt, vorrq_u8(lo1, vextq_u8(vdupq_n_u8((uint8_t)*plow), lo1, 15)));
    memcpy(la + i, lt, 15); *plow = vgetq_lane_u8(lo1, 14);
    // read phase of each sample: 7 t mod 125 advances by 7 rc mod 125 a read (46: 7 * 46 = 2 * 125 + 72; dinc[k] = 72 k mod 125)
    const uint8x16_t q = vaddq_u8(vdupq_n_u8((uint8_t)p7), vld1q_u8(dinc));
    uint8_t pt[16]; vst1q_u8(pt, vminq_u8(q, vsubq_u8(q, vdupq_n_u8(125))));               // (mod 125: below 125 it wraps high)
    memcpy(ph + i, pt, 15);
    memset(sg + i, segid, 15);
    stv[i] = (uint8_t)(i > 0 && pv && dx < 260.0f); memset(stv + i + 1, 1, 14);
    // step mid times: the first across the line gap, then (j - 1.5) rc after tl (tj[k]; exact products: as the scalar's fma)
    const float32x4_t vtl = vdupq_n_f32(tl);
    float tt[16];
    for (int g = 0; g < 4; g++) vst1q_f32(tt + 4 * g, vaddq_f32(vtl, vld1q_f32(tj + 4 * g)));
    tt[0] = tl - 0.5f * dx;
    memcpy(tm + i, tt, 15 * sizeof(float));
    return 1;
}
#endif

// pass 5 of ardsp_v3_work, the chroma products of steps [i5, i4); returns i4. Kept out of line on purpose: inside
// that large function its running sums lived on the stack (a reload and a store per step on each, one waiting for
// the other); here they stay in registers.
// PAL: a chroma box with the subcarrier's image taken out. A step's high-passed value is h = Re(C e^(j theta)) for
// the colour C (theta: the reference's phase at the step), so the products of a box of w steps are S = sum h e^(-j theta)
// = (w C + Q C*) / 2, Q = sum e^(-2j theta): besides the colour, its mirror image. NTSC's Q is small (|Q| / w 0.2 -
// 0.3: 2 fsc = 7.16 MHz lands 1.5 MHz from the 8.7 MHz read rate, and the box averages it out); PAL's is not: 2 fsc =
// 8.87 MHz lands 0.17 MHz from the reads (46 cycles: |Q| / w 0.89; 48 cycles 0.5 - 0.66). Each box then measures
// one direction of the colour only, which turns with the reads' phase against the subcarrier: hue and saturation
// beat across the picture and from field to field, the burst's length swung 0.1 .. 0.8 down a field (XL1, X1), and
// the burst loop and the V switch went wrong with it. Solved: C / 2 = (w S - Q S*) / (w^2 - |Q|^2), with |Q| / w
// capped at 0.8 (the noise of the weak direction grows as 1 / (1 - |Q| / w): at C/N 13 dB 0.8 costs 20 % more
// chroma noise than without the correction, 0.9 75 %). Gate as before: the share of the box's energy that the fitted
// tone explains, Re(C S*) / (2 en), 0.5 for a pure tone (= |S|^2 / (w en) without an image).
static inline void v3_palimg(const ardsp_v3scratch_t *sc, const int lo, const int hi, const int w, const float sr, const float si,
                             const float en, float *u, float *v) {
    float qr = sc->qr[W_(hi)] - sc->qr[W_(lo)], qi = sc->qi[W_(hi)] - sc->qi[W_(lo)];
    const float fw = (float)w, q2 = qr * qr + qi * qi, qm = 0.8f * fw;
    if (q2 > qm * qm) { const float k = qm / sqrtf(q2); qr *= k; qi *= k; }
    const float den = fw * fw - (qr * qr + qi * qi);
    const float cr = (fw * sr - (qr * sr + qi * si)) / den, ci = (fw * si - (qi * sr - qr * si)) / den;
    float gate = ((cr * sr + ci * si) / (en + 1e-9f) - 0.2f) * 6.67f;
    gate = gate < 0 ? 0 : gate > 1 ? 1 : gate;
    *u = cr * gate; *v = ci * gate;
}
struct v3cstate { float ar, ai, aw, ae; uint32_t s, sprev; int L5, j5, cprev; int64_t t1; float qr, qi; };
static __attribute__((noinline)) int v3_chroma_products(ardsp_v3scratch_t *sc, const ardsp_v3plan_t *pl, const int *segc,
                                                        struct v3cstate *cs, int i5, const int i4, const int notch, const uint32_t kread) {
    const int rc = pl->rc, thr = 125 - (7 * rc) % 125;             // (read period; k = 3 from this phase on: 53 at 46)
    const float *const f1 = sc->f1; const struct v3step *const st = sc->st; struct v3pre *const pz = sc->pz;
    const uint8_t *const stv = sc->stv, *const ph = sc->ph, *const sg = sc->sg, *const kk = sc->kk;
    uint16_t *const sidx = sc->sidx; const int64_t *const nxt = pl->nxt; const uint32_t kn = pl->kn;
    float ar = cs->ar, ai = cs->ai, aw = cs->aw, ae = cs->ae; uint32_t s = cs->s, sprev = cs->sprev;
    int L5 = cs->L5, j5 = cs->j5, cprev = cs->cprev; int64_t t1 = cs->t1;
    float qr = cs->qr, qi = cs->qi; const int img = pl->palimg; float *const pqr = sc->qr, *const pqi = sc->qi;
    for (; i5 < i4; i5++) {
        const int i = i5, j = j5;
        if (j == 1) t1 = nxt[L5] - 14 * rc;
        const int c = segc[sg[i]];
        if (j == 1 || c != cprev) {
            const int64_t ti = t1 + (int64_t)(j - 1) * rc;
            // native n is taken at t = (125 n - c) / 7: subtract c/125 of a native step
            if (c >= 0) s = (uint32_t)((uint64_t)((7 * ti + c) / 125) * kn) - (uint32_t)((uint64_t)c * kn / 125);
            else {
                // (ti counts radio cycles since the stream began: this product passes 2^64 after 20 min (NTSC; PAL 16
                // min) and a double that large has no uint64. From there on the phase in integers, modulo 2^32 as
                // the line above: floor(7 ti / 125) native steps and the rest; before, as always (the same values))
                const double x = (double)ti * (7.0 / 125.0) * (double)kn;
                if (x < 1.8e19) s = (uint32_t)(uint64_t)x;
                else { int64_t nn = (7 * ti) / 125, fr = (7 * ti) % 125; if (fr < 0) { fr += 125; nn--; } s = (uint32_t)((uint64_t)nn * kn) + (uint32_t)((uint64_t)fr * kn / 125); }
            }
            cprev = c;
        } else if (c >= 0) { int q = ph[i - 1] + c; if (q >= 125) q -= 125; s += (q >= thr ? 3u : 2u) * kn; }
        else s += kread;
        float g;
        if (stv[i] && (g = pl->gk[kk[i] & 7]) != 0) {
            unsigned ix = (sprev + ((s - sprev) >> 1)) >> 22;
            float hp = (f1[W_(i)] - st[W_(i)].fs3) * g;
            ar += hp * CL[ix]; ai -= hp * CL[(ix - 256) & 1023]; aw += 1; ae += hp * hp;
            if (img) { const unsigned i2 = (2u * ix) & 1023u; qr += CL[i2]; qi -= CL[(i2 - 256u) & 1023u]; }
            if (notch) sidx[i] = (uint16_t)ix;
        } else if (notch) sidx[i] = 0xffff;
        struct v3pre *const z = &pz[W_(i + 1)];
        z->r = ar; z->i = ai; z->w = aw; z->e = ae;
        if (img) { pqr[W_(i + 1)] = qr; pqi[W_(i + 1)] = qi; }
        sprev = s;
        if (++j5 == 16) { j5 = 1; L5++; }
    }
    cs->ar = ar; cs->ai = ai; cs->aw = aw; cs->ae = ae; cs->s = s; cs->sprev = sprev; cs->L5 = L5; cs->j5 = j5; cs->cprev = cprev; cs->t1 = t1; cs->qr = qr; cs->qi = qi;
    return i5;
}

// (the NEON loops below load struct v3step's fs3 fv cu cv as four floats and store ardsp_smp_t's vt vv cu cv as four int16)
_Static_assert(offsetof(struct v3step, fv) == 4 && offsetof(struct v3step, cu) == 8 && offsetof(struct v3step, cv) == 12
               && offsetof(struct v3step, ok) == 16 && sizeof(struct v3step) == 20, "struct v3step layout");
_Static_assert(offsetof(ardsp_smp_t, vv) == 2 && offsetof(ardsp_smp_t, cu) == 4 && offsetof(ardsp_smp_t, cv) == 6 && sizeof(ardsp_smp_t) == 12, "ardsp_smp_t layout");

#ifdef V3_NEON
// pass 3b, the fourteen in-line steps i = b0+1 .. b0+14 of a line in the usual case (the caller checks it): all valid,
// one clock phase c >= 0 for the line, levels known, no ARDSP_KDATA, one zone z for the whole line, and no wrap of
// the f1 ring inside it. Then per step, as the scalar loop: k = 3 exactly when (ph[i-1] + c) mod 125 >= 53,
// kk[i] = k, zn[i] = z and the frequency x - P floor((x - lo) / P) with x = th[i] TOMHZ / k and (P, lo) = (P2, zlo[z])
// or (P3, ylo[z]). gcc computes that as  fl = floor(fma(th, ck, -lo) * iP),  fq = fma(th, ck, -(fl * P))  (x never
// rounded on its own), and so does this. Marks the k = 3 steps with fq + P3 <= yhi[z] + 0.01 in `two` (bit j-1 for
// step j of the line) and returns it.
static inline uint32_t v3p3_inline14(uint8_t *restrict kk, uint8_t *restrict zn, float *restrict f1, const uint8_t *restrict ph,
                                     const int32_t *restrict th, const int b0, const int c, const int z, const float flo,
                                     const float ylo, const float yhi, const float c2, const float c3, const float P2,
                                     const float P3, const float iP2, const float iP3, uint32_t two, const int thr) {
    // k = 3 masks of the fourteen steps (lane k: step b0+1+k, whose earlier read is ph[b0+k]; lanes 14, 15 unused)
    const uint8x16_t q0 = vaddq_u8(vld1q_u8(ph + b0), vdupq_n_u8((uint8_t)c));          // < 250
    const uint8x16_t q = vminq_u8(q0, vsubq_u8(q0, vdupq_n_u8(125)));                    // mod 125 (below 125 the subtraction wraps high)
    const uint8x16_t k3 = vcgeq_u8(q, vdupq_n_u8((uint8_t)thr));   // (53 at 46 cycles a read)
    uint8_t m[16], kt[16];
    vst1q_u8(m, k3); vst1q_u8(kt, vsubq_u8(vdupq_n_u8(2), k3));                          // 2, or 2 - (-1)
    memcpy(kk + b0 + 1, kt, 14); memset(zn + b0 + 1, z, 14);
    const float32x4_t vc2 = vdupq_n_f32(c2), vc3 = vdupq_n_f32(c3), vP2 = vdupq_n_f32(P2), vP3 = vdupq_n_f32(P3);
    const float32x4_t viP2 = vdupq_n_f32(iP2), viP3 = vdupq_n_f32(iP3), vflo = vdupq_n_f32(flo), vylo = vdupq_n_f32(ylo);
    const float32x4_t vtop = vdupq_n_f32(yhi + 0.01f);
    const uint32x4_t bit = {1, 2, 4, 8};
    for (int g = 0; g < 4; g++) {                                     // steps k0 .. k0+3 (the last group overlaps: 10 .. 13)
        const int k0 = g < 3 ? 4 * g : 10;
        uint32_t w; memcpy(&w, m + k0, 4);
        const uint32x4_t k3m = vreinterpretq_u32_s32(vmovl_s16(vget_low_s16(vmovl_s8(vreinterpret_s8_u32(vdup_n_u32(w))))));
        const float32x4_t t = vcvtq_f32_s32(vld1q_s32(th + b0 + 1 + k0));
        const float32x4_t ck = vbslq_f32(k3m, vc3, vc2), P = vbslq_f32(k3m, vP3, vP2), iP = vbslq_f32(k3m, viP3, viP2);
        const float32x4_t lo = vbslq_f32(k3m, vylo, vflo);
        const float32x4_t fl = vrndmq_f32(vmulq_f32(vfmaq_f32(vnegq_f32(lo), t, ck), iP));
        const float32x4_t fq = vfmaq_f32(vnegq_f32(vmulq_f32(fl, P)), t, ck);
        vst1q_f32(f1 + W_(b0 + 1 + k0), fq);
        const uint32x4_t tw = vandq_u32(k3m, vcleq_f32(vaddq_f32(fq, vP3), vtop));
        two |= vaddvq_u32(vandq_u32(tw, bit)) << (k0 + 1);
    }
    return two;
}
// are the fourteen steps from p on all valid?
static inline int v3p3_valid14(const uint8_t *p) {
    static const uint8_t pad[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1};
    return vminvq_u8(vorrq_u8(vld1q_u8(p), vld1q_u8(pad))) != 0;      // (lanes 14, 15: not part of it)
}
#endif

#ifdef V3_NEON
// pass 5, the colour box (ARDSP_VSMOOTH != 0: evaluated at every fourth step and held for four), four evaluations at
// once: those at steps i, i+4, i+8, i+12, each over the box pz[ctr+5] - pz[ctr-4] around ctr = its step + 2. The
// caller makes sure they are all inside the frame (i >= 2, i + 19 <= n) and that st[W_(i)] .. st[W_(i + 15)] do not
// wrap round the ring. The float operations are those gcc makes of the scalar loop's (aarch64, -ffast-math):
//   w = (int)dw,  gate = (fma(sr, sr, si * si) / fma((float)w, en, 1e-9) - 0.2) * 6.67 clamped to [0, 1],
//   u = (inv[w] sr) gate,  v = (inv[w] si) gate   (inv[w] is 1/w rounded, as the division here)   where w >= 4, else 0
static inline void v3p5_box4(struct v3step *restrict st, const struct v3pre *restrict pz, const int i) {
    float32x4_t d[4];                                                 // sr si dw en of each evaluation
    for (int g = 0; g < 4; g++) d[g] = vsubq_f32(vld1q_f32(&pz[W_(i + 4 * g + 7)].r), vld1q_f32(&pz[W_(i + 4 * g - 2)].r));
    const float32x4x2_t t01 = vtrnq_f32(d[0], d[1]), t23 = vtrnq_f32(d[2], d[3]);   // {r0 r1 w0 w1} {i0 i1 e0 e1}, ...
    const float32x4_t sr = vcombine_f32(vget_low_f32(t01.val[0]), vget_low_f32(t23.val[0]));
    const float32x4_t dw = vcombine_f32(vget_high_f32(t01.val[0]), vget_high_f32(t23.val[0]));
    const float32x4_t si = vcombine_f32(vget_low_f32(t01.val[1]), vget_low_f32(t23.val[1]));
    const float32x4_t en = vcombine_f32(vget_high_f32(t01.val[1]), vget_high_f32(t23.val[1]));
    const int32x4_t w = vcvtq_s32_f32(dw);
    const float32x4_t wf = vcvtq_f32_s32(w);
    const uint32x4_t use = vcgeq_s32(w, vdupq_n_s32(4));
    const float32x4_t num = vfmaq_f32(vmulq_f32(si, si), sr, sr), den = vfmaq_f32(vdupq_n_f32(1e-9f), wf, en);
    float32x4_t gate = vmulq_n_f32(vsubq_f32(vdivq_f32(num, den), vdupq_n_f32(0.2f)), 6.67f);
    gate = vmaxnmq_f32(vminnmq_f32(gate, vdupq_n_f32(1.0f)), vdupq_n_f32(0.0f));
    const float32x4_t iw = vdivq_f32(vdupq_n_f32(1.0f), wf);
    float32x4_t ur = vmulq_f32(iw, sr), vr = vmulq_f32(iw, si);
    V3_KEEP(ur); V3_KEEP(vr);                                         // (inv[w] sr first, then the gate)
    const float32x4_t u = vreinterpretq_f32_u32(vandq_u32(use, vreinterpretq_u32_f32(vmulq_f32(ur, gate))));
    const float32x4_t v = vreinterpretq_f32_u32(vandq_u32(use, vreinterpretq_u32_f32(vmulq_f32(vr, gate))));
    // hold: steps i+4g .. i+4g+3 get evaluation g's (u, v)
    const float32x4_t uv01 = vzip1q_f32(u, v), uv23 = vzip2q_f32(u, v);                  // u0 v0 u1 v1 | u2 v2 u3 v3
    const float32x2_t h[4] = {vget_low_f32(uv01), vget_high_f32(uv01), vget_low_f32(uv23), vget_high_f32(uv23)};
    struct v3step *const p = st + W_(i);
    for (int k = 0; k < 16; k++) vst1_f32(&p[k].cu, h[k >> 2]);
}
#endif

// pass 4, one step (the loop body of ardsp_v3_work): tracking path fs3 = mean of three valid steps, video path fv
// (sm: 0 the step itself, 1 [1 2 1] / 4, 2 the five-tap luma filter [a b c b a] where all five are valid).
static inline void v3p4_smooth1(struct v3step *restrict st, const float *restrict f1, const uint8_t *restrict stv, const int i,
                                const int n, const int sm, const float l5a, const float l5b, const float l5c) {
    struct v3step *const p = &st[W_(i)];
    const float fc = f1[W_(i)];
    p->ok = stv[i]; p->cu = p->cv = 0;
    if (stv[i - 1] & stv[i] & stv[i + 1]) {
        float sum = f1[W_(i - 1)] + f1[W_(i + 1)];
        p->fs3 = (sum + fc) * (1.0f / 3.0f);
        if (sm == 2 && i >= 2 && i + 2 < n && (stv[i - 2] & stv[i + 2])) p->fv = l5c * fc + l5b * sum + l5a * (f1[W_(i - 2)] + f1[W_(i + 2)]);
        else p->fv = sm ? 0.25f * sum + 0.5f * fc : fc;
    } else p->fs3 = p->fv = fc;
}
#ifdef V3_NEON
// pass 4 with the five-tap luma filter (sm = 2), steps i .. i+3 at once: v3p4_smooth1 for each. The caller makes sure
// that i >= 2, i + 5 < n and that the window f1[W_(i - 2)] .. f1[W_(i + 5)] does not wrap round the ring. The float
// operations are those gcc makes of v3p4_smooth1's expressions (aarch64, -ffast-math):
//   fs3 = (fc + (f[-1] + f[1])) * (1/3)
//   fv  = fma(l5c, fc, fma(l5b, sum, l5a * (f[-2] + f[2])))     with sum = f[-1] + f[1]   (all five valid)
//   fv  = fma(0.25, sum, 0.5 * fc)                                                       (only the three)
static inline void v3p4_smooth4(struct v3step *restrict st, const float *restrict f1, const uint8_t *restrict stv, const int i,
                                const float l5a, const float l5b, const float l5c) {
    const float *const f = f1 + W_(i - 2);
    const float32x4_t A = vld1q_f32(f), B = vld1q_f32(f + 4);                     // f1[i-2 .. i+1], f1[i+2 .. i+5]
    const float32x4_t fm1 = vextq_f32(A, B, 1), fc = vextq_f32(A, B, 2), fp1 = vextq_f32(A, B, 3);
    float32x4_t sum = vaddq_f32(fm1, fp1);
    V3_KEEP(sum);                                                     // (fc + (f[-1] + f[1]), not regrouped)
    const float32x4_t fs3 = vmulq_n_f32(vaddq_f32(fc, sum), 1.0f / 3.0f);
    const float32x4_t fv5 = vfmaq_n_f32(vfmaq_n_f32(vmulq_n_f32(vaddq_f32(A, B), l5a), sum, l5b), fc, l5c);
    const float32x4_t fv3 = vfmaq_n_f32(vmulq_n_f32(fc, 0.5f), sum, 0.25f);
    // validity, lane k = step i+k: three = stv[i+k-1] & stv[i+k] & stv[i+k+1], five = three & stv[i+k-2] & stv[i+k+2]
    const uint8x8_t b = vld1_u8(stv + i - 2);                                     // stv[i-2 .. i+5]
    const uint8x8_t b3 = vand_u8(vand_u8(vext_u8(b, b, 1), vext_u8(b, b, 2)), vext_u8(b, b, 3));
    const uint8x8_t b5 = vand_u8(vand_u8(b3, b), vext_u8(b, b, 4));
    const uint32x4_t w3 = vmovl_u16(vget_low_u16(vmovl_u8(b3))), w5 = vmovl_u16(vget_low_u16(vmovl_u8(b5)));
    const uint32x4_t m3 = vtstq_u32(w3, w3), m5 = vtstq_u32(w5, w5);
    const float32x4_t ts = vbslq_f32(m3, fs3, fc), tv = vbslq_f32(m5, fv5, vbslq_f32(m3, fv3, fc));
    // store as four struct v3step {fs3, fv, cu = 0, cv = 0, ok = stv}
    const uint64x2_t lo = vreinterpretq_u64_f32(vzip1q_f32(ts, tv)), hi = vreinterpretq_u64_f32(vzip2q_f32(ts, tv)), z = vdupq_n_u64(0);
    struct v3step *const p = st + W_(i);
    vst1q_f32(&p[0].fs3, vreinterpretq_f32_u64(vzip1q_u64(lo, z))); p[0].ok = stv[i];
    vst1q_f32(&p[1].fs3, vreinterpretq_f32_u64(vzip2q_u64(lo, z))); p[1].ok = stv[i + 1];
    vst1q_f32(&p[2].fs3, vreinterpretq_f32_u64(vzip1q_u64(hi, z))); p[2].ok = stv[i + 2];
    vst1q_f32(&p[3].fs3, vreinterpretq_f32_u64(vzip2q_u64(hi, z))); p[3].ok = stv[i + 3];
}
#endif

// pass 6 of ardsp_v3_work: resample the step values (at their mid times tm[]) onto the fixed output grid. Kept out of
// line like the chroma products: inside the large function its cursors and running sums lived on the stack.
struct v3rstate { int m, rk, ri; unsigned pc; };   // output index, grid index, step cursor; count of valid samples
// (ARDSP_STEPDBG: the steps around one output sample)
static __attribute__((noinline, cold)) void v3_stepdump(const ardsp_v3scratch_t *sc, const ardsp_v3plan_t *pl, const int *segc,
                                                         const uint16_t *lines, const int m, const int ri, const int n, const int i4) {
    const uint8_t *const stv = sc->stv, *const ph = sc->ph, *const sg = sc->sg, *const kk = sc->kk, *const zn = sc->zn;
    const int32_t *const th = sc->th; const float *const f1 = sc->f1; const struct v3step *const st = sc->st;
    fprintf(stderr, "step dump around output sample %d (step %d of %d; line %d, sample %d in line); ranges pic %.2f..%.2f k3 %.2f..%.2f" NL, m, ri, n, ri / 15, ri % 15 + 1, pl->zlo[0], pl->zhi[0], pl->ylo[0], pl->yhi[0]);
    for (int q = ri - 12; q <= ri + 6; q++) {
        if (q < 1 || q >= n) continue;
        int qq = ph[q - 1] + (segc[sg[q]] >= 0 ? segc[sg[q]] : 0); if (qq >= 125) qq -= 125;
        const uint16_t x0 = lines[16 * (q / 15) + q % 15 + 1];
        fprintf(stderr, "  step %4d j%2d ok %d k %d q %3d c %3d zone %d la %d | I %4d Q %4d | angle %6d (%.2f turn) | f1 %7.2f%s | fs3 %7.2f fv %7.2f" NL, q, q % 15 + 1, stv[q], kk[q], qq, segc[sg[q]], zn[q], sc->la[q],
                (int8_t)(x0 & 0xff), (int8_t)(x0 >> 8), th[q], th[q] / 65536.0, q > ri - 400 && q <= i4 ? f1[W_(q)] : 0.0f, q == ri ? " <" : "", st[W_(q)].fs3, st[W_(q)].fv);
    }
}
// vt vv cu cv of an output sample: struct v3step's fs3 fv cu cv, each p0 + (p1 - p0) f (gcc fuses that multiply-add
// in the plain C, so the NEON loop does too), then in the ring's units (ardsp_qv, ardsp_qc: x 1024 or 2048, rounded
// to nearest even, held at the int16 ends; vcvtnq + vqmovn the same)
static inline void v3p6_lerp4(ardsp_smp_t *restrict o, const struct v3step *p0, const struct v3step *p1, const float f) {
#ifdef V3_NEON
    const float32x4_t a = vld1q_f32(&p0->fs3), b = vld1q_f32(&p1->fs3), r = vfmaq_n_f32(a, vsubq_f32(b, a), f);
    const float32x4_t kq = {ARDSP_KV, ARDSP_KV, ARDSP_KC, ARDSP_KC};
    vst1_s16(&o->vt, vqmovn_s32(vcvtnq_s32_f32(vmulq_f32(r, kq))));
#else
    smp_put4(o, p0->fs3 + (p1->fs3 - p0->fs3) * f, p0->fv + (p1->fv - p0->fv) * f, p0->cu + (p1->cu - p0->cu) * f, p0->cv + (p1->cv - p0->cv) * f);
#endif
}
// is one of the steps ri-1 .. ri+2 (those inside the frame) filled in across a pause? (hf[] holds 0 or 1)
static inline int v3p6_nearfill(const uint8_t *hf, const int ri, const int n) {
    if (ri >= 1 && ri + 2 < n) { uint32_t w; memcpy(&w, hf + ri - 1, 4); return w != 0; }     // (the usual case: one load)
    return (hf[ri] | hf[ri + 1] | (ri > 0 ? hf[ri - 1] : 0) | (ri + 2 < n ? hf[ri + 2] : 0)) != 0;
}
// output samples from rs->rk on, while step ri + 1 is below lim (lim: the first step not complete yet; INT_MAX
// once the frame is done)
static __attribute__((noinline)) void v3p6_resample(const ardsp_v3scratch_t *sc, const ardsp_v3plan_t *pl, struct v3rstate *rs,
                                                    const int n, const int lim, const int i4, const int *segc, const uint16_t *lines,
                                                    ardsp_smp_t *restrict out) {
    static const ardsp_smp_t none = {0};
    const float *const tm = sc->tm; const struct v3step *const st = sc->st; const uint8_t *const hf = sc->hf;
    const float tr0 = pl->tr0, fstep = pl->fstep; const int m_main = pl->m_main, dbg_m = pl->dbg_m;
    int m = rs->m, rk = rs->rk, ri = rs->ri; unsigned pc = rs->pc;
#ifdef V3_NEON
    // Four output samples at a time, as the scalar loop below does them one by one: grid times, step search,
    // interpolation weights and the time checks for the four at once (1 / dtm by a division only where a step is not
    // the usual 46 cycles: the same value either way), then each sample is stored. Where one of the four would stop
    // the loop, is the debug sample or needs a longer search, the scalar loop takes over from the first of them.
    const float rcy = (float)pl->rc;                               // (the usual step: one read period, 46 cycles or chain B's)
    const float32x4_t v46 = vdupq_n_f32(rcy), vinv46 = vdupq_n_f32(1.0f / rcy), v160 = vdupq_n_f32(160.0f);
    const int32x4_t k0123 = {0, 1, 2, 3};
    while (rk + 4 <= m_main && (dbg_m < m || dbg_m >= m + 4) && ri + 10 < n) {
        const float32x4_t tr = vfmaq_n_f32(vdupq_n_f32(tr0), vcvtq_f32_s32(vaddq_s32(vdupq_n_s32(rk), k0123)), fstep);
        // step search. The scalar `while (tm[ri + 1] <= tr) ri++`, run from one sample to the next (tr increases),
        // ends at ri + the number of steps ri+1, ri+2, ... that pass in a row: counted here over eight (ri + 10 < n:
        // its bound ri + 2 < n cannot stop it inside them)
        const float32x4_t w0 = vld1q_f32(tm + ri + 1), w1 = vld1q_f32(tm + ri + 5);
        uint32x4_t run = vdupq_n_u32(~0u), cnt = vdupq_n_u32(0);
#define V3_PASS(w, l) run = vandq_u32(run, vcleq_f32(vdupq_laneq_f32(w, l), tr)); cnt = vsubq_u32(cnt, run)
        V3_PASS(w0, 0); V3_PASS(w0, 1); V3_PASS(w0, 2); V3_PASS(w0, 3); V3_PASS(w1, 0); V3_PASS(w1, 1); V3_PASS(w1, 2); V3_PASS(w1, 3);
#undef V3_PASS
        if (vmaxvq_u32(cnt) >= 8) break;                           // (eight in a row: maybe more)
        int r[4]; vst1q_s32(r, vaddq_s32(vdupq_n_s32(ri), vreinterpretq_s32_u32(cnt)));
        if (r[3] + 1 >= lim) break;                                // (r[] never decreases)
        const float32x4_t ab01 = vcombine_f32(vld1_f32(tm + r[0]), vld1_f32(tm + r[1]));   // tm[r], tm[r + 1] of each
        const float32x4_t ab23 = vcombine_f32(vld1_f32(tm + r[2]), vld1_f32(tm + r[3]));
        const float32x4_t tm0 = vuzp1q_f32(ab01, ab23), dtm = vsubq_f32(vuzp2q_f32(ab01, ab23), tm0);
        const uint32x4_t is46 = vceqq_f32(dtm, v46);
        const float32x4_t inv = vminvq_u32(is46) ? vinv46 : vbslq_f32(is46, vinv46, vdivq_f32(vdupq_n_f32(1.0f), dtm));
        float f[4]; uint32_t tok[4];
        vst1q_f32(f, vmulq_f32(vsubq_f32(tr, tm0), inv));
        vst1q_u32(tok, vandq_u32(vcltq_f32(dtm, v160), vcgeq_f32(tr, tm0)));
        for (int k = 0; k < 4; k++) {
            const struct v3step *const p0 = &st[W_(r[k])], *const p1 = &st[W_(r[k] + 1)];
            ardsp_smp_t *const o = &out[m + k];
            if (p0->ok & p1->ok && tok[k]) {
                v3p6_lerp4(o, p0, p1, f[k]); pc++;
                o->pc = (uint16_t)pc;
                o->ok = (uint16_t)(v3p6_nearfill(hf, r[k], n) ? 3 : 1);
                if (pl->npb && (pl->ppb[r[k] / 15] | pl->ppb[(r[k] + 1) / 15])) o->ok |= 4;   // (ARDSP_POSTPAUSE)
            } else { *o = none; o->pc = (uint16_t)pc; }
        }
        ri = r[3]; rk += 4; m += 4;
    }
#endif
    for (; rk < m_main; rk++, m++) {
        const float tr = tr0 + (float)rk * fstep;
        while (ri + 2 < n && tm[ri + 1] <= tr) ri++;
        if (ri + 1 >= lim) break;                                  // the step after is not ready yet
        if (m == dbg_m) v3_stepdump(sc, pl, segc, lines, m, ri, n, i4);
        const struct v3step *const p0 = &st[W_(ri)], *const p1 = &st[W_(ri + 1)];
        const float tm0 = tm[ri], dtm = tm[ri + 1] - tm0;
        ardsp_smp_t *const o = &out[m];
        if (p0->ok & p1->ok && dtm < 160.0f && tr >= tm0) {
            const float f = (tr - tm0) * (dtm == (float)pl->rc ? 1.0f / (float)pl->rc : 1.0f / dtm);
            v3p6_lerp4(o, p0, p1, f); pc++;
            o->pc = (uint16_t)pc;
            o->ok = (uint16_t)(v3p6_nearfill(hf, ri, n) ? 3 : 1);   // bit 1: next to a filled-in step
            if (pl->npb && (pl->ppb[ri / 15] | pl->ppb[(ri + 1) / 15])) o->ok |= 4;   // bit 2: a stream line of uncertain timing (ARDSP_POSTPAUSE)
        } else { *o = none; o->pc = (uint16_t)pc; }
    }
    rs->m = m; rs->rk = rk; rs->ri = ri; rs->pc = pc;
}

int ardsp_v3_work(ardsp_v3scratch_t *sc, const ardsp_v3plan_t *pl, const uint16_t *lines, ardsp_smp_t *restrict out) {
    float *const f1 = sc->f1, *const dtx = sc->dtx, *const tm = sc->tm;
    int32_t *const th = sc->th, *const A = sc->A;
    uint8_t *const stv = sc->stv, *const ph = sc->ph, *const sg = sc->sg, *const kk = sc->kk;
    struct v3step *const st = sc->st;
    struct v3pre *const pz = sc->pz;
    const int nl = pl->nl, n = nl * 15;
    const int64_t *nxt = pl->nxt, t0 = pl->t0;
    const int32_t Ct = pl->Ct;
    const int qa = pl->qa, qb = pl->qb; int dI = pl->dI, dQ = pl->dQ;
    if (pl->hold) {                                                // (fade hold: no samples from this frame)
        static const ardsp_smp_t none0 = {0};
        for (int k = 0; k < pl->m_pre + pl->m_main; k++) out[k] = none0;
        return pl->m_pre + pl->m_main;
    }
    if (v3prof_on < 0) v3prof_on = getenv("ARDSP_PROF") != NULL;
    static int env_done;                                           // (the options are read once, not for every frame)
    if (!__atomic_load_n(&env_done, __ATOMIC_ACQUIRE)) {
    if (getenv("ARDSP_HKDBG") && !v3dbg_hk) v3dbg_hk = atoi(getenv("ARDSP_HKDBG"));
    if (getenv("ARDSP_KDATA")) v3_kdata = 1;
    if (getenv("ARDSP_BDBG") && !v3_bdbg) v3_bdbg = atoi(getenv("ARDSP_BDBG"));
    if (getenv("ARDSP_ADBG") && !v3_adbg) v3_adbg = atoi(getenv("ARDSP_ADBG"));
    if (getenv("ARDSP_KDBG")) v3_kdbg = 1;
    if (getenv("ARDSP_HOLEFLAT")) v3_holeflat = (float)atof(getenv("ARDSP_HOLEFLAT"));
    if (getenv("ARDSP_HOLEK")) v3_holek = atoi(getenv("ARDSP_HOLEK"));
    if (getenv("ARDSP_STALLK")) v3_stallk = atoi(getenv("ARDSP_STALLK"));     // 0: a stalled step is a hole (as before)
    if (getenv("ARDSP_NOACQFILL")) v3_noacqfill = 1;
    {   // Luma filter, five taps [a b c b a] over the read steps (8.7 MS/s): unity at DC, a null on the colour
        // subcarrier, and a given gain at 2 MHz (ARDSP_L5, default 0.85). The three-tap [1 2 1] it replaces
        // also nulls the subcarrier region but is 5 dB down at 2 MHz already (-3 dB at 1.6 MHz): lettering and
        // fine detail came out soft. This one is -3 dB at about 2.5 MHz.
        v3_set_l5(getenv("ARDSP_L5") ? atof(getenv("ARDSP_L5")) : 0.85); v3_l5g = (float)(getenv("ARDSP_L5") ? atof(getenv("ARDSP_L5")) : 0.85);
    }
    if (getenv("ARDSP_NOC4")) v3_noc4 = 1;
    if (getenv("ARDSP_SMOOTHC")) v3_smoothc = 1;
    __atomic_store_n(&env_done, 1, __ATOMIC_RELEASE);
    }
    int64_t tp_ = v3prof_on ? prof_ns() : 0;
    const int rc = pl->rc, inc7 = (7 * rc) % 125, thr = 125 - inc7;   // read period; 7 t mod 125 per read; k = 3 from thr (46: 72, 53)
    const float RCY = (float)rc;
#ifdef V3_NEON
    uint8_t dinc[16]; float tjr[16];                               // (pass 1's vector tables for this read period)
    for (int k = 0; k < 16; k++) { dinc[k] = (uint8_t)(k < 15 ? (inc7 * k) % 125 : 0); tjr[k] = k >= 1 && k < 15 ? ((float)k - 0.5f) * RCY : 0; }
#endif
    const float RN = V3_NATIVE_CYC / RCY, TOMHZ = V3_FS_MHZ / 65536.0f;
    const float c2 = TOMHZ / 2.0f, c3 = TOMHZ / 3.0f, cn = TOMHZ * RN, half = 2.5f * RN;
    const int32_t near0 = (int32_t)(0.8f / (400.0f / RCY) * 65536.0f);
    int (*hk)[2][125] = sc->hk;
    memset(sc->hk, 0, sizeof sc->hk);

    // ================================================================ first sweep
    // pass 1: phasor products of consecutive samples (flipped domain: sync tip highest), validity, step mid times
    //   (cycles from t0), read phase 7 t mod 125 and freeze-free stretch of every sample; then the chunk's angles
    // pass 2: coarse mean step angle from three in-line steps, in the absolute window around Ct.
    //   The window [Ct - half turn, Ct + half turn) holds sync tip .. white with ~25 IRE to spare at each end. Edge
    //   overshoot on bright content (OSD strokes) goes below it and would wrap to "above the sync tip": a value in
    //   the top band of the window that follows bright picture is taken one turn lower instead.
    // pass 3a: phase vote. Every in-line step far enough from the LO tells its own k (2 or 3); with the phase of
    //   its earlier read p = 7 t mod 125, k is 3 exactly when (p + c) mod 125 >= 53.
    {
        float *const pre = sc->pre, *const pim = sc->pim;
        int pi = 0, pq = 0, pv = 0, plow = 0; uint16_t last = 0; int havelast = 0, segid = 0, frun = 0;
        const int32_t a2rec = pl->a2rec; int rec = 0, good = 0;
        const int32_t a2off = a2rec / 2; int lowrun = 0;           // (0.2 x the mean amplitude) squared
        if (a2rec > 0) {                                           // the frame may begin inside such a recovery
            int strong = 0;
            for (int j = 1; j <= 12; j++) { const uint16_t x = lines[j]; const int I = 16 * (int8_t)(x & 0xff) - dI; int Q = 16 * (int8_t)(x >> 8) - dQ; Q += (qa * Q + qb * I) >> 12; strong += I * I + Q * Q > a2rec; }
            rec = strong < 5;
        }
        const int32_t a2thr = pl->a2thr; uint8_t *const la = sc->la;
        const int32_t top_band = Ct + 32768 - pl->over, bright = Ct - 32768 + pl->bright;
        int32_t prev = Ct;
        for (int L0 = 0; L0 < nl; L0 += V3_CL) {
            const int L1 = L0 + V3_CL < nl ? L0 + V3_CL : nl, i0 = 15 * L0;
            int i = i0;
            for (int L = L0; L < L1; L++) {
                const uint16_t *p = lines + 16 * L;
                const float tl = (float)(nxt[L] - t0) - 14 * RCY;                      // read time of this line's sample 1
                const float dx = L ? (float)(nxt[L] - nxt[L - 1]) - 14 * RCY : 0;          // from the previous line's last sample
                dtx[L] = dx;
                int p7 = (int)((7 * (nxt[L] - 14 * rc)) % 125); if (p7 < 0) p7 += 125;     // 7 t mod 125 of sample 1
                if (pl->perline) {                                      // per-line chains: this line's chain, its offsets;
                    const int ch = pl->chl[L];                            // the step across a chain change says nothing
                    dI = pl->dIc[ch]; dQ = pl->dQc[ch];
                    if (L > 0 && ch != pl->chl[L - 1]) pv = 0;
                }
#ifdef V3_NEON
                if (!rec && havelast && !(pl->nbad && pl->lbad[L]) && v3p1_line(p, last, i, pre + (i - i0), pim + (i - i0), ph, sg, la, stv, tm, p7, segid, tl, dx, pv,
                                                  dI, dQ, qa, qb, a2thr, a2off, &pi, &pq, &plow, dinc, tjr)) {
                    last = p[15]; pv = 1; frun = 0; lowrun = 0; i += 15; continue;   // (the usual line, at once)
                }
#endif
                for (int j = 1; j < 16; j++, i++) {
                    uint16_t x = p[j];
                    int v = !(havelast && x == last); last = x; havelast = 1;          // an unchanged value = frozen tap
                    ph[i] = (uint8_t)p7; p7 += inc7; if (p7 >= 125) p7 -= 125;         // 7 * 46 = 2 * 125 + 72
                    if (v) frun = 0; else if (++frun == 8 && segid < V3_SEGS - 1) segid++;  // a freeze starts a new stretch
                    sg[i] = (uint8_t)segid;
                    int I = 16 * (int8_t)(x & 0xff) - dI, Q = 16 * (int8_t)(x >> 8) - dQ;
                    Q += (qa * Q + qb * I) >> 12;                                      // I/Q balance (see the plan)
                    pre[i - i0] = (float)(Q * pq + I * pi); pim[i - i0] = (float)(Q * pi - I * pq);
                    {
                        const int32_t a2 = I * I + Q * Q;
                        { const int low = a2 < a2thr; la[i] = (uint8_t)(low | plow); plow = low; }   // a weak sample at either end
                        // After a freeze the receiver comes back with next to no signal for about a line (its gain
                        // ramps up again: amplitude 2-15 against 40-80, for ~600 samples). Those samples change, so
                        // they do not look frozen, but they are noise: one line of garbage in the picture after every
                        // freeze. They count as missing until the amplitude has been back for 16 samples in a row.
                        if (frun >= 8) { rec = 1; good = 0; }
                        // The measurement-step program (the engine's sweep mode) has no freezes: every 42 ms the receiver
                        // switches off for about a line instead (amplitude ~2 for ~350 samples, with a short dip
                        // ~70 samples before and another ~430 after). Six weak samples in a row start the same
                        // recovery, a new stretch for the phase vote, and take back the samples just before.
                        if (a2 < a2off) {
                            if (++lowrun == 6) {
                                rec = 1; good = 0; if (segid < V3_SEGS - 1) segid++;
                                for (int bk = 1; bk <= 8 && i - bk >= 0; bk++) stv[i - bk] = 0;
                            }
                        } else lowrun = 0;
                        if (rec) { if (v && a2 > a2rec) { if (++good >= 16) rec = 0; } else good = 0; v = 0; }
                    }
                    if (j > 1) { stv[i] = (uint8_t)(v & pv); tm[i] = tl + ((float)j - 1.5f) * RCY; }
                    else { stv[i] = (uint8_t)(i > 0 && v && pv && dx < 260.0f); tm[i] = tl - 0.5f * dx; }
                    pi = I; pq = Q; pv = v;
                    if (pl->nbad && pl->lbad[L]) { stv[i] = 0; pv = 0; }               // (ARDSP_LHOLD: a line left out)
                }
            }
            v3_angles(pim, pre, th + i0, i - i0);
            if (v3_ci && pl->lowcn && !pl->perline) {              // (reception experiment: each sample's |z|^2 / the mean's)
                const float ia = pl->amp2 > 1 ? 1.0f / pl->amp2 : 1.0f, oi = dI * (1.0f / 16), oq = dQ * (1.0f / 16);
                for (int L = L0; L < L1; L++) for (int j = 1; j < 16; j++) {
                    const uint16_t x = lines[16 * L + j]; const float I = (float)(int8_t)(x & 0xff) - oi, Q = (float)(int8_t)(x >> 8) - oq;
                    sc->a2s[15 * L + j - 1] = (I * I + Q * Q) * ia;
                }
            }
            V3P(0);
            for (int L = L0; L < L1; L++) {
                int b = 15 * L;
                A[b] = A[b + 1] = A[b + 14] = V3_NONE;                                  // cross-line step and line edges
                for (int k = b + 2; k < b + 14; k++) {
                    if (stv[k - 1] & stv[k] & stv[k + 1]) {
                        int32_t c = th[k] + ((int16_t)(th[k - 1] - th[k]) + (int16_t)(th[k + 1] - th[k])) / 3;
                        c = (int16_t)(c - Ct) + Ct;
                        if (c > top_band && prev < bright) c -= 65536;
                        A[k] = prev = c;
                    } else A[k] = V3_NONE;
                }
            }
            V3P(1);
            for (int L = L0; L < L1; L += 2) {                                          // every other line is plenty
                int b = 15 * L;
                for (int k = b + 2; k < b + 14; k++) {
                    int32_t a = A[k];
                    if (a == V3_NONE || (a <= near0 && a >= -near0)) continue;
                    float t = (float)(a + (int16_t)(th[k] - a));
                    hk[sg[k]][(a > 0) == (t > half * (float)a)][ph[k - 1]]++;
                }
            }
            V3P(2);
        }
    }
    int segc[V3_SEGS];
    for (int s = 0; s < V3_SEGS; s++) {
        int tot = 0, score[125];
        for (int p = 0; p < 125; p++) tot += hk[s][0][p] + hk[s][1][p];
        segc[s] = -1;
        if (tot < 40 && v3_clast >= 0 && !v3_noc4) {
            // Too short a stretch for a free vote (a tap freeze near the end of the frame). But the phase can only be
            // one of four values a quarter of a native sample apart (the receiver restarts its sample clock on a 4x
            // clock), and a long stretch has told which four: the odd lines' steps vote as well, and the best of
            // the four is taken if it is clearly the best. (Otherwise the rest of the frame, two to four picture
            // lines, went through the per-step fallback: a streak of garbage, at the top of nearly every field.)
            for (int L = 1; L < nl; L += 2) {
                const int b = 15 * L;
                if (sg[b + 2] != s && sg[b + 13] != s) continue;
                for (int k = b + 2; k < b + 14; k++) {
                    const int32_t a = A[k];
                    if (sg[k] != s || a == V3_NONE || (a <= near0 && a >= -near0)) continue;
                    const float t = (float)(a + (int16_t)(th[k] - a));
                    hk[s][(a > 0) == (t > half * (float)a)][ph[k - 1]]++; tot++;
                }
            }
            if (tot >= 6) {
                int bc = -1, bs = -1, s2 = -1;
                for (int k4 = 0; k4 < 4; k4++) for (int e = 0; e < 2; e++) {
                    const int c = (v3_clast + (125 * k4) / 4 + e) % 125;
                    int sc_ = 0;
                    for (int p = 0; p < 125; p++) { int q = p + c; if (q >= 125) q -= 125; sc_ += q >= thr ? hk[s][1][p] : hk[s][0][p]; }
                    if (sc_ > bs) { if (bc >= 0 && (c - bc + 125) % 125 > 2 && (bc - c + 125) % 125 > 2) s2 = bs; bs = sc_; bc = c; }
                    else if (sc_ > s2 && (c - bc + 125) % 125 > 2 && (bc - c + 125) % 125 > 2) s2 = sc_;
                }
                if (bs * 100 >= tot * 70 && bs - s2 >= 2 && (bs - s2) * 8 >= tot) segc[s] = bc;
            }
            continue;
        }
        if (tot < 40) continue;
        int sc0 = 0;
        for (int p = 0; p < 125; p++) sc0 += p >= thr ? hk[s][1][p] : hk[s][0][p];
        score[0] = sc0;
        for (int c = 1; c < 125; c++) {
            int pin = (thr - c + 125) % 125, pout = (125 - c) % 125;               // bin entering / leaving the k = 3 zone
            sc0 += hk[s][1][pin] - hk[s][0][pin] + hk[s][0][pout] - hk[s][1][pout];
            score[c] = sc0;
        }
        int best = 0, bv = -1;
        for (int c = 0; c < 125; c++) {
            int v = score[(c + 124) % 125] + score[c] + score[(c + 1) % 125];
            if (v > bv) { bv = v; best = c; }
        }
        // The boundary is exact to one phase unit (measured: the share of k = 3 jumps from 10% to 85% between two
        // neighbouring phases; the remainder is the per-step decision's own error rate). So take the best single
        // value around the smoothed maximum.
        if (!v3_smoothc) {
            const int cm = (best + 124) % 125, cp = (best + 1) % 125;
            if (score[cm] > score[best] && score[cm] >= score[cp]) best = cm;
            else if (score[cp] > score[best]) best = cp;
        }
        if (score[best] * 100 >= tot * 62) { segc[s] = best; if (tot >= 300 && score[best] * 100 >= tot * 75) v3_clast = best; }
        if (v3dbg_hk && segc[s] >= 0 && tot > 800) {                                  // boundary sharpness: k3 share per phase
            static long acc[2][125]; static int nacc; static long accj[15][4][2][125];
            // bright, flat picture only: there the 2-or-3 decision from the data cannot be wrong
            for (int k = 2; k + 1 < n; k++) {
                if (sg[k] != s || k % 15 < 2 || k % 15 > 12) continue;
                const int32_t a = A[k];
                if (a == V3_NONE || A[k - 1] == V3_NONE || A[k + 1] == V3_NONE) continue;
                if (abs(a) < 26000 || abs(A[k - 1] - a) > 1200 || abs(A[k + 1] - a) > 1200) continue;
                const float t = (float)(a + (int16_t)(th[k] - a));
                const int q = (ph[k - 1] + best) % 125;
                acc[(a > 0) == (t > half * (float)a)][q]++;
                accj[k % 15][(k / 15) & 3][(a > 0) == (t > half * (float)a)][q]++;
            }
            if (nacc + 1 == v3dbg_hk && getenv("ARDSP_HKJ")) {
                // per position in the stream line (step ending at sample j+1) and line index mod 4: the phases q at
                // which the step starts to span 3 samples, and where it stops
                for (int lm = 0; lm < 4; lm++) for (int jj = 2; jj <= 12; jj++) for (int q = 0; q < 125; q++)
                    fprintf(stderr, "hkj %d %d %d %ld %ld" NL, lm, jj, q, accj[jj][lm][0][q], accj[jj][lm][1][q]);
            }
            if (++nacc == v3dbg_hk) {
                fprintf(stderr, "hk: share of k=3 decisions by phase q (after %d stretches)" NL, nacc);
                for (int q = 40; q < 66; q++) fprintf(stderr, " q%d:%ld/%ld", q, acc[1][q], acc[0][q] + acc[1][q]);
                fprintf(stderr, NL);
                for (int q = 115; q < 135; q++) fprintf(stderr, " q%d:%ld/%ld", q % 125, acc[1][q % 125], acc[0][q % 125] + acc[1][q % 125]);
                fprintf(stderr, NL);
            }
        }
    }
    V3P(2);

    // ================================================================ second sweep
    // pass 3b: per-step frequency (MHz) = step angle / k.
    //   With the clock phase and the signal levels known, each step is placed directly inside the physically
    //   possible range [lo, hi] = [white - 60 IRE, sync tip + 28 IRE] (10.7 MHz). A step over k native samples is
    //   ambiguous by 22.4 / k MHz: a k = 2 step (11.2 MHz) is therefore unique; a k = 3 step (7.47 MHz) can have
    //   two candidates, settled by the nearest k = 2 neighbour; boundary steps (k = 4..6) follow the step before
    //   them. This follows jumps of any size (white lettering on black), which unwrapping around a local average
    //   cannot. Without phase or levels: the older path, around the coarse value.
    // pass 4: tracking path (mean of three exact steps) and video path (optionally lightly smoothed)
    // pass 5: colour. Subcarrier phase of every sample from its native index (exact when the clock phase is known,
    //   from the read time otherwise); each step's high-passed value times e^(-j phase) at the step's middle; a
    //   9-step box (about 1 us) gives the complex chroma. Its phase reference is absolute time, so the tracker only
    //   has to measure the burst. With no luma smoothing the subcarrier is also subtracted from the video path.
    // pass 6: resample the step values (at their mid times) onto the fixed grid; ps / pc = this block's running sum
    //   and count of the valid vt (the tracker's window means are differences of these)
    uint8_t *const zn = sc->zn;
    const int nsz = pl->nsz; int zc = 0;                           // sync zones (see the plan), cursor
    const float Gp = pl->g; const int edgedir = pl->edgedir;       // 40 IRE in MHz; edge-direction rule for two-valued steps
    const float zlo[3] = {pl->zlo[0], pl->zlo[1], pl->f_lo};
    // (plan values read for every step, as locals: to the compiler a store into one of the byte arrays could change
    // anything behind a pointer, so it read them again after each)
    const float ylo3[3] = {pl->ylo[0], pl->ylo[1], pl->ylo[2]}, yhi3[3] = {pl->yhi[0], pl->yhi[1], pl->yhi[2]};
    float zt0[16], zt1[16]; memcpy(zt0, pl->zt0, sizeof zt0); memcpy(zt1, pl->zt1, sizeof zt1);
    const int lev_ok = pl->lev_ok, kdata = v3_kdata;
    const float P2 = V3_FS_MHZ / 2.0f, P3 = V3_FS_MHZ / 3.0f, iP2 = 2.0f / V3_FS_MHZ, iP3 = 3.0f / V3_FS_MHZ;
    const int sm = pl->vsmooth, chroma = pl->chroma, notch = chroma && sm == 0;
    uint16_t *const sidx = sc->sidx;
    const uint32_t kn = pl->kn, kread = (uint32_t)((double)kn * (7.0 * rc / 125.0));
    static const float inv[10] = {0, 1, 1.0f / 2, 1.0f / 3, 1.0f / 4, 1.0f / 5, 1.0f / 6, 1.0f / 7, 1.0f / 8, 1.0f / 9};
    static const ardsp_smp_t none = {0};
    // progress of the stages (steps below the cursor are done)
    int i4 = 2, i5 = 0, i5b = 0;
    struct v3cstate cs = {0, 0, 0, 0, 0, 0, 0, 1, -2, 0, 0, 0};    // chroma products (pass 5)
    pz[0].r = pz[0].i = pz[0].w = pz[0].e = 0; sc->qr[0] = sc->qi[0] = 0;
    struct v3rstate rs = {0, 0, 1, 0};                          // resampler (pass 6)
    const int l5x = pl->l5x;                                       // (weak-signal assist: softer below the C/N threshold)
    const float *const l5r = pl->rc != 46 ? v3_l5_rc(pl->rc, l5x) : NULL;                       // (another read rate: its own taps)
    const float l5a = l5r ? l5r[0] : l5x ? v3_l5low[0] : v3_l5a, l5b = l5r ? l5r[1] : l5x ? v3_l5low[1] : v3_l5b, l5c = l5r ? l5r[2] : l5x ? v3_l5low[2] : v3_l5c;          // luma filter (pass 4)
    uint32_t *const wl = pl->wl, wlc[4] = {0, 0, 0, 0}; uint32_t wln = 0;   // white-extent statistic (see the plan)
    const float wt0 = pl->wt[0], wt1 = pl->wt[1], wt2 = pl->wt[2], wt3 = pl->wt[3];
    for (; rs.m < pl->m_pre; rs.m++) out[rs.m] = none;
    for (int L0 = 0; L0 < nl; L0 += V3_CL) {
        const int L1 = L0 + V3_CL < nl ? L0 + V3_CL : nl, e = 15 * L1, fin = L1 == nl;
        // ---- pass 3b
        for (int L = L0, i = 15 * L0; L < L1; L++) {
            const int b0 = i; int hole = 0; float hole_x = 0, hole_P = 0; uint32_t two = 0;           // two: steps that may have two candidates (below)
            sc->hf[b0] = 0;
            for (int j = 1; j < 16; j++, i++) {
#ifdef V3_NEON
                // the in-line steps of the line at once (v3p3_inline14), when they all are valid, have one clock phase
                // (sg[] never decreases) and lie in one zone (zone and cursor the same at the first and the last)
                if (j == 2 && lev_ok && !kdata && sg[i] == sg[i + 13] && segc[sg[i]] >= 0 && W_(i) <= V3_WIN - 14 && v3p3_valid14(stv + i)) {
                    int zf = 2, zl = 2, zcl = zc;
                    if (nsz) {
                        const float t = tm[i], tl_ = tm[i + 13];
                        while (zc < nsz && t > zt1[zc]) zc++;           // (what the scalar loop does for step i)
                        zf = zc < nsz && t >= zt0[zc];
                        zcl = zc; while (zcl < nsz && tl_ > zt1[zcl]) zcl++;
                        zl = zcl < nsz && tl_ >= zt0[zcl];
                    }
                    if (zcl == zc && zl == zf) {
                        two = v3p3_inline14(kk, zn, f1, ph, th, b0, segc[sg[i]], zf, zlo[zf], ylo3[zf], yhi3[zf], c2, c3, P2, P3, iP2, iP3, two, thr);
                        i += 14; break;
                    }
                }
#endif
                if (!stv[i]) { kk[i] = 0; f1[W_(i)] = 0; continue; }
                int z = 2;                                             // 0 picture, 1 sync, 2 unknown (one range for all)
                if (nsz) { const float t = tm[i]; while (zc < nsz && t > zt1[zc]) zc++; z = zc < nsz && t >= zt0[zc]; }
                zn[i] = (uint8_t)z;
                const float flo = zlo[z], ylo = ylo3[z];
                int32_t a = A[i];
                if (a == V3_NONE) {                                    // line edge or boundary step: borrow a neighbour's
                    int32_t a1 = i + 1 < n ? A[i + 1] : V3_NONE, a0 = A[i - 1];
                    if (a1 == V3_NONE && i + 2 < n) a1 = A[i + 2];
                    if (a0 == V3_NONE && i >= 2) a0 = A[i - 2];
                    a = a0 != V3_NONE && a1 != V3_NONE ? (a0 + a1) / 2 : a0 != V3_NONE ? a0 : a1;
                }
                const int c = segc[sg[i]];
                const int direct = c >= 0 && lev_ok;
                if (!direct && a == V3_NONE) { stv[i] = 0; kk[i] = 0; f1[W_(i)] = 0; continue; }
#define far (a != V3_NONE && (a > near0 || a < -near0))           /* (only where needed: the usual path does not) */
                float fq;
                if (j > 1) {                                           // in-line step: 46 cycles, k = 2 or 3
                    if (c >= 0) {
                        int q = ph[i - 1] + c; if (q >= 125) q -= 125;
                        int k3 = q >= thr;
                        // (The read timing is exact, see the vote: no read is ever "in between". The data used to
                        // decide for reads within 2/125 of a register update; that decision is wrong for 10-15% of
                        // the steps in detailed picture and made specks. Kept for comparison: ARDSP_KDATA.)
                        if (kdata && far && ((q >= thr - 2 && q <= thr + 2) || q <= 2 || q >= 123)) {
                            float t = (float)(a + (int16_t)(th[i] - a));
                            k3 = (a > 0) == (t > half * (float)a);
                        }
                        kk[i] = (uint8_t)(2 + k3);
                        if (direct) {
                            float x = (float)th[i] * (k3 ? c3 : c2);                          // within +-11.2/k of zero
                            fq = k3 ? x - P3 * floorf((x - ylo) * iP3) : x - P2 * floorf((x - flo) * iP2);
                        } else fq = (float)(a + (int16_t)(th[i] - a)) * (k3 ? c3 : c2);
                    } else {
                        float t = (float)(a + (int16_t)(th[i] - a));
                        if (!far) { fq = t * cn; kk[i] = 0; }
                        else { int k3 = (a > 0) == (t > half * (float)a); fq = t * (k3 ? c3 : c2); kk[i] = (uint8_t)(2 + k3); }
                    }
                } else {                                               // across a line boundary: 51 cycles (k = 2..3) when the
                                                                       // line was in the cache, 78..96 (k = 4..6) when not,
                                                                       // 129+ when the firmware wrote lines back there (hole)
                    float dx = dtx[L], kf0 = dx * (1.0f / V3_NATIVE_CYC), klo = floorf(kf0);
                    if (c >= 0) {
                        int q = ph[i - 1] + c; if (q >= 125) q -= 125;
                        int k = (7 * (int)dx + q) / 125; if (k < 1) k = 1;
                        kk[i] = (uint8_t)(k < 8 ? k : 0);
                        if (k >= v3_holek) { kk[i] = 0; hole = 1; fq = 0; if (direct && k <= v3_stallk) { hole_P = V3_FS_MHZ / (float)k; hole_x = (float)th[i] * (TOMHZ / (float)k); } }                    // too long to tell anything in detailed
                                                                                        // picture (4+ samples): filled below
                        else if (direct) {
                            float P = V3_FS_MHZ / (float)k, x = (float)th[i] * (TOMHZ / (float)k);
                            fq = x - P * floorf((x - (k == 2 ? flo : ylo)) / P);         // (two samples: the full range)
                        } else {
                            int32_t ex = (int32_t)((float)a * dx * (1.0f / RCY));
                            fq = (float)(ex + (int16_t)(th[i] - ex)) / (float)k * TOMHZ;
                        }
                    } else {
                        int32_t ex = (int32_t)((float)a * dx * (1.0f / RCY));
                        float t = (float)(ex + (int16_t)(th[i] - ex));
                        float kf = !far ? kf0 : ((a > 0) == (t > (klo + 0.5f) * RN * (float)a)) ? klo + 1 : klo;
                        fq = t / kf * TOMHZ; kk[i] = 0;
                        if (dx > 105.0f) { hole = 1; fq = 0; }
                    }
                }
                f1[W_(i)] = fq;
                if (kk[i] == 3 && c >= 0 && fq + P3 <= yhi3[z] + 0.01f) two |= 1u << (j - 1);   // (a superset: tested again)
#undef far
            }
            if (!pl->lev_ok) {
                if (v3_noacqfill) continue;
            // A step too long to use (the firmware's write-back pause, or a line that missed the cache): where the
                // picture is flat on both sides, the line between its neighbours; in detail nothing can be said about
                // what was in between, so the samples there are left out and the picture keeps what the field before
                // showed at that spot (a few pixels, at a different place every time).
                if (hole && stv[b0]) {
                    const int hp = b0 > 0 && stv[b0 - 1], hn = b0 + 1 < i && stv[b0 + 1];
                    if (hp && hn && fabsf(f1[W_(b0 - 1)] - f1[W_(b0 + 1)]) < v3_holeflat) { f1[W_(b0)] = 0.5f * (f1[W_(b0 - 1)] + f1[W_(b0 + 1)]); sc->hf[b0] = 1; }
                    else if (hp && hn && !pl->lev_ok) { f1[W_(b0)] = 0.5f * (f1[W_(b0 - 1)] + f1[W_(b0 + 1)]); sc->hf[b0] = 1; }   // (while acquiring: always)
                    else stv[b0] = 0;
                }
                continue;
            }
            // second look at this line: steps with more than one candidate in range. A step's true value lies
            // between its neighbours' values or just outside (an edge, with some overshoot), so the candidate is
            // judged by its distance to the interval [step before, next unambiguous (k = 2) step after]. Judged
            // against the step before alone, a jump of more than half the spacing (3.7 MHz = 80 IRE: black to
            // white lettering) took the wrong one: a black dash at the start of a white stroke.
            for (uint32_t mk = two; mk; mk &= mk - 1) {                                     // (b0: the boundary step, when short)
                const int q = b0 + __builtin_ctz(mk);                                       // (only the steps marked above)
                if (!stv[q] || segc[sg[q]] < 0 || kk[q] != 3) continue;
                const float c0 = f1[W_(q)], alt = c0 + P3;
                if (alt > pl->yhi[zn[q]]) continue;                                         // only one candidate
                float r0 = 0, r1 = 0; int h0 = 0, h1 = 0;
                if (q > b0 && stv[q - 1] && (q > b0 + 1 || (kk[b0] >= 2 && kk[b0] <= 3))) { r0 = f1[W_(q - 1)]; h0 = 1; }   // final: k = 2, or settled
                else if (b0 > 0 && stv[b0 - 1]) { r0 = f1[W_(b0 - 1)]; h0 = 1; }            // the line before's last step
                if (q + 1 < i && stv[q + 1] && kk[q + 1] == 2) { r1 = f1[W_(q + 1)]; h1 = 1; }
                else if (q + 2 < i && stv[q + 1] && stv[q + 2] && kk[q + 2] == 2) { r1 = f1[W_(q + 2)]; h1 = 1; }
                if (!h0 && !h1) continue;
                if (!h0) r0 = r1; else if (!h1) r1 = r0;
                const float lo = r0 < r1 ? r0 : r1, hi = r0 < r1 ? r1 : r0;
                const float d0 = c0 < lo ? lo - c0 : c0 > hi ? c0 - hi : 0, d1 = alt < lo ? lo - alt : alt > hi ? alt - hi : 0;
                // Both outside the interval, on an edge (the step before and the next sure one lie far apart): this is
                // the edge's overshoot, and an overshoot lies beyond the level the edge goes TO. Going by distance
                // alone, the black outline -> white stroke edges of OSD lettering came out even (over white by 31 IRE
                // against beyond black by 23) and noise decided: pieces of the strokes went black ("chopped" digits).
                // OSDFIX (field report 2026-11-29; synthetic OSD at 125 - 160 IRE, deviation 2.0 - 2.2 MHz / 40 IRE:
                // the thin strokes of a high OSD white flickered black): in the picture zone, a candidate 20+ IRE
                // below blanking is only an overshoot next to white; with neither neighbour whiter than 80 IRE nor
                // itself 20+ IRE below blanking, and not on a porch (3.2 us after / 0.8 us before a sync zone, where
                // the sync's own edge strays in), the whiter candidate is kept.
                const int ofx = pl->osdfix && zn[q] == 0;
                if (ofx && alt > pl->osd_b20 && lo > pl->osd_w30 && hi < pl->osd_b20) {
                    const float tq = tm[q]; int porch = 0;
                    for (int k = 0; k < nsz && !porch; k++) porch = (tq >= zt1[k] && tq - zt1[k] < 1280.0f) || (tq <= zt0[k] && zt0[k] - tq < 320.0f);
                    if (!porch) continue;
                }
                if (edgedir && h0 && h1 && d0 > 0 && d1 > 0) {
                    const float dir = r1 - r0;
                    // (OSDFIX, picture zone: the overshoot candidate only when it is at most twice as far as the other)
                    if (dir < -0.8f * Gp && d0 < 1.6f * Gp && (!ofx || d0 <= 2.0f * d1)) continue;                       // towards white: beyond white
                    if (dir > 0.8f * Gp && d1 < 1.6f * Gp && (!ofx || d1 <= 2.0f * d0)) { f1[W_(q)] = alt; continue; }   // towards black: beyond black
                }
                if (d1 < d0) f1[W_(q)] = alt;
            }
            if (v3_adbg) {                                          // carrier amplitude against demodulated frequency
                static double sa[40], sa2[40]; static long na[40], nl_;
                for (int q = b0 + 1; q < i; q++) {
                    if (!stv[q]) continue;
                    const uint16_t x1 = lines[16 * L + (q - b0) + 1];
                    const float I = (float)(int8_t)(x1 & 0xff), Q = (float)(int8_t)(x1 >> 8), am = sqrtf(I * I + Q * Q);
                    int bin = (int)floorf((f1[W_(q)] + 10.0f) * 2.0f); if (bin < 0) bin = 0; if (bin > 39) bin = 39;
                    sa[bin] += am; sa2[bin] += am * am; na[bin]++;
                }
                if (++nl_ == v3_adbg) {
                    fprintf(stderr, "amplitude by frequency (MHz: mean amplitude / sd / share):" NL);
                    long tot = 0; for (int bq = 0; bq < 40; bq++) tot += na[bq];
                    for (int bq = 0; bq < 40; bq++) if (na[bq] > tot / 2000) fprintf(stderr, "  %+5.1f: %5.1f / %4.1f / %4.1f%%" NL, bq * 0.5 - 10.0 + 0.25, sa[bq] / na[bq], sqrt(sa2[bq] / na[bq] - (sa[bq] / na[bq]) * (sa[bq] / na[bq])), 100.0 * na[bq] / tot);
                }
            }
            if (v3_kdbg && segc[sg[b0]] >= 0 && pl->lev_ok) {
                // Constant-frequency stretches (blanking level in the vertical-interval lines): the raw step angle
                // divided by the known frequency is the true number of native samples of each step, whatever the
                // timing model says. "blk line%4 j phase modelk gap turns*1e4 fblank*1e3 linelen"
                const float fb = pl->zhi[1] - 1.45f * (pl->zhi[1] - pl->ylo[1]) / 3.85f - (pl->zhi[1] - pl->ylo[1]) / 3.85f;   // Sc - G
                int run = 0;
                for (int q = b0; q < i; q++) {
                    const float tu = (float)th[q] / 65536.0f, ke = tu * V3_FS_MHZ / fb;
                    if (stv[q] && zn[q] == 1 && ke > 1.6f && ke < 6.6f) run++; else run = 0;
                }
                if (run >= 12) for (int q = b0; q < i; q++) {
                    int qq = (q > 0 ? ph[q - 1] : 0) + segc[sg[q]]; if (qq >= 125) qq -= 125;
                    fprintf(stderr, "blk %d %d %d %d %d %d %d %d" NL, L & 3, q - b0 + 1, qq, kk[q], (int)dtx[L], (int)lrintf((float)th[q] / 65536.0f * 1e4f), (int)lrintf(fb * 1e3f),
                            L + 1 < nl ? (int)(nxt[L + 1] - nxt[L]) : 0);
                }
            }
            if (v3_bdbg && segc[sg[b0]] >= 0) {
                // true number of native samples per step, from flat mid-grey picture (the frequency is known from
                // both neighbours, and small enough that 3 samples do not wrap): "kst line%4 j phase model true"
                for (int q = b0; q + 1 < i; q++) {
                    if (q < 1 || !stv[q] || !stv[q - 1] || !stv[q + 1] || segc[sg[q]] != segc[sg[b0]]) continue;
                    const float fa = f1[W_(q - 1)], fb = f1[W_(q + 1)], fn = 0.5f * (fa + fb);
                    if (fabsf(fa - fb) > 0.2f || fn > -1.8f || fn < -3.6f) continue;
                    const float kt = (float)th[q] / 65536.0f * V3_FS_MHZ / fn;
                    int qq = ph[q - 1] + segc[sg[q]]; if (qq >= 125) qq -= 125;
                    if (kt > 1.5f && kt < 6.6f && fabsf(kt - floorf(kt + 0.5f)) < 0.2f)
                        fprintf(stderr, "kst %d %d %d %d %d %d" NL, L & 3, q - b0 + 1, qq, kk[q], (int)floorf(kt + 0.5f), (int)dtx[L]);
                }
            }
            // then the step across the line boundary. It is long (k = 4..6: candidates only 3.7..5.6 MHz apart);
            // same rule, between the last step of the line before and the first in-line step.
            if (stv[b0] && segc[sg[b0]] >= 0 && kk[b0] >= 4) {
                const int hp = b0 > 0 && stv[b0 - 1], hn = b0 + 1 < i && stv[b0 + 1];
                if (hp || hn) {
                    const float r0 = hp ? f1[W_(b0 - 1)] : f1[W_(b0 + 1)], r1 = hn ? f1[W_(b0 + 1)] : r0;
                    const float lo = r0 < r1 ? r0 : r1, hi = r0 < r1 ? r1 : r0, mid = 0.5f * (lo + hi);
                    const float P = V3_FS_MHZ / (float)kk[b0];
                    float best = f1[W_(b0)], bd = 1e9f;
                    for (float cnd = f1[W_(b0)]; cnd <= pl->yhi[zn[b0]]; cnd += P) {
                        // distance to the interval, then (inside it or equally far) to its middle
                        const float dd = (cnd < lo ? lo - cnd : cnd > hi ? cnd - hi : 0) + 0.01f * fabsf(cnd - mid);
                        if (dd < bd) { bd = dd; best = cnd; }
                    }
                    f1[W_(b0)] = best;
                }
            }
            // A step too long to use (the firmware's write-back pause, or a line that missed the cache): where the
            // picture is flat on both sides, the line between its neighbours; in detail nothing can be said about
            // what was in between, so the samples there are left out and the picture keeps what the field before
            // showed at that spot (a few pixels, at a different place every time).
            // (A filled-in step is marked: what was in the pause is not known - a letter's stroke, 0.3 us wide, fits
            // inside it and both sides then look flat. The picture stage takes the filled value only where it agrees
            // with what the field before showed there; otherwise that pixel keeps the field before.)
            if (hole && stv[b0]) {
                const int hp = b0 > 0 && stv[b0 - 1], hn = b0 + 1 < i && stv[b0 + 1];
                // A short stall (a line that missed the cache: the step spans 4 - 6 native samples instead of 2 - 3) is
                // still a measurement, only with more candidates (22.4 / k MHz apart): the one nearest to the middle of
                // its two neighbours is taken. Marked as filled in when the neighbours are far apart (an edge: the
                // choice is then not safe).
                if (hole_P > 0 && hp && hn) {
                    const float lo_ = f1[W_(b0 - 1)], hi_ = f1[W_(b0 + 1)], mid_ = 0.5f * (lo_ + hi_);
                    f1[W_(b0)] = hole_x + hole_P * floorf((mid_ - hole_x) / hole_P + 0.5f);
                    if (fabsf(lo_ - hi_) > 0.4f * hole_P) sc->hf[b0] = 1;
                } else
                if (hp && hn && fabsf(f1[W_(b0 - 1)] - f1[W_(b0 + 1)]) < v3_holeflat) { f1[W_(b0)] = 0.5f * (f1[W_(b0 - 1)] + f1[W_(b0 + 1)]); sc->hf[b0] = 1; }
                else if (hp && hn && !pl->lev_ok) { f1[W_(b0)] = 0.5f * (f1[W_(b0 - 1)] + f1[W_(b0 + 1)]); sc->hf[b0] = 1; }   // (while acquiring: always)
                else stv[b0] = 0;
            }
            // Carrier dips. The FM signal is wider than the channel filter, so at fast, large picture transitions
            // the filtered carrier's amplitude collapses for a sample and its phase there means nothing (the classic
            // sparkles of an FM receiver with too narrow an IF). A step with such a sample at either end is replaced
            // by the line between its nearest good neighbours.
            if (pl->a2thr > 0) {
                const uint8_t *const la = sc->la;
                for (int q = b0; q < i; q++) {
                    if (!la[q] || !stv[q]) continue;
                    int p = q - 1, nx = q + 1;
                    while (p >= b0 - 1 && p >= 0 && p > q - 4 && (la[p] || !stv[p])) p--;
                    while (nx < i && nx < q + 4 && (la[nx] || !stv[nx])) nx++;
                    const int hp = p >= 0 && p >= b0 - 1 && p > q - 4 && stv[p] && !(la[p] && p >= b0), hn = nx < i && nx < q + 4;
                    if (hp && hn) f1[W_(q)] = f1[W_(p)] + (f1[W_(nx)] - f1[W_(p)]) * (float)(q - p) / (float)(nx - p);
                    else if (hp) f1[W_(q)] = f1[W_(p)];
                    else if (hn) f1[W_(q)] = f1[W_(nx)];
                }
            }
            // Reception experiments (research/reception), only below the C/N threshold. Near the FM threshold a noise
            // spike turns a step's phase by more than the range allows and the step lands one alias (22.4 / k MHz) away:
            // the discrete form of the FM "click" (a 2 pi phase slip). Where both neighbours agree and the step's alias
            // towards them is much closer than the step itself, the alias is taken (ARDSP_CR). An outlier that is not an
            // alias but whose carrier was weak (both samples' harmonic |z|^2 below ARDSP_CI_W of the mean) takes the
            // neighbours' mean (ARDSP_CI). Neither changes a step whose neighbours disagree (an edge, a stroke).
            if (pl->lowcn && pl->cr >= 3) {
                // ARDSP_CR=3: the alias nearest to what the neighbours say. The click of an FM discriminator near its
                // threshold: one sample's noise turns its phase by about a turn against the next, and the step lands one
                // alias (22.4 / k MHz) away - anywhere in the range, not only near its ends (rxbench at 6 dB of C/N: 1.4 % of
                // the three-sample steps, 0.4 % of the two-sample ones; their neighbours agree within a quarter alias for
                // only 37 % of them, so CR=1 repairs few). Here a step more than ARDSP_CR_BIG of an alias from the median
                // of the up to four steps around it (two before, already repaired, two after in this line) takes the alias
                // nearest that median when it lies within ARDSP_CR_NEAR (0.4) of an alias of it. An edge has the median
                // between its two sides, a stroke of lettering the median of its outline: neither is an alias away.
                // (Cost: a step within ARDSP_CR_BIG of every one of those steps is within it of their median too and is
                // passed without the sort - nearly all of them: the rest about 2 ns a step on the host.)
                const float bg2 = v3_cr_big * P2, bg3 = v3_cr_big * P3;
                for (int q = b0 + 1; q < i; q++) {
                    if (!stv[q] || kk[q] < 2 || kk[q] > 3) continue;
                    float v[4]; int nv = 0;
                    if (q - 2 >= 0 && stv[q - 2]) v[nv++] = f1[W_(q - 2)];
                    if (stv[q - 1]) v[nv++] = f1[W_(q - 1)];
                    if (q + 1 < i && stv[q + 1]) v[nv++] = f1[W_(q + 1)];
                    if (q + 2 < i && stv[q + 2]) v[nv++] = f1[W_(q + 2)];
                    if (nv < 2) continue;
                    {   const float x = f1[W_(q)], bg = kk[q] == 2 ? bg2 : bg3; int far = 0;
                        for (int a_ = 0; a_ < nv; a_++) far |= fabsf(x - v[a_]) > bg;
                        if (!far) continue; }
                    for (int a_ = 1; a_ < nv; a_++) { const float t = v[a_]; int b_ = a_ - 1; while (b_ >= 0 && v[b_] > t) { v[b_ + 1] = v[b_]; b_--; } v[b_ + 1] = t; }
                    const float pr = nv & 1 ? v[nv >> 1] : 0.5f * (v[(nv >> 1) - 1] + v[nv >> 1]);
                    const float P = kk[q] == 2 ? P2 : P3, dv = f1[W_(q)] - pr;
                    if (fabsf(dv) <= v3_cr_big * P) continue;
                    const float alt = f1[W_(q)] - P * floorf(dv / P + 0.5f);
                    if (fabsf(alt - pr) < v3_cr_near * P) f1[W_(q)] = alt;
                }
            }
            if (pl->lowcn && ((pl->cr && pl->cr < 3) || v3_ci)) {
                const float Gq = pl->g > 0.5f ? pl->g : 1.8f;
                for (int q = b0 + 1; q + 1 < i; q++) {
                    if (!(stv[q - 1] & stv[q] & stv[q + 1]) || kk[q] < 2 || kk[q] > 3) continue;
                    const float a = f1[W_(q - 1)], b = f1[W_(q + 1)], r = 0.5f * (a + b), dv = f1[W_(q)] - r, ad = fabsf(dv);
                    const float P = kk[q] == 2 ? P2 : P3, ab = fabsf(a - b);
                    if (pl->cr && pl->cr < 3 && ab < v3_cr_agree * P && ad > v3_cr_big * P) {
                        const float alt = f1[W_(q)] - P * floorf(dv / P + 0.5f);
                        if (fabsf(alt - r) < 0.5f * ad) { f1[W_(q)] = alt; continue; }
                    }
                    // (ARDSP_CR=2: also a pair of steps, both an alias away from the agreeing steps on either side)
                    if (pl->cr == 2 && q + 2 < i && stv[q + 2] && kk[q + 1] >= 2 && kk[q + 1] <= 3) {
                        const float b2 = f1[W_(q + 2)], r2 = 0.5f * (a + b2), P1 = kk[q + 1] == 2 ? P2 : P3;
                        const float d0 = f1[W_(q)] - r2, d1 = f1[W_(q + 1)] - r2;
                        if (fabsf(a - b2) < v3_cr_agree * P && fabsf(d0) > v3_cr_big * P && fabsf(d1) > v3_cr_big * P1 && (d0 > 0) == (d1 > 0)) {
                            const float x0 = f1[W_(q)] - P * floorf(d0 / P + 0.5f), x1 = f1[W_(q + 1)] - P1 * floorf(d1 / P1 + 0.5f);
                            if (fabsf(x0 - r2) < 0.5f * fabsf(d0) && fabsf(x1 - r2) < 0.5f * fabsf(d1)) { f1[W_(q)] = x0; f1[W_(q + 1)] = x1; q++; continue; }
                        }
                    }
                    if (v3_ci && ab < v3_ci_agree * Gq && ad > v3_ci_big * Gq) {
                        const float u0 = sc->a2s[q - 1], u1 = sc->a2s[q], h = 2.0f * u0 * u1 / (u0 + u1 + 1e-6f);
                        if (h < v3_ci_w) f1[W_(q)] = r;
                    }
                }
            }
        }
        if (wl)                                                    // white-extent statistic (see the plan): every 32nd line's
            for (int L = (L0 + 31) & ~31; L < L1; L += 32) {       // whitest two-sample step outside the sync zones
                float mn = 1e30f;
                for (int q = 15 * L + 1; q < 15 * L + 15; q++) if (kk[q] == 2 && zn[q] != 1 && f1[W_(q)] < mn) mn = f1[W_(q)];
                if (mn < 1e29f) { wln++; wlc[0] += mn < wt0; wlc[1] += mn < wt1; wlc[2] += mn < wt2; wlc[3] += mn < wt3; }
            }
        V3P(3);
        // ---- pass 4 (needs the step after)
        if (L0 == 0) {
            st[0].ok = 0; st[0].fs3 = st[0].fv = 0; st[0].cu = st[0].cv = 0;
            st[1].fs3 = st[1].fv = f1[1]; st[1].ok = stv[1]; st[1].cu = st[1].cv = 0;
        }
        for (const int lim = fin ? n - 1 : sm == 2 ? e - 2 : e - 1; i4 < lim; ) {
#ifdef V3_NEON
            if (sm == 2 && i4 >= 2 && i4 + 4 <= lim && i4 + 5 < n && W_(i4 - 2) <= V3_WIN - 8) {   // four at a time
                v3p4_smooth4(st, f1, stv, i4, l5a, l5b, l5c); i4 += 4; continue;
            }
#endif
            v3p4_smooth1(st, f1, stv, i4, n, sm, l5a, l5b, l5c); i4++;
        }
        if (fin) {
            struct v3step *const p = &st[W_(n - 1)];
            p->fs3 = p->fv = f1[W_(n - 1)]; p->ok = stv[n - 1]; p->cu = p->cv = 0;
            i4 = n;
        }
        V3P(4);
        // ---- pass 5
        if (chroma) {
            i5 = v3_chroma_products(sc, pl, segc, &cs, i5, i4, notch, kread);
            const int all = i5 == n;
            if (notch) {
                for (; i5b < n && (all || i5b + 5 <= i5); i5b++) {
                    const int i = i5b;
                    int lo = i - 4 < 0 ? 0 : i - 4, hi = i + 5 > n ? n : i + 5;
                    const struct v3pre *const zl = &pz[W_(lo)], *const zh = &pz[W_(hi)];
                    int w = (int)(zh->w - zl->w);
                    float u = 0, v = 0;
                    if (w >= 4) {
                        float sr = zh->r - zl->r, si = zh->i - zl->i, en = zh->e - zl->e;
                        if (pl->palimg) v3_palimg(sc, lo, hi, w, sr, si, en, &u, &v);   // (PAL: the image taken out)
                        else {
                            float gate = ((sr * sr + si * si) / ((float)w * en + 1e-9f) - 0.2f) * 6.67f;
                            gate = gate < 0 ? 0 : gate > 1 ? 1 : gate;
                            u = sr * inv[w] * gate; v = si * inv[w] * gate;
                        }
                    }
                    st[W_(i)].cu = u; st[W_(i)].cv = v;
                    if (sidx[i] != 0xffff) {
                        unsigned ix = sidx[i];
                        st[W_(i)].fv -= (2.0f / 1.23f) / pl->gk[kk[i] & 7] * (u * CL[ix] - v * CL[(ix - 256) & 1023]);
                    }
                }
            } else {
                // chroma is slow (the box is ~1 us wide): evaluate it at every fourth step and hold
                for (; i5b < n && (all || i5b + 7 <= i5); i5b += 4) {
#ifdef V3_NEON
                    if (!pl->palimg && i5b >= 2 && i5b + 19 <= n && (all || i5b + 19 <= i5) && W_(i5b) <= V3_WIN - 16) {   // four at once (PAL: the plain loop)
                        v3p5_box4(st, pz, i5b); i5b += 12; continue;
                    }
#endif
                    const int i = i5b;
                    int ctr = i + 2 < n ? i + 2 : n - 1;
                    int lo = ctr - 4 < 0 ? 0 : ctr - 4, hi = ctr + 5 > n ? n : ctr + 5;
                    const struct v3pre *const zl = &pz[W_(lo)], *const zh = &pz[W_(hi)];
                    int w = (int)(zh->w - zl->w);
                    float u = 0, v = 0;
                    if (w >= 4) {
                        // Colour only where the high-passed signal really is a subcarrier: |sum|^2 / (w * energy) is
                        // 0.5 for a pure tone at the subcarrier and ~1/w for edges (lettering) and noise.
                        float sr = zh->r - zl->r, si = zh->i - zl->i, en = zh->e - zl->e;
                        if (pl->palimg) v3_palimg(sc, lo, hi, w, sr, si, en, &u, &v);   // (PAL: the image taken out)
                        else {
                            float gate = ((sr * sr + si * si) / ((float)w * en + 1e-9f) - 0.2f) * 6.67f;
                            gate = gate < 0 ? 0 : gate > 1 ? 1 : gate;
                            u = sr * inv[w] * gate; v = si * inv[w] * gate;
                        }
                    }
                    for (int k = i; k < i + 4 && k < n; k++) { st[W_(k)].cu = u; st[W_(k)].cv = v; }
                }
            }
        }
        V3P(5);
        // ---- pass 6
        {
            const int avail = !chroma ? i4 : i5b < n ? i5b : n;        // steps below this are complete
            v3p6_resample(sc, pl, &rs, n, fin && avail == n ? INT_MAX : avail, i4, segc, lines, out);
        }
        V3P(6);
    }
    if (wln) {                                                     // the white-extent statistic, to the plan
        __atomic_fetch_add(&wl[4], wln, __ATOMIC_RELAXED);
        for (int j = 0; j < 4; j++) if (wlc[j]) __atomic_fetch_add(&wl[j], wlc[j], __ATOMIC_RELAXED);
    }
    if (v3prof_on) v3prof_frames++;
    return rs.m;
}

// single-threaded convenience wrapper (file replay)
int ardsp_frame_v3(ardsp_t *d, ardsp_tb3_t *tb, const uint16_t *lines, int nl, uint32_t endstamp, ardsp_smp_t *out, int cap) {
    static ardsp_v3scratch_t *sc; static ardsp_v3plan_t pl;
    if (!sc) sc = ardsp_v3_scratch_new();
    if (!sc || !ardsp_v3_plan(d, tb, lines, nl, endstamp, &pl, cap)) return 0;
    for (int left = pl.fill; left > 0; ) {                         // a hole in the stream: empty samples first
        static ardsp_smp_t empty[4096];
        const int k = left > 4096 ? 4096 : left;
        ardsp_push_block(d, empty, k); left -= k;
    }
    return ardsp_v3_work(sc, &pl, lines, out);
}

// ---------------------------------------------------------------- stage 2: sync, levels, fields
#include "frame_dma.inc"   // (stage 1 of the DMA stream: after v3, whose options it shares; outside splice.py's span)
static void set_windows(ardsp_t *d) {
    double W = d->wrap_mhz, g = d->g, u = d->unit_mhz;
    double mtop = (W - 3.5 * g) / 2; if (mtop < 0.5) mtop = 0.5; if (mtop > 1.5) mtop = 1.5;
    double ct = d->Sc + mtop - W / 2;                        // tracking: sync tip kept clear of the cut
    double m1 = (W - 2.5 * g) / 2; if (m1 > 0.75 * g) m1 = 0.75 * g; if (m1 < 0.3 * g) m1 = 0.3 * g;
    double cv = d->Sc - g + m1 - W / 2;                      // video: cut inside the sync-to-blank gap
    int32_t ict = (int32_t)lrint(ct / u), icv = (int32_t)lrint(cv / u);
    if (abs(ict - d->Ct) > 300) d->Ct = ict;                 // ~0.04 MHz hysteresis
    if (abs(icv - d->Cv) > 300) d->Cv = icv;
}

static void finish_field(ardsp_t *d) {
    int lines = d->field_line;
    if (lines > 200) {
        d->last_field_lines = lines;
        d->fields++;
        if (lines > ARDSP_MAX_FIELD_LINES) lines = ARDSP_MAX_FIELD_LINES;
        // A pixel without data keeps what the field before showed there. But some rows get no data in any field:
        // the receiver's tap freeze after the vertical interval, and the line of noise it comes back with, sit on
        // the same lines every time (the first few of the picture). What those rows keep would be old for good.
        // A row that has had no data for a while is shown black, like the overscan of a monitor; it comes back
        // only after several good fields in a row, so the edge of the band does not flicker.
        // (Only at the top: a freeze in the middle of the picture comes and goes, there the field before is the
        // better stand-in.)
        // (Now that the noise after a freeze is no longer drawn, what such a row keeps is its last good line, which
        // for a still picture or an OSD is better than black: blanking only on request, ARDSP_BLANKSTALE.)
        for (int r = 16; d->blankstale && r < 40 && r < lines; r++) {
            if (d->rowstale[r] < 8) continue;
            memset(d->field[r], 16, ARDSP_COLS);
            if (!(r & 1)) memset(d->fieldc[r], 128, ARDSP_COLS);
        }
        d->pal_out = d->pal;
        if (d->fcb) d->fcb(d->user, &d->field[0][0], lines, d->pal, d->avg_line_us, d->field_parity, d->fields);
    }
    d->field_line = 0;
}

// a sample's data flags for the picture: with the tracker's hole_motion (pic, emit_line_body), a picture-only sample (ARDSP_VT_PIC) counts as filled in
static inline unsigned smp_okp(const ardsp_smp_t *p, const int pic) { return p->ok | (pic && !p->ok && p->vt == ARDSP_VT_PIC ? 3u : 0u); }
// NEON in the tracker (aarch64; -DARDSP_SCALAR or -DARDSP_TRK_SCALAR: the plain C, as every other machine builds).
// Same rule as the workers' (docs/LATENCY.md, "NEON in the worker"): every NEON loop does per element the same
// operations in the same order as the box's build compiles the plain C next to it, so the picture does not change.
#if defined(V3_NEON) && !defined(ARDSP_TRK_SCALAR)
#define TRK_NEON 1
// The luma of a line (emit_line_body's pixel loop, the usual case: no wrap in the ring, no column statistics),
// 16 pixels at a time. Per pixel the plain loop takes the samples ip = pos >> 16 and ip + 1 and makes
// yi = (int)(b8 - v0 k8 - (v1 - v0) kf frac), which gcc compiles for the box as fma(v0 - v1, frac * kf, fms(b8, k8, v0)):
// the same here. 1: the line's samples, vv and ok, out of the interleaved ring into two arrays; 2: per 16 pixels the
// samples' local indices (a 16-sample window holds them all while a pixel is under 0.93 samples), vv and ok by table
// look-up, yi clamped to 0 .. 383; 3: the luma curve knee[] by table look-up; 4: the stand-ins (the pixel keeps the
// field before's value without data or where a filled-in value disagrees with it), the noise filter (tnr8[]: tnr[] for
// the differences -128 .. 127, the whole difference outside), the store. Returns the pixels without data ("bad").
static __attribute__((noinline)) int trk_luma(const ardsp_smp_t *restrict sp, const uint32_t pos0, const uint32_t step,
                                              const float k8, const float b8, const float kf, const uint8_t *restrict knee,
                                              const int8_t *restrict t8, const int tnr_on, const int holekeep, uint8_t *restrict px,
                                              uint8_t *restrict hko, const float *restrict hk) {   // (hko: hole_motion's; then ARDSP_VT_PIC samples count as filled in: smp_okp; hk: detail mode 5's comb, off the level index, or NULL)
    float V[ARDSP_COLS + 48] __attribute__((aligned(16))); uint16_t O[ARDSP_COLS + 48] __attribute__((aligned(16)));
    uint16_t Y[ARDSP_COLS] __attribute__((aligned(16))); uint8_t OK[ARDSP_COLS] __attribute__((aligned(16))), HK[ARDSP_COLS] __attribute__((aligned(16)));
    uint8_t NV[ARDSP_COLS] __attribute__((aligned(16)));
    // 1. (ld3 of 32-bit words, four samples: (vt | vv << 16), (cu | cv << 16), (ok | pc << 16); vv in MHz as ardsp_vv():
    // x 2^-10 (ARDSP_KV), exact)
    const int ns = (int)(((uint64_t)pos0 + (uint64_t)step * (ARDSP_COLS - 16)) >> 16) + 16;
    for (int s = 0; s < ns; s += 4) {
        const uint32x4x3_t p = vld3q_u32((const uint32_t *)(const void *)(sp + s));
        vst1q_f32(V + s, vcvtq_n_f32_s32(vshrq_n_s32(vreinterpretq_s32_u32(p.val[0]), 16), 10));
        uint16x4_t o4 = vmovn_u32(p.val[2]);
        if (hko) o4 = vorr_u16(o4, vand_u16(vand_u16(vceqz_u16(o4), vceq_s16(vmovn_s32(vreinterpretq_s32_u32(p.val[0])), vdup_n_s16(ARDSP_VT_PIC))), vdup_n_u16(3)));
        vst1_u16(O + s, o4);
    }
    // 2.
    {
        const uint32x4_t vs = vdupq_n_u32(step), m16 = vdupq_n_u32(0xffff);
        const uint32x4_t j0 = vmulq_u32((uint32x4_t){0, 1, 2, 3}, vs), j1 = vaddq_u32(j0, vshlq_n_u32(vs, 2)), j2 = vaddq_u32(j1, vshlq_n_u32(vs, 2)), j3 = vaddq_u32(j2, vshlq_n_u32(vs, 2));
        const float32x4_t vk8 = vdupq_n_f32(k8), vb8 = vdupq_n_f32(b8), vkf = vdupq_n_f32(kf);
        static const uint8_t pat[4][16] = {{0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3}, {4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7},
                                           {8, 8, 8, 8, 9, 9, 9, 9, 10, 10, 10, 10, 11, 11, 11, 11}, {12, 12, 12, 12, 13, 13, 13, 13, 14, 14, 14, 14, 15, 15, 15, 15}};
        static const uint8_t pat2[2][16] = {{0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7}, {8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14, 14, 15, 15}};
        const uint8x16_t b4 = {0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3}, b2 = {0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1};
        const uint8x16_t P0 = vld1q_u8(pat[0]), P1 = vld1q_u8(pat[1]), P2 = vld1q_u8(pat[2]), P3 = vld1q_u8(pat[3]), Q0 = vld1q_u8(pat2[0]), Q1 = vld1q_u8(pat2[1]);
        const uint16x8_t c383 = vdupq_n_u16(383), c2 = vdupq_n_u16(2), c4 = vdupq_n_u16(4);
        uint32_t pos = pos0;
        for (int x = 0; x < ARDSP_COLS; x += 16, pos += 16 * step) {
            const int i0 = (int)(pos >> 16);
            const uint32x4_t fr = vdupq_n_u32(pos & 0xffff);
            const uint32x4_t q0 = vaddq_u32(fr, j0), q1 = vaddq_u32(fr, j1), q2 = vaddq_u32(fr, j2), q3 = vaddq_u32(fr, j3);   // (pixel's pos - i0 << 16)
            const uint8x16_t li = vcombine_u8(vmovn_u16(vcombine_u16(vshrn_n_u32(q0, 16), vshrn_n_u32(q1, 16))), vmovn_u16(vcombine_u16(vshrn_n_u32(q2, 16), vshrn_n_u32(q3, 16))));
            const uint8x16x4_t Vt = vld1q_u8_x4((const uint8_t *)(V + i0));
            const uint8x16x2_t Ot = vld1q_u8_x2((const uint8_t *)(O + i0));
            const uint8x16_t l4 = vshlq_n_u8(li, 2), l2 = vshlq_n_u8(li, 1);
            int32x4_t y[4];
#define TRK_Y(k, P, q) {                                                                                                   \
                const uint8x16_t ix = vaddq_u8(vqtbl1q_u8(l4, P), b4);                                                    \
                const float32x4_t v0 = vreinterpretq_f32_u8(vqtbl4q_u8(Vt, ix)), v1 = vreinterpretq_f32_u8(vqtbl4q_u8(Vt, vaddq_u8(ix, vdupq_n_u8(4)))); \
                float32x4_t fk = vmulq_f32(vcvtq_f32_u32(vandq_u32(q, m16)), vkf); V3_KEEP(fk);                           \
                float32x4_t dv = vsubq_f32(v0, v1); V3_KEEP(dv);                                                          \
                float32x4_t yf_ = vfmaq_f32(vfmsq_f32(vb8, vk8, v0), dv, fk);                                          \
                if (hk) { V3_KEEP(yf_); yf_ = vsubq_f32(yf_, vld1q_f32(hk + x + 4 * k)); }                                \
                y[k] = vcvtq_s32_f32(yf_); }
            TRK_Y(0, P0, q0) TRK_Y(1, P1, q1) TRK_Y(2, P2, q2) TRK_Y(3, P3, q3)
#undef TRK_Y
            vst1q_u16(Y + x, vminq_u16(vcombine_u16(vqmovun_s32(y[0]), vqmovun_s32(y[1])), c383));      // (clamped to 0 .. 383)
            vst1q_u16(Y + x + 8, vminq_u16(vcombine_u16(vqmovun_s32(y[2]), vqmovun_s32(y[3])), c383));
            uint8x8_t ok8[2], hk8[2];
            for (int h = 0; h < 2; h++) {
                const uint8x16_t ix = vaddq_u8(vqtbl1q_u8(l2, h ? Q1 : Q0), b2);
                const uint16x8_t o0 = vreinterpretq_u16_u8(vqtbl2q_u8(Ot, ix)), o1 = vreinterpretq_u16_u8(vqtbl2q_u8(Ot, vaddq_u8(ix, vdupq_n_u8(2))));
                ok8[h] = vmovn_u16(vbicq_u16(vtstq_u16(o0, o1), vtstq_u16(vorrq_u16(o0, o1), c4)));   // ok0 & ok1, and neither has bit 2 (ARDSP_POSTPAUSE)
                hk8[h] = vmovn_u16(vtstq_u16(vorrq_u16(o0, o1), c2));                    // (ok0 | ok1) & 2: filled in
            }
            vst1q_u8(OK + x, vcombine_u8(ok8[0], ok8[1])); vst1q_u8(HK + x, vcombine_u8(hk8[0], hk8[1]));
        }
    }
    // 3. knee[0 .. 383]: the low byte looked up in the first 256 and in the last 128 entries, the high byte picks
    {
        const uint8x16x4_t K0 = vld1q_u8_x4(knee), K1 = vld1q_u8_x4(knee + 64), K2 = vld1q_u8_x4(knee + 128), K3 = vld1q_u8_x4(knee + 192);
        const uint8x16x4_t K4 = vld1q_u8_x4(knee + 256), K5 = vld1q_u8_x4(knee + 320);
        const uint8x16_t c64 = vdupq_n_u8(64), c128 = vdupq_n_u8(128), c192 = vdupq_n_u8(192);
        for (int x = 0; x < ARDSP_COLS; x += 16) {
            const uint16x8_t ya = vld1q_u16(Y + x), yb = vld1q_u16(Y + x + 8);
            const uint8x16_t lo = vcombine_u8(vmovn_u16(ya), vmovn_u16(yb)), hi = vcombine_u8(vshrn_n_u16(ya, 8), vshrn_n_u16(yb, 8));
            uint8x16_t n0 = vqtbl4q_u8(K0, lo);
            n0 = vqtbx4q_u8(n0, K1, vsubq_u8(lo, c64)); n0 = vqtbx4q_u8(n0, K2, vsubq_u8(lo, c128)); n0 = vqtbx4q_u8(n0, K3, vsubq_u8(lo, c192));
            const uint8x16_t n1 = vqtbx4q_u8(vqtbl4q_u8(K4, lo), K5, vsubq_u8(lo, c64));
            vst1q_u8(NV + x, vbslq_u8(vceqzq_u8(hi), n0, n1));
        }
    }
    // 4.
    uint8x16_t cnt = vdupq_n_u8(0);
    {
        const uint8x16_t hkv = vdupq_n_u8((uint8_t)(holekeep > 255 ? 255 : holekeep)), hkon = vdupq_n_u8(holekeep ? 0xff : 0);
        const uint8x16_t c64 = vdupq_n_u8(64), c128 = vdupq_n_u8(128), c127 = vdupq_n_u8(127), c192 = vdupq_n_u8(192);
        const uint8_t *const tu = (const uint8_t *)t8;
        const uint8x16x4_t T0 = vld1q_u8_x4(tu), T1 = vld1q_u8_x4(tu + 64), T2 = vld1q_u8_x4(tu + 128), T3 = vld1q_u8_x4(tu + 192);
        for (int x = 0; x < ARDSP_COLS; x += 16) {
            const uint8x16_t nv = vld1q_u8(NV + x), old = vld1q_u8(px + x), ok = vld1q_u8(OK + x);
            uint8x16_t o = nv;
            if (tnr_on) {
                const uint8x16_t in = vandq_u8(vcleq_u8(vqsubq_u8(nv, old), c127), vcleq_u8(vqsubq_u8(old, nv), c128));   // nv - old in -128 .. 127
                const uint8x16_t ti = vaddq_u8(vsubq_u8(nv, old), c128);
                uint8x16_t t = vqtbl4q_u8(T0, ti);
                t = vqtbx4q_u8(t, T1, vsubq_u8(ti, c64)); t = vqtbx4q_u8(t, T2, vsubq_u8(ti, c128)); t = vqtbx4q_u8(t, T3, vsubq_u8(ti, c192));
                o = vbslq_u8(in, vaddq_u8(old, t), nv);
            }
            const uint8x16_t keep = vandq_u8(vandq_u8(vld1q_u8(HK + x), hkon), vcgtq_u8(vabdq_u8(nv, old), hkv));
            vst1q_u8(px + x, vbslq_u8(vbicq_u8(ok, keep), o, old));
            if (hko) vst1q_u8(hko + x, vorrq_u8(vandq_u8(ok, vld1q_u8(HK + x)), vbicq_u8(vdupq_n_u8(2), ok)));   // (hole_motion: with data and filled in 0xff, without data 2)
            cnt = vsubq_u8(cnt, ok);                                              // (one per pixel with data: ok is 0xff)
        }
    }
    return ARDSP_COLS - (int)vaddlvq_u8(cnt);
}
// The colour speckle filter (emit_line_body, ARDSP_CSM on): cells 0 .. 175, eight at a time, all in 16-bit integers as
// the plain loop has them (no value leaves the int16 range: cells 0 .. 255, the running values 0 .. 4080), with the
// same rounding (rounding shifts: (x + 2^(n-1)) >> n). Cells without data (-1000) are left alone, as are their pc[]
// and fcs[]. Returns the first cell left to the plain loop.
static __attribute__((noinline)) int trk_csm(const int16_t *restrict cu_, const int16_t *restrict cv_, uint8_t *restrict pc, int16_t *restrict fcs) {
    const int16x8_t inval = vdupq_n_s16(-1000), c2 = vdupq_n_s16(2), c20 = vdupq_n_s16(20), c56 = vdupq_n_s16(56), m1 = vdupq_n_s16(-1);
    const uint16x8_t cff = vdupq_n_u16(0xff);
    int i = 0;
    for (; i + 8 <= ARDSP_COLS / 4 - 4; i += 8) {
        const int16x8_t u = vld1q_s16(cu_ + i), v = vld1q_s16(cv_ + i);
        const int16x8_t ul = i ? vld1q_s16(cu_ + i - 1) : vextq_s16(inval, u, 7), vl = i ? vld1q_s16(cv_ + i - 1) : vextq_s16(inval, v, 7);
        const int16x8_t ur = vld1q_s16(cu_ + i + 1), vr = vld1q_s16(cv_ + i + 1);
        const uint16x8_t ok = vmvnq_u16(vceqq_s16(u, inval)), okl = vmvnq_u16(vceqq_s16(ul, inval)), okr = vmvnq_u16(vceqq_s16(ur, inval));
        // with the neighbours on the line: (left + 2 this + right + 2) >> 2, a neighbour without data replaced by this cell
        const int16x8_t su = vshrq_n_s16(vaddq_s16(vaddq_s16(vbslq_s16(okl, ul, u), vbslq_s16(okr, ur, u)), vaddq_s16(vshlq_n_s16(u, 1), c2)), 2);
        const int16x8_t sv = vshrq_n_s16(vaddq_s16(vaddq_s16(vbslq_s16(okl, vl, v), vbslq_s16(okr, vr, v)), vaddq_s16(vshlq_n_s16(v, 1), c2)), 2);
        // with the fields before: the running value (16 x finer), started from the output when it is 0, 0
        int16x8x2_t s = vld2q_s16(fcs + 2 * i);
        uint16x8x2_t w = vld2q_u16((uint16_t *)(void *)(pc + 4 * i));               // (pc[4i] | pc[4i + 1] << 8, and the same again)
        const uint16x8_t z = vandq_u16(vceqzq_s16(s.val[0]), vceqzq_s16(s.val[1]));
        int16x8_t s0 = vbslq_s16(z, vreinterpretq_s16_u16(vshlq_n_u16(vandq_u16(w.val[0], cff), 4)), s.val[0]);
        int16x8_t s1 = vbslq_s16(z, vreinterpretq_s16_u16(vshlq_n_u16(vshrq_n_u16(w.val[0], 8), 4)), s.val[1]);
        const int16x8_t du = vsubq_s16(vshlq_n_s16(su, 4), s0), dv = vsubq_s16(vshlq_n_s16(sv, 4), s1);
        const int16x8_t ch = vshrq_n_s16(vaddq_s16(vabsq_s16(du), vabsq_s16(dv)), 4);
        // -sh: -3 below 20, -2 below 56, else -1
        const int16x8_t nsh = vaddq_s16(m1, vaddq_s16(vreinterpretq_s16_u16(vcltq_s16(ch, c56)), vreinterpretq_s16_u16(vcltq_s16(ch, c20))));
        s0 = vaddq_s16(s0, vrshlq_s16(du, nsh)); s1 = vaddq_s16(s1, vrshlq_s16(dv, nsh));
        const uint8x8x2_t nuv = vzip_u8(vqmovun_s16(vrshrq_n_s16(s0, 4)), vqmovun_s16(vrshrq_n_s16(s1, 4)));
        const uint16x8_t nw = vreinterpretq_u16_u8(vcombine_u8(nuv.val[0], nuv.val[1]));
        w.val[0] = vbslq_u16(ok, nw, w.val[0]); w.val[1] = vbslq_u16(ok, nw, w.val[1]);
        vst2q_u16((uint16_t *)(void *)(pc + 4 * i), w);
        s.val[0] = vbslq_s16(ok, s0, s.val[0]); s.val[1] = vbslq_s16(ok, s1, s.val[1]);
        vst2q_s16(fcs + 2 * i, s);
    }
    return i;
}
// The chroma of a line's 180 cells (emit_line_body, NTSC: STANDARD's loop, with or without the level table, and
// LEGACY's with it, which gcc compiles alike), the arithmetic four cells at a time. 1: the cells' samples out of the ring one by one (this line's and
// the one a line earlier: chroma and data flags), the table entries for each cell's brightness; 2: per four cells the
// plain loop's operations as the box's build has them: the two-line mean ((a + b) x 0.5), the products with the
// reference as fused multiply-adds (ci kr - cr ki as -(cr ki - ci kr), its sign then taken into the gain), the level
// table's rotation the same way (clut_c NULL: no table, no rotation), the coring on fv'^2 + fu'^2 (fused), + ou / ov
// (128.5 + the Cb / Cr offsets; a cored cell gets their integer part),
// truncation, 0 .. 255. ks[4]: the reference for each quarter of the line (LEGACY: the same four times). Writes cu_[],
// cv_[] (-1000 = no data).
static __attribute__((noinline)) void trk_chroma(const ardsp_smp_t *restrict rb, const int64_t base, uint32_t pos, const uint32_t step2, const int Lr,
                                                const float ks[4][2], const float gu, const float gv, const float core2, const float ou, const float ov,
                                                const float *restrict clut_c, const float *restrict clut_s, const uint8_t *restrict px,
                                                int16_t *restrict cu_, int16_t *restrict cv_, const int pic) {
    enum { NC = ARDSP_COLS / 4 };
    float C[2 * NC] __attribute__((aligned(16))), P[2 * NC] __attribute__((aligned(16))), G[NC] __attribute__((aligned(16))), S[NC] __attribute__((aligned(16)));
    float KR[NC + 4] __attribute__((aligned(16))), KI[NC + 4] __attribute__((aligned(16)));
    uint32_t F1[NC] __attribute__((aligned(16))), F2[NC] __attribute__((aligned(16)));
    uint8_t BQ[NC + 12] __attribute__((aligned(16)));
    const int table = clut_c != NULL;
    if (table) for (int c = 0; c < NC; c += 4) {                       // each cell's brightness: (sum of its 4 pixels) >> 4
        const uint32x4_t sm = vpaddlq_u16(vpaddlq_u8(vld1q_u8(px + 4 * c)));
        vst1_lane_u32((uint32_t *)(void *)(BQ + c), vreinterpret_u32_u8(vmovn_u16(vcombine_u16(vshrn_n_u32(sm, 4), vdup_n_u16(0)))), 0);
    }
    for (int s = 0; s < 4; s++) {                                      // (each quarter overwrites the spill of the one before)
        const float32x4_t kr = vdupq_n_f32(ks[s][0]), ki = vdupq_n_f32(ks[s][1]);
        for (int c = s * (NC / 4); c < s * (NC / 4) + 48 && c + 4 <= NC + 4; c += 4) { vst1q_f32(KR + c, kr); vst1q_f32(KI + c, ki); }
    }
    for (int c = 0; c < NC; c++, pos += step2) {
        const int64_t i = base + (pos >> 16);
        const ardsp_smp_t *const p = &rb[R(i)], *const q = &rb[R(i - Lr)];
        C[2 * c] = ardsp_cu(p); C[2 * c + 1] = ardsp_cv(p); P[2 * c] = ardsp_cu(q); P[2 * c + 1] = ardsp_cv(q);
        const unsigned op = smp_okp(p, pic), oq = smp_okp(q, pic);
        F1[c] = op && !(op & 4) ? ~0u : 0; F2[c] = oq && !(oq & 4) ? ~0u : 0;   // (bit 2: no colour from it)
        if (table) { G[c] = clut_c[BQ[c]]; S[c] = clut_s[BQ[c]]; }
    }
    const float32x4_t half = vdupq_n_f32(0.5f), vgu = vdupq_n_f32(gu), ngv = vdupq_n_f32(-gv), vc2 = vdupq_n_f32(core2);
    const float32x4_t c1285u = vdupq_n_f32(ou), c1285v = vdupq_n_f32(ov);           // (128.5 + the Cb / Cr offsets)
    const int32x4_t z = vdupq_n_s32(0), c255 = vdupq_n_s32(255), c128u = vdupq_n_s32((int)ou), c128v = vdupq_n_s32((int)ov), cnone = vdupq_n_s32(-1000);
    for (int c = 0; c < NC; c += 4) {
        const float32x4x2_t a = vld2q_f32(C + 2 * c), b = vld2q_f32(P + 2 * c);
        const uint32x4_t f2 = vld1q_u32(F2 + c);
        float32x4_t sr = vaddq_f32(a.val[0], b.val[0]), si = vaddq_f32(a.val[1], b.val[1]); V3_KEEP(sr); V3_KEEP(si);
        float32x4_t mr = vmulq_f32(sr, half), mi = vmulq_f32(si, half); V3_KEEP(mr); V3_KEEP(mi);
        const float32x4_t cr = vbslq_f32(f2, mr, a.val[0]), ci = vbslq_f32(f2, mi, a.val[1]);
        const float32x4_t kr = vld1q_f32(KR + c), ki = vld1q_f32(KI + c);
        float32x4_t t1 = vmulq_f32(cr, ki), t2 = vmulq_f32(ci, ki); V3_KEEP(t1); V3_KEEP(t2);
        float32x4_t fv = vmulq_f32(vfmsq_f32(t1, ci, kr), ngv), fu = vmulq_f32(vfmaq_f32(t2, cr, kr), vgu); V3_KEEP(fv); V3_KEEP(fu);
        float32x4_t fv2 = fv, fu2 = fu;
        if (table) {
            const float32x4_t gc = vld1q_f32(G + c), gs = vld1q_f32(S + c);
            float32x4_t t3 = vmulq_f32(fv, gc), t4 = vmulq_f32(fv, gs); V3_KEEP(t3); V3_KEEP(t4);
            fv2 = vfmaq_f32(t3, fu, gs); fu2 = vnegq_f32(vfmsq_f32(t4, fu, gc));
        }
        float32x4_t sq = vmulq_f32(fv2, fv2); V3_KEEP(sq);
        const uint32x4_t on = vcgeq_f32(vfmaq_f32(sq, fu2, fu2), vc2);       // (else: no colour, 128)
        const int32x4_t u = vbslq_s32(on, vminq_s32(vmaxq_s32(vcvtq_s32_f32(vaddq_f32(fu2, c1285u)), z), c255), c128u);
        const int32x4_t v = vbslq_s32(on, vminq_s32(vmaxq_s32(vcvtq_s32_f32(vaddq_f32(fv2, c1285v)), z), c255), c128v);
        vst1_s16(cu_ + c, vmovn_s32(vbslq_s32(vld1q_u32(F1 + c), u, cnone))); vst1_s16(cv_ + c, vmovn_s32(v));
    }
}
// freerun(): one snow line (the usual case: no wrap, a pixel under a sample). As the plain loops: every sample's grey
// value (int)(128 + (mid - vv) k), clamped (gcc: fma(128, mid - vv, k), vectorised; the same here), in sample order with
// a sample without data taking its stand-in a little earlier (131, 257 samples back) or keeping the value before it -
// sixteen samples at a time where all have data, one by one (the plain loop's code) where not -, then each pixel's
// sample by table look-up within a 16-sample window (li[], i0[]: per pixel and per 16 pixels, made for the fixed step).
static __attribute__((noinline)) void trk_snow(const ardsp_smp_t *restrict sp, const int nv, const float mid, const float k,
                                              const uint8_t *restrict li, const uint16_t *restrict i0, uint8_t *restrict px) {
    uint8_t tv[ARDSP_COLS + 32] __attribute__((aligned(16))), okm[ARDSP_COLS + 32] __attribute__((aligned(16))), vf[ARDSP_COLS + 32] __attribute__((aligned(16)));
    const float32x4_t vmid = vdupq_n_f32(mid), vk = vdupq_n_f32(k), c128 = vdupq_n_f32(128.0f);
    const uint32x4_t okbits = vdupq_n_u32(0xffffu);
    for (int s = 0; s < nv; s += 8) {
        uint16x4_t t[2], o[2];
        for (int h = 0; h < 2; h++) {
            const uint32x4x3_t p = vld3q_u32((const uint32_t *)(const void *)(sp + s + 4 * h));   // ((vt, vv), (cu, cv), (ok, pc))
            float32x4_t dv = vsubq_f32(vmid, vcvtq_n_f32_s32(vshrq_n_s32(vreinterpretq_s32_u32(p.val[0]), 16), 10)); V3_KEEP(dv);
            t[h] = vqmovun_s32(vcvtq_s32_f32(vfmaq_f32(c128, dv, vk)));                     // (below 0: 0)
            o[h] = vmovn_u32(vtstq_u32(p.val[2], okbits));
        }
        vst1_u8(tv + s, vqmovn_u16(vcombine_u16(t[0], t[1])));                                // (above 255: 255)
        vst1_u8(okm + s, vmovn_u16(vcombine_u16(o[0], o[1])));
    }
    int last = 110;
    for (int s = 0; s < nv; s += 16) {
        const uint8x16_t ok = vld1q_u8(okm + s);
        if (s + 16 <= nv && vminvq_u8(ok)) { vst1q_u8(vf + s, vld1q_u8(tv + s)); last = tv[s + 15]; continue; }
        for (int j = s; j < s + 16 && j < nv; j++) {
            if (okm[j]) last = tv[j];
            else {
                const ardsp_smp_t *p = sp + j - 131;                 // (inside a capture pause: noise from a little earlier)
                if (!p->ok) p = sp + j - 257;
                if (p->ok) { const int v = (int)(128.0f + (mid - ardsp_vv(p)) * k); last = v < 0 ? 0 : v > 255 ? 255 : v; }
            }
            vf[j] = (uint8_t)last;
        }
    }
    for (int b = 0; b < ARDSP_COLS / 16; b++) vst1q_u8(px + 16 * b, vqtbl1q_u8(vld1q_u8(vf + i0[b]), vld1q_u8(li + 16 * b)));
}
// acquire(): n samples (n a multiple of 4) of one folded line into the consecutive bins pf[0 ..], pc[0 ..], four bins at
// a time: each bin gets its sample added (where it has data) in the same order as the plain loop adds them.
static __attribute__((noinline)) int trk_fold(const ardsp_smp_t *restrict p, const int n, float *restrict pf, int *restrict pc) {
    const uint32x4_t okbits = vdupq_n_u32(0xffffu);
    for (int j = 0; j < n; j += 4) {
        const uint32x4x3_t a = vld3q_u32((const uint32_t *)(const void *)(p + j));        // ((vt, vv), (cu, cv), (ok, pc))
        const float32x4_t vt = vcvtq_n_f32_s32(vshrq_n_s32(vshlq_n_s32(vreinterpretq_s32_u32(a.val[0]), 16), 16), 10);   // (as ardsp_vt(): exact)
        const uint32x4_t m = vtstq_u32(a.val[2], okbits);
        const float32x4_t f = vld1q_f32(pf + j);
        vst1q_f32(pf + j, vbslq_f32(m, vaddq_f32(f, vt), f));
        vst1q_s32(pc + j, vsubq_s32(vld1q_s32(pc + j), vreinterpretq_s32_u32(m)));
    }
    return n;
}
// track(): the template correlation, four lags at a time (lanes), each lag as the box's build makes it (gcc vectorises
// the plain loop over the taps): four partial sums of every fourth tap (fused multiply-adds), added pairwise
// ((s0 + s1) + (s2 + s3)), then the last TL % 4 taps one by one (with TL <= 3: those alone, from 0). cl[] gets nc
// rounded up to 4 lags (seg[] has room behind the window; the extra lags are not used).
static __attribute__((noinline)) void trk_corr(const float *restrict seg, const float *restrict T, const int TLn, const int nc, float *restrict cl) {
    const int nq = TLn > 3 ? TLn >> 2 : 0, j0 = nq << 2;
    for (int i = 0; i < nc; i += 4) {
        float32x4_t r = vdupq_n_f32(0);
        const float *const x = seg + i;
        if (nq) {
            float32x4_t a0 = r, a1 = r, a2 = r, a3 = r;
            for (int k = 0; k < 4 * nq; k += 4) {
                const float32x4_t t = vld1q_f32(T + k);
                a0 = vfmaq_f32(a0, vld1q_f32(x + k), t); a1 = vfmaq_f32(a1, vld1q_f32(x + k + 1), t);
                a2 = vfmaq_f32(a2, vld1q_f32(x + k + 2), t); a3 = vfmaq_f32(a3, vld1q_f32(x + k + 3), t);
            }
            r = vpaddq_f32(vpaddq_f32(a0, a1), vpaddq_f32(a2, a3));
        }
        for (int j = j0; j < TLn; j++) r = vfmaq_f32(r, vld1q_f32(x + j), vdupq_n_f32(T[j]));
        vst1q_f32(cl + i, r);
    }
}
// track(): the search window out of the ring (no wrap inside it): vt where there is data, else 0, and the data flags.
// Four samples more may be written (seg[], segok[] have room).
static __attribute__((noinline)) void trk_seg(const ardsp_smp_t *restrict sp, const int n, float *restrict seg, uint8_t *restrict segok) {
    const uint32x4_t okbits = vdupq_n_u32(0xffffu);
    for (int j = 0; j < n; j += 4) {
        const uint32x4x3_t p = vld3q_u32((const uint32_t *)(const void *)(sp + j));      // ((vt, vv), (cu, cv), (ok, pc))
        const uint32x4_t vt = vreinterpretq_u32_f32(vcvtq_n_f32_s32(vshrq_n_s32(vshlq_n_s32(vreinterpretq_s32_u32(p.val[0]), 16), 16), 10));
        const uint32x4_t m = vtstq_u32(p.val[2], okbits);
        vst1q_f32(seg + j, vreinterpretq_f32_u32(vandq_u32(vt, m)));
        const uint8x8_t f = vmovn_u16(vcombine_u16(vmovn_u32(vshrq_n_u32(m, 31)), vdup_n_u16(0)));
        vst1_lane_u32((uint32_t *)(void *)(segok + j), vreinterpret_u32_u8(f), 0);
    }
}
#endif

// DMA wide, detail mode 5: the line comb's part of a line's luma (cmb_line below; trk_luma / the plain pixel loop take it
// off each pixel's level index): the envelope D of this line (the comb ring, between the two grid samples linearly) less
// the comb line before's at the same pixel, halved (the chroma cancels, dma_wide.inc dmaw_cmb_t), times cg, put back on
// the subcarrier (the ring's reference: ph, 2^32 a turn, a table of 4096), faded out where the two lines' luma or chroma
// differ (th: from th[0] to th[1] IRE of luma, th[2] to th[3] of chroma; ire: MHz an IRE).
static float cmb_cos[4096], cmb_sin[4096];
// (detail mode 5: the comb's part comes off a pixel's level only after the level is computed as without it, in the
// NEON loop and in the plain one alike: -ffast-math would otherwise fold it into the chain differently in each)
#if defined(__aarch64__)
#define CMB_KEEP(x) __asm__("" : "+w"(x))
#elif defined(__SSE2__)
#define CMB_KEEP(x) __asm__("" : "+x"(x))
#else
#define CMB_KEEP(x) ((void)0)
#endif
// Detail mode 5: four grid samples out of the rings as integers (the rings' units: vv 1/1024 MHz, cu, cv and the
// envelope dr, di 1/2048 MHz) and m, all ones where the sample has data and an envelope. NEON: ld3 of the samples'
// 32-bit words, ld2 of the envelope; plain: one by one (the same integers).
typedef float cmb_f4 __attribute__((vector_size(16)));
typedef int32_t cmb_i4 __attribute__((vector_size(16)));
typedef struct { cmb_i4 vv, cu, cv, dr, di, m; } cmb_s4;
static inline void cmb_ld4(const ardsp_smp_t *restrict sp, const int16_t *restrict xs, cmb_s4 *restrict o) {
#ifdef TRK_NEON
    const uint32x4x3_t p = vld3q_u32((const uint32_t *)(const void *)sp);
    const int16x4x2_t a = vld2_s16(xs);
    o->vv = (cmb_i4)vshrq_n_s32(vreinterpretq_s32_u32(p.val[0]), 16);
    o->cu = (cmb_i4)vshrq_n_s32(vshlq_n_s32(vreinterpretq_s32_u32(p.val[1]), 16), 16);
    o->cv = (cmb_i4)vshrq_n_s32(vreinterpretq_s32_u32(p.val[1]), 16);
    o->dr = (cmb_i4)vmovl_s16(a.val[0]); o->di = (cmb_i4)vmovl_s16(a.val[1]);
    o->m = (cmb_i4)vandq_u32(vtstq_u32(p.val[2], vdupq_n_u32(0xffff)), vreinterpretq_u32_s32(vmovl_s16(vreinterpret_s16_u16(vmvn_u16(vceq_s16(a.val[0], vdup_n_s16(-32768)))))));
#else
    int32_t t_[6][4];
    for (int l = 0; l < 4; l++) {
        t_[0][l] = sp[l].vv; t_[1][l] = sp[l].cu; t_[2][l] = sp[l].cv; t_[3][l] = xs[2 * l]; t_[4][l] = xs[2 * l + 1];
        t_[5][l] = sp[l].ok && xs[2 * l] != -32768 ? -1 : 0;
    }
    memcpy(&o->vv, t_[0], 16); memcpy(&o->cu, t_[1], 16); memcpy(&o->cv, t_[2], 16); memcpy(&o->dr, t_[3], 16); memcpy(&o->di, t_[4], 16); memcpy(&o->m, t_[5], 16);
#endif
}
static inline cmb_f4 cmb_cvt(cmb_i4 x) { return __builtin_convertvector(x, cmb_f4); }
static inline cmb_f4 cmb_abs(cmb_f4 x) { const cmb_i4 k = {INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX}; return (cmb_f4)((cmb_i4)x & k); }
static inline cmb_i4 cmb_iabs(cmb_i4 x) { const cmb_i4 s = x >> 31; return (x ^ s) - s; }
static inline cmb_f4 cmb_min(cmb_f4 a, cmb_f4 b) { const cmb_i4 m = a < b; return (cmb_f4)(((cmb_i4)a & m) | ((cmb_i4)b & ~m)); }
static inline cmb_f4 cmb_c01(cmb_f4 x) {                          // (clamped to 0 .. 1)
    const cmb_f4 z = {0, 0, 0, 0}, o = {1, 1, 1, 1}; cmb_i4 m = x < z; x = (cmb_f4)((cmb_i4)x & ~m); m = x > o; return (cmb_f4)(((cmb_i4)o & m) | ((cmb_i4)x & ~m));
}
// the subcarrier at 16 pixels: the block's phasor (br_, bi_) turned by er, ei (e^(j k dph));
// each product kept apart (no fused multiply-add: the same values wherever it is inlined)
static inline void cmb_sub16(const float br_, const float bi_, const float *er, const float *ei, float *restrict PRb, float *restrict PIb) {
    const cmb_f4 br = {br_, br_, br_, br_}, bi = {bi_, bi_, bi_, bi_};
    for (int k = 0; k < 16; k += 4) {
        cmb_f4 E, I; memcpy(&E, er + k, sizeof E); memcpy(&I, ei + k, sizeof I);
        cmb_f4 a_ = br * E, b_ = bi * I; CMB_KEEP(a_); CMB_KEEP(b_); const cmb_f4 pr = a_ - b_;
        cmb_f4 c_ = br * I, d_ = bi * E; CMB_KEEP(c_); CMB_KEEP(d_); const cmb_f4 pi = c_ + d_;
        memcpy(PRb + k, &pr, sizeof pr); memcpy(PIb + k, &pi, sizeof pi);
    }
}
// Detail mode 5, pass 1's int16 parts. Eight grid samples out of the rings (the rings' units: vv 1/1024 MHz, cu, cv and
// the envelope dr, di 1/2048 MHz) and m, all ones where the sample has data and an envelope. NEON: two ld3 of the
// samples' 32-bit words, ld2 of the envelope; plain: one by one (the same integers).
typedef int16_t cmb_s8 __attribute__((vector_size(16)));
typedef struct { cmb_s8 vv, cu, cv, dr, di, m; } cmb_s8x;
static inline void cmb_ld8(const ardsp_smp_t *restrict sp, const int16_t *restrict xs, cmb_s8x *restrict o) {
#ifdef TRK_NEON
    const uint32x4x3_t p = vld3q_u32((const uint32_t *)(const void *)sp), q = vld3q_u32((const uint32_t *)(const void *)(sp + 4));
    const int16x8x2_t a = vld2q_s16(xs);
    o->vv = (cmb_s8)vuzp2q_s16(vreinterpretq_s16_u32(p.val[0]), vreinterpretq_s16_u32(q.val[0]));
    o->cu = (cmb_s8)vuzp1q_s16(vreinterpretq_s16_u32(p.val[1]), vreinterpretq_s16_u32(q.val[1]));
    o->cv = (cmb_s8)vuzp2q_s16(vreinterpretq_s16_u32(p.val[1]), vreinterpretq_s16_u32(q.val[1]));
    const uint16x8_t ok = vtstq_u16(vuzp1q_u16(vreinterpretq_u16_u32(p.val[2]), vreinterpretq_u16_u32(q.val[2])), vdupq_n_u16(0xffff));
    o->dr = (cmb_s8)a.val[0]; o->di = (cmb_s8)a.val[1];
    o->m = (cmb_s8)vbicq_u16(ok, vceqq_s16(a.val[0], vdupq_n_s16(-32768)));
#else
    int16_t t_[6][8];
    for (int l = 0; l < 8; l++) {
        t_[0][l] = sp[l].vv; t_[1][l] = sp[l].cu; t_[2][l] = sp[l].cv; t_[3][l] = xs[2 * l]; t_[4][l] = xs[2 * l + 1];
        t_[5][l] = (int16_t)(sp[l].ok && xs[2 * l] != -32768 ? -1 : 0);
    }
    memcpy(&o->vv, t_[0], 16); memcpy(&o->cu, t_[1], 16); memcpy(&o->cv, t_[2], 16); memcpy(&o->dr, t_[3], 16); memcpy(&o->di, t_[4], 16); memcpy(&o->m, t_[5], 16);
#endif
}
// ((a b + 2^14) >> 15, as sqrdmulh; b never -32768 here) ; |x| (-32768 stays); (a - b) >> 1 without overflow, as shsub
static inline cmb_s8 cmb_qrdmulh(cmb_s8 a, cmb_s8 b) {
#ifdef TRK_NEON
    return (cmb_s8)vqrdmulhq_s16((int16x8_t)a, (int16x8_t)b);
#else
    cmb_s8 r; for (int l = 0; l < 8; l++) r[l] = (int16_t)(((((int32_t)a[l] * b[l]) >> 14) + 1) >> 1);
    return r;
#endif
}
static inline cmb_i4 cmb_lo32(cmb_s8 x) {                       // (lanes 0 - 3 / 4 - 7 widened)
#ifdef TRK_NEON
    return (cmb_i4)vmovl_s16(vget_low_s16((int16x8_t)x));
#else
    return __builtin_convertvector(__builtin_shufflevector(x, x, 0, 1, 2, 3), cmb_i4);
#endif
}
static inline cmb_i4 cmb_hi32(cmb_s8 x) {
#ifdef TRK_NEON
    return (cmb_i4)vmovl_high_s16((int16x8_t)x);
#else
    return __builtin_convertvector(__builtin_shufflevector(x, x, 4, 5, 6, 7), cmb_i4);
#endif
}
static inline cmb_s8 cmb_abs16(cmb_s8 x) { const cmb_s8 s = x >> 15; return (x ^ s) - s; }
static inline cmb_s8 cmb_hsub16(cmb_s8 a, cmb_s8 b) { return (a >> 1) - (b >> 1) - (~a & b & 1); }
static inline cmb_s8 cmb_min16(cmb_s8 a, cmb_s8 b) { const cmb_s8 m = a < b; return (a & m) | (b & ~m); }
// a fade as a Q14 ramp: x (units) from 0 to r gives 0 .. 16384: qrdmulh(clamp(x, 0, r), M) << e, M Q15 (r M 2^e / 32768
// = 16384); t: the threshold the caller measures x from
typedef struct { cmb_s8 t, r, M; int e; } cmb_rp_t;
static void cmb_ramp(float t, float r, cmb_rp_t *o) {
    int ri_ = (int)lrintf(r); ri_ = ri_ < 1 ? 1 : ri_ > 32767 ? 32767 : ri_;
    const int ti_ = (int)lrintf(t < -32768.0f ? -32768.0f : t > 32767.0f ? 32767.0f : t);
    const double S = 16384.0 / ri_; int e = 0; while (S * 32768.0 / (double)(1 << e) > 32767.0) e++;
    const int M = (int)lrint(S * 32768.0 / (double)(1 << e));
    for (int l = 0; l < 8; l++) { o->t[l] = (int16_t)ti_; o->r[l] = (int16_t)ri_; o->M[l] = (int16_t)(M > 32767 ? 32767 : M); }
    o->e = e;
}
static inline cmb_s8 cmb_rampv(cmb_s8 x, const cmb_rp_t *p) {
    const cmb_s8 z = {0}; x = (x & ~(cmb_s8)(x < z)); x = cmb_min16(x, p->r);
    return cmb_qrdmulh(x, p->M) << p->e;
}
// Detail mode 5's line comb for one line (emit_line_body), in two passes. 1, on the line's grid samples (ns from ring
// index i0; the comb line's are dlt samples back, its values interpolated with one weight for the whole line), four at
// a time straight from the rings (cmb_ld4), in the rings' units, generic vectors (the same code in every build):
// Y = (D - D_before) / 2 (the line before turned by rr, ri), faded where the luma or the chroma differ from the line
// before (th, IRE), cored (core: a floor in IRE or core[2] times the noise nlev, plus a part of the chroma's size),
// times the comb path's gain cg; none where either has no envelope or no data. The small values' share for the noise
// estimate: nsum (below nlev) of ncnt. 2, per pixel: Y between its two samples (as the luma), turned by the subcarrier
// at the pixel (the ring's reference: ph, dph turns as 2^32), the real part times k8: hk[], which the luma loop takes off
// the pixel's level index. (Before: the samples first into twelve float arrays of 1448 a line, 70 KB of stack: on the
// A55, whose L1 is 32 KB with no L2 behind it, 26 us a line.)
static __attribute__((noinline)) void cmb_line(const ardsp_smp_t *restrict rb, const int16_t *restrict xs, const int64_t i0, const int ns, const double dlt,
                                               uint32_t pos, const uint32_t step, const uint32_t ph, const uint32_t dph, const float k8,
                                               const float cg, const float ire, const float *th, const float rr, const float ri, const float *core,
                                               const float nlev, float *restrict nsum, int *restrict ncnt, float *restrict hk) {
    enum { NX = ARDSP_COLS, NG = 2 * ARDSP_COLS + 8 };
    const float ku = 1.0f / 65536.0f, KV = ARDSP_KV, KC = ARDSP_KC;
    const float ca0 = cg > 0 ? core[0] * ire / cg : 0, ca = (ca0 > core[2] * nlev ? ca0 : core[2] * nlev) * KC;   // (the coring's floor, chroma units)
    float YC[2 * NG + 48] __attribute__((aligned(16)));                // (Y a sample, re and im side by side)
    const int n_ = ns < NG ? ns : NG;
    // 1. (eight samples at a time in int16, the rings' units (vv 1/1024 MHz, chroma and envelope 1/2048 MHz): the line
    // before between its two samples by a Q15 weight, Y = (D - D_before) / 2 exact (halving subtract), the fades as
    // Q14 ramps (cmb_ramp), their product Q13; then Y times the weight in float, the units and cg in one factor. Only
    // the rounding multiply (cmb_qrdmulh) and the loads are NEON intrinsics; the plain build does the same integers.)
    const int64_t dI = (int64_t)floor(dlt); const float f = (float)(1.0 - (dlt - (double)dI));   // (sample i's comb point: i - dI - 1 + f)
    const int fn = f >= 0.5f, rot = !(rr == 1.0f && ri == 0.0f);
    const ardsp_smp_t *const sc = rb + i0, *const sq = rb + (i0 - dI - 1);
    const int16_t *const xc = xs + 2 * i0, *const xq = xs + 2 * (i0 - dI - 1);
    cmb_rp_t rv, rc, rk;
    cmb_ramp(th[1] * ire * KV, (th[1] - th[0]) * ire * KV, &rv); cmb_ramp(th[3] * ire * KC, (th[3] - th[2]) * ire * KC, &rc);
    cmb_ramp(0, ca, &rk);
    const int f15 = (int)lrintf(f * 32768.0f);
#define CMB_V8(x) {x, x, x, x, x, x, x, x}
    const cmb_s8 vf = CMB_V8((int16_t)(f15 > 32767 ? 32767 : f15)), vrr = CMB_V8((int16_t)lrintf(rr * 32767.0f)), vri = CMB_V8((int16_t)lrintf(ri * 32767.0f));
    const cmb_s8 vca = rk.r, vcr = CMB_V8((int16_t)lrintf(core[1] * 32768.0f > 32767.0f ? 32767.0f : core[1] * 32768.0f));
    const float nlu = nlev * KC; const cmb_s8 vnl = CMB_V8((int16_t)(nlu > 32767.0f ? 32767 : (int)nlu + 1));   // (ym < nlev: ym <= floor(nlev))
    const cmb_s8 l8 = {0, 1, 2, 3, 4, 5, 6, 7}, vn = CMB_V8((int16_t)n_), m13 = CMB_V8(8191);
    const float kw = cg / KC / 8192.0f; const cmb_f4 vkw = {kw, kw, kw, kw};
#undef CMB_V8
    cmb_s8 nsv = {0}, ncv = {0};
    cmb_s8x qa; cmb_ld8(sq, xq, &qa);
    for (int k = 0; k < n_; k += 8) {
        cmb_s8x c, qb; cmb_ld8(sc + k, xc + 2 * k, &c); cmb_ld8(sq + k + 8, xq + 2 * k + 16, &qb);
#define CMB_X1(a_, b_) __builtin_shufflevector(a_, b_, 1, 2, 3, 4, 5, 6, 7, 8)
        const cmb_s8 q1v = CMB_X1(qa.vv, qb.vv), q1r = CMB_X1(qa.dr, qb.dr), q1i = CMB_X1(qa.di, qb.di), q1m = CMB_X1(qa.m, qb.m);
        const cmb_s8 qu = fn ? CMB_X1(qa.cu, qb.cu) : qa.cu, qw = fn ? CMB_X1(qa.cv, qb.cv) : qa.cv;   // (the chroma before: the nearer sample)
#undef CMB_X1
        const cmb_s8 okm = c.m & qa.m & q1m & (cmb_s8)((l8 + (int16_t)k) < vn);
        cmb_s8 pr = qa.dr + cmb_qrdmulh(q1r - qa.dr, vf), pi = qa.di + cmb_qrdmulh(q1i - qa.di, vf);
        if (rot) { const cmb_s8 t_ = cmb_qrdmulh(pr, vrr) - cmb_qrdmulh(pi, vri); pi = cmb_qrdmulh(pr, vri) + cmb_qrdmulh(pi, vrr); pr = t_; }
        const cmb_s8 dv = cmb_abs16(c.vv - (qa.vv + cmb_qrdmulh(q1v - qa.vv, vf)));
        const cmb_s8 dc = cmb_abs16(c.cu - qu) + cmb_abs16(c.cv - qw);
        const cmb_s8 kv = cmb_rampv(rv.t - dv, &rv), kc = cmb_rampv(rc.t - dc, &rc);
        const cmb_s8 yr = cmb_hsub16(c.dr, pr), yi = cmb_hsub16(c.di, pi);
        const cmb_s8 ym = cmb_abs16(yr) + cmb_abs16(yi), T = vca + cmb_qrdmulh(cmb_abs16(c.cu) + cmb_abs16(c.cv), vcr);
        const cmb_s8 kk = cmb_rampv(ym - T, &rk);                    // (fully in from T + ca)
        const cmb_s8 w = cmb_min16(cmb_qrdmulh(cmb_min16(kv, kc), kk), m13) & okm;   // (Q13)
        nsv -= (cmb_s8)(ym < vnl) & okm; ncv -= okm;
        const cmb_f4 w0 = cmb_cvt(cmb_lo32(w)) * vkw, w1 = cmb_cvt(cmb_hi32(w)) * vkw;
        const cmb_f4 r0 = cmb_cvt(cmb_lo32(yr)) * w0, r1 = cmb_cvt(cmb_hi32(yr)) * w1;
        const cmb_f4 i0_ = cmb_cvt(cmb_lo32(yi)) * w0, i1_ = cmb_cvt(cmb_hi32(yi)) * w1;
        const cmb_f4 z0 = __builtin_shufflevector(r0, i0_, 0, 4, 1, 5), z1 = __builtin_shufflevector(r0, i0_, 2, 6, 3, 7);
        const cmb_f4 z2 = __builtin_shufflevector(r1, i1_, 0, 4, 1, 5), z3 = __builtin_shufflevector(r1, i1_, 2, 6, 3, 7);
        memcpy(YC + 2 * k, &z0, 16); memcpy(YC + 2 * k + 4, &z1, 16); memcpy(YC + 2 * k + 8, &z2, 16); memcpy(YC + 2 * k + 12, &z3, 16);
        qa = qb;
    }
    for (int k = 2 * n_; k < 2 * n_ + 40; k++) YC[k] = 0;
    { int a_ = 0, b_ = 0; for (int l = 0; l < 8; l++) { a_ += nsv[l]; b_ += ncv[l]; } *nsum = (float)a_; *ncnt = b_; }
#ifdef CMB_PROF
    DPROF(26, "trk cmb pass 1");
#endif
    // 2. (the subcarrier: blocks of 16 pixels, each block's phasor (BR, BI) by a recurrence from the line's start in
    // double, within them turned by e^(j k dph) (cmb_sub16); then per pixel Y between its samples (one 16-byte load:
    // Y and the next, re and im) and the real part, each product as computed (CMB_KEEP / V3_KEEP): NEON and plain alike.
    // (Before: the phasor a block from the 32 KB table, a cache miss each, and the samples by 4-register table look-ups.)
    float er[16], ei[16]; er[0] = 1; ei[0] = 0;
    { const float c1 = cmb_cos[dph >> 20], s1 = cmb_sin[dph >> 20];
      for (int k = 1; k < 16; k++) { er[k] = er[k - 1] * c1 - ei[k - 1] * s1; ei[k] = er[k - 1] * s1 + ei[k - 1] * c1; } }
    enum { NBk = (NX + 15) / 16 }; float BR[NBk], BI[NBk];
    {   const double t0 = 2 * M_PI * (double)ph / 4294967296.0, t1 = 2 * M_PI * (double)(uint32_t)(16u * dph) / 4294967296.0;
        double br = cos(t0), bi = sin(t0); const double cr = cos(t1), ci = sin(t1);
        for (int q = 0; q < NBk; q++) { BR[q] = (float)br; BI[q] = (float)bi; const double t_ = br * cr - bi * ci; bi = br * ci + bi * cr; br = t_; }
    }
    float PR[16] __attribute__((aligned(16))), PI[16] __attribute__((aligned(16)));
    int x = 0;
#ifdef TRK_NEON
    if ((int)(((uint64_t)pos + (uint64_t)step * (NX - 1)) >> 16) + 2 <= NG) {
        const uint32x4_t m16 = vdupq_n_u32(0xffff), jv = vmulq_u32((uint32x4_t){0, 1, 2, 3}, vdupq_n_u32(step));
        const float32x4_t vku = vdupq_n_f32(ku), vk8 = vdupq_n_f32(k8);
        for (; x < NX; x += 16) {
            cmb_sub16(BR[x >> 4], BI[x >> 4], er, ei, PR, PI);
            for (int k = 0; k < 16; k += 4, pos += 4 * step) {
                const uint32_t p1 = pos + step, p2 = p1 + step, p3 = p2 + step;
                const float32x4_t q0 = vld1q_f32(YC + 2 * (pos >> 16)), q1 = vld1q_f32(YC + 2 * (p1 >> 16));
                const float32x4_t q2 = vld1q_f32(YC + 2 * (p2 >> 16)), q3 = vld1q_f32(YC + 2 * (p3 >> 16));
                const float64x2_t t0 = vreinterpretq_f64_f32(vtrn1q_f32(q0, q1)), t1 = vreinterpretq_f64_f32(vtrn2q_f32(q0, q1));
                const float64x2_t t2 = vreinterpretq_f64_f32(vtrn1q_f32(q2, q3)), t3 = vreinterpretq_f64_f32(vtrn2q_f32(q2, q3));
                const float32x4_t r0 = vreinterpretq_f32_f64(vtrn1q_f64(t0, t2)), r1 = vreinterpretq_f32_f64(vtrn2q_f64(t0, t2));
                const float32x4_t s0 = vreinterpretq_f32_f64(vtrn1q_f64(t1, t3)), s1 = vreinterpretq_f32_f64(vtrn2q_f64(t1, t3));
                float32x4_t fr = vmulq_f32(vcvtq_f32_u32(vandq_u32(vaddq_u32(vdupq_n_u32(pos), jv), m16)), vku); V3_KEEP(fr);
                float32x4_t dr = vsubq_f32(r1, r0), di = vsubq_f32(s1, s0); V3_KEEP(dr); V3_KEEP(di);
                const float32x4_t yr = vfmaq_f32(r0, dr, fr), yi = vfmaq_f32(s0, di, fr);
                float32x4_t a_ = vmulq_f32(yr, vld1q_f32(PR + k)), b_ = vmulq_f32(yi, vld1q_f32(PI + k)); V3_KEEP(a_); V3_KEEP(b_);
                vst1q_f32(hk + x + k, vmulq_f32(vsubq_f32(a_, b_), vk8));
            }
        }
    }
#endif
    for (int x0 = x; x < NX; x++, pos += step) {
        if (x == x0 || (x & 15) == 0) cmb_sub16(BR[x >> 4], BI[x >> 4], er, ei, PR, PI);
        const uint32_t ip = pos >> 16; float fr = (float)(pos & 0xffff) * ku; CMB_KEEP(fr);
        const int ii = ip < (uint32_t)NG ? (int)ip : NG - 1;
        const float *const y_ = YC + 2 * ii;
        float dr = y_[2] - y_[0], di = y_[3] - y_[1]; CMB_KEEP(dr); CMB_KEEP(di);
        const float yr = y_[0] + dr * fr, yi = y_[1] + di * fr;
        float a_ = yr * PR[x & 15], b_ = yi * PI[x & 15]; CMB_KEEP(a_); CMB_KEEP(b_);
        hk[x] = (a_ - b_) * k8;
    }
}
static void emit_line_body(ardsp_t *d, int64_t a, int64_t b, int synced);
// DMA wide on the timeline (w4live; ARDSP_HOLEMOT = T, default 6; 0: as the other paths). The radio's block change,
// once a frame (96 - 112 cycles: 5 - 6 native samples not read), left ~11 pixels on a line without data and ~4 either
// side filled in (ok bit 1: their luma reaches into the stretch the worker bridges). They kept the field before's (the
// filled-in ones where they differed from it by more than holekeep): right on a still picture, but on a moving one a
// dash of the field before's content ~17 pixels wide and one row high, once a frame - in the owner's pan (pan1,
// 2026-12-05: "when something is moving on the screen the moving pixels have little horizontal lines") the dashes sat
// on the radio's frame lattice. Now the worker gives those without data a picture of the bridged stretch
// (ARDSP_VT_PIC: ok 0 for every other reader, the timing included), and per run of filled-in pixels on the line (hk
// set) the mean change (new less old, after the noise filter) of the up to four pixels on either side decides: one
// side's T or more, the picture moves there and the run takes the new values; otherwise it keeps the field before's
// (a still picture: as before, where the field before's was measured best, RESUME 10's "fill-run").
// The field it keeps is first the one two before, of the same parity (old2: ardsp_t.field2; NULL where that one is not
// there: a start, a lost field, ARDSP_HOLE2=0): its rows are this field's own picture rows, where the field before's are
// the rows between them - on a still picture with a horizontal edge or fine vertical detail the kept run was a dash of
// the neighbouring row, 40 % of the specks on a still picture at 30 dB C/N (sessions/2026-12-06/specks). Where the
// picture changed since the field two before (slow motion: half that change since the field before), the field
// before's as before, and only where both changed the new values. Pixels without any data (hk 2: a block change longer
// than the worker bridges, a few a field) the same way; they hold the field before's already.
static inline int hole_still(const uint8_t *restrict px, const uint8_t *restrict old, int x, int x1, const int T) {
    int sl = 0, nl = 0, sr = 0, nr = 0;
    for (int t = x - 1; t >= 0 && t >= x - 4; t--) { sl += abs(px[t] - old[t]); nl++; }
    for (int t = x1; t < ARDSP_COLS && t < x1 + 4; t++) { sr += abs(px[t] - old[t]); nr++; }
    return !((nl && sl >= T * nl) || (nr && sr >= T * nr));
}
static void hole_motion(uint8_t *restrict px, const uint8_t *restrict old2, const uint8_t *restrict old, const uint8_t *restrict hk, const int T) {
    for (int x = 0; x < ARDSP_COLS; ) {
        if (!(x & 7) && x + 8 <= ARDSP_COLS) { uint64_t w; memcpy(&w, hk + x, 8); if (!w) { x += 8; continue; } }
        const uint8_t v = hk[x];
        if (!v) { x++; continue; }
        int x1 = x; while (x1 < ARDSP_COLS && hk[x1] == v) x1++;
        if (old2 && hole_still(px, old2, x, x1, T)) memcpy(px + x, old2 + x, (size_t)(x1 - x));       // (still)
        else if (hole_still(px, old, x, x1, T)) memcpy(px + x, old + x, (size_t)(x1 - x));
        x = x1;
    }
}
static void emit_line(ardsp_t *d, int64_t a, int64_t b, int synced) {
    if (d->prof) { int64_t t0 = prof_ns(); emit_line_body(d, a, b, synced); d->p_emit += prof_ns() - t0; } else emit_line_body(d, a, b, synced);
}
static void emit_line_body(ardsp_t *d, int64_t a, int64_t b, int synced) {
    d->s_lines++;
    {   // new picture settings (ardsp_set_picture), or the standard changed (the black level and white follow it)
        const int gen = __atomic_load_n(&d->pic_gen_req, __ATOMIC_ACQUIRE);
        if (gen != d->pic_gen || d->pic_pal != d->pal) { d->pic = d->pic_req; d->pic_gen = gen; d->pic_pal = d->pal; pic_apply(d); }
    }
    double L = (double)(b - a), us = 1e-6 * d->fs;
    // (the line's count and mean from the vertical test's 1 us blocks, one pass over the line instead of two; the same
    // integers, so the same values; ARDSP_ONEPASS=0: two passes as before)
    static int onepass = -1; if (onepass < 0) onepass = getenv("ARDSP_ONEPASS") ? atoi(getenv("ARDSP_ONEPASS")) : 1;
    enum { NBK = 96 }; double bk_m[NBK]; int bk_c[NBK], nbk = 0, op = 0; const int blk0 = (int)us;
    int cnt; double lmean;
    if (onepass && blk0 > 0 && b > a + blk0 && (b - a) / blk0 < NBK) {
        int32_t st = 0; int ct = 0; op = 1;
        { const double m0 = wmean(d, a, a + blk0, &ct); st = (int32_t)llrint(m0 * ARDSP_KV * ct); }
        int64_t k = a + blk0;
        for (; k + blk0 <= b; k += blk0) { int c; const double m = wmean(d, k, k + blk0, &c); bk_m[nbk] = m; bk_c[nbk++] = c; st += (int32_t)llrint(m * ARDSP_KV * c); ct += c; }
        if (k < b) { int c; const double m = wmean(d, k, b, &c); st += (int32_t)llrint(m * ARDSP_KV * c); ct += c; }
        cnt = ct; lmean = ct ? (double)st / ((double)ARDSP_KV * ct) : 0;
    } else lmean = wmean(d, a, b, &cnt);
    // A sync edge in the middle of the line: only the vertical interval has those (equalising and broad pulses come
    // every half line). Same test as the horizontal loop's: front porch level before, sync tip level after.
    int midp = 0, midv = 0;
    if (d->lev_init && d->g > 0.3) {
        const double G = d->g;
        const int64_t q = (int64_t)floor(d->ls_exact + 0.5 * (d->le_exact - d->ls_exact) + 0.5);
        int nb, nt;
        const double Bm = wmean(d, q - 9, q - 5, &nb), Tm = wmean(d, q + 10, q + 18, &nt);
        midv = nb == 4 && nt == 8;
        midp = midv && Tm - Bm > 0.7 * G && Tm - Bm < 1.3 * G && fabs(Tm - sc_line(d)) < 0.4 * G;
    }
    d->hd_mid = midp + 2 * midv;
    double S = d->lev_init ? sc_line(d) : d->S, g = d->lev_init ? d->g : (double)(d->S - d->B);
    // Vertical interval. On this radio the receiver re-arms on the vertical sync pulses and its sample tap freezes
    // for ~2.6 lines right on top of them (and once more ~14 lines later), so broad pulses are rarely visible.
    // What is always there: a run of lines that are frozen/invalid, at blank level, or at sync level, containing
    // at least 6 blank-level lines. The run's first line is field line 1.
    int vline = 0, blankish = 0, invalid = cnt < L * 0.6;
    if (!invalid && g > 0.3) {
        double thr = S - 0.25 * g, bl = S - g;
        int above = 0, nearb = 0, tot = 0, blk = (int)us, bi_ = 0;
        for (int64_t k = a + blk; k + blk <= b; k += blk, bi_++) {
            int c; double m = op ? (c = bk_c[bi_], bk_m[bi_]) : wmean(d, k, k + blk, &c);
            if (c > blk / 2) { tot++; if (m > thr) above++; else if (m > bl - 0.3 * g && m < bl + 0.3 * g) nearb++; }
        }
        vline = tot > 20 && above > 0.7 * tot;
        blankish = tot > 20 && above < 0.3 * tot && nearb + above > 0.9 * tot;
        d->last_vfrac = tot ? (float)above / tot : 0;
    }
    // Vertical anchor from the picture itself: the vertical interval is the run of non-picture lines (blank level,
    // sync level, or no data: the receiver's tap freezes sit on both of its ends) between two fields' pictures.
    // It counts when it is about the right length and holds at least six blank-level lines; the third picture
    // line after it is then field line FIRST+2. Up to two stray "picture" lines inside the run are absorbed.
    // A dark scene gives runs of the wrong length: no anchor, the flywheel coasts.
    int fire = 0, tgt = 0;
    if (vline) d->s_broad++;
    {
        int postfz = d->inv_age < 2;                               // garbage right after a freeze
        d->inv_age = invalid ? 0 : d->inv_age + 1;
        int nonpic = invalid || postfz || blankish || vline || d->last_vfrac > 0.3f;
        if (nonpic) {
            if (!d->vrun) { d->vrun = 1; d->vrun_blank = 0; d->vrun_len = 0; }
            d->vrun_len += 1 + d->vrun_p; d->vrun_p = 0;
            d->vrun_blank += blankish;
        } else if (d->vrun) {
            if (++d->vrun_p == 3) {
                int nom = d->pal ? 25 : 20, len = d->vrun_len;
                if (d->vrun_blank >= 6 && len >= nom - 4 && len <= nom + 7) { fire = 1; tgt = (d->pal ? 24 : 22) + 2; }
                d->vrun = 0; d->vrun_p = 0;
            }
        }
        if (d->vrun && d->vrun_len > 60) { d->vrun_len = 1000; }   // far too long (dark scene): never fires
    }
    // field flywheel at the exact field length; a detected vertical interval nudges or re-syncs it
    int lexp = (d->pal ? 312 : 262) + d->lexp_toggle;
    if (d->fields > 0 && d->field_line >= lexp) { finish_field(d); d->lexp_toggle ^= 1; }
    // Exact vertical anchor: the first line with a sync pulse in its middle, after a long stretch without, is the
    // first line of the equalising pulses = field line 0, in both fields. The distance between two of them is the
    // true length of the field between (262 or 263; 312 or 313), so the next field has the other length: this
    // also settles which field is the longer one. A first pulse can be missed (the tap freezes sit nearby), which
    // gives a reading one line late. So a detection only counts when the line before it was seen clearly without a
    // pulse, when it is exactly one frame (525 / 625 lines) after the one two fields earlier, and one field after
    // the previous one; and once locked, two disagreeing readings in a row are needed before anything is changed.
    // The same from the other end: the line after the last of those lines (seen clearly, no pulse in its middle,
    // after at least two with one) is field line 9 (NTSC; PAL: 8 in the long field, 7 in the short one). The
    // receiver's tap freeze often sits on the first pulses (where it starts moves with the signal), then only this end
    // is visible. Each kind keeps its own history; either can set the field line.
    // (PAL's three sequences are five pulses each, 7.5 lines in all, NTSC's six, 9 lines: in PAL the end falls on the
    // other half of the line than the start, so the line after it is a line earlier in the field that starts on a
    // line's start, the short one, and the distance between two ends ending the long field is the long field's own,
    // 313. Read as in NTSC, every PAL end reading disagreed with the start readings; alone - with the first pulses
    // under a tap freeze - two of them re-anchored the fields with long and short swapped and the short one a row off.)
    {
        const int base = d->pal ? 312 : 262, clear = midv && !midp && !invalid;
        // (Not while the horizontal loop runs on the template or is still settling on the edge: its line start is a few
        // samples off then, the narrow equalising pulses fall out of the test window while the broad ones stay in, and
        // the two anchors read three lines apart - the picture jumped up and down by three lines after every upset.)
        const int hsteady = d->pll_fast == 0 && d->pll_age > 300 && !d->fade;   // (and not on a fade's noise)
        const int ev_first = hsteady && midp && d->mp_quiet >= 100 && d->mp_prevclear;
        const int ev_end = hsteady && clear && d->mp_run >= 2 && d->mp_prevp;          // (straight after a pulse line, nothing missing between)
        // Provisional anchor (ARDSP_VPROV, default on): right after a lock, before the loop is steady and before three
        // readings agree (another 40 ms + 2 - 3 fields), the first start of the equalising pulses seen sets the field
        // line, so that the first field goes out at the end of the field the lock came in, not 80 ms later. It may be
        // up to 3 lines off (the loop still on the template); the exact anchor puts it right at its first reading (no
        // vertical lock until then). Only a clear start of the pulses after 100 lines without, never while coasting.
        {
            static int vprov = -1; if (vprov < 0) vprov = getenv("ARDSP_VPROV") ? atoi(getenv("ARDSP_VPROV")) : 1;
            if (vprov && !d->vlock && !d->vprov && !d->fade && !hsteady && midp && d->mp_quiet >= 100 && d->mp_prevclear) {
                if (d->dbg) fprintf(stderr, "dbg: provisional vertical anchor at field %llu: line %d -> 0" NL, (unsigned long long)d->fields, d->field_line);
                if (d->field_line > 200) finish_field(d);
                if (d->fields == 0) d->fields = 1;
                d->field_line = 0; d->vprov = 1; d->voff = 0; d->vbig = 0;
            }
        }
        d->mp_run = midp ? d->mp_run + 1 : 0;
        d->mp_quiet = midp ? 0 : d->mp_quiet < 100000 ? d->mp_quiet + 1 : d->mp_quiet;
        d->mp_prevclear = clear; d->mp_prevp = midp;
        if (d->mp_age < 1000000) d->mp_age++;
        for (int kind = 0; kind < 2; kind++) {
            if (!(kind ? ev_end : ev_first)) continue;
            const int64_t gap = (int64_t)d->s_lines - d->mp_hist[kind][0], gap2 = (int64_t)d->s_lines - d->mp_hist[kind][1];
            d->mp_hist[kind][1] = d->mp_hist[kind][0]; d->mp_hist[kind][0] = (int64_t)d->s_lines;
            if (d->vdbg) fprintf(stderr, "vmid %llu %s gap %lld at field line %d toggle %d" NL, (unsigned long long)d->fields, kind ? "end" : "start", (long long)gap, d->field_line, d->lexp_toggle);
            if ((gap == base || gap == base + 1) && gap2 == 2 * base + 1) {
                const int want = kind && d->pal ? (int)(gap - base) : (int)(base + 1 - gap);   // 1 = the field this line is in is the long one
                const int exp = kind ? (d->pal ? 7 + want : 9) : 0;
                d->mp_age = 0; d->mp_ever = 1;
                if (d->field_line != exp || d->lexp_toggle != want) d->mp_mis++; else d->mp_mis = 0;
                if (d->mp_mis && (!d->vlock || d->mp_mis >= 2)) {
                    if (d->dbg) fprintf(stderr, "dbg: vertical re-anchored at field %llu (%s of the pulses): line %d -> %d, long field %d -> %d" NL, (unsigned long long)d->fields, kind ? "end" : "start", d->field_line, exp, d->lexp_toggle, want);
                    if (d->field_line > 200) finish_field(d);              // it ended (just) before here
                    if (d->fields == 0) d->fields = 1;
                    d->s_vresync++;
                    d->field_line = exp; d->lexp_toggle = want; d->mp_mis = 0; d->voff = 0; d->vbig = 0;
                }
                d->vlock = 1;
                break;
            }
        }
        // The picture-based anchor is only for signals without such pulses: it is a line or two uncertain, and where
        // both were active they kept moving the picture by a line against each other. Silent for 30 s after the last
        // good pulse reading.
        if (d->mp_age < 480000 || d->fade) fire = 0;
    }
    if (fire) {
        int off = d->field_line - tgt;                             // this line should be field line `tgt`
        if (d->vdbg) fprintf(stderr, "vfire %llu off %d tgt %d\n", (unsigned long long)d->fields, off, tgt);
        if (d->fields == 0) {                                      // first anchor: take it
            d->s_vresync++; finish_field(d); d->field_line = tgt; d->voff = 0; d->vbig = 0;
        } else if (off >= -6 && off <= 6) {
            // The anchor jitters by a line or two (a tap freeze usually hides the picture's first lines):
            // follow its running mean, never a single reading.
            d->vbig = 0;
            if (!d->vlock) { d->field_line = tgt; d->voff = 0; d->voff2[0] = d->voff2[1] = 0; d->vcnt = 0; d->vswap_wait = 30; if (++d->vgood >= 2) d->vlock = 1; }
            else {
                // slowly, and with hysteresis: a mean reading between two lines (fields are half a line apart, and
                // the anchor only counts whole lines) must not make the picture hop up and down
                d->voff += 0.04f * ((float)off - d->voff);
                if (d->voff > 0.85f || d->voff < -0.85f) {
                    int sft = (int)lrintf(d->voff); d->field_line -= sft; d->voff -= (float)sft; d->s_vshift++;
                    d->voff2[0] -= (float)sft; d->voff2[1] -= (float)sft;
                }
            }
        } else if (d->vbig > 0 && abs(off - d->vbig_off) <= 2) {   // far off, and consistently so: re-sync
            if (++d->vbig >= 3) {
                d->s_vresync++;
                if (d->dbg) fprintf(stderr, "dbg: vresync field %llu at line %d (target %d)\n", (unsigned long long)d->fields, d->field_line, tgt);
                if (d->field_line > 200) finish_field(d);
                d->field_line = tgt; d->vlock = 0; d->vgood = 0; d->voff = 0; d->vbig = 0;
            }
        } else { d->vbig = 1; d->vbig_off = off; }
    }
    if (d->lf) fprintf(d->lf, "%llu %d %.3f %.3f %d %d %.3f %.3f %.2f %.3f\n", (unsigned long long)d->s_lines, d->last_found,
                       d->last_corr, d->last_vfrac, vline, d->field_line, d->Sc, d->g, cnt / L, lmean);
    if (d->hlog) { fprintf(d->hlog, "%llu %d %.4f %.4f %.4f %.5f %d %d %d %d %.2f %.2f %.2f %d %d %d" NL, (unsigned long long)d->s_lines, synced, d->ls_exact, synced ? d->last_err : 0.0, d->tedge, d->line_len, d->field_line, d->pll_fast, d->pll_age, d->hd_scan, d->hd_c0, d->hd_h0, d->hd_terr - d->toff, d->hl_flags, d->hd_mid, invalid); d->hl_flags = 0; }
    // Field lines are counted from the first line with an equalising pulse in its middle. Counted that way the
    // second field (the long one: 263 / 313 lines) has its picture one line further down than the first, because
    // its equalising pulses start in the middle of a line. Its lines are stored one row up, so that a row holds
    // the same picture line in both fields (half a line apart at most, with true interlace).
    int row = d->field_line++ - d->lexp_toggle;
    if (row < 0 || row >= ARDSP_MAX_FIELD_LINES) return;
    if (L < 0.85 * d->line_len || L > 1.15 * d->line_len) {
        if (d->dbg) fprintf(stderr, "dbg: line %llu (field line %d) has length %.1f samples (found %d, fast %d, age %d, err %.1f)" NL, (unsigned long long)d->s_lines, d->field_line, L, synced, d->pll_fast, d->pll_age, d->last_err);
        d->rowstale[row] = (uint8_t)(d->rowstale[row] > 36 ? 40 : d->rowstale[row] + 4);
        return;           // row keeps the previous field's line
    }
    if (d->fade && d->hold_ms > 0 && (double)(d->n - d->fade_n0) < d->hold_ms * 1e-3 * d->fs) return;   // (a fade with the fade hold: the last picture stays)
    if (!synced && cnt < L * 0.8) { d->rowstale[row] = (uint8_t)(d->rowstale[row] > 36 ? 40 : d->rowstale[row] + 4); return; }   // (a line without data: see finish_field)
    // luma from the video window: black = this line's back porch, white = 2.5 x sync height below it
    // The line runs from the tracker's exact (fractional) start to its exact end; a and b are those rounded down.
    // Placing the picture from the whole-sample start would move every line by up to a sample (1.7 pixels).
    double frac = d->ls_exact - (double)a, Lx = d->le_exact - d->ls_exact;
    if (!(frac >= 0 && frac < 1.0 && fabs(Lx - L) < 2.0)) { frac = 0.5; Lx = L; }
    double scale = Lx / d->line_len;
    double a0 = (d->hofs > 0 ? d->hofs : d->pal ? 10.1 : 9.0) * us * scale + frac - 0.5;   // matched to a reference receiver
    if (d->w4live && d->bkq_on && d->colour && !d->legacy && !d->pal) {   // (DMA wide: this line's miscount, from its burst)
        if (dmaw_mt) a0 -= burst_kq(d, a, us, synced) * (dmaw_tnd / 400.0) * us;   // (the matched rate's native samples)
        else a0 -= burst_kq(d, a, us, synced) * (125.0 / 7.0 / 400.0) * us;     // (k native samples, in samples of the grid)
    }
    if (d->tedge_ok && d->useedge) a0 += d->tedge - d->edge_nom;
    if (d->edge_cur_ok) {                                         // statistics only: where the sync's 50% point sits
        double er = d->edge_cur - d->ls_exact;
        if (er > -8 && er < 4) { d->edge_sum += er; d->edge_n++; d->edge_sq += er * er; }
    }
    double w = (d->pal ? 52.0 : 52.6) * us * scale;
    if (d->fullline) { a0 = -6.0 * us; w = L; }
    int c3; double bl;
    if (rlev_on(d) && d->bv_init) bl = rlev_mean(d, a + (int64_t)(d->Ls + 1.0 * us), a + (int64_t)(d->Ls + 3.4 * us), d->Bv, d->rlev_x * g, 1, &c3);
    else bl = vmean(d, a + (int64_t)(d->Ls + 1.0 * us), a + (int64_t)(d->Ls + 3.4 * us), &c3);
    if (c3 >= 8) { d->Bv = d->bv_init ? d->Bv + 0.3f * ((float)bl - d->Bv) : (float)bl; d->bv_init = 1; }
    // black: the back porch (blanking, clamped per line) plus the black level; white: 100 IRE / 700 mV above blanking,
    // from the sync height (pic_apply). (LEGACY: 2.8 IRE above blanking, white at 102.8 IRE, both standards.)
    float black, inv_span;
    if (d->legacy) {
        black = d->Bv - (float)(d->black_ire / 40.0 * g);
        inv_span = (float)(1023.0 * d->gain / (2.5 * (g > 0.5 ? g : 0.5)));
    } else {
        inv_span = (float)(1023.0 * d->gain / (d->span_g * (g > 0.5 ? g : 0.5)));
        // (half an output level higher: the pixel loop truncates, so STANDARD's levels come out rounded; LEGACY
        // truncates as 0.1.0 did, half a level dark)
        black = d->Bv - (float)(d->black_g * g) + 0.5f * 1023.0f / (255.0f * inv_span);
    }
    uint8_t *px = d->field[row];
    int bad = 0;
    uint8_t oldl[ARDSP_COLS];                                     // the field before, for the speck filter below (and hole_motion)
    const int sprk_ = d->sprk && d->ripple > d->rip_on;
    const int hm = d->w4live && d->holemot > 0 && d->holekeep > 0;   // (DMA wide: filled-in pixels by motion, hole_motion)
    uint8_t hko[ARDSP_COLS] __attribute__((aligned(16)));
    if (d->despeck || sprk_ || hm) memcpy(oldl, px, ARDSP_COLS);
    {
        const double fl0 = floor(a0);
        const int64_t base = a + (int64_t)fl0;                              // ring index of the first source sample
        uint32_t pos = (uint32_t)((a0 - fl0) * 65536.0);                    // 16.16 position from there
        const uint32_t step = (uint32_t)(w / ARDSP_COLS * 65536.0);
        const float k8 = inv_span * (255.0f / 1023.0f), b8 = black * k8, kf = k8 * (1.0f / 65536.0f);
        const int span = (int)(((uint64_t)step * ARDSP_COLS) >> 16) + 3;
        const int strong_ = (d->nrauto || d->weak_assist) && d->lowsnr_now;   // (stronger noise filter while weak: the plan's test, v3_rx_weak())
        const uint8_t *const knee = d->knee; const int16_t *const tnr = strong_ ? d->tnr_s : d->tnr; const int tnr_on = d->tnr_on;
        const int8_t *const tnr8_ = strong_ ? d->tnr8_s : d->tnr8; (void)tnr8_;
        const int holekeep = hm ? 0 : d->holekeep;                   // (hole_motion: every filled-in value first, then by motion)
        if (hm) memset(hko, 0, ARDSP_COLS);
        if (d->pixdbg[0] > 0 && (int)(d->fields + 1) == d->pixdbg[0] && row == d->pixdbg[1]) {   // ARDSP_PIXDBG=field,row,col
            const int64_t s = base + (int64_t)(((uint64_t)d->pixdbg[2] * step + pos) >> 16);
            fprintf(stderr, "pixdbg: field %d row %d col %d: sample %lld; black %.2f white %.2f; vv around:", d->pixdbg[0], row, d->pixdbg[2], (long long)s, black, black - 255.0f / k8);
            for (int k = -8; k <= 8; k++) { const ardsp_smp_t *p = &d->rb[R(s + k)]; if (p->ok) fprintf(stderr, " %+.2f", ardsp_vv(p)); else fprintf(stderr, " ----"); }
            fprintf(stderr, NL);
        }
        const int r0 = R(base);
        struct ardsp_cmb *const cm = d->w4live ? __atomic_load_n(&d->cmb, __ATOMIC_ACQUIRE) : NULL;
        float hkc[ARDSP_COLS] __attribute__((aligned(16))); const float *hk_ = NULL;   // (detail mode 5: the comb's part of each pixel's level index)
#ifdef CMB_PROF
        DPROF0();
#endif
        if (cm && dmaw_lmode() == 5 && r0 + span < RING && !d->coldbg && holekeep >= 0) {
            // (detail mode 5: the line comb, cmb_line; the comb line: one line back (PAL two), its first pixel's ring
            // index in cm's slots; not across the ring's end (the reference turns there) nor a line whose burst moved
            // it (burst_kq: its subcarrier phase jumped))
            const uint64_t ln = d->s_lines, lp = ln - (d->pal ? 2 : 1); const int sl = (int)(ln % CMB_SL), sp_ = (int)(lp % CMB_SL);
            const int kqj = d->bkq_line == d->s_lines && d->bkq != d->bkq_prev;
            const double st = (double)r0 + pos / 65536.0, dlt = st - cm->st[sp_];
            const int hasp = cm->id[sp_] == lp && cm->r0[sp_] < r0 && !kqj && dlt > 16 && (double)r0 - dlt - 2 >= 0;
            {   // this line's burst in D (the ring's reference: as the picture's D), over burst_lock's window
                double sr = 0, si = 0; int bc = 0;
                for (int64_t k = a + (int64_t)(d->bw0 * us), ke = a + (int64_t)(d->bw1 * us); k < ke; k++) {
                    const int16_t *q = cm->x + 2 * R(k); if (q[0] != -32768) { sr += q[0]; si += q[1]; bc++; }
                }
                cm->Br[sl] = bc >= 6 ? (float)(sr / bc / ARDSP_KC) : 0; cm->Bi[sl] = bc >= 6 ? (float)(si / bc / ARDSP_KC) : 0;
            }
            float rr = 1, ri = 0;
            if (hasp && d->cmb_bur) {   // (ARDSP_DMAW_CMBB: the line before turned by the bursts' turn between the two)
                const float ar = cm->Br[sl] * cm->Br[sp_] + cm->Bi[sl] * cm->Bi[sp_], ai = cm->Bi[sl] * cm->Br[sp_] - cm->Br[sl] * cm->Bi[sp_];
                const float m2 = ar * ar + ai * ai, bn = cm->Br[sl] * cm->Br[sl] + cm->Bi[sl] * cm->Bi[sl];
                if (m2 > 0 && bn > 0.25f * d->bur_amp * d->bur_amp) { const float im = 1.0f / sqrtf(m2); rr = ar * im; ri = ai * im; }
            }
            if (!cmb_cos[1]) for (int i = 0; i < 4096; i++) { cmb_cos[i] = (float)cos(2 * M_PI * (i + 0.5) / 4096); cmb_sin[i] = (float)sin(2 * M_PI * (i + 0.5) / 4096); }
            float nsum_ = 0; int ncnt_ = 0;
            const double kap = cm->kap, ph0 = kap * ((double)r0 + pos / 65536.0), dph = kap * step / 65536.0;
            const uint32_t ph = (uint32_t)(int64_t)llrint((ph0 - floor(ph0)) * 4294967296.0), dq = (uint32_t)(int64_t)llrint((dph - floor(dph)) * 4294967296.0);
            if (hasp) {
#ifdef CMB_PROF
                DPROF(25, "trk comb setup");
#endif
                cmb_line(d->rb, cm->x, r0, span + 1, dlt, pos, step, ph, dq, k8, cm->cg, (float)(d->g / 40.0), cm->th, rr, ri, cm->core, cm->nlev, &nsum_, &ncnt_, hkc);
#ifdef CMB_PROF
                DPROF(27, "trk cmb pass 2");
#endif
                hk_ = hkc;
            }
            cm->qb += nsum_; cm->qt += ncnt_;
            if (cm->qf != d->fields) {   // (once a field: up while more than a quarter are below, down while less; not under a 20th of the floor)
                if (cm->qt > 2000) {
                    const float fl_ = cm->cg > 0 ? 0.05f * cm->core[0] * (float)(d->g / 40.0) / cm->cg : 0;
                    cm->nlev *= expf(2.0f * (0.25f - (float)(cm->qb / cm->qt))); if (cm->nlev < fl_) cm->nlev = fl_;
                }
                cm->qb = cm->qt = 0; cm->qf = d->fields;
            }
            cm->id[sl] = ln; cm->r0[sl] = r0; cm->st[sl] = st; cm->n_lines++; cm->n_comb += (uint64_t)hasp;
        }
#ifdef CMB_PROF
        DPROF(29, "trk comb rest");
#endif
#ifdef TRK_NEON
        if (r0 + span < RING && !d->coldbg && holekeep >= 0 && step < 61000)   // (the usual case: no wrap inside the line)
            { bad = trk_luma(d->rb + r0, pos, step, k8, b8, kf, knee, tnr8_, tnr_on, holekeep, px, hm ? hko : NULL, hk_);
#ifdef CMB_PROF
        DPROF(28, "trk luma");
#endif
            }
        else
#endif
        if (r0 + span < RING) {                                             // the usual case: no wrap inside the line
            const ardsp_smp_t *sp_ = d->rb + r0;
            for (int x = 0; x < ARDSP_COLS; x++, pos += step) {
                uint32_t ip = pos >> 16; const unsigned o0 = smp_okp(&sp_[ip], hm), o1 = smp_okp(&sp_[ip + 1], hm);
                if (!(o0 & o1) || ((o0 | o1) & 4)) { bad++; if (d->coldbg) d->colbad[x / 10]++; if (hm) hko[x] = 2; continue; }    // pixel keeps the previous field's value (also: bit 2, ARDSP_POSTPAUSE; hole_motion: 2)
                float v0 = ardsp_vv(&sp_[ip]), v1 = ardsp_vv(&sp_[ip + 1]);
                float yf = b8 - v0 * k8 - (v1 - v0) * kf * (float)(pos & 0xffff);
                if (hk_) { CMB_KEEP(yf); yf -= hk_[x]; }                    // (detail mode 5: the comb's part, after the level as computed without it)
                int yi = (int)yf;
                const int nv = knee[yi < 0 ? 0 : yi > 383 ? 383 : yi];
                // (a value filled in across a capture pause counts only where it agrees with the field before:
                // a thin stroke inside the pause would otherwise be wiped out)
                if (((o0 | o1) & 2) && holekeep && (nv - px[x] > holekeep || px[x] - nv > holekeep)) continue;
                if (hm && ((o0 | o1) & 2)) hko[x] = 0xff;
                if (tnr_on) px[x] = (uint8_t)(px[x] + tnr[nv - px[x] + 256]); else px[x] = (uint8_t)nv;   // (past +-127 tnr[] is the whole difference)
            }
        } else {
            for (int x = 0; x < ARDSP_COLS; x++, pos += step) {
                uint32_t ip = pos >> 16; int q0 = R(base + ip), q1 = R(base + ip + 1); const unsigned o0 = smp_okp(&d->rb[q0], hm), o1 = smp_okp(&d->rb[q1], hm);
                if (!(o0 & o1) || ((o0 | o1) & 4)) { bad++; if (hm) hko[x] = 2; continue; }
                float v0 = ardsp_vv(&d->rb[q0]), v1 = ardsp_vv(&d->rb[q1]);
                int yi = (int)(b8 - v0 * k8 - (v1 - v0) * kf * (float)(pos & 0xffff));
                const int nv = knee[yi < 0 ? 0 : yi > 383 ? 383 : yi];
                if (((o0 | o1) & 2) && holekeep && (nv - px[x] > holekeep || px[x] - nv > holekeep)) continue;
                if (hm && ((o0 | o1) & 2)) hko[x] = 0xff;
                if (tnr_on) px[x] = (uint8_t)(px[x] + tnr[nv - px[x] + 256]); else px[x] = (uint8_t)nv;   // (past +-127 tnr[] is the whole difference)
            }
        }
    }
    if (hm) {
        // (the field two before's row (the same parity), kept here as each row is made: the field before's row is in oldl)
        const int h2 = d->hole2 && row >= 0 && row < ARDSP_MAX_FIELD_LINES && d->field2_no[row] + 2 == (uint64_t)d->fields + 1;
        hole_motion(px, h2 ? d->field2[row] : NULL, oldl, hko, d->holemot);
        if (d->hole2 && row >= 0 && row < ARDSP_MAX_FIELD_LINES) { memcpy(d->field2[row], oldl, ARDSP_COLS); d->field2_no[row] = d->fields; }
    }
    {   // (specks study, ARDSP_HOLEDUMP=file: per row its field (as the field callback numbers it), row and the filled-in pixels)
        static FILE *hd_; static int hdo_ = -1;
        if (hdo_ < 0) { hd_ = getenv("ARDSP_HOLEDUMP") ? fopen(getenv("ARDSP_HOLEDUMP"), "wb") : NULL; hdo_ = hd_ != NULL; }
        if (hdo_ && hm && row >= 0 && row < ARDSP_MAX_FIELD_LINES) { const uint32_t h_[2] = {(uint32_t)d->fields + 1, (uint32_t)row}; fwrite(h_, 4, 2, hd_); fwrite(hko, 1, ARDSP_COLS, hd_); }
    }
    // Specks. A wrong step in the demodulator (fine detail: the step's phase is ambiguous and the wrong turn was
    // taken) is one sample = 1 - 3 pixels of a far-off value, on one line, in one field. A pixel is taken for one
    // only when it disagrees with everything around it at once: it lies outside what its neighbours four pixels to
    // the left and right span, outside what the line above shows there, and it was not there in the field before
    // (all with a margin). Then it gets the previous field's value if that fits between the neighbours, their mean
    // otherwise. Real detail survives: an edge lies between its neighbours, a thin vertical line is in the line
    // above too, a thin horizontal one has its neighbours, a still dot was there before. ARDSP_DESPECK=0: off,
    // otherwise the margin (14).
    if ((d->despeck || sprk_) && row > 0) {
        const uint8_t *const up = d->field[row - 1]; const int M = sprk_ ? d->sprk : d->despeck; int nrep = 0;
        uint8_t cur[ARDSP_COLS]; memcpy(cur, px, ARDSP_COLS);
        for (int x = 4; x < ARDSP_COLS - 4; x++) {
            const int p = cur[x], l = cur[x - 4], r = cur[x + 4], o = oldl[x];
            const int lo = l < r ? l : r, hi = l < r ? r : l;
            if (p >= lo - M && p <= hi + M) continue;
            if (p - o <= M && o - p <= M) continue;
            const int u0 = up[x - 1], u1 = up[x], u2 = up[x + 1];
            int ulo = u0 < u1 ? u0 : u1, uhi = u0 > u1 ? u0 : u1; if (u2 < ulo) ulo = u2; if (u2 > uhi) uhi = u2;
            if (p >= ulo - M && p <= uhi + M) continue;
            px[x] = (uint8_t)((o >= lo - M && o <= hi + M) ? o : (l + r + 1) >> 1); nrep++;
        }
        d->s_despeck += (uint64_t)nrep;
    }
    if (d->colour) {
        uint8_t *pc = d->fieldc[row];
        // This line's colour reference: kr + j ki = the burst's phasor / its length squared, the hue turned in; gu, gv:
        // output levels per unit of chroma / burst. use: the line gets colour (even rows; an odd row shares the row
        // above's). STANDARD: burst_lock(). PAL (STANDARD): U from the sum of this line and the one before, V from
        // their difference times the line's V switch (phase errors cancel: they become a small loss of saturation).
        float kr = 0, ki = 0, gu = 0, gv = 0, dk = 0; int use;
        const int pal_dec = !d->legacy && d->pal;
        if (d->legacy) {
            // LEGACY (0.1.0). Colour burst: mean chroma phasor on the back porch. Against the absolute-time reference
            // its phase is the same on every line (NTSC), so it is averaged over many lines; the picture's chroma
            // divided by it gives U and V directly (burst = -U, 20 IRE). (It turns slowly when the camera's subcarrier
            // is off against the receiver's clock, and the mean lags behind: docs/COLOUR.md.)
            double sr = 0, si = 0; int bc = 0;
            for (int64_t k = a + (int64_t)(d->burst_us * us), ke = a + (int64_t)((d->burst_us + 1.8) * us); k < ke; k++) {
                int r = R(k); if (d->rb[r].ok) { sr += ardsp_cu(&d->rb[r]); si += ardsp_cv(&d->rb[r]); bc++; }
            }
            if (d->coldbg == 2 && row >= 30 && row < 250) fprintf(stderr, "bur %llu %d %d %.4f %.4f %.3f" NL, (unsigned long long)d->s_lines, row, bc, bc ? sr / bc : 0.0, bc ? si / bc : 0.0, black);
            if (bc >= 8 && synced) {
                float br = (float)(sr / bc), bi = (float)(si / bc), am = sqrtf(br * br + bi * bi);
                if (am > 0.5f * d->bur_amp || d->bur_amp < 0.02f) {            // a line with a burst (not the vertical interval)
                    d->bur_re += 0.06f * (br - d->bur_re); d->bur_im += 0.06f * (bi - d->bur_im);
                }
                d->bur_amp += 0.06f * (am - d->bur_amp);
            }
            float bn = d->bur_re * d->bur_re + d->bur_im * d->bur_im;
            // (colour killer: a real burst has the same phase on every line, so the averaged phasor is as long as the
            // averaged length; on noise or a black-and-white camera it is a fifth of it. No colour then: grey.)
            const int nch = d->narrow && d->nprof;                          // (the narrow filter's chroma profile)
            if (nch) { if (d->ripple > d->ncol_rip_on) d->ncol_low = 1; else if (d->ripple < d->ncol_rip_off) d->ncol_low = 0; }
            use = !(row & 1) && bn > 1e-4f && d->bur_amp > 0.04f && bn > (nch ? d->ncoh : 0.25f) * d->bur_amp * d->bur_amp && (!nch || (d->ncol && !d->ncol_low));
            if (use) {
                // C / B, rotated by the hue setting; Cb = 128 - 51.4 Re, Cr = 128 - 36.4 Im (burst amplitude = 20 IRE),
                // times 255/219 because the luma is written full range
                kr = (d->bur_re * d->hue_c + d->bur_im * d->hue_s) / bn; ki = (d->bur_im * d->hue_c - d->bur_re * d->hue_s) / bn;
                gu = -51.4f * 1.164f * d->sat; gv = -36.4f * 1.164f * d->sat * (float)d->vsign;
                if (nch) { gu *= d->nsat; gv *= d->nsat; }
            }
        } else {
            use = burst_lock(d, a, us, synced, (a0 + 0.5 * w) / us, w / us, &kr, &ki, &dk) && !(row & 1);
            gu = d->cg_u; gv = d->cg_v * (float)(pal_dec ? d->pal_sw : d->vsign);
            if (d->narrow && d->nprof) {
                if (d->ripple > d->ncol_rip_on) d->ncol_low = 1; else if (d->ripple < d->ncol_rip_off) d->ncol_low = 0;
                if (!d->ncol || d->ncol_low || d->bl_A * d->bl_A < d->ncoh * d->bur_amp * d->bur_amp) use = 0;
                gu *= d->nsat; gv *= d->nsat;
            }   // (the narrow filter's chroma profile)
        }
        if (row & 1) { /* the odd line shares the even line's chroma */ }
        else if (use) {
            const double fl0 = floor(a0); const int64_t base = a + (int64_t)fl0;
            uint32_t pos = (uint32_t)((a0 - fl0) * 65536.0) + (uint32_t)(w / ARDSP_COLS * 65536.0);
            const uint32_t step2 = (uint32_t)(w / ARDSP_COLS * 4 * 65536.0);
            // Noise and cross-colour: average with the line before (against the absolute-time reference the same
            // colour gives the same phasor on both lines, while luma detail leaking into the chroma band flips sign),
            // drop very small chroma (greys), and average with the previous field's value.
            const int Lr = d->bkq_line == d->s_lines && d->bkq != d->bkq_prev ? 0 : (int)(d->line_len + 0.5);   // (0: this line alone)
            const float core2 = d->narrow && d->nprof ? d->ncore * d->ncore : d->core * d->core;
            // Colour against brightness. Measured against a reference receiver (same picture, 8 x 8 blocks, 1500
            // of them): our hue and saturation depend on the brightness under the colour, in a resonance around
            // the level whose frequency lies 3.7 MHz from the LO - hue -44 deg .. +21 deg across it, saturation
            // down to 0.55 in its middle. The table is that measurement (frequency from the LO in MHz, rotation to
            // apply, gain to apply); it is tied to frequency, not to picture level, so it follows the signal.
            // (Device calibration. The cause, as far as it is understood: the receiver has a notch at its LO, and where
            // the carrier sits fsc = 3.58 MHz from it one of the subcarrier's first FM sidebands falls into the notch -
            // the demodulated subcarrier loses up to half its amplitude and turns. The table's resonance sits at 3.66
            // MHz from the LO. STANDARD takes the table relative to its value at the burst's own level (blanking): the
            // burst went through the same path, so only the change from there is the receiver's; what the table has
            // at blanking was the match to the reference receiver. Not for PAL: its subcarrier is 4.43 MHz.)
            {
                const float k8c = inv_span * (255.0f / 1023.0f);
                if (d->clut_on && !pal_dec && (d->legacy || d->clut_std) && (fabsf(black - d->clut_black) > 0.03f || fabsf(k8c - d->clut_k8) > 0.01f * k8c)) {
                    static const float tf[16] = {-1.60f, -2.59f, -2.78f, -2.93f, -3.08f, -3.23f, -3.36f, -3.49f, -3.66f, -3.80f, -3.95f, -4.10f, -4.27f, -4.40f, -4.51f, -5.60f};
                    static const float tr_b[16] = {-15.0f, -27.6f, -34.5f, -37.3f, -39.6f, -42.0f, -43.0f, -27.5f, -6.5f, 15.0f, 23.7f, 14.0f, 3.0f, 0.0f, 0.0f, 0.0f};
                    // the same for the measurement-step receive (sweep mode): its path turns the colour 1 - 18 deg less
                    static const float tr_s[16] = {-15.8f, -25.4f, -28.3f, -32.2f, -35.5f, -41.9f, -46.3f, -35.0f, -16.3f, 3.4f, 9.5f, -1.5f, -14.0f, -17.5f, -18.0f, -18.0f};   // (measured with the I/Q balance correction on; the first sweep-mode table, without it, was 8 - 24 deg off after it)
                    const float *const tr = d->sweep ? tr_s : tr_b;
                    static const float tg[16] = {0.85f, 0.80f, 0.83f, 0.83f, 0.87f, 0.98f, 1.15f, 1.70f, 2.00f, 1.62f, 1.08f, 0.75f, 0.62f, 0.58f, 0.56f, 0.56f};
                    if (d->legacy) {
                        for (int bq = 0; bq < 64; bq++) {
                            const float f = black - (float)d->knee_inv[4 * bq + 2] / k8c;
                            int k = 0; while (k < 14 && f < tf[k + 1]) k++;
                            float w = (tf[k] - f) / (tf[k] - tf[k + 1]); w = w < 0 ? 0 : w > 1 ? 1 : w;
                            const float rot = (tr[k] + (tr[k + 1] - tr[k]) * w) * (float)(M_PI / 180), g = tg[k] + (tg[k + 1] - tg[k]) * w;
                            d->clut_c[bq] = g * cosf(rot); d->clut_s[bq] = g * sinf(rot);
                        }
                    } else {
                        float r0 = 0, g0 = 1;
                        for (int bq = -1; bq < 64; bq++) {                 // (bq -1: the burst's level, blanking)
                            const float f = bq < 0 ? d->Bv : black - (float)d->knee_inv[4 * bq + 2] / k8c;
                            int k = 0; while (k < 14 && f < tf[k + 1]) k++;
                            float w = (tf[k] - f) / (tf[k] - tf[k + 1]); w = w < 0 ? 0 : w > 1 ? 1 : w;
                            const float rot = (tr[k] + (tr[k + 1] - tr[k]) * w) * (float)(M_PI / 180), g = tg[k] + (tg[k + 1] - tg[k]) * w;
                            if (bq < 0) { r0 = rot; g0 = g; continue; }
                            d->clut_c[bq] = g / g0 * cosf(rot - r0); d->clut_s[bq] = g / g0 * sinf(rot - r0);
                        }
                    }
                    d->clut_black = black; d->clut_k8 = k8c;
                }
            }
            const int clut = d->clut_on && !pal_dec && (d->legacy || d->clut_std);   // (STANDARD: ARDSP_CLUT=1 only)
            int16_t cu_[ARDSP_COLS / 4 + 2], cv_[ARDSP_COLS / 4 + 2];        // this line's U, V per 4-pixel cell; -1000 = no data
            // (STANDARD: along the line the reference follows the burst's turn - it turns with the camera's subcarrier
            // against the receiver's clock - in four pieces, each quarter of the picture with its own reference turned
            // by dk from the next: within 0.4 degree at 300 Hz off. LEGACY: one reference for the line, its own loop.)
            float ks[4][2]; int xseg = 0, sgi = 0;
            const float ou = 128.5f + d->off_u, ov = 128.5f + d->off_v;     // (+ the colour temperature and tint)
            for (int j = 0; j < 4; j++) {
                const float t_ = dk * ((float)j - 1.5f), c_ = 1.0f - 0.5f * t_ * t_;        // (e^(j t), |t| < 0.04)
                ks[j][0] = kr * c_ - ki * t_; ks[j][1] = ki * c_ + kr * t_;
            }
#ifdef TRK_NEON
            if (!pal_dec && (clut || !d->legacy)) {                         // (the two loops below, NTSC: STANDARD's, LEGACY's with the level table)
                float kl[4][2];
                for (int j = 0; j < 4; j++) { kl[j][0] = kr; kl[j][1] = ki; }
                trk_chroma(d->rb, base, pos, step2, Lr, (const float (*)[2])(d->legacy ? kl : ks), gu, gv, core2, ou, ov,
                           clut ? d->clut_c : NULL, clut ? d->clut_s : NULL, px, cu_, cv_, hm);
            } else
#endif
            if (pal_dec) for (int x = 0; x < ARDSP_COLS; x += 4, pos += step2) {      // (PAL: no level table)
                if (x == xseg) { kr = ks[sgi][0]; ki = ks[sgi][1]; sgi++; xseg += ARDSP_COLS / 4; }
                const int r = R(base + (pos >> 16)), r2 = R(base + (pos >> 16) - Lr);
                cu_[x >> 2] = -1000;
                const unsigned op = smp_okp(&d->rb[r], hm), oq = smp_okp(&d->rb[r2], hm);
                if (!op || (op & 4)) continue;
                float cr = ardsp_cu(&d->rb[r]), ci = ardsp_cv(&d->rb[r]), dr = cr, di = ci;           // (no line before: this line alone)
                if (oq && !(oq & 4)) { const float pr = ardsp_cu(&d->rb[r2]), pi_ = ardsp_cv(&d->rb[r2]); dr = 0.5f * (cr - pr); di = 0.5f * (ci - pi_); cr = 0.5f * (cr + pr); ci = 0.5f * (ci + pi_); }
                float fu = gu * (cr * kr + ci * ki), fv = gv * (di * kr - dr * ki);
                if (fu * fu + fv * fv < core2) fu = fv = 0;
                int u = (int)(ou + fu), v = (int)(ov + fv);
                u = u < 0 ? 0 : u > 255 ? 255 : u; v = v < 0 ? 0 : v > 255 ? 255 : v;
                cu_[x >> 2] = (int16_t)u; cv_[x >> 2] = (int16_t)v;
            }
            else if (!d->legacy) for (int x = 0; x < ARDSP_COLS; x += 4, pos += step2) {
                if (x == xseg) { kr = ks[sgi][0]; ki = ks[sgi][1]; sgi++; xseg += ARDSP_COLS / 4; }
                int r = R(base + (pos >> 16)), r2 = R(base + (pos >> 16) - Lr);
                cu_[x >> 2] = -1000;
                const unsigned op = smp_okp(&d->rb[r], hm), oq = smp_okp(&d->rb[r2], hm);
                if (!op || (op & 4)) continue;
                float cr = ardsp_cu(&d->rb[r]), ci = ardsp_cv(&d->rb[r]);
                if (oq && !(oq & 4)) { cr = 0.5f * (cr + ardsp_cu(&d->rb[r2])); ci = 0.5f * (ci + ardsp_cv(&d->rb[r2])); }
                float fu = gu * (cr * kr + ci * ki), fv = gv * (ci * kr - cr * ki);
                if (clut) {
                    const int bq = (px[x] + px[x + 1] + px[x + 2] + px[x + 3]) >> 4;
                    const float gc = d->clut_c[bq], gs = d->clut_s[bq], f0 = fu;
                    fu = gc * f0 - gs * fv; fv = gs * f0 + gc * fv;
                }
                if (fu * fu + fv * fv < core2) fu = fv = 0;
                int u = (int)(ou + fu), v = (int)(ov + fv);
                u = u < 0 ? 0 : u > 255 ? 255 : u; v = v < 0 ? 0 : v > 255 ? 255 : v;
                cu_[x >> 2] = (int16_t)u; cv_[x >> 2] = (int16_t)v;
            }
            else for (int x = 0; x < ARDSP_COLS; x += 4, pos += step2) {          // (LEGACY: 0.1.0's loop as it was)
                int r = R(base + (pos >> 16)), r2 = R(base + (pos >> 16) - Lr);
                cu_[x >> 2] = -1000;
                const unsigned op = smp_okp(&d->rb[r], hm), oq = smp_okp(&d->rb[r2], hm);
                if (!op || (op & 4)) continue;
                float cr = ardsp_cu(&d->rb[r]), ci = ardsp_cv(&d->rb[r]);
                if (oq && !(oq & 4)) { cr = 0.5f * (cr + ardsp_cu(&d->rb[r2])); ci = 0.5f * (ci + ardsp_cv(&d->rb[r2])); }
                float fu = gu * (cr * kr + ci * ki), fv = gv * (ci * kr - cr * ki);
                if (clut) {
                    const int bq = (px[x] + px[x + 1] + px[x + 2] + px[x + 3]) >> 4;
                    const float gc = d->clut_c[bq], gs = d->clut_s[bq], f0 = fu;
                    fu = gc * f0 - gs * fv; fv = gs * f0 + gc * fv;
                }
                if (fu * fu + fv * fv < core2) fu = fv = 0;
                int u = (int)(ou + fu), v = (int)(ov + fv);
                u = u < 0 ? 0 : u > 255 ? 255 : u; v = v < 0 ? 0 : v > 255 ? 255 : v;
                cu_[x >> 2] = (int16_t)u; cv_[x >> 2] = (int16_t)v;
            }
            // Colour speckle. What is left in a cell after the two-line mean is noise and cross-colour (fine luma
            // detail read as colour): single cells of a random colour, different in every field, and what made
            // detailed areas look grainy next to a real receiver. Two more averages, both of which a real colour
            // passes: with the neighbouring cells on the line ([1 2 1], the chroma band is ~0.5 MHz wide anyway), and
            // with what the fields before showed here - seven parts old to one new where the colour hardly changes
            // (a still picture: noise down to a quarter, and the cross-colour, which turns by a quarter turn per
            // field, down to a tenth), three to one for a moderate change, new value at once for a large one
            // (something coloured moved). ARDSP_CSM=0: as before (3 : 1 always, no neighbours).
            const int nc = ARDSP_COLS / 4, csm = d->csm;
            int i0 = 0;
#ifdef TRK_NEON
            if (csm) i0 = trk_csm(cu_, cv_, pc, d->fcs[row]);
#endif
            for (int i = i0; i < nc; i++) {
                if (cu_[i] == -1000) continue;
                int u = cu_[i], v = cv_[i];
                if (csm) {
                    const int a = i > 0 && cu_[i - 1] != -1000 ? i - 1 : i, b = i + 1 < nc && cu_[i + 1] != -1000 ? i + 1 : i;
                    u = (cu_[a] + 2 * u + cu_[b] + 2) >> 2; v = (cv_[a] + 2 * v + cv_[b] + 2) >> 2;
                }
                const int x = 4 * i;
                if (!csm) { pc[x] = pc[x + 2] = (uint8_t)((3 * pc[x] + u + 2) >> 2); pc[x + 1] = pc[x + 3] = (uint8_t)((3 * pc[x + 1] + v + 2) >> 2); continue; }
                // (the running value is kept 16 times finer than the 8-bit output: with 8-bit state a 7 : 1 average
                // stops up to 4 levels short of where it should go - a third of the saturation of a pale colour)
                int16_t *const s = d->fcs[row] + 2 * i;
                if (s[0] == 0 && s[1] == 0) { s[0] = (int16_t)(16 * pc[x]); s[1] = (int16_t)(16 * pc[x + 1]); }
                const int du = 16 * u - s[0], dv = 16 * v - s[1], ch = ((du < 0 ? -du : du) + (dv < 0 ? -dv : dv)) >> 4;
                const int sh = ch < 20 ? 3 : ch < 56 ? 2 : 1;
                s[0] = (int16_t)(s[0] + ((du + (1 << (sh - 1))) >> sh)); s[1] = (int16_t)(s[1] + ((dv + (1 << (sh - 1))) >> sh));
                const int nu = (s[0] + 8) >> 4, nv = (s[1] + 8) >> 4;
                pc[x] = pc[x + 2] = (uint8_t)(nu < 0 ? 0 : nu > 255 ? 255 : nu); pc[x + 1] = pc[x + 3] = (uint8_t)(nv < 0 ? 0 : nv > 255 ? 255 : nv);
            }
            if (d->narrow && d->nprof && d->nosdc > 0) {
                // Narrow filter's colour: none on and next to bright lettering. The OSD's white strokes (110 - 120 IRE) sit at
                // the narrow filter's edge, where their black-and-white edges come out as random colour (magenta and green
                // letters on the box, 2026-12-04). A cell next to (+-1 cell) one that reaches ARDSP_NOSDC (180 of 255), or
                // that holds a step of more than ARDSP_NOSDC_EDGE (50) levels within its 4 pixels, keeps no colour (scored against the
                // wide filter on s_narrow_1, chroma error 13.3 / 16.5 / 20.9 -> 12.5 / 14.8 / 18.4 clean / 10 / 7 dB). 0: off.
                uint8_t hot[ARDSP_COLS / 4];
                for (int i = 0; i < ARDSP_COLS / 4; i++) {
                    const uint8_t *q = px + 4 * i; int m = q[0], lo = q[0];
                    for (int k = 1; k < 4; k++) { if (q[k] > m) m = q[k]; if (q[k] < lo) lo = q[k]; }
                    hot[i] = m >= d->nosdc || (d->nosde > 0 && m - lo > d->nosde);
                }
                for (int i = 0; i < ARDSP_COLS / 4; i++)
                    if (hot[i] || (i > 0 && hot[i - 1]) || (i + 1 < ARDSP_COLS / 4 && hot[i + 1])) memset(pc + 4 * i, 128, 4);
            }
        } else memset(pc, 128, ARDSP_COLS);
    } else if (!(row & 1)) memset(d->fieldc[row], 128, ARDSP_COLS);   // Colour OFF: neutral chroma, not the last field's
    if (d->coldbg && row >= 30 && row < 250 && ++d->colrows == 8000) {      // ARDSP_COLDBG: where in the line the data is missing
        fprintf(stderr, "missing per 10-pixel column, %% of lines:");
        for (int k = 0; k < 72; k++) fprintf(stderr, " %.1f", 100.0 * d->colbad[k] / (10.0 * d->colrows));
        fprintf(stderr, NL); memset(d->colbad, 0, sizeof d->colbad); d->colrows = 0;
    }
    d->rowstale[row] = (uint8_t)(bad > ARDSP_COLS / 3 ? (d->rowstale[row] > 36 ? 40 : d->rowstale[row] + 4) : d->rowstale[row] ? d->rowstale[row] - 1 : 0);
    if (d->linedbg && row >= 20 && row < 262) fprintf(stderr, "ln %llu %d %d %d %.2f %d %.3f %.3f %d" NL, (unsigned long long)d->fields + 1, row, synced, bad, cnt / L, d->pll_fast, d->Sc, d->g, d->hd_mid);
    if (bad < ARDSP_COLS / 4) {
        const int64_t tl0 = aa_lat_on ? aa_lat_ns() : 0;
        if (d->lcb) { d->pal_out = d->pal; d->lcb(d->user, row, px, d->pal); }
        if (aa_lat_on && (row % 60 == 0 || row == 20 || row == 259)) {     // (latency records: a few rows a field)
            aa_lat_rec_t *lr = aa_lat_new(AA_LAT_LINE);
            if (lr) { lr->i = row; lr->v[0] = tl0; lr->v[1] = aa_lat_ns(); lr->v[2] = a; lr->v[3] = b; lr->v[4] = d->n; lr->v[5] = 1; lr->v[6] = (int64_t)d->fields; }
        }
    }
}

// Low-C/N sync acquisition (ARDSP_LOWSYNC: 1 on, the default, 0 off; until 2026-12-04 with the narrow receive filter's
// profile only, where it holds the lock 1 dB further down and acquires one at 4 - 5 dB: make rxbench RXBENCH="--recs
// ntsc-n1". With the low-C/N levels (rlev_mean) it does the same with the wide filter: make rxbench, cold starts, median
// time to the first lock 147 / 179 / 581 / 681 ms at 8 / 6 / 5 / 4 dB of C/N, where without it under half the runs locked
// at 7 dB and below; no lock on noise alone, -3 .. -20 dB). The loop holds a lock on the sync edge down
// to 5 - 6 dB of C/N (make rxbench), but acquires one, from cold or after a loss, only from about 8 - 9 dB: until it
// has run 1500 lines on the edge (ll_ok), every line whose edge test fails counts towards the fall-back to the
// template (120 net), and at low C/N that comes before the 300 lines the picture flag needs, again and again. With
// this on, below ARDSP_LOWSYNC_CN (11) dB of estimated C/N, acquisition gets what the held lock has: a line without
// a usable edge is nudged by the template when the template agrees, and does not count; and the fall-backs wait three
// times as long.
static int lowsync_on(const ardsp_t *d) {
    static int on = -1; static float rip;
    if (on < 0) {
        rip = (float)pow(10.0, -((getenv("ARDSP_LOWSYNC_CN") ? atof(getenv("ARDSP_LOWSYNC_CN")) : 11.0) + 3.0) / 20.0);
        on = getenv("ARDSP_LOWSYNC") ? atoi(getenv("ARDSP_LOWSYNC")) != 0 : 1;
        if (!getenv("ARDSP_LOWSYNC") && getenv("ARDSP_NPROFILE") && !atoi(getenv("ARDSP_NPROFILE"))) on = 0;   // (the narrow prototype's picture: as it was)
        if (getenv("ARDSP_LOWSYNC") && on) on = 2;                             // (the variable set: over the menu's choice)
    }
    if (on == 1 && d->ws_lowsync == 0 && !d->narrow) return 0;              // (the menu: narrow filter only, as before 2026-12-04)
    return on != 0 && d->ripple > rip;
}
static void ev_mark(ardsp_t *d, const char *why) { d->ev_n0 = d->n; d->ev_why = why; d->ev_lock = -1; }
static void lose_lock(ardsp_t *d, const char *why) {
    d->s_hlost++; d->lost_n = d->n; d->hold_fields = 0; d->lost_why = why; ev_mark(d, why);
    if (d->dbg) fprintf(stderr, "dbg: lock lost (%s) at line %llu\n", why, (unsigned long long)d->s_lines);
    d->state = ST_BOOT; d->bc = d->bs = 0; d->bn = 0; d->boot_try++;
    d->lev_init = 0; d->lev_good = d->lev_bad = 0; d->cref = 0; d->ll_ok = 0; d->ll_slow_n = 0;
    d->vlock = 0; d->mp_mis = 0;                                // the line count is broken: take the next vertical anchor at once
    d->vprov = 0;
    d->wd_lines = d->wd_found = 0;
    d->bootchk_done = 0;
    d->fade = 0; d->fd_good = 0; d->fd_n = 0; d->fd_hist = 0; d->fsnap.ok = 0; d->sq = 0;
    d->ldc = 0; d->ldc_n = 0;
}

// One line's sync pulse where the loop says it is (q: the sync's leading edge, grid sample): the tip's start
// (0.5 .. 1.7 us after the edge, before the capture's line pause) and the back porch (6.6 .. 8.8 us: after the pause,
// which ends up to ~6.2 us after the edge with the 48.5-cycle reads) at the levels the lock has (not the front porch:
// a PAL camera's picture may end inside it). 1 = a sync pulse, 0 = not, -1 = too few samples to tell. (The
// windows keep clear of the pause and the 3 samples either side of it, which on snow are not noise-like.)
static int line_vote(const ardsp_t *d, int64_t q, double *tip_o, double *gl_o) {
    const double us = 1e-6 * d->fs, G = d->g;
    if (!d->lev_init) return -1;
    int c1, c2; double tip, bp;
    if (rlev_on(d)) {                                        // (low C/N: the samples near the levels known, as the tracker's levels)
        const double x = d->rlev_x * G;
        tip = rlev_mean(d, q + (int64_t)(0.5 * us), q + (int64_t)(1.7 * us), sc_line(d), x, 0, &c1);
        bp = rlev_mean(d, q + (int64_t)(6.6 * us), q + (int64_t)(8.8 * us), sc_line(d) - G, x, 0, &c2);
    } else {
        tip = wmean(d, q + (int64_t)(0.5 * us), q + (int64_t)(1.7 * us), &c1);
        bp = wmean(d, q + (int64_t)(6.6 * us), q + (int64_t)(8.8 * us), &c2);
    }
    if (c1 < 5 || c2 < 8) {
        // Too few samples where the pulse is. A line with hardly any samples at all (nothing received: the receiver's
        // gain at the bottom, a dropped frame) has no pulse either; otherwise (a few samples taken out at low C/N)
        // the line does not count.
        int cl; wmean(d, q, q + (int64_t)d->line_len, &cl);
        return cl < 0.25 * d->line_len ? 0 : -1;
    }
    if (tip_o) { *tip_o = tip; *gl_o = tip - bp; }
    return fabs(tip - sc_line(d)) < 0.4 * G && fabs(tip - bp - G) < 0.4 * G;
}
// Line DC offset. Some transmitters have no clamp on their video input (seen: a tester's whoops, 2026-12-04, BetaFPV
// C03 / Air class): the carrier's mean stays put and the whole line - sync tip, porches, picture - moves with the
// picture's brightness, by up to ~0.9 of the sync height within a few dozen lines (a dark jacket under a bright
// ceiling). The levels the lock learns (Sc, followed over ~100 lines) cannot follow that, so every test that wants the
// tip "at the lock's level" failed on those lines: the edge test (the loop coasted on the template), the fade
// flywheel's vote (a "fade" every ~25 ms, the picture held, the lock given up when the flywheel had drifted), the
// vertical interval (no vertical lock at all: the picture rolled). ldc is this offset, from each line whose tip and
// porches have the sync's height (relative: the offset does not change it): followed at 1/2 a line while the tip is
// within 0.4 of the height of where it is expected, re-centred on the mean of 4 such lines in a row that are not (a
// step); at most 1.2 heights. The absolute tests then take the tip at Sc + ldc (sc_line()). A transmitter with a
// clamp keeps ldc near 0 (the owner's: within +-0.15 G): unchanged there. Frozen in a fade (no lines measured), put
// back with the fade's levels, 0 after a loss or a new lock. ARDSP_LDC=0: off (as before).
static void line_dc(ardsp_t *d, double tip, double gl) {
    if (!d->ldc_on || !d->lev_init) return;
    const double G = d->g;
    if (fabs(gl - G) > 0.3 * G) { d->ldc_n = 0; return; }        // (not this line's sync: no measurement)
    const double m = wrapdiff(d, tip - d->Sc);
    if (fabs(m - d->ldc) < 0.4 * G) { d->ldc += 0.5 * (m - d->ldc); d->ldc_n = 0; }
    else {
        if (d->ldc_n == 0) d->ldc_acc = 0;
        d->ldc_acc += m;
        if (++d->ldc_n >= 4) { d->ldc = d->ldc_acc / d->ldc_n; d->ldc_n = 0; }
    }
    if (d->ldc > 1.2 * G) d->ldc = 1.2 * G;
    if (d->ldc < -1.2 * G) d->ldc = -1.2 * G;
}
// The edge window's mean (the loop's edge measurement, track()) with the samples far outside the porch .. tip range held
// at its ends. Some transmitters' video has a pre-shoot: a dip of 0.5 - 6 MHz below the porch in the 2 - 5 samples
// just before the sync's leading edge (the tester's whoops, 2026-12-04; a camera's steep linear-phase filter rings
// before a step). In the window it reads as samples before the edge that lie below the porch, and the edge came out
// 6 - 14 samples late on those lines: the loop's big-error count ran out and it fell back to the template ~50 times a
// second, the line timing wandered by a sample or two. A sample more than 0.3 sync heights beyond the porch or the tip
// counts as that level (both ends alike, so noise is clipped the same way on either side). Only above ~14 dB of C/N
// (below it the noise reaches that far and the window is used as it is). ARDSP_PRESHOOT=0: off (as before).
static int preshoot_on(const ardsp_t *d) {
    static int on = -1; static float rip;
    if (on < 0) { on = getenv("ARDSP_PRESHOOT") ? atoi(getenv("ARDSP_PRESHOOT")) != 0 : 1; rip = (float)pow(10.0, -(14.0 + 3.0) / 20.0); }
    return on && d->ripple <= rip;
}
static double edge_w(const ardsp_t *d, int64_t q0, double B, double T, double W, int *pre) {
    if (!preshoot_on(d)) return W;
    const double m = 0.3 * fabs(T - B), lo = (B < T ? B : T) - m, hi = (B < T ? T : B) + 0.5 * fabs(T - B);
    const int wander = fabs(d->ldc) > 0.2 * fabs(T - B);          // (the line DC offset at work: a transmitter without a clamp)
    double s = 0; int n = 0;
    for (int64_t k = q0 - 5; k < q0 + 9; k++) {
        const ardsp_smp_t *p = &d->rb[R(k)]; if (!p->ok) continue;
        double x = ardsp_vt(p); if (x < lo && k < q0 + 2) { x = B < T ? B : T; *pre = 1; } else if (x > hi && wander) x = B < T ? T : B;   // (an overshoot more than half a sync height over the tip, on a wandering line: held at the tip)
        s += x; n++;
    }
    return n ? s / n : W;
}
static void rf_step(ardsp_t *d);
static void track_fade(ardsp_t *d);
static void fade_vote(ardsp_t *d, int v);
// A hole in the stream (lost DMA frames: the decoder stalled, e.g. 98 ms behind a display mode change; the plan fills
// their time with empty samples and notes where, ardsp_dma_plan_ev) is coasted at the slow line length: the line loop's
// own learns from the edges it reads, and in DMA narrow those come on the narrow layer's axis, which wanders against
// the stamps' time by ~2e-5 over a few hundred lines (and the loop falls back to its template every few hundred lines
// there) while the hole is filled at the stamps' time. Over a 400-frame hole (1545 lines; zi43_n3) the loop's line
// length put the pulse up to 61 samples (7 us) off the flywheel, past the fade's 6 us: "another signal", a lock lost
// (wide's loop: 0.4 at most). The slow line length: the lines' own spacing as the loop placed them, start to start
// (its jumps back onto the edge too: in narrow the loop's own line length runs ~0.005 sample long between them), not
// in a fade, averaged over ~16384 lines (a second). Only on the lines whose start is in the hole (the loop learns
// nothing there anyway), and only with 4096 lines in the mean and it within 0.1 % of the loop's. Called at every line, tracked or coasted, just before the next line is placed.
// ARDSP_GAPLL=0: off.
static void gap_coast(ardsp_t *d, double start) {
    const double dper = start - d->ll_prev; d->ll_prev = start;
    const unsigned g = __atomic_load_n(&d->gap_gen, __ATOMIC_ACQUIRE);
    if (g != d->gap_seen) { d->gap_seen = g; d->gap_s = d->gap_ps; d->gap_e = d->gap_pe; d->gap_have = 1; }
    if (d->gap_have && start >= (double)d->gap_e) { d->gap_have = 0; d->gap_rec = d->gaprec_on > 0; if (d->gaprec_on > 1 && d->pll_fast == 0 && d->state == ST_TRACK) d->pll_fast = d->gaprec_on; }   // (the hole is past: the line loop's quick recovery, track)
    if (!d->gap_have || start < (double)d->gap_s) {
        if (!d->fade && fabs(dper - d->line_len) < 0.1 * d->line_len) { const uint64_t n = ++d->ll_slow_n; d->ll_slow += (dper - d->ll_slow) / (double)(n < 16384 ? n : 16384); }
        return;
    }
    if (d->gapll && d->ll_slow_n >= 4096 && fabs(d->ll_slow - d->line_len) < 0.001 * d->line_len) {
        if (d->gap_have == 1) { d->s_gapll++; if (d->dbg) fprintf(stderr, "dbg: a hole of %lld samples in the stream: coasted at %.4f (the loop's %.4f)\n", (long long)(d->gap_e - d->gap_s), d->ll_slow, d->line_len); }
        d->gap_have = 2; d->line_len = d->ll_slow;
    }
}
static __attribute__((noinline)) double hump_sum(const float *T, int w) { double sm = 0; for (int j = 0; j < w; j++) sm += T[j]; return sm; }
static void track(ardsp_t *d) {
    if (d->rf_seen) rf_step(d);
    if (d->fade) { track_fade(d); return; }
    double us = 1e-6 * d->fs, W = 0.03 * d->line_len;
    double edge_new = 0; int edge_new_ok = 0, use = 0;
    const int invbi = d->vlock && (d->field_line < 22 || d->field_line > (d->pal ? 306 : 256));
    const double Ws = d->steady >= 24 ? 5.0 : W;                 // search half-width in samples
    // (once the loop runs on the sync edge, the template's own alignment may sit a sample or two off: toff)
    const double tc = floor(d->toff + 0.5), ctr = d->next_sync + tc;
    int64_t lo = (int64_t)(ctr - Ws), hi = (int64_t)(ctr + Ws);
    int nc = (int)(hi - lo + 1); if (nc > 256) nc = 256;
    static float seg[TMAX + 260]; static uint8_t segok[TMAX + 260];
    int64_t base = lo - d->TPRE; int segn = nc + d->TL, nvalid = 0;
#ifdef TRK_NEON
    if (R(base) + segn <= RING) trk_seg(d->rb + R(base), segn, seg, segok);
    else
#endif
    for (int j = 0; j < segn; j++) { int r = R(base + j); seg[j] = d->rb[r].ok ? ardsp_vt(&d->rb[r]) : 0; segok[j] = d->rb[r].ok != 0; }
    for (int j = 0; j < d->TL; j++) nvalid += segok[nc / 2 + j];
    double cv[256], best = -1e30; int bi = 0;
    const float *const T = d->T; const int TLn = d->TL;
#ifdef TRK_NEON
    float cl[256 + 4]; trk_corr(seg, T, TLn, nc, cl);
#endif
    for (int i = 0; i < nc; i++) {
#ifdef TRK_NEON
        const float c = cl[i];
#else
        const float *x = seg + i; float c = 0;
        for (int j = 0; j < TLn; j++) c += T[j] * x[j];
#endif
        double cc = c - 0.10 * d->cref * fabs((double)(lo + i) - ctr) / W;
        cv[i] = cc;
        if (cc > best) { best = cc; bi = i; }
    }
    // (line-synchronous capture puts a pause of 3 us into every line's blanking and one of 6 - 7 us into the line
    // that ends a USB frame: up to 40 % of the template window. The missing samples count as zero = neutral.)
    int found = nvalid > d->TL * 0.5 && (d->cref <= 0 || best > 0.35 * d->cref);
    d->last_found = found; d->last_corr = d->cref > 0 ? (float)(best / d->cref) : 0;
    static int founddbg = -1; if (founddbg < 0) founddbg = getenv("ARDSP_FOUNDDBG") != NULL;   // (read once: getenv walks the environment, it was on every line without a sync pulse)
    if (!found && founddbg && d->s_lines > 3000 && d->s_lines < 3200 && !invbi) fprintf(stderr, "notfound line %llu: valid %d of %d, best/cref %.2f, bi %d of %d" NL, (unsigned long long)d->s_lines, nvalid, d->TL, d->cref > 0 ? best / d->cref : 0.0, bi, nc);
    double start;
    if (found) {
        double frac = 0;
        if (bi > 0 && bi < nc - 1) { double y0 = cv[bi - 1], y1 = cv[bi], y2 = cv[bi + 1], den = y0 - 2 * y1 + y2; if (den < 0) frac = 0.5 * (y0 - y2) / den; }
        double meas = lo + bi + frac, err = meas - d->next_sync;
        // steady = consecutive lines found near the prediction and not at the edge of the search window
        if (fabs(err - d->toff) < 1.5 && bi > 0 && bi < nc - 1) { if (d->steady < 1000) d->steady++; } else d->steady = 0;
        // The camera's line rate is crystal-steady and the sample times are exact, so the true line starts lie on
        // a straight line, and the loop can be very slow (critically damped, time constant 1/pgain lines = about
        // a field): one line's measurement noise then hardly matters. What matters is that the measurement has
        // no bias that moves. The adaptive template has one: it creeps along the pulse (about a sample per 800
        // lines) and is put back in whole-sample steps, and the picture next to the sync pulls it. So once
        // acquired, the loop listens to the sync's leading edge alone: with B = the mean of the front porch just
        // before it and T = the mean of the sync tip well after it (both taken on this very line), the sum of
        // (x - B) / (T - B) over a window across the edge counts the samples that lie after the edge, fractions
        // included. Front porch and sync only, no template, linear over +-4 samples. The loop does not listen in
        // the vertical
        // interval (half-width and broad pulses, tap freezes); it is fast only right after acquisition (300
        // lines, on the template), then medium while the line length settles, or when it is clearly off.
        const int fast = d->pll_fast > 0;
        double e_use = err - d->toff; int e_ok = 1; d->hd_pre = 0; d->hd_scan = 0; d->hd_c0 = 0; d->hd_h0 = 0; d->hd_terr = err;
        if (!fast) {
            e_ok = 0;
            if (d->lev_init && !invbi) {
                const double G = d->g, pe = d->next_sync;
                int64_t q0 = (int64_t)floor(pe + 0.5);
                for (int pass = 0; pass < 2; pass++) {
                    int nb, nt, nw;
                    double B = wmean(d, q0 - 9, q0 - 5, &nb); const double T = wmean(d, q0 + 10, q0 + 18, &nt);
                    const double W = wmean(d, q0 - 5, q0 + 9, &nw);
                    d->hd_c0 = (T - B) / G; d->hd_h0 = (T - sc_line(d)) / G;
                    // (the tip of the line that ends a USB frame lies inside the frame gap: its level is taken from
                    // the lines before - it is the same pulse train; front porch and edge must be this line's own)
                    int tip_own = nt == 8;
                    if (nb != 4 || nw != 14 || (!tip_own && d->tip_n < 40)) break;     // a hole in the data
                    const double T_ = tip_own ? T : d->tip_avg + d->ldc;   // (tip_avg: without the line DC offset)
#define T T_
                    // PAL: the front porch nearer the edge. The porch window above (1.07 .. 0.6 us before the edge) fits
                    // NTSC's 1.5 us porch, but a PAL camera may run its picture closer to the sync than PAL's 1.65 us: the
                    // owner's camera leaves about 1.0 us in PAL (1.4 in NTSC), and the end of its picture lies in the window
                    // on most lines (too white: (T - B) / G 1.3 .. 2.3). The test below then fails and only the scan finds
                    // the edge, with its tip windows up to 3.1 us after the edge - where, at 46 cycles a read (hold A, FRAME,
                    // LAST-LINE), every line's capture pause begins (2.28 us after the edge: the LSYNC trigger at 2.2 us plus
                    // the lattice offset). No edge on half the lines: "no sync edge, back to the template" every 300 - 600
                    // lines, the line period off by 0.02 - 0.07 us, the radio's pauses moved with it onto the sync, lock and
                    // colour lost every 1 - 3 s (2026-12-02, PAL_46CYCLE_EVIDENCE.txt; at 48.5 cycles a read, PER LINE and
                    // hold B, the pauses begin 3.3 us after the edge and the scan works). So when that window is too white
                    // for a porch while the tip is in place, the porch is taken from 0.71 .. 0.24 us before the edge, if it
                    // passes the same test and puts the edge within 3 samples of the prediction (no recentring on it; a
                    // reading off by more goes to the scan as before). NTSC as before. (ARDSP_NEARPORCH=0: off, 2: NTSC too.)
                    {
                        static int np = -1; if (np < 0) np = getenv("ARDSP_NEARPORCH") ? atoi(getenv("ARDSP_NEARPORCH")) : 1;
                        if ((np == 2 || (np == 1 && d->pal)) && T - B > 1.3 * G && fabs(T - sc_line(d)) <= 0.4 * G) {
                            int n2; const double B2 = wmean(d, q0 - 6, q0 - 2, &n2);
                            if (n2 == 4 && T - B2 >= 0.7 * G && T - B2 <= 1.3 * G) {
                                int pre2 = 0; const double dl2 = 9.0 - 14.0 * (edge_w(d, q0, B2, T, W, &pre2) - B2) / (T - B2);
                                if (dl2 >= -3.0 && dl2 <= 3.0) B = B2;
                            }
                        }
                    }
                    if (T - B < 0.7 * G || T - B > 1.3 * G || fabs(T - sc_line(d)) > 0.4 * G) {
                        // no sync edge here; once, look for it with the same test a few samples either way
                        if (pass) break;
                        int64_t qb = q0; double bd = 1e9;
                        for (int64_t q = q0 - 9; q <= q0 + 9; q += 3) {
                            const double b2 = wmean(d, q - 9, q - 5, &nb), t2 = wmean(d, q + 10, q + 18, &nt);
                            if (nb != 4 || nt != 8) continue;
                            const double dv = fabs(t2 - b2 - G) + fabs(t2 - sc_line(d));
                            if (t2 - b2 > 0.7 * G && t2 - b2 < 1.3 * G && fabs(t2 - sc_line(d)) < 0.4 * G && dv < bd) { bd = dv; qb = q; }
                        }
                        if (bd > 1e8) break;
                        q0 = qb; d->hd_scan = 1;
                        continue;
                    }
                    // samples after the edge inside [q0 - 5, q0 + 9): 14 (W - B) / (T - B); the edge itself is at
                    // q0 + 9 minus that (plus a constant: the overshoot counts as a sample or so)
                    int pre = 0; const double dl = 9.0 - 14.0 * (edge_w(d, q0, B, T, W, &pre) - B) / (T - B);
                    if (pre && d->pre_skip) { d->hd_pre = 1; break; }        // (a pre-shoot: the edge comes late on such lines; not measured, not counted)
                    if (!pass && (dl > 3.0 || dl < -3.0) && dl > -9.0 && dl < 9.0) { q0 += (int64_t)floor(dl + 0.5); continue; }   // centre on it
                    e_use = (double)q0 + dl - pe - d->edge_nom; e_ok = 1; d->s_edge++;
                    if (tip_own) { d->tip_avg = d->tip_n ? d->tip_avg + 0.0625 * (T - d->ldc - d->tip_avg) : T - d->ldc; if (d->tip_n < 1000) d->tip_n++; }
                    if (d->wavdbg > 0 && (d->wavdbg > 100000 ? fabs(e_use) > 4 && d->s_lines > 40000 : (fabs(e_use) > 6 || (d->s_lines % 97) == 0) && d->s_lines > 1500)) {   // > 100000: only far-off edges, after start-up
                        d->wavdbg--;
                        fprintf(stderr, "wav %llu e %+.1f B %.2f T %.2f W %.2f:", (unsigned long long)d->s_lines, e_use, B, T, W);
                        for (int64_t q = q0 - 12; q <= q0 + 20; q++) { const ardsp_smp_t *p = &d->rb[R(q)]; if (p->ok) fprintf(stderr, " %+.1f", ardsp_vt(p)); else fprintf(stderr, " ----"); }
                        fprintf(stderr, NL);
                    }
                    break;
#undef T
                }
            }
            if (!invbi && (!d->ll_ok || (e_ok && fabs(e_use) < 2.5))) d->toff += 0.05 * (err - d->toff);
        }
        // (the first 30 lines on the edge go where it is measured; below ARDSP_FADECN of C/N (ARDSP_EDGEGO, 1 = the default; 0:
        // as before) not to a reading over 1 us off: noise passed the edge test there. Seen at 7 dB in narrow: the loop
        // jumped 16 samples off the pulse in a line, the votes failed, a fade, a lock lost)
        static int edgego = -1; if (edgego < 0) edgego = getenv("ARDSP_EDGEGO") ? atoi(getenv("ARDSP_EDGEGO")) : 1;
        const int gofar = d->pll_age < 30 && !(edgego && fabs(e_use) > 1.0 * us && d->ripple > d->fade_rip);
        use = fast || (e_ok && !invbi && (fabs(e_use) < 2.5 || gofar));   // a far-off reading is not followed, only counted
        // Sync tip on the LO notch. The picture's mean level moves the carrier (the transmitter is AC-coupled): a lens
        // cover takes the sync tip 0.8 MHz down, from +0.55 to -0.23 MHz, and on the way, or with a darker scene, it
        // sits on the receiver's notch at 0. There the radio passes next to nothing of the tip, and what comes through
        // shows the leading edge up to 4 samples early or late from line to line (rec_dark, lines 3700 - 3810: tip at
        // -0.1 .. +0.15 MHz, edge errors of -4 .. +2 samples, the template itself in two places 4 samples apart). The
        // loop then fell back to the template and its fast loop, whose line length learnt from those readings: 63.63
        // instead of 63.555 us after 150 lines, after which the edge was not where the loop looked on the next lines,
        // and so on. On the box (fix7, 2026-12-03) this took the picture flag for 3 s at a cover (sync -0.14 MHz) and
        // ran into four lock losses at an uncover, line 63.626 us. The camera's line rate does not change, so: once
        // the loop has run on the edge for 1500 lines (ll_ok) the line length is only learnt on the edge, not in the
        // fast loop; the template offset (toff) only from lines whose edge is followed; and a line without a usable
        // edge is nudged by the template (its error averaged over ~20 lines, tmpl_e) instead of coasting, and does
        // not count towards the fall-back while that average stays within 2 samples: the tip on the notch is no
        // reason to give up the lock or the picture.
        int tuse = 0; double e_t = 0;
        // (ARDSP_LOWSYNC, on by default: below ARDSP_LOWSYNC_CN dB of estimated C/N the same template
        // nudge already before the loop has run 1500 lines on the edge, and three times the patience before the
        // fall-back to the template: so the loop can (re)acquire where it can hold. See lowsync_on().)
        const int lows = lowsync_on(d);
        if (!fast && !invbi && (d->ll_ok || lows) && found) {
            e_t = err - d->toff;
            d->tmpl_e += 0.05 * (e_t - d->tmpl_e);
            tuse = !use && best > 0.6 * d->cref && fabs(e_t) < 6.0;
        }
        const int tok = tuse && fabs(d->tmpl_e) < 2.0;
        {
            const double pm = d->pll_age < 600 ? 0.06 : d->pll_age < 1500 ? 0.02 : d->pgain;
            double p = fast ? 0.5 : pm > d->pgain ? pm : d->pgain, ki = fast ? (d->ll_ok ? 0.0 : 0.001) : 0.25 * p * p;
            // (after a hole in the stream, gap_coast: the samples after lost frames are placed up to ~6 native samples
            // off (3 picture columns), and at the steady gain the loop takes ~100 lines to pull that in: rows shifted
            // sideways for half a field after every dropped frame. The k-th used edge after the hole is taken by 1 / k
            // (the mean of the edges so far: the first all of it), the line length not touched, until 1 / k is the
            // loop's own gain. ARDSP_GAPREC=0: off)
            if (d->gap_rec > 0 && !fast && use) {
                const double pg = 1.0 / (double)d->gap_rec;
                if (pg > p) { p = pg; ki = 0; d->gap_rec++; } else d->gap_rec = 0;
            }
            if (!fast && use && d->pll_age < 100000) d->pll_age++;
            if (!fast && use && d->pll_age >= 1500) d->ll_ok = 1;
            if (d->dbg && !fast && use && d->pll_age == 301) fprintf(stderr, "dbg: steady on the sync edge at line %llu (levels %d/%d)" NL, (unsigned long long)d->s_lines, d->lev_good, d->lev_bad);
            if (!fast && use && d->pll_age < 30 && fabs(e_use) > 1.0) start = d->next_sync + e_use;   // first lines on the edge: go there
            else {
                start = d->next_sync + (use ? p * e_use : tok ? 0.5 * p * e_t : 0);
                // the line length only learns from small errors (the edge measurement saturates at 3 samples)
                if (use && (fast || fabs(e_use) < 1.5)) { double ce = e_use, lim = 0.3 * us; if (ce > lim) ce = lim; if (ce < -lim) ce = -lim; d->line_len += ki * ce; }
            }
        }
        d->last_err = use ? e_use : 0; d->edge_use = use && !fast; d->hl_flags = use | e_ok << 1 | tok << 2 | lows << 3;
        if (!fast && !invbi && !d->hd_pre) { d->ne_lines++; d->ne_ok += e_ok; d->eq += ((float)(e_ok && fabs(e_use) <= 2.5) - d->eq) * (1.0f / 64.0f); }
        if (fast) d->pll_fast--;
        else if (!invbi) {
            // clearly off (or no edge to be found) for a while: back to the template and the fast loop
            if (!e_ok) { if (!tok && !d->hd_pre && ++d->pll_noedge > (lows ? 360 : 120)) { d->s_fallback++; d->pll_fast = 150; d->pll_noedge = 0; d->pll_age = 0; if (fabs(d->toff) > 3.0) d->toff = 0; if (d->dbg) fprintf(stderr, "dbg: line %llu: no sync edge, back to the template" NL, (unsigned long long)d->s_lines); } }
            else {
                if (d->pll_noedge > 0) d->pll_noedge--;
                if (d->dbg && fabs(e_use) > 2.5 && d->pll_big == 0 && d->bigdbg < ardsp_bigcap()) { d->bigdbg++; fprintf(stderr, "dbg: big edge error %+.1f starts at line %llu, field line %d, c0 %.2f h0 %+.2f scan %d" NL, e_use, (unsigned long long)d->s_lines, d->field_line, d->hd_c0, d->hd_h0, d->hd_scan); }
                if (fabs(e_use) > 2.5) { if (!tok && ++d->pll_big > (lows ? 60 : 20)) { d->s_fallback++; d->pll_fast = 150; d->pll_big = 0; d->pll_age = 0; if (fabs(d->toff) > 3.0) d->toff = 0; if (d->dbg) fprintf(stderr, "dbg: line %llu: edge error %.1f, back to the template (template offset %.1f)" NL, (unsigned long long)d->s_lines, e_use, d->toff); } }
                else if (d->pll_big > 0) d->pll_big--;
            }
        }
        if (d->line_len < 63.0 * us) d->line_len = 63.0 * us;
        if (d->line_len > 64.6 * us) d->line_len = 64.6 * us;
        // line length for the statistics and the PAL/NTSC decision: the loop's own once it runs on the sync edge
        double lus = d->pll_fast > 0 && !d->ll_ok ? (meas - (double)d->line_start) / us : d->line_len / us;
        if (lus > 62.5 && lus < 65.0 && fabs(err) < 0.4 * us && best > 0.6 * d->cref) {
            double gn = d->avg_n < 500 ? 0.02 : 0.002;
            d->avg_line_us = d->avg_line_us == 0 ? lus : d->avg_line_us + gn * (lus - d->avg_line_us);
            if (d->avg_n < 1000000000) d->avg_n++;
            if (d->std_force) { /* standard set by hand: no switching */ }
            else if (d->pal && d->avg_line_us < 63.70) d->pal = 0;
            else if (!d->pal && d->avg_line_us > 63.86) d->pal = 1;
        }
        d->cref = d->cref <= 0 ? (float)best : d->cref + 0.02f * ((float)best - d->cref);
        int64_t m0 = (int64_t)(meas + 0.5);
        // template refinement, hump kept at TPRE
        // (with a pause inside the window - line-synchronous capture has one in every line - the samples that are
        // there still refine their part of the template; the level is then taken against the template itself)
        int64_t k0 = m0 - d->TPRE; double mm = 0, mo = 0; int nv_ = 0;
        // (the samples with data in the template's window first - from the search window's flags, which hold it -;
        // their sums only where they are used: the template is refined only on lines with the window complete, with
        // line-synchronous capture a few in a hundred)
        {
            const int o_ = (int)(m0 - lo);
            if (o_ >= 0 && o_ + d->TL <= segn) for (int j = 0; j < d->TL; j++) nv_ += segok[o_ + j];
            else for (int j = 0; j < d->TL; j++) nv_ += d->rb[R(k0 + j)].ok != 0;
        }
        static int tpart = -1; if (tpart < 0) tpart = getenv("ARDSP_TPART") ? atoi(getenv("ARDSP_TPART")) : 0;   // off: with line-locked sampling the same template samples are missing on every line, the rest drifted away from them and the lock was lost every 15 s
        const int okall = nv_ == d->TL || (tpart && nv_ > d->TL * 0.6 && d->s_lines > 4000);
        if (okall && !invbi && use && !(d->tfix && d->s_lines > (uint64_t)d->tfix)) {
            // (the window complete and in one piece in the ring: the mean from the samples' integers, which is what the
            // sum of their values (each a multiple of 1 / ARDSP_KV, exact in a double) is; wmean's loop)
            if (d->hump_c && nv_ == d->TL && R(k0) + d->TL <= RING) { int c_; mm = (double)wsum(d, k0, k0 + d->TL, &c_) * (1.0 / (double)ARDSP_KV); }
            else for (int j = 0; j < d->TL; j++) { int r = R(k0 + j); if (!d->rb[r].ok) continue; mm += ardsp_vt(&d->rb[r]); mo += ardsp_vt(&d->rb[r]) - d->T[j]; }
            mm = nv_ == d->TL ? mm / d->TL : mo / nv_;
            if (d->s_lines & 1) { d->hump_ok = 0; for (int j = 0; j < d->TL; j++) { const ardsp_smp_t *p_ = &d->rb[R(k0 + j)]; if (p_->ok) d->T[j] = 0.94f * d->T[j] + 0.06f * (ardsp_vt(p_) - (float)mm); } }
            if (d->tdump) for (int j = 0; j < d->TL; j++) { const ardsp_smp_t *p_ = &d->rb[R(k0 + j)]; if (p_->ok) d->Tv[j] = 0.98f * d->Tv[j] + 0.02f * ardsp_vv(p_); }
            int w = (int)d->Ls, hb = d->TPRE; double bm = -1e30;
            // (the hump: the window of w samples with the largest sum, 25 places. The template changes on every second
            // line only: where it has not since a search that found the hump in place (hump_ok), the answer is that
            // one's. Else the 25 sums as one sliding sum, and the places within 1e-9 of its largest summed again as
            // before (hump_sum) for the decision: the same place as 25 plain sums give. ARDSP_HUMPC=0: those)
            if (!d->hump_c) {
                for (int i = d->TPRE - 12; i <= d->TPRE + 12; i++) {
                    if (i < 0 || i + w > d->TL) continue;
                    const double sm = hump_sum(d->T + i, w);
                    if (sm > bm) { bm = sm; hb = i; }
                }
            } else if (!d->hump_ok) {
                int i0 = d->TPRE - 12 < 0 ? 0 : d->TPRE - 12, i1 = d->TPRE + 12; if (i1 + w > d->TL) i1 = d->TL - w;
                if (i1 >= i0) {
                    double sl[25], mx; sl[0] = mx = hump_sum(d->T + i0, w);
                    for (int i = i0 + 1; i <= i1; i++) { const double v_ = sl[i - i0 - 1] - (double)d->T[i - 1] + (double)d->T[i - 1 + w]; sl[i - i0] = v_; if (v_ > mx) mx = v_; }
                    const double tol = 1e-9 * (fabs(mx) + 1.0);
                    for (int i = i0; i <= i1; i++) if (sl[i - i0] >= mx - tol) { const double sm = hump_sum(d->T + i, w); if (sm > bm) { bm = sm; hb = i; } }
                }
            }
            int sh = hb - d->TPRE; sh = sh > 2 ? 1 : sh < -2 ? -1 : 0;
            d->hump_ok = !sh;
            if (sh) {
                float tmp[TMAX];
                for (int j = 0; j < d->TL; j++) { int q = j + sh; tmp[j] = (q >= 0 && q < d->TL) ? d->T[q] : 0; }
                memcpy(d->T, tmp, sizeof(float) * d->TL); d->hump_ok = 0;
                if (fast) start += sh; else d->toff += sh;      // the template moved by sh
                m0 += sh; d->tedge -= sh;
            }
            // Absolute horizontal reference. The template adapts to the signal, so where it sits on the sync pulse
            // can wander by a sample or two; the picture would wander with it. The template is also an average
            // of many lines, so the 50% point of ITS leading edge is known to a small fraction of a sample:
            // tedge = that point relative to the template's alignment index. The picture is placed from it.
            {
                const float *const T = d->T; const int P = d->TPRE;
                double tip = 0, fp = 0; int nt = 0, nf = 0;
                for (int j = P + 3; j < P + w - 3; j++) { tip += T[j]; nt++; }
                for (int j = P - 10; j < P - 4; j++) if (j >= 0) { fp += T[j]; nf++; }
                if (nt > 4 && nf > 3) {
                    tip /= nt; fp /= nf;
                    const float mid = (float)(0.5 * (tip + fp));
                    if (tip - fp > 0.5 * d->g)
                        for (int j = P + 4; j >= P - 6 && j >= 0; j--)
                            if (T[j] < mid && T[j + 1] >= mid) {
                                double te = (double)(j - P) + (double)((mid - T[j]) / (T[j + 1] - T[j]));
                                d->tedge = d->tedge_ok ? d->tedge + 0.1 * (te - d->tedge) : te; d->tedge_ok = 1;
                                d->tedge_sum += d->tedge; d->tedge_n++;
                                break;
                            }
                }
            }
        }
        // levels at the tracked sync, wrap-invariant: tip, back porch, front porch
        int c1, c2, c3;
        double tip, bp, fp;
        if (rlev_on(d)) {                                        // (low C/N: the samples near the levels known)
            const double x = d->rlev_x * d->g;
            tip = rlev_mean(d, m0 + (int64_t)(0.7 * us), m0 + (int64_t)(d->Ls - 0.7 * us), sc_line(d), x, 0, &c1);
            bp = rlev_mean(d, m0 + (int64_t)(d->Ls + 1.0 * us), m0 + (int64_t)(d->Ls + 3.4 * us), sc_line(d) - d->g, x, 0, &c2);
            fp = rlev_mean(d, m0 - (int64_t)(1.5 * us), m0 - (int64_t)(0.4 * us), sc_line(d) - d->g, x, 0, &c3);
        } else if (d->linear) {
            tip = wmean(d, m0 + (int64_t)(0.7 * us), m0 + (int64_t)(d->Ls - 0.7 * us), &c1);
            bp = wmean(d, m0 + (int64_t)(d->Ls + 1.0 * us), m0 + (int64_t)(d->Ls + 3.4 * us), &c2);
            fp = wmean(d, m0 - (int64_t)(1.5 * us), m0 - (int64_t)(0.4 * us), &c3);
        } else {
            tip = circ_mean(d, m0 + (int64_t)(0.7 * us), m0 + (int64_t)(d->Ls - 0.7 * us), &c1);
            bp = circ_mean(d, m0 + (int64_t)(d->Ls + 1.0 * us), m0 + (int64_t)(d->Ls + 3.4 * us), &c2);
            fp = circ_mean(d, m0 - (int64_t)(1.5 * us), m0 - (int64_t)(0.4 * us), &c3);
        }
        if (c1 > 10 && c2 > 8 && c3 > 4) {
            double gl = wrapdiff(d, tip - bp), gf = wrapdiff(d, tip - fp);
            int rf_new = 0;
            if (d->rf_seen && fabs(d->rf_dmhz) >= 0.6) {                // (a filter / LO change looked for: which level is this line's?)
                const double dl = d->rf_dmhz, dn = fabs(wrapdiff(d, tip - d->Sc - dl)), dold = fabs(wrapdiff(d, tip - d->Sc));
                if (dn < 0.3 * fabs(dl) && dold > 0.7 * fabs(dl) && gl > 0.9 && gl < 0.48 * d->wrap_mhz) { d->rf_cnt++; rf_new = 1; }
                else if (dold < 0.3 * fabs(dl)) { d->rf_cnt = 0; d->rf_old++; }
            }
            if (!rf_new && gl > 0.9 && gl < 0.48 * d->wrap_mhz && fabs(gf - gl) < 0.5 * gl) {
                if (!d->lev_init) {
                    double top = d->Ct * (double)d->unit_mhz + d->wrap_mhz / 2 - 0.6;
                    d->Sc = tip + d->wrap_mhz * floor((top - tip) / d->wrap_mhz + 0.5);
                    d->g = gl; d->lev_init = 1;
                } else {
                    double al = d->lev_good < 100 ? 0.1 : 0.01;
                    d->Sc += al * wrapdiff(d, tip - d->Sc); d->g += al * (gl - d->g);
                }
                if (d->lev_good < 1000000000) { d->lev_good++; } d->lev_bad = 0;   // (capped: 37.9 h of lock reached INT_MAX)
                if (d->lev_good >= 30) set_windows(d);
            } else d->lev_bad++;
        }
        int cl1, cl2;
        double S = wmean(d, m0 + (int64_t)(0.7 * us), m0 + (int64_t)(d->Ls - 0.7 * us), &cl1);
        double B = wmean(d, m0 + (int64_t)(d->Ls + 1.0 * us), m0 + (int64_t)(d->Ls + 3.4 * us), &cl2);
        if (cl1 > 10 && cl2 > 8) { d->S += 0.02f * ((float)S - d->S); d->B += 0.02f * ((float)B - d->B); }
        // 50% point of the sync's leading edge on the tracking signal: the picture is placed from this, so its
        // horizontal position does not depend on where the correlation template happens to sit
        if (d->lev_init) {
            const float mid = (float)(sc_line(d) - 0.5 * d->g);
            for (int64_t k = m0 - 6; k < m0 + 3; k++) {
                const ardsp_smp_t *p0 = &d->rb[R(k)], *p1 = &d->rb[R(k + 1)];
                if (!(p0->ok & p1->ok)) continue;
                if (ardsp_vt(p0) < mid && ardsp_vt(p1) >= mid) { edge_new = (double)k + (double)((mid - ardsp_vt(p0)) / (ardsp_vt(p1) - ardsp_vt(p0))); edge_new_ok = 1; break; }
            }
        }
        d->s_hsync++; d->misses = 0;
        d->err_sum += fabs(err); d->err_n++;
        if (d->dbg && d->err_n == 4000) {
            fprintf(stderr, "dbg: |err| %.2f smp, line %.3f us, sync %.2f MHz, 40IRE %.2f MHz, wrap %.2f, Ct %.2f Cv %.2f, lev %d/%d, %s\n",
                    d->err_sum / d->err_n, d->avg_line_us, d->Sc, d->g, d->wrap_mhz, d->Ct * (double)d->unit_mhz,
                    d->Cv * (double)d->unit_mhz, d->lev_good, d->lev_bad, d->pal ? "PAL" : "NTSC");
            if (d->tdump) { fprintf(stderr, "dbg: sync shape (video path, MHz, %.3f us/sample, sync starts at index %d):", 1e6 / d->fs, d->TPRE);
                for (int j = 0; j < d->TL; j++) { fprintf(stderr, " %.2f", d->Tv[j]); }
                fprintf(stderr, "\n"); }
            if (d->edge_n) {
                double em = d->edge_sum / d->edge_n;
                fprintf(stderr, "dbg: sync edge sits %.2f samples from the tracked line start, sd %.2f (%d lines)\n",
                        em, sqrt(fabs(d->edge_sq / d->edge_n - em * em)), d->edge_n);
            }
            if (d->tedge_n) fprintf(stderr, "dbg: template edge at %.2f samples (mean of %d)\n", d->tedge_sum / d->tedge_n, d->tedge_n);
            d->tedge_sum = 0; d->tedge_n = 0;
            d->edge_sum = 0; d->edge_n = 0; d->edge_sq = 0;
            d->err_sum = 0; d->err_n = 0;
        }
        if (d->lev_bad > 400) { d->le_exact = start; emit_line(d, d->line_start, (int64_t)start, 1); d->line_start = (int64_t)start; d->ls_exact = start; lose_lock(d, "levels"); return; }
    } else {
        start = d->next_sync;
        d->steady = 0;
        d->s_coast++;
        if (!invbi && d->pll_fast == 0) d->eq -= d->eq * (1.0f / 64.0f);   // (no sync pulse found: no edge either)
        if (++d->misses > 600) { d->le_exact = start; emit_line(d, d->line_start, (int64_t)start, 0); d->line_start = (int64_t)start; d->ls_exact = start; lose_lock(d, "no sync"); return; }
    }
    double vtip = 0, vgl = 0;
    const int vote0 = line_vote(d, (int64_t)floor(start + 0.5), &vtip, &vgl), vote = invbi ? -1 : vote0;
    if (vote0 >= 0) line_dc(d, vtip, vgl);                           // (after the vote: it took the lines before's offset; the vertical interval's too)
    d->hl_flags |= vote < 0 ? 32 : vote << 4;
    d->le_exact = start;
    emit_line(d, d->line_start, (int64_t)start, found);
    d->edge_cur = edge_new; d->edge_cur_ok = edge_new_ok;             // belongs to the line that starts now
    d->line_start = (int64_t)start; d->ls_exact = start;
    d->pub_ls = start; d->pub_fl = d->field_line; d->pub_tg = d->lexp_toggle;   // for the demodulator's zones (other thread)
    // Watchdog against a false lock. With the right levels about 9 lines in 10 show their sync pulse (the rest sit
    // in stream holes and tap freezes) and every field shows its equalising pulses. Locked onto the wrong thing,
    // with levels that fit it, neither holds: start again (the next attempt tries the next window).
    // Second watchdog: the sync edge itself. On a video signal it can be measured on practically every picture
    // line; locked onto noise, on almost none (the loop then falls back to the template every 270 lines, for
    // ever, each time 'finding' it because the template has adapted to the noise). Three windows of 1500
    // slow-loop lines in a row with under a quarter measurable: that is no picture.
    if (d->ne_lines >= 1500) {
        d->ne_bad = d->ne_ok * 4 < d->ne_lines ? d->ne_bad + 1 : 0;
        d->ne_lines = d->ne_ok = 0;
        if (d->ne_bad >= 3) { d->ne_bad = 0; lose_lock(d, "no sync edges"); return; }
    }
    if (d->lev_good < 60) d->wd_lines = d->wd_found = 0;             // (not while the levels are still being found)
    d->wd_lines++; d->wd_found += found;
    if (d->wd_lines >= 8192) {
        // ("No vertical pulses for 2.5 s" was a second reason; but when the receiver's tap freezes sit on the
        // equalising pulses for a while that is normal, the flywheel carries on, and restarting only made a glitch.
        // It counts now only together with a poor share of sync pulses.)
        const int weak = d->wd_found < 5700, novert = d->mp_ever && d->mp_age > 160000 && d->wd_found < 6600;
        d->wd_lines = d->wd_found = 0;
        if (weak || novert) { d->mp_ever = 0; d->mp_age = 1000000; lose_lock(d, weak ? "few sync pulses" : "no vertical pulses"); return; }
    }
    gap_coast(d, start);
    d->next_sync = start + d->line_len;
    d->track_at = (int64_t)(d->next_sync + 0.03 * d->line_len) + (d->TL - d->TPRE) + 4;
    if (vote >= 0) fade_vote(d, vote);
    // the log's line per acquisition: from the loss / retune / start to lock, first field, and a steady picture (loop
    // on the sync edge and vertical lock), in stream time
    if (d->ev_n0 >= 0 && d->ev_lock >= 0 && d->vlock && d->pll_fast == 0 && d->pll_age > 300) {
        fprintf(stderr, "ardsp: picture %.0f ms after the %s (lock %.0f ms, %llu fields before the steady one)" NL,
                (double)(d->n - d->ev_n0) / d->fs * 1e3, d->ev_why ? d->ev_why : "?", d->ev_lock, (unsigned long long)(d->fields - d->ev_f0));
        d->ev_n0 = -1;
    }
}

// Fade flywheel. A hand over the antenna, a turn of the quad, a fade of a second or two: the carrier is gone and the
// stream is noise at the same level (the gain control holds it). Before, the tracker kept "finding" sync pulses in the
// noise for up to half a second, its levels and template followed the noise, and when the carrier came back the lock
// was lost and acquired from cold: 0.3 - 0.5 s more without a picture. But the camera's line and field timing run on
// through the fade (its crystal), so here the tracker does what an analog set's flywheel does: it notices within ~32
// lines that the sync pulses are gone where the lock says they are (line_vote: tip and back porch at the lock's
// levels; on noise ~5 % of the lines pass, on a picture down to 5 dB of C/N 40 % or more), puts the levels and the
// template back to those of the last good stretch, and coasts: lines and fields go on at the camera's rate (the
// screen shows the noise on that raster, the snow; with the fade hold set, the last picture), nothing is learned from
// the noise, and no lock-loss counter runs. It comes back on the first line where the pulses are there again (16 of
// the last 32 lines at the predicted place), with the vertical and colour lock it had: the picture is back within a
// millisecond or two of the carrier. Meanwhile the acquisition's own test runs on the stream (a fold every 57
// lines, the same test as from cold): a picture at another place in the line (another transmitter, or the same one
// switched off and on) is taken at once. After ARDSP_FADEMS (default 5000) ms the lock is given up. The receiver
// reports no lock while it coasts (NO SIGNAL as usual). ARDSP_FADE=0: off (as before).
static int popc32(uint32_t x) { int n = 0; while (x) { x &= x - 1; n++; } return n; }
static void fade_snap(ardsp_t *d, int save) {
    if (save) {
        d->fsnap.Sc = d->Sc; d->fsnap.g = d->g; d->fsnap.line_len = d->line_len; d->fsnap.toff = d->toff; d->fsnap.tedge = d->tedge;
        d->fsnap.tip_avg = d->tip_avg; d->fsnap.ldc = d->ldc; d->fsnap.S = d->S; d->fsnap.B = d->B; d->fsnap.cref = d->cref; d->fsnap.TL = d->TL; d->fsnap.TPRE = d->TPRE;
        memcpy(d->fsnap.T, d->T, sizeof(float) * (size_t)d->TL); d->fsnap.ok = 1;
    } else if (d->fsnap.ok && d->fsnap.TL == d->TL && d->fsnap.TPRE == d->TPRE) {
        d->Sc = d->fsnap.Sc; d->g = d->fsnap.g; d->line_len = d->fsnap.line_len; d->toff = d->fsnap.toff; d->tedge = d->fsnap.tedge;
        d->tip_avg = d->fsnap.tip_avg; d->ldc = d->fsnap.ldc; d->S = d->fsnap.S; d->B = d->fsnap.B; d->cref = d->fsnap.cref;
        memcpy(d->T, d->fsnap.T, sizeof(float) * (size_t)d->TL); d->hump_ok = 0;
    }
}
// (tracking, every line with a vote): the last 32 lines' votes; a good stretch is kept, a dead one starts the fade
// Is the signal gone (or as good as)? A fade is the carrier lost: the stream is noise, or nothing at all. Without that,
// sync pulses missing where the lock has them are the tracker's own trouble on a strong signal (a transmitter whose
// line wanders in level, a camera with odd edges: the tester's whoops, 2026-12-04, C/N 25 - 33 dB, a "fade" every
// ~25 ms, each holding the picture and some ending in a lock given up because the flywheel had drifted), and the loop
// is left to find the edge again as before the fade flywheel. So a fade starts only while the last frame's C/N
// estimate (rip_fr: its amplitude ripple, a frame is ~250 us) or the running one is below ARDSP_FADECN (16) dB, or the
// last frame had too few samples to tell (nothing received). ARDSP_FADECN=0: on any signal (as before).
static int fade_signal_gone(const ardsp_t *d) {
    const float r = d->rip_fr;
    return r < 0 || r > d->fade_rip || d->ripple > d->fade_rip;
}
static void fade_vote(ardsp_t *d, int v) {
    d->fd_hist = d->fd_hist << 1 | (uint32_t)(v != 0);
    d->sq += ((float)(v != 0) - d->sq) * (1.0f / 64.0f); d->sq_n++;
    if (d->fd_n < 32) d->fd_n++;
    if (d->fd_n < 32 || !d->fade_on) return;
    const int pc = popc32(d->fd_hist);
    if (pc >= 24) {                                                  // a good stretch: what to go back to
        if (!(d->s_lines & 31)) fade_snap(d, 1);
        d->fd_good = 1;
    } else if (pc <= 6 && d->fd_good && d->lev_good >= 30 && fade_signal_gone(d)) {
        d->fade = 1; d->fade_n0 = d->n; d->fd_acq_from = d->n; d->s_fades++; d->fd_oth = 0;
        fade_snap(d, 0);
        if (d->dbg) fprintf(stderr, "dbg: fade: no sync pulses at line %llu, coasting" NL, (unsigned long long)d->s_lines);
    }
}
static void acquire(ardsp_t *d);
static void fade_back(ardsp_t *d, const char *how) {
    d->fade = 0; d->s_fade_back++; d->fd_oth = 0;
    d->misses = 0; d->lev_bad = 0; d->ne_lines = d->ne_ok = d->ne_bad = 0; d->wd_lines = d->wd_found = 0;
    d->pll_noedge = 0; d->pll_big = 0; d->steady = 0; d->tmpl_e = 0; d->fd_hist = ~0u; d->fd_n = 32;
    fprintf(stderr, "ardsp: fade of %.0f ms bridged (%s; lock, fields and colour kept)" NL, (double)(d->n - d->fade_n0) / d->fs * 1e3, how);
}
static void track_fade(ardsp_t *d) {
    const double start = d->next_sync;                               // the flywheel: the line where the lock says
    const int invbi = d->vlock && (d->field_line < 22 || d->field_line > (d->pal ? 306 : 256));
    const int v = invbi ? -1 : line_vote(d, (int64_t)floor(start + 0.5), NULL, NULL);
    d->s_coast++;
    d->hl_flags = 64 | (v < 0 ? 32 : v << 4);
    d->le_exact = start;
    emit_line(d, d->line_start, (int64_t)start, 0);
    d->line_start = (int64_t)start; d->ls_exact = start;
    d->pub_ls = start; d->pub_fl = d->field_line; d->pub_tg = d->lexp_toggle;
    gap_coast(d, start);
    d->next_sync = start + d->line_len;
    d->track_at = (int64_t)(d->next_sync + 0.03 * d->line_len) + (d->TL - d->TPRE) + 4;
    if (v >= 0) { d->fd_hist = d->fd_hist << 1 | (uint32_t)v; d->sq += ((float)v - d->sq) * (1.0f / 64.0f); d->sq_n++; }
    if (popc32(d->fd_hist) >= 16) { fade_back(d, "pulses back in place"); return; }
    if (d->n - d->fade_n0 > d->fade_max) { d->fade = 0; lose_lock(d, "fade too long"); return; }
    // the acquisition's test on the last 57 lines (in place: only a pass changes anything)
    if (d->n - d->fd_acq_from >= (int64_t)((NFOLD + 1) * 64.1e-6 * d->fs)) {
        d->acq_from = d->fd_acq_from; d->fd_acq_from = d->n;
        acquire(d);                                                  // (in a fade: see there)
    }
}

// (the end of a fade by the acquisition test: the loop back onto the pulse the fold found dp samples before the flywheel's
// place (dp < 0: after). ARDSP_FADEPULL 2 (default): the flywheel moved by dp, when over 0.5 us (the fold puts a tracked pulse within 2 - 3
// samples, at 7 dB of C/N too); 1: the template's fast loop from where it is (150 lines); 3: both. Replays at 4 - 7 dB, 30
// noise runs a step: losses 1 + 4 + 2 + 3 (1) against 0 (2) in narrow; 3: 4 and the picture flag 1 - 2 % lower.)
static void fade_pull(ardsp_t *d, double dp, double us) {
    if ((d->fd_pull & 2) && fabs(dp) > 0.5 * us) { d->next_sync -= dp; d->track_at = (int64_t)(d->next_sync + 0.03 * d->line_len) + (d->TL - d->TPRE) + 4; }
    if (d->fd_pull & 1) { d->pll_fast = 150; d->pll_big = 0; }
    d->s_fd_pull++;
}
// Fold NFOLD lines at the NTSC and PAL periods, take the stronger; the blanking interval (~9.5 us, the
// highest stretch of every line) locates the sync, the 4.7 us maximum inside it is the sync pulse.
static void acquire(ardsp_t *d) {
    int64_t a = d->acq_from;
    if (d->n - a > RING - ARDSP_RING_AHEAD - 64) a = d->n - (RING - ARDSP_RING_AHEAD - 64);
    static float prof[2][1200]; static int cnt[2][1200];
    // (ext: the fold made longer than NFOLD lines, when the one before found its span mostly without samples: below)
    const double ext = d->acq_xfrom == d->acq_from && d->acq_ext > 1 ? d->acq_ext : 1; int64_t fend = a;
    double us = 1e-6 * d->fs, bestsd = -1; int bs = 0;
    // the standards to try: both, or only the one set by hand (ardsp_set_standard)
    const int st0 = d->std_force ? d->std_force - 1 : 0, st1 = d->std_force ? d->std_force - 1 : 1;
    for (int st = st0; st <= st1; st++) {
        // The fold. The bin is exactly (int)fmod(k - a, L) as before (fmod per sample, twice, was most of an attempt's
        // 2.3 ms): the remainder r = x - q L of a whole x is a multiple of L's last bit below 1024, so every such
        // number is exact in a double; for the first sample of folded line q, fma gives it with one rounding of an
        // exact value = exactly (0 <= r0 < 1), and the samples after it in that line have r0 + 1, r0 + 2, ...
        // exactly, as long as that is below L: bins 0, 1, 2, ... for ceil(L - r0) samples. Same bins, same order of
        // the sums.
        const double L = (st ? 64.0 : 63.556) * us; const int Li = (int)L;
        if (Li >= 1200) return;
        memset(prof[st], 0, sizeof prof[st]); memset(cnt[st], 0, sizeof cnt[st]);
        int64_t end = a + (int64_t)(NFOLD * L * ext);
        if (end > d->n) end = d->n;
        if (st == st0) fend = end;
        float *const pf = prof[st]; int *const pc = cnt[st];
        int64_t x0 = 0; const int64_t xe = end - a;
        for (double q = 0; x0 < xe; q += 1) {
            const double r0 = fma(-q, L, (double)x0), t = L - r0;   // (t: exact, both are multiples of that bit)
            int n = (int)t; if ((double)n < t) n++;                  // the m with r0 + m < L
            if (x0 + n > xe) n = (int)(xe - x0);
            const int b0 = (int)r0;                                  // (0)
            for (int m = 0; m < n; ) {                               // (in pieces that do not cross the ring's end)
                const int r = R(a + x0 + m), seg = n - m < RING - r ? n - m : RING - r;
                const ardsp_smp_t *const p = d->rb + r;
                int j = 0;
#ifdef TRK_NEON
                {   // (the bins up to Li - 1, unclamped)
                    const int nn = Li - (b0 + m) < seg ? Li - (b0 + m) : seg;
                    if (nn >= 4) j = trk_fold(p, nn & ~3, pf + b0 + m, pc + b0 + m);
                }
#endif
                for (; j < seg; j++) {
                    if (!p[j].ok) continue;
                    const int bin = b0 + m + j < Li ? b0 + m + j : Li - 1;
                    pf[bin] += ardsp_vt(&p[j]); pc[bin]++;
                }
                m += seg;
            }
            x0 += n;
        }
    }
    {   // A fold whose span is mostly without samples of its own: frames the decoder dropped (an overloaded reader
        // drops whole frames; the plan fills their time with empty samples) or holes. Each bin's mean then comes from
        // a few samples, the folded line is that much noisier, and on snow its best 4.7 us window passed the sync
        // test now and then (DMA-N with 77 % of the frames dropped: tip - mean 0.49 MHz typical against 0.24, a pass in
        // ~200 attempts; the low-C/N sync acquisition then held the lock: LOCK on snow in 20 - 60 % of the seconds,
        // live and offline with RX_DMADROP). The fold is made longer instead, to about the samples of a full one (at
        // most 3.4 times: the ring's history), and the test waits for it. Not when 70 % of the span has samples (the
        // CPU path's capture pauses, sweep holes): unchanged there. ARDSP_ACQFULL=0: as before.
        static int acqfull = -1; if (acqfull < 0) acqfull = getenv("ARDSP_ACQFULL") ? atoi(getenv("ARDSP_ACQFULL")) != 0 : 1;
        const double Lw = (st0 ? 64.0 : 63.556) * us, want = NFOLD * Lw; double nr = 0;
        for (int i = 0; i < (int)Lw; i++) nr += cnt[st0][i];
        if (acqfull && nr < 0.7 * want && ext < 3.4 && fend > a) {
            double e2 = nr >= 1 ? ext * want / nr : 3.4; if (e2 > 3.4) e2 = 3.4;
            if (e2 > 1.1 * ext) {
                d->acq_xfrom = d->acq_from; d->acq_ext = e2; d->acq_wait = a + (int64_t)(NFOLD * 64.0 * us * e2) + 1;
                return;                                              // (no attempt: acq_from stays, the fold longer next time)
            }
        }
    }
    for (int st = st0; st <= st1; st++) {
        double L = (st ? 64.0 : 63.556) * us; int Li = (int)L;
        double m = 0, m2 = 0; int nb = 0;
        for (int i = 0; i < Li; i++) if (cnt[st][i]) { prof[st][i] /= cnt[st][i]; m += prof[st][i]; m2 += prof[st][i] * prof[st][i]; nb++; }
        if (nb < Li * 0.6) { d->acq_from = d->n; return; }
        // Places of the folded line without a sample (line-synchronous capture pauses at the same place in every line,
        // 2.2 - 5 us after the sync edge) are filled in from the bins either side. Left at 0 MHz they ranked by that
        // value: below the sync tip while it lies above 0 MHz, but above it when a dark picture moves the carrier
        // down (sync -0.23 MHz with the lens covered): the 4.7 us window then took the pause for the sync pulse, the
        // template sat 2 - 3 us late, the levels were never found and every lock was lost again (rec_dark.bin of
        // 2026-12-03: 74 % hsync, no levels; filled: 98 %, levels from line 1000).
        if (nb < Li) {
            int i0 = 0; while (!cnt[st][i0]) i0++;
            for (int k = 1; k < Li; k++) {
                if (cnt[st][(i0 + k) % Li]) continue;
                int e = k; while (!cnt[st][(i0 + e) % Li]) e++;               // bins k .. e - 1 are empty, e has data
                const float va = prof[st][(i0 + k - 1) % Li], vb = prof[st][(i0 + e) % Li];
                for (int q = k; q < e; q++) prof[st][(i0 + q) % Li] = va + (vb - va) * (float)(q - k + 1) / (float)(e - k + 1);
                k = e;
            }
        }
        double sd = sqrt(m2 / nb - (m / nb) * (m / nb));
        if (sd > bestsd) { bestsd = sd; bs = st; }
    }
    double L = (bs ? 64.0 : 63.556) * us; int Li = (int)L;
    float *P = prof[bs];
    // (the folded line three times in a row: the window sums below without a modulo per term, same terms, same order)
    static float P3[3 * 1200];
    for (int i = 0; i < Li; i++) P3[i] = P3[Li + i] = P3[2 * Li + i] = P[i];
    const float *const PX = P3 + Li;                                 // PX[i] = P[i mod Li] for -Li <= i < 2 Li
    int w = (int)(9.5 * us), bi = 0; double bm = -1e30;
    for (int i = 0; i < Li; i++) { double s = 0; for (int j = 0; j < w; j++) s += PX[i + j]; if (s > bm) { bm = s; bi = i; } }
    int ws = (int)d->Ls, si = bi; bm = -1e30;
    for (int i = bi - (int)us; i <= bi + w - ws + (int)us; i++) {
        double s = 0; for (int j = 0; j < ws; j++) s += PX[i + j];
        if (s > bm) { bm = s; si = i; }
    }
    // Is there a sync pulse at all? Folded noise is flat (its best 4.7 us window stands 0.1 - 0.2 MHz above the
    // mean); a video signal's sync tip stands 1.7 MHz (black picture) to 4 MHz above the line's mean. Without it
    // this is not video: no lock (the screen shows the free-running snow meanwhile), look again, and after a
    // few tries let the level window be chosen afresh.
    {
        // Only bins with samples of their own count here, and not those within ACQ_EDGE bins of a pause (the
        // line-synchronous capture's pause, empty in every folded line). The pause is filled in above for the window
        // search and the template, from the bins either side; but on noise the samples just before and after a pause
        // are not noise-like: they stand up to +5 MHz off the mean, the same way in every line, for a fold or two
        // (the box's snow, VTX off, 2026-12-04: sessions/2026-12-04/snowlock). Filled in between two such bins, the
        // 2.7 us pause became a "sync pulse" 2 - 3 MHz high that passed this test; the lock then told the radio its line
        // timing, which keeps the pauses on that lattice for good, and so on: LOCK on snow in 55 - 74 % of the seconds.
        // (The low-C/N sync acquisition held each false lock long enough, at the fold's line period, to keep the lattice
        // in place; with it off the pauses drifted through the fold and the box showed 1.3 %.) On a picture the pause
        // starts 2.2 us after the sync edge, so the tip's first 1.8 us and the porches still count. Without a pause in
        // the fold (no line-synchronous capture, or none yet) every bin counts: the test is the same as before.
        // ARDSP_ACQREAL=0: as before (every bin, the pause's too).
        static int acqreal = -1; if (acqreal < 0) acqreal = getenv("ARDSP_ACQREAL") ? atoi(getenv("ARDSP_ACQREAL")) != 0 : 1;
        enum { ACQ_EDGE = 3 };
        static uint8_t real[1200];
        for (int i = 0; i < Li; i++) real[i] = 1;
        if (acqreal) for (int i = 0; i < Li; i++) if (!cnt[bs][i]) for (int k = -ACQ_EDGE; k <= ACQ_EDGE; k++) real[((i + k) % Li + Li) % Li] = 0;
        double all = 0, tip = 0; int na = 0, nt = 0;
        for (int i = 0; i < Li; i++) if (real[i]) { all += P[i]; na++; }
        for (int j = 0; j < ws; j++) { const int i = ((si + j) % Li + Li) % Li; if (real[i]) { tip += P[i]; nt++; } }
        all /= na ? na : 1; tip /= nt ? nt : 1;
        // (the whole blanking interval must stand out too, 9.5 us wide: a short artefact that repeats at the line
        // rate - the capture's own pauses do - is not a sync pulse)
        double blank = 0; int nk = 0; for (int j = 0; j < w; j++) { const int i = (bi + j) % Li; if (real[i]) { blank += P[i]; nk++; } }
        blank /= nk ? nk : 1;
        static int acqmin_set, acqdump; static double acqmin; if (!acqmin_set) { acqmin = getenv("ARDSP_ACQMIN") ? atof(getenv("ARDSP_ACQMIN")) : 1.5; acqdump = getenv("ARDSP_ACQDUMP") != NULL; acqmin_set = 1; }   // (read once: an attempt every 3.7 ms on noise)
        const int nopulse = tip - all < acqmin || blank - all < 0.8 || nt * 4 < ws || nk * 4 < w;
        if (acqdump) {                                               // ARDSP_ACQDUMP: every attempt's folded line (MHz; * = no sample of its own)
            fprintf(stderr, "acq fold: pass %d pal %d tip %d blank %d tip-mean %.2f blank-mean %.2f bins %d/%d %d/%d at %lld:", !nopulse, bs, si, bi, tip - all, blank - all, nt, ws, nk, w, (long long)a);
            for (int i = 0; i < Li; i++) fprintf(stderr, " %.2f%s", P[i], cnt[bs][i] ? "" : "*");
            fprintf(stderr, "\n");
        }
        if (nopulse && d->fade) return;                             // (a fade's test: nothing found, coast on)
        if (nopulse) {   // (1.0 / 0.6 still let the leak of a transmitter 180 MHz away lock now and then: a picture far below the FM threshold)
            if (d->dbg && d->acq_fail == 0) fprintf(stderr, "dbg: no sync pulse in the folded line (%.2f MHz above the mean): not video\n", tip - all);
            if (++d->acq_fail >= 8) { d->acq_fail = 0; d->state = ST_BOOT; d->bc = d->bs = 0; d->bn = 0; d->boot_try++; }
            else d->acq_from = d->n;
            return;
        }
        d->acq_fail = 0;
    }
    if (d->fade) {
        // A pulse in a fade: where the flywheel says (the same transmitter back: the fade ends, nothing else changes) or
        // somewhere else (another one, or the same one restarted: acquired as from cold). (The fold's best 4.7 us window
        // starts up to ~1 us after the tracked sync edge, and its line is the nominal one: 2 us either way is "here".)
        double dp = fmod(d->next_sync - (double)a, L) - (double)si; dp -= L * floor(dp / L + 0.5);
        if (bs == d->pal && fabs(dp) <= 2.0 * us) {
            if (d->dbg) fprintf(stderr, "dbg: fade: the pulse %.1f samples from the flywheel's, %.0f ms after the filter change" NL, dp, (double)(d->n - d->rf_at_n) / d->fs * 1e3);
            fade_back(d, "acquisition test");
            // Within a second of a filter change: the line loop pulls in on the template (pll_fast), from where the pulse
            // is now. (Box 2026-12-04: after narrow -> wide the votes failed line after line, the fade ended by this test
            // 20 - 30 times in a row, the loop never caught up on the edge: a lock lost or AUTO back to narrow. ARDSP_RFPULL=0:
            // off, 1: only here, 2 (default): at every filter change too, rf_apply. Box, narrow <-> wide every 1.5 s at a good
            // signal, 14 - 15 changes: 0 / 1 / 2 = lock lost 23 / 17 / 3, fades 344 / 42 / 10; HDMI frames disturbed 148 / - / 92)
            if (d->rf_pull && d->n - d->rf_at_n < (int64_t)d->fs) { d->pll_fast = 150; d->pll_age = 0; d->pll_big = 0; }
            // Otherwise too (ARDSP_FADEPULL, 2 = the default; 0: as before; see fade_pull): a fade on a signal that is still
            // there is the loop gone off its sync pulses, not the carrier gone. At low C/N the loop can sit 1 - 2 us off the
            // edge (a reading over 2.5 samples is not followed, only counted, and a run of them falls back to the template
            // only after 60 net); its votes then fail at the flywheel's place, the fade starts, and the fold finds the pulse
            // 9 - 17 samples away (nearly all such fades in the noisy replays; with the loop in place the same fold says
            // 0 +- 2, at 7 dB of C/N 0 +- 3). The fade's end restarted the counters, the loop stayed off, the next fade
            // came within ~80 lines, and so on until the fold put the pulse past 2 us: "another signal", a lock lost and
            // acquired afresh (all the losses at 4 - 7 dB of C/N in the DMA narrow and wide replays). Now the flywheel is
            // put where the fold found the pulse. Only in a fade, and a fade starts only below ARDSP_FADECN (16 dB).
            else if (d->fd_pull) fade_pull(d, dp, us);
            return;
        }
        // A pulse elsewhere but near (ARDSP_FADECONF, 2 = the default; 0: acquired afresh at once, as before): looked at
        // again on the next test (~57 lines on, ~3.6 ms). Found there again within 1.5 us, within 6 us of the flywheel's
        // place and the same standard, it is the same signal with the flywheel slipped (the loop jumped on a noisy edge
        // reading; replays at 5 - 7 dB 17 - 23 samples off, the box at AA_DMA_NOISE 22 up to 30 - 40 (4 - 5 us), the
        // second look up to 10 samples on from the first): the flywheel moved there, lock, fields and colour
        // kept. Further off, or the other standard: another signal, acquired afresh at once as before - a signal back
        // after a drop, a channel change, must lock as fast as ever (3: those looked at again too: P2 rp.bin, drop
        // 300:20, the picture 215 - 482 ms after the drop became 582 ms or none; 1: everything looked at again, then afresh).
        const int near = bs == d->pal && fabs(dp) <= 6.0 * us;
        if (d->fd_conf && (near || d->fd_conf != 2)) {
            double dd = dp - d->fd_oth_dp; dd -= L * floor(dd / L + 0.5);
            if (!d->fd_oth || fabs(dd) > 1.5 * us) {
                d->fd_oth = 1; d->fd_oth_dp = dp; d->s_fd_oth++;
                if (d->dbg) fprintf(stderr, "dbg: fade: a sync pulse %.1f samples from the flywheel's (%s): look again" NL, dp, bs ? "PAL" : "NTSC");
                return;
            }
            if (d->fd_conf >= 2 && near) {
                if (d->dbg) fprintf(stderr, "dbg: fade: the pulse %.1f samples from the flywheel's twice: the flywheel moved there" NL, dp);
                fade_back(d, "acquisition test, moved");
                fade_pull(d, dp, us);
                return;
            }
        }
        fprintf(stderr, "ardsp: fade: a sync pulse %.1f samples from the flywheel's (%s): acquired afresh" NL, dp, bs ? "PAL" : "NTSC");
        d->fade = 0; lose_lock(d, "another signal");
    }
    // Stale level window (ARDSP_BOOTCHK=1, off by default: not yet tried with a live signal). The window centre comes
    // from the boot statistics; when they were taken before this signal was there (noise before it, or the old
    // channel: after a retune the radio takes the new frequency only at its next measurement step, up to a field
    // later), it is anywhere, and a window in the wrong place still passes the test above, then holds a lock without
    // levels or sync edges until a watchdog gives up (offline, noise then a picture: 0.2 - 0.9 s and more instead of
    // 0.06 s). So: the circular mean of this attempt's samples against the boot's; far apart: boot afresh, now on
    // this signal (about 30 ms), once - the attempt after that is taken as it comes.
    if (d->bootchk && !d->bootchk_done) {
        // (compared as numbers, not round the circle: the window is placed from the boot's value as it is, and one
        // a whole wrap away does not work - 5.35 MHz where -3.35 locks at once)
        int c; const double mu = circ_mean(d, a, a + (int64_t)(NFOLD * L) < d->n ? a + (int64_t)(NFOLD * L) : d->n, &c), dm = mu - d->boot_mu;
        if (d->dbg) fprintf(stderr, "dbg: boot check: mean of the attempt %.2f MHz, of the boot %.2f MHz (%+.2f)%s\n", mu, d->boot_mu, dm, fabs(dm) > d->bootchk_mhz ? ": stale, boot afresh" : "");
        if (c > 1000 && fabs(dm) > d->bootchk_mhz) {
            d->bootchk_done = 1; d->state = ST_BOOT; d->bc = d->bs = 0; d->bn = 0; d->boot_try = 0;
            return;
        }
    }
    d->bootchk_done = 0;
    d->pal = bs;                       // (only now: a failed attempt on noise set it at random, and the status said PAL)
    {   // The PAL / NTSC switch by measured line length starts from this choice (ARDSP_STDRESET, 1 = the default; 0 =
        // as before: the average of the lock before - another channel or another camera - carried over and could undo
        // the choice: 3 fields of the old standard after every lock loss or channel change, field report 2026-11-29).
        static int stdreset = -1;
        if (stdreset < 0) stdreset = getenv("ARDSP_STDRESET") ? atoi(getenv("ARDSP_STDRESET")) != 0 : 1;
        if (stdreset && d->avg_n > 0) { d->avg_line_us = bs ? 64.0 : 63.5556; d->avg_n = 0; }
    }
    // (A template of just porches and pulse would not see the picture's edges, which pull the measured position
    // by a few tenths of a sample; tried, but it does not hold its place: ARDSP_TPRE=1.4 ARDSP_TLEN=10.4.)
    {
        double pre = getenv("ARDSP_TPRE") ? atof(getenv("ARDSP_TPRE")) : 5.0, len = getenv("ARDSP_TLEN") ? atof(getenv("ARDSP_TLEN")) : 18.0;
        d->TPRE = (int)(pre * us); d->TL = (int)(len * us); if (d->TL > TMAX) d->TL = TMAX; d->hump_ok = 0;
    }
    double m = 0;
    for (int j = 0; j < d->TL; j++) m += P[((si - d->TPRE + j) % Li + Li) % Li];
    m /= d->TL;
    d->hump_ok = 0;
    for (int j = 0; j < d->TL; j++) d->T[j] = P[((si - d->TPRE + j) % Li + Li) % Li] - (float)m;
    d->cref = 0; d->line_len = L;
    double first = a + si, kk = floor((d->n - first) / L) - 1;
    d->line_start = (int64_t)(first + kk * L); d->ls_exact = first + kk * L;
    d->next_sync = first + (kk + 1) * L;
    if (d->ev_n0 >= 0 && d->ev_lock < 0) { d->ev_lock = (double)(d->n - d->ev_n0) / d->fs * 1e3; d->ev_f0 = d->fields; }
    d->sq = 0.75f; d->eq = 0.75f;                                   // (sync quality: a fresh lock starts as fair)
    d->ldc = 0; d->ldc_n = 0;
    d->state = ST_TRACK; d->misses = 0; d->lev_bad = 0; d->pll_fast = 300; d->pll_big = 0; d->pll_age = 0; d->toff = 0; d->tmpl_e = 0;
    d->ne_lines = d->ne_ok = d->ne_bad = 0;
    d->track_at = (int64_t)(d->next_sync + 0.03 * d->line_len) + (d->TL - d->TPRE) + 4;
    int c1;
    d->S = (float)wmean(d, d->line_start, d->line_start + ws, &c1);
    d->B = d->S - 2.0f;
    if (d->dbg) fprintf(stderr, "dbg: acquired %s (fold sd %.3f), sync at %d/%d\n", bs ? "PAL" : "NTSC", bestsd, si, Li);
}

// the level window's start-up statistics: one sample into the circular mean (every 4th sample, see step())
static inline void boot_add(ardsp_t *d, const ardsp_smp_t *p) { double ph = 2 * M_PI * ardsp_vt(p) / d->wrap_mhz; d->bc += cos(ph); d->bs += sin(ph); d->bn++; }
// one sample further (index n is in the ring): the state machine
static inline void step(ardsp_t *d, int64_t n) {
    switch (d->state) {
    case ST_BOOT: {
        // rough window: centre on the circular mean of everything, shifted so the sync end is safe
        const ardsp_smp_t *p = &d->rb[R(n)];
        if (p->ok && (n & 3) == 0) boot_add(d, p);
        if (d->bn >= 30000) {
            static const double off[4] = {1.5, 0.5, 2.5, -0.5};
            double mu = atan2(d->bs, d->bc) / (2 * M_PI) * d->wrap_mhz;
            d->boot_mu = mu;
            int32_t c = (int32_t)lrint((mu + off[d->boot_try & 3]) / d->unit_mhz);
            d->Ct = c; d->Cv = c;
            if (d->dbg) fprintf(stderr, "dbg: boot %d: mean %.2f MHz, window centre %.2f\n", d->boot_try, mu, mu + off[d->boot_try & 3]);
            d->state = ST_SETTLE; d->settle_until = n + 60000; d->n_boot++;
        }
        break; }
    case ST_SETTLE:
        if (n >= d->settle_until) { d->state = ST_ACQ; d->acq_from = n; }
        break;
    case ST_ACQ:
        if (n >= d->acq_from + (int64_t)((NFOLD + 1) * 64.1e-6 * d->fs) && (d->acq_xfrom != d->acq_from || n >= d->acq_wait)) {
            if (d->prof) { int64_t t0 = prof_ns(); acquire(d); d->p_acq += prof_ns() - t0; d->n_acq++; d->n_acqfail += d->state != ST_TRACK; } else acquire(d);
        }
        break;
    case ST_TRACK:
        if (n >= (int64_t)(d->next_sync + 0.03 * d->line_len) + (d->TL - d->TPRE) + 4) {
            if (d->prof) { int64_t t0 = prof_ns(); track(d); d->p_track += prof_ns() - t0; } else track(d);
        }
        break;
    }
}
// single samples (legacy streams): blocks of 4096 are made on the way
static inline void push(ardsp_t *d, float vt, float vv, float cu, float cv, int ok) {
    int64_t n = d->n++;
    int r = R(n);
    if (n >= d->pb_end) { d->pb_end = n + 4096; d->pb_c = 0; }
    d->pb_c += (unsigned)(ok != 0);
    smp_put4(&d->rb[r], vt, vv, cu, cv); d->rb[r].ok = (uint16_t)(ok != 0);
    d->rb[r].pc = (uint16_t)d->pb_c;
    d->w_n = d->n;
    step(d, n);
}

const uint8_t *ardsp_field_chroma(const ardsp_t *d) { return &d->fieldc[0][0]; }

int64_t ardsp_ring_reserve(ardsp_t *d, int n) { int64_t s = d->w_n; d->w_n += n; return s; }
ardsp_smp_t *ardsp_ring_ptr(ardsp_t *d, int64_t start) { return d->rb + R(start); }
void ardsp_ring_fill_empty(ardsp_t *d, int64_t start, int n) {
    memset(d->rb + R(start), 0, sizeof(ardsp_smp_t) * (size_t)n);     // (the ring has RTAIL spare samples after its end)
    ardsp_ring_commit(d, start, n);
}
void ardsp_retune(ardsp_t *d) { d->retune_req = 1; }
void ardsp_set_rxfilter(ardsp_t *d, int narrow, double lo_shift_mhz) { ardsp_set_rxfilter_at(d, narrow, lo_shift_mhz, 0); }
void ardsp_set_rxfilter_at(ardsp_t *d, int narrow, double lo_shift_mhz, int hole) {
    d->rf_hole_at = -1; d->rf_hole_want = hole > 0 ? hole : 0; d->rf_at_rd = 0; d->rf_line_want = 0;
    d->rf_narrow_req = narrow != 0; d->rf_dmhz = lo_shift_mhz;
    __atomic_add_fetch(&d->rf_gen, 1, __ATOMIC_SEQ_CST);
}
void ardsp_set_rxfilter_line(ardsp_t *d, int narrow, double lo_shift_mhz, int field_line) {
    d->rf_hole_at = -1; d->rf_hole_want = 0; d->rf_at_rd = 0; d->rf_line_want = field_line >= 0 ? field_line + 1 : 0;
    d->rf_narrow_req = narrow != 0; d->rf_dmhz = lo_shift_mhz;
    __atomic_add_fetch(&d->rf_gen, 1, __ATOMIC_SEQ_CST);
}
int ardsp_rxfilter_pending(const ardsp_t *d) { return __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE) != __atomic_load_n(&d->rf_done, __ATOMIC_ACQUIRE); }
// (tracker) the filter / LO change is in the samples from here on: every level, the window centres and the sync's
// references move with the LO (vt = LO - f); the line template is relative, the colour reference absolute time
static void rf_apply(ardsp_t *d) {
    const int gen = __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE);
    const double dl = d->rf_dmhz;
    __atomic_add_fetch(&d->rf_seq, 1, __ATOMIC_SEQ_CST);                 // (odd: the plan waits for the pair to be whole)
    d->Sc += dl; d->S += (float)dl; d->B += (float)dl; d->Bv += (float)dl; d->tip_avg += dl;
    d->fsnap.Sc += dl; d->fsnap.S += (float)dl; d->fsnap.B += (float)dl; d->fsnap.tip_avg += dl;   // (the fade's levels too)
    d->Ct += (int32_t)lrint(dl / d->unit_mhz); d->Cv += (int32_t)lrint(dl / d->unit_mhz);
    d->narrow = d->rf_narrow_req;
    __atomic_store_n(&d->rf_done, gen, __ATOMIC_RELEASE);                // (inside the odd stretch: the plan sees both or neither)
    __atomic_add_fetch(&d->rf_seq, 1, __ATOMIC_SEQ_CST);
    if (d->dbg) fprintf(stderr, "dbg: receive filter %s, LO %+.3f MHz, taken over at line %llu (field line %d, %d lines after the request, %d on the new level, %s)" NL,
                        d->narrow ? "narrow" : "wide", dl, (unsigned long long)d->s_lines, d->field_line, d->rf_lines, d->rf_cnt, d->rf_how ? d->rf_how : "?");
    d->rf_seen = 0; d->rf_moves++; d->rf_how = NULL; d->rf_at_n = d->n;
    if (d->rf_pull >= 2 && fabs(dl) >= 0.6 && d->state == ST_TRACK) { d->pll_fast = 150; d->pll_age = 0; d->pll_big = 0; }
    d->rf_hole_want = 0; d->rf_hole_at = -1; d->rf_line_want = 0;
}
// (tracker, once per line while a change is looked for) see ardsp_set_rxfilter
static void rf_step(ardsp_t *d) {
    d->rf_lines++;
    {   // the radio's step restarted with the new words at that hole: the line that starts after it has the new levels
        const int64_t h = d->rf_hole_at;
        if (h >= 0 && d->next_sync >= (double)h) { d->rf_how = d->rf_at_rd ? "where the new filter's reads start" : "at its sweep hole"; rf_apply(d); return; }
    }
    {   // (ardsp_set_rxfilter_line: the radio was written timed to a field line, without a hole: the levels move there)
        const int lw = d->rf_line_want;
        if (lw > 0 && d->vlock) {
            if (d->field_line == lw - 1) { d->rf_how = "at its field line"; rf_apply(d); return; }
            if (d->rf_lines <= 700) return;
        }
    }
    const int big = fabs(d->rf_dmhz) >= 0.6;
    if (d->vlock && d->field_line == 19) { d->rf_pass++; d->rf_old = 0; }
    if (big && d->rf_cnt >= 2) { d->rf_how = "on the levels"; rf_apply(d); return; }
    // (DMA wide with narrow AUTO: the plan finds the place in the reads themselves (frame_dma.inc, "A filter change's
    // place"); field line 19 is only a guess, which at a weak signal was wrong by up to a field: not taken there)
    const int rd_ = dmaw_on() && dma_nsw_on() && dma_swpos_on();
    if (!rd_ && d->vlock && d->rf_need > 0 && d->rf_pass >= d->rf_need && (!big || (d->field_line >= 24 && d->rf_old < 2))) { d->rf_how = "at field line 19"; rf_apply(d); return; }
    if (d->rf_lines > (big ? 800 : 300)) { d->rf_how = "after the longest wait"; rf_apply(d); }   // (no vertical lock, or never seen: a field or three)
}
void ardsp_set_nosignal(ardsp_t *d, int mode) { d->nosig_mode = mode; }
void ardsp_set_standard(ardsp_t *d, int mode) { d->std_req = mode == 1 || mode == 2 ? mode : 0; }
// Sharpness: the gain at 2 MHz of the workers' five-tap luma filter (its taps only: the workers' code is the same at
// every level; DC gain 1, a zero at the colour subcarrier): 0.70 / 0.78 / 0.85 (default) / 1.0 (flat), then peaking
// 1.15 / 1.3 / 1.45 / 1.6 (a step's overshoot 18 / 23 / 27 / 32 %; it lifts the noise with the detail). The tracking
// path (sync, levels) does not go through it.
void ardsp_set_sharpness(ardsp_t *d, int level) {
    static const double g[ARDSP_SHARP_LEVELS] = {0.70, 0.78, 0.85, 1.0, 1.15, 1.3, 1.45, 1.6};
    const double G = g[level < 0 ? 0 : level >= ARDSP_SHARP_LEVELS ? ARDSP_SHARP_LEVELS - 1 : level];
    // (DMA wide: the new taps' FIR is designed here, on the caller's thread, before the plan sees them: the plan thread
    // designing it at its next frame stalled it ~15 ms, ~60 frames dropped. Again after the switch, in case the taps
    // came out other than v3_calc_l5's: then it is found, or designed here and not by the plan.)
    if (dmaw_on()) { float o[3]; v3_calc_l5(G, o); dmaw_fir_warm(o[0], o[1], o[2], dmaw_lmode()); }
    (void)d; v3_set_l5(G);
    if (dmaw_on()) dmaw_fir_warm(v3_l5a, v3_l5b, v3_l5c, dmaw_lmode());
}
// Picture detail on DMA wide (dma_wide.inc dmaw_lshape): 0 the Sharpness setting's response as designed (the default),
// 1 least-squares taps with an exact subcarrier null (less dot crawl, a little more detail), 2 as 1 with the tracker's
// pixel-interpolation loss taken out (the Sharpness setting's response on the screen; mode 1 while the signal is weak);
// zero CPU (taps only); 5 the line comb (dma_wide.inc dmaw_cmb_t, cmb_line: the luma around the subcarrier from
// this line and the one before, mode 1 while the signal is weak; tracker CPU). The new taps are designed here, on the
// caller's thread, as for the sharpness. The standard path and DMA narrow do not use it.
void ardsp_set_dma_detail(ardsp_t *d, int mode) {
    mode = mode < 0 || mode > 5 ? 0 : mode;
    if (mode == 5 && dmaw_on()) {
        cmb_alloc(d);
        struct ardsp_cmb *const c = __atomic_load_n(&d->cmb, __ATOMIC_ACQUIRE);
        if (c && dmaw_lmode() != 5) {   // (back to mode 5: the comb ring's old values out (no work writes it while the mode is not 5))
            for (int i = 0; i < RING + RTAIL; i++) c->x[2 * i] = -32768;
            for (int i = 0; i < CMB_SL; i++) c->id[i] = ~0ull;
        }
    }
    if (dmaw_on() && v3_l5c != 0) dmaw_fir_warm(v3_l5a, v3_l5b, v3_l5c, mode);
    (void)dmaw_lmode(); __atomic_store_n(&dmaw_lmode_v, mode, __ATOMIC_RELEASE);
}
// DMA wide at the matched native rate (above dmaw_tnf): the native period in radio cycles (0: the tap's 22.4 MS/s).
// Before the stream starts (the plan and the workers read it without a lock). ARDSP_DMAW_TN=cycles: the same (replays).
void ardsp_set_dma_native(double tn) {
    if (tn > 15.0 && tn < 40.0) { dmaw_tnd = tn; dmaw_tnf = (float)tn; dmaw_fsd = 400.0 / tn; dmaw_fsf = (float)dmaw_fsd; dmaw_mt = 1; }
    else { dmaw_tnd = 125.0 / 7.0; dmaw_tnf = V3_NATIVE_CYC; dmaw_fsd = 22.4; dmaw_fsf = 22.4f; dmaw_mt = 0; }
}
double ardsp_dma_native(void) { return dmaw_mt ? dmaw_tnd : 0; }
// The colour gates' thresholds on DMA wide (dma_wide.inc dmaw_gate_set; lo / hi in hundredths): one at every level, or the weak
// signal's (default 20 / 35) and the strong one's (5 / 15) apart
void ardsp_set_dma_chroma_gate(ardsp_t *d, int lo, int hi) { (void)d; dmaw_gate_init(); dmaw_gate_set(0, (float)lo / 100.0f, (float)hi / 100.0f); dmaw_gate_set(1, (float)lo / 100.0f, (float)hi / 100.0f); }
void ardsp_set_dma_chroma_gates(ardsp_t *d, int lo, int hi, int slo, int shi) { (void)d; dmaw_gate_init(); dmaw_gate_set(0, (float)lo / 100.0f, (float)hi / 100.0f); dmaw_gate_set(1, (float)slo / 100.0f, (float)shi / 100.0f); }
void ardsp_set_noise_reduction(ardsp_t *d, int on) { d->tnr_on = on != 0; }
void ardsp_set_weak_assist(ardsp_t *d, int mode) { d->weak_assist = mode != 0; }
// The weak-signal decoder's parts from the menu (each -1: the built-in default; an ARDSP_RLEV / ARDSP_CR / ARDSP_LOWSYNC
// variable wins over the menu): rlev 0 off / 1 below ARDSP_RLEV_CN dB (ARDSP_RLEV=2); cr 0 the older click rule, with
// the weak-signal assist only / 1 the median rule (ARDSP_CR=3); lowsync 0 with the narrow filter only / 1 both
// filters. Each acts only below its C/N threshold: a strong picture is the same either way.
void ardsp_set_weak_decoder(ardsp_t *d, int rlev, int cr, int lowsync) {
    if (rlev >= 0 && !getenv("ARDSP_RLEV")) d->rlev = rlev ? 2 : 0;
    if (!getenv("ARDSP_CR")) d->ws_cr = cr < 0 ? -1 : cr ? 3 : 0;
    d->ws_lowsync = lowsync < 0 ? -1 : lowsync != 0;
}
void ardsp_set_fade_hold(ardsp_t *d, int ms) { d->hold_ms = ms < 0 ? 0 : ms > 5000 ? 5000 : ms; }
void ardsp_set_colour(ardsp_t *d, int on) { d->colour = on != 0; }
void ardsp_set_narrow_colour(ardsp_t *d, int on) { if (!getenv("ARDSP_NCOLOUR")) d->ncol = on != 0; }
void ardsp_set_picture(ardsp_t *d, const ardsp_picture_t *p) {
    d->pic_req = *p;                                                        // (taken over by the tracker at its next line)
    __atomic_add_fetch(&d->pic_gen_req, 1, __ATOMIC_RELEASE);
}
void ardsp_colour_info(const ardsp_t *d, ardsp_colour_t *ci) {
    const double lus = d->avg_line_us > 60 ? d->avg_line_us : 63.5556;
    ci->mode = d->pic.mode; ci->setup_ire = d->setup_ire;
    ci->locked = !d->legacy && d->bl_on && d->bl_A >= 0.5f * d->bur_amp && d->bur_amp >= 0.04f;
    ci->sc_hz = d->legacy ? 0 : d->bl_om / (2 * M_PI * lus * 1e-6);
    // burst amplitude in the colour path against half the sync height: the workers' high-pass has a gain of 1.234 at
    // 3.58 MHz and the product with the subcarrier halves a tone (PAL: 1.33 at 4.43 MHz is not exact; NTSC figure)
    // (DMA wide (w4cg: the last frame decoded was wide on the timeline): its colour band's gain at the subcarrier is 1.072, not 1.234 (the test pattern's 20 IRE burst
    // reads 0.509 MHz there against 0.589 on the CPU path, the colour bars' saturation the same on both: the burst
    // normalises the picture). With 1.234 the status line's cg read 0.88 on DMA wide against 0.96 on the standard
    // path for the same signal, a gap only in this figure.)
    ci->chroma_gain = d->g > 0.3 ? (d->legacy ? d->bur_amp : d->bl_A) / ((d->w4cg ? 1.072 : 1.234) * d->g / 4) : 0;
    ci->win0_us = d->legacy ? d->burst_us : d->bw0; ci->win1_us = d->legacy ? d->burst_us + 1.8 : d->bw1;
}
// Without a lock there are no line starts, so no picture lines come out and the screen would keep its last picture.
// What an analog receiver shows then is the demodulator's output on a free-running raster: black-and-white snow.
// Same here: lines of the nominal length cut from the sample stream wherever they fall, brightness straight from
// the demodulated frequency around the window's centre, no colour. (nosig_mode 1: black instead; 2: the last picture
// stays, as the fade hold below without its end. The raster runs on in every mode, so fields keep going out: the
// application's engine watchdog takes no field for 5 s as a stuck engine.)
static void freerun(ardsp_t *d, int64_t i) {
    const double L = 63.5556e-6 * d->fs;
    if (d->fr_next <= 0 || (double)i - d->fr_next > 4 * L || (double)i < d->fr_next - L) { d->fr_next = (double)i; d->fr_row = 0; }
    if ((double)i < d->fr_next + L) return;
    const int64_t tp0 = d->prof ? prof_ns() : 0;
    const int row = d->fr_row;
    uint8_t *px = d->field[row];
    // fade hold after a lost lock: the last picture stays for up to the hold time (the snow's raster runs on and its
    // fields go out, so the display keeps its rate), then the snow as usual
    const int hold = d->nosig_mode == 2 || (d->hold_ms > 0 && d->lost_n >= 0 && (double)(i - d->lost_n) < d->hold_ms * 1e-3 * d->fs);
    if (hold) { }
    else if (d->nosig_mode == 1) memset(px, 0, ARDSP_COLS);
    else {
        const double a0 = 9.0e-6 * d->fs, w = 52.6e-6 * d->fs;
        const int64_t base = (int64_t)(d->fr_next + a0);
        const uint32_t step = (uint32_t)(w / ARDSP_COLS * 65536.0);
        const float mid = (float)(d->Ct * (double)d->unit_mhz), k = 255.0f / 7.0f;
        // A pixel is 0.6 of a sample, so the pixels take every sample in turn: each sample's grey value is made once,
        // in sample order, a sample without data (and without data in its stand-ins a little earlier) keeping the
        // value before it, and the pixels pick theirs from that row. (Read per pixel, most samples were read and
        // converted twice: 15 us a line, a quarter of this thread's time without a signal.)
        const int nv = (int)(((uint64_t)step * (ARDSP_COLS - 1)) >> 16) + 1, r0 = R(base);
        if (step < 65536 && r0 >= 257 && r0 + nv <= RING) {        // (the usual case: no wrap around the ring's end)
            const ardsp_smp_t *const sp = d->rb + r0;
#ifdef TRK_NEON
            static uint8_t pix_li[ARDSP_COLS]; static uint16_t pix_i0[ARDSP_COLS / 16]; static uint32_t pix_lstep;   // (per pixel: its sample in its block's window)
            if (pix_lstep != step) {
                uint32_t pos = 0;
                for (int x = 0; x < ARDSP_COLS; x++, pos += step) { if (!(x & 15)) pix_i0[x >> 4] = (uint16_t)(pos >> 16); pix_li[x] = (uint8_t)((pos >> 16) - pix_i0[x >> 4]); }
                pix_lstep = step;
            }
            trk_snow(sp, nv, mid, k, pix_li, pix_i0, px);
#else
            int16_t tv[ARDSP_COLS + 4]; uint8_t vf[ARDSP_COLS + 4];
#pragma GCC unroll 4
            for (int s = 0; s < nv; s++) {                           // (no test inside: the independent conversions overlap)
                const int v = (int)(128.0f + (mid - ardsp_vv(&sp[s])) * k);
                tv[s] = (int16_t)(v < 0 ? 0 : v > 255 ? 255 : v);
            }
            int last = 110;
            for (int s = 0; s < nv; s++) {
                if (sp[s].ok) last = tv[s];
                else {
                    const ardsp_smp_t *p = sp + s - 131;                 // (inside a capture pause: noise from a little earlier)
                    if (!p->ok) p = sp + s - 257;
                    if (p->ok) { const int v = (int)(128.0f + (mid - ardsp_vv(p)) * k); last = v < 0 ? 0 : v > 255 ? 255 : v; }
                }
                vf[s] = (uint8_t)last;
            }
            static uint16_t pix_s[ARDSP_COLS]; static uint32_t pix_step;   // sample of each pixel (the step is fixed)
            if (pix_step != step) { uint32_t pos = 0; for (int x = 0; x < ARDSP_COLS; x++, pos += step) pix_s[x] = (uint16_t)(pos >> 16); pix_step = step; }
            for (int x = 0; x < ARDSP_COLS; x++) px[x] = vf[pix_s[x]];
#endif
        } else {                                                     // (the general case, per pixel)
            uint32_t pos = 0; int last = 110;
            for (int x = 0; x < ARDSP_COLS; x++, pos += step) {
                const ardsp_smp_t *p = &d->rb[R(base + (pos >> 16))];
                if (!p->ok) p = &d->rb[R(base + (pos >> 16) - 131)];
                if (!p->ok) p = &d->rb[R(base + (pos >> 16) - 257)];
                if (p->ok) { const int v = (int)(128.0f + (mid - ardsp_vv(p)) * k); last = v < 0 ? 0 : v > 255 ? 255 : v; }
                px[x] = (uint8_t)last;
            }
        }
    }
    if (!hold && !(row & 1)) memset(d->fieldc[row], 128, ARDSP_COLS);
    if (!hold) d->pal_out = 0;                                       // (the snow's raster is NTSC's)
    {
        const int64_t tl0 = aa_lat_on ? aa_lat_ns() : 0;
        if (d->lcb && !hold) d->lcb(d->user, row, px, 0);
        if (aa_lat_on && (row % 60 == 0 || row == 20 || row == 259)) {     // (latency records: a few rows a field)
            aa_lat_rec_t *lr = aa_lat_new(AA_LAT_LINE);
            if (lr) { lr->i = row; lr->v[0] = tl0; lr->v[1] = aa_lat_ns(); lr->v[2] = (int64_t)d->fr_next; lr->v[3] = (int64_t)(d->fr_next + L); lr->v[4] = i + 1; lr->v[5] = 0; lr->v[6] = (int64_t)d->fields; }
        }
    }
    d->fr_next += L;
    if (++d->fr_row >= 262) {
        d->fr_row = 0; d->fields++;
        const int64_t tf0 = d->prof ? prof_ns() : 0;
        if (d->fcb) d->fcb(d->user, &d->field[0][0], hold && d->last_field_lines > 200 ? (d->last_field_lines > ARDSP_MAX_FIELD_LINES ? ARDSP_MAX_FIELD_LINES : d->last_field_lines) : 262, hold ? d->pal_out : 0, 63.5556, (int)(d->fields & 1), d->fields);
        if (d->prof) d->p_fcb += prof_ns() - tf0;
    }
    if (d->prof) { d->p_fr += prof_ns() - tp0; d->n_fr++; }
}
// Without a lock: the tracking thread's work up to sample `end` (or until it locks), the same as step() and freerun()
// for every sample, but visiting one by one only the samples where either does something: the first of the
// stretch (freerun's raster restart test can only be met there), the end of each snow line, the boot statistics'
// last sample, the end of the settling time, the moment of the next acquisition attempt. Between them the only
// work is the boot statistics on every 4th sample. (Per sample this was step() + freerun() = most of the thread's
// time without a signal: thousands of blocks dropped every ten seconds.)
static void idle_run(ardsp_t *d, const int64_t end) {
    const double L = 63.5556e-6 * d->fs;
    const int64_t K = (int64_t)((NFOLD + 1) * 64.1e-6 * d->fs);     // (as in step())
    int first = 1;
    while (d->n < end && d->state != ST_TRACK) {
        const int64_t i0 = d->n;
        int64_t ev = end;                                           // the next sample where something happens
        if (first || d->fr_next <= 0) ev = i0;
        else {
            { const int64_t t = (int64_t)ceil(d->fr_next + L); ev = t < i0 ? i0 : t < ev ? t : ev; }
            if (d->state == ST_SETTLE) { const int64_t t = d->settle_until < i0 ? i0 : d->settle_until; if (t < ev) ev = t; }
            else if (d->state == ST_ACQ) { const int64_t t = d->acq_from + K < i0 ? i0 : d->acq_from + K; if (t < ev) ev = t; }
            else if (d->state == ST_BOOT) {
                // the statistics of [i0, ev); the sample that completes them is left to step()
                for (int64_t j = (i0 + 3) & ~(int64_t)3; j < ev; j += 4) {
                    const ardsp_smp_t *p = &d->rb[R(j)];
                    if (!p->ok) continue;
                    if (d->bn >= 29999) { ev = j; break; }
                    boot_add(d, p);
                }
            }
        }
        first = 0;
        if (ev >= end) { d->n = end; break; }
        d->n = ev + 1; step(d, ev); freerun(d, ev);                 // that sample as before
    }
}
int ardsp_line_timing(const ardsp_t *d, double *t, double *per, int *field_line, int *pal) {
    *t = d->lt_t; *per = d->lt_per; *field_line = d->lt_fl; *pal = d->pal;
    return d->lt_fl > -2 ? d->lt_n : 0;
}
int64_t ardsp_ring_head(const ardsp_t *d) { return __atomic_load_n(&d->w_n, __ATOMIC_RELAXED); }
int ardsp_hole(const ardsp_t *d, float *field_line, int *valid, int *pal, double *pos) {
    *field_line = d->hole_fl; *valid = d->hole_valid; *pal = d->pal; *pos = d->hole_pos;
    return d->hole_cnt;
}
void ardsp_ring_commit(ardsp_t *d, int64_t start, int n) {                  // what ran past the ring's end goes to its start
    int over = R(start) + n - RING;
    if (over > 0) memcpy(d->rb, d->rb + RING, sizeof(ardsp_smp_t) * (size_t)over);
    struct ardsp_cmb *const cm = __atomic_load_n(&d->cmb, __ATOMIC_ACQUIRE);
    if (over > 0 && cm) memcpy(cm->x, cm->x + 2 * RING, 4 * (size_t)over);
}
// same thread for everything (file replay): copy a block in, give it its running count, consume it
void ardsp_push_block(ardsp_t *d, const ardsp_smp_t *s, int n) {
    while (n > 0) {
        int cnt = n > 4096 ? 4096 : n;
        d->w_n = d->n;
        int64_t st = ardsp_ring_reserve(d, cnt);
        ardsp_smp_t *o = ardsp_ring_ptr(d, st);
        unsigned pc = 0;
        for (int i = 0; i < cnt; i++) {
            o[i] = s[i];                                                 // (ok keeps its flag bits: bit 1 = filled in across a pause)
            pc += o[i].ok != 0; o[i].pc = (uint16_t)pc;
        }
        if (d->cmb_side && d->cmb) { memcpy(d->cmb->x + 2 * R(st), d->cmb_side, 4 * (size_t)cnt); d->cmb_side += 2 * cnt; }
        ardsp_ring_commit(d, st, cnt);
        ardsp_consume(d, st, cnt);
        s += cnt; n -= cnt;
    }
    d->cmb_side = NULL;
}
// another channel (ardsp_retune): everything learned is void
static void retune_now(ardsp_t *d) {
    d->retune_req = 0;
    if (d->state != ST_BOOT) { lose_lock(d, "retune"); d->s_hlost--; }
    else { d->bc = d->bs = 0; d->bn = 0; d->bootchk_done = 0; }   // (a boot under way: its statistics so far are the old channel's)
    ev_mark(d, "retune");
    d->lost_n = -1;                                                     // (no fade hold of the old channel's picture)
    d->boot_try = 0; d->bur_amp = 0; d->bur_re = d->bur_im = 0; d->bv_init = 0; d->tip_n = 0;
    d->bl_on = 0; d->benv_n = 0; memset(d->benv, 0, sizeof d->benv); d->bw0 = 5.75f; d->bw1 = 7.1f;   // (maybe another camera)
}
// tracking thread: block [start, start + n) is complete in the ring
void ardsp_consume(ardsp_t *d, int64_t start, int n) {
    int64_t t0 = d->prof ? prof_ns() : 0;
    if (n <= 0) return;
    d->n = start;                                                           // blocks follow each other without gaps
    if (d->ev_n0 == -2) d->ev_n0 = start;                                   // (the start's clock: the first samples)
    d->pb_end = start;                                                      // (a later single sample starts its own block)
    if (__atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE) != d->rf_done) {     // a receive filter / LO change (ardsp_set_rxfilter)
        if (!d->rf_seen) {
            d->rf_seen = 1; d->rf_cnt = d->rf_old = d->rf_lines = d->rf_pass = 0; d->rf_n0 = d->n;
            // (field line 19 once more if the tracker is still before it: the radio takes the change at the hole after next)
            d->rf_need = d->state == ST_TRACK && d->vlock ? (d->field_line >= 0 && d->field_line < 19 ? 2 : 1) : 0;
        }
        // not locked: at the hole the radio takes it at (ardsp_set_rxfilter_at), else a field on; acquisition afresh
        const int64_t h = d->rf_hole_at;
        if (d->state != ST_TRACK && ((h >= 0 && d->n >= h) || d->n - d->rf_n0 > (int64_t)(1.2 * 263 * d->line_len))) {
            d->rf_how = h >= 0 && d->n >= h ? "at its sweep hole, not locked" : "a field on, not locked";
            rf_apply(d); d->retune_req = 1;
        }
    }
    if (d->retune_req) retune_now(d);
    if (d->std_req != d->std_force) {                                       // the standard was set (menu)
        d->std_force = d->std_req;
        // By hand: acquisition tries only that line length and the switch by measured line length is off. A lock on
        // the other standard is dropped and acquired afresh (not counted as a loss); AUTO keeps the lock it has.
        if (d->std_force && d->pal != d->std_force - 1) {
            if (d->state == ST_TRACK) { lose_lock(d, "standard set"); d->s_hlost--; }
            d->pal = d->std_force - 1;
        }
    }
    const int64_t end = start + n;
    d->s_samples += d->rb[R(end - 1)].pc;
    while (d->n < end) {
        if (d->state != ST_TRACK) { idle_run(d, end); continue; }
        int64_t to = d->track_at + 1;                                       // run on until index track_at is in
        d->n = to <= d->n ? d->n + 1 : to > end ? end : to;
        if (d->n > d->track_at) {
            if (d->prof) { int64_t t0p = prof_ns(); track(d); d->p_track += prof_ns() - t0p; } else track(d);
        }
    }
    if (d->prof) {
        int64_t t1 = prof_ns(); d->p_push += t1 - t0;
        if (!d->p_t0) d->p_t0 = t0;
        if (t1 - d->p_t0 > 2000000000) {
            double w = (double)(t1 - d->p_t0);
            fprintf(stderr, "prof: tracking thread busy %.0f%% of wall time: correlation+levels %.0f%%, line output %.0f%%, the rest %.0f%%\n",
                    100 * d->p_push / w, 100 * (d->p_track - d->p_emit) / w, 100 * d->p_emit / w, 100 * (d->p_push - d->p_track) / w);
            fprintf(stderr, "nsprof: unlocked path, %% of wall time: acquire %.1f%% (%.0f /s, %.0f failed /s, %.0f us each), snow lines %.1f%% (%.0f /s; of it the field callback %.1f%%), the rest %.1f%%; boots %.1f /s\n",
                    100 * d->p_acq / w, d->n_acq * 1e9 / w, d->n_acqfail * 1e9 / w, d->n_acq ? d->p_acq / 1e3 / d->n_acq : 0.0,
                    100 * d->p_fr / w, d->n_fr * 1e9 / w, 100 * d->p_fcb / w, 100 * (d->p_push - d->p_track - d->p_acq - d->p_fr) / w, d->n_boot * 1e9 / w);
            d->p_acq = d->p_fr = d->p_fcb = 0; d->n_acq = d->n_acqfail = d->n_boot = d->n_fr = 0;
            if (v3prof_frames > 0) {
                fprintf(stderr, "prof: worker ns/frame: angles %lld, coarse %lld, vote %lld, freq %lld, smooth %lld, chroma %lld, resample %lld\n",
                        (long long)(v3prof[0] / v3prof_frames), (long long)(v3prof[1] / v3prof_frames), (long long)(v3prof[2] / v3prof_frames),
                        (long long)(v3prof[3] / v3prof_frames), (long long)(v3prof[4] / v3prof_frames), (long long)(v3prof[5] / v3prof_frames),
                        (long long)(v3prof[6] / v3prof_frames));
                for (int k = 0; k < 8; k++) v3prof[k] = 0;
                v3prof_frames = 0;
            }
            d->p_t0 = t1; d->p_push = d->p_track = d->p_emit = 0;
        }
    }
}

void ardsp_stats(const ardsp_t *d, ardsp_stats_t *st) {
    st->samples = d->s_samples; st->lines = d->s_lines; st->hsyncs = d->s_hsync; st->coasted = d->s_coast;
    st->broad = d->s_broad; st->fields = d->fields; st->hlost = d->s_hlost; st->vresync = d->s_vresync; st->vshift = d->s_vshift;
    st->locked = d->state == ST_TRACK; st->last_field_lines = d->last_field_lines;
    st->pal = d->pal_out;                                                   // (the standard on screen: that of the fields handed out)
    st->solid = d->state == ST_TRACK && d->pll_fast == 0 && d->pll_age > 300;    // sync edges are being measured: a real picture
    st->lev_ok = d->lev_good >= 30;
    st->fallbacks = d->s_fallback; st->lost_why = d->lost_why ? d->lost_why : "";
    st->line_us = d->avg_line_us; st->sync_mhz = d->Sc; st->gap_mhz = d->g; st->wrap_mhz = d->wrap_mhz;
    st->ct_mhz = d->Ct * (double)d->unit_mhz; st->cv_mhz = d->Cv * (double)d->unit_mhz;
    st->amp = d->amp; st->clip_pct = d->clip; st->burst_mhz = d->bur_amp;
    st->cn_db = d->ripple > 0.002f ? -20.0 * log10((double)d->ripple) - 3.0 : 0;
    st->weak_active = d->weak_active; st->held_frames = d->held_frames; st->held_rows = 0; st->miss_run = st->miss_run_line = -1;
    st->amp_ch[0] = d->amp_ch[0]; st->amp_ch[1] = d->amp_ch[1];
    st->narrow = d->narrow; st->rf_pending = ardsp_rxfilter_pending(d); st->rf_moves = d->rf_moves;
    st->stage = d->state; st->vlock = d->vlock; st->fade = d->fade; st->fades = d->s_fades;
    st->syncq = d->state == ST_TRACK ? d->sq : 0; st->edgeq = d->state == ST_TRACK ? d->eq : 0; st->syncq_n = d->sq_n; st->sync32 = d->state == ST_TRACK ? popc32(d->fd_hist) : 0;
    st->dma_restarts = d->s_dmawd;
    if (d->fade) st->locked = st->solid = 0;                                // (coasting through a fade: no lock to report)
}
int ardsp_reserve(int threads) { return dmaw_tmp_reserve(threads) || dtl4_reserve(threads) ? -1 : 0; }
