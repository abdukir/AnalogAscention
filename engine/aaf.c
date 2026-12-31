// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// Parts of it by PandoraOS (github.com/PandorasBuechse/PandoraOS), December 2026.
// aaf: the lean decoder for the DMA stream of mode 59 (see aaf.h, docs/FAST.md).
//
// Time is counted in bins of 1/7 radio cycle (400 MHz / 7): a read slot (24 cycles) is 168 bins, a native sample of
// the receiver (22.4 MS/s) 125 bins. Reads come in bursts of 8, 168 bins apart, then one empty slot; a unit is 252
// bursts (2016 reads); the next unit starts 4 slots after the last read. A read holds the native sample
// floor(position / 125). Where the radio's bus is taken the gap before a burst (or the unit change) is stretched by
// c x 2 cycles = 14 c bins ("jump"). The units' stamps (the radio's cycle counter at one read of each unit) give the
// stretch total between two stamps exactly; where it is in the unit is found from the signal (tl_place).
//
// The work is done on groups of 8 bursts, one burst a vector lane: every vector holds the same read (or slot, or
// pixel) of 8 bursts in a row, so all lanes do the same arithmetic and nothing has to be gathered:
//   64 reads -> 8 phase vectors (arctangent in half precision floats)
//            -> 9 slot rows (the phase run in each 24-cycle slot, 16.67 MS/s, as a positive video level)
//            -> 8 pixel rows (a 17-tap filter per pixel straight from the slot rows: 8 pixels a burst, 14.8 MS/s,
//               on a grid tied to the line's start) and one colour cell a burst.
// The slot rows also go out in time order (a short buffer): the line tracker reads its windows there, and the few
// pixels at a unit's change are made from it one by one. The plain C versions of the kernels (the reference,
// aaf_set_ref) do the same arithmetic value for value.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE                      // (pthread_setaffinity_np: the pipeline's second thread on its core)
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include "aaf.h"
#include "aa_work.h"
#if defined(__aarch64__) && !defined(AAF_NO_NEON)
#include <arm_neon.h>
#define AAF_NEON 1
// ARMv8.2 cores (Cortex-A55 ...) have half precision floats in the vector unit: the phases with them. Without
// (Cortex-A53, A35 ...; or -DAAF_PH32 anywhere): the phase arithmetic of AAF_PH32 (integers, one division in
// single precision), a little slower, its values a little nearer the true angle; each has its reference model.
#if defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC) && !defined(AAF_NO_FP16) && !defined(AAF_PH32)
#define AAF_FP16 1
#elif !defined(AAF_PH32)
#define AAF_PH32 1
#endif
// ARMv8.1 has the rounding multiply-accumulate in one instruction; before it, in two (the same values: no
// coefficient is -32768, and the subtracting form's coefficients are not negative).
#if !defined(__ARM_FEATURE_QRDMX) || defined(AAF_NO_RDM)
#define vqrdmlahq_laneq_s16(a, b, v, l) vqaddq_s16(a, vqrdmulhq_laneq_s16(b, v, l))
#define vqrdmlahq_s16(a, b, c) vqaddq_s16(a, vqrdmulhq_s16(b, c))
#define vqrdmlshq_s16(a, b, c) vqaddq_s16(a, vqrdmulhq_s16(b, vnegq_s16(c)))
#endif
#endif
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
#define AAF_LE16(v) ((uint16_t)(((v) >> 8) | ((v) << 8)))
#else
#define AAF_LE16(v) (v)
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define U 2016                          // reads a unit
#define NBUR 252                        // bursts a unit
#define NGRP 32                         // groups of 8 bursts a unit: 31 and the last 8 bursts again (4 of them new)
#define OP 62                           // a slot starts this many bins before its read's place
#define FS_SLOT (400e6 / 24)
#define US (FS_SLOT * 1e-6)             // slots a microsecond
#define LT_OFF 38.0                     // cycles from the tracker's line start to ardsp's (measured: 28 PAL, 48 NTSC; both 16.5 us after the sync edge's middle as fast20/py/edges.py finds it)
#define FL_OFF 0                        // field lines from this tracker's count to ardsp's
#define KF (FS_SLOT * 1e-6 / 16384.0)   // MHz per unit of the slot stream (1 turn a slot = 16384)
#define MHZ(x) ((float)((x) / KF))
#define FB_N 32768                      // slots kept in time order (the line search wants 20 lines; the pair stream twice that: a search in pieces)
typedef struct { int on, nb, n, line, i0, i1, b1; double L; } acq_f_t;   // a standard's fold in trk_acquire
#define ACQ_GAP 1280                    // (the pair stream) slots between two chunks of a search in pieces: 21 chunks over some 8 units
// The longest hole in the stream a picture is carried over, slots: 178 ms with a vertical lock - seven PAL fields left out on
// purpose and some lost besides (a longer one ends the lock, and the next one may put the picture at another
// height: with 71 ms, one of four fields left 11 ms for lost ones), 3.6 ms without, 1 ms without a lock.
#define GAP_MAX 3000000
// AAD1 byte 25 bit 7 (the AR9311's radio image): both a frame's units in one transfer, so between them no more than a burst's
// gap, and not the two slots the radio needs to fetch its next transfer. d->one: such a stream; the slots from a unit's start to the next's:
#define SEAM(d, idx) ((d)->one && !(idx) ? 2 : 0)
#define USPAN(d, idx) (2270 - SEAM(d, idx))
#define GAP_OK(locked, vlock) (168 * (int64_t)((locked) ? (vlock) ? GAP_MAX : 60000 : 16000))
#define FB_KEEP 896                     // ... of them kept from unit to unit while locked
#define NPH 8                           // pixel grid positions against the bursts
#define NTL 17                          // luma filter: slots a pixel
#define NC (AAF_COLS / 4)               // colour samples a line
#define CM 24                           // (their buffers' margin)
#define CEO 20                          // (the colour gate's energies: the same margin in cells, and the gate's reach)
#define PXS 1.125                       // slots a pixel
#define PC0 (69.0 / 64)                 // a group's first pixel: slots after the start of the burst before its first
#define NOSTAMP (-100000)
#define LAM 612                         // a jump's price (0.6 turn in evidence units: 1020 a turn)
#define LAM_UC 153
#define SURE 1000                      // (AAF_JOIN: what a stretch has to gain to lie inside a unit, not at its start)
#define CHECK 64                        // units between phase checks
#define AL16 __attribute__((aligned(16)))
// the work per group and line: no stack check at each call (a distribution's compiler adds one to every function with an array)
#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ >= 11
#define HOT __attribute__((no_stack_protector))
#else
#define HOT
#endif
#define INL static inline __attribute__((always_inline))
#define KRN HOT static __attribute__((noinline))    // a kernel of its own: its registers are not the loop's

typedef struct { int b, c; } jump_t;
struct unit { uint16_t r; uint32_t mc, seq; uint8_t ant, valid, idx; };

#define FADE_GAIN_S 0.8                              // after a lost lock: how long the gain control is told "a fade" (unit_track)
#define AU_QN 64                                     // finished sound blocks kept to a unit's end (a unit makes 28 or 29)
#define AAF_CAP 20                                   // the pair stream's colour anchor: its classes of units (the radio's frame count mod this)
#define AAF_CAT 10                                   // the pair stream's colour gain: its types of units (both chains, combined by weight eighths, one chain)
// (aaf_split.inc: what the second stage reads of the first's state, with each unit; what the first reads of the second's)
typedef struct { float rip[2], envm[2]; int rip_ok[2]; double share_b; int wkv, wk_want, nr_wk, cg_wkf, wn_on, fd_on, anc_ok; double wf_s0, wf_s1, wf_q0, wf_q1; double fd_us, fd_t0, fd_s0, fd_s1, fd_q0, fd_q1; uint64_t anc_mc; uint32_t anc_m32; int64_t anc_bin; } sp_bi_t;
typedef struct { int locked, vlock, vprov, fast, pal, field_line, T1w, lt_flr; double lt_ls, L; } sp_fs_t;
#define BI(x) (d->sp ? d->bi.x : d->x)
#define FS(x) (d->sp ? d->fs.x : d->x)
struct aaf {
    struct sp_s *sp; sp_bi_t bi; sp_fs_t fs; int sp_in;      // (aaf_set_split: NULL off)
    aaf_field_cb cb; void *user;
    aaf_stats_t st; int prof, ref, csmooth, cnz;
    aaf_line_cb lcb; float levSc, levBc; int fade, levgood, weak; float fs_hi, fs_sum; int fs_n; int sh_on, sh_wait, sh_n; float sh_m, sh_s0; const volatile int *tl_gen; const volatile double *tl_sum; int tl_seen; double tl_done;   // (tl_: where the tells come from, aaf_set_lo_tell; sh_: a told LO move, aaf_lo_shift; fs_: the field's tracked sync tip over its picture rows, for aaf_stats' fs_tip_*)
    float g_hold;                           // the sync's depth while the signal was strong (0: not seen on this channel)
    int wk_mode, wk_sig, wk_want, wk_st, wk_row, wk_n, wk_h, wkv, wv_n; float wv_e[64], wv_c1, wv_c2, wv_m1, hq; int64_t wv_seen; uint64_t wv_cnt, wv_F, wv_last; uint8_t wk_hm[3][AAF_COLS + 32];
    int cr_mode, cr_on; int16_t cr_p[2];       // click repair (weak signal): the rates of the two steps before the group's first
    int wloop; int wsoft;                                 // weak stage 1: passes of (1 2 1) / 4 along the row after the median (AAF_WSOFT)
    int sig_wk, nr_wk, nr_str;                         // the weak signal's noise filter: wanted by the signal (under 15 dB C/N, off over 16: the classic's test), and for the row at hand
    int nr_on; uint8_t nr_ok[AAF_MAX_FIELD_LINES], nr_prev[AAF_MAX_FIELD_LINES][AAF_COLS];   // the noise reduction: the row as the field before showed it
      // the weak-signal row filter: setting, stage wanted, stage of this field, the last row filtered, rows of history, which is the newest
    int64_t fade_end; int nosig, ns_row, ns_tog, ns_on, ns_pal, ns_lev, vprov, hits, levbad, v_conf, v_altn, v_off, v_offn; int64_t v_alt; double ns_t, ns_L; int64_t ns_lev_end; float rip[2], envm[2], clipq, levq;   // rows; the raster without a picture; the envelope per antenna
    int rhist[2][64], rtot[2], rip_ok[2];
    int env_sw;                          // (dc_take: the pair stream's samples given chain B first - its I / Q balance not learned into antenna 0's)
    int env_only, env_nq; float clipc[2]; // (dc_take, the pair stream's per-chain figures: the envelope's windows only - no zero, no I / Q learning; the samples' I / Q balance already off; each chain's share at a rail)
    int pf_envm, pf_rate;                // (the pair stream's envelope figures, AAF_PFENV: 0 chain A's, 1 chain B's for B-alone units, 2 each chain its own, the stages on the chain the picture is made of; the chain rating it now)
    int wkc, wn_on;                      // (AAF_WKC: the weak stages without a step - stage 2's third row from the field before, below; weak_now with hysteresis; wn_on: weak_now's state)
    uint8_t (*wk_thb)[AAF_MAX_FIELD_LINES][AAF_COLS]; uint64_t wk_thn[2][AAF_MAX_FIELD_LINES];   // (AAF_WKC=2: each parity's rows after the median along the row, and the field they are of)
    uint8_t wk_pv[AAF_COLS + 32]; int wk_pvr, wk_tog;   // (AAF_WKC: the field before's row at this row's place, kept before the line is drawn over it; the row; the field's parity)
    int lvf, lv_n; float lv_e, lv_pe, lv_nv;            // (AAF_WKLF: the weak level rule follows a move of both levels larger than the lines' noise can make; its sums)
    float iq[2][2]; int16_t iqq[2][2]; double iq_r[2], iq_x[2]; int iq_mode, iq_n[2];   // I / Q balance per antenna: Q' = Q + a Q + b I (and x 32768); measured power ratio, correlation
    // phase
    // the reads' zero, per antenna (the two receive chains have their own): sums of I and Q over units, x 256 in steps
    // of 1/16 (dcq: what the phases use); the reference's table of each
    int16_t dcq[2][2]; int64_t dcs[2][2]; int dcw[2], dck[2], dca[2]; int16_t *atab[2]; int atab_ok[2];
    int16_t P2[2][8][8] AL16;           // the phases of the group in work and of the one after: read of the burst, burst
    int16_t PBf[NGRP][8][8] AL16;       // a whole unit's phases, where the timeline asks for them (ph_done)
    int16_t PBs[NGRP][8][8];            // (the next unit's, after a gap in the stream)
    struct unit pu; const uint8_t *praw; int ph_done, pn_ok;   // the unit waiting for the next one's stamp and first reads (its reads stay with the caller)
    // timeline
    int tl_v, tl_pend; int64_t pos0; uint32_t ucount;
    int16_t dl[NBUR][8] AL16, an[U + 16]; int32_t ev_lo;   // per step: the longer length's price less the shorter's; the shorter ones' sum
    // demodulator
    int dm_init, T1, T1w, foffi; float foff; int16_t tkg[136];
    int16_t hrow[2][9][8] AL16; int hcur;      // the group's slot rows and those of the group before
    int16_t e8c[8] AL16;                       // (the last slot boundary of each burst of the group before)
    int16_t *fb; int64_t fb_n0; int fb_n;      // the slots in time order; fb[0] is slot fb_n0
    double slip; uint32_t sph; struct { int64_t at; double d; uint32_t ph; } sl[4]; int sl_i;   // time - slot count; the last steps of it
    // tracker (levels as frequencies: foff - slot value)
    int locked, pal, std_mode, fast; double ls, L, Lnom, ls_prev; float S, B, Bv, g; int miss, age, lsp_ok, found_prev;
    int miss_at, fr_run, fr_at, levstr;                    // (the reception log: the field line the run of missed pulses began on; the field's longest run so far and its line)
    float tipn2; int64_t trk_at;        // (no line can start before this slot is there)
    int acq_fail, acq_skip;             // line searches without a find in a row; stretches passed over since
    struct { int act, clip, c0, nmax, gap; int32_t s; int64_t n0, next; acq_f_t F[2]; float fold[2][1100]; int16_t cb[21 * 1100 + 96]; } acq;   // a line search in pieces (the pair stream, no signal: trk_run)
    int tl_stale, tl_carry;                       // units went by without a line lock: the reads' phase was not followed
    int iset, imode;                    // the boundary weights in use (0 straight line, 1 NTSC, 2 PAL); imode 0: always the straight line
    int field_line, toggle, vlock, mp_quiet, mp_prevclear, mp_mis; uint64_t s_lines, last_first, fields; double avg_line_us;
    uint64_t last_first2; int vsure, vdbg; int wide_prev;                  // the field start before the last; the vertical lock has been confirmed by a frame of them
    // the line being drawn
    int ln_on, ln_emit, ln_row, ln_col, ln_cuse, ln_cur, ln_cnext, ln_hr; uint64_t ln_sl; double ln_ta;
    uint8_t hb[AAF_COLS / 2 + 96];      // the line's even pixels (colour on: the odd ones are made from them)
    int16_t ln_black, ln_gain, ln_sh, ln_cgain, ln_csh, ln_kv; uint32_t ln_cph;
    int ln_n8, ln_n8ok, ln_ci1, ln_cw1, ln_cok, ln_crok;     // the last group's place in the line (the next is 64 pixels on)
    int16_t ln_rc[8] AL16, ln_rs[8] AL16, c72, s72;          // the lanes' colour reference, a group's turn of it
    // picture
    aaf_picture_t pic; int pic_dirty, pic_pal, colour, sharp, detail, half;
    double black_g, span_g, ygain, ybias; float cg_u, cg_v, off_u, off_v, hue_t;
    uint16_t kn_w1, kn_w2; int16_t kn_c1, kn_c2; int lut_on; uint8_t lut[256];
    // the level colour fix (levelfix; lf_row): the levels of the line drawn last as frequencies (black, MHz per
    // output level, the burst's blanking), those the table was made for, the table per output byte (Q12); the radio's
    // colour gain G(f) on a grid for the standard lf_gpal (lf_model)
    // (lf_ver: the model, 1 = colourfix-lf's, 2 = refitted on the known-source bench (explore/picolour); lf_gver the grid's)
    int lf_on, lf_ver, lf_gver, lf_tpal, lf_gpal, lf_m1; float lf_n0, lf_n1; float lf_fblk, lf_mpl, lf_fb, lf_tb, lf_tm, lf_tfb; int16_t lf_c[256], lf_s1[256], lf_s2[256];
    float lf_G[241][2]; uint64_t lf_builds; int lf_row0, lf_wq;   // (lf_wq: how much of the fix this line takes, Q15: the colour gate's weight)
    int16_t lco[NPH][8][24] AL16;       // luma filter per grid position and pixel of the burst, Q15
    int tab_pal, tab_colour, tab_sharp, tab_detail;
    // colour
    int16_t kx[3][8] AL16, kz[3][8] AL16, cmv[8] AL16, smv[8] AL16, uh[8] AL16, vh[8] AL16;
    int16_t bcr[32], bci[32]; int boff; uint32_t f32; double fsc_slot;
    float bl_ph, bl_dph, bl_amp, bl_n2; int bl_on, bl_n, pal_sw;
    // the radio's clock at a read's place (a unit's stamp); the last line on it (for the radio's line-timed antenna
    // changes and the host's writes in the blanking); the receiver-off holes (the radio's measurement step restarting)
    uint64_t anc_mc; int64_t anc_bin; uint32_t anc_m32; int anc_ok;
    uint32_t pub_seq; double lt_t, lt_per, lt_ls, lt_la; int lt_fl, lt_flr, lt_n, lt_pf;
    int hl_n, hl_valid, hl_open, hl_len; float hl_fl; double hl_pos, hl_start, hl_last; uint64_t hl_runs;
    // sound (aaf_set_audio; au_group)
    int au_on, au_have, au_pairs; uint32_t au_f32, aph; double au_slot; int64_t au_blk; int32_t au_re, au_im; int16_t au_wc[9], au_ws[9]; int au_nr, au_swc, au_sws, au_pwc[10], au_pws[10]; int32_t au_lc[8], au_ls[8]; int au_qn; int64_t au_qb[AU_QN]; int32_t au_qr[AU_QN], au_qi[AU_QN];
    aaf_audio_fn au_fn; void *au_ctx;
    int inj_on; double inj_f, inj_b, inj_tone, inj_mi;
    float bz_r, bz_i, sw_q; int bz_ok, sw_par, sw_dis;       // PAL: the line before's burst against the loop; the V switch's flywheel
    int16_t cu[2][NC + 2 * CM + 16], cv[2][NC + 2 * CM + 16]; int cprev_ok; uint64_t cprev_line;
    int rs_quiet; double rs_until;       // (after aaf_restart_soft: the raster without a lock counts its rows and draws none)
    int rs_pend, rs_pal, rs_row, rs_tog, fmc_ok; double rs_ls, rs_L; uint32_t fmc_prev; uint64_t ns_hist;
    int one, seam;      // (SEAM; this unit's end)
    float hm_h[2][2][NBUR], hm_n[2][2]; int hm_b[2][2];   // (AAF_JOIN: where the stretches of 1 and 2 steps lie, by the frame's unit; at_home)
    int join, chk_soon;       // (AAF_JOIN: the timeline for a radio that stamps every unit, 1; the whole unit's check is due in the next unit that can have it)
    int drift, dr_dir, dr_P; uint32_t dr_last;   // (the read phase's drift looked for on a unit's tail every drift units: AAF_DRIFT; 0 only every CHECK units, as before. dr_*: its steps' way and spacing, so as to look only where the next is due)
    int pair, pair_acq, pr_on, pr_rest, early, prl_on, prl_found, tc_n[2]; int32_t tc_avg[2]; int bk_on, bk_C[2], bk_rest[2], bk_b[2], bk_agree[2], bk_try[2]; uint64_t bk_u[2]; struct unit prl_un; struct unit hu; const uint8_t *hraw;   // (one unit without a stamp: the pair's stretch from the stamps around it, AAF_PAIR=0 as before; hu: a unit held for the stamp two on)
    // (the fade hold, aaf_set_fade_hold: fd_ref the running level (power), fd_us the fade so far, fd_s / fd_q the held
    // stretches (slots): the one going and the one before; lost_at: where the hold after a lost lock counts from)
    // (AAF_FLUID, bits, default 7: 1 a field is never held back past the raster's pace by a vertical move (field_late),
    // 2 the raster without a lock keeps its place when a lock without a vertical lock ends, 4 the fade hold never
    // freezes rows - a fade too long to make again and the time after a lost lock show the signal as it comes; 0 as
    // before. emit_at: the slot at which the last field was handed out, emit_ok: one was.)
    int fluid, emit_ok; double emit_at;
    int hold_ms, fd_on, lost_ok; float fd_ref; uint32_t fd_good, fd_cool; double fd_us, fd_ep, fd_t0, fd_s0, fd_s1, fd_q0, fd_q1, lost_at;
    // (rows the fade hold kept, held_fill: hr_n rows from hr_lo, hr_up = the row above them is this field's; em_row the
    // last row of this field drawn)
    int hr_lo, hr_n, hr_up, em_row;
    // (how long a lost row may stay the field before's, in fields (AAF_KEEP, default 2, 0 never), and per row the
    // slot its line last came in whole: keep_row)
    int keep_n; double row_at[AAF_MAX_FIELD_LINES];
    // (a short stretch of a weak signal, found with the fades: fade_scan. wf_k its C/N (power; AAF_SHORTWEAK, dB, default 13,
    // 0 off), wf_s / wf_q the last two such stretches (slots), wf_cur / wf_nxt this unit or the next has one; per antenna wf_ps the
    // power of the envelope's windows so far, wf_no the noise's power, wf_lv the signal's (dc_take), wf_u units since the start)
    double wf_s0, wf_s1, wf_q0, wf_q1; int wf_cur, wf_nxt, wf_u; float wf_k, wf_ps[2], wf_no[2], wf_lv[2];
    int ln_dmg; int16_t hx0[AAF_MAX_FIELD_LINES], hx1[AAF_MAX_FIELD_LINES];   // (this line runs into a fade; per row the columns it took, held_span)
    int ns_tail;                         // (units without stamps: the stretch count from the unit's tail, AAF_NSTAIL=0 the search as it was)
    int cgate, cg_wkf, ln_gw, ce_ok[2]; float cg_l[2], cg_h[2], cg_rlo, cg_kg, cg_nb, cg_kt, cg_n0, cg_n1; int32_t ce[2][NC / 2 + CM + 40] AL16; int16_t cg_tu[NC + 40] AL16, cg_tv[NC + 40] AL16;   // (the bursts' band energy along the line, a cell each: sample x's at CEO + (x >> 1))              // the colour gate: on, the noise's share of the band's energy on the bursts, the strength on this line (Q15)
    uint8_t field[AAF_MAX_FIELD_LINES][AAF_COLS], fieldc[AAF_MAX_FIELD_LINES][AAF_COLS];
    int16_t fcs[AAF_MAX_FIELD_LINES / 2 + 1][2][NC + 5] AL16; uint8_t fcs_ok[AAF_MAX_FIELD_LINES / 2 + 1];   // the colour of the fields before, per row pair and cell (U, V x 64)
    uint8_t pvh[AAF_MAX_FIELD_LINES][AAF_COLS];   // (a fade's row: its columns in the fade as the field before left them, line_begin; held_fill)
    uint8_t pvb[AAF_COLS] AL16;                   // (the row below a run of them so, line_begin; held_fill's still test)
    int stg_on, stg_cur; uint64_t stg_last, stg_acc[AAF_STAGES], stg_frames;   // aaf_stages: the time per stage (the bench's PM sections), timer ticks
    int old_gap;                                  // (AAF_GAPOLD=1: the place behind a hole from the signal alone)
    int hr_hole, no_hole_fill;                    // (the run at hand has rows in a hole of the stream; AAF_HOLEFILL=0: those stay the field before's)
    int64_t hol_lo[4], hol_hi4[4], hol_hi; int hol_k; int hol_rows, all_rows, hol_pct; uint64_t fresh_fields;   // (the last holes in the stream, slots [lo, hi), and the last one's end)
    int64_t gf_lo[4], gf_hi[4]; int gf_k;   // (the pair stream's gap fills, slots [lo, hi): the last four - no burst taken from them, chroma_begin)
    // (the pair stream's colour anchor, aaf_pairs.inc pf_colour_anchor: the last eight units' first slots, their class and
    // their move (native samples); per class the bursts' phase against the colour loop with the move taken off (turns,
    // smoothed), the bursts counted, the move they ask for; the unit of the last burst taken. The colour gain: the eight
    // units' types (-1 none), per type the bursts' amplitude (smoothed) and their count: chroma_begin)
    int64_t ca_s0[8], ca_lb; int8_t ca_cl[8], ca_k[8]; int ca_n; float ca_x[AAF_CAP]; uint16_t ca_c[AAF_CAP]; int8_t ca_kd[AAF_CAP];
    int8_t ca_t[8]; float ca_am[AAF_CAT]; uint16_t ca_amn[AAF_CAT];
    // (the pair stream's gap rows, gap_row: the fills' slots [lo, hi) - the last eight, the ones after each other as one;
    // the rows of the last field of each parity (luma) and the field each was written in; the row before's change
    // against its own two fields before, a sum a block of GR_B columns, its row and field; the settings (AAF_PFGR..);
    // the colour cells of the row pair whose running mean stays)
    int64_t gr_lo[8], gr_hi[8]; int gr_k, gr_n; uint8_t *gr_y; uint64_t gr_f[2][AAF_MAX_FIELD_LINES], gr_mbf; int gr_mbr, gr_mode, gr_m, gr_t, gr_w, gr_nb, gr_kn, gr_ka, gr_kb; uint8_t gr_kc[NC]; uint16_t gr_mb[64];
    int stg2_cur; uint64_t stg2_last, stg2_acc[AAF_STAGES], stg2_slow[AAF_STAGES], stg2_nslow, stg2_slowf;   // (slow: the second stage's units over 200 us, their stages summed; how many; the fields they ended)   // (the same on the pipeline's second thread: aaf_set_pair_pipeline)
    struct pf_pipe *pp;                  // the default rate's second stage (aaf_set_pair_pipeline): NULL when off
    void (*pp_hook)(int);                // (called on its thread as it starts, pinned: aaf_set_pair_pipeline_hook)
    int pp_spin;                         // (aaf_set_pair_spin: us, 0 none)
    int pm_set, pm_cpu;                  // (aaf_set_pair_mid: the middle stage with the pipeline, its core)
    int stg3_cur; uint64_t stg3_last, stg3_acc[AAF_STAGES];   // (the middle stage's thread's stage times)
    double pf_trd;                       // (aaf_set_frame_time: the frame's read, us - its units' read -> slots done)
    struct pf *pf; int pf_mode, pf_live;  // the pair stream (aaf_pairs.inc): its state, made with its first frame; aaf_set_fusion; pair frames are coming
    int pf_tw;                            // the pair stream: no window move (T1w) by a lock before the envelope has a figure but by the weak signal's rule (line_begin; AAF_PFTW, default 1; 0: as before)
    // the pair stream: is the lock's sync tip the signal's top (line_begin: every 2nd line 16 slots at the middle of each
    // sixteenth of the line, the sync's sixteenth against the picture's 13 over 64 such lines, tk_eval); the windows move
    // only after a lock passed it, and three failures in a row end the lock with the windows back at their start (AAF_PFTOP,
    // default 1; 0: as before). The windows held below their start while the levels keep failing (relevels or lock losses)
    // for tw_need tenths of a second: the same (AAF_PFTWR, default 1; 0: as before). AAF_TWFAULT=s (test): once, s seconds
    // into the stream, the windows set to their floor and the levels 1.9 MHz down - the start-up fault's state.
    int pf_top, pf_twr, tk_n, tk_bad, tk_last, tk_need, tw_kick, tw_need, tw_badp, tw_fdone; int32_t tk_b[16]; double tw_fault; int tw_fault_k; uint64_t tw_lastk, tk_lastk;
    uint64_t tw_l0, tw_rl0, tw_ll0;
    float pf_ec, pf_ecq, pf_ecl, pf_eas; int pf_ecn, pf_ecr, pf_eage;   // the pair stream's line edges on a weak signal (line_begin): an edge further off than pf_ecl slots counts as pf_ecl - pf_ecl the edges' (1 - pf_ecq) quantile of |error|, at least pf_ec - unless more than pf_ecn in a row lie off on the same side (pf_ecr: that run, signed). AAF_PFEC (default 1.0; 0: as before), AAF_PFECQ (default 0.3), AAF_PFECN (default 6); the loop gain times pf_eas / pf_ecl where pf_ecl > pf_eas, once the lock is pf_eage lines old (AAF_PFEAS, default 1.5, 0 off; AAF_PFEAGE, default 8000)
    int pf_vg;                            // the pair stream's vertical readings (line_begin), bits: 1 none from a window in a unit gap, 2 a reading a line off clears no count, 4 (test) 1 only once the lock is sure, 8 good / trusted over several fields (AAF_PFVG, default 11; 0: as before)
    int pf_iq;                           // the pair stream: each chain's I / Q balance taken off its samples (aaf_set_pair_iqbal)
    int pf_bd;                           // the default rate: B's own delay measured and taken off the steps (aaf_set_pair_bdelay)
    int pf_lp;                           // the default rate: the native samples' lowpass, 5 MHz (aaf_set_pair_lowpass)
    int pf_cheap;                        // the cost governor: the next pair frame's two-antenna unit as one chain (aaf_pair_cheap)
};

// development: the CPU's counters per stage (the bench supplies aaf_pmu; -DAAF_PMU)
#ifdef AAF_PMU
void aaf_pmu(int section);
#define PM(i) aaf_pmu(i)
#else
#define PM(i) do { if (__builtin_expect(d->stg_on, 0)) aaf_stage_mark(d, (i)); } while (0)   // (aaf_stages: the time per stage, live)
#endif
static inline uint64_t stg_now(void) {
#if defined(__aarch64__)
    uint64_t v; __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v)); return v;
#else
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
#endif
}
static __thread int aaf_tl_back;     // (this thread is the pipeline's second: its stage marks apart)
int aaf_stage_mark(aaf_t *d, int s) {
    const uint64_t t = stg_now();
    if (aaf_tl_back == 2) { const int c = d->stg3_cur; d->stg3_acc[c] += t - d->stg3_last; d->stg3_last = t; d->stg3_cur = s; return c; }   // (the middle stage's thread)
    if (aaf_tl_back) { const int c = d->stg2_cur; d->stg2_acc[c] += t - d->stg2_last; d->stg2_last = t; d->stg2_cur = s; return c; }
    const int c = d->stg_cur; d->stg_acc[c] += t - d->stg_last; d->stg_last = t; d->stg_cur = s; return c;
}
void aaf_stages(aaf_t *d, int on) { d->stg_on = on != 0; }
void aaf_stage_get(const aaf_t *d, double us[AAF_STAGES], uint64_t *frames) {
#if defined(__aarch64__)
    uint64_t hz; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
#else
    const uint64_t hz = 1000000000u;
#endif
    for (int i = 0; i < AAF_STAGES; i++) us[i] = (double)(d->stg_acc[i] + d->stg2_acc[i] + d->stg3_acc[i]) * 1e6 / (double)hz;   // (all threads' when piped: the CPU it takes)
    *frames = d->stg_frames;
}
void aaf_stage_get_back_slow(const aaf_t *d, double *us, uint64_t *n, uint64_t *fields) {
#if defined(__aarch64__)
    uint64_t hz; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
#else
    const uint64_t hz = 1000000000u;
#endif
    for (int i = 0; i < AAF_STAGES; i++) us[i] = (double)d->stg2_slow[i] * 1e6 / (double)hz;
    *n = d->stg2_nslow; *fields = d->stg2_slowf;
}
void aaf_stage_get_back(const aaf_t *d, double *us) {
#if defined(__aarch64__)
    uint64_t hz; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
#else
    const uint64_t hz = 1000000000u;
#endif
    for (int i = 0; i < AAF_STAGES; i++) us[i] = (double)d->stg2_acc[i] * 1e6 / (double)hz;
}
void aaf_stage_get_mid(const aaf_t *d, double *us) {
#if defined(__aarch64__)
    uint64_t hz; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
#else
    const uint64_t hz = 1000000000u;
#endif
    for (int i = 0; i < AAF_STAGES; i++) us[i] = (double)d->stg3_acc[i] * 1e6 / (double)hz;
}
static inline double now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e9 + t.tv_nsec; }

// ---------------------------------------------------------------- tables
// For the timeline: SLq the slot of read q, Rq its phase against the first read's (bins mod 125), ktab the native
// samples each step of a burst spans, by the phase of its first read.
// For the demodulator, per phase d of a read (bins mod 125), stored in the order n = 73 d mod 125 (n + 1 is the
// burst after: 12 bins on; n + 14 the next read of the burst), 8 more at the end: a vector read at n holds the
// values of 8 bursts in a row.
//   the read as the first of an inner step (read i -> i + 1, k = 1 or 2 native samples):  G_k, G_m2 (-1: k = 2), G_ce (the slot
//     boundary after it: its distance x from the next read's native instant over k of the step it lies in, Q15),
//     G_ce6 (the same where the next step is the gap);
//   the read as the burst's last, before the gap (kg = 2 or 3):  G_kg, G_c6h, G_cnh (kg / 4 over k of
//     the steps on both sides: the gap's turn is the one nearest kg x their mean rate), G_ce8 (the boundary before
//     the next burst), G_h7a, G_h7b (the empty slot's share of the gap step and of the next burst's first step).
static int16_t SLq[U]; static uint8_t Rq[U], ktab[125][8], NofD[125]; static int tabs_done;
static int16_t KM[125][8] AL16;         // -1 where a burst's step is the longer of its two lengths, by its first read's phase
static int16_t KS[250][8] AL16;         // the same rows in the order a unit's bursts meet them (12 bins on each), twice over: KS[73 ph % 125 + b] = KM[(ph + 12 b) % 125]
static int16_t G_ce[133], G_ce6[133], G_ce8[133], G_c6h[133], G_cnh[133], G_h7a[133], G_h7b[133], G_m2[133]; static uint8_t G_k[133], G_kg[133]; static int16_t G_m3g[133];   // (G_m3g: the gap's step is 3 native samples long)
// The phase at a slot boundary from the reads around it, as weights on three steps (Q15), three sets: 0 the straight
// line between the two reads next to it (one weight, the others 0), 1 and 2 four reads, for NTSC and PAL.
//   GI0: the boundary after a burst's first read, on its steps 0, 1, 2 (by the first read's phase);
//   GIN: the boundary after read i = 1 .. 5, on the steps i - 1, i, i + 1 (by read i's phase);
//   GI6: the boundary after read 6, on the steps 5, 6 and the gap's (by read 6's phase);
//   GI8: the boundary before the next burst, on step 6, the gap's and the next burst's first (by read 7's phase);
//   GIH: the empty slot, on the same three.
// Why four reads: a step is the mean of the video over 45, 89 or 134 ns, and a straight phase between two reads
// keeps that mean for every slot the step touches. At the colour subcarrier (a period of 226 or 279 ns) that is a
// gain that changes from slot to slot with the pattern of the steps: the carrier came out 3.4 dB low, and 14 % of
// it (-17 dB) at other frequencies, most at fsc - 1.85 and fsc - 3.14 MHz, in the picture as a hatch on coloured
// areas. Four reads with weights that are exact for a constant frequency and fitted to the band and the carrier:
// -36 dB (PAL), -47 dB (NTSC), the carrier 0.2 dB low (py/zoh_sim3.py in the fast20 notes; micro/gitab.c checks
// these tables against it).
static int16_t GI0[3][3][133], GIN[3][3][133], GI6[3][3][133], GI8[3][3][133], GIH[3][3][133];
static int16_t CT[66];
static inline int kk(int dl) { return dl < 82 ? 1 : 2; }
// Weights c on K reads at pos (native samples) for the phase at b: sum c = 1, sum c pos = b (exact for a constant
// frequency), the rest by least squares over 0 .. 5.8 MHz with 60 times the weight around the subcarrier, a little on
// the weights' own size (lam0: noise). fsc 0: the straight line between the two reads around b.
static void gi_weights(const double *pos, int K, double b, double fsc, double lam0, double *c) {
    int j = 1; while (j < K - 1 && pos[j] < b) j++;
    for (int i = 0; i < K; i++) c[i] = 0;
    c[j - 1] = (pos[j] - b) / (pos[j] - pos[j - 1]); c[j] = (b - pos[j - 1]) / (pos[j] - pos[j - 1]);
    if (fsc <= 0 || K < 3) return;
    enum { NFQ = 96, ND = 2 };
    double N[ND][4] = {{0}}, M[ND][ND] = {{0}}, rhs[ND] = {0}, sw = 0; const int nd = K - 2;
    for (int v = 0; v < nd; v++) for (int a = 0; a < 3; a++) {     // (second differences: nothing for a line)
        double q = 1; for (int o = 0; o < 3; o++) if (o != a) q *= pos[v + a] - pos[v + o];
        N[v][v + a] = 1.0 / q;
    }
    for (int i = 0; i < NFQ; i++) {
        const double f = (i + 0.5) / NFQ * 5.8, w = 1.0 + 60.0 * exp(-((f - fsc) / 0.45) * ((f - fsc) / 0.45)), om = 2 * M_PI * f / 22.4;
        double r0r = -1, r0i = 0, er[ND] = {0}, ei[ND] = {0};
        for (int k = 0; k < K; k++) { const double cr = cos(om * (pos[k] - b)), si = sin(om * (pos[k] - b)); r0r += c[k] * cr; r0i += c[k] * si; for (int v = 0; v < nd; v++) { er[v] += N[v][k] * cr; ei[v] += N[v][k] * si; } }
        for (int v = 0; v < nd; v++) { rhs[v] -= w * (er[v] * r0r + ei[v] * r0i); for (int u = 0; u < nd; u++) M[v][u] += w * (er[v] * er[u] + ei[v] * ei[u]); }
        sw += w;
    }
    const double lam = lam0 * sw;
    for (int v = 0; v < nd; v++) for (int u = 0; u < nd; u++) { double nn = 0; for (int k = 0; k < K; k++) nn += N[v][k] * N[u][k]; M[v][u] += lam * nn; }
    for (int v = 0; v < nd; v++) { double nc = 0; for (int k = 0; k < K; k++) nc += N[v][k] * c[k]; rhs[v] -= lam * nc; }
    double s[ND] = {0};
    if (nd == 1) s[0] = rhs[0] / M[0][0];
    else { const double det = M[0][0] * M[1][1] - M[0][1] * M[1][0]; s[0] = (rhs[0] * M[1][1] - rhs[1] * M[0][1]) / det; s[1] = (M[0][0] * rhs[1] - M[1][0] * rhs[0]) / det; }
    for (int k = 0; k < K; k++) for (int v = 0; v < nd; v++) c[k] += N[v][k] * s[v];
}
// three weights (on steps of ks native samples) to Q15, their sum over the steps' lengths kept at x (the boundary's
// distance from the read the phase is counted from): a constant frequency stays constant
static void gi_q15(const double *w, const int *ks, double x, int16_t (*T)[133], int n) {
    int q[3], sum = 0, adj = -1;
    for (int i = 0; i < 3; i++) { q[i] = (int)lrint(w[i] * 32768.0); sum += q[i] * ks[i]; if (ks[i] == 1 && (adj < 0 || fabs(w[i]) > fabs(w[adj]))) adj = i; }
    if (adj >= 0) q[adj] += (int)lrint(x * 32768.0) - sum;
    for (int i = 0; i < 3; i++) T[i][n] = (int16_t)(q[i] > 32767 ? 32767 : q[i] < -32768 ? -32768 : q[i]);
}
static void gi_tables(void) {
    static const double FSC[3] = {0, 3.579545, 4.43361875};
    for (int set = 0; set < 3; set++) for (int n = 0; n < 133; n++) {
        const int d = (12 * n) % 125, km = kk((d + 82) % 125), k0 = kk(d), dn = (d + 43) % 125, k1 = kk(dn), k2 = kk((dn + 43) % 125);
        const double x = (dn - OP) / 125.0; double c[4], w[3];
        if (!set) {                                                // (exactly what the one weight was)
            const double e = G_ce[n] / 32768.0, e6 = G_ce6[n] / 32768.0, e8 = G_ce8[n] / 32768.0;
            GI0[0][0][n] = x < 0 ? G_ce[n] : 0; GI0[0][1][n] = x < 0 ? 0 : G_ce[n]; GI0[0][2][n] = 0;
            GIN[0][0][n] = 0; GIN[0][1][n] = x < 0 ? G_ce[n] : 0; GIN[0][2][n] = x < 0 ? 0 : G_ce[n];
            GI6[0][0][n] = 0; GI6[0][1][n] = x < 0 ? G_ce6[n] : 0; GI6[0][2][n] = x < 0 ? 0 : G_ce6[n];
            GI8[0][0][n] = 0; GI8[0][1][n] = G_ce8[n] < 0 ? G_ce8[n] : 0; GI8[0][2][n] = G_ce8[n] < 0 ? 0 : G_ce8[n];
            GIH[0][0][n] = 0; GIH[0][1][n] = G_h7a[n]; GIH[0][2][n] = G_h7b[n];
            (void)e; (void)e6; (void)e8;
            continue;
        }
        // after read i (phase d), next to read i + 1: reads i - 1 .. i + 2, the phase counted from read i + 1
        { const double pos[4] = {-km, 0, k0, k0 + k1}; const int ks[3] = {km, k0, k1}; gi_weights(pos, 4, k0 + x, FSC[set], 0.01, c); w[0] = -c[0]; w[1] = -(c[0] + c[1]); w[2] = c[3]; gi_q15(w, ks, x, GIN[set], n); }
        // after the burst's first read: reads 0 .. 3, from read 1
        { const double pos[4] = {0, k0, k0 + k1, k0 + k1 + k2}; const int ks[3] = {k0, k1, k2}; gi_weights(pos, 4, k0 + x, FSC[set], 0.01, c); w[0] = -c[0]; w[1] = c[2] + c[3]; w[2] = c[3]; gi_q15(w, ks, x, GI0[set], n); }
        // after read 6: reads 5, 6, 7 and the next burst's first
        { const int kg = (dn + 336) / 125; const double pos[4] = {-km, 0, k0, k0 + kg}; const int ks[3] = {km, k0, kg}; gi_weights(pos, 4, k0 + x, FSC[set], 0.01, c); w[0] = -c[0]; w[1] = -(c[0] + c[1]); w[2] = c[3]; gi_q15(w, ks, x, GI6[set], n); }
        // d as read 7's phase: reads 6, 7, the next burst's first two, from its first; the boundary before that burst
        // and the one a slot earlier, in the gap
        {
            const int kg = (d + 336) / 125, d0n = (d + 336) % 125, k0n = kk(d0n); const double x8 = (d0n - OP) / 125.0, pos[4] = {-km, 0, kg, kg + k0n}; const int ks[3] = {km, kg, k0n};
            double m[4], w8[3], wh[3];
            gi_weights(pos, 4, kg + x8, FSC[set], 0.01, c); w8[0] = -c[0]; w8[1] = -(c[0] + c[1]); w8[2] = c[3]; gi_q15(w8, ks, x8, GI8[set], n);
            // (the middle of a gap of 134 ns from reads on both sides, at a carrier with a period of 226 ns: where the
            // fit wants weights near 1 and beyond - noise times that, and past the Q15 range - it is held back)
            for (double lam = 0.01; ; lam *= 1.5) {
                double big = 0;
                gi_weights(pos, 4, kg + x8 - 1.344, FSC[set], lam, m);
                for (int i = 0; i < 3; i++) { wh[i] = GI8[set][i][n] / 32768.0 - (i == 0 ? -m[0] : i == 1 ? -(m[0] + m[1]) : m[3]); if (fabs(wh[i]) > big) big = fabs(wh[i]); }
                if (big <= 0.8 || lam > 100) break;
            }
            gi_q15(wh, ks, 1.344, GIH[set], n);
        }
    }
}
static uint8_t NR8S[256] AL16, NRES[48] AL16;                // the same for a weak signal (the classic's "strong table": 2/16 of a difference up to 10 levels, all of one from 48 on)
static uint8_t NR8[256] AL16, NRE[32] AL16;   // nr_row: the step towards the new value for a difference of -128 .. 127 (index + 128); the rest of |difference| 0 .. 31
static void tabs_init(void) {
    for (int i = 0; i < 256; i++) {                                   // (ardsp.c's table, ARDSP_TNR 6 / _LO 6 / _HI 18)
        const int df = i - 128, a = df < 0 ? -df : df; const double k = a <= 6 ? 6 / 16.0 : a >= 18 ? 1.0 : 6 / 16.0 + (1.0 - 6 / 16.0) * (a - 6) / 12.0;
        const double o = k * df; int oi = (int)(o < 0 ? o - 0.5 : o + 0.5);
        if (df != 0 && oi == 0) oi = df < 0 ? -1 : 1;                 // (always creeps towards the new value)
        NR8[i] = (uint8_t)(int8_t)oi;
        if (df >= 0 && df < 32) NRE[df] = (uint8_t)(df - oi);
    }
    for (int i = 0; i < 256; i++) {                                   // (ardsp.c's tnr_s: ARDSP_NRK 2 / _NRLO 10 / _NRHI 48)
        const int df = i - 128, a = df < 0 ? -df : df; const double k = a <= 10 ? 2 / 16.0 : a >= 48 ? 1.0 : 2 / 16.0 + (1.0 - 2 / 16.0) * (a - 10) / 38.0;
        const double o = k * df; int oi = (int)(o < 0 ? o - 0.5 : o + 0.5);
        if (df != 0 && oi == 0) oi = df < 0 ? -1 : 1;
        NR8S[i] = (uint8_t)(int8_t)oi;
        if (df >= 0 && df < 48) NRES[df] = (uint8_t)(df - oi);
    }
    if (tabs_done) return;
    for (int q = 0; q < U; q++) { SLq[q] = (int16_t)(q + q / 8); Rq[q] = (uint8_t)((168 * SLq[q]) % 125); }
    for (int d0 = 0; d0 < 125; d0++) {
        const int pp = ((d0 - 86) % 125 + 125) % 125;
        ktab[d0][0] = (uint8_t)((pp + 336) / 125);                 // the gap step into the burst
        for (int j = 1; j < 8; j++) ktab[d0][j] = (uint8_t)(((d0 + 43 * (j - 1)) % 125 + 168) / 125);
        NofD[d0] = (uint8_t)((73 * d0) % 125);
        for (int j = 0; j < 8; j++) KM[d0][j] = (int16_t)(ktab[d0][j] > (j ? 1 : 2) ? -1 : 0);
    }
    for (int i = 0; i < 250; i++) memcpy(KS[i], KM[12 * i % 125], sizeof KS[0]);
    for (int n = 0; n < 133; n++) {
        const int dl = (12 * n) % 125, k = kk(dl), dn = (dl + 43) % 125, x = dn - OP;
        G_k[n] = (uint8_t)k; G_m2[n] = (int16_t)(k == 2 ? -1 : 0);
        G_ce[n] = (int16_t)lrint(x / 125.0 / (x < 0 ? k : kk(dn)) * 32768.0);
        G_ce6[n] = (int16_t)lrint(x / 125.0 / (x < 0 ? k : (dn + 336) / 125) * 32768.0);
        const int kg = (dl + 336) / 125, d0n = (dl + 336) % 125, k0n = kk(d0n), k6 = kk((dl + 82) % 125), x8 = d0n - OP;
        G_kg[n] = (uint8_t)kg; G_m3g[n] = (int16_t)(kg == 3 ? -1 : 0);
        G_c6h[n] = (int16_t)lrint(0.25 * kg / k6 * 32768.0); G_cnh[n] = (int16_t)lrint(0.25 * kg / k0n * 32768.0);
        G_ce8[n] = (int16_t)lrint(x8 / 125.0 / (x8 < 0 ? kg : k0n) * 32768.0);
        const double cb = x8 > 0 ? x8 / 125.0 : 0.0;
        G_h7a[n] = (int16_t)lrint((1.344 - cb) / kg * 32768.0); G_h7b[n] = (int16_t)lrint(cb / k0n * 32768.0);
    }
    gi_tables();
    for (int i = 0; i < 66; i++) CT[i] = (int16_t)lrint(32767.0 * cos(2 * M_PI * i / 64.0));
    tabs_done = 1;
}
// cos of a phase (2^32 a turn), Q15
static inline int icos(uint32_t p) { const int i = (int)(p >> 26), fr = (int)((p >> 10) & 0xffff); return CT[i] + (((CT[i + 1] - CT[i]) * fr) >> 16); }
static void t1_tables(aaf_t *d) {
    for (int n = 0; n < 133; n++) d->tkg[n] = (int16_t)(uint16_t)(G_kg[n] * d->T1);
    d->foffi = (int)lrint(0.336 * d->T1); d->foff = (float)d->foffi;
}

// saturating 16-bit arithmetic as the vector unit does it (the reference kernels)
static inline int16_t sat16(int64_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
static inline int16_t qdmulh(int a, int b) { return sat16(((int64_t)2 * a * b) >> 16); }
static inline int16_t qrdmulh(int a, int b) { return sat16(((int64_t)2 * a * b + 32768) >> 16); }
static inline int16_t qrdmlah(int acc, int a, int b) { return sat16(((int64_t)acc * 65536 + (int64_t)2 * a * b + 32768) >> 16); }
static inline int16_t qrdmlsh(int acc, int a, int b) { return sat16(((int64_t)acc * 65536 - (int64_t)2 * a * b + 32768) >> 16); }
static inline int16_t qshl16(int a, int s) { return sat16((int64_t)a * (1 << s)); }

// ---------------------------------------------------------------- phase
// 64 reads (I, Q bytes; 8 bursts) -> P[read of the burst][burst], 65536 = one turn. atan of the smaller over the
// larger part (a polynomial, 6e-4 rad), the eighth of the circle from the signs. NEON: half precision floats, the
// reciprocal by the CPU's estimate (8 bits; its error is far below the reads' own). The reference does the same
// operations on a model of the half precision arithmetic, once for every (I, Q): a table.
#define AT_K 10430.378f
#define AT_C1 (0.99535859f * AT_K)
#define AT_C3 (-0.28869365f * AT_K)
#define AT_C5 (0.07934237f * AT_K)
static double h16(double x) {                                     // to the nearest half precision value, ties to even
    if (x == 0 || isnan(x) || isinf(x)) return x;
    int e; frexp(x, &e);
    double q = ldexp(1.0, e - 11); if (q < 0x1p-24) q = 0x1p-24;
    const double r = nearbyint(x / q) * q;
    return fabs(r) > 65504.0 ? (x < 0 ? -INFINITY : INFINITY) : r;
}
static double recpe16(double x) {                                 // the CPU's reciprocal estimate (FRECPE, half precision)
    if (x == 0) return signbit(x) ? -INFINITY : INFINITY;
    int e; const double m = frexp(fabs(x), &e);                   // m in [0.5, 1)
    const int a = (int)(m * 512.0) * 2 + 1, b = (1 << 19) / a, r = (b + 1) / 2;   // r in 256 .. 511: 1/m in [1, 2) x 256
    const double v = ldexp((double)r, -8 - e);
    return x < 0 ? -v : v;
}
static int16_t angle_model(int I, int Q, float dcx, float k2, float qa1, float qb) {
    const double hx = h16((double)dcx), c1 = h16((double)AT_C1), c3 = h16((double)AT_C3), c5 = h16((double)AT_C5);
    const double fx = h16((double)I - hx), fy1 = h16(h16((double)k2) + (double)Q * h16((double)qa1)), fy = h16(fy1 + fx * h16((double)qb));   // (zero and balance of Q: two fused steps)
    const int sw = fabs(fy) > fabs(fx); const double den = sw ? fy : fx, num = sw ? fx : fy;
    int a = 0;
    const double r0 = num * recpe16(den);
    if (isinf(r0)) a = r0 > 0 ? 32767 : -32768;
    else if (!isnan(r0)) {
        const double r = h16(r0), r2 = h16(r * r);
        const double t = h16(h16(h16(r2 * c5 + c3) * r2 + c1) * r);       // (the two inner steps fused: one rounding each)
        a = (int)sat16((int64_t)nearbyint(t));
    }
    const int q = (signbit(den) ? 0x8000 : 0) | (sw ? 0x4000 : 0);
    return (int16_t)((a ^ (sw ? -1 : 0)) + q);
}
// AAF_PH32: I, Q x 256 less the zero (16 bits), the smaller over the larger part in single precision (the CPU's
// reciprocal estimate), Q14; the polynomial in 16 bits.
#define A32_K1 20764                    // 2 c1 K, 8 c3 K, 32 c5 K (K = 65536 / 2 pi)
#define A32_K3 (-24089)
#define A32_K5 26482
static int16_t angle_model32(int I, int Q, int dx, int dy, int qa, int qb) {
    const int x = sat16(I * 256 - dx), y0 = sat16(Q * 256 - dy), y1 = sat16(y0 + qrdmulh(y0, qa)), y = sat16(y1 + qrdmulh(x, qb)), ax = x == -32768 ? 32767 : abs(x), ay = y == -32768 ? 32767 : abs(y);
    const int sw = ay > ax, den = sw ? y : x, num = sw ? x : y;
    int r = 0;
    if (den) { const float rc = (float)recpe16((double)den), q = (float)num * rc; r = (int16_t)(int32_t)(q * 16384.0f); }
    const int r2 = qrdmulh(r, r), q8 = (int16_t)(A32_K3 + qrdmulh(r2, A32_K5)), p2 = (int16_t)(A32_K1 + qrdmulh(r2, q8)), t = qrdmulh(r, p2);
    const int q = (den < 0 ? 0x8000 : 0) | (sw ? 0x4000 : 0);
    return (int16_t)((t ^ (sw ? -1 : 0)) + q);
}
// (Q' = (1 + a) (Q - zero) + b (I - zero): the factor of Q, and its constant term)
static inline float iq_a1(const aaf_t *d, int ant) { return 1.0f + d->iq[ant][0]; }
static inline float iq_k2(const aaf_t *d, int ant) { const float a1 = iq_a1(d, ant), z = (float)d->dcq[ant][1] * (1.0f / 256.0f); return -(a1 * z); }
static void atab_build(aaf_t *d, int ant) {
    if (!d->atab[ant]) d->atab[ant] = malloc(65536 * sizeof(int16_t));
    if (!d->atab[ant]) return;
#ifdef AAF_PH32
    for (int v = 0; v < 65536; v++) d->atab[ant][v] = angle_model32((int8_t)(v & 255), (int8_t)(v >> 8), d->dcq[ant][0], d->dcq[ant][1], d->iqq[ant][0], d->iqq[ant][1]);
#else
    for (int v = 0; v < 65536; v++) d->atab[ant][v] = angle_model((int8_t)(v & 255), (int8_t)(v >> 8), (float)d->dcq[ant][0] * (1.0f / 256.0f), iq_k2(d, ant), iq_a1(d, ant), d->iq[ant][1]);
#endif
    d->atab_ok[ant] = 1;
}
INL void phases_c(const aaf_t *d, const uint8_t *s, int16_t (*P)[8], int ant) {
    const int16_t *at = d->atab[ant];
    for (int m = 0; m < 8; m++) for (int j = 0; j < 8; j++) { uint16_t v; memcpy(&v, s + 2 * (8 * m + j), 2); P[j][m] = at[AAF_LE16(v)]; }
}
#ifdef AAF_FP16
static inline __attribute__((always_inline)) void phases_neon(const aaf_t *d, const uint8_t *s, int16_t (*P)[8], int ant) {
    const float16x8_t c1 = vdupq_n_f16(AT_C1), c3 = vdupq_n_f16(AT_C3), c5 = vdupq_n_f16(AT_C5), dcx = vcvtq_n_f16_s16(vdupq_n_s16(d->dcq[ant][0]), 8);
    const uint16x8_t kc = vdupq_n_u16(0xc000); const float16x8_t k2 = vdupq_n_f16((float16_t)iq_k2(d, ant)), qa1 = vdupq_n_f16((float16_t)iq_a1(d, ant)), qb = vdupq_n_f16((float16_t)d->iq[ant][1]);
    const int16x8x4_t a = vld4q_s16((const int16_t *)s), b = vld4q_s16((const int16_t *)s + 32);
#define EACH _Pragma("GCC unroll 4") for (int j = 0; j < 4; j++)
#pragma GCC unroll 2
    for (int h = 0; h < 2; h++) {
        int16x8_t v[4], xi[4], yi[4], t[4]; float16x8_t fx[4], fy[4], den[4], num[4], r[4], r2[4], pl[4]; uint16x8_t sw[4], q[4];
        EACH v[j] = h ? vuzp2q_s16(a.val[j], b.val[j]) : vuzp1q_s16(a.val[j], b.val[j]);
        EACH xi[j] = vshlq_n_s16(v[j], 8);
        EACH yi[j] = vshrq_n_s16(v[j], 8);
        EACH fx[j] = vcvtq_n_f16_s16(xi[j], 8);
        EACH fy[j] = vcvtq_f16_s16(yi[j]);
        EACH fx[j] = vsubq_f16(fx[j], dcx);
        EACH fy[j] = vfmaq_f16(k2, fy[j], qa1);
        EACH fy[j] = vfmaq_f16(fy[j], fx[j], qb);
        EACH sw[j] = vcagtq_f16(fy[j], fx[j]);
        EACH den[j] = vbslq_f16(sw[j], fy[j], fx[j]);
        EACH num[j] = vbslq_f16(sw[j], fx[j], fy[j]);
        EACH r[j] = vrecpeq_f16(den[j]);
        EACH q[j] = vsriq_n_u16(vreinterpretq_u16_f16(den[j]), sw[j], 1);
        EACH r[j] = vmulq_f16(num[j], r[j]);
        EACH q[j] = vandq_u16(q[j], kc);
        EACH r2[j] = vmulq_f16(r[j], r[j]);
        EACH pl[j] = vfmaq_f16(c3, r2[j], c5);
        EACH pl[j] = vfmaq_f16(c1, pl[j], r2[j]);
        EACH pl[j] = vmulq_f16(pl[j], r[j]);
        EACH t[j] = vcvtnq_s16_f16(pl[j]);
        EACH t[j] = veorq_s16(t[j], vreinterpretq_s16_u16(sw[j]));
        EACH t[j] = vaddq_s16(t[j], vreinterpretq_s16_u16(q[j]));
        EACH vst1q_s16(P[j + 4 * h], t[j]);
    }
#undef EACH
}
#endif
#if defined(AAF_NEON) && defined(AAF_PH32)
INL void phases_neon(const aaf_t *d, const uint8_t *s, int16_t (*P)[8], int ant) {
    const int16x8_t dx = vdupq_n_s16(d->dcq[ant][0]), dy = vdupq_n_s16(d->dcq[ant][1]), k1 = vdupq_n_s16(A32_K1), k3 = vdupq_n_s16(A32_K3), k5 = vdupq_n_s16(A32_K5);
    const uint16x8_t kc = vdupq_n_u16(0xc000), hi = vdupq_n_u16(0xff00); const int16x8_t qa = vdupq_n_s16(d->iqq[ant][0]), qb = vdupq_n_s16(d->iqq[ant][1]);
    const int16x8x4_t a = vld4q_s16((const int16_t *)s), b = vld4q_s16((const int16_t *)s + 32);
#define EACH _Pragma("GCC unroll 4") for (int j = 0; j < 4; j++)
#pragma GCC unroll 2
    for (int h = 0; h < 2; h++) {
        int16x8_t v[4], x[4], y[4], den[4], num[4], r[4], r2[4], t[4]; uint16x8_t sw[4], q[4]; float32x4_t fd[4][2], fn[4][2];
        EACH v[j] = h ? vuzp2q_s16(a.val[j], b.val[j]) : vuzp1q_s16(a.val[j], b.val[j]);
        EACH x[j] = vshlq_n_s16(v[j], 8);
        EACH y[j] = vreinterpretq_s16_u16(vandq_u16(vreinterpretq_u16_s16(v[j]), hi));
        EACH x[j] = vqsubq_s16(x[j], dx);
        EACH y[j] = vqsubq_s16(y[j], dy);
        EACH y[j] = vqaddq_s16(y[j], vqrdmulhq_s16(y[j], qa));
        EACH y[j] = vqaddq_s16(y[j], vqrdmulhq_s16(x[j], qb));
        EACH sw[j] = vcgtq_s16(vqabsq_s16(y[j]), vqabsq_s16(x[j]));
        EACH den[j] = vbslq_s16(sw[j], y[j], x[j]);
        EACH num[j] = vbslq_s16(sw[j], x[j], y[j]);
        EACH { fd[j][0] = vcvtq_f32_s32(vmovl_s16(vget_low_s16(den[j]))); fd[j][1] = vcvtq_f32_s32(vmovl_high_s16(den[j])); }
        EACH { fn[j][0] = vcvtq_f32_s32(vmovl_s16(vget_low_s16(num[j]))); fn[j][1] = vcvtq_f32_s32(vmovl_high_s16(num[j])); }
        EACH { fd[j][0] = vrecpeq_f32(fd[j][0]); fd[j][1] = vrecpeq_f32(fd[j][1]); }
        EACH q[j] = vandq_u16(vsriq_n_u16(vreinterpretq_u16_s16(den[j]), sw[j], 1), kc);
        EACH { fn[j][0] = vmulq_f32(fn[j][0], fd[j][0]); fn[j][1] = vmulq_f32(fn[j][1], fd[j][1]); }
        EACH r[j] = vuzp1q_s16(vreinterpretq_s16_s32(vcvtq_n_s32_f32(fn[j][0], 14)), vreinterpretq_s16_s32(vcvtq_n_s32_f32(fn[j][1], 14)));
        EACH r2[j] = vqrdmulhq_s16(r[j], r[j]);
        EACH t[j] = vaddq_s16(vqrdmulhq_s16(r2[j], k5), k3);
        EACH t[j] = vaddq_s16(vqrdmulhq_s16(r2[j], t[j]), k1);
        EACH t[j] = vqrdmulhq_s16(r[j], t[j]);
        EACH t[j] = veorq_s16(t[j], vreinterpretq_s16_u16(sw[j]));
        EACH t[j] = vaddq_s16(t[j], vreinterpretq_s16_u16(q[j]));
        EACH vst1q_s16(P[j + 4 * h], t[j]);
    }
#undef EACH
}
#endif
HOT static void phases_unit(aaf_t *d, const uint8_t *s, int16_t (*PBu)[8][8], int g0, int ng, int ant) {
#ifdef AAF_NEON
    if (!d->ref) { for (int g = g0; g < ng; g++) phases_neon(d, s + 2 * 8 * (g < 31 ? 8 * g : 244), PBu[g], ant); return; }
#endif
    if (!d->atab_ok[ant]) atab_build(d, ant);
    for (int g = g0; g < ng; g++) phases_c(d, s + 2 * 8 * (g < 31 ? 8 * g : 244), PBu[g], ant);
}
// a unit's phases in time order (the timeline's evidence wants them so)
// one group's phases (g: 0 .. 30, 31 = the last 8 bursts)
KRN void phases_k(aaf_t *d, const uint8_t *raw, int g, int16_t (*P)[8], int ant) {
    const uint8_t *s = raw + (g < 31 ? 128 * g : 16 * 244);
#ifdef AAF_NEON
    if (!d->ref) { phases_neon(d, s, P, ant); return; }
#endif
    if (!d->atab_ok[ant]) atab_build(d, ant);
    phases_c(d, s, P, ant);
}
// The zero of an antenna's reads: the mean of I and of Q (the carrier turns many times in a unit). Every unit at the
// start, then one in 8; the last 2048 of them count. What the phases use moves in steps of 1/16, and seldom.
// The reads' I / Q balance (measured on this receiver's stream recordings, zero removed): antenna A's I is 3.7 % larger
// than its Q and the two are 4.2 degrees short of a right angle; antenna B's (the taps swapped) 0.7 % smaller and
// 3.4 degrees. On an FM carrier that is an image 28 dB down, a phase error turning at twice the carrier's own rate:
// noise of 0.05 MHz rms that does not depend on the signal level (video SNR 37.6 -> 42.8 dB on a strong signal).
static const double IQ_DEF[2][2] = {{0.0395, -0.0740}, {-0.0055, -0.0602}};
static void iq_put(aaf_t *d, int ant, double a, double b) {
    d->iq[ant][0] = (float)a; d->iq[ant][1] = (float)b;
    d->iqq[ant][0] = (int16_t)lrint(a * 32768.0); d->iqq[ant][1] = (int16_t)lrint(b * 32768.0);
    d->atab_ok[ant] = 0;
}
static void iq_init(aaf_t *d) {
    for (int a = 0; a < 2; a++) {
        const double qa = d->iq_mode ? IQ_DEF[a][0] : 0, qb = d->iq_mode ? IQ_DEF[a][1] : 0, cc = 1.0 / sqrt(1.0 + qb * qb);
        iq_put(d, a, qa, qb); d->iq_x[a] = -qb * cc; d->iq_r[a] = (1.0 + qa) * cc * (1.0 + qa) * cc; d->iq_n[a] = 0;
    }
}
static void dc_take(aaf_t *d, int ant, const uint8_t *raw) {
    const int k = d->dck[ant]++;
    if (k >= 64 && (k & 7)) return;
    int32_t si = 0, sq = 0;
    // (env_only: the pair stream's chain B, its samples one on in the pairs - the envelope's windows alone, every second
    // read from raw; no zero (the pairs' zeros are off already), no I / Q learning: the sums would read past the end)
    if (d->env_only) { if (!(k < 64 ? !(k & 3) : !(k & 31))) return; } else
#ifdef AAF_NEON
    if (!d->ref) {
        int32x4_t ai = vdupq_n_s32(0), aq = vdupq_n_s32(0);
        for (int i = 0; i < 2 * U; i += 16) { const int16x8_t v = vreinterpretq_s16_u8(vld1q_u8(raw + i)); ai = vpadalq_s16(ai, vshrq_n_s16(vshlq_n_s16(v, 8), 8)); aq = vpadalq_s16(aq, vshrq_n_s16(v, 8)); }
        si = vaddvq_s32(ai); sq = vaddvq_s32(aq);
    } else
#endif
    for (int i = 0; i < U; i++) { si += (int8_t)raw[2 * i]; sq += (int8_t)raw[2 * i + 1]; }
    if (k < 64 ? !(k & 3) : !(k & 31)) {   // The envelope (a unit in 32), as ardsp's DMA plan takes it: windows of 15 reads (every second one), one window in 120 reads.
        // FM has a constant envelope: its spread inside a window is noise where the picture is flat, the 20th percentile
        // of the windows' spreads the measure (C/N = -20 log - 3 dB). The reads' I / Q balance from the same windows: I
        // and Q of a clean carrier have the same power and no correlation.
        // (env_nq: the pair stream's samples have their zero and I / Q balance off already - pf_alt_dc - taking the
        // balance off again put a ripple of its own on the envelope: its C/N read under mode 59's for the same chain)
        const float zi = d->env_nq ? 0.0f : (float)d->dcq[ant][0] * (1.0f / 256.0f), zq = d->env_nq ? 0.0f : (float)d->dcq[ant][1] * (1.0f / 256.0f), qa = d->env_nq ? 0.0f : d->iq[ant][0], qb = d->env_nq ? 0.0f : d->iq[ant][1];
        float sm = 0; int nw = 0, nc = 0; double sii = 0, sqq = 0, sxy = 0; int sn = 0;
        for (int wb = 8; wb + 30 <= U; wb += 120) {
            float s1 = 0, s2 = 0, li = 0, lq = 0, lx = 0; int clip = 0;
            for (int j = 0; j < 15; j++) {
                const int I = (int8_t)raw[2 * (wb + 2 * j)], Q = (int8_t)raw[2 * (wb + 2 * j) + 1];
                const float x = (float)I - zi, y0 = (float)Q - zq, y = y0 + qa * y0 + qb * x, a2 = x * x + y * y;
                s1 += sqrtf(a2); s2 += a2; li += x * x; lq += y0 * y0; lx += x * y0; clip += I >= 126 || I <= -126 || Q >= 126 || Q <= -126;
            }
            const float mean = s1 * (1.0f / 15), var = s2 * (1.0f / 15) - mean * mean;
            sm += mean; nw++; nc += clip;
            if (mean < 4) continue;
            if (!clip && mean > 0.6f * d->envm[ant]) { sii += (double)li; sqq += (double)lq; sxy += (double)lx; sn += 15; }
            int b = (int)(sqrtf(var > 0 ? var : 0) / mean * 200.0f); if (b > 63) b = 63;
            d->rhist[ant][b]++; d->rtot[ant]++; d->wf_ps[ant] += s2;
        }
        const float m = sm / (float)nw;
        if (k == 0) d->envm[ant] = m; else d->envm[ant] += 0.25f * (m - d->envm[ant]);
        d->clipq += 0.25f * ((float)nc / (float)(15 * nw) - d->clipq); d->clipc[ant] += 0.25f * ((float)nc / (float)(15 * nw) - d->clipc[ant]);
        if (d->rtot[ant] >= 32) {
            int acc = 0, b = 0;
            while (b < 63 && (acc += d->rhist[ant][b]) * 5 < d->rtot[ant]) b++;
            const float r = ((float)b + 0.5f) / 200.0f;
            if (!d->rip_ok[ant]) { d->rip[ant] = r; d->rip_ok[ant] = 1; } else d->rip[ant] += 0.25f * (r - d->rip[ant]);
            // (the same windows' power, and the noise's in it: fade_scan)
            const float lv = d->wf_ps[ant] / (15.0f * (float)d->rtot[ant]), no = 2.0f * r * r * lv;
            if (d->wf_lv[ant] <= 0) { d->wf_lv[ant] = lv; d->wf_no[ant] = no; } else { d->wf_lv[ant] += 0.25f * (lv - d->wf_lv[ant]); d->wf_no[ant] += 0.25f * (no - d->wf_no[ant]); }
            d->wf_ps[ant] = 0;
            memset(d->rhist[ant], 0, sizeof d->rhist[ant]); d->rtot[ant] = 0;
        }
        // (the balance follows what is measured on a clean carrier, slowly, and stays near the built-in numbers)
        if (sn >= 150 && sqq > 0 && sii > 0 && d->rip_ok[ant] && d->rip[ant] < 0.06f && !d->env_sw && !d->env_only) {
            const double r = sii / sqq, x = sxy / sqrt(sii * sqq);
            if (r > 0.8 && r < 1.3 && x > -0.2 && x < 0.2) {
                d->iq_r[ant] += 0.004 * (r - d->iq_r[ant]); d->iq_x[ant] += 0.004 * (x - d->iq_x[ant]);
                if (d->iq_n[ant] < 1000000) d->iq_n[ant]++;
                if (d->iq_mode == 2 && d->iq_n[ant] >= 250 && !(d->iq_n[ant] & 31)) {
                    const double g = sqrt(d->iq_r[ant]), cc = sqrt(1.0 - d->iq_x[ant] * d->iq_x[ant]);
                    double na = g / cc - 1.0, nb = -d->iq_x[ant] / cc; const double a0 = IQ_DEF[ant][0], b0 = IQ_DEF[ant][1];
                    na = na < a0 - 0.02 ? a0 - 0.02 : na > a0 + 0.02 ? a0 + 0.02 : na; nb = nb < b0 - 0.02 ? b0 - 0.02 : nb > b0 + 0.02 ? b0 + 0.02 : nb;
                    if (fabs(na - (double)d->iq[ant][0]) > 0.003 || fabs(nb - (double)d->iq[ant][1]) > 0.003) iq_put(d, ant, na, nb);
                }
            }
        }
    }
    if (d->env_only) return;
    if (d->dcw[ant] >= 2048) { d->dcs[ant][0] -= d->dcs[ant][0] / 2048; d->dcs[ant][1] -= d->dcs[ant][1] / 2048; } else d->dcw[ant]++;
    d->dcs[ant][0] += si; d->dcs[ant][1] += sq;
    const int n = ++d->dca[ant];
    if (n != 1 && n != 4 && n != 16 && n != 64 && (n & 255)) return;
    int ch = 0;
    for (int c = 0; c < 2; c++) {
        const int64_t den = (int64_t)d->dcw[ant] * U, num = d->dcs[ant][c] * 256;
        const int e = (int)((num >= 0 ? num + den / 2 : num - den / 2) / den);       // the mean x 256
        if (n == 1 || abs(e - d->dcq[ant][c]) >= 12) { const int q = (e >= 0 ? e + 8 : e - 8) / 16 * 16; if (q != d->dcq[ant][c]) { d->dcq[ant][c] = (int16_t)q; ch = 1; } }
    }
    if (ch) d->atab_ok[ant] = 0;
}
// a group's phases (row j: read j of its 8 bursts) in read order
static inline void an_group(const int16_t (*P)[8], int16_t *o) {
#ifdef AAF_NEON
    int16x8_t r[8], a[8];
#pragma GCC unroll 8
    for (int i = 0; i < 8; i++) r[i] = vld1q_s16(P[i]);
#pragma GCC unroll 4
    for (int i = 0; i < 4; i++) { a[i] = vzip1q_s16(r[i], r[i + 4]); a[i + 4] = vzip2q_s16(r[i], r[i + 4]); }
#pragma GCC unroll 2
    for (int h = 0; h < 2; h++) {
        const int16x8_t b0 = vzip1q_s16(a[4 * h], a[4 * h + 2]), b1 = vzip2q_s16(a[4 * h], a[4 * h + 2]), b2 = vzip1q_s16(a[4 * h + 1], a[4 * h + 3]), b3 = vzip2q_s16(a[4 * h + 1], a[4 * h + 3]);
        vst1q_s16(o + 32 * h, vzip1q_s16(b0, b2)); vst1q_s16(o + 32 * h + 8, vzip2q_s16(b0, b2)); vst1q_s16(o + 32 * h + 16, vzip1q_s16(b1, b3)); vst1q_s16(o + 32 * h + 24, vzip2q_s16(b1, b3));
    }
#else
    for (int m = 0; m < 8; m++) for (int j = 0; j < 8; j++) o[8 * m + j] = P[j][m];
#endif
}
HOT static void pb_an(aaf_t *d, int16_t (*PBu)[8][8]) {
    for (int g = 0; g < NGRP; g++) an_group((const int16_t (*)[8])PBu[g], d->an + 64 * (g < 31 ? g : 0) + (g < 31 ? 0 : 8 * 244));   // (the last group: bursts 244 .. 251, four of them again)
    for (int i = U; i < U + 16; i++) d->an[i] = d->an[U - 1];
}

// ---------------------------------------------------------------- timeline
static inline int16_t med7(const int16_t *p) {
    int16_t v[7]; memcpy(v, p, sizeof v);
#define CX(a, b) do { const int16_t lo = v[a] < v[b] ? v[a] : v[b], hi = v[a] < v[b] ? v[b] : v[a]; v[a] = lo; v[b] = hi; } while (0)
    CX(0, 5); CX(0, 3); CX(1, 6); CX(2, 4); CX(0, 1); CX(3, 5); CX(2, 6); CX(2, 3); CX(3, 6); CX(4, 5); CX(1, 4); CX(1, 3); CX(3, 4);
#undef CX
    return v[3];
}
// per step q (into read q, 1 .. U-1): the price of taking it for k = 1 .. 4 native samples: |a - k ref|, ref the
// median of 7 steps around (most steps are one native sample), held at a quarter turn; 255 = a quarter turn
static void ev_step(const int16_t *an, int q, uint8_t *e) {
    int16_t w[7];
    for (int i = 0; i < 7; i++) { int s = q - 3 + i; s = s < 1 ? 1 : s > U - 1 ? U - 1 : s; w[i] = (int16_t)(an[s] - an[s - 1]); }
    const int16_t ref = med7(w), aq = w[3];
    for (int k = 1; k <= 4; k++) {
        int dd = (int16_t)(aq - k * ref); dd = dd < 0 ? -dd : dd; dd = dd > 16384 ? 16384 : dd;
        dd >>= 6; e[k - 1] = (uint8_t)(dd > 255 ? 255 : dd);
    }
}
// A step has one of two lengths by its place in the burst (the gap's: 2 or 3, the others: 1 or 2). Kept per step: the
// longer one's price less the shorter one's (dl), and the shorter ones' sum (ev_lo): a phase's cost is ev_lo + the
// dl of its longer steps.
static inline void ev_one(aaf_t *d, int q) {
    uint8_t e[4]; ev_step(d->an, q, e);
    const int lo = (q & 7) ? 1 : 2;
    int16_t *dl = &d->dl[0][0];
    dl[q] = (int16_t)(e[lo] - e[lo - 1]); d->ev_lo += e[lo - 1];
}
#ifdef AAF_NEON
// The same for the steps qa .. U - 5 (qa = 4 mod 8), 8 at a time; returns the shorter ones' sum. The seven steps around one are
// two threes and the last; a three put in order serves twice, as the first of one step's and the second of the step 3
// on, so each is ordered once: out of two ordered threes the 3rd and the 4th of the six, and the seventh between them.
// (an is read up to 14 past the last of these: pb_an's margin.)
INL int32_t ev_steps(aaf_t *d, int qa) {
    static const uint8_t gapl[8] = {0, 0, 0, 0, 255, 0, 0, 0};           // (the lane of a burst's first step: q = 4 mod 8 at lane 0)
    const uint8x8_t gm = vld1_u8(gapl); const int16_t *an = d->an; int16_t *o = &d->dl[0][0]; uint16x8_t acc = vdupq_n_u16(0);   // (251 prices of 255 at the most: they fit)
    typedef struct { int16x8_t a, b, c; } three;
#define ST(q) vsubq_s16(vld1q_s16(an + (q)), vld1q_s16(an + (q) - 1))
#define TH(t, w0, w1) do { const int16x8_t x = w0, y = vextq_s16(w0, w1, 1), z = vextq_s16(w0, w1, 2), l = vminq_s16(x, y), h = vmaxq_s16(x, y), m = vminq_s16(h, z); \
        t.c = vmaxq_s16(h, z); t.a = vminq_s16(l, m); t.b = vmaxq_s16(l, m); } while (0)
    int16x8_t W0 = ST(qa - 3), W1 = ST(qa + 5); three A; TH(A, W0, W1);
    for (int q = qa; q < U - 4; q += 8) {
        const int16x8_t W2 = ST(q + 13); three N; TH(N, W1, W2);
        const int16x8_t Ba = vextq_s16(A.a, N.a, 3), Bb = vextq_s16(A.b, N.b, 3), Bc = vextq_s16(A.c, N.c, 3), aq = vextq_s16(W0, W1, 3), v6 = vextq_s16(W0, W1, 6);
        const int16x8_t m3 = vminq_s16(vminq_s16(A.c, Bc), vminq_s16(vmaxq_s16(A.a, Bb), vmaxq_s16(A.b, Ba)));
        const int16x8_t m4 = vmaxq_s16(vmaxq_s16(A.a, Ba), vmaxq_s16(vminq_s16(A.b, Bc), vminq_s16(A.c, Bb)));
        const int16x8_t r1 = vmaxq_s16(m3, vminq_s16(v6, m4)), d1 = vsubq_s16(aq, r1), d2 = vsubq_s16(d1, r1), d3 = vsubq_s16(d2, r1);
#define EK(x) vqshrun_n_s16(vqabsq_s16(x), 6)                              // (the hold at a quarter turn, 16384 >> 6, is over the 255 already)
        const uint8x8_t e1 = EK(d1), e2 = EK(d2), e3 = EK(d3), lo = vbsl_u8(gm, e2, e1), hi = vbsl_u8(gm, e3, e2);
#undef EK
        vst1q_s16(o + q, vreinterpretq_s16_u16(vsubl_u8(hi, lo))); acc = vaddw_u8(acc, lo);
        W0 = W1; W1 = W2; A = N;
    }
#undef TH
#undef ST
    return (int32_t)vaddlvq_u16(acc);
}
#endif
HOT static void tl_evidence(aaf_t *d) {
    d->ev_lo = 0; d->dl[0][0] = 0;
#ifdef AAF_NEON
    if (!d->ref) {
        for (int q = 1; q < 4; q++) ev_one(d, q);                                // (the ends one by one: their windows are cut)
        for (int q = U - 4; q < U; q++) ev_one(d, q);
        d->ev_lo += ev_steps(d, 4);
        return;
    }
#endif
    for (int q = 1; q < U; q++) ev_one(d, q);
}
// The same for a unit's last 32 bursts only (220 .. 251; the phases of groups 27 .. 31 are in PBu): what the count of
// a stretch from the unit's tail needs, at an eighth of the price. dl of those bursts as tl_evidence leaves it; the
// other bursts' dl and ev_lo are not this unit's afterwards.
#define TAILB 32
HOT static void tl_evidence_tail(aaf_t *d, int16_t (*PBu)[8][8]) {
    for (int g = 27; g < NGRP; g++) an_group((const int16_t (*)[8])PBu[g], d->an + 8 * (g < 31 ? 8 * g : 244));
    for (int i = U; i < U + 16; i++) d->an[i] = d->an[U - 1];
    const int qa = 8 * (NBUR - TAILB) - 4;
#ifdef AAF_NEON
    if (!d->ref) {
        for (int q = U - 4; q < U; q++) ev_one(d, q);
        ev_steps(d, qa);
        return;
    }
#endif
    for (int q = qa; q < U; q++) ev_one(d, q);
}
// burst b's cost with its first read at phase ph (less its share of ev_lo), for n phases 14 bins apart
INL void bcosts(const aaf_t *d, int b, int ph, int n, int32_t *cb) {
#ifdef AAF_NEON
    if (!d->ref) {
        const int16x8_t D = vld1q_s16(d->dl[b]);
        for (int s = 0; s < n; s++) { cb[s] = vaddlvq_s16(vandq_s16(D, vld1q_s16(KM[ph]))); ph += 14; ph -= 125 & -(ph >= 125); }
        return;
    }
#endif
    for (int s = 0; s < n; s++) {
        int32_t c = 0;
        for (int j = 0; j < 8; j++) if (KM[ph][j]) c += d->dl[b][j];
        cb[s] = c; ph += 14; ph -= 125 & -(ph >= 125);
    }
}
// n bursts' cost from burst b on (less their share of ev_lo), the first one's first read at phase ph; cost3: at ph - 1,
// ph and ph + 1. The bursts' rows lie one after the other in KS, 125 at the most before they start over.
static inline int32_t costs(const aaf_t *d, int b, int n, int ph) {
    int32_t c = 0;
#ifdef AAF_NEON
    if (!d->ref) {
        const int16_t *D = d->dl[b], *K = KS[NofD[ph]]; int32x4_t acc = vdupq_n_s32(0);
        while (n > 0) {
            const int m = n > 125 ? 125 : n; const int16_t *k = K; int i = 0;
            int16x8_t a = vdupq_n_s16(0);                        // (a price is under 256: 125 of them fit)
            for (; i + 4 <= m; i += 4, D += 32, k += 32)
                a = vaddq_s16(vaddq_s16(vaddq_s16(vaddq_s16(a, vandq_s16(vld1q_s16(D), vld1q_s16(k))), vandq_s16(vld1q_s16(D + 8), vld1q_s16(k + 8))), vandq_s16(vld1q_s16(D + 16), vld1q_s16(k + 16))), vandq_s16(vld1q_s16(D + 24), vld1q_s16(k + 24)));
            for (; i < m; i++, D += 8, k += 8) a = vaddq_s16(a, vandq_s16(vld1q_s16(D), vld1q_s16(k)));
            acc = vpadalq_s16(acc, a); n -= m;
        }
        return vaddvq_s32(acc);
    }
#endif
    for (; n > 0; n--, b++) { int32_t cb; bcosts(d, b, ph, 1, &cb); c += cb; ph += 12; ph -= 125 & -(ph >= 125); }
    return c;
}
static inline void cost3(const aaf_t *d, int b, int n, int ph, int32_t c[3]) {
    const int p0 = ph ? ph - 1 : 124, p2 = ph < 124 ? ph + 1 : 0;
#ifdef AAF_NEON
    if (!d->ref) {
        const int16_t *D = d->dl[b], *const K0 = KS[NofD[p0]], *const K1 = KS[NofD[ph]], *const K2 = KS[NofD[p2]];
        int32x4_t s0 = vdupq_n_s32(0), s1 = s0, s2 = s0;
        while (n > 0) {
            const int m = n > 125 ? 125 : n; const int16_t *k0 = K0, *k1 = K1, *k2 = K2; int16x8_t a0 = vdupq_n_s16(0), a1 = a0, a2 = a0;
#pragma GCC unroll 2
            for (int i = 0; i < m; i++, D += 8, k0 += 8, k1 += 8, k2 += 8) {
                const int16x8_t x = vld1q_s16(D);
                a0 = vaddq_s16(a0, vandq_s16(x, vld1q_s16(k0))); a1 = vaddq_s16(a1, vandq_s16(x, vld1q_s16(k1))); a2 = vaddq_s16(a2, vandq_s16(x, vld1q_s16(k2)));
            }
            s0 = vpadalq_s16(s0, a0); s1 = vpadalq_s16(s1, a1); s2 = vpadalq_s16(s2, a2); n -= m;
        }
        c[0] = vaddvq_s32(s0); c[1] = vaddvq_s32(s1); c[2] = vaddvq_s32(s2);
        return;
    }
#endif
    c[0] = costs(d, b, n, p0); c[1] = costs(d, b, n, ph); c[2] = costs(d, b, n, p2);
}
HOT static int tl_cost(const aaf_t *d, int v) { return d->ev_lo + costs(d, 0, NBUR, ((v % 125) + 125) % 125); }   // (a burst's first read: 12 bins after the one before)
// (the decoding threads' scratch: aa_work.h. aaf_frame and the stages' threads get theirs at their entry)
typedef struct { uint8_t place[NBUR][9], place2[NBUR][24 + 1]; int32_t sb[1024 + 8] __attribute__((aligned(16))); int16_t cst[9][NBUR] AL16, acq[2 * 8 * 125] AL16; } aaf_work_t;
AA_WORK(aaf_work, aaf_work_t)
// The best of all 125 phases. From one phase to the next only the reads that cross an edge between the two lengths
// change: a burst's step j is the longer one with the burst's first read in a run of phases, KM, 86 long for the gap's
// step (from 0) and 43 for the others (from -43 j; the run before begins where this one ends). Bursts 125 apart have the
// same phase, so their prices are added first, and the burst whose step j crosses at phase v is 73 (run's start - v).
#define ACQ_AT(ph) (((ph) * 73) % 125 * 8)
HOT static int tl_acquire(const aaf_t *d, int *cmin) {
    int best = 0, bc = tl_cost(d, 0), c = bc;
    if (d->ref) { for (int v = 1; v < 125; v++) { c = tl_cost(d, v); if (c < bc) { bc = c; best = v; } } if (cmin) *cmin = bc; return best; }
    int16_t *const E = aaf_work_get()->acq; const int16_t *const D = d->dl[0];
    for (int i = 0; i < 8 * 125; i++) E[i] = (int16_t)(D[i] + D[i + 8 * 125]);
    for (int i = 0; i < 8 * (NBUR - 250); i++) E[i] = (int16_t)(E[i] + D[i + 8 * 250]);
    memcpy(E + 8 * 125, E, 8 * 125 * sizeof *E);
    for (int v = 1, n = 125 - 73; v < 125; v++) {
        const int16_t *const e = E + 8 * n;
        c += e[ACQ_AT(0)] - e[ACQ_AT(86)];
#define ACQ_J(j) c += e[ACQ_AT(375 - 43 * (j)) + (j)] - e[ACQ_AT(375 - 43 * ((j) - 1)) + (j)]
        ACQ_J(1); ACQ_J(2); ACQ_J(3); ACQ_J(4); ACQ_J(5); ACQ_J(6); ACQ_J(7);
#undef ACQ_J
        if (c < bc) { bc = c; best = v; }
        n -= 73; n += 125 & -(n < 0);
    }
    if (cmin) *cmin = bc;
    return best;
}
// The jumps inside a unit: states s = 0 .. S (stretch so far, never falling), bursts in turn. C: the stretch total by
// the stamps (-1: unknown); what is left over is the unit change's. Returns the jumps (burst, c) and *rest.
static void pf_thread(void);          // (the pair streams', aaf_pairs.inc)
// the bursts b0 .. b1 - 1, the first one's first read at phase ph: their costs with s = 0 .. S steps before them
HOT static void place_costs(const aaf_t *d, int ph, int S, int b0, int b1, int16_t (*o)[NBUR]) {
    for (int s = 0; s <= S; s++) {
        int i = NofD[ph], b = b0; int16_t *const c = o[s];
#ifdef AAF_NEON
        if (!d->ref) for (; b + 8 <= b1; b += 8, i += 8) {       // (KS holds the rows twice over: 8 of them from any of the first 125)
            i -= 125 & -(i >= 125); const int16_t *D = d->dl[b], *K = KS[i];
#define R(k) vandq_s16(vld1q_s16(D + 8 * (k)), vld1q_s16(K + 8 * (k)))
            vst1q_s16(c + b, vpaddq_s16(vpaddq_s16(vpaddq_s16(R(0), R(1)), vpaddq_s16(R(2), R(3))), vpaddq_s16(vpaddq_s16(R(4), R(5)), vpaddq_s16(R(6), R(7)))));
#undef R
        }
#endif
        for (; b < b1; b++, i++) { i -= 125 & -(i >= 125); int v = 0; for (int j = 0; j < 8; j++) v += d->dl[b][j] & KS[i][j]; c[b] = (int16_t)v; }
        ph += 14; ph -= 125 & -(ph >= 125);
    }
}
// the search itself, for a number of states known when it is compiled
INL void place_run(const int16_t (*cst)[NBUR], const int S, int32_t *out, uint8_t (*const bp)[9]) {
    int32_t best[9]; best[0] = cst[0][0];
    for (int s = 1; s <= S; s++) best[s] = 1 << 29;
    for (int b = 1; b < NBUR; b++) {
        int32_t m = best[0]; int mi = 0;                         // the best of the states below s
        best[0] = m + cst[0][b];
#pragma GCC unroll 8
        for (int s = 1; s <= S; s++) {
            const int32_t o = best[s], j = m + LAM; const int up = j < o;
            bp[b][s] = (uint8_t)(up ? mi : s); best[s] = (up ? j : o) + cst[s][b];
            mi = o < m ? s : mi; m = o < m ? o : m;
        }
    }
    for (int s = 0; s <= S; s++) out[s] = best[s];
}
HOT static int tl_place(const aaf_t *d, int v0, int C, int fb, int fc, jump_t *jmp, int *rest, int32_t *cost) {
    const int S = C < 0 ? 8 : C > 8 ? 8 : C;
    aaf_work_t *const w = aaf_work_get(); int32_t best[9]; uint8_t (*const bp)[9] = w->place;   // (scratch: per thread - decoders and the pipeline's stages run side by side)
    const int ph = v0 % 125, bj = fb >= 1 && fb < NBUR ? fb : NBUR;
    place_costs(d, ph, S, 0, bj, w->cst);
    if (bj < NBUR) place_costs(d, (ph + 12 * bj + 14 * fc) % 125, S, bj, NBUR, w->cst);   // (a jump known beforehand: not a state's)
    const int16_t (*const cst)[NBUR] = (const int16_t (*)[NBUR])w->cst;
    if (S == 2) place_run(cst, 2, best, bp); else if (S == 1) place_run(cst, 1, best, bp); else if (S == 3) place_run(cst, 3, best, bp); else place_run(cst, S, best, bp);
    if (C >= 0 && C <= 8) for (int s = 0; s <= S; s++) if (s != C) best[s] += LAM_UC;
    int s = 0; for (int i = 1; i <= S; i++) if (best[i] < best[s]) s = i;
    const int send = s; int nj = 0; jump_t tmp[9];
    for (int b = NBUR - 1; b > 0 && s > 0; b--) { const int ps = bp[b][s]; if (ps != s) { tmp[nj].b = b; tmp[nj].c = s - ps; nj++; s = ps; } }
    for (int i = 0; i < nj; i++) jmp[i] = tmp[nj - 1 - i];
    *rest = C < 0 ? 0 : C - send; *cost = best[send];
    return nj;
}
// A unit's first phase as the stamps have it, v0, against its own signal (its evidence made): how many bins to
// move it. One either way for the two clocks' drift, as the check of the whole unit does it. More only where the signal is
// sure - a unit of the vertical interval, all at the sync's level, says nothing: its best phase is any - and another phase
// fits far better with the stretches of both found: a stamp that is wrong after all.
static int tl_confirm(aaf_t *d, int v0) {
    jump_t j[16]; int r; int32_t c0, c1, c3[3];
    cost3(d, 0, NBUR, v0, c3);
    const int sh = c3[0] + 300 < c3[1] && c3[0] <= c3[2] ? -1 : c3[2] + 300 < c3[1] && c3[2] < c3[0] ? 1 : 0;
    const int v2 = tl_acquire(d, NULL); int d2 = (v2 - v0 + 125) % 125; if (d2 > 62) d2 -= 125;
    d->st.tl_acq++;
    if (abs(d2) <= 2) return sh;
    tl_place(d, v2, -1, -1, 0, j, &r, &c1);
    if (c1 > -8000) return sh;
    tl_place(d, (v0 + sh + 125) % 125, -1, -1, 0, j, &r, &c0);
    if (c1 + 4 * LAM >= c0) return sh;
    d->st.gap_moved++;
    return d2;
}
// The same with more states and, start set, a stretch before the unit's first burst as well (*s0). For the two units
// around one without a stamp (process_unit): their stretch is known together, and it is often a slot and more.
// base: the states stand for base .. base + S steps (base > 0 with start: most of a large stretch lies at the unit
// change before this unit, and the price of that jump is every state's).
#define PMAX 24
static int tl_place2(const aaf_t *d, int v0, int base, int C, int exact, int start, int fb, int fc, jump_t *jmp, int *rest, int32_t *cost, int *s0) {
    const int S = C - base > PMAX ? PMAX : C - base;
    int32_t best[PMAX + 1], nb[PMAX + 1], cb[PMAX + 1]; _Static_assert(PMAX == 24, "aaf_work_t"); uint8_t (*const bp)[PMAX + 1] = aaf_work_get()->place2;
    int ph = (int)(((int64_t)v0 + 14 * (int64_t)base) % 125);
    bcosts(d, 0, ph, S + 1, cb);
    for (int s = 0; s <= S; s++) best[s] = base ? cb[s] + LAM : !s ? cb[0] : start ? cb[s] + LAM : 1 << 29;
    for (int b = 1; b < NBUR; b++) {
        ph += 12; ph -= 125 & -(ph >= 125);
        if (b == fb) ph = (ph + 14 * fc) % 125;
        bcosts(d, b, ph, S + 1, cb);
        int32_t m = 1 << 29; int mi = 0;
        for (int s = 0; s <= S; s++) {
            int32_t c = best[s]; int from = s;
            if (m + LAM < c) { c = m + LAM; from = mi; }
            if (best[s] < m) { m = best[s]; mi = s; }
            nb[s] = c + cb[s]; bp[b][s] = (uint8_t)from;
        }
        memcpy(best, nb, sizeof(int32_t) * (size_t)(S + 1));
    }
    if (exact && C - base <= PMAX) for (int s = 0; s <= S; s++) if (s != C - base) best[s] += LAM_UC;
    int s = 0; for (int i = 1; i <= S; i++) if (best[i] < best[s]) s = i;
    // (Nine steps are 126 bins, a native sample and a bin: a unit's reads fit a count and that count and nine
    // alike. Where the total is not asked for exactly - the first unit of a pair - the smaller one is taken unless
    // the larger fits better by a jump's price, and the nine are left for the second unit, where they are when the
    // radio delays that much: recordings dd/r2 and r10, 2 steps at the 207th burst of the first unit read as 11,
    // the second unit, with 9 of its own in three pieces, not searched at all, and 4 rows of dashes.)
    if (!exact && !base) while (s >= 9 && best[s - 9] < best[s] + LAM) s -= 9;
    const int send = s; int nj = 0; jump_t tmp[PMAX + 1];
    for (int b = NBUR - 1; b > 0 && s > 0; b--) { const int ps = bp[b][s]; if (ps != s) { tmp[nj].b = b; tmp[nj].c = s - ps; nj++; s = ps; } }
    for (int i = 0; i < nj; i++) jmp[i] = tmp[nj - 1 - i];
    *s0 = base + s; *rest = C - base - send; *cost = best[send];
    return nj;
}
// (two units on: un's stamp to n2's, the unit between having none)
// (AAF_JOIN: the AR9311's image delays a read by one or two steps at the same burst of every frame's unit - 5, 8 and 93 on the
// bench -, and one step's evidence, some 150 a burst, is less than a single unit's noise: found 1 to 5 bursts off, each a dot
// or two, half of all that were left. So the place found most often of late is taken, where this unit's evidence is not
// clearly against it; and where a step's gain was too small to be found at all, it is asked for there.)
#define HOME_D 8                        // bursts from it
#define HOME_L 612                      // what the unit's evidence may be against it
static int at_home(aaf_t *d, int idx, jump_t *jmp, int nj, int *rest) {
    idx &= 1;
    if (!nj && (*rest == 1 || *rest == 2) && d->hm_b[idx][*rest - 1]) {
        const int c = *rest, h = d->hm_b[idx][c - 1]; int ph = (d->tl_v + 12 * h) % 125; int32_t g = 0, a, m;
        for (int b = h; b < NBUR; b++) { bcosts(d, b, ph, 1, &a); bcosts(d, b, (ph + 14 * c) % 125, 1, &m); g += a - m; ph += 12; ph -= 125 & -(ph >= 125); }
        if (g > 0) { jmp[0].b = h; jmp[0].c = c; *rest = 0; return 1; }
        return 0;
    }
    int before = 0;
    for (int i = 0; i < nj; before += jmp[i++].c) {
        const int c = jmp[i].c, b0 = jmp[i].b; if (c < 1 || c > 2) continue;
        float *const H = d->hm_h[idx][c - 1]; const int h = d->hm_b[idx][c - 1];
        if (h && h != b0 && abs(h - b0) <= HOME_D && (!i || jmp[i - 1].b < h) && (i + 1 == nj || jmp[i + 1].b > h)) {
            const int lo = h < b0 ? h : b0, hi = h < b0 ? b0 : h; int ph = (d->tl_v + 14 * before + 12 * lo) % 125; int32_t g = 0, a, m;
            for (int b = lo; b < hi; b++) { bcosts(d, b, ph, 1, &a); bcosts(d, b, (ph + 14 * c) % 125, 1, &m); g += h < b0 ? m - a : a - m; ph += 12; ph -= 125 & -(ph >= 125); }
            if (g < HOME_L) jmp[i].b = h;
        }
        H[b0] += 1; d->hm_n[idx][c - 1] += 1;                    // (the place found, not the one taken: a place that moved is seen)
        if (d->hm_n[idx][c - 1] >= 128) { for (int b = 0; b < NBUR; b++) H[b] *= 0.5f; d->hm_n[idx][c - 1] *= 0.5f; }
        int bm = 1; for (int b = 2; b < NBUR; b++) if (H[b] > H[bm]) bm = b;
        float near = 0; for (int b = bm > 5 ? bm - 4 : 1; b <= bm + 4 && b < NBUR; b++) near += H[b];
        d->hm_b[idx][c - 1] = d->hm_n[idx][c - 1] >= 16 && near > 0.5f * d->hm_n[idx][c - 1] ? bm : 0;
    }
    return nj;
}
static int stamp_C2(const aaf_t *d, const struct unit *un, const struct unit *n2) {
    if (un->r >= U || n2->r >= U) return NOSTAMP;
    const int32_t nom = 24 * ((SLq[U - 1] - SLq[un->r]) + 4 + 2270 - (d->one ? 2 : 0) + SLq[n2->r]);
    const int32_t c = (int32_t)(n2->mc - un->mc) - nom;
    return (c & 1) || c < -16 || c >= 8000 ? NOSTAMP : c / 2;
}
static int stamp_C(const aaf_t *d, const struct unit *un, const struct unit *nx) {
    if (un->r >= U || nx->r >= U) return NOSTAMP;
    const int32_t nom = 24 * ((SLq[U - 1] - SLq[un->r]) + 4 - SEAM(d, un->idx) + SLq[nx->r]);
    const int32_t c = (int32_t)(nx->mc - un->mc) - nom;
    return (c & 1) || c < -16 || c >= 8000 ? NOSTAMP : c / 2;
}

// ---------------------------------------------------------------- demodulator
// The slot rows from a group's phases. A step (read i -> i + 1) turns the phase by a (known only within a turn); it
// is k native samples long (1 or 2 inside a burst, 2 or 3 across the gap, by the read's place in time), and the true
// turn is the one inside the signal's window (the sync tip a little above the LO, the picture below). Counted down
// from the window's top T (T1 a native sample) it is the video level: A = (k T1 - a) mod 1 turn for k = 1, 2; the
// gap's 3 takes the turn nearest 3 x the mean rate of the steps on both sides. Between two reads' native instants
// the phase runs straight, so a slot boundary's phase is the next read's plus the distance x (native samples) times
// the rate of the step it lies in, and a slot's value the difference of two boundaries:
//   F[i] = A[i] + e[i] - e[i - 1],  e[i] = x[i] / k x A(x[i] < 0 ? this step : the next),
// and the empty slot after a burst what the gap's step (and the next burst's first) leave to it. 16-bit lanes, A in
// 1/16384 turn; a slot's value is (T - f) / KF: sync low, white high.
// A step's turn (read i -> i + 1 of the burst in lane m, k native samples), counted down from the window's top T1 a
// native sample, in quarters of the phase unit: A = k (T1 - rate) / 4.
//   k = 1: the turn nearest the middle of the window (+-11.2 MHz around it; the picture's band lies well inside);
//   k = 2: the turn nearest twice its neighbours' rate (they are single steps: +-5.6 MHz around what they say; a fixed
//          window of 11.2 MHz would let noise fold the sync tip and the highlights over).
static inline int16_t st_y1(const int16_t (*P)[8], int m, int i, int T1) { return (int16_t)(P[i][m] - P[i + 1][m] + T1 - 16384); }
static inline int16_t st_a1(const int16_t (*P)[8], int m, int i, int T1) { return (int16_t)(4096 + (st_y1(P, m, i, T1) >> 2)); }
static inline int16_t st_a2(const int16_t (*P)[8], int m, int i, int T1) {
    const int16_t pred = i == 0 ? (int16_t)(2 * st_a1(P, m, 1, T1)) : i == 6 ? (int16_t)(2 * st_a1(P, m, 5, T1)) : (int16_t)(st_a1(P, m, i - 1, T1) + st_a1(P, m, i + 1, T1));
    const int16_t z = (int16_t)(st_y1(P, m, i, T1) + T1 + 16384 - 4 * pred);
    return (int16_t)(pred + (z >> 2));
}
// (dl: the phase of the burst's first read, bins)
static inline int16_t st_a(const int16_t (*P)[8], int m, int i, int T1, int dl) { return kk((dl + 43 * i) % 125) == 2 ? st_a2(P, m, i, T1) : st_a1(P, m, i, T1); }
// Click repair (weak signal only: d->cr_on). A read taken while the carrier's amplitude dips has a phase that means
// nothing, e turns off. Both steps that touch it are off by e, one up, one down, and through the picture's filter
// the pair all but cancels - as long as each step is taken at the right whole turn. The rules above pick a step's
// turn by the window (k = 1) or by its two neighbours (k = 2, the gap): the neighbour that shares the bad read is off
// by e itself, the step's distance from that prediction is 2 e, and from e = a quarter turn on the step is taken a
// whole turn off: a full-scale dot of four columns (counted on a pit-mode recording at 10 dB C/N: 1.2 % of the
// steps have a read under 0.3 of the median amplitude). So here, as the classic decoder does it (ardsp.c,
// ARDSP_CR=3): a step whose rate lies more than 0.55 of its turn from the median of the rates of the two steps
// before and the two after it (as they were read, none repaired) takes the turn nearest that median. An edge has
// the median between its sides, never 0.55 of a turn (12 MHz for one sample, 6 for two, 4 for the gap's three) away.
// rate = A / k, in the units of a single step's A.
static inline int16_t cr_med4(int a, int b, int c, int e) {
    int lo1 = a < b ? a : b, hi1 = a < b ? b : a, lo2 = c < e ? c : e, hi2 = c < e ? e : c;
    const int lo = lo1 > lo2 ? lo1 : lo2, hi = hi1 < hi2 ? hi1 : hi2;    // the two middle ones
    return (int16_t)((lo + hi) >> 1);
}
static inline int16_t cr_rate(int A, int k) { return (int16_t)(k == 1 ? A : k == 2 ? A >> 1 : qdmulh(A, 10923)); }
static void cg_map(int lo, int hi, float *l, float *h);
#define CR_T 9011                                  // 0.55 turn
static void demod_c(const aaf_t *d, const int16_t (*P)[8], const uint8_t *nx, int p0n, int a0n, int16_t *e8io, int16_t (*F)[8]) {
    const int T1 = d->T1;
    int16_t A0[8]; int16_t e8p = e8io[7];
    int16_t AA[8][8]; uint8_t KK[8][8];
    for (int m = 0; m < 8; m++) A0[m] = G_m2[nx[m]] ? st_a2(P, m, 0, T1) : st_a1(P, m, 0, T1);
    for (int m = 0; m < 8; m++) {
        int ix[8]; int16_t *A = AA[m];
        for (int i = 0; i < 8; i++) ix[i] = (nx[m] + 14 * i) % 125;
        A[0] = A0[m];
        for (int i = 1; i < 7; i++) A[i] = G_m2[ix[i]] ? st_a2(P, m, i, T1) : st_a1(P, m, i, T1);
        const int n7 = ix[7], pn = m < 7 ? P[0][m + 1] : p0n, an = m < 7 ? A0[m + 1] : a0n;
        const int16_t A7r = (int16_t)((uint16_t)(P[7][m] + d->tkg[n7] - pn) >> 2);
        int16_t q = (int16_t)(qdmulh(A[6], G_c6h[n7]) + qdmulh(an, G_cnh[n7])); if (q > 12287) q = 12287;
        const int16_t T3 = (int16_t)(q * 2 - 8192);
        A[7] = (int16_t)(T3 + ((A7r - T3) & 16383));
        for (int i = 0; i < 7; i++) KK[m][i] = G_k[ix[i]];
        KK[m][7] = G_kg[n7];
    }
    if (d->cr_on) {
        aaf_t *dw = (aaf_t *)d;
        int16_t R[68];                                               // the rates in time order, two before and two after
        R[0] = d->cr_p[0]; R[1] = d->cr_p[1];
        for (int m = 0; m < 8; m++) for (int i = 0; i < 8; i++) R[2 + 8 * m + i] = cr_rate(AA[m][i], KK[m][i]);
        R[66] = cr_rate(a0n, G_k[(nx[7] + 1) % 125]); R[67] = R[66];  // (the next group's first step, by the place in the table after this group's last burst; its second is not known yet)
        dw->cr_p[0] = R[64]; dw->cr_p[1] = R[65];
        for (int t = 0; t < 64; t++) {
            const int k = KK[t >> 3][t & 7], med = cr_med4(R[t], R[t + 1], R[t + 3], R[t + 4]), a = AA[t >> 3][t & 7];
            const int ex = k == 1 ? med : k == 2 ? sat16(2 * med) : sat16(sat16(2 * med) + med), df = sat16(a - ex);
            if (df > CR_T) AA[t >> 3][t & 7] = sat16(a - 16384); else if (df < -CR_T) AA[t >> 3][t & 7] = sat16(a + 16384);
        }
        for (int m = 0; m < 8; m++) A0[m] = AA[m][0];
    }
    for (int m = 0; m < 8; m++) {
        int ix[8]; const int16_t *A = AA[m]; int16_t e[7];
        for (int i = 0; i < 8; i++) ix[i] = (nx[m] + 14 * i) % 125;
        const int n7 = ix[7], an = m < 7 ? A0[m + 1] : a0n;
        const int16_t (*const g0)[133] = GI0[d->iset], (*const gn)[133] = GIN[d->iset], (*const g6)[133] = GI6[d->iset], (*const g8)[133] = GI8[d->iset], (*const gh)[133] = GIH[d->iset];
        e[0] = (int16_t)(qdmulh(A[0], g0[0][ix[0]]) + qdmulh(A[1], g0[1][ix[0]]) + qdmulh(A[2], g0[2][ix[0]]));
        for (int i = 1; i < 6; i++) e[i] = (int16_t)(qdmulh(A[i - 1], gn[0][ix[i]]) + qdmulh(A[i], gn[1][ix[i]]) + qdmulh(A[i + 1], gn[2][ix[i]]));
        e[6] = (int16_t)(qdmulh(A[5], g6[0][ix[6]]) + qdmulh(A[6], g6[1][ix[6]]) + qdmulh(A[7], g6[2][ix[6]]));
        const int16_t e8 = (int16_t)(qdmulh(A[6], g8[0][n7]) + qdmulh(A[7], g8[1][n7]) + qdmulh(an, g8[2][n7]));
        const int16_t hp = (int16_t)(qdmulh(A[6], gh[0][n7]) + qdmulh(A[7], gh[1][n7]) + qdmulh(an, gh[2][n7]));
        F[0][m] = (int16_t)(A[0] + e[0] - e8p);
        for (int i = 1; i < 7; i++) F[i][m] = (int16_t)(A[i] + e[i] - e[i - 1]);
        F[7][m] = (int16_t)(A[7] + e8 - e[6] - hp); F[8][m] = hp;
        e8io[m] = e8; e8p = e8;
    }
}
#ifdef AAF_NEON
#define SHR2(x) vreinterpretq_s16_u16(vshrq_n_u16(vreinterpretq_u16_s16(x), 2))
KRN void demod_neon(const aaf_t *d, const int16_t (*P)[8], int n0, int p0n, int a0n, int16_t *e8io, int16_t (*F)[8]) {
    int16x8_t A[8], e[7], y1[7], a1[7]; int ix[8];
#pragma GCC unroll 8
    for (int i = 0; i < 8; i++) { int x = n0 + 14 * i; x -= 125 & -(x >= 125); ix[i] = x; }
    const int16x8_t P0 = vld1q_s16(P[0]), e8p = vld1q_s16(e8io), c1 = vdupq_n_s16((int16_t)(d->T1 - 16384)), c2 = vdupq_n_s16((int16_t)(d->T1 + 16384)), k4 = vdupq_n_s16(4096); int16x8_t Pn = P0;
#pragma GCC unroll 8
    for (int i = 0; i < 7; i++) { const int16x8_t Pc = Pn; Pn = vld1q_s16(P[i + 1]); y1[i] = vsubq_s16(vaddq_s16(Pc, c1), Pn); a1[i] = vsraq_n_s16(k4, y1[i], 2); }
#pragma GCC unroll 8
    for (int i = 0; i < 7; i++) {
        const int16x8_t pred = i == 0 ? vshlq_n_s16(a1[1], 1) : i == 6 ? vshlq_n_s16(a1[5], 1) : vaddq_s16(a1[i - 1], a1[i + 1]);
        const int16x8_t z = vsubq_s16(vaddq_s16(y1[i], c2), vshlq_n_s16(pred, 2));
        A[i] = vbslq_s16(vreinterpretq_u16_s16(vld1q_s16(G_m2 + ix[i])), vsraq_n_s16(pred, z, 2), a1[i]);
    }
    const int n7 = ix[7];
    const int16x8_t wx0 = vextq_s16(A[0], vdupq_n_s16((int16_t)a0n), 1), Pr0 = vextq_s16(P0, vdupq_n_s16((int16_t)p0n), 1);
    const int16x8_t A7r = SHR2(vsubq_s16(vaddq_s16(Pn, vld1q_s16(d->tkg + n7)), Pr0));
    int16x8_t q = vaddq_s16(vqdmulhq_s16(A[6], vld1q_s16(G_c6h + n7)), vqdmulhq_s16(wx0, vld1q_s16(G_cnh + n7)));
    q = vminq_s16(q, vdupq_n_s16(12287));
    const int16x8_t T3 = vsubq_s16(vshlq_n_s16(q, 1), vdupq_n_s16(8192));
    A[7] = vaddq_s16(T3, vandq_s16(vsubq_s16(A7r, T3), vdupq_n_s16(16383)));
    int16x8_t wx = wx0;                                         // the next burst's first step, as the rows take it
    if (__builtin_expect(d->cr_on, 0)) {                        // the click repair (demod_c): the same in vectors, a step of all 8 bursts at a time
        int16x8_t R[8];
#pragma GCC unroll 8
        for (int i = 0; i < 7; i++) R[i] = vbslq_s16(vreinterpretq_u16_s16(vld1q_s16(G_m2 + ix[i])), vshrq_n_s16(A[i], 1), A[i]);
        const uint16x8_t g3 = vreinterpretq_u16_s16(vld1q_s16(G_m3g + n7));
        R[7] = vbslq_s16(g3, vqdmulhq_s16(A[7], vdupq_n_s16(10923)), vshrq_n_s16(A[7], 1));
        const int16_t rn = (int16_t)(G_k[n0 + 8] == 2 ? a0n >> 1 : a0n);
        const int16x8_t P6 = vextq_s16(vdupq_n_s16(d->cr_p[0]), R[6], 7), P7 = vextq_s16(vdupq_n_s16(d->cr_p[1]), R[7], 7);   // the burst before's last two
        const int16x8_t N0 = vextq_s16(R[0], vdupq_n_s16(rn), 1), N1 = vextq_s16(R[1], vdupq_n_s16(rn), 1);                   // the burst after's first two
        ((aaf_t *)d)->cr_p[0] = vgetq_lane_s16(R[6], 7); ((aaf_t *)d)->cr_p[1] = vgetq_lane_s16(R[7], 7);
        const int16x8_t ct = vdupq_n_s16(CR_T), cn = vdupq_n_s16(-CR_T), turn = vdupq_n_s16(16384);
#pragma GCC unroll 8
        for (int i = 0; i < 8; i++) {
            const int16x8_t p2 = i >= 2 ? R[i - 2] : i == 1 ? P7 : P6, p1 = i >= 1 ? R[i - 1] : P7, n1 = i <= 6 ? R[i + 1] : N0, n2 = i <= 5 ? R[i + 2] : i == 6 ? N0 : N1;
            const int16x8_t lo = vmaxq_s16(vminq_s16(p2, p1), vminq_s16(n1, n2)), hi = vminq_s16(vmaxq_s16(p2, p1), vmaxq_s16(n1, n2));
            const int16x8_t med = vhaddq_s16(lo, hi), m2x = vqshlq_n_s16(med, 1);
            const int16x8_t ex = i < 7 ? vbslq_s16(vreinterpretq_u16_s16(vld1q_s16(G_m2 + ix[i])), m2x, med) : vbslq_s16(g3, vqaddq_s16(m2x, med), m2x);
            const int16x8_t df = vqsubq_s16(A[i], ex);
            A[i] = vbslq_s16(vcgtq_s16(df, ct), vqsubq_s16(A[i], turn), vbslq_s16(vcltq_s16(df, cn), vqaddq_s16(A[i], turn), A[i]));
        }
        wx = vextq_s16(A[0], vdupq_n_s16((int16_t)a0n), 1);
    }
    const int16_t (*const g0)[133] = GI0[d->iset], (*const gn)[133] = GIN[d->iset], (*const g6)[133] = GI6[d->iset], (*const g8)[133] = GI8[d->iset], (*const gh)[133] = GIH[d->iset];
#define E3(a, b, c, T, n) vaddq_s16(vaddq_s16(vqdmulhq_s16(a, vld1q_s16(T[0] + (n))), vqdmulhq_s16(b, vld1q_s16(T[1] + (n)))), vqdmulhq_s16(c, vld1q_s16(T[2] + (n))))
    e[0] = E3(A[0], A[1], A[2], g0, ix[0]);
#pragma GCC unroll 8
    for (int i = 1; i < 6; i++) e[i] = E3(A[i - 1], A[i], A[i + 1], gn, ix[i]);
    e[6] = E3(A[5], A[6], A[7], g6, ix[6]);
    const int16x8_t e8 = E3(A[6], A[7], wx, g8, n7), hp = E3(A[6], A[7], wx, gh, n7);
#undef E3
    vst1q_s16(F[0], vsubq_s16(vaddq_s16(A[0], e[0]), vextq_s16(e8p, e8, 7)));
#pragma GCC unroll 8
    for (int i = 1; i < 7; i++) vst1q_s16(F[i], vsubq_s16(vaddq_s16(A[i], e[i]), e[i - 1]));
    vst1q_s16(F[7], vsubq_s16(vsubq_s16(vaddq_s16(A[7], e8), e[6]), hp)); vst1q_s16(F[8], hp);
    vst1q_s16(e8io, e8);
}
#endif
// The burst in lane m (first read's phase d0) has another gap after it than the tables': G bins from its last read to
// the next burst's first (336 + 14 c: a jump), or the unit's change (hole: no phase across it, the antenna may have
// changed). Its last rows again, in whole numbers: the gap's step of any length, the empty slot (longer by the
// stretch) at the rate it had; the next burst's first row follows the boundary's new place.
HOT static void demod_fix(const aaf_t *d, const int16_t (*P)[8], int m, int d0, int G, int hole, int p0n, int a0n, int16_t *e8, int16_t (*F)[8]) {
    const int T1 = d->T1, d5 = (d0 + 215) % 125, d6 = (d0 + 258) % 125, d7 = (d0 + 301) % 125;
    const int k5 = kk(d5), k6 = kk(d6), kg = (d7 + G) / 125, d0n = (d7 + G) % 125, k0n = kk(d0n);
    const int A5 = st_a(P, m, 5, T1, d0), A6 = st_a(P, m, 6, T1, d0);
    const double r5 = (double)A5 / k5, r6 = (double)A6 / k6, r0n = (double)a0n / k0n, mean = 0.5 * (r6 + r0n);
    double A7 = kg * mean;
    if (!hole) { const int T = (int)lrint(A7) - 8192, raw = (uint16_t)(P[7][m] + kg * T1 - p0n) >> 2; A7 = T + ((raw - T) & 16383); }
    const double r7 = A7 / kg;
    const int x5 = d6 - OP, x6 = d7 - OP, x8 = d0n - OP;
    // (the boundary after read 5 as the kernel left it in row 5; from there on the straight line: this gap is not the tables')
    const int n5 = NofD[d5];
    const double e5 = d->iset ? (double)(int16_t)(qdmulh(st_a(P, m, 4, T1, d0), GIN[d->iset][0][n5]) + qdmulh(A5, GIN[d->iset][1][n5]) + qdmulh(A6, GIN[d->iset][2][n5])) : x5 / 125.0 * (x5 < 0 ? r5 : r6);
    const double e6 = x6 / 125.0 * (x6 < 0 ? r6 : r7), pb8 = (d7 + 168 - OP) / 125.0 * r7, e8n = x8 / 125.0 * (x8 < 0 ? r7 : r0n);
    const int16_t old = e8[m];
    F[6][m] = sat16(lrint(A6 + e6 - e5)); F[7][m] = sat16(lrint(pb8 - e6)); F[8][m] = sat16(lrint((A7 + e8n - pb8) * 168.0 / (G - 168)));
    e8[m] = sat16(lrint(e8n));
    if (m < 7) F[0][m + 1] = (int16_t)(F[0][m + 1] + old - e8[m]);
}
// a group's slot rows in time order: 8 bursts x 9 slots (from lane m0 on)
static void rows_out_c(const int16_t (*F)[8], int m0, int16_t *o) { for (int m = m0; m < 8; m++) for (int r = 0; r < 9; r++) *o++ = F[r][m]; }
#ifdef AAF_NEON
KRN void rows_out_neon(const int16_t (*F)[8], int16_t *o) {
    int16x8_t r[8];
#pragma GCC unroll 8
    for (int i = 0; i < 8; i++) r[i] = vld1q_s16(F[i]);
    const int16x8_t a0 = vzip1q_s16(r[0], r[1]), a1 = vzip2q_s16(r[0], r[1]), a2 = vzip1q_s16(r[2], r[3]), a3 = vzip2q_s16(r[2], r[3]);
    const int16x8_t a4 = vzip1q_s16(r[4], r[5]), a5 = vzip2q_s16(r[4], r[5]), a6 = vzip1q_s16(r[6], r[7]), a7 = vzip2q_s16(r[6], r[7]);
#define Z32(lo, x, y) vreinterpretq_s64_s32(lo ? vzip1q_s32(vreinterpretq_s32_s16(x), vreinterpretq_s32_s16(y)) : vzip2q_s32(vreinterpretq_s32_s16(x), vreinterpretq_s32_s16(y)))
    const int64x2_t b0 = Z32(1, a0, a2), b1 = Z32(0, a0, a2), b2 = Z32(1, a1, a3), b3 = Z32(0, a1, a3), b4 = Z32(1, a4, a6), b5 = Z32(0, a4, a6), b6 = Z32(1, a5, a7), b7 = Z32(0, a5, a7);
#undef Z32
    vst1q_s16(o, vreinterpretq_s16_s64(vzip1q_s64(b0, b4))); vst1q_s16(o + 9, vreinterpretq_s16_s64(vzip2q_s64(b0, b4)));
    vst1q_s16(o + 18, vreinterpretq_s16_s64(vzip1q_s64(b1, b5))); vst1q_s16(o + 27, vreinterpretq_s16_s64(vzip2q_s64(b1, b5)));
    vst1q_s16(o + 36, vreinterpretq_s16_s64(vzip1q_s64(b2, b6))); vst1q_s16(o + 45, vreinterpretq_s16_s64(vzip2q_s64(b2, b6)));
    vst1q_s16(o + 54, vreinterpretq_s16_s64(vzip1q_s64(b3, b7))); vst1q_s16(o + 63, vreinterpretq_s16_s64(vzip2q_s64(b3, b7)));
#pragma GCC unroll 8
    for (int m = 0; m < 8; m++) o[9 * m + 8] = F[8][m];
}
#endif

// ---------------------------------------------------------------- the slots in time order
static inline const int16_t *slot(const aaf_t *d, int64_t n) { return d->fb + (n - d->fb_n0); }
static inline int32_t ssum(const int16_t *p, int n) {
    int32_t s = 0; int i = 0;
#ifdef AAF_NEON
    for (; i + 8 <= n; i += 8) s += vaddlvq_s16(vld1q_s16(p + i));
#endif
    for (; i < n; i++) s += p[i];
    return s;
}
// sum of (c - p) held to 0 .. hi (n a multiple of 8)
static inline int32_t clsum(const int16_t *p, int n, int c, int hi) {
    int32_t s = 0; int i = 0;
#ifdef AAF_NEON
    const int16x8_t vc = vdupq_n_s16((int16_t)c), vh = vdupq_n_s16((int16_t)hi), z = vdupq_n_s16(0);
    for (; i + 8 <= n; i += 8) s += vaddlvq_s16(vminq_s16(vmaxq_s16(vqsubq_s16(vc, vld1q_s16(p + i)), z), vh));
#endif
    for (; i < n; i++) { int v = c - p[i]; v = v < -32768 ? -32768 : v; s += v < 0 ? 0 : v > hi ? hi : v; }
    return s;
}
// sum of (p - m)^2, the differences held to +-4095 (n a multiple of 8)
static inline int32_t ssq(const int16_t *p, int n, int m) {
    int32_t s = 0; int i = 0;
#ifdef AAF_NEON
    const int16x8_t vm = vdupq_n_s16((int16_t)m), lim = vdupq_n_s16(4095); int32x4_t a = vdupq_n_s32(0);
    for (; i + 8 <= n; i += 8) { const int16x8_t x = vmaxq_s16(vminq_s16(vqsubq_s16(vld1q_s16(p + i), vm), lim), vnegq_s16(lim)); a = vmlal_s16(a, vget_low_s16(x), vget_low_s16(x)); a = vmlal_high_s16(a, x, x); }
    s = vaddvq_s32(a);
#endif
    for (; i < n; i++) { int x = p[i] - m; x = x > 4095 ? 4095 : x < -4095 ? -4095 : x; s += x * x; }
    return s;
}
// The same with every slot held to lo .. lo + w (levels as fmean gives them): a level on a weak signal. Below about
// 10 dB C/N the discriminator clicks, a whole turn in one slot, 16.7 MHz, and more often to one side the further the
// carrier is from the middle of the band: at 7 dB the plain mean read the sync tip 1.5 MHz low and the sync's depth
// 0.6 MHz for 1.85 (recording pitc, 2026-12-10). Held to a window around the level a click counts as its edge.
static inline float cmean(const aaf_t *d, int64_t a, int64_t b, float lo, float w) {
    const int li = (int)lrintf(lo), wi = (int)lrintf(w);
    return (float)li + (float)clsum(slot(d, a), (int)(b - a), d->foffi - li, wi) / (float)(b - a);
}
// ... and the share of the slots within +-h of the level c: on noise alone one in nine at h = half the sync's depth
static inline float cshare(const aaf_t *d, int64_t a, int64_t b, float c, float h) {
    const int16_t *p = slot(d, a); const int n = (int)(b - a), lo = d->foffi - (int)lrintf(c + h), hi = d->foffi - (int)lrintf(c - h); int k = 0;
    for (int i = 0; i < n; i++) k += p[i] >= lo && p[i] <= hi;
    return (float)k / (float)n;
}
static inline int strong_now(const aaf_t *d) { const int ant = (d->sp ? d->bi.share_b : d->st.share_b) > 0.5; return BI(rip_ok)[ant] && BI(rip)[ant] < 0.05f && BI(envm)[ant] >= 4.0f; }   // (reads under 4 in size: the ripple figure is the last one from before)
static inline int weak_now(const aaf_t *d) { if (d->wkc) return BI(wn_on); const int ant = (d->sp ? d->bi.share_b : d->st.share_b) > 0.5; return BI(rip_ok)[ant] && BI(rip)[ant] > 0.178f; }   // (under 12 dB C/N by the envelope; AAF_WKC: on under 12, off over 13 - wk_eval)
static inline float fmean(const aaf_t *d, int64_t a, int64_t b) { return d->foff - (float)ssum(slot(d, a), (int)(b - a)) / (float)(b - a); }
static inline void fb_room(aaf_t *d, int need) {
    const int kl = d->vlock && !BI(wkv) ? FB_KEEP : 3 * FB_KEEP;
    if (d->locked ? d->fb_n <= kl : d->fb_n + need <= (d->pf_live ? 2 * FB_N : FB_N)) return;
    int keep = d->locked ? kl : FB_N / 2;
    if (keep > d->fb_n) keep = d->fb_n;
    memmove(d->fb, d->fb + d->fb_n - keep, (size_t)keep * sizeof(int16_t));
    d->fb_n0 += d->fb_n - keep; d->fb_n = keep;
}
// The slots are counted from the reads; where a gap is stretched, time runs on by a part of a slot more than the
// count ("slip"). The tracker's line starts and the subcarrier are kept in time: time = slot + slip.
static void slip_add(aaf_t *d, int64_t at, double dl) {
    if (dl == 0) return;
    const uint32_t ph = (uint32_t)(int64_t)llrint(dl * d->fsc_slot * 4294967296.0);
    d->slip += dl; d->sph += ph; d->trk_at = 0; d->ln_n8ok = d->ln_cok = d->ln_crok = 0;
    if (d->au_on) d->aph += (uint32_t)(int64_t)llrint(dl * d->au_slot * 4294967296.0);
    d->sl[d->sl_i & 3].at = at; d->sl[d->sl_i & 3].d = dl; d->sl[d->sl_i & 3].ph = ph; d->sl_i++;
}
static void sp_shift(aaf_t *d, int sh);
// (the first stage: the unit to come starts so many bins later than the slots' count says; split, the second takes it over with that unit)
static void slip_front(aaf_t *d, double bins) { if (d->sp) sp_shift(d, (int)bins); else if (d->dm_init) slip_add(d, d->fb_n0 + d->fb_n, bins / 168.0); }
static void sp_begin(aaf_t *d);
static void sp_sync(aaf_t *d);
static void sp_unit(aaf_t *d, const uint8_t *raw, const uint8_t *rawn, int ant, int antn, int64_t pos0, int64_t pos0n, const jump_t *jmp, int nj);
static double slip_at(const aaf_t *d, int64_t idx, uint32_t *ph) {
    double s = d->slip; uint32_t p = d->sph;
    for (int i = 0; i < 4; i++) if (d->sl[i].at > idx) { s -= d->sl[i].d; p -= d->sl[i].ph; }
    if (ph) *ph = p;
    return s;
}

// ---------------------------------------------------------------- picture tables
// The level: a pixel's filter sum y (slot units) -> t = (y - black) x gain, 1/32 of an output step (0 .. 255, half a
// step added for the rounding), then the highlights' roll-off as two lines: t - c1 max(t - w1, 0) - c2 max(t - w2, 0). White scale, contrast and
// brightness are in gain, black and the two corners; a gamma other than 1 is a table pass over the finished line.
static void pic_apply(aaf_t *d) {
    const aaf_picture_t *p = &d->pic;
#define CL(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
    const int ub = CL(p->brightness, -100, 100), uc = CL(p->contrast, 0, 300), us_ = CL(p->saturation, 0, 400);
    const int uh = CL(p->hue, -180, 180), ug = p->gamma <= 0 ? 100 : CL(p->gamma, 30, 300), hl = CL(p->highlights, 0, 2);
    const int uw = p->white <= 0 ? 100 : CL(p->white, 50, 150), ut = CL(p->temp, -50, 50), un = CL(p->tint, -50, 50);
    const int ust = p->setup == -1 ? -1 : CL(p->setup, -100, 200);
    const double con = uc / 100.0, sat = us_ / 100.0, ge = 100.0 / ug;
    const double setup = ust < 0 ? (d->pal ? 0.0 : 7.5) : ust / 10.0, kw = (100.0 - setup) / (uw - setup);
    static const double kk_[3] = {255.0, 255.0 - 10.0 * 2.718281828459045, 180.0};
    const double wk = kk_[hl];
    d->lut_on = ug != 100;
    const double cv = d->lut_on ? 1.0 : con, bv = d->lut_on ? 0.0 : (double)ub;
    d->ygain = kw * cv; d->ybias = bv;
    double w1 = 255.0, w2 = 4000.0, s1 = 1.0, s2 = 0.0;           // (no roll-off: held at white)
    if (wk < 255.0) {
        // 1 - exp(-u) on 0 .. um as u - s1 max(u - a, 0) - s2 max(u - b, 0): the corners and heights with the least error
        enum { NU = 48 };
        // (kept per setting: the search takes 1.6 ms on the A55, and the curve is set again whenever the standard changes -
        // without a signal, at every false line lock)
        static struct { int ok; double ba, bb, bmb, bmc; } fit[3];
        const double R = 255.0 - wk, um = (383.0 - wk) / R; double h[NU], best = 1e9, ba = 0.3, bb = 1.5, bmb = 0.4, bmc = 0.05;
        if (fit[hl].ok == 2) { ba = fit[hl].ba; bb = fit[hl].bb; bmb = fit[hl].bmb; bmc = fit[hl].bmc; } else {
        for (int i = 0; i < NU; i++) h[i] = 1.0 - exp(-um * (i + 0.5) / NU);
        for (double a = 0.05; a < 0.65; a += 0.05) for (double b = a + 0.4; b < um - 0.25; b += 0.1)
            for (double gb = -0.04; gb < 0.045; gb += 0.01) for (double ge_ = -0.03; ge_ < 0.005; ge_ += 0.01) {
                const double hb = 1.0 - exp(-b) + gb, he = 1.0 + ge_, mb = (hb - a) / (b - a), mc = (he - hb) / (um - b); double mx = 0;
                if (mb > 1 || mc > mb || mc < 0) continue;
                for (int i = 0; i < NU; i++) { const double u = um * (i + 0.5) / NU, gv = u < a ? u : u < b ? a + mb * (u - a) : hb + mc * (u - b), er = fabs(gv - h[i]); if (er > mx) mx = er; }
                if (mx < best) { best = mx; ba = a; bb = b; bmb = mb; bmc = mc; }
            }
        if (__sync_bool_compare_and_swap(&fit[hl].ok, 0, 1)) { fit[hl].ba = ba; fit[hl].bb = bb; fit[hl].bmb = bmb; fit[hl].bmc = bmc; __sync_synchronize(); fit[hl].ok = 2; }
        }
        w1 = wk + ba * R; w2 = wk + bb * R; s1 = 1.0 - bmb; s2 = bmb - bmc;
    }
    const double q1 = 32.0 * (cv * w1 + bv) + 16.0, q2 = 32.0 * (cv * w2 + bv) + 16.0;
    d->kn_w1 = (uint16_t)CL(q1, 0.0, 65535.0); d->kn_w2 = (uint16_t)CL(q2, 0.0, 65535.0);
    d->kn_c1 = (int16_t)CL(lrint(s1 * 32768.0), 0, 32767); d->kn_c2 = (int16_t)CL(lrint(s2 * 32768.0), 0, 32767);
    for (int i = 0; i < 256; i++) { const double o = 255.0 * pow(i / 255.0, ge) * con + ub; d->lut[i] = (uint8_t)(o < 0 ? 0 : o > 255 ? 255 : o + 0.5); }
#undef CL
    const double wg = d->pal ? 7.0 / 3.0 : 2.5;
    d->black_g = setup / 100.0 * wg; d->span_g = wg - d->black_g;
    double cg = (d->pal ? 150.0 / 7.0 : 20.0) * 255.0 / (100.0 - setup) * sat * con;
    if (uw != 100) cg *= kw;
    d->cg_u = (float)(-cg / (1.772 * 0.492111)); d->cg_v = (float)(-cg / (1.402 * 0.877283));
    d->hue_t = d->pal ? 0.0f : (float)(uh / 360.0);
    d->off_u = 0.30f * (float)ut + 0.20f * (float)un; d->off_v = -0.26f * (float)ut + 0.25f * (float)un;
    // (levelfix 1 = ON = model 2 since the owner's decision of 2026-12-20; model 1 only by AAF_LFMODEL=1, for comparison)
    d->lf_on = p->levelfix != 0; d->lf_ver = p->levelfix && !d->lf_m1 ? 2 : 1; d->lf_tm = 0;   // (the table is made again for the new curve)
    d->pic_dirty = 0; d->pic_pal = d->pal;
}
// The level colour fix. The radio's gain and phase for the colour subcarrier depend on the carrier's frequency
// against the LO, which the picture's level moves by several MHz, so bright colours come out turned and scaled
// against the burst's (yellow as orange, green as pink; in PAL, where the two lines' mean takes the turn out, pale).
// The cause is the radio's DC notch at the LO and, for bright parts, its channel filter's edge: a carrier at f carries
// the subcarrier as two FM sidebands at f + fsc and f - fsc; where one of them meets the notch (f = -fsc) or leaves
// the band (f - fsc beyond -8.85 MHz), the colour loses up to half its strength and turns. For a small subcarrier
// the colour comes out of a response H with the gain G(f) = (H(f + fsc) / H(f) + conj(H(f - fsc) / H(f))) / 2
// (the discriminator drops the AM part). H = the notch x the channel filter, measured (explore/colourfix/REPORT.md):
// the notch a 2nd-order high-pass (fc 0.24 MHz, Q 0.5) with a 0.15 leak, centred 0.03 MHz above the LO (fitted to
// the turns PAL's line pairs show on real recordings, both antennas, and to the sync-tip tone levels); the channel
// filter code 4's (-6 dB at +-8.85 MHz, ~2 MHz transition: 33 taps of a Kaiser window, beta 5, at 22.4 MS/s). The
// burst goes through the same path, so each cell's colour is multiplied by G(f_burst) / G(f), f taken from its
// pixels' levels; PAL's two lines' mean has the real gain Re(G(f) / G(f_burst)) and no turn, so PAL takes 1 / that.
// The gain is held to 0.25 .. 4 (where the colour is nearly gone, PAL's -4.4 .. -4.8 MHz, it is not all brought back).
#define LF_NG 241
#define LF_F0 1.0                       // MHz from the LO of the grid's first point; the points 0.05 MHz apart, downwards
#define LF_GMAX 4.0
// Model 2 (levelfix 2; explore/picolour/REPORT.md): the same structure refitted to the decoded colour of a known source
// (a Raspberry Pi's composite test patterns through the bench VTX: 1000+ patches, PAL and NTSC, both antennas, the
// carrier's frequency of each patch and of its line's burst from the decoder's own level map): the notch fc 0.28 MHz,
// Q 0.54, no leak, centred 0.06 MHz below the LO; the channel filter's colour edge at 10.13 MHz, steep (Kaiser beta
// 25). Against model 1 its bright parts (beyond -4.9 MHz) take ~1.5x less gain - model 1 over-corrected them 1.4-1.6x
// on the bench - and NTSC's turn there is ~10 deg larger. And the burst's own place is taken no nearer to the LO
// than -1.0 MHz: with the burst in the notch the line's colour reference is unreliable whatever the table does.
static const double lf_par[3][6] = {{0.24, 0.5, 0.15, 0.03, 8.85, 5.0}, {0.24, 0.5, 0.15, 0.03, 8.85, 5.0}, {0.2819, 0.5404, 0.0, -0.0611, 10.133, 25.0}};
#define LF_FBMAX (-1.0)
static void lf_h(double f, const double *ch, double *hr, double *hi, int ver) {
    const double *pp = lf_par[ver == 2 ? 2 : 1];
    const double fc = pp[0], q = pp[1], eps = pp[2], x = f - pp[3];      // (the notch, in MHz)
    const double nr = -x * x, dr = fc * fc - x * x, di = fc / q * x, dd = dr * dr + di * di;
    double r = (1 - eps) * nr * dr / dd + eps, i = -(1 - eps) * nr * di / dd;
    double a = ch[0]; for (int m = 1; m <= 16; m++) a += 2.0 * ch[m] * cos(2 * M_PI * f * m / 22.4);   // (the channel filter, linear phase)
    *hr = r * a; *hi = i * a;
}
static void lf_model(aaf_t *d, int pal) {
    double ch[17], s = 0;                                       // (the Kaiser filter's taps, centre first)
    const int ver = d->lf_ver == 2 ? 2 : 1;
    for (int m = 0; m <= 16; m++) {
        const double x = m / 16.0, fc = lf_par[ver][4] / 22.4, be = lf_par[ver][5]; double i0a = 0, i0b = 0, ta = 1, tb = 1;
        for (int k = 0; k < 60; k++) { if (k) { ta *= be * sqrt(1 - x * x) / 2 / k; tb *= be / 2 / k; } i0a += ta * ta; i0b += tb * tb; }
        ch[m] = (m ? sin(2 * M_PI * fc * m) / (M_PI * m) : 2 * fc) * i0a / i0b; s += m ? 2 * ch[m] : ch[m];
    }
    for (int m = 0; m <= 16; m++) ch[m] /= s;
    const double fsc = pal ? 4.43361875 : 3.579545;
    for (int k = 0; k < LF_NG; k++) {
        const double f = LF_F0 - 0.05 * k; double ar, ai, br, bi, cr, ci;
        lf_h(f + fsc, ch, &ar, &ai, ver); lf_h(f, ch, &br, &bi, ver); lf_h(f - fsc, ch, &cr, &ci, ver);
        const double m0 = br * br + bi * bi > 1e-12 ? br * br + bi * bi : 1e-12;
        const double ur = (ar * br + ai * bi) / m0, ui = (ai * br - ar * bi) / m0, lr = (cr * br + ci * bi) / m0, li = (ci * br - cr * bi) / m0;
        d->lf_G[k][0] = (float)(0.5 * (ur + lr)); d->lf_G[k][1] = (float)(0.5 * (ui - li));      // (a + conj(b)) / 2
    }
    d->lf_gpal = pal; d->lf_gver = ver;
}
static void lf_eval(const aaf_t *d, double f, double *gr, double *gi) {
    double x = (LF_F0 - f) / 0.05; x = x < 0 ? 0 : x > LF_NG - 1 ? LF_NG - 1 : x;
    int i = (int)x; if (i > LF_NG - 2) i = LF_NG - 2; const double u = x - i;
    *gr = d->lf_G[i][0] + u * (d->lf_G[i + 1][0] - d->lf_G[i][0]); *gi = d->lf_G[i][1] + u * (d->lf_G[i + 1][1] - d->lf_G[i][1]);
}
static void lf_build(aaf_t *d) {
    if (d->lf_gpal != d->pal || d->lf_gver != (d->lf_ver == 2 ? 2 : 1)) lf_model(d, d->pal);
    double br, bi; lf_eval(d, d->lf_ver == 2 && d->lf_fb > LF_FBMAX ? LF_FBMAX : d->lf_fb, &br, &bi);
    // (U and V as sent: V is made smaller by cg_v / cg_u, so a turn of the subcarrier is a turn of (Cb, Cr / r))
    const double r = fabs((double)d->cg_v / (double)(fabsf(d->cg_u) > 1e-6f ? d->cg_u : -1e-6f)), w1 = d->kn_w1, w2 = d->kn_w2;
    const double c1 = d->kn_c1 / 32768.0, c2 = d->kn_c2 / 32768.0, a1 = 1 - c1, a2 = 1 - c1 - c2 > 0.02 ? 1 - c1 - c2 : 0.02;
    // (The curve is smooth against a level's 0.02 MHz: every 4th level worked out, the three between on a line. Not with a
    // gamma, whose levels are not evenly spaced.)
    const int st = d->lut_on ? 1 : 4; double k0r = 0, k0i = 0;
    for (int b = 0; b < 256 + st - 1; b += st) {
        double o = b;
        if (d->lut_on) { int lo = 0, hi = 255; while (lo < 255 && d->lut[lo + 1] <= b) lo++; while (hi > 0 && d->lut[hi - 1] >= b) hi--; o = 0.5 * (lo + hi); }
        const double v = 32.0 * o + 16.0, h1 = w1, h2 = w2 - c1 * (w2 - w1);    // (the knee undone: its two corners as drawn)
        const double vi = v <= h1 ? v : v <= h2 || w2 <= w1 ? w1 + (v - h1) / a1 : w2 + (v - h2) / a2;
        double gr, gi; lf_eval(d, (double)d->lf_fblk - vi / 32.0 * (double)d->lf_mpl, &gr, &gi);
        // (the multiplier k = G(f_burst) / G(f) = conj(q) |G_b|^2 / (|q|^2) with q = G(f) conj(G(f_burst)); PAL: 1 / Re(q / |G_b|^2))
        const double qr = gr * br + gi * bi, qi = gi * br - gr * bi, qm = br * br + bi * bi > 1e-12 ? br * br + bi * bi : 1e-12;
        double kr, ki = 0;
        if (d->pal) kr = qr > qm / LF_GMAX ? qm / qr : LF_GMAX;
        else { const double q2 = qr * qr + qi * qi > 1e-24 ? qr * qr + qi * qi : 1e-24; kr = qr * qm / q2; ki = -qi * qm / q2; }
        const double k2 = kr * kr + ki * ki;
        if (k2 > LF_GMAX * LF_GMAX) { const double s = LF_GMAX / sqrt(k2); kr *= s; ki *= s; }
        else if (k2 < 0.0625) { const double s = 0.25 / sqrt(k2 > 1e-12 ? k2 : 1e-12); kr *= s; ki *= s; }
        for (int j = b ? b - st + 1 : 0; j <= b && j < 256; j++) {
            const double w = (double)(b - j) / st, xr = 4096.0 * (kr + w * (k0r - kr)), xi = 4096.0 * (ki + w * (k0i - ki));
            d->lf_c[j] = (int16_t)lrint(xr); d->lf_s1[j] = (int16_t)lrint(xi / r); d->lf_s2[j] = (int16_t)lrint(xi * r);
        }
        k0r = kr; k0i = ki;
    }
    d->lf_tb = d->lf_fblk; d->lf_tm = d->lf_mpl; d->lf_tfb = d->lf_fb; d->lf_tpal = d->pal; d->lf_builds++;
}
// A row's colour, the table's mean over each cell's four pixels divided out (around the colour's zero, ou / ov)
// (One entry at the four pixels' mean level is quicker, but the dashes of a stretched read came out coloured a third more often.)
static void lf_row(aaf_t *d, int row, uint8_t *pc, int ou, int ov) {
    if (!(d->lf_mpl > 0)) return;
    // (The levels as read move by a few 10 kHz from line to line, and the table was made again for that many times a field.
    // Now by the field's first row, and within it only where they have really moved.)
    const float tol = row <= d->lf_row0 ? 1.0f : 5.0f; d->lf_row0 = row;
    if (fabsf(d->lf_fblk - d->lf_tb) > 0.03f * tol || fabsf(d->lf_mpl - d->lf_tm) > 0.01f * tol * d->lf_mpl || fabsf(d->lf_fb - d->lf_tfb) > 0.03f * tol || d->lf_tpal != d->pal || !(d->lf_tm > 0)) lf_build(d);
    const uint8_t *y = d->field[row]; const int wq = d->lf_wq;
    if (wq <= 0) return;
    for (int i = 0; i < NC; i++) {
        const uint8_t *p = y + 4 * i;
        const int32_t C = d->lf_c[p[0]] + d->lf_c[p[1]] + d->lf_c[p[2]] + d->lf_c[p[3]], S1 = d->lf_s1[p[0]] + d->lf_s1[p[1]] + d->lf_s1[p[2]] + d->lf_s1[p[3]];
        const int32_t S2 = d->lf_s2[p[0]] + d->lf_s2[p[1]] + d->lf_s2[p[2]] + d->lf_s2[p[3]], u = pc[4 * i] - ou, v = pc[4 * i + 1] - ov;
        int nu = (C * u - S1 * v + 8192) >> 14, nv = (S2 * u + C * v + 8192) >> 14;
        if (wq < 32767) { nu = u + (((nu - u) * wq + 16384) >> 15); nv = v + (((nv - v) * wq + 16384) >> 15); }   // (a noisy burst: less of the fix)
        nu += ou; nv += ov;
        nu = nu < 0 ? 0 : nu > 255 ? 255 : nu; nv = nv < 0 ? 0 : nv > 255 ? 255 : nv;
        pc[4 * i] = pc[4 * i + 2] = (uint8_t)nu; pc[4 * i + 1] = pc[4 * i + 3] = (uint8_t)nv;
    }
}
// The line filters, made for the standard, colour on / off and the sharpness.
// Luma: a pixel is 9/8 slot; pixel j of a burst at grid position ph lies PC0 + 9/8 (j + ph / 8) slots after the
// start of the burst before, and takes the 17 slots from LS0[j] on (counted from the burst two before). Per (ph, j)
// 17 taps by weighted least squares: flat (the slot's own averaging undone) up to the pass edge, nothing at the
// subcarrier +-0.5 MHz and above (colour off: flat to 4.2 MHz).
// Colour: per burst a cell of 18 slots (the burst and the one before) times the subcarrier's cos / -sin about the
// burst's start, Hann weighted, the sums made zero (no luma level in the colour); the line's burst the same over
// 32 slots from the line's anchor slot.
static const int LS0[8] = {2, 3, 4, 5, 7, 8, 9, 10};
// The tables of a standard and setting take 50 ms of a Cortex-A55 to work out (280 thousand cosines): the last few are
// kept (process-wide, under a lock), and aaf_prepare works out both standards' ahead (aaf_new does, for its first
// setting; whoever changes the colour or sharpness setting can, on its own thread), so that the first PAL line or a
// change in the menu does not hold the stream up for that long.
typedef struct { int ok, pal, colour, sharp, detail; int16_t lco[NPH][8][24], kx[3][8], kz[3][8], cmv[8], smv[8], bcr[32], bci[32], c72, s72; int boff; uint32_t f32; double fsc_slot; } design_t;
static design_t dkeep[8]; static unsigned dkeep_i; static volatile int dkeep_lock;
static void design_calc(design_t *k) {
    const double fsc = k->pal ? 4.43361875 : 3.579545, fs = FS_SLOT * 1e-6;
    enum { NF = 256 };
    static __thread double R[NTL][NTL]; double W[NF], D[NF];   // (per thread: aaf_prepare may run on another thread while a decoder designs its own)
    // The luma filter's target: flat to pe, a raised cosine down to se, nothing at the subcarrier. 17 slots are short
    // for it, so what the fit is told to care about decides how the 64 filters (8 pixels x 8 line phases, each with
    // its own fraction of a slot) differ from each other: with all of the pass band weighted alike they differed by
    // 5 % in gain and 24 ns in delay at 1 MHz and below (NTSC; PAL 33 ns), a ribbing 8 pixels wide on flat textures,
    // and the pass band dipped by 10 % at 1 MHz. Now the low frequencies weigh 30 times more (falling off around
    // 1.2 MHz) and the transition is wider: 2.7 % and 4 ns, flat within 2 % to 1.7 MHz, the subcarrier 4 dB further
    // down (micro/lresp.c in the fast20 notes measures it).
    const double pe = k->colour ? fsc - 1.58 : 4.2, se = k->colour ? fsc - 0.38 : 5.4;
    const double boost = 0.12 * (k->sharp - 2);
    // With colour (detail 0 .. 2, the menu's "DMA detail"): the classic decoder's picture for the same Sharpness
    // setting, so that one setting is one look and one grain in both decoders. Its target is the five-tap response of
    // ardsp.c (v3_calc_l5: 1 at 0, the level's gain G at 2 MHz, a null at 3.58 MHz, frequencies x 4.434 / 3.580 for
    // PAL), and on the screen its tracker's linear interpolation takes sinc^2(f / 8.4) off that (dma_wide.inc: 0.83
    // at 2 MHz, 0.64 at 3): detail 0 and 1 (STANDARD, FINE) are that product, detail 2 (CRISP) the target itself.
    // Near the subcarrier the fall of the filter before is kept (nothing from the subcarrier - 0.38 MHz on), where
    // the classic leaves a little chroma in the luma. Detail 3 (a test's, AAF_DETAIL=3) and colour off: the filter
    // before, flat to the pass edge - on the capture card it showed 1.7 to 2 times the classic's amplitude at 2 to
    // 3.5 MHz, detail and noise alike (frame-to-frame noise 6.8 levels against 4.8).
    static const double g8[8] = {0.70, 0.78, 0.85, 1.0, 1.15, 1.3, 1.45, 1.6};
    const int cls = k->colour && k->detail != 3;
    const double fsr5 = 400.0 / 46.0, sc5 = k->pal ? 4.43361875 / 3.579545 : 1.0, w0 = 2 * M_PI * 3.579545 / fsr5, w1 = 2 * M_PI * 2.0 / fsr5;
    const double p0 = 2 - 2 * cos(w0), q0 = 2 - 2 * cos(2 * w0), p1 = 2 - 2 * cos(w1), q1 = 2 - 2 * cos(2 * w1);
    const double a5 = ((1 - g8[k->sharp & 7]) * p0 - p1) / (q1 * p0 - q0 * p1), b5 = (1 - q0 * a5) / p0;
    for (int i = 0; i < NF; i++) {
        const double f = (i + 0.5) / NF * 0.5, fm = f * fs, x = M_PI * f, sinc = sin(x) / x;
        if (cls) {
            const double fx = fm / sc5, w = 2 * M_PI * fx / fsr5, gx = M_PI * fm / 8.4, sg = sin(gx) / gx;
            if (fx < 3.579545 && fm < se) {
                double t = 1 - b5 * (2 - 2 * cos(w)) - a5 * (2 - 2 * cos(2 * w));
                if (k->detail < 2) {
                    // (and its window design lets the band fall early: against the classic on the capture card the
                    // product above still showed 1.05 times the amplitude at 1 - 1.5 MHz, 1.15 at 1.5 - 2 and 1.2 to
                    // 1.3 from 2 MHz on, PAL, 2026-12-11; that taken off, over 0.8 - 2 MHz of the NTSC scale)
                    const double u = fx <= 0.8 ? 0 : fx >= 2.0 ? 1 : (fx - 0.8) / 1.2;
                    t *= sg * sg / (1.0 + 0.25 * u * u * (3 - 2 * u));
                }
                if (fm > se - 0.6) t *= 0.5 * (1 + cos(M_PI * (fm - (se - 0.6)) / 0.6));
                D[i] = t / sinc; W[i] = 1.0 + 30.0 * exp(-(fm / 1.2) * (fm / 1.2));
            } else { D[i] = 0; W[i] = fm < fsc + 0.5 ? 4.0 : 1.0; }
        } else if (fm <= pe) { D[i] = (1.0 + boost * (fm / pe) * (fm / pe)) / sinc; W[i] = 1.0 + 30.0 * exp(-(fm / 1.2) * (fm / 1.2)); }
        else if (fm < se) { D[i] = 0.5 * (1 + cos(M_PI * (fm - pe) / (se - pe))) / sinc; W[i] = 0.3; }
        else { D[i] = 0; W[i] = k->colour && fm < fsc + 0.5 ? 4.0 : 1.0; }
    }
    double rr[NTL];
    for (int k = 0; k < NTL; k++) { rr[k] = 0; for (int i = 0; i < NF; i++) rr[k] += W[i] * cos(2 * M_PI * (i + 0.5) / NF * 0.5 * k); }
    for (int k = 0; k < NTL; k++) for (int l = 0; l < NTL; l++) R[k][l] = rr[abs(k - l)] + (k == l ? 1e-9 * NF : 0);
    for (int i = 0; i < NTL; i++)                              // Cholesky, in place (lower)
        for (int j = 0; j <= i; j++) { double s = R[i][j]; for (int k = 0; k < j; k++) s -= R[i][k] * R[j][k]; R[i][j] = i == j ? sqrt(s) : s / R[j][j]; }
    memset(k->lco, 0, sizeof k->lco);
    for (int ph = 0; ph < NPH; ph++) for (int j = 0; j < 8; j++) {
        const double dl = 9.0 + PC0 + PXS * (j + ph / 8.0) - LS0[j];        // the pixel's place from the first tap's slot start
        double h[NTL], sum = 0;
        for (int k = 0; k < NTL; k++) { h[k] = 0; for (int i = 0; i < NF; i++) h[k] += W[i] * D[i] * cos(2 * M_PI * (i + 0.5) / NF * 0.5 * (k + 0.5 - dl)); }
        for (int i = 0; i < NTL; i++) { double y = h[i]; for (int k = 0; k < i; k++) y -= R[i][k] * h[k]; h[i] = y / R[i][i]; }
        for (int i = NTL - 1; i >= 0; i--) { double y = h[i]; for (int k = i + 1; k < NTL; k++) y -= R[k][i] * h[k]; h[i] = y / R[i][i]; }
        for (int k = 0; k < NTL; k++) sum += h[k];
        int isum = 0, imax = 0; int16_t *o = k->lco[ph][j];
        for (int k = 0; k < NTL; k++) { int v = (int)lrint(h[k] / sum * 32768.0); v = v > 32767 ? 32767 : v; o[k] = (int16_t)v; isum += v; if (abs(v) > abs(o[imax])) imax = k; }
        { const int v = o[imax] + 32768 - isum; o[imax] = (int16_t)(v > 32767 ? 32767 : v); }      // (the level exact)
    }
    // colour cells and burst
    k->fsc_slot = fsc / fs; k->f32 = (uint32_t)llrint(k->fsc_slot * 4294967296.0);
    {
        double wr[18], wi[18], ww[18], sw = 0, sr = 0, si = 0;
        for (int q = 0; q < 18; q++) { const double x = q + 0.5 - 9, wn = 0.5 * (1 + cos(2 * M_PI * x / 18)), th = 2 * M_PI * k->fsc_slot * x; ww[q] = wn; wr[q] = wn * cos(th); wi[q] = -wn * sin(th); sw += wn; sr += wr[q]; si += wi[q]; }
        memset(k->kx, 0, sizeof k->kx); memset(k->kz, 0, sizeof k->kz);
        for (int q = 0; q < 18; q++) { k->kx[q >> 3][q & 7] = (int16_t)lrint((wr[q] - ww[q] * sr / sw) * 2 / sw * 32768.0); k->kz[q >> 3][q & 7] = (int16_t)lrint((wi[q] - ww[q] * si / sw) * 2 / sw * 32768.0); }
        for (int m = 0; m < 8; m++) { k->cmv[m] = (int16_t)lrint(32767.0 * cos(2 * M_PI * k->fsc_slot * 9 * m)); k->smv[m] = (int16_t)lrint(32767.0 * sin(2 * M_PI * k->fsc_slot * 9 * m)); }
    }
    {
        const int n = 32; const double c = 6.55 * US; const int o = (int)floor(c) - n / 2;
        double wr[32], wi[32], ww[32], sw = 0, sr = 0, si = 0;
        for (int t = 0; t < n; t++) {
            const double x = o + t + 0.5 - c, wn = fabs(x) < n / 2.0 ? 0.5 * (1 + cos(2 * M_PI * x / n)) : 0, th = 2 * M_PI * k->fsc_slot * (o + t + 0.5);
            ww[t] = wn; wr[t] = wn * cos(th); wi[t] = -wn * sin(th); sw += wn; sr += wr[t]; si += wi[t];
        }
        for (int t = 0; t < n; t++) { k->bcr[t] = (int16_t)lrint((wr[t] - ww[t] * sr / sw) * 2 / sw * 32768.0); k->bci[t] = (int16_t)lrint((wi[t] - ww[t] * si / sw) * 2 / sw * 32768.0); }
        k->boff = o;
    }
    k->c72 = (int16_t)lrint(32767.0 * cos(2 * M_PI * k->fsc_slot * 72)); k->s72 = (int16_t)lrint(32767.0 * sin(2 * M_PI * k->fsc_slot * 72));
    k->ok = 1;
}
static void design_for(int pal, int colour, int sharp, int detail, design_t *k) {
    while (__atomic_exchange_n(&dkeep_lock, 1, __ATOMIC_ACQUIRE)) ;
    for (int i = 0; i < 8; i++) if (dkeep[i].ok && dkeep[i].pal == pal && dkeep[i].colour == colour && dkeep[i].sharp == sharp && dkeep[i].detail == detail) { *k = dkeep[i]; __atomic_store_n(&dkeep_lock, 0, __ATOMIC_RELEASE); return; }
    __atomic_store_n(&dkeep_lock, 0, __ATOMIC_RELEASE);
    memset(k, 0, sizeof *k); k->pal = pal; k->colour = colour; k->sharp = sharp; k->detail = detail; design_calc(k);
    while (__atomic_exchange_n(&dkeep_lock, 1, __ATOMIC_ACQUIRE)) ;
    dkeep[dkeep_i++ & 7] = *k;
    __atomic_store_n(&dkeep_lock, 0, __ATOMIC_RELEASE);
}
void aaf_prepare(int colour, int sharpness, int detail) {
    design_t *k = malloc(sizeof *k); if (!k) return;
    colour = colour != 0; sharpness = sharpness < 0 ? 0 : sharpness > 7 ? 7 : sharpness; detail = detail < 0 ? 0 : detail > 3 ? 3 : detail;
    design_for(0, colour, sharpness, detail, k); design_for(1, colour, sharpness, detail, k);
    free(k);
}
static void design(aaf_t *d) {
    design_t *k = malloc(sizeof *k); if (!k) return;
    design_for(d->pal, d->colour, d->sharp, d->detail, k);
    memcpy(d->lco, k->lco, sizeof d->lco); memcpy(d->kx, k->kx, sizeof d->kx); memcpy(d->kz, k->kz, sizeof d->kz); memcpy(d->cmv, k->cmv, sizeof d->cmv); memcpy(d->smv, k->smv, sizeof d->smv);
    memcpy(d->bcr, k->bcr, sizeof d->bcr); memcpy(d->bci, k->bci, sizeof d->bci); d->c72 = k->c72; d->s72 = k->s72; d->boff = k->boff; d->f32 = k->f32; d->fsc_slot = k->fsc_slot; d->cg_kt = 36.0f * powf(sinf((float)(2 * M_PI) * (float)k->fsc_slot), 4.0f);
    d->tab_pal = d->pal; d->tab_colour = d->colour; d->tab_sharp = d->sharp; d->tab_detail = d->detail;
    free(k);
}

// ---------------------------------------------------------------- luma
// One pixel from 17 slots in time order (the reference; also the single pixels at a unit's change)
static inline uint8_t pix_c(const aaf_t *d, const int16_t *w, const int16_t *k) {
    int16_t y = qrdmulh(w[0], k[0]);
    for (int t = 1; t < NTL; t++) y = qrdmlah(y, w[t], k[t]);
    int16_t v = sat16((int)y - d->ln_black); v = qshl16(v, d->ln_sh); v = qdmulh(v, d->ln_gain); if (v < 0) v = 0;
    const int k1 = v > d->kn_w1 ? v - d->kn_w1 : 0, k2 = v > d->kn_w2 ? v - d->kn_w2 : 0;
    v = qrdmlsh(v, k1, d->kn_c1); v = qrdmlsh(v, k2, d->kn_c2);
    const int o = v >> 5;
    return (uint8_t)(o < 0 ? 0 : o > 255 ? 255 : o);
}
// A group's pixels (8 a burst, in time order) from its slot rows C and those of the group before (Pv: its last two
// bursts are the first lanes' history). The pixels lie one burst back: the filter reaches into the lane's own burst.
// The half kernel makes every second pixel (those of parity par in the burst): 4 a burst.
static void luma_c(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int ph, int half, int par, uint8_t *o) {
    for (int m = 0; m < 8; m++) {
        int16_t w[27];
        for (int r = 0; r < 9; r++) { w[18 + r] = C[r][m]; w[9 + r] = m >= 1 ? C[r][m - 1] : Pv[r][7]; w[r] = m >= 2 ? C[r][m - 2] : Pv[r][6 + m]; }
        if (half) for (int i = 0; i < 4; i++) o[4 * m + i] = pix_c(d, w + LS0[2 * i + par], d->lco[ph][2 * i + par]);
        else for (int j = 0; j < 8; j++) o[8 * m + j] = pix_c(d, w + LS0[j], d->lco[ph][j]);
    }
}
#ifdef AAF_NEON
#define LUMA_HEAD \
    int16x8_t S[27]; \
    const int16x8_t black = vdupq_n_s16(d->ln_black), shv = vdupq_n_s16(d->ln_sh), gain = vdupq_n_s16(d->ln_gain), z = vdupq_n_s16(0); \
    const int16x8_t c1 = vdupq_n_s16(d->kn_c1), c2 = vdupq_n_s16(d->kn_c2); const uint16x8_t w1 = vdupq_n_u16(d->kn_w1), w2 = vdupq_n_u16(d->kn_w2); \
    _Pragma("GCC unroll 9") \
    for (int r = 0; r < 9; r++) { const int16x8_t c = vld1q_s16(C[r]), p = vld1q_s16(Pv[r]); S[18 + r] = c; S[9 + r] = vextq_s16(p, c, 7); S[r] = vextq_s16(p, c, 6); }
// pixel row j: the filter, the level, the roll-off; out: the output step in the top byte
#define TAP(t, kv, l) y = vqrdmlahq_laneq_s16(y, S[s0 + t], kv, l)
#define LUMA_ROW(j, out) do { \
        const int s0 = LS0[j]; const int16_t *k = d->lco[ph][j]; \
        const int16x8_t k0 = vld1q_s16(k), k1 = vld1q_s16(k + 8), k2 = vld1q_s16(k + 16); \
        int16x8_t y = vqrdmulhq_laneq_s16(S[s0], k0, 0); \
        TAP(1, k0, 1); TAP(2, k0, 2); TAP(3, k0, 3); TAP(4, k0, 4); TAP(5, k0, 5); TAP(6, k0, 6); TAP(7, k0, 7); \
        TAP(8, k1, 0); TAP(9, k1, 1); TAP(10, k1, 2); TAP(11, k1, 3); TAP(12, k1, 4); TAP(13, k1, 5); TAP(14, k1, 6); TAP(15, k1, 7); TAP(16, k2, 0); \
        y = vmaxq_s16(vqdmulhq_s16(vqshlq_s16(vqsubq_s16(y, black), shv), gain), z); \
        const uint16x8_t u = vreinterpretq_u16_s16(y); \
        y = vqrdmlshq_s16(y, vreinterpretq_s16_u16(vqsubq_u16(u, w1)), c1); \
        y = vqrdmlshq_s16(y, vreinterpretq_s16_u16(vqsubq_u16(u, w2)), c2); \
        out = vqshluq_n_s16(y, 3); } while (0)
static inline __attribute__((always_inline)) void luma_neon(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int ph, uint8_t *o) {
    LUMA_HEAD
    uint16x8_t T[8];
#pragma GCC unroll 8
    for (int j = 0; j < 8; j++) LUMA_ROW(j, T[j]);
    // two rows' bytes side by side in each lane, then the lanes' 8 bytes in a row: time order
    uint16x8x4_t q; q.val[0] = vsriq_n_u16(T[1], T[0], 8); q.val[1] = vsriq_n_u16(T[3], T[2], 8); q.val[2] = vsriq_n_u16(T[5], T[4], 8); q.val[3] = vsriq_n_u16(T[7], T[6], 8);
    vst4q_u16((uint16_t *)o, q);
}
static inline __attribute__((always_inline)) void luma_half_neon(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int ph, const int par, uint8_t *o) {
    LUMA_HEAD
    uint16x8_t T[4];
#pragma GCC unroll 4
    for (int i = 0; i < 4; i++) LUMA_ROW(2 * i + par, T[i]);
    uint16x8x2_t q; q.val[0] = vsriq_n_u16(T[1], T[0], 8); q.val[1] = vsriq_n_u16(T[3], T[2], 8);
    vst2q_u16((uint16_t *)o, q);
}
#undef TAP
#endif
KRN void luma_k(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int ph, uint8_t *o) {
#ifdef AAF_NEON
    if (!d->ref) { luma_neon(d, C, Pv, ph, o); return; }
#endif
    luma_c(d, C, Pv, ph, 0, 0, o);
}
static inline void luma_hk(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int ph, int par, uint8_t *o) {
#ifdef AAF_NEON
    if (!d->ref) { if (par) luma_half_neon(d, C, Pv, ph, 1, o); else luma_half_neon(d, C, Pv, ph, 0, o); return; }
#endif
    luma_c(d, C, Pv, ph, 1, par, o);
}
// the odd pixels of a line from its even ones h[-1 .. 391] (4 taps: -1 9 9 -1), all 780 out
static void luma_up(const aaf_t *d, const uint8_t *h, uint8_t *o) {
    (void)d;
#ifdef AAF_NEON
    if (!d->ref) {
        for (int n = 0; n < 25; n++) {
            const int i = n < 24 ? 16 * n : AAF_COLS / 2 - 16;
            const uint8x16_t a = vld1q_u8(h + i - 1), b = vld1q_u8(h + i), c = vld1q_u8(h + i + 1), e = vld1q_u8(h + i + 2);
            const uint16x8_t s1 = vaddl_u8(vget_low_u8(b), vget_low_u8(c)), s2 = vaddl_u8(vget_low_u8(a), vget_low_u8(e)), s3 = vaddl_high_u8(b, c), s4 = vaddl_high_u8(a, e);
            const int16x8_t t1 = vreinterpretq_s16_u16(vsubq_u16(vaddq_u16(vshlq_n_u16(s1, 3), s1), s2)), t2 = vreinterpretq_s16_u16(vsubq_u16(vaddq_u16(vshlq_n_u16(s3, 3), s3), s4));
            uint8x16x2_t q; q.val[0] = b; q.val[1] = vcombine_u8(vqrshrun_n_s16(t1, 4), vqrshrun_n_s16(t2, 4));
            vst2q_u8(o + 2 * i, q);
        }
        return;
    }
#endif
    for (int i = 0; i < AAF_COLS / 2; i++) { const int t = (9 * (h[i] + h[i + 1]) - (h[i - 1] + h[i + 2]) + 8) >> 4; o[2 * i] = h[i]; o[2 * i + 1] = (uint8_t)(t < 0 ? 0 : t > 255 ? 255 : t); }
}
#define HBO 40
// the slots of a unit's change: its two, or a hole's, all of the last rate. A field left out for the cores' sake is a hole
// of some 450000 of them, 25 times a second: 64 slots at a time (one by one it took 11 % of an AR9311's core).
static void hole_slots(aaf_t *d, int nxh, int16_t v) {
    int16_t *restrict o = d->fb + d->fb_n; const int n = 2 + nxh; int i = 0;
#ifdef AAF_NEON
    const int16x8_t q = vdupq_n_s16(v); const int16x8x4_t q4 = {{q, q, q, q}};
    for (; i + 64 <= n; i += 64) { vst1q_s16_x4(o + i, q4); vst1q_s16_x4(o + i + 32, q4); }
#endif
    for (; i < n; i++) o[i] = v;
    d->fb_n += n;
}
// A hole of the stream just before its fill (nxh slots and the two every unit's change has); is any of a pixel's slots in one?
static inline void hole_note(aaf_t *d, int nxh) {
    if (nxh <= 8) return;
    const int k = d->hol_k++ & 3; d->hol_lo[k] = d->fb_n0 + d->fb_n; d->hol_hi = d->hol_hi4[k] = d->hol_lo[k] + 2 + nxh;
}
// (does [a, b) touch one of the last holes?)
static inline int hole_in(const aaf_t *d, double a, double b) { if (a >= (double)d->hol_hi) return 0; for (int k = 0; k < 4; k++) if (b > (double)d->hol_lo[k] && a < (double)d->hol_hi4[k]) return 1; return 0; }
static inline int in_hole(const aaf_t *d, int64_t w) { for (int k = 0; k < 4; k++) if (w + NTL > d->hol_lo[k] && w < d->hol_hi4[k]) return 1; return 0; }
// (does one of them have all of [a, b)?)
static inline int hole_has(const aaf_t *d, double a, double b) { if (a >= (double)d->hol_hi) return 0; for (int k = 0; k < 4; k++) if (a >= (double)d->hol_lo[k] && b <= (double)d->hol_hi4[k]) return 1; return 0; }
// (the first pixel from x on that may lie behind the hole x lies in, NTL + 16 slots early; bit for bit the same as asking each)
static inline int hole_past(const aaf_t *d, int64_t w, int x) {
    for (int k = 0; k < 4; k++) if (w + NTL > d->hol_lo[k] && w < d->hol_hi4[k]) {
        const double u = ((double)d->hol_hi4[k] - NTL - 16 - d->ln_ta + d->slip) * (1.0 / PXS) - 0.5;
        const int n = u > 4000.0 ? 4000 : u < 0 ? 0 : (int)u; if (n > x) x = n;
    }
    return x;
}
// columns c0 .. c1 - 1 of the line one by one, from the slots in time order (colour on: the even ones)
HOT static void luma_fill(aaf_t *d, int c0, int c1) {
    uint8_t *row = d->field[d->ln_row], *hb = d->hb + HBO; const int64_t lo = d->fb_n0, hi = d->fb_n0 + d->fb_n; const int hr = d->ln_hr;
    const int xe = hr ? AAF_COLS + 4 : AAF_COLS; int x = c0 < (hr ? -2 : 0) ? (hr ? -2 : 0) : c0;
    if (hr) x += x & 1;
    for (; x < c1 && x < xe; x += 1 + hr) {
        const double tc = d->ln_ta + PXS * (x + 0.5) - d->slip;          // the pixel's middle, in slots
        const int64_t Q = (int64_t)floor(64.0 * tc + 0.5) - 645;         // = 64 w + 9 k - 64 LS0[j], k = 8 j + ph (645 = 64 (9 + PC0))
        const int k = (int)(((Q & 63) * 57) & 63), j = k >> 3; const int64_t w = (Q - 9 * k) / 64 + LS0[j];
        if (w < lo || w + NTL > hi) continue;
        if (d->hol_hi > w && in_hole(d, w)) { const int n = hole_past(d, w, x); if (n > x + 1) x += (n - x - 1) & ~hr; continue; }   // (in a hole of the stream: the field before stays)
        const uint8_t v = pix_c(d, slot(d, w), d->lco[k & 7][j]);
        if (hr) hb[x >> 1] = v; else row[x] = v;
    }
}
// The group whose first slot is at time Tg (lanes from lv on are new): where its pixels fall in the line. The pixel
// grid is the bursts' (8 pixels a burst), moved in eighths of a pixel to the line's start.
INL void luma_group(aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], double Tg, int lv, int keep) {
    int n8;
    if (d->ln_n8ok && !lv) n8 = d->ln_n8 + 512;                                 // (72 slots on: 64 pixels)
    else { const double u = (Tg - 9.0 + PC0 - d->ln_ta) * (1.0 / PXS) - 0.5; n8 = u < -3000.0 ? -24000 : u > 3000.0 ? 24000 : (int)floor(8.0 * u + 0.5); }
    d->ln_n8 = n8; d->ln_n8ok = keep;
    if (n8 < -800 || n8 > 8 * (AAF_COLS + 8)) return;
    const int X = (n8 + 7) >> 3, ph = 8 * X - n8, c0 = X + 8 * lv, c1 = X + 64;
    if (c1 <= -2 || c0 >= AAF_COLS + 4) return;
    if (c0 > d->ln_col) luma_fill(d, d->ln_col, c0);
    uint8_t tmp[64];
    if (d->ln_hr) {
        const int par = X & 1, i0 = (X + par) >> 1, direct = !lv && i0 >= -32 && i0 <= AAF_COLS / 2 + 8; uint8_t *hb = d->hb + HBO;     // the group's pixels of this parity are the line's even ones
        luma_hk(d, C, Pv, ph, par, direct ? hb + i0 : tmp);
        if (!direct) for (int i = 4 * lv; i < 32; i++) { const int x = i0 + i; if (x >= -HBO && x < AAF_COLS / 2 + HBO) hb[x] = tmp[i]; }
    } else if (c1 > 0 && c0 < AAF_COLS) {
        uint8_t *row = d->field[d->ln_row]; const int direct = !lv && X >= 0 && c1 <= AAF_COLS;
        luma_k(d, C, Pv, ph, direct ? row + X : tmp);
        if (!direct) { const int a = c0 < 0 ? 0 : c0, b = c1 > AAF_COLS ? AAF_COLS : c1; memcpy(row + a, tmp + (a - X), (size_t)(b - a)); }
    }
    d->ln_col = c1;
}

// ---------------------------------------------------------------- colour
static inline void cdot(const int16_t *f, const int16_t *cr, const int16_t *ci, int n, int32_t *re, int32_t *im) {
#ifdef AAF_NEON
    int32x4_t ar = vdupq_n_s32(0), ai = vdupq_n_s32(0);
    for (int t = 0; t < n; t += 8) {
        const int16x8_t x = vld1q_s16(f + t), r = vld1q_s16(cr + t), i = vld1q_s16(ci + t);
        ar = vmlal_s16(ar, vget_low_s16(x), vget_low_s16(r)); ar = vmlal_high_s16(ar, x, r);
        ai = vmlal_s16(ai, vget_low_s16(x), vget_low_s16(i)); ai = vmlal_high_s16(ai, x, i);
    }
    *re = vaddvq_s32(ar); *im = vaddvq_s32(ai);
#else
    int32_t sr = 0, si = 0;
    for (int t = 0; t < n; t++) { sr += f[t] * cr[t]; si += f[t] * ci[t]; }
    *re = sr; *im = si;
#endif
}
// The colour gate (the classic decoder's: dma_wide.inc dmaw_gate). A colour is one tone in the subcarrier's band, and
// it lasts; what a sharp edge, a small bright thing, the OSD's glyphs or noise leave in the band is short or not a
// tone. Per burst the band's energy e: the second differences two slots apart (a band-pass about a quarter of the
// slot rate, 4.17 MHz: -17 dB at 1 MHz, -7 dB at 2), one a slot (each slot with the ones two and four before it), an
// eighth each, squared. Two cells next to each other (their windows, each a raised cosine over two bursts, add up to
// a flat one as long as the classic's, 1.07 us), the two lines of a colour row as one (cgate_row): the tone they
// share A = |their mean, a quarter|^2, the band's energy under them E = e / 2 + e + e / 2 of their three bursts. For
// a lasting tone E = kt A (kt = 36 sin^4(2 pi fsc x 60 ns): 35.3 PAL, 32.6 NTSC); r = kt A / E falls with whatever
// else is in the band and with a tone that fills only a part. The gate is closed below lo and open from hi, a
// straight ramp between (0.25 and 0.55 for the classic's 0.2 and 0.35 of its own measure: aaf_set_colour_gate), one
// value for the two cells' four colour samples. One division and no product that feeds a sum: the same bits with and
// without fused multiply-adds. w (Q15): how much of the gate is applied on this line (less on a noisy signal, where
// the band's noise would close it on real colours).
static inline int cg_d2(int a, int b, int c) { return sat16(((a + c) >> 1) - b) >> 2; }
static inline int cg_q(int ua, int ub, int va, int vb, int32_t E, float rlo, float kg, int w) {
    const int32_t x = sat16(ua + ub) >> 3, z = (sat16(va + vb) * 181) >> 10, A = x * x + z * z;   // (V as sent: x 1.414, 181 / 128)
    float g = ((float)A / (float)(E > 1 ? E : 1) - rlo) * kg; g = g < 0.0f ? 0.0f : g > 1.0f ? 1.0f : g;
    const int q15 = (int)(g * 32767.0f);
    return 32767 - (((32767 - q15) * w) >> 15);
}
// Per burst the chroma phasor of its cell (X + iZ about the burst's start), turned by the reference rc + i rs of the
// lane (the subcarrier at the cell's time against the line's burst, the gain in it): U and V x 64.
static void cells_c(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], const int16_t *rc, const int16_t *rs, int16_t *Uo, int16_t *Vo, int32_t *Eo) {
    const int16_t *kx = &d->kx[0][0], *kz = &d->kz[0][0];
    for (int m = 0; m < 8; m++) {
        int16_t X[4] = {0, 0, 0, 0}, Z[4] = {0, 0, 0, 0};          // (the burst before / this one, even / odd rows)
        for (int r = 0; r < 9; r++) {
            const int16_t p = m ? C[r][m - 1] : Pv[r][7], c = C[r][m]; const int a = r & 1;
            X[a] = qrdmlah(X[a], p, kx[r]); Z[a] = qrdmlah(Z[a], p, kz[r]); X[2 + a] = qrdmlah(X[2 + a], c, kx[9 + r]); Z[2 + a] = qrdmlah(Z[2 + a], c, kz[9 + r]);
        }
        const int16_t Xs = qshl16(sat16(sat16(X[0] + X[1]) + sat16(X[2] + X[3])), d->ln_csh), Zs = qshl16(sat16(sat16(Z[0] + Z[1]) + sat16(Z[2] + Z[3])), d->ln_csh);
        Uo[m] = sat16(qdmulh(Xs, rc[m]) + qdmulh(Zs, rs[m])); Vo[m] = qdmulh(sat16(qdmulh(Zs, rc[m]) - qdmulh(Xs, rs[m])), d->ln_kv);
        if (Eo) {                                                     // (the band's energy of this burst: each slot with the ones two and four before)
            int32_t E = 0;
            for (int k = 0; k < 9; k++) {
                const int f2 = k >= 2 ? C[k - 2][m] : m ? C[k + 7][m - 1] : Pv[k + 7][7], f4 = k >= 4 ? C[k - 4][m] : m ? C[k + 5][m - 1] : Pv[k + 5][7];
                const int h = cg_d2(C[k][m], f2, f4); E += h * h;
            }
            Eo[m] = E;
        }
    }
}
static void rot_c(const aaf_t *d, int cg, int sg, int16_t *rc, int16_t *rs) {
    for (int m = 0; m < 8; m++) { rc[m] = sat16(qdmulh(d->cmv[m], cg) - qdmulh(d->smv[m], sg)); rs[m] = sat16(qdmulh(d->smv[m], cg) + qdmulh(d->cmv[m], sg)); }
}
// the reference a group on: turned by 72 slots of the subcarrier
static void rstep_c(aaf_t *d) {
    for (int m = 0; m < 8; m++) {
        const int16_t c = d->ln_rc[m], s = d->ln_rs[m];
        d->ln_rc[m] = sat16(qrdmulh(c, d->c72) - qrdmulh(s, d->s72)); d->ln_rs[m] = sat16(qrdmulh(s, d->c72) + qrdmulh(c, d->s72));
    }
}
// two colour samples a cell (4 pixels each), on the line between the cell before and this one (w1, w1 + 1/2 of the way)
static void cout_c(aaf_t *d, const int16_t *Uv, const int16_t *Vv, int w1, int16_t *ou, int16_t *ov) {
    for (int m = 0; m < 8; m++) {
        const int16_t up = m ? Uv[m - 1] : d->uh[7], vp = m ? Vv[m - 1] : d->vh[7], du = sat16(Uv[m] - up), dv = sat16(Vv[m] - vp);
        ou[2 * m] = sat16(up + qrdmulh(du, w1)); ou[2 * m + 1] = sat16(up + qrdmulh(du, w1 + 16384));
        ov[2 * m] = sat16(vp + qrdmulh(dv, w1)); ov[2 * m + 1] = sat16(vp + qrdmulh(dv, w1 + 16384));
    }
    memcpy(d->uh, Uv, 16); memcpy(d->vh, Vv, 16);
}
#ifdef AAF_NEON
typedef struct { int16x8_t kx0, kx1, kx2, kz0, kz1, kz2, sh, kv; } cellk_t;
#define CELLK(d) {vld1q_s16((d)->kx[0]), vld1q_s16((d)->kx[1]), vld1q_s16((d)->kx[2]), vld1q_s16((d)->kz[0]), vld1q_s16((d)->kz[1]), vld1q_s16((d)->kz[2]), vdupq_n_s16((d)->ln_csh), vdupq_n_s16((d)->ln_kv)}
static inline __attribute__((always_inline)) void cells_v(const cellk_t *K, const int16_t (*C)[8], const int16_t (*Pv)[8], int16x8_t c, int16x8_t s, int16x8_t *Uo, int16x8_t *Vo, int32_t *Eo) {
    const int16x8_t kx0 = K->kx0, kx1 = K->kx1, kx2 = K->kx2, kz0 = K->kz0, kz1 = K->kz1, kz2 = K->kz2, sh = K->sh;
    int16x8_t X[4], Z[4];
#define CR0(r, pa, pb, pl, ca, cb, cl) { const int16x8_t c = vld1q_s16(C[r]), p = vextq_s16(vld1q_s16(Pv[r]), c, 7); \
    X[r] = vqrdmulhq_laneq_s16(p, pa, pl); Z[r] = vqrdmulhq_laneq_s16(p, pb, pl); X[2 + r] = vqrdmulhq_laneq_s16(c, ca, cl); Z[2 + r] = vqrdmulhq_laneq_s16(c, cb, cl); }
#define CR(r, pa, pb, pl, ca, cb, cl) { const int16x8_t c = vld1q_s16(C[r]), p = vextq_s16(vld1q_s16(Pv[r]), c, 7); const int a = (r) & 1; \
    X[a] = vqrdmlahq_laneq_s16(X[a], p, pa, pl); Z[a] = vqrdmlahq_laneq_s16(Z[a], p, pb, pl); X[2 + a] = vqrdmlahq_laneq_s16(X[2 + a], c, ca, cl); Z[2 + a] = vqrdmlahq_laneq_s16(Z[2 + a], c, cb, cl); }
    CR0(0, kx0, kz0, 0, kx1, kz1, 1) CR0(1, kx0, kz0, 1, kx1, kz1, 2) CR(2, kx0, kz0, 2, kx1, kz1, 3) CR(3, kx0, kz0, 3, kx1, kz1, 4) CR(4, kx0, kz0, 4, kx1, kz1, 5)
    CR(5, kx0, kz0, 5, kx1, kz1, 6) CR(6, kx0, kz0, 6, kx1, kz1, 7) CR(7, kx0, kz0, 7, kx2, kz2, 0) CR(8, kx1, kz1, 0, kx2, kz2, 1)
#undef CR
#undef CR0
    const int16x8_t Xs = vqshlq_s16(vqaddq_s16(vqaddq_s16(X[0], X[1]), vqaddq_s16(X[2], X[3])), sh), Zs = vqshlq_s16(vqaddq_s16(vqaddq_s16(Z[0], Z[1]), vqaddq_s16(Z[2], Z[3])), sh);
    *Uo = vqaddq_s16(vqdmulhq_s16(Xs, c), vqdmulhq_s16(Zs, s));
    *Vo = vqdmulhq_s16(vqsubq_s16(vqdmulhq_s16(Zs, c), vqdmulhq_s16(Xs, s)), K->kv);
    if (Eo) {                                                         // (the bursts' band energy, for the colour gate)
        const int16x8_t c0 = vld1q_s16(C[0]), c1 = vld1q_s16(C[1]), c2 = vld1q_s16(C[2]), c3 = vld1q_s16(C[3]), c4 = vld1q_s16(C[4]), c5 = vld1q_s16(C[5]), c6 = vld1q_s16(C[6]), c7 = vld1q_s16(C[7]), c8 = vld1q_s16(C[8]);
        const int16x8_t p5 = vextq_s16(vld1q_s16(Pv[5]), c5, 7), p6 = vextq_s16(vld1q_s16(Pv[6]), c6, 7), p7 = vextq_s16(vld1q_s16(Pv[7]), c7, 7), p8 = vextq_s16(vld1q_s16(Pv[8]), c8, 7);
        int32x4_t el, eh;
#define CE0(a, f2, f4) { const int16x8_t h = vshrq_n_s16(vqsubq_s16(vhaddq_s16(a, f4), f2), 2); el = vmull_s16(vget_low_s16(h), vget_low_s16(h)); eh = vmull_high_s16(h, h); }
#define CE(a, f2, f4) { const int16x8_t h = vshrq_n_s16(vqsubq_s16(vhaddq_s16(a, f4), f2), 2); el = vmlal_s16(el, vget_low_s16(h), vget_low_s16(h)); eh = vmlal_high_s16(eh, h, h); }
        CE0(c0, p7, p5) CE(c1, p8, p6) CE(c2, c0, p7) CE(c3, c1, p8) CE(c4, c2, c0) CE(c5, c3, c1) CE(c6, c4, c2) CE(c7, c5, c3) CE(c8, c6, c4)
#undef CE
#undef CE0
        vst1q_s32(Eo, el); vst1q_s32(Eo + 4, eh);
    }
}
INL void cells_neon(const aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], const int16_t *rc, const int16_t *rs, int16_t *Uo, int16_t *Vo, int32_t *Eo) {
    const cellk_t K = CELLK(d); int16x8_t u, v; cells_v(&K, C, Pv, vld1q_s16(rc), vld1q_s16(rs), &u, &v, Eo); vst1q_s16(Uo, u); vst1q_s16(Vo, v);
}
INL void rot_neon(const aaf_t *d, int cg, int sg, int16_t *rc, int16_t *rs) {
    const int16x8_t cm = vld1q_s16(d->cmv), sm = vld1q_s16(d->smv), vc = vdupq_n_s16((int16_t)cg), vs = vdupq_n_s16((int16_t)sg);
    vst1q_s16(rc, vqsubq_s16(vqdmulhq_s16(cm, vc), vqdmulhq_s16(sm, vs))); vst1q_s16(rs, vqaddq_s16(vqdmulhq_s16(sm, vc), vqdmulhq_s16(cm, vs)));
}
INL void rstep_neon(aaf_t *d) {
    const int16x8_t c = vld1q_s16(d->ln_rc), s = vld1q_s16(d->ln_rs), vc = vdupq_n_s16(d->c72), vs = vdupq_n_s16(d->s72);
    vst1q_s16(d->ln_rc, vqsubq_s16(vqrdmulhq_s16(c, vc), vqrdmulhq_s16(s, vs))); vst1q_s16(d->ln_rs, vqaddq_s16(vqrdmulhq_s16(s, vc), vqrdmulhq_s16(c, vs)));
}
INL void cout_neon(aaf_t *d, const int16_t *Uv, const int16_t *Vv, int w1, int16_t *ou, int16_t *ov) {
    const int16x8_t u = vld1q_s16(Uv), v = vld1q_s16(Vv), up = vextq_s16(vld1q_s16(d->uh), u, 7), vp = vextq_s16(vld1q_s16(d->vh), v, 7);
    const int16x8_t du = vqsubq_s16(u, up), dv = vqsubq_s16(v, vp), wa = vdupq_n_s16((int16_t)w1), wb = vdupq_n_s16((int16_t)(w1 + 16384));
    const int16x8_t u1 = vqaddq_s16(up, vqrdmulhq_s16(du, wa)), u2 = vqaddq_s16(up, vqrdmulhq_s16(du, wb)), v1 = vqaddq_s16(vp, vqrdmulhq_s16(dv, wa)), v2 = vqaddq_s16(vp, vqrdmulhq_s16(dv, wb));
    vst1q_s16(ou, vzip1q_s16(u1, u2)); vst1q_s16(ou + 8, vzip2q_s16(u1, u2)); vst1q_s16(ov, vzip1q_s16(v1, v2)); vst1q_s16(ov + 8, vzip2q_s16(v1, v2));
    vst1q_s16(d->uh, u); vst1q_s16(d->vh, v);
}
// n groups in a row (rstep_neon, cells_neon, cout_neon each), what goes from one to the next kept in registers
static inline __attribute__((always_inline)) void chroma_run(aaf_t *d, const int16_t (*F)[9][8], int n, int16_t *ou, int16_t *ov, int32_t *oe) {
    const cellk_t K = CELLK(d); const int16x8_t vc = vdupq_n_s16(d->c72), vs = vdupq_n_s16(d->s72), wa = vdupq_n_s16((int16_t)d->ln_cw1), wb = vdupq_n_s16((int16_t)(d->ln_cw1 + 16384));
    int16x8_t c = vld1q_s16(d->ln_rc), s = vld1q_s16(d->ln_rs), u0 = vld1q_s16(d->uh), v0 = vld1q_s16(d->vh);
    for (int i = 0; i < n; i++, ou += 16, ov += 16) {
        const int16x8_t c1 = vqsubq_s16(vqrdmulhq_s16(c, vc), vqrdmulhq_s16(s, vs)); s = vqaddq_s16(vqrdmulhq_s16(s, vc), vqrdmulhq_s16(c, vs)); c = c1;
        int16x8_t u, v; cells_v(&K, F[i], F[i - 1], c, s, &u, &v, oe ? oe + 8 * i : NULL);
        const int16x8_t up = vextq_s16(u0, u, 7), vp = vextq_s16(v0, v, 7), du = vqsubq_s16(u, up), dv = vqsubq_s16(v, vp); u0 = u; v0 = v;
        const int16x8x2_t a = {{vqaddq_s16(up, vqrdmulhq_s16(du, wa)), vqaddq_s16(up, vqrdmulhq_s16(du, wb))}}, b = {{vqaddq_s16(vp, vqrdmulhq_s16(dv, wa)), vqaddq_s16(vp, vqrdmulhq_s16(dv, wb))}};
        vst2q_s16(ou, a); vst2q_s16(ov, b);
    }
    vst1q_s16(d->ln_rc, c); vst1q_s16(d->ln_rs, s); vst1q_s16(d->uh, u0); vst1q_s16(d->vh, v0);
}
#endif
// The group's cells and the line's colour samples between them. tg: the group's first slot, Sg / sphg: the slip
// there (time and subcarrier phase); a jump inside turns the reference of the lanes from mj on by dph more.
// the group's cells, turned, and the two samples each gives
KRN void chroma_k(aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int w1, int16_t *ou, int16_t *ov, int32_t *oe) {
    int16_t Uv[8] AL16, Vv[8] AL16;
#ifdef AAF_NEON
    if (!d->ref) { cells_neon(d, C, Pv, d->ln_rc, d->ln_rs, Uv, Vv, oe); cout_neon(d, Uv, Vv, w1, ou, ov); return; }
#endif
    cells_c(d, C, Pv, d->ln_rc, d->ln_rs, Uv, Vv, oe); cout_c(d, Uv, Vv, w1, ou, ov);
}
INL void chroma_group(aaf_t *d, const int16_t (*C)[8], const int16_t (*Pv)[8], int64_t tg, double Sg, uint32_t sphg, int lv, int mj, uint32_t dph, int keep) {
    int i1, w1;
    if (d->ln_cok && !lv) { i1 = d->ln_ci1 + 16; w1 = d->ln_cw1; }             // (72 slots on: 16 samples)
    else {
        double q = ((double)tg + Sg - 9.0 - d->ln_ta) * (1.0 / 4.5) - 0.5; q = q < -3000.0 ? -3000.0 : q > 3000.0 ? 3000.0 : q;
        i1 = (int)ceil(q); w1 = (int)lrint((i1 - q) * 16384.0); w1 = w1 < 0 ? 0 : w1 > 16383 ? 16383 : w1;
    }
    d->ln_ci1 = i1; d->ln_cw1 = w1; d->ln_cok = keep;
    if (i1 < -32 || i1 > NC) { d->ln_crok = 0; return; }
    int16_t *rc = d->ln_rc, *rs = d->ln_rs; int16_t tu[16] AL16, tv[16] AL16;
    if (d->ln_crok && !lv) {
#ifdef AAF_NEON
        if (!d->ref) rstep_neon(d); else
#endif
        rstep_c(d);
    } else {
        const uint32_t th = d->ln_cph + d->f32 * (uint32_t)tg + sphg;
        if (mj > 0 && mj < 8) {
            for (int m = 0; m < 8; m++) { const uint32_t t = th + (uint32_t)m * (d->f32 * 9u) + (m >= mj ? dph : 0u); rc[m] = (int16_t)((icos(t) * d->ln_cgain) >> 15); rs[m] = (int16_t)((icos(t - 0x40000000u) * d->ln_cgain) >> 15); }
        } else {
            const int cg = (icos(th) * d->ln_cgain) >> 15, sg = (icos(th - 0x40000000u) * d->ln_cgain) >> 15;
#ifdef AAF_NEON
            if (!d->ref) rot_neon(d, cg, sg, rc, rs); else
#endif
            rot_c(d, cg, sg, rc, rs);
        }
    }
    d->ln_crok = keep;
    int16_t *ou = d->cu[d->ln_cur] + CM, *ov = d->cv[d->ln_cur] + CM; int32_t *oe = d->ln_gw ? d->ce[d->ln_cur] + CEO : NULL, te[8] AL16;
    const int direct = !lv && i1 >= -CM && i1 + 16 <= NC + CM, first = i1 + 2 * lv;
    chroma_k(d, C, Pv, w1, direct ? ou + i1 : tu, direct ? ov + i1 : tv, !oe ? NULL : direct ? oe + (i1 >> 1) : te);
    if (!direct) for (int i = 2 * lv; i < 16; i++) { const int x = i1 + i; if (x >= -CM && x < NC + CM) { ou[x] = tu[i]; ov[x] = tv[i]; if (oe) oe[x >> 1] = te[i >> 1]; } }
    if (d->ln_cnext > -CM && first > d->ln_cnext && first - d->ln_cnext < 8)         // (the grid moved on at a unit's change)
        for (int x = d->ln_cnext; x < first && x < NC + CM; x++) { ou[x] = ou[d->ln_cnext - 1]; ov[x] = ov[d->ln_cnext - 1]; if (oe) oe[x >> 1] = oe[(d->ln_cnext - 1) >> 1]; }
    d->ln_cnext = i1 + 16;
}
// (the pair stream: a burst's error against the colour loop - e, turns; PAL the two lines' - for the class of the unit it
// lies in, the unit's move taken off: x = e - k dn, dn a native sample's turn of the subcarrier (0.198 PAL, 0.160 NTSC).
// Smoothed per class (1/32 a burst); past 0.55 dn the class asks for a native sample's move, under 0.45 for none.
// Only bursts wholly inside one unit, PAL's two lines in the same unit. aaf_pairs.inc pf_colour_anchor)
static int ca_unit(const aaf_t *d, int64_t b0, int *whole) {   // (the unit a burst at b0 lies in, ca_s0's index, -1 none; whole: its 36 slots in it)
    int u = -1, nx = -1;
    for (int i = 0; i < 8 && i < d->ca_n; i++) { const int j = (d->ca_n - 1 - i) & 7; if (d->ca_s0[j] <= b0) { u = j; break; } nx = j; }
    *whole = u >= 0 && !(nx >= 0 && d->ca_s0[nx] < b0 + 36);
    return u;
}
static void ca_burst(aaf_t *d, int u, float e) {
    const int64_t s0 = d->ca_s0[u], lb = d->ca_lb; d->ca_lb = s0;
    const int c = d->ca_cl[u]; if (c < 0 || (d->pal && lb != s0)) return;
    const float dn = (float)((125.0 / 168.0) * (double)d->f32 * (1.0 / 4294967296.0));
    float x = e - (float)d->ca_k[u] * dn; x -= floorf(x + 0.5f);
    d->ca_x[c] += (x - d->ca_x[c]) * (1.0f / 32.0f); if (d->ca_c[c] < 65535) d->ca_c[c]++;
    if (d->ca_c[c] >= 48) { const float r = d->ca_x[c] / dn; d->ca_kd[c] = (int8_t)(r > 0.55f ? -1 : r < -0.55f ? 1 : r < 0.45f && r > -0.45f ? 0 : d->ca_kd[c]); }
}
// The line's burst against the subcarrier counted in time (a second-order loop follows the phase and its turn per
// line; PAL: the burst's side gives the V switch), and from it the reference for the line's cells.
HOT static void chroma_begin(aaf_t *d, int64_t n0, int row) {
    d->ln_cuse = 0; d->ln_cur = (int)(d->s_lines & 1); d->ln_cnext = -1000; d->ln_cok = d->ln_crok = 0; d->ln_gw = 0; d->ce_ok[d->ln_cur] = 0;
    if (!d->colour || n0 + d->boff < d->fb_n0) return;
    if (!(row & 1) && row >= 0 && row < AAF_MAX_FIELD_LINES) {          // (the row's colour of the fields before and its place in the field: wanted at the line's end)
        const char *q = (const char *)d->fcs[row >> 1], *w = (const char *)d->fieldc[row];
        if (d->csmooth) for (int i = 0; i < (int)sizeof d->fcs[0]; i += 64) __builtin_prefetch(q + i, 1);
        for (int i = 0; i < AAF_COLS; i += 64) __builtin_prefetch(w + i, 1);
    }
    int32_t br, bi; cdot(slot(d, n0 + d->boff), d->bcr, d->bci, 32, &br, &bi);
    const float fr = (float)br * (1.0f / 32768.0f), fi = (float)bi * (1.0f / 32768.0f);
    uint32_t sp; slip_at(d, n0, &sp);
    const float ph0 = (float)(uint32_t)(d->f32 * (uint32_t)n0 + sp) * (1.0f / 4294967296.0f);
    const float ph = atan2f(fi, fr) * (float)(0.5 / M_PI) - ph0, am = sqrtf(fr * fr + fi * fi);
    const int picline = row >= (d->pal ? 8 : 10) && row < (d->pal ? 311 : 261);     // (lines that have a burst)
    d->sw_par = d->sw_par > 0 ? -1 : 1;                              // (PAL: V turns over line by line)
    // (a burst in the slots a gap between units was filled with - the line 2 / 4 before, between slots: its amplitude
    // 0.75, its phase off - is no burst: 79 - 89 % of the bursts there were 10 times the noise of the rest, and the loop
    // took them; p13 kind B, burst noise 0.084 against mode 59's 0.034, 2026-12-16)
    int gfb = 0; { const int64_t b0 = n0 + d->boff, b1 = b0 + 36; for (int i = 0; i < 4; i++) gfb |= b0 < d->gf_hi[i] && b1 > d->gf_lo[i]; if (d->hol_hi > 0 && hole_in(d, (double)b0, (double)b1)) gfb = 1; }
    if (gfb) d->st.pf_gap_bursts++;
    int cu = -1, cw = 0; if (d->ca_n) cu = ca_unit(d, n0 + d->boff, &cw);   // (the pair stream: the unit the line lies in)
    if (d->cgate && picline && am > 0.05f * d->g && !gfb) {
        // (the band's energy over the burst against its tone's: what is over is noise, as a share of the tone's)
        const int16_t *f = slot(d, n0 + d->boff); int32_t eb = 0;
        for (int t = 0; t < 28; t++) { const int h = cg_d2(f[t], f[t + 2], f[t + 4]); eb += h * h; }
        const float tone = d->cg_kt * am * am * (1.0f / 16.0f), nb = ((float)eb * (18.0f / 28.0f) - tone) / (tone > 1.0f ? tone : 1.0f);
        d->cg_nb += 0.03f * (nb - d->cg_nb);
#ifdef AAF_DEBUG
        { static int dbg = -1; static unsigned k; if (dbg < 0) dbg = getenv("AAF_CGDBG") ? atoi(getenv("AAF_CGDBG")) : 0; if (dbg && !(k++ % 4001)) fprintf(stderr, "cg burst: am %.0f g %.0f | band energy / tone %.3f | noise share now %.3f smoothed %.3f\n", (double)am, (double)d->g, (double)((float)eb * (18.0f / 28.0f) / (tone > 1.0f ? tone : 1.0f)), (double)nb, (double)d->cg_nb); }
#endif
    }
    if (picline && am > 0.05f * d->g && !gfb) {
        if (!d->bl_on) { d->bl_ph = ph; d->bl_dph = 0; d->bl_amp = am; d->bl_on = 1; d->bl_n = 0; d->bz_ok = 0; d->sw_q = 0; d->sw_dis = 0; }
        float pred = d->bl_ph + d->bl_dph, e = ph - pred, ce; int upd = 1; e -= floorf(e + 0.5f);
        if (d->pal) {
            // PAL's burst swings an eighth of a turn to either side of -U, line by line. Two lines' sum has no swing
            // in it: the loop's error with no decision in it (a decision line by line locks half a turn away just as
            // well: no colour). The side of this line against the sum: the V switch, kept by a flywheel.
            const float zr = cosf(e * (float)(2 * M_PI)), zi = sinf(e * (float)(2 * M_PI));
            const float sr = zr + d->bz_r, si = zi + d->bz_i, nrm = sqrtf(sr * sr + si * si);
            if (d->bz_ok && nrm > 0.5f) {
                const float cx = (zr * sr + zi * si) / nrm, sx = (zi * sr - zr * si) / nrm;
                const int side = sx >= 0 ? 1 : -1, par = -side * d->sw_par;    // (behind the mean: a line with V as sent)
                d->sw_q += 0.1f * ((float)par - d->sw_q);
                if ((d->sw_q >= 0) != (par > 0)) { if (++d->sw_dis >= 3) { d->sw_q = 0.3f * (float)par; d->sw_dis = 0; } } else d->sw_dis = 0;
                e = sr > 0 && fabsf(si) < 0.25f * sr ? si / sr * (float)(0.5 / M_PI) * (1.0f - 0.3333f * (si / sr) * (si / sr)) : atan2f(si, sr) * (float)(0.5 / M_PI);
                ce = (cx + fabsf(sx)) * 0.70710678f;
            } else { upd = 0; ce = 1; e = 0; }
            d->bz_r = zr; d->bz_i = zi; d->bz_ok = 1;
            d->pal_sw = (d->sw_q >= 0 ? 1 : -1) * d->sw_par;
        } else ce = cosf(e * (float)(2 * M_PI));
        if (upd && cu >= 0 && cw && d->bl_n >= 60 && am > 0.4f * d->bl_amp) {
            ca_burst(d, cu, e);
            const int t = d->ca_t[cu];                                // (the burst's amplitude for its unit's type)
            if (t >= 0) { const float a = am * ce; d->ca_am[t] = d->ca_amn[t] ? d->ca_am[t] + (a - d->ca_am[t]) * (1.0f / 16.0f) : a; if (d->ca_amn[t] < 65535) d->ca_amn[t]++; }
        }
        const float g1 = d->bl_n < 60 ? 0.3f : 0.08f, g2 = d->bl_n < 60 ? 0.03f : 0.003f;
        if (upd && am > 0.4f * d->bl_amp) {
            const float c = g1 * e + g2 * e; pred += g1 * e; d->bl_dph += g2 * e; if (d->bl_n < 100000) d->bl_n++;
            // (The subcarrier is a crystal's: within 0.5 kHz of its place with the radio's clock error. Without this
            // bound noise walks the loop's rate anywhere - 5.4 kHz after 2 s of pit mode - and since a lock now
            // lasts through a weak signal, the colour stayed away for the 40 s that followed, 2026-12-10.)
            if (d->bl_dph > 0.128f) d->bl_dph = 0.128f; else if (d->bl_dph < -0.128f) d->bl_dph = -0.128f;
            if (d->pal) {                                             // (the line kept, against the loop as it stands now)
                const float a = c * (float)(2 * M_PI);
                if (fabsf(a) < 0.1f) { const float r = d->bz_r + a * d->bz_i, i = d->bz_i - a * d->bz_r; d->bz_r = r; d->bz_i = i; }
                else { const float ca = cosf(a), sa = sinf(a), r = d->bz_r * ca + d->bz_i * sa, i = d->bz_i * ca - d->bz_r * sa; d->bz_r = r; d->bz_i = i; }
            }
        }
        d->bl_ph = pred - floorf(pred);
        if (upd) {   // the burst against what the loop expected: its noise (a part of the vector, squared; a statistic)
            const float ci = am * ce - d->bl_amp, cq2 = am * am * (1 - ce * ce);
            if (d->bl_n > 20) d->bl_n2 += 0.03f * (0.5f * (ci * ci + cq2) - d->bl_n2); else d->bl_n2 = 0;
            d->bl_amp += 0.06f * ci;
        }
    } else if (d->bl_on) { const float pred = d->bl_ph + d->bl_dph; d->bl_ph = pred - floorf(pred); d->bz_ok = 0; if (d->pal) d->pal_sw = (d->sw_q >= 0 ? 1 : -1) * d->sw_par; }
    const int use = d->bl_on && d->bl_n > 20 && d->bl_amp > 0.1f * d->g;
    if (!use && d->bl_n > 21) d->bl_n = 21;                          // (no colour: the loop stays quick, for the burst's return)
    d->st.colour_locked = use;
    if (!(use && picline)) return;
    double t = (double)d->bl_ph - (double)d->hue_t; t -= floor(t);
    d->ln_cph = (uint32_t)(int64_t)(t * 4294967296.0) + 0x80000000u;                // (the burst lies at -U)
    // (the pair stream: the colour's gain by the bursts of the line's unit's type, not all the units' - one chain's steps
    // keep 0.56 of the subcarrier both chains' keep, pf_comb's weight w takes about 0.43 w of it (bench B1: bursts 450 /
    // 732, A1: 630 combined / 975 not); one gain for all gave a unit's three lines in another saturation. As the standard
    // stream's colour, each line against its own kind of burst. Luma as it was. fusion-colour, 2026-12-17)
    float amp = d->bl_amp;
    if (cu >= 0) { const int t = d->ca_t[cu]; if (t >= 0 && d->ca_amn[t] >= 24 && d->ca_am[t] > 0.25f * d->bl_amp) amp = d->ca_am[t]; }
    const double gq = -(double)d->cg_u * 64.0 / (double)amp; int sh = 0;
    while (sh < 10 && gq / (double)(1 << sh) >= 0.98) sh++;
    d->ln_csh = (int16_t)sh; d->ln_cgain = (int16_t)lrint(gq / (double)(1 << sh) * 32768.0); d->ln_kv = (int16_t)(23232 * (d->pal ? d->pal_sw : 1));
    d->ln_cuse = 1; d->lf_wq = 32767;
    if (d->cgate) {
        const float sh = d->cg_nb < 0 ? 0 : d->cg_nb, w = sh <= d->cg_n0 ? 1.0f : sh >= d->cg_n1 ? 0.0f : (d->cg_n1 - sh) / (d->cg_n1 - d->cg_n0);
        // (the level colour fix fades out sooner and steeper than the gate: from a noise share of lf_n0 to lf_n1, by
        // default 0.08 .. 0.30 against the gate's 0.1 .. 0.5. At pit-mode level, 17 dB C/N, the share reads 0.23 - 0.47 and
        // the gate's fade left about half the fix on: colour noise up 1.3 - 1.4 times (model 2; model 1 1.6 - 1.8); now
        // within 7 % of the fix off. At 25 mW it reads 0.01 - 0.06 and the fix keeps all but 1 - 2 % of its gain:
        // explore/integ1220/REPORT.md. AAF_LFF=n0,n1)
        { const float wl = sh <= d->lf_n0 ? 1.0f : sh >= d->lf_n1 ? 0.0f : (d->lf_n1 - sh) / (d->lf_n1 - d->lf_n0); d->lf_wq = (int)(32767.0f * (wl < w ? wl : w)); }
        // (the cells' U, V x 64 are the tone times |cg_u| 64 / the burst's amplitude)
        const float ku = fabsf(d->cg_u) > 1e-3f ? amp / (64.0f * fabsf(d->cg_u)) : 0.0f, kl = d->cg_kt * ku * ku;
        const float glo = d->cg_l[!BI(cg_wkf)], ghi = d->cg_h[!BI(cg_wkf)];   // (the weak signal's thresholds or the strong one's: aaf_set_colour_gates)
        d->cg_rlo = kl > 0 && ghi > glo ? glo / kl : 0; d->cg_kg = ghi > glo ? kl / (ghi - glo) : 0;
        d->ln_gw = ghi > glo && kl > 0 ? (int)(32767.0f * w) : 0; d->ce_ok[d->ln_cur] = d->ln_gw != 0;
    }
}
// an even row's colour: the mean of this line and the one before (cross-colour cancels, PAL's phase errors too), as
// (Cb, Cr) pairs, each sample twice
// A row's colour: the mean of this line and the one before (what is left of the luma in the cells turns over from
// line to line), then two more averages that a real colour passes and noise and cross-colour do not: with the
// neighbouring cells on the line ([1 2 1]: the colour band is about 0.5 MHz wide), and with what the fields before
// showed here: seven parts old to one new where the colour hardly changes, three to one for a moderate change, half
// and half for a large one (something coloured moved). What counts as hardly and moderate follows the noise the cells
// show against the fields before (cnz: its usual size, 1/16 levels; 20 and 56 levels on a clean signal), and colour
// smaller than the noise left after the averages goes out as none (weak signal: the snow stays grey, real colours
// stay). smooth 0: the two lines' mean only.
#ifdef AAF_NEON
// (thirty-two samples a step: eight gates)
INL void cgate_neon(const int16_t *a, const int16_t *b, const int16_t *c, const int16_t *e, const int32_t *ea, const int32_t *eb, int16_t *tu, int16_t *tv, float rlo, float kg, int w) {
    const int32x4_t w32 = vdupq_n_s32(w), q32 = vdupq_n_s32(32767), one = vdupq_n_s32(1);
    const float32x4_t vrlo = vdupq_n_f32(rlo), vkg = vdupq_n_f32(kg), f0 = vdupq_n_f32(0.0f), f1 = vdupq_n_f32(1.0f), fq = vdupq_n_f32(32767.0f);
    for (int i = 0; i < NC + 29; i += 32) {
        const int16x8_t u0 = vhaddq_s16(vld1q_s16(a + i), vld1q_s16(b + i)), u1 = vhaddq_s16(vld1q_s16(a + i + 8), vld1q_s16(b + i + 8)), u2 = vhaddq_s16(vld1q_s16(a + i + 16), vld1q_s16(b + i + 16)), u3 = vhaddq_s16(vld1q_s16(a + i + 24), vld1q_s16(b + i + 24));
        const int16x8_t v0 = vhaddq_s16(vld1q_s16(c + i), vld1q_s16(e + i)), v1 = vhaddq_s16(vld1q_s16(c + i + 8), vld1q_s16(e + i + 8)), v2 = vhaddq_s16(vld1q_s16(c + i + 16), vld1q_s16(e + i + 16)), v3 = vhaddq_s16(vld1q_s16(c + i + 24), vld1q_s16(e + i + 24));
        const int16x8_t ue = vuzp1q_s16(vuzp1q_s16(u0, u1), vuzp1q_s16(u2, u3)), uo = vuzp2q_s16(vuzp1q_s16(u0, u1), vuzp1q_s16(u2, u3));     // (samples i and i + 2 of each four)
        const int16x8_t ve = vuzp1q_s16(vuzp1q_s16(v0, v1), vuzp1q_s16(v2, v3)), vo = vuzp2q_s16(vuzp1q_s16(v0, v1), vuzp1q_s16(v2, v3));
        const int16x8_t x = vshrq_n_s16(vqaddq_s16(ue, uo), 3), zs = vqaddq_s16(ve, vo);
        const int32x4_t zl = vshrq_n_s32(vmull_n_s16(vget_low_s16(zs), 181), 10), zh = vshrq_n_s32(vmull_high_n_s16(zs, 181), 10);
        const int32x4_t Al = vaddq_s32(vmull_s16(vget_low_s16(x), vget_low_s16(x)), vmulq_s32(zl, zl)), Ah = vaddq_s32(vmull_high_s16(x, x), vmulq_s32(zh, zh));
        const int ci = i >> 1;
        const int32x4x2_t pa = vld2q_s32(ea + ci - 1), pb = vld2q_s32(ea + ci + 7), ra = vld2q_s32(eb + ci - 1), rb = vld2q_s32(eb + ci + 7);   // (val[0]: the cells before the pairs, val[1]: the pairs' first; the next val[0]: their second)
        const int32x4_t m0 = vhaddq_s32(pa.val[0], ra.val[0]), m1 = vhaddq_s32(pa.val[1], ra.val[1]), m2 = vhaddq_s32(pb.val[0], rb.val[0]), m3 = vhaddq_s32(pb.val[1], rb.val[1]);
        const int32x4_t m4 = vhaddq_s32(vld1q_dup_s32(ea + ci + 15), vld1q_dup_s32(eb + ci + 15));
        const int32x4_t El = vaddq_s32(vaddq_s32(vshrq_n_s32(m0, 1), m1), vshrq_n_s32(vextq_s32(m0, m2, 1), 1)), Eh = vaddq_s32(vaddq_s32(vshrq_n_s32(m2, 1), m3), vshrq_n_s32(vextq_s32(m2, m4, 1), 1));
#define CGQ(A, E) ({ float32x4_t g = vmulq_f32(vsubq_f32(vdivq_f32(vcvtq_f32_s32(A), vcvtq_f32_s32(vmaxq_s32(E, one))), vrlo), vkg); g = vminq_f32(vmaxq_f32(g, f0), f1); \
        vsubq_s32(q32, vshrq_n_s32(vmulq_s32(vsubq_s32(q32, vcvtq_s32_f32(vmulq_f32(g, fq))), w32), 15)); })
        const int32x4_t ql = CGQ(Al, El), qh = CGQ(Ah, Eh);
#undef CGQ
        const int16x8_t q = vcombine_s16(vmovn_s32(ql), vmovn_s32(qh));
        const int16x8_t qa = vzip1q_s16(q, q), qb = vzip2q_s16(q, q), g0 = vzip1q_s16(qa, qa), g1 = vzip2q_s16(qa, qa), g2 = vzip1q_s16(qb, qb), g3 = vzip2q_s16(qb, qb);
        vst1q_s16(tu + i, vqrdmulhq_s16(u0, g0)); vst1q_s16(tu + i + 8, vqrdmulhq_s16(u1, g1)); vst1q_s16(tu + i + 16, vqrdmulhq_s16(u2, g2)); vst1q_s16(tu + i + 24, vqrdmulhq_s16(u3, g3));
        vst1q_s16(tv + i, vqrdmulhq_s16(v0, g0)); vst1q_s16(tv + i + 8, vqrdmulhq_s16(v1, g1)); vst1q_s16(tv + i + 16, vqrdmulhq_s16(v2, g2)); vst1q_s16(tv + i + 24, vqrdmulhq_s16(v3, g3));
    }
}
#endif
// The row's colour (the two lines' mean) through the gate, into tu, tv (two samples a cell; a gate for each two cells'
// four samples; the band's energy: the two lines' mean)
HOT static void cgate_row(aaf_t *d, const int16_t *a, const int16_t *b, const int16_t *c, const int16_t *e, const int32_t *ea, const int32_t *eb) {
    int16_t *tu = d->cg_tu, *tv = d->cg_tv; const int w = d->ln_gw;
#ifdef AAF_NEON
    if (!d->ref) { cgate_neon(a, b, c, e, ea, eb, tu, tv, d->cg_rlo, d->cg_kg, w); return; }
#endif
    for (int i = 0; i < NC + 29; i += 4) {
        const int ci = i >> 1; int16_t hu[4], hv[4];
        for (int k = 0; k < 4; k++) { hu[k] = (int16_t)((a[i + k] + b[i + k]) >> 1); hv[k] = (int16_t)((c[i + k] + e[i + k]) >> 1); }
        const int32_t E = (((ea[ci - 1] + (int64_t)eb[ci - 1]) >> 1) >> 1) + (int32_t)((ea[ci] + (int64_t)eb[ci]) >> 1) + (((ea[ci + 1] + (int64_t)eb[ci + 1]) >> 1) >> 1);
        const int16_t q = (int16_t)cg_q(hu[0], hu[2], hv[0], hv[2], E, d->cg_rlo, d->cg_kg, w);
        for (int k = 0; k < 4; k++) { tu[i + k] = qrdmulh(hu[k], q); tv[i + k] = qrdmulh(hv[k], q); }
    }
}
// Colour below the noise goes out as none. only that: T was taken off every colour, a strong one too, and a weak signal's
// picture was pale (PAL at 9 dB C/N: 69 % of its saturation). From three times T on a colour is left as it is.
static inline int cfirm(int s, int T) { return s > T ? s - T : s < -T ? s + T : 0; }
#ifdef AAF_NEON
INL int16x8_t cfirm_v(int16x8_t s, int16x8_t T) { return vsubq_s16(s, vmaxq_s16(vminq_s16(s, T), vnegq_s16(T)));
}
#endif
HOT static void chroma_pack(aaf_t *d, int row, int have_prev, const uint8_t *kp, int ka, int kb) {   // (kp: cells whose running mean stays as it was, all in ka .. kb - gap_row; NULL none)
    const int16_t *a = d->cu[d->ln_cur] + CM, *b = d->cu[d->ln_cur ^ 1] + CM, *c = d->cv[d->ln_cur] + CM, *e = d->cv[d->ln_cur ^ 1] + CM;
    if (!have_prev) { b = a; e = c; }
    if (d->ln_gw) {                                                   // (the colour gate: the row's two lines as one)
        cgate_row(d, a, b, c, e, d->ce[d->ln_cur] + CEO, d->ce[have_prev && d->ce_ok[d->ln_cur ^ 1] ? d->ln_cur ^ 1 : d->ln_cur] + CEO);     // (the line before had no gate: its energies are not this field's)
        a = b = d->cg_tu; c = e = d->cg_tv;
    }
    uint8_t *pc = d->fieldc[row]; const int ou = 128 + (int)lrintf(d->off_u), ov = 128 + (int)lrintf(d->off_v); int i = 0;
    int16_t *su = d->fcs[row >> 1][0], *sv = d->fcs[row >> 1][1]; const int sm = d->csmooth, fresh = !d->fcs_ok[row >> 1] || !sm;
    d->fcs_ok[row >> 1] = 1;
    int16_t ksu[NC], ksv[NC]; if (kp && !fresh) { memcpy(ksu + ka, su + ka, sizeof(int16_t) * (size_t)(kb - ka + 1)); memcpy(ksv + ka, sv + ka, sizeof(int16_t) * (size_t)(kb - ka + 1)); }
    // (the cells' change against the fields before is noise only while the picture stands still: with the camera moving
    // it is several times that, and taken for noise it would hold the old colours and take the new ones for none. The
    // burst's own noise bounds it: 62 (PAL 76) levels a unit of it on still pictures at the usual saturation, 1.4 times that allowed)
    const float bn = d->bl_amp > 0 ? sqrtf(d->bl_n2) / d->bl_amp : 0;
    const int cnzb = 32 + (int)(16.0f * (d->pal ? 106.0f / 62.7f : 87.0f / 58.5f) * fabsf(d->cg_u) * bn);
    if (d->cnz > cnzb) d->cnz = cnzb;
    const int cnz = d->cnz, th1 = cnz >> 3 > 20 ? cnz >> 3 : 20, th2 = cnz >> 2 > 56 ? cnz >> 2 : 56, cap = (cnz >> 2) + 8, T64 = sm ? (cnz * 21) >> 4 : 0; int32_t nsum = 0;
#ifdef AAF_NEON
    if (!d->ref && !sm) for (; i + 8 <= NC; i += 8) {          // (the two lines' mean, nothing kept)
        const int16x8_t u = vaddq_s16(vrshrq_n_s16(vhaddq_s16(vld1q_s16(a + i), vld1q_s16(b + i)), 6), vdupq_n_s16((int16_t)ou));
        const int16x8_t v = vaddq_s16(vrshrq_n_s16(vhaddq_s16(vld1q_s16(c + i), vld1q_s16(e + i)), 6), vdupq_n_s16((int16_t)ov));
        const uint8x8_t ub = vqmovun_s16(u), vb = vqmovun_s16(v);
        const uint16x8_t pp = vreinterpretq_u16_u8(vcombine_u8(vzip1_u8(ub, vb), vzip2_u8(ub, vb)));
        vst1q_u8(pc + 4 * i, vreinterpretq_u8_u16(vzip1q_u16(pp, pp))); vst1q_u8(pc + 4 * i + 16, vreinterpretq_u8_u16(vzip2q_u16(pp, pp)));
    }
    else if (!d->ref && !fresh) {
        const int16x8_t c20 = vdupq_n_s16((int16_t)th1), c56 = vdupq_n_s16((int16_t)th2), m1 = vdupq_n_s16(-1), capv = vdupq_n_s16((int16_t)cap);
        const int16x8_t tv = vdupq_n_s16((int16_t)T64), ouv = vdupq_n_s16((int16_t)(ou * 64)), ovv = vdupq_n_s16((int16_t)(ov * 64));
        int32x4_t acc = vdupq_n_s32(0);
        int16x8_t u1 = vhaddq_s16(vld1q_s16(a), vld1q_s16(b)), v1 = vhaddq_s16(vld1q_s16(c), vld1q_s16(e));    // (cells i .. i + 7; the ones before; the ones after)
        int16x8_t u0 = vdupq_laneq_s16(u1, 0), v0 = vdupq_laneq_s16(v1, 0);
        for (; i + 8 <= NC; i += 8) {
            const int16x8_t u2 = vhaddq_s16(vld1q_s16(a + i + 8), vld1q_s16(b + i + 8)), v2 = vhaddq_s16(vld1q_s16(c + i + 8), vld1q_s16(e + i + 8));
            const int16x8_t hu = vrhaddq_s16(vhaddq_s16(vextq_s16(u0, u1, 7), vextq_s16(u1, u2, 1)), u1), hv = vrhaddq_s16(vhaddq_s16(vextq_s16(v0, v1, 7), vextq_s16(v1, v2, 1)), v1);
            u0 = u1; u1 = u2; v0 = v1; v1 = v2;
            int16x8_t s0 = vld1q_s16(su + i), s1 = vld1q_s16(sv + i);
            const int16x8_t du = vqsubq_s16(hu, s0), dv = vqsubq_s16(hv, s1), ch = vshrq_n_s16(vqaddq_s16(vqabsq_s16(du), vqabsq_s16(dv)), 6);
            const int16x8_t nsh = vaddq_s16(m1, vaddq_s16(vreinterpretq_s16_u16(vcltq_s16(ch, c56)), vreinterpretq_s16_u16(vcltq_s16(ch, c20))));
            s0 = vqaddq_s16(s0, vrshlq_s16(du, nsh)); s1 = vqaddq_s16(s1, vrshlq_s16(dv, nsh));
            vst1q_s16(su + i, s0); vst1q_s16(sv + i, s1);
            acc = vpadalq_s16(acc, vminq_s16(ch, capv));
            s0 = cfirm_v(s0, tv); s1 = cfirm_v(s1, tv);   // (colour below the noise: none)
            const uint8x8_t ub = vqrshrun_n_s16(vqaddq_s16(s0, ouv), 6), vb = vqrshrun_n_s16(vqaddq_s16(s1, ovv), 6);
            const uint16x8_t pp = vreinterpretq_u16_u8(vzip1q_u8(vcombine_u8(ub, ub), vcombine_u8(vb, vb)));
            vst1q_u8(pc + 4 * i, vreinterpretq_u8_u16(vzip1q_u16(pp, pp))); vst1q_u8(pc + 4 * i + 16, vreinterpretq_u8_u16(vzip2q_u16(pp, pp)));
        }
        nsum = vaddvq_s32(acc);
    }
#endif
    for (; i < NC; i++) {
        const int il = i ? i - 1 : 0, ir = i + 1 < NC ? i + 1 : NC - 1;   // (the row's ends: the end cell again)
        const int ul = (a[il] + b[il]) >> 1, uc = (a[i] + b[i]) >> 1, ur = (a[ir] + b[ir]) >> 1, vl = (c[il] + e[il]) >> 1, vc = (c[i] + e[i]) >> 1, vr = (c[ir] + e[ir]) >> 1;
        const int hu = sm ? (((ul + ur) >> 1) + uc + 1) >> 1 : uc, hv = sm ? (((vl + vr) >> 1) + vc + 1) >> 1 : vc;
        const int du = sat16(hu - su[i]), dv = sat16(hv - sv[i]), ch = sat16((du == -32768 ? 32767 : abs(du)) + (dv == -32768 ? 32767 : abs(dv))) >> 6;
        const int sh = ch < th1 ? 3 : ch < th2 ? 2 : 1;
        if (fresh) { su[i] = (int16_t)hu; sv[i] = (int16_t)hv; }
        else { su[i] = sat16(su[i] + ((du + (1 << (sh - 1))) >> sh)); sv[i] = sat16(sv[i] + ((dv + (1 << (sh - 1))) >> sh)); }
        nsum += ch < cap ? ch : cap;
        const int cu_ = cfirm(su[i], T64), cv_ = cfirm(sv[i], T64);
        int u = ((cu_ + 32) >> 6) + ou, v = ((cv_ + 32) >> 6) + ov;
        u = u < 0 ? 0 : u > 255 ? 255 : u; v = v < 0 ? 0 : v > 255 ? 255 : v;
        pc[4 * i] = pc[4 * i + 2] = (uint8_t)u; pc[4 * i + 1] = pc[4 * i + 3] = (uint8_t)v;
    }
    if (kp && !fresh) for (i = ka; i <= kb; i++) if (kp[i]) {       // (a gap's fill taken from the field before: its colour the fields before's, the running mean not moved)
        su[i] = ksu[i]; sv[i] = ksv[i];
        const int cu_ = cfirm(su[i], T64), cv_ = cfirm(sv[i], T64);
        int u = ((cu_ + 32) >> 6) + ou, v = ((cv_ + 32) >> 6) + ov;
        u = u < 0 ? 0 : u > 255 ? 255 : u; v = v < 0 ? 0 : v > 255 ? 255 : v;
        pc[4 * i] = pc[4 * i + 2] = (uint8_t)u; pc[4 * i + 1] = pc[4 * i + 3] = (uint8_t)v;
    }
    if (!fresh) d->cnz += (16 * nsum / NC - d->cnz) / 32;       // (the cells' usual change, levels x 16)
    if (d->lf_on) lf_row(d, row, pc, ou, ov);
}

// ---------------------------------------------------------------- tracker
static void held_fill(aaf_t *d, int below);
static int hole_span(aaf_t *d, int row);
// A told LO move (aaf_lo_shift: the receiver's carrier placement moves the LO by a direct write in the vertical blanking):
// the levels, the re-levelling's candidates and the sync window move by the step where the samples show it - the first
// of two lines in a row whose own sync tip (its slots' mean, read where the line lock puts the pulse, found or not) lies
// nearer the levels as they were when told plus the step than as they were. The write lands anywhere from the field's
// line ~10 to ~45 (bench 2026-12-20: the move's rows), and the decoder may be ahead of or behind the radio when told,
// so no field line is assumed. Not seen within 700 lines: the tell is dropped (the levels follow by themselves).
// Without a line lock: at once (an acquisition reads its own levels). A move in the wait: the waiting one first.
// Untold, the levels stood where they were and the move's field lost its sync pulses from the move on (bench: every
// move of 0.5 MHz or more, 180 - 240 rows, the lock with them).
static void lo_shift_apply(aaf_t *d) {
    const float m = d->sh_s0 + d->sh_m - d->S;                          // (to where the step puts the levels as told)
    d->S += m; d->B += m; d->Bv += m; d->levSc += m; d->levBc += m;
    double wtop = ((double)d->S * KF + 1.4) / 22.4; wtop = wtop < 0.03 ? 0.03 : wtop > 0.2 ? 0.2 : wtop;
    d->T1w = (int)(wtop * 65536.0) & ~3;
    d->sh_on = 0; d->st.lo_shifts++;
}
static void lo_shift_line(aaf_t *d, float St) {
    if (!d->locked) { lo_shift_apply(d); return; }
    if (++d->sh_wait > 700) { d->sh_on = 0; d->st.lo_dropped++; return; }
    const int nearer = fabsf(St - (d->sh_s0 + d->sh_m)) < fabsf(St - d->sh_s0);
    d->sh_n = nearer ? d->sh_n + 1 : 0;
    if (d->sh_n >= 2) lo_shift_apply(d);
}
// (the tells read line by line: a frame of the stream can hold many lines, and a tell read only between frames came
// after the move's lines had gone by)
void aaf_set_lo_tell(aaf_t *d, const volatile int *gen, const volatile double *sum) { d->tl_gen = gen; d->tl_sum = sum; d->tl_seen = 0; d->tl_done = 0; }
void aaf_lo_shift(aaf_t *d, double mhz, int field_line) {
    (void)field_line;
    if (d->sh_on) { d->sh_m += (float)MHZ(mhz); d->sh_wait = 0; d->sh_on = fabsf(d->sh_m) > MHZ(0.01); return; }   // (one still waiting: the two as one - a move told back, none)
    d->sh_m = (float)MHZ(mhz); d->sh_s0 = d->S; d->sh_wait = 0; d->sh_n = 0;
    d->sh_on = d->sh_m != 0;
}
// (how much of the field about to be handed out is the one before's, its lines in holes of the stream)
static void field_holes(aaf_t *d) {
    d->hol_pct = d->all_rows ? 100 * d->hol_rows / d->all_rows : 0; d->hol_rows = d->all_rows = 0;
    if (d->hol_pct < AAF_STALE_PCT) __atomic_add_fetch(&d->fresh_fields, 1, __ATOMIC_RELAXED);
}
int aaf_field_holes(const aaf_t *d) { return d->hol_pct; }
uint64_t aaf_fresh_fields(const aaf_t *d) { return __atomic_load_n(&d->fresh_fields, __ATOMIC_RELAXED); }
static void finish_field(aaf_t *d) {
    if (d->hr_n) held_fill(d, -1);                               // (kept rows down to the field's end)
    d->em_row = -1;
    int lines = d->field_line;
    if (lines > 200) {
        d->fields++; d->st.fields = d->fields; field_holes(d);
        if (lines > AAF_MAX_FIELD_LINES) lines = AAF_MAX_FIELD_LINES;
        PM(11);
        d->st.miss_run = d->fr_run; d->st.miss_run_line = d->fr_run ? d->fr_at : -1;     // (for the field callback: the reception log)
        if (d->fs_n >= 50) { d->st.fs_tip_hi = d->fs_hi * KF; d->st.fs_tip_mean = d->fs_sum / d->fs_n * KF; d->st.fs_no++; }   // (50 of the picture's rows or more with their levels: else no figure for this field)
        if (d->cb) d->cb(d->user, &d->field[0][0], &d->fieldc[0][0], lines, d->pal, d->avg_line_us, d->toggle, d->fields);
        PM(8);
        d->fr_run = 0; d->emit_at = d->ls; d->emit_ok = 1;
    }
    d->fs_n = 0; d->fs_sum = 0;
    d->field_line = 0;
}
// A vertical move (a field start read somewhere other than where the lock had it) ends the field in hand only when it
// is past its 201st line; before that the field went on from the new start, and the field handed out was late by the
// lines it had drawn - up to 201 + a whole field (33 ms PAL), more where the raster without a lock had been drawing
// that field (a lock's first field start: field_line 0, the raster's rows lost) - and the screen showed the field
// before again for one refresh or more. A tester's beta8 flights (reception logs, 2026-12-14): fields of up to 82 and
// 105 ms, 2 - 3 a second while the signal was weak, the display's repeats 5.6 - 6.0 a second there against 0.2 - 0.95
// with a strong signal. So (AAF_FLUID, 1): where going on would make this field longer than 1.25 fields since the last
// one handed out, the field as it stands is handed out now (its rows not drawn since are the field before's) and the
// new one starts at the move - a field a little early instead of one late, the raster's pace kept. Not within a
// quarter field of the last one (no field that short). At ls: the line at hand's start.
static int field_late(const aaf_t *d, double ls, int base, int fl) {
    if (!(d->fluid & 1) || !d->emit_ok) return 0;
    const double el = (ls - d->emit_at) / d->L;
    return el >= 0.25 * base && el + (double)(base - fl) > 1.25 * base;
}
static void field_early(aaf_t *d) {
    const int nosig = !d->vlock;                                 // (the raster without a lock was drawing this field)
    const int pal = nosig ? d->ns_pal : d->pal, base = pal ? 312 : 262, tog = nosig ? d->ns_tog : d->toggle;
    if (d->hr_n) held_fill(d, -1);
    d->em_row = -1;
    d->fields++; d->st.fields = d->fields; d->st.early_fields++; field_holes(d);
    if (nosig) d->st.nosig_fields++;
    d->st.miss_run = d->fr_run; d->st.miss_run_line = d->fr_run ? d->fr_at : -1;
    if (d->cb) d->cb(d->user, &d->field[0][0], &d->fieldc[0][0], nosig ? base : base + tog, pal, nosig ? d->ns_L / US : d->avg_line_us, tog, d->fields);
    d->fr_run = 0; d->emit_at = d->ls; d->emit_ok = 1;
    if (nosig) { d->ns_row = 0; d->ns_tog ^= 1; }
    d->field_line = 0;
}
// A weak signal's row. Under the FM threshold the picture is covered in black and white dots, a slot or two wide each;
// a mean spreads them, a median drops them. Stage 1 (under about 11 dB of true C/N): the median of 5 along the row.
// Stage 2 (under about 7): that, then the median of the row and the two rows above it as filtered so, then (1 2 1) / 4
// along the row. Only rows that are there already: no row waits. With white noise added to a still scene (rec/nz,
// 2026-12-10) the picture's correlation with the clean one went 0.79 -> 0.86 at 8 dB (stage 1), 0.55 -> 0.83 at 6,
// 0.41 -> 0.73 at 4, 0.29 -> 0.57 at 2 (stage 2); the classic decoder's offline 0.77, 0.54, 0.50, 0.38.
// A field keeps the stage it began with, or a higher one: no bands. Min, max and halving sums of bytes, the same in C
// and in NEON.
static inline uint8_t wk_m3(uint8_t a, uint8_t b, uint8_t c) { const uint8_t lo = a < b ? a : b, hi = a < b ? b : a, m = hi < c ? hi : c; return lo > m ? lo : m; }
static void weak_row(aaf_t *d, int row, int least) {                // (least: at least this stage, for this row alone)
    if (row == 0 || row != d->wk_row + 1) { d->wk_st = BI(wk_want); d->wk_n = 0; } else if (BI(wk_want) > d->wk_st) d->wk_st = BI(wk_want);
    d->wk_row = row; const int st0 = d->wk_st; if (least > st0) d->wk_st = least;
    if (!d->wk_st) { d->wk_n = 0; return; }
    uint8_t *y = d->field[row], src[AAF_COLS + 36], v[AAF_COLS + 34], *th = d->wk_hm[(d->wk_h + 1) % 3];
    memcpy(src + 2, y, AAF_COLS); src[0] = src[1] = y[0]; memset(src + 2 + AAF_COLS, y[AAF_COLS - 1], 34);
    int x = 0;
#ifdef AAF_NEON
    if (!d->ref) for (; x < AAF_COLS; x += 16) {
        const uint8x16_t a = vld1q_u8(src + x), b = vld1q_u8(src + x + 1), c = vld1q_u8(src + x + 3), e = vld1q_u8(src + x + 4), m = vld1q_u8(src + x + 2);
        const uint8x16_t f = vmaxq_u8(vminq_u8(a, b), vminq_u8(c, e)), g = vminq_u8(vmaxq_u8(a, b), vmaxq_u8(c, e));
        vst1q_u8(th + x, vmaxq_u8(vminq_u8(f, g), vminq_u8(vmaxq_u8(f, g), m)));
    }
#endif
    for (; x < AAF_COLS; x++) {
        const uint8_t a = src[x], b = src[x + 1], c = src[x + 3], e = src[x + 4];
        const uint8_t ab = a < b ? a : b, AB = a < b ? b : a, ce = c < e ? c : e, CE = c < e ? e : c, f = ab > ce ? ab : ce, g = AB < CE ? AB : CE;
        th[x] = wk_m3(f, g, src[x + 2]);
    }
    if (d->wk_st < 2) {
        // ... and softer: (1 2 1) / 4 along the row, d->wsoft times (the classic decoder's weak-signal assist takes
        // a luma filter of half the gain at 2 MHz there, ardsp.c v3_l5low)
        if (!d->wsoft) memcpy(y, th, AAF_COLS);
        else {
            memcpy(v + 1, th, AAF_COLS);
            for (int ps = 0; ps < d->wsoft; ps++) {
                v[0] = v[1]; memset(v + 1 + AAF_COLS, v[AAF_COLS], 33);
                x = 0;
#ifdef AAF_NEON
                if (!d->ref) for (; x < AAF_COLS; x += 16) vst1q_u8(src + x, vrhaddq_u8(vhaddq_u8(vld1q_u8(v + x), vld1q_u8(v + x + 2)), vld1q_u8(v + x + 1)));
#endif
                for (; x < AAF_COLS; x++) src[x] = (uint8_t)((((v[x] + v[x + 2]) >> 1) + v[x + 1] + 1) >> 1);
                if (ps + 1 < d->wsoft) memcpy(v + 1, src, AAF_COLS);
            }
            memcpy(y, src, AAF_COLS);
        }
    } else {
        const uint8_t *h1 = d->wk_n >= 1 ? d->wk_hm[d->wk_h] : th, *h2 = d->wk_n >= 2 ? d->wk_hm[(d->wk_h + 2) % 3] : h1;
        // (AAF_WKC: the median's third row not two rows up but the field before's row just below this one - the field
        // before is of the other parity: frame row 2 r + parity, fieldout.c - its row r + 1 where this field is the long
        // one (parity 1), else its row r, kept in line_begin before the line was drawn over it. The median of this
        // row, the row above and a row below is centred: a still edge stays where it is. The rows above alone put every
        // edge a field row (two frame rows) down - the whole picture moved 2 rows each time stage 2 came on or went off:
        // the capture card's 4 rows, explore/fusefault; explore/weakstage. A row of the field before only ever wins where
        // it lies between this field's two: motion keeps this field's picture.)
        if (d->wkc == 2) {
            if (!d->wk_thb) d->wk_thb = calloc(2, sizeof *d->wk_thb);
            const int rb = d->wk_tog ? row + 1 : row, o = !d->wk_tog;
            if (d->wk_thb && rb < AAF_MAX_FIELD_LINES && d->fields && d->wk_thn[o][rb] == d->fields) h2 = d->wk_thb[o][rb];
        } else if (d->wkc) { if (d->wk_tog) { if (row + 1 < AAF_MAX_FIELD_LINES) h2 = d->field[row + 1]; } else if (d->wk_pvr == row) h2 = d->wk_pv; }
        x = 0;
#ifdef AAF_NEON
        if (!d->ref) for (; x < AAF_COLS; x += 16) {
            const uint8x16_t a = vld1q_u8(th + x), b = vld1q_u8(h1 + x), c = vld1q_u8(h2 + x);
            vst1q_u8(v + 1 + x, vmaxq_u8(vminq_u8(a, b), vminq_u8(vmaxq_u8(a, b), c)));
        }
#endif
        for (; x < AAF_COLS; x++) v[x + 1] = wk_m3(th[x], h1[x], h2[x]);
        v[0] = v[1]; memset(v + 1 + AAF_COLS, v[AAF_COLS], 33);
        x = 0;
#ifdef AAF_NEON
        if (!d->ref) { for (; x < AAF_COLS; x += 16) vst1q_u8(src + x, vrhaddq_u8(vhaddq_u8(vld1q_u8(v + x), vld1q_u8(v + x + 2)), vld1q_u8(v + x + 1))); memcpy(y, src, AAF_COLS); }
#endif
        for (; x < AAF_COLS; x++) y[x] = (uint8_t)((((v[x] + v[x + 2]) >> 1) + v[x + 1] + 1) >> 1);
    }
    if (d->wkc == 2 && d->wk_thb) { memcpy(d->wk_thb[d->wk_tog][row], th, AAF_COLS); d->wk_thn[d->wk_tog][row] = d->fields + 1; }
    d->wk_h = (d->wk_h + 1) % 3; if (d->wk_n < 2) d->wk_n++;
    d->wk_st = st0;
}
// the line that was being drawn is over: what its groups left open, the picture curve, the row's colour
// Noise reduction over time (the menu's "Noise reduction"), the classic decoder's rule and table
// (ardsp.c, trk_luma): where a pixel differs little from what the field before showed in that row it moves only part
// of the way - 6/16 of a difference up to 6 levels, all of one from 18 on, so that movement is not smeared. It uses
// the field before only: no row waits for it. (Without it the fast decoder's picture had 1.4 times the classic's
// frame-to-frame noise on the capture card, 6.8 against 4.8 levels: the classic had this filter and it had not.)
// In the receiver the filter runs where the row is written to the 720-column field (aa_fast.c, luma_720: the row
// of the field before is in that buffer already, and no second copy of the field goes through the cache - here it
// cost 7.7 us a frame on the box, 4 in this routine and the rest in what the copy pushed out; there see FAST.md).
// This one is the rule's reference, off unless AAF_NR=1 or aaf_set_noise_reduction: for recordings and for the
// check of the vector form against the plain one.
static __attribute__((noinline)) void nr_row_s(aaf_t *d, int row) {                // (the weak signal's table: 48 entries, three registers)
    uint8_t *restrict y = d->field[row], *restrict o = d->nr_prev[row];
    int x = 0;
#ifdef AAF_NEON
    if (!d->ref) {
        const uint8x16x3_t T = vld1q_u8_x3(NRES);
        for (; x + 16 <= AAF_COLS; x += 16) {
            const uint8x16_t n = vld1q_u8(y + x), ol = vld1q_u8(o + x), e = vqtbl3q_u8(T, vabdq_u8(n, ol));
            const uint8x16_t r = vbslq_u8(vcgtq_u8(n, ol), vsubq_u8(n, e), vaddq_u8(n, e));
            vst1q_u8(y + x, r); vst1q_u8(o + x, r);
        }
    }
#endif
    for (; x < AAF_COLS; x++) { const int df = (int)y[x] - (int)o[x]; const uint8_t r = df >= -128 && df <= 127 ? (uint8_t)(o[x] + NR8S[df + 128]) : y[x]; y[x] = r; o[x] = r; }
}
HOT static void nr_row(aaf_t *d, int row) {
    uint8_t *restrict y = d->field[row], *restrict o = d->nr_prev[row];
    if (!d->nr_ok[row]) { memcpy(o, y, AAF_COLS); d->nr_ok[row] = 1; return; }
    if (d->nr_str) { nr_row_s(d, row); return; }
    int x = 0;
#ifdef AAF_NEON
    if (!d->ref) {
        // (The table is odd and is the whole difference from 18 on. So: the part of the difference NOT gone,
        // NRE[|difference|], 0 from 18 on - and from 32 on by the lookup itself - taken back from the new value
        // towards the old one. Two vectors at a time: the cores in question run one instruction chain after the
        // other, in order. The last 16 columns overlap the vectors before: worked out first, stored last.)
        const uint8x16x2_t T = vld1q_u8_x2(NRE);
#define NRV(nv, old, r) { const uint8x16_t e_ = vqtbl2q_u8(T, vabdq_u8(nv, old)); r = vbslq_u8(vcgtq_u8(nv, old), vsubq_u8(nv, e_), vaddq_u8(nv, e_)); }
        const uint8x16_t nt = vld1q_u8(y + AAF_COLS - 16), ot = vld1q_u8(o + AAF_COLS - 16); uint8x16_t rt; NRV(nt, ot, rt);
        for (; x + 32 <= AAF_COLS; x += 32) {
            const uint8x16_t n0 = vld1q_u8(y + x), o0 = vld1q_u8(o + x), n1 = vld1q_u8(y + x + 16), o1 = vld1q_u8(o + x + 16);
            const uint8x16_t e0 = vqtbl2q_u8(T, vabdq_u8(n0, o0)), e1 = vqtbl2q_u8(T, vabdq_u8(n1, o1));
            const uint8x16_t g0 = vcgtq_u8(n0, o0), g1 = vcgtq_u8(n1, o1);
            const uint8x16_t r0 = vbslq_u8(g0, vsubq_u8(n0, e0), vaddq_u8(n0, e0)), r1 = vbslq_u8(g1, vsubq_u8(n1, e1), vaddq_u8(n1, e1));
            vst1q_u8(y + x, r0); vst1q_u8(o + x, r0); vst1q_u8(y + x + 16, r1); vst1q_u8(o + x + 16, r1);
        }
        vst1q_u8(y + AAF_COLS - 16, rt); vst1q_u8(o + AAF_COLS - 16, rt); x = AAF_COLS;
#undef NRV
    }
#endif
    for (; x < AAF_COLS; x++) { const int df = (int)y[x] - (int)o[x]; const uint8_t r = df >= -128 && df <= 127 ? (uint8_t)(o[x] + NR8[df + 128]) : y[x]; y[x] = r; o[x] = r; }
    if (row + 1 < AAF_MAX_FIELD_LINES) for (int k = 0; k < AAF_COLS; k += 64) __builtin_prefetch(d->nr_prev[row + 1] + k, 1);   // (the next row's: a line from now)
}
// The fade hold's rows. A line that runs into a fade (fade_scan) is drawn as any other, and only its columns in the
// fade (held_span, plus HM columns for the filters' reach) are made again: the rest of the line is good. Those columns
// are saved as the field before left them before the line is drawn over them (pvh, line_begin). When the row below a
// run of such rows is drawn, each pixel of the run gets:
// - the field before's (P), where it lies within T0 levels of the range of the rows above and below the run (a still
//   edge between them, as STEADY's weave decides), or where the row below the run is still (within TM levels of the
//   field before's, pvb; the most of 5 columns), or where P is near white (KB and up: an OSD's stroke one row of a field
//   thick, dark rows around it, passes neither test);
// - else, over 16 levels, the line between the rows above and below (this field's own picture, smooth across the run).
// Taking the field before's whole row instead showed in motion as bands of rows moved sideways. A run longer than
// HF_MAX rows (the picture gone) keeps the field before's in its columns. Colour: a row pair with such a row takes the
// pairs' around the run. The rows go to the application (lcb) just before the row below them: in order, a few lines late.
// (a row whose picture is gone may stay as the field before left it, but only until its last good line is keep_n
// fields old (40 ms PAL, 33 ms NTSC): a short fade then shows no band of noise, and no band of old picture stands longer than
// that. By the clock, not by counting: where the P1 leaves every second field out, 40 ms are 40 ms.)
static inline int keep_row(const aaf_t *d, int row, double now) { return d->keep_n > 0 && now - d->row_at[row] < (d->keep_n + 0.25) * (d->pal ? 312.5 * 64.0 : 262.5 * 63.5555556) * US; }
static void keep_none(aaf_t *d) { for (int r = 0; r < AAF_MAX_FIELD_LINES; r++) d->row_at[r] = -1e18; }
#define HF_MAX 12                        // (the longest run of such rows made again)
#define HOLE_LINES 10.0                  // (the longest hole whose rows are made again, hole_span)
#define HM 10                            // (columns either side of a fade's stretch: the luma filter's reach, the demodulator's edge)
// (line_begin, after ln_ta: the columns of this line in a fade; 0 when none of its picture is)
static int held_span(aaf_t *d, int row) {
    const double ta = d->ln_ta, tb = ta + AAF_COLS * PXS;
    double a = 1e300, b = -1e300;
    if (BI(fd_s1) > BI(fd_s0) && BI(fd_s0) < tb && BI(fd_s1) > ta) { if (BI(fd_s0) < a) a = BI(fd_s0); if (BI(fd_s1) > b) b = BI(fd_s1); }
    if (BI(fd_q1) > BI(fd_q0) && BI(fd_q0) < tb && BI(fd_q1) > ta) { if (BI(fd_q0) < a) a = BI(fd_q0); if (BI(fd_q1) > b) b = BI(fd_q1); }
    if (b < a) return 0;
    int x0 = (int)floor((a - ta) / PXS) - HM, x1 = (int)ceil((b - ta) / PXS) + HM;
    x0 = x0 < 0 ? 0 : x0; x1 = x1 > AAF_COLS ? AAF_COLS : x1;
    if (x1 <= x0) return 0;
    d->hx0[row] = (int16_t)x0; d->hx1[row] = (int16_t)x1;
    return 1;
}
// (a short hole of the stream, one or two of the radio's frames gone, 4 to 9 lines: its rows are made again as a
// fade's are, at the line's end. Kept as the field before left them they were a stripe each wherever the picture moved,
// four lines of a picture 20 or 40 ms old; a tester's P1: 5 % of the frames gone, one at a time, some 10 stripes a
// picture. In the hole the row still holds the field before's pixels, luma_fill left them. Not for longer ones: what
// aa_late.h leaves out is a whole field and has to stay.)
static int hole_span(aaf_t *d, int row) {
    if (d->no_hole_fill) return 0;
    const double ta = d->ln_ta - d->slip, tb = ta + PXS * AAF_COLS + NTL;
    int x0 = AAF_COLS, x1 = 0;
    for (int k = 0; k < 4; k++) {
        if (tb <= (double)d->hol_lo[k] || ta >= (double)d->hol_hi4[k]) continue;
        if ((double)(d->hol_hi4[k] - d->hol_lo[k]) > HOLE_LINES * d->L) return 0;
        const int a = (int)floor(((double)d->hol_lo[k] - ta) / PXS) - HM - NTL, b = (int)ceil(((double)d->hol_hi4[k] - ta) / PXS) + HM;
        if (a < x0) x0 = a;
        if (b > x1) x1 = b;
    }
    x0 = x0 < 0 ? 0 : x0; x1 = x1 > AAF_COLS ? AAF_COLS : x1;
    if (x1 <= x0) return 0;
    d->hx0[row] = (int16_t)x0; d->hx1[row] = (int16_t)x1;
    memcpy(d->pvh[row] + x0, d->field[row] + x0, (size_t)(x1 - x0));
    return 1;
}
// below: the row under the run (drawn, this field's), or -1 (the run reached the field's end, or what came after it
// was not drawn): then the row above alone; neither: the field before's.
static void held_fill(aaf_t *d, int below) {
    const int lo = d->hr_lo, n = d->hr_n, up = d->hr_up && lo >= 1 ? lo - 1 : -1;
    d->hr_n = 0;
    const int hole = d->hr_hole; d->hr_hole = 0;
    if (n <= 0) return;
    const int fill = n <= HF_MAX && (up >= 0 || below >= 0);
    const uint8_t *A = d->field[up >= 0 ? up : below >= 0 ? below : lo], *B = d->field[below >= 0 ? below : up >= 0 ? up : lo];
    // (fresh colour pairs: the one above; the one below only if the row below starts one. Neither: the colour as it is)
    const int cu = up >= 0 ? (up & ~1) : -1, cb = below >= 0 && !(below & 1) ? below : -1;
    const uint8_t *CA = cu >= 0 ? d->fieldc[cu] : cb >= 0 ? d->fieldc[cb] : NULL, *CB = cb >= 0 ? d->fieldc[cb] : CA;
    enum { T0 = 6, TM = 10, KB = 240 };
    // (still below the run: this field's row under it as the field before left it, within TM levels - the most of 5
    // columns -, 0 .. 16 over the next 16; the row above it is drawn over before the run is known: not looked at.
    // Unknown (the run reached the field's end): moving)
    uint8_t mv[AAF_COLS] AL16;
    int x0 = AAF_COLS, x1 = 0;
    for (int k = 0; k < n; k++) { if (d->hx0[lo + k] < x0) x0 = d->hx0[lo + k]; if (d->hx1[lo + k] > x1) x1 = d->hx1[lo + k]; }
    if (hole) { x0 = 0; x1 = AAF_COLS; }                         // (the colour's are asked for over the whole row)
    if (fill && below >= 0 && x1 > x0) {
        uint8_t ch[AAF_COLS] AL16, c3[AAF_COLS] AL16;
        const int c0 = x0 - 2 < 0 ? 0 : x0 - 2, c1 = x1 + 2 > AAF_COLS ? AAF_COLS : x1 + 2;
        const uint8_t *N = d->field[below], *O = d->pvb;
        for (int x = c0; x < c1; x++) ch[x] = (uint8_t)abs(N[x] - O[x]);
        for (int x = c0; x < c1; x++) { int v = ch[x]; if (x > c0 && ch[x - 1] > v) v = ch[x - 1]; if (x + 1 < c1 && ch[x + 1] > v) v = ch[x + 1]; c3[x] = (uint8_t)v; }
        for (int x = x0; x < x1; x++) {
            int v = c3[x]; if (x - 1 >= c0 && c3[x - 1] > v) v = c3[x - 1]; if (x + 1 < c1 && c3[x + 1] > v) v = c3[x + 1];
            v -= TM; mv[x] = (uint8_t)(v < 0 ? 0 : v > 16 ? 16 : v);
        }
    } else if (x1 > x0) memset(mv + x0, 16, (size_t)(x1 - x0));
    for (int k = 0; k < n; k++) {
        const int r = lo + k, rx0 = d->hx0[r], rx1 = d->hx1[r], w = up < 0 ? 256 : below < 0 ? 0 : (256 * (k + 1) + (n + 1) / 2) / (n + 1);
        uint8_t *D = d->field[r]; const uint8_t *P = d->pvh[r];
        if (!fill && hole) memcpy(D + rx0, P + rx0, (size_t)(rx1 - rx0));                                   // (too long a run with a hole in it stays the field before's)
        else if (!fill && (d->fluid & 4) && keep_row(d, r, d->ln_ta)) { memcpy(D + rx0, P + rx0, (size_t)(rx1 - rx0)); d->st.kept_rows++; }   // (for two fields at most)
        else if (!fill && (d->fluid & 4)) {
            // (AAF_FLUID: a run too long to make again - the picture gone over more than HF_MAX rows - shows its line as
            // received, the noise of the fade, and no colour; the field before's columns there were a band of old
            // picture, held for as long as the fade lasted, up to the Fade hold's time: on fading signals the hybrid
            // simulator held rows for up to 100 ms (develop) and 180 ms (beta8), a band of them in up to 15 refreshes a
            // second at 6 - 10 dB C/N. Noise moves with the picture; an old band does not.)
            if (!(r & 1)) { memset(d->fieldc[r], 128, AAF_COLS); d->fcs_ok[r >> 1] = 0; }
            d->st.held_live++;
        } else if (!fill) memcpy(D + rx0, P + rx0, (size_t)(rx1 - rx0));   // (the hold as it was, in the fade's columns only)
        else for (int x = rx0; x < rx1; x++) {
            const int a = A[x], b = B[x], p = P[x], lo_ = a < b ? a : b, hi = a < b ? b : a;
            const int m = (a * (256 - w) + b * w + 128) >> 8, e = p > hi ? p - hi : p < lo_ ? lo_ - p : 0;
            int al = e - T0; al = al < 0 ? 0 : al > 16 ? 16 : al;
            al = al < mv[x] ? al : mv[x];                         // (trusted if in range or still below the run,
            if (p >= KB) al = 0;                                  // or near white: an OSD's letters, a highlight)
            D[x] = (uint8_t)((p * (16 - al) + m * al + 8) >> 4);
        }
        if (fill && !(r & 1) && CA) {
            uint8_t *C = d->fieldc[r];
            if (hole) {                                          // (still: the field before's, as the pixels)
                for (int x = 0; x < AAF_COLS; x++) {
                    const int m = cu < 0 ? CB[x] : cb < 0 ? CA[x] : (CA[x] * (256 - w) + CB[x] * w + 128) >> 8, al = mv[x];
                    C[x] = (uint8_t)((C[x] * (16 - al) + m * al + 8) >> 4);
                }
            } else if (cu < 0 || cb < 0) memcpy(C, cu >= 0 ? CA : CB, AAF_COLS);
            else for (int x = 0; x < AAF_COLS; x++) C[x] = (uint8_t)((CA[x] * (256 - w) + CB[x] * w + 128) >> 8);
        }
        if (fill) { d->st.held_filled++; d->row_at[r] = d->ln_ta; }
        d->st.held_px += (uint64_t)(rx1 - rx0);
    }
    d->em_row = lo + n - 1;
    if (d->lcb) for (int k = 0; k < n; k++) d->lcb(d->user, lo + k, d->field[lo + k], d->fieldc[(lo + k) & ~1], d->pal);
}
// ---------------------------------------------------------------- the pair stream's gap rows
// The radio's units come with a gap between them (some 300 - 450 slots, 18 - 27 us, after every 3361 slots read: 11 % of
// the picture). The slots there are filled with the slots two lines before (four PAL; pf_gap_slots: the sync and the subcarrier's
// phase go on for the tracker and the colour), so a row that runs into a gap shows, for a third to a half of its width,
// the picture two or four rows up: on a still picture with any vertical detail a wrong row. On the p26 records 16 - 21 rows a
// field stood out from their own median against 0.18 for mode 59, every one of them a gap's (explore/fusiontiming,
// fusiontiming2). So, as the row ends (nothing waits), its gap's columns - and GR_M either side, the luma filter's reach
// - are drawn again, block by block (GR_B columns), from one of two rows: this row two fields before (the same place in
// the picture, a frame ago) or the row above (one row up, the closest the field has). The evidence for a block, sums of |difference|
// over the same pixels: the row above's change against its own two fields before (the field before's error) and
// against the row above it (the row above's), and at the run's ends this row's own GR_W pixels next to the gap against
// the two. The field before where its error is under gr_t / 16 levels on the mean (a still picture: noise) or not over
// the row above's; else the row above. Measured offline (fusiontiming2): the p26 records' rows standing out 16 - 21 a
// field -> 0.6 - 0.8; a synthetic picture of still stripes beside moving bars and gratings (mean error on the fill
// against mode 59's picture): still 1.2 levels (the old fill 104), moving bars 2.0 (the row above 1.9), a moving
// grating 22 (its best 21), stripes moving down 19 (its best 11; the old fill 80). Where the luma came from the field
// before, the colour's running mean of its row pair (chroma_pack) is not moved by the fill there and shows as it was.
// Every row is kept for the field after next: 500 kB, a row's copy a line. AAF_PFGR=0: off (as before); 2: the field
// before or the fill; 3, 4: the field before / the row above always (tests).
enum { GR_B = 16, GR_NB = (AAF_COLS + GR_B - 1) / GR_B, GR_CM = 8 };
static void gr_add(aaf_t *d, int64_t lo, int64_t hi) {           // (a fill's slots, [lo, hi) in the decoder's count)
    if (hi <= lo) return;
    const int k = (d->gr_k - 1) & 7;
    if (d->gr_n && d->gr_hi[k] == lo) { d->gr_hi[k] = hi; return; }
    const int j = d->gr_k++ & 7; d->gr_lo[j] = lo; d->gr_hi[j] = hi; if (d->gr_n < 8) d->gr_n++;
}
static void gr_init(aaf_t *d) {                                  // (with the pair stream's state: the stores)
    if (d->gr_y) return;
    d->gr_mode = getenv("AAF_PFGR") ? atoi(getenv("AAF_PFGR")) : 1; d->gr_m = getenv("AAF_PFGR_M") ? atoi(getenv("AAF_PFGR_M")) : 8;
    d->gr_t = getenv("AAF_PFGR_T") ? atoi(getenv("AAF_PFGR_T")) : 160; d->gr_w = getenv("AAF_PFGR_W") ? atoi(getenv("AAF_PFGR_W")) : 16; d->gr_nb = getenv("AAF_PFGR_N") ? atoi(getenv("AAF_PFGR_N")) : 0;
    if (!d->gr_mode) return;
    d->gr_y = malloc((size_t)2 * AAF_MAX_FIELD_LINES * AAF_COLS); if (!d->gr_y) d->gr_mode = 0;
    memset(d->gr_f, 0, sizeof d->gr_f); d->gr_mbf = 0;
}
static inline uint32_t gr_sad(const uint8_t *a, const uint8_t *b, int n) { uint32_t s = 0; for (int i = 0; i < n; i++) s += (uint32_t)abs((int)a[i] - (int)b[i]); return s; }
static inline uint32_t gr_sad16(const uint8_t *a, const uint8_t *b) {   // (a block's: 16 columns)
#ifdef AAF_NEON
    return vaddlvq_u8(vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
#else
    return gr_sad(a, b, 16);
#endif
}
static inline uint32_t gr_blk(const uint8_t *a, const uint8_t *b, int j) { return j * GR_B + GR_B <= AAF_COLS ? gr_sad16(a + j * GR_B, b + j * GR_B) : gr_sad(a + j * GR_B, b + j * GR_B, AAF_COLS - j * GR_B); }
// (the row's gap columns: up to two runs [x0, x1]; 0 none)
static int gr_cols(const aaf_t *d, int *x0, int *x1) {
    const double t0 = d->ln_ta - d->slip, w = AAF_COLS * PXS; int n = 0;
    for (int i = 0; i < d->gr_n; i++) {
        const double lo = (double)d->gr_lo[i] - t0, hi = (double)d->gr_hi[i] - t0;
        if (hi <= 0 || lo >= w) continue;
        int a = (int)floor(lo / PXS - 0.5) - d->gr_m, b = (int)ceil(hi / PXS - 0.5) + d->gr_m;
        a = a < 0 ? 0 : a; b = b > AAF_COLS - 1 ? AAF_COLS - 1 : b;
        if (n && a <= x1[n - 1] + 1 && b >= x0[n - 1] - 1) { x0[n - 1] = a < x0[n - 1] ? a : x0[n - 1]; x1[n - 1] = b > x1[n - 1] ? b : x1[n - 1]; continue; }
        if (n < 2) { x0[n] = a; x1[n] = b; n++; }
    }
    return n;
}
static void gap_row(aaf_t *d, int row) {
    const int par = d->toggle & 1; const uint64_t fn = d->fields + 1;
    uint8_t *y = d->field[row], *py = d->gr_y + ((size_t)par * AAF_MAX_FIELD_LINES + (size_t)row) * AAF_COLS;
    const int ok = d->gr_f[par][row] && d->gr_f[par][row] + 2 == fn;   // (the row two fields before is there: written, 0 never)
    const int mbok = ok && d->gr_mbf == fn && d->gr_mbr == row - 1;   // (the row above's change against two fields before, this field)
    const int up = row > 16 && d->gr_f[par][row - 1] == fn, up2 = up && row > 17 && d->gr_f[par][row - 2] == fn;   // (the rows above: this field's)
    const uint8_t *u = up ? d->field[row - 1] : NULL, *u2 = up2 ? d->field[row - 2] : NULL;
    int x0[2], x1[2]; const int n = gr_cols(d, x0, x1);
    if ((row & 1) && d->gr_kn) { memset(d->gr_kc + d->gr_ka, 0, (size_t)(d->gr_kb - d->gr_ka + 1)); d->gr_kn = 0; }   // (a row pair's first line: its own cells)
    for (int k = 0; k < n; k++) {
        d->st.pf_gr_rows++;
        const int j0 = x0[k] / GR_B, j1 = x1[k] / GR_B, ja = j0 > 0 ? j0 - 1 : 0, jb = j1 + 1 < GR_NB ? j1 + 1 : GR_NB - 1;
        // (the evidence, sums of |difference| over the same pixels: et the field before's error, es the row above's - the
        // row above's blocks against its own two fields before and against the row above it; at the run's ends this row's
        // own pixels next to the gap against the field before and against the row above)
        uint32_t et[GR_NB], es[GR_NB];
        for (int j = ja; j <= jb; j++) { et[j] = mbok ? d->gr_mb[j] : 0; es[j] = mbok && up2 ? gr_blk(u, u2, j) : 0; }
        const int la = x0[k] - d->gr_w < 0 ? 0 : x0[k] - d->gr_w, rb = x1[k] + 1 + d->gr_w > AAF_COLS ? AAF_COLS : x1[k] + 1 + d->gr_w, nl = x0[k] - la, nr = rb - x1[k] - 1;
        const uint32_t tl = ok ? gr_sad(y + la, py + la, nl) : 0, tr = ok ? gr_sad(y + x1[k] + 1, py + x1[k] + 1, nr) : 0;
        const uint32_t sl = up ? gr_sad(y + la, u + la, nl) : 0, sr = up ? gr_sad(y + x1[k] + 1, u + x1[k] + 1, nr) : 0;
        for (int j = j0; j <= j1; j++) {
            const int s0 = j * GR_B > x0[k] ? j * GR_B : x0[k], s1 = j * GR_B + GR_B - 1 < x1[k] ? j * GR_B + GR_B - 1 : x1[k];
            int tk = 0;
            if (ok && d->gr_mode == 3) tk = 1;
            else if (ok && d->gr_mode != 4) {
                uint32_t T = 0, S = 0; int c = 0;
                if (mbok) for (int i = j - d->gr_nb; i <= j + d->gr_nb; i++) if (i >= ja && i <= jb) { T += et[i]; S += es[i]; c += i * GR_B + GR_B <= AAF_COLS ? GR_B : AAF_COLS - i * GR_B; }
                if (j == j0) { T += tl; S += sl; c += nl; }
                if (j == j1) { T += tr; S += sr; c += nr; }
                const int hs = up && (!mbok || up2);             // (es on the same pixels as et)
                tk = c >= 16 && ((uint64_t)T * 16 < (uint64_t)d->gr_t * (uint64_t)c || (hs && T <= S));   // (the field before where it is near or better than the row above)
            }
            if (tk) {
                memcpy(y + s0, py + s0, (size_t)(s1 - s0 + 1)); d->st.pf_gr_still += (uint64_t)(s1 - s0 + 1);
                const int c0 = s0 - GR_CM < 0 ? 0 : (s0 - GR_CM) >> 2, c1 = (s1 + GR_CM) >> 2 >= NC ? NC - 1 : (s1 + GR_CM) >> 2;   // (the colour's cells over it: the row pair's)
                memset(d->gr_kc + c0, 1, (size_t)(c1 - c0 + 1));
                if (!d->gr_kn) { d->gr_ka = c0; d->gr_kb = c1; d->gr_kn = 1; } else { d->gr_ka = c0 < d->gr_ka ? c0 : d->gr_ka; d->gr_kb = c1 > d->gr_kb ? c1 : d->gr_kb; }
            }
            else if (up && d->gr_mode != 2) { memcpy(y + s0, u + s0, (size_t)(s1 - s0 + 1)); d->st.pf_gr_moved += (uint64_t)(s1 - s0 + 1); }
        }
    }
    if (ok) {                                                    // (this row's change for the row after: a sum a block against the row two fields before)
        for (int j = 0; j < GR_NB; j++) d->gr_mb[j] = (uint16_t)gr_blk(y, py, j);   // (16 x 255 at most)
        d->gr_mbf = fn; d->gr_mbr = row;
    } else d->gr_mbf = 0;
    memcpy(py, y, AAF_COLS); d->gr_f[par][row] = fn;
}
HOT static void line_end(aaf_t *d) {
    if (!d->ln_on) return;
    d->ln_on = 0;
    const int row = d->ln_row, use = d->ln_cuse, have_prev = d->cprev_ok && d->cprev_line + 1 == d->ln_sl;
    // (a hole of the stream in the line, its burst or its picture. Its pixels stay the field before's (luma_fill), so
    // does its colour: made from the hole it was orange, pink or pale, line by line another.)
    const int inh = d->hol_hi > 0 && hole_in(d, d->ln_ta - d->slip - 100.0, d->ln_ta - d->slip + PXS * AAF_COLS + NTL);
    d->cprev_ok = use && !inh; d->cprev_line = d->ln_sl; d->hol_rows += inh; d->all_rows++;
    if (!d->ln_emit) return;
    // (All of it in a hole: the row stays the field before's as it is, nothing to make. On the P1 such lines cost as much as
    // received ones - the more was lost, the less time there was for the rest.)
    const int again = inh && !d->ln_dmg && hole_span(d, row);
    if (inh && !again && !d->ln_dmg && !d->hr_n && hole_has(d, d->ln_ta - d->slip, d->ln_ta - d->slip + PXS * AAF_COLS + NTL)) {
        if (!(row & 1)) d->gr_kn = 0;
        d->gr_mbf = 0; d->em_row = row;
        if (d->lcb && !d->sp) d->lcb(d->user, row, d->field[row], d->fieldc[row & ~1], d->pal);   // (on two cores the application copies whole fields and has this row: not made again)
        return;
    }
    PM(5);
    if (d->ln_hr) {
        uint8_t *hb = d->hb + HBO;
        if (d->ln_col < AAF_COLS + 4) { hb[AAF_COLS / 2] = hb[AAF_COLS / 2 + 1] = hb[AAF_COLS / 2 - 1]; luma_fill(d, d->ln_col, AAF_COLS + 4); }
        luma_up(d, hb, d->field[row]);
    } else if (d->ln_col < AAF_COLS) luma_fill(d, d->ln_col, AAF_COLS);
    if (d->lut_on) { uint8_t *p = d->field[row]; for (int x = 0; x < AAF_COLS; x++) p[x] = d->lut[p[x]]; }
    if (d->gr_y && d->pf_live) gap_row(d, row);
    const double wa = d->ln_ta, wb = wa + AAF_COLS * PXS;
    const int dip = d->wk_mode && ((wa < BI(wf_s1) && wb > BI(wf_s0)) || (wa < BI(wf_q1) && wb > BI(wf_q0)));   // (a short weak stretch in it)
    if (BI(wk_want) | d->wk_st | dip) weak_row(d, row, dip);
    d->nr_str = BI(nr_wk) | dip;                                        // (a picture's row; the rows without one, nosig_row, keep the plain table: snow stays snow)
    if (d->nr_on) nr_row(d, row);
    // (a row whose line ran into a fade: its colour stays the field before's until held_fill)
    if (!(row & 1) && !d->ln_dmg && !inh) { if (use) chroma_pack(d, row, have_prev, d->gr_kn ? d->gr_kc : NULL, d->gr_ka, d->gr_kb); else { memset(d->fieldc[row], 128, AAF_COLS); d->fcs_ok[row >> 1] = 0; } }
    if (!(row & 1) && d->gr_kn) { memset(d->gr_kc + d->gr_ka, 0, (size_t)(d->gr_kb - d->gr_ka + 1)); d->gr_kn = 0; }   // (the pair stream's gap rows: the row pair's colour cells done)
    if (again) { d->ln_dmg = 1; d->hr_hole = 1; }
    if (d->ln_dmg) {                                             // (a run of such rows: held_fill when the row below it is drawn)
        if (d->hr_n && row == d->hr_lo + d->hr_n) d->hr_n++;
        else { if (d->hr_n) held_fill(d, -1); d->hr_lo = row; d->hr_n = 1; d->hr_up = d->em_row == row - 1; }
        PM(8);
        return;
    }
    if (d->hr_n && row == d->hr_lo + d->hr_n) held_fill(d, row);   // (the run just above this row: made from it and the row above the run)
    d->em_row = row; if (!inh) d->row_at[row] = d->ln_ta;
    if (d->lcb) d->lcb(d->user, row, d->field[row], d->fieldc[row & ~1], d->pal);
    PM(8);
}
// Finds the lines in the slots from n0 on (20 lines): the stream folded at the line length, the sync its highest part.
enum { ACQ_BW = 70, ACQ_NL = 20, ACQ_CH = 1024 };
static int acq_cnt[2][1100], acq_cnt_ok[2]; _Static_assert(ACQ_CH == 1024, "aaf_work_t");   // (the folds and the clipped copy are the decoder's own, d->acq: a search in pieces spans units, and decoders run side by side)
// (begin: the weak signal's clipped copy, the two standards' folds emptied, the box's first sum)
static void acq_begin(aaf_t *d, int64_t n0) {
    enum { BW = ACQ_BW, NL = ACQ_NL, CH = ACQ_CH };
    // (As a box per place with a division for its line and bin, which cost 55 cycles a place on the A55 - without a
    // signal the search runs all the time and took 300 us a frame, more than there is. The same sums in the same
    // order: the running box in pieces of CH places that stay in the first cache, each folded into both standards'
    // lines, whose places are consecutive bins.)
    float (*fold)[1100] = d->acq.fold; int (*cnt)[1100] = acq_cnt; int *cnt_ok = acq_cnt_ok;   // (cnt: how many places fall in a bin, the same every time)
    acq_f_t *F = d->acq.F; int nmax = 0;
    const int16_t *p = slot(d, n0);
    {
        // A weak signal (under 12 dB C/N by the envelope, which is also what an empty channel reads): the search on
        // the slots held between the 3rd and the 85th of their hundred parts, sync side first - the clicks, which
        // otherwise pull the folded line's levels together until no sync stands out, count as those edges.
        int16_t *cb = d->acq.cb; static __thread uint16_t hist[256]; d->acq.clip = 0;
        d->weak = weak_now(d);
        const int nn = (int)(NL * 64.0 * US) + BW + 8;
        if (d->weak && nn <= (int)(sizeof d->acq.cb / sizeof d->acq.cb[0])) {
            memset(hist, 0, sizeof hist); int tot = 0;
            for (int i = 0; i < nn; i += 4) { int b = (p[i] + 16384) >> 7; b = b < 0 ? 0 : b > 255 ? 255 : b; hist[b]++; tot++; }
            int lo = 0, hi = 255, acc = 0;
            while (lo < 255 && (acc += hist[lo]) * 100 < tot * 3) lo++;
            acc = 0; while (hi > 0 && (acc += hist[hi]) * 100 < tot * 15) hi--;
            const int vlo = (lo << 7) - 16384, vhi = ((hi + 1) << 7) - 16384; int i = 0;
#ifdef AAF_NEON
            if (!d->ref) for (const int16x8_t l8 = vdupq_n_s16((int16_t)vlo), h8 = vdupq_n_s16((int16_t)vhi); i + 8 <= nn; i += 8) vst1q_s16(cb + i, vminq_s16(vmaxq_s16(vld1q_s16(p + i), l8), h8));
#endif
            for (; i < nn; i++) cb[i] = (int16_t)(p[i] < vlo ? vlo : p[i] > vhi ? vhi : p[i]);   // (sizeof: the array's own, as before)
            p = cb; d->acq.clip = 1;
        }
    }
    for (int pal = 0; pal < 2; pal++) {
        F[pal].on = !((d->std_mode == 1 && pal) || (d->std_mode == 2 && !pal));
        if (!F[pal].on) continue;
        F[pal].L = (pal ? 64.0 : 63.5555556) * US; F[pal].nb = (int)F[pal].L; F[pal].n = (int)(NL * F[pal].L); F[pal].line = -1; F[pal].i0 = F[pal].i1 = 0; F[pal].b1 = 0;
        memset(fold[pal], 0, sizeof fold[pal]);
        if (F[pal].n > nmax) nmax = F[pal].n;
        if (!cnt_ok[pal]) {
            memset(cnt[pal], 0, sizeof cnt[pal]);
            for (int i = 0; i < F[pal].n; i++) { const int line = (int)(i / F[pal].L); int bin = (int)(i - line * F[pal].L); if (bin >= F[pal].nb) bin = F[pal].nb - 1; cnt[pal][bin]++; }
            cnt_ok[pal] = 1;
        }
    }
    int32_t s0 = 0;
    for (int i = 0; i < BW; i++) s0 += p[i];
    d->acq.s = s0; d->acq.c0 = 0; d->acq.nmax = nmax; d->acq.n0 = n0;
}
// (the bins' counts, made before the stream (aaf_pair_prepare) rather than at the first search: 2 x 22000 divisions)
static void acq_cnt_prep(void) {
    for (int pal = 0; pal < 2; pal++) {
        if (acq_cnt_ok[pal]) continue;
        const double L = (pal ? 64.0 : 63.5555556) * US; const int nb = (int)L, n = (int)(ACQ_NL * L);
        memset(acq_cnt[pal], 0, sizeof acq_cnt[pal]);
        for (int i = 0; i < n; i++) { const int line = (int)(i / L); int bin = (int)(i - line * L); if (bin >= nb) bin = nb - 1; acq_cnt[pal][bin]++; }
        acq_cnt_ok[pal] = 1;
    }
}
// (a chunk: CH places of the box folded into both standards' lines, from where the one before ended)
static void acq_chunk(aaf_t *d) {
    enum { BW = ACQ_BW, CH = ACQ_CH };
    float (*fold)[1100] = d->acq.fold; int32_t *sb = aaf_work_get()->sb; acq_f_t *F = d->acq.F;
    const int16_t *p = d->acq.clip ? d->acq.cb : slot(d, d->acq.n0); int32_t s = d->acq.s; const int nmax = d->acq.nmax;
    {   const int c0 = d->acq.c0;
        const int c1 = c0 + CH < nmax ? c0 + CH : nmax;
        for (int i = c0; i < c1; i++) { sb[i - c0] = s; s += p[i + BW] - p[i]; }
        for (int pal = 0; pal < 2; pal++) {
            if (!F[pal].on) continue;
            const double L = F[pal].L; const int nb = F[pal].nb, n = F[pal].n, end = c1 < n ? c1 : n; int pos = c0;
            float *const fl = fold[pal];
            while (pos < end) {
                if (pos == F[pal].i1) {                             // a line's first place
                    const int line = ++F[pal].line, i0 = pos; int i1 = (int)((line + 1) * L);   // the first place of the line after: where (int)(i / L) steps
                    while ((int)(i1 / L) <= line) i1++;
                    while (i1 > i0 + 1 && (int)((i1 - 1) / L) > line) i1--;
                    if (i1 > n) i1 = n;
                    F[pal].i0 = i0; F[pal].i1 = i1;
                    // (apart: where the division rounded up to the line, its bin is 0 and so is the next place's)
                    int b = (int)(i0 - line * L); if (b >= nb) b = nb - 1;
                    fl[b] += (float)sb[pos - c0];
                    F[pal].b1 = (int)((i0 + 1) - line * L); pos++;
                    continue;
                }
                const int e = F[pal].i1 < end ? F[pal].i1 : end, bb = F[pal].b1 + (pos - (F[pal].i0 + 1)); int m = e - pos, mt = 0;
                if (bb + m > nb) { mt = bb + m - nb; if (mt > m) mt = m; m -= mt; }   // (past the last bin: into the last one)
                float *restrict fo = fl + bb; const int32_t *restrict sv = sb + (pos - c0);
                int k = 0;
#ifdef AAF_NEON
                if (!d->ref) for (; k + 4 <= m; k += 4) vst1q_f32(fo + k, vaddq_f32(vld1q_f32(fo + k), vcvtq_f32_s32(vld1q_s32(sv + k))));
#endif
                for (; k < m; k++) fo[k] += (float)sv[k];
                for (k = m; k < m + mt; k++) fl[nb - 1] += (float)sv[k];
                pos = e;
            }
        }
        d->acq.c0 = c1;
    }
    d->acq.s = s;
}
// (end: the folds' best line start; 1 = found, the lock taken)
static int acq_end(aaf_t *d) {
    enum { BW = ACQ_BW };
    float (*fold)[1100] = d->acq.fold; int (*cnt)[1100] = acq_cnt; acq_f_t *F = d->acq.F; const int64_t n0 = d->acq.n0;
    double bestq = 0; int bestpal = 0, bestpos = 0; float bS = 0, bB = 0;
    for (int pal = 0; pal < 2; pal++) {
        if (!F[pal].on) continue;
        const int nb = F[pal].nb; float *const fl = fold[pal]; const int *const ct = cnt[pal];
        double mean = 0; int mx = 0, i = 0;
#ifdef AAF_NEON
        if (!d->ref) for (const float32x4_t fo4 = vdupq_n_f32(d->foff), bw4 = vdupq_n_f32((float)BW); i + 4 <= nb; i += 4)
            vst1q_f32(fl + i, vsubq_f32(fo4, vdivq_f32(vld1q_f32(fl + i), vmulq_f32(vcvtq_f32_s32(vmaxq_s32(vld1q_s32(ct + i), vdupq_n_s32(1))), bw4))));
#endif
        for (; i < nb; i++) fl[i] = d->foff - fl[i] / ((float)(ct[i] ? ct[i] : 1) * BW);
        for (i = 0; i < nb; i++) { mean += fl[i]; if (fl[i] > fl[mx]) mx = i; }
        mean /= nb;
        const double q = fl[mx] - mean;
        if (q > bestq) { bestq = q; bestpal = pal; bestpos = mx; bS = fl[mx]; bB = fl[(mx + 80) % nb]; }
    }
    if (bestq * KF < 0.8 || (bS - bB) * KF < 0.8) return 0;
    d->pal = bestpal; d->Lnom = (bestpal ? 64.0 : 63.5555556) * US; d->L = d->Lnom;
    d->S = bS; d->B = d->Bv = bB; d->g = bS - bB;
    d->ls = (double)n0 + bestpos - 4 + d->Lnom + slip_at(d, n0, NULL);     // (the box of 70 fits the sync of 78 over 8 places)
    d->locked = 1; d->fast = 40; d->miss = 0; d->age = 0; d->vlock = 0; d->vprov = 0; d->v_conf = d->v_altn = d->v_offn = 0; d->vsure = 0; d->wv_cnt = 0; d->wv_n = 0; d->wv_c1 = d->wv_c2 = 0; d->wv_last = 0; d->hq = 0.7f; d->field_line = 0; d->toggle = 0; d->mp_quiet = 0; d->mp_prevclear = 0; d->mp_mis = 0;
    d->bl_on = 0; d->cprev_ok = 0; d->tipn2 = 0; d->lsp_ok = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->hr_n = 0;
    d->hits = 0; d->levbad = 0; d->levgood = 0; d->levq = 0; d->lv_n = 0;                       // (a new lock shows its levels hold before its lines are drawn: noise makes locks too)
    memset(d->fcs_ok, 0, sizeof d->fcs_ok);
    d->tk_n = 0; memset(d->tk_b, 0, sizeof d->tk_b); d->tk_last = 0; d->tk_bad = 0;   // (the level check looks at each lock afresh)
    return 1;
}
// Finds the lines in the slots from n0 on (20 lines) at once
static int trk_acquire(aaf_t *d, int64_t n0) {
    acq_begin(d, n0);
    while (d->acq.c0 < d->acq.nmax) acq_chunk(d);
    return acq_end(d);
}
// A line starts at slot lsi (the slots up to lsi + 136 are there): the sync's edge and the levels, the vertical
// count, then what the groups to come need to draw it: its place, black and gain, the colour reference.
// (slots a .. b touch a stretch the fade hold holds: fade_scan)
static inline int fd_in(const aaf_t *d, double a, double b) { return (a < BI(fd_s1) && b > BI(fd_s0)) || (a < BI(fd_q1) && b > BI(fd_q0)); }
// (line_begin, the pair stream: g lines between two field starts read as a whole number of fields, 1 - 8: 1 and *w the
// later field's parity where that number is odd (its last field 312 / 313 lines: 1 / 0), -1 where even (a frame's
// multiple exactly); 0 where g is no such sum)
static int vf_fit(int64_t g, int base, int *w) {
    const int64_t F2 = 2 * (int64_t)base + 1, n = (2 * g + base) / F2;
    *w = -1;
    if (n < 1 || n > 8) return 0;
    if (!(n & 1)) return g == n / 2 * F2;
    const int64_t r = g - (n - 1) / 2 * F2;
    if (r != base && r != base + 1) return 0;
    *w = (int)(base + 1 - r); return 1;
}
// The pair stream's level check (AAF_PFTOP) and level watch (AAF_PFTWR), see aaf_t. A lock on the picture's sync has
// its sync tip at the line's top: the back porch is a sync's depth under it, the picture further down. A lock on the
// back porch or the burst (a weak signal: the search's clipped fold puts porch and tip together) has the true sync
// 1.6 - 1.8 MHz above its "tip" in another sixteenth of the line. Such a lock that held its levels and found its
// fields moved the windows to their floor, after which the true tips wrapped at the windows' top and no lock found
// them again (live pit mode, dual, 2 starts in 3, 2026-12-17, explore/fuseauto; explore/fuserel).
#define T1_START ((int)(2.0 / 22.4 * 65536.0) & ~3)
static void tw_reset(aaf_t *d, int top) {                    // (the windows back at their start - a move as the levels' own, the lock held; by the check: the lock ends at its next line)
    d->T1w = T1_START; if (top && d->locked) d->tw_kick = 1;
    d->st.pf_tw_rec++; if (top) d->st.pf_tw_top++;
    d->tk_bad = 0; d->tw_badp = 0; d->tk_last = 0;
}
static void tk_eval(aaf_t *d) {
    const float k = 1.0f / (16.0f * (float)d->tk_n); float mx = -1e30f;
    for (int j = 0; j < 16; j++) if (j != 14) { const float m = (float)(d->tk_b[14] - d->tk_b[j]) * k; if (m > mx) mx = m; }   // (values are foff - slot: the higher sixteenth has the smaller sum)
    memset(d->tk_b, 0, sizeof d->tk_b); d->tk_n = 0;
    if (d->tk_need > 3 && d->s_lines - d->tk_lastk > 160000) d->tk_need = 3;        // (10 s without one: as quick as at first)
    if (mx > fmaxf(MHZ(0.45), 0.35f * d->g)) {
        d->tk_last = -1; d->st.pf_tc_wrong++;
        if (++d->tk_bad >= d->tk_need) { tw_reset(d, 1); d->tk_lastk = d->s_lines; d->tk_need = d->tk_need * 2 > 48 ? 48 : d->tk_need * 2; }
    } else { d->tk_last = 1; d->tk_bad = 0; }
}
// (the level watch: a tenth of a second of lines at a time; the windows' top 0.4 MHz or more under its start and the
// levels failing - two relevels or two lost locks in it, or the levels' quality under a half - tw_need times in a row:
// the windows back at their start, the lock held (a window move as any: where the picture's tips had wrapped they now
// read right, the levels are found anew by the relevel and the windows follow them again; where the windows were right
// at the bottom - a transmitter a megahertz or more low - they go back down at the next sure line, unseen); tw_need
// doubles each time, to 3 s, and is 0.3 s again after 10 s without one)
static void tw_watch(aaf_t *d) {
    if (d->s_lines - d->tw_l0 < 1600) return;
    const uint64_t rl = d->st.relevel - d->tw_rl0, ll = d->st.lock_losses - d->tw_ll0;
    d->tw_l0 = d->s_lines; d->tw_rl0 = d->st.relevel; d->tw_ll0 = d->st.lock_losses;
    const int bad = d->T1w < T1_START - 1170 && (rl >= 2 || ll >= 2 || d->levq < 0.5f);
    d->tw_badp = bad ? d->tw_badp + 1 : 0;
    if (d->tw_need > 3 && d->s_lines - d->tw_lastk > 160000) d->tw_need = 3;
    if (d->tw_badp >= d->tw_need) { tw_reset(d, 0); d->tw_lastk = d->s_lines; d->tw_need = d->tw_need * 2 > 30 ? 30 : d->tw_need * 2; }
}
HOT static void line_begin(aaf_t *d, double lsi) {
    line_end(d);
    if (d->pic_dirty || d->pic_pal != d->pal) pic_apply(d);
    if (d->tab_pal != d->pal || d->tab_colour != d->colour || d->tab_sharp != d->sharp || d->tab_detail != d->detail) design(d);
    // the sync's leading edge: the share of sync level in +-12 slots around where it is expected
    const float g = d->g > MHZ(0.3) ? d->g : MHZ(0.3);
    const int64_t n0 = (int64_t)floor(lsi + 0.5); int found; float err; double ls = lsi;
    {
        const int gi = (int)lrintf(g);
        const float sum = (float)clsum(slot(d, n0 - 12), 24, d->foffi - (int)lrintf(d->B), gi) / (float)gi;
        const float pre = fmean(d, n0 - 20, n0 - 12), post = fmean(d, n0 + 14, n0 + 46);
        found = pre < d->B + 0.4f * g && post > d->B + 0.6f * g;
        if (!found) {                                               // (clicks: the porch and the tip held to half a depth beyond either)
            const float prc = cmean(d, n0 - 20, n0 - 12, d->B - 0.5f * g, 2.0f * g), poc = cmean(d, n0 + 14, n0 + 46, d->B - 0.5f * g, 2.0f * g);
            found = prc < d->B + 0.4f * g && poc > d->B + 0.6f * g;
        }
        err = (float)((double)(n0 + 12) - (double)sum - lsi);
        // (That share counts all that lies in the 24 slots: the ringing where the edge crosses the radio's notch at the LO, and
        // levels that lag behind an AC coupled carrier. Both change down a field: the rows' starts came out up to 0.37 us
        // late at the top, 5 pixels, gone by row 60 - the picture bent there. On a strong signal the place where the
        // line's own two levels are half crossed: within 0.02 us of a crystal's raster over the field. Not under 23 dB C/N:
        // one crossing is noisier than the share, and in slow fades at 14 dB the lock was lost.)
        if (found && strong_now(d) && post - pre > 0.5f * g && pre > d->B - 0.4f * g) {
            const int16_t *q = slot(d, n0 - 13); const float h = d->foff - 0.5f * (pre + post);
            for (int i = 1; i < 26; i++) if ((float)q[i] < h && (float)q[i - 1] >= h && (float)q[i + 1] < h) {
                const float e = (float)((double)(n0 - 13 + i) + 0.5 - (double)(((h - (float)q[i])) / ((float)q[i - 1] - (float)q[i])) - lsi);
                if (fabsf(e - err) < 8.0f) err = e;              // (the two are 5 slots apart at most: further off it is another edge, a dip before the sync)
                break;
            }
        }
    }
    // (a line whose sync or porch lies in a hole of the stream is not known, not missed: with half of the
    // samples lost every packet is followed by some 25 such lines, and a young lock ended in each hole.)
    const int inhol = hole_in(d, (double)n0 - 20.0, (double)n0 + 140.0);
    const int infd = inhol || (BI(fd_on) && fd_in(d, (double)n0 - 20.0, (double)n0 + 46.0));   // (the fade hold: no pulse is looked for in a held stretch, and none is missed there)
    if (infd) found = 0;
    if (found) {
        // (a weak signal, the weak stage on: an edge is read about a slot off, and at 0.15 of it a line the rows stood
        // 1.5 times as unsteady sideways as the classic decoder's - capture card, pit mode, 11 dB C/N: 0.14 against 0.095
        // of a captured pixel rms. So there the loop takes less of each edge: 0.03 of it, the period's share to match
        // (as well damped as before). On a pit-mode recording (rec/np_5745, 10 dB C/N, 780 columns a row) the rows'
        // sideways shift against the still picture: 0.50 columns rms at 0.15, 0.35 at 0.06, 0.28 at 0.03, 0.26 at 0.02.
        // AAF_WLOOP=0: as on a strong signal.)
        const int wl = BI(wkv) && d->wloop && !d->fast;
        const float a = d->fast ? 0.5f : wl ? 0.03f : 0.15f, b = d->fast ? 0.02f : wl ? 0.0002f : 0.002f;
        // (The pair stream, weak: an edge counts at most pf_ecl slots off. The two-antenna stream with one antenna far
        // under the other (bench set A: A 1.5 - 2.3 dB, B 6 - 8 dB) reads its edges as kind B does within +-2 slots
        // (rms 0.89 against 0.83 - 0.88) but has ten times the edges 4 slots and more off (2.5 - 3.8 % of the lines
        // against 0.2 - 0.4 %: the weak chain's clicks) - those drew its rows sideways (the picture's wobble 0.43 - 0.52 px
        // against kind B's 0.32 - 0.37 offline, live 0.86 against 0.41). The limit is where 30 % of the edges lie
        // further off (followed 0.02 slot an edge), at least 1 slot: on set A about 1 slot, wobble 0.33 - 0.39. A fixed
        // 1 slot (0.31 - 0.36 there) held a stream whose edges are all far off (p25w s0: B alone at 3 - 7 dB, half of
        // them over 2 slots) too tightly - the loop then followed its slow moves too late, wobble 0.41 -> 0.66 px; the
        // quantile's limit there is 3 - 4 slots. A true step - more than pf_ecn lines in a row off on one side - is
        // followed as before. Mode 59: never.)
        if (wl && d->pf_live && d->pf_ec > 0) {
            const float ae = fabsf(err);
            d->pf_ecl += 0.02f * ((ae > d->pf_ecl ? 1.0f : 0.0f) - d->pf_ecq); if (d->pf_ecl < 0.25f) d->pf_ecl = 0.25f; else if (d->pf_ecl > 16.0f) d->pf_ecl = 16.0f;
            const float lim = d->pf_ecl > d->pf_ec ? d->pf_ecl : d->pf_ec;
            const int sg = err > lim ? 1 : err < -lim ? -1 : 0;
            d->pf_ecr = !sg ? 0 : sg > 0 ? (d->pf_ecr > 0 ? d->pf_ecr + 1 : 1) : (d->pf_ecr < 0 ? d->pf_ecr - 1 : -1);
            if (sg && abs(d->pf_ecr) <= d->pf_ecn) err = sg > 0 ? lim : -lim;
        }
        // (... and the loop slower where the edges themselves scatter: the gain times pf_eas / pf_ecl, the period's by its
        // square, once the lock is pf_eage lines old (its period found first). Live pit mode, 2026-12-17: antenna A at 0 dB
        // is left out of 97 % of the blocks - the stream is B alone at half the rate, its edges 3.6 slots rms against
        // kind B's 2.1, the limit about 3.5 slots: the rows' jitter after the first 1.6 s 0.57 - 0.61 -> 0.31 px, the
        // wobble 0.43 - 0.47 -> 0.38 - 0.42 on tonight's recordings (kind B: 0.33 -> 0.23, 0.23 -> 0.20). Where the limit
        // stays under pf_eas (bench set A, strong signals) nothing changes. AAF_PFEAS=0: off; AAF_PFEAGE.)
        float k = 1.0f;
        if (wl && d->pf_live && d->pf_ec > 0 && d->pf_eas > 0 && d->age > d->pf_eage && d->pf_ecl > d->pf_eas) k = d->pf_eas / d->pf_ecl;
        d->ls += (double)(k * a * err); ls += (double)(k * a * err); d->L += (double)(k * k * b * err);
        if (d->L < d->Lnom * 0.997) d->L = d->Lnom * 0.997; else if (d->L > d->Lnom * 1.003) d->L = d->Lnom * 1.003;
        d->miss = 0; if (d->fast) d->fast--; d->hits++;
    } else if (!infd && ++d->miss == 1) d->miss_at = d->vlock ? d->field_line : -1;
    if (d->miss > d->fr_run) { d->fr_run = d->miss; d->fr_at = d->miss_at; }      // (the reception log's figure: one comparison a line)
    if (!infd) d->hq += 0.005f * ((float)found - d->hq);                       // (the share of the last 200 lines or so with a pulse)
    // A lock on a weak signal that nothing bears out ends: no field start by the broad pulses in six fields, and a
    // pulse on fewer than 55 lines in a hundred (noise: 11 to 40; a picture at 2 dB of C/N: 60 to 70). Such a lock
    // is made on noise - in pit mode in the second it takes the gain to come up - and it used to last: once 4000
    // lines old it ends only after 200 lines in a row without a pulse, which noise never gives. Live, 2026-12-10:
    // 18 s of pit mode under NO SIGNAL with pulses on 11 % of the lines, the picture's own lines never looked for.
    // The same on a strong signal (23 dB of C/N or more by the envelope: every line of a true lock has its pulse
    // there; under that the lock is left alone - ending it on recordings pit1 and topit, pit mode coming on, lost
    // 18 -> 52 and 60 -> 88 locks and half of pit1's lines): a lock of 1000 lines with a pulse on fewer than 35 lines
    // in a hundred. The vertical lock says nothing there: a lock at the wrong line length on a true picture finds
    // that picture's field sync all the same (pit mode left, live: NTSC on the PAL picture with 60 fields a second
    // counted, a pulse on 9 lines in a hundred, 5 s until the watchdog). Channel changes, live, 2026-12-11: a lock made on the
    // empty channel's noise, or in the first moments of the channel come back to, as NTSC on a PAL picture - the
    // line length is held within 0.3 % of the standard's, the picture's pulses pass the place looked at every 250
    // lines, never 200 lines without one - stayed until the engine's watchdog started the lock afresh after 3 s:
    // 4 of 40 changes back to a channel (and 2 of 6 before), the others 0.2 s.
    const int unconf = BI(wkv) ? d->age > 1000 && d->hq < 0.55f && (!d->wv_last || d->s_lines - d->wv_last > (uint64_t)(d->pal ? 1880 : 1580))
                              : d->age > 1000 && d->hq < 0.35f && strong_now(d);
    if (unconf) d->st.unconf++;
    // (A new lock on a weak signal gets longer to show itself: in pit mode a pulse is found on 30 to 45 lines in a
    // hundred, so half the true locks failed the 48-line count and the rest ran into 24 lines without a pulse within
    // a field or two - 188 locks lost in 4.3 s on recording same_a, 2026-12-11. There: 48 lines without a pulse, and
    // the count at the 96th line, 26 asked - noise gives 19 +- 4.)
    const int young = BI(wkv) ? d->miss > 48 || (d->age == 96 && d->hits < 26) : d->miss > 24 || (d->age == 48 && d->hits < 20);
    // (A lock that has shown itself - 150 pulses found, on 60 % of its lines or more, its levels good - rides out 200
    // lines without a pulse as an old one does; only a lock that has not, which noise can make, ends after 24. Before,
    // that took 4000 lines, a quarter of a second: where every field has a stretch of 25 or more lines whose pulse is
    // not found (flight logs of 2026-12-14: 18 - 36 lines a field in half of the locked fields), a lock once lost never
    // got that old - it was lost again in every field, and every field had a band of rows from the raster without a
    // lock, black and white, the field before's for the first second (the fade hold) - for 0.1 to 2.2 s at a time,
    // 914 fields of one 147 s flight. Noise finds a pulse on one line in five; a lock at the wrong line length on about
    // one in ten.)
    const int proven = d->hits >= 150 && d->hits * 10 >= d->age * 6 && d->levgood;
    const int kick = d->tw_kick;                                  // (the level check's or the level watch's end of a wrong lock: tk_eval, tw_watch)
    if (unconf || kick || (d->age > 4000 || proven ? d->miss > 200 : young)) {
        d->tw_kick = 0;
        // (A lock that has held for a quarter of a second rides out 200 lines without a sync pulse, 13 ms, the lines
        // drawn where the flywheel puts them; a fresh one, which noise can make, 24 as before, and it ends at its
        // 48th line if fewer than 20 of them had a pulse: on noise one line in five has, at 7 dB C/N three in four.) Lost: the raster
        // without a lock (nosig_run) goes on from this line, in step with the picture that was there.
        // (A lock that never had a vertical lock: the raster without a lock has been drawing all along - nosig_run runs
        // while there is none - and keeps its place and rows (AAF_FLUID); a lock of the other standard gives it its
        // standard and line, from the row it is at. Before, it started again at row 0 here: the field it was drawing
        // was never handed out, one late field each time a young lock on a weak signal ended - on the pit-mode
        // recording same_a 14 % of the fields late, up to 48 ms.)
        if ((d->fluid & 2) && !d->vlock && d->ns_on) {
            // (from this line on, as before - the lock's line, standard and time - but at the row the raster is at
            // here, not row 0: the raster draws ahead of the lock, to the newest read, so a few rows back)
            const int back = (int)floor((d->ns_t - lsi) / d->ns_L + 0.5);
            d->ns_row = d->ns_row - (back > 0 ? back : 0); if (d->ns_row < 0) d->ns_row = 0;
            d->ns_t = lsi; d->ns_L = d->L; d->ns_pal = d->pal;
        } else {
            d->ns_on = 1; d->ns_t = lsi; d->ns_L = d->L; d->ns_row = d->vlock ? d->field_line - d->toggle : 0; d->ns_tog = d->vlock ? d->toggle : 0;
            if (d->ns_row < 0) d->ns_row = 0;
            d->ns_pal = d->pal;
        } d->ns_lev = d->age > 4000 && d->g > MHZ(0.3); d->ns_lev_end = n0 + (int64_t)(2.0e6 * US);
        // (a fade, for the receiver's gain control, as ardsp reports one: a lock that held and had its levels is gone;
        // for FADE_GAIN_S, or until a lock has its levels again, the level read is taken as the receiver's noise,
        // which says nothing about the transmitter: the gain goes no more than 6 counts up (0.8 s: the classic's
        // watchdog frees its gain after 0.75 s without a picture). Without it the gain
        // went all the way up in a fade and the carrier came back clipped, 59 - 69 % of the reads at a rail for
        // about a second: box log 2026-12-10. It was 5 s, and a signal that drops and stays low - pit mode at
        // 10 dB C/N, a quad gone behind something - had no picture for 6 s where the classic, whose watchdog ends
        // its fade after 0.75 s without a picture, showed the weak one after 2: NTSC sweep, 2026-12-11.)
        if (d->age > 4000 && d->levgood && !kick) { d->fade = 1; d->fade_end = n0 + (int64_t)(FADE_GAIN_S * 1.0e6 * US); }
        // (the fade hold after a lost lock, as the classic's: the last picture stays for up to the hold time, then the
        // raster without a lock as ever; the time counts from the fade's start where a held fade led to the loss)
        if (d->age > 4000 && d->levgood && !kick) { d->lost_ok = 1; d->lost_at = BI(fd_on) && BI(fd_us) > 0 && lsi - BI(fd_s1) < 400.0 * 1100.0 ? BI(fd_t0) : lsi; }
        d->locked = 0; d->vlock = 0; d->vprov = 0; d->st.lock_losses++; d->ln_emit = d->ln_cuse = 0; return;
    }
    if (d->age < 1000000 && !inhol) d->age++;
    const int64_t a = (int64_t)floor(ls);
    // levels: sync tip, back porch (not on the vertical interval's lines, whose porch is at sync level)
    const float St = fmean(d, a + 18, a + 66), Bp = fmean(d, a + 95, a + 135);
    if (d->pf_live) {
        if (d->tw_fault >= 0 && !d->tw_fdone && (double)d->st.frames >= d->tw_fault * 4458.0) {   // (AAF_TWFAULT, test: the start-up fault's state, once; its time in frames, 4458 a second)
            d->tw_fdone = 1;
            if (d->tw_fault_k == 2) { d->ls += 90.0; d->S = d->B; d->B -= MHZ(0.9); d->Bv = d->B; d->g = d->S - d->B; }   // (AAF_TWFAULTK=2: the lock moved onto the back porch, its levels there)
            else { d->T1w = (int)(0.03 * 65536.0) & ~3; d->S -= MHZ(1.9); d->B -= MHZ(1.9); d->Bv -= MHZ(1.9); }
            fprintf(stderr, "aaf: AAF_TWFAULT: %s, at frame %llu\n", d->tw_fault_k == 2 ? "the lock moved onto the back porch" : "the windows at their floor, the levels 1.9 MHz down", (unsigned long long)d->st.frames);
            return;
        }
        // (the level check's look: every 2nd line, 16 slots in the middle of each sixteenth of the line that ends 136
        // slots after this sync's edge - the sync's own sixteenth is the 15th (slots +28 .. +44), its back porch's the 16th)
        if (d->pf_top && (d->s_lines & 1)) {
            const double L = d->L; const int64_t s0 = a + 136 - (int64_t)L;
            if (s0 >= d->fb_n0) {
                for (int j = 0; j < 16; j++) d->tk_b[j] += ssum(slot(d, s0 + (int64_t)((j + 0.5) * L / 16.0) - 8), 16);
                if (++d->tk_n >= 64) tk_eval(d);
            }
        }
        if (d->pf_twr) tw_watch(d);
    }
    if (d->tl_gen) {                                                    // (a told LO move: aaf_set_lo_tell)
        const int tg = __atomic_load_n(d->tl_gen, __ATOMIC_ACQUIRE);
        if (tg != d->tl_seen) { d->tl_seen = tg; const double ts = *d->tl_sum; aaf_lo_shift(d, ts - d->tl_done, -1); d->tl_done = ts; }
    }
    if (d->sh_on) lo_shift_line(d, St);                                 // (a told LO move: where the samples show it)
    int levok = found && fabsf(Bp - d->B) < 0.3f * g && fabsf(St - d->S) < 0.3f * g;
    const int levupd = levok;
    if (found && !levok) {
        // (a weak signal: the levels held to 0.8 of the depth around the lock's, and a third of the slots within half
        // a depth of them - on noise one in nine is)
        const float Sc = cmean(d, a + 18, a + 66, d->S - 0.8f * g, 1.6f * g), Bc = cmean(d, a + 95, a + 135, d->B - 0.8f * g, 1.6f * g);
        if (fabsf(Bc - d->B) < 0.3f * g && fabsf(Sc - d->S) < 0.3f * g && cshare(d, a + 18, a + 66, d->S, 0.5f * g) > 0.33f && cshare(d, a + 95, a + 135, d->B, 0.5f * g) > 0.33f) levok = 1;
    }
    // (the levels' quality counts the lines whose pulse was found; without pulses it fades slowly, and the lock ends)
    if (found) d->levq += 0.03f * ((float)levok - d->levq); else if (!inhol) d->levq *= 0.997f;
    if (levok) {
        if (levupd) {
            // (the levels follow the lines whose plain means agree; on a weak signal a tenth as fast: a line's means
            // are then 0.6 MHz rms off, the sync's depth came out anywhere from 1.1 to 1.6 MHz for 1.9 at 2 dB of C/N
            // and the picture's brightness with it, while the levels themselves do not move in a fade)
            const float k = weak_now(d) ? 0.01f : 0.1f;
            // (The weak rule's tenth of the speed assumed the levels stand still. They do not: the transmitter's video
            // input is AC coupled, and a picture's brightness moves the whole carrier - sync tip and blanking together,
            // the depth unchanged - over a field: the pastel ladder 0.7 MHz from its top rows to its bottom ones (the
            // pair stream, both chains at 17 dB, explore/weakstage). At 0.01 a line the levels lagged up to 0.4 MHz behind:
            // rows of the bright picture too light or too dark, the white OSD text and the slicer's edges with them -
            // 100 % of the frames broken where the stage came on (explore/fusefault). So, weak: what both levels have
            // moved by together - the mean of the tip's and the porch's differences - followed at 0.1 a line as the strong
            // rule does, but only beyond lvf times what the lines' noise alone makes of that mean (its rms from line to
            // line): a still carrier, as before, the depth always at the weak rule's speed. AAF_WKLF: the multiple (12;
            // 0 off, as before. 5 followed the camera scene's own small moves on the weak pair recordings, and their rows
            // wobbled 4 - 8 % more - explore/weakstage, realcheck; 12 leaves them and still takes a bright picture's 0.7 MHz.)
            if (d->lvf > 0 && k < 0.05f) {
                const float e = 0.5f * ((St - d->S) + (Bp - d->B));
                if (d->lv_n > 0) { const float de = e - d->lv_pe; d->lv_nv += 0.01f * (0.5f * de * de - d->lv_nv); d->lv_e += 0.1f * (e - d->lv_e); }
                else { d->lv_nv = 0.5f * e * e + 1e-6f; d->lv_e = 0; }
                d->lv_pe = e; if (d->lv_n < 1000000) d->lv_n++;
                const float thr = (float)d->lvf * sqrtf(d->lv_nv * (0.1f / 1.9f));   // (lvf x the steady rms of a 0.1 a line mean of white noise)
                if (d->lv_n > 200 && fabsf(d->lv_e) > thr) { const float c = d->lv_e - copysignf(thr, d->lv_e); d->S += c; d->B += c; d->Bv += c; d->lv_e -= c; d->lv_pe -= c; d->st.wk_lvmove++; }
            } else d->lv_n = 0;
            d->S += k * (St - d->S); d->B += k * (Bp - d->B); d->Bv += 3.0f * k * (Bp - d->Bv); d->g = d->S - d->B;
            const float v = (float)ssq(slot(d, a + 18), 48, d->foffi - (int)lrintf(St)) * (1.0f / 47.0f);
            d->tipn2 += 0.02f * (v - d->tipn2);
            // the windows follow the sync tip: 1.4 MHz above it (in turns of a native sample)
            double wtop = ((double)d->S * KF + 1.4) / 22.4; wtop = wtop < 0.03 ? 0.03 : wtop > 0.2 ? 0.2 : wtop;
            // (Only a lock that is surely a picture's moves them: its levels hold, and on a weak signal its fields
            // are placed by the broad pulses. A lock on noise has its "sync tip" wherever the noise's mean is - 2 to
            // 3 MHz lower - and took the windows there, after which the picture's own sync tips, above the windows'
            // top, came out wrapped and were never found again: live, 2026-12-10, pit mode stayed snow under NO
            // SIGNAL for as long as it lasted, while the same stream decoded from a fresh start gave a picture.)
            // (A strong signal's lock from its first line, as before: nine lines in ten of it have had their pulse.)
            // (The pair stream: before its envelope has a figure - the first 50 - 70 ms, the gain still coming up - a lock
            // is taken as a weak signal's. Live pit mode, 2026-12-17 (explore/fuseweak/rec2, G07): a lock at the 22nd frame, its
            // sync tip 0.85 MHz under the picture's, 45 of its 50 lines with a pulse - "sure" by the strong signal's rule - took
            // the windows down, a second such lock to their floor (T1w 1964); the picture's sync tips then lay at the
            // windows' top and came out wrapped, its levels never held again (levels 0.0 - 0.7 good, the sync tip read
            // 1.5 - 1.7 MHz low, the picture brightened, lock lost again and again): 1 start in 10 of the two-antenna stream
            // with one antenna at 0 dB. AAF_PFTW=0: as before.)
            const int unk = d->pf_live && d->pf_tw && !BI(rip_ok)[d->pf_envm >= 2 && (d->sp ? d->bi.share_b : d->st.share_b) > 0.5];   // (AAF_PFENV 2: the rating chain's)
            const int sure = BI(wkv) || unk ? d->levq > 0.8f && d->v_conf >= 3 && d->wv_last && d->s_lines - d->wv_last < (uint64_t)(d->pal ? 940 : 790) : d->levq > 0.8f || d->hits * 10 >= d->age * 9;
            // (The pair stream: and only after the level check's last look found the lock's sync tip the signal's top
            // (tk_eval) - a lock on the back porch or the colour burst passes the weak rule too: live pit mode, 2026-12-17
            // (explore/fuseauto, dual W2 / W3), the sync read -1.6 / -1.4 MHz - at the picture's blanking - and the windows
            // went to their floor. AAF_PFTOP=0: as before.)
            const int T1 = (int)(wtop * 65536.0) & ~3;
            if (sure && abs(T1 - d->T1w) > 96) { if (!d->pf_live || !d->pf_top || d->tk_last > 0) d->T1w = T1; else d->st.pf_tc_held++; }      // (in steps: the kernel's tables are made for it)
            if (!BI(wkv) && d->levq > 0.8f && d->age > 400) d->g_hold += (d->g_hold > 0 ? 0.01f : 1.0f) * (d->g - d->g_hold);
        }
        d->levbad = 0; if (d->levq > 0.8f) { d->levgood = 1; if (d->age > 100) d->fade = 0; }
    } else if (found) {
        // The levels after a step. They follow a drift line by line, but a line counts only within 0.3 of the sync's
        // depth of them: when the carrier moves further at once (a transmitter leaving pit mode or changing power:
        // recording pit1, 2026-12-10) no line counted ever again - the sync was found on 93 % of the lines for 1.3 s,
        // yet with levels called bad the lock drew nothing and found no field start; the picture stayed on the
        // raster without a lock, split wherever that stood, until the lock was lost by chance. So: twelve lines in
        // a row with a pulse whose tip and porch agree with each other give the levels anew. (The vertical
        // interval's lines do not agree for that long, and noise does not find twelve pulses in a row.)
        const float gc = d->levSc - d->levBc;
        if (d->levbad && St - Bp > MHZ(0.5) && fabsf(St - d->levSc) < 0.25f * gc && fabsf(Bp - d->levBc) < 0.25f * gc) {
            d->levSc += 0.25f * (St - d->levSc); d->levBc += 0.25f * (Bp - d->levBc);
            if (++d->levbad >= 12) { d->S = d->levSc; d->B = d->Bv = d->levBc; d->g = d->S - d->B; d->levbad = 0; d->st.relevel++; }
        } else if (!BI(wkv) && d->levbad && ++d->levstr <= 3 * d->levbad + 4) { }   // (stray lines - a receive chain still settling after a channel change, clicks - up to three for each that agrees do not start the count over)
        else if (St - Bp > MHZ(0.5)) { d->levSc = St; d->levBc = Bp; d->levbad = 1; d->levstr = 0; }
        else d->levbad = 0;
    }
    // (the sync pulse's width: a line's (4.7 us) or an equalising pulse's (2.35 us), the slots 3.0 - 4.2 us after its edge; the
    // first line of a field's vertical interval has the one in one field and the other in the other: the field's parity)
    const int wide = found && fmean(d, a + 50, a + 70) > d->B + 0.5f * g;
    // a sync pulse in the middle of the line before: the vertical interval (seen one line late, no row before the
    // 16th is drawn)
    // (The pair stream: where the window lies in a gap between units - slots the fill made, not read - the reading is
    // not taken, nor is the line counted clear. A field's first mid-line pulse in a gap was seen a line late, on the
    // next one: the field placed a line off, and on a clean signal the readings then disagreed and agreed a line off
    // in turn - the fields swapped, a line of vertical bob on the screen, for seconds (bench set B: 11-20 % of the
    // fields, kind and dual alike; live 2026-12-17: a third of the capture frames at 25 mW). AAF_PFVG=0: as before.)
    int midp = 0, clear = 0, unk = 0;
    if (d->lsp_ok) {
        const int64_t q = (int64_t)floor(d->ls_prev + 0.5 * d->L + 0.5);
        if (d->pf_live && d->gr_n && (d->pf_vg & 1) && (d->vsure || !(d->pf_vg & 4))) for (int i = 0; i < 4 && i < d->gr_n; i++) { const int j = (d->gr_k - 1 - i) & 7; if (d->gr_lo[j] < q + 36 && d->gr_hi[j] > q - 18) { unk = 1; break; } }   // (the four newest fills: the window lies a line and a half behind the newest slots, a unit is 3.5 lines)
        if (hole_in(d, (double)q - 18.0, (double)q + 36.0)) unk = 1;
        if (q - 18 >= d->fb_n0 && !unk) {
            float Bm = fmean(d, q - 18, q - 10), Tm = fmean(d, q + 20, q + 36);
            midp = Tm - Bm > 0.7f * g && Tm - Bm < 1.3f * g && fabsf(Tm - d->S) < 0.4f * g;
            if (!midp && weak_now(d)) { Bm = cmean(d, q - 18, q - 10, d->B - 0.5f * g, 2.0f * g); Tm = cmean(d, q + 20, q + 36, d->B - 0.5f * g, 2.0f * g); midp = Tm - Bm > 0.7f * g && Tm - Bm < 1.3f * g && fabsf(Tm - d->S) < 0.4f * g; }
        }
        clear = !midp && !unk && d->found_prev;
    }
    const int base = d->pal ? 312 : 262;
    if (!d->vlock && d->ns_on && !d->fast && d->levq > 0.5f && d->ns_pal == d->pal) {
        // The picture at once: a lock whose lines and levels hold draws its lines on the rows the raster without a
        // lock was at (after a fade: where the picture was), until the first vertical sync says where a field starts.
        long k = lrint((lsi - d->ns_t) / d->ns_L); int row = d->ns_row + (int)(k < -400 ? -400 : k > 400 ? 400 : k), tog = d->ns_tog;
        while (row < 0) { tog ^= 1; row += base + tog; }
        while (row >= base + tog) { row -= base + tog; tog ^= 1; }
        d->field_line = row; d->toggle = tog; d->vlock = 1; d->vprov = 1; d->vsure = 0; d->mp_mis = 0; d->ns_on = 0; d->rs_quiet = 0;
    }
    if (BI(wkv) && d->lsp_ok) {
        // The vertical sync of a weak signal, by its broad pulses. The reading above wants one pulse, sixteen slots
        // long, in the middle of a line and none in the hundred lines before: at 2 dB of C/N noise makes such pulses
        // every few lines, the first one after a new lock placed the field anywhere and the true ones did not count
        // (rec/nz/n2, 2026-12-10: the picture split in the middle for 28 fields of 32; the owner's "locks to a weird
        // mid frame" in pit mode). The broad pulses are the signal at sync level for 2.5 lines (PAL; 3 NTSC): 2 000
        // slots against 16. Per half line the mean of 0.37 of a line, each slot held between half a sync depth
        // below blanking and half above the tip, counted from the middle between the two levels in depths: +0.5 in
        // a broad pulse, -0.5 between equalising pulses, -0.5 .. -1 in the picture, 0 on noise. A field starts
        // where the sum of 5 (6) half lines less the mean of the sums before and after is highest: 5 (6) on a clean
        // signal, 2.2 to 2.5 at 2 dB of C/N with white noise, 1.5 to 2 in pit mode (where the slots are nearly all
        // at one end of their range or the other); noise alone gives 0 +- 0.2. Asked: 1.0, with the block itself 0.5
        // above the middle - no picture content is above blanking, so a dark band between bright ones, which makes
        // the sum too, does not pass. The first reading of a lock places the field; later, one that disagrees counts
        // with a second at the same place one to three fields on.
        const int NB = d->pal ? 5 : 6, n = (int)(0.37 * d->L) & ~7; const uint64_t pl = d->s_lines - 1;
        for (int hf = 0; hf < 2; hf++) {
            const int64_t a0 = (int64_t)floor(d->ls_prev + (hf ? 0.53 : 0.03) * d->L); const uint64_t H = 2 * pl + (uint64_t)hf;
            d->wv_e[H & 63] = a0 >= d->fb_n0 ? (cmean(d, a0, a0 + n, d->B - 0.5f * g, 2.0f * g) - (d->B + 0.5f * g)) / g : 0.0f;
            if (++d->wv_cnt < (uint64_t)(3 * NB + 2)) continue;
            const uint64_t b = H - 2 * (uint64_t)NB + 1; float c = 0, m = 0;
            for (int j = 0; j < NB; j++) { m += d->wv_e[(b + j) & 63]; c -= 0.5f * (d->wv_e[(b - NB + j) & 63] + d->wv_e[(b + NB + j) & 63]); }
            c += m;
            // (a hole's held slots stand at one level, which can look like a broad pulse: no reading over one)
            if (hole_in(d, (double)a0 - (3 * NB + 1) * 0.5 * d->L, (double)(a0 + n))) c = m = 0;
            if (d->wv_c1 > 1.0f && d->wv_m1 > 0.5f && d->wv_c1 >= d->wv_c2 && d->wv_c1 > c && !d->fast) {
                const uint64_t bb = b - 1, Lb = bb >> 1; const int even = !(bb & 1);
                const uint64_t F = Lb - (d->pal && !even ? 2 : 3);                    // (the first line with a pulse in its middle, as the reading below counts)
                const int want = d->pal ? even : !even, fl = (int)(d->s_lines - F);
                const int agree = d->vlock && !d->vprov && d->field_line == fl && d->toggle == want; int move = !d->vlock || d->vprov;
                if (d->vdbg) fprintf(stderr, "vbroad line %llu: sum %.2f block %.2f | field line %d (reading %d) toggle %d want %d, lock %d agree %d n %d\n", (unsigned long long)d->s_lines, d->wv_c1, d->wv_m1, d->field_line, fl, d->toggle, want, d->vlock, agree, d->wv_n);
                if (agree) { if (d->v_conf < 8) d->v_conf++; d->wv_n = 0; d->v_altn = 0; d->v_offn = 0; }
                else if (!move) {
                    const int64_t ga = (int64_t)(F - d->wv_F); int same = 0;
                    for (int k = 1; k <= 3 && d->wv_n; k++) if (ga - (int64_t)k * base >= -1 && ga - (int64_t)k * base <= k + 1) same = 1;
                    d->wv_n = same ? d->wv_n + 1 : 1; d->wv_F = F;
                    if (d->wv_n >= 2) move = 1;
                }
                if (move) {
                    if (d->field_line > 201 + fl) { d->field_line -= fl; finish_field(d); }
                    else if (field_late(d, ls, base + want, fl)) field_early(d);
                    d->field_line = fl; d->toggle = want; d->mp_mis = 0; d->vlock = 1; d->vprov = 0; d->v_conf = 0; d->v_altn = 0; d->v_offn = 0; d->vsure = 0; d->wv_n = 0;
                }
                d->wv_last = d->s_lines; d->wv_seen = d->fb_n0 + d->fb_n;
            }
            d->wv_c2 = d->wv_c1; d->wv_c1 = c; d->wv_m1 = m;
        }
    } else d->wv_cnt = 0;
    // (while the broad pulses give readings, the single pulse's are not taken)
    if (midp && d->mp_quiet >= 100 && d->mp_prevclear && !d->fast && !(BI(wkv) && d->wv_last && d->s_lines - d->wv_last < 4 * (uint64_t)base)) {              // the line before was a field's first
        // (As ardsp's vertical anchor: noise makes such pulses anywhere. A reading is trusted when it comes a field
        // after the last one and exactly a frame after the one before that; the first trusted one that agrees makes
        // the lock sure, and from then on only trusted readings count. As before, two disagreeing ones in a row
        // move the field line, any one in the first four fields. A camera whose fields are all the same length
        // never gives a trusted reading: for it nothing changes.)
        const int64_t gap = (int64_t)(d->s_lines - 1 - d->last_first), gap2 = (int64_t)(d->s_lines - 1 - d->last_first2);
        d->last_first2 = d->last_first; d->last_first = d->s_lines - 1;
        int good = gap == base || gap == base + 1, trusted = good && gap2 == 2 * base + 1, want = good ? (int)(base + 1 - gap) : d->found_prev ? d->wide_prev : d->toggle;   // (no field before to count from - a new lock, a gap: the parity from the first line's sync width)
        if (((d->pf_live && (d->pf_vg & 8)) || (d->hol_hi > 0 && lsi - (double)d->hol_hi < 8.0 * base * d->L)) && !trusted) {   // (holes hide field starts as well)
            // (the pair stream: readings left out in unit gaps (above) leave gaps of several fields between those taken;
            // counted over whole fields - n fields: n / 2 frames, and for n odd one field more of 312 or 313 lines (its
            // parity) - a reading stays good and trusted as it would be with the ones between taken)
            int w, w2, w3; const int g1 = vf_fit(gap, base, &w), g2 = vf_fit(gap2, base, &w2), g3 = vf_fit(gap2 - gap, base, &w3);
            if (g1) { good = 1; if (w >= 0) want = w; trusted = w >= 0 && g2 && g3; }   // (no parity from the count: as a reading with no field before, above)
        }
        const int differs = d->field_line != 1 || (good && d->toggle != want);
        if (d->vdbg) fprintf(stderr, "vfirst line %llu: gap %lld gap2 %lld trusted %d | field line %d toggle %d want %d, lock %d sure %d mis %d\n", (unsigned long long)d->s_lines, (long long)gap, (long long)gap2, trusted, d->field_line, d->toggle, want, d->vlock, d->vsure, d->mp_mis);
        // On a weak signal the pulse is found a line or two early or late (noise before it, its first pulses missed)
        // and noise makes pulses anywhere in the field. So, once there is a lock: a reading within two lines of the
        // field's start agrees with it (the same offset three times in a row moves the count by it); one elsewhere
        // counts only with a second at the same place one to three fields later, a third if readings have agreed
        // with the lock three times or more; a reading that agrees forgets them. (Until 2026-12-10 any reading in
        // the first four fields and any two disagreeing ones in a row moved the picture: at 7 dB C/N it sat half a
        // field off for a quarter of the time.) On a clean signal every reading is exact and nothing changes.
        int off = d->field_line - 1; if (off > base / 2) off -= base + d->toggle;
        int move = 0;
        // (A sure lock used to take no reading that was not trusted. A camera whose fields are all the same length
        // gives none, yet on a weak signal a line of jitter makes one look trusted and the lock sure: from then on
        // nothing moved the picture until the lock was lost - the owner's pit mode test, 2026-12-10: the picture
        // stayed split in the middle with the signal back. Now a sure lock asks for three readings at the new place.)
        if (!d->vlock || d->vprov) move = differs || !d->vlock || d->vprov;
        else if (off >= -2 && off <= 2) {
            if (d->v_conf < 8) d->v_conf++;
            d->v_altn = 0;
            if (off) { if (off == d->v_off) { if (++d->v_offn >= 3) move = 1; } else { d->v_off = off; d->v_offn = 1; } } else d->v_offn = 0;
            if (trusted && d->toggle != want) { if (++d->mp_mis >= 2) move = 1; } else if (trusted && !off) d->mp_mis = 0;   // (a wrong parity: the readings agree and disagree in turn, the agreeing ones a line off - they must not clear the count)
            if (!off && trusted && d->toggle == want) d->vsure = 1;
        } else {
            const int64_t ga = (int64_t)(d->s_lines - 1) - d->v_alt; int same = 0;
            for (int k = 1; k <= 3 && d->v_altn; k++) if (ga - (int64_t)k * base >= -2 && ga - (int64_t)k * base <= k + 2) same = 1;
            d->v_altn = same ? d->v_altn + 1 : 1; d->v_alt = (int64_t)(d->s_lines - 1);
            if (d->v_altn >= (d->vsure || d->v_conf >= 3 ? 3 : 2)) move = 1;
        }
        if (move) {
            if (d->field_line > 201) { d->field_line--; finish_field(d); }
            else if (field_late(d, ls, base + want, 1)) field_early(d);
            d->field_line = 1; d->toggle = want; d->mp_mis = 0; d->vlock = 1; d->vprov = 0; d->v_conf = 0; d->v_altn = 0; d->v_offn = 0; d->vsure = trusted;
        }
    }
    if (d->lsp_ok) { d->mp_quiet = midp ? 0 : d->mp_quiet < 100000 ? d->mp_quiet + 1 : d->mp_quiet; d->mp_prevclear = clear; }
    d->ls_prev = ls; d->lsp_ok = 1; d->found_prev = found; d->wide_prev = wide;
    if ((d->fields > 0 || d->vlock) && d->field_line >= base + d->toggle) { finish_field(d); d->toggle ^= 1; }
    // (a found pulse is counted with its line: a lock lost at a line whose pulse was found - the checks above - counted
    // the pulse and not the line, and the log's coasted lines, lines less pulses, went back by one: 2^64 in its column)
    d->s_lines++; d->st.lines = d->s_lines; d->st.hsyncs += (uint64_t)found;
    d->avg_line_us += 0.01 * (d->L / US - d->avg_line_us);
    // (d->ls: the line's start in time, slots: the slot index and the part of a slot the reads' places have moved by)
    if (found && d->lt_pf && fabs(d->ls - d->lt_ls - d->L) < 2.0) d->lt_la += (d->lt_la > 0 ? 0.004 : 1.0) * (d->ls - d->lt_ls - d->lt_la); else if (!found && d->miss > 8) d->lt_la = 0;
    d->lt_pf = found; d->lt_ls = d->ls; d->lt_flr = d->vlock ? d->field_line : -1;
    if (BI(anc_ok) && found && !d->fast && d->lt_la > 0) {          // (the line's start on the radio's clock: 24 cycles a slot, 7 bins a cycle)
        __atomic_add_fetch(&d->pub_seq, 1, __ATOMIC_SEQ_CST);
        d->lt_t = (double)BI(anc_mc) + (24.0 * d->ls + (double)(OP - BI(anc_bin)) / 7.0) + LT_OFF; d->lt_per = 24.0 * d->lt_la; d->lt_fl = d->lt_flr < 0 ? -1 : d->lt_flr + FL_OFF; d->lt_n = d->lt_n < 1 << 30 ? d->lt_n + 1 : 1;
        __atomic_add_fetch(&d->pub_seq, 1, __ATOMIC_SEQ_CST);
    }
    const int row = d->vlock ? d->field_line - d->toggle : -1;
    if (d->vlock) d->field_line++;
    int emit = row >= 16 && row < AAF_MAX_FIELD_LINES;
    // (the fade hold: a line that runs into a held stretch is drawn, and its columns in the stretch are made again by
    // held_fill; a run of such rows ends without a row drawn below it here)
    if (d->hr_n && !(emit && row == d->hr_lo + d->hr_n)) held_fill(d, -1);
    int held = emit && BI(fd_on) && d->hold_ms > 0 && fd_in(d, d->ls + 0.12 * d->L, d->ls + 0.98 * d->L);
    d->ln_on = 1; d->ln_row = row; d->ln_emit = emit; d->ln_hr = d->half && d->colour && !d->pal; d->ln_col = d->ln_hr ? -2 : 0; d->ln_sl = d->s_lines; d->ln_n8ok = 0;
    d->ln_ta = d->ls + (d->pal ? 9.775 : 8.975) * US * (d->L / d->Lnom);           // the first pixel's left edge, in time
    if (held && !held_span(d, row)) held = 0;                    // (the fade missed the picture part: nothing to make again)
    if (d->wkc) { d->wk_pvr = -1; d->wk_tog = d->toggle; if (emit && (BI(wk_want) >= 2 || d->wk_st >= 2)) { memcpy(d->wk_pv, d->field[row], AAF_COLS); d->wk_pvr = row; } }   // (weak_row's third row: the field before's, before this line overwrites it)
    d->ln_dmg = held;
    if (held) {
        d->st.held_rows++;
        memcpy(d->pvh[row] + d->hx0[row], d->field[row] + d->hx0[row], (size_t)(d->hx1[row] - d->hx0[row]));   // (the field before's, before this line is drawn over it)
    } else if (emit && d->hr_n && row == d->hr_lo + d->hr_n)
        memcpy(d->pvb, d->field[row], AAF_COLS);                 // (the row below a run, as the field before left it: held_fill's still test)
    if (emit) {
        // black and white: out = K (y - black), K steps a slot unit; before the multiply the difference is shifted up as far as
        // 1.5 x white allows
        // (Under the FM threshold the demodulator's output is pulled towards the middle of the band, the sync tip, at
        // its edge, most: in pit mode the sync's depth read 0.94 MHz for 1.85 while the picture's own span had shrunk
        // far less, and a picture scaled by the depth as read came out white all over. So on a weak signal the
        // depth this channel had while it was strong, where there is one - what the classic decoder does, which
        // holds its levels through a fade.)
        const double gd = BI(wkv) && d->g_hold > g ? (double)d->g_hold : (double)g;
        const double K = 255.0 / (d->span_g * gd) * d->ygain, black = (double)d->foff - ((double)d->Bv - d->black_g * gd) - (d->ybias + 0.5) / K;
        int sh = 0; while (sh < 8 && 383.0 / K * (double)(2 << sh) <= 32767.0) sh++;
        const double gq = K * 32.0 / (double)(1 << sh) * 32768.0;
        d->ln_black = sat16((int64_t)lrint(black)); d->ln_sh = (int16_t)sh; d->ln_gain = (int16_t)(gq > 32767.0 ? 32767 : lrint(gq));
        // (for the level colour fix: an output level o lies at lf_fblk - o lf_mpl MHz, the burst at lf_fb)
        d->lf_fblk = (float)(KF * ((double)d->Bv - d->black_g * gd + (d->ybias + 0.5) / K)); d->lf_mpl = (float)(KF / K); d->lf_fb = (float)(KF * d->Bv);
    }
    if (levok && row >= (d->pal ? 23 : 21)) { const float s = d->S; if (!d->fs_n || s > d->fs_hi) d->fs_hi = s; d->fs_sum += s; d->fs_n++; }   // (the field's tip figures: the picture's rows whose levels held)
    chroma_begin(d, n0, row);
    if (held) d->ln_cuse = 0;                                    // (nor is its colour the next line's partner)
    d->ls += d->L;
}
// No picture (no lock, or lines without a vertical lock): rows and fields go on at the standard's pace, or from a lost
// lock at its pace and place, and show what an analog receiver shows then: the demodulator's output on that raster.
// With no signal that is snow; with one too weak or too disturbed for its sync pulses to be found, the picture itself,
// black and white, drifting as the two clocks do. (Setting 1: black; 2: the last picture as it is. 0 was a flat grey
// until 2026-12-10: every loss of lock in a fade flashed the screen grey.) A pixel is the mean of the slot stream at
// its place and two slots on: nothing at 4.17 MHz, so the subcarrier of a picture stays out of it.
static void nosig_row(aaf_t *d, int row, double t0) {
    uint8_t *px = d->field[row];
    if (!(row & 1)) { memset(d->fieldc[row], 128, AAF_COLS); d->fcs_ok[row >> 1] = 0; }
    if (d->nosig == 1) { memset(px, 16, AAF_COLS); return; }
    const double Ln = (d->ns_pal ? 64.0 : 63.5555556) * US, ta = t0 + (d->ns_pal ? 9.775 : 8.975) * US * (d->ns_L / Ln);
    const int64_t w0 = (int64_t)floor(ta);
    if (w0 < d->fb_n0 || w0 + (int64_t)(AAF_COLS * PXS) + 16 > d->fb_n0 + d->fb_n) return;      // (its slots are gone, the stream broke off: the row stays as it was)
    const int16_t *sp = slot(d, w0);
    // the levels: the lock's, while it holds or for 2 s after it; else 7 MHz from black to white around the row's mean
    const int lev = d->locked ? d->levq > 0.5f && d->g > MHZ(0.3) : d->ns_lev && w0 < d->ns_lev_end;
    double K, black;
    if (lev) { K = 255.0 / (d->span_g * (double)d->g) * d->ygain; black = (double)d->foff - ((double)d->Bv - d->black_g * (double)d->g) - (d->ybias + 0.5) / K; }
    else { int32_t m = 0; for (int i = 0; i < 832; i += 4) m += sp[i]; K = 255.0 / 7.0 * KF; black = (double)m / 208.0 - 128.0 / K; }
    const int16_t kq = (int16_t)(K * 32768.0 > 32767.0 ? 32767 : lrint(K * 32768.0)), bq = sat16((int64_t)lrint(black));
    // pixel x: the stream at 1.125 (x + 0.5) slots after the first, between two slots by 1/256: 8 pixels are 9 slots
    const int f0 = (int)((ta - (double)w0) * 256.0) + 144; int x = 0; const int B0 = f0 >> 8, fr = f0 & 255;
#ifdef AAF_NEON
    if (!d->ref) {
        int16_t wa[8], wb[8]; uint16_t mk[8];
        for (int k = 0; k < 8; k++) { const int t = fr + 32 * k; wb[k] = (int16_t)(t & 255); wa[k] = (int16_t)(256 - (t & 255)); mk[k] = t >> 8 ? 0xffff : 0; }
        const int16x8_t WA = vld1q_s16(wa), WB = vld1q_s16(wb), BQ = vdupq_n_s16(bq), KQ = vdupq_n_s16(kq); const uint16x8_t M = vld1q_u16(mk);
        for (; x + 8 <= AAF_COLS; x += 8) {
            const int16_t *q = sp + B0 + 9 * (x >> 3);
            const int16x8_t S2 = vld1q_s16(q + 2), H0 = vhaddq_s16(vld1q_s16(q), S2), H1 = vhaddq_s16(vld1q_s16(q + 1), vld1q_s16(q + 3)), H2 = vhaddq_s16(S2, vld1q_s16(q + 4));
            const int16x8_t a = vbslq_s16(M, H1, H0), b = vbslq_s16(M, H2, H1);
            const int32x4_t lo = vmlal_s16(vmull_s16(vget_low_s16(a), vget_low_s16(WA)), vget_low_s16(b), vget_low_s16(WB));
            const int32x4_t hi = vmlal_high_s16(vmull_high_s16(a, WA), b, WB);
            const int16x8_t v = vcombine_s16(vshrn_n_s32(lo, 8), vshrn_n_s32(hi, 8));
            vst1_u8(px + x, vqmovun_s16(vqdmulhq_s16(vqsubq_s16(v, BQ), KQ)));
        }
    }
#endif
    for (; x < AAF_COLS; x++) {
        const int t = fr + 32 * (x & 7), f = t & 255; const int16_t *q = sp + B0 + 9 * (x >> 3) + (x & 7) + (t >> 8);
        const int a = (q[0] + q[2]) >> 1, b = (q[1] + q[3]) >> 1;
        const int o = qdmulh(sat16(((a * (256 - f) + b * f) >> 8) - bq), kq);
        px[x] = (uint8_t)(o < 0 ? 0 : o > 255 ? 255 : o);
    }
}
static void nosig_run(aaf_t *d, int64_t have) {
    if (!d->ns_on || (double)have - d->ns_t > 400.0 * 1100.0 || (double)have < d->ns_t - 4400.0) {
        d->ns_on = 1; d->ns_t = (double)have; d->ns_pal = d->pal; d->ns_L = (d->pal ? 64.0 : 63.5555556) * US; d->ns_row = 0; d->ns_lev = 0; d->lost_ok = 0;
    }
    const int base = d->ns_pal ? 312 : 262;
    while ((double)have >= d->ns_t + d->ns_L + 8) {
        const int row = d->ns_row++;
        if (d->rs_quiet && d->ns_t > d->rs_until) d->rs_quiet = 0;
        if (row >= 16 && row < AAF_MAX_FIELD_LINES && !d->rs_quiet) {
            // (the fade hold after a lost lock: the last picture's rows not drawn over for up to the hold time - a frozen
            // picture, the whole of it once a field had gone by. AAF_FLUID: never; the raster goes on from the lost
            // lock's place and pace with the signal as it comes, the live picture in black and white or the snow.)
            const int hold = !(d->fluid & 4) && d->hold_ms > 0 && d->lost_ok && d->ns_t - d->lost_at < 1000.0 * d->hold_ms * US;
            if (hold) d->st.held_rows++;
            // (rows in holes of the stream counted here too. Without it a field without a lock kept the count of the last
            // one with a lock: where that one had been left out (aa_late.h, one field of two), every field after it passed for
            // the one before's and was not shown. The last picture stood still, as if it were live, until the next lock.)
            { const double a = d->ns_t + 9.0 * US; d->hol_rows += d->hol_hi > 0 && hole_in(d, a, a + PXS * AAF_COLS); d->all_rows++; }
            const int keep = !d->nosig && !hold && (d->fluid & 4) && keep_row(d, row, d->ns_t);   // (the lock just lost)
            if (keep) d->st.kept_rows++;
            if (d->nosig != 2 && !hold && !keep) nosig_row(d, row, d->ns_t);
            d->nr_str = 0;
            if (d->nr_on && !keep) nr_row(d, row);
            if (d->lcb) d->lcb(d->user, row, d->field[row], d->fieldc[row & ~1], d->ns_pal);
        }
        d->ns_t += d->ns_L;
        if (d->ns_row >= base + d->ns_tog) {
            if (!d->rs_quiet) {                                      // (quiet: the field is not handed out, the one shown stays)
                d->fields++; d->st.fields = d->fields; d->st.nosig_fields++; field_holes(d);
                d->st.miss_run = d->fr_run; d->st.miss_run_line = d->fr_run ? d->fr_at : -1;
                if (d->cb) d->cb(d->user, &d->field[0][0], &d->fieldc[0][0], base, d->ns_pal, d->ns_L / US, d->ns_tog, d->fields);
                d->fr_run = 0; d->emit_at = d->ns_t; d->emit_ok = 1;
            }
            d->ns_row = 0; d->ns_tog ^= 1;
        }
    }
}
HOT static void trk_run(aaf_t *d) {
    d->trk_at = 0;
    for (;;) {
        const int64_t have = d->fb_n0 + d->fb_n;
        if (!(d->locked && d->vlock)) nosig_run(d, have);
        if (!d->locked) {
            const int need = (int)(20 * 64.0 * US) + 200;
            if (d->fb_n - 16 < need) return;
            // (Nothing found eight times in a row, 10 ms: no signal. From then on every fourth stretch of 20 lines is
            // searched - a search is 260 us of the A55 for 1.28 ms of signal, and a signal that comes is found at
            // most 3.8 ms later than it could be.)
            int look, found;
            if (d->acq.act) {                                     // (a search in pieces under way: its next chunk, or its end)
                if (!d->acq.clip && d->acq.n0 < d->fb_n0) { d->acq.act = 0; d->acq.c0 = d->acq.nmax = 0; }   // (its slots gone: as a search without a find)
                else if (have < d->acq.next) { d->trk_at = d->acq.next; return; }
                if (d->acq.act && d->acq.c0 < d->acq.nmax) { acq_chunk(d); d->acq.next = have + d->acq.gap; d->trk_at = d->acq.next; return; }
                look = 1; found = d->acq.act ? acq_end(d) : 0; d->acq.act = 0;
            } else {
                look = d->acq_fail < 8 || (d->acq_skip++ & 3) == 3;
                // (the pair stream, no signal (8 searches without a find): a search's 21 chunks spread over some 8 units,
                // one chunk every ACQ_GAP slots, so that no unit takes a whole search (300 us of the A55): the slots kept
                // meanwhile (fb_room's room is twice mode 59's there). Mode 59 as before: at once.)
                if (look && d->pf_live) { acq_begin(d, have - need); d->acq.act = 1; d->acq.gap = d->acq_fail >= 8 ? ACQ_GAP : ACQ_GAP / 4; d->acq.next = have + d->acq.gap; d->trk_at = d->acq.next; return; }
                found = look && trk_acquire(d, have - need);
            }
            if (!found) {
                if (look && d->acq_fail < 1000) d->acq_fail++;
                if (look && d->acq_fail == 64 && d->pf_live && d->pf_twr && d->T1w < T1_START - 1170) { d->T1w = T1_START; d->st.pf_tw_rec++; }   // (no lock found for long, the windows low: back at their start - AAF_PFTWR)
                int keep = 64;                                    // (and the row the raster is at)
                if (d->ns_on) { const int64_t k2 = have - (int64_t)floor(d->ns_t) + 8; if (k2 > keep && k2 < 2400 && k2 <= d->fb_n) keep = (int)k2; }
                d->fb_n0 += d->fb_n - keep; memmove(d->fb, d->fb + d->fb_n - keep, (size_t)keep * sizeof(int16_t)); d->fb_n = keep; return;
            }
            d->acq_fail = 0; d->acq_skip = 0;
            continue;
        }
        const double lsi = d->ls - slip_at(d, (int64_t)(d->ls - d->slip), NULL);
        if (lsi - 64 < (double)d->fb_n0) { d->ls += d->L; continue; }             // (before the buffer: skip on)
        if ((double)have < lsi + 136) { d->trk_at = (int64_t)ceil(lsi + 136); return; }
        line_begin(d, lsi);
    }
}

// ---------------------------------------------------------------- units
// the window's top moves: the slots kept follow it
static void retune(aaf_t *d) {
    const int old = d->foffi;
    d->acq.act = 0;                                               // (a line search in pieces under way: its slots and levels move now - it starts again on the stretch to come)
    d->T1 = d->T1w; t1_tables(d);
    const int16_t dl = (int16_t)(d->foffi - old);
    for (int i = 0; i < d->fb_n; i++) d->fb[i] = (int16_t)(d->fb[i] + dl);
    for (int i = 0; i < 2; i++) for (int r = 0; r < 9; r++) for (int m = 0; m < 8; m++) d->hrow[i][r][m] = (int16_t)(d->hrow[i][r][m] + dl);
    if (d->ln_on) d->ln_black = sat16((int64_t)d->ln_black + dl);   // (and the black of a line being drawn: else the rest of it comes out darker or brighter)
}
#ifdef AAF_DEBUG
static void fdump(const aaf_t *d, int64_t n0, const int16_t *p, int n, int nj) {
    static FILE *f; static int o = -1;
    if (o < 0) { f = getenv("AAF_FDUMP") ? fopen(getenv("AAF_FDUMP"), "wb") : NULL; o = f != NULL; }
    if (!o) return;
    const int32_t h[3] = {n, (int32_t)d->foffi, nj}; const double s = d->slip;
    fwrite(&n0, 8, 1, f); fwrite(&s, 8, 1, f); fwrite(h, 4, 3, f); fwrite(p, 2, (size_t)n, f);
}
#endif
// the phase (bins mod 125) of burst b's first read: 12 bins a burst, 14 c at a jump
static inline int d0_at(int dl0, const jump_t *jmp, int nj, int b) { int s = dl0 + 12 * b; for (int i = 0; i < nj && jmp[i].b <= b; i++) s += 14 * jmp[i].c; return s % 125; }
static void au_group(aaf_t *d, const int16_t (*F)[8], int64_t tg, uint32_t aphg, int lv, int mj, uint32_t dap);   // (the sound, further down)
static void au_slots(aaf_t *d, int64_t n, int cnt, int v, uint32_t aph);
#ifdef AAF_NEON
// A group with nothing special about it (a unit without jumps, groups 1 .. 29): the same steps as in unit_run, the
// cases that cannot come left out, the line's pixels straight to their rows where the group lies inside the line.
INL void group_fast(aaf_t *d, const uint8_t *raw, int ant, int g, int dg, int dnx) {
    int16_t (*F)[8] = d->hrow[d->hcur], (*Fp)[8] = d->hrow[d->hcur ^ 1];
    const int16_t (*P)[8] = (const int16_t (*)[8])d->P2[g & 1]; int16_t (*Pn)[8] = d->P2[(g + 1) & 1];
    PM(1);
    phases_k(d, raw, g + 1, Pn, ant);
    PM(3);
    const int p0n = Pn[0][0]; const int a0n = st_a((const int16_t (*)[8])Pn, 0, 0, d->T1, dnx);
    demod_neon(d, P, NofD[dg], p0n, a0n, d->e8c, F);
    PM(4);
    const int fn = d->fb_n; const int64_t tg = d->fb_n0 + fn, T = d->trk_at;
    if (!d->locked || !d->vlock || d->miss || d->wkv || tg + 72 > T - 190 || (tg + 72 > T - 712 && tg < T - 616)) rows_out_neon((const int16_t (*)[8])F, d->fb + fn);
    d->fb_n = fn + 72;
    const double Sg = d->slip; const uint32_t sphg = d->sph;
    if (d->au_on) au_group(d, (const int16_t (*)[8])F, tg, d->aph, 0, 0, 0);
    if (tg + 72 >= T) { PM(8); trk_run(d); }
    if (d->ln_on) {
        if (d->ln_emit) {
            PM(9);
            const int n8 = d->ln_n8 + 512, X = (n8 + 7) >> 3;
            if (d->ln_n8ok && X == d->ln_col && (unsigned)X <= AAF_COLS - 64 && !d->ln_hr) {
                luma_k(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, 8 * X - n8, d->field[d->ln_row] + X);
                d->ln_n8 = n8; d->ln_col = X + 64;
            } else luma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, (double)tg + Sg, 0, 1);
        }
        if (d->ln_cuse) {
            PM(10);
            const int i1 = d->ln_ci1 + 16;
            if (d->ln_cok && d->ln_crok && i1 == d->ln_cnext && i1 >= 0 && i1 + 16 <= NC) {
                rstep_neon(d);
                chroma_k(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, d->ln_cw1, d->cu[d->ln_cur] + CM + i1, d->cv[d->ln_cur] + CM + i1, d->ln_gw ? d->ce[d->ln_cur] + CEO + (i1 >> 1) : NULL);
                d->ln_ci1 = i1; d->ln_cnext = i1 + 16;
            } else chroma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, tg, Sg, sphg, 0, 0, 0, 1);
        }
    }
    d->hcur ^= 1;
    PM(3);
}
#endif
// ---------------------------------------------------------------- sound
// The sound subcarrier (6.5 or 6.0 MHz, FM, on the same carrier as the picture) is in the slot rows as it is: a slot's
// value is the mean frequency over its 60 ns (6.5 MHz passes at 0.77). A burst's slots times the subcarrier's
// conjugate, weighted 0.4 0.9 1 1 1 0.9 0.4 and the two slots of the read gap left out: those hold a step of 2 or
// 3 native samples spread over them, next to nothing of the subcarrier and all of the step's noise, and the taper
// keeps the burst's edges, which lean on that step, small (a 1 kHz tone on a synthetic subcarrier, three
// recordings: all nine slots alike 34.0 / 28.0 / 29.6 dB, the gap's two left out 36.6 / 35.1 / 36.5, with the taper
// 39.5 / 36.4 / 38.9; the classic decoder's sound 38.0 / 31.4 / 32.3. AAF_AU_W=w0,...,w8: other weights, tests).
// The 9 turns from the burst's first slot are the same for every burst (au_wc / au_ws), so the rows are summed lane by lane
// (plain integer loops over the 8 lanes: the compiler's vectors) and each burst's sum is turned once by its first
// slot's phase (the slot count times the subcarrier's step, and the slip's part: time = slot + slip). The sums go
// into blocks of AAF_AU_SLOTS slots by the slot count: 81 = 9 bursts, so every block holds the same sum of weights
// wherever it starts in a burst (blocks of 100 slots, 166.7 kHz: the weights' sum went up and down from block to
// block, and the reader's discriminator, at half the block rate, had +-41.7 kHz: a subcarrier 30 kHz off with
// +-25 kHz of sound on it folded over and took 0.9 s to be caught; at 205.8 kHz it has +-51.4 kHz, as with the
// classic's 200 kHz blocks). The picture's mean level is taken off first.
//
// Test: AAF_AUDIO_INJ=fsc_kHz,D_kHz,tone_Hz,dev_kHz puts a synthetic sound subcarrier into the reads before the
// decoder sees them (the carrier turned by D / fsc sin(theta) at each read's own time, theta the subcarrier's phase
// with the tone's FM on it), as ARDSP_AUDIO_INJ does for the classic decoder. It changes the picture's reads too.
static void inj_unit(const aaf_t *d, const uint8_t *raw, uint8_t *o, int64_t pos0, const jump_t *jmp, int nj) {
    int j = 0; int64_t st = 0;
    for (int b = 0; b < NBUR; b++) {
        while (j < nj && jmp[j].b <= b) st += 14 * (int64_t)jmp[j++].c;
        for (int r = 0; r < 8; r++) {
            const int q = 8 * b + r; const double t = (double)(pos0 + 168 * (int64_t)(9 * b + r) + st) * (1.0 / 2.8e9);
            double c1 = d->inj_f * t; c1 -= floor(c1); double c2 = d->inj_tone * t; c2 -= floor(c2);
            const double a = d->inj_b * sin(2 * M_PI * c1 + d->inj_mi * sin(2 * M_PI * c2)), ca = cos(a), sa = sin(a);
            const double I = (int8_t)raw[2 * q], Q = (int8_t)raw[2 * q + 1]; long i2 = lrint(I * ca - Q * sa), q2 = lrint(I * sa + Q * ca);
            i2 = i2 < -128 ? -128 : i2 > 127 ? 127 : i2; q2 = q2 < -128 ? -128 : q2 > 127 ? 127 : q2;
            o[2 * q] = (uint8_t)(int8_t)i2; o[2 * q + 1] = (uint8_t)(int8_t)q2;
        }
    }
}
// (finished blocks wait in a short list for the unit's end, au_flush: 3 us a frame less on the A55 than a call out
// for each. Keeping the groups' rows too and doing all the sound at the unit's end was 4 us slower, not faster.)
static inline void au_put(aaf_t *d, int64_t blk, int64_t re, int64_t im) {
    if (!d->au_have || blk != d->au_blk) {
        if (d->au_have && d->au_qn < AU_QN) { const int q = d->au_qn++; d->au_qb[q] = d->au_blk; d->au_qr[q] = d->au_re; d->au_qi[q] = d->au_im; }
        d->au_blk = blk; d->au_re = d->au_im = 0; d->au_have = 1;
    }
    d->au_re += (int32_t)re; d->au_im += (int32_t)im;
}
static void au_flush(aaf_t *d) {
    if (d->au_fn) for (int q = 0; q < d->au_qn; q++) d->au_fn(d->au_ctx, d->au_qb[q], d->au_qr[q], d->au_qi[q]);
    d->au_qn = 0;
}
// one burst's part: rows r0 .. r1 - 1 of lane m (A - jB = sum v (wc - j ws), Q12), turned by the lane's phase th
static inline void au_lane(aaf_t *d, int64_t blk, int32_t A, int32_t B, uint32_t th) {
    const int64_t c = icos(th), s = icos(th - 0x40000000u);
    au_put(d, blk, ((int64_t)A * c - (int64_t)B * s + (1 << 26)) >> 27, -(((int64_t)A * s + (int64_t)B * c + (1 << 26)) >> 27));
}
// A group: the 8 bursts' sums (A - jB, Q12), each turned to the group's first slot by a fixed turn (au_lc / au_ls:
// 9 slots of the subcarrier a burst, Q15) and added up block by block; one turn by the first slot's phase for each
// block's part (2 a group as a rule: a group is 72 slots, a block 81), not one for each burst.
// tg: the group's first slot; aphg: the slip's phase there; lanes from mj on (mj > 0) are dap further (a jump inside)
static inline void au_seg(aaf_t *d, int64_t blk, int32_t zr, int32_t zi, uint32_t th) {
    const int64_t c = icos(th), s = icos(th - 0x40000000u);
    au_put(d, blk, ((int64_t)zr * c + (int64_t)zi * s + (1 << 22)) >> 23, ((int64_t)zi * c - (int64_t)zr * s + (1 << 22)) >> 23);
}
static void au_group(aaf_t *d, const int16_t (*F)[8], int64_t tg, uint32_t aphg, int lv, int mj, uint32_t dap) {
    int32_t zr[8], zi[8], PA[8], PB[8]; const int off = d->foffi, nr = d->au_nr;
    int64_t bk = tg / AAF_AU_SLOTS; if (tg < 0 && tg % AAF_AU_SLOTS) bk--;
    const int t0 = (int)(tg - bk * AAF_AU_SLOTS);                        // the group's first slot in block bk
    const int kk = (AAF_AU_SLOTS - t0) % 9, kr = kk < nr ? kk : nr;      // a block that ends inside a burst ends before its row kk (the same for every burst of a unit)
#ifdef AAF_NEON
    if (!d->ref) {                                                       // (the same whole numbers as below)
        int32x4_t a0 = vdupq_n_s32(0), a1 = a0, b0 = a0, b1 = a0;
        for (int r = 0; r < kr; r++) {
            const int16x8_t f = vld1q_s16(F[r]); const int16x4_t lo = vget_low_s16(f), hi = vget_high_s16(f); const int16_t wc = d->au_wc[r], ws = d->au_ws[r];
            a0 = vmlal_n_s16(a0, lo, wc); a1 = vmlal_n_s16(a1, hi, wc); b0 = vmlal_n_s16(b0, lo, ws); b1 = vmlal_n_s16(b1, hi, ws);
        }
        vst1q_s32(PA, a0); vst1q_s32(PA + 4, a1); vst1q_s32(PB, b0); vst1q_s32(PB + 4, b1);   // the rows before kk: the split burst's first part
        for (int r = kr; r < nr; r++) {
            const int16x8_t f = vld1q_s16(F[r]); const int16x4_t lo = vget_low_s16(f), hi = vget_high_s16(f); const int16_t wc = d->au_wc[r], ws = d->au_ws[r];
            a0 = vmlal_n_s16(a0, lo, wc); a1 = vmlal_n_s16(a1, hi, wc); b0 = vmlal_n_s16(b0, lo, ws); b1 = vmlal_n_s16(b1, hi, ws);
        }
        const int32x4_t oc = vdupq_n_s32(off * d->au_swc), os = vdupq_n_s32(off * d->au_sws);
        a0 = vrshrq_n_s32(vsubq_s32(a0, oc), 12); a1 = vrshrq_n_s32(vsubq_s32(a1, oc), 12); b0 = vrshrq_n_s32(vsubq_s32(b0, os), 12); b1 = vrshrq_n_s32(vsubq_s32(b1, os), 12);
        const int32x4_t c0 = vld1q_s32(d->au_lc), c1 = vld1q_s32(d->au_lc + 4), q0 = vld1q_s32(d->au_ls), q1 = vld1q_s32(d->au_ls + 4);
        vst1q_s32(zr, vrshrq_n_s32(vmlsq_s32(vmulq_s32(a0, c0), b0, q0), 5)); vst1q_s32(zr + 4, vrshrq_n_s32(vmlsq_s32(vmulq_s32(a1, c1), b1, q1), 5));
        vst1q_s32(zi, vrshrq_n_s32(vnegq_s32(vmlaq_s32(vmulq_s32(a0, q0), b0, c0)), 5)); vst1q_s32(zi + 4, vrshrq_n_s32(vnegq_s32(vmlaq_s32(vmulq_s32(a1, q1), b1, c1)), 5));
    } else
#endif
    {
        int32_t A[8], B[8];
        for (int m = 0; m < 8; m++) A[m] = B[m] = 0;
        for (int r = 0; r < nr; r++) {
            if (r == kr) for (int m = 0; m < 8; m++) { PA[m] = A[m]; PB[m] = B[m]; }
            const int wc = d->au_wc[r], ws = d->au_ws[r]; const int16_t *f = F[r];
            for (int m = 0; m < 8; m++) { A[m] += f[m] * wc; B[m] += f[m] * ws; }
        }
        if (kr == nr) for (int m = 0; m < 8; m++) { PA[m] = A[m]; PB[m] = B[m]; }
        for (int m = 0; m < 8; m++) {                                    // (A - jB) e^(-j m 9 w), Q8 (32-bit: 18 bits x Q13)
            const int32_t a = (A[m] - off * d->au_swc + 2048) >> 12, b = (B[m] - off * d->au_sws + 2048) >> 12, c = d->au_lc[m], q = d->au_ls[m];
            zr[m] = (a * c - b * q + 16) >> 5; zi[m] = (16 - a * q - b * c) >> 5;
        }
    }
    int rem = t0 + 9 * lv;                                               // lane lv's first slot in block bk
    const uint32_t th0 = d->au_f32 * (uint32_t)tg + aphg;
    int32_t sr = 0, si = 0; uint32_t th = th0;
    for (int m = lv; m < 8; m++, rem += 9) {
        if (m == mj && mj > 0) { au_seg(d, bk, sr, si, th); sr = si = 0; th = th0 + dap; }
        if (rem + 9 <= AAF_AU_SLOTS) { sr += zr[m]; si += zi[m]; continue; }
        if (rem < AAF_AU_SLOTS) {                                        // the block ends inside this burst, before its row kk
            const int32_t a = (PA[m] - off * d->au_pwc[kr] + 2048) >> 12, b = (PB[m] - off * d->au_pws[kr] + 2048) >> 12, c = d->au_lc[m], q = d->au_ls[m];
            const int32_t pr = (a * c - b * q + 16) >> 5, pi = (16 - a * q - b * c) >> 5;
            au_seg(d, bk, sr + pr, si + pi, th); sr = zr[m] - pr; si = zi[m] - pi;
        } else { au_seg(d, bk, sr, si, th); sr = zr[m]; si = zi[m]; }
        bk++; rem -= AAF_AU_SLOTS;
    }
    au_seg(d, bk, sr, si, th);
}
// single slots (the hole after a unit's last burst: the last rate held)
static void au_slots(aaf_t *d, int64_t n, int cnt, int v, uint32_t aph) {
    for (int i = 0; i < cnt; i++, n++) {
        int64_t b0 = n / AAF_AU_SLOTS; if (n < 0 && n % AAF_AU_SLOTS) b0--;
        au_lane(d, b0, (v - d->foffi) * 4096, 0, d->au_f32 * (uint32_t)n + aph);
    }
}
// A burst's rows' weights. Mode 59: the read gap's two slots out, the edges tapered (FAST.md "Sound in the fast
// decoder"). The pair stream's uniform grid has no gap: all nine alike (synthetic bars, 6.5 MHz, C/N 30: 9 dB with
// mode 59's weights, 21 dB with these; mode 59's own on the same bars 22 dB). AAF_AU_W / AAF_AU_WP: other weights.
static void au_weights(aaf_t *d) {
    double w[9] = {0.4, 0.9, 1, 1, 1, 0.9, 0.4, 0, 0};
    if (d->au_pairs) for (int r = 0; r < 9; r++) w[r] = 1;
    const char *e = getenv(d->au_pairs ? "AAF_AU_WP" : "AAF_AU_W"); if (e) sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", w, w + 1, w + 2, w + 3, w + 4, w + 5, w + 6, w + 7, w + 8);
    for (int r = 0; r < 9; r++) { const double a = 2 * M_PI * d->au_slot * r; d->au_wc[r] = (int16_t)lrint(4096.0 * w[r] * cos(a)); d->au_ws[r] = (int16_t)lrint(4096.0 * w[r] * sin(a)); }
    d->au_nr = 0; d->au_swc = d->au_sws = 0;
    for (int r = 0; r < 9; r++) { d->au_pwc[r] = d->au_swc; d->au_pws[r] = d->au_sws; d->au_swc += d->au_wc[r]; d->au_sws += d->au_ws[r]; if (d->au_wc[r] || d->au_ws[r]) d->au_nr = r + 1; }
    d->au_pwc[9] = d->au_swc; d->au_pws[9] = d->au_sws;   // (the weights' sums before each row: the level's part of a burst's first rows)
}
void aaf_set_audio(aaf_t *d, int khz, aaf_audio_fn fn, void *ctx) {
    sp_sync(d);
    d->au_on = 0; d->au_have = 0; d->au_qn = 0;
    if (khz <= 0 || !fn) { d->au_fn = NULL; d->au_slot = 0; return; }
    d->au_slot = khz * 1e3 / FS_SLOT; d->au_f32 = (uint32_t)llrint(d->au_slot * 4294967296.0);
    d->au_pairs = d->pf_live; au_weights(d);
    for (int m = 0; m < 8; m++) { const double a = 2 * M_PI * d->au_slot * 9 * m; d->au_lc[m] = (int32_t)lrint(8192.0 * cos(a)); d->au_ls[m] = (int32_t)lrint(8192.0 * sin(a)); }
    d->aph = (uint32_t)(int64_t)llrint(d->slip * d->au_slot * 4294967296.0);
    d->au_fn = fn; d->au_ctx = ctx; d->au_on = 1;
}
// the weak-signal stages and what goes with them, from the envelope of the antenna read now (once a unit)
static void wk_eval(aaf_t *d) {
    // the weak-signal stage of the rows (weak_row): 1 under 13 dB C/N by the envelope of the antenna read (off over
    // 14.5), 2 by the envelope's 0.262 (off under 0.244). AAF_WEAK: 0 never, 1 by the signal (default), 2 / 3 stage 1 / 2 always
    // (The antenna the radio reads now, not this unit's: the other one's figure is as old as its last units.
    // Live, 2026-12-10: after pit mode A still read 9 dB with the radio on B at 32, every unit the radio then
    // took from A switched the stage on for the rest of the field, and the strong picture came out filtered.)
    const int au = d->st.share_b > 0.5;
    const float r = d->rip_ok[au] ? d->rip[au] : 0.0f; int st = d->wk_sig;
    // (stage 2 from 0.229 on before, 0.204 off. Its filter takes the thin strokes with the noise: at 0.229 a flight controller's
    // text was read to 44 % instead of 71 % and the picture was further from the clean one, not nearer. The two cross at 0.25 - 0.26.)
    if (r > 0.262f) st = 2; else if (r > 0.158f) st = st == 2 && r > 0.244f ? 2 : 1; else if (r > 0.133f) st = st ? 1 : 0; else st = 0;
    d->wk_sig = st; d->wkv = st >= 1;                         // (wkv: the vertical sync by its broad pulses, line_begin; all slots out)
    // (AAF_WKC: weak_now - the weak signal's level rule, its search and its field pulse - on under 12 dB C/N by the
    // envelope as before, off again over 13: it had no hysteresis, and a signal hovering at 12 dB switched it unit by unit)
    if (!d->rip_ok[au]) d->wn_on = 0; else if (r > 0.178f) d->wn_on = 1; else if (r < 0.158f) d->wn_on = 0;
    d->wk_want = d->wk_mode == 1 ? st : d->wk_mode >= 2 ? d->wk_mode - 1 : 0;
    // the stronger noise filter over time (nr_row, the receiver's luma_720): the classic decoder's, which takes its
    // "strong table" while the weak-signal assist is on and the signal under 15 dB C/N (off again over 16).
    // (Capture card, pit mode, 11 dB C/N, both decoders on chain B at gain 77 / 78, 2026-12-11: without it the
    // fast picture's mean change against the median of five fields was 4.95 levels, the classic's 2.01.)
    if (r > 0.1259f) d->sig_wk = 1; else if (r < 0.1122f) d->sig_wk = 0;
    // (the colour gate's thresholds: the weak signal's under 12.5 dB C/N by the envelope, the strong one's again over
    // 13.5 - the classic decoder's v3_cg_weak, 11 and 12 dB of video SNR, which is 12.6 and 13.6 for the bench VTX)
    if (r > 0.1679f) d->cg_wkf = 1; else if (r < 0.1496f) d->cg_wkf = 0;
    d->nr_wk = d->wk_mode == 1 ? d->sig_wk : d->wk_mode >= 2;
    // (the click repair, demod_c: by the same test of the signal, the assist on or off - as the classic decoder's,
    // whose own menu setting, Click repair, switches it; AAF_CR: 0 never, 2 always)
    d->cr_on = d->cr_mode >= 2 || (d->cr_mode && (d->sig_wk || d->wk_mode >= 2 || (d->wk_mode && d->wf_cur)));
}
// One unit (reads raw, first read at pos0, bins; jumps jmp) and its change to the next (reads rawn, first read at
// pos0n): group by group the phases (of the group after: a step ahead), the slot rows, the slots in time order (where the tracker or single pixels
// want them), the tracker, the pixels.
HOT static void unit_run(aaf_t *d, const uint8_t *raw, const uint8_t *rawn, int ant, int antn, int64_t pos0, int64_t pos0n, const jump_t *jmp, int nj) {
    const int dl0 = (int)(pos0 % 125), dln = (int)(pos0n % 125); int sumc = 0;
    for (int i = 0; i < nj; i++) sumc += jmp[i].c;
    uint8_t ib[2][2 * U];
    if (d->inj_on) { inj_unit(d, raw, ib[0], pos0, jmp, nj); raw = ib[0]; if (rawn) { inj_unit(d, rawn, ib[1], pos0n, NULL, 0); rawn = ib[1]; } if (d->ph_done) phases_unit(d, raw, d->PBf, 0, NGRP, ant); }
    PM(3);
    if (!d->dm_init) {
        if (d->T1w != d->T1) { d->T1 = d->T1w; t1_tables(d); }
        const int64_t s0 = pos0 - OP; int64_t n = s0 / 168; if (s0 - 168 * n < 0) n--;
        d->fb_n = 0; d->fb_n0 = n; d->slip = (double)(s0 - 168 * n) / 168.0; d->sph = (uint32_t)(int64_t)llrint(d->slip * d->fsc_slot * 4294967296.0);
        d->aph = (uint32_t)(int64_t)llrint(d->slip * d->au_slot * 4294967296.0); d->au_have = 0;
        memset(d->sl, 0, sizeof d->sl); memset(d->e8c, 0, sizeof d->e8c); memset(d->hrow, 0, sizeof d->hrow); memset(d->uh, 0, sizeof d->uh); memset(d->vh, 0, sizeof d->vh);
        d->dm_init = 1; d->hol_hi = 0; memset(d->hol_hi4, 0, sizeof d->hol_hi4); d->locked = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->hr_n = 0; d->trk_at = 0;
    } else if (d->T1w != d->T1) retune(d);
    const int64_t Gu = pos0n - (pos0 + 168 * (int64_t)(U - 1 + NBUR - 1) + 14 * (int64_t)sumc);
    const int reset = Gu > GAP_OK(d->locked, d->vlock && !d->vprov) || Gu < (d->seam ? 300 : 336), Ge = reset ? 672 - 168 * d->seam : (int)Gu, nxh = d->seam ? (Ge - 336 + 84) / 168 - 2 : Ge > 672 + 84 ? (Ge - 672 + 84) / 168 : 0;
    fb_room(d, 2270 + nxh + 64);
    double tp = d->prof ? now_ns() : 0;
#define LAP(f) do { if (d->prof) { const double tn = now_ns(); d->st.f += tn - tp; tp = tn; } } while (0)
    if (!d->ph_done && !d->pn_ok) phases_k(d, raw, 0, d->P2[0], ant);
    int ji = 0, dg = dl0, jprev = 1, amp = 0;                  // dg: the phase of the group's first burst (no jumps)
    wk_eval(d);
    for (int g = 0; g < 32; g += 4) { const int I = (int8_t)raw[128 * g], Q = (int8_t)raw[128 * g + 1]; amp += I * I + Q * Q; }
#if defined(AAF_NEON) && !defined(AAF_DEBUG)
    const int fastu = !nj && !d->ref && !d->prof && !d->ph_done;
#endif
    for (int g = 0; g < NGRP; g++) {
#if defined(AAF_NEON) && !defined(AAF_DEBUG)
        if (fastu && g >= 1 && g < 30) { int dnx = dg + 96; dnx -= 125 & -(dnx >= 125); group_fast(d, raw, ant, g, dg, dnx); dg = dnx; continue; }
#endif
        const int b0 = g < 31 ? 8 * g : 244, lv = g < 31 ? 0 : 4;
        int16_t (*F)[8] = d->hrow[d->hcur], (*Fp)[8] = d->hrow[d->hcur ^ 1];
        const int16_t (*P)[8] = (const int16_t (*)[8])(d->ph_done ? d->PBf[g] : d->P2[g & 1]), (*Pn)[8] = (const int16_t (*)[8])(d->ph_done && g < 31 ? d->PBf[g + 1] : d->P2[(g + 1) & 1]);
        PM(1);
        if (g == 31) { phases_k(d, rawn, 0, d->P2[0], antn); d->pn_ok = 1; } else if (!d->ph_done) phases_k(d, raw, g + 1, d->P2[(g + 1) & 1], ant);
        LAP(ns_ang);
        PM(3);
        while (ji < nj && jmp[ji].b <= b0) ji++;
        const int jin = ji < nj && jmp[ji].b <= b0 + 7;          // a jump inside: the lanes' table rows are not in a row
        const int special = g == 31 || (ji < nj && jmp[ji].b <= b0 + 8);
        // the burst after the group's last: its first phase and step
        int p0n, a0n, dn, dnx = dg + 96; dnx -= 125 & -(dnx >= 125);
        if (g < 30) { p0n = Pn[0][0]; dn = nj ? d0_at(dl0, jmp, nj, b0 + 8) : dnx; a0n = st_a(Pn, 0, 0, d->T1, dn); }
        else if (g == 30) { p0n = Pn[0][4]; dn = nj ? d0_at(dl0, jmp, nj, 248) : dnx; a0n = st_a(Pn, 4, 0, d->T1, dn); }
        else { p0n = Pn[0][0]; dn = dln; a0n = st_a(Pn, 0, 0, d->T1, dn); }
        (void)jin;
#ifdef AAF_NEON
        if (!jin && !d->ref) demod_neon(d, P, NofD[nj ? d0_at(dl0, jmp, nj, b0) : dg], p0n, a0n, d->e8c, F); else
#endif
        { uint8_t nx[8]; for (int m = 0; m < 8; m++) nx[m] = NofD[d0_at(dl0, jmp, nj, b0 + m)]; demod_c(d, P, nx, p0n, a0n, d->e8c, F); }
        if (g < 30) dg = dnx; else { dg += 48; dg -= 125 & -(dg >= 125); }      // (the last group starts 4 bursts on)
        if (special) {
            PM(6);
            for (int j = ji; j < nj && jmp[j].b <= b0 + 8; j++) {
                const int m = jmp[j].b - 1 - b0; int pn = p0n; int an = a0n;
                if (m < 7) { pn = P[0][m + 1]; an = st_a(P, m + 1, 0, d->T1, d0_at(dl0, jmp, nj, b0 + m + 1)); }
                demod_fix(d, P, m, d0_at(dl0, jmp, nj, b0 + m), 336 + 14 * jmp[j].c, 0, pn, an, d->e8c, F);
            }
            if (g == 31 && d->seam) { if (Ge != 336 || ant != antn) demod_fix(d, P, 7, d0_at(dl0, jmp, nj, 251), Ge, ant != antn, p0n, a0n, d->e8c, F); }
            else if (g == 31) demod_fix(d, P, 7, d0_at(dl0, jmp, nj, 251), Ge, 1, p0n, a0n, d->e8c, F);
        }
        // out in time order: at a unit's ends and around jumps (single pixels), where the tracker looks (the next
        // line's start, the middle of the line before), and all of it while the lines are not sure
        PM(4);
        int16_t *fo = d->fb + d->fb_n; const int64_t tg = d->fb_n0 + d->fb_n - 9 * lv;     // the group's first slot (the lanes before lv are out already)
        if (!g) for (int r = 0; r < 9; r++) { Fp[r][6] = d->fb_n >= 18 ? fo[r - 18] : 0; Fp[r][7] = d->fb_n >= 9 ? fo[r - 9] : 0; }   // the 18 slots before the unit as the two bursts before its first
        if (!lv) {
            const int64_t T = d->trk_at;
            int want = !d->locked || !d->vlock || d->miss || d->wkv || !g || g == 30 || special || jprev || tg + 72 > T - 190 || (tg + 72 > T - 712 && tg < T - 616);
#ifdef AAF_DEBUG
            want = 1;
#endif
            if (want) {
#ifdef AAF_NEON
                if (!d->ref) rows_out_neon((const int16_t (*)[8])F, fo); else
#endif
                rows_out_c((const int16_t (*)[8])F, 0, fo);
            }
            d->fb_n += 72;
        } else {
            rows_out_c((const int16_t (*)[8])F, 4, fo); d->fb_n += 36;
            hole_note(d, nxh); hole_slots(d, nxh, F[8][7]);          // the hole: the empty slot's rate held
        }
        const uint32_t aphg = d->aph; uint32_t dap = 0;
        jprev = special;
#ifdef AAF_DEBUG
        fdump(d, tg + 9 * lv, fo, (int)(d->fb + d->fb_n - fo), nj);
#endif
        const double Sg = d->slip; const uint32_t sphg = d->sph; int mj = 0, keep = !lv; uint32_t dph = 0;
        if (special) {
            for (int j = ji; j < nj && jmp[j].b <= b0 + 8; j++) {
                const int m = jmp[j].b - 1 - b0;
                if (m < lv) continue;
                const uint32_t s0 = d->sph, a0 = d->aph; slip_add(d, tg + 9 * (m + 1), 14.0 * jmp[j].c / 168.0);
                if (!mj) mj = m + 1;
                dph += d->sph - s0; dap += d->aph - a0; keep = 0;
            }
            if (d->au_on) { au_group(d, (const int16_t (*)[8])F, tg, aphg, lv, mj, dap); if (lv) au_slots(d, tg + 72, 2 + nxh, F[8][7], d->aph); }
            if (g == 31) slip_add(d, tg + 72 + 2 + nxh, (double)(Ge - 672 - 168 * nxh) / 168.0);
        } else if (d->au_on) { au_group(d, (const int16_t (*)[8])F, tg, aphg, lv, 0, 0); if (lv) au_slots(d, tg + 72, 2 + nxh, F[8][7], d->aph); }
        LAP(ns_dem);
        if (d->fb_n0 + d->fb_n >= d->trk_at) { PM(8); trk_run(d); LAP(ns_trk); }
        if (d->ln_on) {
            if (d->ln_emit) { PM(9); luma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, (double)tg + Sg, lv, keep); LAP(ns_luma); }
            if (d->ln_cuse) { PM(10); chroma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, tg, Sg, sphg, lv, mj, dph, keep); LAP(ns_chroma); }
        }
        d->hcur ^= 1;
        PM(3);
    }
#undef LAP
    {   // carrier amplitude per antenna (8 reads)
        const double am = sqrt(amp / 8.0);
        if (ant) { d->st.amp_b += 0.05 * (am - d->st.amp_b); d->st.units_b++; } else d->st.amp_a += 0.05 * (am - d->st.amp_a);
        d->st.share_b += 0.02 * ((double)ant - d->st.share_b);                 // (which antenna the radio reads now: the last 7 ms)
    }
    d->ph_done = 0;
    if (reset) d->dm_init = 0;
    if (d->au_qn) au_flush(d);
    PM(0);
}
// A unit's place in time (the jumps inside it, the next unit's first read), then the unit itself. un / raw: the unit,
// nx / rawn: the one after.
// The receiver switched off: stretches of reads with next to no signal. The radio's measurement step, where it
// restarts, switches the receiver off for about 25 us and 12 us with a few us between (the engine keeps the step
// from restarting, or parks the restart in the vertical blanking: it has to hear of each). One read in 256 is
// looked at; around a dark one, every 8th. A dark stretch of 8 us or more counts as a hole unless one began in the
// 120 us before it (the same hole's second stretch), or it lies in the vertical interval and is under 30 us: with a
// dark picture the broad pulses sit on the receiver's notch at its LO and read as weak as a hole, 27 us each.
static void hole_run(aaf_t *d, double start, int len) {
    d->hl_runs++;
    const double us = (double)len * (271.8 / 4032.0);
    if (us < 8.0) return;
    int valid = 0, vint = 0; float fl = 0;
    if (FS(vlock) && FS(lt_flr) >= 0 && FS(L) > 100) {
        const int base = FS(pal) ? 312 : 262; double p = (double)FS(lt_flr) + (start - FS(lt_ls)) / FS(L);
        while (p >= base + 0.5) p -= base + 0.5;
        while (p < 0) p += base + 0.5;
        vint = p >= 1.5 && p < 7.5; fl = (float)(p + FL_OFF); valid = 1;
    }
    if (start - d->hl_last < 2000.0 && start >= d->hl_last) { d->hl_last = start; return; }
    if (vint && us < 30.0) return;
    d->hl_last = start;
    __atomic_add_fetch(&d->pub_seq, 1, __ATOMIC_SEQ_CST);
    d->hl_n++; d->hl_fl = fl; d->hl_valid = valid; d->hl_pos = start;
    __atomic_add_fetch(&d->pub_seq, 1, __ATOMIC_SEQ_CST);
    d->st.holes = (uint64_t)d->hl_n;
}
// The fade hold (the menu's Fade hold; the classic decoder's rule, ardsp.c: a stream frame whose carrier is 6 dB and
// more under its running level and whose own C/N is under 8 dB gives no samples, for at most the hold time in a
// row: the picture keeps the field before there and the line timing coasts). Here by eighths of a unit (252 reads, 17
// us, a quarter of a line: the carrier falls within 36 bursts, and by quarters the line it fell in kept a dark end):
// the power of 32 of its reads (8 in every 64) and its spread. FM has a constant envelope: the
// power's spread over its mean is 0.05 to 0.31 on a strong signal (99.9 % of the quarters; recordings live5, dots1,
// divdyn_p1, by quarter units), 0.8 and more on noise (pit1, ns), 0.5 at 8 dB of C/N. An eighth with a spread over
// 0.5 and a power under a quarter of the running level is a fade; the level follows the eighths that are not noise,
// as the classic's does (0.002 a frame). Why it is wanted with a strong signal too: the radio changes antenna when the
// one in use falls, and takes one to two units over it - two to three lines of nothing at each change (the antenna
// test of 2026-12-11: a dark dashed row at every change, where the classic showed none).
static void fade_scan(aaf_t *d, const uint8_t *raw, int ant, int64_t pos0) {
    const int zi = d->dcq[ant][0] / 256, zq = d->dcq[ant][1] / 256;
    // (How far under the running level a stretch has to be. A quarter (6 dB) alone takes a strong signal's multipath
    // dips, which still decode clean, for fades. As the classic decoder's rule: a stretch is a fade only where its
    // own C/N is under FD_CN dB, the antenna's C/N by the envelope (rip: C/N = 1 / (2 rip^2)) less its dip: power
    // under 10^(FD_CN / 10) x 2 rip^2 of the level, and never over a quarter. Without a C/N figure: a quarter.)
    enum { FD_CN = 8 };
    const float fd_cnk = 6.3095734f;                             // (10^(FD_CN / 10))
    float kq = 0.25f;
    if (d->rip_ok[ant] && d->rip[ant] > 0.0f) { const float k = fd_cnk * 2.0f * d->rip[ant] * d->rip[ant]; if (k < kq) kq = k; }
    // (the weak signal's helps - click repair, the stronger noise filter, the median along the row - went by the antenna's
    // C/N over many units. A dip of a few lines on a strong signal got none of them and stood in the picture as a stripe of dots.
    // The power of an eighth against the noise's says it at once: rows and units under wf_k are helped, and only those. The noise's
    // power, not the fades' running level fd_ref: that one follows over 0.14 s and starts at the first reads' level, before the gain
    // has settled. A steady signal then passed for a dip for half a second and more, and its clean picture was filtered. And always 4 dB
    // and more under the signal's own level: one that is weak all the time is no dip, and has the helps already. Not in the first
    // 0.3 s: the gain settles, and so do these figures.)
    enum { WF_WAIT = 2200 };                                     // (units)
    d->wf_cur = d->wf_nxt; d->wf_nxt = 0; if (d->wf_u < WF_WAIT) d->wf_u++;
    float wk = d->wf_u < WF_WAIT ? 0 : d->wf_k * d->wf_no[ant];
    if (wk > 0.4f * d->wf_lv[ant]) wk = 0.4f * d->wf_lv[ant];
    for (int j = 0; j < 8; j++) {
        uint32_t s1 = 0; uint64_t s2 = 0;
#ifdef AAF_NEON
        if (!d->ref) {
            const int16x8_t zz = vreinterpretq_s16_u32(vdupq_n_u32((uint32_t)(uint16_t)zi | (uint32_t)(uint16_t)zq << 16));
            uint32x4_t a1 = vdupq_n_u32(0); uint64x2_t a2 = vdupq_n_u64(0);
            for (int v = 0; v < 32; v += 8) {
                const int8x16_t x = vld1q_s8((const int8_t *)raw + 2 * (252 * j + 8 * v));
                const int16x8_t lo = vsubq_s16(vmovl_s8(vget_low_s8(x)), zz), hi = vsubq_s16(vmovl_high_s8(x), zz);
                const uint32x4_t e0 = vreinterpretq_u32_s32(vpaddq_s32(vmull_s16(vget_low_s16(lo), vget_low_s16(lo)), vmull_high_s16(lo, lo)));
                const uint32x4_t e1 = vreinterpretq_u32_s32(vpaddq_s32(vmull_s16(vget_low_s16(hi), vget_low_s16(hi)), vmull_high_s16(hi, hi)));
                a1 = vaddq_u32(a1, vaddq_u32(e0, e1));
                a2 = vmlal_u32(a2, vget_low_u32(e0), vget_low_u32(e0)); a2 = vmlal_high_u32(a2, e0, e0);
                a2 = vmlal_u32(a2, vget_low_u32(e1), vget_low_u32(e1)); a2 = vmlal_high_u32(a2, e1, e1);
            }
            s1 = vaddvq_u32(a1); s2 = vaddvq_u64(a2);
        } else
#endif
        for (int v = 0; v < 32; v += 8) for (int i = 0; i < 8; i++) {
            const int q = 252 * j + 8 * v + i, a = (int8_t)raw[2 * q] - zi, b = (int8_t)raw[2 * q + 1] - zq;
            const uint32_t e = (uint32_t)(a * a + b * b); s1 += e; s2 += (uint64_t)e * e;
        }
        const float m = (float)s1 * (1.0f / 32.0f);
        // (spread over mean above 0.5 - or next to nothing there at all: reads of 0 and 1 have no spread to speak of,
        // and in pit mode, before the gain is up, that is all there is. Taken for a clean signal the level followed
        // it down and the hold ended after 0.4 s, live 2026-12-11.)
        const int bad = 32.0 * (double)s2 > 1.25 * (double)s1 * (double)s1 || m < 4.0f || m < 0.01f * d->fd_ref;
        if (d->fd_ref <= 0) d->fd_ref = m;
        if (m < wk) {
            const double a0 = (double)pos0 / 168.0 + (double)SLq[252 * j] - 3.0, a1 = (double)pos0 / 168.0 + (double)SLq[252 * j + 251] + 4.0;
            d->wf_nxt = 1;
            if (a0 <= d->wf_s1 + 40.0) d->wf_s1 = a1; else { d->wf_q0 = d->wf_s0; d->wf_q1 = d->wf_s1; d->wf_s0 = a0; d->wf_s1 = a1; }
        }
        // (One fade - fd_ep, its time from the first low stretch on, short recoveries of under 50 ms included - is
        // held for the hold time and no longer. A signal that drops and stays down, as pit mode at 10 dB C/N or a
        // quad gone behind something, is then the level there is: the reference starts afresh from it. Before, a
        // weak carrier whose stretches passed as clean every now and then began a new fade each time, with it the
        // rows kept from the tracker and the gain control told "a fade" for as long as it lasted: the gain stayed
        // 21 counts under what the signal needed, 5 s without a picture where the classic showed the weak one after
        // 2, NTSC sweep 2026-12-11.)
        const int low = bad && d->fd_good >= 2000 && m < kq * d->fd_ref;
        if (d->fd_ep > 0 || low) {
            d->fd_ep += 17.0; d->fd_cool = low ? 0 : d->fd_cool + 1;
            if (d->fd_cool >= 3000) d->fd_ep = 0;
            else if (d->fd_ep > 1000.0 * (d->hold_ms > 250 ? d->hold_ms : 250)) { d->fd_ep = 0; d->fd_us = 0; d->fd_ref = m; d->fd_good = 0; }
        }
        if (low && d->fd_good >= 2000) {
            if (d->fd_us <= 0) d->fd_t0 = (double)pos0 / 168.0 + (double)SLq[252 * j];
            d->fd_us += 17.0;
            if (d->fd_us <= 1000.0 * d->hold_ms) {
                const double a0 = (double)pos0 / 168.0 + (double)SLq[252 * j] - 3.0, a1 = (double)pos0 / 168.0 + (double)SLq[252 * j + 251] + 4.0;
                if (d->fd_on && a0 <= d->fd_s1 + 40.0) d->fd_s1 = a1;
                else { d->fd_q0 = d->fd_s0; d->fd_q1 = d->fd_s1; d->fd_s0 = a0; d->fd_s1 = a1; d->fd_on = 1; }
            }
        } else {
            d->fd_us = 0;
            if (!bad) { d->fd_ref += 0.000125f * (m - d->fd_ref); if (d->fd_good < 1000000) d->fd_good++; }
        }
    }
}
static void hole_scan(aaf_t *d, const uint8_t *raw, int ant, int64_t pos0) {
    const float m = d->envm[ant];
    if (!(m > 8.0f)) { if (d->hl_open) { hole_run(d, d->hl_start, d->hl_len); d->hl_open = 0; } return; }
    const int thr = (int)(0.3f * m), zi = d->dcq[ant][0] / 256, zq = d->dcq[ant][1] / 256;
#define DARK(q_) (abs((int8_t)raw[2 * (q_)] - zi) + abs((int8_t)raw[2 * (q_) + 1] - zq) < thr)
    int q = 0;
    if (d->hl_open) {                                            // (a stretch that reached the end of the unit before)
        while (q < U && DARK(q)) q += 8;
        d->hl_len += q;
        if (q < U) { hole_run(d, d->hl_start, d->hl_len); d->hl_open = 0; }
        else return;
    }
    for (q = ((q + 255) & ~255) | 128; q < U; q += 256) {     // (a probe every 17 us: the 25 us stretch cannot fall between two)
        if (!DARK(q)) continue;
        int a = q, b = q + 8;
        while (a >= 8 && a > q - 256 && DARK(a - 8)) a -= 8;
        while (b < U && DARK(b)) b += 8;
        if (b >= U) { d->hl_open = 1; d->hl_start = (double)(pos0 + 168 * (int64_t)SLq[a]) / 168.0; d->hl_len = U - a; return; }
        hole_run(d, (double)(pos0 + 168 * (int64_t)SLq[a]) / 168.0, b - a);
        q = (((b + 255) & ~255) | 128) - 256;
    }
#undef DARK
}
// The read phase's drift (below, after the check every CHECK units) comes a bin at a time, one way, at a steady
// spacing: on the bench box 3584 units between steps, every time (recordings spark1 - 3). Each bin the phase moves,
// by a check or the pair's acquisition, is noted here; two the same way give the spacing, and the tail is then looked
// at only within a 32nd of it (and 16 units) either side of where the next is due, 7 % of the units there. A step
// found elsewhere, or none where it was due, and the tail is looked at everywhere until the next two; a move of more
// than a bin (a phase taken afresh) starts over.
#define DR_IDLE 16384u                                   // (units, 2.2 s: with no spacing known and no step for so long, every 4th look)
static void drift_seen(aaf_t *d, int dv) {
    const uint32_t since = d->ucount - d->dr_last;
    if (dv == d->dr_dir && since >= 32) {
        const int P = d->dr_P;
        d->dr_P = P && (int)since <= P + P / 32 + 16 && (int)since >= P - P / 32 - 16 ? (3 * P + (int)since + 2) / 4 : (int)since;
    } else d->dr_P = 0;
    d->dr_dir = dv; d->dr_last = d->ucount;
}
static void drift_moved(aaf_t *d, int sh) {             // (the phase taken afresh, sh bins on: a bin is a drift step, more starts over)
    if (abs(sh) == 1) drift_seen(d, sh);
    else if (sh) { d->dr_dir = d->dr_P = 0; d->dr_last = d->ucount; }
}
static int drift_due(aaf_t *d) {
    if (d->drift <= 0) return 0;
    const uint32_t since = d->ucount - d->dr_last;
    if (d->dr_P) {
        const int W = d->dr_P / 32 + 16;
        if ((int)since <= d->dr_P + W) return (int)since >= d->dr_P - W && d->ucount % d->drift == 0;
        d->dr_P = 0;                                     // (none where it was due: look everywhere again)
    }
    return d->ucount % (since > DR_IDLE ? 4 * d->drift : d->drift) == 0;
}

#include "aaf_split.inc"
HOT static void process_unit(aaf_t *d, const struct unit *un, const struct unit *nx, const uint8_t *raw, const uint8_t *rawn, const struct unit *n2) {
    int have_ev = 0;
    const double t0 = d->prof ? now_ns() : 0;
    PM(2);
    // (the steps' evidence, where a unit needs it: from all its phases, in read order)
#define EV() do { if (!have_ev) { if (!d->ph_done) { phases_unit(d, raw, d->PBf, 0, NGRP, un->ant); d->ph_done = 1; } pb_an(d, d->PBf); tl_evidence(d); have_ev = 1; } } while (0)
    // Without a line lock nothing is drawn: the steps are counted, not placed, and the reads' phase is not followed
    // (the searches for them cost as much as the decoding, and on noise they find nothing). The phase is taken afresh
    // in the first unit with a lock.
    const int live = FS(locked) && !FS(fast);                      // (a lock counts once 40 of its sync pulses were found: noise makes locks too, and they cost)
    d->iset = d->imode ? 1 + (FS(pal) != 0) : 0;
    if (d->tl_v < 0) {                                           // (a stream's first unit)
        EV(); d->tl_v = tl_acquire(d, NULL); d->st.tl_acq++;
        d->pos0 += (d->tl_v - (int)(d->pos0 % 125) + 125) % 125; drift_moved(d, 2);
    } else if (live && d->tl_stale) {
        EV(); const int v = tl_acquire(d, NULL); d->st.tl_acq++;
        int sh = (v - d->tl_v + 125) % 125; if (sh > 62) sh -= 125;
        if (sh) { d->pos0 += sh; d->tl_v = (int)(d->pos0 % 125); slip_front(d, sh); drift_moved(d, sh); }
    }
    d->tl_stale = !live;
    const int gap = !(nx->seq == un->seq + (un->idx ? 1u : 0u) && nx->idx == (un->idx ^ 1));
    int C = gap ? NOSTAMP : stamp_C(d, un, nx); int known = C != NOSTAMP, tailk = 0;
    // (AAF_JOIN: a step back and, a unit later, a stretch. Taken off the stretch, as below, the unit between them was a step
    // off its place from end to end: 30 to 40 dashes. Its first bursts say whether the step back was one.)
    if (d->join && known && live && C > 0 && d->tl_pend < 0 && d->tl_pend >= -4) {
        EV();
        const int k = -d->tl_pend, dN = 500 - 14 * k; int ph = d->tl_v; int64_t gain = 0;
        for (int b = 0; b < 20; b++) { int32_t a, m; bcosts(d, b, ph, 1, &a); bcosts(d, b, (ph + dN) % 125, 1, &m); gain += a - m; ph += 12; ph -= 125 & -(ph >= 125); }
        if (gain > LAM) { d->tl_pend = 0; d->st.tl_early++; d->pos0 -= 14 * (int64_t)k; d->tl_v = (int)(d->pos0 % 125); slip_front(d, -14.0 * k); }
    }
    if (known) { C += d->tl_pend; d->tl_pend = 0; if (C < 0) { d->tl_pend = C; C = 0; } } else d->st.tl_nostamp++;
    // A count under zero: the reads came a step early. Until 2026-12-11 that was kept for the next stretch to take
    // it off, as if the stamp had been read a cycle out - and with the gain being written (the automatic gain on a
    // changing signal; the antenna test of that day, recordings dd/r1, r3, r9: one in 14 s) the reads did come a step
    // early and stayed so for 11 to 18 units, until the radio stretched again: a band of 23 to 38 rows of dashes,
    // every read a step off its place. The unit's own signal says whether it did: every burst's fit at the phase
    // it has and at the one that many steps back, the best burst for the change between them; the early phase
    // better by a jump's price from some burst on, the step is put at the unit's start if that burst is in its
    // first half, else at its end (a step back inside a unit is not among the search's places). Not seen in this
    // unit - noise, or a stamp a cycle out after all - it is asked again in the next, and a stretch takes it off as before.
    int early = 0;
    if (known && live && d->early && C == 0 && d->tl_pend < 0 && d->tl_pend >= -4) {
        EV();
        const int k = -d->tl_pend, dN = 500 - 14 * k; int32_t c0[NBUR], cN[NBUR]; int ph = d->tl_v; int64_t tot0 = 0;
        for (int b = 0; b < NBUR; b++) { bcosts(d, b, ph, 1, &c0[b]); bcosts(d, b, (ph + dN) % 125, 1, &cN[b]); tot0 += c0[b]; ph += 12; ph -= 125 & -(ph >= 125); }
        int64_t run = tot0, best = tot0; int bs = NBUR;
        for (int b = NBUR - 1; b >= 0; b--) { run += cN[b] - c0[b]; if (run < best) { best = run; bs = b; } }
#ifdef AAF_DEBUG
        if (getenv("AAF_TLSTAT")) fprintf(stderr, "early u %lld k %d tot0 %lld best %lld at burst %d\n", (long long)d->ucount, k, (long long)tot0, (long long)best, bs);
#endif
        if (best + LAM < tot0) {
            d->tl_pend = 0; d->st.tl_early++;
            if (bs <= NBUR / 2) { d->pos0 -= 14 * (int64_t)k; d->tl_v = (int)(d->pos0 % 125); slip_front(d, -14.0 * k); }
            else early = k;
        }
    }
    // A stream whose units carry no stamp at all (the antenna held, the request's patterns 4 and 5: the radio stamps
    // a unit only where it picks the antenna itself). Two units in a row without one, that is: a single unit without
    // a stamp among stamped ones keeps the free search (the count from the tail there: worst field's speckle 6.1 for
    // 4.7 on recording dots1, 8.8 for 4.8 on live5), unless a quarter of the last 64 units had none: for 20 to 200 ms
    // after AUTO is asked for again the radio stamps one unit in eight (antsw2), and a free search and a new start for
    // each of those is more than real time (the receiver fell behind and lost frames: antsw1, 759 missing). Its stretches are there all the same - 2 steps in every frame
    // at one place, a step here and there (recordings antA, antB, 2026-12-11) - and nothing counts them. Until that
    // day each such unit was searched with every count open and the next unit's phase taken from all 125: 690 to 760
    // us a frame on the box, more than a frame lasts, the reader fell behind, the radio dropped two reads in three and
    // the picture with the menu's Antenna A or B was a third of one. What the stamps would say is in the unit's
    // tail: its last 32 bursts (their evidence alone is worked out: tl_evidence_tail) fit the phase the unit began with, or one that many steps on. That count stands in
    // for the stamps' (the search then places it, as it does theirs); a count the tail does not make out by a jump's
    // price is none, and what it misses the next unit's tail sees.
    d->ns_hist = d->ns_hist << 1 | (un->r >= U);
    // One unit without a stamp among stamped ones: about ten a second on every stream (the radio is busy with
    // something else for a moment), and its stretch then is whatever that took - 2 steps on a quiet radio, 6 to 14
    // while the gain is being written (the automatic gain on a changing signal; the antenna test of 2026-12-11:
    // divdyn_p1 .. p3). The search with every count open found some of it and the next unit's phase hid the rest
    // within a native sample: a row with a dashed line, up to ten a second, where the classic decoder, which waits
    // for the next frame anyway, showed none. The stamps on either side count the two units' stretch together:
    // the first is searched for up to that much (the wider search: 24 steps), the second for what is left, a
    // stretch at the unit change among its places, and where the next stamped unit begins is the stamps' again.
    // n2: the unit after nx, where the caller has it (aaf_frame).
    // Where the caller could not wait for n2 (a field's last lines and first two: the unit held a frame would hold
    // the field up, aaf_frame) the first unit is searched without the stamps' total, up to the search's 24 steps
    // and no phase taken from the next unit; what it found is taken off the total when the second unit is placed,
    // n2 being its nx then. (Until 2026-12-11 those went the old way, every count open and the next unit's phase
    // from its own signal: recording dd/r3, an unstamped unit at line 306, the phase taken on a unit with a
    // stretch in it and the next 16 units a step out - 11 rows of dashes under the top of the next field.)
    int pair1 = 0, pair2 = 0, pT = 0, late = 0;
    const int prr = d->pr_on ? d->pr_rest : -1; d->pr_on = 0;
    const int prl = d->prl_on; d->prl_on = 0;
    if (!known && !gap && live && d->pair && __builtin_popcountll(d->ns_hist) < 16) {
        if (un->r < U && nx->r >= U && n2 && n2->r < U && n2->seq == nx->seq + (nx->idx ? 1u : 0u) && n2->idx == (nx->idx ^ 1)) {
            pT = stamp_C2(d, un, n2);
            if (pT != NOSTAMP && pT <= 3000) { pair1 = 1; pT += d->tl_pend; d->tl_pend = 0; if (pT < 0) { d->tl_pend = pT; pT = 0; } d->st.tl_pair++; }
        // (a steady picture only, as where the unit is held: on a weak one the search without a total counts noise -
        // recording same_a, the lock lost 68 times for 57 - and the phase from the next unit's own signal is what holds it)
        } else if (un->r < U && nx->r >= U && !n2 && d->pair > 1 && FS(vlock) && !FS(vprov) && !d->wkv) { pair1 = late = 1; pT = PMAX; d->st.tl_pair++; }
        else if (un->r >= U && nx->r < U && prr >= 0) { C = prr; known = 1; pair2 = 1; }
        else if (un->r >= U && nx->r < U && prl && nx->seq == d->prl_un.seq + 1 && nx->idx == d->prl_un.idx) {
            const int T = stamp_C2(d, &d->prl_un, nx);
            if (T != NOSTAMP && T <= 3000) { C = T - d->prl_found + d->tl_pend; d->tl_pend = 0; if (C < 0) { d->tl_pend = C; C = 0; } known = 1; pair2 = 1; }
        }
    }
    if (!known && !pair1 && !gap && live && d->ns_tail && ((un->r >= U && nx->r >= U) || __builtin_popcountll(d->ns_hist) >= 16)) {
        if (!have_ev) { if (!d->ph_done) phases_unit(d, raw, d->PBf, 27, NGRP, un->ant); tl_evidence_tail(d, d->PBf); }   // (the whole unit's, EV, only where there is something to place)
        // (the candidates: 0 to 6 steps on, and 1 and 2 steps back - a count too many before, by a tail that was half
        // one thing and half the other. 8 and 7 steps on are those two but for a bin, a native sample being 125)
        static const int off[9] = {0, 14, 28, 42, 56, 70, 84, 97, 111};
        int32_t tcst[9] = {0}, cb[7], c1; const int ph0 = (d->tl_v + 12 * (NBUR - TAILB)) % 125; int ph = ph0, K = 0;
        for (int b = NBUR - TAILB; b < NBUR; b++) {
            bcosts(d, b, ph, 7, cb); for (int k = 0; k < 7; k++) tcst[k] += cb[k];
            bcosts(d, b, (ph + 97) % 125, 1, &c1); tcst[7] += c1; bcosts(d, b, (ph + 111) % 125, 1, &c1); tcst[8] += c1;
            ph += 12; ph -= 125 & -(ph >= 125);
        }
        for (int k = 1; k < 9; k++) if (tcst[k] < tcst[K]) K = k;
        if (K && tcst[K] + LAM > tcst[0]) K = 0;
        // (and the bins: with the stamps a search over all 125 phases set the phase right whenever a unit had none;
        // here the slow drift of the two clocks and a bin left by the above are followed at the tail, a bin or two
        // at a time, where the tail says so by an eighth of what the whole unit's check asks)
        int fine = 0; int32_t fb_ = tcst[K];
        for (int f = -2; f <= 2; f++) {
            if (!f) continue;
            const int32_t c = costs(d, NBUR - TAILB, TAILB, (ph0 + off[K] + f + 125) % 125);
            if (c + 40 < fb_) { fb_ = c; fine = f; }
        }
        const int dv = (K == 7 ? -28 : K == 8 ? -14 : 0) + fine;
        if (dv) { d->pos0 += dv; d->tl_v = (int)(d->pos0 % 125); slip_front(d, dv); if (fine) d->st.tl_drift++; if (K >= 7) d->st.tl_slip++; }
        C = K >= 7 ? 0 : K; known = 1; tailk = 1;
    }
    // (AAF_JOIN: after a unit without a stamp or a long stretch the next one's start can be steps off, and stayed so until
    // the check's turn, up to 63 units on: 265 dashes in one field. There the check comes with the next unit it can.)
    if (d->join && (!known || C >= 8)) d->chk_soon = 1;
    const int soon = d->chk_soon && live && known && C == 0 && !d->tl_carry; if (soon) d->chk_soon = 0;
    if (live && known && C == 0 && !d->tl_carry && (soon || (d->ucount % CHECK) == CHECK - 1)) {
        // the phase against its neighbours (a slow drift of the two clocks) and against a jump missed or made up
        static const int cand[9] = {0, -1, 1, -2, 2, -14, 14, -28, 28};
        EV(); int bc = 0, bi = 0, c0 = 0, dv = 0;
        for (int i = 0; i < 9; i++) { const int c = tl_cost(d, d->tl_v + cand[i]); if (!i) c0 = bc = c; else if (c < bc) { bc = c; bi = i; } }
        if (bi && bc + (bi < 5 ? 300 : 3000) < c0) {
            dv = bi < 5 ? (cand[bi] > 0 ? 1 : -1) : cand[bi];
            if (bi < 5) { d->st.tl_drift++; drift_seen(d, dv); } else d->st.tl_slip++;
        } else if (c0 > 2015 * 100 && (d->ucount / CHECK) % 16 == 15) {   // (nothing fits: is there a better phase at all?)
            int ca; const int va = tl_acquire(d, &ca);
            if (ca + 6000 < c0) { dv = (va - d->tl_v + 125) % 125; if (dv > 62) dv -= 125; d->st.tl_slip++; }
        }
        if (dv) {                                                // (the reads, and the slots with them, lie dv bins later)
            d->pos0 += dv; d->tl_v = (int)(d->pos0 % 125);
            slip_front(d, dv);
        }
    }
    // The two clocks drift against each other steadily, one way: on the bench box (VRX Pro, 2026-12-15) the reads came a
    // bin (1/7 cycle) earlier every 3584 units, 0.4875 s. The check above sees it only at its next turn, up to 63
    // units (8.6 ms, 135 lines) later; until then every read within a bin of a native sample's edge has the other
    // length of step (1 for 2, 2 for 3), its step is taken a whole turn off, and the picture has a white dash of
    // 6 - 7 pixels there: 60 - 70 of them over half a field, twice a second (recordings spark1, spark2: 66 and 72 in
    // one field, 0 - 2 in the others; units 3526 - 3583 and 7109 - 7167 a bin out). So every other unit (AAF_DRIFT)
    // has the bin either side looked at on its tail (the stretch count's tail evidence, an eighth of the whole check's
    // price, and its 40 for the 300). The tail alone is too noisy to move the phase (its +-1 differences spread over
    // -400 .. +850 on a still picture, a bin out -250 .. -500; the whole unit's +1000 .. +4500 against -1800 .. -4200):
    // where it asks (one unit in six), the whole unit's evidence decides, as the check above. The drift is then a unit
    // or two out at most: spark2's worst field 72 -> 3 dashes, its mean 2.0 -> 0.32 a field (spark1: 12 -> 3,
    // 0.53 -> 0.24). Looked at everywhere its price on the box was 86 -> 96 us a frame (every unit: 104 and no
    // better; every fourth: 92, but the worst field 12); where the next step is due (drift_due), 86 -> 87 (long1,
    // 6.5 s: 3144 tails looked at for 21 987, the same picture).
    else if (live && FS(vlock) && known && C == 0 && !d->tl_carry && drift_due(d)) {   // (only with a vertical lock: without one the tail's evidence is noise's, and pit mode coming back took 1.8 s longer - pit1: 18 -> 50 locks lost)
        d->st.tl_drscr++;
        if (!have_ev) { if (!d->ph_done) phases_unit(d, raw, d->PBf, 27, NGRP, un->ant); tl_evidence_tail(d, d->PBf); }
        int32_t tc[3]; cost3(d, NBUR - TAILB, TAILB, (d->tl_v + 12 * (NBUR - TAILB)) % 125, tc);
        int dv = 0;
        if (tc[0] + 40 < tc[1] || tc[2] + 40 < tc[1]) {
            EV(); d->st.tl_drchk++;
            int32_t c3[3]; cost3(d, 0, NBUR, d->tl_v, c3); const int c0 = c3[1], cm = c3[0], cp = c3[2];   // (all three less the same ev_lo)
            dv = cm + 300 < c0 && cm <= cp ? -1 : cp + 300 < c0 && cp < cm ? 1 : 0;
        }
        if (dv) {
            d->pos0 += dv; d->tl_v = (int)(d->pos0 % 125); d->st.tl_drift++; drift_seen(d, dv);
            slip_front(d, dv);
        }
    }
    // The stamps count the stretch from one unit's stamped read (r, a few bursts in) to the next unit's. What the
    // search does not find in this unit lies after its last burst: at the unit change, or in the next unit's
    // bursts before its stamped read - there, right before that read, in every case looked at (2026-12-10, recording
    // RO1: until then it was all put at the unit change, and the next unit's first three to five bursts came out with
    // their reads' places off by the whole stretch: a row of black and white dots 24 - 40 pixels long, in one unit in
    // five of that recording). So it is carried over, and the unit it lies in says where: the place among its bursts
    // up to the stamped one, or the unit change, that its steps' evidence fits best.
    int fjb = -1, fjc = 0;
    if (d->tl_carry > 0) {
        const int c = d->tl_carry, hb = un->r < U ? un->r / 8 : 0; int at = 0;
        if (live && hb >= 1 && hb < NBUR - 2) {
            EV();
            int32_t c0[40], c1[40]; const int n = hb + 2 > 40 ? 40 : hb + 2; int ph = d->tl_v;
            for (int b = 0; b < n; b++) { bcosts(d, b, ph, 1, &c0[b]); bcosts(d, b, (ph + 14 * c) % 125, 1, &c1[b]); ph += 12; ph -= 125 & -(ph >= 125); }
            int64_t cur = 0, best; for (int b = 0; b < n; b++) cur += c1[b];
            best = cur - (d->join ? SURE : 0); at = 0;            // (at: the first burst after the jump; 0: the unit change)
            for (int b = 1; b <= hb && b < n; b++) { cur += c0[b - 1] - c1[b - 1]; if (cur <= best) { best = cur; at = b; } }
        }
        if (at) { fjb = at; fjc = c; d->st.tl_head++; }
        else { d->pos0 += 14 * (int64_t)c; d->tl_v = (int)(d->pos0 % 125); slip_front(d, 14.0 * c); }
        d->tl_carry = 0;
    }
    jump_t jmp[2 * PMAX + 4]; int nj = 0, rest = 0, sumc = 0;
    if (!live) rest = known ? C : 0;
    else if (pair1 || (pair2 && C > 0)) {
        int32_t tc0; int s0 = 0; EV(); nj = tl_place2(d, d->tl_v, 0, pair1 ? pT : C, pair2, pair2, fjb, fjc, jmp, &rest, &tc0, &s0); d->st.tl_dp++;
        // (a stretch of more than the search's 24 steps - 74 and 80 in the two cases seen, the stamped read 8 reads
        // earlier after them: recordings divdyn_p2, p3 - lies at a unit change, a unit holding 24 at most: after
        // the second unit, what is left, or before it, if the unit fits better that many steps on)
        if (pair2 && C > PMAX) {
            jump_t j2[2 * PMAX + 4]; int r2, s2; int32_t tc1; const int n2 = tl_place2(d, d->tl_v, C - PMAX, C, 1, 1, fjb, fjc, j2, &r2, &tc1, &s2); d->st.tl_dp++;
            if (tc1 < tc0 + LAM) { nj = n2; for (int i = 0; i < n2; i++) jmp[i] = j2[i]; rest = r2; s0 = s2; tc0 = tc1; }
        }
        if (s0) { d->pos0 += 14 * (int64_t)s0; d->tl_v = (int)(d->pos0 % 125); slip_front(d, 14.0 * s0); }
        if (late) { d->prl_on = 1; d->prl_un = *un; d->prl_found = PMAX - rest; rest = 0; }
        else if (pair1) { d->pr_on = 1; d->pr_rest = rest; rest = 0; }
#ifdef AAF_DEBUG
        if (getenv("AAF_TLSTAT")) { fprintf(stderr, "pair%d%s u %lld T %d s0 %d nj %d rest %d cost %d :", pair1 ? 1 : 2, late ? "late" : "", (long long)d->ucount, pair1 ? pT : C, s0, nj, late ? d->prl_found : pair1 ? d->pr_rest : rest, tc0); for (int i = 0; i < nj; i++) fprintf(stderr, " %d/%d", jmp[i].b, jmp[i].c); fprintf(stderr, "\n"); }
#endif
    } else if (!known || C > 0) {
        int32_t tc0; EV(); nj = tl_place(d, d->tl_v, known ? C : -1, fjb, fjc, jmp, &rest, &tc0); d->st.tl_dp++;
        if (tailk) rest = 0;                                     // (the tail's count: what the search does not place is not carried on, the next tail counts afresh)
        // A step back (above) in a unit that has a stretch too: the stamps count the two together. Where the radio
        // stretches 3 steps at the 30th burst of every frame's first unit and steps back at that unit's end, they
        // say 2, the search puts 2 at the 30th burst, and the unit is a step off from there to its end: 3 rows of
        // dashes (recording dd/r2, field 25). A unit that fits less than a quarter as well as the units of its antenna
        // before it did (there: -1649 against a mean of -39 587; units differ by a third among themselves, on
        // recording dots1 one in eleven fits half as well, and a limit of 8000 over the mean sent one unit in
        // eight through the second search) is searched once more with a step more,
        // all of it inside; better by two jumps' price (-39 807 there), that placing is taken and the step back put
        // at the unit's end.
        if (known && !tailk && d->early && C >= 1 && C < 8 && rest == 0) {
            const int ta = un->ant & 1;                           // (each antenna's own mean: their levels differ)
            if (d->tc_n[ta] >= 16 && d->tc_avg[ta] < -4000 && (d->join || tc0 > d->tc_avg[ta] / 4)) {   // (AAF_JOIN: every such unit; a stretch of 2 with a step back read as 1 was 56 dashes)
                jump_t j2[2 * PMAX + 4]; int r2; int32_t tc1; const int n2_ = tl_place(d, d->tl_v, C + 1, fjb, fjc, j2, &r2, &tc1); d->st.tl_dp++;
#ifdef AAF_DEBUG
                if (getenv("AAF_TLSTAT")) fprintf(stderr, "back u %lld C %d cost %d (mean %d), with a step more %d rest %d\n", (long long)d->ucount, C, tc0, d->tc_avg[ta], tc1, r2);
#endif
                if (r2 == 0 && tc1 + 2 * LAM < tc0) { nj = n2_; for (int i = 0; i < n2_; i++) jmp[i] = j2[i]; early = 1; d->st.tl_early++; }
            }
            if (!early) { if (d->tc_n[ta] < 16) { d->tc_n[ta]++; d->tc_avg[ta] += (tc0 - d->tc_avg[ta]) / d->tc_n[ta]; } else d->tc_avg[ta] += (tc0 - d->tc_avg[ta]) / 16; }
        }
        // A stretch the stamps count and the search does not find in the unit: carried on (below) - or the unit's
        // start is placed that stretch too late, and the stretch lies where it always did. That happens when the
        // phase was taken (tl_acquire) on a unit with a stretch in it: the larger part's phase wins, the stamps'
        // stretch comes on top, and from then on every stretch is put a unit late. Where the radio stretches every
        // frame at the same burst that never ends (2 steps at the 24th burst of every frame's first unit, after some
        // starts): the search in that unit starts 2 steps late and finds nothing, the stretch is carried to the next
        // unit, and that one is decoded 2 steps (4 cycles) off - rows of dots over every other pair of lines, the
        // owner's "rows of dots time to time" (recording dots1, 2026-12-11: 20 000 disturbed pixels a field against
        // 900, in 150 fields of 204). So: do the unit's first bursts fit the earlier start better? Then the search
        // once more from there, and its result when
        //   - all of the stretch is found inside, the first of it not in the first 8 bursts (near the unit change
        //     the two readings differ by a few bursts' evidence: recording r7a 1288 -> 3196 disturbed pixels a field
        //     without this),
        //   - the unit fits its signal there (cost below 0: a unit of noise or of the weak antenna fits nowhere;
        //     recording pR1 14 501 -> 15 127 without this),
        //   - the fit is better by four jumps' price (by one: RO1 5347 -> 8477).
        // With all three: RO1, pR1, pR3, b1, r7a, TO2 as before, a1 3815 -> 1739, dots1 14 405 -> 560.
        if (known && rest > 0 && C <= 8) {
            const int back = (125 - (14 * rest) % 125) % 125; int ph = d->tl_v; int32_t D = 0, Dm = 0;
            for (int b = 0; b < 48; b++) { int32_t a, m; bcosts(d, b, ph, 1, &a); bcosts(d, b, (ph + back) % 125, 1, &m); D += a - m; if (D > Dm) Dm = D; ph += 12; ph -= 125 & -(ph >= 125); }
            // On a weak signal (pit mode, 10 dB C/N) no unit's cost is below 0 and a single step's evidence does not
            // reach four jumps' price: a phase left late - by the search of a unit that came without its count, live
            // 2026-12-11 - stayed late, every frame's stretch was carried into the next unit, and half the lines of
            // one to four fields came out as noise (9 such events in 40 s on the capture card where the classic
            // showed none; recording ev_c, field 122). There the same finding in a row decides instead: the same
            // count and the same rest in this unit of the frame before, the earlier start placing all of it
            // inside within 3 bursts of where it did then and fitting better by a jump's price - three times running.
            // Only on a weak signal and where the unit's cost is not below 0 (a strong signal has the check above, and a stretch that
            // really lies at the unit change repeats there frame after frame: it is not to be searched for again
            // each time), and six times in a row at most while the same rest keeps coming.
            const int ui = un->idx & 1, rpt = d->bk_C[ui] == C && d->bk_rest[ui] == rest && (uint64_t)d->ucount - d->bk_u[ui] <= 2;
            if (!rpt) d->bk_try[ui] = 0;
            const int again = d->bk_on && d->wkv && rpt && tc0 >= 0 && d->bk_try[ui] < 6;   // (wkv: the signal weak by its envelope, under 13 dB C/N)
            int agree = 0;
            if (again && Dm <= 4 * LAM) d->bk_try[ui]++;
            if (Dm > 4 * LAM || again) {
                jump_t j2[16]; int r2; int32_t tc1; const int n2 = tl_place(d, (d->tl_v + back) % 125, C, fjb, fjc, j2, &r2, &tc1); d->st.tl_dp++;
                if (d->bk_on && r2 == 0 && n2 > 0 && j2[0].b > 8 && tc1 + LAM < tc0) { agree = again && d->bk_agree[ui] > 0 && abs(j2[0].b - d->bk_b[ui]) <= 3 ? d->bk_agree[ui] + 1 : 1; d->bk_b[ui] = j2[0].b; }
#ifdef AAF_DEBUG
                if (getenv("AAF_TLSTAT")) { fprintf(stderr, "back u %lld idx %d C %d rest %d Dm %d tc0 %d tc1 %d r2 %d nj0 %d n2 %d :", (long long)d->ucount, (int)un->idx, C, rest, Dm, tc0, tc1, r2, nj, n2); for (int i = 0; i < n2; i++) fprintf(stderr, " %d/%d", j2[i].b, j2[i].c); fprintf(stderr, "\n"); }
#endif
                if (r2 == 0 && n2 > 0 && j2[0].b > 8 && ((Dm > 4 * LAM && tc1 < 0 && tc1 + 4 * LAM < tc0) || agree >= 3)) {
                    d->pos0 -= 14 * (int64_t)rest; d->tl_v = (int)(d->pos0 % 125);
                    slip_front(d, -14.0 * rest);
                    nj = n2; for (int i = 0; i < n2; i++) jmp[i] = j2[i]; d->st.tl_back++; if (agree >= 3) d->st.tl_backw++;
                    rest = 0; agree = 0;
                }
            }
            d->bk_C[ui] = C; d->bk_rest[ui] = rest; d->bk_u[ui] = (uint64_t)d->ucount; d->bk_agree[ui] = agree;
        }
#ifdef AAF_DEBUG
        if (getenv("AAF_TLSTAT")) { fprintf(stderr, "tl u %lld field %llu line %d C %d nj %d rest %d :", (long long)d->ucount, (unsigned long long)d->st.fields, d->field_line, C, nj, rest); for (int i = 0; i < nj; i++) fprintf(stderr, " %d/%d", jmp[i].b, jmp[i].c); fprintf(stderr, "\n"); }
#endif
    }
    if (d->join && live && known && C > 0 && C <= 4 && !early && fjb <= 0) nj = at_home(d, un->idx, jmp, nj, &rest);
    if (fjb > 0) {                                               // (the known jump among the found ones, in burst order)
        int i = 0; while (i < nj && jmp[i].b < fjb) i++;
        if (i < nj && jmp[i].b == fjb) jmp[i].c += fjc;
        else { for (int k = nj; k > i; k--) jmp[k] = jmp[k - 1]; jmp[i].b = fjb; jmp[i].c = fjc; nj++; }
    }
    for (int i = 0; i < nj; i++) sumc += jmp[i].c;
    // the next unit's first read (what is left over goes with it, see above. A whole slot and more, 12 steps, stays at
    // the unit change: carried the same way, RO1 came out with more disturbed pixels, 5600 a field against 5347; where
    // those stretches lie is not known yet)
    int carry = known && !gap && rest > 0 && rest < 12 ? rest : 0;
    // (AAF_JOIN, the AR9311: the stretch lies at the unit change nearly always, and the next unit's first bursts tell the few
    // where it does not. Asked here, before this unit's end is decoded: carried over, that end had been drawn with the next
    // unit's reads out of place, and the bursts' evidence, a sync or a flat wall giving next to none, put the stretch 1 to 3
    // bursts late: a dash of 3 to 13 pixels at one unit change in forty.)
    if (carry && live && d->join) {
        const int hb = nx->r < U ? nx->r / 8 : 0; int at = 0;
        if (hb >= 1 && hb < NBUR - 2) {
            phases_unit(d, rawn, d->PBs, 0, NGRP, nx->ant); pb_an(d, d->PBs); tl_evidence(d);
            int32_t c0[40], c1[40]; const int n = hb + 2 > 40 ? 40 : hb + 2; int ph = (int)((d->pos0 + 168 * (int64_t)USPAN(d, un->idx) + 14 * (int64_t)(sumc - early)) % 125);
            for (int b = 0; b < n; b++) { bcosts(d, b, ph, 1, &c0[b]); bcosts(d, b, (ph + 14 * carry) % 125, 1, &c1[b]); ph += 12; ph -= 125 & -(ph >= 125); }
            int64_t cur = 0, best; for (int b = 0; b < n; b++) cur += c1[b];
            best = cur - SURE;
            for (int b = 1; b <= hb && b < n; b++) { cur += c0[b - 1] - c1[b - 1]; if (cur <= best) { best = cur; at = b; } }
        }
        if (!at) carry = 0;
    }
    d->tl_carry = carry;
    int64_t pos0n = d->pos0 + 168 * (int64_t)USPAN(d, un->idx) + 14 * (int64_t)(sumc + rest - carry - early);
    if (!known) {
        // (the place behind a hole is the stamps' too, not the signal's. The next unit's own signal used to have the
        // last word on it, all 125 phases asked - and the unit most often behind a hole is a frame's first, the one with the
        // radio's stretch in it (2 steps in every frame): its two parts lie 28 bins apart, and now and then a phase between
        // them, or the later part's, won. From there every read was up to 28 bins off its place until a check of the whole
        // unit's found it, up to a field later: white dashes over the picture. With every second field left out there are 25
        // holes a second; a tester's P1 showed them about once a second, no frame lost.)
        int placed = 0;                                          // (1: by the stamps, to the bin; 2: by the unit's after it, less nx's own stretch)
        if (gap) {
            d->st.seq_gaps++;
            const uint32_t du = (nx->seq - un->seq) * 2u + nx->idx - un->idx;
            pos0n = d->pos0 + 168 * ((int64_t)2270 * (du ? du : 1) - (d->one ? 2 * (int64_t)(((du ? du : 1) + !un->idx) / 2) : 0));
            const int own = un->r < U, two = nx->r >= U && !nx->idx && n2 && n2->idx == 1 && n2->seq == nx->seq && n2->r < U;
            if (du < 4000 && (own || (d->anc_ok && !d->old_gap)) && (nx->r < U || (two && !d->old_gap))) {
                // (un without one: the last unit's that had one, the units since then counted on from there)
                const uint32_t mc0 = own ? un->mc : d->anc_m32, dm = (nx->r < U ? nx->mc : n2->mc) - mc0;
                const int64_t b0 = own ? d->pos0 + 168 * (int64_t)SLq[un->r] : d->anc_bin;
                const int64_t at = b0 + 7 * (int64_t)dm - 168 * (int64_t)(nx->r < U ? SLq[nx->r] : USPAN(d, nx->idx) + SLq[n2->r]);
                // (Both with a stamp of their own: the stamps' time, however far from the count of frames - a hole need not be whole frames
                // long, and one 202 us longer than its count cost the line lock for as long as the count was believed. Only a place
                // told by a neighbour's stamp has to agree with the count.)
                const int direct = own && nx->r < U, odd = dm & 1;
                if (d->old_gap || direct || (!odd && llabs(at - pos0n) < 168 * 2000)) { pos0n = at; placed = d->old_gap || odd ? 0 : nx->r < U ? 1 : 2; }
            }
            d->st.gap_placed += placed == 1; d->st.gap_second += placed == 2;
        }
        if (live && !pair1) {
            // its phase from its own signal, the place moved by less than a native sample
            phases_unit(d, rawn, d->PBs, 0, NGRP, nx->ant); pb_an(d, d->PBs); tl_evidence(d);
            int sh;
            if (placed == 2) {                                   // (nx's own stretch lies between its start and the stamp: 0 to 8 steps, those that fit)
                const int v0 = (int)(pos0n % 125); jump_t j_[16]; int r_, k = 0; int32_t c0 = 0, c1;
                for (int i = 0; i <= 8; i++) { tl_place(d, (v0 - 14 * i + 125) % 125, i, -1, 0, j_, &r_, &c1); if (!r_ && (!i || c1 < c0)) { c0 = c1; k = i; } }
                pos0n -= 14 * (int64_t)k;
            }
            if (placed) sh = tl_confirm(d, (int)(pos0n % 125));
            else {
                const int v2 = tl_acquire(d, NULL); d->st.tl_acq++;
                sh = (v2 - (int)(pos0n % 125) + 125) % 125; if (sh > 62) sh -= 125;
            }
            pos0n += sh; drift_moved(d, sh);
        }
    }
    // (After the pair the next unit's phase from its own signal, as the search with every count open took it - but
    // only a move of up to 12 bins, under a step: until 2026-12-11 that was the timeline's one check that asks for no
    // margin, ten times a second, and a weak signal needs it - recording pit1 without it: 37 locks lost for 18, 32 644
    // lines for 50 814, two pairs of twelve having been 11 and 12 bins off. A step and more is the next unit's own
    // stretch near its start - 2 steps in 31 pairs of 36 on recording dots1, 1 step in 18 of 52 on divdyn_p3 - and
    // the stamps place those.)
    if (pair2 && live && !carry && d->pair_acq) {
        phases_unit(d, rawn, d->PBs, 0, NGRP, nx->ant); pb_an(d, d->PBs); tl_evidence(d);
        // (on a signal that is not weak the stamps' place counts here too, as behind a hole: a unit in the vertical
        // interval, or one with the radio's stretch in it, says any phase, and one in ten pairs was left 3 to 12 bins off by it)
        int sh;
        if (d->join && !d->wkv && !d->old_gap) sh = tl_confirm(d, (int)(pos0n % 125));
        else { const int v2 = tl_acquire(d, NULL); d->st.tl_acq++; sh = (v2 - (int)(pos0n % 125) + 125) % 125; if (sh > 62) sh -= 125; }
#ifdef AAF_DEBUG
        if (getenv("AAF_TLSTAT")) fprintf(stderr, "pairacq u %lld sh %d wkv %d\n", (long long)d->ucount, sh, d->wkv);
#endif
        if (abs(sh) <= d->pair_acq) { pos0n += sh; drift_moved(d, sh); }
    }
    if (d->prof) d->st.ns_tl += now_ns() - t0;
    if (un->r < U) {                                             // (the stamp: the radio's cycle count at read r)
        d->anc_mc = d->anc_ok ? d->anc_mc + (uint32_t)(un->mc - d->anc_m32) : (uint64_t)un->mc; d->anc_m32 = un->mc;
        d->anc_bin = d->pos0 + 168 * (int64_t)SLq[un->r]; d->anc_ok = 1;
    }
    if (d->hold_ms > 0) fade_scan(d, rawn, nx->ant, pos0n);     // (the next unit's: a line begun in this one ends there at the latest, and line_begin has to know)
    d->seam = SEAM(d, un->idx);
    if (d->sp) sp_unit(d, raw, rawn, un->ant, nx->ant, d->pos0, pos0n, jmp, nj); else unit_run(d, raw, rawn, un->ant, nx->ant, d->pos0, pos0n, jmp, nj);
    hole_scan(d, raw, un->ant, d->pos0);                        // (after it: the reads are in the cache then)
    d->pos0 = pos0n; d->tl_v = (int)(pos0n % 125);
    d->ucount++; d->st.units++;
#undef EV
}
static void rs_resume(aaf_t *d, uint32_t fmc);
static int pf_frame(aaf_t *d, const uint8_t *p, size_t len);
static int pf_frame_aap1(aaf_t *d, const uint8_t *p, size_t len);
static int aaf_frame_(aaf_t *d, const uint8_t *p, size_t len);
int aaf_frame(aaf_t *d, const uint8_t *p, size_t len) {
    pf_thread();                                                 // (this thread's scratch, for all below)
    if (!d->stg_on) return aaf_frame_(d, p, len);
    d->stg_last = stg_now(); d->stg_cur = 0;
    const int r = aaf_frame_(d, p, len);
    aaf_stage_mark(d, 0); d->stg_frames++;
    return r;
}
static void pf_pipe_sync(aaf_t *d);
static int aaf_frame_(aaf_t *d, const uint8_t *p, size_t len) {
    if (d->pp && !(len >= 78 && !memcmp(p, "AAP1", 4))) pf_pipe_sync(d);   // (anything but the radio's pair stream: the second stage done first)
    if (len >= 78 && p[24] == AAF_PAIR_MODE && !memcmp(p, "AAD1", 4)) return pf_frame(d, p, len);   // (the pair stream: aaf_pairs.inc)
    if (len >= 78 && !memcmp(p, "AAP1", 4)) return pf_frame_aap1(d, p, len);   // (the radio's pair stream, mr2: aaf_pairs.inc)
    if (len < 78 + 2 * 2 * U || memcmp(p, "AAD1", 4) || p[24] != 59 || p[27] < 5) return -1;
    uint32_t seq, k, lost; memcpy(&seq, p + 4, 4); memcpy(&k, p + 8, 4); memcpy(&lost, p + 28, 4);
    if (k != 2 * U) return -1;
    // (frames the radio itself throws away - its bus not read in time - are not in its frame count, only here,
    // in reads. Unseen, the decoder went on as if the next frame followed on: the lines a part of a line off each time.)
    seq += lost / (2 * U);
    if (d->sp) sp_begin(d);
    if (d->pf_live) aaf_restart(d);                              // (pair frames before: a new stream)
    if (d->au_pairs) { d->au_pairs = 0; if (d->au_on) au_weights(d); }   // (the sound's weights mode 59's again)
    { const int one = p[25] >> 7 & 1; if (one != d->one) { aaf_restart(d); d->one = one; } }
    const uint8_t *s = p + 78; const int ub = 2 * U;
    uint32_t fmc; memcpy(&fmc, p + 16, 4);
    if (d->pu.valid && seq - d->pu.seq - 0u > 2000u) { if (seq < 8) aaf_restart_soft(d); else aaf_restart(d); }   // (the count went back, or far on: another stream; from 0 again: asked for anew)
    if (d->rs_pend) rs_resume(d, fmc);
    d->fmc_prev = fmc; d->fmc_ok = 1;
    d->st.frames++; d->st.lost = lost;
    for (int u = 0; u < 2; u++) {
        struct unit cur; const uint8_t *q = s + ub * u;
        memcpy(&cur.r, p + (u ? 54 : 44), 2); memcpy(&cur.mc, p + (u ? 50 : 46), 4);
        cur.seq = seq; cur.idx = (uint8_t)u; cur.ant = (p[25] >> u) & 1; cur.valid = 1;
        dc_take(d, cur.ant, q);
        struct unit n2; n2.valid = 0;                            // (the unit after this one, where this frame holds it)
        if (!u) { memcpy(&n2.r, p + 54, 2); memcpy(&n2.mc, p + 50, 4); n2.seq = seq; n2.idx = 1; n2.ant = (p[25] >> 1) & 1; n2.valid = 1; }
        if (d->hu.valid) { process_unit(d, &d->hu, &d->pu, d->hraw, d->praw, &cur); d->hu.valid = 0; }   // (the unit held back: the stamp two on is here)
        // the unit before is closed by this one's stamp and first reads
        if (d->pu.valid) {
            // A frame's first unit whose second has no stamp: the stamp after that is the next frame's. The unit
            // waits for it (its rows come out one frame, 0.27 ms, later, the rows after it as ever - it is decoded
            // with the frame's second unit, which waits for the next frame anyway), but not near a field's end,
            // where the field would be handed out that much later: there the search as it was.
            const int base = FS(pal) ? 312 : 262;
            if (u && d->pair && d->pu.r < U && cur.r >= U && d->pu.seq == seq && FS(locked) && !FS(fast) && FS(vlock) && !FS(vprov) && FS(field_line) >= 2 && FS(field_line) < base - 14
                && __builtin_popcountll(d->ns_hist) < 15) { d->hu = d->pu; d->hraw = d->praw; }
            else process_unit(d, &d->pu, &cur, d->praw, q, n2.valid ? &n2 : NULL);
        }
        d->pu = cur; d->praw = q;                                // (the frame's second unit waits for the next frame, where the caller keeps it)
    }
    return 0;
}

// ---------------------------------------------------------------- interface
aaf_t *aaf_new(aaf_field_cb cb, void *user) {
    tabs_init();
    aaf_t *d = calloc(1, sizeof *d); if (!d) return NULL;
    {   // (AAF_AUDIO_INJ: inj_unit)
        double f = 0, D = 0, tone = 0, dev = 0; const char *e = getenv("AAF_AUDIO_INJ");
        if (e && sscanf(e, "%lf,%lf,%lf,%lf", &f, &D, &tone, &dev) == 4 && f >= 100 && tone > 0) { d->inj_on = 1; d->inj_f = f * 1e3; d->inj_b = D / f; d->inj_tone = tone; d->inj_mi = dev * 1e3 / tone; }
    }
    d->fb = malloc((2 * FB_N + 20480 + GAP_MAX) * sizeof(int16_t));
    if (!d->fb) { aaf_free(d); return NULL; }
    { const char *e = getenv("AAF_SHORTWEAK"); const double db = e ? atof(e) : 13; d->wf_k = db > 0 ? (float)pow(10, db / 10) : 0; }
    d->keep_n = getenv("AAF_KEEP") ? atoi(getenv("AAF_KEEP")) : 0; if (d->keep_n <= 0) d->keep_n = -1; keep_none(d);
    d->cb = cb; d->user = user; d->tl_v = -1; d->imode = getenv("AAF_INTERP") ? atoi(getenv("AAF_INTERP")) : 1; d->wk_mode = getenv("AAF_WEAK") ? atoi(getenv("AAF_WEAK")) : 1; d->cr_mode = getenv("AAF_CR") ? atoi(getenv("AAF_CR")) : 1; d->wsoft = getenv("AAF_WSOFT") ? atoi(getenv("AAF_WSOFT")) & 3 : 2; d->bk_on = getenv("AAF_BACKW") ? atoi(getenv("AAF_BACKW")) != 0 : 1; d->bk_C[0] = d->bk_C[1] = -1; d->wloop = getenv("AAF_WLOOP") ? atoi(getenv("AAF_WLOOP")) != 0 : 1; d->pair = getenv("AAF_PAIR") ? atoi(getenv("AAF_PAIR")) : 2;   /* 0 off, 1 where the unit can be held (mid-field), 2 everywhere */ d->pair_acq = getenv("AAF_PAIRACQ") ? atoi(getenv("AAF_PAIRACQ")) : 12; d->hold_ms = getenv("AAF_HOLD") ? atoi(getenv("AAF_HOLD")) : 0; d->cgate = getenv("AAF_CGATE") ? atoi(getenv("AAF_CGATE")) : 0; d->ns_tail = getenv("AAF_NSTAIL") ? atoi(getenv("AAF_NSTAIL")) : 1; cg_map(20, 35, &d->cg_l[0], &d->cg_h[0]); cg_map(5, 15, &d->cg_l[1], &d->cg_h[1]); d->cg_n0 = 0.1f; d->cg_n1 = 0.5f; d->cg_kt = 35.3f; if (getenv("AAF_CGTH")) { sscanf(getenv("AAF_CGTH"), "%f,%f,%f,%f", &d->cg_l[0], &d->cg_h[0], &d->cg_n0, &d->cg_n1); d->cg_l[1] = d->cg_l[0]; d->cg_h[1] = d->cg_h[0]; }   /* (AAF_CGTH: this gate's own measure, one gate at every level) */ d->old_gap = getenv("AAF_GAPOLD") && atoi(getenv("AAF_GAPOLD")); d->no_hole_fill = getenv("AAF_HOLEFILL") && !atoi(getenv("AAF_HOLEFILL")); d->nr_on = getenv("AAF_NR") ? atoi(getenv("AAF_NR")) != 0 : 0; d->fluid = getenv("AAF_FLUID") ? atoi(getenv("AAF_FLUID")) : 7; d->vdbg = getenv("AAF_VDBG") ? atoi(getenv("AAF_VDBG")) : 0; d->wkc = getenv("AAF_WKC") ? atoi(getenv("AAF_WKC")) : 1; d->lf_m1 = getenv("AAF_LFMODEL") && atoi(getenv("AAF_LFMODEL")) == 1; d->lf_n0 = 0.08f; d->lf_n1 = 0.30f; if (getenv("AAF_LFF")) sscanf(getenv("AAF_LFF"), "%f,%f", &d->lf_n0, &d->lf_n1); if (!(d->lf_n1 > d->lf_n0)) d->lf_n1 = d->lf_n0 + 0.01f; d->lvf = getenv("AAF_WKLF") ? atoi(getenv("AAF_WKLF")) : 12; d->pf_envm = getenv("AAF_PFENV") ? atoi(getenv("AAF_PFENV")) : 2; d->wk_pvr = -1; d->pf_vg = getenv("AAF_PFVG") ? atoi(getenv("AAF_PFVG")) : 11; d->pf_tw = getenv("AAF_PFTW") ? atoi(getenv("AAF_PFTW")) : 1; d->pf_top = getenv("AAF_PFTOP") ? atoi(getenv("AAF_PFTOP")) : 1; d->pf_twr = getenv("AAF_PFTWR") ? atoi(getenv("AAF_PFTWR")) : 1; d->tw_need = 3; d->tk_need = 3; d->tw_fault = getenv("AAF_TWFAULT") ? atof(getenv("AAF_TWFAULT")) : -1; d->tw_fault_k = getenv("AAF_TWFAULTK") ? atoi(getenv("AAF_TWFAULTK")) : 1; d->pf_ec = getenv("AAF_PFEC") ? (float)atof(getenv("AAF_PFEC")) : 1.0f; d->pf_ecn = getenv("AAF_PFECN") ? atoi(getenv("AAF_PFECN")) : 6; d->pf_ecq = getenv("AAF_PFECQ") ? (float)atof(getenv("AAF_PFECQ")) : 0.3f; d->pf_ecl = 1.0f; d->pf_eas = getenv("AAF_PFEAS") ? (float)atof(getenv("AAF_PFEAS")) : 1.5f; d->pf_eage = getenv("AAF_PFEAGE") ? atoi(getenv("AAF_PFEAGE")) : 8000; d->colour = 1; d->sharp = 2; d->csmooth = 1; d->cnz = 64; d->iq_mode = 2; iq_init(d);
    d->early = getenv("AAF_EARLY") ? atoi(getenv("AAF_EARLY")) : 1;   // (0: a count under zero waits for the next stretch, as before 2026-12-11)
    d->em_row = -1; d->lf_gpal = d->lf_tpal = -1;                 // (the level colour fix's model and table: none yet)
    d->join = getenv("AAF_JOIN") ? atoi(getenv("AAF_JOIN")) : 0;
    d->drift = getenv("AAF_DRIFT") ? atoi(getenv("AAF_DRIFT")) : 2;   // (units between the tail's drift checks; 0: none, every CHECK units only, as before 2026-12-15)
    d->T1 = d->T1w = (int)(2.0 / 22.4 * 65536.0) & ~3; t1_tables(d);
    d->pic = (aaf_picture_t){0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 0};
    d->Lnom = 63.5555556 * US; d->avg_line_us = 63.5555556; d->tab_pal = -1;
    memset(d->field, 16, sizeof d->field); memset(d->fieldc, 128, sizeof d->fieldc);
    d->detail = getenv("AAF_DETAIL") ? atoi(getenv("AAF_DETAIL")) & 3 : 0;
    aaf_prepare(d->colour, d->sharp, d->detail);                            // (both standards' tables: see design)
    pic_apply(d); design(d);
    return d;
}
static void pf_free(aaf_t *d);
static void pf_reset(aaf_t *d);
static void pf_pipe_stop(aaf_t *d);
void aaf_free(aaf_t *d) { if (!d) return; aaf_set_split(d, 0, -1, NULL); pf_pipe_stop(d); pf_free(d); free(d->wk_thb); free(d->gr_y); free(d->fb); free(d->atab[0]); free(d->atab[1]); free(d); }
void aaf_set_picture(aaf_t *d, const aaf_picture_t *p) { sp_sync(d); d->pic = *p; d->pic_dirty = 1; }
void aaf_set_colour(aaf_t *d, int on) { d->colour = on != 0; }
void aaf_set_sharpness(aaf_t *d, int level) { d->sharp = level < 0 ? 0 : level > 7 ? 7 : level; }
void aaf_set_detail(aaf_t *d, int mode) { d->detail = mode < 0 ? 0 : mode > 3 ? 3 : mode; }
// (lo, hi: the classic decoder's thresholds in hundredths of its measure, 20 and 35 its default; hi <= lo: no gate.
// This gate works on a colour row's two lines as one, which takes a little more at the same numbers: twice the
// classic's, less 0.15, is where the capture card showed the two alike (2026-12-11, docs/FAST.md))
// A second point (2026-12-12, the classic decoder's lower gate for a strong signal, branch colorgate): its 5 and 15
// are this gate's 0.11 and 0.35 (recording dots1, both decoders against their own picture without a gate: colour on
// the OSD's glyph edges 3.44 / 3.57 levels, pale colours kept 92 / 91 %; the 0.02 x - 0.15 of the first point alone
// would give 0.01 and 0.15, next to no gate: 5.69 levels, 99 %). So a straight line through the two points each.
static void cg_map(int lo, int hi, float *l, float *h) {
    if (hi <= lo) { *l = *h = 0; return; }
    *l = (0.02f * 20.0f - 0.15f) + (float)(lo - 20) * (0.14f / 15.0f); *h = (0.02f * 35.0f - 0.15f) + (float)(hi - 35) * 0.01f;
    if (*l < 0.01f) *l = 0.01f;
    if (*h < *l + 0.05f) *h = *l + 0.05f;
}
// (lo, hi: the weak signal's thresholds, the classic's 20 and 35; slo, shi: the strong signal's, 5 and 15)
void aaf_set_colour_gates(aaf_t *d, int lo, int hi, int slo, int shi) {
    cg_map(lo, hi, &d->cg_l[0], &d->cg_h[0]); cg_map(slo, shi, &d->cg_l[1], &d->cg_h[1]);
    d->cgate = hi > lo || shi > slo;
}
void aaf_set_colour_gate(aaf_t *d, int lo, int hi) { aaf_set_colour_gates(d, lo, hi, lo, hi); }   // (one gate at every level)
void aaf_set_standard(aaf_t *d, int mode) { d->std_mode = mode; }
void aaf_set_prof(aaf_t *d, int on) { d->prof = on; }
void aaf_set_ref(aaf_t *d, int on) { d->ref = on; }
void aaf_set_half(aaf_t *d, int on) { d->half = on != 0; }
void aaf_set_csmooth(aaf_t *d, int on) { d->csmooth = on != 0; }
void aaf_set_line_cb(aaf_t *d, aaf_line_cb cb) { d->lcb = cb; }
void aaf_set_iqbal(aaf_t *d, int mode) { d->iq_mode = mode < 0 || mode > 2 ? 2 : mode; iq_init(d); }
void aaf_set_pair_iqbal(aaf_t *d, int on) { d->pf_iq = on != 0; }
void aaf_set_pair_bdelay(aaf_t *d, int on) { d->pf_bd = on != 0; }
void aaf_set_pair_lowpass(aaf_t *d, int on) { d->pf_lp = on != 0; }
void aaf_set_pair_edges(aaf_t *d, double slots) { if (!getenv("AAF_PFEC")) d->pf_ec = slots > 0 ? (float)slots : 0.0f; }   // (the weak loop's edge limit, at least this many slots; 0 off - the tests' comparison. AAF_PFEC holds)
void aaf_pair_cheap(aaf_t *d, int on) { d->pf_cheap = on != 0; }
const uint8_t *aaf_nr_table(int rest) { if (!tabs_done) tabs_init(); return rest == 3 ? NRES : rest == 2 ? NR8S : rest ? NRE : NR8; }
int aaf_nr_strong(const aaf_t *d) { return d->nr_str; }
void aaf_set_noise_reduction(aaf_t *d, int on) { on = on != 0; if (on != d->nr_on) sp_sync(d); if (on && !d->nr_on) memset(d->nr_ok, 0, sizeof d->nr_ok); d->nr_on = on; }
void aaf_set_nosignal(aaf_t *d, int mode) { d->nosig = mode < 0 || mode > 2 ? 0 : mode; }
void aaf_set_fade_hold(aaf_t *d, int ms) { if (!getenv("AAF_HOLD")) d->hold_ms = ms < 0 ? 0 : ms > 5000 ? 5000 : ms; }   // (the menu's Fade hold, ms; 0 off. AAF_HOLD holds for tests)
void aaf_set_click_repair(aaf_t *d, int on) { if (!getenv("AAF_CR")) d->cr_mode = on != 0; }   // (the menu's Click repair)
void aaf_set_weak(aaf_t *d, int mode) { if (!getenv("AAF_WEAK")) d->wk_mode = mode != 0; }   // (the menu's Weak signal assist: 0 the weak-signal stages never, 1 by the signal; AAF_WEAK holds)
// the stream starts again (requested anew, another mode before): the unit kept is dropped, the reads' places in
// time and the lines are found afresh
void aaf_restart(aaf_t *d) {
    sp_sync(d);
    d->pu.valid = 0; d->hu.valid = 0; keep_none(d); d->wf_u = 0; d->wf_s1 = d->wf_q1 = -1e18; d->wf_s0 = d->wf_q0 = -1e18; d->pr_on = 0; d->prl_on = 0; d->tc_n[0] = d->tc_n[1] = 0; d->tc_avg[0] = d->tc_avg[1] = 0; d->bk_agree[0] = d->bk_agree[1] = 0; d->bk_try[0] = d->bk_try[1] = 0; d->bk_C[0] = d->bk_C[1] = -1; d->fd_on = 0; d->fd_us = 0; d->fd_ep = 0; d->fd_cool = 0; d->fd_ref = 0; d->fd_good = 0; d->lost_ok = 0; d->tl_v = -1; d->tl_pend = 0; d->ph_done = 0; d->dm_init = 0;
    if (d->locked) d->st.lock_losses++;
    d->locked = 0; d->vlock = 0; d->fade = 0; d->g_hold = 0; d->wv_seen = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->hr_n = 0; d->st.restarts++;
    d->rs_quiet = 0; d->rs_pend = 0; d->ns_hist = 0; d->acq.act = 0;
    pf_reset(d);
}
// The picture lock afresh, the stream as it is (the engine's lock watchdog: no picture for seconds on a strong
// signal): the line and the vertical lock are dropped and found again, with them the levels (a new lock measures
// its own); the reads' places stay.
void aaf_retune(aaf_t *d) {
    sp_sync(d);
    if (d->locked) d->st.lock_losses++;
    d->locked = 0; d->vlock = 0; d->vprov = 0; d->fade = 0; d->g_hold = 0; d->wv_seen = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->hr_n = 0;
    keep_none(d); d->wf_u = 0; d->ns_on = 0; d->rs_quiet = 0; d->trk_at = 0; d->acq.act = 0; d->lost_ok = 0; d->fd_on = 0; d->fd_us = 0; d->fd_ep = 0; d->fd_cool = 0; d->st.retunes++;
    d->fd_ref = 0; d->fd_good = 0;                                  // (another channel is not a fade: its level is its own, and the channel left is not held - it stayed for the hold time, live 2026-12-11)
}
// The stream starts again a moment after it stopped, the same signal behind it (the antenna setting changed: the
// engine asks for the stream anew, and the next frame is there 0.6 ms after the last - recordings antsw1 and antsw2,
// 2026-12-11). The picture was there and is there again in a few lines, so its rows go on where they were: the
// raster without a lock is set to the row the picture has come to, drawn nowhere until the lock is back (the first
// reads of a stream asked for anew are not the signal's: they drew grey and white bars), and the lock draws on
// those rows until the first vertical sync says exactly. Before: the raster began at row 0 wherever the picture
// was - a field or two torn, half of one black, at every change of the menu's Antenna (3 of 18 capture-card frames
// a second apart, the setting changed every 0.8 s; the classic: 0).
// How long the break was, the frames say themselves: the header's word at 16 is the radio's clock (400 MHz, 24 a
// slot) a fixed time after the frame's first read (110 100 cycles, 98 % of 35 000 stamped frames of five
// recordings between 110 079 and 110 205), and it runs on through a new request (antsw2: 251 502 and 247 866 cycles
// from the last frame of one stream to the first of the next, 108 964 between neighbours).
void aaf_restart_soft(aaf_t *d) {
    sp_sync(d);
    const int had = d->locked && d->vlock && !d->vprov && d->ln_on && d->field_line >= 1 && d->fmc_ok && d->pu.valid;
    const double ls = d->ls, L = d->L; const int pal = d->pal, row = d->field_line - 1, tog = d->toggle;
    aaf_restart(d);
    if (!had) return;
    d->rs_pend = 1; d->rs_ls = ls; d->rs_L = L; d->rs_pal = pal; d->rs_row = row; d->rs_tog = tog;
}
// (the first frame after: the slots are counted on from the unit that was waiting, which is dropped; what the count
// does not hold is the time from that unit's start to this frame's, so the line the lock was at is that much
// earlier on the new count)
static void rs_resume(aaf_t *d, uint32_t fmc) {
    const double gap = (double)(uint32_t)(fmc - d->fmc_prev) / 24.0 - 2270.0;
    d->rs_pend = 0; sp_sync(d);
    if (gap < -200.0 || gap > 8000.0 * US) return;                 // (8 ms and more: not this, the raster starts as it does)
    d->ns_on = 1; d->ns_t = d->rs_ls - gap; d->ns_L = d->rs_L; d->ns_pal = d->rs_pal; d->ns_row = d->rs_row; d->ns_tog = d->rs_tog; d->ns_lev = 0;
    d->rs_quiet = 1; d->rs_until = d->rs_ls + 12000.0 * US;        // (no lock in 12 ms: the signal is not there, the raster draws what there is)
}

int aaf_line_timing(const aaf_t *d, double *t, double *per, int *field_line, int *pal) {
    for (int k = 0; k < 100; k++) {
        const uint32_t a = __atomic_load_n(&d->pub_seq, __ATOMIC_SEQ_CST);
        const double t_ = d->lt_t, p_ = d->lt_per; const int f_ = d->lt_fl, n_ = d->lt_n, pl = d->pal, ok = d->locked;
        if (!(a & 1) && a == __atomic_load_n(&d->pub_seq, __ATOMIC_SEQ_CST)) { *t = t_; *per = p_; *field_line = f_; *pal = pl; return ok ? n_ : 0; }
    }
    return 0;
}
int aaf_hole(const aaf_t *d, float *field_line, int *valid, int *pal, double *pos) {
    for (int k = 0; k < 100; k++) {
        const uint32_t a = __atomic_load_n(&d->pub_seq, __ATOMIC_SEQ_CST);
        const int n_ = d->hl_n, v_ = d->hl_valid, pl = d->pal; const float f_ = d->hl_fl; const double p_ = d->hl_pos;
        if (!(a & 1) && a == __atomic_load_n(&d->pub_seq, __ATOMIC_SEQ_CST)) { *field_line = f_; *valid = v_; *pal = pl; *pos = p_; return n_; }
    }
    *field_line = 0; *valid = 0; *pal = 0; *pos = 0; return 0;
}
double aaf_head(const aaf_t *d) { return (double)(d->fb_n0 + d->fb_n) + d->slip; }
int aaf_row_time(const aaf_t *d, double *start, double *per, double *head) {
    if (!BI(anc_ok)) { *start = *per = *head = 0; return 0; }
    const double base = (double)BI(anc_mc) + (double)(OP - BI(anc_bin)) / 7.0;
    *start = base + 24.0 * d->lt_ls + LT_OFF; *per = 24.0 * d->L; *head = base + 24.0 * ((double)(d->fb_n0 + d->fb_n) + d->slip);
    return d->locked ? 1 : 2;
}
uint64_t aaf_mc64(const aaf_t *d, uint32_t mc) { return BI(anc_ok) ? BI(anc_mc) + (uint64_t)(int64_t)(int32_t)(mc - BI(anc_m32)) : 0; }
uint64_t aaf_health_events(const aaf_t *d) { return __atomic_load_n(&d->st.lock_losses, __ATOMIC_RELAXED) + __atomic_load_n(&d->st.relevel, __ATOMIC_RELAXED); }
void aaf_stats(const aaf_t *d, aaf_stats_t *st) {
    *st = d->st;
    st->locked = d->locked; st->vlock = d->vlock; st->pal = d->pal; st->line_us = d->L / US;
    st->sync_mhz = d->S * KF; st->blank_mhz = d->B * KF; st->tip_noise_mhz = sqrt((double)d->tipn2) * KF;
    st->snr_db = d->tipn2 > 0 && d->g > 0 ? 20 * log10(d->span_g * d->g / sqrt((double)d->tipn2)) : 0;
    st->sc_hz = d->bl_on ? d->bl_dph / (d->L / FS_SLOT) : 0;
    {
        // (The antenna read now. It was the one read more since the start: with the radio on A after an hour mostly on B,
        // the receiver's gain control was given B's last envelope, 150 from a moment of clipping, for as long as B was
        // not read - it took the gain to 0 and held it there for 10 s, the reads 2 of 127 in size (box log 2026-12-10).)
        const int a = d->st.share_b > 0.5;
        st->cn_db_a = d->rip[0] > 0.002f ? -20.0 * log10((double)d->rip[0]) - 3.0 : 0; st->cn_db_b = d->rip[1] > 0.002f ? -20.0 * log10((double)d->rip[1]) - 3.0 : 0;
        // (Reads under 4 in size leave the spread as it was (above): with the carrier gone and the gain not yet up -
        // pit mode, reads of 0 and 1 - the figure stayed the strong signal's, 33 dB, and the engine's lock watchdog,
        // which asks for a carrier without a picture, started the lock afresh every 3 s of it; live 2026-12-11.)
        if (d->envm[0] < 4.0f) st->cn_db_a = 0;
        if (d->envm[1] < 4.0f) st->cn_db_b = 0;
        for (int i = 0; i < 2; i++) { st->iq_a[i] = d->iq[i][0]; st->iq_b[i] = d->iq[i][1]; st->iq_ratio[i] = d->iq_r[i]; st->iq_corr[i] = d->iq_x[i]; }
        st->cn_db = a ? st->cn_db_b : st->cn_db_a; st->env_a = d->envm[0]; st->env_b = d->envm[1]; st->clip_pct = 100.0 * d->clipq;
        // (the pair stream: the envelope's figure is the combined samples' (cn_db); each chain's from the pairs - B's
        // read 0.0 dB there before, the envelope fed only as antenna A, live 2026-12-16)
        st->clip_a = st->clip_b = st->clip_pct; st->agc_ch = a; st->pf_m2m4_a = st->pf_snr_a; st->pf_m2m4_b = st->pf_snr_b;
        // (AAF_PFENV 2: each chain's envelope figure, the same measure as mode 59's for the same antenna - the pairs' M2M4
        // figures read 3 - 5 dB under it (pf_m2m4_a / _b), and the log showed them where mode 59 shows the envelope's. The
        // gain control (aa_fast_stats) takes the larger chain's read size and its share at a rail: it took chain A's
        // alone, and chain B, 8.6 dB stronger at 25 mW, sat at a rail 20 - 23 % of its reads - FUSION's sparkles,
        // explore/fusefault.)
        if (d->pf_live && st->pf_on && d->pf_envm >= 2) {
            st->clip_a = 100.0 * d->clipc[0]; st->clip_b = 100.0 * d->clipc[1];
            st->agc_ch = d->envm[1] > d->envm[0]; st->clip_pct = st->clip_a > st->clip_b ? st->clip_a : st->clip_b;
        } else if (d->pf_live && st->pf_on) { st->cn_db_a = st->pf_snr_a; st->cn_db_b = st->pf_snr_b; }
        st->weak_stage = d->wk_sig;
    // (A weak signal's lock has a picture when a field start was read from the broad pulses in the last second,
    // by this lock or the one before it: noise has none, an empty channel never shows one.)
    st->lev_ok = d->locked && (d->levq > 0.5f || (d->wkv && d->wv_seen && d->fb_n0 + d->fb_n - d->wv_seen < (int64_t)(1.0e6 * US)));
        st->fade = d->fade && !st->lev_ok && d->fb_n0 + d->fb_n < d->fade_end;
        // (and while the fade hold holds rows: the lock is not lost there, and a gain that follows the receiver's
        // noise up ends the hold - the noise is no longer under the level - after 0.4 s of the second asked for, live 2026-12-11)
        if (d->hold_ms > 0 && d->fd_us > 0 && d->fd_us <= 1000.0 * d->hold_ms) st->fade = 1;
    }
    st->burst_gain = d->g > 0 ? d->bl_amp / (0.5 * d->g) : 0; st->burst_noise = d->bl_amp > 0 ? sqrt(d->bl_n2) / d->bl_amp : 0; st->chroma_noise = d->cnz / 16.0;
}

#include "aaf_pairs.inc"
int aaf_reserve(int threads) { return aaf_work_reserve(threads) || pf_work_reserve(threads) ? -1 : 0; }
