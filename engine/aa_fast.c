// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// aa_fast: the lean decoder (aaf) inside the engine. See aa_fast.h.
#define _GNU_SOURCE
#include "aa_fast.h"
#include "aaf.h"
#include "aa_latdbg.h"
#include <errno.h>
#include <limits.h>
#include <linux/futex.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define FAST_NEON 1
#endif

#define COLS 720
#define ROWS AAF_MAX_FIELD_LINES
#define FRAME_MAX (78 + 2 * 4032)
// The queue from the reader: the decoder keeps a frame's memory until the frame after it is done (aaf.h), so of FQ
// slots the reader may fill FQ - 2 ahead of the one being decoded (1.6 ms of stream; more waiting means the decoder
// has stalled: the frame is dropped and counted).
#define FQ 8
typedef struct { size_t len; int fresh; int64_t t_rd, t_q; uint8_t buf[FRAME_MAX + 2]; } __attribute__((aligned(64))) fq_t;
static fq_t *fq;
static uint64_t fq_head, fq_tail;                     // (atomics: the reader writes head, the decoder tail)
static int fq_word, fq_sleep;                         // the futex word (counts frames queued), the decoder sleeps on it
static volatile int f_run, f_on;
static __thread int f_here;                          // (set on the decoding thread)
static pthread_t f_th;
static aaf_t *fd;
static aa_fast_field_fn f_field; static aa_fast_line_fn f_line; static void *f_user;
static void (*f_pin)(int), (*f_rt)(int); static int f_core, f_prio;
static uint8_t (*y720)[COLS], (*c720)[COLS];
static volatile uint64_t n_frames, n_dropped;
static uint64_t n_fields_;
#define LAT_GRID (400e6 / 8.4e6)                  // cycles of the radio's clock in a sample of the classic decoder's grid
static volatile double cpu_us, lat_us, lat_max;
// AA_FAST_PROF=1: where the thread's time goes (wall clock, ns): the whole aaf_frame call, of it the 720-column rows,
// the application's row call and its field call
static int prof_on; static int64_t pr_frame, pr_adapt, pr_line, pr_field; static volatile double pv_frame, pv_adapt, pv_line, pv_field;
// settings: wanted values and a count that says they changed
static ardsp_picture_t w_pic = {0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 0};
static volatile int w_colour = 1, w_sharp = 2, w_std, w_nosig, w_nr = 1, w_detail, w_glo = 20, w_ghi = 35, w_gslo = 5, w_gshi = 15, w_weak = 1, w_cr = 1, w_hold, w_gen = 1;
static int detail_now(void) { return getenv("AA_FAST_DETAIL") ? atoi(getenv("AA_FAST_DETAIL")) : w_detail > 2 ? 2 : w_detail; }   // (AA_FAST_DETAIL: a test's value holds; the menu's modes past CRISP are the classic's tests)

static long futex_(int *w, int op, int v) { return syscall(SYS_futex, w, op, v, NULL, NULL, 0); }

// ---------------------------------------------------------------- 780 -> 720 columns
// aaf's rows are 780 pixels of 67.5 ns from 8.975 us (PAL 9.775 us) after the sync edge; ardsp's and the
// application's are 720 from 9.0 us over 52.6 us (PAL: 10.1 us, 52.0 us). Luma: a cubic through four pixels
// (Catmull-Rom, weights in 1/128); colour: between two cells. Sixteen bytes at a time from small tables (5 KB a
// standard: they share the cache with the decoder's own): where the second of the four pixels sits in 32 bytes of
// the row, and the weights. A pixel beyond the row's ends counts as the end pixel: its weight is in that one's.
#define NB (COLS / 16)
typedef struct { uint16_t base; uint8_t idx[16], w[4][16]; } lblk_t;
typedef struct { uint16_t base; uint8_t ia[16], wb[16]; } cblk_t;
static lblk_t lm[2][NB]; static cblk_t cm[2][NB];
static int maps_init(void) {
    int bad = 0;
    for (int pal = 0; pal < 2; pal++) {
        const double a0 = pal ? 10.1 : 9.0, w = pal ? 52.0 : 52.6, f0 = pal ? 9.775 : 8.975, px = 0.0675;
        for (int b = 0; b < NB; b++) {
            lblk_t *L = &lm[pal][b]; cblk_t *C = &cm[pal][b];
            int base = 0;
            for (int k = 0; k < 16; k++) {
                const int i = 16 * b + k; const double x = (a0 + (i + 0.5) * w / COLS - f0) / px - 0.5;
                const int i0 = (int)floor(x); const double f = x - i0;
                if (!k) { base = i0 - 1; base = base < 0 ? 0 : base > AAF_COLS - 32 ? AAF_COLS - 32 : base; L->base = (uint16_t)base; }
                const double w0 = -f * (1 - f) * (1 - f) / 2, w1 = (2 - 5 * f * f + 3 * f * f * f) / 2, w3 = -f * f * (1 - f) / 2;
                int n0 = (int)lrint(-w0 * 128), n3 = (int)lrint(-w3 * 128), p1 = (int)lrint(w1 * 128), p2 = 128 + n0 + n3 - p1;
                if (i0 - 1 < 0) { p1 -= n0; n0 = 0; }                                   // (the row's ends)
                if (i0 + 2 > AAF_COLS - 1) { p2 -= n3; n3 = 0; }
                if (i0 + 1 > AAF_COLS - 1) { p1 += p2; p2 = 0; }
                L->idx[k] = (uint8_t)(i0 - base); L->w[0][k] = (uint8_t)n0; L->w[1][k] = (uint8_t)p1; L->w[2][k] = (uint8_t)p2; L->w[3][k] = (uint8_t)n3;
                bad |= i0 < 0 || i0 > AAF_COLS - 1 || i0 - base < 0 || i0 - base > 31 || n0 < 0 || n3 < 0 || p1 < 0 || p2 < 0 || p1 > 255 || p2 > 255;
                bad |= (n0 && i0 - 1 - base < 0) || (p2 && i0 + 1 - base > 31) || (n3 && i0 + 2 - base > 31);
            }
            for (int k = 0; k < 16; k++) {
                const int j = (16 * b + k) / 4; const double x = (a0 + (4 * j + 2) * w / COLS - f0) / (4 * px) - 0.5;
                int c0 = (int)floor(x); double f = x - c0;
                if (c0 < 0) { c0 = 0; f = 0; } else if (c0 >= AAF_COLS / 4 - 1) { c0 = AAF_COLS / 4 - 1; f = 0; }
                const int q = (int)lrint(f * 128);
                if (!k) { base = 4 * c0; base = base > AAF_COLS - 32 ? AAF_COLS - 32 : base; C->base = (uint16_t)base; }
                C->ia[k] = (uint8_t)(4 * c0 + (k & 1) - base); C->wb[k] = (uint8_t)q;
                bad |= 4 * c0 - base < 0 || 4 * c0 + 1 - base > 31 || (q && 4 * c0 + 5 - base > 31);
            }
        }
    }
    return bad ? -1 : 0;
}
static inline int tap(const uint8_t *s, int i) { return (unsigned)i < 32 ? s[i] : 0; }   // (as the table look-up: 0 beyond its 32 bytes)
// nr: the noise reduction over time (the menu's "Noise reduction"; the classic decoder's rule, aaf.c nr_row): out
// holds the row as the field before showed it, and the new value moves only part of a small difference towards it.
// nr 2: the weak signal's table (aaf_nr_strong: the classic's stronger filter under 15 dB C/N, with its weak-signal assist)
static const uint8_t *nr_step, *nr_rest, *nr_step_s, *nr_rest_s;
static void luma_720(const lblk_t *m, const uint8_t *in, uint8_t *out, int nr) {
#ifdef FAST_NEON
    const uint8x16x2_t T = vld1q_u8_x2(nr_rest); const uint8x16x3_t TS = vld1q_u8_x3(nr_rest_s);
#endif
    for (int b = 0; b < NB; b++, m++) {
        const uint8_t *s = in + m->base;
#ifdef FAST_NEON
        const uint8x16x2_t t = {{vld1q_u8(s), vld1q_u8(s + 16)}};
        const uint8x16_t i1 = vld1q_u8(m->idx), one = vdupq_n_u8(1);
        const uint8x16_t a = vqtbl2q_u8(t, vsubq_u8(i1, one)), p = vqtbl2q_u8(t, i1), q = vqtbl2q_u8(t, vaddq_u8(i1, one)), d = vqtbl2q_u8(t, vaddq_u8(i1, vdupq_n_u8(2)));
        const uint8x16_t w0 = vld1q_u8(m->w[0]), w1 = vld1q_u8(m->w[1]), w2 = vld1q_u8(m->w[2]), w3 = vld1q_u8(m->w[3]);
        const uint16x8_t pl = vmlal_u8(vmull_u8(vget_low_u8(p), vget_low_u8(w1)), vget_low_u8(q), vget_low_u8(w2)), ph = vmlal_high_u8(vmull_high_u8(p, w1), q, w2);
        const uint16x8_t nl = vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(w0)), vget_low_u8(d), vget_low_u8(w3)), nh = vmlal_high_u8(vmull_high_u8(a, w0), d, w3);
        uint8x16_t v = vqrshrn_high_n_u16(vqrshrn_n_u16(vqsubq_u16(pl, nl), 7), vqsubq_u16(ph, nh), 7);
        if (nr) { const uint8x16_t old = vld1q_u8(out + 16 * b), df = vabdq_u8(v, old), e = nr == 2 ? vqtbl3q_u8(TS, df) : vqtbl2q_u8(T, df); v = vbslq_u8(vcgtq_u8(v, old), vsubq_u8(v, e), vaddq_u8(v, e)); }
        vst1q_u8(out + 16 * b, v);
#else
        for (int k = 0; k < 16; k++) {
            const int i = m->idx[k], P = tap(s, i) * m->w[1][k] + tap(s, i + 1) * m->w[2][k], N = tap(s, i - 1) * m->w[0][k] + tap(s, i + 2) * m->w[3][k];
            int r = ((P > N ? P - N : 0) + 64) >> 7; if (r > 255) r = 255;
            if (nr) { const int old = out[16 * b + k], df = r - old; if (df >= -128 && df <= 127) r = old + (int8_t)(nr == 2 ? nr_step_s : nr_step)[df + 128]; }
            out[16 * b + k] = (uint8_t)r;
        }
#endif
    }
}
// (nr: the same rule on the colour row, Cb and Cr each against its own value of the field before: the classic
// decoder quiets its colour another way, with a gate on the subcarrier band's coherence, which this decoder has not)
static void chroma_720(const cblk_t *m, const uint8_t *in, uint8_t *out, int nr) {
#ifdef FAST_NEON
    const uint8x16x2_t T = vld1q_u8_x2(nr_rest); const uint8x16x3_t TS = vld1q_u8_x3(nr_rest_s);
#endif
    for (int b = 0; b < NB; b++, m++) {
        const uint8_t *s = in + m->base;
#ifdef FAST_NEON
        const uint8x16x2_t t = {{vld1q_u8(s), vld1q_u8(s + 16)}};
        const uint8x16_t ia = vld1q_u8(m->ia), wb = vld1q_u8(m->wb), wa = vsubq_u8(vdupq_n_u8(128), wb);
        const uint8x16_t a = vqtbl2q_u8(t, ia), c = vqtbl2q_u8(t, vaddq_u8(ia, vdupq_n_u8(4)));
        const uint16x8_t l = vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(wa)), vget_low_u8(c), vget_low_u8(wb)), h = vmlal_high_u8(vmull_high_u8(a, wa), c, wb);
        uint8x16_t v = vrshrn_high_n_u16(vrshrn_n_u16(l, 7), h, 7);
        if (nr) { const uint8x16_t old = vld1q_u8(out + 16 * b), df = vabdq_u8(v, old), e = nr == 2 ? vqtbl3q_u8(TS, df) : vqtbl2q_u8(T, df); v = vbslq_u8(vcgtq_u8(v, old), vsubq_u8(v, e), vaddq_u8(v, e)); }
        vst1q_u8(out + 16 * b, v);
#else
        for (int k = 0; k < 16; k++) {
            int r = (tap(s, m->ia[k]) * (128 - m->wb[k]) + tap(s, m->ia[k] + 4) * m->wb[k] + 64) >> 7;
            if (nr) { const int old = out[16 * b + k], df = r - old; if (df >= -128 && df <= 127) r = old + (int8_t)(nr == 2 ? nr_step_s : nr_step)[df + 128]; }
            out[16 * b + k] = (uint8_t)r;
        }
#endif
    }
}
// A row of the field buffers is written whole and was last touched a field ago: the cache lines that lie wholly in it
// are claimed without being read from memory first (DC ZVA, where the CPU has it with 64-byte blocks; AA_FAST_ZVA=0: not).
static int zva_on;
static void zva_init(void) {
    zva_on = 0;
#ifdef __aarch64__
    uint64_t v; __asm__("mrs %0, dczid_el0" : "=r"(v));
    zva_on = !(v & 16) && (v & 15) == 4 && !(getenv("AA_FAST_ZVA") && !atoi(getenv("AA_FAST_ZVA")));
#endif
}
static inline void row_claim(uint8_t *row) {
#ifdef __aarch64__
    if (!zva_on) return;
    uint8_t *a = (uint8_t *)(((uintptr_t)row + 63) & ~(uintptr_t)63), *const e = (uint8_t *)(((uintptr_t)row + COLS) & ~(uintptr_t)63);
    for (; a < e; a += 64) __asm__ volatile("dc zva, %0" : : "r"(a) : "memory");
#else
    (void)row;
#endif
}
// (With the noise reduction the luma row is read, not claimed: the next row's lines are asked for a line ahead.
// AA_FAST_NRCHK=1: every row also by the plain rule from the unfiltered row, the rows that differ counted.)
// (AA_FAST_NRWEAK=0: the weak signal's table never; AA_FAST_NRWEAKC=1: for the colour rows too)
static int nr_now, nr_chk, nr_weak = 1, nr_weakc; static uint64_t nr_rows, nr_bad;
static inline void rows_720(int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
    const int nm = nr_now && nr_weak && aaf_nr_strong(fd) ? 2 : 1; const uint8_t *const stp = nm == 2 ? nr_step_s : nr_step;
    if (!nr_now) { row_claim(y720[row]); luma_720(lm[pal], luma, y720[row], 0); }
    else {
        if (row + 1 < ROWS) for (int k = 0; k < COLS; k += 64) __builtin_prefetch(y720[row + 1] + k, 1);
        if (nr_chk) {
            uint8_t old[COLS], plain[COLS]; memcpy(old, y720[row], COLS);
            luma_720(lm[pal], luma, y720[row], nm); luma_720(lm[pal], luma, plain, 0);
            int bad = 0; for (int x = 0; x < COLS; x++) { const int df = plain[x] - old[x], r = df >= -128 && df <= 127 ? old[x] + (int8_t)stp[df + 128] : plain[x]; bad |= r != y720[row][x]; }
            nr_rows++; nr_bad += (uint64_t)bad;
        } else luma_720(lm[pal], luma, y720[row], nm);
    }
    if (row & 1) return;
    const int nmc = nm == 2 && nr_weakc ? 2 : 1;
    if (!nr_now) { row_claim(c720[row]); chroma_720(cm[pal], chroma, c720[row], 0); }
    else {
        if (row + 2 < ROWS) for (int k = 0; k < COLS; k += 64) __builtin_prefetch(c720[row + 2] + k, 1);
        if (nr_chk) {
            uint8_t old[COLS], plain[COLS]; memcpy(old, c720[row], COLS);
            chroma_720(cm[pal], chroma, c720[row], nmc); chroma_720(cm[pal], chroma, plain, 0);
            int bad = 0; for (int x = 0; x < COLS; x++) { const int df = plain[x] - old[x], r = df >= -128 && df <= 127 ? old[x] + (int8_t)(nmc == 2 ? nr_step_s : nr_step)[df + 128] : plain[x]; bad |= r != c720[row][x]; }
            nr_rows++; nr_bad += (uint64_t)bad;
        } else chroma_720(cm[pal], chroma, c720[row], nmc);
    }
}

// ---------------------------------------------------------------- the decoder's rows and fields
static void on_line(void *u, int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
    (void)u;
    if (row < 0 || row >= ROWS) return;
    pal = pal != 0;
    if (prof_on) {
        const int64_t a = aa_lat_ns();
        rows_720(row, luma, chroma, pal);
        const int64_t b = aa_lat_ns();
        if (f_line) f_line(f_user, row, y720[row], pal);
        pr_adapt += b - a; pr_line += aa_lat_ns() - b;
        return;
    }
    rows_720(row, luma, chroma, pal);
    if (!f_line) return;
    if (aa_lat_on && (row == 0 || row == 60 || row == 120 || row == 180 || row == 240 || row == 259)) {
        const int64_t t0 = aa_lat_ns(); f_line(f_user, row, y720[row], pal);
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_LINE);
        // (as ardsp's records, with the radio's clock in units of the 8.4 MS/s grid standing for its ring: line start, end, decoded up to)
        double ls, lp, lh; const int k = aaf_row_time(fd, &ls, &lp, &lh);
        if (lr) { lr->i = row; lr->v[0] = t0; lr->v[1] = aa_lat_ns(); lr->v[2] = (int64_t)(ls / LAT_GRID); lr->v[3] = (int64_t)((ls + lp) / LAT_GRID) + 1; lr->v[4] = (int64_t)(lh / LAT_GRID); lr->v[5] = k == 1; lr->v[6] = (int64_t)n_fields_; }
        return;
    }
    f_line(f_user, row, y720[row], pal);
}
static void on_field(void *u, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    n_fields_++;
    (void)u; (void)luma; (void)chroma;
    const int64_t a = prof_on ? aa_lat_ns() : 0;
    if (f_field) f_field(f_user, &y720[0][0], lines, pal, line_us, parity, no);
    if (prof_on) pr_field += aa_lat_ns() - a;
}
static void take_settings(int *gen) {
    const int g = w_gen; if (g == *gen) return;
    *gen = g;
    aaf_picture_t p; memcpy(&p, &w_pic, sizeof p);            // (the same fields in the same order: aaf.h)
    aaf_set_picture(fd, &p); aaf_set_colour(fd, w_colour); aaf_set_sharpness(fd, w_sharp); aaf_set_detail(fd, detail_now());
    { int g[4] = {w_glo, w_ghi, w_gslo, w_gshi}; const char *e = getenv("AA_FAST_CGATE");   // (AA_FAST_CGATE=0: no colour gate; =LO,HI: these thresholds at every level; =LO,HI,SLO,SHI: weak, strong - whatever the engine says)
      if (e) { int v[4]; const int k = sscanf(e, "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]);
          if (k == 4) memcpy(g, v, sizeof g); else if (k >= 2) { g[0] = g[2] = v[0]; g[1] = g[3] = v[1]; } else if (!atoi(e)) g[0] = g[1] = g[2] = g[3] = 0; }
      aaf_set_colour_gates(fd, g[0], g[1], g[2], g[3]); } aaf_set_standard(fd, w_std); aaf_set_nosignal(fd, w_nosig); aaf_set_weak(fd, w_weak); aaf_set_click_repair(fd, w_cr); aaf_set_fade_hold(fd, w_hold);
    nr_now = getenv("AA_FAST_NR") ? atoi(getenv("AA_FAST_NR")) != 0 : w_nr;   // (AA_FAST_NR: a test's value holds)
}
static int f_inline, in_gen; static unsigned in_k; static uint64_t nf_; static struct timespec c0_; static double wall_ns;
// (the engine's lock watchdog: aa_fast_retune, any thread; the decoder's thread does it before its next frame.
// AA_FAST_LWTEST=S (test): from S s after the start the status says "no lock" until the decoder was told to start
// afresh once - what the watchdog sees when a lock does not come back.)
static volatile int w_retune; static int lw_test_done; static double lw_test_s = -1, lw_test_t0;
void aa_fast_retune(void) { __atomic_add_fetch(&w_retune, 1, __ATOMIC_RELEASE); }
// Sound (aa_fast_set_audio, any thread; the decoder's thread takes it before its next frame): the decoder's block
// sums go to ardsp's sound ring and reader (dma_audio.inc), which the application plays as it does the classic's.
static volatile int w_audio; static int f_audio;
static void au_block(void *ctx, int64_t blk, int32_t re, int32_t im) { (void)ctx; ardsp_audio_ext(blk, re, im); }
#define AU_LVL_K 0.047                               // (kHz of the subcarrier's deviation a unit of the reader's level: a synthetic one of 300 kHz reads 6200 - 6450, eight recordings)
void aa_fast_set_audio(int khz) { w_audio = khz < 0 ? 0 : khz; ardsp_audio_ext_rate(khz > 0 ? AAF_AU_RATE : 0, AU_LVL_K); }
static inline void decode_one(fq_t *f, int *gen) {
    take_settings(gen);
    { static int seen; const int r = __atomic_load_n(&w_retune, __ATOMIC_ACQUIRE); if (r != seen) { seen = r; aaf_retune(fd); lw_test_done = 1; } }
    if (f->fresh) aaf_restart_soft(fd);                          // (a stream asked for anew: the picture's rows go on where they were, if the break was short)
    const int64_t t0 = aa_lat_on || prof_on || f_inline ? aa_lat_ns() : 0;
    { const int k = w_audio; if (k != f_audio) { f_audio = k; aaf_set_audio(fd, k, au_block, NULL); } }
    aaf_frame(fd, f->buf, f->len);
    const int64_t t1 = aa_lat_ns(); const double us = (double)(t1 - (f->t_rd ? f->t_rd : t0)) * 1e-3;   // (read() returned -> decoded, rows and fields handed on)
    if (prof_on) pr_frame += t1 - t0;
    if (f_inline) wall_ns += (double)(t1 - t0);
    lat_us += 0.01 * (us - lat_us); if (us > lat_max) lat_max = us;
    if (aa_lat_on) {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FRAME);
        // (the frame's first and last read on the radio's clock, from its two units' stamps; a frame without them: no record)
        uint32_t seq, m0, m1; uint16_t r0, r1; memcpy(&seq, f->buf + 4, 4); memcpy(&r0, f->buf + 44, 2); memcpy(&m0, f->buf + 46, 4); memcpy(&m1, f->buf + 50, 4); memcpy(&r1, f->buf + 54, 2);
        const uint64_t e1 = aaf_mc64(fd, m1), e0 = aaf_mc64(fd, m0);
        if (lr && r0 < 2016 && r1 < 2016 && e1 && e0) {
            const int64_t st = (int64_t)e0 - 24 * (r0 + r0 / 8), en = (int64_t)e1 + 24 * (2266 - (r1 + r1 / 8));
            lr->v[0] = f->t_rd; lr->v[1] = f->t_q; lr->v[2] = lr->v[4] = t0; lr->v[3] = lr->v[5] = t1; lr->v[6] = en; lr->v[7] = st;
            lr->v[8] = (int64_t)((double)st / LAT_GRID); lr->i = (int32_t)((int64_t)((double)en / LAT_GRID) - lr->v[8]); lr->v[9] = (int64_t)seq | (int64_t)4 << 32;
        }
    }
    n_frames++;
    if (!(++nf_ & 511)) {                                            // (the thread's CPU time; decoding on the reader thread: the calls' wall time)
        if (f_inline) { cpu_us = wall_ns / 512e3; wall_ns = 0; }
        else { struct timespec c1; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1); cpu_us = ((double)(c1.tv_sec - c0_.tv_sec) * 1e6 + (double)(c1.tv_nsec - c0_.tv_nsec) * 1e-3) / 512.0; c0_ = c1; }
        if (prof_on) { pv_frame = (double)pr_frame / 512e3; pv_adapt = (double)pr_adapt / 512e3; pv_line = (double)pr_line / 512e3; pv_field = (double)pr_field / 512e3; pr_frame = pr_adapt = pr_line = pr_field = 0; }
    }
}
static void *fast_main(void *arg) {
    (void)arg; f_here = 1;
    if (f_pin) f_pin(f_core);
    if (f_rt && f_prio > 0) f_rt(f_prio);
    int gen = 0; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0_);
    while (f_run) {
        const uint64_t t = fq_tail;
        if (t == __atomic_load_n(&fq_head, __ATOMIC_SEQ_CST)) {
            const int w = __atomic_load_n(&fq_word, __ATOMIC_SEQ_CST);
            __atomic_store_n(&fq_sleep, 1, __ATOMIC_SEQ_CST);
            if (t == __atomic_load_n(&fq_head, __ATOMIC_SEQ_CST) && f_run) futex_(&fq_word, FUTEX_WAIT_PRIVATE, w);
            __atomic_store_n(&fq_sleep, 0, __ATOMIC_SEQ_CST);
            continue;
        }
        decode_one(&fq[t % FQ], &gen);
        __atomic_store_n(&fq_tail, t + 1, __ATOMIC_SEQ_CST);
    }
    return NULL;
}

int aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio) {
    if (f_on) return 0;
    if (maps_init()) return -1;
    zva_init();
    fq = aligned_alloc(64, FQ * sizeof *fq); y720 = aligned_alloc(64, (size_t)ROWS * COLS); c720 = aligned_alloc(64, (size_t)ROWS * COLS);
    fd = aaf_new(on_field, NULL);
    nr_step = aaf_nr_table(0); nr_rest = aaf_nr_table(1); nr_step_s = aaf_nr_table(2); nr_rest_s = aaf_nr_table(3);
    nr_weak = getenv("AA_FAST_NRWEAK") ? atoi(getenv("AA_FAST_NRWEAK")) != 0 : 1; nr_weakc = getenv("AA_FAST_NRWEAKC") ? atoi(getenv("AA_FAST_NRWEAKC")) != 0 : 0; nr_chk = getenv("AA_FAST_NRCHK") != NULL; nr_rows = nr_bad = 0; nr_now = 0;
    if (!fq || !y720 || !c720 || !fd) { free(fq); free(y720); free(c720); if (fd) aaf_free(fd); fq = NULL; y720 = c720 = NULL; fd = NULL; return -1; }
    memset(fq, 0, FQ * sizeof *fq); memset(y720, 16, (size_t)ROWS * COLS); memset(c720, 128, (size_t)ROWS * COLS);
    aaf_set_line_cb(fd, on_line); f_audio = 0;
    aaf_prepare(w_colour, w_sharp, detail_now());                 // (the filter tables of the settings it will be given)
    if (getenv("AA_FAST_IQ")) aaf_set_iqbal(fd, atoi(getenv("AA_FAST_IQ")));              // (test switches: 0 / 1 / 2; colour smoothing 0 / 1)
    if (getenv("AA_FAST_CSMOOTH")) aaf_set_csmooth(fd, atoi(getenv("AA_FAST_CSMOOTH")));
    prof_on = getenv("AA_FAST_PROF") && atoi(getenv("AA_FAST_PROF"));
    lw_test_s = getenv("AA_FAST_LWTEST") ? atof(getenv("AA_FAST_LWTEST")) : -1; lw_test_done = 0; lw_test_t0 = (double)aa_lat_ns() * 1e-9;
    f_field = field; f_line = line; f_user = user; f_pin = pin; f_core = core; f_rt = rt; f_prio = prio;
    fq_head = fq_tail = 0; fq_word = 0; n_frames = n_dropped = 0; cpu_us = lat_us = lat_max = 0;
    // On the reader thread, frame by frame as read (the default: no hand-over, no second thread to wake), or on a
    // thread of its own behind a queue (AA_FAST_THREAD=1)
    f_inline = !(getenv("AA_FAST_THREAD") && atoi(getenv("AA_FAST_THREAD"))); in_gen = 0; in_k = 0; nf_ = 0; wall_ns = 0;
    if (f_inline) { f_on = 1; return 0; }
    f_run = 1;
    if (pthread_create(&f_th, NULL, fast_main, NULL)) { f_run = 0; aaf_free(fd); fd = NULL; free(fq); free(y720); free(c720); fq = NULL; y720 = c720 = NULL; return -1; }
    f_on = 1;
    return 0;
}
void aa_fast_stop(void) {
    if (!f_on) return;
    f_on = 0;
    if (!f_inline) {
        f_run = 0;
        __atomic_add_fetch(&fq_word, 1, __ATOMIC_SEQ_CST); futex_(&fq_word, FUTEX_WAKE_PRIVATE, 1);
        pthread_join(f_th, NULL);
    }
    if (nr_chk) fprintf(stderr, "fast: noise reduction check: %llu rows, %llu differ from the plain rule\n", (unsigned long long)nr_rows, (unsigned long long)nr_bad);
    aaf_free(fd); fd = NULL; free(fq); fq = NULL; free(y720); free(c720); y720 = c720 = NULL;
}
int aa_fast_on(void) { return f_on; }
int aa_fast_here(void) { return f_here; }
int aa_fast_push(const uint8_t *p, size_t len, int64_t t_rd, int fresh) {
    if (!f_on) return -2;
    if (len < FRAME_MAX || memcmp(p, "AAD1", 4) || p[24] != 59 || p[27] < 5) return -2;
    len = FRAME_MAX;
    if (f_inline) {                                                  // (two frames' memory in turn: the decoder still reads the one before)
        fq_t *f = &fq[in_k++ & 1];
        f->len = len; f->fresh = fresh; f->t_rd = t_rd; f->t_q = 0; memcpy(f->buf, p, len);
        f_here = 1; decode_one(f, &in_gen); f_here = 0;
        return 0;
    }
    const uint64_t h = fq_head;
    if (h - __atomic_load_n(&fq_tail, __ATOMIC_SEQ_CST) >= FQ - 2) { n_dropped++; return -1; }
    fq_t *f = &fq[h % FQ];
    f->len = len; f->fresh = fresh; f->t_rd = t_rd ? t_rd : aa_lat_ns(); memcpy(f->buf, p, len); f->t_q = aa_lat_on ? aa_lat_ns() : 0;
    __atomic_store_n(&fq_head, h + 1, __ATOMIC_SEQ_CST);
    __atomic_add_fetch(&fq_word, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&fq_sleep, __ATOMIC_SEQ_CST)) futex_(&fq_word, FUTEX_WAKE_PRIVATE, 1);
    return 0;
}
const uint8_t *aa_fast_chroma(void) { return c720 ? &c720[0][0] : NULL; }
void aa_fast_set_picture(const ardsp_picture_t *p) { w_pic = *p; w_gen++; }
// (the new setting's filter tables are worked out here, on the caller's thread, before the decoder is told)
void aa_fast_set_colour(int on) { w_colour = on != 0; if (f_on) aaf_prepare(w_colour, w_sharp, detail_now()); w_gen++; }
void aa_fast_set_sharpness(int level) { w_sharp = level; if (f_on) aaf_prepare(w_colour, w_sharp, detail_now()); w_gen++; }
void aa_fast_set_chroma_gate(int lo, int hi) { w_glo = w_gslo = lo; w_ghi = w_gshi = hi; w_gen++; }   // (one gate at every level)
void aa_fast_set_chroma_gates(int lo, int hi, int slo, int shi) { w_glo = lo; w_ghi = hi; w_gslo = slo; w_gshi = shi; w_gen++; }
void aa_fast_set_detail(int mode) { w_detail = mode < 0 ? 0 : mode; if (f_on) aaf_prepare(w_colour, w_sharp, detail_now()); w_gen++; }
void aa_fast_set_standard(int mode) { w_std = mode; w_gen++; }
void aa_fast_set_nosignal(int mode) { w_nosig = mode; w_gen++; }
void aa_fast_set_weak_assist(int mode) { w_weak = mode != 0; w_gen++; }
void aa_fast_set_click_repair(int on) { w_cr = on != 0; w_gen++; }
void aa_fast_set_fade_hold(int ms) { w_hold = ms; w_gen++; }
void aa_fast_set_noise_reduction(int on) { w_nr = on != 0; w_gen++; }

// The decoder's figures as the engine's loops read ardsp's. samples: reads decoded (the stream's watchdog compares
// them with the reads that came; ardsp counts picture samples on its 8.40 MS/s grid, 9/16 of the reads); cn_db: the envelope's spread as ardsp takes it; amp: the mean read size.
void aa_fast_stats(ardsp_stats_t *st) {
    memset(st, 0, sizeof *st); st->lost_why = "";
    if (!f_on || !fd) return;
    aaf_stats_t a; aaf_stats(fd, &a);
    const double sb = a.share_b < 0 ? 0 : a.share_b > 1 ? 1 : a.share_b;       // (the antennas as the radio reads them now, not since the start: aaf_stats)
    st->samples = a.units * 1134; st->lines = a.lines; st->hsyncs = a.hsyncs; st->coasted = a.lines - a.hsyncs; st->fields = a.fields;
    st->hlost = a.lock_losses; st->locked = a.locked && a.vlock; st->pal = a.pal; st->last_field_lines = a.pal ? 312 : 262; st->lev_ok = a.lev_ok; st->weak_active = a.weak_stage > 0;
    st->solid = st->locked && a.lev_ok; st->line_us = a.line_us; st->sync_mhz = a.sync_mhz; st->gap_mhz = a.sync_mhz - a.blank_mhz;
    st->wrap_mhz = 11.2; st->burst_mhz = a.burst_gain * 0.5 * (a.sync_mhz - a.blank_mhz); st->cn_db = a.cn_db;
    st->amp = (1.0 - sb) * a.env_a + sb * a.env_b; st->fade = a.fade; st->clip_pct = a.clip_pct; st->amp_ch[0] = a.env_a; st->amp_ch[1] = a.env_b;
    st->stage = a.locked ? 3 : 2; st->vlock = a.vlock; st->syncq = st->edgeq = a.lines ? (float)((double)a.hsyncs / (double)a.lines) : 0;
    st->sync32 = st->locked ? 32 : 0; st->syncq_n = a.lines; st->dma_restarts = a.restarts;
    if (lw_test_s > 0 && !lw_test_done && (double)aa_lat_ns() * 1e-9 - lw_test_t0 >= lw_test_s) { st->locked = 0; st->solid = 0; st->vlock = 0; }
}
// As ardsp_line_timing / ardsp_hole / ardsp_ring_head give them to the engine (the line's time is on the radio's own
// cycle count here: ardsp_rdiv_off is 0 for it; places in samples of the 8.4 MS/s grid, as the engine counts them)
#define SLOT_TO_OUT (8.4e6 / (400e6 / 24.0))
int aa_fast_line_timing(double *t, double *per, int *field_line, int *pal) { if (!f_on || !fd) { *t = *per = 0; *field_line = -1; *pal = 0; return 0; } return aaf_line_timing(fd, t, per, field_line, pal); }
int aa_fast_hole(float *field_line, int *valid, int *pal, double *pos) {
    if (!f_on || !fd) { *field_line = 0; *valid = 0; *pal = 0; *pos = 0; return 0; }
    const int n = aaf_hole(fd, field_line, valid, pal, pos); *pos *= SLOT_TO_OUT; return n;
}
int64_t aa_fast_head(void) { return f_on && fd ? (int64_t)(aaf_head(fd) * SLOT_TO_OUT) : 0; }
void aa_fast_info(aa_fast_info_t *i) {
    memset(i, 0, sizeof *i);
    if (!f_on || !fd) return;
    aaf_stats_t a; aaf_stats(fd, &a);
    i->frames = n_frames; i->dropped = n_dropped; i->restarts = a.restarts; i->cpu_us = cpu_us; i->lat_us = lat_us; i->lat_max_us = lat_max; lat_max = 0;
    i->prof[0] = pv_frame; i->prof[1] = pv_adapt; i->prof[2] = pv_line; i->prof[3] = pv_field;
    i->queued = (int)(__atomic_load_n(&fq_head, __ATOMIC_SEQ_CST) - __atomic_load_n(&fq_tail, __ATOMIC_SEQ_CST));
    i->holes = a.holes; i->held_rows = a.held_rows; i->video_snr_db = a.snr_db; i->burst_noise = a.burst_noise; i->cn_a = a.cn_db_a; i->cn_b = a.cn_db_b; i->sc_hz = a.sc_hz; i->colour = a.colour_locked; i->weak_stage = a.weak_stage;
    for (int k = 0; k < 2; k++) { i->iq_a[k] = a.iq_a[k]; i->iq_b[k] = a.iq_b[k]; }
}
