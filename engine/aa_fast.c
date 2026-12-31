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
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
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
#define FQ 32                                         // (mode 59: 8 as before (FQ_59); the pair stream all 32, 6.5 ms)
#define FQ_59 8
typedef struct { size_t len; int fresh; int64_t t_rd, t_q; uint8_t buf[FRAME_MAX + 2]; } __attribute__((aligned(64))) fq_t;
static fq_t *fq;
static uint64_t fq_head, fq_tail;                     // (atomics: the reader writes head, the decoder tail)
// (which buffer an entry's frame is in. The reader takes the buffer freed last - the frame decoded the one before the
// last, whose lines are still in the caches - not the next of the 32 in turn: going round all of them, 260 KB of the
// pair stream's frames, pushed the decoder's own memory out of the 512 KB L3 - its first stages were twice as slow
// live as on the bench, 2026-12-15. The decoder keeps the frame before the one it decodes, so that one is not free.)
static uint8_t fq_bi[FQ];
static int fq_take(uint64_t h, uint64_t t) {
    const uint64_t u0 = t ? t - 1 : 0; uint32_t used = 0;
    for (uint64_t i = u0; i < h; i++) used |= 1u << fq_bi[i % FQ];
    const uint64_t lo = h >= FQ ? h - FQ : 0;
    for (uint64_t i = u0; i-- > lo;) if (!(used & 1u << fq_bi[i % FQ])) return fq_bi[i % FQ];
    for (int b = 0; b < FQ; b++) if (!(used & 1u << b)) return b;
    return -1;
}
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
// The pair stream's cost governor (AA_PAIR_GOV=0: off). A unit that would not fit is decoded the cheap way, not dropped:
// its two-antenna unit as one chain, the better by C/N (aaf_pair_cheap) - when frames wait behind it (AA_PAIR_GOV_Q,
// default 2: the queue's mark), or when the decoding thread's time would pass AA_PAIR_GOV_LOAD (default 0.90) of the
// stream's time (a credit: the share of each frame's period less the frame's time, kept between -4 and +2 periods - a
// real-time thread over 95 % of its core is stopped 50 ms a second, sched_rt_runtime_us; dual units live took 94 %,
// 2026-12-16). Behind all the same (a stall), it catches up: with AA_PAIR_GOV_SKIP (default 6) frames waiting, the
// oldest are left out, 3 at most at a time (a gap the decoder fills, up to 4 units; more starts its slots afresh) - read
// -> decoded back near one frame within a few, where a full queue had held 7 - 10 ms for good (p28). Less delay, never
// more: a cheap unit takes less time than the one it stands for.
static int gv_on, gv_q = 2, gv_skip = 6; static double gv_load = 0.90, gv_credit, gv_ld;
static volatile double gv_per;                         // (the frames' period, us: the reader's pushes, smoothed)
static int64_t gv_tpush;
static volatile uint64_t gv_queue, gv_budget, gv_skipped;
#define LH_N 4096                                      // (read -> decoded in 5 us bins, to 20 ms: p99)
static uint32_t lat_h[LH_N], lat_ha[LH_N]; static double lat_sa, lat_mxa; static uint64_t lat_na;
static double lh_p99(const uint32_t *h) { uint64_t n = 0, c = 0; for (int i = 0; i < LH_N; i++) n += h[i]; if (!n) return 0; int i = 0; while (i < LH_N - 1 && (c += h[i]) * 100 < 99 * n) i++; return 5.0 * (i + 1); }
// AA_FAST_PROF=1: where the thread's time goes (wall clock, ns): the whole aaf_frame call, of it the 720-column rows,
// the application's row call and its field call
static int prof_on; static int64_t pr_frame, pr_adapt, pr_line, pr_field; static volatile double pv_frame, pv_adapt, pv_line, pv_field;
// settings: wanted values and a count that says they changed
static ardsp_picture_t w_pic = {0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 0};
static volatile int w_colour = 1, w_sharp = 2, w_std, w_nosig, w_nr = 1, w_detail, w_glo = 20, w_ghi = 35, w_gslo = 5, w_gshi = 15, w_weak = 1, w_cr = 1, w_hold, w_gen = 1;
static int detail_now(void) { return getenv("AA_FAST_DETAIL") ? atoi(getenv("AA_FAST_DETAIL")) : w_detail > 2 ? 2 : w_detail; }   // (AA_FAST_DETAIL: a test's value holds; the menu's modes past CRISP are the classic's tests)

static long futex_(int *w, int op, int v) { return syscall(SYS_futex, w, op, v, NULL, NULL, 0); }
// AA_FAST_SPIN_US (default 0: off): a thread that finds its queue empty (the decoder, the rows thread; the pair
// pipeline's second stage through aaf_set_pair_spin) waits for the next item up to that long on its core before it
// sleeps on its futex: the hand-on then takes no wake-up (no IPI, no idle exit on the woken core). Bounded: when the
// stream stops, the threads sleep as before. No latency added (it only replaces a sleep).
static int spin_us; static volatile uint64_t f_spun, f_slept, r_spun, r_slept;
static inline void cpu_relax_(void) {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}
static int spin_ne(const uint64_t *w, uint64_t v, const volatile int *run) {   // (1: *w moved within spin_us)
    if (spin_us <= 0) return 0;
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); const int64_t end = (int64_t)t.tv_sec * 1000000000 + t.tv_nsec + (int64_t)spin_us * 1000;
    for (int i = 1;; i++) {
        if (__atomic_load_n(w, __ATOMIC_ACQUIRE) != v) return 1;
        if (!*run) return 0;
        if (!(i & 31)) { clock_gettime(CLOCK_MONOTONIC, &t); if ((int64_t)t.tv_sec * 1000000000 + t.tv_nsec > end) return 0; }
        cpu_relax_();
    }
}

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
static int f_stg;   // (AA_PAIR_STAGES: the callbacks' time as their own stage)
static int f_mid = -9;   // (the pipeline's middle stage: its core, -9 none - aa_fast_start)
// The pair stream: the rows (to 720 columns, the application's row call: NV12 into the screen's buffer) and the
// fields' calls on a thread of their own, core AA_PAIR_ROWS_CORE (2: the decoder is on 1, the USB interrupts on 0 and
// 3; -1: on the decoder's thread as before), in order behind a ring. Live they took 23 us of the decoder's 213 a frame, 2026-12-15. The rows
// are read from the decoder's field (it writes a row again a field later); a row waits for the thread to wake (tens of
// us) - the decoder's thread only puts it in the ring and, if the thread sleeps, wakes it.
typedef struct { int kind, row, pal, lines, parity; const uint8_t *l, *c; double line_us; uint64_t no; } rmsg_t;
#define RQ 1024
static rmsg_t *rq; static uint64_t rq_head, rq_tail; static int rq_word, rq_sleep, r_on; static volatile int r_run; static pthread_t r_th;
static int r_core = 2; static volatile uint64_t r_dropped, r_fdropped, r_wakes;
static void on_line_(void *u, int row, const uint8_t *luma, const uint8_t *chroma, int pal);
static void field_call(int lines, int pal, double line_us, int parity, uint64_t no);
static int rq_put(const rmsg_t *m) {
    const uint64_t h = rq_head;
    if (h - __atomic_load_n(&rq_tail, __ATOMIC_ACQUIRE) >= RQ) {
        // (a row: dropped, the screen keeps the one before; a field's call too - the application's thread is held up
        // (a display being set up, a lock): the decoder must not wait for it, or the stream's frames are lost instead)
        if (m->kind == 0) r_dropped++; else r_fdropped++;
        return -1;
    }
    rq[h % RQ] = *m;
    __atomic_store_n(&rq_head, h + 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&rq_sleep, __ATOMIC_SEQ_CST)) { __atomic_add_fetch(&rq_word, 1, __ATOMIC_SEQ_CST); futex_(&rq_word, FUTEX_WAKE_PRIVATE, 1); r_wakes++; }
    return 0;
}
static void *rows_main(void *arg) {
    (void)arg; f_here = 1;
    if (f_pin && r_core >= 0) f_pin(r_core);
    if (f_rt && f_prio > 0) f_rt(f_prio);
    while (1) {
        const uint64_t t = rq_tail;
        if (t == __atomic_load_n(&rq_head, __ATOMIC_SEQ_CST)) {
            if (!r_run) break;
            if (spin_ne(&rq_head, t, &r_run)) { r_spun++; continue; }
            r_slept++;
            const int w = __atomic_load_n(&rq_word, __ATOMIC_SEQ_CST);
            __atomic_store_n(&rq_sleep, 1, __ATOMIC_SEQ_CST);
            if (t == __atomic_load_n(&rq_head, __ATOMIC_SEQ_CST) && r_run) futex_(&rq_word, FUTEX_WAIT_PRIVATE, w);
            __atomic_store_n(&rq_sleep, 0, __ATOMIC_SEQ_CST);
            continue;
        }
        const rmsg_t m = rq[t % RQ];
        if (m.kind == 0) on_line_(NULL, m.row, m.l, m.c, m.pal); else field_call(m.lines, m.pal, m.line_us, m.parity, m.no);
        __atomic_store_n(&rq_tail, t + 1, __ATOMIC_RELEASE);
    }
    return NULL;
}
static void on_line_(void *u, int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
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
static void on_line(void *u, int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
    if (r_on) {
        const int st_ = f_stg ? aaf_stage_mark(fd, 11) : 0;
        const rmsg_t m = {0, row, pal, 0, 0, luma, chroma, 0, 0}; rq_put(&m);
        if (f_stg) aaf_stage_mark(fd, st_);
        return;
    }
    if (!f_stg) { on_line_(u, row, luma, chroma, pal); return; }
    const int st_ = aaf_stage_mark(fd, 11); on_line_(u, row, luma, chroma, pal); aaf_stage_mark(fd, st_);
}
static void field_call(int lines, int pal, double line_us, int parity, uint64_t no) {
    const int64_t a = prof_on ? aa_lat_ns() : 0;
    if (f_field) f_field(f_user, &y720[0][0], lines, pal, line_us, parity, no);
    if (prof_on) pr_field += aa_lat_ns() - a;
}
static void on_field(void *u, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    n_fields_++;
    const int st_ = f_stg ? aaf_stage_mark(fd, 11) : 0;              // (the application's field call: its own stage)
    (void)u; (void)luma; (void)chroma;
    if (r_on) { const rmsg_t m = {1, 0, pal, lines, parity, NULL, NULL, line_us, no}; rq_put(&m); }
    else field_call(lines, pal, line_us, parity, no);
    if (f_stg) aaf_stage_mark(fd, st_);
}
// AA_PAIR_STAGES: the window's slowest frame (its time, the stage that held it), the longest wait in the queue, the
// deepest queue, frames over 1 ms (aa_fast_stage_line)
static double sw_dur, sw_wait, sw_st[AAF_STAGES]; static int sw_depth; static uint64_t sw_n1ms, sw_n5ms;
// (AA_PAIR_STAGES: what happens around the drops - the first EVN events since the start, printed with the next stage
// line: D a frame dropped at the queue (its depth), S a frame decoded in over 1 ms (the stage that held it), P the
// decoder not running for over 1 ms with frames waiting (another thread had its core), ms since aa_fast_start)
#define EVN 48
static struct { float ms, v, cpu; char k; int8_t st; } ev[EVN]; static volatile int ev_n; static int ev_shown; static int64_t ev_t0;
static void ev_add(char k, double v, int st, double cpu) {
    const float ms = (float)((double)(aa_lat_ns() - ev_t0) * 1e-6);
    if (k == 'D') { const int l = ev_n - 1; if (l >= 0 && l < EVN && ev[l].k == 'D' && ms - ev[l].cpu < 5) { ev[l].v += 1; ev[l].cpu = ms; return; } v = 1; cpu = ms; }   // (a run of drops: one event, its count; cpu: the last one's time)
    const int i = __atomic_fetch_add(&ev_n, 1, __ATOMIC_RELAXED); if (i < EVN) { ev[i].ms = (float)((double)(aa_lat_ns() - ev_t0) * 1e-6); ev[i].v = (float)v; ev[i].cpu = (float)cpu; ev[i].k = k; ev[i].st = (int8_t)st; } }
static int64_t th_cpu_ns(void) { struct timespec c; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c); return (int64_t)c.tv_sec * 1000000000 + c.tv_nsec; }
// AA_PAIR_STAGES=1: the decoder's time per stage over the last call's interval, us a frame (the engine's 5 s line)
int aa_fast_stage_line(char *buf, size_t n) {
    if (!f_on || !fd) return 0;
    static double prev[AAF_STAGES]; static uint64_t pf; double us[AAF_STAGES]; uint64_t fr;
    aaf_stage_get(fd, us, &fr); if (fr == pf) return 0;
    static const char *nm[AAF_STAGES] = {"entry", "m59 phase", "m59 timeline", "m59 demod", "m59 order", "line end", "m59 special", "groups", "tracker", "luma", "chroma", "field/app", "fusion", "phases", "steps", "slots", "place", "blocks", "turn+places", "gap fill", "unwrap", "beat check", "fill", "natives", "phase fit", "refit"};
    const double k = 1.0 / (double)(fr - pf); double tot = 0; size_t o = 0;
    for (int i = 0; i < AAF_STAGES; i++) tot += us[i] - prev[i];
    o += (size_t)snprintf(buf + o, n - o, "%.1f us a frame:", tot * k);
    for (int i = 0; i < AAF_STAGES && o < n; i++) if (us[i] - prev[i] > 0) o += (size_t)snprintf(buf + o, n - o, " %s %.1f", nm[i], (us[i] - prev[i]) * k);
    memcpy(prev, us, sizeof prev); pf = fr;
    aaf_stats_t a; aaf_stats(fd, &a);                             // (and whether it makes fields: all, without a lock, locks)
    if (o < n) {                                                  // (the window's slowest frame and its two biggest stages; the queue)
        int i1 = 0, i2 = 1;
        for (int i = 0; i < AAF_STAGES; i++) if (sw_st[i] > sw_st[i1]) i1 = i;
        if (i2 == i1) i2 = 0;
        for (int i = 0; i < AAF_STAGES; i++) if (i != i1 && sw_st[i] > sw_st[i2]) i2 = i;
        o += (size_t)snprintf(buf + o, n - o, "; slowest frame %.0f us (%s %.0f, %s %.0f), %llu over 1 ms; queue: deepest %d, longest wait %.0f us, %llu waited over 5 ms",
                              sw_dur, nm[i1], sw_st[i1], nm[i2], sw_st[i2], (unsigned long long)sw_n1ms, sw_depth, sw_wait, (unsigned long long)sw_n5ms);
        sw_dur = sw_wait = 0; sw_depth = 0; sw_n1ms = sw_n5ms = 0; memset(sw_st, 0, sizeof sw_st);
    }
    {   const int ne = ev_n < EVN ? ev_n : EVN;
        if (ev_shown < ne && o < n) {
            o += (size_t)snprintf(buf + o, n - o, "; events (ms since the start):");
            for (; ev_shown < ne && o + 40 < n; ev_shown++) {
                if (ev[ev_shown].k == 'S') o += (size_t)snprintf(buf + o, n - o, " S%.0f:%.0fus/%s/cpu%.0f", ev[ev_shown].ms, ev[ev_shown].v, ev[ev_shown].st >= 0 ? nm[ev[ev_shown].st] : "?", ev[ev_shown].cpu);
                else if (ev[ev_shown].k == 'P') o += (size_t)snprintf(buf + o, n - o, " P%.0f:%.1fms/q%d", ev[ev_shown].ms, ev[ev_shown].v * 1e-3, ev[ev_shown].st);
                else if (ev[ev_shown].k == 'O') o += (size_t)snprintf(buf + o, n - o, " O%.0f:%.0fus", ev[ev_shown].ms, ev[ev_shown].v);
                else if (ev[ev_shown].k == 'K') o += (size_t)snprintf(buf + o, n - o, " K%.0f:%.0f", ev[ev_shown].ms, ev[ev_shown].v);
                else o += (size_t)snprintf(buf + o, n - o, " D%.0f-%.0f:%.0f", ev[ev_shown].ms, ev[ev_shown].cpu, ev[ev_shown].v);
            }
            if (ev_n > EVN && ev_shown == EVN) { o += (size_t)snprintf(buf + o, n - o, " (+%d more)", ev_n - EVN); ev_shown++; }
        }
    }
    if (r_on && o < n) o += (size_t)snprintf(buf + o, n - o, "; rows thread: core %d, %llu wakes, %llu rows and %llu field calls dropped (ring full)", r_core, (unsigned long long)r_wakes, (unsigned long long)r_dropped, (unsigned long long)r_fdropped);
    if (spin_us > 0 && o < n) o += (size_t)snprintf(buf + o, n - o, "; spin %d us: decoder %llu spun / %llu slept, rows %llu / %llu, second stage %llu / %llu",
                                                 spin_us, (unsigned long long)f_spun, (unsigned long long)f_slept, (unsigned long long)r_spun, (unsigned long long)r_slept, (unsigned long long)a.pf_pipe_spun, (unsigned long long)a.pf_pipe_slept);
    if (gv_on && o < n) o += (size_t)snprintf(buf + o, n - o, "; governor: %llu units as one chain (%llu weak class), asked %llu queue / %llu budget, %llu frames skipped, load %.0f %%, period %.1f us",
                                         (unsigned long long)a.pf_gov_units, (unsigned long long)a.pf_gov_weak, (unsigned long long)gv_queue, (unsigned long long)gv_budget, (unsigned long long)gv_skipped, 100 * gv_ld, gv_per);
    if (o < n) o += (size_t)snprintf(buf + o, n - o, "; fields %llu (no lock %llu), locked %d, lock losses %llu, restarts %llu, retunes %llu, slot restarts %llu, gaps filled %llu",
                                     (unsigned long long)a.fields, (unsigned long long)a.nosig_fields, a.locked, (unsigned long long)a.lock_losses, (unsigned long long)a.restarts, (unsigned long long)a.retunes, (unsigned long long)a.pf_gaps, (unsigned long long)a.pf_fills);
    return 1;
}
// (A standard chosen while a picture of the other one is locked holds at once: the lock starts afresh and
// the search takes only the chosen one. It was asked only at the next search, so the old picture stayed.)
static void std_now(void) {
    aaf_set_standard(fd, w_std); if (!w_std) return;
    aaf_stats_t a; aaf_stats(fd, &a); if (a.locked && (w_std == 2) != !!a.pal) aaf_retune(fd);
}
static void take_settings(int *gen) {
    const int g = w_gen; if (g == *gen) return;
    *gen = g; aaf_pipe_sync(fd);                                 // (the pipeline's second stage done before its settings move)
    aaf_picture_t p; memcpy(&p, &w_pic, sizeof p);            // (the same fields in the same order: aaf.h)
    aaf_set_picture(fd, &p); aaf_set_colour(fd, w_colour); aaf_set_sharpness(fd, w_sharp); aaf_set_detail(fd, detail_now());
    { int g[4] = {w_glo, w_ghi, w_gslo, w_gshi}; const char *e = getenv("AA_FAST_CGATE");   // (AA_FAST_CGATE=0: no colour gate; =LO,HI: these thresholds at every level; =LO,HI,SLO,SHI: weak, strong - whatever the engine says)
      if (e) { int v[4]; const int k = sscanf(e, "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]);
          if (k == 4) memcpy(g, v, sizeof g); else if (k >= 2) { g[0] = g[2] = v[0]; g[1] = g[3] = v[1]; } else if (!atoi(e)) g[0] = g[1] = g[2] = g[3] = 0; }
      aaf_set_colour_gates(fd, g[0], g[1], g[2], g[3]); } std_now(); aaf_set_nosignal(fd, w_nosig); aaf_set_weak(fd, w_weak); aaf_set_click_repair(fd, w_cr); aaf_set_fade_hold(fd, w_hold);
    nr_now = getenv("AA_FAST_NR") ? atoi(getenv("AA_FAST_NR")) != 0 : w_nr;   // (AA_FAST_NR: a test's value holds)
}
static int f_inline, f_want_thread, in_gen;
void aa_fast_want_thread(int on) { f_want_thread = on; } static unsigned in_k; static uint64_t nf_; static struct timespec c0_; static double wall_ns;
// (the engine's lock watchdog: aa_fast_retune, any thread; the decoder's thread does it before its next frame.
// AA_FAST_LWTEST=S (test): from S s after the start the status says "no lock" until the decoder was told to start
// afresh once - what the watchdog sees when a lock does not come back.)
static volatile int w_retune; static int lw_test_done; static double lw_test_s = -1, lw_test_t0;
void aa_fast_retune(void) { __atomic_add_fetch(&w_retune, 1, __ATOMIC_RELEASE); }
// Sound (aa_fast_set_audio, any thread; the decoder's thread takes it before its next frame): the decoder's block
// sums go to ardsp's sound ring and reader (dma_audio.inc), which the application plays as it does the classic's.
static volatile int w_audio; static int f_audio;
// (the pair stream's per-block selection - aa_fusion.h's health rule: the decoder's thread takes it before its next
// frame; it moves only the first stage's choice of chains, nothing to wait for)
static volatile int w_psel; static int f_psel;
void aa_fast_set_pair_select(int on) { w_psel = on != 0; }
static void au_block(void *ctx, int64_t blk, int32_t re, int32_t im) { (void)ctx; ardsp_audio_ext(blk, re, im); }
#define AU_LVL_K 0.047                               // (kHz of the subcarrier's deviation a unit of the reader's level: a synthetic one of 300 kHz reads 6200 - 6450, eight recordings)
void aa_fast_set_audio(int khz) { w_audio = khz < 0 ? 0 : khz; ardsp_audio_ext_rate(khz > 0 ? AAF_AU_RATE : 0, AU_LVL_K); }
// (AA_PLACE: an LO move by the direct write, told to the decoder - its levels move with the LO at that field line; see
// aaf_lo_shift. Nothing calls it unless the carrier placement is on.)
// (the moves summed: two told before the decoder's next frame - a move and its taking back - are one, their sum)
static volatile int w_shift_gen, w_shift_line; static volatile double w_shift_sum;
void aa_fast_lo_shift(double mhz, int field_line) { w_shift_sum += mhz; w_shift_line = field_line; __atomic_add_fetch(&w_shift_gen, 1, __ATOMIC_RELEASE); }   // (the engine's thread, es_mu held: one writer)
static inline void decode_one(fq_t *f, int *gen, int depth) {
    const int64_t t_in = f_stg ? aa_lat_ns() : 0; int64_t t_fr = 0;
    take_settings(gen);
    { static int seen; const int r = __atomic_load_n(&w_retune, __ATOMIC_ACQUIRE); if (r != seen) { seen = r; aaf_pipe_sync(fd); aaf_retune(fd); lw_test_done = 1; } }
    { static aaf_t *on; if (on != fd && __atomic_load_n(&w_shift_gen, __ATOMIC_ACQUIRE)) { on = fd; aaf_set_lo_tell(fd, &w_shift_gen, &w_shift_sum); } }   // (from the first tell on: the decoder reads them line by line)
    { static int seen, dbg = -1; const int r = __atomic_load_n(&w_shift_gen, __ATOMIC_ACQUIRE);
      if (r != seen) {
          seen = r; if (dbg < 0) dbg = getenv("AA_PLACE_DEBUG") != NULL;
          if (dbg) { double lt, lp; int fl = -1, pl = 0; aaf_line_timing(fd, &lt, &lp, &fl, &pl); aaf_stats_t a; aaf_stats(fd, &a); fprintf(stderr, "aa_fast: LO move told (sum %+.3f MHz), the decoder at field line %d before this frame (applied so far %llu, dropped %llu)\n", w_shift_sum, fl, (unsigned long long)a.lo_shifts, (unsigned long long)a.lo_dropped); }
      } }
    if (f->fresh) { aaf_pipe_sync(fd); aaf_restart_soft(fd); }                          // (a stream asked for anew: the picture's rows go on where they were, if the break was short)
    const int64_t t0 = aa_lat_on || prof_on || f_inline ? aa_lat_ns() : 0;
    { const int k = w_audio; if (k != f_audio) { f_audio = k; aaf_pipe_sync(fd); aaf_set_audio(fd, k, au_block, NULL); } }
    { const int s = w_psel; if (s != f_psel) { f_psel = s; aaf_set_fusion(fd, s ? 3 : 0); } }
    const int pair = gv_on && depth >= 0 && !memcmp(f->buf, "AAP1", 4);
    if (pair) {                                                   // (the governor: this frame the cheap way?)
        // (the queue's mark counts only when this frame has waited too - frames that came together in one USB read are not
        // the decoder behind)
        const double waited = f->t_rd ? (double)(aa_lat_ns() - f->t_rd) * 1e-3 : 0;
        const int why = depth >= gv_q && (gv_per <= 0 || waited > 1.5 * gv_per) ? 1 : gv_per > 0 && gv_credit < 0 ? 2 : 0;
        if (why == 1) gv_queue++; else if (why == 2) gv_budget++;
        aaf_pair_cheap(fd, why != 0);
    }
    const int64_t tg0 = pair ? aa_lat_ns() : 0;
    if (f_stg) {
        double u0[AAF_STAGES], u1[AAF_STAGES]; uint64_t fr; aaf_stage_get(fd, u0, &fr);
        const int64_t a = aa_lat_ns(), ca = th_cpu_ns(); const int dep = (int)(__atomic_load_n(&fq_head, __ATOMIC_ACQUIRE) - fq_tail);
        aaf_set_frame_time(fd, f->t_rd ? (double)f->t_rd * 1e-3 : 0);
        aaf_frame(fd, f->buf, f->len);
        const int64_t b = aa_lat_ns(); t_fr = b - a; const double dur = (double)(b - a) * 1e-3, wait = f->t_rd ? (double)(a - f->t_rd) * 1e-3 : 0;
        if (dur > 1000) { sw_n1ms++; int i1 = 0; double u2[AAF_STAGES]; uint64_t f2; aaf_stage_get(fd, u2, &f2); for (int i = 0; i < AAF_STAGES; i++) if (u2[i] - u0[i] > u2[i1] - u0[i1]) i1 = i; ev_add('S', dur, i1, (double)(th_cpu_ns() - ca) * 1e-3); }
        if (wait > 5000) sw_n5ms++;
        if (wait > sw_wait) sw_wait = wait;
        if (dep > sw_depth) sw_depth = dep;
        if (dur > sw_dur) { sw_dur = dur; aaf_stage_get(fd, u1, &fr); for (int i = 0; i < AAF_STAGES; i++) sw_st[i] = u1[i] - u0[i]; }
    } else { aaf_set_frame_time(fd, f->t_rd ? (double)f->t_rd * 1e-3 : 0); aaf_frame(fd, f->buf, f->len); }
    const int64_t t1 = aa_lat_ns(); const double us = (double)(t1 - (f->t_rd ? f->t_rd : t0)) * 1e-3;   // (read() returned -> decoded, rows and fields handed on)
    if (pair && gv_per > 0) {                                     // (the credit: the period's share less this frame's time)
        const double per = gv_per, dur = (double)(t1 - tg0) * 1e-3;
        gv_credit += gv_load * per - dur; if (gv_credit > 2 * per) gv_credit = 2 * per; else if (gv_credit < -4 * per) gv_credit = -4 * per;
        gv_ld += 0.01 * (dur / per - gv_ld);
    }
    { const int b = (int)(us * 0.2); lat_h[b < 0 ? 0 : b < LH_N ? b : LH_N - 1]++; lat_ha[b < 0 ? 0 : b < LH_N ? b : LH_N - 1]++; lat_sa += us; lat_na++; if (us > lat_mxa) lat_mxa = us; }
    if (f_stg && t1 - t_in > 1000000 + t_fr) ev_add('O', (double)(t1 - t_in - t_fr) * 1e-3, -1, 0);   // (over 1 ms outside the frame's decoding: the settings, a restart)
    if (prof_on) pr_frame += t1 - t0;
    if (f_inline) wall_ns += (double)(t1 - t0);
    lat_us += 0.01 * (us - lat_us); if (us > lat_max) lat_max = us;
    if (aa_lat_on && !memcmp(f->buf, "AAD1", 4)) {                   // (mode 59's units and stamps: the pair stream's frames have none of these)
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
static void pipe_start(int cpu) { (void)cpu; const int p = getenv("AA_FAST_PIPE_PRIO") ? atoi(getenv("AA_FAST_PIPE_PRIO")) : f_prio; if (f_rt && p > 0) f_rt(p); }   // (the pair pipeline's second thread: the decoder's priority; AA_FAST_PIPE_PRIO=0 the normal one)
static void split_start(int cpu) { f_here = 1; pipe_start(cpu); }   // (aaf_split.inc's second thread: the callbacks come on it - aa_fast_here)
static void *fast_main(void *arg) {
    (void)arg; f_here = 1;
    if (f_pin) f_pin(f_core);
    if (f_rt && f_prio > 0) f_rt(f_prio);
    int gen = 0; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0_);
    while (f_run) {
        uint64_t t = fq_tail;
        if (t == __atomic_load_n(&fq_head, __ATOMIC_SEQ_CST)) {
            if (spin_ne(&fq_head, t, &f_run)) { f_spun++; continue; }
            f_slept++;
            const int w = __atomic_load_n(&fq_word, __ATOMIC_SEQ_CST);
            __atomic_store_n(&fq_sleep, 1, __ATOMIC_SEQ_CST);
            if (t == __atomic_load_n(&fq_head, __ATOMIC_SEQ_CST) && f_run) futex_(&fq_word, FUTEX_WAIT_PRIVATE, w);
            __atomic_store_n(&fq_sleep, 0, __ATOMIC_SEQ_CST);
            continue;
        }
        int depth = (int)(__atomic_load_n(&fq_head, __ATOMIC_ACQUIRE) - t - 1);   // (frames waiting behind this one)
        if (gv_on && depth >= gv_skip && !memcmp(fq[fq_bi[t % FQ]].buf, "AAP1", 4)) {   // (behind: the oldest left out, 3 at most - the decoder fills the gap)
            const int k = depth - 1 < 3 ? depth - 1 : 3; int fr = 0;
            for (int i = 0; i < k; i++) fr |= fq[fq_bi[(t + (uint64_t)i) % FQ]].fresh;
            t += (uint64_t)k; depth -= k; gv_skipped += (uint64_t)k;
            if (fr) fq[fq_bi[t % FQ]].fresh = 1;
            if (f_stg) ev_add('K', k, -1, 0);
        }
        {   // (the frame's 8 KB asked for from the reader's core at once, not line by line as the first stage reaches it; the
            // next one's towards the shared cache, if it is in)
            const fq_t *q = &fq[fq_bi[t % FQ]];
            for (size_t o = 0; o < q->len; o += 64) __builtin_prefetch(q->buf + o, 0, 3);
            if (t + 1 < __atomic_load_n(&fq_head, __ATOMIC_ACQUIRE)) { const fq_t *q1 = &fq[fq_bi[(t + 1) % FQ]]; for (size_t o = 0; o < q1->len; o += 64) __builtin_prefetch(q1->buf + o, 0, 1); }
        }
        if (f_stg) {                                             // (not running with frames waiting: preempted)
            static int64_t te; static int dw; const int64_t a = aa_lat_ns();
            if (te && dw > 0 && a - te > 1000000) ev_add('P', (double)(a - te) * 1e-3, dw, 0);
            decode_one(&fq[fq_bi[t % FQ]], &gen, depth);
            te = aa_lat_ns(); dw = (int)(__atomic_load_n(&fq_head, __ATOMIC_ACQUIRE) - (t + 1));
        } else
        decode_one(&fq[fq_bi[t % FQ]], &gen, depth);
        __atomic_store_n(&fq_tail, t + 1, __ATOMIC_SEQ_CST);
    }
    return NULL;
}

// The program's own pages (its code and tables, file-backed: read from the SD card at their first use, and dropped
// again when the page cache needs room - a DVR recording) kept in memory, so the decoder never waits for the card:
// a page read in the middle of a frame is tens of ms, the queue holds 7. mlock, else each page read once now.
// (the pair stream; AA_FAST_NOLOCK=1: not)
static void text_resident(void) {
    if (getenv("AA_FAST_NOLOCK") && atoi(getenv("AA_FAST_NOLOCK"))) return;
    char exe[512]; const ssize_t ne = readlink("/proc/self/exe", exe, sizeof exe - 1); if (ne <= 0) return; exe[ne] = 0;
    FILE *m = fopen("/proc/self/maps", "r"); if (!m) return;
    char ln[768]; size_t kb = 0, kbt = 0; int fail = 0, en = 0; const long pg = sysconf(_SC_PAGESIZE) > 0 ? sysconf(_SC_PAGESIZE) : 4096;
    while (fgets(ln, sizeof ln, m)) {
        unsigned long a, b; char perm[8]; if (sscanf(ln, "%lx-%lx %7s", &a, &b, perm) != 3 || perm[0] != 'r') continue;
        const char *path = strchr(ln, '/'); if (!path) continue;
        const size_t pl = strcspn(path, "\n"); if (pl != (size_t)ne || memcmp(path, exe, pl)) continue;
        if (!mlock((void *)a, b - a)) { kb += (b - a) / 1024; continue; }
        en = fail ? en : errno; fail = 1; volatile unsigned char sink = 0;
        for (unsigned long q = a; q < b; q += (unsigned long)pg) sink ^= *(volatile const unsigned char *)q;   // (read in at least)
        (void)sink; kbt += (b - a) / 1024;
    }
    fclose(m);
    fprintf(stderr, "aa: decoder: the program's pages kept in memory: %zu KB locked%s", kb, fail ? "" : "\n");
    if (fail) fprintf(stderr, ", %zu KB only read in (mlock refused: %s)\n", kbt, strerror(en));
}

int aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio) {
    if (f_on) return 0;
    if (maps_init()) return -1;
    zva_init();
    fq = aligned_alloc(64, FQ * sizeof *fq); y720 = aligned_alloc(64, (size_t)ROWS * COLS); c720 = aligned_alloc(64, (size_t)ROWS * COLS);
    fd = aaf_new(on_field, NULL);
    if (fd && f_want_thread) { text_resident(); aaf_pair_prepare(fd); }
    if (fd && getenv("AA_PAIR_STAGES") && atoi(getenv("AA_PAIR_STAGES"))) { aaf_stages(fd, 1); f_stg = 1; }   // (the decoder's time per stage: aa_fast_stage_line)              // (the pair stream: its tables before the first frame)
    nr_step = aaf_nr_table(0); nr_rest = aaf_nr_table(1); nr_step_s = aaf_nr_table(2); nr_rest_s = aaf_nr_table(3);
    nr_weak = getenv("AA_FAST_NRWEAK") ? atoi(getenv("AA_FAST_NRWEAK")) != 0 : 1; nr_weakc = getenv("AA_FAST_NRWEAKC") ? atoi(getenv("AA_FAST_NRWEAKC")) != 0 : 0; nr_chk = getenv("AA_FAST_NRCHK") != NULL; nr_rows = nr_bad = 0; nr_now = 0;
    if (!fq || !y720 || !c720 || !fd || aaf_reserve(1)) { free(fq); free(y720); free(c720); if (fd) aaf_free(fd); fq = NULL; y720 = c720 = NULL; fd = NULL; return -1; }
    memset(fq, 0, FQ * sizeof *fq); memset(y720, 16, (size_t)ROWS * COLS); memset(c720, 128, (size_t)ROWS * COLS);
    aaf_set_line_cb(fd, on_line); f_audio = 0;
    aaf_prepare(w_colour, w_sharp, detail_now());                 // (the filter tables of the settings it will be given)
    if (getenv("AA_FAST_IQ")) aaf_set_iqbal(fd, atoi(getenv("AA_FAST_IQ")));
    aaf_set_pair_bdelay(fd, getenv("AA_FAST_BDEL") ? atoi(getenv("AA_FAST_BDEL")) : 1);
    aaf_set_pair_lowpass(fd, getenv("AA_FAST_PLP") ? atoi(getenv("AA_FAST_PLP")) : 1);
    aaf_set_pair_iqbal(fd, getenv("AA_FAST_PIQ") ? atoi(getenv("AA_FAST_PIQ")) : 1);   // (the pair stream: each chain's I / Q balance, on)              // (test switches: 0 / 1 / 2; colour smoothing 0 / 1)
    if (getenv("AA_FAST_CSMOOTH")) aaf_set_csmooth(fd, atoi(getenv("AA_FAST_CSMOOTH")));
    prof_on = getenv("AA_FAST_PROF") && atoi(getenv("AA_FAST_PROF"));
    ev_n = 0; ev_shown = 0; ev_t0 = aa_lat_ns();
    lw_test_s = getenv("AA_FAST_LWTEST") ? atof(getenv("AA_FAST_LWTEST")) : -1; lw_test_done = 0; lw_test_t0 = (double)aa_lat_ns() * 1e-9;
    f_field = field; f_line = line; f_user = user; f_pin = pin; f_core = core; f_rt = rt; f_prio = prio;
    spin_us = getenv("AA_FAST_SPIN_US") ? atoi(getenv("AA_FAST_SPIN_US")) : 0; if (spin_us < 0) spin_us = 0; if (spin_us > 1000) spin_us = 1000; f_spun = f_slept = r_spun = r_slept = 0;
    aaf_set_pair_spin(fd, spin_us);
    // (the pair stream: a middle stage between the two, on core 2 - its own thread (AA_FAST_MID=n its core; -9: two stages
    // as before; -2 / -3 in turn). The rows' thread then on core 0 (AA_PAIR_ROWS_CORE) - 2026-12-17, fusion-mc: one
    // core a stage, the first stage at 93 % of core 1 and the second at 87 % of core 3 with two)
    f_mid = f_want_thread ? (getenv("AA_FAST_MID") ? atoi(getenv("AA_FAST_MID")) : 2) : -9;
    aaf_set_pair_mid(fd, f_mid);
    aaf_set_pair_pipeline_hook(fd, pipe_start);                  // (the second stage's thread at the decoder's priority: on core 0 with the USB interrupts, read -> decoded 1.1 ms at most at the normal one, 2026-12-16)
    aaf_set_pair_pipeline(fd, getenv("AA_FAST_PIPE") ? atoi(getenv("AA_FAST_PIPE")) : 3);   // (the default rate in two stages, the second on core 3 alone: the engine puts the reader on core 0 then (aa_engine.c, reader_core) - on core 0 the interrupts stalled the second stage 2.5 ms, on 3 with the reader kind units dropped 1500 a second, 2026-12-16; AA_FAST_PIPE=-9 off, -2 / -3 in turn on one thread)
    // Two cores of the smaller kind (the AR9311's Cortex-A53): neither does it alone, so the decoder on both (aaf_split.inc) -
    // the reader's up to the slot rows, the rows and the callbacks on the other. AA_FAST_SPLIT=n: units a hand-over, 0 off; _CORE its core.
    { const char *e = getenv("AA_FAST_SPLIT"), *ec = getenv("AA_FAST_SPLIT_CORE"); const int n = e ? atoi(e) : !f_want_thread && sysconf(_SC_NPROCESSORS_ONLN) == 2 ? 4 : 0;
      if (n > 0 && !f_want_thread) fprintf(stderr, "aa: decoder: on two cores, %d units a hand-over%s\n", n, aaf_set_split(fd, n, ec ? atoi(ec) : 0, split_start) ? ": no thread, on one" : ""); }
    fq_head = fq_tail = 0; fq_word = 0; for (int i = 0; i < FQ; i++) fq_bi[i] = (uint8_t)i; n_frames = n_dropped = 0; cpu_us = lat_us = lat_max = 0;
    gv_on = f_want_thread && !(getenv("AA_PAIR_GOV") && !atoi(getenv("AA_PAIR_GOV")));
    gv_q = getenv("AA_PAIR_GOV_Q") ? atoi(getenv("AA_PAIR_GOV_Q")) : 2; if (gv_q < 1) gv_q = 1;
    gv_skip = getenv("AA_PAIR_GOV_SKIP") ? atoi(getenv("AA_PAIR_GOV_SKIP")) : 6; if (gv_skip < 2) gv_skip = 2;
    gv_load = getenv("AA_PAIR_GOV_LOAD") ? atof(getenv("AA_PAIR_GOV_LOAD")) : 0.90; if (!(gv_load > 0)) gv_load = 10;
    gv_credit = 0; gv_ld = 0; gv_per = 0; gv_tpush = 0; gv_queue = gv_budget = gv_skipped = 0;
    memset(lat_h, 0, sizeof lat_h); memset(lat_ha, 0, sizeof lat_ha); lat_sa = lat_mxa = 0; lat_na = 0;
    // On the reader thread, frame by frame as read (the default: no hand-over, no second thread to wake), or on a
    // thread of its own behind a queue (AA_FAST_THREAD=1)
    f_inline = !f_want_thread && !(getenv("AA_FAST_THREAD") && atoi(getenv("AA_FAST_THREAD"))); in_gen = 0; in_k = 0; nf_ = 0; wall_ns = 0;
    if (f_inline) { f_on = 1; return 0; }
    r_core = getenv("AA_PAIR_ROWS_CORE") ? atoi(getenv("AA_PAIR_ROWS_CORE")) : f_mid >= 0 ? 0 : 2; r_on = 0; rq_head = rq_tail = 0; rq_word = rq_sleep = 0; r_dropped = r_fdropped = r_wakes = 0;
    if (f_want_thread && r_core >= 0 && (rq = calloc(RQ, sizeof *rq))) {   // (the pair stream: the rows' thread)
        r_run = 1;
        if (pthread_create(&r_th, NULL, rows_main, NULL)) { r_run = 0; free(rq); rq = NULL; } else r_on = 1;
    }
    f_run = 1;
    if (pthread_create(&f_th, NULL, fast_main, NULL)) {
        f_run = 0;
        if (r_on) { r_run = 0; __atomic_add_fetch(&rq_word, 1, __ATOMIC_SEQ_CST); futex_(&rq_word, FUTEX_WAKE_PRIVATE, 1); pthread_join(r_th, NULL); r_on = 0; free(rq); rq = NULL; }
        aaf_free(fd); fd = NULL; free(fq); free(y720); free(c720); fq = NULL; y720 = c720 = NULL; return -1;
    }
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
        if (r_on) {                                              // (the rows' thread: the rows in its ring done, then it ends)
            r_run = 0; __atomic_add_fetch(&rq_word, 1, __ATOMIC_SEQ_CST); futex_(&rq_word, FUTEX_WAKE_PRIVATE, 1);
            pthread_join(r_th, NULL); r_on = 0; free(rq); rq = NULL;
        }
    }
    if (nr_chk) fprintf(stderr, "fast: noise reduction check: %llu rows, %llu differ from the plain rule\n", (unsigned long long)nr_rows, (unsigned long long)nr_bad);
    aaf_free(fd); fd = NULL; free(fq); fq = NULL; free(y720); free(c720); y720 = c720 = NULL;
}
int aa_fast_on(void) { return f_on; }
int aa_fast_inline(void) { return f_on && f_inline; }   // (decoded where it is read)
int aa_fast_now(int *pal, uint64_t *fresh, int64_t *back_ns) {
    if (!f_on || !fd) { *pal = 0; *fresh = 0; *back_ns = 0; return 0; }
    *fresh = aaf_fresh_fields(fd); *back_ns = aaf_split_cpu_ns(fd); *pal = aaf_pal_now(fd); return aaf_picture_now(fd);
}
int aa_fast_here(void) { return f_here; }
int aa_fast_push(const uint8_t *p, size_t len, int64_t t_rd, int fresh) {
    if (!f_on) return -2;
    if (len >= 78 && !memcmp(p, "AAP1", 4)) {                        // (the pair stream, mode 61: the frame as it is, k pairs of 4 bytes)
        uint32_t k; memcpy(&k, p + 8, 4);
        if (k > (FRAME_MAX - 78) / 4 || len < 78 + 4 * (size_t)k) return -2;
        len = 78 + 4 * (size_t)k;
    } else {
        if (len < FRAME_MAX || memcmp(p, "AAD1", 4) || p[24] != 59 || p[27] < 5) return -2;
        len = FRAME_MAX;
    }
    if (f_inline) {                                                  // (two frames' memory in turn: the decoder still reads the one before)
        fq_t *f = &fq[in_k++ & 1];
        f->len = len; f->fresh = fresh; f->t_rd = t_rd; f->t_q = 0; memcpy(f->buf, p, len);
        f_here = 1; decode_one(f, &in_gen, -1); f_here = 0;
        return 0;
    }
    if (gv_on) {                                                     // (the frames' period, every frame that comes - dropped or not)
        const int64_t tn = t_rd ? t_rd : aa_lat_ns();
        if (gv_tpush) { const double dt = (double)(tn - gv_tpush) * 1e-3; if (dt > 50 && dt < 2000) gv_per = gv_per > 0 ? gv_per + (dt - gv_per) / 64 : dt; }
        gv_tpush = tn;
    }
    const uint64_t h = fq_head;
    if (h - __atomic_load_n(&fq_tail, __ATOMIC_SEQ_CST) >= (f_want_thread ? FQ : FQ_59) - 2) { n_dropped++; if (f_stg) ev_add('D', (double)(h - fq_tail), -1, 0); return -1; }
    const int b = fq_take(h, __atomic_load_n(&fq_tail, __ATOMIC_SEQ_CST));
    if (b < 0) { n_dropped++; return -1; }
    fq_bi[h % FQ] = (uint8_t)b;
    fq_t *f = &fq[b];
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
    memset(st, 0, sizeof *st); st->lost_why = ""; st->miss_run = st->miss_run_line = -1;
    if (!f_on || !fd) return;
    aaf_stats_t a; aaf_stats(fd, &a);
    const double sb = a.share_b < 0 ? 0 : a.share_b > 1 ? 1 : a.share_b;       // (the antennas as the radio reads them now, not since the start: aaf_stats)
    st->samples = (a.units - a.pf_units) * 1134 + a.pf_nslots / 2;   // (the pair stream's units: their slots, 2 to a sample of the 8.40 MS/s grid)
    st->lines = a.lines; st->hsyncs = a.hsyncs; st->coasted = a.lines - a.hsyncs; st->fields = a.fields;
    st->hlost = a.lock_losses; st->locked = a.locked && a.vlock; st->pal = a.pal; st->last_field_lines = a.pal ? 312 : 262; st->lev_ok = a.lev_ok; st->weak_active = a.weak_stage > 0;
    st->solid = st->locked && a.lev_ok; st->line_us = a.line_us; st->sync_mhz = a.sync_mhz; st->gap_mhz = a.sync_mhz - a.blank_mhz;
    st->wrap_mhz = 11.2; st->burst_mhz = a.burst_gain * 0.5 * (a.sync_mhz - a.blank_mhz); st->cn_db = a.cn_db;
    st->amp = (1.0 - sb) * a.env_a + sb * a.env_b; st->fade = a.fade; st->clip_pct = a.clip_pct; st->amp_ch[0] = a.env_a; st->amp_ch[1] = a.env_b;
    if (a.pf_on && a.pf_units) st->amp = a.agc_ch ? a.env_b : a.env_a;   // (the pair stream: the larger chain's read size - aaf_stats' agc_ch, AAF_PFENV 2 - as clip_pct is the larger chain's share at a rail)
    st->stage = a.locked ? 3 : 2; st->vlock = a.vlock; st->syncq = st->edgeq = a.lines ? (float)((double)a.hsyncs / (double)a.lines) : 0;
    st->sync32 = st->locked ? 32 : 0; st->syncq_n = a.lines; st->dma_restarts = a.restarts;
    st->held_rows = a.held_rows; st->miss_run = a.miss_run; st->miss_run_line = a.miss_run_line;    // (the reception log's fast-decoder columns)
    st->tip_field_hi = a.fs_tip_hi; st->tip_field_mean = a.fs_tip_mean; st->tip_field_no = a.fs_no; st->lo_told = a.lo_shifts;   // (the carrier placement, AA_PLACE)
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
uint64_t aa_fast_health(void) { return f_on && fd ? aaf_health_events(fd) : 0; }
void aa_fast_info(aa_fast_info_t *i) {
    memset(i, 0, sizeof *i);
    if (!f_on || !fd) return;
    aaf_stats_t a; aaf_stats(fd, &a);
    i->frames = n_frames; i->dropped = n_dropped; i->restarts = a.restarts; i->cpu_us = cpu_us; i->lat_us = lat_us; i->lat_max_us = lat_max; lat_max = 0;
    i->prof[0] = pv_frame; i->prof[1] = pv_adapt; i->prof[2] = pv_line; i->prof[3] = pv_field;
    i->queued = (int)(__atomic_load_n(&fq_head, __ATOMIC_SEQ_CST) - __atomic_load_n(&fq_tail, __ATOMIC_SEQ_CST));
    i->holes = a.holes; i->held_rows = a.held_rows; i->held_filled = a.held_filled; i->video_snr_db = a.snr_db; i->burst_noise = a.burst_noise; i->cn_a = a.cn_db_a; i->cn_b = a.cn_db_b; i->sc_hz = a.sc_hz; i->colour = a.colour_locked; i->weak_stage = a.weak_stage;
    for (int k = 0; k < 2; k++) { i->iq_a[k] = a.iq_a[k]; i->iq_b[k] = a.iq_b[k]; }
    i->gov_cheap = a.pf_gov_units; i->gov_weak = a.pf_gov_weak; i->gov_queue = gv_queue; i->gov_budget = gv_budget; i->skipped = gv_skipped; i->load = gv_ld;
    i->lat_p99_us = lh_p99(lat_h); memset(lat_h, 0, sizeof lat_h); i->lat_all_us = lat_na ? lat_sa / (double)lat_na : 0; i->lat_all_p99_us = lh_p99(lat_ha); i->lat_all_max_us = lat_mxa;
    i->fields = a.fields; i->nosig_fields = a.nosig_fields; i->lock_losses = a.lock_losses; i->tc_wrong = a.pf_tc_wrong; i->tc_held = a.pf_tc_held; i->tw_rec = a.pf_tw_rec; i->tw_top = a.pf_tw_top;
    i->e2e_us = a.pf_e2e_us; i->e2e_wus = a.pf_e2e_wus; i->e2e_p99_us = a.pf_e2e_p99_us; i->e2e_max_us = a.pf_e2e_max_us; i->back_us = a.pf_back_wus; i->back_p99_us = a.pf_back_wp99_us; i->back_max_us = a.pf_back_wmax_us;
    i->mid_us = a.pf_mid_us; i->mid_p99_us = a.pf_mid_p99_us; i->mid_max_us = a.pf_mid_max_us; i->mid_on = f_mid >= -3; i->mid_units = a.pf_mid_units; i->mid_waits = a.pf_mid_waits; i->pipe_waits = a.pf_pipe_waits;
}
