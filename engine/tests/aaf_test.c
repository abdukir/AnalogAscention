// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// The fast decoder (engine/aaf.c) against a synthetic radio stream (make fasttest). Nothing recorded is needed: a
// camera's composite signal (75 % colour bars under a white band, by the standard: NTSC with setup, PAL with its V
// switch) frequency-modulates a carrier as an analog video transmitter does (sync tip highest, 0.6 MHz above the
// receiver's LO; 40 IRE = 1.88 MHz, the bench transmitter's deviation), and the carrier is read as the radio reads it
// in STREAM mode 59: the receiver's 22.4 MS/s samples, 8 bits I and Q, one every 24 radio cycles in bursts of 8 with
// an empty slot between, 252 bursts a unit, two units a frame behind the 78-byte 'AAD1' header with the units' time
// stamps (docs/FAST.md; aaf.c's first comment). On top, what the real stream does: the read grid stretched by a few
// radio cycles at places only the stamps' sum tells, units without a stamp, the radio changing antenna (another
// amplitude, carrier phase and DC offset), noise, the signal gone and back, the camera's standard changed, an FM sound
// subcarrier.
//   aaf_test              every case; exit status 0 when all pass
//   aaf_test -v           the same, with each case's measurements
//   aaf_test NAME [-v]    the cases whose name starts with NAME
//   aaf_test -q           four cases: both standards, the stream's stretches and antennas, a weak signal, sound
// The decoder's kernels run as the plain C reference on a PC. Built for aarch64 (make fasttest-a64 runs it under
// qemu's user emulation, with -q; or on the receiver itself) every case runs a second time with the NEON kernels, and
// both runs must give the same fields, byte for byte.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../aaf.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define UR 2016                          // reads a unit
#define FLEN (78 + 2 * 2 * UR)           // a frame: header and two units of I, Q bytes
#define FINE 4                           // signal steps a native sample (89.6 MS/s)
#define BOX 8                            // edge shaping: two running means of this many steps (about 100 ns rise)
#define FRAME_S (2.0 * 2270 * 24 / 400e6) // a frame's length on air without stretches: 272.4 us

// ---- the camera, the transmitter and the radio -------------------------------------------------------------------
typedef struct {
    // the case
    int pal; double df;                  // standard; the camera's subcarrier against the nominal one, Hz
    int signal;                          // 0: no carrier (the receiver's noise only)
    double cn_db;                        // carrier to noise, dB (99: no noise added)
    double p_jump;                       // share of units with a stretch of 1 .. 3 steps (2 radio cycles each) before one burst
    double p_change;                     // share of unit changes stretched likewise
    int nostamp_every;                   // one unit in this many comes without a time stamp (0: none; the radio: one in 740, never two in a row)
    int ant_run;                         // 0: antenna A only; n: n units on A, n on B and so on
    double amp[2], cph[2]; int dc[2][2]; // per antenna: carrier amplitude (counts), phase (turns), DC offset of I and Q
    int sound_khz; double sound_dev, sound_hz, sound_mhz;   // sound subcarrier: kHz (0 none), its deviation (Hz), the tone, its size in the video (MHz of carrier deviation)
    // state
    uint64_t rng; int64_t k; double ph, f_prev;
    double r1[3][BOX], r2[3][BOX], s1[3], s2[3]; int bi;
    double sph, aph;                     // the camera's subcarrier phase and the sound's (turns)
    int64_t pos; uint32_t seq; int unit_no, started;
    uint32_t end_mc;                     // the last frame's end on the radio's cycle counter (32 bits, as the stamps)
} gen_t;

static double urand(gen_t *g) { g->rng ^= g->rng << 13; g->rng ^= g->rng >> 7; g->rng ^= g->rng << 17; return (double)(g->rng >> 11) / 9007199254740992.0; }
// The receiver's noise at native sample n (I: axis 0, Q: 1), unit variance: a value of its own for every sample (a hash
// of n), each with half of the one before - the receiver's channel filter leaves no white noise (3 dB down at 5.6 MHz)
static double nz1(uint64_t n, int axis) {
    uint64_t z = (n * 2 + (uint64_t)axis) * 0x9e3779b97f4a7c15ull + 0x1234567ull; z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull; z = (z ^ (z >> 27)) * 0x94d049bb133111ebull; z ^= z >> 31;
    const double a = ((double)(z >> 40) + 1.0) / 16777217.0, b = (double)((z >> 8) & 0xffffff) / 16777216.0;
    return sqrt(-2 * log(a)) * cos(2 * M_PI * b);
}
static double noise(int64_t n, int axis) { return (nz1((uint64_t)n, axis) + nz1((uint64_t)n - 1, axis)) * M_SQRT1_2; }

static const double bars[7][3] = {{.75, .75, .75}, {.75, .75, 0}, {0, .75, .75}, {0, .75, 0}, {.75, 0, .75}, {.75, 0, 0}, {0, 0, .75}};
static const char *const bar_names[7] = {"white", "yellow", "cyan", "green", "magenta", "red", "blue"};
#define BAND_LINES 24                    // picture lines of white band above the bars (a mark for the vertical place)
static double line_len(int pal) { return pal ? 64e-6 : 1.0 / (4.5e6 / 286); }
static double act0(int pal) { return pal ? 10.5e-6 : 10.9e-6; }
static double act1(int pal) { return pal ? 62.5e-6 : 62.0e-6; }

// The composite signal's parts at time t: luma (% of white above blanking; sync below), U and V (% of white)
static void camera(const gen_t *g, double t, double *Y, double *U, double *V) {
    const int pal = g->pal; const double H = line_len(pal), sync = pal ? -300.0 / 7.0 : -40.0;
    const int half_lines = pal ? 1250 : 1050; const double frame = half_lines * H / 2;
    const double tf = fmod(t, frame), tl = fmod(tf, H); const int h = (int)(tf / (H / 2)), line = h / 2; const double th = tf - h * (H / 2);
    const double tsync = 4.7e-6, teq = 2.3e-6, tbroad = H / 2 - 4.7e-6;
    const double bur0 = pal ? 5.6e-6 : 5.3e-6, bur1 = pal ? 7.85e-6 : 7.8e-6, bp = pal ? 150.0 / 7.0 : 20.0, setup = pal ? 0 : 7.5, sc = (100.0 - setup) / 100.0;
    const int v1 = pal ? h < 15 : h < 18, v2 = pal ? (h >= 625 && h < 640) : (h >= 525 && h < 543);
    const int broad = pal ? (h >= 5 && h < 10) || (h >= 630 && h < 635) : (h >= 6 && h < 12) || (h >= 531 && h < 537);
    *Y = 0; *U = 0; *V = 0;
    if (v1 || v2) { if (th < (broad ? tbroad : teq)) *Y = sync; return; }
    if ((h & 1) && tl < H / 2) return;                                    // (the half line before the second field's first sync)
    if (tl < tsync) { *Y = sync; return; }
    const int hf = pal ? (h < 625 ? h : h - 625) : (h < 525 ? h : h - 525);
    const int first = pal ? 46 : 42, picline = hf >= first && hf < (pal ? 620 : 520);
    const int s = pal ? ((line & 1) ? -1 : 1) : 1;
    if (tl >= bur0 && tl < bur1) { *U = -bp * (pal ? M_SQRT1_2 : 1.0); *V = pal ? s * bp * M_SQRT1_2 : 0; return; }
    if (!picline || tl < act0(pal) || tl >= act1(pal)) return;
    if (hf < first + 2 * BAND_LINES) { *Y = setup + sc * 100.0; return; } // (the white band: 100 %)
    const int b = (int)((tl - act0(pal)) / (act1(pal) - act0(pal)) * 7); const double R = bars[b][0], G = bars[b][1], B = bars[b][2];
    const double y = .299 * R + .587 * G + .114 * B;
    *Y = setup + sc * 100 * y; *U = sc * 100 * 0.492111 * (B - y); *V = s * sc * 100 * 0.877283 * (R - y);
}

// The carrier's phase (turns) at native sample n: the signal stepped up to it, FINE steps a sample
static double carrier(gen_t *g, int64_t n) {
    const double dt = 1.0 / (22.4e6 * FINE), fsc = (g->pal ? 4433618.75 : 3579545.0 + 0.0) + g->df;
    const double tip = 0.60e6, kv = 1.88e6 / (g->pal ? 300.0 / 7.0 : 40.0), sync = g->pal ? -300.0 / 7.0 : -40.0;
    while (g->k <= n * FINE) {
        const double t = (double)g->k * dt; double p[3];
        camera(g, t, &p[0], &p[1], &p[2]);
        for (int i = 0; i < 3; i++) {                                     // (two running means: the edges' shape)
            g->s1[i] += p[i] - g->r1[i][g->bi]; g->r1[i][g->bi] = p[i];
            const double m = g->s1[i] / BOX; g->s2[i] += m - g->r2[i][g->bi]; g->r2[i][g->bi] = m;
            p[i] = g->s2[i] / BOX;
        }
        g->bi = (g->bi + 1) % BOX;
        g->sph += fsc * dt; g->sph -= floor(g->sph);
        const double c = p[0] + p[1] * sin(2 * M_PI * g->sph) + p[2] * cos(2 * M_PI * g->sph);   // composite, % of white
        double f = tip - kv * (c - sync);                                // sync tip highest, the picture below it
        if (g->sound_khz) {
            g->aph += (g->sound_khz * 1e3 + g->sound_dev * sin(2 * M_PI * g->sound_hz * t)) * dt; g->aph -= floor(g->aph);
            f += g->sound_mhz * 1e6 * cos(2 * M_PI * g->aph);
        }
        if (g->k) { g->ph += 0.5 * (f + g->f_prev) * dt; g->ph -= floor(g->ph); }
        g->f_prev = f; g->k++;
    }
    return g->ph;
}

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
// One frame as the radio sends it. Time is in bins of 1/7 radio cycle: a read slot 168, a native sample 125 (aaf.c).
static void frame(gen_t *g, uint8_t *p) {
    if (!g->started) { g->started = 1; g->pos = 7 * 1000; if (!g->rng) g->rng = 88172645463325252ull; }
    memset(p, 0, FLEN); memcpy(p, "AAD1", 4); put32(p + 4, g->seq++); put32(p + 8, 2 * UR); p[24] = 59; p[27] = 5;
    put32(p + 16, (uint32_t)(g->pos / 7));
    const double nz = g->cn_db >= 99 ? 0 : pow(10.0, -g->cn_db / 20.0) * M_SQRT1_2;     // noise per axis, against a carrier of 1
    for (int u = 0; u < 2; u++) {
        const int ant = g->ant_run ? (g->unit_no / g->ant_run) & 1 : 0; g->unit_no++;
        if (ant) p[25] |= (uint8_t)(1 << u);
        int jb = urand(g) < g->p_jump ? 1 + (int)(urand(g) * 251) : -1, jc = 1 + (int)(urand(g) * 3);
        const int r = g->nostamp_every && g->unit_no % g->nostamp_every == g->nostamp_every / 2 ? 0xffff : 8;   // (the stamped read: the second burst's first)
        // (a unit without a stamp: the radio was busy with something else for a moment, and that always stretches the
        // unit - 2 steps on a quiet radio; aaf.c, process_unit. The decoder counts on it: an unstamped unit without a
        // stretch and 2 or 3 steps in the unit after it leaves dashes until the next unstamped unit, 20 ms here.)
        if (r == 0xffff) { if (jb < 0) jb = 1 + (int)(urand(g) * 251); jc = 2; }
        uint8_t *q = p + 78 + 2 * UR * u; uint32_t mc = 0;
        for (int i = 0; i < UR; i++) {
            if (!(i & 7) && i / 8 == jb) g->pos += 14 * jc;                // (the gap before this burst, stretched)
            const int64_t at = g->pos + 168 * (int64_t)(i + i / 8);
            if (i == r) mc = (uint32_t)(at / 7);
            const double a = 2 * M_PI * (carrier(g, at / 125) + g->cph[ant]), A = g->amp[ant];
            double I = g->dc[ant][0], Q = g->dc[ant][1];
            if (nz > 0) { I += A * nz * noise(at / 125, 0); Q += A * nz * noise(at / 125, 1); }
            if (g->signal) { I += A * cos(a); Q += A * sin(a); }
            const long li = lrint(I), lq = lrint(Q);
            q[2 * i] = (uint8_t)(int8_t)(li < -128 ? -128 : li > 127 ? 127 : li); q[2 * i + 1] = (uint8_t)(int8_t)(lq < -128 ? -128 : lq > 127 ? 127 : lq);
        }
        p[u ? 54 : 44] = (uint8_t)r; p[u ? 55 : 45] = (uint8_t)(r >> 8); put32(p + (u ? 50 : 46), mc);
        g->pos += 168 * (int64_t)(UR - 1 + (UR - 1) / 8 + 4);            // the next unit's first read: 4 slots after the last
        g->end_mc = (uint32_t)(g->pos / 7);
        if (urand(g) < g->p_change) g->pos += 14 * (1 + (int)(urand(g) * 3));
    }
}
static gen_t gen_new(int pal) {
    gen_t g; memset(&g, 0, sizeof g);
    g.pal = pal; g.signal = 1; g.cn_db = 99; g.amp[0] = 90; g.amp[1] = 90; g.dc[0][0] = 3; g.dc[0][1] = -2;
    return g;
}

// ---- the decoder's fields, measured ------------------------------------------------------------------------------
typedef struct {
    aaf_t *d; int keep;                          // keep: the fields are measured (bars) from now on
    uint64_t fields; int lines_min, lines_max, pal, parity_ok, last_parity;
    uint8_t y[AAF_MAX_FIELD_LINES * AAF_COLS], c[AAF_MAX_FIELD_LINES * AAF_COLS]; int lines;
    double sy[AAF_COLS], su[AAF_COLS], sv[AAF_COLS]; int nacc; double band_row; int nband;
    uint32_t sum;                                // a checksum over every field (the NEON kernels against the reference)
    uint64_t dots, dot_px;                       // pixels of the bars' rows more than 24 levels from the row above; pixels looked at
    double lag[8192]; int nlag; double fend;     // per row handed out: its line's end on air to the end of the newest frame given to the decoder (s); that end, cycles
    int32_t (*au)[2]; int64_t au_first, au_last;   // sound: the blocks' sums by their number (a block can come in parts: they add up, as in the engine's reader)
} cap_t;
static void on_line(void *user, int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
    cap_t *c = user; (void)row; (void)luma; (void)chroma; (void)pal;
    double st, per, head;
    if (c->keep && c->fend > 0 && c->nlag < 8192 && aaf_row_time(c->d, &st, &per, &head) == 1) c->lag[c->nlag++] = (c->fend - (st + per)) * 2.5e-9;
}
#define AU_MAX 200000
static void on_audio(void *ctx, int64_t blk, int32_t re, int32_t im) {
    cap_t *c = ctx;
    if (c->au_first < 0) c->au_first = blk;
    const int64_t k = blk - c->au_first;
    if (k < 0 || k >= AU_MAX) return;
    c->au[k][0] += re; c->au[k][1] += im;
    if (blk > c->au_last) c->au_last = blk;
}
static void on_field(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    cap_t *c = user; (void)line_us; (void)no;
    c->fields++; c->pal = pal; c->lines = lines;
    for (int i = 0; i < lines * AAF_COLS; i++) c->sum = (c->sum ^ luma[i]) * 16777619u;
    for (int i = 0; i < lines * AAF_COLS; i++) c->sum = (c->sum ^ chroma[i]) * 16777619u;
    memcpy(c->y, luma, (size_t)lines * AAF_COLS); memcpy(c->c, chroma, (size_t)lines * AAF_COLS);
    if (!c->keep) return;
    if (lines < c->lines_min) c->lines_min = lines;
    if (lines > c->lines_max) c->lines_max = lines;
    if (c->last_parity >= 0 && parity == c->last_parity) c->parity_ok = 0;
    c->last_parity = parity;
    // the white band's last row: where the mean of the row's middle falls under half of the band's level
    int top = -1, end = -1;
    for (int r = 4; r < lines - 4 && end < 0; r++) {
        double m = 0; for (int x = 300; x < 480; x++) m += luma[r * AAF_COLS + x];
        m /= 180;
        if (top < 0 && m > 200) top = r;
        if (top >= 0 && m < 160) end = r;                                // (the green bar under the band's middle: 112)
    }
    if (end > 0) { c->band_row += end; c->nband++; }
    const int r0 = end > 0 ? end + 20 : lines / 2, r1 = lines - 30;
    for (int r = r0 & ~1; r < r1; r += 2)
        for (int x = 0; x < AAF_COLS; x += 2) { c->sy[x] += luma[r * AAF_COLS + x]; c->su[x] += chroma[r * AAF_COLS + x] - 128.0; c->sv[x] += chroma[r * AAF_COLS + x + 1] - 128.0; }
    c->nacc += (r1 - (r0 & ~1) + 1) / 2;
    // (the white bar: pixels 44 .. 120 with NTSC, 26 .. 104 with PAL. The coloured bars are left out: where the
    // colour changes the subcarrier's rest in the luma differs from row to row, in the classic decoder as here.)
    for (int r = r0 + 1; r < r1; r++)
        for (int x = pal ? 26 : 44; x < (pal ? 104 : 120); x++) { const int dv = luma[r * AAF_COLS + x] - luma[(r - 1) * AAF_COLS + x]; c->dots += dv > 24 || dv < -24; c->dot_px++; }
}
static void cap_reset(cap_t *c) {
    c->keep = 1; c->dots = 0; c->dot_px = 0; c->nlag = 0; c->lines_min = 9999; c->lines_max = 0; c->parity_ok = 1; c->last_parity = -1; c->nacc = 0; c->nband = 0; c->band_row = 0;
    memset(c->sy, 0, sizeof c->sy); memset(c->su, 0, sizeof c->su); memset(c->sv, 0, sizeof c->sv);
}
typedef struct { double y[7], hue[7], sat[7], white_c, left, width; int ok; } barm_t;
typedef struct { int bri, con, sat, hue; } adj_t;   // the picture settings of a case (neutral: 0, 100, 100, 0)
static adj_t A = {0, 100, 100, 0};
// The bars from the fields kept: their edges (where the profile crosses half of a step), then each bar's middle half
// against full-range BT.601 (luma 255 y; Cb = 255 (B - y) / 1.772, Cr = 255 (R - y) / 1.402)
static barm_t bars_measure(const cap_t *c) {
    barm_t m; memset(&m, 0, sizeof m);
    if (c->nacc < 50) return m;
    double Y[AAF_COLS], Cb[AAF_COLS], Cr[AAF_COLS];
    for (int x = 0; x < AAF_COLS; x += 2) { Y[x] = c->sy[x] / c->nacc; Cb[x] = c->su[x] / c->nacc; Cr[x] = c->sv[x] / c->nacc; }
    // The bars' luma falls from bar to bar: the white bar's rise, then the six steps between bars, each where the
    // profile crosses the middle of the two standard values; a straight line through the seven places gives the
    // first edge and a bar's width (the seventh bar's end lies past the picture's right side).
    double e[7]; int ne = 0;
    for (int k = 0; k < 7; k++) {
        const double ya = k ? 255 * (.299 * bars[k - 1][0] + .587 * bars[k - 1][1] + .114 * bars[k - 1][2]) : 0;
        const double yb = 255 * (.299 * bars[k][0] + .587 * bars[k][1] + .114 * bars[k][2]), h = 0.5 * (ya + yb) * A.con / 100.0 + A.bri;
        const int from = k ? (int)e[k - 1] + 40 : 2;
        e[k] = -1;
        for (int x = (from + 1) & ~1; x < AAF_COLS - 2 && e[k] < 0; x += 2)
            if ((Y[x - 2] - h) * (Y[x] - h) <= 0 && Y[x] != Y[x - 2]) e[k] = x - 2 + 2 * (h - Y[x - 2]) / (Y[x] - Y[x - 2]);
        if (e[k] < 0) return m;
        ne++;
    }
    double sx = 0, sxx = 0, sxy = 0, sy_ = 0;
    for (int k = 0; k < ne; k++) { sx += k; sxx += k * k; sxy += k * e[k]; sy_ += e[k]; }
    const double w = (ne * sxy - sx * sy_) / (ne * sxx - sx * sx), l = (sy_ - w * sx) / ne;
    if (w < 60 || w > 160) return m;
    m.left = l; m.width = w; m.ok = 1;
    for (int k = 0; k < 7; k++) {
        const int x0 = (int)(l + (k + 0.25) * m.width) & ~1, x1 = k < 6 ? (int)(l + (k + 0.75) * m.width) : (int)(l + (k + 0.6) * m.width);
        double sy = 0, su = 0, sv = 0; int n = 0;
        for (int x = x0; x < x1; x += 2) { sy += Y[x]; su += Cb[x]; sv += Cr[x]; n++; }
        sy /= n; su /= n; sv /= n;
        const double R = bars[k][0], G = bars[k][1], B = bars[k][2], y = .299 * R + .587 * G + .114 * B;
        // (the settings: luma x contrast + brightness; the colour x saturation x contrast, turned in U, V by the hue)
        const double hr = A.hue * M_PI / 180, U0 = 255 * (B - y) * 0.492111, V0 = 255 * (R - y) * 0.877283, ks = A.sat / 100.0 * A.con / 100.0;
        const double tu = (U0 * cos(hr) - V0 * sin(hr)) / (1.772 * 0.492111), tv = (U0 * sin(hr) + V0 * cos(hr)) / (1.402 * 0.877283);
        m.y[k] = sy - (255 * y * A.con / 100.0 + A.bri);
        if (k) { m.hue[k] = atan2(sv * tu - su * tv, su * tu + sv * tv) * 180 / M_PI; m.sat[k] = hypot(su, sv) / hypot(tu, tv) / ks; }
        else m.white_c = hypot(su, sv);
    }
    return m;
}

// ---- running a case ----------------------------------------------------------------------------------------------
static int verbose, quick, fails, cases, use_ref = 1; static const char *only;
#define NSUM 64
static uint32_t sums[2][NSUM]; static int nsum;
static uint8_t fbuf[2][FLEN];
typedef struct { gen_t g; cap_t c; aaf_t *d; int nf; double t; } run_t;
static void run_open(run_t *r, int pal) {
    memset(r, 0, sizeof *r); r->g = gen_new(pal);
    r->d = aaf_new(on_field, &r->c); r->c.d = r->d; r->c.last_parity = -1;
    const aaf_picture_t p = {0, -1, A.bri, A.con, A.sat, A.hue, 100, 1, 100, 0, 0, 0};     // (as engine/tests/colourbars.c: STANDARD, Black level AUTO)
    aaf_set_picture(r->d, &p); aaf_set_line_cb(r->d, on_line);
    aaf_set_ref(r->d, use_ref);
}
static void run_for(run_t *r, double seconds) {
    const int n = (int)(seconds / FRAME_S);
    for (int i = 0; i < n; i++) {
        uint8_t *b = fbuf[r->nf++ & 1]; frame(&r->g, b);
        const uint64_t m64 = aaf_mc64(r->d, r->g.end_mc); r->c.fend = m64 ? (double)m64 : 0;   // (this frame's end, on the decoder's 64-bit count of the stamps)
        if (aaf_frame(r->d, b, FLEN)) { printf("    frame refused\n"); fails++; return; }
    }
    r->t += seconds;
}
// (until the decoder says locked with a vertical lock; returns the time it took, -1: not within max)
static double run_until_locked(run_t *r, double max) {
    for (double t = 0; t < max; t += 5 * FRAME_S) { aaf_stats_t s; aaf_stats(r->d, &s); if (s.locked && s.vlock) return t; run_for(r, 5 * FRAME_S); }
    return -1;
}
static int check(int ok, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#include <stdarg.h>
static int cur_bad;
static int check(int ok, const char *fmt, ...) {
    if (ok && !verbose) return ok;
    va_list ap; va_start(ap, fmt); printf("    %s ", ok ? "ok  " : "FAIL"); vprintf(fmt, ap); printf("\n"); va_end(ap);
    if (!ok) cur_bad++;
    return ok;
}
// (-q: these four, which between them run every NEON kernel - under an emulator a case takes a minute or two)
static int in_quick(const char *name) {
    static const char *const q[] = {"ntsc bars", "two antennas, stretches, units without a stamp, pal", "weak signal, 10 dB", "sound subcarrier 6.5 MHz"};
    for (unsigned i = 0; i < sizeof q / sizeof *q; i++) if (!strcmp(name, q[i])) return 1;
    return 0;
}
static int begin(const char *name) {
    if (only && strncmp(name, only, strlen(only))) return 0;
    if (quick && !in_quick(name)) return 0;
    cases++; cur_bad = 0; printf("%s\n", name); fflush(stdout); return 1;
}
// (AAF_TEST_DUMP=DIR: each case's last field as DIR/<n>.pgm, for a look)
static void dump(const run_t *r) {
    const char *dir = getenv("AAF_TEST_DUMP"); if (!dir || r->c.lines <= 0) return;
    char name[512]; snprintf(name, sizeof name, "%s/%02d%s.pgm", dir, cases, use_ref ? "" : "n");
    FILE *f = fopen(name, "wb"); if (!f) return;
    fprintf(f, "P5\n%d %d\n255\n", AAF_COLS, r->c.lines); fwrite(r->c.y, 1, (size_t)r->c.lines * AAF_COLS, f); fclose(f);
}
static void end(run_t *r) { dump(r); if (cur_bad) fails++; if (nsum < NSUM) sums[use_ref][nsum++] = r->c.sum; if (r->d) { aaf_free(r->d); r->d = NULL; } free(r->c.au); }
// the bars against the standard, within the given tolerances
static void check_bars(const cap_t *c, int pal, double tol_y, double tol_hue, double tol_sat, double tol_geo) {
    const barm_t m = bars_measure(c);
    if (!check(m.ok, "the bars were found in the picture")) return;
    double ey = 0, eh = 0, es = 0;
    for (int k = 0; k < 7; k++) {
        if (fabs(m.y[k]) > ey) ey = fabs(m.y[k]);
        if (k && fabs(m.hue[k]) > eh) eh = fabs(m.hue[k]);
        if (k && fabs(m.sat[k] - 1) > es) es = fabs(m.sat[k] - 1);
        if (verbose) { if (k) printf("      %-8s luma %+5.1f  hue %+5.1f deg  saturation %.3f\n", bar_names[k], m.y[k], m.hue[k], m.sat[k]); else printf("      %-8s luma %+5.1f  colour %.1f levels\n", bar_names[k], m.y[k], m.white_c); }
    }
    // a pixel is 1.125 read slots (67.5 ns): a bar's width in pixels follows from the standard's active line
    const double w = (act1(pal) - act0(pal)) / 7 / 67.5e-9;
    check(ey <= tol_y, "luma of every bar within %.1f levels of BT.601 (worst %.1f)", tol_y, ey);
    check(eh <= tol_hue, "hue within %.1f degrees (worst %.1f)", tol_hue, eh);
    check(es <= tol_sat, "saturation within %.0f %% (worst %.1f %%)", 100 * tol_sat, 100 * es);
    check(m.white_c <= 3.0, "no colour on the white bar (%.1f levels)", m.white_c);
    check(fabs(m.width - w) <= tol_geo, "a bar is %.1f pixels wide (the standard's: %.1f)", m.width, w);
    if (verbose) printf("      first bar's left edge at pixel %.1f, the white band ends at row %.1f\n", m.left, c->nband ? c->band_row / c->nband : -1.0);
}

// ---- the cases ---------------------------------------------------------------------------------------------------
static int cmpd(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }
// a clean signal: lock, standard, field structure, levels, colour, geometry, and how soon a row comes out
static void case_bars(const char *name, int pal, double df) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.df = df;
    const double tl = run_until_locked(&r, 1.0);
    check(tl >= 0 && tl <= 0.1, "line and vertical lock %.0f ms after the stream's start (limit 100)", tl * 1e3);
    run_for(&r, 0.3); cap_reset(&r.c); run_for(&r, 0.2);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(s.pal == pal && r.c.pal == pal, "the standard found: %s", s.pal ? "PAL" : "NTSC");
    check(s.lock_losses == 0, "no lock lost (%llu)", (unsigned long long)s.lock_losses);
    check(r.c.lines_min >= (pal ? 312 : 262) && r.c.lines_max <= (pal ? 313 : 263) && r.c.parity_ok, "fields of %d and %d lines, in turn", r.c.lines_min, r.c.lines_max);
    check(s.colour_locked && fabs(s.sc_hz - df) < 30, "the burst loop locked, the subcarrier %+.0f Hz off the receiver's clock (the camera's: %+.0f)", s.sc_hz, df);
    check(fabs(s.sync_mhz - 0.60) < 0.05 && fabs(s.sync_mhz - s.blank_mhz - 1.88) < 0.05, "levels: sync tip %.2f MHz above the LO (0.60), sync height %.2f MHz (1.88)", s.sync_mhz, s.sync_mhz - s.blank_mhz);
    check(fabs(s.line_us - line_len(pal) * 1e6) < 0.01, "line length %.3f us", s.line_us);
    // (the hue: the burst loop sets each line's phase at its burst and the decoder's subcarrier runs at the nominal
    // frequency from there, so with NTSC a camera df off drifts 360 x df x t along the line, 52.7 us to the right edge
    // - 1.9 degrees for 100 Hz. With PAL the two lines of a pair drift opposite ways and their mean does not move.)
    check_bars(&r.c, pal, 1.0, 1.5 + (pal ? 0 : 360 * fabs(df) * 52.7e-6), df ? 0.04 : 0.03, 0.5);
    check(r.c.dots == 0, "no pixel of the white bar stands out from the row above (%llu of %llu)", (unsigned long long)r.c.dots, (unsigned long long)r.c.dot_px);
    if (check(r.c.nlag > 1000, "rows were handed out one by one (%d)", r.c.nlag)) {
        qsort(r.c.lag, (size_t)r.c.nlag, sizeof(double), cmpd);
        const double med = r.c.lag[r.c.nlag / 2] * 1e6, mx = r.c.lag[r.c.nlag - 1] * 1e6;
        // (a row waits for the reads its filters reach and for its unit's end: docs/FAST.md, "Latency")
        check(med <= 330 && mx <= 480, "a row comes out %.0f us after its line's end on air (median; longest %.0f; limits 330, 480)", med, mx);
    }
    end(&r);
}
// what the stream does to the read grid and the antenna: the picture must not show it
static void case_stream(const char *name, int pal, double p_jump, double p_change, int nostamp_every, int ant_run, int dot_lim) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.p_jump = p_jump; r.g.p_change = p_change; r.g.nostamp_every = nostamp_every; r.g.ant_run = ant_run;
    r.g.amp[1] = 50; r.g.cph[1] = 0.37; r.g.dc[1][0] = -6; r.g.dc[1][1] = 5;
    const double tl = run_until_locked(&r, 1.0);
    check(tl >= 0 && tl <= 0.1, "lock %.0f ms after the stream's start", tl * 1e3);
    run_for(&r, 0.3); cap_reset(&r.c); run_for(&r, 0.3);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(s.lock_losses == 0, "no lock lost (%llu)", (unsigned long long)s.lock_losses);
    check(r.c.lines_min >= (pal ? 312 : 262) && r.c.lines_max <= (pal ? 313 : 263) && r.c.parity_ok, "fields of %d and %d lines, in turn", r.c.lines_min, r.c.lines_max);
    check_bars(&r.c, pal, 1.5, 2.0, 0.04, 0.5);
    // (a stretch placed a burst or two off its place leaves a mark of a pixel or two: counted, with a limit. This
    // stream is harder than the radio's: its stretches fall anywhere, at the rate of the radio's worst state.)
    check(r.c.dots * (uint64_t)dot_lim <= r.c.dot_px, "pixels of the white bar standing out from the row above: %llu of %llu (limit 1 in %d)", (unsigned long long)r.c.dots, (unsigned long long)r.c.dot_px, dot_lim);
    if (ant_run) check(fabs(s.share_b - 0.5) < 0.2 && s.units_b > 100, "antenna B's share of the units %.2f", s.share_b);
    if (nostamp_every) check(s.tl_nostamp >= 10, "units without a stamp went through (%llu)", (unsigned long long)s.tl_nostamp);
    if (verbose) printf("      units %llu, searched for stretches %llu, without a stamp %llu, pairs %llu\n", (unsigned long long)s.units, (unsigned long long)s.tl_dp, (unsigned long long)s.tl_nostamp, (unsigned long long)s.tl_pair);
    end(&r);
}
// a weak signal: the lock holds, the weak-signal stages come on, the picture is still the picture
static void case_weak(const char *name, int pal, double cn, double tol_y, double tol_hue, double tol_sat) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.cn_db = cn;
    const double tl = run_until_locked(&r, 1.5);
    check(tl >= 0 && tl <= 0.3, "lock %.0f ms after the stream's start (limit 300)", tl * 1e3);
    run_for(&r, 0.4); cap_reset(&r.c); run_for(&r, 0.4);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(s.locked && s.vlock && s.lock_losses <= 1, "the lock holds (lost %llu times)", (unsigned long long)s.lock_losses);
    check(fabs(s.cn_db - cn) < 3.0, "carrier to noise measured %.1f dB (made: %.0f)", s.cn_db, cn);
    check(s.weak_stage >= 1, "the weak-signal stage is on (%d)", s.weak_stage);
    check_bars(&r.c, pal, tol_y, tol_hue, tol_sat, 1.0);
    end(&r);
}
// no carrier at all: no lock, and fields of snow at the standard's pace (never a flat picture)
static void case_nosignal(void) {
    run_t r; if (!begin("no signal")) return;
    run_open(&r, 0); r.g.signal = 0; r.g.cn_db = 6; r.g.amp[0] = 60;
    run_for(&r, 0.4); cap_reset(&r.c); const uint64_t f0 = r.c.fields; run_for(&r, 0.5);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(!(s.locked && s.vlock), "no picture lock on noise");
    if (verbose) printf("      locked %d vlock %d, lock losses %llu, fields %llu of them without a picture %llu, lines %llu, C/N read %.1f dB\n", s.locked, s.vlock, (unsigned long long)s.lock_losses, (unsigned long long)s.fields, (unsigned long long)s.nosig_fields, (unsigned long long)s.lines, s.cn_db);
    const double rate = (double)(r.c.fields - f0) / 0.5;
    check(rate > 45 && rate < 65, "fields keep coming: %.0f a second", rate);
    double m = 0, v = 0; const int n = r.c.lines * AAF_COLS;
    for (int i = 0; i < n; i++) m += r.c.y[i];
    m /= n > 0 ? n : 1;
    for (int i = 0; i < n; i++) v += (r.c.y[i] - m) * (r.c.y[i] - m);
    v = sqrt(v / (n > 0 ? n : 1));
    check(n > 0 && v > 25, "the picture is snow: luma spread %.0f levels around %.0f", v, m);
    end(&r);
}
// the signal gone for a moment and back: locked again at once, and at the right place of the frame
static void case_dropout(const char *name, int pal) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.cn_db = 35;
    run_until_locked(&r, 1.0); run_for(&r, 0.3); cap_reset(&r.c); run_for(&r, 0.1);
    const double row0 = r.c.nband ? r.c.band_row / r.c.nband : -1;
    r.g.signal = 0; r.g.cn_db = 8; run_for(&r, 0.31);                    // (0.31 s: not a whole number of frames of the camera)
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(!s.locked || !s.vlock, "the lock goes with the signal");
    r.g.signal = 1; r.g.cn_db = 35;
    const double tl = run_until_locked(&r, 1.0);
    check(tl >= 0 && tl <= 0.15, "locked again %.0f ms after the signal is back (limit 150)", tl * 1e3);
    run_for(&r, 0.25); cap_reset(&r.c); run_for(&r, 0.2);
    const double row1 = r.c.nband ? r.c.band_row / r.c.nband : -1;
    check(row0 > 0 && fabs(row1 - row0) <= 0.6, "the picture stands where it stood: the white band ends at row %.1f (before: %.1f)", row1, row0);
    check(r.c.lines_min >= (pal ? 312 : 262) && r.c.lines_max <= (pal ? 313 : 263) && r.c.parity_ok, "fields of %d and %d lines, in turn", r.c.lines_min, r.c.lines_max);
    check_bars(&r.c, pal, 1.5, 2.0, 0.04, 0.5);
    end(&r);
}
// the camera's standard changed under the running receiver
static void case_standard(int to_pal) {
    run_t r; if (!begin(to_pal ? "ntsc camera, then pal" : "pal camera, then ntsc")) return;
    run_open(&r, !to_pal);
    run_until_locked(&r, 1.0); run_for(&r, 0.2);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(s.pal == !to_pal, "first %s", s.pal ? "PAL" : "NTSC");
    r.g.pal = to_pal; double t = 0;
    for (; t < 2.0; t += 0.02) { run_for(&r, 0.02); aaf_stats(r.d, &s); if (s.locked && s.vlock && s.pal == to_pal) break; }
    check(t < 1.0, "%s found within %.2f s of the change (limit 1 s)", to_pal ? "PAL" : "NTSC", t + 0.02);
    run_for(&r, 0.3); cap_reset(&r.c); run_for(&r, 0.2);
    check(r.c.lines_min >= (to_pal ? 312 : 262) && r.c.lines_max <= (to_pal ? 313 : 263), "fields of %d and %d lines", r.c.lines_min, r.c.lines_max);
    check_bars(&r.c, to_pal, 1.5, 2.0, 0.04, 0.5);
    end(&r);
}
// the picture settings do what they are defined to do (as the classic decoder's: engine/tests/colourbars.c)
static void case_settings(const char *name, adj_t a) {
    run_t r; if (!begin(name)) return;
    A = a; run_open(&r, 0);
    run_until_locked(&r, 1.0); run_for(&r, 0.3); cap_reset(&r.c); run_for(&r, 0.2);
    check_bars(&r.c, 0, 1.5, 1.5, 0.03, 0.5);
    end(&r); A = (adj_t){0, 100, 100, 0};
}
// sound: an FM subcarrier with a tone; the decoder's blocks through a plain discriminator
static void case_sound(int khz) {
    run_t r; char name[64]; snprintf(name, sizeof name, "sound subcarrier %.1f MHz", khz / 1000.0); if (!begin(name)) return;
    run_open(&r, 0); r.g.sound_khz = khz; r.g.sound_dev = 25e3; r.g.sound_hz = 1000; r.g.sound_mhz = 0.4;
    r.c.au = calloc(AU_MAX, sizeof *r.c.au); r.c.au_first = -1; r.c.au_last = -1;
    run_until_locked(&r, 1.0); run_for(&r, 0.25);
    aaf_set_audio(r.d, khz, on_audio, &r.c); cap_reset(&r.c); run_for(&r, 0.35);
    // the blocks from 0.05 s on (the last few may still lack a part), through a plain discriminator: Hz per block
    const int k0 = (int)(0.05 * AAF_AU_RATE), n = (int)(r.c.au_last - r.c.au_first) - 8 - k0;
    if (check(n > 50000, "sound blocks: %d in 0.3 s", n)) {
        float *fq = malloc(sizeof(float) * (size_t)n); int empty = 0;
        for (int i = 0; i < n; i++) {
            const double ar = r.c.au[k0 + i][0], ai = r.c.au[k0 + i][1], br = r.c.au[k0 + i + 1][0], bi = r.c.au[k0 + i + 1][1];
            empty += ar == 0 && ai == 0;
            fq[i] = (float)(atan2(bi * ar - br * ai, br * ar + bi * ai) / (2 * M_PI) * AAF_AU_RATE);
        }
        check(empty == 0, "no block is missing (%d)", empty);
        // the tone by its sine and cosine parts over whole periods; what is left over is noise (and the picture's crosstalk)
        const double w = 2 * M_PI * 1000.0 / AAF_AU_RATE; const int np = (int)(n / (AAF_AU_RATE / 1000.0)), m = (int)(np * AAF_AU_RATE / 1000.0);
        double mean = 0, a = 0, b = 0, res = 0;
        for (int i = 0; i < m; i++) mean += fq[i];
        mean /= m;
        for (int i = 0; i < m; i++) { a += (fq[i] - mean) * sin(w * i); b += (fq[i] - mean) * cos(w * i); }
        a *= 2.0 / m; b *= 2.0 / m;
        // (the leftover in the sound band: means over 14 blocks, 14.7 kHz, as a sound filter would leave it)
        int nb = 0;
        for (int i = 0; i + 14 <= m; i += 14) { double e = 0; for (int j = 0; j < 14; j++) e += fq[i + j] - mean - a * sin(w * (i + j)) - b * cos(w * (i + j)); e /= 14; res += e * e; nb++; }
        const double dev = hypot(a, b), snr = 10 * log10(0.5 * dev * dev / (res / nb + 1e-9));
        check(fabs(dev - 25e3) < 2500, "the tone's deviation %.1f kHz (made: 25.0)", dev / 1e3);
        check(fabs(mean) < 3000, "the subcarrier found %.1f kHz from where it was made", mean / 1e3);
        check(snr > 18, "tone to the rest below 15 kHz: %.0f dB (limit 18; the bars' colour is in it)", snr);
        free(fq);
    }
    check_bars(&r.c, 0, 2.0, 2.0, 0.05, 0.5);
    end(&r);
}

static void all(void) {
    case_bars("ntsc bars", 0, 0);
    case_bars("pal bars", 1, 0);
    case_bars("ntsc bars, the camera's subcarrier +150 Hz", 0, 150);     // (42 ppm: a camera's crystal and the receiver's together)
    case_bars("ntsc bars, the camera's subcarrier -150 Hz", 0, -150);
    case_bars("pal bars, the camera's subcarrier +200 Hz", 1, 200);
    // (recordings of the radio: 4 to 50 % of the units are searched for a stretch; one unit in 740 comes without a
    // stamp, never two in a row - here one in 150)
    case_stream("stretched reads, ntsc", 0, 0.3, 0.1, 0, 0, 300);
    case_stream("stretched reads, pal", 1, 0.3, 0.1, 0, 0, 300);
    case_stream("units without a stamp", 0, 0.3, 0.1, 150, 0, 300);
    case_stream("two antennas in turn", 0, 0.05, 0.02, 0, 3, 2000);
    case_stream("two antennas, stretches, units without a stamp, pal", 1, 0.3, 0.1, 150, 5, 300);
    case_weak("weak signal, 10 dB", 0, 10, 4, 6, 0.15);
    case_weak("weak signal, 8 dB, pal", 1, 8, 8, 10, 0.35);    // (the colour gate takes saturation off a signal this weak)
    case_nosignal();
    case_dropout("signal gone and back, ntsc", 0);
    case_dropout("signal gone and back, pal", 1);
    case_standard(1);
    case_standard(0);
    case_settings("settings: brightness +30, contrast 80 %", (adj_t){30, 80, 100, 0});
    case_settings("settings: saturation 50 %", (adj_t){0, 100, 50, 0});
    case_settings("settings: hue +45 degrees", (adj_t){0, 100, 100, 45});
    case_sound(6500);
    case_sound(6000);
}
int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) { if (!strcmp(argv[i], "-v")) verbose = 1; else if (!strcmp(argv[i], "-q")) quick = 1; else only = argv[i]; }
    all();
#if defined(__aarch64__) && !defined(AAF_NO_NEON)
    // the NEON kernels: every case again, and the same fields byte for byte
    const int n1 = nsum; nsum = 0; use_ref = 0;
    printf("-- the NEON kernels\n");
    all();
    int diff = 0;
    for (int i = 0; i < n1 && i < nsum; i++) diff += sums[0][i] != sums[1][i];
    printf("%s the NEON kernels' fields equal the reference's in %d of %d cases\n", diff || nsum != n1 ? "    FAIL" : "    ok  ", n1 - diff, n1);
    if (diff || nsum != n1) fails++;
#endif
    printf("%d of %d cases failed\n", fails, cases);
    return fails != 0;
}
