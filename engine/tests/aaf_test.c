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
#include <time.h>
#include "../aaf.h"
#pragma weak aaf_pair_cheap                     // (the mode 59 identity check links this file against an aaf.c without it)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define UR 2016                          // reads a unit
#define FLEN (78 + 2 * 2 * UR)           // a frame: header and two units of I, Q bytes
#define FINE 4                           // signal steps a native sample (89.6 MS/s)
#define BOX 8                            // edge shaping: two running means of this many steps (about 100 ns rise)
#define FRAME_S (2.0 * 2270 * 24 / 400e6) // a frame's length on air without stretches: 272.4 us
#define HN 1024                          // the carrier's phase kept for this many signal steps (echoes up to 2.8 us)
#define NSIN 48                          // sinusoids of a fading antenna's gain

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
    int nosync_lo, nosync_hi;            // field lines lo .. hi - 1 (both fields) have no sync pulse (0, 0: none)
    double amp[2], cph[2]; int dc[2][2]; // per antenna: carrier amplitude (counts), phase (turns), DC offset of I and Q
    double t0;                           // the camera's time at the stream's start (s): a start in the second field
    int mark;                            // 1: the white band in the first field only (which field is which, in the picture)
    int sound_khz; double sound_dev, sound_hz, sound_mhz;   // sound subcarrier: kHz (0 none), its deviation (Hz), the tone, its size in the video (MHz of carrier deviation)
    // state
    uint64_t rng; int64_t k; double ph, f_prev;
    double r1[3][BOX], r2[3][BOX], s1[3], s2[3]; int bi;
    double sph, aph;                     // the camera's subcarrier phase and the sound's (turns)
    int64_t pos; uint32_t seq; int unit_no, started;
    uint32_t end_mc;                     // the last frame's end on the radio's cycle counter (32 bits, as the stamps)
    double hist[HN];                     // the carrier's phase at the last HN signal steps (step k at k % HN)
    // the pair stream (frame_pairs): both antennas read at once, each with its own channel, noise and gain
    int pairs, G, NP, alt;               // on; radio cycles a pair; pairs a unit; A and B on alternate native samples (the native rate = the read rate, 2 x 400 / G MS/s)
    int phi, lagB;                       // the native grid against the stamps (bins); B's native sample this many later (pairs not simultaneous; alternating: B this many reads off its place)
    double cn2[2];                       // C/N per antenna at its mean power, dB (99: no noise): the same receiver noise in both chains (the better antenna's C/N sets it), the other antenna's signal that much weaker
    int fade; double v_ms, K;            // 0 static, 1 Rayleigh, 2 Rician (K); speed, m/s
    double e_us[2], e_db[2], e_hz[2];    // per antenna an echo: delay (0: none), level, its phase's drift (Hz)
    double agc;                          // the rms each chain's reads are held at (the gain from the unit before, in the header)
    double fw[2][NSIN + 1], fp[2][NSIN + 1], e_ph[2], gl[2]; int ch_init;
    // the radio's pair stream as measured (frame_aap1; bandwidth/lab2, mr2 HW variant): A and B alternate on the 22.4
    // MS/s stream, A every G cycles, B tau after A's read (tau2 instead in a share p_tau2 of the units; B a pair
    // later - after A's next read - in a share p_m1 of the units), one unit a frame, units apart by gap_lo .. gap_hi
    // cycles, a read slipping 4 cycles later (8 in one in 16) with p_slip a pair (the rest of the unit with it), the
    // stamps (e90 = cycles / 4, reset every 1703937) 17 .. 21 ticks before the first read
    int tau, tau2; double p_tau2, p_m1, p_slip; int gap_lo, gap_hi, stamp_jit;
    int64_t tcyc;                        // (frame_aap1) the next unit's first read, radio cycles
    int lock;                            // (frame_aap1) the target: native rate 20.0 MS/s locked to the reads (rate word 0x30000000), every read its own native sample
    int kind_every;                      // (frame_aap1) every this many units one of kind 1 (A on both channels; header byte 76; fusion-radio's policy)
    int iqimb;                           // (frame_aap1: each chain's I / Q imbalance - the box's, as mode 59's built-in balance takes it off)
    double bdk;                          // (frame_aap1: antenna B's path holds its signal this many native samples later - p12: -0.08 .. -0.22)
    double pol_db; int pol_lat, pol_k, pol_sel;   // (frame_aap1: the radio's policy auto (U4) - both antennas within pol_db of each other: both, else
                                         // both channels on the stronger (kind 1 A, 2 B); decided pol_lat units late; the last decision)
    int split;                           // (frame_aap1, not locked: each unit read in two parts - image 525537a6's USB window at about pair 845, the
                                         // reads after it 10 .. 40 cycles late; header 72 the window (cycles / 16, upper half set), header 32 the
                                         // span with the box's own excess, 97 cycles)
    double p_hdr;                        // (split: the header's wait this often 11 .. 23 cycles too long - p13: 39 .. 51 said where 28 was right, the
                                         // aliases a native sample (18 cycles) off: the reads' levels alike; the true wait then steady, 27 - 28)
    int kind_m;                          // (and B's place in those drawn as in the others: the box's, 2026-12-16 - else after A's read always)
    int end_stamps; double p_stamp_bad;  // (frame_aap1) the end stamps (image 271f0342: A's @16, B's @60, e90 ticks; B - A = 10 x order + 5, a CPU-armed unit), wrong (the other order) in this share of the units
    int tail;                            // (frame_aap1, kind units: the probe tail OUTSIDE the payload as image fb31be88's quiet units send it - this many
                                         // cycles (32 dual pairs and one LLI fetch a channel) after the data: in the header's span (32) and so in P (28 =
                                         // span / k, stretched), the end stamps after it (64 bit 3), the next unit's start that much later)
    int one;                                                        // (the AR9311's radio image: header byte 25 bit 7)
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
    if (tl < tsync && g->nosync_hi > g->nosync_lo) { const int hl = pal ? (h < 625 ? h : h - 625) : (h < 525 ? h : h - 525); if (hl / 2 >= g->nosync_lo && hl / 2 < g->nosync_hi) return; }   // (a pulse the receiver cannot find)
    if (tl < tsync) { *Y = sync; return; }
    const int hf = pal ? (h < 625 ? h : h - 625) : (h < 525 ? h : h - 525);
    const int first = pal ? 46 : 42, picline = hf >= first && hf < (pal ? 620 : 520);
    const int s = pal ? ((line & 1) ? -1 : 1) : 1;
    if (tl >= bur0 && tl < bur1) { *U = -bp * (pal ? M_SQRT1_2 : 1.0); *V = pal ? s * bp * M_SQRT1_2 : 0; return; }
    if (!picline || tl < act0(pal) || tl >= act1(pal)) return;
    if (hf < first + 2 * BAND_LINES) { if (!g->mark || h < half_lines / 2) *Y = setup + sc * 100.0; return; } // (the white band: 100 %)
    const int b = (int)((tl - act0(pal)) / (act1(pal) - act0(pal)) * 7); const double R = bars[b][0], G = bars[b][1], B = bars[b][2];
    const double y = .299 * R + .587 * G + .114 * B;
    *Y = setup + sc * 100 * y; *U = sc * 100 * 0.492111 * (B - y); *V = s * sc * 100 * 0.877283 * (R - y);
}

// The carrier's phase (turns) at native sample n: the signal stepped up to it, FINE steps a sample
static double carrier(gen_t *g, int64_t n) {
    const double dt = 1.0 / (22.4e6 * FINE), fsc = (g->pal ? 4433618.75 : 3579545.0 + 0.0) + g->df;
    const double tip = 0.60e6, kv = 1.88e6 / (g->pal ? 300.0 / 7.0 : 40.0), sync = g->pal ? -300.0 / 7.0 : -40.0;
    while (g->k <= n * FINE) {
        const double t = (double)g->k * dt + g->t0; double p[3];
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
        g->f_prev = f; g->hist[g->k % HN] = g->ph; g->k++;
    }
    return g->ph;
}

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
// One frame as the radio sends it. Time is in bins of 1/7 radio cycle: a read slot 168, a native sample 125 (aaf.c).
static void frame(gen_t *g, uint8_t *p) {
    if (!g->started) { g->started = 1; g->pos = 7 * 1000; if (!g->rng) g->rng = 88172645463325252ull; }
    memset(p, 0, FLEN); memcpy(p, "AAD1", 4); put32(p + 4, g->seq++); put32(p + 8, 2 * UR); p[24] = 59; p[27] = 5; if (g->one) p[25] |= 0x80;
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
        g->pos += 168 * (int64_t)(UR - 1 + (UR - 1) / 8 + (g->one && !u ? 2 : 4));   // the next unit's first read: 4 slots after the last (one: both units in one transfer of the radio, a burst's gap)
        g->end_mc = (uint32_t)(g->pos / 7);
        if (urand(g) < g->p_change) g->pos += 14 * (1 + (int)(urand(g) * 3));
    }
}
static gen_t gen_new(int pal) {
    gen_t g; memset(&g, 0, sizeof g);
    g.pal = pal; g.signal = 1; g.cn_db = 99; g.amp[0] = 90; g.amp[1] = 90; g.dc[0][0] = 3; g.dc[0][1] = -2;
    return g;
}

// ---- the pair stream: both antennas at once (aaf.h AAF_PAIR_MODE; engine/aaf_pairs.inc) ---------------------------
// The same camera and transmitter. Each antenna has its own channel: a complex gain (static; Rayleigh or Rician
// K fading as a sum of 48 sinusoids at the Doppler of v at 5.8 GHz, E|h|^2 = 1 - as bandwidth/fusion_sim/fusion.py),
// optionally an echo (delayed copy, its phase drifting), its own receiver noise (C/N at its mean power), its own gain
// control (each unit's gain from the unit before's power, in the header) and zero. A pair holds native sample
// floor((place + phi) / 125) of both chains (B lagB later: pairs not simultaneous), the pairs G cycles apart, N a unit.
// Alternating (g->alt): the native rate the read rate (a read every G / 2 cycles), A read at the pair's place and B
// half a pair later (lagB more reads off: B not where the decoder takes it), each a native sample of its own with its
// own receiver noise.
// the carrier's phase (turns) at native sample nf (a fraction: echoes), from the steps kept
static double ph_at(gen_t *g, double nf) {
    const double K = nf * FINE; const int64_t k0 = (int64_t)floor(K);
    if (g->k <= k0 + 1) carrier(g, (k0 + 1) / FINE + 1);
    const double p0 = g->hist[k0 % HN], p1 = g->hist[(k0 + 1) % HN]; double dp = p1 - p0; dp -= floor(dp + 0.5);
    return p0 + (K - (double)k0) * dp;
}
static void chan_init(gen_t *g) {
    for (int a = 0; a < 2; a++) {
        for (int m = 0; m <= NSIN; m++) { g->fw[a][m] = cos(2 * M_PI * urand(g)); g->fp[a][m] = 2 * M_PI * urand(g); }
        g->e_ph[a] = 2 * M_PI * urand(g); g->gl[a] = g->agc > 0 ? g->agc : 90;
    }
    g->ch_init = 1;
}
// antenna a's direct path at time t (s)
static void chan_gain(const gen_t *g, int a, double t, double *re, double *im) {
    if (!g->fade) { const double p = 0.3 + 1.1 * a; *re = cos(p); *im = sin(p); return; }
    const double fd = g->v_ms / (3e8 / 5.8e9); double r = 0, i = 0;
    for (int m = 0; m < NSIN; m++) { const double p = 2 * M_PI * fd * g->fw[a][m] * t + g->fp[a][m]; r += cos(p); i += sin(p); }
    r /= sqrt((double)NSIN); i /= sqrt((double)NSIN);
    if (g->fade == 2) { const double k1 = sqrt(g->K / (g->K + 1)), k2 = sqrt(1 / (g->K + 1)), p = 2 * M_PI * fd * g->fw[a][NSIN] * t + g->fp[a][NSIN]; r = k1 * cos(p) + k2 * r; i = k1 * sin(p) + k2 * i; }
    *re = r; *im = i;
}
static void put16(uint8_t *p, int v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
#define PLEN(n) (78 + 8 * (n))
static void frame_pairs(gen_t *g, uint8_t *p) {
    if (!g->started) { g->started = 1; g->pos = 7 * 1000; if (!g->rng) g->rng = 88172645463325252ull; }
    if (!g->ch_init) chan_init(g);
    const int N = g->NP; const int64_t G7 = 7 * (int64_t)g->G;
    memset(p, 0, PLEN(N)); memcpy(p, "AAD1", 4); put32(p + 4, g->seq++); put32(p + 8, 2 * (uint32_t)N); p[24] = 61; p[26] = (uint8_t)g->G; p[27] = g->alt ? 9 : 8;
    const int64_t H7 = G7 / 2;
    put32(p + 16, (uint32_t)(g->pos / 7));
    double sg[2], sa[2]; const double cr = g->cn2[0] > g->cn2[1] ? g->cn2[0] : g->cn2[1];
    for (int a = 0; a < 2; a++) { sg[a] = cr >= 99 ? 0 : pow(10.0, -cr / 20.0) * M_SQRT1_2; sa[a] = cr >= 99 ? 1 : pow(10.0, (g->cn2[a] - cr) / 20.0); }
    for (int u = 0; u < 2; u++) {
        g->unit_no++;
        const int r = g->nostamp_every && g->unit_no % g->nostamp_every == g->nostamp_every / 2 ? 0xffff : 8;
        uint8_t *q = p + 78 + 4 * N * u; uint32_t mc = 0; double pw[2] = {0, 0}; int gq[2];
        for (int a = 0; a < 2; a++) { gq[a] = (int)lrint(320.0 * log10(g->gl[a])); g->gl[a] = pow(10.0, gq[a] / 320.0); put16(p + 70 + 4 * u + 2 * a, gq[a]); }
        double h0[2][2], h1[2][2]; int64_t t0 = -1;
        for (int i = 0; i < N; i++) {
            const int64_t at = g->pos + G7 * i;
            if (i == r) mc = (uint32_t)(at / 7);
            if (!(i & 31)) {                                             // (the channels every 32 pairs, a straight line between)
                t0 = at; const int64_t t1 = at + 32 * G7;
                for (int a = 0; a < 2; a++) { chan_gain(g, a, t0 / 2.8e9, &h0[a][0], &h0[a][1]); chan_gain(g, a, t1 / 2.8e9, &h1[a][0], &h1[a][1]); }
            }
            const double fr = (double)(at - t0) / (32.0 * G7);
            const int64_t nA = (at + g->phi) / 125;
            for (int a = 0; a < 2; a++) {
                int64_t n = nA + (a ? g->lagB : 0); double nf = (double)n;   // (the native sample: its noise; its place in 22.4 MS/s samples: the signal)
                if (g->alt) { const int64_t x = at + (a ? H7 * (1 + g->lagB) : 0); n = x / H7; nf = (double)x / 125.0; }
                const double hr = sa[a] * (h0[a][0] + fr * (h1[a][0] - h0[a][0])), hi = sa[a] * (h0[a][1] + fr * (h1[a][1] - h0[a][1]));
                double I = 0, Q = 0;
                if (g->signal) {
                    const double ph = 2 * M_PI * ph_at(g, nf), c = cos(ph), s_ = sin(ph);
                    I = hr * c - hi * s_; Q = hr * s_ + hi * c;
                    if (g->e_us[a] > 0) {
                        const double ge = sa[a] * pow(10.0, g->e_db[a] / 20.0), pe = 2 * M_PI * ph_at(g, nf - g->e_us[a] * 22.4) + g->e_ph[a] + 2 * M_PI * g->e_hz[a] * (at / 2.8e9);
                        I += ge * cos(pe); Q += ge * sin(pe);
                    }
                }
                if (sg[a] > 0) { I += sg[a] * noise(n + (a ? (1ll << 40) : 0), 0); Q += sg[a] * noise(n + (a ? (1ll << 40) : 0), 1); }
                pw[a] += I * I + Q * Q;
                const long li = lrint(g->gl[a] * I + (a ? -1 : 2)), lq = lrint(g->gl[a] * Q + (a ? 3 : -2));   // (each chain's zero)
                q[4 * i + 2 * a] = (uint8_t)(int8_t)(li < -128 ? -128 : li > 127 ? 127 : li); q[4 * i + 2 * a + 1] = (uint8_t)(int8_t)(lq < -128 ? -128 : lq > 127 ? 127 : lq);
            }
        }
        if (g->agc > 0) for (int a = 0; a < 2; a++) { const double rms = sqrt(pw[a] / N); g->gl[a] = rms > 1e-3 ? g->agc / rms : 1000; if (g->gl[a] > 1000) g->gl[a] = 1000; }
        p[u ? 54 : 44] = (uint8_t)r; p[u ? 55 : 45] = (uint8_t)(r >> 8); put32(p + (u ? 50 : 46), mc);
        g->pos += G7 * N;
        g->end_mc = (uint32_t)(g->pos / 7);
        if (urand(g) < g->p_change) g->pos += 14 * (1 + (int)(urand(g) * 3));   // (a unit change stretched by 2 .. 6 cycles)
    }
}

#define ALEN(n) (78 + 4 * (n))
static void frame_aap1(gen_t *g, uint8_t *p) {
    if (!g->started) { g->started = 1; g->tcyc = 1000; if (!g->rng) g->rng = 88172645463325252ull; }
    if (!g->ch_init) chan_init(g);
    const int N = g->NP, G = g->G;
    memset(p, 0, ALEN(N)); memcpy(p, "AAP1", 4); put32(p + 4, g->seq); put32(p + 8, (uint32_t)N); put32(p + 12, g->seq); g->seq++;
    p[24] = 61; p[25] = 0x40; p[27] = 16; put32(p + 28, (uint32_t)(256 * G)); put32(p + 36, g->lock ? 0x30000000u : 0x276db6dcu); p[65] = 3; p[77] = 255;
    if (g->lock) g->tcyc -= g->tcyc % (G / 2);                  // (the reads on the native samples' grid)
    const int64_t t0 = g->tcyc, e90 = (t0 / 4) % 1703937; const int dA = 17 + (int)(urand(g) * (g->stamp_jit ? 5 : 1)) + (g->stamp_jit ? 0 : 2), dB = dA - 5 + (int)(urand(g) * (g->stamp_jit ? 3 : 1));
    put16(p + 40, (int)((e90 - dA + 1703937) % 1703937) & 0xffff); put32(p + 44, (uint32_t)((e90 - dB + 1703937) % 1703937));
    put32(p + 20, (uint32_t)(t0 - 4 * dA - (getenv("AAF_TEST_T0EXACT") ? 0 : (int)(urand(g) * 4))));
    int kind = g->kind_every && g->seq % g->kind_every == 0 ? 1 : 0;   // (seq: already counted on)
    if (g->pol_db > 0) {                                         // (policy auto: from the antennas' gains as the unit before began - the radio's one unit late)
        kind = g->pol_k; double hr, hi, pa, pb; chan_gain(g, 0, g->tcyc / 4e8, &hr, &hi); pa = hr * hr + hi * hi; chan_gain(g, 1, g->tcyc / 4e8, &hr, &hi); pb = hr * hr + hi * hi;
        pa *= pow(10.0, g->cn2[0] / 10.0); pb *= pow(10.0, g->cn2[1] / 10.0);
        const double r = 10 * log10((pa + 1e-12) / (pb + 1e-12)); g->pol_k = g->pol_sel ? (r > 0 ? 1 : 2) : fabs(r) <= g->pol_db ? 0 : r > 0 ? 1 : 2;
        if (!g->pol_lat) kind = g->pol_k;
    }
    p[76] = (uint8_t)(kind | (g->pol_sel ? 0x4c : 0));             // (policy sel: the probe tail [2], chosen from the unit before [3], policy 4 [6:4])
    const int tau = urand(g) < g->p_tau2 ? g->tau2 : g->tau, m = kind && !g->kind_m ? 0 : urand(g) < g->p_m1 ? 1 : 0;
    if (g->end_stamps) {                                         // (only then: the other cases' random numbers as before)
        const int ms = urand(g) < g->p_stamp_bad ? 1 - m : m; const uint32_t ea = (uint32_t)((e90 + 1000 + (int64_t)N * G / 4) % 1703937), eb = (ea + 10 * (uint32_t)ms + 5) % 1703937;
        put32(p + 16, ea); put32(p + 60, eb);
    }
    double sg[2], sa[2]; const double cr = g->cn2[0] > g->cn2[1] ? g->cn2[0] : g->cn2[1];
    for (int a = 0; a < 2; a++) { sg[a] = cr >= 99 ? 0 : pow(10.0, -cr / 20.0) * M_SQRT1_2; sa[a] = cr >= 99 ? 1 : pow(10.0, (g->cn2[a] - cr) / 20.0); }
    static int64_t tA[4100]; int64_t sl = 0;                     // (each A read's time, slips in)
    int wp = 0, wj = 0;                                          // (split: the window's pair, the reads' wait)
    if (g->split && !g->lock) { wp = 830 + (int)(urand(g) * 50); wj = g->p_hdr > 0 ? 27 + (urand(g) < 0.5) : 10 + (int)(urand(g) * 31); }   // (p_hdr: the wait steady, 27 - 28 cycles, as the box's - its header the one that wanders)
    for (int i = 0; i < N + 2; i++) { if (i && !g->lock && urand(g) < g->p_slip) sl += urand(g) < 0.0625 ? 8 : 4; tA[i] = g->tcyc + (int64_t)G * i + sl + (wp && i >= wp ? wj : 0); }
    double pw[2] = {0, 0}; int gq[2];
    for (int a = 0; a < 2; a++) { gq[a] = (int)lrint(320.0 * log10(g->gl[a])); g->gl[a] = pow(10.0, gq[a] / 320.0); }
    uint8_t *q = p + 78; double h0[2][2], h1[2][2]; int64_t c0 = -1;
    for (int i = 0; i < N; i++) {
        if (!(i & 31)) { c0 = tA[i]; for (int a = 0; a < 2; a++) { chan_gain(g, a, c0 / 4e8, &h0[a][0], &h0[a][1]); chan_gain(g, a, (c0 + 32 * G) / 4e8, &h1[a][0], &h1[a][1]); } }
        for (int a0 = 0; a0 < 2; a0++) {
            const int a = kind ? kind - 1 : a0;                  // (kind 1: antenna A read by both channels; 2: B)
            const int64_t t = a0 ? tA[i + m] + tau + (g->lagB ? (int64_t)g->lagB * G / 2 : 0) : tA[i];   // (lagB: B half a pair off its place more)
            const int64_t n = g->lock ? t / (G / 2) : (7 * t + g->phi) / 125;   // (the native sample the read holds)
            const double nf = (g->lock ? 7.0 * (double)t / 125.0 : (double)n) + (a == 1 ? g->bdk : 0);   // (its instant, in 22.4 MS/s samples; B's path's own delay)
            const double fr = (double)(t - c0) / (32.0 * G);
            const double hr = sa[a] * (h0[a][0] + fr * (h1[a][0] - h0[a][0])), hi = sa[a] * (h0[a][1] + fr * (h1[a][1] - h0[a][1]));
            double I = 0, Q = 0;
            if (g->signal) {
                const double ph = 2 * M_PI * ph_at(g, nf), c = cos(ph), s_ = sin(ph);
                I = hr * c - hi * s_; Q = hr * s_ + hi * c;
                if (g->e_us[a] > 0) {
                    const double ge = sa[a] * pow(10.0, g->e_db[a] / 20.0), pe = 2 * M_PI * ph_at(g, nf - g->e_us[a] * 22.4) + g->e_ph[a] + 2 * M_PI * g->e_hz[a] * (t / 4e8);
                    I += ge * cos(pe); Q += ge * sin(pe);
                }
            }
            if (sg[a] > 0) { I += sg[a] * noise(n + (a ? (1ll << 40) : 0), 0); Q += sg[a] * noise(n + (a ? (1ll << 40) : 0), 1); }
            if (g->iqimb) { static const double QA[2] = {0.0395, -0.0055}, QB[2] = {-0.0740, -0.0602}; Q = (Q - QB[a] * I) / (1 + QA[a]); }   // (Q' = (1 + qa) Q + qb I gives the true Q back)
            pw[a0] += I * I + Q * Q;
            const long li = lrint(g->gl[a] * I + (a0 ? -1 : 2)), lq = lrint(g->gl[a] * Q + (a0 ? 3 : -2));   // (each channel's zero)
            q[4 * i + 2 * a0] = (uint8_t)(int8_t)(li < -128 ? -128 : li > 127 ? 127 : li); q[4 * i + 2 * a0 + 1] = (uint8_t)(int8_t)(lq < -128 ? -128 : lq > 127 ? 127 : lq);
        }
    }
    if (g->agc > 0) for (int a = 0; a < 2; a++) { const double rms = sqrt(pw[a] / N); g->gl[a] = rms > 1e-3 ? g->agc / rms : 1000; if (g->gl[a] > 1000) g->gl[a] = 1000; }
    const int tl = g->tail > 0 && kind ? g->tail : 0;            // (the probe tail's time: kinds 3 / 4 only, after the data)
    put32(p + 32, (uint32_t)(tA[N - 1] + G - t0 + (wp ? 97 + (g->p_hdr > 0 && urand(g) < g->p_hdr ? 11 + (int)(urand(g) * 13) : 0) : 0) + tl));
    if (wp) put32(p + 72, (uint32_t)((int64_t)G * wp / 16) | (1u << 16));
    if (tl) {                                                    // (the radio's own: P = the unit's cycles / k, the end stamps after the tail)
        uint32_t sp; memcpy(&sp, p + 32, 4); put32(p + 28, (uint32_t)(((uint64_t)sp << 8) / (uint32_t)N));
        p[64] |= 8;
        if (g->end_stamps) { uint32_t e; for (int o = 16; o <= 60; o += 44) { memcpy(&e, p + o, 4); put32(p + o, (e + (uint32_t)tl / 4) % 1703937); } }
    }
    g->end_mc = (uint32_t)(tA[N - 1] + G + tl);
    g->tcyc = tA[N - 1] + G + tl + g->gap_lo + (int64_t)(urand(g) * (g->gap_hi - g->gap_lo + 1));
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
    // paint (case_fadehold): after each field the decoder's field buffer is painted this luma (0: off), so a row the next
    // field does not draw stands out; per field the rows the line call had and whether they came in order
    int paint, prow; uint8_t got[AAF_MAX_FIELD_LINES]; uint64_t stale, stale_fields, unordered, rows_missed;
    // pchk (the field mark, gen_t.mark): per field handed out with a lock, after one that was too (a field begun before
    // the lock is not placed by it), its parity against the field the camera sent; pseq: the first fields so, for a look
    // (parity + 2 x the camera's first field + 4 x locked: 5 and 6 are right, 4 and 7 the fields swapped)
    int pchk, plk; uint64_t p_n, p_bad; char pseq[64]; int npseq;
    // pace (case_pace): the stream frame each field is handed out at (fno: the frame being decoded), the longest and
    // shortest gap between two fields in frames; held: per field the picture's rows the same as at the field before's
    // call (the application's copy of the rows, as the line call gives them)
    int pace; int64_t fno, flast; int fmax, fmin; uint64_t pf; uint8_t app[AAF_MAX_FIELD_LINES][AAF_COLS], snap[AAF_MAX_FIELD_LINES][AAF_COLS]; int hmax; uint64_t hsum;
    double ws[AAF_COLS], ws2[AAF_COLS]; int wn;    // the white bar's pixels: sums and squares per column over the rows kept (its noise)
    double eg_r2, eg_f, eg_f2; long eg_n, eg_nf;  // the white bar's left edge per row (case_pair_edges): squares of each row's place about its field's mean; the fields' means
} cap_t;
static void on_line(void *user, int row, const uint8_t *luma, const uint8_t *chroma, int pal) {
    cap_t *c = user; (void)luma; (void)chroma; (void)pal;
    if (c->pace && row >= 0 && row < AAF_MAX_FIELD_LINES) memcpy(c->app[row], luma, AAF_COLS);
    if (c->paint && row >= 0 && row < AAF_MAX_FIELD_LINES) { if (row <= c->prow) c->unordered++; c->prow = row; c->got[row] = 1; }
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
static void on_field_m(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    cap_t *c = user; (void)line_us; (void)no;
    c->fields++; c->pal = pal; c->lines = lines;
    if (c->pace) {
        if (c->flast >= 0) { const int g = (int)(c->fno - c->flast); if (g > c->fmax) c->fmax = g; if (g < c->fmin) c->fmin = g; c->pf++; }
        c->flast = c->fno;
        int h = 0; for (int r = 30; r < lines - 6; r++) { h += !memcmp(c->app[r], c->snap[r], AAF_COLS); memcpy(c->snap[r], c->app[r], AAF_COLS); }
        if (c->pf) { if (h > c->hmax) c->hmax = h; c->hsum += (uint64_t)h; }
    }
    for (int i = 0; i < lines * AAF_COLS; i++) c->sum = (c->sum ^ luma[i]) * 16777619u;
    for (int i = 0; i < lines * AAF_COLS; i++) c->sum = (c->sum ^ chroma[i]) * 16777619u;
    memcpy(c->y, luma, (size_t)lines * AAF_COLS); memcpy(c->c, chroma, (size_t)lines * AAF_COLS);
    if (c->pchk) {
        // (the band's rows 30 .. 40 in the middle: white in the first field, black in the second)
        double m = 0; for (int r = 30; r < 40; r++) for (int x = 300; x < 480; x++) m += luma[r * AAF_COLS + x];
        m /= 10 * 180; const int f1 = m > 128; aaf_stats_t s; aaf_stats(c->d, &s); const int lk = s.locked && s.vlock;
        if (c->npseq < 63) { c->pseq[c->npseq++] = (char)('0' + parity + 2 * f1 + 4 * lk); c->pseq[c->npseq] = 0; }
        if (lk && c->plk) { c->p_n++; c->p_bad += (parity ^ f1) != 1; }     // (the first field: parity 0 - as the decoder counts)
        c->plk = lk;
    }
    if (c->paint) {         // (the picture's rows: the band's and the bars', clear of the vertical interval)
        int st = 0;
        for (int r = 30; r < lines - 6; r++) {
            // (a row with 48 or more pixels of the paint: the fade's columns left as the field before had them)
            int n = 0; for (int x = 100; x < 700; x++) n += luma[r * AAF_COLS + x] == c->paint;
            if (n >= 48) st++;
            if (c->keep && !c->got[r]) c->rows_missed++;
        }
        if (c->keep) { c->stale += (uint64_t)st; c->stale_fields += st > 0; }
        memset(c->got, 0, sizeof c->got); c->prow = -1;    // (the paint itself: on_field, after the measures)
    }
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
    for (int r = r0 + 1; r < r1; r++) for (int x = pal ? 34 : 52; x < (pal ? 96 : 112); x++) { const double v = luma[r * AAF_COLS + x]; c->ws[x] += v; c->ws2[x] += v * v; }
    c->wn += r1 - r0 - 1;
    {   // the white bar's left edge in groups of 16 rows (their mean crossing 128, to a part of a pixel - the loop's moves
        // span tens of lines, a pixel's noise does not): each group's place about the field's mean, and that mean
        static double ex[AAF_MAX_FIELD_LINES]; int ne = 0; double m = 0;
        for (int r = r0; r + 16 <= r1; r += 16) {
            double pr[96]; const int xe = pal ? 70 : 85;
            for (int x = 18; x <= xe; x++) { int a = 0; for (int k = 0; k < 16; k++) a += luma[(r + k) * AAF_COLS + x]; pr[x - 18] = a / 16.0; }
            for (int x = 19; x <= xe; x++) if (pr[x - 19] < 128 && pr[x - 18] >= 128) { ex[ne] = x - 1 + (128 - pr[x - 19]) / (pr[x - 18] - pr[x - 19]); m += ex[ne++]; break; }
        }
        if (ne >= 6) { m /= ne; for (int i = 0; i < ne; i++) c->eg_r2 += (ex[i] - m) * (ex[i] - m); c->eg_n += ne; c->eg_f += m; c->eg_f2 += m * m; c->eg_nf++; }
    }
}
static void on_field(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    on_field_m(user, luma, chroma, lines, pal, line_us, parity, no);
    const cap_t *c = user;
    // (the callback's buffer is the decoder's own. The paint is darker than the picture's black: the fill keeps a pixel
    // of the field before that is near white - an OSD's - and one in the range of the rows around it)
    if (c->paint) memset((uint8_t *)(uintptr_t)luma, c->paint, (size_t)AAF_MAX_FIELD_LINES * AAF_COLS);
}
static void cap_reset(cap_t *c) {
    c->keep = 1; c->dots = 0; c->dot_px = 0; c->nlag = 0; c->lines_min = 9999; c->lines_max = 0; c->parity_ok = 1; c->last_parity = -1; c->nacc = 0; c->nband = 0; c->band_row = 0;
    memset(c->sy, 0, sizeof c->sy); memset(c->su, 0, sizeof c->su); memset(c->sv, 0, sizeof c->sv);
    memset(c->ws, 0, sizeof c->ws); memset(c->ws2, 0, sizeof c->ws2); c->wn = 0;
    c->eg_r2 = c->eg_f = c->eg_f2 = 0; c->eg_n = c->eg_nf = 0;
}
// the white bar's noise: rms of its pixels about their column's mean (levels)
static double white_noise(const cap_t *c, int pal) {
    double v = 0; int n = 0;
    if (c->wn < 2) return -1;
    for (int x = pal ? 34 : 52; x < (pal ? 96 : 112); x++) { const double m = c->ws[x] / c->wn; v += c->ws2[x] / c->wn - m * m; n++; }
    return sqrt(v / n);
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
        uint8_t *b = fbuf[r->nf & 1]; r->c.fno = r->nf++; frame(&r->g, b);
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
    static const char *const q[] = {"ntsc bars", "two antennas, stretches, units without a stamp, pal", "weak signal, 10 dB", "sound subcarrier 6.5 MHz", "pairs: static, C/N 14", "alternating: static, C/N 14", "radio stream: static, C/N 14", "radio stream: Rayleigh 20 m/s, C/N 14, against selection", "radio stream 22.4: static, C/N 14", "radio stream: sound 6.5 MHz, pal, C/N 14", "default rate: static, C/N 14", "default rate: kind 1 every 4th unit, B a read on in half of all", "default rate: every unit the governor's way (one chain), A 14 B 20 dB", "default rate: one antenna on both channels, C/N 9"};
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
static void end(run_t *r) { if (verbose) printf("      the fields' checksum %08x\n", r->c.sum); dump(r); if (cur_bad) fails++; if (nsum < NSUM) sums[use_ref][nsum++] = r->c.sum; if (r->d) { aaf_free(r->d); r->d = NULL; } free(r->c.au); }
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
// The reception log's figure for the fast decoder (aaf_stats_t.miss_run, .miss_run_line, read as each field is handed
// out): the field's longest run of lines whose sync pulse was not found, and the field line it began on. A clean
// signal has next to none; a stretch of 31 lines without a pulse from field line 30 on in every field (what flight logs
// of 2026-12-14 showed, 18 - 36 lines) is counted as 31 lines from line 30 or 31 (the second field is a line longer at
// its start), and an old lock rides it out.
static void case_miss_run(void) {
    run_t r; if (!begin("ntsc, the longest run of lines without a sync pulse in each field")) return;
    run_open(&r, 0); r.g.cn_db = 30;
    run_until_locked(&r, 1.0); run_for(&r, 0.3);
    aaf_stats_t s; aaf_stats(r.d, &s); uint64_t f0 = s.fields; const uint64_t l0 = s.lock_losses;
    int n = 0, cmax = -1;
    for (int i = 0; i < 1000 && n < 12; i++) { run_for(&r, FRAME_S); aaf_stats(r.d, &s); if (s.fields != f0) { f0 = s.fields; n++; if (s.miss_run > cmax) cmax = s.miss_run; } }
    check(n == 12 && cmax >= 0 && cmax <= 3, "a clean signal: at most %d lines in a row without a pulse in %d fields (limit 3)", cmax, n);
    r.g.nosync_lo = 30; r.g.nosync_hi = 61; run_for(&r, 0.05);
    aaf_stats(r.d, &s); f0 = s.fields; n = 0;
    int rmin = 9999, rmax = -1, lmin = 9999, lmax = -1;
    for (int i = 0; i < 1000 && n < 12; i++) {
        run_for(&r, FRAME_S); aaf_stats(r.d, &s);
        if (s.fields == f0) continue;
        f0 = s.fields; n++;
        if (s.miss_run < rmin) rmin = s.miss_run;
        if (s.miss_run > rmax) rmax = s.miss_run;
        if (s.miss_run_line < lmin) lmin = s.miss_run_line;
        if (s.miss_run_line > lmax) lmax = s.miss_run_line;
    }
    check(n == 12 && rmin == 31 && rmax == 31, "31 lines without a pulse in every field: counted %d .. %d in %d fields", rmin, rmax, n);
    check(lmin >= 30 && lmax <= 31, "from field line 30 or 31: %d .. %d", lmin, lmax);
    aaf_stats(r.d, &s);
    check(s.lock_losses == l0, "the lock rode it out (lost %llu times)", (unsigned long long)(s.lock_losses - l0));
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
// Every field has a stretch of lines whose sync pulse is not found (flight logs of 2026-12-14: 18 to 36 lines a field
// in half of the locked fields, at 25 - 35 dB C/N). A lock that has held rides through it; one lost there (the
// carrier jammed for 30 ms) must come back and stay, not be lost again in every field.
static void case_sync_stretch(void) {
    run_t r; if (!begin("a stretch of 31 lines without sync in every field, the lock lost once")) return;
    run_open(&r, 0); r.g.cn_db = 30;
    run_until_locked(&r, 1.0); run_for(&r, 0.3);
    r.g.nosync_lo = 30; r.g.nosync_hi = 61; run_for(&r, 0.2);
    aaf_stats_t s; aaf_stats(r.d, &s); const uint64_t l0 = s.lock_losses;
    check(l0 == 0, "the lock rides through the stretch (lost %llu times)", (unsigned long long)l0);
    r.g.signal = 0; r.g.cn_db = 0; run_for(&r, 0.03); r.g.signal = 1; r.g.cn_db = 30;     // (noise at the carrier's power: no fade, the lock goes)
    aaf_stats(r.d, &s); const uint64_t l1 = s.lock_losses;
    check(l1 > l0, "the jam ends the lock (lost %llu times)", (unsigned long long)(l1 - l0));
    run_for(&r, 0.15); aaf_stats(r.d, &s); const uint64_t l2 = s.lock_losses;
    run_for(&r, 0.5); aaf_stats(r.d, &s);
    check(s.locked && s.vlock, "locked again");
    check(s.lock_losses == l2, "and kept: lost %llu times in the 0.5 s after it (every field: 30)", (unsigned long long)(s.lock_losses - l2));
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
// The sound blocks from 0.05 s on (the last few may still lack a part), through a plain discriminator: Hz per block;
// the 1 kHz tone by its sine and cosine parts over whole periods, what is left over the noise (and the picture's
// crosstalk), in the sound band: means over 14 blocks, 14.7 kHz, as a sound filter would leave it. 0: too few blocks.
static int sound_measure(const cap_t *c, int *n_, int *empty_, double *dev_, double *mean_, double *snr_) {
    const int k0 = (int)(0.05 * AAF_AU_RATE), n = (int)(c->au_last - c->au_first) - 8 - k0;
    *n_ = n; if (n <= 50000) return 0;
    float *fq = malloc(sizeof(float) * (size_t)n); int empty = 0;
    for (int i = 0; i < n; i++) {
        const double ar = c->au[k0 + i][0], ai = c->au[k0 + i][1], br = c->au[k0 + i + 1][0], bi = c->au[k0 + i + 1][1];
        empty += ar == 0 && ai == 0;
        fq[i] = (float)(atan2(bi * ar - br * ai, br * ar + bi * ai) / (2 * M_PI) * AAF_AU_RATE);
    }
    const double w = 2 * M_PI * 1000.0 / AAF_AU_RATE; const int np = (int)(n / (AAF_AU_RATE / 1000.0)), m = (int)(np * AAF_AU_RATE / 1000.0);
    double mean = 0, a = 0, b = 0, res = 0;
    for (int i = 0; i < m; i++) mean += fq[i];
    mean /= m;
    for (int i = 0; i < m; i++) { a += (fq[i] - mean) * sin(w * i); b += (fq[i] - mean) * cos(w * i); }
    a *= 2.0 / m; b *= 2.0 / m;
    int nb = 0;
    for (int i = 0; i + 14 <= m; i += 14) { double e = 0; for (int j = 0; j < 14; j++) e += fq[i + j] - mean - a * sin(w * (i + j)) - b * cos(w * (i + j)); e /= 14; res += e * e; nb++; }
    const double dev = hypot(a, b);
    *empty_ = empty; *dev_ = dev; *mean_ = mean; *snr_ = 10 * log10(0.5 * dev * dev / (res / nb + 1e-9));
    free(fq);
    return 1;
}
// sound: an FM subcarrier with a tone; the decoder's blocks through a plain discriminator
static void case_sound(int khz) {
    run_t r; char name[64]; snprintf(name, sizeof name, "sound subcarrier %.1f MHz", khz / 1000.0); if (!begin(name)) return;
    run_open(&r, 0); r.g.sound_khz = khz; r.g.sound_dev = 25e3; r.g.sound_hz = 1000; r.g.sound_mhz = 0.4;
    r.c.au = calloc(AU_MAX, sizeof *r.c.au); r.c.au_first = -1; r.c.au_last = -1;
    run_until_locked(&r, 1.0); run_for(&r, 0.25);
    aaf_set_audio(r.d, khz, on_audio, &r.c); cap_reset(&r.c); run_for(&r, 0.35);
    int n, empty; double dev, mean, snr;
    const int ok = sound_measure(&r.c, &n, &empty, &dev, &mean, &snr);
    if (check(ok, "sound blocks: %d in 0.3 s", n)) {
        check(empty == 0, "no block is missing (%d)", empty);
        check(fabs(dev - 25e3) < 2500, "the tone's deviation %.1f kHz (made: 25.0)", dev / 1e3);
        check(fabs(mean) < 3000, "the subcarrier found %.1f kHz from where it was made", mean / 1e3);
        check(snr > 18, "tone to the rest below 15 kHz: %.0f dB (limit 18; the bars' colour is in it)", snr);
    }
    check_bars(&r.c, 0, 2.0, 2.0, 0.05, 0.5);
    end(&r);
}

// The fade hold over short fades - an antenna change, a null: a unit or less of nothing - in a picture that changes
// completely from field to field (the decoder's field buffer is painted after each one). A row the hold kept would
// show the paint: each short run of kept rows has to be made again from the field's own rows around it, and the line
// call has to have every row of the picture, in order.
static void case_fadehold(const char *name) {
    run_t r; if (!begin(name)) return;
    run_open(&r, 0);
    aaf_set_fade_hold(r.d, 1000); r.c.paint = 1; r.c.prow = -1;   // (below the picture's black, beyond the fill's range test; not near white)
    const double tl = run_until_locked(&r, 1.5);
    check(tl >= 0, "locked");
    run_for(&r, 0.3); cap_reset(&r.c);
    uint64_t rng = 99; int gap = 3, nf = 0;
    for (int i = 0; i < (int)(0.5 / FRAME_S); i++) {
        uint8_t *b = fbuf[r.nf++ & 1]; frame(&r.g, b);
        if (--gap == 0) {                       // (every 2 - 6 frames, 252 .. 2016 reads)
            rng = rng * 6364136223846793005ull + 1442695040888963407ull;
            static const int len[] = {252, 504, 1008, 2016};
            // (from an eighth of a unit's start, as the hold looks at them: a fade across two eighths, half of each, is
            // under its threshold - a known limit of the hold, not of what it does with the rows it keeps)
            const int n = len[(rng >> 33) & 3], r0 = 252 * (int)((rng >> 40) % (uint64_t)((2 * UR - n) / 252 + 1));
            uint8_t *q = b + 78;
            for (int k = r0; k < r0 + n; k++) { q[2 * k] = (uint8_t)(int8_t)(r.g.dc[0][0] + (int)((k * 7) % 3) - 1); q[2 * k + 1] = (uint8_t)(int8_t)(r.g.dc[0][1] + (int)((k * 5) % 3) - 1); }
            gap = 2 + (int)((rng >> 50) % 5); nf++;
        }
        const uint64_t m64 = aaf_mc64(r.d, r.g.end_mc); r.c.fend = m64 ? (double)m64 : 0;
        if (aaf_frame(r.d, b, FLEN)) { printf("    frame refused\n"); fails++; break; }
    }
    aaf_stats_t s; aaf_stats(r.d, &s);
    if (verbose) printf("      %d fades; rows in a fade %llu, made again %llu, %.0f %% of their width; stale rows %llu in %llu fields; rows not handed out %llu, out of order %llu\n", nf,
                        (unsigned long long)s.held_rows, (unsigned long long)s.held_filled, s.held_rows ? 100.0 * (double)s.held_px / ((double)s.held_rows * AAF_COLS) : 0.0, (unsigned long long)r.c.stale, (unsigned long long)r.c.stale_fields, (unsigned long long)r.c.rows_missed, (unsigned long long)r.c.unordered);
    check(s.lock_losses == 0, "no lock lost (%llu)", (unsigned long long)s.lock_losses);
    check(s.held_rows >= 100, "the hold kept rows (%llu)", (unsigned long long)s.held_rows);
    check(s.held_filled == s.held_rows, "every kept row made again (%llu of %llu)", (unsigned long long)s.held_filled, (unsigned long long)s.held_rows);
    check(s.held_px < s.held_rows * (uint64_t)AAF_COLS * 9 / 10, "only the fades' columns made again (%.0f %% of the rows' width)", 100.0 * (double)s.held_px / ((double)s.held_rows * AAF_COLS));
    check(r.c.stale == 0, "no row of the field before in the picture (%llu)", (unsigned long long)r.c.stale);
    check(r.c.rows_missed == 0 && r.c.unordered == 0, "the line call had every row, in order (%llu missed, %llu out of order)", (unsigned long long)r.c.rows_missed, (unsigned long long)r.c.unordered);
    // (the rows made again are the bars: a clean stream's tolerances, but for the hue: the fades move it 2.1 - 2.2
    // degrees, without the fill as with it, 2026-12-15)
    check_bars(&r.c, 0, 1.5, 3.0, 0.04, 0.5);
    end(&r);
}
// The field parity (which field of the frame this is: the callback's parity, and the rows the field's lines go on) from
// the first field the vertical lock places. The camera's first field has the white band, its second none (gen_t.mark).
// Until 2026-12 the first field start read after a lock had no field before it to count from and kept the parity the
// lock began with: right or wrong by chance, and wrong for about 60 ms on most recordings (corrected by the next
// trusted readings) - and after a stream gap the readings then alternated between disagreeing and agreeing a line off,
// the count of disagreeing ones was cleared each time, and the fields stayed swapped (a line of vertical bob) until the
// lock ended: 48 - 55 % of the lines of recordings antA and antsw2. Now the parity of a field start with nothing to
// count from is read from its first line's sync pulse (a line's or an equalising pulse's), and only a reading that
// agrees in parity and place clears the count.
static void case_parity_start(int pal) {
    char name[96]; snprintf(name, sizeof name, "field parity from the first field, %s, a start in either field", pal ? "pal" : "ntsc"); if (!begin(name)) return;
    const double frame = (pal ? 1250 : 1050) * line_len(pal) / 2;
    for (int k = 0; k < 2; k++) {
        run_t r; run_open(&r, pal); r.g.mark = 1; r.g.t0 = k * frame / 2; r.c.pchk = 1;
        const double tl = run_until_locked(&r, 1.0); run_for(&r, 0.3);
        check(tl >= 0 && r.c.p_n >= 12 && r.c.p_bad == 0, "start in the %s field: %llu of %llu fields with the wrong parity (fields: %s)", k ? "second" : "first", (unsigned long long)r.c.p_bad, (unsigned long long)r.c.p_n, r.c.pseq);
        if (k) end(&r); else { aaf_free(r.d); r.d = NULL; }
    }
}
// ... and after a gap in the stream (frames lost: the lock stays, the line count skips) that leaves it in the other
// field: the first field after the gap has it inside; from the next one on the parity is right and stays so.
static void case_parity_gap(int pal) {
    char name[96]; snprintf(name, sizeof name, "field parity after a gap in the stream, %s", pal ? "pal" : "ntsc"); if (!begin(name)) return;
    static const int gaps[2][2] = {{30, 40}, {80, 100}};             // (frames lost: 8 and 11 ms, 22 and 27 ms)
    for (int k = 0; k < 2; k++) {
        run_t r; run_open(&r, pal); r.g.mark = 1; r.c.pchk = 1;
        run_until_locked(&r, 1.0); run_for(&r, 0.3);
        for (int i = 0; i < gaps[pal][k]; i++) frame(&r.g, fbuf[0]);   // (made, never given to the decoder)
        r.c.p_n = r.c.p_bad = 0; r.c.plk = 0; r.c.npseq = 0; run_for(&r, 0.4);
        check(r.c.p_n >= 15 && r.c.p_bad == 0, "%d frames lost: %llu of %llu fields after it with the wrong parity (fields: %s)", gaps[pal][k], (unsigned long long)r.c.p_bad, (unsigned long long)r.c.p_n, r.c.pseq);
        if (k) end(&r); else { aaf_free(r.d); r.d = NULL; }
    }
}
// A weak signal that comes and goes (a quad flying low behind things): the fields keep the camera's pace - none handed
// out later than 1.25 fields after the one before - and none of them is a frozen picture: the rows show the signal as
// it comes (the picture, black and white without a lock, or the snow), never the field before's rows kept. The Fade hold
// as the menu sets it (1 s). The beta8 build handed out fields of up to 82 - 105 ms there (a tester's flight logs,
// 2026-12-14: 2 - 3 a second on the weak signal, the screen repeating the field before 5.6 - 6 times a second), each a
// vertical move that went on with the field in hand instead of ending it, or a young lock's loss that started the
// raster without a lock again at row 0; and after a lock lost it kept the last picture's rows for up to the hold time.
static void case_pace(const char *name, int pal, double cn, double off_s, int nloss, int jam) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.cn_db = cn; aaf_set_fade_hold(r.d, 1000);
    run_until_locked(&r, 1.5); run_for(&r, 0.4);
    r.c.pace = 1; r.c.flast = -1; r.c.fmax = 0; r.c.fmin = 1 << 30; r.c.pf = 0; r.c.hmax = 0; r.c.hsum = 0;
    uint64_t rng = 7 + (uint64_t)pal;
    for (int k = 0; k < nloss; k++) {
        rng = rng * 6364136223846793005ull + 1442695040888963407ull;
        // (gone: the receiver's noise only - a fade, the lock rides it out on the hold - or jammed: noise at the
        // carrier's power, no fade, the lock goes)
        r.g.signal = 0; if (jam) r.g.cn_db = 0;
        run_for(&r, off_s * (0.5 + (double)((rng >> 33) % 1000) / 1000.0));
        r.g.signal = 1; r.g.cn_db = cn; run_for(&r, 0.08 + (double)((rng >> 43) % 1000) / 1000.0 * 0.3);
    }
    aaf_stats_t s; aaf_stats(r.d, &s);
    const double per = (pal ? 0.02 : 1001.0 / 60000.0) / FRAME_S;
    if (verbose) printf("      %llu fields, gaps %d .. %d frames (a field %.1f), lock losses %llu, fields handed out early %llu, rows held from the field before at most %d (%.1f a field)\n",
                        (unsigned long long)r.c.pf, r.c.fmin, r.c.fmax, per, (unsigned long long)s.lock_losses, (unsigned long long)s.early_fields, r.c.hmax, r.c.pf ? (double)r.c.hsum / (double)r.c.pf : 0.0);
    if (jam) check(s.lock_losses >= 2, "the lock was lost and found again (%llu losses)", (unsigned long long)s.lock_losses);
    check(r.c.pf > 0 && r.c.fmax <= (int)ceil(1.25 * per), "no field later than 1.25 fields after the one before: the longest gap %d frames (a field: %.1f, limit %d)", r.c.fmax, per, (int)ceil(1.25 * per));
    check(r.c.fmin >= (int)floor(0.25 * per), "none sooner than a quarter field after the one before: the shortest %d frames", r.c.fmin);
    check(r.c.hmax <= 12, "no field keeps the field before's rows: at most %d rows the same (limit 12; a frozen field: all)", r.c.hmax);
    end(&r);
}
// A signal too weak for its levels to hold from the start (pit mode on the bench: 2 - 7 dB C/N): the lock comes and goes
// without a vertical lock while the raster without one keeps the fields coming, and the vertical lock, when a field start
// is read, takes over the field in hand. Before, the raster started again at row 0 at each such lock's end and the field
// it had been drawing was never handed out; a field start read while it drew went on from there - each a field late
// by up to a field (the bench's pit-mode recording same_a: 14 % of its fields late, up to 48 ms).
static void case_pace_start(const char *name, int pal, double cn) {
    run_t r; if (!begin(name)) return;
    run_open(&r, pal); r.g.cn_db = cn; aaf_set_fade_hold(r.d, 1000);
    r.g.signal = 0; run_for(&r, 0.1);
    r.c.pace = 1; r.c.flast = -1; r.c.fmax = 0; r.c.fmin = 1 << 30; r.c.pf = 0; r.c.hmax = 0; r.c.hsum = 0;
    // (the picture comes, goes and comes back at another phase of the raster - a transmitter switched on, a channel
    // come back to: the raster without a lock is at no particular place of the camera's field)
    const double frame = (pal ? 1250 : 1050) * line_len(pal) / 2;
    for (int k = 0; k < 6; k++) { r.g.signal = 0; run_for(&r, 0.13); r.g.t0 += frame * (0.13 + 0.29 * k); r.g.signal = 1; run_for(&r, 0.25); }
    aaf_stats_t s; aaf_stats(r.d, &s);
    const double per = (pal ? 0.02 : 1001.0 / 60000.0) / FRAME_S;
    if (verbose) printf("      %llu fields, gaps %d .. %d frames (a field %.1f), lock losses %llu, fields handed out early %llu, rows held from the field before at most %d (%.1f a field), locked %d vlock %d\n",
                        (unsigned long long)r.c.pf, r.c.fmin, r.c.fmax, per, (unsigned long long)s.lock_losses, (unsigned long long)s.early_fields, r.c.hmax, r.c.pf ? (double)r.c.hsum / (double)r.c.pf : 0.0, s.locked, s.vlock);
    check(r.c.pf > 0 && r.c.fmax <= (int)ceil(1.25 * per), "no field later than 1.25 fields after the one before: the longest gap %d frames (a field: %.1f, limit %d)", r.c.fmax, per, (int)ceil(1.25 * per));
    end(&r);
}
// A long fade inside a lock (20 lines and more of nothing, the carrier at its noise for 1.3 ms - a null as a quad turns):
// the hold makes a run of up to 12 rows again from the rows around it; a longer one shows its lines as received (the
// fade's noise), not the field before's rows - an old band of picture, kept for as long as the fade lasts.
static void case_longfade(void) {
    run_t r; if (!begin("fade hold: long fades show the signal, not the field before")) return;
    run_open(&r, 0);
    aaf_set_fade_hold(r.d, 1000); r.c.paint = 1; r.c.prow = -1;
    run_until_locked(&r, 1.5); run_for(&r, 0.3); cap_reset(&r.c);
    uint64_t rng = 5; int gap = 9;
    for (int i = 0; i < (int)(0.5 / FRAME_S); i++) {
        uint8_t *b = fbuf[r.nf++ & 1]; frame(&r.g, b);
        if (--gap <= 0) {                       // (four frames in a row: 1.1 ms, about 17 lines)
            uint8_t *q = b + 78;
            for (int k = 0; k < 2 * UR; k++) { q[2 * k] = (uint8_t)(int8_t)(r.g.dc[0][0] + (int)((k * 7) % 3) - 1); q[2 * k + 1] = (uint8_t)(int8_t)(r.g.dc[0][1] + (int)((k * 5) % 3) - 1); }
            if (gap <= -3) { rng = rng * 6364136223846793005ull + 1442695040888963407ull; gap = 14 + (int)((rng >> 50) % 9); }
        }
        const uint64_t m64 = aaf_mc64(r.d, r.g.end_mc); r.c.fend = m64 ? (double)m64 : 0;
        if (aaf_frame(r.d, b, FLEN)) { printf("    frame refused\n"); fails++; break; }
    }
    aaf_stats_t s; aaf_stats(r.d, &s);
    if (verbose) printf("      rows in a fade %llu, made again %llu, shown as received %llu; stale rows %llu in %llu fields\n", (unsigned long long)s.held_rows, (unsigned long long)s.held_filled, (unsigned long long)s.held_live, (unsigned long long)r.c.stale, (unsigned long long)r.c.stale_fields);
    check(s.lock_losses == 0, "no lock lost (%llu)", (unsigned long long)s.lock_losses);
    check(s.held_live >= 100, "runs too long to make again: shown as received (%llu rows)", (unsigned long long)s.held_live);
    check(r.c.stale == 0, "no row of the field before in the picture (%llu)", (unsigned long long)r.c.stale);
    end(&r);
}

// the same with noise, pal: mode 59's figures for the pair stream's sound cases to stand against
static void case_sound_cn(int khz, double cn, double snr_min) {
    run_t r; char name[80]; snprintf(name, sizeof name, "sound subcarrier %.1f MHz, pal, C/N %.0f", khz / 1000.0, cn); if (!begin(name)) return;
    run_open(&r, 1); r.g.cn_db = cn; r.g.sound_khz = khz; r.g.sound_dev = 25e3; r.g.sound_hz = 1000; r.g.sound_mhz = 0.4;
    r.c.au = calloc(AU_MAX, sizeof *r.c.au); r.c.au_first = -1; r.c.au_last = -1;
    run_until_locked(&r, 1.5); run_for(&r, 0.25);
    aaf_set_audio(r.d, khz, on_audio, &r.c); cap_reset(&r.c); run_for(&r, 0.35);
    int n, empty; double dev, mean, snr;
    const int ok = sound_measure(&r.c, &n, &empty, &dev, &mean, &snr);
    if (check(ok, "sound blocks: %d in 0.3 s", n)) check(snr > snr_min, "tone to the rest below 15 kHz: %.1f dB (limit %.0f), deviation %.1f kHz, %.1f kHz off", snr, snr_min, dev / 1e3, mean / 1e3);
    free(r.c.au); r.c.au = NULL;
    end(&r);
}

// ---- the pair stream's cases -----------------------------------------------------------------------------------
// The same stream decoded twice: combined (the default) and by a second decoder taking one chain alone (cmp 1: A,
// 2: B) or the better chain per block (3: selection). The combined picture must keep the bars' colour, lock and hand
// its rows out as soon as the mode 59 cases ask, and its white bar's noise must be gain_min dB under the other's.
typedef struct {
    const char *name; int pal, G; double cnA, cnB; int fade; double v, K; double eA_us, eA_db, eB_us, eB_db, e_hz; int lagB, cmp;
    double tol_y, tol_hue, tol_sat, gain_min, lock_ms; int expect_fb; double p_change; int nostamp; int alt;
    double p_m1, p_slip; int tau2; double p_tau2; int jit;   // (alt 2: B a pair later in this share of units; slips a pair; B's other place; jittered stamps)
    int kind_every;                                         // (one unit of kind 1 in this many)
    int stamps; double p_stamp_bad;                         // (the end stamps on; wrong in this share of the units)
    double m59_s;                                           // (mode 59 frames this long first, as the engine starts)
    double fresh_gap_s;                                     // (0.1 s of the stream, then asked for anew (a retune) and on after this long)
    int snd_khz; double snd_min;                            // (a sound subcarrier (kHz) with a 1 kHz tone, sound on in both decoders; the combined's SNR at least)
} pcase_t;
// (the default rate word's cases, pairs_all's second table: the units' gap, cycles - the box's 4492, 2026-12-16; the other
// tables' 1030 .. 1240 - and kind units with B's place drawn as the others')
typedef struct { pcase_t c; int gap, kind_m, split, iq, bd, lp; double tip_min; int pol, pipe; double hdr; int tail, gov; } dcase_t;   // (gov: aaf_pair_cheap on - every two-antenna unit the cost governor's way, one chain)   // (tail: gen_t's, cycles)   // (hdr: split units' header wait too long this often)   // (pipe: aaf_set_pair_pipeline - 1 its two stages in turn against the other decoder serially, 2 its second thread against the other in turn with the thread's lag: the same fields)   // (bd: B's path's delay, thousandths of a native sample, aaf_set_pair_bdelay on; lp: aaf_set_pair_lowpass on; tip_min: the sync tip's video SNR, dB, at least)
static int pc_gap, pc_kind_m, pc_split, pc_iq, pc_bd, pc_lp, pc_pol, pc_pipe, pc_tail, pc_gov; static double pc_tip, pc_hdr;   // (pc_pol: the radio's policy auto, dB; one unit late)
static cap_t c2;
static void on_field2(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) { on_field(user, luma, chroma, lines, pal, line_us, parity, no); }
static void prun_for(run_t *r, aaf_t *d2, double seconds) {
    const int ap = r->g.alt >= 2;
    const int n = (int)(seconds / (ap ? (r->g.NP * r->g.G + 0.5 * (r->g.gap_lo + r->g.gap_hi)) / 400e6 : 2.0 * r->g.NP * r->g.G / 400e6));
    for (int i = 0; i < n; i++) {
        uint8_t *b = fbuf[r->nf++ & 1]; size_t L;
        if (ap) { frame_aap1(&r->g, b); L = ALEN(r->g.NP); } else { frame_pairs(&r->g, b); L = PLEN(r->g.NP); }
        const uint64_t m64 = aaf_mc64(r->d, r->g.end_mc); r->c.fend = m64 ? (double)m64 : 0;
        if (aaf_frame(r->d, b, L) || (d2 && aaf_frame(d2, b, L))) { printf("    frame refused\n"); fails++; return; }
    }
    if (pc_pipe) { aaf_pipe_sync(r->d); if (d2) aaf_pipe_sync(d2); }   // (the second stage's fields all in before they are counted; both decoders alike)
    r->t += seconds;
}
static double prun_until_locked(run_t *r, aaf_t *d2, double max) {
    for (double t = 0; t < max; t += 0.002) { aaf_stats_t s; aaf_stats(r->d, &s); if (s.locked && s.vlock) return t; prun_for(r, d2, 0.002); }
    return -1;
}
static void case_pairs(const pcase_t *k) {
    run_t r; if (!begin(k->name)) return;
    run_open(&r, k->pal);
    if (k->m59_s > 0) { run_for(&r, k->m59_s); r.g.tcyc = 1200000000; }   // (and the radio's cycle count 3 s on, as after a boot)
    r.g.pairs = 1; r.g.G = k->G; r.g.NP = k->alt >= 2 ? 2016 : 1008;
    r.g.tau = k->tau2 ? k->G - k->tau2 : k->G / 2;   // (stock: 28 or 24)
    r.g.tau2 = k->tau2; r.g.p_tau2 = k->p_tau2; r.g.p_m1 = k->p_m1; r.g.p_slip = k->p_slip; r.g.stamp_jit = k->jit; r.g.gap_lo = 1030; r.g.gap_hi = 1240; r.g.phi = 37; r.g.agc = 60; r.g.cn2[0] = k->cnA; r.g.cn2[1] = k->cnB;
    r.g.fade = k->fade; r.g.v_ms = k->v; r.g.K = k->K; r.g.e_us[0] = k->eA_us; r.g.e_db[0] = k->eA_db; r.g.e_us[1] = k->eB_us; r.g.e_db[1] = k->eB_db; r.g.e_hz[0] = k->e_hz; r.g.e_hz[1] = -0.7 * k->e_hz;
    r.g.kind_every = k->kind_every; r.g.end_stamps = k->stamps; r.g.p_stamp_bad = k->p_stamp_bad; r.g.kind_m = pc_kind_m; r.g.split = pc_split; r.g.iqimb = pc_iq & 1; r.g.bdk = pc_bd / 1000.0; r.g.pol_db = pc_pol < 0 ? 1 : pc_pol; r.g.pol_sel = pc_pol < 0; r.g.pol_lat = 1; r.g.p_hdr = pc_hdr; r.g.tail = pc_tail;
    if (pc_gap) r.g.gap_lo = r.g.gap_hi = pc_gap;
    if (k->snd_khz) { r.g.sound_khz = k->snd_khz; r.g.sound_dev = 25e3; r.g.sound_hz = 1000; r.g.sound_mhz = 0.4; }   // (as the mode 59 sound cases)
    if (getenv("AAF_TEST_GAP")) r.g.gap_lo = r.g.gap_hi = atoi(getenv("AAF_TEST_GAP"));   // (DEBUG)
    r.g.lagB = k->lagB; r.g.p_change = k->p_change; r.g.nostamp_every = k->nostamp; r.g.alt = k->alt; r.g.lock = k->alt == 3;
    memset(&c2, 0, sizeof c2); c2.last_parity = -1;
    aaf_t *d2 = aaf_new(on_field2, &c2); c2.d = d2;
    aaf_set_weak(r.d, 0); aaf_set_weak(d2, 0);
    if (pc_bd) { aaf_set_pair_bdelay(r.d, 1); aaf_set_pair_bdelay(d2, 1); }   // (B's delay measured and taken off)
    if (pc_lp) { aaf_set_pair_lowpass(r.d, 1); aaf_set_pair_lowpass(d2, 1); }   // (the native samples' lowpass)
    if (pc_iq & 2) { aaf_set_pair_iqbal(r.d, 1); aaf_set_pair_iqbal(d2, 1); }
    if (pc_gov && aaf_pair_cheap) { aaf_pair_cheap(r.d, 1); if (pc_pipe) aaf_pair_cheap(d2, 1); }   // (every two-antenna unit as one chain: the governor's cheap way; the pipeline's cases: the other decoder too - the split checked)
    if (pc_pipe == 1) aaf_set_pair_pipeline(r.d, -2);            // (the two stages in turn: the other decoder serially)
    if (pc_pipe == 2) { aaf_set_pair_pipeline(r.d, -1); aaf_set_pair_pipeline(d2, -3); }
    if (pc_pipe == 3) { aaf_set_pair_mid(r.d, -2); aaf_set_pair_pipeline(r.d, -2); }   // (three stages in turn: the other decoder serially)
    if (pc_pipe == 4) { aaf_set_pair_mid(r.d, -1); aaf_set_pair_pipeline(r.d, -1); aaf_set_pair_mid(d2, -3); aaf_set_pair_pipeline(d2, -3); }   // (three threads; the other in turn with their lags)   // (a second thread; the other in turn with its lag)   // (the pair stream's I / Q balance on)                  // (the combining's gain alone: no weak-signal row filters, which one decoder would switch on and the other not)
    { const aaf_picture_t pp = {0, -1, A.bri, A.con, A.sat, A.hue, 100, 1, 100, 0, 0, 0}; aaf_set_picture(d2, &pp); aaf_set_ref(d2, use_ref); aaf_set_fusion(d2, k->cmp); }
    if (k->m59_s > 0) prun_for(&r, d2, 0.002);                  // (mode 59's lock let go at the first pair frame: the lock's time from there)
    if (k->fresh_gap_s > 0) {                                    // (as aa_fast with a frame marked fresh: the stream asked for anew, the radio's count gone on meanwhile)
        prun_for(&r, d2, 0.1); aaf_restart_soft(r.d); aaf_restart_soft(d2); r.g.tcyc += (int64_t)(k->fresh_gap_s * 400e6);
        aaf_stats_t sb; aaf_stats(r.d, &sb);
        aaf_stages(r.d, 1); prun_for(&r, d2, 0.002);             // (the decoder's own time: the stage timer's sum)
        double su[AAF_STAGES]; uint64_t sf; aaf_stage_get(r.d, su, &sf); double ms = 0; for (int i = 0; i < AAF_STAGES; i++) ms += su[i] * 1e-3;
        aaf_stages(r.d, 0);
        if (verbose) { printf("      stages (us):"); for (int i = 0; i < AAF_STAGES; i++) if (su[i] >= 50) printf(" %d:%.0f", i, su[i]); printf("\n"); }
        aaf_stats_t s0; aaf_stats(r.d, &s0);
        check(s0.pf_slot_skip == 0 && s0.pf_nslots - sb.pf_nslots < 40000, "the first 2 ms of the stream after it: %llu slots (limit 40000: 14.9 a us), %llu slot boundaries before a unit's first sample (limit 0), %.1f ms to decode", (unsigned long long)(s0.pf_nslots - sb.pf_nslots), (unsigned long long)s0.pf_slot_skip, ms);
        check(s0.pf_wbins - sb.pf_wbins <= 4 * (s0.pf_wunits - sb.pf_wunits), "weight tables made a few bins a unit: %llu bins in %llu units (limit 4 a unit; ~20 us each on the A55)", (unsigned long long)(s0.pf_wbins - sb.pf_wbins), (unsigned long long)(s0.pf_wunits - sb.pf_wunits));
    }
    const double tl = prun_until_locked(&r, d2, 1.0);
    check(tl >= 0 && tl * 1e3 <= k->lock_ms, "line and vertical lock %.0f ms after the stream's start (limit %.0f)", tl * 1e3, k->lock_ms);
    prun_for(&r, d2, 0.3);
    if (k->snd_khz) {                                            // (the sound on in both from here: 0.4 s of blocks)
        r.c.au = calloc(AU_MAX, sizeof *r.c.au); r.c.au_first = r.c.au_last = -1; c2.au = calloc(AU_MAX, sizeof *c2.au); c2.au_first = c2.au_last = -1;
        aaf_set_audio(r.d, k->snd_khz, on_audio, &r.c); aaf_set_audio(d2, k->snd_khz, on_audio, &c2);
    }
    cap_reset(&r.c); cap_reset(&c2); prun_for(&r, d2, 0.4);
    aaf_stats_t s, s2; aaf_stats(r.d, &s); aaf_stats(d2, &s2);
    static const char *const gn[4] = {"simultaneous", "alternating at the read rate", "alternating on 22.4 MS/s", "alternating, 20.0 MS/s locked"};
    check(s.pf_on && s.pf_g == k->G && s.pf_alt == k->alt && s.pf_units > 1000, "pair frames decoded: G %d, %s, %llu units", s.pf_g, gn[s.pf_alt & 3], (unsigned long long)s.pf_units);
    // (tol_sat 1 and more: the stock bus's 7.7 M pairs/s, where the simulation has the colour lost and the decoder's steps
    // of 3 native samples a window of 7.5 MHz for a band of 6.6: only that it decodes and finds the lock is asked)
    const int bw = k->tol_sat >= 1.0;
    if (!bw) check(s.locked && s.vlock && s.lock_losses <= (k->m59_s > 0 || k->fresh_gap_s > 0), "the lock holds (lost %llu times%s)", (unsigned long long)s.lock_losses, k->m59_s > 0 ? "; once is mode 59's at the switch" : k->fresh_gap_s > 0 ? "; once may be the restart's" : "");
    else if (verbose) printf("      lock %d / %d, lost %llu times\n", s.locked, s.vlock, (unsigned long long)s.lock_losses);
    if (!bw) check(r.c.lines_min >= (k->pal ? 312 : 262) && r.c.lines_max <= (k->pal ? 313 : 263) && r.c.parity_ok, "fields of %d and %d lines, in turn", r.c.lines_min, r.c.lines_max);
    if (!bw) check_bars(&r.c, k->pal, k->tol_y, k->tol_hue, k->tol_sat, 1.0);
    if (pc_pipe == 2) {                                         // (the rows' times from another thread: the frame's end there unsure; the stage's own figures)
        if (verbose) printf("      the pipeline: %llu units, the second stage %.1f us a unit, enqueued to done %.1f us (largest %.1f), waits %llu\n", (unsigned long long)s.pf_pipe_units, s.pf_pipe_back_us, s.pf_pipe_lat_us, s.pf_pipe_lat_max_us, (unsigned long long)s.pf_pipe_waits);
        check(s.pf_pipe_units > 1000 && r.c.sum == c2.sum, "a second thread: the same fields as its two stages in turn (%08x, %08x), %llu units through it", r.c.sum, c2.sum, (unsigned long long)s.pf_pipe_units);
    } else if (pc_pipe == 1) check(s.pf_pipe_units > 1000 && r.c.sum == c2.sum, "the two stages in turn: the same fields as serially (%08x, %08x), %llu units through the second", r.c.sum, c2.sum, (unsigned long long)s.pf_pipe_units);
    else if (pc_pipe == 3) check(s.pf_mid_units > 1000 && s.pf_pipe_units > 1000 && r.c.sum == c2.sum, "the three stages in turn: the same fields as serially (%08x, %08x), %llu units through the middle", r.c.sum, c2.sum, (unsigned long long)s.pf_mid_units);
    else if (pc_pipe == 4) {
        if (verbose) printf("      the pipeline: %llu units, the middle stage's waits %llu, the second's %llu\n", (unsigned long long)s.pf_mid_units, (unsigned long long)s.pf_mid_waits, (unsigned long long)s.pf_pipe_waits);
        check(s.pf_mid_units > 1000 && r.c.sum == c2.sum, "three threads: the same fields as the three stages in turn (%08x, %08x), %llu units through the middle", r.c.sum, c2.sum, (unsigned long long)s.pf_mid_units);
    }
    if (pc_pipe != 2 && pc_pipe != 4 && check(r.c.nlag > 1000, "rows were handed out one by one (%d)", r.c.nlag)) {
        qsort(r.c.lag, (size_t)r.c.nlag, sizeof(double), cmpd);
        const double med = r.c.lag[r.c.nlag / 2] * 1e6, mx = r.c.lag[r.c.nlag - 1] * 1e6;
        check(med <= 330 && mx <= 480, "a row comes out %.0f us after its line's end on air (median; longest %.0f; limits 330, 480, as mode 59)", med, mx);
    }
    const double n1 = white_noise(&r.c, k->pal), n2 = white_noise(&c2, k->pal), gain = n1 > 0 && n2 > 0 ? 20 * log10(n2 / n1) : -99;
    static const char *const cn[4] = {"combined", "chain A alone", "chain B alone", "the better chain per block"};
    if (!bw) check(gain >= k->gain_min, "the white bar's noise %.2f levels combined, %.2f with %s: %+.1f dB (limit %+.1f)", n1, n2, cn[k->cmp], gain, k->gain_min);
    if (!bw && !k->alt) check(k->expect_fb ? s.pf_fallbacks > 0 && s.pf_fallback : s.pf_fallbacks == 0, "pairs %ssimultaneous: |rho| %.2f, at +-1 pair %.2f (evidence %+.3f), C/N A %.1f B %.1f dB, %s (fallbacks %llu)", k->expect_fb ? "not " : "", s.pf_rho, s.pf_rho_lag, s.pf_lag_ev, s.pf_snr_a, s.pf_snr_b, s.pf_fallback ? "one chain" : "combined", (unsigned long long)s.pf_fallbacks);
    if (verbose && s.pf_beat_units) printf("      the sync tip's noise: video SNR %.1f dB combined, %.1f the other decoder\n", s.snr_db, s2.snr_db);
    if (pc_pol && verbose) printf("      policy auto: kind units %llu of %llu\n", (unsigned long long)s.pf_kind_units, (unsigned long long)s.pf_units);
    if (pc_tip > 0) check(s.snr_db >= pc_tip, "the sync tip's video SNR %.1f dB (limit %.1f; the other decoder %.1f)", s.snr_db, pc_tip, s2.snr_db);
    // (B's delay: within 0.05 of what was made - it settles where the sync tip is best, which on these bars is -0.234
    // for -0.2 made)
    if (pc_bd) check(fabs(s.pf_bdel - pc_bd / 1000.0) <= 0.05, "B's delay measured %+.3f native samples (made %+.3f, limit 0.05)", s.pf_bdel, pc_bd / 1000.0);
    if (verbose && s.pf_beat_units) printf("      the default rate: %llu units, %llu blocks off their grid, %llu units placed again, stamp error %d bins; %llu in two parts, %llu of them by the steady shift\n", (unsigned long long)s.pf_beat_units, (unsigned long long)s.pf_beat_flagged, (unsigned long long)s.pf_beat_refits, s.pf_beat_dl, (unsigned long long)s.pf_beat_split, (unsigned long long)s.pf_beat_alias);
    // (the stream's reads all on the grid: a unit placed again is the detector's mistake - noise, fades, an echo - or,
    // with the stamps 8 cycles off and more, the unit's fit a native sample off; limits 5 and 15 %)
    if (k->alt == 2 && k->G == 40 && pc_gap) { const unsigned long long lim = s.pf_beat_units * (k->jit ? 15 : 8) / 100;
        check(s.pf_beat_units > 1000 && s.pf_beat_refits <= lim, "the default rate's grid: %llu units, %llu of them placed again block by block (limit %llu), the grid's phase moved %llu times by a bin", (unsigned long long)s.pf_beat_units, (unsigned long long)s.pf_beat_refits, lim, (unsigned long long)s.pf_beat_phase); }
    if (verbose && s.pf_nsteps) printf("      steps %llu (NEON %.1f %%, unwrapped by NEON %.1f %%), slots %llu (NEON %.1f %%)\n", (unsigned long long)s.pf_nsteps, 100.0 * s.pf_vsteps / s.pf_nsteps, 100.0 * s.pf_vunwrap / s.pf_nsteps, (unsigned long long)s.pf_nslots, s.pf_nslots ? 100.0 * s.pf_vslots / s.pf_nslots : 0.0);
    if (k->snd_khz) {
        static const char *const cs[4] = {"combined", "chain A alone", "chain B alone", "the better chain per block"};
        int n, e1 = 0, e2 = 0; double dv1 = 0, mn1 = 0, q1 = -99, dv2 = 0, mn2 = 0, q2 = -99;
        const int ok1 = sound_measure(&r.c, &n, &e1, &dv1, &mn1, &q1), ok2 = sound_measure(&c2, &n, &e2, &dv2, &mn2, &q2);
        if (check(ok1 && ok2, "sound blocks from both decoders (%d)", n)) {
            check(e1 == 0 && (k->fade || (fabs(dv1 - 25e3) < 2500 && fabs(mn1) < 3000)), "the tone%s: deviation %.1f kHz (made: 25.0), the subcarrier %.1f kHz off, %d blocks missing", k->fade ? " (fading: only that no block is missing)" : "", dv1 / 1e3, mn1 / 1e3, e1);
            check(q1 >= k->snd_min, "sound %.1f MHz, tone to the rest below 15 kHz: %.1f dB combined, %.1f dB with %s (%+.1f; limit %.0f dB)", k->snd_khz / 1000.0, q1, q2, cs[k->cmp], q1 - q2, k->snd_min);
        }
        for (int64_t b = 0; b <= r.c.au_last - r.c.au_first && b < AU_MAX; b++) r.c.sum = (r.c.sum ^ (uint32_t)(r.c.au[b][0] * 31 + r.c.au[b][1])) * 16777619u;   // (the sound in the checksum: NEON = the reference)
        free(r.c.au); r.c.au = NULL; free(c2.au); c2.au = NULL;
    }
    if (pc_gov) check(s.pf_gov_units > 0 && (double)s.pf_gov_units + s.pf_drop_share * (double)s.pf_units >= 0.9 * (double)s.pf_units && (use_ref || (s.pf_vsteps * 10 >= s.pf_nsteps * 9 && s.pf_vunwrap * 10 >= s.pf_nsteps * 9)), "one chain throughout: %llu of %llu units by the governor, the rest the decoder's own choice (%.0f %% of the blocks; limit 90 %% together), steps by NEON %.1f %%, turns %.1f %% (limits 90 %% with the NEON kernels: 250 / 375-bin steps on them)", (unsigned long long)s.pf_gov_units, (unsigned long long)s.pf_units, 100 * s.pf_drop_share, s.pf_nsteps ? 100.0 * s.pf_vsteps / s.pf_nsteps : 0, s.pf_nsteps ? 100.0 * s.pf_vunwrap / s.pf_nsteps : 0);
    if (k->kind_every == 1 && k->cnA < 12) check(s.pf_beat_kweak * 10 >= s.pf_beat_units * 9, "kind units under 12 dB: the off-grid check left out in %llu of %llu units (limit 90 %%)", (unsigned long long)s.pf_beat_kweak, (unsigned long long)s.pf_beat_units);
    if (k->m59_s > 0) check(s.pf_slot_skip == 0 && s.restarts >= 1, "the slots counted afresh with the pair stream: %llu slot boundaries before a unit's first sample (limit 0), %llu restarts", (unsigned long long)s.pf_slot_skip, (unsigned long long)s.restarts);
    if (k->stamps) {                                            // (B's place from the stamps where they are right; the test's checks find wrong ones)
        check(s.pf_stamp_units > 0, "the end stamps read: B's place from them in %.1f %% of units, where the place test was undecided", 100.0 * s.pf_stamp_units / s.pf_units);
    }
    if (verbose && k->alt >= 2) printf("      B's place: %llu changes (now %d pairs on), slips found %llu, gaps filled %llu, unit restarts %llu\n", (unsigned long long)s.pf_am_changes, s.pf_am, (unsigned long long)s.pf_slips, (unsigned long long)s.pf_fills, (unsigned long long)s.pf_gaps);
    if (!bw && k->alt) check(k->expect_fb ? s.pf_fallbacks > 0 && s.pf_fallback : s.pf_fallbacks == 0, "B %sone native sample after A: midpoint evidence %+.3f, B turned %.0f deg onto A, C/N A %.1f B %.1f dB, %s (fallbacks %llu; blocks with one chain left out %.0f %%)", k->expect_fb ? "not " : "", s.pf_lag_ev, s.pf_psi, s.pf_snr_a, s.pf_snr_b, s.pf_fallback ? "one chain" : "both", (unsigned long long)s.pf_fallbacks, 100 * s.pf_drop_share);
    if (verbose) printf("      A's share of the weights %.2f, grid phase %d bins (made: %d; %llu searches), C/N read %.1f dB (other decoder %.1f), dots %llu of %llu (other %llu of %llu), lock losses of the other %llu\n",
                        s.pf_wa, s.pf_phi, r.g.phi, (unsigned long long)s.pf_acq, s.cn_db, s2.cn_db, (unsigned long long)r.c.dots, (unsigned long long)r.c.dot_px, (unsigned long long)c2.dots, (unsigned long long)c2.dot_px, (unsigned long long)s2.lock_losses);
    if (verbose) {
        const barm_t m2 = bars_measure(&c2); double eh = 0, es = 0;
        for (int i = 1; i < 7; i++) { if (fabs(m2.hue[i]) > eh) eh = fabs(m2.hue[i]); if (fabs(m2.sat[i] - 1) > es) es = fabs(m2.sat[i] - 1); }
        printf("      the other decoder's bars: %s, worst hue %.1f deg, saturation %.1f %%\n", m2.ok ? "found" : "not found", eh, 100 * es);
    }
    r.c.sum = (r.c.sum ^ c2.sum) * 16777619u;
    aaf_free(d2);
    end(&r);
}
// The pair stream on a weak signal with one antenna far under the other (live pit mode, 2026-12-17: A about 0 - 2 dB,
// B 6 - 8 dB). The weak chain's clicks put a few of the lines' sync edges far off; the weak loop counts an edge at most
// its edges' 70 % quantile off, at least 1 slot (aaf_set_pair_edges). Against the same decoder without the limit, on
// the white bar's left edge: groups of 16 rows about their field's mean (rms, pixels) and the fields' mean (sd, pixels).
// (This generator's noise does not give the bench's few far-off edges - at A 2, B 8 dB here its edges are all far
// off and the limit sits at their quantile: 0.365 against 0.368 px, fields 0.141 against 0.134 - so the cases only
// hold that the limit costs nothing where it does not help: A 6, B 12 dB 0.066 against 0.069 px, fields 0.038 against
// 0.040; both at 8 dB 0.118 against 0.132, fields 0.098 against 0.098. The bench recordings show the gain: set A's
// wobble 0.43 - 0.52 px -> 0.33 - 0.39, explore/fuseweak.)
static void case_pair_edges(const char *name, double cnA, double cnB, double jit_max, double wob_max) {
    run_t r; if (!begin(name)) return;
    run_open(&r, 0);
    r.g.pairs = 1; r.g.G = 40; r.g.NP = 2016; r.g.tau = 20; r.g.gap_lo = r.g.gap_hi = 4492; r.g.phi = 37; r.g.agc = 60; r.g.cn2[0] = cnA; r.g.cn2[1] = cnB; r.g.alt = 2; r.g.p_m1 = 0.5;
    memset(&c2, 0, sizeof c2); c2.last_parity = -1;
    aaf_t *d2 = aaf_new(on_field2, &c2); c2.d = d2;
    aaf_set_weak(r.d, 0); aaf_set_weak(d2, 0);
    { const aaf_picture_t pp = {0, -1, A.bri, A.con, A.sat, A.hue, 100, 1, 100, 0, 0, 0}; aaf_set_picture(d2, &pp); aaf_set_ref(d2, use_ref); }
    aaf_set_pair_edges(d2, 0);
    pc_pipe = 0; const double tl = prun_until_locked(&r, d2, 1.0);
    check(tl >= 0 && tl <= 0.3, "line and vertical lock %.0f ms after the stream's start (limit 300)", tl * 1e3);
    prun_for(&r, d2, 0.3); cap_reset(&r.c); cap_reset(&c2); prun_for(&r, d2, 2.0);
    aaf_stats_t s; aaf_stats(r.d, &s);
    check(s.locked && s.vlock && s.lock_losses == 0, "the lock holds (lost %llu times)", (unsigned long long)s.lock_losses);
    if (check(r.c.eg_nf > 50 && c2.eg_nf > 50, "the bar's edge found in %ld and %ld fields", r.c.eg_nf, c2.eg_nf)) {
        const double j1 = sqrt(r.c.eg_r2 / r.c.eg_n), j2 = sqrt(c2.eg_r2 / c2.eg_n), f1 = r.c.eg_f / r.c.eg_nf, f2 = c2.eg_f / c2.eg_nf;
        const double w1 = sqrt(fmax(r.c.eg_f2 / r.c.eg_nf - f1 * f1, 0)), w2 = sqrt(fmax(c2.eg_f2 / c2.eg_nf - f2 * f2, 0));
        check(j1 <= jit_max * j2, "the rows (groups of 16) about their field's place: %.3f px rms, %.3f without the edge limit (limit x %.2f)", j1, j2, jit_max);
        check(w1 <= wob_max * w2, "the fields' place: %.3f px sd, %.3f without the edge limit (limit x %.2f)", w1, w2, wob_max);
    }
    r.c.sum = (r.c.sum ^ c2.sum) * 16777619u;
    aaf_free(d2);
    end(&r);
}
// The pair stream's level check and watch (aaf.c tk_eval, tw_watch; explore/fuserel): the start-up fault's states
// forced once into a running lock (AAF_TWFAULT; kind 1: the windows at their floor and the levels 1.9 MHz down - the
// picture's sync tips wrap at the windows' top and no line agrees with the levels; kind 2: the lock moved onto the back
// porch, its levels there). The decoder finds the picture's levels again within half a second; the same decoder with
// both off (AAF_PFTOP=0, AAF_PFTWR=0) is watched alongside and reported (verbose), not held to anything.
static void case_pair_levels(const char *name, int kind, double cnA, double cnB) {
    run_t r; if (!begin(name)) return;
    char kv[8]; snprintf(kv, sizeof kv, "%d", kind);
    setenv("AAF_TWFAULT", "1.0", 1); setenv("AAF_TWFAULTK", kv, 1);
    run_open(&r, 0);
    setenv("AAF_PFTOP", "0", 1); setenv("AAF_PFTWR", "0", 1);
    memset(&c2, 0, sizeof c2); c2.last_parity = -1;
    aaf_t *d2 = aaf_new(on_field2, &c2); c2.d = d2;
    unsetenv("AAF_TWFAULT"); unsetenv("AAF_TWFAULTK"); unsetenv("AAF_PFTOP"); unsetenv("AAF_PFTWR");
    r.g.pairs = 1; r.g.G = 40; r.g.NP = 2016; r.g.tau = 20; r.g.gap_lo = r.g.gap_hi = 4492; r.g.phi = 37; r.g.agc = 60; r.g.cn2[0] = cnA; r.g.cn2[1] = cnB; r.g.alt = 2; r.g.p_m1 = 0.5;
    { const aaf_picture_t pp = {0, -1, A.bri, A.con, A.sat, A.hue, 100, 1, 100, 0, 0, 0}; aaf_set_picture(d2, &pp); aaf_set_ref(d2, use_ref); }
    pc_pipe = 0; const double tl = prun_until_locked(&r, d2, 1.0);
    check(tl >= 0 && tl <= 0.3, "line and vertical lock %.0f ms after the stream's start (limit 300)", tl * 1e3);
    prun_for(&r, d2, 0.75 - r.t);
    aaf_stats_t s, s2; aaf_stats(r.d, &s); const double S0 = s.sync_mhz, g0 = s.sync_mhz - s.blank_mhz;
    check(s.locked && s.vlock && g0 > 1.2, "before: locked, sync %.2f MHz, depth %.2f", S0, g0);
    double back = -1, worst = 0, tf = -1;                        // (the fault comes at the 4458th frame, ~0.95 s)
    for (double t = 0; t < 1.75; t += 0.005) {
        prun_for(&r, d2, 0.005); aaf_stats(r.d, &s);
        const double e = fabs(s.sync_mhz - S0);
        if (e > worst) worst = e;
        if (tf < 0 && e > 0.5) tf = r.t;
        if (back < 0 && tf >= 0 && s.locked && e < 0.3 && fabs(s.sync_mhz - s.blank_mhz - g0) < 0.3) back = r.t - tf;
    }
    aaf_stats(r.d, &s); aaf_stats(d2, &s2);
    check(worst > 0.5, "the fault took: the sync read up to %.2f MHz off", worst);
    check(back >= 0 && back <= 0.5, "the levels found again %.0f ms after the fault (limit 500)", back * 1e3);
    check(s.locked && fabs(s.sync_mhz - S0) < 0.3, "at the end: sync %+.2f MHz (before %+.2f), %s; windows put back %llu, by the check %llu, its looks off the top %llu",
          s.sync_mhz, S0, s.locked ? "locked" : "not locked", (unsigned long long)s.pf_tw_rec, (unsigned long long)s.pf_tw_top, (unsigned long long)s.pf_tc_wrong);
    if (verbose) printf("      without the check and the watch: sync %+.2f MHz, depth %.2f, %s, lock losses %llu\n", s2.sync_mhz, s2.sync_mhz - s2.blank_mhz, s2.locked ? "locked" : "not locked", (unsigned long long)s2.lock_losses);
    r.c.sum = (r.c.sum ^ c2.sum) * 16777619u;
    aaf_free(d2);
    end(&r);
}
static void pairs_all(void) {
    //                name                                                   pal G   C/N A  B   fade v   K  echo A      echo B       Hz  lagB cmp  luma hue  sat   gain  lock fb  stretch nostamp
    static const pcase_t P[] = {
        // the target (bench 2026-12-15): 'AAP1', hclk 300, native rate 20.0 MS/s locked to the reads, A and B alternating
        // on its samples (each antenna 10 MS/s, B one sample after A), units of 2016 pairs 1030 .. 1240 cycles apart
        {"radio stream: static, C/N 30",                                     0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 2.5, 0.08, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: static, C/N 14",                                     0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: static, C/N 10",                                     0, 40, 10, 10,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.18, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: static, C/N 14, pal",                                1, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: one antenna faded (A 14, B -3 dB)",                  0, 40, 14, -3,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, -9,   100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: Rayleigh 20 m/s, C/N 14",                            0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.25, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: Rayleigh 20 m/s, C/N 14, against selection",         0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 7.0, 0.25, -9,   300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: Rician K=3 20 m/s, C/N 14",                          0, 40, 14, 14,  2, 20, 3, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.20, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: Rayleigh 1 m/s, C/N 14",                             0, 40, 14, 14,  1, 1,  0, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.25, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: echoes (A 0.5 us -6 dB, B 1 us -10 dB), C/N 30",     0, 40, 30, 30,  0, 0,  0, 0.5, -6,  1.0, -10,  400, 0,   1,  3.0, 15., 0.20, -0.5,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: echoes (A 0.1 us -6 dB, B 0.5 us -15 dB), C/N 14",   0, 40, 14, 14,  0, 0,  0, 0.1, -6,  0.5, -15,  400, 0,   1,  4.0, 12., 0.25, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: B after A's next read in 27 % of units",             0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0.27, 0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        // the end stamps (image 271f0342, CPU-armed units: the order sure): B's place where the place test is undecided; right, and wrong in 2 % of units
        {"radio stream: end stamps (27 % of units B a read on)",              0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0.27, 0,       0,  0,   0, 0, 1, 0, 0, 0, 0, 0},
        {"radio stream: end stamps wrong in 2 % of units",                   0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0.27, 0,       0,  0,   0, 0, 1, 0.02, 0, 0, 0, 0},
        {"radio stream: all of it (B's place per unit, stamps +-2 ticks), Rayleigh 20 m/s, C/N 14", 0, 40, 14, 14, 1, 20, 0, 0, 0, 0, 0, 0, 0, 1, 4.0, 8.0, 0.30, 0.0, 300, 0, 0, 0, 3, 0.27, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0},
        {"radio stream: every 4th unit A on both channels (kind 1), C/N 14", 0, 40, 14, 14, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 2.0, 4.5, 0.13, 0.0, 100, 0, 0, 0, 3, 0, 0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 0},
        // the engine starts with mode 59 frames, then the pair stream (live 2026-12-15: the slots' count kept from mode 59, one frame of 48 ms)
        {"radio stream after mode 59 frames",                                0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0.2, 0, 0, 0},
        {"radio stream asked for anew after 0.6 s (a retune)",               0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0.6, 0, 0},
        // sound on the pair stream (the mode 59 decoder's au_group on the combined slots, every row of a burst alike; the
        // other decoder one chain alone: 10 MS/s, under the subcarrier's Nyquist rate but at 4.5 MHz). Mode 59's own on
        // the same pal bars: "sound subcarrier 6.5 MHz, pal, C/N 30 / 14". Under fast fading the combiner leaves a chain
        // out in the fades, and a block of one chain cannot hold a 6 MHz subcarrier: the limit there only guards the figure.
        {"radio stream: sound 6.5 MHz, pal, C/N 30",                         1, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 6500, 18},
        {"radio stream: sound 6.5 MHz, pal, C/N 14",                         1, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 6500, 10},
        {"radio stream: sound 6.0 MHz, pal, Rayleigh 20 m/s, C/N 20",        1, 40, 20, 20,  1, 20, 0, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.25, 0.0,  300, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 6000, -10},
        {"radio stream: sound 4.5 MHz, ntsc, C/N 14",                        0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 4500, 15},
        {"radio stream: B half a pair off its place",                        0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   1,   1,  2.0, 3.0, 0.06, -9,   100, 1, 0,   0,   3,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        // the 22.4 MS/s stream read on the same grid (the night before's: the native grid found from the signal; its slips
        // and the stock clock's 24 / 28-cycle B are not handled - bandwidth/fusiondec/radio1.txt - and not tested here)
        {"radio stream 22.4: static, C/N 14",                                0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.0,  100, 0, 0,   0,   2,  0,    0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0},
        // A and B on alternate native samples of a stream at the read rate (the first correction's geometry; kept)
        {"alternating: static, C/N 14",                                      0, 36, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 3.0, 0.06, 0.0,  100, 0, 0,   0,   1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"alternating: Rayleigh 20 m/s, C/N 14, against selection",          0, 36, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 6.0, 0.20, -9,   300, 0, 0,   0,   1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"alternating: B a read late",                                       0, 36, 30, 20,  0, 0,  0, 0, 0,     0, 0,      0,   1,   1,  2.0, 3.0, 0.06, -9,   100, 1, 0,   0,   1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        // simultaneous pairs (the first prototype; the wide stream cannot give them: kept for an exact-pair mode)
        {"pairs: static, C/N 30",                                            0, 36, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 2.0, 0.04, 1.5,  100, 0, 0.1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"pairs: static, C/N 14",                                            0, 36, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 3.0, 0.06, 2.0,  100, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"pairs: static, C/N 10",                                            0, 36, 10, 10,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  4.0, 6.0, 0.15, 2.5,  300, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"pairs: Rayleigh 20 m/s, C/N 14, against selection",                0, 36, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 6.0, 0.15, 2.0,  300, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"pairs: echoes (A 0.5 us -6 dB, B 1 us -10 dB), C/N 30",            0, 36, 30, 30,  0, 0,  0, 0.5, -6,  1.0, -10,  400, 0,   1,  3.0, 10., 0.15, 1.5,  100, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {"pairs: not simultaneous (B 3 native samples late)",                0, 36, 30, 20,  0, 0,  0, 0, 0,     0, 0,      0,   3,   1,  2.0, 3.0, 0.06, -1.0, 100, 1, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    };
    for (unsigned i = 0; i < sizeof P / sizeof *P; i++) case_pairs(&P[i]);
    static const dcase_t D[] = {
        // the default rate word (box 2026-12-16: the receiver's 22.4 MS/s samples read on the 20-cycle grid, 3 native
        // samples in 25 skipped at fixed places - 25 reads 28 samples; units 4492 cycles apart; B after A's next read
        // in half the units). The reads all on the grid: the radio's part (the box's came late from about a unit's
        // middle, as mode 59's before tb1). Under fast fading the combined picture is some 3 dB behind the better
        // chain per block here (the 20.0 MS/s grid's: level with it); the stamps +-2 ticks (+-8 cycles) put some units a
        // native sample off (the fit's window: +-8 cycles), their colour turned; the units' 11 us gaps cost the sound
        // (the 20.0 MS/s grid's case with them: 11.8 dB, with 1 .. 1.2k cycles 18 and more). Against chain A alone the
        // combining gains 1 .. 3 dB on static signals and under Rician fading; with the chains' own echoes it loses 3 dB,
        // under Rayleigh fading 1.4 against the better chain per block (a chain left out only 6 dB under the other: half
        // the instants; the weights do not yet take each chain's own distortion, 2026-12-16) - the limits say what it does
        {{"default rate: static, C/N 30",                                     0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 2.5, 0.08, 1.0,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: static, C/N 14",                                     0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 1.0,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: static, C/N 10",                                     0, 40, 10, 10,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  4.0, 7.0, 0.18, 1.0,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: static, C/N 14, pal",                                1, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, 0.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: one antenna faded (A 14, B -3 dB)",                  0, 40, 14, -3,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, -1.0, 100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        // (-7.5: selection's own fit took chain A's reads even where A was left out - 21.9 levels; on B's reads 9.3, and the
        // reads of both, the drop rule 6 dB, 19.5: -6.4 dB. The interleaved reads weight a chain only by leaving it out;
        // 2 dB would make it -3.2 here but the echoes -5.5 and p7/rec_fusedual's burst noise 0.33 against 0.23; 2026-12-16)
        {{"default rate: Rayleigh 20 m/s, C/N 14, against selection",         0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 9.0, 0.25, -7.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        // (the radio's policy auto, U4: both antennas within 3 dB - both chains; else both channels on the stronger,
        // decided a unit late. Against the better chain per block of the same stream; the switches without a glitch:
        // the lock and the rows as everywhere)
        {{"default rate: policy auto (3 dB, a unit late), Rayleigh 20 m/s, C/N 14",         0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 9.0, 0.25, -7.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 1, 0, 3, 0, 0},
        {{"default rate: policy sel (the stronger antenna on both, a unit late), Rayleigh 20 m/s, C/N 14", 0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 9.0, 0.25, -7.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 1, 0, -1, 0, 0},
        {{"default rate: Rician K=3 20 m/s, C/N 14",                          0, 40, 14, 14,  2, 20, 3, 0, 0,     0, 0,      0,   0,   1,  4.0, 9.0, 0.20, -2.0,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: echoes (A 0.5 us -6 dB, B 1 us -10 dB), C/N 30",     0, 40, 30, 30,  0, 0,  0, 0.5, -6,  1.0, -10,  400, 0,   1,  3.0, 15., 0.20,  -4.0, 100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: kind 1 every 4th unit, B a read on in half of all",  0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.13, 0.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 4, 0, 0, 0, 0, 0, 0}, 4492, 1, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: stamps +-2 ticks, C/N 14",                           0, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 7.0, 0.20, 0.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   1, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {{"default rate: sound 6.5 MHz, pal, C/N 30",                         1, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, -1.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 6500, 8}, 4492, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        // (image 525537a6: each unit read in two parts, the reads after its USB window late by the header's span less
        // N G and the box's 97 cycles - an alias of it a native sample (17.86 cycles) off put the second part's colour
        // 0.2 turn off the first's; pal, where that shows most)
        {{"default rate: units in two parts (USB window), pal, C/N 14",        1, 40, 14, 14,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.18, 1.0,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 1, 0, 0, 0, 0, 0, 0, 0},
        // (the header's wait 11 .. 23 cycles too long in an eighth of the units, as the box's: the fit around it takes the
        // alias a native sample (18 cycles) off - the levels alike, the colour after the window 0.09 turn off; the shift
        // the units before had decides between them)
        {{"default rate: units in two parts, the header's wait off in some, pal, C/N 30",  1, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  2.0, 4.5, 0.10, 0.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 1, 0, 0, 0, 0, 0, 0, 0.125},
        // (the chains' I / Q imbalance - the box's, A 3.6 % in amplitude and 4.2 degrees, B -0.5 % and 3.5 degrees, as mode 59's
        // built-in balance has it: an image 28 dB down turning at twice the carrier's rate - and the balance on. Without it
        // (iq 1): saturation 5.7 % off, and each chain's C/N 2 - 3 dB under its own, so the drop rule leaves one out in 8 % of
        // the blocks: the white bar's noise 3.65 levels against 0.79 with it, 2026-12-16)
        {{"default rate: the chains' I / Q imbalance, the balance on, C/N 30",                                     0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 1.5, 0.03, 1.0,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 3, 0, 0, 0, 0, 0, 0},
        // (antenna B's path 0.2 native samples (1.8 cycles) earlier than A's - p12/rec_afcon's 0.22, bdel4 and this
        // decoder alike: each step between the chains turned by 0.2 x the frequency. The white bar hardly shows it (one
        // frequency); the sync tip, at the band's edge, does: video SNR 21.4 dB as it is, 32.1 with K -0.234 - where the
        // measurement settles (and the picture's best: 31.5 at -0.2, 29.0 at -0.3). With the lowpass on as aa_fast has it)
        {{"default rate: B's path 0.2 native samples early, measured, C/N 30",                                      0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 1.5, 0.03, 0.5,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, -200, 1, 33.0, 0, 0, 0},
        // (one antenna on both channels, every unit: 20 M reads of one chain. Without the lowpass the sync tip's video
        // SNR 31.6 dB, its 10 M reads alone 39.4; with it 37.7 (the other decoder: the same reads))
        {{"default rate: one antenna on both channels, the lowpass on, C/N 30",                                     0, 40, 30, 30,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  1.5, 1.5, 0.03, -0.5, 100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 1, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 1, 36.5, 0, 0, 0},
        // (aaf_set_pair_pipeline: the steps on one thread, the slots and all after them on another - aa_fast has it on.
        // In turn it is the serial decoder byte for byte; threaded the steps take the lock, the carrier's turn and the I /
        // Q balance as the second stage had them two units before, the same numbers in turn (-3) as on the thread. Fading,
        // the balance, B's delay and the lowpass on, so the carrier moves and the balance and delay are measured)
        {{"default rate: the pipeline's two stages in turn, Rayleigh 20 m/s, C/N 14",                              0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   0,  4.0, 9.0, 0.25, -0.1,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 2, -200, 1, 0, 0, 1, 0},
        {{"default rate: the pipeline on a second thread, Rayleigh 20 m/s, C/N 14",                                0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   0,  4.0, 9.0, 0.25, -0.1,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 2, -200, 1, 0, 0, 2, 0},
        // (aaf_set_pair_mid: a middle stage between the two - the steps, their checks and the fill on a third thread, aa_fast
        // has it on. In turn the serial decoder byte for byte; on three threads the same numbers as in turn with the lags
        // (-3): the first stage the carrier's turn after the unit three before, the I / Q balance after the unit two before's
        // envelope; the middle stage the second's state after the unit two before)
        {{"default rate: the pipeline's three stages in turn, Rayleigh 20 m/s, C/N 14",                            0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   0,  4.0, 9.0, 0.25, -0.1,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 2, -200, 1, 0, 0, 3, 0},
        {{"default rate: the pipeline on three threads, Rayleigh 20 m/s, C/N 14",                                  0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   0,  4.0, 9.0, 0.25, -0.1,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 2, -200, 1, 0, 0, 4, 0},
        {{"default rate: every unit the governor's way, Rayleigh 20 m/s, units in two parts, three threads, C/N 14", 0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,  0,  4.0, 9.0, 0.25, -1.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 1, 2, 0, 1, 0, 0, 4, 0, 0, 1},
        // (policy sel with QUIET units as image fb31be88 sends them, 2026-12-17 - the unit's live failure, no lock in 5 s: every
        // unit one antenna on both channels (kind 1 / 2 by the levels, a unit late) with its probe tail of 32 dual pairs
        // AFTER the data and outside the payload: the header's span (32) and P (28) take its 1318 cycles (32 pairs at 40 and
        // one LLI fetch, ~38: fusion-radio BENCH.md), the end stamps come after it (64 bit 3), the next unit's start after
        // it and a gap of ~44 us (a unit every 249 us); the frame split for USB, its window in the unit (header 72). Before
        // the fix the window's wait was taken as span - N G - 101, 1300 cycles too long: the reads after the window 33 pairs late)
        {{"default rate: policy sel, quiet units with the probe tail after the payload, Rayleigh 20 m/s, C/N 14", 0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,   3,  4.0, 9.0, 0.25, -7.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 17600, 1, 1, 0, 0, 1, 0, -1, 0, 0, 1318},
        // (pal, strong, as the unit's scene: the 44-us gap's fill costs the bars' luma up to +4.3 levels - 1.0 with the 11-us gap)
        {{"default rate: policy sel, quiet units with the probe tail after the payload, pal, C/N 28",               1, 40, 28, 26,  0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  5.0, 4.5, 0.18, -1.0,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 17600, 1, 1, 0, 0, 1, 0, -1, 0, 0, 1318},
        // (the cost governor, aa_fast: a unit that would not fit decoded as one chain, the better by C/N - here every
        // unit. B 6 dB over A: never worse than B alone (the other decoder), the lock and the bars kept, the steps of 2 and
        // 3 native samples on the NEON kernels. With B's delay, the balance and the lowpass on, as aa_fast)
        {{"default rate: every unit the governor's way (one chain), A 14 B 20 dB",                                 0, 40, 14, 20,  0, 0,  0, 0, 0,     0, 0,      0,   0,   2,  2.0, 4.5, 0.13, -0.3,  100, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 2, 0, 1, 0, 0, 0, 0, 0, 1},
        {{"default rate: every unit the governor's way, Rayleigh 20 m/s, units in two parts, pipeline, C/N 14",    0, 40, 14, 14,  1, 20, 0, 0, 0,     0, 0,      0,   0,  0,  4.0, 9.0, 0.25, -1.5,  300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 0, 0, 0, 0, 0, 0, 0}, 4492, 0, 1, 2, 0, 1, 0, 0, 1, 0, 0, 1},
        // (one antenna on both channels at a weak signal: no off-grid check under 12 dB by the envelope - on noise it moved
        // blocks in up to 99 % of the units live (p28, 7 dB), the unit then off the NEON paths, 205 - 260 us)
        {{"default rate: one antenna on both channels, C/N 9",                                                    0, 40, 9, 9,    0, 0,  0, 0, 0,     0, 0,      0,   0,   1,  5.0, 9.0, 0.30, -0.1, 300, 0, 0,   0,   2,  0.5,  0,       0,  0,   0, 1, 0, 0, 0, 0, 0, 0}, 4492, 0, 0, 0, 0, 1, 0, 0, 0, 0},
    };
    for (unsigned i = 0; i < sizeof D / sizeof *D; i++) { pc_gap = D[i].gap; pc_kind_m = D[i].kind_m; pc_split = D[i].split; pc_iq = D[i].iq; pc_bd = D[i].bd; pc_lp = D[i].lp; pc_tip = D[i].tip_min; pc_pol = D[i].pol; pc_pipe = D[i].pipe; pc_hdr = D[i].hdr; pc_tail = D[i].tail; pc_gov = D[i].gov; case_pairs(&D[i].c); }
    pc_gap = pc_kind_m = pc_split = pc_iq = pc_bd = pc_lp = pc_pol = pc_pipe = pc_tail = pc_gov = 0; pc_tip = pc_hdr = 0;
    case_pair_edges("pair stream, weak: one antenna far under the other (A 6, B 12 dB), the rows steady", 6, 12, 1.0, 1.05);
    case_pair_edges("pair stream, weak: both antennas alike (8 dB), the rows steady", 8, 8, 1.05, 1.15);
    case_pair_levels("pair stream, levels: windows at their floor, levels off (A 3, B 9 dB) - found again", 1, 3, 9);
    case_pair_levels("pair stream, levels: the lock on the back porch (A 3, B 9 dB) - found again", 2, 3, 9);
    case_pair_levels("pair stream, levels: windows at their floor, levels off (A 20, B 24 dB) - found again", 1, 20, 24);
    pc_gap = pc_kind_m = pc_split = pc_iq = pc_bd = pc_lp = pc_pol = pc_pipe = pc_tail = pc_gov = 0; pc_tip = pc_hdr = 0;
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
    case_miss_run();
    case_weak("weak signal, 10 dB", 0, 10, 4, 6, 0.15);
    case_weak("weak signal, 8 dB, pal", 1, 8, 8, 10, 0.35);    // (the colour gate takes saturation off a signal this weak)
    case_nosignal();
    case_fadehold("fade hold: short fades, the rows made again");
    case_dropout("signal gone and back, ntsc", 0);
    case_dropout("signal gone and back, pal", 1);
    case_parity_start(0);
    case_parity_start(1);
    case_parity_gap(0);
    case_parity_gap(1);
    case_sync_stretch();
    case_pace("weak signal gone and back, ntsc: the fields' pace, no frozen field", 0, 8, 0.25, 8, 0);
    case_pace("weak signal jammed and back, ntsc: the fields' pace, no frozen field", 0, 8, 0.25, 8, 1);
    case_pace("weak signal jammed and back, pal: the fields' pace, no frozen field", 1, 8, 0.25, 8, 1);
    case_pace("signal jammed for moments, ntsc", 0, 12, 0.04, 12, 1);
    case_pace_start("a picture found at another phase than the raster's, pal: the fields' pace", 1, 30);
    case_pace_start("a picture found at another phase than the raster's, ntsc: the fields' pace", 0, 30);
    case_pace_start("a weak picture found at another phase than the raster's, pal: the fields' pace", 1, 6);
    case_longfade();
    case_standard(1);
    case_standard(0);
    case_settings("settings: brightness +30, contrast 80 %", (adj_t){30, 80, 100, 0});
    case_settings("settings: saturation 50 %", (adj_t){0, 100, 50, 0});
    case_settings("settings: hue +45 degrees", (adj_t){0, 100, 100, 45});
    case_sound(6500);
    case_sound(6000);
    case_sound_cn(6500, 30, 10);
    case_sound_cn(6500, 14, 5);
    pairs_all();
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
