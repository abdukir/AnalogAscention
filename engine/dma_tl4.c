// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// DMA sample timeline, wide (code 4), for the zero-copy stream. See dma_tl4.h.
//
// Time is counted in 1/7 radio cycle: a native sample lasts 125, a read spacing of 24 cycles is 168 = 125 + 43.
// A hypothesis is the time of the first read of its group (the read after a long spacing or a block change: kept as
// native index nat and phase ph, 0 .. 124), the group's length and a cost. Inside a group nothing is open: read i of
// the group is 168 i later, and the step into it spans 2 native samples where the phase before it is >= 82, else 1.
// The cost of a group is therefore a sum of (c2 - c1) over a bit mask that depends only on the group's start phase;
// c1 is common to all hypotheses and left out. At a long spacing a hypothesis branches over its size (and a short
// next group), at a block change over the gap; the best few are kept. Each frame's reads are given out when the
// frame is done, along the best hypothesis' past.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef __aarch64__
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif
#include "dma_tl4.h"
#include "dma_l5.h"
#include "aa_work.h"

#define T DTL4_T
#define S24 168
#define GL 30                          // reads between long spacings
#define GFIRST 32                      // the first group of a block
#define GLB 15                         // the same in a chain-B unit (32-bit reads; format level 4, mode 53)
#define GFIRSTB 16
#define G53MAX 448                     // (mode 53: block-change gaps tried up to this, cycles)
#define G53OFF 30000
#define NPOOL 65536                    // history nodes (a ring)
#define MAXH 8192
#define QC 16                          // cost units per log unit
#define CAPQ 48                        // cost cap: 3 sigma (Q4)
#define LAG 64                         // reads held back at a frame's end (decided with the next frame)
#define XH (8192 + HB)                 // (level 5) reads kept for the output: a frame's lag (L5LAG) and more
#define XR 16384                       // (the ring they are kept in: a power of two, at least XH)
#define LA 27                          // reads after an event that are weighed before its branches are cut
#define COLDF 2                        // frames with every phase kept after a cold start
#define EVN 4096
#define HB DTL4_HB                      // reads of the frames before kept in front of the frame's own (search, output)
// (format level 7) the counter gaps (ticks of 4 cycles) at a segment's start, as dd6's counter-source runs show them
// (c7prior.py on aadual4_ce_r.bin aadual4_ce_a.bin aadual4_ce_b.bin aadual4_ce_b8v1.bin)
#define C7LO 20
#define C7N 80
#define C7X (4 * C7N)                  // (the priors by cycle: 4 C7LO .. 4 (C7LO + C7N) - 1)
#define G7MAX 800                      // (level 7: whole gaps tried up to this where the line is not known, cycles)
static const int32_t C7H[4][C7N] = {   // 1e-5 of the boundaries: g1 unit start, g2 unit start, g1 inside, g2 inside
    {0, 0, 0, 36, 94955, 149, 282, 452, 364, 226, 195, 226, 200, 164, 87, 92, 46, 62, 36, 77, 41, 51, 51, 108, 139, 123, 123, 159, 133, 139, 154, 169, 133, 159, 118, 82, 77, 103, 56, 67, 31, 41, 31, 10, 10, 0, 0, 10, 5, 5, 5, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},   // g1 unit start: n 19484, outside 0
    {0, 0, 0, 0, 96413, 128, 277, 411, 328, 180, 82, 267, 67, 139, 46, 41, 21, 72, 144, 62, 82, 31, 26, 26, 205, 56, 103, 77, 200, 154, 133, 159, 36, 0, 10, 5, 5, 0, 5, 5, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},   // g2 unit start: n 19488, outside 0
    {0, 0, 0, 1451, 41862, 2969, 7939, 9822, 8822, 4589, 2528, 1614, 2501, 2630, 2450, 1059, 2258, 1349, 38, 36, 40, 42, 25, 31, 44, 29, 40, 53, 47, 43, 86, 69, 69, 51, 278, 132, 165, 145, 273, 339, 234, 43, 146, 89, 81, 53, 85, 163, 86, 36, 49, 40, 208, 274, 99, 1517, 103, 179, 114, 99, 105, 32, 27, 26, 61, 28, 16, 15, 11, 7, 16, 9, 4, 2, 9, 2, 4, 4, 5, 1},   // g1 inside: n 81606, outside 1
    {0, 0, 0, 0, 45642, 2541, 8871, 14035, 7117, 3328, 1431, 1146, 10710, 274, 303, 297, 360, 137, 156, 148, 152, 153, 255, 91, 140, 104, 725, 93, 270, 216, 187, 107, 222, 294, 74, 45, 65, 80, 25, 26, 17, 20, 20, 28, 22, 39, 15, 5, 2, 6, 5, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},   // g2 inside: n 81606, outside 0
};
#define DPB_MAXG 128                   // (B units, the Viterbi after the stamp) long spacings at most, positions kept per count
#define DPB_W 64
// A decoding thread's scratch (aa_work.h; each function that uses it gets it at its start)
typedef struct {
    int32_t cmp[MAXH], key[MAXH], pc[MAXH], chain[1024], nq[4096 + 64]; float fr[EVN + 8] __attribute__((aligned(16))), fi[EVN + 8] __attribute__((aligned(16))), am[EVN + 8] __attribute__((aligned(16)));
    int16_t an[EVN + 16] __attribute__((aligned(16))), th[EVN + 16] __attribute__((aligned(16))), sa[DPB_W][32] __attribute__((aligned(16))); uint8_t dm[EVN + 8] __attribute__((aligned(16)));
} dtl4_work_t;
AA_WORK(dtl4_work, dtl4_work_t)
int dtl4_reserve(int threads) { return dtl4_work_reserve(threads); }

typedef struct { int64_t nat; int64_t j0; int32_t cost; int32_t cj; int32_t node; int32_t par; int16_t ph; int16_t ev; int8_t L, sh, nb; uint8_t bw, wid, bc; int8_t kf; } hyp_t;   // node -2: not made yet (parent par)
typedef struct { int64_t nat; int64_t j0; int32_t parent; int16_t L; int16_t ev; int16_t sh; int16_t ph; int8_t bc; } node_t;   // ev: the spacing before j0 (cycles; 0 cold)

#define NSZ 5
static const int16_t SZ_CY[6] = {34, 38, 42, 50, 36, 40};      // (36 is what the 100 MHz counter shows for 34: not real; 40: below)
static const int16_t SZ_PR[6] = {0, 6 * QC, 6 * QC, 13 * QC / 2, 7 * QC, 6 * QC};
// (z 5: a 40, i.e. 34 + 6 cycles. About every 2^30 reads (65.4 s at 16.42 MS/s; live 2026-12-05 the count fixes came in
// storms at 65, 130, 196, 261, 327 s) the radio runs slower for ~0.85 s: in the recording nudge/rec/s8_3.bin, its reads
// 0x7fe.. - 0x80a.. (across 2^31), the frames' stamp spacings 4 - 8 cycles over the usual in ~37 % of the frames, mostly
// 6, and never outside that stretch: long spacings of 40. Not among the sizes tried, the search
// took 34 or 38 / 42 and the phase walked off: ~20 count fixes a field at the frame stamps (dma_wide.inc) instead of
// <= 1, every line between a slot and its fix a native sample aside (burst_kq saw k -1 .. -3 on a third of the lines):
// the picture 1 - 3 px aside for ~50 fields once a minute. Tried as a rare size (as 38 / 42), A units only. On
// s8_3: count fixes in the stretch 1023 -> 137, lines with a burst k 4403 -> 652 (of 12880), fields with the OSD over
// 0.25 source px aside 26 -> 0; other clips as before. DTL4_SZ40=0: as before, byte-identical)
// the spacings tried at long spacing z: the usual one there (u0: 34, or 48 where the radio's CPU probes chain B), the
// rare 38 / 42 / 50 (and 40, z 5), and the other of 34 / 48 (a probe that did not come, or one not announced)
static inline int sz_cy(int z, int u0) { return z == 0 ? u0 : z == 4 ? (u0 == 48 ? 34 : 48) : SZ_CY[z]; }
static inline int sz_pr(int z) { return z == 4 ? 13 * QC / 2 : SZ_PR[z]; }
// The radio's CPU also takes bus slots in bursts, once a field (the zi / zg e90 counter recordings, modes 37 / 41 / 43:
// 11 long spacings of 48 in a row, ~40 - 60 groups later 6 more, every 68 frames; also 3 in a row every ~41 frames).
// Without a model of them the search took 34 where the picture is flat and put the phase right at the next block
// change: ~3.6 native samples a field lost (zi43_w4), the picture after the burst 0.2 us early until the frame
// stamps' steering (dma_wide.inc) caught up, a torn line with a shifted band under it. So, only inside a window the
// frame stamps open where slots were taken (busy_gate: never elsewhere, so noise cannot make up a burst; everywhere
// the model was on, live, it took 48s in the noise of a weak signal and lost the count), and only up to the number
// of 48s the stamps' excess allows there (the window's budget, bw counts them; past it no 48 is tried there):
// - the search runs at every long spacing (no coasting) and tries every spacing, a 48 at DTL4_BUSYP (3, not 6.5);
// - a hypothesis counts the 48s (or 50s) it took in a row outside a block's probes (nb): after 1 .. DTL4_BUSY - 1
//   of them (default 11, the long burst) 48 is the usual spacing and 34 the other one at 48's usual price.
// zi43_w4 / zg43_c4 / zn_w4, the count step at a burst against the stamps (mean |step|, native samples): 3.64 / 4.28 /
// 1.45 -> 0.67 / 0.66 / 0.90; with the model everywhere 1.14 on zi43_w4 but 23.5k -> 34.1k 48s at 12 dB.
// DTL4_BUSY=0: off.
static inline int busy_u0(const hyp_t *p, int u0, int busy) { return u0 == 34 && p->nb >= 1 && p->nb < busy ? 48 : u0; }
static inline int8_t busy_nb(const hyp_t *p, int u0g, int sz) { return (int8_t)(u0g == 34 && (sz == 48 || sz == 50) ? (p->nb < 100 ? p->nb + 1 : 100) : 0); }
// (inside a window wid: the 48s (50s) taken there so far, bw; the window's budget is what its stamps' excess allows)
static inline int busy_cnt(const hyp_t *p, int wid) { return p->wid == wid ? p->bw : 0; }
static inline void busy_w(hyp_t *q, const hyp_t *p, int gw, int wid, int u0g, int sz) {
    if (!gw) { q->wid = p->wid; q->bw = p->bw; return; }
    const int c = busy_cnt(p, wid) + (u0g == 34 && (sz == 48 || sz == 50)); q->wid = (uint8_t)wid; q->bw = (uint8_t)(c < 255 ? c : 255);
}
#define RETRO_LIM (3 * QC)                                     // a 28 group is tried where it costs less than this more
#define L28_PR (13 * QC / 2)
#define SHIFT_PR (5 * QC)

struct dtl4 {
    const int8_t *dcb, *dc3b;                      // dc, dc3 of reads b0 .. (the HB reads before the frame, the frame): the frame's evidence
    int8_t hdc[HB], hdc3[HB];                      // the last HB reads' for the next frame's history room
    uint16_t *xo; int xcap;                        // (dtl4_out_to: the next push's reads there)
    uint16_t xt[XR]; int16_t at[XR]; int xhn;      // the reads not given out yet (ej .. xg0 - 1, at most xhn: HB; level 5 XH) and their rotations, read j at j & (XR - 1)
    const uint16_t *xf; const int16_t *af;         // the same from xg0 on (the frame being pushed; NULL: none)
    int64_t b0, xg0;
    hyp_t *h, *h2; int nh;
    node_t *pool; int32_t pn;                      // next node: a counter mod 2^31 (index & (NPOOL-1)); ids are >= 0, -1 / -2 mean none
                                                   // (it ran on into the negative ids after 2^31 nodes, ~55 minutes at 16.4 MS/s: see new_node)
    uint8_t mb[T][32], cb[33][32];                 // bytes 0xff where mask bit i is set; the first cnt bytes
    uint8_t ml[T][16];                             // (dpb) bytes 0xff where a long spacing (34) i + 1 reads after a read of phase s spans 2 natives
    uint8_t E[T][48], G[T][48];                    // reads k steps into a group from phase s: native samples after its first, the last step's 2-sample flag
    uint32_t mask[T];                              // bit i-1: step i of a group from phase s spans 2 native samples
    int16_t gp[160];                               // gap_prior by gap
    int64_t g0;                                    // global index of the frame's first read
    int64_t src0;                                  // absolute item index of read 0
    int64_t ej;                                    // next read to give out
    int prev_guard;                                // the frame before announced a guarded block change
    int coldn;                                     // frames left with every phase kept
    int64_t last_nat; int have;
    uint32_t next_first; int have_first;
    int64_t f64; uint32_t f32; int have_f64;       // the frames' first read on 64 bits (the radio's 32-bit count wraps every 261.6 s)
    double sig;                                    // the rotation noise (1/65536 turn)
    dtl4_ev_t *ev; dtl4_evf_t *evf;                // the evidence stage of dtl4_push
    int M, Mb, dbg, thr, widen, timing, fit, busy, bthr, bpr; int thb, mbu, bsz, bcoast;   // (thb, mbu, bsz: B units' threshold, beam, sizes; 0 as A; bcoast: B coast margin)
    uint32_t st_it, st_mc; int st_have, st_n; double st_e[9];   // the frame stamps before (busy windows: busy_gate)
    uint32_t bw0[2], bw1[2];                       // reads (32-bit item index) where the radio's CPU took slots: [bw0, bw1)
    int blate, bmarg, bhard, nsz;
    int bwb[2], bwopen; uint8_t bwi[2], bwn;       // their budgets (48s), ids; the last stamp spacing opened one; ids given
    uint32_t qa[2], qb[2]; uint8_t qq[2];          // the last two stamp spacings' reads [qa, qb) and whether quiet (quiet_in)
    double qthr; int qmarg;
    uint32_t q5a[3], q5b[3]; uint8_t q5q[3];       // (level 5) the last three unit-stamp spacings' reads (q5a, q5b) and whether quiet (quiet_in5)
    uint32_t q5_it, q5_mc; int q5_have, q5_b, q5_n, q5on; double q5_e[9];   // (level 5) the stamp before (read, mcycle, in a B unit); spacings seen; DTL4_L5Q
    int angles;                                    // the records' ang written (dtl4_angles)
    int prev_b;                                    // (level 4) the frame before's last unit read chain B
    int64_t l5_us; int l5_retro, l8retro, l8tgt, l8cap, l8sl, l8fit;                   // (level 5) the first read of the last unit without a stamp (-1: the last unit had one); DTL4_L5RETRO
    int16_t gpa53[G53MAX], gpb53[G53MAX], lbpr[5];  // (level 4) gap priors after an A / a B unit; a B group d reads short
    int16_t gp7[2][G7MAX]; int c7fb, c7g, c7m1[2], c7m2[2];              // (level 7) the whole gap's prior at a unit start / inside a unit (no line); fallbacks in a row
    dl5_line_t l5; int l5on, l5lag, l5k;           // (level 5) the unit stamps' line (dma_l5.h); DTL4_L5=0: stamps not used; the output's lag; a count's price
    dl5_line_t c7; int64_t c7_64; uint32_t c7_last; int c7_have, c7on, c7k, c7kr, c7off;   // (level 7) the counters' line (cycles = 4 x the
                                                   // unwrapped counter -> P), the unwrap; DTL4_C7=0: counters not used; a count's price; range; a run of counts put right
    int16_t c7s[4][C7X], c7c[4][C7N]; int8_t c7o[4][C7N];   // (level 7) prior costs by cycle (C7H smoothed), the least by tick, the ticks in order
    int lv5, b48, mbu5, mbun, mbb, dpb_rr;       // (level 5 frame; B units: 48 spacings searched, beams after / without the stamp, at the block change)
    int dpb, dpba, dpb_thr, dpb_w, dpb_ref, dpb_n, dpb_lmin; int16_t dpb_pr[16]; int32_t *dpb_v; uint8_t *dpb_bp;   // (level 5, B units) the Viterbi after the stamp (dpb_run)
    dtl4_stats_t st;
};

static inline int gap_prior(int G) {                   // measured on zn: 96 61 %, 106 19 %, 110 12 %, 112 5 %
    if (G == 96) return QC / 2;
    if (G == 106) return 17 * QC / 10;
    if (G == 110) return 22 * QC / 10;
    if (G == 112) return 3 * QC;
    if (G >= 100 && G <= 120) return 9 * QC / 2;
    if (G < 100) return 6 * QC;
    return 6 * QC + (G - 120) * QC / 20;
}

// mode 53 (dd2, dualdma w53r, d53sched.py): the block-change gap after an A unit: 96 95.6 %, 98 - 118 1.2 %, 120 - 258
// 3.2 %; after a B unit: 96 61.8 %, 98 - 118 6.8 %, 120 - 258 8.7 %, 260 - 360 19.4 %, 362 - 440 3.0 % (2-cycle bins)
static int gap_prior53(int G, int afterB) {
    double p;
    if (G < 92 || G & 1) return G53OFF;
    if (!afterB) p = G == 96 ? 0.956 : G == 92 || G == 94 ? 0.001 : G < 120 ? 0.012 / 11 : G < 260 ? 0.032 / 70 : 0;
    else p = G == 96 ? 0.618 : G == 92 || G == 94 ? 0.003 : G < 120 ? 0.068 / 11 : G < 260 ? 0.087 / 70 : G <= 360 ? 0.194 / 51 : G <= 440 ? 0.03 / 40 : 0;
    if (p <= 0) return G53OFF;
    const int v = (int)lrint(-log(p) * QC); return v < QC / 2 ? QC / 2 : v;
}
dtl4_t *dtl4_new(void) {
    dtl4_t *t = calloc(1, sizeof *t); if (!t) return NULL;
    t->h = malloc(sizeof(hyp_t) * MAXH); t->h2 = malloc(sizeof(hyp_t) * MAXH); t->pool = malloc(sizeof(node_t) * NPOOL);
    t->ev = dtl4_ev_new(); t->evf = calloc(1, sizeof(dtl4_evf_t));
    for (int s = 0; s < T; s++) {
        uint32_t m = 0; int p = s; for (int i = 0; i < 32; i++) { if (p >= T - 43) m |= 1u << i; p = (p + 43) % T; } t->mask[s] = m;
        for (int i = 0; i < 32; i++) t->mb[s][i] = (m >> i) & 1 ? 0xff : 0;
        int e = 0; t->E[s][0] = 0; t->G[s][0] = 0;
        for (int k = 1; k <= 32; k++) { const int b = (m >> (k - 1)) & 1; e += 1 + b; t->E[s][k] = (uint8_t)e; t->G[s][k] = (uint8_t)b; }
    }
    for (int c = 0; c <= 32; c++) for (int i = 0; i < 32; i++) t->cb[c][i] = i < c ? 0xff : 0;
    for (int s = 0; s < T; s++) for (int i = 0; i < 16; i++) t->ml[s][i] = (s + 43 * i) % T >= 12 ? 0xff : 0;
    for (int G = 0; G < 160; G++) t->gp[G] = (int16_t)gap_prior(G);
    for (int G = 0; G < G53MAX; G++) { t->gpa53[G] = (int16_t)gap_prior53(G, 0); t->gpb53[G] = (int16_t)gap_prior53(G, 1); }
    { static const double pd[5] = {0, 0.052, 0.025, 0.016, 0.009}; const double kx = getenv("TL4_LBPK") ? atof(getenv("TL4_LBPK")) : 1.0, ax = getenv("TL4_LBPA") ? atof(getenv("TL4_LBPA")) : 0.0;
      for (int d = 1; d <= 4; d++) t->lbpr[d] = (int16_t)lrint((-log(pd[d] / 0.9) * kx + ax) * QC); }
    const char *e = getenv("DTL4_M"); t->M = e ? atoi(e) : 0; e = getenv("DTL4_MB"); t->Mb = e ? atoi(e) : 0;
    e = getenv("DTL4_TH"); t->thr = e ? atoi(e) : 10 * QC; e = getenv("DTL4_WIDE"); t->widen = e ? atoi(e) : 0;
    e = getenv("DTL4_DBG"); t->dbg = e ? atoi(e) : 0;
    e = getenv("DTL4_FIT"); t->fit = e ? atoi(e) : 5 * QC;   // the usual spacing fits: cost over the least possible at most this
    e = getenv("DTL4_BUSY"); t->busy = e ? atoi(e) : 11;
    e = getenv("DTL4_SZ40"); t->nsz = e && atoi(e) == 0 ? NSZ : NSZ + 1;   // (the 40s: z 5, above)
    e = getenv("DTL4_BUSYT"); t->bthr = e ? atoi(e) : 44;   // cycles over the frames' usual stamp spacing that open a window
    e = getenv("DTL4_BUSYL"); t->blate = e ? atoi(e) : 30;   // the stamp after a long burst comes this late (cycles)
    e = getenv("DTL4_BUSYM"); t->bmarg = e ? atoi(e) : 0;    // 48s a window may take over its stamps' count
    e = getenv("DTL4_BUSYH"); t->bhard = e ? atoi(e) : 1;     // 1: no 48s in a window past its budget
    e = getenv("DTL4_BUSYP"); t->bpr = e ? atoi(e) : 3 * QC;   // the price of a burst's first 48 inside a window
    e = getenv("DTL4_QUIET"); t->qthr = e ? atof(e) : 2.5;  // stamp spacings within this of the median are quiet (quiet_in); 0: off
    e = getenv("DTL4_QUIETM"); t->qmarg = e ? atoi(e) : 32; // reads at a quiet spacing's start that need the one before quiet too
    e = getenv("DTL4_L5Q"); t->q5on = e ? atoi(e) : 1;      // (level 5) unit-stamp spacings within qthr of the median are quiet too (quiet_in5); 0: off
    e = getenv("DTL4_L5"); t->l5on = e ? atoi(e) : 1;
    e = getenv("DTL4_THB"); t->thb = e ? atoi(e) : 0; e = getenv("DTL4_MBU"); t->mbu = e ? atoi(e) : 0; e = getenv("TL4_BSZ"); t->bsz = e ? atoi(e) : 1;
    e = getenv("TL4_BCOAST"); t->bcoast = (e ? atoi(e) : 0) * QC;
    e = getenv("DTL4_L5LAG"); t->l5lag = e ? atoi(e) : 4096; if (t->l5lag < LAG) t->l5lag = LAG; if (t->l5lag > XH - HB) t->l5lag = XH - HB;
    e = getenv("DTL4_L5K"); t->l5k = (e ? atoi(e) : 4) * QC;
    e = getenv("DTL4_C7"); t->c7on = e ? atoi(e) : 1; e = getenv("DTL4_C7K"); t->c7k = (e ? atoi(e) : 4) * QC; e = getenv("DTL4_C7KR"); t->c7kr = e ? atoi(e) : 3; e = getenv("DTL4_C7G"); t->c7g = e ? atoi(e) : 0;
    // (the priors by cycle: each tick's share spread over +-5 cycles around its middle (a triangle), as the line's place
    // inside a tick is not known; under 92 cycles none, a cycle never seen 1e-5 of a tick; c7c: the least in each tick)
    e = getenv("DTL4_C7W"); const double kw = e ? atof(e) : 5.0;
    static double c7dn[4][C7X];
    for (int q = 0; q < 4; q++) for (int xi = 0; xi < C7X; xi++) {
        const double x = 4.0 * C7LO + xi + 0.5; double dn = 0;
        for (int b = 0; b < C7N; b++) { const double d = fabs(x - (4.0 * (C7LO + b) + 2.0)); if (d < kw) dn += C7H[q][b] * 1e-5 * (kw - d) / (kw * kw); }
        const double p = dn * 4.0 > 1e-5 ? dn * 4.0 : 1e-5; const int v = (int)lrint(-log(p) * QC);
        t->c7s[q][xi] = (int16_t)(x < 92.0 ? G53OFF : v < QC / 2 ? QC / 2 : v); c7dn[q][xi] = x < 92.0 ? 0 : dn;
    }
    // (the whole gap, last read to first read, where the line is not known yet (a start, or dropped): g1 + g2)
    for (int u = 0; u < 2; u++) for (int G = 0; G < G7MAX; G++) {
        double p = 0; for (int i = 0; i < C7X; i++) { const int j = G - i - 8 * C7LO; if (j >= 0 && j < C7X) p += c7dn[2 * u][i] * c7dn[2 * u + 1][j]; }
        const int v = (int)lrint(-log(p * 2.0 > 1e-6 ? p * 2.0 : 1e-6) * QC);
        t->gp7[u][G] = (int16_t)(G < 184 || (G & 1) ? G53OFF : v < QC / 2 ? QC / 2 : v);
    }
    for (int q = 0; q < 4; q++) for (int b = 0; b < C7N; b++) { int m = G53OFF; for (int u = 0; u < 4; u++) if (t->c7s[q][4 * b + u] < m) m = t->c7s[q][4 * b + u]; t->c7c[q][b] = (int16_t)m; }
    for (int q = 0; q < 4; q++) {                  // (the ticks by cost, the likeliest first)
        for (int b = 0; b < C7N; b++) t->c7o[q][b] = (int8_t)b;
        for (int a = 1; a < C7N; a++) for (int b = a; b > 0 && t->c7c[q][t->c7o[q][b]] < t->c7c[q][t->c7o[q][b - 1]]; b--) { const int8_t x = t->c7o[q][b]; t->c7o[q][b] = t->c7o[q][b - 1]; t->c7o[q][b - 1] = x; }
    }
    for (int u = 0; u < 2; u++) { t->c7m1[u] = t->c7c[u ? 0 : 2][t->c7o[u ? 0 : 2][0]]; t->c7m2[u] = t->c7c[u ? 1 : 3][t->c7o[u ? 1 : 3][0]]; }   // (the least g1 / g2 costs: c7u 1 = a unit start)
    t->xhn = HB; t->l5_us = -1; e = getenv("DTL4_L5RETRO"); t->l5_retro = e ? atoi(e) : 1; e = getenv("DTL4_L8RETRO"); t->l8retro = e ? atoi(e) : 1; e = getenv("DTL4_L8TGT"); t->l8tgt = e ? atoi(e) : 1; e = getenv("DTL4_L8CAP"); t->l8cap = (e ? atoi(e) : 12) * QC; e = getenv("DTL4_L8SL"); t->l8sl = e ? atoi(e) * QC / 2 : 0; e = getenv("DTL4_L8FIT"); t->l8fit = e ? atoi(e) * QC : t->fit;
    e = getenv("DTL4_DPB"); t->dpb = e ? atoi(e) : 1; e = getenv("DTL4_DPBT"); t->dpb_thr = (e ? atoi(e) : 8) * QC;
    e = getenv("TL4_B48"); t->b48 = e ? atoi(e) : 0; e = getenv("DTL4_MBU5"); t->mbu5 = e ? atoi(e) : 2; e = getenv("DTL4_MBUN"); t->mbun = e ? atoi(e) : 24;
    e = getenv("DTL4_MBB"); t->mbb = e ? atoi(e) : 4; e = getenv("DTL4_DPBRR"); t->dpb_rr = e ? atoi(e) : 0;
    e = getenv("DTL4_DPBN"); t->dpb_n = e ? atoi(e) : 100;
    e = getenv("DTL4_DPBA"); t->dpba = e ? atoi(e) : 160;   // (AUTO: the Viterbi up to the probe window where it spans this many reads; 0 off)
    e = getenv("DTL4_DPBR"); t->dpb_ref = (e ? atoi(e) : 2) * QC;
    e = getenv("DTL4_DPBW"); t->dpb_w = e ? atoi(e) : 48; if (t->dpb_w < 16) t->dpb_w = 16; if (t->dpb_w > DPB_W) t->dpb_w = DPB_W;
    {   // the group lengths' priors against 15 (as lbpr, and the rare 10 / 9: d53sched.py on dd3's B units 0.003 / 0.002)
        static const double pd[7] = {0.896, 0.045, 0.022, 0.018, 0.014, 0.003, 0.002};
        for (int L = 0; L < 16; L++) t->dpb_pr[L] = L < 9 ? 30000 : L == 15 ? 0 : (int16_t)lrint(-log(pd[15 - L] / pd[0]) * QC);
        for (int d = 1; d <= 4; d++) t->dpb_pr[15 - d] = t->lbpr[d];
        e = getenv("DTL4_DPBL"); t->dpb_lmin = e ? atoi(e) : 11; if (t->dpb_lmin < 9) t->dpb_lmin = 9; if (t->dpb_lmin > 15) t->dpb_lmin = 15;
        e = getenv("DTL4_DPBP"); if (e) for (int L = 9; L < 15; L++) if (t->dpb_pr[L] < 30000) t->dpb_pr[L] = (int16_t)(t->dpb_pr[L] + atoi(e) * QC / 2);
    }
    t->dpb_v = malloc(sizeof(int32_t) * DPB_MAXG * DPB_W); t->dpb_bp = malloc(DPB_MAXG * DPB_W);
    t->b0 = -HB; t->angles = 1;
    e = getenv("DTL4_PN0"); t->pn = e ? (int32_t)(strtoll(e, NULL, 0) & INT32_MAX) : 0;   // (test: the node count's start; 2^31 - 39e6: its wrap after ~60 s live)
    dtl4_reset(t); return t;
}
void dtl4_free(dtl4_t *t) { if (t) { free(t->h); free(t->h2); free(t->pool); free(t->ev); free(t->evf); free(t->dpb_v); free(t->dpb_bp); free(t); } }
void dtl4_reset(dtl4_t *t) { t->nh = 0; t->prev_b = 0; t->have_first = 0; t->prev_guard = 0; t->st_have = 0; t->st_n = 0; t->bwb[0] = t->bwb[1] = 0; t->bwopen = 0; t->qq[0] = t->qq[1] = 0; t->q5_have = t->q5_n = 0; t->q5q[0] = t->q5q[1] = t->q5q[2] = 0; dl5_reset(&t->l5); dl5_reset(&t->c7); t->c7_have = 0; t->c7off = 0; dtl4_ev_reset(t->ev); }
void dtl4_get_stats(const dtl4_t *t, dtl4_stats_t *s) { *s = t->st; s->sigma = t->sig / 65536.0; }
void dtl4_timing(dtl4_t *t, int on) { t->timing = on; }
void dtl4_angles(dtl4_t *t, int on) { t->angles = on; }

static inline double cpu_ns(void) { struct timespec ts; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts); return (double)ts.tv_sec * 1e9 + (double)ts.tv_nsec; }
// (nat, ph) + d units of 1/7 cycle (d >= 0)
#define ADV(nat, ph, d) do { const uint32_t q_ = (uint32_t)(ph) + (uint32_t)(d); (nat) += q_ / T; (ph) = (int)(q_ % T); } while (0)
static inline int ph_after(int ph, int64_t cnt) { return (int)(((uint32_t)ph + 43u * (uint32_t)cnt) % T); }   // phase cnt reads on

// sum of d[b] over the 32 bytes where m0[b] & m1[b]; sum of min(d[b], 0) over the first 32 bytes where m1[b]
#ifdef __aarch64__
static inline int sum8m(const int8_t *d, const uint8_t *m0, const uint8_t *m1) {
    const uint8x16_t a0 = vandq_u8(vld1q_u8(m0), vld1q_u8(m1)), a1 = vandq_u8(vld1q_u8(m0 + 16), vld1q_u8(m1 + 16));
    return vaddlvq_s8(vandq_s8(vld1q_s8(d), vreinterpretq_s8_u8(a0))) + vaddlvq_s8(vandq_s8(vld1q_s8(d + 16), vreinterpretq_s8_u8(a1)));
}
static inline int sumneg(const int8_t *d, const uint8_t *m1) {
    const int8x16_t z = vdupq_n_s8(0);
    return vaddlvq_s8(vandq_s8(vminq_s8(vld1q_s8(d), z), vreinterpretq_s8_u8(vld1q_u8(m1)))) + vaddlvq_s8(vandq_s8(vminq_s8(vld1q_s8(d + 16), z), vreinterpretq_s8_u8(vld1q_u8(m1 + 16))));
}
#elif defined(__SSE2__)
static inline int sum16(__m128i a0, __m128i a1) {
    const __m128i b = _mm_set1_epi8((char)0x80), z = _mm_setzero_si128();
    const __m128i s = _mm_add_epi64(_mm_sad_epu8(_mm_xor_si128(a0, b), z), _mm_sad_epu8(_mm_xor_si128(a1, b), z));
    return _mm_cvtsi128_si32(s) + _mm_extract_epi16(s, 4) - 32 * 128;
}
static inline int sum8m(const int8_t *d, const uint8_t *m0, const uint8_t *m1) {
    const __m128i k0 = _mm_and_si128(_mm_loadu_si128((const __m128i *)m0), _mm_loadu_si128((const __m128i *)m1));
    const __m128i k1 = _mm_and_si128(_mm_loadu_si128((const __m128i *)(m0 + 16)), _mm_loadu_si128((const __m128i *)(m1 + 16)));
    return sum16(_mm_and_si128(_mm_loadu_si128((const __m128i *)d), k0), _mm_and_si128(_mm_loadu_si128((const __m128i *)(d + 16)), k1));
}
static inline int sumneg(const int8_t *d, const uint8_t *m1) {
    const __m128i z = _mm_setzero_si128(), v0 = _mm_loadu_si128((const __m128i *)d), v1 = _mm_loadu_si128((const __m128i *)(d + 16));
    return sum16(_mm_and_si128(_mm_and_si128(v0, _mm_cmplt_epi8(v0, z)), _mm_loadu_si128((const __m128i *)m1)),
                 _mm_and_si128(_mm_and_si128(v1, _mm_cmplt_epi8(v1, z)), _mm_loadu_si128((const __m128i *)(m1 + 16))));
}
#else
static inline int sum8m(const int8_t *d, const uint8_t *m0, const uint8_t *m1) { int s = 0; for (int b = 0; b < 32; b++) s += (int8_t)(d[b] & (int8_t)(m0[b] & m1[b])); return s; }
static inline int sumneg(const int8_t *d, const uint8_t *m1) { int s = 0; for (int b = 0; b < 32; b++) s += m1[b] && d[b] < 0 ? d[b] : 0; return s; }
#endif

// sum of dc over the 2-sample steps of reads j0+1 .. j0+cnt of a group whose first read j0 has phase s
static inline int mask_sum(const dtl4_t *t, int64_t j0, int cnt, int s) {
    if (cnt <= 0) return 0;
    if (cnt > 32) cnt = 32;
    return sum8m(t->dcb + (j0 + 1 - t->b0), t->mb[s], t->cb[cnt]);
}
// the least any path can cost over reads j .. j+cnt-1 (cnt <= 32): the sum of min(dc, 0)
static inline int neg_sum(const dtl4_t *t, int64_t j, int cnt) { return sumneg(t->dcb + (j - t->b0), t->cb[cnt]); }
// cost of read j spanning k native samples (1 .. 3: a long spacing is at most 50 cycles), less its cost at k = 1
static inline int ev_cost(const dtl4_t *t, int64_t j, int k) { const int64_t i = j - t->b0; return k <= 1 ? 0 : k == 2 ? t->dcb[i] : t->dc3b[i]; }
// (level 4, a B unit: the look-ahead over span reads past j0 (whose group of GLB starts at j0, phase s), across the
//  next long spacing as the usual one (34 cycles at j0 + GLB): a B group is only 15 reads, too few to tell alone)
static inline int look_b(const dtl4_t *t, int64_t j0, int span, int s) {
    if (span <= GLB - 1) return mask_sum(t, j0, span, s);
    const int s14 = (s + (GLB - 1) * S24) % T, qn = s14 + 7 * 34;
    return mask_sum(t, j0, GLB - 1, s) + ev_cost(t, j0 + GLB, qn / T) + mask_sum(t, j0 + GLB, span - GLB, qn % T);
}

// (the ids wrap at 2^31, not into the negative ones: those end a hypothesis' past (emit). A plain int32 count of ~160
// nodes a frame went negative after 2^31 nodes, 3293 s live at 16.42 MS/s (2026-12-05): from then on every best path
// ended at once, the timeline gave out no records (16.42 MS/s read, 0 kept, picture 0.00 MS/s) and never came back.
// NPOOL divides 2^31, so the pool's slots run on across the wrap.)
// (node id's slot taken by a newer node: the distance from the count mod 2^31 (a plain t->pn - id went wrong at the wrap))
static inline int nd_gone(const dtl4_t *t, int32_t id) { return ((uint32_t)(t->pn - id) & (uint32_t)INT32_MAX) >= NPOOL; }
static inline int32_t new_node(dtl4_t *t, int32_t parent, int64_t nat, int ph, int64_t j0, int L, int ev, int sh, int bc) {
    const int32_t id = t->pn; t->pn = (t->pn + 1) & INT32_MAX; node_t *n = &t->pool[id & (NPOOL - 1)];
    if (__builtin_expect(t->pn == 0, 0)) fprintf(stderr, "dtl4: the node ids wrapped (2^31 nodes, ~55 minutes at 16.4 MS/s)\n");   // (once in a long while: for the log)
    n->parent = parent; n->nat = nat; n->ph = (int16_t)ph; n->j0 = j0; n->L = (int16_t)L; n->ev = (int16_t)ev; n->sh = (int16_t)sh; n->bc = (int8_t)bc; return id;
}

// keep the best m of h2[0..n) in h (one per phase and next event), costs taken up to read J (inclusive). (The
// threshold first: it keeps the cheapest of each key, so the result is that of the de-duplication first.)
// nv: the candidates there were (those left out cost more than the threshold above one that was kept)
static int prune(dtl4_t *t, int n, int m, int64_t J, int nv) {
    dtl4_work_t *const w_ = dtl4_work_get(); int32_t *const cmp = w_->cmp, *const key = w_->key; static _Thread_local int16_t slot[T * 4];
    hyp_t *src = t->h2; int32_t best = INT32_MAX;
    if (n == 1 && m >= 1) {
        if (src->node == -2) src->node = new_node(t, src->par, src->nat, src->ph, src->j0, src->L, src->ev, src->sh, src->bc);
        t->h2 = t->h; t->h = src; return 1;
    }
    for (int i = 0; i < n; i++) if (src[i].cj < best) best = src[i].cj;
    const int32_t lim = best + t->thr; const int coarse = nv > 24; int k = 0;
    for (int i = 0; i < n; i++) if (src[i].cj <= lim) { if (k != i) src[k] = src[i]; k++; }
    n = k;
    // one per (phase at J, next event): the phase at J identifies the lattice path from here on (many, after a
    // block change: the next event only to 2 bits)
    for (int i = 0; i < n; i++) {
        const hyp_t *q = &src[i]; const int ky = ph_after(q->ph, J - q->j0) * 256 + (int)((q->j0 + q->L - J) & 255);
        cmp[i] = q->cj; key[i] = coarse ? (ky >> 8) * 4 + ((ky >> 1) & 3) : ky;
    }
    if (n <= 32) {
        for (int i = 1; i < n; i++) for (int o = 0; o < i; o++) if (key[o] == key[i] && cmp[o] != INT32_MAX) {
            if (cmp[i] < cmp[o]) cmp[o] = INT32_MAX; else { cmp[i] = INT32_MAX; break; }
        }
    } else {
        for (int i = 0; i < T * 4; i++) slot[i] = -1;
        for (int i = 0; i < n; i++) {
            const int o = slot[key[i]];
            if (o < 0) slot[key[i]] = (int16_t)i;
            else if (cmp[i] < cmp[o]) { cmp[o] = INT32_MAX; slot[key[i]] = (int16_t)i; } else cmp[i] = INT32_MAX;
        }
    }
    k = 0;
    for (int i = 0; i < n; i++) if (cmp[i] != INT32_MAX) { cmp[k] = cmp[i]; if (k != i) src[k] = src[i]; k++; }
    n = k;
    while (n > m) {                                      // drop the worst (n - m is small in the steady state)
        if (n > 4 * m) {                                 // many: a cut by value first (bisection on the cost range)
            int32_t lo = best, hi = lim;
            while (hi - lo > 1) { const int32_t mid = lo + (hi - lo) / 2; int c = 0; for (int i = 0; i < n; i++) c += cmp[i] <= mid; if (c >= m) hi = mid; else lo = mid; }
            k = 0; for (int i = 0; i < n; i++) if (cmp[i] <= hi) { cmp[k] = cmp[i]; src[k] = src[i]; k++; }
            if (k == n) { n = m; break; }
            n = k; continue;
        }
    int w = 0; for (int i = 1; i < n; i++) if (cmp[i] > cmp[w]) w = i;
        cmp[w] = cmp[n - 1]; src[w] = src[n - 1]; n--;
    }
    for (int i = 0; i < n; i++) { hyp_t *q = &src[i]; if (q->node == -2) q->node = new_node(t, q->par, q->nat, q->ph, q->j0, q->L, q->ev, q->sh, q->bc); }
    t->h2 = t->h; t->h = src;                            // (the two arrays change roles)
    return n;
}

// ---------------------------------------------------------------------------------------------------------------
// the frame's evidence: rotation a, local rotation th (median of 7), weight gi, dc = c2 - c1, dc3 = c3 - c1.
// Written as plain passes over flat arrays so the compiler turns each into NEON.
static inline int16_t mn16(int16_t a, int16_t b) { return a < b ? a : b; }
static inline int16_t mx16(int16_t a, int16_t b) { return a < b ? b : a; }
static void ev_angles(const float *restrict fr, const float *restrict fi, float *restrict am, int16_t *restrict an, int n) {
    // amplitude (a weight only): max + 3/8 min of |I|, |Q| (within 7 %)
    for (int i = 0; i <= n; i++) { const float x = fabsf(fr[i]), y = fabsf(fi[i]); am[i] = (x > y ? x : y) + 0.375f * (x > y ? y : x); }
    int i = 0;
#ifdef __aarch64__
    const float32x4_t c1 = vdupq_n_f32(-0.0464964749f), c2 = vdupq_n_f32(0.15931422f), c3 = vdupq_n_f32(-0.327622764f);
    const float32x4_t hpi = vdupq_n_f32(1.57079637f), pi = vdupq_n_f32(3.14159274f), sc = vdupq_n_f32(32768.0f / 3.14159274f), eps = vdupq_n_f32(1e-9f);
    for (; i + 8 <= n; i += 8) {                         // angle of x[i] conj(x[i-1]) in 1/65536 turn
        int32x4_t out[2];
        for (int h = 0; h < 2; h++) {
            const float32x4_t r0 = vld1q_f32(fr + i + 4 * h), r1 = vld1q_f32(fr + i + 4 * h + 1), i0 = vld1q_f32(fi + i + 4 * h), i1 = vld1q_f32(fi + i + 4 * h + 1);
            const float32x4_t re = vfmaq_f32(vmulq_f32(r1, r0), i1, i0), im = vfmsq_f32(vmulq_f32(i1, r0), r1, i0);
            const float32x4_t ax = vabsq_f32(re), ay = vabsq_f32(im), mx = vaddq_f32(vmaxq_f32(ax, ay), eps), mn = vminq_f32(ax, ay);
            float32x4_t rc = vrecpeq_f32(mx); rc = vmulq_f32(rc, vrecpsq_f32(mx, rc)); rc = vmulq_f32(rc, vrecpsq_f32(mx, rc));
            const float32x4_t q = vmulq_f32(mn, rc), q2 = vmulq_f32(q, q);
            float32x4_t r = vfmaq_f32(q, vmulq_f32(q2, q), vfmaq_f32(c3, q2, vfmaq_f32(c2, q2, c1)));
            r = vbslq_f32(vcgtq_f32(ay, ax), vsubq_f32(hpi, r), r);
            r = vbslq_f32(vcltzq_f32(re), vsubq_f32(pi, r), r);
            r = vbslq_f32(vcltzq_f32(im), vnegq_f32(r), r);
            out[h] = vcvtq_s32_f32(vmulq_f32(r, sc));
        }
        vst1q_s16(an + i, vcombine_s16(vmovn_s32(out[0]), vmovn_s32(out[1])));
    }
#endif
    for (; i < n; i++) {
        const float re = fr[i + 1] * fr[i] + fi[i + 1] * fi[i], im = fi[i + 1] * fr[i] - fr[i + 1] * fi[i];
        const float ax = fabsf(re), ay = fabsf(im); const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const float q = mn / (mx + 1e-9f), q2 = q * q;
        float r = ((-0.0464964749f * q2 + 0.15931422f) * q2 - 0.327622764f) * q2 * q + q;   // atan(q), q in 0..1
        r = ay > ax ? 1.57079637f - r : r; r = re < 0 ? 3.14159274f - r : r; r = im < 0 ? -r : r;
        an[i] = (int16_t)(int32_t)(r * (32768.0f / 3.14159274f));
    }
}
static void ev_median(const int16_t *restrict an, int16_t *restrict th, int n) {   // th[i] = median of an[i .. i+6]
    for (int i = 0; i < n; i++) {
        int16_t v0 = an[i], v1 = an[i + 1], v2 = an[i + 2], v3 = an[i + 3], v4 = an[i + 4], v5 = an[i + 5], v6 = an[i + 6], lo;
#define SW(p, q) lo = mn16(p, q); q = mx16(p, q); p = lo;
        SW(v0, v5) SW(v0, v3) SW(v1, v6) SW(v2, v4) SW(v0, v1) SW(v3, v5) SW(v2, v6) SW(v2, v3) SW(v3, v6) SW(v4, v5) SW(v1, v4) SW(v1, v3) SW(v3, v4)
#undef SW
        th[i] = v3;
    }
}
static void ev_costs(const int16_t *restrict a, const int16_t *restrict th, const float *restrict am, float ginv, float ainv,
                     int8_t *restrict dc, int8_t *restrict dc3, uint8_t *restrict dm, int n) {
    for (int i = 0; i < n; i++) {
        const int16_t e1 = (int16_t)(a[i] - th[i]), e2 = (int16_t)(a[i] - 2 * th[i]), e3 = (int16_t)(a[i] - 3 * th[i]);
        const int32_t d1 = e1 < 0 ? -e1 : e1, d2 = e2 < 0 ? -e2 : e2, d3 = e3 < 0 ? -e3 : e3;
        float w = (am[i] < am[i + 1] ? am[i] : am[i + 1]) * ainv; w = w < 0.05f ? 0.05f : w; w = w > 1.5f ? 1.5f : w;
        const int32_t g = (int32_t)(w * ginv);
        int32_t r1 = (int32_t)(((uint32_t)d1 * (uint32_t)g) >> 16), r2 = (int32_t)(((uint32_t)d2 * (uint32_t)g) >> 16), r3 = (int32_t)(((uint32_t)d3 * (uint32_t)g) >> 16);
        r1 = r1 > CAPQ ? CAPQ : r1; r2 = r2 > CAPQ ? CAPQ : r2; r3 = r3 > CAPQ ? CAPQ : r3;
        dc[i] = (int8_t)((r2 * r2 - r1 * r1) >> 5); dc3[i] = (int8_t)((r3 * r3 - r1 * r1) >> 5);
        const int32_t m = (d1 < d2 ? d1 : d2) >> 7; dm[i] = (uint8_t)(m > 63 ? 63 : m);
    }
}
struct dtl4_ev { double dci, dcq, amp, sig; int warm; uint16_t xp; int mode, noang; };   // running DC, mean amplitude, rotation noise (1/65536 turn), the read before
static void evidence(dtl4_ev_t *e, const uint16_t *s, int n, dtl4_evf_t *f) {
    dtl4_work_t *const w_ = dtl4_work_get(); float *const fr = w_->fr, *const fi = w_->fi, *const am = w_->am;
    int16_t *const an = w_->an, *const th = w_->th; uint8_t *const dm = w_->dm;
    int8_t *restrict dc = f->dc + HB, *restrict dc3 = f->dc3 + HB;
    const uint8_t *restrict b = (const uint8_t *)s;
    int32_t si_ = 0, sq_ = 0;
    for (int i = 0; i < n; i++) { si_ += (int8_t)b[2 * i]; sq_ += (int8_t)b[2 * i + 1]; }
    const double si = (double)si_ / n, sq = (double)sq_ / n;
    if (!e->warm) { e->dci = si; e->dcq = sq; } else { e->dci += 0.25 * (si - e->dci); e->dcq += 0.25 * (sq - e->dcq); }
    const float di = (float)e->dci, dq = (float)e->dcq;
    const uint16_t xp = e->xp;                            // the read before the frame (for the first rotation)
    fr[0] = (float)(int8_t)(xp & 0xff) - di; fi[0] = (float)(int8_t)(xp >> 8) - dq;
    const float ginv = (float)(1048576.0 / (e->sig > 262 ? e->sig : 262)), ainv = (float)(1.0 / (e->amp + 1e-9));   // (the frame before's)
    uint32_t hist[64]; memset(hist, 0, sizeof hist);
    float sa_ = 0;
    // in pieces that stay in the first-level cache; the median and the costs run 3 reads behind the angles
    for (int s0 = 0; s0 < n; s0 += 512) {
        const int e0 = s0 + 512 < n ? s0 + 512 : n, c = e0 - s0;
        { float *restrict pr = fr + 1 + s0, *restrict pi = fi + 1 + s0; const uint8_t *restrict bb = b + 2 * s0;
          for (int i = 0; i < c; i++) { pr[i] = (float)(int8_t)bb[2 * i] - di; pi[i] = (float)(int8_t)bb[2 * i + 1] - dq; } }
        ev_angles(fr + s0, fi + s0, am + s0, an + 3 + s0, c);
        for (int i = s0; i < e0; i++) sa_ += am[i + 1];
        if (!s0) an[0] = an[1] = an[2] = an[3];
        if (e0 == n) an[n + 3] = an[n + 4] = an[n + 5] = an[n + 2];
        const int a0 = s0 ? s0 - 3 : 0, a1 = e0 == n ? n : e0 - 3;
        ev_median(an + a0, th + a0, a1 - a0);
        ev_costs(an + 3 + a0, th + a0, am + a0, ginv, ainv, dc + a0, dc3 + a0, dm + a0, a1 - a0);
        for (int i = a0; i < a1; i += 4) hist[dm[i]]++;
    }
    const double sa = (double)sa_ / n;
    if (!e->warm) e->amp = sa; else e->amp += 0.25 * (sa - e->amp);
    f->x = s; f->has_ang = !e->noang; if (!e->noang) memcpy(f->ang, an + 3, 2 * (size_t)n);
    // the noise for the next frame: 1.4826 x the median of the distance to the nearer of k = 1, 2 (every 4th read)
    const uint32_t nhh = (uint32_t)((n + 3) / 4);
    uint32_t acc = 0; int bb = 0; for (; bb < 63; bb++) { acc += hist[bb]; if (acc * 2 >= nhh) break; }
    const uint32_t before = acc - hist[bb]; const double med = (bb + (hist[bb] ? ((double)nhh / 2 - before) / hist[bb] : 0.5)) * 128.0;
    const double sg = 1.4826 * med;
    if (!e->warm) e->sig = sg; else e->sig += 0.25 * (sg - e->sig);
}
// ---- the evidence in integers (the old one above: DTL4_EVOLD=1, for comparison; DTL4_EVSCALAR=1: no NEON)
// A read's I / Q less the DC in 1/4 LSB (int16); the product x_i conj(x_i-1) in int32; its angle in float:
// atan2 from v = (|X| - |Y|) / (|X| + |Y|) (one reciprocal step), atan(v) to 1e-4 turn, the quadrant by copying
// signs. The weight from the amplitudes (max + 3/8 min, int16) of the read and the one before, as before, in a
// fixed-point gain gh = g / 2 so that r = (2 d gh) >> 16 (a saturating doubling multiply-high).
#define AT1 10381.9652f                              // atan(v) ~ v (a1 + a3 v^2 + a5 v^4), 1/65536 turn
#define AT3 (-3011.1773f)
#define AT5 827.565931f
typedef struct { int16_t px, py, pam; int16_t dI, dQ, lo, hi, sh, F; uint32_t asum; } evq_t;
static inline int16_t ang_s(int32_t re, int32_t im) {
    const float X = (float)re, Y = (float)im, ax = fabsf(X), ay = fabsf(Y);
    float den = ax + ay; den = den < 0.5f ? 0.5f : den;
    const float v = (ax - ay) / den, v2 = v * v;
    const float p = AT1 + v2 * (AT3 + v2 * AT5), ps = 8192.0f + v * p;
    const float ph = 16384.0f - (re < 0 ? -ps : ps);
    return (int16_t)(int32_t)(im < 0 ? -ph : ph);
}
static inline int16_t am_s(int16_t x, int16_t y) {
    const int16_t ax = (int16_t)(x < 0 ? -x : x), ay = (int16_t)(y < 0 ? -y : y), mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    return (int16_t)(mx + (mn >> 2) + (mn >> 3));
}
// (written as flat passes over arrays, so that the compiler can vectorise them where there is no NEON code)
static void evA_s(evq_t *q, const uint16_t *restrict s, int c, int16_t *restrict an, int16_t *restrict gh) {
    int16_t xs[513], ys[513], ams[513];                  // [0]: the read before
    if (c > 512) { evA_s(q, s, 512, an, gh); evA_s(q, s + 512, c - 512, an + 512, gh + 512); return; }
    xs[0] = q->px; ys[0] = q->py; ams[0] = q->pam;
    const int16_t dI = q->dI, dQ = q->dQ, lo = q->lo, hi = q->hi, sh = q->sh; const int32_t F2 = 2 * q->F;
    for (int i = 0; i < c; i++) { xs[i + 1] = (int16_t)(4 * (int8_t)(s[i] & 0xff) - dI); ys[i + 1] = (int16_t)(4 * (int8_t)(s[i] >> 8) - dQ); }
    for (int i = 0; i < c; i++) an[i] = ang_s((int32_t)xs[i + 1] * xs[i] + (int32_t)ys[i + 1] * ys[i], (int32_t)ys[i + 1] * xs[i] - (int32_t)xs[i + 1] * ys[i]);
    for (int i = 0; i < c; i++) ams[i + 1] = am_s(xs[i + 1], ys[i + 1]);
    uint32_t asum = 0;
    for (int i = 0; i < c; i++) {
        int16_t wc = ams[i + 1] < ams[i] ? ams[i + 1] : ams[i]; wc = wc < lo ? lo : wc > hi ? hi : wc;
        gh[i] = (int16_t)(((int32_t)(int16_t)(wc << sh) * F2) >> 16); asum += (uint16_t)ams[i + 1];
    }
    q->px = xs[c]; q->py = ys[c]; q->pam = ams[c]; q->asum += asum;
}
// th = median of an[i .. i+6], a = an[i+3]: dc, dc3, dm
static void evB_s(const int16_t *restrict an, const int16_t *restrict gh, int8_t *restrict dc, int8_t *restrict dc3, uint8_t *restrict dm, int n) {
    for (int i = 0; i < n; i++) {
        int16_t v0 = an[i], v1 = an[i + 1], v2 = an[i + 2], v3 = an[i + 3], v4 = an[i + 4], v5 = an[i + 5], v6 = an[i + 6], lo;
#define SW(p, q) lo = mn16(p, q); q = mx16(p, q); p = lo;
        SW(v0, v5) SW(v0, v3) SW(v1, v6) SW(v2, v4) SW(v0, v1) SW(v3, v5) SW(v2, v6) SW(v2, v3) SW(v3, v6) SW(v4, v5) SW(v1, v4) SW(v1, v3) SW(v3, v4)
#undef SW
        const int16_t a = an[i + 3], th = v3; const int32_t g = gh[i];
        const int16_t e1 = (int16_t)(a - th), e2 = (int16_t)(a - 2 * th), e3 = (int16_t)(a - 3 * th);
        const int32_t d1 = e1 == INT16_MIN ? 32767 : e1 < 0 ? -e1 : e1, d2 = e2 == INT16_MIN ? 32767 : e2 < 0 ? -e2 : e2, d3 = e3 == INT16_MIN ? 32767 : e3 < 0 ? -e3 : e3;
        int32_t r1 = (d1 * g) >> 15, r2 = (d2 * g) >> 15, r3 = (d3 * g) >> 15;
        r1 = r1 > CAPQ ? CAPQ : r1; r2 = r2 > CAPQ ? CAPQ : r2; r3 = r3 > CAPQ ? CAPQ : r3;
        dc[i] = (int8_t)((r2 * r2 - r1 * r1) >> 5); dc3[i] = (int8_t)((r3 * r3 - r1 * r1) >> 5);
        const int32_t m = (d1 < d2 ? d1 : d2) >> 7; dm[i] = (uint8_t)(m > 63 ? 63 : m);
    }
}
#ifdef __aarch64__
#ifndef UH
#define UH 2
#endif
#define FOR_U for (int u = 0; u < UH; u++)
#define SCHED __attribute__((optimize("schedule-insns")))   // (in-order core: the vector chains interleaved before register allocation)
static inline int32x4_t ang_v(int32x4_t re, int32x4_t im) {
    const float32x4_t X = vcvtq_f32_s32(re), Y = vcvtq_f32_s32(im), ax = vabsq_f32(X), ay = vabsq_f32(Y);
    const float32x4_t den = vmaxq_f32(vaddq_f32(ax, ay), vdupq_n_f32(0.5f));
    float32x4_t rc = vrecpeq_f32(den); rc = vmulq_f32(rc, vrecpsq_f32(den, rc));
    const float32x4_t v = vmulq_f32(vsubq_f32(ax, ay), rc), v2 = vmulq_f32(v, v);
    const float32x4_t p = vfmaq_f32(vdupq_n_f32(AT1), v2, vfmaq_f32(vdupq_n_f32(AT3), v2, vdupq_n_f32(AT5)));
    const float32x4_t ps = vfmaq_f32(vdupq_n_f32(8192.0f), v, p);
    const uint32x4_t sg = vdupq_n_u32(0x80000000u);
    const float32x4_t ph = vsubq_f32(vdupq_n_f32(16384.0f), vbslq_f32(sg, X, ps));
    return vcvtq_s32_f32(vbslq_f32(sg, Y, ph));
}
SCHED static void evA_v(evq_t *q, const uint16_t *restrict s, int c, int16_t *restrict an, int16_t *restrict gh) {
    int i = 0;
    if (c >= 8) {
        int16x8_t xp = vdupq_n_s16(q->px), yp = vdupq_n_s16(q->py), amp = vdupq_n_s16(q->pam);
        const int16x8_t dI = vdupq_n_s16(q->dI), dQ = vdupq_n_s16(q->dQ), lo = vdupq_n_s16(q->lo), hi = vdupq_n_s16(q->hi), sh = vdupq_n_s16(q->sh), F = vdupq_n_s16(q->F);
        uint32x4_t acc = vdupq_n_u32(0);
#pragma GCC unroll 2
        for (; i + 8 <= c; i += 8) {
            const int8x8x2_t v = vld2_s8((const int8_t *)(s + i));
            const int16x8_t x = vsubq_s16(vshll_n_s8(v.val[0], 2), dI), y = vsubq_s16(vshll_n_s8(v.val[1], 2), dQ);
            const int16x8_t x0 = vextq_s16(xp, x, 7), y0 = vextq_s16(yp, y, 7);
            const int32x4_t rl = vmlal_s16(vmull_s16(vget_low_s16(x), vget_low_s16(x0)), vget_low_s16(y), vget_low_s16(y0));
            const int32x4_t rh = vmlal_high_s16(vmull_high_s16(x, x0), y, y0);
            const int32x4_t il = vmlsl_s16(vmull_s16(vget_low_s16(y), vget_low_s16(x0)), vget_low_s16(x), vget_low_s16(y0));
            const int32x4_t ih = vmlsl_high_s16(vmull_high_s16(y, x0), x, y0);
            vst1q_s16(an + i, vuzp1q_s16(vreinterpretq_s16_s32(ang_v(rl, il)), vreinterpretq_s16_s32(ang_v(rh, ih))));
            const int16x8_t ax = vabsq_s16(x), ay = vabsq_s16(y), mx = vmaxq_s16(ax, ay), mn = vminq_s16(ax, ay);
            const int16x8_t am = vsraq_n_s16(vsraq_n_s16(mx, mn, 2), mn, 3);
            const int16x8_t wm = vminq_s16(am, vextq_s16(amp, am, 7));
            vst1q_s16(gh + i, vqdmulhq_s16(vshlq_s16(vminq_s16(vmaxq_s16(wm, lo), hi), sh), F));
            acc = vpadalq_u16(acc, vreinterpretq_u16_s16(am));
            xp = x; yp = y; amp = am;
        }
        q->px = vgetq_lane_s16(xp, 7); q->py = vgetq_lane_s16(yp, 7); q->pam = vgetq_lane_s16(amp, 7); q->asum += vaddvq_u32(acc);
    }
    if (i < c) evA_s(q, s + i, c - i, an + i, gh + i);
}
// the same with the products and the arctangent in half precision (8 lanes): the angle to about 1e-4 turn.
// UH blocks of 8 reads at a time, written step by step across the blocks: the A55 issues in order, and each block
// is one long chain of 4-cycle operations.
#ifndef __ARM_FEATURE_FP16_VECTOR_ARITHMETIC   // a Cortex-A53 (the P1) has no half precision
#define evA_h evA_v
#else
SCHED static void evA_h(evq_t *q, const uint16_t *restrict s, int c, int16_t *restrict an, int16_t *restrict gh) {
    int i = 0;
    if (c >= 8 * UH) {
        const int16x8_t dI = vdupq_n_s16(q->dI), dQ = vdupq_n_s16(q->dQ), lo = vdupq_n_s16(q->lo), hi = vdupq_n_s16(q->hi), sh = vdupq_n_s16(q->sh), F = vdupq_n_s16(q->F);
        const float16x8_t eps = vdupq_n_f16(1.0f / 2048), a1 = vdupq_n_f16(AT1), a3 = vdupq_n_f16(AT3), a5 = vdupq_n_f16(AT5), c8 = vdupq_n_f16(8192.0f), c16 = vdupq_n_f16(16384.0f);
        const uint16x8_t sg = vdupq_n_u16(0x8000u);
        float16x8_t xp = vcvtq_n_f16_s16(vdupq_n_s16(q->px), 5), yp = vcvtq_n_f16_s16(vdupq_n_s16(q->py), 5); int16x8_t amp = vdupq_n_s16(q->pam);
        int16x8_t x[UH], y[UH], am[UH]; float16x8_t xh[UH], yh[UH], X[UH], Y[UH], t0[UH], t1[UH], t2[UH], v[UH];
        uint32x4_t acc = vdupq_n_u32(0);
        for (; i + 8 * UH <= c; i += 8 * UH) {
            FOR_U { const int8x8x2_t w = vld2_s8((const int8_t *)(s + i + 8 * u)); x[u] = vsubq_s16(vshll_n_s8(w.val[0], 2), dI); y[u] = vsubq_s16(vshll_n_s8(w.val[1], 2), dQ); }
            FOR_U { xh[u] = vcvtq_n_f16_s16(x[u], 5); yh[u] = vcvtq_n_f16_s16(y[u], 5); }   // (1/32: the products stay under 2048)
            FOR_U { t0[u] = vextq_f16(u ? xh[u - 1] : xp, xh[u], 7); t1[u] = vextq_f16(u ? yh[u - 1] : yp, yh[u], 7); }
            FOR_U { X[u] = vmulq_f16(xh[u], t0[u]); Y[u] = vmulq_f16(yh[u], t0[u]); }
            FOR_U { X[u] = vfmaq_f16(X[u], yh[u], t1[u]); Y[u] = vfmsq_f16(Y[u], xh[u], t1[u]); }
            FOR_U { t0[u] = vabsq_f16(X[u]); t1[u] = vabsq_f16(Y[u]); }
            FOR_U { t2[u] = vaddq_f16(t0[u], t1[u]); v[u] = vsubq_f16(t0[u], t1[u]); }
            FOR_U { t2[u] = vmaxq_f16(t2[u], eps); }
            FOR_U { t0[u] = vrecpeq_f16(t2[u]); }
            FOR_U { t1[u] = vrecpsq_f16(t2[u], t0[u]); }
            FOR_U { t0[u] = vmulq_f16(t0[u], t1[u]); }
            FOR_U { v[u] = vmulq_f16(v[u], t0[u]); }                                  // v = (|X| - |Y|) / (|X| + |Y|)
            FOR_U { t2[u] = vmulq_f16(v[u], v[u]); }
            FOR_U { t1[u] = vfmaq_f16(a3, t2[u], a5); }
            FOR_U { t1[u] = vfmaq_f16(a1, t2[u], t1[u]); }
            FOR_U { t1[u] = vfmaq_f16(c8, v[u], t1[u]); }                              // 1/4 turn less the angle of (|X|, |Y|)
            FOR_U { t1[u] = vsubq_f16(c16, vbslq_f16(sg, X[u], t1[u])); }
            FOR_U { vst1q_s16(an + i + 8 * u, vcvtq_s16_f16(vbslq_f16(sg, Y[u], t1[u]))); }
            FOR_U { const int16x8_t ax = vabsq_s16(x[u]), ay = vabsq_s16(y[u]), mn = vminq_s16(ax, ay); am[u] = vsraq_n_s16(vsraq_n_s16(vmaxq_s16(ax, ay), mn, 2), mn, 3); }
            FOR_U { const int16x8_t wm = vminq_s16(am[u], vextq_s16(u ? am[u - 1] : amp, am[u], 7));
                    vst1q_s16(gh + i + 8 * u, vqdmulhq_s16(vshlq_s16(vminq_s16(vmaxq_s16(wm, lo), hi), sh), F)); acc = vpadalq_u16(acc, vreinterpretq_u16_s16(am[u])); }
            xp = xh[UH - 1]; yp = yh[UH - 1]; amp = am[UH - 1];
        }
        q->px = vgetq_lane_s16(x[UH - 1], 7); q->py = vgetq_lane_s16(y[UH - 1], 7); q->pam = vgetq_lane_s16(amp, 7); q->asum += vaddvq_u32(acc);
    }
    if (i < c) evA_s(q, s + i, c - i, an + i, gh + i);
}
#endif
SCHED static void evB_v(const int16_t *restrict an, const int16_t *restrict gh, int8_t *restrict dc, int8_t *restrict dc3, uint8_t *restrict dm, int n) {
    int i = 0;
    const int16x8_t cap = vdupq_n_s16(CAPQ), c63 = vdupq_n_s16(63);
    int16x8_t v0[UH], v1[UH], v2[UH], v3[UH], v4[UH], v5[UH], v6[UH], a[UH], lo[UH], d1[UH], d2[UH], d3[UH], r1[UH], r2[UH], r3[UH];
    for (; i + 8 * UH <= n; i += 8 * UH) {
        FOR_U { const int16_t *p = an + i + 8 * u; v0[u] = vld1q_s16(p); v1[u] = vld1q_s16(p + 1); v2[u] = vld1q_s16(p + 2); v3[u] = vld1q_s16(p + 3); v4[u] = vld1q_s16(p + 4); v5[u] = vld1q_s16(p + 5); v6[u] = vld1q_s16(p + 6); a[u] = v3[u]; }
#define SW(p, q) FOR_U { lo[u] = vminq_s16(p[u], q[u]); q[u] = vmaxq_s16(p[u], q[u]); p[u] = lo[u]; }
        SW(v0, v5) SW(v0, v3) SW(v1, v6) SW(v2, v4) SW(v0, v1) SW(v3, v5) SW(v2, v6) SW(v2, v3) SW(v3, v6) SW(v4, v5) SW(v1, v4) SW(v1, v3) SW(v3, v4)
#undef SW
        FOR_U { const int16x8_t th2 = vaddq_s16(v3[u], v3[u]); d1[u] = vqabsq_s16(vsubq_s16(a[u], v3[u])); d2[u] = vqabsq_s16(vsubq_s16(a[u], th2)); d3[u] = vqabsq_s16(vsubq_s16(a[u], vaddq_s16(th2, v3[u]))); }
        FOR_U { const int16x8_t g = vld1q_s16(gh + i + 8 * u); r1[u] = vqdmulhq_s16(d1[u], g); r2[u] = vqdmulhq_s16(d2[u], g); r3[u] = vqdmulhq_s16(d3[u], g); }
        FOR_U { r1[u] = vminq_s16(r1[u], cap); r2[u] = vminq_s16(r2[u], cap); r3[u] = vminq_s16(r3[u], cap); }
        FOR_U { r2[u] = vmlsq_s16(vmulq_s16(r2[u], r2[u]), r1[u], r1[u]); r3[u] = vmlsq_s16(vmulq_s16(r3[u], r3[u]), r1[u], r1[u]); }
        FOR_U { vst1_s8(dc + i + 8 * u, vshrn_n_s16(r2[u], 5)); vst1_s8(dc3 + i + 8 * u, vshrn_n_s16(r3[u], 5));
                vst1_u8(dm + i + 8 * u, vmovn_u16(vreinterpretq_u16_s16(vminq_s16(vshrq_n_s16(vminq_s16(d1[u], d2[u]), 7), c63)))); }
    }
    if (i < n) evB_s(an + i, gh + i, dc + i, dc3 + i, dm + i, n - i);
}
static void dc_sums(const uint16_t *s, int n, int32_t *si, int32_t *sq) {
    int i = 0; int32x4_t aI = vdupq_n_s32(0), aQ = vdupq_n_s32(0);
    for (; i + 16 <= n; i += 16) { const int8x16x2_t v = vld2q_s8((const int8_t *)(s + i)); aI = vpadalq_s16(aI, vpaddlq_s8(v.val[0])); aQ = vpadalq_s16(aQ, vpaddlq_s8(v.val[1])); }
    int32_t I = vaddvq_s32(aI), Q = vaddvq_s32(aQ);
    for (; i < n; i++) { I += (int8_t)(s[i] & 0xff); Q += (int8_t)(s[i] >> 8); }
    *si = I; *sq = Q;
}
#else
static void dc_sums(const uint16_t *s, int n, int32_t *si, int32_t *sq) {
    const uint8_t *b = (const uint8_t *)s; int32_t I = 0, Q = 0;
    for (int i = 0; i < n; i++) { I += (int8_t)b[2 * i]; Q += (int8_t)b[2 * i + 1]; }
    *si = I; *sq = Q;
}
#endif
static void evidence2(dtl4_ev_t *e, const uint16_t *s, int n, dtl4_evf_t *f, int vec) {
    dtl4_work_t *const w_ = dtl4_work_get(); int16_t *const an = w_->an, *const gh = w_->th; uint8_t *const dm = w_->dm;
    (void)vec;
    int32_t si_, sq_; dc_sums(s, n, &si_, &sq_);
    const double si = (double)si_ / n, sq = (double)sq_ / n;
    if (!e->warm) { e->dci = si; e->dcq = sq; } else { e->dci += 0.25 * (si - e->dci); e->dcq += 0.25 * (sq - e->dcq); }
    evq_t q; q.dI = (int16_t)lrint(4 * e->dci); q.dQ = (int16_t)lrint(4 * e->dcq); q.asum = 0;
    {   // the gain (the frame before's noise and amplitude): g = clamp(w, 0.05 amp, 1.5 amp) / amp * 2^20 / sigma
        const double ginv = 1048576.0 / (e->sig > 262 ? e->sig : 262), amp = e->amp > 1e-3 ? e->amp : 1e-3;
        int hi = (int)(1.5 * amp), lo = (int)(0.05 * amp); if (hi < 1) hi = 1; if (hi > 16383) hi = 16383; if (lo > hi) lo = hi;
        int sh = 0; while (sh < 14 && (hi << (sh + 1)) <= 32767) sh++;
        double F = ginv / (2 * amp) * (double)(1 << (15 - sh)); F = F > 32767 ? 32767 : F < 1 ? 1 : F;
        q.lo = (int16_t)lo; q.hi = (int16_t)hi; q.sh = (int16_t)sh; q.F = (int16_t)lrint(F);
    }
    q.px = (int16_t)(4 * (int8_t)(e->xp & 0xff) - q.dI); q.py = (int16_t)(4 * (int8_t)(e->xp >> 8) - q.dQ); q.pam = am_s(q.px, q.py);
    uint32_t hist[64]; memset(hist, 0, sizeof hist);
    int8_t *restrict dc = f->dc + HB, *restrict dc3 = f->dc3 + HB;
    // in pieces that stay in the first-level cache; the median and the costs run 3 reads behind the angles
    for (int s0 = 0; s0 < n; s0 += 512) {
        const int e0 = s0 + 512 < n ? s0 + 512 : n, c = e0 - s0;
#ifdef __aarch64__
        if (vec == 1) evA_h(&q, s + s0, c, an + 3 + s0, gh + s0); else if (vec == 2) evA_v(&q, s + s0, c, an + 3 + s0, gh + s0); else
#endif
        evA_s(&q, s + s0, c, an + 3 + s0, gh + s0);
        if (!s0) an[0] = an[1] = an[2] = an[3];
        if (e0 == n) an[n + 3] = an[n + 4] = an[n + 5] = an[n + 2];
        const int a0 = s0 ? s0 - 3 : 0, a1 = e0 == n ? n : e0 - 3;
#ifdef __aarch64__
        if (vec) evB_v(an + a0, gh + a0, dc + a0, dc3 + a0, dm + a0, a1 - a0); else
#endif
        evB_s(an + a0, gh + a0, dc + a0, dc3 + a0, dm + a0, a1 - a0);
        for (int i = a0; i < a1; i += 4) hist[dm[i]]++;
    }
    const double sa = (double)q.asum / n;
    if (!e->warm) e->amp = sa; else e->amp += 0.25 * (sa - e->amp);
    f->x = s; f->has_ang = !e->noang; if (!e->noang) memcpy(f->ang, an + 3, 2 * (size_t)n);
    // the noise for the next frame: 1.4826 x the median of the distance to the nearer of k = 1, 2 (every 4th read)
    const uint32_t nhh = (uint32_t)((n + 3) / 4);
    uint32_t acc = 0; int bb = 0; for (; bb < 63; bb++) { acc += hist[bb]; if (acc * 2 >= nhh) break; }
    const uint32_t before = acc - hist[bb]; const double med = (bb + (hist[bb] ? ((double)nhh / 2 - before) / hist[bb] : 0.5)) * 128.0;
    const double sg = 1.4826 * med;
    if (!e->warm) e->sig = sg; else e->sig += 0.25 * (sg - e->sig);
}
static int ev_mode(void) {                         // (for comparisons: the old float evidence, no NEON, NEON in single precision)
    const char *v = getenv("DTL4_EVOLD"); if (v && atoi(v)) return 1;
    v = getenv("DTL4_EVSCALAR"); if (v && atoi(v)) return 2;
    v = getenv("DTL4_EVF32"); return v && atoi(v) ? 3 : 0;
}
dtl4_ev_t *dtl4_ev_new(void) { dtl4_ev_t *e = calloc(1, sizeof(dtl4_ev_t)); if (e) e->mode = ev_mode(); return e; }
void dtl4_ev_angles(dtl4_ev_t *e, int on) { e->noang = !on; }
void dtl4_ev_free(dtl4_ev_t *e) { free(e); }
void dtl4_ev_reset(dtl4_ev_t *e) { const int m = e->mode; memset(e, 0, sizeof *e); e->mode = m; }
void dtl4_evidence(dtl4_ev_t *e, const dtl_in_t *in, dtl4_evf_t *f) {
    f->mcycle = in->mcycle; f->items = in->items;
    f->first = in->first; f->k = in->k; f->flags = in->flags; f->level = in->level; f->chain = in->chain; f->mode = in->mode; f->guard = in->guard;
    f->nu = in->nu; f->u0n = in->u0n; f->ub[0] = in->ub[0]; f->ub[1] = in->ub[1]; f->probes = in->probes;
    f->nx_ok = in->nx_ok; f->nx_b = in->nx_b; f->nx_j = in->nx_j; f->nx_mc = in->nx_mc;
    f->nst = in->nst < DTL_NST ? in->nst : DTL_NST; for (int i = 0; i < f->nst; i++) { f->st_j[i] = in->st_j[i]; f->st_mc[i] = in->st_mc[i]; }
    if (in->sg && in->sg->n > 0) f->sg = *in->sg; else f->sg.n = 0;
    const int n = (int)in->k;
    if (n < 64 || n > EVN || (in->flags & 4)) { f->k = 0; return; }
    for (int pass = e->warm; pass < 2; pass++) {      // first frame: the noise and DC from itself, then again
        if (e->mode == 1) evidence(e, in->s, n, f); else evidence2(e, in->s, n, f, e->mode == 0 ? 1 : e->mode == 3 ? 2 : 0);
    }
    e->warm = 1; e->xp = in->s[n - 1]; f->sig = e->sig;
}

// ---------------------------------------------------------------------------------------------------------------
// the reads j .. j+cnt-1 into dst
static void xcopy(const dtl4_t *t, uint16_t *dst, int16_t *dang, int64_t j, int cnt) {
    if (j < t->xg0) {
        const int c1 = (int)(t->xg0 - j) < cnt ? (int)(t->xg0 - j) : cnt;
        for (int r = 0; r < c1; ) {                      // (from the ring: one or two pieces)
            const int i = (int)(j & (XR - 1)), c = XR - i < c1 - r ? XR - i : c1 - r;
            memcpy(dst + r, t->xt + i, 2 * (size_t)c); if (t->angles && t->af) memcpy(dang + r, t->at + i, 2 * (size_t)c); r += c; j += c;
        }
        dst += c1; dang += c1; cnt -= c1;
    }
    if (cnt > 0) { memcpy(dst, t->xf + (j - t->xg0), 2 * (size_t)cnt); if (t->angles && t->af) memcpy(dang, t->af + (j - t->xg0), 2 * (size_t)cnt); }
}
// the reads up to jend (not included) out, along the best hypothesis' past
static int emit(dtl4_t *t, int64_t jend, dtl4_out_t *o, uint16_t *xo, int xcap) {
    const int64_t gend = t->g0; const int nh = t->nh; o->n = 0; o->nat0 = o->src0 = 0; o->xp = o->x;
    if (!nh) return 0;
    // ---- the best hypothesis and its past: this frame's groups
    int bi = 0; int32_t bc = INT32_MAX;
    for (int i = 0; i < nh; i++) {
        const hyp_t *p = &t->h[i]; const int cnt = (int)(gend - 1 - p->j0);
        const int c = p->cost + (cnt > 0 ? mask_sum(t, p->j0, cnt, p->ph) : 0);
        if (c < bc) { bc = c; bi = i; }
    }
    int32_t *const chain = dtl4_work_get()->chain; int nc = 0;
    for (int32_t id = t->h[bi].node; id >= 0 && nc < 1024; ) {
        const node_t *nd = &t->pool[id & (NPOOL - 1)];
        if (nd_gone(t, id)) break;   // (the slot taken by a newer node; ids mod 2^31)
        chain[nc++] = id; if (nd->j0 <= t->ej) break;
        id = nd->parent;
    }
    int64_t prev = t->last_nat, j1 = 0; int have = t->have; int m = 0;
    for (int ci = nc - 1; ci >= 0; ci--) {
        const node_t *nd = &t->pool[chain[ci] & (NPOOL - 1)];
        int64_t jn = ci > 0 ? t->pool[chain[ci - 1] & (NPOOL - 1)].j0 : gend;
        if (jn > jend) jn = jend;
        int64_t ja = nd->j0 > t->ej ? nd->j0 : t->ej;
        if (ci == nc - 1 && ja > t->ej) t->ej = ja;      // (history lost: skip)
        if (nd->ev && nd->j0 >= t->ej && nd->j0 < jend) {
            const int bc_ = nd->bc;
            t->st.groups += !bc_;
            if (t->dbg == 7 && !bc_ && (nd->ev == 48 || nd->ev == 50)) fprintf(stderr, "b48 %lld %d\n", (long long)(t->src0 + nd->j0), nd->ev);
            if (bc_) { const int gi_ = (nd->ev - 92) / 2; if (gi_ >= 0 && gi_ < 40) t->st.gaph[gi_]++; if (nd->sh) t->st.shifts++; }
            if (bc_) { if (nd->ev == 96) t->st.gap96++; else if (nd->ev >= 104 && nd->ev <= 114) t->st.gap104++; else t->st.gap_other++; }
            else { for (int z = 0; z < 4; z++) if (nd->ev == SZ_CY[z]) t->st.size[z]++; if (nd->ev == 48) t->st.size[4]++; }
            if (nd->sh == 28) t->st.g28++;
        }
        if (ja >= jn) continue;
        const int64_t k0 = ja - nd->j0; int64_t natj = nd->nat; int phj = nd->ph; ADV(natj, phj, (uint64_t)S24 * (uint64_t)k0);
        if (m + (jn - ja) > DTL_MAXOUT) jn = ja + (DTL_MAXOUT - m);
        {   // the group's first read here: checked against the read before; the rest follow from the phase
            int64_t nat = natj; int conf = 255;
            if (ja == nd->j0 && nd->bc) conf = nd->ev ? 200 : 0;
            if (have && nat <= prev) { natj = nat = prev + 1; if (conf > 64) conf = 64; t->st.back++; }
            const int64_t gp = have ? nat - prev - 1 : 0;
            if (gp > 255) conf = 0;                      // (a step the record cannot hold: only at a cold start)
            if (!m) { o->nat0 = nat; o->src0 = t->src0 + ja; j1 = ja; }
            o->gap[m] = (uint8_t)(gp > 255 ? 255 : gp); o->conf[m] = (uint8_t)conf; m++;
            have = 1;
        }
        const int c = (int)(jn - ja - 1);
        if (c > 0) {
            // (sixteen bytes at a time, no library calls: up to 15 written past the group, which the next one overwrites;
            // G's rows have room for the reads past k0 + c <= 32)
            const int fit = m + c + 16 <= DTL_MAXOUT;
            if (fit) for (int b = 0; b < c; b += 16) __builtin_memset(o->conf + m + b, 255, 16); else memset(o->conf + m, 255, (size_t)c);
            if (k0 + c <= 32) {                          // (always but where history was lost)
                const uint8_t *E = t->E[nd->ph] + k0;
                if (fit) for (int b = 0; b < c; b += 16) __builtin_memcpy(o->gap + m + b, t->G[nd->ph] + k0 + 1 + b, 16);
                else memcpy(o->gap + m, t->G[nd->ph] + k0 + 1, (size_t)c);
                natj += E[c] - E[0];
            } else {
                for (int i = 0; i < c; i++) {
                    const int two = phj >= T - 43; phj += two ? 43 - T : 43; natj += 1 + two;
                    o->gap[m + i] = (uint8_t)two;
                }
            }
            m += c;
        }
        prev = natj;
    }
    if (m) { uint16_t *xd = xo && m <= xcap ? xo : o->x; xcopy(t, xd, o->ang, j1, m); o->xp = xd; }   // (the records are consecutive reads)
    if (jend > t->ej) t->ej = jend;
    t->last_nat = prev; t->have = have; o->n = m;
    return m;
}

int dtl4_push(dtl4_t *t, const dtl_in_t *in, dtl4_out_t *o) {
    const double c0 = t->timing ? cpu_ns() : 0;
    dtl4_evidence(t->ev, in, t->evf);
    if (t->timing) t->st.ns_ev += cpu_ns() - c0;
    return dtl4_push_ev(t, t->evf, o);
}
#ifdef DMAW_PROF_SPLIT
extern double ardsp_dma_prof[32]; extern const char *ardsp_dma_prof_name[32];
static double sp_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e6 + (double)t.tv_nsec / 1e3; }
#ifdef DMAW_PMU
extern int ardsp_pmu_read(uint64_t *v); extern double ardsp_dma_pmu[32][5];
#define SPLIT_PMU(k) do { uint64_t v_[5]; if (ardsp_pmu_read(v_)) { for (int i_ = 0; i_ < 5; i_++) ardsp_dma_pmu[k][i_] += (double)(v_[i_] - sp_v[i_]); memcpy(sp_v, v_, sizeof v_); } } while (0)
#else
#define SPLIT_PMU(k) ((void)0)
#endif
#define SPLIT(k, nm) do { const double t_ = sp_now(); ardsp_dma_prof[k] += t_ - sp_t; sp_t = t_; ardsp_dma_prof_name[k] = nm; SPLIT_PMU(k); } while (0)
#else
#define SPLIT(k, nm) ((void)0)
#endif
void dtl4_out_to(dtl4_t *t, uint16_t *x, int cap) { t->xo = x; t->xcap = cap; }
// ---- format level 5 (image dd3): the exact unit stamps (dma_l5.h). Where a unit has one, the unit's first read is put
// where the stamp says (its time less the cycles to the stamped read on the unit's cadence, a few cadence offsets: a
// B unit's groups may be short), whatever the hypotheses before had counted: the count comes from the line, and the
// gap after the unit before follows from it (each start takes the parent for which that gap is likeliest, the prior
// as measured, gaps up to G53MAX; a parent that needs its count put right pays L5_KPEN). Then at the stamped read
// every hypothesis ends its group (the read follows the CPU's slot): the slot's length is what puts the read at the
// stamp's time (48 cycles in 99.8 %, 52 - 60 rare), each within 2 cycles, and a count that had slipped is put right
// there. Units without a stamp: the search as before.
#define L5_KPEN (t->l5k)                                       // a count put right at a stamp (DTL4_L5K log units, 8)
#define L5_SIG 1.5                                             // the stamp against the read, cycles (lab: sd 1.2)
static inline int l5_slot_pr(int s) { return s == 48 ? 0 : s == 50 ? QC : s == 52 ? 3 * QC : 5 * QC; }
// (level 7) the counters' line follows the chosen path: phase only (the counters come every ~3000 - 50000 cycles; a
// clock drift of ~0.3 ppm leaves a lag of 0.01 cycle at gain 1/8: no rate term, which the close updates would upset)
static inline void c7_update(dl5_line_t *l, int64_t t, double P) {
    if (!l->have) { l->have = 1; l->p0 = P; l->t0 = t; l->d = 0; l->n = 1; return; }
    if (t <= l->t0) return;
    const double pr = dl5_pred(l, t), g = l->n < 8 ? 0.5 : l->n < 64 ? 0.25 : 0.125;
    l->p0 = pr + g * (P - pr); l->t0 = t; if (l->n < 1000000000) l->n++;
}
// (level 8) a stamp put the count right by kf (b): the path since the stamp before (pJ) missed (or took) a native at
// one of its long spacings, not at the stamped read's slot. The nodes since then: the long spacing where a native
// more (less) costs least by the data takes it, if that is cheaper than at the slot (the reads are still held back)
static void l8_retro(dtl4_t *t, const hyp_t *b, int64_t pJ) {
    const node_t *bn = &t->pool[b->node & (NPOOL - 1)]; const int k = b->kf;
    if (bn->parent < 0 || nd_gone(t, bn->parent)) return;
    const node_t *pn = &t->pool[bn->parent & (NPOOL - 1)];
    int64_t nl = pn->nat; int pl = pn->ph; ADV(nl, pl, (uint32_t)(S24 * (bn->j0 - 1 - pn->j0)));
    const int kJ = (int)(bn->nat - nl);                 // (the slot's natives with the count put right)
    if (kJ - k < 1) return;
    const int base = ev_cost(t, bn->j0, kJ - k) - ev_cost(t, bn->j0, kJ);   // (the slot without it: the change there)
    int32_t best = -1; int bc = 0, nn = 0;
    for (int32_t id = bn->parent; id >= 0 && !nd_gone(t, id) && nn < 64; nn++) {
        const node_t *nd = &t->pool[id & (NPOOL - 1)];
        if (nd->j0 <= pJ || nd->j0 < t->ej || nd->j0 < t->b0 || nd->bc || nd->parent < 0 || nd_gone(t, nd->parent)) break;
        const node_t *pa = &t->pool[nd->parent & (NPOOL - 1)];
        int64_t n2 = pa->nat; int p2 = pa->ph; ADV(n2, p2, (uint32_t)(S24 * (nd->j0 - 1 - pa->j0)));
        const int kk = (int)(nd->nat - n2);
        if (kk + k >= 1 && kk + k <= 4) {
            const int c = ev_cost(t, nd->j0, kk + k) - ev_cost(t, nd->j0, kk) + base;
            if (c < bc) { bc = c; best = id; }
        }
        id = nd->parent;
    }
    if (best < 0) return;
    for (int32_t id = bn->parent; id >= 0; ) {
        node_t *nd = &t->pool[id & (NPOOL - 1)]; nd->nat += k;
        if (id == best) break;
        id = nd->parent;
    }
    t->st.l5_retro++;
}
// (level 8) the next stamp ahead (read sS, line P there Pt) as a target: a path at read j0 (P0) whose next long
// spacing is at e1 reaches sS with the usual spacings (24 cycles; 34 at its group ends; the CPU's slot of 48 at sS):
// its miss there, priced as the unknown spacings to come allow (4 + 16 cycles^2 a long spacing); in cj only
static inline int l8_tgt(const dtl4_t *t, double Pt, int64_t sS, double P0, int64_t j0, int64_t e1, int gl) {
    const int h = e1 < sS ? (int)((sS - 1 - e1) / gl) + 1 : 0;
    const double cyc = 24.0 * (double)(sS - j0) + 10.0 * h + 24.0, r = (Pt - (P0 + 7.0 * cyc)) / 7.0, v = 4.0 + 16.0 * h;
    const double c = QC * r * r / (2.0 * v); return c > t->l8cap ? t->l8cap : (int)lrint(c);
}
static inline int l5_res_pr(double r) { const double c = QC * r * r / (2.0 * L5_SIG * L5_SIG); return c > 40 * QC ? 40 * QC : (int)lrint(c); }
// (the unit's first read o cycles from where the stamp puts it on the regular cadence: the stamp's error, or (B) one or
// two more long spacings before the stamped read (short groups), 10 cycles each)
static inline int l5_off_cost(double o, int isB) {
    int c = l5_res_pr(o);
    if (isB) { const int c1 = 2 * QC + l5_res_pr(o + 10), c2 = 4 * QC + l5_res_pr(o + 20); if (c1 < c) c = c1; if (c2 < c) c = c2; }
    return c;
}
// read r (32-bit item index) inside a window where the frame stamps say the radio's CPU took slots
static inline int busy_in(const dtl4_t *t, uint32_t r) {   // 0: none, else 1 + the window's slot (the later one first)
    for (int i = 1; i >= 0; i--) if (t->bwb[i] > 0 && (int32_t)(r - t->bw0[i]) >= 0 && (int32_t)(r - t->bw1[i]) < 0) return 1 + i;
    return 0;
}
// read r (32-bit item index) between two frame stamps whose spacing was within qthr (2.5) cycles of the median: no cycle
// there was taken by anything but the usual spacings, so no long spacing there is 38, 42, 50 or a 48 the block's probes
// do not explain (each adds 4 - 16 cycles; the stamps' spacings are the median +-2 in nine of ten, and 4 or more only
// where those are). zi43_w4 against its stamps: in the quiet spacings (91 %) the search took 37 of them at 18 dB, 785 at
// 11 dB and 1885 at 9.5 dB C/N, i.e. it made them up in the noise, and it tried four spacings at every long spacing to
// do so. The first qmarg reads of a spacing count only if the one before was quiet too (the stamped read's place in
// its group moves the border by a few reads).
static inline int quiet_in(const dtl4_t *t, uint32_t r) {
    for (int i = 1; i >= 0; i--) {
        const int32_t a = (int32_t)(r - t->qa[i]), b = (int32_t)(r - t->qb[i]);
        if (a >= 0 && b < 0) return t->qq[i] && (a >= t->qmarg || (i == 1 && t->qq[0] && t->qb[0] == t->qa[1])) && -b > t->qmarg;
    }
    return 0;
}
// (level 5, mode 53) the unit stamps (the first read after the CPU's slot at a unit's start, exact to the read, its
// mcycle to 2 cycles) as the frame stamps above: a spacing of one A unit to the next (2016 reads, the unit change and
// the stamp's slot in it) whose cycles are the median's of the last nine is quiet: the long spacings in it are the usual
// 34, but for the probes in the guard window (auto: none or two 48s, 60 - 100 reads before the unit's end; 14 cycles
// each, so the spacing is the median or 28 off it, live rec_apref 55 / 39 %, 6 % neither), which the search keeps
// looking for (pw53 is never quiet). Spacings touching a B unit or not one unit apart: not quiet. Only spacings whose
// end stamp has come are known, i.e. a frame's unit 0 after its stamp (its unit 1 waits for the next frame's stamp).
static inline int quiet_in5(const dtl4_t *t, uint32_t r) {
    for (int i = 2; i >= 0; i--) {
        const int32_t a = (int32_t)(r - t->q5a[i]), b = (int32_t)(r - t->q5b[i]);
        if (a > 0 && b < 0) return t->q5q[i];
    }
    return 0;
}
static void l5_quiet_add(dtl4_t *t, uint32_t it, uint32_t mc, int isb, int probes) {
    if (t->q5_have && !isb && !t->q5_b) {
        const uint32_t dR = it - t->q5_it, dM = mc - t->q5_mc;
        if (dR >= 1900 && dR <= 2150) {
            const double E = (double)dM - 24.3527 * (double)dR;
            double m[9]; const int n = t->q5_n < 9 ? t->q5_n : 9;
            memcpy(m, t->q5_e, sizeof m);
            for (int i = 1; i < n; i++) for (int j = i; j > 0 && m[j] < m[j - 1]; j--) { const double x = m[j]; m[j] = m[j - 1]; m[j - 1] = x; }
            const double x = n >= 5 ? E - m[n / 2] : 1e9;
            const int q = t->qthr > 0 && (fabs(x) <= t->qthr || (probes && (fabs(x - 28.0) <= t->qthr || fabs(x + 28.0) <= t->qthr)));
            for (int i = 0; i < 2; i++) { t->q5a[i] = t->q5a[i + 1]; t->q5b[i] = t->q5b[i + 1]; t->q5q[i] = t->q5q[i + 1]; }
            t->q5a[2] = t->q5_it; t->q5b[2] = it; t->q5q[2] = (uint8_t)q;
            t->q5_e[t->q5_n % 9] = E; if (++t->q5_n >= 18) t->q5_n -= 9;   // (kept in [9, 18) once full: % 9 and >= 9 as before, no overflow)
        }
    }
    t->q5_it = it; t->q5_mc = mc; t->q5_b = isb; t->q5_have = 1;
}
static void l5_quiet_reset(dtl4_t *t) { t->q5_have = 0; t->q5_n = 0; for (int i = 0; i < 3; i++) t->q5q[i] = 0; }
// The frame stamps (format level 3, modes 37 / 41 / 43): mcycle when the radio wrote `items`, i.e. at read items - 1.
// Between two stamps the reads take their count x the mean spacing to +-4 cycles (+-10 where the stamped read moves
// within its group); the radio's CPU taking slots adds 14 (48) - 18 (52 on the counter) cycles a slot (zi43_e90
// against its own counter: 11 slots 160 cycles, 6 84, 17 248, 3 40), and the stamp after the 11 or the 3 comes ~30
// cycles late (the spacing after it ~30 short). Every other spacing is within +-2 of the median, or 30 - 40 under it
// (zi43_w4). So a spacing over the median of the last nine by more than bthr (44; 22 right after a window) opens a
// window over its reads (and 64 either side) with a budget of (excess -+ 30) / 14.5 48s; nowhere else, whatever the
// picture or the noise.
static void busy_gate(dtl4_t *t, const dtl4_evf_t *in) {
    if (!t->busy || in->level < 3 || !(in->mode == 37 || in->mode == 41 || in->mode == 43) || !in->items) { t->st_have = 0; return; }
    if (t->st_have) {
        const uint32_t dR = in->items - t->st_it, dM = in->mcycle - t->st_mc;
        if (dR > 3000 && dR < 5000) {
            const double E = (double)dM - 24.3527 * (double)dR;
            double m[9]; int n = t->st_n < 9 ? t->st_n : 9;
            memcpy(m, t->st_e, sizeof m);
            for (int i = 1; i < n; i++) for (int j = i; j > 0 && m[j] < m[j - 1]; j--) { const double x = m[j]; m[j] = m[j - 1]; m[j - 1] = x; }
            const double x = n >= 5 ? E - m[n / 2] : 0;
            t->qa[0] = t->qa[1]; t->qb[0] = t->qb[1]; t->qq[0] = t->qq[1];
            t->qa[1] = t->st_it - 1; t->qb[1] = in->items - 1; t->qq[1] = (uint8_t)(n >= 5 && t->qthr > 0 && fabs(x) <= t->qthr);
            // (the stamp after a long burst comes ~30 cycles late: the next spacing is that much short, so a short burst
            // right after one needs less to open its window, and gets that back in its budget)
            if (n >= 5 && x > (t->bwopen ? t->bthr / 2 : t->bthr)) {
                t->bw0[0] = t->bw0[1]; t->bw1[0] = t->bw1[1]; t->bwb[0] = t->bwb[1]; t->bwi[0] = t->bwi[1];
                t->bw0[1] = t->st_it - 1 - 64; t->bw1[1] = in->items - 1 + 64; t->st.bwins++;
                t->bwb[1] = (int)lrint((x + (t->bwopen ? t->blate : -t->blate)) / 14.5) + t->bmarg; t->bwi[1] = ++t->bwn ? t->bwn : ++t->bwn;
                t->bwopen = 1;
            } else t->bwopen = 0;
            t->st_e[t->st_n % 9] = E; if (++t->st_n >= 18) t->st_n -= 9;   // (the same)
        } else {
            // (frames dropped between the two stamps, or not one frame's reads: this spacing says nothing, but the
            // median of the spacings before still holds, so the next one is judged at once. Forgotten (as before), it
            // left five frames without windows and quiet spacings after every dropped frame: the full search there, at
            // a weak signal ~60 % more plan time in that stretch, i.e. a drop made the next drop likelier)
            // A spacing of m frames' reads (frames dropped) is quiet if within qthr of m medians.
            int q = 0; const uint32_t m = (dR + 2016) / 4032;
            if (m >= 2 && m < 64 && (uint32_t)abs((int32_t)(dR - m * 4032)) < 64 && t->st_n >= 5 && t->qthr > 0) {
                double s[9]; const int n = t->st_n < 9 ? t->st_n : 9; memcpy(s, t->st_e, sizeof s);
                for (int i = 1; i < n; i++) for (int j = i; j > 0 && s[j] < s[j - 1]; j--) { const double x = s[j]; s[j] = s[j - 1]; s[j - 1] = x; }
                q = fabs((double)dM - 24.3527 * (double)dR - (double)m * s[n / 2]) <= t->qthr;
            }
            t->qa[0] = t->qa[1]; t->qb[0] = t->qb[1]; t->qq[0] = t->qq[1];
            t->qa[1] = t->st_it - 1; t->qb[1] = in->items - 1; t->qq[1] = (uint8_t)q; t->bwopen = 0;
        }
    } else t->qq[0] = t->qq[1] = 0;
    t->st_it = in->items; t->st_mc = in->mcycle; t->st_have = 1;
}
// ---- (level 5, B units) the Viterbi after the stamp (DTL4_DPB, on by default). From the stamped read J0 (every hypothesis' group
// starts there, after the CPU's slot) to the unit's end, the reads' times follow from where the long spacings (34 cycles)
// fall: read j after m of them is at P0 + 168 (j - J0) + 70 m (1/7 cycle). A group is 15 reads, or 9 - 14 (the radio
// CPU's RAM traffic: ~10 % of groups, independent of each other; 9 / 10 so rare they are left out, DTL4_DPBL). State (p, m): a group starts at read p after m long
// spacings, V = the least cost through read p. A group's cost is a difference of running sums of dc over the steps that
// span 2 natives on lattice m. No beam: every place of every short group is weighed against its prior (the beam kept 8
// paths, and two lattices a short group apart differ in only a few reads a group, so it lost the right one); the window
// of positions per m is dpb_w, and states over the best + dpb_thr there (compared at the window's last read) dropped.
// The best path's nodes are made at the unit's end; the end states (one per count, near the best, up to 3) go on to the
// block change. Only the best hypothesis at the stamp is carried (the stamp fixes the time to +-2 cycles); its phase is
// tried one 2-cycle step either side over the first dpb_n reads (a phase a step off makes the path drift a native),
// and moved by up to 1 cycle if the path's per-phase costs say so. Up to the stamp the B unit keeps a beam of 2, the
// block change one of 4; a unit without a stamp a beam of 24 (all only when not noisy).
static inline int dcj(const dtl4_t *t, int64_t j) { return t->dcb[j - t->b0]; }
typedef struct { int64_t lo[DPB_MAXG]; int wn[DPB_MAXG]; int32_t endv[DPB_MAXG]; int endk[DPB_MAXG]; int mlast; int32_t be; } dpb_res_t;
// A group starting at read p (phase s) on its lattice, in 16 lanes: S[i] the cost of its 24-cycle steps into reads
// p+1 .. p+1+i, A[i] that of arriving at read p+1+i through a long spacing (34) after the steps into p+1 .. p+i (a group
// of i + 1 reads). Costs relative to 1 native a step, as mask_sum / ev_cost.
static inline void dpb_grp(const dtl4_t *t, int64_t p, int s, int16_t *restrict S, int16_t *restrict A) {
    const int8_t *d = t->dcb + (p + 1 - t->b0);
#if defined(__aarch64__)
    const int8x16_t x = vld1q_s8(d);
    const int8x16_t in = vandq_s8(x, vreinterpretq_s8_u8(vld1q_u8(t->mb[s]))), lg = vandq_s8(x, vreinterpretq_s8_u8(vld1q_u8(t->ml[s])));
    const int16x8_t z = vdupq_n_s16(0);
    int16x8_t il = vmovl_s8(vget_low_s8(in)), ih = vmovl_s8(vget_high_s8(in));
    il = vaddq_s16(il, vextq_s16(z, il, 7)); il = vaddq_s16(il, vextq_s16(z, il, 6)); il = vaddq_s16(il, vextq_s16(z, il, 4));
    ih = vaddq_s16(ih, vextq_s16(z, ih, 7)); ih = vaddq_s16(ih, vextq_s16(z, ih, 6)); ih = vaddq_s16(ih, vextq_s16(z, ih, 4));
    ih = vaddq_s16(ih, vdupq_laneq_s16(il, 7));
    vst1q_s16(S, il); vst1q_s16(S + 8, ih);
    vst1q_s16(A, vaddq_s16(vextq_s16(z, il, 7), vmovl_s8(vget_low_s8(lg))));
    vst1q_s16(A + 8, vaddq_s16(vextq_s16(il, ih, 7), vmovl_s8(vget_high_s8(lg))));
#elif defined(__SSE2__)
    const __m128i x = _mm_loadu_si128((const __m128i *)d);
    const __m128i in = _mm_and_si128(x, _mm_loadu_si128((const __m128i *)t->mb[s])), lg = _mm_and_si128(x, _mm_loadu_si128((const __m128i *)t->ml[s]));
    __m128i il = _mm_srai_epi16(_mm_unpacklo_epi8(in, in), 8), ih = _mm_srai_epi16(_mm_unpackhi_epi8(in, in), 8);
    il = _mm_add_epi16(il, _mm_slli_si128(il, 2)); il = _mm_add_epi16(il, _mm_slli_si128(il, 4)); il = _mm_add_epi16(il, _mm_slli_si128(il, 8));
    ih = _mm_add_epi16(ih, _mm_slli_si128(ih, 2)); ih = _mm_add_epi16(ih, _mm_slli_si128(ih, 4)); ih = _mm_add_epi16(ih, _mm_slli_si128(ih, 8));
    ih = _mm_add_epi16(ih, _mm_set1_epi16((int16_t)_mm_extract_epi16(il, 7)));
    _mm_storeu_si128((__m128i *)S, il); _mm_storeu_si128((__m128i *)(S + 8), ih);
    const __m128i gl = _mm_srai_epi16(_mm_unpacklo_epi8(lg, lg), 8), gh = _mm_srai_epi16(_mm_unpackhi_epi8(lg, lg), 8);
    _mm_storeu_si128((__m128i *)A, _mm_add_epi16(_mm_slli_si128(il, 2), gl));
    _mm_storeu_si128((__m128i *)(A + 8), _mm_add_epi16(_mm_or_si128(_mm_slli_si128(ih, 2), _mm_srli_si128(il, 14)), gh));
#else
    int16_t c = 0;
    for (int i = 0; i < 16; i++) { A[i] = (int16_t)(c + (int8_t)(d[i] & (int8_t)t->ml[s][i])); c = (int16_t)(c + (int8_t)(d[i] & (int8_t)t->mb[s][i])); S[i] = c; }
#endif
}
// one pass of the Viterbi from read J0 (phase P0, cost v0) to se: the rows V / BP (t->dpb_v / dpb_bp), the end states in r
static void dpb_pass(dtl4_t *t, int64_t J0, int64_t se, int64_t P0, int32_t v0, dpb_res_t *r) {
    const int W = t->dpb_w; int32_t *V = t->dpb_v; uint8_t *BP = t->dpb_bp; const int lmin = t->dpb_lmin;
    dtl4_work_t *const w_ = dtl4_work_get(); int32_t *const nq = w_->nq; int16_t (*const SA)[32] = w_->sa;
    {   // the least any path can cost, running (sum of min(dc, 0)) over reads J0 .. se - 1
        int32_t c = 0; const int8_t *d = t->dcb + (J0 - t->b0); const int n = (int)(se - J0);
        nq[0] = 0; for (int i = 1; i < n; i++) { const int x = d[i]; c += x < 0 ? x : 0; nq[i] = c; }
    }
    r->lo[0] = J0; r->wn[0] = 1; V[0] = v0; BP[0] = 0; r->mlast = 0; r->be = INT32_MAX;
    uint64_t nrel = 0;
    for (int m = 0; ; m++) {
        r->mlast = m; r->endv[m] = INT32_MAX; r->endk[m] = -1;
        const int64_t l = r->lo[m]; const int w = r->wn[m]; int32_t *Vm = V + m * W;
        const int ph = (int)((P0 + 168 * (l - J0) + 70 * (int64_t)m) % T);
        const int X = (int64_t)(w - 1) < se - 1 - l ? w - 1 : (int)(se - 1 - l); const int64_t lx = l - J0;
        // (the states compared at the window's last read X: the group on to X, at most 14 reads; past that the least any
        // path could cost; over the best + thr dropped; a window over W wide loses its worse end)
        int32_t mt[DPB_W]; int32_t vb = INT32_MAX; int ps = ph;
        for (int k = 0; k < w; k++, ps = ps + 43 >= T ? ps + 43 - T : ps + 43) {
            if (Vm[k] == INT32_MAX) { mt[k] = INT32_MAX; continue; }
            dpb_grp(t, l + k, ps, SA[k], SA[k] + 16);
            const int e = k + 14 < X ? k + 14 : X;
            mt[k] = Vm[k] + (e > k ? SA[k][e - k - 1] : 0) + nq[lx + X] - nq[lx + e]; if (mt[k] < vb) vb = mt[k];
        }
        const int32_t cut = vb + t->dpb_thr;
        int k0 = -1, k1 = -1;
        for (int k = 0; k < w; k++) { if (mt[k] > cut) { Vm[k] = INT32_MAX; continue; } if (k0 < 0) k0 = k; k1 = k; }
        while (k0 >= 0 && k1 - k0 + 15 - lmin >= W) {
            if (mt[k0] > mt[k1]) { Vm[k0] = INT32_MAX; do k0++; while (Vm[k0] == INT32_MAX); }
            else { Vm[k1] = INT32_MAX; do k1--; while (Vm[k1] == INT32_MAX); }
        }
        int64_t nlo = INT64_MAX, nhi = -1;
        for (int k = k0; k >= 0 && k <= k1; k++) {
            if (Vm[k] == INT32_MAX) continue;
            const int64_t p = l + k;
            if (p + 15 >= se) { const int32_t e = Vm[k] + (se - 1 > p ? SA[k][se - p - 2] : 0); if (e < r->endv[m]) { r->endv[m] = e; r->endk[m] = k; } }
            if (p + lmin < se) { if (p + lmin < nlo) nlo = p + lmin; const int64_t x = p + 15 < se ? p + 15 : se - 1; if (x > nhi) nhi = x; }
        }
        if (r->endv[m] < r->be) r->be = r->endv[m];
        if (nhi < nlo || m + 1 >= DPB_MAXG) break;
        const int nw = (int)(nhi - nlo + 1); int32_t *Vn = V + (m + 1) * W; uint8_t *Bn = BP + (m + 1) * W;
        r->lo[m + 1] = nlo; r->wn[m + 1] = nw;
        for (int k = 0; k < nw; k++) Vn[k] = INT32_MAX;
        for (int k = k0; k >= 0 && k <= k1; k++) {
            if (Vm[k] == INT32_MAX) continue;
            const int64_t p = l + k; const int32_t v = Vm[k]; const int16_t *A = SA[k] + 16;
            const int Lx = se - p - 1 < 15 ? (int)(se - p - 1) : 15;
            for (int L = lmin; L <= Lx; L++) {
                const int32_t c = v + A[L - 1] + t->dpb_pr[L];
                const int d = (int)(p + L - nlo); nrel++;
                if (c < Vn[d]) { Vn[d] = c; Bn[d] = (uint8_t)L; }
            }
        }
    }
    t->st.dpb_st += nrel;
}
// the long spacings' reads of the path ending in end state (me, its k): ps[0] = J0 .. ps[me]
static void dpb_back(const dtl4_t *t, const dpb_res_t *r, int64_t J0, int me, int64_t *ps) {
    const int W = t->dpb_w; int mm = me, kk = r->endk[me];
    while (mm > 0) { ps[mm] = r->lo[mm] + kk; const int64_t pp = ps[mm] - t->dpb_bp[mm * W + kk]; mm--; kk = (int)(pp - r->lo[mm]); }
    ps[0] = J0;
}
// the phase offset (1/7 cycle, -7 .. 7) that fits the path best: its reads' costs by phase, then each offset's sum
static int dpb_delta(const dtl4_t *t, int64_t J0, int64_t se, int64_t P0, const int64_t *ps, int me, int32_t *gain) {
    int32_t hi[T], hl[T]; memset(hi, 0, sizeof hi); memset(hl, 0, sizeof hl);
    int g = 0; int ph = (int)(P0 % T);
    for (int64_t j = J0 + 1; j < se; j++) {
        const int lng = g < me && ps[g + 1] == j;
        if (lng) { hl[ph] += dcj(t, j); g++; ph += 113; } else { hi[ph] += dcj(t, j); ph += 43; }   // (238 - 125 = 113)
        if (ph >= T) ph -= T;
    }
    // c(d) = sum of hi over phases p with (p + d) mod T >= 82, of hl over (p + d) mod T >= 12
    int32_t ci[2 * T + 1], cl[2 * T + 1]; ci[0] = cl[0] = 0;
    for (int i = 0; i < 2 * T; i++) { ci[i + 1] = ci[i] + hi[i % T]; cl[i + 1] = cl[i] + hl[i % T]; }
    int bd = 0; int32_t c0 = 0, bc = INT32_MAX;
    for (int d = -7; d <= 7; d++) {
        // phases p in [82 - d, 124 - d] mod T: (as a range in 0 .. 2T) and [12 - d, 124 - d]
        const int a1 = (82 - d + T) % T, a2 = (12 - d + T) % T;
        const int32_t c = ci[a1 + 43] - ci[a1] + cl[a2 + 113] - cl[a2];
        if (!d) c0 = c;
        if (c < bc || (c == bc && !d)) { bc = c; bd = d; }
    }
    *gain = c0 - bc; return bd;
}
static int dpb_run(dtl4_t *t, int64_t J0, int64_t se) {
    hyp_t *h = t->h; int bi = 0;
    for (int i = 1; i < t->nh; i++) if (h[i].cj < h[bi].cj) bi = i;
    const hyp_t b = h[bi];
    int64_t P0 = b.nat * T + b.ph; int32_t c0 = b.cost;
    static _Thread_local dpb_res_t r; int64_t ps_[DPB_MAXG];
    // (the stamp says where the unit's read is to +-2 cycles, and ~30 reads since the block change tell the 2-cycle
    // lattice's points apart only weakly; a start one point (14) off is put right by the Viterbi with two more long
    // spacings (140 = a native + 15), a native late for the rest of the unit. So the points either side of the best
    // are tried over the first dpb_n reads, each from the beam's hypothesis there (or the best's cost + 2 log units),
    // and the cheapest there goes on)
    if (t->dpb_n > 0 && se - J0 > t->dpb_n + 30) {
        int64_t bp = P0; int32_t bc = INT32_MAX, bcs = c0;
        for (int u = -1; u <= 1; u++) {
            const int64_t P = P0 + 14 * u; int32_t c = u ? c0 + 2 * QC : c0;
            for (int i = 0; i < t->nh; i++) if (h[i].nat * T + h[i].ph == P && h[i].cost < c) c = h[i].cost;
            dpb_pass(t, J0, J0 + t->dpb_n, P, c, &r);
            if (r.be < bc) { bc = r.be; bp = P; bcs = c; }
        }
        t->st.dpb_tr += bp != P0; P0 = bp; c0 = bcs;
    }
    dpb_pass(t, J0, se, P0, c0, &r);
    if (r.be == INT32_MAX) return t->nh;                  // (nothing reached the end: as the beam left it)
    t->st.dpb++;
    // (the start's phase is the beam's best at the stamp, to a few 1/7 cycles: the path says which fits; again with it
    // where that is clearly better)
    if (t->dpb_ref) {
        int me = 0; for (int m = 0; m <= r.mlast; m++) if (r.endv[m] < r.endv[me]) me = m;
        dpb_back(t, &r, J0, me, ps_); int32_t gn; const int d = dpb_delta(t, J0, se, P0, ps_, me, &gn);
        if (d && gn >= t->dpb_ref) { P0 += d; t->st.dpb_re++; if (t->dpb_rr) { dpb_pass(t, J0, se, P0, c0, &r); if (r.be == INT32_MAX) return t->nh; } }
    }
    // the end states: the best, and per count those within thr of it (up to 3)
    const int32_t be = r.be; int ms[3], nm = 0;
    for (int k = 0; k < 3; k++) {
        int bm = -1;
        for (int m = 0; m <= r.mlast; m++) {
            if (r.endv[m] > be + t->thr || (bm >= 0 && r.endv[m] >= r.endv[bm])) continue;
            int u = 0; for (int x = 0; x < nm; x++) u |= ms[x] == m;
            if (!u) bm = m;
        }
        if (bm < 0) break;
        ms[nm++] = bm;
    }
    int n = 0;
    for (int k = 0; k < nm; k++) {
        const int me = ms[k]; dpb_back(t, &r, J0, me, ps_);
        const int32_t ve = t->dpb_v[me * t->dpb_w + r.endk[me]];
        if (t->dbg == 11 && k == 0) { fprintf(stderr, "dpb %llu %lld %lld %d %d %d:", (unsigned long long)t->st.frames, (long long)(J0 - t->g0), (long long)(se - J0), me, ve, r.endv[me]); for (int g = 1; g <= me; g++) fprintf(stderr, " %d", (int)(ps_[g] - ps_[g - 1])); fputc(10, stderr); }
        int32_t par = b.node; int64_t P = P0;
        for (int g = 1; g <= me; g++) { P = P0 + 168 * (ps_[g] - J0) + 70 * (int64_t)g; par = new_node(t, par, P / T, (int)(P % T), ps_[g], 15, 34, 0, 0); }
        hyp_t *x = &h[n++]; *x = b; x->nat = P / T; x->ph = (int16_t)(P % T); x->j0 = ps_[me]; x->L = 15; x->cost = ve; x->cj = r.endv[me];
        x->node = par; x->par = -1; if (me) { x->ev = 34; x->sh = 0; x->bc = 0; x->nb = 0; }
    }
    return n;
}
int dtl4_push_ev(dtl4_t *t, dtl4_evf_t *in, dtl4_out_t *o) {
    o->n = 0; o->xp = o->x;
    uint16_t *const xo = t->xo; const int xcap = t->xcap; t->xo = NULL;
#ifdef DMAW_PROF_SPLIT
    double sp_t = sp_now();
#ifdef DMAW_PMU
    uint64_t sp_v[5] = {0}; ardsp_pmu_read(sp_v);
#endif
#endif
    const int n = (int)in->k;
    if (n < 64 || n > EVN || (in->flags & 4)) return 0;
    busy_gate(t, in);
    // radio image zi (modes 41 / 43): the frame before says whether this block change was guarded (then it is 96
    // cycles) and, in mode 43, that this block's first four long spacings carry a chain-B probe (48 cycles)
    const int guarded = t->prev_guard && (in->mode == 41 || in->mode == 43), probes = guarded && in->mode == 43;
    t->prev_guard = (in->mode == 41 || in->mode == 43) && in->guard != 0xffff;
    int cold = t->nh == 0 || (in->flags & 8) || (t->have_first && in->first != t->next_first);
    int64_t skipped = 0;
    if (t->have_first && in->first != t->next_first) skipped = (int64_t)(uint32_t)(in->first - t->next_first);
    t->next_first = in->first + in->k; t->have_first = 1;
    const double c1 = t->timing ? cpu_ns() : 0;
    {   // the frame's evidence after the last HB reads of the frames before (into its room in front)
        memcpy(in->dc, t->hdc, HB); memcpy(in->dc3, t->hdc3, HB);
        t->dcb = in->dc; t->dc3b = in->dc3;
        t->b0 = t->g0 - HB; t->xf = in->x; t->af = in->has_ang ? in->ang : NULL;
        t->sig = in->sig;
    }
    SPLIT(21, "tl4 copy");
    const int64_t g0 = t->g0, gend = g0 + n; hyp_t *H = t->h2; int nh = 0, nv = 0;
    // ---- the frame's units. Format level 4 (STREAM mode 53, radio image dd2): the radio picks the chain of every unit
    // (one DMA block; two a frame): chain A 16-bit reads, a long spacing after read 32, then every 30; chain B 32-bit
    // reads, after read 16, then every 15 (10 % of those groups 11 - 14 reads: d53sched.py on dualdma w53r); a unit
    // change is a block change, after a B unit 96 cycles in 62 % only and up to ~440. Earlier levels: one unit, chain A.
    const int l4 = in->nu > 0;
    int nseg = 1; int64_t segb[DTL_NSG + 1], segE[DTL_NSG], segC[DTL_NSG]; int segB[DTL_NSG], segU[DTL_NSG];
    segb[0] = g0; segb[1] = gend; segB[0] = l4 && in->ub[0]; segB[1] = 0; segU[0] = 1; segU[1] = 1; segC[0] = segC[1] = 0;
    if (l4 && in->nu == 2 && in->u0n > 0 && in->u0n < n) { nseg = 2; segb[1] = g0 + in->u0n; segb[2] = gend; segB[1] = in->ub[1] != 0; }
    // (format level 7: the counter segments, each a block change with the counter read between; a unit's guard window
    // (the probes) is at its last segment's end. The counter unwrapped in frame order; over ~150000 reads lost (the
    // counter's period is 1.7 M ticks, ~260000 reads) or a restart: the line is dropped)
    const int c7 = l4 && in->sg.n > 0 && in->sg.n <= DTL_NSG && t->c7on;
    if (c7) {
        if (cold && ((in->flags & 8) || skipped > 150000)) { dl5_reset(&t->c7); t->c7_have = 0; t->c7off = 0; }
        nseg = in->sg.n;
        for (int g = 0; g < nseg; g++) {
            segb[g] = g0 + in->sg.j[g]; segB[g] = in->sg.f[g] & 1; segU[g] = (in->sg.f[g] >> 1) & 1;
            uint32_t c = in->sg.c[g]; if (c >= DTL_E90P) c %= DTL_E90P;
            if (!t->c7_have) { t->c7_64 = c; t->c7_have = 1; }
            else { int64_t d = (int64_t)c - (int64_t)t->c7_last; if (d < 0) d += DTL_E90P; t->c7_64 += d; }
            t->c7_last = c; segC[g] = 4 * t->c7_64;
        }
        segb[nseg] = gend;
    }
    for (int g = nseg - 1; g >= 0; g--) segE[g] = g + 1 < nseg && !segU[g + 1] ? segE[g + 1] : segb[g + 1];
    const int p53 = l4 && in->probes;               // (auto: the radio probes the other chain in each unit's guard window)
    // (level 5: the unit stamps, mcycle unwrapped in frame order; per segment its stamped read (global) or -1)
    // (level 8: every segment's stamps in read order, stS / stT from its first sf0[sg] to sf1[sg]; the first is the one
    // the block change anchors on, the others are events of the long-spacing loop as the first)
    int64_t stS[DTL_NST], stT[DTL_NST]; int nstv = 0, sf0[DTL_NSG], sf1[DTL_NSG]; for (int g = 0; g < nseg; g++) { sf0[g] = sf1[g] = 0; }
    t->lv5 = l4 && in->level >= 5 && in->level < 8 && t->l5on && !c7;   // (level 5 only: level 8's dense stamps are events of the beam)
    if (l4 && in->nst > 0 && t->l5on && !c7) {
        t->l5.rig = in->level >= 8;
        for (int i = 0; i < in->nst && i < DTL_NST; i++) {
            const int64_t tu = dl5_unwrap(&t->l5, in->st_mc[i]), S = g0 + in->st_j[i];
            if (nstv && S <= stS[nstv - 1]) continue;   // (in read order only)
            stS[nstv] = S; stT[nstv] = tu; nstv++;
        }
        for (int sg = 0, i = 0; sg < nseg; sg++) {
            while (i < nstv && stS[i] <= segb[sg]) i++;
            sf0[sg] = i; while (i < nstv && stS[i] < segb[sg + 1]) i++; sf1[sg] = i;
        }
    }
    if (t->lv5 && t->q5on) {                        // (level 5: the unit stamps' spacings, quiet or not (quiet_in5))
        if (cold) l5_quiet_reset(t);
        for (int i = 0, sg = 0; i < in->nst && i < DTL_NST; i++) {
            const int64_t S = g0 + in->st_j[i];
            while (sg + 1 < nseg && S >= segb[sg + 1]) sg++;
            l5_quiet_add(t, in->first + (uint32_t)in->st_j[i], in->st_mc[i], segB[sg], p53);
        }
        // (image dd8: the next frame's unit-0 stamp, taken at the change after this frame's last read: this frame's last
        // unit can be judged too; the next frame's own copy of it then makes no spacing)
        if (in->nx_ok) l5_quiet_add(t, in->first + (uint32_t)in->nx_j, in->nx_mc, in->nx_b, p53);
    }
    if (cold) t->coldn = COLDF;
    const int all = t->coldn > 0; if (all) t->coldn--;
    // the beam: wider in noise (rotation noise over 0.045 turn: under about 12 dB C/N), where 8 lose the path
    const int noisy = t->sig > 0.045 * 65536.0;
    const int M0 = t->M ? t->M : noisy ? 24 : 8, Mb = t->Mb ? t->Mb : noisy ? 96 : 48, thr0 = t->thr;
    int wide = t->widen;
    for (int sg = 0; sg < nseg; sg++) {
    const int64_t jb = segb[sg], se = segb[sg + 1]; const int isB = segB[sg], gl = isB ? GLB : GL, gf = isB ? GFIRSTB : GFIRST;
    // (level 5, B units: a narrow beam up to the stamp, the Viterbi after it (dpb_run); units without a stamp a wide one)
    const int b5 = isB && t->lv5 && !noisy;
    const int M = b5 && t->mbun && sf0[sg] >= sf1[sg] ? t->mbun : b5 && t->mbu5 ? t->mbu5 : isB && t->mbu ? t->mbu : M0; t->thr = isB && t->thb ? t->thb : thr0;
    const int afterB = sg ? segB[sg - 1] : t->prev_b, lab = isB ? GFIRSTB - 1 : LA;   // (the look-ahead stays inside the first group)
    int si = sf0[sg]; const int sie = sf1[sg];
    int64_t sS = si < sie ? stS[si] : -1, sT = si < sie ? stT[si] : 0; int spend = sS >= 0;   // (level 5: this unit's stamped read, its mcycle; pending)
    const int stamped = spend; int64_t pJ = jb;   // (level 8: the stamp before in this unit, or its start)
    const int anch = spend && t->l5.have && sS - jb < 200;   // (the unit's start from the stamp; level 8: only from one near it (dl5_cyc_to assumes the usual groups))
    const int c7a = c7 && t->c7.have;              // (level 7: the segment's start from its counter)
    const int c7u = segU[sg] || t->c7g;             // (level 7: the priors of a unit start; DTL4_C7G=1: everywhere (a radio that guards every segment start))
    const int16_t *c7s1 = t->c7s[c7u ? 0 : 2], *c7s2 = t->c7s[c7u ? 1 : 3], *c7q2 = t->c7c[c7u ? 1 : 3];   // (g1 / g2 priors by cycle: a unit start or inside a unit; g2's least by tick)
    const double c7P = c7a ? dl5_pred(&t->c7, segC[sg]) : 0;   // (level 7: P at the counter)
    H = t->h2; nh = 0; nv = 0;
    // ---- the unit's first read: the block change (or a cold start)
    if (cold && sg == 0 && c7a) {
        // (level 7: a cold start with the counters' line: the first read 96 .. 140 cycles after the counter, every phase)
        t->st.resets++; t->st.c7_bc++;
        for (int u = 7 * 96; u < 7 * 140 && nh < MAXH; u++) {
            const int64_t P = (int64_t)llround(c7P) + u; const int x2 = u / 7 - 4 * C7LO; hyp_t *q = &H[nh++];
            q->nat = P / T; q->ph = (int16_t)(P % T); q->j0 = jb; q->L = (int8_t)gf; q->cost = c7s2[x2]; q->cj = q->cost + mask_sum(t, jb, lab, q->ph);
            q->ev = 0; q->sh = 0; q->kf = 0; q->nb = 0; q->bw = 0; q->wid = 0; q->bc = 1; q->node = -2; q->par = -1;
        }
    } else if (cold && sg == 0 && anch) {
        // (level 5: a cold start (lost frames, a restart) in a stamped unit: the line says where its first read is, to a
        // few cycles; every phase there (the reads after it tell which))
        t->st.resets++; t->st.l5_bc++;
        const double Pj = dl5_pred(&t->l5, sT) - 7.0 * dl5_cyc_to((int)(sS - jb), isB);
        const int ulo = isB ? -7 * 24 : -21;
        for (int u = ulo; u <= 21 && nh < MAXH; u++) {
            const int64_t P = (int64_t)llround(Pj) + u; hyp_t *q = &H[nh++];
            q->nat = P / T; q->ph = (int16_t)(P % T); q->j0 = jb; q->L = (int8_t)gf; q->cost = l5_off_cost(u / 7.0, isB); q->cj = q->cost + mask_sum(t, jb, lab, q->ph);
            q->ev = 0; q->sh = 0; q->nb = 0; q->bw = 0; q->wid = 0; q->bc = 1; q->node = -2; q->par = -1;
        }
    } else if (cold && sg == 0) {
        t->st.resets++;
        // (time goes on by the reads lost at the mean spacing, so the native index stays near the truth)
        const int64_t base = (t->have ? (t->last_nat + 1) * T : 0) + (int64_t)((double)skipped * 24.353 * 7.0) + 8 * T;
        for (int s = 0; s < T; s++) { hyp_t *q = &H[nh++]; q->nat = base / T; q->ph = (int16_t)s; q->j0 = jb; q->L = (int8_t)gf; q->cost = 0; q->cj = mask_sum(t, jb, lab, s); q->ev = 0; q->sh = 0; q->nb = 0; q->bw = 0; q->wid = 0; q->bc = 1; q->node = -2; q->par = -1; }
    } else {
        int16_t la0[T]; for (int s = 0; s < T; s++) la0[s] = INT16_MIN;   // mask_sum(jb, lab, s), as needed
        int32_t rb = INT32_MAX - 1000000;               // the least cj so far (a candidate above it + thr is left out)
        const int16_t *gpr = c7 ? t->gp7[c7u ? 0 : 1] : l4 ? (afterB ? t->gpb53 : t->gpa53) : t->gp; const int Gmax = c7 ? G7MAX : l4 ? (afterB ? G53MAX : 260) : 160;
        // (level 4: a hypothesis whose cost up to the change is over the best one's + BC4_CUT x thr is not branched: the
        //  gap search after a B unit tries up to ~170 gaps each; TL4_BCCUT=0 off)
        static int bccut = -1; if (bccut < 0) { const char *e = getenv("TL4_BCCUT"); bccut = e ? atoi(e) : 50; }
        int cpre[MAXH]; int cmin = INT32_MAX;
        for (int i = 0; i < t->nh; i++) {
            const hyp_t *p = &t->h[i]; const int cnt = (int)(jb - 1 - p->j0);
            cpre[i] = p->cost + (cnt > 0 ? mask_sum(t, p->j0, cnt, p->ph) : 0); if (cpre[i] < cmin) cmin = cpre[i];
        }
        const int ccut = l4 && bccut > 0 ? cmin + (int)((int64_t)t->thr * bccut / 100) : INT32_MAX;
        if (c7a) {
            // (level 7: the counter read between the segments, at c7P on the line. Each parent's last read lies x1 cycles
            // before it (its count put right by k native samples where the g1 prior says so, at a price), the first read
            // x2 after it, on the parent's 2-cycle lattice: priors by tick of each. The reads after it tell the phase.)
            t->st.c7_bc++;
            const int lbf = neg_sum(t, jb, lab);        // (no candidate's look-ahead costs less)
            const int8_t *ord = t->c7o[c7u ? 1 : 3];  // (g2 ticks, likeliest first)
            if (t->dbg == 11) { int bi = 0; for (int i = 1; i < t->nh; i++) if (cpre[i] < cpre[bi]) bi = i;
                const hyp_t *p = &t->h[bi]; int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * (jb - 1 - p->j0)));
                fprintf(stderr, "c7x0 %lld x0 %.2f nh %d j0 %lld L %d\n", (long long)(t->src0 + jb), (c7P - ((double)nl * T + pl)) / 7.0, t->nh, (long long)(t->src0 + p->j0), p->L); }
            // (only the best candidate of each phase is kept: two of one phase differ in their count alone, which the reads
            // cannot tell (the prune would keep the cheaper one too))
            int32_t bcj[T]; int bix[T]; int nb7 = 0;
            for (int s = 0; s < T; s++) bcj[s] = INT32_MAX;
            // (parents cheapest first, so that the bound (rb) is tight early; a parent, a k whose least possible total is
            // over it is skipped)
            int ord7[MAXH]; const int np7 = t->nh;
            for (int i = 0; i < np7; i++) { int j = i; while (j > 0 && cpre[ord7[j - 1]] > cpre[i]) { ord7[j] = ord7[j - 1]; j--; } ord7[j] = i; }
            const int m2 = t->c7m2[c7u], m1 = t->c7m1[c7u];
            for (int ii = 0; ii < np7; ii++) {
                const int i = ord7[ii];
                const hyp_t *p = &t->h[i]; const int c = cpre[i]; if (c > ccut) continue;
                if (c + m1 + m2 + lbf > rb + t->thr) break;
                int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * (jb - 1 - p->j0)));
                const double x0 = (c7P - ((double)nl * T + pl)) / 7.0;
                for (int kk = 0; kk <= 2 * t->c7kr; kk++) {
                    const int k = kk & 1 ? (kk + 1) / 2 : -(kk / 2);   // (0, 1, -1, 2, -2, ..)
                    const double x1 = x0 - (double)k * T / 7.0; const int i1 = (int)floor(x1) - 4 * C7LO;
                    if (i1 < 0 || i1 >= C7X || c7s1[i1] >= G53OFF) continue;
                    const int c1 = c + c7s1[i1] + (k ? t->c7k * (k < 0 ? -k : k) : 0);
                    if (c1 + m2 + lbf > rb + t->thr) continue;
                    // (the first read anywhere in each likely g2 tick, every 1/7 cycle (so that a count one off never has a phase the
                    // others lack: they are one phase); the parent's 2-cycle lattice only as good as its phase: a small price off it)
                    for (int oi = 0; oi < C7N; oi++) {
                        const int b2 = ord[oi], cb = c1 + c7q2[b2]; if (cb + lbf > rb + t->thr || c7q2[b2] >= G53OFF) break;
                        const int u0 = (int)ceil(7.0 * (x1 + 4.0 * (C7LO + b2))), u1 = (int)ceil(7.0 * (x1 + 4.0 * (C7LO + b2 + 1)));
                        int64_t nn = nl + k; int pp = pl; ADV(nn, pp, (uint32_t)u0);
                        for (int du = u0; du < u1; du++, pp = pp + 1 == T ? (nn++, 0) : pp + 1) {
                            const int i2 = (int)floor(du / 7.0 - x1) - 4 * C7LO; if (i2 < 0 || i2 >= C7X) continue;
                            const int lo = du % 14, dl = lo < 7 ? lo : 14 - lo, cs = c1 + c7s2[i2] + dl * QC / 4;
                            if (cs + lbf > rb + t->thr) continue;
                            if (la0[pp] == INT16_MIN) la0[pp] = (int16_t)mask_sum(t, jb, lab, pp);
                            const int cj = cs + la0[pp]; if (cj > rb + t->thr || cj >= bcj[pp]) continue;
                            if (cj < rb) rb = cj;
                            if (bcj[pp] == INT32_MAX) bix[pp] = nb7++;
                            bcj[pp] = cj; hyp_t *q = &H[bix[pp]]; q->nat = nn; q->ph = (int16_t)pp; q->j0 = jb; q->L = (int8_t)gf; q->cost = cs; q->cj = cj;
                            q->ev = (int16_t)(du / 7 < 32000 ? du / 7 : 32000); q->sh = (int8_t)(k ? 99 : 0); q->kf = (int8_t)k; q->nb = 0; q->bw = p->bw; q->wid = p->wid; q->bc = 1;
                            q->node = -2; q->par = p->node;
                        }
                    }
                }
            }
            nh = nb7;
            t->c7fb = nh ? 0 : t->c7fb + 1;
            if (t->c7fb >= 3) { dl5_reset(&t->c7); t->c7fb = 0; t->c7off = 0; t->st.c7_lost++; }   // (lost: the line anew at a unit start)
            if (!nh) {
                t->st.c7_fb++;
                if (t->dbg == 11) { int bi = 0; for (int i = 1; i < t->nh; i++) if (cpre[i] < cpre[bi]) bi = i;
                    const hyp_t *p = &t->h[bi]; int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * (jb - 1 - p->j0)));
                    fprintf(stderr, "c7 fallback %lld U %d B %d x0 %.2f nh %d\n", (long long)(t->src0 + jb), segU[sg], isB, (c7P - ((double)nl * T + pl)) / 7.0, t->nh); }
            }
        }
        if (nh) {
        } else if (anch) {
            // (level 5: the unit's first read where its stamp says, less the cadence's uncertainty; from each parent the
            // gaps on its own 2-cycle lattice (its phase is the evidence's, finer than the stamp's), a count put right
            // where that is likelier)
            t->st.l5_bc++;
            const double Pj = dl5_pred(&t->l5, sT) - 7.0 * dl5_cyc_to((int)(sS - jb), isB);
            const int glo = isB ? -24 : -4;
            // (a count put right by up to 3 native samples first; if no parent reaches the stamp so, any count from the
            // parents near the best: a B unit without a stamp before can slip by more)
            for (int pass = 0; pass < 2 && nh == 0; pass++)
            for (int i = 0; i < t->nh; i++) {
                const hyp_t *p = &t->h[i]; const int c = cpre[i]; if (c > (pass ? cmin + t->thr : ccut)) continue;
                int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * (jb - 1 - p->j0)));
                const double x0 = (Pj - ((double)nl * T + pl)) / 7.0;   // (the gap the stamp says, cycles, for this parent's count)
                const int k0 = (int)floor((x0 - (double)(Gmax - 2)) * 7.0 / T), k1 = (int)ceil((x0 - 92.0 - glo) * 7.0 / T);
                for (int k = k0; k <= k1 && k <= k0 + 40; k++) {
                    const double xk = x0 - (double)k * T / 7.0; if (!pass && (k < -3 || k > 3)) continue;
                    for (int G = 2 * (int)ceil((xk + glo) / 2); G <= xk + 4.0 && nh + nv < MAXH; G += 2) {
                        if (G < 92 || G >= Gmax || (l4 && gpr[G] >= G53OFF)) continue;
                        hyp_t *q = &H[nh++]; int64_t nn = nl + k; int pp = pl; ADV(nn, pp, 7 * G); q->nat = nn; q->ph = (int16_t)pp; q->j0 = jb; q->L = (int8_t)gf;
                        q->cost = c + gpr[G] + l5_off_cost(G - xk, isB) + (k ? L5_KPEN + (pass ? QC * (k < 0 ? -k : k) / 2 : 0) : 0);
                        if (la0[pp] == INT16_MIN) la0[pp] = (int16_t)mask_sum(t, jb, lab, pp);
                        q->cj = q->cost + la0[pp]; q->ev = (int16_t)G; q->sh = (int8_t)(k ? 99 : 0); q->kf = (int8_t)(k < -100 ? -100 : k > 100 ? 100 : k); q->nb = 0; q->bw = p->bw; q->wid = p->wid; q->bc = 1;
                        q->node = -2; q->par = p->node;
                        if (q->cj > rb + t->thr) { nh--; nv++; } else if (q->cj < rb) rb = q->cj;
                    }
                }
                if (t->dbg == 9 && c == cmin) fprintf(stderr, "anch jb %lld B %d aB %d x0 %.2f k0 %d k1 %d nh %d nv %d\n", (long long)(t->src0 + jb), isB, afterB, x0, k0, k1, nh, nv);
            }
        } else
        for (int i = 0; i < t->nh; i++) {
            const hyp_t *p = &t->h[i]; const int cnt = (int)(jb - 1 - p->j0);
            const int c = cpre[i]; if (c > ccut) continue;
            int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * cnt));
            for (int G = 92; G < Gmax && nh + nv < MAXH; G += 2) {
                if (l4 && gpr[G] >= G53OFF) continue;  // (gaps the radio never made)
                hyp_t *q = &H[nh++]; int64_t nn = nl; int pp = pl; ADV(nn, pp, 7 * G); q->nat = nn; q->ph = (int16_t)pp; q->j0 = jb; q->L = (int8_t)gf;
                q->cost = c + gpr[G] + (guarded && G != 96 ? 6 * QC : 0);
                if (la0[pp] == INT16_MIN) la0[pp] = (int16_t)mask_sum(t, jb, lab, pp);
                q->cj = q->cost + la0[pp]; q->ev = (int16_t)G; q->sh = 0; q->nb = 0; q->bw = p->bw; q->wid = p->wid; q->bc = 1;
                q->node = -2; q->par = p->node;
                if (q->cj > rb + t->thr) { nh--; nv++; } else if (q->cj < rb) rb = q->cj;
            }
            // off the 2-cycle lattice (the path's lattice is only as good as its start): a way back
            for (int u = -6; u <= 6 && nh + nv < MAXH; u++) {
                if (!u) continue;
                hyp_t *q = &H[nh++]; int64_t nn = nl; int pp = pl; ADV(nn, pp, 7 * (c7 ? 192 : 96) + u); q->nat = nn; q->ph = (int16_t)pp; q->j0 = jb; q->L = (int8_t)gf; q->cost = c + SHIFT_PR;
                if (la0[pp] == INT16_MIN) la0[pp] = (int16_t)mask_sum(t, jb, lab, pp);
                q->cj = q->cost + la0[pp]; q->ev = (int16_t)(c7 ? 192 : 96); q->sh = (int8_t)u; q->nb = 0; q->bw = p->bw; q->wid = p->wid; q->bc = 1;
                q->node = -2; q->par = p->node;
                if (q->cj > rb + t->thr) { nh--; nv++; } else if (q->cj < rb) rb = q->cj;
            }
        }
    }
    nh = prune(t, nh, all ? T : b5 && anch && t->mbb ? t->mbb : Mb, jb, nh + nv);
    if (c7 && nh && !all) {
        // (level 7: the line follows the chosen first read where it is in the usual tick (24: 96 .. 100 cycles after the
        // counter; aimed at 98); anchored at a unit start; dropped after 6 counts put right the same way in a row)
        int bi = 0; for (int i = 1; i < nh; i++) if (t->h[i].cj < t->h[bi].cj) bi = i;
        const hyp_t *b = &t->h[bi]; const double P = (double)b->nat * T + b->ph;
        if (!t->c7.have) { if (segU[sg]) { c7_update(&t->c7, segC[sg], P - 7.0 * 98); t->st.c7_anc++; } }
        else if (c7a) {
            const double x2 = (P - c7P) / 7.0; t->st.c7_res = x2;
            if (t->dbg == 11) fprintf(stderr, "c7 %lld U %d B %d x2 %.2f G %d k %d bc %d nh %d C %lld P %.1f p0 %.1f t0 %lld\n", (long long)(t->src0 + jb), segU[sg], isB, x2, b->ev, b->bc && b->sh == 99 ? b->kf : 0, b->bc, nh, (long long)segC[sg], P, t->c7.p0, (long long)t->c7.t0);
            if (b->bc && b->sh == 99) t->st.c7_fix++;
            const int ks = b->bc && b->sh == 99 ? (b->kf > 0 ? 1 : -1) : 0;
            t->c7off = !ks ? 0 : (t->c7off > 0) == (ks > 0) && t->c7off ? t->c7off + ks : ks;
            if (t->c7off >= 6 || t->c7off <= -6) { dl5_reset(&t->c7); t->c7off = 0; t->st.c7_lost++; }
            else if (x2 >= 94 && x2 < 102) c7_update(&t->c7, segC[sg], P - 7.0 * 98);
        }
    }
    if (anch && !cold && nh && t->l5_us >= 0 && t->l5_retro) {
        // (level 5: the unit before had no stamp, so its count came from the gap the search took at its start (after a
        // B unit 96 cycles in only ~40 %), and this unit's stamp says it was k native samples off: the unit before's
        // nodes are put right too (its reads are still held back: DTL4_L5LAG))
        int bi = 0; for (int i = 1; i < nh; i++) if (t->h[i].cj < t->h[bi].cj) bi = i;
        const hyp_t *b = &t->h[bi];
        if (b->sh == 99 && b->kf) {
            int nn = 0;
            for (int32_t id = b->par; id >= 0 && !nd_gone(t, id) && nn < 2048; nn++) {
                node_t *nd = &t->pool[id & (NPOOL - 1)];
                if (nd->j0 < t->l5_us || nd->j0 < t->ej) break;
                nd->nat += b->kf; id = nd->parent;
            }
            t->st.l5_retro++;
        }
    }
    if (l4 && in->level >= 5) t->l5_us = stamped ? -1 : jb;
    SPLIT(22, "tl4 block change");
    // ---- the long spacings
    for (;;) {
        int64_t J = INT64_MAX;
        for (int i = 0; i < nh; i++) { const int64_t e = t->h[i].j0 + t->h[i].L; if (e < J) J = e; }
        const int sev = spend && sS <= J; if (sev) J = sS;   // (level 5: the stamped read is an event of its own)
        if (J >= se) break;
        int n2 = 0; H = t->h2; nv = 0; int32_t rb = INT32_MAX - 1000000;
        // every branch is weighed with the reads that follow it (LA of them, or to the unit's end; a B unit: up to its
        // next long spacing), so a wrong spacing is gone at once and never branches itself
        const int lag = isB ? GLB - 1 : LA;
        const int la = se - 1 - J < lag ? (int)(se - 1 - J) : lag;
        static int lbx = -1; if (lbx < 0) { const char *e_ = getenv("TL4_LB"); lbx = e_ ? atoi(e_) : 1; }
        const int lx = isB && lbx ? (se - 1 - J < 2 * GLB - 1 ? (int)(se - 1 - J) : 2 * GLB - 1) : la;   // (B: across the next spacing)
        static int nrt = -1; if (nrt < 0) { const char *e_ = getenv("TL4_NORETRO"); nrt = e_ ? atoi(e_) : 0; }
#define LOOK(j_, n_, s_) (isB && lbx ? look_b(t, j_, n_, s_) : mask_sum(t, j_, n_, s_))
        // (mode 43: the block's first four long spacings carry the probes; mode 53 auto: the long spacings in the unit's
        // guard window, 170 .. 45 reads before its end, some of them; there 48 is usual and 34 cheap)
        const int pw53 = p53 && J >= segE[sg] - 170 && J < segE[sg] - 45;
        const int u0g = (probes && J - g0 < 126) || pw53 ? 48 : 34, palt = pw53 ? QC : 13 * QC / 2;
        const int gw = busy_in(t, in->first + (uint32_t)(J - g0)), wid = gw ? t->bwi[gw - 1] : 0, bud = gw ? t->bwb[gw - 1] : 0;
        const int qz = !gw && (quiet_in(t, in->first + (uint32_t)(J - g0))   // (quiet: the usual spacing only)
                               || (t->lv5 && t->q5on && !isB && !pw53 && quiet_in5(t, in->first + (uint32_t)(J - g0))));
        t->st.qsp += qz;
        t->st.bwin += gw != 0;
#define BUSY(p_) (gw && busy_cnt(p_, wid) < bud ? t->busy : 0)
#define SPENT(p_) (t->bhard && gw && u0g == 34 && busy_cnt(p_, wid) >= bud)
#define P48(p_) (gw && busy_cnt(p_, wid) < bud ? t->bpr : 13 * QC / 2)   // (the price of 48 where 34 is the usual)
#define PZ(z_, ux_, p_) ((z_) == 4 ? ((ux_) == 34 ? P48(p_) : palt) : sz_pr(z_))
        if (sev) {
            // (level 5: every hypothesis' group ends before the stamped read: the CPU's slot; its length from the stamp)
            const int64_t cT = sT; t->st.l5_st++;
            si++; spend = si < sie; if (spend) { sS = stS[si]; sT = stT[si]; }   // (level 8: the next one)
            const int lh = t->l5.have; const double Pp = lh ? dl5_pred(&t->l5, cT) : 0;
            static const int16_t SL0[5] = {48, 50, 52, 56, 60};
            for (int i = 0; i < nh; i++) {
                const hyp_t *p = &t->h[i]; const int cnt = (int)(J - 1 - p->j0);
                const int c = p->cost + (cnt > 0 ? mask_sum(t, p->j0, cnt, p->ph) : 0);
                int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * cnt));
                const double x = lh ? (Pp - ((double)nl * T + pl)) / 7.0 : 0;   // (cycles from read J - 1 to the stamp)
                const int k0 = lh ? (int)lrint((x - 49.0) * 7.0 / T) : 0;
                for (int k = k0 - (lh ? 1 : 0); k <= k0 + (lh ? 1 : 0); k++) {
                    const double sz = x - (double)k * T / 7.0; const int sze = 2 * (int)lrint(sz / 2);
                    for (int d = 0; d < (lh ? 3 : 5); d++) {
                        const int s2 = lh ? sze + 2 * d - 2 : SL0[d]; if (s2 < 44 || s2 > 62) continue;
                        const uint32_t qn = (uint32_t)pl + 7u * (uint32_t)s2; const int kk = (int)(qn / T), phn = (int)(qn % T);
                        const int cs = c + (t->l5.rig && isB && t->l8sl ? (s2 == 48 ? 0 : s2 < 48 ? 5 * QC : t->l8sl) : l5_slot_pr(s2)) + ev_cost(t, J, kk) + (lh ? l5_res_pr(sz - s2) + (k ? L5_KPEN : 0) : 0);
                        const int cj = cs + LOOK(J, lx, phn);
                        if (cj > rb + t->thr) { nv++; continue; }
                        if (cj < rb) rb = cj;
                        hyp_t *q = &H[n2++]; q->nat = nl + kk + k; q->ph = (int16_t)phn; q->j0 = J; q->L = (int8_t)gl; q->cost = cs; q->cj = cj;
                        q->ev = (int16_t)s2; q->sh = (int8_t)(k ? 99 : 0); q->bc = 0; q->nb = 0; q->bw = p->bw; q->wid = p->wid; q->node = -2; q->par = p->node;
                        if (t->l5.rig) q->kf = (int8_t)k;
                        if (n2 + nv + 4 >= MAXH) break;
                    }
                }
            }
            if (!n2) continue;                            // (nothing reached it: as without the stamp)
            nh = prune(t, n2, all ? T : M, J, n2 + nv);
            {   // the line follows the path chosen here
                int bi = 0; for (int i = 1; i < nh; i++) if (t->h[i].cj < t->h[bi].cj) bi = i;
                const hyp_t *b = &t->h[bi]; const double P = (double)b->nat * T + b->ph;
                if (lh) {
                    t->st.l5_res = (P - Pp) / 7.0; t->st.l5_fix += b->sh == 99;
                    if (t->dbg == 8) fprintf(stderr, "l5 S %lld B %d r %d res %.2f slot %d fix %d nh %d best cj %d\n", (long long)(t->src0 + J), isB, (int)(J - jb), (P - Pp) / 7.0, b->ev, b->sh == 99, nh, b->cj);
                    const int odd = b->ev != 48 && b->ev != 50; t->st.l5_odd += odd;
                    t->l5.off = odd ? t->l5.off + 1 : 0;
                    if (t->l5.off >= 6) { dl5_reset(&t->l5); t->st.l5_lost++; }
                    else dl5_update(&t->l5, cT, P);
                    if (t->l5.rig && t->l8retro && b->sh == 99 && b->kf && b->node >= 0) l8_retro(t, b, pJ);
                } else { dl5_update(&t->l5, cT, P); t->st.l5_anc++; }
            }
            pJ = J; wide -= gl;
            if (isB && t->lv5 && t->dpb && !all && !p53 && nh > 0) { t->nh = nh; nh = dpb_run(t, J, se); break; }   // (the rest of the unit: dpb_run)
            if (isB && t->lv5 && t->dpb && t->dpba && !all && p53 && nh > 0) {
                // (antenna AUTO: the radio probes the other chain in the unit's guard window, 170 .. 45 reads before its end,
                // where 48 spacings come that the Viterbi does not model: it runs up to the window, the beam on from there.
                // Without this every AUTO B unit went through the beam alone: ~4.4x the plan's time a second of chain B on
                // the live dd8 runaway recordings. DTL4_DPBA=0: the beam alone, as before)
                const int64_t de = segE[sg] - 170 < se ? segE[sg] - 170 : se;
                if (de - J >= t->dpba) { t->nh = nh; nh = dpb_run(t, J, de); t->st.dpba++; continue; }
            }
            continue;
        }
        if (isB && t->bcoast && nh > 1 && !all && !noisy) {
            // (B units, level 5: the best path leads every other by bcoast: it alone goes on (the stamps put a count right))
            int bi = 0; for (int i = 1; i < nh; i++) if (t->h[i].cj < t->h[bi].cj) bi = i;
            int lead = 1; for (int i = 0; i < nh && lead; i++) if (i != bi && t->h[i].cj < t->h[bi].cj + t->bcoast) lead = 0;
            if (lead) { if (bi) t->h[0] = t->h[bi]; nh = 1; t->st.bcoast++; }
        }
        const int nfloor = neg_sum(t, J, lx + 1);        // no path costs less than this over reads J .. J + la
        const int l8on = t->l5.rig && t->l8tgt && t->l5.have && spend && sS > J; const double Pt = l8on ? dl5_pred(&t->l5, sT) : 0;
#define TG(P0_, j0_, e1_) (l8on ? l8_tgt(t, Pt, sS, (P0_), (j0_), (e1_), gl) : 0)
        // one hypothesis left and the usual spacing fits: no search. In a quiet stamp spacing (qz) also in noise and
        // whether it fits or not: the search would try the usual spacing and the 28-read group only (nothing else is
        // tried there), and with one hypothesis that is this, cost for cost (the costs are relative), so the same result
        if (nh == 1 && (!noisy || qz) && !all && !(gw && busy_cnt(&t->h[0], wid) < bud)) {
            hyp_t *p = &t->h[0]; const int cnt = p->L - 1, u0 = busy_u0(p, u0g, BUSY(p));
            int64_t nl = p->nat; int pl = p->ph; ADV(nl, pl, (uint32_t)(S24 * cnt));
            const uint32_t qn = (uint32_t)pl + 7u * (uint32_t)u0; const int phn = (int)(qn % T);
            const int e0 = ev_cost(t, J, (int)(qn / T)), look = LOOK(J, lx, phn);
            const int tg0 = l8on ? TG((double)(nl + (int64_t)(qn / T)) * T + phn, J, J + gl) : 0;
            if ((qz || e0 + look - nfloor <= (l8on && tg0 <= QC ? t->l8fit : t->fit)) && !(l8on && tg0 > 2 * QC)) {
                int64_t n2a = p->nat; int pa = p->ph; ADV(n2a, pa, (uint32_t)(S24 * (cnt - 2)));
                const uint32_t qr = (uint32_t)pa + 7u * (uint32_t)u0;
                const int pb = pa + 43 >= T ? pa + 43 - T : pa + 43, p2 = (int)(qr % T), p3 = p2 + 43 >= T ? p2 + 43 - T : p2 + 43;
                const int n1 = pa >= T - 43 ? ev_cost(t, J - 2, 2) : 0, n2_ = pb >= T - 43 ? ev_cost(t, J - 1, 2) : 0;
                const int e2 = ev_cost(t, J - 2, (int)(qr / T)), r1 = p2 >= T - 43 ? ev_cost(t, J - 1, 2) : 0, r2 = p3 >= T - 43 ? ev_cost(t, J, 2) : 0;
                int fits = isB || L28_PR + e2 + r1 + r2 - (n1 + n2_ + e0) >= RETRO_LIM;
                if (isB && p->L == GLB && !nrt) {                // (B: no shorter group (d = 1 .. 4) about as good: reads J - d .. J tell)
                    const int b0 = mask_sum(t, p->j0, cnt, p->ph) + e0;
                    for (int d = 1; d <= 4 && fits; d++) {
                        int64_t na = p->nat; int pa2 = p->ph; ADV(na, pa2, (uint32_t)(S24 * (cnt - d)));
                        const uint32_t q2 = (uint32_t)pa2 + 7u * (uint32_t)u0;
                        const int alt = mask_sum(t, p->j0, cnt - d, p->ph) + t->lbpr[d] + ev_cost(t, J - d, (int)(q2 / T)) + mask_sum(t, J - d, d, (int)(q2 % T));
                        if (alt - b0 < RETRO_LIM) fits = 0;
                    }
                }
                if (fits) {
                    p->node = new_node(t, p->node, nl + qn / T, phn, J, gl, u0, 0, 0);
                    p->nat = nl + qn / T; p->ph = (int16_t)phn; p->j0 = J; p->L = (int8_t)gl; p->cost = 0; p->ev = (int16_t)u0; p->sh = 0; p->bc = 0; p->nb = busy_nb(p, u0g, u0); busy_w(p, p, gw, wid, u0g, u0); t->st.coast++;
                    continue;
                }
                t->st.search[3]++;
            } else t->st.search[2]++;
        } else t->st.search[nh > 1 ? 0 : 1]++;
        int32_t *const pc = dtl4_work_get()->pc; int32_t pbest = INT32_MAX;
        for (int i = 0; i < nh; i++) {                   // the cost through each group's last read
            const hyp_t *p = &t->h[i]; if (p->j0 + p->L != J) continue;
            pc[i] = p->cost + mask_sum(t, p->j0, p->L - 1, p->ph); if (pc[i] < pbest) pbest = pc[i];
        }
        // the rare spacings only for the hypotheses near the best (all of them in noise and after a start)
        const int32_t rare_lim = pbest + (noisy || all ? 16 : 6) * QC;
        for (int i = 0; i < nh; i++) {
            const hyp_t *p = &t->h[i]; const int ph = p->ph;
            if (p->j0 + p->L != J) {
                // (its own long spacing comes before the others' reads end: weighed with its best spacing there)
                const int64_t e = J + lx, nx = p->j0 + p->L; int cj;
                if (e < nx) cj = p->cost + mask_sum(t, p->j0, (int)(e - p->j0), ph);
                else {
                    int64_t nl = p->nat; int pl = ph; ADV(nl, pl, (uint32_t)(S24 * (p->L - 1))); int bz = INT32_MAX;
                    const int pwx = p53 && nx >= segE[sg] - 170 && nx < segE[sg] - 45;
                    const int ux = busy_u0(p, (probes && nx - g0 < 126) || pwx ? 48 : 34, BUSY(p)), spent = SPENT(p) && ux == 34;
                    static int nxz = -1; if (nxz < 0) { const char *e_ = getenv("TL4_NXZ"); nxz = e_ ? atoi(e_) : 1; }   // (B units: a hypothesis whose own spacing comes later is weighed with the usual spacing there only; TL4_NXZ=5 all: 28 % of the B search, k wrong 2.88 -> 2.80 % on mr100)
                    for (int z = 0; z < (qz ? 1 : isB && nxz < NSZ ? nxz : isB ? NSZ : t->nsz); z++) {
                        const int sx = sz_cy(z, ux); if (spent && (sx == 48 || sx == 50)) continue;
                        const uint32_t qn = (uint32_t)pl + 7u * (uint32_t)sx; const int k = (int)(qn / T);
                        const int cz = PZ(z, ux, p) + ev_cost(t, nx, k) + LOOK(nx, (int)(e - nx), (int)(qn % T));
                        if (cz < bz) bz = cz;
                    }
                    cj = p->cost + mask_sum(t, p->j0, p->L - 1, ph) + bz;
                }
                cj += TG((double)p->nat * T + ph, p->j0, p->j0 + p->L);
                if (cj > rb + t->thr) { nv++; continue; }
                if (cj < rb) rb = cj;
                hyp_t *q = &H[n2++]; *q = *p; q->cj = cj; continue;
            }
            const int cnt = p->L - 1; const int c = pc[i], u0 = busy_u0(p, u0g, BUSY(p));
            int64_t nl = p->nat; int pl = ph; ADV(nl, pl, (uint32_t)(S24 * cnt));
            int nz = 1, rare = 0;
            for (int z = 0; z < nz && n2 + nv + 2 < MAXH; z++) {
                if (((z >= 1 && z <= 3) || z == 5) && (!rare || (isB && t->bsz))) continue;      // (in a window: the other of 34 / 48 only, unless as below)
                if (z == 5 && isB) continue;                                // (the 40s: A units only)
                if (z == 4 && isB && t->lv5 && !t->b48 && !pw53) continue;   // (level 5, B units: a 48 only at the stamp's slot)
                const int sz = sz_cy(z, u0); const uint32_t qn = (uint32_t)pl + 7u * (uint32_t)sz; const int k = (int)(qn / T), phn = (int)(qn % T);
                if (SPENT(p) && (sz == 48 || sz == 50)) continue;   // (a window's budget spent: no more 48s there)
                const int e0 = ev_cost(t, J, k), look = LOOK(J, lx, phn) + TG((double)(nl + k) * T + phn, J, J + gl);
                const int cc = c + PZ(z, u0, p) + e0;
                if (cc + look > rb + t->thr) nv++;
                else {
                    if (cc + look < rb) rb = cc + look;
                    hyp_t *q = &H[n2++]; q->nat = nl + k; q->ph = (int16_t)phn; q->j0 = J; q->L = (int8_t)gl; q->cost = cc; q->cj = cc + look;
                    q->ev = (int16_t)sz; q->sh = 0; q->bc = 0; q->nb = busy_nb(p, u0g, sz); busy_w(q, p, gw, wid, u0g, sz); q->node = -2; q->par = p->node;
                }
                // the rare spacings: only from a hypothesis near the best, and only where the usual one does not
                // already fit the reads after it about as well as anything could (no path costs less than nfloor)
                if (z == 0 && c <= rare_lim && !qz) { rare = noisy || all || e0 + look - nfloor > t->fit || pw53; if (rare || BUSY(p)) nz = isB ? NSZ : t->nsz; }
            }
            if (isB && c <= rare_lim && p->L == GLB && !nrt) {   // B: the group was d = 1 .. 4 reads shorter (its long spacing at J - d)
                static int rgate = -1; if (rgate < 0) { const char *e_ = getenv("TL4_RGATE"); rgate = e_ ? atoi(e_) : 1; }
                const int b0r = c + ev_cost(t, J, (int)(((uint32_t)pl + 7u * (uint32_t)u0) / T));   // (the usual: its long spacing at J)
                for (int d = 1; d <= 4 && n2 + nv < MAXH; d++) {
                    int64_t na = p->nat; int pa = ph; ADV(na, pa, (uint32_t)(S24 * (cnt - d)));
                    const uint32_t qr = (uint32_t)pa + 7u * (uint32_t)u0; const int k2 = (int)(qr / T), p2 = (int)(qr % T);
                    // (as the A units' 28: only where reads J - d .. J tell for it, by RETRO_LIM, prior included)
                    if (rgate && p->cost + mask_sum(t, p->j0, cnt - d, ph) + t->lbpr[d] + ev_cost(t, J - d, k2) + mask_sum(t, J - d, d, p2) - b0r >= RETRO_LIM) continue;
                    hyp_t *q = &H[n2++]; q->nat = na + k2; q->ph = (int16_t)p2; q->j0 = J - d; q->L = (int8_t)gl;
                    q->cost = p->cost + mask_sum(t, p->j0, cnt - d, ph) + t->lbpr[d] + ev_cost(t, J - d, k2);
                    q->cj = q->cost + (lbx ? look_b(t, J - d, lx + d, p2) : mask_sum(t, J - d, la + d < 31 ? la + d : 31, p2)) + TG((double)(na + k2) * T + p2, J - d, J - d + gl);
                    q->ev = (int16_t)u0; q->sh = (int8_t)(15 - d); q->bc = 0; q->nb = busy_nb(p, u0g, u0); busy_w(q, p, gw, wid, u0g, u0); q->node = -2; q->par = p->node;
                    if (q->cj > rb + t->thr) { n2--; nv++; } else if (q->cj < rb) rb = q->cj;
                }
            } else if (!isB && c <= rare_lim && n2 + nv < MAXH) {            // the group was 2 reads shorter: its long spacing came at J - 2
                // (from read J on the two are the same: only reads J - 2 .. J tell)
                int64_t n2a = p->nat; int pa = ph; ADV(n2a, pa, (uint32_t)(S24 * (cnt - 2)));
                const uint32_t qr = (uint32_t)pa + 7u * (uint32_t)u0; const int k2 = (int)(qr / T);
                const int pb = pa + 43 >= T ? pa + 43 - T : pa + 43, p2 = (int)(qr % T), p3 = p2 + 43 >= T ? p2 + 43 - T : p2 + 43;
                const int n1 = pa >= T - 43 ? ev_cost(t, J - 2, 2) : 0, n2_ = pb >= T - 43 ? ev_cost(t, J - 1, 2) : 0;
                const int e2 = ev_cost(t, J - 2, k2), r1 = p2 >= T - 43 ? ev_cost(t, J - 1, 2) : 0, r2 = p3 >= T - 43 ? ev_cost(t, J, 2) : 0;
                const int en = ev_cost(t, J, (int)(((uint32_t)pl + 7u * (uint32_t)u0) / T));
                if (L28_PR + e2 + r1 + r2 - (n1 + n2_ + en) < RETRO_LIM) {
                    hyp_t *q = &H[n2++]; q->nat = n2a + k2; q->ph = (int16_t)p2; q->j0 = J - 2; q->L = (int8_t)gl;
                    q->cost = c - n1 - n2_ + L28_PR + e2;
                    q->cj = q->cost + mask_sum(t, J - 2, la + 2, p2) + TG((double)(n2a + k2) * T + p2, J - 2, J - 2 + gl);
                    q->ev = (int16_t)u0; q->sh = 28; q->bc = 0; q->nb = busy_nb(p, u0g, u0); busy_w(q, p, gw, wid, u0g, u0); q->node = -2; q->par = p->node;
                    if (q->cj > rb + t->thr) { n2--; nv++; } else if (q->cj < rb) rb = q->cj;
                }
            }
        }
#undef BUSY
#undef LOOK
#undef P48
#undef SPENT
#undef PZ
#undef TG
        wide -= gl;
        nh = prune(t, n2, all ? T : wide > 0 ? Mb : M, J, n2 + nv);
    }
    t->nh = nh;                                          // (the next unit's block change branches from these)
    }
    t->thr = thr0;
    t->prev_b = segB[nseg - 1];
    if (t->dbg == 5) { fprintf(stderr, "end:"); for (int i = 0; i < nh; i++) fprintf(stderr, " [c %d ph %d nx %d ev %d sh %d]", t->h[i].cost, ph_after(t->h[i].ph, gend - 1 - t->h[i].j0), (int)(t->h[i].j0 + t->h[i].L - gend), t->h[i].ev, t->h[i].sh); fputc(10, stderr); }
    if (t->have_f64) t->f64 += (int32_t)(in->first - t->f32); else { t->f64 = in->first; t->have_f64 = 1; }
    t->f32 = in->first;
    t->nh = nh; t->g0 = gend; t->src0 = t->f64 - g0; t->xg0 = g0;
    if (cold) t->ej = g0;                                // (the reads held back from before the break are dropped)
    SPLIT(23, "tl4 search");
    const double c2 = t->timing ? cpu_ns() : 0;
    // (level 5 with stamps: the reads are given out a frame late (DTL4_L5LAG, 4096 reads, ~0.25 ms): a unit without a
    // stamp is decided with the next unit's, which says what the gap before it and its count were)
    const int l5x = l4 && in->level >= 5 && t->l5on && !c7;   // (level 7: no lag, nothing is put right afterwards)
    const int m = emit(t, gend - (l5x ? t->l5lag : LAG), o, xo, xcap);
    SPLIT(24, "tl4 emit");
    {   // the last xhn reads for the next frame's output (HB; level 5: XH)
        const int ha = in->has_ang, xh = l5x ? XH : HB;
        if (xh != t->xhn) { memset(t->xt, 0, sizeof t->xt); memset(t->at, 0, sizeof t->at); t->xhn = xh; }
        // (only the frame's reads not given out: emit takes no read before ej)
        int64_t j = gend - xh; if (j < g0) j = g0; if (j < t->ej) j = t->ej;
        while (j < gend) {
            const int i = (int)(j & (XR - 1)); const int c = XR - i < gend - j ? XR - i : (int)(gend - j);
            memcpy(t->xt + i, in->x + (j - g0), 2 * (size_t)c); if (ha) memcpy(t->at + i, in->ang + (j - g0), 2 * (size_t)c); j += c;
        }
        t->xg0 = gend; t->xf = NULL; t->af = NULL;
        memcpy(t->hdc, t->dcb + n, HB); memcpy(t->hdc3, t->dc3b + n, HB);   // (the HB reads before the next frame)
    }
    SPLIT(25, "tl4 tail copy");
    if (t->timing) { const double c3 = cpu_ns(); t->st.ns_beam += c2 - c1; t->st.ns_out += c3 - c2; }
    t->st.hyps += (uint64_t)nh;
    // costs back to a small range
    { int32_t mn = INT32_MAX; for (int i = 0; i < nh; i++) if (t->h[i].cost < mn) mn = t->h[i].cost; for (int i = 0; i < nh; i++) t->h[i].cost -= mn; }
    t->st.frames++; t->st.reads += (uint64_t)n;
    if (t->dbg > 1) fprintf(stderr, "dtl4: frame first %u n %d cold %d hyps %d sigma %.4f out %d\n", in->first, n, cold, nh, t->sig / 65536.0, m);
    return m;
}

int dtl4_flush(dtl4_t *t, dtl4_out_t *o) { return emit(t, t->g0, o, NULL, 0); }   // (after dtl4_push: its evidence is still there)
