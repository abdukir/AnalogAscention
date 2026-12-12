// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// ---------------------------------------------------------------- stage 1, DMA stream ('AAD1', radio image variant 121c035b)
// Included by ardsp.c after the v3 stage 1 (it uses that one's options and helpers; nothing of v3 is changed).
// sessions/2026-12-04/dmastream/ENGINE_INTERFACE.md has the stream; sessions/2026-12-04/dmaengine/NOTES.md the design
// and its measurements.
//
// The radio's DMA reads one chain's tap without any pause, every ~24.77 cycles (16.15 MS/s), with no stamp per read: a
// frame's header gives the radio's cycle counter against the number of items written, so read times come from a
// smoothed line through those (ardsp_dma_plan). The tap itself runs at
//   - 22.4 MS/s (filter code 4, "wide"): each read is 1 or 2 native samples after the one before (k), on a pattern
//     fixed by the reads' timing against the native clock (7 samples every 125 cycles). The reads are not on a rigid
//     grid (bus arbitration: the timing walks by several cycles over a few hundred reads), so the pattern is found from
//     the data (dma_kvote): each step whose two candidate frequencies (k = 1, 2) differ enough against the step before
//     is "told" (decision feedback); a read-phase interval of the native clock is tracked forwards and backwards
//     through the told steps (allowing DMA_DRIFT a read) and intersected, and each step takes the k of that phase,
//     unless its own tell is clear (ARDSP_DMATOLD MHz). Residual: ~5 % of k wrong at the measured read jitter.
//   - ~11.16 MS/s (codes 0-3, "narrow"): the DMA reads 31 % of the values twice. The repeats are dropped where the
//     hold grid (followed in read units from the repeats' phase, as tools/dedup.py) says one is due, and each kept
//     sample gets the time of the hold boundary before it: one native sample a step, the alias 11.16 MHz apart (the
//     filter passes +-5.1 MHz), nothing to decide. The hold period follows the drift of the repeats' phase.
// Per step: phase advance -> frequency on the step's own alias (k = 1: 22.4 MHz, k = 2: 11.2, narrow: 11.16) inside the
// window of the levels, click repair as in v3 (ARDSP_CR=3), weak samples and the sweep hole as in v3. Then the
// frequency is integrated to phase at the native sample times and differenced over a uniform fine grid of twice the
// output rate (16.8 MS/s, each fine value the mean frequency over its 59.5 ns), filtered there (the luma filter: v3's
// response up to 4 MHz, nothing above 4.6 MHz, so the output grid's 8.4 MS/s gets no alias; the tracking path: a 357 ns
// mean as v3's three steps; chroma: v3's products and gate over a 1 us box) and taken at every second fine sample.
// The output is v3's: ardsp_smp_t on the 8.4 MS/s grid, so the tracker (stage 2) is the same for both sample paths.
#include "dma_tl.h"
#include "dma_tl4.h"
#define DMA_L4N0 4032u                             // (format level 4: samples a slot, the STREAM request's n)
#define DMA_PRE 64                                 // samples of the frame before kept in front of each frame (filter support, vote)
#define DMA_MAXS (4096 + DMA_PRE + 8)
#define DMA_FL 8                                   // luma filter: 2 DMA_FL + 1 taps on the fine grid
#define DMA_WOFF 8.93f                             // read lag against the native sample, mean (half a 22.4 MS/s sample): the CPU path's convention
#define DMA_NF (2 * 8192 + 64)                      // fine grid samples a frame, at most
struct dmaw_scratch;
struct ardsp_dscratch {
    struct dmaw_scratch *w;                                                         // (DMA wide on the timeline: dma_wide.inc)
    float a2[DMA_MAXS], f[DMA_MAXS]; uint8_t v[DMA_MAXS], stv[DMA_MAXS];          // (narrow uses only these)
    float I[DMA_MAXS], Q[DMA_MAXS], re[DMA_MAXS], im[DMA_MAXS], th[DMA_MAXS], tau[DMA_MAXS];
    uint8_t kk[DMA_MAXS], dv[DMA_MAXS], dm[DMA_MAXS];
    double ph[DMA_MAXS];
    float g[DMA_NF]; uint8_t gv[DMA_NF];
    float pr[DMA_MAXS], pi[DMA_MAXS], pw[DMA_MAXS];                    // (wide: the k vote's scratch)
};
#ifdef ARDSP_DMA_PROF                               // (tools/dmaperf: time of each pass of the work, summed; single thread)
double ardsp_dma_prof[32]; const char *ardsp_dma_prof_name[32];
static double dprof_t;
static double dprof_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e6 + (double)t.tv_nsec / 1e3; }
#ifdef DMAW_PMU
// (-DDMAW_PMU as well: the core's counters per slot (perf_event_open, this thread, user time only): cycles,
// instructions, L1D refills, back-end stall cycles, L2D refills; the box's A55 has them, a read costs a system call)
#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <unistd.h>
double ardsp_dma_pmu[32][5]; static uint64_t dpmu_last[5]; static int dpmu_fd = -2;
int ardsp_pmu_read(uint64_t *v) {
    if (dpmu_fd == -2) {
        static const uint32_t ty[5] = {PERF_TYPE_HARDWARE, PERF_TYPE_HARDWARE, PERF_TYPE_RAW, PERF_TYPE_RAW, PERF_TYPE_RAW};
        static const uint64_t cf[5] = {PERF_COUNT_HW_CPU_CYCLES, PERF_COUNT_HW_INSTRUCTIONS, 0x03, 0x24, 0x17};
        dpmu_fd = -1;
        for (int i = 0; i < 5; i++) {
            struct perf_event_attr a; memset(&a, 0, sizeof a); a.size = sizeof a; a.type = ty[i]; a.config = cf[i];
            a.exclude_kernel = 1; a.exclude_hv = 1; a.read_format = PERF_FORMAT_GROUP;
            const int fd = (int)syscall(SYS_perf_event_open, &a, 0, -1, i ? dpmu_fd : -1, 0);
            if (fd < 0) { fprintf(stderr, "dmaperf: perf_event_open %d failed\n", i); break; }
            if (!i) dpmu_fd = fd;
        }
    }
    if (dpmu_fd < 0) return 0;
    struct { uint64_t nr, val[5]; } r;
    if (read(dpmu_fd, &r, sizeof r) != (ssize_t)sizeof r) return 0;
    memcpy(v, r.val, sizeof r.val); return 1;
}
static void dpmu_mark(int k) { uint64_t v[5]; if (ardsp_pmu_read(v)) { if (k >= 0) for (int i = 0; i < 5; i++) ardsp_dma_pmu[k][i] += (double)(v[i] - dpmu_last[i]); memcpy(dpmu_last, v, sizeof v); } }
#else
#define dpmu_mark(k) ((void)0)
#endif
#define DPROF0() (dprof_t = dprof_now(), dpmu_mark(-1))
#define DPROF(k, nm) do { const double t_ = dprof_now(); ardsp_dma_prof[k] += t_ - dprof_t; dprof_t = t_; ardsp_dma_prof_name[k] = nm; dpmu_mark(k); } while (0)
#else
#define DPROF0() ((void)0)
#define DPROF(k, nm) ((void)0)
#endif
// ARDSP_DMATL=0: not the timeline layer (dma_tl.c; docs/DECODER_INTERFACE.md) for the narrow hold count, the counts below
static int dma_tl_on(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMATL") || atoi(getenv("ARDSP_DMATL")) != 0; return v; }
static int dmaw_on(void); static int dma_nsw_on(void); static int dma_nsw_dbg(void);
static FILE *dma_dumpf(void) { static int o = -1; static FILE *f; if (o < 0) { f = getenv("ARDSP_DMATLDUMP") ? fopen(getenv("ARDSP_DMATLDUMP"), "w") : NULL; o = f != NULL; } return f; }
// four floats as one value (gcc's generic vectors: NEON on the box, the same operations everywhere)
typedef float dma_v4 __attribute__((vector_size(16)));
typedef int32_t dma_v4i __attribute__((vector_size(16)));
static inline dma_v4 dma_ld4(const float *p) { dma_v4 v; memcpy(&v, p, sizeof v); return v; }
static inline void dma_st4(float *p, dma_v4 v) { memcpy(p, &v, sizeof v); }
static inline dma_v4 dma_bc4(float x) { const dma_v4 v = {x, x, x, x}; return v; }
static inline dma_v4 dma_scan4(dma_v4 x) {                              // running sum inside the four
    const dma_v4 z = {0, 0, 0, 0};
    x += __builtin_shuffle(z, x, (dma_v4i){0, 4, 5, 6});
    x += __builtin_shuffle(z, x, (dma_v4i){0, 1, 4, 5});
    return x;
}
static inline uint32_t dma_u32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
#include "dma_l45.inc"                            // (format levels 4 / 5, mode 53: unit stamps, the read count)
// (modes 57 / 59, image g7: the grid on one channel, the reads already in time order.)
// Mode 55 (radio image g1, sessions/2026-12-05/grid): mode 53 on the handshake grid. Two DMA channels read the tap in
// strict turns of four reads, 24 cycles a read; each unit's first half of samples is channel 0's, the second channel
// 1's. Here, in place (the caller's frame buffer, once: byte 25 bit 6 says it is done, so a frame parsed again or recorded
// after the parse is read the same way): each unit's reads in time order, channel 0's four, then channel 1's.
static void dma_grid_order(const uint8_t *pc, const ardsp_dmahdr_t *h) {
    uint8_t *p = (uint8_t *)(uintptr_t)pc;
    if (p[25] & 0x40) return;
    uint16_t *s = (uint16_t *)(void *)(p + 78), t[2016];
    for (int u = 0, o = 0; u < 2; o += u ? 0 : h->u0n, u++) {
        const int n = u ? (int)h->k - h->u0n : h->u0n, hn = n / 2, g = hn / 4;
        if (n > 2016 || (n & 7)) continue;
        memcpy(t, s + o, 2 * (size_t)n);
        for (int q = 0; q < g; q++) { memcpy(s + o + 8 * q, t + 4 * q, 8); memcpy(s + o + 8 * q + 4, t + hn + 4 * q, 8); }
    }
    p[25] |= 0x40;
}
unsigned long ardsp_rdiv_offn; double ardsp_rdiv_off; int ardsp_rdiv_offj;   // (radiodiv: the radio's clock minus the wide timeline's axis, cycles; dma_wide.inc)
int ardsp_dma_parse(const uint8_t *p, int len, ardsp_dmahdr_t *h, const uint16_t **smp) {
    if (len < 46 || memcmp(p, "AAD1", 4)) return 0;
    h->seq = dma_u32(p + 4); h->k = dma_u32(p + 8); h->first = dma_u32(p + 12); h->mcycle = dma_u32(p + 16); h->items = dma_u32(p + 20);
    h->mode = p[24]; h->chain = p[25]; h->flags = p[26]; h->level = p[27]; h->lost = dma_u32(p + 28); h->busy = dma_u32(p + 32);
    h->r9f8 = dma_u32(p + 36); h->maxgap = p[40] | p[41] << 8; h->maxfill = p[42] | p[43] << 8; h->bad = p[44] | p[45] << 8;
    // format level 2 (dmaradio lab images s1024 / s4094): a 54-byte header, the block stamp at 46: the index of the first
    // sample after a stamped block boundary and BB+0xe90 (100 MHz) read by the DMA in that boundary
    const int hl = h->level >= 3 ? 78 : h->level >= 2 ? 54 : 46;   // (level 3: the zero-copy images, dma16/radio/NOTES.md)
    h->st_idx = hl == 54 && len >= 54 ? dma_u32(p + 46) : 0; h->st_e90 = hl == 54 && len >= 54 ? dma_u32(p + 50) : 0;
    h->guard = hl == 78 && len >= 78 ? p[66] | p[67] << 8 : 0xffff;
    h->b_level = hl == 78 && len >= 78 ? p[72] | p[73] << 8 : 0; h->a_level = hl == 78 && len >= 78 ? p[74] | p[75] << 8 : 0;
    if (h->k > 8192 || hl + 2 * (int)h->k > len) return 0;
    {   // (tests, flight safety: a time warp. ARDSP_TW_ITEMS=X adds X to the read counts (first, items), ARDSP_TW_MC=Y to
        // the radio's cycle stamps (here and the unit stamps below), modulo 2^32 as the radio's own counters: a
        // recording or a live run then crosses their wraps where it is wanted, e.g. X = 2^32 - first - 8e6 half a second
        // in; a wrap-safe receiver gives the same picture (the stamps' subcarrier phase aside, for Y)
        static int tw = -1; static uint32_t tw_it, tw_mc;
        if (tw < 0) { tw_it = getenv("ARDSP_TW_ITEMS") ? (uint32_t)strtoull(getenv("ARDSP_TW_ITEMS"), NULL, 0) : 0; tw_mc = getenv("ARDSP_TW_MC") ? (uint32_t)strtoull(getenv("ARDSP_TW_MC"), NULL, 0) : 0; tw = 1; }
        h->first += tw_it; h->items += tw_it; h->mcycle += tw_mc; h->tw_mc = tw_mc;
    }
    h->nu = 0; h->u0n = 0; h->ub[0] = h->ub[1] = 0; h->raw_first = h->first; h->raw_items = h->items; h->raw_mcycle = h->mcycle; h->stamp = 1; h->nst = 0; h->sg.n = 0; h->nx_ok = 0;
    if (h->level >= 4 && (h->mode == 53 || ((h->mode == 55 || h->mode == 57 || h->mode == 59) && h->level == 5))) {
        // (two units a frame: chain A n0 / 2 samples, chain B n0 / 4; B compacted to 16-bit samples (bit 2) by the radio)
        const int n0 = DMA_L4N0, b0 = h->chain & 1, b1 = (h->chain >> 1) & 1;
        // (image g9, modes 57 / 59, byte 25 bit 3: the units' antennas by the tap swap (BB+0x208 bit 2, gridw2): every
        // unit n0 / 2 16-bit reads of the one tap; ub[] says which antenna it carried)
        const int sw = (h->mode == 57 || h->mode == 59) && (h->chain & 8);
        if ((b0 || b1) && !(h->chain & 4) && !sw) return 0;           // (uncompacted B words: not taken)
        h->nu = 2; h->ub[0] = (uint8_t)b0; h->ub[1] = (uint8_t)b1; h->u0n = b0 && !sw ? n0 / 4 : n0 / 2;
        if (h->u0n + (b1 && !sw ? n0 / 4 : n0 / 2) != (int)h->k) return 0;
        h->stamp = 0;
        if (h->mode == 55) dma_grid_order(p, h);                      // (the handshake grid: each unit's reads in time order)
        if (h->level == 7 && !dma_parse_l7(p, h)) return 0;           // (dma_l45.inc: the counters out of the samples)
        if (h->level >= 5) dma_parse_l5(p, len, h);                         // (dma_l45.inc: the unit stamps)
    }
    *smp = (const uint16_t *)(const void *)(p + hl);                 // (little-endian hosts; 2-aligned when p is)
    return 1;
}
ardsp_dscratch_t *ardsp_dma_scratch_new(void) { return calloc(1, sizeof(struct ardsp_dscratch)); }

// the luma filter on the fine grid (16.8 MS/s): least squares against v3's five-tap response (taps a, b, c at 8.696 MS/s,
// its null on the NTSC subcarrier) up to 4.0 MHz, divided by the fine samples' own mean (sinc), zero from 4.6 MHz on
static void dma_design(float a5, float b5, float c5, float *h) {
    enum { NF = 400 }; const int L = DMA_FL; double A[DMA_FL + 1][DMA_FL + 2]; memset(A, 0, sizeof A);
    const double fsr = 400.0 / V3_READ_CYC, ff = 16.8;
    for (int q = 0; q <= NF; q++) {
        const double fr = 8.4 * q / NF; double t, w;
        if (fr <= 4.0) {
            const double x = 2 * M_PI * fr / fsr, s = fr > 0 ? sin(M_PI * fr / ff) / (M_PI * fr / ff) : 1;
            t = (c5 + 2 * b5 * cos(x) + 2 * a5 * cos(2 * x)) / s; w = 1;
        } else if (fr >= 4.6) { t = 0; w = 4; } else continue;
        double bas[DMA_FL + 1]; bas[0] = 1; for (int k = 1; k <= L; k++) bas[k] = 2 * cos(2 * M_PI * fr * k / ff);
        for (int i = 0; i <= L; i++) { for (int j = 0; j <= L; j++) A[i][j] += w * bas[i] * bas[j]; A[i][L + 1] += w * bas[i] * t; }
    }
    for (int c = 0; c <= L; c++) {                                   // (Gauss-Jordan; the matrix is well conditioned)
        int p = c; for (int r = c + 1; r <= L; r++) if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
        for (int k = 0; k <= L + 1; k++) { const double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
        for (int r = 0; r <= L; r++) if (r != c) { const double m = A[r][c] / A[c][c]; for (int k = c; k <= L + 1; k++) A[r][k] -= m * A[c][k]; }
    }
    double s = 0; for (int k = 0; k <= L; k++) { h[k] = (float)(A[k][L + 1] / A[k][k]); s += k ? 2 * h[k] : h[k]; }
    for (int k = 0; k <= L; k++) h[k] = (float)(h[k] / s);           // (exactly 1 at DC)
}

static inline int64_t dma_unwrap(uint64_t *hi, uint32_t *last, int *have, uint32_t v) {
    if (*have && v < *last && *last - v > 0x80000000u) *hi += 1ull << 32;
    *last = v; *have = 1;
    return (int64_t)(*hi | v);
}

// ---- narrow codes: de-duplication on the hold grid, and the times of the kept samples from the hold count
// The tap holds each value p reads (35.85 cycles / the read period: ~1.447), so a read repeats the one before exactly
// where no hold boundary fell between them. The grid is followed in read units, as tools/dedup.py does
// (sessions/2026-12-04/dmastream): psi = n / p mod 1, and z the running mean (1/8) of e^(2 pi i psi) over the repeats,
// whose angle mu is the middle of the band of psi where repeats happen. A read equal to the one before is dropped when
// psi is within 1 / 2p of mu (due: cos 2 pi (psi - mu) > cos pi / p, tested on z itself, no angle), kept when not (a
// real pair of equal values). The receiver's off time (all zeros) is dropped whole and put back from the times below.
// Times. The tap's holds are a rigid clock (the radio's), the DMA's reads are not: they wander by bus arbitration, tens
// of cycles over a few hundred reads (rxbench models 12.6 cycles rms). Every hold is read once or twice (35.85 > 24.77),
// so the kept samples are consecutive holds, and kept sample j took its value at tc + j Th: the hold count, exact where
// the reads' own times (the time base, less the hold's mean lead T / 2 on its first read) are off by the wander and by
// where in the hold the read fell. The count goes wrong where an equal pair is judged wrongly (a real pair of equal
// values dropped, a repeat kept: rxbench, clean picture, several a frame, often in runs where the carrier sits near the
// LO and many holds are equal). So each equal read, and each end of a run of the off time, is checked against the
// times: the mean offset of the reads' times from the count over the DMA_W kept samples after it, less that over the
// DMA_W before, is a step of whole holds where the count went wrong there, and within the wander's few cycles of 0
// where it did not. Steps are taken largest first (several equal reads see part of the same step; a run of equal holds
// can lose several), each one's share in its neighbours' windows taken out, until none over half a hold is left; each
// is undone (a dropped value put back: equal to the sample before; a repeat taken out; the off time's holds put back as
// zeros). tc then follows the reads' mean offset (a type 2 loop, settled: 1/8 of it a frame, Th 1/4096), so the wander
// itself does not reach the picture. (ARDSP_DMACOUNT=0: the reads' own times, no count. Scratch is static: one plan at a time.)
#define DMA_W 16
static double dmatr_e, dmatr_tc; static int dmatr_ncor, dmatr_del, dmatr_N, dmatr_nz, dmatr_ne, dmatr_nh;   // (ARDSP_DMATRACE)
static double dma_k1 = -1, dma_k2, dma_k1s, dma_k2s;                     // (the anchor's gains: at the start, and settled)
// ---- narrow codes, block-aware (the default; ARDSP_DMABLK=0: dma_narrow below, the read-by-read count)
// The radio's DMA reads the tap in blocks (1024 items in image 121c035b, 4094 in dmaradio's s4094 / n4094), each block
// a new LLI. Between two blocks the reads stop for a time that varies with the bus: on the owner's VTX (2026-12-04)
// 3.06 holds sd 0.74 from the last read of a block to the first of the next (1.97 .. 4.42 at 5 .. 95 %), against 0.69
// a read inside a block. Nothing in the reads says how long: the first read of a block is a new hold whatever the gap.
// Read by read, the count lost or doubled a hold (36 cycles) at about a third of the boundaries, once a line with
// 1024-item blocks: the verticals jittered (edge sd 1.1 samples against 0.3-0.4 on the standard path) and the colour
// burst jumped by 115 degrees on those lines, so the colour killer took the colour.
// Here the holds inside a block are counted as dma_narrow does (the repeats dropped on the grid), and the time is the
// count itself: the tap's hold is exactly 250/7 cycles of the radio clock. At each block start 2 holds go in (3
// elapsed, the gap's mean, made up by turning the last sample on at its frequency), and then the colour burst corrects
// that: a line's burst against the line before's moves 2 pi fsc Th / 400 per hold (115 degrees NTSC, 142.5 PAL), so the
// step between two bursts with one boundary between them is that boundary's error in whole holds. Decided before the
// frame goes out when the burst after the boundary is in the same frame (most); else the next frame starts with it. No
// burst (black and white, the vertical interval, too weak): the 2 stay. The count's time follows the stamps' read
// times very slowly (1/256 a frame), only to stay near them.
static int dma_blk_on(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMABLK") || atoi(getenv("ARDSP_DMABLK")) != 0; return v; }
static inline float dma_wrapt(float x) { return x - floorf(x + 0.5f); }          // turns, to -0.5 .. 0.5
static inline float dma_gapf(float a, int g, float fp) {                           // per hold over g + 1 holds, nearest fp
    if (g <= 0) return a;
    const float w = floorf(fp * (float)(g + 1) - a + 0.5f);
    return (a + w) / (float)(g + 1);
}
static int dma_narrow_blk(ardsp_tbd_t *tb, const uint16_t *s, int k, int64_t s0, int64_t t0, double T, int contig,
                          uint16_t *buf, float *tt, int n0, int cap, ardsp_dplan_t *pl, int pal) {
    static uint16_t kv[DMA_MAXS]; static int32_t kri[DMA_MAXS], khi[DMA_MAXS]; static int8_t kins[DMA_MAXS]; static uint8_t kbd[DMA_MAXS];
    static int g0 = -1, dbg;
    if (g0 < 0) {
        g0 = getenv("ARDSP_DMABLKG0") ? atoi(getenv("ARDSP_DMABLKG0")) : 2; dbg = getenv("ARDSP_DMABLKDBG") ? atoi(getenv("ARDSP_DMABLKDBG")) : 0;
    }
    static int grid_ = -1; if (grid_ < 0) grid_ = getenv("ARDSP_DMABLKGRID") && atoi(getenv("ARDSP_DMABLKGRID")) != 0;   // (test: equal pairs kept where the grid says so)
    static float rlim = -1; static int late_on; if (rlim < 0) { rlim = getenv("ARDSP_DMABLKRES") ? (float)atof(getenv("ARDSP_DMABLKRES")) : 0.3f; late_on = !getenv("ARDSP_DMABLKLATE") || atoi(getenv("ARDSP_DMABLKLATE")) != 0; }
    static int dec_on = -1; if (dec_on < 0) dec_on = !getenv("ARDSP_DMABLKDEC") || atoi(getenv("ARDSP_DMABLKDEC")) != 0;   // (test: 0 = the 2 always)
    ardsp_dblk_t *bk = &tb->bk;
    // (the count's time a hold: the tap's 250/7 cycles on the radio clock. The frame stamps' read times are not the
    // reference: against the bursts they ran 0.03 % fast on the owner's VTX, 2026-12-04, and the count held to them put
    // a hold too many in every second frame. The bursts' decisions set the gap's mean instead, gm)
    bk->thc = 250.0 / 7.0;
    if (!(bk->gm > 0.5 && bk->gm < 4.0)) bk->gm = g0;
    const double Th = bk->thc;
    if (!tb->nt_have || !contig) {
        tb->zr = tb->zi = 0; tb->xp = s[0] ^ 1; tb->psi = 0; tb->nt_have = 1; tb->zrun = 0;
        if (!(tb->hc_have && tb->narrow_blk && s0 >= tb->s_next && s0 - tb->s_next < 4000000)) tb->hc_have = 0;   // (the count goes on over lost frames)
    if (tb->tl) tb->tl_have = 0;                                                    // (the timeline's mapping: afresh when it is used again)
        if (!(tb->pr > 1.3 && tb->pr < 1.6)) tb->pr = Th / T;
        bk->lr = bk->li = bk->lf = 0; bk->eo = 0; bk->run = 0; bk->bu_on = 0; bk->lb_have = 0; bk->pend = 0; bk->pend_m = -1; bk->late = 0;
        memset(bk->fh, 0, sizeof bk->fh);
    }
    // ---- the block size: the first read of a block never repeats the read before (the others do, a third of them)
    static const int bcand[4] = {1024, 4094, 4095, 4096};
    if (!bk->B) {
        static int fx = -1; if (fx < 0) fx = getenv("ARDSP_DMABLKB") ? atoi(getenv("ARDSP_DMABLKB")) : 0;
        if (fx > 0) bk->B = fx;
        else for (int c = 0; c < 4; c++) {
            const int B = bcand[c]; const int r = (int)(s0 % B);
            for (int i = r ? B - r : 0; i < k; i += B) if (i > 0 && s[i] && s[i - 1]) { bk->bc_n[c]++; bk->bc_e[c] += s[i] == s[i - 1]; }
        }
        for (int c = 0; c < 4 && !bk->B; c++) if (bk->bc_n[c] >= 40 && bk->bc_e[c] * 50 <= bk->bc_n[c]) bk->B = bcand[c];
        if (bk->B && dbg) fprintf(stderr, "dma blk: blocks of %d items\n", bk->B);
    }
    if (!bk->ex_ok && !bk->lb_have) {   // (the burst's step a line on the subcarrier's own time: NTSC none; PAL a quarter turn either way, the V switch)
        bk->ex[0] = pal ? 0.25 : 0; bk->ex[1] = pal ? -0.25 : 0; bk->ph_flip = 0; bk->sc_a = bk->sc_b = 0;
    }
    DPROF(24, "blk: block size");
    const int B = bk->B;
    // ---- pass 1: the kept reads (repeats dropped on the grid, as dma_narrow); a block's first read has g0 holds before it
    const float ip = (float)(1.0 / tb->pr), cdue = cosf((float)M_PI * ip), cd2 = cdue * cdue, psi0 = tb->psi;
    float zr = tb->zr, zi = tb->zi;
    const int havez0 = zr * zr + zi * zi > 0.04f; const float mu0 = havez0 ? (float)atan2_u(zi, zr) * (1.0f / 65536.0f) : 0;
    uint16_t xp = tb->xp; int m = 0, nrep = 0;
    int ib = k + 1; if (B) { const int r = (int)(s0 % B); ib = r ? B - r : 0; }
    if (!grid_) {   // (every repeat dropped: branch-free but at the block starts, which are written apart)
        int i = 0;
        while (i < k && m < cap) {
            const int ie = ib < k ? ib : k;
            for (; i < ie && m < cap; i++) {
                const uint16_t x = s[i]; const int drop = x == xp;
                kv[m] = x; kri[m] = i; kbd[m] = 0; kins[m] = 0; m += !drop; nrep += drop; xp = x;
            }
            if (i < k && i == ib && m < cap) {
                int gi = 0;
                if (i > 0 || contig) { bk->gacc += bk->gm; gi = (int)floor(bk->gacc + 0.5); bk->gacc -= gi; }   // (the mean gap, spread in whole holds)
                kv[m] = s[i]; kri[m] = i; kbd[m] = 1; kins[m] = (int8_t)gi; m++; xp = s[i]; i++; ib += B;
            }
        }
    } else for (int i = 0; i < k && m < cap; i++) {
        const uint16_t x = s[i]; const int bnd = i == ib;
        if (bnd) ib += B;
        if (x == xp && !bnd) {
            float psi = psi0 + (float)(i + 1) * ip; psi -= floorf(psi);
            const unsigned ix = (unsigned)(int)(psi * 1024.0f) & 1023u;
            const float c = CL[ix], sn = CL[(ix - 256u) & 1023u], z2 = zr * zr + zi * zi, dt = c * zr + sn * zi;
            const int keep = (z2 > 0.04f) & (dt < 0) & (dt * dt >= cd2 * z2);
            nrep++;
            if (!keep) { zr = 0.875f * zr + 0.125f * c; zi = 0.875f * zi + 0.125f * sn; continue; }
        }
        int gi = 0;
        if (bnd && (i > 0 || contig)) { bk->gacc += bk->gm; gi = (int)floor(bk->gacc + 0.5); bk->gacc -= gi; }
        kv[m] = x; kri[m] = i; kbd[m] = (uint8_t)bnd; kins[m] = (int8_t)gi; m++;
        xp = x;
    }
    tb->zr = zr; tb->zi = zi; tb->xp = s[k - 1];
    { float psi = psi0 + (float)k * ip; tb->psi = psi - floorf(psi); }
    {
        const int havez = zr * zr + zi * zi > 0.04f; const float mu = havez ? (float)atan2_u(zi, zr) * (1.0f / 65536.0f) : 0;
        if (havez0 && havez && k > 1000) {
            float dmu = mu - mu0; dmu -= floorf(dmu + 0.5f);
            const double ipn = 1.0 / tb->pr + 0.25 * (double)dmu / (double)k, pm = 1.0 / ipn;
            if (pm > 1.40 && pm < 1.50) tb->pr = pm;
        } else if (k > 1000 && !havez0) { const double rf = (double)nrep / k, pm = 1.0 / (1.0 - rf); if (pm > 1.40 && pm < 1.50) tb->pr += 0.05 * (pm - tb->pr); }
    }
    DPROF(25, "blk: pass 1");
    if (m < 8) return n0;
    const int late_dump = bk->late;
    if (bk->late && m) { int v = kins[0] + bk->late; kins[0] = (int8_t)(v < -1 ? -1 : v > 6 ? 6 : v); }
    bk->late = 0;
    // ---- per kept sample: its hold; the sync test (the frequency above th, from two products: no angle); the angle only
    // where it is needed (every 8th sample for the levels; the block starts' gaps and the burst windows below)
    const float lr0 = bk->lr, li0 = bk->li;
    const float th = bk->tip - 0.3f * (bk->tip - bk->bl), amin = 0.03f * (bk->tip - bk->bl);
    const int lev_ok = bk->tip - bk->bl > 0.04f && th > 0.01f && th < 0.49f;
    const float cth = cosf(2 * (float)M_PI * th), sth = sinf(2 * (float)M_PI * th);
    int H = 0, hist[128] = {0}, nhs = 0;
    for (int j = 0; j < m; j++) { const int g = kins[j]; H += g + 1; khi[j] = g < 0 ? -1 : H - 1; }
    for (int j = 16; j < m; j += 16) if (kins[j] == 0 && kins[j - 1] >= 0) {
        const uint16_t x = kv[j], y = kv[j - 1]; const float I = (float)(int8_t)(x & 0xff), Q = (float)(int8_t)(x >> 8), lr = (float)(int8_t)(y & 0xff), li = (float)(int8_t)(y >> 8);
        int b = (int)(((float)atan2_u(Q * lr - I * li, I * lr + Q * li) * (1.0f / 65536.0f) + 0.5f) * 128.0f); b = b < 0 ? 0 : b > 127 ? 127 : b; hist[b]++; nhs++;
    }
    { int j = m - 1; while (j > 0 && kins[j] < 0) j--; const uint16_t x = kv[j]; bk->lr = (float)(int8_t)(x & 0xff); bk->li = (float)(int8_t)(x >> 8); }
    DPROF(26, "blk: FM");
    // ---- the count's time: the first new hold at tc (cycles, absolute)
    double tc;
    const double rd0 = tb->A + (double)(s0 - tb->S) * T - 0.5 * T;                 // (read i's hold began about rd0 + i T)
    if (!tb->hc_have) {
        double sm = 0; int c = 0;
        for (int j = 0; j < m; j += 8) if (khi[j] >= 0) { sm += rd0 + T * kri[j] - Th * khi[j]; c++; }
        tc = c ? sm / c : rd0;
    } else tc = tb->tcn + (contig ? 0.0 : (double)(s0 - tb->s_next) * T);
    // ---- the levels (for the next frame's sync test): sync tip and a lower level of the FM, from the sampled angles
    if (nhs >= 32) {
        int c = 0, b97 = -1, b60 = -1;
        for (int b = 0; b < 128; b++) { c += hist[b]; if (b60 < 0 && c >= nhs * 60 / 100) b60 = b; if (b97 < 0 && c >= nhs * 97 / 100) b97 = b; }
        const float p97 = (b97 + 0.5f) / 128.0f - 0.5f, p60 = (b60 + 0.5f) / 128.0f - 0.5f;
        if (bk->lev_n < 4) { bk->tip = p97; bk->bl = p60; bk->lev_n++; } else { bk->tip += 0.1f * (p97 - bk->tip); bk->bl += 0.1f * (p60 - bk->bl); }
    }
    DPROF(27, "blk: levels");
    // ---- the scan: sync ends (3 of 5 holds above th), bursts, boundaries; the decisions
    const double fsc = pal ? 4.43361875 : 3.579545, kfs = fsc / 400.0, tline = pal ? 25600.0 : 25422.222;
    const float step = (float)(kfs * Th);                                           // (turns of the burst a hold)
    double toff = 0; int bu_bad = bk->bu_bad; unsigned sh = bk->shr & 31u; int nab = __builtin_popcount(sh);   // (nab: ones in sh)
    // (with the line found, only from 6 us before the next sync's end to 3.5 us after it: the rest only for its block
    // starts. The reader thread has little to spare)
    float pr = lr0, pi = li0; int inw = 0, hs = INT_MIN, he = INT_MIN;
    for (int j = 0; j < m; j++) {
        const int g = kins[j];
        if (g < 0) continue;
        const int h = khi[j];
        if (kbd[j]) {
            if (bk->pend++ == 0) bk->pend_m = j;
            if (bk->bu_on) { const double dtb = tc + h * Th + toff - bk->bu_x; if (dtb > 1.05 * 400 - 2 * Th && dtb < 2.4 * 400) bu_bad = 1; }
            bk->nb++;
        }
        if (bk->lb_have && !bk->bu_on && bk->run == 0) {
            if (h > he) {                                                          // (the next window: the next expected sync end)
                const double t = tc + (double)h * Th + toff;
                double te = bk->lb_t + tline; if (t > te + 3.5 * 400) te += tline * ceil((t - te - 3.5 * 400) / tline);
                hs = (int)ceil((te - 6.0 * 400 - tc - toff) / Th); he = (int)floor((te + 3.5 * 400 - tc - toff) / Th);
            }
            if (h < hs) { inw = 0; continue; }
            if (!inw) { inw = 1; sh = 0; nab = 0; pr = pi = 0; if (j > 0) { const uint16_t y = kv[j - 1]; pr = (float)(int8_t)(y & 0xff); pi = (float)(int8_t)(y >> 8); } }
        }
        const uint16_t x = kv[j]; const float I = (float)(int8_t)(x & 0xff), Q = (float)(int8_t)(x >> 8);
        const float cr_ = Q * pr - I * pi, dt_ = I * pr + Q * pi;
        const unsigned ab = (unsigned)((cr_ > 0) & (cr_ * cth - dt_ * sth > 0));
        for (int q = 0; q <= g; q++) {
            const unsigned bit = ab; nab += (int)bit - (int)(sh >> 4 & 1u); sh = ((sh << 1) | bit) & 31u;
            if (lev_ok && nab >= 3) bk->run++;
            else {
                if (bk->run >= 35 && bk->run <= 75 && !bk->bu_on) {
                    const double t = tc + (double)(h - g + q) * Th + toff;
                    if (dbg >= 3) fprintf(stderr, "run %d %.1f\n", bk->run, t);
                    if (!bk->lb_have || t - bk->lb_t > 0.9 * tline) { bk->bu_on = 1; bk->bu_x = t - 2.5 * Th; bk->bu_re = bk->bu_im = 0; bk->bu_cnt = 0; bu_bad = 0; }
                }
                bk->run = 0;
            }
        }
        if (bk->bu_on) {
            const double tm = tc + (double)h * Th + toff - 0.5 * Th, dtt = tm - bk->bu_x;
            if (dtt >= 1.05 * 400 && dtt < 2.4 * 400) {
                if (g == 0 && (pr != 0 || pi != 0)) {
                    const float f = (float)atan2_u(Q * pr - I * pi, I * pr + Q * pi) * (1.0f / 65536.0f);
                    double u = tm * kfs; u -= floor(u); const unsigned ix = (unsigned)(int)(u * 1024.0) & 1023u;
                    bk->bu_re += f * CL[ix]; bk->bu_im -= f * CL[(ix - 256u) & 1023u]; bk->bu_cnt++;
                }
            } else if (dtt >= 2.4 * 400) {
            bk->bu_on = 0;
            const float amp = bk->bu_cnt ? (float)(hypot(bk->bu_re, bk->bu_im) / bk->bu_cnt) : 0;
            const double ph = atan2(bk->bu_im, bk->bu_re) / (2 * M_PI);              // (turns)
            const double nl = bk->lb_have ? (bk->bu_x - bk->lb_t) / tline : 0; const int nli = (int)floor(nl + 0.5);
            if (dbg >= 2) fprintf(stderr, "bu %.1f %.4f %.4f %.4f %d %d %.3f %.3f\n", bk->bu_x, nl, amp, ph, bk->pend, bu_bad, (double)amin, (double)th);
            if (amp > amin && bk->lb_have && nli == 1 && fabs(nl - 1) < 0.02) {
                bk->par ^= 1;
                const float r = dma_wrapt((float)(ph - bk->lb_ph) - (float)bk->ex[bk->par ^ bk->ph_flip]);
                int e = (int)floorf(r / step + 0.5f); const float res = r - (float)e * step;
                double phc = ph;
                { static uint64_t rj[6]; rj[0]++; if (bk->pend != 1) rj[1]++; else if (bu_bad) rj[2]++; else if (e < -2 || e > 2) rj[3]++; else if (fabsf(res) >= 0.3f * step) rj[4]++; else rj[5]++;
                  if (dbg && (rj[0] & 16383) == 0) fprintf(stderr, "dma blk lines: %llu, pend!=1 %llu, in burst %llu, |e|>2 %llu, res %llu, ok %llu\n", (unsigned long long)rj[0], (unsigned long long)rj[1], (unsigned long long)rj[2], (unsigned long long)rj[3], (unsigned long long)rj[4], (unsigned long long)rj[5]); }
                if (bk->ex_ok >= 16 && dec_on && bk->pend == 1 && !bu_bad && e >= -2 && e <= 2 && fabsf(res) < rlim * step && amp > 0.5f * bk->bamp && (late_on || bk->pend_m >= 0)) {
                    bk->ndec++; bk->nhist[e + 2]++;
                    if (e) {
                        if (bk->pend_m >= 0) { int v = kins[bk->pend_m] + e; kins[bk->pend_m] = (int8_t)(v < -1 ? -1 : v > 6 ? 6 : v); }
                        else { int v = kins[0] + e; kins[0] = (int8_t)(v < -1 ? -1 : v > 6 ? 6 : v); bk->nlate++; }
                        toff += e * Th; phc = ph - e * step; he = INT_MIN;
                    }
                    { const double ng = bk->gm + 0.005 * e; if (ng > 0.5 && ng < 4.0) bk->gm = ng; }
                }
                // the step's expected value, learnt from the lines decided or without a boundary
                if (fabsf(res) < 0.3f * step && (bk->pend == 0 || bk->ex_ok < 16 || e == 0 || dec_on)) bk->ex[bk->par ^ bk->ph_flip] += 0.05 * res;
                if (bk->ex_ok < 16) {                                                    // (PAL: which line is which, the first 16 lines)
                    const float rb = dma_wrapt((float)(ph - bk->lb_ph) - (float)bk->ex[bk->par ^ bk->ph_flip ^ 1]);
                    bk->sc_a += fabsf(res); bk->sc_b += fabsf(rb - floorf(rb / step + 0.5f) * step);
                    if (++bk->ex_ok == 16 && bk->sc_b < bk->sc_a) bk->ph_flip ^= 1;
                }
                bk->lb_ph = phc;
            } else {
                if (bk->lb_have && nli > 1 && nli < 1000) bk->par ^= nli & 1;
                bk->lb_ph = ph;
            }
            if (amp > amin) bk->bamp += 0.05f * (amp - bk->bamp);
            if (amp > amin) { bk->lb_have = 1; bk->lb_t = bk->bu_x; } else bk->lb_have = 0;
            bk->pend = 0; bk->pend_m = -1;
            }
        }
        pr = I; pi = Q;
    }
    bk->shr = sh; bk->bu_bad = bu_bad;
    bk->pend_m = -1;                                                                // (a boundary still open: decided in the next frame, at its start)
    DPROF(28, "blk: scan");
    { FILE *df = dma_dumpf(); if (df) { if (late_dump) fprintf(df, "-1 %d 0\n", late_dump); for (int j = 0; j < m; j++) if (kbd[j]) fprintf(df, "%lld %d 0\n", (long long)(s0 + kri[j]), kins[j] + 1); } }
    // ---- out: runs copied; the holds put in turn the sample before on at the gap's frequency (the step into the sample
    // after them spread over the gap, nearest the step before it)
    int n = n0;
    for (int q = 0; q < m && n < cap; ) {
        int q1 = q; while (q1 < m && kins[q1] == 0) q1++;
        int len = q1 - q; if (len > cap - n) len = cap - n;
        memcpy(buf + n, kv + q, (size_t)len * sizeof *buf); n += len; q += len;
        if (q >= m || n >= cap) break;
        const int g = kins[q];
        if (g > 0) {
            const uint16_t x = kv[q], xp_ = n > 0 ? buf[n - 1] : x, xq = n > 1 ? buf[n - 2] : xp_;
            float lr = (float)(int8_t)(xp_ & 0xff), li = (float)(int8_t)(xp_ >> 8);
            const float I = (float)(int8_t)(x & 0xff), Q = (float)(int8_t)(x >> 8), qr = (float)(int8_t)(xq & 0xff), qi = (float)(int8_t)(xq >> 8);
            const float a = (float)atan2_u(Q * lr - I * li, I * lr + Q * li) * (1.0f / 65536.0f), lf = (float)atan2_u(li * qr - lr * qi, lr * qr + li * qi) * (1.0f / 65536.0f);
            const float f = dma_gapf(a, g, lf), c = cosf(2 * (float)M_PI * f), sn = sinf(2 * (float)M_PI * f);
            for (int u = 0; u < g && n < cap; u++) {
                const float nr = lr * c - li * sn, ni = lr * sn + li * c; lr = nr; li = ni;
                int vi = (int)lrintf(lr), vq = (int)lrintf(li); vi = vi < -127 ? -127 : vi > 127 ? 127 : vi; vq = vq < -127 ? -127 : vq > 127 ? 127 : vq;
                if (!vi && !vq) vi = 1;
                buf[n++] = (uint16_t)((uint8_t)(int8_t)vi | (uint16_t)(uint8_t)(int8_t)vq << 8);
            }
        }
        if (g >= 0 && n < cap) buf[n++] = kv[q];
        q++;
    }
    DPROF(29, "blk: out");
    const int N = n - n0;
    pl->unif = 1; pl->tu0 = (float)(tc - (double)t0 - (double)n0 * Th);
    { const float Thf = (float)Th; for (int i = 0; i < n; i++) tt[i] = pl->tu0 + (float)i * Thf; }
    // the anchor: the kept reads' times against the count (hold indices as they went out)
    double e = 0; int ne = 0;
    {
        int h = 0;
        for (int q = 0; q < m; q++) { const int g = kins[q]; if (g < 0) continue; h += g; if (h >= N) break; e += rd0 + T * kri[q] - (tc + Th * h); ne++; h++; }
        e = ne ? e / ne : 0;
    }
    tb->hc_have = 1;
    tb->tcn = tc + (double)N * Th; bk->eo = e; tb->narrow_blk = 1;   // (e: the count against the stamps' read times, for the record only)
    tb->Th = Th; tb->Tn = Th; tb->zrun = 0;
    { const int p = m < 64 ? m : 64; for (int i = 0; i < p; i++) tb->pre_i[64 - p + i] = s0 + kri[m - p + i]; }
    dmatr_e = e; dmatr_tc = tc; dmatr_ncor = 0; dmatr_del = 0; dmatr_N = N; dmatr_nz = 0; dmatr_ne = nrep; dmatr_nh = 0;
    if (dbg && (s0 & 0xffffff) < (uint64_t)k)
        fprintf(stderr, "dma blk: B %d, boundaries %llu, decided %.1f %% (a frame late %.1f %%), -2..2: %llu %llu %llu %llu %llu; tip %.3f low %.3f, step ex %.3f %.3f, gap %.3f, offset %.1f\n",
                B, (unsigned long long)bk->nb, bk->nb ? 100.0 * bk->ndec / bk->nb : 0.0, bk->ndec ? 100.0 * bk->nlate / bk->ndec : 0.0,
                (unsigned long long)bk->nhist[0], (unsigned long long)bk->nhist[1], (unsigned long long)bk->nhist[2], (unsigned long long)bk->nhist[3], (unsigned long long)bk->nhist[4],
                bk->tip, bk->bl, bk->ex[0], bk->ex[1], bk->gm + 1, e);
    return n;
}

// ---- narrow layer (dma_narrow_tl, switches on): the count against the exact frame stamps. The layer's count of native
// samples is the reads' own (mode 43 has no block it can find), and the read-time model it follows is smoothed over
// ~100 frames. Where the radio's reads stall for long the count falls short: live (2026-12-05, narrow ALWAYS at 30 dB,
// after the AFC had moved the LO by 600 kHz) at every sweep hole, 12 - 25 native samples, the picture 12 - 19 grid
// samples early from there on and the line lock lost every ~0.25 s ("a sync pulse -19 samples from the flywheel's").
// mcycle is exact for the read `items` - 1 (as the wide timeline's stamps, dma_wide.inc): its group's reads, 24 cycles
// apart, against the count's times of their native samples give the count's offset r (the reads' place in their holds
// averages out over the group). From stamp to stamp (a frame) r moves by tens of cycles as the count wanders (zi43_n3:
// -25 a frame with steps of +150 now and then, the follower's business); a step of 286 cycles (8 native samples) or
// more is a count that lost samples, and the axis is moved by it. ARDSP_DMANSTC=0: off, 2: measured only;
// ARDSP_DMANSTC_TH: the step, cycles.
static int dma_nstc_on(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMANSTC") ? atoi(getenv("ARDSP_DMANSTC")) : 1; return v; }
static int dma_nsw_dbg(void);
static void dma_narrow_stamps(ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, int64_t s0, const int64_t *src, const int64_t *nat, int no, int gapped) {
    if (!dma_nstc_on() || h->level < 3) return;
    const double Th = DTL_TH;
    int keep = 0;
    for (int j = 0; j < tb->ns_n; j++) {
        const int64_t R = tb->ns_R[j], a = R + tb->ns_ga[j], b = R + tb->ns_gb[j];
        if (no <= 0 || b > src[no - 1]) { tb->ns_R[keep] = R; tb->ns_mc[keep] = tb->ns_mc[j]; tb->ns_ga[keep] = tb->ns_ga[j]; tb->ns_gb[keep] = tb->ns_gb[j]; keep++; continue; }   // (not yet out)
        if (a < src[0] || gapped >= 0) { tb->ns_have = 0; continue; }            // (its group not all here, or lost reads: afresh)
        // (each group read's native sample: the last output at or before it)
        int lo = 0; while (lo + 1 < no && src[lo + 1] <= a) lo++;
        double sr = 0; int cnt = 0;
        for (int64_t i = a; i <= b; i++) {
            while (lo + 1 < no && src[lo + 1] <= i) lo++;
            sr += tb->ns_mc[j] - 24.0 * (double)(R - i) - (tb->tl_t0 + (double)(nat[lo] - tb->tl_nat0) * Th); cnt++;
        }
        if (!cnt) continue;
        const double r = sr / cnt;
        if (!tb->ns_have) { tb->ns_have = 1; tb->ns_ref = r; tb->ns_pend = 0; continue; }
        static double th = -1; if (th < 0) th = getenv("ARDSP_DMANSTC_TH") ? atof(getenv("ARDSP_DMANSTC_TH")) : 8.0 * Th;
        const double dv = r - tb->ns_ref;
        if (dma_nsw_dbg() > 2) fprintf(stderr, "dma nst: R %lld r %.1f dv %.1f\n", (long long)R, r, dv);
        // (one stamp alone can be off by ~300, the next one back in line: a step is taken when the next stamp shows it
        // too. zi43_n3 still moves 25 times in 2 s, ~300 cycles each (two stamps off, then back), at no cost: |err| 1.5
        // against 1.9 grid samples, lock 98.7 against 98.4 %; the live recording 11 times. Live, narrow ALWAYS at
        // 30 dB 60 s: ~290 moves, 0 lock losses after the start's tune)
        if (tb->ns_pend && fabs(dv - tb->ns_d1) < 0.5 * th) {
            tb->ns_pend = 0;
            if (dma_nstc_on() == 1) {
                tb->tl_t0 += dv; tb->ns_ref = r - dv; tb->ns_fix++;
                if (dma_nsw_dbg() > 1) fprintf(stderr, "dma narrow: stamp at read %lld: count %+.1f cycles off, moved\n", (long long)R, dv);
            } else tb->ns_ref = r;
        } else if (fabs(dv) >= th) { tb->ns_pend = 1; tb->ns_d1 = dv; }
        else { tb->ns_pend = 0; tb->ns_ref = r; }
    }
    tb->ns_n = keep;
    if (tb->ns_n == 4) { for (int j = 0; j < 3; j++) { tb->ns_R[j] = tb->ns_R[j + 1]; tb->ns_mc[j] = tb->ns_mc[j + 1]; tb->ns_ga[j] = tb->ns_ga[j + 1]; tb->ns_gb[j] = tb->ns_gb[j + 1]; } tb->ns_n = 3; }
    {   // (this frame's: mcycle when `items` were written, i.e. read items - 1, as a rule 141 reads into the next block;
        // its group there: reads 0 .. 31 of a block, then 30 at a time between the long spacings)
        const uint32_t p_ = h->items - h->first - h->k - 1;
        if (p_ < 4000) {
            const int g0_ = p_ < 32 ? 0 : 32 + 30 * (int)((p_ - 32) / 30), g1_ = p_ < 32 ? 31 : g0_ + 29;
            const int j = tb->ns_n++;
            tb->ns_R[j] = s0 + (int64_t)(uint32_t)(h->items - h->first) - 1; tb->ns_mc[j] = (double)tb->mc_p;
            tb->ns_ga[j] = (int8_t)(g0_ - (int)p_); tb->ns_gb[j] = (int8_t)(g1_ - (int)p_);
        }
    }
}

// ---- narrow codes on the sample timeline (engine/dma_tl.c; the default; ARDSP_DMATL=0: the counts above / below)
// The layer gives each native sample read its native index (reloads decided from the reads' place in their holds, the
// learnt gap, the FM across the reload and the stamps), 48 reads behind the stream. Here: the samples not read at a
// reload are put in (the sample before turned on at the reload's frequency, as the block-aware count does), so the
// frame's samples are uniform at 250/7 cycles; the time of native index nat is tl_t0 + (nat - tl_nat0) 250/7, started
// from the frame stamps' read time and following it very slowly (1/256 a frame) only to stay near it.
// ARDSP_DMATLDUMP=file: one line per reload, "src n conf" (the first read after it, native samples across, margin).
static int dma_narrow_tl(ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, int64_t s0, int64_t t0, double T,
                         uint16_t *buf, float *tt, int n0, int cap, ardsp_dplan_t *pl) {
    static dtl_out_t o;
    if (!tb->tl) { tb->tl = dtl_new(); tb->tl_have = 0; }
    if (!tb->tl) return n0;
    const dtl_in_t in = {.first = h->first, .k = h->k, .s = s, .level = h->level, .chain = h->chain, .flags = h->flags, .st_idx = h->st_idx,
                         .st_e90 = h->st_e90, .mode = h->mode, .guard = h->guard, .mcycle = h->mcycle, .items = h->items};
    static double tl_ns; static uint64_t tl_rd; struct timespec c0, c1; clock_gettime(CLOCK_MONOTONIC, &c0);
    dtl_push(tb->tl, &in, &o);
    clock_gettime(CLOCK_MONOTONIC, &c1); tl_ns += (double)(c1.tv_sec - c0.tv_sec) * 1e9 + (double)(c1.tv_nsec - c0.tv_nsec); tl_rd += (uint64_t)h->k;
    const double Th = DTL_TH;
    { static int dbg = -1, cnt; if (dbg < 0) dbg = getenv("DTL_DBG") ? atoi(getenv("DTL_DBG")) : 0;
      if (dbg && ++cnt % 500 == 0) { dtl_stats_t st; dtl_get_stats(tb->tl, &st);
        fprintf(stderr, "dtl: B %d reads %llu samples %llu blocks %llu restarts %llu real_eq %llu; margins %llu %llu %llu %llu; n %llu %llu %llu %llu %llu %llu %llu; gap %.1f sd %.1f; stamps %llu sd %.1f; flags %d; %.2f ns/read\n", st.B,
          (unsigned long long)st.reads, (unsigned long long)st.samples, (unsigned long long)st.blocks, (unsigned long long)st.restarts, (unsigned long long)st.real_eq,
          (unsigned long long)st.dec[0], (unsigned long long)st.dec[1], (unsigned long long)st.dec[2], (unsigned long long)st.dec[3],
          (unsigned long long)st.nhist[0], (unsigned long long)st.nhist[1], (unsigned long long)st.nhist[2], (unsigned long long)st.nhist[3], (unsigned long long)st.nhist[4], (unsigned long long)st.nhist[5], (unsigned long long)st.nhist[6],
          st.gap_mean, st.gap_sd, (unsigned long long)st.stamps, st.st_sd, h->flags, tl_ns / (double)(tl_rd ? tl_rd : 1)); } }
    tb->Th = tb->Tn = Th; tb->narrow_blk = 1; tb->nt_have = 0;
    if (o.n == 0) { pl->unif = 1; pl->tu0 = n0 ? tt[0] : 0; return n0; }
    // (the layer counts reads from the 32-bit first read it last restarted at (dtl_reset: every change to narrow), this
    // stage from its own unwrapped count (tb->S, s0): after the stream's first 2^32 reads (262 s) the two differ by
    // k 2^32 and every narrow stint ran on a time axis 1e11 cycles off (no stamp correction, wrong holes and line
    // times, a re-acquisition at its end). The reads as this stage counts them, as dma_wide.inc does with its src0)
    for (int q = 0; q < o.n; q++) o.src[q] = s0 + (int32_t)((uint32_t)o.src[q] - (uint32_t)s0);
    const double rd = tb->A - 0.5 * T - (double)tb->S * T;                         // (read r's hold began about rd + r T)
    int n = n0;
    // (the native index the next sample out would have: the one after the last sample of the frame before)
    int64_t nat_next = tb->tl_nat0 + (int64_t)llround((tb->tcn - tb->tl_t0) / Th);
    if (!tb->tl_have || !tb->hc_have) {                                             // (a fresh start: the mapping from the reads' own time)
        n = 0; pl->npre = 0; tb->tl_nat0 = o.nat[0]; tb->tl_t0 = rd + (double)o.src[0] * T + tb->n_off; tb->tl_have = 1; nat_next = o.nat[0]; tb->tl_fr = 0; tb->ns_have = 0; tb->ns_n = 0;
    }
    if (n0 == 0) pl->npre = 0;
    int64_t nat_first = nat_next;                                                   // (native index of buf[pl->npre])
    static int gapmask = -1; if (gapmask < 0) gapmask = !getenv("ARDSP_DMAGAPMASK") || atoi(getenv("ARDSP_DMAGAPMASK")) != 0;
    pl->ngap = 0;
    FILE *df = dma_dumpf();
    // (reads lost before the layer (frames dropped at a full queue, the decoder behind): the layer's count goes on over
    // them by the reads' mean rate, 0.6906 native samples a read, which is ~13 samples (460 cycles, 10 grid samples) off
    // over one lost DMA frame and on the wrong side of the block changes it cannot count. Live, the narrow stints drop a
    // few frames a second and the tracker lost the lock every ~0.7 s (pulses ~50 samples off; offline, zi43_n3 with 1 %
    // of its frames dropped: 29 lock losses in 2 s, wide 0). So with the switches on, the native index after lost reads
    // is put where the read-time model says, at the layer's offset from it (tl_e; the tl_r step added below counted in).)
    const int gfix = dmaw_on() && dma_nsw_on(); int gapped = -1;
    int64_t src_prev = gfix && tb->tl_fr ? tb->pre_i[63] : -1;
    for (int q = 0; q < o.n && n < cap; q++) {
        if (gfix) {
            if (src_prev >= 0 && o.src[q] - src_prev > 64) {
                const double want = rd + (double)o.src[q] * T - tb->tl_e, have = tb->tl_t0 + (double)(o.nat[q] - tb->tl_nat0) * Th + tb->tl_r;
                if (dma_nsw_dbg() > 1) fprintf(stderr, "dma narrow: %lld reads lost before read %lld, count moved %+.1f cycles\n", (long long)(o.src[q] - src_prev - 1), (long long)o.src[q], want - have);
                tb->tl_t0 += want - have; gapped = q;
                nat_next = o.nat[q] + 65;                                           // (and the frame's samples start here)
            }
            src_prev = o.src[q];
        }
        const int64_t gl = o.nat[q] - nat_next;                                     // (native samples missing before this one)
        if (df && o.conf[q] != 255 && o.conf[q] != 128) fprintf(df, "%lld %lld %d\n", (long long)o.src[q], (long long)(gl + 1), o.conf[q]);
        if (gl > 64 || gl < 0 || n == 0) {
            // (after lost frames, or at the start: the frame's samples start here, on the same mapping; the output grid
            // fills the time between)
            n = 0; pl->npre = 0; pl->ngap = 0; nat_first = o.nat[q]; buf[n++] = o.x[q]; nat_next = o.nat[q] + 1; continue;
        }
        const int g = (int)gl; nat_next = o.nat[q] + 1;
        if (g > 0 && gapmask && pl->ngap < 48) { pl->gap_i[pl->ngap] = (int16_t)n; pl->gap_n[pl->ngap] = (uint8_t)(g > 255 ? 255 : g); pl->ngap++; }
        if (g > 0) {
            const uint16_t x = o.x[q], xp_ = buf[n - 1], xq = n > 1 ? buf[n - 2] : xp_;
            float lr = (float)(int8_t)(xp_ & 0xff), li = (float)(int8_t)(xp_ >> 8);
            const float I = (float)(int8_t)(x & 0xff), Q = (float)(int8_t)(x >> 8), qr = (float)(int8_t)(xq & 0xff), qi = (float)(int8_t)(xq >> 8);
            const float a = (float)atan2_u(Q * lr - I * li, I * lr + Q * li) * (1.0f / 65536.0f), lf = (float)atan2_u(li * qr - lr * qi, lr * qr + li * qi) * (1.0f / 65536.0f);
            const float f = dma_gapf(a, g, lf), c = cosf(2 * (float)M_PI * f), sn = sinf(2 * (float)M_PI * f);
            for (int u = 0; u < g && n < cap; u++) {
                const float nr = lr * c - li * sn, ni = lr * sn + li * c; lr = nr; li = ni;
                int vi = (int)lrintf(lr), vq = (int)lrintf(li); vi = vi < -127 ? -127 : vi > 127 ? 127 : vi; vq = vq < -127 ? -127 : vq > 127 ? 127 : vq;
                if (!vi && !vq) vi = 1;
                buf[n++] = (uint16_t)((uint8_t)(int8_t)vi | (uint16_t)(uint8_t)(int8_t)vq << 8);
            }
        }
        if (n < cap) buf[n++] = o.x[q];
    }
    const int64_t nat_last = nat_next - 1;
    // (follow the reads' own time very slowly: the mean offset of a few outputs)
    // (DMA wide image (ARDSP_DMAW=1), narrow AUTO on: its frames are DMA blocks (mode 43, 4032 reads), whose changes the
    // layer cannot count (no 1024 / 4094 block is found): 96 - 114 cycles there where a read takes ~24, ~1.7 native
    // samples a frame not counted. The follower alone took them out only as its lag grew: after a fresh start (every
    // narrow stint of AUTO) the picture ran ~600 ppm slow for some 0.1 s, enough to lose the line lock. So the time the
    // frame's reads took less the native samples counted, a frame (tl_r, smoothed; kept across stints), goes in at
    // each frame as well.)
    if (dmaw_on() && dma_nsw_on()) {
        if (tb->tl_fr && gapped < 0 && o.src[0] > tb->tl_src_p) {
            const double df = (double)(o.src[0] - tb->tl_src_p) * T - (double)(o.nat[0] - tb->tl_nat_p) * Th;
            if (fabs(df) < 1000.0) tb->tl_r += (df - tb->tl_r) / 16.0;
        }
        const int q0 = gapped > 0 ? gapped : 0;                                    // (not across lost reads)
        tb->tl_fr = 1; tb->tl_src_p = o.src[q0]; tb->tl_nat_p = o.nat[q0];
        tb->tl_t0 += tb->tl_r;
        dma_narrow_stamps(tb, h, s0, o.src, o.nat, o.n, gapped);
    }
    { double e = 0; int c = 0; for (int q = 0; q < o.n; q += 64) { e += rd + (double)o.src[q] * T - (tb->tl_t0 + (double)(o.nat[q] - tb->tl_nat0) * Th); c++; }
      if (c) { tb->tl_e = e / c; tb->tl_t0 += (e / c + tb->n_off) / 256.0; } }   // (n_off: on the wide axis after a switch, else 0)
    if (dma_nsw_dbg() > 2) fprintf(stderr, "dma ntl: frame at %lld e %.1f n_off %.1f r %.1f n %d gapped %d src0 %lld t %.1f model %.1f stamp %.1f\n", (long long)s0, tb->tl_e, tb->n_off, tb->tl_r, o.n, gapped, (long long)o.src[0],
                                   tb->tl_t0 + (double)(o.nat[0] - tb->tl_nat0) * Th, rd + (double)o.src[0] * T, (double)tb->mc_p - 0.5 * T + (double)(o.src[0] - (s0 + (int64_t)(uint32_t)(h->items - h->first))) * T);
    // (the axis's offset from the model goes back to 0 as the wide timeline's does, g1 = 1/16384 a frame: a narrow stint
    // then hands the wide timeline the offset it would have had, and the switches cannot pile it up)
    if (dmaw_on() && dma_nsw_on()) { tb->n_off -= tb->n_off / 16384.0; tb->tl_nfr++; }
    const double tc = tb->tl_t0 + (double)(nat_first - tb->tl_nat0) * Th;           // (time of the first new sample)
    const int nn0 = pl->npre ? n0 : 0;
    pl->unif = 1; pl->tu0 = (float)(tc - (double)t0 - (double)nn0 * Th);
    { const float Thf = (float)Th; for (int i = 0; i < n; i++) tt[i] = pl->tu0 + (float)i * Thf; }
    tb->tcn = tb->tl_t0 + (double)(nat_last + 1 - tb->tl_nat0) * Th; tb->hc_have = 1;
    { const int p = o.n < 64 ? o.n : 64; for (int i = 0; i < p; i++) tb->pre_i[64 - p + i] = o.src[o.n - p + i]; }
    dmatr_e = 0; dmatr_tc = tc; dmatr_N = n - nn0;
    return n;
}

static int dma_narrow(ardsp_tbd_t *tb, const uint16_t *s, int k, int64_t s0, int64_t t0, double T, int contig,
                      uint16_t *buf, float *tt, int n, int cap, ardsp_dplan_t *pl) {
    static int32_t ri[DMA_MAXS], ri2[DMA_MAXS], R[DMA_MAXS + 1]; static uint16_t b2[DMA_MAXS];
    static int16_t cand[DMA_MAXS], act[DMA_MAXS], clo[DMA_MAXS], chi[DMA_MAXS], cpos[256], cdel[256]; static uint8_t ctyp[DMA_MAXS], ctp[256]; static float cdd[DMA_MAXS];
    static int cnt_on = -1; if (cnt_on < 0) cnt_on = getenv("ARDSP_DMACOUNT") ? atoi(getenv("ARDSP_DMACOUNT")) : 1;
    // (test hooks: ARDSP_DMATRUTH = rxbench RXB_TRUTH's file, each read's true holds: counts of what the count still gets
    // wrong; ARDSP_DMAORACLE=1 the true decisions and hold times, 2 the same on the true times, 3 the true decisions on the count)
    static int dtr = -1, orc; static FILE *tru; static int64_t orh_last = -1, orc_h = -1; static int64_t orh[DMA_MAXS], orh2[DMA_MAXS];
    static uint64_t sl_p, sl_m, sl_fr, te_n, te_bad, te_bad2; static double te_s2;
    if (dtr < 0) { tru = getenv("ARDSP_DMATRUTH") ? fopen(getenv("ARDSP_DMATRUTH"), "rb") : NULL; dtr = tru != NULL; orc = dtr && getenv("ARDSP_DMAORACLE") ? atoi(getenv("ARDSP_DMAORACLE")) : 0; }
    if (!tb->nt_have || !contig) { tb->zr = tb->zi = 0; tb->xp = s[0] ^ 1; tb->psi = 0; tb->nt_have = 1; tb->hc_have = 0; tb->zrun = 0; if (!(tb->pr > 1.3 && tb->pr < 1.6)) tb->pr = 35.85 / T; }
    const float ip = (float)(1.0 / tb->pr), cdue = cosf((float)M_PI * ip), cd2 = cdue * cdue, psi0 = tb->psi;
    float zr = tb->zr, zi = tb->zi;
    int havez = zr * zr + zi * zi > 0.04f, nrep = 0, non = 0, nca = 0, zrun = tb->zrun;
    const int havez0 = havez; const float mu0 = havez ? (float)atan2_u(zi, zr) * (1.0f / 65536.0f) : 0;
    const int n0 = n;
    // ---- pass 1: the decisions. (a) the reads equal to the one before (and whether a long run of the off time ended
    // since the equal read before); (b) the grid's decision on each of those, in order; (c) the kept samples, and the
    // candidates for the count (the equal reads and the ends of runs of the off time, in order). (a) and (c) eight reads
    // at a time where the eight have no zero (NEON: bit masks and table lookups; else read by read, as ARDSP_SCALAR)
    static int16_t eqi[DMA_MAXS + 16], ngrp[DMA_MAXS / 8 + 2], hcp[DMA_MAXS]; static uint8_t eqh[DMA_MAXS + 16], gnz[DMA_MAXS / 8 + 2], gkm[DMA_MAXS / 8 + 2], drp[DMA_MAXS];
    static uint8_t pc8[256], pcl[256][8], ctb[256][16];                 // (popcount; popcount of the lanes below; compaction shuffle)
    if (!pc8[255]) for (int msk = 0; msk < 256; msk++) {
        int o = 0;
        for (int b = 0; b < 8; b++) { pcl[msk][b] = (uint8_t)o; if (msk >> b & 1) { ctb[msk][2 * o] = (uint8_t)(2 * b); ctb[msk][2 * o + 1] = (uint8_t)(2 * b + 1); o++; } }
        for (int o2 = o; o2 < 8; o2++) ctb[msk][2 * o2] = ctb[msk][2 * o2 + 1] = 0xff;
        pc8[msk] = (uint8_t)o;
    }
    const int ng = (k + 7) >> 3;
    int ne = 0;
    {
        int zc = zrun, lf = 0, ne_ = 0, non_ = 0; uint16_t xp = tb->xp;
        int16_t *restrict ei = eqi; uint8_t *restrict eh = eqh;
        for (int gi = 0; gi < ng; gi++) {
            const int i0 = gi << 3, i1 = i0 + 8 < k ? i0 + 8 : k;
            unsigned nzm = 0;
#ifdef V3_NEON
            if (i1 - i0 == 8 && zc == 0) {
                static const uint16_t bw[8] = {1, 2, 4, 8, 16, 32, 64, 128}, ln[8] = {0, 1, 2, 3, 4, 5, 6, 7};
                const uint16x8_t vb = vld1q_u16(bw), vx = vld1q_u16(s + i0), vp = vextq_u16(vdupq_n_u16(xp), vx, 7);
                const uint16x8_t nz = vtstq_u16(vx, vx), eq = vandq_u16(vceqq_u16(vx, vp), nz);
                if (vaddvq_u16(vandq_u16(nz, vb)) == 0xff) {              // (no zero: the equal reads' indices, compacted)
                    const unsigned em = vaddvq_u16(vandq_u16(eq, vb)), c = pc8[em];
                    const uint16x8_t li = vaddq_u16(vld1q_u16(ln), vdupq_n_u16((uint16_t)i0));
                    vst1q_u16((uint16_t *)ei + ne_, vreinterpretq_u16_u8(vqtbl1q_u8(vreinterpretq_u8_u16(li), vld1q_u8(ctb[em]))));
                    vst1_u8(eh + ne_, vdup_n_u8(0)); eh[ne_] = (uint8_t)lf;
                    ne_ += (int)c; lf = c ? 0 : lf;
                    non_ += 8; gnz[gi] = 0xff; xp = s[i1 - 1];
                    continue;
                }
            }
#endif
            for (int i = i0; i < i1; i++) {
                const uint16_t x = s[i];
                const int nz = x != 0, eq = nz & (x == xp);
                lf |= nz & (zc > 32); zc = nz ? 0 : zc + 1; xp = x;
                ei[ne_] = (int16_t)i; eh[ne_] = (uint8_t)lf; ne_ += eq; lf &= !eq;
                non_ += nz; nzm |= (unsigned)nz << (i - i0);
            }
            gnz[gi] = (uint8_t)nzm;
        }
        ne = ne_; non = non_;
    }
    nrep = ne;
    DPROF(2, "p1a");
    // (b): the grid's phase of each equal read first (independent), then the decisions in order
    {
        uint16_t *restrict ex = (uint16_t *)hcp;                          // (scratch: hcp is not used yet)
        for (int e = 0; e < ne; e++) {
            float psi = psi0 + (float)(eqi[e] + 1) * ip; psi -= floorf(psi);
            ex[e] = (uint16_t)((unsigned)(int)(psi * 1024.0f) & 1023u);
        }
        memset(drp, 0, (size_t)k);
        static int naive_ = -1; if (naive_ < 0) naive_ = getenv("ARDSP_DMANAIVE") && atoi(getenv("ARDSP_DMANAIVE")) != 0;   // (test: every equal read dropped)
        for (int e = 0; e < ne; e++) {
            if (eqh[e]) { zr = zi = 0; }                                  // (a long run of the off time: the grid learnt again; the
            const unsigned ix = ex[e];                                    // reads wander against the holds, a third of a hold in a few hundred)
            const float c = CL[ix], sn = CL[(ix - 256u) & 1023u], z2 = zr * zr + zi * zi;
            const float dt = c * zr + sn * zi;                            // |z| cos 2 pi (psi - mu)
            // a repeat (dropped, and the grid learns from it) where due: cos 2 pi (psi - mu) > cos pi / p, which is negative
            // (p is kept in 1.40 .. 1.50); a real pair of equal values (kept) where not, or no grid yet (|z| <= 0.2)
            const int keep = !naive_ & (z2 > 0.04f) & (dt < 0) & (dt * dt >= cd2 * z2);
            const float nzr = 0.875f * zr + 0.125f * c, nzi = 0.875f * zi + 0.125f * sn;
            zr = keep ? zr : nzr; zi = keep ? zi : nzi;
            drp[eqi[e]] = (uint8_t)!keep;
        }
    }
    havez = zr * zr + zi * zi > 0.04f;
    DPROF(3, "p1b");
    // (c): the kept samples; for each group of eight its first sample and kept lanes; the ends of the off time's runs
    int nh = 0, istop = k;                                                // (istop: the reads taken, short of k only at cap)
    if (__builtin_expect(dtr, 0)) {                                       // (test: the true holds; the oracle's decisions. Read by read)
        int e = 0;
        for (int i = 0; i < k; i++) {
            if (n >= cap) { istop = i; break; }
            const uint16_t x = s[i]; int c = x ? 1 : 0;
            if (e < ne && eqi[e] == i) { c = drp[i] ? 3 : 2; e++; }
            int keep = c == 1 || c == 2;
            const int t_ = fgetc(tru);
            if (orc_h < 0) orc_h = (int64_t)floor((tb->A + (double)(s0 + i - tb->S) * T) / 35.85); else if (t_ != EOF) orc_h += t_;
            if (orc && t_ != EOF) keep = t_ != 0;
            orh[n] = orc_h;
            if (orc && !x) { buf[n] = 0; ri[n] = i; n += keep; continue; }   // (the oracle: the off time's holds as they were)
            if (!c) { zrun++; continue; }
            if (keep && zrun) {                                           // (the end of a run of the off time: the equal reads in it are its)
                while (nca && cand[nca - 1] == n) nca--;
                cand[nca] = (int16_t)n; ctyp[nca++] = 3; zrun = 0;
            }
            cand[nca] = (int16_t)n; ctyp[nca] = (uint8_t)(c == 3 ? 1 : 2); nca += c >= 2;
            buf[n] = x; ri[n] = i; n += keep;
        }
    } else {
        uint16_t *restrict bo = buf; int32_t *restrict ro = ri;
        for (int gi = 0; gi < ng; gi++) {
            const int i0 = gi << 3, i1 = i0 + 8 < k ? i0 + 8 : k;
            ngrp[gi] = (int16_t)n;
            if (gnz[gi] == 0xff && !zrun && i1 - i0 == 8 && n + 8 <= cap) {
#ifdef V3_NEON
                static const uint16_t ln[8] = {0, 1, 2, 3, 4, 5, 6, 7}; static const uint8_t bw8[8] = {1, 2, 4, 8, 16, 32, 64, 128};
                const unsigned km = 0xffu & ~(unsigned)vaddv_u8(vand_u8(vtst_u8(vld1_u8(drp + i0), vld1_u8(drp + i0)), vld1_u8(bw8)));
                const uint8x16_t sh = vld1q_u8(ctb[km]);
                vst1q_u16(bo + n, vreinterpretq_u16_u8(vqtbl1q_u8(vld1q_u8((const uint8_t *)(s + i0)), sh)));
                const uint16x8_t li = vreinterpretq_u16_u8(vqtbl1q_u8(vreinterpretq_u8_u16(vld1q_u16(ln)), sh));
                const int32x4_t base = vdupq_n_s32(i0);
                vst1q_s32(ro + n, vaddq_s32(base, vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(li)))));
                vst1q_s32(ro + n + 4, vaddq_s32(base, vreinterpretq_s32_u32(vmovl_u16(vget_high_u16(li)))));
#else
                unsigned km = 0; for (int b = 0; b < 8; b++) km |= (unsigned)!drp[i0 + b] << b;
                { int o = n; for (int b = 0; b < 8; b++) { bo[o] = s[i0 + b]; ro[o] = i0 + b; o += km >> b & 1; } }
#endif
                gkm[gi] = (uint8_t)km; n += pc8[km];
                continue;
            }
            unsigned km = 0;
            for (int i = i0; i < i1; i++) {
                if (n >= cap) { istop = i; break; }
                const uint16_t x = s[i];
                if (!x) { zrun++; continue; }
                const int keep = !drp[i];
                if (keep && zrun) { hcp[nh++] = (int16_t)n; zrun = 0; }   // (the end of a run of the off time)
                bo[n] = x; ro[n] = i; n += keep; km |= (unsigned)keep << (i - i0);
            }
            gkm[gi] = (uint8_t)km;
            if (istop < k) break;
        }
        // the candidates in order: each equal read at the sample it went to (kept: its own; dropped: the next), each end
        // of the off time at its first sample; an equal read at the same sample as an end of the off time is that end's
        int h = 0, e0 = 0;
        if (nh == 0 && istop == k) {                                     // (no end of the off time: the equal reads only)
            for (; e0 < ne; e0++) {
                const int i = eqi[e0], gi = i >> 3, b = i & 7, km = gkm[gi];
                cand[nca + e0] = (int16_t)(ngrp[gi] + pcl[km][b]); ctyp[nca + e0] = (uint8_t)(1 + (km >> b & 1));
            }
            nca += ne;
        }
        for (int e = e0; e < ne; e++) {
            const int i = eqi[e]; if (i >= istop) break;
            const int gi = i >> 3, b = i & 7, km = gkm[gi], p = ngrp[gi] + pcl[km][b];
            while (h < nh && hcp[h] <= p) { while (nca && cand[nca - 1] == hcp[h]) nca--; cand[nca] = hcp[h++]; ctyp[nca++] = 3; }
            if (h > 0 && hcp[h - 1] == p) continue;
            cand[nca] = (int16_t)p; ctyp[nca++] = (uint8_t)((km >> b & 1) ? 2 : 1);
        }
        for (; h < nh; h++) { while (nca && cand[nca - 1] == hcp[h]) nca--; cand[nca] = hcp[h]; ctyp[nca++] = 3; }
    }
    tb->zr = zr; tb->zi = zi; tb->xp = s[k - 1]; tb->zrun = zrun;
    { float psi = psi0 + (float)k * ip; tb->psi = psi - floorf(psi); }
    const float mu = havez ? (float)atan2_u(zi, zr) * (1.0f / 65536.0f) : 0;
    // p: the repeats' phase mu drifts by (1/p_true - 1/p) a read; followed as a loop (gain 1/4 a frame). (The share of
    // repeats would say it too, but a carrier near the LO repeats by itself, and that biases it.)
    if (havez0 && havez && k > 1000) {
        float dmu = mu - mu0; dmu -= floorf(dmu + 0.5f);
        const double ipn = 1.0 / tb->pr + 0.25 * (double)dmu / (double)k, pm = 1.0 / ipn;
        if (pm > 1.40 && pm < 1.50) tb->pr = pm;
    } else if (non > 1000 && !havez0) { const double rf = (double)nrep / non, pm = 1.0 / (1.0 - rf); if (pm > 1.40 && pm < 1.50) tb->pr += 0.05 * (pm - tb->pr); }
    DPROF(11, "plan pass 1");
    // ---- the count: the reads' offsets from it (the pre tail's again, on this frame's time base)
    const double tbase = tb->A + (double)(s0 - tb->S) * T - 0.5 * T - (double)t0;   // (kept read i: its hold began about tbase + i T)
    if (!(tb->Th > 30 && tb->Th < 42) || n - n0 < 2 * DMA_W) tb->hc_have = 0;
    if (!tb->hc_have) tb->Th = tb->pr * T;
    const double Th = tb->Th; const float Thf = (float)Th;
    for (int j = 0; j < n0; j++) ri[j] = (int32_t)(tb->pre_i[64 - n0 + j] - s0);
    double tc = tb->tcn - (double)t0;
    if (!tb->hc_have) {
        double sm = 0; for (int j = n0; j < n; j++) sm += T * ri[j] - Th * (j - n0);
        tc = tbase + (n > n0 ? sm / (n - n0) : 0);
    }
    // kept sample j's offset from the count: rho_j = c0 + T ri_j - Th j. Their sums from the running sum of the read
    // indices, exact (R_j = ri_0 + .. + ri_(j-1)): DMA_SR(a, b), the offsets of samples a .. b-1 summed
    const double c0 = tbase - tc + Th * n0;
    { int32_t a = 0; R[0] = 0; for (int j = 0; j < n; j++) { a += ri[j]; R[j + 1] = a; } }
#define DMA_SR(a, b) ((double)((b) - (a)) * c0 + T * (double)(R[b] - R[a]) - 0.5 * Th * ((double)(b) * (double)((b) - 1) - (double)(a) * (double)((a) - 1)))
    int ncor = 0;
    static int stp_on = -1; if (stp_on < 0) stp_on = !getenv("ARDSP_DMASTEP") || atoi(getenv("ARDSP_DMASTEP")) != 0;   // (test: 0 = no step corrections)
    if (stp_on && cnt_on && orc != 1 && orc != 2 && n - n0 >= 2 * DMA_W) {
        // the step at each sample: mean offset of the DMA_W after it less that of the DMA_W before (where both fit; then
        // T (R_(p+W) + R_(p-W) - 2 R_p) / W - Th W)
        const int lo0 = tb->hc_have ? 0 : n0;                            // (the pre tail's offsets: on this count only if it went on)
        const float dW = (float)(T / DMA_W), thW = (float)(Th * DMA_W);
        DPROF(21, "steps S/D");
        // (the end of a run of the off time: its windows stop at the next run's either side, as few as one sample: two
        // runs close together would otherwise share their holds)
        int na = 0, hprev = lo0; const float on = 0.4f * Thf;
        for (int c = 0; c < nca; c++) {
            const int p = cand[c], ty = ctyp[c];
            if (__builtin_expect(ty != 3 && p >= lo0 + DMA_W && p + DMA_W <= n, 1)) {   // (most: as below, without branches)
                const float d0 = dW * (float)(R[p + DMA_W] + R[p - DMA_W] - 2 * R[p]) - thW;
                act[na] = (int16_t)c; clo[na] = (int16_t)(p - DMA_W); chi[na] = (int16_t)(p + DMA_W); cdd[na] = d0;
                na += ty == 2 ? d0 < -on : d0 > on;
                continue;
            }
            float dd; int lo = p - DMA_W > lo0 ? p - DMA_W : lo0, hi = p + DMA_W < n ? p + DMA_W : n;
            if (ctyp[c] == 3) {
                int hn = n; for (int c2 = c + 1; c2 < nca; c2++) if (ctyp[c2] == 3) { hn = cand[c2]; break; }
                if (lo < hprev) lo = hprev;
                if (hi > hn) hi = hn;
                hprev = p;
                if (p - lo < 1 || hi - p < 1) continue;
                dd = (float)(DMA_SR(p, hi) / (hi - p) - DMA_SR(lo, p) / (p - lo));
            } else if (p >= lo0 + DMA_W && p + DMA_W <= n) dd = dW * (float)(R[p + DMA_W] + R[p - DMA_W] - 2 * R[p]) - thW;
            else {
                if (p - lo < 4 || hi - p < 4) continue;
                dd = (float)(DMA_SR(p, hi) / (hi - p) - DMA_SR(lo, p) / (p - lo));
            }
            if (ctyp[c] == 2 ? dd < -on : dd > on) { act[na] = (int16_t)c; clo[na] = (int16_t)lo; chi[na] = (int16_t)hi; cdd[na++] = dd; }
        }
        DPROF(22, "steps cand");
        // largest first, in whole holds; its share in the neighbours' steps taken out
        for (int it = 0; it < 256 && ncor < 256 && na; it++) {
            int bi = -1; float bv = 0.5f * Thf;
            for (int a2 = 0; a2 < na; a2++) { const float dd = ctyp[act[a2]] == 2 ? -cdd[a2] : cdd[a2]; if (dd > bv) { bv = dd; bi = a2; } }
            if (bi < 0) break;
            const int c = act[bi], p = cand[c];
            int del = (int)floorf(cdd[bi] / Thf + 0.5f);
            del = ctyp[c] == 1 ? (del > 1 ? 1 : del) : ctyp[c] == 2 ? -1 : (del > 1024 ? 1024 : del);   // (a dropped read hides one hold at most)
            if (del <= 0 && ctyp[c] != 2) { cdd[bi] = 0; continue; }
            int q = ncor++; while (q > 0 && cpos[q - 1] > p) { cpos[q] = cpos[q - 1]; ctp[q] = ctp[q - 1]; cdel[q] = cdel[q - 1]; q--; }
            cpos[q] = (int16_t)p; ctp[q] = ctyp[c]; cdel[q] = (int16_t)del;
            const float sh = -(float)del * Thf;
            for (int a2 = 0; a2 < na; a2++) {
                const int p2 = cand[act[a2]], lo = clo[a2], hi = chi[a2];
                if (p >= hi || p <= lo) continue;
                cdd[a2] += p >= p2 ? sh * (float)(hi - p) / (float)(hi - p2) : sh * (float)(p - lo) / (float)(p2 - lo);   // (R from p on / R all, L from p on)
            }
            cdd[bi] = 0;                                                 // (each candidate once: its read, or its run of the off time)
        }
    }
    DPROF(12, "plan steps");
    // ---- the corrections applied, in order (a value put back is the sample before, again; the off time's, zeros; a
    // sample put in gets the offset of the one after it and a read index to match, for the next frame's pre tail)
    double se = 0; int ns = 0, m = n;
    if (!ncor) { se = DMA_SR(n0, n); ns = n - n0; }
    else {
        const int f0 = cpos[0]; double sh = 0; int jn = f0;
        se = DMA_SR(n0, f0); ns = f0 - n0; m = f0;
        for (int q = 0; q <= ncor; q++) {
            const int p = q < ncor ? cpos[q] : n;
            if (jn < p) {                                                 // (the samples up to the correction, shifted)
                int len = p - jn; if (len > cap - m) len = cap - m;
                if (len > 0) {
                    memcpy(b2 + m, buf + jn, (size_t)len * sizeof *b2); memcpy(ri2 + m, ri + jn, (size_t)len * sizeof *ri2);
                    if (dtr) memcpy(orh2 + m, orh + jn, (size_t)len * sizeof *orh2);
                    se += DMA_SR(jn, jn + len) + sh * len; ns += len; m += len;
                }
                jn = p;
            }
            if (q == ncor) break;
            const int dl = cdel[q];
            sh -= dl * Th;
            if (dl > 0) for (int a = 0; a < dl && m < cap; a++) {
                const int pp = p < n ? p : n - 1;
                b2[m] = ctp[q] == 3 || !m ? 0 : (m > f0 ? b2[m - 1] : buf[m - 1]); if (dtr) orh2[m] = -1;
                ri2[m] = (int32_t)lrint((T * ri[pp] - Th * pp + sh + Th * m) / T); m++;
            }
            else if (ctp[q] == 2 && jn == p) jn = p + 1;                 // (a repeat kept: out)
        }
        memcpy(buf + f0, b2 + f0, (size_t)(m - f0) * sizeof *buf); memcpy(ri + f0, ri2 + f0, (size_t)(m - f0) * sizeof *ri);
        if (dtr) memcpy(orh + f0, orh2 + f0, (size_t)(m - f0) * sizeof *orh);
    }
#undef DMA_SR
    DPROF(23, "apply copy");
    // (ri now: each sample's read index, for the pre tail; one put in has the read its count says)
    if (zrun && cnt_on && orc != 1 && orc != 2 && ns) {
        // the frame ends in the off time: its holds put in now (one in doubt left out: the next frame's first sample
        // checks it), from the last read's time against the count, less the mean offset of the last samples
        double eL = 0; int nl = 0;
        for (int j = m - 1; j >= n0 && nl < DMA_W; j--) if (buf[j]) { eL += (double)(tbase + T * ri[j] - (tc + Th * (j - n0))); nl++; }
        eL = nl ? eL / nl : 0;
        const double x = (tbase + 0.5 * T + T * (k - 1) - (tc + Th * (m - 1 - n0) + eL)) / Th;
        int mz = (int)floor(x - 0.3); if (mz < 0) mz = 0; if (mz > cap - m) mz = cap - m;
        for (int a = 0; a < mz; a++) { buf[m] = 0; ri[m] = (int32_t)lrint((eL + tc + Th * (m - n0) - tbase) / T); if (dtr) orh[m] = -1; m++; }
    }
    n = m;
    const int N = n - n0;
    const double e = ns > 0 ? se / ns : 0;
    // ---- the times: this frame on the count as it stands; the anchor then follows the mean offset (a type 2 loop)
    pl->unif = 1; pl->tu0 = (float)(tc - (double)n0 * Th);
    for (int i = 0; i < n; i++) tt[i] = pl->tu0 + (float)i * Thf;      // (the pre tail too: on the same count)
    if (__builtin_expect(dtr, 0)) {
        if (orc == 1 || orc == 2) {                                      // (oracle: the true holds' times)
            for (int i = n0; i < n; i++) tt[i] = (float)((double)orh[i] * 35.85 - (double)t0);
            if (orc == 1) { pl->tu0 = tt[n0] - (float)n0 * 35.85f; tb->Th = 35.85; for (int i = 0; i < n; i++) tt[i] = pl->tu0 + (float)i * 35.85f; } else pl->unif = 0;
        } else {                                                         // (holds the count still misses (+) or counts twice (-); times off)
            int64_t lh = orh_last, lj = -1; double mo = 0; int no = 0;
            for (int j = n0; j < n; j++) if (orh[j] >= 0) {
                if (lh >= 0) { const int64_t dd_ = (orh[j] - lh) - (j - (lj < 0 ? n0 - 1 : lj)); if (dd_ > 0) sl_p += (uint64_t)dd_; else sl_m += (uint64_t)-dd_; }
                lh = orh[j]; lj = j; mo += tt[j] - ((double)orh[j] * 35.85 - (double)t0); no++;
            }
            orh_last = lh; sl_fr++; mo = no ? mo / no : 0;
            for (int j = n0; j < n; j++) if (orh[j] >= 0) { const double er = tt[j] - ((double)orh[j] * 35.85 - (double)t0) - mo; te_n++; te_bad += fabs(er) > 18; te_bad2 += fabs(er) > 54; te_s2 += er * er; }
            if ((s0 & 0xfffff) < (uint64_t)k && te_n)
                fprintf(stderr, "count truth: %llu frames, holds missed %llu, counted twice %llu (a frame %.2f); times: off > Th/2 %.3f %%, > 1.5 Th %.3f %%, rms %.2f cycles\n",
                        (unsigned long long)sl_fr, (unsigned long long)sl_p, (unsigned long long)sl_m, (double)(sl_p + sl_m) / sl_fr, 100.0 * te_bad / te_n, 100.0 * te_bad2 / te_n, sqrt(te_s2 / te_n));
        }
    }
    { int sd = 0; for (int q = 0; q < ncor; q++) sd += cdel[q]; dmatr_e = e; dmatr_tc = tc + (double)t0; dmatr_ncor = ncor; dmatr_del = sd; dmatr_N = N; dmatr_nz = k - non; dmatr_ne = ne; dmatr_nh = nh; }
    double de = 0;
    if (dma_k1 < 0) {
        dma_k1 = 0.25; dma_k2 = 1.0 / 64; dma_k1s = getenv("ARDSP_DMAK1") ? atof(getenv("ARDSP_DMAK1")) : 1.0 / 8; dma_k2s = getenv("ARDSP_DMAK2") ? atof(getenv("ARDSP_DMAK2")) : 1.0 / 4096;
    }
    if (fabs(e) > 40 * Th) tb->hc_have = 0;
    else {
        // (a type 2 loop: fast for its first frames, to take up the hold period's first guess, then slow: the holds are
        // rigid, so the frame's mean offset is mostly the reads' wander, which is not to reach the picture)
        if (!tb->hc_have) tb->hc_age = 0;
        const int ag = tb->hc_age++; const double k1 = ag < 32 ? dma_k1 : ag < 128 ? 0.5 * (dma_k1 + dma_k1s) : dma_k1s, k2 = ag < 32 ? dma_k2 : ag < 128 ? 0.25 * dma_k2 : dma_k2s;
        de = k1 * e; tb->Th += k2 * e / (N > 0 ? N : 1); tb->hc_have = 1;
    }
    tb->tcn = tc + (double)N * Th + de + (double)t0;
    { const int p = n < 64 ? n : 64; for (int i = 0; i < p; i++) tb->pre_i[64 - p + i] = s0 + ri[n - p + i]; }
    if (!cnt_on) { pl->unif = 0; for (int i = n0; i < n; i++) tt[i] = (float)(tbase + T * ri[i]); }   // (ARDSP_DMACOUNT=0: the reads' own times)
    { FILE *df = dma_dumpf(); if (df) { const int B_ = tb->bk.B ? tb->bk.B : 1024;
        for (int i = n0 > 0 ? n0 : 1; i < n; i++) if ((s0 + ri[i]) % B_ == 0) fprintf(df, "%lld %d 0\n", (long long)(s0 + ri[i]), (int)lrint((tt[i] - tt[i - 1]) / (250.0 / 7.0))); } }
    static int dbg2 = -1; if (dbg2 < 0) dbg2 = getenv("ARDSP_DMADBG") && atoi(getenv("ARDSP_DMADBG")) >= 2;
    if (dbg2) fprintf(stderr, "dma narrow: kept %d of %d, p %.4f, Th %.4f, offset %.1f cycles, corrections %d\n", N, k, tb->pr, Th, e, ncor);
    tb->Tn = Th;
    DPROF(13, "plan apply");
    return n;
}

// DMA wide on a sample timeline (dma_wide.inc, below)
#define DMAW_HALO 24                                // native samples a frame's last grid sample keeps from its last record
static int dmaw_on(void);
static int dmaw_plan_samples(ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *ev, int64_t s0, int64_t t0, double T,
                             uint16_t *buf, float *tt, int n0, int cap, ardsp_dplan_t *pl);
typedef struct dmaw_fir dmaw_fir_t;
static const dmaw_fir_t *dmaw_fir(float a5, float b5, float c5, int pal, int lm);
static int dmaw_trk_eq(void); static int dmaw_trk_runs(int lowcn);
static int dmaw_lmode(void);
static int dmaw_fir_cmb(const dmaw_fir_t *F, float *cg);
// ---- narrow filter AUTO on the wide timeline: one time axis across a switch (ARDSP_DMAW=1; ARDSP_DMANSW=0: off, as before)
// The radio takes a filter change at its step restart, the sweep hole: the frame that holds it is the old filter's
// reads, the hole, the new filter's. The wide timeline places its samples on its own native count (W, dma_wide.inc),
// e cycles (pl->w4e) from the frame stamps' read-time model; the narrow layer places them on its hold count, which
// follows that model (dma_narrow_tl). Started each on its own axis, the picture moved by e at every switch (zi43_w4:
// ~1800 cycles, 38 grid samples) and the tracker acquired afresh (70 - 280 ms without a picture). So:
//   - wide -> narrow: the narrow layer starts afresh with its axis on the wide one's (n_off = -e: the read-time model
//     less e) and keeps that offset while it follows the model;
//   - narrow -> wide: the wide timeline starts afresh on the narrow layer's axis (w4_seed: its offset from the model);
//   - the frame that holds the switch: the reads after its hole are the new filter's; they are taken from there on by
//     the new filter's layer, the reads before are left out (the sweep hole sits in the vertical blanking, field lines
//     12.5 - 17.5: those are blanking lines) and the time between is filled as after a lost frame;
//   - the radio's filter delays may differ: ARDSP_DMA_NDLY = narrow less wide, cycles (0; measured live).
static int dma_nsw_on(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMANSW") || atoi(getenv("ARDSP_DMANSW")) != 0; return v; }
static int dma_swpos_on(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMASWPOS") || atoi(getenv("ARDSP_DMASWPOS")) != 0; return v; }   // (a switch's place for the tracker: below, "A filter change's place")
static double dma_ndly(void) { static int o; static double v; if (!o) { v = getenv("ARDSP_DMA_NDLY") ? atof(getenv("ARDSP_DMA_NDLY")) : 0; o = 1; } return v; }
static int dma_nsw_dbg(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMANSW_DBG") ? atoi(getenv("ARDSP_DMANSW_DBG")) : 0; return v; }
// Where in the frame the new filter's reads start: each 32-read piece is narrow (5 or more of its receiver-on reads
// repeat the one before: the narrow codes hold each sample for ~1.5 reads, also in the hole's noise) or wide (at most
// one), or neither (fewer than 16 receiver-on reads: an empty hole); the split that agrees best with "the old class,
// then the new" (a change point), if it beats "all old" by 3 pieces or more and 3 or more new pieces follow it: the read
// it starts at (the old filter's reads are left before it, the hole's included where they are new), else -1
static int dma_switch_at(const uint16_t *s, int k, int old_narrow) {
    enum { P = 32, NP = 8192 / 32 }; int8_t c[NP]; int np = 0;
    for (int b = 0; b + P <= k && np < NP; b += P) {
        int nz = 0, rp = 0;
        for (int i = b > 0 ? b : 1; i < b + P; i++) { const int z = s[i] != 0; nz += z; rp += z & (s[i] == s[i - 1]); }
        const int nar = nz >= 16 && rp * 100 > nz * 15, wid = nz >= 16 && rp * 100 <= nz * 5;
        c[np++] = (int8_t)(nar ? (old_narrow ? 1 : -1) : wid ? (old_narrow ? -1 : 1) : 0);   // (+1 the old class, -1 the new)
    }
    int tot = 0; for (int i = 0; i < np; i++) tot += c[i];
    // score(split at q) = sum before q of c - sum from q of c = 2 pre(q) - tot; "all old" = tot
    int pre = 0, best = tot, bq = np, nnew = 0;
    for (int q = 0; q < np; q++) {
        const int sc = 2 * pre - tot;
        if (sc > best) { best = sc; bq = q; }
        pre += c[q];
    }
    if (bq >= np || best - tot < 6) return -1;                      // (3 pieces: the score moves by 2 a piece)
    for (int q = bq; q < np; q++) nnew += c[q] < 0;
    return nnew >= 3 ? bq * P : -1;
}
// (cold, out of line: the plan's own code as before; see "A filter change's place" in ardsp_dma_plan_ev)
static __attribute__((noinline, cold)) int dma_sw_toward(ardsp_t *d, int narrow) {
    return narrow == (__atomic_load_n(&d->rf_narrow_req, __ATOMIC_ACQUIRE) != 0) &&
           __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE) != __atomic_load_n(&d->rf_done, __ATOMIC_ACQUIRE);
}
static __attribute__((noinline, cold)) void dma_sw_place(ardsp_t *d, ardsp_tbd_t *tb, double at) {
    tb->sw_rf = 0;
    const int64_t e = (int64_t)floor(at);
    if (dma_swpos_on()) { d->rf_hole_want = 0; d->rf_at_rd = 1; d->rf_hole_at = e; }
    if (d->dbg) {
        double p = -1;
        if (d->state == ST_TRACK && d->vlock && d->line_len > 100) p = fmod(((double)e - d->pub_ls) / d->line_len + d->pub_fl, d->pal ? 312.5 : 262.5);
        fprintf(stderr, "dbg: the %s filter's reads start in the stream at sample %lld (field line ~%.0f)%s" NL, tb->narrow ? "narrow" : "wide", (long long)e, p,
                dma_swpos_on() ? "" : " (not used: ARDSP_DMASWPOS=0)");
    }
}
// A narrow frame for the reader's evidence (ardsp_dma_evidence, dma_wide.inc), with narrow AUTO on: the plan's rule (a
// repeated value in more than 15 % of the receiver-on reads) on every other read pair; the plan never takes evidence
// for a narrow frame (its layer is dma_tl.c's), so the reader skips it (~65 us a frame on the A55), and the evidence's
// running DC and level stay the wide filter's through a narrow stint (the narrow LO is 2 MHz away). A wide frame taken
// for narrow here only loses its evidence: the plan then makes it itself.
static int dma_frame_narrow(const ardsp_dmahdr_t *h, const uint16_t *s) {
    if (!dma_nsw_on()) return 0;
    const int k = (int)h->k; int non = 0, nrep = 0;
    for (int i = 1; i < k; i += 2) { const int z = s[i] != 0; non += z; nrep += z & (s[i] == s[i - 1]); }
    return non > 100 && nrep * 100 > non * 15;
}
static int dmaw_weak(const ardsp_t *d);
static int dma_tb_slow(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMATB") || atoi(getenv("ARDSP_DMATB")) != 0; return v; }
int ardsp_dma_plan(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dplan_t *pl,
                   uint16_t *buf, float *tt, int cap) { return ardsp_dma_plan_ev(d, tb, h, s, NULL, pl, buf, tt, cap); }
static void dmaw_restart(void);
void ardsp_dma_restart(ardsp_tbd_t *tb) {
    struct dtl *tl = tb->tl;                                           // (the narrow layer's memory: kept, its state reset)
    memset(tb, 0, sizeof *tb); tb->tl = tl; if (tl) dtl_reset(tl);
    dmaw_restart();                                                    // (the wide timeline: a new one, its mapping afresh)
}
// The plan's watchdog: a stream that is read while the plan keeps no sample from it for this many reads (0.5 s at 16.42
// MS/s) has a time base or timeline stuck, and nothing else would ever bring the picture back: 2026-12-05 live, the wide
// timeline's node count (dma_tl4.c new_node) ran into its negative ids after 3293 s, 16.42 MS/s read, 0 kept, picture
// 0.00 MS/s for 30 minutes with the lock flag still up. ARDSP_DMA_WD=reads (0: off).
static int64_t dma_wd_lim(void) { static int64_t v = -1; if (v < 0) v = getenv("ARDSP_DMA_WD") ? atoll(getenv("ARDSP_DMA_WD")) : 8200000; return v; }
int ardsp_dma_plan_ev(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *ev,
                      ardsp_dplan_t *pl, uint16_t *buf, float *tt, int cap) {
    DPROF0();
    v3_rx_init();
    if (v3_l5c == 0) { const char *e = getenv("ARDSP_L5"); v3_set_l5(e ? atof(e) : 0.85); v3_l5g = (float)(e ? atof(e) : 0.85); }
    const int k = (int)h->k;
    pl->cx = NULL; pl->cmb = 0; pl->rb0 = NULL; pl->kap = 0; pl->cxd = NULL; pl->cxr = 0; pl->au_lo = NULL;
    pl->n = 0; pl->m_pre = pl->m_main = 0; pl->fill = 0; pl->hold = 0; pl->unif = 0; pl->tu0 = 0; pl->ngap = 0; pl->w4 = 0; pl->w4c = 0; pl->w4e = 0;
    if (h->flags & 4) { tb->have = 0; tb->npre = 0; return 0; }     // (error frame: the stream is over)
    if (k < 32 || k > 4096) return 0;
    if (tb->wd_pend) ardsp_dma_restart(tb);                            // (the watchdog's, below: from this frame on)
    // ---- time base: absolute sample index and radio time; t(s) = A + (s - S) T, A a smoothed anchor on the frame stamps
    const int64_t s0 = dma_unwrap(&tb->s_hi, &tb->s_last, &tb->s_have, h->first);
    const int64_t mc = dma_unwrap(&tb->mc_hi, &tb->mc_last, &tb->mc_have, h->mcycle);
    const int64_t it = s0 + (int64_t)(uint32_t)(h->items - h->first);      // (items written, on the same 64-bit count)
    int contig = tb->have && s0 == tb->s_next && !(h->flags & 8) && (h->nu || h->chain == tb->chain);   // (level 4: a chain change is no break)
    if (h->nu) for (int u = 0; u < h->nu; u++) { const int q = tb->ub_n++ & 7; if (tb->ub_n >= 16) tb->ub_n -= 8; tb->ub_r[q] = s0 + (u ? h->u0n : 0) + ((h->mode == 57 || h->mode == 59) && (h->chain & 8) ? 30 : 0); tb->ub_c[q] = h->ub[u]; }   // (the tap swap, image g9: the other antenna reaches the tap 29 - 30 reads after the write at the unit change, combine 2026-12-06)
    tb->w4_lost = tb->have && s0 > tb->s_next && s0 - tb->s_next < 4000000 && (h->nu || h->chain == tb->chain);   // (frames lost before this one: dma_wide.inc)
    // (the stamps: mcycle is when `items` samples were written; the rate from consecutive stamps, smoothed; the anchor
    // follows each stamp a quarter of the way: the stamps jitter by the packing's delay, the reads themselves wander)
    if (!tb->have || tb->T < 15 || tb->T > 40) {
        if (!(tb->T >= 15 && tb->T <= 40)) { tb->T = tb->T0 > 0 ? tb->T0 : 24.766; tb->c_abs = -1; }
        tb->A = (double)mc; tb->S = it; tb->it_p = it; tb->mc_p = mc; tb->nst = 0;
    } else if (tb->nst >= 16 && dma_tb_slow()) {
        // (settled: a type 2 loop on the stamps, slow. The stamps jitter far more than the reads: on the owner's VTX
        // (2026-12-04, sample path DMA from the menu) by 1063 cycles sd, in a swing of +-2000 every ~30 frames, while the
        // reads were steady to 0.9 holds (32 cycles) a frame by the hold count. At a quarter a frame that swing went
        // into the picture's time axis: the flywheel saw sync pulses tens of samples off and acquired afresh, a lock
        // lost every few seconds (the live recording replayed: 9 fades and 4 lock losses in 0.75 s before, 1 and 1 now,
        // the same as with the stamps replaced by a straight line). Now the anchor 1/128 a frame, the rate g1^2 / 4
        // (critically damped); faster for its first frames. ARDSP_DMATB=0: the earlier smoothing; ARDSP_DMATBG: 1/g1.)
        const int ag = tb->nst; if (tb->nst < 1000000000) tb->nst++; static double gs = -1; if (gs < 0) gs = getenv("ARDSP_DMATBG") ? atof(getenv("ARDSP_DMATBG")) : 128;
        const double g1 = ag < 64 ? 1.0 / 16 : ag < 256 ? 1.0 / 64 : 1.0 / gs, g2 = g1 * g1 / 4;
        const int64_t di = it - tb->S;
        const double pred = tb->A + (double)di * tb->T, err = (double)mc - pred;
        if (fabs(err) > 20000.0 || di > 4000000 || di <= 0) { tb->A = (double)mc; tb->nst = 0; }   // (a jump: start afresh)
        else {
            tb->A = pred + g1 * err;
            const double Tn_ = tb->T + g2 * err / (double)di;
            if (Tn_ >= 15 && Tn_ <= 40) tb->T = Tn_;
        }
        tb->S = it; tb->it_p = it; tb->mc_p = mc;
    } else {
        const int64_t di = it - tb->it_p;
        if (di > 500 && di < 4000000) {
            const double Tm = (double)(mc - tb->mc_p) / (double)di;
            if (Tm >= 15 && Tm <= 40) { tb->T = tb->nst == 0 ? Tm : tb->nst < 4 ? 0.5 * (tb->T + Tm) : tb->T + 0.05 * (Tm - tb->T); if (tb->nst < 1000000000) tb->nst++; }
        }
        tb->it_p = it; tb->mc_p = mc;
        const double pred = tb->A + (double)(it - tb->S) * tb->T, err = (double)mc - pred;
        if (fabs(err) > 20000.0 || it - tb->S > 4000000 || it <= tb->S) tb->A = (double)mc;   // (a jump: start afresh)
        else tb->A = pred + 0.25 * err;
        tb->S = it;
    }
    const double T = tb->T;
    pl->chain = h->nu ? h->ub[h->nu - 1] : h->chain & 1; pl->T = (float)T; pl->nseg = 0;
    // ---- wide or narrow: the share of repeated values among the receiver-on reads
    int nrep = 0, non = 0, i_ = 1;
#ifdef V3_NEON
    {   // (eight reads at a time: lane counts, at most k / 8 each)
        uint16x8_t an = vdupq_n_u16(0), ar = vdupq_n_u16(0);
        for (; i_ + 8 <= k; i_ += 8) {
            const uint16x8_t x = vld1q_u16(s + i_), nz = vtstq_u16(x, x);
            an = vsubq_u16(an, nz); ar = vsubq_u16(ar, vandq_u16(nz, vceqq_u16(x, vld1q_u16(s + i_ - 1))));
        }
        non = (int)vaddlvq_u16(an); nrep = (int)vaddlvq_u16(ar);
    }
#endif
    for (int i = i_; i < k; i++) { const int nz = s[i] != 0; non += nz; nrep += nz & (s[i] == s[i - 1]); }
    int narrow = non > 200 && nrep * 100 > non * 15, ks = 0, ke = k;
    const int nsw = dmaw_on() && dma_nsw_on();
    if (nsw && tb->have) {
        // (a filter change asked, or the class changed: for 300 frames from then (4.4 fields) each frame is looked at for the
        // place the new filter's reads start; the layers take only one filter's reads)
        const int gen = __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE), want = __atomic_load_n(&d->rf_narrow_req, __ATOMIC_ACQUIRE) != 0;
        // (the filter the engine last asked for (ardsp_set_rxfilter_at, before its POKE): live, frames of the wide filter
        // came out narrow now and then, a frame at a time (a run of held values, mostly after the AFC's LO steps): each a
        // one-frame narrow stint, whose layer had a frame of wide reads to count and put the wide timeline back 10 - 12k
        // cycles off (L3, 2026-12-05: offset 9 -> 56679 cycles in 16 switches, 4 lock losses). So a class against the
        // filter asked is taken only after 8 frames of it in a row (2 ms; a radio the engine did not tell), and the
        // place of a switch is looked for only toward the filter asked.)
        if (narrow != tb->narrow && narrow != want) {
            if (++tb->cls_against < 8) narrow = tb->narrow;
        } else tb->cls_against = 0;
        if (gen != tb->rf_gen_seen || narrow != tb->narrow) { tb->rf_gen_seen = gen; tb->scan_left = 300; }
        if (tb->scan_left > 0 && want == tb->narrow) tb->scan_left = 0;
        if (tb->scan_left > 0) {
            tb->scan_left--;
            const int q = dma_switch_at(s, k, tb->narrow);
            if (q >= 0) {
                if (k - q >= 256) { narrow = !tb->narrow; ks = q; }      // (the new filter's from q on: the reads before left out)
                else { narrow = tb->narrow; ke = q; }                    // (too few new ones: the old filter's up to q, the new from the next frame)
                tb->scan_left = 0;
            } else if (narrow != tb->narrow) tb->scan_left = 0;          // (no place found: the whole frame is the new filter's)
            if (dma_nsw_dbg() > 1) fprintf(stderr, "dma scan: frame at %lld class %d (was %d) split %d\n", (long long)s0, narrow, tb->narrow, q);
        }
    }
    if (nsw && narrow != tb->narrow && tb->have) {
        // one time axis across the switch (above dma_nsw_on)
        if (narrow) {
            tb->n_off = tb->w4_have ? -tb->w4e_last - dma_ndly() : 0;
            tb->tl_have = 0; tb->hc_have = 0; tb->tl_nfr = 0; if (tb->tl) dtl_reset(tb->tl);
        } else {
            // (the wide timeline on the narrow axis: its offset from the read-time model as the layer measured it. Not
            // where that has no settled measure: a stint of fewer than 16 frames out, or a last frame 1000 cycles or more
            // from the layer's target, -n_off (wide reads counted as narrow ones: the switch's frame where its place was
            // not found, 2000+ cycles off); then the offset the stint started with, which the layer follows)
            const int ok = tb->tl_have && tb->tl_nfr >= 16 && fabs(tb->tl_e + tb->n_off) < 1000.0;
            tb->w4_seed = 1; tb->w4_seed_off = (ok ? tb->tl_e : -tb->n_off) - dma_ndly();
        }
        tb->nsw_n++;
        if (dma_nsw_dbg()) fprintf(stderr, "dma switch %d: %s, reads %d .. %d of the frame at %lld, offset %.1f cycles\n", tb->nsw_n, narrow ? "narrow" : "wide", ks, ke, (long long)s0,
                                   narrow ? tb->n_off : -tb->w4_seed_off);
        // (toward the filter asked, the change not yet taken over: this frame's first sample is where the tracker's
        // levels move, below at the frame's ring index)
        tb->sw_rf = dma_sw_toward(d, narrow);
    }
    if (narrow != tb->narrow) contig = 0, tb->npre = 0;
    tb->narrow = narrow; pl->wide = !narrow;
    ardsp_dmahdr_t hk; const ardsp_dmahdr_t *hp = h; const uint16_t *sk = s;   // (the reads the layers take: from ks on)
    if (ks || ke < k) { hk = *h; hk.first = h->first + (uint32_t)ks; hk.k = (uint32_t)(ke - ks); hp = &hk; sk = s + ks; }
    // ---- the frame's samples with their times (cycles from t0); first the kept tail of the frame before
    int64_t t0 = (int64_t)floor(tb->A + (double)(s0 - tb->S) * T);
    // (narrow, block-aware: the frame's times on the hold count's own axis, which runs from the frame stamps' by a few
    // hundredths of a percent; across lost frames it goes on by the reads lost)
    if (narrow && (dma_blk_on() || dma_tl_on()) && tb->hc_have && tb->narrow_blk && s0 >= tb->s_next && s0 - tb->s_next < 4000000)
        t0 = (int64_t)floor(tb->tcn + (double)(s0 - tb->s_next) * T);
    int n = 0;
    if (contig && tb->npre > 0) {
        for (int i = 0; i < tb->npre; i++) { buf[n] = tb->pre_s[i]; tt[n] = (float)(tb->pre_t[i] - (double)t0); n++; }
    } else tb->npre = 0;
    pl->npre = n;
    int nw4 = -1;
    if (!narrow && dmaw_on()) { nw4 = dmaw_plan_samples(tb, hp, sk, hp != h ? NULL : ev, s0 + ks, t0, T, buf, tt, n, cap, pl); if (nw4 >= 0) { n = nw4; pl->w4 = 1; } }
    d->w4live = nw4 >= 0;                                              // (the tracker's burst_kq: on the timeline only)
    if (nw4 >= 0) d->w4cg = 1; else if (narrow) d->w4cg = 0;             // (the status's colour gain figure, ardsp_colour_info)
    if (nsw) { tb->w4_have = nw4 >= 0; if (nw4 >= 0) tb->w4e_last = pl->w4e; }
    if (!narrow && nw4 >= 0) { tb->nt_have = 0; tb->narrow_blk = 0; }
    else if (!narrow) {
        for (int i = 0; i < k && n < cap; i++) { buf[n] = s[i]; tt[n] = (float)((double)(s0 + i - tb->S) * T + tb->A - (double)t0); n++; }
        tb->nt_have = 0; tb->narrow_blk = 0;
    } else { DPROF(10, "plan start"); {   // (the block-aware count while its bursts can be trusted: with C/N from 13 dB, to below 11; under that the read-by-read
        // count, whose sync held better at C/N 7 on the owner's VTX: 78 % of lines on the pulses against 75 %, half the lines lost)
        const double cn = d->ripple > 0.002f ? -20.0 * log10((double)d->ripple) - 3.0 : 0;
        static double cn_on = -1, cn_off; if (cn_on < 0) { cn_on = getenv("ARDSP_DMABLKCN") ? atof(getenv("ARDSP_DMABLKCN")) : 13; cn_off = cn_on - 2; }
        if (!tb->blk_sel && cn >= cn_on) tb->blk_sel = 1; else if (tb->blk_sel && cn < cn_off) tb->blk_sel = 0;
    }
    if (dma_tl_on()) n = dma_narrow_tl(tb, hp, sk, s0 + ks, t0, T, buf, tt, n, cap, pl);
    else if (dma_blk_on() && tb->blk_sel) n = dma_narrow_blk(tb, s, k, s0, t0, T, contig, buf, tt, n, cap, pl, d->pal); else { tb->narrow_blk = 0; n = dma_narrow(tb, s, k, s0, t0, T, contig, buf, tt, n, cap, pl); } }
    pl->n = n; pl->t0 = t0; pl->Tn = narrow ? (float)tb->Tn : pl->w4 ? pl->Tn : V3_NATIVE_CYC;
    if (n > pl->npre) tb->wd_reads = 0;                                // the watchdog (above dma_wd_lim): a restart at the next frame
    else if (dma_wd_lim() > 0 && (tb->wd_reads += k) >= dma_wd_lim()) {
        const uint64_t c = ++d->s_dmawd;
        if (c <= 5 || c % 100 == 0) fprintf(stderr, "ardsp: DMA watchdog: %lld reads and no sample kept (%s): the plan's time base and timelines start afresh (restart %llu)\n",
                                            (long long)tb->wd_reads, narrow ? "narrow" : nw4 >= 0 ? "wide timeline" : "wide", (unsigned long long)c);
        tb->wd_reads = 0; tb->wd_pend = 1;
    }
    {   // the native clock's phase the frames before found (a starting point for this one's; written back by the work)
        const double cr = (double)tb->c_abs + (double)t0 * (7.0 / 125.0);
        pl->c_prev = tb->c_abs >= 0 ? (float)(cr - floor(cr)) : 0.5f; pl->c_ok = 0; pl->c_out = &tb->c_abs;
    }
    tb->s_next = s0 + k; tb->chain = h->chain & 1; tb->have = 1;
    {   // the tail for the next frame
        const int p = n < DMA_PRE ? n : DMA_PRE;
        for (int i = 0; i < p; i++) { tb->pre_s[i] = buf[n - p + i]; tb->pre_t[i] = (double)tt[n - p + i] + (double)t0; }
        tb->npre = p;
    }
    if (n < 16) { pl->n = 0; return 0; }
    // ---- level diagnostics, DC offset, sweep holes (from the new samples)
    const double fr_cyc = (double)k * T;                                // (the frame's span; v3's frames: ~174.6k cycles)
    const float al = (float)(fr_cyc / 174570.0);
    // (the tracker's levels are circular with the period wrap_mhz: v3's is its mean step's 8.7 MHz; here the step's own
    // alias, 11.2 MHz (two native samples, or one of the narrow codes' 11.16 MS/s), the window the values are put in)
    { static float wr = -1; if (wr < 0) wr = getenv("ARDSP_DMAWRAP") ? (float)atof(getenv("ARDSP_DMAWRAP")) : V3_FS_MHZ / 2; d->unit_mhz = wr / 65536.0f; d->wrap_mhz = wr; }
    float fr_amp = 0, fr_rip = -1;
    {
        int cl = 0, cnt = 0, dn = 0; float am = 0, si = 0, sq = 0, thr = 0.4f * d->amp; const float off = 0.25f * d->amp;
        const int c = pl->chain; float su[2][2] = {{0, 0}, {0, 0}}; int du[2] = {0, 0};   // (level 4: the DC per unit, for its chain)
        for (int b = 0; b + 32 <= k; b += 32) {
            int weak = 0;
            for (int j = b + 5; j < b + 32; j += 10) {
                const uint16_t x = s[j]; const int I = (int8_t)(x & 0xff), Q = (int8_t)(x >> 8), ai = abs(I), aq = abs(Q);
                const float a = (ai > aq ? ai + 0.4f * aq : aq + 0.4f * ai);
                cl += (ai >= 126 || aq >= 126); am += a; cnt++; weak += a < off;
                if (x != s[j - 1] && a > thr) { si += I; sq += Q; dn++; if (h->nu) { const int uu = j >= h->u0n; su[uu][0] += I; su[uu][1] += Q; du[uu]++; } }
            }
            // Sweep hole: as v3's six sampled stream lines (22 us) of no signal; nine (31 us) inside the broad pulses' lines
            const int64_t tb_ = narrow || pl->w4 ? 0 : t0 + (int64_t)tt[pl->npre + b];
            if (weak == 3) {
                if (d->hole_run++ == 0) d->hole_t0 = narrow || pl->w4 ? (int64_t)(tb->A + (double)(s0 + b - tb->S) * T - (pl->w4 ? pl->w4e : nsw && tb->tl_have ? tb->tl_e : 0)) : tb_;
                if (d->hole_run == 16 && d->hole_qk < 8) { d->hole_qt[d->hole_qk] = d->hole_t0; d->hole_qn[d->hole_qk++] = 9; }
            } else {
                if (d->hole_run >= 11 && d->hole_run < 16 && d->hole_qk < 8) { d->hole_qt[d->hole_qk] = d->hole_t0; d->hole_qn[d->hole_qk++] = 6; }
                d->hole_run = 0;
            }
        }
        if (cnt) {
            d->amp += 0.05f * al * (am / cnt - d->amp); d->clip += 0.05f * al * (100.0f * cl / cnt - d->clip);
            d->amp_ch[c] += 0.05f * al * (am / cnt - d->amp_ch[c]);
            if (h->nu) { for (int u = 0; u < h->nu; u++) if (du[u] > 25) { float *o = d->dcx[h->ub[u]]; const float a_ = 0.02f * al * (float)(u ? (int)h->k - h->u0n : h->u0n) / (float)h->k;
                o[0] += a_ * (su[u][0] / du[u] - o[0]); o[1] += a_ * (su[u][1] / du[u] - o[1]); } }
            else if (dn > 50) { float *o = d->dcx[c]; o[0] += 0.02f * al * (si / dn - o[0]); o[1] += 0.02f * al * (sq / dn - o[1]); }
            fr_amp = am / cnt;
        }
    }
    DPROF(20, "plan levels");
    const float al_fr = al;
    {   // C/N from the envelope ripple, I/Q balance: as v3, over windows of 15 samples about as far apart as the CPU's reads
        // (wide: every second read; narrow: the kept samples). One window in 60 samples (the reader's time: ~40 windows a
        // frame, the ripple's spread the same; a frame's median from fewer)
        // Without the fade hold (which needs each frame's ripple) every second frame only, its updates twice as large.
        int hist[64] = {0}, tot = 0; const int st = narrow ? 1 : 2, c = pl->chain, cn_now = d->hold_ms > 0 || !(tb->cn_skip++ & 1);
        const float al = d->hold_ms > 0 ? al_fr : 2 * al_fr;
        const float qa = d->iqbal ? d->iq_a : 0, qb = d->iqbal ? d->iq_b : 0, oi = d->dcx[c][0], oq = d->dcx[c][1];
        double sii = 0, sqq = 0, siq = 0; int sn = 0;
        // (eight windows at a time: their samples gathered sixteen to a window, the sixteenth a pad, then the sums as
        // plain loops the vectorizer takes)
        for (int wb = cn_now ? pl->npre : n; wb + 15 * st <= n; ) {
            float A1[128], A2[128], LI[128], LQ[128], LX[128]; uint8_t ZC[128]; uint16_t xb[128]; int nw = 0;
            for (; nw < 8 && wb + 15 * st <= n; nw++, wb += 60 * st) {
                for (int j = 0; j < 15; j++) xb[16 * nw + j] = buf[wb + j * st];
                xb[16 * nw + 15] = 0;
            }
            for (int u = 0; u < 16 * nw; u++) {
                const uint16_t x = xb[u]; const int ri = (int8_t)(x & 0xff), rq = (int8_t)(x >> 8);
                const float mk = (u & 15) != 15;
                const float I = (float)ri - oi, Q0 = (float)rq - oq, Q = Q0 + qa * Q0 + qb * I, a = sqrtf(I * I + Q * Q) * mk;
                A1[u] = a; A2[u] = a * a; LI[u] = I * I * mk; LQ[u] = Q0 * Q0 * mk; LX[u] = I * Q0 * mk;
                ZC[u] = (uint8_t)(((x == 0) | (ri >= 126) << 1 | (ri <= -126) << 1 | (rq >= 126) << 1 | (rq <= -126) << 1) & ((u & 15) != 15 ? 3 : 0));
            }
            for (int w = 0; w < nw; w++) {
                float s1 = 0, s2 = 0, li = 0, lq = 0, lx = 0; unsigned zf = 0;
                for (int j = 0; j < 16; j++) { const int u = 16 * w + j; s1 += A1[u]; s2 += A2[u]; li += LI[u]; lq += LQ[u]; lx += LX[u]; zf |= ZC[u]; }
                const float mean = s1 * (1.0f / 15), var = s2 * (1.0f / 15) - mean * mean;
                if ((zf & 1) || mean < 4) continue;
                if (!(zf & 2) && mean > 0.6f * d->amp) { sii += li; sqq += lq; siq += lx; sn += 15; }
                int b = (int)(sqrtf(var > 0 ? var : 0) / mean * 200.0f); if (b > 63) b = 63;
                hist[b]++; tot++;
            }
        }
        if (tot >= 20) {
            int acc = 0, b = 0;
            while (b < 63 && (acc += hist[b]) * 5 < tot) b++;
            d->ripple += 0.02f * al * (((float)b + 0.5f) / 200.0f - d->ripple); fr_rip = ((float)b + 0.5f) / 200.0f;
        }
        if (d->iqbal == 2 && sn >= 300 && sqq > 0 && sii > 0) {
            const double r = sii / sqq, x = siq / sqrt(sii * sqq);
            if (r > 0.8 && r < 1.3 && x > -0.2 && x < 0.2) {
                d->iq_r += 0.002 * al * (r - d->iq_r); d->iq_x += 0.002 * al * (x - d->iq_x);
                const double g = sqrt(d->iq_r), cc = sqrt(1.0 - d->iq_x * d->iq_x);
                d->iq_a = (float)(g / cc - 1.0); d->iq_b = (float)(-d->iq_x / cc);
            }
        }
    }
    DPROF(14, "plan C/N");
    if (d->hold_ms > 0) {   // fade hold: as v3
        if (d->amp_ref <= 0) d->amp_ref = fr_amp;
        const int bad = fr_rip > v3_hold_rip || (fr_rip < 0 && fr_amp < 0.1f * d->amp_ref);
        if (d->lev_init && bad && fr_amp < d->amp_ref * (float)pow(10.0, -v3_hold_db / 20.0)) {
            d->hold_us += fr_cyc / 400.0; pl->hold = d->hold_us <= 1000.0 * d->hold_ms; d->held_frames += (uint64_t)pl->hold;
        } else { d->hold_us = 0; if (!bad) d->amp_ref += 0.002f * al * (fr_amp - d->amp_ref); }
    } else d->amp_ref = 0;
    // ---- levels snapshot (the tracker may be moving them: ardsp_set_rxfilter), as v3
    double Sc_; int32_t Ct_; int rf_pend, nar; double rf_dl;
    for (;;) {
        const int q0 = __atomic_load_n(&d->rf_seq, __ATOMIC_ACQUIRE);
        if (q0 & 1) continue;
        Sc_ = d->Sc; Ct_ = d->Ct; nar = d->narrow;
        rf_pend = __atomic_load_n(&d->rf_gen, __ATOMIC_ACQUIRE) != __atomic_load_n(&d->rf_done, __ATOMIC_ACQUIRE);
        rf_dl = rf_pend ? d->rf_dmhz : 0;
        if (__atomic_load_n(&d->rf_seq, __ATOMIC_ACQUIRE) == q0) break;
    }
    { static int np = -1; if (np < 0) np = getenv("ARDSP_NPROFILE") ? atoi(getenv("ARDSP_NPROFILE")) != 0 : 1; nar = nar && np; }
    pl->narrow = nar;
    pl->lev_ok = d->lev_init && d->lev_good >= 60 && d->g > 0.8;
    pl->g = (float)d->g; pl->vsmooth = d->vsmooth;
    pl->qa = d->iqbal ? d->iq_a : 0; pl->qb = d->iqbal ? d->iq_b : 0;
    pl->dI = d->dc_off ? 0 : d->dcx[pl->chain][0]; pl->dQ = d->dc_off ? 0 : d->dcx[pl->chain][1];
    for (int q = 0; q < pl->nseg; q++) { pl->seg_dI[q] = d->dc_off ? 0 : d->dcx[pl->seg_c[q]][0]; pl->seg_dQ[q] = d->dc_off ? 0 : d->dcx[pl->seg_c[q]][1]; }
    {   // the window each step's frequency is placed in (MHz, vt = LO - f): its top, from the sync tip with room for the
        // sync edge's overshoot; before the levels, around the window centre the tracker's boot found (Ct)
        const double G = d->g > 0.5 ? d->g : 1.8;
        double top = pl->lev_ok ? Sc_ + 1.1 * G + 0.1 : Ct_ * (double)d->unit_mhz + 0.5 * d->wrap_mhz;
        if (rf_pend) top += 0.5 * rf_dl;
        pl->wtop = (float)top;
        // (the wide stage on the timeline, dma_wide.inc: a one-native step's alias is 22.4 MHz, so its window is centred on
        // the signal (the middle of sync tip .. white, or the boot's window centre) and holds every overshoot; a
        // two-native step's 11.2 MHz cannot hold both the sync edge's overshoot and white's: below w4z2 (v3's sync-zone
        // top, ztop x 40 IRE over the tip, less 11.2 MHz) its value may be that overshoot wrapped, and the neighbours decide)
        // (matched native rate: its window fs wide, the same centre)
        double t1 = dmaw_mt ? (pl->lev_ok ? Sc_ - 1.75 * G + 0.5 * dmaw_fsd : Ct_ * (double)d->unit_mhz + 0.5 * dmaw_fsd)
                            : pl->lev_ok ? Sc_ - 1.75 * G + 11.2 : Ct_ * (double)d->unit_mhz + 11.2;
        if (rf_pend) t1 += 0.5 * rf_dl;
        pl->w4top1 = (float)t1;
        pl->w4z2 = pl->lev_ok && !rf_pend ? (float)(dmaw_mt ? Sc_ + d->ztop * G - 0.5 * dmaw_fsd : Sc_ + d->ztop * G - 11.2) : -1e9f;
    }
    {   // reception options: as v3
        const int wk = d->weak_assist, weak = v3_rx_weak(d);
        d->lowsnr_now = weak; pl->cweak = v3_cg_weak(d);          // (the DMA wide colour gate: the weak one below its own level)
        pl->cr = v3_cr >= 0 ? v3_cr : 3;
        static float ncr_rip = -1;
        if (ncr_rip < 0) ncr_rip = (float)pow(10.0, -((getenv("ARDSP_NCR_CN") ? atof(getenv("ARDSP_NCR_CN")) : 10.5) + 3.0) / 20.0);
        if (nar && v3_cr < 0 && !(d->ripple > ncr_rip)) pl->cr = 0;
        const int l5on = v3_l5low_env ? v3_l5low_on : wk;
        pl->lowcn = (pl->cr || l5on || d->nrauto || wk) && weak;
        int l5x = l5on && pl->lowcn; d->weak_active = pl->lowcn;
        static int nl5 = -1; if (nl5 < 0) nl5 = getenv("ARDSP_NLUMA") ? atoi(getenv("ARDSP_NLUMA")) : 1;
        if (nar && (nl5 == 1 || (nl5 == 2 && weak))) l5x = 1;
        // the luma filter for the fine grid (made again when the sharpness or the choice changes)
        static float key[2][3] = {{-1, -1, -1}, {-1, -1, -1}}, tab[2][DMA_FL + 1];
        const float a5 = l5x ? v3_l5low[0] : v3_l5a, b5 = l5x ? v3_l5low[1] : v3_l5b, c5 = l5x ? v3_l5low[2] : v3_l5c;
        if (key[l5x][0] != a5 || key[l5x][1] != b5 || key[l5x][2] != c5) { dma_design(a5, b5, c5, tab[l5x]); key[l5x][0] = a5; key[l5x][1] = b5; key[l5x][2] = c5; }
        memcpy(pl->fir, tab[l5x], sizeof pl->fir);
        // (the detail mode, dma_wide.inc: not on the low-C/N taps; mode 2's interpolation-loss lift (+2 dB of luma noise)
        // only while the signal is not weak (v3_rx_weak: video SNR below ARDSP_RXCN, 15 dB): mode 1 there)
        int lm_ = l5x ? 0 : dmaw_lmode(); if ((lm_ == 2 || lm_ == 5) && weak) lm_ = 1;
        if (pl->w4) pl->w4fir = dmaw_fir(a5, b5, c5, d->pal && !l5x && !dmaw_weak(d), lm_);   // (PAL weak: NTSC's band, as the CPU path's)
        // (the same taps with the tracking filter's [1 1 1] lift on top, for frames the tracking filter works on at a
        // signal that is not weak: dmaw_trk_eq; else the plain ones)
        if (pl->w4) pl->w4fir_eq = !l5x && dmaw_trk_eq() && dmaw_trk_runs(0) ? dmaw_fir(a5, b5, c5, d->pal && !dmaw_weak(d), lm_ | 16) : pl->w4fir;
    }
    { float t = d->recgate * d->amp; pl->a2rec = t * t; }
    pl->chroma = d->colour;
    pl->fsc = d->pal ? 4.43361875 : 3.579545;
    pl->palimg = d->pal && !d->legacy && (d->palcol & 4);
    // ---- grid bookkeeping, as v3: the output continues exactly from the frame before; after a hole in the stream the
    // missing stretch is filled with empty samples (pl->fill), so that line and field timing stay right
    const double step = 400e6 / d->fs, hf = 0.5 * step;
    const double margin = pl->w4 ? (dmaw_mt ? DMAW_HALO * dmaw_tnd : DMAW_HALO * (double)V3_NATIVE_CYC) : (DMA_FL + 4) * hf;   // (the filters' reach on the fine grid; wide on the timeline: on the native samples)
    const double tfirst = (double)tt[0] + margin + (pl->npre ? 0 : hf), tend = (double)tt[n - 1] - margin;
    double tg = tb->gh ? tb->t_next : (double)t0 + tfirst;
    {
        const double need = ((double)t0 + tfirst - tg) / step;
        // (time gone back: the grid past the first new sample. Not the first of the pre tail: in the narrow codes its
        // span varies, 64 kept samples of a stretch of no signal are some 200 reads)
        const double need_new = ((double)t0 + (double)tt[pl->npre] - tg) / step;
        if (need > 840000.0 || need_new < -64.0) tg = (double)t0 + tfirst;
        else if (need > 1024.0) { pl->fill = (int)need - 32; tg += (double)pl->fill * step; }
    }
    int m_pre = (int)ceil(((double)t0 + tfirst - tg) / step); if (m_pre < 0) m_pre = 0; if (m_pre > 8192) m_pre = 8192;
    if (pl->fill > 0 && dmaw_on()) {                                   // (the hole's place for the tracker, gap_coast; on the DMA wide image's path, where the axis keeps the stamps' time across it)
        d->gap_ps = d->w_n; d->gap_pe = d->w_n + pl->fill + m_pre;
        __atomic_add_fetch(&d->gap_gen, 1, __ATOMIC_RELEASE);
    }
    const double tr0 = tg + m_pre * step - (double)t0;
    int m_main = (int)floor((tend - tr0) / step) + 1; if (m_main < 0) m_main = 0; if (m_main > 8192 - m_pre) m_main = 8192 - m_pre;
    pl->m_pre = m_pre; pl->m_main = m_main; pl->tr0 = (float)tr0; pl->fstep = (float)step;
    pl->sc0 = fmod(((double)t0 + tr0) * (pl->fsc / 400.0), 1.0);          // subcarrier phase (turns) at the first output sample
    {   // (detail mode 5, the line comb: its ring once made (ardsp_set_dma_detail); the envelope where this frame's taps are
        // mode 5's (not on a weak signal), else "none" (the tracker's comb then leaves those lines alone))
        struct ardsp_cmb *const cm_ = __atomic_load_n(&d->cmb, __ATOMIC_ACQUIRE);
        if (cm_ && pl->w4 && pl->chroma) {
            pl->rb0 = d->rb; pl->cx = cm_->x; pl->kap = step * pl->fsc / 400.0;
            float cg_ = 0; pl->cmb = dmaw_fir_cmb((const dmaw_fir_t *)pl->w4fir, &cg_);
            if (pl->cmb) { cm_->cg = cg_; cm_->kap = pl->kap; }
        }
    }
    // A filter change's place, from the reads' own class (the switch above: narrow codes repeat, wide reads do not), so at
    // any C/N: the tracker moves its levels at the line after this frame's first sample (rf_step, "at its sweep hole").
    // Before, with no sweep hole seen (DMA wide at a weak signal: the hole count stood still from the first fade on, live
    // 2026-12-05) and the levels too noisy to tell (rlev: only the samples near the old level count), the tracker took
    // the change at field line 24 or after 800 lines whatever the radio did, and every line between the radio's change
    // and that was drawn on levels 2 MHz off (~43 IRE: black or white streaks across the picture, the sync slicer off
    // with them: torn lines). ARDSP_DMASWPOS=0: as before.
    if (tb->sw_rf) dma_sw_place(d, tb, (double)d->w_n + pl->fill + m_pre);
    // sweep holes found above: their place in the field (ardsp_hole), with v3's rule for the broad pulses
    for (int q = 0; q < d->hole_qk; q++) {
        const int64_t ht = d->hole_qt[q];
        if (ht - d->hole_last <= 800000 && ht - d->hole_last > -800000) continue;   // (both ways: the time base may have started afresh)
        int valid = 0; float pos = 0;
        const double e = ((double)(ht - t0) - tr0) / step + (double)d->w_n + pl->fill + m_pre;
        if (d->state == ST_TRACK && d->vlock && d->line_len > 100) {
            const double ll = d->line_len;
            const int base = (d->pal ? 312 : 262); int len0 = base + (d->pub_tg & 1), len1 = 2 * base + 1 - len0;
            double p = (e - d->pub_ls) / ll + d->pub_fl;
            for (int it2 = 0; it2 < 4 && p >= len0; it2++) { p -= len0; const int t_ = len0; len0 = len1; len1 = t_; }
            if (p < 0) p += len1;
            if (p >= 0 && p < base + 1) { pos = (float)p; valid = 1; }
        }
        if (valid && pos >= 2.0f && pos < 7.0f && d->hole_qn[q] < 9) continue;
        d->hole_last = ht; d->hole_pos = e;
        d->hole_fl = pos; d->hole_valid = valid; d->hole_cnt++;
        if (dmaw_on() && d->rf_hole_want > 0 && d->hole_cnt == d->rf_hole_want) d->rf_hole_at = (int64_t)e;   // (a filter / LO change taken there, as v3)
    }
    d->hole_qk = 0;
    if (d->state == ST_TRACK && d->line_len > 100) {
        const int steady = d->pll_fast == 0 && d->pll_age > 400;
        d->lt_t = (double)t0 + tr0 + (d->pub_ls - ((double)d->w_n + pl->fill + m_pre)) * step;
        d->lt_per = d->line_len * step; d->lt_fl = steady && d->vlock ? d->pub_fl : -1; d->lt_n++;
    } else d->lt_fl = -2;
    tb->t_next = tg + (m_pre + m_main) * step; tb->gh = 1;
    {   // (test: ARDSP_DMATRACE=file, one line a frame: the plan's time axis and the count's corrections)
        static FILE *trf; static int tro = -1; static double wsum;
        if (tro < 0) { trf = getenv("ARDSP_DMATRACE") ? fopen(getenv("ARDSP_DMATRACE"), "w") : NULL; tro = trf != NULL; }
        if (tro) {
            fprintf(trf, "%lld %d %d %.3f %d %d %d %.6f %.6f %.6f %.2f %.2f %d %d %d %d %d %d %lld %u %.0f\n", (long long)s0, k, h->flags, (double)t0 + tr0, m_pre, m_main, pl->fill,
                    T, narrow ? tb->Tn : 0.0, narrow ? tb->pr : 0.0, dmatr_e, dmatr_tc - ((double)t0 + tr0), dmatr_ncor, dmatr_del, dmatr_N, dmatr_nz, dmatr_ne, dmatr_nh, (long long)mc, h->items, wsum + pl->fill + m_pre);
            wsum += pl->fill + m_pre + m_main;
        }
    }
    DPROF(15, "plan rest");
    return m_pre + m_main;
}

// wide: the native-sample count k of each step (1 or 2) and the native samples' times.
// A read at time t (cycles) holds native sample floor(7 t / 125 + c); the reads' times are known only to a few cycles
// (the time base is a line through the frame stamps, the reads themselves wander by bus arbitration), so c is found
// from the data and followed as it wanders. Each step whose two candidate frequencies (k = 1: angle x 22.4 MHz; k = 2:
// x 11.2, on the alias nearest the step before) differ enough tells its own k against the step before's frequency
// (wrong on ~2 % of the told steps in clean picture: edges); a told k puts c in an interval (k = 2 exactly when
// frac(7 t / 125 + c) of the step's earlier read lies within 2 - r of 1, r = native samples per read). c is the
// intersection of the recent intervals, each widened by DMA_DRIFT per read for the wander; forward and backward over
// the frame, the two intersected (an interval does not count twice by being in both). Three told steps in a row that
// do not fit start afresh from the last one (a step of the timing).
#define DMA_DRIFT 0.012f
static void dma_kvote(struct ardsp_dscratch *sc, const ardsp_dplan_t *pl, int n) {
    const float *th = sc->th; const float r7 = 7.0f / 125.0f;
    uint8_t *dv = sc->dv;
    {   // told steps: k where its two candidates differ enough, against the step before's frequency (decision feedback)
        float fref = 0; int have = 0; const float P2 = V3_FS_MHZ / 2;
        dv[0] = 0;
        for (int i = 1; i < n; i++) {
            dv[i] = 0;
            if (!sc->stv[i]) { have = 0; continue; }
            const float f1 = th[i] * V3_FS_MHZ;                         // k = 1 (turns -0.5 .. 0.5: the one alias in 22.4 MHz)
            if (!have) { fref = f1; have = 1; continue; }               // (no reference: the first step after a gap)
            float f2 = th[i] * P2; f2 += P2 * floorf((fref - f2) / P2 + 0.5f);   // k = 2, nearest alias to the reference
            const float d1 = fabsf(f1 - fref), d2 = fabsf(f2 - fref);
            if (fabsf(d1 - d2) > 0.9f && (d1 < 1.6f || d2 < 1.6f)) { dv[i] = d1 < d2 ? 1 : 2; const float m = fabsf(d1 - d2) * 10.0f; sc->dm[i] = (uint8_t)(m > 255 ? 255 : m); }
            fref = d1 < d2 ? f1 : f2;
        }
    }
    float *lo_f = sc->pr, *hi_f = sc->pi;                               // (scratch: the forward pass's interval per read)
    const float c0 = pl->c_prev;
    float lo = pl->c_ok ? c0 - 0.25f : c0 - 0.5f, hi = pl->c_ok ? c0 + 0.25f : c0 + 0.5f; int conf = 0;
    lo_f[0] = lo; hi_f[0] = hi;
    for (int i = 1; i < n; i++) {
        lo -= DMA_DRIFT; hi += DMA_DRIFT;
        if (hi - lo > 1.0f) { const float m = 0.5f * (lo + hi); lo = m - 0.5f; hi = m + 0.5f; }
        if (dv[i]) {
            const float p = sc->tau[i - 1] * r7, lim = 2.0f - (sc->tau[i] - sc->tau[i - 1]) * r7;
            float a = dv[i] == 2 ? lim - p : -p, b = dv[i] == 2 ? 1.0f - p : lim - p;
            const float sh = floorf(0.5f * (lo + hi) - 0.5f * (a + b) + 0.5f); a += sh; b += sh;
            const float nl = a > lo ? a : lo, nh = b < hi ? b : hi;
            if (nl <= nh) { lo = nl; hi = nh; conf = 0; }
            else if (++conf >= 3) { lo = a; hi = b; conf = 0; }
        }
        lo_f[i] = lo; hi_f[i] = hi;
    }
    // backward, intersected with the forward pass: c per read (the middle of what both allow)
    float *cr = sc->pw;
    {
        float bl = lo, bh = hi; int bc = 0;
        for (int i = n - 1; i >= 0; i--) {
            float l = lo_f[i] > bl ? lo_f[i] : bl, hh = hi_f[i] < bh ? hi_f[i] : bh;
            if (l > hh) {                                               // (the two disagree: the shift that brings them nearest)
                const float s = floorf(0.5f * (lo_f[i] + hi_f[i]) - 0.5f * (bl + bh) + 0.5f);
                l = lo_f[i] - s > bl ? lo_f[i] - s : bl; hh = hi_f[i] - s < bh ? hi_f[i] - s : bh;
                if (l > hh) { l = hh = 0.25f * (lo_f[i] + hi_f[i] - 2 * s + bl + bh); }
            }
            cr[i] = 0.5f * (l + hh);
            if (i == 0) break;
            bl -= DMA_DRIFT; bh += DMA_DRIFT;
            if (bh - bl > 1.0f) { const float m = 0.5f * (bl + bh); bl = m - 0.5f; bh = m + 0.5f; }
            if (dv[i]) {
                const float p = sc->tau[i - 1] * r7, lim = 2.0f - (sc->tau[i] - sc->tau[i - 1]) * r7;
                float a = dv[i] == 2 ? lim - p : -p, b = dv[i] == 2 ? 1.0f - p : lim - p;
                const float sh = floorf(0.5f * (bl + bh) - 0.5f * (a + b) + 0.5f); a += sh; b += sh;
                const float nl = a > bl ? a : bl, nh = b < bh ? b : bh;
                if (nl <= nh) { bl = nl; bh = nh; bc = 0; }
                else if (++bc >= 3) { bl = a; bh = b; bc = 0; }
            }
        }
    }
    // (c for the next frame: the last read's, in absolute time)
    if (pl->c_out) { const double ca = (double)cr[n - 1] - (double)pl->t0 * (7.0 / 125.0); *pl->c_out = (float)(ca - floor(ca)); }
    // native index of every read: floor(p + c), never fewer or more native samples a step than the read rate allows
    const double r = (double)pl->T * (7.0 / 125.0); const int kmin = r < 1.001 ? 1 : (int)floor(r + 1e-3), kmax = (int)ceil(r - 1e-3) > kmin ? (int)ceil(r - 1e-3) : kmin;
    for (int i = 0; i < n; i++) {
        double x = floor((double)sc->tau[i] * (7.0 / 125.0) + (double)cr[i]);
        if (i) { if (x < sc->ph[i - 1] + kmin) x = sc->ph[i - 1] + kmin; else if (x > sc->ph[i - 1] + kmax) x = sc->ph[i - 1] + kmax; }
        sc->ph[i] = x;
    }
    // a step told clearly enough keeps its own k where c says otherwise (the read's own timing jitter, which c cannot
    // follow read by read): it moves that read's native index (and only it, so the next step's k changes the other way)
    static float told = -1; if (told < 0) told = getenv("ARDSP_DMATOLD") ? (float)atof(getenv("ARDSP_DMATOLD")) : 2.0f;
    for (int i = 1; i + 1 < n; i++) {
        if (!dv[i] || (float)sc->dm[i] < told * 10.0f) continue;
        const int k = (int)(sc->ph[i] - sc->ph[i - 1]);
        if (k == dv[i] || dv[i] < kmin || dv[i] > kmax) continue;
        const double x = sc->ph[i - 1] + dv[i];
        if (x + kmin <= sc->ph[i + 1] && x + kmax >= sc->ph[i + 1]) sc->ph[i] = x;   // (only where the next step stays possible)
    }
    sc->kk[0] = 1;
    for (int i = 1; i < n; i++) { const int kx = (int)(sc->ph[i] - sc->ph[i - 1]); sc->kk[i] = (uint8_t)(kx < 0 ? 0 : kx > 7 ? 7 : kx); }
    // the native sample's time: its index back to cycles (c taken out), plus the mean read lag
    for (int i = 0; i < n; i++) sc->tau[i] = (float)((sc->ph[i] - (double)cr[i]) * (125.0 / 7.0)) + DMA_WOFF;
}

// angle of (x, y) in turns, whole arrays: atan2_u's polynomial in float, written for the vectorizer (NEON on the box)
static void dma_angles(const float *restrict y, const float *restrict x, float *restrict out, int n) {
    for (int i = 0; i < n; i++) {
        const float xx = x[i], yy = y[i], ax = fabsf(xx), ay = fabsf(yy);
        const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        const float q = mn / (mx + 1e-30f), s = q * q;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * q + q;
        r = ay > ax ? 1.57079637f - r : r;
        r = xx < 0 ? 3.14159274f - r : r;
        r = yy < 0 ? -r : r;
        out[i] = r * (float)(0.5 / M_PI);
    }
}
// click repair (ARDSP_CR=3, as v3 pass 3b): a step far from the median of the up to four steps around it (two before,
// already repaired, two after) takes the alias nearest that median, if within ARDSP_CR_NEAR of it. P: the alias (MHz) of
// every step (Pc > 0), or of each step from its duration (Pc = 0). (Far from the median is far from one of the steps
// too, so v3's test "far from any" is not made first.)
static void dma_click(struct ardsp_dscratch *sc, int n, float Pc) {
    float *restrict f = sc->f; const uint8_t *restrict stv = sc->stv;
    const float big = v3_cr_big, near = v3_cr_near;
    for (int q = 1; q < n; q++) {
        if (!stv[q]) continue;
        const int va = q - 2 >= 1 && stv[q - 2], vb = stv[q - 1], vc = q + 1 < n && stv[q + 1], vd = q + 2 < n && stv[q + 2];
        float pr;
        if (va & vb & vc & vd) {                                        // (the usual case: the median of four, no sort)
            const float a = f[q - 2], b = f[q - 1], c = f[q + 1], d = f[q + 2];
            const float lo1 = a < b ? a : b, hi1 = a < b ? b : a, lo2 = c < d ? c : d, hi2 = c < d ? d : c;
            const float mn = lo1 < lo2 ? lo1 : lo2, mx = hi1 > hi2 ? hi1 : hi2;
            pr = 0.5f * (a + b + c + d - mn - mx);
        } else {
            float v[4]; int nv = 0;
            if (va) v[nv++] = f[q - 2];
            if (q - 1 >= 1 && vb) v[nv++] = f[q - 1];
            if (vc) v[nv++] = f[q + 1];
            if (vd) v[nv++] = f[q + 2];
            if (nv < 2) continue;
            for (int a_ = 1; a_ < nv; a_++) { const float t = v[a_]; int b_ = a_ - 1; while (b_ >= 0 && v[b_] > t) { v[b_ + 1] = v[b_]; b_--; } v[b_ + 1] = t; }
            pr = nv & 1 ? v[nv >> 1] : 0.5f * (v[(nv >> 1) - 1] + v[nv >> 1]);
        }
        const float P = Pc > 0 ? Pc : 400.0f / (sc->tau[q] - sc->tau[q - 1]), x = f[q], dv_ = x - pr;
        if (fabsf(dv_) <= big * P) continue;
        const float alt = x - P * floorf(dv_ / P + 0.5f);
        if (fabsf(alt - pr) < near * P) f[q] = alt;
    }
}

// the same for the narrow samples (one alias P): first, for every sample, the usual case (four valid neighbours) from
// the values as they came, and whether the sample is that far from them; then in order, as above, with that where no
// neighbour before was just changed
static void dma_click_n(struct ardsp_dscratch *sc, int n, float P) {
    float *restrict f = sc->f, *restrict pm = sc->re; uint8_t *restrict far_ = sc->kk; const uint8_t *restrict stv = sc->stv;
    const float bigP = v3_cr_big * P, nearP = v3_cr_near * P;
    for (int q = 2; q + 2 < n; q++) {
        const float a = f[q - 2], b = f[q - 1], c = f[q + 1], d = f[q + 2];
        const float lo1 = a < b ? a : b, hi1 = a < b ? b : a, lo2 = c < d ? c : d, hi2 = c < d ? d : c;
        const float mn = lo1 < lo2 ? lo1 : lo2, mx = hi1 > hi2 ? hi1 : hi2, pr = 0.5f * (a + b + c + d - mn - mx);
        pm[q] = pr; far_[q] = (uint8_t)(fabsf(f[q] - pr) > bigP);
    }
    int lm = -8;                                                         // (the last sample changed)
    for (int q = 1; q < n; q++) {
        if (!stv[q]) continue;
        const int va = q - 2 >= 1 && stv[q - 2], vb = stv[q - 1], vc = q + 1 < n && stv[q + 1], vd = q + 2 < n && stv[q + 2];
        float pr;
        if (va & vb & vc & vd) {
            if (q - lm > 2) { if (!far_[q]) continue; pr = pm[q]; }
            else {
                const float a = f[q - 2], b = f[q - 1], c = f[q + 1], d = f[q + 2];
                const float lo1 = a < b ? a : b, hi1 = a < b ? b : a, lo2 = c < d ? c : d, hi2 = c < d ? d : c;
                const float mn = lo1 < lo2 ? lo1 : lo2, mx = hi1 > hi2 ? hi1 : hi2;
                pr = 0.5f * (a + b + c + d - mn - mx);
            }
        } else {
            float v[4]; int nv = 0;
            if (va) v[nv++] = f[q - 2];
            if (q - 1 >= 1 && vb) v[nv++] = f[q - 1];
            if (vc) v[nv++] = f[q + 1];
            if (vd) v[nv++] = f[q + 2];
            if (nv < 2) continue;
            for (int a_ = 1; a_ < nv; a_++) { const float t = v[a_]; int b_ = a_ - 1; while (b_ >= 0 && v[b_] > t) { v[b_ + 1] = v[b_]; b_--; } v[b_ + 1] = t; }
            pr = nv & 1 ? v[nv >> 1] : 0.5f * (v[(nv >> 1) - 1] + v[nv >> 1]);
        }
        const float x = f[q], dv_ = x - pr;
        if (fabsf(dv_) <= bigP) continue;
        const float alt = x - P * floorf(dv_ / P + 0.5f);
        if (fabsf(alt - pr) < nearP) { f[q] = alt; lm = q; }
    }
}

// the receiver's off time and its recovery (as v3, in time): v[i] = 0 for the samples not to be used
static void dma_valid(struct ardsp_dscratch *sc, int n, float a2rec, int nlow, int ngood, int nback) {
    uint8_t *restrict v = sc->v; const float *restrict a2 = sc->a2; const float a2off = 0.5f * a2rec;
    if (!(a2rec > 0)) { memset(v, 1, (size_t)n); return; }
    int strong = 0, lowrun = 0, good = 0; const int nn = n < 12 ? n : 12;
    for (int j = 0; j < nn; j++) strong += a2[j] > a2rec;
    int rec = strong < 5;
    for (int i = 0; i < n; i++) {
        // (sixteen at once where nothing can happen: no off time running, none of them low; the usual case)
        if (!rec && !(i & 15) && i + 16 <= n) {
            float lo = a2[i]; for (int j = 1; j < 16; j++) lo = a2[i + j] < lo ? a2[i + j] : lo;
            if (!(lo < a2off)) { lowrun = 0; __builtin_memset(v + i, 1, 16); i += 15; continue; }
        }
        const float p = a2[i]; int vi = 1;
        if (p < a2off) {
            if (++lowrun == nlow) { rec = 1; good = 0; for (int bk = 1; bk <= nback && i - bk >= 0; bk++) v[i - bk] = 0; }
        } else lowrun = 0;
        if (rec) { if (p > a2rec) { if (++good >= ngood) rec = 0; } else good = 0; vi = 0; }
        v[i] = (uint8_t)vi;
    }
}
// atan2 (turns) of one step's phase advance, as dma_angles
static inline float dma_turns(float yy, float xx) {
    const float ax = fabsf(xx), ay = fabsf(yy), mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    const float q = mn / (mx + 1e-30f), s = q * q;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * q + q;
    r = ay > ax ? 1.57079637f - r : r;
    r = xx < 0 ? 3.14159274f - r : r;
    r = yy < 0 ? -r : r;
    return r * (float)(0.5 / M_PI);
}
// The tail, from the fine grid to the output, in chunks of DMA_CM output samples: everything a chunk needs (its fine
// samples and DMA_CR either side) stays in the first-level cache (32 KB on the box's cores: passes over whole frames
// ran at the speed of the shared cache). Narrow: the fine samples are made here too, from the uniform samples.
#include "dma_wide.inc"
#ifndef DMA_CM
#define DMA_CM 192
#endif
#define DMA_CR 12
#define DMA_CN (2 * DMA_CM + 2 * DMA_CR + 1)
int ardsp_dma_work(ardsp_dscratch_t *sc, const ardsp_dplan_t *pl, const uint16_t *buf, const float *tt, ardsp_smp_t *restrict out) {
    static const ardsp_smp_t none = {0};
    const int n = pl->n, M = pl->m_pre + pl->m_main;
    if (pl->w4) return dmaw_work(sc, pl, buf, tt, out);
    if (pl->hold || n < 16) { for (int m = 0; m < M; m++) out[m] = none; return M; }
    const int J0 = DMA_FL + 4, NF = 2 * (M - pl->m_pre) + 2 * J0 + 1;
    if (NF > DMA_NF) return 0;
    DPROF0();
    const float rate = pl->wide ? 400.0f / pl->T : 400.0f / pl->Tn;   // (MS/s of the samples)
    const int nlow = (int)lrintf(0.69f * rate), ngood = (int)lrintf(1.84f * rate), nback = (int)lrintf(0.92f * rate);
    const float dI = pl->dI, dQ = pl->dQ, qa = pl->qa, qb = pl->qb;
    const float h = 0.5f * pl->fstep;                                    // (fine grid: twice the output rate)
    const float Th = pl->Tn, P = 400.0f / Th;
    if (!pl->wide) {
        // ---- narrow: power and frequency of every step in one pass (the phase advance on the one alias P, inside the
        // window [wtop - P, wtop)); samples uniform in time (the hold count)
        float *restrict a2 = sc->a2, *restrict f = sc->f;
        const float base = pl->wtop / P - 1.0f;
        {
            const uint16_t x = buf[0]; const float I = (float)(int8_t)(x & 0xff) - dI, Q0 = (float)(int8_t)(x >> 8) - dQ, Q = Q0 + qa * Q0 + qb * I;
            a2[0] = I * I + Q * Q; f[0] = 0;
        }
        for (int i = 1; i < n; i++) {
            const uint16_t x = buf[i], y = buf[i - 1];
            const float I = (float)(int8_t)(x & 0xff) - dI, Q0 = (float)(int8_t)(x >> 8) - dQ, Q = Q0 + qa * Q0 + qb * I;
            const float Ip = (float)(int8_t)(y & 0xff) - dI, Qp0 = (float)(int8_t)(y >> 8) - dQ, Qp = Qp0 + qa * Qp0 + qb * Ip;
            const float t = dma_turns(Q * Ip - I * Qp, Q * Qp + I * Ip);
            a2[i] = I * I + Q * Q; f[i] = (t - floorf(t - base)) * P;
        }
        DPROF(1, "samples+angles");
        dma_valid(sc, n, pl->a2rec, nlow, ngood, nback);
        for (int q = 0; q < pl->ngap; q++) {                       // (samples put in at a reload: no frequency from them)
            const int a = pl->gap_i[q] - 1, b = pl->gap_i[q] + pl->gap_n[q];
            for (int i = a < 0 ? 0 : a; i <= b && i < n; i++) sc->v[i] = 0;
        }
        { uint8_t *restrict stv = sc->stv; const uint8_t *restrict v = sc->v; stv[0] = 0; for (int i = 1; i < n; i++) stv[i] = v[i] & v[i - 1]; }
        DPROF(0, "valid");
        if (pl->lowcn && pl->cr >= 3) dma_click_n(sc, n, P);
        DPROF(4, "click");
    } else {
        // ---- samples: I, Q (offsets and balance out), power; validity
        {
            float *restrict I = sc->I, *restrict Q = sc->Q, *restrict a2 = sc->a2;
            for (int i = 0; i < n; i++) {
                const uint16_t x = buf[i];
                const float Ii = (float)(int8_t)(x & 0xff) - dI, Q0 = (float)(int8_t)(x >> 8) - dQ, Qi = Q0 + qa * Q0 + qb * Ii;
                I[i] = Ii; Q[i] = Qi; a2[i] = Ii * Ii + Qi * Qi;
            }
        }
        dma_valid(sc, n, pl->a2rec, nlow, ngood, nback);
        DPROF(0, "valid");
        // ---- phase advance of each step (turns; flipped: sync tip highest, as v3)
        {
            const float *restrict I = sc->I, *restrict Q = sc->Q; float *restrict re = sc->re, *restrict im = sc->im;
            for (int i = 1; i < n; i++) { re[i] = Q[i] * Q[i - 1] + I[i] * I[i - 1]; im[i] = Q[i] * I[i - 1] - I[i] * Q[i - 1]; }
            dma_angles(im + 1, re + 1, sc->th + 1, n - 1); sc->th[0] = 0;
        }
        DPROF(1, "samples+angles");
        // ---- native samples per step and the native samples' times
        for (int i = 0; i < n; i++) sc->tau[i] = tt[i];
        sc->stv[0] = 0;
        for (int i = 1; i < n; i++) sc->stv[i] = sc->v[i] & sc->v[i - 1] & (uint8_t)(tt[i] > tt[i - 1]);
        dma_kvote(sc, pl, n);
        static int dbg = -1; static FILE *tru; static uint64_t t_n, t_bad, t_dbad, t_dn, t_kd, t_runs; static int t_run;
        if (dbg < 0) { dbg = getenv("ARDSP_DMADBG") ? atoi(getenv("ARDSP_DMADBG")) : 0; tru = getenv("ARDSP_DMATRUTH") ? fopen(getenv("ARDSP_DMATRUTH"), "rb") : NULL; }
        if (tru) {                                                      // (test: the synthetic stream's true k of every read, rxbench RXB_TRUTH)
            for (int i = pl->npre; i < n; i++) {
                const int k = fgetc(tru); if (k == EOF) break;
                if (i == 0 || !sc->stv[i]) continue;
                t_n++; t_bad += sc->kk[i] != k; t_dbad += sc->dv[i] && sc->dv[i] != k; t_dn += sc->dv[i] != 0; t_kd += sc->dv[i] && sc->kk[i] != k; t_run = sc->kk[i] != k ? t_run + 1 : 0; if (t_run == 20) t_runs++;
            }
            if (dbg) fprintf(stderr, "dma truth: steps %llu told %.1f %% k wrong %.3f %% (told steps %.3f %%) told wrong %.3f %% runs of 20 wrong %llu\n", (unsigned long long)t_n, 100.0 * t_dn / (t_n ? t_n : 1), 100.0 * t_bad / (t_n ? t_n : 1), 100.0 * t_kd / (t_dn ? t_dn : 1), 100.0 * t_dbad / (t_dn ? t_dn : 1), (unsigned long long)t_runs);
        }
        if (dbg) {
            int hk[8] = {0}, agree = 0, dis = 0, nv = 0;
            for (int i = 1; i < n; i++) { if (!sc->stv[i]) continue; nv++; hk[sc->kk[i] & 7]++; if (sc->dv[i]) { if (sc->dv[i] == sc->kk[i]) agree++; else dis++; } }
            fprintf(stderr, "dma: n %d wide %d T %.3f valid %d k0 %d k1 %d k2 %d k3+ %d vote agree %d dis %d wtop %.2f lev %d\n", n, pl->wide, pl->T, nv, hk[0], hk[1], hk[2], hk[3] + hk[4] + hk[5] + hk[6] + hk[7], agree, dis, pl->wtop, pl->lev_ok);
        }
        DPROF(2, "k");
        // ---- frequency of each step on its own alias, inside the window [wtop - P, wtop) (P = the alias, MHz)
        const float wtop = pl->wtop;
        for (int i = 1; i < n; i++) {
            if (!sc->stv[i] || !sc->kk[i]) { sc->stv[i] = 0; sc->f[i] = 0; continue; }
            const float dur = sc->tau[i] - sc->tau[i - 1];
            if (dur <= 1.0f || dur > 80.0f) { sc->stv[i] = 0; sc->f[i] = 0; continue; }
            const float Pk = 400.0f / dur;                              // (k = 1: 22.4 MHz; k = 2: 11.2)
            float x = sc->th[i] * Pk;
            x -= Pk * floorf((x - (wtop - Pk)) / Pk);
            sc->f[i] = x;
        }
        DPROF(3, "freq");
        if (pl->lowcn && pl->cr >= 3) dma_click(sc, n, 0);
        DPROF(4, "click");
        // ---- phase (turns) at the native sample times, restarted after every invalid step
        for (int i = 0; i < n; i++) sc->ph[i] = i && sc->stv[i] ? sc->ph[i - 1] + (double)sc->f[i] * (double)(sc->tau[i] - sc->tau[i - 1]) * (1.0 / 400.0) : 0;
        DPROF(5, "phase");
        // ---- fine grid: fine sample j is the mean frequency over [u_j - h/2, u_j + h/2), u_j = tr0 + (j - J0) h
        int i = 1;
        double pa = 0; int va = 0;                                       // phase at the bin's left edge, valid
        for (int j = 0; j <= NF; j++) {
            const float b = pl->tr0 + ((float)(j - J0) - 0.5f) * h;     // (edge between fine j-1 and j)
            while (i < n - 1 && sc->tau[i] <= b) i++;
            int vb = 0; double pb = 0;
            if (b >= sc->tau[i - 1] && b < sc->tau[i] && sc->stv[i]) { vb = 1; pb = sc->ph[i - 1] + (double)sc->f[i] * (double)(b - sc->tau[i - 1]) * (1.0 / 400.0); }
            if (j > 0) {
                // valid when both edges are and no invalid step lies between them (the phase is restarted there)
                int run_ok = va && vb;
                if (run_ok) { for (int q = i; q > 0 && sc->tau[q - 1] > b - 2 * h; q--) if (!sc->stv[q]) { run_ok = 0; break; } }
                sc->g[j - 1] = run_ok ? (float)((pb - pa) * 400.0 / (double)h) : 0; sc->gv[j - 1] = (uint8_t)run_ok;
            }
            pa = pb; va = vb;
        }
        DPROF(6, "fine grid");
    }
    // ---- the tail, chunk by chunk. Narrow fine grid: fine sample j is the mean frequency over [u_j - h/2, u_j + h/2),
    // u_j = tr0 + (j - J0) h. In hold units from sample 0 the bin is [x_j, x_j + r), r = h / Th < 1: within step
    // k = floor(x_j) + 1 (from sample k-1 to k), and into step k+1 by w = (frac(x_j) + r - 1) / r of it when it reaches
    // that far. Tracking path (357 ns: trapezoid over seven fine samples, all valid); chroma: the high pass (fine value
    // less the tracking value) times the subcarrier, summed over the colour box (17 fine samples, 1 us) at each output
    // sample, with its gate; luma: the fine grid's filter at each output sample. (Written as plain loops over small
    // arrays where the vectorizer can take them: on the box's in-order cores the passes with gathers or a carried
    // dependency are the slow ones.)
    const int Mo = M - pl->m_pre;
    for (int m = 0; m < pl->m_pre; m++) out[m] = none;
    float gl_[DMA_CN + 8], wl[DMA_CN], pt[DMA_CN + 8], o7[DMA_CN + 8];
    float sr[DMA_CN + 8], si[DMA_CN + 8], sw[DMA_CN + 8], se[DMA_CN + 8], yv[DMA_CM], cu[DMA_CM], cv[DMA_CM];
    int32_t kl[DMA_CN]; uint8_t gvl_[DMA_CN], a3[DMA_CN], a7[DMA_CN], a17[DMA_CN]; float ge[DMA_CN / 2 + 1], go[DMA_CN / 2 + 1];
    const float r = h / Th, ir = 1.0f / r, xa = (pl->tr0 - ((float)J0 + 0.5f) * h - pl->tu0) / Th;
    const double kf = pl->fsc * h / 400.0, sc0 = pl->sc0 - kf * J0;     // subcarrier turns per fine sample, at fine sample 0
    const float gcomp = (float)(1.0 / (sin(M_PI * pl->fsc * 2 * h / 400.0) / (M_PI * pl->fsc * 2 * h / 400.0)));
    // (the subcarrier e^(-2 pi i phase) by rotation: four lanes a step of four fine samples, each chunk started afresh
    // from the frame's start by whole chunks, in double)
    const double w0 = 2 * M_PI * sc0, wst = 2 * M_PI * kf;
    double czr = cos(w0 + 3 * wst), czi = sin(w0 + 3 * wst);            // (fine sample 3 of the first chunk)
    const double cchr = cos(2 * DMA_CM * wst), cchi = sin(2 * DMA_CM * wst);
    const float r4r = (float)cos(4 * wst), r4i = (float)sin(4 * wst);
    float l1r[4], l1i[4]; for (int l = 0; l < 4; l++) { l1r[l] = (float)cos(l * wst); l1i[l] = (float)sin(l * wst); }
    const float *restrict fir = pl->fir; const int chroma = pl->chroma, vs = pl->vsmooth;
    unsigned pc = 0;
    for (int m0 = 0; m0 < Mo; m0 += DMA_CM) {
        const int m1 = m0 + DMA_CM < Mo ? m0 + DMA_CM : Mo, L0 = J0 + 2 * m0 - DMA_CR, LN = 2 * (m1 - m0 - 1) + 2 * DMA_CR + 1, MC = m1 - m0;
        const float *restrict g; const uint8_t *restrict gv;
        if (!pl->wide) {
            const float *restrict f = sc->f; const uint8_t *restrict stv = sc->stv;
            for (int u = 0; u < LN; u++) {                                // (where: vectorized)
                const float x = xa + (float)(L0 + u) * r, fl = floorf(x), a = x - fl;
                float w = (a + r - 1.0f) * ir; w = w < 0 ? 0 : w > 1 ? 1 : w;
                int k = (int)fl + 1; k = k < 1 ? 0 : k + 1 >= n ? 0 : k;  // (0: outside the samples; stv[0] is 0)
                kl[u] = k; wl[u] = w;
            }
#pragma GCC unroll 4
            for (int u = 0; u < LN; u++) {                                // (the values: gathers)
                const int k = kl[u]; const float w = wl[u], f0 = f[k], f1 = f[k + 1];
                gl_[u] = f0 + w * (f1 - f0);
                gvl_[u] = (uint8_t)(stv[k] & ((w <= 0) | stv[k + 1]));
            }
            g = gl_; gv = gvl_;
        } else { g = sc->g + L0; gv = sc->gv + L0; }
        DPROF(6, "fine grid");
        // (all valid in u-1 .. u+1, u-3 .. u+3, u-8 .. u+8: the luma filter's reach)
#if DMA_FL != 8
#error "a17 below is the luma filter's reach"
#endif
        for (int u = 1; u + 1 < LN; u++) a3[u] = gv[u - 1] & gv[u] & gv[u + 1];
        for (int u = 3; u + 3 < LN; u++) a7[u] = a3[u - 2] & a3[u] & a3[u + 2];
        for (int u = 8; u + 8 < LN; u++) a17[u] = a7[u - 5] & a7[u] & a7[u + 5];
        for (int u = 3; u + 3 < LN; u++) {
            const float tv = (0.5f * (g[u - 3] + g[u + 3]) + g[u - 2] + g[u - 1] + g[u] + g[u + 1] + g[u + 2]) * (1.0f / 6.0f);
            const int ok7 = a7[u];
            pt[u] = ok7 ? tv : g[u]; o7[u] = (float)ok7;
        }
        for (int u = LN - 3; u < LN + 5; u++) pt[u] = o7[u] = 0;        // (the chroma's last four read past the end)
        DPROF(7, "track");
        if (chroma) {
            const int U = LN - 6;                                         // (fine samples 3 .. LN - 4)
            // (four fine samples at a time: the high pass times the subcarrier (rotated four steps at a time), its power and
            // the count of valid ones, and their running sums)
            dma_v4 zr, zi;
            for (int l = 0; l < 4; l++) { zr[l] = (float)czr * l1r[l] - (float)czi * l1i[l]; zi[l] = (float)czr * l1i[l] + (float)czi * l1r[l]; }
            const dma_v4 rr = dma_bc4(r4r), rI = dma_bc4(r4i), gc = dma_bc4(gcomp);
            dma_v4 cr = dma_bc4(0), ci = cr, cw = cr, ce = cr;
            sr[3] = si[3] = sw[3] = se[3] = 0;
            for (int b = 0; b < U; b += 4) {
                const int u = 3 + b;
                const dma_v4 ok = dma_ld4(o7 + u), hp = ok * (dma_ld4(g + u) - dma_ld4(pt + u)) * gc;
                dma_v4 xr = hp * zr, xi = -hp * zi, xe = hp * hp, xw = ok;
                xr = dma_scan4(xr) + cr; xi = dma_scan4(xi) + ci; xw = dma_scan4(xw) + cw; xe = dma_scan4(xe) + ce;
                dma_st4(sr + u + 1, xr); dma_st4(si + u + 1, xi); dma_st4(sw + u + 1, xw); dma_st4(se + u + 1, xe);
                cr = dma_bc4(xr[3]); ci = dma_bc4(xi[3]); cw = dma_bc4(xw[3]); ce = dma_bc4(xe[3]);
                const dma_v4 t_ = zr * rr - zi * rI; zi = zr * rI + zi * rr; zr = t_;
            }
            { const double t_ = czr * cchr - czi * cchi; czi = czr * cchi + czi * cchr; czr = t_; }
            DPROF(18, "ch sums");
            for (int q = 0; q < MC; q++) {                                // (the box and its gate at each output sample)
                const int lo = 2 * q + DMA_CR - 8, hi = 2 * q + DMA_CR + 9;
                const float w = sw[hi] - sw[lo], sr_ = sr[hi] - sr[lo], si_ = si[hi] - si[lo], en = se[hi] - se[lo];
                const int enough = w >= 8; const float D = w * en + 1e-9f, r1 = 1.0f / (D * (enough ? w : 1.0f));   // (one division: 1 / D w)
                float gate = ((sr_ * sr_ + si_ * si_) * (w * r1) - 0.2f) * 6.67f;
                gate = gate < 0 ? 0 : gate > 1 ? 1 : gate;
                const float s_ = enough ? gate * (D * r1) : 0;
                cu[q] = sr_ * s_; cv[q] = si_ * s_;
            }
        }
        DPROF(8, "ch gate");
        if (vs == 2) {
            // (the outputs are every second fine sample: the even and the odd fine samples apart, each tap is then a
            // plain run of either; the same sums in the same order)
            const int NH = LN / 2;
            for (int v = 0; v < NH; v++) { ge[v] = g[2 * v]; go[v] = g[2 * v + 1]; }
            const int c0 = DMA_CR / 2;                                    // (output q: fine sample 2 (q + c0), even)
            for (int q = 0; q < MC; q++) {
                const int e = q + c0;
                float y = fir[0] * ge[e];
                y += fir[1] * (go[e - 1] + go[e]);
                y += fir[2] * (ge[e - 1] + ge[e + 1]);
                y += fir[3] * (go[e - 2] + go[e + 1]);
                y += fir[4] * (ge[e - 2] + ge[e + 2]);
                y += fir[5] * (go[e - 3] + go[e + 2]);
                y += fir[6] * (ge[e - 3] + ge[e + 3]);
                y += fir[7] * (go[e - 4] + go[e + 3]);
                y += fir[8] * (ge[e - 4] + ge[e + 4]);
                yv[q] = y;
            }
        }
        for (int m = m0; m < m1; m++) {
            const int q = m - m0, u = 2 * q + DMA_CR;                     // (fine sample J0 + 2 m)
            ardsp_smp_t *o = &out[pl->m_pre + m];
            if (!a3[u]) { *o = none; o->pc = (uint16_t)pc; continue; }
            smp_put4(o, pt[u], vs == 2 && a17[u] ? yv[q] : vs ? 0.25f * (g[u - 1] + g[u + 1]) + 0.5f * g[u] : g[u], chroma ? cu[q] : 0, chroma ? cv[q] : 0);
            pc++;
            o->pc = (uint16_t)pc; o->ok = 1;
        }
        DPROF(9, "output");
    }
    return M;
}

// single-threaded convenience wrapper (file replay)
int ardsp_frame_dma(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_smp_t *out, int cap) {
    static ardsp_dscratch_t *sc; static ardsp_dplan_t pl; static uint16_t buf[DMA_MAXS]; static float tt[DMA_MAXS];
    if (!sc) sc = ardsp_dma_scratch_new();
    if (!sc || !ardsp_dma_plan(d, tb, h, s, &pl, buf, tt, DMA_MAXS)) return 0;
    (void)cap;
    for (int left = pl.fill; left > 0; ) {
        static ardsp_smp_t empty[4096];
        const int k = left > 4096 ? 4096 : left;
        ardsp_push_block(d, empty, k); left -= k;
    }
    // (detail mode 5: the comb's envelope beside out, into the ring by the caller's ardsp_push_block, which puts out at d->n)
    static int16_t cside[2 * 16384 + 64];
    d->cmb_side = NULL;
    if (pl.cx && cap <= 16384) { pl.cxd = cside; pl.cxr = R(d->n); d->cmb_side = cside; }
    return ardsp_dma_work(sc, &pl, buf, tt, out);
}

// Before the stream starts (aa_start, sample path DMA): the wide stage's luma filters for the sharpness now in force,
// the usual and the low-C/N taps, each in both bands (dmaw_fir designs the pair), so that no frame waits for a design.
// Without it the first frame designed them on the plan thread (0.25 s on the A55 before the trig-free design, ~1000
// frames dropped at the plan queue). The same filters as before: the output does not change.
void ardsp_dma_prewarm(ardsp_t *d) {
    (void)d;
    v3_rx_init();
    if (v3_l5c == 0) { const char *e = getenv("ARDSP_L5"); v3_set_l5(e ? atof(e) : 0.85); v3_l5g = (float)(e ? atof(e) : 0.85); }
    if (!dmaw_on()) return;
    dmaw_fir_warm(v3_l5a, v3_l5b, v3_l5c, dmaw_lmode());   // (modes 2, 5 take mode 1's taps on a weak signal; the tracking filter's lift)
    dmaw_fir_get(v3_l5low[0], v3_l5low[1], v3_l5low[2], 0, 0, 0);
}
