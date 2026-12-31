// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// DMA sample timeline, wide (filter code 4): the native index (22.4 MS/s grid) of every read of the zero-copy
// stream (radio image "zn", STREAM mode 37, AAD1 format level 3: one frame = one DMA block of 4032 16-bit reads).
// Measurements and method: sessions/2026-12-04/dma16/NOTES.md. Contract: docs/DECODER_INTERFACE.md.
//
// The tap holds each native sample 125/7 radio cycles (22.4 MS/s). The DMA reads it every 24 cycles, 34 cycles
// after every 30 reads (first after read 31 of a block; rarely 38 / 42 / 50, rarely after 28), and a block change
// takes 96 cycles or 104 .. 114 (rarely more): all on a 2-cycle lattice. So each read is 1 or 2 native samples after
// the one before (5 - 6 at a block change), and which it is follows from the read's phase in the native period. The
// layer tracks that phase with a beam search: the data's evidence is the rotation from read to read, which is k
// times the local rotation per native sample.
//
// Out (dtl4_out_t): one record per read (every read is a new native sample), in stream order, 64 reads behind the
// stream. The records of one call are consecutive reads: read (absolute item index) of record i = src0 + i. Native
// index of record 0 = nat0, of record i = that of record i-1 + 1 + gap[i]; gap[0]: native samples missing before
// record 0 (from the call before; over 255 only with conf 0). ang: the rotation of the read against the one before,
// angle(x_j conj x_j-1) less the DC, 1/65536 turn. conf: 0 only at a cold start (first frame, lost frames, a
// restart), 200 on the first read after a block change, 64 where an index had to be forced forward, else 255.
#ifndef DMA_TL4_H
#define DMA_TL4_H
#include <stdint.h>
#include "dma_tl.h"

#define DTL4_T 125                     // native period in 1/7 radio cycle
#define DTL4_RATE 22.4e6               // native samples a second
#define DTL4_HB 256                    // reads of the frames before kept in front of the frame's own (search, output)
#define DTL4_PAD 64

typedef struct {
    uint64_t frames, reads, resets;    // resets: cold starts (first frame, lost frames, restarts)
    uint64_t groups, g28;              // long spacings seen; those after a group of 28
    uint64_t size[6];                  // long spacing 34, 38, 42, 50, 48 cycles (and one spare)
    uint64_t gap96, gap104, gap_other; // block changes of 96, 104 .. 114, other
    uint64_t gaph[40];                 // block changes by size: 92 + 2 i cycles
    uint64_t shifts;                   // block changes where the path left its 2-cycle lattice
    uint64_t back;                     // reads whose index had to be forced (the best path changed its past)
    double ns_ev, ns_beam, ns_out;     // CPU time spent: evidence, search, output (ns, total; only with dtl4_timing on)
    uint64_t coast;                    // long spacings passed without a search (one hypothesis, the usual spacing fits)
    uint64_t hyps;                     // hypotheses alive at the frames' ends (total)
    double sigma;                      // the rotation noise now (turns)
    double cost;                       // mean cost of the path per read, last frame (1 = as the noise predicts)
    double margin;                     // cost of the best other phase at the last block change over the best (log units)
    uint64_t search[4];                // long spacings searched: more than one hypothesis, noise or a start, the usual spacing
                                       // did not fit, a group of 28 was possible (coast + these = groups seen by the search)
    uint64_t bwins, bwin;              // windows the frame stamps opened for the radio CPU's bursts; long spacings searched in them
    uint64_t qsp;                      // long spacings in quiet stamp spacings (the usual spacing only there)
    uint64_t bcoast;                   // (B units) collapses to the leading path (TL4_BCOAST)
    uint64_t l5_retro;                 // (level 5) units without a stamp whose count the next unit's stamp put right
    uint64_t l5_st, l5_fix, l5_odd, l5_anc, l5_lost, l5_bc;   // (format level 5) unit stamps used; of them with the count put right;
                                       // with a CPU slot not 48 / 50; line anchored; dropped (a run of odd slots, a time jump); units started from a stamp
    double l5_res;                     // (level 5) the chosen path against the line at the last stamp (cycles)
    uint64_t c7_bc, c7_fix, c7_fb, c7_anc, c7_lost;   // (format level 7) segment starts placed from their counter; of them with
                                       // the count before put right; with no candidate there (the gap search instead); line anchored; dropped
    double c7_res;                     // (level 7) the chosen first read after the last counter (cycles)
    uint64_t dpb, dpb_st, dpb_re, dpb_tr, dpba;      // (level 5) B units placed by the Viterbi after their stamp (DTL4_DPB); its states relaxed; units run again with the phase put right; of them in AUTO, up to the probe window (DTL4_DPBA)
} dtl4_stats_t;

typedef struct {
    int n;                             // records
    int64_t nat0, src0;                // native index and read of record 0
    uint16_t x[DTL_MAXOUT];            // the reads (I low byte, Q high byte)
    int16_t ang[DTL_MAXOUT];           // rotation against the read before (1/65536 turn)
    uint8_t gap[DTL_MAXOUT];           // native samples missing before the record
    uint8_t conf[DTL_MAXOUT];          // 255 sure .. 0 guessed
    const uint16_t *xp;                // where the reads went: x, or the caller's buffer (dtl4_out_to)
} dtl4_out_t;

typedef struct dtl4 dtl4_t;
dtl4_t *dtl4_new(void);
void dtl4_free(dtl4_t *t);
void dtl4_reset(dtl4_t *t);                                  // forget everything (a retune, a restart)
int dtl4_push(dtl4_t *t, const dtl_in_t *in, dtl4_out_t *o);  // one frame in; records out up to 64 reads before its end
// The same in two stages, for two threads: the evidence of a frame (its own state: frames in order), then the search.
typedef struct dtl4_ev dtl4_ev_t;
typedef struct {
    uint32_t first, k; int flags, level, chain, mode, guard; // as the frame's (k = 0: nothing to push)
    uint32_t mcycle, items;                                 // the frame's stamp (level 3: mcycle at read items - 1)
    int nu, u0n, probes; uint8_t ub[2];                     // (format level 4) units, unit 0's reads, chain B each; the radio probes (auto)
    int nst; int32_t st_j[DTL_NST]; uint32_t st_mc[DTL_NST]; // (format level 5) the exact unit stamps: read st_j of the frame at mcycle st_mc
    uint8_t nx_ok, nx_b; int32_t nx_j; uint32_t nx_mc;      // (level 5, image dd8) the next frame's unit-0 stamp (read k + r, chain B), for quiet_in5 only
    dtl_seg_t sg;                                           // (format level 7) the counter segments (sg.n 0: none)
    double sig;                                             // the rotation noise after this frame (1/65536 turn)
    const uint16_t *x;                                      // the reads: the caller's (dtl_in_t.s), kept until dtl4_push_ev has returned
    int has_ang; int16_t ang[4096];                         // rotation against the read before (as dtl4_out_t); not made after dtl4_ev_angles(e, 0)
    // cost of 2 and of 3 native samples less that of 1: read i at dc[DTL4_HB + i], dc3[DTL4_HB + i]; the DTL4_HB bytes
    // in front are the search's (dtl4_push_ev puts the frames before's last costs there: no copy of the frame's), and
    // DTL4_PAD after (read, never counted)
    int8_t dc[DTL4_HB + 4096 + DTL4_PAD] __attribute__((aligned(16))), dc3[DTL4_HB + 4096 + DTL4_PAD] __attribute__((aligned(16)));
} dtl4_evf_t;
int dtl4_reserve(int threads);                              // scratch put by for that many threads about to be started; -1: no memory
dtl4_ev_t *dtl4_ev_new(void);
void dtl4_ev_free(dtl4_ev_t *e);
void dtl4_ev_reset(dtl4_ev_t *e);
void dtl4_evidence(dtl4_ev_t *e, const dtl_in_t *in, dtl4_evf_t *f);
void dtl4_ev_angles(dtl4_ev_t *e, int on);                  // the rotations made (1, the default) or not (0: for a dtl4_angles(t, 0) search)
int dtl4_push_ev(dtl4_t *t, dtl4_evf_t *f, dtl4_out_t *o);   // (writes f's history room; f only read after it returns)
void dtl4_out_to(dtl4_t *t, uint16_t *x, int cap);          // the next push's reads into x (room for cap) instead of o->x (if they fit)
int dtl4_flush(dtl4_t *t, dtl4_out_t *o);                    // the reads held back, out
void dtl4_get_stats(const dtl4_t *t, dtl4_stats_t *s);
void dtl4_angles(dtl4_t *t, int on);                         // the records' ang: written (the default) or not (1 / 0; the engine's wide stage does not use them)
void dtl4_timing(dtl4_t *t, int on);                         // measure the stages' CPU time into the stats (4 clock reads a frame)
#endif
