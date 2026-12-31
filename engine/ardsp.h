// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// ardsp: streaming analog-video receiver DSP for AnalogAscention (AR8030 I/Q tap -> luma fields). v3.
//
// The tap is read at ~8 MS/s while the FM video swings ~8 MHz (sync tip .. white), so the discriminator
// output is only known modulo the sample rate. v3 handles that explicitly:
//   * phasor-domain averaging (sum of z[n]*conj(z[n-1]), then one atan2): no garbage from averaging
//     across the wrap point, and weak (noisy) samples weigh less;
//   * two wrap windows from the same angle: a "tracking" window that keeps the sync tip intact, and a
//     "video" window whose cut sits in the empty sync-to-blank gap, so active video can never wrap;
//   * window centres and the 40-IRE sync height are measured wrap-invariantly (circular means) at the
//     tracked sync position, and luma is scaled from that sync height like a TV does;
//   * frozen tap samples (receiver re-arms) are treated as gaps.
#ifndef ARDSP_H
#define ARDSP_H
#include <stdint.h>
#include "dma_tl.h"                    // (dtl_seg_t: format level 7's counter segments)

// what the engine tells the demodulator for one run (set before ardsp_new, 0 again after it): the debug
// messages, the measurement-step receive path, the DMA stream's wide stage. They were the environment variables
// ARDSP_DEBUG, ARDSP_SWEEP and ARDSP_DMAW, set and unset by the engine: setenv in a process whose other threads call
// getenv is undefined. The variables still work for tests, given from outside.
extern int ardsp_run_debug, ardsp_run_sweep, ardsp_run_dmaw;

#define ARDSP_COLS 720
#define ARDSP_MAX_FIELD_LINES 320

typedef struct ardsp ardsp_t;

// Called once per finished field: luma[lines][ARDSP_COLS] (rows not received this field keep the last one).
typedef void (*ardsp_field_cb)(void *user, const uint8_t *luma, int lines, int pal, double line_us,
                               int field_parity, uint64_t field_no);
// Called once per finished line (lowest-latency path).
typedef void (*ardsp_line_cb)(void *user, int field_line, const uint8_t *px, int pal);

ardsp_t *ardsp_new(double grid_rate, ardsp_field_cb fcb, ardsp_line_cb lcb, void *user);
void ardsp_free(ardsp_t *d);

// Stage 1 (reader thread): one stream frame of n raw tap samples (low byte I, high byte Q) with radio
// timer knots (40 MHz ticks at sample indices kidx[0..nk-1], last = n) -> demodulated values resampled
// onto the fixed grid. vt = tracking window, vv = video window (MHz, sync = highest), ok = valid.
typedef struct {
    int have, have_prev; uint64_t last_t1, hi; uint32_t raw_last; double t_next;
    int pi, pq; uint16_t last_s;
    int32_t re[4], im[4]; int ri, rn; int32_t sre, sim;     // last LPV phasor products
    int32_t avr[8]; int ai, an; int32_t at_prev;            // last video angles (tracking = their mean)
} ardsp_tb_t;
int ardsp_frame_knots(ardsp_t *d, ardsp_tb_t *tb, const uint16_t *s, int n, const uint32_t *knots,
                      const int *kidx, int nk, float *vt, float *vv, uint8_t *ok, int cap);

// Stage 1 for stream v3 ('AAS3', mcycle stamps): nl lines of 16 u16 (stamp + 15 samples), 32-bit end stamp.
typedef struct { int have; uint64_t hi; uint32_t raw_last; double t_next; int mode, ant, perline, plmask; } ardsp_tb3_t;   // mode: the frame's stream mode (header byte 24), set by the caller; ant: its receive chain (header byte 26 bit 0); perline: header byte 26 bit 1, the radio switches the chain in the line pauses; plmask: then 0x100 | header byte 40
// (bit k: the chain after the frame's line pause k + 1; the pauses are where the stamps jump); without 0x100 (recordings
// of the first per-line image, cbc47579) each stream line's chain is bit 0 of its stamp
// One demodulated grid sample (12 bytes: the ring between the workers and the tracker is the receiver's biggest memory
// stream, so the values are kept in int16 fixed point): tracking and video value in 1/1024 MHz (+-32 MHz; sync tip
// highest), complex chroma in 1/2048 MHz (+-16 MHz), validity, and the valid samples of its block so far (pc: the
// writer's running count, the block's last sample holds the block's total). Writers quantise with ardsp_qv / ardsp_qc
// (round to nearest, held at the int16 ends), readers take MHz with ardsp_vt() .. ardsp_cv() (exact).
typedef struct { int16_t vt, vv, cu, cv; uint16_t ok, pc; } ardsp_smp_t;   // ok: bit 0 data, bit 1 next to a step filled in across a pause, bit 2 from a stream line of uncertain timing (ARDSP_POSTPAUSE: line timing only, not the picture)
// (ok 0 with vt ARDSP_VT_PIC: no data for the timing, but vv, cu and cv hold the picture bridged across a short stretch
// not read - DMA wide on the timeline, the radio's block change once a frame -; only the picture may take them, as filled
// in (the tracker's hole_motion). Every other reader sees ok 0, no data, as before.)
#define ARDSP_VT_PIC INT16_MIN
#define ARDSP_KV 1024.0f                                   // vt, vv: units a MHz
#define ARDSP_KC 2048.0f                                   // cu, cv: units a MHz
static inline int16_t ardsp_q16(float x) {                 // round to nearest (even), held at the int16 ends (NEON: vcvtnq + vqmovn)
    const float r = __builtin_rintf(x);
    return (int16_t)(r <= -32768.0f ? -32768 : r >= 32767.0f ? 32767 : (int32_t)r);
}
static inline int16_t ardsp_qv(float mhz) { return ardsp_q16(mhz * ARDSP_KV); }
static inline int16_t ardsp_qc(float mhz) { return ardsp_q16(mhz * ARDSP_KC); }
static inline float ardsp_vt(const ardsp_smp_t *p) { return (float)p->vt * (1.0f / ARDSP_KV); }
static inline float ardsp_vv(const ardsp_smp_t *p) { return (float)p->vv * (1.0f / ARDSP_KV); }
static inline float ardsp_cu(const ardsp_smp_t *p) { return (float)p->cu * (1.0f / ARDSP_KC); }
static inline float ardsp_cv(const ardsp_smp_t *p) { return (float)p->cv * (1.0f / ARDSP_KC); }
int ardsp_frame_v3(ardsp_t *d, ardsp_tb3_t *tb, const uint16_t *lines, int nl, uint32_t endstamp, ardsp_smp_t *out, int cap);
// The same in two parts, for several demod threads: plan() in frame order (cheap), work() anywhere.
typedef struct { int nl, m_pre, m_main, dI, dQ, vsmooth, chroma, lev_ok; uint32_t kn; float gk[8], f_lo, f_hi; int32_t a2thr, a2rec; int dbg_m, fill, qa, qb, edgedir; float g; int nsz; float zlo[2], zhi[2], ylo[3], yhi[3], zt0[16], zt1[16]; int32_t Ct, over, bright; float tr0, fstep; int64_t t0; int64_t nxt[256]; int osdfix; float osd_b20, osd_w30; uint32_t *wl; float wt[4]; int lowcn; float amp2; int perline, dIc[2], dQc[2], hold, cr, l5x; uint8_t chl[256]; int rc; uint8_t lbad[256]; int nbad; int palimg; uint8_t ppb[256]; int npb; int narrow; } ardsp_v3plan_t;   // (lowcn .. l5x: reception options, frame_v3.inc; rc: the frame's read period in cycles, 46 or chain B's; lbad, nbad: ARDSP_LHOLD's stream lines left out; palimg: PAL, the chroma's image taken out; ppb, npb: ARDSP_POSTPAUSE's stream lines kept out of the picture)   // wl, wt: the white-extent statistic (frame_v3.inc)
typedef struct ardsp_v3scratch ardsp_v3scratch_t;
ardsp_v3scratch_t *ardsp_v3_scratch_new(void);
int ardsp_v3_plan(ardsp_t *d, ardsp_tb3_t *tb, const uint16_t *lines, int nl, uint32_t endstamp, ardsp_v3plan_t *pl, int cap);
int ardsp_v3_work(ardsp_v3scratch_t *sc, const ardsp_v3plan_t *pl, const uint16_t *lines, ardsp_smp_t *out);

// Stage 1 for the DMA stream ('AAD1', radio image variant 121c035b; engine/frame_dma.inc): one frame of k tap samples read
// by the radio's DMA (16.15 MS/s, no pauses; filter codes 0-3 repeat 31 % of the values, which are dropped on a tracked
// hold grid). Same output as v3: grid samples for ardsp_consume / ardsp_push_block. plan() in frame order (time base,
// de-duplication, levels), work() in any worker.
typedef struct { uint32_t seq, k, first, mcycle, items, lost, busy, r9f8; int mode, chain, flags, level, maxgap, maxfill, bad; uint32_t st_idx, st_e90;
                 int guard, a_level, b_level;
                 int nu, u0n; uint8_t ub[2]; uint32_t raw_first, raw_items, raw_mcycle, tw_mc; int stamp;
                 int nst; int32_t st_j[DTL_NST]; uint32_t st_mc[DTL_NST];
                 uint8_t nx_ok, nx_b; int32_t nx_j; uint32_t nx_mc;   // (level 5, byte 25 bit 7) the next frame's unit-0 stamp: read nx_j (k + r) at nx_mc, its unit chain B
                 dtl_seg_t sg; } ardsp_dmahdr_t;   // the AAD1 header's fields (st_: format level 2's block stamp, 0 without; level 3: the u16s at 66 (guarded block change, 0xffff none), 74 / 72 (chain A / B level, mean I^2 + Q^2 of the radio's probes), else 0xffff / 0 / 0)
// parse one AAD1 frame (len bytes at p): 1 and the header, *smp = its k samples (I low byte, Q high); 0 if it is not one
int ardsp_dma_parse(const uint8_t *p, int len, ardsp_dmahdr_t *h, const uint16_t **smp);
// Format level 4 (STREAM mode 53, radio image dd2: the radio picks the chain per unit, two units a frame): ardsp_dma_parse
// gives the units (nu 2, unit 0's samples u0n, chain B each ub[]) and the raw counts; ardsp_dma_l4 then makes the frame
// look like a level-3 one to the rest: first = the stream's read count (the radio's first is the slot number x 4032),
// items / mcycle = the stamp in reads (the radio's is in slot bytes / 2; it lies in the next slot, so it is converted
// one frame late, when that slot's units are known; stamp = 1 then, else an estimate). One state per stream, called
// on every frame in order (also on frames the caller drops).
// Level 5 (image dd3): first is the radio's read count R already; the unit stamps (exact, up to two a frame) are nst /
// st_j (read index in the frame) / st_mc (mcycle), and ardsp_dma_l4 makes items / mcycle the frame's last stamp (an
// estimate from the one before where it has none: stamp 0).
typedef struct { int have, pend; uint32_t last_raw, R_next, p_off, p_mc; int l5_have; uint32_t l5_it, l5_mc; } ardsp_dmal4_t;
int ardsp_dma_l4(ardsp_dmal4_t *st, ardsp_dmahdr_t *h);
typedef struct {                                           // narrow codes' block-aware count (frame_dma.inc, dma_narrow_blk)
    int B, bc_n[4], bc_e[4];                               // the DMA's block (0: not known yet); per candidate, boundary reads and equal ones
    float lr, li, lf;                                      // the last sample out (I, Q) and its frequency (turns a hold)
    float fh[4], tip, bl; int lev_n;                       // FM history (box filter); sync tip and a lower level (turns a hold)
    int run, bu_bad; unsigned shr; double runs_t;                                // holds above the sync threshold so far, the first one's time
    int bu_on, bu_cnt; double bu_x, bu_re, bu_im;          // a burst window open: after the sync's end bu_x (cycles)
    int lb_have, par, pend, pend_m, late; double lb_t, lb_ph;   // the last burst; boundaries since; the one in this frame (kept index); a late decision
    double ex[2], eo, thc, gm, gacc; float sc_a, sc_b, bamp; int ex_ok, ph_flip;                      // the burst's step line to line (radians, per line parity); PAL: which parity is which
    uint64_t nb, ndec, nlate, nhist[5];                    // statistics: boundaries, decided, decided a frame late, decisions -2..2
} ardsp_dblk_t;
typedef struct {
    int have, s_have, mc_have, chain, narrow, npre, nt_have, gh; uint64_t s_hi, mc_hi; uint32_t s_last, mc_last;
    double T, T0, A; int64_t S, s_next, it_p, mc_p; int nst;   // read period (cycles; T0: a start value), anchor: sample S was read at A; last stamp
    uint16_t pre_s[64]; double pre_t[64];                  // the frame before's last samples, their times (for filters and vote)
    double Tn, pr; float zr, zi, psi; uint16_t xp;        // narrow codes: hold (cycles, reads), the repeats' phase (see the plan), last read
    double t_next;                                         // output grid: the next sample's time (cycles)
    volatile float c_abs;                                  // wide: native sample of a read at t = floor(7 t / 125 + c_abs); -1 unknown
    double tcn, Th; int hc_have, hc_age, zrun, cn_skip; int64_t pre_i[64];        // narrow: the hold count's time of the next kept sample (cycles), hold period; the pre tail's reads
    ardsp_dblk_t bk; int narrow_blk, blk_sel;                       // narrow: the block-aware count's state (narrow_blk: its count last frame)
    int64_t ub_r[8]; uint8_t ub_c[8]; int ub_n;                   // (level 4) the last units' first reads and chains (a ring)
    struct dtl *tl; int tl_have; int64_t tl_nat0; double tl_t0;      // narrow: the sample timeline (engine/dma_tl.h): native index nat at tl_t0 + (nat - tl_nat0) 250/7 cycles
    // narrow <-> wide on the wide timeline (frame_dma.inc, "one time axis"): n_off, the narrow axis's offset from the
    // read-time model (cycles); tl_e, the narrow layer's last mean offset; w4_have / w4e_last, the frame before was on
    // the wide timeline and its offset (pl->w4e); w4_seed / w4_seed_off, the wide timeline's next start on the narrow axis
    double n_off, tl_e, w4e_last, w4_seed_off; int w4_have, w4_seed, nsw_n, rf_gen_seen, scan_left;
    int w4_lost;    // (frames were lost before this one: the wide timeline's restart keeps its offset, dma_wide.inc)
    double tl_r; int tl_fr; int64_t tl_src_p, tl_nat_p;    // narrow: native samples not counted a frame (cycles, smoothed), the frame before's first output
    int tl_nfr, cls_against;                               // narrow: frames out since the stint's start; frames whose class is against the filter asked
    int sw_rf;                                             // a switch toward the filter asked in this frame: its place goes to the tracker (frame_dma.inc)
    int64_t ns_R[4]; double ns_mc[4]; int8_t ns_ga[4], ns_gb[4]; int ns_n, ns_have, ns_pend, ns_fix; double ns_ref, ns_d1;   // narrow: the exact frame stamps' check (dma_narrow_tl)
    int64_t wd_reads; int wd_pend;                         // the watchdog (ardsp_dma_plan_ev): reads since a frame kept a sample; a restart due
} ardsp_tbd_t;
// The plan's time base and timelines (the wide one, its mapping, the narrow layer) start afresh at the next frame, as at
// a stream's start: what the plan's watchdog does (reads and no sample kept for ~0.5 s); the engine's too.
void ardsp_dma_restart(ardsp_tbd_t *tb);
typedef struct {
    int n, npre, wide, chain, m_pre, m_main, fill, hold, narrow, lev_ok, vsmooth, cr, lowcn, chroma, palimg, cweak;   // (cweak: v3_cg_weak, the colour gate's choice)
    int64_t t0; float T, Tn, tr0, fstep, g, qa, qb, dI, dQ, wtop, a2rec, c_prev; double sc0, fsc; float fir[9];
    int c_ok; volatile float *c_out;                       // (wide: the native clock's phase, from and for the frames around)
    int unif; float tu0;                                   // narrow: the samples are uniform, tt[i] = tu0 + i Tn (the hold count)
    int ngap; int16_t gap_i[48]; uint8_t gap_n[48];        // narrow, timeline: native samples put in (not read) at buf[gap_i] .. + gap_n (ARDSP_DMAGAPMASK)
    int w4; const void *w4fir, *w4fir_eq;                             // wide on the timeline (dma_wide.inc); its luma filter
    int nseg; int16_t seg_i[6]; uint8_t seg_c[6]; float seg_dI[6], seg_dQ[6];   // (wide, level 4: buf[seg_i[s] ..] read chain with DC seg_dI / dQ (s < nseg; 0: pl->dI / dQ throughout)
    int w4c; float w4tb, w4tf;                             // (wide, timeline: tt compact, the run's first time and native period: dmaw_plan_samples)
    double w4e;                                            // (wide on the timeline: the frame stamps' read time minus the native count's, cycles)
    float w4top1, w4z2;                                    // (wide on the timeline: the one-native steps' window top; two-native steps under w4z2 have two candidates, MHz)
    // (wide, detail mode 5, the line comb: the ring's start rb0 and the comb's ring cx (two int16 a grid sample: the
    // subcarrier band's envelope, or -32768 without), NULL when off; cmb: this frame's taps are mode 5's (else cx gets
    // -32768); kap: the subcarrier's turns a grid sample)
    const void *rb0; int16_t *cx; int cmb; double kap;
    int16_t *cxd; int64_t cxr;                             // (or: the envelope into cxd, out[0]'s ring index cxr: a frame decoded off the ring, ardsp_frame_dma)
    const int16_t *au_lo; int64_t au_a, au_b, au_n0;       // (wide, sound on: the subcarrier table; this frame's stretch [au_a, au_b) of the absolute native count; buf[npre]'s native index. dma_audio.inc)
} ardsp_dplan_t;
// DMA wide's weak-signal stage, the tracking filter (dma_wide.inc dmaw_track): 0 off, 1 at low C/N (with the weak-signal
// decoder), 2 always. Any thread, takes effect at the next frame. ARDSP_DMAW_TRK set wins.
void ardsp_set_dma_track(int mode); int ardsp_dma_track(void); int ardsp_dma_track_runs(int lowcn); unsigned long ardsp_dma_track_frames(void);
// The FM sound subcarrier on DMA wide (engine/dma_audio.inc; off by default, and then nothing of it runs).
// ardsp_audio_set: the subcarrier in kHz (6500, 6000; steps of 100), 0 = off. ardsp_audio_done: in frame order, after a
// frame's work is in the ring (its part of the sound is summed). ardsp_audio_read: 48 kHz mono 16-bit samples of what
// has come, up to max (one thread; zeros while the squelch is closed). ardsp_audio_trim: the output rate's trim in ppm
// (+ = fewer samples: the player's clock is slower than the radio's), +-2000.
typedef struct { int khz, open; float cv, dev_khz, off_khz; uint64_t blocks, resyncs, samples, clipped; } ardsp_audio_stat_t;   // (off_khz: the subcarrier found this far from khz)
void ardsp_audio_set(int khz);
int ardsp_audio_khz(void);
void ardsp_audio_done(const ardsp_dplan_t *pl);
int ardsp_audio_read(int16_t *pcm, int max);
void ardsp_audio_trim(double ppm);
void ardsp_audio_stat(ardsp_audio_stat_t *s);
void ardsp_audio_ext_rate(double hz, double k);     // (another decoder's blocks: dma_audio.inc)
void ardsp_audio_ext(int64_t blk, int32_t re, int32_t im);
typedef struct ardsp_dscratch ardsp_dscratch_t;
ardsp_dscratch_t *ardsp_dma_scratch_new(void);
// buf, tt: room for k + 64 samples and their times (filled by the plan, read by the work: the same buffers, unchanged in
// between; the wide timeline stage keeps the gaps in tt's memory instead of most times); returns the grid samples
int ardsp_dma_plan(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dplan_t *pl,
                   uint16_t *buf, float *tt, int cap);
int ardsp_dma_work(ardsp_dscratch_t *sc, const ardsp_dplan_t *pl, const uint16_t *buf, const float *tt, ardsp_smp_t *out);
// The plan in two calls, for two threads (DMA wide on the timeline, ARDSP_DMAW=1; else evidence() does nothing and
// plan_ev() is plan()): evidence() the timeline's evidence of each frame, in frame order (the reader thread: about 14 ns a
// read on the A55), then plan_ev() with it, in the same order (the plan thread: the timeline's search, records, plan).
// plan() alone does both. Use one form or the other for a stream, not both. plan_ev() writes into e (the timeline's
// history in front of the frame's evidence).
typedef struct ardsp_dmaev ardsp_dmaev_t;                    // one frame's evidence (about 20 KB)
ardsp_dmaev_t *ardsp_dmaev_new(void);
void ardsp_dma_prewarm(ardsp_t *d);              // (sample path DMA: the wide stage's filters designed before the stream: aa_start)
void ardsp_dmaev_free(ardsp_dmaev_t *e);
int ardsp_dma_evidence(const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *e);   // 1: evidence made, 0: none needed
int ardsp_dma_plan_ev(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *e,
                      ardsp_dplan_t *pl, uint16_t *buf, float *tt, int cap);
int ardsp_frame_dma(ardsp_t *d, ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_smp_t *out, int cap);

// Stage 2 (DSP thread): grid samples -> sync, levels, fields, callbacks.
void ardsp_push_block(ardsp_t *d, const ardsp_smp_t *s, int n);
// Direct path (several threads): the frame-order thread reserves room for a block in the sample ring, a worker
// writes the block there (ardsp_v3_work fills ps/pc, the block's own running sum and count of valid vt) and
// commits it, and the tracking thread consumes the blocks in order. Up to ARDSP_RING_AHEAD samples may be
// reserved beyond what the tracker has consumed.
#define ARDSP_RING_BLOCK 8192
#define ARDSP_RING_AHEAD 147456
int64_t ardsp_ring_reserve(ardsp_t *d, int n);
ardsp_smp_t *ardsp_ring_ptr(ardsp_t *d, int64_t start);
void ardsp_ring_commit(ardsp_t *d, int64_t start, int n);
void ardsp_consume(ardsp_t *d, int64_t start, int n);
// n empty samples at `start` (reserved before): for holes in the stream (ardsp_v3plan_t.fill)
void ardsp_ring_fill_empty(ardsp_t *d, int64_t start, int n);
// Chroma of the field just delivered: same rows as the luma, ARDSP_COLS bytes per row = 360 (Cb, Cr) pairs.
const uint8_t *ardsp_field_chroma(const ardsp_t *d);

typedef struct {
    uint64_t samples, lines, hsyncs, coasted, broad, fields, hlost, vresync, vshift;
    int locked, pal, last_field_lines, lev_ok;   // pal: standard of the fields being handed out (the snow: 0, NTSC)
    int solid;                                // locked AND the sync edges are being measured (not so on noise or a ghost)
    double line_us, sync_mhz, gap_mhz, wrap_mhz, ct_mhz, cv_mhz;
    double burst_mhz;                         // colour burst amplitude seen (0 = none)
    double cn_db;                             // carrier-to-noise estimate from the envelope ripple (dB)
    double amp, clip_pct;                     // mean I/Q amplitude (0..180) and % of clipped samples
    int weak_active;                          // the low-C/N processing is acting now (video SNR below its threshold: click repair, and the weak-signal assist when it is on)
    uint64_t held_frames;                     // stream frames held by the fade hold so far
    uint64_t held_rows;                       // the fast decoder: picture rows the fade hold kept from the field before, so far (0 here)
    int miss_run, miss_run_line;              // the fast decoder, the field handed out last: the most lines in a row without a sync pulse found, and the field line the run began on (-1 here: not counted)
    uint64_t fallbacks;                       // times the line loop fell back from the sync edge to the template
    const char *lost_why;                     // reason of the last lock loss (hlost), "" before the first
    double amp_ch[2];                         // mean I/Q amplitude per receive chain (A, B), each over its own stream lines
    int narrow, rf_pending;                   // the narrow-filter picture profile is in use; a filter / LO change is pending
    uint64_t rf_moves;                        // filter / LO changes taken over so far (ardsp_set_rxfilter)
    int stage, vlock;                         // acquisition stage (0 boot statistics, 1 settle, 2 acquisition, 3 tracking); vertical lock
    int fade; uint64_t fades;                 // coasting through a fade on the lock's timing (locked is 0 meanwhile); fades so far
    // Sync quality, per line (the fade flywheel's vote: tip and back porch at the lock's levels where the lock puts the
    // pulse): syncq = the share of the last ~64 voting lines that had it (0 when not tracking), sync32 = of the last 32,
    // syncq_n = votes so far
    // edgeq = the share of the last ~64 picture lines (outside the vertical interval, the loop on the edge) whose sync
    // edge was measured within 2.5 samples of the loop (0 when not tracking): what the loop lives on
    float syncq, edgeq; int sync32; uint64_t syncq_n;
    uint64_t dma_restarts;                       // sample path DMA: the plan's watchdog restarts (reads and no sample kept for ~0.5 s)
    double tip_field_hi, tip_field_mean;         // the fast decoder: the last field's highest and mean tracked sync tip over its picture rows (MHz from the LO; 0 here)
    uint64_t tip_field_no, lo_told;                       // ... and a count of the fields with them (0 here: none)
} ardsp_stats_t;
void ardsp_stats(const ardsp_t *d, ardsp_stats_t *st);
// Sweep mode: number of receiver-off holes seen so far (one per restart of the radio's measurement step); for the
// last one, the field line it started on (valid only with vertical lock), the standard, and its place on the
// sample grid (samples at the output rate since the start).
int ardsp_hole(const ardsp_t *d, float *field_line, int *valid, int *pal, double *pos);
int64_t ardsp_ring_head(const ardsp_t *d);                    // (the stream's head: the ring position after the last block reserved; the unit of ardsp_hole's pos)
// Line timing in the radio's clock, for line-synchronous capture: start time of the tracker's last line (CPU cycles,
// 64-bit count as a double), cycles per line, that line's number in its field (-1: no vertical lock). Returns 0
// while the horizontal loop is not steady, otherwise a counter that goes up with every new value.
int ardsp_line_timing(const ardsp_t *d, double *t, double *per, int *field_line, int *pal);
// The radio was tuned to another channel: drop the lock and everything learned about the old signal (levels,
// line and field timing, colour reference) and acquire afresh. May be called from any thread.
void ardsp_retune(ardsp_t *d);
// The radio's receive filter or LO was changed without a retune (aa_engine.c: the narrow filter, the LO's AFC). The
// change reaches the samples at the radio's next measurement-step restart (the sweep hole, in the vertical blanking),
// which the caller cannot time to the sample: the tracker finds it in the signal itself. lo_shift_mhz: how far the LO
// moved (new - old, MHz; every level moves by as much: vt = LO - f). narrow: the narrow filter's picture profile from
// that moment (1) or the normal one (0). The lock, the line and field timing and the colour reference are kept; the
// levels, the window centres and the sync's references are moved by lo_shift_mhz in the vertical blanking. A shift of
// 0.6 MHz or more is found on the sync tips of the lines that follow (two lines in a row 0.7 x the shift away from the
// old level and near the new); a smaller one is taken at field line 19 of the field after the one the call came in
// (the caller writes the radio right after a sweep hole, see aa_engine.c); without a lock it is taken a field later
// and acquisition starts afresh. Until then the demodulator's ranges cover both. One change at a time: a call while
// one is pending replaces it. May be called from any thread.
void ardsp_set_rxfilter(ardsp_t *d, int narrow, double lo_shift_mhz);
// The same, with the sweep hole the radio takes it at (the count ardsp_hole() will report for it: the caller wrote the
// radio right after hole N was reported, so N + 1): the levels move on the first line that starts after that hole (the
// demodulator's own reading of the moment, above, stays as a fall-back when the hole is not seen); not locked, the
// acquisition starts afresh there. hole 0: as ardsp_set_rxfilter.
void ardsp_set_rxfilter_at(ardsp_t *d, int narrow, double lo_shift_mhz, int hole);
// The same for a change written to the radio timed to field line `field_line` without a sweep hole (the endless step's
// direct LO write): the levels move when the tracker reaches that line (locked); not locked, as ardsp_set_rxfilter.
void ardsp_set_rxfilter_line(ardsp_t *d, int narrow, double lo_shift_mhz, int field_line);
int  ardsp_rxfilter_pending(const ardsp_t *d);
// What is shown while there is no lock: 0 = black-and-white snow from the demodulator on a free-running raster
// (as an analog receiver does), 1 = black, 2 = nothing (the last picture stays).
void ardsp_set_nosignal(ardsp_t *d, int mode);
// The video standard: 0 = automatic (acquisition tries both line lengths, the measured line length switches between
// NTSC and PAL), 1 = NTSC only, 2 = PAL only. Takes effect at the next block; a lock on the other standard is dropped.
// May be called from any thread.
void ardsp_set_standard(ardsp_t *d, int mode);
// Picture settings done in the decoder: sharpness 0 (soft) .. 7 (strong peaking; 2 = default; ARDSP_SHARP_LEVELS),
// temporal noise reduction on / off, colour on / off (off = black and white).
#define ARDSP_SHARP_LEVELS 8
void ardsp_set_sharpness(ardsp_t *d, int level);
void ardsp_set_dma_detail(ardsp_t *d, int mode);              // DMA wide only: the luma taps (dma_wide.inc dmaw_lshape): 0 as designed (default)
void ardsp_set_dma_chroma_gate(ardsp_t *d, int lo, int hi);   // DMA wide only: the colour gate's thresholds in hundredths, one gate at every level
void ardsp_set_dma_chroma_gates(ardsp_t *d, int lo, int hi, int slo, int shi);   // ... the weak signal's (20, 35) and the strong one's (5, 15)
void ardsp_set_dma_native(double tn);                         // DMA wide only: the tap's native period in radio cycles at the matched rate (the engine
                                                              // wrote BB+0x20c, AA_DMA_RATE); 0: the default 22.4 MS/s. Before the stream starts
double ardsp_dma_native(void);                                // (the period set, 0 for the default)
void ardsp_set_noise_reduction(ardsp_t *d, int on);
void ardsp_set_colour(ardsp_t *d, int on);
// Reception options (research/reception). Weak-signal assist: 0 = off, 1 = automatic (below about 15 dB of video SNR,
// the estimated C/N plus a term for the measured deviation, so a low-deviation VTX gets it ~2.8 dB of C/N earlier;
// ARDSP_RXCN, frame_v3.inc v3_rx_weak(): a softer luma filter, a stronger noise filter over time, the repair of alias
// "clicks"; nothing changes above it). Fade hold: 0 = off, else the longest time (ms) a fade (carrier more than ARDSP_HOLD_DB, 10, dB below its
// running level) or a lost lock keeps the last picture on screen instead of noise / snow.
void ardsp_set_weak_assist(ardsp_t *d, int mode);
void ardsp_set_fade_hold(ardsp_t *d, int ms);
// The weak-signal decoder's parts (each acts only below its C/N threshold; -1 = the built-in default, which is on; an
// ARDSP_RLEV / ARDSP_CR / ARDSP_LOWSYNC variable wins): rlev robust tracker levels 0 off / 1 on; cr click repair 0 the
// older rule, with the weak-signal assist only / 1 the median rule; lowsync low-C/N sync acquisition 0 with the narrow
// filter only / 1 with both filters. 0, 0, 0 is the decoder of before 2026-12-04 (the receiver's menu default).
void ardsp_set_weak_decoder(ardsp_t *d, int rlev, int cr, int lowsync);
// Colour with the narrow receive filter: 0 black and white (the built-in default), 1 colour (pale, hue-corrected,
// killed by the burst's coherence as with the wide filter). ARDSP_NCOLOUR wins.
void ardsp_set_narrow_colour(ardsp_t *d, int on);
// The picture: how luma and colour are made from the composite signal (docs/COLOUR.md). STANDARD (the only mode the
// menu has) decodes by the standard: black from the back porch plus the setup, white = 100 IRE (NTSC) / 700 mV (PAL)
// from the sync height, colour against the line's own burst (phase locked to it, amplitude from it: ACC), the BT.601
// full-range matrix. LEGACY is version 0.1.0's look, for comparing old recordings only (environment ARDSP_PICMODE=2).
// The adjustments, neutral values in brackets (a 0 in gamma or white also counts as neutral):
//   setup       -1 = by the standard (NTSC 7.5 IRE, PAL 0), else tenths of IRE -100 .. 200 [-1]
//   brightness  -100 .. 100 output levels added [0]
//   contrast    0 .. 300 %: gain around black, luma and colour [100]
//   saturation  0 .. 400 % [100]
//   hue         -180 .. 180 degrees, NTSC [0]
//   gamma       30 .. 300: the gamma in hundredths, out = in^(100 / gamma) between black and white (> 100 lighter
//               mid-tones) [100]
//   highlights  0 = clipped at 100 IRE, 1 = rolled off above it (100 IRE at 245, 120 IRE at 254), 2 = rolled off more
//               (100 IRE at 227) [1]
//   white       50 .. 150: the signal level (IRE; PAL: % of 700 mV) that becomes white, luma and colour scaled with
//               it; the highlights roll off above it [100]
//   temp        -50 .. 50: colour temperature, an offset of Cb / Cr along the amber (-) .. blue (+) axis [0]
//   tint        -50 .. 50: an offset of Cb / Cr along the green (-) .. magenta (+) axis [0]
//   levelfix    1 = the level table: the colour's gain and turn against the instantaneous frequency (the receiver's
//               LO notch, docs/COLOUR.md), as ARDSP_CLUT=1 [0]
// May be called from any thread; the tracker takes it over at its next line. Costs nothing per pixel or line: the
// luma curve is a table, the colour gains, the hue and the Cb / Cr offsets per-line constants made when it changes;
// the level table is a per-cell table look-up the colour loop has anyway (one extra multiply pair per cell when on).
enum { ARDSP_PIC_STANDARD = 0, ARDSP_PIC_LEGACY = 2 };
typedef struct { int mode, setup, brightness, contrast, saturation, hue, gamma, highlights, white, temp, tint, levelfix; } ardsp_picture_t;
void ardsp_set_picture(ardsp_t *d, const ardsp_picture_t *p);
// Colour diagnostics (the tracker's view of the burst): subcarrier against the receiver's clock (Hz; the camera's and
// the radio's crystals), burst amplitude against half the sync height in the colour path (1.0 = a chain that is flat
// from low frequencies to the subcarrier and a camera with a standard burst), the burst window in use (us after the
// line start), the black level in use (IRE above blanking).
typedef struct { double sc_hz, chroma_gain, win0_us, win1_us, setup_ire; int locked, mode; } ardsp_colour_t;
void ardsp_colour_info(const ardsp_t *d, ardsp_colour_t *ci);
// The scratch of that many decoding threads about to be started is put by (aa_work.h); -1: no memory for it.
int ardsp_reserve(int threads);
#endif
