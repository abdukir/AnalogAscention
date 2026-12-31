// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// aa_fast: the lean decoder (aaf.h) inside the engine, as a choice next to ardsp's DMA wide stage (AA_DECODER=fast;
// the default is ardsp). The reader thread hands each mode 59 frame to one decoding thread; rows and fields go to the
// engine's sink in ardsp's layout (AA_COLS = 720 columns, the colour as aa_field_chroma()), the figures the engine's
// loops read come as an ardsp_stats_t. Sound: its own since 2026-12-11 (aaf.c's block sums into ardsp's sound
// reader, aa_fast_set_audio). What it does not have: the narrow filter's picture profile, ardsp's sample holes for
// the retune sweep. docs/FAST.md.
#ifndef AA_FAST_H
#define AA_FAST_H
#include <stddef.h>
#include <stdint.h>
#include "ardsp.h"

typedef void (*aa_fast_field_fn)(void *user, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t field_no);
typedef void (*aa_fast_line_fn)(void *user, int row, const uint8_t *px, int pal);
typedef struct {
    uint64_t frames, dropped, restarts, holes, held_rows, held_filled;    // frames decoded, dropped at the queue, stream restarts; rows kept by the fade hold, of them made again from the rows around them
    double cpu_us;                                    // the decoding thread's CPU time a frame (a frame is 271.8 us of signal), the last ~0.14 s
    double lat_us, lat_max_us;                        // read() returned -> frame decoded: running mean, largest since the last call
    int queued;                                       // frames waiting now
    double prof[4];                                   // AA_FAST_PROF=1, us a frame: the whole decode call; of it the 720-column rows, the application's row call, its field call
    double video_snr_db, burst_noise, cn_a, cn_b, iq_a[2], iq_b[2], sc_hz; int colour, weak_stage;
    // the pair stream's cost governor (aa_fast.c): units decoded as one chain (asked for: the queue past its mark, the CPU
    // budget; of all, the decoder's weak-signal class), frames skipped to catch up (the oldest waiting, a gap the decoder
    // fills), the decoding thread's share of its core (busy time / stream time, the last ~0.1 s)
    uint64_t gov_cheap, gov_queue, gov_budget, gov_weak, skipped; double load;
    double lat_p99_us, lat_all_us, lat_all_p99_us, lat_all_max_us;   // (read -> decoded: p99 since the last call; mean, p99, largest since the start)
    uint64_t fields, nosig_fields, lock_losses;
    uint64_t tc_wrong, tc_held, tw_rec, tw_top;   // (the pair stream's level check and watch, aaf_stats_t pf_tc_wrong .. pf_tw_top)
    // (the pair stream's pipeline: read -> slots done a unit - mean since the start, the last ~5 s window's mean and p99,
    // largest since the start; the second and middle stages' time a unit over that window - mean, p99, largest; the
    // middle stage on (aaf_set_pair_mid), its units, the first stage's waits for the second)
    double e2e_us, e2e_wus, e2e_p99_us, e2e_max_us, back_us, back_p99_us, back_max_us, mid_us, mid_p99_us, mid_max_us; int mid_on; uint64_t mid_units, mid_waits, pipe_waits;
} aa_fast_info_t;
#ifdef AA_FAST
// Start the decoding thread (core, real-time priority as the engine's own pin / priority calls take them). 0 = running.
int  aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio);
void aa_fast_stop(void);
void aa_fast_want_thread(int on);                     // before aa_fast_start: decode on a thread of its own behind a queue (the pair stream: the reader must only read)
int  aa_fast_stage_line(char *buf, size_t n);            // AA_PAIR_STAGES=1: the decoder's us a frame per stage since the last call (0: nothing new)
int  aa_fast_on(void);
int  aa_fast_here(void);                              // 1 on the decoding thread (inside its row and field calls)
int  aa_fast_inline(void);                            // 1: frames are decoded on the caller's thread
int  aa_fast_now(int *pal, uint64_t *fresh, int64_t *back_ns);   // on that thread: 2 line and field lock, 1 lines only, 0 neither; the standard, the fresh fields so far, the second thread's CPU time
// The reader thread: one stream frame as read (copied here). fresh: the stream started again. 0 = queued,
// -1 = dropped (the decoder is behind), -2 = not a frame for it (the caller goes its usual way).
int  aa_fast_push(const uint8_t *p, size_t len, int64_t t_rd, int fresh);
void aa_fast_stats(ardsp_stats_t *st);
const uint8_t *aa_fast_chroma(void);                  // [rows][720]: (Cb, Cr) pairs of the even rows
// For the engine's hold on the radio, as ardsp's (ardsp.h): line timing on the radio's cycle counter, receiver-off holes
int  aa_fast_line_timing(double *t, double *per, int *field_line, int *pal);
int  aa_fast_hole(float *field_line, int *valid, int *pal, double *pos);
int64_t aa_fast_head(void);
// The picture settings (kept from before the start, taken over by the decoding thread)
void aa_fast_set_picture(const ardsp_picture_t *p);
void aa_fast_set_colour(int on);
void aa_fast_set_sharpness(int level);
void aa_fast_set_standard(int mode);
void aa_fast_set_nosignal(int mode);
void aa_fast_set_fade_hold(int ms);                  // the menu's Fade hold, ms (0 off)
void aa_fast_set_weak_assist(int mode);              // the menu's Weak signal assist: 0 off, 1 automatic
void aa_fast_set_click_repair(int on);               // the menu's Click repair
void aa_fast_set_noise_reduction(int on);
void aa_fast_set_audio(int khz);                    // the sound subcarrier (kHz; 0 off): its blocks into ardsp's sound reader (ardsp_audio_ext)
void aa_fast_lo_shift(double mhz, int field_line);  // an LO move that lands at that field line (-1 now): the decoder's levels move with it there (aaf_lo_shift; the carrier placement)
void aa_fast_retune(void);                          // the picture lock afresh (the engine's lock watchdog), done by the decoder's thread before its next frame
void aa_fast_set_detail(int mode);
void aa_fast_set_chroma_gates(int lo, int hi, int slo, int shi);   // ... the weak signal's (20, 35) and the strong one's (5, 15): aa_set_dma_chroma_gates
void aa_fast_set_chroma_gate(int lo, int hi);   // the colour gate's thresholds (aa_set_dma_chroma_gate: hundredths, 20 and 35; hi <= lo: off)
void aa_fast_info(aa_fast_info_t *i);
void aa_fast_set_pair_select(int on);              // the pair stream: 1 = one antenna per block of the dual units (aaf_set_fusion 3), 0 = both interleaved (the health rule's)
uint64_t aa_fast_health(void);                     // the decoder's lock losses + re-levels, a running count (aaf_health_events; no side effects)
#else
// (a build without the lean decoder, as the engine's own tests are: nothing starts, every frame goes the usual way)
static inline int  aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio) { (void)field; (void)line; (void)user; (void)pin; (void)core; (void)rt; (void)prio; return -1; }
static inline void aa_fast_stop(void) {}
static inline void aa_fast_want_thread(int on) { (void)on; }
static inline int aa_fast_stage_line(char *buf, size_t n) { (void)buf; (void)n; return 0; }
static inline int  aa_fast_on(void) { return 0; }
static inline int  aa_fast_here(void) { return 0; }
static inline int  aa_fast_inline(void) { return 0; }
static inline int  aa_fast_now(int *pal, uint64_t *fresh, int64_t *back_ns) { *pal = 0; *fresh = 0; *back_ns = 0; return 0; }
static inline int  aa_fast_push(const uint8_t *p, size_t len, int64_t t_rd, int fresh) { (void)p; (void)len; (void)t_rd; (void)fresh; return -2; }
static inline void aa_fast_stats(ardsp_stats_t *st) { (void)st; }
static inline const uint8_t *aa_fast_chroma(void) { return NULL; }
static inline int  aa_fast_line_timing(double *t, double *per, int *field_line, int *pal) { (void)t; (void)per; (void)field_line; (void)pal; return 0; }
static inline int  aa_fast_hole(float *field_line, int *valid, int *pal, double *pos) { (void)field_line; (void)valid; (void)pal; (void)pos; return 0; }
static inline int64_t aa_fast_head(void) { return 0; }
static inline void aa_fast_set_picture(const ardsp_picture_t *p) { (void)p; }
static inline void aa_fast_set_colour(int on) { (void)on; }
static inline void aa_fast_set_sharpness(int level) { (void)level; }
static inline void aa_fast_set_standard(int mode) { (void)mode; }
static inline void aa_fast_set_nosignal(int mode) { (void)mode; }
static inline void aa_fast_set_weak_assist(int mode) { (void)mode; }
static inline void aa_fast_set_click_repair(int on) { (void)on; }
static inline void aa_fast_set_fade_hold(int ms) { (void)ms; }
static inline void aa_fast_set_noise_reduction(int on) { (void)on; }
static inline void aa_fast_retune(void) {}
static inline void aa_fast_lo_shift(double mhz, int field_line) { (void)mhz; (void)field_line; }
static inline void aa_fast_set_audio(int khz) { (void)khz; }
static inline void aa_fast_set_detail(int mode) { (void)mode; }
static inline void aa_fast_set_chroma_gate(int lo, int hi) { (void)lo; (void)hi; }
static inline void aa_fast_set_chroma_gates(int lo, int hi, int slo, int shi) { (void)lo; (void)hi; (void)slo; (void)shi; }
static inline void aa_fast_info(aa_fast_info_t *i) { (void)i; }
static inline uint64_t aa_fast_health(void) { return 0; }
static inline void aa_fast_set_pair_select(int on) { (void)on; }
#endif
#endif
