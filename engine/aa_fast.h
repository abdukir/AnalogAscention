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
    uint64_t frames, dropped, restarts, holes, held_rows;    // frames decoded, dropped at the queue, stream restarts; rows kept by the fade hold
    double cpu_us;                                    // the decoding thread's CPU time a frame (a frame is 271.8 us of signal), the last ~0.14 s
    double lat_us, lat_max_us;                        // read() returned -> frame decoded: running mean, largest since the last call
    int queued;                                       // frames waiting now
    double prof[4];                                   // AA_FAST_PROF=1, us a frame: the whole decode call; of it the 720-column rows, the application's row call, its field call
    double video_snr_db, burst_noise, cn_a, cn_b, iq_a[2], iq_b[2], sc_hz; int colour, weak_stage;
} aa_fast_info_t;
#ifdef AA_FAST
// Start the decoding thread (core, real-time priority as the engine's own pin / priority calls take them). 0 = running.
int  aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio);
void aa_fast_stop(void);
int  aa_fast_on(void);
int  aa_fast_here(void);                              // 1 on the decoding thread (inside its row and field calls)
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
void aa_fast_retune(void);                          // the picture lock afresh (the engine's lock watchdog), done by the decoder's thread before its next frame
void aa_fast_set_detail(int mode);
void aa_fast_set_chroma_gates(int lo, int hi, int slo, int shi);   // ... the weak signal's (20, 35) and the strong one's (5, 15): aa_set_dma_chroma_gates
void aa_fast_set_chroma_gate(int lo, int hi);   // the colour gate's thresholds (aa_set_dma_chroma_gate: hundredths, 20 and 35; hi <= lo: off)
void aa_fast_info(aa_fast_info_t *i);
#else
// (a build without the lean decoder, as the engine's own tests are: nothing starts, every frame goes the usual way)
static inline int  aa_fast_start(aa_fast_field_fn field, aa_fast_line_fn line, void *user, void (*pin)(int), int core, void (*rt)(int), int prio) { (void)field; (void)line; (void)user; (void)pin; (void)core; (void)rt; (void)prio; return -1; }
static inline void aa_fast_stop(void) {}
static inline int  aa_fast_on(void) { return 0; }
static inline int  aa_fast_here(void) { return 0; }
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
static inline void aa_fast_set_audio(int khz) { (void)khz; }
static inline void aa_fast_set_detail(int mode) { (void)mode; }
static inline void aa_fast_set_chroma_gate(int lo, int hi) { (void)lo; (void)hi; }
static inline void aa_fast_set_chroma_gates(int lo, int hi, int slo, int shi) { (void)lo; (void)hi; (void)slo; (void)shi; }
static inline void aa_fast_info(aa_fast_info_t *i) { (void)i; }
#endif
#endif
