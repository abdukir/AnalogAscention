// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* AnalogAscention engine: analog 5.8 GHz FM video reception on an Artosyn AR8030 radio.
 *
 * The engine owns the radio link (the sample stream, tuning, gain, the search) and the demodulator (its worker
 * threads and the tracking thread). It hands over finished picture lines and fields through two callbacks and is
 * told what to do through the functions below. It knows nothing about displays, keys or menus: those are the
 * application's (see app/ for the reference application).
 *
 * One radio, one engine: the engine is a singleton. All functions may be called from any thread once aa_start()
 * has returned 0.
 */
#ifndef AA_ENGINE_H
#define AA_ENGINE_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AA_COLS 720                       /* pixels per picture line */
#define AA_MAX_FIELD_LINES 320

/* A finished field: `lines` rows of AA_COLS luma bytes at `luma` (row r = field line r; the active picture starts
 * at row 20 for NTSC, 22 for PAL and is 240 / 286 rows). Colour for the same rows: aa_field_chroma(), AA_COLS bytes
 * per row holding 360 (Cb, Cr) pairs, valid on even rows (an odd row shares the row above). Called on the engine's
 * tracking thread: return quickly (copy, do not block). */
typedef void (*aa_field_cb)(void *user, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t field_no);
/* Each finished line as it comes (for a lowest-delay display path); may be NULL. */
typedef void (*aa_line_cb)(void *user, int row, const uint8_t *px, int pal);
typedef struct { aa_field_cb field; aa_line_cb line; void *user; } aa_sink_t;

typedef struct {
    int stream_mode;          /* radio stream mode: 27 = line-locked + antenna diversity (default) */
    int sweep;                /* 1 = measurement-step receive (default; no tap freezes), 0 = the firmware's broadcast receive */
    uint32_t sweep_ticks;     /* length of the step, radio ticks (25912 = one NTSC field) */
    int sweep_lock;           /* 1 = keep the receiver's off-time parked in the vertical blanking */
    int workers;              /* demodulator threads, 1..4 (3) */
    int fixed_gain;           /* -1 = automatic, else the radio's gain value 0..127 */
    int bwcode;               /* radio bandwidth code (4 = 20 MHz, the default); -1 = leave it as loaded */
    int lo_offset_khz;        /* radio LO relative to the channel frequency (-3000) */
    int status_every_s;       /* print a status line to stderr every N seconds (0 = never, the default) */
    int verbose;              /* 1 = also the demodulator's debug messages and every gain change (0 = only start-up,
                                 lock acquired / lost, and errors: the default) */
    void (*poll)(void *user); /* called every 50 ms from a low-priority housekeeping thread (may be NULL) */
    void *user;
    int sample_path;          /* 0 = CPU reads in stream lines (the standard path, any analog radio image; the engine's
                                 default here; the application's default is 1 since settings version 8); 1 = DMA stream
                                 without pauses: STREAM mode 43, 16.42 MS/s of antenna A, wide on the timeline (radio
                                 image firmware/open8030-analog-dmawide.patch); on the older variant
                                 (open8030-analog-dmastream.patch) mode 29, narrow only; on neither the CPU path.
                                 The environment's AA_SAMPLE_PATH=cpu|dma overrides it, AA_DMA_MODE=29|37|41|43 picks
                                 the mode (test). */
} aa_config_t;
void aa_config_default(aa_config_t *c);

/* Connects to the radio (which must already run the analog firmware image), sets it up and starts all threads.
 * 0 = running; -1 = it did not start (the radio is let go again; aa_stop() is then not needed, and harmless), or a
 * run is still on (aa_stop() first). The engine may be started again after aa_stop(), any number of times in one
 * process: each run starts as in a fresh process (counters, queues, the demodulator, the gain, a search), except the
 * frequency last tuned to, the antenna choice and the sharpness, which are the application's. */
int  aa_start(const aa_config_t *cfg, const aa_sink_t *sink);
/* Stops the stream and the threads, closes the sample socket, lets the radio go and frees the demodulator. Returns
 * once all of the engine's threads have ended; any number of calls (also without a run) are fine. Not to be called
 * from the engine's callbacks; the application's own calls into the engine end before it. Until the next aa_start()
 * the setters do nothing and the status reads zeros. */
void aa_stop(void);
int  aa_running(void);
/* The radio's temperature (the NTC at its RF front end, read every 30 s while a run is on; AA_RTEMP=seconds, 0 = never):
 * whole deg C, -1000 = no reading (yet, or this radio image / board has none). */
int  aa_radio_temp_c(void);
// The CPU clock capped by the thermal limit (the application reads cpufreq): pct = how far below the top clock (0 = not
// capped). The DMA path sheds its optional stages earlier while capped (aa_engine.c, "load shedding").
void aa_set_cpu_capped(int pct);
void aa_request_stop(void);               /* from a signal handler: makes aa_running() 0 */

/* Tuning. Takes effect within one field; the demodulator acquires afresh. */
int  aa_tune(int khz);
int  aa_tuned_khz(void);
void aa_set_lo_offset(int khz);
/* Narrow receive filter (SIGNAL > RECEPTION > Narrow filter): 0 off, 1 AUTO (narrow on a weak signal only), 2 ALWAYS. Taken at
 * the next gain-thread tick, glitch-free (the demodulator moves its levels with the LO; no lost line). */
void aa_set_narrow(int mode);
void aa_set_gain(int gain);               /* -1 = automatic */
/* Receive chain: 0 = automatic (antenna diversity, the default), 1 = hold antenna A, 2 = hold antenna B. Takes
 * effect within 0.2 s without interrupting the stream, on a radio image that supports it (aa_can_force_antenna();
 * the choice is kept and sent once one does). Sample path DMA on mode 43 (aa_status_t.auto_is_a): AUTO = A (the
 * stream carries one antenna), B = the stream restarted as mode 29 on chain B with the narrow filter (~0.5 s, the
 * picture reacquires); A again = mode 43, the Narrow filter setting's filter. */
void aa_set_antenna(int mode);
int  aa_can_force_antenna(void);          /* 1 = the loaded radio image can hold one chain (stream mode 27, or DMA) */
/* How antenna diversity (aa_set_antenna(0)) decides: 0 = per frame of 6 lines, the radio's probe of both chains in the
 * frame's first line pause choosing the next frame (as before); 1 = per frame, the probe in the frame's last line pause
 * (the decision 1 line old instead of 6); 2 = per line, a probe and a switch in every line's pause (in the horizontal
 * blanking). Needs a radio image of feature level 2 (aa_can_diversity_scheme()); kept and sent once one runs. */
void aa_set_diversity(int scheme);
int  aa_can_diversity_scheme(void);
/* the two-antenna pair stream (mode 61, the menu's SIGNAL > Antennas FUSION) runs in this run: 1; else 0 (the
 * standard decoder's antenna choice, mode 59) */
int  aa_fusion_active(void);
/* The stream's way from the radio since the last call, mode 59 with the fast decoder on the reader's thread (0: no such run):
 * packets; frames the radio threw away because its bus was not read in time, and at how many places; frames lost before the
 * decoder (the driver's queue full); the driver's interrupt to our read, mean and longest, and the longest time between two
 * packets, us; frames decoded, left out (whole fields, a decoder too slow for the stream) and dropped as too old
 * (aa_late.h); the CPU time of the decoder's two stages, us in all; one field of one_of is decoded. One caller. */
typedef struct { unsigned long packets, radio_lost, radio_holes, queue_lost, decoded, left_out, late; double way_us, way_max_us, pause_max_us, front_us, back_us; int one_of; } aa_way_t;
int  aa_way(aa_way_t *o);
/* Weak-signal assist: 0 = off, 1 = AUTO (acts only below about 15 dB of video SNR, C/N with the VTX's deviation: a softer luma filter, a stronger
 * noise filter over time, the repair of alias clicks; above it the picture is exactly as without). Fade hold: 0 = off,
 * else the longest time in ms that a fade (carrier 10 dB below its running level) or a lost lock shows the last picture
 * instead of noise / snow. Both cost no delay. */
void aa_set_weak_assist(int mode);
void aa_set_fade_hold(int ms);
/* The weak-signal decoder's parts (each acts only below its C/N threshold; -1 leaves one as it is): rlev robust tracker
   levels 0 off / 1 on; cr click repair 0 the older rule (with the weak-signal assist only) / 1 the median rule; lowsync
   low-C/N sync acquisition 0 with the narrow filter only / 1 with both. The engine started with 0, 0, 0 (the decoder of
   the development builds before 0.1.0-beta4); 1, 1, 1 since 0.1.0-beta4: no menu setting any more (ARDSP_RLEV /
   ARDSP_CR / ARDSP_LOWSYNC win). Colour with the narrow filter: 0 off, 1 on (the default; ARDSP_NCOLOUR wins). */
void aa_set_weak_decoder(int rlev, int cr, int lowsync);
// Sample path DMA: the weak-signal tracking filter (threshold extension): 0 off, 1 at low C/N, 2 always (engine/dma_wide.inc)
void aa_set_dma_track(int mode);
void aa_set_narrow_colour(int on);
/* (test) where the LO AFC holds the sync tip, MHz above the LO (negative: below it), wide / narrow (0: as it is; AA_AFC_WIDE / _NARROW) */
void aa_set_afc_target(double wide_mhz, double narrow_mhz);
/* Reception log: one CSV line per field (lock, C/N, sync, both antennas' levels, losses, options) into `path`, written
 * by a thread in the idle class (tools/rxlog_stats.py reads it). `note` goes into its header. 0 = started. */
int  aa_rxlog_start(const char *path, const char *note);
void aa_rxlog_stop(void);
int  aa_rxlog_active(void);
void aa_rxlog_display(uint64_t dropped, uint64_t repeated);   /* the display's counters, for the log (any thread) */

/* Picture settings that live in the demodulator. */
void aa_set_sharpness(int level);         /* 0 soft .. 3 flat .. 7 strong peaking (2) */
void aa_set_dma_detail(int mode);         /* DMA wide: 0 as designed, 1 exact notch, 2 + interpolation loss compensated (0) */
void aa_set_dma_chroma_gate(int lo, int hi); /* DMA wide: colour gate thresholds, hundredths, at every level */
void aa_set_dma_chroma_gates(int lo, int hi, int slo, int shi); /* ... weak signal (20, 35), strong (5, 15) */
/* Sound: the transmitter's FM sound subcarrier (a VTX with a microphone: 6.5 MHz as a rule, 6.0 MHz some), decoded on
 * Sample path DMA with the wide filter only (the narrow filter cuts it off; the standard path does not carry it).
 * aa_set_audio: the subcarrier in kHz (6500, 6000; steps of 100), 0 = off (the default: nothing of it runs and the
 * picture's processing is exactly as without). aa_audio_read: 48 kHz mono 16-bit samples as they come with the stream
 * (at most max; call it every few ms from one thread; zeros while no subcarrier is found: the squelch). The samples'
 * clock is the radio's: aa_audio_trim(ppm) stretches (+) or shrinks (-) the stream by up to 2000 ppm so that a player
 * on another clock (the HDMI sink's) can hold its buffer level. Costs about 1 % of a core in the demodulator threads and
 * 2 - 3 % on the reading thread. */
void aa_set_audio(int khz);
int  aa_audio_khz(void);
int  aa_audio_read(int16_t *mono, int max);
void aa_audio_trim(double ppm);
typedef struct { int khz, playing; double spread, dev_khz, off_khz; uint64_t samples; } aa_audio_info_t;   /* playing: a subcarrier is found; spread: its amplitude's sd / mean (under 0.4 = a carrier); dev_khz: its deviation of the main carrier, roughly; off_khz: where it was found against khz (the decoder follows it within +-80 kHz) */
void aa_audio_info(aa_audio_info_t *ai);
void aa_set_noise_reduction(int on);
void aa_set_colour(int on);
/* The picture (docs/COLOUR.md; the fields and their ranges as ardsp_picture_t in ardsp.h): mode 0 = STANDARD (decoded
 * by the TV standard: black from the back porch plus the setup, white from the sync height, colour against the line's
 * own burst), 2 = LEGACY (0.1.0's look; for comparing old recordings, not in the menu); setup -1 = by the standard
 * (NTSC 7.5 IRE, PAL 0) or tenths of IRE -100..200; brightness -100..100 levels; contrast 0..300 %; saturation
 * 0..400 %; hue -180..180 degrees (NTSC); gamma 30..300 (hundredths; 100 = none); highlights 0 cut at 100 IRE, 1 rolled
 * off (default), 2 rolled off more; white 50..150 IRE (100); temp, tint -50..50 (0); levelfix 0 / 1 (0). All of it in
 * the decoder (a table and per-line constants), so recordings get it too. */
typedef struct { int mode, setup, brightness, contrast, saturation, hue, gamma, highlights, white, temp, tint, levelfix; } aa_picture_t;
void aa_set_picture(const aa_picture_t *p);
/* The colour decoder's view of the signal: subcarrier against the receiver's clock (Hz), the burst amplitude against
 * half the sync height in the colour path (1.0 = flat chain, standard burst), burst lock, black level in use (IRE). */
typedef struct { double sc_hz, chroma_gain, setup_ire; int burst_locked; } aa_colour_info_t;
void aa_colour_info(aa_colour_info_t *ci);
void aa_set_no_signal(int mode);         /* without a lock: 0 = snow, 1 = black, 2 = keep the last picture */
void aa_set_standard(int mode);           /* 0 = automatic NTSC / PAL, 1 = NTSC only, 2 = PAL only */
const uint8_t *aa_field_chroma(void);

typedef struct {
    int locked;               /* a real picture is locked (sync edges measured, levels found) */
    int pal;                  /* standard of the fields being delivered (the snow without a lock: 0, NTSC) */
    int antenna;              /* receive chain of the last frame: 0 = A, 1 = B */
    double cn_db;             /* carrier-to-noise estimate, dB */
    double amplitude;         /* carrier amplitude at the sample tap (about 20 .. 100 when the gain is right) */
    double clip_pct;
    int gain;                 /* current radio gain value */
    uint64_t frames, frames_lost, blocks_dropped, lock_losses, fields;
    int weak_active;          /* the low-C/N processing is acting now (click repair; the weak-signal assist when on) */
    uint64_t held_frames;     /* stream frames the fade hold has held so far */
    double lines_b_pct;       /* share of stream lines from antenna B since the start */
    int narrow;               /* the narrow receive filter is in use */
    int afc_khz;              /* LO correction of the AFC (kHz) */
    int sample_path;          /* the run's sample path: 0 CPU, 1 DMA */
    int dma_mode;             /* sample path DMA: the radio's stream mode now (43 = the 16 MHz stream, antenna A; 29 = the
                                 32-bit ring, antenna B on a 43 run), 0 otherwise */
    int auto_is_a;            /* 1: antenna AUTO stays on A on this path (the 16 MHz DMA stream carries one antenna) */
    int b_narrow;             /* 1: antenna B (held) is read with the narrow filter on this path */
    int stalled;              /* 1: no stream from the radio now, or no field for 0.5 s (then locked is 0) */
    uint64_t stalls;          /* stream stalls so far (the reader's stall guard) */
} aa_status_t;
void aa_get_status(aa_status_t *st);

/* Search: measures the carrier amplitude on every frequency of the list, finds where the carriers really are and
 * tests the strongest for a lockable picture. Runs in the engine; poll its state. */
#define AA_SEARCH_MAX 96
typedef struct { int index, khz, cn_db, pal, has_picture; } aa_search_hit_t;   /* index into the list, -1 = not a list frequency */
typedef struct {
    int active, finished;     /* finished: a search has run to its end since the last aa_search_start() */
    int done, total;          /* list entries measured so far / in the list */
    unsigned char level[AA_SEARCH_MAX];    /* 0..100 per list entry */
    int n_hits; aa_search_hit_t hit[8];    /* confirmed so far, in the end sorted: pictures first, best first */
} aa_search_t;
int  aa_search_start(const int *khz, int n);        /* n <= AA_SEARCH_MAX; the engine tunes back afterwards */
void aa_search_cancel(void);
void aa_search_get(aa_search_t *s);
void aa_search_print(void);                         /* debug: the measured table to stderr */

/* Diagnostic capture, for bug reports: the next `frames` stream frames exactly as the radio sends them (about 2600
 * frames = 1 s = 18 MB with a picture), copied into memory by the engine's reader thread; the format is the raw
 * recording that build/rxfile replays (records "AAR3", see engine/rxfile.c). aa_diag_start allocates and touches the
 * buffer first (frames x 8 KB, call it from a thread that may take a few tens of ms): 0 = capturing, -1 = one is
 * already held, or no memory. aa_diag_poll: 1 = complete (*buf, *len valid until aa_diag_release), 0 = capturing,
 * -1 = none. aa_diag_release frees it (also cancels one that is still capturing). aa_diag_info writes the engine's
 * state as text (levels, line period, standard, gain, C/N, line-synchronous parameters, counters, ARDSP_* / AA_*
 * variables) and returns its length. */
int  aa_diag_start(int frames);
int  aa_diag_poll(const uint8_t **buf, size_t *len);
void aa_diag_release(void);
int  aa_diag_info(char *buf, size_t n);

/* Debug hooks: files AA_HOOK "name" (/tmp/analogascention-name) that the engine (rec, req, gain) and the reference
 * application (cmd, key, snap, ...) look for while they run, a few times a second. Only with AA_DEBUG_HOOKS=1 in the
 * environment when aa_start() is called: a normal run does not poll /tmp. */
#define AA_HOOK "/tmp/analogascention-"
int  aa_debug_hooks(void);                /* 1 = the hooks are on */

/* Thread helpers the application may use for its own threads on the same box. */
void aa_pin(int core);
void aa_rt_prio(int prio);

#ifdef __cplusplus
}
#endif
#endif
