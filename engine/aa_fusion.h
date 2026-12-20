// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* The two-antenna pair stream (radio image analogascention-dmafuse.img, firmware/dmafuse/fuse.inc): STREAM mode 61
 * with the bus clock at 300 MHz; the receiver's own rate word (22.4 MS/s) and FIR taps by default (box 2026-12-16: the
 * 20.0 MS/s rate word 0x30000000 made the reads drop native samples; AA_FUSION_RATE=1 / AA_FUSION_TAPS=1 set it and
 * the taps w20a, for trials). A test setting (AA_FUSION_STREAM=1 with the DMA sample path), off by default; the
 * default path does not touch any of this.
 *
 * Two parts, both without the engine's state, so that engine/tests/fusion_test.c runs them against a simulated radio:
 * - the radio's side of a run: aa_fusion_radio_start / _renew / _policy / _stop, through a request function the
 *   engine gives (its arlink_request under its request lock). start: STREAM 0, the radio's own rate word and taps
 *   read (once a run), the bus clock raised (HCLK op 1, the dead man armed), the source policy (op 9), the options (op 10), the taps and
 *   the rate word written and read back, STREAM 61. Any refusal: everything undone. stop: STREAM 0 (the radio
 *   lowers the clock as mode 61 stops), HCLK op 3, the rate word and the taps the radio had. renew: HCLK op 2.
 * - the frames: aa_fusion_parse checks one 'AAP1' frame as the radio sends it; aa_fusion_frame (the engine's reader)
 *   parses, counts and hands every frame to the hook, the meeting point with the pair decoder (the fast decoder's
 *   pair branch, fusion-pairs: aaf_frame takes 'AAP1' frames as they are). No hook: counted only. */
#ifndef AA_FUSION_H
#define AA_FUSION_H
#include <stddef.h>
#include <stdint.h>

#define AA_FUSION_MODE 61
#define AA_FUSION_N 0xbfu                 /* STREAM n: U = 2016 pairs a frame, the hardware-handshake variant */
#define AA_FUSION_RATE 0x30000000u        /* BB+0x20c at code 4: native 20.0 MS/s, every 20-cycle read its own sample */
#define AA_FUSION_RATE_STOCK 0x276db6dcu  /* code 4's own (22.4 MS/s) */
#define AA_FUSION_NTAPS 33                /* FIR taps: BB+0x210 .. 0x290 */
#define AA_FUSION_REQ_STREAM 0x0c5a0045u
#define AA_FUSION_REQ_PEEK 0x0c5a0040u
#define AA_FUSION_REQ_POKE 0x0c5a004au
#define AA_FUSION_REQ_HCLK 0x0c5a004eu

/* ---- the frames ---- */
typedef struct {
    uint32_t seq, k, unit, t0, p256, cyc, rate_word, breaks, busy, full;   /* breaks: header 52, the quiet word in images with quiet units (fuse.inc; 0 otherwise) */
    uint32_t e90_a, e90_b;                /* each channel's start stamp: e90 at its read just before its first data read */
    uint32_t e90_a_end, e90_b_end;        /* each channel's end stamp: e90 at its read just after its last (channel 1: after the probe tail) */
    uint16_t items0, items1, level_a, level_b, pack16;
    uint8_t flags, sources, misa;
    uint8_t chain;                        /* [0] chained in (no CPU arm before it), [1] chained out, [2] counter source, [3] the end stamps after the probe tails, [5:4] n1 - 1, [7:6] n0 - 1 */
    /* the order of the two channels in this unit, estimated from the end stamps: channel 1's read i follows channel
       0's read i + order (0: B 20 cycles after A in every pair; 1: B after the next A; < 0: B ahead). Rule (bench
       2026-12-16, counter source against the stamps): order = floor(dE / 10), dE = end stamp B - end stamp A in e90
       ticks (4 cycles). order_conf: 2 = sure (a CPU-armed unit, dE mod 10 in 1 .. 8; measured right in 98.0 % of
       such units), 1 = likely (a chained unit with |order| <= 8, or dE mod 10 in 9 / 0; measured ~90 %), 0 = no
       estimate (error frame, an image without end stamps, the end stamps after probe tails (not measured), or a
       chained |order| > 8, where the order also changes inside the unit). */
    int order; uint8_t order_conf;
    int error;                            /* an error frame (flags 4): its code (in cycles) */
    int kind;                             /* sources [1:0]: 0 A | B, 1 A on both channels, 2 B on both, 3 the counter source (a test) */
    int tail, policy, near;               /* sources [2], [6:4] (0 dual, 1 the radio's choice, 2 A, 3 B, 4 sel), [3] the kind chosen from the unit just before */
    const uint8_t *pairs;                 /* k words: channel 0's read [15:0] | channel 1's read [31:16] */
} aa_fusion_frame_t;
/* the hook: every frame that parsed (data and error frames; f says which), on the engine's reader thread: return
   quickly (copy or queue; the frame's memory is the reader's and is reused for the next one) */
typedef void (*aa_fusion_hook_fn)(void *user, const uint8_t *p, size_t len, const aa_fusion_frame_t *f, int64_t t_rd);
typedef struct {
    uint64_t frames, pairs, bad, errors, seq_gaps, restarts, unit_gaps, broken, hooked, kind[4], tails, chained, order_conf[3];
    uint64_t switches, near;              /* units whose antenna differs from the unit before (single A <-> single B), units chosen from the unit just before */
    uint32_t last_error, p256, rate_word, level_a, level_b; int policy;
} aa_fusion_stats_t;

/* ---- the radio's side of a run ---- */
/* the request function: as arlink_request (status: 0, the radio's negative status, or a link error) */
typedef int (*aa_fusion_req_fn)(void *u, uint32_t reqid, const void *in, uint32_t inlen, void *out, uint32_t outcap, uint32_t *got);
typedef struct {
    aa_fusion_req_fn req; void *u;
    /* options (aa_fusion_ctl_init: from AA_FUSION_* in the environment) */
    int hclk, rate, taps;                 /* 1 = raise the clock / write the rate word / the taps (default all 1) */
    uint32_t dead_ms;                     /* the dead man (default 3000; renewed every second) */
    int policy; uint32_t hy, floor;       /* HCLK op 9 (AA_FUSION_POLICY dual / auto / a / b / sel = 0 .. 4, default dual; hy 0 / floor 0: the radio's defaults) */
    uint32_t sel_hys, sel_dwell, avg;     /* op 9 for sel: AA_FUSION_SEL_HYS (0.1 dB, 0 = the radio's 15), AA_FUSION_SEL_DWELL (units); AA_FUSION_AVG (the radio's running mean of d: 0 .. 3, sent as 1 .. 4; unset: 0 = the radio's 1) */
    int opt; uint32_t n0, n1, mloop;      /* HCLK op 10, always sent before STREAM 61 (the radio keeps it): AA_FUSION_OPT (fuse.inc's op 10 a, default 0: chained units, the taps; with AA_FUSION_POLICY auto / sel and no AA_FUSION_OPT: 1, quiet units, so the next unit's kind comes from the unit just before), _N0, _N1 (stamp reads, 0 = the radio's 1), _LOOP (quiet units: main's loop once in that many units, 1 .. 16; 0 = the radio's default: 4 from the image after f3fa98c0, every unit before) */
    /* state */
    int have_old, raised, rate_set, taps_set, streaming;
    uint32_t rate_old, taps_old[AA_FUSION_NTAPS];
    uint32_t hclk_reply[16]; int last_status; const char *last_step;
} aa_fusion_ctl_t;

/* ---- the automatic choice of the source (the host's, fusion-auto 2026-12-17) ----
   The radio's own policies 1 / 4 (auto, sel) measure both antennas in every unit, but with them the radio arms each
   quiet unit only after the one before is done: the gap between units grows from ~21 to ~45 us (unit period 225 ->
   249 us, measured live), and at a weak signal the field's broad pulses then fall into the gap fills so often that a
   third of the frames sit a line off (explore/fuseauto: kind B with its units cut by 30 us offline, 1 % -> 25 %).
   So the host chooses, with the policies that keep the short gap - 0 dual, 2 A, 3 B - from each antenna's own C/N:
   per unit the M2M4 figure m4 / m2^2 (DC off) over every 8th pair of each antenna the unit holds (dual units both,
   one-antenna units their own; the same figure in every kind: kind B and dual units give B within 0.3 dB, live
   recordings). DUAL while both are usable; the better antenna alone when the other lies under in_db and gap_db or
   more below it (held dwell_ms); back to dual when the weaker comes to out_db or within gap_out_db. While on one
   antenna the other is watched by probes: probe_n dual units every probe_ms (probe_far_ms while the last probe found
   the other antenna under 0 dB and far_db or more below), and at once when the antenna in use falls fade_db under
   its figure at the last probe or rises rise_db over it (pit mode off: back to both antennas at once). Every switch takes effect from the radio's next unit.
   AA_FUSION_AUTO=0: off (the stream as before: AA_FUSION_POLICY's, default dual). */
typedef struct {
    int on;                               /* AA_FUSION_AUTO (default 1 where AA_FUSION_POLICY is not given) */
    double in_db, out_db, gap_db, gap_out_db, fade_db, alpha;   /* AA_FUSION_AUTO_IN / _OUT / _GAP / _GAPOUT / _FADE (dB), _ALPHA (smoothing a unit) */
    uint32_t probe_ms, probe_n, dwell_ms, min_n, probe_to_ms;    /* AA_FUSION_AUTO_PROBE_MS / _PROBE_N / _DWELL_MS; units before a choice; a probe's time-out */
    uint32_t probe_far_ms; double far_db;   /* AA_FUSION_AUTO_PROBE_FAR_MS (1000; = PROBE_MS: as 6695e75) / _FAR (dB): a probe that found the other antenna under 0 dB and that far or more below: the next one after probe_far_ms */
    uint32_t next_ms;                     /* (the wait until the next probe) */
    double rise_db;                       /* AA_FUSION_AUTO_RISE (6 dB; 0 off): the antenna in use that far over its figure at the last probe - a probe at once */
    int hold;                             /* AA_FUSION_AUTO_HOLD (default 1; 0: as 4a0d7c4): both antennas -> one only while the better one's figure holds - it falling fade_db or more during the dwell, or the better one changing, starts the dwell again (a fast drop: both fall, one first) */
    double cx0; int cs;                   /* (the dwell's start: the better antenna's figure, which one) */
    uint64_t holds;                       /* (dwells started again) */
    /* state (the reader's) */
    int want, state, ant;                 /* want: the radio policy asked (0 dual, 2 A, 3 B); state 0 dual, 1 one antenna (ant 0 A / 1 B), 2 probing */
    double r[2]; uint32_t rn[2];          /* each antenna's m4 / m2^2, smoothed; units that gave it */
    double pr[2]; uint32_t pn[2];         /* a probe's sums */
    double ref;                           /* the antenna in use: its C/N (dB) at the last probe / the switch */
    int64_t t_state, t_probe, t_cond, t_last; int cond, last_kind, fade;
    uint64_t units, kind_changes, probes, probe_fail, to_single, to_dual, swaps, fade_probes, kinds[3];
    /* The decoder's health (fusion-gain, 2026-12-18). Its figures say nothing of a dual the decoder cannot hold: with a
       strong echo on each antenna (one at -6 dB, 150 ns on) the dual lost its lock 7 - 28 times a second where kind B lost
       it none, both antennas reading 14 - 25 dB (explore/simenv, synthetic). So the decoder's lock losses and re-levels,
       a running count (aa_fusion_auto_health), counted while both antennas are read: h_n of them in a leaky count of time
       constant h_tau_ms -> the better antenna alone (by its figure), held h_hold_ms; then both again as a try, watched
       h_try_ms (half the count leaves it then): failing again doubles the hold (up to h_hold_max_ms). Where the one antenna lost its lock as often (half
       the dual's rate or more), the decoder's trouble is the signal's: both again, and the rule rests h_mute_ms.
       First (hsel, AA_FUSION_AUTO_HSEL default 1) the decoder is asked to take one antenna per block of the dual
       stream (aaf_set_fusion 3: the better chain each ~8 us block, both antennas still read - no radio change) for the
       hold: in the simulator that held the lock under the echoes (break-ups 0 - 1 % where kind B had 0.5 - 36 % and the
       interleaved dual 33 - 62 %) and cost next to nothing without them; only where the decoder fails as often so does
       the rule go on to the better antenna alone (kind 2 / 3) as above. AA_FUSION_AUTO_HSEL=0: straight to one antenna
       (de9c595). AA_FUSION_AUTO_HEALTH=0: as c207236. */
    int health;                           /* AA_FUSION_AUTO_HEALTH (default 1) */
    double h_n, h_tau_ms;                 /* _HEALTH_N (8 events), _HEALTH_TAU_MS (1000) */
    uint32_t h_hold_ms, h_hold_max_ms, h_try_ms, h_mute_ms, h_settle_ms;   /* _HEALTH_HOLD_MS 1000, _HEALTH_HOLD_MAX_MS 16000, _HEALTH_TRY_MS 2000, _HEALTH_MUTE_MS 10000; events in the first h_settle_ms (200) after a move not counted */
    uint64_t hev;                         /* (the decoder's count as last given: written by another thread, read atomically) */
    uint64_t hev_seen; int hev_ok; int64_t t_hs;   /* (the count taken; the last step's time) */
    double hs;                            /* (the leaky count of the dual's events) */
    int hx, hpend; int64_t t_hx, t_try, t_mute, t_move; uint32_t hold_cur; double hs_x, hx_span; uint64_t hx_ev;   /* (on one antenna by the health rule since t_hx; hpend: both not yet tried since an exit (the next move to both is the try, by the figures too); the last try of both; rest until; the last move; the hold now; the dual's count at the exit, the time it was counted; events on one antenna since) */
    uint64_t h_exits, h_tries, h_mutes;   /* (to one antenna by the rule; back to both as a try; rests) */
    int hsel, dsel, hstage, sel_bad;      /* AA_FUSION_AUTO_HSEL; the decoder's per-block selection wanted now; the rule's step (0 none, 1 selection, 2 one antenna); the selection failed too (until a dual holds a try) */
    uint64_t h_sels;                      /* (to the decoder's selection by the rule) */
    /* Through the dips (rule 1, fuseprod 2026-12-20; the reader instance's default since the owner's decision of
       2026-12-20, after the weak-stage fixes: on the unit rule 1 then beat rule 0 in every fade script on both pictures
       (break-ups pastel wrand 2.3 against 5.3 %, walt 0.0 against 1.6; bars 1.6 against 4.5, 0.0 against 0.9;
       explore/weakstage/REPORT.md 6b) but still lost to SELECT on the pastel picture's random fades (2.3 against 1.3 %).
       Before those fixes the dual broke 86 - 89 % of the frames while antenna A was down on a bright picture and rule 0
       was the default; fuseprod/REPORT.md section 5.) The 20 ms rule
       (rule 0, fusion-auto) left both antennas 20 ms after one fell far down and broke the picture 1 - 2 frames each
       time the antenna then in use faded in turn (bench1219, emulated per-antenna fades at a weak signal: break-ups
       wrand 3.1 - 4.9 % against forced dual 1.3 - 2.0 %, walt 1.1 - 1.3 % against 0 %); both antennas read through a
       dip carried the picture (forced dual: 0 % in walt, ~0.6x the noise). So under rule 1 both antennas stay through a
       dip and one alone is taken only for an antenna persistently unusable: far down (in_db, gap_db as above) for
       dip_ms, or for dip_min_ms while the dual itself is failing (dip_ev of the decoder's lock losses + re-levels since
       the dip began). The dip is that antenna's time under in_db: a moment with both down (a fade of the better one) does
       not end it. After such a move the other antenna is probed every fast_ms for fast_for_ms (back quickly when
       it was a long dip after all), then as before. Health / echo exits, the fade probe, the hold: unchanged.
       AA_FUSION_AUTO_RULE=0 (or an AA_FUSION_AUTO_DWELL_MS given without a rule): the 20 ms rule as before. */
    int rule;                             /* AA_FUSION_AUTO_RULE (aa_fusion_auto_init: 0 by default; the reader instance: 1) */
    uint32_t dip_ms, dip_min_ms, dip_ev, fast_ms, fast_for_ms;   /* AA_FUSION_AUTO_DIP_MS 2000, _DIP_MIN_MS 300, _DIP_EV 2, _FAST_MS 100, _FAST_FOR_MS 2000 */
    int64_t dn_t[2]; uint64_t ev_dn[2];   /* (each antenna under in_db since (0: not), by its smoothed figure; the decoder's count then) */
    int64_t t_left; int dead;             /* (the last move to one antenna by rule 1; antennas found persistently unusable, bit 0 A / 1 B, until one reads in_db or more) */
    uint64_t dip_long, dip_fail;          /* (moves to one antenna by rule 1: the dip outlasting dip_ms; the dual failing in it) */
} aa_fusion_auto_t;
void   aa_fusion_auto_init(aa_fusion_auto_t *a);                 /* options from the environment, state anew (rule 0 unless AA_FUSION_AUTO_RULE) */
void   aa_fusion_auto_init_rule(aa_fusion_auto_t *a, int rule);  /* the same with another default rule (AA_FUSION_AUTO_RULE still wins) */
double aa_fusion_cn_db(double r);                                /* m4 / m2^2 -> C/N in dB (constant envelope in Gaussian noise) */
/* one frame's figures: r[0] A, r[1] B where the unit holds that antenna; returns the mask (bit 0 A, bit 1 B), 0 for
   anything but a data frame of kinds 0 - 2; *kind the unit's kind */
int    aa_fusion_mom(const aa_fusion_frame_t *f, double r[2], int *kind);
/* the choice, a unit at a time (t_us: monotonic): returns the policy wanted now (0 / 2 / 3) */
int    aa_fusion_auto_step(aa_fusion_auto_t *a, int kind, const double r[2], int mask, int64_t t_us);
/* the decoder's health events (lock losses + re-levels), a running count: any thread, any time; taken at the next step */
void   aa_fusion_auto_health(aa_fusion_auto_t *a, uint64_t events);
/* the reader's instance: aa_fusion_auto_frame after aa_fusion_frame (parses, measures, steps); _want for the thread
   that sends the policy; _get a copy for the log; _reset at a new stream */
#ifdef AA_FUSION   /* (without it: the do-nothing versions below - the engine's tests that take aa_engine.c in, make apptest) */
void   aa_fusion_auto_frame(const uint8_t *p, size_t len, int64_t t_us);
void   aa_fusion_auto_health_set(uint64_t events);   /* the reader's instance: the decoder's count (the fusion thread's) */
int    aa_fusion_auto_want(void);
int    aa_fusion_auto_dsel(void);      /* the reader's instance: 1 = the decoder to take one antenna per block (aa_fast_set_pair_select) */
void   aa_fusion_auto_get(aa_fusion_auto_t *a);
void   aa_fusion_auto_reset(void);
#endif
/* the choice's moves (to one antenna, to both, swaps; not the probes), for the log: up to 64 kept; returns how many
   were copied after *seen (which it moves on) */
typedef struct { int64_t t_us; int from, to, ant; float cn_a, cn_b; int why; } aa_fusion_auto_ev_t;   /* why: 0 the figures, 1 the health rule (to one antenna), 2 its try of both, 3 its rest, 4 the decoder's selection on (to = 0) */
#ifdef AA_FUSION   /* (without it: the do-nothing versions below) */
int    aa_fusion_auto_events(uint64_t *seen, aa_fusion_auto_ev_t *ev, int max);
#endif

/* Built in with AA_FUSION defined (the application's Makefile does); without it (the engine's other tests) the
   functions below do nothing and the engine never starts the pair stream. */
#ifdef AA_FUSION
#define AA_FUSION_BUILT 1
extern const uint32_t aa_fusion_w20a[AA_FUSION_NTAPS];   /* bandwidth/fir/req/w20a.req: +-9.5 MHz at 20 MS/s */
extern const uint32_t aa_fusion_taps_stock[AA_FUSION_NTAPS];   /* the radio's default taps (read back on the box) */
/* p: the frame from 'AAP1' on (the sample socket's record after its arlink_sock_rec). 0 = a data frame, 1 = an error
   frame, < 0 = not a mode-61 frame or not whole (-1 too short / magic, -2 mode / format, -3 length against k, or
   sources code 3 without the counter-source bit) */
int  aa_fusion_parse(const uint8_t *p, size_t len, aa_fusion_frame_t *f);
void aa_fusion_set_hook(aa_fusion_hook_fn fn, void *user);   /* NULL: frames counted only */
void aa_fusion_frame(const uint8_t *p, size_t len, int64_t t_rd);   /* the reader's: parse, count, hook */
/* each antenna's level from one frame, as the engine's per-antenna sums of modes 53 - 59 have it: |I| + |Q| of every
   16th pair from the 8th (dual units: the low half antenna A, the high half B; units of one antenna: both halves that
   antenna), the count, those at a rail (|I| or |Q| >= 126), added to s / n / k [0] A, [1] B. Error frames, the counter
   source and frames that do not parse add nothing; returns the number of halves counted */
uint32_t aa_fusion_amp(const uint8_t *p, size_t len, uint64_t s[2], uint64_t n[2], uint64_t k[2]);
void aa_fusion_reset(void);                                         /* counters to 0 (a new run) */
void aa_fusion_stats(aa_fusion_stats_t *s);
void aa_fusion_ctl_init(aa_fusion_ctl_t *c, aa_fusion_req_fn req, void *u);   /* options from the environment */
int  aa_fusion_opt_ok(int a);                      /* AA_FUSION_OPT (HCLK op 10 a) as the radio takes it */
int  aa_fusion_radio_start(aa_fusion_ctl_t *c);   /* 0: mode 61 runs; else the step's status, all undone */
int  aa_fusion_radio_renew(aa_fusion_ctl_t *c);   /* 0; -1: the radio has lowered the clock (dead man, a stop) */
int  aa_fusion_radio_policy(aa_fusion_ctl_t *c, int policy);   /* HCLK op 9 now (while streaming too) */
void aa_fusion_radio_stop(aa_fusion_ctl_t *c);    /* everything back as the radio had it; any number of calls */
#else
#define AA_FUSION_BUILT 0
static inline void aa_fusion_set_hook(aa_fusion_hook_fn fn, void *user) { (void)fn; (void)user; }
static inline void aa_fusion_frame(const uint8_t *p, size_t len, int64_t t_rd) { (void)p; (void)len; (void)t_rd; }
static inline uint32_t aa_fusion_amp(const uint8_t *p, size_t len, uint64_t s[2], uint64_t n[2], uint64_t k[2]) { (void)p; (void)len; (void)s; (void)n; (void)k; return 0; }
static inline void aa_fusion_reset(void) {}
static inline void aa_fusion_stats(aa_fusion_stats_t *s) { *s = (aa_fusion_stats_t){0}; }
static inline void aa_fusion_ctl_init(aa_fusion_ctl_t *c, aa_fusion_req_fn req, void *u) { *c = (aa_fusion_ctl_t){0}; c->req = req; c->u = u; c->last_step = "-"; }
static inline int  aa_fusion_radio_start(aa_fusion_ctl_t *c) { (void)c; return -38; }
static inline int  aa_fusion_radio_renew(aa_fusion_ctl_t *c) { (void)c; return 0; }
static inline int  aa_fusion_radio_policy(aa_fusion_ctl_t *c, int policy) { (void)c; (void)policy; return -38; }
static inline void aa_fusion_radio_stop(aa_fusion_ctl_t *c) { (void)c; }
static inline void aa_fusion_auto_frame(const uint8_t *p, size_t len, int64_t t_us) { (void)p; (void)len; (void)t_us; }
static inline void aa_fusion_auto_health_set(uint64_t events) { (void)events; }
static inline int  aa_fusion_auto_want(void) { return -1; }
static inline int  aa_fusion_auto_dsel(void) { return 0; }
static inline void aa_fusion_auto_get(aa_fusion_auto_t *a) { *a = (aa_fusion_auto_t){0}; }
static inline void aa_fusion_auto_reset(void) {}
static inline int  aa_fusion_auto_events(uint64_t *seen, aa_fusion_auto_ev_t *ev, int max) { (void)seen; (void)ev; (void)max; return 0; }
#endif
#endif
