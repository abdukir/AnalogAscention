// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// AnalogAscention engine: the radio link and the demodulator's threads (see aa_engine.h).
// Radio: AR8030 running the analog Open8030 image (firmware/), receive only.
// Pipeline: USB socket frames (I/Q tap samples) -> reader thread (time base, plan) -> demodulator workers ->
//           tracking thread (line / field lock, picture lines) -> the application's callbacks.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/futex.h>
#include <sched.h>
#include <pthread.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include "aa_engine.h"
#include "arlink.h"
#include "arlink_uapi.h"
#include "ardsp.h"
#include "aa_late.h"
#include "aa_latdbg.h"
#include "aa_fast.h"
#include "aa_rxlog.h"
#include "aa_fusion.h"
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define QN 96                      // block slots made (40 until gridw2; the one-channel grid: 80, below); qn of them used: 18 (18 x BLK = ARDSP_RING_AHEAD), rides out ~10 ms hiccups;
                                   // sample path DMA: 40, AA_QN=2 .. 40 (past 18 the ring's room is checked a block: dma_room)
#define BLK 8192                   // grid samples per block (a frame gives ~4600, plus up to ~2000 for a long gap before it)
#define FS_OUT 8.4e6
typedef struct {
    volatile int state;                            // 0 free, 1 planned (waiting for a worker), 2 demodulated
    int n; uint32_t seq; ardsp_v3plan_t pl; uint16_t ln[253 * 16];
    int64_t start;                                 // where the block's samples go in the tracker's ring
    int64_t lt[6];                                 // AA_LATDBG: read, planned, worker start / done (host ns), radio end / start stamps
    int lt_nl, lt_w;                               // (... stream lines, the worker that took it)
    int dma;                                       // the DMA stream's frame (sample path DMA): dpl, dbuf, dtt instead of pl, ln
    ardsp_dplan_t dpl; uint16_t dbuf[4096 + 72]; float dtt[4096 + 72];
} block_t;
static block_t q[QN];
static int qn = 18;
// (sample path DMA, the thread that plans: the end of the ring's reservations, and where each block's begins (also an
// empty block's); the tracker's lead may not pass ARDSP_RING_AHEAD whatever the block count)
static int64_t res_end, res_at[QN];
// frame sequence counters: the reader plans frame head_seq, workers claim job_seq, the tracking thread consumes tail_seq
static volatile uint64_t head_seq, job_seq, tail_seq;
static int dma_room(uint64_t hs, int n) {
    const uint64_t t = __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE);
    return t >= hs || res_end - res_at[t % QN] + n <= ARDSP_RING_AHEAD;
}
static int n_workers = 3;
static volatile int running = 1;                   // (set again by every aa_start, cleared by aa_stop / aa_request_stop)
static pthread_mutex_t req_mu;                     // (radio requests from several threads: defined with poke below)
static volatile int ant_want;                      // (the antenna choice: declared with the others below)
static ardsp_t *dsp;                               // the demodulator of the run: made by aa_start, freed by aa_stop
static int sfd = -1;                               // the sample socket's file (attached by aa_start, closed by aa_stop)
static uint64_t r_frames, r_lost, r_dropped, r_bytes, r_filled, r_gaps, r_gap_us, r_antb;
static uint64_t r_drop_pq;                  // (of r_dropped: at the plan queue, sample path DMA; the rest at the block queue)
// (sample path DMA: frames dropped in the stream's first AA_DMA_WARM_MS (300; 0 = none) are counted as warm-up, apart
// from r_dropped: the queues fill and the AGC settles there, and the drop count then says what the steady state does)
static uint64_t r_warm, warm_frames;
static volatile int last_ant;
static uint64_t r_lines, r_linesb;                  // stream lines and those from chain B (per-line diversity counts lines)
static void aa_eng_field(void *u, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t no);
// The decoder of the DMA stream's mode 59: the lean one (aa_fast.h: about a fifth of the receiver's CPU time, one
// thread; the default since 0.1.0-beta8), or ardsp's wide stage (AA_DECODER=classic, read at aa_start; also where the
// lean one does not start, and in a build without AA_FAST). Frames of other modes go ardsp's way either way.
static int fast_dec;
// Sound on (aa_set_audio): the fast decoder makes its own (aaf.c's block sums into ardsp's sound reader,
// aa_fast_set_audio). AA_FAST_AUDIO=0: as before 2026-12-11, the classic decodes the frames while the sound is on,
// sound and picture, and the fast one waits; the reader makes that change between two frames (fast_byp follows
// fast_byp_want there): the plan starts afresh as on a new stream, and the fast decoder likewise when the frames
// come back to it.
static volatile int fast_byp_want; static volatile int fast_byp; static int fast_audio = 1;
static inline int fast_live(void) { return fast_dec && !fast_byp; }
static void audio_route(void) {
    const int khz = ardsp_audio_khz(), own = fast_dec && fast_audio;
    aa_fast_set_audio(own ? khz : 0); fast_byp_want = !own && khz != 0;
}
// (the hand-over to the classic: what it draws before its lock is not shown - one bright, torn frame on the capture
// card, 2026-12-11; the last picture stays until its lock, 250 ms at most. byp_quiet_until: 0 = off)
static volatile int64_t byp_quiet_until;
static int64_t mono_ns(void);
// (what the engine's hold on the radio takes from the decoder: line timing, the receiver-off holes, the stream's head;
// ardsp's changes of filter and LO waiting for their hole are its own business)
static int eng_line_timing(double *t, double *per, int *field_line, int *pal);
static int eng_hole(float *field_line, int *valid, int *pal, double *pos);
static int eng_rxfilter_pending(void);
static int64_t eng_head(void);
static void eng_stats(ardsp_stats_t *st);

static volatile int fw_level;                      // the radio image's feature level, from the stream frames (byte 27)
static aa_config_t cfg; static aa_sink_t sink;
static void eng_line_cl(void *u, int row, const uint8_t *px, int pal) { if (__atomic_load_n(&byp_quiet_until, __ATOMIC_RELAXED)) return; sink.line(u, row, px, pal); }
static int cpu_cap_pct;                           // aa_set_cpu_capped: how far the CPU clock is capped below its top, %
static int debug_hooks;                            // AA_DEBUG_HOOKS=1: the /tmp files below are looked for (aa_engine.h)

// Wake-on-work (AA_WAKE=1; on by default on the sample path DMA (aa_start), off on the standard path, as measured in
// docs/LATENCY.md "Further reductions"). Without it an idle
// worker polls the queue every 100 us and the tracking thread naps 600 us when its next block is not demodulated
// yet: with a signal that is 0.3 ms of the 2.4 ms from capture to the picture buffer (median; the nap also makes
// blocks pile up, so each then waits for the tracker to finish the ones before it). With it the idle threads sleep
// on a futex and the thread that makes the work wakes exactly one: the reader a worker when it queues a frame, the
// worker that completes the block the tracker waits for the tracker. A wake is a system call only when somebody is
// asleep (the waiter count / flag is looked at first). The order in which blocks are demodulated and consumed is
// the same as without it; only the timing changes (and with it, as always on the live path, the tracker state the
// reader's plan of a frame sees: a little fresher, closer to a replay in strict sequence).
static int wake_on_work;
static volatile uint32_t job_word, trk_word;        // futex words: bumped by the waker
static volatile int job_waiters, trk_waiting;
static long futex_op(volatile uint32_t *a, int op, uint32_t v, const struct timespec *to) { return syscall(SYS_futex, a, op, v, to, NULL, 0); }
// (Both sides follow the same pattern: the sleeper reads the futex word, says it is asleep, looks at its condition
// again and sleeps only if the word has not moved; the waker makes the work visible, bumps the word, looks whether
// anybody sleeps. Everything sequentially consistent, so one of the two always sees the other. The sleeps have a
// 2 ms timeout: the loops still see `running` and do their housekeeping when no frames come.)
// (With the lean decoder nothing is ever queued for them: the workers then look every 200 ms, the tracker, for its
// housekeeping (the stream's watchdog four times a second, the lock once), every 100 ms: at 2 ms the four cost 5 % of a core.)
static const struct timespec wake_to = {0, 2000000}, wake_to_idle_w = {0, 200000000}, wake_to_idle_t = {0, 100000000};
static void work_queued(void) {                     // (reader) a block was queued: one sleeping worker, if any
    if (!wake_on_work) return;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_add_fetch(&job_word, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&job_waiters, __ATOMIC_SEQ_CST) > 0) futex_op(&job_word, FUTEX_WAKE_PRIVATE, 1, NULL);
}
static void wait_for_job(void) {                    // (worker) nothing queued
    const uint32_t w = __atomic_load_n(&job_word, __ATOMIC_SEQ_CST);
    __atomic_add_fetch(&job_waiters, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&job_seq, __ATOMIC_SEQ_CST) >= __atomic_load_n(&head_seq, __ATOMIC_SEQ_CST) && running)
        futex_op(&job_word, FUTEX_WAIT_PRIVATE, w, fast_live() ? &wake_to_idle_w : &wake_to);
    __atomic_sub_fetch(&job_waiters, 1, __ATOMIC_SEQ_CST);
}
static void block_done(uint64_t j) {                // (worker, or the reader for a fill block) block j is in state 2
    if (!wake_on_work) return;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!__atomic_load_n(&trk_waiting, __ATOMIC_SEQ_CST)) return;
    if (j != __atomic_load_n(&tail_seq, __ATOMIC_SEQ_CST)) return;   // the tracker waits for block tail_seq only
    __atomic_add_fetch(&trk_word, 1, __ATOMIC_SEQ_CST);
    futex_op(&trk_word, FUTEX_WAKE_PRIVATE, 1, NULL);
}
static int block_ready(uint64_t t) {
    return t < __atomic_load_n(&head_seq, __ATOMIC_SEQ_CST) && __atomic_load_n(&q[t % QN].state, __ATOMIC_SEQ_CST) == 2;
}
static void wait_for_block(uint64_t t) {            // (tracker) block t is not demodulated yet
    const uint32_t w = __atomic_load_n(&trk_word, __ATOMIC_SEQ_CST);
    __atomic_store_n(&trk_waiting, 1, __ATOMIC_SEQ_CST);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!block_ready(t) && running) futex_op(&trk_word, FUTEX_WAIT_PRIVATE, w, fast_live() ? &wake_to_idle_t : &wake_to);
    __atomic_store_n(&trk_waiting, 0, __ATOMIC_SEQ_CST);
}
// AA_PMQOS=1: hold the CPU latency request at 0 us while the engine runs (/dev/cpu_dma_latency), so that a core
// that falls idle between frames is not put into a deep idle state with a long exit (RK3568: cpu-sleep, about
// 0.1 ms, the device tree's figure, estimated). Off by default; only matters when cores do fall idle (AA_WAKE).
static int pmqos_fd = -1;

static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
// radio stream mode (-m): 27 = line-locked capture with antenna diversity (the default); 17 = frames in bursts of up
// to 8 without line sync, buffers kept in cache, chain A; 5 = one frame per pass of the radio's main loop
static int stream_mode = 27;
// Sample path (aa_config_t.sample_path, AA_SAMPLE_PATH=cpu|dma): CPU = the radio's CPU reads the tap in stream lines
// (the modes above, any radio image); DMA = the radio's DMA reads one chain's tap without pauses (STREAM mode 29, the
// radio image variant 121c035b..., firmware/open8030-analog-dmastream.patch): 16.15 MS/s, frames 'AAD1' of 4032
// samples, demodulated by ardsp's DMA stage 1. The request: mode, tap (chain A 0x0a110e78, B 0x0a110e74), samples per
// frame (0 = 4032); sent again with the other tap, it switches the chain (~816 samples lost); mode 0 stops it.
static int sample_dma;                              // this run's sample path (1 = DMA)
static volatile int dma_chain;                      // the chain the DMA reads now (0 A, 1 B)
static uint64_t d_flagged, d_badw, d_errs, d_switch, d_lost_radio, d_kept, d_reads, d_narrowf;
// The DMA path decodes in real time only with the narrow filter codes (DMA-N: 11.2 MS/s kept, ~8.4 MS/s decoded on the
// box). With the wide code 4 (DMA-W: 16 MS/s, a native-sample decision per read) the box gets ~1.6 MS/s through, drops
// ~80 % of the frames and never holds a lock: the owner's "doesn't sync at all" (2026-12-04, Narrow filter AUTO, which
// keeps the wide filter on a good signal). So on the DMA path the receive filter is narrow (code 3) whatever the Narrow
// filter setting (OFF / AUTO / ALWAYS), the channel search included. AA_DMA_WIDE=1: the setting as on the CPU path (test).
// That was mode 29. The 16 MHz stream (mode 43 below) decodes the wide filter in real time on the timeline (dma_tl4):
// there the Narrow filter setting applies as on the CPU path. dma_wide_ok: AA_DMA_WIDE=0 / 1 over that default.
static int dma_wide_ok;
// The DMA stream's mode. dma_base, the run's: STREAM mode 43 (radio image analogascention-dmawide.img, 3a295a1c...,
// firmware/open8030-analog-dmawide.patch: the 16-bit zero-copy stream of chain A, 16.42 MS/s, AAD1 level 3, with a
// guarded block change and four chain-B probes a block; the wide timeline dma_tl4 and the plan thread are made for
// it). An image without it (the older DMA-stream variant 121c035b..., modes 29 / 31 only) sends no AAD1 frames to
// 43: the run takes 29 then, narrow only, as before. AA_DMA_MODE=29 / 37 / 41 / 43 (test): that mode, no fall-back to
// another one but the CPU path.
// Chain B: the zero-copy modes carry chain A only (B's I/Q is the high half of a 32-bit tap that a 16-bit read cannot
// reach). Antenna B (held) is read in mode 29 of the same image, the 32-bit ring with the tap BB+0xe74, and there with
// the narrow filter (code 3), which the DMA stage decodes on that ring; the wide timeline is for the 16-bit modes only
// (offline, zi29_b4: wide 0 % locked, the old wide stage 79 % without colour). So on a 43 run antenna B = mode 29 +
// narrow (dma_b_narrow), antenna A and AUTO = mode 43 (no per-field switching: each switch would restart the stream and
// change the filter), until the dual-antenna mode 53 (plans/dual-antenna-host.md). On a mode-29 run as before: dmadiv
// switches the tap inside the mode, per field in AUTO.
static int dma_mode = 43, dma_base = 43;
static volatile int dma_b_narrow;                  // (43 run, antenna B: the narrow filter asked for, before / while on B)
static volatile int dma_b_fail;                    // (43 run: the image refused mode 29 with chain B: A only)
static volatile int d53_bn;                        // (mode 53 AUTO: the narrow filter while chain B is in use, below)
static int dma_narrow_only(void) { return sample_dma && (!dma_wide_ok || dma_b_narrow || d53_bn); }
// AA_DMA_MODE=53 (radio image dd3, AAD1 level 5): both chains on one stream, the radio picking each unit's (two units
// a frame) from its probes; the request's n = 4032 | pattern: 0 the radio's choice (antenna AUTO), 4 always A, 5 always
// B (the menu's antenna A / B: no mode 29, no narrow filter). No switching from here (the dmadiv thread only sends a
// changed antenna setting); the units' exact stamps go to the timeline (dma_tl4 / dma_l5.h). Status: chain B share by
// unit time, the radio's switches a second (header 76), its chain levels (74 A / 72 B).
static volatile int dma_pat53;                      // (mode 53: the pattern in the last request)
static ardsp_dmal4_t dma_l4st;                      // (modes 51 / 53: ardsp_dma_l4's state, every frame in order)
static uint64_t d53_units, d53_unitsb, d53_sw, d53_st; static int d53_swlast = -1; static volatile int d53_lv[2];
static volatile uint64_t d53_lsum[2], d53_ln;   // (the radio's A / B levels summed over frames: the B-runaway guard's means)
// (mode 53, antenna AUTO: the wide timeline's plan costs ~4.4x as much a second of chain B as of chain A (x86, the live
// dd8 B recordings: B units carry half the reads, so twice the unit changes and stamps a second, and their reads come in
// irregular groups (11 - 15) that must be searched at every long spacing, where 93 % of A's long spacings need no
// search; dma16 NOTES RESUME 32). The box's plan thread has no room for that: a few % of B share sustained, or a B stint
// of a few ms, overflows the plan queue. The CPU guard no longer forces chain A blindly (2026-12-05 owner test: A
// covered, the guard forced the covered A, the picture went):
// - the CPU guard (AA_D53_GUARD=0: off): plan-queue drops over 5 % of 0.5 s: chain A (pattern 4) for a hold only while
//   the radio's last AUTO levels say A is at least as strong as B; else nothing (B stays, the drops are the cost).
// - the B-runaway guard (below) as before; both holds end when the picture has been gone 1.5 s or the DMA watchdog
//   fires (never held on a dead antenna). In pattern 4 / 5 the radio does not probe: its levels read 0 (status "n/a").
// - "B-narrow" (AA_D53_BN=1; off by default): the NARROW filter (code 3, the narrow layer, no search) while chain B is
//   in over AA_D53_BN_IN % (20) of the units of 25 ms or the plan queue drops; wide again once B was under 3 % for 1 s,
//   after a hold of 1.5 s (doubling within 15 s, up to 12 s). Live 2026-12-05 (RESUME 32) it is no fix: each filter
//   change lost the picture ~1 s, the narrow layer starts afresh at every chain change (no lock with mixed units), and
//   chain B held narrow ran at ~8 plan drops a second.)
static volatile int d53_guard; static uint64_t d53_guards;
// (d53_guard: 1 the CPU guard, 2 the B-runaway guard: both hold chain A (pattern 4) for a while, then AUTO again)
// (AA_D53_TSEQ="s:p,s:p,..." (test only): in AUTO from second s of the run the request's pattern p (4 always A, 5 always
// B, 3 pseudo-random, 0 the radio's choice), as if the radio had chosen so (a cover of one antenna, emulated); the
// guards still take precedence)
static volatile int d53_tpat;
// (d53_guard 3, the watchdog fallback (AA_D53_FB=0: off): in AUTO a DMA watchdog fire (no picture for 0.75 s while the
// stream is read) holds the chain the last second's units mostly were NOT on (pattern 4 or 5: d53_fbpat) for 3 s
// (doubling within 30 s, up to 30 s); a fire while held, or no picture on it for 1.5 s: AUTO again (never held on a dead
// chain); the hold's end: AUTO)
static volatile int d53_fbpat = 4;
static int d53_pat(void) { return ant_want == 1 ? 4 : ant_want == 2 ? 5 : d53_guard == 3 ? d53_fbpat : d53_guard ? 4 : d53_tpat; }
static uint64_t d53_bns;                                // (B-narrow (d53_bn, above dma_narrow_only): the times it went on)
static volatile int d53_pic = 1;                        // (the picture flag, from the tracker's once-a-second check)
static int sweep_ok; static uint64_t dma_wd_n;          // (defined below)
static volatile double d53_lab[2]; static volatile uint64_t d53_lab_f;   // (the radio's AUTO levels A / B, smoothed over ~50 frames; r_frames at the last)
static int d53_lv_ok(void) { return d53_lab_f && r_frames - d53_lab_f < 4000 && d53_lab[0] > 0 && d53_lab[1] > 0; }   // (seen within ~0.5 - 1 s)
// (radio image dd6 and later (dualdma NOTES 11): request bit 3, the A-preferring rule in AUTO: to B only when B is 4 dB
// the stronger, back to A as soon as A is (dd9: while B is clean, once A is 3 dB the stronger). On noise: B 5 % of the
// units and 285 switches a second against 41 % and 1965 without it. On by default since chain B costs the host so much
// more (B-narrow, above): the hysteresis keeps the radio off B where the two are about equal. AA_D53_APREF=0: off
// (2 dB either way). Older images ignore the bit)
// (the tap swap, images g9 / r6 (d53_swap): antenna B costs what A costs, so the default there is the symmetric rule, 2 dB
// either way: 2.2 / 2.7 / 3.8 % outage against 2.5 / 3.1 / 4.2 % A-preferring, radiodiv sim; AA_D53_APREF=1: A-preferring)
static int dma_grid;
static int d53_swap(void);
// (divfinal: mode 59's timeline is the wide filter's (code 4) read grid. With the narrow filter (code 3) on it the picture
// broke up on the box (7.8 MS/s, ~20 template fall-backs and 1 - 2 lock losses a second, session s3), so the Narrow filter
// setting is not taken there: the two antennas are this path's help with a weak signal. AA_DMA_GRIDNARROW=1: as before)
static int dma_trk_force = -1;
static int grid_wide_only(void) { static int e = -1; if (e < 0) e = getenv("AA_DMA_GRIDNARROW") ? atoi(getenv("AA_DMA_GRIDNARROW")) != 0 : 0; return sample_dma && dma_base == 53 && dma_grid == 59 && !e; }
static int d53_apref(void) { const char *e = getenv("AA_D53_APREF"); return e ? atoi(e) != 0 : !d53_swap(); }
// (AA_D53_BV=v, images dd5 and later: request bits [14:12], the B units' DMA variant; 1 = dd3's (level 5, what this host
// reads). Unset: not sent (dd3 takes those bits as the frame size; dd5 / dd6 then default to the same-master variant,
// level 6, which this host does not read))
// (AA_D53_DS=d, image dd7: request bits [23:21], dense stamps every 1000 << (d - 1) radio cycles (frames of level 8);
// AA_D53_DFER=1, dd7: bit 24, the radio compacts no frame while it reads a chain-B unit (unless 4 wait))
// (AA_D53_TRL=1, image dd8: bit 25, each frame also carries the next frame's unit-0 stamp (header byte 25 bit 7): dtl4
// judges the frame's last unit quiet or not as it comes, not only unit 0. Older images refuse the request (dd7) or
// take the bit as something else: unset, not sent)
// (AA_D53_GST=bits, image g9 (gridw2), modes 57 / 59: request bits 26 .. 28. 1 = the one-channel grid's unit stamps: AUTO's
// probe made as the stamp's read just after the unit change (every 8th unit); 2 = a stamp every unit; dma_wide.inc
// dmaw_g4out pins the native count on them. 4 = the units' antennas by the tap swap (BB+0x208 bit 2 swaps the two receive
// chains at the taps, combine 2026-12-06): every unit is 2016 16-bit reads of the one tap, the radio writes the bit at a
// unit change, so antenna B costs what A costs (stamps as 1 with it; aa_stop writes the bit back to 0). g8 and older
// grid images ignore the bits)
// (mode 59, the product's diversity mode: AA_D53_GST unset = 5, the tap swap with the probe stamps; AA_D53_GST=0: none)

static uint32_t d53_ds(void) { const int d = getenv("AA_D53_DS") ? atoi(getenv("AA_D53_DS")) : 0, f = getenv("AA_D53_DFER") ? atoi(getenv("AA_D53_DFER")) : 0, x = getenv("AA_D53_TRL") ? atoi(getenv("AA_D53_TRL")) : 0, g = getenv("AA_D53_GST") ? atoi(getenv("AA_D53_GST")) : dma_grid == 59 ? 5 : 0; return (uint32_t)((d >= 1 && d <= 4 ? d << 21 : 0) | (f == 1 ? 1 << 24 : 0) | (x == 1 ? 1 << 25 : 0) | (g >= 1 && g <= 7 ? g << 26 : 0)); }
static int d53_swap(void) { return (dma_grid == 57 || dma_grid == 59) && (d53_ds() >> 28 & 1u); }
static uint32_t d53_bv(void) { static int v = -2; if (v == -2) v = getenv("AA_D53_BV") ? atoi(getenv("AA_D53_BV")) & 7 : -1; return v < 0 ? 0u : (uint32_t)v << 12; }
// AA_DMA_MODE=55 (radio image g1, sessions/2026-12-05/grid; test): mode 53 on the "handshake grid": the radio's two DMA
// channels, paced by the UART TX request that is always asserted, read the tap in strict turns of four, exactly 24
// cycles a read, chain A and B units alike (B's 32-bit reads too). The engine runs it as mode 53 (dma_base 53: the
// same diversity, guards, patterns), the request goes out as 55; with AA_DMA_RATE the tap's native period is just
// over 24 cycles and the wide stage's grid timeline (dma_wide.inc dmaw_grec) takes A and B units at one cost.
// AA_DMA_TAPS="off:val,off:val,..." (test, hex BB offsets and words): written (RAM, no reply) after every stream request
// and the rate word, the radio's own values read first and written back at the end: a receive filter (block 0x200's
// taps) other than the radio's, for the matched rate (its channel filter is the default rate's, too narrow there).
// "@file": the same pairs from a file (whitespace or commas between them).
static uint32_t dma_taps[2 * 48], dma_taps_old[48]; static int dma_ntaps, dma_taps_have_old;
static int dma_send(int mode, int chain) {
    uint8_t in[12] = {0}; in[0] = (uint8_t)(mode == 53 && dma_grid ? dma_grid : mode);
    const uint32_t tap = chain ? 0x0a110e74u : 0x0a110e78u;
    in[4] = (uint8_t)tap; in[5] = (uint8_t)(tap >> 8); in[6] = (uint8_t)(tap >> 16); in[7] = (uint8_t)(tap >> 24);
    if (mode == 53) {
        const int pat = d53_pat(); const uint32_t n = 4032u | (uint32_t)pat | (pat == 0 && d53_apref() ? 8u : 0u) | d53_bv() | d53_ds();
        in[8] = (uint8_t)n; in[9] = (uint8_t)(n >> 8); in[10] = (uint8_t)(n >> 16); in[11] = (uint8_t)(n >> 24); dma_pat53 = pat;
    }
    uint8_t o[16]; uint32_t got = 0;
    pthread_mutex_lock(&req_mu);
    const int r = arlink_request(0x0c5a0045, in, 12, o, sizeof o, &got, 2000);
    pthread_mutex_unlock(&req_mu);
    return r;
}
// AA_DMA_RATE (test switch, sample path DMA wide on the timeline, modes 37 / 41 / 43, chain A): the radio's receive
// resampler ratio BB+0x20c set so that the tap's native rate is the DMA's own read rate (fwlive, 2026-12-05: at code 4
// the native rate is 200 / (4 (1 + w / 2^29)) MS/s, live and without a glitch). "match": w = 0x4162018f, 16.43 MS/s at
// code 4, almost every native sample read once (1.3 % read twice) where the tap's default 22.4 MS/s leaves 27 % unread;
// the channel filter narrows with it (+-8.85 -> +-6.5 MHz). With AA_BWCODE=3, "match" is 0x10b100c7 (code 3 sped up:
// 200 / (8 (1 + w / 2^29)), +-7.3 MHz). A hex word: that ratio. The demodulator takes the native period (ardsp_set_dma_native,
// dma_wide.inc's own timeline); written once the stream runs and again after each stream request, RAM only; aa_stop
// writes the default back (as does every radio image load). The narrow filter is off with it (its layer is the
// default rate's).
static uint32_t dma_rate_w, dma_rate_old = 0x276db6dcu; static int dma_rate_on;   // (old: the radio's own, read before the first write; 0x276db6dc: code 4's 22.4 MS/s)
static int poke(int flags, int n, const uint32_t *triples, uint32_t *back);
static int peek_word(uint32_t off, uint32_t *v);
static int dma_rate_write(uint32_t w, int reply) {
    const uint32_t t[3] = {0x20c, w, 0xffffffffu}; uint32_t back[1] = {0};
    const int r = poke(reply ? 1 : 2, 1, t, reply ? back : NULL);
    if (reply) fprintf(stderr, "aa: DMA native rate: BB+0x20c <- 0x%08x -> %d, read back 0x%08x\n", w, r, back[0]);
    return r;
}
static int dma_taps_write(int old) {   // (AA_DMA_TAPS, above dma_send: ours, or (old) the radio's own back)
    uint32_t t[3 * 48]; int n = 0;
    for (int i = 0; i < dma_ntaps; i++) { t[3 * n] = dma_taps[2 * i]; t[3 * n + 1] = old ? dma_taps_old[i] : dma_taps[2 * i + 1]; t[3 * n + 2] = 0xffffffffu; n++; }
    return n ? poke(2, n, t, NULL) : 0;
}
static void dma_taps_init(void) {
    dma_ntaps = 0; dma_taps_have_old = 0;
    const char *e = getenv("AA_DMA_TAPS"); if (!e || !*e) return;
    char buf[4096]; const char *src = e;
    if (*e == '@') { FILE *f = fopen(e + 1, "r"); size_t m = f ? fread(buf, 1, sizeof buf - 1, f) : 0; if (f) fclose(f); buf[m] = 0; src = buf; }
    for (const char *c = src; *c && dma_ntaps < 48;) {
        char *x; const unsigned long o = strtoul(c, &x, 16); if (x == c || *x != ':') { c++; continue; }
        const char *y = x + 1; char *z; const unsigned long v = strtoul(y, &z, 16); if (z == y) break;
        dma_taps[2 * dma_ntaps] = (uint32_t)o & 0xfffcu; dma_taps[2 * dma_ntaps + 1] = (uint32_t)v; dma_ntaps++; c = z;
    }
    int ok = 1; for (int i = 0; i < dma_ntaps; i++) if (peek_word(dma_taps[2 * i], &dma_taps_old[i])) ok = 0;
    if (!ok) { fprintf(stderr, "aa: AA_DMA_TAPS: the radio's own words not read: not taken\n"); dma_ntaps = 0; return; }
    dma_taps_have_old = 1;
    fprintf(stderr, "aa: AA_DMA_TAPS: %d words from BB+0x%03x (radio's 0x%08x -> 0x%08x ...)\n", dma_ntaps, dma_ntaps ? dma_taps[0] : 0, dma_ntaps ? dma_taps_old[0] : 0, dma_ntaps ? dma_taps[1] : 0);
}
// The two-antenna pair stream (test setting AA_FUSION_STREAM=1 with the DMA sample path; radio image
// analogascention-dmafuse.img, firmware/dmafuse; engine/aa_fusion.h): STREAM mode 61 with the bus clock at 300 MHz (the
// receiver's own rate word and taps; AA_FUSION_RATE=1 / AA_FUSION_TAPS=1: 0x30000000, 20.0 MS/s, and w20a), all set by
// aa_fusion_radio_start and put back by aa_fusion_radio_stop. Its frames ('AAP1') go to aa_fusion_frame (counted, then the hook aa_fusion_set_hook: the
// pair decoder's meeting point; without one nothing is shown). The fusion thread renews the clock's dead man every
// second, restarts the stream when the radio has lowered the clock (its dead man, an error stop), sends the antenna
// setting as the source policy (A / B held: one antenna on both channels; AUTO: AA_FUSION_POLICY, default dual; sel: the
// radio puts the stronger antenna on both channels per unit, AA_FUSION_SEL_HYS / _DWELL / AA_FUSION_AVG) and
// logs the stream. A start the radio refuses (another image, a clock not at stock): mode 59 as without the setting.
static uint64_t fus_pushed, fus_dropped;   // (fusion_to_fast: frames into the fast decoder's queue, dropped there)
// The radio's options (HCLK op 10, sent at every start): AA_FUSION_OPT (bits: 1 no chained units, 2 the counter
// source for the bench, 4 / 8 channel 0 / 1 priority, 16 no link check; [15:8] chain length), AA_FUSION_N0 / _N1
// (stamp reads 1 .. 3).
static int fusion_on, fus_auto; static aa_fusion_ctl_t fus; static pthread_mutex_t fus_mu = PTHREAD_MUTEX_INITIALIZER;
static int fus_req(void *u, uint32_t id, const void *in, uint32_t inlen, void *out, uint32_t cap, uint32_t *got) {
    (void)u; pthread_mutex_lock(&req_mu);
    const int r = arlink_request(id, in, inlen, out, cap, got, 2000);
    pthread_mutex_unlock(&req_mu);
    return r;
}
static int fusion_request(void) {
    pthread_mutex_lock(&fus_mu);
    const int r = aa_fusion_radio_start(&fus);
    fprintf(stderr, "aa: pair stream (STREAM mode 61, hclk %s, rate word %s, taps %s, policy %d) -> %d%s%s\n", fus.hclk ? "300" : "stock",
            fus.rate ? "0x30000000" : "as it is", fus.taps ? "w20a" : "as they are", fus.policy, r, r ? " at " : "", r && fus.last_step ? fus.last_step : "");
    pthread_mutex_unlock(&fus_mu);
    if (!r) { dma_mode = AA_FUSION_MODE; dma_chain = 0; }
    return r;
}
static void fusion_stop(void) {
    pthread_mutex_lock(&fus_mu);
    aa_fusion_radio_stop(&fus);
    fprintf(stderr, "aa: pair stream stopped: STREAM 0, hclk back (0x%08x), rate word 0x%08x and the radio's taps back%s\n", fus.hclk_reply[0], fus.rate_old,
            fus.rate_set || fus.taps_set ? " (NOT all written back)" : "");
    pthread_mutex_unlock(&fus_mu);
}
static void pin(int core);
static void *fusionctl(void *arg) {
    (void)arg; pin(3);
    const int pol0 = fus.policy; int pol_sent = fus.policy; double t_renew = now_s(), t_log = t_renew, t_rs = 0, back = 1, t_ok = t_renew;
    aa_fusion_stats_t s0; aa_fusion_stats(&s0);
    aa_fusion_auto_t au0; aa_fusion_auto_get(&au0);
    uint64_t ap_n = 0, ap_fail = 0, ev_seen = 0; double ap_sum = 0, ap_max = 0;   // (the automatic choice's requests: count, refused, time taken; its moves logged)
    while (running) {
        // (the automatic choice - fusion-auto, aa_fusion.h - is asked every 2 ms, its policy sent at once: a request
        // takes ~1 - 3 ms; the reader decides per unit and never waits for the radio)
        usleep(fus_auto ? 2000 : 20000);
        const double now = now_s();
        {   // (the menu's antenna: A / B held = that antenna on both channels; AUTO = AA_FUSION_POLICY's, default dual - or,
            // with the automatic choice on, the one it asks for now)
            const int aw = ant_want, aww = fus_auto && !aw ? aa_fusion_auto_want() : -1, pol = aw == 1 ? 2 : aw == 2 ? 3 : aww >= 0 ? aww : pol0;
            if (pol != pol_sent) {
                const double tq = now_s();
                pthread_mutex_lock(&fus_mu); const int r = aa_fusion_radio_policy(&fus, pol); pthread_mutex_unlock(&fus_mu);
                if (aww >= 0) { const double q = now_s() - tq; ap_n++; ap_sum += q; if (q > ap_max) ap_max = q; if (r) ap_fail++; }
                else fprintf(stderr, "aa: pair stream: source policy %d (%s) -> %d\n", pol, pol == 0 ? "both antennas" : pol == 1 ? "the radio's choice per unit" : pol == 2 ? "antenna A on both channels" : pol == 3 ? "antenna B on both channels" : "the stronger antenna per unit (sel)", r);
                if (!r) pol_sent = pol;
            }
        }
        if (fus_auto) {   // (the choice's moves as they happen: the reader's time, monotonic us)
            aa_fusion_auto_health_set(aa_fast_health());              // (the decoder's lock losses + re-levels for the choice's health rule: two loads)
            aa_fast_set_pair_select(!ant_want && aa_fusion_auto_dsel());   // (its first answer: the decoder's per-block selection; never with the menu's antenna held)
            aa_fusion_auto_ev_t ev[8]; const int n = aa_fusion_auto_events(&ev_seen, ev, 8);
            for (int i = 0; i < n; i++) fprintf(stderr, "aa: pair auto: at %.3f s %s -> %s (C/N A %.1f B %.1f dB)%s\n", ev[i].t_us / 1e6, ev[i].from == 0 ? "both antennas" : "one antenna",
                                                ev[i].to == 0 ? "both antennas" : ev[i].ant ? "antenna B" : "antenna A", ev[i].cn_a, ev[i].cn_b,
                                                ev[i].why == 1 ? " - the decoder losing its lock on both" : ev[i].why == 2 ? " - both again, a try" : ev[i].why == 3 ? " - both again: one antenna no better, the health rule rests" : ev[i].why == 4 ? " - the decoder losing its lock: one antenna per block" : "");
        }
        if (now - t_renew >= 1.0) {                                   // (the clock's dead man: renewed every second)
            t_renew = now;
            pthread_mutex_lock(&fus_mu); const int r = aa_fusion_radio_renew(&fus); const uint32_t code = fus.hclk_reply[11]; pthread_mutex_unlock(&fus_mu);
            if (r == -1 && running && now - t_rs >= back) {           // (the radio lowered it: its dead man, or mode 61 stopped)
                fprintf(stderr, "aa: pair stream: the radio has lowered the bus clock (mode 61's last stop code %u): the stream asked for again\n", code);
                t_rs = now; back = back * 2 > 10 ? 10 : back * 2;
                (void)fusion_request();
            } else if (r && r != -1) fprintf(stderr, "aa: pair stream: dead-man renewal -> %d\n", r);
            if (now - t_rs > 30) back = 1;
        }
        if (now - t_log >= 5.0) {
            aa_fusion_stats_t s; aa_fusion_stats(&s); const double dt = now - t_log; t_log = now;
            const uint64_t df = s.frames - s0.frames, dp = s.pairs - s0.pairs;
            fprintf(stderr, "aa: pair stream: %.0f frames/s, %.3f M pairs/s, %.2f MB/s, P %.3f cycles, rate word 0x%08x; units dual %llu / A %llu / B %llu / counter %llu (%llu probe tails, %llu chained in; channel order sure / likely / none %llu / %llu / %llu), levels A %u B %u, antenna switches %llu, units chosen from the unit before %llu; seq gaps %llu, unit gaps %llu, restarts %llu, broken %llu, bad %llu, error frames %llu (last code %u); %s\n",
                    df / dt, dp / dt / 1e6, (double)dp * 4.0 / dt / 1e6, s.p256 / 256.0, s.rate_word,
                    (unsigned long long)(s.kind[0] - s0.kind[0]), (unsigned long long)(s.kind[1] - s0.kind[1]), (unsigned long long)(s.kind[2] - s0.kind[2]), (unsigned long long)(s.kind[3] - s0.kind[3]), (unsigned long long)(s.tails - s0.tails), (unsigned long long)(s.chained - s0.chained), (unsigned long long)(s.order_conf[2] - s0.order_conf[2]), (unsigned long long)(s.order_conf[1] - s0.order_conf[1]), (unsigned long long)(s.order_conf[0] - s0.order_conf[0]), s.level_a, s.level_b, (unsigned long long)(s.switches - s0.switches), (unsigned long long)(s.near - s0.near),
                    (unsigned long long)s.seq_gaps, (unsigned long long)s.unit_gaps, (unsigned long long)s.restarts, (unsigned long long)s.broken, (unsigned long long)s.bad, (unsigned long long)s.errors, s.last_error,
                    s.hooked ? "frames to the pair decoder" : "no pair decoder hooked: no picture (counted only)");
            if (s.hooked && fast_dec) {                                  // (the pair decoder: its CPU a frame - one unit, about 204 us of signal at hclk 300)
                aa_fast_info_t fi; aa_fast_info(&fi); const double fus_us = df ? dt * 1e6 / (double)df : 0;
                fprintf(stderr, "aa: pair decoder: %llu frames taken, %llu dropped at its queue (%llu all told); %.1f us CPU a frame of %.1f us (%.0f %% of a core); read -> decoded %.0f us (most %.0f, p99 %.0f; since the start mean %.0f p99 %.0f most %.0f); C/N %.1f dB; governor: %llu units as one chain (%llu weak class), asked %llu queue / %llu budget, %llu frames skipped to catch up, load %.0f %%; fields %llu, without lock %llu, lock losses %llu\n",
                        (unsigned long long)fus_pushed, (unsigned long long)fus_dropped, (unsigned long long)fi.dropped, fi.cpu_us, fus_us, fus_us > 0 ? 100.0 * fi.cpu_us / fus_us : 0.0, fi.lat_us, fi.lat_max_us, fi.lat_p99_us, fi.lat_all_us, fi.lat_all_p99_us, fi.lat_all_max_us, fi.cn_a,
                        (unsigned long long)fi.gov_cheap, (unsigned long long)fi.gov_weak, (unsigned long long)fi.gov_queue, (unsigned long long)fi.gov_budget, (unsigned long long)fi.skipped, 100 * fi.load, (unsigned long long)fi.fields, (unsigned long long)fi.nosig_fields, (unsigned long long)fi.lock_losses);
                fprintf(stderr, "aa: pair levels: the check's looks off the signal's top %llu, window moves held for one %llu, windows put back to their start %llu (by the check, the lock ended %llu)\n",
                        (unsigned long long)fi.tc_wrong, (unsigned long long)fi.tc_held, (unsigned long long)fi.tw_rec, (unsigned long long)fi.tw_top);
                if (fi.e2e_us > 0)                                       // (the pipeline: the whole way to the slots, and the stages after the first)
                    fprintf(stderr, "aa: pair pipeline: read -> slots done %.0f us (last window mean %.0f, p99 %.0f; since the start mean %.0f, most %.0f); second stage %.1f us a unit (p99 %.0f, most %.0f); middle stage %s %.1f us a unit (p99 %.0f, most %.0f), %llu units; waits: the first stage on the middle %llu, the stage before the second on it %llu\n",
                            fi.e2e_wus, fi.e2e_wus, fi.e2e_p99_us, fi.e2e_us, fi.e2e_max_us, fi.back_us, fi.back_p99_us, fi.back_max_us, fi.mid_on ? "on" : "off", fi.mid_us, fi.mid_p99_us, fi.mid_max_us,
                            (unsigned long long)fi.mid_units, (unsigned long long)fi.mid_waits, (unsigned long long)fi.pipe_waits);
            }
            { char sl[2048]; if (fast_dec && aa_fast_stage_line(sl, sizeof sl)) fprintf(stderr, "aa: pair stages (AA_PAIR_STAGES): %s\n", sl); }
            if (fus_auto) {   // (the automatic choice over the last 5 s: units per kind, kind changes, its moves, each antenna's C/N)
                aa_fusion_auto_t a; aa_fusion_auto_get(&a);
                const uint64_t ku = a.units - au0.units;
                fprintf(stderr, "aa: pair auto: %s, C/N A %.1f B %.1f dB (M2M4); units dual %.1f %% / A %.1f %% / B %.1f %% of %llu, kind changes %llu; probes %llu (%llu at a fade, %llu without dual units), to one antenna %llu, to both %llu, swaps %llu; requests %llu (%llu refused), %.2f ms mean, %.2f most; dwells started again %llu; health: %s, left both %llu (per-block selection %llu, now %d), tries %llu, rests %llu, hold %u ms, count %.1f\n",
                        a.state == 0 ? "both antennas" : a.state == 2 ? "probing" : a.ant ? "antenna B" : "antenna A", aa_fusion_cn_db(a.r[0]), aa_fusion_cn_db(a.r[1]),
                        ku ? 100.0 * (double)(a.kinds[0] - au0.kinds[0]) / (double)ku : 0.0, ku ? 100.0 * (double)(a.kinds[1] - au0.kinds[1]) / (double)ku : 0.0, ku ? 100.0 * (double)(a.kinds[2] - au0.kinds[2]) / (double)ku : 0.0, (unsigned long long)ku,
                        (unsigned long long)(a.kind_changes - au0.kind_changes), (unsigned long long)(a.probes - au0.probes), (unsigned long long)(a.fade_probes - au0.fade_probes), (unsigned long long)(a.probe_fail - au0.probe_fail),
                        (unsigned long long)(a.to_single - au0.to_single), (unsigned long long)(a.to_dual - au0.to_dual), (unsigned long long)(a.swaps - au0.swaps),
                        (unsigned long long)ap_n, (unsigned long long)ap_fail, ap_n ? 1e3 * ap_sum / (double)ap_n : 0.0, 1e3 * ap_max, (unsigned long long)(a.holds - au0.holds),
                        a.health ? "on" : "off", (unsigned long long)(a.h_exits - au0.h_exits), (unsigned long long)(a.h_sels - au0.h_sels), a.dsel, (unsigned long long)(a.h_tries - au0.h_tries), (unsigned long long)(a.h_mutes - au0.h_mutes), a.hold_cur, a.hs);
                if (a.rule == 1)   // (rule 1, through the dips: its moves to one antenna over the last 5 s, and the antennas found unusable)
                    fprintf(stderr, "aa: pair auto: rule 1 (through the dips): to one antenna after a dip of %u ms %llu, the dual failing in a dip %llu; unusable now: %s\n", a.dip_ms,
                            (unsigned long long)(a.dip_long - au0.dip_long), (unsigned long long)(a.dip_fail - au0.dip_fail), a.dead == 3 ? "A and B" : a.dead == 1 ? "A" : a.dead == 2 ? "B" : "none");
                au0 = a; ap_n = ap_fail = 0; ap_sum = ap_max = 0;
            }
            s0 = s;
            if (df) t_ok = now; else if (now - t_ok > 5) fprintf(stderr, "aa: pair stream: no frames for %.0f s\n", now - t_ok);
        }
    }
    return NULL;
}
static int dma_request(int chain) {
    if (fusion_on) return fusion_request();
    if (dma_base == 53) chain = 0;                                    // (mode 53: the radio picks the chain; tap A in the request)
    const int mode = dma_base == 29 || chain ? 29 : dma_base;          // (chain B: mode 29 of the same image, above)
    const int r = dma_send(mode, chain);
    if (!r && dma_rate_on && !chain) dma_rate_write(dma_rate_w, 0);   // (AA_DMA_RATE: again after each request)
    if (!r && dma_ntaps) dma_taps_write(0);                           // (AA_DMA_TAPS: the same)
    if (!r) { dma_mode = mode; dma_chain = chain; }
    else if (mode != dma_mode && running) {                            // (a mode the image refused: the stream as it was)
        const int r2 = dma_send(dma_mode, dma_chain);
        fprintf(stderr, "aa: DMA STREAM mode %d chain %c -> %d: back to mode %d chain %c -> %d\n", mode, chain ? 'B' : 'A', r, dma_mode, dma_chain ? 'B' : 'A', r2);
    }
    return r;
}
static int stream(int on) {
    if (sample_dma && fusion_on && !on) { fusion_stop(); return 0; }
    if (sample_dma && on) return dma_request(dma_chain);
    uint8_t in[12] = {0}; in[0] = on ? stream_mode : 0;
    uint8_t o[16]; uint32_t got = 0;
    return arlink_request(0x0c5a0045, in, 12, o, sizeof o, &got, 2000);
}

static void pin(int core) {
    long nc = sysconf(_SC_NPROCESSORS_ONLN);
    if (nc < 2 || getenv("ANALOGRX_NOPIN")) return;
    cpu_set_t set; CPU_ZERO(&set); CPU_SET((unsigned)(core % nc), &set);
    pthread_setaffinity_np(pthread_self(), sizeof set, &set);
}
// the same on the cores named by the digits of cs ("01": cores 0 and 1); 0 = done, -1 = none named (nothing changed)
static int pin_list(const char *cs) {
    long nc = sysconf(_SC_NPROCESSORS_ONLN);
    if (nc < 2 || getenv("ANALOGRX_NOPIN")) return 0;
    cpu_set_t set; CPU_ZERO(&set); int n = 0;
    for (const char *c = cs; *c && *c != ','; c++) if (*c >= '0' && *c - '0' < nc) { CPU_SET((unsigned)(*c - '0'), &set); n++; }
    if (!n) return -1;
    pthread_setaffinity_np(pthread_self(), sizeof set, &set);
    return 0;
}
// Real-time priority for the threads that must not wait (USB reader, display flips): they share core 3 with the
// third demod worker, which then simply gets what is left of that core.
static void rt_prio(int prio) {
    struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = prio;
    if (getenv("ANALOGRX_NORT") || pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp)) return;
}
// USB reader thread: read a frame, copy its lines into the next block and plan it (time base, level statistics)
static FILE *volatile rec_f; static volatile int rec_left;   // raw recording: file, frames to go
// Diagnostic capture into memory (aa_diag_start(), the menu's SYSTEM > Diagnostic capture): the same records as the
// "rec" hook, appended by this thread to a buffer touched beforehand (no page faults, no file I/O on the stream's
// path). diag_state: 0 none, 1 capturing, 2 complete. diag_m guards the buffer against a release while a frame is
// being copied (taken here only while a capture is on).
static pthread_mutex_t diag_m = PTHREAD_MUTEX_INITIALIZER;
static uint8_t *diag_buf; static size_t diag_cap, diag_len; static volatile int diag_state, diag_left;
static double diag_t0, diag_t1;
// one raw-recording record header (rxfile's format): "AAR3", sequence, lines, end and start stamps, header word 5,
// stream mode | burst index << 8 | receive chain << 16, header word 7
static void rec_header(uint32_t hdr[8], const uint8_t *p, uint32_t seq, uint32_t nl) {
    hdr[0] = 0x33524141u; hdr[1] = seq; hdr[2] = nl; hdr[3] = le32(p + 12); hdr[4] = le32(p + 16); hdr[5] = le32(p + 20);
    const int plm_ = (p[26] & 2) ? 4 | p[40] << 8 : 0;   // (per-line diversity's chains, byte 40: flag bit 18 and byte 3 of word 6)
    hdr[6] = p[24] | (uint32_t)p[25] << 8 | (uint32_t)(p[26] | (plm_ & 4)) << 16 | (uint32_t)(plm_ >> 8) << 24; hdr[7] = le32(p + 28);
    // Word 7 carries the radio's antenna probe (since 0.1.0-beta4; AA_REC_PROBE=0: the frame's entry delay as before):
    // chain A's sum in the low half and chain B's in the high half, |I| + |Q| of 4 reads of each (per-line diversity: 2
    // reads, doubled) taken in a line pause of the frame before; stream header bytes 36..39. For the fades and the
    // diversity decision offline (tools/probe_stats.py).
    static int probe = -1;
    if (probe < 0) probe = !getenv("AA_REC_PROBE") || atoi(getenv("AA_REC_PROBE")) != 0;
    if (probe) hdr[7] = le32(p + 36);
}
static void diag_frame(const uint8_t *p, uint32_t seq, uint32_t nl) {
    pthread_mutex_lock(&diag_m);
    if (diag_state == 1 && diag_buf) {
        const size_t need = 32 + 32 * (size_t)nl;
        if (diag_len + need <= diag_cap) {
            uint32_t hdr[8]; rec_header(hdr, p, seq, nl);
            memcpy(diag_buf + diag_len, hdr, 32); memcpy(diag_buf + diag_len + 32, p + 46, 32 * (size_t)nl);
            diag_len += need;
        }
        if (--diag_left <= 0 || diag_len + 32 + 32 * 253 > diag_cap) { diag_t1 = now_s(); __atomic_store_n(&diag_state, 2, __ATOMIC_RELEASE); }
    }
    pthread_mutex_unlock(&diag_m);
}
// Sample path DMA: the capture holds the "rec" hook's DMA records ('AADR', length, receive time in ns, the AAD1 frame as
// the radio sent it; rxfile replays them). A frame is 4032 reads (0.25 ms, ~8.2 kB): the default 2600 frames are 0.65 s
// of the stream (~21 MB, ~33 MB/s copied on the reader). DIAG_DMA_REC: the room one record may take.
#define DIAG_DMA_REC (16 + 78 + 2 * 4096 + 32)
static void diag_frame_dma(const uint8_t *p, size_t len) {
    pthread_mutex_lock(&diag_m);
    if (diag_state == 1 && diag_buf) {
        if (len + 16 <= DIAG_DMA_REC && diag_len + 16 + len <= diag_cap) {
            const uint32_t rh[2] = {0x52444141u, (uint32_t)len}; const uint64_t ns = (uint64_t)(now_s() * 1e9);
            memcpy(diag_buf + diag_len, rh, 8); memcpy(diag_buf + diag_len + 8, &ns, 8); memcpy(diag_buf + diag_len + 16, p, len);
            diag_len += 16 + len;
        }
        if (--diag_left <= 0 || diag_len + DIAG_DMA_REC > diag_cap) { diag_t1 = now_s(); __atomic_store_n(&diag_state, 2, __ATOMIC_RELEASE); }
    }
    pthread_mutex_unlock(&diag_m);
}
// ---- diversity on the DMA stream (sample path DMA, antenna AUTO) ------------------------------------------------
// The DMA reads one chain at a time, and a switch loses ~816 samples (51 us, 0.8 line): the CPU path's per-line choice
// cannot be made here. Per field instead, switch and examine: each field the active chain's level (|I| + |Q| at the
// tap, over the last ~4 ms of frames) is compared with the other chain's when last seen. The switch is made when the
// active one is 3 dB under that (seen within 0.5 s), or as a probe when the active one has faded 4 dB under its own
// level of 0.25 s before and the other was not seen for 0.5 s, or every 2 s (a probe that finds the other chain worse
// switches back the next field). At most one switch a field, two fields at least on a chain, each timed into the
// vertical blanking (field line 11) from the tracker's line timing and the radio clock against the host's; where a
// switch landed is measured from the frame that reports it (flag 8), and the request's lead follows it. Model and
// numbers: sessions/2026-12-04/dmaengine/NOTES.md (per-field DMA against per-line CPU in fading).
static volatile float dv_amp[2]; static volatile double dv_seen[2]; static volatile int dv_active = -1;
static double dv_pa, dv_pb; static uint32_t dv_pn;     // (mode 43: the header's chain A / B power sums, for the status line)
static volatile int64_t dv_off; static volatile int dv_have_off;      // host ns x 0.4 - radio cycles (lower envelope)
static volatile uint64_t dv_mc_hi; static volatile uint32_t dv_mc_last; static volatile int64_t dv_sw_land; static volatile int dv_sw_new;
static uint64_t dv_switches, dv_probes, dv_backs; static double dv_lead_us = 400, dv_land_err;
static void dmadiv_frame(int chain, float amp, uint32_t mc, int64_t host_ns) {
    if (mc < dv_mc_last) dv_mc_hi += 1ull << 32;
    dv_mc_last = mc;
    const int64_t m = (int64_t)(dv_mc_hi | mc), off = (int64_t)((double)host_ns * 0.4) - m;
    if (!dv_have_off || off < dv_off + 400) { dv_off = off < dv_off || !dv_have_off ? off : dv_off; dv_have_off = 1; }
    else dv_off += 400;                                              // (1 us a frame: the envelope comes back up)
    if (chain != dv_active) { dv_active = chain; dv_amp[chain] = amp; }
    else dv_amp[chain] += 0.06f * (amp - dv_amp[chain]);
    dv_seen[chain] = now_s();
}
static int dma_mode_shown(void); static const char *dma_ant_shown(void);
static void dmadiv_held(double *t_sw);                 // (a 43 run: antenna A / B held, AUTO = A; with the receive filter)
// ---- radiodiv (image r6 = g9 + the line-timed antenna change; AA_RDIV=1, swap mode AA_D53_GST bit 2): the tracker's
// line timing goes to the radio 10 times a second (LSYNC 0x0c5a004b {t, period, frac, opt}); the radio then issues its
// BB+0x208 write at t + k lines, so the antenna change (1.8 us after the write at code 4) falls in the sync tip, not in
// the picture. t = the tracked line start + AA_RDIV_AT us (default +0.4: the change at ~+2.3 us, mid tip), moved from
// the wide timeline's axis to the radio's clock by ardsp_rdiv_off (the unit stamps). AA_RDIV_PE=1: the radio probes the
// other antenna at every unit (g9: every 8th). No LSYNC (AA_RDIV unset): g9's behaviour.
// divfinal: on by default in the tap-swap mode (AA_RDIV=0: g9's own timing), probes at every unit by default (AA_RDIV_PE=0:
// every 8th). The timing is withdrawn (a message with period 0: the radio changes at the unit change again, g9's way)
// when the tracker has given none for 0.3 s (lock lost, no signal, the stream stalled) or the clock offset is being
// measured again; while there is none, that message is repeated twice a second so that the radio keeps the every-unit
// probes after a stream request (which resets them). The radio extrapolates the last timing on a 32-bit cycle count:
// 5.4 s after the last message its "next line" would be seconds away and image r6 would wait for it with interrupts
// masked, hence the withdrawal.
static int rdiv_mode(void) { const char *e = getenv("AA_RDIV"); return e ? atoi(e) != 0 : 1; }
static volatile int rdiv_live; static uint64_t rdiv_sent, rdiv_wdrawn, rdiv_refused;
// (flight safety: the radio waits in its main loop - USB, the stream, everything - until the line time it was sent, on a
// 32-bit cycle count: a time ahead by E holds it for E, up to 5.4 s, once per message while a change is pending; images
// r6 / r7 do not check it. So a time is only sent when it lies between 2 s before and 0.25 ms after the radio clock of
// the last stream frame (a tracked line start is always before that: its samples have come in); else the timing is
// withdrawn. The reader keeps that clock: rd_mc, rd_mc_ok.)
static volatile uint32_t rd_mc; static volatile int rd_mc_ok;
static void rdiv_tick(void) {
    static double t_last, t_log, t_fresh, at_us = 1e9; static int last_n, pe = -1, use_off, pl, hy; static uint32_t opt;
    if (!rdiv_mode() || !d53_swap()) return;
    if (at_us > 1e8) { at_us = getenv("AA_RDIV_AT") ? atof(getenv("AA_RDIV_AT")) : 0.4; pe = getenv("AA_RDIV_PE") ? atoi(getenv("AA_RDIV_PE")) != 0 : 1; use_off = !getenv("AA_RDIV_OFF") || atoi(getenv("AA_RDIV_OFF")) != 0;
        // (image r7: AA_RDIV_PL=0: no decision before every line target (r6's one a unit); AA_RDIV_HY=p: the symmetric rule
        // changes when the other antenna reads over (100 + p) % of the one in use, 1 .. 255 (unset: 41 = 1.5 dB; 0: the image's own 58 = 2 dB; divfinal sim: 2.3 / 2.6 / 3.5 % outage at 1.5 dB, 2.4 / 2.7 / 3.7 at 2).
        // Word 3 bits 10 / 11 and 16 .. 23; image r6 ignores them)
        pl = getenv("AA_RDIV_PL") ? atoi(getenv("AA_RDIV_PL")) != 0 : 1; hy = getenv("AA_RDIV_HY") ? atoi(getenv("AA_RDIV_HY")) & 255 : 41;
        opt = 4u | (pe ? 0x100u : 0x200u) | (pl ? 0x400u : 0x800u) | (uint32_t)hy << 16; }
    if (debug_hooks && rd_mc_ok) {   // (hook "lsbad": MS, one line time that many ms ahead of the radio's clock, or time 0 for MS < 0: the radio image's fence, r8)
        FILE *f = fopen(AA_HOOK "lsbad", "r");
        if (f) { int ms = 0; const int ok = fscanf(f, "%d", &ms) == 1; fclose(f); unlink(AA_HOOK "lsbad");
                 if (ok && ms != 0 && ms < 2000) { uint32_t w[4] = {ms > 0 ? rd_mc + (uint32_t)ms * 400000u : 0u, 25422u, 0, opt};   /* (negative: time 0, a garbage value) */ pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w, 16); pthread_mutex_unlock(&req_mu); fprintf(stderr, "rdiv | test: a line time %d ms ahead of the radio's clock sent (hook) at %.3f\n", ms, now_s()); } }
    }
    const double now = now_s(); if (now - t_last < 0.1) return;
    double t, per; int fl, pal; const int n = eng_line_timing(&t, &per, &fl, &pal);
    extern double ardsp_rdiv_off; extern unsigned long ardsp_rdiv_offn; extern int ardsp_rdiv_offj;
    const int fresh = n && n != last_n && per >= 20000 && per <= 32000 && (!use_off || (ardsp_rdiv_offn >= 16 && !ardsp_rdiv_offj));   // (not before the clocks' offset is known)
    const double off = use_off ? ardsp_rdiv_off : 0.0;
    if (fresh) {
        last_n = n; t_last = t_fresh = now;
        const double tl = t + off + at_us * 400.0;
        const uint32_t t32 = tl >= 0 && tl < 1.8e19 ? (uint32_t)(uint64_t)llround(tl) : 0u;
        const int32_t ahead = (int32_t)(t32 - rd_mc);                // (cycles past the last frame's radio clock)
        if (!rd_mc_ok || tl < 0 || tl >= 1.8e19 || ahead > 100000 || ahead < -800000000) {
            if (rdiv_refused++ % 50 == 0) fprintf(stderr, "rdiv | line time not sent: %+.3f ms from the radio's clock (%llu times): timing withdrawn\n", ahead / 400000.0, (unsigned long long)rdiv_refused);
            last_n = n; t_last = now;
            uint32_t w0[4] = {0, 0, 0, opt};
            pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w0, 16); pthread_mutex_unlock(&req_mu);
            rdiv_live = 0; return;
        }
        uint32_t w[4] = {t32, (uint32_t)floor(per), (uint32_t)((per - floor(per)) * 65536.0), opt};
        pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w, 16); pthread_mutex_unlock(&req_mu);
        rdiv_sent++; rdiv_live = 1;
    } else if (rdiv_live ? now - t_fresh > 0.3 : now - t_last > 0.5) {
        uint32_t w[4] = {0, 0, 0, opt};
        pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w, 16); pthread_mutex_unlock(&req_mu);
        if (rdiv_live) { rdiv_wdrawn++; fprintf(stderr, "rdiv | line timing withdrawn (none from the tracker for %.1f s): antenna changes at the unit change until it is back (%llu times)\n", now - t_fresh, (unsigned long long)rdiv_wdrawn); }
        rdiv_live = 0; t_last = now;
    }
    if (now - t_log > 5.0) { t_log = now; fprintf(stderr, "rdiv | line timing %s, sent %llu, withdrawn %llu, period %.3f cycles (%.4f us), write at %+.2f us, radio clock - timeline %+.1f cycles (%lu stamps), probes every %s, decisions %s\n", rdiv_live ? "live" : "none", (unsigned long long)rdiv_sent, (unsigned long long)rdiv_wdrawn, per, per / 400.0, at_us, off, ardsp_rdiv_offn, pe ? "unit" : "8th unit", pl ? "before every line target" : "once a unit"); }
}
// (flight safety: the DMA watchdog's stream request is made here, not on the tracker: a request waits for the radio's
// answer up to 2 s, twice if refused, and the tracker makes the pictures: every request froze the screen that long)
static volatile int dma_wd_rq; static uint64_t dma_wd_streams;
static void dma_wd_service(void) {
    if (!__atomic_exchange_n(&dma_wd_rq, 0, __ATOMIC_ACQ_REL) || !running) return;
    const int r = dma_request(dma_chain); dma_wd_streams++;
    fprintf(stderr, "aa: DMA watchdog: the stream requested again%s (%llu)\n", r ? ": refused" : "", (unsigned long long)dma_wd_streams);
}
static void *dmadiv(void *arg) {
    (void)arg; pin(3);
    double t_sw = 0, t_probe = now_s(), ref_t = 0; float ref_amp = 0; int probing = 0, last_n = 0;
    const int div_off = getenv("AA_DMA_DIV") && atoi(getenv("AA_DMA_DIV")) == 0;   // (test: no switching in AUTO)
    const int swtest_ms = getenv("AA_DMA_SWTEST") ? atoi(getenv("AA_DMA_SWTEST")) : 0;   // (test: switch every N ms, blind)
    while (running) {
        usleep(2000);
        dma_wd_service();
        if (dma_base == 53) {                                           // (the radio switches; a changed antenna setting is sent)
            rdiv_tick();
            static int gon = -1, bon = -1, bn_in = 20; static double g_t0, g_until, g_hold = 3, g_last; static uint64_t g_dr, g_fr, g_u, g_ub, g_wd;
            static double b_t0, bn_t, bn_hold = 1.5, bn_low_t, bn_last = -99; static uint64_t b_u, b_ub, l_u, l_ub, l_dr;
            if (gon < 0) { gon = !getenv("AA_D53_GUARD") || atoi(getenv("AA_D53_GUARD")) != 0; bon = getenv("AA_D53_BN") && atoi(getenv("AA_D53_BN")) == 1;
                           if (getenv("AA_D53_BN_IN")) bn_in = atoi(getenv("AA_D53_BN_IN")); }
            const double now = now_s();
            const int can_bn = bon && sweep_ok && dma_wide_ok && ant_want == 0;   // (B-narrow: AUTO, with the sweep there to set the filter)
            if (d53_bn && !can_bn) { d53_bn = 0; l_u = 0; rxl_options_changed(); fprintf(stderr, "aa: mode 53 B-narrow: off (%s)\n", ant_want ? "antenna held" : "not possible"); }
            if (now - b_t0 >= 0.025) {                                  // (B-narrow on, above: the units of 25 ms)
                const uint64_t du = d53_units - b_u, dub = d53_unitsb - b_ub; b_u = d53_units; b_ub = d53_unitsb; b_t0 = now;
                if (!d53_bn && can_bn && now - t_probe > 2.0 && du >= 40 && dub * 100 >= du * (uint64_t)bn_in) {
                    if (now - bn_last < 15) { if ((bn_hold *= 2) > 12) bn_hold = 12; } else bn_hold = 1.5;
                    d53_bn = 1; d53_bns++; bn_t = now; bn_last = now; l_u = 0; rxl_options_changed();
                    fprintf(stderr, "aa: mode 53 B-narrow: chain B in %llu of %llu units in 25 ms: the narrow filter while on B (hold %.1f s)\n",
                            (unsigned long long)dub, (unsigned long long)du, bn_hold);
                }
            }
            if (d53_bn) {                                               // (B-narrow off: B under 3 % of a second's units, no plan-queue drops in it)
                if (!l_u) { l_u = d53_units; l_ub = d53_unitsb; l_dr = r_drop_pq; bn_low_t = now; }
                const uint64_t lu = d53_units - l_u, lub = d53_unitsb - l_ub;
                if (lub * 100 > lu * 3 + 100 || r_drop_pq != l_dr) { l_u = d53_units; l_ub = d53_unitsb; l_dr = r_drop_pq; bn_low_t = now; }
                else if (now - bn_low_t >= 1.0) {
                    if (now - bn_t >= bn_hold) {
                        d53_bn = 0; rxl_options_changed();
                        fprintf(stderr, "aa: mode 53 B-narrow: chain B in %llu of %llu units in the last second: the wide filter again (after %.1f s)\n",
                                (unsigned long long)lub, (unsigned long long)lu, now - bn_t);
                    }
                    l_u = d53_units; l_ub = d53_unitsb; l_dr = r_drop_pq; bn_low_t = now;
                }
            }
            if (now - g_t0 >= 0.5) {                                    // (the CPU guard, above)
                const uint64_t dr = r_drop_pq - g_dr, fr = r_frames - g_fr, gu = d53_units - g_u, gub = d53_unitsb - g_ub;
                g_dr = r_drop_pq; g_fr = r_frames; g_u = d53_units; g_ub = d53_unitsb; g_t0 = now;
                if (gon && !d53_swap() && !d53_guard && ant_want == 0 && now - t_probe > 5.0 && fr > 200 && dr * 20 > fr) {   // (the tap swap: B costs what A costs, no CPU guard)   // (not in the first 5 s: on the box a re-request 1 s after the start lost the radio once)
                    if (can_bn && !d53_bn) {
                        if (now - bn_last < 15) { if ((bn_hold *= 2) > 12) bn_hold = 12; } else bn_hold = 1.5;
                        d53_bn = 1; d53_bns++; bn_t = now; bn_last = now; l_u = 0; rxl_options_changed();
                        fprintf(stderr, "aa: mode 53 CPU guard: %llu of %llu frames dropped at the plan queue in 0.5 s (chain B in %llu of %llu units): the narrow filter (B-narrow, hold %.1f s)\n",
                                (unsigned long long)dr, (unsigned long long)fr, (unsigned long long)gub, (unsigned long long)gu, bn_hold);
                    } else if (!can_bn && d53_lv_ok() && d53_lab[0] >= d53_lab[1]) {   // (chain A only where it is not the weaker)
                        if (now - g_last > 30) g_hold = 3; else if ((g_hold *= 2) > 60) g_hold = 60;
                        d53_guard = 1; d53_guards++; g_until = now + g_hold; g_last = now;
                        fprintf(stderr, "aa: mode 53 CPU guard: %llu of %llu frames dropped at the plan queue in 0.5 s, chain A %+.1f dB against B: chain A (pattern 4) for %.0f s\n",
                                (unsigned long long)dr, (unsigned long long)fr, 10.0 * log10(d53_lab[0] / d53_lab[1]), g_hold);
                    }
                }
            }
            {   // (the watchdog fallback, d53_guard 3 above d53_pat)
                static int fon = -1; static uint64_t f_wd, f_u[2], f_ub[2]; static double f_t, f_hold = 3, f_last = -99;
                if (fon < 0) { fon = !getenv("AA_D53_FB") || atoi(getenv("AA_D53_FB")) != 0; f_wd = dma_wd_n; }
                if (now - f_t >= 0.5) { f_u[1] = f_u[0]; f_ub[1] = f_ub[0]; f_u[0] = d53_units; f_ub[0] = d53_unitsb; f_t = now; }
                if (dma_wd_n != f_wd) {
                    f_wd = dma_wd_n;
                    const uint64_t du = d53_units - f_u[1], dub = d53_unitsb - f_ub[1];
                    if (fon && ant_want == 0 && !d53_guard && du > 0) {
                        if (now - f_last < 30) { if ((f_hold *= 2) > 30) f_hold = 30; } else f_hold = 3;
                        d53_fbpat = dub * 2 > du ? 4 : 5; d53_guard = 3; d53_guards++; g_until = now + f_hold; f_last = now; g_wd = dma_wd_n;
                        fprintf(stderr, "aa: mode 53 watchdog fallback: no picture with chain B in %.0f %% of the units: chain %c (pattern %d) for %.0f s\n",
                                100.0 * (double)dub / (double)du, d53_fbpat == 4 ? 'A' : 'B', d53_fbpat, f_hold);
                    }
                }
            }
            static double np_t = -1;                                     // (since when a held guard has had no picture)
            if (!d53_guard || d53_pic) np_t = -1; else if (np_t < 0) np_t = now;
            if (d53_guard && (dma_wd_n != g_wd || (np_t >= 0 && now - np_t >= 1.5))) {   // (never held on a dead antenna: no picture for 1.5 s, or the stream)
                fprintf(stderr, "aa: mode 53 %s guard: %s: AUTO again\n", d53_guard == 3 ? "watchdog-fallback" : d53_guard == 2 ? "B-runaway" : "CPU", dma_wd_n != g_wd ? "the DMA watchdog fired" : "no picture on the held chain for 1.5 s");
                d53_guard = 0; np_t = -1;
            }
            g_wd = dma_wd_n;
            {   // (the B-runaway guard: in AUTO the radio's rule took chain B for over half the units of 0.5 s while its own
                // levels said A was the stronger by over 3 dB (radio image dd8, live 2026-12-05: B 75 - 94 % of the units, 900 -
                // 1300 switches a second, for 4 - 60 s with A 2.5 - 4x B; the plan, ~7x the cost on B, then dropped 95 % of
                // the frames and the picture went). Chain A (pattern 4) for a hold as the CPU guard's. AA_D53_RUNAWAY=0: off)
                static int ron = -1; static double r_t0; static uint64_t r_u, r_ub, r_l0, r_l1, r_ln;
                if (ron < 0) ron = !getenv("AA_D53_RUNAWAY") || atoi(getenv("AA_D53_RUNAWAY")) != 0;
                if (now - r_t0 >= 0.5) {
                    const uint64_t du = d53_units - r_u, dub = d53_unitsb - r_ub, dn = d53_ln - r_ln;
                    const double la = dn ? (double)(d53_lsum[0] - r_l0) / (double)dn : 0, lb = dn ? (double)(d53_lsum[1] - r_l1) / (double)dn : 0;
                    r_u = d53_units; r_ub = d53_unitsb; r_l0 = d53_lsum[0]; r_l1 = d53_lsum[1]; r_ln = d53_ln; r_t0 = now;
                    if (ron && !d53_swap() && !d53_guard && ant_want == 0 && now - t_probe > 5.0 && du > 1000 && dub * 2 > du && lb > 0 && la > 2.0 * lb) {
                        if (now - g_last > 30) g_hold = 3; else if ((g_hold *= 2) > 60) g_hold = 60;
                        d53_guard = 2; d53_guards++; g_until = now + g_hold; g_last = now;
                        fprintf(stderr, "aa: mode 53 B-runaway guard: chain B %.0f %% of %llu units in 0.5 s, A %.1f dB the stronger: chain A (pattern 4) for %.0f s\n",
                                100.0 * (double)dub / (double)du, (unsigned long long)du, 10.0 * log10(la / lb), g_hold);
                    }
                }
            }
            if (d53_guard && (now >= g_until || ant_want != 0)) { const int w = d53_guard; d53_guard = 0; if (ant_want == 0) fprintf(stderr, "aa: mode 53 %s guard: AUTO again\n", w == 3 ? "watchdog-fallback" : w == 2 ? "B-runaway" : "CPU"); }
            {   // (AA_D53_TSEQ, above)
                static int ns = -1; static double ts[16]; static int tp[16];
                if (ns < 0) { ns = 0; const char *e = getenv("AA_D53_TSEQ"); while (e && *e && ns < 16) { double a; int b, k = 0; if (sscanf(e, "%lf:%d%n", &a, &b, &k) != 2) break; ts[ns] = a; tp[ns] = b & 7; ns++; e += k; if (*e == ',') e++; } }
                int v = 0; for (int i = 0; i < ns; i++) if (now - t_probe >= ts[i]) v = tp[i];
                if (v != d53_tpat) { d53_tpat = v; fprintf(stderr, "aa: mode 53 test sequence: pattern %d in AUTO from %.1f s\n", v, now - t_probe); }
            }
            const int pat = d53_pat();
            if (pat != dma_pat53 && now - t_sw > 0.05) {
                const int r = dma_request(0); t_sw = now;
                fprintf(stderr, "aa: antenna %s: DMA STREAM mode 53 pattern %d -> %d\n", ant_want == 1 ? "A" : ant_want == 2 ? "B" : d53_guard == 3 ? (d53_fbpat == 4 ? "AUTO (watchdog fallback: A)" : "AUTO (watchdog fallback: B)") : d53_guard == 2 ? "AUTO (B-runaway guard: A)" : d53_guard ? "AUTO (CPU guard: A)" : "AUTO", pat, r);
            }
            continue;
        }
        if (dma_base != 29) { dmadiv_held(&t_sw); continue; }          // (the zero-copy modes: chain A in the stream)
        if (swtest_ms > 0) {
            const double tn = now_s();
            if ((tn - t_sw) * 1000.0 >= swtest_ms && !dma_request(!dma_chain)) { t_sw = tn; dv_switches++; }
            continue;
        }
        const int want = ant_want == 1 ? 0 : ant_want == 2 ? 1 : -1;   // (forced chain, or AUTO)
        const int cur = dma_chain; const double now = now_s();
        if (want >= 0) { if (want != cur && now - t_sw > 0.05) { dma_request(want); t_sw = now; } continue; }
        if (div_off) continue;
        double t, per; int fl, pal; const int n = eng_line_timing(&t, &per, &fl, &pal);
        if (!n || n == last_n || fl < 0 || per < 20000 || per > 32000 || !dv_have_off) continue;
        last_n = n;
        if (now - t_sw < 2.2 / 60.0) continue;                         // (two fields on a chain at least)
        const float a = dv_amp[cur], b = dv_amp[!cur]; const double seen_b = now - dv_seen[!cur];
        if (now - ref_t > 0.25) { ref_amp = a; ref_t = now; }
        int go = 0;
        if (probing && a < b) { go = 1; dv_backs++; }                   // (the probe found the other worse: back)
        else if (seen_b < 0.5 && a < 0.71f * b) go = 1;
        else if (seen_b >= 0.5 && (a < 0.63f * ref_amp || now - t_probe > 2.0)) { go = 2; t_probe = now; }
        probing = 0;
        if (!go) continue;
        // the moment: field line 11 of the next field, radio cycles -> host clock, less the request's lead
        const double flines = pal ? 312.5 : 262.5; double dl = 11.0 - (double)fl; while (dl < 2.0) dl += flines;
        const double tr = t - 48.0 + dl * per;
        const double host_ns = (tr + (double)dv_off) / 0.4 - dv_lead_us * 1000.0;
        const double wait_us = (host_ns - (double)aa_lat_ns()) / 1000.0;
        if (wait_us > 40000 || wait_us < -2000) continue;               // (stale timing)
        if (wait_us > 0) usleep((useconds_t)wait_us);
        dv_sw_new = 0;
        if (dma_request(!cur)) continue;
        t_sw = now_s(); dv_switches++; if (go == 2) { dv_probes++; probing = 1; }
        for (int k = 0; k < 50 && !dv_sw_new && running; k++) usleep(1000);   // where it landed: the frame with flag 8
        if (dv_sw_new) {
            double t2, per2; int fl2, pal2; eng_line_timing(&t2, &per2, &fl2, &pal2);
            if (fl2 >= 0 && per2 > 20000) {
                double land = ((double)dv_sw_land - (t2 - 48.0)) / per2 + fl2; const double fl_n = pal2 ? 312.5 : 262.5;
                while (land >= fl_n) land -= fl_n;
                while (land < 0) land += fl_n;
                dv_land_err = land - 11.0;                              // (field lines; + = later than meant)
                if (fabs(dv_land_err) < 40) { dv_lead_us += 0.5 * dv_land_err * per2 / 400.0; if (dv_lead_us < 0) dv_lead_us = 0; if (dv_lead_us > 5000) dv_lead_us = 5000; }
            }
        }
    }
    return NULL;
}
// The DMA stream's frame ('AAD1', sample path DMA): as an AAS3 frame below, with ardsp's DMA stage 1. The "rec" hook
// writes aadmarec's records ('AADR', length, receive time, the frame: rxfile replays them).
// The plan of one frame and its block on the workers' queue: the reader thread, or (DMA wide on the timeline, modes
// 37 / 41 / 43: the timeline's search is too much for the reader's core) the plan thread, which the reader hands the
// frame and its evidence (ardsp_dma_evidence) in order.
static uint64_t d_shed, d_shed2;                          // (frames planned without their weak-signal stage: dma_plan_queue)
static uint64_t r_drop_w, r_drop_t, r_drop_ring;   // (of the block queue's drops: most blocks waiting for a worker / worked on or waiting for the tracker; the ring's room)
static void dma_drop(int at_pq) {                  // (a frame dropped: at the plan queue or at the block queue)
    if (__atomic_load_n(&r_frames, __ATOMIC_RELAXED) <= warm_frames) { __atomic_add_fetch(&r_warm, 1, __ATOMIC_RELAXED); return; }
    r_dropped++; r_drop_pq += at_pq != 0;
    if (!at_pq) {
        const uint64_t hs = head_seq, j = __atomic_load_n(&job_seq, __ATOMIC_RELAXED), t = __atomic_load_n(&tail_seq, __ATOMIC_RELAXED);
        if (hs - t < (uint64_t)qn - 1) r_drop_ring++; else if (hs - j > j - t) r_drop_w++; else r_drop_t++;
    }
}
// The engine's DMA watchdog (dma_watch, the tracker thread, every 0.25 s): the stream read on, and the picture (the
// tracker's samples) at under 1 % of the reads for 0.75 s or more. The plan's own (ardsp_dma_plan_ev: reads and no sample
// kept) acts first, at 0.5 s; this one catches the rest. Each time: the plan's time base and timelines afresh
// (ardsp_dma_restart, on the plan's thread: dma_wd_req) and acquisition afresh (ardsp_retune); from the third in a row
// without the picture back, the stream requested again too. A stuck picture must not last: 2026-12-05 live, 16.42 MS/s
// read, 0 kept, picture 0.00 MS/s for 30 minutes after 3293 s (the wide timeline's node count, dma_tl4.c new_node).
// AA_DMA_WDTEST=S[:L] (test): from S s after the start the plan's samples are dropped before the tracker (a picture of
// 0.00 MS/s) until the watchdog's first action (L 1) or its stream request (L 2).
static volatile int dma_wd_req, dma_wdt_on; static uint64_t dma_wd_n; static double dma_wdt_s = -1; static int dma_wdt_l = 1;
static void dma_plan_queue(const ardsp_dmahdr_t *hp, const uint16_t *smp, ardsp_dmaev_t *ev, int64_t t_rd, int fresh) {
    static ardsp_tbd_t tbd; static uint64_t lat_hi; static uint32_t lat_last;
    // (a new stream: the time base afresh; the narrow layer's memory kept and reset, as ardsp_dma_restart does: the
    // memset alone lost it at every stream restart and stall, a new one allocated at the next narrow frame)
    if (fresh) { struct dtl *tl = tbd.tl; memset(&tbd, 0, sizeof tbd); tbd.tl = tl; if (tl) dtl_reset(tl); lat_hi = 0; lat_last = 0; }
    if (__atomic_exchange_n(&dma_wd_req, 0, __ATOMIC_ACQ_REL)) ardsp_dma_restart(&tbd);   // (the engine's watchdog, above)
    const ardsp_dmahdr_t h = *hp;
    uint64_t hs = head_seq;
    if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= (uint64_t)qn - 1 || !dma_room(hs, BLK)) { dma_drop(0); return; }
    block_t *b = &q[hs % QN];
    ardsp_dplan_t pl;
    const int bn_ = ev ? ardsp_dma_plan_ev(dsp, &tbd, &h, smp, ev, &pl, b->dbuf, b->dtt, 4096 + 72)
                       : ardsp_dma_plan(dsp, &tbd, &h, smp, &pl, b->dbuf, b->dtt, 4096 + 72);
    d_kept += pl.n > pl.npre ? (uint64_t)(pl.n - pl.npre) : 0; d_narrowf += !pl.wide;
    // (load shedding, range: the workers behind by AA_DMA_SHED_TRK frames or more (2 = 0.5 ms) -> this frame without the
    // tracking filter (the click repair's rule in its place, as without the setting: 110 us of the A55 less); behind by
    // AA_DMA_SHED (6 = 1.6 ms; 0: no shedding) -> without any weak-signal stage (another 95 us less; a fifth of the
    // workers' time at low C/N): more sparkle in 272 us of picture instead of a growing queue (delay) and, at its end,
    // dropped frames)
    // (the CPU clock capped by the thermal limit, aa_set_cpu_capped: every lag counts, 1 and 3 frames)
    {
        static int shed_at0 = -1; if (shed_at0 < 0) shed_at0 = getenv("AA_DMA_SHED") ? atoi(getenv("AA_DMA_SHED")) : 6;
        const uint64_t behind = hs - __atomic_load_n(&job_seq, __ATOMIC_RELAXED);
        static int shed_trk0 = -1; if (shed_trk0 < 0) shed_trk0 = getenv("AA_DMA_SHED_TRK") ? atoi(getenv("AA_DMA_SHED_TRK")) : 2;
        const int capped = __atomic_load_n(&cpu_cap_pct, __ATOMIC_RELAXED) > 0;
        const int shed_at = capped && shed_at0 > 3 ? 3 : shed_at0, shed_trk = capped && shed_at0 > 0 ? 1 : shed_trk0;
        if (shed_at > 0 && behind >= (uint64_t)shed_at && pl.lowcn) { d_shed2++; pl.lowcn = 0; pl.cr = -1; }
        else if (shed_at > 0 && behind >= (uint64_t)shed_trk && ardsp_dma_track_runs(pl.lowcn)) { if (pl.lowcn) pl.lowcn = 3; else pl.cr = -1; d_shed++; }
    }
    const int wdt = __atomic_load_n(&dma_wdt_on, __ATOMIC_RELAXED) == 1;   // (AA_DMA_WDTEST: the samples dropped here)
    const int bn = wdt ? 0 : bn_; if (wdt) pl.fill = 0;
    for (int left = pl.fill; left > 0 && running; ) {               // empty blocks for a hole in the stream
        if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= (uint64_t)qn - 1 || !dma_room(hs, BLK)) { usleep(200); continue; }
        block_t *g = &q[hs % QN];
        g->n = left > BLK ? BLK : left; left -= g->n; g->seq = h.seq; g->dma = 1;
        g->start = ardsp_ring_reserve(dsp, g->n); res_at[hs % QN] = g->start; res_end = g->start + g->n;
        memset(g->lt, 0, sizeof g->lt);
        ardsp_ring_fill_empty(dsp, g->start, g->n);
        __atomic_store_n(&g->state, 2, __ATOMIC_RELEASE);
        __atomic_store_n(&head_seq, ++hs, __ATOMIC_RELEASE);
        block_done(hs - 1);
        r_filled++;
    }
    if (b != &q[hs % QN]) {                                         // (the plan's samples were written into b: move them)
        block_t *b2 = &q[hs % QN];
        memcpy(b2->dbuf, b->dbuf, sizeof(uint16_t) * (size_t)pl.n); memcpy(b2->dtt, b->dtt, sizeof(float) * (size_t)pl.n); b = b2;
    }
    b->dma = 1; b->dpl = pl; b->n = bn;
    b->start = b->n > 0 ? ardsp_ring_reserve(dsp, b->n) : 0;
    if (b->n > 0) { res_at[hs % QN] = b->start; res_end = b->start + b->n; } else res_at[hs % QN] = res_end;
    b->seq = h.seq;
    if (aa_lat_on) {                                                 // radio stamps: the frame's last read and its first
        if (h.mcycle < lat_last) lat_hi += 1ull << 32;
        lat_last = h.mcycle;
        b->lt[0] = t_rd; b->lt[1] = aa_lat_ns(); b->lt[2] = b->lt[3] = 0;
        b->lt[4] = (int64_t)(lat_hi | h.mcycle) - (int64_t)((double)(uint32_t)(h.items - h.first - h.k) * pl.T);
        b->lt[5] = b->lt[4] - (int64_t)((double)h.k * pl.T); b->lt_nl = (int)(h.k / 15);
    }
    __atomic_store_n(&b->state, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&head_seq, hs + 1, __ATOMIC_RELEASE);
    work_queued();
}
// The plan thread's queue: frames (header, samples, evidence) from the reader, one writer and one reader.
// (PQN slots made; pqn of them used, AA_DMA_PQN=1 .. 8: a slot is about 16 KB moved a frame (reads, evidence), and
// fewer slots in turn may stay in the shared cache from one use to the next)
#define PQN 16
typedef struct { ardsp_dmahdr_t h; int64_t t_rd; int fresh, has_ev; ardsp_dmaev_t *ev; uint16_t s[4096]; } pframe_t;
static pframe_t *pq; static uint64_t pq_head, pq_tail; static uint32_t pq_word; static int plan_thread, plan_inline, pqn = PQN;
static void stall_push(int n);                     // (the stream stall guard, below: with a plan thread it fills the ring)
static volatile int stall_pend;                    // (empty samples owed by the reader's stall_check, for the plan thread)
static void *planner(void *arg) {
    (void)arg;
    // Core 1 with the first worker, real-time priority 5: under the reader (10) and the tracker (9), over the workers
    // (nice -20, not real-time), which take what it leaves. Unpinned (the kernel's choice) it landed with the reader on
    // core 3 and the plan queue overflowed; sharing core 2 at equal nice it got 60 % of it: both dropped frames.
    // (AA_DMA_PLANCORE=n: another core, -1 not pinned; AA_DMA_PLANPRIO=p: another priority, 0 not real-time, nice -20)
    { const char *e = getenv("AA_DMA_PLANCORE"); const int c = e ? atoi(e) : 1; if (c >= 0) pin(c); }
    { const char *e = getenv("AA_DMA_PLANPRIO"); const int pr = e ? atoi(e) : 5;
      if (pr > 0) rt_prio(pr); else if (!getenv("ANALOGRX_NORT")) setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -20); }
    while (running) {
        const uint32_t w = __atomic_load_n(&pq_word, __ATOMIC_SEQ_CST);
        const uint64_t t = pq_tail;
        if (t == __atomic_load_n(&pq_head, __ATOMIC_SEQ_CST)) {
            const int sp = __atomic_exchange_n(&stall_pend, 0, __ATOMIC_ACQ_REL);   // (a silent radio: the stall guard's samples)
            if (sp > 0) { stall_push(sp); continue; }
            struct timespec ts = {0, 2000000}; futex_op(&pq_word, FUTEX_WAIT_PRIVATE, w, &ts); continue;
        }
        const pframe_t *f = &pq[t % (uint64_t)pqn];
        dma_plan_queue(&f->h, f->s, f->has_ev ? f->ev : NULL, f->t_rd, f->fresh);
        __atomic_store_n(&pq_tail, t + 1, __ATOMIC_RELEASE);
    }
    return NULL;
}
// (test only, AA_DMA_NOISE=S: complex Gaussian noise of S LSB rms a component added to every read of the receiver on
// (|z| >= 8; the radio's off time at a sweep hole, near zero, is left alone), saturating, from a table at a random place a
// frame: a weak signal on a strong one, to time the receiver at a C/N the day does not give (the status line's C/N shows
// the result). ~15 us a frame on the reader.) Two corrections (2026-12-05) make it act like noise on the air, which
// enters ahead of the radio's channel filter and only while its receiver is on:
//   - the off time's reads (|z| < 8, the DC offset of a receiver that is off) get none. With noise they had looked like
//     a receiver on, so the sweep hole's line was decoded from noise: the broken line ~70 % down at weak test noise
//     (the field line of the radio's sweep step; 0 of 720 pixels bad instead of ~450 on zi43_w4). AA_DMA_NOISE_OFF=1:
//     noise on every read but a zero one, as before.
//   - a narrow filter frame (its reads repeat, > 15 %) gets AA_DMA_NOISE_NB dB (2.5) less: the narrow filter passes
//     2.1 - 2.9 dB less of the air's noise than the wide one, so the same S had made the narrow filter's picture as weak
//     as the wide one's at 2.5 dB less signal. 0: as before.
static double dma_fade_p, dma_fade_d, dma_fade_r, dma_fade_h, dma_fade_f, dma_fade_t0; static uint32_t dma_fade_rng = 7;
static int8_t *dma_nz, *dma_nz_n; static uint32_t dma_nz_rng = 1; static int dma_nz_old;
#define DMA_NZN 65536
static int8_t *dma_noise_table(double s) {
    int8_t *t = malloc(DMA_NZN + 2 * 8192 + 16); if (!t) return NULL;
    uint64_t r = 0x9e3779b97f4a7c15ull;
    for (int i = 0; i < DMA_NZN + 2 * 8192 + 16; i += 2) {           // (Box-Muller from xorshift)
        double u[2]; for (int k = 0; k < 2; k++) { r ^= r << 13; r ^= r >> 7; r ^= r << 17; u[k] = ((double)(r >> 11) + 0.5) / 9007199254740992.0; }
        const double m = sqrt(-2.0 * log(u[0])) * s, a = 2 * M_PI * u[1];
        for (int k = 0; k < 2; k++) { const double v = lrint(m * (k ? sin(a) : cos(a))); t[i + k] = (int8_t)(v < -127 ? -127 : v > 127 ? 127 : v); }
    }
    return t;
}
static void dma_noise_init(void) {
    const char *e = getenv("AA_DMA_NOISE"); const double s = e ? atof(e) : 0;
    if (s <= 0 || !(dma_nz = dma_noise_table(s))) return;
    const double nb = getenv("AA_DMA_NOISE_NB") ? atof(getenv("AA_DMA_NOISE_NB")) : 2.5;
    dma_nz_n = nb != 0 ? dma_noise_table(s * pow(10.0, -nb / 20.0)) : NULL;
    if (!dma_nz_n) dma_nz_n = dma_nz;
    dma_nz_old = getenv("AA_DMA_NOISE_OFF") && atoi(getenv("AA_DMA_NOISE_OFF"));
    if (getenv("AA_DMA_FADE") && sscanf(getenv("AA_DMA_FADE"), "%lf:%lf:%lf:%lf:%lf", &dma_fade_p, &dma_fade_d, &dma_fade_r, &dma_fade_h, &dma_fade_f) >= 4)
        fprintf(stderr, "aa: test fade AA_DMA_FADE: every %.1f s the signal %.0f dB down over %.0f ms, %.0f ms held (dips %.0f dB)\n", dma_fade_p, dma_fade_d, dma_fade_r, dma_fade_h, dma_fade_f);
    else dma_fade_p = 0;
    fprintf(stderr, "aa: test noise AA_DMA_NOISE=%.1f LSB rms added to every DMA read of the receiver on (narrow filter frames %.1f dB less)%s\n",
            s, dma_nz_n != dma_nz ? nb : 0.0, dma_nz_old ? "; AA_DMA_NOISE_OFF: also the off time's" : "");
}
// A read equal to the one before takes that one's noise: the narrow filter's codes hold each sample for ~1.5 reads (at
// most two: the hold is 250/7 cycles, the reads 24 or more apart), and the plan tells narrow frames by those repeats;
// independent noise on every read had made every narrow frame wide. A run of three or more equal reads (the tap frozen
// at a sweep hole or while the receiver re-arms; rarely two native samples of the same value) takes its first read's
// noise throughout, as on the air: the radio repeats the noisy value it holds. (Until 2026-12-05 read i took read i-1's
// table entry, so from the third read on a frozen run became a new value at every read: the narrow layer counted ~0.31
// extra native samples a read there, 12 - 36 at a sweep hole, the picture stepped by ~1 us at every hole and the
// stamps put it back: at AA_DMA_NOISE=22 the tracker re-acquired ~6.5 times a second in narrow (live, nw2 N22; the
// live recording replayed: 13 in 2 s), against 0 with the noise as it is now. It was the test, not the receiver.)
// (test only, AA_DMA_FADE=P:D:R:H[:F], with AA_DMA_NOISE as the air's noise floor: a hand over the antenna every P s -
// the signal (not the off time, not the noise) falls by D dB over R ms (linear in dB), stays H ms, comes back over R
// ms; F > 0: during the hold, dips of a further F dB, 1 - 8 ms long, every 20 - 80 ms (the hand moving). Hold the gain
// (-g, the gain hook) so that the AGC does not lift the signal over the test noise. A faded frame takes its noise here,
// read by read as dma_noise_add does (a repeat the read before's result), the off time left alone.)
static double dma_fade_dip_t, dma_fade_dip_e;
static double dma_fade_gain(void) {
    if (dma_fade_p <= 0) return 1.0;
    const double t = now_s(); if (dma_fade_t0 == 0) dma_fade_t0 = t;
    const double u = fmod(t - dma_fade_t0, dma_fade_p) * 1e3, r = dma_fade_r > 0 ? dma_fade_r : 1;
    double db = 0;
    if (u < r) db = dma_fade_d * u / r; else if (u < r + dma_fade_h) db = dma_fade_d; else if (u < 2 * r + dma_fade_h) db = dma_fade_d * (2 * r + dma_fade_h - u) / r;
    if (dma_fade_f > 0 && u >= r && u < r + dma_fade_h) {
        if (t >= dma_fade_dip_e && t >= dma_fade_dip_t) {                // (the next dip: 20 - 80 ms on, 1 - 8 ms long)
            dma_fade_rng = dma_fade_rng * 1664525u + 1013904223u; dma_fade_dip_t = t + 0.020 + 0.060 * (double)(dma_fade_rng >> 8) / 16777216.0;
            dma_fade_rng = dma_fade_rng * 1664525u + 1013904223u; dma_fade_dip_e = dma_fade_dip_t + 0.001 + 0.007 * (double)(dma_fade_rng >> 8) / 16777216.0;
        }
        if (t >= dma_fade_dip_t && t < dma_fade_dip_e) db += dma_fade_f;
    }
    return db > 0 ? pow(10.0, -db / 20.0) : 1.0;
}
static void dma_noise_add(uint16_t *s, int k) {
    {   // (AA_DMA_FADE: a faded frame, scaled and its noise added here)
        const double g = dma_fade_gain();
        if (g < 1.0) {
            int nrep = 0, non = 0;
            for (int i = 1; i < k; i++) { non += s[i] != 0; nrep += s[i] != 0 && s[i] == s[i - 1]; }
            dma_nz_rng = dma_nz_rng * 1664525u + 1013904223u;
            const int8_t *z = (non > 200 && nrep * 100 > non * 15 ? dma_nz_n : dma_nz) + 2 + ((dma_nz_rng >> 8) % (DMA_NZN / 2)) * 2;
            uint16_t prev = 0, prev_o = 0;
            for (int i = 0; i < k; i++) {
                const uint16_t w = s[i];
                if (i > 0 && w == prev) { s[i] = prev_o; continue; }
                const int wi = (int8_t)(w & 0xff), wq = (int8_t)(w >> 8);
                uint16_t o = w;
                if (wi * wi + wq * wq >= 64) {
                    int lo = (int)lrint(wi * g) + z[2 * i], hi = (int)lrint(wq * g) + z[2 * i + 1];
                    lo = lo < -128 ? -128 : lo > 127 ? 127 : lo; hi = hi < -128 ? -128 : hi > 127 ? 127 : hi;
                    o = (uint16_t)((uint8_t)lo | ((uint16_t)(uint8_t)hi << 8));
                }
                prev = w; prev_o = o; s[i] = o;
            }
            return;
        }
    }
    // (In place from the end down: read i's "read before" is still the radio's when i is done. The noise is a signed
    // saturating byte add, I and Q as the table's byte pairs: on NEON 8 reads a step (box, receiver running: 15 us a
    // frame against 109). The scalar loop of before, with its copy and per-read select, cost the reader ~50 us a frame,
    // a fifth of its core, and so took that from the third worker: the test made the receiver slower than a real weak
    // signal does. The runs of three: marked on the way down (r3), then each takes the read before's result, upwards.)
    int nrep = 0, non = 0;                                            // (narrow: the plan's rule, > 15 % of the reads on repeat)
    {
        int i0 = 1;
#ifdef __ARM_NEON
        uint16x8_t ar = vdupq_n_u16(0), an = vdupq_n_u16(0);
        for (; i0 + 8 <= k; i0 += 8) {
            const uint16x8_t w = vld1q_u16(s + i0), p = vld1q_u16(s + i0 - 1), on = vtstq_u16(w, w);
            ar = vsubq_u16(ar, vandq_u16(vceqq_u16(w, p), on)); an = vsubq_u16(an, on);
        }
        nrep = (int)vaddvq_u16(ar); non = (int)vaddvq_u16(an);
#endif
        for (; i0 < k; i0++) { non += s[i0] != 0; nrep += s[i0] != 0 && s[i0] == s[i0 - 1]; }
    }
    dma_nz_rng = dma_nz_rng * 1664525u + 1013904223u;
    const int8_t *z = (non > 200 && nrep * 100 > non * 15 ? dma_nz_n : dma_nz) + 2 + ((dma_nz_rng >> 8) % (DMA_NZN / 2)) * 2;   // (z[-2], z[-1]: read 0's "read before")
    static uint8_t r3[8192 + 16];                                     // read i equal to the two before it
    const int old = dma_nz_old;
    int i = k;
#ifdef __ARM_NEON
    const uint16x8_t old_v = vdupq_n_u16(old ? 0xffff : 0);
    for (; i >= 10; i -= 8) {                                         // reads i-8 .. i-1, their reads before i-9 .. i-2
        const uint16x8_t w = vld1q_u16(s + i - 8), p = vld1q_u16(s + i - 9), pp = vld1q_u16(s + i - 10);
        const int8x16_t za = vld1q_s8(z + 2 * (i - 8)), zb = vld1q_s8(z + 2 * (i - 8) - 2);
        const uint16x8_t e1 = vceqq_u16(w, p);
        const int8x16_t n = vbslq_s8(vreinterpretq_u8_u16(e1), zb, za);
        const uint16x8_t o = vreinterpretq_u16_s8(vqaddq_s8(vreinterpretq_s8_u16(w), n));
        vst1_u8(r3 + i - 8, vmovn_u16(vandq_u16(e1, vceqq_u16(p, pp))));
        const int16x8_t wi = vshrq_n_s16(vshlq_n_s16(vreinterpretq_s16_u16(w), 8), 8), wq = vshrq_n_s16(vreinterpretq_s16_u16(w), 8);
        const uint16x8_t a2 = vreinterpretq_u16_s16(vmlaq_s16(vmulq_s16(wi, wi), wq, wq));   // (<= 32768: fits as unsigned)
        const uint16x8_t on = vorrq_u16(vcgeq_u16(a2, vdupq_n_u16(64)), vandq_u16(old_v, vtstq_u16(w, w)));
        vst1q_u16(s + i - 8, vbslq_u16(on, o, w));
    }
#endif
    while (--i >= 0) {
        const uint16_t w = s[i]; const int e1 = i > 0 && w == s[i > 0 ? i - 1 : 0], j = e1 ? 2 * i - 2 : 2 * i;
        r3[i] = (uint8_t)(e1 && i > 1 && s[i - 1] == s[i > 1 ? i - 2 : 0]);
        const int wi = (int8_t)(w & 0xff), wq = (int8_t)(w >> 8);
        int lo = wi + z[j], hi = wq + z[j + 1];
        lo = lo < -128 ? -128 : lo > 127 ? 127 : lo; hi = hi < -128 ? -128 : hi > 127 ? 127 : hi;
        const uint16_t o = (uint16_t)((uint8_t)lo | ((uint16_t)(uint8_t)hi << 8));
        s[i] = wi * wi + wq * wq >= 64 || (old && w) ? o : w;
    }
    int q = 2;
#ifdef __ARM_NEON
    for (; q + 16 <= k; q += 16) {                                    // (16 at a time where there is none)
        if (!vmaxvq_u8(vld1q_u8(r3 + q))) continue;
        for (int u = q; u < q + 16; u++) if (r3[u]) s[u] = s[u - 1];
    }
#endif
    for (; q < k; q++) if (r3[q]) s[q] = s[q - 1];
}
static volatile uint64_t pa_sum[2], pa_cnt[2], pa_clip[2];   // (per antenna: |I| + |Q| of every 16th read of each unit, their count, those at a rail; pa_tick)
static void reader_dma(const uint8_t *p, size_t len, int64_t t_rd, uint32_t *last_seq, int *have) {
    ardsp_dmahdr_t h; const uint16_t *smp;
    if (!ardsp_dma_parse(p, (int)len, &h, &smp)) return;
    // (another stream mode: a new stream, restarted by a request (antenna B on a 43 run: mode 29). Its frame count and
    // read index start again: the plan starts afresh, and no frames are counted lost for the restart)
    static int last_mode;
    // (a frame count that went back: the stream requested again (the engine's watchdog, dma_watch): the same)
    const int restarted = *have && (h.mode != last_mode || (int32_t)(h.seq - *last_seq) < 0); int fresh = !*have || restarted;
    last_mode = h.mode;
    if (fresh) memset(&dma_l4st, 0, sizeof dma_l4st);
    if (h.nu) ardsp_dma_l4(&dma_l4st, &h);                           // (modes 51 / 53: the read count, the stamps; every frame)
    if (dma_nz && h.k <= 8192) dma_noise_add((uint16_t *)smp, (int)h.k);
    r_frames++; r_bytes += len;
    if (*have && !restarted && h.seq != *last_seq + 1) r_lost += h.seq - *last_seq - 1;
    // (and what the radio threw away itself, its bus not read in time: not in the count, only in the header, in
    // reads)
    static uint32_t lost0; const uint32_t gone = h.lost - lost0;
    if (*have && !restarted && h.k && gone < 1u << 30) r_lost += gone / h.k;
    lost0 = h.lost;
    *last_seq = h.seq; *have = 1;
    if (__atomic_load_n(&diag_state, __ATOMIC_ACQUIRE) == 1) diag_frame_dma(p, len);   // (as the radio sent it; before the queue test)
    d_flagged += (h.flags & 1) != 0; d_badw = h.bad; d_errs += (h.flags & 4) != 0; d_lost_radio = h.lost;
    if (h.nu) {                                                       // (mode 53: per unit, by time: a B unit's 1008 32-bit reads take as long as 1008 A reads)
        d_reads += h.k; last_ant = h.ub[h.nu - 1];
        for (int u = 0; u < h.nu; u++) { d53_units++; d53_unitsb += h.ub[u]; const int nl_ = (u ? (int)h.k - h.u0n : h.u0n) <= 1008 ? 67 : 134; r_lines += (uint64_t)nl_; r_linesb += h.ub[u] ? (uint64_t)nl_ : 0; }
        d53_st += (uint64_t)h.nst;
        const int sw = p[76] | p[77] << 8;                           // (the radio's switches, 16-bit wrap)
        if (fresh) d53_swlast = -1;                                 // (a new stream counts from 0: no 65000 switches a second)
        unsigned dsw = d53_swlast >= 0 ? (unsigned)((sw - d53_swlast) & 0xffff) : 0; if (dsw > 32768) dsw = 0; d53_swlast = sw; d53_sw += dsw;
        if (h.a_level || h.b_level) { d53_lab[0] += 0.02 * ((double)h.a_level - d53_lab[0]); d53_lab[1] += 0.02 * ((double)h.b_level - d53_lab[1]); d53_lab_f = r_frames; }
        d53_lv[0] = h.a_level; d53_lv[1] = h.b_level; d53_lsum[0] += h.a_level; d53_lsum[1] += h.b_level; d53_ln++;
        rxl_dma53(dsw, (unsigned)h.a_level, (unsigned)h.b_level);    // (reception log: switches, levels as the probe columns)
    } else {
    d_reads += h.k; last_ant = h.chain & 1;
    r_lines += h.k / 15; r_linesb += (h.chain & 1) ? h.k / 15 : 0;   // (lines: for the chain B share, 15 reads a "line")
    if (h.level >= 3 && h.mode == 43 && len >= 78 && (p[66] | p[67] << 8) != 0xffff) {   // (mode 43: chain B's probes, A's last 16)
        dv_pb += (double)(p[72] | p[73] << 8); dv_pa += (double)(p[74] | p[75] << 8); dv_pn++;
    }
    }
    rd_mc = h.mcycle; rd_mc_ok = h.mcycle != 0;                       // (rdiv_tick: the radio clock now, roughly)
    if (h.flags & 8) { d_switch++; dv_sw_land = (int64_t)(dv_mc_hi | h.mcycle) - (int64_t)(4032.0 * 24.77); dv_sw_new = 1; }
    {   // (for the diversity thread: this frame's level, |I| + |Q| of every 16th sample, and the radio clock against
        // the host's: the earliest arrival of a frame stamp, a lower envelope that rises by 1 us a frame)
        int a = 0, c = 0;
        if (h.nu) {                                                    // (modes 53 .. 59: also per antenna, for each one's gain)
            for (int u = 0; u < h.nu; u++) {
                const uint32_t i0 = u ? (uint32_t)h.u0n : 0, i1 = u + 1 < h.nu ? (uint32_t)h.u0n : h.k; int ua = 0, uc = 0, uk = 0;
                for (uint32_t i = i0 + 8; i < i1; i += 16) { const uint16_t x = smp[i]; if (x) { const int vi = abs((int8_t)(x & 0xff)), vq = abs((int8_t)(x >> 8)); ua += vi + vq; uc++; uk += vi >= 126 || vq >= 126; } }
                const int ant = h.ub[u] & 1; pa_sum[ant] += (uint64_t)ua; pa_cnt[ant] += (uint64_t)uc; pa_clip[ant] += (uint64_t)uk; a += ua; c += uc;
            }
        } else
        for (uint32_t i = 8; i < h.k; i += 16) { const uint16_t x = smp[i]; if (x) { a += abs((int8_t)(x & 0xff)) + abs((int8_t)(x >> 8)); c++; } }
        dmadiv_frame(h.chain & 1, c ? (float)a / (float)c : 0, h.mcycle, t_rd ? t_rd : aa_lat_ns());
    }
    if (rec_f) {
        const uint32_t rh[2] = {0x52444141u, (uint32_t)len}; const uint64_t ns = (uint64_t)(now_s() * 1e9);
        fwrite(rh, 4, 2, rec_f); fwrite(&ns, 8, 1, rec_f); fwrite(p, 1, len, rec_f);
        if (--rec_left <= 0) { FILE *t_ = rec_f; rec_f = NULL; fclose(t_); rename(AA_HOOK "rec.tmp", AA_HOOK "rec.bin"); }
    }
    if (fw_level != h.level) fw_level = h.level;
    if (fast_dec && fast_byp != fast_byp_want) {                      // (sound switched on or off: the other decoder from this frame on)
        fast_byp = fast_byp_want; fresh = 1;
        if (fast_byp) { ardsp_retune(dsp); __atomic_store_n(&byp_quiet_until, mono_ns() + 250000000, __ATOMIC_RELAXED); }
        else { __atomic_store_n(&byp_quiet_until, 0, __ATOMIC_RELAXED); extern double ardsp_rdiv_off; extern unsigned long ardsp_rdiv_offn; extern int ardsp_rdiv_offj; ardsp_rdiv_off = 0; ardsp_rdiv_offn = 1000; ardsp_rdiv_offj = 0; }
        fprintf(stderr, "aa: decoder: %s\n", fast_byp ? "the classic while the sound is on (AA_FAST_AUDIO=0)" : "FAST again (sound off)");
    }
    if (fast_live()) {                                                // (the lean decoder: its own thread takes the frame as read)
        const int r = aa_fast_push(p, len, t_rd, fresh);
        if (r == -1) dma_drop(1);
        if (r != -2) return;
    }
    if (plan_inline && h.k <= 4096) {
        // (the plan in this thread, the evidence and the grid's timeline first as with the plan thread: a frame dropped at
        // the block queue has had them, so the timeline goes on across it)
        static ardsp_dmaev_t *iev; if (!iev) iev = ardsp_dmaev_new();
        if (iev) { const int has = ardsp_dma_evidence(&h, smp, iev) > 0; dma_plan_queue(&h, smp, has ? iev : NULL, t_rd, fresh); return; }
    }
    if (!plan_thread || h.k > 4096) { dma_plan_queue(&h, smp, NULL, t_rd, fresh); return; }
    const uint64_t ph = pq_head;
    if (ph - __atomic_load_n(&pq_tail, __ATOMIC_ACQUIRE) >= (uint64_t)pqn) { dma_drop(1); return; }   // (the plan thread is behind)
    pframe_t *f = &pq[ph % (uint64_t)pqn];
    f->h = h; f->t_rd = t_rd; f->fresh = fresh; memcpy(f->s, smp, sizeof(uint16_t) * (size_t)h.k);
    f->has_ev = ardsp_dma_evidence(&f->h, f->s, f->ev) > 0;
    __atomic_store_n(&pq_head, ph + 1, __ATOMIC_SEQ_CST);
    __atomic_add_fetch(&pq_word, 1, __ATOMIC_SEQ_CST);
    futex_op(&pq_word, FUTEX_WAKE_PRIVATE, 1, NULL);
}
// Stream stall guard (flight safety). Before it the reader slept in read() for as long as the radio sent nothing (a
// wedged radio image, a stream that did not restart, a USB hiccup): no samples, so no fields, and the screen kept the
// last picture with the lock flag still up, for good (the DMA watchdog only acts on a stream that is read on). Now the
// reader waits at most 50 ms at a time; after AA_STALL_MS (150) without a frame it puts empty samples into the ring at
// the grid's rate (FS_OUT), as for a hole in the stream: the picture loop loses the lock, the screen shows what the
// menu's "Without signal" says (static: a flat grey, black, or the last picture) and NO SIGNAL, the recorder pauses
// (if so set), and AUTO / the watchdogs see a lost picture as with any loss of signal. When frames come again the
// time base starts afresh (as after a stream restart). Only where the reader fills the ring itself (the standard
// path, DMA with the plan in the reader's thread: mode 59); with a plan thread that thread does (stall_pend).
// AA_STALL_MS=0: off (the old blocking read). Test: AA_STALLTEST=S:D drops every frame from second S for D seconds.
static int stall_ms = 150; static double stall_t0 = -1, stall_d; static int stall_fresh; static volatile int stall_rq; static int64_t stall_next_rq;
static volatile uint64_t n_stalls; static volatile int64_t last_frame_ns, last_field_ns;
static int64_t mono_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec; }
static void stall_push(int n) {                    // (the ring's producer: the reader, or the plan thread) n empty grid samples
    uint64_t hs = head_seq;
    while (n > 0 && running) {
        if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= (uint64_t)qn - 1 || (sample_dma && !dma_room(hs, BLK))) { usleep(200); continue; }
        block_t *g = &q[hs % QN];
        g->n = n > BLK ? BLK : n; n -= g->n; g->dma = sample_dma; g->pl.fill = 0;
        g->start = ardsp_ring_reserve(dsp, g->n);
        if (sample_dma) { res_at[hs % QN] = g->start; res_end = g->start + g->n; }
        memset(g->lt, 0, sizeof g->lt);
        ardsp_ring_fill_empty(dsp, g->start, g->n);
        __atomic_store_n(&g->state, 2, __ATOMIC_RELEASE);
        __atomic_store_n(&head_seq, ++hs, __ATOMIC_RELEASE);
        block_done(hs - 1);
        r_filled++;
    }
}
// (reader) called while no frame comes: the empty samples up to now; *t_fill: the time they reach
static void stall_check(int64_t now, int64_t *t_fill) {
    const int64_t since = now - last_frame_ns;
    if (stall_ms <= 0 || since < (int64_t)stall_ms * 1000000) return;
    if (!stall_fresh) {
        stall_fresh = 1; n_stalls++; *t_fill = last_frame_ns;
        fprintf(stderr, "aa: no stream from the radio for %d ms: no signal shown until it comes back (%llu)\n", (int)(since / 1000000), (unsigned long long)n_stalls);
        stall_next_rq = last_frame_ns + 1000000000;
    }
    // (still silent 1 s after the last frame: the stream asked for again (by the agc thread: stall_service), then at 3 s,
    // then every 10 s; a radio that stopped its stream (a missed STREAM, its own stall) starts it again)
    if (now >= stall_next_rq) { __atomic_store_n(&stall_rq, 1, __ATOMIC_RELEASE); stall_next_rq = now + (now - last_frame_ns < 2500000000 ? 2000000000 : 10000000000); }
    int64_t dt = now - *t_fill; if (dt > 200000000) dt = 200000000;   // (at most 0.2 s at a time; the rest is not owed)
    const int n = (int)((double)dt * 1e-9 * FS_OUT);
    if (n >= 4096) {                                // (with a plan thread that thread fills: it is the ring's producer there)
        if (sample_dma && plan_thread) __atomic_add_fetch(&stall_pend, n, __ATOMIC_ACQ_REL); else stall_push(n);
        *t_fill = now;
    }
}
static int stall_test_drop(int64_t now) {          // AA_STALLTEST=S:D: this frame dropped (a silent radio)?
    if (stall_t0 < 0) return 0;
    static int64_t t_start; if (!t_start) t_start = now;
    const double s = (double)(now - t_start) * 1e-9;
    return s >= stall_t0 && s < stall_t0 + stall_d;
}
// (the pair stream, AA_FUSION_STREAM: counted and handed to the hook, aa_fusion.c; the "rec" hook records it as aaprec
// does ('AADR' records), for the lab's prana.py)
// The pair decoder: the fast decoder takes 'AAP1' frames as they are (aaf_frame, the pair branch: two antennas on
// alternate native samples combined into one stream; units of one antenna on both channels as that antenna at
// 20 MS/s). The hook runs on the reader thread: the frame is copied into the decoder's queue (aa_fast_push) and decoded
// on its own thread, as mode 59's frames are.
static void fusion_to_fast(void *user, const uint8_t *p, size_t len, const aa_fusion_frame_t *f, int64_t t_rd) {
    (void)user; (void)f;
    if (!fast_live()) return;                                         // (the classic decoder - sound on with AA_FAST_AUDIO=0 - has no pair branch)
    const int r = aa_fast_push(p, len, t_rd, 0);
    if (r == 0) fus_pushed++; else if (r == -1) { fus_dropped++; dma_drop(1); }
}
static void reader_fusion(const uint8_t *p, size_t len, int64_t t_rd) {
    aa_fusion_frame(p, len, t_rd);
    if (fus_auto) aa_fusion_auto_frame(p, len, mono_ns() / 1000);   // (after the frame is with the decoder: its figures cost the reader ~2 us, not the picture)
    {   // (each antenna's level, as modes 53 - 59 count it: the endless step's own gain per antenna, AA_PG, and its log line)
        uint64_t s_[2] = {0, 0}, n_[2] = {0, 0}, k_[2] = {0, 0};
        if (aa_fusion_amp(p, len, s_, n_, k_)) for (int x = 0; x < 2; x++) { pa_sum[x] += s_[x]; pa_cnt[x] += n_[x]; pa_clip[x] += k_[x]; }
    }
    r_frames++; r_bytes += len;
    if (rec_f) {
        const uint32_t rh[2] = {0x52444141u, (uint32_t)len}; const uint64_t ns = (uint64_t)(now_s() * 1e9);
        fwrite(rh, 4, 2, rec_f); fwrite(&ns, 8, 1, rec_f); fwrite(p, 1, len, rec_f);
        if (--rec_left <= 0) { FILE *t_ = rec_f; rec_f = NULL; fclose(t_); rename(AA_HOOK "rec.tmp", AA_HOOK "rec.bin"); }
    }
}
static int reader_core = 3;            // (the pair stream with the fast decoder: core 0 - aa_engine_start)
// The reader's side (aa_way) and nothing old on the screen (aa_late.h), for mode 59 decoded where it is read. The radio throws
// away its oldest frames when its transfers have not been read by the time the next is due; its frame count does not show it,
// the reads lost in the header do: 4032 a frame.
static int64_t thread_ns(void) { struct timespec c; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c); return (int64_t)c.tv_sec * 1000000000 + c.tv_nsec; }
static aa_late_t late_; static volatile int pro59; static int64_t late_cpu, front_ns, back_ns; static unsigned long late_dec;
static struct { unsigned long packets, lost, holes, late; double sum, max, pause; int64_t last; uint32_t s0, l0; int have; } way_;
static int way_new;
static void way_packet(int64_t irq_ns, const uint8_t *p, size_t len) {
    if (len < 32 || memcmp(p, "AAD1", 4)) return;
    const int64_t now = mono_ns(); const double us = irq_ns > 0 && now > irq_ns ? (double)(now - irq_ns) * 1e-3 : 0;   // (no lock 3700 times a second: the figures are only for the log)
    if (__atomic_exchange_n(&way_new, 0, __ATOMIC_RELAXED)) { way_.packets = way_.lost = way_.holes = way_.late = 0; way_.sum = way_.max = way_.pause = 0; }
    way_.packets++; way_.sum += us; if (us > way_.max) way_.max = us;
    if (way_.last && (double)(now - way_.last) * 1e-3 > way_.pause) way_.pause = (double)(now - way_.last) * 1e-3;
    way_.last = now;
    const uint32_t sq = le32(p + 4), l = le32(p + 28) / 4032u;
    if (way_.have && sq - way_.s0 - 1u < 100000u) way_.late += sq - way_.s0 - 1u;
    if (way_.have && l > way_.l0 && l - way_.l0 < 1u << 20) { way_.lost += l - way_.l0; way_.holes++; }
    way_.s0 = sq; way_.l0 = l; way_.have = 1;
}
int aa_way(aa_way_t *o) {
    memset(o, 0, sizeof *o);
    if (!pro59) return 0;
    static unsigned long a0, s0, l0; static int64_t f0, b0; const int64_t f = __atomic_load_n(&front_ns, __ATOMIC_RELAXED), b = __atomic_load_n(&back_ns, __ATOMIC_RELAXED);
    o->packets = way_.packets; o->radio_lost = way_.lost; o->radio_holes = way_.holes; o->queue_lost = way_.late;
    o->way_us = way_.packets ? way_.sum / (double)way_.packets : 0; o->way_max_us = way_.max; o->pause_max_us = way_.pause;
    const unsigned long a = late_.c_all, s = late_.c_shed, l = late_.c_late; if (a < a0) a0 = s0 = l0 = 0;
    o->left_out = s - s0; o->late = l - l0; o->decoded = a - a0 - o->left_out - o->late; a0 = a; s0 = s; l0 = l;
    o->front_us = (double)(f >= f0 ? f - f0 : f) * 1e-3; f0 = f; o->back_us = (double)(b >= b0 ? b - b0 : b) * 1e-3; b0 = b; o->one_of = late_.n;
    __atomic_store_n(&way_new, 1, __ATOMIC_RELAXED);
    return o->packets > 0;
}
static void *reader(void *arg) {
    late_init(&late_); late_cpu = thread_ns(); late_dec = 0; pro59 = 0; front_ns = back_ns = 0;
    (void)arg; pin(reader_core); rt_prio(10);
    int64_t t_fill = 0; last_frame_ns = mono_ns();
    static uint8_t buf[16384];
    ardsp_tb3_t tb3; memset(&tb3, 0, sizeof tb3);
    if (getenv("ARDSP_V3HI")) tb3.hi = (uint64_t)strtoull(getenv("ARDSP_V3HI"), NULL, 0) << 32;   // (test: the radio clock as if N x 10.7 s had gone by)
    uint32_t last_seq = 0; int have = 0;
    uint32_t prev_end = 0; int have_end = 0;                           // (the gap statistics below)
    uint64_t lat_hi = 0; uint32_t lat_last_e = 0;                      // (AA_LATDBG: radio stamps made 64-bit)
    while (running) {
        if (stall_ms > 0) {                                            // (the stall guard above: never asleep for long)
            struct pollfd pf = {sfd, POLLIN, 0};
            const int pr = poll(&pf, 1, 50);
            if (pr == 0 || (pr < 0 && errno == EINTR)) { stall_check(mono_ns(), &t_fill); continue; }
        }
        ssize_t r = read(sfd, buf, sizeof buf);
        const int64_t t_rd = aa_lat_on ? aa_lat_ns() : 0;              // (AA_LATDBG: when the frame came in)
        if (r < 0) { if (errno == EINTR || errno == EAGAIN) continue; perror("read"); running = 0; break; }
        if (r < (ssize_t)(sizeof(struct arlink_sock_rec) + 46)) continue;
        if (stall_ms > 0) {
            const int64_t tn = mono_ns();
            if (stall_test_drop(tn)) { stall_check(tn, &t_fill); continue; }
            if (stall_fresh) {                                         // (frames again after a stall: the time base afresh)
                fprintf(stderr, "aa: the stream is back after %.2f s\n", (double)(tn - last_frame_ns) * 1e-9);
                stall_fresh = 0; have = 0; memset(&tb3, 0, sizeof tb3); have_end = 0;
            }
            last_frame_ns = tn;
        }
        const uint8_t *p = buf + sizeof(struct arlink_sock_rec);
        size_t len = (size_t)r - sizeof(struct arlink_sock_rec);
        if (sample_dma && fusion_on) { reader_fusion(p, len, t_rd); continue; }
        if (sample_dma) {
            pro59 = len >= 78 && !memcmp(p, "AAD1", 4) && p[24] == 59 && fast_live() && aa_fast_inline();
            if (!pro59) { reader_dma(p, len, t_rd, &last_seq, &have); continue; }
            struct arlink_sock_rec sr; memcpy(&sr, buf, sizeof sr);
            const int64_t t0 = mono_ns(); if ((int64_t)sr.rx_ns > t0 || t0 - (int64_t)sr.rx_ns > 2000000000) sr.rx_ns = 0;   // (no such clock: nothing is old)
            way_packet((int64_t)sr.rx_ns, p, len);
            struct pollfd more = {.fd = sfd, .events = POLLIN};
            if (late_due(&late_)) {
                const int64_t c = thread_ns(); const unsigned long d = late_.c_all - late_.c_shed - late_.c_late;
                const int was = late_.n; const double took = (double)(c - late_cpu) * 1e-3;
                late_look(&late_, took, d - late_dec); late_cpu = c; late_dec = d;
                __atomic_store_n(&front_ns, front_ns + (int64_t)(took * 1e3), __ATOMIC_RELAXED);
                if (late_.n != was) fprintf(stderr, "aa: decoder: %.0f us a frame of 272: one field of %d decoded\n", late_.cost_us, late_.n);
            }
            if (have && __atomic_load_n(&diag_state, __ATOMIC_ACQUIRE) != 1 && !rec_f
                && !late_take(&late_, t0, (int64_t)sr.rx_ns, late_ask(&late_, t0, (int64_t)sr.rx_ns) && poll(&more, 1, 0) > 0)) {
                if (last_field_ns && !late_.late) last_field_ns = t0;  // (aa_get_status: left out on purpose, the samples do come)
                last_seq = le32(p + 4);
                continue;
            }
            reader_dma(p, len, t_rd, &last_seq, &have);
            { int pal; uint64_t fresh; int64_t b; const int st = aa_fast_now(&pal, &fresh, &b); late_field(&late_, st == 2, pal, fresh); __atomic_store_n(&back_ns, b, __ATOMIC_RELAXED); }
            continue;
        }
        if (memcmp(p, "AAS3", 4)) continue;                    // the analog image's frame format 3 only
        uint32_t seq = le32(p + 4), nl = le32(p + 8);
        if (aa_lat_on >= 2) {                                  // AA_LATDBG=2: the driver's own time of the transfer too
            struct arlink_sock_rec sr; memcpy(&sr, buf, sizeof sr);
            aa_lat_rec_t *lr = aa_lat_new(AA_LAT_USB);
            if (lr) { lr->i = (int32_t)nl; lr->v[0] = (int64_t)sr.rx_ns; lr->v[1] = t_rd; lr->v[2] = seq; lr->v[3] = le32(p + 12); lr->v[4] = le32(p + 16); lr->v[5] = r; }
        }
        r_frames++; r_bytes += (uint64_t)r;
        if (have && seq != last_seq + 1) r_lost += seq - last_seq - 1;
        last_seq = seq; have = 1;
        if (nl < 2 || nl > 253 || len < 46 + 32 * (size_t)nl) continue;
        if (rec_f) {                                                 // raw recording on request (hook "rec", below)
            // (before the queue test: a recording holds the stream as the radio sent it, also frames this receiver drops)
            uint32_t hdr[8]; rec_header(hdr, p, seq, nl);
            fwrite(hdr, 4, 8, rec_f); fwrite(p + 46, 32, nl, rec_f);
            if (--rec_left <= 0) { FILE *t_ = rec_f; rec_f = NULL; fclose(t_); rename(AA_HOOK "rec.tmp", AA_HOOK "rec.bin"); }
        }
        if (__atomic_load_n(&diag_state, __ATOMIC_ACQUIRE) == 1) diag_frame(p, seq, nl);   // (also before the queue test)
        uint64_t hs = head_seq;
        // Behind (the queue is full): this frame is dropped before it touches the time base; the hole it leaves
        // is filled with empty samples when the next frame is taken (pl.fill), so the timing stays exact.
        if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= (uint64_t)qn - 1) { r_dropped++; continue; }
        block_t *b = &q[hs % QN];
        memcpy(b->ln, p + 46, 32 * (size_t)nl);
        tb3.mode = p[24]; tb3.ant = p[26] & 1;                       // (the receive chain this frame is from: modes 23, 25, 27)
        tb3.perline = (p[26] >> 1) & 1;                              // (per-line diversity: the chain after each line pause, byte 40)
        tb3.plmask = (p[26] & 2) ? 0x100 | p[40] : 0;               // (per line: byte 40 bit k = the chain after line pause k + 1)
        r_antb += p[26] & 1; last_ant = p[26] & 1;
        {
            uint32_t nb = 0;
            if (!tb3.perline) { nb = (p[26] & 1) ? nl : 0; r_lines += nl; r_linesb += nb; }   // (per line: counted after the plan)
        }
        rxl_frame(p);                                                 // (reception log: the antenna probe)
        if (fw_level != p[27]) fw_level = p[27];                    // (0 from images without a feature level)
        {   // gaps between stream frames (the radio's USB queue was full, or a request was being served)
            const uint32_t g = le32(p + 16) - prev_end;
            if (have_end && g > 24000u && g < 400000000u) { r_gaps++; r_gap_us += g / 400; }
            prev_end = le32(p + 12); have_end = 1;
        }
        ardsp_v3plan_t pl;
        const int bn = ardsp_v3_plan(dsp, &tb3, b->ln, (int)nl, le32(p + 12), &pl, BLK);
        if (tb3.perline) {                                             // (per-line diversity: lines from B, the chain now)
            uint32_t nb = 0; for (uint32_t L = 0; L < nl; L++) nb += pl.chl[L];
            r_lines += nl; r_linesb += nb; last_ant = pl.chl[nl - 1];
        }
        for (int left = pl.fill; left > 0 && running; ) {               // empty blocks for a hole in the stream
            if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= (uint64_t)qn - 1) { usleep(200); continue; }
            block_t *g = &q[hs % QN];
            g->n = left > BLK ? BLK : left; left -= g->n; g->seq = seq;
            g->start = ardsp_ring_reserve(dsp, g->n);
            memset(g->lt, 0, sizeof g->lt);
            ardsp_ring_fill_empty(dsp, g->start, g->n);
            __atomic_store_n(&g->state, 2, __ATOMIC_RELEASE);
            __atomic_store_n(&head_seq, ++hs, __ATOMIC_RELEASE);
            block_done(hs - 1);                                         // (AA_WAKE: the tracker may wait for it)
            r_filled++;
        }
        if (b != &q[hs % QN]) { block_t *b2 = &q[hs % QN]; memcpy(b2->ln, b->ln, 32 * (size_t)nl); b = b2; }
        b->pl = pl; b->n = bn; b->dma = 0;
        b->start = b->n > 0 ? ardsp_ring_reserve(dsp, b->n) : 0;          // the worker writes straight into the ring
        b->seq = seq;
        if (aa_lat_on) {                                             // radio stamps as 64-bit cycle counts
            const uint32_t e = le32(p + 12), s0 = le32(p + 16);
            if (e < lat_last_e) lat_hi += 1ull << 32;
            lat_last_e = e;
            b->lt[0] = t_rd; b->lt[1] = aa_lat_ns(); b->lt[2] = b->lt[3] = 0;
            b->lt[4] = (int64_t)(lat_hi | e); b->lt[5] = b->lt[4] - (int64_t)(uint32_t)(e - s0); b->lt_nl = (int)nl;
        }
        __atomic_store_n(&b->state, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&head_seq, hs + 1, __ATOMIC_RELEASE);
        work_queued();                                                  // (AA_WAKE: a sleeping worker takes it)
    }
    return NULL;
}
// demod workers: FM-demodulate planned frames; any worker takes any frame
static void *worker(void *arg) {
    // (sample path DMA with the plan in the reader (mode 29): the plan takes most of core 3, and a worker there, starved
    // by it, would hold up the frames after its own; that worker goes to core 0, with the tracker. With the plan in its
    // own thread (the timeline modes) core 3 has only the reader left: the worker stays there. AA_DMA_W3CORE3=0 / 1.)
    { const int c = 1 + (int)(intptr_t)arg; const char *e = getenv("AA_DMA_W3CORE3"); const int w3c3 = e ? atoi(e) != 0 : plan_thread;
      // (AA_DMA_WCORES=a,b,c (sample path DMA): worker 1's, 2's and 3's cores as digit lists, e.g. "01,2,3"; an empty
      // or missing entry: the placement above)
      const char *wc = sample_dma ? getenv("AA_DMA_WCORES") : NULL;
      for (int i = 1; wc && i < c; i++) { wc = strchr(wc, ','); if (wc) wc++; }
      // (the one-channel grid, modes 57 / 59: the reader's evidence and timeline take 60 - 76 % of core 3 and the tracker
      // leaves ~20 % of core 0: the third worker (and a fourth, -j 4) on either, "1,2,03,03")
      // (with the plan in the reader's thread, plan_inline: core 3 is the reader's, the third worker on core 1 or 2)
      if (!wc && sample_dma && (dma_grid == 57 || dma_grid == 59) && c >= 3) wc = plan_inline ? "12" : "03";
      if (!wc || pin_list(wc)) pin(sample_dma && c == 3 && !w3c3 ? 0 : c); }
    const int wid = 1 + (int)(intptr_t)arg;
    // ahead of everything ordinary on the box (shells, loggers, network): a worker that loses its core for a few
    // milliseconds means dropped blocks. Not real-time: a worker may use its whole core, and the kernel stops
    // real-time threads that do for 50 ms in every second.
    if (!getenv("ANALOGRX_NORT")) setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -20);
    // AA_DMA_W3RT=PRIO (a test, off by default; docs/LATENCY.md "Low delay"): the third worker (and a fourth) real-time at
    // PRIO. It shares its cores with the reader and the tracker (both real-time), and as an ordinary thread it gets a
    // core only when the scheduler's balancing gives it one: a 0.4 ms frame took 2.2 ms there (and 7 - 10 ms once or
    // twice a second, box 2026-12-06), and every frame behind it waits, since the tracker takes them in order.
    if (sample_dma && wid >= 3 && getenv("AA_DMA_W3RT") && atoi(getenv("AA_DMA_W3RT")) > 0) rt_prio(atoi(getenv("AA_DMA_W3RT")));
    ardsp_v3scratch_t *sc = ardsp_v3_scratch_new();
    ardsp_dscratch_t *dsc = sample_dma ? ardsp_dma_scratch_new() : NULL;   // (sample path DMA: its stage 1's scratch)
    while (running && sc && (dsc || !sample_dma)) {
        uint64_t j = __atomic_load_n(&job_seq, __ATOMIC_ACQUIRE);
        if (j >= __atomic_load_n(&head_seq, __ATOMIC_ACQUIRE)) { if (wake_on_work) wait_for_job(); else usleep(100); continue; }
        if (!__atomic_compare_exchange_n(&job_seq, &j, j + 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) continue;
        block_t *b = &q[j % QN];
        if (aa_lat_on) { b->lt[2] = aa_lat_ns(); b->lt_w = wid; }
        if (b->n > 0) {
            if (b->dma) ardsp_dma_work(dsc, &b->dpl, b->dbuf, b->dtt, ardsp_ring_ptr(dsp, b->start));
            else ardsp_v3_work(sc, &b->pl, b->ln, ardsp_ring_ptr(dsp, b->start));
            ardsp_ring_commit(dsp, b->start, b->n);
        }
        if (aa_lat_on) b->lt[3] = aa_lat_ns();
        __atomic_store_n(&b->state, 2, __ATOMIC_RELEASE);
        block_done(j);                                                  // (AA_WAKE: wake the tracker if it waits for this one)
    }
    free(sc); free(dsc);                                                // (one per worker and run)
    return NULL;
}

// receive gain hint (firmware GAIN 0x0c5a0048); returns 0 on success
static int cur_gain = -1;
// Sweep mode (default, needs the analog image's register write request POKE 0x0c5a004a): the radio's frame program is one
// long measurement step (entry type 0x18 on user 13: user 11's synthesizer and receive word 0x9f8) instead of the
// broadcast receive. No frame detection runs in it, so the sample tap never freezes; the receiver only switches off
// for about one video line when the step restarts (every sweep_dur x 0.64 us), and the gain is fixed (0x9f8[31:24]).
static int sweep_mode = 1, sweep_ok = 0, sweep_lock = 1; static uint32_t sweep_dur = 25912;   // one NTSC field
static pthread_mutex_t req_mu = PTHREAD_MUTEX_INITIALIZER;      // radio requests come from two threads (gain, sweep control)
static int poke(int flags, int n, const uint32_t *triples, uint32_t *back) {
    uint32_t w[2 + 48], got = 0; uint8_t o[64];
    w[0] = (uint32_t)n; w[1] = (uint32_t)flags; memcpy(w + 2, triples, 12 * (size_t)n);
    // flags bit 1: no reply (the analog image's no-reply POKE). A reply costs the sample stream ~190 us (three video
    // lines), so everything written while the picture runs goes out this way.
    if (flags & 2) { pthread_mutex_lock(&req_mu); int r0 = arlink_post(0x0c5a004a, w, 8 + 12 * (uint32_t)n); pthread_mutex_unlock(&req_mu); return r0 < 0 ? r0 : 0; }
    pthread_mutex_lock(&req_mu);
    int r = arlink_request(0x0c5a004a, w, 8 + 12 * (uint32_t)n, o, sizeof o, &got, 2000);
    pthread_mutex_unlock(&req_mu);
    if (!r && back) for (int i = 0; i < n && 4 * (uint32_t)i + 4 <= got; i++) back[i] = le32(o + 4 * i);
    return r;
}
// ---- the endless step (sample path DMA, mode 59; step agent 2026-12-06, radio lab sessions/2026-12-06/fwdeep) ------
// The measurement step ends when its tick counter equals BB+0x980 and the counter does not wrap: with the length
// written below the running count (1, any time after the first tick) the step never ends. No restart: no sweep hole
// (two dark stretches of 25 us and 12 us a field), no reload of gain, synthesizer and filter words, so nothing to park
// in the vertical blanking and no hole control (sweepctl idles). 30 ms later the length register gets its field value
// back, so that any restart with the engines held gives the ordinary step again (with 1 left there, a held restart
// would restart every 77 us).
// What the host does instead of the reload:
//  - gain: BB+0x014 written directly, byte 0 = the chain on the e74 tap, byte 1 = the chain on e78 (antenna A in mode
//    59), each [7:6] the LNA state and [5:0] the attenuator: the gain table's word for the hint (gain_word); acts 1.8 us
//    after the write, a clean step, per antenna (es_hint[]). Written in the vertical blanking when the line timing is
//    live (vbi_wait), else at once. The hint register is written too (it does nothing until a restart, and then loads
//    the same word).
//  - synthesizer (a tune, an AFC move) and filter code: need a restart. One write with the engines held (POKE flags 3)
//    in the vertical blanking, the step made endless again right behind it (es_restart): one hole per change, at field
//    line ~14 when timed; where it fell is measured from the hole the demodulator reports, and the lead follows it.
//  - a channel search tunes 88 times: the ordinary step while it runs (es_leave / es_enter around it).
// The watch (es_tick, every 10 ms on the gain thread): holes seen again at a field's rate mean the step restarts (the
// first write fell on tick 0, or another program restarted it): made endless again. AA_ESTEP=0: the ordinary step
// (mode 59 as before: hole control, gain by the hint).
static int es_want; static volatile int es_on; static uint64_t es_enters, es_restarts, es_rearms, es_gain_writes, es_timed, es_untimed;
static double es_fix_t, es_lead_us = 700, es_land = 0, es_line = 14.5; static int es_land_h0 = -1; static double es_land_t;
static pthread_mutex_t es_mu = PTHREAD_MUTEX_INITIALIZER;
static int es_hint[2] = {-1, -1}, es_common = -1, es_delta[2];   // (antenna A / B: gain hints; the automatic gain's one + each antenna's own counts)
static int es_bytea = 1;                                            // (antenna A's byte of BB+0x014: the e78 chain's; B the other. AA_ES_GMAP=0: the other way)
static int gain_word(int h);
static int holes_now(void);
static int scanning(void);
static int dma_grid;
static volatile int rdiv_live;
static uint32_t es_word(void) { return (uint32_t)gain_word(es_hint[0]) << (8 * es_bytea) | (uint32_t)gain_word(es_hint[1]) << (8 * !es_bytea); }
// Sleeps until field line `line` of a coming field is lead_us away at the radio (the tracker's line timing on the
// radio's clock: the unit stamps' offset; the radio's clock against the host's: the frames' earliest arrivals, dv_off).
// 0 = slept to it; -1 = no line timing (nothing waited).
static int vbi_rt_have, vbi_rt_pol; static struct sched_param vbi_rt_sp;
static int vbi_wait(double line, double lead_us) {
    extern double ardsp_rdiv_off; extern unsigned long ardsp_rdiv_offn; extern int ardsp_rdiv_offj;
    if (!dsp || !dv_have_off || !rdiv_live || ardsp_rdiv_offn < 16 || ardsp_rdiv_offj) return -1;
    double t, per; int fl, pal; const int n = eng_line_timing(&t, &per, &fl, &pal);
    if (!n || fl < 0 || per < 20000 || per > 32000) return -1;
    const double field = (pal ? 312.5 : 262.5) * per;
    const int64_t now_c = (int64_t)((double)aa_lat_ns() * 0.4) - dv_off;
    double d = (double)(int32_t)((uint32_t)(int64_t)llround(t + ardsp_rdiv_off - 48.0 + (line - (double)fl) * per) - (uint32_t)now_c) - lead_us * 400.0;   // (cycles to go)
    d = fmod(d, field); if (d < 0) d += field;
    // (the last stretch at a real-time priority: at 80 % of the four cores this thread otherwise woke up to 3 ms late,
    // +-45 lines on the capture of 2026-12-06)
    struct sched_param sp0, sp1; int pol0 = 0; const int have = !getenv("ANALOGRX_NORT") && !pthread_getschedparam(pthread_self(), &pol0, &sp0);
    if (have) { memset(&sp1, 0, sizeof sp1); sp1.sched_priority = 12; pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp1); }
    usleep((useconds_t)(d / 400.0));
    vbi_rt_have = have; vbi_rt_pol = pol0; vbi_rt_sp = sp0;
    return 0;
}
static void vbi_done(void) { if (vbi_rt_have) { pthread_setschedparam(pthread_self(), vbi_rt_pol, &vbi_rt_sp); vbi_rt_have = 0; } }   // (after the write that vbi_wait timed)
// (es_mu held) the gain words as they are now: BB+0x014, and the hint for a restart
static void es_gain_out(int timed) {
    if (es_hint[0] < 0 || es_hint[1] < 0) return;
    const uint32_t t[6] = {0x014, es_word(), 0xffffu, 0x9f8, (uint32_t)(es_common >= 0 ? es_common : es_hint[0]) << 24, 0xff000000u};
    if (timed) { if (!vbi_wait(4.0, es_lead_us)) es_timed++; else es_untimed++; }
    poke(2, 2, t, NULL); vbi_done(); es_gain_writes++;
}
// A write that needs the step's restart (n triples, or none: only the restart), the step endless again behind it
static int es_land_n; static double es_land_abs, es_land_max;         // (timed restarts whose hole was seen: count, sum and largest |lines from the target|)
static int es_rf, es_rf_narrow; static double es_rf_mhz;          // (rx_move: the demodulator is told at the restart, after the wait)
// The LO without a restart (fwre2, radio lab 2026-12-06 s2): BB+0x000[31:16] / 0x004[23:0] hold the synthesizer word the
// last restart loaded, in 0x908 / 0x90c's format; a write to 0x004's fraction bytes in the endless step retunes the LO at
// once, no hole, no band search (the VCO band stays: only inside one integer step of 20 MHz and within es_lo_span kHz of
// the LO the last restart loaded; else a held restart as before). 0x90c is written with it, so a later restart loads the
// same LO. lo_word_khz: the LO last written to 0x908 / 0x90c; es_band_khz: the one the last held restart loaded.
static int lo_word_khz = -1, es_band_khz = -1, es_lo_span = 3000, es_lo_on = 1; static uint64_t es_lo_moves, es_lo_held;
// The channel filter without a restart (fwdeep): BB+0x010[31:29] in the endless step selects the filter alone, the tap
// rate stays (code 4: 5 = the wide +-8.7 MHz, 4 = +-5 MHz, 3 = +-2.5 MHz); every restart loads bw code + 1 again, so a
// restart writes es_flt once more behind it. 0 = the default (nothing written).
static volatile int es_flt; static uint64_t es_flt_writes;
static int es_flt_force = -1, es_flt_mode = 4; static double es_flt_dn = 13.0, es_flt_up = 16.0;   // (es_flt_tick: AA_ES_FLT / the "esflt" hook; the narrow mode; AUTO's levels)
static int es_gap_us = 3000, es_fix_st, es_fix2 = 1;   // (AA_ES_GAP us, AA_ES_FIX2=0: tests)
static void es_flt_env(void) {
    static int done; if (done) return; done = 1;
    if (getenv("AA_ES_FLT")) es_flt_force = atoi(getenv("AA_ES_FLT"));
    if (getenv("AA_ES_GAP")) es_gap_us = atoi(getenv("AA_ES_GAP"));
    if (getenv("AA_ES_FIX2")) es_fix2 = atoi(getenv("AA_ES_FIX2"));
    if (getenv("AA_ES_FLT_MODE")) es_flt_mode = atoi(getenv("AA_ES_FLT_MODE"));
    if (getenv("AA_ES_FLT_DN")) es_flt_dn = atof(getenv("AA_ES_FLT_DN"));
    if (getenv("AA_ES_FLT_UP")) es_flt_up = atof(getenv("AA_ES_FLT_UP"));
    if (es_flt_mode < 1 || es_flt_mode > 5) es_flt_mode = 4;
}
static void es_filter(int mode);
static int es_restart(int n, const uint32_t *tr) {
    uint32_t t[3 * 5]; int k = 0;
    for (int i = 0; i < 3 * n && i < 9; i++) t[k++] = tr[i];
    t[k++] = 0x980; t[k++] = sweep_dur; t[k++] = 0xffffu;
    if (es_hint[0] >= 0) { t[k++] = 0x9f8; t[k++] = (uint32_t)(es_common >= 0 ? es_common : es_hint[0]) << 24; t[k++] = 0xff000000u; }
    pthread_mutex_lock(&es_mu);
    const int timed = !vbi_wait(es_line, es_lead_us);
    const int h0 = holes_now();
    if (es_rf) { es_rf = 0; ardsp_set_rxfilter_at(dsp, es_rf_narrow, es_rf_mhz, h0 + 1); }   // (its place: this restart's hole; unseen, field line 19 after it)
    // (with replies: the DMA stream does not pay for one, and the second write must not overtake the first. Without
    // them the step went on restarting after 3 of 30 restarts on 2026-12-06)
    const int r = poke(1, k / 3, t, NULL);
    vbi_done();
    // (The length write must find the restarted step past its first tick, and the restart's reply is there before
    // that: with the write 0.2 - 0.6 ms behind the restart the step went on restarting - every 77 us until the length
    // was back 30 ms later, then at every field until the watch made it endless again a second later: after 18 of
    // 26 tunes back to a channel, live 2026-12-11; with 3 ms between the two, 2 of 45 (8 ms: no better). The six
    // restarts whose write happened to take 2.7 - 3.9 ms all held.)
    if (es_gap_us > 0) usleep(es_gap_us);
    const int fl = es_flt;
    const uint32_t a[9] = {0x980, 1, 0xffffu, 0x014, es_hint[0] >= 0 && es_hint[1] >= 0 ? es_word() : 0, es_hint[0] >= 0 && es_hint[1] >= 0 ? 0xffffu : 0,
                           0x010, (uint32_t)fl << 29, 0xe0000000u};
    const int r2 = poke(0, fl ? 3 : 2, a, NULL);
    if (!r) es_band_khz = lo_word_khz;
    if (r || r2) fprintf(stderr, "aa: endless step: restart -> %d, length write -> %d\n", r, r2);
    es_fix_t = now_s() + 0.03; es_fix_st = 0; es_on = 1; es_restarts++;
    if (timed) { es_land_h0 = h0; es_land_t = now_s(); } else es_land_h0 = -1;
    pthread_mutex_unlock(&es_mu);
    return r;
}
static void es_enter(const char *why) {
    pthread_mutex_lock(&es_mu);
    if (cur_gain >= 0) { es_common = cur_gain; for (int x = 0; x < 2; x++) { const int h = cur_gain + es_delta[x]; es_hint[x] = h < 0 ? 0 : h > 97 ? 97 : h; } }
    pthread_mutex_unlock(&es_mu);
    es_restart(0, NULL); es_enters++;
    fprintf(stderr, "aa: endless step (%s): the step no longer restarts; gain by BB+0x014 (antenna A byte %d), a tune by one held restart\n", why, es_bytea);
}
static int rx_narrow, wide_code;
// An LO move by a direct write (above), timed to field line es_line like a restart; the demodulator's levels move at
// that line (ardsp_set_rxfilter_line). 0 = written; -1 = not possible here (the caller restarts).
static int place_tell;   // (AA_PLACE: the fast decoder told of each direct LO move, aa_fast_lo_shift; AA_PLACE_TELL=0 not)
static int es_lo_direct(int lo_khz, double shift_mhz) {
    if (!es_on || !es_lo_on || es_band_khz < 0 || lo_khz < 4900000 || lo_khz > 6100000) return -1;
    const uint64_t n = (uint64_t)lo_khz * 16777216ull / 20000ull, nb = (uint64_t)es_band_khz * 16777216ull / 20000ull;
    if ((n >> 24) != (nb >> 24) || abs(lo_khz - es_band_khz) > es_lo_span) return -1;
    const uint32_t fr = (uint32_t)(n & 0xffffffu), w = ((fr >> 16) & 255u) | ((fr >> 8) & 255u) << 8 | (fr & 255u) << 16;
    const uint32_t t[6] = {0x004, w, 0x00ffffffu, 0x90c, w, 0x00ffffffu};
    pthread_mutex_lock(&es_mu);
    const int timed = !vbi_wait(es_line, es_lead_us);
    ardsp_set_rxfilter_line(dsp, rx_narrow, shift_mhz, timed ? (int)lrint(es_line) : -1);
    if (place_tell && fast_live()) aa_fast_lo_shift(shift_mhz, timed ? (int)ceil(es_line) : -1);
    if (place_tell && getenv("AA_PLACE_DEBUG")) { double lt, lp; int fl = -1, pl = 0; eng_line_timing(&lt, &lp, &fl, &pl); fprintf(stderr, "aa: LO write %+.3f MHz: timed %d, decoder field line %d, at %.4f\n", shift_mhz, timed, fl, now_s()); }
    const int r = poke(0, 2, t, NULL);
    vbi_done();
    if (!r) { lo_word_khz = lo_khz; es_lo_moves++; }
    else if (place_tell && fast_live()) aa_fast_lo_shift(-shift_mhz, -1);   // (the write failed: the decoder told back at once)
    pthread_mutex_unlock(&es_mu);
    if (r) fprintf(stderr, "aa: endless step: direct LO write -> %d\n", r);
    return r ? -1 : 0;
}
// The filter select (above): mode 0 / wide_code + 1 = the default, else written un-held in the blanking
static void es_filter(int mode) {
    if (!es_on) { es_flt = mode == wide_code + 1 ? 0 : mode; return; }
    const int m = mode ? mode : wide_code + 1;
    const uint32_t t[3] = {0x010, (uint32_t)m << 29, 0xe0000000u};
    pthread_mutex_lock(&es_mu);
    vbi_wait(es_line, es_lead_us);
    const int r = poke(0, 1, t, NULL);
    vbi_done();
    es_flt = m == wide_code + 1 ? 0 : m; es_flt_writes++;
    pthread_mutex_unlock(&es_mu);
    fprintf(stderr, "aa: endless step: channel filter BB+0x010[31:29] = %d (%s) -> %d\n", m, m == wide_code + 1 ? "wide" : m == 4 ? "+-5 MHz" : m == 3 ? "+-2.5 MHz" : "?", r);
}
static void es_leave(const char *why) {
    pthread_mutex_lock(&es_mu);
    if (es_on) {
        const uint32_t t[3] = {0x980, sweep_dur, 0xffffu};
        es_on = 0; es_fix_t = 0;
        const int r = poke(3, 1, t, NULL);
        fprintf(stderr, "aa: endless step off (%s): the ordinary step again -> %d\n", why, r);
    }
    pthread_mutex_unlock(&es_mu);
}
// per antenna, from the reader: |I| + |Q| of every 16th read of each unit, and the reads at a rail
static double pa_amp[2], pa_clip_pct[2]; static uint64_t pa_n[2];   // (the last 50 ms: amplitude (as ardsp's, |I| + |Q| x pi / 4), % of reads at a rail, reads)
static void pa_tick(void) {
    static uint64_t ps[2], pc[2], pk[2];
    for (int x = 0; x < 2; x++) {
        const uint64_t s_ = pa_sum[x], c_ = pa_cnt[x], k_ = pa_clip[x], dc = c_ - pc[x];
        pa_n[x] = dc;
        if (dc >= 16) { pa_amp[x] = (double)(s_ - ps[x]) / (double)dc * 0.7854; pa_clip_pct[x] = 100.0 * (double)(k_ - pk[x]) / (double)dc; }
        ps[x] = s_; pc[x] = c_; pk[x] = k_;
    }
}
// Each antenna's own gain (AA_PG; see es_pg_tick). es_delta[x]: counts above the automatic gain's hint.
static int pg_mode = 0; static double pg_floor = 24.0; static int pg_max = 12; static double pg_band = 1.2589;   // (AA_PG_BAND: dB, as a ratio)
static void es_set_common(int hint, int timed) {
    pthread_mutex_lock(&es_mu);
    es_common = hint;
    for (int x = 0; x < 2; x++) { int h = hint + es_delta[x]; es_hint[x] = h < 0 ? 0 : h > 97 ? 97 : h; }
    if (es_on) es_gain_out(timed);
    pthread_mutex_unlock(&es_mu);
}
// Each antenna's own gain (AA_PG, off by default; pg_mode 1 "floor": an antenna that reads under pg_floor at the
// automatic gain's hint gets its own counts above it, up to pg_max, until it reads pg_floor (and loses them again when
// it reads over 1.8 x that); 2 "equal": each antenna brought to the automatic gain's target (55) on its own, whatever
// the other reads). An antenna's amplitude: its own reads of the last 50 ms when it had 1000 or more, else the radio's
// AUTO level for it (mean power of its probes). Every 0.25 s; at a rail on over 1 % of its reads: 6 counts down at once.
// The radio's AUTO compares the two levels as they are read, so every count of difference moves its decision by 1 dB
// towards the antenna with more gain: "floor" keeps that to the case where the weaker antenna would otherwise sink
// into the converter's steps; "equal" is for measurements.
static int fixed_gain;
static void es_pg_tick(void) {
    static double t_last; static int over[2];
    if (!pg_mode || !es_on || es_common < 0 || fixed_gain >= 0 || es_fix_t > 0) return;
    const double now = now_s(); if (now - t_last < 0.25) return;
    t_last = now;
    int nd[2] = {es_delta[0], es_delta[1]};
    for (int x = 0; x < 2; x++) {
        double a = -1;
        if (pa_n[x] >= 64) a = pa_amp[x];
        else if (d53_lv_ok() && d53_lab[x] >= 1) a = sqrt(d53_lab[x]);
        if (a < 0) continue;
        if (pa_n[x] >= 64 && pa_clip_pct[x] > 1.0) { nd[x] -= 6; over[x] = 0; }
        else if (pg_mode == 2) {
            // (a dead band of 22 .. 100 around the target 55 (-8 / +5 dB) is wide enough for mode 59's measurements; the
            // pair stream reads both antennas at once and B 6 dB under A stayed there (bench p10, B 24 / A 49): there
            // +-AA_PG_BAND dB, default 2)
            const double lo = fusion_on ? 55.0 / pg_band : 22.0, hi = fusion_on ? 55.0 * pg_band : 100.0;
            if (a < lo || a > hi) nd[x] += (int)lrint(20.0 * log10(55.0 / (a > 1 ? a : 1)) / 1.05);
        } else {
            if (a < 0.8 * pg_floor) nd[x] += (int)ceil(20.0 * log10(pg_floor / (a > 1 ? a : 1)) / 1.05);
            else if (nd[x] > 0 && a > 1.8 * pg_floor) { if (++over[x] >= 4) { nd[x] -= (int)floor(20.0 * log10(a / (1.3 * pg_floor)) / 1.05); over[x] = 0; } }
            else over[x] = 0;
            if (nd[x] < 0) nd[x] = 0;
        }
        if (nd[x] > pg_max) nd[x] = pg_max;
        if (nd[x] < -pg_max) nd[x] = -pg_max;
        if (es_common + nd[x] > 97) nd[x] = 97 - es_common;
        if (es_common + nd[x] < 0) nd[x] = -es_common;
    }
    if (nd[0] != es_delta[0] || nd[1] != es_delta[1]) {
        if (cfg.verbose) fprintf(stderr, "aa: antenna gains: A %+d B %+d counts on hint %d (amplitude A %.0f B %.0f, levels A %.0f B %.0f)\n", nd[0], nd[1], es_common, pa_amp[0], pa_amp[1], d53_lab[0], d53_lab[1]);
        es_delta[0] = nd[0]; es_delta[1] = nd[1];
        es_set_common(es_common, 1);
    }
}
static void rx_move(int narrow, int afc);
static int afc_khz, rx_narrow;
static void es_tick(void) {
    static double t_h; static int h_last, h_n, h_sub[5], h_k; static double t_rearm;
    const double now = now_s();
    if (!es_want) return;
    if (debug_hooks) {                                                  // ("esd": "dA dB", each antenna's counts above the automatic gain's hint; "eslog": 1 = a line every 0.5 s)
        static double t_hk, t_lg; static int lg;
        if (now - t_hk >= 0.1) {
            t_hk = now;
            FILE *f = fopen(AA_HOOK "esd", "r");
            if (f) { int a = 0, b = 0; if (fscanf(f, "%d %d", &a, &b) == 2 && (a != es_delta[0] || b != es_delta[1])) { es_delta[0] = a; es_delta[1] = b; if (es_common >= 0) es_set_common(es_common, 0); fprintf(stderr, "esl | deltas A %+d B %+d\n", a, b); } fclose(f); }
            f = fopen(AA_HOOK "eslog", "r"); lg = f != NULL; if (f) fclose(f);
            f = fopen(AA_HOOK "esflt", "r");                            // ("esflt": "C [M]", the channel filter choice 0 / 1 / 2 (-1: the setting) [and the narrow mode], es_flt_tick)
            if (f) { int k = -1, m = 0; const int got = fscanf(f, "%d %d", &k, &m); fclose(f); unlink(AA_HOOK "esflt"); if (got >= 1) { es_flt_env(); es_flt_force = k; if (got == 2 && m >= 1 && m <= 5 && m != es_flt_mode) { es_flt_mode = m; if (es_flt) es_filter(m); } fprintf(stderr, "esl | channel filter choice %d mode %d (hook) at %.3f\n", k, es_flt_mode, now); } }
            f = fopen(AA_HOOK "esafc", "r");                            // ("esafc": kHz, one LO move by that much, as an AFC move (a held restart))
            if (f) { int k = 0; const int ok = fscanf(f, "%d", &k) == 1; fclose(f); unlink(AA_HOOK "esafc"); if (ok && k && es_on) { fprintf(stderr, "esl | LO move %+d kHz (hook) at %.3f\n", k, now); rx_move(rx_narrow, afc_khz + k); } }
        }
        if (lg && now - t_lg >= 0.5) {
            t_lg = now; ardsp_stats_t st; eng_stats(&st);
            fprintf(stderr, "esl | %.2f on %d gain %d A %d B %d word %04x | amp A %.1f (%llu) B %.1f (%llu) rail A %.2f B %.2f | probe A %.0f B %.0f | st amp %.1f A %.1f B %.1f clip %.1f cn %.1f sync %.3f lock %d pic %d | holes %d\n",
                    now, es_on, cur_gain, es_hint[0], es_hint[1], es_hint[0] >= 0 && es_hint[1] >= 0 ? es_word() : 0, pa_amp[0], (unsigned long long)pa_n[0], pa_amp[1], (unsigned long long)pa_n[1], pa_clip_pct[0], pa_clip_pct[1],
                    d53_lab[0], d53_lab[1], st.amp, st.amp_ch[0], st.amp_ch[1], st.clip_pct, st.cn_db, st.sync_mhz, st.locked, st.solid && st.lev_ok, holes_now());
        }
    }
    if (scanning()) { if (es_on) es_leave("channel search"); return; }
    if (!es_on) { if (cur_gain >= 0) es_enter(es_enters ? "again" : fusion_on ? "mode 61" : "mode 59"); return; }
    if (es_fix_t > 0 && now >= es_fix_t) {                              // (the length register back to a field, the gain words once more)
        pthread_mutex_lock(&es_mu);
        if (es_fix_t > 0 && es_on) {
            // (Then once more, without a restart: 10 ms later the length 1 again, 30 ms after that the field's again.
            // A step that the first length write caught on tick 0 - it then restarts every 77 us - runs on as an
            // ordinary step from the field's length written here, is 130 ticks old 10 ms later and endless from that
            // write; a step that was endless already is past both lengths and takes no notice. Before, the watch
            // below found such a step by its holes a second or two later and restarted it: 2 of 45 tunes with the
            // 3 ms of es_restart, 18 of 26 without.)
            if (es_fix_st == 1) { const uint32_t t[3] = {0x980, 1, 0xffffu}; poke(0, 1, t, NULL); es_fix_st = 2; es_fix_t = now + 0.03; }
            else {
                const uint32_t t[6] = {0x980, sweep_dur, 0xffffu, 0x014, es_hint[0] >= 0 && es_hint[1] >= 0 ? es_word() : 0, es_hint[0] >= 0 && es_hint[1] >= 0 ? 0xffffu : 0};
                poke(0, 2, t, NULL);
                if (es_fix_st == 0 && es_fix2) { es_fix_st = 1; es_fix_t = now + 0.01; } else { es_fix_st = 0; es_fix_t = 0; }
            }
        }
        pthread_mutex_unlock(&es_mu);
        t_h = now; h_last = holes_now(); h_n = 0; memset(h_sub, 0, sizeof h_sub);
    }
    if (es_land_h0 >= 0) {                                              // (where the timed restart's hole fell)
        float fl; int valid, pal; double pos; const int c = eng_hole(&fl, &valid, &pal, &pos);
        if (c != es_land_h0) {
            if (c == es_land_h0 + 1 && valid) {
                const double fln = pal ? 312.5 : 262.5; double e = fl - es_line; if (e > fln / 2) e -= fln; if (e < -fln / 2) e += fln;
                es_land = e;
                es_land_n++; es_land_abs += fabs(e); if (fabs(e) > es_land_max) es_land_max = fabs(e);
                if (fabs(e) < 60) { es_lead_us += (es_land_n <= 3 ? 0.6 : 0.25) * e * (pal ? 64.0 : 63.556); if (es_lead_us < 0) es_lead_us = 0; if (es_lead_us > 4000) es_lead_us = 4000; }
            }
            es_land_h0 = -1;
        } else if (now - es_land_t > 0.2) es_land_h0 = -1;
    }
    if (es_fix_t > 0) return;
    {   // the watch: holes at a field's rate = the step restarts
        // (At a field's rate through the whole second: 5 or more in each fifth of it, 30 in all. Counted over the
        // second alone, the bursts of dark stretches the fast decoder reports while the level settles on an empty
        // channel - 20 in 40 ms, none after - passed for a restarting step: a restart for nothing after 28 of 150
        // tunes to an empty channel, 0 of 151 to one with a picture, live 2026-12-11. And no more than 16 in a
        // fifth - a field's rate is 10 or 12: a signal that flickers at the edge of a channel gave 184 a second.)
        const int c = holes_now();
        if (now - t_h >= 0.2) {
            h_sub[h_k++ % 5] = c - h_last; h_last = c; t_h = now;
            int even = 1; h_n = 0;
            for (int i = 0; i < 5; i++) { h_n += h_sub[i]; if (h_sub[i] < 5 || h_sub[i] > 16) even = 0; }
            if (even && h_n >= 30 && now - t_rearm > 2.0) {
                memset(h_sub, 0, sizeof h_sub);
                t_rearm = now; es_rearms++;
                fprintf(stderr, "aa: endless step: %d sweep holes in the last second (the step restarts): made endless again (%llu times)\n", h_n, (unsigned long long)es_rearms);
                es_restart(0, NULL);
            }
        }
    }
}
static int set_gain(int hint, int flags) {
    if (sweep_ok && es_on) {                                         // (the endless step: the gain words themselves)
        es_set_common(hint, !(flags & 1));
        if (cfg.verbose || (flags & 1)) fprintf(stderr, "aa: gain hint 0x%02x (endless step: BB+0x014 <- 0x%04x)\n", hint, es_word());
        cur_gain = hint;
        return 0;
    }
    if (sweep_ok) {
        const uint32_t t[3] = {0x9f8, (uint32_t)hint << 24, 0xff000000u}; uint32_t back[1] = {0};
        int r = poke(flags & 1 ? 0 : 2, 1, t, back);                // (flags 1: the first one, with its register read back)
        // (the automatic gain's own changes, a few a minute with a signal, only when verbose)
        if (cfg.verbose || r || (flags & 1)) fprintf(stderr, "aa: gain hint 0x%02x (sweep step) -> %d, reg9f8=0x%08x\n", hint, r, back[0]);
        if (!r) cur_gain = hint;
        return r;
    }
    uint8_t in[8] = {(uint8_t)hint, 0, 0, 0, (uint8_t)flags, 0, 0, 0}, o[16]; uint32_t got = 0;
    pthread_mutex_lock(&req_mu);
    int r = arlink_request(0x0c5a0048, in, 8, o, sizeof o, &got, 2000);
    pthread_mutex_unlock(&req_mu);
    if (cfg.verbose || r || (flags & 1))
        fprintf(stderr, "aa: gain hint 0x%02x flags %d -> %d, reg9e0=0x%08x e30=0x%08x e34=0x%08x\n", hint, flags, r,
                got >= 12 ? le32(o) : 0, got >= 12 ? le32(o + 4) : 0, got >= 12 ? le32(o + 8) : 0);
    if (!r) cur_gain = hint;
    return r;
}

// Debug hook "req": a radio request on demand while the receiver runs. /tmp/analogascention-req holds "REQID_HEX B0 B1 ..."
// (payload bytes, hex); the reply goes to /tmp/analogascention-rep.bin as i32 status, u32 length, bytes. The request
// file is renamed to .done.
static void request_if_asked(void) {
    FILE *f = fopen(AA_HOOK "req", "r");
    if (!f) return;
    static uint8_t in[1024], out[8192];
    unsigned req = 0, v; uint32_t n = 0, got = 0;
    if (fscanf(f, "%x", &req) == 1) while (n < sizeof in && fscanf(f, "%x", &v) == 1) in[n++] = (uint8_t)v;
    fclose(f);
    rename(AA_HOOK "req", AA_HOOK "req.done");
    if (!req) return;
    pthread_mutex_lock(&req_mu);
    int32_t r = arlink_request(req, in, n, out, sizeof out, &got, 3000);
    pthread_mutex_unlock(&req_mu);
    FILE *o = fopen(AA_HOOK "rep.tmp", "wb");
    if (o) { fwrite(&r, 4, 1, o); fwrite(&got, 4, 1, o); fwrite(out, 1, got > sizeof out ? sizeof out : got, o); fclose(o); rename(AA_HOOK "rep.tmp", AA_HOOK "rep.bin"); }
}

// Debug hook "rec", raw recording while the receiver runs (the stream as the radio sends it, so with its
// line-synchronous timing): /tmp/analogascention-rec holding the number of frames -> /tmp/analogascention-rec.bin.
// Per frame: 8 u32 (magic "AAR3", sequence number, lines, end and start stamps in radio cycles, header word 5, stream
// mode | burst index << 8 | receive chain << 16, header word 7), then the frame's lines of 16 u16 (a stamp and 15
// I/Q reads); the format build/rxfile reads.
static void record_if_asked(void) {
    if (rec_f) return;
    FILE *f = fopen(AA_HOOK "rec", "r");
    if (!f) return;
    int n = 0; if (fscanf(f, "%d", &n) != 1) n = 2600;
    fclose(f); unlink(AA_HOOK "rec");
    FILE *o = fopen(AA_HOOK "rec.tmp", "wb");
    if (o) { rec_left = n > 0 && n < 400000 ? n : 2600; rec_f = o; }   // (DMA: ~4000 frames a second; a long one needs a sink faster than /tmp: a FIFO)
}

// Automatic gain. FM has a constant envelope and the carrier-to-noise ratio does not depend on the level (measured:
// 25 dB at amplitude 23 as at 110), so there is nothing to gain from holding a precise level, and every change
// re-arms the receiver (a ~0.2 ms hole in the samples). So: a wide dead band and patience. Lower the gain when
// samples clip or the amplitude stays above 95 for 0.15 s; raise it only when the amplitude stays under 18 for
// 0.5 s; either way go straight to amplitude ~45 (1 hint step ~ 1.2 dB) and then leave it alone for 0.5 s.
// Manual: -g HINT, the menu, or (debug hook "gain") a file /tmp/analogascention-gain holding HINT (0..127); -1 or no
// file = automatic.
#define AGC_HINT0 0x3c                       // (where every run's automatic gain starts)
// (narrow receive filter, LO AFC, stalled-step guard: see "narrow receive filter" below; called by the gain thread)
static void rx_tick(const ardsp_stats_t *st);
static void rx_fast(const ardsp_stats_t *st);
static void rx_gain_set(int hint, double amp);
static int scanning(void);                           // (a channel search is running: defined with it)
static int fixed_gain = -1, agc_hint = AGC_HINT0;
static void stall_service(void) {                 // (agc thread) the stream stall guard's request (reader: stall_check)
    if (!__atomic_exchange_n(&stall_rq, 0, __ATOMIC_ACQ_REL) || !running) return;
    const int r = stream(1);
    fprintf(stderr, "aa: no stream for %.1f s: the stream asked for again -> %d\n", (double)(mono_ns() - last_frame_ns) * 1e-9, r);
}
// ---- the radio's temperature ---------------------------------------------------------------------------------------
// The radio's aux ADC, channel 4: the NTC next to the RF front end on the VRX Pro (the stock ground firmware's
// temperature; radio lab 2026-12-06, sessions/2026-12-06/fwdeep). SET 0x020000c8 {0x8a, channel, 100} starts the
// measurement, GET 0x010000c8 {0x89, channel} gives mV in bytes 4 .. 7; the stock table (deg C, mV), linear between
// points, smoothed 0.75 old + 0.25 new as stock does. Read on the gain thread every AA_RTEMP seconds (default: 30 with
// the DMA sample path, never with the standard path, whose stream a reply interrupts; 0: never). aa_radio_temp_c: whole degrees, -1000 before the first reading.
static volatile int rtemp_dc = -10000; static int rtemp_mv, rtemp_n, rtemp_started; static double rtemp_every = 30;
static double ntc_c(double mv) {
    static const double t[12][2] = {{0, 500}, {15, 740}, {25, 900}, {40, 1076}, {50, 1193}, {65, 1370}, {75, 1440}, {85, 1510}, {95, 1570}, {105, 1660}, {115, 1700}, {125, 1740}};
    if (mv <= t[0][1]) return t[0][0];
    for (int i = 1; i < 12; i++) if (mv <= t[i][1]) return t[i - 1][0] + (t[i][0] - t[i - 1][0]) * (mv - t[i - 1][1]) / (t[i][1] - t[i - 1][1]);
    return t[11][0];
}
static void rtemp_tick(void) {
    static double t_next, c_f; static int bad;
    const double now = now_s();
    if (rtemp_every < 0) rtemp_every = sample_dma ? 30 : 0;            // (the DMA sample path: a request costs its stream nothing; the standard path's stream stops for ~190 us a reply: only when asked for)
    if (rtemp_every <= 0 || now < t_next) return;
    uint8_t o[256]; uint32_t got = 0;
    if (!rtemp_started) {                                               // (a new run: the measurement on; the first value half a second later)
        const uint8_t in[12] = {0x8a, 0, 0, 0, 4, 0, 0, 0, 100, 0, 0, 0};
        pthread_mutex_lock(&req_mu); const int r = arlink_request(0x020000c8, in, 12, o, sizeof o, &got, 1000); pthread_mutex_unlock(&req_mu);
        rtemp_started = 1; t_next = now + 0.5; c_f = 0; bad = 0;
        if (r) { fprintf(stderr, "aa: radio temperature: the ADC request -> %d (not in this radio image?): not read\n", r); rtemp_every = 0; }
        return;
    }
    const uint8_t in[8] = {0x89, 0, 0, 0, 4, 0, 0, 0};
    pthread_mutex_lock(&req_mu); const int r = arlink_request(0x010000c8, in, 8, o, sizeof o, &got, 1000); pthread_mutex_unlock(&req_mu);
    t_next = now + (rtemp_n < 3 ? 1.0 : rtemp_every);
    if (r || got < 8) { if (rtemp_n == 0) { fprintf(stderr, "aa: radio temperature: no reading (%d, %u bytes)\n", r, got); rtemp_every = 0; } return; }
    const int mv = (int)le32(o + 4);
    if (mv < 300 || mv > 2000) { if (rtemp_n == 0 && ++bad >= 5) rtemp_every = 0; return; }   // (the measurement not running yet; five times: no NTC there)
    const double c = ntc_c(mv); c_f = rtemp_n ? 0.75 * c_f + 0.25 * c : c;
    rtemp_mv = mv; rtemp_n++; rtemp_dc = (int)lrint(10.0 * c_f);
    if (rtemp_n == 1 || cfg.verbose) fprintf(stderr, "aa: radio temperature %.1f C (NTC %d mV)\n", c_f, mv);
}
static void *agc(void *arg) {
    (void)arg; pin(3);
    set_gain(fixed_gain >= 0 ? fixed_gain : agc_hint, 1);
    int hi_n = 0, lo_n = 0, sub = 0; double agc_quiet = 0;
    // (10 ms steps: the narrow filter's AUTO decision every step (rx_fast); the gain, the hooks and rx_tick every fifth,
    // 50 ms as before. A gain change is followed by 150 ms without gain decisions, no longer by a sleep: the sleep held
    // the filter decision too, 200 - 235 ms between ticks after every gain change, box log 2026-12-04)
    while (running) {
        usleep(10000);
        stall_service();
        if (sweep_ok) es_tick();
        if (sweep_ok && !scanning()) { ardsp_stats_t sf; eng_stats(&sf); rx_fast(&sf); }
        if (++sub < 5) continue;
        sub = 0;
        pa_tick();
        if (!scanning()) { rtemp_tick(); es_pg_tick(); }
        if (cfg.poll) cfg.poll(cfg.user);
        int manual = fixed_gain;
        FILE *gf = NULL;
        if (debug_hooks) { request_if_asked(); record_if_asked(); gf = fopen(AA_HOOK "gain", "r"); }
        if (gf) { char ln[64]; if (fgets(ln, sizeof ln, gf)) { long g = strtol(ln, NULL, 0); if (g >= 0 && g <= 127) manual = (int)g; } fclose(gf); }
        if (manual >= 0) {
            if (manual != cur_gain) set_gain(manual, 1);
            agc_hint = manual; hi_n = lo_n = 0;
            if (sweep_ok && !scanning()) { ardsp_stats_t st; eng_stats(&st); rx_tick(&st); }   // (filter, AFC: with a set gain too)
            continue;
        }
        ardsp_stats_t st; eng_stats(&st);
        if (sweep_ok) rx_tick(&st);
        if (sweep_ok) {
            if (now_s() < agc_quiet) continue;                         // (a change's result: see below)
            // Sweep mode: the receiver has no gain control of its own any more (the amplitude follows the received
            // level: 7 .. 64 while somebody walks about the room), and a change costs nothing: it is written without
            // a reply and takes effect at the next restart, in the vertical blanking. So follow the level: outside
            // 22 .. 100 (or clipping) for 100 ms, straight to ~55 (1.05 dB per count), then 150 ms to see the result.
            // (A narrower band, 30 .. 90, made it hunt: 280 changes in 3 minutes with the two receive chains a few dB
            // apart and somebody moving. FM does not care about the level as long as it neither clips nor vanishes.)
            // Fade (the tracker coasting on its lock: a hand over the antenna, a turn of the quad): the level is the
            // receiver's noise and says nothing about the transmitter, which comes back at about the level it left.
            // Followed all the way up (+14 a step, to 97), the gain can be 30 - 40 counts too high when the carrier
            // comes back, clipped for the 2 - 3 steps (0.4 - 0.6 s) it takes to come down (worked out from the loop,
            // not yet seen on the box: the fades tested there hold the gain). In a fade the gain goes at most 6
            // counts above the one the lock had. Heavy clipping (over 10 %: the carrier back on a raised gain) is
            // acted on at the first reading, not the second.
            static int fade_gain = -1;
            if (st.fade) { if (fade_gain < 0) fade_gain = agc_hint; } else fade_gain = -1;   // (after the fade: free again)
            hi_n = (st.clip_pct > 1 || st.amp > 100) ? hi_n + 1 : 0;
            lo_n = (st.amp < 22) ? lo_n + 1 : 0;
            if (st.clip_pct > 10) hi_n = 2;
            if (hi_n < 2 && lo_n < 2) continue;
            double amp = st.amp > 1 ? st.amp : 1;
            int step = (int)lrint(20 * log10(55.0 / amp) / 1.05);
            if (hi_n >= 2 && st.clip_pct > 10 && step > -10) step = -10;
            if (step > 14) step = 14;
            if (step < -16) step = -16;
            // (hint 97 and above all give the same gain word, 0: the loop would only wind up there; deep dive A1)
            int nh = agc_hint + step; if (nh < 0) nh = 0; if (nh > 97) nh = 97;
            if (fade_gain >= 0 && nh > fade_gain + 6) nh = fade_gain + 6 > agc_hint ? fade_gain + 6 : agc_hint;
            if (nh != cur_gain) { set_gain(nh, 0); agc_hint = nh; rx_gain_set(nh, st.amp); }
            hi_n = lo_n = 0;
            agc_quiet = now_s() + 0.15;                                // (150 ms to see the result)
            continue;
        }
        hi_n = (st.clip_pct > 2 || st.amp > 95) ? hi_n + 1 : 0;
        lo_n = (st.amp < 18) ? lo_n + 1 : 0;
        if (hi_n < 3 && lo_n < 10) continue;
        double amp = st.amp > 1 ? st.amp : 1;
        int step = (int)lrint(20 * log10(45.0 / amp) / 1.2);
        if (hi_n >= 3 && st.clip_pct > 10 && step > -10) step = -10;       // heavy clipping hides the true level
        if (step > 12) step = 12;
        if (step < -16) step = -16;
        int nh = agc_hint + step; if (nh < 0) nh = 0; if (nh > 127) nh = 127;
        if (nh != cur_gain) { set_gain(nh, 1); agc_hint = nh; }
        hi_n = lo_n = 0;
        usleep(500000);
    }
    return NULL;
}

// Line-synchronous capture (stream mode 27 of the analog image). The radio's capture loop has to pause:
// ~2 us once per video line to write its buffer back, ~6 us between USB frames, ~14 us for its main loop. Told
// where the video's sync pulses are, it takes those pauses inside the blanking: per line from 2.2 us after the
// sync's leading edge (the edge and the first half of the tip stay intact for the horizontal lock; the pause ends
// before the picture starts at 9 us), the frame end from 0.8 us before the edge, the main loop once per field at
// field line 10. Sent a few times a second, without reply; times are the radio's cycle counter (low 32 bits).
// The same message holds the receive chain to use (word 7 bits 24..25: 0 = antenna diversity, 1 = chain A, 2 =
// chain B), for an image whose frames say it understands that (feature level >= 1 in header byte 27; an older
// image ignores those bits anyway). A change goes out within 0.2 s and leaves the stream running: no restart, no
// reply.
static volatile int lsync_sent, ant_want, div_want, weak_want, hold_want;
// the weak-signal decoder's parts and the narrow filter's colour (ardsp_set_weak_decoder, ardsp_set_narrow_colour): all on
// since 0.1.0-beta4 (menu settings in the development builds before it; the owner flew with them on, 2026-12-04), each
// acting only below its C/N threshold. aa_set_weak_decoder / aa_set_narrow_colour and the debug hooks still change
// them; ARDSP_RLEV / ARDSP_CR / ARDSP_LOWSYNC / ARDSP_NCOLOUR win.
static volatile int ws_rlev = 1, ws_cr = 1, ws_lowsync = 1, ncol_want = 1;
// AA_LSYNC_LATB=N (diversity option, 0 = off, the default): the lattice sent while every stream line is a 48-cycle one
// (hold B, and PER LINE diversity), instead of AA_LSYNC_LAT. The radio's B and per-line loops take 727 + 733 cycles for
// two lines (730 a line) against chain A's 697; on a 697 lattice their pauses started ~1.5 us late and ended over the
// colour burst (box 2026-12-03, D1 against D2). For radio images up to 85d221dc; an image that adds the 33 cycles itself
// (AA_LAT_B in firmware/open8030-analog.patch) needs it off. Recommended value with those images: 730.
static int lsync_latb(void) { static int v = -1; if (v < 0) { const char *e = getenv("AA_LSYNC_LATB"); v = e ? atoi(e) : 0; if (v < 600 || v > 800) v = 0; } return v; }
static int lsync_lat(uint32_t ant) {   // (ant: LSYNC word 7 bits 24..27 as sent: chain, diversity scheme)
    const int lat = getenv("AA_LSYNC_LAT") ? atoi(getenv("AA_LSYNC_LAT")) : 697;
    const uint32_t chain = ant & 3u, scheme = (ant >> 2) & 3u;
    return lat && (chain == 2 || (chain == 0 && scheme == 2)) ? lsync_latb() : lat;
}
static void *lsyncctl(void *arg) {
    (void)arg; pin(3);
    const double at_us = getenv("AA_LSYNC_AT") ? atof(getenv("AA_LSYNC_AT")) : 2.2, lead_us = getenv("AA_LSYNC_LEAD") ? atof(getenv("AA_LSYNC_LEAD")) : 1.05;
    const int nlines = getenv("AA_LSYNC_N") ? atoi(getenv("AA_LSYNC_N")) : 6;
    int last = 0; uint32_t ant_sent = 0; double t_prev = 0;
    uint32_t prev[8] = {0, 0, 0, 0, 0xffffffffu, 0, 0, 0xffffu};   // the last message (before the first: values the radio ignores)
    while (running) {
        usleep(200000);
        const uint32_t ant = (fw_level >= 1 ? (uint32_t)ant_want & 3u : 0u) | (fw_level >= 2 ? ((uint32_t)div_want & 3u) << 2 : 0u);
        double t, per; int fl, pal; const int n = eng_line_timing(&t, &per, &fl, &pal);
        if (!n || n == last || per < 20000 || per > 32000) {
            if (ant != ant_sent) {
                // Only the chain changed (no new line timing: no signal, or none yet). The last message again with
                // the new chain, without its line timing (period 0 is ignored); its field moment only while it is
                // recent: the radio moves a field moment forward by whole fields, and its 32-bit cycle counter
                // wraps every 10.7 s. (A field moment of 0 switches the radio's field moment off, as before the
                // first message.)
                uint32_t w[8]; memcpy(w, prev, sizeof w);
                w[0] = w[1] = w[2] = w[3] = 0;
                if (now_s() - t_prev > 4.0) w[5] = w[6] = 0;
                w[7] = (w[7] & 0x00ffffffu) | ant << 24;   // (bits 24..25 the chain, 26..27 the diversity scheme)
                if (lsync_latb()) w[7] = (w[7] & 0xffff0000u) | (uint32_t)lsync_lat(ant);   // (AA_LSYNC_LATB: the lattice follows the chain mode)
                pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w, 32); pthread_mutex_unlock(&req_mu);
                ant_sent = ant; lsync_sent++;
            }
            continue;
        }
        last = n;
        // (the tracked line start sits about one output sample, 48 cycles, after the sync's leading edge)
        const double edge = t - 48.0, tl = edge + at_us * 400.0;
        uint32_t w[8] = {0};
        w[0] = (uint32_t)(uint64_t)llround(tl); w[1] = (uint32_t)floor(per); w[2] = (uint32_t)((per - floor(per)) * 65536.0); w[3] = (uint32_t)nlines;
        // (line-locked sampling, LSYNC word 7: the image's pauses end on a lattice of stream lines, so the frame end
        // needs no lead: it starts at the same moment as a per-line pause. AA_LSYNC_LAT=0: off, as before.)
        const int lat = getenv("AA_LSYNC_LAT") ? atoi(getenv("AA_LSYNC_LAT")) : 697, latoff = getenv("AA_LSYNC_OFF") ? atoi(getenv("AA_LSYNC_OFF")) : 30;
        w[4] = (uint32_t)((lat && !getenv("AA_LSYNC_LEAD") ? 0.0 : lead_us) * 400.0);
        w[7] = (uint32_t)(lsync_latb() ? lsync_lat(ant) : lat) | (uint32_t)(latoff & 0xff) << 16 | ant << 24;
        if (fl >= 0) {                                             // the main loop's moment: field line 10 of a coming field
            const double flines = pal ? 312.5 : 262.5; double dl = 10.0 - (double)fl; while (dl < 0) dl += flines;
            w[5] = (uint32_t)(uint64_t)llround(edge + dl * per); w[6] = (uint32_t)llround(flines * per);
        }
        pthread_mutex_lock(&req_mu); arlink_post(0x0c5a004b, w, 32); pthread_mutex_unlock(&req_mu);
        memcpy(prev, w, sizeof prev); t_prev = now_s(); ant_sent = ant;
        lsync_sent++;
    }
    return NULL;
}

// Sweep mode: where the receiver switches off. The measurement step restarts every (duration register x 0.6409 us +
// 76.4 us), exactly (+-1 us, the radio's crystal), and for ~1 line there is no signal. With the duration at one field
// the hole stands still in the picture, and it is parked in the vertical blanking (field lines 12.5 .. 17.5: the
// equalising and broad pulses end at 9, the picture starts at 20). The register counts in steps of 0.64 us per field
// (38 ppm), so the hole drifts by up to 0.3 line per second; when it reaches the edge of that band the duration is
// changed by one count and it drifts back. A register write costs a 0.19 ms gap in the sample stream (3 lines,
// somewhere in the picture), so there must be few: one every 10 s or more once the hole is parked.
// A new step length while the step runs (0x980). The step ends when its tick counter EQUALS the length register, and
// the counter does not wrap (radio lab, 2026-12-06): a length written below the running count is never matched, and
// the step stops restarting for good ("measurement step stalled": gain and tuning frozen until a write with the
// radio's engines held). A longer length can never do that. A shorter one, by d ticks, does when the radio takes the
// write in the last d ticks before a restart; written at any moment that is d / 25912 a write (2.6 % for the 1 s
// "stand still" write after a walk, 20 % for a change from PAL to NTSC). The radio takes a write at once, or, in the
// line-synchronous stream with a field moment, at field line 10 (its main loop's moment). So a shorter length goes out
// without the engines held only when both moments are known to be clear of those last ticks: the place of the last
// hole in the stream against the stream's head (the same clock as the step's) says where the step is now, its field
// line where it is at field line 10. Otherwise (no hole seen in the last 40 ms, no vertical lock, or the hole within d +
// 3 lines after field line 10) the write goes out with the engines held (POKE flags 3: held, no reply): that restarts
// the step at the write, which cannot stall; the hole is then wherever the write fell and is walked to its place as
// usual (a window started afresh). step_len_plan: 0 = write now, not held; > 0 = wait that many us and ask again;
// -1 = held. el_us: the stream's time since the last hole seen (< 0: none).
static int step_len_plan(uint32_t cur, uint32_t nd, int valid, double fl, int pal, double el_us) {
    const double tick = 0.6409, ovh = 76.4, lpt = (pal ? 64.0 : 63.5556) / tick, flines = pal ? 312.5 : 262.5;
    if (nd >= cur) return 0;                                         // (longer, or the same: never below the count)
    if (!valid || el_us < 0 || el_us > 40000.0) return -1;            // (older: a walking hole is lines away from where it was seen)
    const double d = (double)(cur - nd);
    double lb = fl - 10.0; while (lb < 0) lb += flines; while (lb >= flines) lb -= flines;   // field line 10 -> the hole, lines
    if (lb * lpt <= d + 3.0 * lpt || lb > flines - 2.0) return -1;    // (field line 10 in the last d ticks, or too near the restart to say)
    const double per = (double)cur * tick + ovh, ph = fmod(el_us, per), safe_end = (double)nd * tick - 3000.0;   // (3 ms: the stream's head, the request's way, the radio's main loop)
    if (safe_end < 1000.0) return -1;
    if (ph < 300.0) return (int)(300.0 - ph) + 100;
    if (ph < safe_end) return 0;
    return (int)(per - ph) + 400;                                    // (after the next restart)
}
static volatile int sweep_held;                                      // step-length writes that went out held
static int step_len_write(uint32_t cur, uint32_t nd, int *held) {
    const uint32_t t[3] = {0x980, nd, 0xffff};
    *held = 0;
    for (int i = 0; i < 4 && running; i++) {
        float fl; int valid, pal; double pos; const int c = eng_hole(&fl, &valid, &pal, &pos);
        const double el = c > 0 ? (double)(eng_head() - (int64_t)pos) / FS_OUT * 1e6 : -1.0;
        const int w = step_len_plan(cur, nd, c > 0 && valid, fl, pal, el);
        if (w == 0) return poke(2, 1, t, NULL);
        if (w < 0) break;
        usleep((useconds_t)w);
    }
    *held = 1; sweep_held++;
    return poke(3, 1, t, NULL);
}
#define NLC "\n"
static volatile float sweep_err; static volatile int sweep_pokes, sweep_holes, sweep_cur;
static void *sweepctl(void *arg) {
    (void)arg; pin(3);
    const double tick = 0.6409, ovh = 76.4, lpt_n = 63.5556 / tick, lpt_p = 64.0 / tick;   // ticks per line of drift per field
    const double target = getenv("AA_HOLELINE") ? atof(getenv("AA_HOLELINE")) : 14.5, half = getenv("AA_HOLEHALF") ? atof(getenv("AA_HOLEHALF")) : 2.5, hard = half + 1.0;
    int last = 0, pal_cur = -1, n = 0; double fl0 = 0, pos0 = 0; uint32_t cur = sweep_dur; sweep_cur = (int)cur;
    float flp = -1e9f; double dstar = 0; int dstar_n = 0;
    // Two guards (box, 2026-12-02: after minutes of weak signal and lock losses the hole stayed 20 lines into the
    // picture for good, the length pinned near the nominal while "walking back"; or, with the hole no longer seen, it
    // rolled through the picture at the last walking speed, 1.3 lines a field). The no-drift length can only be the
    // nominal one within the two clocks' tolerance (AA_HOLETOL counts, default 16 = 10 us a field, 600 ppm): a window
    // whose drift says otherwise measured something else (fades taken for the hole, the vertical lock following it) and
    // is not used. And when no hole has been seen for a second (on a weak signal the hole's samples are no weaker than
    // the noise, so it is not found), the length goes back to the no-drift one: the hole stands still wherever it is
    // instead of walking on; once it is seen again it is walked to its place as usual.
    const double tol = getenv("AA_HOLETOL") ? atof(getenv("AA_HOLETOL")) : 16.0;
    double t_seen = now_s();
    int was_es = 0;
    while (running) {
        usleep(es_on ? 50000 : 4000);
        if (es_on) { was_es = 1; continue; }                          // (the endless step: no holes to park)
        if (was_es) { was_es = 0; cur = sweep_dur; sweep_cur = (int)cur; n = 0; flp = -1e9f; t_seen = now_s(); last = holes_now(); }   // (left: the length is the nominal again)
        if (pal_cur >= 0 && now_s() - t_seen > 1.0) {               // blind for a second: stand still
            const double nom = ((pal_cur ? 20000.0 : 16683.33) - ovh) / tick;
            const uint32_t nd = (uint32_t)lrint(dstar != 0 ? dstar : nom);
            if (nd != cur) {
                int held;
                if (!step_len_write(cur, nd, &held)) {
                    if (getenv("AA_HOLEDBG")) fprintf(stderr, "sweep: no hole seen for 1 s at %u: no drift at %.2f -> %u%s" NLC, cur, dstar, nd, held ? " (held)" : "");
                    cur = nd; sweep_cur = (int)cur; sweep_pokes++;
                }
            }
            n = 0; flp = -1e9f; t_seen = now_s();                    // (looked at again a second later)
        }
        float fl; int valid, pal; double pos; int c = eng_hole(&fl, &valid, &pal, &pos);
        if (c == last) continue;
        last = c; sweep_holes = c;
        const double field_us = pal ? 20000.0 : 16683.33, flines = pal ? 312.5 : 262.5, lpt = pal ? lpt_p : lpt_n;
        if (pal != pal_cur) {                                       // standard known or changed: the nominal length
            pal_cur = pal; n = 0; dstar = 0; dstar_n = 0;           // (the other standard's no-drift length is no use)
            const uint32_t nd = (uint32_t)lrint((field_us - ovh) / tick);
            if (nd != cur) { int held; if (!step_len_write(cur, nd, &held)) { cur = nd; sweep_cur = (int)cur; sweep_pokes++; if (held) flp = -1e9f; } }
            continue;
        }
        if (!valid) { n = 0; flp = -1e9f; continue; }
        t_seen = now_s();
        // (successive fields are 262 and 263 lines long, the holes 262.5 lines apart: the place alternates by half a
        // line. The mean of two successive holes is used.)
        { const float f1 = fl; if (fabsf(fl - flp) > 2.0f) { flp = f1; continue; } fl = 0.5f * (fl + flp); flp = f1; }
        double err = fl - target; if (err > flines / 2) err -= flines;
        sweep_err = (float)err;
        if (n == 0) { fl0 = fl; pos0 = pos; n = 1; continue; }
        const double fields = (pos - pos0) / FS_OUT * 1e6 / field_us;                  // since the first hole of this window
        n++;
        if (fields < 20) continue;                                                   // (also: at most 3 writes a second)
        if (fabs(err) <= half) continue;                                             // parked: leave it alone
        // The length that would not drift (dstar, a fraction of a count): from the drift over a long window only
        // (the place of one hole is known to ~0.1 line; 150 fields give the drift to a tenth of a count).
        double dfl = fl - fl0; if (dfl > flines / 2) dfl -= flines; if (dfl < -flines / 2) dfl += flines;
        const double v = dfl / fields;
        const double nom = (field_us - ovh) / tick;
        if (dstar == 0 || fabs(dstar - nom) > tol) dstar = nom;
        if (fields >= 150 && fabs(v) < 0.2) {
            const double m = (double)cur - v * lpt;
            if (fabs(m - nom) <= tol) dstar = dstar_n++ ? 0.5 * (dstar + m) : m;
            else if (getenv("AA_HOLEDBG")) fprintf(stderr, "sweep: window says no drift at %.2f, %.1f counts from the nominal: not used" NLC, m, m - nom);
        }
        double want;
        if (fabs(err) > 4.5) {                                                       // far away: walk there, up to 1.5 lines per field
            double vd = -err / 20.0; if (vd > 1.5) vd = 1.5; if (vd < -1.5) vd = -1.5;
            want = dstar + vd * lpt;
        } else {
            // the count that drifts back; or, while there is still room (up to `hard`), the nearest one if its drift
            // is next to nothing either way (it may stay there for minutes)
            const double near_ = floor(dstar + 0.5);
            want = err > 0 ? floor(dstar - 0.03) : ceil(dstar + 0.03);
            if (fabs(err) <= hard) {
                if (((double)cur - dstar) * err < 0 && fabs((double)cur - dstar) < 1.5) want = (double)cur;   // on its way back already
                else if (fabs(dstar - near_) < 0.15) want = near_;
            }
        }
        const uint32_t nd = (uint32_t)lrint(want);
        if (nd != cur && nd > 1000 && nd < 0xfff0) {
            int held;
            if (!step_len_write(cur, nd, &held)) {
                if (getenv("AA_HOLEDBG")) fprintf(stderr, "sweep: hole at line %.2f (%+.2f), drift %+.4f lines/field over %.0f fields at %u, no drift at %.2f -> %u%s" NLC, fl, err, v, fields, cur, dstar, nd, held ? " (held)" : "");
                cur = nd; sweep_cur = (int)cur; sweep_pokes++;
                if (held) flp = -1e9f;                                                   // (the hole is where the write fell)
            }
            n = 0;                                                                   // a new window with the new length
        }
    }
    return NULL;
}

// ---- tuning --------------------------------------------------------------------------------------------------
// The measurement-step receive (sweep mode) takes its synthesizer word from user 11, BB+0x90a: control byte, integer
// low byte, 24-bit fraction; frequency = (integer + fraction / 2^24) x 20 MHz, bit 8 of the integer in the control
// byte. Rewritten while the stream runs (no reply, no reload): the next sweep step, at most one field later, is on
// the new frequency. The LO sits 3 MHz below the channel (the receiver has a notch at its LO; the sync tip then lies
// about 1 MHz above it).
static volatile int cur_khz = 5740000; static int lo_off_khz = -3000;
// ---- narrow receive filter, LO AFC, stalled-step guard ----------------------------------------------------------
// Narrow filter (deep dive 2026-12-03, research/firmware_re/DEEPDIVE.txt E). The measurement step takes its channel
// filter from BB+0x9f8[10:8]: 4 = 20 MHz (+-8.7 MHz, the default), 3 = +-4.3 MHz, 2 = +-2.2 MHz. Code 3 lets through
// 2.1 - 2.9 dB less noise: in pit mode at 3 m a locked picture where code 4 gives snow; but it cuts the FM sidebands
// (colour, lettering edges), so it is for weak signals. The signal has to sit in the middle of the narrow filter: the
// LO goes from 3 MHz to 1 MHz below the channel (sync tip ~2.7 MHz below the LO instead of 0.7, peak white ~3.9 above).
// Filter code and synthesizer word go out in one no-reply POKE, right after a sweep hole, and the radio takes both at
// its next one (the vertical blanking); the demodulator moves its levels by the 2 MHz at that moment instead of
// learning them afresh (ardsp_set_rxfilter): no lost line. Its picture profile changes at the same moment.
// narrow_want (menu SIGNAL > RECEPTION > Narrow filter, aa_set_narrow): 0 off, 1 AUTO, 2 ALWAYS. AUTO prefers the wide
// filter (colour, clean lettering) and goes narrow only while the wide one fails (owner, 2026-12-04: "the old way had
// colour most of the time"; a hand over the antenna: "all the switching should be as fast as possible"); the rule is
// rx_fast's (below, every 10 ms on the gain thread). The switch itself: filter and LO in one no-reply write, taken by
// the radio at its next step restart (the sweep hole), the demodulator's levels moved there ("taken over after N ms"
// in the log). AA_NARROW_AUTO=1: the earlier rule (level only: narrow below 9 dB for 0.3 s, wide above 13 dB for 1 s,
// 2 s between changes). AA_NARROW_DN / _UP / _LOSS_MS / _MARGIN / _DROP (0: off): the thresholds.
// The level: each chain's amplitude against that chain's own noise at the gain in use (rx_cn); the noise reference
// (amplitude at hint 85, 1.05 dB per count) is measured by the receiver itself whenever there is no carrier
// (rx_nref_tick), starting from the VRX Pro's (chain A 29, chain B 33).
static volatile int narrow_want;                     // the menu's choice (kept across runs, as the other reception options)
static int narrow_env = -1;                          // AA_NARROW (test switch; the prototype's numbers: 1 always, 2 adaptive)
static int rx_narrow, narrow_code = 3, narrow_lo_khz = -1000, wide_code = 4, code_sent = -1;   // (code_sent: the step filter code last written to the radio by this process, -1 none; kept across restarts)
static double narrow_dn_db = 4.0, narrow_up_db = 9.0, narrow_cn = 99;
static double narrow_loss_s = 0.04, narrow_margin_db = 2.0, narrow_drop_db = 6.0, narrow_toggle_s; static int narrow_auto_old;   // (AUTO: see above)
static double sw_t0; static int sw_to;
static double fail_cn = -99;                           // (AUTO: the level the wide filter last lost the picture at; reset by a tune)                  // (a switch asked at sw_t0, to sw_to: logged when the demodulator takes it)
static double nref[2] = {29.0, 33.0}; static int nref_n[2];   // noise amplitude at hint 85, per chain; calibration ticks
static int narrow_switches, afc_moves, g1_kicks;
// LO AFC (deep dive B3): the demodulator's frequency axis is the LO's (vt = LO - f) and the receiver has a notch at the
// LO. The sync tip belongs afc_tip MHz above it (wide 0.65, where the 3 MHz offset puts the owner's VTX; narrow 2.65,
// the narrow filter's centre); a dark picture moves the VTX's carrier by ~0.8 MHz and the tips onto the notch. The
// tracked sync tip (ardsp_stats_t.sync_mhz) steers the LO, slowly (0.5 s), with a +-50 kHz dead band, at most 300 kHz a
// move, +-afc_max kHz in all; each move is a level shift for the demodulator too (no visible step). AA_AFC=0: off.
// The notch trap (tester report on 0.1.0-beta5, 2026-12-07): a whoop VTX whose tip sat 0.9 MHz BELOW the LO at AFC 0
// was walked up 300 kHz a move into the notch (tip -0.2 .. +0.26 MHz: sync tips 12 dB down, broad pulses 23 dB down,
// 10-20 lock losses a second) and held there for 34 s: the AFC only acted with the picture flag on for 2 s in a row,
// which the notch did not allow. So now:
//  - a tip within afc_zone MHz of the LO with the levels found is moved out at once (after afc_trap_ticks ticks, the
//    whole way to the target in one move), picture flag or not;
//  - a 300 kHz step that would leave the tip in the zone or take it across the LO goes the whole way at once;
//  - the range is +-2.5 MHz (was 1.5: that VTX needed +1.45 MHz at a bright scene).
// AA_AFC_ZONE=0 AA_AFC_MAX=1500: the rule before.
// The rules of 2026-12-08 (sessions/2026-12-08/afcsag; the testers' reports on 13aaf01 / 0469544 and the contributor's
// recordings: all three field VTXs sit 0.76 - 0.9 MHz BELOW the LO at AFC 0, the owner's bench VTX 0.6 above it; the
// blanking level, back porch and burst lie 1.31 MHz below the tip, so a tip at +0.96 .. +1.66 puts them on the notch:
// colour bands, torn lines, lock losses at C/N 30; and a fade's dip of the tip reading fired the trap into exactly that):
//  - side: the target is afc_wide (+0.65) when the tip at AFC 0 (the median of the first 10 readings after a start, a
//    tune or the return from the narrow filter) lies above the LO, afc_below (-0.8) when below. The steps never take the
//    tip across the LO; a tip that stays on the other side (beyond the zone) for 3 s makes that side the VTX's, no move.
//    AA_AFC_SIDE=0: afc_wide always (as before).
//  - trap: a tip within afc_zone of the LO moves to the side's target after afc_trap_ticks (20 = 1 s, leaky) ticks in the
//    zone at normal C/N (at most afc_fade_db below the level outside the zones: a fade's dip does not count), from the
//    median of those readings; 3 x afc_trap_ticks zone ticks at any C/N also do (in case the notch itself lowers it).
//    AA_AFC_FADE_DB=0: the trap before (any C/N, the last reading).
//  - blanking zone (afc_bzone): a target above the LO and the tip within afc_zone of afc_blank (1.31 MHz): the same as the
//    trap, back to the target, without the picture flag (its step needed 2 s of flag, which that picture breaks).
static int afc_on = 1, afc_khz, afc_max = 2500, afc_trap_ticks = 20, afc_jumps; static double afc_err, afc_wide = 0.65, afc_narrow = 2.65, afc_zone = 0.35;
static int afc_side_on = 1, afc_side, afc_dn, afc_bzone = 1, afc_flips; static double afc_below = -0.8, afc_blank = 1.31, afc_fade_db = 3.0, afc_cnref = -99;
static int pl_nup, pl_ndn, pl_hold; static uint64_t pl_fno; static double pl_cnref = -99, pl_g, pl_prev = 99;   // (place_tick's state: AA_PLACE, below)
static void afc_reside(void) { afc_side = 0; afc_dn = 0; afc_cnref = -99; pl_nup = pl_ndn = pl_hold = 0; pl_fno = 0; pl_cnref = -99; pl_g = 0; pl_prev = 99; }   // (a start, a tune, back from narrow: decide the side again)
// The dead band and the time outside it before a step, per side of the target (sessions/2026-12-08/afcsag): the high
// side (away from the LO) and the low side (toward the LO's notch). Negative / 0: as before (0.15 MHz over 40 ticks with
// the endless step, else 0.05 over 10). AA_AFC_DBHI, AA_AFC_DBLO (MHz), AA_AFC_NHI, AA_AFC_NLO (50 ms ticks).
static double afc_db_hi = -1, afc_db_lo = -1; static int afc_n_hi, afc_n_lo;
// Carrier placement (AA_PLACE; 0, the default: the rules above, unchanged). Study 2026-12-20 (explore/placement): an
// FPV VTX's video input is AC coupled, so its carrier moves with the picture's brightness - on the bench (Pi -> FC OSD
// chip -> VTX, LO fixed) the sync tip -0.99 MHz on black, +2.22 on white, in one field and then ringing +-1.5 MHz for
// ~8 fields; a bright field's bottom rows another 0.2 - 0.7 MHz higher than its top. The straddle these rules hold
// (tip +0.65: tip above the notch, blanking and burst below it) is the right place for the colour (the colour-bearing
// levels' chroma sidebands inside the channel filter), but its window is narrow: a brighter picture puts the blanking
// and the burst on the notch (hue flips, colour gone at the bottom of bright pictures), a darker one the tip; and the
// rules above take seconds to follow (2 s of picture flag for a 300 kHz step; a blanking zone placed for a 1.31 MHz
// sync depth, where the bench's camera has 1.88 and the Pi 2.16).
//  AA_PLACE=1: the last field's MEAN tracked tip (the decoder's own levels over the picture rows, not one row's reading)
//    held at place_tgt1 (+0.65; AA_PLACE_K > 0: k sync depths, place_lo .. place_hi): a move after place_nup ticks
//    (200 ms) more than place_db1 away, on readings that agree within place_stab (the VTX rings ~8 fields after a
//    brightness step), the whole way at once (place_step > 0: in steps of that much, but for a move across the LO or
//    off the notch - the bench: many small moves during the ringing cost more locks than one). Every VTX ends above
//    the LO (one jump for one that starts below).
//  AA_PLACE=2: below the LO - the field's HIGHEST tip held at place_tgt (-1.2), toward the LO after place_nup ticks
//    more than place_dbup, away after place_ndn (1 s) more than place_dbdn with the picture flag. Nothing of the sync
//    or the burst near the notch, but the colour-bearing levels' lower chroma sidebands past the channel's edge: the
//    bench's colour 0.44 - 0.66 of the straddle's. For comparison only.
//  With either, the fast decoder is told of each direct LO write (place_tell, aa_fast_lo_shift -> aaf_lo_shift): untold,
//    its levels stayed put and the move's field lost the lock (the bench: 180 - 240 rows a move). AA_PLACE_TELL=0: not.
// AA_PLACE_TGT1, AA_PLACE_K / _LO / _HI, AA_PLACE_DB, AA_PLACE_STAB, AA_PLACE_STEP (MHz); AA_PLACE_TGT, AA_PLACE_DBUP /
// _DBDN (MHz), AA_PLACE_NUP / _NDN (50 ms ticks); AA_PLACE_MAX (kHz); AA_PLACE_REF=0: the tracked tip of the moment.
static int place_on, place_nup = 4, place_ndn = 20, place_max = 3500, place_ref = 1, place_moves; static double place_tgt = -1.2, place_dbup = 0.10, place_dbdn = 0.35, place_k = 0, place_tgt1 = 0.65, place_db1 = 0.10, place_lo = 0.35, place_hi = 1.2, place_stab = 0.15, place_step = 0;
static void place_tick(const ardsp_stats_t *st, int pic);
static void afc_tick(const ardsp_stats_t *st, int pic);
static int rx_lo_off(void) { return lo_off_khz + (rx_narrow ? narrow_lo_khz + 3000 : 0) + afc_khz; }
static int rx_tune_code(int khz) {
    if (khz < 4900000 || khz > 6100000 || !dsp) return -1;            // (!dsp: not running, no radio to tell)
    const uint64_t n = (uint64_t)(khz + rx_lo_off()) * 16777216ull / 20000ull;
    const uint32_t ip = (uint32_t)(n >> 24), fr = (uint32_t)(n & 0xffffffu), ctrl = (ip >> 8) & 1;
    const uint32_t t[9] = {0x908, ctrl << 16 | (ip & 255u) << 24, 0xffff0000u,
                           0x90c, ((fr >> 16) & 255u) | ((fr >> 8) & 255u) << 8 | (fr & 255u) << 16, 0x00ffffffu,
                           0x9f8, (uint32_t)(rx_narrow ? narrow_code : wide_code) << 8, 0x700u};
    // (the filter code only in sweep mode with a choice: as before otherwise, two words. Also whenever the code last
    // written is not the one wanted: ALWAYS, or AUTO while narrow, set to OFF had left the radio at code 3 with the LO at
    // the wide place, because the choice was already OFF and rx_narrow 0 when the words went out)
    const int code = rx_narrow ? narrow_code : wide_code;
    const int three = sweep_ok && (narrow_want || narrow_env > 0 || rx_narrow || wide_code != 4 || (code_sent >= 0 && code_sent != code));
    lo_word_khz = khz + rx_lo_off();                                  // (es_restart: the LO it loads)
    const int r = es_on ? es_restart(three ? 3 : 2, t) : poke(2, three ? 3 : 2, t, NULL);   // (the endless step: one held restart takes them)
    if (three && !r) code_sent = code;
    return r;
}
// Wait (up to 40 ms) for the next sweep hole the demodulator reports, so that a change written now is taken at the
// hole after it, a field later (ardsp_set_rxfilter counts on that); without holes seen (a weak signal hides them) at once.
static int hole_seen_n; static double hole_seen_t;                  // (the last hole count and when it changed: rx_tick)
static int holes_now(void) { float fl; int v, pal; double pos; return eng_hole(&fl, &v, &pal, &pos); }
// Returns the count of the hole the radio will take it at (the one after the hole just seen), 0 when not known.
static int rx_after_hole(void) {
    const int c = holes_now();
    if (c != hole_seen_n) { hole_seen_n = c; hole_seen_t = now_s(); }
    if (c == 0 || now_s() - hole_seen_t > 0.1) return 0;              // (none in the last 0.1 s: they are not seen)
    int seen = 0;
    for (int i = 0; i < 40 && running; i++) { usleep(1000); if (holes_now() != c) { seen = 1; break; } }
    hole_seen_n = holes_now(); hole_seen_t = now_s();
    return seen ? hole_seen_n + 1 : 0;
}
static int told_narrow;                                               // (the profile the demodulator was last told)
// filter (narrow) and LO (AFC offset) at once; the demodulator is told how far its levels move
static void rx_move(int narrow, int afc) {
    if (!sweep_ok || !dsp || (narrow == rx_narrow && afc == afc_khz)) return;
    const int old = rx_lo_off();
    const int hole = es_on ? 0 : rx_after_hole();
    if (narrow != rx_narrow) narrow_switches++; else afc_moves++;
    rx_narrow = narrow; afc_khz = afc;
    // (the endless step: an LO move alone by the direct write, no restart, no hole (es_lo_direct); else one held
    // restart, which tells the demodulator)
    if (es_on && narrow == told_narrow && !es_lo_direct(cur_khz + rx_lo_off(), (rx_lo_off() - old) / 1000.0)) return;
    if (es_on) { es_rf_narrow = narrow; es_rf_mhz = (rx_lo_off() - old) / 1000.0; es_rf = 1; told_narrow = narrow; es_lo_held++; rx_tune_code(cur_khz); return; }   // (the endless step: es_restart tells the demodulator)
    ardsp_set_rxfilter_at(dsp, narrow, (rx_lo_off() - old) / 1000.0, hole);   // (vt = LO - f: the levels move with the LO)
    told_narrow = narrow;
    rx_tune_code(cur_khz);
}
static void rx_set_narrow(int on) {
    if (!sweep_ok || on == rx_narrow) return;
    // (the AFC offset is kept: it is the transmitter's offset, the same in both filters)
    rx_move(on, afc_khz);
    if (!on) afc_reside();                                            // (back in wide: the side of the LO afresh)
    sw_t0 = now_s(); sw_to = on;
    fprintf(stderr, "aa: receive filter %s (level says C/N %.1f dB in 20 MHz)\n", on ? "NARROW (code 3)" : "wide (code 4)", narrow_cn);
}
// C/N (dB, in the wide filter's 20 MHz) from the level: chain c's amplitude against its noise at hint h
static double rx_cn_chain(double amp, int c, int h) {
    if (h > 97) h = 97;
    const double an = nref[c] * (rx_narrow ? 0.75 : 1.0) * pow(10.0, 1.05 * (h - 85) / 20.0);
    const double r2 = 0.8 * (amp / an) * (amp / an) - 1.0;
    return (r2 > 0.05 ? 10.0 * log10(r2) : -13.0) - (rx_narrow ? 2.5 : 0.0);
}
static uint64_t rxc_lines, rxc_linesb; static double rxc_share_b = 0.5;
static double rx_cn(const ardsp_stats_t *st) {
    {   // which chains the stream lines come from (diversity, or an antenna held): a chain without lines has no level
        const uint64_t l = r_lines - rxc_lines, lb = r_linesb - rxc_linesb;
        if (l > 2000) { rxc_share_b = (double)lb / (double)l; rxc_lines = r_lines; rxc_linesb = r_linesb; }
    }
    double cn = -99;
    for (int c = 0; c < 2; c++) {
        const double share = c ? rxc_share_b : 1.0 - rxc_share_b;
        if (share < 0.05 || st->amp_ch[c] < 1) continue;
        const double x = rx_cn_chain(st->amp_ch[c], c, es_on && es_hint[c] >= 0 ? es_hint[c] : cur_gain);
        if (x > cn) cn = x;
    }
    if (cn < -90) cn = rx_cn_chain(st->amp, 0, cur_gain);
    if (st->clip_pct > 1) cn = 40;
    return cn;
}
// Noise reference, measured: no picture for 1 s, the envelope says noise (ripple C/N estimate at its floor, ~7 dB), the
// gain automatic and not clipping: each chain's amplitude, taken back to hint 85. The ripple estimate cannot tell noise
// from a carrier a few dB above it, and a carrier only adds: the reference follows the measurement down at once and up
// only slowly (the lowest level seen wins), within 0.7 .. 1.4 x the VRX Pro's numbers (+-3 dB). AA_NREF_CAL=0: fixed.
static int nref_cal = 1;
static void rx_nref_tick(const ardsp_stats_t *st, double nopic_s) {
    if (!nref_cal || nopic_s < 1.0 || st->cn_db > 8.5 || st->clip_pct > 0.2 || cur_gain < 60 || cur_gain > 97 || scanning()) return;
    static const double def[2] = {29.0, 33.0};
    for (int c = 0; c < 2; c++) {
        const double share = c ? rxc_share_b : 1.0 - rxc_share_b;
        if (share < 0.2 || st->amp_ch[c] < 2) continue;
        double m = st->amp_ch[c] / (rx_narrow ? 0.75 : 1.0) / pow(10.0, 1.05 * (cur_gain - 85) / 20.0);
        if (m < 0.7 * def[c] || m > 1.4 * def[c]) continue;
        nref[c] += (m < nref[c] ? 0.2 : 0.005) * (m - nref[c]); nref_n[c]++;
        if (nref_n[c] == 20 || nref_n[c] % 2000 == 0) fprintf(stderr, "aa: noise reference chain %c: %.1f at hint 85 (measured)\n", 'A' + c, nref[c]);
    }
}
// Stalled measurement step (deep dive G1): the step stopped restarting; the stream runs on without its holes, but the
// gain and the synthesizer words are only taken at a restart, so gain and tuning are frozen. Two signs: no hole for a
// second while the signal is strong enough to show them, or a gain change of 4+ counts that did not move the amplitude
// by half as much within 0.3 s. Either is checked once against the live gain word (PEEK BB+0x014, chain A's byte:
// 255 - h, 217 - h, 105 - h or 0 for hint h; deep dive A1); if it is not the hint's, one POKE with the radio's engines
// held restarts the step. At most every 3 s. AA_G1GUARD=0: off.
static int g1_on = 1; static int g1_hint = -1, g1_ticks; static double g1_amp0, g1_db, g1_last, g1_quiet;
static void rx_gain_set(int hint, double amp) {
    const int d = hint - g1_hint;
    if (g1_hint >= 0 && abs(d) >= 4) { g1_amp0 = amp; g1_db = 1.05 * d; g1_ticks = 6; }
    g1_hint = hint;
}
static int peek_word(uint32_t off, uint32_t *v) {
    uint8_t in[8], o[64]; uint32_t got = 0; const uint32_t a = 0x0a110000u + off, n = 1;
    memcpy(in, &a, 4); memcpy(in + 4, &n, 4);
    pthread_mutex_lock(&req_mu);
    int r = arlink_request(0x0c5a0040, in, 8, o, sizeof o, &got, 2000);
    pthread_mutex_unlock(&req_mu);
    if (r || got < 4) return -1;
    *v = le32(o); return 0;
}
static int gain_word(int h) { return h <= 26 ? 255 - h : h <= 42 ? 217 - h : h <= 96 ? 105 - h : 0; }
static void g1_check(const char *why) {
    if (!g1_on || es_on || es_want || now_s() - g1_last < 3.0 || cur_gain < 0) return;   // (the endless step does not restart on purpose)
    g1_last = now_s();
    uint32_t w = 0;
    if (peek_word(0x014, &w)) { fprintf(stderr, "aa: step check (%s): gain word not readable\n", why); return; }
    const int want = gain_word(cur_gain), got = (int)(w & 0xff);
    if (abs(got - want) <= 1) { g1_quiet = now_s() + 30.0; return; }  // (the step runs: the sign was the signal's; the read
                                                                      // costs the stream 3 lines: not again for 30 s)
    const uint32_t t[3] = {0x9f8, (uint32_t)cur_gain << 24, 0xff000000u}; uint32_t back[1] = {0};
    const int r = poke(1, 1, t, back);                                // (flags 1: the radio's engines held: the step restarts)
    g1_kicks++;
    fprintf(stderr, "aa: measurement step stalled (%s; gain word 0x%02x, hint %d wants 0x%02x): restarted -> %d\n", why, got, cur_gain, want, r);
}
// The picture flag (aa_get_status's locked, the NO SIGNAL panel, AUTO, "picture locked / lost"): the line loop
// steady on the sync edge (solid) with the levels found. Sample path DMA: the line loop tracking (the status line's
// LOCK) with the levels found. There a lost USB frame or a chain switch is a gap of 4032 / 816 samples, and the
// line loop's fall-back to the template that a gap can bring clears solid for 450 lines: at 30 lost frames a second
// (the owner's DMA test, 2026-12-03) the UI showed NO SIGNAL over a locked picture (cause not yet confirmed on a
// recording: the "line loop tracking without the picture flag" log line says which half was missing).
static int picture_flag(const ardsp_stats_t *st) { return (sample_dma ? st->locked : st->solid) && st->lev_ok; }

// Mode 59 in the endless step (polish, 2026-12-06): the radio's own channel filter, BB+0x010[31:29] (es_filter: no
// restart, no retune, no CPU; both antennas as before). A LAB SWITCH, not tied to the Narrow filter setting: measured
// in pit mode (C/N 10 - 12 dB, box session s2) mode 4 (+-5 MHz) breaks the white OSD characters and the sharp edges up
// (the FM deviation of white reaches beyond +-5 MHz) and gains no hsync (97 % both), mode 3 (+-2.5 MHz) loses the
// picture; the wide filter is better there. AA_ES_FLT=0 / 1 / 2 (wide / AUTO by the level / narrow; hook "esflt"),
// AA_ES_FLT_MODE the narrow mode (4), AUTO: narrow below AA_ES_FLT_DN (13) dB of rx_cn (which reads the wide filter's
// C/N either way) for 0.3 s, wide above AA_ES_FLT_UP (16) dB for 1 s, not while the converter clips.
static void es_flt_tick(double now, double clip_pct) {
    static double t_dn = -1, t_up = -1;
    es_flt_env();
    if (!es_on || scanning()) { t_dn = t_up = -1; return; }
    if (es_flt_force < 0 && !es_flt) return;                          // (not tied to the Narrow filter setting: see above)
    const int choice = es_flt_force >= 0 ? es_flt_force : 0;
    const int nar = es_flt != 0;
    int want = nar;
    if (choice == 0) want = 0;
    else if (choice == 2) want = 1;
    else {
        if (!nar && narrow_cn < es_flt_dn) { if (t_dn < 0) t_dn = now; } else t_dn = -1;
        if (nar && narrow_cn > es_flt_up && clip_pct <= 1) { if (t_up < 0) t_up = now; } else t_up = -1;   // (rx_cn says 40 dB while the converter clips: not a level; the narrow filter's higher gain clipped at 1 - 6 % in pit mode, s1)
        if (t_dn >= 0 && now - t_dn >= 0.3) want = 1;
        if (t_up >= 0 && now - t_up >= 1.0) want = 0;
    }
    if (want != nar) {
        fprintf(stderr, "aa: AUTO channel filter (mode 59): %s at a level of %.1f dB (t %.3f)\n", want ? "narrow" : "wide", narrow_cn, now);
        es_filter(want ? es_flt_mode : 0); t_dn = t_up = -1;
    }
}
// (why the AFC did not act, counted per rx_tick (50 ms) and logged every 5 s while the pair stream or the endless step
// runs: bench p11, mode 61 on the endless step, the tip on the LO's notch for minutes with 'AFC +0 kHz, 0 moves')
enum { AW_TICK, AW_GAIN, AW_BUSY, AW_NARROW, AW_OFF, AW_LEV, AW_WEAK, AW_NOPIC, AW_SIDE, AW_HOLD, AW_N };
static uint64_t afc_why[AW_N];
static void rx_tick(const ardsp_stats_t *st) {
    static double t_pic, t_nopic; static int dn_n, up_n, hold_n;
    const double now = now_s();
    {
        static double t_aw; afc_why[AW_TICK]++;
        if ((fusion_on || es_want) && now - t_aw >= 5.0) {
            if (t_aw > 0)
                fprintf(stderr, "aa: AFC: %llu ticks: no gain %llu, search / filter pending %llu, narrow change %llu, off %llu, no levels %llu, weak stage %llu, no picture %llu, side unknown %llu, hold %llu | tip %+.2f MHz, target side %d, error %+.2f, AFC %+d kHz, %d moves, %d jumps; levels %d, weak %d, locked %d\n",
                        (unsigned long long)afc_why[AW_TICK], (unsigned long long)afc_why[AW_GAIN], (unsigned long long)afc_why[AW_BUSY], (unsigned long long)afc_why[AW_NARROW],
                        (unsigned long long)afc_why[AW_OFF], (unsigned long long)afc_why[AW_LEV], (unsigned long long)afc_why[AW_WEAK], (unsigned long long)afc_why[AW_NOPIC],
                        (unsigned long long)afc_why[AW_SIDE], (unsigned long long)afc_why[AW_HOLD], st->sync_mhz, afc_side, afc_err, afc_khz, afc_moves, afc_jumps, st->lev_ok, fast_live() ? st->weak_active : -1, st->locked);
            t_aw = now; memset(afc_why, 0, sizeof afc_why);
        }
    }
    const int pic = picture_flag(st);
    if (pic) t_pic = now; else if (t_pic >= t_nopic && !pic) t_nopic = now;
    if (st->fade) t_nopic = now;                                      // (a fade the line loop coasts through: not a lost picture)
    if (cur_gain < 0) { afc_why[AW_GAIN]++; return; }
    const double cn = rx_cn(st);
    narrow_cn += 0.3 * (cn - narrow_cn);
    rx_nref_tick(st, pic ? 0.0 : now - t_nopic);
    // stalled-step guard
    if (g1_ticks > 0 && --g1_ticks == 0) {
        const double moved = st->amp > 0.5 && g1_amp0 > 0.5 ? 20.0 * log10(st->amp / g1_amp0) : 0;
        if (fabs(moved) < 0.5 * fabs(g1_db) && st->clip_pct < 1) g1_check("gain change without effect");
    }
    {
        const int c = holes_now();
        if (c != hole_seen_n) { hole_seen_n = c; hole_seen_t = now; }
        else if (c > 0 && now - hole_seen_t > 1.0 && pic && narrow_cn > 20 && now > g1_quiet) { g1_check("no sweep hole for a second"); hole_seen_t = now; }
    }
    if (scanning() || eng_rxfilter_pending()) { afc_why[AW_BUSY]++; return; }   // (one change at a time; the search tunes wide)
    // (mode 59, range: the radio's narrow filter is not used there (grid_wide_only), so the Narrow filter setting means
    // the host's own narrowing on the wide stream, the tracking filter (dma_wide.inc dmaw_track): OFF never, AUTO at low
    // C/N with the weak-signal decoder, ALWAYS at any level. No filter change in the radio, no retune, both antennas as
    // before. AA_DMA_TRK=0 / 1 / 2: fixed, whatever the setting)
    if (grid_wide_only() && dma_trk_force < 0) {
        static int te = -2; if (te == -2) te = getenv("AA_DMA_TRK") ? atoi(getenv("AA_DMA_TRK")) : -1;
        ardsp_set_dma_track(te >= 0 ? te : narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want);
    }
    if (grid_wide_only() && es_want) es_flt_tick(now, st->clip_pct);
    // narrow filter
    const int mode = grid_wide_only() ? 0 : dma_narrow_only() ? 2 : narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
    if (mode == 0 && rx_narrow) { rx_set_narrow(0); hold_n = 20; afc_why[AW_NARROW]++; return; }
    if (mode == 2 && !rx_narrow) { rx_set_narrow(1); hold_n = 20; afc_why[AW_NARROW]++; return; }
    if (mode == 1 && !narrow_auto_old) {
        hold_n = 0;                                                   // (AUTO: rx_fast, every 10 ms)
    } else if (mode == 1) {                                          // (AA_NARROW_AUTO=1: the rule before 2026-12-04)
        if (hold_n > 0) { hold_n--; dn_n = up_n = 0; }                  // (after a change: the gain control settles first)
        else {
            dn_n = !rx_narrow && narrow_cn < narrow_dn_db ? dn_n + 1 : 0;
            up_n = rx_narrow && narrow_cn > narrow_up_db ? up_n + 1 : 0;
            if (dn_n >= 6) { rx_set_narrow(1); hold_n = 40; return; }      // 0.3 s below: narrow
            if (up_n >= 20) { rx_set_narrow(0); hold_n = 40; return; }     // 1 s above: wide again
        }
    } else hold_n = 0;
    afc_tick(st, pic);
}
// AFC on the tracked sync tip (rx_tick, every 50 ms; see "LO AFC" above)
static double afc_median(const float *x, int n) {
    float y[32]; if (n > 32) n = 32;
    for (int i = 0; i < n; i++) { float v = x[i]; int j = i; while (j > 0 && y[j - 1] > v) { y[j] = y[j - 1]; j--; } y[j] = v; }
    return n & 1 ? y[n / 2] : 0.5 * (y[n / 2 - 1] + y[n / 2]);
}
static void afc_tick(const ardsp_stats_t *st, int pic) {
    static int afc_n, afc_hold, afc_tn, afc_tall, afc_bn, afc_other, zri, zrn; static float zr[20], dv[10];
    if (place_on && fast_live() && !rx_narrow) { place_tick(st, pic); return; }   // (AA_PLACE: the placement rule below instead)
    // (The lean decoder shows a weak signal's picture and says so, lev_ok with weak_active: its levels are then the
    // demodulator's under the FM threshold, 1 to 2 MHz off the carrier's - not for the AFC. Live, 2026-12-10: after pit
    // mode the AFC had taken the tip for the other side of the LO and held it at -0.97 MHz for the strong signal.)
    if (!afc_on || !st->lev_ok || (fast_live() && st->weak_active)) {    // (no levels: the zone counts leak, at C/N 7 they come and go)
        afc_why[!afc_on ? AW_OFF : !st->lev_ok ? AW_LEV : AW_WEAK]++;
        afc_n = 0; afc_err = 0; if (afc_hold > 0) afc_hold--;
        afc_tn -= afc_tn > 0; afc_tall -= afc_tall > 0; afc_bn -= afc_bn > 0;
        return;
    }
    const double s = st->sync_mhz;
    const int sided = afc_side_on && !rx_narrow && afc_wide > 0 && afc_below < 0;
    if (sided && !afc_side) {                                         // (the side: the tip at AFC 0, 10 readings)
        dv[afc_dn++] = (float)(s - afc_khz / 1000.0);
        if (afc_dn >= 10) {
            const double v = afc_median(dv, 10); afc_side = v >= 0 ? 1 : -1; afc_dn = 0; afc_other = 0;
            fprintf(stderr, "aa: AFC: sync tip at AFC 0 %+.2f MHz (median of 10): target %+.2f MHz, %s the LO\n", v, afc_side > 0 ? afc_wide : afc_below, afc_side > 0 ? "above" : "below");
        }
    }
    const double tgt = rx_narrow ? afc_narrow : sided && afc_side < 0 ? afc_below : afc_wide;
    const int inz = afc_zone > 0 && fabs(s) < afc_zone;
    const int inb = afc_bzone && afc_zone > 0 && !rx_narrow && tgt > 0 && fabs(s - afc_blank) < afc_zone;
    if (pic && !inz && !inb) afc_cnref = afc_cnref < -90 ? st->cn_db : afc_cnref + 0.02 * (st->cn_db - afc_cnref);
    const int good = afc_fade_db <= 0 || afc_cnref < -90 || st->cn_db >= afc_cnref - afc_fade_db;
    if (!pic && !inz && !inb) {
        afc_why[AW_NOPIC]++;
        afc_n = 0; afc_err = 0; if (afc_hold > 0) afc_hold--;
        afc_tn -= afc_tn > 0; afc_tall -= afc_tall > 0; afc_bn -= afc_bn > 0;
        return;
    }
    const double e = s - tgt;
    afc_err += 0.1 * (e - afc_err);
    if (afc_hold > 0) { afc_hold--; afc_tn = afc_tall = afc_bn = zrn = 0; afc_why[AW_HOLD]++; return; }
    // (the tip, or the blanking level, on the notch: out at once. The counts leak rather than restart, and the error
    // filter runs on: bench 2026-12-07, Fine tune -1, tip -0.34 MHz: in the zone 65 % of the fields but never 5 ticks in
    // a row, and each tick in it had zeroed the step's filter, so neither rule moved the LO in 90 s)
    if ((inz || inb) && good) { zr[zri] = (float)s; zri = (zri + 1) % 20; if (zrn < 20) zrn++; }
    afc_tn = inz && good ? afc_tn + 1 : afc_tn > 0 ? afc_tn - 1 : 0;
    afc_tall = inz ? afc_tall + 1 : afc_tall > 0 ? afc_tall - 1 : 0;
    afc_bn = inb && good ? afc_bn + 1 : afc_bn > 0 ? afc_bn - 1 : 0;
    const int fire_t = afc_tn >= afc_trap_ticks || afc_tall >= 3 * afc_trap_ticks, fire_b = afc_bn >= afc_trap_ticks;
    if ((fire_t || fire_b) && !(sided && !afc_side)) {
        const double m = afc_fade_db > 0 && zrn ? afc_median(zr, zrn) : s;
        int na = afc_khz + (int)lrint(-(m - tgt) * 1000.0); na = na > afc_max ? afc_max : na < -afc_max ? -afc_max : na;
        if (na != afc_khz) {
            afc_jumps++;
            fprintf(stderr, "aa: AFC: sync tip %.2f MHz (median %.2f)%s%s: LO %+d kHz at once (now %+d)\n", s, m, fire_b && !fire_t ? ", the blanking level on the LO's notch" : " on the LO's notch",
                    pic ? "" : " (no picture flag)", na - afc_khz, na);
            rx_move(rx_narrow, na);
        }
        afc_tn = afc_tall = afc_bn = zrn = 0; afc_n = 0; afc_err = 0; afc_hold = 10;
        return;
    }
    if (!pic) return;                                                 // (the steps below: only with the picture flag)
    if (sided && !afc_side) { afc_why[AW_SIDE]++; return; }          // (the side not known yet)
    if (sided) {                                                      // (never across the LO: follow the VTX to that side)
        const double tf = tgt + afc_err;
        if ((tf >= 0 ? 1 : -1) != afc_side && fabs(tf) >= afc_zone) {
            afc_n = 0;
            if (++afc_other >= 60) {
                afc_side = -afc_side; afc_other = 0; afc_err = 0; afc_flips++;
                fprintf(stderr, "aa: AFC: sync tip %+.2f MHz, on the other side of the LO for 3 s: target %+.2f MHz now (no move)\n", tf, afc_side > 0 ? afc_wide : afc_below);
            }
            return;
        }
        if (afc_other > 0) afc_other--;
    }
    // (the endless step: a move is a restart, one hole of 45 us: only for 150 kHz over 2 s; the wide filter does not
    // mind that much)
    const double dbh = afc_db_hi >= 0 ? afc_db_hi : es_on ? 0.15 : 0.05, dbl = afc_db_lo >= 0 ? afc_db_lo : dbh;
    const int nh = afc_n_hi > 0 ? afc_n_hi : es_on ? 40 : 10, nl = afc_n_lo > 0 ? afc_n_lo : nh;
    const int low = tgt > 0 ? afc_err < 0 : afc_err > 0;                            // (the tip on the LO's side of the target)
    afc_n = fabs(afc_err) > (low ? dbl : dbh) ? afc_n + 1 : 0;
    if (afc_n >= (low ? nl : nh)) {                                                 // (2 s / 0.5 s outside the dead band)
        const int kf = (int)lrint(-afc_err * 1000.0);                 // (vt = LO - f: the LO moves by -error)
        int k = kf > 300 ? 300 : kf < -300 ? -300 : kf;
        // (a 300 kHz step that would leave the tip in the notch or carry it across the LO: the whole way at once)
        const double tip = tgt + afc_err, tip_k = tip + k / 1000.0;
        const int jump = afc_zone > 0 && k != kf && (fabs(tip_k) < afc_zone || (tip < 0) != (tip_k < 0));
        if (jump) k = kf;
        int na = afc_khz + k; na = na > afc_max ? afc_max : na < -afc_max ? -afc_max : na;
        if (na != afc_khz) {
            if (jump) afc_jumps++;
            if (cfg.verbose || jump) fprintf(stderr, "aa: AFC: sync tip %.2f MHz from the LO, LO %+d kHz (now %+d)%s\n", st->sync_mhz, na - afc_khz, na, jump ? ": across the notch at once" : "");
            rx_move(rx_narrow, na);
        }
        afc_n = 0; afc_err = 0; afc_hold = 10;
    }
}
// The carrier placement (AA_PLACE, "Carrier placement" above): every 50 ms tick, on the last field's figures
static void place_tick(const ardsp_stats_t *st, int pic) {
    if (!afc_on) return;
    if (pl_hold > 0) pl_hold--;
    // (as the AFC: no levels, or the weak-signal decoder's levels - 1 to 2 MHz off under the FM threshold: nothing)
    if (!st->lev_ok || st->weak_active) { pl_nup = pl_ndn = 0; return; }
    double s = st->sync_mhz;
    if (place_ref) {                                                  // (the last field's figure; only a new field's)
        if (!st->tip_field_no || st->tip_field_no == pl_fno) return;
        pl_fno = st->tip_field_no; s = place_on == 1 ? st->tip_field_mean : st->tip_field_hi;
    }
    // (a fade's dip of the C/N: its readings do not count, as the AFC's afc_fade_db)
    if (pic) pl_cnref = pl_cnref < -90 ? st->cn_db : pl_cnref + 0.02 * (st->cn_db - pl_cnref);
    if (afc_fade_db > 0 && pl_cnref > -90 && st->cn_db < pl_cnref - afc_fade_db) { pl_nup = pl_ndn = 0; return; }
    double tgt = place_tgt, up = place_dbup, dn = place_dbdn; int nu = place_nup, nd = place_ndn;
    if (place_on == 1) {                                              // (above the LO: place_tgt1, or k sync depths)
        tgt = place_tgt1;
        if (place_k > 0) {
            const double g = st->gap_mhz > 0.8 && st->gap_mhz < 4.0 ? st->gap_mhz : 1.9;
            pl_g = pl_g > 0 ? pl_g + 0.1 * (g - pl_g) : g;
            tgt = place_k * pl_g; tgt = tgt < place_lo ? place_lo : tgt > place_hi ? place_hi : tgt;
        }
        up = dn = place_db1; nu = nd = place_nup;
    }
    const double e = s - tgt;                                         // (> 0: the tip higher than the target)
    // (A reading counts only when it agrees with the one before within place_stab: after a brightness step the VTX's
    // carrier rings for ~8 fields, +-1.5 MHz about where it ends (bench 2026-12-20, black <-> white, LO fixed); a move
    // on one of those readings was off by that much, and the next step's undid it: hunting, up to 3.6 MHz a move.)
    const int stable = fabs(s - pl_prev) < place_stab; pl_prev = s;
    // (mode 2, below the LO: e > 0 is toward the notch. Mode 1: either way equally)
    pl_nup = e > up && stable ? pl_nup + 1 : 0;
    pl_ndn = e < -dn && stable && (pic || place_on == 1) ? pl_ndn + 1 : 0;   // (mode 2: away from the notch only with the picture flag)
    if (pl_hold > 0 || (pl_nup < nu && pl_ndn < nd)) return;
    // (at most place_step a move: the fast decoder is not told of an LO move, and its levels follow a step of up to 0.3
    // sync depths line by line, a larger one only after 12 lines without levels - at the bench's black <-> white steps
    // the 3.6 MHz moves came with lock losses. A move that would leave the tip on the notch or take it across the LO
    // goes the whole way at once, as the AFC's.)
    const double kf = -e; double k = kf;
    if (place_step > 0 && fabs(kf) > place_step) {
        k = kf > 0 ? place_step : -place_step;
        const double tip = s, tip_k = tip + k;
        if (fabs(tip_k) < afc_zone || (tip < 0) != (tip_k < 0)) k = kf;
    }
    int na = afc_khz + (int)lrint(k * 1000.0);                        // (vt = LO - f: the LO moves by -error)
    na = na > place_max ? place_max : na < -place_max ? -place_max : na;
    if (na != afc_khz) {
        place_moves++; pl_prev = s + (na - afc_khz) / 1000.0;           // (the reading the move should bring)
        if (cfg.verbose || fabs(e) >= 0.3) fprintf(stderr, "aa: placement: field's %s sync tip %+.2f MHz (target %+.2f), LO %+d kHz (now %+d), decoder told %llu\n", place_on == 1 ? "mean" : "highest", s, tgt, na - afc_khz, na, (unsigned long long)st->lo_told);
        rx_move(rx_narrow, na);
    }
    pl_nup = pl_ndn = 0; pl_hold = 2;                                 // (the move is taken at the next field's vertical blanking)
}
// AUTO, every 10 ms in the gain thread (2026-12-04, owner: "we need the narrow mode switching be a lot faster"). Before,
// on the 50 ms tick: no picture flag for 0.2 s, then the switch; and every gain change stopped the tick for 150 ms (the
// box log: "no picture for 0.20 - 0.26 s", takeovers logged 205 - 235 ms late). Now:
//  - wide -> narrow when the wide filter fails: no picture flag for narrow_loss_s (40 ms; it drops when the line loop
//    falls back from the sync edge to the template); the lock lost, the share of picture lines with their sync edge
//    measured in place (ardsp_stats_t.edgeq) below narrow_q (0.3), or a fade the line loop coasts through while the level
//    still says a carrier is there (above narrow_fade_floor, 0 dB: a weak carrier in the noise), each for narrow_q_ms
//    (20 ms); 1 s instead when there was no picture in the last 5 s. Nothing received at all (the level at the floor) is
//    a hand over the antenna: held wide as before, the picture comes back in colour. Not on a strong signal (the level
//    >= narrow_strong_db, 15 dB: not the filter's business, logged once "kept (strong)"). Before the picture goes: the
//    level falling by narrow_drop_db (6 dB) within 0.25 s to below narrow_up_db, or below narrow_dn_db for 20 ms.
//    (make rxbench noise + rxfile RX_QLOG, the four wide recordings x 3 seeds, 2026-12-04: no 40 ms gap in the picture
//    flag at 9 dB C/N and above; 0.5 - 1.8 a second from 6 dB down, where edgeq is 0.2 - 0.8; the per-line sync pulse
//    vote, syncq, stays above 0.9 down to 4 - 6 dB: it tells a carrier, not a failing filter)
//  - narrow -> wide when the level is above max(narrow_up_db, fail_cn + narrow_margin_db) for 30 ms (~25 ms level filter).
//  The level: the lower of rx_cn (amplitude) and the envelope's C/N (below).
//  - 100 ms between changes (the gain control and the levels settle). fail_cn: the level the wide filter last failed at
//    (+ the margin: hysteresis; a wide filter failing again moves it up, it decays 0.2 dB a second, cleared by a tune).
// The switch: rx_set_narrow (after the next sweep hole, taken by the radio at the one after). Logged: the reason, the
// takeover, the first picture after it, and the switches of the last minute.
static double narrow_q = 0.3, narrow_q_ms = 20, narrow_fade_floor = 0.0, narrow_strong_db = 15.0;
// On the DMA wide path (2026-12-05, RESUME 27) the narrow filter is the better picture only at a lower level than on the
// standard path, and the rule above kept it far too long. Real clip zi43_w4 / zi43_n3 (same scene) with noise per read at
// equal RF C/N (narrow 2.5 dB less noise), luma PSNR / sparkle against the clean decode: wide 16.3 / 7.7 % against narrow
// 18.8 / 4.7 % at 3 dB; 18.4 / 4.5 % against 19.5 / 4.1 % at 4 dB; 23.4 / 1.2 % against 20.7 / 3.3 % at 6 dB; 25.7 /
// 0.6 % against 21.0 / 3.2 % at 7 dB (the narrow filter's LO notch sits on the levels just above black: white specks in
// every dark area). So narrow up to ~4.5 dB, wide from ~5 dB. The level near there: the envelope C/N floors at 7 dB and is compressed below ~10 (wide 7.1 /
// 7.3 / 7.8 / 9.1 at 3 / 4 / 5 / 7 dB; narrow, behind its filter, 8.0 / 8.7 / 9.4 / 10.8), so narrow reads 1.5 dB less
// for the wide filter's (not 2.5), back to wide above max(8.6 dB, the level wide failed at + 0.6). Live (box, test
// noise, capture grabs, RESUME 27): wide at envelope 7 dB (the floor) is broken lines and rainbow noise where narrow
// is a clean grey picture (narrow then reads 8.0 here); at 8 - 9 dB wide is light speckle in colour with the OSD
// readable, narrow a smeared grey one (narrow reads 9.0 - 9.5): 8.6 lies between (7.5 had taken the wide filter back
// at 8.0, onto the broken picture). The way into narrow stays the standard one (sync edges under 0.3 for 20 ms, or
// the lock lost: live at envelope ~7.5 dB; on the clips 5 a second at 3 dB, none at 4, 6 - 12 dB).
// AA_NARROW_DMA=0: the standard path's numbers on DMA too; AA_NARROW_NOFF_DMA / _UP_DMA / _MARGIN_DMA: these.
static int narrow_dma_on = 1; static double narrow_noff_dma = 1.5, narrow_up_dma = 8.6, narrow_margin_dma = 0.6;
static double nsw_t[64]; static int nsw_n;                           // (the last switches' times: the count per minute)
static int rx_switches_minute(double now) {
    int n = 0; for (int i = 0; i < 64 && i < nsw_n; i++) n += now - nsw_t[i] < 60.0;
    return n;
}
static void rx_fast(const ardsp_stats_t *st) {
    static double t_pic = -99, t_bad0 = -1, t_up0 = -1, t_dn0 = -1, t_sw = -99, cnf = 99, hist[25], t_ask = 0; static int hi, told_strong, ask_to;
    const double now = now_s();
    const int pic = picture_flag(st);
    if (pic) t_pic = now;
    if (sw_t0 > 0 && !eng_rxfilter_pending()) {
        fprintf(stderr, "aa: receive filter %s taken over after %.0f ms (%s; t %.3f)\n", sw_to ? "NARROW" : "wide", 1000.0 * (now - sw_t0), pic ? "picture" : "no picture", now);
        sw_t0 = 0;
    }
    if (t_ask > 0 && !eng_rxfilter_pending() && pic) {
        fprintf(stderr, "aa: AUTO: %s picture %.0f ms after the decision (%d switches in the last minute; t %.3f)\n", ask_to ? "narrow" : "wide", 1000.0 * (now - t_ask), rx_switches_minute(now), now);
        t_ask = 0;
    }
    if (t_ask > 0 && now - t_ask > 3.0) t_ask = 0;
    if (cur_gain < 0 || scanning() || eng_rxfilter_pending()) { t_bad0 = t_up0 = t_dn0 = -1; return; }
    if (d53_bn && !rx_narrow) { rx_set_narrow(1); t_sw = now_s(); t_bad0 = t_up0 = t_dn0 = -1; return; }   // (mode 53 B-narrow: now, not at rx_tick's next)
    // the level: the lower of the two estimates. rx_cn (amplitude against the receiver's noise at the gain in use) does
    // not see noise the receiver adds after its gain (a carrier sunk into the radio's own floor: the box's gain-held
    // fades read 16 dB there); the envelope's ripple (ardsp, ~20 ms) sees every noise but cannot go below ~7 dB. In the
    // narrow filter the envelope is measured behind it: 2.5 dB less noise, taken back to the wide filter's 20 MHz.
    const int dmaw = narrow_dma_on && sample_dma && !dma_narrow_only();
    const double n_off = dmaw ? narrow_noff_dma : 2.5, n_up = dmaw ? narrow_up_dma : narrow_up_db, n_mg = dmaw ? narrow_margin_dma : narrow_margin_db;
    const double cn_rip = st->cn_db > 0 ? st->cn_db - (rx_narrow ? n_off : 0.0) : 99, cl = rx_cn(st), cn = cl < cn_rip ? cl : cn_rip;
    cnf += 0.35 * (cn - cnf);                                         // (~25 ms)
    const double ago = hist[hi]; hist[hi] = cnf; hi = (hi + 1) % 25;   // (0.25 s ago)
    const int mode = grid_wide_only() ? 0 : dma_narrow_only() ? 2 : narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
    if (narrow_toggle_s > 0 && !dma_narrow_only()) {                  // (test switch AA_NARROW_TOGGLE)
        if (now - t_sw >= narrow_toggle_s) { fprintf(stderr, "aa: AUTO: toggle to %s (t %.3f)\n", rx_narrow ? "wide" : "narrow", now); rx_set_narrow(!rx_narrow); t_sw = now_s(); t_ask = t_sw; ask_to = rx_narrow; }
        return;
    }
    if (mode != 1 || narrow_auto_old) { t_bad0 = t_up0 = t_dn0 = -1; return; }
    if (fail_cn > -99) fail_cn -= 0.2 * 0.01;
    if (now - t_sw < 0.1) { t_bad0 = t_up0 = t_dn0 = -1; return; }
    if (!rx_narrow) {
        const int tracking = st->stage == 3, recent = now - t_pic < 5.0;
        int bad; const char *why; double need_s = narrow_q_ms * 1e-3;
        if (st->fade) { bad = cnf > narrow_fade_floor; why = "coasts through a fade with a carrier there"; }
        else if (!tracking) { bad = 1; why = "lost the lock"; }
        else if (!pic) { bad = 1; why = "lost the picture"; need_s = narrow_loss_s; }
        else { bad = st->edgeq < narrow_q; why = "sync edges failing"; }
        if (!recent) need_s = 1.0;                                    // (no picture in the last 5 s: a slow first acquisition
                                                                      // on a moderate signal is not the wide filter's failure)
        if (!bad) t_bad0 = -1; else if (t_bad0 < 0) t_bad0 = now;
        const double bad_s = t_bad0 < 0 ? 0 : now - t_bad0;
        const int lost_long = bad && bad_s >= need_s;
        const int strong = cnf >= narrow_strong_db;
        const int lost = lost_long && !strong;
        const int drop = narrow_drop_db > 0 && pic && ago < 90 && ago - cnf >= narrow_drop_db && cnf < n_up;
        if (cnf < narrow_dn_db) { if (t_dn0 < 0) t_dn0 = now; } else t_dn0 = -1;
        const int deep = t_dn0 >= 0 && now - t_dn0 >= 0.02 && !(st->fade && cnf <= narrow_fade_floor);
        if (lost_long && strong && !told_strong) { fprintf(stderr, "aa: AUTO: wide %s at a level of %.1f dB (envelope %.1f dB): kept (strong)\n", why, cnf, st->cn_db); told_strong = 1; }
        if (pic && !bad) told_strong = 0;
        if (lost || drop || deep) {
            fail_cn = cnf > fail_cn ? cnf : fail_cn;
            fprintf(stderr, "aa: AUTO: wide %s (t %.3f, edges %.2f, level %.1f dB, %.1f 0.25 s before, envelope %.1f dB; %.0f ms): narrow\n",
                    lost ? why : drop ? "level falling fast" : "in a deep fade", now, st->edgeq, cnf, ago, st->cn_db, 1000.0 * bad_s);
            rx_set_narrow(1); t_sw = now_s(); t_ask = t_sw; ask_to = 1; nsw_t[nsw_n++ % 64] = now;
            t_bad0 = t_up0 = t_dn0 = -1;
        }
    } else {
        const double need = n_up > fail_cn + n_mg ? n_up : fail_cn + n_mg;
        if (cnf > need) { if (t_up0 < 0) t_up0 = now; } else t_up0 = -1;
        if (t_up0 >= 0 && now - t_up0 >= 0.03) {
            fprintf(stderr, "aa: AUTO: level %.1f dB over %.1f: wide (t %.3f)\n", cnf, need, now);
            rx_set_narrow(0); t_sw = now_s(); t_ask = t_sw; ask_to = 0; nsw_t[nsw_n++ % 64] = now;
            t_bad0 = t_up0 = t_dn0 = -1;
        }
    }
}
static int rx_tune(int khz) {
    if (khz < 4900000 || khz > 6100000 || !dsp) return -1;            // (!dsp: not running, no radio to tell)
    afc_khz = 0;                                                      // (another transmitter, maybe: its own offset)
    afc_reside();
    fail_cn = -99;                                                    // (AUTO: nothing known about this one yet)
    cur_khz = khz;
    const int r = rx_tune_code(khz);
    ardsp_retune(dsp);                                       // levels, line lock and vertical lock start afresh
    // (the fast decoder's too. It was not told: a lock it had made on the empty channel's noise lived on into the
    // channel tuned to, NTSC on a PAL picture, until the lock watchdog's 3 s - 4 of 40 changes, live 2026-12-11 - and
    // its fade hold kept the channel left on the screen for the hold time.)
    if (fast_live()) aa_fast_retune();
    if (rx_narrow != told_narrow) { ardsp_set_rxfilter(dsp, rx_narrow, 0.0); told_narrow = rx_narrow; }   // (the profile, no shift)
    return r;
}

static unsigned now_ms(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (unsigned)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u); }
// ---- auto search ---------------------------------------------------------------------------------------------
// Pass 1, every channel of the table: tune, wait 60 ms (the new frequency is taken at the next sweep step, at most a
// field later; the amplitude reading then settles in ~10 ms), note the carrier amplitude at a fixed gain. Pass 2,
// the strongest ones that are not just the skirt of a stronger neighbour (within 12 MHz): tune with the gain control
// back on and see whether a picture locks within 1.2 s - that is what tells an analog transmitter from WiFi or a
// digital video link. Runs as a state machine on the menu thread's 25 ms tick.
#define SCAN_N 88
static int scan_n = SCAN_N;                          // channels in the list of this search
static unsigned short scan_mhz[SCAN_N];              // the list (MHz), from aa_search_start()
typedef struct { int idx, khz, cn_db, pal, has_picture, refined; float amp; } scan_hit_t;
static struct {
    volatile int active, done, idx, phase; unsigned t_next, t_lock, t_solid; int fi; float fine[17]; int old_khz, old_gain, ci;
    float amp[SCAN_N]; unsigned char level[SCAN_N];
    int nhit; scan_hit_t hit[8];
} scan;
static int scanning(void) { return scan.active; }
#define SCAN_GAIN 46
static unsigned char scan_level(float amp) {              // 0..100: 2.5 per dB above an amplitude of 5
    const double db = 20.0 * log10((amp > 5 ? amp : 5) / 5.0);
    return (unsigned char)(db * 2.5 > 100 ? 100 : db * 2.5);
}
static void scan_start(void) {
    if (scan.active) return;
    memset(scan.amp, 0, sizeof scan.amp); memset(scan.level, 0, sizeof scan.level);
    scan.old_khz = cur_khz; scan.old_gain = fixed_gain; scan.nhit = 0; scan.done = 0; scan.idx = 0; scan.phase = 1;
    fixed_gain = SCAN_GAIN;
    rx_narrow = dma_narrow_only();                                    // (the search measures in the wide filter, DMA: narrow; rx_tune tells the demodulator)
    rx_tune(scan_mhz[0] * 1000); scan.t_next = now_ms() + 220;         // (the gain thread needs a moment to set it)
    scan.active = 1;
}
static void scan_finish(int back) {
    fixed_gain = scan.old_gain;
    if (back) rx_tune(scan.old_khz);
    scan.active = 0; scan.done = 1;
}
static void scan_cancel(void) { if (scan.active) { scan_finish(1); scan.done = 0; } }
static void scan_tick(unsigned now) {
    if (!scan.active) return;
    ardsp_stats_t st; eng_stats(&st);
    if (scan.phase == 1) {
        if ((int)(now - scan.t_next) < 0) return;
        scan.amp[scan.idx] = (float)st.amp; scan.level[scan.idx] = scan_level((float)st.amp);
        if (++scan.idx < scan_n) { rx_tune(scan_mhz[scan.idx] * 1000); scan.t_next = now + 60; return; }
        // candidates: local maxima at least 6 dB above the median, strongest first, at most 6
        float s[SCAN_N]; memcpy(s, scan.amp, sizeof s);
        for (int i = 1; i < scan_n; i++) { float v = s[i]; int j = i; while (j > 0 && s[j - 1] > v) { s[j] = s[j - 1]; j--; } s[j] = v; }
        const float thr = 2.0f * s[scan_n / 2];
        unsigned char used[SCAN_N]; memset(used, 0, sizeof used);
        while (scan.nhit < 6) {
            int b = -1;
            for (int i = 0; i < scan_n; i++) if (!used[i] && scan.amp[i] >= thr && (b < 0 || scan.amp[i] > scan.amp[b])) b = i;
            if (b < 0) break;
            for (int i = 0; i < scan_n; i++) if (abs((int)scan_mhz[i] - (int)scan_mhz[b]) <= 12) used[i] = 1;   // its skirt
            scan.hit[scan.nhit++] = (scan_hit_t){b, scan_mhz[b] * 1000, 0, 0, 0, 0, scan.amp[b]};
        }
        if (!scan.nhit) { scan_finish(1); return; }
        scan.ci = 0; scan.fi = 0; scan.phase = 3;
        rx_tune(scan.hit[0].khz - 16000); scan.t_next = now + 60;
        return;
    }
    if (scan.phase == 3) {
        // Pass 1b, around each candidate in 2 MHz steps: where exactly is the carrier? The amplitude is the same
        // wherever the carrier falls inside the receiver's 20 MHz filter (a transmitter on 5740 read 152 there,
        // 157 on 5745, 112 on 5752), so the strongest table channel is often a neighbour. The filter is centred
        // on the LO, 3 MHz below the tuned frequency: the plateau of tuned frequencies is centred 3 MHz above
        // the carrier. Its two half-amplitude edges give the carrier to about a MHz.
        if ((int)(now - scan.t_next) < 0) return;
        scan_hit_t *h = &scan.hit[scan.ci];
        scan.fine[scan.fi] = (float)st.amp;
        if (++scan.fi < 17) { rx_tune(h->khz - 16000 + 2000 * scan.fi); scan.t_next = now + 60; return; }
        float pk = 0; for (int i = 0; i < 17; i++) if (scan.fine[i] > pk) pk = scan.fine[i];
        const float half = 0.5f * pk; double lo = -16, hi = 16;
        for (int i = 0; i < 17; i++) if (scan.fine[i] >= half) { lo = i == 0 ? -16 : -16 + 2 * (i - 1) + 2.0 * (half - scan.fine[i - 1]) / (scan.fine[i] - scan.fine[i - 1]); break; }
        for (int i = 16; i >= 0; i--) if (scan.fine[i] >= half) { hi = i == 16 ? 16 : -16 + 2 * i + 2.0 * (scan.fine[i] - half) / (scan.fine[i] - scan.fine[i + 1]); break; }
        const int est = h->khz + (int)lrint((0.5 * (lo + hi) - 3.0) * 1000.0);
        if (getenv("AA_SCANDBG")) fprintf(stderr, "ctl: fine pass around %d MHz: edges %+.1f .. %+.1f MHz, carrier at %.1f MHz\n", h->khz / 1000, lo, hi, est / 1000.0);
        int b = -1;
        for (int i = 0; i < scan_n; i++) if (b < 0 || abs((int)scan_mhz[i] * 1000 - est) < abs((int)scan_mhz[b] * 1000 - est)) b = i;
        if (abs((int)scan_mhz[b] * 1000 - est) <= 2500) { h->idx = b; h->khz = scan_mhz[b] * 1000; }
        else { h->idx = -1; h->khz = (est + 500) / 1000 * 1000; }                 // not a table channel: the frequency itself
        for (int i = 0; i < scan.ci; i++) if (abs(scan.hit[i].khz - h->khz) <= 4000) h->cn_db = -1;   // the same transmitter twice
        if (++scan.ci < scan.nhit) { scan.fi = 0; rx_tune(scan.hit[scan.ci].khz - 16000); scan.t_next = now + 60; return; }
        { int n = 0; for (int i = 0; i < scan.nhit; i++) if (scan.hit[i].cn_db >= 0) scan.hit[n++] = scan.hit[i]; scan.nhit = n; }
        fixed_gain = scan.old_gain;                                    // the gain control is needed to lock
        scan.ci = 0; scan.phase = 2;
        rx_tune(scan.hit[0].khz); scan.t_next = now + 1500; scan.t_lock = scan.t_solid = 0;
        return;
    }
    // pass 2: does a picture lock on it? (solid lock: the sync edges are being measured)
    scan_hit_t *h = &scan.hit[scan.ci];
    const int sol = st.solid && st.lev_ok;
    if (sol && !scan.t_solid) scan.t_solid = now | 1u;
    if (!sol) scan.t_solid = 0;
    const int good = scan.t_solid && (int)(now - scan.t_solid) >= 400;
    if (!good && (int)(now - scan.t_next) < 0) return;
    h->has_picture = good; h->cn_db = (int)lrint(st.cn_db); h->pal = st.pal;
    if (++scan.ci < scan.nhit) { rx_tune(scan.hit[scan.ci].khz); scan.t_next = now + 1500; scan.t_lock = scan.t_solid = 0; return; }
    // pictures first, then by signal quality
    for (int i = 1; i < scan.nhit; i++) {
        scan_hit_t v = scan.hit[i]; int j = i;
        while (j > 0 && (scan.hit[j - 1].has_picture < v.has_picture || (scan.hit[j - 1].has_picture == v.has_picture && scan.hit[j - 1].cn_db < v.cn_db))) { scan.hit[j] = scan.hit[j - 1]; j--; }
        scan.hit[j] = v;
    }
    scan_finish(1);
}
static void scan_print(void) {
    fprintf(stderr, "aa: search %s, %d of %d\n", scan.active ? "running" : scan.done ? "done" : "idle", scan.idx, scan_n);
    for (int i = 0; i < scan_n; i += 8) {
        fprintf(stderr, "aa:  ");
        for (int k = i; k < i + 8 && k < scan_n; k++) fprintf(stderr, "  %4d:%5.1f", scan_mhz[k], scan.amp[k]);
        fprintf(stderr, "\n");
    }
    for (int i = 0; i < scan.nhit; i++) fprintf(stderr, "aa:   found %d MHz (list entry %d): amplitude %.0f, %s, C/N %d dB, %s\n", scan.hit[i].khz / 1000, scan.hit[i].idx,
        scan.hit[i].amp, scan.hit[i].has_picture ? "picture" : "no picture", scan.hit[i].cn_db, scan.hit[i].pal ? "PAL" : "NTSC");
}


// ---- threads of the engine and its interface ---------------------------------------------------------------------
// the search's clock: every 10 ms while a search runs
static void *scanthread(void *arg) {
    (void)arg; pin(3);
    while (running) {
        usleep(scan.active ? 10000 : 100000);
        scan_tick(now_ms());
    }
    return NULL;
}

// The tracking thread: takes the demodulated blocks in order and runs the line / field tracker over them (which
// calls the application's line and field callbacks). Core 0 to itself, real-time priority 9, uses ~75 % of it.
static bb_host_t *g_host;
static pthread_t th_reader, th_worker[4], th_agc, th_sweep, th_lsync, th_scan, th_track, th_dmadiv, th_plan, th_fusion;
// which of them run (each joined once, by aa_stop), and how far aa_start got with the radio
static int have_reader, have_worker[4], have_agc, have_sweep_th, have_lsync_th, have_scan, have_track, have_dmadiv, have_plan, have_fusion;
static int connected, streaming;
// The lock watchdog (flight safety; tracker, once a second). No picture for AA_LOCKWD (3) s while the tracker measures
// a strong signal (C/N >= AA_LOCKWD_CN, 15 dB) and no search runs: the levels, the line lock and the vertical lock start
// afresh (ardsp_retune), as at a channel change; while it stays lost, again after twice the wait each time (at most
// 30 s). Seen live (safety s2): after 35 s of an overloaded decoder (CPU clock capped at 1104 MHz) the levels stayed
// wrong (sync -3.27 MHz, "levels not found") for 45 s and more after the CPU was back: no picture at C/N 27 dB, nothing
// to start it afresh (the DMA watchdog only acts when the picture's samples stop). AA_LOCKWD=0: off.
static double lw_t0 = -1, lw_wait = -1, lw_s = 3, lw_cn = 15; static uint64_t n_lockwd;
static void lock_watch(const ardsp_stats_t *st, int pic, double now) {
    if (lw_wait < 0) { lw_s = getenv("AA_LOCKWD") ? atof(getenv("AA_LOCKWD")) : 3; lw_cn = getenv("AA_LOCKWD_CN") ? atof(getenv("AA_LOCKWD_CN")) : 15; lw_wait = lw_s; }
    if (lw_s <= 0) return;
    // (not while the radio is silent: the stall guard has that, and the C/N figure is the last one from before)
    if (pic || st->cn_db < lw_cn || scanning() || *(volatile int *)&stall_fresh) { lw_t0 = -1; if (pic) lw_wait = lw_s; return; }
    if (lw_t0 < 0) { lw_t0 = now; return; }
    if (now - lw_t0 < lw_wait) return;
    ardsp_retune(dsp); if (fast_live()) aa_fast_retune(); n_lockwd++;   // (the fast decoder's lock too: it had no such net before 2026-12-11)
    fprintf(stderr, "aa: lock watchdog: no picture for %.0f s at C/N %.0f dB: the picture lock starts afresh (%llu)\n", now - lw_t0, st->cn_db, (unsigned long long)n_lockwd);
    lw_t0 = now; lw_wait = lw_wait * 2 > 30 ? 30 : lw_wait * 2;
}
static void dma_watch(double now, double t_run, int first) {   // (above dma_plan_queue; first: the tracker's first call of a run)
    static uint64_t r0, s0, rb, sb; static double t_ok, t_p, w_s = 0.75; static int fires, rq_row, bo = -1;
    // (the back-off, AA_DMA_WD_BACKOFF=1 / 0; on by default on mode 53 / 55: a dead or undecodable chain there re-requested
    // the stream every 0.75 s for good, and once the radio went off USB (dma16 NOTES RESUME 32). With it the wait after
    // each fire doubles (0.75 s .. 30 s), at most 4 stream requests in a row; the picture back: as before)
    if (bo < 0) bo = getenv("AA_DMA_WD_BACKOFF") ? atoi(getenv("AA_DMA_WD_BACKOFF")) != 0 : dma_base == 53;
    ardsp_stats_t st; eng_stats(&st);
    if (first) { r0 = rb = d_reads; s0 = sb = st.samples; t_ok = t_p = now; fires = 0; w_s = 0.75; rq_row = 0; return; }
    if (dma_wdt_s >= 0 && t_run >= dma_wdt_s && !dma_wdt_on) { dma_wdt_on = 1; fprintf(stderr, "aa: AA_DMA_WDTEST: the plan's samples dropped from %.1fs\n", t_run); }
    const uint64_t dr = d_reads - r0, ds = st.samples - s0; r0 = d_reads; s0 = st.samples;
    const double dt = now - t_p; t_p = now;
    if (dr < (uint64_t)(4e6 * dt) || ds * 100 >= dr || scanning()) {    // (the stream not read on, the picture moving, a search)
        t_ok = now; rb = d_reads; sb = st.samples; if (ds * 100 >= dr) { fires = 0; w_s = 0.75; rq_row = 0; } return;
    }
    if (now - t_ok < (bo ? w_s : 0.75)) return;
    fires++; dma_wd_n++;
    __atomic_store_n(&dma_wd_req, 1, __ATOMIC_RELEASE);
    ardsp_retune(dsp);
    // (flight safety, without the back-off too: after 4 stream requests in a row one every ~10 s (13 fires), not one every
    // 0.75 s for good: such request storms took the radio off USB on mode 53. The timelines and the acquisition start
    // afresh at every fire as before)
    int r = 1; const int again = fires >= 3 && (rq_row < 4 || (!bo && fires % 13 == 0));
    if (again) { __atomic_store_n(&dma_wd_rq, 1, __ATOMIC_RELEASE); r = 0; rq_row++; }   // (made by the dmadiv thread: dma_wd_service)
    if (bo) { w_s *= 2; if (w_s > 30) w_s = 30; }
    if (dma_wdt_on == 1 && (dma_wdt_l < 2 || again)) dma_wdt_on = 2;
    const double span = now - t_ok;
    fprintf(stderr, "aa: DMA watchdog at %.1fs: %.2f MS/s read, picture %.2f MS/s for %.2f s: the plan's timelines and acquisition afresh%s (%llu)\n", t_run,
            (double)(d_reads - rb) / span / 1e6, (double)(st.samples - sb) / span / 1e6, span,
            again ? (r ? ", the stream requested again: refused" : ", the stream to be requested again") : bo && fires >= 3 ? " (stream requests: 4 in a row done)" : "", (unsigned long long)dma_wd_n);
    if (bo && fires >= 2) fprintf(stderr, "aa: DMA watchdog: next look in %.1f s\n", w_s);
    t_ok = now; rb = d_reads; sb = st.samples;
}
static void *tracker(void *arg) {
    (void)arg; pin(0); rt_prio(9);
    const unsigned nap_us = getenv("AA_NAP") ? (unsigned)atoi(getenv("AA_NAP")) : 600;
    double t0 = now_s(), tl = t0, tk = t0, twd = t0; int was_pic = 0; uint64_t k_hlost = 0, k_fb = 0;
    const double stuck_s = getenv("AA_STUCKTEST") ? atof(getenv("AA_STUCKTEST")) : 0;   // (test: the tracker stops at S s: the app's engine watchdog)
    ardsp_stats_t prev = {0};
    uint64_t pv_lines = 0, pv_linesb = 0;          // (chain B's share of the stream lines since the last status line)
    while (running) {
        uint64_t t = tail_seq; block_t *bk = &q[t % QN];
        // (nothing ready: a longer nap, so that a block or two are waiting afterwards. Short naps cost: at 200 us
        // this thread spent 14% of its core entering and leaving sleep.)
        if (t >= __atomic_load_n(&head_seq, __ATOMIC_ACQUIRE) || __atomic_load_n(&bk->state, __ATOMIC_ACQUIRE) != 2) { if (wake_on_work) wait_for_block(t); else usleep(nap_us); }
        else {
            const int64_t tc0 = aa_lat_on ? aa_lat_ns() : 0;
            if (bk->n > 0) ardsp_consume(dsp, bk->start, bk->n);
            if (bk->dma) ardsp_audio_done(&bk->dpl);              // (sound on: the frame's part of it is summed; nothing when off)
            if (aa_lat_on) {
                aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FRAME);
                if (lr) {
                    lr->i = bk->n; lr->v[0] = bk->lt[0]; lr->v[1] = bk->lt[1]; lr->v[2] = bk->lt[2]; lr->v[3] = bk->lt[3]; lr->v[4] = tc0; lr->v[5] = aa_lat_ns();
                    lr->v[6] = bk->lt[4]; lr->v[7] = bk->lt[5]; lr->v[8] = bk->start; lr->v[9] = (int64_t)bk->seq | (int64_t)(bk->lt_nl & 0xffff) << 32 | (int64_t)(bk->lt_w & 15) << 48;
                }
            }
            __atomic_store_n(&bk->state, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&tail_seq, t + 1, __ATOMIC_RELEASE);
        }
        double now = now_s();
        if (stuck_s > 0 && now - t0 >= stuck_s) { fprintf(stderr, "aa: AA_STUCKTEST: the tracker stops at %.1f s\n", now - t0); while (running) usleep(100000); break; }
        if (sample_dma && !fusion_on && (now - twd >= 0.25 || twd == t0)) { dma_watch(now, now - t0, twd == t0); twd = now; }   // (the engine's DMA watchdog; not on the pair stream: no decoder is fed there yet)
        if (now - tk >= 1.0) {                    // the picture lock, checked once a second; its changes always go out
            tk = now;
            ardsp_stats_t st; eng_stats(&st);
            const int pic = picture_flag(&st);  // (what aa_get_status() calls locked)
            static double t_why;
            if (!pic && st.locked && now - t_why >= 10.0) {   // (why the picture flag is off over a tracked line loop)
                t_why = now; fprintf(stderr, "aa: line loop tracking without the picture flag: %s%s\n", st.solid ? "" : "not steady on the sync edge ", st.lev_ok ? "" : "levels not found");
            }
            lock_watch(&st, pic, now);
            if (pic != was_pic) {
                d53_pic = pic;
                if (pic) fprintf(stderr, "aa: picture locked at %.1fs, %s, C/N %.0f dB, %d MHz\n", now - t0, st.pal ? "PAL" : "NTSC", st.cn_db, cur_khz / 1000);
                else fprintf(stderr, "aa: picture lost at %.1fs, %d MHz\n", now - t0, cur_khz / 1000);
                was_pic = pic;
            }
            // (why, when the line loop or the lock gave way in the last second: at most a line a second, only then)
            if (st.hlost != k_hlost || st.fallbacks != k_fb) {
                fprintf(stderr, "aa: at %.1fs: %llu fall-back(s) from the sync edge to the template, %llu lock loss(es)%s%s%s, sync %.2f MHz\n", now - t0,
                        (unsigned long long)(st.fallbacks - k_fb), (unsigned long long)(st.hlost - k_hlost),
                        st.hlost != k_hlost ? " (last: " : "", st.hlost != k_hlost ? st.lost_why : "", st.hlost != k_hlost ? ")" : "", st.sync_mhz);
                k_hlost = st.hlost; k_fb = st.fallbacks;
            }
        }
        if (cfg.status_every_s <= 0) continue;
        if (now - tl >= (double)cfg.status_every_s) {
            ardsp_stats_t st; eng_stats(&st);
            double dt = now - tl;
            unsigned depth = (unsigned)(head_seq - tail_seq);
            ardsp_colour_t ci_; ardsp_colour_info(dsp, &ci_);       // (subcarrier against our clock, burst against the sync)
            if (fast_live()) {                                      // (the lean decoder's own line)
                aa_fast_info_t fi; aa_fast_info(&fi);
                fprintf(stderr, "%6.1fs fast | decoder %.1f us a frame (%.1f %% of a core at the full rate), queue %d, dropped %llu, restarts %llu, holes %llu | read -> decoded %.0f us mean, %.0f us max | video SNR %.1f dB, C/N A %.1f B %.1f dB, burst noise %.3f, colour %d sc %+.0f Hz, weak stage %d, held rows %llu (%llu filled) | I/Q A %+.4f %+.4f B %+.4f %+.4f\n",
                        now - t0, fi.cpu_us, fi.cpu_us / 2.718, fi.queued, (unsigned long long)fi.dropped, (unsigned long long)fi.restarts, (unsigned long long)fi.holes, fi.lat_us, fi.lat_max_us, fi.video_snr_db, fi.cn_a, fi.cn_b, fi.burst_noise, fi.colour, fi.sc_hz, fi.weak_stage, (unsigned long long)fi.held_rows, (unsigned long long)fi.held_filled, fi.iq_a[0], fi.iq_b[0], fi.iq_a[1], fi.iq_b[1]);
                if (fi.prof[0] > 0) fprintf(stderr, "%6.1fs fast prof | decode call %.1f us a frame: decoder %.1f, 720-column rows %.1f, the application's row call %.1f, its field call %.1f\n",
                                            now - t0, fi.prof[0], fi.prof[0] - fi.prof[1] - fi.prof[2] - fi.prof[3], fi.prof[1], fi.prof[2], fi.prof[3]);
            }
            fprintf(stderr, "%6.1fs %s %s | %.2f MS/s, lost %llu drop %llu q %u | hsync %.0f%% fields/s %.1f (%d) line %.3f us | sync %.2f 40IRE %.2f wrap %.2f lev %d | hlost %llu vresync %llu vshift %llu | amp %.0f clip %.0f%% gain %d C/N %.0f dB burst %.2f sc %+.0f Hz cg %.2f | holes %d at %+.2f pokes %d len %d | gaps %llu (%llu us) | chain B %.0f%% | lsync %d | level %.1f dB\n",
                    now - t0, st.locked ? "LOCK" : "----", st.pal ? "PAL " : "NTSC",
                    (st.samples - prev.samples) / dt / 1e6, (unsigned long long)r_lost,
                    (unsigned long long)r_dropped, depth,
                    st.lines > prev.lines ? 100.0 * (st.hsyncs - prev.hsyncs) / (double)(st.lines - prev.lines) : 0,
                    (st.fields - prev.fields) / dt, st.last_field_lines, st.line_us, st.sync_mhz, st.gap_mhz, st.wrap_mhz,
                    st.lev_ok, (unsigned long long)st.hlost, (unsigned long long)st.vresync, (unsigned long long)st.vshift, st.amp, st.clip_pct, cur_gain, st.cn_db, st.burst_mhz, ci_.sc_hz, ci_.chroma_gain, sweep_holes, sweep_err, sweep_pokes, sweep_cur, (unsigned long long)r_gaps, (unsigned long long)r_gap_us, r_lines > pv_lines ? 100.0 * (double)(r_linesb - pv_linesb) / (double)(r_lines - pv_lines) : 0.0, lsync_sent, rx_cn(&st));
            if (sample_dma) {                                       // (sample path DMA: its own line)
                static uint64_t p_reads, p_kept;
                char ch_[40]; if (dma_base == 53) snprintf(ch_, sizeof ch_, "mode %d antenna %s", dma_mode_shown(), dma_ant_shown()); else snprintf(ch_, sizeof ch_, "chain %c", dma_chain ? 'B' : 'A');
                fprintf(stderr, "%6.1fs dma | %s | %.2f MS/s read, %.2f kept (%s) | flagged %llu bad %llu err %llu lost(radio) %llu | switches %llu (probes %llu, back %llu) lead %.0f us landed %+.1f lines | drop at the plan queue %llu, block queue: workers %llu tracker %llu ring %llu | warm-up drops %llu\n",
                        now - t0, ch_, (double)(d_reads - p_reads) / dt / 1e6, (double)(d_kept - p_kept) / dt / 1e6,
                        d_narrowf ? "narrow codes: de-duplicated" : "wide", (unsigned long long)d_flagged, (unsigned long long)d_badw, (unsigned long long)d_errs,
                        (unsigned long long)d_lost_radio, (unsigned long long)dv_switches, (unsigned long long)dv_probes, (unsigned long long)dv_backs, dv_lead_us, dv_land_err, (unsigned long long)r_drop_pq, (unsigned long long)r_drop_w, (unsigned long long)r_drop_t, (unsigned long long)r_drop_ring, (unsigned long long)r_warm);
                p_reads = d_reads; p_kept = d_kept; d_narrowf = 0;
                if (dma_mode == 53) {                               // (mode 53: the radio's chain choice)
                    static uint64_t p_u, p_ub, p_sw, p_st;
                    const uint64_t du = d53_units - p_u;
                    char lv[48];   // (patterns 4 / 5: the radio does not probe, its levels read 0)
                    if (d53_lv[0] || d53_lv[1]) snprintf(lv, sizeof lv, "level A %d B %d", d53_lv[0], d53_lv[1]); else snprintf(lv, sizeof lv, "levels n/a (pattern %d)", dma_pat53);
                    fprintf(stderr, "%6.1fs d53 | pattern %d%s%s | units %llu, %s B %.1f %% | radio switches %.0f/s | %s | stamped %.1f %%%s\n",
                            now - t0, dma_pat53, d53_guard == 3 ? " (watchdog fallback)" : d53_guard == 2 ? " (B-runaway guard)" : d53_guard ? " (CPU guard)" : "", d53_bn ? " B-narrow" : "", (unsigned long long)du, d53_swap() ? "antenna" : "chain", du ? 100.0 * (double)(d53_unitsb - p_ub) / (double)du : 0.0,
                            (double)(d53_sw - p_sw) / dt, lv, du ? 100.0 * (double)(d53_st - p_st) / (double)du : 0.0,
                            !d53_swap() ? "" : !rdiv_mode() ? " | changes at the unit change" : rdiv_live ? " | changes line-timed" : " | changes at the unit change (no line timing)");
                    p_u = d53_units; p_ub = d53_unitsb; p_sw = d53_sw; p_st = d53_st;
                }
                if (es_want) fprintf(stderr, "%6.1fs step | endless %s: entered %llu, held restarts %llu (landed %+.1f lines, %d seen: mean %.1f max %.0f off; lead %.0f us), re-armed %llu | gain A %d B %d (BB+0x014 0x%04x), writes %llu (%llu in the blanking) | amplitude A %.0f B %.0f, at a rail A %.1f B %.1f %% | AFC %+d kHz, %d moves (%llu direct, %llu held) | filter %d (%llu writes) | sync tip %.3f MHz | holes %d\n",
                                     now - t0, es_on ? "on" : "off", (unsigned long long)es_enters, (unsigned long long)es_restarts, es_land, es_land_n, es_land_n ? es_land_abs / es_land_n : 0.0, es_land_max, es_lead_us, (unsigned long long)es_rearms, es_hint[0], es_hint[1], es_hint[0] >= 0 && es_hint[1] >= 0 ? es_word() : 0,
                                     (unsigned long long)es_gain_writes, (unsigned long long)es_timed, pa_amp[0], pa_amp[1], pa_clip_pct[0], pa_clip_pct[1], afc_khz, afc_moves, (unsigned long long)es_lo_moves, (unsigned long long)es_lo_held, es_flt ? es_flt : wide_code + 1, (unsigned long long)es_flt_writes, st.sync_mhz, holes_now());
            }
            if (sample_dma) {   // (the picture samples against the 8.40 MS/s grid: on the 16 MHz stream ~8.35 (99.4 %) is all of
                // them, the rest the block changes; below that, frames dropped. Chain B's level from mode 43's probes)
                const double ms = (st.samples - prev.samples) / dt / 1e6;
                char bl[48] = "";
                if (dv_pn > 0 && dv_pa > 0 && dv_pb > 0) snprintf(bl, sizeof bl, " | chain B %+.1f dB against A (probes)", 10.0 * log10(dv_pb / dv_pa));
                char wd[160] = "";                                      // (the watchdogs, once one has acted: dma_watch)
                if (st.dma_restarts || dma_wd_n) snprintf(wd, sizeof wd, " | watchdog: plan %llu, engine %llu (stream %llu)", (unsigned long long)st.dma_restarts,
                                                          (unsigned long long)dma_wd_n, (unsigned long long)dma_wd_streams);
                if (ardsp_dma_track()) { static unsigned long tf0_; const unsigned long tf_ = ardsp_dma_track_frames(); const size_t l_ = strlen(wd);   // (the tracking filter: its setting, frames it worked on since the last line)
                    snprintf(wd + l_, sizeof wd - l_, " | trk %d: %lu frames", ardsp_dma_track(), tf_ - tf0_); tf0_ = tf_; }
                if (d_shed || d_shed2) { const size_t l_ = strlen(wd); snprintf(wd + l_, sizeof wd - l_, " | shed: tracking %llu, all %llu", (unsigned long long)d_shed, (unsigned long long)d_shed2); }
                fprintf(stderr, "%6.1fs dma | stream mode %d, antenna %s%s | picture %.2f MS/s = %.1f %% of the %.2f MS/s grid%s%s\n", now - t0, dma_mode_shown(),
                        dma_ant_shown(), dma_base == 53 ? (ant_want == 0 ? " (AUTO: the radio picks per unit)" : "") : dma_base != 29 && ant_want == 0 ? " (AUTO: A on this stream)" : dma_b_narrow ? " (narrow filter)" : "",
                        ms, 100.0 * ms / (FS_OUT / 1e6), FS_OUT / 1e6, bl, wd);
                dv_pa = dv_pb = 0; dv_pn = 0;
                if (ardsp_audio_khz()) {                               // (sound on: its own line)
                    ardsp_audio_stat_t as; ardsp_audio_stat(&as);
                    fprintf(stderr, "%6.1fs sound | subcarrier %.1f MHz %+.1f kHz: %s (spread %.2f, ~%.0f kHz deviation of the carrier), %llu samples, restarts %llu, clipped %llu\n", now - t0, as.khz / 1000.0, as.off_khz,
                            as.open ? "carrier found, playing" : "none found (silence)", as.cv, as.dev_khz, (unsigned long long)as.samples, (unsigned long long)as.resyncs, (unsigned long long)as.clipped);
                }
            }
            prev = st; tl = now; pv_lines = r_lines; pv_linesb = r_linesb;
        }
    }
    return NULL;
}

void aa_config_default(aa_config_t *c) {
    memset(c, 0, sizeof *c);
    c->stream_mode = 27; c->sweep = 1; c->sweep_ticks = 25912; c->sweep_lock = 1; c->workers = 3; c->fixed_gain = -1;
    c->bwcode = 4; c->lo_offset_khz = -3000; c->status_every_s = 0; c->verbose = 0;
    c->sample_path = 0;
}

// ---- a run: aa_start .. aa_stop, as often as the application likes in one process --------------------------------
// (kestrel-gnd runs HD and analog in one program: the engine is started again after each aa_stop.) Everything a run
// changes is put back to what a fresh process has by start_fresh(), before the run's threads exist; what is kept on
// purpose is listed there. aa_stop undoes exactly what aa_start did (each thread joined once, the socket closed, the
// radio let go, the demodulator freed) and may be called any number of times, also after a start that failed.
static void start_fresh(void) {
    lw_t0 = -1; lw_wait = -1; n_lockwd = 0;                                           // (the lock watchdog)
    for (int i = 0; i < QN; i++) if (q[i].state || q[i].n || q[i].seq || q[i].start || q[i].dma) memset(&q[i], 0, sizeof q[i]);   // (3.5 MB: only what was used is written, so the rest takes no memory)
    // no block of the last run is planned, demodulated or consumed again
    head_seq = job_seq = tail_seq = 0;             // (the new demodulator's ring starts at 0 too)
    job_waiters = 0; trk_waiting = 0;              // (AA_WAKE; futex words may keep their values)
    r_drop_pq = r_warm = 0; r_frames = r_lost = r_dropped = r_bytes = r_filled = r_gaps = r_gap_us = r_antb = 0; r_lines = r_linesb = 0;
    last_ant = 0; fw_level = 0;                    // (the radio image may have been loaded again meanwhile)
    cur_gain = -1; agc_hint = AGC_HINT0;
    sweep_ok = 0; sweep_err = 0; sweep_pokes = sweep_holes = sweep_cur = 0;
    es_lo_moves = es_lo_held = es_flt_writes = 0; es_band_khz = -1; es_flt = 0;
    es_want = 0; es_on = 0; es_fix_t = 0; es_enters = es_restarts = es_rearms = es_gain_writes = es_timed = es_untimed = 0; es_hint[0] = es_hint[1] = es_common = -1; es_delta[0] = es_delta[1] = 0; es_land_h0 = -1; es_land = 0; es_lead_us = 1000; es_land_n = 0; es_land_abs = es_land_max = 0;
    pa_sum[0] = pa_sum[1] = pa_cnt[0] = pa_cnt[1] = pa_clip[0] = pa_clip[1] = 0;
    lsync_sent = 0; rtemp_dc = -10000; rtemp_n = 0; rtemp_started = 0; rtemp_every = getenv("AA_RTEMP") ? atof(getenv("AA_RTEMP")) : -1;
    d_flagged = d_badw = d_errs = d_switch = d_lost_radio = d_kept = d_reads = d_narrowf = 0;   // (sample path DMA)
    dma_wd_req = 0; dma_wd_rq = 0; dma_wdt_on = 0; dma_wd_n = dma_wd_streams = 0;                        // (its watchdog: dma_watch)
    { const char *e = getenv("AA_DMA_WDTEST"); dma_wdt_s = -1; dma_wdt_l = 1; if (e) { dma_wdt_s = atof(e); const char *c = strchr(e, ':'); if (c) dma_wdt_l = atoi(c + 1); } }
    memset(&dma_l4st, 0, sizeof dma_l4st); d53_units = d53_unitsb = d53_sw = d53_st = 0; d53_swlast = -1; d53_lv[0] = d53_lv[1] = 0; d53_lsum[0] = d53_lsum[1] = 0; d53_ln = 0; d53_guard = 0; d53_guards = 0; d53_lab[0] = d53_lab[1] = 0; d53_lab_f = 0; d53_bn = 0; d53_bns = 0; d53_pic = 1;
    dv_amp[0] = dv_amp[1] = 0; dv_seen[0] = dv_seen[1] = 0; dv_active = -1; dv_off = 0; dv_have_off = 0; dv_mc_hi = 0; dv_mc_last = 0;
    dv_sw_new = 0; dv_switches = dv_probes = dv_backs = 0; dv_lead_us = 400; dv_land_err = 0; dv_pa = dv_pb = 0; dv_pn = 0;
    memset((void *)&scan, 0, sizeof scan);         // a search cut short by aa_stop is gone, and so are its results
    rec_left = 0;
    // Kept: cur_khz (the frequency last asked for: the application tunes after aa_start; aa_set_lo_offset retunes to
    // it), ant_want (the application's antenna choice, sent once the image can take it), the sharpness (the workers'
    // filter, ardsp_set_sharpness), scan_mhz / scan_n (the next search's list replaces them), and a complete diagnostic
    // capture: it stays the application's until aa_diag_release (aa_diag_start refuses a new one until then).
}
static int start_thread(pthread_t *t, int *have, void *(*fn)(void *), void *arg) {
    *have = pthread_create(t, NULL, fn, arg) == 0;
    if (!*have) fprintf(stderr, "aa: no thread\n");
    else {                                              // (named, for top -H and /proc/PID/task/*/comm)
        char nm[32];
        snprintf(nm, sizeof nm, "%s", fn == reader ? "aa-reader" : fn == agc ? "aa-agc" : fn == sweepctl ? "aa-sweep" :
                 fn == lsyncctl ? "aa-lsync" : fn == dmadiv ? "aa-dmadiv" : fn == fusionctl ? "aa-fusion" : fn == planner ? "aa-plan" : fn == scanthread ? "aa-scan" : fn == tracker ? "aa-track" : "aa-thread");
        if (fn == worker) snprintf(nm, sizeof nm, "aa-worker%d", 1 + (int)(intptr_t)arg);
        nm[15] = 0; pthread_setname_np(*t, nm);
    }
    return *have ? 0 : -1;
}
static int start_failed(void) { aa_stop(); return -1; }
// After the DMA stream's request: which frames come. The DMA-stream image sends 'AAD1' at once (~4000 frames a
// second); the analog image without it accepts the request and sends nothing (box, 2026-12-03), an unknown image may
// send its own format. Up to 0.5 s, the frames read here are dropped; 0 = DMA frames, -2 = another format, -3 = none.
static int dma_probe(void) {
    static uint8_t b[16384]; const double t0 = now_s();
    while (now_s() - t0 < 0.5) {
        struct pollfd pf = { sfd, POLLIN, 0 };
        if (poll(&pf, 1, 100) <= 0) continue;
        const ssize_t r = read(sfd, b, sizeof b);
        if (r < (ssize_t)(sizeof(struct arlink_sock_rec) + 46)) continue;
        const uint8_t *p = b + sizeof(struct arlink_sock_rec);
        if (!memcmp(p, "AAD1", 4) || (fusion_on && !memcmp(p, "AAP1", 4))) return 0;
        if (!memcmp(p, "AAS3", 4)) return -2;
    }
    return -3;
}   // (the radio is let go again, for whatever comes next)

int aa_start(const aa_config_t *c, const aa_sink_t *s) {
    if (connected) { fprintf(stderr, "aa: aa_start while running (aa_stop first)\n"); return -1; }
    cfg = *c; sink = *s;
    stream_mode = cfg.stream_mode; sweep_mode = cfg.sweep;
    sample_dma = cfg.sample_path == 1;                               // AA_SAMPLE_PATH (cpu | dma) over the setting
    if (getenv("AA_SAMPLE_PATH")) sample_dma = !strcmp(getenv("AA_SAMPLE_PATH"), "dma");
    int dma_fixed = 0;                                                // (AA_DMA_MODE: that mode only, test)
    dma_base = 43;
    dma_grid = 0;
    if (getenv("AA_DMA_MODE")) { const int m = atoi(getenv("AA_DMA_MODE")); if (m == 29 || m == 37 || m == 41 || m == 43 || m == 53) { dma_base = m; dma_fixed = 1; } else if (m == 55 || m == 57 || m == 59) { dma_base = 53; dma_grid = m; dma_fixed = 1; } }
    // (divfinal: without AA_DMA_MODE the diversity mode first: STREAM mode 59 with the tap swap (radio image
    // analogascention-dmadiv.img, development image r7): antenna AUTO = the radio picks per unit with the change timed into
    // the sync tip, A / B = patterns 4 / 5. An image without it refuses the request: mode 43 as before (below), then 29.
    // AA_DMA_DIV59=0: mode 43 first, as before. Only at the wide filter's default code 4 (the grid timeline is that rate's))
    int dma_try59 = 0;
    if (sample_dma && !dma_fixed && (getenv("AA_DMA_DIV59") ? atoi(getenv("AA_DMA_DIV59")) != 0 : 1) && !(cfg.bwcode >= 0 && cfg.bwcode <= 5 && cfg.bwcode != 4) && !getenv("AA_DMA_RATE")) {
        dma_base = 53; dma_grid = 59; dma_try59 = 1;
    }
    // (the pair stream - mode 61 instead, see fusion_request; off by default - where the mode switch loaded its radio
    // image for it, AA_FUSION_LOADED=1 (the menu's SIGNAL > Antennas FUSION, analogascention-ctl pick_image); without the
    // mode switch's word, AA_FUSION_STREAM=1 (a test setting, by hand). AA_FUSION_LOADED=0: never, whatever else asks)
    {   const char *fl = getenv("AA_FUSION_LOADED"), *fs = getenv("AA_FUSION_STREAM");
        fusion_on = AA_FUSION_BUILT && sample_dma && (fl && *fl ? atoi(fl) == 1 : fs && atoi(fs) == 1); }
    if (fusion_on) { dma_base = AA_FUSION_MODE; dma_grid = 0; dma_try59 = 0; dma_fixed = 1; aa_fusion_ctl_init(&fus, fus_req, NULL); aa_fusion_reset(); aa_fusion_auto_reset(); { aa_fusion_auto_t a; aa_fusion_auto_get(&a); fus_auto = a.on; if (a.on) fprintf(stderr, "aa: pair stream: the automatic choice of the source (AA_FUSION_AUTO=0: off): both antennas, or one alone when the other is under %.1f dB and %.1f dB or more below it (back at %.1f / within %.1f dB); probes of %u dual units every %u ms; %s\n", a.in_db, a.gap_db, a.out_db, a.gap_out_db, a.probe_n, a.probe_ms,
                a.rule == 1 ? "rule 1 (AA_FUSION_AUTO_RULE=0: the 20 ms rule): both antennas through a dip, one alone only after the other is down that far for AA_FUSION_AUTO_DIP_MS or the dual fails in the dip" : "rule 0: one alone 20 ms after the other is down that far (AA_FUSION_AUTO_DWELL_MS)"); }
                   }
    dma_mode = dma_base; dma_b_narrow = 0; dma_b_fail = 0;
    dma_chain = dma_base == 29 && ant_want == 2; sweep_dur = cfg.sweep_ticks ? cfg.sweep_ticks : 25912; sweep_lock = cfg.sweep_lock;
    n_workers = cfg.workers < 1 ? 1 : cfg.workers > 4 ? 4 : cfg.workers; fixed_gain = cfg.fixed_gain; lo_off_khz = cfg.lo_offset_khz;
    if (getenv("AA_LO_OFF")) lo_off_khz = atoi(getenv("AA_LO_OFF"));   // (test switch: the wide LO against the channel, kHz)
    if (sample_dma && !dma_nz) dma_noise_init();                       // (test switch AA_DMA_NOISE: see dma_noise_add)
    start_fresh();
    running = 1;
    // The demodulator's debug messages: lock events, line-length and edge statistics. Without a signal they are about
    // 40 lines (2.4 kB) a second (measured), locked about 8 (0.75 kB, from the code): only when asked for.
    ardsp_run_debug = cfg.verbose != 0;   // a variable, not setenv (other threads of the process call getenv)
    debug_hooks = getenv("AA_DEBUG_HOOKS") && atoi(getenv("AA_DEBUG_HOOKS")) > 0;
    // (sample path DMA: on by default. Offline on the box (the engine's threads on a 35 dB recording at the radio's pace,
    // tools harness dreplay): capture -> consumed 1.88 -> 1.60 ms median, 2.33 -> 1.95 p90, CPU the same; overloaded
    // (test noise to ~12 dB) 472 -> 337 dropped frames a second. AA_WAKE=0 / 1 over it; the standard path as before.)
    wake_on_work = getenv("AA_WAKE") ? atoi(getenv("AA_WAKE")) > 0 : sample_dma;
    if (getenv("AA_PMQOS") && atoi(getenv("AA_PMQOS")) > 0) {
        const int32_t us = 0;
        pmqos_fd = open("/dev/cpu_dma_latency", O_WRONLY | O_CLOEXEC);
        if (pmqos_fd >= 0 && write(pmqos_fd, &us, sizeof us) != (ssize_t)sizeof us) { close(pmqos_fd); pmqos_fd = -1; }
        fprintf(stderr, "aa: CPU latency request 0 us: %s\n", pmqos_fd >= 0 ? "held" : strerror(errno));
    }
    if (wake_on_work) fprintf(stderr, "aa: wake-on-work (workers and tracker sleep on futexes)\n");
    stall_ms = getenv("AA_STALL_MS") ? atoi(getenv("AA_STALL_MS")) : 150; stall_fresh = 0; stall_rq = 0; stall_pend = 0;   // (the stream stall guard: reader)
    if (getenv("AA_STALLTEST") && sscanf(getenv("AA_STALLTEST"), "%lf:%lf", &stall_t0, &stall_d) != 2) stall_t0 = -1;
    last_field_ns = 0;
    bb_dev_list_t *list = NULL; bb_dev_handle_t *dev = NULL;
    arlink_set_heartbeat(getenv("AA_HEARTBEAT") ? atoi(getenv("AA_HEARTBEAT")) : 0);   // its echoes cost stream time
    if (bb_host_connect(&g_host, "127.0.0.1", 50000) < 0) { g_host = NULL; return start_failed(); }
    connected = 1;
    if (bb_dev_getlist(g_host, &list) >= 1) dev = bb_dev_open(list[0]);
    if (list) bb_dev_freelist(list);
    if (!dev) { fprintf(stderr, "aa: no radio\n"); return start_failed(); }
    int a = bb_ioctl_ex(dev, 0x0b000002, NULL, NULL, 3000), b = bb_ioctl_ex(dev, 0x0b000000, NULL, NULL, 3000);
    fprintf(stderr, "aa: radio init=%d start=%d\n", a, b);
    struct arlink_sock_attach at = {.slot = 7, .port = 0x5a};
    sfd = ioctl(arlink_devfd(), ARLINK_IOC_SOCK_ATTACH, &at);
    if (sfd < 0) { perror("attach"); return start_failed(); }
    if (cfg.bwcode >= 0) { uint8_t in[4] = {(uint8_t)cfg.bwcode, 0, 0, 0}, o[8]; uint32_t got = 0; int r = arlink_request(0x0c5a0046, in, 4, o, sizeof o, &got, 3000); fprintf(stderr, "aa: setbw %d -> %d\n", cfg.bwcode, r); usleep(200000); }
    {   // analog mode: stop the firmware's search/recovery receiver restarts (they freeze the sample tap)
        uint8_t in[8] = {1, 0, 0, 0, 0, 0, 0, 0}, o[16]; uint32_t got = 0;
        int r = arlink_request(0x0c5a0047, in, 8, o, sizeof o, &got, 3000);
        fprintf(stderr, "aa: analog mode (hold restarts) -> %d\n", r);
    }
    if (sweep_mode) {
        const uint32_t t[12] = {0x810, 0x0080183a, ~0u, 0x814, 0, ~0u, 0x870, 0xfdd, ~0u, 0x980, sweep_dur, 0xffff};
        int r = poke(1, 4, t, NULL);
        sweep_ok = !r;
        fprintf(stderr, "aa: sweep-step frame program (0x%x ticks) -> %d%s\n", sweep_dur, r, r ? " (old firmware? using the broadcast receive)" : "");
    }
    ardsp_run_sweep = sweep_ok != 0;   // colour table of that receive path
    rx_narrow = 0; told_narrow = 0; narrow_cn = 99; narrow_switches = afc_moves = afc_jumps = g1_kicks = 0; afc_khz = 0; afc_reside(); afc_flips = 0;
    hole_seen_n = 0; hole_seen_t = 0; g1_hint = -1; g1_ticks = 0; g1_last = g1_quiet = 0;
    wide_code = cfg.bwcode >= 0 && cfg.bwcode <= 5 ? cfg.bwcode : 4;
    if (sweep_ok && wide_code != 4) {   // -b / AA_BWCODE: SETBW (above) writes user 8's word; the step's filter is user 11's, BB+0x9f8[10:8]
        const uint32_t t[3] = {0x9f8, (uint32_t)wide_code << 8, 0x700u}; uint32_t back[1] = {0};
        int r = poke(1, 1, t, back); fprintf(stderr, "aa: step filter code %d -> %d, reg9f8=0x%08x\n", wide_code, r, back[0]);
    }
    narrow_env = getenv("AA_NARROW") ? atoi(getenv("AA_NARROW")) : -1;   // (test switch over the menu's choice)
    if (fusion_on) narrow_env = 0;                                     // (the pair stream: its 20 MS/s geometry is the wide code 4's; never the narrow filter)
    if (getenv("AA_NARROW_CODE")) narrow_code = atoi(getenv("AA_NARROW_CODE"));
    if (getenv("AA_NARROW_LO")) narrow_lo_khz = atoi(getenv("AA_NARROW_LO"));
    if (getenv("AA_NARROW_DN")) narrow_dn_db = atof(getenv("AA_NARROW_DN"));
    if (getenv("AA_NARROW_UP")) narrow_up_db = atof(getenv("AA_NARROW_UP"));
    narrow_auto_old = getenv("AA_NARROW_AUTO") && atoi(getenv("AA_NARROW_AUTO")) == 1;
    if (narrow_auto_old) { if (!getenv("AA_NARROW_DN")) narrow_dn_db = 9.0; if (!getenv("AA_NARROW_UP")) narrow_up_db = 13.0; }
    if (getenv("AA_NARROW_LOSS_MS")) narrow_loss_s = atof(getenv("AA_NARROW_LOSS_MS")) / 1000.0;
    if (getenv("AA_NARROW_MARGIN")) narrow_margin_db = atof(getenv("AA_NARROW_MARGIN"));
    if (getenv("AA_NARROW_DROP")) narrow_drop_db = atof(getenv("AA_NARROW_DROP"));
    if (getenv("AA_NARROW_Q")) narrow_q = atof(getenv("AA_NARROW_Q"));
    if (getenv("AA_NARROW_TOGGLE")) narrow_toggle_s = atof(getenv("AA_NARROW_TOGGLE"));   // (test: narrow <-> wide every that many s)
    if (getenv("AA_NARROW_Q_MS")) narrow_q_ms = atof(getenv("AA_NARROW_Q_MS"));
    if (getenv("AA_NARROW_FADE_FLOOR")) narrow_fade_floor = atof(getenv("AA_NARROW_FADE_FLOOR"));
    if (getenv("AA_NARROW_STRONG")) narrow_strong_db = atof(getenv("AA_NARROW_STRONG"));
    if (getenv("AA_NARROW_DMA")) narrow_dma_on = atoi(getenv("AA_NARROW_DMA")) != 0;
    if (getenv("AA_NARROW_NOFF_DMA")) narrow_noff_dma = atof(getenv("AA_NARROW_NOFF_DMA"));
    if (getenv("AA_NARROW_UP_DMA")) narrow_up_dma = atof(getenv("AA_NARROW_UP_DMA"));
    if (getenv("AA_NARROW_MARGIN_DMA")) narrow_margin_dma = atof(getenv("AA_NARROW_MARGIN_DMA"));
    sw_t0 = 0;
    if (getenv("AA_NARROW_NREF")) nref[0] = nref[1] = atof(getenv("AA_NARROW_NREF"));
    nref_cal = !getenv("AA_NREF_CAL") || atoi(getenv("AA_NREF_CAL")) != 0;
    afc_on = !getenv("AA_AFC") || atoi(getenv("AA_AFC")) != 0;
    if (getenv("AA_AFC_WIDE")) afc_wide = atof(getenv("AA_AFC_WIDE"));
    if (getenv("AA_AFC_NARROW")) afc_narrow = atof(getenv("AA_AFC_NARROW"));
    if (getenv("AA_AFC_ZONE")) afc_zone = atof(getenv("AA_AFC_ZONE"));
    if (getenv("AA_AFC_MAX")) afc_max = atoi(getenv("AA_AFC_MAX"));
    if (getenv("AA_AFC_SIDE")) afc_side_on = atoi(getenv("AA_AFC_SIDE")) != 0;
    if (getenv("AA_AFC_BELOW")) afc_below = atof(getenv("AA_AFC_BELOW"));
    if (getenv("AA_AFC_BZONE")) afc_bzone = atoi(getenv("AA_AFC_BZONE")) != 0;
    if (getenv("AA_AFC_BLANK")) afc_blank = atof(getenv("AA_AFC_BLANK"));
    if (getenv("AA_AFC_FADE_DB")) afc_fade_db = atof(getenv("AA_AFC_FADE_DB"));
    if (getenv("AA_AFC_DBHI")) afc_db_hi = atof(getenv("AA_AFC_DBHI"));
    if (getenv("AA_AFC_DBLO")) afc_db_lo = atof(getenv("AA_AFC_DBLO"));
    if (getenv("AA_AFC_NHI")) afc_n_hi = atoi(getenv("AA_AFC_NHI"));
    if (getenv("AA_AFC_NLO")) afc_n_lo = atoi(getenv("AA_AFC_NLO"));
    if (afc_db_hi >= 0 || afc_db_lo >= 0 || afc_n_hi > 0 || afc_n_lo > 0) fprintf(stderr, "aa: AFC dead band high %.3f MHz / %d ticks, low %.3f MHz / %d ticks (-1/0: the default), target wide %+.2f MHz\n", afc_db_hi, afc_n_hi, afc_db_lo, afc_n_lo, afc_wide);
    if (getenv("AA_AFC_TRAP")) afc_trap_ticks = atoi(getenv("AA_AFC_TRAP")) > 0 ? atoi(getenv("AA_AFC_TRAP")) : 1;
    place_on = getenv("AA_PLACE") ? atoi(getenv("AA_PLACE")) : 0; if (place_on < 0 || place_on > 2) place_on = 0;
    if (getenv("AA_PLACE_K")) place_k = atof(getenv("AA_PLACE_K"));
    if (getenv("AA_PLACE_TGT1")) place_tgt1 = atof(getenv("AA_PLACE_TGT1"));
    if (getenv("AA_PLACE_DB")) place_db1 = atof(getenv("AA_PLACE_DB"));
    if (getenv("AA_PLACE_LO")) place_lo = atof(getenv("AA_PLACE_LO"));
    if (getenv("AA_PLACE_HI")) place_hi = atof(getenv("AA_PLACE_HI"));
    if (getenv("AA_PLACE_TGT")) place_tgt = atof(getenv("AA_PLACE_TGT"));
    if (getenv("AA_PLACE_DBUP")) place_dbup = atof(getenv("AA_PLACE_DBUP"));
    if (getenv("AA_PLACE_DBDN")) place_dbdn = atof(getenv("AA_PLACE_DBDN"));
    if (getenv("AA_PLACE_NUP")) place_nup = atoi(getenv("AA_PLACE_NUP")) > 0 ? atoi(getenv("AA_PLACE_NUP")) : 1;
    if (getenv("AA_PLACE_NDN")) place_ndn = atoi(getenv("AA_PLACE_NDN")) > 0 ? atoi(getenv("AA_PLACE_NDN")) : 1;
    if (getenv("AA_PLACE_MAX")) place_max = atoi(getenv("AA_PLACE_MAX"));
    if (getenv("AA_PLACE_STAB")) place_stab = atof(getenv("AA_PLACE_STAB"));
    if (getenv("AA_PLACE_STEP")) place_step = atof(getenv("AA_PLACE_STEP"));
    if (getenv("AA_PLACE_REF")) place_ref = atoi(getenv("AA_PLACE_REF")) != 0;
    place_tell = getenv("AA_PLACE_TELL") ? atoi(getenv("AA_PLACE_TELL")) != 0 : place_on != 0;
    if (place_tell) fprintf(stderr, "aa: carrier placement: the fast decoder told of each direct LO move (AA_PLACE_TELL)\n");
    if (place_on == 1) fprintf(stderr, "aa: carrier placement (AA_PLACE=1): the field's mean sync tip held at %+.2f MHz (k %.2f sync depths, %.2f .. %.2f, when k > 0), dead band %.2f MHz over %d ticks, at most %d kHz (fast decoder, wide filter)\n", place_tgt1, place_k, place_lo, place_hi, place_db1, place_nup, place_max);
    if (place_on == 2) fprintf(stderr, "aa: carrier placement (AA_PLACE=2): the field's %s sync tip held at %+.2f MHz from the LO (dead band %.2f toward the LO over %d ticks, %.2f away over %d), at most %d kHz (fast decoder, wide filter)\n",
                          place_ref ? "highest" : "tracked", place_tgt, place_dbup, place_nup, place_dbdn, place_ndn, place_max);
    g1_on = !getenv("AA_G1GUARD") || atoi(getenv("AA_G1GUARD")) != 0;
    if (narrow_env >= 0 || narrow_want) fprintf(stderr, "aa: narrow filter %s (code %d, LO %d kHz from the channel, AUTO%s: narrow below %.1f dB%s, wide above %.1f dB)\n",
        narrow_env >= 0 ? (narrow_env == 1 ? "ALWAYS (AA_NARROW)" : narrow_env == 2 ? "AUTO (AA_NARROW)" : "off (AA_NARROW)") : narrow_want == 2 ? "ALWAYS" : "AUTO",
        narrow_code, narrow_lo_khz, narrow_auto_old ? " (the earlier rule)" : "", narrow_dn_db, narrow_auto_old ? "" : " or with the picture lost", narrow_up_db);
    // (sample path DMA, the wide stage's timeline: set before ardsp_new and the prewarm: ardsp reads ARDSP_DMAW once for
    // the process (dmaw_on), and ardsp_new already asks it (the comb's ring); set later, the menu's DMA start (no test
    // variables) ran without the wide stage. On mode 29, where the fallback below may land, it changes nothing: that
    // stream is decoded narrow only)
    if (sample_dma && (getenv("AA_DMA_WIDE") ? atoi(getenv("AA_DMA_WIDE")) == 1 : 1) && dma_base != 29) ardsp_run_dmaw = 1;
    else ardsp_run_dmaw = 0;   // each run its own (a CPU path run after a DMA one)
    dma_rate_on = 0;
    {   // AA_DMA_RATE (above dma_rate_write): the native period before ardsp_new and the prewarm (the filters are designed for it)
        const char *e = sample_dma && !fusion_on ? getenv("AA_DMA_RATE") : NULL;   // (the pair stream sets its own)
        if (e && *e && strcmp(e, "0") && strcmp(e, "off")) {
            const int c3 = wide_code == 3;
            const uint32_t w = !strcmp(e, "match") ? (c3 ? 0x10b100c7u : 0x4162018fu) : (uint32_t)strtoul(e, NULL, 16);
            const double tn = (c3 ? 16.0 : 8.0) * (1.0 + (double)w / 536870912.0);
            if (dma_base == 29 || (dma_base == 53 && !dma_grid) || (wide_code != 3 && wide_code != 4) || !(tn > 15.0 && tn < 40.0) || (getenv("AA_DMA_WIDE") && atoi(getenv("AA_DMA_WIDE")) != 1))
                fprintf(stderr, "aa: AA_DMA_RATE=%s not taken (stream mode %d, code %d: wide modes 37 / 41 / 43, code 3 or 4 only; 53 on the grid: AA_DMA_MODE=55)\n", e, dma_base, wide_code);
            else {
                dma_rate_w = w; dma_rate_on = 1; narrow_env = 0; ardsp_set_dma_native(tn);
                fprintf(stderr, "aa: DMA native rate %.4f MS/s (BB+0x20c 0x%08x, code %d: native period %.4f cycles); narrow filter off\n", 400.0 / tn, w, wide_code, tn);
            }
        }
    }
    dsp = ardsp_new(FS_OUT, aa_eng_field, sink.line ? eng_line_cl : NULL, sink.user); byp_quiet_until = 0;
    if (!dsp) return start_failed();
    fast_dec = 0; fast_byp = 0; fast_byp_want = 0; fast_audio = !(getenv("AA_FAST_AUDIO") && !atoi(getenv("AA_FAST_AUDIO")));
    const char *dec = getenv("AA_DECODER"); const int classic = dec && (!strcmp(dec, "classic") || !strcmp(dec, "ardsp"));
    if (sample_dma && classic) fprintf(stderr, "aa: decoder: classic (ardsp; AA_DECODER=%s)\n", dec);
    if (sample_dma && !classic) {
        // (the pair stream: core 1 - core 0 takes the USB interrupts, and with the decoder there frames stalled for 2.5 ms
        // (bench) and up to 57 ms live; on core 1, with the rows on 2 (aa_fast), none over 0.7 ms and no drops after the
        // start, 2026-12-15. Mode 59: core 0 as before.)
        const int core = getenv("AA_FAST_CORE") ? atoi(getenv("AA_FAST_CORE")) : fusion_on ? 1 : 0, prio = getenv("AA_FAST_PRIO") ? atoi(getenv("AA_FAST_PRIO")) : 9;
        aa_fast_want_thread(fusion_on);                               // (the pair stream: 39 MB/s to read - the reader only queues, the decoder has a core of its own)
        if (!aa_fast_start(aa_eng_field, (aa_fast_line_fn)sink.line, sink.user, pin, core, rt_prio, prio)) fast_dec = 1;
        if (fast_dec) { extern double ardsp_rdiv_off; extern unsigned long ardsp_rdiv_offn; extern int ardsp_rdiv_offj; ardsp_rdiv_off = 0; ardsp_rdiv_offn = 1000; ardsp_rdiv_offj = 0; }   // (its line timing is on the radio's clock already)
        fprintf(stderr, "aa: decoder: %s\n", fast_dec ? "FAST (aaf: mode 59 frames, decoded as they are read)" : "classic (ardsp: the fast one is not in this build or did not start)");
    }
    if (fusion_on) {                                                  // (the pair stream's frames to the fast decoder: fusion_to_fast)
        if (fast_dec) { aa_fusion_set_hook(fusion_to_fast, NULL); fprintf(stderr, "aa: pair stream: decoded by the fast decoder (aaf: AAP1, two antennas combined)\n"); }
        else if (!getenv("AA_FIELD_WD") || atof(getenv("AA_FIELD_WD")) > 0) fprintf(stderr, "aa: pair stream: no fast decoder - no fields come; set AA_FIELD_WD=0 too\n");
    }
    audio_route();                                                  // (sound set before the start: the decoder that makes it)
    if (weak_want) ardsp_set_weak_assist(dsp, 1);                    // (reception options set before the start: kept)
    if (hold_want) ardsp_set_fade_hold(dsp, hold_want);
    ardsp_set_weak_decoder(dsp, ws_rlev, ws_cr, ws_lowsync); ardsp_set_narrow_colour(dsp, ncol_want);
    if (getenv("AA_DIVERSITY")) div_want = atoi(getenv("AA_DIVERSITY"));   // (test switch: 0 / 1 / 2, as aa_set_diversity)
    if (sample_dma) {
        ardsp_dma_prewarm(dsp);                                      // (the wide stage's filters, before any frame comes)
        if (dma_rate_on) {                                             // (AA_DMA_RATE: the radio's own word, read before the stream request writes ours)
            uint32_t v = 0; if (!peek_word(0x20c, &v) && v) dma_rate_old = v;
            fprintf(stderr, "aa: DMA native rate: BB+0x20c was 0x%08x\n", v);
        }
        if (!fusion_on && (dma_rate_on || getenv("AA_DMA_TAPS"))) dma_taps_init();   // (AA_DMA_TAPS: the radio's own words, before ours)
        int r = stream(1);
        if (!r) r = dma_probe();
        if (r && fusion_on) {                                          // (the pair stream not started: mode 59, as without the setting)
            fprintf(stderr, "aa: sample path DMA: the pair stream (AA_FUSION_STREAM) did not start (%d): STREAM mode 59 instead\n", r);
            stream(0); fusion_on = 0; aa_fusion_set_hook(NULL, NULL);
            dma_base = dma_mode = 53; dma_grid = 59; dma_try59 = 1; dma_fixed = 0; dma_chain = 0;
            r = stream(1);
            if (!r) r = dma_probe();
        }
        if (r && dma_try59) {                                          // (an image without the diversity mode: mode 43, as before)
            fprintf(stderr, "aa: sample path DMA: STREAM mode 59 (antenna diversity) -> %d (not in this radio image): mode 43\n", r);
            dma_base = dma_mode = 43; dma_grid = 0; dma_chain = 0;
            r = stream(1);
            if (!r) r = dma_probe();
        }
        if (r && dma_base != 29 && !dma_fixed) {                     // (the older DMA-stream image: mode 29, narrow only)
            fprintf(stderr, "aa: sample path DMA: STREAM mode %d -> %d (not in this radio image): mode 29\n", dma_base, r);
            dma_base = dma_mode = 29; dma_chain = ant_want == 2;
            r = stream(1);
            if (!r) r = dma_probe();
        }
        if (!r && getenv("AA_DMA_FAILTEST")) { fprintf(stderr, "aa: sample path DMA: AA_DMA_FAILTEST: taken as refused (test)\n"); r = -1; }
        fprintf(stderr, "aa: sample path DMA (STREAM mode %d, %s %s) -> %d%s\n", dma_mode_shown(), dma_base == 53 ? "antenna" : "chain", dma_ant_shown(), r,
                r ? ": this radio image has no DMA stream (the DMA-stream variant is needed); sample path CPU" : "");
        if (r) { sample_dma = 0; stream(0); if (!getenv("AA_WAKE")) wake_on_work = 0; }   // (an image without it: the CPU path, as always)
        else streaming = 1;
        if (!r && dma_rate_on) dma_rate_write(dma_rate_w, 1);           // (AA_DMA_RATE: the ratio word, read back)
        // (the wide filter: on the 16-bit modes by default, on the timeline; on mode 29 narrow only, as before)
        dma_wide_ok = getenv("AA_DMA_WIDE") ? atoi(getenv("AA_DMA_WIDE")) == 1 : dma_base != 29;
        if (!r) fprintf(stderr, "aa: sample path DMA: receive filter %s; antenna %s\n",
                        grid_wide_only() ? "wide (mode 59: the Narrow filter setting is the host's tracking filter on the wide stream)" : dma_wide_ok ? "as the Narrow filter setting (wide on the timeline)" : "NARROW (code 3) whatever the Narrow filter setting",
                        dma_base == 29 ? "A / B / AUTO (per field) on the 32-bit stream" : dma_base == 53 ? "both chains in this stream: AUTO = the radio picks per unit, A / B = patterns 4 / 5" : "A in this stream; B held = mode 29 with the narrow filter; AUTO = A");
    }
    // (the endless step: mode 59 with the tap swap, on the sweep step; the pair stream, mode 61, too: without it the step
    // restarts every 16.6 - 16.9 ms, a hole in both antennas each time (coordinator, p7 records 2026-12-16). Mode 61
    // reads antenna A at e78 (BB+0x014 byte 1, es_bytea 1) and B at e74 (byte 0) without the swap: the same gain map.
    // AA_ESTEP=0: the ordinary step)
    es_want = sample_dma && sweep_ok && ((dma_base == 53 && dma_grid == 59 && d53_swap()) || fusion_on) && (getenv("AA_ESTEP") ? atoi(getenv("AA_ESTEP")) != 0 : 1);
    es_bytea = getenv("AA_ES_GMAP") ? atoi(getenv("AA_ES_GMAP")) != 0 : 1;
    if (getenv("AA_ES_LINE")) es_line = atof(getenv("AA_ES_LINE"));
    es_lo_on = getenv("AA_ES_LODIRECT") ? atoi(getenv("AA_ES_LODIRECT")) != 0 : 1;   // (0: an AFC move is a held restart, as before)
    if (getenv("AA_ES_LOSPAN")) es_lo_span = atoi(getenv("AA_ES_LOSPAN"));
    pg_mode = getenv("AA_PG") ? atoi(getenv("AA_PG")) : 0; if (getenv("AA_PG_FLOOR")) pg_floor = atof(getenv("AA_PG_FLOOR")); if (getenv("AA_PG_MAX")) pg_max = atoi(getenv("AA_PG_MAX"));
    { const double bd = getenv("AA_PG_BAND") ? atof(getenv("AA_PG_BAND")) : 2.0; pg_band = pow(10.0, (bd < 0.5 ? 0.5 : bd > 8 ? 8 : bd) / 20.0); }
    if (!sample_dma) {
        if (stream(1)) { fprintf(stderr, "aa: stream start failed\n"); return start_failed(); }
        streaming = 1;
    }
    // (sample path DMA: 40 blocks may wait (9.8 ms), 22 more than the other paths: at 16 MHz the queue stood at ~9 and
    // bursts past 17 dropped ~15 blocks a second although no core was full; 26 dropped none in 2 minutes at 35 dB. On a
    // weak signal (11 dB) the bursts are longer (all four cores busy; the plan, real-time, takes ~80 % of core 1 from
    // the worker there, and the tracker takes the blocks in order), and a drop costs work after it (a gap in the timeline,
    // a hole to fill): with 26, live, 2.9 drops a second at 11 dB and at 7 dB a runaway (300 -> 970 a second within a
    // minute); with 40, 0.2 a second and a steady ~100. The standing queue does not change (median 9 -> 11 at 11 dB); a burst may now
    // wait 14 blocks (3.4 ms) longer before a drop. AA_QN=2 .. 40)
    // (the one-channel grid, modes 57 / 59: a frame of two chain-B units is half a frame of chain-A units (2016 reads, 136 us),
    // so 40 blocks are half the time; 80 there, and 16 at the plan queue. AA_QN up to 96)
    { const char *e = getenv("AA_QN"); const int v = !sample_dma ? 18 : e ? atoi(e) : dma_grid == 57 || dma_grid == 59 ? 80 : 40; qn = v < 2 ? 2 : v > QN ? QN : v; }
    // (the plan in its own thread: the timeline modes, or AA_DMA_PLANTHREAD=1 / 0)
    // (the one-channel grid at code 4's own rate, modes 57 / 59: its timeline is made in the reader's thread with the
    // evidence and the plan only writes it out, ~100 us a frame on the box; in a thread of its own the plan cost 27 points
    // of a core more than in the reader's, in the thread changes on core 1 (3200 wake-ups a second) and the frame's 8 KB
    // moved from core to core (cpu, 2026-12-06 p3: 366 -> 339 % of 400 with the counters on). There the plan runs in the
    // reader's thread (plan_inline), the workers on cores 1 and 2. AA_DMA_PLANTHREAD=1: the plan thread as before;
    // =0: the plan in the reader without the evidence apart (the old AA_DMA_PLANTHREAD=0))
    plan_inline = sample_dma && !getenv("AA_DMA_PLANTHREAD") && (dma_grid == 57 || dma_grid == 59) && cfg.bwcode == 4 && !dma_rate_on;
    plan_thread = sample_dma && !plan_inline && !fusion_on && (getenv("AA_DMA_PLANTHREAD") ? atoi(getenv("AA_DMA_PLANTHREAD")) != 0 : dma_base != 29);
    { const char *e = getenv("AA_DMA_WARM_MS"); const double ms = e ? atof(e) : 300; warm_frames = sample_dma && (plan_thread || plan_inline) && ms > 0 ? (uint64_t)(ms * 1000.0 / 245.6) : 0; }
    if (plan_thread) {
        if (!pq) { pq = calloc(PQN, sizeof *pq); for (int i = 0; pq && i < PQN; i++) if (!(pq[i].ev = ardsp_dmaev_new())) { free(pq); pq = NULL; } }
        pq_head = pq_tail = 0;
        { const char *e = getenv("AA_DMA_PQN"); const int v = e ? atoi(e) : dma_grid == 57 || dma_grid == 59 ? 16 : 8; pqn = v < 1 ? 1 : v > PQN ? PQN : v; }
        if (!pq || start_thread(&th_plan, &have_plan, planner, NULL)) return start_failed();
    }
    // (the pair stream with the fast decoder: the reader on core 0, where the USB interrupt wakes it anyway and it is
    // light; core 3 is the pipeline's second stage's alone - on core 0 the interrupts stalled it for 2.5 ms, 399b11c)
    reader_core = getenv("AA_READER_CORE") ? atoi(getenv("AA_READER_CORE")) : fusion_on && fast_dec ? 0 : 3;
    if (!fast_dec && ardsp_reserve(n_workers + 1)) { fprintf(stderr, "aa: decoder: no memory for the threads' work arrays\n"); return start_failed(); }
    if (start_thread(&th_reader, &have_reader, reader, NULL)) return start_failed();
    for (int i = 0; i < n_workers; i++) if (start_thread(&th_worker[i], &have_worker[i], worker, (void *)(intptr_t)i)) return start_failed();
    if (start_thread(&th_agc, &have_agc, agc, NULL)) return start_failed();
    if (sweep_ok && sweep_lock && start_thread(&th_sweep, &have_sweep_th, sweepctl, NULL)) return start_failed();
    if (!sample_dma && stream_mode == 27 && !getenv("AA_NOLSYNC") && start_thread(&th_lsync, &have_lsync_th, lsyncctl, NULL)) return start_failed();
    if (sample_dma && !fusion_on && start_thread(&th_dmadiv, &have_dmadiv, dmadiv, NULL)) return start_failed();
    if (sample_dma && fusion_on && start_thread(&th_fusion, &have_fusion, fusionctl, NULL)) return start_failed();
    if (start_thread(&th_scan, &have_scan, scanthread, NULL)) return start_failed();
    if (start_thread(&th_track, &have_track, tracker, NULL)) return start_failed();
    return 0;
}

static void join(pthread_t t, int *have) { if (*have) { pthread_join(t, NULL); *have = 0; } }
void aa_stop(void) {
    running = 0;
    join(th_track, &have_track);
    join(th_fusion, &have_fusion);                                // (before the stream stops: its renewals end first)
    if (connected && es_on) es_leave("stop");                     // (the radio as a fresh start has it)
    es_want = 0;
    if (streaming) { stream(0); streaming = 0; }
    else if (fusion_on) fusion_stop();                            // (the pair stream asked for but not streaming: undone all the same)
    fusion_on = 0;
    if (sample_dma && (d53_ds() >> 28 & 1u)) { const uint32_t t[3] = {0x208, 0, 4}; const int r = poke(1, 1, t, NULL); fprintf(stderr, "aa: tap swap off (BB+0x208 bit 2 <- 0) -> %d\n", r); }   // (AA_D53_GST bit 2)
    if (dma_rate_on) { dma_rate_write(dma_rate_old, 1); dma_rate_on = 0; ardsp_set_dma_native(0); }   // (AA_DMA_RATE: the radio's own ratio back)
    if (dma_ntaps && dma_taps_have_old) { dma_taps_write(1); fprintf(stderr, "aa: AA_DMA_TAPS: the radio's own %d words back\n", dma_ntaps); dma_ntaps = 0; }
    join(th_reader, &have_reader); for (int i = 0; i < 4; i++) join(th_worker[i], &have_worker[i]);
    join(th_agc, &have_agc); join(th_scan, &have_scan); join(th_sweep, &have_sweep_th); join(th_lsync, &have_lsync_th); join(th_dmadiv, &have_dmadiv); join(th_plan, &have_plan);
    // (no engine thread from here on)
    if (rec_f) { fclose(rec_f); rec_f = NULL; }                 // a raw recording cut short stays as AA_HOOK "rec.tmp"
    pthread_mutex_lock(&diag_m);                                // a diagnostic capture still running is cancelled
    if (diag_state == 1) { __atomic_store_n(&diag_state, 0, __ATOMIC_RELEASE); free(diag_buf); diag_buf = NULL; diag_cap = diag_len = 0; }
    pthread_mutex_unlock(&diag_m);                              // (aa_diag_poll: -1); a complete one stays until aa_diag_release
    scan.active = 0;
    if (sfd >= 0) { close(sfd); sfd = -1; }                     // the sample socket (else arlink.ko stays in use)
    if (connected) { bb_host_disconnect(g_host); g_host = NULL; connected = 0; }
    if (fast_dec) { fast_dec = 0; aa_fast_stop(); }
    if (dsp) { ardsp_free(dsp); dsp = NULL; }                   // (made again by the next aa_start)
    if (pmqos_fd >= 0) { close(pmqos_fd); pmqos_fd = -1; }      // (the request ends with the descriptor)
    // what this run told the demodulator (ardsp.h), so that the next run decides afresh
    ardsp_run_sweep = ardsp_run_debug = ardsp_run_dmaw = 0;
}
int  aa_running(void) { return running; }
void aa_set_cpu_capped(int pct) { __atomic_store_n(&cpu_cap_pct, pct < 0 ? 0 : pct, __ATOMIC_RELAXED); }
int  aa_radio_temp_c(void) { const int v = rtemp_dc; return v <= -10000 ? -1000 : (v + (v >= 0 ? 5 : -5)) / 10; }
int  aa_debug_hooks(void) { return debug_hooks; }
void aa_request_stop(void) { running = 0; }

int  aa_tune(int khz) { rxl_options_changed(); return rx_tune(khz); }
int  aa_tuned_khz(void) { return cur_khz; }
void aa_set_narrow(int mode) { narrow_want = mode < 0 ? 0 : mode > 2 ? 2 : mode; rxl_options_changed(); }
void aa_set_lo_offset(int khz) {
    // (AA_LO_OFF in the environment holds for the run, as the other test switches over the menu: the application applies
    // its Fine tune setting after aa_start, and that had put -3000 back over AA_LO_OFF=-2250 on bench p11)
    if (getenv("AA_LO_OFF")) { if (khz != lo_off_khz) fprintf(stderr, "aa: Fine tune %d kHz asked; AA_LO_OFF=%s holds for this run\n", khz, getenv("AA_LO_OFF")); return; }
    if (khz != lo_off_khz) { lo_off_khz = khz; rx_tune(cur_khz); }
}
void aa_set_gain(int gain) { fixed_gain = gain; if (scan.active) scan.old_gain = gain; }
// "if (dsp)" on the sharpness, detail and chroma gate setters too, as the ones below have it
void aa_set_sharpness(int level) { if (dsp) ardsp_set_sharpness(dsp, level); aa_fast_set_sharpness(level); }
void aa_set_dma_detail(int mode) { if (dsp) ardsp_set_dma_detail(dsp, mode); aa_fast_set_detail(mode); }
// Sound (aa_engine.h): the demodulator's own switch (engine/dma_audio.inc); held across runs
void aa_set_audio(int khz) { ardsp_audio_set(khz < 0 ? 0 : khz); audio_route(); }
int  aa_audio_khz(void) { return ardsp_audio_khz(); }
int  aa_audio_read(int16_t *mono, int max) { return ardsp_audio_read(mono, max); }
void aa_audio_trim(double ppm) { ardsp_audio_trim(ppm); }
void aa_audio_info(aa_audio_info_t *ai) { ardsp_audio_stat_t as; ardsp_audio_stat(&as); ai->khz = as.khz; ai->playing = as.open; ai->spread = as.cv; ai->dev_khz = as.dev_khz; ai->off_khz = as.off_khz; ai->samples = as.samples; }
void aa_set_dma_chroma_gate(int lo, int hi) { if (dsp) ardsp_set_dma_chroma_gate(dsp, lo, hi); aa_fast_set_chroma_gate(lo, hi); }
void aa_set_dma_chroma_gates(int lo, int hi, int slo, int shi) { if (dsp) ardsp_set_dma_chroma_gates(dsp, lo, hi, slo, shi); aa_fast_set_chroma_gates(lo, hi, slo, shi); }
// (the setters below do nothing while the engine is stopped: the demodulator they set is made by aa_start; the
// application sets them after it, and not while aa_stop runs)
void aa_set_noise_reduction(int on) { if (dsp) ardsp_set_noise_reduction(dsp, on); aa_fast_set_noise_reduction(on); }
void aa_set_colour(int on) { if (dsp) ardsp_set_colour(dsp, on); aa_fast_set_colour(on); }
// (levelfix - PICTURE > Level colour fix - is the fast decoder's only, ON by default since 2026-12-20: the classic
// decoder keeps its own NTSC level table OFF as it was by default before, ARDSP_CLUT=1 still turns it on)
void aa_set_picture(const aa_picture_t *p) {
    const ardsp_picture_t q = {p->mode, p->setup, p->brightness, p->contrast, p->saturation, p->hue, p->gamma, p->highlights,
                               p->white, p->temp, p->tint, p->levelfix};
    ardsp_picture_t qc = q; qc.levelfix = 0;
    if (dsp) ardsp_set_picture(dsp, &qc);
    aa_fast_set_picture(&q);
}
void aa_colour_info(aa_colour_info_t *ci) {
    ardsp_colour_t c; memset(&c, 0, sizeof c);
    if (dsp) ardsp_colour_info(dsp, &c);
    ci->sc_hz = c.sc_hz; ci->chroma_gain = c.chroma_gain; ci->setup_ire = c.setup_ire; ci->burst_locked = c.locked;
    if (fast_live()) { aa_fast_info_t fi; aa_fast_info(&fi); ci->sc_hz = fi.sc_hz; ci->burst_locked = fi.colour; }   // (the fast decoder's own burst)
}
void aa_set_no_signal(int mode) { if (dsp) ardsp_set_nosignal(dsp, mode); aa_fast_set_nosignal(mode); }
void aa_set_standard(int mode) { if (dsp) ardsp_set_standard(dsp, mode); aa_fast_set_standard(mode); }
void aa_set_antenna(int mode) { ant_want = mode >= 0 && mode <= 2 ? mode : 0; rxl_options_changed(); }
void aa_set_diversity(int scheme) { div_want = scheme >= 0 && scheme <= 2 ? scheme : 0; rxl_options_changed(); }
int  aa_can_diversity_scheme(void) { return fw_level >= 2 && have_lsync_th; }
int  aa_fusion_active(void) { return fusion_on && sample_dma; }
void aa_set_weak_assist(int mode) { weak_want = mode != 0; if (dsp) ardsp_set_weak_assist(dsp, weak_want); aa_fast_set_weak_assist(weak_want); rxl_options_changed(); }
void aa_set_fade_hold(int ms) { hold_want = ms; if (dsp) ardsp_set_fade_hold(dsp, ms); aa_fast_set_fade_hold(ms); rxl_options_changed(); }
void aa_set_dma_track(int mode) { dma_trk_force = mode; if (mode >= 0) ardsp_set_dma_track(mode); }   // (a test's or the cmd hook's choice holds; -1: back to the Narrow filter setting, rx_tick)
void aa_set_weak_decoder(int rlev, int cr, int lowsync) {
    if (rlev >= 0) ws_rlev = rlev != 0;
    if (cr >= 0) ws_cr = cr != 0;
    if (lowsync >= 0) ws_lowsync = lowsync != 0;
    if (dsp) ardsp_set_weak_decoder(dsp, ws_rlev, ws_cr, ws_lowsync);
    aa_fast_set_click_repair(ws_cr);
    rxl_options_changed();
}
void aa_set_afc_target(double wide_mhz, double narrow_mhz) { if (wide_mhz != 0) afc_wide = wide_mhz; if (narrow_mhz != 0) afc_narrow = narrow_mhz; }   // (below the LO too: 0 keeps)
void aa_set_narrow_colour(int on) { ncol_want = on != 0; if (dsp) ardsp_set_narrow_colour(dsp, ncol_want); rxl_options_changed(); }
// (sample path DMA: the dmadiv thread holds the chain asked for, on the 32-bit stream (mode 29) by itself)
int  aa_can_force_antenna(void) { return (fw_level >= 1 && have_lsync_th) || (sample_dma && have_dmadiv && !dma_b_fail) || (fusion_on && have_fusion); }
// A 43 run, from the dmadiv thread (see dma_base): antenna B held = the narrow filter first (rx_tick takes it at the next
// sweep hole; the narrow layer decodes mode 43 at code 3), then the stream as mode 29 on chain B; back to A (or AUTO) =
// mode 43 first, then the filter the Narrow filter setting asks for. 0.5 s at least between two changes. AUTO stays on A.
static void dmadiv_held(double *t_sw) {
    static double t_nb;
    const int want = ant_want == 2 && !dma_b_fail; const double now = now_s();
    if (want == dma_chain) { if (!want && dma_b_narrow) { dma_b_narrow = 0; rxl_options_changed(); } return; }
    if (now - *t_sw < 0.5 || !dsp) return;
    if (want) {
        if (!dma_b_narrow) { dma_b_narrow = 1; t_nb = now; return; }
        if ((!rx_narrow || eng_rxfilter_pending()) && now - t_nb < 1.0) return;   // (the narrow filter taken first)
        const int r = dma_request(1);
        fprintf(stderr, "aa: antenna B: DMA STREAM mode 29 chain B with the narrow filter -> %d%s\n", r, r ? " (refused: antenna A only on this image)" : "");
        if (r) { dma_b_fail = 1; dma_b_narrow = 0; }
    } else {
        const int r = dma_request(0);
        fprintf(stderr, "aa: antenna %s: DMA STREAM mode %d chain A -> %d\n", ant_want == 1 ? "A" : "AUTO (A on this stream)", dma_base, r);
        if (!r) dma_b_narrow = 0;
    }
    *t_sw = now_s(); rxl_options_changed();
}
const uint8_t *aa_field_chroma(void) { return fast_dec && aa_fast_here() ? aa_fast_chroma() : dsp ? ardsp_field_chroma(dsp) : NULL; }
void aa_pin(int core) { pin(core); }
void aa_rt_prio(int prio) { rt_prio(prio); }

static void dsp_stats(ardsp_stats_t *st) { if (dsp) eng_stats(st); else memset(st, 0, sizeof *st); }   // (zeros while stopped)
static void eng_stats(ardsp_stats_t *st) { if (fast_live()) aa_fast_stats(st); else ardsp_stats(dsp, st); }
static int eng_line_timing(double *t, double *per, int *field_line, int *pal) { return fast_live() ? aa_fast_line_timing(t, per, field_line, pal) : ardsp_line_timing(dsp, t, per, field_line, pal); }
static int eng_hole(float *field_line, int *valid, int *pal, double *pos) { return fast_live() ? aa_fast_hole(field_line, valid, pal, pos) : ardsp_hole(dsp, field_line, valid, pal, pos); }
static int eng_rxfilter_pending(void) { return fast_live() ? 0 : ardsp_rxfilter_pending(dsp); }
static int64_t eng_head(void) { return fast_live() ? aa_fast_head() : ardsp_ring_head(dsp); }
// ---- reception log (aa_rxlog.c) ----------------------------------------------------------------------------
#ifdef AA_VERSION
#define AA_VER_ AA_VERSION
#else
#define AA_VER_ "?"
#endif
static volatile uint64_t rxlog_disp_drop, rxlog_disp_rep;
static void aa_eng_field(void *u, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t no) {
    if (__atomic_load_n(&byp_quiet_until, __ATOMIC_RELAXED) && !aa_fast_here()) {   // (the classic after the hand-over: nothing shown before its lock)
        ardsp_stats_t st; ardsp_stats(dsp, &st);
        if (st.locked || mono_ns() > byp_quiet_until) __atomic_store_n(&byp_quiet_until, 0, __ATOMIC_RELAXED); else return;
    }
    last_field_ns = mono_ns();                                       // (aa_get_status: fields still coming)
    if (rxl_active()) {
        ardsp_stats_t st; eng_stats(&st);
        aa_rxlog_snap_t s_ = {.field = no, .frames = r_frames, .lost = r_lost, .dropped = r_dropped, .lines = r_lines, .linesb = r_linesb,
                              .held = st.held_frames, .hs_lines = st.lines, .hs_sync = st.hsyncs, .coasted = st.coasted, .hlost = st.hlost,
                              .disp_drop = rxlog_disp_drop, .disp_rep = rxlog_disp_rep, .locked = picture_flag(&st), .pal = pal,
                              .gain = cur_gain, .weak = st.weak_active, .cn_db = (float)st.cn_db, .amp = (float)st.amp,
                              .sync_mhz = (float)st.sync_mhz, .afc_khz = afc_khz,
                              .held_rows = st.held_rows, .miss_run = st.miss_run, .miss_run_line = st.miss_run_line};
        rxl_field(&s_);
    }
    if (sink.field) sink.field(u, luma, lines, pal, line_us, parity, no);
}
static char rxlog_note[256];
// (what the status lines call the stream: the grid's mode number (the engine runs 55 / 57 / 59 as mode 53), and on mode
// 53 and the grid the antenna setting, not the tap in the request (always tap A there: the radio picks))
static int dma_mode_shown(void) { return dma_mode == 53 && dma_grid ? dma_grid : dma_mode; }
static const char *dma_ant_shown(void) { return dma_base == 53 ? (ant_want == 1 ? "A" : ant_want == 2 ? "B" : "AUTO") : dma_chain ? "B" : "A"; }
static void rxlog_opts(char *b, size_t n) {
    const int nm = narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
    char sp[96] = "STANDARD";                                          // (DMA: the stream mode and the chain read)
    if (sample_dma && dma_base == 53) snprintf(sp, sizeof sp, "DMA (stream mode %d, antenna %s)", dma_mode_shown(), ant_want == 0 ? "AUTO = the radio's choice per unit" : ant_want == 1 ? "A (pattern 4)" : "B (pattern 5)");
    else if (sample_dma) snprintf(sp, sizeof sp, "DMA (stream mode %d, chain %c%s)", dma_mode, dma_chain ? 'B' : 'A',
                             dma_base == 53 ? "" : dma_base != 29 ? (dma_chain ? ", narrow filter" : ant_want == 0 ? ", AUTO = A on this stream" : "") : "");
    snprintf(b, n, "diversity %s, antenna %s, weak signal assist %s, fade hold %d ms, narrow filter %s, narrow colour %s, robust levels %s, click repair %s, low-signal sync %s, sample path %s, bandwidth code %d, radio image level %d, tuned %d kHz, LO %+d kHz, gain %s%s%s",
             div_want == 2 ? "PER LINE" : div_want == 1 ? "LAST-LINE PROBE" : "FRAME", ant_want == 1 ? "A" : ant_want == 2 ? "B" : "AUTO",
             weak_want ? "AUTO" : "OFF", hold_want, nm == 2 ? "ALWAYS" : nm == 1 ? "AUTO" : "OFF", ncol_want ? "ON" : "OFF", ws_rlev ? "AUTO" : "OFF",
             ws_cr ? "AUTO" : "OFF", ws_lowsync ? "ALWAYS" : "NARROW ONLY", sp, cfg.bwcode, fw_level, cur_khz, lo_off_khz,
             fixed_gain < 0 ? "auto" : "fixed", rxlog_note[0] ? ", " : "", rxlog_note);
}
int  aa_rxlog_start(const char *path, const char *note) { snprintf(rxlog_note, sizeof rxlog_note, "%s", note ? note : ""); return rxl_start2(path, NULL, AA_VER_, rxlog_opts, 1); }   // (with the fast decoder's three columns: they read -1 / 0 under the classic)
void aa_rxlog_stop(void) { rxl_stop(); }
int  aa_rxlog_active(void) { return rxl_active(); }
void aa_rxlog_display(uint64_t dropped, uint64_t repeated) { rxlog_disp_drop = dropped; rxlog_disp_rep = repeated; }

void aa_get_status(aa_status_t *o) {
    ardsp_stats_t st; dsp_stats(&st);
    memset(o, 0, sizeof *o);
    // (no field for 0.5 s: whatever the decoder's last figures say, there is no picture: a stalled stream or a stuck
    // thread must not leave the lock flag up over a frozen screen)
    const int64_t lf = last_field_ns, now = mono_ns();
    o->stalled = running && ((lf && now - lf > 500000000) || stall_fresh);
    o->stalls = n_stalls;
    o->locked = picture_flag(&st) && !o->stalled; o->pal = st.pal; o->antenna = last_ant; o->cn_db = st.cn_db;
    if (o->stalled) o->cn_db = 0;                     // (no samples: no signal figure; the last one would show "SIGNAL 27 dB" under NO SIGNAL)
    o->amplitude = st.amp; o->clip_pct = st.clip_pct; o->gain = cur_gain;
    o->frames = r_frames; o->frames_lost = r_lost; o->blocks_dropped = r_dropped; o->lock_losses = st.hlost; o->fields = st.fields;
    o->narrow = rx_narrow; o->afc_khz = afc_khz; o->sample_path = sample_dma;
    o->dma_mode = sample_dma ? dma_mode : 0; o->auto_is_a = sample_dma && dma_base != 29 && dma_base != 53; o->b_narrow = sample_dma && dma_base != 29 && dma_base != 53 && !dma_b_fail;
    o->weak_active = st.weak_active; o->held_frames = st.held_frames; o->lines_b_pct = r_lines ? 100.0 * (double)r_linesb / (double)r_lines : 0;
}

// ---- diagnostic capture (see the reader) ----------------------------------------------------------------------
int aa_diag_start(int frames) {
    if (frames < 1 || frames > 40000 || __atomic_load_n(&diag_state, __ATOMIC_ACQUIRE) != 0) return -1;
    const size_t cap = (size_t)frames * (sample_dma ? DIAG_DMA_REC : 32 + 32 * 253);   // (a frame: at most 253 stream lines, DMA 4096 reads)
    uint8_t *b = malloc(cap);
    if (!b) return -1;
    memset(b, 0, cap);                                               // every page touched here, not in the reader
    pthread_mutex_lock(&diag_m);
    diag_buf = b; diag_cap = cap; diag_len = 0; diag_left = frames; diag_t0 = now_s(); diag_t1 = 0;
    __atomic_store_n(&diag_state, 1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&diag_m);
    return 0;
}
int aa_diag_poll(const uint8_t **buf, size_t *len) {
    const int s = __atomic_load_n(&diag_state, __ATOMIC_ACQUIRE);
    if (s == 0) return -1;
    if (s == 1) return 0;
    if (buf) *buf = diag_buf;
    if (len) *len = diag_len;
    return 1;
}
void aa_diag_release(void) {
    pthread_mutex_lock(&diag_m);
    __atomic_store_n(&diag_state, 0, __ATOMIC_RELEASE);
    free(diag_buf); diag_buf = NULL; diag_cap = diag_len = 0;
    pthread_mutex_unlock(&diag_m);
}
// The engine's state as text, for a bug report: what the demodulator measured (levels, line period, standard, lock),
// the radio side (mode, gain, amplitude, C/N, chain), the line-synchronous parameters as sent, the counters, and the
// ARDSP_* / AA_* variables in the environment. One "key: values" line per subject.
extern char **environ;
int aa_diag_info(char *b, size_t n) {
    ardsp_stats_t st; dsp_stats(&st);
    double lt = 0, lper = 0; int lfl = -1, lpal = 0; const int ltn = dsp ? eng_line_timing(&lt, &lper, &lfl, &lpal) : 0;
    float hfl = 0; int hval = 0, hpal = 0; double hpos = 0; const int holes = dsp ? eng_hole(&hfl, &hval, &hpal, &hpos) : 0;
    const int lat = getenv("AA_LSYNC_LAT") ? atoi(getenv("AA_LSYNC_LAT")) : 697, latoff = getenv("AA_LSYNC_OFF") ? atoi(getenv("AA_LSYNC_OFF")) : 30;
    const double at_us = getenv("AA_LSYNC_AT") ? atof(getenv("AA_LSYNC_AT")) : 2.2;
    const int nlines = getenv("AA_LSYNC_N") ? atoi(getenv("AA_LSYNC_N")) : 6;
    size_t o = 0;
#define DI(...) do { if (o < n) { const int k_ = snprintf(b + o, n - o, __VA_ARGS__); if (k_ > 0) o += (size_t)k_; } } while (0)
    DI("time: %.3f s since the engine's clock start (capture %.3f .. %.3f)\n", now_s(), diag_t0, diag_t1);
    if (sample_dma) DI("sample path DMA: stream mode %d (run's %d), chain %c, wide filter allowed %d, B with the narrow filter %d, B refused %d; the capture's stream: AADR records (rxfile replays them); the 'radio:' line's stream mode and the 'level:' line's chain B share are the standard path's (not this stream's)\n",
                       dma_mode, dma_base, dma_chain ? 'B' : 'A', dma_wide_ok, dma_b_narrow, dma_b_fail);
    DI("radio: stream mode %d, image feature level %d, sweep receive %d (step %d ticks, holes %d, last at field line %.2f valid %d), workers %d\n",
       stream_mode, fw_level, sweep_ok, sweep_cur, holes, hfl, hval, n_workers);
    DI("tuning: %d kHz, LO offset %d kHz\n", cur_khz, lo_off_khz);
    DI("level: gain %d (fixed %d), amplitude %.1f, clip %.2f %%, C/N %.1f dB, last chain %s, chain B share %.1f %% of %llu stream lines (frames starting on B %.1f %% of %llu), antenna mode %d\n",
       cur_gain, fixed_gain, st.amp, st.clip_pct, st.cn_db, last_ant ? "B" : "A", r_lines ? 100.0 * (double)r_linesb / (double)r_lines : 0.0,
       (unsigned long long)r_lines, r_frames ? 100.0 * (double)r_antb / (double)r_frames : 0.0, (unsigned long long)r_frames, ant_want);
    DI("lock: locked %d, solid %d, levels found %d, standard %s, line %.4f us, last field %d lines, hsync %.2f %% of %llu lines, coasted %llu, broad %llu\n",
       st.locked, st.solid, st.lev_ok, st.pal ? "PAL" : "NTSC", st.line_us, st.last_field_lines, st.lines ? 100.0 * (double)st.hsyncs / (double)st.lines : 0.0,
       (unsigned long long)st.lines, (unsigned long long)st.coasted, (unsigned long long)st.broad);
    DI("levels: sync tip %.3f MHz, 40 IRE %.3f MHz, wrap %.3f MHz, Ct %.3f MHz, Cv %.3f MHz, burst %.3f MHz\n",
       st.sync_mhz, st.gap_mhz, st.wrap_mhz, st.ct_mhz, st.cv_mhz, st.burst_mhz);
    DI("tracker: fields %llu, hlost %llu, vresync %llu, vshift %llu, samples %llu\n", (unsigned long long)st.fields, (unsigned long long)st.hlost,
       (unsigned long long)st.vresync, (unsigned long long)st.vshift, (unsigned long long)st.samples);
    DI("line timing (for the radio): counter %d, period %.3f cycles (%.4f us), field line %d, %s\n", ltn, lper, lper / 400.0, lfl, lpal ? "PAL" : "NTSC");
    DI("lsync: thread %d, sent %d, pause at %.2f us after the sync edge, lattice %d cycles offset %d, %d video lines per frame\n",
       have_lsync_th, lsync_sent, at_us, lat, latoff, nlines);
    { ardsp_stats_t st2; eng_stats(&st2);
      DI("reception tests: diversity %d (radio can: %d), weak signal assist %d (acting %d), fade hold %d ms (%llu frames held), reception log %d, stream lines from B %.1f %%\n",
         div_want, fw_level >= 2, weak_want, st2.weak_active, hold_want, (unsigned long long)st2.held_frames, rxl_active(), r_lines ? 100.0 * (double)r_linesb / (double)r_lines : 0.0);
      DI("narrow filter: want %d (AA_NARROW %d), now %s (code %d / %d), level C/N %.1f dB, switches %d; AFC %+d kHz (%d moves, %d at once, %s); noise ref A %.1f (%d) B %.1f (%d); chain amp A %.1f B %.1f; stalled-step restarts %d; demodulator level moves %llu%s\n",
         narrow_want, narrow_env, rx_narrow ? "NARROW" : "wide", narrow_code, wide_code, narrow_cn, narrow_switches, afc_khz, afc_moves, afc_jumps, afc_on ? "on" : "off",
         nref[0], nref_n[0], nref[1], nref_n[1], st2.amp_ch[0], st2.amp_ch[1], g1_kicks, (unsigned long long)st2.rf_moves, st2.rf_pending ? " (one pending)" : ""); }
    DI("stream: frames %llu, lost %llu, dropped %llu, filled %llu, gaps %llu (%llu us), bytes %llu\n", (unsigned long long)r_frames,
       (unsigned long long)r_lost, (unsigned long long)r_dropped, (unsigned long long)r_filled, (unsigned long long)r_gaps,
       (unsigned long long)r_gap_us, (unsigned long long)r_bytes);
    DI("env:");
    for (char **e = environ; e && *e; e++) if (!strncmp(*e, "ARDSP_", 6) || !strncmp(*e, "AA_", 3) || !strncmp(*e, "ANALOGRX_", 9)) DI(" %s", *e);
    DI("\n");
#undef DI
    return (int)(o < n ? o : n);
}

int aa_search_start(const int *khz, int n) {
    if (scan.active || n < 1 || n > SCAN_N || !dsp) return -1;
    for (int i = 0; i < n; i++) scan_mhz[i] = (unsigned short)((khz[i] + 500) / 1000);
    scan_n = n;
    scan_start();
    return 0;
}
void aa_search_cancel(void) { scan_cancel(); }
void aa_search_get(aa_search_t *s) {
    memset(s, 0, sizeof *s);
    s->active = scan.active; s->finished = !scan.active && scan.done; s->total = scan_n;
    s->done = scan.active ? (scan.phase == 1 ? scan.idx : scan_n) : scan.done ? scan_n : 0;
    memcpy(s->level, scan.level, SCAN_N);
    const int nh = scan.active ? (scan.phase == 2 ? scan.ci : 0) : scan.done ? scan.nhit : 0;      // (results appear as they are confirmed)
    for (int i = 0; i < nh && i < 8; i++) s->hit[i] = (aa_search_hit_t){scan.hit[i].idx, scan.hit[i].khz, scan.hit[i].cn_db, scan.hit[i].pal, scan.hit[i].has_picture};
    s->n_hits = nh < 8 ? nh : 8;
}
void aa_search_print(void) { scan_print(); }
