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
#include "aa_latdbg.h"
#include "aa_rxlog.h"

#define QN 18                      // blocks that may wait (QN x BLK = ARDSP_RING_AHEAD): rides out ~10 ms hiccups
#define BLK 8192                   // grid samples per block (a frame gives ~4600, plus up to ~2000 for a long gap before it)
#define FS_OUT 8.4e6
typedef struct {
    volatile int state;                            // 0 free, 1 planned (waiting for a worker), 2 demodulated
    int n; uint32_t seq; ardsp_v3plan_t pl; uint16_t ln[253 * 16];
    int64_t start;                                 // where the block's samples go in the tracker's ring
    int64_t lt[6];                                 // AA_LATDBG: read, planned, worker start / done (host ns), radio end / start stamps
    int lt_nl;
    int dma;                                       // the DMA stream's frame (sample path DMA): dpl, dbuf, dtt instead of pl, ln
    ardsp_dplan_t dpl; uint16_t dbuf[4096 + 72]; float dtt[4096 + 72];
} block_t;
static block_t q[QN];
// frame sequence counters: the reader plans frame head_seq, workers claim job_seq, the tracking thread consumes tail_seq
static volatile uint64_t head_seq, job_seq, tail_seq;
static int n_workers = 3;
static volatile int running = 1;                   // (set again by every aa_start, cleared by aa_stop / aa_request_stop)
static pthread_mutex_t req_mu;                     // (radio requests from several threads: defined with poke below)
static volatile int ant_want;                      // (the antenna choice: declared with the others below)
static ardsp_t *dsp;                               // the demodulator of the run: made by aa_start, freed by aa_stop
static int sfd = -1;                               // the sample socket's file (attached by aa_start, closed by aa_stop)
static uint64_t r_frames, r_lost, r_dropped, r_bytes, r_filled, r_gaps, r_gap_us, r_antb;
static volatile int last_ant;
static uint64_t r_lines, r_linesb;                  // stream lines and those from chain B (per-line diversity counts lines)
static void aa_eng_field(void *u, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t no);

static volatile int fw_level;                      // the radio image's feature level, from the stream frames (byte 27)
static aa_config_t cfg; static aa_sink_t sink;
static int debug_hooks;                            // AA_DEBUG_HOOKS=1: the /tmp files below are looked for (aa_engine.h)

// Wake-on-work (AA_WAKE=1; off by default, as measured in docs/LATENCY.md "Further reductions"). Without it an idle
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
static const struct timespec wake_to = {0, 2000000};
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
        futex_op(&job_word, FUTEX_WAIT_PRIVATE, w, &wake_to);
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
    if (!block_ready(t) && running) futex_op(&trk_word, FUTEX_WAIT_PRIVATE, w, &wake_to);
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
static int dma_wide_ok;
static int dma_narrow_only(void) { return sample_dma && !dma_wide_ok; }
static int dma_request(int chain) {
    uint8_t in[12] = {0}; in[0] = 29;
    const uint32_t tap = chain ? 0x0a110e74u : 0x0a110e78u;
    in[4] = (uint8_t)tap; in[5] = (uint8_t)(tap >> 8); in[6] = (uint8_t)(tap >> 16); in[7] = (uint8_t)(tap >> 24);
    uint8_t o[16]; uint32_t got = 0;
    pthread_mutex_lock(&req_mu);
    const int r = arlink_request(0x0c5a0045, in, 12, o, sizeof o, &got, 2000);
    pthread_mutex_unlock(&req_mu);
    if (!r) dma_chain = chain;
    return r;
}
static int stream(int on) {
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
static void *dmadiv(void *arg) {
    (void)arg; pin(3);
    double t_sw = 0, t_probe = now_s(), ref_t = 0; float ref_amp = 0; int probing = 0, last_n = 0;
    const int div_off = getenv("AA_DMA_DIV") && atoi(getenv("AA_DMA_DIV")) == 0;   // (test: no switching in AUTO)
    const int swtest_ms = getenv("AA_DMA_SWTEST") ? atoi(getenv("AA_DMA_SWTEST")) : 0;   // (test: switch every N ms, blind)
    while (running) {
        usleep(2000);
        if (swtest_ms > 0) {
            const double tn = now_s();
            if ((tn - t_sw) * 1000.0 >= swtest_ms && !dma_request(!dma_chain)) { t_sw = tn; dv_switches++; }
            continue;
        }
        const int want = ant_want == 1 ? 0 : ant_want == 2 ? 1 : -1;   // (forced chain, or AUTO)
        const int cur = dma_chain; const double now = now_s();
        if (want >= 0) { if (want != cur && now - t_sw > 0.05) { dma_request(want); t_sw = now; } continue; }
        if (div_off) continue;
        double t, per; int fl, pal; const int n = ardsp_line_timing(dsp, &t, &per, &fl, &pal);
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
            double t2, per2; int fl2, pal2; ardsp_line_timing(dsp, &t2, &per2, &fl2, &pal2);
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
static void reader_dma(const uint8_t *p, size_t len, int64_t t_rd, uint32_t *last_seq, int *have) {
    static ardsp_tbd_t tbd; static uint64_t lat_hi; static uint32_t lat_last;
    if (!*have) { memset(&tbd, 0, sizeof tbd); lat_hi = 0; lat_last = 0; }
    ardsp_dmahdr_t h; const uint16_t *smp;
    if (!ardsp_dma_parse(p, (int)len, &h, &smp)) return;
    r_frames++; r_bytes += len;
    if (*have && h.seq != *last_seq + 1) r_lost += h.seq - *last_seq - 1;
    *last_seq = h.seq; *have = 1;
    d_flagged += (h.flags & 1) != 0; d_badw = h.bad; d_errs += (h.flags & 4) != 0; d_lost_radio = h.lost;
    d_reads += h.k; last_ant = h.chain & 1;
    r_lines += h.k / 15; r_linesb += (h.chain & 1) ? h.k / 15 : 0;   // (lines: for the chain B share, 15 reads a "line")
    if (h.flags & 8) { d_switch++; dv_sw_land = (int64_t)(dv_mc_hi | h.mcycle) - (int64_t)(4032.0 * 24.77); dv_sw_new = 1; }
    {   // (for the diversity thread: this frame's level, |I| + |Q| of every 16th sample, and the radio clock against
        // the host's: the earliest arrival of a frame stamp, a lower envelope that rises by 1 us a frame)
        int a = 0, c = 0;
        for (uint32_t i = 8; i < h.k; i += 16) { const uint16_t x = smp[i]; if (x) { a += abs((int8_t)(x & 0xff)) + abs((int8_t)(x >> 8)); c++; } }
        dmadiv_frame(h.chain & 1, c ? (float)a / (float)c : 0, h.mcycle, t_rd ? t_rd : aa_lat_ns());
    }
    if (rec_f) {
        const uint32_t rh[2] = {0x52444141u, (uint32_t)len}; const uint64_t ns = (uint64_t)(now_s() * 1e9);
        fwrite(rh, 4, 2, rec_f); fwrite(&ns, 8, 1, rec_f); fwrite(p, 1, len, rec_f);
        if (--rec_left <= 0) { FILE *t_ = rec_f; rec_f = NULL; fclose(t_); rename(AA_HOOK "rec.tmp", AA_HOOK "rec.bin"); }
    }
    if (fw_level != h.level) fw_level = h.level;
    uint64_t hs = head_seq;
    if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= QN - 1) { r_dropped++; return; }
    block_t *b = &q[hs % QN];
    ardsp_dplan_t pl;
    const int bn = ardsp_dma_plan(dsp, &tbd, &h, smp, &pl, b->dbuf, b->dtt, 4096 + 72);
    d_kept += pl.n > pl.npre ? (uint64_t)(pl.n - pl.npre) : 0; d_narrowf += !pl.wide;
    for (int left = pl.fill; left > 0 && running; ) {               // empty blocks for a hole in the stream
        if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= QN - 1) { usleep(200); continue; }
        block_t *g = &q[hs % QN];
        g->n = left > BLK ? BLK : left; left -= g->n; g->seq = h.seq; g->dma = 1;
        g->start = ardsp_ring_reserve(dsp, g->n);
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
static void *reader(void *arg) {
    (void)arg; pin(3); rt_prio(10);
    static uint8_t buf[16384];
    ardsp_tb3_t tb3; memset(&tb3, 0, sizeof tb3);
    uint32_t last_seq = 0; int have = 0;
    uint32_t prev_end = 0; int have_end = 0;                           // (the gap statistics below)
    uint64_t lat_hi = 0; uint32_t lat_last_e = 0;                      // (AA_LATDBG: radio stamps made 64-bit)
    while (running) {
        ssize_t r = read(sfd, buf, sizeof buf);
        const int64_t t_rd = aa_lat_on ? aa_lat_ns() : 0;              // (AA_LATDBG: when the frame came in)
        if (r < 0) { if (errno == EINTR) continue; perror("read"); running = 0; break; }
        if (r < (ssize_t)(sizeof(struct arlink_sock_rec) + 46)) continue;
        const uint8_t *p = buf + sizeof(struct arlink_sock_rec);
        size_t len = (size_t)r - sizeof(struct arlink_sock_rec);
        if (sample_dma) { reader_dma(p, len, t_rd, &last_seq, &have); continue; }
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
        if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= QN - 1) { r_dropped++; continue; }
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
            if (hs - __atomic_load_n(&tail_seq, __ATOMIC_ACQUIRE) >= QN - 1) { usleep(200); continue; }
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
    // (sample path DMA: the reader's plan takes most of core 3, and a worker there, starved by it, would hold up the
    // frames after its own; that worker goes to core 0, with the tracker)
    { const int c = 1 + (int)(intptr_t)arg; pin(sample_dma && c == 3 && !getenv("AA_DMA_W3CORE3") ? 0 : c); }
    // ahead of everything ordinary on the box (shells, loggers, network): a worker that loses its core for a few
    // milliseconds means dropped blocks. Not real-time: a worker may use its whole core, and the kernel stops
    // real-time threads that do for 50 ms in every second.
    if (!getenv("ANALOGRX_NORT")) setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -20);
    ardsp_v3scratch_t *sc = ardsp_v3_scratch_new();
    ardsp_dscratch_t *dsc = sample_dma ? ardsp_dma_scratch_new() : NULL;   // (sample path DMA: its stage 1's scratch)
    while (running && sc && (dsc || !sample_dma)) {
        uint64_t j = __atomic_load_n(&job_seq, __ATOMIC_ACQUIRE);
        if (j >= __atomic_load_n(&head_seq, __ATOMIC_ACQUIRE)) { if (wake_on_work) wait_for_job(); else usleep(100); continue; }
        if (!__atomic_compare_exchange_n(&job_seq, &j, j + 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) continue;
        block_t *b = &q[j % QN];
        if (aa_lat_on) b->lt[2] = aa_lat_ns();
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
static int set_gain(int hint, int flags) {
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
    if (o) { rec_left = n > 0 && n < 40000 ? n : 2600; rec_f = o; }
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
static void *agc(void *arg) {
    (void)arg; pin(3);
    set_gain(fixed_gain >= 0 ? fixed_gain : agc_hint, 1);
    int hi_n = 0, lo_n = 0, sub = 0; double agc_quiet = 0;
    // (10 ms steps: the narrow filter's AUTO decision every step (rx_fast); the gain, the hooks and rx_tick every fifth,
    // 50 ms as before. A gain change is followed by 150 ms without gain decisions, no longer by a sleep: the sleep held
    // the filter decision too, 200 - 235 ms between ticks after every gain change, box log 2026-12-04)
    while (running) {
        usleep(10000);
        if (sweep_ok && !scanning()) { ardsp_stats_t sf; ardsp_stats(dsp, &sf); rx_fast(&sf); }
        if (++sub < 5) continue;
        sub = 0;
        if (cfg.poll) cfg.poll(cfg.user);
        int manual = fixed_gain;
        FILE *gf = NULL;
        if (debug_hooks) { request_if_asked(); record_if_asked(); gf = fopen(AA_HOOK "gain", "r"); }
        if (gf) { char ln[64]; if (fgets(ln, sizeof ln, gf)) { long g = strtol(ln, NULL, 0); if (g >= 0 && g <= 127) manual = (int)g; } fclose(gf); }
        if (manual >= 0) {
            if (manual != cur_gain) set_gain(manual, 1);
            agc_hint = manual; hi_n = lo_n = 0;
            if (sweep_ok && !scanning()) { ardsp_stats_t st; ardsp_stats(dsp, &st); rx_tick(&st); }   // (filter, AFC: with a set gain too)
            continue;
        }
        ardsp_stats_t st; ardsp_stats(dsp, &st);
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
        double t, per; int fl, pal; const int n = ardsp_line_timing(dsp, &t, &per, &fl, &pal);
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
    while (running) {
        usleep(4000);
        if (pal_cur >= 0 && now_s() - t_seen > 1.0) {               // blind for a second: stand still
            const double nom = ((pal_cur ? 20000.0 : 16683.33) - ovh) / tick;
            const uint32_t nd = (uint32_t)lrint(dstar != 0 ? dstar : nom);
            if (nd != cur) {
                const uint32_t t[3] = {0x980, nd, 0xffff};
                if (!poke(2, 1, t, NULL)) {
                    if (getenv("AA_HOLEDBG")) fprintf(stderr, "sweep: no hole seen for 1 s at %u: no drift at %.2f -> %u" NLC, cur, dstar, nd);
                    cur = nd; sweep_cur = (int)cur; sweep_pokes++;
                }
            }
            n = 0; flp = -1e9f; t_seen = now_s();                    // (looked at again a second later)
        }
        float fl; int valid, pal; double pos; int c = ardsp_hole(dsp, &fl, &valid, &pal, &pos);
        if (c == last) continue;
        last = c; sweep_holes = c;
        const double field_us = pal ? 20000.0 : 16683.33, flines = pal ? 312.5 : 262.5, lpt = pal ? lpt_p : lpt_n;
        if (pal != pal_cur) {                                       // standard known or changed: the nominal length
            pal_cur = pal; n = 0; dstar = 0; dstar_n = 0;           // (the other standard's no-drift length is no use)
            const uint32_t nd = (uint32_t)lrint((field_us - ovh) / tick);
            if (nd != cur) { const uint32_t t[3] = {0x980, nd, 0xffff}; if (!poke(2, 1, t, NULL)) { cur = nd; sweep_cur = (int)cur; sweep_pokes++; } }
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
            const uint32_t t[3] = {0x980, nd, 0xffff};
            if (!poke(2, 1, t, NULL)) {
                if (getenv("AA_HOLEDBG")) fprintf(stderr, "sweep: hole at line %.2f (%+.2f), drift %+.4f lines/field over %.0f fields at %u, no drift at %.2f -> %u" NLC, fl, err, v, fields, cur, dstar, nd);
                cur = nd; sweep_cur = (int)cur; sweep_pokes++;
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
static unsigned run_gen;                             // counts aa_start's runs: rx_tick's and rx_fast's own state starts afresh
static volatile int narrow_want;                     // the menu's choice (kept across runs, as the other reception options)
static int narrow_env = -1;                          // AA_NARROW (test switch; the prototype's numbers: 1 always, 2 adaptive)
static int rx_narrow, narrow_code = 3, narrow_lo_khz = -1000, wide_code = 4;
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
// move, +-1.5 MHz in all; each move is a level shift for the demodulator too (no visible step). AA_AFC=0: off.
static int afc_on = 1, afc_khz; static double afc_err, afc_wide = 0.65, afc_narrow = 2.65;
static int rx_lo_off(void) { return lo_off_khz + (rx_narrow ? narrow_lo_khz + 3000 : 0) + afc_khz; }
static int rx_tune_code(int khz) {
    if (khz < 4900000 || khz > 6100000 || !dsp) return -1;            // (!dsp: not running, no radio to tell)
    const uint64_t n = (uint64_t)(khz + rx_lo_off()) * 16777216ull / 20000ull;
    const uint32_t ip = (uint32_t)(n >> 24), fr = (uint32_t)(n & 0xffffffu), ctrl = (ip >> 8) & 1;
    const uint32_t t[9] = {0x908, ctrl << 16 | (ip & 255u) << 24, 0xffff0000u,
                           0x90c, ((fr >> 16) & 255u) | ((fr >> 8) & 255u) << 8 | (fr & 255u) << 16, 0x00ffffffu,
                           0x9f8, (uint32_t)(rx_narrow ? narrow_code : wide_code) << 8, 0x700u};
    // (the filter code only in sweep mode with a choice: as before otherwise, two words)
    return poke(2, sweep_ok && (narrow_want || narrow_env > 0 || rx_narrow || wide_code != 4) ? 3 : 2, t, NULL);
}
// Wait (up to 40 ms) for the next sweep hole the demodulator reports, so that a change written now is taken at the
// hole after it, a field later (ardsp_set_rxfilter counts on that); without holes seen (a weak signal hides them) at once.
static int hole_seen_n; static double hole_seen_t;                  // (the last hole count and when it changed: rx_tick)
static int holes_now(void) { float fl; int v, pal; double pos; return ardsp_hole(dsp, &fl, &v, &pal, &pos); }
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
    const int hole = rx_after_hole();
    if (narrow != rx_narrow) narrow_switches++; else afc_moves++;
    rx_narrow = narrow; afc_khz = afc;
    ardsp_set_rxfilter_at(dsp, narrow, (rx_lo_off() - old) / 1000.0, hole);   // (vt = LO - f: the levels move with the LO)
    told_narrow = narrow;
    rx_tune_code(cur_khz);
}
static void rx_set_narrow(int on) {
    if (!sweep_ok || on == rx_narrow) return;
    // (the AFC offset is kept: it is the transmitter's offset, the same in both filters)
    rx_move(on, afc_khz);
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
        const double x = rx_cn_chain(st->amp_ch[c], c, cur_gain);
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
    if (!g1_on || now_s() - g1_last < 3.0 || cur_gain < 0) return;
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

static void rx_tick(const ardsp_stats_t *st) {
    static double t_pic, t_nopic; static int dn_n, up_n, hold_n, afc_n, afc_hold;
    static unsigned gen;
    if (gen != run_gen) { gen = run_gen; t_pic = t_nopic = 0; dn_n = up_n = hold_n = afc_n = afc_hold = 0; }   // (a new run)
    const double now = now_s();
    const int pic = picture_flag(st);
    if (pic) t_pic = now; else if (t_pic >= t_nopic && !pic) t_nopic = now;
    if (st->fade) t_nopic = now;                                      // (a fade the line loop coasts through: not a lost picture)
    if (cur_gain < 0) return;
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
    if (scanning() || ardsp_rxfilter_pending(dsp)) return;           // (one change at a time; the search tunes wide)
    // narrow filter
    const int mode = dma_narrow_only() ? 2 : narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
    if (mode == 0 && rx_narrow) { rx_set_narrow(0); hold_n = 20; return; }
    if (mode == 2 && !rx_narrow) { rx_set_narrow(1); hold_n = 20; return; }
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
    // AFC on the tracked sync tip
    if (!afc_on || !pic || !st->lev_ok) { afc_n = 0; afc_err = 0; return; }
    const double e = st->sync_mhz - (rx_narrow ? afc_narrow : afc_wide);
    afc_err += 0.1 * (e - afc_err);
    if (afc_hold > 0) { afc_hold--; return; }
    afc_n = fabs(afc_err) > 0.05 ? afc_n + 1 : 0;
    if (afc_n >= 10) {                                                // 0.5 s outside the dead band
        int k = (int)lrint(-afc_err * 1000.0);                        // (vt = LO - f: the LO moves by -error)
        k = k > 300 ? 300 : k < -300 ? -300 : k;
        int na = afc_khz + k; na = na > 1500 ? 1500 : na < -1500 ? -1500 : na;
        if (na != afc_khz) {
            if (cfg.verbose) fprintf(stderr, "aa: AFC: sync tip %.2f MHz from the LO, LO %+d kHz (now %+d)\n", st->sync_mhz, na - afc_khz, na);
            rx_move(rx_narrow, na);
        }
        afc_n = 0; afc_err = 0; afc_hold = 10;
    }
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
static double nsw_t[64]; static int nsw_n;                           // (the last switches' times: the count per minute)
static int rx_switches_minute(double now) {
    int n = 0; for (int i = 0; i < 64 && i < nsw_n; i++) n += now - nsw_t[i] < 60.0;
    return n;
}
static void rx_fast(const ardsp_stats_t *st) {
    static double t_pic = -99, t_bad0 = -1, t_up0 = -1, t_dn0 = -1, t_sw = -99, cnf = 99, hist[25], t_ask = 0; static int hi, told_strong, ask_to;
    static unsigned gen;
    if (gen != run_gen) {                                             // (a new run: as in a fresh process)
        gen = run_gen; t_pic = -99; t_bad0 = t_up0 = t_dn0 = -1; t_sw = -99; cnf = 99; t_ask = 0;
        memset(hist, 0, sizeof hist); hi = told_strong = ask_to = 0;
    }
    const double now = now_s();
    const int pic = picture_flag(st);
    if (pic) t_pic = now;
    if (sw_t0 > 0 && !ardsp_rxfilter_pending(dsp)) {
        fprintf(stderr, "aa: receive filter %s taken over after %.0f ms (%s; t %.3f)\n", sw_to ? "NARROW" : "wide", 1000.0 * (now - sw_t0), pic ? "picture" : "no picture", now);
        sw_t0 = 0;
    }
    if (t_ask > 0 && !ardsp_rxfilter_pending(dsp) && pic) {
        fprintf(stderr, "aa: AUTO: %s picture %.0f ms after the decision (%d switches in the last minute; t %.3f)\n", ask_to ? "narrow" : "wide", 1000.0 * (now - t_ask), rx_switches_minute(now), now);
        t_ask = 0;
    }
    if (t_ask > 0 && now - t_ask > 3.0) t_ask = 0;
    if (cur_gain < 0 || scanning() || ardsp_rxfilter_pending(dsp)) { t_bad0 = t_up0 = t_dn0 = -1; return; }
    // the level: the lower of the two estimates. rx_cn (amplitude against the receiver's noise at the gain in use) does
    // not see noise the receiver adds after its gain (a carrier sunk into the radio's own floor: the box's gain-held
    // fades read 16 dB there); the envelope's ripple (ardsp, ~20 ms) sees every noise but cannot go below ~7 dB. In the
    // narrow filter the envelope is measured behind it: 2.5 dB less noise, taken back to the wide filter's 20 MHz.
    const double cn_rip = st->cn_db > 0 ? st->cn_db - (rx_narrow ? 2.5 : 0.0) : 99, cl = rx_cn(st), cn = cl < cn_rip ? cl : cn_rip;
    cnf += 0.35 * (cn - cnf);                                         // (~25 ms)
    const double ago = hist[hi]; hist[hi] = cnf; hi = (hi + 1) % 25;   // (0.25 s ago)
    const int mode = dma_narrow_only() ? 2 : narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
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
        const int drop = narrow_drop_db > 0 && pic && ago < 90 && ago - cnf >= narrow_drop_db && cnf < narrow_up_db;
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
        const double need = narrow_up_db > fail_cn + narrow_margin_db ? narrow_up_db : fail_cn + narrow_margin_db;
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
    fail_cn = -99;                                                    // (AUTO: nothing known about this one yet)
    cur_khz = khz;
    const int r = rx_tune_code(khz);
    ardsp_retune(dsp);                                       // levels, line lock and vertical lock start afresh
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
    ardsp_stats_t st; ardsp_stats(dsp, &st);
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
static pthread_t th_reader, th_worker[4], th_agc, th_sweep, th_lsync, th_scan, th_track, th_dmadiv;
// which of them run (each joined once, by aa_stop), and how far aa_start got with the radio
static int have_reader, have_worker[4], have_agc, have_sweep_th, have_lsync_th, have_scan, have_track, have_dmadiv;
static int connected, streaming, set_env_sweep, set_env_debug;
static void *tracker(void *arg) {
    (void)arg; pin(0); rt_prio(9);
    const unsigned nap_us = getenv("AA_NAP") ? (unsigned)atoi(getenv("AA_NAP")) : 600;
    double t0 = now_s(), tl = t0, tk = t0; int was_pic = 0; uint64_t k_hlost = 0, k_fb = 0;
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
            if (aa_lat_on) {
                aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FRAME);
                if (lr) {
                    lr->i = bk->n; lr->v[0] = bk->lt[0]; lr->v[1] = bk->lt[1]; lr->v[2] = bk->lt[2]; lr->v[3] = bk->lt[3]; lr->v[4] = tc0; lr->v[5] = aa_lat_ns();
                    lr->v[6] = bk->lt[4]; lr->v[7] = bk->lt[5]; lr->v[8] = bk->start; lr->v[9] = (int64_t)bk->seq | (int64_t)bk->lt_nl << 32;
                }
            }
            __atomic_store_n(&bk->state, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&tail_seq, t + 1, __ATOMIC_RELEASE);
        }
        double now = now_s();
        if (now - tk >= 1.0) {                    // the picture lock, checked once a second; its changes always go out
            tk = now;
            ardsp_stats_t st; ardsp_stats(dsp, &st);
            const int pic = picture_flag(&st);  // (what aa_get_status() calls locked)
            static double t_why;
            if (!pic && st.locked && now - t_why >= 10.0) {   // (why the picture flag is off over a tracked line loop)
                t_why = now; fprintf(stderr, "aa: line loop tracking without the picture flag: %s%s\n", st.solid ? "" : "not steady on the sync edge ", st.lev_ok ? "" : "levels not found");
            }
            if (pic != was_pic) {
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
            ardsp_stats_t st; ardsp_stats(dsp, &st);
            double dt = now - tl;
            unsigned depth = (unsigned)(head_seq - tail_seq);
            ardsp_colour_t ci_; ardsp_colour_info(dsp, &ci_);       // (subcarrier against our clock, burst against the sync)
            fprintf(stderr, "%6.1fs %s %s | %.2f MS/s, lost %llu drop %llu q %u | hsync %.0f%% fields/s %.1f (%d) line %.3f us | sync %.2f 40IRE %.2f wrap %.2f lev %d | hlost %llu vresync %llu vshift %llu | amp %.0f clip %.0f%% gain %d C/N %.0f dB burst %.2f sc %+.0f Hz cg %.2f | holes %d at %+.2f pokes %d len %d | gaps %llu (%llu us) | chain B %.0f%% | lsync %d\n",
                    now - t0, st.locked ? "LOCK" : "----", st.pal ? "PAL " : "NTSC",
                    (st.samples - prev.samples) / dt / 1e6, (unsigned long long)r_lost,
                    (unsigned long long)r_dropped, depth,
                    st.lines > prev.lines ? 100.0 * (st.hsyncs - prev.hsyncs) / (double)(st.lines - prev.lines) : 0,
                    (st.fields - prev.fields) / dt, st.last_field_lines, st.line_us, st.sync_mhz, st.gap_mhz, st.wrap_mhz,
                    st.lev_ok, (unsigned long long)st.hlost, (unsigned long long)st.vresync, (unsigned long long)st.vshift, st.amp, st.clip_pct, cur_gain, st.cn_db, st.burst_mhz, ci_.sc_hz, ci_.chroma_gain, sweep_holes, sweep_err, sweep_pokes, sweep_cur, (unsigned long long)r_gaps, (unsigned long long)r_gap_us, r_lines > pv_lines ? 100.0 * (double)(r_linesb - pv_linesb) / (double)(r_lines - pv_lines) : 0.0, lsync_sent);
            if (sample_dma) {                                       // (sample path DMA: its own line)
                static uint64_t p_reads, p_kept;
                fprintf(stderr, "%6.1fs dma | chain %c | %.2f MS/s read, %.2f kept (%s) | flagged %llu bad %llu err %llu lost(radio) %llu | switches %llu (probes %llu, back %llu) lead %.0f us landed %+.1f lines\n",
                        now - t0, dma_chain ? 'B' : 'A', (double)(d_reads - p_reads) / dt / 1e6, (double)(d_kept - p_kept) / dt / 1e6,
                        d_narrowf ? "narrow codes: de-duplicated" : "wide", (unsigned long long)d_flagged, (unsigned long long)d_badw, (unsigned long long)d_errs,
                        (unsigned long long)d_lost_radio, (unsigned long long)dv_switches, (unsigned long long)dv_probes, (unsigned long long)dv_backs, dv_lead_us, dv_land_err);
                p_reads = d_reads; p_kept = d_kept; d_narrowf = 0;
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
    memset(q, 0, sizeof q);                        // no block of the last run is planned, demodulated or consumed again
    head_seq = job_seq = tail_seq = 0;             // (the new demodulator's ring starts at 0 too)
    job_waiters = 0; trk_waiting = 0;              // (AA_WAKE; futex words may keep their values)
    r_frames = r_lost = r_dropped = r_bytes = r_filled = r_gaps = r_gap_us = r_antb = 0; r_lines = r_linesb = 0;
    last_ant = 0; fw_level = 0;                    // (the radio image may have been loaded again meanwhile)
    cur_gain = -1; agc_hint = AGC_HINT0;
    sweep_ok = 0; sweep_err = 0; sweep_pokes = sweep_holes = sweep_cur = 0;
    lsync_sent = 0;
    d_flagged = d_badw = d_errs = d_switch = d_lost_radio = d_kept = d_reads = d_narrowf = 0;   // (sample path DMA)
    dv_amp[0] = dv_amp[1] = 0; dv_seen[0] = dv_seen[1] = 0; dv_active = -1; dv_off = 0; dv_have_off = 0; dv_mc_hi = 0; dv_mc_last = 0;
    dv_sw_new = 0; dv_switches = dv_probes = dv_backs = 0; dv_lead_us = 400; dv_land_err = 0;
    memset((void *)&scan, 0, sizeof scan);         // a search cut short by aa_stop is gone, and so are its results
    rec_left = 0;
    // Narrow filter AUTO and the AFC: what aa_start does not set again below (the filter, the AFC offset and the
    // stalled-step guard it does), and rx_tick's / rx_fast's own state (run_gen: their AFC hold, picture times, level
    // history and last switch). Before, a restart began with the last run's level history and AFC hold.
    afc_err = 0; fail_cn = -99; sw_t0 = 0; sw_to = 0; nsw_n = 0; g1_amp0 = g1_db = 0;
    nref[0] = 29.0; nref[1] = 33.0; nref_n[0] = nref_n[1] = 0; rxc_lines = rxc_linesb = 0; rxc_share_b = 0.5;
    run_gen++;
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
                 fn == lsyncctl ? "aa-lsync" : fn == dmadiv ? "aa-dmadiv" : fn == scanthread ? "aa-scan" : fn == tracker ? "aa-track" : "aa-thread");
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
        if (!memcmp(p, "AAD1", 4)) return 0;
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
    dma_chain = ant_want == 2; sweep_dur = cfg.sweep_ticks ? cfg.sweep_ticks : 25912; sweep_lock = cfg.sweep_lock;
    n_workers = cfg.workers < 1 ? 1 : cfg.workers > 4 ? 4 : cfg.workers; fixed_gain = cfg.fixed_gain; lo_off_khz = cfg.lo_offset_khz;
    start_fresh();
    running = 1;
    // The demodulator's debug messages: lock events, line-length and edge statistics. Without a signal they are about
    // 40 lines (2.4 kB) a second (measured), locked about 8 (0.75 kB, from the code): only when asked for.
    if (cfg.verbose && !getenv("ARDSP_DEBUG")) { setenv("ARDSP_DEBUG", "1", 0); set_env_debug = 1; }
    debug_hooks = getenv("AA_DEBUG_HOOKS") && atoi(getenv("AA_DEBUG_HOOKS")) > 0;
    wake_on_work = getenv("AA_WAKE") && atoi(getenv("AA_WAKE")) > 0;
    if (getenv("AA_PMQOS") && atoi(getenv("AA_PMQOS")) > 0) {
        const int32_t us = 0;
        pmqos_fd = open("/dev/cpu_dma_latency", O_WRONLY | O_CLOEXEC);
        if (pmqos_fd >= 0 && write(pmqos_fd, &us, sizeof us) != (ssize_t)sizeof us) { close(pmqos_fd); pmqos_fd = -1; }
        fprintf(stderr, "aa: CPU latency request 0 us: %s\n", pmqos_fd >= 0 ? "held" : strerror(errno));
    }
    if (wake_on_work) fprintf(stderr, "aa: wake-on-work (workers and tracker sleep on futexes)\n");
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
    if (sweep_ok && !getenv("ARDSP_SWEEP")) { setenv("ARDSP_SWEEP", "1", 0); set_env_sweep = 1; }   // colour table of that receive path
    rx_narrow = 0; told_narrow = 0; narrow_cn = 99; narrow_switches = afc_moves = g1_kicks = 0; afc_khz = 0;
    hole_seen_n = 0; hole_seen_t = 0; g1_hint = -1; g1_ticks = 0; g1_last = g1_quiet = 0;
    wide_code = cfg.bwcode >= 0 && cfg.bwcode <= 5 ? cfg.bwcode : 4;
    if (sweep_ok && wide_code != 4) {   // -b / AA_BWCODE: SETBW (above) writes user 8's word; the step's filter is user 11's, BB+0x9f8[10:8]
        const uint32_t t[3] = {0x9f8, (uint32_t)wide_code << 8, 0x700u}; uint32_t back[1] = {0};
        int r = poke(1, 1, t, back); fprintf(stderr, "aa: step filter code %d -> %d, reg9f8=0x%08x\n", wide_code, r, back[0]);
    }
    narrow_env = getenv("AA_NARROW") ? atoi(getenv("AA_NARROW")) : -1;   // (test switch over the menu's choice)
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
    sw_t0 = 0;
    if (getenv("AA_NARROW_NREF")) nref[0] = nref[1] = atof(getenv("AA_NARROW_NREF"));
    nref_cal = !getenv("AA_NREF_CAL") || atoi(getenv("AA_NREF_CAL")) != 0;
    afc_on = !getenv("AA_AFC") || atoi(getenv("AA_AFC")) != 0;
    if (getenv("AA_AFC_WIDE")) afc_wide = atof(getenv("AA_AFC_WIDE"));
    if (getenv("AA_AFC_NARROW")) afc_narrow = atof(getenv("AA_AFC_NARROW"));
    g1_on = !getenv("AA_G1GUARD") || atoi(getenv("AA_G1GUARD")) != 0;
    if (narrow_env >= 0 || narrow_want) fprintf(stderr, "aa: narrow filter %s (code %d, LO %d kHz from the channel, AUTO%s: narrow below %.1f dB%s, wide above %.1f dB)\n",
        narrow_env >= 0 ? (narrow_env == 1 ? "ALWAYS (AA_NARROW)" : narrow_env == 2 ? "AUTO (AA_NARROW)" : "off (AA_NARROW)") : narrow_want == 2 ? "ALWAYS" : "AUTO",
        narrow_code, narrow_lo_khz, narrow_auto_old ? " (the earlier rule)" : "", narrow_dn_db, narrow_auto_old ? "" : " or with the picture lost", narrow_up_db);
    dsp = ardsp_new(FS_OUT, aa_eng_field, (ardsp_line_cb)sink.line, sink.user);
    if (!dsp) return start_failed();
    if (weak_want) ardsp_set_weak_assist(dsp, 1);                    // (reception options set before the start: kept)
    if (hold_want) ardsp_set_fade_hold(dsp, hold_want);
    ardsp_set_weak_decoder(dsp, ws_rlev, ws_cr, ws_lowsync); ardsp_set_narrow_colour(dsp, ncol_want);
    if (getenv("AA_DIVERSITY")) div_want = atoi(getenv("AA_DIVERSITY"));   // (test switch: 0 / 1 / 2, as aa_set_diversity)
    if (sample_dma) {
        int r = stream(1);
        if (!r) r = dma_probe();
        fprintf(stderr, "aa: sample path DMA (STREAM mode 29, chain %c) -> %d%s\n", dma_chain ? 'B' : 'A', r,
                r ? ": this radio image has no DMA stream (the DMA-stream variant is needed); sample path CPU" : "");
        if (r) { sample_dma = 0; stream(0); }                        // (an image without it: the CPU path, as always)
        else streaming = 1;
        dma_wide_ok = getenv("AA_DMA_WIDE") && atoi(getenv("AA_DMA_WIDE")) == 1;
        if (!r) fprintf(stderr, "aa: sample path DMA: receive filter %s\n", dma_wide_ok ? "as the Narrow filter setting (AA_DMA_WIDE=1; wide is not real time)" : "NARROW (code 3) whatever the Narrow filter setting");
    }
    if (!sample_dma) {
        if (stream(1)) { fprintf(stderr, "aa: stream start failed\n"); return start_failed(); }
        streaming = 1;
    }
    if (start_thread(&th_reader, &have_reader, reader, NULL)) return start_failed();
    for (int i = 0; i < n_workers; i++) if (start_thread(&th_worker[i], &have_worker[i], worker, (void *)(intptr_t)i)) return start_failed();
    if (start_thread(&th_agc, &have_agc, agc, NULL)) return start_failed();
    if (sweep_ok && sweep_lock && start_thread(&th_sweep, &have_sweep_th, sweepctl, NULL)) return start_failed();
    if (!sample_dma && stream_mode == 27 && !getenv("AA_NOLSYNC") && start_thread(&th_lsync, &have_lsync_th, lsyncctl, NULL)) return start_failed();
    if (sample_dma && start_thread(&th_dmadiv, &have_dmadiv, dmadiv, NULL)) return start_failed();
    if (start_thread(&th_scan, &have_scan, scanthread, NULL)) return start_failed();
    if (start_thread(&th_track, &have_track, tracker, NULL)) return start_failed();
    return 0;
}

static void join(pthread_t t, int *have) { if (*have) { pthread_join(t, NULL); *have = 0; } }
void aa_stop(void) {
    running = 0;
    join(th_track, &have_track);
    if (streaming) { stream(0); streaming = 0; }
    join(th_reader, &have_reader); for (int i = 0; i < 4; i++) join(th_worker[i], &have_worker[i]);
    join(th_agc, &have_agc); join(th_scan, &have_scan); join(th_sweep, &have_sweep_th); join(th_lsync, &have_lsync_th); join(th_dmadiv, &have_dmadiv);
    // (no engine thread from here on)
    if (rec_f) { fclose(rec_f); rec_f = NULL; }                 // a raw recording cut short stays as AA_HOOK "rec.tmp"
    pthread_mutex_lock(&diag_m);                                // a diagnostic capture still running is cancelled
    if (diag_state == 1) { __atomic_store_n(&diag_state, 0, __ATOMIC_RELEASE); free(diag_buf); diag_buf = NULL; diag_cap = diag_len = 0; }
    pthread_mutex_unlock(&diag_m);                              // (aa_diag_poll: -1); a complete one stays until aa_diag_release
    scan.active = 0;
    if (sfd >= 0) { close(sfd); sfd = -1; }                     // the sample socket (else arlink.ko stays in use)
    if (connected) { bb_host_disconnect(g_host); g_host = NULL; connected = 0; }
    if (dsp) { ardsp_free(dsp); dsp = NULL; }                   // (made again by the next aa_start)
    if (pmqos_fd >= 0) { close(pmqos_fd); pmqos_fd = -1; }      // (the request ends with the descriptor)
    // the variables this run set for the demodulator (ardsp_new reads them), so that the next run decides afresh
    if (set_env_sweep) { unsetenv("ARDSP_SWEEP"); set_env_sweep = 0; }
    if (set_env_debug) { unsetenv("ARDSP_DEBUG"); set_env_debug = 0; }
}
int  aa_running(void) { return running; }
int  aa_debug_hooks(void) { return debug_hooks; }
void aa_request_stop(void) { running = 0; }

int  aa_tune(int khz) { rxl_options_changed(); return rx_tune(khz); }
int  aa_tuned_khz(void) { return cur_khz; }
void aa_set_narrow(int mode) { narrow_want = mode < 0 ? 0 : mode > 2 ? 2 : mode; rxl_options_changed(); }
void aa_set_lo_offset(int khz) { if (khz != lo_off_khz) { lo_off_khz = khz; rx_tune(cur_khz); } }
void aa_set_gain(int gain) { fixed_gain = gain; if (scan.active) scan.old_gain = gain; }
void aa_set_sharpness(int level) { ardsp_set_sharpness(dsp, level); }
// (the setters below do nothing while the engine is stopped: the demodulator they set is made by aa_start; the
// application sets them after it, and not while aa_stop runs)
void aa_set_noise_reduction(int on) { if (dsp) ardsp_set_noise_reduction(dsp, on); }
void aa_set_colour(int on) { if (dsp) ardsp_set_colour(dsp, on); }
void aa_set_picture(const aa_picture_t *p) {
    const ardsp_picture_t q = {p->mode, p->setup, p->brightness, p->contrast, p->saturation, p->hue, p->gamma, p->highlights,
                               p->white, p->temp, p->tint, p->levelfix};
    if (dsp) ardsp_set_picture(dsp, &q);
}
void aa_colour_info(aa_colour_info_t *ci) {
    ardsp_colour_t c; memset(&c, 0, sizeof c);
    if (dsp) ardsp_colour_info(dsp, &c);
    ci->sc_hz = c.sc_hz; ci->chroma_gain = c.chroma_gain; ci->setup_ire = c.setup_ire; ci->burst_locked = c.locked;
}
void aa_set_no_signal(int mode) { if (dsp) ardsp_set_nosignal(dsp, mode); }
void aa_set_standard(int mode) { if (dsp) ardsp_set_standard(dsp, mode); }
void aa_set_antenna(int mode) { ant_want = mode >= 0 && mode <= 2 ? mode : 0; rxl_options_changed(); }
void aa_set_diversity(int scheme) { div_want = scheme >= 0 && scheme <= 2 ? scheme : 0; rxl_options_changed(); }
int  aa_can_diversity_scheme(void) { return fw_level >= 2 && have_lsync_th; }
void aa_set_weak_assist(int mode) { weak_want = mode != 0; if (dsp) ardsp_set_weak_assist(dsp, weak_want); rxl_options_changed(); }
void aa_set_fade_hold(int ms) { hold_want = ms; if (dsp) ardsp_set_fade_hold(dsp, ms); rxl_options_changed(); }
void aa_set_weak_decoder(int rlev, int cr, int lowsync) {
    if (rlev >= 0) ws_rlev = rlev != 0;
    if (cr >= 0) ws_cr = cr != 0;
    if (lowsync >= 0) ws_lowsync = lowsync != 0;
    if (dsp) ardsp_set_weak_decoder(dsp, ws_rlev, ws_cr, ws_lowsync);
    rxl_options_changed();
}
void aa_set_afc_target(double wide_mhz, double narrow_mhz) { if (wide_mhz > 0) afc_wide = wide_mhz; if (narrow_mhz > 0) afc_narrow = narrow_mhz; }
void aa_set_narrow_colour(int on) { ncol_want = on != 0; if (dsp) ardsp_set_narrow_colour(dsp, ncol_want); rxl_options_changed(); }
int  aa_can_force_antenna(void) { return fw_level >= 1 && have_lsync_th; }
const uint8_t *aa_field_chroma(void) { return dsp ? ardsp_field_chroma(dsp) : NULL; }
void aa_pin(int core) { pin(core); }
void aa_rt_prio(int prio) { rt_prio(prio); }

static void dsp_stats(ardsp_stats_t *st) { if (dsp) ardsp_stats(dsp, st); else memset(st, 0, sizeof *st); }   // (zeros while stopped)
// ---- reception log (aa_rxlog.c) ----------------------------------------------------------------------------
#ifdef AA_VERSION
#define AA_VER_ AA_VERSION
#else
#define AA_VER_ "?"
#endif
static volatile uint64_t rxlog_disp_drop, rxlog_disp_rep;
static void aa_eng_field(void *u, const uint8_t *luma, int lines, int pal, double line_us, int parity, uint64_t no) {
    if (rxl_active()) {
        ardsp_stats_t st; ardsp_stats(dsp, &st);
        aa_rxlog_snap_t s_ = {.field = no, .frames = r_frames, .lost = r_lost, .dropped = r_dropped, .lines = r_lines, .linesb = r_linesb,
                              .held = st.held_frames, .hs_lines = st.lines, .hs_sync = st.hsyncs, .coasted = st.coasted, .hlost = st.hlost,
                              .disp_drop = rxlog_disp_drop, .disp_rep = rxlog_disp_rep, .locked = st.solid && st.lev_ok, .pal = pal,
                              .gain = cur_gain, .weak = st.weak_active, .cn_db = (float)st.cn_db, .amp = (float)st.amp};
        rxl_field(&s_);
    }
    if (sink.field) sink.field(u, luma, lines, pal, line_us, parity, no);
}
static char rxlog_note[256];
static void rxlog_opts(char *b, size_t n) {
    const int nm = narrow_env >= 0 ? (narrow_env == 1 ? 2 : narrow_env == 2 ? 1 : 0) : narrow_want;
    snprintf(b, n, "diversity %s, antenna %s, weak signal assist %s, fade hold %d ms, narrow filter %s, narrow colour %s, robust levels %s, click repair %s, low-signal sync %s, sample path %s, bandwidth code %d, radio image level %d, tuned %d kHz, LO %+d kHz, gain %s%s%s",
             div_want == 2 ? "PER LINE" : div_want == 1 ? "LAST-LINE PROBE" : "FRAME", ant_want == 1 ? "A" : ant_want == 2 ? "B" : "AUTO",
             weak_want ? "AUTO" : "OFF", hold_want, nm == 2 ? "ALWAYS" : nm == 1 ? "AUTO" : "OFF", ncol_want ? "ON" : "OFF", ws_rlev ? "AUTO" : "OFF",
             ws_cr ? "AUTO" : "OFF", ws_lowsync ? "ALWAYS" : "NARROW ONLY", sample_dma ? "DMA" : "STANDARD", cfg.bwcode, fw_level, cur_khz, lo_off_khz,
             fixed_gain < 0 ? "auto" : "fixed", rxlog_note[0] ? ", " : "", rxlog_note);
}
int  aa_rxlog_start(const char *path, const char *note) { snprintf(rxlog_note, sizeof rxlog_note, "%s", note ? note : ""); return rxl_start(path, NULL, AA_VER_, rxlog_opts); }
void aa_rxlog_stop(void) { rxl_stop(); }
int  aa_rxlog_active(void) { return rxl_active(); }
void aa_rxlog_display(uint64_t dropped, uint64_t repeated) { rxlog_disp_drop = dropped; rxlog_disp_rep = repeated; }

void aa_get_status(aa_status_t *o) {
    ardsp_stats_t st; dsp_stats(&st);
    memset(o, 0, sizeof *o);
    o->locked = picture_flag(&st); o->pal = st.pal; o->antenna = last_ant; o->cn_db = st.cn_db;
    o->amplitude = st.amp; o->clip_pct = st.clip_pct; o->gain = cur_gain;
    o->frames = r_frames; o->frames_lost = r_lost; o->blocks_dropped = r_dropped; o->lock_losses = st.hlost; o->fields = st.fields;
    o->narrow = rx_narrow; o->afc_khz = afc_khz; o->sample_path = sample_dma;
    o->weak_active = st.weak_active; o->held_frames = st.held_frames; o->lines_b_pct = r_lines ? 100.0 * (double)r_linesb / (double)r_lines : 0;
}

// ---- diagnostic capture (see the reader) ----------------------------------------------------------------------
int aa_diag_start(int frames) {
    if (frames < 1 || frames > 40000 || __atomic_load_n(&diag_state, __ATOMIC_ACQUIRE) != 0) return -1;
    const size_t cap = (size_t)frames * (32 + 32 * 253);            // (a frame has at most 253 stream lines)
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
    double lt = 0, lper = 0; int lfl = -1, lpal = 0; const int ltn = dsp ? ardsp_line_timing(dsp, &lt, &lper, &lfl, &lpal) : 0;
    float hfl = 0; int hval = 0, hpal = 0; double hpos = 0; const int holes = dsp ? ardsp_hole(dsp, &hfl, &hval, &hpal, &hpos) : 0;
    const int lat = getenv("AA_LSYNC_LAT") ? atoi(getenv("AA_LSYNC_LAT")) : 697, latoff = getenv("AA_LSYNC_OFF") ? atoi(getenv("AA_LSYNC_OFF")) : 30;
    const double at_us = getenv("AA_LSYNC_AT") ? atof(getenv("AA_LSYNC_AT")) : 2.2;
    const int nlines = getenv("AA_LSYNC_N") ? atoi(getenv("AA_LSYNC_N")) : 6;
    size_t o = 0;
#define DI(...) do { if (o < n) { const int k_ = snprintf(b + o, n - o, __VA_ARGS__); if (k_ > 0) o += (size_t)k_; } } while (0)
    DI("time: %.3f s since the engine's clock start (capture %.3f .. %.3f)\n", now_s(), diag_t0, diag_t1);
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
    { ardsp_stats_t st2; ardsp_stats(dsp, &st2);
      DI("reception tests: diversity %d (radio can: %d), weak signal assist %d (acting %d), fade hold %d ms (%llu frames held), reception log %d, stream lines from B %.1f %%\n",
         div_want, fw_level >= 2, weak_want, st2.weak_active, hold_want, (unsigned long long)st2.held_frames, rxl_active(), r_lines ? 100.0 * (double)r_linesb / (double)r_lines : 0.0);
      DI("narrow filter: want %d (AA_NARROW %d), now %s (code %d / %d), level C/N %.1f dB, switches %d; AFC %+d kHz (%d moves, %s); noise ref A %.1f (%d) B %.1f (%d); chain amp A %.1f B %.1f; stalled-step restarts %d; demodulator level moves %llu%s\n",
         narrow_want, narrow_env, rx_narrow ? "NARROW" : "wide", narrow_code, wide_code, narrow_cn, narrow_switches, afc_khz, afc_moves, afc_on ? "on" : "off",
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
