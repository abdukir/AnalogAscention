// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// analogascention: the reference application. Engine (engine/) + HDMI output through DRM/KMS + front keys + the
// on-screen menu (ui/).
//   analogascention [-W width -H height -R hz] [-t seconds] [-v] [-q] [-n] [-g gain] [-j workers] [-m mode] [-c settings-file]
// Quiet by default (start-up, lock acquired / lost, settings and recordings, errors); -v or AA_VERBOSE=1: also a status
// line a second and the demodulator's debug messages (-q: without the status line).
// Debug hooks, only with AA_DEBUG_HOOKS=1 (files /tmp/analogascention-NAME, see the functions below): snap, cmd, key,
// osd (output), invert, parity, bob, lowlat; the engine's rec, req, gain. (cmd "fields N": the Field display for a run)
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/netlink.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/statvfs.h>
#include <sys/syscall.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>
#include "../engine/aa_engine.h"
#include "../engine/aa_latdbg.h"
#include <drm/drm.h>
#include <sys/ioctl.h>
#include "../ui/ui.h"
#include "audio.h"
#include "board.h"
#include "drmout.h"
#include "dvr.h"
#include "usbvideo.h"
#include "fieldout.h"
#include "modepick.h"
#include "vlock.h"
#include "lowmargin.h"
#include "fusionsel.h"

static drmout_t out; static volatile int have_out, out_open;    // out_open: the card is open (a screen may come later)
static int xmap[4096];
static int first_active_ntsc = 20, first_active_pal = 22;
static int use_plane, invert, cli_invert, lowlat;
static volatile int plane_vis;                     // rows of the source rectangle on screen
static volatile int plane_w = AA_COLS;            // width of the source rectangle on screen (a recording: 640)
static volatile int playing;                       // a recording is on screen: the live fields are not drawn
static volatile int menu_invert, menu_lowlat, menu_low;   // (Display: 1 LOWEST DELAY, 2 LOW DELAY)
static volatile int parity_flip, pic_mirror, pic_flip;                  // mirror: left-right, flip: upside down (menu)
// Field display (PICTURE > SCREEN > Field display, app/fieldout.h): FO_STEADY (2, the default) = the newest field
// woven with the one before, the newest alone where they disagree (a still scene and OSD stay still whatever the
// camera and the OSD chip do with the half line, moving parts do not comb); FO_SAME_ROWS (0, STEADY OSD) = both fields
// on the same rows (an OSD written on the same lines of both fields stays still; a true-interlace camera's picture
// moves by half a row from field to field); FO_BOB (1, STEADY PICTURE) = each field at its own height (bob, as a CRT
// or a goggle shows them: such a camera's picture stays still, such an OSD moves by half a row). For a run: the debug
// hook "bob" (present = STEADY PICTURE), the debug command "fields N" (cmd_if_asked).
static volatile int menu_fields = FO_STEADY, cmd_fields = -1, field_mode = FO_STEADY;
static volatile int last_field_odd;                // the line count of the last field was odd (the long field, the lower one)
static fo_t fo; static int fo_ok;                  // (the field before, for STEADY: the tracking thread's)
static volatile int fo_mode_was = -1;              // (the mode the last field was drawn in: a change starts STEADY afresh)
static volatile double copy_ms_sum, copy_ms_max; static volatile unsigned long copy_n;   // the field's copy into the plane (display_report)
static const char *field_name(int m) { return m == FO_STEADY ? "STEADY" : m == FO_BOB ? "STEADY PICTURE" : "STEADY OSD"; }
static volatile int dvr_pause_on_loss, sig_locked = 1;                   // DVR setting "when signal is lost: pause"
static volatile int field_pal;                     // the standard of the fields coming in (without a lock: NTSC snow,
                                                   // while the status may still say PAL from the last lock)
static uint8_t *diag_pic; static volatile int diag_pic_want, diag_pic_lines;   // diagnostic capture: one field's luma

// ---- picture buffers and the display thread -------------------------------------------------------------------
// Flip mode. Three buffers: the one on screen (scr), the one committed for the coming vblank (queued), and the
// newest complete picture not yet committed (ready); a field is always copied into a buffer that is none of these,
// so nothing is ever written into a buffer that is on screen or about to be. The display thread wakes a fixed time
// (AA_FLIP_LEAD_US, 700 us) before each vblank and commits the newest complete picture; a picture that is overtaken
// before that is dropped (counted), a refresh without a new picture repeats the one before (counted). (Before: one
// blocking SETPLANE per field, issued when the field came; a field that came while the thread still waited for the
// previous vblank was copied into the buffer being latched, and with a source faster than the display half the
// fields were never shown.)
// Lowest-delay mode: the lines are written into the buffer on screen as they come, luma and colour.
static pthread_mutex_t disp_m = PTHREAD_MUTEX_INITIALIZER; static pthread_cond_t disp_c;   // (monotonic: mono_conds)
static volatile int scr, prev_scr = -1, queued = -1, ready = -1, older = -1, writing = -1;   // older: the complete one before ready
static int bvis[DRMOUT_NBUF], bw[DRMOUT_NBUF];     // rows, width (0 = live, AA_COLS) of the picture in each buffer
static int64_t bready_t[DRMOUT_NBUF];              // when it became complete
static volatile unsigned long flips, fields_in, fields_dropped, refr_repeat, deadline_missed;
static volatile int64_t last_field_t;              // (a field came recently: a refresh without one is a repeat)
static volatile int show_req, show_req_vis;        // put buffer scr up again with this many rows (lowest-delay mode)
static void display_report(const char *what);
// Flip mode, STEADY: the rows as they come (AA_FLIP_ROWS=1; off by default: the whole field at its end). The field
// goes into the buffer being filled while it comes in (fieldout.h fo_inc_*: the rows as the lowest-delay mode writes
// them, into a hidden buffer), so that at its end only what is not as it was written is done again (a row the decoder
// did not hand out, the parity guessed wrong, a field lost: the whole field). The plane is the same byte for byte. The
// buffer is taken at the field's first row (buf_begin): with three buffers one is free then (on screen, the field
// before waiting for its vblank, this one). Measured on the box (DMA wide, 1080p59.94, the lock on, 60 s each,
// 2026-12-05): the field's end -> ready 0.62 -> 0.35 ms (the compare), but the tracking thread, busy at ~80 % of its
// core on DMA wide, then hands its lines out later (capture -> line in the buffer, row 259: p50 1.48 -> 1.62 ms, p99
// 3.5 -> 5.0 ms): the field complete no sooner in the median and later in the tail. Hence off.
static fo_inc_t finc; static int finc_ok, finc_b = -1, flip_rows;

// ---- the display mode ---------------------------------------------------------------------------------------------
// Chosen automatically (app/modepick.c: the screen's native size where it has the camera's rate, else 1920x1080, else
// 1280x720; the rate nearest the camera's field rate), or as asked: the menu's Resolution / Refresh rate (ops
// out_apply), the command line's -W / -H / -R (they win over the menu's stored mode for that run), the debug hook
// "mode". Set by the display thread only (it owns the planes): others post a request. The kernel's mode list is
// read again on a hot-plug (watch_thread); the mode is then picked again and everything that follows it re-made (the
// primary buffer, the menu buffers and their scaling, the picture's placement, the display lock) without stopping
// the receiver.
static pthread_mutex_t modes_m = PTHREAD_MUTEX_INITIALIZER;     // out.modes / edid while the display thread probes
static pthread_mutex_t osd_m;                                   // the menu buffers (priority inheritance: see main)
static volatile int osd_gen, out_gen, mode_gen;   // menu buffers re-made; the mode list changed; the mode changed
static volatile int cur_w, cur_h, cur_mhz;         // the mode in use (for the menu)
static mp_sel_t user_sel;                          // the wish (0 = automatic), as last applied
static int cli_sel, mode_by_std = 1, menu_cap_w = 1280, menu_cap_h = 720, max_clock_khz, auto_max_w = 2560, auto_max_h = 1600;
static volatile int ui_list_read;                  // the menu just read the list: its next out_apply is its stored mode
static volatile int hp_pending, hp_from_event, redetect_req;    // a hot-plug to handle; it came from the kernel; re-detect asked
static int redetect_done_gen = -1;                 // (re-detect at most once per screen change)
// The screen's EDID (app/edid.c), read again with every probe: the automatic mode and Refresh Sync (AUTO) go by what the
// screen lists (app/modepick.c mp_flags: AR glasses that list 60 / 90 / 120 Hz only get one of those, with a fixed frame
// length) and by the latency model (mp_model_us: 120 Hz where listed, a field shown twice but scanned out in half the
// time). AA_HDMI_AUTO=0: as before 0.1.0-beta7 (the kernel's list as it is, the camera's rate first, Refresh Sync by its
// setting alone).
static edid_info_t scr_edid;                       // (under modes_m)
static int hdmi_auto = 1;
static volatile int rs_menu = 2;                   // SIGNAL > Refresh Sync: 0 off, 1 on, 2 AUTO (by the screen)
static volatile int vl_force = -1;                 // debug hook "lock N": the lock held at N (-1: by the setting)
static char disp_why[128], scr_name[24];           // the menu's SYSTEM > Screen: why this mode and Refresh Sync; the screen's name
static pthread_mutex_t why_m = PTHREAD_MUTEX_INITIALIZER;
static void edid_refresh(void) {                   // (under modes_m, after a probe)
    if (out.edid_len >= 128) edid_parse(out.edid, (size_t)out.edid_len, &scr_edid); else memset(&scr_edid, 0, sizeof scr_edid);
    pthread_mutex_lock(&why_m); snprintf(scr_name, sizeof scr_name, "%s", !out.connected ? "none" : scr_edid.valid ? (scr_edid.name[0] ? scr_edid.name : scr_edid.mfg) : "no EDID"); pthread_mutex_unlock(&why_m);
}
static pthread_mutex_t rq_m = PTHREAD_MUTEX_INITIALIZER; static pthread_cond_t rq_c;   // (monotonic: mono_conds)
// (flight safety) the timed waits on the monotonic clock: on the wall clock, set back while running (the box has no
// clock battery; time from a phone, GPS or the network), the display thread's 100 ms wait lasted as long as the step
static void mono_conds(void) {
    pthread_condattr_t a; pthread_condattr_init(&a); pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&disp_c, &a); pthread_cond_init(&rq_c, &a); pthread_condattr_destroy(&a);
}
static struct { mp_sel_t sel; unsigned seq, done; int result, repick; } rq;   // mode requests to the display thread
static int64_t now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec; }
// a buffer to fill (under disp_m): neither on screen, nor committed, nor the newest complete one. If none is free,
// the newest complete one is taken (its picture is dropped). -1: no buffer at all (only with fewer than three).
static int buf_begin(void) {
    pthread_mutex_lock(&disp_m);
    int b = -1;
    for (int k = 0; k < out.nbuf && b < 0; k++) if (k != scr && k != queued && k != ready && k != older) b = k;
    if (b < 0 && older >= 0) { b = older; older = -1; fields_dropped++; }
    if (b < 0 && ready >= 0) { b = ready; ready = -1; fields_dropped++; }
    if (b < 0) fields_dropped++;
    writing = b;
    pthread_mutex_unlock(&disp_m);
    return b;
}
static void buf_end(int b, int vis, int w) {      // b is complete: it is the newest picture now
    pthread_mutex_lock(&disp_m);
    if (ready >= 0) { if (older >= 0) fields_dropped++; older = ready; }   // (the one before is kept for the guard below)
    ready = b; writing = -1; bvis[b] = vis; bw[b] = w; bready_t[b] = now_ns();
    pthread_cond_signal(&disp_c);
    pthread_mutex_unlock(&disp_m);
}
// The guard at the commit deadline. Fields come at a phase that drifts slowly against the refresh (the 59.94 Hz
// camera against a 60 Hz display, the 60.05 Hz snow against either); while their phase is near the deadline, the
// pipeline's jitter (sd ~0.3 ms) puts some before it and some after: one shown a refresh late, the next one
// overtaking it - a dropped and a repeated field, a burst of them each time the beat brings the phase across. So the
// display thread follows the fields' mean phase (x: complete-time less the deadline, an average), and while it is
// within AA_FLIP_GUARD_US (1200 us) of the deadline it commits only fields complete a guard before that mean: those
// fields all go a refresh later, consistently, and the beat costs one drop (or one repeat) instead of a burst.
// (The mean is quick, a fifth of each new phase: the snow drifts 32 us a field against 59.94 Hz, and a slower mean lags
// the fields by up to 0.6 ms, half the guard: 0.47 % dropped against the 0.19 % the rates force, measured.)
// (Not while the display lock holds the phase: it keeps the fields well before the deadline.)
static struct { int have, late; double x; int64_t last_t; unsigned long held; } fg;

// ---- LOW DELAY (Display: LOW DELAY; docs/LATENCY.md "Low delay: racing the beam without tears") -------------------
// A field's rows go into the buffer on screen as they come (as LOWEST DELAY writes them), but only while that cannot
// tear: every row has to be written after the beam passed it in one refresh and before it comes to it in the next, so
// each refresh shows one whole field. The time from a row's write to the beam's next arrival there is measured for
// every row (the vblank's time from the display thread, the mode's timing, the picture's place on screen); a field is
// raced when the median of the last five fields' first rows lies in the safe window: at least the margin below less
// 1 ms before the beam (less 2.5 ms to stay; never under 1.5 / 0.5 ms), and not so far before it that the rows, which come faster than the display scans them (240 rows in
// 15.25 ms against 16.0 ms at 1080p), catch up with the beam of the refresh before (2.5 ms short of that; 1.5 ms to
// stay). Outside the window the field is shown whole at its end, as TEAR-FREE does (flip), and the change between the
// two is made at a field's first row, into the buffer the last whole field went to. Refresh Sync holds the display in
// step with the camera (the lock's lowest-delay reference: the top row's write), with a margin that follows how far a
// field's latest row falls behind its first rows' usual place (the most of the last minute's fields + 0.5 ms, 2 .. 10
// ms: the top row's lateness alone is 2 ms short, box 2026-12-06; LOWEST DELAY: the top row's 99th percentile + 0.25
// ms, 0.6 .. 3 ms), so the rows sit a few ms before the beam and stay there; without Refresh Sync the phase drifts through the window and the flip
// regime by itself. A row later than the margin is not a tear line but a strip of the field before for one refresh
// (counted: "rows late"). Not raced: a screen not at the camera's rate, the picture upside down or zoomed, fewer than
// three buffers. Tests: AA_LOW=1 (as the menu's LOW DELAY for a run), the debug hook "low"; AA_LOW_Q / AA_LOW_GUARD_US
// / AA_LOW_MAX_US (the margin's percentile, guard and limit), AA_LOW_MARGIN_US (a fixed margin); AA_LOW_FAST=1 and
// AA_LOW_MIN_US / AA_LOW_START_US / AA_LOW_INIT_US / AA_LOW_NMIN (the floor, start edge, first margin and settle sized for
// the fast decoder's rows: below).
static volatile int low_on;                        // LOW DELAY asked and possible (app_poll)
static volatile int racing, race_buf = -1;         // (tracking thread) this field's rows go to the screen; into this buffer
static volatile int64_t beam_v0; static volatile double beam_P;   // the last vblank and the refresh (display thread)
static struct {
    int started, refs0, n, have_min; double s0r[5], med, s0, fmin; int flate;
    unsigned long raced, flipped, starts, stops, fields_late, rows_late, hist[40]; double min_ms;   // (since the start; hist: the field's least time to the beam, 0.25 ms bins)
} lw;
static lm_t lm;                                    // the margin: how far a field's latest row fell behind its first rows' usual place (app/lowmargin.c)
static volatile double low_margin_ns = 8500e3;     // what the lock's lowest-delay margin is to be (tracking thread -> display thread)
static double low_q = -1, low_guard_ns, low_max_ns, low_fix_ns;
// The margin's floor, the start window's early edge, the margin to start from and the fields before it follows them
// were sized for the classic decoder (its rows: capture -> row p50 1.5, p99 3.2 ms, with stalls). The fast decoder hands
// rows out at 0.42 ms p50 / 0.55 ms p99 and, raced at 1080p50 (box, 2026-12-16, explore/display/e1), a field's latest
// row fell at most 0.81 ms (p99.9 0.49) behind its first rows' usual place: the 2 ms floor left 1.2 ms unused.
// The fast sizing takes them from that lateness instead (AA_LOW_FAST, on by default since 2026-12-16; AA_LOW_FAST=0:
// the classic values below; each also on its own):
//   AA_LOW_MIN_US    the floor (2000; FAST 1000)
//   AA_LOW_START_US  the start window's early edge (1500; FAST: the margin less 0.4 ms, 0.6 .. 1.5 ms), so that a margin
//                    under 1.5 ms can still start a race (with 1500 the first rows held at the margin never enter it)
//   AA_LOW_INIT_US   the margin until the fields' own lateness is known (8500; FAST 3000)
//   AA_LOW_NMIN      fields before the margin follows their lateness (300 = 6 s at 50 Hz; FAST 100)
//   FAST also moves the lock's margin toward the wanted one from the start (20 us a refresh), not after the lock's own
//   300 references (vlock.c margin_adapt): settled in ~4 - 6 s after the picture locks instead of ~13 - 15.
static int low_fast; static double low_min_ns = 2000e3, low_start_ns = 1500e3; static unsigned low_nmin = 300;
// What may enter the margin, and its window (app/lowmargin.h; 2026-12-17, box e6p B2: after a channel blip the gentle
// lock stayed "in step" through its 3 s hold, fields of the breaking picture read 5 - 10 ms of lateness, and the margin
// sat at its 10 ms limit for the 72 s of the window - 11 ms instead of 2.2): a field's lateness counts only from a steady
// picture, AA_LOW_QUIET_MS (1000) after a disturbance (a first row jumped over AA_LOW_JUMP_US, 1000, fields lost, the
// mode or standard changed, the picture's lock lost, Refresh Sync not in step), held back AA_LOW_HOLD (5) fields; the
// margin is the most of the last AA_LOW_WIN fields (1500 = 30 s at 50 Hz; 3600 with AA_LOW_FAST=0).
static volatile int vl_pic_locked;                 // (display thread, vl_tick) the engine's picture lock
static void low_env(void) {
    if (low_q >= 0) return;
    const char *q = getenv("AA_LOW_Q"), *g = getenv("AA_LOW_GUARD_US"), *mx = getenv("AA_LOW_MAX_US"), *fx = getenv("AA_LOW_MARGIN_US");
    low_fast = !(getenv("AA_LOW_FAST") && atoi(getenv("AA_LOW_FAST")) <= 0);   // (on by default since the bench of 2026-12-16; AA_LOW_FAST=0: the classic sizing)
    const char *mn = getenv("AA_LOW_MIN_US"), *st = getenv("AA_LOW_START_US"), *in = getenv("AA_LOW_INIT_US"), *nm = getenv("AA_LOW_NMIN");
    low_min_ns = (mn ? atof(mn) : low_fast ? 1000.0 : 2000.0) * 1e3; if (low_min_ns < 300e3) low_min_ns = 300e3;
    low_start_ns = st ? atof(st) * 1e3 : low_fast ? -1 : 1500e3;          // (-1: from the margin, low_start())
    low_nmin = nm ? (unsigned)atoi(nm) : low_fast ? 100u : 300u; if (low_nmin < 20) low_nmin = 20; if (low_nmin > LM_N) low_nmin = LM_N;
    lm_init(&lm, low_fast);
    { const char *w = getenv("AA_LOW_WIN"), *h = getenv("AA_LOW_HOLD"), *j = getenv("AA_LOW_JUMP_US"), *qm = getenv("AA_LOW_QUIET_MS");
      if (w) lm.win = (unsigned)atoi(w);
      if (lm.win < 100) lm.win = 100;
      if (lm.win > LM_N) lm.win = LM_N;
      if (low_nmin > lm.win) low_nmin = lm.win;
      if (h) lm.hold = atoi(h) < 0 ? 0u : (unsigned)atoi(h);
      if (lm.hold > LM_HOLD_MAX) lm.hold = LM_HOLD_MAX;
      if (j) lm.jump_ns = atof(j) * 1e3;
      if (qm) lm.quiet_ns = (int64_t)(atof(qm) * 1e6); }
    low_guard_ns = (g ? atof(g) : 500.0) * 1e3; low_max_ns = (mx ? atof(mx) : 10000.0) * 1e3; low_fix_ns = fx ? atof(fx) * 1e3 : 0;
    if (in || low_fast) low_margin_ns = (in ? atof(in) : 3000.0) * 1e3;
    if (low_fix_ns > 0) low_margin_ns = low_fix_ns;
    if (low_fast || mn || st || in || nm)
        fprintf(stderr, "app: display: low delay margin from the rows' lateness: floor %.2f ms, start window from %s, %.2f ms to start, following after %u fields%s\n",
                low_min_ns / 1e6, low_start_ns < 0 ? "the margin less 0.4 ms" : st ? "AA_LOW_START_US" : "1.5 ms", low_margin_ns / 1e6, low_nmin, low_fast ? " (AA_LOW_FAST)" : "");
    double lq = q ? atof(q) : 1.0; if (lq < 0.5) lq = 0.5; if (lq > 1) lq = 1;
    lm.nmin = low_nmin; lm.q = lq; lm.guard_ns = low_guard_ns; lm.min_ns = low_min_ns; lm.max_ns = low_max_ns;
    __atomic_thread_fence(__ATOMIC_RELEASE); low_q = lq;                    // (last: low_q >= 0 says the rest is set)
}
// the start window's early edge (ns): fixed, or (AA_LOW_FAST) the margin less 0.4 ms, 0.6 .. 1.5 ms
static double low_start(void) { if (low_start_ns >= 0) return low_start_ns; const double s = low_margin_ns - 400e3; return s < 600e3 ? 600e3 : s > 1500e3 ? 1500e3 : s; }
static int cmp_dbl(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

// ---- the Display by the screen, while nobody chose one (AA_DISPLAY_AUTO; 2026-12-16) -------------------------------
// The menu's Display keeps its stored default (TEAR-FREE, 0: written to every settings file, the menu's tests and
// pictures unchanged). While the user never chose a Display - the stored value is 0 and no marker file
// "<settings file>.display" says it was picked in the menu (written when the Display row is changed, so a TEAR-FREE
// picked by hand stays TEAR-FREE) - the receiver goes by the screen:
//  - the screen's EDID read, the mode at the camera's own rate (one refresh a field) and Refresh Sync on there (its
//    AUTO rule: a VRR / multisync screen, or a fixed-rate one with a detailed timing at the camera's rate; or ON):
//    LOWEST DELAY with the lock (box 2026-12-16, 1080p50 PAL, fast decoder: 1.7 ms median, 2.1 ms p99 capture -> HDMI
//    out, 0 of 598 captured frames with two fields), and whole fields while the lock is not in step (it pulls in, a
//    channel change, a lost picture): out of step over 100 ms -> whole fields from the next field on, back after 1 s
//    in step. The lock keeps following the top row's write meanwhile (as LOW DELAY's does), so the switch back costs
//    no new pull-in.
//  - else (no EDID, a fixed 100 / 120 Hz screen, Refresh Sync OFF or refused, the picture upside down - its rows would
//    be written against the beam's direction): TEAR-FREE.
// The automatic mode choice then prefers the camera's rate where Refresh Sync is allowed (as LOW DELAY's does), only
// among the modes the screen's EDID lists. No new HDMI timing: the same modes and the same frame-length writes that
// TEAR-FREE with Refresh Sync AUTO makes on that screen today; only which listed mode wins can differ (a multisync
// screen listing 100 Hz: 50 + lock instead of 100 + lock). AA_DISPLAY_AUTO=0: as before (the stored value as it is);
// =1: LOWEST DELAY as described above; =2 (the default): LOW DELAY instead - rows raced a margin ahead of the beam, whole
// fields by itself when they cannot be (box 2026-12-16, PAL 1080p50, fast decoder, AA_LOW_FAST sizing: 2.2 ms median,
// 2.5 ms p99, 0 late rows; LOWEST DELAY 1.7 ms but a thin strip of the field before in ~0.4 % of the captured
// refreshes, none with LOW DELAY): 0.5 ms more for no strips.
static const char *conf_path;                      // (the settings file: main)
static int disp_auto_env = 2;                      // AA_DISPLAY_AUTO (2: LOW DELAY by the screen, the default; 1 LOWEST DELAY; 0 off)
static volatile int disp_user = -1;                // the Display was chosen by the user: 1; 0 not; -1 not known yet (no menu yet)
static volatile int auto_state;                    // 0 not by the screen, 1 LOWEST DELAY (lock in step), 2 whole fields meanwhile
static volatile int lowlat_user, lowlat_hook, lowlat_want;   // the menu's / the debug hook's LOWEST DELAY; what lowlat is to be
static volatile unsigned long auto_falls;          // (by the screen: falls back to whole fields)
static int disp_marker(int wr) {                // the marker "<settings file>.display": exists? / write it
    if (!conf_path || !*conf_path) return 0;
    char p[600]; snprintf(p, sizeof p, "%s.display", conf_path);
    if (!wr) return access(p, F_OK) == 0;
    const int fd = open(p, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) { fprintf(stderr, "app: display: %s: %s\n", p, strerror(errno)); return 0; }
    static const char m[] = "the Display was picked in the menu: kept as stored (no Display by the screen)\n";
    const ssize_t w = write(fd, m, sizeof m - 1); (void)w; fsync(fd); close(fd);
    return 1;
}
// by the settings: may the Display go by the screen now
static int auto_allowed(void) { return disp_auto_env > 0 && disp_user != 1 && !lowlat_hook && hdmi_auto && scr_edid.valid; }
// AA_DISPLAY_AUTO=2 (the default): LOW DELAY where Refresh Sync runs at the camera's rate in the mode in use
// (modepick.c mp_by_screen, the rule tested on the PC), else whole fields (TEAR-FREE)
static volatile unsigned char cur_mode_f;          // (vl_auto) the mode in use's MP_* flags
static volatile int pic_cam_mhz;                   // (app_poll) the last locked picture's nominal rate (0: none yet; the snow's
                                                   // standard does not count, so NO SIGNAL does not switch the Display)
static int by_screen_low(void);

// ---- display lock (Refresh Sync; AA_VSYNC_LOCK) -------------------------------------------------------------------
// app/vlock.c: the display's refresh held in step with the camera through the board's frame_length hook (RK3568: VOP2
// DSP_VTOTAL_VS_END, as fpvOS's kestrel-gnd Refresh Sync writes it). Each field gives a reference time: in the
// lowest-delay mode when the top row of the picture was written, in flip mode when the field was complete; the
// display thread hands them to vlk_step once per refresh (also with the lock off: they give the camera's rate). On
// from the menu (SIGNAL > Refresh Sync), or for one run with AA_VSYNC_LOCK=1 (while a picture is locked) / 2 (also on
// the free-running snow: a test) / 0, which wins over the menu. Released (the mode's own frame length, then the
// register as the driver had it) when there is nothing to follow for 0.5 s, before a mode change (and taken again for
// the new mode), when switched off, and on exit.
#define VL_REFS 128
static volatile int64_t vl_ref[VL_REFS]; static volatile unsigned vl_ref_w, vl_kind_from; static volatile int vl_kind = -1;   // 0 lowest-delay, 1 flip
static vlock_t vk; static unsigned vl_ref_r; static int vl_ready;
static volatile int vl_mode;                       // 0 off, 1 while a picture is locked, 2 also on the snow
static volatile int vl_style_req = -1, vl_pull_req;   // debug hook "lockstyle S [PULL]": a style (and pulling-in span) for the lock, from the next refresh
static int vl_env = -1, can_lock;                  // AA_VSYNC_LOCK as given (-1: not given); the board can do it
// Refresh Sync is on by default and in the menu (since 2026-12-05): without it the display's vblank sits at whatever
// phase the camera's fields happen to have against it (59.94 Hz both: it moves by a few ms a minute), and a field
// waited 15.6 ms (median) for the vblank that showed it in the morning's run, against ~2.5 ms in step. On the one
// monitor it was looked at before (ASUS VG27AQ5A, 2026-11-28) it made the picture and the menu flicker: the row's help
// says to turn it off then. AA_VSYNC_LOCK_MENU=0: as before 2026-12-05 (the row hidden, a stored "vsync_lock" not
// applied, the lock off unless AA_VSYNC_LOCK); AA_VSYNC_LOCK in the environment wins over the menu for a run.
static int lock_menu(void) { const char *e = getenv("AA_VSYNC_LOCK_MENU"); return !e || atoi(e) != 0; }
static void vl_ref_push(int kind, int64_t t) {
    if (kind != vl_kind) { vl_kind = kind; vl_ref_w += VL_REFS; vl_kind_from = vl_ref_w; }   // (a jump of a whole ring: the step starts over)
    vl_ref[vl_ref_w % VL_REFS] = t; __atomic_store_n(&vl_ref_w, vl_ref_w + 1, __ATOMIC_RELEASE);
}
static double line_ns(void) { return out.mode.clock ? out.mode.htotal * 1e6 / out.mode.clock : 22222.2; }
static void vl_log(const char *s) { fprintf(stderr, "%s\n", s); }
static void vl_mode_to_lock(void) {               // the mode in use -> the lock (released; its limits for this mode)
    const vlk_mode_t m = {(int)out.mode.clock, out.mode.htotal, out.mode.vtotal, out.mode.vsync_start, out.mode.vsync_end, out.dst_y};
    vlk_set_mode(&vk, &m);
}
static void vl_auto(void);
static void vl_init(void) {
    const char *e = getenv("AA_VSYNC_LOCK");
    vl_env = e ? atoi(e) : -1;
    vlk_setup(&vk, NULL, vl_log);
    vk.margin_ns = (getenv("AA_VSYNC_MARGIN_US") ? atof(getenv("AA_VSYNC_MARGIN_US")) : 1300.0) * 1e3;
    vk.margin_flip_ns = (getenv("AA_VSYNC_FLIP_MARGIN_US") ? atof(getenv("AA_VSYNC_FLIP_MARGIN_US")) : 1800.0) * 1e3;
    vk.maxl_env = getenv("AA_VSYNC_MAXLINES") ? atoi(getenv("AA_VSYNC_MAXLINES")) : 0;
    // the margins follow the fields' lateness (vlock.c "the margin"), unless given; AA_VSYNC_ADAPT=0: the fixed ones
    vk.adapt = !getenv("AA_VSYNC_MARGIN_US") && !getenv("AA_VSYNC_FLIP_MARGIN_US") && !(getenv("AA_VSYNC_ADAPT") && atoi(getenv("AA_VSYNC_ADAPT")) == 0);
    if (vk.maxl_env < 0) vk.maxl_env = 0;
    if (vk.maxl_env > 20) vk.maxl_env = 20;
    // how the lines move (vlock.c "the style", 2026-12-05 evening: an Adaptive-Sync screen flickered with the classic
    // one): AA_VSYNC_STYLE 0 classic, 1 gentle (the default), 2 smooth; their limits AA_VSYNC_SLEW (lines of change from
    // one refresh to the next, 0 = any), AA_VSYNC_STEPLINES / AA_VSYNC_PULLLINES (around the rate's own frame, in step /
    // pulling in), AA_VSYNC_HOLD_MS (the rate kept with nothing to follow), AA_VSYNC_BAND_US (gentle's band)
#define VL_ENV_I(name, field, lo, hi) do { const char *x_ = getenv(name); if (x_) { const int v_ = atoi(x_); vk.field = v_ < (lo) ? (lo) : v_ > (hi) ? (hi) : v_; } } while (0)
    VL_ENV_I("AA_VSYNC_STYLE", style, 0, 2);
    VL_ENV_I("AA_VSYNC_SLEW", slew, 0, 20);
    VL_ENV_I("AA_VSYNC_STEPLINES", span_step, 0, 20);
    VL_ENV_I("AA_VSYNC_PULLLINES", span_pull, 1, 20);
#undef VL_ENV_I
    if (getenv("AA_VSYNC_HOLD_MS")) vk.hold_ns = fmin(fmax(atof(getenv("AA_VSYNC_HOLD_MS")), 0), 60000) * 1e6;
    if (getenv("AA_VSYNC_BAND_US")) vk.band_ns = fmin(fmax(atof(getenv("AA_VSYNC_BAND_US")), 50), 3000) * 1e3;
    if (out_open && aa_board.frame_length && aa_board.frame_length->open(out.crtc_index) == 0) { can_lock = 1; vk.hw = aa_board.frame_length; }
    else if (vl_env > 0) fprintf(stderr, "app: display lock: %s: off\n", aa_board.frame_length ? "not available" : "this board has no frame length control");
    if (vl_env >= 0) vl_mode = can_lock ? vl_env : 0;
    else if (can_lock && lock_menu()) vl_mode = 1;     // (the menu's default; its stored setting follows when the menu starts)
    vl_ready = 1;
    if (have_out) { vl_mode_to_lock(); vl_auto(); }
}
// once per refresh, just after the vblank (display thread)
static void vl_tick(uint32_t seq, int64_t v0) {
    static int mode_was;
    if (!can_lock) return;
    if (vl_style_req >= 0) {                       // (let go in the old style's way, then on in the new one)
        vlk_release(&vk, 0); vk.style = vl_style_req; if (vl_pull_req > 0) vk.span_pull = vl_pull_req;
        vl_style_req = -1; mode_was = -1;         // (the "on" lines again, with the style)
    }
    if (vl_mode != mode_was) {
        if (!vl_mode) { vlk_release(&vk, 0); fprintf(stderr, "app: display lock off\n"); }
        else fprintf(stderr, "app: display lock on (%s), margins %.0f us (lowest delay) / %.0f us (flip)%s, at most +%d / -%d lines a frame\n", vl_mode == 2 ? "also on the snow" : "while a picture is locked",
                     vk.margin_ns / 1e3, vk.margin_flip_ns / 1e3, vk.adapt ? " to start, then as late as the fields come" : "", vk.dmax, vk.dmin);
        if (vl_mode && vk.style)
            fprintf(stderr, "app: display lock style %s: the rate's own lines +-%d in step%s, +-%d pulling in, at most %d line%s of change a refresh, the rate kept %.1f s with nothing to follow, let go a line a refresh\n",
                    vk.style == 1 ? "gentle" : "smooth", vk.span_step, vk.style == 1 ? " (none while the error is in its band)" : "", vk.span_pull, vk.slew, vk.slew == 1 ? "" : "s", vk.hold_ns / 1e9);
        else if (vl_mode) fprintf(stderr, "app: display lock style classic (AA_VSYNC_STYLE=0)\n");
        mode_was = vl_mode;
    }
    {   // LOW DELAY: the lowest-delay margin is the one the fields' latest rows ask for (low_need), not the top row's
        static int low_was = -1; const int lo = low_on;
        if (lo) {
            low_env();
            if (lo != low_was && (vk.adapt || low_fix_ns > 0)) vk.margin_ns = low_margin_ns;
            vk.adapt_min_ns[0] = vk.adapt_max_ns[0] = low_margin_ns;      // (the lock moves its margin there by 20 us a refresh)
            if (low_fix_ns > 0 || !vk.adapt) vk.margin_ns = low_fix_ns > 0 ? low_fix_ns : vk.margin_ns;
            else if (low_fast && vk.lnum < 300) {                         // (AA_LOW_FAST: before the lock's own margin_adapt runs)
                const double d = low_margin_ns - vk.margin_ns; vk.margin_ns += d > 20e3 ? 20e3 : d < -20e3 ? -20e3 : d;
            }
        } else if (low_was > 0) {
            vk.adapt_min_ns[0] = 600e3; vk.adapt_max_ns[0] = 3000e3;
            if (vk.adapt) vk.margin_ns = 1300e3;
        }
        low_was = lo;
    }
    aa_status_t st; aa_get_status(&st); vl_pic_locked = st.locked;
    const unsigned w = __atomic_load_n(&vl_ref_w, __ATOMIC_ACQUIRE);
    if (w - vl_kind_from < w - vl_ref_r) vl_ref_r = vl_kind_from;   // (the kind changed: from its first reference)
    if (w - vl_ref_r > 8) vl_ref_r = w - 8;
    int64_t refs[8]; int nr = 0;
    for (; vl_ref_r != w; vl_ref_r++) refs[nr++] = vl_ref[vl_ref_r % VL_REFS];
    const int fresh = nr > 0 || (w && now_ns() - vl_ref[(w - 1) % VL_REFS] < 100000000);
    vk.m.dst_y = out.dst_y;                        // (the picture's top line: it moves with the aspect setting)
    const vlk_in_t in = {seq, v0, now_ns(), refs, nr, vl_kind < 0 ? 1 : vl_kind, vl_mode && (vl_mode == 2 || st.locked) && fresh && !playing, field_pal};
    vlk_step(&vk, &in);
    if (aa_lat_on && vl_mode) {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_VLOCK);
        if (lr) { lr->v[0] = seq; lr->v[1] = v0; lr->v[2] = (int64_t)vk.e_med; lr->v[3] = vk.d; lr->v[4] = vk.Lt > 0 ? (int64_t)(vk.r_ns / vk.Lt * 1000) : 0;
                  lr->v[5] = vk.Lt > 0 ? (int64_t)(vk.I / vk.Lt * 1000) : 0; lr->v[6] = (int64_t)vk.Fh; lr->v[7] = vl_kind; lr->v[8] = vk.N | vk.state << 8; lr->v[9] = (int64_t)vk.p0; }
    }
}
// the camera's field rate for choosing a mode: as measured while a picture is locked (within 0.3 % of the standard's),
// else the standard's (59.94 / 50 Hz). Measured = a fit over at least 100 fields (~1.7 s). Live (2026-12-05, 21 of ~240
// logged runs since 2026-12-04) the menu's stored mode (1920x1080, rate automatic), applied ~1 s after the start, came
// while the estimate was a fit over the first 30 - 60 fields (vlock.c takes one from 30), whose field times jitter by
// the decoder's delays (the box: a fit over 101 fields read 59.985 Hz for a 59.94 camera): nearer 60.000 than 59.940
// Hz, so the display went to 60.000 Hz (a modeset of ~245 ms, the receiver losing 200 - 400 DMA frames behind it) for
// a camera measured at 59.944 Hz later in the same run. With the rate kept within mode_ctx's band as well, the
// stored mode's pick is the mode already up. AA_CAM_FIT_MIN: the fields (0: any fit, as before).
static volatile int rxlog_mode = 1;               // SIGNAL tests > Reception log: 0 off, 1 with recordings, 2 always (rxlog_poll)
static volatile int engine_up;                     // aa_start() has run (aa_get_status() needs the engine)
static int cam_mhz(void) {
    const int nom = field_pal ? 50000 : 59940;
    if (!engine_up) return nom;
    aa_status_t st; aa_get_status(&st);
    static int fit_min = -1; if (fit_min < 0) fit_min = getenv("AA_CAM_FIT_MIN") ? atoi(getenv("AA_CAM_FIT_MIN")) : 100;
    if (st.locked && vk.Fh > 0 && vk.fit_n >= fit_min) { const int m = (int)lround(1e12 / vk.Fh); if (abs(m - nom) * 333 < nom) return m; }
    return nom;
}

// ---- the display mode, set by the display thread -------------------------------------------------------------------
static void show_buffer(int b, int vis, int w) {   // (display thread) b on screen now; blocks until the vblank
    const int r = w ? drmout_plane_show_src(&out, b, w, vis) : drmout_plane_show(&out, b, vis);
    if (r == 0) { pthread_mutex_lock(&disp_m); if (b != scr) prev_scr = scr; scr = b; pthread_mutex_unlock(&disp_m); plane_vis = vis; plane_w = w ? w : AA_COLS; }
}
// The camera's rate for a pick, kept at the display's rate when that is in the camera's class and within 45 mHz of
// the camera's: 59.94 and 60 Hz are both NTSC's, and a modeset to the other one costs the receiver a stall (apply_mode)
// for a slower beat at best. A camera measured at 60.000 still gets 60 from 59.94; one at 59.94 keeps 59.94 through an
// estimate up to 0.075 % off (box 2026-12-05: a fit over 101 fields read 59.985 Hz, the camera 59.94). AA_CAM_KEEP_MHZ:
// the band (0 = none).
// Refresh Sync's setting as mp_flags takes it: 0 off, 1 on, 2 by the screen (AA_VSYNC_LOCK, no lock here: as given)
static int rs_setting(void) { return vl_force >= 0 ? vl_force > 0 : vl_env >= 0 ? (can_lock && vl_env > 0) : !can_lock || !lock_menu() ? 0 : rs_menu; }
// (under modes_m) fl: DRMOUT_MAXMODES flags for the mode list, filled when the EDID is used
static mp_ctx_t mode_ctx(unsigned char *fl) {
    int cam = cam_mhz();
    static int keep = -1; if (keep < 0) keep = getenv("AA_CAM_KEEP_MHZ") ? atoi(getenv("AA_CAM_KEEP_MHZ")) : 45;
    if (have_out && cur_mhz > 0 && mp_in_class(cur_mhz, field_pal ? 50000 : 59940, 1) && abs(cur_mhz - cam) <= keep) cam = cur_mhz;
    const int use = hdmi_auto && scr_edid.valid && fl;
    if (use) mp_flags(out.modes, out.nmodes, &scr_edid, rs_setting(), fl);
    // (the Display chosen, not what it is now: by the screen counts as LOW DELAY's choice - the camera's rate where
    // Refresh Sync is allowed, among the listed modes - so that whole fields meanwhile do not move the mode)
    const int ll = lowlat_user, lo = ll || menu_low || (auto_allowed() && rs_setting());   // (Refresh Sync OFF: by the screen is TEAR-FREE's choice)
    const mp_ctx_t c = {cam, lo, mode_by_std, max_clock_khz, auto_max_w, auto_max_h, use ? fl : NULL, use, ll}; return c;
}
static int pick_mode(const mp_sel_t *sel, struct drm_mode_modeinfo *m) {
    unsigned char fl[DRMOUT_MAXMODES];
    pthread_mutex_lock(&modes_m);
    const mp_ctx_t c = mode_ctx(fl);
    const int i = mp_pick(out.modes, out.nmodes, sel, &c);
    if (i >= 0) *m = out.modes[i];
    pthread_mutex_unlock(&modes_m);
    return i;
}
static void mode_snapshot(void) { cur_w = (int)out.w; cur_h = (int)out.h; cur_mhz = drmout_mode_mhz(&out.mode); mode_gen++; }
static void edid_str(const unsigned char id[10], int have, const char *name, char *b, size_t n) {
    if (!have) { snprintf(b, n, "no EDID"); return; }
    const unsigned mk = (unsigned)id[0] << 8 | id[1];
    snprintf(b, n, "%s%s%c%c%c product %04x", name && name[0] ? name : "", name && name[0] ? ", " : "", '@' + (mk >> 10 & 31), '@' + (mk >> 5 & 31), '@' + (mk & 31),
             (unsigned)id[2] | (unsigned)id[3] << 8);                  // (no serial number: the log goes into diagnostic captures)
}
static void log_screen(const char *what) {
    char d[96]; edid_str(out.edid_id, out.have_edid, out.sink_name, d, sizeof d);
    const int p = mp_preferred(out.modes, out.nmodes);
    fprintf(stderr, "app: display: %s: %s, %d modes, preferred %s%dx%d at %.3f Hz\n", what, d, out.nmodes, p < 0 ? "none, " : "",
            p < 0 ? 0 : out.modes[p].hdisplay, p < 0 ? 0 : out.modes[p].vdisplay, p < 0 ? 0.0 : drmout_mode_mhz(&out.modes[p]) / 1000.0);
    if (scr_edid.valid) {                              // (what it lists, once per screen: the summary, line by line)
        static char sm[6144]; edid_summary(&scr_edid, sm, sizeof sm);
        for (char *l = sm, *e; *l; l = e + 1) { e = strchr(l, '\n'); if (!e) break; *e = 0; fprintf(stderr, "app: edid: %s\n", l); }
        int mn, mx; const int vrr = edid_vrr_range(&scr_edid, &mn, &mx);
        unsigned char fl[DRMOUT_MAXMODES]; const int kind = mp_flags(out.modes, out.nmodes, &scr_edid, 2, fl);
        fprintf(stderr, "app: edid: kind: %s%s\n", kind == MP_SINK_VRR ? "follows a changing frame length (VRR)" : kind == MP_SINK_MULTI ? "multisync (a range over 50 and 60 Hz)" : "strict (fixed rates)",
                vrr ? "" : hdmi_auto ? "" : " (AA_HDMI_AUTO=0: not used)");
        (void)mn; (void)mx;
    }
}
// The modeset away from core 0. The display thread runs on core 0 at real-time priority above the tracking thread;
// a modeset that changes the HDMI pixel clock much (1440p <-> 1080p, 60 <-> 120 Hz) keeps its caller busy in the
// kernel for 60 .. 140 ms (measured on the box: 150 .. 360 blocks dropped by the receiver per such change, none for a
// change of 0.1 %), and on core 0 that starves the tracker. So for the modeset the thread moves to core 2 at normal
// priority, and back after it. AA_MODESET_CPUS: the cores for it as digits (default "2"); "0": as before (for comparing).
// The kernel (PREEMPT_VOLUNTARY) does not give the core back inside the modeset: whichever core it is on loses tens of
// milliseconds that not even a real-time thread can take. The receiver does not wait on the display thread (no lock is
// shared over the modeset); it only loses that core's time. Box 2026-12-05, 59.94 <-> 60 Hz at 1080p (a 0.1 % change,
// 200 - 260 ms each), DMA wide, receiver frames dropped per modeset: core 0 (the tracker's) 238 - 252 (59 ms of
// stream), cores 1 + 2 (the old default; core 1 is the DMA plan thread's, real-time, which then drops at the plan
// queue: 200 - 400 seen live) 38 - 91, core 2 alone (worker 2, not real-time) 38 - 96 and none at the plan queue,
// core 3 (the USB reader's) 123 - 131 and the radio's own stream lost. The 10 - 25 ms hole is bridged by the tracker
// (gap_coast, engine/ardsp.c) in DMA wide and narrow.
static void modeset_away(int away) {
    static cpu_set_t aff; static int pol, saved; static struct sched_param sp;
    const char *cpus = getenv("AA_MODESET_CPUS") ? getenv("AA_MODESET_CPUS") : "2";
    if (!strcmp(cpus, "0")) return;
    if (away) {
        if (pthread_getaffinity_np(pthread_self(), sizeof aff, &aff) || pthread_getschedparam(pthread_self(), &pol, &sp)) return;
        saved = 1;
        cpu_set_t set; CPU_ZERO(&set);
        for (const char *c = cpus; *c; c++) if (*c >= '0' && *c <= '3') CPU_SET(*c - '0', &set);
        struct sched_param z; memset(&z, 0, sizeof z);
        pthread_setschedparam(pthread_self(), SCHED_OTHER, &z);
        pthread_setaffinity_np(pthread_self(), sizeof set, &set);
    } else if (saved) {
        saved = 0;
        pthread_setaffinity_np(pthread_self(), sizeof aff, &aff);
        pthread_setschedparam(pthread_self(), pol, &sp);
    }
}
// a mode in place of the one in use, with everything that follows it: the menu buffers (their size and scaling), the
// picture's placement (aspect), the flip timing, the display lock. The receiver goes on meanwhile. 0 = set, -1 = the
// one before is kept.
static int apply_mode(const struct drm_mode_modeinfo *m) {
    if (out.mode_set && drmout_same_timing(m, &out.mode)) return 0;
    if (!use_plane && out.mode_set && (m->hdisplay != out.w || m->vdisplay != out.h)) { fprintf(stderr, "app: display: no size change without the planes (AR_NOPLANE)\n"); return -1; }
    const int64_t t0 = now_ns();
    aa_status_t s0; memset(&s0, 0, sizeof s0); if (engine_up) aa_get_status(&s0);
    vlk_release(&vk, 1);
    modeset_away(1);
    pthread_mutex_lock(&osd_m);                       // (the menu thread copies into the menu buffers under it)
    const int r = drmout_set_mode(&out, m);
    const int og = out.oplane ? drmout_osd_resize(&out, menu_cap_w, menu_cap_h) : 0;
    pthread_mutex_unlock(&osd_m);
    modeset_away(0);
    if (og) osd_gen++;
    if (use_plane) show_buffer(scr, plane_vis, plane_w == AA_COLS ? 0 : plane_w);
    for (uint32_t x = 0; x < out.w && x < 4096; x++) xmap[x] = (int)((uint64_t)x * AA_COLS / out.w);
    fg.have = 0; fg.late = 0;
    mode_snapshot();
    if (vl_ready) { vl_mode_to_lock(); vl_auto(); }
    aa_status_t s1; memset(&s1, 0, sizeof s1); if (engine_up) aa_get_status(&s1);
    fprintf(stderr, "app: display: %s (%.0f ms; camera %.3f Hz, %d fields fit; the receiver dropped %llu frames meanwhile)\n", r ? "that mode was refused; the one before is kept" : "mode changed",
            (double)(now_ns() - t0) / 1e6, cam_mhz() / 1000.0, vk.fit_n, (unsigned long long)(s1.blocks_dropped - s0.blocks_dropped));
    return r;
}
// the mode picked again for the wish in force (or automatically, when the screen lacks it), set if it differs
static void repick(const char *why) {
    struct drm_mode_modeinfo m;
    if (pick_mode(&user_sel, &m) < 0) { const mp_sel_t a = {0, 0, 0}; if (pick_mode(&a, &m) < 0) return; }
    if (out.mode_set && drmout_same_timing(&m, &out.mode)) return;
    fprintf(stderr, "app: display: %s: %ux%u at %.3f Hz\n", why, m.hdisplay, m.vdisplay, drmout_mode_mhz(&m) / 1000.0);
    if (apply_mode(&m) && aa_board.display && aa_board.display->redetect && redetect_done_gen != out_gen) {
        redetect_done_gen = out_gen; redetect_req = 1;   // (a mode the kernel lists but will not set: perhaps an old screen's list)
        fprintf(stderr, "app: display: asking the kernel to read the screen again\n");
    }
}
static int audio_on;
// the screen's first mode, the picture plane, the menu plane (at start, or when a screen comes later)
static int display_bringup(void) {
    struct drm_mode_modeinfo m;
    if (pick_mode(&user_sel, &m) < 0) {
        if (user_sel.w || user_sel.h || user_sel.mhz) fprintf(stderr, "app: display: %dx%d at %.3f Hz is not offered: chosen automatically\n", user_sel.w, user_sel.h, user_sel.mhz / 1000.0);
        const mp_sel_t a = {0, 0, 0};
        if (pick_mode(&a, &m) < 0) { fprintf(stderr, "app: display: no usable mode\n"); return -1; }
    }
    if (drmout_set_mode(&out, &m)) return -1;
    if (!getenv("AR_NOPLANE") && drmout_plane(&out, AA_COLS, 576) == 0) {
        use_plane = 1; plane_vis = 288;
        if (!getenv("AA_NOOSD")) { pthread_mutex_lock(&osd_m); drmout_osd(&out, menu_cap_w, menu_cap_h); pthread_mutex_unlock(&osd_m); osd_gen++; }
    }
    for (uint32_t x = 0; x < out.w && x < 4096; x++) xmap[x] = (int)((uint64_t)x * AA_COLS / out.w);
    mode_snapshot();
    __atomic_store_n(&have_out, 1, __ATOMIC_RELEASE);
    if (vl_ready) { vl_mode_to_lock(); vl_auto(); }
    // HDMI sound: silence (an HDMI output without any sound can make a screen or capture device play noise).
    // AA_AUDIO=DEVICE instead of the board's, AA_AUDIO=none: no sound output.
    if (!audio_on) { const char *ad = getenv("AA_AUDIO") ? getenv("AA_AUDIO") : aa_board.audio_dev; if (ad && strcmp(ad, "none")) audio_start(ad); audio_on = 1; }
    return 0;
}
// a hot-plug (an event from the kernel, the screen's identity seen changed on DDC, or a re-detect): probe the
// connector for real, then the mode for the screen there now
static void display_hotplug(void) {
    const int from_event = hp_from_event; hp_from_event = 0;
    const int64_t t0 = now_ns();
    pthread_mutex_lock(&modes_m);
    const int r = drmout_probe(&out, 1);
    if (r >= 0) edid_refresh();
    pthread_mutex_unlock(&modes_m);
    if (r < 0) { fprintf(stderr, "app: display: probe failed: %s\n", strerror(errno)); return; }
    if (r & 2) { out_gen++; log_screen((r & 1) ? "screen" : "disconnected"); fprintf(stderr, "app: display: probed in %.0f ms\n", (double)(now_ns() - t0) / 1e6); }
    if (!(r & 1)) return;                              // (no screen: the mode runs on, nothing to change)
    if (!(r & 2) && from_event && !(aa_board.display && aa_board.display->sink_id) && aa_board.display && aa_board.display->redetect && redetect_done_gen != out_gen) {
        // a hot-plug, and the kernel reports the same screen: perhaps it did not read it (no DDC check on this board)
        redetect_done_gen = out_gen; redetect_req = 1;
        fprintf(stderr, "app: display: a hot-plug, but the same screen as before: asking the kernel to read it again\n");
        return;
    }
    if (!have_out) { if (display_bringup() == 0) fprintf(stderr, "app: display: up\n"); return; }
    if (r & 2) { repick("for this screen"); if (vl_ready) vl_auto(); }
}
// requests from other threads: a mode (menu, debug hook), or a new pick (standard, Display setting)
static void handle_requests(void) {
    pthread_mutex_lock(&rq_m);
    const int ap = rq.seq != rq.done, rp = rq.repick; const mp_sel_t sel = rq.sel; const unsigned sq = rq.seq; rq.repick = 0;
    pthread_mutex_unlock(&rq_m);
    if (ap) {
        int r = -1; struct drm_mode_modeinfo m;
        if (!have_out) fprintf(stderr, "app: display: no screen\n");
        else if (pick_mode(&sel, &m) < 0) fprintf(stderr, "app: display: %dx%d at %.3f Hz is not offered by this screen\n", sel.w, sel.h, sel.mhz / 1000.0);
        else if ((r = apply_mode(&m)) == 0) user_sel = sel;
        pthread_mutex_lock(&rq_m); rq.done = sq; rq.result = r; pthread_cond_broadcast(&rq_c); pthread_mutex_unlock(&rq_m);
    }
    if (rp && have_out) repick("picked again");
}
// post a mode wish (0 = automatic) and wait until the display thread has set it: 0 = set (or already in use)
static int mode_request(const mp_sel_t *s) {
    pthread_mutex_lock(&rq_m);
    rq.sel = *s; const unsigned my = ++rq.seq;
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); ts.tv_sec += 5;
    while ((int)(rq.done - my) < 0 && aa_running()) if (pthread_cond_timedwait(&rq_c, &rq_m, &ts) == ETIMEDOUT) break;
    const int r = rq.done == my ? rq.result : -1;
    pthread_mutex_unlock(&rq_m);
    return r;
}
static void repick_request(void) { pthread_mutex_lock(&rq_m); rq.repick = 1; pthread_mutex_unlock(&rq_m); }
static int by_screen_low(void) {
    return disp_auto_env == 2 && auto_allowed() && can_lock && vl_mode && mp_by_screen(scr_edid.valid, hdmi_auto, disp_user == 1, cur_mode_f, cur_mhz,
                                                                                         pic_cam_mhz ? pic_cam_mhz : mp_in_class(cur_mhz, 50000, 1) ? 50000 : 59940);
}
// Refresh Sync for the mode in use (its setting AUTO: where the screen follows a changing frame length; ON / OFF: as
// set; the debug hook "lock N" and AA_VSYNC_LOCK over that), and the menu's reason line for the mode and the lock.
// Called after every mode change and with the setting's changes.
static void vl_auto(void) {
    unsigned char fl[DRMOUT_MAXMODES]; int idx = -1, kind = MP_SINK_NONE, f = 0;
    pthread_mutex_lock(&modes_m);
    const int use = hdmi_auto && scr_edid.valid;
    if (use) kind = mp_flags(out.modes, out.nmodes, &scr_edid, rs_setting(), fl);
    for (int i = 0; i < out.nmodes && have_out; i++) if (drmout_same_timing(&out.modes[i], &out.mode)) { idx = i; break; }
    if (use && idx >= 0) f = fl[idx];
    cur_mode_f = (unsigned char)f;
    int vmin = 0, vmax = 0; const int vrr = use && edid_vrr_range(&scr_edid, &vmin, &vmax);
    const int rmin = scr_edid.vmin_hz, rmax = scr_edid.vmax_hz;
    pthread_mutex_unlock(&modes_m);
    const int st = rs_setting();
    int on = vl_force >= 0 ? vl_force : vl_env >= 0 ? (can_lock ? vl_env : 0) : !can_lock || !lock_menu() ? 0 : st == 2 ? (!use || (f & MP_SYNC)) : st;
    if (on != vl_mode) { vl_mode = on; fprintf(stderr, "app: display lock %s for %dx%d at %.3f Hz (Refresh Sync %s%s)\n", on ? "on" : "off", cur_w, cur_h, cur_mhz / 1000.0,
                                                 st == 2 ? "AUTO" : st ? "ON" : "OFF", use ? "" : ", no EDID used"); }
    char rs[16], b[128]; mp_rate_str(rs, sizeof rs, cur_mhz);
    const char *how = !have_out ? "" : user_sel.w || user_sel.h || user_sel.mhz ? "Chosen" : "AUTO";
    const char *lst = !use ? "" : (f & MP_EXACT) ? "listed" : (f & MP_TWIN) ? "twin of a listed rate" : "not in its EDID";
    char kd[48] = "";
    if (use) {
        if (vrr) snprintf(kd, sizeof kd, "VRR %d-%d Hz", vmin, vmax);
        else if (kind == MP_SINK_MULTI) snprintf(kd, sizeof kd, "range %d-%d Hz", rmin, rmax);
        else snprintf(kd, sizeof kd, "fixed rates");
    }
    if (!have_out) snprintf(b, sizeof b, "No screen.");
    else snprintf(b, sizeof b, "%s %dx%d %s Hz%s%s%s%s%s. Refresh Sync %s%s", how, cur_w, cur_h, rs, use ? " (" : "", lst, use ? "; " : "", use ? kd : "", use ? ")" : "",
                  vl_mode ? "on" : "off", st == 2 && can_lock && lock_menu() && vl_env < 0 && vl_force < 0 ? " (AUTO)." : ".");
    pthread_mutex_lock(&why_m); snprintf(disp_why, sizeof disp_why, "%s", b); pthread_mutex_unlock(&why_m);
}

static void sleep_until_ns(int64_t t) { struct timespec ts = {(time_t)(t / 1000000000), (long)(t % 1000000000)}; while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {} }
static void *display_thread(void *arg) {
    (void)arg;
    // Core 0, above the tracking thread: it runs a few tens of microseconds twice a refresh. (On core 3, among the USB
    // reader and its interrupts, one commit in ten issued 0.4 ms before the vblank missed it; on core 0, 4 in 1500.)
    aa_pin(getenv("AA_DISP_CORE") ? atoi(getenv("AA_DISP_CORE")) : 0); aa_rt_prio(getenv("AA_DISP_PRIO") ? atoi(getenv("AA_DISP_PRIO")) : 11);
    const int64_t lead = (int64_t)((getenv("AA_FLIP_LEAD_US") ? atof(getenv("AA_FLIP_LEAD_US")) : 700.0) * 1e3);
    const double guard = (getenv("AA_FLIP_GUARD_US") ? atof(getenv("AA_FLIP_GUARD_US")) : 1200.0) * 1e3;
    vk.lead_ns = (double)lead;
    uint32_t seq = 0; int64_t v0 = 0; int have_vbl = -1, since_new = 0;
    while (aa_running()) {
        if (hp_pending) { hp_pending = 0; display_hotplug(); have_vbl = -1; continue; }
        handle_requests();
        if (!have_out) { usleep(50000); continue; }
        if (have_vbl < 0) { have_vbl = drmout_vblank(&out, 0, &seq, &v0) == 0; if (!have_vbl) fprintf(stderr, "app: no vblank events: pictures go up as they come\n"); }
        if (show_req && use_plane) { show_req = 0; show_buffer(scr, show_req_vis, 0); continue; }
        if (!have_vbl) {                                          // (no vblank events: commit each picture as it comes)
            beam_P = 0;
            pthread_mutex_lock(&disp_m);
            if (ready < 0 && aa_running()) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); ts.tv_nsec += 100000000; if (ts.tv_nsec >= 1000000000) { ts.tv_sec++; ts.tv_nsec -= 1000000000; } pthread_cond_timedwait(&disp_c, &disp_m, &ts); }
            const int b = ready >= 0 && (!lowlat || playing) ? ready : -1; if (b >= 0) { queued = b; ready = -1; if (older >= 0) { fields_dropped++; older = -1; } }
            pthread_mutex_unlock(&disp_m);
            if (b >= 0) { show_buffer(b, bvis[b], bw[b]); pthread_mutex_lock(&disp_m); queued = -1; pthread_mutex_unlock(&disp_m); flips++; }
            continue;
        }
        if (drmout_vblank(&out, 0, &seq, &v0)) { usleep(20000); continue; }
        vl_tick(seq, v0);                                          // (just after a vblank: the first half of the frame)
        const double Pn = out.mode.vtotal * line_ns(), P = (out.mode.vtotal + vk.d) * line_ns();
        beam_P = Pn; beam_v0 = v0;                                 // (LOW DELAY: where the beam is, for the tracking thread)
        const int nd = vk.Fh > 0 && lround(vk.Fh / Pn) > 1 ? (int)lround(vk.Fh / Pn) : 1;   // refreshes a field (2 at 120 Hz)
        const int64_t dl = v0 + (int64_t)P - lead;
        // (rows straight to the screen: nothing to commit; LOW DELAY racing: only the whole field it started from)
        if ((lowlat && !playing) || (racing && !playing && ready < 0 && older < 0) || !use_plane || now_ns() > dl) { drmout_vblank(&out, 1, &seq, &v0); continue; }
        sleep_until_ns(dl);
        const int64_t tw = now_ns();
        pthread_mutex_lock(&disp_m);
        // (the fields' mean phase against this deadline, from those complete since the last one)
        for (int k = 0; k < 2; k++) {
            const int c = k ? ready : older;
            if (c < 0 || bready_t[c] <= fg.last_t) continue;
            fg.last_t = bready_t[c];
            double x = fmod((double)(bready_t[c] - dl), P); if (x >= P / 2) x -= P; if (x < -P / 2) x += P;
            if (!fg.have) { fg.x = x; fg.have = 1; }
            else { double d = x - fg.x; if (d >= P / 2) d -= P; if (d < -P / 2) d += P; fg.x += 0.2 * d; if (fg.x >= P / 2) fg.x -= P; if (fg.x < -P / 2) fg.x += P; }
        }
        if (!fg.late && fg.have && fg.x > -guard) fg.late = 1;
        else if (fg.late && fg.x < -guard - 300000) fg.late = 0;
        const int64_t cut = fg.late && vk.state != VLK_IN_STEP ? dl + (int64_t)(fg.x - guard < 0 ? fg.x - guard : 0) : dl;
        int b = -1;
        if (ready >= 0 && ready != writing && bready_t[ready] <= cut) { b = ready; ready = -1; if (older >= 0) { fields_dropped++; older = -1; } }
        else if (older >= 0) { b = older; older = -1; if (cut < dl) fg.held++; }
        if (b >= 0) queued = b;
        pthread_mutex_unlock(&disp_m);
        if (b < 0) {                                               // nothing new: the refresh shows the picture before
            since_new++;                                           // (a repeat only past the refreshes a field has anyway)
            if (!playing && !racing && tw - last_field_t < 100000000 && since_new >= nd) refr_repeat++;
            drmout_vblank(&out, 1, &seq, &v0);
            continue;
        }
        since_new = 0;
        show_buffer(b, bvis[b], bw[b]);
        const int64_t te = now_ns(); uint32_t s1 = 0; int64_t t1 = 0; drmout_vblank(&out, 0, &s1, &t1);
        if (s1 != seq + 1) deadline_missed++;
        pthread_mutex_lock(&disp_m); queued = -1; pthread_mutex_unlock(&disp_m);
        flips++;
        if (aa_lat_on) { aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FLIP); if (lr) { lr->v[0] = tw; lr->v[1] = tw; lr->v[2] = te; lr->v[3] = s1; lr->v[4] = t1; lr->v[5] = b; lr->v[6] = 0; } }
    }
    if (vk.taken && vk.hw) {                                       // the mode's own frame length, then the driver's value
        if (vk.d) { drmout_vblank(&out, 1, &seq, &v0); vk.hw->set_total((int)out.mode.vtotal); vk.d = 0; }
        drmout_vblank(&out, 1, &seq, &v0); vk.hw->restore(); vk.taken = 0;
    }
    return NULL;
}
// ---- the screen watch --------------------------------------------------------------------------------------------
// The kernel's hot-plug events (a "change" uevent of the DRM device with HOTPLUG=1, read from the kernel's uevent
// socket), and, with the board's sink_id hook, the screen's identity read straight over DDC every AA_DDC_POLL_S
// seconds (3; 0 = never): the kernel on this box can miss a re-plug and keep the old screen's EDID and modes, without an
// event. Seen different twice in a row: the board's redetect hook (sysfs "off" + "detect"), then a probe. A re-detect
// asked by the display thread (a hot-plug with the same screen and no DDC hook, or a listed mode that would not set)
// runs here too. Idle class on cores 1..3: a few hundred microseconds every few seconds.
static void *watch_thread(void *arg) {
    (void)arg;
    { cpu_set_t set; CPU_ZERO(&set); CPU_SET(1, &set); CPU_SET(2, &set); CPU_SET(3, &set); pthread_setaffinity_np(pthread_self(), sizeof set, &set); }
    { struct sched_param sp; memset(&sp, 0, sizeof sp); pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp); }
    int ns = socket(AF_NETLINK, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_KOBJECT_UEVENT);
    if (ns >= 0) { struct sockaddr_nl sa; memset(&sa, 0, sizeof sa); sa.nl_family = AF_NETLINK; sa.nl_groups = 1; if (bind(ns, (struct sockaddr *)&sa, sizeof sa)) { close(ns); ns = -1; } }
    const int poll_s = getenv("AA_DDC_POLL_S") ? atoi(getenv("AA_DDC_POLL_S")) : 3;
    const int can_id = aa_board.display && aa_board.display->sink_id && poll_s > 0, can_re = aa_board.display && aa_board.display->redetect;
    if (ns < 0) fprintf(stderr, "app: display: no hot-plug events (%s)%s\n", strerror(errno), can_id ? "; the screen is checked over DDC" : "");
    int64_t next_id = now_ns() + (int64_t)poll_s * 1000000000; int mism = 0; unsigned char last_re[10] = {0}; int said_stuck = 0;
    while (aa_running()) {
        if (redetect_req) {
            redetect_req = 0;
            if (can_re) { const int r = aa_board.display->redetect(out.conn_name); fprintf(stderr, "app: display: %s re-detect: %s\n", out.conn_name, r ? "failed" : "done"); }
            hp_pending = 1;
            continue;
        }
        struct pollfd p = {ns, POLLIN, 0};
        const int pr = ns >= 0 ? poll(&p, 1, 300) : (usleep(300000), 0);
        if (pr > 0) {
            char buf[4096]; ssize_t n;
            while ((n = recv(ns, buf, sizeof buf - 1, 0)) > 0) {
                buf[n] = 0; int drm = 0, hpd = 0;
                for (char *s = buf; s < buf + n; s += strlen(s) + 1) { if (!strcmp(s, "SUBSYSTEM=drm")) drm = 1; if (!strcmp(s, "HOTPLUG=1")) hpd = 1; }
                if (drm && hpd) { fprintf(stderr, "app: display: hot-plug event\n"); hp_from_event = 1; hp_pending = 1; }
            }
        }
        if (can_id && out_open && now_ns() >= next_id) {
            next_id = now_ns() + (int64_t)poll_s * 1000000000;
            unsigned char id[10];
            if (aa_board.display->sink_id(out.conn_name, id) == 0) {
                pthread_mutex_lock(&modes_m);
                const int differs = !out.connected || !out.have_edid || memcmp(id, out.edid_id, 10);
                char k[96]; edid_str(out.edid_id, out.have_edid && out.connected, out.sink_name, k, sizeof k);
                pthread_mutex_unlock(&modes_m);
                if (!differs) { mism = 0; said_stuck = 0; }
                else if (++mism == 2) {                          // (twice, a poll apart: not a cable going in right now)
                    char s[96]; edid_str(id, 1, "", s, sizeof s);
                    if (!memcmp(id, last_re, 10)) { if (!said_stuck) { said_stuck = 1; fprintf(stderr, "app: display: the kernel still has %s after a re-detect; the screen answers as %s\n", k, s); } }
                    else if (can_re) {
                        memcpy(last_re, id, 10);
                        fprintf(stderr, "app: display: the screen answers on DDC as %s, the kernel has %s: asking the kernel to read it again\n", s, k);
                        const int r = aa_board.display->redetect(out.conn_name);
                        fprintf(stderr, "app: display: %s re-detect: %s\n", out.conn_name, r ? "failed" : "done");
                        hp_pending = 1;
                    } else { hp_pending = 1; }
                }
            }
        }
    }
    if (ns >= 0) close(ns);
    return NULL;
}
// AA_LATDBG: a thread that notes every vblank (and the display mode, at start and after each change)
static void *lat_vblthread(void *arg) {
    (void)arg;
    {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_MODE);
        if (lr) { const struct drm_mode_modeinfo *m = &out.mode; lr->v[0] = m->clock; lr->v[1] = m->hdisplay; lr->v[2] = m->htotal; lr->v[3] = m->vdisplay; lr->v[4] = m->vsync_start; lr->v[5] = m->vsync_end; lr->v[6] = m->vtotal; }
        fprintf(stderr, "latdbg: mode %ux%u clock %u kHz htotal %u vtotal %u vsync %u-%u\n", out.mode.hdisplay, out.mode.vdisplay, out.mode.clock, out.mode.htotal, out.mode.vtotal, out.mode.vsync_start, out.mode.vsync_end);
    }
    int mg = mode_gen;
    while (aa_running()) {
        uint32_t seq; int64_t t;
        if (drmout_vblank(&out, 1, &seq, &t)) { usleep(20000); continue; }
        if (mode_gen != mg) {                                      // (a mode change: its timing)
            mg = mode_gen; aa_lat_rec_t *lm = aa_lat_new(AA_LAT_MODE);
            if (lm) { const struct drm_mode_modeinfo *m = &out.mode; lm->v[0] = m->clock; lm->v[1] = m->hdisplay; lm->v[2] = m->htotal; lm->v[3] = m->vdisplay; lm->v[4] = m->vsync_start; lm->v[5] = m->vsync_end; lm->v[6] = m->vtotal; lm->v[7] = t; }
        }
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_VBL);
        if (lr) { lr->v[0] = seq; lr->v[1] = t; lr->v[2] = aa_lat_ns(); lr->v[3] = vk.d; }
    }
    return NULL;
}

// The picture rows into the plane: app/fieldout.c, as the Field display wants them (fieldout.h: where each field's
// rows lie, and why STEADY weaves). Lowest delay: each row as it comes, into the buffer on screen; the field's parity
// is not known before its end - the fields alternate, so it is the last one's other.
// (tracking thread) a row of the field coming in, into the hidden buffer (AA_FLIP_ROWS: see above)
static void flip_row(int row, int r, const uint8_t *px, int pal, int vis) {
    if (finc.on && (finc.got[r] || finc.pal != pal)) finc.on = 0;     // (a field without an end: the buffer kept, begun anew)
    if (!finc.on) {
        if (finc_b < 0 && (finc_b = buf_begin()) < 0) return;
        const fo_view_t v = {pic_mirror, pic_flip, invert};
        uint8_t *const d = out.ppxn[finc_b];
        fo_inc_begin(&finc, &fo, &v, d, d + (size_t)out.ppitch * (size_t)out.ph, out.ppitch, vis, !last_field_odd, pal);
    }
    fo_inc_line(&finc, &fo, px, r > 0 ? px - AA_COLS : NULL, aa_field_chroma() + (size_t)(row & ~1) * AA_COLS, r);
}
static void flip_rows_drop(void) {                 // (tracking thread) rows written for a field that is not shown after all
    if (finc_b < 0) return;
    pthread_mutex_lock(&disp_m); if (writing == finc_b) writing = -1; pthread_mutex_unlock(&disp_m);
    finc_b = -1; finc.on = 0;
}
// LOW DELAY, a row of the picture about to be written (tracking thread): the time until the beam is next at it; at a
// field's first row, whether this field is raced (the block's comment above). lo: LOW DELAY (else LOWEST DELAY: the
// same figures, nothing decided).
static void low_stop(void) { if (racing) { racing = 0; lw.stops++; } race_buf = -1; lw.n = 0; lw.started = 0; }
static void low_row(int lo, int row, int r, int vis, int pal, int mode) {
    const double P = beam_P, Lt = line_ns(); const int64_t v0 = beam_v0;
    const int first = !lw.started;
    if (P <= 0 || !v0 || out.dst_h <= 0) { if (first) { lw.started = 1; lw.refs0 = 0; if (racing) low_stop(); lw.started = 1; } return; }
    const int rows = fo_rows(mode, vis), odd = !last_field_odd;
    // the first frame row this row's write changes (STEADY: the woven row above it), and the row the scaler reads with it
    int fr = (mode == FO_STEADY ? 2 * r + odd - 1 : r) - 1; if (fr < 0) fr = 0;
    const int64_t t = now_ns();
    const double A = (out.mode.vtotal - out.mode.vsync_start + out.dst_y + (double)fr * out.dst_h / rows) * Lt;
    double s = fmod((double)(v0 - t) + A, P); if (s < 0) s += P;      // until the beam is next at this row
    if (first) {
        lw.started = 1; lw.refs0 = lo;
        lw.s0r[lw.n % 5] = s; lw.n++;
        double m[5]; const int k = lw.n < 5 ? lw.n : 5; memcpy(m, lw.s0r, sizeof m); qsort(m, (size_t)k, sizeof m[0], cmp_dbl);
        lw.med = m[k / 2]; lw.s0 = s; lw.fmin = 1e18; lw.flate = 0;
        if (lo) {
            // the window (the block's comment): D = the display's scan of the picture less the camera's sending of it
            const double D = out.dst_h * Lt - vis * (pal ? 64000.0 : 63555.6);
            // (the early side: no closer to the beam than the margin the late rows ask for, less 1 ms to start and
            // 2.5 ms to stay: the lock holds the first rows within +-0.7 ms of that margin; without it the phase
            // drifts, and rows 1 ms before the beam would be late at every hiccup)
            // (AA_LOW_START_US / AA_LOW_FAST: the start edge, low_env above)
            low_env();
            double wlo = (racing ? 0.5e6 : low_start()) + (D < 0 ? -D : 0); const double wm = low_margin_ns - (racing ? 2.5e6 : 1.0e6);
            if (wlo < wm) wlo = wm;
            const double whi = P - (D > 0 ? D : 0) - (racing ? 1.5e6 : 2.5e6);
            const int rb = race_buf;
            const int want = lw.n >= 5 && lw.med >= wlo && lw.med <= whi && (!racing || (rb >= 0 && bvis[rb] == rows));
            if (want && !racing) {                 // from a whole field: into its buffer (on screen, or about to be)
                pthread_mutex_lock(&disp_m);
                const int b = ready >= 0 ? ready : queued >= 0 ? queued : scr;
                if (b >= 0 && b < out.nbuf && bvis[b] == rows && bw[b] == 0) { race_buf = b; racing = 1; lw.starts++; }
                pthread_mutex_unlock(&disp_m);
            } else if (!want && racing) { racing = 0; race_buf = -1; lw.stops++; }
        } else if (racing) { racing = 0; race_buf = -1; lw.stops++; }
    }
    // (this row against the fields' usual place: late = written after the beam passed it)
    double d = s - lw.med; if (d > P / 2) d -= P; if (d < -P / 2) d += P;
    const double sr = lw.med + d;
    if (sr < lw.fmin) lw.fmin = sr;
    if (sr < 0) lw.flate++;
    if (aa_lat_on && (first || row % 60 == 0 || row == 20 || row == 259)) {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_ROW);
        if (lr) { lr->i = row; lr->v[0] = t; lr->v[1] = (int64_t)s; lr->v[2] = racing ? 2 : lowlat ? 1 : 0; lr->v[3] = v0; lr->v[4] = r; lr->v[5] = (int64_t)lw.med; lr->v[6] = first; }
    }
}
// ... and the field's end: was it raced (then it is on screen already)
static int low_field_end(uint64_t no) {
    const int was = racing, counted = lw.started && (was || lowlat);
    if (counted && lw.fmin < 1e17) {
        if (was) lw.raced++;
        if (lw.flate) { lw.fields_late++; lw.rows_late += (unsigned long)lw.flate; }
        const double ms = lw.fmin / 1e6; int b = ms <= 0 ? 0 : (int)(ms * 4) + 1; if (b > 39) b = 39;
        lw.hist[b]++; if (!lw.have_min || ms < lw.min_ms) { lw.min_ms = ms; lw.have_min = 1; }
    } else if (lw.started && lw.refs0) lw.flipped++;
    // (AA_LOW_FAST: only fields while the lock is in step. Pulling in, the phase moves by up to ms a field, so a field's
    // rows against the median of the last five measure the lock's motion, not the rows' lateness: box 2026-12-16 (e2l
    // L50, the default path), one such field at 1.3 s read 3.9 ms and held the margin at 4.4 ms for the 72 s of the
    // window: 5.3 ms instead of 3.1 ms median)
    if (lw.started && lw.refs0) {                 // (what may enter the margin: app/lowmargin.h)
        low_env();
        const lm_field_t f = {now_ns(), no, lw.s0, lw.med, lw.n, lw.fmin, mode_gen, field_pal, vl_pic_locked, vl_mode != 0, vk.state == VLK_IN_STEP};
        double m;
        if (lm_field(&lm, &f, &m) && low_fix_ns <= 0) low_margin_ns = m;
    }
    if (aa_lat_on && lw.started && (lw.refs0 || lowlat)) {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_RACE);
        if (lr) { lr->v[0] = aa_lat_ns(); lr->v[1] = (int64_t)no; lr->v[2] = was; lr->v[3] = (int64_t)lw.s0; lr->v[4] = lw.fmin < 1e17 ? (int64_t)lw.fmin : 0; lr->v[5] = lw.flate; lr->v[6] = (int64_t)lw.med; lr->v[7] = race_buf; }
    }
    lw.started = 0;
    return was;
}
// AA_FIELD_MARK=1 (a test for the capture card: tears, fields shown twice or never): a bar 16 pixels wide near the
// picture's left edge, its level the field's count modulo 4 (40 / 110 / 180 / 250), drawn into every row as it comes (so
// into the recorder's rows too). A refresh that shows one whole field has one level from top to bottom, and the level
// steps by one from refresh to refresh.
static int fmark = -1; static volatile unsigned fmark_k;
static volatile int ll_at_row = 1;                 // (the next row is a field's first: LOWEST DELAY on / off is taken there)
static void on_line(void *u, int row, const uint8_t *px, int pal) {
    (void)u;
    if (!have_out || playing) return;
    int fa = pal ? first_active_pal : first_active_ntsc, vis = pal ? 286 : 240;
    int r = row - fa;
    if (r < 0 || r >= vis) return;
    if (ll_at_row) { ll_at_row = 0; if (lowlat != lowlat_want) lowlat = lowlat_want; }   // (whole fields <-> LOWEST DELAY between two fields)
    if (fmark < 0) fmark = getenv("AA_FIELD_MARK") ? atoi(getenv("AA_FIELD_MARK")) : 0;
    if (fmark) memset((uint8_t *)(uintptr_t)px + 8, 40 + 70 * (int)(fmark_k & 3), 16);
    if (use_plane) {
        const int lo = low_on && fo_ok && out.pfmt == 0 && out.nbuf > 2 && !lowlat;
        if (lo || racing || (lowlat && fo_ok && out.pfmt == 0)) low_row(lo, row, r, vis, pal, fo_ok ? field_mode : FO_SAME_ROWS);
        if (!lowlat && !racing && out.nbuf > 1) {            // flip mode: whole fields at their end, or STEADY's rows as they come
            if (flip_rows && finc_ok && fo_ok && out.pfmt == 0 && field_mode == FO_STEADY && !lo) flip_row(row, r, px, pal, vis);
            if ((lo || auto_state == 2) && (pic_flip ? vis - 1 - r : r) == 0) vl_ref_push(0, now_ns());   // (LOW DELAY, and by the screen's whole fields: the lock follows the top row)
            return;
        }
        const int mode = fo_ok ? field_mode : FO_SAME_ROWS, pv = fo_rows(mode, vis);
        if (plane_vis != pv && !show_req && !racing) { show_req_vis = pv; show_req = 1; }    // (the display thread puts it up)
        const int rb = race_buf;
        uint8_t *const base = out.ppxn[racing && rb >= 0 ? rb : scr];
        if (out.pfmt == 0) {                       // NV12, written as on_field writes a whole field
            const fo_view_t v = {pic_mirror, pic_flip, invert};
            fo_line(&fo, mode, &v, base, base + (size_t)out.ppitch * (size_t)out.ph, out.ppitch, px, r > 0 ? px - AA_COLS : NULL,
                    aa_field_chroma() + (size_t)(row & ~1) * AA_COLS, r, vis, !last_field_odd, pal);
            if ((v.flip ? vis - 1 - r : r) == 0) vl_ref_push(0, now_ns());     // (the display lock: the top row was just written)
        } else {
            uint32_t *d = (uint32_t *)(base + (size_t)r * out.ppitch);
            for (int x = 0; x < AA_COLS; x++) { uint32_t g = invert ? 255 - px[x] : px[x]; d[x] = 0xff000000u | g << 16 | g << 8 | g; }
        }
        return;
    }
    int y0 = r * (int)out.h / vis, y1 = (r + 1) * (int)out.h / vis;
    uint32_t *dst = (uint32_t *)(out.px + (size_t)y0 * out.pitch);
    for (uint32_t x = 0; x < out.w; x++) { uint32_t g = px[xmap[x]]; dst[x] = 0xff000000u | g << 16 | g << 8 | g; }
    for (int y = y0 + 1; y < y1; y++) memcpy(out.px + (size_t)y * out.pitch, dst, out.w * 4);
}
static void on_field(void *u, const uint8_t *l, int lines, int pal, double line_us, int par, uint64_t no) {
    (void)u; (void)line_us; (void)par;
    const int64_t tf0 = aa_lat_on ? aa_lat_ns() : 0;                // (AA_LATDBG: when the field came)
    int fa = pal ? first_active_pal : first_active_ntsc, vis = pal ? 286 : 240;
    field_pal = pal;
    if (__atomic_load_n(&diag_pic_want, __ATOMIC_ACQUIRE) && diag_pic && lines > 0 && lines <= AA_MAX_FIELD_LINES) {   // (once, on request: 0.2 MB)
        memcpy(diag_pic, l, (size_t)lines * AA_COLS); diag_pic_lines = lines; __atomic_store_n(&diag_pic_want, 0, __ATOMIC_RELEASE);
    }
    const int odd = (lines & 1) ^ parity_flip;
    last_field_odd = odd; fmark_k++; ll_at_row = 1;  // (a change of LOWEST DELAY takes effect at the next field's first row: on_line)
    const int mode = fo_ok ? field_mode : FO_SAME_ROWS;
    if (mode != fo_mode_was) { fo.have = 0; fo_mode_was = mode; }      // (STEADY after another mode: afresh)
    // The recorder gets every field whatever the display does (also in the lowest-delay mode, and with no display),
    // on the same rows as STEADY OSD puts them (PAL's long field a row lower: fieldout.h; the colour as it is). (A
    // recording of woven frames - NTSC's 480 rows are the recording's own height - would need the field before in the
    // recorder and twice its copy: not yet.)
    const int dsh = fo_same_rows_shift(pal, odd);
    if (dvr_rec_active() && lines >= fa + vis && (sig_locked || !dvr_pause_on_loss))
        dvr_rec_field(l + (size_t)(fa - dsh) * AA_COLS, AA_COLS, aa_field_chroma() + (size_t)fa * AA_COLS, AA_COLS, vis);
    // USB video (SYSTEM > USB video): the same rows as the recorder's, while a host streams (usbvideo.h)
    if (lines >= fa + vis) usbvideo_field(l + (size_t)(fa - dsh) * AA_COLS, AA_COLS, aa_field_chroma() + (size_t)fa * AA_COLS, AA_COLS, vis, odd);
    if (aa_lat_on && lowlat) { aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FIELD); if (lr) { lr->v[0] = tf0; lr->v[3] = (int64_t)no; lr->v[4] = lines; lr->v[5] = 1; lr->v[7] = scr; } }
    if (!have_out || !use_plane || out.pfmt != 0 || playing) { flip_rows_drop(); low_stop(); return; }
    const int low_refs = lw.started && lw.refs0, raced = low_field_end(no);   // (LOW DELAY: this field's rows went to the screen)
    if (lowlat || raced || out.nbuf < 2) {           // (lowest delay: the rows are up already; STEADY keeps the field)
        flip_rows_drop();
        if (mode == FO_STEADY) fo_keep(&fo, l, lines, fa, vis, odd, pal, no);
        if (raced) { last_field_t = now_ns(); fields_in++; }
        return;
    }
    last_field_t = now_ns(); fields_in++;
    const int inc = finc_b >= 0;                     // (AA_FLIP_ROWS: the rows are in finc_b already, as far as they came)
    const int back = inc ? finc_b : buf_begin();
    finc_b = -1;
    if (back < 0) return;
    uint8_t *dst = out.ppxn[back];
    // the offsets and the weave follow this field's own parity and go into its own buffer, so they follow the field
    // that is shown, also when a field is repeated or dropped
    const fo_view_t v = {pic_mirror, pic_flip, invert};
    const int64_t tc0 = now_ns();
    int rows;
    if (inc && finc.on && mode == FO_STEADY) rows = fo_inc_end(&finc, &fo, &v, l, aa_field_chroma(), lines, fa, vis, odd, pal, no);
    else { finc.on = 0; rows = fo_field(&fo, mode, &v, dst, dst + (size_t)out.ppitch * (size_t)out.ph, out.ppitch, l, aa_field_chroma(), lines, fa, vis, odd, pal, no); }
    const double cms = (double)(now_ns() - tc0) / 1e6;
    copy_ms_sum += cms; copy_n++; if (cms > copy_ms_max) copy_ms_max = cms;
    const int64_t tf1 = aa_lat_on ? aa_lat_ns() : 0;
    const unsigned long dr0 = fields_dropped;
    buf_end(back, rows, 0);
    if (!low_refs && auto_state != 2) vl_ref_push(1, now_ns());   // (LOW DELAY's lock follows the top row: on_line; so does the Display by the screen's)
    if (aa_lat_on) {
        aa_lat_rec_t *lr = aa_lat_new(AA_LAT_FIELD);
        if (lr) { lr->v[0] = tf0; lr->v[1] = tf1; lr->v[2] = aa_lat_ns(); lr->v[3] = (int64_t)no; lr->v[4] = lines; lr->v[5] = 0; lr->v[6] = (int64_t)(fields_dropped - dr0); lr->v[7] = back; }
    }
}

// debug hook "snap": the picture on screen -> /tmp/analogascention-snap.nv12 (u32 width, u32 height, NV12), and the
// field before (luma only) -> /tmp/analogascention-snapb.nv12
static void snapshot_if_asked(void) {
    if (have_out && use_plane && out.pfmt == 0 && access(AA_HOOK "snap", F_OK) == 0) {
        const uint8_t *src = out.ppxn[scr]; int vis = plane_vis; const size_t pw = (size_t)plane_w;
        FILE *sf = fopen(AA_HOOK "snap.nv12", "wb");
        if (sf) {                                   // (the source rectangle on screen: 720 wide live, 640 for a recording)
            uint32_t hd[2] = {(uint32_t)pw, (uint32_t)vis}; fwrite(hd, 4, 2, sf);
            for (int r = 0; r < vis; r++) fwrite(src + (size_t)r * out.ppitch, 1, pw, sf);
            for (int r = 0; r < vis / 2; r++) fwrite(src + (size_t)out.ppitch * (size_t)out.ph + (size_t)r * out.ppitch, 1, pw, sf);
            fclose(sf);
        }
        const int pb = prev_scr;
        if (pb >= 0 && pb < out.nbuf && (sf = fopen(AA_HOOK "snapb.nv12", "wb")) != NULL) {   // the field before (luma)
            const uint8_t *sb = out.ppxn[pb];
            uint32_t hd[2] = {AA_COLS, (uint32_t)vis}; fwrite(hd, 4, 2, sf);
            for (int r = 0; r < vis; r++) fwrite(sb + (size_t)r * out.ppitch, 1, AA_COLS, sf);
            fclose(sf);
        }
        unlink(AA_HOOK "snap");
    }
}


// ---- front keys ----------------------------------------------------------------------------------------------
// Keys on a resistor ladder at one ADC input (the board file says where and which voltages). Polled every 25 ms; a
// reading counts when seen on two polls in a row; the arrows repeat after 450 ms every 140 ms (a repeat is queued with
// KEY_REP set: the menu takes bigger steps on a held arrow).
#define KEY_REP 0x80
#define KEY_SAFE 0x40    // not a key: ESC was held for 10 s (keythread), the HDMI output goes back to a safe one (ui_safe_output)
#define K_NONE (-1)
static unsigned now_ms(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (unsigned)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u); }
static int key_classify(int mv) {
    if (mv <= aa_board.key_none_mv) return K_NONE;
    int best = K_NONE, bd = aa_board.key_window_mv + 1;
    for (int i = 0; i < AA_KEY_COUNT; i++) { const int d = abs(mv - aa_board.key_mv[i]); if (d < bd) { bd = d; best = i; } }
    return best;
}
static int key_mv(void) {
    char b[32]; int fd = aa_board.key_adc_path ? open(aa_board.key_adc_path, O_RDONLY) : -1; if (fd < 0) return -1;
    const ssize_t n = read(fd, b, sizeof b - 1); close(fd);
    if (n <= 0) return -1;
    b[n] = 0; return (int)(strtol(b, NULL, 10) * aa_board.key_adc_mv / aa_board.key_adc_max);
}
typedef struct { int pending, stable, held; unsigned next_rep; } keystate_t;
// one poll: the key that was just pressed (or repeats), else K_NONE
static int key_poll(keystate_t *k, unsigned now) {
    const int mv = key_mv(); const int cur = mv < 0 ? K_NONE : key_classify(mv);
    if (cur != k->pending) { k->pending = cur; k->stable = 0; return K_NONE; }
    if (k->stable < 1) { k->stable++; if (k->stable < 1) return K_NONE; }
    if (cur == K_NONE) { k->held = K_NONE; return K_NONE; }
    if (cur != k->held) { k->held = cur; k->next_rep = now + 450; return cur; }
    if (cur <= AA_KEY_RIGHT && (int)(now - k->next_rep) >= 0) { k->next_rep = now + 140; return cur | KEY_REP; }
    return K_NONE;
}
// Key presses are collected by a thread of their own, every 25 ms at normal priority (a few microseconds of work),
// and queued: the menu thread only runs when a core is idle and may be kept waiting a few hundred ms - a press is
// shorter than that.
static volatile unsigned keyq_w, keyq_r; static volatile unsigned char keyq[64]; static volatile unsigned keyq_t[64];
static void key_push(int k) { keyq[keyq_w & 63] = (unsigned char)k; keyq_t[keyq_w & 63] = now_ms(); keyq_w++; }
static const char *const key_name[AA_KEY_COUNT] = {"up", "down", "left", "right", "ok", "esc", "rec"};
static void *keythread(void *arg) {
    (void)arg; aa_pin(3);
    // AA_KEYRT=1: real-time (FIFO 1) - microseconds of work every 25 ms; on core 3 a decoder worker at nice -20 can
    // otherwise keep a normal thread off the core long enough to miss a press
    if (getenv("AA_KEYRT") && atoi(getenv("AA_KEYRT")) > 0) { struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = 1; pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp); }
    keystate_t ks = {K_NONE, 0, K_NONE, 0};
    const int safe_hold_ms = getenv("AA_SAFE_HOLD_MS") ? atoi(getenv("AA_SAFE_HOLD_MS")) : 10000;
    const int keydbg = getenv("AA_KEYDBG") != NULL, hooks = aa_debug_hooks();
    unsigned last = now_ms(), late = 0, latemax = 0;
    while (aa_running()) {
        usleep(25000);
        { const unsigned n = now_ms(), d = n - last; last = n; if (d >= 100) { late++; if (d > latemax) latemax = d; fprintf(stderr, "app: key thread off its core for %u ms (%u times, longest %u ms)\n", d, late, latemax); } }
        const int k = key_poll(&ks, now_ms());
        // ESC held for 10 s (AA_SAFE_HOLD_MS; 0: never): the safe HDMI output, once a hold. For a screen that went dark
        // on the stored mode, rate or Refresh Sync: no picture is needed to do it.
        { static unsigned esc_t0; static int esc_done; const unsigned n = now_ms();
          if (ks.held != AA_KEY_ESC) { esc_t0 = 0; esc_done = 0; }
          else if (!esc_t0) esc_t0 = n ? n : 1;
          else if (!esc_done && safe_hold_ms > 0 && n - esc_t0 >= (unsigned)safe_hold_ms) { esc_done = 1; key_push(KEY_SAFE); fprintf(stderr, "app: ESC held for %d ms: the safe HDMI output\n", safe_hold_ms); } }
        if (k != K_NONE) { key_push(k); if (keydbg) fprintf(stderr, "app: key %s%s\n", key_name[k & ~KEY_REP], k & KEY_REP ? " (held)" : ""); }
        FILE *kf = hooks ? fopen(AA_HOOK "key", "r") : NULL;      // debug hook "key": a key name, as if pressed
        if (kf) { char ln[32] = ""; if (fgets(ln, sizeof ln, kf)) for (int i = 0; i < AA_KEY_COUNT; i++) if (!strncmp(ln, key_name[i], strlen(key_name[i]))) key_push(i); if (!strncmp(ln, "safe", 4)) key_push(KEY_SAFE); fclose(kf); unlink(AA_HOOK "key"); }
    }
    return NULL;
}

// ---- recordings -------------------------------------------------------------------------------------------------
// a decoded picture of a recording: copied into the hidden picture buffer and flipped in like a live field
static void on_play_frame(void *u, const uint8_t *y, int yp, const uint8_t *uv, int uvp, int w, int h) {
    (void)u;
    if (!have_out || !use_plane || out.pfmt != 0 || out.nbuf < 2) return;
    if (w > out.pw) w = out.pw;
    if (h > out.ph) h = out.ph;
    const int back = buf_begin();
    if (back < 0) return;
    uint8_t *dst = out.ppxn[back];
    for (int r = 0; r < h; r++) memcpy(dst + (size_t)r * out.ppitch, y + (size_t)r * (size_t)yp, (size_t)w);
    uint8_t *duv = dst + (size_t)out.ppitch * (size_t)out.ph;
    for (int r = 0; r < h / 2; r++) memcpy(duv + (size_t)r * out.ppitch, uv + (size_t)r * (size_t)uvp, (size_t)w);
    buf_end(back, h, w);
}
// Playback and recording do not overlap: a recording is not played while one is being made (the screen would show
// the old flight while the live one goes on unseen), and REC does nothing while a recording is on screen. Start and
// stop come from the menu thread and from the housekeeping (end of file), hence the lock.
static pthread_mutex_t play_m = PTHREAD_MUTEX_INITIALIZER;
static int play_start(const char *name) {
    pthread_mutex_lock(&play_m);
    int r = -1;
    if (dvr_rec_active()) fprintf(stderr, "app: not playing %s while recording\n", name);
    else {
        playing = 1;                                   // (before the first picture comes: the live fields stop being drawn)
        r = dvr_play_start(name, on_play_frame, NULL);
        if (r == 0) fprintf(stderr, "app: playing %s (%d s)\n", name, dvr_play_total());
        else { playing = 0; fprintf(stderr, "app: cannot play %s\n", name); }
    }
    pthread_mutex_unlock(&play_m);
    return r;
}
static void play_stop_locked(void) {
    if (playing || dvr_play_active()) {
        dvr_play_stop(); playing = 0;
        // the live picture back at its own size; in the lowest-delay mode the rows go into the buffer on screen
        if (lowlat && have_out && use_plane) { show_req_vis = field_pal ? 286 : 240; show_req = 1; }
    }
}
static void play_stop(void) { pthread_mutex_lock(&play_m); play_stop_locked(); pthread_mutex_unlock(&play_m); }
static void record_toggle(int mbit) {
    if (dvr_rec_active()) { const unsigned t0 = now_ms(); dvr_rec_stop(); fprintf(stderr, "app: recording stopped (%u ms)\n", now_ms() - t0); }
    else if (playing) fprintf(stderr, "app: not recording while a recording is on screen\n");
    else if (dvr_rec_start(mbit, field_pal)) fprintf(stderr, "app: recording did not start\n");
}

// The radio image the mode switch loaded for this run (analogascention-ctl exports AA_RADIO_IMAGE: the DMA-stream
// image on the sample path DMA), else the board's; "(DMA fallback)" after it when the ctl fell back to the standard
// path because DMA failed (AA_PATH_FALLBACK=1): shown in MENU > INFO
static const char *radio_image_name(void) {
    const char *e = getenv("AA_RADIO_IMAGE");
    const char *n = e && *e ? e : aa_board.radio_image;
    static char fb[64];
    if (n && getenv("AA_PATH_FALLBACK") && !fb[0]) snprintf(fb, sizeof fb, "%s (DMA fallback)", n);
    return fb[0] ? fb : n;
}
// ---- diagnostic capture (SYSTEM > Diagnostic capture) ---------------------------------------------------------
// One .zip in the card's DVR folder that a tester attaches to a bug report:
//   info.txt     version, box, display, the engine's state before and after the capture (levels, line period,
//                standard, gain, C/N, line-synchronous parameters), the menu's settings, the tail of the log;
//   stream.aar3  about 1 s of the radio's sample stream as the radio sent it (the "rec" debug hook's format:
//                build/rxfile replays it through the demodulator on a PC, e.g. with other settings or a fixed build);
//                on the sample path DMA stream.aadr instead: the DMA frames as AADR records, 0.65 s (2600 frames);
//   field.pgm    the last field's luma as this receiver decoded it (rows doubled), to compare with the replay;
//   edid.bin     the screen's EDID as the kernel read it, its serial numbers taken out (edid_strip_serial);
//   edid.txt     what it lists (app/edid.c edid_summary), the kernel's modes with how the EDID lists them and the
//                latency model's figure, the mode in use and why, Refresh Sync's setting.
// The stream goes into memory first: the engine's reader thread copies each frame (about 18 MB/s, a memcpy per frame,
// no file I/O on the stream's path) into a buffer touched beforehand. Then this thread, in the idle class, writes the
// file: about 18 MB, a few seconds on an SD card, after the capture, so the card's writes never overlap the captured
// second. ZIP entries are "stored" (raw samples are noise to a compressor; no zlib needed); GitHub takes .zip files
// of up to 25 MB, and AA_DIAG_FRAMES (default 2600 frames, 1 s) must stay below about 3500 for that.
static ui_t *g_ui;                                 // (the menu, below)
static volatile int diag_st;                       // as ui_state_t.diag: 0, 1 capturing, 2 writing, 3 saved, -1 failed
static char diag_msg[64];                          // the file's name, or why it failed
static char diag_settings[3072];                   // the menu's settings when OK was pressed (taken on the menu thread)
static uint32_t crc_tab[256];
static uint32_t crc32_add(uint32_t c, const uint8_t *p, size_t n) {
    if (!crc_tab[1]) for (uint32_t i = 0; i < 256; i++) { uint32_t x = i; for (int k = 0; k < 8; k++) x = x & 1 ? 0xEDB88320u ^ (x >> 1) : x >> 1; crc_tab[i] = x; }
    c = ~c;
    while (n--) c = crc_tab[(c ^ *p++) & 0xff] ^ (c >> 8);
    return ~c;
}
typedef struct { const char *name; const uint8_t *d; size_t n; uint32_t crc, off; } zent_t;
static void put16(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v & 0xffff); put16(p + 2, v >> 16); }
// a ZIP of stored entries; 0 = written (and synced)
static int zip_write(FILE *f, zent_t *e, int ne, const struct tm *tm) {
    const unsigned dt = (unsigned)(tm->tm_hour << 11 | tm->tm_min << 5 | tm->tm_sec / 2);
    const unsigned dd = (unsigned)((tm->tm_year - 80) << 9 | (tm->tm_mon + 1) << 5 | tm->tm_mday);
    uint8_t h[46]; uint32_t off = 0;
    for (int i = 0; i < ne; i++) {
        const size_t nl = strlen(e[i].name);
        e[i].crc = crc32_add(0, e[i].d, e[i].n); e[i].off = off;
        memset(h, 0, sizeof h);
        put32(h, 0x04034b50u); put16(h + 4, 10); put16(h + 10, dt); put16(h + 12, dd);
        put32(h + 14, e[i].crc); put32(h + 18, (uint32_t)e[i].n); put32(h + 22, (uint32_t)e[i].n); put16(h + 26, (unsigned)nl);
        if (fwrite(h, 1, 30, f) != 30 || fwrite(e[i].name, 1, nl, f) != nl || (e[i].n && fwrite(e[i].d, 1, e[i].n, f) != e[i].n)) return -1;
        off += (uint32_t)(30 + nl + e[i].n);
    }
    const uint32_t cd = off;
    for (int i = 0; i < ne; i++) {
        const size_t nl = strlen(e[i].name);
        memset(h, 0, sizeof h);
        put32(h, 0x02014b50u); put16(h + 4, 20); put16(h + 6, 10); put16(h + 12, dt); put16(h + 14, dd);
        put32(h + 16, e[i].crc); put32(h + 20, (uint32_t)e[i].n); put32(h + 24, (uint32_t)e[i].n); put16(h + 28, (unsigned)nl);
        put32(h + 42, e[i].off);
        if (fwrite(h, 1, 46, f) != 46 || fwrite(e[i].name, 1, nl, f) != nl) return -1;
        off += (uint32_t)(46 + nl);
    }
    memset(h, 0, 22);
    put32(h, 0x06054b50u); put16(h + 8, (unsigned)ne); put16(h + 10, (unsigned)ne); put32(h + 12, off - cd); put32(h + 16, cd);
    if (fwrite(h, 1, 22, f) != 22 || fflush(f)) return -1;
    return fsync(fileno(f));
}
static long mem_avail_kb(void) {
    FILE *f = fopen("/proc/meminfo", "r"); char ln[128]; long v = -1;
    while (f && fgets(ln, sizeof ln, f)) if (sscanf(ln, "MemAvailable: %ld", &v) == 1) break;
    if (f) fclose(f);
    return v;
}
// the last `max` bytes of a file, appended to b at *o (from the start of a line)
static void tail_into(char *b, size_t n, size_t *o, const char *path, size_t max) {
    if (*o + 2 >= n) return;
    FILE *f = path ? fopen(path, "rb") : NULL;
    if (!f) { const int k = snprintf(b + *o, n - *o, "(%s: not readable)\n", path ? path : "-"); if (k > 0) *o += (size_t)k; if (*o >= n) *o = n - 1; return; }
    fseek(f, 0, SEEK_END); const long len = ftell(f); long from = len > (long)max ? len - (long)max : 0;
    fseek(f, from, SEEK_SET);
    size_t k = fread(b + *o, 1, n - *o - 1 > max ? max : n - *o - 1, f); fclose(f);
    size_t s = 0; if (from > 0) while (s < k && b[*o + s] != '\n') s++;           // (from the next whole line)
    if (s && s < k) { memmove(b + *o, b + *o + s + 1, k - s - 1); k -= s + 1; }
    *o += k; b[*o] = 0;
}
static void *diag_thread(void *arg) {
    (void)arg;
    { struct sched_param sp; memset(&sp, 0, sizeof sp); pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp); }
    const char *why = NULL; char name[80] = "", path[600] = "", tmp[640] = "";
    const int frames = getenv("AA_DIAG_FRAMES") ? atoi(getenv("AA_DIAG_FRAMES")) : 2600;
    const size_t ninfo = 128 * 1024; char *info = malloc(ninfo); size_t o = 0;
    uint8_t *pgm = NULL; size_t npgm = 0;
    const time_t now = time(NULL); struct tm tm; localtime_r(&now, &tm);
    struct statvfs vf;
    const long avail = mem_avail_kb();
    if (!info) why = "out of memory";
    else if (!aa_board.dvr_path || statvfs(aa_board.dvr_path, &vf)) why = "no card";
    else if ((uint64_t)vf.f_bavail * vf.f_frsize < (64u << 20)) why = "the card is full";
    else if (avail >= 0 && avail < (long)((size_t)frames * 8128 / 1024) + 100 * 1024) why = "not enough free memory";
    if (!why) {
        snprintf(name, sizeof name, "AnalogAscention_diag_%04d%02d%02d_%02d%02d%02d.zip", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
        snprintf(path, sizeof path, "%s/%s", aa_board.dvr_path, name); snprintf(tmp, sizeof tmp, "%s.part", path);
#define DI(...) do { if (o < ninfo) { const int k_ = snprintf(info + o, ninfo - o, __VA_ARGS__); if (k_ > 0) o += (size_t)k_; if (o > ninfo) o = ninfo; } } while (0)
        struct utsname un; memset(&un, 0, sizeof un); uname(&un);
        double up = 0; { FILE *uf = fopen("/proc/uptime", "r"); if (uf) { if (fscanf(uf, "%lf", &up) != 1) up = 0; fclose(uf); } }
        DI("AnalogAscention diagnostic capture\nversion: %s\nboard: %s\nlocal time: %04d-%02d-%02d %02d:%02d:%02d\n", AA_VERSION, aa_board.name ? aa_board.name : "-",
           tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
        DI("kernel: %s %s %s %s\nuptime: %.0f s\nmemory available: %ld kB\n", un.sysname, un.release, un.version, un.machine, up, avail);
        {   // the radio image the receiver was started with: size and CRC-32 (the release's image is in firmware/)
            const char *rn = radio_image_name();
            char ip[300]; snprintf(ip, sizeof ip, "%s/%s", getenv("AA_FWDIR") ? getenv("AA_FWDIR") : "/lib/firmware", rn ? rn : "analogascention.img");
            FILE *f = fopen(ip, "rb"); uint32_t c = 0; size_t tot = 0; uint8_t blk[4096]; size_t k;
            while (f && (k = fread(blk, 1, sizeof blk, f)) > 0) { c = crc32_add(c, blk, k); tot += k; }
            if (f) { fclose(f); DI("radio image: %s, %zu bytes, CRC-32 %08x\n", ip, tot, c); } else DI("radio image: %s not readable\n", ip);
        }
        DI("display: screen %d, %dx%d at %.3f Hz, %s, refresh sync %d; fields in %lu, dropped %lu, flips %lu, refreshes without a new field %lu\n",
           have_out, cur_w, cur_h, cur_mhz / 1000.0, lowlat ? "lowest delay" : "tear-free", vl_mode, fields_in, fields_dropped, flips, refr_repeat);
        { char w2[128]; pthread_mutex_lock(&why_m); memcpy(w2, disp_why, sizeof w2); pthread_mutex_unlock(&why_m); DI("display mode: %s\n", w2); }
        DI("dvr: recording %d, playing %d\ncapture: %d frames asked\n", dvr_rec_active(), playing, frames);
        DI("--- engine before the capture\n"); if (o < ninfo) o += (size_t)aa_diag_info(info + o, ninfo - o);
    }
    // the capture itself (and one field's luma from the same moment)
    const uint8_t *raw = NULL; size_t nraw = 0;
    if (!why) {
        if (!diag_pic) diag_pic = malloc((size_t)AA_MAX_FIELD_LINES * AA_COLS);
        if (diag_pic) __atomic_store_n(&diag_pic_want, 1, __ATOMIC_RELEASE);
        if (aa_diag_start(frames)) why = "not enough free memory";
        else {
            int r = 0;
            for (int t = 0; t < 100 + frames / 100 && (r = aa_diag_poll(&raw, &nraw)) == 0; t++) usleep(50000);   // (5 s + the capture)
            if (r != 1) { why = "no sample stream from the radio"; aa_diag_release(); raw = NULL; }
        }
    }
    if (!why) {
        DI("capture: %zu bytes\n--- engine after the capture\n", nraw); if (o < ninfo) o += (size_t)aa_diag_info(info + o, ninfo - o);
        DI("--- settings (the menu's, when OK was pressed)\n%s", diag_settings);
        const char *lp = getenv("AA_LOG") ? getenv("AA_LOG") : "/var/log/analogascention.log";
        DI("--- %s (the last 48 kB)\n", lp); tail_into(info, ninfo, &o, lp, 48 * 1024);
        DI("--- /var/log/ar8030-boot.log (the last 8 kB)\n"); tail_into(info, ninfo, &o, "/var/log/ar8030-boot.log", 8 * 1024);
#undef DI
        const int pl = __atomic_load_n(&diag_pic_want, __ATOMIC_ACQUIRE) ? 0 : diag_pic_lines;   // (no field came: none)
        if (pl > 0 && (pgm = malloc(32 + (size_t)pl * 2 * AA_COLS)) != NULL) {
            npgm = (size_t)sprintf((char *)pgm, "P5\n%d %d\n255\n", AA_COLS, pl * 2);
            for (int r = 0; r < pl; r++) for (int k = 0; k < 2; k++) { memcpy(pgm + npgm, diag_pic + (size_t)r * AA_COLS, AA_COLS); npgm += AA_COLS; }
        }
        __atomic_store_n(&diag_pic_want, 0, __ATOMIC_RELEASE);
        diag_st = 2;
        aa_status_t ss; aa_get_status(&ss);                // (sample path DMA: the stream's AADR records, rxfile reads both)
        // the screen's EDID (edid.bin, its serial numbers taken out) and what was made of it (edid.txt)
        static uint8_t eb[DRMOUT_EDID_MAX]; size_t neb = 0; char *et = malloc(16384); size_t nt = 0;
        if (et) {
            pthread_mutex_lock(&modes_m);
            if (out.edid_len >= 128) { neb = (size_t)out.edid_len; memcpy(eb, out.edid, neb); edid_strip_serial(eb, neb); }
            nt = edid_summary(&scr_edid, et, 16384);
            unsigned char fl[DRMOUT_MAXMODES]; const mp_ctx_t c = mode_ctx(fl);
            int k = snprintf(et + nt, 16384 - nt, "--- the kernel's modes (EDID: how it lists them; auto: the automatic choice may take it; sync: Refresh Sync AUTO runs there; model: capture -> HDMI out, mid row, ms)\n");
            if (k > 0) nt = nt + (size_t)k > 16383 ? 16383 : nt + (size_t)k;
            for (int i = 0; i < out.nmodes && nt < 16000; i++) {
                const struct drm_mode_modeinfo *m = &out.modes[i];
                k = snprintf(et + nt, 16384 - nt, "  %ux%u%s %.3f Hz%s: %s%s%s, model %.1f\n", m->hdisplay, m->vdisplay, (m->flags & DRM_MODE_FLAG_INTERLACE) ? "i" : "", drmout_mode_mhz(m) / 1000.0,
                             drmout_same_timing(m, &out.mode) ? " (in use)" : "", !c.flags ? "-" : (fl[i] & MP_EXACT) ? "listed" : (fl[i] & MP_TWIN) ? "twin" : "not listed",
                             c.flags && (fl[i] & MP_AUTO) ? ", auto" : "", c.flags && (fl[i] & MP_SYNC) ? ", sync" : "", mp_model_us(mp_mhz(m), c.cam_mhz, !c.flags || (fl[i] & MP_SYNC)) / 1000.0);
                if (k > 0) nt = nt + (size_t)k > 16383 ? 16383 : nt + (size_t)k;
            }
            pthread_mutex_unlock(&modes_m);
            pthread_mutex_lock(&why_m);
            k = snprintf(et + nt, 16384 - nt, "--- in use\n%s\nRefresh Sync setting: %s, lock %s\nAA_HDMI_AUTO: %d\n", disp_why, rs_menu == 2 ? "AUTO" : rs_menu ? "ON" : "OFF", vl_mode ? "on" : "off", hdmi_auto);
            pthread_mutex_unlock(&why_m);
            if (k > 0) nt = nt + (size_t)k > 16383 ? 16383 : nt + (size_t)k;
            if (nt > 16383) nt = 16383;
        }
        zent_t e[5] = {{"info.txt", (const uint8_t *)info, o, 0, 0}, {ss.sample_path ? "stream.aadr" : "stream.aar3", raw, nraw, 0, 0}};
        int ne = 2;
        if (pgm) { e[ne].name = "field.pgm"; e[ne].d = pgm; e[ne].n = npgm; ne++; }
        if (et) { e[ne].name = "edid.txt"; e[ne].d = (const uint8_t *)et; e[ne].n = nt; ne++; }
        if (neb) { e[ne].name = "edid.bin"; e[ne].d = eb; e[ne].n = neb; ne++; }
        FILE *f = fopen(tmp, "wb");
        if (!f) why = "the card could not be written";
        else {
            int w = zip_write(f, e, ne, &tm);
            if (fflush(f) || fsync(fileno(f))) w = -1;          // (the data on the card before the rename: a card taken out
            if (fclose(f) || w || rename(tmp, path)) { why = "the card could not be written"; unlink(tmp); }   // right after SAVED keeps a whole file)
            else { const int dfd = open(aa_board.dvr_path, O_RDONLY | O_DIRECTORY); if (dfd >= 0) { (void)fsync(dfd); close(dfd); } }   // (the rename too)
        }
        aa_diag_release();
        free(et);
    }
    __atomic_store_n(&diag_pic_want, 0, __ATOMIC_RELEASE);
    free(pgm); free(info);
    if (why) { snprintf(diag_msg, sizeof diag_msg, "%s", why); diag_st = -1; fprintf(stderr, "app: diagnostic capture failed: %s\n", why); }
    else { snprintf(diag_msg, sizeof diag_msg, "%s", name); diag_st = 3; fprintf(stderr, "app: diagnostic capture saved: %s (%zu bytes of stream)\n", path, nraw); }
    return NULL;
}
static void diag_request(void) {                   // (menu thread, from ops_action)
    if (diag_st == 1 || diag_st == 2) return;
    size_t o = 0;
    for (int id = 0; id < UI_SET_COUNT && o < sizeof diag_settings; id++) {
        const char *k = ui_setting_key(id);
        if (k && g_ui) { const int n = snprintf(diag_settings + o, sizeof diag_settings - o, "%s=%d\n", k, ui_get(g_ui, id)); if (n > 0) o += (size_t)n; }
    }
    diag_msg[0] = 0; diag_st = 1;
    pthread_t th; pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &at, diag_thread, NULL)) { snprintf(diag_msg, sizeof diag_msg, "could not start"); diag_st = -1; }
    pthread_attr_destroy(&at);
}

// ---- the menu (ui/) ------------------------------------------------------------------------------------------
static int chan_khz[UI_BANDS * 8], search_n = UI_BANDS * 8;        // the channel table, in the UI's order
static void ops_tune(void *u, int khz) { (void)u; aa_tune(khz); fprintf(stderr, "app: tune %d MHz\n", khz / 1000); }
// The picture: the adjustments are the decoder's (aa_set_picture: a table and per-line constants, no cost per pixel;
// the recordings get them too). The HDMI connector's own brightness / contrast / saturation / hue stay at neutral
// (drmout.c sets them at start: they outlive the program). The standard decode is the only mode; ARDSP_PICMODE=2
// (environment) gives version 0.1.0's look, for comparing old recordings.
static aa_picture_t pic = {0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 1};   // (levelfix 1: the menu's default since settings version 10)
// SIGNAL > RECEPTION > Sample path (DMA by default, STANDARD the fallback): the DMA path needs the radio image's
// DMA-stream variant, which the mode switch (analogascention-ctl) loads at its start from this setting (the settings
// file's sample_path); so a change restarts the receiver: 4 s after the last step (the row is stepped live), the
// settings written first, then "ctl restart" (AA_CTL: the ctl that started this run, else the board's), which stops
// and starts again without going back to HD. sp_run: the path this run was started for (AA_PATH_LOADED, the path the
// ctl loaded the radio image for, else the setting; AA_SAMPLE_PATH over both). Only a step of the row restarts: the
// menu's first reading of the file does not (after the ctl's fallback the run's path differs from the setting).
static volatile int sp_menu = -1; static volatile unsigned sp_due; static int sp_run;
static void sample_path_poll(void) {
    if (sp_menu < 0 || !sp_due || (int)(now_ms() - sp_due) < 0) return;
    sp_due = 0;
    if (sp_menu == sp_run) return;
    if (getenv("AA_SAMPLE_PATH")) { fprintf(stderr, "app: sample path %s asked, but AA_SAMPLE_PATH is set for this run: no restart\n", sp_menu ? "DMA" : "standard"); return; }
    const char *ctl = getenv("AA_CTL") ? getenv("AA_CTL") : aa_board.restart;
    if (!ctl) { fprintf(stderr, "app: sample path %s asked: this board has no restart command (taken at the next start)\n", sp_menu ? "DMA" : "standard"); return; }
    if (g_ui) ui_save_now(g_ui);
    dvr_rec_finish();
    fprintf(stderr, "app: sample path %s asked: restarting the receiver (%s restart)\n", sp_menu ? "DMA" : "standard", ctl);
    char cmd[320]; snprintf(cmd, sizeof cmd, "setsid %s restart < /dev/null > /dev/null 2>&1 &", ctl);
    if (system(cmd)) {}
    sp_run = sp_menu;                                   // (once: the restart ends this run)
}
// SIGNAL > RECEPTION > Antennas (SELECT / FUSION, app/fusionsel.h): the pair stream's radio image is loaded by the mode
// switch from the settings file's "fusion", so a step of the row restarts the receiver the same way (4 s after the last
// step, the settings written first). fu_menu: the row's value after a step; the run's is aa_fusion_active().
static volatile int fu_menu = -1; static volatile unsigned fu_due;
static void fusion_poll(void) {
    if (fu_menu < 0 || !fu_due || (int)(now_ms() - fu_due) < 0) return;
    fu_due = 0;
    if (!fsel_restart(fu_menu, aa_fusion_active())) return;
    const char *ctl = getenv("AA_CTL") ? getenv("AA_CTL") : aa_board.restart;
    if (!ctl) { fprintf(stderr, "app: antennas %s asked: this board has no restart command (taken at the next start)\n", fu_menu ? "FUSION" : "SELECT"); return; }
    if (g_ui) ui_save_now(g_ui);
    dvr_rec_finish();
    fprintf(stderr, "app: antennas %s asked: restarting the receiver (%s restart)\n", fu_menu ? "FUSION" : "SELECT", ctl);
    char cmd[320]; snprintf(cmd, sizeof cmd, "setsid %s restart < /dev/null > /dev/null 2>&1 &", ctl);
    if (system(cmd)) {}
    fu_menu = -1;                                       // (once: the restart ends this run)
}
// the settings file's sample_path (read before the engine starts; the menu itself loads the file later): DMA (1) by
// default and in files older than settings version 8, whose 0 was everybody's (ui/settings.c set_load: the same rule)
static int conf_sample_path(const char *path) {
    FILE *f = path ? fopen(path, "r") : NULL; char ln[128]; int v = 1, ver = 1;
    if (!f) return 1;
    while (fgets(ln, sizeof ln, f)) {
        if (!strncmp(ln, "sample_path:", 12)) v = atoi(ln + 12) == 1 ? 1 : 0;
        else if (!strncmp(ln, "settings_version:", 17)) ver = atoi(ln + 17);
    }
    fclose(f);
    return v || ver < 8;
}
static void ops_setting(void *u, int id, int v) {
    (void)u;
    if (!pic.mode && getenv("ARDSP_PICMODE")) pic.mode = atoi(getenv("ARDSP_PICMODE"));
    switch (id) {
        case UI_SET_BLACK_LEVEL: pic.setup = v == UI_AUTO ? -1 : v; aa_set_picture(&pic); break;   // (tenths of IRE)
        case UI_SET_GAMMA:       pic.gamma = v; aa_set_picture(&pic); break;
        case UI_SET_HIGHLIGHTS:  pic.highlights = v; aa_set_picture(&pic); break;
        case UI_SET_BRIGHTNESS:  pic.brightness = v; aa_set_picture(&pic); break;
        case UI_SET_CONTRAST:    pic.contrast = v; aa_set_picture(&pic); break;
        case UI_SET_WHITE_LEVEL: pic.white = v; aa_set_picture(&pic); break;
        case UI_SET_COLOUR_TEMP: pic.temp = v; aa_set_picture(&pic); break;
        case UI_SET_TINT:        pic.tint = v; aa_set_picture(&pic); break;
        case UI_SET_LEVEL_FIX:   pic.levelfix = v; aa_set_picture(&pic); break;
        case UI_SET_SATURATION:  pic.saturation = v; aa_set_picture(&pic); break;
        case UI_SET_HUE:         pic.hue = v; aa_set_picture(&pic); break;
        case UI_SET_SHARPNESS:  aa_set_sharpness(v); break;
        case UI_SET_DMA_DETAIL:                       // (DMA wide's luma taps, live, also at start-up; the standard path and
            // DMA narrow ignore it. ARDSP_DMAW_LCOMP in the environment wins for the run (tests). CRISP takes FINE's taps
            // while the signal is weak: the engine's)
            if (getenv("ARDSP_DMAW_LCOMP")) { fprintf(stderr, "app: DMA detail %d asked; ARDSP_DMAW_LCOMP=%s holds for this run\n", v, getenv("ARDSP_DMAW_LCOMP")); break; }
            if (v < 0 || v > 2) v = 0;
            aa_set_dma_detail(v); fprintf(stderr, "app: DMA detail %d (menu)\n", v); break;
        case UI_SET_AUDIO: {                          // (the transmitter's sound over HDMI: Sample path DMA, wide filter. Live, also at
            // start-up. OFF (the default): the engine's sound stage does not run and the HDMI output carries silence as before.
            // AA_AUDIO_KHZ in the environment holds over the menu's choice for the run (tests: any subcarrier in 100 kHz steps; 0 off))
            int khz = v == 1 ? 6500 : v == 2 ? 6000 : 0;
            if (getenv("AA_AUDIO_KHZ")) khz = atoi(getenv("AA_AUDIO_KHZ"));
            if (!sp_run) khz = 0;                         // (the standard path's stream does not carry it)
            if (khz != aa_audio_khz()) fprintf(stderr, "app: audio %s (menu %d)\n", khz ? khz == 6000 ? "on, 6.0 MHz subcarrier" : khz == 6500 ? "on, 6.5 MHz subcarrier" : "on, AA_AUDIO_KHZ's subcarrier" : "off", v);
            aa_set_audio(khz); audio_live(khz ? aa_audio_read : NULL, khz ? aa_audio_trim : NULL);
            break;
        }
        case UI_SET_NOISE_REDUCTION: aa_set_noise_reduction(v); break;
        case UI_SET_COLOUR:     aa_set_colour(v); break;
        case UI_SET_ASPECT:     drmout_aspect(&out, v); if ((lowlat || racing) && have_out && use_plane && !playing) { show_req_vis = plane_vis; show_req = 1; } break;   // (lowest delay: no flips put it up)
        case UI_SET_MIRROR:     pic_mirror = v; dvr_rec_view(pic_mirror, pic_flip); usbvideo_view(pic_mirror, pic_flip); break;
        case UI_SET_FLIP:       pic_flip = v; dvr_rec_view(pic_mirror, pic_flip); usbvideo_view(pic_mirror, pic_flip); break;
        case UI_SET_USB_VIDEO:  if (!getenv("AA_USB_VIDEO")) usbvideo_set(v); break;   // (AA_USB_VIDEO=0 / 1 holds for the run: tests)
        case UI_SET_FIELD_DISPLAY: menu_fields = v >= FO_SAME_ROWS && v <= FO_STEADY ? v : FO_STEADY; if (cmd_fields < 0) field_mode = menu_fields; break;   // (the live picture; recordings: on_field)
        case UI_SET_DVR_ON_LOSS: dvr_pause_on_loss = v != 0; if (!v) sig_locked = 1; break;
        case UI_SET_NEGATIVE:   menu_invert = v != 0; break;
        case UI_SET_GAIN:       aa_set_gain(v == UI_AUTO ? -1 : 16 + 4 * v); break;      // levels 1..10 = gain 20..56
        case UI_SET_NO_SIGNAL:  aa_set_no_signal(v); break;
        case UI_SET_DISPLAY:    menu_lowlat = v == 1; menu_low = v == 2;
            // (the Display by the screen: the stored settings being taken (no menu yet): chosen if not the default or the
            // marker says so; a change in the menu: chosen from now on, the marker written)
            if (!g_ui) disp_user = v != 0 || disp_marker(0);
            else if (disp_user != 1) { disp_user = 1; disp_marker(1); fprintf(stderr, "app: display: Display %d picked in the menu: kept from now on (no Display by the screen)\n", v); }
            if (have_out && !user_sel.mhz) repick_request();   // (AUTO's rate suits the Display setting)
            break;
        case UI_SET_VSYNC_LOCK:                       // (0 off, 1 on, 2 AUTO: by the screen; AA_VSYNC_LOCK wins for the run)
            if (rs_menu != v) { rs_menu = v; if (vl_ready) vl_auto(); if (have_out && !user_sel.mhz && hdmi_auto) repick_request(); }   // (the model counts the lock)
            break;
        case UI_SET_FINE_TUNE:  aa_set_lo_offset(-3000 + (v == UI_AUTO ? 0 : v * 1000)); break;
        case UI_SET_STANDARD:   aa_set_standard(v); break;                     // 0 auto, 1 NTSC, 2 PAL
        case UI_SET_SEARCH_BANDS: search_n = v ? 48 : UI_BANDS * 8; break;                // 48 = the common bands A B E F R L
        case UI_SET_ANTENNA:    aa_set_antenna(v); break;                      // 0 auto, 1 A, 2 B (the row only shows when the radio can)
        case UI_SET_DIVERSITY:  aa_set_diversity(v); break;                    // (reception tests: research/reception)
        case UI_SET_WEAK_ASSIST: aa_set_weak_assist(v); break;
        case UI_SET_FADE_HOLD:  aa_set_fade_hold(v); break;
        case UI_SET_NARROW:     aa_set_narrow(v); break;
        case UI_SET_SAMPLE_PATH:   if (g_ui) { sp_menu = v; sp_due = now_ms() + 4000; } break;
        case UI_SET_FUSION:        if (g_ui) { fu_menu = v; fu_due = now_ms() + 4000; } break;   // (a step of the row: a restart, see fusion_poll)   // (a step of the row: a restart, see sample_path_poll; not the menu's first reading)
        case UI_SET_RXLOG:      rxlog_mode = v; break;                         // (rxlog_poll starts and stops it)
        default: break;                               // start-up is the mode switch's; DVR quality is read at REC; the rest is the UI's own
    }
}
static void ops_action(void *u, int id) {
    (void)u;
    switch (id) {
        case UI_ACT_SEARCH_START:  aa_search_start(chan_khz, search_n); break;
        case UI_ACT_SEARCH_CANCEL: aa_search_cancel(); break;
        case UI_ACT_RECORD_TOGGLE: record_toggle(g_ui ? ui_get(g_ui, UI_SET_DVR_QUALITY) : 6); break;
        case UI_ACT_DIAG_CAPTURE:  diag_request(); break;
        case UI_ACT_BACK_TO_HD:
            fprintf(stderr, "app: back to HD requested\n");
            dvr_rec_finish();                           // (an open recording would otherwise be handed to the programs started next)
            if (aa_board.back_to_hd) { char cmd[256]; snprintf(cmd, sizeof cmd, "setsid %s < /dev/null > /dev/null 2>&1 &", aa_board.back_to_hd); if (system(cmd)) {} }
            break;
        default: break;
    }
}
// The recordings list: read once per rec_count (when the list screen opens or the set of files changed) and answered
// from here, so that rec_info, called for every row, touches no files. Only the menu thread uses it.
#define REC_MAX 2000                                   // (the menu reads at most this many)
static dvr_file_t *rec_list; static int rec_n;
static int ops_rec_count(void *u) {
    (void)u;
    if (!rec_list) rec_list = malloc(sizeof(dvr_file_t) * REC_MAX);
    rec_n = rec_list ? dvr_list(rec_list, REC_MAX) : 0;
    return rec_n;
}
static int ops_rec_info(void *u, int i, ui_rec_info_t *o) {
    (void)u;
    if (i < 0 || i >= rec_n) return -1;
    const dvr_file_t *f = &rec_list[i];
    snprintf(o->name, sizeof o->name, "%s", f->name); o->seconds = f->seconds; o->size_mb = f->size_mb;
    // the menu shows the time as UTC: hand it local time
    struct tm tm; const time_t t = (time_t)f->mtime; localtime_r(&t, &tm); o->mtime = f->mtime + tm.tm_gmtoff;
    return 0;
}
static int ops_rec_play(void *u, int i) { (void)u; return (i >= 0 && i < rec_n) ? play_start(rec_list[i].name) : -1; }
static void ops_rec_delete(void *u, int i) {
    (void)u;
    if (i >= 0 && i < rec_n) { const int r = dvr_delete(rec_list[i].name); fprintf(stderr, "app: delete %s%s\n", rec_list[i].name, r ? ": failed" : ""); }
}
static void ops_player(void *u, int cmd, int arg) {
    (void)u;
    switch (cmd) {
        case UI_PLAYER_PAUSE: dvr_play_pause(arg); break;
        case UI_PLAYER_SEEK:  dvr_play_seek(arg); break;
        case UI_PLAYER_STOP:  play_stop(); break;
        default: break;
    }
}
static const char *display_hint(void);
static int read_int_file(const char *p) { char b[32]; int fd = p ? open(p, O_RDONLY) : -1; if (fd < 0) return 0; const ssize_t n = read(fd, b, sizeof b - 1); close(fd); if (n <= 0) return 0; b[n] = 0; return atoi(b); }
// Reception log (SIGNAL tests; aa_rxlog_start): Reception log WITH DVR writes one next to each recording, the same
// name with .csv; ALWAYS one per run of the receiver (AnalogAscention_log_DATE_TIME.csv). Started and stopped here, on
// the menu thread (idle class); the display's counters go to it from here too.
static int rxlog_kind;                             // 0 none, 1 with a recording, 2 always
static void rxlog_poll(void) {
    aa_rxlog_display(fields_dropped, refr_repeat);
    if (!aa_board.dvr_path || !engine_up) return;
    const int act = aa_rxlog_active();
    if (act && ((rxlog_kind == 1 && (rxlog_mode != 1 || !dvr_rec_active())) || (rxlog_kind == 2 && rxlog_mode != 2))) {
        aa_rxlog_stop(); fprintf(stderr, "app: reception log stopped\n"); rxlog_kind = 0; return;
    }
    if (act) return;
    char path[320];
    if (rxlog_mode == 1 && dvr_rec_active()) {
        dvr_rec_path(path, sizeof path);
        const size_t l = strlen(path);
        if (l < 5) return;                                   // (the recorder has not opened its file yet)
        strcpy(path + l - 4, ".csv");
        if (!aa_rxlog_start(path, "with a recording")) { rxlog_kind = 1; fprintf(stderr, "app: reception log %s\n", path); }
        else rxlog_mode = -1;                                // (could not write it: not again until the setting changes)
    } else if (rxlog_mode == 2) {
        time_t t = time(NULL); struct tm tm; localtime_r(&t, &tm);
        snprintf(path, sizeof path, "%s/AnalogAscention_log_%04d%02d%02d_%02d%02d%02d.csv", aa_board.dvr_path, tm.tm_year + 1900, tm.tm_mon + 1,
                 tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
        if (!aa_rxlog_start(path, "always")) { rxlog_kind = 2; fprintf(stderr, "app: reception log %s\n", path); }
        else rxlog_mode = -1;
    }
}
static void ui_fill(ui_state_t *s) {
    static int slow; static int free_mb, temp, cap_mhz;
    aa_status_t st; aa_get_status(&st);
    aa_search_t se; aa_search_get(&se);
    memset(s, 0, sizeof *s);
    s->khz = aa_tuned_khz(); s->locked = st.locked; s->cn_db = (int)lrint(st.cn_db < 0 ? 0 : st.cn_db > 40 ? 40 : st.cn_db);
    s->antenna = st.antenna; s->pal = st.pal;
    s->searching = se.active; s->search_total = se.total; s->search_khz = s->khz; s->search_done = se.done;
    memcpy(s->search_level, se.level, sizeof s->search_level < sizeof se.level ? sizeof s->search_level : sizeof se.level);
    for (int i = 0; i < se.n_hits && i < 8; i++) { s->found[i].khz = se.hit[i].khz; s->found[i].cn_db = se.hit[i].cn_db; s->found[i].pal = se.hit[i].pal; s->found[i].has_picture = se.hit[i].has_picture; }
    s->n_found = se.n_hits;
    if (slow-- <= 0) {                                 // once every few seconds
        slow = 40;
        struct statvfs vf; free_mb = !aa_board.dvr_path || statvfs(aa_board.dvr_path, &vf) ? 0 : (int)((uint64_t)vf.f_bavail * vf.f_frsize >> 20);
        temp = read_int_file(aa_board.temp_path) / 1000;
        // (the CPU clock's cap: the thermal limit lowers policy0's scaling_max_freq below cpuinfo_max_freq; the engine
        // sheds load by it too, aa_set_cpu_capped)
        const int fmax = read_int_file("/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq") / 1000, fcap = read_int_file("/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq") / 1000;
        const int c2 = fmax > 0 && fcap > 0 && fcap < fmax ? fcap : 0;
        if (c2 != cap_mhz) { fprintf(stderr, "app: CPU clock %s (%d of %d MHz; SoC %d C)\n", c2 ? "capped" : "no longer capped", c2 ? c2 : fmax, fmax, temp); aa_set_cpu_capped(c2 ? 100 - 100 * c2 / fmax : 0); }
        cap_mhz = c2;
    }
    s->recording = dvr_rec_active(); s->rec_seconds = dvr_rec_seconds();
    s->playing = playing; s->play_paused = dvr_play_paused(); s->play_seconds = dvr_play_seconds(); s->play_total_seconds = dvr_play_total();
    s->rec_changed = dvr_generation();
    // A play request that failed: the player screen has been opened and leaves on `playing` going 1 -> 0, so it is
    // shown 1 once (the next fill says 0, as for the end of a file).
    { const int rt = aa_radio_temp_c(); s->radio_temp_c = rt <= -1000 ? 0 : rt == 0 ? 1 : rt; }
    s->dvr_free_mb = free_mb; s->temp_c = temp; s->cpu_cap_mhz = cap_mhz; s->radio_image = radio_image_name(); s->version = AA_VERSION;
    s->can_force_antenna = aa_can_force_antenna(); s->can_diversity = aa_can_diversity_scheme();
#ifdef AA_FUSION
    s->can_fusion = fsel_can(1, sp_run, getenv("AA_FUSION_AVAIL"), aa_fusion_active());
#else
    s->can_fusion = 0;
#endif
    // (sample path DMA on the 16 MHz stream: one antenna in the stream, said under the Antenna row)
    s->antenna_hint = !st.auto_is_a ? "" : st.b_narrow ? "DMA: AUTO stays on antenna A; B uses the narrow filter" : "DMA: antenna A only on this radio image";
    rxlog_poll();
    // the display mode
    s->out_modes_gen = out_gen; s->out_w = have_out ? cur_w : 0; s->out_h = have_out ? cur_h : 0; s->out_millihz = have_out ? cur_mhz : 0;
    s->can_vsync_lock = can_lock && lock_menu(); s->display_hint = display_hint();
    {   // SYSTEM > Screen (copied by the library)
        static char nm[24], why[128];
        pthread_mutex_lock(&why_m); memcpy(nm, scr_name, sizeof nm); memcpy(why, disp_why, sizeof why); pthread_mutex_unlock(&why_m);
        s->screen_name = nm; s->screen_why = why;
    }
    s->can_diag = aa_board.dvr_path != NULL; s->diag = diag_st; s->diag_msg = diag_msg;
}
// The menu's display modes (SIGNAL > Resolution / Refresh rate): the screen's modes as the kernel validated them
// (the link and the display controller can carry them), filtered and one per size and rate (app/modepick.c). Called
// from the menu thread.
static int ops_out_modes(void *u, ui_out_mode_t *list, int max) {
    (void)u;
    mp_sel_t l[UI_OUT_MAX_MODES]; unsigned char fl[DRMOUT_MAXMODES];
    pthread_mutex_lock(&modes_m);
    const mp_ctx_t c = mode_ctx(fl);
    const int n = mp_list(out.modes, out.nmodes, &c, l, max < UI_OUT_MAX_MODES ? max : UI_OUT_MAX_MODES);
    pthread_mutex_unlock(&modes_m);
    for (int i = 0; i < n; i++) { list[i].w = l[i].w; list[i].h = l[i].h; list[i].millihz = l[i].mhz; }
    ui_list_read = 1;
    return n;
}
// SIGNAL > HDMI test's modes, best first (app/modepick.c mp_rank: the automatic choice first, then by the latency model;
// with an EDID the modes it lists, then the twins it does not trust for AUTO). Called from the menu thread.
static int ops_out_candidates(void *u, ui_out_mode_t *list, int max) {
    (void)u;
    unsigned char fl[DRMOUT_MAXMODES]; int idx[UI_OUT_MAX_MODES], n;
    pthread_mutex_lock(&modes_m);
    const mp_ctx_t c = mode_ctx(fl);
    n = mp_rank(out.modes, out.nmodes, &c, idx, max < UI_OUT_MAX_MODES ? max : UI_OUT_MAX_MODES);
    for (int i = 0; i < n; i++) { list[i].w = out.modes[idx[i]].hdisplay; list[i].h = out.modes[idx[i]].vdisplay; list[i].millihz = mp_mhz(&out.modes[idx[i]]); }
    pthread_mutex_unlock(&modes_m);
    fprintf(stderr, "app: display: HDMI test modes:"); for (int i = 0; i < n; i++) fprintf(stderr, " %dx%d@%.3f", list[i].w, list[i].h, list[i].millihz / 1000.0); fprintf(stderr, "\n");
    return n;
}
// Set a mode (0 = automatic, size and rate each): the display thread does it while this (idle-class) menu thread
// waits; the picture stops only for the modeset itself. The first call after a list read is the menu's stored mode:
// with -W / -H / -R on the command line that one is not applied (the command line wins for the run).
static int ops_out_apply(void *u, int w, int h, int millihz) {
    (void)u;
    const int stored = ui_list_read; ui_list_read = 0;
    if (cli_sel && stored) { static int said; if (!said) { said = 1; fprintf(stderr, "app: display: the command line's mode is kept (the menu's stored one is not applied)\n"); } return 0; }
    const mp_sel_t s = {w, h, millihz};
    const int r = mode_request(&s);
    fprintf(stderr, "app: display: menu asked %dx%d at %.3f Hz (0 = automatic): %s\n", w, h, millihz / 1000.0, r ? "not set" : "ok");
    return r;
}
// One line under the menu's Display row about what the settings do together (nothing is refused, only explained):
// the lowest-delay display tears when the screen's rate is not the camera's; flip mode judders at a rate that is
// neither the camera's nor a multiple of it; Refresh Sync's own reason when it cannot follow.
static const char *display_hint(void) {
    static char b[96];
    if (!have_out) return "";
    const int cam = field_pal ? 50000 : 59940, disp = cur_mhz;
    char rs[16], rc[16]; mp_rate_str(rs, sizeof rs, disp); mp_rate_str(rc, sizeof rc, cam);
    if (vl_mode && vk.note[0]) return vk.note;
    if (by_screen_low() && !menu_low && !menu_lowlat) return low_on ? (racing ? "AUTO: LOW DELAY, rows ahead of the beam. Change Display to keep one" : "AUTO: LOW DELAY, whole frames until the rows fit") : "AUTO: TEAR-FREE, no LOW DELAY at this rate";
    if (disp_auto_env == 2 && auto_allowed() && !menu_low && !menu_lowlat) return "AUTO: TEAR-FREE, no Refresh Sync at the camera's rate here";
    if (disp_auto_env == 2 && disp_user != 1 && !lowlat_hook && !menu_low && !menu_lowlat) return "AUTO: TEAR-FREE, screen unknown (no EDID)";
    if (auto_state == 1) return "AUTO: LOWEST DELAY with Refresh Sync. Change Display to keep one";
    if (auto_state == 2) return "AUTO: whole frames until Refresh Sync is in step";
    if (disp_auto_env == 1 && disp_user != 1 && !lowlat_hook && !menu_low && !menu_lowlat) return "AUTO: TEAR-FREE, no Refresh Sync at the camera's rate here";
    if (menu_low && !lowlat && !low_on) return pic_flip || out.dst_zoom ? "LOW DELAY shows whole frames: Flip / Zoom" : "LOW DELAY shows whole frames at this rate";
    if (lowlat && !mp_in_class(disp, cam, 1)) { snprintf(b, sizeof b, "Tears: screen %s Hz, camera %s Hz", rs, rc); return b; }
    if (!lowlat && !mp_in_class(disp, cam, 1) && !mp_in_class(disp, cam, 2) && !mp_in_class(disp, cam, 3) && !mp_in_class(disp, cam, 4)) {
        snprintf(b, sizeof b, "Judder: screen %s Hz, camera %s Hz", rs, rc); return b;
    }
    if (lowlat && !vl_mode && can_lock && lock_menu()) return "A tear line drifts by; Refresh Sync holds it";
    return "";
}

// ---- test hooks (debug) --------------------------------------------------------------------------------------
// the menu layer as it is on screen, for looking at it without a display: /tmp/analogascention-osd.argb = u32 width,
// u32 height, then the ARGB8888 (premultiplied) pixels
static void osd_dump(void) {
    if (!out.oplane) return;
    FILE *f = fopen(AA_HOOK "osd.tmp", "wb");
    if (!f) return;
    pthread_mutex_lock(&osd_m);
    const uint32_t hd[2] = {(uint32_t)out.ow, (uint32_t)out.oh};
    fwrite(hd, 4, 2, f);
    for (int y = 0; y < out.oh; y++) fwrite(out.opx[0] + (size_t)y * out.opitch, 4, (size_t)out.ow, f);
    pthread_mutex_unlock(&osd_m);
    fclose(f); rename(AA_HOOK "osd.tmp", AA_HOOK "osd.argb");
}
// debug hook "cmd", /tmp/analogascention-cmd holding one line:  tune MHZ | rate MILLIHERTZ (display refresh, same size) | fields N |
// mode W H MILLIHERTZ (0 = automatic) | modes (the menu's list) | probe (a hot-plug) | redetect | lock 0/1/2 |
// lockstyle 0/1/2 [PULL] (the lock's style, vlock.c; PULL: its pulling-in span in lines) | display
// (its figures) | aspect 0..2 | antenna 0..2 | prop NAME VALUE |
// osddump | scan | scanprint | keys | rec (start / stop) | list | play [N] | playstop | pause 0/1 | seek SECONDS | pos |
// diag (SYSTEM > Diagnostic capture, as from the menu; the settings part is then taken on this, the menu's, thread too)
static void cmd_if_asked(void) {
    FILE *f = fopen(AA_HOOK "cmd", "r");
    if (!f) return;
    char ln[128] = ""; if (!fgets(ln, sizeof ln, f)) ln[0] = 0;
    fclose(f); unlink(AA_HOOK "cmd");
    char name[64]; int a = 0, b = 0, c3 = 0, showpos = 0;
    if (sscanf(ln, "tune %d", &a) == 1) { const int r = aa_tune(a * 1000); fprintf(stderr, "app: tune %d MHz -> %d\n", a, r); }
    else if (sscanf(ln, "rate %d", &a) == 1) { const mp_sel_t s = {cur_w, cur_h, a}; const int r = mode_request(&s); fprintf(stderr, "app: display rate %.3f Hz asked: %s\n", a / 1000.0, r ? "not set" : "ok"); }
    else if (sscanf(ln, "mode %d %d %d", &a, &b, &c3) == 3) { const mp_sel_t s = {a, b, c3}; const int r = mode_request(&s); fprintf(stderr, "app: display mode %dx%d at %.3f Hz asked: %s\n", a, b, c3 / 1000.0, r ? "not set" : "ok"); display_report("app: display"); }
    else if (!strncmp(ln, "modes", 5)) {
        ui_out_mode_t l[UI_OUT_MAX_MODES]; const int n = ops_out_modes(NULL, l, UI_OUT_MAX_MODES); ui_list_read = 0;
        pthread_mutex_lock(&modes_m); log_screen("modes"); pthread_mutex_unlock(&modes_m);
        for (int i = 0; i < n; i++) fprintf(stderr, "app: display mode %d: %d %d %d\n", i, l[i].w, l[i].h, l[i].millihz);
        pthread_mutex_lock(&modes_m);
        unsigned char fl[DRMOUT_MAXMODES]; const mp_ctx_t c = mode_ctx(fl);
        for (int i = 0; i < out.nmodes; i++) { const struct drm_mode_modeinfo *m = &out.modes[i]; fprintf(stderr, "app: kernel mode %d: %ux%u%s at %.3f Hz, clock %u kHz, %u x %u, vsync %u-%u, type 0x%x flags 0x%x; EDID %s%s%s%s, model %.1f ms\n", i, m->hdisplay, m->vdisplay, (m->flags & DRM_MODE_FLAG_INTERLACE) ? "i" : "", drmout_mode_mhz(m) / 1000.0, m->clock, m->htotal, m->vtotal, m->vsync_start, m->vsync_end, m->type, m->flags,
                                                   !c.flags ? "-" : (fl[i] & MP_EXACT) ? "listed" : (fl[i] & MP_TWIN) ? "twin" : "not listed", c.flags && (fl[i] & MP_AUTO) ? " auto" : "", c.flags && (fl[i] & MP_SYNC) ? " sync" : "", "",
                                                   mp_model_us(mp_mhz(m), c.cam_mhz, !c.flags || (fl[i] & MP_SYNC)) / 1000.0); }
        pthread_mutex_unlock(&modes_m);
    }
    else if (!strncmp(ln, "probe", 5)) { hp_from_event = 1; hp_pending = 1; fprintf(stderr, "app: display: probe asked\n"); }
    else if (!strncmp(ln, "redetect", 8)) { redetect_req = 1; fprintf(stderr, "app: display: re-detect asked\n"); }
    else if (sscanf(ln, "lockstyle %d %d", &a, &b) >= 1) { if (a >= 0 && a <= 2) { vl_pull_req = b > 0 && b <= 20 ? b : 0; vl_style_req = a; } fprintf(stderr, "app: display lock style %d asked\n", a); }
    else if (sscanf(ln, "lock %d", &a) == 1) { vl_force = a < 0 ? -1 : can_lock ? a : 0; if (vl_force >= 0) vl_mode = vl_force; vl_auto(); fprintf(stderr, "app: display lock %d asked (available: %d; -1: by the setting)\n", a, can_lock); }
    else if (!strncmp(ln, "display", 7)) display_report("app: display");
    else if (sscanf(ln, "aspect %d", &a) == 1) { drmout_aspect(&out, a); fprintf(stderr, "app: aspect %d\n", a); }
    else if (sscanf(ln, "antenna %d", &a) == 1) { aa_set_antenna(a); fprintf(stderr, "app: antenna %d (radio can hold one: %d)\n", a, aa_can_force_antenna()); }
    // (reception tests: "diversity N" 0 frame / 1 last-line probe / 2 per line, "weak N", "hold MS", "narrow N" 0 off / 1 auto /
    // 2 always, "rxlog N" 0 off / 1 with recordings / 2 always; the menu not told)
    else if (sscanf(ln, "diversity %d", &a) == 1) { aa_set_diversity(a); fprintf(stderr, "app: diversity %d (radio can: %d)\n", a, aa_can_diversity_scheme()); }
    else if (sscanf(ln, "weak %d", &a) == 1) { aa_set_weak_assist(a); fprintf(stderr, "app: weak signal assist %d\n", a); }
    else if (sscanf(ln, "hold %d", &a) == 1) { aa_set_fade_hold(a); fprintf(stderr, "app: fade hold %d ms\n", a); }
    else if (sscanf(ln, "narrow %d", &a) == 1) { aa_set_narrow(a); fprintf(stderr, "app: narrow filter %d\n", a); }
    else if (sscanf(ln, "afc %d %d", &a, &b) == 2) { aa_set_afc_target(a / 100.0, b / 100.0); fprintf(stderr, "app: AFC targets wide %d narrow %d (10 kHz)\n", a, b); }
    else if (sscanf(ln, "ncolour %d", &a) == 1) { aa_set_narrow_colour(a); fprintf(stderr, "app: narrow colour %d\n", a); }
    else if (sscanf(ln, "rlev %d", &a) == 1) { aa_set_weak_decoder(a, -1, -1); fprintf(stderr, "app: robust levels %d\n", a); }
    else if (sscanf(ln, "cr %d", &a) == 1) { aa_set_weak_decoder(-1, a, -1); fprintf(stderr, "app: click repair %d\n", a); }
    else if (sscanf(ln, "lowsync %d", &a) == 1) { aa_set_weak_decoder(-1, -1, a); fprintf(stderr, "app: low-signal sync %d\n", a); }
    else if (sscanf(ln, "usbvideo %d", &a) == 1) { usbvideo_set(a); }      // (USB video on / off, the menu not told)
    else if (!strncmp(ln, "usbstat", 7)) { unsigned long long fr, sk; double cm; usbvideo_stats(&fr, &sk, &cm); fprintf(stderr, "app: usbvideo state %d, %llu pictures, %llu fields not sent, %.2f ms CPU a picture\n", usbvideo_state(), fr, sk, cm); }
    else if (sscanf(ln, "rxlog %d", &a) == 1) { rxlog_mode = a; fprintf(stderr, "app: reception log mode %d\n", a); }
    // (picture test: "fields N" the Field display for the run, 0 STEADY OSD, 1 STEADY PICTURE, 2 STEADY, -1 the menu's
    // again; the menu not told. The hook file "bob" still wins: STEADY PICTURE while it is there)
    else if (sscanf(ln, "fields %d", &a) == 1) {
        cmd_fields = a >= FO_SAME_ROWS && a <= FO_STEADY ? a : -1; field_mode = cmd_fields >= 0 ? cmd_fields : menu_fields;
        fprintf(stderr, "app: field display %s%s\n", field_name(field_mode), cmd_fields < 0 ? " (the menu's)" : "");
    }
    // (picture tests: the decoder's settings directly, the menu not told: "pic BRIGHTNESS CONTRAST SATURATION HUE GAMMA
    // BLACK HIGHLIGHTS [WHITE TEMP TINT LEVELFIX]" in the decoder's units - gamma in hundredths, black -1 (auto) or tenths
    // of IRE, white in IRE - and "sharp N", "colour N"; the menu's own values come back with its next change or a restart)
    else if (!strncmp(ln, "pic ", 4)) {
        aa_picture_t p = pic;
        if (sscanf(ln + 4, "%d %d %d %d %d %d %d %d %d %d %d", &p.brightness, &p.contrast, &p.saturation, &p.hue, &p.gamma, &p.setup, &p.highlights,
                   &p.white, &p.temp, &p.tint, &p.levelfix) >= 7) {
            aa_set_picture(&p);
            fprintf(stderr, "app: picture brightness %d contrast %d %% saturation %d %% hue %d gamma %.2f black %d highlights %d white %d temp %d tint %d levelfix %d\n",
                    p.brightness, p.contrast, p.saturation, p.hue, p.gamma / 100.0, p.setup, p.highlights, p.white, p.temp, p.tint, p.levelfix);
        }
    }
    else if (sscanf(ln, "sharp %d", &a) == 1) { aa_set_sharpness(a); fprintf(stderr, "app: sharpness %d\n", a); }
    // (picture tests on DMA wide: "dmadetail N" the luma taps' detail mode (ardsp_set_dma_detail), "dmagate LO HI" the
    // colour gate's thresholds in hundredths; the menu not told (PICTURE > DMA detail offers 0 / 1 / 2): they hold until
    // the menu's next change or the next start)
    else if (sscanf(ln, "dmadetail %d", &a) == 1) { aa_set_dma_detail(a); fprintf(stderr, "app: DMA detail %d\n", a); }
    // (sound tests: "audio KHZ" the sound subcarrier (0 off; the menu not told), "audiostat" the engine's and the player's state)
    else if (sscanf(ln, "audio %d", &a) == 1) { aa_set_audio(a); audio_live(a > 0 ? aa_audio_read : NULL, a > 0 ? aa_audio_trim : NULL); fprintf(stderr, "app: audio subcarrier %d kHz\n", a); }
    else if (!strncmp(ln, "audiostat", 9)) {
        aa_audio_info_t ai; aa_audio_info(&ai); unsigned long long pl_, dry_, drp_; double lead_, trim_; audio_live_stat(&pl_, &dry_, &drp_, &lead_, &trim_);
        fprintf(stderr, "app: audio %d kHz %+.1f kHz, %s (spread %.2f, ~%.0f kHz deviation), engine samples %llu; player: played %llu, ran dry %llu, dropped %llu, buffer %.1f ms, trim %+.0f ppm\n",
                ai.khz, ai.off_khz, ai.playing ? "subcarrier found" : "no subcarrier", ai.spread, ai.dev_khz, (unsigned long long)ai.samples, pl_, dry_, drp_, lead_, trim_);
    }
    else if (strncmp(ln, "dmagate ", 8) == 0) {   // dmagate LO HI: one gate at every level; dmagate LO HI SLO SHI: weak, strong
        int g[4]; const int k = sscanf(ln + 8, "%d %d %d %d", &g[0], &g[1], &g[2], &g[3]);
        if (k == 4) { aa_set_dma_chroma_gates(g[0], g[1], g[2], g[3]); fprintf(stderr, "app: DMA colour gate weak %d %d, strong %d %d\n", g[0], g[1], g[2], g[3]); }
        else if (k >= 2) { aa_set_dma_chroma_gate(g[0], g[1]); fprintf(stderr, "app: DMA colour gate %d %d (weak and strong)\n", g[0], g[1]); }
    }
    else if (sscanf(ln, "colour %d", &a) == 1) { aa_set_colour(a); fprintf(stderr, "app: colour %d\n", a); }
    else if (sscanf(ln, "prop %63s %d", name, &b) == 2) { const int r = drmout_conn_prop(&out, name, (uint64_t)b); fprintf(stderr, "app: %s = %d -> %d\n", name, b, r); }
    else if (sscanf(ln, "trk %d", &a) == 1) { aa_set_dma_track(a); fprintf(stderr, "app: DMA tracking filter %d\n", a); }
    else if (!strncmp(ln, "osddump", 7)) osd_dump();
    else if (!strncmp(ln, "diag", 4)) { diag_request(); fprintf(stderr, "app: diagnostic capture asked\n"); }
    else if (!strncmp(ln, "rec", 3)) { record_toggle(6); fprintf(stderr, "app: recording %s\n", dvr_rec_active() ? "on" : "off"); }
    else if (!strncmp(ln, "playstop", 8)) play_stop();
    else if (sscanf(ln, "seek %d", &a) == 1) { dvr_play_seek(a); showpos = 1; }
    else if (sscanf(ln, "pause %d", &a) == 1) { dvr_play_pause(a); showpos = 1; }
    else if (!strncmp(ln, "pos", 3)) showpos = 1;
    else if (!strncmp(ln, "list", 4) || !strncmp(ln, "play", 4)) {     // list: how long listing takes; play [N]: the Nth newest
        static dvr_file_t fl[REC_MAX]; const unsigned t0 = now_ms(); const int n = dvr_list(fl, REC_MAX); const unsigned dt = now_ms() - t0;
        fprintf(stderr, "app: %d recordings listed in %u ms\n", n, dt);
        for (int i = 0; i < n && i < 8; i++) fprintf(stderr, "app: recording %d: %s, %d s, %d MB\n", i, fl[i].name, fl[i].seconds, fl[i].size_mb);
        if (ln[1] == 'l' && n) { if (sscanf(ln, "play %d", &a) != 1 || a < 0 || a >= n) a = 0; play_start(fl[a].name); }
    }
    else if (!strncmp(ln, "scanprint", 9)) aa_search_print();
    else if (!strncmp(ln, "scan", 4)) { aa_search_start(chan_khz, search_n); fprintf(stderr, "app: search started\n"); }
    else if (!strncmp(ln, "keys", 4)) fprintf(stderr, "app: key ladder reads %d mV\n", key_mv());
    if (showpos)                                       // seek, pause, pos: where the player is
        fprintf(stderr, "app: pos %d / %d s, paused %d, playing %d; flips %lu, on screen %dx%d, buffer %d\n", dvr_play_seconds(), dvr_play_total(), dvr_play_paused(), playing, flips, plane_w, plane_vis, scr);
}

// Keys from the queue, state to the UI every 100 ms, a redraw whenever the UI says its picture changed.
// The menu must never take time from the demodulator: its workers have about a tenth of their cores to spare, and a
// redraw of the channel panel is 11 ms of CPU. At a normal priority one block in four redraws was dropped (a streak
// in the picture). So this thread runs in the idle class: only when a core has nothing else to do.
// The menu is drawn at the menu buffer's size, which is the screen's up to AA_MENU_MAX (1920x1080) and scaled up by
// the menu plane beyond (2560x1440, 3840x2160: the draw and the copy then cost what they cost at 1080p, x86 proxy:
// the channel panel 1.4 ms at 1080p against 2.5 at 1440p and 6.7 at 2160p, the copy 14.7 MB at 1440p). After a mode
// change the buffers may be new (osd_gen): the shadow follows and the menu is drawn again.
// Sample path DMA: nice 10 instead, on any core (AA_UIPRIO=N: nice N on either path). There the workers (nice -20) leave
// cores 1..3 next to no idle time (no signal, 2026-12-05: worker2 ~80-100 % of core 2, 13-16 % idle in all), and in the
// idle class this thread ran 18 ticks in 110 s: the menu and the debug hooks did not answer for over 30 s; at nice 10 on
// cores 1..3 a redraw (12 ms of CPU) took 8-10 s. Core 0's display and tracker threads are real-time (FIFO): the menu
// there takes only what they leave.
static const char *conf_path;
// Sample path DMA (AA_MENU_AUTOOFF=0 / 1 over it): the menu plane is taken off the screen while the menu has drawn
// nothing on it (the live view without banner, no-signal note or REC mark; ui_overlay_empty) and put back after the
// redraw that puts something there. A plane change is a display commit of its own (it may hold the picture's commit
// for a refresh): it happens only when that changes, not at every redraw.
static int menu_autooff(void) { static int v = -1; if (v < 0) v = getenv("AA_MENU_AUTOOFF") ? atoi(getenv("AA_MENU_AUTOOFF")) > 0 : sp_run; return v; }
static void *uithread(void *arg) {
    (void)arg;
    { cpu_set_t set; CPU_ZERO(&set); if (sp_run) CPU_SET(0, &set); CPU_SET(1, &set); CPU_SET(2, &set); CPU_SET(3, &set); pthread_setaffinity_np(pthread_self(), sizeof set, &set); }
    { struct sched_param sp; memset(&sp, 0, sizeof sp); if (getenv("AA_UIPRIO") || sp_run || pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp)) setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), getenv("AA_UIPRIO") ? atoi(getenv("AA_UIPRIO")) : 10); }
    static const ui_key_t km[AA_KEY_COUNT] = {UI_KEY_UP, UI_KEY_DOWN, UI_KEY_LEFT, UI_KEY_RIGHT, UI_KEY_OK, UI_KEY_ESC, UI_KEY_REC};
    const int uidbg = getenv("AA_UIDBG") != NULL;
    const int uistress = getenv("AA_UISTRESS") ? atoi(getenv("AA_UISTRESS")) : 0;   // test: 1 = redraw 10 times a second, 4 = keys made here
    const int hooks = aa_debug_hooks();
    static const ui_ops_t ops_dvr = {.tune = ops_tune, .setting = ops_setting, .action = ops_action, .rec_count = ops_rec_count,
                                     .rec_info = ops_rec_info, .rec_play = ops_rec_play, .rec_delete = ops_rec_delete, .player = ops_player,
                                     .out_modes = ops_out_modes, .out_apply = ops_out_apply, .out_candidates = ops_out_candidates};
    static const ui_ops_t ops_nodvr = {.tune = ops_tune, .setting = ops_setting, .action = ops_action,     // (no recordings row)
                                       .out_modes = ops_out_modes, .out_apply = ops_out_apply, .out_candidates = ops_out_candidates};
    const ui_ops_t *ops = dvr_available() ? &ops_dvr : &ops_nodvr;
    for (int b = 0; b < UI_BANDS; b++) for (int k = 0; k < 8; k++) chan_khz[8 * b + k] = ui_channel_khz(b, k);
    int sub = 0, seen_osd = -1, sw = 0, shh = 0; unsigned t_draw_max = 0; uint32_t *shadow = NULL;
    int drawn_some = 1;                              // (menu_autooff: the menu buffer on screen has something on it)
    while (aa_running()) {
        usleep(25000);
        const unsigned t = now_ms();
        int nkeys = 0;
        if (!g_ui && out.oplane && !getenv("AA_NOMENU")) {             // (also when a screen comes later)
            g_ui = ui_new(ops, NULL, conf_path);
            if (g_ui) ui_set_advanced_toggle(g_ui, 1);   // SYSTEM > Advanced settings (OFF by default): the everyday rows only
        }
        if (g_ui && seen_osd != osd_gen) {             // the menu buffers' size (new after a mode change)
            seen_osd = osd_gen;
            pthread_mutex_lock(&osd_m); const int w = out.oplane ? out.ow : 0, h = out.oplane ? out.oh : 0; pthread_mutex_unlock(&osd_m);
            if (w != sw || h != shh) { free(shadow); shadow = w && h ? malloc((size_t)w * (size_t)h * 4) : NULL; sw = shadow ? w : 0; shh = shadow ? h : 0; }
            ui_invalidate(g_ui);
        }
        if (uistress == 4 && g_ui) {                     // test: keys made here, four a second, that move about the channel
            static unsigned tk, nk;                      // panel without tuning (no shell on the box to disturb the receiver)
            static const int seq[4] = {AA_KEY_RIGHT, AA_KEY_DOWN, AA_KEY_LEFT, AA_KEY_UP};
            if (!tk) tk = t + 9000;
            if ((int)(t - tk) >= 0) { tk = t + 250; key_push(nk == 0 ? AA_KEY_OK : seq[nk & 3]); nk++; }
        }
        if (g_ui) {
            while (keyq_r != keyq_w) {
                const int k = keyq[keyq_r & 63];
                { const unsigned wt = t - keyq_t[keyq_r & 63]; if (wt >= 250) fprintf(stderr, "ui: a key waited %u ms for the menu thread\n", wt); }
                if (k == KEY_SAFE) { ops_setting(NULL, UI_SET_DISPLAY, 0); ui_safe_output(g_ui, t); keyq_r++; nkeys++; continue; }   // (the Display counts as picked: TEAR-FREE stays, no Display by the screen)
                ui_key(g_ui, (ui_key_t)((int)km[(k & ~KEY_REP) % AA_KEY_COUNT] | (k & KEY_REP ? UI_KEY_REPEAT : 0)), t); keyq_r++; nkeys++;
            }
            if (nkeys || ++sub >= 4) {
                sub = 0;
                ui_state_t s; ui_fill(&s);
                const int dirty = ui_tick(g_ui, &s, t);
                sample_path_poll();    // (may call out_apply: a mode change, done by the display thread)
                fusion_poll();
                ui_list_read = 0;
                if ((dirty || uistress == 1) && shadow && seen_osd == osd_gen) {
                    // Drawn in ordinary memory and copied over: the display buffer is mapped uncached, and blending
                    // reads back what is there (the channel panel took 135 ms of CPU drawn in place). Copied straight
                    // into the menu buffer that is on screen, with no plane update: a flip of the menu plane is a
                    // display commit of its own and can make the video plane's commit wait a refresh. A menu that
                    // tears for one refresh while it changes costs nothing.
                    ui_surface_t sf = {shadow, sw, shh, sw};
                    struct timespec c0, c1; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0);
                    const unsigned t0 = now_ms();
                    ui_draw(g_ui, &sf);
                    pthread_mutex_lock(&osd_m);
                    if (out.oplane && out.ow == sw && out.oh == shh && out.opx[0]) {
                        for (int y = 0; y < shh; y++) memcpy(out.opx[0] + (size_t)y * out.opitch, shadow + (size_t)y * (size_t)sw, (size_t)sw * 4);
                        drawn_some = !ui_overlay_empty(g_ui);
                    } else ui_invalidate(g_ui);              // (the buffers changed meanwhile: again with their size)
                    pthread_mutex_unlock(&osd_m);
                    const unsigned dt = now_ms() - t0;
                    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1);
                    if (dt > t_draw_max || uidbg) { if (dt > t_draw_max) t_draw_max = dt; fprintf(stderr, "ui: redraw %dx%d took %u ms (%.1f ms of CPU)\n", sw, shh, dt, (double)(c1.tv_sec - c0.tv_sec) * 1e3 + (double)(c1.tv_nsec - c0.tv_nsec) * 1e-6); }
                }
                if (menu_autooff()) {                    // (also after a mode change, which shows the plane again)
                    pthread_mutex_lock(&osd_m);
                    static int osd_fail;             // (a refused plane change: not tried again, the plane stays as it is)
                    if (out.oplane && seen_osd == osd_gen && out.ovis != drawn_some && !osd_fail) {
                        const int r = drawn_some ? drmout_osd_show(&out, 0) : drmout_osd_hide(&out);
                        fprintf(stderr, "ui: menu plane %s%s\n", drawn_some ? "on" : "off (nothing on it)", r ? ": failed" : "");
                        osd_fail = r != 0;
                    }
                    pthread_mutex_unlock(&osd_m);
                }
            }
        }
        if (hooks) cmd_if_asked();
    }
    if (g_ui) ui_free(g_ui);
    free(shadow);
    return NULL;
}

// housekeeping from the engine's slow thread (every 50 ms): snapshot hook, and once a second the display switches
// (the menu's, and the debug hooks "invert", "parity", "bob", "lowlat": present = on; the debug command "fields N")
// the display's figures (on -v every 10 s, and at exit)
static int app_verbose;
static void display_report(const char *what) {
    if (!have_out || !use_plane) return;
    const unsigned long fi = fields_in, fd = fields_dropped;
    fprintf(stderr, "%s: %dx%d at %.3f Hz, %s; fields %lu, shown %lu, dropped %lu (%.2f %%), refreshes without a new field %lu, commits late %lu, guard %s (phase %+.2f ms, %lu held)",
            what, cur_w, cur_h, cur_mhz / 1000.0, lowlat ? "lowest delay" : low_on ? (racing ? "low delay (racing)" : "low delay (whole fields)") : "flip", fi, flips, fd, fi ? 100.0 * (double)fd / (double)fi : 0.0, refr_repeat, deadline_missed,
            fg.late ? "on" : "off", fg.x / 1e6, fg.held);
    if (copy_n) {                                     // the field's copy into the plane (on the tracking thread), since the last report
        fprintf(stderr, "; field copy (%s) %.3f ms mean, %.3f max", field_name(field_mode), copy_ms_sum / (double)copy_n, copy_ms_max);
        copy_ms_sum = 0; copy_ms_max = 0; copy_n = 0;
    }
    if (low_on || lowlat || lw.raced) {
        unsigned long c = 0, tot = 0; double p1 = 0, p50 = 0; int g1 = 0, g50 = 0;
        for (int k = 0; k < 40; k++) tot += lw.hist[k];
        for (int k = 0; k < 40 && tot; k++) { c += lw.hist[k]; if (!g1 && c * 1000 >= tot) { p1 = k * 0.25; g1 = 1; } if (!g50 && c * 2 >= tot) { p50 = k * 0.25; g50 = 1; } }
        fprintf(stderr, "; rows to the screen: fields raced %lu, whole %lu, starts %lu, stops %lu; first row %.2f ms before the beam (median of 5), a field's least p0.1 %.2f / p50 %.2f / min %.2f ms; fields with rows late %lu (%.3f %%), rows late %lu",
                lw.raced, lw.flipped, lw.starts, lw.stops, lw.med / 1e6, p1, p50, lw.min_ms, lw.fields_late, tot ? 100.0 * (double)lw.fields_late / (double)tot : 0.0, lw.rows_late);
        if (low_on) fprintf(stderr, "; low delay margin %.2f ms (%s: a field's latest row p%g %.2f ms behind + %.2f)", low_margin_ns / 1e6, low_fix_ns > 0 ? "fixed" : lm_count(&lm) < low_nmin ? "to start" : "following", low_q * 100, lm.need_q / 1e6, low_guard_ns / 1e6);
        if (low_on) fprintf(stderr, "; margin window %u fields, %lu disturbances kept out (%lu fields held back dropped)", lm.win, lm.dist, lm.dropped);
    }
    if (finc.fields) fprintf(stderr, "; rows as they come: %lu fields, %lu done whole at the end, %lu rows again", finc.fields, finc.full, finc.rows_redone);
    if (disp_auto_env > 0) fprintf(stderr, "; Display by the screen: %s (%s), fell back to whole fields %lu times", disp_auto_env == 2 ? (by_screen_low() && !menu_low && !menu_lowlat ? "LOW DELAY" : auto_allowed() && !menu_low && !menu_lowlat ? "TEAR-FREE (no Refresh Sync at the camera's rate)" : "not in use") : auto_state == 1 ? "LOWEST DELAY" : auto_state == 2 ? "whole fields meanwhile" : "not in use",
                                   disp_user == 1 ? "a Display was chosen" : disp_user == 0 ? "none chosen" : "settings not read yet", auto_falls);
    if (vl_mode) fprintf(stderr, "; lock %s (%s), error %+.2f ms, %+d lines (limits +%d / -%d), camera field %.3f us, %d refresh%s a field, display frame %.1f us measured at the mode's length, %lu writes, %lu frame length changes"
                         "; margin %.2f ms (%s, fields late p%g %.2f ms)",
                         vlk_state_name(&vk), vk.style == 1 ? "gentle" : vk.style == 2 ? "smooth" : "classic", vk.e_med / 1e6, vk.d, vk.dmax, vk.dmin, vk.Fh / 1e3, vk.N, vk.N > 1 ? "es" : "", vk.p0 / 1e3, vk.writes, vk.changes,
                         (vk.kind == 0 ? vk.margin_ns : vk.margin_flip_ns) / 1e6, vk.adapt ? "following" : "fixed", vk.adapt_q[vk.kind ? 1 : 0] * 100, vk.late_q / 1e6);
    fprintf(stderr, "\n");
}
static void app_poll(void *u) {
    (void)u;
    static int n, n10, std_n;
    const int hooks = aa_debug_hooks();
    if (hooks) snapshot_if_asked();
    if (playing && !dvr_play_active() && pthread_mutex_trylock(&play_m) == 0) {   // (busy: a start or stop is under way)
        if (playing && !dvr_play_active()) { play_stop_locked(); fprintf(stderr, "app: end of the recording\n"); }
        pthread_mutex_unlock(&play_m);
    }
    if (dvr_pause_on_loss && dvr_rec_active()) { aa_status_t st; aa_get_status(&st); sig_locked = st.locked; }
    if (mode_by_std && have_out && use_plane && !user_sel.mhz) {
        // the display's refresh by the standard of the picture (only with the rate automatic): a modeset (the screen
        // blanks for a moment), so only on a standard that has been there, locked, for a second, and only when the
        // rate in use is not of the camera's class (59.94 / 60 for NTSC, 50 for PAL) and the screen has a better one
        aa_status_t st; aa_get_status(&st);
        const int nom = field_pal ? 50000 : 59940;
        struct drm_mode_modeinfo m;
        if (st.locked && (!mp_in_class(cur_mhz, nom, 1) || (hdmi_auto && scr_edid.valid)) && pick_mode(&user_sel, &m) >= 0 && !drmout_same_timing(&m, &out.mode)) {
            if (++std_n >= 20) { std_n = 0; repick_request(); fprintf(stderr, "app: %s picture: display to %ux%u at %.3f Hz\n", field_pal ? "PAL" : "NTSC", m.hdisplay, m.vdisplay, drmout_mode_mhz(&m) / 1000.0); }
        } else std_n = 0;
    }
    { aa_status_t sp_; aa_get_status(&sp_); vl_pic_locked = sp_.locked; if (sp_.locked) pic_cam_mhz = sp_.pal ? 50000 : 59940; }   // (the picture's lock, for what may enter LOW DELAY's margin)
    {   // the Display by the screen (every 50 ms): LOWEST DELAY while the lock is in step at the camera's rate
        static int64_t good_since, bad_since; const int64_t t = now_ns();
        const int elig = disp_auto_env == 1 && auto_allowed() && !menu_low && have_out && use_plane && out.nbuf > 1 && out.pfmt == 0 && !pic_flip &&
                         vl_mode && mp_in_class(cur_mhz, field_pal ? 50000 : 59940, 1) && !playing;
        int s = auto_state;
        if (!elig) { s = 0; good_since = bad_since = 0; }
        else {
            if (vk.state == VLK_IN_STEP && vk.N == 1) { bad_since = 0; if (!good_since) good_since = t; }
            else { good_since = 0; if (!bad_since) bad_since = t; }
            if (s == 1 && bad_since && t - bad_since > 100000000) { s = 2; auto_falls++; }
            else if (s != 1 && good_since && t - good_since >= 1000000000) s = 1;
            else if (s == 0) s = 2;
        }
        if (s != auto_state) {
            fprintf(stderr, "app: display: by the screen: %s\n", s == 1 ? "LOWEST DELAY (Refresh Sync in step)" : s == 2 ? "whole fields until Refresh Sync is in step" : "TEAR-FREE (no Refresh Sync at the camera's rate here, or a Display chosen)");
            auto_state = s;
        }
        lowlat_user = lowlat_hook || menu_lowlat;
        lowlat_want = lowlat_user || auto_state == 1;
        static unsigned fk_seen;                       // (no fields coming: taken at once, not at a field's first row)
        if (fmark_k == fk_seen && lowlat != lowlat_want) lowlat = lowlat_want;
        fk_seen = fmark_k;
    }
    if (++n < 20) return;
    n = 0;
    invert = cli_invert ^ (hooks && access(AA_HOOK "invert", F_OK) == 0) ^ menu_invert;
    parity_flip = hooks && access(AA_HOOK "parity", F_OK) == 0;
    field_mode = hooks && access(AA_HOOK "bob", F_OK) == 0 ? FO_BOB : cmd_fields >= 0 ? cmd_fields : menu_fields;   // (Field display; the hook, the command for a run)
    lowlat_hook = hooks && access(AA_HOOK "lowlat", F_OK) == 0;   // (the lowest-delay mode writes into the buffer on screen: lowlat_want, above)
    {   // LOW DELAY (the menu's, AA_LOW=1 for a run, the debug hook "low"; AA_DISPLAY_AUTO=2: by the screen): only where racing cannot tear by itself
        static int env = -1; if (env < 0) env = getenv("AA_LOW") ? atoi(getenv("AA_LOW")) > 0 : 0;
        const int want = menu_low || env || (hooks && access(AA_HOOK "low", F_OK) == 0) || (by_screen_low() && !menu_lowlat);
        const int can = have_out && use_plane && out.nbuf > 2 && !pic_flip && !out.dst_zoom && mp_in_class(cur_mhz, field_pal ? 50000 : 59940, 1);
        const int on = want && can && !lowlat;
        if (on != low_on) { low_on = on; fprintf(stderr, "app: display: low delay %s\n", on ? "on (rows raced while the beam is clear of them, whole fields otherwise)" : want ? "asked, not possible here (whole fields)" : "off"); }
    }
    if (app_verbose && ++n10 >= 10) { n10 = 0; display_report("app: display"); }
}

static volatile sig_atomic_t sig_stop;
static void on_sig(int s) { (void)s; sig_stop = 1; aa_request_stop(); }

// At start, with the board's sink_id hook: the screen's identity straight over DDC against the EDID the kernel has.
// Different (the kernel missed a re-plug and kept the old screen: seen on this box for an hour): the board's
// redetect hook, and the connector probed again.
static void startup_identity_check(void) {
    if (!aa_board.display || !aa_board.display->sink_id) return;
    unsigned char id[10];
    if (aa_board.display->sink_id(out.conn_name, id)) { if (!out.connected) fprintf(stderr, "app: display: no screen answers on DDC either\n"); return; }
    if (out.connected && out.have_edid && !memcmp(id, out.edid_id, 10)) return;
    char s[96], k[96]; edid_str(id, 1, "", s, sizeof s); edid_str(out.edid_id, out.have_edid && out.connected, out.sink_name, k, sizeof k);
    fprintf(stderr, "app: display: the screen answers on DDC as %s, the kernel has %s\n", s, k);
    if (!aa_board.display->redetect) return;
    const int r = aa_board.display->redetect(out.conn_name);
    fprintf(stderr, "app: display: %s re-detect: %s\n", out.conn_name, r ? "failed" : "done");
    usleep(200000);
    pthread_mutex_lock(&modes_m); const int p = drmout_probe(&out, 1); if (p >= 0) { edid_refresh(); log_screen("now"); } pthread_mutex_unlock(&modes_m);
    if (p >= 0 && (p & 2)) out_gen++;
}

// The scheduling the receiver starts with is whatever its launcher had: started from kestrel-gnd's menu (its key
// thread VRX_BTN, SCHED_FIFO 10, through posix_spawn, the shell and analogascention-ctl) every thread that does not
// set its own policy ran as SCHED_FIFO 10, the demodulator workers among them. With the workers' 60-90 % of a core
// as real-time time, the kernel's real-time limit (sched_rt_runtime_us, 950 ms in each second) ran out and it stopped
// every real-time thread on the core for the rest of each second: a damaged picture and a dropped and a repeated
// field every 1.00 s (3 % of the fields; "sched: RT throttling activated" in the kernel log). Started from a shell it
// does not happen. So the main thread goes back to the normal class, nice 0, all cores, before any other thread
// exists; the threads that want real time or a core set them themselves.
static void sched_clean(void) {
    const int pol = sched_getscheduler(0); struct sched_param sp; memset(&sp, 0, sizeof sp); sched_getparam(0, &sp);
    errno = 0; const int nice0 = getpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid));
    cpu_set_t was; CPU_ZERO(&was); sched_getaffinity(0, sizeof was, &was);
    cpu_set_t all; CPU_ZERO(&all); const long nc = sysconf(_SC_NPROCESSORS_CONF);
    for (long i = 0; i < nc && i < CPU_SETSIZE; i++) CPU_SET((int)i, &all);
    const int other = pol == SCHED_OTHER && nice0 == 0 && CPU_EQUAL(&was, &all);
    if (other) return;
    struct sched_param z; memset(&z, 0, sizeof z);
    const int r1 = sched_setscheduler(0, SCHED_OTHER, &z), r2 = setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 0), r3 = sched_setaffinity(0, sizeof all, &all);
    fprintf(stderr, "app: started with scheduling policy %d priority %d, nice %d, on %d of %ld cores (from the launcher): normal, nice 0, all cores%s\n",
            pol, sp.sched_priority, nice0, CPU_COUNT(&was), nc, r1 || r2 || r3 ? " - could not reset it all" : "");
}

int main(int argc, char **argv) {
    // (USB video's guard process and its clean-up: this program again, see usbvideo.h)
    if (argc > 1 && !strcmp(argv[1], "--usbvideo-guard")) return usbvideo_guard_main(argc > 2 && !strcmp(argv[2], "mjpeg"));
    if (argc > 1 && !strcmp(argv[1], "--usbvideo-off")) return usbvideo_off_main();
    if (argc > 2 && !strcmp(argv[1], "--usbvideo-test")) return usbvideo_test_main(atoi(argv[2]), argc > 3 && !strcmp(argv[3], "pal"));
    int W = 0, H = 0, quiet = 0, headless = 0; double HZ = 0, secs = 0;     // 0: automatic
    aa_config_t cfg; aa_config_default(&cfg);
    conf_path = getenv("AA_CONF") ? getenv("AA_CONF") : aa_board.settings_path;
    if (getenv("AA_DISPLAY_AUTO")) disp_auto_env = atoi(getenv("AA_DISPLAY_AUTO")) < 0 ? 0 : atoi(getenv("AA_DISPLAY_AUTO")) > 2 ? 2 : atoi(getenv("AA_DISPLAY_AUTO"));
    if (disp_auto_env && disp_marker(0)) disp_user = 1;   // (a Display picked in the menu before: also without a menu this run)
    // Quiet unless asked: the mode switch keeps stderr in a log in RAM for the whole session. Verbose, without a
    // signal, is about 160 kB a minute (measured; mostly the demodulator's acquisition attempts), locked about 60 kB
    // (estimated: the status line and two statistics lines every 4000 lines); quiet, a few hundred bytes a session.
    cfg.verbose = getenv("AA_VERBOSE") && atoi(getenv("AA_VERBOSE")) > 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-W") && i + 1 < argc) W = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-v")) cfg.verbose = 1;
        else if (!strcmp(argv[i], "-H") && i + 1 < argc) H = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-R") && i + 1 < argc) HZ = atof(argv[++i]);
        else if (!strcmp(argv[i], "-t") && i + 1 < argc) secs = atof(argv[++i]);
        else if (!strcmp(argv[i], "-q")) quiet = 1;
        else if (!strcmp(argv[i], "-i")) invert = cli_invert = 1;
        else if (!strcmp(argv[i], "-b") && i + 1 < argc) cfg.bwcode = atoi(argv[++i]);
        // (AA_BWCODE, below: the radio's filter bandwidth code from the environment, e.g. 3 = 10 MHz, for tests)
        else if (!strcmp(argv[i], "-g") && i + 1 < argc) cfg.fixed_gain = (int)strtol(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "-j") && i + 1 < argc) cfg.workers = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-m") && i + 1 < argc) cfg.stream_mode = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-S") && i + 1 < argc) { cfg.sweep_ticks = (uint32_t)strtoul(argv[++i], NULL, 16); cfg.sweep = cfg.sweep_ticks != 0; }
        else if (!strcmp(argv[i], "-L") && i + 1 < argc) cfg.sweep_lock = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-c") && i + 1 < argc) conf_path = argv[++i];
        else if (!strcmp(argv[i], "-n")) headless = 1;
    }
    cfg.status_every_s = cfg.verbose && !quiet ? 1 : 0;
    app_verbose = cfg.verbose && !quiet;
    // The display mode: automatic (the screen's native size where it has the camera's rate, else 1920x1080, else
    // 1280x720; the rate by the standard: 59.94 before 60 Hz for NTSC, 50 Hz for PAL, changed when a picture of the
    // other standard is locked), or the menu's (SIGNAL > Resolution / Refresh rate). -W / -H (both) and -R (Hz, e.g.
    // 59.94) hold a size and / or a rate for this run, over the menu's stored mode. AA_MODE_BY_STD=0: the automatic
    // rate is the screen's own (its preferred mode, else the first of the size) and does not follow the standard.
    // AA_MAX_PIXCLK_KHZ: no modes above this pixel clock (594000). AA_AUTO_MAX=WxH: the automatic choice's largest size
    // (2560x1600, 0 = none: at 3840x2160 every commit lands a refresh late on this box, measured; the menu and -W/-H
    // still offer it). AA_MENU_MAX=WxH: the menu buffer's largest size (1280x720 since 2026-11-30: at 1920x1080 each
    // redraw's 8.3 MB copy into the visible menu buffer cost thousands of dropped blocks and display drops a minute;
    // 1280x720 none, measured on the box)
    // (0 = the screen's), beyond it scaled up by the menu plane.
    if ((W > 0) != (H > 0)) fprintf(stderr, "app: -W and -H go together: the size is automatic\n");
    if (W > 0 && H > 0) { user_sel.w = W; user_sel.h = H; cli_sel = 1; }
    if (HZ > 0) { user_sel.mhz = (int)lround(HZ * 1000); cli_sel = 1; }
    mode_by_std = !(getenv("AA_MODE_BY_STD") && !atoi(getenv("AA_MODE_BY_STD")));
    max_clock_khz = getenv("AA_MAX_PIXCLK_KHZ") ? atoi(getenv("AA_MAX_PIXCLK_KHZ")) : 0;
    if (aa_board.auto_max_w > 0 && aa_board.auto_max_h > 0) { auto_max_w = aa_board.auto_max_w; auto_max_h = aa_board.auto_max_h; }   // (the board's cap)
    if (getenv("AA_AUTO_MAX")) { int a = 0, b = 0; if (sscanf(getenv("AA_AUTO_MAX"), "%dx%d", &a, &b) == 2 && a > 0 && b > 0) { auto_max_w = a; auto_max_h = b; } else auto_max_w = auto_max_h = 0; }
    if (getenv("AA_MENU_MAX")) { int a = 0, b = 0; if (sscanf(getenv("AA_MENU_MAX"), "%dx%d", &a, &b) == 2 && a > 0 && b > 0) { menu_cap_w = a; menu_cap_h = b; } else menu_cap_w = menu_cap_h = 0; }
    {   // the menu buffers' lock: the display thread (real-time) may wait on the idle-class menu thread's copy, which
        // then runs at the display thread's priority until it lets go
        pthread_mutexattr_t ma; pthread_mutexattr_init(&ma); pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT); pthread_mutex_init(&osd_m, &ma); pthread_mutexattr_destroy(&ma);
    }
    mono_conds();
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    fprintf(stderr, "AnalogAscention %s on %s\n", AA_VERSION, aa_board.name);
    sched_clean();
    cfg.sample_path = sp_run = conf_sample_path(conf_path);
    if (getenv("AA_PATH_LOADED") && *getenv("AA_PATH_LOADED")) {      // (the path the ctl loaded the radio image for)
        cfg.sample_path = sp_run = !strcmp(getenv("AA_PATH_LOADED"), "dma");
        fprintf(stderr, "app: sample path %s (loaded by the mode switch%s)\n", sp_run ? "DMA" : "standard", getenv("AA_PATH_FALLBACK") ? ": the fallback after DMA failed" : "");
    }
    if (getenv("AA_SAMPLE_PATH")) sp_run = !strcmp(getenv("AA_SAMPLE_PATH"), "dma");
    // Sample path DMA: the display's own memory traffic down, for the receiver (DRAM-bound there: box, three dmaperf at
    // once with the display scanning, us a frame of plan + work + tracker + evidence: 744 as before, 731 without the
    // primary plane, 716 also without the menu plane). The primary plane (black, under the picture and the menu, at the
    // screen's size: 0.5 GB/s at 1080p60) off; the menu plane off while it has nothing on it (menu_autooff, uithread).
    // AA_PRIMARY_OFF=0 / 1 and AA_MENU_AUTOOFF=0 / 1 over that; the standard path keeps both on (as before) by default.
    if (!headless && drmout_open(&out, aa_board.drm_card) == 0) {
        out_open = 1;
        hdmi_auto = !(getenv("AA_HDMI_AUTO") && !atoi(getenv("AA_HDMI_AUTO")));
        edid_refresh();
        out.primary_off = getenv("AA_PRIMARY_OFF") ? atoi(getenv("AA_PRIMARY_OFF")) > 0 : sp_run;
        if (out.connected) log_screen("screen");
        startup_identity_check();
        if (!out.connected) fprintf(stderr, "app: no picture until a screen is connected\n");
        else if (display_bringup()) {                  // (a listed mode that will not set: perhaps an old screen's list)
            fprintf(stderr, "app: no picture yet: the screen's mode did not set\n");
            if (aa_board.display && aa_board.display->redetect) { redetect_done_gen = out_gen; redetect_req = 1; }
        }
    } else fprintf(stderr, "app: no display output, running headless\n");
    dvr_init(aa_board.dvr_path);
    fo_ok = fo_init(&fo) == 0;                        // (without its buffers: STEADY OSD)
    finc_ok = fo_inc_init(&finc) == 0;
    if (getenv("AA_FLIP_ROWS")) flip_rows = atoi(getenv("AA_FLIP_ROWS")) != 0;   // (off by default: see finc)
    if (getenv("AA_STEADY_T0")) fo.t0 = atoi(getenv("AA_STEADY_T0"));     // (STEADY's tolerance in levels, for tests: fieldout.h)
    cfg.poll = app_poll;
    const aa_sink_t sink = {on_field, on_line, NULL};
    if (getenv("AA_BWCODE")) { cfg.bwcode = atoi(getenv("AA_BWCODE")); fprintf(stderr, "app: radio bandwidth code %d (AA_BWCODE)\n", cfg.bwcode); }
    {   // (flight safety) the engine not started, as when the radio is not there (yet): tried again every second for
        // AA_START_WAIT (15) s before giving up (exit 3). The radio lost in flight (USB) ends the run; the supervisor starts
        // the next one a second later, while the radio may still be coming back: it gave up at once, three such runs in a
        // row inside 10 s each and the supervisor went back to HD for good, without the analog picture
        const char *e = getenv("AA_START_WAIT"); const double wait_s = e ? atof(e) : 15;
        const unsigned ts0 = now_ms(); int tries = 0;
        while (aa_start(&cfg, &sink)) {
            aa_stop();
            if (sig_stop || (double)(now_ms() - ts0) >= wait_s * 1000.0) { fprintf(stderr, "app: the engine did not start%s\n", tries ? " (no radio?): giving up" : ""); return 3; }
            if (!tries++) fprintf(stderr, "app: the engine did not start (the radio not there yet?): trying again every second for %.0f s\n", wait_s);
            usleep(1000000);
        }
        if (tries) fprintf(stderr, "app: the engine started at try %d (%.1f s)\n", tries + 1, (now_ms() - ts0) / 1000.0);
    }
    {   // the pair stream's radio image loaded by the mode switch (AA_FUSION_LOADED=1, SIGNAL > Antennas FUSION) but the
        // pair stream did not start: exit 6, and the mode switch goes on with today's DMA image (analogascention-ctl
        // fusionoff) - not the standard path
        const int x = fsel_exit_code(getenv("AA_FUSION_LOADED"), aa_fusion_active());
        if (x) {
            fprintf(stderr, "app: Antennas FUSION: the pair stream did not start: ending the run for today's DMA path (exit %d)\n", x);
            aa_stop(); if (out_open) drmout_close(&out);
            return x;
        }
        if (aa_fusion_active()) fprintf(stderr, "app: Antennas FUSION: the two-antenna pair stream runs\n");
    }
    {   // the DMA path loaded by the mode switch (AA_PATH_LOADED=dma) but its stream did not start (the engine went on with
        // the standard path on the DMA image): exit 5, and the supervisor reloads the radio with the standard image
        // (analogascention-ctl fallback). Without the ctl the engine's own fallback stands.
        aa_status_t es; aa_get_status(&es);
        const char *pl = getenv("AA_PATH_LOADED");
        if (pl && !strcmp(pl, "dma") && !es.sample_path) {
            fprintf(stderr, "app: the DMA stream did not start: ending the run for the standard path (exit 5)\n");
            aa_stop(); if (out_open) drmout_close(&out);
            return 5;
        }
    }
    // (sound without the menu's word, for tests: AA_AUDIO_KHZ=6500; the menu's Audio setting is sent when the menu starts)
    if (getenv("AA_AUDIO_KHZ") && atoi(getenv("AA_AUDIO_KHZ")) > 0 && sp_run) { aa_set_audio(atoi(getenv("AA_AUDIO_KHZ"))); audio_live(aa_audio_read, aa_audio_trim); fprintf(stderr, "app: audio on, AA_AUDIO_KHZ=%s\n", getenv("AA_AUDIO_KHZ")); }
    // (USB video without the menu's word, for tests: AA_USB_VIDEO=1; then the menu's setting is not followed for the run)
    if (getenv("AA_USB_VIDEO") && atoi(getenv("AA_USB_VIDEO")) > 0) usbvideo_set(1);
    engine_up = 1;
    pthread_t ft, ut, kt, vt, wt;
    vl_init();
    pthread_create(&ft, NULL, display_thread, NULL);
    if (out_open) pthread_create(&wt, NULL, watch_thread, NULL);
    const int lat_vbl = aa_lat_on && have_out;                       // AA_LATDBG: a thread that notes every vblank
    if (lat_vbl) pthread_create(&vt, NULL, lat_vblthread, NULL);
    pthread_create(&ut, NULL, uithread, NULL);
    pthread_create(&kt, NULL, keythread, NULL);
    const double t0 = (double)now_ms();
    // (flight safety) the engine watchdog: the engine makes fields at all times (a picture, snow, or, with the radio
    // silent, the stall guard's empty samples), so no new field for AA_FIELD_WD (5) s means a stuck engine thread (the
    // tracker, a worker, a lock). Then the run ends at once (_exit 4: a join could hang on the stuck thread; an open
    // recording keeps what reached the card, the list counts it) and the supervisor starts the receiver again a second
    // later (a fresh engine; the radio keeps its image). AA_FIELD_WD=0: off. Test: AA_STUCKTEST=S (the tracker stops at S s)
    const double fwd_s = getenv("AA_FIELD_WD") ? atof(getenv("AA_FIELD_WD")) : 5;
    uint64_t fwd_n = 0; double fwd_t = (double)now_ms(); int fwd_tick = 0;
    while (aa_running()) {
        usleep(100000);
        if (secs > 0 && ((double)now_ms() - t0) > secs * 1000.0) aa_request_stop();
        if (fwd_s > 0 && ++fwd_tick % 5 == 0) {
            aa_status_t es; aa_get_status(&es); const double tn = (double)now_ms();
            if (es.fields != fwd_n) { fwd_n = es.fields; fwd_t = tn; }
            else if (tn - fwd_t > fwd_s * 1000.0) {
                fprintf(stderr, "app: no field from the engine for %.1f s: the engine is stuck: ending the run (the supervisor starts it again)\n", (tn - fwd_t) / 1000.0);
                fflush(NULL); _exit(4);
            }
        }
    }
    pthread_join(ut, NULL); pthread_join(kt, NULL);   // (the menu thread starts and stops recordings: first that one)
    dvr_rec_finish(); play_stop();
    usbvideo_finish();                                // (the camera out of the USB gadget again, the network as it was)
    pthread_mutex_lock(&rq_m); pthread_cond_broadcast(&rq_c); pthread_mutex_unlock(&rq_m);
    pthread_cond_signal(&disp_c); pthread_join(ft, NULL);
    if (out_open) pthread_join(wt, NULL);
    display_report("app: display at exit");
    if (lat_vbl) pthread_join(vt, NULL);
    aa_rxlog_stop();                                  // (the reception log's last lines to the card)
    aa_stop();
    audio_stop();
    if (out_open) drmout_close(&out);
    return 0;
}
