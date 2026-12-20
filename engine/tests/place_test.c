// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// The carrier placement (AA_PLACE, aa_engine.c place_tick) in a model of the loop (make apptest), as afc_test.c: the
// engine compiled in with a stand-in for the radio library; 50 ms ticks as the gain thread's, a new field's figures at
// every tick. The VTX: its sync tip at AFC 0 (v), moved by the picture's brightness (an FPV VTX's AC-coupled input:
// shift = brightness step, MHz, settling within a field) and tilted within the field (the bottom rows' tip higher by
// tilt); the decoder's figures are the field's mean and highest tracked tip. Checked:
//  - AA_PLACE=1 (above the LO): the field's mean tip at place_tgt1 (+0.65), the owner's VTX (+0.6 at AFC 0)
//    and the testers' (-0.85: one move across the LO); brightness steps of +-1.4 MHz followed within 0.5 s (the whole
//    way once 4 ticks agree), 3.2 MHz steps that ring (the bench's Pi) within 1 s, against
//    the AFC's rules (AA_PLACE=0) on the same picture: printed, and the time out of place (a tip or the bottom row's
//    blanking level within 0.35 MHz of the LO, or the field's mean 0.4 MHz off) at most a quarter of the AFC's;
//  - AA_PLACE=2 (below): the field's highest tip held at -1.2, brightness steps up followed within 0.2 s;
//  - both: no move without levels, with the weak-signal decoder's levels, in fades (the reading dips with the C/N),
//    or without a new field; the AFC untouched when off (afc_test.c checks it).
//   place_test           exit status 0 when every check passes
#define _GNU_SOURCE
#include "aa_engine.c"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static struct { int x; } the_host_, the_dev_, the_handle_;
int bb_host_connect(bb_host_t **h, const char *addr, int port) { (void)addr; (void)port; *h = (bb_host_t *)&the_host_; return 0; }
int bb_host_disconnect(bb_host_t *h) { (void)h; return 0; }
int bb_dev_getlist(bb_host_t *h, bb_dev_list_t **pl) { (void)h; bb_dev_list_t *l = calloc(2, sizeof *l); if (!l) return -1; l[0] = (bb_dev_t *)&the_dev_; *pl = l; return 1; }
int bb_dev_freelist(bb_dev_list_t *pl) { free(pl); return 0; }
bb_dev_handle_t *bb_dev_open(bb_dev_t *d) { (void)d; return (bb_dev_handle_t *)&the_handle_; }
int bb_ioctl_ex(bb_dev_handle_t *d, uint32_t req, const void *in, void *out, int to) { (void)d; (void)req; (void)in; (void)out; (void)to; return 0; }
void arlink_set_heartbeat(int ms) { (void)ms; }
int arlink_devfd(void) { return 1000; }
int arlink_request(uint32_t req, const void *in, uint32_t n, void *out, uint32_t cap, uint32_t *got, int to) {
    (void)req; (void)in; (void)n; (void)out; (void)cap; (void)to; *got = 0; return 0;
}
int arlink_post(uint32_t req, const void *in, uint32_t n) { (void)req; (void)in; (void)n; return 0; }

// a run: v = tip at AFC 0; g = sync depth; tilt = the field's bottom tip over its top (MHz); step = brightness shift
// (MHz) switched on and off every step_p s from 2 s on; lev = levels found; weak = the weak-signal decoder's levels;
// fades: every fade_p s for fade_l s the reading dips by fade_d MHz and the C/N by fade_cn dB; nofield: the field count
// stands still
typedef struct { double v, g, tilt, step, step_p, secs, fade_p, fade_l, fade_d, fade_cn, ring; int lev, weak, nofield; } run_t;
typedef struct { double bad_s, notch_s, end_mean, max_hi, min_lo, settle_max; int moves; } res_t;
static res_t run_r(run_t c) {
    res_t r = {0}; r.max_hi = -99; r.min_lo = 99;
    ardsp_stats_t st; memset(&st, 0, sizeof st);
    afc_khz = 0; afc_err = 0; afc_moves = afc_jumps = afc_flips = 0; place_moves = 0; afc_reside();
    for (int i = 0; i < 40; i++) { st.lev_ok = 0; afc_tick(&st, 0); }   // (the AFC's own counters back to rest)
    afc_khz = 0; afc_err = 0; afc_moves = afc_jumps = afc_flips = 0; place_moves = 0; afc_reside();
    uint64_t fno = 0; double last_step_t = -1, settle_from = -1; int prev_on = 0, since = 99;
    const double g = c.g > 0 ? c.g : 1.88;
    for (int i = 0; i < (int)(c.secs / 0.05); i++) {
        const double t = i * 0.05;
        const int on = c.step != 0 && t >= 2.0 && ((int)floor((t - 2.0) / c.step_p) & 1) == 0;
        if (on != prev_on) { last_step_t = t; settle_from = t; prev_on = on; since = 0; } else since++;
        // (the field's mean tip; top / bottom +-tilt/2. ring: after a step the carrier rings about its new place, the
        // bench's black <-> white: +-ring MHz, sign alternating, falling 0.6 a tick, ~8 fields)
        const double rg = c.ring > 0 && since < 4 ? c.ring * pow(-0.6, since) * (on ? 1 : -1) : 0;
        const double mean = c.v + afc_khz / 1000.0 + (on ? c.step : 0) + rg;
        const double top = mean - c.tilt / 2, bot = mean + c.tilt / 2;
        const int fade = c.fade_p > 0 && fmod(t, c.fade_p) >= c.fade_p - c.fade_l;
        if (!c.nofield) fno++;
        st.lev_ok = c.lev; st.weak_active = c.weak; st.locked = c.lev; st.cn_db = 30.0 - (fade ? c.fade_cn : 0);
        st.tip_field_no = fno; st.tip_field_mean = mean - (fade ? c.fade_d : 0); st.tip_field_hi = bot - (fade ? c.fade_d : 0);
        st.sync_mhz = mean - (fade ? c.fade_d : 0); st.gap_mhz = g;
        // (out of place: any row's tip within 0.35 MHz of the LO, or the bottom row's blanking level (tip - g) - the
        // burst's middle - within 0.35 of it, or the field's mean more than 0.4 MHz from where the rule wants it)
        // (below the LO, mode 2: a mean well below its place only when white would reach the channel's edge, 1 MHz)
        const double want = place_on == 1 ? place_tgt1 : place_on == 2 ? place_tgt - c.tilt / 2 : (c.v >= 0 ? afc_wide : afc_below);
        const int notchy = (top < 0.35 && bot > -0.35) || fabs(bot - g) < 0.35;
        const int bad = notchy || (place_on == 2 ? mean < want - 1.0 : fabs(mean - want) > 0.4);
        if (c.lev && t > 2.0 && bad) r.bad_s += 0.05;
        if (c.lev && t > 2.0 && notchy) r.notch_s += 0.05;
        if (c.lev && t > 1.0) { if (bot > r.max_hi) r.max_hi = bot; if (top < r.min_lo) r.min_lo = top; }
        afc_tick(&st, c.lev && !notchy);
        if (settle_from >= 0) {                                       // (how long after a step the field's mean is near its place again)
            const double m2 = c.v + afc_khz / 1000.0 + (on ? c.step : 0);
            const double tg = place_on == 1 ? place_tgt1 : place_on == 2 ? place_tgt - c.tilt / 2 : afc_wide;
            if (fabs(m2 - tg) < 0.12) { const double s = t + 0.05 - settle_from; if (s > r.settle_max) r.settle_max = s; settle_from = -1; }
        }
        (void)last_step_t;
    }
    if (settle_from >= 0) r.settle_max = 99;
    r.end_mean = c.v + afc_khz / 1000.0 + (prev_on ? c.step : 0); r.moves = place_on ? place_moves : afc_moves;
    return r;
}
static void show(const char *what, res_t r) {
    printf("  %-60s out of place %5.2f s (notch %5.2f), field tip %+.2f .. %+.2f, end mean %+.2f MHz, moves %3d, slowest settle %.2f s\n", what, r.bad_s, r.notch_s, r.min_lo, r.max_hi, r.end_mean, r.moves, r.settle_max);
}
#define NEAR(x, y, e) (fabs((x) - (y)) < (e))

int main(void) {
    dsp = ardsp_new(8.4e6, NULL, NULL, NULL);
    if (!dsp) { printf("FAIL: no demodulator\n"); return 1; }
    sweep_ok = 1; cur_khz = 5740000; es_on = 1; afc_on = 1; fast_dec = 1;
    if (!freopen("/dev/null", "w", stderr)) return 1;
    const run_t own = {.v = 0.60, .g = 1.88, .tilt = 0.25, .secs = 60, .lev = 1};
    run_t ownstep = own; ownstep.step = 1.4; ownstep.step_p = 3.0;
    run_t tester = own; tester.v = -0.85;
    run_t teststep = tester; teststep.step = 1.4; teststep.step_p = 3.0;
    run_t ownring = ownstep; ownring.step = 3.2; ownring.ring = 1.5; ownring.step_p = 2.0;   // (the bench's Pi, black <-> white every 2 s)

    printf("place_test: the AFC's rules (AA_PLACE=0):\n");
    place_on = 0;
    const res_t a0 = run_r(own), a1 = run_r(ownstep), a2 = run_r(tester), a3 = run_r(teststep), a4 = run_r(ownring);
    show("black <-> white every 2 s: steps of 3.2 MHz that ring +-1.5", a4);
    show("owner's VTX (+0.60 at AFC 0), tilt 0.25", a0); show("owner's VTX, brightness steps +1.4 MHz every 3 s", a1);
    show("tester's VTX (-0.85)", a2); show("tester's VTX, brightness steps +1.4 MHz", a3);

    printf("place_test: AA_PLACE=1 (the field's mean tip at %+.2f MHz, followed after %d agreeing ticks, %s):\n", place_tgt1, place_nup, place_step > 0 ? "in steps" : "the whole way at once");
    place_on = 1;
    res_t r = run_r(own); show("owner's VTX (+0.60 at AFC 0), tilt 0.25", r);
    CHECK(NEAR(r.end_mean, place_tgt1, 0.09) && r.moves <= 2, "owner's VTX: end %+.2f (want %+.2f), %d moves", r.end_mean, place_tgt1, r.moves);
    r = run_r(ownstep); show("owner's VTX, brightness steps +1.4 MHz every 3 s", r);
    CHECK(r.settle_max <= 0.5 && r.bad_s <= 0.25 * a1.bad_s + 1.0, "owner's VTX with steps: slowest settle %.2f s (limit 0.5), out of place %.2f s (AFC %.2f)", r.settle_max, r.bad_s, a1.bad_s);
    r = run_r(tester); show("tester's VTX (-0.85): one move across the LO", r);
    CHECK(NEAR(r.end_mean, place_tgt1, 0.09) && r.moves <= 2 && r.bad_s <= 0.3, "tester's VTX: end %+.2f, %d moves, %.2f s near the notch", r.end_mean, r.moves, r.bad_s);
    r = run_r(teststep); show("tester's VTX, brightness steps +1.4 MHz", r);
    CHECK(r.settle_max <= 0.5 && r.bad_s <= 0.25 * a3.bad_s + 1.0, "tester's VTX with steps: slowest settle %.2f s, out of place %.2f s (AFC %.2f)", r.settle_max, r.bad_s, a3.bad_s);
    r = run_r(ownring); show("black <-> white every 2 s: steps of 3.2 MHz that ring +-1.5", r);
    CHECK(r.moves <= 30 * 8 && r.settle_max <= 1.0 && r.bad_s <= 0.5 * a4.bad_s, "ringing steps: %d moves (0.5 MHz each: at most 8 a step, 240), slowest settle %.2f s (limit 1.0), out of place %.2f s (AFC %.2f)", r.moves, r.settle_max, r.bad_s, a4.bad_s);
    run_t pi = own; pi.g = 2.16; pi.tilt = 0.5;
    r = run_r(pi); show("a deeper sync (2.16 MHz, the bench's Pi), tilt 0.5", r);
    CHECK(NEAR(r.end_mean, place_tgt1, 0.11), "depth 2.16: end %+.2f (want %+.2f)", r.end_mean, place_tgt1);
    place_k = 0.25; pi.v = 1.0; r = run_r(pi); pi.v = 0.6; show("k = 0.25 sync depths (AA_PLACE_K), depth 2.16", r);
    CHECK(NEAR(r.end_mean, 0.54, 0.11), "k 0.25, depth 2.16: end %+.2f (want +0.54)", r.end_mean); place_k = 0;
    run_t noise = own; noise.lev = 0; noise.v = 0.1;
    r = run_r(noise); show("no levels (noise), reading +0.10", r); CHECK(r.moves == 0, "noise: %d moves", r.moves);
    run_t weak = own; weak.weak = 1; weak.v = -0.9;
    r = run_r(weak); show("the weak-signal decoder's levels, reading -0.90", r); CHECK(r.moves == 0, "weak levels: %d moves", r.moves);
    run_t stale = own; stale.nofield = 1; stale.v = 2.0;
    r = run_r(stale); show("no new field, reading +2.00", r); CHECK(r.moves == 0, "no new field: %d moves", r.moves);
    run_t fades = own; fades.v = 0.47; fades.fade_p = 4; fades.fade_l = 0.35; fades.fade_d = 0.5; fades.fade_cn = 8;
    r = run_r(fades); show("fades dip the reading 0.5 MHz with 8 dB less C/N", r); CHECK(r.moves <= 1, "fades: %d moves", r.moves);

    printf("place_test: AA_PLACE=2 (the field's highest tip at %+.2f, below the LO):\n", place_tgt);
    place_on = 2;
    r = run_r(own); show("owner's VTX (+0.60 at AFC 0): one move across the LO", r);
    CHECK(NEAR(r.end_mean + own.tilt / 2, place_tgt, 0.12) && r.moves <= 2, "below, owner's VTX: highest %+.2f (want %+.2f), %d moves", r.end_mean + own.tilt / 2, place_tgt, r.moves);
    r = run_r(ownstep); show("owner's VTX, brightness steps +1.4 MHz", r);
    CHECK(r.notch_s <= 2.5, "below with steps: %.2f s near the notch (limit 2.5: 0.25 s a step up)", r.notch_s);
    r = run_r(tester); show("tester's VTX (-0.85)", r);
    CHECK(NEAR(r.end_mean + tester.tilt / 2, place_tgt, 0.12) && r.moves <= 2 && r.bad_s == 0, "below, tester's VTX: highest %+.2f, %d moves, %.2f s near the notch", r.end_mean + tester.tilt / 2, r.moves, r.bad_s);
    r = run_r(noise); CHECK(r.moves == 0, "below, noise: %d moves", r.moves);
    place_on = 0;
    printf("place_test: %s (%d failed)\n", fails ? "FAIL" : "ok", fails);
    return fails ? 1 : 0;
}
