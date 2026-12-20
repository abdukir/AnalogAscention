// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. The pair stream's automatic choice, rule 1 "through the dips" (aa_fusion.h, fuseprod): both
// antennas kept through a dip of one, one antenna alone only for one persistently unusable (far down dip_ms, or
// dip_min_ms while the dual fails), probed back quickly; an antenna found unusable is not waited for again; the 20 ms
// rule (rule 0) still there by AA_FUSION_AUTO_RULE=0 or an AA_FUSION_AUTO_DWELL_MS of its own; the reader instance's
// default rule 1. A simulated radio takes each policy two units late; the decoder's events are given as a count.
#include "aa_fusion.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t rs = 4711;
static double urand(void) { rs = rs * 6364136223846793005ull + 1442695040888963407ull; return ((rs >> 11) + 0.5) / 9007199254740992.0; }
static double rof(double cdb) { const double c = pow(10.0, cdb / 10.0), s = c / (1 + c); return 2.0 - s * s + 0.004 * (urand() - 0.5); }
typedef double (*cnf)(double t);
typedef struct { uint64_t units, kinds[3], ev; int64_t t_first_single, t_first_dual_after; int moves, mstate; } sim_t;
static int pol_kind(int pol) { return pol == 2 ? 1 : pol == 3 ? 2 : 0; }
static double (*evf)(double t);          /* the decoder's events: a count as a function of time (NULL: none) */
/* ms of signal from t0_ms in units of 225 us; the radio takes a policy two units late */
static void run(aa_fusion_auto_t *a, sim_t *s, cnf fa, cnf fb, double t0_ms, double ms) {
    static int q[16]; static int qinit; static unsigned g;   /* (the radio's queue and the unit count go on across calls; anew at t0 0) */
    if (!qinit || t0_ms == 0) { for (int i = 0; i < 16; i++) q[i] = a->want; qinit = 1; g = 0; }
    const int n = (int)(ms * 1000 / 225);
    for (int u = 0; u < n; u++, g++) {
        const double tm = t0_ms + u * 0.225; const int64_t t = 1000000 + (int64_t)(tm * 1000);
        const int kind = pol_kind(q[(g + 16 - 2) % 16]); s->kinds[kind]++; s->units++;
        if (evf) aa_fusion_auto_health(a, (uint64_t)evf(tm));
        double r[2] = {0, 0}; int mask = 0;
        if (kind == 0) { r[0] = rof(fa(tm)); r[1] = rof(fb(tm)); mask = 3; }
        else if (kind == 1) { r[0] = rof(fa(tm)); mask = 1; }
        else { r[1] = rof(fb(tm)); mask = 2; }
        const int w = aa_fusion_auto_step(a, kind, r, mask, t);
        const int ms_ = a->state == 2 ? s->mstate : a->state == 0 ? 0 : 1 + a->ant;
        if (ms_ != s->mstate) { s->moves++; if (ms_ && !s->t_first_single) s->t_first_single = t; }
        s->mstate = ms_;
        q[g % 16] = w;
    }
}
static double c10(double t) { (void)t; return 10; }
static double c12(double t) { (void)t; return 12; }
static double c18(double t) { (void)t; return 18; }
static double c20(double t) { (void)t; return 20; }
static double dead(double t) { (void)t; return -12; }
static double dip_a(double t) { return t >= 1000 && t < 2500 ? -12 : 5; }            /* A down 1.5 s (a long dip) */
static double alt_a(double t) { const double p = fmod(t, 3000); return p < 1500 ? -12 : 5; }   /* A and B down by turns, 1.5 s each, no overlap (bench1219 walt-like) */
static double alt_b(double t) { const double p = fmod(t, 3000); return p < 1500 ? 10 : -12; }
static double back_a(double t) { return t < 3000 ? -12 : 10; }                       /* A dead, back at 3 s */
static double bflick(double t) { return fmod(t, 150) < 30 ? -12 : 10; }                  /* B down 30 ms in every 150 (fast fading of the one left) */
static double bfade(double t) { return t >= 4000 && t < 4100 ? -12 : 10; }            /* B fades 100 ms at 4 s */
static double ev_dip(double t) { return t < 1150 ? 0 : t < 1250 ? 1 : 2; }            /* two decoder events in the dip (the dual failing) */
static double lin(double t, double t0, double t1, double v0, double v1) { return t <= t0 ? v0 : t >= t1 ? v1 : v0 + (v1 - v0) * (t - t0) / (t1 - t0); }
static double drop_a(double t) { return lin(t, 320, 350, 15, -2); }
static double drop_b(double t) { return t < 340 ? lin(t, 300, 310, 15, 2) : lin(t, 340, 360, 2, 4.6); }

int main(void) {
    aa_fusion_auto_t a; sim_t s;
    unsetenv("AA_FUSION_POLICY"); unsetenv("AA_FUSION_AUTO"); unsetenv("AA_FUSION_AUTO_RULE"); unsetenv("AA_FUSION_AUTO_DWELL_MS");
    /* ---- which rule ---- */
    aa_fusion_auto_init(&a); CHECK(a.rule == 0 && a.dwell_ms == 20, "aa_fusion_auto_init: the 20 ms rule as before (rule %d)", a.rule);
    aa_fusion_auto_init_rule(&a, 1); CHECK(a.rule == 1 && a.dip_ms == 2000 && a.dip_min_ms == 300 && a.dip_ev == 2 && a.fast_ms == 100 && a.fast_for_ms == 2000, "rule 1 and its defaults (dip %u ms, %u ms with %u events, probes %u ms for %u ms)", a.dip_ms, a.dip_min_ms, a.dip_ev, a.fast_ms, a.fast_for_ms);
#ifdef AA_FUSION
    aa_fusion_auto_reset(); aa_fusion_auto_get(&a); CHECK(a.on && a.rule == 1, "the reader instance (the engine's): rule 1 by default (the owner's decision, 2026-12-20)");
    setenv("AA_FUSION_AUTO_RULE", "0", 1); aa_fusion_auto_reset(); aa_fusion_auto_get(&a); CHECK(a.on && a.rule == 0, "the reader instance: rule 0 by AA_FUSION_AUTO_RULE=0"); unsetenv("AA_FUSION_AUTO_RULE");
#endif
    setenv("AA_FUSION_AUTO_RULE", "0", 1); aa_fusion_auto_init_rule(&a, 1); CHECK(a.rule == 0, "AA_FUSION_AUTO_RULE=0: the 20 ms rule");
    setenv("AA_FUSION_AUTO_RULE", "1", 1); aa_fusion_auto_init(&a); CHECK(a.rule == 1, "AA_FUSION_AUTO_RULE=1: rule 1 for aa_fusion_auto_init too");
    unsetenv("AA_FUSION_AUTO_RULE"); setenv("AA_FUSION_AUTO_DWELL_MS", "3000", 1); aa_fusion_auto_init_rule(&a, 1);
    CHECK(a.rule == 0 && a.dwell_ms == 3000, "an AA_FUSION_AUTO_DWELL_MS of its own: the old rule with that dwell (bench1219's runs)");
    setenv("AA_FUSION_AUTO_RULE", "1", 1); aa_fusion_auto_init_rule(&a, 1); CHECK(a.rule == 1, "AA_FUSION_AUTO_RULE=1 with a dwell given: rule 1");
    unsetenv("AA_FUSION_AUTO_RULE"); unsetenv("AA_FUSION_AUTO_DWELL_MS");
    setenv("AA_FUSION_AUTO_DIP_MS", "900", 1); setenv("AA_FUSION_AUTO_DIP_MIN_MS", "5000", 1); aa_fusion_auto_init_rule(&a, 1);
    CHECK(a.dip_ms == 900 && a.dip_min_ms <= a.dip_ms, "AA_FUSION_AUTO_DIP_MS taken, DIP_MIN_MS at most it (%u / %u)", a.dip_ms, a.dip_min_ms);
    unsetenv("AA_FUSION_AUTO_DIP_MS"); unsetenv("AA_FUSION_AUTO_DIP_MIN_MS");
    evf = NULL;

    /* ---- a long dip of A (1.5 s, B at 10 dB): both antennas through it; the 20 ms rule leaves ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, dip_a, c10, 0, 4000);
    CHECK(a.to_single == 0 && s.kinds[0] == s.units, "rule 1, a 1.5 s dip of A: both antennas throughout (to one %llu)", (unsigned long long)a.to_single);
    memset(&s, 0, sizeof s); aa_fusion_auto_init(&a); run(&a, &s, dip_a, c10, 0, 4000);
    CHECK(a.to_single == 1 && a.to_dual >= 1, "rule 0, the same dip: B alone 20 ms in, both again after (to one %llu, to both %llu)", (unsigned long long)a.to_single, (unsigned long long)a.to_dual);
    /* ---- A and B down by turns (1.5 s each, no overlap): rule 1 never one antenna; rule 0 one antenna each time ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, alt_a, alt_b, 0, 12000);
    printf("by turns, 12 s: rule 1 to one %llu, units dual %.1f %%\n", (unsigned long long)a.to_single, 100.0 * s.kinds[0] / s.units);
    CHECK(a.to_single == 0 && s.kinds[0] == s.units, "rule 1, antennas down by turns: both antennas all the time");
    memset(&s, 0, sizeof s); aa_fusion_auto_init(&a); run(&a, &s, alt_a, alt_b, 0, 12000);
    printf("by turns, 12 s: rule 0 to one %llu, units dual %.1f %%\n", (unsigned long long)a.to_single, 100.0 * s.kinds[0] / s.units);
    CHECK(a.to_single >= 6, "rule 0, the same: one antenna at every turn (%llu)", (unsigned long long)a.to_single);
    /* ---- A dead: B alone after dip_ms, not before; then most units B ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, dead, c10, 0, 6000);
    { const double t1 = s.t_first_single ? (s.t_first_single - 1000000) / 1e3 : -1;
      printf("A dead: B alone at %.0f ms, units B %.1f %% of 6 s, probes %llu\n", t1, 100.0 * s.kinds[2] / s.units, (unsigned long long)a.probes);
      CHECK(t1 >= 2000 && t1 < 2100 && a.state != 0 && a.ant == 1 && a.dip_long == 1, "A dead: B alone 2.0 - 2.1 s in (%.0f ms)", t1);
      CHECK(s.kinds[2] > 0.6 * s.units && s.kinds[1] == 0, "A dead: B over 60 %% of the units of 6 s (%.1f %%)", 100.0 * s.kinds[2] / s.units);
      CHECK(a.dead == 1, "A dead: A marked unusable"); }
    /* ... the same with B fading 30 ms in every 150 (both down then): the dip of A goes on through B's fades */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, dead, bflick, 0, 4000);
    { const double t1 = s.t_first_single ? (s.t_first_single - 1000000) / 1e3 : -1;
      printf("A dead, B fading 30 ms in 150: B alone first at %.0f ms, dip_long %llu\n", t1, (unsigned long long)a.dip_long);
      CHECK(t1 >= 2000 && t1 < 2300 && a.dip_long == 1 && a.dead == 1, "A dead, B fading: B alone 2.0 - 2.3 s in (%.0f ms), B's fades do not start A's dip again", t1); }
    /* ... B then fades 100 ms (both down: both antennas read); after it B alone again at once, no new 2 s wait */
    { sim_t s2; memset(&s2, 0, sizeof s2); aa_fusion_auto_init_rule(&a, 1); run(&a, &s2, dead, bfade, 0, 3900);
      const uint64_t td0 = a.to_dual; run(&a, &s2, dead, bfade, 3900, 200); const uint64_t to1 = a.to_single; int64_t tback = 0;
      if (a.state == 1 && a.ant == 1) tback = 1;   /* (already back on B within the 100 ms piece after the fade) */
      for (int i = 0; i < 9000 && !tback; i++) { run(&a, &s2, dead, bfade, 4100 + i * 0.225, 0.225); if (a.state == 1 && a.ant == 1 && a.to_single > to1) tback = (int64_t)(i * 225); }
      printf("A dead, B faded 100 ms at 4 s: to both %llu, B alone again %.0f ms after the fade\n", (unsigned long long)(a.to_dual - td0), tback / 1e3);
      CHECK(a.to_dual > td0 && tback > 0 && tback < 400000, "A known dead: after B's fade, B alone again within 400 ms of it (%.0f ms), not 2 s", tback / 1e3); }
    /* ---- A dead, back at 3 s (1 s after the move): both antennas within ~150 ms (probes every 100 ms after a move) ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, back_a, c10, 0, 3000);
    printf("A dead 3 s: state %d ant %d to one %llu, to both %llu, probes %llu\n", a.state, a.ant, (unsigned long long)a.to_single, (unsigned long long)a.to_dual, (unsigned long long)a.probes);
    CHECK(a.state != 0 && a.ant == 1, "A dead 3 s: on B before A comes back");
    { int64_t tb = 0; sim_t s4; memset(&s4, 0, sizeof s4); s4.mstate = s.mstate;
      for (int i = 0; i < 9000 && !tb; i++) { run(&a, &s4, back_a, c10, 3000 + i * 0.225, 0.225); if (a.state == 0) tb = (int64_t)(i * 225) + 1; }
      printf("A back 1 s after the move: both antennas after %.0f ms\n", tb / 1e3);
      run(&a, &s4, back_a, c10, 3000 + tb / 1e3, 5);   /* (a few dual units: A's figure in again) */
      CHECK(tb > 0 && tb < 150000 && a.dead == 0, "A back: both antennas within 150 ms (%.0f ms), mark cleared", tb / 1e3); }
    /* ---- the dual failing in a dip: two decoder events -> B alone after dip_min_ms, before dip_ms ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); evf = ev_dip; run(&a, &s, dip_a, c10, 0, 2400); evf = NULL;
    { const double t1 = s.t_first_single ? (s.t_first_single - 1000000) / 1e3 : -1;
      printf("dip with the dual failing: B alone at %.0f ms (dip from 1000 ms)\n", t1);
      CHECK(t1 >= 1300 && t1 < 1400 && a.dip_fail == 1, "the dual failing in the dip: B alone 300 - 400 ms into it (%.0f ms)", t1); }
    /* AA_FUSION_AUTO_DIP_EV=0: no early exit */
    setenv("AA_FUSION_AUTO_DIP_EV", "0", 1); memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); unsetenv("AA_FUSION_AUTO_DIP_EV");
    evf = ev_dip; run(&a, &s, dip_a, c10, 0, 2400); evf = NULL;
    CHECK(a.to_single == 0, "AA_FUSION_AUTO_DIP_EV=0: no early exit (to one %llu)", (unsigned long long)a.to_single);
    /* ---- equal and strong: both antennas, nothing moves ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, c12, c12, 0, 5000);
    CHECK(s.moves == 0 && a.to_single == 0 && s.kinds[0] == s.units, "equal antennas (12 / 12 dB): both, no moves");
    /* ---- the health rule (echoes) under rule 1: a failing dual with both strong still goes to the decoder's selection ---- */
    { static double cnt; cnt = 0; double (*f20)(double) = NULL; (void)f20;
      memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1);
      for (int i = 0; i < 30; i++) { double t0 = i * 100.0; evf = NULL; aa_fusion_auto_health(&a, (uint64_t)cnt); run(&a, &s, c18, c20, t0, 100); cnt += 2; }
      /* (20 events a second fed between the 100 ms pieces) */
      CHECK(a.h_exits >= 1 && a.h_sels >= 1, "rule 1: the health rule's exit to the decoder's selection unchanged (exits %llu, selections %llu)", (unsigned long long)a.h_exits, (unsigned long long)a.h_sels); }
    /* ---- the fast drop (pit mode on): straight to B, never A on the way (the hold), under rule 1 after the dip ---- */
    memset(&s, 0, sizeof s); aa_fusion_auto_init_rule(&a, 1); run(&a, &s, drop_a, drop_b, 0, 3000);
    CHECK(s.kinds[1] == 0 && a.swaps == 0 && a.state == 1 && a.ant == 1, "fast drop under rule 1: B alone at the end, A never alone (A units %llu)", (unsigned long long)s.kinds[1]);
    printf("fusion_rule_test: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
