// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. The pair stream's automatic choice with the decoder's health (aa_fusion.h, fusion-gain): a
// simulated decoder that loses its lock at one rate while both antennas are read and at another on one antenna, the
// radio taking each policy (and the decoder its per-block selection) two units late; the choice must answer a failing
// dual with the decoder's selection first, go on to the better antenna alone only where that fails as well, try the
// interleaved dual again with a doubling hold, rest where one antenna fails as often, never move on a healthy decoder,
// and with the rule off (AA_FUSION_AUTO_HEALTH=0) or no events do exactly what c207236 did.
#include "aa_fusion.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t rs = 777;
static double urand(void) { rs = rs * 6364136223846793005ull + 1442695040888963407ull; return ((rs >> 11) + 0.5) / 9007199254740992.0; }
/* m4 / m2^2 of a constant envelope at C/N c (dB) in Gaussian noise, with a little estimation noise */
static double rof(double cdb) { const double c = pow(10.0, cdb / 10.0), s = c / (1 + c); return 2.0 - s * s + 0.004 * (urand() - 0.5); }
typedef double (*cnf)(double t);
typedef struct {
    double rd, rs_, rsel;                 /* the decoder's events a second: both antennas interleaved / one antenna / both, one per block */
    int poisson;                          /* events at random (else evenly spaced) */
    double acc; uint64_t ev;
    /* results */
    uint64_t units, kinds[3], sel_units; int moves, mstate; int64_t t_last_move, t_first_move, min_gap;
} sim_t;
static int pol_kind(int pol) { return pol == 2 ? 1 : pol == 3 ? 2 : 0; }
/* ms of signal, units of 225 us; the radio takes a policy lag units late; the decoder's count given every 2 ms */
static void run(aa_fusion_auto_t *a, sim_t *s, cnf fa, cnf fb, double t0_ms, double ms, int lag, double (*rdf)(double), uint32_t *hash) {
    int q[16], qs[16]; for (int i = 0; i < 16; i++) { q[i] = a->want; qs[i] = a->dsel; }
    const int n = (int)(ms * 1000 / 225);
    for (int u = 0; u < n; u++) {
        const double tm = t0_ms + u * 0.225; const int64_t t = 1000000 + (int64_t)(tm * 1000);
        const int kind = pol_kind(q[(u + 16 - lag) % 16]), sel = qs[(u + 16 - lag) % 16]; s->kinds[kind]++; s->units++; if (kind == 0 && sel) s->sel_units++;
        const double rate = kind == 0 ? (sel ? s->rsel : rdf ? rdf(tm) : s->rd) : s->rs_;
        if (s->poisson) { if (urand() < rate * 225e-6) s->ev++; }
        else { s->acc += rate * 225e-6; if (s->acc >= 1) { s->acc -= 1; s->ev++; } }
        if (u % 9 == 0) aa_fusion_auto_health(a, s->ev);           /* (the fusion thread's 2 ms poll) */
        double r[2] = {0, 0}; int mask = 0;
        if (kind == 0) { r[0] = rof(fa(tm)); r[1] = rof(fb(tm)); mask = 3; }
        else if (kind == 1) { r[0] = rof(fa(tm)); mask = 1; }
        else { r[1] = rof(fb(tm)); mask = 2; }
        const int w = aa_fusion_auto_step(a, kind, r, mask, t);
        /* (a move: both antennas <-> one, or the other one - a probe's dual units are not one) */
        const int ms_ = a->state == 2 ? s->mstate : a->state == 0 ? 0 : 1 + a->ant;
        if (ms_ != s->mstate) { s->moves++; if (s->t_last_move && (s->min_gap == 0 || t - s->t_last_move < s->min_gap)) s->min_gap = t - s->t_last_move; s->t_last_move = t; if (!s->t_first_move) s->t_first_move = t; }
        s->mstate = ms_;
        if (hash) *hash = *hash * 31u + (uint32_t)w;
        q[u % 16] = w; qs[u % 16] = a->dsel;
    }
}
static double c18(double t) { (void)t; return 18; }
static double c20(double t) { (void)t; return 20; }
static double c05(double t) { (void)t; return 0.5; }
static double c8(double t) { (void)t; return 8; }
static double near3(double t) { return 2.6 + 0.5 * sin(t * 0.05); }
static double rd_stop(double t) { return t < 10000 ? 20.0 : 0.0; }   /* the dual's trouble over after 10 s */
static double dual_share(const sim_t *s) { return s->units ? (double)s->kinds[0] / (double)s->units : 0; }
static double sel_share(const sim_t *s) { return s->units ? (double)s->sel_units / (double)s->units : 0; }   /* (dual units the decoder took one antenna per block) */

int main(void) {
    aa_fusion_auto_t a; sim_t s;
    unsetenv("AA_FUSION_POLICY"); unsetenv("AA_FUSION_AUTO");
    unsetenv("AA_FUSION_AUTO_HEALTH"); aa_fusion_auto_init(&a);
    CHECK(a.on && a.health, "default: the automatic choice and its health rule on");
    printf("health rule: %.1f events in a leaky count of %.0f ms; hold %u ms (up to %u), a try watched %u ms, rest %u ms\n", a.h_n, a.h_tau_ms, a.h_hold_ms, a.h_hold_max_ms, a.h_try_ms, a.h_mute_ms);

    /* 1. no events: the choice exactly as without the rule (the C/N rule moving: the weaker antenna about the threshold) */
    {
        uint32_t h1 = 1, h0 = 1; sim_t s1 = {0}, s0 = {0};
        rs = 99; aa_fusion_auto_init(&a); run(&a, &s1, near3, c8, 0, 20000, 2, NULL, &h1);
        setenv("AA_FUSION_AUTO_HEALTH", "0", 1); rs = 99; aa_fusion_auto_init(&a); run(&a, &s0, near3, c8, 0, 20000, 2, NULL, &h0); unsetenv("AA_FUSION_AUTO_HEALTH");
        printf("no events: moves %d / %d (rule on / off), policy sequences %s\n", s1.moves, s0.moves, h1 == h0 ? "the same" : "DIFFER");
        CHECK(h1 == h0 && s1.moves == s0.moves, "no decoder events: the same choices unit by unit as with the rule off");
    }
    /* 2a. the interleaved dual failing (20 a second), the decoder's per-block selection fine: the selection most of the
       time, both antennas read throughout, no radio change; tries of the interleaved dual rarer and rarer */
    {
        memset(&s, 0, sizeof s); s.rd = 20; s.rsel = 0; s.rs_ = 0; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        printf("dual failing, selection fine: dual units %.1f %% (with the selection %.1f %%), left %llu (selection %llu), to one antenna %llu, tries %llu, hold now %u ms\n", 100 * dual_share(&s), 100 * sel_share(&s), (unsigned long long)a.h_exits, (unsigned long long)a.h_sels, (unsigned long long)a.to_single, (unsigned long long)a.h_tries, a.hold_cur);
        CHECK(dual_share(&s) > 0.999 && a.to_single == 0, "selection fine: both antennas read all the time, never one alone (dual %.1f %%)", 100 * dual_share(&s));
        CHECK(sel_share(&s) > 0.88, "selection fine: the decoder's selection over 88 %% of the minute (%.1f %%)", 100 * sel_share(&s));
        CHECK(a.h_sels == a.h_exits && a.h_exits >= 2 && a.h_exits <= 8 && a.hold_cur == a.h_hold_max_ms, "selection fine: every exit to the selection (%llu of %llu), hold doubled to its most", (unsigned long long)a.h_sels, (unsigned long long)a.h_exits);
    }
    /* 2b. interleaved and selection failing alike, one antenna fine: on to the better antenna alone */
    {
        memset(&s, 0, sizeof s); s.rd = 20; s.rsel = 20; s.rs_ = 0; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        printf("dual and selection failing: dual units %.1f %% (selection %.1f %%), left %llu, to one antenna %llu, tries %llu, rests %llu, on %s\n", 100 * dual_share(&s), 100 * sel_share(&s), (unsigned long long)a.h_exits, (unsigned long long)a.to_single, (unsigned long long)a.h_tries, (unsigned long long)a.h_mutes, a.state == 1 ? (a.ant ? "B" : "A") : "both");
        CHECK(dual_share(&s) < 0.25 && a.to_single >= 1 && a.h_mutes == 0, "selection failing too: one antenna most of the time (dual %.1f %%), no rest", 100 * dual_share(&s));
        CHECK(a.state == 1 && a.ant == 1, "selection failing too: B, the better antenna");
    }
    /* 2c. AA_FUSION_AUTO_HSEL=0: the dual failing, one antenna fine - B (the better) alone soon (de9c595) */
    {
        setenv("AA_FUSION_AUTO_HSEL", "0", 1); memset(&s, 0, sizeof s); s.rd = 20; s.rs_ = 0; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        printf("dual failing: dual %.1f %% of units, exits %llu, tries %llu, rests %llu, moves %d (closest %.0f ms), hold now %u ms, on %s\n", 100 * dual_share(&s), (unsigned long long)a.h_exits, (unsigned long long)a.h_tries, (unsigned long long)a.h_mutes, s.moves, s.min_gap / 1e3, a.hold_cur, a.state == 1 ? (a.ant ? "B" : "A") : "both");
        CHECK(dual_share(&s) < 0.08, "dual failing: both antennas read under 8 %% of the minute (%.1f %%)", 100 * dual_share(&s));
        CHECK(a.h_exits >= 2 && a.h_exits <= 8 && a.h_mutes == 0, "dual failing: left %llu times (2 - 8), never rested (%llu)", (unsigned long long)a.h_exits, (unsigned long long)a.h_mutes);
        CHECK(a.hold_cur == a.h_hold_max_ms, "dual failing: the hold doubled to its most (%u ms)", a.hold_cur);
        CHECK(a.state == 1 && a.ant == 1, "dual failing: on B, the better antenna");
        CHECK(s.min_gap >= 300000, "dual failing: no two moves within 300 ms (closest %.0f ms)", s.min_gap / 1e3);
        CHECK(s.moves <= 16, "dual failing: at most 16 moves a minute (%d)", s.moves);
        unsetenv("AA_FUSION_AUTO_HSEL");
    }
    /* the first exit's time: 20 events a second, the start's second not counted */
    {
        setenv("AA_FUSION_AUTO_HSEL", "0", 1); memset(&s, 0, sizeof s); s.rd = 20; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 3000, 2, NULL, NULL); unsetenv("AA_FUSION_AUTO_HSEL");
        const double t1 = s.t_first_move ? (s.t_first_move - 1000000) / 1e3 : -1;
        printf("first exit at 20 events a second: %.0f ms from the start (the start's first second not counted)\n", t1);
        CHECK(t1 > 1000 && t1 < 1700 && a.h_exits >= 1, "dual failing: left between 1.0 and 1.7 s after the start (%.0f ms)", t1);
    }
    /* 3. both failing alike (the signal's trouble): back to both, the rule rests; both antennas most of the time */
    {
        memset(&s, 0, sizeof s); s.rd = 20; s.rsel = 20; s.rs_ = 20; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        printf("both failing: dual %.1f %%, exits %llu, tries %llu, rests %llu, moves %d\n", 100 * dual_share(&s), (unsigned long long)a.h_exits, (unsigned long long)a.h_tries, (unsigned long long)a.h_mutes, s.moves);
        CHECK(dual_share(&s) > 0.8 && a.h_mutes >= 1 && a.h_tries == 0, "both failing: both antennas %.1f %% (> 80 %%), rested %llu, no tries", 100 * dual_share(&s), (unsigned long long)a.h_mutes);
        CHECK(s.moves <= 12, "both failing: at most 12 moves a minute (%d)", s.moves);
    }
    /* 4. rare events (2 a second, evenly; and at random) on the dual: it stays */
    {
        memset(&s, 0, sizeof s); s.rd = 2; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        CHECK(a.h_exits == 0 && s.moves == 0, "2 events a second, evenly: dual kept (exits %llu)", (unsigned long long)a.h_exits);
        memset(&s, 0, sizeof s); s.rd = 2; s.poisson = 1; rs = 4242; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 60000, 2, NULL, NULL);
        printf("2 events a second at random: exits %llu, dual %.1f %%\n", (unsigned long long)a.h_exits, 100 * dual_share(&s));
        CHECK(a.h_exits <= 2 && dual_share(&s) > 0.95, "2 events a second at random: at most 2 exits a minute (%llu), dual %.1f %%", (unsigned long long)a.h_exits, 100 * dual_share(&s));
    }
    /* 5. the dual's trouble over after 10 s: both antennas again and kept */
    {
        memset(&s, 0, sizeof s); s.rs_ = 0; s.rsel = 0; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 10000, 2, rd_stop, NULL);
        sim_t s2; memset(&s2, 0, sizeof s2); s2.acc = s.acc; s2.ev = s.ev; s2.rsel = 0;
        run(&a, &s2, c18, c20, 10000, 50000, 2, rd_stop, NULL);
        sim_t s3; memset(&s3, 0, sizeof s3); s3.ev = s2.ev;
        run(&a, &s3, c18, c20, 60000, 20000, 2, rd_stop, NULL);
        printf("trouble over at 10 s: dual in the last 20 s %.1f %%, moves there %d, tries %llu\n", 100 * dual_share(&s3), s3.moves, (unsigned long long)a.h_tries);
        CHECK(dual_share(&s3) > 0.99 && sel_share(&s3) < 0.01 && s3.moves == 0 && a.state == 0 && !a.dsel, "trouble over: both antennas interleaved again and kept (%.1f %%, selection %.1f %%)", 100 * dual_share(&s3), 100 * sel_share(&s3));
    }
    /* 6. the rule off: no exits whatever the decoder does */
    {
        setenv("AA_FUSION_AUTO_HEALTH", "0", 1); memset(&s, 0, sizeof s); s.rd = 40; aa_fusion_auto_init(&a);
        run(&a, &s, c18, c20, 0, 20000, 2, NULL, NULL); unsetenv("AA_FUSION_AUTO_HEALTH");
        CHECK(!a.health && a.h_exits == 0 && s.moves == 0 && dual_share(&s) > 0.999 && s.sel_units == 0, "AA_FUSION_AUTO_HEALTH=0: dual kept, interleaved (exits %llu)", (unsigned long long)a.h_exits);
    }
    /* 7. the C/N rule under the health rule: A far down - B alone by the figures; events on B do not move it */
    {
        memset(&s, 0, sizeof s); s.rd = 0; s.rs_ = 20; aa_fusion_auto_init(&a);
        run(&a, &s, c05, c8, 0, 20000, 2, NULL, NULL);
        CHECK(a.state != 0 && a.ant == 1 && a.h_exits == 0 && a.to_single == 1, "A far down: B by the figures, the health rule not involved (to one %llu, exits %llu)", (unsigned long long)a.to_single, (unsigned long long)a.h_exits);
    }
    /* 8. leaving for the better antenna: A better than B -> A */
    {
        memset(&s, 0, sizeof s); s.rd = 20; s.rsel = 20; aa_fusion_auto_init(&a);
        run(&a, &s, c20, c18, 0, 6000, 2, NULL, NULL);
        CHECK(a.h_exits >= 1 && a.to_single >= 1 && a.ant == 0, "A the better: the dual (and the selection) left for A");
    }
    printf("fusion_health_test: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
