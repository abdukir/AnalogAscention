// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. The pair stream's automatic choice of the source (aa_fusion.h, fusion-auto): the M2M4 figure
// on synthetic units of known C/N, and the choice against a simulated radio that takes each policy two units late.
#include "aa_fusion.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t rs = 12345;
static double urand(void) { rs = rs * 6364136223846793005ull + 1442695040888963407ull; return ((rs >> 11) + 0.5) / 9007199254740992.0; }
static double gauss(void) { return sqrt(-2 * log(urand())) * cos(2 * M_PI * urand()); }
static int8_t q8(double v) { long x = lrint(v); return (int8_t)(x > 127 ? 127 : x < -127 ? -127 : x); }

/* one unit as the radio sends it: kind 0 dual (A channel 0, B channel 1), 1 A on both, 2 B on both; each antenna an
   FM-like constant envelope (amplitude 40) with Gaussian noise for its C/N, a DC offset */
static uint8_t frame[78 + 4 * 2016];
static void mkunit(int kind, double cna, double cnb, uint32_t seq) {
    memset(frame, 0, 78); memcpy(frame, "AAP1", 4);
    const uint32_t k = 2016; memcpy(frame + 4, &seq, 4); memcpy(frame + 8, &k, 4); memcpy(frame + 12, &seq, 4);
    frame[24] = 61; frame[27] = 16; frame[76] = (uint8_t)kind;
    static double ph[2];
    for (uint32_t i = 0; i < k; i++) for (int h = 0; h < 2; h++) {
        const int ant = kind == 0 ? h : kind == 1 ? 0 : 1; const double cn = ant ? cnb : cna, A = 40.0, sn = A / sqrt(2.0 * pow(10.0, cn / 10.0));
        ph[ant] += 0.3 + 0.2 * sin(i * 0.01);
        frame[78 + 4 * i + 2 * h] = (uint8_t)q8(A * cos(ph[ant]) + sn * gauss() + 3); frame[78 + 4 * i + 2 * h + 1] = (uint8_t)q8(A * sin(ph[ant]) + sn * gauss() - 2);
    }
}
/* a scenario: true C/N of A and B as functions of time (ms); the radio applies a policy lag units late; returns the
   number of policy changes, units per kind; t_unit 225 us */
typedef double (*cnf)(double t);
static int pol_kind(int pol) { return pol == 2 ? 1 : pol == 3 ? 2 : 0; }
static void run(aa_fusion_auto_t *a, cnf fa, cnf fb, double ms, int lag, int *changes, uint64_t kinds[3], int *last_want, int64_t *t_end) {
    int q[16] = {0}, want = a->want; *changes = 0; kinds[0] = kinds[1] = kinds[2] = 0;
    for (int i = 0; i < 16; i++) q[i] = want;
    static int64_t t = 1000000; static uint32_t seq;
    const int n = (int)(ms * 1000 / 225);
    for (int u = 0; u < n; u++, t += 225) {
        const double tm = u * 0.225;
        const int kind = pol_kind(q[(u + 16 - lag) % 16]);
        mkunit(kind, fa(tm), fb(tm), seq++); kinds[kind]++;
        aa_fusion_frame_t f; double r[2] = {0, 0}; int kd = -1;
        aa_fusion_parse(frame, sizeof frame, &f);
        const int m = aa_fusion_mom(&f, r, &kd);
        const int w = aa_fusion_auto_step(a, kd, r, m, t);
        if (w != want) (*changes)++;
        want = w; q[u % 16] = w;
    }
    *last_want = want; *t_end = t;
}
static double c20(double t) { (void)t; return 20; }
static double c18(double t) { (void)t; return 18; }
static double c0(double t) { (void)t; return 0.5; }
static double cm3(double t) { (void)t; return -3.0; }
static double c6(double t) { (void)t; return 6.5; }
static double c8(double t) { (void)t; return 8; }
static double fade_b(double t) { return t < 300 ? 7 : 0.0; }          /* B fades at 300 ms */
static double rise_a(double t) { return t < 300 ? 0.5 : 6.5; }        /* A comes back at 300 ms */
static double near3(double t) { return 2.6 + 0.5 * sin(t * 0.05); }   /* the weaker antenna about the threshold */
/* a fast drop (pit mode coming on, fuseauto X4): B falls first and dips under 3 dB, A follows 10 ms later to -2 dB (live -10: the figure's floor; this generator's 8-bit clipping reads more there) */
static double lin(double t, double t0, double t1, double v0, double v1) { return t <= t0 ? v0 : t >= t1 ? v1 : v0 + (v1 - v0) * (t - t0) / (t1 - t0); }
static double drop_a(double t) { return lin(t, 320, 350, 15, -2); }
static double drop_b(double t) { return t < 340 ? lin(t, 300, 310, 15, 2) : lin(t, 340, 360, 2, 4.6); }

int main(void) {
    /* ---- the figure: synthetic units of known C/N ---- */
    {
        const double cn[] = {0, 3, 6, 10, 15, 20};
        for (unsigned i = 0; i < sizeof cn / sizeof cn[0]; i++) {
            double sa = 0, sb = 0, sk = 0; int n = 0;
            for (int u = 0; u < 32; u++) {
                aa_fusion_frame_t f; double r[2]; int kd;
                mkunit(0, cn[i], cn[i] + 2, (uint32_t)u); aa_fusion_parse(frame, sizeof frame, &f);
                CHECK(aa_fusion_mom(&f, r, &kd) == 3 && kd == 0, "dual unit: both antennas measured");
                sa += r[0]; sb += r[1];
                mkunit(2, 0, cn[i] + 2, (uint32_t)u); aa_fusion_parse(frame, sizeof frame, &f);
                CHECK(aa_fusion_mom(&f, r, &kd) == 2 && kd == 2, "kind B unit: B measured");
                sk += r[1]; n++;
            }
            const double ea = aa_fusion_cn_db(sa / n), eb = aa_fusion_cn_db(sb / n), ek = aa_fusion_cn_db(sk / n);
            printf("C/N %4.1f dB: A %5.2f, B (dual) %5.2f, B (kind) %5.2f for %4.1f\n", cn[i], ea, eb, ek, cn[i] + 2);
            CHECK(fabs(ea - cn[i]) < 1.0 && fabs(eb - cn[i] - 2) < 1.0, "figure within 1 dB (A %.2f for %.1f, B %.2f)", ea, cn[i], eb);
            CHECK(fabs(eb - ek) < 0.5, "B the same in dual and kind units (%.2f / %.2f)", eb, ek);
        }
    }
    /* ---- the options ---- */
    aa_fusion_auto_t a;
    unsetenv("AA_FUSION_POLICY"); unsetenv("AA_FUSION_AUTO"); aa_fusion_auto_init(&a); CHECK(a.on && a.want == 0, "default: on, both antennas first");
    setenv("AA_FUSION_POLICY", "dual", 1); aa_fusion_auto_init(&a); CHECK(!a.on, "AA_FUSION_POLICY=dual: off (as before)");
    setenv("AA_FUSION_POLICY", "auto", 1); aa_fusion_auto_init(&a); CHECK(!a.on, "the radio's auto: off");
    setenv("AA_FUSION_POLICY", "host", 1); aa_fusion_auto_init(&a); CHECK(a.on, "AA_FUSION_POLICY=host: on");
    unsetenv("AA_FUSION_POLICY"); setenv("AA_FUSION_AUTO", "0", 1); aa_fusion_auto_init(&a); CHECK(!a.on, "AA_FUSION_AUTO=0: off");
    { double r[2] = {1, 1}; CHECK(aa_fusion_auto_step(&a, 0, r, 3, 1000) == 0 && a.units == 0, "off: nothing done"); }
    unsetenv("AA_FUSION_AUTO");
    /* ---- the choice ---- */
    int ch; uint64_t k[3]; int w; int64_t te;
    aa_fusion_auto_init(&a); run(&a, c20, c18, 2000, 2, &ch, k, &w, &te);
    CHECK(ch == 0 && w == 0 && k[1] + k[2] == 0, "both strong (20 / 18 dB): both antennas, no change (%d changes)", ch);
    aa_fusion_auto_init(&a); run(&a, c0, c6, 2000, 2, &ch, k, &w, &te);
    printf("A 0.5 / B 6.5 dB, 2 s: %d changes, units dual %llu A %llu B %llu, probes %llu, to one %llu, to both %llu\n", ch, (unsigned long long)k[0], (unsigned long long)k[1], (unsigned long long)k[2], (unsigned long long)a.probes, (unsigned long long)a.to_single, (unsigned long long)a.to_dual);
    CHECK(w == 3 && a.to_single == 1 && a.to_dual == 0 && a.swaps == 0, "A far under B: B alone, once (to one %llu, to both %llu)", (unsigned long long)a.to_single, (unsigned long long)a.to_dual);
    CHECK(k[2] > 0.9 * (k[0] + k[1] + k[2]) && k[1] == 0, "B's units over 90 %% (%llu of %llu)", (unsigned long long)k[2], (unsigned long long)(k[0] + k[2]));
    CHECK(a.probes >= 2 && a.probes <= 9 && a.probe_fail == 0, "probes every 250 ms, or a second while A reads under 0 dB (%llu)", (unsigned long long)a.probes);
    {   // (the other antenna far down - under 0 dB and 6 dB or more below: a probe a second; AA_FUSION_AUTO_PROBE_FAR_MS=250: as before)
        double (*fa)(double) = c0; (void)fa;
        aa_fusion_auto_init(&a); run(&a, cm3, c6, 3000, 2, &ch, k, &w, &te);
        printf("A -3 / B 6.5 dB, 3 s: probes %llu, dual units %.1f %%\n", (unsigned long long)a.probes, 100.0 * k[0] / (k[0] + k[1] + k[2]));
        CHECK(w == 3 && a.probes >= 2 && a.probes <= 4, "the other far down: probes a second (%llu in 3 s)", (unsigned long long)a.probes);
        setenv("AA_FUSION_AUTO_PROBE_FAR_MS", "250", 1); aa_fusion_auto_init(&a); run(&a, cm3, c6, 3000, 2, &ch, k, &w, &te); unsetenv("AA_FUSION_AUTO_PROBE_FAR_MS");
        CHECK(a.probes >= 10, "AA_FUSION_AUTO_PROBE_FAR_MS=250: every 250 ms (%llu)", (unsigned long long)a.probes);
    }
    aa_fusion_auto_init(&a); run(&a, c6, c0, 1000, 2, &ch, k, &w, &te); CHECK(w == 2, "B far under A: A alone");
    aa_fusion_auto_init(&a); run(&a, c6, c8, 1000, 2, &ch, k, &w, &te); CHECK(w == 0 && ch == 0, "both usable (6.5 / 8 dB): both antennas");
    /* B fades at 300 ms with A at 6.5: from B alone (A had been weak) - a fade probe, then A */
    aa_fusion_auto_init(&a); run(&a, rise_a, fade_b, 299, 2, &ch, k, &w, &te);
    CHECK(w == 3, "before: B alone (A 0.5, B 7)");
    { const uint64_t fp = a.fade_probes; const int64_t t0 = te; int64_t tsw = 0;
      // (unit by unit after the fade: when the choice leaves B)
      for (int i = 0; i < 400 && !tsw; i++) { run(&a, c6, c0, 0.225, 2, &ch, k, &w, &te); if (w != 3 && w != 0 && !tsw) tsw = te; if (a.state == 0 && !tsw) tsw = te; }
      printf("fade of B at 300 ms (A at 6.5): left B after %.1f ms (fade probes %llu), now policy %d\n", (tsw - t0) / 1000.0, (unsigned long long)(a.fade_probes - fp), w);
      CHECK(tsw && tsw - t0 < 40000, "a fade: B left within 40 ms (%.1f ms)", (tsw - t0) / 1000.0);
      run(&a, c6, c0, 500, 2, &ch, k, &w, &te); CHECK(w == 2, "after the fade: A alone (policy %d)", w); }
    /* A comes back at 300 ms: dual after the next probe */
    aa_fusion_auto_init(&a); run(&a, rise_a, c6, 300, 2, &ch, k, &w, &te); CHECK(w == 3, "A weak: B alone");
    { const int64_t t0 = te; int64_t tsw = 0;
      for (int i = 0; i < 2000 && !tsw; i++) { run(&a, c6, c6, 0.225, 2, &ch, k, &w, &te); if (a.state == 0) tsw = te; }
      printf("A back at 6.5 dB: both antennas after %.1f ms\n", (tsw - t0) / 1000.0);
      CHECK(tsw && tsw - t0 <= 300000, "A back: both antennas within one probe period (%.1f ms)", (tsw - t0) / 1000.0); }
    /* both antennas come up together (pit mode off) from B alone with A far down: a probe at once, both antennas */
    aa_fusion_auto_init(&a); run(&a, cm3, c6, 600, 2, &ch, k, &w, &te); CHECK(w == 3, "A far down: B alone");
    { const int64_t t0 = te; int64_t tsw = 0;
      for (int i = 0; i < 6000 && !tsw; i++) { run(&a, c18, c20, 0.225, 2, &ch, k, &w, &te); if (a.state == 0) tsw = te; }
      printf("both up to 18 / 20 dB: both antennas after %.1f ms\n", (tsw - t0) / 1000.0);
      CHECK(tsw && tsw - t0 < 40000, "both up: both antennas within 40 ms (%.1f ms)", (tsw - t0) / 1000.0); }
    /* the weaker antenna about the threshold: no flapping */
    aa_fusion_auto_init(&a); { double (*f)(double) = near3; run(&a, f, c8, 5000, 2, &ch, k, &w, &te); }
    printf("weaker antenna 2.1 - 3.1 dB, 5 s: %d policy changes (%llu probes), to one %llu, to both %llu\n", ch, (unsigned long long)a.probes, (unsigned long long)a.to_single, (unsigned long long)a.to_dual);
    CHECK(a.to_single + a.to_dual <= 10, "no flapping about the threshold (%llu moves in 5 s)", (unsigned long long)(a.to_single + a.to_dual));
    /* a fast drop of both, B first: straight to B (or both held), never A on the way (AA_FUSION_AUTO_HOLD); without
       the hold the scene gives the flap seen live (A -> both -> B) */
    for (int hold = 1; hold >= 0; hold--) {
        setenv("AA_FUSION_AUTO_HOLD", hold ? "1" : "0", 1); aa_fusion_auto_init(&a); unsetenv("AA_FUSION_AUTO_HOLD");
        run(&a, drop_a, drop_b, 1000, 2, &ch, k, &w, &te); const uint64_t ka = k[1];   /* (one run: the scene's time goes on through it) */
        printf("  (figures at the end: A %.1f B %.1f dB, cond %d)\n", aa_fusion_cn_db(a.r[0]), aa_fusion_cn_db(a.r[1]), a.cond);
        printf("fast drop, hold %d: to one %llu, to both %llu, swaps %llu, dwells started again %llu, units of A alone %llu, at the end %s\n", hold, (unsigned long long)a.to_single, (unsigned long long)a.to_dual, (unsigned long long)a.swaps, (unsigned long long)a.holds, (unsigned long long)ka, a.state == 1 ? (a.ant ? "B" : "A") : a.state ? "probing" : "both");
        if (hold) CHECK(ka == 0 && a.to_single == 1 && a.to_dual == 0 && a.swaps == 0 && a.state == 1 && a.ant == 1, "fast drop: straight to B (to one %llu, to both %llu, swaps %llu, A's units %llu)", (unsigned long long)a.to_single, (unsigned long long)a.to_dual, (unsigned long long)a.swaps, (unsigned long long)ka);
        else CHECK(ka > 0, "the scene without the hold: A on the way (%llu units) - the flap the hold removes", (unsigned long long)ka);
    }
    /* a radio that never gives dual units: the probe times out, the choice stays */
    aa_fusion_auto_init(&a); run(&a, c0, c6, 400, 2, &ch, k, &w, &te);
    { int64_t t = te; for (int u = 0; u < 3000; u++, t += 225) { aa_fusion_frame_t f; double r[2]; int kd; mkunit(2, 0.5, 6.5, 1); aa_fusion_parse(frame, sizeof frame, &f); const int m = aa_fusion_mom(&f, r, &kd); w = aa_fusion_auto_step(&a, kd, r, m, t); } }
    CHECK(a.probe_fail >= 1 && (w == 3 || w == 0), "probes without dual units: time out (%llu)", (unsigned long long)a.probe_fail);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
