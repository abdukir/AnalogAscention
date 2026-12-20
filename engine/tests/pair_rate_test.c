// SPDX-License-Identifier: GPL-3.0-or-later
// pair_rate_test: the pair stream's figures per chain (AAF_PFENV 2, fusion-weakstage). Synthetic units of the default
// rate (G 40, as pair_env_test): each chain a carrier at its own size and C/N (constant envelope, turning) or receiver
// noise alone, a few reads at the rails where the carrier is that large.
//   1. each chain's C/N by the envelope (aaf_stats cn_db_a / cn_db_b) is that chain's alone - the same measure as a
//      mode 59 antenna's - not the pairs' M2M4 (which read 3 - 5 dB lower: pf_m2m4_a / _b);
//   2. the C/N the weak-signal stages take (cn_db) is the better chain's where the picture is made of both chains;
//   3. the gain control's read size and share at a rail (aaf_stats agc_ch, env_a / env_b, clip_pct) are the larger
//      chain's: chain B 2.8 times chain A's size, B partly at the rails, as at 25 mW on the bench (A 46, B 124).
#include "../aaf.c"
static int fails, checks;
static void check(int ok, const char *what, double v) { checks++; if (!ok) fails++; printf("  %-66s %7.2f  %s\n", what, v, ok ? "ok" : "FAILED"); }
static uint64_t rs = 88172645463325252ull;
static double urand(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return ((rs >> 11) + 0.5) * (1.0 / 9007199254740992.0); }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2 * M_PI * urand()); }
static int8_t s8(double v) { long q = lrint(v); return (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q); }
static void on_field(void *u, const uint8_t *l, const uint8_t *c, int lines, int pal, double us, int par, uint64_t no) { (void)u; (void)l; (void)c; (void)lines; (void)pal; (void)us; (void)par; (void)no; }
// one run: each chain's carrier size (0: none) and C/N (dB: the noise per axis amp / sqrt(2 x 10^(cn/10)))
static aaf_stats_t run(double amp_a, double cn_a, double amp_b, double cn_b, const char *pfenv) {
    if (pfenv) setenv("AAF_PFENV", pfenv, 1);
    aaf_t *d = aaf_new(on_field, NULL); enum { N = 2048, G = 40 };
    unsetenv("AAF_PFENV");
    static uint8_t P[4 * N]; double ph = 0; const double w = 2 * M_PI * 1.3e6 / 20e6;   // (a carrier 1.3 MHz off, a read every 50 ns)
    const double amp[2] = {amp_a, amp_b}, cn[2] = {cn_a, cn_b};
    double sn[2]; for (int h = 0; h < 2; h++) sn[h] = amp[h] > 0 ? amp[h] / sqrt(2.0 * pow(10.0, cn[h] / 10.0)) : 14.0;
    uint32_t t0 = 1000;
    for (int u = 0; u < 500; u++) {
        for (int i = 0; i < N; i++) {
            for (int h = 0; h < 2; h++) {
                const double I = amp[h] * cos(ph) + sn[h] * gauss(), Q = amp[h] * sin(ph) + sn[h] * gauss();
                P[4 * i + 2 * h] = (uint8_t)s8(I); P[4 * i + 2 * h + 1] = (uint8_t)s8(Q);
                ph += w;
            }
        }
        aaf_pair_unit_t hd = {0};
        hd.seq = (uint32_t)u; hd.t0 = t0; hd.e90_a = (uint16_t)(t0 >> 2); hd.p256 = G * 256; hd.rate_word = 0x30000001u; hd.order = -1; hd.order_conf = 0;
        hd.span = (uint32_t)(G * N + 101);
        if (aaf_pair_unit(d, P, N, &hd)) { printf("  unit %d refused\n", u); break; }
        t0 += (uint32_t)(G * N + 1000); ph += w * 50;
    }
    aaf_stats_t s; aaf_stats(d, &s); aaf_free(d);
    return s;
}
int main(void) {
    printf("pair_rate_test (the pair stream's figures per chain: C/N, the stages' chain, the gain control's chain)\n");
    aaf_stats_t s;
    // 1, 2: A 10 dB, B 17 dB, the same size
    s = run(40, 10, 40, 17, NULL);
    printf("  (A 10 / B 17 dB: envelope A %.2f B %.2f, stages %.2f; M2M4 A %.2f B %.2f; the stages' chain %s)\n", s.cn_db_a, s.cn_db_b, s.cn_db, s.pf_m2m4_a, s.pf_m2m4_b, s.share_b > 0.5 ? "B" : "A");
    // (the envelope's figure of white noise reads about 2 dB over the C/N made - its scale is the radio's filtered
    // noise, as mode 59's; what is asked here is that each chain's figure is its own, whatever the other chain does)
    check(fabs((s.cn_db_b - s.cn_db_a) - 7) < 1.0, "B's figure less A's: the 7 dB made between them", s.cn_db_b - s.cn_db_a);
    check(fabs(s.cn_db - s.cn_db_b) < 0.01 && s.cn_db > 14.5, "the stages' C/N: the better chain's, B (no weak stage)", s.cn_db);
    check(s.weak_stage == 0, "no weak stage for a picture whose better chain has 17 dB", s.weak_stage);
    const aaf_stats_t s1 = s;
    // the same with the chains the other way round: each chain's figure measured alike
    s = run(40, 17, 40, 10, NULL);
    check(fabs(s.cn_db - s.cn_db_a) < 0.01 && s.cn_db > 14.5, "chains swapped: the stages' C/N is A's", s.cn_db);
    check(fabs(s.cn_db_a - s1.cn_db_b) < 0.5 && fabs(s.cn_db_b - s1.cn_db_a) < 0.5, "chains swapped: each chain's figure as the other's was (A 17 / B 17 dB, dB apart)", fabs(s.cn_db_a - s1.cn_db_b) + fabs(s.cn_db_b - s1.cn_db_a));
    // chain A's figure the same whatever B is
    s = run(40, 10, 40, 10, NULL);
    check(fabs(s.cn_db_a - s1.cn_db_a) < 0.5, "A's 10 dB figure with B at 10 dB against B at 17 dB (dB apart)", fabs(s.cn_db_a - s1.cn_db_a));
    // the old figures (AAF_PFENV=1): chain A's envelope for units of both chains
    s = run(40, 10, 40, 17, "1");
    printf("  (AAF_PFENV=1, the fusion-fault rule: the stages' C/N %.2f, stage %d)\n", s.cn_db, s.weak_stage);
    // 3: B 2.8 times A's size (A 45, B 126: B at the rails now and then), both at 20 dB
    s = run(45, 20, 126, 20, NULL);
    printf("  (A 45 / B 126: read size A %.1f B %.1f, at a rail A %.2f %% B %.2f %%, clip_pct %.2f %%, the gain control's chain %s)\n", s.env_a, s.env_b, s.clip_a, s.clip_b, s.clip_pct, s.agc_ch ? "B" : "A");
    check(s.agc_ch == 1, "the gain control's chain: B, the larger", s.agc_ch);
    check(s.env_b > 2.0 * s.env_a, "B's read size measured on B's own samples", s.env_b);
    check(s.clip_b > 0.5 && s.clip_a < 0.1 && fabs(s.clip_pct - s.clip_b) < 1e-9, "the share at a rail: B's (A has none)", s.clip_pct);
    s = run(126, 20, 45, 20, NULL);
    check(s.agc_ch == 0 && fabs(s.clip_pct - s.clip_a) < 1e-9 && s.clip_a > 0.5, "A the larger: A's size and share at a rail", s.clip_pct);
    printf("pair_rate_test: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
