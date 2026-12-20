// SPDX-License-Identifier: GPL-3.0-or-later
// pair_env_test: the pair stream's envelope figures (C/N, the weak-signal stages' input) are of the chain the picture is
// made of. Synthetic units of the default rate (G 40): each chain either a carrier (constant envelope, turning, a little
// noise) or receiver noise alone. The decoder's C/N by the envelope (aaf_stats cn_db) must read the live chain's figure
// whichever chain it is - before fusion-fault it was always chain A's (A faded, B strong: 7 dB for a 16 dB picture,
// the weak-signal stages on a strong picture; explore/fusefault). AAF_PFENV=0 gives the old figures (not run here).
#include "../aaf.c"
static int fails, checks;
static void check(int ok, const char *what, double v) { checks++; if (!ok) fails++; printf("  %-46s %6.2f dB  %s\n", what, v, ok ? "ok" : "FAILED"); }
static uint64_t rs = 88172645463325252ull;
static double urand(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return ((rs >> 11) + 0.5) * (1.0 / 9007199254740992.0); }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2 * M_PI * urand()); }
static int8_t s8(double v) { long q = lrint(v); return (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q); }
static void on_field(void *u, const uint8_t *l, const uint8_t *c, int lines, int pal, double us, int par, uint64_t no) { (void)u; (void)l; (void)c; (void)lines; (void)pal; (void)us; (void)par; (void)no; }
// one run: chains alive (1) or dead (0); returns the decoder's C/N by the envelope after 400 units
static double run(int a_on, int b_on) {
    aaf_t *d = aaf_new(on_field, NULL); enum { N = 2048, G = 40 };
    static uint8_t P[4 * N]; double ph = 0; const double w = 2 * M_PI * 1.3e6 / 20e6;   // (a carrier 1.3 MHz off, a read every 50 ns)
    uint32_t t0 = 1000;
    for (int u = 0; u < 400; u++) {
        for (int i = 0; i < N; i++) {
            for (int h = 0; h < 2; h++) {
                const int on = h ? b_on : a_on; const double amp = 40.0, sn = on ? 2.5 : 14.0;
                const double I = (on ? amp * cos(ph) : 0) + sn * gauss(), Q = (on ? amp * sin(ph) : 0) + sn * gauss();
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
    return s.cn_db;
}
int main(void) {
    printf("pair_env_test (the envelope figures of the chain in use)\n");
    double v;
    v = run(1, 1); check(v > 14.0, "both chains up", v);
    v = run(0, 1); check(v > 14.0, "chain A dead, B up (the fault: 0 - 7 dB before)", v);
    v = run(1, 0); check(v > 14.0, "chain B dead, A up", v);
    v = run(0, 0); check(v < 8.0, "both dead: noise reads weak", v);
    printf("pair_env_test: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
