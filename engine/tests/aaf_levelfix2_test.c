// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// The fast decoder's level colour fix, model 2 (levelfix 2: engine/aaf.c lf_par[2], the refit on the known-source
// bench of explore/picolour) on its own (make levelfix2test):
//  - its G(f) / G(-1.25 MHz) against values worked out independently (explore/picolour/tools/gmodel.py, the same
//    formula in numpy, with the fitted parameters), NTSC and PAL;
//  - model 1 (AAF_LFMODEL=1; levelfix 1 = ON = model 2 since 2026-12-20) is untouched by it: switching 2 -> 1 gives model 1's grid again, byte for byte;
//  - the burst no nearer to the LO than -1.0 MHz: a line whose burst sits at -0.3 MHz gets the table of a burst at
//    -1.0 MHz; with model 1 it does not.
#include "../aaf.c"

static int fails, checks;
#define LCHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static double deg(double x) { return x * 180.0 / M_PI; }

int main(void) {
    aaf_t *d = calloc(1, sizeof *d);
    if (!d) return 1;
    d->lf_gpal = d->lf_tpal = -1;
    static const struct { int pal; double f, mag, turn; } ref[] = {
        {0, -3.0, 0.8893, 13.41}, {0, -3.4, 0.5052, 13.18}, {0, -3.8, 0.5126, -28.01}, {0, -4.4, 1.0016, -26.12},
        {0, -5.0, 1.0299, -18.61}, {0, -5.6, 0.9802, -15.61}, {0, -6.4, 0.8580, -13.75},
        {1, -3.0, 1.0177, 4.60}, {1, -3.4, 0.9845, 7.93}, {1, -3.8, 0.8922, 14.54}, {1, -4.4, 0.4257, -7.51},
        {1, -5.0, 0.7661, -34.86}, {1, -5.6, 0.8076, -21.63}, {1, -6.4, 0.7281, -15.71},
    };
    static float g1[2][241][2];
    for (int pal = 0; pal < 2; pal++) { d->lf_ver = 1; lf_model(d, pal); memcpy(g1[pal], d->lf_G, sizeof g1[pal]); }
    for (int pal = 0; pal < 2; pal++) {
        d->lf_ver = 2; lf_model(d, pal);
        LCHECK(d->lf_gver == 2, "%s: the grid is model 2's", pal ? "PAL" : "NTSC");
        double br, bi; lf_eval(d, -1.25, &br, &bi);
        for (size_t k = 0; k < sizeof ref / sizeof ref[0]; k++) {
            if (ref[k].pal != pal) continue;
            double gr, gi; lf_eval(d, ref[k].f, &gr, &gi);
            const double qm = br * br + bi * bi, qr = (gr * br + gi * bi) / qm, qi = (gi * br - gr * bi) / qm;
            const double m = hypot(qr, qi), t = deg(atan2(qi, qr));
            LCHECK(fabs(m / ref[k].mag - 1.0) < 0.02 && fabs(t - ref[k].turn) < 1.0, "%s model 2 G(%.1f) / G(-1.25): %.4f / %+.2f deg, expected %.4f / %+.2f",
                  pal ? "PAL" : "NTSC", ref[k].f, m, t, ref[k].mag, ref[k].turn);
        }
        d->lf_ver = 1; lf_model(d, pal);
        LCHECK(!memcmp(d->lf_G, g1[pal], sizeof g1[pal]) && d->lf_gver == 1, "%s: back to model 1 gives its grid byte for byte", pal ? "PAL" : "NTSC");
    }
    // the burst near the LO: model 2 builds the table as for a burst at -1.0 MHz
    d->cg_u = (float)(-1.0 / (1.772 * 0.492111)); d->cg_v = (float)(-1.0 / (1.402 * 0.877283));
    d->lf_fblk = -1.36f; d->lf_mpl = 0.0173f; d->lf_wq = 32767;
    for (int pal = 0; pal < 2; pal++) {
        d->pal = pal;
        int16_t a[256], b[256];
        d->lf_ver = 2; d->lf_fb = -0.3f; lf_build(d); memcpy(a, d->lf_c, sizeof a);
        d->lf_fb = -1.0f; lf_build(d); memcpy(b, d->lf_c, sizeof b);
        LCHECK(!memcmp(a, b, sizeof a), "%s model 2: burst at -0.3 MHz built as at -1.0", pal ? "PAL" : "NTSC");
        d->lf_ver = 1; d->lf_fb = -0.3f; lf_build(d); memcpy(a, d->lf_c, sizeof a);
        d->lf_fb = -1.0f; lf_build(d); memcpy(b, d->lf_c, sizeof b);
        LCHECK(memcmp(a, b, sizeof a) != 0, "%s model 1: the burst's own place still used", pal ? "PAL" : "NTSC");
    }
    // levelfix 2 through the picture settings: on, model 2
    aaf_picture_t p = {0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 2};
    d->pic = p; pic_apply(d);
    LCHECK(d->lf_on && d->lf_ver == 2, "levelfix 2: on with model 2 (on %d, model %d)", d->lf_on, d->lf_ver);
    p.levelfix = 1; d->pic = p; pic_apply(d);
    LCHECK(d->lf_on && d->lf_ver == 2, "levelfix 1 (ON): on with model 2 (on %d, model %d)", d->lf_on, d->lf_ver);
    d->lf_m1 = 1; pic_apply(d);
    LCHECK(d->lf_on && d->lf_ver == 1, "levelfix 1 with AAF_LFMODEL=1: on with model 1 (on %d, model %d)", d->lf_on, d->lf_ver);
    printf("level colour fix model 2: %d checks, %d failed\n", checks, fails);
    free(d);
    return fails != 0;
}
