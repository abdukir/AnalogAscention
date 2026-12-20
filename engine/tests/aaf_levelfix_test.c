// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// The fast decoder's level colour fix (engine/aaf.c: lf_model, lf_build, lf_row) on its own (make levelfixtest):
//  - the radio's colour gain G(f) of the model against values worked out independently (explore/colourfix's
//    gmodel.py / fitnotch2.py, the same formula and filters in Python): NTSC and PAL, at the burst's level, at the
//    resonance and in the bright parts;
//  - the table per output byte and the cell multiply: a cell of known colour at a known level comes out turned and
//    scaled by G(f_burst) / G(f) (NTSC) or 1 / Re(G(f) / G(f_burst)) (PAL), within a level;
//  - the gain held to 0.25 .. 4; a line whose burst is all noise (the colour gate's weight 0) keeps its colour as it
//    was, byte for byte; levelfix 0 leaves the decoder's output alone (the cell multiply is not called).
#include "../aaf.c"

static int fails, checks;
#define LCHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void G(aaf_t *d, double f, double *gr, double *gi) { lf_eval(d, f, gr, gi); }
static double deg(double x) { return x * 180.0 / M_PI; }

// one cell through lf_row: luma byte y everywhere, colour (u, v) around 128 in the first cell; returns the cell's output
static void cell(aaf_t *d, int y, int u, int v, int *nu, int *nv) {
    memset(d->field[2], y, AAF_COLS);
    uint8_t *pc = d->fieldc[2]; memset(pc, 128, AAF_COLS);
    pc[0] = pc[2] = (uint8_t)(128 + u); pc[1] = pc[3] = (uint8_t)(128 + v);
    lf_row(d, 2, pc, 128, 128);
    *nu = pc[0] - 128; *nv = pc[1] - 128;
}

int main(void) {
    aaf_t *d = calloc(1, sizeof *d);
    if (!d) return 1;
    d->lf_gpal = d->lf_tpal = -1;
    // (independent values: gmodel.py's H with fitnotch2.py's notch ('hp2', 0.24, 0.5, 0.15, +0.03); G(f) / G(-1.25))
    static const struct { int pal; double f, mag, turn; } ref[] = {
        {0, -3.0, 1.0 / 1.17, 11.5}, {0, -3.4, 1.0 / 1.87, 1.4}, {0, -3.8, 1.0 / 1.48, -28.7}, {0, -4.4, 1.0 / 1.03, -19.0}, {0, -5.6, 1.0 / 1.55, -13.4},
        {1, -3.6, 0.911, 9.0}, {1, -4.2, 0.407, 19.0}, {1, -4.8, 0.452, -42.0}, {1, -5.6, 0.493, -21.0}, {1, -6.4, 0.506, -14.0},
    };
    for (int pal = 0; pal < 2; pal++) {
        lf_model(d, pal);
        double br, bi; G(d, -1.25, &br, &bi);
        LCHECK(fabs(hypot(br, bi) - 0.97) < 0.03 && fabs(deg(atan2(bi, br))) < 10.0, "%s: G at the burst level %.3f / %.1f deg (expected ~0.97, a few deg: the notch phase tail)", pal ? "PAL" : "NTSC", hypot(br, bi), deg(atan2(bi, br)));
        for (size_t k = 0; k < sizeof ref / sizeof ref[0]; k++) {
            if (ref[k].pal != pal) continue;
            double gr, gi; G(d, ref[k].f, &gr, &gi);
            const double qm = br * br + bi * bi, qr = (gr * br + gi * bi) / qm, qi = (gi * br - gr * bi) / qm;
            const double m = hypot(qr, qi), t = deg(atan2(qi, qr));
            LCHECK(fabs(m / ref[k].mag - 1.0) < 0.04 && fabs(t - ref[k].turn) < 2.5, "%s G(%.1f) / G(burst): %.3f / %+.1f deg, expected %.3f / %+.1f",
                  pal ? "PAL" : "NTSC", ref[k].f, m, t, ref[k].mag, ref[k].turn);
        }
    }
    // the cell multiply: the levels of the 25 mW bench recordings (black -1.36 MHz, 0.0173 MHz a level, burst -1.37)
    d->cg_u = (float)(-1.0 / (1.772 * 0.492111)); d->cg_v = (float)(-1.0 / (1.402 * 0.877283));
    d->lf_fblk = -1.36f; d->lf_mpl = 0.0173f; d->lf_fb = -1.37f; d->lf_wq = 32767; d->lf_tm = 0;
    const double r = fabs((double)d->cg_v / d->cg_u);
    for (int pal = 0; pal < 2; pal++) {
        d->pal = pal; d->lf_tm = 0;
        for (int y = 20; y <= 240; y += 20) {
            const double f = -1.36 - (y + 0.5) * 0.0173;          // (lf_build's own place of a level: 32 o + 16, /32)
            double br, bi, gr, gi; G(d, -1.37, &br, &bi); lf_model(d, pal); G(d, -1.37, &br, &bi); G(d, f, &gr, &gi);
            const double qm = br * br + bi * bi, qr = (gr * br + gi * bi) / qm, qi = (gi * br - gr * bi) / qm;
            double kr, ki = 0;
            if (pal) kr = 1.0 / qr; else { const double q2 = qr * qr + qi * qi; kr = qr / q2; ki = -qi / q2; }
            const double km = hypot(kr, ki); if (km > 4) { kr *= 4 / km; ki *= 4 / km; } else if (km < 0.25) { kr *= 0.25 / km; ki *= 0.25 / km; }
            if (pal && qr <= 0.25) { kr = 4; ki = 0; }
            for (int h = 0; h < 6; h++) {
                const int u = (int)lrint(20 * cos(h * M_PI / 3)), v = (int)lrint(20 * r * sin(h * M_PI / 3));
                int nu, nv; cell(d, y, u, v, &nu, &nv);
                // (expected: the subcarrier (u, v / r) times k, back to (u, v r))
                const double eu = kr * u - ki * v / r, ev = (ki * u + kr * v / r) * r;
                const double cu = eu < -128 ? -128 : eu > 127 ? 127 : eu, cv = ev < -128 ? -128 : ev > 127 ? 127 : ev;
                LCHECK(fabs(nu - cu) <= 1.5 && fabs(nv - cv) <= 1.5, "%s level %d hue %d: cell (%d, %d) -> (%d, %d), expected (%.1f, %.1f)", pal ? "PAL" : "NTSC", y, 60 * h, u, v, nu, nv, cu, cv);
            }
        }
        // a burst all noise: the colour stays as it was
        d->lf_wq = 0; int nu, nv; cell(d, 200, 17, -11, &nu, &nv); d->lf_wq = 32767;
        LCHECK(nu == 17 && nv == -11, "%s: weight 0 changed the cell (17, -11) -> (%d, %d)", pal ? "PAL" : "NTSC", nu, nv);
        // the gain's bounds: no entry above 4 or below 0.25 (Q12 sums of four pixels: +-16384)
        int bad = 0;
        for (int b = 0; b < 256; b++) { const double kr = d->lf_c[b] / 4096.0, ki = d->lf_s1[b] * r / 4096.0, m = hypot(kr, ki); if (m > 4.01 || m < 0.249) bad++; }
        LCHECK(bad == 0, "%s: %d table entries outside 0.25 .. 4", pal ? "PAL" : "NTSC", bad);
    }
    // levelfix 0: pic_apply leaves the fix off (chroma_pack calls lf_row only with lf_on)
    d->pic = (aaf_picture_t){0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 0}; pic_apply(d);
    LCHECK(d->lf_on == 0, "levelfix 0: lf_on %d", d->lf_on);
    d->pic.levelfix = 1; pic_apply(d);
    LCHECK(d->lf_on == 1, "levelfix 1: lf_on %d", d->lf_on);
    printf("level colour fix: %d checks, %d failed\n", checks, fails);
    free(d);
    return fails != 0;
}
