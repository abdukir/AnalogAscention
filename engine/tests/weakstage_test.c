// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// weakstage_test: the weak-signal stages switch on and off without moving the picture or its levels (make fasttest).
// aaf_test's synthetic stream (75 % bars under a white band, mode 59), its cases left as they are: this file includes
// aaf_test.c for its camera, transmitter and radio, and runs its own cases.
//   1. the same row in every stage: the picture's rows (the columns' mean per row, both fields woven as the receiver
//      shows them) with the weak stages off, in stage 1 and in stage 2 - each forced (AAF_WEAK 0 / 2 / 3), AAF_WKC=1
//      (stage 2's third row from the field before, below) - the shift that fits the band's top best, clean and at
//      12.7 dB by the envelope. Stage 2's old median of the row and the two above it puts the picture a field row (two
//      frame rows) down - reported, and asked to be over 1.5 frame rows so the measure itself is checked.
//   2. no step at the switch: the C/N stepping 16 / 5 (stage 0 / stage 2, 9.1 dB by the envelope) every 0.5 s, the
//      picture's rows in the fields of stage 2 against those of stage 0 (the old stage 2: reported).
//      (On this picture the band's top is the one clean edge: the vertical interval's half line above it, and the
//      colour's crosstalk at its lower end - luma bumps a row or two high that a vertical median moves by itself -
//      leave AAF_WKC 0.4 - 0.7 frame rows off here, against 0 on real pictures: explore/weakstage.)
//   3. a bright picture's levels under the weak rule: the carrier moved +-0.35 MHz at the field rate (as a transmitter's
//      AC-coupled video input moves it with a picture's brightness - 0.7 MHz over a field on the bench's pastel
//      ladder, explore/weakstage), C/N 8 (11.1 dB by the envelope: the weak level rule on): the white bar's level row
//      by row against the same stream without the move - AAF_WKLF (the default: the weak rule follows a move of both
//      levels larger than the lines' noise makes) against AAF_WKLF=0 (the old rule).
//   WS_PROBE=1: the C/N made against the envelope's figure and the stage (the numbers above).
// The switches are read when a decoder is made (aaf_new): each run sets them first.
#define main aaf_test_main
#include "aaf_test.c"
#undef main

static void wend(void) { if (cur_bad) fails++; }
// ---- per field: the columns' mean per row by weak stage and parity (the band's place), the white bar's level per row
typedef struct { aaf_t *d; int n; int prof_on; double pr[2][120]; int pn[2]; double ps[3][2][120]; int psn[3][2]; double wr[AAF_MAX_FIELD_LINES]; int wn[AAF_MAX_FIELD_LINES]; int keep; } ws_t;
static void ws_field(void *user, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    ws_t *w = user; (void)chroma; (void)line_us; (void)no;
    if (w->n >= 4096) return;
    aaf_stats_t s; aaf_stats(w->d, &s);
    if (w->prof_on == 2 && s.locked && s.vlock && lines >= 120 && s.weak_stage >= 0 && s.weak_stage <= 2) { const int pp = parity & 1; for (int r = 0; r < 120; r++) { double v = 0; for (int x = 300; x < 480; x++) v += luma[r * AAF_COLS + x]; w->ps[s.weak_stage][pp][r] += v / 180; } w->psn[s.weak_stage][pp]++; }
    if (w->prof_on == 1 && s.locked && s.vlock && lines >= 120) { const int pp = parity & 1; for (int r = 0; r < 120; r++) { double v = 0; for (int x = 300; x < 480; x++) v += luma[r * AAF_COLS + x]; w->pr[pp][r] += v / 180; } w->pn[pp]++; }
    w->n++;
    if (w->keep) for (int r = 60; r < lines - 30 && r < AAF_MAX_FIELD_LINES; r++) { double v = 0; for (int x = pal ? 40 : 56; x < (pal ? 90 : 106); x++) v += luma[r * AAF_COLS + x]; w->wr[r] += v / (pal ? 50 : 50); w->wn[r]++; }
}
// the stream: aaf_test's generator; wander (MHz) moves the carrier by wander x sin(2 pi field rate t)
typedef struct { gen_t g; ws_t w; aaf_t *d; double t, wander; int nf; } wr_t;
static void wr_open(wr_t *r, int pal, double cn, const char *wkc, const char *wklf) {
    memset(r, 0, sizeof *r); r->g = gen_new(pal); r->g.cn_db = cn;
    if (wkc) setenv("AAF_WKC", wkc, 1); else unsetenv("AAF_WKC");
    if (wklf) setenv("AAF_WKLF", wklf, 1); else unsetenv("AAF_WKLF");
    r->d = aaf_new(ws_field, &r->w); r->w.d = r->d;
    unsetenv("AAF_WKC"); unsetenv("AAF_WKLF");
    const aaf_picture_t p = {0, -1, 0, 100, 100, 0, 100, 1, 100, 0, 0, 0};
    aaf_set_picture(r->d, &p); aaf_set_ref(r->d, use_ref);
}
static void wr_for(wr_t *r, double seconds) {
    static uint8_t b[FLEN]; const int n = (int)(seconds / FRAME_S); const double fr = r->g.pal ? 50.0 : 60000.0 / 1001.0;
    for (int i = 0; i < n; i++) {
        frame(&r->g, b);
        if (r->wander != 0) {
            // (the reads of a frame: two units of 2016, 252 bursts of 8 a unit, a read every 24 radio cycles, a burst
            // every 9 slots; the phase of a carrier moved by wander sin(w t): -wander / f cos(w t), in turns)
            const double t0 = r->nf * FRAME_S, A = r->wander * 1e6;
            for (int u = 0; u < 2; u++) for (int j = 0; j < UR; j++) {
                const double t = t0 + u * FRAME_S / 2 + ((j / 8) * 9 + j % 8) * 24 / 400e6, ph = -A / fr * cos(2 * M_PI * fr * t);
                int8_t *q = (int8_t *)b + 78 + 2 * (u * UR + j); const double I = q[0], Q = q[1], c = cos(ph), s = sin(ph);
                const long i2 = lrint(I * c - Q * s), q2 = lrint(I * s + Q * c);
                q[0] = (int8_t)(i2 > 127 ? 127 : i2 < -127 ? -127 : i2); q[1] = (int8_t)(q2 > 127 ? 127 : q2 < -127 ? -127 : q2);
            }
        }
        r->nf++;
        if (aaf_frame(r->d, b, FLEN)) { printf("    frame refused\n"); fails++; return; }
    }
    r->t += seconds;
}
// (the vertical shift, in frame rows, of picture b against picture a: each a field profile per parity - the columns'
// mean, rows 0 - 119 - woven into frame rows as the receiver shows them (parity 1 below parity 0, fieldout.c), a
// running mean of 4 frame rows, then the least squares over shifts of -4 .. +4 frame rows in steps of 0.05, b read
// between its rows, over frame rows lo .. hi. The band's top (from the vertical interval's black to its white, frame
// rows 36 - 60) is the clean edge of this picture; its lower end, into the bars, carries the colour's crosstalk - a
// row or two of luma bumps that a vertical median moves by itself.)
static void weave(const double p[2][120], double *f) {
    double g[240]; for (int r = 0; r < 120; r++) { g[2 * r] = p[0][r]; g[2 * r + 1] = p[1][r]; }
    for (int k = 0; k < 240; k++) { double v = 0; int n = 0; for (int j = k - 2; j <= k + 1; j++) if (j >= 0 && j < 240) { v += g[j]; n++; } f[k] = v / n; }
}
static double frame_shift(const double a[2][120], const double b[2][120], int lo, int hi) {
    double fa[240], fb[240]; weave(a, fa); weave(b, fb);
    double best = 0, be = 1e300;
    for (double sh = -4; sh <= 4.0001; sh += 0.05) {
        double e = 0;
        for (int r = lo; r < hi; r++) { const double y = r + sh; const int k = (int)floor(y); const double f = y - k; const double v = (1 - f) * fb[k] + f * fb[k + 1]; e += (v - fa[r]) * (v - fa[r]); }
        if (e < be) { be = e; best = sh; }
    }
    return best;
}
// 1. the band's edge with the weak stages off, in stage 1, in stage 2 - each forced (AAF_WEAK 0 / 2 / 3: the row filter
// alone; the vertical lock the same in every run, which a weak signal's own stage would not give: its field starts
// read a line or two off now and then, run by run)
static void ws_prof(int pal, double cn, const char *weak, const char *wkc, double pr[2][120]) {
    setenv("AAF_WEAK", weak, 1); wr_t r; wr_open(&r, pal, cn, wkc, NULL); unsetenv("AAF_WEAK");
    wr_for(&r, 0.4); r.w.prof_on = 1; wr_for(&r, 0.4);
    for (int p = 0; p < 2; p++) for (int k = 0; k < 120; k++) pr[p][k] = r.w.pn[p] ? r.w.pr[p][k] / r.w.pn[p] : 0;
    aaf_free(r.d);
}
static void case_same_row(const char *name, int pal) {
    if (!begin(name)) return;
    static double p0[2][120], p1[2][120], p2[2][120], po[2][120];
    for (int k = 0; k < 2; k++) {
        const double cn = k ? 10 : 99;   // (clean; aaf_test's C/N 10: 12.7 dB by the envelope)
        ws_prof(pal, cn, "0", "1", p0); ws_prof(pal, cn, "2", "1", p1); ws_prof(pal, cn, "3", "1", p2); ws_prof(pal, cn, "3", "0", po);
        const double s1 = frame_shift(p0, p1, 36, 60), s2 = frame_shift(p0, p2, 36, 60), so = frame_shift(p0, po, 36, 60);
        if (verbose) printf("      C/N %.0f: the band's top against the stages off: stage 1 %+.2f, stage 2 %+.2f, the old stage 2 %+.2f frame rows; its lower end: %+.2f, %+.2f, %+.2f\n", cn, s1, s2, so, frame_shift(p0, p1, 84, 110), frame_shift(p0, p2, 84, 110), frame_shift(p0, po, 84, 110));
        check(fabs(s1) < 0.2, "stage 1: the picture where it is with the stages off (%+.2f frame rows)", s1);
        check(fabs(s2) < 0.75 && fabs(so) > 1.5, "stage 2 (AAF_WKC): within 0.75 frame rows of the stages off (%+.2f; the old stage 2 %+.2f)", s2, so);
    }
    wend();
}
// 2. the C/N stepping across the stages: the edge field by field
static void case_switch(const char *name, int pal, const char *wkc, int ask) {
    if (!begin(name)) return;
    wr_t r; wr_open(&r, pal, 16, wkc, NULL);
    wr_for(&r, 0.6); r.w.prof_on = 2;
    for (int k = 0; k < 6; k++) { r.g.cn_db = k & 1 ? 16 : 5; wr_for(&r, 0.5); }   // (16: stage 0; 5: 9.1 dB by the envelope, stage 2)
    static double a0[2][120], a2[2][120]; int ok = 1;
    for (int p = 0; p < 2; p++) { if (r.w.psn[0][p] < 5 || r.w.psn[2][p] < 5) ok = 0; for (int k = 0; k < 120; k++) { a0[p][k] = r.w.psn[0][p] ? r.w.ps[0][p][k] / r.w.psn[0][p] : 0; a2[p][k] = r.w.psn[2][p] ? r.w.ps[2][p][k] / r.w.psn[2][p] : 0; } }
    const double sh = frame_shift(a0, a2, 36, 60);
    aaf_stats_t s; aaf_stats(r.d, &s);
    if (verbose) printf("      fields of stage 0: %d + %d, of stage 2: %d + %d (by parity); the band's top in stage 2 against stage 0: %+.2f frame rows; lock losses %llu\n", r.w.psn[0][0], r.w.psn[0][1], r.w.psn[2][0], r.w.psn[2][1], sh, (unsigned long long)s.lock_losses);
    if (ask) {
        check(ok, "both stages seen in both fields (%d, %d / %d, %d fields)", r.w.psn[0][0], r.w.psn[0][1], r.w.psn[2][0], r.w.psn[2][1]);
        check(fabs(sh) < 0.75, "the picture in stage 2 where it is in stage 0: no step at the switch (%+.2f frame rows)", sh);
    } else if (verbose) printf("      (the old stage 2: %+.2f frame rows)\n", sh);
    aaf_free(r.d); wend();
}
// 3. the white bar's level row by row, the carrier moving with the picture
static void bar_rows(int pal, double cn, double wander, const char *wklf, double *prof, int *nrow) {
    wr_t r; wr_open(&r, pal, cn, NULL, wklf); r.wander = wander;
    wr_for(&r, 0.6); r.w.keep = 1; wr_for(&r, 1.2);
    int n = 0; for (int k = 0; k < AAF_MAX_FIELD_LINES; k++) { prof[k] = r.w.wn[k] ? r.w.wr[k] / r.w.wn[k] : -1; if (r.w.wn[k]) n++; }
    *nrow = n; aaf_free(r.d);
}
static void case_bright(const char *name, int pal) {
    if (!begin(name)) return;
    static double p0[AAF_MAX_FIELD_LINES], pn[AAF_MAX_FIELD_LINES], po[AAF_MAX_FIELD_LINES]; int n0, nn, no;
    bar_rows(pal, 8, 0, NULL, p0, &n0); bar_rows(pal, 8, 0.35, NULL, pn, &nn); bar_rows(pal, 8, 0.35, "0", po, &no);   // (C/N 8: 11.1 dB by the envelope, the weak level rule on)
    // (groups of 16 rows: each group's level against the still carrier's)
    double en = 0, eo = 0, e0 = 0; int g = 0;
    for (int r0 = 60; r0 + 16 < AAF_MAX_FIELD_LINES; r0 += 16) {
        double a = 0, b = 0, c = 0; int k = 0;
        for (int r = r0; r < r0 + 16; r++) if (p0[r] >= 0 && pn[r] >= 0 && po[r] >= 0) { a += p0[r]; b += pn[r]; c += po[r]; k++; }
        if (k < 12) continue;
        a /= k; b /= k; c /= k; g++;
        if (fabs(b - a) > en) en = fabs(b - a);
        if (fabs(c - a) > eo) eo = fabs(c - a);
        if (verbose) printf("      rows %3d-%3d: still %.1f, moved %.1f (%+.1f), the old rule %.1f (%+.1f)\n", r0, r0 + 15, a, b, b - a, c, c - a);
        e0 += a;
    }
    check(g >= 8, "the white bar's rows measured (%d groups)", g);
    // (+-0.35 MHz at the field rate: 0.007 MHz a line at most - the strong rule's own lag at 0.1 a line is 0.07 MHz,
    // about 4 levels here, and the follower leaves up to 12 times its noise's rms, about 0.14 MHz at 11 dB)
    check(en < 12 && en < 0.7 * eo, "the white bar's level within 12 levels of the still carrier's in every group of rows, and under 0.7 of the old weak rule's error (worst %.1f; the old rule %.1f)", en, eo);
    wend();
}
static void probe(void) {
    for (double cn = 3; cn <= 12; cn += 1) { wr_t r; wr_open(&r, 1, cn, NULL, NULL); wr_for(&r, 0.8); aaf_stats_t s; aaf_stats(r.d, &s); printf("probe cn %.0f: envelope %.1f dB, stage %d, locked %d/%d, lock losses %llu\n", cn, s.cn_db, s.weak_stage, s.locked, s.vlock, (unsigned long long)s.lock_losses); fflush(stdout); aaf_free(r.d); }
}
int main(int argc, char **argv) {
    if (getenv("WS_PROBE")) { probe(); return 0; }
    for (int i = 1; i < argc; i++) { if (!strcmp(argv[i], "-v")) verbose = 1; else only = argv[i]; }
    printf("weakstage_test (the weak-signal stages: the same row, no step, the levels of a bright picture)\n");
    case_same_row("weak stages, pal: the same row in every stage (AAF_WKC=1)", 1);
    case_same_row("weak stages, ntsc: the same row in every stage (AAF_WKC=1)", 0);
    case_switch("weak stages, pal: the C/N stepping 16 / 5, no step (AAF_WKC=1)", 1, "1", 1);
    case_switch("weak stages, pal: the C/N stepping 16 / 5, the old stage 2 (reported)", 1, "0", 0);
    case_bright("weak level rule, pal: the carrier moving with the picture, 11 dB by the envelope", 1);
    printf("%d of %d cases failed\n", fails, cases);
    return fails != 0;
}
