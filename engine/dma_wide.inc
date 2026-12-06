// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// ---------------------------------------------------------------- stage 1, DMA wide (filter code 4) on a sample timeline
// Included by frame_dma.inc (the plan and work there call it; nothing of the other paths changes). ARDSP_DMAW=1 selects
// it for the wide DMA stream (the old k vote stays the default until this one is proven); it needs a timeline of the
// reads (the code-4 layer, or the oracle below for tests). Design, measurements: sessions/2026-12-04/dma16/dec/NOTES.md.
//
// The tap at code 4 is a complex stream of exactly 22.4 MS/s (125/7 radio cycles a native sample) behind a +-8.85 MHz
// channel filter. The DMA reads it every 24 cycles (32-44 now and then), so consecutive reads are 1 or 2 native samples
// apart (3 rarely; 8-25 at a block reload); 72 % of the native samples are read. The timeline gives each read its native
// index (records: value, nat, conf; docs/DECODER_INTERFACE.md). Here, per frame:
//   1. each step between two records: its phase advance (atan, turns) and native samples k; the step's frequency on its
//      own alias 22.4 / k MHz, inside the window [wtop - 22.4 / k, wtop) under the sync tip, as v3 and the old DMA-W
//      place theirs (k = 1: 22.4 MHz wide, never wrong; k = 2: 11.2 MHz, the whole picture range at the owner's
//      deviation; k = 3: 7.47 MHz, too narrow, so placed at the alias nearest its neighbours' median); click repair
//      (v3's median rule) at low C/N; a step of 4 or more native samples (a reload) is not used;
//   2. the uniform 22.4 MS/s frequency: each native sample the frequency of the step it lies in (the phase between two
//      reads is a straight line, or with ARDSP_DMAW_CURV a parabola through the neighbouring steps' frequencies); short
//      stretches without a valid step (a reload's 8-25 samples, a click) bridged by a straight line between the
//      frequencies either side and marked filled in: the picture may use them, no measurement does (ok 0 at their
//      grid samples, ok bit 1 near them: the tracker keeps the field before's pixel where the two disagree);
//   3. the output grid (any rate: the tracker's; each grid sample at its fractional native position): luma by a
//      polyphase FIR on the native samples (the standard path's response, NTSC null on 3.58 MHz; PAL the same shape
//      stretched to its 4.43 MHz null), the tracking value a 357 ns box (as v3's three steps), chroma as v3 / DMA: the
//      high pass (native value less its 357 ns box) times the subcarrier on the native time axis, summed over 1 us,
//      with the coherence gate.
// Output: ardsp_smp_t on the grid (int16 in the ring's units), the tracker (stage 2) unchanged.
#include "dma_audio.inc"                            // (the sound subcarrier, off by default)
#define DMAW_NN 8192                                // native samples a frame (4032 reads + pre tail: ~5800), at most
#define DMAW_L 12                                   // luma FIR: taps -L+1 .. L around the native sample below the grid point
#define DMAW_NP 32                                  // its phases (1/32 native sample = 0.56 ns)
#define DMAW_FILL 40                                // longest stretch of native samples bridged
#define DMAW_BR 8                                   // ... and given to the picture (the block change's 5 - 6: dmaw_br)
#define DMAW_NB 256                                 // such stretches listed a frame, at most
#define DMAW_CB 11                                  // chroma box: 2 DMAW_CB + 1 native samples (1.03 us)
#define DMAW_CH 256                                 // native samples a chunk of the output pass
#define DMAW_MG 16                                  // and its margin either side (chroma box, [1 2 1])
#define DMAW_AC 256                                 // records a chunk for the angles (their products stay in L1)
// (working set, the box's A55 has 32 KB of L1 and pays dearly for the rest: per record the frequency (f, 2 bytes), its
// native samples and validity (2 bytes); per native sample the frequency (g, 2) and the run of read samples it ends (rl,
// 2). Frequencies from the step values on are int16 units about the window's centre (wtop - 11.2 MHz; a unit is
// 22.4 / 32768 MHz). Everything else is made where it is used: the tracking box and the chroma products in the output
// pass, per chunk of DMAW_CH native samples. g has 16 zeros in front (the box reaches 4 back from native 0).)
struct dmaw_scratch {
    int16_t f[DMA_MAXS]; uint8_t k[DMA_MAXS], stv[DMA_MAXS], cz[DMA_MAXS]; int16_t k3[DMA_MAXS], an[DMA_MAXS];
    int16_t g[16 + DMAW_NN + 64] __attribute__((aligned(16))); uint16_t rl[16 + DMAW_NN + 64] __attribute__((aligned(16)));
    int32_t bs[DMAW_NB + 1], be[DMAW_NB + 1];
};
static int dmaw_cwb(void) { static int v = -1; if (v < 0) { v = getenv("ARDSP_DMAW_CWB") ? atoi(getenv("ARDSP_DMAW_CWB")) : 4; v = v < 3 ? 3 : v > 6 ? 6 : v; } return v; }
static int dmaw_on(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW") && atoi(getenv("ARDSP_DMAW")) != 0; return v; }
// (ARDSP_DMAW_BR=0: no picture-only grid samples at the block change (dmaw_work), as before)
static int dmaw_br(void) { static int v = -1; if (v < 0) v = !getenv("ARDSP_DMAW_BR") || atoi(getenv("ARDSP_DMAW_BR")) != 0; return v; }
static int dmaw_curv(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW_CURV") ? atoi(getenv("ARDSP_DMAW_CURV")) : 0; return v; }
// (ARDSP_DMAW_FUSE=0: the work's first passes over the whole frame, as before (dmaw_work); the fused chunks need the steps from
// the gaps (ARDSP_DMAW_KKGAP, the default))
static int dmaw_fuse(void) { static int v = -1; if (v < 0) v = (!getenv("ARDSP_DMAW_FUSE") || atoi(getenv("ARDSP_DMAW_FUSE")) != 0) && (!getenv("ARDSP_DMAW_KKGAP") || atoi(getenv("ARDSP_DMAW_KKGAP")) != 0); return v; }

// ---- the luma filter: polyphase taps h[p][j], j = 0 .. 2L-1 for native samples i0 - L + 1 + j, the grid point at
// i0 + p / NP. The prototype is the target response T(f) (v3's five-tap filter a5, b5, c5 at 8.696 MS/s, its null on the
// subcarrier, to 0.95 of the null's mirror; then down to 0 by a raised cosine over 0.9 MHz; PAL: the same frequency axis
// x 4.434 / 3.580, except on a weak signal (v3's low-C/N taps: pal = 0 here)), as a continuous impulse response (the inverse transform on 2048 points to 11.2 MHz), a Hann window of
// +-L native samples, each phase scaled to 1 at DC. The per-native-sample value is the mean frequency over its 44.6 ns,
// so T is divided by that box's response.
// The work uses the taps in Q14 (hq), each phase's sum exactly 16384 (the rounding's rest on its largest tap).
struct dmaw_fir { float a5, b5, c5; int pal, lm; float cg; double fs; float h[DMAW_NP][2 * DMAW_L]; int16_t hq[DMAW_NP][2 * DMAW_L] __attribute__((aligned(16))); };
// (The inner sum's cosine: tn = K / 32 with K = 32 (j - L + 1) - p an integer, so the angle is 2 pi q K / 131072 and
// every cosine is an entry of one quarter-wave table, made once: no trigonometry a tap. The taps are bit-identical to
// the cos() a term of before (tools/firdes_test.c: hq and h for sharpness 0.5 .. 1.2, NTSC and PAL), 8x faster on x86,
// 16x under qemu-aarch64: the first frame's 0.25 s on the A55 was a third of the start-up drops.)
enum { DMAW_CN = 131072 };
static double dmaw_cq[DMAW_CN / 4 + 1];
static void dmaw_cos_init(void) {
    static int done; if (__atomic_load_n(&done, __ATOMIC_ACQUIRE)) return;
    for (int i = 0; i <= DMAW_CN / 4; i++) dmaw_cq[i] = cos(2 * M_PI * i / DMAW_CN);
    __atomic_store_n(&done, 1, __ATOMIC_RELEASE);
}
static inline double dmaw_cos_i(int64_t i) {               // cos(2 pi i / 131072)
    i %= DMAW_CN; if (i < 0) i += DMAW_CN;
    if (i <= DMAW_CN / 4) return dmaw_cq[i];
    if (i <= DMAW_CN / 2) return -dmaw_cq[DMAW_CN / 2 - i];
    if (i <= 3 * DMAW_CN / 4) return -dmaw_cq[i - DMAW_CN / 2];
    return dmaw_cq[DMAW_CN - i];
}
// ---- picture detail on DMA wide (ardsp_set_dma_detail, first value ARDSP_DMAW_LCOMP; 0 = the design above, unchanged).
// Two limits of mode 0, measured on rxbench's test pattern (sessions/2026-12-05/plans/picture-quality.md):
// - the Hann window of +-12 natives smooths the target by +-1.9 MHz: the subcarrier's null comes out at 0.107 (chroma
//   left in the luma: dot crawl on flat colour), and the band below it falls early;
// - the tracker draws its 720 pixels from the 8.4 MS/s grid by linear interpolation, which loses sinc^2(f / 8.4) on
//   average (0.83 at 2 MHz, 0.64 at 3 MHz): the screen shows less than the Sharpness setting's response.
// Modes (taps only: the same work and CPU):
//   1  least-squares taps (dmaw_design) for the same target, with an exact null at the subcarrier: dot crawl -38 %,
//      2 MHz +8 %, luma noise +0.6 dB;
//   2  as 1, the target divided by sinc^2(f / 8.4) below the null (gain capped at 2) and 0 above it (the five-tap
//      response's inverted lobe at 3.6 - 4.9 MHz, luma detail with its sign turned, left out): the Sharpness setting's
//      response on the screen; 2 MHz +38 %, edge 10-90 % 225 -> 189 ns, luma noise +2 dB; on a weak signal (the
//      plan's v3_rx_weak) mode 1's taps;
//   3  (test) proto-pix's LCOMP: the window design, the target divided by sinc^2 up to 4 MHz, the lobe kept;
//   4  (test) as 2 with the band held at the 2 MHz gain up to ARDSP_DMAW_NF1 (2.3 MHz) before a raised-cosine fall
//      to the null.
// The low-C/N taps (the weak-signal filter) always take mode 0. PAL: frequencies x 4.434 / 3.580.
static double dmaw_l5t(double a5, double b5, double c5, double f) { const double x = 2 * M_PI * f / (400.0 / V3_READ_CYC); return c5 + 2 * b5 * cos(x) + 2 * a5 * cos(2 * x); }
static inline __attribute__((always_inline)) double dmaw_lshape(int lm, double t, double f, double sc, double fnull, double a5, double b5, double c5, const double FS) {
    const double fx = f / sc, fg = 8.4;                     // (fg: the tracker's grid, MS/s: FS_OUT, rxfile's 8.4e6)
    if (lm == 3) { const double gx = M_PI * (f < 4.0 ? f : 4.0) / fg, sg = f > 0 ? sin(gx) / gx : 1; return t / (sg * sg); }
    if (fx >= fnull) return 0;
    if (lm == 2) {
        static double f1 = -1; if (f1 < 0) f1 = getenv("ARDSP_DMAW_NF1") ? atof(getenv("ARDSP_DMAW_NF1")) : 2.3;
        const double bx = M_PI * f / FS, box = f > 0 ? sin(bx) / bx : 1;   // (t carries 1 / box: keep it)
        const double g2 = dmaw_l5t(a5, b5, c5, 2.0), tl = t * box;
        const double n = fx <= f1 ? 1 : 0.5 * (1 + cos(M_PI * (fx - f1) / (fnull - f1)));
        const double hold = fx >= 2.0 ? g2 * n : tl;
        t = (tl > hold ? tl : hold) / box;
    }
    const double gx = M_PI * f / fg, sg = f > 0 ? sin(gx) / gx : 1, k = 1 / (sg * sg);
    return t * (k < 2 ? k : 2);
}
// (detail modes 1, 2, 4: least squares instead of the window (above). Per phase the taps minimise sum W(f) |box(f) (H(f) - T(f))|^2 over the 2049 points (W 4 in the
// notch region 3.2 - 4.4 MHz x sc) with H(0) = 1 and H(fsc) = 0 exactly (cos and sin parts): a 27 x 27 system, the
// normal matrix Toeplitz in the tap distance, the same for all phases (taps at integer native steps).)
static int dmaw_ls_solve(double *A, double *b, int n) {     // A n x n row-major, b n: A x = b in place (b <- x); partial pivoting
    for (int c = 0; c < n; c++) {
        int pr = c; for (int r = c + 1; r < n; r++) if (fabs(A[r * n + c]) > fabs(A[pr * n + c])) pr = r;
        if (fabs(A[pr * n + c]) < 1e-300) return -1;
        if (pr != c) { for (int k = 0; k < n; k++) { const double t = A[c * n + k]; A[c * n + k] = A[pr * n + k]; A[pr * n + k] = t; } const double t = b[c]; b[c] = b[pr]; b[pr] = t; }
        for (int r = c + 1; r < n; r++) { const double m = A[r * n + c] / A[c * n + c]; if (m == 0) continue; for (int k = c; k < n; k++) A[r * n + k] -= m * A[c * n + k]; b[r] -= m * b[c]; }
    }
    for (int c = n - 1; c >= 0; c--) { double t = b[c]; for (int k = c + 1; k < n; k++) t -= A[c * n + k] * b[k]; b[c] = t / A[c * n + c]; }
    return 0;
}
// ---- detail mode 5: the line comb (ardsp.c cmb_line). Besides the luma, the work puts on the grid (in the comb's
// ring, dmaw_work) the subcarrier band's complex envelope D: the chroma pass's products through a 3-native and an
// 8-native box, between the natives linearly (dmaw_cmbk); the tracker takes, per pixel, the half difference of D on this
// line and on the comb line before it (NTSC one line, PAL two), where the chroma (the same colour gives the same D against
// the absolute-time reference) cancels and the luma detail around the subcarrier (whose D turns by w H = pi a line,
// 2 pi x 283.75 x 2 for PAL's two) remains, and puts it back on the subcarrier: luma at 2.4 - 5 MHz that the notch
// takes out. The luma taps leave that band to it: their target is the screen's target less what the comb path gives
// (dmaw_cmb_g), so on a still picture both together give the Sharpness setting's response up to the subcarrier and the comb
// path's roll-off above it; where the lines differ the tracker falls back to the notch alone (the taps' exact null and
// little around it: also less chroma left in the luma than modes 0 - 2).
// the comb path's response at f (MHz; fs: the subcarrier) relative to the chroma pass's at fs (gcomp takes out the
// native box and the [1 2 1] there; norm 1: the high pass's gain at fs alone): the native box, the high pass (native less
// the 9-native trapezoid), the [1 2 1], the two-block window, the linear interpolations between the windows (5.6 MS/s)
// and in the tracker (8.4 MS/s)
static inline __attribute__((always_inline)) double dmaw_cmb_g(double f, double fs, int norm, const double FS) {
    const double w = 2 * M_PI * f / FS, B8 = (2 * (1 + 2 * cos(w) + 2 * cos(2 * w) + 2 * cos(3 * w)) + 2 * cos(4 * w)) / 16, hp = 1 - B8;
    if (norm) return hp;
    const double bx = M_PI * f / FS, box = f > 0 ? sin(bx) / bx : 1, c2 = cos(0.5 * w) * cos(0.5 * w);
    const double bs = M_PI * fs / FS, boxs = sin(bs) / bs, c2s = cos(M_PI * fs / FS) * cos(M_PI * fs / FS);
    const double dl = f - fs, ww = fabs(dl) < 1e-9 ? 1 : sin(8 * M_PI * dl / FS) / (8 * sin(M_PI * dl / FS));
    const double x1 = M_PI * dl / 5.6, s1 = fabs(x1) < 1e-9 ? 1 : sin(x1) / x1, x2 = M_PI * dl / 8.4, s2 = fabs(x2) < 1e-9 ? 1 : sin(x2) / x2;
    return box / boxs * hp * c2 / c2s * ww * s1 * s1 * s2 * s2;
}
// mode 5's tap target at f (the design's units: divided by the native box): the screen's target Q (the five-tap response
// up to 2 MHz, then its 2 MHz gain g2 held to the subcarrier) less g2 times the comb path's (dmaw_cmb_g, 1 at the
// subcarrier), divided by the tracker's interpolation loss sinc^2(f / 8.4) (at most x 2.5); 0 from the subcarrier up
static inline __attribute__((always_inline)) double dmaw_cmb_t(double f, double sc, double fnull, double box, double a5, double b5, double c5, const double FS) {
    const double fx = f / sc, fs = fnull * sc;
    if (fx >= fnull) return 0;
    const double g2 = dmaw_l5t(a5, b5, c5, 2.0), Q = fx < 2.0 ? dmaw_l5t(a5, b5, c5, fx) : g2;
    const double Gn = dmaw_cmb_g(f, fs, 0, FS) / dmaw_cmb_g(fs, fs, 1, FS);
    const double gx = M_PI * f / 8.4, sg = f > 0 ? sin(gx) / gx : 1, k = 1 / (sg * sg);
    return (Q - g2 * Gn) / box * (k < 2.5 ? k : 2.5);
}
// The tracking filter's lift (dmaw_track, specks 2026-12-06): its [1 1 1] over the natives, ahead of the angle, takes
// the video above ~1.5 MHz down with the noise (0.87 at 2 MHz, 0.84 at 3: the picture came out soft, which is why it ran
// on a weak signal only). Most of what it does for the picture happens before the angle, where the noise is still
// linear: a click needs the narrow band's noise to beat the signal. The loss after the angle is linear and the luma taps
// can give it back: for frames the tracking filter works on at a signal that is not weak, taps with the target divided
// by the [1 1 1]'s response to the power ARDSP_DMAW_TKEQP (1.6: the measured loss is a little more than the plain
// [1 1 1]'s, the natives not read being a straight line) and at most 1 / ARDSP_DMAW_TKEQMIN (0.6). The picture's response
// then within 4 % of the plain taps' to 4 MHz, temporal noise +3 %, and the specks at 26 - 33 dB of C/N 30 - 50 % fewer
// (sessions/2026-12-06/specks). ARDSP_DMAW_TKEQ=0: no lift.
static int dmaw_trk_eq_v = -1; static double dmaw_trk_eqmin = 0.6, dmaw_trk_eqp = 1.6;
static int dmaw_trk_runs(int lowcn);
static int dmaw_trk_eq(void) {
    if (dmaw_trk_eq_v < 0) {
        if (getenv("ARDSP_DMAW_TKEQMIN")) dmaw_trk_eqmin = atof(getenv("ARDSP_DMAW_TKEQMIN"));
        if (getenv("ARDSP_DMAW_TKEQP")) dmaw_trk_eqp = atof(getenv("ARDSP_DMAW_TKEQP"));
        int v = getenv("ARDSP_DMAW_TKEQ") ? atoi(getenv("ARDSP_DMAW_TKEQ")) : 1, e = -1;
        __atomic_compare_exchange_n(&dmaw_trk_eq_v, &e, v, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
    return __atomic_load_n(&dmaw_trk_eq_v, __ATOMIC_ACQUIRE);
}
// (FS: the native rate, MHz; the tap's 22.4 a literal in its own copy (dmaw_design), so that its taps are those of before
// to the bit)
static inline __attribute__((always_inline)) void dmaw_design_t(dmaw_fir_t *F, const double FS) {
    dmaw_cos_init();
    const double fsr = 400.0 / V3_READ_CYC, sc = F->pal ? 4.43361875 / 3.579545 : 1.0, fnull = 3.579545;
    // (the v3 response is symmetric about fsr / 2 = 4.348; up to 4.0 as the old DMA design, then a taper to 4.9 MHz)
    const double fa = 4.0 * sc, fb = 4.9 * sc;
    const int lmv = F->lm & 15, eq = F->lm & 16;   // (16: the tracking filter's lift, dmaw_trk_eq)
    const int ls = lmv == 1 || lmv == 2 || lmv == 4 || lmv == 5, tg = lmv == 2 ? 1 : lmv == 3 ? 3 : lmv == 4 ? 2 : 0;
    F->cg = 0;
    if (lmv == 5) F->cg = (float)(2.0 * dmaw_l5t(F->a5, F->b5, F->c5, 2.0) / dmaw_cmb_g(fnull * sc, fnull * sc, 1, FS));
    enum { NFq = 2048, N2 = 2 * DMAW_L, NS = 2 * DMAW_L + 3 }; double T[NFq + 1], Wq[NFq + 1];   // (on the stack: two threads may design at once)
    for (int q = 0; q <= NFq; q++) {
        const double f = (0.5 * FS) * q / NFq, fx = f / sc, x = 2 * M_PI * fx / fsr;
        double t = F->c5 + 2 * F->b5 * cos(x) + 2 * F->a5 * cos(2 * x);
        if (f > fa) t *= f >= fb ? 0 : 0.5 * (1 + cos(M_PI * (f - fa) / (fb - fa)));
        const double bx = M_PI * f / FS, box = f > 0 ? sin(bx) / bx : 1; t /= box;
        if (tg) t = dmaw_lshape(tg, t, f, sc, fnull, F->a5, F->b5, F->c5, FS);
        if (lmv == 5) t = dmaw_cmb_t(f, sc, fnull, box, F->a5, F->b5, F->c5, FS);
        if (eq) { const double h3 = pow((1 + 2 * cos(2 * M_PI * f / FS)) / 3, dmaw_trk_eqp); t /= h3 > dmaw_trk_eqmin ? h3 : dmaw_trk_eqmin; }
        T[q] = (q == 0 || q == NFq ? 0.5 : 1.0) * t;           // (the trapezoid's end weights in T)
        Wq[q] = (q == 0 || q == NFq ? 0.5 : 1.0) * box * box * (fx >= 3.2 && fx <= 4.4 ? 4.0 : 1.0);
    }
    double R[N2]; if (ls) for (int d_ = 0; d_ < N2; d_++) { double a = 0; int64_t idx = 0; for (int q = 0; q <= NFq; q++, idx += 32 * d_) a += Wq[q] * dmaw_cos_i(idx); R[d_] = a; }
    for (int p = 0; p < DMAW_NP; p++) {
        double s = 0, hh[2 * DMAW_L];
        if (ls) {
            double A[NS * NS], b[NS]; const double wn = 2 * M_PI * fnull * sc / FS;
            for (int j = 0; j < N2; j++) {
                const int64_t K = 32 * (j - DMAW_L + 1) - p; const double tn = (double)K / 32;
                double a = 0; int64_t idx = 0;
                for (int q = 0; q <= NFq; q++, idx += K) a += Wq[q] * (q == 0 || q == NFq ? 2.0 : 1.0) * T[q] * dmaw_cos_i(idx);
                b[j] = a;
                for (int k = 0; k < N2; k++) A[j * NS + k] = R[j > k ? j - k : k - j] + (j == k ? 1e-9 * R[0] : 0);
                A[j * NS + N2] = A[N2 * NS + j] = 1; A[j * NS + N2 + 1] = A[(N2 + 1) * NS + j] = cos(wn * tn); A[j * NS + N2 + 2] = A[(N2 + 2) * NS + j] = sin(wn * tn);
            }
            for (int r = N2; r < NS; r++) for (int k = N2; k < NS; k++) A[r * NS + k] = 0;
            b[N2] = 1; b[N2 + 1] = b[N2 + 2] = 0;
            if (dmaw_ls_solve(A, b, NS) == 0) { for (int j = 0; j < N2; j++) { hh[j] = b[j]; s += hh[j]; } }
            else { for (int j = 0; j < N2; j++) hh[j] = j == DMAW_L - 1; s = 1; }
        } else
        for (int j = 0; j < 2 * DMAW_L; j++) {
            const double tn = (double)(j - DMAW_L + 1) - (double)p / DMAW_NP;      // (native samples from the grid point)
            const int64_t K = 32 * (j - DMAW_L + 1) - p;
            double a = 0; int64_t idx = 0;
            for (int q = 0; q <= NFq; q++, idx += K) a += T[q] * dmaw_cos_i(idx);
            const double w = fabs(tn) < DMAW_L ? 0.5 * (1 + cos(M_PI * tn / DMAW_L)) : 0;
            hh[j] = a * w; s += hh[j];
        }
        for (int j = 0; j < 2 * DMAW_L; j++) F->h[p][j] = (float)(hh[j] / s);
        int32_t sq = 0; int jm = 0;
        for (int j = 0; j < 2 * DMAW_L; j++) { F->hq[p][j] = (int16_t)lrint(hh[j] / s * 16384.0); sq += F->hq[p][j]; if (fabs(hh[j]) > fabs(hh[jm])) jm = j; }
        F->hq[p][jm] = (int16_t)(F->hq[p][jm] + 16384 - sq);
    }
}
static void dmaw_design(dmaw_fir_t *F) { if (F->fs > 0) dmaw_design_t(F, F->fs); else dmaw_design_t(F, 22.4); }
// (PAL's wide band (to 6.1 MHz) costs luma noise on a weak signal: FM noise grows with f^2; 0.5 dB of PSNR against the
// CPU path at 8 - 15 dB C/N. Below ARDSP_DMAW_PALCN (18 dB, estimated: the ripple) PAL takes NTSC's band, back from
// 2 dB more.)
static int dmaw_weak(const ardsp_t *d) {
    static double on = -1; static int w; if (on < 0) on = getenv("ARDSP_DMAW_PALCN") ? atof(getenv("ARDSP_DMAW_PALCN")) : 18;
    const double cn = d->ripple > 0.002f ? -20.0 * log10((double)d->ripple) - 3.0 : 0;
    if (!w && cn > 0 && cn < on) w = 1; else if (w && cn > on + 2) w = 0;
    return w;
}
// The designed filters, by taps and band. Each is designed into its own memory and then published (a pointer appended
// with release), never changed or freed after: the plan reads them without a lock, and a thread that is not the plan's
// (ardsp_set_sharpness, ardsp_dma_prewarm) may design one at the same time. Two threads designing the same one at
// once both publish it; the first is found. DMAW_FT entries (eight sharpness levels and the low-C/N taps, both bands,
// take 18); past that a design is kept in dmaw_fir_x, the last one only.
enum { DMAW_FT = 48 };
static dmaw_fir_t *dmaw_fir_p[DMAW_FT], *dmaw_fir_x; static int dmaw_fir_n;
// (fs: the native rate the taps are for, 0 = the tap's 22.4 MS/s (ardsp_set_dma_native))
static const dmaw_fir_t *dmaw_fir_find(float a5, float b5, float c5, int pal, int lm) {
    const double fs = dmaw_mt ? dmaw_fsd : 0;
    const int n = __atomic_load_n(&dmaw_fir_n, __ATOMIC_ACQUIRE);
    for (int i = 0; i < n && i < DMAW_FT; i++) {
        const dmaw_fir_t *F = __atomic_load_n(&dmaw_fir_p[i], __ATOMIC_ACQUIRE);
        if (F && F->a5 == a5 && F->b5 == b5 && F->c5 == c5 && F->pal == pal && F->lm == lm && F->fs == fs) return F;
    }
    const dmaw_fir_t *X = __atomic_load_n(&dmaw_fir_x, __ATOMIC_ACQUIRE);
    return X && X->a5 == a5 && X->b5 == b5 && X->c5 == c5 && X->pal == pal && X->lm == lm && X->fs == fs ? X : NULL;
}
static dmaw_fir_t *dmaw_fir_new(float a5, float b5, float c5, int pal, int lm) {
    static dmaw_fir_t oom; dmaw_fir_t *F = aligned_alloc(16, sizeof *F);
    if (!F) { oom.a5 = a5; oom.b5 = b5; oom.c5 = c5; oom.pal = pal; oom.lm = lm; oom.fs = dmaw_mt ? dmaw_fsd : 0; dmaw_design(&oom); return &oom; }   // (no memory: as before 2026-12-05, one static filter)
    F->a5 = a5; F->b5 = b5; F->c5 = c5; F->pal = pal; F->lm = lm; F->fs = dmaw_mt ? dmaw_fsd : 0; dmaw_design(F);
    const int i = __atomic_fetch_add(&dmaw_fir_n, 1, __ATOMIC_ACQ_REL);
    if (i < DMAW_FT) __atomic_store_n(&dmaw_fir_p[i], F, __ATOMIC_RELEASE);
    else { __atomic_store_n(&dmaw_fir_n, DMAW_FT, __ATOMIC_RELEASE); __atomic_store_n(&dmaw_fir_x, F, __ATOMIC_RELEASE); }   // (the one before stays allocated: a worker may still use it)
    return F;
}
static const dmaw_fir_t *dmaw_fir_get(float a5, float b5, float c5, int pal, int lm, int prof) {
    const dmaw_fir_t *F = dmaw_fir_find(a5, b5, c5, pal, lm); if (F) return F;
    // (a miss designs both bands: PAL's switch to the narrow one on a weak signal then costs nothing in the plan)
#ifdef ARDSP_DMA_PROF
    const double td0 = dprof_now();
#endif
    F = dmaw_fir_new(a5, b5, c5, pal, lm);
    if (!dmaw_fir_find(a5, b5, c5, !pal, lm)) dmaw_fir_new(a5, b5, c5, !pal, lm);
#ifdef ARDSP_DMA_PROF
    // (one-off: its own slot, 31, and out of the plan's slots; dmaperf takes it out of the plan's time)
    if (prof) { const double dt_ = dprof_now() - td0; ardsp_dma_prof[31] += dt_; ardsp_dma_prof_name[31] = "w4 FIR design"; dprof_t += dt_; }
#endif
    (void)prof;
    return F;
}
static const dmaw_fir_t *dmaw_fir(float a5, float b5, float c5, int pal, int lm) { return dmaw_fir_get(a5, b5, c5, pal, lm, 1); }
// (the taps a detail mode needs, designed ahead: its own, mode 1's for modes 2 and 5 on a weak signal, and the same with
// the tracking filter's lift where that may run)
static void dmaw_fir_warm(float a5, float b5, float c5, int mode) {
    dmaw_fir_get(a5, b5, c5, 0, mode, 0); if (mode == 2 || mode == 5) dmaw_fir_get(a5, b5, c5, 0, 1, 0);
    if (dmaw_trk_eq()) { dmaw_fir_get(a5, b5, c5, 0, mode | 16, 0); if (mode == 2 || mode == 5) dmaw_fir_get(a5, b5, c5, 0, 1 | 16, 0); }
}
static int dmaw_fir_cmb(const dmaw_fir_t *F, float *cg) { if (!F || (F->lm & 15) != 5) return 0; *cg = F->cg; return 1; }   // (mode 5's taps: the comb path's gain)
// the detail mode in force (ardsp_set_dma_detail; its first value ARDSP_DMAW_LCOMP, default 0)
static int dmaw_lmode_v = -1;
static int dmaw_lmode(void) {
    int v = __atomic_load_n(&dmaw_lmode_v, __ATOMIC_ACQUIRE);
    if (v < 0) { v = getenv("ARDSP_DMAW_LCOMP") ? atoi(getenv("ARDSP_DMAW_LCOMP")) : 0; v = v < 0 || v > 5 ? 0 : v; int e = -1; __atomic_compare_exchange_n(&dmaw_lmode_v, &e, v, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE); v = __atomic_load_n(&dmaw_lmode_v, __ATOMIC_ACQUIRE); }
    return v;
}

// ---- records: the timeline of this frame's reads (native index, confidence)
// ARDSP_DMAW_TRUTH=file (rxbench syn ... dma4 with RXB_TRUTH): the oracle, each read's native step from the synthetic
// stream's truth. ARDSP_DMAW_ERR="pw,pr[,seed]": errors put in as the code-4 timeline makes them: a read's index one off
// (isolated, the next ones right; conf 255) with probability pw a read; a reload's decision one off with probability pr,
// everything after it shifted by one native sample until the next reload, its conf low more often than a right one's
// (DECODER_INTERFACE.md's table, roughly).
typedef struct {
    FILE *tf; int64_t nat; int have; uint64_t rng; double pw, pr; int off;
    uint64_t nrel, nrel_bad, nidx_bad;
} dmaw_oracle_t;
static double dmaw_rand(uint64_t *s) { *s ^= *s >> 12; *s ^= *s << 25; *s ^= *s >> 27; return (double)((*s * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0); }
static int dmaw_oracle(const ardsp_dmahdr_t *h, const uint16_t *s, int64_t s0, dtl4_out_t *o4) {
    static dmaw_oracle_t O; static int init; static dtl_out_t ob; dtl_out_t *o = &ob; static int64_t nat_last;
    if (!init) {
        init = 1; O.tf = getenv("ARDSP_DMAW_TRUTH") ? fopen(getenv("ARDSP_DMAW_TRUTH"), "rb") : NULL;
        if (O.tf) setvbuf(O.tf, NULL, _IOFBF, 1 << 20);              // (whole megabytes: the scratch disks are network mounts)
        int seed = 1; if (getenv("ARDSP_DMAW_ERR")) sscanf(getenv("ARDSP_DMAW_ERR"), "%lf,%lf,%d", &O.pw, &O.pr, &seed);
        O.rng = 0x9E3779B97F4A7C15ull ^ (uint64_t)seed * 0xD1B54A32D192ED03ull;
    }
    o->n = 0; o4->n = 0;
    if (!O.tf) return -1;
    const int k = (int)h->k;
    for (int i = 0; i < k && o->n < DTL_MAXOUT; i++) {
        const int c = fgetc(O.tf); if (c == EOF) break;
        uint8_t conf = 255;
        if (!O.have || c == 0) { O.have = 1; conf = 0; O.nat += 64; }
        else {
            O.nat += c;
            if (c >= 4) {                                              // (a reload: the decision)
                const int bad = dmaw_rand(&O.rng) < O.pr;
                O.off = bad ? (dmaw_rand(&O.rng) < 0.5 ? -1 : 1) : 0; O.nrel++; O.nrel_bad += (uint64_t)bad;
                const double u = dmaw_rand(&O.rng);
                conf = (uint8_t)(bad ? (u < 0.6 ? 1 + 62 * dmaw_rand(&O.rng) : 64 + 126 * dmaw_rand(&O.rng)) : (u < 0.85 ? 64 + 190 * dmaw_rand(&O.rng) : 1 + 62 * dmaw_rand(&O.rng)));   // (0 is a restart)
            }
        }
        o->x[o->n] = s[i]; o->nat[o->n] = O.nat + O.off; o->gap[o->n] = (uint8_t)(c > 1 ? (c - 1 > 255 ? 255 : c - 1) : 0); o->conf[o->n] = conf; o->src[o->n] = s0 + i;
        o->n++;
    }
    if (O.pw > 0)                                                      // (isolated index errors, where the order allows)
        for (int q = 1; q + 1 < o->n; q++) {
            if (o->conf[q] != 255 || o->conf[q + 1] != 255 || dmaw_rand(&O.rng) >= O.pw) continue;
            const int64_t a = o->nat[q - 1], b = o->nat[q + 1], x = o->nat[q], y = dmaw_rand(&O.rng) < 0.5 ? x - 1 : x + 1;
            const int64_t z = y > a && y < b ? y : (x - 1 > a ? x - 1 : x + 1 < b ? x + 1 : x);
            if (z != x) { o->nat[q] = z; O.nidx_bad++; }
        }
    static int dbg = -1, cnt; if (dbg < 0) dbg = getenv("ARDSP_DMADBG") ? atoi(getenv("ARDSP_DMADBG")) : 0;
    if (dbg && ++cnt % 500 == 0) fprintf(stderr, "dmaw oracle: reloads %llu (%llu wrong), index errors %llu\n", (unsigned long long)O.nrel, (unsigned long long)O.nrel_bad, (unsigned long long)O.nidx_bad);
    // (as the timeline's record: nat0 / src0, gaps; ang not filled, the stage makes its own)
    o4->n = o->n;
    if (o->n) { o4->nat0 = o->nat[0]; o4->src0 = o->src[0]; }
    for (int i = 0; i < o->n; i++) {
        const int64_t d = o->nat[i] - (i ? o->nat[i - 1] : nat_last) - 1;
        o4->x[i] = o->x[i]; o4->ang[i] = 0; o4->conf[i] = o->conf[i]; o4->gap[i] = (uint8_t)(d < 0 ? 0 : d > 255 ? 255 : d);
        if (d > 255 || d < 0) o4->conf[i] = 0;
    }
    if (o->n) nat_last = o->nat[o->n - 1];
    return o->n;
}

// ---- plan: the frame's records into buf / tt. tt: the native sample's time, t(nat) = W.t0 + (nat - W.nat0) W.Tn cycles,
// started from the frame stamps' read time. The native clock is the radio's, and the picture's time axis must not move
// with the stamps: they wander by +-2000 cycles over tens of frames (synthetic streams; following them at 1/256 a frame
// moved the picture by samples). But the read-time model and the native count also drift apart slowly (real zn clip:
// 1000 cycles in 550 frames, ~7 ppm), and the frame times, sweep holes and float times need the two near each other. So
// a slow type-2 loop on the native period (time constant ~4000 frames, critically damped): the drift is taken out as a
// rate change of 7 ppm (the tracker learns line lengths), the wander hardly reaches the picture (g1 = 1/16384: under
// 1 ns; 1/2048 put 8.7 ns of line jitter into the test pattern). The difference while the loop settles (up to ~15000
// cycles) goes to the sweep holes' times (pl->w4e). More than 100000 cycles apart (a timeline that lost count without
// saying so): a fresh start from the reads.
typedef struct { int have; int64_t nat0, nat_last; double t0, Tn, e; } dmaw_tb_t;
// The count against the frame stamps. mcycle is exact for the read `items` - 1 (radio image zi: to the 100 MHz
// counter's 4 cycles over 8000 frames, with a stamp 28 - 40 cycles late in about one frame in thirty), so the native
// time of that read less the stamp stays the same along a right count. The timeline loses count where the radio's CPU
// takes bus slots for long (the sweep step, once a field: ~17 long spacings of 48 cycles in a row, read as 34 where the
// picture is flat): zi43_w4, 1.7 - 9.8 native samples short at each sweep step, i.e. the picture 0.1 - 0.5 us early
// from there on, the tracker's sync edge 1 - 4 grid samples off (live: the picture jumped sideways once a field and the
// loop fell back to the template about once a second). So: that difference (r) against its mean (ref); off by 0.7 native
// samples or more in two stamps in a row (one late stamp is not enough), the count is put right in whole native samples
// from the next records on (dt.t0). The sweep step sits in the vertical interval (the engine steers it there), and so
// do the frame or two before the correction. ARDSP_DMAW_STC=0: off.
// (level 4: the stamp's offset from the read's time may differ with the stamped unit's chain (16- / 32-bit reads): a
//  reference each, ty 0 = A, 1 = B; levels 1-3 ty 2)
typedef struct { int hv[3], pd[3], ns, got; double rf[3], d1v[3], dl; uint32_t R[4]; int64_t mc[4]; int8_t ga[4], gb[4]; uint8_t ty[4]; uint64_t fix, nat_fix; } dmaw_st_t;
#define ST_RESET(S_) ((S_).hv[0] = (S_).hv[1] = (S_).hv[2] = 0, (S_).pd[0] = (S_).pd[1] = (S_).pd[2] = 0)
static int dmaw_stc(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW_STC") ? atoi(getenv("ARDSP_DMAW_STC")) != 0 : 1; return v; }
// ---- the matched rate's timeline (ardsp_set_dma_native, dmaw_mt): the tap at the DMA's own read rate. The DMA reads
// every 24 cycles, 34 after the 32nd read of a block and after every 30th from there (a group of reads; the rare
// 38 / 42 / 48 / 50, and the block change of 96 or 104 .. 114: dma_tl4.h), and the tap's native period P is a little
// longer than 24 (24.344 cycles at 0x4162018f). So inside a group each read is the next native sample, except where the
// read's place in its native sample (its phase u, cycles from the sample's start) has come down below d = P - 24: the
// read after it falls in the same sample and returns the same value, read twice (1.3 % of the reads; the phase then
// jumps up by 24). Across a long spacing the reads are 1 or 2 native samples apart, across a block change 3 .. 5.
// Here, per frame: each group's phase at its first read from its read-twice value, if it has one (to d: 0.34 cycles),
// else bounded by its having none (u >= (n - 1) d); then group by group the native samples between their first reads,
// from the phases either side (exact where both are known: the spacing's 34 .. 50 cycles are less than P apart), or
// with the usual 34 where the next group's phase is open; the reads read twice are left out (the same native sample).
// Out as the timeline's (dtl4_out_t: nat0, gaps, conf; the records' reads at mrq[], read q of the records = src0 +
// mrq[q]). A run of three or more equal reads (the tap frozen: a sweep hole's restart) tells nothing: its group's
// phase is the one carried. A count gone wrong (a phase open across an irregular spacing) is put right by the frame
// stamps (dmaw_plan_samples, as on the default timeline).
#define DMAW_MGF 32                                  // reads in a block's first group
#define DMAW_MGL 30                                  // ... and in the others
typedef struct {
    int have; uint32_t next; int64_t nat;            // the frame before: its last read's native index; the next frame's first read
    double ulo, uhi;                                 // ... and that read's phase (cycles in its native sample; open: 0, P)
    uint64_t frames, groups, dupg, open_n, contra, bc, bcx, frozen, restarts, twice, chance;
} dmaw_mt_t;
static dmaw_mt_t dmaw_M;
static int16_t dmaw_mrq[DTL_MAXOUT];                 // (the records' reads: read src0 + mrq[q])
static float dmaw_mru[DTL_MAXOUT];                   // (and each read's phase in its native sample, the middle of what is known, cycles)
// (the record of read q (from src0): the last record whose read is at most q; o->n past the last)
static int dmaw_mrec_of(const dtl4_out_t *o, int32_t q) {
    if (o->n == 0 || q > dmaw_mrq[o->n - 1]) return o->n;
    int lo = 0, hi = o->n - 1;
    while (lo < hi) { const int m = (lo + hi + 1) >> 1; if (dmaw_mrq[m] <= q) lo = m; else hi = m - 1; }
    return lo;
}
static int dmaw_mrec(const ardsp_dmahdr_t *h, const uint16_t *s, dtl4_out_t *o, uint16_t *xo, int xcap, int fresh) {
    dmaw_mt_t *M = &dmaw_M;
    const double P = dmaw_tnd, d = P - 24.0;
    const int k = (int)h->k;
    if (fresh) M->have = 0;
    o->n = 0; o->xp = xo; o->src0 = h->first; o->nat0 = 0;
    if (k < 2 || k > 4096 || xcap < k) return 0;
    M->frames++;
    const int cont = M->have && h->first == M->next;
    if (!cont) { M->restarts++; M->have = 0; }
    M->next = h->first + (uint32_t)k;
    // (per group g: reads [ga, gb); its phase at ga: [plo, phi], jd the read read twice (-1 none), usable)
    enum { NG = 4096 / DMAW_MGL + 2 };
    int ga[NG], gb[NG], jd[NG], ng = 0; double plo[NG], phi_[NG];
    // (the reads equal to the one before, in one pass: ~1.6 % of them)
    int16_t eqi[4096]; int ne = 0;
    {   typedef uint16_t mt_u8 __attribute__((vector_size(16))); typedef uint64_t mt_q2 __attribute__((vector_size(16)));
        int j = 1;
        for (; j + 8 <= k; j += 8) {                                    // (eight at a time; the rare hit one by one)
            mt_u8 x, y; memcpy(&x, s + j, 16); memcpy(&y, s + j - 1, 16);
            const mt_q2 m = (mt_q2)(x == y);
            if (m[0] | m[1]) for (int i = j; i < j + 8; i++) { eqi[ne] = (int16_t)i; ne += s[i] == s[i - 1]; }
        }
        for (; j < k; j++) { eqi[ne] = (int16_t)j; ne += s[j] == s[j - 1]; }
    }
    int qe = 0;
    for (int a = 0; a < k && ng < NG; ng++) {
        const int b = a + (a == 0 ? DMAW_MGF : DMAW_MGL) < k ? a + (a == 0 ? DMAW_MGF : DMAW_MGL) : k, n = b - a;
        int jj = -1, nt = 0, fr = 0;
        for (; qe < ne && eqi[qe] < b; qe++) {
            const int j = eqi[qe]; if (j <= a) continue;
            if (j + 1 < k && s[j + 1] == s[j]) fr = 1;                   // (three in a row: frozen)
            else if (j >= 2 && s[j - 2] == s[j - 1]) fr = 1;
            else { const int I = (int8_t)(s[j] & 0xff), Q = (int8_t)(s[j] >> 8); if (abs(I) + abs(Q) >= 6) { jj = j; nt++; } else fr = 1; }
        }
        ga[ng] = a; gb[ng] = b; jd[ng] = -1;
        if (fr || nt > 1) { plo[ng] = 0; phi_[ng] = P; M->frozen += fr; }           // (nothing told)
        else if (nt == 1) { const int p = jj - a; plo[ng] = (p - 1) * d; phi_[ng] = p * d; jd[ng] = jj; }
        else { plo[ng] = (n - 1) * d; phi_[ng] = P; if (plo[ng] > P) plo[ng] = P; }
        a = b;
    }
    // (the long spacing before group g: 34 cycles; in mode 43 the block's first four are 48 (the radio's chain-B probes:
    // 92 % of the frames of s1's matched recording fit that best))
    const int probes = h->mode == 43;
#define MT_S(g_) (probes && (g_) <= 4 ? 48.0 : 34.0)
    // (the phase at a group's last read from its first's: down d a read, up P at the read read twice)
#define MT_END(g, lo_, hi_, el_, eh_) do { const double q_ = (gb[g] - ga[g] - 1) * d + (jd[g] >= 0 ? -P : 0.0); el_ = (lo_) - q_; eh_ = (hi_) - q_; \
        if (el_ < 0) el_ = 0;                                                                                                  \
        if (eh_ > P) eh_ = P;                                                                                                  \
        if (el_ > eh_) { el_ = 0; eh_ = P; } } while (0)
    // (pass 1, forward over this frame's groups: the phase carried across each long spacing at 34 cycles (F), where that
    // gives one count (1 or 2) and agrees with the group's own; else the group's own and the count left open (Nf 0))
    double Fl[NG], Fh[NG], Sl[NG], Sh[NG]; int8_t Nf[NG];
    for (int g = 0; g < ng; g++) {
        Fl[g] = plo[g]; Fh[g] = phi_[g]; Nf[g] = 0;
        if (g == 0) continue;
        double el, eh; MT_END(g - 1, Fl[g - 1], Fh[g - 1], el, eh);
        const int n1 = (int)ceil((el + MT_S(g) - Fh[g]) / P - 1e-9), n2 = (int)floor((eh + MT_S(g) - Fl[g]) / P + 1e-9);
        if (n1 == n2 && n1 >= 1 && n1 <= 2) {
            const double a_ = el + MT_S(g) - n1 * P, b_ = eh + MT_S(g) - n1 * P;
            const double l2 = a_ > Fl[g] ? a_ : Fl[g], h2 = b_ < Fh[g] ? b_ : Fh[g];
            if (l2 <= h2) { Fl[g] = l2; Fh[g] = h2; Nf[g] = (int8_t)n1; }
        }
        if (!Nf[g] && jd[g] >= 0 && eh - el < 2.0 * d) {
            // (a read equal to the one before by chance, not read twice (two like 8-bit samples in a row: ~0.15 % of the
            // reads, a tenth of the real ones): the phase carried, where it is sure, against the group as one with none)
            const double ol = (gb[g] - ga[g] - 1) * d < P ? (gb[g] - ga[g] - 1) * d : P, oh = P;
            const int m1 = (int)ceil((el + MT_S(g) - oh) / P - 1e-9), m2 = (int)floor((eh + MT_S(g) - ol) / P + 1e-9);
            if (m1 == m2 && m1 >= 1 && m1 <= 3) {
                const double a_ = el + MT_S(g) - m1 * P, b_ = eh + MT_S(g) - m1 * P;
                const double l2 = a_ > ol ? a_ : ol, h2 = b_ < oh ? b_ : oh;
                if (l2 <= h2) { jd[g] = -1; plo[g] = ol; phi_[g] = oh; Fl[g] = l2; Fh[g] = h2; Nf[g] = (int8_t)m1; M->chance++; }
            }
        }
    }
    // (pass 2, backward: what the later groups tell, carried back across the spacings of a known count (S))
    Sl[ng - 1] = Fl[ng - 1]; Sh[ng - 1] = Fh[ng - 1];
    for (int g = ng - 2; g >= 0; g--) {
        Sl[g] = Fl[g]; Sh[g] = Fh[g];
        // (the count across the spacing: pass 1's, or where that was open the one count that the later phase and this
        // group's own agree on)
        const double q_ = (gb[g] - ga[g] - 1) * d + (jd[g] >= 0 ? -P : 0.0);
        int Nb = Nf[g + 1], nc = 0; double bl = 0, bh = 0;
        for (int c = Nb ? Nb : 1; c <= (Nb ? Nb : 3); c++) {
            const double a_ = Sl[g + 1] - MT_S(g + 1) + c * P + q_, b_ = Sh[g + 1] - MT_S(g + 1) + c * P + q_;
            const double l2 = a_ > Fl[g] ? a_ : Fl[g], h2 = b_ < Fh[g] ? b_ : Fh[g];
            if (l2 <= h2) { nc++; bl = l2; bh = h2; if (!Nf[g + 1]) Nb = c; }
        }
        if (nc == 0 && jd[g] >= 0 && Sh[g + 1] - Sl[g + 1] < 2.0 * d) {      // (the read twice by chance only: as above, from the later side)
            const double ol = (gb[g] - ga[g] - 1) * d < P ? (gb[g] - ga[g] - 1) * d : P, oh = P, q0 = (gb[g] - ga[g] - 1) * d;
            for (int c = Nf[g + 1] ? Nf[g + 1] : 1; c <= (Nf[g + 1] ? Nf[g + 1] : 3); c++) {
                const double a_ = Sl[g + 1] - MT_S(g + 1) + c * P + q0, b_ = Sh[g + 1] - MT_S(g + 1) + c * P + q0;
                const double l2 = a_ > ol ? a_ : ol, h2 = b_ < oh ? b_ : oh;
                if (l2 <= h2) { nc++; bl = l2; bh = h2; Nb = c; }
            }
            if (nc == 1) { jd[g] = -1; plo[g] = ol; phi_[g] = oh; M->chance++; }
        }
        if (nc == 1) { Sl[g] = bl; Sh[g] = bh; if (!Nf[g + 1]) Nf[g + 1] = (int8_t)Nb; }
    }
    {   static int dfr = -2; if (dfr == -2) dfr = getenv("ARDSP_DMAW_MTF") ? atoi(getenv("ARDSP_DMAW_MTF")) : -1;
        if (dfr >= 0 && M->frames - 1 == (uint64_t)dfr)
            for (int g = (getenv("ARDSP_DMAW_MTG") ? atoi(getenv("ARDSP_DMAW_MTG")) : 0); g < ng && g < (getenv("ARDSP_DMAW_MTG") ? atoi(getenv("ARDSP_DMAW_MTG")) : 0) + 10; g++) fprintf(stderr, "mt g %d reads %d..%d dup %d obs [%.2f %.2f] F [%.2f %.2f] Nf %d S [%.2f %.2f]\n", g, ga[g], gb[g], jd[g], plo[g], phi_[g], Fl[g], Fh[g], Nf[g], Sl[g], Sh[g]); }
    // (the records: per group the native samples from the read before (the block change: 96 or 104 .. 114 cycles; a long
    // spacing: the count of pass 1, or where that was open the least count for a spacing of 34 .. 50 cycles), then one a read)
    int64_t nat = M->nat; double ulo = M->ulo, uhi = M->uhi; int nr = 0;
    for (int g = 0; g < ng; g++) {
        const double lo = Sl[g], hi = Sh[g]; int N;
        if (g == 0) {
            if (!M->have) N = 0;
            else {
                M->bc++; N = 0; int nc = 0; double bd = 1e9;
                for (int c = 2; c <= 7; c++) {                              // (the gap's range for count c: c P - u_before + u_after)
                    const double gl = c * P - uhi + lo, gh = c * P - ulo + hi;
                    const int ok = (gl <= 97.0 && gh >= 95.0) || (gl <= 115.0 && gh >= 103.0);
                    if (!ok) continue;
                    nc++; const double gm = 0.5 * (gl + gh), dd = fabs(gm - 96.0) < fabs(gm - 109.0) ? fabs(gm - 96.0) : fabs(gm - 109.0);
                    if (dd < bd) { bd = dd; N = c; }
                }
                if (nc != 1) M->bcx++;
                if (!nc) N = (int)lrint((0.5 * (ulo + uhi) + 104.0 - 0.5 * (lo + hi)) / P);
            }
        } else if (Nf[g]) N = Nf[g];
        else {
            M->contra++;
            N = (int)lrint((0.5 * (ulo + uhi) + MT_S(g) - 0.5 * (lo + hi)) / P); if (N < 1) N = 1; if (N > 3) N = 3;
        }
        M->groups++; M->dupg += jd[g] >= 0; M->open_n += hi - lo > d;
        // (the group's reads: the first N after the read before, then one each; the one read twice (jd) left out; where the
        // group told nothing (frozen) and the phase is known, the read twice where the phase says)
        int dj = jd[g];
        if (dj < 0 && plo[g] == 0 && phi_[g] == P && hi - lo < d) {
            const int p = (int)ceil(0.5 * (lo + hi) / d);                // (u - (p - 1) d < d: the p-th read after the first)
            if (p >= 1 && ga[g] + p < gb[g]) dj = ga[g] + p;
        }
        {   // (the group's records: its reads less dj, the first N natives after the record before, the others 1)
            const int r0 = nr; const float u0 = (float)(0.5 * (lo + hi)), fd = (float)d, fP = (float)P;
            const int ja = ga[g], jb = gb[g], jm = dj >= 0 ? dj : jb, n1 = jm - ja, n2 = dj >= 0 ? jb - dj - 1 : 0;
            memcpy(xo + nr, s + ja, 2 * (size_t)n1); memcpy(xo + nr + n1, s + jm + 1, 2 * (size_t)n2);
            memset(o->gap + nr, 0, (size_t)(n1 + n2)); memset(o->conf + nr, 255, (size_t)(n1 + n2));
            for (int i = 0; i < n1; i++) { dmaw_mrq[nr + i] = (int16_t)(ja + i); dmaw_mru[nr + i] = u0 - (float)i * fd; }
            for (int i = 0; i < n2; i++) { dmaw_mrq[nr + n1 + i] = (int16_t)(jm + 1 + i); dmaw_mru[nr + n1 + i] = u0 + fP - (float)(n1 + 1 + i) * fd; }
            nr += n1 + n2;
            if (dj >= 0) M->twice++;
            if (nr > r0) {
                if (!M->have && r0 == 0) { o->nat0 = nat; o->conf[0] = 0; }
                else { nat += N; if (r0 == 0) o->nat0 = nat; o->gap[r0] = (uint8_t)(N - 1 < 0 ? 0 : N - 1); }
                nat += nr - r0 - 1;
            }
        }
        // (the phase at the group's last read)
        {   const double q_ = (gb[g] - ga[g] - 1) * d + (dj >= 0 ? -P : 0.0); ulo = lo - q_; uhi = hi - q_;
            if (ulo < 0) ulo = 0;
            if (uhi > P) uhi = P;
            if (ulo > uhi) { ulo = 0; uhi = P; } }
        M->have = 1;
    }
    M->nat = nat; M->ulo = ulo; M->uhi = uhi;
    o->n = nr;
    {   static int dbg = -1; if (dbg < 0) dbg = getenv("ARDSP_DMAW_MTDBG") ? atoi(getenv("ARDSP_DMAW_MTDBG")) : 0;
        if (dbg > 0 && M->frames % (uint64_t)dbg == 0)
            fprintf(stderr, "dmaw mt: frames %llu restarts %llu groups %llu with a read twice %.1f %% open %.2f %% counts open %.3f %% block changes %llu open %llu frozen %llu\n",
                    (unsigned long long)M->frames, (unsigned long long)M->restarts, (unsigned long long)M->groups, 100.0 * M->dupg / (M->groups ? M->groups : 1),
                    100.0 * M->open_n / (M->groups ? M->groups : 1), 100.0 * M->contra / (M->groups ? M->groups : 1), (unsigned long long)M->bc, (unsigned long long)M->bcx, (unsigned long long)M->frozen); }
    return nr;
#undef MT_END
#undef MT_S
}
// ---- the handshake grid's timeline (STREAM mode 55, radio image g1: sessions/2026-12-05/grid) at the matched rate.
// Two DMA channels read the tap in strict turns of four, exactly 24 cycles a read (div2 NOTES 5), in A and B units
// alike; the frame parse put each unit's reads in time order. The tap's native period P is a little longer (24.3457
// cycles at 0x4162018f), so a read's phase u in its native sample (cycles from its start) goes down by d = P - 24 a read
// and, where u < d, the next read falls in the same native sample: read twice, exact equal values (1.4 % of the reads,
// every 70 or 71). Each unit's phase comes from where its equal pairs fall: pair j says u at the unit's first read lies
// in [-24 j, -24 j + d) mod P; the point most pairs agree on is the phase (a pair equal by chance, ~0.15 % of reads,
// falls elsewhere), to a small fraction of d. Then read by read: a read twice is left out (the same native sample),
// everything else is the next native sample. The phase carried across a unit change gives the native samples there: the
// change adds 0 .. 16 cycles (the channels' LLI fetch, measured in steps of 2 / 4) and the radio's CPU reads of the tap
// (its stamp, its probes) take one 24-cycle slot each: the count is the one whose extra time is nearest such a sum. A
// pair that should be there and is not (a CPU read inside the unit) starts the phase afresh there, its extra slots
// counted the same way. No search, no beam: the cost of a B unit is an A unit's.
typedef struct {
    int have; uint32_t next; int64_t nat; double ulo, uhi;           // the last read: its native index, its phase interval
    uint64_t frames, units, restarts, fits, nofit, refit, chance, twice, xsum[24], xbad, xopen;
} dmaw_gt_t;
static dmaw_gt_t dmaw_G;
enum { DMAW_GW = 320 };   // (the reads a phase is fitted on: ~8 pairs; a CPU read inside a unit splits its lattice)
static int dmaw_gdbg(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW_GDBG") ? atoi(getenv("ARDSP_DMAW_GDBG")) : 0; return v; }
// (the phase at read a of s[a .. b) from its equal pairs: 1 and [*lo, *hi] (cycles), or 0 (fewer than two agree))
// (one-channel grid, modes 57 / 59: bursts of dmaw_ggb reads, 48 cycles between them, counted from the unit's read dmaw_gu0;
// 0: none)
static int dmaw_ggb, dmaw_gu0;
static inline int dmaw_gtq(int a, int j) { return dmaw_ggb ? (j - dmaw_gu0) / dmaw_ggb - (a - dmaw_gu0) / dmaw_ggb : 0; }   // (burst gaps from read a to read j)
static int dmaw_gfit(const uint16_t *s, int a, int b, double P, double d, double *lo, double *hi) {
    enum { NE = 64 }; double c[NE]; int m = 0;
    for (int j = a; j + 1 < b && m < NE; j++) {
        if (s[j + 1] != s[j]) continue;
        if (dmaw_ggb && (j + 1 - dmaw_gu0) % dmaw_ggb == 0) continue;  // (a burst gap between: never the same native sample)
        if ((j + 2 < b && s[j + 2] == s[j]) || (j > a && s[j - 1] == s[j])) continue;   // (frozen: says nothing)
        const int I = (int8_t)(s[j] & 0xff), Q = (int8_t)(s[j] >> 8); if (abs(I) + abs(Q) < 6) continue;
        double x = fmod(-24.0 * (double)(j - a + dmaw_gtq(a, j)), P); if (x < 0) x += P;
        c[m++] = x;
    }
    if (m < 2) return 0;
    int best = 0; double bl = 0, bh = 0;
    for (int i = 0; i < m; i++) {                                     // (each pair's arc start as the candidate's low end)
        int n = 0; double l = c[i], h = c[i] + d;
        for (int q = 0; q < m; q++) {
            double x = c[q] - c[i]; if (x < 0) x += P; if (x >= P - d) x -= P;   // (arc q's start relative to i's, in (-d, P - d))
            if (x < d && x > -d) { n++; if (c[i] + x > l) l = c[i] + x; if (c[i] + x + d < h) h = c[i] + x + d; }
        }
        if (n > best && l < h) { best = n; bl = l; bh = h; }
    }
    if (best < 2) return 0;
    *lo = bl >= P ? bl - P : bl; *hi = *lo + (bh - bl);
    return 1;
}
static int dmaw_grec(const ardsp_dmahdr_t *h, const uint16_t *s, dtl4_out_t *o, uint16_t *xo, int xcap, int fresh) {
    dmaw_gt_t *G = &dmaw_G;
    const double P = dmaw_tnd, d = P - 24.0;
    const int k = (int)h->k;
    if (fresh) G->have = 0;
    o->n = 0; o->xp = xo; o->src0 = h->first; o->nat0 = 0;
    if (k < 16 || k > 4096 || xcap < k || h->nu != 2 || d <= 0.05) return 0;
    G->frames++;
    if (!(G->have && h->first == G->next)) { G->restarts++; G->have = 0; }
    G->next = h->first + (uint32_t)k;
    int64_t nat = G->nat; double ulo = G->ulo, uhi = G->uhi; int nr = 0, have = G->have;
    // (the segments: each unit, and in it the radio's LLI blocks (image g6: ARDSP_DMAW_GBLK reads a channel, 168; 0 none):
    // a block change, channel 0's at read 2 B k of the unit (in time order) and channel 1's 4 reads later, may add 0 - 12
    // cycles and a CPU slot; a segment starts at channel 1's first read of the block)
    static int gblk0 = -1; if (gblk0 < 0) gblk0 = getenv("ARDSP_DMAW_GBLK") ? atoi(getenv("ARDSP_DMAW_GBLK")) : 168;
    const int GB = h->mode == 59 ? 8 : h->mode == 57 ? 16 : 0, gblk = GB ? 0 : gblk0;   // (one channel: a unit is one block)
    int xs = 0;                                                        // (native samples a burst gap skipped, for the next record)
    dmaw_ggb = GB;
    for (int u = 0; u < 2; u++) {
      const int ua0 = u ? h->u0n : 0, ub0 = u ? k : h->u0n;
      dmaw_gu0 = ua0;
      if (ub0 - ua0 < 8) continue;
      G->units++;
      for (int a = ua0, b; a < ub0; a = b) {
        b = gblk > 0 ? ua0 + (2 * gblk) * ((a - ua0) / (2 * gblk) + 1) + 4 : ub0;
        if (b > ub0 - 8) b = ub0;
        double flo, fhi; const int fit = dmaw_gfit(s, a, b - a > DMAW_GW ? a + DMAW_GW : b, P, d, &flo, &fhi);
        if (fit) G->fits++; else G->nofit++;
        // (the native samples from the last read to read a: the extra time's (0 - 12 cycles, CPU slots of 24), from the
        // phases either side; 0: read a is the last one's native sample again)
        int N = 1;
        if (have) {
            if (fit && uhi - ulo < 0.3 && fhi - flo < 0.3) {
                const double ub = 0.5 * (ulo + uhi), ua = 0.5 * (flo + fhi);
                double bd = 1e9; int bn = -1, bx = 0;
                for (int n = 0; n <= 6; n++) {                         // (extra = n P + ua - ub - 24: nearest 24 m + 4 i, i 0 .. 3)
                    const double x = n * P + ua - ub - 24.0; if (x < -1.0 || x > 120.0) continue;
                    const int m = (int)floor((x + 1.0) / 24.0); const double r = x - 24.0 * m, ri = r - 4.0 * lrint(r / 4.0);
                    if (r > 17.0) continue;
                    if (fabs(ri) < bd) { bd = fabs(ri); bn = n; bx = (int)lrint(x); }
                }
                if (dmaw_gdbg() < 0) fprintf(stderr, "gseg: f %llu a %d N %d bd %.3f x %d\n", (unsigned long long)G->frames, a, bn, bd, bx);
                if (bn >= 0) { N = bn; if (bx >= 0) G->xsum[bx / 4 < 24 ? bx / 4 : 23]++; if (bd > 0.25) G->xbad++; }
                else { G->xopen++; N = (int)lrint((ub + 24.0 - ua) / P); if (N < 0) N = 0; }
            } else {                                                   // (a phase open: the least count, the change's 0 .. 16 cycles)
                G->xopen++;
                const double ub = 0.5 * (ulo + uhi), ua = fit ? 0.5 * (flo + fhi) : ub + 24.0 - P;
                N = (int)ceil((ub + 24.0 - ua) / P - 1e-9); if (N < 1) N = 1;
            }
        }
        if (fit) { ulo = flo; uhi = fhi; } else { ulo = 0; uhi = P; }
        if (have && N == 0) {                                          // (read a: the last read's native sample again)
            G->twice++; if (a + 1 >= b) continue;
            a++; ulo -= d; uhi -= d; if (ulo < 0) { ulo += P; uhi += P; } N = 1;
        }
        // (the unit's reads: a read twice left out; a pair missing where the phase is sure: the phase afresh from there.
        // The interval [ulo, uhi] is read j's phase, ulo in [0, P); "twice" where it is in [0, d) or [P, P + d))
        int first = 1;
        for (int j = a; j < b; j++) {
            if (nr >= xcap) break;
            if (first) {
                if (!have) { o->nat0 = nat = 0; o->conf[nr] = 0; o->gap[nr] = 0; }
                else { nat += N; if (nr == 0) o->nat0 = nat; o->gap[nr] = (uint8_t)(N - 1 > 255 ? 255 : N - 1); o->conf[nr] = 255; }
                first = 0; have = 1;
            } else { nat += 1 + xs; o->gap[nr] = (uint8_t)xs; o->conf[nr] = 255; }
            xs = 0;
            xo[nr] = s[j]; dmaw_mrq[nr] = (int16_t)j; dmaw_mru[nr] = (float)(0.5 * (ulo + uhi)); nr++;
            if (j + 1 >= b) break;
            if (GB && (j + 1 - ua0) % GB == 0) {                      // (a burst gap: 48 cycles to read j + 1, one or two native samples on)
                const int n = (int)floor((0.5 * (ulo + uhi) + 48.0) / P);
                ulo += 48.0 - n * P; uhi += 48.0 - n * P; if (ulo < 0) ulo = 0;
                xs = n - 1; continue;
            }
            const int eq = s[j + 1] == s[j];
            int tw;                                                    // (read j + 1 the same native sample)
            const int contra = uhi < d ? !eq : (ulo >= d && uhi <= P && eq);   // (the phase sure and the pair says otherwise)
            if (contra && !(uhi < d)) G->chance++;
            if (contra) {                                              // (a CPU read took a slot before here, or a pair equal by chance: the phase afresh)
                G->refit++; tw = 0;
                double l2, h2;
                const int f2 = dmaw_gfit(s, j + 1, b - j - 1 > DMAW_GW ? j + 1 + DMAW_GW : b, P, d, &l2, &h2);   // (read j + 1's phase)
                if (uhi < d) {                                         // (a pair missing where the phase was sure: slots taken, counted from the phases)
                    if (f2) {
                        const double ub = 0.5 * (ulo + uhi), ua = 0.5 * (l2 + h2); double bd = 1e9; int bn = 1;
                        for (int n = 1; n <= 6; n++) { const double x = n * P + ua - ub - 24.0; if (x < -1.0) continue; const double r = x - 24.0 * floor((x + 1.0) / 24.0); if (fabs(r) < bd) { bd = fabs(r); bn = n; } }
                        nat += bn - 1; ulo = l2 + d; uhi = h2 + d;     // (read j + 1's phase less the step below)
                    } else { ulo = d; uhi = P + d; }
                } else if (f2 && l2 >= 24.0 - 0.05) {                  // (equal where the phase said not, and read twice by the new phase: it was wrong)
                    tw = 1; ulo = l2 - 24.0; uhi = h2 - 24.0; if (ulo < 0) ulo = 0;
                } else if (f2) { ulo = l2 + d; uhi = h2 + d; }         // (equal by chance)
                else { ulo = d; uhi = P + d; }
            } else if (uhi < d) tw = 1;                                // (sure: read twice)
            else if (ulo >= d && uhi <= P) tw = 0;                     // (sure: the next native sample)
            else if (eq) {                                             // (open: the pair tells)
                tw = 1;
                if (uhi > P) { ulo = 0; uhi = uhi - P < d ? uhi - P : d; } else uhi = d;
            } else { tw = 0; if (ulo < d) ulo = d; if (uhi > P) uhi = P; }
            if (tw) {                                                  // (read j + 1 left out; its phase u + 24, then the next read's)
                j++; G->twice++; ulo += 24.0; uhi += 24.0;
                if (j + 1 >= b) break;                                 // (the unit's last read was the one left out: its phase)
                if (GB && (j + 1 - ua0) % GB == 0) {                  // (a burst gap after it)
                    const int n = (int)floor((0.5 * (ulo + uhi) + 48.0) / P);
                    ulo += 48.0 - n * P; uhi += 48.0 - n * P; if (ulo < 0) ulo = 0;
                    xs = n - 1; continue;
                }
                ulo -= d; uhi -= d;
            } else { ulo -= d; uhi -= d; }
            if (ulo < 0) { ulo += P; uhi += P; }
        }
        // (the phase at the segment's last read: as the loop left it, before its step)
      }
    }
    G->have = have; G->nat = nat; G->ulo = ulo; G->uhi = uhi;
    o->n = nr;
    {   // (ARDSP_DMAW_GTRUTH=1, synthetic recordings (grid/py/synth.py): each sample is 40503 x its native index (16 bits):
        // the native steps checked against it)
        static int tv = -1; static uint16_t last; static int have_last; static uint64_t ok_, bad_, n_;
        if (tv < 0) tv = getenv("ARDSP_DMAW_GTRUTH") ? atoi(getenv("ARDSP_DMAW_GTRUTH")) : 0;
        if (tv) {
            if (fresh || (nr && o->conf[0] == 0)) have_last = 0;
            for (int i = 0; i < nr; i++) {
                const uint16_t tn = (uint16_t)(xo[i] * 30599u);   // (40503^-1 mod 65536 = 30599)
                if (have_last && o->conf[i]) { const int want = (uint16_t)(tn - last), got = (int)o->gap[i] + 1; if (want == got) ok_++; else { bad_++; if (bad_ <= 20) fprintf(stderr, "gtruth: frame %llu rec %d (src %d): step %d, timeline %d\n", (unsigned long long)G->frames, i, dmaw_mrq[i], want, got); } }
                last = tn; have_last = 1; n_++;
            }
            if (G->frames % 1000 == 0) fprintf(stderr, "gtruth: %llu records, steps right %llu wrong %llu\n", (unsigned long long)n_, (unsigned long long)ok_, (unsigned long long)bad_);
        }
    }
    if (dmaw_gdbg() > 0 && G->frames % (uint64_t)dmaw_gdbg() == 0) {
        fprintf(stderr, "dmaw grid: frames %llu restarts %llu units %llu fit %llu none %llu refits %llu twice %llu chance %llu; change counts open %llu off-grid %llu; extra (4-cycle bins)",
                (unsigned long long)G->frames, (unsigned long long)G->restarts, (unsigned long long)G->units, (unsigned long long)G->fits, (unsigned long long)G->nofit,
                (unsigned long long)G->refit, (unsigned long long)G->twice, (unsigned long long)G->chance, (unsigned long long)G->xopen, (unsigned long long)G->xbad);
        for (int i = 0; i < 24; i++) if (G->xsum[i]) fprintf(stderr, " %d:%llu", 4 * i, (unsigned long long)G->xsum[i]);
        fprintf(stderr, "\n");
    }
    return nr;
}
// ---- the one-channel grid (STREAM modes 57 / 59, radio image g7: sessions/2026-12-05/grid tools/p_g7.py): one DMA
// channel on the handshake reads a unit in bursts of B reads (57: 16, 59: 8), 24 cycles a read, 48 between bursts; a unit
// is one LLI block, its change adds ~52 cycles more (ARDSP_DMAW_G1E; default the measured mean). Read j of a unit is at 24 (j + j / B) cycles;
// each read's native sample is the one its time falls in, the phase carried from frame to frame (a fresh stream: mid
// sample). At code 3 / 0x10000000 the native period is exactly 24 cycles: one native sample a read, one left out a burst,
// the unit change's own. No search: a B unit costs an A unit.
static struct { int have, lastb; uint32_t next; double t; int64_t nat; uint64_t frames, restarts, units; } dmaw_G1;
static int dmaw_g1rec(const ardsp_dmahdr_t *h, const uint16_t *s, dtl4_out_t *o, uint16_t *xo, int xcap, int fresh) {
    const double P = dmaw_tnd; const int k = (int)h->k, B = h->mode == 59 ? 8 : 16;
    // (the unit change's extra cycles over the burst gap, means measured on the box (grid s7, counter, mode 59): after an
    // A unit 98.0 cycles from its last read, after a B unit 102.7, with the burst gaps' 48.005 / 48.007 folded in; mode 57
    // (MSIZE 16) 105.4 on average)
    static double ex1 = -1; if (ex1 < 0) ex1 = getenv("ARDSP_DMAW_G1E") ? atof(getenv("ARDSP_DMAW_G1E")) : 0.0;
    o->n = 0; o->xp = xo; o->src0 = h->first; o->nat0 = 0;
    if (fresh) dmaw_G1.have = 0;
    if (k < 16 || k > 4096 || xcap < k || h->nu != 2 || !(P > 15.0 && P < 40.0)) return 0;
    dmaw_G1.frames++;
    if (!(dmaw_G1.have && h->first == dmaw_G1.next)) { dmaw_G1.restarts++; dmaw_G1.have = 0; }
    dmaw_G1.next = h->first + (uint32_t)k;
    int have = dmaw_G1.have, nr = 0; double t = dmaw_G1.t; int64_t nat = dmaw_G1.nat;
    for (int u = 0; u < 2; u++) {
        const int a = u ? h->u0n : 0, b = u ? k : h->u0n;
        if (b <= a) continue;
        dmaw_G1.units++;
        const double ex = ex1 > 0 ? ex1 : h->mode == 59 ? (dmaw_G1.lastb ? 55.6 : 51.2) : 58.0;
        const double t0 = have ? t + 48.0 + ex : 0.5 * P;              // (read a's time; a fresh stream: mid native sample)
        dmaw_G1.lastb = h->ub[u];
        for (int j = a; j < b && nr < xcap; j++) {
            const int q = j - a; const double tj = t0 + 24.0 * (double)(q + q / B);
            const int64_t nj = (int64_t)floor(tj / P);
            t = tj;
            if (!have) { o->nat0 = nj; o->conf[nr] = 0; o->gap[nr] = 0; have = 1; }
            else {
                const int64_t st = nj - nat;
                if (st < 1) continue;                                  // (the same native sample again: P > 24)
                if (nr == 0) o->nat0 = nj;
                o->gap[nr] = (uint8_t)(st - 1 > 255 ? 255 : st - 1); o->conf[nr] = 255;
            }
            nat = nj; xo[nr] = s[j]; dmaw_mrq[nr] = (int16_t)j; dmaw_mru[nr] = (float)(tj - P * (double)nj); nr++;
        }
    }
    if (t > 1e12) { const double w = P * floor(t / P); t -= w; nat -= (int64_t)lrint(w / P); }   // (kept small; never reached in practice)
    dmaw_G1.have = have; dmaw_G1.t = t; dmaw_G1.nat = nat;
    o->n = nr;
    return nr;
}
// (the two-call form: the evidence made in another thread, in frame order)
// ---- the one-channel grid at code 4's own rate (STREAM mode 57 / 59 with BB+0x20c left at its default: native samples
// of 125/7 cycles, 22.4 MS/s; gridw, 2026-12-05, sessions/2026-12-05/gridw py/vit4.py, marg.py). The radio's read clock
// and the native sample clock are locked: read j of a unit is at 24 (j + j / B) cycles from the unit's first read
// (bursts of B = 8 / 16 reads, one 24-cycle slot between bursts), so on a phase v (1/7 cycle, mod 125) every read's
// native sample is floor((v + 168 m) / 125), m its slot. The radio moves that phase only (a) at a burst gap inside a
// unit, by 2 - 8 cycles (+14 c, c = 1 .. 4: the radio CPU's service, A ~read 128, B ~512 - 900; ~0.4 / ~1 a unit) and
// (b) at a unit change, 96 + 2 c cycles from the last read (c = 0 in 97 % (A) / 87 % (B); else up to ~150 cycles).
// Here: per segment of G4_SEG reads (bursts aligned) the evidence's cost (dtl4_evidence: 2 / 3 native samples against
// 1 a step) for each of the 125 phases, from per-residue sums (O(1) a read, O(125) a segment); a Viterbi over the
// frame's segments, phase kept but for (a) at LAM and (b) at MU (c from the phase step: 14 c = dv mod 125); the frame's
// best path, its end carried as the next frame's start. That (dmaw_g4an) runs in the reader thread with the evidence
// (ardsp_dma_evidence: its result in the frame's ardsp_dmaev_t), so a plan that falls behind does not break it; the plan
// (dmaw_g4out) only writes the records from it: one native sample a read (P < 24), conf 255, no search, so a B unit
// costs an A unit. ARDSP_DMAW_G4=0: off (mode 57 / 59 at code 4 then fall to the dtl4 search, as before);
// ARDSP_DMAW_G4LAM / G4MU: the costs (evidence units, Q4^2 / 32); ARDSP_DMAW_G4DBG=N: stats every N frames (< 0: each
// unit change and jump).
enum { G4_SEG = 256, G4_NV = 125, G4_MAXS = 4096 / 16 + 8, G4_K = 4, G4_CN = 8, G4_CX = 100, G4_CI = 5 };   // (G4_CI: the forward's in-unit step is written out for 5)
typedef struct {                                       // (one frame's timeline, dmaw_g4an -> dmaw_g4out)
    int ok, cont, k, u0n; uint32_t first;              // (cont: on from the frame before, without a gap)
    int v0;                                            // (the frame's first unit's phase at its first read, its own jumps not yet in)
    int16_t uc[2];                                     // (unit u's change from the unit before: 14 c bins more than 96 cycles)
    int16_t nj[2], jq[2][G4_MAXS + 2], jd[2][G4_MAXS + 2];   // (unit u's jumps: at its read jq, jd bins)
} dmaw_g4r_t;
typedef struct {
    int have, lastm, vl; uint32_t next;                // (the last unit's phase (its reference) and last slot; the next frame's first read)
    uint64_t frames, restarts, units, ijump[G4_CI + 1], ujump, uc[8], ucneg, noev;
    int32_t D[G4_NV], Dn[G4_NV], H[G4_MAXS][2 * G4_NV + 2]; uint8_t bp[G4_MAXS][G4_NV]; int16_t sa[G4_MAXS], sd[G4_MAXS]; uint8_t su[G4_MAXS], sv[G4_MAXS];   // (H: D before an in-unit segment, for the way back)
    int16_t sc[G4_MAXS], jp[G4_MAXS], ja[G4_MAXS]; int8_t jj[G4_MAXS];
} dmaw_g4a_t;   // (H[i]: the costs after segment i, doubled: H[i][v + 125] = H[i][v])
struct ardsp_dmaev { int have; dtl4_evf_t f; int g4; dmaw_g4r_t r4; };
ardsp_dmaev_t *ardsp_dmaev_new(void) { return calloc(1, sizeof(ardsp_dmaev_t)); }
void ardsp_dmaev_free(ardsp_dmaev_t *e) { free(e); }
static dtl_in_t dmaw_in(const ardsp_dmahdr_t *h, const uint16_t *s) {
    dtl_in_t in = {.first = h->first, .k = h->k, .s = s, .level = h->level, .chain = h->chain, .flags = h->flags, .st_idx = h->st_idx,
                   .st_e90 = h->st_e90, .mode = h->mode, .guard = h->guard, .mcycle = h->mcycle, .items = h->items,
                   .nu = h->nu, .u0n = h->u0n, .probes = h->nu && (h->a_level || h->b_level), .ub = {h->ub[0], h->ub[1]},
                   .nst = h->nst, .sg = &h->sg, .nx_ok = h->nx_ok, .nx_b = h->nx_b, .nx_j = h->nx_j, .nx_mc = h->nx_mc};
    for (int i = 0; i < h->nst && i < DTL_NST; i++) { in.st_j[i] = h->st_j[i]; in.st_mc[i] = h->st_mc[i]; }
    return in;
}
static int dmaw_g4_on(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW_G4") ? atoi(getenv("ARDSP_DMAW_G4")) != 0 : 1; return v; }
static int dmaw_g4_frame(const ardsp_dmahdr_t *h) { return (h->mode == 57 || h->mode == 59) && h->nu == 2 && h->k >= 16 && h->k <= 4096 && dmaw_g4_on(); }
static dmaw_g4a_t *dmaw_G4r;                          // (the reader's; the plan's own when a frame comes without, dmaw_g4rec)
static void dmaw_g4an(dmaw_g4a_t *G, const ardsp_dmahdr_t *h, const int8_t *dc, const int8_t *dc3, dmaw_g4r_t *R);
int ardsp_dma_evidence(const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *e) {
    static dtl4_ev_t *ev;
    e->have = 0; e->g4 = 0;
    if (!dmaw_on() || dmaw_mt || getenv("ARDSP_DMAW_TRUTH") || (h->flags & 4) || h->k < 32 || h->k > 4096 || dma_frame_narrow(h, s)) return 0;   // (the matched rate: its timeline needs none)
    if (!ev) { ev = dtl4_ev_new(); if (ev) dtl4_ev_angles(ev, 0); }   // (the wide stage's search has dtl4_angles(t, 0): no rotations)
    if (!ev) return 0;
    const dtl_in_t in = dmaw_in(h, s);
    dtl4_evidence(ev, &in, &e->f); e->have = 1;
    if (dmaw_g4_frame(h)) {                                            // (the code-4 grid: its timeline here too, the plan only writes it out)
        if (!dmaw_G4r) dmaw_G4r = calloc(1, sizeof *dmaw_G4r);
        if (dmaw_G4r) { const int ok = e->f.k == h->k; dmaw_g4an(dmaw_G4r, h, ok ? e->f.dc + DTL4_HB : NULL, ok ? e->f.dc3 + DTL4_HB : NULL, &e->r4); e->g4 = e->r4.ok; }
    }
    return 1;
}
static int g4_lam = -1, g4_mu, g4_dbg, g4_seg, g4_segb, g4_jmax, g4_cin, g4_vec = 1, g4_sum = 1, g4_sc[8]; static uint8_t g4_rt[2][4097], g4_gt[2][4097];   // (step into read q of a unit: (168 m(q - 1)) mod 125; a burst gap before it)
static uint8_t g4_tbg[G4_NV][8], g4_tbr[G4_NV], g4_tbn[G4_NV]; static int8_t g4_c9[3 * G4_NV];   // (B 8: a burst from remainder r: its reads' gaps, the remainder after, native samples on)
static void dmaw_g4_init(void) {
    if (g4_lam >= 0) return;
    // (a unit change's extra at 1024 (was 256): fewer torn rows offline on every clip, B 18 -> 12, random A / B 26 -> 9 with
    // in-unit c to 8, gridw out/f *_mu1k*)
    g4_mu = getenv("ARDSP_DMAW_G4MU") ? atoi(getenv("ARDSP_DMAW_G4MU")) : 1024;
    g4_dbg = getenv("ARDSP_DMAW_G4DBG") ? atoi(getenv("ARDSP_DMAW_G4DBG")) : 0;
    g4_vec = getenv("ARDSP_DMAW_G4VEC") ? atoi(getenv("ARDSP_DMAW_G4VEC")) != 0 : 1;
    // (in-unit jumps c = 1 .. G4CIN, 14 c bins: up to 8 (16 cycles; AUTO's level reads stretch a burst gap by up to 24
    // cycles, gridw e4u; c 9 .. 12 would be 1 bin of phase from c - 9 and are left out)
    g4_cin = getenv("ARDSP_DMAW_G4CIN") ? atoi(getenv("ARDSP_DMAW_G4CIN")) : 8; if (g4_cin < 1 || g4_cin > 8) g4_cin = 8;
    g4_jmax = getenv("ARDSP_DMAW_G4JMAX") ? atoi(getenv("ARDSP_DMAW_G4JMAX")) : 8; if (g4_jmax < 1 || g4_jmax > 8) g4_jmax = 8;   // (a unit's own jump: up to 14 x 8 bins)
    // (segments: chain A's units 512 reads (its jumps ~0.6 a unit, most near read 128), B's 256 (~1 a unit, read 512 - 900:
    // two in one 512-read segment cost B 2x the torn rows offline, gridw out/f g4b_s512); ARDSP_DMAW_G4SEG / G4SEGB)
    g4_seg = getenv("ARDSP_DMAW_G4SEG") ? atoi(getenv("ARDSP_DMAW_G4SEG")) : 2 * G4_SEG; if (g4_seg < 16 || (g4_seg & 7)) g4_seg = 2 * G4_SEG;
    g4_segb = getenv("ARDSP_DMAW_G4SEGB") ? atoi(getenv("ARDSP_DMAW_G4SEGB")) : G4_SEG; if (g4_segb < 16 || (g4_segb & 7)) g4_segb = G4_SEG;
    for (int d = 0; d < 3 * G4_NV; d++) { int c = (9 * (d % G4_NV)) % G4_NV; if (c > G4_NV - 1 - G4_CN) c -= G4_NV; g4_c9[d] = (int8_t)c; }
    for (int t = 0; t < 2; t++) { const int B = t ? 16 : 8; for (int q = 1; q <= 4096; q++) { const int m = (q - 1) + (q - 1) / B; g4_rt[t][q] = (uint8_t)((168 * m) % 125); g4_gt[t][q] = q % B == 0; } }
    {   // (the sums' constants, from the table itself; ARDSP_DMAW_G4SUM=0: a read at a time, as before)
        g4_sum = getenv("ARDSP_DMAW_G4SUM") ? atoi(getenv("ARDSP_DMAW_G4SUM")) != 0 : 1;
        for (int j = 0; j < 8; j++) g4_sc[j] = (g4_rt[0][8 + j] - g4_rt[0][9] + G4_NV) % G4_NV;
        for (int b = 8; b + 8 <= 4096 && g4_sum; b += 8) {
            for (int j = 0; j < 8; j++) if ((g4_rt[0][b + j] - g4_rt[0][b + 1] + G4_NV) % G4_NV != g4_sc[j]) g4_sum = 0;
            for (int b2 = b + 8; b2 < b + 1000 && b2 + 8 <= 4096; b2 += 8) if (g4_rt[0][b2 + 1] == g4_rt[0][b + 1]) g4_sum = 0;
        }
        for (int j = 1; j < 8; j++) if ((g4_rt[0][j] - g4_rt[0][1] + G4_NV) % G4_NV != g4_sc[j]) g4_sum = 0;   // (a unit's first burst)
    }
    for (int r = 0; r < G4_NV; r++) {
        int x = r, n = 0;
        for (int i = 0; i < 8; i++) { x += i ? 168 : 336; const int a = x / G4_NV; x -= a * G4_NV; g4_tbg[r][i] = (uint8_t)(a - 1); n += a; }
        g4_tbr[r] = (uint8_t)x; g4_tbn[r] = (uint8_t)n;
    }
    __atomic_store_n(&g4_lam, getenv("ARDSP_DMAW_G4LAM") ? atoi(getenv("ARDSP_DMAW_G4LAM")) : 256, __ATOMIC_RELEASE);
}
#if defined(__aarch64__)
static inline uint64_t g4_tk(void) { uint64_t v; __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v)); return v; }   // (ARDSP_DMAW_G4PROF's parts: the generic timer, 24 MHz on the RK3568)
static double g4_tkus(void) { uint64_t f; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f)); return f ? 1e6 / (double)f : 0; }
#else
static inline uint64_t g4_tk(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec; }
static double g4_tkus(void) { return 1e-3; }
#endif
static uint64_t g4_pk[4];                                // (the forward's parts: sums, cost vector, in-unit step, unit change)
static double g4_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e6 + (double)t.tv_nsec * 1e-3; }
static void dmaw_g4an(dmaw_g4a_t *G, const ardsp_dmahdr_t *h, const int8_t *dc, const int8_t *dc3, dmaw_g4r_t *R) {
    dmaw_g4_init();
    static int prof = -1; static double pt[4]; static uint64_t pn; if (prof < 0) prof = getenv("ARDSP_DMAW_G4PROF") ? atoi(getenv("ARDSP_DMAW_G4PROF")) : 0;   // (ARDSP_DMAW_G4PROF=N: the parts' times every N frames, us a frame)
    double t0 = prof ? g4_now() : 0, t1 = 0, t2 = 0;
    const int lam = g4_lam, mu = g4_mu;
    const int k = (int)h->k, B = h->mode == 57 ? 16 : 8, tb = B == 16;
    R->ok = 0; R->k = k; R->u0n = h->u0n; R->first = h->first; R->nj[0] = R->nj[1] = 0; R->uc[0] = R->uc[1] = 0;
    if (!dmaw_g4_frame(h) || h->u0n < 0 || h->u0n > k) { G->have = 0; return; }
    G->frames++;
    const int cont = G->have && h->first == G->next;
    if (!cont) G->restarts++;
    G->next = h->first + (uint32_t)k;
    if (!dc) G->noev++;
    // ---- segments and their costs; the Viterbi forward
    int32_t *Dn = G->Dn; uint8_t (*bp)[G4_NV] = G->bp; int16_t *sa = G->sa, *sd = G->sd; uint8_t *su = G->su;
    int ns = 0, ua[2], un[2], sg[2];
    const int vprev = cont ? G->vl : -1;
    for (int u = 0; u < 2; u++) {
        const int a = u ? (int)h->u0n : 0, b = u ? k : (int)h->u0n, n = b - a; ua[u] = a; un[u] = n;
        const int seg = h->ub[u] && n <= 1008 ? g4_segb : g4_seg; sg[u] = seg;   // (n: a chain-B unit of 32-bit reads; by the tap swap (image g9) B's units are A's)
        if (n < 1) continue;
        for (int g0 = 0; g0 < n && ns < G4_MAXS; g0 += seg) {
            const int g1 = g0 + seg < n ? g0 + seg : n;
            int32_t S1[G4_NV], S3[G4_NV], C[G4_NV + 3], P1[G4_NV + 1], P3[G4_NV + 1];
            uint64_t k0 = prof ? g4_tk() : 0, k1 = 0, k2 = 0;
            memset(S1, 0, sizeof S1); memset(S3, 0, sizeof S3);
            if (dc && g4_sum && B == 8 && !(g0 & 7) && g1 - g0 <= 1000) {
                // (B 8, ARDSP_DMAW_G4SUM, the default: the same sums without a load, add and store a read. Read j of
                // burst t of a unit has the residue (12 t + 43 (j - 1)) mod 125, its first (over the gap) 12 t + 39: a
                // segment's bursts have different 12 t mod 125, so each burst's costs are put at u = its second read's
                // residue, one table a place in the burst, and the tables are added into the sums shifted by the
                // place's constant: 7 byte stores a burst and 8 short vector passes a segment)
                int8_t Tj[7][G4_NV + 3]; int16_t D3[G4_NV];
                memset(Tj, 0, sizeof Tj); memset(D3, 0, sizeof D3);
                const uint8_t *rt = g4_rt[0]; const int8_t *x = dc + a, *x3 = dc3 + a; int b0 = g0;
                for (; b0 + 8 <= g1; b0 += 8) {
                    const int u_ = rt[b0 + 1];
                    Tj[0][u_] = x[b0 + 1]; Tj[1][u_] = x[b0 + 2]; Tj[2][u_] = x[b0 + 3]; Tj[3][u_] = x[b0 + 4]; Tj[4][u_] = x[b0 + 5]; Tj[5][u_] = x[b0 + 6]; Tj[6][u_] = x[b0 + 7];
                    if (b0 > g0) D3[u_] = (int16_t)(x3[b0] - x[b0]);
                }
                for (int j = 0; j < 7; j++) {
                    const int c = g4_sc[j + 1]; const int8_t *restrict T_ = Tj[j];
                    for (int u_ = 0; u_ < G4_NV - c; u_++) S1[u_ + c] += T_[u_];
                    for (int u_ = G4_NV - c; u_ < G4_NV; u_++) S1[u_ + c - G4_NV] += T_[u_];
                }
                { const int c = g4_sc[0];
                  for (int u_ = 0; u_ < G4_NV - c; u_++) S3[u_ + c] += D3[u_];
                  for (int u_ = G4_NV - c; u_ < G4_NV; u_++) S3[u_ + c - G4_NV] += D3[u_]; }
                if (b0 < g1) { if (b0 > g0) S3[rt[b0]] += x3[b0] - x[b0]; for (int q = b0 + 1; q < g1; q++) S1[rt[q]] += x[q]; }   // (the unit's last, short burst)
            } else
            if (dc) for (int b0 = g0; b0 < g1; b0 += B) {               // (a burst: its first read's step over the gap, then B - 1 in it)
                if (b0 > g0) S3[g4_rt[tb][b0]] += dc3[a + b0] - dc[a + b0];
                const int e = b0 + B < g1 ? b0 + B : g1; const uint8_t *rt = g4_rt[tb]; const int8_t *x = dc + a;
                if (B == 8 && e == b0 + 8) {
                    // (B 8: the burst's 7 residues are r + 43 j, all different (and from the next burst's): loaded, added
                    // and stored as a group, so the in-order A55 does not wait on each sum's store before the next load)
                    const int r1 = rt[b0 + 1], r2 = rt[b0 + 2], r3 = rt[b0 + 3], r4 = rt[b0 + 4], r5 = rt[b0 + 5], r6 = rt[b0 + 6], r7 = rt[b0 + 7];
                    const int32_t s1 = S1[r1] + x[b0 + 1], s2 = S1[r2] + x[b0 + 2], s3 = S1[r3] + x[b0 + 3], s4 = S1[r4] + x[b0 + 4], s5 = S1[r5] + x[b0 + 5], s6 = S1[r6] + x[b0 + 6], s7 = S1[r7] + x[b0 + 7];
                    S1[r1] = s1; S1[r2] = s2; S1[r3] = s3; S1[r4] = s4; S1[r5] = s5; S1[r6] = s6; S1[r7] = s7;
                } else for (int q = b0 + 1; q < e; q++) S1[rt[q]] += x[q];
            }
            if (prof) k1 = g4_tk();
            P1[0] = P3[0] = 0;
            for (int i = 0; i < G4_NV; i++) { P1[i + 1] = P1[i] + S1[i]; P3[i + 1] = P3[i] + S3[i]; }
            // (in a burst 2 natives where (v + r) mod 125 >= 82, r in [82 - v, 125 - v); at a burst gap 3 where >= 39:
            // W1[l] the sum of S1 over [l, l + 43), W3 of S3 over [l, l + 86); C[v] = W1[(82 - v) mod 125] + W3[(39 - v) mod 125].
            // On u = -v mod 125 both are runs in the prefix sums doubled (P[125 + i] = P[125] + P[i]): Cu[u] = P1[125 + u] -
            // P1[82 + u] + P3[125 + u] - P3[39 + u], in three runs of u without the doubling (vectorised), then
            // C[v] = Cu[(125 - v) mod 125])
            int32_t Cu[G4_NV]; const int32_t t1 = P1[G4_NV], t3 = P3[G4_NV];
            for (int u = 0; u <= 43; u++) Cu[u] = (t1 + P1[u] - P1[82 + u]) + (t3 + P3[u] - P3[39 + u]);
            for (int u = 44; u <= 86; u++) Cu[u] = (P1[u] - P1[u - 43]) + (t3 + P3[u] - P3[39 + u]);
            for (int u = 87; u < G4_NV; u++) Cu[u] = (P1[u] - P1[u - 43]) + (P3[u] - P3[u - 86]);
            C[0] = Cu[0]; for (int v = 1; v < G4_NV; v++) C[v] = Cu[G4_NV - v];
            // (the step from the segment before: kept, or (a) / (b); none at a fresh start)
            const int us = g0 == 0;
            if (prof) k2 = g4_tk();
            sa[ns] = (int16_t)(a + g0); su[ns] = (uint8_t)(us | u << 1);
            int32_t *Dc = G->H[ns];                                        // (this segment's costs)
            if (ns == 0 && !cont) {
                int32_t mn = INT32_MAX; for (int v = 0; v < G4_NV; v++) mn = C[v] < mn ? C[v] : mn;
                for (int v = 0; v < G4_NV; v++) Dc[v] = Dc[v + G4_NV] = C[v] - mn;
                sd[ns] = 0; ns++; continue;
            }
            const int32_t *D = ns ? G->H[ns - 1] : G->D;                // (the costs before: the segment before's, or the frame before's end)
            if (us) {
                // (unit change: from the unit before's last slot 4 slots on, then 14 c more; c = 0 free, else MU)
                int lm; if (ns == 0) lm = G->lastm; else { const int pn = un[u - 1]; lm = (pn - 1) + (pn - 1) / B; }
                const int dl = (168 * (lm + 4)) % G4_NV; sd[ns] = (int16_t)dl;
                if (ns == 0) { for (int v = 0; v < G4_NV; v++) G->D[v] = 1 << 28; G->D[vprev] = 0; }
                // (from the K best phases before: c = 9 (v - dl - w) mod 125 taken as -G4_CN .. 124 - G4_CN; c outside
                // [-G4_CN, G4_CX] (an extra over ~200 cycles: never seen) not allowed: a phase one bin off would else read
                // as 18 cycles more or less, and 2 cycles early (the radio's 94-cycle change) as 248 late)
                int kw[G4_K], nk = 0;
                for (int w = 0; w < G4_NV; w++) {
                    if (nk == G4_K && D[w] >= D[kw[G4_K - 1]]) continue;
                    int p_ = nk < G4_K ? nk++ : G4_K - 1;
                    while (p_ > 0 && D[kw[p_ - 1]] > D[w]) { kw[p_] = kw[p_ - 1]; p_--; }
                    kw[p_] = w;
                }
                for (int v = 0; v < G4_NV; v++) {
                    int w0 = v - dl; if (w0 < 0) w0 += G4_NV; int bv = D[w0], bw = w0;
                    for (int i = 0; i < nk; i++) {
                        const int w = kw[i]; if (w == w0) continue;
                        const int c = g4_c9[v - dl - w + 2 * G4_NV];         // (9 (v - dl - w) mod 125 as -G4_CN .. 124 - G4_CN)
                        if (c > G4_CX) continue;
                        if (D[w] + mu < bv) { bv = D[w] + mu; bw = w; }
                        break;                                          // (the best allowed one of the K)
                    }
                    Dn[v] = bv; bp[ns][v] = (uint8_t)bw;
                }
                int32_t mn = INT32_MAX; for (int v = 0; v < G4_NV; v++) { const int32_t x = Dn[v] + C[v]; Dc[v] = x; mn = x < mn ? x : mn; }
                for (int v = 0; v < G4_NV; v++) Dc[v] = Dc[v + G4_NV] = Dc[v] - mn;
            } else {
                sd[ns] = 0;
                // (the costs before doubled: D[(v - 14 c) mod 125] = D[v - 14 c + 125]; c = 1 .. G4_CI, 14 G4_CI <= 125.
                // Only the minimum here (int32, vectorised, in one pass with the costs and their minimum); the way back
                // finds the c again from H)
                int32_t mn = INT32_MAX;
                if (g4_cin == 5) {
                    const int32_t *d1 = D + G4_NV - 14, *d2 = D + G4_NV - 28, *d3 = D + G4_NV - 42, *d4 = D + G4_NV - 56, *d5 = D + G4_NV - 70;
                    for (int v = 0; v < G4_NV; v++) {
                        int32_t m = d1[v]; m = d2[v] < m ? d2[v] : m; m = d3[v] < m ? d3[v] : m; m = d4[v] < m ? d4[v] : m; m = d5[v] < m ? d5[v] : m;
                        m += lam; m = m < D[v] ? m : D[v]; m += C[v]; Dc[v] = m; mn = m < mn ? m : mn;
                    }
                } else if (g4_cin == 8) {   // (the default: c = 1 .. 8 fused as c = 1 .. 5 above, one pass)
                    const int32_t *d1 = D + G4_NV - 14, *d2 = D + G4_NV - 28, *d3 = D + G4_NV - 42, *d4 = D + G4_NV - 56, *d5 = D + G4_NV - 70,
                                  *d6 = D + G4_NV - 84, *d7 = D + G4_NV - 98, *d8 = D + G4_NV - 112;
                    int v = 0;
#ifdef V3_NEON
                    if (g4_vec) {   // (four phases at once: the same minima)
                        int32x4_t mnv = vdupq_n_s32(INT32_MAX); const int32x4_t lv = vdupq_n_s32(lam);
                        for (; v + 4 <= G4_NV; v += 4) {
                            int32x4_t m = vminq_s32(vminq_s32(vminq_s32(vld1q_s32(d1 + v), vld1q_s32(d2 + v)), vminq_s32(vld1q_s32(d3 + v), vld1q_s32(d4 + v))),
                                                    vminq_s32(vminq_s32(vld1q_s32(d5 + v), vld1q_s32(d6 + v)), vminq_s32(vld1q_s32(d7 + v), vld1q_s32(d8 + v))));
                            m = vaddq_s32(vminq_s32(vaddq_s32(m, lv), vld1q_s32(D + v)), vld1q_s32(C + v));
                            vst1q_s32(Dc + v, m); mnv = vminq_s32(mnv, m);
                        }
                        mn = vminvq_s32(mnv);
                    }
#endif
                    for (; v < G4_NV; v++) {
                        int32_t m = d1[v]; m = d2[v] < m ? d2[v] : m; m = d3[v] < m ? d3[v] : m; m = d4[v] < m ? d4[v] : m; m = d5[v] < m ? d5[v] : m;
                        m = d6[v] < m ? d6[v] : m; m = d7[v] < m ? d7[v] : m; m = d8[v] < m ? d8[v] : m;
                        m += lam; m = m < D[v] ? m : D[v]; m += C[v]; Dc[v] = m; mn = m < mn ? m : mn;
                    }
                } else {
                    int32_t M[G4_NV]; for (int v = 0; v < G4_NV; v++) M[v] = INT32_MAX - lam;
                    for (int c = 1; c <= g4_cin; c++) { const int32_t *dc_ = D + G4_NV - 14 * c; for (int v = 0; v < G4_NV; v++) M[v] = dc_[v] < M[v] ? dc_[v] : M[v]; }
                    for (int v = 0; v < G4_NV; v++) { int32_t m = M[v] + lam; m = m < D[v] ? m : D[v]; m += C[v]; Dc[v] = m; mn = m < mn ? m : mn; }
                }
                for (int v = 0; v < G4_NV; v++) Dc[v] = Dc[v + G4_NV] = Dc[v] - mn;
            }
            if (prof) { g4_pk[0] += k1 - k0; g4_pk[1] += k2 - k1; g4_pk[us ? 3 : 2] += g4_tk() - k2; }
            ns++;
        }
    }
    if (ns == 0) { G->have = 0; return; }
    if (prof) t1 = g4_now();
    // ---- the way back: each segment's phase, and each unit change's c
    uint8_t *sv = G->sv; int16_t *sc = G->sc;
    { const int32_t *D = G->H[ns - 1]; int v = 0; for (int w = 1; w < G4_NV; w++) if (D[w] < D[v]) v = w; sv[ns - 1] = (uint8_t)v; }
    for (int i = ns - 1; i >= 0; i--) {
        const int v = sv[i];
        if (i == 0 && !cont) { sc[i] = 0; break; }
        if (su[i] & 1) { const int w = bp[i][v]; int c = (9 * ((v - sd[i] - w) % G4_NV + 2 * G4_NV)) % G4_NV; if (c > G4_NV - 1 - G4_CN) c -= G4_NV; sc[i] = (int16_t)c; if (i) sv[i - 1] = (uint8_t)w; }
        else {   // (the c the forward took: the first smallest of D before + LAM for a jump, c = 1 .. G4_CI, against D kept)
            const int32_t *Hp = G->H[i - 1]; int c = 0; int32_t bv = Hp[v];
            for (int c_ = 1; c_ <= g4_cin; c_++) { const int32_t x = Hp[(v - 14 * c_ + 2 * G4_NV) % G4_NV] + lam; if (x < bv) { bv = x; c = c_; } }
            sc[i] = (int16_t)c; sv[i - 1] = (uint8_t)((v - 14 * c + 4 * G4_NV) % G4_NV);
        }
    }
    // ---- where each jump falls: the coarse path puts an in-unit jump at a segment's start; it is put at the burst start
    // of the two segments around it that fits the evidence best. A unit's first segment may hold a jump of its own (AUTO:
    // the radio's level reads ~64 reads into a unit): tried at every burst start in it, c = 1 .. G4_CI, at LAM.
    int16_t *jp = G->jp, *ja = G->ja; int8_t *jj = G->jj;              // (in-unit jump i: its read in the unit; a unit's first segment: its own jump j, at ja's read)
    if (dc) {
        for (int i = 0; i < ns; i++) {
            const int u = su[i] >> 1, a = ua[u], g0 = sa[i] - a, g1 = g0 + sg[u] < un[u] ? g0 + sg[u] : un[u];
            jp[i] = (int16_t)g0; jj[i] = 0; ja[i] = 0;
            if (su[i] & 1) {
                // (only where the change shows an extra (sc > 0), j up to it: with none a jump of its own would make the
                // change shorter than the radio's 96 cycles; a jump into the next segment is placed below, maybe in this one)
                if (sc[i] > 0 && (i == 0 ? cont : 1) && (i == ns - 1 || (su[i + 1] & 1) || sc[i + 1] == 0)) {
                    // (all j in one pass over the reads, the phase after the jump's cost once a read; the jump's read a burst
                    // start in the unit's first 264 reads: the level reads' stretches (AUTO, ~32 - 96) and the service's
                    // (~160) are there; one later in a 512-read segment leaves the phase before it to the coarse path)
                    const int vb = sv[i], J = sc[i] < g4_jmax ? sc[i] : g4_jmax, qe = g1 < 264 ? g1 : 264; int best = 0, bj = 0, bp_ = 0;
                    int e[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, va[9];
                    for (int j = 1; j <= J; j++) va[j] = (vb - 14 * j + 2 * G4_NV) % G4_NV;
#ifdef V3_NEON
                    if (g4_vec) {
                        // (the J phases as lanes: a read's cost difference for all of them at once, summed in 16 bits over
                        // the reads between two tests (at most 8 x 508), then into the 32-bit sums the test reads; the
                        // same integers and the same order of the tests as the loop below)
                        uint8_t va8[8]; for (int j = 1; j <= 8; j++) va8[j - 1] = (uint8_t)(j <= J ? va[j] : 0);
                        const uint8x8_t vav = vld1_u8(va8), c125 = vdup_n_u8(G4_NV);
                        int32x4_t e0 = vdupq_n_s32(0), e1 = vdupq_n_s32(0); int16x8_t acc = vdupq_n_s16(0);
                        for (int q = 1; q < qe; q++) {
                            if (!(q & 7)) {
                                e0 = vaddw_s16(e0, vget_low_s16(acc)); e1 = vaddw_high_s16(e1, acc); acc = vdupq_n_s16(0);
                                int32_t ev_[8]; vst1q_s32(ev_, e0); vst1q_s32(ev_ + 4, e1);
                                for (int j = 1; j <= J; j++) if (ev_[j - 1] + lam < best) { best = ev_[j - 1] + lam; bj = j; bp_ = q; }
                            }
                            const int r = g4_rt[tb][q], x = dc[a + q], gq = g4_gt[tb][q], th = gq ? 39 : 82, w = gq ? dc3[a + q] - x : x;
                            int tb_ = vb + r; if (tb_ >= G4_NV) tb_ -= G4_NV; const int fb = tb_ >= th ? w : 0;
                            uint8x8_t ta = vadd_u8(vav, vdup_n_u8((uint8_t)r)); ta = vbsl_u8(vcge_u8(ta, c125), vsub_u8(ta, c125), ta);
                            const int16x8_t m = vmovl_s8(vreinterpret_s8_u8(vcge_u8(ta, vdup_n_u8((uint8_t)th))));   // (0 / -1)
                            acc = vaddq_s16(acc, vsubq_s16(vandq_s16(vdupq_n_s16((int16_t)w), m), vdupq_n_s16((int16_t)fb)));
                        }
                    } else
#endif
                    for (int q = 1; q < qe; q++) {
                        if (!(q & 7)) for (int j = 1; j <= J; j++) if (e[j] + lam < best) { best = e[j] + lam; bj = j; bp_ = q; }
                        const int r = g4_rt[tb][q], x = dc[a + q], gq = g4_gt[tb][q], th = gq ? 39 : 82, w = gq ? dc3[a + q] - x : x;
                        int tb_ = vb + r; if (tb_ >= G4_NV) tb_ -= G4_NV; const int fb = tb_ >= th ? w : 0;
                        for (int j = 1; j <= J; j++) { int ta = va[j] + r; if (ta >= G4_NV) ta -= G4_NV; e[j] += (ta >= th ? w : 0) - fb; }
                    }
                    if (bj) { jj[i] = (int8_t)bj; ja[i] = (int16_t)bp_; }
                }
            } else if (sc[i]) {
                // (between segment i - 1 and i: the reads (unit's) lo .. g1 - 1; the jump's read p a burst start in (lo, g1))
                const int pg0 = sa[i - 1] - a; int lo = pg0;
                if (i - 1 >= 0 && (su[i - 1] & 1) && jj[i - 1]) lo = ja[i - 1] > lo ? ja[i - 1] : lo;
                else if (i - 1 > 0 && !(su[i - 1] & 1) && sc[i - 1]) lo = jp[i - 1] > lo ? jp[i - 1] : lo;
                const int va = sv[i - 1], vb = sv[i]; int e = 0, best = 0, bq = g0;
                // (suffix sums from the end: E(p) = sum over q > p of cost(vb) - cost(va); p from g1 - 8 down to lo + 8)
#ifdef V3_NEON
                if (g4_vec && B == 8 && !(lo & 7) && !(g1 & 7) && lo >= 0 && g1 > lo) {
                    // (bursts of 8 whole: a burst's reads at once, its first (the read over the gap: 3 natives against 1,
                    // from 39) apart from the seven in it (2 against 1, from 82); the sums and the tests as the loop below:
                    // downwards, burst j's seven, the test at its first read 8 j, then that read's own term)
                    static const uint8_t th8_[8] = {39, 82, 82, 82, 82, 82, 82, 82};
                    const uint8x8_t th8 = vld1_u8(th8_), c125 = vdup_n_u8(G4_NV), vav = vdup_n_u8((uint8_t)va), vbv = vdup_n_u8((uint8_t)vb);
                    const uint8_t *rt = g4_rt[tb]; const int L_ = lo >> 3;
                    for (int j = (g1 >> 3) - 1; j >= L_; j--) {
                        const int q0 = 8 * j;
                        const uint8x8_t r8 = vld1_u8(rt + q0); const int8x8_t x8 = vld1_s8(dc + a + q0), y8 = vld1_s8(dc3 + a + q0);
                        int16x8_t w = vmovl_s8(x8); w = vsetq_lane_s16((int16_t)(vget_lane_s8(y8, 0) - vget_lane_s8(x8, 0)), w, 0);
                        uint8x8_t ta = vadd_u8(vav, r8), tb8 = vadd_u8(vbv, r8);
                        ta = vbsl_u8(vcge_u8(ta, c125), vsub_u8(ta, c125), ta); tb8 = vbsl_u8(vcge_u8(tb8, c125), vsub_u8(tb8, c125), tb8);
                        const int16x8_t ma = vmovl_s8(vreinterpret_s8_u8(vcge_u8(ta, th8))), mb = vmovl_s8(vreinterpret_s8_u8(vcge_u8(tb8, th8)));   // (0 / -1)
                        const int16x8_t dl = vsubq_s16(vandq_s16(w, mb), vandq_s16(w, ma));
                        const int G_ = vgetq_lane_s16(dl, 0), T_ = vaddvq_s16(dl);
                        e += T_ - G_;                                   // (reads 8 j + 7 .. 8 j + 1; read 8 j == g1 never: j < g1 / 8)
                        if (j > L_) { if (e < best) { best = e; bq = q0; } e += G_; }
                    }
                } else
#endif
                for (int q = g1 - 1; q > lo; q--) {
                    const int r = g4_rt[tb][q], x = dc[a + q], x3 = dc3[a + q]; int ta = va + r, tb_ = vb + r; if (ta >= G4_NV) ta -= G4_NV; if (tb_ >= G4_NV) tb_ -= G4_NV;
                    if (q % 8 == 0 && q <= g1 - 8 && q >= lo + 8) { if (q == g0 || e < best) { if (q != g0 || e < best) { best = e; bq = q; } } }
                    e += g4_gt[tb][q] ? (tb_ >= 39 ? x3 - x : 0) - (ta >= 39 ? x3 - x : 0) : (tb_ >= 82 ? x : 0) - (ta >= 82 ? x : 0);
                }
                jp[i] = (int16_t)bq;
            }
        }
    } else for (int i = 0; i < ns; i++) { jp[i] = (int16_t)(sa[i] - ua[su[i] >> 1]); jj[i] = 0; ja[i] = 0; }
    if (prof) t2 = g4_now();
    // ---- the result: per unit its change (c) and jumps in read order; the first unit's phase
    int lm = G->lastm, first = 1;
    for (int i0 = 0; i0 < ns; ) {
        const int u = su[i0] >> 1, n = un[u]; int i1 = i0 + 1; while (i1 < ns && !(su[i1] & 1)) i1++;
        const int aj = jj[i0];
        if (first) R->v0 = (sv[i0] - 14 * aj + 2 * G4_NV) % G4_NV;
        if (!(first && !cont)) {
            const int c = sc[i0] - aj; R->uc[u] = (int16_t)c; G->units++;
            if (c) { G->ujump++; if (c < 0) G->ucneg++; else G->uc[c < 8 ? c : 7]++; }
            if (g4_dbg < 0) fprintf(stderr, "g4u c %d j %d@%d u %d f %llu\n", c, aj, ja[i0], u, (unsigned long long)G->frames);
        }
        int np = 0;
        if (aj) { R->jq[u][np] = ja[i0]; R->jd[u][np] = (int16_t)(14 * aj); np++; G->ijump[aj < G4_CI ? aj : G4_CI]++; }
        for (int i = i0 + 1; i < i1; i++) if (sc[i]) { R->jq[u][np] = jp[i]; R->jd[u][np] = (int16_t)(14 * sc[i]); np++; G->ijump[sc[i] < G4_CI ? sc[i] : G4_CI]++; if (g4_dbg < 0) fprintf(stderr, "g4i c %d @%d u %d\n", sc[i], jp[i], u); }
        R->nj[u] = (int16_t)np;
        lm = (n - 1) + (n - 1) / B; first = 0;
        i0 = i1;
    }
    G->have = 1; G->vl = sv[ns - 1]; G->lastm = lm;
    R->cont = cont; R->ok = 1;
    if (prof) {
        const double t3 = g4_now(); pt[0] += t1 - t0; pt[1] += t2 - t1; pt[2] += t3 - t2; pn++;
        if (pn % (uint64_t)prof == 0) {
            const double f = g4_tkus() / (double)pn;
            fprintf(stderr, "g4 prof: forward %.1f (sums %.1f, costs %.1f, in-unit step %.1f, unit change %.1f) refine %.1f result %.1f us a frame (%llu)\n", pt[0] / pn,
                    (double)g4_pk[0] * f, (double)g4_pk[1] * f, (double)g4_pk[2] * f, (double)g4_pk[3] * f, pt[1] / pn, pt[2] / pn, (unsigned long long)pn);
        }
    }
    if (g4_dbg > 0 && G->frames % (uint64_t)g4_dbg == 0)
        fprintf(stderr, "dmaw g4: frames %llu restarts %llu noev %llu units %llu: unit changes with c > 0 %llu (c 1..6, 7+: %llu %llu %llu %llu %llu %llu %llu, < 0 %llu); in-unit jumps c 1..4 %llu %llu %llu %llu\n",
                (unsigned long long)G->frames, (unsigned long long)G->restarts, (unsigned long long)G->noev, (unsigned long long)G->units, (unsigned long long)G->ujump,
                (unsigned long long)G->uc[1], (unsigned long long)G->uc[2], (unsigned long long)G->uc[3], (unsigned long long)G->uc[4], (unsigned long long)G->uc[5], (unsigned long long)G->uc[6], (unsigned long long)G->uc[7], (unsigned long long)G->ucneg,
                (unsigned long long)G->ijump[1], (unsigned long long)G->ijump[2], (unsigned long long)G->ijump[3], (unsigned long long)G->ijump[4]);
}
// (the plan's side: the records from a frame's timeline; the native count and its remainder kept from frame to frame)
// The radio's unit stamps (image g9, STREAM n bits 26 / 27; gridw2, 2026-12-06): read r of a unit at mcycle ts (the first
// read after the burst gap the radio CPU's bus read was served in; in AUTO that read is the probe of the other chain,
// every 8th unit). The read clock and mcycle are one clock, so 7 ts less the stamped read's place here (bins) is a
// constant; where it moves by a multiple of 126 bins (18 cycles = one native sample and a bin: a stretch the read-phase
// evidence takes for none, or for 9 x 2 cycles less) the count here is whole native samples off, and is put right at
// the stamped read (the stretched gap is the one before it): 125 k bins, the phase stays the evidence's. A stamp more
// than G4STTOL bins from a multiple is left out; four of those in a row start the reference afresh.
// ARDSP_DMAW_G4ST=0: the stamps not used; ARDSP_DMAW_G4STTOL: bins (50); ARDSP_DMAW_G4STB: a chain-B unit's stamp
// against a chain-A unit's, bins (0).
typedef struct { int have, lastm; uint32_t next; int64_t pref, natl; uint64_t restarts;
                 int sh, sbad; uint32_t sts; int64_t spos, sacc; double se, sw, sr1, sr2; uint64_t sn, sfix, sfixn, sout, sref, sdf; } dmaw_g4e_t;
static dmaw_g4e_t dmaw_G4e;
static int g4_st = -1, g4_sttol, g4_stb;
// (the stamped read at pos (bins), a unit of chain ub: the native samples to add there)
static int dmaw_g4_stamp(dmaw_g4e_t *E, int64_t pos, uint32_t ts, int ub) {
    if (ub) pos += g4_stb;
    const uint32_t dts = ts - E->sts;
    // (mcycle runs 0.29 ppm from the reads' clock (lab l2: ~800 bins a second): the reference follows with its own rate,
    // and a stamp more than 0.1 s after the last one starts it afresh)
    if (!E->sh || dts > 40000000u) { E->sh = 1; E->sts = ts; E->spos = pos; E->sacc = 0; E->se = 0; E->sbad = 0; E->sref++; return 0; }
    E->sacc += 7 * (int64_t)dts - (pos - E->spos); E->sts = ts; E->spos = pos; E->sn++;
    const double pred = E->se + E->sw * (double)dts, d = (double)E->sacc - pred; const int k = (int)lrint(d / 126.0); const double r = d - 126.0 * k;
    if (fabs(r) > (double)g4_sttol || k > 64 || k < -64) {
        E->sout++; E->se = pred;
        if (++E->sbad >= 4) { E->se = (double)E->sacc; E->sbad = 0; E->sref++; }
        return 0;
    }
    E->sbad = 0; E->sr1 += r; E->sr2 += r * r;
    E->se = pred + 0.125 * r; E->sw += (1.0 / 256) * r / (double)dts;
    if (E->sw > 4e-6) E->sw = 4e-6; else if (E->sw < -4e-6) E->sw = -4e-6;   // (within 0.6 ppm)
    if (k) { E->sacc -= 125 * (int64_t)k; E->spos += 125 * (int64_t)k; E->se += k; E->sfix++; E->sfixn += (uint64_t)(k < 0 ? -k : k); }
    return k;
}
// (specks study, ARDSP_DMAW_PROV=mask, off by default: the picture's luma moved by ARDSP_DMAW_PROVL's second value
// (MHz, default 1.5) where flagged, the grid and the tracker's timing unchanged; a decode with it against one without
// shows where the flags land in the picture (sessions/2026-12-06/specks py/attr2.py). Flags: 1 a z step (a three, or a
// two under w4z2) moved to another alias by the click pass, 2 a z step kept though its distance to the neighbours'
// median is over ARDSP_DMAW_PROVR (0.3) of its alias from an alias boundary (or another step moved by the click pass),
// 4 any z step, 8 any three, 16 a step not valid (filled in), 32 a read within W (ARDSP_DMAW_PROVW, 32) of a unit's
// end, 64 of an in-unit jump g4 placed, 128 of a unit's start (ARDSP_DMAW_PROVU=u: only unit u's); a grid sample is
// flagged where a native of its luma's main lobe (-2 .. +3) is. ARDSP_DMAW_PROVD=b instead: flag 1 = bit b of
// gray(d + 64) | in-frame << 7, d the reads to the nearest unit change (clipped to +-64). Host decodes only (rxfile:
// the plan and the work of a frame in one thread).)
static int dmaw_prov_v = -1, dmaw_prov_w = 32, dmaw_prov_u = -1, dmaw_prov_d = -1; static float dmaw_prov_r = 0.3f, dmaw_prov_lo = 0.0f, dmaw_prov_hi = 1.5f;
static _Thread_local uint8_t dmaw_pst[DMA_MAXS + 8], dmaw_pfa[DMAW_NN + 64];
static uint8_t dmaw_g4m[4096 + 8]; static int dmaw_g4m_k = -1, dmaw_g4m_u0n;
static inline int dmaw_prov(void) {
    if (dmaw_prov_v < 0) {
        dmaw_prov_v = getenv("ARDSP_DMAW_PROV") ? atoi(getenv("ARDSP_DMAW_PROV")) : 0;
        if (getenv("ARDSP_DMAW_PROVR")) dmaw_prov_r = (float)atof(getenv("ARDSP_DMAW_PROVR"));
        if (getenv("ARDSP_DMAW_PROVW")) dmaw_prov_w = atoi(getenv("ARDSP_DMAW_PROVW"));
        if (getenv("ARDSP_DMAW_PROVU")) dmaw_prov_u = atoi(getenv("ARDSP_DMAW_PROVU"));
        if (getenv("ARDSP_DMAW_PROVD")) dmaw_prov_d = atoi(getenv("ARDSP_DMAW_PROVD"));
        if (getenv("ARDSP_DMAW_PROVL")) sscanf(getenv("ARDSP_DMAW_PROVL"), "%f,%f", &dmaw_prov_lo, &dmaw_prov_hi);
    }
    return dmaw_prov_v;
}
static int dmaw_g4out(const ardsp_dmahdr_t *h, const uint16_t *s, const dmaw_g4r_t *R, dtl4_out_t *o, uint16_t *xo, int fresh) {
    dmaw_g4e_t *E = &dmaw_G4e;
    const int k = R->k, B = h->mode == 57 ? 16 : 8;
    const int cont = !fresh && E->have && R->cont && h->first == E->next;
    if (!cont) { E->restarts++; E->sh = 0; }
    if (g4_st < 0) {
        g4_sttol = getenv("ARDSP_DMAW_G4STTOL") ? atoi(getenv("ARDSP_DMAW_G4STTOL")) : 50; g4_stb = getenv("ARDSP_DMAW_G4STB") ? atoi(getenv("ARDSP_DMAW_G4STB")) : 0;
        g4_st = getenv("ARDSP_DMAW_G4ST") ? atoi(getenv("ARDSP_DMAW_G4ST")) != 0 : 1;
    }
    int64_t pref = E->pref, nl = E->natl; int nr = 0, lm = E->lastm, first = 1;
    for (int u = 0; u < 2; u++) {
        const int a = u ? R->u0n : 0, n = u ? k - R->u0n : R->u0n;
        if (n < 1) continue;
        if (first && !cont) {
            // (a fresh start: the native count on from the last one, roughly by the reads missed; conf 0 there)
            const int64_t miss = E->have ? (int64_t)(int32_t)(h->first - E->next) : 0;
            const int64_t nb = (E->have ? nl : 0) + 1 + (miss > 0 && miss < (1 << 24) ? miss * 3 / 2 : 0);
            pref = G4_NV * nb + R->v0;
        } else pref += 168 * (int64_t)(lm + 4) + 14 * (int64_t)R->uc[u];
        const int nj = R->nj[u]; const int16_t *jq = R->jq[u], *jd = R->jd[u];
        if (__builtin_expect(dmaw_prov() > 0, 0) && k <= 4096) {   // (specks study: the reads near unit changes and jumps)
            if (u == 0 || a == 0) { memset(dmaw_g4m, 0, sizeof dmaw_g4m); dmaw_g4m_k = k; }
            if (u == 1) dmaw_g4m_u0n = a;
            if (dmaw_prov_u < 0 || dmaw_prov_u == u) {
                for (int q = 0; q < dmaw_prov_w && q < n; q++) dmaw_g4m[a + q] |= 128;
                for (int q = n - dmaw_prov_w; q < n; q++) if (q >= 0) dmaw_g4m[a + q] |= 32;
            }
            for (int i = 0; i < nj; i++) for (int q = jq[i] - dmaw_prov_w; q <= jq[i] + dmaw_prov_w; q++) if (q >= 0 && q < n) dmaw_g4m[a + q] |= 64;
        }
        int sq = -1; uint32_t sm = 0;                                  // (the unit's stamp: its read in the unit, mcycle)
        if (g4_st) for (int i = 0; i < h->nst; i++) if (h->st_j[i] > a && h->st_j[i] < a + n) { sq = h->st_j[i] - a; sm = h->st_mc[i]; }
        // (the position as native + remainder (bins), stepped: 168 a slot, 336 over a burst gap, the jumps' 14 c)
        int64_t nat = pref / G4_NV; int rem = (int)(pref - nat * G4_NV), nx = 0;
        memcpy(xo + nr, s + a, sizeof(uint16_t) * (size_t)n); memset(o->conf + nr, 255, (size_t)n);
        {   // (read 0: its gap from the last native)
            while (nx < nj && jq[nx] <= 0) { rem += jd[nx++]; }
            while (rem >= G4_NV) { rem -= G4_NV; nat++; }
            const int64_t g = nat - nl - 1; o->gap[nr] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
            if (nr == 0) { o->nat0 = nat; if (!cont) { o->gap[0] = 0; o->conf[0] = 0; } }
            nl = nat; nr++;
        }
        for (int q = 1; q < n; ) {
            int sf = 0;                                                // (the stamp's native samples, at its read)
            if (q == sq) {
                int64_t ps = nat * G4_NV + rem + (q % B ? 168 : 336);
                for (int i = nx; i < nj && jq[i] == q; i++) ps += jd[i];
                sf = G4_NV * dmaw_g4_stamp(E, ps, sm, h->ub[u] && n <= 1008);
            }
            if (B == 8 && !(q & 7) && q + 8 <= n && (nx >= nj || jq[nx] >= q + 8 || jq[nx] == q) && !(sq > q && sq < q + 8)) {   // (a whole burst, a jump at most at its start)
                int r = rem + sf; if (nx < nj && jq[nx] == q) r += jd[nx++];
                int ex = 0; while (r >= G4_NV) { r -= G4_NV; ex++; }
                while (r < 0) { r += G4_NV; ex--; }
                if (ex < -(int)g4_tbg[r][0]) ex = -(int)g4_tbg[r][0];  // (no further back than the read before's next sample)
                memcpy(o->gap + nr, g4_tbg[r], 8); o->gap[nr] = (uint8_t)(o->gap[nr] + ex);
                nat += ex + g4_tbn[r]; rem = g4_tbr[r]; nr += 8; q += 8;
            } else {
                rem += (q % B ? 168 : 336) + sf;
                while (nx < nj && jq[nx] == q) { rem += jd[nx++]; }
                int ad = 0; while (rem >= G4_NV) { rem -= G4_NV; ad++; }
                while (rem < 0) { rem += G4_NV; ad--; }
                if (ad < 1) ad = 1;
                o->gap[nr] = (uint8_t)(ad - 1 > 255 ? 255 : ad - 1); nat += ad; nr++; q++;
            }
        }
        nl = nat;
        lm = (n - 1) + (n - 1) / B;
        pref = nat * G4_NV + rem - 168 * (int64_t)lm;                  // (the unit's reference again: its first read's position with the jumps)
        first = 0;
    }
    E->have = 1; E->pref = pref; E->natl = nl; E->lastm = lm; E->next = h->first + (uint32_t)k;
    if (g4_dbg > 0 && E->sn && ++E->sdf % (uint64_t)g4_dbg == 0) {
        const double m = E->sn > E->sout ? E->sr1 / (double)(E->sn - E->sout) : 0, v = E->sn > E->sout ? E->sr2 / (double)(E->sn - E->sout) - m * m : 0;
        fprintf(stderr, "dmaw g4 stamps: %llu taken, %llu out of tolerance, %llu fresh references; count put right %llu times, %llu native samples; residual mean %.1f sd %.1f bins\n",
                (unsigned long long)E->sn, (unsigned long long)E->sout, (unsigned long long)E->sref, (unsigned long long)E->sfix, (unsigned long long)E->sfixn, m, sqrt(v > 0 ? v : 0));
    }
    o->n = nr;
    return nr;
}
static int dmaw_g4rec(const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *ev, dtl4_out_t *o, uint16_t *xo, int xcap, int fresh) {
    const int k = (int)h->k;
    o->n = 0; o->xp = xo; o->src0 = h->first; o->nat0 = 0;
    if (fresh) dmaw_G4e.have = 0;
    if (k < 16 || k > 4096 || xcap < k || h->nu != 2) return 0;
    if (ev && ev->g4 && ev->r4.first == h->first && ev->r4.k == k) return dmaw_g4out(h, s, &ev->r4, o, xo, fresh);   // (the reader's timeline)
    // (none from the reader (a single-call plan: rxfile, dmaperf): evidence and timeline made here)
    static dmaw_g4a_t *Gp; static dmaw_g4r_t Rp;
    if (!Gp) Gp = calloc(1, sizeof *Gp);
    if (!Gp) return 0;
    const int8_t *dc = NULL, *dc3 = NULL;
    if (ev && ev->have && ev->f.k == (uint32_t)k) { dc = ev->f.dc + DTL4_HB; dc3 = ev->f.dc3 + DTL4_HB; }
    else {
        static dtl4_ev_t *e4; static dtl4_evf_t F4;
        if (!e4) { e4 = dtl4_ev_new(); if (e4) dtl4_ev_angles(e4, 0); }
        if (e4) { const dtl_in_t in = dmaw_in(h, s); dtl4_evidence(e4, &in, &F4); if (F4.k == (uint32_t)k) { dc = F4.dc + DTL4_HB; dc3 = F4.dc3 + DTL4_HB; } }
    }
    dmaw_g4an(Gp, h, dc, dc3, &Rp);
    if (!Rp.ok) return 0;
    return dmaw_g4out(h, s, &Rp, o, xo, fresh);
}
// (ardsp_dma_restart, the plan's watchdog: the timeline and its mapping start afresh at the next frame; the plan thread's)
static int dmaw_rst;
static void dmaw_restart(void) { dmaw_rst = 1; }
static int dmaw_records(const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *ev, int64_t s0, dtl4_out_t *o, uint16_t *xo, int xcap, int fresh) {
    static int src = -1; static dtl4_t *t4;
    if (src < 0) src = getenv("ARDSP_DMAW_TRUTH") ? 1 : 0;
    if (src) { const int r = dmaw_oracle(h, s, s0, o); o->xp = o->x; return r; }
    if (dmaw_mt && h->mode == 55) return dmaw_grec(h, s, o, xo, xcap, fresh);   // (the handshake grid's, mode 55)
    if (dmaw_mt && (h->mode == 57 || h->mode == 59)) return fabs(dmaw_tnd - 24.0) < 0.05 ? dmaw_g1rec(h, s, o, xo, xcap, fresh) : dmaw_grec(h, s, o, xo, xcap, fresh);   // (the one-channel grid's)
    if (!dmaw_mt && (h->mode == 57 || h->mode == 59) && dmaw_g4_on()) return dmaw_g4rec(h, s, ev, o, xo, xcap, fresh);   // (the one-channel grid at code 4's own rate)
    if (dmaw_mt) return dmaw_mrec(h, s, o, xo, xcap, fresh);        // (the matched rate's own timeline)
    // (test, ARDSP_DMA_WDTEST=F: from the F-th frame here on the timeline gives out nothing, as the node count's wrap did
    // (dma_tl4.c new_node), until the watchdog's restart: ardsp_dma_plan_ev's watchdog)
    static int wdt = -2, wdt_f;
    if (wdt == -2) wdt = getenv("ARDSP_DMA_WDTEST") ? atoi(getenv("ARDSP_DMA_WDTEST")) : -1;
    if (fresh) { if (t4) dtl4_free(t4); t4 = NULL; if (wdt >= 0 && wdt_f >= wdt) wdt = -1; }   // (a new timeline: nothing of the old one kept)
    if (!t4) { t4 = dtl4_new(); if (t4) dtl4_angles(t4, 0); }        // (the stage takes the reads, not their rotations)
    if (!t4) return -1;
    if (wdt >= 0 && ++wdt_f >= wdt) { o->n = 0; o->xp = o->x; return 0; }
    dtl4_out_to(t4, xo, xcap);                                         // (the reads straight into the caller's buf)
    if (ev && ev->have) return dtl4_push_ev(t4, &ev->f, o);
    const dtl_in_t in = dmaw_in(h, s);
    return dtl4_push(t4, &in, o);
}
static inline int32_t dmaw_bsum(const uint8_t *g, int n) { int32_t s = 0; for (int i = 0; i < n; i++) s += g[i]; return s; }   // (vectorised)
// The samples' times: tt[i] = tb + r_i Tf for the run's records (r_i: native samples from its first), as the work needs
// them only for the steps' native samples (and buf[0]'s time), the plan hands over the run's gaps instead of 4 bytes a
// sample (pl->w4c = 1, "compact"): in tt's memory, tt[0 .. npre) the pre tail's times as before, tt[npre] the run's
// first (tb), the gaps of buf[npre ..] as bytes from (uint8_t *)(tt + npre + 1), and the last DMA_PRE times (the next
// frame's tail) at the end of tt; the work makes the rest the same way (dmaw_work). Where that does not fit (short
// frames) every time is written (pl->w4c = 0).
static int dmaw_plan_samples(ardsp_tbd_t *tb, const ardsp_dmahdr_t *h, const uint16_t *s, ardsp_dmaev_t *ev, int64_t s0, int64_t t0, double T,
                             uint16_t *buf, float *tt, int n0, int cap, ardsp_dplan_t *pl) {
    static dtl4_out_t o; static dmaw_tb_t W; static dmaw_st_t St;
    static int edbg = -1, ecnt; if (edbg < 0) edbg = getenv("ARDSP_DMAW_EDBG") != NULL;
    const int fresh = dmaw_rst; dmaw_rst = 0;
    if (fresh) { memset(&W, 0, sizeof W); memset(&St, 0, sizeof St); }   // (ardsp_dma_restart)
    pl->au_lo = NULL; int64_t au_ns = 0;                               // (sound: dma_audio.inc)
    if (dmaw_records(h, s, ev, s0, &o, buf + n0, cap - n0, fresh) < 0) return -1;   // (no timeline: the caller takes the old path)
    dmau_inject(&o);                                                   // (test: ARDSP_AUDIO_INJ, a synthetic sound subcarrier)
    { static FILE *rd_; static int rdo_ = -1; if (rdo_ < 0) { rd_ = getenv("ARDSP_DMAW_RDUMP") ? fopen(getenv("ARDSP_DMAW_RDUMP"), "wb") : NULL; rdo_ = rd_ != NULL; }   // (test: the records, for offline studies)
      if (rdo_ && o.n > 0) { const int32_t n_ = o.n, c_ = h->chain; fwrite(&o.nat0, 8, 1, rd_); fwrite(&n_, 4, 1, rd_); fwrite(&c_, 4, 1, rd_); fwrite(o.xp, 2, (size_t)o.n, rd_); fwrite(o.gap, 1, (size_t)o.n, rd_); fwrite(o.conf, 1, (size_t)o.n, rd_); } }
#ifdef DMAW_PROF_SPLIT
    DPROF(17, "plan dtl4 (all)");
#endif
    if (tb->w4_seed) W.have = 0;                                       // (after a narrow stint: a fresh start on its axis, frame_dma.inc)
    pl->w4c = 0; pl->Tn = W.have ? (float)W.Tn : dmaw_tnf;
    if (o.n == 0) return n0;
    // (the records' first read on the frame's own 64-bit count: the radio's 32-bit item index wraps every 2^32 reads, 261.6 s
    // at 16.42 MS/s; read on another count the times were 2^32 reads off from there on, every sample out of the grid: the
    // picture stayed grey for good after 4 minutes 22 live, 2026-12-04)
    o.src0 = s0 + (int32_t)((uint32_t)o.src0 - (uint32_t)s0);
    // (the records' native indices: nat0, then 1 + gap on each; read of record q: src0 + q. As running sums: rq the
    // record q's below; byte sums of the gaps for a run's span and every 64th record's for the error)
    int32_t rq = 0;
#define NAT(q_) (o.nat0 + rq)                                              // (of record q only: rq is its)
    const double rd = tb->A - (double)tb->S * T;                       // (read r at about rd + r T)
    // (radiodiv: the radio's clock against this timeline's axis, from the unit stamps (read, mcycle) at their reads' time
    // here. The line timing the engine sends to the radio (LSYNC, for the line-timed antenna change of image r6) is
    // taken on this axis; the radio needs it on its own clock. A constant of the run to a few cycles)
    if (h->level == 5 && h->nst && (h->mode == 57 || h->mode == 59) && W.have && o.n > 2) {
        for (int j = 0; j < h->nst; j++) {
            const int32_t q = (int32_t)((uint32_t)s0 + (uint32_t)h->st_j[j] - (uint32_t)o.src0);
            int a = q; if (dmaw_mt) a = dmaw_mrec_of(&o, q);
            if (q < 1 || a < 1 || a >= o.n) continue;
            const int64_t na = o.nat0 + a + dmaw_bsum(o.gap + 1, a);
            const double tm = W.t0 + (double)(na - W.nat0) * W.Tn + (dmaw_mt ? (double)dmaw_mru[a] - 24.0 * (double)(dmaw_mrq[a] - q) : 0.0);
            const double fl = floor(tm), r = (double)(int32_t)(h->st_mc[j] - (uint32_t)(int64_t)fl) - (tm - fl);
            if (!ardsp_rdiv_offn || fabs(r - ardsp_rdiv_off) > 4000.0) { if (++ardsp_rdiv_offj > 8 || !ardsp_rdiv_offn) { ardsp_rdiv_off = r; ardsp_rdiv_offj = 0; ardsp_rdiv_offn++; } }
            else { ardsp_rdiv_off += (r - ardsp_rdiv_off) / 64.0; ardsp_rdiv_offj = 0; ardsp_rdiv_offn++; }
            { static int dbg = -1; if (dbg < 0) dbg = getenv("ARDSP_RDIV_DBG") != NULL; if (dbg && ardsp_rdiv_offn % 400 == 1) fprintf(stderr, "rdiv off %.1f (this %.1f) n %lu\n", ardsp_rdiv_off, r, ardsp_rdiv_offn); }
        }
    }
    static int stc4 = -1; if (stc4 < 0) stc4 = getenv("ARDSP_DMAW_STC4") ? atoi(getenv("ARDSP_DMAW_STC4")) != 0 : 0;
    // (level 4: off by default: dd2's frame stamps jitter by +-20 cycles (IQR) against the reads' own counter, w53r;
    //  the check wants a few cycles. ARDSP_DMAW_STC4=1 on: the synthetic streams' stamps are exact)
    if (dmaw_stc() && h->level >= 3 && (h->mode == 37 || h->mode == 41 || h->mode == 43 || (h->nu && stc4))) {
        // ---- the stamps whose read is among these records (above dmaw_st_t): the count against them (the zero-copy
        // images' 16-bit reads, 24 cycles apart in a group)
        int keep = 0; St.got = 0;
        if (h->nu && h->stamp && St.ns < 4) {
            // (level 4: ardsp_dma_l4 put the frame before's stamp here, in this frame's unit 0 near its start, as a read
            // index; its group from the unit's cadence: 32 then 30 a group (A), 16 then 15 (B, where 10 % of groups are
            // shorter: only the reads within 4 of the stamped one are taken, so a group seldom spans a long spacing)
            const int q_ = (int)(uint32_t)(h->items - 1 - h->first), gf_ = h->ub[0] ? 16 : 32, gl_ = h->ub[0] ? 15 : 30;
            if (q_ >= 0 && q_ < h->u0n) {
                const int g0_ = q_ < gf_ ? 0 : gf_ + gl_ * ((q_ - gf_) / gl_), g1_ = q_ < gf_ ? gf_ - 1 : g0_ + gl_ - 1;
                const int ga_ = g0_ - q_ < -4 ? -4 : g0_ - q_, gb_ = g1_ - q_ > 4 ? 4 : g1_ - q_;
                St.R[St.ns] = h->items - 1; St.mc[St.ns] = tb->mc_p; St.ga[St.ns] = (int8_t)ga_; St.gb[St.ns] = (int8_t)gb_; St.ty[St.ns] = h->ub[0]; St.ns++;
            }
        }
        for (int j = 0; j < St.ns; j++) {
            const int32_t q = (int32_t)(St.R[j] - (uint32_t)o.src0);
            // (the matched rate: the group's reads as records (the one read twice left out), each read's time its native
            // sample's plus its phase there (dmaw_mru): the reads of a group share nearly one phase, so their mean does not
            // average it out as on the default timeline)
            int a = q + St.ga[j], b = q + St.gb[j];
            if (dmaw_mt) { const int qa = a; a = dmaw_mrec_of(&o, qa); if (a < o.n && dmaw_mrq[a] < qa) a++; b = dmaw_mrec_of(&o, b); }
            if (b >= o.n) { St.R[keep] = St.R[j]; St.mc[keep] = St.mc[j]; St.ga[keep] = St.ga[j]; St.gb[keep] = St.gb[j]; keep++; continue; }   // (not yet: a later push)
            if (a < 1 || !W.have || !o.conf[0] || o.nat0 <= W.nat_last || o.nat0 - W.nat_last > 4096 || memchr(o.conf + 1, 0, (size_t)b)) { ST_RESET(St); continue; }
            // (the stamped read's native time from its group's reads, 24 cycles apart: their whole native samples
            // spread over the native period, so their mean is good to a cycle or two where one read's is to +-9)
            int64_t na = o.nat0 + a + dmaw_bsum(o.gap + 1, a); double sx = 0;
            if (dmaw_mt) for (int i = a; i <= b; i++) { if (i > a) na += 1 + o.gap[i]; sx += (double)(na - W.nat0) * W.Tn + (double)dmaw_mru[i] - 24.0 * (double)(dmaw_mrq[i] - q); }
            else for (int i = a; i <= b; i++) { if (i > a) na += 1 + o.gap[i]; sx += (double)(na - W.nat0) * W.Tn - 24.0 * (double)(i - q); }
            const double r = (double)St.mc[j] - (W.t0 + sx / (double)(b - a + 1));
            const int ty = St.ty[j];
            if (edbg > 1 || (edbg && getenv("ARDSP_DMAW_STDBG"))) fprintf(stderr, "dmaw stamp ty %d r %.1f ref %.1f\n", ty, r, St.hv[ty] ? St.rf[ty] : 0.0);
            if (!St.hv[ty]) { St.hv[ty] = 1; St.rf[ty] = r; St.pd[ty] = 0; continue; }
            const double dv = r - St.rf[ty], lim = 0.6 * W.Tn;
            if (fabs(dv) < lim) { St.pd[ty] = 0; St.got = 1; St.dl = dv; }
            else if (St.pd[ty] && fabs(dv - St.d1v[ty]) < lim) {
                const int64_t c = (int64_t)llrint(0.5 * (dv + St.d1v[ty]) / W.Tn);
                W.t0 += (double)c * W.Tn; St.fix++; St.nat_fix += (uint64_t)(c < 0 ? -c : c); St.pd[ty] = 0; St.got = 1; St.dl = dv - (double)c * W.Tn;
                if (edbg) fprintf(stderr, "dmaw stamps: frame %d count off by %+.1f / %+.1f cycles: %+lld native samples\n", ecnt, St.d1v[ty], dv, (long long)c);
            } else { St.pd[ty] = 1; St.d1v[ty] = dv; }
        }
        St.ns = keep;
        if (St.ns == 4) { memmove(St.R, St.R + 1, 3 * sizeof St.R[0]); memmove(St.mc, St.mc + 1, 3 * sizeof St.mc[0]); memmove(St.ga, St.ga + 1, 3); memmove(St.gb, St.gb + 1, 3); memmove(St.ty, St.ty + 1, 3); St.ns = 3; }
        {   // (this frame's: mcycle when `items` were written, i.e. read items - 1, as a rule 141 reads into the next block;
            // its group there: reads 0 .. 31 of a block, then 30 at a time between the long spacings)
            const uint32_t p_ = h->items - h->first - h->k - 1;
            if (!h->nu && p_ < 4000) {
                const int g0_ = p_ < 32 ? 0 : 32 + 30 * (int)((p_ - 32) / 30), g1_ = p_ < 32 ? 31 : g0_ + 29;
                St.R[St.ns] = h->items - 1; St.mc[St.ns] = tb->mc_p; St.ga[St.ns] = (int8_t)(g0_ - (int)p_); St.gb[St.ns] = (int8_t)(g1_ - (int)p_); St.ty[St.ns] = 2; St.ns++;
            }
        }
    }
    int n = n0, qs = -1, es = 0; float tbs = 0, Tfs = 0; int32_t rs = 0;
    // (runs of records without a restart: their times as float steps from the run's first, which is exact in double.
    // A run after the first starts at a conf 0, i.e. with a restart: only the last run is left in buf, from npre on)
    for (int q = 0; q < o.n && n < cap; ) {
        if (!W.have || o.conf[q] == 0 || NAT(q) <= W.nat_last || NAT(q) - W.nat_last > 4096) {
            // (a fresh start, after lost frames or a restart: the mapping from the reads' own time; the grid fills between)
            if (edbg) fprintf(stderr, "dmaw restart: have %d conf %d nat %lld last %lld q %d\n", W.have, o.conf[q], (long long)NAT(q), (long long)W.nat_last, q);
            // (after lost frames - a block gap: the decoder stalled behind a display mode change, 2026-12-05 - the axis
            // goes on at its offset from the model (W.e) and its period: from the model's own place it came back 1700 -
            // 1760 cycles (36 - 37 grid samples) off over a 400-frame gap (zi43_w4), the pulse past the fade's 2 us and
            // looked at again. ARDSP_DMAW_GAPKEEP=0: as before)
            static int gk = -1; if (gk < 0) gk = getenv("ARDSP_DMAW_GAPKEEP") ? atoi(getenv("ARDSP_DMAW_GAPKEEP")) : 1;
            const int keep = gk && W.have && tb->w4_lost && !tb->w4_seed; const double Tk = W.Tn, ek = W.e;
            W.nat0 = NAT(q); W.t0 = rd + (double)(o.src0 + (dmaw_mt ? dmaw_mrq[q] : q)) * T - (tb->w4_seed ? tb->w4_seed_off : 0); W.Tn = dmaw_tnf; W.have = 1; W.e = 0; ST_RESET(St);
            if (keep) { W.t0 -= ek; W.Tn = Tk; W.e = ek; }
            tb->w4_seed = 0;
            n = 0; pl->npre = 0;
        }
        // (the run: up to the next conf 0, the only place a step can be over 256 or the count restart)
        const int em = q + (cap - n) < o.n ? q + (cap - n) : o.n;
        const uint8_t *z0 = em > q + 1 ? memchr(o.conf + q + 1, 0, (size_t)(em - q - 1)) : NULL; const int e = z0 ? (int)(z0 - o.conf) : em;
        const float tb_ = (float)(W.t0 + (double)(NAT(q) - W.nat0) * W.Tn - (double)t0), Tf = (float)W.Tn;
        if (buf + n != o.xp + q) memmove(buf + n, o.xp + q, sizeof(uint16_t) * (size_t)(e - q));   // (dtl4 wrote them at buf + n0)
        const int32_t r = e - q - 1 + dmaw_bsum(o.gap + q + 1, e - q - 1);   // (the run's last record's native index less its first's)
        qs = q; es = e; tbs = tb_; Tfs = Tf; rs = r; au_ns = NAT(q);
        n += e - q; W.nat_last = o.nat0 + rq + r; q = e;
        if (q < o.n) rq += r + 1 + o.gap[q];
    }
    if (qs >= 0) {                                                     // (the run in buf[npre .. n))
        const int np = pl->npre, p = n < DMA_PRE ? n : DMA_PRE, G0 = 4 * (np + 1);
        if (n - p > np && G0 + (n - np) <= 4 * (n - p)) {
            uint8_t *gb = (uint8_t *)tt + G0;                          // (gap of buf[i], i >= npre: gb[i - npre])
            memcpy(gb, o.gap + qs, (size_t)(es - qs));
            tt[np] = tbs;
            int32_t r = rs; for (int i = n - 1; i >= n - p; i--) { tt[i] = tbs + (float)r * Tfs; r -= 1 + gb[i - np]; }
            pl->w4c = 1; pl->w4tb = tbs; pl->w4tf = Tfs;
        } else {
            int32_t r = 0;
            for (int c0 = qs; c0 < es; c0 += 256) {                     // (in pieces: the running sums, then the times vectorised)
                const int c1 = es - c0 < 256 ? es : c0 + 256; int32_t rr[256];
                for (int i = c0; i < c1; i++) { if (i > qs) r += 1 + o.gap[i]; rr[i - c0] = r; }
                for (int i = c0; i < c1; i++) tt[np + i - qs] = tbs + (float)rr[i - c0] * Tfs;
            }
        }
    }
    pl->Tn = (float)W.Tn;
    if (qs >= 0 && !dmaw_mt) dmau_plan(pl, pl->npre > 0, au_ns, W.nat_last);   // (sound: this frame's stretch of the native count)
    if (h->nu && qs >= 0) {   // (level 4: buf's reads are consecutive from r0; the chain of each, from the units' first reads)
        const int64_t r0 = o.src0 + qs - pl->npre, r1 = r0 + n; int ns = 0;
        int best = -1; for (int q = 0; q < 8 && q < tb->ub_n; q++) { const int i = (tb->ub_n - 1 - q) & 7; if (tb->ub_r[i] <= r0) { best = i; break; } }
        pl->seg_i[0] = 0; pl->seg_c[0] = best >= 0 ? tb->ub_c[best] : 0; ns = 1;
        for (int q = (tb->ub_n < 8 ? tb->ub_n : 8) - 1; q >= 0 && ns < 6; q--) {
            const int i = (tb->ub_n - 1 - q) & 7;
            if (tb->ub_r[i] > r0 && tb->ub_r[i] < r1 && tb->ub_c[i] != pl->seg_c[ns - 1]) { pl->seg_i[ns] = (int16_t)(tb->ub_r[i] - r0); pl->seg_c[ns] = tb->ub_c[i]; ns++; }
        }
        pl->nseg = ns;
    }
    {
        double e = 0; int c = 0; int32_t a = 0;
        for (int q = 0; q < o.n; q += 64) {
            if (q) a += 64 + dmaw_bsum(o.gap + q - 63, 64);           // (record q's native index less record 0's)
            e += rd + (double)(o.src0 + (dmaw_mt ? dmaw_mrq[q] : q)) * T - (W.t0 + (double)(o.nat0 + a - W.nat0) * W.Tn); c++;
        }
        if (c) {
            e /= c; W.e = e;
            // (re-base at the last record, so that a new period applies from here on and nothing before moves)
            W.t0 += (double)(W.nat_last - W.nat0) * W.Tn; W.nat0 = W.nat_last;
            if (fabs(e) > 100000.0) { W.t0 += e; W.Tn = dmaw_tnf; e = 0; ST_RESET(St); }
            else {
                static double g1 = -1; if (g1 < 0) g1 = getenv("ARDSP_DMAW_TG") ? 1.0 / atof(getenv("ARDSP_DMAW_TG")) : 1.0 / 16384;
                const double span = (double)(o.n - 1 + dmaw_bsum(o.gap + 1, o.n - 1)) + 1.0;   // (the last record's less the first's, + 1)
                // (steered by the exact stamp where there is one: the frame stamps' read-time model smooths the sweep
                // steps' longer frames into its period and runs from a right count by ~4 cycles a frame between them)
                // (level 4: no steering from the read-count model: its one period a read is wrong by 1.4 % in B units and by
                //  the long gaps after them, and the native count is exact on its own (the reads' clock is the radio's);
                //  measured: the oracle's edges 43 ns sd with it, 2.3 without. A unit-aware stamp check is the full fix)
                // (the stamp's residual at its own gain, 1/256 a frame: at g1 the axis drifted from the stamps by ~0.3
                //  cycles a field (live36_fix: -1 -> -10 cycles over 12000 frames), so the residual reached half a native
                //  sample every ~50 fields, and the count fix at the next sweep step rounded to the wrong whole native
                //  (true -3.02 taken as -4 from a residual of -9.3): the picture moved a native sample (0.6 px, 1.2 px on
                //  the screen) for 1 - 4 fields once or twice a second, the owner's "nudge" (2026-12-05). The stamps are good
                //  to a few cycles: 1/256 holds the residual within ~1.5 cycles and moves the axis by a thousandth of a
                //  cycle a frame; the period follows at the same loop's rate, so a steadier drift leaves no lag. ARDSP_DMAW_STG=N: 1/N;
                //  0: g1 as before)
                static double gs = -1; if (gs < 0) { const char *v_ = getenv("ARDSP_DMAW_STG"); gs = v_ ? (atof(v_) > 0 ? 1.0 / atof(v_) : 0) : 1.0 / 256; }
                const double es = St.got ? St.dl : h->nu ? 0.0 : e;
                const double gt = St.got && gs > 0 ? gs : g1;                // (critically damped as before: the period too)
                W.t0 += gt * es; W.Tn += 0.25 * gt * gt * es / span;
                if (W.Tn < 0.999 * dmaw_tnf) W.Tn = 0.999 * dmaw_tnf;
                if (W.Tn > 1.001 * dmaw_tnf) W.Tn = 1.001 * dmaw_tnf;
            }
        }
        pl->w4e = e;
        if (edbg) fprintf(stderr, "dmaw e %d %.1f Tn %.7f n %d nat %lld\n", ecnt++, c ? e : 0.0, W.Tn, o.n, (long long)o.nat0);
    }
#ifdef DMAW_PROF_SPLIT
    DPROF(19, "plan samples");
#endif
#undef NAT
    return n;
}

// ---- the output pass's passes over the native samples, eight int16 at a time. NEON intrinsics under V3_NEON, gcc's
// generic vectors otherwise (ARDSP_SCALAR, other machines): the same integer operations, so the same bits.
typedef int16_t dmaw_s8 __attribute__((vector_size(16)));
typedef uint16_t dmaw_u8 __attribute__((vector_size(16)));
typedef uint32_t dmaw_q4 __attribute__((vector_size(16)));      // (a block's running sums: R, I, E, W; mod 2^32)
#ifndef V3_NEON
static inline dmaw_s8 dmaw_ld8(const int16_t *p) { dmaw_s8 v; memcpy(&v, p, sizeof v); return v; }
static inline void dmaw_st8(int16_t *p, dmaw_s8 v) { memcpy(p, &v, sizeof v); }
static inline dmaw_s8 dmaw_hsub(dmaw_s8 a, dmaw_s8 b) { return (a >> 1) - (b >> 1) - (~a & b & 1); }   // ((a - b) >> 1, as vhsub)
static inline dmaw_s8 dmaw_hadd(dmaw_s8 a, dmaw_s8 b) { return (a >> 1) + (b >> 1) + (a & b & 1); }    // ((a + b) >> 1, as vhadd)
static inline dmaw_s8 dmaw_qrdmulh(dmaw_s8 a, dmaw_s8 b) {     // ((a b + 2^14) >> 15, as sqrdmulh away from -32768^2; x86: pmulhrsw)
    dmaw_s8 r; for (int l = 0; l < 8; l++) r[l] = (int16_t)(((((int32_t)a[l] * b[l]) >> 14) + 1) >> 1);
    return r;
}
typedef int32_t dmaw_i4 __attribute__((vector_size(16)));
// (pairs of int16 lanes widened and summed, as vpaddl; their squares summed; pairs of two int32x4, as vpaddq)
static inline dmaw_i4 dmaw_paddl(dmaw_s8 a) { const dmaw_i4 x = (dmaw_i4)a; return (x >> 16) + ((x << 16) >> 16); }
static inline dmaw_i4 dmaw_psq(dmaw_s8 a) { const dmaw_i4 x = (dmaw_i4)a, o = x >> 16, e = (x << 16) >> 16; return o * o + e * e; }
static inline dmaw_i4 dmaw_padd(dmaw_i4 a, dmaw_i4 b) { return __builtin_shufflevector(a, b, 0, 2, 4, 6) + __builtin_shufflevector(a, b, 1, 3, 5, 7); }
#endif
// tracking value (the 357 ns box: 1/2, 1 x 7, 1/2 natives, on g >> 4: vt = 16 x the box + 8, which is the box of g
// + 1/2 unit), read mask (nine read in a row up to native + 4), chroma band (g - vt) / 2 where read; natives t = 0 ..
// nt - 1 of g
// click repair's full rule at step q (dmaw_work): the median of the up to four valid steps around (two before, already
// repaired, two after); a step far from it, or a z step (cz), takes the alias nearest it if that is near (z: always)
static inline void dmaw_click1(int16_t *f, uint8_t *stv, const uint8_t *kk, const uint8_t *cz, int n, int q, float big, float near, int *lastc) {
    float vb[4]; int nv = 0;
    for (int d = -2; d <= 2; d++) { const int j = q + d; if (d && j >= 1 && j < n && stv[j]) vb[nv++] = (float)f[j]; }
    if (nv < 2) { if (kk[q] == 3) { stv[q] = 0; *lastc = q; } return; }
    for (int a_ = 1; a_ < nv; a_++) { const float t = vb[a_]; int b_ = a_ - 1; while (b_ >= 0 && vb[b_] > t) { vb[b_ + 1] = vb[b_]; b_--; } vb[b_ + 1] = t; }
    const float pr = nv & 1 ? vb[nv >> 1] : 0.5f * (vb[(nv >> 1) - 1] + vb[nv >> 1]);
    const float P = 32768.0f / (float)kk[q], x = (float)f[q], dv_ = x - pr; const int fz = cz[q];
    if (__builtin_expect(dmaw_prov_v > 0, 0) && dmaw_prov_d < 0) {   // (specks study)
        const float r_ = dv_ / P, n_ = floorf(r_ + 0.5f);
        if (fz && n_ == 0.0f && fabsf(r_) > dmaw_prov_r) dmaw_pst[q] |= 2;
        if ((fz || fabsf(x - P * n_ - pr) < near * P) && n_ != 0.0f) dmaw_pst[q] |= fz ? 1 : 2;
    }
    if (!fz && fabsf(dv_) <= big * P) return;
    const float alt = x - P * floorf(dv_ / P + 0.5f);
    if (fz || fabsf(alt - pr) < near * P) { const int32_t a_ = (int32_t)lrintf(alt); f[q] = (int16_t)(a_ < -32768 ? -32768 : a_ > 32767 ? 32767 : a_); *lastc = q; }
}
static inline void dmaw_boxpass(const int16_t *g, const uint16_t *rl, int nt, int16_t *vt, int16_t *hr, int16_t *ok) {
    for (int t = 0; t < nt; t += 8) {
        const int16_t *G = g + t;
#ifdef V3_NEON
        const int16x8_t s7 = vaddq_s16(vaddq_s16(vaddq_s16(vshrq_n_s16(vld1q_s16(G - 3), 4), vshrq_n_s16(vld1q_s16(G - 2), 4)),
                                                 vaddq_s16(vshrq_n_s16(vld1q_s16(G - 1), 4), vshrq_n_s16(vld1q_s16(G), 4))),
                                       vaddq_s16(vaddq_s16(vshrq_n_s16(vld1q_s16(G + 1), 4), vshrq_n_s16(vld1q_s16(G + 2), 4)), vshrq_n_s16(vld1q_s16(G + 3), 4)));
        const int16x8_t v_ = vaddq_s16(vaddq_s16(vaddq_s16(s7, s7), vaddq_s16(vshrq_n_s16(vld1q_s16(G - 4), 4), vshrq_n_s16(vld1q_s16(G + 4), 4))), vdupq_n_s16(8));
        const int16x8_t k_ = vreinterpretq_s16_u16(vcgeq_u16(vld1q_u16(rl + t + 4), vdupq_n_u16(9)));
        vst1q_s16(vt + t, v_); vst1q_s16(ok + t, k_); vst1q_s16(hr + t, vandq_s16(vhsubq_s16(vld1q_s16(G), v_), k_));
#else
        const dmaw_s8 s7 = (((dmaw_ld8(G - 3) >> 4) + (dmaw_ld8(G - 2) >> 4)) + ((dmaw_ld8(G - 1) >> 4) + (dmaw_ld8(G) >> 4)))
                         + (((dmaw_ld8(G + 1) >> 4) + (dmaw_ld8(G + 2) >> 4)) + (dmaw_ld8(G + 3) >> 4));
        const dmaw_s8 v_ = (s7 + s7) + ((dmaw_ld8(G - 4) >> 4) + (dmaw_ld8(G + 4) >> 4)) + 8;
        dmaw_u8 r_; memcpy(&r_, rl + t + 4, sizeof r_);
        const dmaw_s8 k_ = (dmaw_s8)(r_ >= 9);
        dmaw_st8(vt + t, v_); dmaw_st8(ok + t, k_); dmaw_st8(hr + t, dmaw_hsub(dmaw_ld8(G), v_) & k_);
#endif
    }
}
// chroma: y = [1 2 1] / 4 of the band where three are read; its products with the subcarrier (Q15, amplitude 32000,
// conjugate: (cos, -sin); turned by eight natives a step) R, I, its energy E = ((y + 2) >> 2)^2, the read count W (as
// -1 each), summed by blocks of four natives, running sums mod 2^32: BP[b] = blocks 0 .. b - 1. CRo, CIo (detail mode 5's
// comb, else NULL): the products R, I per native as well
static inline void dmaw_chromapass(const int16_t *hr, const int16_t *ok, int nl, const int16_t *zr0, const int16_t *zi0, int16_t rr, int16_t ri, dmaw_q4 *BP,
                                   int16_t *restrict CRo, int16_t *restrict CIo) {
    const dmaw_q4 z4 = {0, 0, 0, 0}; BP[0] = z4;
#ifdef V3_NEON
    int16x8_t zr = vld1q_s16(zr0), zi = vld1q_s16(zi0); const int16x8_t vr = vdupq_n_s16(rr), vi = vdupq_n_s16(ri);
    uint32x4_t acc = vdupq_n_u32(0);
    for (int t = 0; t < nl; t += 8) {
        const int16x8_t k3 = vandq_s16(vandq_s16(vld1q_s16(ok + t - 1), vld1q_s16(ok + t)), vld1q_s16(ok + t + 1));
        const int16x8_t y = vandq_s16(vhaddq_s16(vhaddq_s16(vld1q_s16(hr + t - 1), vld1q_s16(hr + t + 1)), vld1q_s16(hr + t)), k3);
        const int16x8_t R = vqrdmulhq_s16(y, zr), I = vqrdmulhq_s16(y, zi), y2 = vrshrq_n_s16(y, 2);
        if (CRo) { vst1q_s16(CRo + t, R); vst1q_s16(CIo + t, I); }
        const int32x4_t RI = vpaddq_s32(vpaddlq_s16(R), vpaddlq_s16(I));
        const int32x4_t EW = vpaddq_s32(vpaddq_s32(vmull_s16(vget_low_s16(y2), vget_low_s16(y2)), vmull_high_s16(y2, y2)), vpaddlq_s16(k3));
        acc = vaddq_u32(acc, vreinterpretq_u32_s32(vuzp1q_s32(RI, EW))); vst1q_u32((uint32_t *)&BP[(t >> 2) + 1], acc);
        acc = vaddq_u32(acc, vreinterpretq_u32_s32(vuzp2q_s32(RI, EW))); vst1q_u32((uint32_t *)&BP[(t >> 2) + 2], acc);
        const int16x8_t nr = vsubq_s16(vqrdmulhq_s16(zr, vr), vqrdmulhq_s16(zi, vi));
        zi = vaddq_s16(vqrdmulhq_s16(zr, vi), vqrdmulhq_s16(zi, vr)); zr = nr;
    }
#else
    dmaw_s8 zr = dmaw_ld8(zr0), zi = dmaw_ld8(zi0); const dmaw_s8 vr = {rr, rr, rr, rr, rr, rr, rr, rr}, vi = {ri, ri, ri, ri, ri, ri, ri, ri};
    dmaw_q4 acc = z4;
    for (int t = 0; t < nl; t += 8) {
        const dmaw_s8 k3 = dmaw_ld8(ok + t - 1) & dmaw_ld8(ok + t) & dmaw_ld8(ok + t + 1);
        const dmaw_s8 y = dmaw_hadd(dmaw_hadd(dmaw_ld8(hr + t - 1), dmaw_ld8(hr + t + 1)), dmaw_ld8(hr + t)) & k3;
        const dmaw_s8 R = dmaw_qrdmulh(y, zr), I = dmaw_qrdmulh(y, zi), y2 = (y >> 2) + ((y >> 1) & 1);
        if (CRo) { dmaw_st8(CRo + t, R); dmaw_st8(CIo + t, I); }
        const dmaw_i4 RI = dmaw_padd(dmaw_paddl(R), dmaw_paddl(I)), EW = dmaw_padd(dmaw_psq(y2), dmaw_paddl(k3));
        acc += (dmaw_q4)__builtin_shufflevector(RI, EW, 0, 2, 4, 6); BP[(t >> 2) + 1] = acc;
        acc += (dmaw_q4)__builtin_shufflevector(RI, EW, 1, 3, 5, 7); BP[(t >> 2) + 2] = acc;
        const dmaw_s8 nr = dmaw_qrdmulh(zr, vr) - dmaw_qrdmulh(zi, vi);
        zi = dmaw_qrdmulh(zr, vi) + dmaw_qrdmulh(zi, vr); zr = nr;
    }
#endif
}
// luma: 24 Q14 taps on 24 int16 natives, the sum in int32 (|sum| < 2^30)
static inline int32_t dmaw_luma(const int16_t *h, const int16_t *x) {
#ifdef V3_NEON
    const int16x8_t h0 = vld1q_s16(h), h1 = vld1q_s16(h + 8), h2 = vld1q_s16(h + 16), x0 = vld1q_s16(x), x1 = vld1q_s16(x + 8), x2 = vld1q_s16(x + 16);
    int32x4_t a = vmull_s16(vget_low_s16(h0), vget_low_s16(x0)), b = vmull_high_s16(h0, x0);
    a = vmlal_s16(a, vget_low_s16(h1), vget_low_s16(x1)); b = vmlal_high_s16(b, h1, x1);
    a = vmlal_s16(a, vget_low_s16(h2), vget_low_s16(x2)); b = vmlal_high_s16(b, h2, x2);
    return vaddvq_s32(vaddq_s32(a, b));
#else
    int32_t s = 0; for (int j = 0; j < 2 * DMAW_L; j++) s += (int32_t)h[j] * x[j];
    return s;
#endif
}
#ifdef V3_NEON
// the same, its four partial sums (lanes added: dmaw_luma's sum, mod 2^32 as there)
static inline int32x4_t dmaw_luma4(const int16_t *h, const int16_t *x) {
    const int16x8_t h0 = vld1q_s16(h), h1 = vld1q_s16(h + 8), h2 = vld1q_s16(h + 16), x0 = vld1q_s16(x), x1 = vld1q_s16(x + 8), x2 = vld1q_s16(x + 16);
    int32x4_t a = vmull_s16(vget_low_s16(h0), vget_low_s16(x0)), b = vmull_high_s16(h0, x0);
    a = vmlal_s16(a, vget_low_s16(h1), vget_low_s16(x1)); b = vmlal_high_s16(b, h1, x1);
    a = vmlal_s16(a, vget_low_s16(h2), vget_low_s16(x2)); b = vmlal_high_s16(b, h2, x2);
    return vaddq_s32(a, b);
}
#endif
// chroma per window: the six blocks from block b (24 natives), for b = 0 .. nb - 1, four at a time (transposes from the
// blocks' rows); the coherence gate clamp((A / B - 0.2) 6.67, 0, 1) as clamp(6.67 A - 1.334 B, 0, B) / B, its 1 / w and
// the units (kc) in the one division. Floats, gcc's generic vectors for NEON and ARDSP_SCALAR alike (the same code, the
// same bits). BP must hold nb + 9 entries.
typedef float dmaw_f4 __attribute__((vector_size(16)));
// The gate's thresholds on the coherence ratio (a lone subcarrier tone gives 0.5): closed below lo, open from hi; default
// 0.2, 0.35. It holds back the colour where the band's energy is not one tone: noise, and luma detail in the band. It
// also takes colour from textured coloured surfaces (live36 chair: 21 % less than with 0.1, 0.25) and, on a weak
// signal, from the burst before the picture (the burst's gain control then lifts the colour: 1.04 - 1.07 x at 6 - 8 dB).
// ardsp_set_dma_chroma_gate / ARDSP_DMAW_GTH=lo,hi (hi <= lo: no gate). Read once a chunk by the workers (two floats,
// relaxed: a change lands within a frame).
static uint32_t dmaw_gka_u = 0x40d570a4u, dmaw_gkb_u = 0x3faac083u;   // (6.67f, 1.334f as bits: atomics on uint32)
static void dmaw_gate_set(float lo, float hi) {
    float a = 6.67f, b = 1.334f; uint32_t ua, ub;
    if (!(lo == 0.2f && hi == 0.35f)) { if (hi > lo) { a = 1.0f / (hi - lo); b = lo / (hi - lo); } else { a = 1e9f; b = 0; } }   // (the default: the old constants, bit for bit)
    memcpy(&ua, &a, 4); memcpy(&ub, &b, 4);
    __atomic_store_n(&dmaw_gkb_u, ub, __ATOMIC_RELAXED); __atomic_store_n(&dmaw_gka_u, ua, __ATOMIC_RELAXED);
}
static void dmaw_gate_init(void) {
    static int done; if (__atomic_load_n(&done, __ATOMIC_ACQUIRE)) return;
    const char *e = getenv("ARDSP_DMAW_GTH"); float lo, hi;
    if (e && sscanf(e, "%f,%f", &lo, &hi) == 2) dmaw_gate_set(lo, hi);
    __atomic_store_n(&done, 1, __ATOMIC_RELEASE);
}
// (CW: blocks a window, 6 (24 natives, 1.07 us at 22.4 MS/s); the matched rate's 4 (16 natives, 0.97 us at 16.43): dmaw_work)
static inline __attribute__((always_inline)) void dmaw_gate(const dmaw_q4 *BP, int nb, float kg, float kc, float *CU, float *CV, const int CW) {
    typedef int32_t i4_ __attribute__((vector_size(16)));
    const dmaw_f4 one = {1, 1, 1, 1};
    for (int b = 0; b < nb; b += 4) {
        const dmaw_q4 d0 = BP[b + CW] - BP[b], d1 = BP[b + CW + 1] - BP[b + 1], d2 = BP[b + CW + 2] - BP[b + 2], d3 = BP[b + CW + 3] - BP[b + 3];
        const dmaw_q4 t0 = __builtin_shufflevector(d0, d1, 0, 4, 1, 5), t1 = __builtin_shufflevector(d0, d1, 2, 6, 3, 7);
        const dmaw_q4 t2 = __builtin_shufflevector(d2, d3, 0, 4, 1, 5), t3 = __builtin_shufflevector(d2, d3, 2, 6, 3, 7);
        const dmaw_f4 fr = __builtin_convertvector((i4_)__builtin_shufflevector(t0, t2, 0, 1, 4, 5), dmaw_f4);
        const dmaw_f4 fi = __builtin_convertvector((i4_)__builtin_shufflevector(t0, t2, 2, 3, 6, 7), dmaw_f4);
        const dmaw_f4 fe = __builtin_convertvector(__builtin_shufflevector(t1, t3, 0, 1, 4, 5), dmaw_f4);
        const dmaw_f4 fw = -__builtin_convertvector((i4_)__builtin_shufflevector(t1, t3, 2, 3, 6, 7), dmaw_f4);
        const dmaw_f4 A = fr * fr + fi * fi, B = kg * fw * fe, den = B * fw;
        dmaw_f4 num = 6.67f * A - 1.334f * B;
        num = (dmaw_f4)((i4_)num & (num > 0.0f));
        const i4_ mb = num > B; num = (dmaw_f4)(((i4_)B & mb) | ((i4_)num & ~mb));
        const i4_ ok = (fw >= (float)(2 * CW)) & (den > 0.0f);       // (twelve of the 24 read at least)
        const dmaw_f4 s_ = (dmaw_f4)((i4_)(num * kc / (dmaw_f4)(((i4_)den & ok) | ((i4_)one & ~ok))) & ok);
        const dmaw_f4 cu = fr * s_, cv = fi * s_;
        __builtin_memcpy(CU + b, &cu, sizeof cu); __builtin_memcpy(CV + b, &cv, sizeof cv);   // (not memcpy: _FORTIFY_SOURCE made it two library calls a step)
    }
}
// (other thresholds (ardsp_set_dma_chroma_gate): the same with ga A - gb B, a function of its own so that the default's
// code above, with its literals, is compiled as before (the A55's contraction of the two products depends on them))
static __attribute__((noinline)) void dmaw_gate_v(const dmaw_q4 *BP, int nb, float kg, float kc, float ga, float gb, float *CU, float *CV, const int CW) {
    typedef int32_t i4_ __attribute__((vector_size(16)));
    const dmaw_f4 one = {1, 1, 1, 1};
    for (int b = 0; b < nb; b += 4) {
        const dmaw_q4 d0 = BP[b + CW] - BP[b], d1 = BP[b + CW + 1] - BP[b + 1], d2 = BP[b + CW + 2] - BP[b + 2], d3 = BP[b + CW + 3] - BP[b + 3];
        const dmaw_q4 t0 = __builtin_shufflevector(d0, d1, 0, 4, 1, 5), t1 = __builtin_shufflevector(d0, d1, 2, 6, 3, 7);
        const dmaw_q4 t2 = __builtin_shufflevector(d2, d3, 0, 4, 1, 5), t3 = __builtin_shufflevector(d2, d3, 2, 6, 3, 7);
        const dmaw_f4 fr = __builtin_convertvector((i4_)__builtin_shufflevector(t0, t2, 0, 1, 4, 5), dmaw_f4);
        const dmaw_f4 fi = __builtin_convertvector((i4_)__builtin_shufflevector(t0, t2, 2, 3, 6, 7), dmaw_f4);
        const dmaw_f4 fe = __builtin_convertvector(__builtin_shufflevector(t1, t3, 0, 1, 4, 5), dmaw_f4);
        const dmaw_f4 fw = -__builtin_convertvector((i4_)__builtin_shufflevector(t1, t3, 2, 3, 6, 7), dmaw_f4);
        const dmaw_f4 A = fr * fr + fi * fi, B = kg * fw * fe, den = B * fw;
        dmaw_f4 num = ga * A - gb * B;
        num = (dmaw_f4)((i4_)num & (num > 0.0f));
        const i4_ mb = num > B; num = (dmaw_f4)(((i4_)B & mb) | ((i4_)num & ~mb));
        const i4_ ok = (fw >= (float)(2 * CW)) & (den > 0.0f);       // (twelve of the 24 read at least)
        const dmaw_f4 s_ = (dmaw_f4)((i4_)(num * kc / (dmaw_f4)(((i4_)den & ok) | ((i4_)one & ~ok))) & ok);
        const dmaw_f4 cu = fr * s_, cv = fi * s_;
        __builtin_memcpy(CU + b, &cu, sizeof cu); __builtin_memcpy(CV + b, &cv, sizeof cv);   // (not memcpy: _FORTIFY_SOURCE made it two library calls a step)
    }
}

// ---- weak-signal stage: the tracking filter (threshold extension; sessions/2026-12-06/range, py/thr59.py). In place of
// the click repair, on the wide stream at its own rate (22.4 MS/s). The steps' values as they came give a coarse
// track: the values low-passed by two boxes of DMAW_TKL steps (~21 natives, under 1 MHz). The reads are turned back
// by that track's phase, which leaves a slow signal (the video above the track's band, the subcarrier) around zero:
// there the natives not read are a straight line between the reads either side, and a [1 1 1] low-pass over the
// natives (+-3.7 MHz of noise against the channel filter's +-8.85) costs the video little. Each step's phase advance
// is then the track's own over the step plus the angle between its two filtered reads, which is small, so no alias
// has to be chosen for the two- and three-native steps and a noise click has to beat the narrow band's signal, not
// the wide one's. On recordings with noise added (py/addnoise.py, fcmp.py): luma PSNR +3.2 dB and a third of the
// sparkle at 6 dB C/N, +2.0 dB at 8, +1.5 at 10, +0.9 at 14, -0.5 at 20 (the [1 1 1] takes 3 dB of the subcarrier,
// which the colour's gain control gives back, and some of the finest luma), so it runs at low C/N only.
// ARDSP_DMAW_TRK: 0 never, 1 (AUTO) with the weak-signal decoder (pl->lowcn; ARDSP_DMAW_TKALL=1: at any level, with the
// lift: 30 - 50 % fewer specks at 26 - 33 dB, but on the box the workers have no room for it on every frame - the
// shedding then drops it on two frames in three and two cores sit at 0 % idle, specks 2026-12-06), 2 always.
// The track's input: a step the click pass would look at (cz: a three, or a two under w4z2, which may be the sync
// edge's or white's overshoot 11.2 MHz down) is put on the alias nearest the mean of the steps either side; a step
// without a value takes the one before.
#define DMAW_TKL 16
// (the setting: ardsp_set_dma_track, read by every worker a frame; ARDSP_DMAW_TRK set wins)
static int dmaw_trk_env = -2, dmaw_trk_set;
static int dmaw_trk(void) {
    if (dmaw_trk_env == -2) dmaw_trk_env = getenv("ARDSP_DMAW_TRK") ? atoi(getenv("ARDSP_DMAW_TRK")) : -1;
    return dmaw_trk_env >= 0 ? dmaw_trk_env : __atomic_load_n(&dmaw_trk_set, __ATOMIC_RELAXED);
}
static int dmaw_trk_all(void) { static int v = -1; if (v < 0) v = getenv("ARDSP_DMAW_TKALL") ? atoi(getenv("ARDSP_DMAW_TKALL")) != 0 : 0; return v; }
static int dmaw_trk_runs(int lowcn) { const int m = dmaw_trk(); return m >= 2 || (m == 1 && (lowcn || dmaw_trk_all())); }
int ardsp_dma_track_runs(int lowcn) { return dmaw_trk_runs(lowcn); }
void ardsp_set_dma_track(int mode) { __atomic_store_n(&dmaw_trk_set, mode < 0 ? 0 : mode > 2 ? 2 : mode, __ATOMIC_RELAXED); }
int ardsp_dma_track(void) { return dmaw_trk(); }
static unsigned long dmaw_trk_n; unsigned long ardsp_dma_track_frames(void) { return __atomic_load_n(&dmaw_trk_n, __ATOMIC_RELAXED); }
static int16_t dmaw_tk_cs[1024][2]; static int dmaw_tk_cs_ok;
static void dmaw_tk_init(void) {
    if (__atomic_load_n(&dmaw_tk_cs_ok, __ATOMIC_ACQUIRE)) return;
    for (int i = 0; i < 1024; i++) { const double a = 2.0 * M_PI * ((double)i + 0.5) / 1024.0; dmaw_tk_cs[i][0] = (int16_t)lrint(16384.0 * cos(a)); dmaw_tk_cs[i][1] = (int16_t)lrint(16384.0 * sin(a)); }
    __atomic_store_n(&dmaw_tk_cs_ok, 1, __ATOMIC_RELEASE);
}
#ifdef V3_NEON
// (the tracking filter's angle, eight steps from i: see dmaw_track)
static inline __attribute__((always_inline)) void dmaw_tk_ang8(const int16_t *restrict wrp, const int16_t *restrict wip, const uint8_t *restrict kk, const int16_t *restrict c16,
                                                              const uint8_t *restrict stv, int16_t *restrict f, const int i) {
    const float32x4_t C0 = vdupq_n_f32(827.565931f), C1 = vdupq_n_f32(-3011.1773f), C2 = vdupq_n_f32(10381.9652f), LO = vdupq_n_f32(8192.0f), HI = vdupq_n_f32(24576.0f), HF = vdupq_n_f32(0.5f);
    const uint32x4_t SM = vdupq_n_u32(0x80000000u); const uint16x8_t K1 = vdupq_n_u16(1), K2 = vdupq_n_u16(2), M1 = vdupq_n_u16(32768), M2 = vdupq_n_u16(16384), M3 = vdupq_n_u16(10923);
    const int16x8_t r1 = vld1q_s16(wrp + i), r0_ = vld1q_s16(wrp + i - 1), q1 = vld1q_s16(wip + i), q0 = vld1q_s16(wip + i - 1);
    int32x4_t re[2], im[2], fv[2];
    re[0] = vmlal_s16(vmull_s16(vget_low_s16(r1), vget_low_s16(r0_)), vget_low_s16(q1), vget_low_s16(q0));
    re[1] = vmlal_high_s16(vmull_high_s16(r1, r0_), q1, q0);
    im[0] = vmlsl_s16(vmull_s16(vget_low_s16(q1), vget_low_s16(r0_)), vget_low_s16(r1), vget_low_s16(q0));
    im[1] = vmlsl_high_s16(vmull_high_s16(q1, r0_), r1, q0);
    const uint16x8_t kv = vmovl_u8(vld1_u8(kk + i));
    const uint16x8_t mk = vbslq_u16(vceqq_u16(kv, K1), M1, vbslq_u16(vceqq_u16(kv, K2), M2, M3));
    const int16x8_t cv = vld1q_s16(c16 + i);
    for (int h = 0; h < 2; h++) {
        const float32x4_t X = vcvtq_f32_s32(re[h]), Y = vcvtq_f32_s32(im[h]), ax = vabsq_f32(X), ay = vabsq_f32(Y);
        const float32x4_t vq = vdivq_f32(vsubq_f32(ax, ay), vmaxq_f32(vaddq_f32(ax, ay), HF)), v2 = vmulq_f32(vq, vq);
        const float32x4_t t = vfmaq_f32(C2, vfmaq_f32(C1, v2, C0), v2);
        const float32x4_t pa = vbslq_f32(vcltzq_s32(re[h]), vfmaq_f32(HI, t, vq), vfmsq_f32(LO, t, vq));
        const int32x4_t an = vcvtq_s32_f32(vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(pa), vandq_u32(vreinterpretq_u32_f32(Y), SM))));
        const int32x4_t mh = vreinterpretq_s32_u32(h ? vmovl_high_u16(mk) : vmovl_u16(vget_low_u16(mk)));
        fv[h] = vaddq_s32(h ? vmovl_high_s16(cv) : vmovl_s16(vget_low_s16(cv)), vshrq_n_s32(vmulq_s32(an, mh), 16));
    }
    const uint16x8_t sv = vmovl_u8(vld1_u8(stv + i));
    vst1q_s16(f + i, vbslq_s16(vtstq_u16(sv, sv), vcombine_s16(vqmovn_s32(fv[0]), vqmovn_s32(fv[1])), vld1q_s16(f + i)));
}
#endif
static __attribute__((noinline)) void dmaw_track(struct dmaw_scratch *sc, const ardsp_dplan_t *pl, const uint16_t *restrict buf, int n, int n3, float FS) {
    // (v3: the same integers as the first version's whole-frame passes; the track in three small passes, the rest a
    // block of 256 reads at a time through all its stages, so that it stays in the A55's 32 KB L1: the whole-frame
    // version's ten arrays were 90 KB a worker and cost 240 us a frame on the box, against 135 for the click repair's rule.
    // v4 (tkfast, 2026-12-06): every pass NEON on the box (the same integers, and the angle the same float operations as
    // gcc makes of the plain C: the decodes are bit for bit those of v3, NEON and plain C alike), the phase's running sum
    // and its table look-ups eight at a time, the steps of three from the cz list. llvm-mca's A55 model: ~37 cycles a
    // read against v3's ~90, the rotation 30 -> 5, the angle 15 -> 12 (sessions/2026-12-06/tkfast))
    enum { L = DMAW_TKL, NS = DMA_MAXS + 4 * DMAW_TKL + 32, CH = 256 };
    static _Thread_local int16_t e_[NS] __attribute__((aligned(16))), b1_[NS] __attribute__((aligned(16))), c16_[NS] __attribute__((aligned(16)));
    const uint8_t *restrict kk = sc->k; int16_t *restrict f = sc->f; const uint8_t *restrict stv = sc->stv, *restrict cz = sc->cz;
    if (n < 4 * L || n > DMA_MAXS) return;
    dmaw_tk_init();
    // 1. the track's input e[2 L + i] for step i, L before step 1 and 2 L (+ 8: the NEON boxes read that far) after the
    // last as the ends' values. A cz step is put on the alias nearest the mean of its neighbours: (d + 8192) >> 14 whole
    // aliases (a two's, 2^14 units) = ((d >> 1) + 4096) >> 13 rounded, so int16 is enough; a three's (2 / 3 of a two's)
    // after, from the list of cz steps (k3)
    int16_t *restrict e = e_ + 2 * L, *restrict c16 = c16_ + 16;
    {
        int i = 2;
#ifdef V3_NEON
        for (; i + 8 <= n - 1; i += 8) {
            const int16x8_t x = vld1q_s16(f + i), nb = vhaddq_s16(vld1q_s16(f + i - 1), vld1q_s16(f + i + 1));
            const int16x8_t a = vshlq_n_s16(vrshrq_n_s16(vhsubq_s16(x, nb), 13), 14);   // (int16 wraps as the C's (int16_t) does)
            const uint16x8_t z = vmovl_u8(vld1_u8(cz + i));
            vst1q_s16(e + i, vsubq_s16(x, vandq_s16(a, vreinterpretq_s16_u16(vtstq_u16(z, z)))));
        }
#endif
        for (; i < n - 1; i++) {
            const int32_t x = f[i], nb = ((int32_t)f[i - 1] + f[i + 1]) >> 1, d = x - nb;
            e[i] = (int16_t)(x - ((((d + 8192) >> 14) << 14) & -(int32_t)(cz[i] != 0)));
        }
        for (int qi = 0; qi < n3; qi++) {                              // (a step of three: its own aliases, 2 / 3 of a two's)
            const int q = sc->k3[qi];
            if (kk[q] != 3 || q < 2 || q >= n - 1 || !cz[q]) continue;
            const int32_t x = f[q], nb = ((int32_t)f[q - 1] + f[q + 1]) >> 1, d = x - nb, q3 = (d * 3 + 16384) >> 15;
            e[q] = (int16_t)(x - ((q3 * 21845 + 1) >> 1));
        }
    }
    e[1] = f[1]; e[n - 1] = f[n - 1];
    { int i0 = 1; while (i0 < n && !stv[i0]) i0++;
      if (i0 >= n) return;
      e[0] = e[i0];
      int i = 1;
      for (; i + 8 <= n; i += 8) {                                     // (eight at a time where all eight have values)
          uint64_t w; __builtin_memcpy(&w, stv + i, 8);
          if (__builtin_expect(!((w - 0x0101010101010101ull) & ~w & 0x8080808080808080ull), 1)) continue;
          for (int l = i; l < i + 8; l++) if (!stv[l]) e[l] = e[l - 1];
      }
      for (; i < n; i++) if (!stv[i]) e[i] = e[i - 1]; }
    for (int j = 1; j <= 2 * L; j++) e[-j] = e[1];
    for (int j = 1; j <= 2 * L + 8; j++) e[n - 1 + j] = e[n - 1];
    e[0] = e[1];
    // 2. two boxes of L steps: b1[m] = sum of e[m - 8 .. m + 7] / 16, c16[i] = sum of b1[i - 7 .. i + 8] / 16 = the track at
    // step i in f's units (running sums; NEON: the difference of two prefix sums 16 apart, sixteen steps at a time as four
    // vectors whose own prefix sums are independent, then the carry; the same integers)
    { int16_t *restrict b1 = b1_ + 2 * L;
#ifdef V3_NEON
      const int32x4_t z = vdupq_n_s32(0);
      // (P[j] = sum of e[-2 L .. j]: b1[m] = P[m + 7] - P[m - 9], for P's sixteen j0 .. j0 + 15: m = j0 - 7 .. j0 + 8, P
      // 16 back the sixteen before (0 before e's start); b1 from -L - 7 on)
      int32x4_t p0 = z, p1 = z, p2 = z, p3 = z, cy = z;
      for (int j0 = -2 * L; j0 < n + L + 7; j0 += 16) {
          const int16x8_t ea = vld1q_s16(e + j0), eb = vld1q_s16(e + j0 + 8);
          int32x4_t x0 = vmovl_s16(vget_low_s16(ea)), x1 = vmovl_high_s16(ea), x2 = vmovl_s16(vget_low_s16(eb)), x3 = vmovl_high_s16(eb);
          x0 = vaddq_s32(x0, vextq_s32(z, x0, 3)); x1 = vaddq_s32(x1, vextq_s32(z, x1, 3)); x2 = vaddq_s32(x2, vextq_s32(z, x2, 3)); x3 = vaddq_s32(x3, vextq_s32(z, x3, 3));
          x0 = vaddq_s32(x0, vextq_s32(z, x0, 2)); x1 = vaddq_s32(x1, vextq_s32(z, x1, 2)); x2 = vaddq_s32(x2, vextq_s32(z, x2, 2)); x3 = vaddq_s32(x3, vextq_s32(z, x3, 2));
          x0 = vaddq_s32(x0, cy); x1 = vaddq_s32(x1, vdupq_laneq_s32(x0, 3)); x2 = vaddq_s32(x2, vdupq_laneq_s32(x1, 3)); x3 = vaddq_s32(x3, vdupq_laneq_s32(x2, 3)); cy = vdupq_laneq_s32(x3, 3);
          if (j0 > -2 * L) {
              vst1q_s16(b1 + j0 - 7, vcombine_s16(vshrn_n_s32(vsubq_s32(x0, p0), 4), vshrn_n_s32(vsubq_s32(x1, p1), 4)));
              vst1q_s16(b1 + j0 + 1, vcombine_s16(vshrn_n_s32(vsubq_s32(x2, p2), 4), vshrn_n_s32(vsubq_s32(x3, p3), 4)));
          }
          p0 = x0; p1 = x1; p2 = x2; p3 = x3;
      }
      // (Q[j] = sum of b1[-L .. j]: c16[i] = Q[i + 8] - Q[i - 8], for Q's j0 .. j0 + 15: i = j0 - 8 .. j0 + 7; c16 from -8 on)
      p0 = p1 = p2 = p3 = cy = z;
      for (int j0 = -L; j0 < n + 8; j0 += 16) {
          const int16x8_t ea = vld1q_s16(b1 + j0), eb = vld1q_s16(b1 + j0 + 8);
          int32x4_t x0 = vmovl_s16(vget_low_s16(ea)), x1 = vmovl_high_s16(ea), x2 = vmovl_s16(vget_low_s16(eb)), x3 = vmovl_high_s16(eb);
          x0 = vaddq_s32(x0, vextq_s32(z, x0, 3)); x1 = vaddq_s32(x1, vextq_s32(z, x1, 3)); x2 = vaddq_s32(x2, vextq_s32(z, x2, 3)); x3 = vaddq_s32(x3, vextq_s32(z, x3, 3));
          x0 = vaddq_s32(x0, vextq_s32(z, x0, 2)); x1 = vaddq_s32(x1, vextq_s32(z, x1, 2)); x2 = vaddq_s32(x2, vextq_s32(z, x2, 2)); x3 = vaddq_s32(x3, vextq_s32(z, x3, 2));
          x0 = vaddq_s32(x0, cy); x1 = vaddq_s32(x1, vdupq_laneq_s32(x0, 3)); x2 = vaddq_s32(x2, vdupq_laneq_s32(x1, 3)); x3 = vaddq_s32(x3, vdupq_laneq_s32(x2, 3)); cy = vdupq_laneq_s32(x3, 3);
          if (j0 > -L) {
              vst1q_s16(c16 + j0 - 8, vcombine_s16(vshrn_n_s32(vsubq_s32(x0, p0), 4), vshrn_n_s32(vsubq_s32(x1, p1), 4)));
              vst1q_s16(c16 + j0, vcombine_s16(vshrn_n_s32(vsubq_s32(x2, p2), 4), vshrn_n_s32(vsubq_s32(x3, p3), 4)));
          }
          p0 = x0; p1 = x1; p2 = x2; p3 = x3;
      }
#else
      int32_t s = 0;
      for (int j = -L - 8; j < -L + 8; j++) s += e[j];
      for (int m = -L; m < n + L; m++) { b1[m] = (int16_t)(s >> 4); s += e[m + 8] - e[m - 8]; }
      s = 0; for (int j = -7; j <= 8; j++) s += b1[j];
      for (int i = 0; i < n; i++) { c16[i] = (int16_t)(s >> 4); s += b1[i + 9] - b1[i - 7]; }
#endif
    }
    // 3 - 6, a block of reads at a time. Buffers: index j = read - (r0 - 2); the two reads and the filtered read before
    // the block are carried.
    // 3. the phase at each read: a native sample of step i turns 2 c + Wk1 + 32768 (2^-16 turn; the step values' own
    //    zero, dmaw_work's W1 / O1), k of them; kept in 2^-32, its top ten bits the table's place
    // 4. the reads turned back (I, Q less the DC in 1/4 LSB, the IQ correction: as dmaw_work's first pass); x 8
    // 5. the [1 1 1] over the natives at each read: the read and the natives either side, each a read or on the straight
    //    line to the next read (1 / k of the way; nothing across a longer step)
    // 6. each step: the angle between its filtered reads (dmaw_work's arithmetic), its value the track + the angle / (2 k)
    uint32_t csw[CH] __attribute__((aligned(16))); int16_t yr[CH + 16] __attribute__((aligned(16))), yi[CH + 16] __attribute__((aligned(16))), wr[CH + 16] __attribute__((aligned(16))), wi[CH + 16] __attribute__((aligned(16))), rq[CH + 24] __attribute__((aligned(16)));
    const uint32_t K32 = ((uint32_t)(int32_t)lrintf((pl->wtop / FS - 1.0f) * 65536.0f) + 32768u) << 16;
    uint32_t ph = 0;
    int32_t dI4 = (int32_t)lrintf(4.0f * pl->dI), dQ4 = (int32_t)lrintf(4.0f * pl->dQ); int sg = 0; const int32_t QA = (int32_t)lrintf(pl->qa * 32768.0f), QB = (int32_t)lrintf(pl->qb * 32768.0f);
    yr[0] = yr[1] = yi[0] = yi[1] = wr[0] = wi[0] = 0;
    for (int r0 = 0; r0 < n; r0 += CH) {
        const int r1 = r0 + CH < n ? r0 + CH : n, m = r1 - r0, last = r1 == n, o = r0 - 2;
        {   // (the phase's running sum and the table's (cos, sin) a read: eight steps' increments, then their sums, then the
            // eight look-ups, so that the in-order core waits on none of them; the same sums)
            const uint32_t *restrict tab = (const uint32_t *)dmaw_tk_cs; uint32_t *restrict cw = csw - r0;
            int i = r0;
            if (i == 0) { cw[0] = tab[ph >> 22]; i = 1; }
            for (; i + 8 <= r1; i += 8) {
                uint32_t d[8], p[8];
                for (int u = 0; u < 8; u++) d[u] = (uint32_t)kk[i + u] * (((uint32_t)(int32_t)c16[i + u] << 17) + K32);
                for (int u = 0; u < 8; u++) { ph += d[u]; p[u] = ph; }
                for (int u = 0; u < 8; u++) cw[i + u] = tab[p[u] >> 22];
            }
            for (; i < r1; i++) { ph += (uint32_t)kk[i] * (((uint32_t)(int32_t)c16[i] << 17) + K32); cw[i] = tab[ph >> 22]; }
        }
        for (int i0 = r0; i0 < r1; ) {
            while (sg < pl->nseg && pl->seg_i[sg] <= i0) { dI4 = (int32_t)lrintf(4.0f * pl->seg_dI[sg]); dQ4 = (int32_t)lrintf(4.0f * pl->seg_dQ[sg]); sg++; }
            const int i1 = sg < pl->nseg && pl->seg_i[sg] < r1 ? pl->seg_i[sg] : r1;
            const int16_t *restrict cs = (const int16_t *)csw - 2 * r0; int16_t *restrict yrp = yr - o, *restrict yip = yi - o;
            int i = i0;
#ifdef V3_NEON
            // (I4, Q4 and the IQ correction in int16, the products in int32 (vmull), the rounding shift as the C's: the same
            // values while the DC is under 1024 LSB and the correction under 0.5, i.e. always; else the C)
            if (dI4 >= -4096 && dI4 <= 4096 && dQ4 >= -4096 && dQ4 <= 4096 && QA >= -16384 && QA <= 16384 && QB >= -16384 && QB <= 16384) {
                const int16x8_t di = vdupq_n_s16((int16_t)dI4), dq = vdupq_n_s16((int16_t)dQ4), qa = vdupq_n_s16((int16_t)QA), qb = vdupq_n_s16((int16_t)QB), hm = vdupq_n_s16((int16_t)0xff00);
                for (; i + 8 <= i1; i += 8) {
                    const int16x8_t b = vreinterpretq_s16_u16(vld1q_u16(buf + i));
                    const int16x8_t I4 = vsubq_s16(vshrq_n_s16(vshlq_n_s16(b, 8), 6), di), Q4 = vsubq_s16(vshrq_n_s16(vandq_s16(b, hm), 6), dq);
                    const int32x4_t tl = vmlal_s16(vmull_s16(vget_low_s16(Q4), vget_low_s16(qa)), vget_low_s16(I4), vget_low_s16(qb)), th = vmlal_high_s16(vmull_high_s16(Q4, qa), I4, qb);
                    const int16x8_t Qc = vaddq_s16(Q4, vcombine_s16(vrshrn_n_s32(tl, 15), vrshrn_n_s32(th, 15)));
                    const int16x8x2_t c = vld2q_s16(cs + 2 * i);
                    const int32x4_t rl = vmlal_s16(vmull_s16(vget_low_s16(I4), vget_low_s16(c.val[0])), vget_low_s16(Qc), vget_low_s16(c.val[1]));
                    const int32x4_t rh = vmlal_high_s16(vmull_high_s16(I4, c.val[0]), Qc, c.val[1]);
                    const int32x4_t il = vmlsl_s16(vmull_s16(vget_low_s16(Qc), vget_low_s16(c.val[0])), vget_low_s16(I4), vget_low_s16(c.val[1]));
                    const int32x4_t ih = vmlsl_high_s16(vmull_high_s16(Qc, c.val[0]), I4, c.val[1]);
                    vst1q_s16(yrp + i, vcombine_s16(vshrn_n_s32(rl, 11), vshrn_n_s32(rh, 11)));
                    vst1q_s16(yip + i, vcombine_s16(vshrn_n_s32(il, 11), vshrn_n_s32(ih, 11)));
                }
            }
#endif
            for (; i < i1; i++) {
                const int32_t I4 = 4 * (int8_t)(buf[i] & 0xff) - dI4, Q4 = 4 * (int8_t)(buf[i] >> 8) - dQ4, Qc = Q4 + ((Q4 * QA + I4 * QB + 16384) >> 15);
                const int32_t c = cs[2 * i], s_ = cs[2 * i + 1];
                yrp[i] = (int16_t)((I4 * c + Qc * s_) >> 11); yip[i] = (int16_t)((Qc * c - I4 * s_) >> 11);
            }
            i0 = i1;
        }
        if (r0 == 0) { yr[0] = yr[1] = yr[2]; yi[0] = yi[1] = yi[2]; }
        if (last) { yr[m + 2] = yr[m + 1]; yi[m + 2] = yi[m + 1]; }
        const int wa = r0 ? r0 - 1 : 0, wb = last ? n : r1 - 1;                  // the reads filtered in this block
        {   // (rq of step i: between reads i - 1 and i; 0 for i 0 and n)
            const int ia = wa > 0 ? wa : 1, ib = wb < n ? wb : n - 1; int16_t *restrict rqp = rq - o;
            if (wa < ia) rqp[wa] = 0;
            if (wb > ib) rqp[wb] = 0;
            int i = ia;
#ifdef V3_NEON
            {   // (the two bytes of each k's value from a 16-entry table, 0 for k 0 and 4 up)
                static const uint8_t tl[16] = {0, 0x00, 0x00, 0x55}, th[16] = {0, 0x40, 0x20, 0x15};
                const uint8x16_t TL = vld1q_u8(tl), TH = vld1q_u8(th);
                for (; i + 16 <= ib + 1; i += 16) {
                    const uint8x16_t k = vld1q_u8(kk + i); uint8x16x2_t z; z.val[0] = vqtbl1q_u8(TL, k); z.val[1] = vqtbl1q_u8(TH, k);
                    vst2q_u8((uint8_t *)(rqp + i), z);
                }
            }
#endif
            for (; i <= ib; i++) { const int k = kk[i]; rqp[i] = (int16_t)(k == 1 ? 16384 : k == 2 ? 8192 : k == 3 ? 5461 : 0); }
        }
        {
            int j = wa - o; const int je = wb - o;
#ifdef V3_NEON
            // (the differences in int16: the reads turned back are within +-8192 (x 8 of an int8 pair), the result wraps as
            // the C's (int16_t) does)
            for (; j + 8 <= je; j += 8) {
                const int16x8_t ra = vld1q_s16(rq + j), rb = vld1q_s16(rq + j + 1);
                {   const int16x8_t a0 = vld1q_s16(yr + j), dm = vsubq_s16(vld1q_s16(yr + j - 1), a0), dp = vsubq_s16(vld1q_s16(yr + j + 1), a0);
                    const int32x4_t sl = vmlal_s16(vmull_s16(vget_low_s16(dm), vget_low_s16(ra)), vget_low_s16(dp), vget_low_s16(rb)), sh = vmlal_high_s16(vmull_high_s16(dm, ra), dp, rb);
                    vst1q_s16(wr + j, vaddq_s16(vmulq_n_s16(a0, 3), vcombine_s16(vshrn_n_s32(sl, 14), vshrn_n_s32(sh, 14)))); }
                {   const int16x8_t a0 = vld1q_s16(yi + j), dm = vsubq_s16(vld1q_s16(yi + j - 1), a0), dp = vsubq_s16(vld1q_s16(yi + j + 1), a0);
                    const int32x4_t sl = vmlal_s16(vmull_s16(vget_low_s16(dm), vget_low_s16(ra)), vget_low_s16(dp), vget_low_s16(rb)), sh = vmlal_high_s16(vmull_high_s16(dm, ra), dp, rb);
                    vst1q_s16(wi + j, vaddq_s16(vmulq_n_s16(a0, 3), vcombine_s16(vshrn_n_s32(sl, 14), vshrn_n_s32(sh, 14)))); }
            }
#endif
            for (; j < je; j++) {
                const int32_t a0 = yr[j], q0 = yi[j], ra = rq[j], rb = rq[j + 1];
                wr[j] = (int16_t)(3 * a0 + (((yr[j - 1] - a0) * ra + (yr[j + 1] - a0) * rb) >> 14));
                wi[j] = (int16_t)(3 * q0 + (((yi[j - 1] - q0) * ra + (yi[j + 1] - q0) * rb) >> 14));
            }
        }
        const int16_t *restrict wrp = wr - o, *restrict wip = wi - o;
        int i = wa > 1 ? wa : 1;
#ifdef V3_NEON
        // (sixteen at a time, the steps gcc's own vector loop over the C takes (its scalar tail is the C below, fused
        // otherwise); the float operations as gcc makes them of the C below with -ffast-math on the A55 (fused:
        // 16384 - (8192 + t vq) as 8192 - t vq, 16384 + (8192 + t vq) as 24576 + t vq), so the same bits; the angle's sign
        // by the imaginary part's sign bit before the truncating conversion; an >> 1 / >> 2 / x 10923 >> 16 as one product
        // by 32768 / 16384 / 10923; the clamp as the saturating narrow)
        for (; i + 16 <= wb; i += 16) { dmaw_tk_ang8(wrp, wip, kk, c16, stv, f, i); dmaw_tk_ang8(wrp, wip, kk, c16, stv, f, i + 8); }
#endif
        for (; i < wb; i++) {
            const int32_t re = (int32_t)wrp[i] * wrp[i - 1] + (int32_t)wip[i] * wip[i - 1], im = (int32_t)wip[i] * wrp[i - 1] - (int32_t)wrp[i] * wip[i - 1];
            const float X = (float)re, Y = (float)im, ax = fabsf(X), ay = fabsf(Y), den = ax + ay < 0.5f ? 0.5f : ax + ay;
            const float vq = (ax - ay) / den, v2 = vq * vq;
            const float ps = 8192.0f + vq * (10381.9652f + v2 * (-3011.1773f + v2 * 827.565931f)), pa = 16384.0f - (re < 0 ? -ps : ps);
            // (the conversion truncates, so (int)(-pa) = -(int)pa; an >> 1 = (an 32768) >> 16 and an >> 2 = (an 16384) >> 16:
            // one product, its factor by k)
            const int32_t a0 = (int32_t)pa, an = im < 0 ? -a0 : a0, k = kk[i], mk = k == 1 ? 32768 : k == 2 ? 16384 : 10923;
            const int32_t fv = c16[i] + ((an * mk) >> 16);
            const int32_t fc = fv < -32768 ? -32768 : fv > 32767 ? 32767 : fv;
            f[i] = (int16_t)(stv[i] ? fc : f[i]);
        }
        yr[0] = yr[m]; yr[1] = yr[m + 1]; yi[0] = yi[m]; yi[1] = yi[m + 1]; wr[0] = wr[m]; wi[0] = wi[m];
    }
}
// ---- the native fill (dmaw_work's step 3) as a generator: from record s->fi on, until the samples below `target` are
// final (s->last >= target) or the records end (then the tail is zeroed up to NU + 64). g and rl hold native j at
// [j - s->wb] (the work slides the window down as its output pass moves on: ARDSP_DMAW_FUSE). A sample below `last` is
// never written again: a step writes four from its first a (keeps k), the next step or a stretch's zeros start at last,
// and a stretch's straight line (written as the stretch is closed, from the samples either side, both final then) lies
// below the closing step's a.
typedef struct { int fi, a, last, run, ni, nvr, nb, wb, tail; } dmaw_fill_t;
static inline void dmaw_fill(dmaw_fill_t *s, struct dmaw_scratch *sc, const uint8_t *restrict kk, const int16_t *restrict f, const uint8_t *restrict stv,
                             const uint8_t *restrict v, int n, int NU, int curv, int br, int target) {
    int i = s->fi, a = s->a, last = s->last, run = s->run, ni = s->ni, nvr = s->nvr, nb = s->nb; const int wb = s->wb;
    int16_t *restrict g = sc->g; uint16_t *restrict rl = sc->rl;   // (native j at g[j - wb])
    while (i < n && last < target) {
        // (four steps at once where all four are valid and follow on: the same stores in the same order, the four
        // positions and run counts from one load of the k's, so the in-order core need not wait a step on the last)
        if (!curv && last == a && i + 4 <= n) {
            uint32_t s4; __builtin_memcpy(&s4, stv + i, 4);
            if (!((s4 - 0x01010101u) & ~s4 & 0x80808080u)) {        // (no zero byte)
                const int k0 = kk[i], k1 = kk[i + 1], k2 = kk[i + 2], k3 = kk[i + 3];
                const int a1 = a + k0, a2 = a1 + k1, a3 = a2 + k2;
                int r1 = run + k0; r1 = r1 > 60000 ? 60000 : r1; int r2 = r1 + k1; r2 = r2 > 60000 ? 60000 : r2; int r3 = r2 + k2; r3 = r3 > 60000 ? 60000 : r3;
                const uint64_t one = 0x0001000100010001ull, ramp = 0x0004000300020001ull;
                const uint64_t f0 = (uint64_t)(uint16_t)f[i] * one, f1 = (uint64_t)(uint16_t)f[i + 1] * one, f2 = (uint64_t)(uint16_t)f[i + 2] * one, f3 = (uint64_t)(uint16_t)f[i + 3] * one;
                const uint64_t q0 = (uint64_t)run * one + ramp, q1 = (uint64_t)r1 * one + ramp, q2 = (uint64_t)r2 * one + ramp, q3 = (uint64_t)r3 * one + ramp;
                __builtin_memcpy(g + a - wb, &f0, 8); __builtin_memcpy(rl + a - wb, &q0, 8);
                __builtin_memcpy(g + a1 - wb, &f1, 8); __builtin_memcpy(rl + a1 - wb, &q1, 8);
                __builtin_memcpy(g + a2 - wb, &f2, 8); __builtin_memcpy(rl + a2 - wb, &q2, 8);
                __builtin_memcpy(g + a3 - wb, &f3, 8); __builtin_memcpy(rl + a3 - wb, &q3, 8);
                run = r3 + k3; if (run > 60000) run = 60000;
                a = a3 + k3; last = a; i += 4; ni = 0;
                continue;
            }
        }
        const int k = kk[i];
        if (__builtin_expect(!stv[i], 0)) { a += k; ni++; nvr = v[i] & v[i - 1]; i++; continue; }   // (nvr: its reads valid)
        int gj = 0;                                                    // (a stretch closed here to be bridged: its first)
        if (__builtin_expect(last < a, 0)) {                                             // (not read: marked; listed if after a read one)
            for (int j = last; j < a; j++) { g[j - wb] = 0; rl[j - wb] = 0; }
            if (last > 1 && a - last <= DMAW_FILL) gj = last;
            if (br && ni == 1 && nvr && last > 1 && a - last >= 4 && a - last <= DMAW_BR && nb < DMAW_NB) { sc->bs[nb] = last; sc->be[nb] = a; nb++; sc->bs[nb] = sc->be[nb] = INT32_MAX; }
            run = 0;
        }
        if (__builtin_expect(curv, 0) && k == 2 && stv[i - 1] && i + 1 < n && stv[i + 1]) {   // (not taken by default: kept out of the loop's straight path)
            // (the frequency as a straight line through the steps around: slope from the neighbours' centres)
            const float sl = (float)(f[i + 1] - f[i - 1]) / (0.5f * (float)(kk[i] + kk[i + 1]) + 0.5f * (float)(kk[i - 1] + kk[i]));
            const int32_t g0 = (int32_t)lrintf((float)f[i] - 0.5f * sl), g1 = (int32_t)lrintf((float)f[i] + 0.5f * sl);
            g[a - wb] = (int16_t)(g0 < -32768 ? -32768 : g0 > 32767 ? 32767 : g0); g[a + 1 - wb] = (int16_t)(g1 < -32768 ? -32768 : g1 > 32767 ? 32767 : g1);
        } else { const uint64_t f4 = (uint64_t)(uint16_t)f[i] * 0x0001000100010001ull; memcpy(g + a - wb, &f4, 8); }
        const uint64_t r4 = (uint64_t)run * 0x0001000100010001ull + 0x0004000300020001ull; memcpy(rl + a - wb, &r4, 8);
        if (__builtin_expect(gj > 0, 0)) {                              // (a short stretch without a valid step: a straight line between the values either side, rl stays 0)
            const int32_t ga = g[gj - 1 - wb], d = g[a - wb] - ga, L = a - gj + 1;
            for (int t = gj; t < a; t++) g[t - wb] = (int16_t)(ga + d * (t - gj + 1) / L);
        }
        run += k; if (run > 60000) run = 60000;
        a += k; last = a; ni = 0; i++;
    }
    if (i >= n && !s->tail) { for (int j = last; j < NU + 64; j++) { g[j - wb] = 0; rl[j - wb] = 0; } s->tail = 1; }
    s->fi = i; s->a = a; s->last = last; s->run = run; s->ni = ni; s->nvr = nvr; s->nb = nb;
}
// slide the window down so that native lo is at g[0] (what lies below lo is not read again); what was written is moved
static inline void dmaw_slide(dmaw_fill_t *s, struct dmaw_scratch *sc, int lo, int NU) {
    if (lo <= s->wb) return;
    const int hi = s->tail ? NU + 64 : s->last + 4;
    if (hi > lo) { memmove(sc->g, sc->g + (lo - s->wb), sizeof(int16_t) * (size_t)(hi - lo)); memmove(sc->rl, sc->rl + (lo - s->wb), sizeof(uint16_t) * (size_t)(hi - lo)); }
    s->wb = lo;
}

// ---- work
// (detail mode 5) the comb's envelope at a grid sample: the chroma pass's products R, I (y x the subcarrier's conjugate,
// int16 per native, dmaw_chromapass) through a 3-native box and an 8-native box (the pair's nulls at 7.5 and 8.4 MHz hold
// the products' twice-subcarrier term, 7.16 MHz, under 2 %: it would otherwise alias onto the grid differently on each
// line, and the comb would not cancel it), between the integer centres linearly: one 12-tap integer kernel a grid
// phase p (dmaw_cmbk, 1/32 native weights, sum 768, from native t - 5 for the sample at native t), the sums exact in
// int32 (NEON and plain alike), normalised by the read natives' weight in the same kernel (W; at least 10 natives' worth,
// 320), turned to the ring's reference (ardsp.c cmb_line) and quantised in dmaw_cmb_q. (Before 2026-12-05 comb: float
// products a native, prefix sums and a scalar chain a sample: 35 cycles a native + 146 an output on the A55.)
static const int16_t dmaw_cmbk[DMAW_NP][16] __attribute__((aligned(16))) = {
    {16,48,80,96,96,96,96,96,80,48,16,0,0,0,0,0},{15,47,79,96,96,96,96,96,81,49,17,0,0,0,0,0},{14,46,78,96,96,96,96,96,82,50,18,0,0,0,0,0},
    {13,45,77,96,96,96,96,96,83,51,19,0,0,0,0,0},{12,44,76,96,96,96,96,96,84,52,20,0,0,0,0,0},{11,43,75,96,96,96,96,96,85,53,21,0,0,0,0,0},
    {10,42,74,96,96,96,96,96,86,54,22,0,0,0,0,0},{9,41,73,96,96,96,96,96,87,55,23,0,0,0,0,0},{8,40,72,96,96,96,96,96,88,56,24,0,0,0,0,0},
    {7,39,71,96,96,96,96,96,89,57,25,0,0,0,0,0},{6,38,70,96,96,96,96,96,90,58,26,0,0,0,0,0},{5,37,69,96,96,96,96,96,91,59,27,0,0,0,0,0},
    {4,36,68,96,96,96,96,96,92,60,28,0,0,0,0,0},{3,35,67,96,96,96,96,96,93,61,29,0,0,0,0,0},{2,34,66,96,96,96,96,96,94,62,30,0,0,0,0,0},
    {1,33,65,96,96,96,96,96,95,63,31,0,0,0,0,0},{0,32,64,96,96,96,96,96,96,64,32,0,0,0,0,0},{0,31,63,95,96,96,96,96,96,65,33,1,0,0,0,0},
    {0,30,62,94,96,96,96,96,96,66,34,2,0,0,0,0},{0,29,61,93,96,96,96,96,96,67,35,3,0,0,0,0},{0,28,60,92,96,96,96,96,96,68,36,4,0,0,0,0},
    {0,27,59,91,96,96,96,96,96,69,37,5,0,0,0,0},{0,26,58,90,96,96,96,96,96,70,38,6,0,0,0,0},{0,25,57,89,96,96,96,96,96,71,39,7,0,0,0,0},
    {0,24,56,88,96,96,96,96,96,72,40,8,0,0,0,0},{0,23,55,87,96,96,96,96,96,73,41,9,0,0,0,0},{0,22,54,86,96,96,96,96,96,74,42,10,0,0,0,0},
    {0,21,53,85,96,96,96,96,96,75,43,11,0,0,0,0},{0,20,52,84,96,96,96,96,96,76,44,12,0,0,0,0},{0,19,51,83,96,96,96,96,96,77,45,13,0,0,0,0},
    {0,18,50,82,96,96,96,96,96,78,46,14,0,0,0,0},{0,17,49,81,96,96,96,96,96,79,47,15,0,0,0,0}};
static inline void dmaw_cmb_dot(const int16_t *CR, const int16_t *CI, int t, int p, int32_t *dr, int32_t *di) {
    const int16_t *k = dmaw_cmbk[p], *r = CR + t - 5, *i = CI + t - 5; int32_t a = 0, b = 0;
    for (int j = 0; j < 12; j++) { a += (int32_t)k[j] * r[j]; b += (int32_t)k[j] * i[j]; }
    *dr = a; *di = b;
}
static inline int32_t dmaw_cmb_w(const int16_t *ok, int t, int p) {   // (the read weight: y is the chroma pass's where three are read)
    const int16_t *k = dmaw_cmbk[p]; int32_t w = 0;
    for (int j = 0; j < 12; j++) { const int n_ = t - 5 + j; w += k[j] & (ok[n_ - 1] & ok[n_] & ok[n_ + 1]); }
    return w;
}
// the whole cache lines within [a0, a1) allocated without reading them (DC ZVA: the caller overwrites every byte of them).
// The comb ring (2.2 MB) is never in a cache: each line written cost a read from DRAM first (the A55's write-allocate),
// ~40 cycles a grid sample. aarch64 with a 64-byte ZVA block allowed at EL0 (DCZID_EL0); elsewhere nothing.
#if defined(__aarch64__)
static int dmaw_zva_bs(void) {
    static int v = -1;
    if (v < 0) { uint64_t r; __asm__ volatile("mrs %0, dczid_el0" : "=r"(r)); v = (r >> 4) & 1 ? 0 : 4 << (r & 15); }
    return v;
}
static inline void dmaw_zva(void *a0, void *a1) {
    if (dmaw_zva_bs() != 64) return;
    for (uintptr_t q = ((uintptr_t)a0 + 63) & ~(uintptr_t)63, e = (uintptr_t)a1 & ~(uintptr_t)63; q < e; q += 64) __asm__ volatile("dc zva, %0" : : "r"(q) : "memory");
}
#else
static inline void dmaw_zva(void *a0, void *a1) { (void)a0; (void)a1; }
#endif
// "none" (-32768, 0) into the comb ring's pairs m0 .. m1 - 1
static inline void dmaw_cmb_none(int16_t *x2, int m0, int m1) { const uint32_t nn_ = 0x8000u; for (int m = m0; m < m1; m++) memcpy(x2 + 2 * m, &nn_, 4); }
// a chunk's comb sums: for each of its n grid samples at local native t (CT; -1: none) and phase p (CP) the 12-tap sums
// of R and I (CR, CI) and the read weight: 768 where the 22 natives the kernel and its [1 2 1] reach are all read (rl,
// the read run's length at each native), else counted (dmaw_cmb_w); 0 for none. NEON: four samples' sums at once.
static __attribute__((noinline)) void dmaw_cmb_sums(const int16_t *CR, const int16_t *CI, const int16_t *ok, const uint16_t *rl, const int16_t *CT, const uint8_t *CP, int n,
                                 int32_t *restrict Dr, int32_t *restrict Di, int32_t *restrict W) {
    for (int k = 0; k < n; k += 4) {
        int tq[4], pq[4];
        const int t0 = CT[k], t3 = CT[k + 3];
        if (t0 >= 0 && CT[k + 1] >= 0 && CT[k + 2] >= 0 && t3 >= 0 && rl[t3 + 11] >= 22 + t3 - t0) {   // (the usual case: all four read)
            for (int u = 0; u < 4; u++) { tq[u] = CT[k + u]; pq[u] = CP[k + u]; W[k + u] = 768; }
        } else
            for (int u = 0; u < 4; u++) {
                const int t = CT[k + u]; tq[u] = t < 0 ? 16 : t; pq[u] = t < 0 ? 0 : CP[k + u];   // (none: a harmless place, weight 0)
                W[k + u] = t < 0 ? 0 : rl[t + 11] >= 22 ? 768 : dmaw_cmb_w(ok, t, pq[u]);
            }
#ifdef V3_NEON
        int32x4_t sr[4], si[4];
        for (int u = 0; u < 4; u++) {
            const int16x8_t k0 = vld1q_s16(dmaw_cmbk[pq[u]]); const int16x4_t k1 = vld1_s16(dmaw_cmbk[pq[u]] + 8);
            const int16_t *const xr = CR + tq[u] - 5, *const xi = CI + tq[u] - 5;
            const int16x8_t r0 = vld1q_s16(xr), i0_ = vld1q_s16(xi);
            int32x4_t a_ = vmull_s16(vget_low_s16(k0), vget_low_s16(r0)), b_ = vmull_high_s16(k0, r0);
            int32x4_t c_ = vmull_s16(vget_low_s16(k0), vget_low_s16(i0_)), d_ = vmull_high_s16(k0, i0_);
            a_ = vmlal_s16(a_, k1, vld1_s16(xr + 8)); c_ = vmlal_s16(c_, k1, vld1_s16(xi + 8));
            sr[u] = vaddq_s32(a_, b_); si[u] = vaddq_s32(c_, d_);
        }
        vst1q_s32(Dr + k, vpaddq_s32(vpaddq_s32(sr[0], sr[1]), vpaddq_s32(sr[2], sr[3])));
        vst1q_s32(Di + k, vpaddq_s32(vpaddq_s32(si[0], si[1]), vpaddq_s32(si[2], si[3])));
#else
        for (int u = 0; u < 4; u++) dmaw_cmb_dot(CR, CI, tq[u], pq[u], Dr + k + u, Di + k + u);
#endif
    }
}
// the chunk's sums into the comb ring x2 (pairs; n samples, the first nB turned by (Ar, Ai), the rest by (Br, Bi): the
// ring's reference and the units in one factor); W under 320: none (-32768, 0). Generic vectors, one function for every
// build (NEON == ARDSP_SCALAR)
static __attribute__((noinline)) void dmaw_cmb_q(int16_t *restrict x2, const int32_t *Dr, const int32_t *Di, const int32_t *W, int n, int nB,
                                                 float Ar, float Ai, float Br, float Bi) {
    typedef int32_t i4_ __attribute__((vector_size(16))); typedef uint32_t u4_ __attribute__((vector_size(16)));
    const i4_ one = {1, 1, 1, 1}, lo = {320, 320, 320, 320}, l4 = {0, 1, 2, 3}, sgn = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN};
    const i4_ m16 = {0xffff, 0xffff, 0xffff, 0xffff}, nn = {0x8000, 0x8000, 0x8000, 0x8000};   // (none: -32768, 0)
    const i4_ w768 = {768, 768, 768, 768}; const dmaw_f4 s768 = {1.0f / 768.0f, 1.0f / 768.0f, 1.0f / 768.0f, 1.0f / 768.0f};
    const dmaw_f4 h = {0.5f, 0.5f, 0.5f, 0.5f}, cl = {32767.0f, 32767.0f, 32767.0f, 32767.0f}, cn = -cl;
    const dmaw_f4 vAr = {Ar, Ar, Ar, Ar}, vAi = {Ai, Ai, Ai, Ai}, vBr = {Br, Br, Br, Br}, vBi = {Bi, Bi, Bi, Bi};
    dmaw_zva(x2, x2 + 2 * n);                                            // (every byte of x2[0 .. 2 n) written below)
    for (int k = 0; k < n; k += 4) {
        i4_ dr, di, w; memcpy(&dr, Dr + k, sizeof dr); memcpy(&di, Di + k, sizeof di); memcpy(&w, W + k, sizeof w);
        const i4_ ok = w >= lo, bb = (l4 + k) >= nB;
        const dmaw_f4 cr = (dmaw_f4)(((i4_)vBr & bb) | ((i4_)vAr & ~bb)), ci = (dmaw_f4)(((i4_)vBi & bb) | ((i4_)vAi & ~bb));
        const i4_ e = w != w768;                                       // (1 / w: a division only where a weight is not 768)
        const dmaw_f4 s = (e[0] | e[1] | e[2] | e[3]) ? 1.0f / __builtin_convertvector((w & ok) | (one & ~ok), dmaw_f4) : s768;
        const dmaw_f4 fr = __builtin_convertvector(dr, dmaw_f4), fi = __builtin_convertvector(di, dmaw_f4);
        dmaw_f4 er = (fr * cr - fi * ci) * s, ei = (fr * ci + fi * cr) * s;
        i4_ m_ = er > cl; er = (dmaw_f4)(((i4_)cl & m_) | ((i4_)er & ~m_)); m_ = er < cn; er = (dmaw_f4)(((i4_)cn & m_) | ((i4_)er & ~m_));
        m_ = ei > cl; ei = (dmaw_f4)(((i4_)cl & m_) | ((i4_)ei & ~m_)); m_ = ei < cn; ei = (dmaw_f4)(((i4_)cn & m_) | ((i4_)ei & ~m_));
        const i4_ qr = __builtin_convertvector(er + (dmaw_f4)((i4_)h | ((i4_)er & sgn)), i4_);   // (to nearest, halves away from 0)
        const i4_ qi = __builtin_convertvector(ei + (dmaw_f4)((i4_)h | ((i4_)ei & sgn)), i4_);
        const i4_ pk = (((qr & m16) | (i4_)((u4_)qi << 16)) & ok) | (nn & ~ok);
        if (k + 4 <= n) memcpy(x2 + 2 * k, &pk, sizeof pk); else memcpy(x2 + 2 * k, &pk, 4 * (size_t)(n - k));
    }
}
// (FS: the native rate, MHz: the tap's 22.4 a literal in its own copy (dmaw_work below), the matched rate's in another)
static inline __attribute__((always_inline)) int dmaw_work_t(struct ardsp_dscratch *sc0, const ardsp_dplan_t *pl, const uint16_t *buf, const float *tt, ardsp_smp_t *restrict out, const float FS) {
    dmaw_gate_init();
    static const ardsp_smp_t none = {0};
    const int n = pl->n, M = pl->m_pre + pl->m_main;
    for (int m = 0; m < pl->m_pre; m++) out[m] = none;
    // (detail mode 5: the comb's ring alongside the output, the envelope where the taps are mode 5's, else "none"
    // (-32768, 0); each value written once: the chunks write theirs (dmaw_cmb_q), the rest here or after the chunks)
    int16_t *cxo = NULL; double cmbA = 0, cmbB = 0; int64_t cxi0 = 0;
    if (pl->cx && pl->rb0) {
        cxi0 = pl->cxd ? pl->cxr : out - (const ardsp_smp_t *)pl->rb0;
        if (cxi0 >= 0 && cxi0 + (pl->cxd ? 0 : M) <= RING + RTAIL) {
            cxo = pl->cxd ? pl->cxd : pl->cx + 2 * cxi0;
            if (!pl->cmb || !pl->chroma) { dmaw_cmb_none(cxo, 0, M); cxo = NULL; }
            else { dmaw_cmb_none(cxo, 0, pl->m_pre); cmbA = fmod(pl->sc0 - pl->kap * (double)(cxi0 + pl->m_pre), 1.0); cmbB = fmod(cmbA + pl->kap * (double)RING, 1.0); }
        }
    }
    if (pl->hold || n < 16) { for (int m = pl->m_pre; m < M; m++) out[m] = none; if (cxo) dmaw_cmb_none(cxo, pl->m_pre, M); return M; }
    if (!sc0->w) sc0->w = calloc(1, sizeof(struct dmaw_scratch));
    struct dmaw_scratch *sc = sc0->w; if (!sc) return 0;
    DPROF0();
    const float Tn = pl->Tn, iTn = 1.0f / pl->Tn;                       // (the native period on the frame stamps' clock: dmaw_plan_samples)
    // ---- 1. records: power (for the receiver's off times), the phase advance of each step (an: 1/65536 turn), native
    // samples of each step (kk, from the times' steps). In integers as the timeline's evidence: I / Q less the DC in
    // 1/4 LSB, the IQ correction in Q15 (kept: without it the synthetic PAL 10 dB saturation 0.74 against 0.84), the
    // products in int32, their angle as dtl4's ang_s (atan2 from (|X| - |Y|) / (|X| + |Y|)); flat passes over chunks
    // of DMAW_AC that the compiler vectorises, the same arithmetic NEON and ARDSP_SCALAR.
    float *restrict a2 = sc0->a2; uint8_t *restrict kk = sc->k; int16_t *restrict an = sc->an;
    int NU; float tt0;                                                 // (buf[0]'s time)
    int16_t *restrict f = sc->f; uint8_t *restrict stv = sc->stv;
    const float wtop = pl->wtop, cw = wtop - 0.5f * FS, U = FS / 32768.0f;
    // (the chroma window: CWB blocks of four natives, its centre CWC natives on from its first block's start (less a half);
    // the matched rate's 4 blocks (0.97 us at 16.43 MS/s) where the tap's 22.4 has 6 (1.07 us); ARDSP_DMAW_CWB=3 .. 6)
    const int CWB = FS == 22.4f ? 6 : dmaw_cwb(), CWC = 2 * CWB - 2;
    stv[0] = 0; int n3 = 0;
    if (dmaw_fuse()) {
        // ---- (ARDSP_DMAW_FUSE, the default) 1 and 2 in one pass over chunks of DMAW_AC records, the same arithmetic in
        // the same order as the passes below (ARDSP_DMAW_FUSE=0): the steps' native samples (kk) first, for the whole
        // frame (from the gaps: 4 KB read, 4 KB written); then per chunk the samples (their power a2 and the IQ), the
        // receiver's off time (dma_valid's rule, its state carried from chunk to chunk), the phase advances (an) and the
        // step values (f), so that a2 and an stay in L1 (they were 24 KB a frame written and read back through the
        // shared cache, the box's limit); then the steps' validity (stv, cz: v of a record may still be cleared by the
        // off-time rule up to nback records later, so after all chunks).
        kk[0] = 0; int32_t su = 0;
        const int nt = pl->w4c ? pl->npre : n;
        for (int i = 1; i < nt; i++) {
            float q = (tt[i] - tt[i - 1]) * iTn + 0.5f; q = q < 0.0f ? 0.0f : q > 255.0f ? 255.0f : q;
            kk[i] = (uint8_t)(int32_t)q;
        }
        tt0 = nt > 0 ? tt[0] : pl->w4tb;
        if (pl->w4c) {
            const int np = pl->npre; const uint8_t *restrict gb = (const uint8_t *)(tt + np + 1);
            if (np > 0) { float q = (pl->w4tb - tt[np - 1]) * iTn + 0.5f; q = q < 0.0f ? 0.0f : q > 255.0f ? 255.0f : q; kk[np] = (uint8_t)(int32_t)q; }
            for (int i = np + 1; i < n; i++) { const int k_ = 1 + gb[i - np]; kk[i] = (uint8_t)(k_ > 255 ? 255 : k_); }
        }
        for (int i = 1; i < n; i++) su += kk[i];
        NU = su + 1;
#ifdef DMAW_PROF_SPLIT
        DPROF(7, "w4 a kk");
#endif
        if (NU > DMAW_NN) return 0;
        int32_t Wk[4] = {0, 0, 0, 0};
        for (int k = 1; k < 4; k++) { const float P = FS / (float)k; Wk[k] = (int32_t)lrintf((wtop / P - 1.0f) * 65536.0f); }
        float d1 = (pl->w4top1 - wtop) / U; d1 = d1 < 0.0f ? 0.0f : d1 > 16000.0f ? 16000.0f : d1;
        const int32_t O1 = (int32_t)lrintf(d1), W1 = Wk[1] + 2 * O1, W2 = Wk[2], W3 = Wk[3];
        int32_t dI4 = (int32_t)lrintf(4.0f * pl->dI), dQ4 = (int32_t)lrintf(4.0f * pl->dQ); int sg = 0; const int32_t QA = (int32_t)lrintf(pl->qa * 32768.0f), QB = (int32_t)lrintf(pl->qb * 32768.0f);
        // (the off-time rule of dma_valid, as there: records low for nlow in a row start an off time, which clears the
        // nback before and lasts until ngood in a row are strong again; sixteen at once where nothing can happen)
        const float rate = 400.0f / pl->T, a2rec = pl->a2rec, a2off = 0.5f * a2rec;
        const int nlow = (int)lrintf(0.69f * rate), ngood = (int)lrintf(1.84f * rate), nback = (int)lrintf(0.92f * rate), von = a2rec > 0;
        uint8_t *restrict vw = sc0->v; int rec = 0, lowrun = 0, good = 0;
        if (!von) memset(vw, 1, (size_t)n);
        int32_t xs[DMAW_AC + 1], ys[DMAW_AC + 1]; xs[0] = ys[0] = 0;
        float a2c[DMAW_AC] __attribute__((aligned(16))); int16_t anc[DMAW_AC] __attribute__((aligned(16)));
        for (int c0 = 0; c0 < n; c0 += DMAW_AC) {
            const int c = c0 + DMAW_AC < n ? DMAW_AC : n - c0; const uint16_t *restrict B = buf + c0;
            for (int i0 = 0; i0 < c; ) {   // (level 4: each chain's DC, pieces between the chain changes)
                while (sg < pl->nseg && pl->seg_i[sg] <= c0 + i0) { dI4 = (int32_t)lrintf(4.0f * pl->seg_dI[sg]); dQ4 = (int32_t)lrintf(4.0f * pl->seg_dQ[sg]); sg++; }
                const int i1 = sg < pl->nseg && pl->seg_i[sg] - c0 < c ? pl->seg_i[sg] - c0 : c;
                for (int i = i0; i < i1; i++) {
                    const int32_t I4 = 4 * (int8_t)(B[i] & 0xff) - dI4, Q4 = 4 * (int8_t)(B[i] >> 8) - dQ4, Qc = Q4 + ((Q4 * QA + I4 * QB + 16384) >> 15);
                    xs[i + 1] = I4; ys[i + 1] = Qc; a2c[i] = (float)(I4 * I4 + Qc * Qc) * (1.0f / 16);
                }
                i0 = i1;
            }
#ifdef DMAW_PROF_SPLIT
            DPROF(2, "w4 a samples");
#endif
            if (von) {
                if (c0 == 0) { int strong = 0; const int nn = n < 12 ? n : 12; for (int j = 0; j < nn; j++) strong += a2c[j] > a2rec; rec = strong < 5; }
                for (int li = 0; li < c; li++) {
                    const int i = c0 + li;
                    if (!rec && !(i & 15) && i + 16 <= n) {          // (c0 is a multiple of 16: the sixteen are in this chunk)
                        float lo = a2c[li]; for (int j = 1; j < 16; j++) lo = a2c[li + j] < lo ? a2c[li + j] : lo;
                        if (!(lo < a2off)) { lowrun = 0; __builtin_memset(vw + i, 1, 16); li += 15; continue; }
                    }
                    const float p = a2c[li]; int vi = 1;
                    if (p < a2off) {
                        if (++lowrun == nlow) { rec = 1; good = 0; for (int bk = 1; bk <= nback && i - bk >= 0; bk++) vw[i - bk] = 0; }
                    } else lowrun = 0;
                    if (rec) { if (p > a2rec) { if (++good >= ngood) rec = 0; } else good = 0; vi = 0; }
                    vw[i] = (uint8_t)vi;
                }
            }
#ifdef DMAW_PROF_SPLIT
            DPROF(8, "w4 dma_valid");
#endif
            for (int i = 0; i < c; i++) {
                const int32_t re = xs[i + 1] * xs[i] + ys[i + 1] * ys[i], im = ys[i + 1] * xs[i] - xs[i + 1] * ys[i];
                const float X = (float)re, Y = (float)im, ax = fabsf(X), ay = fabsf(Y), den = ax + ay < 0.5f ? 0.5f : ax + ay;
                const float vq = (ax - ay) / den, v2 = vq * vq;
                const float ps = 8192.0f + vq * (10381.9652f + v2 * (-3011.1773f + v2 * 827.565931f)), ph = 16384.0f - (re < 0 ? -ps : ps);
                anc[i] = (int16_t)(int32_t)(im < 0 ? -ph : ph);
            }
            xs[0] = xs[c]; ys[0] = ys[c];
#ifdef DMAW_PROF_SPLIT
            DPROF(6, "w4 a angles");
#endif
            for (int i = c0 ? 0 : 1; i < c; i++) {                      // (selects, no table: vectorised)
                const int32_t k = kk[c0 + i]; const uint32_t u = (uint16_t)(anc[i] - (k == 1 ? W1 : k == 2 ? W2 : W3));
                f[c0 + i] = (int16_t)(k == 1 ? (((int32_t)u - 32768) >> 1) + O1 : k == 2 ? (int32_t)(u >> 2) : (int32_t)((u * 21846u) >> 17) + 5461);
            }
        }
        DPROF(1, "w4 samples+angles");
        float z2 = (pl->w4z2 - cw) / U; z2 = z2 < -1.0f ? -1.0f : z2 > 16384.0f ? 16384.0f : z2;
        const int32_t Z2 = (int32_t)lrintf(z2);
        uint8_t *restrict cz = sc->cz;
        for (int i = 1; i < n; i++) {                                  // (the same values as below: f is fv, in int16's range)
            const int32_t k = kk[i], fv = f[i];
            const uint8_t sv = (uint8_t)(vw[i] & vw[i - 1] & ((uint32_t)(k - 1) < 3u));
            stv[i] = sv; cz[i] = (uint8_t)(sv & ((k == 3) | ((k == 2) & (fv < Z2))));
        }
        int i = 1;
        for (; i + 8 <= n; i += 8) {
            uint64_t a_; memcpy(&a_, cz + i, 8);
            if (a_) for (int l = 0; l < 8; l++) { sc->k3[n3] = (int16_t)(i + l); n3 += cz[i + l]; }
        }
        for (; i < n; i++) { sc->k3[n3] = (int16_t)i; n3 += cz[i]; }
    } else {
        {
            int32_t dI4 = (int32_t)lrintf(4.0f * pl->dI), dQ4 = (int32_t)lrintf(4.0f * pl->dQ); int sg = 0; const int32_t QA = (int32_t)lrintf(pl->qa * 32768.0f), QB = (int32_t)lrintf(pl->qb * 32768.0f);
            int32_t xs[DMAW_AC + 1], ys[DMAW_AC + 1]; xs[0] = ys[0] = 0;
            for (int c0 = 0; c0 < n; c0 += DMAW_AC) {
                const int c = c0 + DMAW_AC < n ? DMAW_AC : n - c0; const uint16_t *restrict B = buf + c0;
                for (int i0 = 0; i0 < c; ) {   // (level 4: each chain's DC, pieces between the chain changes)
                    while (sg < pl->nseg && pl->seg_i[sg] <= c0 + i0) { dI4 = (int32_t)lrintf(4.0f * pl->seg_dI[sg]); dQ4 = (int32_t)lrintf(4.0f * pl->seg_dQ[sg]); sg++; }
                    const int i1 = sg < pl->nseg && pl->seg_i[sg] - c0 < c ? pl->seg_i[sg] - c0 : c;
                    for (int i = i0; i < i1; i++) {
                        const int32_t I4 = 4 * (int8_t)(B[i] & 0xff) - dI4, Q4 = 4 * (int8_t)(B[i] >> 8) - dQ4, Qc = Q4 + ((Q4 * QA + I4 * QB + 16384) >> 15);
                        xs[i + 1] = I4; ys[i + 1] = Qc; a2[c0 + i] = (float)(I4 * I4 + Qc * Qc) * (1.0f / 16);
                    }
                    i0 = i1;
                }
#ifdef DMAW_PROF_SPLIT
                DPROF(2, "w4 a samples");
#endif
                for (int i = 0; i < c; i++) {
                    const int32_t re = xs[i + 1] * xs[i] + ys[i + 1] * ys[i], im = ys[i + 1] * xs[i] - xs[i + 1] * ys[i];
                    const float X = (float)re, Y = (float)im, ax = fabsf(X), ay = fabsf(Y), den = ax + ay < 0.5f ? 0.5f : ax + ay;
                    const float vq = (ax - ay) / den, v2 = vq * vq;
                    const float ps = 8192.0f + vq * (10381.9652f + v2 * (-3011.1773f + v2 * 827.565931f)), ph = 16384.0f - (re < 0 ? -ps : ps);
                    an[c0 + i] = (int16_t)(int32_t)(im < 0 ? -ph : ph);
                }
                xs[0] = xs[c]; ys[0] = ys[c];
#ifdef DMAW_PROF_SPLIT
                DPROF(6, "w4 a angles");
#endif
            }
            an[0] = 0; kk[0] = 0; int32_t su = 0;
            // (native samples of each step from the times; the run's times made here where the plan gave its gaps (w4c))
            const int nt = pl->w4c ? pl->npre : n;
            for (int i = 1; i < nt; i++) {
                float q = (tt[i] - tt[i - 1]) * iTn + 0.5f; q = q < 0.0f ? 0.0f : q > 255.0f ? 255.0f : q;
                kk[i] = (uint8_t)(int32_t)q;
            }
            tt0 = nt > 0 ? tt[0] : pl->w4tb;
            // (the run's steps straight from the timeline's gaps, k = 1 + gap, no times rebuilt: the same steps as the times'
            // rounded differences below, ~20 us a frame less on the A55; ARDSP_DMAW_KKGAP=0: the times as before)
            static int kkgap = -1; if (kkgap < 0) kkgap = getenv("ARDSP_DMAW_KKGAP") ? atoi(getenv("ARDSP_DMAW_KKGAP")) : 1;
            if (pl->w4c && kkgap) {
                const int np = pl->npre; const uint8_t *restrict gb = (const uint8_t *)(tt + np + 1);
                if (np > 0) { float q = (pl->w4tb - tt[np - 1]) * iTn + 0.5f; q = q < 0.0f ? 0.0f : q > 255.0f ? 255.0f : q; kk[np] = (uint8_t)(int32_t)q; }
                for (int i = np + 1; i < n; i++) { const int k_ = 1 + gb[i - np]; kk[i] = (uint8_t)(k_ > 255 ? 255 : k_); }
            } else if (pl->w4c) {
                const int np = pl->npre; const uint8_t *restrict gb = (const uint8_t *)(tt + np + 1); const float tb_ = pl->w4tb, Tf = pl->w4tf;
                float tp = np ? tt[np - 1] : 0; int32_t r = -1 - gb[0];  // (r: native samples from the run's first; its own counted from -1 - gap)
                for (int c0 = np; c0 < n; c0 += 256) {                     // (in pieces: running sums with the times, then the steps)
                    const int c1 = n - c0 < 256 ? n : c0 + 256; float tc[257]; int i = c0;
                    tc[0] = tp;
#ifdef V3_NEON
                    // (eight at a time: the running sum of 1 + gap in uint16 lanes by three shifted adds, then the times as the
                    // plain C below, tb + r Tf fused)
                    const float32x4_t tbv = vdupq_n_f32(tb_); const uint16x8_t z8 = vdupq_n_u16(0);
                    for (; i + 8 <= c1; i += 8) {
                        uint16x8_t v = vaddw_u8(vdupq_n_u16(1), vld1_u8(gb + i - np));
                        v = vaddq_u16(v, vextq_u16(z8, v, 7)); v = vaddq_u16(v, vextq_u16(z8, v, 6)); v = vaddq_u16(v, vextq_u16(z8, v, 4));
                        const int32x4_t rv = vdupq_n_s32(r);
                        vst1q_f32(tc + i - c0 + 1, vfmaq_n_f32(tbv, vcvtq_f32_s32(vaddq_s32(rv, vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(v))))), Tf));
                        vst1q_f32(tc + i - c0 + 5, vfmaq_n_f32(tbv, vcvtq_f32_s32(vaddq_s32(rv, vreinterpretq_s32_u32(vmovl_high_u16(v)))), Tf));
                        r += vgetq_lane_u16(v, 7);
                    }
#endif
                    for (; i < c1; i++) { r += 1 + gb[i - np]; tc[i - c0 + 1] = tb_ + (float)r * Tf; }
                    for (int i = c0 > 0 ? c0 : 1; i < c1; i++) {
                        float q = (tc[i - c0 + 1] - tc[i - c0]) * iTn + 0.5f; q = q < 0.0f ? 0.0f : q > 255.0f ? 255.0f : q;
                        kk[i] = (uint8_t)(int32_t)q;
                    }
                    tp = tc[c1 - c0];
                }
            }
#ifdef DMAW_PROF_SPLIT
            DPROF(7, "w4 a kk");
#endif
            for (int i = 1; i < n; i++) su += kk[i];
            NU = su + 1;
        }
        if (NU > DMAW_NN) return 0;
        DPROF(1, "w4 samples+angles");
        {   // receiver's off time (as v3): rates in records
            const float rate = 400.0f / pl->T;
            dma_valid(sc0, n, pl->a2rec, (int)lrintf(0.69f * rate), (int)lrintf(1.84f * rate), (int)lrintf(0.92f * rate));
        }
#ifdef DMAW_PROF_SPLIT
        DPROF(8, "w4 dma_valid");
#endif
        // ---- 2. step values on their own alias inside the window [wtop - P, wtop) (P = 22.4 / k MHz), in int16 units
        // about the window's centre cw = wtop - 11.2 MHz (U = 22.4 / 32768 MHz, 684 Hz): with u = an - (wtop / P - 1) in
        // 1/65536 turn (the wrap of 16 bits: no floor), k = 1: (u - 32768) / 2, k = 2: u / 4, k = 3: u / 6 + 5461.33 (as
        // (u 21846) >> 17 + 5461). (Half the angle's resolution, so that a click repair has a whole window of room either
        // side: with 22.4 / 65536 the k = 1 window filled int16, and the repairs held at its ends cost 2 % more luma noise
        // at 4 - 6 dB C/N.)
        // k = 1's window is O1 units higher, [w4top1 - 22.4, w4top1) (centred on the signal): with wtop as its top too, the
        // sync edge's overshoot (up to 2 - 3 MHz over wtop, the wide filter passes it) wrapped 22.4 MHz down on a step in
        // eight or so and the tracker read that line's edge 4 - 5 grid samples late (live, 2026-12-04: the picture jumped
        // sideways). k = 2 values under w4z2 (cz) may be that overshoot 11.2 MHz down: the click pass below puts them on
        // the alias nearest their neighbours, as it does the threes.
        const uint8_t *restrict v = sc0->v;
        {
            int32_t Wk[4] = {0, 0, 0, 0};
            for (int k = 1; k < 4; k++) { const float P = FS / (float)k; Wk[k] = (int32_t)lrintf((wtop / P - 1.0f) * 65536.0f); }
            float d1 = (pl->w4top1 - wtop) / U; d1 = d1 < 0.0f ? 0.0f : d1 > 16000.0f ? 16000.0f : d1;
            const int32_t O1 = (int32_t)lrintf(d1), W1 = Wk[1] + 2 * O1, W2 = Wk[2], W3 = Wk[3];
            float z2 = (pl->w4z2 - cw) / U; z2 = z2 < -1.0f ? -1.0f : z2 > 16384.0f ? 16384.0f : z2;
            const int32_t Z2 = (int32_t)lrintf(z2);
            // (A2: the matched rate (FS 16.43): a two-native step's own alias is FS / 2 = 8.2 MHz, less than sync tip to
            // peak white with its overshoot, so every two goes to the click pass's alias nearest its neighbours (they are
            // rare there: at most one a group of 30 reads, after its long spacing); at 22.4 MS/s (11.2 MHz) only those
            // under w4z2, as before)
            const int32_t A2 = FS != 22.4f;
            uint8_t *restrict cz = sc->cz;
            for (int i = 1; i < n; i++) {                                  // (selects, no table: vectorised)
                const int32_t k = kk[i]; const uint32_t u = (uint16_t)(an[i] - (k == 1 ? W1 : k == 2 ? W2 : W3));
                const int32_t fv = k == 1 ? (((int32_t)u - 32768) >> 1) + O1 : k == 2 ? (int32_t)(u >> 2) : (int32_t)((u * 21846u) >> 17) + 5461;
                f[i] = (int16_t)fv;
                const uint8_t sv = (uint8_t)(v[i] & v[i - 1] & ((uint32_t)(k - 1) < 3u));
                stv[i] = sv; cz[i] = (uint8_t)(sv & ((k == 3) | ((k == 2) & (A2 | (fv < Z2)))));
            }
            // (the steps for the click pass, threes and the two-candidate twos: eight at a time, a word looked into only
            // where a byte is one)
            int i = 1;
            for (; i + 8 <= n; i += 8) {
                uint64_t a_; memcpy(&a_, cz + i, 8);
                if (a_) for (int l = 0; l < 8; l++) { sc->k3[n3] = (int16_t)(i + l); n3 += cz[i + l]; }
            }
            for (; i < n; i++) { sc->k3[n3] = (int16_t)i; n3 += cz[i]; }
        }
    }
    const uint8_t *restrict v = sc0->v;
    DPROF(3, "w4 freq");
    int trk_on = 0;
    // ---- click repair (v3's median rule, ARDSP_CR=3) at low C/N; the k = 3 steps and the k = 2 steps under w4z2 (cz)
    // always, onto the alias nearest the neighbours. In the units above (the alias P = 32768 / k units); a value moved
    // out of int16 (never, in practice) is held at its end.
    {
        const int trk = FS == 22.4f && pl->cr >= 0 && !(pl->lowcn & 2) && dmaw_trk_runs(pl->lowcn);   // (cr -1: the engine's load shedding)
        if (trk) { dmaw_track(sc, pl, buf, n, n3, FS); __atomic_add_fetch(&dmaw_trk_n, 1, __ATOMIC_RELAXED); }
        trk_on = trk;
        const int all = !trk && pl->lowcn && pl->cr >= 3; const float big = v3_cr_big, near = v3_cr_near;
        // (at low C/N every step: first, from the values as they came, whether each step with four valid neighbours is
        // near their median (the usual case: no sort, a pass the compiler vectorises); then in order, the full rule
        // only where that may not hold: the step is far, a z step, not all four neighbours valid, or one of the two
        // before was just changed. The same result as the full rule at every step: live at 14 dB that took ~300 us a
        // frame on the A55, the workers fell behind, and the dropped frames' restarts kept them behind)
        if (__builtin_expect(dmaw_prov() > 0, 0)) {   // (specks study: the plan's flags of this frame's reads)
            memset(dmaw_pst, 0, (size_t)n + 1);
            if (dmaw_g4m_k == n - pl->npre && dmaw_prov_d >= 0) {
                for (int i = 0; i < n; i++) {
                    const int r = i - pl->npre, u0 = dmaw_g4m_u0n, ke = n - pl->npre; int d, inf;
                    if (r < 0) { d = r; inf = 0; } else if (r < u0) { if (u0 - r <= r) { d = r - u0; inf = 1; } else { d = r; inf = 0; } }
                    else { if (ke - r < r - u0) { d = r - ke; inf = 0; } else { d = r - u0; inf = 1; } }
                    int c = d + 64; c = c < 0 ? 0 : c > 127 ? 127 : c; c = (c ^ (c >> 1)) | inf << 7;
                    dmaw_pst[i] = (uint8_t)((c >> dmaw_prov_d) & 1);
                }
            } else if (dmaw_g4m_k == n - pl->npre) for (int i = pl->npre; i < n; i++) dmaw_pst[i] |= dmaw_g4m[i - pl->npre];
        }
        int lastc = -8;
        if (all) {
            // (whether each step needs the full rule (nd), in integers so that it vectorises: twice the distance to the
            // median of four, |2 f - (a + b + c + d - min - max)|, is a whole number, and it is within 2 big P exactly
            // where it is within floor(2 big P); P by k as selects (a k outside 1 .. 3 has stv 0). Then in order only
            // the steps with nd set, eight bytes looked at a time, and the two after a change)
            static _Thread_local uint8_t nd[DMAW_NN + 64];
            int32_t th[4] = {-1, -1, -1, -1};
            for (int k = 1; k < 4; k++) { const float P = 32768.0f / (float)k, lim = big * P; th[k] = (int32_t)floorf(2.0f * lim); }
            const int32_t th1 = th[1], th2 = th[2], th3 = th[3]; const uint8_t *restrict czp = sc->cz;
            for (int q = 1; q < n && q < 3; q++) nd[q] = stv[q];
            for (int q = 3; q + 2 < n; q++) {
                const int32_t a = f[q - 2], b = f[q - 1], c = f[q + 1], d = f[q + 2];
                const int32_t lo1 = a < b ? a : b, hi1 = a < b ? b : a, lo2 = c < d ? c : d, hi2 = c < d ? d : c;
                const int32_t mn = lo1 < lo2 ? lo1 : lo2, mx = hi1 > hi2 ? hi1 : hi2, e = 2 * (int32_t)f[q] - (a + b + c + d - mn - mx);
                const int32_t k = kk[q], lim = k == 1 ? th1 : k == 2 ? th2 : th3, ae = e < 0 ? -e : e;
                const uint8_t near4 = (uint8_t)(stv[q - 2] & stv[q - 1] & stv[q + 1] & stv[q + 2] & (czp[q] == 0) & (ae <= lim));
                nd[q] = (uint8_t)(stv[q] & (near4 ^ 1));
            }
            for (int q = n - 2 > 3 ? n - 2 : 3; q < n; q++) nd[q] = stv[q];
            memset(nd + n, 0, 8);
            for (int q = 1; q < n; ) {
                if (q - lastc > 2) {                                 // (skip to the next step that needs the rule)
                    uint64_t w; __builtin_memcpy(&w, nd + q, 8);
                    if (!w) { q += 8; continue; }
                    q += __builtin_ctzll(w) >> 3;
                    if (q >= n) break;
                } else if (!stv[q]) { q++; continue; }
                dmaw_click1(f, stv, kk, sc->cz, n, q, big, near, &lastc);
                q++;
            }
        } else if (!trk) for (int qi = 0; qi < n3; qi++) {             // (else the list of threes)
            const int q = sc->k3[qi];
            if (stv[q]) dmaw_click1(f, stv, kk, sc->cz, n, q, big, near, &lastc);
        }
    }
    DPROF(4, "w4 click");
    if (__builtin_expect(dmaw_prov_v > 0, 0)) {   // (specks study: the steps' flags on their natives)
        int J = 0; dmaw_pfa[0] = 0;
        for (int i = 1; i < n; i++) {
            const uint8_t fl = dmaw_prov_d >= 0 ? dmaw_pst[i] : (uint8_t)(dmaw_pst[i] | (sc->cz[i] ? 4 : 0) | (kk[i] == 3 ? 8 : 0) | (stv[i] ? 0 : 16));
            for (int j = 1; j <= kk[i] && J + j < DMAW_NN + 64; j++) dmaw_pfa[J + j] = fl;
            J += kk[i];
        }
    }
    // ---- 3. the uniform 22.4 MS/s frequency (native sample j: the mean over (j - 1, j]); rl[j]: read samples in a
    // row up to j (0: not read, filled in or nothing); a stretch not read between two read ones bridged (dmaw_fill).
    // A step writes four of each (one 8-byte store each), k of them kept: the next step or the tail writes from a + k.
    // One step of 4 - DMAW_BR native samples between two read ones whose reads are valid (only its k out of range: the
    // radio's block change, once a frame, 96 - 112 cycles = 5 - 6 native samples) is listed too (bs, be): the grid samples
    // that have no data only because their luma reaches into it are given to the picture (ARDSP_VT_PIC, below).
    // (ARDSP_DMAW_FUSE, the default: made chunk by chunk in the output pass below, just ahead of it, in a window slid
    // down as it moves on, so that g and rl stay in L1 (they were 23 KB a frame written and read back through the shared
    // cache); =0: the whole frame first, as before)
    dmaw_fill_t fs = {1, 1, 1, 0, 0, 0, 0, -16, 0};
    const int curv_ = dmaw_curv(), br_ = dmaw_br(), fuse = dmaw_fuse();
    memset(sc->g, 0, 17 * sizeof(int16_t)); memset(sc->rl, 0, 17 * sizeof(uint16_t));   // (natives -16 .. 0)
    sc->bs[0] = sc->be[0] = INT32_MAX;                                // (the list's sentinel, kept after its last)
    if (!fuse) dmaw_fill(&fs, sc, kk, f, stv, v, n, NU, curv_, br_, INT32_MAX);
    DPROF(5, "w4 native");
    // ---- 4. the grid: grid sample m at native position x = xa + m r from buf[0]'s native sample (in 2^-32 native
    // samples), in chunks of DMAW_CH native samples (their working arrays on the stack, in L1). Per chunk, natives
    // [b - DMAW_MG, e + DMAW_MG): the tracking value (357 ns box: 0.5, 1 x 7, 0.5 native samples; valid where all nine
    // are read), the chroma band ([1 2 1] / 4 on native less its box), its products with the subcarrier and their
    // running sums by blocks of four natives (dmaw_boxpass, dmaw_chromapass). Then each grid sample in [b, e): luma
    // (polyphase FIR, Q14), the tracking value (lerp in 1/32 unit), chroma (the products summed over six blocks, the
    // coherence gate).
    // (chroma: FM noise grows with f^2, and up to 11.2 MHz it filled the coherence gate's energy, which then closed on
    // the burst first under noise (colour 1.2 - 1.3 x too strong at 8 - 12 dB after the burst's gain control): hence the
    // [1 2 1]. Compensated: the native box's sinc and the [1 2 1]'s cos^2 at the subcarrier, as one factor on cu / cv
    // with the units.)
    const dmaw_fir_t *F = (const dmaw_fir_t *)(trk_on && !pl->lowcn && pl->w4fir_eq ? pl->w4fir_eq : pl->w4fir);
    const int Mo = M - pl->m_pre, chroma = pl->chroma;
    const int64_t R32 = llrint((double)pl->fstep / Tn * 4294967296.0), X32 = llrint(((double)pl->tr0 - (double)tt0) / Tn * 4294967296.0);
    const double fsc = pl->fsc, kf = fsc * (double)Tn / 400.0;         // (subcarrier turns a native sample)
    const double ph0 = fmod(((double)pl->t0 + (double)tt0) * (fsc / 400.0), 1.0);   // (at native sample 0: buf[0]'s time)
    const float gcomp = (float)(1.0 / (sin(M_PI * kf) / (M_PI * kf)) / (cos(M_PI * kf) * cos(M_PI * kf)));
    // (units: luma a Q14 sum of g; the tracking value 32 vt + p (vt' - vt), less the half unit; chroma: y in 2 U, R and
    // I in y x 32000 / 32768, E in y^2 / 16, so the gate's ratio (R^2 + I^2) / (W E) takes 16 (32000 / 32768)^2)
    const float kvv = U / 16384.0f, kvt = U / 32.0f, aq = 32000.0f / 32768.0f, KG = 16.0f * aq * aq, Kc = 2.0f * U * gcomp / aq;
    float ga_, gb_; { const uint32_t a_ = __atomic_load_n(&dmaw_gka_u, __ATOMIC_RELAXED), b_ = __atomic_load_n(&dmaw_gkb_u, __ATOMIC_RELAXED); memcpy(&ga_, &a_, 4); memcpy(&gb_, &b_, 4); }
    const int gdef_ = ga_ == 6.67f && gb_ == 1.334f;
    double cl[8], sl[8]; for (int l = 0; l < 8; l++) { cl[l] = cos(2 * M_PI * kf * l); sl[l] = sin(2 * M_PI * kf * l); }
    const int16_t rr = (int16_t)lrint(32767.0 * cos(16 * M_PI * kf)), ri = (int16_t)lrint(-32767.0 * sin(16 * M_PI * kf));
    enum { CH = DMAW_CH, MG = DMAW_MG, LN = DMAW_CH + 2 * DMAW_MG + 16 };
    int16_t vt16[LN] __attribute__((aligned(16))), hr16[LN + 16] __attribute__((aligned(16))), ok16[LN + 16] __attribute__((aligned(16)));
    dmaw_q4 BP[LN / 4 + 12]; float CU[LN / 4 + 8] __attribute__((aligned(16))), CV[LN / 4 + 8] __attribute__((aligned(16)));
    for (int t = 0; t < 8; t++) hr16[t] = ok16[t] = 0;                // (native lo - 1: none; the [1 2 1] at lo reads it)
    unsigned pc = 0; int m = 0; int64_t Xm = X32;
    const int32_t *const bs = sc->bs, *const be = sc->be; int qb = 0;   // (the block-change stretches, in order; a sentinel)
    // (the ring's units straight from the integers, no float a sample (on the in-order A55 a float conversion chain a
    // sample cost +30 us a frame): vt = 1024 cw + (1024 U / 32) X, vv = 1024 cw + (1024 U / 16384) L in 2^-36 fixed
    // point, rounded half up; chroma: the windows' table in int16 once a chunk (smp_q16n))
    const int64_t A36 = llrint(1024.0 * (double)cw * 68719476736.0), KT = llrint(1024.0 * (double)kvt * 68719476736.0), KL = llrint(1024.0 * (double)kvv * 68719476736.0);
    int16_t CUq[LN / 4 + 8] __attribute__((aligned(16))), CVq[LN / 4 + 8] __attribute__((aligned(16)));
    // (mode 5: the chroma pass's products a native (CR16, CI16: native lo + t at [t]); the chunk's grid samples' comb sums
    // (CDr, CDi, read weight CDw; output m at [m - mc0]); the units (R, I carry 32000 / 32768) and the ring's reference
    // (cmbA, past the ring's end cmbB) as one factor a sample (dmaw_cmb_q))
    int16_t CR16[LN + 16] __attribute__((aligned(16))), CI16[LN + 16] __attribute__((aligned(16)));
    enum { NCD = DMAW_CH + 8 }; int32_t CDr[NCD + 4] __attribute__((aligned(16))), CDi[NCD + 4] __attribute__((aligned(16))), CDw[NCD + 4] __attribute__((aligned(16)));
    int16_t CTt[NCD + 4] __attribute__((aligned(16))); uint8_t CTp[NCD + 4];   // (the chunk's grid samples' native (local) and phase; -1: no comb)
    const float kq5 = 2.0f * U * gcomp / aq * ARDSP_KC;
    const float cAr = (float)cos(2 * M_PI * cmbA) * kq5, cAi = (float)sin(2 * M_PI * cmbA) * kq5, cBr = (float)cos(2 * M_PI * cmbB) * kq5, cBi = (float)sin(2 * M_PI * cmbB) * kq5;
    const int64_t cxw = RING - (cxi0 + pl->m_pre);                    // (output m from here on lies past the ring's end: its reference cmbB)
#ifdef V3_NEON
    const int kq32 = KL > 0 && KL <= INT32_MAX && KT > 0 && KT <= INT32_MAX;   // (the four-at-once path multiplies 32 x 32 bits)
#endif
    // (sound, dma_audio.inc: this frame's stretch of the native count in local indices [au_la, au_lb); local j is
    // absolute j + au_off. Each chunk's natives go to their blocks once g is final there; off: au_lb = 0)
    int au_la = 0, au_lb = 0; int64_t au_off = 0;
    if (__builtin_expect(pl->au_lo != NULL, 0) && FS == 22.4f) {
        int lnp = 0; for (int i = 1; i <= pl->npre && i < n; i++) lnp += kk[i];
        au_off = pl->au_n0 - lnp; au_la = (int)(pl->au_a - au_off); au_lb = (int)(pl->au_b - au_off);
        if (au_la < DMAW_L + 4) au_la = DMAW_L + 4;
        if (au_lb > NU - 1) au_lb = NU - 1;
    }
    int bch = DMAW_L + 4;
    for (; bch < NU && m < Mo; bch += CH) {
        const int b = bch, e = b + CH < NU ? b + CH : NU, lo = b - MG;
        if (fuse) { dmaw_slide(&fs, sc, lo - 8, NU); dmaw_fill(&fs, sc, kk, f, stv, v, n, NU, curv_, br_, e + 48); }   // (reads reach e + 34)
        if (__builtin_expect(au_lb > au_la, 0)) { const int a_ = b > au_la ? b : au_la, e_ = e < au_lb ? e : au_lb; if (e_ > a_) dmau_add(pl->au_lo, sc->g + (a_ - fs.wb), (int64_t)a_ + au_off, e_ - a_); }
        if ((int)((Xm + (1 << 26)) >> 32) >= e) continue;             // (no grid sample in this chunk: next)
        const int16_t *const gl = sc->g + (lo - fs.wb); const uint16_t *const rll = sc->rl + (lo - fs.wb);   // (native lo + t at [t])
        // (local index t: native lo + t; hr16 and ok16 eight further, room for the [1 2 1]'s t - 1)
        const int nl = (e + MG - lo + 7) & ~7;
#ifdef DMAW_PROF_SPLIT
        DPROF(9, "w4 output");
#endif
        dmaw_boxpass(gl, rll, nl + 8, vt16, hr16 + 8, ok16 + 8);
#ifdef DMAW_PROF_SPLIT
        DPROF(10, "w4 p boxpass");
#endif
        if (chroma) {
            int16_t zr[8], zi[8];
            const double w0 = 2 * M_PI * fmod(ph0 + kf * (double)lo, 1.0), cb = cos(w0), sb = sin(w0);
            for (int l = 0; l < 8; l++) { zr[l] = (int16_t)lrint(32000.0 * (cb * cl[l] - sb * sl[l])); zi[l] = (int16_t)lrint(-32000.0 * (sb * cl[l] + cb * sl[l])); }
            dmaw_chromapass(hr16 + 8, ok16 + 8, nl, zr, zi, rr, ri, BP, cxo ? CR16 : NULL, cxo ? CI16 : NULL);
#ifdef DMAW_PROF_SPLIT
            DPROF(11, "w4 p chromapass");
#endif
            for (int q = nl / 4 + 1; q < nl / 4 + 10; q++) BP[q] = BP[nl / 4];   // (the windows past the end: read, not used)
            if (gdef_) dmaw_gate(BP, nl / 4 + 1 - CWB, KG, Kc, CU, CV, CWB); else dmaw_gate_v(BP, nl / 4 + 1 - CWB, KG, Kc, ga_, gb_, CU, CV, CWB);
            const int nq = (nl / 4 + 1 - CWB + 3) & ~3;               // (what the gate wrote)
            smp_q16n(CU, ARDSP_KC, CUq, nq); smp_q16n(CV, ARDSP_KC, CVq, nq);
        }
#ifdef DMAW_PROF_SPLIT
        DPROF(16, "w4 p gate+q16");
#endif
        const int mc0 = m;                                            // (mode 5: the chunk's first grid sample)
        if (cxo) memset(CTt, 0xff, sizeof CTt);
        for (; m < Mo; m++, Xm += R32) {
            ardsp_smp_t *const o = &out[pl->m_pre + m];
#ifdef V3_NEON
            // (four grid samples at once where all four lie in this chunk and have data: the luma sums as one vector,
            // vt / vv by 32 x 32 -> 64-bit multiplies, saturating narrows (= the clamps below), one 48-byte store; the
            // same integers as the one-sample code, without its scalar chain a sample)
            if (m + 4 <= Mo && kq32 && dmaw_prov_v <= 0) {
                const int64_t Y0 = Xm + (1 << 26), Y1 = Y0 + R32, Y2 = Y1 + R32, Y3 = Y2 + R32;
                const int j0 = (int)(Y0 >> 32), j1 = (int)(Y1 >> 32), j2 = (int)(Y2 >> 32), j3 = (int)(Y3 >> 32);
                // (rl counts up by one a native within a read stretch and is 0 outside: all four >= 10 is the last one >= 10 plus
                // the span, as no stretch can restart and reach 10 within the four)
                if (j3 < e && j0 >= DMAW_L + 4 && j3 + DMAW_L + 4 < NU && rll[j3 + 5 - lo] >= 10 + j3 - j0) {
                    const int p0 = (int)((Y0 >> 27) & (DMAW_NP - 1)), p1 = (int)((Y1 >> 27) & (DMAW_NP - 1)), p2 = (int)((Y2 >> 27) & (DMAW_NP - 1)), p3 = (int)((Y3 >> 27) & (DMAW_NP - 1));
                    const int32x4_t s0 = dmaw_luma4(F->hq[p0], gl + (j0 - lo) - DMAW_L + 1), s1 = dmaw_luma4(F->hq[p1], gl + (j1 - lo) - DMAW_L + 1);
                    const int32x4_t s2 = dmaw_luma4(F->hq[p2], gl + (j2 - lo) - DMAW_L + 1), s3 = dmaw_luma4(F->hq[p3], gl + (j3 - lo) - DMAW_L + 1);
                    const int32x4_t Lv = vpaddq_s32(vpaddq_s32(s0, s1), vpaddq_s32(s2, s3));
                    const int t0 = j0 - lo, t1 = j1 - lo, t2 = j2 - lo, t3 = j3 - lo;
                    int32x4_t Xv = vdupq_n_s32(32 * vt16[t0] - 16 + p0 * (vt16[t0 + 1] - vt16[t0]));
                    Xv = vsetq_lane_s32(32 * vt16[t1] - 16 + p1 * (vt16[t1 + 1] - vt16[t1]), Xv, 1);
                    Xv = vsetq_lane_s32(32 * vt16[t2] - 16 + p2 * (vt16[t2 + 1] - vt16[t2]), Xv, 2);
                    Xv = vsetq_lane_s32(32 * vt16[t3] - 16 + p3 * (vt16[t3 + 1] - vt16[t3]), Xv, 3);
                    const int64x2_t c36 = vdupq_n_s64(A36 + (1ll << 35));
                    const int16x4_t qv = vqmovn_s32(vcombine_s32(vqmovn_s64(vshrq_n_s64(vmlal_s32(c36, vget_low_s32(Lv), vdup_n_s32((int32_t)KL)), 36)),
                                                                 vqmovn_s64(vshrq_n_s64(vmlal_high_s32(c36, Lv, vdupq_n_s32((int32_t)KL)), 36))));
                    const int16x4_t qt = vqmovn_s32(vcombine_s32(vqmovn_s64(vshrq_n_s64(vmlal_s32(c36, vget_low_s32(Xv), vdup_n_s32((int32_t)KT)), 36)),
                                                                 vqmovn_s64(vshrq_n_s64(vmlal_high_s32(c36, Xv, vdupq_n_s32((int32_t)KT)), 36))));
                    int16x4_t cu4 = vdup_n_s16(0), cv4 = vdup_n_s16(0);
                    if (chroma) {
                        const int b0_ = (t0 + (p0 >= DMAW_NP / 2) - CWC) >> 2, b1_ = (t1 + (p1 >= DMAW_NP / 2) - CWC) >> 2;
                        const int b2_ = (t2 + (p2 >= DMAW_NP / 2) - CWC) >> 2, b3_ = (t3 + (p3 >= DMAW_NP / 2) - CWC) >> 2;
                        cu4 = vld1_lane_s16(CUq + b0_, cu4, 0); cu4 = vld1_lane_s16(CUq + b1_, cu4, 1); cu4 = vld1_lane_s16(CUq + b2_, cu4, 2); cu4 = vld1_lane_s16(CUq + b3_, cu4, 3);
                        cv4 = vld1_lane_s16(CVq + b0_, cv4, 0); cv4 = vld1_lane_s16(CVq + b1_, cv4, 1); cv4 = vld1_lane_s16(CVq + b2_, cv4, 2); cv4 = vld1_lane_s16(CVq + b3_, cv4, 3);
                        if (cxo && m - mc0 + 4 <= NCD) {   // (the comb: where and which phase, dmaw_cmb_sums after the chunk)
                            int16_t *const ct_ = CTt + (m - mc0); uint8_t *const cp_ = CTp + (m - mc0);
                            ct_[0] = (int16_t)t0; ct_[1] = (int16_t)t1; ct_[2] = (int16_t)t2; ct_[3] = (int16_t)t3;
                            cp_[0] = (uint8_t)p0; cp_[1] = (uint8_t)p1; cp_[2] = (uint8_t)p2; cp_[3] = (uint8_t)p3;
                        }
                    }
                    uint16x4_t rn = vdup_n_u16(0);
                    rn = vld1_lane_u16(rll + (j0 - lo) + DMAW_L, rn, 0); rn = vld1_lane_u16(rll + (j1 - lo) + DMAW_L, rn, 1); rn = vld1_lane_u16(rll + (j2 - lo) + DMAW_L, rn, 2); rn = vld1_lane_u16(rll + (j3 - lo) + DMAW_L, rn, 3);
                    const uint16x4_t ok4 = vbsl_u16(vclt_u16(rn, vdup_n_u16(2 * DMAW_L)), vdup_n_u16(3), vdup_n_u16(1));   // (nearfill: 3)
                    static const uint16_t inc4[4] = {1, 2, 3, 4};
                    const uint16x4_t pc4 = vadd_u16(vdup_n_u16((uint16_t)pc), vld1_u16(inc4));
                    uint32x4x3_t w;
                    w.val[0] = vreinterpretq_u32_s16(vzip1q_s16(vcombine_s16(qt, qt), vcombine_s16(qv, qv)));
                    w.val[1] = vreinterpretq_u32_s16(vzip1q_s16(vcombine_s16(cu4, cu4), vcombine_s16(cv4, cv4)));
                    w.val[2] = vreinterpretq_u32_u16(vzip1q_u16(vcombine_u16(ok4, ok4), vcombine_u16(pc4, pc4)));
                    vst3q_u32((uint32_t *)(void *)o, w);
                    pc += 4; m += 3; Xm += 3 * R32;                       // (the loop adds the fourth)
                    continue;
                }
            }
#endif
            const int64_t Xr = Xm + (1 << 26); const int i0 = (int)(Xr >> 32), p = (int)((Xr >> 27) & (DMAW_NP - 1));
            if (i0 >= e) break;
            // (data at the point: the box's nine samples read around both natives either side; near a fill: one not
            // read within the luma's reach)
            if (i0 < DMAW_L + 4 || i0 + DMAW_L + 4 >= NU) { *o = none; o->pc = (uint16_t)pc; continue; }
            int pic = 0;                                              // (no data, but a picture: ARDSP_VT_PIC)
            if (rll[i0 - lo + 5] < 10) {
                // (only a block-change stretch [bs, be) within the luma's reach, natives i0 - L + 1 .. i0 + L, and every
                // other native there read: the picture from the straight line through it (g) and the chroma windows
                // around, which leave the stretch out; the tracker's timing does not see it)
                while (be[qb] <= i0 - DMAW_L + 1) qb++;
                const int32_t s_ = bs[qb], e_ = be[qb];
                pic = s_ <= i0 + DMAW_L && (e_ > i0 + DMAW_L || rll[i0 - lo + DMAW_L] >= i0 + DMAW_L - e_ + 1)
                      && (s_ <= i0 - DMAW_L + 1 || rll[s_ - 1 - lo] >= s_ - (i0 - DMAW_L + 1));
                if (!pic) { *o = none; o->pc = (uint16_t)pc; continue; }
            }
            const int nearfill = rll[i0 - lo + DMAW_L] < 2 * DMAW_L;
            const int64_t L = dmaw_luma(F->hq[p], gl + (i0 - lo) - DMAW_L + 1);
            const int ti = i0 - lo;
            const int64_t X = 32 * vt16[ti] - 16 + p * (vt16[ti + 1] - vt16[ti]);
            const int64_t qv = (A36 + KL * L + (1ll << 35)) >> 36, qt = (A36 + KT * X + (1ll << 35)) >> 36;
            o->vv = (int16_t)(qv < -32768 ? -32768 : qv > 32767 ? 32767 : qv); o->vt = (int16_t)(qt < -32768 ? -32768 : qt > 32767 ? 32767 : qt);
            // (chroma: the window of six blocks (24 natives, 1.07 us) whose centre is nearest the point, within 1.5 natives;
            // each grid sample its own (no longer every other held, ARDSP_DMAW_CH2: the table per window costs less))
            if (chroma) { const int bw = (ti + (p >= DMAW_NP / 2) - CWC) >> 2; o->cu = CUq[bw]; o->cv = CVq[bw]; } else o->cu = o->cv = 0;
            if (cxo && m - mc0 < NCD) { CTt[m - mc0] = (int16_t)ti; CTp[m - mc0] = (uint8_t)p; }
            if (__builtin_expect(dmaw_prov_v > 0, 0)) {   // (specks study)
                int fl = 0; for (int j = i0 - 2; j <= i0 + 3; j++) if (j >= 0 && j < DMAW_NN + 64) fl |= dmaw_pfa[j];
                if (fl & dmaw_prov_v) { const int32_t v_ = o->vv + (int32_t)lrintf(1024.0f * dmaw_prov_hi); o->vv = (int16_t)(v_ < -32768 ? -32768 : v_ > 32767 ? 32767 : v_); }
            }
            if (pic) { o->vt = ARDSP_VT_PIC; o->ok = 0; o->pc = (uint16_t)pc; continue; }
            pc++;
            o->pc = (uint16_t)pc; o->ok = (uint16_t)(nearfill ? 3 : 1);
        }
        if (cxo && m > mc0) {
            const int nc_ = m - mc0 < NCD ? m - mc0 : NCD; const int64_t nb_ = cxw - mc0;
            dmaw_cmb_sums(CR16, CI16, ok16 + 8, rll, CTt, CTp, nc_, CDr, CDi, CDw);
            if (m - mc0 > NCD) dmaw_cmb_none(cxo, pl->m_pre + mc0 + NCD, pl->m_pre + m);
#ifdef DMAW_PROF_SPLIT
            DPROF(9, "w4 output");
#endif
            dmaw_cmb_q(cxo + 2 * (pl->m_pre + mc0), CDr, CDi, CDw, nc_, nb_ < 0 ? 0 : nb_ > nc_ ? nc_ : (int)nb_, cAr, cAi, cBr, cBi);
#ifdef DMAW_PROF_SPLIT
            DPROF(24, "w4 comb q");
#endif
        }
    }
    if (cxo) dmaw_cmb_none(cxo, pl->m_pre + m, M);
    for (; m < Mo; m++) { ardsp_smp_t *o = &out[pl->m_pre + m]; *o = none; o->pc = (uint16_t)pc; }
    if (__builtin_expect(au_lb > au_la, 0))                           // (sound: the natives after the last grid sample's chunk)
        for (; bch < NU && bch < au_lb; bch += CH) {
            const int b = bch, e = b + CH < NU ? b + CH : NU, lo = b - MG;
            if (fuse) { dmaw_slide(&fs, sc, lo - 8, NU); dmaw_fill(&fs, sc, kk, f, stv, v, n, NU, curv_, br_, e + 48); }
            const int a_ = b > au_la ? b : au_la, e_ = e < au_lb ? e : au_lb; if (e_ > a_) dmau_add(pl->au_lo, sc->g + (a_ - fs.wb), (int64_t)a_ + au_off, e_ - a_);
        }
    DPROF(9, "w4 output");
    return M;
}
static int dmaw_work(struct ardsp_dscratch *sc0, const ardsp_dplan_t *pl, const uint16_t *buf, const float *tt, ardsp_smp_t *restrict out) {
    return dmaw_mt ? dmaw_work_t(sc0, pl, buf, tt, out, dmaw_fsf) : dmaw_work_t(sc0, pl, buf, tt, out, 22.4f);
}
