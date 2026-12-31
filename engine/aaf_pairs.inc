// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. Included at the end of aaf.c (its statics are used here).
//
// The pair stream: both antennas read in one stream (a prototype: the radio's side is being built, the frame
// format is the one aaf.h describes). Two geometries, both on a uniform grid of G radio cycles a pair:
//
//   ALTERNATING (level 9, the one the radio can give for colour; bandwidth/reports/11_lab_image_mr2.md): the
//   native rate matched to the read rate (a read every g = G / 2 cycles, 20 - 25 MS/s, the filter about code 4's),
//   A on the even native samples, B on the odd ones: each antenna sampled at half the read rate, B one native sample
//   after A. Each antenna's slowly varying complex gain is taken off (B turned onto A, both to the same size) and
//   the two make ONE stream at the full read rate, from which the FM is read as from one antenna (the simulation's
//   S5 family). The turn between the antennas, psi = arg(hB / hA), from X = sum b_i a_i* (B against the A before
//   it, one native sample earlier) and Y = sum a_i+1 b_i* (the A after it against B): X = e^(j psi) S, Y =
//   e^(-j psi) S' with S, S' the signal's own one-sample turns, alike on average, so arg(X Y*) = 2 psi whatever
//   the picture does - the one-sample phase advance cancels. Of psi and psi + pi the one whose X e^(-j psi) is a
//   turn the signal's band can make. A chain more than 6 dB under the other (each chain's C/N by M2M4) is left out
//   (the stream is then the other chain alone, at half the rate) until it is back within 4 dB.
//   B not where it should be (the reads drifting): |Y| and |X| differ (the shorter turn is the more coherent);
//   then the better chain alone.
//
//   SIMULTANEOUS (level 8, the first prototype; the lab says the wide stream cannot give it): A and B of the same
//   native sample (22.4 MS/s, held 250 / 14 cycles), combined into one sample a pair (MRC; below).
//
// Either way the decoder's own stages then run on the one stream:
//   samples (int8 I Q) --phase--> P (65536 a turn) --steps--> A (each step's video level, its turn chosen next to
//   the median of the rates around it; a step is as long as its two samples are apart: 1, 2, 3 native samples, or
//   1.008 of them at 22.2 MS/s) --slots--> the 24-cycle slot rows the rest of the decoder takes (tracker, luma,
//   colour, sound): unchanged.
//
// Combining in the simultaneous geometry (bandwidth/reports/9_fusion_schemes_simulation.md, scheme S2): per block of about 8 us the 2 x 2
// covariance of the pairs (each chain divided by its gain, so both have the same noise), smoothed over 32 us, its
// principal eigenvector the weights (MRC when the noise is equal), turned from block to block so that the output's
// phase does not step (the turn that makes the old weights and the new agree through the covariance), scaled so that
// the output is 90 counts rms. Causal (both geometries): the pairs of block k + 1 take weights that go in a straight
// line from those of block k - 1 to those of block k (16 pairs a step), so nothing waits for data still to come.
// Integer: the kernel works on the pairs as they are (4 bytes: one dot-product group of the A55's SDOT), weights Q11
// in 16-bit, the products in 32-bit; the covariance sums are exact integers. The estimator itself is a few dozen
// floating point operations a block (125 000 blocks a second), in plain C shared by both builds.
//
// Simultaneous pairs that are not (B reads lagging A's, as in the narrow fusion of 2026-12-06: 1 - 8 reads): the
// coherence at lag +-1 pair beats lag 0's. Then the decoder takes the chain with the better C/N alone (pf_fallbacks
// counts it), and goes back when lag 0 is the best again.
//
// The simultaneous grid against the receiver's native samples (22.4 MS/s, 125 bins of 1/7 cycle each): a pair holds
// native sample floor((pos + phi) / 125), pos its place from the stamps. phi is not in the stamps; it is found from the signal
// (as the mode 59 timeline's tl_acquire): the steps of k_hi native samples (G = 36: every 62nd step is 3 long, the
// others 2) fit the signal's rate only at the right phi. (Alternating: every read its own native sample, no phi.)

#define PF_LEVEL 8                       // simultaneous pairs; 9: alternating
#define PF_CH 16                         // pairs a chunk: one set of weights (and one SDOT group of 4 pairs x 4)
#define PF_MAXN 4096                     // pairs a unit at most
#define PF_HMAX 24                       // samples carried from unit to unit (the steps and slots still open)
#define PF_W (2 * PF_MAXN + PF_HMAX + 32)   // samples: two a pair (alternating)
#define PF_QW 11                         // the weights' fraction bits
#define PF_WMAX 8159                     // |weight| at most (the SDOT split: 7-bit high part)
#define PF_AMP 90.0                      // the combined sample's rms (counts), as the radio's gain control holds a read
#define PF_TAU 32e-6                     // the estimator's memory
#ifndef PF_PLACE_IN
#define PF_PLACE_IN 0.97                 // (alt 2) the second best place's score against the best's, smoothed: over this, B is not where any puts it
#define PF_PLACE_OUT 0.94             // (bars, aligned: 0.73 - 0.90; B half a pair off: 0.99 - bandwidth/fusiondec/dbg4.sh)
#endif
#define PF_MID_IN 0.04                   // (alternating) the midpoint test's evidence to leave B out, and to take it back
#define PF_MID_OUT 0.0
#ifndef PF_ALT_EVERY
#define PF_ALT_EVERY 8                   // (alternating) every this many blocks the midpoint test
#endif
#define PF_KMAX 5                        // longer steps are holes: the rate before them held
#define PF_CAP AAF_CAP                   // (pf_colour_anchor: the units' classes, the frame count mod this - aaf.c)
#ifndef PF_NI
#define PF_NI                            // (-DPF_NI='__attribute__((noinline))': each stage its own function, for a profile)
#endif

// (the line tracker's clock and levels as the steps' stage sees them - pf_line_anchor: d's serially; piped, as after the
// unit two before)
typedef struct { int ok; double ls, L; int c, g; int8_t ck[PF_CAP]; } pf_lcs_t;   // (ck: pf_colour_anchor's move per class, as the bursts ask for it)
typedef struct pf {
    int G, N, nch, bch, alt;             // cycles a pair; pairs a unit; chunks a unit; chunks a block; the alternating geometry
    double alpha;                        // smoothing per block
    // the estimator
    int64_t bs[8]; int bcn;              // the block's raw sums so far (this unit's gains): Saa, Sbb, 2 Re, 2 Im of a b*; (alternating) Re, Im of a_i+1 b_i*, |a|^4, |b|^4
    double Xs[2], Ys[2], Ra, Rb, psi; int x_ok, amode, amode_n, ab_n; double e_ev;   // (alternating) X, Y, each chain's power, smoothed; B's turn onto A; both / A / B alone; misalignment evidence
    uint8_t cmode[PF_MAXN / PF_CH]; int16_t psc[PF_MAXN / PF_CH]; int acb;
    // (the radio's stream, alt 2) B's place: tau7 bins after A's read am pairs on; the per-unit test's scores; the
    // timeline (t0 made 64-bit, A's stamp against it); the slips found; a gap to fill; the last slot's value
    int am, tau7, c0, pend_fill, phr, lock, kind, neon_ok, uni, so_ok, sov, mreg, so_m, st_bad, st_off; int lv_lo, lv_n; int32_t lv_k, lv_b; int kr_lo, kr_hi, kr_v; int64_t pos0; int wm_t1, wm_g; double wm_c, wm_s; double ec; uint64_t vunw;   // (uni: the unit's samples all 7 G / 2 bins apart)
    struct { const int16_t *T; int ok; int8_t dk[6]; int16_t w[5][3]; } spat[420];   // (the slots' pattern by the first boundary's place in its step: 140 places at dt 140, 280 at 280; neon_ok: the decoder's NEON kernels, not the reference)
    int64_t ganc; int ganc_ok;           // (alt 2, locked) a read's place on the 20-cycle grid the units' starts are put on
double am_sc[3], am_ref; uint64_t slips, am_changes; int16_t lastv; int8_t zal[4 * PF_CH] AL16;   // (alternating) per chunk: 0 both, 1 A alone, 2 B alone; B's turn (65536 a turn); chunks into the block
    int16_t ring[8192]; int64_t rn, rn0;  // (alt 2) the slots handed on, the last 8192 (slot rn - 1 the newest; rn0 the first since the slots' start)
    double ba[8]; int bn;                // the block's sums, each chain divided by its gain (alternating: as they are); pairs in it
    double R[4]; int r_ok;               // smoothed covariance a pair (equalised): Raa, Rbb, Re Rab, Im Rab
    double vp[4]; int v_ok;              // the weights' direction last block (vA re, im, vB re, im)
    int32_t T0[4], T1[4];                // the integer weights (Q11, as the kernel takes them: z = conj(wA) a + conj(wB) b) at the block's start and end
    int64_t dsum[4], dn; int16_t dc[4];  // each chain's zero (I, Q; Q4): sums over every 4th chunk, about 256 units kept
    int64_t ua, ub;                      // the unit's |a|^2, |b|^2 (each chain's amplitude for the gain control)
    int64_t ua4, ub4; int un;            // (alternating) the unit's |a|^4, |b|^4 and its pairs summed: each chain's C/N by M2M4 over the unit (pf_comb)
    double ga, gb;                       // this unit's gains (linear)
    int sel;                             // the chain taken alone (selection, fallback)
    double e_r0, e_rl, e_sa, e_sb, e_dl, e_sm; int e_n, fb_on, fb_cnt;   // coherence at lag 0 and +-1 pair, each chain's C/N (linear), smoothed; the lags' difference and sum, smoothed; fallback
    uint64_t blocks;
    // the timeline
    int started; uint32_t seq, m32; uint64_t m64; int64_t pos;   // pos: where the next unit's first pair is expected (bins)
    int phi, phi_ok, stale, dr_n; int64_t dr_c[5];
    int beat, u125;                      // (alt 2, the default rate: pf_beat_*; u125: the samples one native sample apart, every step 125 bins - pf_fill)
    int bq_n, bq_bad;                    // (the default rate: pf_nats wrote dq and PF_BQ for steps [0, bq_n); bq_bad of them not 125 / 250 bins)
    // (the default rate, nothing carried: the reads' places not written out - read i at bpos + so[i] + bdl, bj2 more from
    // bi2 on (the USB window); ti only its first two; the native samples' starts pos0 + 125 j (lv) and their levels fa)
    int bfast, bi2; int64_t bpos; int32_t bdl, bj2; const int16_t *fa;
    int bqb[8], bqbn;
    int bqb3[8], bqb3n, bq_bad3;         // (the steps not 125 / 250 / 375 bins - one chain's are 250 / 375: where, how many; bqb3n -1 unknown or more than 8. Only when bqbn is -1: pf_bq_find3)
    int gov, gw;                         // (the cost governor's chain for this unit: 0 none, 1 A alone, 2 B alone - aaf_pair_cheap; gw: the weak class on)
    int fch;                            // (the default rate: the chain the unit's fit takes - 0 A, 1 B: the stronger, 2 dB either way)
    int lp;                              // (the default rate: the native samples' lowpass this unit - aaf_set_pair_lowpass)
    int32_t cmbq;                        // (pf_comb's weight this unit, Q15; 0 not combined)
    int T1c;                             // (the carrier's turn a native sample the steps and fits take: d->T1 serially; piped, the first stage's own)
    int pp_own;                          // (piped: the slots' state is the second stage's pf_t's, not this one's)
    int pm_own;                          // (the middle stage on: the steps' own state - B's delay, the line anchor's - is its pf_t's)
    uint32_t useq; int ca_cls;          // (the unit's frame count, its class: pf_colour_anchor; -1 none)
    pf_lcs_t sn_lc; int la_n; int64_t la_sh; double la_c, la_v, la_q, la_pk[19][5];   // (pf_line_anchor: the tracker's clock as the steps take it; the units it learned on, the unit's move (bins), the edges' offset against the clock and the units' mean's variance (bins, bins^2), how often each k came by the fit's cycles off the mean)
    int sn_lk; float sn_iq[2][2], sn_rip;   // (what the second stage found the steps take: the lock, each chain's I / Q balance, the envelope's ripple (0: none yet) - d's serially; piped, as after the unit two before)
    uint64_t pa_mc; uint32_t pa_m32; int64_t pa_bin;   // (piped: the unit's anchor, for the second stage to set)
    double bk, bk_n, bk_d; int bk_u, bk_gen;     // (bk_gen: its resets counted - the second stage, which keeps them while piped, resets its own on a new one) (the default rate: B's delay K (native samples), the statistic's sums, units counted - pf_bdelay)                    // (the steps of other lengths than 125 / 250 (bq_bad of them): where, when found (-1 not))
    int64_t bgh[125], bgh2[125]; int bgn;           // (the default rate: the fit's step costs by their read's place in its native sample, over the units - pf_beat_phase)
    int sr_lo, sr_hi; int32_t sr_b, sr_h;   // (pf_alt_turn: so[n] = sr_b + sr_h n for n in [sr_lo, sr_hi) - both chains in turn everywhere, written out)
    int bjump, bwin; int j2ref, j2n, j2mad, j2out;   // (j2: the second part's steady shift and its shifts' mean distance from it (1/16 cycle), how many near it, far ones running)                     // (the default rate: the unit's reads after bwin (cycles after its start) bjump cycles later - aaf_pair_unit_t's win, span)
    const int16_t *t125; int t125_ok;    // (u125's slots 4 at a time: per place x of the first boundary in its step, pf_s125_make)
    struct { uint8_t i01[16], i2a[16], ib[8]; int16_t w[3][4]; int8_t dj4; uint8_t nx; } s125[125];
    // samples: those carried from the unit before, then the unit's
    int nh;
    int16_t *P; int64_t sp[PF_W], tib[PF_W], *ti;   // (ti: sp itself on the read grid (lock, alt 1), else tib)   // phase, place (bins), where its native sample starts (bins)
    int16_t Pb[PF_W] AL16; int32_t sob[PF_W] AL16;   // (P, so: these, or - the first stage with a middle one (aaf_set_pair_mid) - the unit's packet's)
    int16_t A[PF_W] AL16, r0[PF_W] AL16, dq[PF_W];   // per step (sample j -> j + 1): video level, its rate a native sample (first pass), its length (bins)
    int8_t z[2 * PF_W + 64] AL16; int32_t *so; int nz;   // the unit's samples, their places after its first pair's (bins), how many
    // the slots
    int64_t nb; int jb, e_ok; int32_t eb;  // the next slot boundary (slot count) and the sample at or before the last one, its interpolation part
    int16_t sl[72 * 64 + 72]; int nsl;
    struct { int set, dp, d, dn; int16_t *t; } wc[64]; int nwc, lwc; int8_t wh[256];
    struct { int set, dp, d, dn, n; unsigned last; int16_t *t; } wp; int wbud; unsigned wu; uint64_t nwb, nwu;   // (a table being made, n bins of d done; the bins left to make in this unit: pf_wget)   // boundary weights per (set, step before, step, step after (bins)): Q14 x 3 per bin of the step
    int16_t *atab;                       // the reference's phase table (the combined stream has no zero and no I / Q balance to take off)
    int8_t env[2 * U]; int nenv, esw, erm;   // combined samples for the envelope figures (dc_take's unit of 2016); esw: some of them chain B's first (pf_unit); erm: the newest unit's chains (PFE_, AAF_PFENV 2)
} pf_t;

#define PF_RIP(d) ((d)->rip_ok[pf_rch(d)] ? (d)->rip[pf_rch(d)] : 0.0f)      // (the envelope's ripple: the pair stream's samples go in as antenna 0 - its C/N -20 log10(rip) - 3 dB; AAF_PFENV 2: of the chain rating the picture, pf_rate)
static inline int pf_rch(const aaf_t *d) { return d->pf_envm >= 2 && d->st.share_b > 0.5; }
// (AAF_PFENV 2: what a unit's picture is made of - its envelope's samples and the chain rating it)
enum { PFE_COMB = 0, PFE_A, PFE_B, PFE_AB, PFE_KA, PFE_KB };
static inline int pf_one_chain(const pf_t *f);
static int pf_erm(const pf_t *f) { return !f->alt ? PFE_COMB : f->kind ? (f->kind == 2 ? PFE_KB : PFE_KA) : pf_one_chain(f) ? (f->cmode[0] == 2 ? PFE_B : PFE_A) : PFE_AB; }
// The envelope figures of a buffer of U samples as they come (A, B, A, B - or one antenna on both channels): AAF_PFENV
// 2 measures each chain on its own samples - A's as before (every second read: the pairs' first sample), B's the
// samples one on (dc_take's windows only: env_only) - with the I / Q balance not taken off a second time (env_nq: the
// pairs' is off already). The chain rating the picture (d->st.share_b, the chain wk_eval, weak_now, the colour gate and
// the reception figures read as mode 59's antenna read now): the one chain of a unit made of one, the better one of a
// unit of both (1 dB to change). Before, every unit was rated by chain A's samples - and B's for units of B alone since
// fusion-fault: the weak-signal stages came on by the weaker antenna while the picture was made of both (live: the pair
// stream's stage figure 12 dB where mode 59's antenna read now had 15, the stages on 3 dB too early; explore/weakstage).
static void pf_env_take(aaf_t *d, const int8_t *env, int erm, int esw) {
    if (d->pf_envm < 2 || erm == PFE_COMB) { d->env_sw = esw; dc_take(d, 0, (const uint8_t *)env); d->env_sw = 0; return; }
    d->env_nq = d->pf_iq && d->iq_mode;
    if (erm == PFE_KB) { d->env_only = 1; dc_take(d, 1, (const uint8_t *)env); d->env_only = 0; }
    else {
        dc_take(d, 0, (const uint8_t *)env);
        if (erm != PFE_KA) { d->env_only = 1; dc_take(d, 1, (const uint8_t *)env + 2); d->env_only = 0; }
    }
    d->env_nq = 0;
}
static void pf_rate_ch(aaf_t *d, int erm) {
    if (d->pf_envm < 2) { d->st.share_b = 0; return; }
    int r = d->pf_rate;
    if (erm == PFE_A || erm == PFE_KA || erm == PFE_COMB) r = 0;
    else if (erm == PFE_B || erm == PFE_KB) r = 1;
    else if (d->rip_ok[0] && d->rip_ok[1]) { if (r == 0 && d->rip[1] < 0.891f * d->rip[0]) r = 1; else if (r == 1 && d->rip[0] < 0.891f * d->rip[1]) r = 0; }
    else r = d->rip_ok[1] && !d->rip_ok[0];
    d->pf_rate = r; d->st.share_b = r;
}
static void pf_free(aaf_t *d) {
    pf_t *f = d->pf; if (!f) return;
    for (int i = 0; i < f->nwc; i++) free(f->wc[i].t);
    free(f->wp.t);
    free(f->atab); free(f); d->pf = NULL;
}
// a new stream: the grid's phase and the combining afresh (the tables stay)
static void pf_reset(aaf_t *d) {
    pf_t *f = d->pf; if (!f) return;
    d->dm_init = 0;                                              // (the slots' count afresh too: mode 59's, or the stream's before, is not this one's - live 2026-12-15: a 48 ms frame)
    f->started = 0; f->phi_ok = 0; f->r_ok = 0; f->v_ok = 0; f->bcn = 0; f->bn = 0; f->nh = 0; f->e_ok = 0; f->nsl = 0; f->nenv = 0; f->esw = 0; f->fb_on = 0; f->fb_cnt = 0; f->e_n = 0;
    f->x_ok = 0; f->amode = 0; f->amode_n = 0; f->ab_n = 0; f->e_ev = 0; f->psi = 0; f->acb = 0; f->gw = 0; f->gov = 0;
    if (f->alt) f->T0[0] = f->T1[0] = 0;
    memset(f->bs, 0, sizeof f->bs); memset(f->ba, 0, sizeof f->ba);
    for (int k = 0; k < 4; k++) f->T0[k] = f->T1[k] = k ? 0 : 1 << PF_QW;   // (until the first block: chain A as it is)
    d->gr_n = 0; d->gr_mbf = 0;
    d->ca_n = 0; d->ca_lb = -1; memset(d->ca_am, 0, sizeof d->ca_am); memset(d->ca_amn, 0, sizeof d->ca_amn); memset(d->ca_x, 0, sizeof d->ca_x); memset(d->ca_c, 0, sizeof d->ca_c); memset(d->ca_kd, 0, sizeof d->ca_kd);
    f->la_n = 0; f->la_c = 0; f->la_v = 50.0 * 50.0; f->la_q = 0; for (int c = 0; c < 19; c++) for (int q = 0; q < 5; q++) f->la_pk[c][q] = q == 2 ? 0.9 : 0.025;
    d->pf_live = 0;
}
void aaf_set_fusion(aaf_t *d, int mode) { d->pf_mode = mode < 0 || mode > 3 ? 0 : mode; }

// ---------------------------------------------------------------- combining
// z = conj(wA) a + conj(wB) b - the chains' zero, Q11, rounded, held to int8. Bytes of -128 are taken as -127 (so a
// byte's negative is one too: the Im sum below). The chunk's covariance sums go into s: |a|^2, |b|^2, 2 Re(a b*), 2 Im(a b*).
static inline void pf_kq(const int32_t *W, const int16_t *dc, int32_t *KI, int32_t *KQ) {
    *KI = (W[0] * dc[0] + W[1] * dc[1] + W[2] * dc[2] + W[3] * dc[3] + 8) >> 4;
    *KQ = (-W[1] * dc[0] + W[0] * dc[1] - W[3] * dc[2] + W[2] * dc[3] + 8) >> 4;
}
static inline int pf_c8(int v) { return v < -127 ? -127 : v; }
// (a chunk's 4 channels' sums of their bytes, -128 taken as -127: the DC estimate's - by NEON 16 pairs at a time, the same sums)
static inline void pf_dc_sums(const uint8_t *s, int64_t *dt) {
    int i = 0;
#if defined(AAF_NEON)
    {   const int8x16_t lo = vdupq_n_s8(-127); int16x8_t a[4] = {vdupq_n_s16(0), vdupq_n_s16(0), vdupq_n_s16(0), vdupq_n_s16(0)};
        for (; i + 16 <= PF_CH; i += 16) { const int8x16x4_t v = vld4q_s8((const int8_t *)s + 4 * i); for (int k = 0; k < 4; k++) a[k] = vpadalq_s8(a[k], vmaxq_s8(v.val[k], lo)); }
        for (int k = 0; k < 4; k++) dt[k] += vaddlvq_s16(a[k]);
    }
#endif
    for (; i < PF_CH; i++) for (int k = 0; k < 4; k++) dt[k] += pf_c8((int8_t)s[4 * i + k]);
}
static inline int8_t pf_s8(int32_t v) { return (int8_t)(v > 127 ? 127 : v < -128 ? -128 : v); }
static void pf_fuse_c(const uint8_t *s, const int32_t *W, const int16_t *dc, int8_t *z, int64_t *sum) {
    int32_t KI, KQ; pf_kq(W, dc, &KI, &KQ);
    int64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    for (int i = 0; i < PF_CH; i++) {
        const int aI = pf_c8((int8_t)s[4 * i]), aQ = pf_c8((int8_t)s[4 * i + 1]), bI = pf_c8((int8_t)s[4 * i + 2]), bQ = pf_c8((int8_t)s[4 * i + 3]);
        const int32_t zi = W[0] * aI + W[1] * aQ + W[2] * bI + W[3] * bQ - KI, zq = -W[1] * aI + W[0] * aQ - W[3] * bI + W[2] * bQ - KQ;
        z[2 * i] = pf_s8((zi + (1 << (PF_QW - 1))) >> PF_QW); z[2 * i + 1] = pf_s8((zq + (1 << (PF_QW - 1))) >> PF_QW);
        s0 += aI * aI + aQ * aQ; s1 += bI * bI + bQ * bQ; s2 += 2 * (aI * bI + aQ * bQ); s3 += 2 * (aQ * bI - aI * bQ);
    }
    sum[0] += s0; sum[1] += s1; sum[2] += s2; sum[3] += s3;
}
static inline uint32_t pf_pk(int a, int b, int c, int e) { return (uint32_t)(uint8_t)a | (uint32_t)(uint8_t)b << 8 | (uint32_t)(uint8_t)c << 16 | (uint32_t)(uint8_t)e << 24; }
#if defined(AAF_NEON) && defined(__ARM_FEATURE_DOTPROD)
#define PF_SDOT 1
// The same with SDOT: a pair's 4 bytes are one dot-product group, so z's I for 4 pairs is one SDOT on the weights
// (wAr, wAi, wBr, wBi) - twice, the weights' high 7 bits and low 6 (the bytes are 8-bit) - and Q one more pair of
// them on (-wAi, wAr, -wBi, wBr). The covariance from the same groups: |a|^2 against the pair masked to A's bytes,
// 2 Re(a b*) against the pair with its halves swapped, 2 Im(a b*) against (-bQ, bI, aQ, -aI).
static inline int pf_lo6(int w) { return ((w + 32) & 63) - 32; }
static void pf_fuse_neon(const uint8_t *s, const int32_t *W, const int16_t *dc, int8_t *z, int64_t *sum) {
    int32_t KI, KQ; pf_kq(W, dc, &KI, &KQ);
    const int wi[4] = {W[0], W[1], W[2], W[3]}, wq[4] = {-W[1], W[0], -W[3], W[2]};
    int hi[4], lo[4], hq[4], lq[4];
    for (int k = 0; k < 4; k++) { lo[k] = pf_lo6(wi[k]); hi[k] = (wi[k] - lo[k]) >> 6; lq[k] = pf_lo6(wq[k]); hq[k] = (wq[k] - lq[k]) >> 6; }
    const int8x16_t WIh = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(hi[0], hi[1], hi[2], hi[3]))), WIl = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(lo[0], lo[1], lo[2], lo[3])));
    const int8x16_t WQh = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(hq[0], hq[1], hq[2], hq[3]))), WQl = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(lq[0], lq[1], lq[2], lq[3])));
    const int32x4_t vKI = vdupq_n_s32(KI), vKQ = vdupq_n_s32(KQ), z0 = vdupq_n_s32(0);
    const int8x16_t m127 = vdupq_n_s8(-127), mA = vreinterpretq_s8_u32(vdupq_n_u32(0x0000ffffu)), mB = vreinterpretq_s8_u32(vdupq_n_u32(0xffff0000u)), sg = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(-1, 1, 1, -1)));
    static const uint8_t ix[16] = {3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12};
    const uint8x16_t vix = vld1q_u8(ix);
    int32x4_t ca = z0, cb = z0, cr = z0, ci = z0; int16x8_t oi[2], oq[2];
#pragma GCC unroll 4
    for (int k = 0; k < 4; k++) {
        const int8x16_t v = vmaxq_s8(vld1q_s8((const int8_t *)s + 16 * k), m127);
        int32x4_t ai = vshlq_n_s32(vdotq_s32(z0, v, WIh), 6), aq = vshlq_n_s32(vdotq_s32(z0, v, WQh), 6);
        ai = vrshrq_n_s32(vsubq_s32(vdotq_s32(ai, v, WIl), vKI), PF_QW); aq = vrshrq_n_s32(vsubq_s32(vdotq_s32(aq, v, WQl), vKQ), PF_QW);
        ca = vdotq_s32(ca, v, vandq_s8(v, mA)); cb = vdotq_s32(cb, v, vandq_s8(v, mB));
        cr = vdotq_s32(cr, v, vreinterpretq_s8_u16(vrev32q_u16(vreinterpretq_u16_s8(v))));
        ci = vdotq_s32(ci, v, vmulq_s8(vqtbl1q_s8(v, vix), sg));
        const int16x4_t ni = vqmovn_s32(ai), nq = vqmovn_s32(aq);
        if (k & 1) { oi[k >> 1] = vcombine_s16(vget_low_s16(oi[k >> 1]), ni); oq[k >> 1] = vcombine_s16(vget_low_s16(oq[k >> 1]), nq); }
        else { oi[k >> 1] = vcombine_s16(ni, ni); oq[k >> 1] = vcombine_s16(nq, nq); }
    }
    int8x16x2_t o; o.val[0] = vcombine_s8(vqmovn_s16(oi[0]), vqmovn_s16(oi[1])); o.val[1] = vcombine_s8(vqmovn_s16(oq[0]), vqmovn_s16(oq[1]));
    vst2q_s8(z, o);
    sum[0] += vaddvq_s32(ca); sum[1] += vaddvq_s32(cb); sum[2] += vaddvq_s32(cr); sum[3] += vaddvq_s32(ci);
}
#endif
// Alternating: the decoder takes only each sample's phase, so no weights: the samples go to it as they are, less
// each chain's zero (rounded to a count; held to -127 .. 127), and B's turn onto A (psi) is taken off B's phases
// after the phase kernel (pf_alt_turn: a 16-bit subtraction). The estimator's sums come from every 4th chunk (as
// the zeros): |a|^2, |b|^2, 2 Re, 2 Im (a b*), and Re, Im of a_i+1 b_i* over the chunk's first 15 pairs.
// (cq: each chain's I / Q balance, Q14 - Q' = (ca Q + cb I + 2^13) >> 14 held to -127 .. 127 - for the sample at
// bytes 0, 1 and at 2, 3 (ca, cb, ca, cb); NULL none)
static void pf_alt_dc_c(const uint8_t *s, const int8_t *dz, int8_t *z, const int16_t *cq) {
    for (int i = 0; i < 4 * PF_CH; i++) { const int v = pf_c8((int8_t)s[i]) - dz[i & 3]; z[i] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v); }
    if (cq) for (int i = 0; i < 2 * PF_CH; i++) {
        const int h = 2 * (i & 1), v = (cq[h] * z[2 * i + 1] + cq[h + 1] * z[2 * i] + 8192) >> 14;
        z[2 * i + 1] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
    }
}
static void pf_alt_sums_c(const int8_t *z, int64_t *sum) {
    int64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, s5 = 0, s6 = 0, s7 = 0;
    for (int i = 0; i < PF_CH; i++) {
        const int aI = z[4 * i], aQ = z[4 * i + 1], bI = z[4 * i + 2], bQ = z[4 * i + 3], ea = aI * aI + aQ * aQ, eb = bI * bI + bQ * bQ;
        s0 += ea; s1 += eb; s6 += (int64_t)ea * ea; s7 += (int64_t)eb * eb; s2 += 2 * (aI * bI + aQ * bQ); s3 += 2 * (aQ * bI - aI * bQ);
        if (i < PF_CH - 1) { const int nI = z[4 * i + 4], nQ = z[4 * i + 5]; s4 += nI * bI + nQ * bQ; s5 += nQ * bI - nI * bQ; }
    }
    sum[0] += s0; sum[1] += s1; sum[2] += s2; sum[3] += s3; sum[4] += s4; sum[5] += s5; sum[6] += s6; sum[7] += s7;
}
#ifdef AAF_NEON
static void pf_alt_dc_neon(const uint8_t *s, const int8_t *dz, int8_t *z, const int16_t *cq) {
    const int8x16_t m127 = vdupq_n_s8(-127), dv = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(dz[0], dz[1], dz[2], dz[3])));
    if (!cq) {
#pragma GCC unroll 4
        for (int k = 0; k < 4; k++) vst1q_s8(z + 16 * k, vmaxq_s8(vqsubq_s8(vmaxq_s8(vld1q_s8((const int8_t *)s + 16 * k), m127), dv), m127));
        return;
    }
    const int8x16x4_t r = vld4q_s8((const int8_t *)s); int8x16x4_t v;   // (AI, AQ, BI, BQ of 16 pairs)
    for (int k = 0; k < 4; k++) v.val[k] = vmaxq_s8(vqsubq_s8(vmaxq_s8(r.val[k], m127), vdupq_n_s8(dz[k])), m127);
    for (int c = 0; c < 2; c++) {                                // (Q' of A from AI, AQ; of B from BI, BQ)
        const int8x16_t I = v.val[2 * c], Q = v.val[2 * c + 1]; const int16_t ca = cq[2 * c], cb = cq[2 * c + 1];
        const int16x8_t Il = vmovl_s8(vget_low_s8(I)), Ih = vmovl_high_s8(I), Ql = vmovl_s8(vget_low_s8(Q)), Qh = vmovl_high_s8(Q);
        const int32x4_t a0 = vmlal_n_s16(vmull_n_s16(vget_low_s16(Ql), ca), vget_low_s16(Il), cb), a1 = vmlal_high_n_s16(vmull_high_n_s16(Ql, ca), Il, cb);
        const int32x4_t a2 = vmlal_n_s16(vmull_n_s16(vget_low_s16(Qh), ca), vget_low_s16(Ih), cb), a3 = vmlal_high_n_s16(vmull_high_n_s16(Qh, ca), Ih, cb);
        const int16x8_t q0 = vcombine_s16(vqrshrn_n_s32(a0, 14), vqrshrn_n_s32(a1, 14)), q1 = vcombine_s16(vqrshrn_n_s32(a2, 14), vqrshrn_n_s32(a3, 14));
        v.val[2 * c + 1] = vmaxq_s8(vcombine_s8(vqmovn_s16(q0), vqmovn_s16(q1)), m127);
    }
    vst4q_s8(z, v);
}
#endif
#ifdef PF_SDOT
// the sums with SDOT on a pair's 4 bytes: |a|^2 against the pair masked to A's bytes, |b|^2 to B's, 2 Re(a b*) against
// the pair with its halves swapped, 2 Im(a b*) against (-bQ, bI, aQ, -aI); a_i+1 b_i*: the pairs moved on by one
// (EXT; the last one's next taken as 0) against (bI, bQ, 0, 0) and (-bQ, bI, 0, 0) (TBL)
static void pf_alt_sums_neon(const int8_t *z, int64_t *sum) {
    const int32x4_t z0 = vdupq_n_s32(0); const int8x16_t zb = vdupq_n_s8(0);
    const int8x16_t mA = vreinterpretq_s8_u32(vdupq_n_u32(0x0000ffffu)), mB = vreinterpretq_s8_u32(vdupq_n_u32(0xffff0000u)), sg = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(-1, 1, 1, -1))), sy = vreinterpretq_s8_u32(vdupq_n_u32(pf_pk(-1, 1, 1, 1)));
    static const uint8_t ix[16] = {3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12}, iy[16] = {2, 3, 255, 255, 6, 7, 255, 255, 10, 11, 255, 255, 14, 15, 255, 255}, iz[16] = {3, 2, 255, 255, 7, 6, 255, 255, 11, 10, 255, 255, 15, 14, 255, 255};
    const uint8x16_t vix = vld1q_u8(ix), viy = vld1q_u8(iy), viz = vld1q_u8(iz);
    int32x4_t ca = z0, cb = z0, cr = z0, ci = z0, yr = z0, yi = z0; int64x2_t qa = vdupq_n_s64(0), qb = qa;
    int8x16_t v = vld1q_s8(z);
#pragma GCC unroll 4
    for (int k = 0; k < 4; k++) {
        const int8x16_t vnx = k < 3 ? vld1q_s8(z + 16 * (k + 1)) : zb, vn = vextq_s8(v, vnx, 4);
        const int32x4_t ea = vdotq_s32(z0, v, vandq_s8(v, mA)), eb = vdotq_s32(z0, v, vandq_s8(v, mB));   // (each pair's |a|^2, |b|^2)
        ca = vaddq_s32(ca, ea); cb = vaddq_s32(cb, eb);
        qa = vmlal_high_s32(vmlal_s32(qa, vget_low_s32(ea), vget_low_s32(ea)), ea, ea); qb = vmlal_high_s32(vmlal_s32(qb, vget_low_s32(eb), vget_low_s32(eb)), eb, eb);
        cr = vdotq_s32(cr, v, vreinterpretq_s8_u16(vrev32q_u16(vreinterpretq_u16_s8(v))));
        ci = vdotq_s32(ci, v, vmulq_s8(vqtbl1q_s8(v, vix), sg));
        yr = vdotq_s32(yr, vn, vqtbl1q_s8(v, viy)); yi = vdotq_s32(yi, vn, vmulq_s8(vqtbl1q_s8(v, viz), sy));
        v = vnx;
    }
    sum[0] += vaddvq_s32(ca); sum[1] += vaddvq_s32(cb); sum[2] += vaddvq_s32(cr); sum[3] += vaddvq_s32(ci); sum[4] += vaddvq_s32(yr); sum[5] += vaddvq_s32(yi); sum[6] += vaddvq_s64(qa); sum[7] += vaddvq_s64(qb);
}
#endif
// B's turn off B's phases (every second one), chunk by chunk, each chunk's turn its own; chunks with one chain left
// out lose the other's samples (in place: the samples only move towards the start). The samples' places with them.
// A unit's output written whole (the samples less their zeros, the phases, the places, the steps): the cache lines wholly in it are claimed
// without being read from memory first (DC ZVA, the CPU's block size; AA_PAIR_ZVA=1 - off by default: on the box the
// phases' time moved into the next stage rather than going, the claims themselves cost 3 % of the decoder, and with the
// caches walked through it was 5 us slower, v7 2026-12-15).
#ifdef __aarch64__
static int pf_zva = -1;                                          // (the block's size in bytes, 0: none; 64 on the A55)
#endif
static inline void pf_claim(void *p, size_t n) {
#ifdef __aarch64__
    if (pf_zva < 0) { uint64_t v; __asm__("mrs %0, dczid_el0" : "=r"(v)); pf_zva = !(v & 16) && (v & 15) <= 9 && getenv("AA_PAIR_ZVA") && atoi(getenv("AA_PAIR_ZVA")) ? 4 << (v & 15) : 0; }
    if (!pf_zva) return;
    const uintptr_t B = (uintptr_t)pf_zva; uintptr_t a = ((uintptr_t)p + B - 1) & ~(B - 1); const uintptr_t e = ((uintptr_t)p + n) & ~(B - 1);
    for (; a < e; a += B) __asm__ volatile("dc zva, %0" : : "r"(a) : "memory");
#elif defined(PF_CLAIM_TEST)
    // (test: the claimed lines filled with garbage, not zeros - nothing may read them before they are written)
    uintptr_t a = ((uintptr_t)p + 63) & ~(uintptr_t)63; const uintptr_t e = ((uintptr_t)p + n) & ~(uintptr_t)63;
    if (e > a) memset((void *)a, 0x5a, e - a);
#else
    (void)p; (void)n;
#endif
}
static inline int pf_one_chain(const pf_t *f) {                // (every chunk of the unit the same one chain: 1 A, 2 B)
    const int c0 = f->cmode[0]; if (c0 != 1 && c0 != 2) return 0;
    for (int c = 1; c < f->nch; c++) if (f->cmode[c] != c0) return 0;
    return 1;
}
PF_NI static void pf_alt_turn(pf_t *f, int16_t *P) {
    const int32_t G7 = 7 * f->G, H7 = f->alt == 2 ? f->tau7 : G7 / 2; const int m = f->alt == 2 ? f->am : 0, N = f->N; int n = 0;
    pf_claim(f->so, sizeof(int32_t) * (size_t)(2 * N));          // (the places: up to 2N written below, none read past the unit's count)
    f->mreg = 0; f->lv_n = 0; f->sr_lo = f->sr_hi = 0; f->sr_h = H7;
    if (m) {                                                    // (B a pair or two on: the samples merged in time order; B's from a copy)
        f->uni = 0;
        { int a = 1; for (int c = 0; c < f->nch; c++) if (f->cmode[c]) { a = 0; break; } f->mreg = a && 2 * H7 == G7; }   // (both chains everywhere: the places a straight line but at the two ends - pf_steps' lengths)
        // (and then not written there: so[n] = H7 (n + m) for n in [m, 2N - m) - A_j at 2 j H7, B_j-m H7 on; kept in the
        // table at both ends (32 each side: the steps' lengths there, the carried ones). The places' 16 KB a unit were the
        // merge's main cost on a locked signal, v12. Only where nothing is carried (sov): PF_TI reads them.)
        if (f->mreg && f->lock && !f->nh && f->neon_ok && N >= 64) { f->lv_lo = 32; f->lv_n = 2 * N - 64; f->lv_k = H7; f->lv_b = H7 * m; }
        int16_t *PB = f->A;                                      // (A is free until the steps)
#if defined(AAF_NEON)
        if (f->neon_ok && PF_CH == 16) {
            // (the live stream: B's place found a read on, every unit - so this path, not the in-place one, is the common
            // case there; 25 us a frame of the A55 scalar. 8 at a time where A's 8 and B's 8 are all of chunks with both)
            for (int c = 0; c < f->nch; c++) { const int16x8_t pv = vdupq_n_s16(f->psc[c]);
                for (int k = 0; k < 2; k++) vst1q_s16(PB + 16 * c + 8 * k, vsubq_s16(vld2q_s16(P + 32 * c + 16 * k).val[1], pv)); }
            int j0 = 0;
            if (f->mreg && m < N) {                              // (both chains in every chunk: no modes to look at - A's alone up to m, then A and B in turn; as below)
                const int32x4_t h = vdupq_n_s32(H7), st = vdupq_n_s32(4 * G7); static const int32_t io[4] = {0, 1, 2, 3};
                for (; j0 < m; j0++) { P[n] = P[2 * j0]; f->so[n++] = G7 * j0; }
                for (; j0 + 8 <= N; j0 += 8) {
                    int16x8x2_t o; o.val[0] = vld2q_s16(P + 2 * j0).val[0]; o.val[1] = vld1q_s16(PB + j0 - m);
                    vst2q_s16(P + n, o);
                    if (!f->lv_n || n < f->lv_lo || n + 16 > f->lv_lo + f->lv_n) {
                        int32x4_t a4 = vmlaq_n_s32(vdupq_n_s32(G7 * j0), vld1q_s32(io), G7);
                        for (int k = 0; k < 2; k++) { const int32x4_t b4 = vaddq_s32(a4, h); vst1q_s32(f->so + n + 8 * k, vzip1q_s32(a4, b4)); vst1q_s32(f->so + n + 8 * k + 4, vzip2q_s32(a4, b4)); a4 = vaddq_s32(a4, st); }
                    }
                    n += 16;
                }
            }
            for (int j = j0; j < N;) {
                int ca, cb;
                if (j >= m && j + 8 <= N && (ca = f->cmode[j / PF_CH]) == f->cmode[(j + 7) / PF_CH] && (cb = f->cmode[(j - m) / PF_CH]) == f->cmode[(j - m + 7) / PF_CH]) {
                    // (8 j's whose A's are of one chunk and B's of one: A's if their chunk has them (mode not 2), B's if
                    // theirs has (mode not 1) - both interleaved, as the scalar loop puts them)
                    static const int32_t io[4] = {0, 1, 2, 3};
                    int32x4_t a4 = vmlaq_n_s32(vdupq_n_s32(G7 * j), vld1q_s32(io), G7); const int32x4_t h = vdupq_n_s32(H7), st = vdupq_n_s32(4 * G7);
                    if (ca != 2 && cb != 1) {
                        int16x8x2_t o; o.val[0] = vld2q_s16(P + 2 * j).val[0]; o.val[1] = vld1q_s16(PB + j - m);   // (A's read before the store: n <= 2 j - m)
                        vst2q_s16(P + n, o);
                        if (!f->lv_n || n < f->lv_lo || n + 16 > f->lv_lo + f->lv_n)
                            for (int k = 0; k < 2; k++) { const int32x4_t b4 = vaddq_s32(a4, h); vst1q_s32(f->so + n + 8 * k, vzip1q_s32(a4, b4)); vst1q_s32(f->so + n + 8 * k + 4, vzip2q_s32(a4, b4)); a4 = vaddq_s32(a4, st); }
                        n += 16;
                    } else if (ca != 2 || cb != 1) {
                        const int16x8_t v = ca != 2 ? vld2q_s16(P + 2 * j).val[0] : vld1q_s16(PB + j - m);
                        vst1q_s16(P + n, v);
                        if (ca == 2) a4 = vaddq_s32(a4, h);
                        for (int k = 0; k < 2; k++) { vst1q_s32(f->so + n + 4 * k, a4); a4 = vaddq_s32(a4, st); }
                        n += 8;
                    }
                    j += 8; continue;
                }
                if (f->cmode[j / PF_CH] != 2) { P[n] = P[2 * j]; f->so[n++] = G7 * j; }
                if (j >= m && f->cmode[(j - m) / PF_CH] != 1) { P[n] = PB[j - m]; f->so[n++] = G7 * j + H7; }
                j++;
            }
        } else
#endif
        {
        for (int i = 0; i < N; i++) PB[i] = (int16_t)(P[2 * i + 1] - f->psc[i / PF_CH]);
        for (int j = 0; j < N; j++) {                            // (A_j's output place is never past 2 j: in place)
            if (f->cmode[j / PF_CH] != 2) { P[n] = P[2 * j]; f->so[n++] = G7 * j; }
            if (j >= m && f->cmode[(j - m) / PF_CH] != 1) { P[n] = PB[j - m]; f->so[n++] = G7 * j + H7; }
        }
        }
        for (int i = N - m; i < N; i++) if (f->cmode[i / PF_CH] != 1) { P[n] = PB[i]; f->so[n++] = G7 * (i + m) + H7; }
        if (f->mreg && m < N && !f->lv_n) { f->sr_lo = m; f->sr_hi = 2 * N - m; f->sr_b = H7 * m; }   // (A_j at 2 j - m: so 2 j H7; B_j-m after it)
        else if (!f->lv_n && pf_one_chain(f) && n > 0) { f->sr_lo = 0; f->sr_hi = n; f->sr_b = f->so[0]; f->sr_h = G7; }   // (one chain throughout: A_j at G7 j, B_j-m at G7 j + H7 - a line)
#ifdef PF_SR_CHECK
        for (int k = f->sr_lo; k < f->sr_hi; k++) if (f->so[k] != f->sr_b + f->sr_h * k) { fprintf(stderr, "sr check: so[%d] %d\n", k, f->so[k]); abort(); }
#endif
        f->nz = n; return;
    }
    f->uni = 2 * H7 == G7;
    for (int c = 0; c < f->nch; c++) {
        const int md = f->cmode[c], i0 = c * PF_CH; const int16_t ps = f->psc[c];
        if (!md && n == 2 * i0) {                                // (both, in place: the common case)
            int16_t *q = P + n;
#if defined(AAF_NEON)
            if (f->neon_ok) {                                    // (B's turn off every second phase; the places a straight line, H7 apart)
                const int16x8_t pv = vreinterpretq_s16_s32(vdupq_n_s32((int32_t)((uint32_t)(uint16_t)ps << 16)));
                for (int k = 0; k < 4; k++) vst1q_s16(q + 8 * k, vsubq_s16(vld1q_s16(q + 8 * k), pv));
                static const int32_t io[4] = {0, 1, 2, 3}; const int32x4_t st = vdupq_n_s32(4 * H7);
                int32x4_t v = vmlaq_n_s32(vdupq_n_s32(G7 * i0), vld1q_s32(io), H7);
                for (int k = 0; k < 8; k++) { vst1q_s32(f->so + n + 4 * k, v); v = vaddq_s32(v, st); }
                n += 2 * PF_CH; continue;
            }
#endif
            for (int i = 0; i < PF_CH; i++) { q[2 * i + 1] = (int16_t)(q[2 * i + 1] - ps); f->so[n + 2 * i] = G7 * (i0 + i); f->so[n + 2 * i + 1] = G7 * (i0 + i) + H7; }
            n += 2 * PF_CH; continue;
        }
        f->uni = 0;
#if defined(AAF_NEON)
        if (f->neon_ok && PF_CH == 16) {                         // (the chunk's 16 pairs read first - the output may overlap them - then A's, B's or both)
            int16x8x2_t q[2]; for (int k = 0; k < 2; k++) q[k] = vld2q_s16(P + 2 * i0 + 16 * k);
            const int16x8_t pv = vdupq_n_s16(ps); static const int32_t io[4] = {0, 1, 2, 3};
            if (md) {
                for (int k = 0; k < 2; k++) vst1q_s16(P + n + 8 * k, md == 1 ? q[k].val[0] : vsubq_s16(q[k].val[1], pv));
                int32x4_t v = vmlaq_n_s32(vdupq_n_s32(G7 * i0 + (md == 2 ? H7 : 0)), vld1q_s32(io), G7); const int32x4_t st = vdupq_n_s32(4 * G7);
                for (int k = 0; k < 4; k++) { vst1q_s32(f->so + n + 4 * k, v); v = vaddq_s32(v, st); }
                n += PF_CH;
            } else {
                for (int k = 0; k < 2; k++) { int16x8x2_t o = q[k]; o.val[1] = vsubq_s16(o.val[1], pv); vst2q_s16(P + n + 16 * k, o); }
                if (2 * H7 != G7) { for (int i = 0; i < PF_CH; i++) { f->so[n + 2 * i] = G7 * (i0 + i); f->so[n + 2 * i + 1] = G7 * (i0 + i) + H7; } }
                else { int32x4_t v = vmlaq_n_s32(vdupq_n_s32(G7 * i0), vld1q_s32(io), H7); const int32x4_t st = vdupq_n_s32(4 * H7); for (int k = 0; k < 8; k++) { vst1q_s32(f->so + n + 4 * k, v); v = vaddq_s32(v, st); } }
                n += 2 * PF_CH;
            }
            continue;
        }
#endif
        for (int i = i0; i < i0 + PF_CH; i++) {
            if (md != 2) { P[n] = P[2 * i]; f->so[n++] = G7 * i; }
            if (md != 1) { P[n] = (int16_t)(P[2 * i + 1] - ps); f->so[n++] = G7 * i + H7; }
        }
    }
    if (f->uni) { f->sr_lo = 0; f->sr_hi = n; f->sr_b = 0; }      // (every chunk both, in place: so[n] = H7 n)
    else if (pf_one_chain(f) && n > 0) { f->sr_lo = 0; f->sr_hi = n; f->sr_b = f->so[0]; f->sr_h = G7; }   // (one chain throughout: G7 apart)
#ifdef PF_SR_CHECK
    for (int k = f->sr_lo; k < f->sr_hi; k++) if (f->so[k] != f->sr_b + f->sr_h * k) { fprintf(stderr, "sr check u: so[%d] %d\n", k, f->so[k]); abort(); }
#endif
    f->nz = n;
}
// complex helpers for the estimator (double: a block's few dozen operations)
static void pf_target(pf_t *f, int mode, int32_t *T) {
    double vr[4];
    const double Raa = f->R[0], Rbb = f->R[1], xr = f->R[2], xi = f->R[3];
    int ch = mode == 1 ? 0 : mode == 2 ? 1 : -1;
    if (mode == 3 || f->fb_on) {                               // one chain: the better one (2 dB apart to change)
        const double qa = f->fb_on ? f->e_sa : Raa, qb = f->fb_on ? f->e_sb : Rbb;
        if (f->sel == 0 && qb > 1.585 * qa) f->sel = 1; else if (f->sel == 1 && qa > 1.585 * qb) f->sel = 0;
        ch = f->sel;
    }
    if (ch >= 0 || !f->r_ok) {
        if (ch < 0) ch = 0;
        vr[0] = ch ? 0 : 1; vr[1] = 0; vr[2] = ch ? 1 : 0; vr[3] = 0;
    } else {                                                   // the principal eigenvector of R
        const double h = 0.5 * (Raa - Rbb), lam = 0.5 * (Raa + Rbb) + sqrt(h * h + xr * xr + xi * xi);
        const double a0r = xr, a0i = xi, a1 = lam - Raa;           // (R - lam) v = 0, first row: v = (Rab, lam - Raa)
        const double b0 = lam - Rbb, b1r = xr, b1i = -xi;          // second row: v = (lam - Rbb, conj(Rab))
        const double na = a0r * a0r + a0i * a0i + a1 * a1, nb = b0 * b0 + b1r * b1r + b1i * b1i;
        if (na >= nb) { const double s = na > 0 ? 1 / sqrt(na) : 0; vr[0] = a0r * s; vr[1] = a0i * s; vr[2] = a1 * s; vr[3] = 0; }
        else { const double s = nb > 0 ? 1 / sqrt(nb) : 0; vr[0] = b0 * s; vr[1] = 0; vr[2] = b1r * s; vr[3] = b1i * s; }
        if (na <= 0 && nb <= 0) { vr[0] = 1; vr[1] = vr[2] = vr[3] = 0; }
    }
    if (f->v_ok) {                                             // the turn that makes the old and new weights agree through R: c = vp^H R v
        const double ur = Raa * vr[0] + xr * vr[2] - xi * vr[3], ui = Raa * vr[1] + xr * vr[3] + xi * vr[2];   // (R v): first row Raa vA + Rab vB
        const double wr = xr * vr[0] + xi * vr[1] + Rbb * vr[2], wi = xr * vr[1] - xi * vr[0] + Rbb * vr[3];   // second row conj(Rab) vA + Rbb vB
        double cr = f->vp[0] * ur + f->vp[1] * ui + f->vp[2] * wr + f->vp[3] * wi, ci = f->vp[0] * ui - f->vp[1] * ur + f->vp[2] * wi - f->vp[3] * wr;
        if (!f->r_ok) { cr = f->vp[0] * vr[0] + f->vp[1] * vr[1] + f->vp[2] * vr[2] + f->vp[3] * vr[3]; ci = f->vp[0] * vr[1] - f->vp[1] * vr[0] + f->vp[2] * vr[3] - f->vp[3] * vr[2]; }
        const double m = sqrt(cr * cr + ci * ci);
        if (m > 0) { const double c = cr / m, s = -ci / m; for (int k = 0; k < 4; k += 2) { const double r = vr[k] * c - vr[k + 1] * s, i = vr[k] * s + vr[k + 1] * c; vr[k] = r; vr[k + 1] = i; } }
    }
    memcpy(f->vp, vr, sizeof vr); f->v_ok = 1;
    // the output's power a pair: v^H R v; scaled to PF_AMP rms, each chain's weight divided by its gain
    double p = Raa * (vr[0] * vr[0] + vr[1] * vr[1]) + Rbb * (vr[2] * vr[2] + vr[3] * vr[3]) + 2 * ((vr[0] * vr[2] + vr[1] * vr[3]) * xr + (vr[1] * vr[2] - vr[0] * vr[3]) * xi);
    if (!(p > 1e-6)) p = Raa + Rbb > 1e-6 ? 0.5 * (Raa + Rbb) : 8100.0;
    const double sc = PF_AMP / sqrt(p) * (double)(1 << PF_QW), ka = sc / f->ga, kb = sc / f->gb;
    const double w[4] = {vr[0] * ka, vr[1] * ka, vr[2] * kb, vr[3] * kb};
    for (int k = 0; k < 4; k++) { long q = lrint(w[k]); T[k] = (int32_t)(q > PF_WMAX ? PF_WMAX : q < -PF_WMAX ? -PF_WMAX : q); }
}
// Alternating, a block complete: each chain's power, X and Y smoothed; B's turn psi; which chains make the stream;
// the weights for the next block: A sized, B turned onto A and sized
static void pf_block_alt(aaf_t *d, pf_t *f) {
    const double n = f->bn, a = f->alpha;
    const double ra = f->ba[0] / n, rb = f->ba[1] / n, xr = 0.5 * f->ba[2] / n, xi = -0.5 * f->ba[3] / n, yr = f->ba[4] / n, yi = f->ba[5] / n;   // (X = sum b a* = conj(sum a b*))
    {   // each chain's C/N by M2M4 (signal power sqrt(2 m2^2 - m4) for a constant envelope in Gaussian noise), smoothed over 4 blocks
        static double KA = -1; if (KA < 0) KA = getenv("AAF_PFK") ? atof(getenv("AAF_PFK")) : 0.25;
        const double m4a = f->ba[6] / n, m4b = f->ba[7] / n, sa2 = 2 * ra * ra - m4a, sb2 = 2 * rb * rb - m4b;
        const double Sa = sa2 > 0 ? sqrt(sa2) : 0, Sb = sb2 > 0 ? sqrt(sb2) : 0, ca = fmin(Sa / fmax(ra - Sa, 1e-3 * ra), 1e4), cb = fmin(Sb / fmax(rb - Sb, 1e-3 * rb), 1e4);
        const double k = f->x_ok ? KA : 1.0;
        f->e_sa += k * (ca - f->e_sa); f->e_sb += k * (cb - f->e_sb);
    }
    if (!f->x_ok) { f->Ra = ra; f->Rb = rb; f->Xs[0] = xr; f->Xs[1] = xi; f->Ys[0] = yr; f->Ys[1] = yi; f->x_ok = 1; }
    else { f->Ra = a * f->Ra + (1 - a) * ra; f->Rb = a * f->Rb + (1 - a) * rb; f->Xs[0] = a * f->Xs[0] + (1 - a) * xr; f->Xs[1] = a * f->Xs[1] + (1 - a) * xi; f->Ys[0] = a * f->Ys[0] + (1 - a) * yr; f->Ys[1] = a * f->Ys[1] + (1 - a) * yi; }
    // psi: arg(X Y*) / 2, and of psi, psi + pi the one that leaves X a one-sample turn of the band's middle (T1 less 5.6 MHz)
    const double X0 = f->Xs[0], X1 = f->Xs[1], Y0 = f->Ys[0], Y1 = f->Ys[1], cr = X0 * Y0 + X1 * Y1, ci = X1 * Y0 - X0 * Y1;
    if (cr != 0 || ci != 0) {
        // (|wrap(ax - p0 - wm)| < pi / 2, ax = arg X: Re(X e^-i(p0 + wm)) > 0; e^i p0 = sqrt(C / |C|) with Re >= 0, as p0 in
        // (-pi/2, pi/2]; e^i wm kept while T1 and G stay)
        // (alternating 2: psi feeds only B's turn, lrint(psi 32768 / pi), and the figures - atan2f first, the double one only
        // where the float's could round the other way (within 0.01 of a half: ~2 % of the blocks); the turns exact)
        const int fast = f->alt == 2;
        const double p0 = fast ? 0.5 * (double)atan2f((float)ci, (float)cr) : 0.5 * atan2(ci, cr);
        if (f->T1c != f->wm_t1 || f->G != f->wm_g) { const double wm = 2 * M_PI * ((double)f->T1c / 65536.0 * 22.4e6 - 5.6e6) * (0.5 * f->G / 400e6); f->wm_c = cos(wm); f->wm_s = sin(wm); f->wm_t1 = f->T1c; f->wm_g = f->G; }
        const double cm = sqrt(cr * cr + ci * ci), hr = sqrt(fmax(0.5 * (1 + cr / cm), 0)), hi_ = (ci >= 0 ? 1 : -1) * sqrt(fmax(0.5 * (1 - cr / cm), 0));
        const double er = hr * f->wm_c - hi_ * f->wm_s, ei = hr * f->wm_s + hi_ * f->wm_c;   // (e^i (p0 + wm))
        f->psi = X0 * er + X1 * ei >= 0 ? p0 : p0 + M_PI;
        if (fast) {
            const double q = f->psi * (32768.0 / M_PI), fr = q - floor(q);
            if (fabs(fr - 0.5) < 0.01) { const double pe = 0.5 * atan2(ci, cr); f->psi = X0 * er + X1 * ei >= 0 ? pe : pe + M_PI; d->st.pf_psi_exact++; }
        }
    }
    d->st.pf_fallback = f->fb_on;                              // (B where it should be? pf_lagtest)
    // which chains: both; one alone when asked (modes 1, 2), the better one per block (3), when B is not where it should be,
    // and (getenv AAF_PFDROP=0: never) a chain more than 3 dB under the other (bandwidth/reports/12: U4's rule, there per
    // 136 us unit; here per block, which sweep_est.txt found the better under fast fading), back within 2 dB
    static int drop = -1; static double DR = 2.0, UR_ = 1.25, CAP = 1e9, CUP = 1e9;
    if (drop < 0) { drop = getenv("AAF_PFDROP") ? atoi(getenv("AAF_PFDROP")) : 1; if (getenv("AAF_PFD")) { DR = atof(getenv("AAF_PFD")); UR_ = DR / 1.6; } if (getenv("AAF_PFC")) { CAP = atof(getenv("AAF_PFC")); CUP = CAP * 1.26; } }
    int m = f->amode;
    if (d->pf_mode == 1 || d->pf_mode == 2) m = d->pf_mode;
    else if (d->pf_mode == 3 || f->fb_on) { if (f->sel == 0 && f->e_sb > 1.585 * f->e_sa) f->sel = 1; else if (f->sel == 1 && f->e_sa > 1.585 * f->e_sb) f->sel = 0; m = 1 + f->sel; }
    else if (!drop) m = 0;
    else {
        // (the default rate: a chain left out halves the instants - the colour's own samples - so only one 6 dB under the
        // other, back within 4: p7/rec_fusedual, B 2 dB under A, was left out in 67 % of the blocks by the 3 dB rule, burst
        // noise 0.33 against 0.23; the synthetic echoes' white bar 4.75 levels against 1.49, Rayleigh 20 m/s 18.8 against
        // 21.9 (10 dB: 27.8), 2026-12-16)
        static double DB = -1; if (DB < 0) DB = getenv("AAF_PFDB") ? atof(getenv("AAF_PFDB")) : 4.0;
        const double dr = f->beat ? DB : DR, ur = f->beat ? DB / 1.6 : UR_;
        // (the default rate, weak: a chain under the FM threshold - its C/N under TH - and TR under the other is left out
        // too, back 1 dB above both: its clicks cost more than its samples give - p25w, A at 0 dB, B at 3 - 7: both
        // chains 7 times the temporal noise of B alone. AAF_PFTH / AAF_PFTR, linear; on by default (3.0, 1.41) since
        // 2026-12-17: p25w temporal noise 28.9 / 65.6 / 12.0 -> 11.5 / 8.8 / 10.8, strong records the same, r_wdual 10.31 -> 10.54;
        // TH 2 worse on s0 (19.2), 4 the same but r_wdual 10.61. AAF_PFTH=0: off)
        // (TH 1.6 (2 dB on this figure) since fusion-comb, 2026-12-17: a chain from there up to 6 dB under the other is kept and
        // drawn toward it per sample (pf_comb) - bench set A, A at 1.5 - 2.3 dB and B at 6.2 - 7.7 (this figure: A 2 - 2.9,
        // B 4.5 - 6.4), the picture's noise on flat areas 8.8 - 10.1 -> 7.4 - 7.7 levels, its clicks as few; under 1.6 the
        // weak chain's own steps are too far gone for the turns of the sums over it - p25w with TH 0: clicks 166 -> 384. The
        // cost where both chains lie near or under 3 dB: p26w's noise on flat areas 0.8 -> 1.7 levels, p25w s250b's clicks
        // 49 -> 62; TH 2 or 3 with a kept chain from 1.6 when the other is over 3 - 4 worse there and on set A)
        static double TH = -1, TR = 1.41; if (TH < 0) { TH = getenv("AAF_PFTH") ? atof(getenv("AAF_PFTH")) : 1.6; if (getenv("AAF_PFTR")) TR = atof(getenv("AAF_PFTR")); }
#define PF_WK(x, y) (f->beat && TH > 0 && (x) < TH && TR * (x) < (y))
#define PF_WKS(x, y) (f->beat && TH > 0 && (x) < 1.26 * TH && TR * (x) < 1.26 * (y))
        if (m == 0) { if (dr * f->e_sb < f->e_sa && f->e_sb < CAP) m = 1; else if (dr * f->e_sa < f->e_sb && f->e_sa < CAP) m = 2; else if (PF_WK(f->e_sb, f->e_sa)) m = 1; else if (PF_WK(f->e_sa, f->e_sb)) m = 2; }
        else if (m == 1) { if ((ur * f->e_sb > f->e_sa || f->e_sb > CUP) && !PF_WKS(f->e_sb, f->e_sa)) m = 0; }
        else if (m == 2) { if ((ur * f->e_sa > f->e_sb || f->e_sa > CUP) && !PF_WKS(f->e_sa, f->e_sb)) m = 0; }
#undef PF_WK
#undef PF_WKS
    }
    if (f->fch == 0 && f->e_sb > 1.585 * f->e_sa) f->fch = 1; else if (f->fch == 1 && f->e_sa > 1.585 * f->e_sb) f->fch = 0;
    if (m != f->amode) f->amode_n++;
    f->amode = m; if (m) f->ab_n++;
    f->T0[0] = f->T1[0]; f->T1[0] = (int16_t)lrint(f->psi * (32768.0 / M_PI));   // (B's turn, 65536 a turn: taken off B's phases)
    if (!f->r_ok) f->T0[0] = f->T1[0];
    f->r_ok = 1; f->blocks++;
    memset(f->ba, 0, sizeof f->ba); f->bn = 0;
    d->st.pf_wa += 0.05 * ((m == 1 ? 1.0 : m == 2 ? 0.0 : 0.5) - d->st.pf_wa); d->st.pf_blocks = f->blocks; d->st.pf_psi = f->psi * 180 / M_PI; d->st.pf_drop_share = (double)f->ab_n / (double)f->blocks;
}
// a block is complete: its covariance into the smoothed one, new weights
static void pf_block(aaf_t *d, pf_t *f) {
    if (f->bn <= 0) return;
    if (f->alt) { pf_block_alt(d, f); return; }
    const double n = f->bn;
    for (int k = 0; k < 4; k++) { const double v = f->ba[k] / n * (k >= 2 ? 0.5 : 1.0); f->R[k] = f->r_ok ? f->alpha * f->R[k] + (1 - f->alpha) * v : v; }
    f->r_ok = 1; f->blocks++;
    memcpy(f->T0, f->T1, sizeof f->T0); pf_target(f, d->pf_mode, f->T1);
    memset(f->ba, 0, sizeof f->ba); f->bn = 0;
    const double wa = f->vp[0] * f->vp[0] + f->vp[1] * f->vp[1];
    d->st.pf_wa += 0.05 * (wa - d->st.pf_wa); d->st.pf_blocks = f->blocks;
}
// raw sums of this unit's gains into the block's equalised ones
static inline void pf_bflush(pf_t *f) {
    if (!f->bcn) return;
    f->ua += f->bs[0]; f->ub += f->bs[1];
    if (f->alt) { f->ua4 += f->bs[6]; f->ub4 += f->bs[7]; f->un += f->bcn * PF_CH; for (int k = 0; k < 8; k++) f->ba[k] += (double)f->bs[k]; f->bn += f->bcn * PF_CH; f->bcn = 0; memset(f->bs, 0, sizeof f->bs); return; }   // (each chain is sized by its own power: no gains)
    f->ba[0] += (double)f->bs[0] / (f->ga * f->ga); f->ba[1] += (double)f->bs[1] / (f->gb * f->gb);
    f->ba[2] += (double)f->bs[2] / (f->ga * f->gb); f->ba[3] += (double)f->bs[3] / (f->ga * f->gb);
    f->bn += f->bcn * PF_CH; f->bcn = 0; memset(f->bs, 0, sizeof f->bs);
}
// Alternating: B one native sample after A, half way between A's? Turned onto A (psi), B's phase is the mean of the
// two A's around it where the frequency changes as where it does not: u0 = b^2 conj(a_i a_i+1) keeps its turn over
// the 32 pairs (|sum u0| / sum |u0| near 1, but for the noise). B a read late (with a_i+1) makes u+ = b^2 conj(a_i+1^2)
// the steady one and u0 turn with every change of frequency; a read early (with a_i), u- = b^2 conj(a_i^2). (Where
// the frequency holds, all three are steady: no evidence either way. |X| against |Y| was tried first: each
// antenna's own echo makes them differ as much as a read off does.)
static void pf_midtest(aaf_t *d, pf_t *f, const uint8_t *s) {
    const double c = cos(f->psi), sn = sin(f->psi);
    double s0r = 0, s0i = 0, spr = 0, spi = 0, smr = 0, smi = 0, m0 = 0, mp = 0, mm = 0;
    for (int i = 0; i < 31; i++) {
        const double ar = (int8_t)s[4 * i], ai = (int8_t)s[4 * i + 1], br0 = (int8_t)s[4 * i + 2], bi0 = (int8_t)s[4 * i + 3], nr = (int8_t)s[4 * i + 4], ni = (int8_t)s[4 * i + 5];
        const double br = br0 * c + bi0 * sn, bi = bi0 * c - br0 * sn;          // b e^(-j psi)
        const double qr = br * br - bi * bi, qi = 2 * br * bi;                   // its square
        const double pr = ar * nr - ai * ni, pi = ar * ni + ai * nr;             // a_i a_i+1
        const double nr2 = nr * nr - ni * ni, ni2 = 2 * nr * ni, ar2 = ar * ar - ai * ai, ai2 = 2 * ar * ai;
        const double u0r = qr * pr + qi * pi, u0i = qi * pr - qr * pi, upr = qr * nr2 + qi * ni2, upi = qi * nr2 - qr * ni2, umr = qr * ar2 + qi * ai2, umi = qi * ar2 - qr * ai2;
        s0r += u0r; s0i += u0i; spr += upr; spi += upi; smr += umr; smi += umi;
        m0 += u0r * u0r + u0i * u0i; mp += upr * upr + upi * upi; mm += umr * umr + umi * umi;
    }
    if (m0 <= 0 || mp <= 0 || mm <= 0) return;                 // (coherence |sum u|^2 / (31 sum |u|^2): 1 when u keeps its turn)
    const double c0 = (s0r * s0r + s0i * s0i) / (31 * m0), cp = (spr * spr + spi * spi) / (31 * mp), cm = (smr * smr + smi * smi) / (31 * mm);
    f->e_dl += 0.03125 * ((fmax(cp, cm) - c0) - f->e_dl); f->e_sm += 0.03125 * (c0 - f->e_sm); f->e_rl += 0.03125 * (fmax(cp, cm) - f->e_rl);
    f->e_n++;
    if (f->e_n >= 32 && d->pf_mode == 0 && fmin(f->e_sa, f->e_sb) > 2.0) {   // (a chain under 3 dB C/N: its noise alone, no evidence; it is left out anyway)
        const double ev = f->e_dl;
        if (!f->fb_on && ev > PF_MID_IN) { if (++f->fb_cnt >= 8) { f->fb_on = 1; f->fb_cnt = 0; d->st.pf_fallbacks++; f->sel = f->e_sb > f->e_sa; } }
        else if (f->fb_on && ev < PF_MID_OUT) { if (++f->fb_cnt >= 16) { f->fb_on = 0; f->fb_cnt = 0; } }
        else f->fb_cnt = 0;
        d->st.pf_lag_ev = ev;
    }
    d->st.pf_rho = f->e_sm; d->st.pf_rho_lag = f->e_rl;
}
// The pairs simultaneous? On the first 32 pairs of every 4th block: the coherence at lag 0 and at +-1 pair, and each
// chain's C/N by M2M4 (signal power sqrt(2 m2^2 - m4) for a constant envelope in Gaussian noise). With equal C/N per
// chain c, simultaneous pairs have |rho|^2 = c_a c_b / ((1 + c_a)(1 + c_b)); far less is not simultaneous.
static void pf_lagtest(aaf_t *d, pf_t *f, const uint8_t *s) {
    double c0r = 0, c0i = 0, cpr = 0, cpi = 0, cmr = 0, cmi = 0, pa = 0, pb = 0, qa = 0, qb = 0;
    for (int i = 0; i < 32; i++) {
        const double aI = (int8_t)s[4 * i], aQ = (int8_t)s[4 * i + 1], bI = (int8_t)s[4 * i + 2], bQ = (int8_t)s[4 * i + 3], ea = aI * aI + aQ * aQ, eb = bI * bI + bQ * bQ;
        c0r += aI * bI + aQ * bQ; c0i += aQ * bI - aI * bQ; pa += ea; pb += eb; qa += ea * ea; qb += eb * eb;
        if (i < 31) {
            const double nI = (int8_t)s[4 * i + 6], nQ = (int8_t)s[4 * i + 7], mI = (int8_t)s[4 * i + 4], mQ = (int8_t)s[4 * i + 5];
            cpr += aI * nI + aQ * nQ; cpi += aQ * nI - aI * nQ; cmr += mI * bI + mQ * bQ; cmi += mQ * bI - mI * bQ;
        }
    }
    if (pa <= 0 || pb <= 0) return;
    if (f->alt) { pf_midtest(d, f, s); return; }               // (alternating: the chains' C/N come from the block's sums)
    const double r0 = (c0r * c0r + c0i * c0i) / (pa * pb), rl = fmax(cpr * cpr + cpi * cpi, cmr * cmr + cmi * cmi) / (pa * pb) * (32.0 / 31.0) * (32.0 / 31.0);
    const double ma = pa / 32, mb = pb / 32, sa2 = 2 * ma * ma - qa / 32, sb2 = 2 * mb * mb - qb / 32;
    const double Sa = sa2 > 0 ? sqrt(sa2) : 0, Sb = sb2 > 0 ? sqrt(sb2) : 0, ca = Sa / fmax(ma - Sa, 1e-3 * ma), cb = Sb / fmax(mb - Sb, 1e-3 * mb);
    const double k = f->e_n < 8 ? 1.0 / (f->e_n + 1) : 0.125, ca_ = fmin(ca, 1e4), cb_ = fmin(cb, 1e4);
    f->e_sa += k * (ca_ - f->e_sa); f->e_sb += k * (cb_ - f->e_sb);
    f->e_r0 += k * (r0 - f->e_r0); f->e_rl += k * (rl - f->e_rl); f->e_n++;
    // The evidence: the neighbour lag's coherence less lag 0's, over their sum, each test weighted by how coherent it is.
    // Simultaneous pairs: lag 0 is the best wherever the picture changes within the 32 pairs (under 0), on a flat
    // picture the lags are alike (0: no evidence either way, and there a lag does no harm: the weights take the turn);
    // a chain in a fade or noise alone weighs little. Pairs a pair or so apart: over 0. (The coherence the chains' own
    // C/N predict was tried first: its M2M4 figures from 32 pairs went wrong under slow fading - false alarms.)
    // (smoothed over 32 tests, 1.1 ms at G = 36: one chain weak, a test's figures are noisy, and 8 gave false alarms)
    f->e_dl += 0.03125 * ((rl - r0) - f->e_dl); f->e_sm += 0.03125 * ((rl + r0) - f->e_sm);
    if (!f->alt && f->e_n >= 32 && d->pf_mode == 0 && f->e_sm > 0.05) {
        const double ev = f->e_dl / f->e_sm;
        if (!f->fb_on && ev > 0.04) { if (++f->fb_cnt >= 8) { f->fb_on = 1; f->fb_cnt = 0; d->st.pf_fallbacks++; f->sel = f->e_sb > f->e_sa; } }
        else if (f->fb_on && ev < -0.03) { if (++f->fb_cnt >= 16) { f->fb_on = 0; f->fb_cnt = 0; } }
        else f->fb_cnt = 0;
        d->st.pf_lag_ev = ev;
    }
    d->st.pf_rho = sqrt(fmax(f->e_r0, 0)); d->st.pf_rho_lag = sqrt(fmax(f->e_rl, 0)); if (!f->alt) d->st.pf_fallback = f->fb_on;
    d->st.pf_snr_a = 10 * log10(fmax(f->e_sa, 1e-3)); d->st.pf_snr_b = 10 * log10(fmax(f->e_sb, 1e-3));
}
// a unit's pairs, alternating: the samples less the zeros into f->z (all 2N), the sums every 4th chunk, each chunk's
// turn (straight from block k - 1's to block k's over block k + 1, as the weights of the simultaneous pairs) and chains
// (alt 2) Which A's B sits between: the radio's two channels start a unit in either order, so B_i comes after A_i
// or after A_i+1 (or, rarely, A_i+2; bandwidth/fusiondec/lab_lead.py: 70 / 27 / 0.5 % of the units at hclk 300), and
// the stamps do not tell. Turned onto A, B is half way between its two A's in phase: u_m = b_i^2 conj(a_i+m a_i+m+1)
// keeps its turn for the right m wherever the frequency changes (the wrong ones turn with it). On 8 windows of 16
// pairs spread over the unit, the coherence |sum u|^2 / (16 sum |u|^2) of each m summed; the best taken when it
// leads the second by 0.6 (of 8), else the unit before's kept. The same test of A against its own neighbours
// (a_j+1 between a_j and a_j+2) says what the right m should score: none near it (both chains with a signal) = B
// not where any m puts it - the better chain alone (fallback).
static void pf_alt_place(aaf_t *d, pf_t *f, const uint8_t *s) {
    const int N = f->N, W = 8, L = 16; double sc[3] = {0, 0, 0}, sA = 0; const double zc[4] = {f->dc[0] / 16.0, f->dc[1] / 16.0, f->dc[2] / 16.0, f->dc[3] / 16.0};
    const int own = !(d->st.pf_units & 15);
    const float zf[4] = {(float)zc[0], (float)zc[1], (float)zc[2], (float)zc[3]};
    for (int w = 0; w < W; w++) {
        const int i0 = (int)((int64_t)(N - L - 4) * w / (W - 1));
        // (single precision, 4 lanes: ~9 us a unit of the A55 in double, v16. Each score to some 1e-6 of the double's:
        // the choice of m moves only where two scores lie that close to each other or to the margin)
        float far[L + 5], fai[L + 5], fqr[L], fqi[L], fPr[L + 4], fPi[L + 4];
        for (int i = 0; i < L + 3; i++) { far[i] = (float)(int8_t)s[4 * (i0 + i)] - zf[0]; fai[i] = (float)(int8_t)s[4 * (i0 + i) + 1] - zf[1]; }
        far[L + 3] = far[L + 4] = fai[L + 3] = fai[L + 4] = 0;
        for (int i = 0; i < L; i++) { const float br = (float)(int8_t)s[4 * (i0 + i) + 2] - zf[2], bi = (float)(int8_t)s[4 * (i0 + i) + 3] - zf[3]; fqr[i] = br * br - bi * bi; fqi[i] = 2 * br * bi; }
        float fur[3], fui[3], fuu[3];
#if defined(AAF_NEON)
        for (int k = 0; k < L + 4; k += 4) {
            const float32x4_t a0 = vld1q_f32(far + k), a1 = vld1q_f32(far + k + 1), b0 = vld1q_f32(fai + k), b1 = vld1q_f32(fai + k + 1);
            vst1q_f32(fPr + k, vsubq_f32(vmulq_f32(a0, a1), vmulq_f32(b0, b1))); vst1q_f32(fPi + k, vaddq_f32(vmulq_f32(a0, b1), vmulq_f32(b0, a1)));
        }
        for (int m = 0; m < 3; m++) {
            float32x4_t sr = vdupq_n_f32(0), si = sr, ss = sr;
            for (int i = 0; i < L; i += 4) {
                const float32x4_t q_r = vld1q_f32(fqr + i), q_i = vld1q_f32(fqi + i), pr = vld1q_f32(fPr + i + m), pi = vld1q_f32(fPi + i + m);
                const float32x4_t xr = vaddq_f32(vmulq_f32(q_r, pr), vmulq_f32(q_i, pi)), xi = vsubq_f32(vmulq_f32(q_i, pr), vmulq_f32(q_r, pi));
                sr = vaddq_f32(sr, xr); si = vaddq_f32(si, xi); ss = vaddq_f32(ss, vaddq_f32(vmulq_f32(xr, xr), vmulq_f32(xi, xi)));
            }
            fur[m] = vaddvq_f32(sr); fui[m] = vaddvq_f32(si); fuu[m] = vaddvq_f32(ss);
        }
#else
        for (int k = 0; k < L + 4; k++) { fPr[k] = far[k] * far[k + 1] - fai[k] * fai[k + 1]; fPi[k] = far[k] * fai[k + 1] + fai[k] * far[k + 1]; }
        for (int m = 0; m < 3; m++) {
            float sr[4] = {0}, si[4] = {0}, ss[4] = {0};
            for (int i = 0; i < L; i++) {
                const float pr = fPr[i + m], pi = fPi[i + m], xr = fqr[i] * pr + fqi[i] * pi, xi = fqi[i] * pr - fqr[i] * pi;
                sr[i & 3] += xr; si[i & 3] += xi; ss[i & 3] += xr * xr + xi * xi;
            }
            fur[m] = (sr[0] + sr[1]) + (sr[2] + sr[3]); fui[m] = (si[0] + si[1]) + (si[2] + si[3]); fuu[m] = (ss[0] + ss[1]) + (ss[2] + ss[3]);
        }
#endif
        for (int m = 0; m < 3; m++) if (fuu[m] > 0) sc[m] += ((double)fur[m] * fur[m] + (double)fui[m] * fui[m]) / (L * (double)fuu[m]);
        if (!own) continue;                                          // (A's own test: the figures only (pf_rho_lag), 1 unit in 16)
        double ar[L + 3], ai[L + 3];
        for (int i = 0; i < L + 3; i++) { ar[i] = (int8_t)s[4 * (i0 + i)] - zc[0]; ai[i] = (int8_t)s[4 * (i0 + i) + 1] - zc[1]; }
        double ur = 0, ui = 0, uu = 0;                              // (A's own: a_j+1 between a_j and a_j+2)
        for (int i = 0; i < L; i++) {
            const double cr = ar[i + 1] * ar[i + 1] - ai[i + 1] * ai[i + 1], ci = 2 * ar[i + 1] * ai[i + 1];
            const double pr = ar[i] * ar[i + 2] - ai[i] * ai[i + 2], pi = ar[i] * ai[i + 2] + ai[i] * ar[i + 2];
            const double xr = cr * pr + ci * pi, xi = ci * pr - cr * pi; ur += xr; ui += xi; uu += xr * xr + xi * xi;
        }
        if (uu > 0) sA += (ur * ur + ui * ui) / (L * uu);
    }
    int b = 0; for (int m = 1; m < 3; m++) if (sc[m] > sc[b]) b = m;
    double sec = -1; for (int m = 0; m < 3; m++) if (m != b && sc[m] > sec) sec = sc[m];
    if (sc[b] - sec > 0.6) { if (b != f->am) { f->am = b; f->am_changes++; } }
    else if (f->so_m >= 0 && f->so_m != f->am) { f->am = f->so_m; f->am_changes++; d->st.pf_stamp_units++; }   // (the test undecided - a flat scene, no picture: the end stamps' place where they are sure, else the unit before's)
    else if (f->so_m >= 0) d->st.pf_stamp_units++;
    memcpy(f->am_sc, sc, sizeof sc); if (own) f->am_ref = sA;
    if (f->kind) { d->st.pf_am = f->am; d->st.pf_am_changes = f->am_changes; return; }   // (one antenna on both: its place only, not the fallback's figures)
    // B where none of the places puts it: no m wins (all turn with the picture alike), unit after unit, both chains
    // with a signal (6 dB): the share of such units over the last 16 or so. (A's test against its own neighbours,
    // 80 cycles apart, was tried as the yardstick first: the colour subcarrier bends the phase over that span, and
    // one weak chain made it say "misplaced".) A picture without change in the windows decides nothing either: a
    // flat scene can take the stream to one chain until the picture moves (bandwidth/fusiondec: the cost is the
    // combining's 3 dB there, no worse).
    if (d->pf_mode == 0 && fmin(f->e_sa, f->e_sb) > 4.0 && f->blocks > 64) {
        f->e_rl += 0.0625 * (sc[b] - f->e_rl); f->e_sm += 0.0625 * (sec - f->e_sm);   // (the best m's score and the second's, smoothed over some 16 units)
        f->e_dl = f->e_rl > 0 ? f->e_sm / f->e_rl : 0;
        if (++f->e_n < 32) return;                             // (the smoothing filled first)
        if (!f->fb_on && f->e_dl > PF_PLACE_IN) { f->fb_on = 1; f->fb_cnt = 0; d->st.pf_fallbacks++; f->sel = f->e_sb > f->e_sa; }
        else if (f->fb_on && f->e_dl < PF_PLACE_OUT) f->fb_on = 0;
        d->st.pf_lag_ev = f->e_dl;
    }
    d->st.pf_fallback = f->fb_on; d->st.pf_am = f->am; d->st.pf_am_changes = f->am_changes; d->st.pf_rho = sc[b] / W; d->st.pf_rho_lag = f->am_ref / W;
}
PF_NI static void pf_alt_unit(aaf_t *d, pf_t *f, const uint8_t *s) {
    int64_t dt[4] = {0, 0, 0, 0}; f->ua = f->ub = 0; f->ua4 = f->ub4 = 0; f->un = 0;
    int8_t dz[4]; for (int k = 0; k < 4; k++) dz[k] = (int8_t)((f->dc[k] + 8) >> 4);
    // (each chain's I / Q balance, aaf_set_pair_iqbal: mode 59's numbers, Q14 - the channels' chains: A, B; a kind unit's one)
    int16_t cqv[4]; const int16_t *cq = NULL;
    if (d->pf_iq && d->iq_mode) {
        const int ch[2] = {f->kind == 2 ? 1 : 0, f->kind == 1 ? 0 : 1};
        for (int h = 0; h < 2; h++) { cqv[2 * h] = (int16_t)lrint(16384.0 * (1.0f + f->sn_iq[ch[h]][0])); cqv[2 * h + 1] = (int16_t)lrint(16384.0 * f->sn_iq[ch[h]][1]); }   // (iq_a1's, as the second stage left them: d's serially)
        cq = cqv;
    }
    static int sfirst = -1; if (sfirst < 0) sfirst = getenv("AAF_STAMP_FIRST") && atoi(getenv("AAF_STAMP_FIRST"));
    // (kind units too: the radio's channels start such a unit in either order as any other - box 2026-12-16, kind 1
    // units half and half; B's place assumed the first before)
    if (f->alt == 2 && (f->kind || !sfirst)) { PM(16); pf_alt_place(d, f, s); PM(12); }   // (the stamps: pf_alt_place's tie-break)
    else if (f->alt == 2 && !f->kind) {
        // (AAF_STAMP_FIRST=1, a trial: B's place from the end stamps where they are sure, the test on the samples only
        // every 16th unit as a check - 3 checks running that pick another place, and the stamps are not taken for 4096
        // units. Not the default: the stamps are wrong in 2 % of the sure units (fusion-radio BENCH.md), and a unit with
        // B misplaced is a stripe of noise - on the synthetic bars, 2 % wrong stamps took the white bar's noise from
        // under one chain's to 5 dB over it, 2026-12-15.)
        const int stamp = f->so_m >= 0 && f->st_off <= 0;
        if (f->st_off > 0) f->st_off--;
        if (!stamp || !(d->st.pf_units & 15)) {
            PM(16); pf_alt_place(d, f, s); PM(12);
            if (stamp) {
                d->st.pf_stamp_checks++;
                if (f->am != f->so_m) { d->st.pf_stamp_disagree++; if (++f->st_bad >= 3) { f->st_off = 4096; f->st_bad = 0; d->st.pf_stamp_off++; } }
                else f->st_bad = 0;
            }
        }
        if (stamp && f->st_off <= 0) { if (f->am != f->so_m) { f->am = f->so_m; f->am_changes++; d->st.pf_am_changes = f->am_changes; } d->st.pf_am = f->am; d->st.pf_stamp_units++; }
    }   // (PM 16: B's place, 17: the blocks' weights)
    const int m = f->alt == 2 && !f->kind ? f->am : 0;
    (void)m;
    // (the cost governor: this unit as one chain - asked for (aaf_pair_cheap: the decoder behind), or both chains weak:
    // under GOVW (AAF_GOVW, linear C/N by M2M4; 0, off, by default - 3.0 tried), back 1 dB above either. The chain: fch,
    // the better by its own noise (2 dB to change). Only where the estimator would take both: its own choice stands)
    f->gov = 0;
    if (f->alt == 2 && f->beat && !f->kind && f->x_ok && f->amode == 0) {
        static double GW = -1; if (GW < 0) GW = getenv("AAF_GOVW") ? atof(getenv("AAF_GOVW")) : 0;   // (off by default: with PFTH on it gave nothing - p25w s250b 10.79 -> 11.00, r_wdual 10.54 -> 10.27)
        if (GW > 0) { if (!f->gw && f->e_sa < GW && f->e_sb < GW) f->gw = 1; else if (f->gw && (f->e_sa > 1.26 * GW || f->e_sb > 1.26 * GW)) f->gw = 0; }
        else f->gw = 0;
        if (f->gw || d->pf_cheap) { f->gov = 1 + f->fch; d->st.pf_gov_units++; if (f->gw) d->st.pf_gov_weak++; }
    }
    pf_claim(f->z, (size_t)(4 * PF_CH * f->nch));                // (all of it written below, chunk by chunk)
    if (f->kind) {                                              // (one antenna on both channels: its samples in turn, as they are - no turn, no sums, no place)
        for (int c = 0; c < f->nch; c++) {
#ifdef AAF_NEON
            if (!d->ref) pf_alt_dc_neon(s + 4 * PF_CH * c, dz, f->z + 4 * PF_CH * c, cq); else
#endif
            pf_alt_dc_c(s + 4 * PF_CH * c, dz, f->z + 4 * PF_CH * c, cq);
            f->psc[c] = 0; f->cmode[c] = 0;
        }
        d->st.pf_kind_units++;
        return;
    }
    // (one choice of chains a unit, the one it began with - a block's new one from the next unit: pf_comb weighs a unit's
    // chains as a whole, and a unit of both and one chain in turn was left at equal weights where both - bench set A, the
    // noise on flat areas 8.3 - 9.2 levels against 7.6 - 7.8, clicks 2 - 4 times. fusion-comb)
    const int um = f->x_ok ? f->amode : -1;
    for (int c = 0; c < f->nch; c++, s += 4 * PF_CH) {
        int8_t *z = f->z + 4 * PF_CH * c;
#ifdef AAF_NEON
        if (!d->ref) pf_alt_dc_neon(s, dz, z, cq); else
#endif
        pf_alt_dc_c(s, dz, z, cq);
        if (!(c & 3) && (c + 1) * PF_CH + m <= f->N) {
            pf_dc_sums(s, dt);
            const int8_t *za = z;
            if (m) {                                              // (B with the A before it, m pairs on: the next chunk's zero taken off now - again in its turn)
#ifdef AAF_NEON
                if (!d->ref) pf_alt_dc_neon(s + 4 * PF_CH, dz, z + 4 * PF_CH, cq); else
#endif
                pf_alt_dc_c(s + 4 * PF_CH, dz, z + 4 * PF_CH, cq);
                for (int i = 0; i < PF_CH; i++) { memcpy(f->zal + 4 * i, z + 4 * (i + m), 2); memcpy(f->zal + 4 * i + 2, z + 4 * i + 2, 2); }
                za = f->zal;
            }
#ifdef PF_SDOT
            if (!d->ref) pf_alt_sums_neon(za, f->bs); else
#endif
            pf_alt_sums_c(za, f->bs);
            f->bcn++;
            if (f->alt == 1 && f->acb == 0 && (f->blocks & (PF_ALT_EVERY - 1)) == 0 && c + 2 <= f->nch) pf_lagtest(d, f, s);
        }
        f->psc[c] = (int16_t)(f->T0[0] + (int32_t)(int16_t)(f->T1[0] - f->T0[0]) * (2 * f->acb + 1) / (2 * f->bch));   // (32-bit: |the product| under 2^31, the same quotient)
        f->cmode[c] = (uint8_t)(f->gov ? f->gov : f->x_ok ? (um >= 0 ? um : f->amode) : 1);   // (until the first block: A alone; the governor's unit: its chain; um: the unit's, above)
        if (++f->acb == f->bch) { pf_bflush(f); if (f->bn > 0) { PM(17); pf_block(d, f); PM(12); } f->acb = 0; }
    }
    pf_bflush(f);
    const int64_t np = (int64_t)((f->nch + 3) / 4) * PF_CH;
    for (int k = 0; k < 4; k++) { if (f->dn >= 256 * np) f->dsum[k] -= f->dsum[k] / 256; f->dsum[k] += dt[k]; }
    if (f->dn < 256 * np) f->dn += np;
    for (int k = 0; k < 4; k++) { const int64_t den = f->dn, q = (f->dsum[k] * 16 + (f->dsum[k] >= 0 ? den / 2 : -den / 2)) / den; f->dc[k] = (int16_t)(q > 2047 ? 2047 : q < -2047 ? -2047 : q); }
    f->ua *= 4; f->ub *= 4;                                      // (the power from a quarter of the pairs)
    d->st.pf_snr_a = 10 * log10(fmax(f->e_sa, 1e-3)); d->st.pf_snr_b = 10 * log10(fmax(f->e_sb, 1e-3));   // (the figures: once a unit)
}

// a unit's pairs, chunk by chunk, block by block: combined samples into f->z
PF_NI static void pf_fuse_unit(aaf_t *d, pf_t *f, const uint8_t *s) {
    if (f->alt) { pf_alt_unit(d, f, s); return; }
    int64_t dt[4] = {0, 0, 0, 0}; f->ua = f->ub = 0;
    for (int c = 0; c < f->nch; c++, s += 4 * PF_CH) {
        const int cb = f->bcn + f->bn / PF_CH;                  // (the chunk's place in its block)
        if (!(c & 3)) pf_dc_sums(s, dt);
        if (cb == 0 && (f->blocks & (f->alt ? PF_ALT_EVERY - 1 : 3)) == 0 && c + 2 <= f->nch) pf_lagtest(d, f, s);   // (a block's first chunk, one block in 4: are the pairs simultaneous)
        int32_t W[4];
        for (int k = 0; k < 4; k++) W[k] = f->T0[k] + (int32_t)(((int64_t)(f->T1[k] - f->T0[k]) * (2 * cb + 1)) / (2 * f->bch));
#ifdef PF_SDOT
        if (!d->ref) pf_fuse_neon(s, W, f->dc, f->z + 2 * PF_CH * c, f->bs); else
#endif
        pf_fuse_c(s, W, f->dc, f->z + 2 * PF_CH * c, f->bs);
        f->bcn++;
        if (cb == f->bch - 1) { pf_bflush(f); pf_block(d, f); }
    }
    pf_bflush(f);                                               // (the gains may change with the next unit)
    for (int i = 0; i < f->N; i++) f->so[i] = 7 * f->G * i;
    f->nz = f->N;
    // the chains' zero for the next unit: means over the pairs looked at (a quarter), the last 256 units' worth
    const int64_t np = (int64_t)((f->nch + 3) / 4) * PF_CH;
    for (int k = 0; k < 4; k++) { if (f->dn >= 256 * np) f->dsum[k] -= f->dsum[k] / 256; f->dsum[k] += dt[k]; }
    if (f->dn < 256 * np) f->dn += np;
    for (int k = 0; k < 4; k++) { const int64_t den = f->dn, q = (f->dsum[k] * 16 + (f->dsum[k] >= 0 ? den / 2 : -den / 2)) / den; f->dc[k] = (int16_t)(q > 2047 ? 2047 : q < -2047 ? -2047 : q); }
}

// ---------------------------------------------------------------- phase
static void pf_atab(pf_t *f) {
    f->atab = malloc(65536 * sizeof(int16_t)); if (!f->atab) return;
#ifdef AAF_PH32
    for (int v = 0; v < 65536; v++) f->atab[v] = angle_model32((int8_t)(v & 255), (int8_t)(v >> 8), 0, 0, 0, 0);
#else
    for (int v = 0; v < 65536; v++) f->atab[v] = angle_model((int8_t)(v & 255), (int8_t)(v >> 8), 0.0f, 0.0f, 1.0f, 0.0f);
#endif
}
#if defined(AAF_NEON) && defined(AAF_FP16)
// phases_neon's arithmetic with a zero of 0 and no I / Q balance (those steps leave every value as it is), on samples
// in time order: 16 a pass
static void pf_phases_neon(const int8_t *z, int n, int16_t *P) {
    const float16x8_t c1 = vdupq_n_f16(AT_C1), c3 = vdupq_n_f16(AT_C3), c5 = vdupq_n_f16(AT_C5); const uint16x8_t kc = vdupq_n_u16(0xc000);
    for (int i = 0; i < n; i += 16) {
        const int8x16x2_t v = vld2q_s8(z + 2 * i);
#pragma GCC unroll 2
        for (int h = 0; h < 2; h++) {
            const int16x8_t I = h ? vmovl_high_s8(v.val[0]) : vmovl_s8(vget_low_s8(v.val[0])), Q = h ? vmovl_high_s8(v.val[1]) : vmovl_s8(vget_low_s8(v.val[1]));
            const float16x8_t fx = vcvtq_f16_s16(I), fy = vcvtq_f16_s16(Q);
            const uint16x8_t sw = vcagtq_f16(fy, fx); const float16x8_t den = vbslq_f16(sw, fy, fx), num = vbslq_f16(sw, fx, fy);
            float16x8_t r = vrecpeq_f16(den); uint16x8_t q = vsriq_n_u16(vreinterpretq_u16_f16(den), sw, 1);
            r = vmulq_f16(num, r); q = vandq_u16(q, kc);
            const float16x8_t r2 = vmulq_f16(r, r); float16x8_t pl = vfmaq_f16(c3, r2, c5); pl = vfmaq_f16(c1, pl, r2); pl = vmulq_f16(pl, r);
            int16x8_t t = vcvtnq_s16_f16(pl); t = veorq_s16(t, vreinterpretq_s16_u16(sw)); t = vaddq_s16(t, vreinterpretq_s16_u16(q));
            vst1q_s16(P + i + 8 * h, t);
        }
    }
}
#endif
PF_NI static void pf_phases(const aaf_t *d, pf_t *f, const int8_t *z, int n, int16_t *P) {
#if defined(AAF_NEON) && defined(AAF_FP16)
    if (!d->ref) { pf_claim(P, sizeof(int16_t) * (size_t)n); pf_phases_neon(z, n, P); return; }
#endif
    (void)d;
    for (int i = 0; i < n; i++) P[i] = f->atab[(uint8_t)z[2 * i] | (uint16_t)(uint8_t)z[2 * i + 1] << 8];
}

// ---------------------------------------------------------------- steps and slots
// where each sample's native sample starts (bins): simultaneous, the 22.4 MS/s sample its place falls in; alternating,
// every read its own native sample (its place)
// a sample's native start: from the 32-bit places when the unit's are not written out (sov: on the read grid, nothing carried)
// (lv: the places so[j] = lv_k j + lv_b for j in [lv_lo, lv_lo + lv_n), not written - pf_alt_turn)
#define PF_SO(f, j) ((unsigned)((j) - (f)->lv_lo) < (unsigned)(f)->lv_n ? (f)->lv_k * (j) + (f)->lv_b : (f)->so[j])
#define PF_TI(f, j) ((f)->sov ? (f)->pos0 + (int64_t)PF_SO(f, j) : (f)->ti[j])
// A decoding thread's scratch (aa_work.h; pf_work_get at every entry: aaf_frame, aaf_pair_prepare, the stages' threads).
typedef struct {
    uint8_t bq[PF_W + 16] AL16, q8[PF_W + 16] AL16, kl[PF_W] AL16; int32_t rel[PF_W + 16] AL16, fl[PF_W + 16] AL16, dc[PF_W] AL16, bsc[PF_W / 64 + 2][25] AL16, d[PF_MAXN] AL16;
    int64_t spa[PF_W] AL16; int16_t r[PF_W] AL16, dd[PF_W + 8] AL16, pa[PF_W] AL16, de[PF_W] AL16, fa[PF_W + 32] AL16, sg[PF_W + 16] AL16, cs[PF_W / 2 + 16] AL16, ck[PF_W / 2 + 16] AL16, lpt[PF_W + 48] AL16;
    int8_t cb[PF_W + 16] AL16, k1[PF_W + 16] AL16, ze[4 * PF_MAXN] AL16;
} pf_work_t;
AA_WORK(pf_work, pf_work_t)
static void pf_thread(void) { pf_work_get(); }
#define PF_BQ (pf_work_p->bq)                             // (the default rate: a step's read's class, its place in its native sample / 5; 25 a step not 140 bins)
static int16_t PF_NT_DQ[125][8] AL16; static uint8_t PF_NT_Q[125][8];
static int16_t PF_NT2_DQ[125][8] AL16; static uint16_t PF_NT2_B[125][8] AL16;   // (the same for 8 reads 280 bins apart - one chain: lengths 250 / 375, each 375 counted as not 125 / 250)   // (8 reads 140 bins apart from place rho in its native sample: the steps' lengths, the reads' classes - pf_get)
#if defined(AAF_NEON)
// (the default rate) pf_nats' numbers 8 at a time: the places from the first's (S0 = sp[0] + phi = 125 qB + rB, all
// later ones within 2^25 bins on), each native sample's start 125 floor((rB + rel) / 125) on from 125 qB - phi (the
// division a multiply: exact below 5.4e7), the steps' lengths and classes from those. 0: not taken (left to the scalar)
#define PF_REL (pf_work_p->rel)
#define PF_FL (pf_work_p->fl)
#define PF_Q8 (pf_work_p->q8)
static int pf_nats_beat_neon(pf_t *f, int nw) {
    const int64_t S0 = f->sp[0] + f->phi; if (S0 < 0 || nw < 16) return 0;
    const int64_t qB = S0 / 125; const int32_t rB = (int32_t)(S0 - 125 * qB); const int64_t base = 125 * qB - f->phi;
    const int64x2_t vs0 = vdupq_n_s64(f->sp[0]), vb = vdupq_n_s64(base); const uint32x4_t vrB = vdupq_n_u32((uint32_t)rB), K = vdupq_n_u32(34359739u);
    int32x4_t mn = vdupq_n_s32(0), mx = vdupq_n_s32(0);
    const int n8 = (nw + 7) / 8;                                 // (the last 8 reach past nw: sp, tib have room - PF_W)
    for (int j = 0; j < 8 * n8; j += 8) {
        uint32x4_t q[2];
        for (int h = 0; h < 2; h++) {
            const int o = j + 4 * h;
            const int64x2_t a = vsubq_s64(vld1q_s64(f->sp + o), vs0), b = vsubq_s64(vld1q_s64(f->sp + o + 2), vs0);
            const int32x4_t rel = vcombine_s32(vmovn_s64(a), vmovn_s64(b));
            if (o + 4 <= nw) { mn = vminq_s32(mn, rel); mx = vmaxq_s32(mx, rel); }
            const uint32x4_t u = vaddq_u32(vreinterpretq_u32_s32(rel), vrB);
            const uint32x4_t fl = vcombine_u32(vshrn_n_u64(vmull_u32(vget_low_u32(u), vget_low_u32(K)), 32), vshrn_n_u64(vmull_high_u32(u, K), 32));
            const int32x4_t t125 = vreinterpretq_s32_u32(vmulq_n_u32(fl, 125));
            vst1q_s64(f->tib + o, vaddw_s32(vb, vget_low_s32(t125))); vst1q_s64(f->tib + o + 2, vaddw_high_s32(vb, t125));
            vst1q_s32(PF_REL + o, rel); vst1q_s32(PF_FL + o, vreinterpretq_s32_u32(fl));
            q[h] = vshrq_n_u32(vmulq_n_u32(vsubq_u32(u, vmulq_n_u32(fl, 125)), 13108), 16);   // (the place in its native sample / 5)
        }
        vst1_u8(PF_Q8 + j, vmovn_u16(vcombine_u16(vmovn_u32(q[0]), vmovn_u32(q[1]))));
    }
    for (int j = 8 * (nw / 8); j < nw; j++) { const int64_t r = f->sp[j] - f->sp[0]; if (r < 0 || r >= (1 << 25)) return 0; }   // (the tail's own check)
    if (vminvq_s32(mn) < 0 || vmaxvq_s32(mx) >= (1 << 25)) return 0;
    // the steps: lengths 125 x (fl[j + 1] - fl[j]) within 0 .. 30000, classes where the read's step is 140 bins
    const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250), hi = vdupq_n_s16(30000); const int32x4_t c140 = vdupq_n_s32(140), lo32 = vdupq_n_s32(0), hi32 = vdupq_n_s32(240);
    const uint8x8_t q25 = vdup_n_u8(25); uint16x8_t nb = vdupq_n_u16(0); int j = 0;
    for (; j + 8 <= nw - 1; j += 8) {
        const int32x4_t d0 = vsubq_s32(vld1q_s32(PF_FL + j + 1), vld1q_s32(PF_FL + j)), d1 = vsubq_s32(vld1q_s32(PF_FL + j + 5), vld1q_s32(PF_FL + j + 4));
        const int16x8_t k = vcombine_s16(vmovn_s32(vminq_s32(vmaxq_s32(d0, lo32), hi32)), vmovn_s32(vminq_s32(vmaxq_s32(d1, lo32), hi32)));
        const int16x8_t dt = vminq_s16(vmulq_n_s16(k, 125), hi);
        vst1q_s16(f->dq + j, dt);
        nb = vsubq_u16(nb, vmvnq_u16(vorrq_u16(vceqq_s16(dt, c125), vceqq_s16(dt, c250))));   // (+1 where neither)
        const uint32x4_t e0 = vceqq_s32(vsubq_s32(vld1q_s32(PF_REL + j + 1), vld1q_s32(PF_REL + j)), c140), e1 = vceqq_s32(vsubq_s32(vld1q_s32(PF_REL + j + 5), vld1q_s32(PF_REL + j + 4)), c140);
        const uint8x8_t e = vmovn_u16(vcombine_u16(vmovn_u32(e0), vmovn_u32(e1)));
        vst1_u8(PF_BQ + j, vbsl_u8(e, vld1_u8(PF_Q8 + j), q25));
    }
    int bad = (int)vaddvq_u16(nb);
    for (; j < nw - 1; j++) {
        const int64_t dl = 125 * (int64_t)(PF_FL[j + 1] - PF_FL[j]); const int dt = dl < 0 ? 0 : dl > 30000 ? 30000 : (int)dl;
        f->dq[j] = (int16_t)dt; bad += dt != 125 && dt != 250;
        PF_BQ[j] = (uint8_t)(PF_REL[j + 1] - PF_REL[j] == 140 ? PF_Q8[j] : 25);
    }
    f->bq_n = nw - 1; f->bq_bad = bad;
    return 1;
}
// (bfast) the same from the 32-bit places: rel_i = so[i] - so[0] (+ bj2 from bi2 on), nothing but dq, PF_BQ and ti's
// first two written
static int pf_bnats_neon(pf_t *f, int nw) {
    const int64_t S0 = f->bpos + f->so[0] + f->bdl + (0 >= f->bi2 ? f->bj2 : 0) + f->phi; if (S0 < 0 || nw < 16) return 0;
    const int64_t qB = S0 / 125; const int32_t rB = (int32_t)(S0 - 125 * qB); const int64_t base = 125 * qB - f->phi;
    const int32_t so0 = f->so[0] - (0 >= f->bi2 ? f->bj2 : 0), bi2 = f->bi2, bj2 = f->bj2;
    const int32x4_t vso0 = vdupq_n_s32(so0), vbi = vdupq_n_s32(bi2), vbj = vdupq_n_s32(bj2), c140 = vdupq_n_s32(140), lo32 = vdupq_n_s32(0), hi32 = vdupq_n_s32(240);
    const uint32x4_t vrB = vdupq_n_u32((uint32_t)rB), K = vdupq_n_u32(34359739u);
    static const int32_t io[4] = {0, 1, 2, 3}; const int32x4_t vio = vld1q_s32(io);
    const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250); const uint8x8_t q25 = vdup_n_u8(25);
    int32x4_t mn = vdupq_n_s32(0), mx = vdupq_n_s32(0); uint16x8_t nb = vdupq_n_u16(0); int j = 0;
#define PF_REL4(o) ({ const int32x4_t ix_ = vaddq_s32(vdupq_n_s32(o), vio); vaddq_s32(vsubq_s32(vld1q_s32(f->so + (o)), vso0), vandq_s32(vreinterpretq_s32_u32(vcgeq_s32(ix_, vbi)), vbj)); })
#define PF_FL4(r) ({ const uint32x4_t u_ = vaddq_u32(vreinterpretq_u32_s32(r), vrB); vcombine_u32(vshrn_n_u64(vmull_u32(vget_low_u32(u_), vget_low_u32(K)), 32), vshrn_n_u64(vmull_high_u32(u_, K), 32)); })
    // (each place's floor once: the next 8's first is this 8's neighbour - EXT; the places read past nw are not taken)
    // (pf_alt_turn's line, so[n] = sr_b + 140 n: a run of blocks of 8 reads 140 bins apart, 9 places on it - their lengths
    // and classes only the first's place in its native sample rho tells: from PF_NT, rho 5 less (mod 125) a block on;
    // the same numbers as the multiply's floors, which are exact here. 35k instructions a dual unit before, 8702a7e)
    // (one chain throughout: the line's reads 280 bins apart - PF_NT2, rho 10 less a block, every class 25)
    const int sh = f->sr_h, reg = (sh == 140 || sh == 280) && f->sr_hi > f->sr_lo, ra = f->sr_lo, rb = f->sr_hi;
    int32x4_t r0 = vdupq_n_s32(0), r1 = r0; uint32x4_t f0 = vdupq_n_u32(0), f1 = f0; int have = 0; int32_t mnS = 0, mxS = 0;
    for (; j + 16 <= nw; j += 8) {                               // (so[j + 15] inside the unit: so is PF_W long)
        if (reg && j >= ra && j + 9 <= rb && (bi2 <= j || bi2 > j + 8 || !bj2)) {
            int je = rb - 9 < nw - 16 ? rb - 9 : nw - 16; if (bj2 && bi2 > j && bi2 - 9 < je) je = bi2 - 9;   // (the run's last block: the line's end, the window's step)
            const int32_t rel0 = f->sr_b + sh * j - so0 + (j >= bi2 ? bj2 : 0); const int js = j;
            int rho = (int)((((int64_t)rB + rel0) % 125 + 125) % 125);
            if (sh == 140) for (;; j += 8) { vst1q_s16(f->dq + j, vld1q_s16(PF_NT_DQ[rho])); vst1_u8(PF_BQ + j, vld1_u8(PF_NT_Q[rho])); rho = rho >= 5 ? rho - 5 : rho + 120; if (j + 8 > je) break; }
            else for (;; j += 8) { vst1q_s16(f->dq + j, vld1q_s16(PF_NT2_DQ[rho])); vst1_u8(PF_BQ + j, q25); nb = vaddq_u16(nb, vld1q_u16(PF_NT2_B[rho])); rho = rho >= 10 ? rho - 10 : rho + 115; if (j + 8 > je) break; }
            const int32_t rel1 = rel0 + sh * (j - js) + 8 * sh;
            mnS = rel0 < mnS ? rel0 : mnS; mxS = rel1 > mxS ? rel1 : mxS;
            have = 0; continue;
        }
        if (!have) { r0 = PF_REL4(j); r1 = PF_REL4(j + 4); f0 = PF_FL4(r0); f1 = PF_FL4(r1); }
        const int32x4_t n0 = PF_REL4(j + 8), n1 = PF_REL4(j + 12), s0 = vextq_s32(r0, r1, 1), s1 = vextq_s32(r1, n0, 1);
        mn = vminq_s32(mn, vminq_s32(r0, r1)); mx = vmaxq_s32(mx, vmaxq_s32(s0, s1));
        const uint32x4_t m0 = PF_FL4(n0), m1 = PF_FL4(n1), g0 = vextq_u32(f0, f1, 1), g1 = vextq_u32(f1, m0, 1);
        const int32x4_t d0 = vreinterpretq_s32_u32(vsubq_u32(g0, f0)), d1 = vreinterpretq_s32_u32(vsubq_u32(g1, f1));
        const int16x8_t k = vcombine_s16(vmovn_s32(vminq_s32(vmaxq_s32(d0, lo32), hi32)), vmovn_s32(vminq_s32(vmaxq_s32(d1, lo32), hi32)));
        const int16x8_t dt = vmulq_n_s16(k, 125);
        vst1q_s16(f->dq + j, dt);
        nb = vsubq_u16(nb, vmvnq_u16(vorrq_u16(vceqq_s16(dt, c125), vceqq_s16(dt, c250))));   // (+1 where neither)
        const uint32x4_t q0 = vshrq_n_u32(vmulq_n_u32(vsubq_u32(vaddq_u32(vreinterpretq_u32_s32(r0), vrB), vmulq_n_u32(f0, 125)), 13108), 16);
        const uint32x4_t q1 = vshrq_n_u32(vmulq_n_u32(vsubq_u32(vaddq_u32(vreinterpretq_u32_s32(r1), vrB), vmulq_n_u32(f1, 125)), 13108), 16);
        const uint32x4_t e0 = vceqq_s32(vsubq_s32(s0, r0), c140), e1 = vceqq_s32(vsubq_s32(s1, r1), c140);
        vst1_u8(PF_BQ + j, vbsl_u8(vmovn_u16(vcombine_u16(vmovn_u32(e0), vmovn_u32(e1))), vmovn_u16(vcombine_u16(vmovn_u32(q0), vmovn_u32(q1))), q25));
        r0 = n0; r1 = n1; f0 = m0; f1 = m1; have = 1;
    }
    if (mnS < 0 || mxS >= (1 << 25)) return 0;
#undef PF_REL4
#undef PF_FL4
    if (vminvq_s32(mn) < 0 || vmaxvq_s32(mx) >= (1 << 25)) return 0;
    int bad = (int)vaddvq_u16(nb);
    for (; j < nw - 1; j++) {                                    // (the last few one by one: the same numbers)
        const int64_t a = (int64_t)f->so[j] - so0 + (j >= bi2 ? bj2 : 0), b = (int64_t)f->so[j + 1] - so0 + (j + 1 >= bi2 ? bj2 : 0);
        if (a < 0 || b < 0 || b >= (1 << 25)) return 0;
        const int64_t fa = (rB + a) / 125, fb = (rB + b) / 125, dl = 125 * (fb - fa); const int dt = dl < 0 ? 0 : dl > 30000 ? 30000 : (int)dl;
        f->dq[j] = (int16_t)dt; bad += dt != 125 && dt != 250;
        PF_BQ[j] = (uint8_t)(b - a == 140 ? (rB + a - 125 * fa) / 5 : 25);
    }
    { const int64_t r1 = (int64_t)f->so[1] - so0 + (1 >= bi2 ? bj2 : 0); f->tib[0] = base; f->tib[1] = base + 125 * ((rB + r1) / 125); if (r1 < 0) return 0; }
    f->bq_n = nw - 1; f->bq_bad = bad;
    return 1;
}
#endif
// (the default rate) where the steps of other lengths are: near the unit's ends and the USB window - all bq_bad of them
// there, or bqbn -1 (the kernels test every 8 then)
// (one chain - a chain left out, or the cost governor's unit: reads 280 bins apart, steps of 2 or 3 native samples, all
// "odd" by the rule above. The steps not 125 / 250 / 375 bins: their count, where (up to 8; bqb3n -1 more); the kernels
// below take 125 / 250 / 375 alike - pf_steps8_k3_neon, pf_unwrap8_k3_neon, pf_fill8_k3_neon. Only once the list above
// has overflowed: a dual unit's few odd steps go the way they went)
#define PF_K3(dt) ((dt) == 125 || (dt) == 250 || (dt) == 375)
static void pf_bq_find3(pf_t *f, int nw) {
    f->bqb3n = -1; f->bq_bad3 = 0;
#if defined(AAF_NEON) && !defined(PF_NO_NEON_K3)
    if (!f->neon_ok) return;
    int j = 0, bad = 0, n = 0;
    const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250), c375 = vdupq_n_s16(375);
#define PF_OK3(v) vorrq_u16(vorrq_u16(vceqq_s16(v, c125), vceqq_s16(v, c250)), vceqq_s16(v, c375))
    for (; j + 8 <= nw - 1; j += 8) {
        if (j + 32 <= nw - 1) {                                  // (32 at a time while all good: one move to a core register)
            const uint16x8_t a = vandq_u16(PF_OK3(vld1q_s16(f->dq + j)), PF_OK3(vld1q_s16(f->dq + j + 8))), b = vandq_u16(PF_OK3(vld1q_s16(f->dq + j + 16)), PF_OK3(vld1q_s16(f->dq + j + 24)));
            if (vminvq_u16(vandq_u16(a, b))) { j += 24; continue; }
        }
        if (vminvq_u16(PF_OK3(vld1q_s16(f->dq + j)))) continue;
        for (int k = j; k < j + 8; k++) if (!PF_K3(f->dq[k])) { bad++; if (n >= 0) { if (n == 8) n = -1; else f->bqb3[n++] = k; } }
    }
#undef PF_OK3
    for (; j < nw - 1; j++) if (!PF_K3(f->dq[j])) { bad++; if (n >= 0) { if (n == 8) n = -1; else f->bqb3[n++] = j; } }
    f->bq_bad3 = bad; f->bqb3n = n;
#else
    (void)nw;
#endif
}
static void pf_bq_find(pf_t *f, int nw) {
    f->bqbn = 0; f->bqb3n = -1; if (!f->bq_bad) return;
    const int w[3][2] = {{0, 16}, {f->bi2 < nw ? f->bi2 - 16 : 0, f->bi2 < nw ? f->bi2 + 16 : 0}, {nw - 17, nw - 1}};
    int last = -1;
    for (int k = 0; k < 3; k++) for (int j = w[k][0] > last + 1 ? w[k][0] : last + 1; j < w[k][1] && j < nw - 1; j++) {
        if (j < 0) continue;
        last = j;
        if (f->dq[j] != 125 && f->dq[j] != 250) { if (f->bqbn == 8) { f->bqbn = -1; pf_bq_find3(f, nw); return; } f->bqb[f->bqbn++] = j; }
    }
    if (f->bqbn != f->bq_bad) { f->bqbn = -1; pf_bq_find3(f, nw); }
}
static inline int pf_blk_ok(const pf_t *f, int j) {             // (steps j .. j + 7 all 125 / 250 bins, from the list)
    for (int k = 0; k < f->bqbn; k++) if ((unsigned)(f->bqb[k] - j) < 8u) return 0;
    return 1;
}
static void pf_nats(pf_t *f, int nw, int wq) {   // (wq: the default rate's dq and classes too)
    f->bq_n = 0;
    if (f->alt == 1 || f->lock) { f->ti = f->sp; return; }       // (the same numbers: no copy)
    f->ti = f->tib;
    if (nw <= 0) return;
    if (f->beat && wq) {
        // (the default rate: the steps' lengths too (pf_dq_fill's) and the reads' classes (pf_beat_check's) on the way;
        // bfast: the places from so, ti only its first two)
        const int fast = f->bfast;
#if defined(AAF_NEON) && !defined(PF_NO_NEON_NATS)                      // (PF_NO_NEON_*: the scalar instead, for the box's timing)
        if (f->neon_ok && (fast ? pf_bnats_neon(f, nw) : pf_nats_beat_neon(f, nw))) { pf_bq_find(f, nw); return; }
#endif
#define PL(i) (fast ? f->bpos + f->so[i] + f->bdl + ((i) >= f->bi2 ? f->bj2 : 0) : f->sp[i])
        int64_t t = 125 * ((PL(0) + f->phi) / 125) - f->phi; int r = (int)(PL(0) - t), rq = (int)(((PL(0) + f->phi) % 125 + 125) % 125), bad = 0;
        f->ti[0] = t; int64_t sq = PL(0);
        for (int j = 1; j < nw; j++) {
            const int64_t sj = PL(j), dsp = sj - sq, tp = t;
            PF_BQ[j - 1] = (uint8_t)(dsp == 140 ? rq / 5 : 25);
            if (dsp == 140 && r >= 0 && r < 125 && sq + f->phi >= 0) { r += 15; t += 125; if (r >= 125) { r -= 125; t += 125; } rq = r; }
            else { t = 125 * ((sj + f->phi) / 125) - f->phi; r = (int)(sj - t); rq = (int)(((sj + f->phi) % 125 + 125) % 125); }
            if (!fast || j < 2) f->ti[j] = t;
            const int64_t dl = t - tp; const int dt = dl < 0 ? 0 : dl > 30000 ? 30000 : (int)dl; f->dq[j - 1] = (int16_t)dt; bad += dt != 125 && dt != 250;
            sq = sj;
        }
#undef PL
        f->bq_n = nw - 1; f->bq_bad = bad; pf_bq_find(f, nw);
        return;
    }
    // (by the steps: a step of 140 bins moves the place in its native sample 15 on, one native sample more where it
    // passes 125 - the division only after other steps; the same numbers)
    int64_t t = 125 * ((f->sp[0] + f->phi) / 125) - f->phi; int r = (int)(f->sp[0] + f->phi - (t + f->phi));
    f->ti[0] = t;
    for (int j = 1; j < nw; j++) {
        const int64_t dsp = f->sp[j] - f->sp[j - 1];
        if (dsp == 140 && r >= 0 && r < 125 && f->sp[j - 1] + f->phi >= 0) { r += 15; t += 125; if (r >= 125) { r -= 125; t += 125; } }
        else { t = 125 * ((f->sp[j] + f->phi) / 125) - f->phi; r = (int)(f->sp[j] - t); }
        f->ti[j] = t;
    }
}
static inline int pf_rate(int A, int k) {                       // (the simultaneous grid's phase search) a step's level over its native samples
    switch (k) { case 1: return A; case 2: return A >> 1; case 3: return (A * 10923 + 16384) >> 15; case 4: return A >> 2; default: return (A * 6554 + 16384) >> 15; }
}
static int32_t PF_RQ[126 * PF_KMAX];                            // 125 x 32768 / dt: a step's level to a rate a native sample (22.4 MS/s)
static inline int pf_ok(int dt) { return dt >= 100 && dt <= 125 * PF_KMAX; }
static int32_t PF_SC[126 * PF_KMAX];                            // round(65536 dt / 125): a rate a native sample to a step's level, Q16
static inline int pf_sc(int v, int dt) { return (int)(((int64_t)v * PF_SC[dt] + 32768) >> 16); }   // v dt / 125, rounded (Q16: the NEON steps' own)
// The steps j -> j + 1 for j in [j0, nw - 1): each first in the window of its length around the band's middle (T1
// less 5.6 MHz: +-11.2 MHz over its length in native samples of 22.4 MS/s), its rate a native sample from that;
// then (pf_unwrap) its turn the one nearest its length times the median of the four rates around it (the two
// before and the two after; their mean of the middle two, as the click repair's cr_med4). A step under 100 bins or
// over 5 native samples is a hole: the rate before it held.
static inline void pf_step1q(pf_t *f, int T1, int j);
static inline void pf_step1(pf_t *f, int T1, int j) {
    const int64_t dl = PF_TI(f, j + 1) - PF_TI(f, j); const int dt = dl < 0 ? 0 : dl > 30000 ? 30000 : (int)dl; f->dq[j] = (int16_t)dt;
    pf_step1q(f, T1, j);
}
static inline void pf_step1q(pf_t *f, int T1, int j) {           // (pf_step1 with its length dq[j] given)
    const int dt = f->dq[j];
    if (!pf_ok(dt)) { f->r0[j] = j ? f->r0[j - 1] : 0; f->A[j] = (int16_t)(dt <= 125 * PF_KMAX ? pf_sc(f->r0[j], dt) : 0); return; }   // (a gap that long starts the slots afresh: not reached)
    const int16_t y = (int16_t)(f->P[j] - f->P[j + 1]);
    const int kT = (T1 * dt + 62) / 125, cA = (4096 * dt + 62) / 125;
    const int a0 = cA + ((int16_t)(uint16_t)(y + kT - 4 * cA) >> 2);
    f->A[j] = (int16_t)a0; f->r0[j] = (int16_t)(((int64_t)a0 * PF_RQ[dt] + 16384) >> 15);
}
#if defined(AAF_NEON)
// The steps on a uniform grid (every step dt bins, 125 <= dt < 188: the target's 140), 8 at a time - pf_step1's
// arithmetic in int16 lanes: y wraps as int16 does, the window's shift, the rate a native sample by RQ (Q15, rounded)
static void pf_steps8_neon(pf_t *f, int T1, int dt, int j, int n8) {   // (n8 x 8 steps from j; two blocks side by side for the in-order core)
    const int kT = (T1 * dt + 62) / 125, cA = (4096 * dt + 62) / 125;
    const int16x8_t K = vdupq_n_s16((int16_t)(uint16_t)(kT - 4 * cA)), C = vdupq_n_s16((int16_t)cA);
    const int16_t rq = (int16_t)PF_RQ[dt];                       // (the rate: (a0 rq + 2^14) >> 15 = vqrdmulh, exact: rq < 2^15)
    const int16_t *P = f->P + j; int16_t *A = f->A + j, *R = f->r0 + j; int k = 0;
    for (; k + 2 <= n8; k += 2, P += 16, A += 16, R += 16) {
        const int16x8_t p0 = vld1q_s16(P), p1 = vld1q_s16(P + 1), q0 = vld1q_s16(P + 8), q1 = vld1q_s16(P + 9);
        const int16x8_t y = vsubq_s16(p0, p1), z = vsubq_s16(q0, q1);
        const int16x8_t ya = vaddq_s16(y, K), za = vaddq_s16(z, K);
        const int16x8_t a0 = vsraq_n_s16(C, ya, 2), b0 = vsraq_n_s16(C, za, 2);
        const int16x8_t r = vqrdmulhq_n_s16(a0, rq), u = vqrdmulhq_n_s16(b0, rq);
        vst1q_s16(A, a0); vst1q_s16(A + 8, b0); vst1q_s16(R, r); vst1q_s16(R + 8, u);
    }
    for (; k < n8; k++, P += 8, A += 8, R += 8) {
        const int16x8_t y = vsubq_s16(vld1q_s16(P), vld1q_s16(P + 1));
        const int16x8_t a0 = vaddq_s16(C, vshrq_n_s16(vaddq_s16(y, K), 2));
        vst1q_s16(A, a0); vst1q_s16(R, vqrdmulhq_n_s16(a0, rq));
    }
}
// (the default rate) 8 steps of 125 or 250 bins each (dq[j .. j + 7], all one of the two): pf_step1's arithmetic -
// kT, cA per lane; the rate a native sample a0 itself at 125 (RQ 32768: exact), (a0 + 1) >> 1 at 250 (RQ 16384:
// vqrdmulh's (2 a0 16384 + 2^15) >> 16)
static void pf_steps8_beat_neon(pf_t *f, int T1, int j, int n8) {
    const int16_t K1 = (int16_t)(uint16_t)((T1 * 125 + 62) / 125 - 4 * 4096), K2 = (int16_t)(uint16_t)((T1 * 250 + 62) / 125 - 4 * 8192);
    const int16x8_t vK1 = vdupq_n_s16(K1), vK2 = vdupq_n_s16(K2), C1 = vdupq_n_s16(4096), C2 = vdupq_n_s16(8192), d2 = vdupq_n_s16(250);
    for (int k = 0; k < n8; k++, j += 8) {
        const uint16x8_t two = vceqq_s16(vld1q_s16(f->dq + j), d2);
        const int16x8_t y = vsubq_s16(vld1q_s16(f->P + j), vld1q_s16(f->P + j + 1));
        const int16x8_t a0 = vsraq_n_s16(vbslq_s16(two, C2, C1), vaddq_s16(y, vbslq_s16(two, vK2, vK1)), 2);
        vst1q_s16(f->A + j, a0); vst1q_s16(f->r0 + j, vbslq_s16(two, vqrdmulhq_n_s16(a0, 16384), a0));
    }
}
// (one chain) 8 steps of 125, 250 or 375 bins each: the same, the third length's kT, cA (12288) per lane and its rate
// RQ[375] = 10923 by vqrdmulh - (a0 RQ + 2^14) >> 15 as pf_step1q, |a0 RQ| far inside
static void pf_steps8_k3_neon(pf_t *f, int T1, int j, int n8) {
    const int16_t K1 = (int16_t)(uint16_t)((T1 * 125 + 62) / 125 - 4 * 4096), K2 = (int16_t)(uint16_t)((T1 * 250 + 62) / 125 - 4 * 8192), K3 = (int16_t)(uint16_t)((T1 * 375 + 62) / 125 - 4 * 12288);
    const int16x8_t vK1 = vdupq_n_s16(K1), vK2 = vdupq_n_s16(K2), vK3 = vdupq_n_s16(K3), C1 = vdupq_n_s16(4096), C2 = vdupq_n_s16(8192), C3 = vdupq_n_s16(12288), d2 = vdupq_n_s16(250), d3 = vdupq_n_s16(375);
    const int16_t rq2 = (int16_t)PF_RQ[250], rq3 = (int16_t)PF_RQ[375];
    for (int k = 0; k < n8; k++, j += 8) {
        const int16x8_t dq = vld1q_s16(f->dq + j); const uint16x8_t two = vceqq_s16(dq, d2), three = vceqq_s16(dq, d3);
        const int16x8_t y = vsubq_s16(vld1q_s16(f->P + j), vld1q_s16(f->P + j + 1));
        const int16x8_t a0 = vsraq_n_s16(vbslq_s16(three, C3, vbslq_s16(two, C2, C1)), vaddq_s16(y, vbslq_s16(three, vK3, vbslq_s16(two, vK2, vK1))), 2);
        vst1q_s16(f->A + j, a0); vst1q_s16(f->r0 + j, vbslq_s16(three, vqrdmulhq_n_s16(a0, rq3), vbslq_s16(two, vqrdmulhq_n_s16(a0, rq2), a0)));
    }
}
static inline int pf_dq_beat8(const int16_t *dq, int j) {      // (dq[j .. j + 7] all 125 or 250)
    const int16x8_t v = vld1q_s16(dq + j);
    return vminvq_u16(vorrq_u16(vceqq_s16(v, vdupq_n_s16(125)), vceqq_s16(v, vdupq_n_s16(250)))) != 0;
}
// the steps' lengths (pf_step1's dq: 0 .. 30000) for j in [j0, j1), 4 at a time from the 64-bit places
static void pf_dq_fill(pf_t *f, int j0, int j1) {
    int j = j0; const int32x4_t lo = vdupq_n_s32(0), hi = vdupq_n_s32(30000);
    if (f->so_ok)                                                // (the places all this unit's: pos + so, the differences from the 32-bit so)
        for (; j + 8 <= j1; j += 8) {
            const int32x4_t a = vsubq_s32(vld1q_s32(f->so + j + 1), vld1q_s32(f->so + j)), b = vsubq_s32(vld1q_s32(f->so + j + 5), vld1q_s32(f->so + j + 4));
            vst1q_s16(f->dq + j, vcombine_s16(vmovn_s32(vminq_s32(vmaxq_s32(a, lo), hi)), vmovn_s32(vminq_s32(vmaxq_s32(b, lo), hi))));
        }
    if (f->sov) {                                                // (the places not written out (ti stale): the last few from so too - they came from ti before, wrong: NEON != C on B a read on, 2026-12-15)
        for (; j < j1; j++) { const int32_t dl = f->so[j + 1] - f->so[j]; f->dq[j] = (int16_t)(dl < 0 ? 0 : dl > 30000 ? 30000 : dl); }
        return;
    }
    for (; j + 4 <= j1; j += 4) {
        const int64x2_t d0 = vsubq_s64(vld1q_s64(f->ti + j + 1), vld1q_s64(f->ti + j)), d1 = vsubq_s64(vld1q_s64(f->ti + j + 3), vld1q_s64(f->ti + j + 2));
        const int32x4_t q = vminq_s32(vmaxq_s32(vcombine_s32(vqmovn_s64(d0), vqmovn_s64(d1)), lo), hi);
        vst1_s16(f->dq + j, vmovn_s32(q));
    }
    for (; j < j1; j++) { const int64_t dl = f->ti[j + 1] - f->ti[j]; f->dq[j] = (int16_t)(dl < 0 ? 0 : dl > 30000 ? 30000 : dl); }
}
// the end of the run of dq[j]'s value from j on: the first k in (j, lim) with another value, or lim (8 at a time)
static inline int pf_runend_from(const int16_t *dq, int j, int k, int lim) {   // (dq[j + 1 .. k) known to be dq[j])
    const int16x8_t v = vdupq_n_s16(dq[j]);
    for (; k + 32 <= lim; k += 32) {                             // (32 at a time while all the same: one move to a core register a block, slow on the A55)
        const uint16x8_t e = vandq_u16(vandq_u16(vceqq_s16(vld1q_s16(dq + k), v), vceqq_s16(vld1q_s16(dq + k + 8), v)), vandq_u16(vceqq_s16(vld1q_s16(dq + k + 16), v), vceqq_s16(vld1q_s16(dq + k + 24), v)));
        if (!vminvq_u16(e)) break;
    }
    for (; k + 8 <= lim; k += 8) {
        const uint64_t m = vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vmvnq_u16(vceqq_s16(vld1q_s16(dq + k), v)), 4)), 0);
        if (m) return k + (__builtin_ctzll(m) >> 3);
    }
    for (; k < lim; k++) if (dq[k] != dq[j]) return k;
    return lim;
}
static inline int pf_runend(const int16_t *dq, int j, int lim) { return pf_runend_from(dq, j, j + 1, lim); }
// (pf_steps' known run: dq[kr_lo .. kr_hi) all kr_v, written so this unit - the scan from its end)
static inline int pf_runend_k(const pf_t *f, int j, int lim) {
    const int16_t *dq = f->dq;
    if (j < f->kr_hi && dq[j] == f->kr_v) {
        int k = j + 1;
        if (j < f->kr_lo) { if (f->kr_lo >= lim) return pf_runend_from(dq, j, k, lim); const int e = pf_runend_from(dq, j, k, f->kr_lo); if (e < f->kr_lo) return e; }   // (up to the run: then on past it)
        k = f->kr_hi > k ? f->kr_hi : k;
        return k >= lim ? lim : pf_runend_from(dq, j, k, lim);
    }
    return pf_runend_from(dq, j, j + 1, lim);
}
// (pf_runend through a cache of the last run found: [rs, re) all one length, rt: re is where it changes - the slots
// ask again at every boundary near a run's end)
static inline int pf_runend_c(const pf_t *f, int js, int lim, int *rs, int *re, int *rt) {
    if (js >= *rs && js < *re && (*rt || lim <= *re)) return lim < *re ? lim : *re;
    const int e = pf_runend_k(f, js, lim); *rs = js; *re = e; *rt = e < lim; return e;
}
static inline int pf_dq8(const int16_t *dq, int j) {          // (dq[j .. j + 7] all dq[j]: that, else 0)
    const int16x8_t v = vld1q_s16(dq + j);
    return vminvq_u16(vceqq_s16(v, vdupq_n_s16(dq[j]))) ? dq[j] : 0;
}
#define PF_DT_NEON(dt) ((dt) >= 126 && (dt) <= 375)              // (the NEON steps' / turns' lengths: RQ in int16, the turn's scale q + Q16 part)
#endif
PF_NI static void pf_steps(const aaf_t *d, pf_t *f, int nw, int j0) {
    (void)d;
    if (nw - 1 > j0) { const size_t b = sizeof(int16_t) * (size_t)(nw - 1 - j0); pf_claim(f->dq + j0, b); pf_claim(f->A + j0, b); pf_claim(f->r0 + j0, b); }   // (every step from j0 written below)
#if defined(AAF_NEON)
    if (!d->ref && f->lock) {
        int j = j0;
        if (f->uni) { const int16x8_t c = vdupq_n_s16((int16_t)(7 * f->G / 2)); int k = j0; for (; k + 8 <= nw - 1; k += 8) vst1q_s16(f->dq + k, c); for (; k < nw - 1; k++) f->dq[k] = (int16_t)(7 * f->G / 2); }   // (every step 7 G / 2 bins: pf_alt_turn's uni)
        else if (f->mreg && f->so_ok && nw - 1 - j0 > 64) {     // (B a read on, both chains everywhere: H7 bins every step but near the ends - those from the places)
            const int e0 = j0 + 8, e1 = nw - 1 - 8; pf_dq_fill(f, j0, e0);
            const int16x8_t c = vdupq_n_s16((int16_t)f->tau7); int k = e0; for (; k + 8 <= e1; k += 8) vst1q_s16(f->dq + k, c); for (; k < e1; k++) f->dq[k] = (int16_t)f->tau7;
            f->kr_lo = e0; f->kr_hi = e1; f->kr_v = (int16_t)f->tau7;
            pf_dq_fill(f, e1, nw - 1);
        }
        else pf_dq_fill(f, j0, nw - 1);
        const int lim = nw - 1;
        while (j < lim) {                                        // (runs of one length: 8 at a time, the run's last 8 overlapping)
            const int dt = f->dq[j], e = f->uni ? lim : pf_runend_k(f, j, lim);
            if (PF_DT_NEON(dt) && e - j >= 8) {
                const int n8 = (e - j) / 8;
                pf_steps8_neon(f, f->T1c, dt, j, n8); if ((e - j) & 7) pf_steps8_neon(f, f->T1c, dt, e - 8, 1);
                ((aaf_t *)d)->st.pf_vsteps += (uint64_t)(e - j);
            } else for (int k = j; k < e; k++) pf_step1(f, f->T1c, k);
            j = e;
        }
        return;
    }
    if (!d->ref && f->beat) {                                   // (the default rate: steps of 125 / 250 bins, 8 at a time)
        const int qk = j0 == 0 && f->bq_n == nw - 1;            // (the lengths pf_nats' own: the same)
        if (!qk) pf_dq_fill(f, j0, nw - 1);
        int j = j0; const int lim = nw - 1;
        if (qk && !f->bq_bad) {                                  // (every step 125 / 250: no test a block)
            const int n8 = (lim - j) / 8; if (n8) { pf_steps8_beat_neon(f, f->T1c, j, n8); j += 8 * n8; ((aaf_t *)d)->st.pf_vsteps += 8 * (uint64_t)n8; }
        }
        int kb = 0;
        if (qk && f->bqbn < 0 && f->bqb3n >= 0) {                // (one chain: 125 / 250 / 375 bins, the others in pf_bq_find3's list - the runs between them at once)
            for (; j + 8 <= lim; j += 8) {
                while (kb < f->bqb3n && f->bqb3[kb] < j) kb++;
                const int bad = kb < f->bqb3n ? f->bqb3[kb] : INT32_MAX; int n8 = 0;
                while (j + 8 * (n8 + 1) <= lim && j + 8 * n8 + 7 < bad) n8++;
                if (n8) { pf_steps8_k3_neon(f, f->T1c, j, n8); ((aaf_t *)d)->st.pf_vsteps += 8 * (uint64_t)n8; j += 8 * (n8 - 1); continue; }
                for (int k = j; k < j + 8; k++) pf_step1q(f, f->T1c, k);
            }
            for (; j < lim; j++) pf_step1q(f, f->T1c, j);
            return;
        }
        for (; j + 8 <= lim; j += 8) {
            if (qk && f->bqbn >= 0) {                            // (the odd steps' list: the runs of blocks between them at once)
                while (kb < f->bqbn && f->bqb[kb] < j) kb++;
                const int bad = kb < f->bqbn ? f->bqb[kb] : INT32_MAX; int n8 = 0;
                while (j + 8 * (n8 + 1) <= lim && j + 8 * n8 + 7 < bad) n8++;
                if (n8) { pf_steps8_beat_neon(f, f->T1c, j, n8); ((aaf_t *)d)->st.pf_vsteps += 8 * (uint64_t)n8; j += 8 * (n8 - 1); continue; }
                for (int k = j; k < j + 8; k++) pf_step1q(f, f->T1c, k);
            } else if (pf_dq_beat8(f->dq, j)) { pf_steps8_beat_neon(f, f->T1c, j, 1); ((aaf_t *)d)->st.pf_vsteps += 8; }
            else for (int k = j; k < j + 8; k++) pf_step1q(f, f->T1c, k);
        }
        for (; j < lim; j++) pf_step1q(f, f->T1c, j);
        return;
    }
#endif
    if (f->beat && j0 == 0 && f->bq_n == nw - 1) { for (int j = 0; j < nw - 1; j++) pf_step1q(f, f->T1c, j); return; }   // (the lengths pf_nats' own)
    for (int j = j0; j < nw - 1; j++) pf_step1(f, f->T1c, j);
}
// (alt 2) a step of y over k native samples against the rate ref: how far off, the turn left free (16384 a turn)
static inline int pf_kerr(int y, int k, int T1, int ref) {
    const int a = 4096 * k + ((int16_t)(uint16_t)(y + k * T1 - 16384 * k) >> 2), e = a - k * ref, w = ((e + 8192) & 16383) - 8192;
    return w < 0 ? -w : w;
}
// (alt 2) The unit's native grid against the places: the reads land on the 22.4 MS/s samples (125 bins) at a phase the
// stamps give only to some 10 cycles (bandwidth/fusiondec/lab_lead.py), so it is found from the signal as the
// simultaneous pairs' pf_phase_fit does, on the unit's first n samples: each step first at its usual length for
// the median of the rates, then per candidate the steps that come out a native sample longer cost what that costs
// against the median; the best candidate's index back. The reads come on whole cycles and the stamps are off by
// whole cycles: the grid's phase within the cycle (any of the 125 bins) is found once on a whole unit (only the
// reads that land on a sample's first bin tell a bin from the next), each unit then only its whole cycles off
// (phi + 7 e, e within 8 of the units before's mean).
#define PF_DC (pf_work_p->dc)                                     // (pf_phase_fit2's per step costs: the default rate's phase refined from them, pf_beat_phase)
#if defined(AAF_NEON)
// (pf_phase_fit2's per-step figures, 8 at a time, for steps of one or two reads (140 / 280 bins: km = kl = 1 / 2):
// the rate a native sample r (km 1: a itself, RQ 32768; km 2: (a + 1) >> 1, RQ 16384), then for i in [i0, i1) the
// median of r[i - 3 .. i + 3] and Dc = kerr(kl + 1) - kerr(kl) - the C loop's int arithmetic in int16 lanes: the
// turns wrap mod 2^16 and are taken mod 2^14, the same)
static void pf_fit_r8(const int16_t *PP, const int16_t *Dd, int T1, int16_t *r, int n8) {
    const int16x8_t d2 = vdupq_n_s16(280), c1 = vdupq_n_s16((int16_t)(T1 - 16384)), c2 = vdupq_n_s16((int16_t)(2 * T1 - 32768));
    for (int k = 0; k < n8; k++) {
        const uint16x8_t two = vceqq_s16(vld1q_s16(Dd + 8 * k), d2);
        const int16x8_t y = vsubq_s16(vld1q_s16(PP + 8 * k), vld1q_s16(PP + 8 * k + 1));
        const int16x8_t a1 = vsraq_n_s16(vdupq_n_s16(4096), vaddq_s16(y, c1), 2), a2 = vsraq_n_s16(vdupq_n_s16(8192), vaddq_s16(y, c2), 2);
        vst1q_s16(r + 8 * k, vbslq_s16(two, vqrdmulhq_n_s16(a2, 16384), a1));
    }
}
static inline int16x8_t pf_kerr8(int16x8_t y, int k, int16x8_t kT1, int16x8_t ref) {
    const int16x8_t a = vsraq_n_s16(vdupq_n_s16((int16_t)(4096 * k)), vaddq_s16(y, kT1), 2);
    const int16x8_t e = vsubq_s16(a, vmulq_n_s16(ref, (int16_t)k));
    return vabsq_s16(vsubq_s16(vandq_s16(vaddq_s16(e, vdupq_n_s16(8192)), vdupq_n_s16(16383)), vdupq_n_s16(8192)));
}
static void pf_fit_dc8(const int16_t *PP, const int16_t *Dd, const int16_t *r, int T1, int32_t *Dc, int i, int n8) {
    const int16x8_t d2 = vdupq_n_s16(280);
    const int16x8_t t1 = vdupq_n_s16((int16_t)(T1 - 16384)), t2 = vdupq_n_s16((int16_t)(2 * T1 - 32768)), t3 = vdupq_n_s16((int16_t)(3 * T1 - 49152));
    int k = 0;
    // (16 a pass, the even steps' lanes and the odd ones' apart (VLD2): steps i and i + 1 share six of their seven rates -
    // the middle two of those six (a 6-sorter pruned to them, 20 min / max) and each median the seventh clamped between
    // them: the same medians, 24 min / max for 16 where the 7-sorter took 52)
    for (; k + 2 <= n8; k += 2, i += 16) {
        const int16x8x2_t q0 = vld2q_s16(r + i - 3), q1 = vld2q_s16(r + i - 1), q2 = vld2q_s16(r + i + 1), q3 = vld2q_s16(r + i + 3);
        int16x8_t a = q0.val[1], b = q1.val[0], c = q1.val[1], dd = q2.val[0], e = q2.val[1], g = q3.val[0];   // (r[s - 2 .. s + 3], s = i + 2 t)
#define CX(x, y) do { const int16x8_t lo = vminq_s16(x, y), hi = vmaxq_s16(x, y); x = lo; y = hi; } while (0)
        CX(a, g); CX(b, dd); CX(c, e); CX(b, c); CX(dd, e); CX(a, dd); CX(c, g);
#undef CX
        const int16x8_t s2 = vmaxq_s16(vmaxq_s16(a, b), vminq_s16(c, dd)), s3 = vminq_s16(vmaxq_s16(c, dd), vminq_s16(e, g));
        const int16x8_t me = vminq_s16(vmaxq_s16(q0.val[0], s2), s3), mo = vminq_s16(vmaxq_s16(q3.val[1], s2), s3);   // (steps s and s + 1: r[s - 3], r[s + 4] the seventh)
        const int16x8x2_t D = vld2q_s16(Dd + i), P0 = vld2q_s16(PP + i), P1 = vld2q_s16(PP + i + 1);
        int16x8_t dc[2];
        for (int h = 0; h < 2; h++) {
            const int16x8_t y = vsubq_s16(P0.val[h], P1.val[h]), ref = h ? mo : me;
            const int16x8_t e1 = pf_kerr8(y, 1, t1, ref), e2 = pf_kerr8(y, 2, t2, ref), e3 = pf_kerr8(y, 3, t3, ref);
            dc[h] = vbslq_s16(vceqq_s16(D.val[h], d2), vsubq_s16(e3, e2), vsubq_s16(e2, e1));
        }
        const int16x8_t lo = vzip1q_s16(dc[0], dc[1]), hi = vzip2q_s16(dc[0], dc[1]);
        vst1q_s32(Dc + i, vmovl_s16(vget_low_s16(lo))); vst1q_s32(Dc + i + 4, vmovl_high_s16(lo)); vst1q_s32(Dc + i + 8, vmovl_s16(vget_low_s16(hi))); vst1q_s32(Dc + i + 12, vmovl_high_s16(hi));
    }
    for (; k < n8; k++, i += 8) {
        int16x8_t v0 = vld1q_s16(r + i - 3), v1 = vld1q_s16(r + i - 2), v2 = vld1q_s16(r + i - 1), v3 = vld1q_s16(r + i), v4 = vld1q_s16(r + i + 1), v5 = vld1q_s16(r + i + 2), v6 = vld1q_s16(r + i + 3);
#define CX(a, b) do { const int16x8_t lo = vminq_s16(a, b), hi = vmaxq_s16(a, b); a = lo; b = hi; } while (0)
        CX(v0, v5); CX(v0, v3); CX(v1, v6); CX(v2, v4); CX(v0, v1); CX(v3, v5); CX(v2, v6); CX(v2, v3); CX(v3, v6); CX(v4, v5); CX(v1, v4); CX(v1, v3); CX(v3, v4);
#undef CX
        const uint16x8_t two = vceqq_s16(vld1q_s16(Dd + i), d2);
        const int16x8_t y = vsubq_s16(vld1q_s16(PP + i), vld1q_s16(PP + i + 1));
        const int16x8_t e1 = pf_kerr8(y, 1, t1, v3), e2 = pf_kerr8(y, 2, t2, v3), e3 = pf_kerr8(y, 3, t3, v3);
        const int16x8_t dc = vbslq_s16(two, vsubq_s16(e3, e2), vsubq_s16(e2, e1));
        vst1q_s32(Dc + i, vmovl_s16(vget_low_s16(dc))); vst1q_s32(Dc + i + 4, vmovl_high_s16(dc));
    }
}
#endif
static __thread int64_t PF_MARG, PF_BC;   // (the last fit's: the second best's cost less the best's; the best's)
static __thread int64_t PF_H1[125], PF_H2[125]; static __thread int PF_HN;          // (the last easy fit's costs by place, from its first step's place 0; its samples)                                          // (pf_phase_fit2's last easy fit: the second best candidate's cost less the best's)
static int pf_phase_fit2(const aaf_t *d, pf_t *f, const int64_t *SP, const int16_t *PP, int n, const int *cand, int nc) {
    (void)d;
    int64_t b2c = INT64_MAX;
    int32_t *Dc = PF_DC; int16_t *const r = pf_work_p->r, *const Dd = pf_work_p->dd; uint8_t *const kl = pf_work_p->kl;
    if (n > PF_W) n = PF_W;
    (void)f;
    const int T1 = f->T1c;
    int easy = SP[0] >= 0 && n >= 16;                            // (every step one read or two: 140 / 280 bins)
    PF_HN = -1; int i0d = 0, all2 = 1;                          // (all2: every step 280 bins)
#if defined(AAF_NEON)
    if (f->neon_ok && n >= 16 && SP[n - 1] - SP[0] < (1 << 30) && SP[n - 1] - SP[0] > -(1 << 30)) {   // (the places' low words: their differences exact - a unit's places)
        const int32x4_t z = vdupq_n_s32(0), cap = vdupq_n_s32(30000); const int16x8_t c140 = vdupq_n_s16(140), c280 = vdupq_n_s16(280);
        uint16x8_t ok = vdupq_n_u16(0xffff), ok2 = ok;
        for (; i0d + 8 <= n - 1; i0d += 8) {
            const int32_t *q = (const int32_t *)(SP + i0d);
            const int32x4_t a0 = vld2q_s32(q).val[0], a1 = vld2q_s32(q + 8).val[0], b0 = vld2q_s32(q + 2).val[0], b1 = vld2q_s32(q + 10).val[0];
            const int16x8_t D = vcombine_s16(vmovn_s32(vminq_s32(vmaxq_s32(vsubq_s32(b0, a0), z), cap)), vmovn_s32(vminq_s32(vmaxq_s32(vsubq_s32(b1, a1), z), cap)));
            vst1q_s16(Dd + i0d, D); ok = vandq_u16(ok, vorrq_u16(vceqq_s16(D, c140), vceqq_s16(D, c280))); ok2 = vandq_u16(ok2, vceqq_s16(D, c280));
        }
        easy &= vminvq_u16(ok) != 0; all2 = vminvq_u16(ok2) != 0;
    }
#endif
    for (int i = i0d; i < n - 1; i++) {
        const int64_t D = SP[i + 1] - SP[i]; Dd[i] = (int16_t)(D > 30000 ? 30000 : D < 0 ? 0 : D);
        easy &= Dd[i] == 140 || Dd[i] == 280; all2 &= Dd[i] == 280;
    }
#if defined(AAF_NEON)
    const int kneed = !f->neon_ok;                               // (the NEON path takes the lengths from Dd)
#else
    const int kneed = 1;
#endif
    if (easy) { if (kneed) for (int i = 0; i < n - 1; i++) kl[i] = (uint8_t)(Dd[i] == 280 ? 2 : 1); }   // (D / 125: 1 for 140, 2 for 280)
    else for (int i = 0; i < n - 1; i++) { const int64_t D = SP[i + 1] - SP[i]; kl[i] = (uint8_t)(D / 125); }
    int done = 0;
#if defined(AAF_NEON)
    if (easy && f->neon_ok) {
        const int m = n - 1, n8 = m / 8;
        pf_fit_r8(PP, Dd, T1, r, n8);
        for (int i = 8 * n8; i < m; i++) { const int km = Dd[i] / 125; const int16_t y = (int16_t)(PP[i] - PP[i + 1]); const int a = 4096 * km + ((int16_t)(uint16_t)(y + km * T1 - 16384 * km) >> 2); r[i] = (int16_t)(((int64_t)a * PF_RQ[125 * km] + 16384) >> 15); }
        const int i0 = 3, k8 = (m - 3 - i0) / 8;                 // (r[i + 3] inside: i + 3 <= m - 1)
        pf_fit_dc8(PP, Dd, r, T1, Dc, i0, k8);
        for (int i = 0; i < m; i++) {
            if (i == i0 && k8) { i += 8 * k8 - 1; continue; }
            int16_t w[7]; for (int t = 0; t < 7; t++) { int q = i - 3 + t; q = q < 0 ? 0 : q > n - 2 ? n - 2 : q; w[t] = r[q]; }
            const int ref = med7(w), k = Dd[i] == 280 ? 2 : 1;
            Dc[i] = pf_kerr((int16_t)(PP[i] - PP[i + 1]), k + 1, T1, ref) - pf_kerr((int16_t)(PP[i] - PP[i + 1]), k, T1, ref);
        }
        done = 1;
    }
#endif
    if (!done) {
        for (int i = 0; i < n - 1; i++) {
            const int64_t D = SP[i + 1] - SP[i];
            int km = (int)((D + 62) / 125); km = km < 1 ? 1 : km > PF_KMAX ? PF_KMAX : km;
            const int16_t y = (int16_t)(PP[i] - PP[i + 1]); const int a = 4096 * km + ((int16_t)(uint16_t)(y + km * T1 - 16384 * km) >> 2);
            r[i] = (int16_t)(((int64_t)a * PF_RQ[125 * km] + 16384) >> 15);
        }
        for (int i = 0; i < n - 1; i++) {
            int16_t w[7]; for (int t = 0; t < 7; t++) { int q = i - 3 + t; q = q < 0 ? 0 : q > n - 2 ? n - 2 : q; w[t] = r[q]; }
            const int ref = med7(w), k = kl[i];
            Dc[i] = k >= 1 && k + 1 <= PF_KMAX ? pf_kerr((int16_t)(PP[i] - PP[i + 1]), k + 1, T1, ref) - pf_kerr((int16_t)(PP[i] - PP[i + 1]), k, T1, ref) : 0;
        }
    }
    int best = 0; int64_t bc = INT64_MAX;
    if (easy) {
        // (a step of D bins spans one native sample more than D / 125 where its start's place in its sample (mod 125)
        // is 125 - D mod 125 or more: 110 for 140, 95 for 280. The steps' costs summed by that place once, per
        // length; then each candidate's 15 and 30 places - the same sums as the loop below, n x candidates steps)
        int64_t *H1 = PF_H1, *H2 = PF_H2; memset(H1, 0, sizeof PF_H1); memset(H2, 0, sizeof PF_H2); PF_HN = n;
        const int s0 = (int)(SP[0] % 125);
#if defined(AAF_NEON)
        if (all2 && f->neon_ok && n - 1 >= 200) {
            // (every step two reads, 280 bins: step i's place (30 i) mod 125 - the costs summed by i mod 25 (8 at a time
            // into 200 sums, folded), the same integers; H1 empty, so each candidate's 30 places hold 6 of the 25 sums)
            int32_t acc[200] AL16; memset(acc, 0, sizeof acc); int i = 0, p = 0;
            for (; i + 8 <= n - 1; i += 8) { vst1q_s32(acc + p, vaddq_s32(vld1q_s32(acc + p), vld1q_s32(Dc + i))); vst1q_s32(acc + p + 4, vaddq_s32(vld1q_s32(acc + p + 4), vld1q_s32(Dc + i + 4))); p += 8; p -= p == 200 ? 200 : 0; }
            int64_t S[25]; for (int r = 0; r < 25; r++) { int64_t t = 0; for (int k = 0; k < 8; k++) t += acc[r + 25 * k]; S[r] = t; }
            for (; i < n - 1; i++) S[i % 25] += Dc[i];
            int64_t H5[31];                                          // (H2 at 5 k: (30 r) mod 125 = 5 k; 25 .. 30 again for the windows)
            for (int r = 0, rb = 0; r < 25; r++) { H2[rb] = S[r]; H5[rb / 5] = S[r]; rb += 30; rb -= rb >= 125 ? 125 : 0; }
            for (int k = 25; k < 31; k++) H5[k] = H5[k - 25];
            for (int ci = 0; ci < nc; ci++) {
                const int ph = (cand[ci] % 125 + 125) % 125, r0 = (s0 + ph) % 125;
                const int q2 = (95 - r0 + 125) % 125, k0 = (q2 + 4) / 5;   // (places q2 .. q2 + 29: the multiples of 5 among them, 5 k0 on)
                const int64_t *h5 = H5 + (k0 >= 25 ? k0 - 25 : k0); const int64_t sc = ((h5[0] + h5[1]) + (h5[2] + h5[3])) + (h5[4] + h5[5]);
                if (sc < bc) { b2c = bc; bc = sc; best = ci; } else if (sc < b2c) b2c = sc;
            }
            PF_MARG = b2c - bc; PF_BC = bc;
            return best;
        }
#endif
        {   int64_t *const HH[2] = {H1, H2};                         // (no branch: the step's length picks the sum and the stride)
            for (int i = 0, rb = 0; i < n - 1; i++) { const int two = Dd[i] == 280; HH[two][rb] += Dc[i]; rb += 15 + 15 * two; rb -= rb >= 125 ? 125 : 0; }
        }
        // (each candidate's 15 and 30 places: prefix sums over the histograms twice round - the same sums)
        int64_t P1[251], P2[251]; P1[0] = P2[0] = 0;
        for (int q = 0; q < 250; q++) { const int u = q < 125 ? q : q - 125; P1[q + 1] = P1[q] + H1[u]; P2[q + 1] = P2[q] + H2[u]; }
        for (int ci = 0; ci < nc; ci++) {
            const int ph = (cand[ci] % 125 + 125) % 125, r0 = (s0 + ph) % 125;
            const int q1 = (110 - r0 + 125) % 125, q2 = (95 - r0 + 125) % 125;
            const int64_t sc = (P1[q1 + 15] - P1[q1]) + (P2[q2 + 30] - P2[q2]);
            if (sc < bc) { b2c = bc; bc = sc; best = ci; } else if (sc < b2c) b2c = sc;
        }
        PF_MARG = b2c - bc; PF_BC = bc;
        return best;
    }
    PF_MARG = 0;
    for (int ci = 0; ci < nc; ci++) {
        const int ph = (cand[ci] % 125 + 125) % 125; int rr = (int)((SP[0] + ph) % 125); int64_t sc = 0;
        for (int i = 0; i < n - 1; i++) { rr += Dd[i]; int kk = 0; while (rr >= 125) { rr -= 125; kk++; } if (kk > kl[i]) sc += Dc[i]; }
        if (sc < bc) { bc = sc; best = ci; }
    }
    PF_BC = bc; return best;
}
// (the default rate) The grid's phase to the bin. One unit's reads lie 15 bins apart mod 125 (140 bins a read): 25
// places, 5 bins apart, so its fit leaves the phase anywhere in 5 bins (the first of them taken); the next unit's
// places are others (the unit's start in whole cycles, 7 bins each). The fit's step costs summed by their read's
// place on the grid (decaying over some 64 units): every 16 units the phase moved by the bin -3 .. 3 whose sum is
// the least (a step two native samples where its read lies in the last 15 bins of one). (Synthetic bars, grid phase
// 37: a third of the units off their grid before - the first bin of the 5 a sample off for some reads.)
static void pf_beat_phase(aaf_t *d, pf_t *f, const int64_t *SP, int n) {   // (SP: the fit's places - one read's steps 140 bins, two reads' 280)
    for (int a = 0; a < 125; a++) { f->bgh[a] -= f->bgh[a] >> 6; f->bgh2[a] -= f->bgh2[a] >> 6; }
    int a = n > 0 ? (int)(((SP[0] + f->phi) % 125 + 125) % 125) : 0;   // (the read's place mod 125, step by step: 15 / 30 on)
    if (n == PF_HN) {                                            // (the fit just made was easy: its sums, turned by the first place - the same)
        for (int q = 0; q < 125; q++) { const int t = q + a < 125 ? q + a : q + a - 125; f->bgh[t] += PF_H1[q]; f->bgh2[t] += PF_H2[q]; }
        n = 0;
    }
    for (int i = 0; i < n - 1; i++) {
        const int64_t D = SP[i + 1] - SP[i];
        if (D == 140) { f->bgh[a] += PF_DC[i]; a += 15; } else if (D == 280) { f->bgh2[a] += PF_DC[i]; a += 30; }
        else { a = (int)(((SP[i + 1] + f->phi) % 125 + 125) % 125); continue; }
        if (a >= 125) a -= 125;
    }
    if (++f->bgn < 16) return;
    f->bgn = 0; int64_t c[7]; int bd = 3;
    for (int k = 0; k < 7; k++) { c[k] = 0; for (int a = 0; a < 125; a++) { const int q = (a + k - 3 + 125) % 125; if (q >= 110) c[k] += f->bgh[a]; if (q >= 95) c[k] += f->bgh2[a]; } }
    for (int k = 0; k < 7; k++) if (c[k] < c[bd]) bd = k;
    if (bd != 3) {
        const int dlt = bd - 3; int64_t t[125], t2[125];
        for (int a = 0; a < 125; a++) { t[(a + dlt + 125) % 125] = f->bgh[a]; t2[(a + dlt + 125) % 125] = f->bgh2[a]; }
        memcpy(f->bgh, t, sizeof t); memcpy(f->bgh2, t2, sizeof t2); f->phr += dlt; d->st.pf_beat_phase++;
    }
}
// (the default rate) the fit's samples: chain A's reads alone in [i0, i1) of the unit (steps of 280 bins: half the
// work, and none of B's place), at most mx; their count
#define PF_SPA (pf_work_p->spa)
#define PF_PA (pf_work_p->pa)
static int pf_a_sel(const pf_t *f, int nh, int i0, int i1, int mx, int64_t add, int h) {
    const int32_t G7 = 7 * f->G; int n = 0;
#if defined(AAF_NEON)
    if (f->bfast && G7 == 280 && i0 + 16 <= i1 && f->neon_ok) {  // (8 reads at a time: x - h a multiple of 280 by floats, exact here; the picks in order.
        // The same reads as the chain below where the places rise - checked, else the chain)
        const int64_t b = f->bpos + add; const float32x4_t r280 = vdupq_n_f32(1.0f / 280.0f); const int32x4_t hv = vdupq_n_s32(h);
        static const uint8_t bw[8] = {1, 2, 4, 8, 16, 32, 64, 128}; const uint8x8_t bwv = vld1_u8(bw);
        uint32x4_t up = vdupq_n_u32(0xffffffffu); int i = i0;
        const int reg = f->sr_h == 140 && f->sr_hi > f->sr_lo && (f->sr_b - h) % 140 == 0, c = (f->sr_b - h) / 140;   // (pf_alt_turn's line: read k taken when c + k is even)
        for (; i + 9 <= i1 && n < mx; i += 8) {
            if (reg && i >= f->sr_lo && i + 9 <= f->sr_hi && n + 4 <= mx) {   // (the line's blocks in one run: every second read, from o on)
                const int o = (c + i) & 1, ie = (i1 < f->sr_hi ? i1 : f->sr_hi) - 9; const int32_t *so = f->so + o; const int16_t *P = f->P + nh + o; const int64x2_t bb = vdupq_n_s64(b);
                for (;;) {
                    const int32x4_t x = vld2q_s32(so + i).val[0];
                    vst1q_s64(PF_SPA + n, vaddw_s32(bb, vget_low_s32(x))); vst1q_s64(PF_SPA + n + 2, vaddw_high_s32(bb, x)); vst1_s16(PF_PA + n, vld2_s16(P + i).val[0]);
                    n += 4; if (i + 8 > ie || n + 4 > mx) break; i += 8;
                }
                continue;
            }
            const int32x4_t x0 = vld1q_s32(f->so + i), x1 = vld1q_s32(f->so + i + 4), y0 = vsubq_s32(x0, hv), y1 = vsubq_s32(x1, hv);
            const int32x4_t q0 = vcvtnq_s32_f32(vmulq_f32(vcvtq_f32_s32(y0), r280)), q1 = vcvtnq_s32_f32(vmulq_f32(vcvtq_f32_s32(y1), r280));
            const uint16x8_t eq = vcombine_u16(vmovn_u32(vceqq_s32(vmulq_n_s32(q0, 280), y0)), vmovn_u32(vceqq_s32(vmulq_n_s32(q1, 280), y1)));
            up = vandq_u32(up, vandq_u32(vcgtq_s32(vld1q_s32(f->so + i + 1), x0), vcgtq_s32(vld1q_s32(f->so + i + 5), x1)));
            unsigned m = vaddv_u8(vand_u8(vmovn_u16(eq), bwv));
            if (m == 0xff && n + 8 <= mx) {                      // (all eight of the class - one chain throughout: 8 at once)
                const int64x2_t bb = vdupq_n_s64(b);
                vst1q_s64(PF_SPA + n, vaddw_s32(bb, vget_low_s32(x0))); vst1q_s64(PF_SPA + n + 2, vaddw_high_s32(bb, x0)); vst1q_s64(PF_SPA + n + 4, vaddw_s32(bb, vget_low_s32(x1))); vst1q_s64(PF_SPA + n + 6, vaddw_high_s32(bb, x1));
                vst1q_s16(PF_PA + n, vld1q_s16(f->P + nh + i)); n += 8; continue;
            }
            if ((m == 0x55 || m == 0xaa) && n + 4 <= mx) {       // (every second read, as both chains in turn give them: 4 at once)
                const int o = m == 0xaa; const int32x4_t x = o ? vld2q_s32(f->so + i).val[1] : vld2q_s32(f->so + i).val[0]; const int64x2_t bb = vdupq_n_s64(b);
                vst1q_s64(PF_SPA + n, vaddw_s32(bb, vget_low_s32(x))); vst1q_s64(PF_SPA + n + 2, vaddw_high_s32(bb, x));
                vst1_s16(PF_PA + n, o ? vld2_s16(f->P + nh + i).val[1] : vld2_s16(f->P + nh + i).val[0]);
                n += 4; continue;
            }
            while (m && n < mx) { const int k = __builtin_ctz(m); m &= m - 1; PF_SPA[n] = b + f->so[i + k]; PF_PA[n] = f->P[nh + i + k]; n++; }
        }
        if (vminvq_u32(up)) {                                    // (rising: the rest read by read, the same test)
            for (; i < i1 && n < mx; i++) { const int32_t x = f->so[i]; if (i > i0 && x <= f->so[i - 1]) { n = -1; break; } if (((x - h) % 280 + 280) % 280 == 0) { PF_SPA[n] = b + x; PF_PA[n] = f->P[nh + i]; n++; } }
            if (n >= 0) return n;
        }
        n = 0;
    }
#endif
    if (f->bfast && G7 == 280 && i0 < i1) {                      // (the default rate: each place against the next one of the class -
        // the places rise, so the same reads as x % 280 == h; the A55 waited on the remainder every read, 6 % of a unit's time)
        const int64_t b = f->bpos + add; int32_t e = f->so[i0] + ((h - f->so[i0] % 280) % 280 + 280) % 280;
        for (int i = i0; i < i1 && n < mx; i++) {
            const int32_t x = f->so[i];
            if (x > e) e = x + ((h - x % 280) % 280 + 280) % 280;   // (a read of the class missing: the next one after x)
            if (x == e) { PF_SPA[n] = b + x; PF_PA[n] = f->P[nh + i]; n++; e += 280; }
        }
        return n;
    }
    if (f->bfast) { for (int i = i0; i < i1 && n < mx; i++) if (f->so[i] % G7 == h) { PF_SPA[n] = f->bpos + f->so[i] + add; PF_PA[n] = f->P[nh + i]; n++; } return n; }
    for (int i = i0; i < i1 && n < mx; i++) if (f->so[i] % G7 == h) { PF_SPA[n] = f->sp[nh + i]; PF_PA[n] = f->P[nh + i]; n++; }
    return n;
}
static int pf_a_only(const pf_t *f, int nh, int i0, int i1, int mx, int64_t add) {   // (bfast: the places pos + so + add)
    // (chain A left out there - the drop rule, or B alone asked for: chain B's reads instead)
    // (and the stronger chain's: A in a fade gave a wrong fit - default rate, Rayleigh 20 m/s: 19.5 levels both, 9.4 the
    // better chain alone, 2026-12-16)
    const int hb = f->tau7 % (7 * f->G), h0 = f->fch ? hb : 0, h1 = f->fch ? 0 : hb;
    const int n = pf_a_sel(f, nh, i0, i1, mx, add, h0);
    if (n >= 64 || n >= (i1 - i0) / 4) return n;
    const int nb = pf_a_sel(f, nh, i0, i1, mx, add, h1);
    return nb > n ? nb : pf_a_sel(f, nh, i0, i1, mx, add, h0);
}
#ifndef PF_SPAN0
#define PF_SPAN0 101
#endif
#ifndef PF_TAILF
#define PF_TAILF 38                      // (the radio's probe tail's LLI fetch, cycles: fusion-radio BENCH.md, from the link runs' slope; p13's 16-pair tails 37)
#endif
#ifndef PF_FITN
#define PF_FITN 512                      // (the default rate: chain A's reads a unit's fit takes, and its second part's)
#endif
// (alt 2) The steps, with the reads' slips found as they come: a read that came 4 cycles late (the bus; about 27 a
// unit at hclk 300, bandwidth/fusiondec/lab_gap.py) and every read after it with it moves the native samples they
// land on, and a step taken a native sample short or long is off by a quarter turn or so. Per step, where the read
// grid 28 bins later would make it a sample longer or shorter, which of the two fits the median of the rates around
// it the better; summed (CUSUM, less PF_SLIP_NU a step), past PF_SLIP_H the reads after the step where the sum last
// stood at 0 are taken 28 bins later (sp), their native samples and the steps from there made again.
#ifndef PF_SLIP_H
#define PF_SLIP_NU 300
#define PF_SLIP_H 9000
#endif
// (alt 2) The default rate word: the receiver's 22.4 MS/s samples read on the 20-cycle grid (box 2026-12-16,
// real/natrate.py: 3 reads in 25 a native sample further on - 25 reads, 500 cycles, are 28 native samples). Read k
// holds native sample floor((sp_k + phi) / 125). The native samples are the radio's one clock: one grid for every
// unit - the unit's stamp error is the phase fit's whole cycles against their mean (pf_unit: the unit's places moved
// by it; before, the error stayed in the samples' times: the colour's phase off unit by unit). The reads on the grid
// for the whole unit is the radio's part (box 2026-12-16: from about the unit's middle the reads came late - 11 .. 46
// cycles by its end - as mode 59's before tb1); a unit where they come late is found here and its rest placed block
// by block (pf_beat_refit: cheap, not good - the picture stays, without the clicks of steps a sample off).
//   pf_beat_check: per step the cost of one and of two native samples against the rate a native sample around it
// (the median of the 4 steps' around; the turn free: the step's phase mod a turn) where that rate tells them apart,
// their difference dE (int16; NEON pf_beat_de8_neon the same); per block of PF_BB steps D[q], dE summed over the
// steps whose read is in class q (the read's place in its native sample, 5 bins a class: q = ((sp + phi) mod 125) / 5
// - each read 3 classes on, the reads' places stepping by 140 bins in a unit). Under an offset class c a step is two
// native samples when (q + c) mod 25 >= 22: c's cost the 3 D's there. A block whose cheapest later class beats the
// one it is on by PF_BH moves to it (offsets only grow: a read late moves the reads after it).
#define PF_BB 64
#ifndef PF_BMIN
#define PF_BMIN 1000
#endif
#ifndef PF_BH
#define PF_BH 15000
#endif
#define PF_DE (pf_work_p->de)
static inline int16_t pf_beat_de1(const pf_t *f, int j) {
    const int m = cr_med4(f->r0[j - 2], f->r0[j - 1], f->r0[j + 1], f->r0[j + 2]), a = f->A[j];
    if (m <= PF_BMIN && m >= -PF_BMIN) return 0;
    const int u1 = ((a - m + 8192) & 16383) - 8192, u2 = ((a - 2 * m + 8192) & 16383) - 8192;
    return (int16_t)(abs(u2) - abs(u1));
}
#if defined(AAF_NEON)
static void pf_beat_de8_neon(const pf_t *f, int j, int n8) {   // (pf_beat_de1 for j .. j + 8 n8 - 1: all neighbours inside)
    const int16x8_t h = vdupq_n_s16(8192), m14 = vdupq_n_s16(16383), lim = vdupq_n_s16(PF_BMIN);
    for (int k = 0; k < n8; k++, j += 8) {
        const int16x8_t ra = vld1q_s16(f->r0 + j - 2), rb = vld1q_s16(f->r0 + j - 1), rc = vld1q_s16(f->r0 + j + 1), re = vld1q_s16(f->r0 + j + 2);
        const int16x8_t lo = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re));
        const int16x8_t m = vhaddq_s16(lo, hi), a = vld1q_s16(f->A + j);
        const int16x8_t u1 = vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a, m), h), m14), h), u2 = vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(vsubq_s16(a, m), m), h), m14), h);
        const uint16x8_t ok = vcgtq_s16(vqabsq_s16(m), lim);
        vst1q_s16(PF_DE + j, vandq_s16(vsubq_s16(vabsq_s16(u2), vabsq_s16(u1)), vreinterpretq_s16_u16(ok)));
    }
}
#endif
_Static_assert(PF_BB == 64, "pf_work_t");
#define PF_BSC (pf_work_p->bsc)
 static __thread int PF_BO[PF_W / PF_BB + 2];   // (per block the 25 classes' costs; its reads' offset, bins)
// one block's sums by class (steps i .. b1 - 1, their costs in PF_DE) into D (50: the second half for the scores)
static inline void pf_bc_sums(const pf_t *f, int nw, int i, int b1, int32_t *D) {
#if defined(AAF_NEON) && !defined(PF_NO_NEON_CHECK)
    if (f->neon_ok && f->bq_n == nw - 1 && b1 - i == 64 && vmaxvq_u8(vmaxq_u8(vmaxq_u8(vld1q_u8(PF_BQ + i), vld1q_u8(PF_BQ + i + 16)), vmaxq_u8(vld1q_u8(PF_BQ + i + 32), vld1q_u8(PF_BQ + i + 48)))) < 25) {
        // (a block of 64 steps of 140 bins: the k-th one's class (q0 + 3 k) mod 25 - the costs summed by k mod 25 first:
        // k, k + 25, k + 50 (k < 14); the same sums)
        const int16_t *E = PF_DE + i; int32_t S[25];
        const int16x8_t m14 = vreinterpretq_s16_u16(vcltq_u16(vcombine_u16(vcreate_u16(0x000b000a00090008ull), vcreate_u16(0x000f000e000d000cull)), vdupq_n_u16(14)));
        vst1q_s32(S, vaddw_s16(vaddl_s16(vld1_s16(E), vld1_s16(E + 25)), vld1_s16(E + 50))); vst1q_s32(S + 4, vaddw_s16(vaddl_s16(vld1_s16(E + 4), vld1_s16(E + 29)), vld1_s16(E + 54)));
        const int16x8_t e8 = vandq_s16(vld1q_s16(E + 58), m14);
        vst1q_s32(S + 8, vaddw_s16(vaddl_s16(vld1_s16(E + 8), vld1_s16(E + 33)), vget_low_s16(e8))); vst1q_s32(S + 12, vaddw_high_s16(vaddl_s16(vld1_s16(E + 12), vld1_s16(E + 37)), e8));
        vst1q_s32(S + 16, vaddl_s16(vld1_s16(E + 16), vld1_s16(E + 41))); vst1q_s32(S + 20, vaddl_s16(vld1_s16(E + 20), vld1_s16(E + 45)));
        S[24] = E[24] + E[49];
        for (int k = 0, q = PF_BQ[i]; k < 25; k++) { D[q] += S[k]; q += 3; if (q >= 25) q -= 25; }
    } else
#endif
    if (f->bq_n == nw - 1) { for (; i < b1; i++) D[PF_BQ[i]] += PF_DE[i]; }   // (pf_nats' classes: the same; 25 a step left out)
    else if (i < b1) {
        int q = (int)(((f->sp[i] + f->phi) % 125 + 125) % 125) / 5;
        // (the steps of one read only: a step of two reads - a chunk of one chain, the other left out - spans 2 or 3
        // native samples, not 1 or 2: its costs say nothing here)
        for (; i < b1; i++) { const int64_t dsp = f->sp[i + 1] - f->sp[i]; if (dsp == 140) D[q] += PF_DE[i]; q += 3; if (q >= 25) q -= 25; if (dsp != 140) q = (int)(((f->sp[i + 1] + f->phi) % 125 + 125) % 125) / 5; }
    }
    for (int k = 0; k < 25; k++) D[25 + k] = D[k];
}
static void pf_bc_de(const pf_t *f, int j, int j1) {             // (PF_DE for steps j .. j1 - 1, all neighbours inside)
#if defined(AAF_NEON)
    if (f->neon_ok && j1 - j >= 8) { const int n8 = (j1 - j) / 8; pf_beat_de8_neon(f, j, n8); j += 8 * n8; }
#endif
    for (; j < j1; j++) PF_DE[j] = pf_beat_de1(f, j);
}
static int pf_beat_check(aaf_t *d, pf_t *f, int nw, int *nbo) {
    const int nbt = (nw + PF_BB - 1) / PF_BB;
    // (weak: both chains under BMC C/N (linear) - the classes' costs are the noise's, and the margins below are crossed
    // by chance: p25w, A 0 dB / B 3 - 7 dB, 600 - 2450 refits in 3000 units against 78 strong, each unit then off the
    // NEON paths (an odd step a block). No moves looked for there. AAF_BMC)
    static double BMC = -1; if (BMC < 0) BMC = getenv("AAF_BMC") ? atof(getenv("AAF_BMC")) : 6.3;   // (on by default since 2026-12-17; 6.3 / 10 / 16 within 0.05 levels on every record; 0: off)
    if (BMC > 0 && !f->kind && f->e_sa < BMC && f->e_sb < BMC) { *nbo = nbt; d->st.pf_beat_quick++; return 0; }   // (two-antenna units: a kind unit's pairs are not summed - its e_sa, e_sb stay as they were; KBMC below)
    // (a kind unit - one antenna on both channels - has no per-chain C/N (its pairs are not summed): the envelope's, as
    // mode 59 reads it, under KBMC dB (AAF_KBMC, default 12 - the decoder's own 'weak', weak_now): no moves looked for.
    // Pit mode, p28 (C/N 7 dB): 1164 - 2982 refits in 3000 kind units, both stages off their NEON paths, 205 - 260 us a
    // unit live; 84 on rec_wb_s250, 83 on the strong r_kindB)
    static float KRIP = -1; if (KRIP < 0) { const double k = getenv("AAF_KBMC") ? atof(getenv("AAF_KBMC")) : 12.0; KRIP = k > 0 ? (float)pow(10.0, -(k + 3.0) / 20.0) : 1e9f; }
    if (f->kind && f->sn_rip > KRIP) { *nbo = nbt; d->st.pf_beat_quick++; d->st.pf_beat_kweak++; return 0; }
    if (f->bq_n == nw - 1) {
        // (a look first: every 8th block, the last, and those at the USB window - reads late stay late, so a unit off its
        // grid shows in them; none with its best class PF_BH / 2 under its own: none moved, the rest not looked at)
        int sus = 0;
        for (int b = 0; b < nbt && !sus; b++) {
            const int w = f->bi2 < nw && (b == f->bi2 / PF_BB || b == f->bi2 / PF_BB + 1);
            if ((b & 7) && b != nbt - 1 && !w) continue;
            const int b0 = b * PF_BB, b1 = b0 + PF_BB < nw - 3 ? b0 + PF_BB : nw - 3, i = b0 > 2 ? b0 : 2;
            if (i >= b1) continue;
            pf_bc_de(f, i, b1);
            int32_t D[50] = {0}; pf_bc_sums(f, nw, i, b1, D);
            const int32_t s0 = D[47] + D[48] + D[49]; int32_t mn = s0;
            for (int c = 1; c < 25; c++) { const int32_t v = D[47 - c] + D[48 - c] + D[49 - c]; if (v < mn) mn = v; }
            if (s0 - mn > PF_BH / 2) sus = 1;
        }
        if (!sus) { *nbo = nbt; d->st.pf_beat_quick++; return 0; }
    }
    pf_bc_de(f, 2, nw - 3);
    int nb = 0, cur = 0, moved = 0, pend = -1;
    for (int b0 = 0; b0 < nw; b0 += PF_BB, nb++) {
        const int b1 = b0 + PF_BB < nw - 3 ? b0 + PF_BB : nw - 3; int32_t D[50] = {0};
        const int i = b0 > 2 ? b0 : 2;
        if (i < b1) pf_bc_sums(f, nw, i, b1, D); else for (int k = 0; k < 25; k++) D[25 + k] = D[k];
        int32_t *sc = PF_BSC[nb]; int best = cur;
        for (int c = 0; c < 25; c++) sc[c] = D[47 - c] + D[48 - c] + D[49 - c];   // (q with (q + c) mod 25 = 22, 23, 24)
        for (int c = 0; c < 25; c++) if (sc[c] < sc[best]) best = c;
        PF_BO[nb] = nb ? PF_BO[nb - 1] : 0;
        // (a move taken when the next block says so too - its best the same way, half the margin: the box's clean units of 2026-12-16 had a
        // block now and then a class off and the next back, a picture's edge; reads late stay late)
        if (pend >= 0) {
            const int dp = ((pend - cur + 37) % 25) - 12, dn = ((best - cur + 37) % 25) - 12;   // (the next block's best: the same way, as far or further - reads drifting on)
            if (dp * dn > 0 && abs(dn) >= abs(dp) - 2 && sc[cur] - sc[best] > PF_BH / 2) { const int dc = ((pend - cur + 37) % 25) - 12; cur = pend; moved++; PF_BO[nb - 1] += 5 * dc; PF_BO[nb] += 5 * dc; }
            pend = -1;
        }
        if (best != cur && sc[cur] - sc[best] > PF_BH) pend = best;
    }
    *nbo = nb; d->st.pf_beat_flagged += (uint64_t)moved;
    return moved;
}
// The blocks moved placed again: their reads' native samples by their block's offset (in time order still: a read
// early again does not go back over the one before), the steps and turns from the first moved block on.
PF_NI static void pf_beat_refit(aaf_t *d, pf_t *f, int nw, int nb) {
    const int T1 = f->T1c, phi = f->phi; int j0 = nw;
    for (int b = 0; b < nb; b++) if (PF_BO[b]) { j0 = b * PF_BB; break; }
    if (j0 >= nw) return;
    int64_t last = j0 > 0 ? f->ti[j0 - 1] : INT64_MIN;
    for (int i = j0; i < nw; i++) {
        int64_t t = 125 * ((f->sp[i] + phi + PF_BO[i / PF_BB] + 125000000) / 125) - 125000000 - phi;
        if (t <= last) t = last + 125;
        f->ti[i] = t; last = t;
    }
    const int s0 = j0 > 0 ? j0 - 1 : 0;
    f->bq_n = 0;                                                 // (the steps' lengths new: pf_nats' no longer)
    for (int j = s0; j < nw - 1; j++) pf_step1(f, T1, j);
    for (int j = s0 > 3 ? s0 - 3 : 0; j < nw - 1; j++) {         // (pf_unwrap's, scalar)
        const int dt = f->dq[j]; if (!pf_ok(dt)) continue;
        const int a = j >= 2 ? j - 2 : 0, b = j >= 1 ? j - 1 : 0, c = j + 1 < nw - 1 ? j + 1 : j, e = j + 2 < nw - 1 ? j + 2 : c;
        const int pred = pf_sc(cr_med4(f->r0[a], f->r0[b], f->r0[c], f->r0[e]), dt), a0 = f->A[j];
        f->A[j] = (int16_t)(pred + (((a0 - pred) + 8192) & 16383) - 8192);
    }
    d->st.pf_beat_refits++;
}
// (bfast) the moved blocks placed again from their 32-bit places, without writing them out: the steps' lengths from
// the first moved block's on by the same numbers as pf_beat_refit's (its floor; its "not back over the one before" -
// t_i = max(its own, t_i-1 + 125), so t_i - 125 i the running maximum of its own less 125 i, which grows inside a block
// (140 bins a read): only a block whose offset fell can start under it - those reads put right one by one), their
// levels (NEON where 125 / 250 bins) and turns again. 0: not taken.
static inline int64_t pf_bfl(const pf_t *f, int i) {             // (read i's native sample, floor, with its block's offset)
    return (f->bpos + f->so[i] + f->bdl + (i >= f->bi2 ? f->bj2 : 0) + f->phi + PF_BO[i / PF_BB] + 125000000) / 125 - 1000000;
}
PF_NI static void pf_unwrap(pf_t *f, int nw, int j0, int j1);
static int pf_beat_refit_fast(aaf_t *d, pf_t *f, int nw, int nb) {
    const int T1 = f->T1c; int j0 = nw;
    for (int b = 0; b < nb; b++) if (PF_BO[b]) { j0 = b * PF_BB; break; }
    if (j0 >= nw) return 1;
    const int s0 = j0 > 0 ? j0 - 1 : 0;
    int j = s0;
#if defined(AAF_NEON)
    if (f->neon_ok && nw - 1 - s0 >= 16) {
        // (8 at a time: rel_i = the place less read s0's, its block's offset in; floor((rB + rel) / 125) by the multiply
        // as pf_nats_beat_neon - exact while rel < 2^25)
        const int64_t S0 = f->bpos + f->so[s0] + f->bdl + (s0 >= f->bi2 ? f->bj2 : 0) + f->phi + PF_BO[s0 / PF_BB];
        if (S0 >= 0) {
            const int64_t qB = S0 / 125; const int32_t rB = (int32_t)(S0 - 125 * qB);
            const int32_t sb = f->so[s0] + (s0 >= f->bi2 ? f->bj2 : 0) + PF_BO[s0 / PF_BB];
            const int32x4_t vsb = vdupq_n_s32(sb), vbi = vdupq_n_s32(f->bi2), vbj = vdupq_n_s32(f->bj2), lo32 = vdupq_n_s32(0), hi32 = vdupq_n_s32(240);
            const uint32x4_t vrB = vdupq_n_u32((uint32_t)rB), K = vdupq_n_u32(34359739u);
            static const int32_t io[4] = {0, 1, 2, 3}; const int32x4_t vio = vld1q_s32(io);
            int32x4_t mn = vdupq_n_s32(0), mx = vdupq_n_s32(0); int jj = s0;
#define PF_RB4(o) ({ const int32x4_t ix_ = vaddq_s32(vdupq_n_s32(o), vio), bb_ = vdupq_n_s32((((o) >> 6) + 1) << 6); \
            const int32x4_t bo_ = vbslq_s32(vcgeq_s32(ix_, bb_), vdupq_n_s32(PF_BO[((o) >> 6) + 1]), vdupq_n_s32(PF_BO[(o) >> 6])); \
            vaddq_s32(vaddq_s32(vsubq_s32(vld1q_s32(f->so + (o)), vsb), vandq_s32(vreinterpretq_s32_u32(vcgeq_s32(ix_, vbi)), vbj)), bo_); })
#define PF_FL4(r) ({ const uint32x4_t u_ = vaddq_u32(vreinterpretq_u32_s32(r), vrB); vcombine_u32(vshrn_n_u64(vmull_u32(vget_low_u32(u_), vget_low_u32(K)), 32), vshrn_n_u64(vmull_high_u32(u_, K), 32)); })
            for (; jj + 4 <= nw - 1; jj += 4) {                  // (4 steps: reads jj .. jj + 4; a block's edge inside 4 lanes at most once)
                const int32x4_t r = PF_RB4(jj), q = PF_RB4(jj + 1);
                mn = vminq_s32(mn, r); mx = vmaxq_s32(mx, q);
                const int32x4_t dfl = vreinterpretq_s32_u32(vsubq_u32(PF_FL4(q), PF_FL4(r)));
                vst1_s16(f->dq + jj, vmul_n_s16(vmovn_s32(vminq_s32(vmaxq_s32(dfl, lo32), hi32)), 125));
            }
#undef PF_RB4
#undef PF_FL4
            if (vminvq_s32(mn) >= 0 && vmaxvq_s32(mx) < (1 << 25)) j = jj;
        }
    }
#endif
    if (j < nw - 1) { int64_t a = pf_bfl(f, j); for (; j < nw - 1; j++) { const int64_t b = pf_bfl(f, j + 1), dl = 125 * (b - a); f->dq[j] = (int16_t)(dl < 0 ? 0 : dl > 30000 ? 30000 : dl); a = b; } }
    {   // ("not back over the one before": the blocks whose offset fell)
        int64_t Ux = j0 > 0 ? 125 * pf_bfl(f, j0 - 1) - 125 * (int64_t)(j0 - 1) : INT64_MIN;
        for (int b = j0 / PF_BB; b < nb && b * PF_BB < nw; b++) {
            const int i0 = b * PF_BB > j0 ? b * PF_BB : j0, ie = (b + 1) * PF_BB < nw ? (b + 1) * PF_BB : nw;
            {
                int i = i0; while (i < ie && 125 * pf_bfl(f, i) - 125 * (int64_t)i < Ux) i++;
                if (i > i0) {                                    // (reads i0 .. i - 1 one native sample after the one before)
#define PF_TA(k) ((k) >= i0 && (k) < i ? Ux + 125 * (int64_t)(k) : 125 * pf_bfl(f, k))
                    for (int k = i0 - 1; k < i && k < nw - 1; k++) if (k >= 0) { const int64_t dl = PF_TA(k + 1) - PF_TA(k); f->dq[k] = (int16_t)(dl < 0 ? 0 : dl > 30000 ? 30000 : dl); }
#undef PF_TA
                }
            }
            const int64_t ue = 125 * pf_bfl(f, ie - 1) - 125 * (int64_t)(ie - 1); if (ue > Ux) Ux = ue;
        }
    }
    if (s0 == 0) { f->tib[0] = 125 * pf_bfl(f, 0) - f->phi; f->tib[1] = 125 * pf_bfl(f, 1) - f->phi; if (f->tib[1] <= f->tib[0]) f->tib[1] = f->tib[0] + 125; }
    // the levels again from s0 (NEON where 8 steps are 125 / 250 bins), the turns from s0 - 3
    {   // (the lengths not 125 / 250: their count)
        int bad = 0, k = 0;
#if defined(AAF_NEON)
        if (f->neon_ok) { uint16x8_t nb = vdupq_n_u16(0); const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250);
            for (; k + 8 <= nw - 1; k += 8) { const int16x8_t v = vld1q_s16(f->dq + k); nb = vsubq_u16(nb, vmvnq_u16(vorrq_u16(vceqq_s16(v, c125), vceqq_s16(v, c250)))); }
            bad = (int)vaddvq_u16(nb); }
#endif
        for (; k < nw - 1; k++) bad += f->dq[k] != 125 && f->dq[k] != 250;
        f->bq_bad = bad; pf_bq_find(f, nw);
    }
    j = s0;
#if defined(AAF_NEON)
    if (f->neon_ok && !f->bq_bad) { const int n8 = (nw - 1 - j) / 8; if (n8) { pf_steps8_beat_neon(f, T1, j, n8); j += 8 * n8; } }
    if (f->neon_ok) for (; j + 8 <= nw - 1; j += 8) { if (pf_dq_beat8(f->dq, j)) pf_steps8_beat_neon(f, T1, j, 1); else for (int k = j; k < j + 8; k++) pf_step1q(f, T1, k); }
#endif
    for (; j < nw - 1; j++) pf_step1q(f, T1, j);
    pf_unwrap(f, nw, s0 > 3 ? s0 - 3 : 0, nw - 1);
    d->st.pf_beat_refits++;
    return 1;
}
// the steps spread on the native samples they span: A, dq, ti for one sample a native sample (125 bins every step) -
// a sample a read skipped gets the cubic through its two neighbours either side (the step of two split as S / 2 +
// (s_before - s_after) / 6, each of those a native sample's), longer ones the straight line. Returns the samples, or
// -1 (a step not a whole number of native samples, or over PF_KMAX of them: left as it is)
#define PF_FA (pf_work_p->fa)                   // (pf_fill's samples, then A; this and the other scratch arrays one a thread: the pipeline's two stages and more decoders than one)
static inline int pf_fill_a1(int a, int ap, int an) { return (int)(((int64_t)(3 * a + ap - an) * 357913942) >> 31); }   // ((3 a + ap - an) / 6, floor less a hair: NEON's vqdmulh exactly)
#if defined(AAF_NEON)
static uint8_t PF_FT[256][32];                                   // (per mask of the 8 steps two samples long: the 16-sample window's bytes in order)
static int pf_ft_ok;
static void pf_ft_make(void) {
    for (int m = 0; m < 256; m++) {
        int o = 0; for (int l = 0; l < 8; l++) { const int s0 = 2 * l; PF_FT[m][2 * o] = (uint8_t)(2 * s0); PF_FT[m][2 * o + 1] = (uint8_t)(2 * s0 + 1); o++;
            if (m >> l & 1) { PF_FT[m][2 * o] = (uint8_t)(2 * s0 + 2); PF_FT[m][2 * o + 1] = (uint8_t)(2 * s0 + 3); o++; } }
        for (; o < 16; o++) { PF_FT[m][2 * o] = 255; PF_FT[m][2 * o + 1] = 255; }
    }
    pf_ft_ok = 1;
}
// 8 steps j .. j + 7 (dq 125 / 250 all, j - 1 and j + 8 inside): their samples at out, how many
static inline int pf_fill8_neon(const int16_t *A, const int16_t *DQ, int j, int16_t *out) {
    const int16x8_t a = vld1q_s16(A + j), ap = vld1q_s16(A + j - 1), an = vld1q_s16(A + j + 1);
    const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250);
    const uint16x8_t two = vceqq_s16(vld1q_s16(DQ + j), c250);
    const uint16x8_t cub = vandq_u16(two, vandq_u16(vceqq_s16(vld1q_s16(DQ + j - 1), c125), vceqq_s16(vld1q_s16(DQ + j + 1), c125)));
    const int32x4_t M = vdupq_n_s32(357913942);
    const int32x4_t xl = vsubl_s16(vget_low_s16(ap), vget_low_s16(an)), xh = vsubl_high_s16(ap, an);
    const int32x4_t yl = vmlal_n_s16(xl, vget_low_s16(a), 3), yh = vmlal_high_n_s16(xh, a, 3);
    const int16x8_t c3 = vcombine_s16(vmovn_s32(vqdmulhq_s32(yl, M)), vmovn_s32(vqdmulhq_s32(yh, M)));
    const int16x8_t half = vshrq_n_s16(vaddq_s16(a, vreinterpretq_s16_u16(vshrq_n_u16(vreinterpretq_u16_s16(a), 15))), 1);   // (a / 2, toward 0)
    const int16x8_t v0 = vbslq_s16(two, vbslq_s16(cub, c3, half), a), v1 = vsubq_s16(a, v0);
    static const uint16_t bw[8] = {1, 2, 4, 8, 16, 32, 64, 128};
    const unsigned m = vaddvq_u16(vandq_u16(two, vld1q_u16(bw)));
    const uint8x16x2_t z = {{vreinterpretq_u8_s16(vzip1q_s16(v0, v1)), vreinterpretq_u8_s16(vzip2q_s16(v0, v1))}};
    vst1q_u8((uint8_t *)out, vqtbl2q_u8(z, vld1q_u8(PF_FT[m])));
    vst1q_u8((uint8_t *)(out + 8), vqtbl2q_u8(z, vld1q_u8(PF_FT[m] + 16)));
    return 8 + __builtin_popcount(m);
}
// (one chain) 8 steps of 125, 250 or 375 bins (j - 1 and j + 8 inside): PF_FILL1's samples - a step of three native
// samples a / 3, 2 a / 3 - a / 3, a - 2 a / 3 (C's division: toward 0; in 32 bits by the multiply-high, exact for
// |x| < 2^31 / 3), two the cubic or a / 2 as pf_fill8_neon. Out in order by a look-up per 4 steps (2 bits a step:
// PF_FT3, the bytes of v0, v1, v2's four lanes; up to 12 samples, 16 written)
static uint8_t PF_FT3[256][32], PF_FT3N[256];
static int pf_ft3_ok;
static void pf_ft3_make(void) {
    for (int m = 0; m < 256; m++) {
        int o = 0;
        for (int l = 0; l < 4; l++) { const int k = (m >> (2 * l)) & 3; for (int t = 0; t <= k && t < 3; t++) { PF_FT3[m][2 * o] = (uint8_t)(8 * t + 2 * l); PF_FT3[m][2 * o + 1] = (uint8_t)(8 * t + 2 * l + 1); o++; } }
        PF_FT3N[m] = (uint8_t)o;
        for (; o < 16; o++) { PF_FT3[m][2 * o] = 255; PF_FT3[m][2 * o + 1] = 255; }
    }
    pf_ft3_ok = 1;
}
static inline int16x8_t pf_div3_s16(int16x8_t lo2, int16x8_t a, int two) {   // (a / 3, or 2 a / 3 with two, toward 0, from 32-bit lanes)
    (void)lo2;
    const int32x4_t M = vdupq_n_s32(0x2AAAAAAB);
    int32x4_t xl = vmovl_s16(vget_low_s16(a)), xh = vmovl_high_s16(a);
    if (two) { xl = vshlq_n_s32(xl, 1); xh = vshlq_n_s32(xh, 1); }
    const int32x4_t ql = vsubq_s32(vqdmulhq_s32(xl, M), vshrq_n_s32(xl, 31)), qh = vsubq_s32(vqdmulhq_s32(xh, M), vshrq_n_s32(xh, 31));
    return vcombine_s16(vmovn_s32(ql), vmovn_s32(qh));
}
static inline int pf_fill8_k3_neon(const int16_t *A, const int16_t *DQ, int j, int16_t *out) {
    const int16x8_t a = vld1q_s16(A + j), ap = vld1q_s16(A + j - 1), an = vld1q_s16(A + j + 1), dq = vld1q_s16(DQ + j);
    const int16x8_t c125 = vdupq_n_s16(125);
    const uint16x8_t two = vceqq_s16(dq, vdupq_n_s16(250)), three = vceqq_s16(dq, vdupq_n_s16(375));
    const uint16x8_t cub = vandq_u16(two, vandq_u16(vceqq_s16(vld1q_s16(DQ + j - 1), c125), vceqq_s16(vld1q_s16(DQ + j + 1), c125)));
    const int32x4_t M = vdupq_n_s32(357913942);
    const int32x4_t xl = vsubl_s16(vget_low_s16(ap), vget_low_s16(an)), xh = vsubl_high_s16(ap, an);
    const int32x4_t yl = vmlal_n_s16(xl, vget_low_s16(a), 3), yh = vmlal_high_n_s16(xh, a, 3);
    const int16x8_t c3 = vcombine_s16(vmovn_s32(vqdmulhq_s32(yl, M)), vmovn_s32(vqdmulhq_s32(yh, M)));
    const int16x8_t half = vshrq_n_s16(vaddq_s16(a, vreinterpretq_s16_u16(vshrq_n_u16(vreinterpretq_u16_s16(a), 15))), 1);   // (a / 2, toward 0)
    const int16x8_t t1 = pf_div3_s16(a, a, 0), t2 = pf_div3_s16(a, a, 1);
    const int16x8_t v0 = vbslq_s16(three, t1, vbslq_s16(two, vbslq_s16(cub, c3, half), a));
    const int16x8_t v1 = vbslq_s16(three, vsubq_s16(t2, t1), vsubq_s16(a, v0)), v2 = vsubq_s16(a, t2);
    static const uint16_t bw[8] = {1, 4, 16, 64, 1, 4, 16, 64};
    const uint16x8_t km = vmulq_u16(vorrq_u16(vandq_u16(two, vdupq_n_u16(1)), vandq_u16(three, vdupq_n_u16(2))), vld1q_u16(bw));
    const unsigned m0 = vaddv_u16(vget_low_u16(km)), m1 = vaddv_u16(vget_high_u16(km));
    const uint8x16x2_t z0 = {{vreinterpretq_u8_s16(vcombine_s16(vget_low_s16(v0), vget_low_s16(v1))), vreinterpretq_u8_s16(vcombine_s16(vget_low_s16(v2), vget_low_s16(v2)))}};
    const uint8x16x2_t z1 = {{vreinterpretq_u8_s16(vcombine_s16(vget_high_s16(v0), vget_high_s16(v1))), vreinterpretq_u8_s16(vcombine_s16(vget_high_s16(v2), vget_high_s16(v2)))}};
    vst1q_u8((uint8_t *)out, vqtbl2q_u8(z0, vld1q_u8(PF_FT3[m0]))); vst1q_u8((uint8_t *)(out + 8), vqtbl2q_u8(z0, vld1q_u8(PF_FT3[m0] + 16)));
    const int n0 = PF_FT3N[m0];
    vst1q_u8((uint8_t *)(out + n0), vqtbl2q_u8(z1, vld1q_u8(PF_FT3[m1]))); vst1q_u8((uint8_t *)(out + n0 + 8), vqtbl2q_u8(z1, vld1q_u8(PF_FT3[m1] + 16)));
    return n0 + PF_FT3N[m1];
}
static inline int pf_blk_ok3(const pf_t *f, int j) {            // (steps j .. j + 7 all 125 / 250 / 375 bins, from pf_bq_find3's list)
    for (int k = 0; k < f->bqb3n; k++) if ((unsigned)(f->bqb3[k] - j) < 8u) return 0;
    return 1;
}
#endif
// (the default rate) B's own delay: B's antenna path holds its signal K native samples after A's (p12, bdel4: -0.10
// and -0.22 - the two streams, 2026-12-16). Each step from A to B then turns K x the frequency short, from B to A as
// much long: off each, the frequency the three steps around it make (their alternating parts cancel there) less the
// unit's mean (B's turn psi is fitted at its own). K: every 4th unit, the steps' alternating part a bin against that
// frequency, summed over 16 of them (64 units, 13 ms), K moved by half what they say (slope -1.85: measured on
// p12 at three K). p12/rec_lo2250 video SNR 31.1 -> 37.8 dB, rec_afcon 25.4 -> 39.5. A kind unit (one antenna on
// both channels) measures 0: the delay is the antenna's path, not the channel's - left as it is.
static const int32_t PF_RK[3 * PF_KMAX + 1] = {0, 65536, 32768, 21845, 16384, 13107, 10923, 9362, 8192, 7282, 6554, 5958, 5461, 5041, 4681, 4369};   // (65536 / k)
// (each read's chain - 1 B - and each step's native samples - 0 a step of another length - once a unit: no remainder a
// step. The first try took so % 280 twice and dq / 125 three times a step on every dual unit: 210 us a frame on the
// A55, 9a9a9bb)
#define PF_CB (pf_work_p->cb)
#define PF_K1 (pf_work_p->k1)
#define PF_SG (pf_work_p->sg)   // (SG: CB[j + 1] - CB[j], the apply's)
static void pf_bd_cb_gen(const pf_t *f, int j, int j1) {        // (PF_CB for reads j .. j1 - 1 from their places)
#if defined(AAF_NEON)
    if (f->neon_ok) {                                            // (8 reads at a time: x - 280 round(x / 280) in floats, exact for |x| < 2^22 - a unit's places)
        const float32x4_t r280 = vdupq_n_f32(1.0f / 280.0f); const uint8x8_t one = vdup_n_u8(1);
        for (; j + 8 <= j1; j += 8) {
            const int32x4_t x0 = vld1q_s32(f->so + j), x1 = vld1q_s32(f->so + j + 4);
            const int32x4_t q0 = vcvtnq_s32_f32(vmulq_f32(vcvtq_f32_s32(x0), r280)), q1 = vcvtnq_s32_f32(vmulq_f32(vcvtq_f32_s32(x1), r280));
            const uint16x8_t eq = vcombine_u16(vmovn_u32(vceqq_s32(vmulq_n_s32(q0, 280), x0)), vmovn_u32(vceqq_s32(vmulq_n_s32(q1, 280), x1)));
            vst1_s8(PF_CB + j, vreinterpret_s8_u8(vadd_u8(vmovn_u16(eq), one)));   // (A's: -1 + 1 = 0; B's 1)
        }
    }
#endif
    for (; j < j1; j++) PF_CB[j] = (int8_t)(f->so[j] % 280 != 0);
}
// (pf_alt_turn's line, so[n] = sr_b + 140 n: the chains alternate there, the first's from sr_b / 140 + n - 13k
// instructions a dual unit by the floats, 8702a7e. so[] read outside a .. b only)
static inline void pf_bd_reg(const pf_t *f, int nw, int *a, int *b) {
    *a = *b = 0;
#if defined(AAF_NEON)
    if (f->neon_ok && f->sr_h == 140 && f->sr_hi > f->sr_lo && f->sr_b % 140 == 0) { *a = f->sr_lo; *b = f->sr_hi < nw ? f->sr_hi : nw; if (*b < *a) *b = *a; }
#else
    (void)f; (void)nw;
#endif
}
static void pf_bd_cb(const pf_t *f, int nw) {
    int a, b; pf_bd_reg(f, nw, &a, &b); (void)b;
    pf_bd_cb_gen(f, 0, a);
    int j = a;
#if defined(AAF_NEON)
    if (b > a) {
        static const int8_t p01[32] = {0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1};
        static const int16_t s01[16] = {1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1};
        const int ph = (f->sr_b / 140) & 1;                      // (read n's chain: (ph + n) & 1)
        for (; j + 16 <= b; j += 16) vst1q_s8(PF_CB + j, vld1q_s8(p01 + ((ph + j) & 1)));
        for (; j < b; j++) PF_CB[j] = (int8_t)((ph + j) & 1);
        int k = a; const int ke = b - 1 < nw - 1 ? b - 1 : nw - 1;   // (SG[k] = CB[k + 1] - CB[k]: +1 from an A, -1 from a B)
        for (; k + 8 <= ke; k += 8) vst1q_s16(PF_SG + k, vld1q_s16(s01 + ((ph + k) & 1)));
        pf_bd_cb_gen(f, b, nw);
        int t = 0;
        if (f->neon_ok) for (; t + 8 <= nw - 1; t += 8) { if (t >= a && t + 8 <= k) { t = k - 8; continue; } vst1q_s16(PF_SG + t, vmovl_s8(vsub_s8(vld1_s8(PF_CB + t + 1), vld1_s8(PF_CB + t)))); }
        for (; t < nw - 1; t++) if (t < a || t >= k) PF_SG[t] = (int16_t)(PF_CB[t + 1] - PF_CB[t]);
        return;
    }
#endif
    pf_bd_cb_gen(f, j, nw);
    j = 0;
#if defined(AAF_NEON)
    if (f->neon_ok) for (; j + 8 <= nw - 1; j += 8) vst1q_s16(PF_SG + j, vmovl_s8(vsub_s8(vld1_s8(PF_CB + j + 1), vld1_s8(PF_CB + j))));
#endif
    for (; j < nw - 1; j++) PF_SG[j] = (int16_t)(PF_CB[j + 1] - PF_CB[j]);
}
static void pf_bd_k1(const pf_t *f, int nw) {                  // (each step's native samples, for the statistic)
    int j = 0;
#if defined(AAF_NEON)
    if (f->neon_ok) {                                            // (dt / 125 by (2 dt 263) >> 16: exact on the multiples of 125 up to 305 of them)
        const int16x8_t one = vdupq_n_s16(1), kmax = vdupq_n_s16(PF_KMAX);
        for (; j + 8 <= nw - 1; j += 8) {
            const int16x8_t dt = vld1q_s16(f->dq + j), q = vqdmulhq_n_s16(dt, 263);
            const uint16x8_t ok = vandq_u16(vceqq_s16(vmulq_n_s16(q, 125), dt), vandq_u16(vcgeq_s16(q, one), vcleq_s16(q, kmax)));
            vst1_s8(PF_K1 + j, vmovn_s16(vandq_s16(q, vreinterpretq_s16_u16(ok))));
        }
    }
#endif
    for (; j < nw - 1; j++) { const int dt = f->dq[j]; PF_K1[j] = (int8_t)(dt > 0 && dt % 125 == 0 && dt <= 125 * PF_KMAX ? dt / 125 : 0); }
    PF_K1[nw - 1] = 0;
}
static void pf_bd_flags(const pf_t *f, int nw) { pf_bd_cb(f, nw); pf_bd_k1(f, nw); }
static void pf_bd_sg(int nw) {                                   // (PF_SG from PF_CB - as pf_bd_cb writes it)
    int j = 0;
#if defined(AAF_NEON)
    for (; j + 8 <= nw - 1; j += 8) vst1q_s16(PF_SG + j, vmovl_s8(vsub_s8(vld1_s8(PF_CB + j + 1), vld1_s8(PF_CB + j))));
#endif
    for (; j < nw - 1; j++) PF_SG[j] = (int16_t)(PF_CB[j + 1] - PF_CB[j]);
}
// (the apply pass in 16 bits, in place, one pass. The local rate it scales by K is the steps' mean weighted 1 2 1 -
// F = rdmulh(ac, T) + rdmulh(hadd(am, ap), T), T = 65536 / (k0 + 2 k1 + k2), a native sample's turn there - not the
// plain mean of the three: their rates alternate A to B, B to A, and the plain mean keeps a third of that alternation
// (the two chains' independent noise at the read rate's half), which the sign of the correction, itself alternating,
// turns into noise at the picture's low frequencies: on the bench's strong dual records (B1 - B3, both antennas at 20
// dB) the sync tip's noise 52 against 47 levels, fusion-comb 2026-12-17. 1 2 1 has no response at that alternation and
// more at the colour subcarrier (0.59 against 0.45). Its difference from the mean saturated, times K (rdmulh); C and
// NEON the same integers)
static inline int16_t pf_rdm(int a, int b) { const int32_t p = (2 * a * b + 32768) >> 16; return (int16_t)(p > 32767 ? 32767 : p < -32768 ? -32768 : p); }   // (vqrdmulh)
static inline int pf_bd_k(int dt) { return dt > 0 && dt % 125 == 0 && dt <= 125 * PF_KMAX ? dt / 125 : 0; }
static const int16_t PF_T121[32] = {0, 0, 0, 0, 16384, 13107, 10923, 9362, 8192, 7282, 6554, 5958, 5461, 5041, 4681, 4369, 4096, 3855, 3641, 3449, 3277};   // (65536 / (k0 + 2 k1 + k2), rounded)
static inline int16_t pf_bd_one(int am, int ac, int ap, int sg, int ks2, int F0c, int Kq) {
    const int T = PF_T121[ks2], h = (am + ap) >> 1;
    const int16_t F = (int16_t)(pf_rdm(ac, T) + pf_rdm(h, T));
    int dd = F - F0c; dd = dd > 32767 ? 32767 : dd < -32768 ? -32768 : dd;
    return (int16_t)(ac - sg * pf_rdm(dd, Kq));
}
#if defined(AAF_NEON)
// (T for k0 + 2 k1 + k2 = ks2 by a byte table look-up of 16-bit lanes: bytes 2 ks2, 2 ks2 + 1 of PF_T121, three registers: ks2 up to 20)
static inline int16x8_t pf_bd_t121(const uint8x16x3_t t, int16x8_t ks2) {
    return vreinterpretq_s16_u8(vqtbl3q_u8(t, vreinterpretq_u8_u16(vmlaq_n_u16(vdupq_n_u16(0x100), vreinterpretq_u16_s16(ks2), 0x202))));
}
static inline int16x8_t pf_bd_one8(int16x8_t am, int16x8_t ac, int16x8_t ap, int16x8_t T, int16x8_t f0, int16_t Kq, int16x8_t sg) {
    const int16x8_t F = vaddq_s16(vqrdmulhq_s16(ac, T), vqrdmulhq_s16(vhaddq_s16(am, ap), T));
    return vmlsq_s16(ac, vqrdmulhq_n_s16(vqsubq_s16(F, f0), Kq), sg);
}
// (every step 125 / 250 bins - the mean's pass saw it: k = 1 + (dq == 250), no test a lane; the signs ready in PF_SG.
// The same integers as pf_bd_one)
static int pf_bd_apply_q(pf_t *f, int nw, int F0c, int Kq, int *prev) {
    const uint8x16x3_t tt = vld1q_u8_x3((const uint8_t *)PF_T121);
    const int16x8_t f0 = vdupq_n_s16((int16_t)F0c), c250 = vdupq_n_s16(250), one = vdupq_n_s16(1);
    int16x8_t pv = vdupq_n_s16(f->A[0]), kpv = vdupq_n_s16((int16_t)(1 + (f->dq[0] == 250))), kc = vsubq_s16(one, vreinterpretq_s16_u16(vceqq_s16(vld1q_s16(f->dq + 1), c250)));
    int j = 1;
    for (; j + 8 <= nw - 2 && j + 16 <= PF_W; j += 8) {
        const int16x8_t kn = vsubq_s16(one, vreinterpretq_s16_u16(vceqq_s16(vld1q_s16(f->dq + j + 8), c250)));
        const int16x8_t ks2 = vaddq_s16(vaddq_s16(vextq_s16(kpv, kc, 7), vshlq_n_s16(kc, 1)), vextq_s16(kc, kn, 1));
        const int16x8_t ac = vld1q_s16(f->A + j), ap = vld1q_s16(f->A + j + 1), am = vextq_s16(pv, ac, 7);
        vst1q_s16(f->A + j, pf_bd_one8(am, ac, ap, pf_bd_t121(tt, ks2), f0, (int16_t)Kq, vld1q_s16(PF_SG + j)));
        pv = ac; kpv = kc; kc = kn;
    }
    *prev = vgetq_lane_s16(pv, 7); return j;
}
#endif
#if defined(AAF_NEON)
// (some steps not 125 / 250 bins, all of them in the odd steps' list: blocks whose steps j - 1 .. j + 8 are all 125 /
// 250 by pf_bd_apply_q's arithmetic, the others by the general one - the same integers block for block. The box's
// dual units had a few odd steps at the ends and the USB window, so the general pass ran on all: 29 us a unit, 8702a7e)
#define PF_BDK(v) ({ const int16x8_t v_ = (v), q_ = vqdmulhq_n_s16(v_, 263); vandq_s16(q_, vreinterpretq_s16_u16(vandq_u16(vceqq_s16(vmulq_n_s16(q_, 125), v_), vandq_u16(vcgeq_s16(q_, one), vcleq_s16(q_, kmax))))); })
// (the general block: k 0 for a step of no whole native samples, then that lane's sign 0 - the step left as it is)
static inline int16x8_t pf_bd_gen8(const uint8x16x3_t tt, int16x8_t km, int16x8_t kc, int16x8_t kp, int16x8_t am, int16x8_t ac, int16x8_t ap, int j, int16x8_t f0, int16_t Kq) {
    const uint16x8_t ok = vandq_u16(vandq_u16(vtstq_s16(km, km), vtstq_s16(kc, kc)), vtstq_s16(kp, kp));
    const int16x8_t sg = vandq_s16(vmovl_s8(vsub_s8(vld1_s8(PF_CB + j + 1), vld1_s8(PF_CB + j))), vreinterpretq_s16_u16(ok));
    const int16x8_t ks2 = vaddq_s16(vaddq_s16(km, vshlq_n_s16(kc, 1)), kp);   // (0 .. 20)
    return pf_bd_one8(am, ac, ap, pf_bd_t121(tt, ks2), f0, Kq, sg);
}
static int pf_bd_apply_l(pf_t *f, int nw, int F0c, int Kq, int *prev) {
    const uint8x16x3_t tt = vld1q_u8_x3((const uint8_t *)PF_T121);
    const int16x8_t f0 = vdupq_n_s16((int16_t)F0c), c250 = vdupq_n_s16(250), one = vdupq_n_s16(1), kmax = vdupq_n_s16(PF_KMAX);
    const int *bq = f->bqb, nbq = f->bqbn; int kb = 0;
    int16x8_t pv = vdupq_n_s16(f->A[0]), kpv = vdupq_n_s16((int16_t)pf_bd_k(f->dq[0])), kc = PF_BDK(vld1q_s16(f->dq + 1));
    int j = 1;
    for (; j + 8 <= nw - 2 && j + 16 <= PF_W; j += 8) {
        while (kb < nbq && bq[kb] < j - 1) kb++;
        const int nb = kb < nbq ? bq[kb] : INT32_MAX;              // (the next odd step at j - 1 or after)
        const int16x8_t kn = nb > j + 15 ? vsubq_s16(one, vreinterpretq_s16_u16(vceqq_s16(vld1q_s16(f->dq + j + 8), c250))) : PF_BDK(vld1q_s16(f->dq + j + 8));
        const int16x8_t ac = vld1q_s16(f->A + j), ap = vld1q_s16(f->A + j + 1), am = vextq_s16(pv, ac, 7);
        const int16x8_t km = vextq_s16(kpv, kc, 7), kp = vextq_s16(kc, kn, 1);
        if (nb > j + 8) {                                          // (steps j - 1 .. j + 8 all 125 / 250: pf_bd_apply_q's block)
            const int16x8_t ks2 = vaddq_s16(vaddq_s16(km, vshlq_n_s16(kc, 1)), kp);
            vst1q_s16(f->A + j, pf_bd_one8(am, ac, ap, pf_bd_t121(tt, ks2), f0, (int16_t)Kq, vld1q_s16(PF_SG + j)));
        } else vst1q_s16(f->A + j, pf_bd_gen8(tt, km, kc, kp, am, ac, ap, j, f0, (int16_t)Kq));
        pv = ac; kpv = kc; kc = kn;
    }
    *prev = vgetq_lane_s16(pv, 7); return j;
}
#endif
static void pf_bd_apply(pf_t *f, int nw, int F0c, int Kq, int q) {
    (void)q; int j = 1, prev = f->A[0];                                  // (prev: the step before j as it was)
#if defined(AAF_NEON)
    if (q && f->neon_ok && nw >= 24) j = pf_bd_apply_q(f, nw, F0c, Kq, &prev);
    else if (f->neon_ok && nw >= 24 && f->bq_n == nw - 1 && f->bqbn >= 0) j = pf_bd_apply_l(f, nw, F0c, Kq, &prev);
    else if (f->neon_ok && nw >= 24) {
        const uint8x16x3_t tt = vld1q_u8_x3((const uint8_t *)PF_T121);
        const int16x8_t one = vdupq_n_s16(1), kmax = vdupq_n_s16(PF_KMAX), f0 = vdupq_n_s16((int16_t)F0c);
        int16x8_t pv = vdupq_n_s16((int16_t)f->A[0]), kpv = vdupq_n_s16((int16_t)pf_bd_k(f->dq[0])), kc = PF_BDK(vld1q_s16(f->dq + 1));
        for (; j + 8 <= nw - 2 && j + 16 <= PF_W; j += 8) {
            const int16x8_t kn = PF_BDK(vld1q_s16(f->dq + j + 8));
            const int16x8_t km = vextq_s16(kpv, kc, 7), kp = vextq_s16(kc, kn, 1);
            const int16x8_t ac = vld1q_s16(f->A + j), ap = vld1q_s16(f->A + j + 1), am = vextq_s16(pv, ac, 7);
            vst1q_s16(f->A + j, pf_bd_gen8(tt, km, kc, kp, am, ac, ap, j, f0, (int16_t)Kq));
            pv = ac; kpv = kc; kc = kn;
        }
        prev = vgetq_lane_s16(pv, 7);
    }
#endif
    for (; j < nw - 2; j++) {
        const int ac = f->A[j], sg = PF_CB[j + 1] - PF_CB[j], k0 = pf_bd_k(f->dq[j - 1]), k1 = pf_bd_k(f->dq[j]), k2 = pf_bd_k(f->dq[j + 1]);
        if (sg && k0 && k1 && k2) f->A[j] = pf_bd_one(prev, ac, f->A[j + 1], sg, k0 + 2 * k1 + k2, F0c, Kq);
        prev = ac;
    }
}
#if defined(AAF_NEON)
#undef PF_BDK
#endif
// (the statistic's gate: only where the chains are alike - both used, both over 10 dB C/N, within 6 dB - and their powers
// within 6 dB, both over 20 levels rms: p7/rec_fusedual, B's power a quarter of A's, moved K about -0.08 .. +0.05 and
// left it at +0.05: video SNR 37.5 -> 33.9)
static inline int pf_bd_gate(const pf_t *f) {
    return !(f->amode != 0 || fmin(f->e_sa, f->e_sb) < 10.0 || fmax(f->e_sa, f->e_sb) > 4.0 * fmin(f->e_sa, f->e_sb) || fmin(f->Ra, f->Rb) < 400.0 || fmax(f->Ra, f->Rb) > 4.0 * fmin(f->Ra, f->Rb));
}
// (the steps' mean turn a native sample, F0, and whether all are 125 / 250 bins long, q; ok: some length at all)
typedef struct { int ok, q; int32_t F0; } pf_bdp_t;
static void pf_bd_sums(const pf_t *f, int nw, pf_bdp_t *p) {
    int64_t s0 = 0, n0 = 0; int j = 0, q = 1;                  // (q: every step 125 / 250 bins)
#if defined(AAF_NEON)
    if (f->neon_ok) {
        int32x4_t sa = vdupq_n_s32(0), sd = vdupq_n_s32(0); uint16x8_t ok = vdupq_n_u16(0xffff); const int16x8_t c125 = vdupq_n_s16(125), c250 = vdupq_n_s16(250);
        for (; j + 8 <= nw - 1; j += 8) { const int16x8_t dt = vld1q_s16(f->dq + j); sa = vpadalq_s16(sa, vld1q_s16(f->A + j)); sd = vpadalq_s16(sd, dt); ok = vandq_u16(ok, vorrq_u16(vceqq_s16(dt, c125), vceqq_s16(dt, c250))); }
        s0 = vaddvq_s32(sa); n0 = vaddvq_s32(sd); q = vminvq_u16(ok) != 0;
    }
#endif
    for (; j < nw - 1; j++) { s0 += f->A[j]; n0 += f->dq[j]; q &= f->dq[j] == 125 || f->dq[j] == 250; }
    p->ok = n0 > 0; p->q = q; p->F0 = n0 > 0 ? (int32_t)((125 * s0) / n0) : 0;   // (the mean turn a native sample)
}
// (meas: the statistic this unit - every 16th; gate: pf_bd_gate's. Piped, the second stage may run it on the unit's
// steps (AA_PAIR_BD2): the same K, the same integers - its state handed on with the slots'. pre, cb: the first stage's
// sums and chains (PF_CB) for the unit - AA_PAIR_BD2=2; NULL: made here)
static void pf_bdelay(aaf_t *d, pf_t *f, int nw, int meas, int gate, const pf_bdp_t *pre, const int8_t *cb) {
    if (nw < 8) return;
    const int32_t Kq = (int32_t)lrint(f->bk * 32768.0);           // (K, Q15)
    if (!Kq && !meas) return;
    pf_bdp_t p_; if (!pre) { pf_bd_sums(f, nw, &p_); pre = &p_; }
    if (!pre->ok) return;
    const int32_t F0 = pre->F0; const int q = pre->q; int j;
    if (cb) { memcpy(PF_CB, cb, (size_t)nw); pf_bd_sg(nw); if (meas) pf_bd_k1(f, nw); }
    else if (meas) pf_bd_flags(f, nw); else pf_bd_cb(f, nw);
    if (Kq) pf_bd_apply(f, nw, F0 > 32767 ? 32767 : F0 < -32768 ? -32768 : F0, Kq, q);
    if (!meas) return;                                           // (the statistic: on the steps as they are now)
    if (!gate) return;                                           // (pf_bd_gate)
    // (every third step - an odd stride: both directions - integers through 65536 / k, a double multiply-add a step, no
    // division: the doubles and divisions of every step took 270 us a frame on the A55, 0d31906; the unit's first 1024
    // alone saw the same part of the picture every time - synthetic bars -0.251 for -0.2)
    double num = 0, den = 0; j = 1;
#if defined(AAF_NEON)
    if (f->neon_ok) {
        // (8 of them a pass: A, K1, CB by VLD3 (j - 1, j, j + 1 of j = 1 + 3 t), D and g in 64-bit lanes - the same integers,
        // PF_RK by TBL; then summed in their order by the loop's own expression. 60k instructions every 16th unit - a
        // 1-in-16 unit some 40 us slower, 8702a7e)
        const uint8x16x4_t T = vld1q_u8_x4((const uint8_t *)PF_RK); const uint32x4_t i0 = vdupq_n_u32(0x03020100u);
        const int64x2_t vF0 = vdupq_n_s64(F0);
        for (; j + 21 <= nw - 3; j += 24) {
            const int16x8x3_t a = vld3q_s16(f->A + j - 1); const int8x8x3_t kk = vld3_s8(PF_K1 + j - 1), cb = vld3_s8(PF_CB + j - 1);
            const int8x8_t sg = vsub_s8(cb.val[2], cb.val[1]);
            const uint8x8_t ok = vand_u8(vand_u8(vtst_s8(sg, sg), vtst_s8(kk.val[0], kk.val[0])), vand_u8(vtst_s8(kk.val[1], kk.val[1]), vtst_s8(kk.val[2], kk.val[2])));
            if (!vmaxv_u8(ok)) continue;
            int64_t Dv[8], gv[8]; uint8_t okv[8]; vst1_u8(okv, ok);
            const int16x8_t sg16 = vmovl_s8(sg); const uint16x8_t k0 = vmovl_u8(vreinterpret_u8_s8(kk.val[0])), k1 = vmovl_u8(vreinterpret_u8_s8(kk.val[1])), k2 = vmovl_u8(vreinterpret_u8_s8(kk.val[2]));
            for (int h = 0; h < 2; h++) {
#define PF_RKG(k) vreinterpretq_s32_u8(vqtbl4q_u8(T, vreinterpretq_u8_u32(vmlaq_n_u32(i0, (k), 0x04040404u))))
                const uint32x4_t q0 = h ? vmovl_high_u16(k0) : vmovl_u16(vget_low_u16(k0)), q1 = h ? vmovl_high_u16(k1) : vmovl_u16(vget_low_u16(k1)), q2 = h ? vmovl_high_u16(k2) : vmovl_u16(vget_low_u16(k2));
                const int32x4_t r0 = PF_RKG(q0), r1 = PF_RKG(q1), r2 = PF_RKG(q2), rs = PF_RKG(vaddq_u32(vaddq_u32(q0, q1), q2));
#undef PF_RKG
                const int32x4_t a0 = h ? vmovl_high_s16(a.val[0]) : vmovl_s16(vget_low_s16(a.val[0])), a1 = h ? vmovl_high_s16(a.val[1]) : vmovl_s16(vget_low_s16(a.val[1])), a2 = h ? vmovl_high_s16(a.val[2]) : vmovl_s16(vget_low_s16(a.val[2]));
                const int32x4_t sm = vaddq_s32(vaddq_s32(a0, a1), a2), W = vaddq_s32(r1, vshrq_n_s32(vaddq_s32(r0, r2), 1));
                const int32x4_t s32 = h ? vmovl_high_s16(sg16) : vmovl_s16(vget_low_s16(sg16));
                const int64x2_t Dl = vsubq_s64(vmull_s32(vget_low_s32(a1), vget_low_s32(r1)), vshrq_n_s64(vaddq_s64(vmull_s32(vget_low_s32(a0), vget_low_s32(r0)), vmull_s32(vget_low_s32(a2), vget_low_s32(r2))), 1));
                const int64x2_t Dh = vsubq_s64(vmull_high_s32(a1, r1), vshrq_n_s64(vaddq_s64(vmull_high_s32(a0, r0), vmull_high_s32(a2, r2)), 1));
                const int64x2_t Fl = vsubq_s64(vshrq_n_s64(vmull_s32(vget_low_s32(sm), vget_low_s32(rs)), 16), vF0), Fh = vsubq_s64(vshrq_n_s64(vmull_high_s32(sm, rs), 16), vF0);
                const int32x4_t Fs = vmulq_s32(vcombine_s32(vmovn_s64(Fl), vmovn_s64(Fh)), s32);   // (|F| < 2^17: sg F in 32 bits)
                vst1q_s64(Dv + 4 * h, Dl); vst1q_s64(Dv + 4 * h + 2, Dh);
                vst1q_s64(gv + 4 * h, vmull_s32(vget_low_s32(Fs), vget_low_s32(W))); vst1q_s64(gv + 4 * h + 2, vmull_high_s32(Fs, W));
            }
            for (int t = 0; t < 8; t++) if (okv[t]) { const int64_t D = Dv[t], g = gv[t]; num += (double)D * (double)g; den += (double)g * (double)g; }
        }
    }
#endif
    for (; j < nw - 2; j += 3) {
        const int sg = PF_CB[j + 1] - PF_CB[j], k[3] = {PF_K1[j - 1], PF_K1[j], PF_K1[j + 1]};
        if (!sg || !k[0] || !k[1] || !k[2]) continue;
        const int64_t D = (int64_t)f->A[j] * PF_RK[k[1]] - (((int64_t)f->A[j - 1] * PF_RK[k[0]] + (int64_t)f->A[j + 1] * PF_RK[k[2]]) >> 1);   // (Q16, a native sample)
        const int64_t F = (((int64_t)(f->A[j - 1] + f->A[j] + f->A[j + 1]) * PF_RK[k[0] + k[1] + k[2]]) >> 16) - F0;   // (a native sample's turn, less the mean)
        const int64_t g = sg * F * (PF_RK[k[1]] + ((PF_RK[k[0]] + PF_RK[k[2]]) >> 1));   // (Q16: what a K more takes off D)
        num += (double)D * (double)g; den += (double)g * (double)g;
    }
    f->bk_n += num; f->bk_d += den;
    if (++f->bk_u < 8) return;                                   // (every 8 measured units: 128 units)
    static double FX = -99; if (FX == -99) FX = getenv("AAF_BDK") ? atof(getenv("AAF_BDK")) : 99;   // (DEBUG: K held there)
    if (FX != 99) { f->bk = FX; f->bk_n = f->bk_d = 0; f->bk_u = 0; d->st.pf_bdel = f->bk; return; }
    if (f->bk_d > 0) { const double e = f->bk_n / f->bk_d; f->bk += 0.5 * e; f->bk = f->bk > 0.5 ? 0.5 : f->bk < -0.5 ? -0.5 : f->bk; }
    f->bk_n = f->bk_d = 0; f->bk_u = 0; d->st.pf_bdel = f->bk;
}
// ---------------------------------------------------------------- the chains weighted per sample (fusion-comb)
// The stream's samples alternate A, B, A, B (both chains in every chunk, B m pairs on: A_j at n = 2 j - m, B_j-m at n + 1 -
// pf_alt_turn's order, m 0 too).
// Equal weights are right for chains alike; a chain several dB under the other adds its noise and its clicks at full
// weight (equal-weight gain 0 dB at 3.3 dB apart, p30 d1), and the rule before took it out below 4.8 dB C/N (PFTH),
// which left the better chain at half the instants (now from 2 dB down: pf_block_alt). Here, where the chains' C/N (M2M4 over the unit's summed pairs) lie 2 dB
// or more apart, each sample n of the worse chain is drawn toward the line through its two neighbours of the better
// one, by w = vW / (vW + vB / 2 + 0.02): the phase variances of a worse sample (1 / (2 C/N)) and of the neighbours'
// mean, plus 0.02 rad^2 for the picture's own bend between them (the subcarrier's: forced on two chains alike at 20 dB
// it took the colour's saturation 7 % down without it, 3.5 % with). And the two steps' sum over it - the better chain's
// own step from one neighbour to the next - takes the turn nearest the median of that chain's steps around it (two
// before, two after), as its own stream would read it: the worse chain's samples move the picture's noise, never its
// clicks. Bench (explore/fusioncomb, set A: A 1.5 - 2.3 dB, B 6.2 - 7.7): the picture's noise on flat areas 1.8 - 2.8 dB
// under the stream without A, the sync tip's 2.3 - 2.7 dB, clicks as few. Per sample n of the worse chain, steps n - 1
// and n (each between a worse and a better sample - no step touched twice), k0, k1 their native samples (1 .. 5):
//   S = A[n-1] + A[n]; r = S 4096 / (k0 + k1) rounded (Q12 table, a native sample's turn) for every n;
//   where the four around (n -+ 2, -+ 4) are whole: S' = the turn of S nearest (k0 + k1) cr_med4(r around), A[n-1] += S' - S;
//   D = (k0 A[n] - k1 A[n-1]) 4096 / (k0 + k1) rounded (Q12); CR = D w (Q15, rounded); A[n-1] += CR, A[n] -= CR (saturated).
// Integers; C and NEON the same. After B's delay (with AA_PAIR_BD2, B's delay on the second stage, before it). AAF_PFCOMB=0:
// off.
static const int16_t PF_RQ12[16] = {0, 4096, 2048, 1365, 1024, 819, 683, 585, 512, 455, 410, 0, 0, 0, 0, 0};   // (4096 / ks, rounded: Q12 keeps the products in 32 bits)
#define PF_CS (pf_work_p->cs)
#define PF_CK (pf_work_p->ck)   // (per worse sample: its pair's rate, its pair's native samples (0: not whole))
static inline int pf_cmb_k(int dt) { return dt >= 125 && dt <= 125 * PF_KMAX && dt % 125 == 0 ? dt / 125 : 0; }
static inline int16_t pf_cmb_s16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
static void pf_comb(aaf_t *d, pf_t *f, int nw) {
    static int on = -1; if (on < 0) on = getenv("AAF_PFCOMB") ? atoi(getenv("AAF_PFCOMB")) : 1;
    f->cmbq = 0;
    if (!on || f->alt != 2 || f->kind || f->gov || !f->x_ok || f->am >= f->N || nw != f->nz || nw < 64) return;
    for (int c = 0; c < f->nch; c++) if (f->cmode[c]) return;      // (both chains in every chunk)
    if (f->un < 256) return;
    double ca, cb;                                                 // (each chain's C/N by M2M4 over the unit's summed pairs - the study's whole-unit figure; the
    {                                                              // estimator's block figure reads a weak chain 1 - 1.5 dB high: p13 w, set A)
        const double n = f->un, ma = 0.25 * (double)f->ua / n, mb = 0.25 * (double)f->ub / n, sa = sqrt(fmax(2 * ma * ma - (double)f->ua4 / n, 0)), sb = sqrt(fmax(2 * mb * mb - (double)f->ub4 / n, 0));
        ca = sa / fmax(ma - sa, 0.02 * ma); cb = sb / fmax(mb - sb, 0.02 * mb);
    }
    const double lo = fmin(ca, cb), hi = fmax(ca, cb);
    if (hi < 1.585 * lo) return;
    const int W = ca < cb ? 0 : 1, m = f->am, n0 = m + W + 2, n1 = 2 * f->N - m - 1;   // (worse samples n0, n0 + 2, .. below n1: both neighbours in the alternation)
    const int T = (n1 - n0 + 1) / 2;
    if (T < 16) return;
    const double vw = 0.5 / fmax(lo, 1e-3), vb = 0.5 / fmax(hi, 1e-3); const int32_t wq = (int32_t)lrint(32767.0 * vw / (vw + 0.5 * vb + 0.02));
    int16_t *A = f->A; const int16_t *dq = f->dq;
    int t = 0;
#if defined(AAF_NEON)
    if (f->neon_ok) {
        const int16x8_t one = vdupq_n_s16(1), kmax = vdupq_n_s16(PF_KMAX); const uint8x16x2_t rq = vld1q_u8_x2((const uint8_t *)PF_RQ12);
#define PF_CMBK(v) ({ const int16x8_t v_ = (v), q_ = vqdmulhq_n_s16(v_, 263); vandq_s16(q_, vreinterpretq_s16_u16(vandq_u16(vceqq_s16(vmulq_n_s16(q_, 125), v_), vandq_u16(vcgeq_s16(q_, one), vcleq_s16(q_, kmax))))); })
        for (; t + 8 <= T; t += 8) {                             // (the pairs' rates)
            const int n = n0 + 2 * t; const int16x8x2_t a = vld2q_s16(A + n - 1), q = vld2q_s16(dq + n - 1);
            const int16x8_t k0 = PF_CMBK(q.val[0]), k1 = PF_CMBK(q.val[1]);
            const int16x8_t ks = vandq_s16(vaddq_s16(k0, k1), vreinterpretq_s16_u16(vandq_u16(vtstq_s16(k0, k0), vtstq_s16(k1, k1))));
            const int16x8_t R = vreinterpretq_s16_u8(vqtbl2q_u8(rq, vreinterpretq_u8_u16(vmlaq_n_u16(vdupq_n_u16(0x100), vreinterpretq_u16_s16(ks), 0x202))));
            const int32x4_t sl = vaddl_s16(vget_low_s16(a.val[0]), vget_low_s16(a.val[1])), sh = vaddl_high_s16(a.val[0], a.val[1]);
            vst1q_s16(PF_CS + t, vcombine_s16(vqmovn_s32(vrshrq_n_s32(vmulq_s32(sl, vmovl_s16(vget_low_s16(R))), 12)), vqmovn_s32(vrshrq_n_s32(vmulq_s32(sh, vmovl_high_s16(R)), 12))));
            vst1q_s16(PF_CK + t, ks);
        }
    }
#endif
    for (; t < T; t++) {
        const int n = n0 + 2 * t, k0 = pf_cmb_k(dq[n - 1]), k1 = pf_cmb_k(dq[n]), ks = k0 && k1 ? k0 + k1 : 0;
        PF_CS[t] = pf_cmb_s16((((int32_t)A[n - 1] + A[n]) * PF_RQ12[ks] + 2048) >> 12); PF_CK[t] = (int16_t)ks;
    }
    t = 2;
#if defined(AAF_NEON)
    if (f->neon_ok) {
        const int16x8_t one = vdupq_n_s16(1), kmax = vdupq_n_s16(PF_KMAX); const uint8x16x2_t rq = vld1q_u8_x2((const uint8_t *)PF_RQ12);
        const int32x4_t h13 = vdupq_n_s32(8192), m14 = vdupq_n_s32(16383); const int32_t w32 = wq;
        for (; t + 8 <= T - 2; t += 8) {
            const int n = n0 + 2 * t; const int16x8x2_t a = vld2q_s16(A + n - 1), q = vld2q_s16(dq + n - 1);
            const int16x8_t k0 = PF_CMBK(q.val[0]), k1 = PF_CMBK(q.val[1]), ks = vld1q_s16(PF_CK + t);
            const int16x8_t ra = vld1q_s16(PF_CS + t - 2), rb = vld1q_s16(PF_CS + t - 1), rc = vld1q_s16(PF_CS + t + 1), re = vld1q_s16(PF_CS + t + 2);
            const int16x8_t med = vhaddq_s16(vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re)));
            const uint16x8_t okn = vandq_u16(vandq_u16(vtstq_s16(vld1q_s16(PF_CK + t - 2), vld1q_s16(PF_CK + t - 2)), vtstq_s16(vld1q_s16(PF_CK + t - 1), vld1q_s16(PF_CK + t - 1))),
                                             vandq_u16(vtstq_s16(vld1q_s16(PF_CK + t + 1), vld1q_s16(PF_CK + t + 1)), vtstq_s16(vld1q_s16(PF_CK + t + 2), vld1q_s16(PF_CK + t + 2))));
            const uint16x8_t ok = vtstq_s16(ks, ks);
            const int16x8_t R = vreinterpretq_s16_u8(vqtbl2q_u8(rq, vreinterpretq_u8_u16(vmlaq_n_u16(vdupq_n_u16(0x100), vreinterpretq_u16_s16(ks), 0x202))));
            int16x8_t o0, o1;
            {
#define PF_CMBH(H, LO) ({ \
                const int32x4_t a0 = LO(a.val[0]), a1 = LO(a.val[1]), S = vaddq_s32(a0, a1), pr = vmulq_s32(LO(med), LO(ks)); \
                const int32x4_t e = vsubq_s32(S, pr), e2 = vsubq_s32(vandq_s32(vaddq_s32(e, h13), m14), h13); \
                const int32x4_t dl = vandq_s32(vsubq_s32(e2, e), vreinterpretq_s32_u32(LO##U(okn))); \
                const int32x4_t b0 = vaddq_s32(a0, dl), Dn = vrshrq_n_s32(vmulq_s32(vsubq_s32(vmulq_s32(LO(k0), a1), vmulq_s32(LO(k1), b0)), LO(R)), 12); \
                const int32x4_t cr = vrshrq_n_s32(vmulq_n_s32(Dn, w32), 15); \
                H##0 = vqmovn_s32(vaddq_s32(b0, cr)); H##1 = vqmovn_s32(vsubq_s32(a1, cr)); })
                int16x4_t l0, l1, h0, h1;
#define PF_LO(v) vmovl_s16(vget_low_s16(v))
#define PF_HI(v) vmovl_high_s16(v)
#define PF_LOU(v) vreinterpretq_u32_s32(vmovl_s16(vreinterpret_s16_u16(vget_low_u16(v))))
#define PF_HIU(v) vreinterpretq_u32_s32(vmovl_high_s16(vreinterpretq_s16_u16(v)))
                PF_CMBH(l, PF_LO); PF_CMBH(h, PF_HI);
#undef PF_LO
#undef PF_HI
#undef PF_LOU
#undef PF_HIU
#undef PF_CMBH
                o0 = vbslq_s16(ok, vcombine_s16(l0, h0), a.val[0]); o1 = vbslq_s16(ok, vcombine_s16(l1, h1), a.val[1]);
            }
            int16x8x2_t o; o.val[0] = o0; o.val[1] = o1; vst2q_s16(A + n - 1, o);
        }
#undef PF_CMBK
    }
#endif
    for (; t < T - 2; t++) {
        const int n = n0 + 2 * t, ks = PF_CK[t]; if (!ks) continue;
        const int k0 = pf_cmb_k(dq[n - 1]), k1 = pf_cmb_k(dq[n]);
        int32_t a0 = A[n - 1]; const int32_t a1 = A[n];
        if (PF_CK[t - 2] && PF_CK[t - 1] && PF_CK[t + 1] && PF_CK[t + 2]) {
            const int32_t S = a0 + a1, e = S - (int32_t)cr_med4(PF_CS[t - 2], PF_CS[t - 1], PF_CS[t + 1], PF_CS[t + 2]) * ks;
            a0 += (((e + 8192) & 16383) - 8192) - e;
        }
        const int32_t Dn = ((k0 * a1 - k1 * a0) * PF_RQ12[ks] + 2048) >> 12, cr = (Dn * wq + 16384) >> 15;
        A[n - 1] = pf_cmb_s16(a0 + cr); A[n] = pf_cmb_s16(a1 - cr);
    }
    d->st.pf_comb_units++; f->cmbq = wq;
}
// (the default rate) the native samples' rates through a lowpass, 13 taps, flat to 5 MHz (0.96 .. 1.0), 0.06 from 7.5
// (remez, 128ths). Steps of one native sample - most at 20 M reads a second - pass the FM noise up to 11.2 MHz, which
// the 10 M reads of one chain alone (2 .. 3 native samples a step, spread evenly) never had: one antenna on both
// channels gave the sync tip's video SNR 31.6 dB, its 10 M reads alone 39.4 (synthetic, C/N 30); with it 37.7.
// p12/rec_lo2250 37.3 -> 40.5, rec_afcon 39.0 -> 42.6, the burst's gain kept (0.71). The unit's first and last 6
// left as they are. C and NEON the same integers.
static const int16_t PF_LP13[13] = {-3, 4, 6, -9, -7, 39, 68, 39, -7, -9, 6, 4, -3};
#define PF_LPT (pf_work_p->lpt)
static void pf_lowpass_c(int16_t *x, int m) {                   // (each tap's pair summed in 16 bits, as the vector does - the rates are far inside)
    memcpy(PF_LPT, x, sizeof(int16_t) * (size_t)m);
    for (int i = 6; i < m - 6; i++) {
        int32_t a = 64 + PF_LP13[6] * PF_LPT[i];
        for (int t = 0; t < 6; t++) a += PF_LP13[t] * (int16_t)(PF_LPT[i - 6 + t] + PF_LPT[i + 6 - t]);
        x[i] = (int16_t)(a >> 7);
    }
}
#if defined(AAF_NEON)
static void pf_lowpass_neon(const int16_t *T, int16_t *x, int m) {   // (T: the samples, T[-8 ..] readable - pf_fill writes them to PF_LPT + 8; x: the output, its ends T's)
    memcpy(x, T, sizeof(int16_t) * 6); if (m > 6) memcpy(x + m - 6, T + m - 6, sizeof(int16_t) * 6);
    int i = 6;
#ifndef PF_NO_EXT
    // (two blocks of 8 a pass, the 13 taps' samples by EXT from 4 loads: 24 unaligned loads a pass before - 21 % of the
    // fill's time on the A55, 8702a7e. T[i - 8 .. i + 23] read, those outside [0, m) not used)
    for (; i + 16 <= m - 6; i += 16) {
        const int16x8_t w0 = vld1q_s16(T + i - 8), w1 = vld1q_s16(T + i), w2 = vld1q_s16(T + i + 8), w3 = vld1q_s16(T + i + 16);
        for (int h = 0; h < 2; h++) {
            const int16x8_t L = h ? w1 : w0, C = h ? w2 : w1, R = h ? w3 : w2;
            int16x8_t p[6];
            p[0] = vaddq_s16(vextq_s16(L, C, 2), vextq_s16(C, R, 6)); p[1] = vaddq_s16(vextq_s16(L, C, 3), vextq_s16(C, R, 5));
            p[2] = vaddq_s16(vextq_s16(L, C, 4), vextq_s16(C, R, 4)); p[3] = vaddq_s16(vextq_s16(L, C, 5), vextq_s16(C, R, 3));
            p[4] = vaddq_s16(vextq_s16(L, C, 6), vextq_s16(C, R, 2)); p[5] = vaddq_s16(vextq_s16(L, C, 7), vextq_s16(C, R, 1));
            const int16x8_t c = C;
            int32x4_t al = vmull_n_s16(vget_low_s16(p[0]), PF_LP13[0]), bl = vmull_n_s16(vget_low_s16(p[1]), PF_LP13[1]);
            int32x4_t ah = vmull_high_n_s16(p[0], PF_LP13[0]), bh = vmull_high_n_s16(p[1], PF_LP13[1]);
            al = vmlal_n_s16(al, vget_low_s16(p[2]), PF_LP13[2]); bl = vmlal_n_s16(bl, vget_low_s16(p[3]), PF_LP13[3]);
            ah = vmlal_high_n_s16(ah, p[2], PF_LP13[2]); bh = vmlal_high_n_s16(bh, p[3], PF_LP13[3]);
            al = vmlal_n_s16(al, vget_low_s16(p[4]), PF_LP13[4]); bl = vmlal_n_s16(bl, vget_low_s16(p[5]), PF_LP13[5]);
            ah = vmlal_high_n_s16(ah, p[4], PF_LP13[4]); bh = vmlal_high_n_s16(bh, p[5], PF_LP13[5]);
            al = vmlal_n_s16(al, vget_low_s16(c), PF_LP13[6]); ah = vmlal_high_n_s16(ah, c, PF_LP13[6]);
            const int32x4_t r = vdupq_n_s32(64), lo = vaddq_s32(vaddq_s32(al, bl), r), hi = vaddq_s32(vaddq_s32(ah, bh), r);
            vst1q_s16(x + i + 8 * h, vcombine_s16(vmovn_s32(vshrq_n_s32(lo, 7)), vmovn_s32(vshrq_n_s32(hi, 7))));
        }
    }
#endif
    for (; i + 8 <= m - 6; i += 8) {                             // (the pairs in 16 bits, two chains of products: the A55's multiply-add waits less)
        int16x8_t p[6]; for (int t = 0; t < 6; t++) p[t] = vaddq_s16(vld1q_s16(T + i - 6 + t), vld1q_s16(T + i + 6 - t));
        const int16x8_t c = vld1q_s16(T + i);
        int32x4_t al = vmull_n_s16(vget_low_s16(p[0]), PF_LP13[0]), bl = vmull_n_s16(vget_low_s16(p[1]), PF_LP13[1]);
        int32x4_t ah = vmull_high_n_s16(p[0], PF_LP13[0]), bh = vmull_high_n_s16(p[1], PF_LP13[1]);
        al = vmlal_n_s16(al, vget_low_s16(p[2]), PF_LP13[2]); bl = vmlal_n_s16(bl, vget_low_s16(p[3]), PF_LP13[3]);
        ah = vmlal_high_n_s16(ah, p[2], PF_LP13[2]); bh = vmlal_high_n_s16(bh, p[3], PF_LP13[3]);
        al = vmlal_n_s16(al, vget_low_s16(p[4]), PF_LP13[4]); bl = vmlal_n_s16(bl, vget_low_s16(p[5]), PF_LP13[5]);
        ah = vmlal_high_n_s16(ah, p[4], PF_LP13[4]); bh = vmlal_high_n_s16(bh, p[5], PF_LP13[5]);
        al = vmlal_n_s16(al, vget_low_s16(c), PF_LP13[6]); ah = vmlal_high_n_s16(ah, c, PF_LP13[6]);
        const int32x4_t r = vdupq_n_s32(64), lo = vaddq_s32(vaddq_s32(al, bl), r), hi = vaddq_s32(vaddq_s32(ah, bh), r);
        vst1q_s16(x + i, vcombine_s16(vmovn_s32(vshrq_n_s32(lo, 7)), vmovn_s32(vshrq_n_s32(hi, 7))));
    }
    for (; i < m - 6; i++) {
        int32_t a = 64 + PF_LP13[6] * T[i];
        for (int t = 0; t < 6; t++) a += PF_LP13[t] * (int16_t)(T[i - 6 + t] + T[i + 6 - t]);
        x[i] = (int16_t)(a >> 7);
    }
}
#endif
// (A, DQ: the levels and lengths read - the second stage's are its packet's, no copy; the lengths written are f's. With the
// lowpass (NEON) the samples go to PF_LPT first and the filter writes PF_FA - no copy between: PF_FA as before)
// (A step of up to PF_FKMAX native samples is spread evenly over them - a hole, the straight line, as pf_slots draws it.
// Before, one over PF_KMAX (5) failed the fill: serially the unit's slots were made from its reads instead, but the
// pipeline's second stage has no reads, so it started the slots' count afresh and the tracker lost its lock - one-chain
// units with the USB window's wait 6 - 7 native samples long: 3 - 4 a 15 000 units on the bench's dual records decoded
// offline through the pipeline (0 serially), each a torn field and the colour's loop started again - colour streaks as in
// the live dual picture, whose log counted about 2 slot restarts a second (fuselive1; the same cause there inferred, not
// measured). fusion-colour, 2026-12-17)
#define PF_FKMAX 32
// (the fill's samples taken: their places t0 + 125 j, every step 125 bins - pf_fill's, or the second stage's for a
// unit filled before it, aaf_set_pair_mid)
static void pf_fill_set(pf_t *f, const int16_t *FA, int m, int64_t t0) {
    f->fa = FA; f->ti = f->tib; f->sov = 1; f->pos0 = t0; f->lv_lo = 0; f->lv_n = m; f->lv_k = 125; f->lv_b = 0;
    { int i = 0;
#if defined(AAF_NEON)
      const int16x8_t c = vdupq_n_s16(125); for (; i + 8 <= m; i += 8) vst1q_s16(f->dq + i, c);
#endif
      for (; i < m; i++) f->dq[i] = 125; }
}
static int pf_fill_m(const pf_t *f, int nw, const int16_t *DQ) {   // (the native samples pf_fill makes, or -1: it does not take the unit - nothing written)
    int m = 1;
    if (f->bq_n == nw - 1 && f->bqbn >= 0 && f->bq_bad) {   // (the others from the list: valid lengths, their samples)
        for (int k = 0; k < f->bqbn; k++) { const int dt = DQ[f->bqb[k]]; if (dt % 125 || dt < 125 || dt > 125 * PF_FKMAX) return -1; m += dt / 125 - 1; }
    }
    if (f->bq_n == nw - 1 && (!f->bq_bad || f->bqbn >= 0)) {
        int j = 0; m += nw - 1;
#if defined(AAF_NEON)
        if (f->neon_ok) { uint16x8_t c = vdupq_n_u16(0); const int16x8_t c250 = vdupq_n_s16(250); for (; j + 8 <= nw - 1; j += 8) c = vsubq_u16(c, vceqq_s16(vld1q_s16(DQ + j), c250)); m += (int)vaddvq_u16(c); }
#endif
        for (; j < nw - 1; j++) m += DQ[j] == 250;
    }
#if defined(AAF_NEON) && !defined(PF_NO_NEON_K3)
    else if (f->bq_n == nw - 1 && f->bqb3n >= 0 && f->neon_ok) {   // (one chain: 125 / 250 / 375 counted, the others from pf_bq_find3's list - the same m, the same checks)
        for (int k = 0; k < f->bqb3n; k++) { const int dt = DQ[f->bqb3[k]]; if (dt % 125 || dt < 125 || dt > 125 * PF_FKMAX) return -1; m += dt / 125 - 1; }
        int j = 0; m += nw - 1; uint16x8_t c = vdupq_n_u16(0); const int16x8_t c250 = vdupq_n_s16(250), c375 = vdupq_n_s16(375);
        for (; j + 8 <= nw - 1; j += 8) { const int16x8_t v = vld1q_s16(DQ + j); c = vsubq_u16(vsubq_u16(c, vceqq_s16(v, c250)), vaddq_u16(vceqq_s16(v, c375), vceqq_s16(v, c375))); }
        m += (int)vaddvq_u16(c);
        for (; j < nw - 1; j++) m += DQ[j] == 250 ? 1 : DQ[j] == 375 ? 2 : 0;
    }
#endif
    else for (int j = 0; j < nw - 1; j++) { const int dt = DQ[j]; if (dt % 125 || dt < 125 || dt > 125 * PF_FKMAX) return -1; m += dt / 125; }
    if (m > PF_W) return -1;
    return m;
}
// (FA: where the samples go - PF_FA, this thread's, or the unit's packet for the second stage)
static int pf_fill(pf_t *f, int nw, const int16_t *A, const int16_t *DQ, int16_t *FA) {
    const int m = pf_fill_m(f, nw, DQ); if (m < 0) return -1;
    const int64_t t0 = f->ti[0]; int o = 0, j = 0;
#if defined(AAF_NEON)
    const int lpn = f->lp && m > 13 && f->neon_ok;               // (the NEON lowpass: the samples into PF_LPT + 8, its input)
    int16_t *const FO = lpn ? PF_LPT + 8 : FA;
#else
    int16_t *const FO = FA;
#endif
#define PF_FILL1(j) do { const int k = DQ[j] / 125, a = A[j]; \
        if (k == 1) FO[o++] = (int16_t)a; \
        else if (k == 2 && (j) > 0 && (j) < nw - 2 && DQ[(j) - 1] == 125 && DQ[(j) + 1] == 125) { const int a1 = pf_fill_a1(a, A[(j) - 1], A[(j) + 1]); FO[o++] = (int16_t)a1; FO[o++] = (int16_t)(a - a1); } \
        else for (int i = 0; i < k; i++) FO[o++] = (int16_t)((a * (i + 1)) / k - (a * i) / k); } while (0)
#if defined(AAF_NEON) && !defined(PF_NO_NEON_FILL)
    if (f->neon_ok && f->bq_n == nw - 1 && (!f->bq_bad || f->bqbn >= 0) && nw > 24) {
        if (!pf_ft_ok) pf_ft_make();
        PF_FILL1(0);
        for (j = 1; j + 8 < nw - 2; j += 8) {
            if (!f->bq_bad || pf_blk_ok(f, j)) o += pf_fill8_neon(A, DQ, j, FO + o);
            else for (int jj = j; jj < j + 8; jj++) PF_FILL1(jj);
        }
    }
#if !defined(PF_NO_NEON_K3)
    else if (f->neon_ok && f->bq_n == nw - 1 && f->bqbn < 0 && f->bqb3n >= 0 && nw > 24) {   // (one chain: pf_fill8_k3_neon)
        if (!pf_ft3_ok) pf_ft3_make();
        PF_FILL1(0);
        for (j = 1; j + 8 < nw - 2; j += 8) {
            if (!f->bq_bad3 || pf_blk_ok3(f, j)) o += pf_fill8_k3_neon(A, DQ, j, FO + o);
            else for (int jj = j; jj < j + 8; jj++) PF_FILL1(jj);
        }
    }
#endif
#endif
    for (; j < nw - 1; j++) PF_FILL1(j);
#undef PF_FILL1
    // (the native samples' levels stay in PF_FA (fa: pf_slots' own), their starts t0 + 125 j by lv - nothing written out
    // but the lengths)
    if (f->lp && m > 13) {                                        // (the m - 1 written: PF_FA[m - 1], the last sample's end, never is - it held what it held)
#if defined(AAF_NEON)
        if (lpn) pf_lowpass_neon(PF_LPT + 8, FA, m - 1); else
#endif
        pf_lowpass_c(FA, m - 1);
    }
    pf_fill_set(f, FA, m, t0);
    return m;
}
PF_NI static void pf_track(aaf_t *d, pf_t *f, int nw) {
    const int T1 = f->T1c, phi = f->phi; int64_t off = 0; int tf = 0, sd = 0, js = 0; int64_t S = 0;
#define PF_NAT(i) (f->ti[i] = 125 * ((f->sp[i] + phi) / 125) - phi)
    for (int j = 0; j < nw - 1; j++) {
        for (; tf < nw && tf <= j + 3; tf++) { f->sp[tf] += off; PF_NAT(tf); }
        for (; sd < nw - 1 && sd <= j + 2; sd++) pf_step1(f, T1, sd);
        if (j < 2 || j + 2 >= nw - 1) continue;
        const int dt = f->dq[j];
        if (!pf_ok(dt)) { S = 0; js = j; continue; }
        const int ref = cr_med4(f->r0[j - 2], f->r0[j - 1], f->r0[j + 1], f->r0[j + 2]);
        const int q = (int)(f->sp[j] - f->ti[j]), D = (int)(f->sp[j + 1] - f->sp[j]), q1 = q + 28, k1 = (q1 + D) / 125 - q1 / 125, kc = dt / 125;
        int x = 0;
        if (k1 != kc && k1 >= 1 && k1 <= PF_KMAX) { const int y = (int16_t)(f->P[j] - f->P[j + 1]); x = pf_kerr(y, kc, T1, ref) - pf_kerr(y, k1, T1, ref); }
        S += x - PF_SLIP_NU;
        if (S <= 0) { S = 0; js = j; }
        else if (S > PF_SLIP_H) {
            for (int i = js + 1; i < tf; i++) { f->sp[i] += 28; PF_NAT(i); }
            off += 28;
            for (int k = js; k < sd; k++) pf_step1(f, T1, k);
            S = 0; f->slips++; j = js;
        }
    }
    for (; tf < nw; tf++) { f->sp[tf] += off; PF_NAT(tf); }
    for (; sd < nw - 1; sd++) pf_step1(f, T1, sd);
#undef PF_NAT
    d->st.pf_slips = f->slips;
}
#if defined(AAF_NEON)
// pf_unwrap's turn for 8 steps of dt bins each (all neighbours inside): cr_med4 by min / max and a halving add,
// pf_sc's Q16 scale as dt = 125 + (SC - 65536) / 65536 parts (exact: v 65536 / 65536 = v), the turn mod 2^14
static void pf_unwrap8_neon(pf_t *f, int j, int dt, int n8) {   // (n8 x 8 steps from j; two blocks side by side; the neighbours' rates from 3 loads by vext)
    const int q = (dt + 62) / 125; const int16_t sm = (int16_t)(PF_SC[dt] - 65536 * q), qq = (int16_t)q;   // (dt 126 .. 375: q 1 .. 3, |sm| < 2^15)
    // ((med sm + 2^15) >> 16 is vqrdmulh's (2 med sm/2 + 2^15) >> 16 when sm is even - one instruction for five;
    // q = 1: med itself. The 140-bin grid: sm = 7864.)
    if (!(sm & 1) && q == 1) {
        const int16_t sh = (int16_t)(sm / 2); const int16x8_t h = vdupq_n_s16(8192), m14 = vdupq_n_s16(16383);
        const int16_t *r = f->r0 + j; int16_t *A = f->A + j; int k = 0;
#define PF_UW8E(ra, rb, rc, re, a0, out) do { \
        const int16x8_t lo_ = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi_ = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re)); \
        const int16x8_t med_ = vhaddq_s16(lo_, hi_); \
        const int16x8_t pred_ = vaddq_s16(med_, vqrdmulhq_n_s16(med_, sh)); \
        out = vaddq_s16(pred_, vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a0, pred_), h), m14), h)); } while (0)
        for (; k + 2 <= n8; k += 2, r += 16, A += 16) {
            const int16x8_t w0 = vld1q_s16(r - 8), w1 = vld1q_s16(r), w2 = vld1q_s16(r + 8), w3 = vld1q_s16(r + 16);
            const int16x8_t a0 = vld1q_s16(A), b0 = vld1q_s16(A + 8); int16x8_t o0, o1;
            const int16x8_t ra = vextq_s16(w0, w1, 6), rb = vextq_s16(w0, w1, 7), rc = vextq_s16(w1, w2, 1), re = vextq_s16(w1, w2, 2);
            const int16x8_t sa = vextq_s16(w1, w2, 6), sb = vextq_s16(w1, w2, 7), sc = vextq_s16(w2, w3, 1), se = vextq_s16(w2, w3, 2);
            PF_UW8E(ra, rb, rc, re, a0, o0); PF_UW8E(sa, sb, sc, se, b0, o1);
            vst1q_s16(A, o0); vst1q_s16(A + 8, o1);
        }
        for (; k < n8; k++, r += 8, A += 8) {
            const int16x8_t ra = vld1q_s16(r - 2), rb = vld1q_s16(r - 1), rc = vld1q_s16(r + 1), re = vld1q_s16(r + 2); int16x8_t o;
            PF_UW8E(ra, rb, rc, re, vld1q_s16(A), o); vst1q_s16(A, o);
        }
#undef PF_UW8E
        return;
    }
    const int16x8_t h = vdupq_n_s16(8192), m14 = vdupq_n_s16(16383);
    const int16_t *r = f->r0 + j; int16_t *A = f->A + j; int k = 0;
#define PF_UW8(ra, rb, rc, re, a0, out) do { \
        const int16x8_t lo_ = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi_ = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re)); \
        const int16x8_t med_ = vhaddq_s16(lo_, hi_); \
        const int16x8_t pred_ = vaddq_s16(vmulq_n_s16(med_, qq), vcombine_s16(vrshrn_n_s32(vmull_n_s16(vget_low_s16(med_), sm), 16), vrshrn_n_s32(vmull_high_n_s16(med_, sm), 16))); \
        out = vaddq_s16(pred_, vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a0, pred_), h), m14), h)); } while (0)
    for (; k + 2 <= n8; k += 2, r += 16, A += 16) {
        const int16x8_t w0 = vld1q_s16(r - 8), w1 = vld1q_s16(r), w2 = vld1q_s16(r + 8), w3 = vld1q_s16(r + 16);   // (r - 8 .. r + 23: r - 2 .. r + 17 used)
        const int16x8_t a0 = vld1q_s16(A), b0 = vld1q_s16(A + 8); int16x8_t o0, o1;
        const int16x8_t ra = vextq_s16(w0, w1, 6), rb = vextq_s16(w0, w1, 7), rc = vextq_s16(w1, w2, 1), re = vextq_s16(w1, w2, 2);
        const int16x8_t sa = vextq_s16(w1, w2, 6), sb = vextq_s16(w1, w2, 7), sc = vextq_s16(w2, w3, 1), se = vextq_s16(w2, w3, 2);
        PF_UW8(ra, rb, rc, re, a0, o0); PF_UW8(sa, sb, sc, se, b0, o1);
        vst1q_s16(A, o0); vst1q_s16(A + 8, o1);
    }
    for (; k < n8; k++, r += 8, A += 8) {
        const int16x8_t ra = vld1q_s16(r - 2), rb = vld1q_s16(r - 1), rc = vld1q_s16(r + 1), re = vld1q_s16(r + 2); int16x8_t o;
        PF_UW8(ra, rb, rc, re, vld1q_s16(A), o); vst1q_s16(A, o);
    }
#undef PF_UW8
}
#endif
#if defined(AAF_NEON)
// (the default rate) the turns of 8 steps of 125 / 250 bins (pf_unwrap's: pred = med at 125, 2 med at 250 - pf_sc
// exact there; int16 lanes wrap as the reference's int16 store does)
static void pf_unwrap8_beat_neon(pf_t *f, int j, int n8) {
    const int16x8_t h = vdupq_n_s16(8192), m14 = vdupq_n_s16(16383), d2 = vdupq_n_s16(250);
    int k = 0;
#ifndef PF_NO_EXT
    // (two blocks a pass, the neighbours' rates by EXT from 4 loads - as pf_unwrap8_neon: 16 unaligned loads of r0 a pass
    // before, the A55 waited on them, 8702a7e. r0[j - 8 .. j + 23] read; j - 8 .. j - 3 and j + 18 .. are not used)
#define PF_UWB(ra, rb, rc, re, jj) do { \
        const int16x8_t lo_ = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi_ = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re)); \
        const int16x8_t med_ = vhaddq_s16(lo_, hi_); \
        const int16x8_t pred_ = vaddq_s16(med_, vandq_s16(med_, vreinterpretq_s16_u16(vceqq_s16(vld1q_s16(f->dq + (jj)), d2)))); \
        const int16x8_t a0_ = vld1q_s16(f->A + (jj)); \
        vst1q_s16(f->A + (jj), vaddq_s16(pred_, vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a0_, pred_), h), m14), h))); } while (0)
    for (; k + 2 <= n8; k += 2, j += 16) {
        const int16_t *r = f->r0 + j;
        const int16x8_t w0 = vld1q_s16(r - 8), w1 = vld1q_s16(r), w2 = vld1q_s16(r + 8), w3 = vld1q_s16(r + 16);
        PF_UWB(vextq_s16(w0, w1, 6), vextq_s16(w0, w1, 7), vextq_s16(w1, w2, 1), vextq_s16(w1, w2, 2), j);
        PF_UWB(vextq_s16(w1, w2, 6), vextq_s16(w1, w2, 7), vextq_s16(w2, w3, 1), vextq_s16(w2, w3, 2), j + 8);
    }
#undef PF_UWB
#endif
    for (; k < n8; k++, j += 8) {
        const int16x8_t ra = vld1q_s16(f->r0 + j - 2), rb = vld1q_s16(f->r0 + j - 1), rc = vld1q_s16(f->r0 + j + 1), re = vld1q_s16(f->r0 + j + 2);
        const int16x8_t lo = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re));
        const int16x8_t med = vhaddq_s16(lo, hi);
        const int16x8_t pred = vaddq_s16(med, vandq_s16(med, vreinterpretq_s16_u16(vceqq_s16(vld1q_s16(f->dq + j), d2))));
        const int16x8_t a0 = vld1q_s16(f->A + j);
        vst1q_s16(f->A + j, vaddq_s16(pred, vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a0, pred), h), m14), h)));
    }
}
// (one chain) the same for steps of 125, 250 or 375 bins: pred = k med (pf_sc's PF_SC[375] is 3 x 65536 - exact), in
// int16 lanes as above; two blocks a pass, the neighbours by EXT
static void pf_unwrap8_k3_neon(pf_t *f, int j, int n8) {
    const int16x8_t h = vdupq_n_s16(8192), m14 = vdupq_n_s16(16383), d2 = vdupq_n_s16(250), d3 = vdupq_n_s16(375);
#define PF_UWK(ra, rb, rc, re, jj) do { \
        const int16x8_t lo_ = vmaxq_s16(vminq_s16(ra, rb), vminq_s16(rc, re)), hi_ = vminq_s16(vmaxq_s16(ra, rb), vmaxq_s16(rc, re)); \
        const int16x8_t med_ = vhaddq_s16(lo_, hi_), dq_ = vld1q_s16(f->dq + (jj)); \
        const uint16x8_t t3_ = vceqq_s16(dq_, d3), t23_ = vorrq_u16(vceqq_s16(dq_, d2), t3_); \
        const int16x8_t pred_ = vaddq_s16(vaddq_s16(med_, vandq_s16(med_, vreinterpretq_s16_u16(t23_))), vandq_s16(med_, vreinterpretq_s16_u16(t3_))); \
        const int16x8_t a0_ = vld1q_s16(f->A + (jj)); \
        vst1q_s16(f->A + (jj), vaddq_s16(pred_, vsubq_s16(vandq_s16(vaddq_s16(vsubq_s16(a0_, pred_), h), m14), h))); } while (0)
    int k = 0;
    for (; k + 2 <= n8; k += 2, j += 16) {
        const int16_t *r = f->r0 + j;
        const int16x8_t w0 = vld1q_s16(r - 8), w1 = vld1q_s16(r), w2 = vld1q_s16(r + 8), w3 = vld1q_s16(r + 16);
        PF_UWK(vextq_s16(w0, w1, 6), vextq_s16(w0, w1, 7), vextq_s16(w1, w2, 1), vextq_s16(w1, w2, 2), j);
        PF_UWK(vextq_s16(w1, w2, 6), vextq_s16(w1, w2, 7), vextq_s16(w2, w3, 1), vextq_s16(w2, w3, 2), j + 8);
    }
    for (; k < n8; k++, j += 8) PF_UWK(vld1q_s16(f->r0 + j - 2), vld1q_s16(f->r0 + j - 1), vld1q_s16(f->r0 + j + 1), vld1q_s16(f->r0 + j + 2), j);
#undef PF_UWK
}
#endif
PF_NI static void pf_unwrap_v(pf_t *f, int nw, int j0, int j1) {
#if defined(AAF_NEON)
    if (f->neon_ok && f->lock) {                                // (the steps of the uniform grid 8 at a time, the rest one by one)
        int j = j0;
#define PF_UW1(k) do { const int dt_ = f->dq[k]; if (pf_ok(dt_)) { const int a_ = (k) >= 2 ? (k) - 2 : 0, b_ = (k) >= 1 ? (k) - 1 : 0, c_ = (k) + 1 < nw - 1 ? (k) + 1 : (k), e_ = (k) + 2 < nw - 1 ? (k) + 2 : c_; \
            const int pred_ = pf_sc(cr_med4(f->r0[a_], f->r0[b_], f->r0[c_], f->r0[e_]), dt_), a0_ = f->A[k]; f->A[k] = (int16_t)(pred_ + (((a0_ - pred_) + 8192) & 16383) - 8192); } } while (0)
        while (j < j1) {                                         // (runs of one length: NEON where the neighbours are inside the steps, 8 at a time, the last 8 overlapping)
            const int dt = f->dq[j], e = f->uni ? j1 : pf_runend_k(f, j, j1);
            const int a = j > 2 ? j : 2, b = e < nw - 3 ? e : nw - 3;
            if (PF_DT_NEON(dt) && b - a >= 8) {
                for (int k = j; k < a; k++) PF_UW1(k);
                const int n8 = (b - a) / 8;
                pf_unwrap8_neon(f, a, dt, n8); if ((b - a) & 7) pf_unwrap8_neon(f, b - 8, dt, 1);
                f->vunw += (uint64_t)(b - a);
                for (int k = b; k < e; k++) PF_UW1(k);
            } else for (int k = j; k < e; k++) PF_UW1(k);
            j = e;
        }
#undef PF_UW1
        return;
    }
    if (f->neon_ok && f->beat) {                                 // (the default rate: 8 at a time where the neighbours are inside and every step 125 / 250)
        int j = j0;
        if (f->bq_n == nw - 1 && !f->bq_bad) {                   // (every step 125 / 250: the first two alone, then 8 at a time without a test)
            for (; j < 2 && j < j1; j++) {
                const int dt = f->dq[j];
                if (pf_ok(dt)) {
                    const int a = j >= 2 ? j - 2 : 0, b = j >= 1 ? j - 1 : 0, c = j + 1 < nw - 1 ? j + 1 : j, e = j + 2 < nw - 1 ? j + 2 : c;
                    const int pred = pf_sc(cr_med4(f->r0[a], f->r0[b], f->r0[c], f->r0[e]), dt), a0 = f->A[j];
                    f->A[j] = (int16_t)(pred + (((a0 - pred) + 8192) & 16383) - 8192);
                }
            }
            int n8 = 0; while (j + 8 * (n8 + 1) <= j1 && j + 8 * (n8 + 1) + 2 <= nw - 1) n8++;
            if (n8) { pf_unwrap8_beat_neon(f, j, n8); f->vunw += 8 * (uint64_t)n8; j += 8 * n8; }
        }
        const int lst = f->bq_n == nw - 1 && f->bqbn >= 0; int kb = 0;   // (the odd steps' list: the runs between them at once - the same blocks as one by one)
        if (f->bq_n == nw - 1 && f->bqbn < 0 && f->bqb3n >= 0) {   // (one chain: 125 / 250 / 375 bins, the others in pf_bq_find3's list)
            for (; j < j1; ) {
                while (kb < f->bqb3n && f->bqb3[kb] < j) kb++;
                const int bad = kb < f->bqb3n ? f->bqb3[kb] : INT32_MAX; int n8 = 0;
                if (j >= 2) while (j + 8 * (n8 + 1) <= j1 && j + 8 * (n8 + 1) + 2 <= nw - 1 && j + 8 * n8 + 7 < bad) n8++;
                if (n8) { pf_unwrap8_k3_neon(f, j, n8); f->vunw += 8 * (uint64_t)n8; j += 8 * n8; continue; }
                const int dt = f->dq[j];
                if (pf_ok(dt)) {
                    const int a = j >= 2 ? j - 2 : 0, b = j >= 1 ? j - 1 : 0, c = j + 1 < nw - 1 ? j + 1 : j, e = j + 2 < nw - 1 ? j + 2 : c;
                    const int pred = pf_sc(cr_med4(f->r0[a], f->r0[b], f->r0[c], f->r0[e]), dt), a0 = f->A[j];
                    f->A[j] = (int16_t)(pred + (((a0 - pred) + 8192) & 16383) - 8192);
                }
                j++;
            }
            return;
        }
        for (; j < j1; ) {
            if (lst) {
                while (kb < f->bqbn && f->bqb[kb] < j) kb++;
                const int bad = kb < f->bqbn ? f->bqb[kb] : INT32_MAX; int n8 = 0;
                if (j >= 2) while (j + 8 * (n8 + 1) <= j1 && j + 8 * (n8 + 1) + 2 <= nw - 1 && j + 8 * n8 + 7 < bad) n8++;
                if (n8) { pf_unwrap8_beat_neon(f, j, n8); f->vunw += 8 * (uint64_t)n8; j += 8 * n8; continue; }
            } else if (j >= 2 && j + 8 <= j1 && j + 8 + 2 <= nw - 1 && pf_dq_beat8(f->dq, j)) { pf_unwrap8_beat_neon(f, j, 1); f->vunw += 8; j += 8; continue; }
            const int dt = f->dq[j];
            if (pf_ok(dt)) {
                const int a = j >= 2 ? j - 2 : 0, b = j >= 1 ? j - 1 : 0, c = j + 1 < nw - 1 ? j + 1 : j, e = j + 2 < nw - 1 ? j + 2 : c;
                const int pred = pf_sc(cr_med4(f->r0[a], f->r0[b], f->r0[c], f->r0[e]), dt), a0 = f->A[j];
                f->A[j] = (int16_t)(pred + (((a0 - pred) + 8192) & 16383) - 8192);
            }
            j++;
        }
        return;
    }
#endif
    for (int j = j0; j < j1; j++) {
        const int dt = f->dq[j];
        if (!pf_ok(dt)) continue;
        const int a = j >= 2 ? j - 2 : 0, b = j >= 1 ? j - 1 : 0, c = j + 1 < nw - 1 ? j + 1 : j, e = j + 2 < nw - 1 ? j + 2 : c;
        const int pred = pf_sc(cr_med4(f->r0[a], f->r0[b], f->r0[c], f->r0[e]), dt), a0 = f->A[j];
        f->A[j] = (int16_t)(pred + (((a0 - pred) + 8192) & 16383) - 8192);
    }
}
// (one chain read alone - A every 100 ns, steps of two and three native samples: a step's raw rate lies in a window of
// +-0.5 turn over its length, +-3.7 MHz for three native samples, and the signal spans some 11 MHz. A sync's overshoot
// runs past the window for a step or three; their raw rates all wrapped, the median of the four around a step (two of
// them wrapped) can take the wrong turn: a click at the sync's edge, the edge read 2.3 - 3.4 slots late in one line of
// 27 of a one-chain decode (p26 kdual m1 / m2, 2026-12-17; the fused stream's steps of one native sample have +-11.2
// MHz). So after the unwrap: a run of one to three steps of two native samples or more whose rates jump from the step
// before by more than 0.6 of a turn's rate and come back by as much after it, a turn the other way making both sides
// meet within 0.4 of one, takes that turn. In integers after either unwrap (C, NEON): the same. AAF_PFUWS=0: off)
static inline int pf_rfin(const pf_t *f, int k) { return (int)(((int64_t)f->A[k] * PF_RQ[f->dq[k]] + 16384) >> 15); }
// (step j's exact test and, where it holds, the run's turn; returns the step to go on after)
static inline int pf_uwf1(pf_t *f, int nw, int j, int j1) {
    const int dt = f->dq[j];
    if (dt < 250 || !pf_ok(dt) || !pf_ok(f->dq[j - 1])) return j;
    const int T = 16384 * 125 / dt, r1 = pf_rfin(f, j - 1), d = pf_rfin(f, j) - r1;
    if (5 * (d < 0 ? -d : d) <= 3 * T) return j;
    const int s = d > 0 ? -1 : 1, e0 = d + s * T;
    if (5 * (e0 < 0 ? -e0 : e0) >= 2 * T) return j;               // (the turn back must meet the step before)
    for (int m = 1; m <= 3 && j + m < j1 && j + m < nw - 1; m++) {
        const int k = j + m - 1, dk = f->dq[k];
        if (dk < 250 || !pf_ok(dk) || !pf_ok(f->dq[j + m])) break;
        const int Tk = 16384 * 125 / dk, e = pf_rfin(f, j + m) - (pf_rfin(f, k) + s * Tk);
        if (5 * (e < 0 ? -e : e) < 2 * Tk) {                        // (the step after the run meets the run turned back)
            int okr = 1; for (int i = j; i <= k; i++) { const int v = f->A[i] + s * 16384; okr &= v >= -32768 && v <= 32767; }
            if (okr) { for (int i = j; i <= k; i++) f->A[i] = (int16_t)(f->A[i] + s * 16384); return k; }
            break;
        }
    }
    return j;
}
static void pf_unwrap_fix(pf_t *f, int nw, int j0, int j1) {
    static int on = -1; if (on < 0) on = getenv("AAF_PFUWS") ? atoi(getenv("AAF_PFUWS")) : 1;
    if (!on) return;
    const int je = j1 - 1 < nw - 2 ? j1 - 1 : nw - 2; int j = j0 > 1 ? j0 : 1;
    // (only where steps of three native samples come: one chain read alone, in all or some of the unit's blocks - 16 such
    // steps in the unit at least, and eight steps at a time only those with one among them (one chain: one in four). The
    // fused stream's steps of two lie between steps of one, whose windows hold the overshoot: the median is right there)
    {   int n3 = 0, i = j;
#if defined(AAF_NEON)
        if (f->neon_ok) { uint16x8_t c8 = vdupq_n_u16(0); const int16x8_t L3 = vdupq_n_s16(375); for (; i + 8 <= je; i += 8) c8 = vsubq_u16(c8, vcgeq_s16(vld1q_s16(f->dq + i), L3)); n3 = vaddvq_u16(c8); }
#endif
        for (; i < je; i++) n3 += f->dq[i] >= 375;
        if (n3 < 16) return;
    }
    while (j < je) {
        const int e = j + 8 <= je ? j + 8 : je; int go;
#if defined(AAF_NEON)
        if (f->neon_ok && e == j + 8) {
            // (the eight: one of three native samples among them, and a looser test first - |A_j dt_j-1 - A_j-1 dt_j| 11 >
            // 98304 dt_j-1, a jump of 6 / 11 of a turn's rate, exact, where pf_uwf1 asks 0.6 of one on rates rounded to a
            // unit - on a step of two native samples or more: the exact test where one of them passes, the same steps
            // turned as one by one)
            const int16x8_t a = vld1q_s16(f->A + j), ap = vld1q_s16(f->A + j - 1), t = vld1q_s16(f->dq + j), tp = vld1q_s16(f->dq + j - 1);
            go = vmaxvq_u16(vcgeq_s16(t, vdupq_n_s16(375))) != 0;
            if (go) {
                const int32x4_t K = vdupq_n_s32(98304);
                const int32x4_t xl = vsubq_s32(vmull_s16(vget_low_s16(a), vget_low_s16(tp)), vmull_s16(vget_low_s16(ap), vget_low_s16(t)));
                const int32x4_t xh = vsubq_s32(vmull_high_s16(a, tp), vmull_high_s16(ap, t));
                const uint32x4_t cl = vcgtq_s32(vmulq_n_s32(vabsq_s32(xl), 11), vmulq_s32(K, vmovl_s16(vget_low_s16(tp))));
                const uint32x4_t ch = vcgtq_s32(vmulq_n_s32(vabsq_s32(xh), 11), vmulq_s32(K, vmovl_high_s16(tp)));
                go = vmaxvq_u16(vandq_u16(vcombine_u16(vmovn_u32(cl), vmovn_u32(ch)), vcgeq_s16(t, vdupq_n_s16(250)))) != 0;
            }
        } else
#endif
        { go = 0; for (int i = j; i < e; i++) go |= f->dq[i] >= 375; }
        if (!go) { j = e; continue; }
        for (; j < e; j++) j = pf_uwf1(f, nw, j, j1);
    }
}
PF_NI static void pf_unwrap(pf_t *f, int nw, int j0, int j1) { pf_unwrap_v(f, nw, j0, j1); if (f->beat) pf_unwrap_fix(f, nw, j0, j1); }
// Boundary weights for a step of dd bins between steps of dp and dn, per bin x of the step: the phase at x bins past
// the sample, from the 4 samples around (aaf.c gi_weights, on places in native samples of 22.4 MS/s: exact for a
// constant frequency, least squares over the band with the colour subcarrier weighted; set 0: the straight line),
// written as weights on the three steps (before, this one, after): e = w0 A_before + w1 A + w2 A_after, Q14. Made
// when first needed (a grid has a few: alternating one, simultaneous G = 36 four), kept.
// A table's bins cost the A55 some 20 us each (gi_weights: 5.6 us on the PC): a new one (a step length the grid
// rarely has: a read left out, 420 bins) is made PF_WBUD bins a unit at most, the straight line in its place until it
// is whole (live 2026-12-15: a frame of 48 ms at the start, several made at once, ~200 frames dropped). aaf_pair_prepare
// makes the usual ones whole beforehand.
#define PF_WBUD 4
static void pf_wbins(int16_t *T, int set, int dp, int dd, int dn, int x0, int x1) {
    static const double FSC[3] = {0, 3.579545, 4.43361875};
    for (int x = x0; x < x1; x++) {
        double w[3];
        if (!set) { w[0] = 0; w[1] = (double)x / dd; w[2] = 0; }
        else {
            const double pos[4] = {-dp / 125.0, 0, dd / 125.0, (dd + dn) / 125.0}; double c[4];
            gi_weights(pos, 4, x / 125.0, FSC[set], 0.01, c);
            w[0] = -c[0]; w[1] = c[2] + c[3]; w[2] = c[3];
        }
        for (int k = 0; k < 3; k++) { const long q = lrint(w[k] * 16384.0); T[3 * x + k] = (int16_t)(q > 32767 ? 32767 : q < -32768 ? -32768 : q); }
    }
}
static const int16_t *pf_wget(pf_t *f, int set, int dp, int dd, int dn) {
    int i = f->lwc;
    if (i < f->nwc && f->wc[i].set == set && f->wc[i].dp == dp && f->wc[i].d == dd && f->wc[i].dn == dn) return f->wc[i].t;
    const unsigned h = ((unsigned)dp * 31u + (unsigned)dd * 7u + (unsigned)dn + 97u * (unsigned)set) & 255u;   // (wh: the table's index + 1 by a hash, else a search)
    i = f->wh[h] - 1;
    if (i >= 0 && i < f->nwc && f->wc[i].set == set && f->wc[i].dp == dp && f->wc[i].d == dd && f->wc[i].dn == dn) { f->lwc = i; return f->wc[i].t; }
    for (i = 0; i < f->nwc; i++) if (f->wc[i].set == set && f->wc[i].dp == dp && f->wc[i].d == dd && f->wc[i].dn == dn) { f->lwc = i; f->wh[h] = (int8_t)(i + 1); return f->wc[i].t; }
    if (f->nwc == (int)(sizeof f->wc / sizeof f->wc[0]) || dd <= 0) return NULL;
    if (f->wp.t && !(f->wp.set == set && f->wp.dp == dp && f->wp.d == dd && f->wp.dn == dn)) {
        if (f->wu - f->wp.last < 64u) return NULL;               // (another one being made: this one after it, when it comes again)
        free(f->wp.t); f->wp.t = NULL;                           // (that one not asked for in 64 units: this one instead)
    }
    if (!f->wp.t) {
        f->wp.t = malloc(sizeof(int16_t) * 3 * (size_t)dd); if (!f->wp.t) return NULL;
        f->wp.set = set; f->wp.dp = dp; f->wp.d = dd; f->wp.dn = dn; f->wp.n = 0;
    }
    f->wp.last = f->wu;
    const int m = !set ? dd - f->wp.n : (dd - f->wp.n < f->wbud ? dd - f->wp.n : f->wbud);   // (the straight line's: no cost)
    if (m > 0) { pf_wbins(f->wp.t, set, dp, dd, dn, f->wp.n, f->wp.n + m); f->wp.n += m; if (set) { if (f->wbud == PF_WBUD) f->nwu++; f->wbud -= m; f->nwb += (uint64_t)m; } }
    if (f->wp.n < dd) return NULL;
    int16_t *T = f->wp.t; f->wp.t = NULL;
    i = f->nwc++; f->wc[i].set = set; f->wc[i].dp = dp; f->wc[i].d = dd; f->wc[i].dn = dn; f->wc[i].t = T; f->lwc = i; f->wh[h] = (int8_t)(i + 1);
    return T;
}
// the boundaries whose four samples have their steps final (A up to j + 1 <= jmax); each closes a slot
#if defined(AAF_NEON)
// 20 slots at once on the uniform grid of 140-bin steps (the target: 20 cycles a read, 24 a slot - 5 boundaries in
// every 6 steps): 4 groups of 5 boundaries in the lanes, the first at sample jn, x0 bins into its step. The same
// arithmetic as pf_slots' (e: the 3 weights of the boundary's place on the steps around it, int32 exact while the
// weights' sum of sizes stays under 65536 - checked; the slot: e less the boundary before's, and the steps between
// them). The A's for the 4 groups by a 4 x 8 transpose. Returns the last boundary's sample, or -1 (not taken).
// dt 140 (both chains: 6 samples a group of 5 slots) or 280 (one chain, the other left out: 3 samples). On a uniform
// run the next 20 slots' first boundary is 3360 bins on (24 steps of 140, 12 of 280) at the same place in its step:
// one pattern (dk: the boundaries' samples less jn, in the code as constants - 5 patterns per length by x0) and one
// set of weights for the run, the batches one after another (pf_sb_run), e4: the last boundary's e of the batch before.
typedef struct { int16x4_t w[5]; } pf_sbw_t;
static inline __attribute__((always_inline)) int32x4_t pf_sb_e(int16x4_t a, int16x4_t b, int16x4_t c, int16x4_t w) {
    return vrshrq_n_s32(vmlal_lane_s16(vmlal_lane_s16(vmull_lane_s16(a, w, 0), b, w, 1), c, w, 2), 14);
}
static inline __attribute__((always_inline)) void pf_sb_run(const int16_t *A, int jn, int nbat, const pf_sbw_t *W, int32x4_t *e4p, int16_t *out,
                                                             const int s, const int d1, const int d2, const int d3, const int d4, const int d5) {
    const int d0 = d5 - s; int32x4_t e4 = *e4p;
    const int16x4_t w0 = W->w[0], w1 = W->w[1], w2 = W->w[2], w3 = W->w[3], w4 = W->w[4];
    for (int q = 0; q < nbat; q++, jn += 4 * s, out += 20) {
        const int16x8_t r0 = vld1q_s16(A + jn - 2), r1 = vld1q_s16(A + jn - 2 + s), r2 = vld1q_s16(A + jn - 2 + 2 * s), r3 = vld1q_s16(A + jn - 2 + 3 * s);
        const int16x8x2_t t01 = vtrnq_s16(r0, r1), t23 = vtrnq_s16(r2, r3);
        const int32x4x2_t u0 = vtrnq_s32(vreinterpretq_s32_s16(t01.val[0]), vreinterpretq_s32_s16(t23.val[0]));
        const int32x4x2_t u1 = vtrnq_s32(vreinterpretq_s32_s16(t01.val[1]), vreinterpretq_s32_s16(t23.val[1]));
        int16x4_t col[9];                                        // (col[c + 2], lane g: A[jn + s g + c], c = -2 .. 6)
        col[0] = vget_low_s16(vreinterpretq_s16_s32(u0.val[0])); col[4] = vget_high_s16(vreinterpretq_s16_s32(u0.val[0]));
        col[2] = vget_low_s16(vreinterpretq_s16_s32(u0.val[1])); col[6] = vget_high_s16(vreinterpretq_s16_s32(u0.val[1]));
        col[1] = vget_low_s16(vreinterpretq_s16_s32(u1.val[0])); col[5] = vget_high_s16(vreinterpretq_s16_s32(u1.val[0]));
        col[3] = vget_low_s16(vreinterpretq_s16_s32(u1.val[1])); col[7] = vget_high_s16(vreinterpretq_s16_s32(u1.val[1]));
        col[8] = s == 6 && d5 == 5 ? vext_s16(col[2], vdup_n_s16(A[jn + 24]), 1) : col[7];
#define PF_S(da, db) ((db) - (da) == 2 ? vaddl_s16(col[(da) + 2], col[(da) + 3]) : (db) - (da) == 1 ? vmovl_s16(col[(da) + 2]) : vdupq_n_s32(0))
        const int32x4_t e0 = pf_sb_e(col[d1 + 1], col[d1 + 2], col[d1 + 3], w0), e1 = pf_sb_e(col[d2 + 1], col[d2 + 2], col[d2 + 3], w1);
        const int32x4_t e2 = pf_sb_e(col[d3 + 1], col[d3 + 2], col[d3 + 3], w2), e3 = pf_sb_e(col[d4 + 1], col[d4 + 2], col[d4 + 3], w3);
        const int32x4_t e5 = pf_sb_e(col[d5 + 1], col[d5 + 2], col[d5 + 3], w4);
        const int32x4_t ep = vextq_s32(vdupq_laneq_s32(e4, 3), e5, 3);
        int16x4_t v[5];
        v[0] = vmovn_s32(vaddq_s32(vsubq_s32(e0, ep), PF_S(d0, d1)));
        v[1] = vmovn_s32(vaddq_s32(vsubq_s32(e1, e0), PF_S(d1, d2)));
        v[2] = vmovn_s32(vaddq_s32(vsubq_s32(e2, e1), PF_S(d2, d3)));
        v[3] = vmovn_s32(vaddq_s32(vsubq_s32(e3, e2), PF_S(d3, d4)));
        v[4] = vmovn_s32(vaddq_s32(vsubq_s32(e5, e3), PF_S(d4, d5)));
#undef PF_S
#define PF_ST(g) do { vst1_lane_s16(out + 5 * g + 0, v[0], g); vst1_lane_s16(out + 5 * g + 1, v[1], g); vst1_lane_s16(out + 5 * g + 2, v[2], g); vst1_lane_s16(out + 5 * g + 3, v[3], g); vst1_lane_s16(out + 5 * g + 4, v[4], g); } while (0)
        PF_ST(0); PF_ST(1); PF_ST(2); PF_ST(3);
#undef PF_ST
        e4 = e5;
    }
    *e4p = e4;
}
// nbat batches from jn (x0 bins into its step of dt); the weights' sizes checked (int32 exact). The last boundary's
// sample back, or -1 (none done)
static int pf_slots_batches(pf_t *f, const int16_t *A, const int16_t *T, int jn, int x0, int nbat, int32_t *eb, int16_t *out, int dt) {
    const int s = dt == 140 ? 6 : 3, pi = x0 + (s == 3 ? 140 : 0);
    if (f->spat[pi].T != T) {                                    // (the pattern from this place: made once)
        int xk[5]; f->spat[pi].T = T; f->spat[pi].ok = 1;
        for (int k = 0; k < 5; k++) { const int X = x0 + 168 * k; f->spat[pi].dk[k + 1] = (int8_t)(X / dt); xk[k] = X - dt * (X / dt); }
        f->spat[pi].dk[0] = (int8_t)(f->spat[pi].dk[5] - s);
        for (int k = 0; k < 5; k++) { int sa = 0; for (int i = 0; i < 3; i++) { f->spat[pi].w[k][i] = T[3 * xk[k] + i]; sa += T[3 * xk[k] + i] < 0 ? -T[3 * xk[k] + i] : T[3 * xk[k] + i]; } if (sa > 65535) f->spat[pi].ok = 0; }
    }
    if (!f->spat[pi].ok || nbat < 1) return -1;
    pf_sbw_t W; for (int k = 0; k < 5; k++) { const int16_t t4[4] = {f->spat[pi].w[k][0], f->spat[pi].w[k][1], f->spat[pi].w[k][2], 0}; W.w[k] = vld1_s16(t4); }
    int32x4_t e4 = vdupq_n_s32(*eb);
    const int8_t *dk = f->spat[pi].dk;
    if (s == 6) switch (x0 / 28) {                               // (dk 1..5 by x0: (x0 + 168 k) / 140)
        case 0: pf_sb_run(A, jn, nbat, &W, &e4, out, 6, 0, 1, 2, 3, 4); break;
        case 1: pf_sb_run(A, jn, nbat, &W, &e4, out, 6, 0, 1, 2, 3, 5); break;
        case 2: pf_sb_run(A, jn, nbat, &W, &e4, out, 6, 0, 1, 2, 4, 5); break;
        case 3: pf_sb_run(A, jn, nbat, &W, &e4, out, 6, 0, 1, 3, 4, 5); break;
        default: pf_sb_run(A, jn, nbat, &W, &e4, out, 6, 0, 2, 3, 4, 5); break;
    } else switch (x0 / 56) {                                    // ((x0 + 168 k) / 280)
        case 0: pf_sb_run(A, jn, nbat, &W, &e4, out, 3, 0, 0, 1, 1, 2); break;
        case 1: pf_sb_run(A, jn, nbat, &W, &e4, out, 3, 0, 0, 1, 2, 2); break;
        case 2: pf_sb_run(A, jn, nbat, &W, &e4, out, 3, 0, 1, 1, 2, 2); break;
        case 3: pf_sb_run(A, jn, nbat, &W, &e4, out, 3, 0, 1, 1, 2, 3); break;
        default: pf_sb_run(A, jn, nbat, &W, &e4, out, 3, 0, 1, 2, 2, 3); break;
    }
    *eb = vgetq_lane_s32(e4, 3);
    return jn + 4 * s * (nbat - 1) + 3 * s + dk[5];
}
// (the default rate, pf_fill's samples: every step 125 bins) 4 slots at a time. A boundary every 168 bins: 1 native
// sample and 43 bins on, so its place x in its step and the samples around it follow from the first's x alone (125 of
// them). Per x: the 4 boundaries' samples (j + dj), their weights (pf_wget's table at their x), the steps summed
// between each and the one before (one or two: the one before the first 43 bins back - x < 43: two samples); the A's
// from a 16-sample window from j - 2 by byte tables. pf_slots' arithmetic (int32: the weights' sum of sizes under
// 65536 - checked, else not taken).
static void pf_s125_make(pf_t *f, const int16_t *T) {
    f->t125 = T; f->t125_ok = 1;
    for (int x = 0; x < 125; x++) {
        int xs = x, dj = 0, jp = x < 43 ? -2 : -1;               // (the boundary before: its sample)
        for (int k = 0; k < 4; k++) {
            int sa = 0; for (int i = 0; i < 3; i++) { f->s125[x].w[i][k] = T[3 * xs + i]; sa += T[3 * xs + i] < 0 ? -T[3 * xs + i] : T[3 * xs + i]; }
            if (sa > 65535) f->t125_ok = 0;
            const int c0 = 2 * (dj - 1 + 2), c1 = 2 * (dj + 2), c2 = 2 * (dj + 1 + 2), a0 = 2 * (jp + 2), n = dj - jp;
            f->s125[x].i01[2 * k] = (uint8_t)c0; f->s125[x].i01[2 * k + 1] = (uint8_t)(c0 + 1);
            f->s125[x].i01[8 + 2 * k] = (uint8_t)c1; f->s125[x].i01[8 + 2 * k + 1] = (uint8_t)(c1 + 1);
            f->s125[x].i2a[2 * k] = (uint8_t)c2; f->s125[x].i2a[2 * k + 1] = (uint8_t)(c2 + 1);
            f->s125[x].i2a[8 + 2 * k] = (uint8_t)a0; f->s125[x].i2a[8 + 2 * k + 1] = (uint8_t)(a0 + 1);
            f->s125[x].ib[2 * k] = n == 2 ? (uint8_t)(a0 + 2) : 255; f->s125[x].ib[2 * k + 1] = n == 2 ? (uint8_t)(a0 + 3) : 255;
            jp = dj; xs += 43; dj += 1; if (xs >= 125) { xs -= 125; dj++; }
        }
        f->s125[x].dj4 = (int8_t)dj; f->s125[x].nx = (uint8_t)xs;
    }
}
// boundaries 4 at a time from sample j, x bins into its step, while their samples are final (j + 6 <= jmax) and the
// slots have room; returns the boundaries done (a multiple of 4); j, x, eb on past them, *jl the last one's sample
static int pf_s125_run(pf_t *f, const int16_t *A, int *jp, int *xp, int32_t *eb, int16_t *out, int room, int jmax, int *jl) {
    // (the next 4 boundaries' place by arithmetic, not from the table: 4 x 168 = 5 x 125 + 47 bins on - x + 47 mod 125,
    // the sample 5 or 6 on (pf_s125_make's nx, dj4) - so the table's loads wait on nothing; two groups of 4 a pass)
    int j = *jp, x = *xp, n = 0, last = -1; int32x4_t e4 = vdupq_n_s32(*eb);
#define PF_S4(J, X, E) do { const uint8x16x2_t tb_ = vld1q_u8_x2((const uint8_t *)(A + (J) - 2)); \
        const int16x8_t c01_ = vreinterpretq_s16_u8(vqtbl2q_u8(tb_, vld1q_u8(f->s125[X].i01))); \
        const int16x8_t c2a_ = vreinterpretq_s16_u8(vqtbl2q_u8(tb_, vld1q_u8(f->s125[X].i2a))); \
        const int16x4_t sb_ = vreinterpret_s16_u8(vqtbl2_u8(tb_, vld1_u8(f->s125[X].ib))); \
        E = vrshrq_n_s32(vmlal_s16(vmlal_s16(vmull_s16(vget_low_s16(c01_), vld1_s16(f->s125[X].w[0])), vget_high_s16(c01_), vld1_s16(f->s125[X].w[1])), vget_low_s16(c2a_), vld1_s16(f->s125[X].w[2])), 14); \
        E##s = vaddl_s16(vget_high_s16(c2a_), sb_); } while (0)
    while (n + 8 <= room) {
        const int w1 = x + 47 >= 125, x1 = w1 ? x - 78 : x + 47, j1 = j + 5 + w1, w2 = x1 + 47 >= 125, x2 = w2 ? x1 - 78 : x1 + 47, j2 = j1 + 5 + w2;
        if (j1 + 6 > jmax) break;
        int32x4_t ea, eas, eb2, eb2s;
        PF_S4(j, x, ea); PF_S4(j1, x1, eb2);
        const int32x4_t va = vaddq_s32(vsubq_s32(ea, vextq_s32(vdupq_laneq_s32(e4, 3), ea, 3)), eas);
        const int32x4_t vb = vaddq_s32(vsubq_s32(eb2, vextq_s32(vdupq_laneq_s32(ea, 3), eb2, 3)), eb2s);
        vst1q_s16(out + n, vcombine_s16(vmovn_s32(va), vmovn_s32(vb)));
        e4 = eb2; n += 8;
        last = j1 + 5 + w2 - 1 - (x2 < 43); j = j2; x = x2;
    }
    while (n + 4 <= room && j + 6 <= jmax) {
        int32x4_t e, es; PF_S4(j, x, e);
        const int32x4_t v = vaddq_s32(vsubq_s32(e, vextq_s32(vdupq_laneq_s32(e4, 3), e, 3)), es);
        vst1_s16(out + n, vmovn_s32(v));
        e4 = e; n += 4;
        const int w = x + 47 >= 125, nx = w ? x - 78 : x + 47;
        last = j + 5 + w - 1 - (nx < 43); j += 5 + w; x = nx;
    }
#undef PF_S4
    *eb = vgetq_lane_s32(e4, 3); *jp = j; *xp = x; *jl = last;
    return n;
}
static inline int pf_dqeq(const int16_t *dq, int j, int dt, int n) {   // (dq[j .. j + n - 1] all dt; n 16 or 32)
    const int16x8_t c = vdupq_n_s16((int16_t)dt);
    uint16x8_t m = vandq_u16(vceqq_s16(vld1q_s16(dq + j), c), vceqq_s16(vld1q_s16(dq + j + 8), c));
    if (n > 16) m = vandq_u16(m, vandq_u16(vceqq_s16(vld1q_s16(dq + j + 16), c), vceqq_s16(vld1q_s16(dq + j + 24), c)));
    return vminvq_u16(m) != 0;
}
#endif
PF_NI static void pf_slots(aaf_t *d, pf_t *f, int nw, int jmax) {
    const int16_t *A = f->u125 && f->fa ? f->fa : f->A, *dq = f->dq; int16_t *out = f->sl; const int set = d->iset;
    int64_t nb = f->nb, b = 168 * nb; int j = f->jb, jb = f->jb, nsl = f->nsl, ok = f->e_ok; int32_t eb = f->eb;
    const int cap = (int)(sizeof f->sl / sizeof f->sl[0]);
    int lw[3] = {-1, -1, -1}; const int16_t *lT = NULL; int skip = 0;
    // (the uniform grids' weights asked for whichever way the slots are made: a table made a few bins a unit is whole at
    // the same unit for the NEON kernels and the C reference)
    const int16_t *Tq = f->lock ? pf_wget(f, set, 140, 140, 140) : NULL, *Tq2 = Tq ? pf_wget(f, set, 280, 280, 280) : NULL;
    const int16_t *T5 = f->u125 ? pf_wget(f, set, 125, 125, 125) : NULL;
    (void)Tq2; (void)T5;
#if defined(AAF_NEON)
    const int16_t *Tu = f->neon_ok ? Tq : NULL;                  // (the uniform grids' weights: 20 slots at once)
    const int16_t *Tu2 = Tu ? Tq2 : NULL;
    int crs = 0, cre = 0, crt = 0;                               // (pf_runend_c's cache)
#endif
    for (; nsl < cap; b += 168, nb++) {
        if (j + 1 < nw) j += PF_TI(f, j + 1) <= b;                     // (a sample a boundary at most, but for steps under a slot)
        while (j + 1 < nw && PF_TI(f, j + 1) <= b) j++;
        if (j + 1 > jmax) break;
        if (j < 1) { skip++; continue; }
#if defined(AAF_NEON)
        if (T5 && f->neon_ok && ok && j >= 2 && nsl + 4 <= cap) {   // (pf_fill's samples: 4 slots at a time)
            const int x0 = (int)(b - PF_TI(f, j));
            if (f->t125 != T5) pf_s125_make(f, T5);
            if (f->t125_ok && x0 >= 0 && x0 < 125 && jb == j - (x0 < 43 ? 2 : 1)) {
                int jj = j, xx = x0, jl; const int n = pf_s125_run(f, A, &jj, &xx, &eb, out + nsl, cap - nsl, jmax, &jl);
                if (n) { nsl += n; f->lastv = out[nsl - 1]; j = jb = jl; b += 168 * (int64_t)(n - 1); nb += n - 1; d->st.pf_vslots += (uint64_t)n; continue; }
            }
        }
        if (Tu && ok && nsl + 20 <= cap && j >= 3 && j + 27 <= nw) {
            const int dt = dq[j], x0 = (int)(b - PF_TI(f, j));
            const int dm = dt == 140 ? (x0 < 28 ? -2 : -1) : (x0 < 168 ? -1 : 0);
            if ((dt == 140 || dt == 280) && x0 >= 0 && x0 < dt && jb == j + dm && dq[j - 1] == dt &&   // (the cheap tests first; then the run's length)
                (dt == 140 ? j + 24 <= jmax && (f->uni || pf_runend_c(f, j - 1, nw - 1, &crs, &cre, &crt) >= j + 25) : Tu2 && j + 14 <= jmax && pf_runend_c(f, j - 1, nw - 1, &crs, &cre, &crt) >= j + 14)) {   // (the run to its end once, then from the cache: the same answer, j + 27 <= nw)   // (the run: every batch's steps the same and inside)
                const int s4 = dt == 140 ? 24 : 12; int nbat = 1;
                const int rend = (dt == 140 && f->uni) ? nw - 1 : pf_runend_c(f, j - 1, nw - 1, &crs, &cre, &crt);   // (batch q needs dq[jq - 1 .. jq + 24] (140) / [.. jq + 13] (280) in the run)
                while (nsl + 20 * (nbat + 1) <= cap && j + s4 * nbat + 27 <= nw && j + s4 * nbat + (dt == 140 ? 24 : 14) <= jmax && j + s4 * nbat + (dt == 140 ? 25 : 14) <= rend) nbat++;
                const int jl = pf_slots_batches(f, A, dt == 140 ? Tu : Tu2, j, x0, nbat, &eb, out + nsl, dt);
                if (jl >= 0) { nsl += 20 * nbat; f->lastv = out[nsl - 1]; j = jb = jl; b += 168 * (20 * (int64_t)nbat - 1); nb += 20 * (int64_t)nbat - 1; d->st.pf_vslots += 20 * (uint64_t)nbat; continue; }
            }
        }
#endif
        const int dp = dq[j - 1], dd = dq[j], dn = dq[j + 1], x = (int)(b - PF_TI(f, j));
        int32_t e; const int16_t *T = NULL;
        // (x outside the step: the two steps carried keep their lengths when the grid's phase moves a bin - the straight line there)
        if (pf_ok(dp) && pf_ok(dd) && pf_ok(dn) && (unsigned)x < (unsigned)dd) {   // (the weights of the boundary before kept: the same steps around it, mostly)
            if (dp == lw[0] && dd == lw[1] && dn == lw[2]) T = lT; else { T = pf_wget(f, set, dp, dd, dn); lw[0] = dp; lw[1] = dd; lw[2] = dn; lT = T; }
        }
        if (T) {
            const int16_t *w = T + 3 * x;
            e = (int32_t)(((int64_t)w[0] * A[j - 1] + (int64_t)w[1] * A[j] + (int64_t)w[2] * A[j + 1] + 8192) >> 14);
        } else e = dd > 0 ? (int32_t)((int64_t)x * A[j] / dd) : 0;   // (a hole: the straight line)
        if (ok) { int32_t v = e - eb + (A[jb] & -(j > jb)); for (int i = jb + 1; i < j; i++) v += A[i]; out[nsl++] = (int16_t)v; f->lastv = (int16_t)v; }
        eb = e; jb = j; ok = 1;
    }
    d->st.pf_nslots += (uint64_t)(nsl - f->nsl); d->st.pf_slot_skip += (uint64_t)skip;
    f->nb = nb; f->jb = jb; f->nsl = nsl; f->e_ok = ok; f->eb = eb;
}
// 72 slots: a group of 8 "bursts" of 9 slots, as unit_run hands them on (the lanes before it, the line's pixels,
// the colour, the sound, the tracker)
PF_NI static void pf_group(aaf_t *d, const int16_t *sl) {
    int16_t (*F)[8] = d->hrow[d->hcur], (*Fp)[8] = d->hrow[d->hcur ^ 1];
#if defined(AAF_NEON)
    {   // (8 bursts of 9: an 8 x 8 transpose of the first 8 slots of each, the 9th one by one)
        int16x8_t R[8]; for (int m = 0; m < 8; m++) R[m] = vld1q_s16(sl + 9 * m);
        const int16x8x2_t t0 = vtrnq_s16(R[0], R[1]), t1 = vtrnq_s16(R[2], R[3]), t2 = vtrnq_s16(R[4], R[5]), t3 = vtrnq_s16(R[6], R[7]);
        const int32x4x2_t u0 = vtrnq_s32(vreinterpretq_s32_s16(t0.val[0]), vreinterpretq_s32_s16(t1.val[0])), u1 = vtrnq_s32(vreinterpretq_s32_s16(t0.val[1]), vreinterpretq_s32_s16(t1.val[1]));
        const int32x4x2_t u2 = vtrnq_s32(vreinterpretq_s32_s16(t2.val[0]), vreinterpretq_s32_s16(t3.val[0])), u3 = vtrnq_s32(vreinterpretq_s32_s16(t2.val[1]), vreinterpretq_s32_s16(t3.val[1]));
#define PF_C(u, v, hi) vreinterpretq_s16_s64((hi) ? vzip2q_s64(vreinterpretq_s64_s32(u), vreinterpretq_s64_s32(v)) : vzip1q_s64(vreinterpretq_s64_s32(u), vreinterpretq_s64_s32(v)))
        vst1q_s16(F[0], PF_C(u0.val[0], u2.val[0], 0)); vst1q_s16(F[4], PF_C(u0.val[0], u2.val[0], 1));
        vst1q_s16(F[2], PF_C(u0.val[1], u2.val[1], 0)); vst1q_s16(F[6], PF_C(u0.val[1], u2.val[1], 1));
        vst1q_s16(F[1], PF_C(u1.val[0], u3.val[0], 0)); vst1q_s16(F[5], PF_C(u1.val[0], u3.val[0], 1));
        vst1q_s16(F[3], PF_C(u1.val[1], u3.val[1], 0)); vst1q_s16(F[7], PF_C(u1.val[1], u3.val[1], 1));
#undef PF_C
        for (int m = 0; m < 8; m++) F[8][m] = sl[9 * m + 8];
    }
#else
    for (int m = 0; m < 8; m++) for (int r = 0; r < 9; r++) F[r][m] = sl[9 * m + r];
#endif
    int16_t *fo = d->fb + d->fb_n; const int64_t tg = d->fb_n0 + d->fb_n;
    memcpy(fo, sl, 72 * sizeof(int16_t)); d->fb_n += 72;
    const uint32_t aphg = d->aph; const double Sg = d->slip; const uint32_t sphg = d->sph;
    if (d->au_on) au_group(d, (const int16_t (*)[8])F, tg, aphg, 0, 0, 0);
    if (d->fb_n0 + d->fb_n >= d->trk_at) { PM(8); trk_run(d); }
    if (d->ln_on) {
        if (d->ln_emit) { PM(9); luma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, (double)tg + Sg, 0, 1); }
        if (d->ln_cuse) { PM(10); chroma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, tg, Sg, sphg, 0, 0, 0, 1); }
    }
    d->hcur ^= 1;
    PM(7);
}

// ---------------------------------------------------------------- the grid's native phase
// Per step the price of each length (|level - k x the local rate|, the rate the median of 7 single-step rates around
// it taken with the shorter length), and for each phi the sum of the longer length's extra price where phi makes the
// step long. cand: the phases to try (n of them; all 125 at a start). Returns the best.
static int pf_phase_fit(const aaf_t *d, pf_t *f, int j0, int n, const int *cand, int nc, int64_t *cost) {
    (void)d;
    const int klo = (7 * f->G) / 125, kmj = (7 * f->G + 62) / 125, T1 = f->T1c;   // (the shorter length, and the more common one: the rates' reference)
    if (klo < 1 || klo >= PF_KMAX) return cand[0];
    int32_t *const D = pf_work_p->d;
    int16_t r[PF_MAXN];
    for (int i = 0; i < n - 1; i++) {
        const int16_t y = (int16_t)(f->P[j0 + i] - f->P[j0 + i + 1]);
        r[i] = (int16_t)pf_rate(kmj * 4096 + ((int16_t)(uint16_t)(y + kmj * T1 - kmj * 16384) >> 2), kmj);
    }
    for (int i = 0; i < n - 1; i++) {
        int16_t w[7]; for (int t = 0; t < 7; t++) { int q = i - 3 + t; q = q < 0 ? 0 : q > n - 2 ? n - 2 : q; w[t] = r[q]; }
        const int ref = med7(w); const int16_t y = (int16_t)(f->P[j0 + i] - f->P[j0 + i + 1]);
        int c[2];
        for (int h = 0; h < 2; h++) {
            const int k = klo + h, a = k * 4096 + ((int16_t)(uint16_t)(y + k * T1 - k * 16384) >> 2), e = a - k * ref;
            const int dd = ((e + 8192) & 16383) - 8192; c[h] = dd < 0 ? -dd : dd;
        }
        D[i] = c[1] - c[0];
    }
    int best = cand[0]; int64_t bc = INT64_MAX; const int cst = (7 * f->G) % 125;   // (a unit's pairs are 7 G bins apart: the place in the native sample goes on by cst a step)
    for (int ci = 0; ci < nc; ci++) {
        const int ph = cand[ci]; int64_t s = 0; int q = (int)((f->sp[j0] + ph) % 125);
        for (int i = 0; i < n - 1; i++) { if (q + cst >= 125) { s += D[i]; q += cst - 125; } else q += cst; }
        if (cost) cost[ci] = s;
        if (s < bc) { bc = s; best = ph; }
    }
    return best;
}

// ---------------------------------------------------------------- a unit
// the slots made so far, 72 at a time, handed on (the ring of the gaps' fill, the groups)
static void pf_groups(aaf_t *d, pf_t *f) {
    PM(7); fb_room(d, f->nsl + 2 * 72 + 64);
    int done = 0;
    while (f->nsl - done >= 72) {
        if (f->alt == 2) {                                       // (the ring of the gaps' fill: 72 slots in one or two pieces)
            const int at = (int)(f->rn & 8191), m = 8192 - at < 72 ? 8192 - at : 72;
            memcpy(f->ring + at, f->sl + done, sizeof(int16_t) * (size_t)m); if (m < 72) memcpy(f->ring, f->sl + done + m, sizeof(int16_t) * (size_t)(72 - m));
            f->rn += 72;
        }
        if (d->fb_n + 72 > 2 * FB_N + 20000) fb_room(d, 72 + 64);
        pf_group(d, f->sl + done); done += 72;
    }
    if (done) { f->nsl -= done; memmove(f->sl, f->sl + done, sizeof(int16_t) * (size_t)f->nsl); }
}
// ---------------------------------------------------------------- the pipeline (aaf_set_pair_pipeline)
// The default rate's units in two stages: this thread places the reads and makes the steps (pf_unit up to the B
// delay); the second makes the slots and all after them (the gap's fill, the slots' count afresh, the carrier's
// retune, the fill, the slots, pf_groups - the line tracker, luma, chroma, the field callbacks). Between them a ring of
// units: the steps' levels and lengths, the few numbers the fill needs, the envelope's samples, the anchor, the
// carrier's turn the steps were made with. The slots' state lives in the second stage's own pf_t (fb) while piped;
// pf_pipe_sync waits for the ring to empty and hands it back (settings, a restart, another kind of frame).
enum { PF_NPK = 3 };
typedef struct pf_pkt {
    int64_t la_sh;                       // (pf_line_anchor's move of the unit, bins: pf_la_fix)
    int ca_cls;                          // (pf_colour_anchor's class of the unit: pf_ca_unit)
    int32_t cmbq;                        // (pf_comb's weight, Q15: pf_ca_type)
    uint64_t idx; int64_t twin; int nw2, N, lp, uni, bq_n, bq_bad, bqb[8], bqbn, bqb3[8], bqb3n, bq_bad3, T1, nzb, esw, erm; int64_t t0, t1, ua, ub; uint64_t anc_mc; uint32_t anc_m32; int64_t anc_bin; double t_enq;
    int16_t A[PF_W] AL16, dq[PF_W] AL16; int8_t z[4 * PF_MAXN + 64] AL16;
    int bd, bd_meas, bd_gate, bk_gen, sr_lo, sr_hi, bd_ok, bd_q; int32_t sr_b, sr_h, bd_F0; int32_t so[PF_W] AL16; int8_t cb[PF_W + 16] AL16;   // (B's delay on the second stage: so[] where pf_bd_cb reads it - outside sr_lo .. sr_hi)
    // (m > 0: the fill made before this stage, its samples fa - the middle stage's; fbk: the fill does not take the unit - its
    // reads' own places ti, as serially (pf_unit's fallback: the slots on the reads' places, the steps A, dq as they are))
    int m, fbk; double t_rd; int16_t fa[PF_W + 48] AL16; int64_t ti[PF_W];
} pf_pkt_t;
struct pf_mid;
struct pf_pipe {
    struct pf_mid *pm;                   // (the middle stage, aaf_set_pair_mid: NULL none)
    uint32_t h_e2e[1024]; double e2e_sum, e2e_max; uint64_t e2e_n;   // (the units' read -> slots done, 2 us bins: aaf_set_frame_time's - the window's)
    uint32_t h_wb[1024]; double wb_sum, wb_max, we_sum; uint64_t wb_n, we_n;
    float snap_iq[4][2][2]; uint64_t iq_done; int iq_wait;   // (the I / Q balance after unit i's envelope (its first step here): snap_iq[i & 3]; units so far; the first stage waits for it)   // (this stage's time a unit, the window's; the window's read -> slots done)
    pthread_t th; int cpu, threaded, run, started; pthread_mutex_t mu; pthread_cond_t cv_in, cv_out;
    uint64_t head, tail, h0; pf_pkt_t *pk[PF_NPK]; pf_t *fb; int lag, pend, bd2;   // (bd2: B's delay on the second stage - AA_PAIR_BD2=1)
    struct { int lk, T1w; float iq[2][2], rip; pf_lcs_t lc; } snap[4];           // (the second stage's state after unit i: snap[i & 3])
    double lat_sum, lat_max, back_sum, back_max; uint64_t n, waits, spun, slept; uint32_t h_back[1024], h_lat[1024];   // (2 us bins: p99 at the sync)
};
static double pf_now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e6 + (double)t.tv_nsec * 1e-3; }
static inline void pf_relax(void) {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}
// (aaf_set_pair_spin: up to us microseconds on the core, the mutex not held, until *w is no longer v; 1: it moved)
static int pf_spin_ne(const uint64_t *w, uint64_t v, const int *run, int us) {
    if (us <= 0) return 0;
    const double end = pf_now_us() + us;
    for (int i = 1;; i++) {
        if (__atomic_load_n(w, __ATOMIC_ACQUIRE) != v) return 1;
        if (!__atomic_load_n(run, __ATOMIC_RELAXED)) return 0;
        if (!(i & 31) && pf_now_us() > end) return 0;
        pf_relax();
    }
}
// (the slots' state between the two pf_t: the ring of slots handed on, the count, the boundary, the last value, the
// pending fill, the envelope's samples)
static void pf_slotstate(pf_t *to, const pf_t *fr) {
    memcpy(to->ring, fr->ring, sizeof to->ring); to->rn = fr->rn; to->rn0 = fr->rn0; to->nb = fr->nb; to->jb = fr->jb; to->e_ok = fr->e_ok; to->eb = fr->eb;
    memcpy(to->sl, fr->sl, sizeof(int16_t) * (size_t)fr->nsl); to->nsl = fr->nsl; to->lastv = fr->lastv; to->pend_fill = fr->pend_fill;
    memcpy(to->env, fr->env, sizeof to->env); to->nenv = fr->nenv; to->esw = fr->esw; to->erm = fr->erm;
}
static void pf_bkstate(pf_t *to, const pf_t *fr) {               // (B's delay's state: the second stage's while piped with bd2)
    to->bk = fr->bk; to->bk_n = fr->bk_n; to->bk_d = fr->bk_d; to->bk_u = fr->bk_u; to->bk_gen = fr->bk_gen;
}
// (the weight tables - made a few bins a unit - go with the slots: the second stage goes on with the same ones, so
// the same slots come out as serially; swapped back at the sync)
#define PF_SWP(x) do { __typeof__(a->x) t_; memcpy(&t_, &a->x, sizeof t_); memcpy(&a->x, &b->x, sizeof t_); memcpy(&b->x, &t_, sizeof t_); } while (0)
static void pf_wswap(pf_t *a, pf_t *b) { PF_SWP(wc); PF_SWP(nwc); PF_SWP(lwc); PF_SWP(wh); PF_SWP(wp); PF_SWP(wbud); PF_SWP(wu); PF_SWP(nwb); PF_SWP(nwu); PF_SWP(t125); PF_SWP(t125_ok); PF_SWP(s125); }
#undef PF_SWP
// (the USB window's step in the slots - a burst across it takes half its samples from each part, the step's error in
// its phase: 51 % of kind B's burst noise once the gap fills were out, p13 - as a gap fill, no burst from it)
// (the gap fill's slot D back between two slots: a cubic through four (Lagrange, Q14 weights for the fraction t) where
// the slots are there - the subcarrier kept at 0.86 at worst (t = 0.5, 4.43 MHz on 16.7 M slots), where a straight line
// kept 0.67: the gap's colour 3 - 6 % of the bars' saturation low on the mean once its bursts were out, 2026-12-16)
static inline int pf_gv(const pf_t *f, int64_t i) { return i < f->rn ? f->ring[i & 8191] : f->sl[i - f->rn]; }
static inline void pf_cub_w(int32_t wq, int32_t *w) {
    const double t = wq / 65536.0;
    w[0] = (int32_t)lrint(-t * (t - 1) * (t - 2) / 6 * 16384); w[1] = (int32_t)lrint((t + 1) * (t - 1) * (t - 2) / 2 * 16384);
    w[2] = (int32_t)lrint(-(t + 1) * t * (t - 2) / 2 * 16384); w[3] = (int32_t)lrint((t + 1) * t * (t - 1) / 6 * 16384);
}
static inline int16_t pf_fill_at(const pf_t *f, int64_t i0, int64_t at, int32_t wq, const int32_t *w) {
    if (i0 - 1 >= f->rn0 && i0 - 1 >= f->rn - 8000 && i0 + 2 < at) {
        const int32_t a = (w[0] * pf_gv(f, i0 - 1) + w[1] * pf_gv(f, i0) + w[2] * pf_gv(f, i0 + 1) + w[3] * pf_gv(f, i0 + 2) + 8192) >> 14;
        return (int16_t)(a > 32767 ? 32767 : a < -32768 ? -32768 : a);
    }
    const int v0 = pf_gv(f, i0), v1 = pf_gv(f, i0 + 1);
    return (int16_t)(v0 + (int)(((int64_t)(v1 - v0) * wq + 32768) >> 16));
}
// the gap's nf slots: the slot D back (pf_fill_at) where the stream is locked, else the last value held; slot by slot as
// before, NEON 8 at a time where all eight take the cubic (it holds from the first on: i0 and the slot rise together)
// and no hand-on falls among them - the same integers (Q14 weights in 16 bits, the sums in 32, the clamp saturating).
// (336 slots a unit at the default rate, one by one through pf_gv: 28k instructions of the second stage's 180k, 8702a7e)
static void pf_gap_slots(aaf_t *d, pf_t *f, int64_t nf, double D) {
    gr_add(d, d->fb_n0 + d->fb_n + f->nsl, d->fb_n0 + d->fb_n + f->nsl + (nf > 0 ? nf : 0));   // (the picture's side: gap_row)
    const int64_t fD = (int64_t)floor(-D); const int32_t wq = (int32_t)lrint((-D - (double)fD) * 65536.0); int32_t cw[4]; pf_cub_w(wq, cw);
    const int lim = (int)(sizeof f->sl / sizeof f->sl[0]) - 8;
#if defined(AAF_NEON)
    const int vok = !d->ref && cw[0] >= -32768 && cw[0] <= 32767 && cw[1] >= -32768 && cw[1] <= 32767 && cw[2] >= -32768 && cw[2] <= 32767 && cw[3] >= -32768 && cw[3] <= 32767;
#endif
    for (int64_t k = 0; k < nf;) {
        const int64_t at = f->rn + f->nsl;
#if defined(AAF_NEON)
        if (vok && nf - k >= 8 && f->nsl + 8 < lim) {
            if (D <= 0) { vst1q_s16(f->sl + f->nsl, vdupq_n_s16(f->lastv)); f->nsl += 8; k += 8; continue; }
            const int64_t i0 = at + fD;
            if (i0 - 1 >= f->rn0 && i0 - 1 >= f->rn - 8000 && i0 + 9 < at) {   // (the cubic for all eight: slots i0 - 1 .. i0 + 9 of the history)
                int16_t tmp[16]; const int16_t *g;
                if (i0 + 9 < f->rn && ((i0 - 1) & 8191) + 11 <= 8192) g = f->ring + ((i0 - 1) & 8191);
                else if (i0 - 1 >= f->rn) g = f->sl + (i0 - 1 - f->rn);
                else { for (int t = 0; t < 11; t++) tmp[t] = (int16_t)pf_gv(f, i0 - 1 + t); g = tmp; }
                const int16x8_t a0 = vld1q_s16(g), a1 = vld1q_s16(g + 1), a2 = vld1q_s16(g + 2), a3 = vld1q_s16(g + 3);
                int32x4_t lo = vmull_n_s16(vget_low_s16(a0), (int16_t)cw[0]), hi = vmull_high_n_s16(a0, (int16_t)cw[0]);
                lo = vmlal_n_s16(lo, vget_low_s16(a1), (int16_t)cw[1]); hi = vmlal_high_n_s16(hi, a1, (int16_t)cw[1]);
                lo = vmlal_n_s16(lo, vget_low_s16(a2), (int16_t)cw[2]); hi = vmlal_high_n_s16(hi, a2, (int16_t)cw[2]);
                lo = vmlal_n_s16(lo, vget_low_s16(a3), (int16_t)cw[3]); hi = vmlal_high_n_s16(hi, a3, (int16_t)cw[3]);
                const int32x4_t r = vdupq_n_s32(8192);
                vst1q_s16(f->sl + f->nsl, vcombine_s16(vqmovn_s32(vshrq_n_s32(vaddq_s32(lo, r), 14)), vqmovn_s32(vshrq_n_s32(vaddq_s32(hi, r), 14))));
                f->nsl += 8; k += 8; continue;
            }
        }
#endif
        int16_t v = f->lastv;
        if (D > 0) {
            const int64_t i0 = at + fD;
            if (i0 >= f->rn0 && i0 >= f->rn - 8000 && i0 + 1 < at) v = pf_fill_at(f, i0, at, wq, cw);
        }
        f->sl[f->nsl++] = v;
        if (f->nsl >= lim) pf_groups(d, f);   // (a long fill: handed on as it goes)
        k++;
    }
}
static inline void pf_win_gate(aaf_t *d, const pf_t *f, int64_t tw) {
    if (tw < 0) return;
    const int64_t T = tw / 168, lo = T - f->nb + d->fb_n0 + d->fb_n + f->nsl - 2; const int g = d->gf_k++ & 3;
    d->gf_lo[g] = lo; d->gf_hi[g] = lo + 5;
}
// ---------------------------------------------------------------- the unit's place against the line clock
// A unit's reads are placed from the radio's cycle count at its start (t0); the signal fits the rest to the cycle
// (pf_phase_fit2: 17 whole cycles around the units' running mean). The steps are whole native samples, so a place 18
// cycles (126 bins) off fits the levels as well as the right one, and t0 is not that good: on the p26 records
// (2026-12-16, kind B and dual) the units' true starts spread over 13 - 28 cycles in two to four groups, and a quarter
// to two fifths of the units came out one or two native samples (45 - 90 ns) off - each such unit as far sideways in
// the picture, every line of it: line jitter 0.30 - 0.39 px rms on the read pixels against mode 59's 0.11, the sync
// edge 0.4 - 1.2 slot off. On p13 the same happens in runs: the place creeps a native sample or two off over 100 - 300
// units and snaps back. (Mode 59 has none of it: its reads run on without a gap, and a native sample off is a jump
// between two units' reads that its timeline sees and prices.)
// The picture's own line clock tells them apart: a line is 1066.7 slots to parts in 10^5, and a unit's mean sync edge
// is found to 20 - 25 bins rms on a strong signal, against 125 bins a native sample. So, before the steps go on to the
// fill, each line start the tracker's clock (as the steps' other inputs see it: serially d's, piped the state after the
// unit two before) puts inside one part of the unit (before the USB window, after it) has its sync edge measured on the
// unit's steps as the tracker measures it (the time at the sync's level in +-12 slots of it, clsum's rule, in
// integers). From the unit's 2 - 8 edges against the clock (an offset la_c off, learned), k = -2 .. 2 native samples
// off by the likelihood of their mean (its variance learned on the units whose k was clear) and how often each k has
// come for units whose fit took the same whole cycles off the running mean (learned from the posteriors: on p26 the
// units whose fit lies 3 - 8 cycles under the mean are the ones a native sample off). A unit at k != 0 (posterior over
// 0.9, all its edges within 62 bins of k, and units of its fit's cycles that far off a quarter of the time or more) is
// moved back by k native samples: its reads' places and their native samples' starts (the steps' levels and lengths
// stay); the tracker then sees it in place, which keeps its clock clean of the misplaced units' errors. A run of units
// off (more than 6 of the last 8 or so) is the picture's place moving - a step that stays (the synthetic stream's
// I / Q case: a native sample every 130 units) - and the tracker's to follow: none of it moved. Moves only on a strong signal (the envelope's C/N 16 dB or more, the mean's scatter
// under 40 bins rms) with the tracker locked; nothing waits: the clock comes from lines already decoded, the edges are
// the unit's own. A unit moved later can leave the slot boundary its fill starts at before its second native sample:
// the gap's slots go on to it (pf_la_fix, both stages). Measured offline: explore/fusiontiming. AAF_PFLA=0: off.
static inline void pf_lcs_take(const aaf_t *d, pf_lcs_t *s) {
    s->ok = d->locked && d->vlock && !d->fast && d->g > 0;
    s->ls = d->ls; s->L = d->L; s->c = d->foffi - (int)lrintf(d->B); s->g = (int)lrintf(d->g);
    memcpy(s->ck, d->ca_kd, sizeof s->ck);
}
static inline int32_t pf_la_sum(const int16_t *q, int n) { int32_t s = 0; for (int i = 0; i < n; i++) s += q[i]; return s; }   // (the steps' lengths: vectorised)
typedef struct { int j; int64_t t; } pf_lac_t;                   // (a read and its start: ti[0] and the steps' lengths before it)
static inline void pf_la_go(const pf_t *f, pf_lac_t *u, int nw, int64_t w0) {   // (on to the last read starting at w0 or before: 32 at a time, then one by one)
    while (u->j + 33 < nw) { const int32_t a = pf_la_sum(f->dq + u->j, 32); if (u->t + a > w0) break; u->t += a; u->j += 32; }
    while (u->j + 1 < nw && u->t + f->dq[u->j] <= w0) { u->t += f->dq[u->j]; u->j++; }
}
// (one edge: the bins at the sync's level in [T - 12 x 168, T + 12 x 168) - each step's level (its rate a slot), held to
// [0, g] above the porch as clsum does - in integers; 1 and *E the edge's time where the window holds one)
static int pf_la_edge(const pf_t *f, int nw, int64_t T, int64_t *E, pf_lac_t *u) {
    const int64_t w0 = T - 168 * 12, w1 = T + 168 * 12; const int64_t c = f->sn_lc.c, g = f->sn_lc.g;
    pf_la_go(f, u, nw, w0);
    int64_t sb = 0, t = u->t;
    for (int j = u->j; j < nw - 1 && t < w1; t += f->dq[j], j++) {
        const int dq = f->dq[j]; const int64_t a0 = t > w0 ? t : w0, a1 = t + dq < w1 ? t + dq : w1;
        if (a1 <= a0 || dq <= 0) continue;
        int64_t x = (c * dq - 168 * (int64_t)f->A[j]) / dq; x = x < 0 ? 0 : x > g ? g : x;
        sb += x * (a1 - a0);
    }
    sb /= g;
    if (sb < 4 * 168 || sb > 20 * 168) return 0;                 // (no edge in it: a broad pulse, a click, the picture gone)
    *E = w1 - sb; return 1;
}
static void pf_line_anchor(aaf_t *d, pf_t *f, int nw) {
    static int LA = -1; if (LA < 0) LA = getenv("AAF_PFLA") ? atoi(getenv("AAF_PFLA")) : 1;
    f->la_sh = 0;
    if (!LA || f->sov || !f->sn_lc.ok || f->sn_lc.g < 1 || f->sn_lc.L < 500 || nw < 64) { f->la_n = 0; return; }   // (sov: the places pos0 + so, not ti - the unit on the read grid, no fit's alias)
    const int i2 = f->bi2 >= 2 && f->bi2 < nw - 1 ? f->bi2 : nw;     // (the second part: reads i2 on)
    const int64_t t0 = f->ti[0], s1 = pf_la_sum(f->dq, i2 - 1), t2 = i2 < nw ? t0 + s1 + f->dq[i2 - 1] : 0, tn = i2 < nw ? t2 + pf_la_sum(f->dq + i2, nw - 1 - i2) : 0;
    const double P = 168.0 * f->sn_lc.L, T0 = 168.0 * f->sn_lc.ls + f->la_c; const int64_t M = 168 * 12 + 125;
    int64_t r[8]; int n = 0;
    for (int p = 0; p < 2 && n < 8; p++) {                       // (the edges inside one part: a window across the USB window's step is left out)
        if (p && i2 >= nw) break;
        const int64_t lo = p ? t2 : t0, hi = p ? tn : t0 + s1;   // (the part's first read's start, its last's)
        pf_lac_t u = {p ? i2 : 0, lo};
        for (double k = ceil(((double)(lo + M) - T0) / P); n < 8; k++) {
            const int64_t T = (int64_t)llrint(T0 + k * P); if (T + M > hi) break;
            int64_t E; if (pf_la_edge(f, p ? nw : i2, T, &E, &u)) r[n++] = E - T;
        }
    }
    if (n < 2) return;
    d->st.pf_la_units++;
    int64_t s = 0; for (int i = 0; i < n; i++) s += r[i];
    const double m = (double)s / n;                              // (the unit's mean edge against the tracker's clock, the measure's offset la_c off)
    // (k: how many native samples the unit is off - its posterior from the mean's likelihood (its variance la_v, learned
    // on the units placed) and how often each k has come for units whose fit took the same whole cycles off the running
    // mean, la_pk: on p26 the units whose fit lies 3 - 8 cycles under the mean are the ones a native sample off; learned
    // from the posteriors. A unit whose edges do not agree among themselves (one 62 bins or more off the others' k) is
    // left as it is and teaches nothing)
    int db = (int)floor(f->bdl / 7.0) + 9; db = db < 0 ? 0 : db > 18 ? 18 : db;
    double *pk = f->la_pk[db], lk[5], mx = -1e300, z = 0; int kb = 2;
    for (int q = 0; q < 5; q++) { const double e = m - 125.0 * (q - 2); lk[q] = log(pk[q]) - e * e / (2.0 * f->la_v); if (lk[q] > mx) { mx = lk[q]; kb = q; } }
    for (int q = 0; q < 5; q++) z += (lk[q] = exp(lk[q] - mx));
    const int k = kb - 2; const double post = lk[kb] / z;
    int agree = 1; for (int i = 0; i < n && agree; i++) agree = fabs((double)r[i] - 125.0 * k) < 62.0;
    if (!agree) return;
    for (int q = 0; q < 5; q++) { pk[q] += (lk[q] / z - pk[q]) / 64.0; if (pk[q] < 1e-3) pk[q] = 1e-3; }
    if (post > 0.9) {                                            // (the measure's offset and the mean's variance, on units whose k is clear)
        const double e = m - 125.0 * k;
        f->la_c += e / (f->la_n < 64 ? f->la_n + 1.0 : 64.0); if (f->la_n < 1 << 20) f->la_n++;
        f->la_v += (1.29 * e * e - f->la_v) / 64.0; if (f->la_v < 100.0) f->la_v = 100.0;   // (1.29: what a Gaussian keeps within 2 sigma made whole)
    }
    const double sg = sqrt(f->la_v), q = f->la_q;
    d->st.pf_la_rms = sg;
    if (post > 0.9) f->la_q += ((k != 0) - f->la_q) / 8.0;     // (how many of the last units were off: a run of them is the picture's own move, the tracker's to follow)
    if (!k || f->la_n < 64 || post < 0.9 || pk[kb] < 0.25 || q > 0.6 || sg > 40.0 || !(f->sn_rip > 0 && f->sn_rip < 0.112f)) return;   // (rip 0.112: 16 dB)
    const int64_t sh = -125 * (int64_t)k;                         // (the whole unit: its reads, their native samples)
    f->ti[0] += sh;
    if (f->bfast) { f->ti[1] += sh; f->bdl += (int32_t)sh; } else for (int j = 0; j < nw; j++) { if (j) f->ti[j] += sh; f->sp[j] += sh; }
    f->la_sh = sh; d->st.pf_la_moves++;
}
// The colour anchor (fusion-colour, 2026-12-17). On the bench's dual records one unit in every 20 of the radio's frame
// count comes a native sample later than its stamp says (A1 - A3 / B1 - B3 alike: its fit picks the alias 18 cycles off,
// 2 - 3 cycles under the mean), and its picture is as far to the left: 45 ns in luma, but 71 degrees of the colour
// subcarrier - the unit's three lines in another hue (the horizontal colour bands). pf_line_anchor finds them by their
// sync edges on a strong signal (74 % of them on B1 - B3: its prior for their fit's cycles holds the rest); on a weak
// one (pit mode, set A) it never moves (84 % of them 52 degrees off). The bursts tell it on any signal: per class of
// unit (the frame count mod PF_CAP) the bursts' phase against the colour loop, the move taken off (ca_burst, aaf.c);
// a class whose bursts lie past 0.55 of a native sample's turn is moved by a native sample, as pf_line_anchor moves
// a unit, where pf_line_anchor left it (its edges can learn their offset a native sample off and stop: B1 after a
// minute's first seconds, 2026-12-17 - the bursts know the hue). Measured offline: explore/fusioncolour.
// AAF_PFCA=0: off.
static void pf_colour_anchor(aaf_t *d, pf_t *f, int nw) {
    static int CA = -1; if (CA < 0) CA = getenv("AAF_PFCA") ? atoi(getenv("AAF_PFCA")) : 1;
    f->ca_cls = CA ? (int)(f->useq % PF_CAP) : -1;
    if (!CA || f->la_sh || f->sov || !f->sn_lc.ok || nw < 64) return;
    const int k = f->sn_lc.ck[f->ca_cls]; if (!k) return;
    const int64_t sh = -125 * (int64_t)k;
    f->ti[0] += sh;
    if (f->bfast) { f->ti[1] += sh; f->bdl += (int32_t)sh; } else for (int j = 0; j < nw; j++) { if (j) f->ti[j] += sh; f->sp[j] += sh; }
    f->la_sh = sh; d->st.pf_ca_moves++;
}
// (the unit whose slots come next - the first after the gap's: its class and move, for ca_burst; the stage that makes the slots)
static void pf_ca_unit(aaf_t *d, const pf_t *f, int cls, int64_t sh) {
    const int64_t s0 = d->fb_n0 + d->fb_n + f->nsl;
    if (d->ca_n && s0 <= d->ca_s0[(d->ca_n - 1) & 7]) d->ca_n = 0;   // (the slots' count afresh)
    const int j = d->ca_n & 7; d->ca_s0[j] = s0; d->ca_cl[j] = (int8_t)cls; d->ca_k[j] = (int8_t)(-sh / 125); d->ca_t[j] = -1;
    if (++d->ca_n >= 1 << 20) d->ca_n = 8 + (d->ca_n & 7);
}
// (the unit's type for its colour's gain, chroma_begin: 0 both chains, 1 - 8 pf_comb's weight in eighths, 9 one chain -
// pf_fill's native samples, m, over 1.7 a read; a failed fill none)
static void pf_ca_type(aaf_t *d, int32_t cmbq, int m, int nw) {
    if (!d->ca_n) return;
    d->ca_t[(d->ca_n - 1) & 7] = (int8_t)(m <= 0 ? -1 : 10 * m > 17 * nw ? 9 : cmbq > 0 ? 1 + (cmbq >= 28672 ? 7 : cmbq >> 12) : 0);
}
// (a unit pf_line_anchor moved later, sh bins: the slot boundary its fill starts at (the gap's slots end there) may now lie
// before its second native sample, and pf_slots would pass over it - the slots' count a slot off from then on. The gap's
// slots go on over the boundaries the move took past (where the slots' count starts with this unit, the start moves).
// Exactly as before for any unit not moved, and for one moved, whatever the slots did before the move)
static void pf_la_fix(aaf_t *d, pf_t *f, int64_t t0, int64_t sh) {
    if (sh <= 0 || !d->dm_init) return;
    const int64_t nn = (t0 + 125 + 167) / 168, no = (t0 - sh + 125 + 167) / 168, b = no > f->nb ? no : f->nb, k = nn - b;
    if (k <= 0) return;
    if (f->nsl == 0 && d->fb_n == 0) { f->nb += k; d->fb_n0 += k; return; }
    pf_gap_slots(d, f, k, d->locked && d->L > 0 ? (d->pal ? 4 : 2) * d->L : 0); f->nb += k;
}
// the second stage on one unit (fb: its pf_t; k: the unit from the first)
static void pf_back_unit(aaf_t *d, pf_t *fb, const pf_pkt_t *k) {
    const double t0 = pf_now_us();
    d->stg2_last = stg_now(); d->stg2_cur = 0;                    // (every unit: the stage timer may come on while this one runs)
    uint64_t sg0_[AAF_STAGES]; const int sgo_ = d->stg_on; const uint64_t fl0_ = d->st.fields; if (sgo_) memcpy(sg0_, d->stg2_acc, sizeof sg0_);
    d->anc_mc = k->anc_mc; d->anc_m32 = k->anc_m32; d->anc_bin = k->anc_bin; d->anc_ok = 1;
    {   const int N = k->nzb / 2; int i = 0;                     // (the envelope figures, as pf_unit has them)
        while (i < N) {
            const int m = N - i < U - fb->nenv ? N - i : U - fb->nenv;
            memcpy(fb->env + 2 * fb->nenv, k->z + 2 * i, (size_t)(2 * m)); fb->nenv += m; i += m; fb->esw |= k->esw; fb->erm = k->erm;
            if (fb->nenv == U) { pf_env_take(d, fb->env, fb->erm, fb->esw); fb->nenv = 0; fb->esw = 0; }
        }
        pf_rate_ch(d, k->erm);
    }
    {   // (the I / Q balance is final for this unit now - only the envelope moves it: the first stage may go on, aaf_set_pair_mid)
        struct pf_pipe *pq = d->pp; const int i = (int)(k->idx & 3); memcpy(pq->snap_iq[i], d->iq, sizeof pq->snap_iq[i]);
        __atomic_store_n(&pq->iq_done, k->idx + 1, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&pq->iq_wait, __ATOMIC_SEQ_CST)) { pthread_mutex_lock(&pq->mu); pthread_cond_broadcast(&pq->cv_out); pthread_mutex_unlock(&pq->mu); }
    }
    if (d->dm_init && !fb->pend_fill) { d->dm_init = 0; d->st.pf_gaps++; }
    PM(19); if (fb->pend_fill && d->dm_init) {                   // (the gap's slots: pf_unit's)
        const int64_t nbn = k->t1 / 168 + 1, nf = nbn - fb->nb + 1;
        if (nf >= 0 && nf <= 14000) {
            { const int g = d->gf_k++ & 3; d->gf_lo[g] = d->fb_n0 + d->fb_n + fb->nsl; d->gf_hi[g] = d->gf_lo[g] + nf; }   // (in the decoder's slots: no burst from them)
            pf_gap_slots(d, fb, nf, d->locked && d->L > 0 ? (d->pal ? 4 : 2) * d->L : 0);
            fb->nb = nbn; fb->jb = 0; fb->e_ok = 0; d->st.pf_fills++;
            if (fb->nsl > 1024) pf_groups(d, fb);
        } else { d->dm_init = 0; d->st.pf_gaps++; }
    }
    fb->pend_fill = 0; PM(18);
    if (!d->dm_init) {
        if (k->T1 != d->T1) { d->T1 = k->T1; t1_tables(d); }
        fb->nb = k->t1 / 168 + 1; fb->jb = 0; fb->e_ok = 0; fb->nsl = 0; fb->rn0 = fb->rn;
        d->fb_n = 0; d->fb_n0 = fb->nb; d->slip = 0; d->sph = 0; d->aph = 0; d->au_have = 0;
        memset(d->sl, 0, sizeof d->sl); memset(d->e8c, 0, sizeof d->e8c); memset(d->hrow, 0, sizeof d->hrow); memset(d->uh, 0, sizeof d->uh); memset(d->vh, 0, sizeof d->vh);
        d->dm_init = 1; d->locked = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->trk_at = 0;
    } else if (k->T1 != d->T1) {                                 // (the steps were made with k->T1: the slots so far onto it)
        const int sv = d->T1w, old = d->foffi; d->T1w = k->T1; retune(d); d->T1w = sv;
        const int16_t dl = (int16_t)(d->foffi - old); for (int i = 0; i < fb->nsl; i++) fb->sl[i] = (int16_t)(fb->sl[i] + dl);
    }
    d->iset = d->imode ? 1 + (d->pal != 0) : 0;
    wk_eval(d);
    const int nw2 = k->nw2;
    fb->bq_n = k->bq_n; fb->bq_bad = k->bq_bad; memcpy(fb->bqb, k->bqb, sizeof fb->bqb); fb->bqbn = k->bqbn; memcpy(fb->bqb3, k->bqb3, sizeof fb->bqb3); fb->bqb3n = k->bqb3n; fb->bq_bad3 = k->bq_bad3;
    fb->ti = fb->tib; fb->tib[0] = k->t0; fb->sov = 0; fb->lp = k->lp; fb->neon_ok = !d->ref; fb->uni = k->uni; fb->lock = 0; fb->wbud = PF_WBUD; fb->wu++;
    pf_win_gate(d, fb, k->twin);
    const int16_t *fA = k->A, *fdq = k->dq;
    if (k->bd == 2) {                                            // (B's delay split: the apply and the statistic here)
        PM(21);
        if (fb->bk_gen != k->bk_gen) { fb->bk = fb->bk_n = fb->bk_d = 0; fb->bk_u = 0; fb->bk_gen = k->bk_gen; }
        if (k->bd_ok && nw2 >= 8 && (k->bd_meas || lrint(fb->bk * 32768.0))) {
            memcpy(fb->A, k->A, sizeof(int16_t) * (size_t)nw2); memcpy(fb->dq, k->dq, sizeof(int16_t) * (size_t)nw2);
            const pf_bdp_t p = {k->bd_ok, k->bd_q, k->bd_F0};
            pf_bdelay(d, fb, nw2, k->bd_meas, k->bd_gate, &p, k->cb); fA = fb->A; fdq = fb->dq;
        }
    } else if (k->bd) {                                          // (B's delay: pf_unit's, here - on fb's copy of the steps)
        PM(21);
        if (fb->bk_gen != k->bk_gen) { fb->bk = fb->bk_n = fb->bk_d = 0; fb->bk_u = 0; fb->bk_gen = k->bk_gen; }
        fb->sr_lo = k->sr_lo; fb->sr_hi = k->sr_hi; fb->sr_b = k->sr_b; fb->sr_h = k->sr_h;
        int a = 0, b = 0; pf_bd_reg(fb, nw2, &a, &b);
        memcpy(fb->so, k->so, sizeof(int32_t) * (size_t)a); memcpy(fb->so + b, k->so + b, sizeof(int32_t) * (size_t)(nw2 - b));
        memcpy(fb->A, k->A, sizeof(int16_t) * (size_t)nw2); memcpy(fb->dq, k->dq, sizeof(int16_t) * (size_t)nw2);
        pf_bdelay(d, fb, nw2, k->bd_meas, k->bd_gate, NULL, NULL); fA = fb->A; fdq = fb->dq;
    }
    pf_la_fix(d, fb, fb->tib[0], k->la_sh);
    pf_ca_unit(d, fb, k->ca_cls, k->la_sh);
    PM(22); int m;
    if (k->m > 0) { m = k->m; pf_fill_set(fb, k->fa, m, fb->tib[0]); }   // (filled by the middle stage)
    else m = k->fbk ? -1 : pf_fill(fb, nw2, fA, fdq, PF_FA);
    pf_ca_type(d, k->cmbq, m, nw2);
    PM(15);
    if (m > 0) { fb->u125 = 1; pf_slots(d, fb, m, m - 2); }
    else if (k->fbk) {                                           // (the fill does not take it: the slots on the reads' own places, as serially)
        memcpy(fb->tib, k->ti, sizeof(int64_t) * (size_t)nw2); fb->ti = fb->tib; fb->sov = 0; fb->lv_n = 0; fb->u125 = 0;
        if (fA != fb->A) memcpy(fb->A, fA, sizeof(int16_t) * (size_t)nw2);
        if (fdq != fb->dq) memcpy(fb->dq, fdq, sizeof(int16_t) * (size_t)nw2);
        pf_slots(d, fb, nw2, nw2 - 2);
    }
    else { d->dm_init = 0; d->st.pf_gaps++; }                    // (B's delay on this stage (AA_PAIR_BD2) and the fill not taking the unit: the slots start afresh)
    pf_groups(d, fb);
    fb->pend_fill = 1; fb->u125 = 0;
    if (d->au_qn) au_flush(d);
    d->st.amp_a += 0.05 * (sqrt((double)k->ua / k->N) - d->st.amp_a); d->st.amp_b += 0.05 * (sqrt((double)k->ub / k->N) - d->st.amp_b);
    if (d->stg_on) aaf_stage_mark(d, 0);
    const double t1 = pf_now_us(); struct pf_pipe *pp = d->pp;
    if (sgo_ && d->stg_on && t1 - t0 > 200) { for (int i = 0; i < AAF_STAGES; i++) d->stg2_slow[i] += d->stg2_acc[i] - sg0_[i]; d->stg2_nslow++; d->stg2_slowf += d->st.fields - fl0_; }
    {   // (read -> slots done, and this stage's time a unit: since the start, and windows of ~5 s - their mean, p99, largest)
        if (k->t_rd > 0) { const double e = t1 - k->t_rd; const int ib = (int)(e * 0.5); pp->h_e2e[ib < 0 ? 0 : ib < 1023 ? ib : 1023]++; pp->e2e_sum += e; pp->e2e_n++; if (e > pp->e2e_max) pp->e2e_max = e; pp->we_sum += e; pp->we_n++;
            d->st.pf_e2e_us = pp->e2e_sum / (double)pp->e2e_n; d->st.pf_e2e_max_us = pp->e2e_max; d->st.pf_e2e_n = pp->e2e_n; }
        const double u = t1 - t0; const int ib = (int)(u * 0.5); pp->h_wb[ib < 0 ? 0 : ib < 1023 ? ib : 1023]++; pp->wb_sum += u; if (u > pp->wb_max) pp->wb_max = u;
        if (++pp->wb_n >= 22222) {
            uint64_t c = 0; int i = 0; while (i < 1023 && (c += pp->h_wb[i]) * 100 < 99 * pp->wb_n) i++;
            d->st.pf_back_wus = pp->wb_sum / (double)pp->wb_n; d->st.pf_back_wp99_us = 2.0 * (i + 1); d->st.pf_back_wmax_us = pp->wb_max;
            if (pp->we_n) { c = 0; i = 0; while (i < 1023 && (c += pp->h_e2e[i]) * 100 < 99 * pp->we_n) i++; d->st.pf_e2e_p99_us = 2.0 * (i + 1); d->st.pf_e2e_wus = pp->we_sum / (double)pp->we_n; }
            memset(pp->h_wb, 0, sizeof pp->h_wb); memset(pp->h_e2e, 0, sizeof pp->h_e2e); pp->wb_sum = pp->wb_max = pp->we_sum = 0; pp->wb_n = pp->we_n = 0;
        }
    }
    pp->back_sum += t1 - t0; pp->n++; { const double l = t1 - k->t_enq; pp->lat_sum += l; if (l > pp->lat_max) pp->lat_max = l; if (t1 - t0 > pp->back_max) pp->back_max = t1 - t0;
        const int ib = (int)((t1 - t0) * 0.5), il = (int)(l * 0.5); pp->h_back[ib < 1023 ? ib : 1023]++; pp->h_lat[il < 1023 ? il : 1023]++; }
    { const int i = (int)(k->idx & 3); pp->snap[i].lk = d->locked; pp->snap[i].T1w = d->T1w; memcpy(pp->snap[i].iq, d->iq, sizeof pp->snap[i].iq); pp->snap[i].rip = PF_RIP(d); pf_lcs_take(d, &pp->snap[i].lc); }
    d->st.pf_pipe_spun = pp->spun; d->st.pf_pipe_slept = pp->slept;
    d->st.pf_pipe_units = pp->n; d->st.pf_pipe_waits = pp->waits; d->st.pf_pipe_lat_us = pp->lat_sum / (double)pp->n; d->st.pf_pipe_lat_max_us = pp->lat_max; d->st.pf_pipe_back_us = pp->back_sum / (double)pp->n;
}
static void *pf_pipe_main(void *arg) {
    aaf_t *d = arg; struct pf_pipe *pp = d->pp; aaf_tl_back = 1; pf_work_get(); aaf_work_get();
#if defined(__linux__)
    if (pp->cpu >= 0) { cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(pp->cpu, &cs); pthread_setaffinity_np(pthread_self(), sizeof cs, &cs); }
#endif
    if (d->pp_hook) d->pp_hook(pp->cpu);
    pthread_mutex_lock(&pp->mu);
    for (;;) {
        if (pp->tail == pp->head && pp->run && d->pp_spin > 0) { const uint64_t t = pp->tail; pthread_mutex_unlock(&pp->mu); pp->spun += pf_spin_ne(&pp->head, t, &pp->run, d->pp_spin); pthread_mutex_lock(&pp->mu); }
        while (pp->tail == pp->head && pp->run) { pp->slept++; pthread_cond_wait(&pp->cv_in, &pp->mu); }
        if (pp->tail == pp->head) break;
        const pf_pkt_t *k = pp->pk[pp->tail % PF_NPK];
        pthread_mutex_unlock(&pp->mu);
        pf_back_unit(d, pp->fb, k);
        pthread_mutex_lock(&pp->mu);
        __atomic_store_n(&pp->tail, pp->tail + 1, __ATOMIC_RELEASE); pthread_cond_broadcast(&pp->cv_out);
    }
    pthread_mutex_unlock(&pp->mu);
    return NULL;
}
// a unit's packet to fill (waits while the ring is full)
// (a unit's packet to fill and what the steps take - piped with a lag, the second stage's state after the unit two
// before: it waits until that one is done, one unit in the second stage at most; the same numbers threaded or not)
static pf_pkt_t *pf_pipe_slot(aaf_t *d, pf_t *f) {
    struct pf_pipe *pp = d->pp;
    if (pp->threaded) {
        pthread_mutex_lock(&pp->mu);
        if (pp->head - pp->tail > 1) {
            pp->waits++;
            if (d->pp_spin > 0) { const uint64_t t = pp->tail; pthread_mutex_unlock(&pp->mu); pf_spin_ne(&pp->tail, t, &pp->run, d->pp_spin); pthread_mutex_lock(&pp->mu); }
            while (pp->head - pp->tail > 1) pthread_cond_wait(&pp->cv_out, &pp->mu);
        }
        pthread_mutex_unlock(&pp->mu);
    }
    if (pp->lag) { const int i = (int)((pp->head - 2) & 3); f->sn_lk = pp->snap[i].lk; f->T1c = pp->snap[i].T1w; memcpy(f->sn_iq, pp->snap[i].iq, sizeof f->sn_iq); f->sn_rip = pp->snap[i].rip; f->sn_lc = pp->snap[i].lc; }   // (the two after a sync: the state at the sync, pf_pipe_snap0 - the second stage may be on the first of them already)
    pf_pkt_t *k = pp->pk[pp->head % PF_NPK]; k->idx = pp->head; return k;
}
static void pf_pipe_run_pend(aaf_t *d) { pf_thread();                         // (in turn, lagged: the unit before's second stage now)
    struct pf_pipe *pp = d->pp; if (!pp->pend) return;
    aaf_tl_back = 1; pf_back_unit(d, pp->fb, pp->pk[pp->tail % PF_NPK]); aaf_tl_back = 0; pp->tail++; pp->pend = 0;
}
static void pf_pipe_push(aaf_t *d, pf_pkt_t *k) {
    struct pf_pipe *pp = d->pp; k->t_enq = pf_now_us();
    if (!pp->threaded) {
        if (!pp->lag) { pp->head++; aaf_tl_back = 1; pf_back_unit(d, pp->fb, k); aaf_tl_back = 0; pp->tail++; return; }
        pf_pipe_run_pend(d); pp->head++; pp->pend = 1; return;
    }
    pthread_mutex_lock(&pp->mu); __atomic_store_n(&pp->head, pp->head + 1, __ATOMIC_RELEASE); pthread_cond_signal(&pp->cv_in); pthread_mutex_unlock(&pp->mu);
}
static void pf_pipe_snap0(aaf_t *d) {                           // (the second stage idle: its state as after the two units before the next)
    struct pf_pipe *pp = d->pp;
    pp->iq_done = pp->head;
    for (int k = 1; k <= 3; k++) { const int i = (int)((pp->head - (uint64_t)k) & 3); memcpy(pp->snap_iq[i], d->iq, sizeof pp->snap_iq[i]); pp->snap[i].lk = d->locked; pp->snap[i].T1w = d->T1w; memcpy(pp->snap[i].iq, d->iq, sizeof pp->snap[i].iq); pp->snap[i].rip = PF_RIP(d); pf_lcs_take(d, &pp->snap[i].lc); }
}
static void pf_mid_drain(aaf_t *d);
static void pf_mid_back(aaf_t *d);
static void pf_pipe_sync(aaf_t *d) {
    struct pf_pipe *pp = d->pp; if (!pp) return;
    if (pp->pm) pf_mid_drain(d);                                 // (the middle stage's units on to the second first)
    if (pp->threaded) { pthread_mutex_lock(&pp->mu); while (pp->tail != pp->head) pthread_cond_wait(&pp->cv_out, &pp->mu); pthread_mutex_unlock(&pp->mu); }
    else pf_pipe_run_pend(d);
    pp->h0 = pp->head; pf_pipe_snap0(d);
    pf_t *f = d->pf; if (f && f->pp_own) { pf_slotstate(f, pp->fb); if (pp->bd2) pf_bkstate(f, pp->fb); pf_wswap(f, pp->fb); f->pp_own = 0; }
    if (pp->pm) pf_mid_back(d);
    d->st.pf_pipe_units = pp->n; d->st.pf_pipe_waits = pp->waits; d->st.pf_pipe_back_max_us = pp->back_max; d->st.pf_pipe_spun = pp->spun; d->st.pf_pipe_slept = pp->slept;
    for (int h = 0; h < 2; h++) {                                // (the 99th percentiles, 2 us bins)
        const uint32_t *H = h ? pp->h_lat : pp->h_back; uint64_t c = 0; int i = 0;
        while (i < 1023 && (c += H[i]) * 100 < 99 * pp->n) i++;
        if (h) d->st.pf_pipe_lat_p99_us = 2.0 * (i + 1); else d->st.pf_pipe_back_p99_us = 2.0 * (i + 1);
    }
}
void aaf_pipe_sync(aaf_t *d) { if (d) { sp_sync(d); pf_pipe_sync(d); } }
void aaf_set_pair_pipeline_hook(aaf_t *d, void (*start)(int cpu)) { d->pp_hook = start; }
void aaf_set_pair_spin(aaf_t *d, int us) { d->pp_spin = us < 0 ? 0 : us > 1000 ? 1000 : us; }
static void pf_mid_stop(aaf_t *d);
static void pf_pipe_stop(aaf_t *d) {
    struct pf_pipe *pp = d->pp; if (!pp) return;
    pf_pipe_sync(d);
    pf_mid_stop(d);
    if (pp->threaded) { pthread_mutex_lock(&pp->mu); pp->run = 0; pthread_cond_broadcast(&pp->cv_in); pthread_mutex_unlock(&pp->mu); pthread_join(pp->th, NULL); pthread_mutex_destroy(&pp->mu); pthread_cond_destroy(&pp->cv_in); pthread_cond_destroy(&pp->cv_out); }
    pf_t *fb = pp->fb; if (fb) { for (int i = 0; i < fb->nwc; i++) free(fb->wc[i].t); free(fb->wp.t); free(fb); }
    for (int i = 0; i < PF_NPK; i++) free(pp->pk[i]);
    free(pp); d->pp = NULL;
}
static pf_t *pf_get(aaf_t *d);
static void pf_mid_start(aaf_t *d, int cpu);
void aaf_set_pair_pipeline(aaf_t *d, int cpu) {
    pf_pipe_stop(d);
    if (cpu < -3 || !pf_get(d)) return;
    struct pf_pipe *pp = calloc(1, sizeof *pp); if (!pp) return;
    pp->fb = calloc(1, sizeof(pf_t)); int ok = pp->fb != NULL;
    for (int i = 0; i < PF_NPK && ok; i++) { pp->pk[i] = aligned_alloc(64, (sizeof(pf_pkt_t) + 63) & ~(size_t)63); ok = pp->pk[i] != NULL; }
    if (!ok) { for (int i = 0; i < PF_NPK; i++) free(pp->pk[i]); free(pp->fb); free(pp); return; }
    pf_t *fb = pp->fb; fb->ti = fb->tib; fb->alt = 2; fb->P = fb->Pb; fb->so = fb->sob;
    pp->cpu = cpu; pp->threaded = cpu >= -1; pp->lag = cpu != -2; pp->run = 1; pp->bd2 = getenv("AA_PAIR_BD2") ? atoi(getenv("AA_PAIR_BD2")) : 0; if (pp->bd2 < 0 || pp->bd2 > 2) pp->bd2 = 0; d->pp = pp; pf_pipe_snap0(d);
    if (pp->threaded) {
        pthread_mutex_init(&pp->mu, NULL); pthread_cond_init(&pp->cv_in, NULL); pthread_cond_init(&pp->cv_out, NULL);
        if (pf_work_reserve(1) || aaf_work_reserve(1) || pthread_create(&pp->th, NULL, pf_pipe_main, d)) { pthread_mutex_destroy(&pp->mu); pthread_cond_destroy(&pp->cv_in); pthread_cond_destroy(&pp->cv_out); pp->threaded = 0; d->pp = NULL; for (int i = 0; i < PF_NPK; i++) free(pp->pk[i]); free(fb); free(pp); return; }
    }
    if (d->pm_set) pf_mid_start(d, d->pm_cpu);
}
// ---------------------------------------------------------------- the middle stage (aaf_set_pair_mid)
// The default rate's piped units in three stages, three threads: the first (the caller's) takes the pairs, combines
// the chains, the phases, B's turn and the grid's fit; the middle one the native samples, the steps, the turns, the
// check for late reads, B's delay, the line anchor, the chains' per-sample combining and the fill; the second, as with
// two stages, the slots and all after them. The middle stage keeps its own pf_t (f2): its state (B's delay, the line
// anchor's) lives there while piped and goes back at pf_pipe_sync; each unit's own numbers come in its packet, its
// phases and places in the packet's own buffers (the first stage writes them there: no copy). What the stages take
// from the second (its lock, carrier, I / Q balance, the line clock): the middle stage, as the first with two stages,
// its state after the unit two before; the first stage the chains' I / Q balance after the unit two before's envelope
// (the second stage's first step: final there, the same numbers as with two stages) and the carrier's turn (B's turn
// and the grid's fit take it) after the unit three before - one unit more than with two stages, so the first stage never
// waits for the second's whole unit before last (its own, the middle's and the second's time would have to fit in two
// units' time: 2 x 225 us live, the three take some 400 - 430 together). In turn (the tests): the same numbers.
enum { PF_NMK = 3 };
typedef struct pf_mpk {
    uint64_t idx, uix; double t_rd; uint32_t useq;   // (useq: the unit's frame count - pf_colour_anchor's class)
    int G, N, nch, alt, beat, lock, kind, gov, nz, phi, bfast, bi2, mreg, uni, lv_lo, lv_n, sr_lo, sr_hi, am, amode, x_ok, tau7, un, bk_gen, neon_ok;
    int32_t bdl, bj2, lv_k, lv_b, sr_b, sr_h; int64_t bpos, pos0, ua, ub, ua4, ub4; double e_sa, e_sb, Ra, Rb;
    uint64_t pa_mc; uint32_t pa_m32; int64_t pa_bin;
    uint8_t cmode[PF_MAXN / PF_CH];
    int16_t P[PF_W] AL16; int32_t so[PF_W] AL16;                // (the unit's phases and places: the first stage writes them here)
} pf_mpk_t;
struct pf_mid {
    pthread_t th; int cpu, threaded, run; pthread_mutex_t mu; pthread_cond_t cv_in, cv_out;
    uint64_t head, tail, waits, slept; pf_mpk_t *mk[PF_NMK]; pf_t *f2;
    uint32_t h_busy[1024]; double w_sum, w_max; uint64_t w_n, n;   // (the stage's time a unit, 2 us bins - this window's)
};
// (the middle stage's state, the first stage's pf_t <-> its own: B's delay, the line anchor's learning, the turns'
// count; stale: set there, only read off the pipeline)
static void pf_midstate(pf_t *to, const pf_t *fr) {
    to->bk = fr->bk; to->bk_n = fr->bk_n; to->bk_d = fr->bk_d; to->bk_u = fr->bk_u; to->bk_gen = fr->bk_gen;
    to->la_n = fr->la_n; to->la_c = fr->la_c; to->la_v = fr->la_v; to->la_q = fr->la_q; memcpy(to->la_pk, fr->la_pk, sizeof to->la_pk);
    to->vunw = fr->vunw;
}
static void pf_mid_back(aaf_t *d) {
    pf_t *f = d->pf; struct pf_mid *pm = d->pp->pm;
    if (!f || !f->pm_own) return;
    pf_midstate(f, pm->f2); if (pm->f2->stale) f->stale = 1;
    pm->f2->stale = 0; f->pm_own = 0; f->P = f->Pb; f->so = f->sob;
}
// (the reads' own places for the slots - pf_unit's fallback where the fill does not take the unit, as serially)
static void pf_fill_fallback(pf_t *f, int nw2) {
    if (f->bfast) { for (int i = 0; i < nw2; i++) f->sp[i] = f->bpos + f->so[i] + f->bdl + (i >= f->bi2 ? f->bj2 : 0); f->bfast = 0; pf_nats(f, nw2, 0); }
}
// the first stage: a unit's packet - it waits until the second stage has the unit two before's envelope in (its I / Q
// balance then final: the same as with two stages), so it is done with the unit three before (the carrier's turn the
// first stage takes is that one's; the packet's room); the unit's phases and places go in the packet
static pf_mpk_t *pf_mid_slot(aaf_t *d, pf_t *f) {
    struct pf_pipe *pp = d->pp; struct pf_mid *pm = pp->pm; const uint64_t n = pm->head;
    if (pp->threaded && __atomic_load_n(&pp->iq_done, __ATOMIC_SEQ_CST) + 1 < n) {
        pthread_mutex_lock(&pp->mu); pm->waits++;
        while (__atomic_load_n(&pp->iq_done, __ATOMIC_SEQ_CST) + 1 < n) {
            __atomic_store_n(&pp->iq_wait, 1, __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&pp->iq_done, __ATOMIC_SEQ_CST) + 1 >= n) break;
            pthread_cond_wait(&pp->cv_out, &pp->mu);
        }
        __atomic_store_n(&pp->iq_wait, 0, __ATOMIC_SEQ_CST); pthread_mutex_unlock(&pp->mu);
    }
    if (pp->lag) { memcpy(f->sn_iq, pp->snap_iq[(n - 2) & 3], sizeof f->sn_iq); f->T1c = pp->snap[(n - 3) & 3].T1w; }
    else { memcpy(f->sn_iq, d->iq, sizeof f->sn_iq); f->T1c = d->T1; }
    pf_mpk_t *mk = pm->mk[n % PF_NMK]; mk->idx = n; f->P = mk->P; f->so = mk->so;
    return mk;
}
static void pf_mid_unit(aaf_t *d, pf_t *f, const pf_mpk_t *mk);
static void pf_mid_push(aaf_t *d, pf_t *f, pf_mpk_t *mk) {
    struct pf_pipe *pp = d->pp; struct pf_mid *pm = pp->pm;
    mk->uix = d->st.pf_units; mk->t_rd = d->pf_trd; mk->useq = f->useq;
    mk->G = f->G; mk->N = f->N; mk->nch = f->nch; mk->alt = f->alt; mk->beat = f->beat; mk->lock = f->lock; mk->kind = f->kind; mk->gov = f->gov; mk->nz = f->nz; mk->phi = f->phi;
    mk->bfast = f->bfast; mk->bi2 = f->bi2; mk->mreg = f->mreg; mk->uni = f->uni; mk->lv_lo = f->lv_lo; mk->lv_n = f->lv_n; mk->sr_lo = f->sr_lo; mk->sr_hi = f->sr_hi;
    mk->am = f->am; mk->amode = f->amode; mk->x_ok = f->x_ok; mk->tau7 = f->tau7; mk->un = f->un; mk->bk_gen = f->bk_gen; mk->neon_ok = f->neon_ok;
    mk->bdl = f->bdl; mk->bj2 = f->bj2; mk->lv_k = f->lv_k; mk->lv_b = f->lv_b; mk->sr_b = f->sr_b; mk->sr_h = f->sr_h;
    mk->bpos = f->bpos; mk->pos0 = f->pos0; mk->ua = f->ua; mk->ub = f->ub; mk->ua4 = f->ua4; mk->ub4 = f->ub4; mk->e_sa = f->e_sa; mk->e_sb = f->e_sb; mk->Ra = f->Ra; mk->Rb = f->Rb;
    mk->pa_mc = f->pa_mc; mk->pa_m32 = f->pa_m32; mk->pa_bin = f->pa_bin;
    memcpy(mk->cmode, f->cmode, (size_t)f->nch);
    if (!pm->threaded) { pm->head++; pf_mid_unit(d, pm->f2, mk); pm->tail++; return; }
    pthread_mutex_lock(&pm->mu); __atomic_store_n(&pm->head, pm->head + 1, __ATOMIC_RELEASE); pthread_cond_signal(&pm->cv_in); pthread_mutex_unlock(&pm->mu);
}
// the middle stage on one unit (f: its own pf_t): pf_unit's from the native samples on, as piped with two stages, and
// the fill (pf_fill) - its samples to the second stage in the packet
__attribute__((noinline)) static void pf_mid_unit(aaf_t *d, pf_t *f, const pf_mpk_t *mk) {   // (noinline: one call a unit; the profile's own)
    struct pf_pipe *pp = d->pp; struct pf_mid *pm = pp->pm; const double tw = pf_now_us();
    d->stg3_last = stg_now(); d->stg3_cur = 0;
    f->G = mk->G; f->N = mk->N; f->nch = mk->nch; f->alt = mk->alt; f->beat = mk->beat; f->lock = mk->lock; f->kind = mk->kind; f->gov = mk->gov; f->nz = mk->nz; f->phi = mk->phi;
    f->bfast = mk->bfast; f->bi2 = mk->bi2; f->mreg = mk->mreg; f->uni = mk->uni; f->lv_lo = mk->lv_lo; f->lv_n = mk->lv_n; f->sr_lo = mk->sr_lo; f->sr_hi = mk->sr_hi;
    f->am = mk->am; f->amode = mk->amode; f->x_ok = mk->x_ok; f->tau7 = mk->tau7; f->un = mk->un; f->neon_ok = mk->neon_ok;
    f->bdl = mk->bdl; f->bj2 = mk->bj2; f->lv_k = mk->lv_k; f->lv_b = mk->lv_b; f->sr_b = mk->sr_b; f->sr_h = mk->sr_h;
    f->bpos = mk->bpos; f->pos0 = mk->pos0; f->ua = mk->ua; f->ub = mk->ub; f->ua4 = mk->ua4; f->ub4 = mk->ub4; f->e_sa = mk->e_sa; f->e_sb = mk->e_sb; f->Ra = mk->Ra; f->Rb = mk->Rb;
    f->pa_mc = mk->pa_mc; f->pa_m32 = mk->pa_m32; f->pa_bin = mk->pa_bin; f->useq = mk->useq;
    memcpy(f->cmode, mk->cmode, (size_t)mk->nch);
    f->P = (int16_t *)mk->P; f->so = (int32_t *)mk->so; f->nh = 0; f->sov = 0; f->so_ok = 0; f->u125 = 0; f->kr_hi = 0; f->fa = NULL;
    if (f->bk_gen != mk->bk_gen) { f->bk = f->bk_n = f->bk_d = 0; f->bk_u = 0; f->bk_gen = mk->bk_gen; }   // (a reset the first stage made)
    pf_pkt_t *pk = pf_pipe_slot(d, f);                           // (the second stage's room, and its state after the unit two before)
    if (!pp->lag) { f->sn_lk = d->locked; f->T1c = d->T1; memcpy(f->sn_iq, d->iq, sizeof f->sn_iq); f->sn_rip = PF_RIP(d); pf_lcs_take(d, &f->sn_lc); }   // (in turn, unlagged: as serially)
    PM(18); if (!f->sn_lk) f->stale = 1;
    const int N = f->nz, nw2 = N, j0 = 0;
    PM(23); pf_nats(f, nw2, 1);
    pk->t1 = PF_TI(f, 1); if (!pp->lag) f->T1c = d->T1w; pk->T1 = f->T1c;
    PM(14); pf_steps(d, f, nw2, j0);
    d->st.pf_nsteps += (uint64_t)(nw2 - 1 - j0); d->st.pf_vunwrap = f->vunw;
    PM(20); pf_unwrap(f, nw2, j0, nw2 - 1);
    PM(21); int nbk; if (pf_beat_check(d, f, nw2, &nbk)) {
        PM(25);
        if (f->bfast && pf_beat_refit_fast(d, f, nw2, nbk)) goto refit_done;
        if (f->bfast) {
            for (int i = 0; i < nw2; i++) f->sp[i] = f->bpos + f->so[i] + f->bdl + (i >= f->bi2 ? f->bj2 : 0);
            f->bfast = 0; { const int bn = f->bq_n, bb = f->bq_bad; pf_nats(f, nw2, 0); f->bq_n = bn; f->bq_bad = bb; }
        }
        pf_beat_refit(d, f, nw2, nbk);
        refit_done: PM(21);
    }
    const int bd = d->pf_bd && !f->kind && !f->gov;
    if (bd) pf_bdelay(d, f, nw2, !(mk->uix & 15), pf_bd_gate(f), NULL, NULL);
    pf_line_anchor(d, f, nw2);
    pf_colour_anchor(d, f, nw2);                                 // (... and against its class's bursts: the middle stage's, as pf_unit's)
    pf_comb(d, f, nw2);
    f->lp = d->pf_lp;
    pk->bd = 0;
    pk->twin = f->bfast && f->bi2 < nw2 ? PF_TI(f, 0) + (f->so[f->bi2] - f->so[0]) + f->bj2 : -1;
    pk->la_sh = f->la_sh; pk->ca_cls = f->ca_cls; pk->cmbq = f->cmbq; pk->nw2 = nw2; pk->N = N; pk->lp = f->lp; pk->uni = f->uni; pk->bq_n = f->bq_n; pk->bq_bad = f->bq_bad; memcpy(pk->bqb, f->bqb, sizeof pk->bqb); pk->bqbn = f->bqbn; memcpy(pk->bqb3, f->bqb3, sizeof pk->bqb3); pk->bqb3n = f->bqb3n; pk->bq_bad3 = f->bq_bad3;
    pk->t0 = f->ti[0]; pk->ua = f->ua; pk->ub = f->ub; pk->anc_mc = f->pa_mc; pk->anc_m32 = f->pa_m32; pk->anc_bin = f->pa_bin; pk->t_rd = mk->t_rd;
    PM(22); const int m = pf_fill(f, nw2, f->A, f->dq, pk->fa);   // (the fill here: its samples to the second stage)
    pk->m = m > 0 ? m : 0; pk->fbk = 0;
    if (m <= 0) {                                                // (not taken: the reads' own places, as serially)
        pf_fill_fallback(f, nw2);
        memcpy(pk->ti, f->ti, sizeof(int64_t) * (size_t)nw2); memcpy(pk->A, f->A, sizeof(int16_t) * (size_t)nw2); memcpy(pk->dq, f->dq, sizeof(int16_t) * (size_t)nw2); pk->fbk = 1;
    }
    if (d->stg_on) aaf_stage_mark(d, 0);
    pf_pipe_push(d, pk);
    {   const double u = pf_now_us() - tw; const int ib = (int)(u * 0.5); pm->h_busy[ib < 0 ? 0 : ib < 1023 ? ib : 1023]++; pm->w_sum += u; pm->w_n++; pm->n++; if (u > pm->w_max) pm->w_max = u;
        if (pm->w_n >= 22222) {                                  // (about 5 s: the window's figures out, a new window)
            uint64_t c = 0; int i = 0; while (i < 1023 && (c += pm->h_busy[i]) * 100 < 99 * pm->w_n) i++;
            d->st.pf_mid_us = pm->w_sum / (double)pm->w_n; d->st.pf_mid_p99_us = 2.0 * (i + 1); d->st.pf_mid_max_us = pm->w_max;
            memset(pm->h_busy, 0, sizeof pm->h_busy); pm->w_sum = pm->w_max = 0; pm->w_n = 0;
        }
        d->st.pf_mid_units = pm->n; d->st.pf_mid_waits = pm->waits; }
}
static void *pf_mid_main(void *arg) {
    aaf_t *d = arg; struct pf_pipe *pp = d->pp; struct pf_mid *pm = pp->pm; aaf_tl_back = 2; pf_work_get(); aaf_work_get();
#if defined(__linux__)
    if (pm->cpu >= 0) { cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(pm->cpu, &cs); pthread_setaffinity_np(pthread_self(), sizeof cs, &cs); }
#endif
    if (d->pp_hook) d->pp_hook(pm->cpu);
    pthread_mutex_lock(&pm->mu);
    for (;;) {
        if (pm->tail == pm->head && pm->run && d->pp_spin > 0) { const uint64_t t = pm->tail; pthread_mutex_unlock(&pm->mu); pf_spin_ne(&pm->head, t, &pm->run, d->pp_spin); pthread_mutex_lock(&pm->mu); }
        while (pm->tail == pm->head && pm->run) { pm->slept++; pthread_cond_wait(&pm->cv_in, &pm->mu); }
        if (pm->tail == pm->head) break;
        const pf_mpk_t *mk = pm->mk[pm->tail % PF_NMK];
        pthread_mutex_unlock(&pm->mu);
        pf_mid_unit(d, pm->f2, mk);
        pthread_mutex_lock(&pm->mu);
        __atomic_store_n(&pm->tail, pm->tail + 1, __ATOMIC_RELEASE); pthread_cond_broadcast(&pm->cv_out);
    }
    pthread_mutex_unlock(&pm->mu);
    return NULL;
}
static void pf_mid_drain(aaf_t *d) {
    struct pf_mid *pm = d->pp->pm;
    if (pm->threaded) { pthread_mutex_lock(&pm->mu); while (pm->tail != pm->head) pthread_cond_wait(&pm->cv_out, &pm->mu); pthread_mutex_unlock(&pm->mu); }
}
static void pf_mid_stop(aaf_t *d) {
    struct pf_pipe *pp = d->pp; struct pf_mid *pm = pp ? pp->pm : NULL; if (!pm) return;
    if (pm->threaded) { pthread_mutex_lock(&pm->mu); pm->run = 0; pthread_cond_broadcast(&pm->cv_in); pthread_mutex_unlock(&pm->mu); pthread_join(pm->th, NULL); pthread_mutex_destroy(&pm->mu); pthread_cond_destroy(&pm->cv_in); pthread_cond_destroy(&pm->cv_out); }
    for (int i = 0; i < PF_NMK; i++) free(pm->mk[i]);
    free(pm->f2); free(pm); pp->pm = NULL;
}
// (with the pipeline: the middle stage made; cpu as aaf_set_pair_pipeline's - a thread only when the second stage has one)
static void pf_mid_start(aaf_t *d, int cpu) {
    struct pf_pipe *pp = d->pp; if (!pp || cpu < -3) return;
    struct pf_mid *pm = calloc(1, sizeof *pm); if (!pm) return;
    pm->f2 = calloc(1, sizeof(pf_t)); int ok = pm->f2 != NULL;
    for (int i = 0; i < PF_NMK && ok; i++) { pm->mk[i] = aligned_alloc(64, (sizeof(pf_mpk_t) + 63) & ~(size_t)63); ok = pm->mk[i] != NULL; }
    if (!ok) { for (int i = 0; i < PF_NMK; i++) free(pm->mk[i]); free(pm->f2); free(pm); return; }
    pf_t *f2 = pm->f2; f2->ti = f2->tib; f2->alt = 2; f2->P = f2->Pb; f2->so = f2->sob;
    pm->cpu = cpu; pm->threaded = pp->threaded && cpu >= -1; pm->run = 1; pm->head = pm->tail = pp->head;
    pp->bd2 = 0;                                                 // (B's delay on the middle stage: AA_PAIR_BD2 not with it)
    pp->pm = pm;
    if (pm->threaded) {
        pthread_mutex_init(&pm->mu, NULL); pthread_cond_init(&pm->cv_in, NULL); pthread_cond_init(&pm->cv_out, NULL);
        if (pf_work_reserve(1) || aaf_work_reserve(1) || pthread_create(&pm->th, NULL, pf_mid_main, d)) { pthread_mutex_destroy(&pm->mu); pthread_cond_destroy(&pm->cv_in); pthread_cond_destroy(&pm->cv_out); pm->threaded = 0; }   // (no thread: in turn)
    }
}
void aaf_set_pair_mid(aaf_t *d, int cpu) { d->pm_set = cpu >= -3; d->pm_cpu = cpu; }
void aaf_set_frame_time(aaf_t *d, double t_rd_us) { d->pf_trd = t_rd_us; }
// (each pair's two samples swapped: chain B's first - the envelope figures of chain B, pf_unit)
static void pf_swap_pairs(const int8_t *z, int8_t *o, int n4) {
    int i = 0;
#if defined(AAF_NEON)
    for (; i + 16 <= n4; i += 16) vst1q_s8(o + i, vreinterpretq_s8_u16(vrev32q_u16(vreinterpretq_u16_s8(vld1q_s8(z + i)))));
#endif
    for (; i < n4; i += 4) { o[i] = z[i + 2]; o[i + 1] = z[i + 3]; o[i + 2] = z[i]; o[i + 3] = z[i + 1]; }
}
static void pf_unit(aaf_t *d, pf_t *f, const uint8_t *s, int64_t pos, int gapped) {
    double tp = d->prof ? now_ns() : 0;
    // (piped: the default rate's units with nothing carried - the steps here, the slots on the second stage; anything
    // else waits for the second stage to finish and goes on here as before)
    const int piped = d->pp && f->beat && f->alt == 2 && !f->lock && f->nh == 0;
    const int mid = piped && d->pp->pm;                          // (the steps on the middle stage: here the fusion, the phases, the grid's fit)
    pf_pkt_t *pk = NULL; pf_mpk_t *mk = NULL;
    if (piped) {
        if (!f->pp_own) { pf_slotstate(d->pp->fb, f); if (d->pp->bd2) pf_bkstate(d->pp->fb, f); pf_wswap(f, d->pp->fb); f->pp_own = 1; }
        if (mid) {
            if (!f->pm_own) { pf_midstate(d->pp->pm->f2, f); d->pp->pm->f2->stale = 0; f->pm_own = 1; }
            mk = pf_mid_slot(d, f); pk = d->pp->pk[mk->idx % PF_NPK];   // (the second stage's packet: the envelope's samples written here)
        } else {
            if (!d->pp->lag) { f->sn_lk = d->locked; f->T1c = d->T1; memcpy(f->sn_iq, d->iq, sizeof f->sn_iq); f->sn_rip = PF_RIP(d); pf_lcs_take(d, &f->sn_lc); }   // (in turn, unlagged: as serially - the tests' check of the split)
            pk = pf_pipe_slot(d, f);
        }
    } else { if (d->pp) pf_pipe_sync(d); f->T1c = d->T1; f->sn_lk = d->locked; memcpy(f->sn_iq, d->iq, sizeof f->sn_iq); f->sn_rip = PF_RIP(d); pf_lcs_take(d, &f->sn_lc); }
    f->lv_n = 0; f->kr_hi = 0;                                   // (the places all in the table until pf_alt_turn says otherwise; no known run of steps)
    f->wbud = PF_WBUD; f->wu++;                                  // (a new weight table: this many of its bins in this unit)
    f->neon_ok = !d->ref;
    PM(12); pf_fuse_unit(d, f, s);   // (PM: the bench's stages - 12 fusion, 13 phases and places, 14 steps and turns, 15 slots, 7 groups; the default rate's own: 20 unwrap, 21 the check, 22 fill, 23 native samples, 24 phase fit, 25 refit)
    if (d->prof) { const double tn = now_ns(); d->st.pf_ns_fuse += tn - tp; tp = tn; }
    // (alternating: the envelope figures - dc_take's windows take every second read: the pairs' first sample, chain A's -
    // are those of chain B where a unit is of chain B alone: its pairs go to dc_take swapped (B first; the zero's sums
    // the same). Before, they were chain A's for every unit: A faded with B strong (B alone in the units), the decoder
    // took the picture for one at A's C/N (7 against 16 dB) - the weak-signal stages, the vertical sync by its broad
    // pulses and weak_now's level and tracker rules on a strong picture: the whole picture 2 - 3 rows off and, on a
    // bright one, broken (the unit's 86 - 89 % of frames with A faded; explore/fusefault, 2026-12-20). B faded: A
    // measured, no fault. Units of both chains keep chain A's figures, as before (realcheck: every score the same on
    // the 38 real recordings; the stronger chain's or the weaker one's were tried - within tolerance, open). B's I / Q
    // balance is not learned into A's (d->env_sw). AAF_PFENV=0: chain A's always, as before)
    // (AAF_PFENV 2, the default since weakstage: each chain's figures from its own samples, no swap - pf_env_take, pf_rate)
    const int erm = pf_erm(f), sw = d->pf_envm == 1 && f->alt && !f->kind && pf_one_chain(f) && f->cmode[0] == 2;
    int8_t *const ZE = pf_work_p->ze;
    const int8_t *ez = f->z;
    if (sw) { int8_t *o = piped ? pk->z : ZE; pf_swap_pairs(f->z, o, 4 * f->N); ez = o; }
    if (piped) { pk->nzb = 4 * f->N; pk->esw = sw; pk->erm = erm; if (!sw) memcpy(pk->z, f->z, (size_t)pk->nzb); }   // (the envelope's samples: the second stage's)
    else {   // the envelope figures (C/N, the weak-signal stages, the colour gate) as for a mode 59 unit, on the combined samples
        const int N = f->alt ? 2 * f->N : f->nz; int i = 0;   // (alternating: both chains' samples as they come)
        while (i < N) {
            const int m = N - i < U - f->nenv ? N - i : U - f->nenv;
            memcpy(f->env + 2 * f->nenv, ez + 2 * i, (size_t)(2 * m)); f->nenv += m; i += m; f->esw |= sw; f->erm = erm;
            if (f->nenv == U) { pf_env_take(d, f->env, f->erm, f->esw); f->nenv = 0; f->esw = 0; }
        }
        pf_rate_ch(d, erm);
    }
    // samples: what was carried, then this unit's; a gap of more than 64 native samples starts the slots afresh
    // (alt 2: the radio's units come with a gap between them, about 1000 cycles: the samples carried are finished,
    // the slots in the gap filled with the last one's value, and the unit's steps start afresh - the slots' count
    // and everything after them go on)
    if (piped) { }                                               // (nothing carried; the gap's count: the second stage)
    else if (f->nh > 0) {
        const int64_t gp = pos - f->sp[f->nh - 1];
        if (f->alt == 2 && d->dm_init) {
            const int nh = f->nh;
            pf_nats(f, nh, 0);
            if (nh >= 4) { pf_unwrap(f, nh, nh - 3, nh - 1); pf_slots(d, f, nh, nh - 2); }
            f->nh = 0; f->pend_fill = 1;
        } else if (gapped || gp > 125 * PF_KMAX - 125 || gp < 100) { f->nh = 0; d->dm_init = 0; d->st.pf_gaps++; }
    } else if (d->dm_init && !f->pend_fill) { d->dm_init = 0; d->st.pf_gaps++; }   // (nothing carried, no gap to fill: the slots' count is not this unit's)
    if (f->alt) {                                               // (the phases of all the samples, then B's turn off and the chains left out)
        PM(13); pf_phases(d, f, f->z, 2 * f->N, f->P + f->nh);
        PM(18); pf_alt_turn(f, f->P + f->nh);                  // (PM 18: B's turn, the places, the grid's phase, the weak-signal figures; 19 the gap fill)
    }
    const int N = f->nz;
    const int nh = f->nh, nw = nh + N;
    f->sov = !nh && (f->lock || f->alt == 1); f->pos0 = pos;      // (on the read grid with nothing carried: the places stay pos + so, 32-bit; the last few written out for the carry)
    // (the default rate with nothing carried: the places stay pos + so too - bfast; the unit's own shifts kept aside)
    f->bfast = f->beat && f->alt == 2 && !f->lock && !nh; f->bpos = pos; f->bdl = 0; f->bj2 = 0; f->bi2 = 1 << 30; f->fa = NULL;
    if (!f->sov && !f->bfast) {   int i = 0;
#if defined(AAF_NEON)
        const int64x2_t pv = vdupq_n_s64(pos);
        for (; i + 4 <= N; i += 4) { const int32x4_t s = vld1q_s32(f->so + i); vst1q_s64(f->sp + nh + i, vaddw_s32(pv, vget_low_s32(s))); vst1q_s64(f->sp + nh + i + 2, vaddw_high_s32(pv, s)); }
#endif
        for (; i < N; i++) f->sp[nh + i] = pos + f->so[i];
    }
    if (!f->alt) pf_phases(d, f, f->z, N, f->P + nh);   // (N: a multiple of 16, as the phase kernel takes them)
    // the grid's phase: at the start, again when a lock comes after a time without one; while locked, the two
    // phases on either side are compared every 16 units and taken when they fit better by far, three times running
    PM(24); if (f->alt == 1 || f->lock) f->phi = 0;
    else if (f->alt == 2) {                                     // (once the phase in the cycle on a whole unit; every unit its whole cycles off)
        if (!f->phi_ok) {
            int cand[125]; for (int i = 0; i < 125; i++) cand[i] = i;
            if (f->beat) { const int na = pf_a_only(f, nh, 0, N, PF_W, 0); f->phr = pf_phase_fit2(d, f, PF_SPA, PF_PA, na, cand, 125); }
            else f->phr = pf_phase_fit2(d, f, f->sp, f->P, N, cand, 125);
            f->phi_ok = 1; f->ec = 0; d->st.pf_acq++;
        }
        const int e0 = (int)lrint(f->ec); int cand[17]; for (int i = 0; i < 17; i++) cand[i] = f->phr + 7 * (e0 + i - 8);
        // (the default rate: on the unit's samples 256 .. 767 - the box's reads came on another grid for some 100 reads
        // at a unit's start, 2026-12-16)
        // (the default rate: chain A's reads in samples 256 .. 1279, some 512 - before the USB window)
        const int fo = f->beat && N >= 1024 ? 256 : 0, na = f->beat ? pf_a_only(f, nh, fo, fo + 2 * PF_FITN < N ? fo + 2 * PF_FITN : N, PF_W, 0) : 0;
        const int b = f->beat ? pf_phase_fit2(d, f, PF_SPA, PF_PA, na, cand, 17) : pf_phase_fit2(d, f, f->sp, f->P, N < 512 ? N : 512, cand, 17);
        f->phi = ((cand[b] % 125) + 125) % 125;
        f->ec += 0.0625 * ((e0 + b - 8) - f->ec);
        if (f->beat) {                                           // (the unit onto the one grid: its stamps' error off its places)
            const int phs = f->phr + (int)lrint(7 * f->ec), dl = cand[b] - phs;
            if (f->bfast) f->bdl = dl; else for (int i = nh; i < nh + N; i++) f->sp[i] += dl;
            f->phi = ((phs % 125) + 125) % 125; d->st.pf_beat_dl = dl;
            if (na > 0 && na == PF_HN) PF_SPA[0] += dl;             // (an easy fit's: pf_beat_phase reads only the first place)
            else for (int i = 0; i < na; i++) PF_SPA[i] += dl;
            pf_beat_phase(d, f, PF_SPA, na);                     // (the costs of the fit just made)
            // (a unit read in two parts - the radio's USB window, image 525537a6: the reads after it later by the time
            // the header gives; to the cycle from the signal, the fit's 17 whole cycles on the second part's reads)
            if (f->bjump > 0 && f->bwin > 0) {
                const int32_t thr = 7 * f->bwin; int i2 = 0, hi = N; while (i2 < hi) { const int md = (i2 + hi) >> 1; if (f->so[md] < thr) i2 = md + 1; else hi = md; }   // (the places rise: the first at thr or after)
                if (i2 >= 64 && N - i2 >= 128) {
                    if (!f->bfast) for (int i = nh + i2; i < nh + N; i++) f->sp[i] += 7 * (int64_t)f->bjump;
                    int c2[17]; for (int i = 0; i < 17; i++) c2[i] = f->phi + 7 * (i - 8);
                    const int n2 = pf_a_only(f, nh, i2 + 16, N, PF_FITN, f->bdl + 7 * (int64_t)f->bjump);
                    int b2 = pf_phase_fit2(d, f, PF_SPA, PF_PA, n2, c2, 17);
                    // (the shift a native sample (18 cycles) off fits the samples' levels exactly as well - the steps are
                    // whole native samples - and the box's header gives a wait that far off at times: p13 units said 39 -
                    // 51 cycles where 28 was right, the fit took 46, the bursts after the window 0.09 turn off, burst noise
                    // 2.5 times its own. Where the shift has been steady (within 3 cycles on the mean; p13 1 - 2) and this one is that
                    // alias of it, the 17 cycles around the steady one are fitted too and taken unless they fit worse. A
                    // shift that wanders - the synthetic stream's 10 .. 40 cycles, 4.5 from the mean - leaves it alone:
                    // there the alias of the truth would lie near the mean)
                    int sh = f->bjump + b2 - 8;
                    const int rf = (f->j2ref + 8) >> 4;                  // (the steady shift, whole cycles)
                    if (f->j2n >= 16 && f->j2mad < 48 && abs(abs(16 * sh - f->j2ref) - 16 * 18) <= 16 * 4) {
                        const int64_t bc0 = PF_BC; int c3[17]; for (int i = 0; i < 17; i++) c3[i] = f->phi + 7 * (rf - f->bjump + i - 8);
                        const int b3 = pf_phase_fit2(d, f, PF_SPA, PF_PA, n2, c3, 17);
                        if (PF_BC <= bc0 && abs(b3 - 8) <= 3) { b2 = rf - f->bjump + b3; sh = f->bjump + b2 - 8; d->st.pf_beat_alias++; }
                    }
                    // (the steady shift from the shifts near it alone - the aliases left out; 16 far ones running: anew)
                    if (!f->j2n) { f->j2ref = 16 * sh; f->j2mad = 0; f->j2out = 0; f->j2n = 1; }
                    else if (abs(16 * sh - f->j2ref) < 16 * 9) { f->j2mad += (abs(16 * sh - f->j2ref) - f->j2mad) >> 3; f->j2ref += (16 * sh - f->j2ref) >> 3; f->j2out = 0; if (f->j2n < 1000) f->j2n++; }
                    else if (++f->j2out >= 16) f->j2n = 0;
                    if (f->bfast) { f->bi2 = i2; f->bj2 = 7 * (f->bjump + b2 - 8); }
                    else if (b2 != 8) for (int i = nh + i2; i < nh + N; i++) f->sp[i] += 7 * (b2 - 8);
                    d->st.pf_beat_split++; d->st.pf_beat_jump = f->bjump; d->st.pf_beat_e2 = b2 - 8;
                }
            }
        }
    }
    else if (!f->phi_ok || (f->stale && f->sn_lk && !d->fast)) {
        int cand[125]; for (int i = 0; i < 125; i++) cand[i] = i;
        f->phi = pf_phase_fit(d, f, nh, N, cand, 125, NULL); f->phi_ok = 1; f->stale = 0; d->st.pf_acq++; f->dr_n = 0; memset(f->dr_c, 0, sizeof f->dr_c);
    } else if (f->sn_lk && !(d->ucount & 15)) {
        const int cand[5] = {f->phi, (f->phi + 124) % 125, (f->phi + 1) % 125, (f->phi + 123) % 125, (f->phi + 2) % 125}; int64_t c[5];
        pf_phase_fit(d, f, nh, N, cand, 5, c);
        for (int i = 0; i < 5; i++) f->dr_c[i] += c[i];
        if (++f->dr_n == 4) {
            int bi = 0; for (int i = 1; i < 5; i++) if (f->dr_c[i] < f->dr_c[bi]) bi = i;
            if (bi && f->dr_c[bi] + 4 * 612 < f->dr_c[0]) f->phi = cand[bi > 2 ? (bi == 3 ? 1 : 2) : bi];   // (a bin at a time)
            f->dr_n = 0; memset(f->dr_c, 0, sizeof f->dr_c);
        }
    }
    PM(18); if (mid) { } else if (piped ? !f->sn_lk : !d->locked) f->stale = 1;   // (mid: the middle stage's)
    d->st.pf_phi = f->phi;
    const int nh2 = f->nh;                                     // (0 when the slots start afresh)
    if (nh2 != nh) { memmove(f->P, f->P + nh, sizeof(int16_t) * (size_t)N); memmove(f->sp, f->sp + nh, sizeof(int64_t) * (size_t)N); }
    const int nw2 = nh2 + N; (void)nw;
    if (nh2) f->uni = 0;                                         // (samples carried: their places are the unit before's)
    f->so_ok = !nh2 && (f->alt == 1 || f->lock);                 // (ti = pos + so: pf_nats copies sp)
    f->u125 = 0;
    if (mid) {                                                   // (the rest on the middle stage)
        pf_mid_push(d, f, mk);
        f->nh = 0;
        d->st.pf_wbins = f->nwb; d->st.pf_wunits = f->nwu; d->st.pf_beat_units++;
        d->ucount++; d->st.units++; d->st.pf_units++; d->st.pf_pairs += (uint64_t)f->N;
        return;
    }
    PM(23); pf_nats(f, f->alt == 2 && !f->lock && !f->beat ? (nw2 < 4 ? nw2 : 4) : nw2, !nh2);        // (alt 2: the rest with the slips, pf_track)
    if (piped) {                                                 // (the gap, the slots' count, the retune: the second stage's; the carrier's turn the steps take now)
        pk->t1 = PF_TI(f, 1); if (!d->pp->lag) f->T1c = d->T1w; pk->T1 = f->T1c;
        goto steps;
    }
    PM(19); if (f->pend_fill && d->dm_init) {                           // (alt 2: the slots of the gap)
        const int64_t nbn = PF_TI(f, 1) / 168 + 1, nf = nbn - f->nb + 1;
        if (nf >= 0 && nf <= 14000 && nh2 == 0) {   // (the gap between units, ~50 slots, or units dropped at the queue: up to 4 of 3360)
            { const int g = d->gf_k++ & 3; d->gf_lo[g] = d->fb_n0 + d->fb_n + f->nsl; d->gf_hi[g] = d->gf_lo[g] + nf; }   // (in the decoder's slots: no burst from them)
            // Locked: what the slots were 2 lines before (NTSC; 4 PAL: the subcarrier's phase the same), at the line's
            // exact length - a VCR's dropout compensation: the gap's 2 - 3 us of a line as the line before it but one;
            // else the last slot's value held
            // (the slot D back: i0 = at + floor(-D), the same fraction for every slot - Q16, the integers per slot: pf_gap_slots)
            pf_gap_slots(d, f, nf, d->locked && d->L > 0 ? (d->pal ? 4 : 2) * d->L : 0);
            f->nb = nbn; f->jb = 0; f->e_ok = 0; d->st.pf_fills++;
            if (f->nsl > 1024) pf_groups(d, f);                  // (units dropped at the queue: the fill handed on, the unit's own slots to have room)
        } else { d->dm_init = 0; d->st.pf_gaps++; }
    }
    f->pend_fill = 0; PM(18);
    if (!d->dm_init) {                                           // the slots' count starts at the boundary after the second sample
        if (d->T1w != d->T1) { d->T1 = d->T1w; t1_tables(d); }
        const int64_t i1 = PF_TI(f, 1);
        f->nb = i1 / 168 + 1; f->jb = 0; f->e_ok = 0; f->nsl = 0; f->rn0 = f->rn;
        d->fb_n = 0; d->fb_n0 = f->nb; d->slip = 0; d->sph = 0; d->aph = 0; d->au_have = 0;
        memset(d->sl, 0, sizeof d->sl); memset(d->e8c, 0, sizeof d->e8c); memset(d->hrow, 0, sizeof d->hrow); memset(d->uh, 0, sizeof d->uh); memset(d->vh, 0, sizeof d->vh);
        d->dm_init = 1; d->locked = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->trk_at = 0;
    } else if (d->T1w != d->T1) {
        const int old = d->foffi; retune(d);
        const int16_t dl = (int16_t)(d->foffi - old); for (int i = 0; i < f->nsl; i++) f->sl[i] = (int16_t)(f->sl[i] + dl);
    }
    d->iset = d->imode ? 1 + (d->pal != 0) : 0;
    wk_eval(d);
    f->T1c = d->T1;
    steps:;
    // the steps (those carried are taken again: the same values, their neighbours after them are here now), the
    // final turns up to the step whose fourth neighbour is in, the slots up to the boundary that needs it
    const int j0 = nh2 ? 2 : 0;                                  // (the first two carried keep their turns: their neighbours before are gone)
    PM(14); if (f->alt == 2 && !f->lock && !f->beat) pf_track(d, f, nw2); else pf_steps(d, f, nw2, j0);
    d->st.pf_nsteps += (uint64_t)(nw2 - 1 - j0); d->st.pf_vunwrap = f->vunw;
    if (f->beat) {
        // (the default rate) every step's turn now, the unit checked for late reads, the steps spread on the native
        // samples, the slots to the unit's last sample: nothing carried (the gap after the unit is filled as before)
        PM(20); pf_unwrap(f, nw2, j0, nw2 - 1);
        PM(21); int nbk; if (pf_beat_check(d, f, nw2, &nbk)) {
            PM(25);
            if (f->bfast && pf_beat_refit_fast(d, f, nw2, nbk)) goto refit_done;
            if (f->bfast) {                                      // (the places written out for it, and ti: as without bfast)
                for (int i = 0; i < nw2; i++) f->sp[i] = f->bpos + f->so[i] + f->bdl + (i >= f->bi2 ? f->bj2 : 0);
                f->bfast = 0; { const int bn = f->bq_n, bb = f->bq_bad; pf_nats(f, nw2, 0); f->bq_n = bn; f->bq_bad = bb; }
            }
            pf_beat_refit(d, f, nw2, nbk);
            refit_done: PM(21);
        }
        const int bd = d->pf_bd && !f->kind && !f->gov, bd2 = piped && d->pp->bd2;   // (bd2: on the second stage - the same K, the same steps)
        if (bd && !bd2) pf_bdelay(d, f, nw2, !(d->st.pf_units & 15), pf_bd_gate(f), NULL, NULL);
        pf_line_anchor(d, f, nw2);                               // (the unit's place against the line clock: whole native samples)
        pf_colour_anchor(d, f, nw2);                             // (... and against its class's bursts)
        pf_comb(d, f, nw2);                                      // (the chains combined per sample: pf_comb)
        f->lp = d->pf_lp;
        if (piped) {                                             // (the rest on the second stage)
            pk->bd = bd && bd2 ? d->pp->bd2 : 0;
            if (pk->bd == 2) {                                   // (split: the sums and the chains here, where the places are)
                pf_bdp_t p = {0, 0, 0}; if (nw2 >= 8) pf_bd_sums(f, nw2, &p);
                pk->bd_ok = p.ok; pk->bd_F0 = p.F0; pk->bd_q = p.q;
                if (p.ok) { pf_bd_cb(f, nw2); memcpy(pk->cb, PF_CB, (size_t)nw2); }
                pk->bd_meas = !(d->st.pf_units & 15); pk->bd_gate = pf_bd_gate(f); pk->bk_gen = f->bk_gen;
            } else if (pk->bd) {                                            // (B's delay there: what it reads of this stage's)
                pk->bd_meas = !(d->st.pf_units & 15); pk->bd_gate = pf_bd_gate(f); pk->bk_gen = f->bk_gen;
                pk->sr_lo = f->sr_lo; pk->sr_hi = f->sr_hi; pk->sr_b = f->sr_b; pk->sr_h = f->sr_h;
                int a = 0, b = 0; pf_bd_reg(f, nw2, &a, &b);
                memcpy(pk->so, f->so, sizeof(int32_t) * (size_t)a); memcpy(pk->so + b, f->so + b, sizeof(int32_t) * (size_t)(nw2 - b));
            }
            pk->twin = f->bfast && f->bi2 < nw2 ? PF_TI(f, 0) + (f->so[f->bi2] - f->so[0]) + f->bj2 : -1;   // (the window's first read, bins: pf_win_gate - bfast: the places pos + so, the second part bj2 on)
            pk->la_sh = f->la_sh; pk->ca_cls = f->ca_cls; pk->cmbq = f->cmbq; pk->nw2 = nw2; pk->N = N; pk->lp = f->lp; pk->uni = f->uni; pk->bq_n = f->bq_n; pk->bq_bad = f->bq_bad; memcpy(pk->bqb, f->bqb, sizeof pk->bqb); pk->bqbn = f->bqbn; memcpy(pk->bqb3, f->bqb3, sizeof pk->bqb3); pk->bqb3n = f->bqb3n; pk->bq_bad3 = f->bq_bad3;
            pk->t0 = f->ti[0]; pk->ua = f->ua; pk->ub = f->ub; pk->anc_mc = f->pa_mc; pk->anc_m32 = f->pa_m32; pk->anc_bin = f->pa_bin;
            pk->m = 0; pk->fbk = 0; pk->t_rd = d->pf_trd;
            // (a unit the fill will not take: the slots on the reads' own places, as serially - the places are this stage's.
            // Before, the second stage started the slots afresh there: B1 3k serial != piped, a lock lost - not with B's
            // delay on the second stage, AA_PAIR_BD2, whose steps this stage does not have)
            if (!pk->bd && pf_fill_m(f, nw2, f->dq) < 0) { pf_fill_fallback(f, nw2); memcpy(pk->ti, f->ti, sizeof(int64_t) * (size_t)nw2); pk->fbk = 1; }
            memcpy(pk->A, f->A, sizeof(int16_t) * (size_t)nw2); memcpy(pk->dq, f->dq, sizeof(int16_t) * (size_t)nw2);
            pf_pipe_push(d, pk);
            f->nh = 0; f->u125 = 0;
            d->st.pf_wbins = f->nwb; d->st.pf_wunits = f->nwu; d->st.pf_beat_units++;
            d->ucount++; d->st.units++; d->st.pf_units++; d->st.pf_pairs += (uint64_t)f->N;
            return;
        }
        pf_win_gate(d, f, f->bfast && f->bi2 < nw2 ? PF_TI(f, 0) + (f->so[f->bi2] - f->so[0]) + f->bj2 : -1);
        pf_la_fix(d, f, f->ti[0], f->la_sh);
        pf_ca_unit(d, f, f->ca_cls, f->la_sh);
        PM(22); const int m = pf_fill(f, nw2, f->A, f->dq, PF_FA);
        pf_ca_type(d, f->cmbq, m, nw2);
        PM(15);
        if (m > 0) { f->u125 = 1; pf_slots(d, f, m, m - 2); }
        else {
            pf_fill_fallback(f, nw2);                            // (the places for the reads' own slots)
            pf_slots(d, f, nw2, nw2 - 2);
        }
        if (d->prof) { const double tn = now_ns(); d->st.pf_ns_dem += tn - tp; tp = tn; }
        pf_groups(d, f);
        f->nh = 0; f->pend_fill = 1; f->u125 = 0;
        if (d->au_qn) au_flush(d);
        d->st.amp_a += 0.05 * (sqrt((double)f->ua / N) - d->st.amp_a); d->st.amp_b += 0.05 * (sqrt((double)f->ub / N) - d->st.amp_b);
        d->st.pf_wbins = f->nwb; d->st.pf_wunits = f->nwu; d->st.pf_beat_units++;
        d->ucount++; d->st.units++; d->st.pf_units++; d->st.pf_pairs += (uint64_t)f->N;
        return;
    }
    const int jfin = nw2 - 4;                                    // steps 0 .. jfin final
    pf_unwrap(f, nw2, j0, jfin + 1);
    PM(15); pf_slots(d, f, nw2, jfin);
    if (d->prof) { const double tn = now_ns(); d->st.pf_ns_dem += tn - tp; tp = tn; }
    // the groups
    pf_groups(d, f);
    // carried: from two samples before the last boundary's sample on
    int h0 = f->jb - 2; if (h0 < 0) h0 = 0;
    int keep = nw2 - h0; if (keep > PF_HMAX) { h0 = nw2 - PF_HMAX; keep = PF_HMAX; }
    if (f->jb < h0 + 1) { d->dm_init = 0; keep = 0; }            // (should not happen: the slots start afresh)
    if (f->sov) { for (int i = h0; i < h0 + keep; i++) f->sp[i] = f->pos0 + f->so[i]; f->sov = 0; }   // (the carried ones' places written out)
    memmove(f->P, f->P + h0, sizeof(int16_t) * (size_t)keep); memmove(f->sp, f->sp + h0, sizeof(int64_t) * (size_t)keep);
    memmove(f->A, f->A + h0, sizeof(int16_t) * (size_t)keep); memmove(f->r0, f->r0 + h0, sizeof(int16_t) * (size_t)keep); memmove(f->dq, f->dq + h0, sizeof(int16_t) * (size_t)keep);   // (ti is made afresh with the next unit)
    f->jb -= h0; f->nh = keep;
    if (d->au_qn) au_flush(d);
    d->st.amp_a += 0.05 * (sqrt((double)f->ua / N) - d->st.amp_a); d->st.amp_b += 0.05 * (sqrt((double)f->ub / N) - d->st.amp_b);
    d->st.pf_wbins = f->nwb; d->st.pf_wunits = f->nwu;
    d->ucount++; d->st.units++; d->st.pf_units++; d->st.pf_pairs += (uint64_t)f->N;
}

static pf_t *pf_get(aaf_t *d) {
    if (d->pf) return d->pf;
    pf_t *f = calloc(1, sizeof *f); if (!f) return NULL;
    f->ti = f->tib; f->P = f->Pb; f->so = f->sob;
    pf_atab(f); if (!f->atab) { free(f); return NULL; }
    // (the shared tables made here, on the caller's thread, once: made at a first unit they raced another decoder's second
    // stage reading them - the pipeline's test failed now and then under load, 2026-12-16)
    static int tabs_pf; if (!tabs_pf) { for (int t = 1; t < 126 * PF_KMAX; t++) { PF_RQ[t] = (int32_t)((125 * 32768 + t / 2) / t); PF_SC[t] = (int32_t)lrint(t * 65536.0 / 125.0); }
        for (int r = 0; r < 125; r++) for (int k = 0; k < 8; k++) { const int rk = (r + 15 * k) % 125; PF_NT_DQ[r][k] = (int16_t)(125 * (1 + (rk >= 110))); PF_NT_Q[r][k] = (uint8_t)(rk / 5); }
        for (int r = 0; r < 125; r++) for (int k = 0; k < 8; k++) { const int rk = (r + 280 * k) % 125; PF_NT2_DQ[r][k] = (int16_t)(125 * ((rk + 280) / 125)); PF_NT2_B[r][k] = PF_NT2_DQ[r][k] != 250; }
        tabs_pf = 1; }
#if defined(AAF_NEON) && !defined(PF_NO_NEON_FILL)
    if (!pf_ft_ok) pf_ft_make();
    if (!pf_ft3_ok) pf_ft3_make();
#endif
    d->pf = f; pf_reset(d); gr_init(d);
    return f;
}
static void pf_geometry(pf_t *f, int G, int N) {
    f->G = G; f->N = N; f->nch = N / PF_CH;
    int bc = (int)lrint(8e-6 * 400e6 / G / PF_CH); if (bc < 2) bc = 2;
    f->bch = bc; f->alpha = exp(-(double)(bc * PF_CH * G) / 400e6 / PF_TAU);
}
// The radio's pair stream, 'AAP1' (mr2, bandwidth/lab2/tools/prana.py): one unit a frame - seq @4, pairs @8, unit
// @12, t0 @20 (the radio's cycle count, 32 bits, at the unit's start), flags @25 (4: an error frame; 64: the HW
// variant), format @27 (16: int8 I Q of A then B a pair; 12-bit packing not taken here), P x 256 @28 (cycles a pair),
// the rate word BB+0x20c @36, the e90 stamps (cycles / 4) of A @40 (16 bits) and B @44.
// The target (bench 2026-12-15): hclk 300, native rate 20.0 MS/s (rate word 0x30000000) locked to the reads: A and
// B alternate on a 20-cycle grid, every native sample read once, A on one parity, B on the other - each read its own
// native sample, B one sample (50 ns) after an A read (which one: the unit's own, pf_alt_place). The unit's first
// read from t0 and A's stamp, put on the 20-cycle grid of the units before (the stamps are off by up to 8 cycles).
// Any other rate word: the 22.4 MS/s stream read on the same grid (the night before's; kept): the native grid against
// the reads from the signal (pf_phase_fit2) and the reads' slips (pf_track).
void aaf_pair_prepare(aaf_t *d) {                              // (some 100 ms of the A55 at the first units else: a stall, frames dropped)
    pf_t *f = pf_get(d); if (!f) return;
    pf_work_get();
    static const int L[2] = {140, 280};
    f->wbud = 1 << 30;                                           // (whole, here)
    for (int set = 1; set <= 2; set++) for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) for (int c = 0; c < 2; c++) (void)pf_wget(f, set, L[a], L[b], L[c]);
    for (int set = 1; set <= 2; set++) (void)pf_wget(f, set, 125, 125, 125);   // (the default rate's steps spread on the native samples: pf_fill)
    f->wbud = 0;
    acq_cnt_prep();
}
int aaf_pair_unit(aaf_t *d, const uint8_t *pairs, int n, const aaf_pair_unit_t *u) { pf_thread();
    PM(0);
    if (u->flags & 4) return 0;                                 // (an error frame: no pairs)
    int G = (int)((u->p256 + 128) >> 8); if (G >= 38 && G <= 42) G = 40; else if (G >= 49 && G <= 55) G = 52;
    const int N = n, nat = (u->rate_word & 0x03ffffffu) == 0 ? (int)(u->rate_word >> 26) + 8 : 0, lock = nat > 0 && 2 * nat == G;
    if (G < 16 || G > 64 || (G & 1) || N < 2 * PF_CH || N > PF_MAXN || N % PF_CH) return -1;
    pf_t *f = pf_get(d); if (!f) return -1;
    if (!d->pf_live || (f->started && (G != f->G || N != f->N || f->alt != 2 || lock != f->lock || u->seq - f->seq - 1u > 2000u))) { pf_pipe_sync(d); aaf_restart(d); }
    d->pf_live = 1;
    if (!d->au_pairs) { d->au_pairs = 1; if (d->au_on) au_weights(d); }   // (the sound's weights for the uniform grid)
    if (!f->started || G != f->G || N != f->N || f->alt != 2 || lock != f->lock) { pf_geometry(f, G, N); f->alt = 2; f->lock = lock; f->tau7 = 7 * G / 2; f->bk = f->bk_n = f->bk_d = 0; f->bk_u = 0; f->bk_gen++; f->T0[0] = f->T1[0] = 0; f->ganc_ok = 0; f->j2n = f->j2mad = f->j2out = 0; }
    f->beat = !lock && G == 40;                                  // (the default rate word: pf_beat_*)
    // (the reads' wait at the USB window: the header's span less the reads' own time and PF_SPAN0; the second part's
    // grid from the signal follows 7 (span - N G - c) to 1.5 bins over 4903 units (r_s1a / r_s2a) for c 115 - 17.86 k:
    // 97 the one that puts it on the first part's time - p7/rec_fusedA (one chain on both channels, live): the
    // burst's phase 0.005 turn the same before and after the window with 97 .. 106, 0.1 turn apart with 115; 101 the
    // middle, the fit +-8 cycles round it)
    {   const int64_t jw = (int64_t)u->span - (int64_t)G * N - PF_SPAN0;
        f->bjump = u->win && jw > 0 && jw < 4000 ? (int)jw : 0; f->bwin = 16 * (int)u->win; }
    d->st.frames++; d->st.pf_on = 1; d->st.pf_g = G; d->st.pf_alt = lock ? 3 : 2;
    const int gap = f->started && u->seq != f->seq + 1u;
    if (!f->started) f->m64 = u->t0; else f->m64 += (uint32_t)(u->t0 - f->m32);
    f->m32 = u->t0;
    const int c = (int16_t)(uint16_t)(u->e90_a - (uint16_t)(u->t0 >> 2));   // (the stamp against t0: the same but for the radio's latency)
    if (!f->started) f->c0 = c;
    int64_t first = (int64_t)f->m64 + 4 * (int64_t)(int16_t)(c - f->c0);
    // (the default rate word: the unit's start from t0 - the radio's enable, its own cycle count, 2026-12-16: the first
    // read within an e90 tick of it, the e90 stamp some +-90 cycles off it; the grid's phase fit takes the rest)
    if (!lock && G == 40) first = (int64_t)f->m64;
    if (lock) {                                                 // (on the grid of the reads: every read a native sample)
        const int h = G / 2;
        if (!f->ganc_ok) { f->ganc = first; f->ganc_ok = 1; }
        const int64_t k = first - f->ganc; first = f->ganc + h * ((k >= 0 ? k + h / 2 : k - h / 2) / h);
    }
    if (d->pp) { f->pa_mc = f->m64; f->pa_m32 = u->t0; f->pa_bin = 7 * (int64_t)f->m64; }   // (piped: the second stage sets it with the unit)
    if (!d->pp || !(!lock && G == 40) || f->nh) { if (d->pp) pf_pipe_sync(d); d->anc_mc = f->m64; d->anc_m32 = u->t0; d->anc_bin = 7 * (int64_t)f->m64; d->anc_ok = 1; }
    f->started = 1;
    f->kind = u->kind & 3; if (f->kind == 3) f->kind = 0;
    f->so_m = u->order_conf == 2 && u->order >= 0 && u->order <= 2 ? u->order : -1;   // (the stamps' B place, where sure)
    f->useq = u->seq;
    pf_unit(d, f, pairs, 7 * first, gap);
    f->pos = 7 * first + 7 * (int64_t)G * N; f->seq = u->seq;
    return 0;
}
static int pf_frame_aap1(aaf_t *d, const uint8_t *p, size_t len) {
    aaf_pair_unit_t u; uint32_t k;
    memcpy(&u.seq, p + 4, 4); memcpy(&k, p + 8, 4); memcpy(&u.t0, p + 20, 4); memcpy(&u.p256, p + 28, 4); memcpy(&u.rate_word, p + 36, 4); memcpy(&u.e90_a, p + 40, 2); memcpy(&u.e90_b, p + 44, 4); u.flags = p[25]; u.kind = p[76] & 3; memcpy(&u.span, p + 32, 4); { uint32_t w; memcpy(&w, p + 72, 4); u.win = w >> 16 ? (uint16_t)(w & 0xffff) : 0; }   // (the split image's: its upper half set; an older image had a constant there, upper half 0)
    if (u.flags & 4) return 0;
    if (p[27] != 16 || k > PF_MAXN || len < 78 + (size_t)k * 4) return -1;
    // (a probe tail outside the payload - 76 bit 2, the end stamps after it 64 bit 3; policies auto / sel: its pairs and
    // their LLI fetch are in the unit's cycles @32 (S to E), not in its reads: taken off, else a quiet unit's USB window
    // wait (span - N G - PF_SPAN0) was the tail's time too long and the reads after the window placed that late - image
    // fb31be88's 32 pairs: 1318 cycles, no lock, 2026-12-17. The tail's pairs a multiple of 16 (fb31be88 32, f3c67b69 16:
    // p13/rec_s_auto's tail units P 40.398 against 40.062, 677 cycles), the nearest to what the span has over N G, so
    // the window's wait (27 .. 51 cycles) stays. Gapless images: the tail in the payload, 64 bit 3 clear, nothing here)
    if ((p[76] & 4) && (p[64] & 8)) {
        const uint32_t g0 = (u.p256 + 128) >> 8, g = g0 >= 38 && g0 <= 42 ? 40u : g0 >= 49 && g0 <= 55 ? 52u : g0;
        const int64_t ex = (int64_t)u.span - (int64_t)g * k - PF_SPAN0 - PF_TAILF, q = 16 * (int64_t)g;
        if (ex >= q / 2) u.span -= (uint32_t)((ex + q / 2) / q * q + PF_TAILF);
    }
    {   // (the order from the end stamps: A's @16, B's @60, e90 ticks, wrap 1703937; chain flags @64 - aa_fusion.c's rule,
        // there order_conf 2 right in 98 % of the CPU-armed units, fusion-radio BENCH.md)
        uint32_t ea, eb; memcpy(&ea, p + 16, 4); memcpy(&eb, p + 60, 4); const int chain = p[64]; enum { E90P = 1703937 };
        u.order = 0; u.order_conf = 0;
        if ((chain || ea || eb) && ea < E90P && eb < E90P && !(chain & 8)) {
            int dd = (int)eb - (int)ea; if (dd > E90P / 2) dd -= E90P; else if (dd < -E90P / 2) dd += E90P;
            const int o = dd >= 0 ? dd / 10 : -((-dd + 9) / 10), m = dd - 10 * o;
            u.order = o; u.order_conf = (chain & 1) && (o > 8 || o < -8) ? 0 : (chain & 1) || m == 0 || m == 9 ? 1 : 2;
        }
    }
    return aaf_pair_unit(d, p + 78, (int)k, &u);
}
// a pair frame: its two units in turn, each placed by its stamp (or after the one before, without one)
static int pf_frame(aaf_t *d, const uint8_t *p, size_t len) {
    uint32_t seq, k; memcpy(&seq, p + 4, 4); memcpy(&k, p + 8, 4);
    const int G = p[26], N = (int)(k / 2);
    const int alt = p[27] == PF_LEVEL + 1;                       // (level 9: A and B on alternate native samples)
    if (p[27] < PF_LEVEL || G < 16 || G > 64 || (alt && (G & 1)) || k & 1 || N < PF_CH || N > PF_MAXN || N % PF_CH || len < 78 + (size_t)k * 4) return -1;
    pf_t *f = pf_get(d); if (!f) return -1;
    if (!d->pf_live || (f->started && (G != f->G || N != f->N || alt != f->alt || seq - f->seq - 1u > 2000u))) { aaf_restart(d); }   // (a new stream, or mode 59 before it)
    d->pf_live = 1;
    if (!d->au_pairs) { d->au_pairs = 1; if (d->au_on) au_weights(d); }   // (the sound's weights for the uniform grid)
    if (!f->started || G != f->G || N != f->N || alt != f->alt) { pf_geometry(f, G, N); f->alt = alt; if (alt) f->T0[0] = f->T1[0] = 0; }
    d->st.pf_alt = alt;
    d->st.frames++; d->st.pf_on = 1; d->st.pf_g = G;
    uint32_t lost; memcpy(&lost, p + 28, 4); d->st.lost = lost;
    const int gap = f->started && seq != f->seq + 1u;
    for (int u = 0; u < 2; u++) {
        uint16_t r; uint32_t mc; int16_t ga, gb;
        memcpy(&r, p + (u ? 54 : 44), 2); memcpy(&mc, p + (u ? 50 : 46), 4); memcpy(&ga, p + 70 + 4 * u, 2); memcpy(&gb, p + 72 + 4 * u, 2);
        f->ga = pow(10.0, ga / 320.0); f->gb = pow(10.0, gb / 320.0);
        int64_t pos = f->pos; int gp = u == 0 && gap;
        if (r < N) {                                            // (the radio's count, made 64-bit; a pair's place is 7 bins a cycle)
            if (!f->started) f->m64 = mc; else f->m64 += (uint32_t)(mc - f->m32);
            f->m32 = mc;
            const int64_t at = 7 * (int64_t)f->m64 - 7 * (int64_t)G * r;
            if (f->started && !gp && (at < pos - 7 * G || at > pos + 7 * (int64_t)G * 64)) d->st.tl_slip++;   // (a stamp out of line: taken as it is)
            pos = at;
            d->anc_mc = f->m64; d->anc_m32 = mc; d->anc_bin = 7 * (int64_t)f->m64; d->anc_ok = 1;
        } else if (!f->started) { f->m64 = 0; pos = 7000; }
        else d->st.tl_nostamp++;
        f->started = 1;
        pf_unit(d, f, p + 78 + (size_t)(4 * N * u), pos, gp);
        f->pos = pos + 7 * (int64_t)G * N;
    }
    f->seq = seq;
    return 0;
}
