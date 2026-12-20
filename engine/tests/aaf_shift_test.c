// aaf_shift_test: the fast decoder told of an LO move (aaf_lo_shift; the receiver's carrier placement, AA_PLACE). The
// synthetic radio stream of aaf_test.c (colour bars, PAL and NTSC, no noise, no stretches), its carrier moved at once by
// a step (the LO's direct write lands in the vertical blanking, at field line 14.5) - the samples turned by the step's
// frequency from then on. Told at the field's start (as the receiver: the write waits for the field's line ~3, the
// decoder a little behind), told early (still in the field before's last rows: the move is taken at the NEXT field's
// line 15, not at once), told and the write lost (told back at once: nothing must move), and untold (the decoder before
// the placement study: its levels stood where they were and the field lost its sync pulses - kept as the reason).
// Checks: no lock lost, no re-levelling, the field's tracked tip moved by the step within 0.05 MHz, the picture's bars
// as before. make shifttest.
#define main aaf_test_main
#include "aaf_test.c"
#undef main

static double sh_mhz, sh_t = 1e30;
static volatile int tl_gen; static volatile double tl_sum;   // (tell 6: the receiver's way)         // the carrier sh_mhz higher from the native sample at sh_t (s) on
// frame() with the move: the reads' times as frame() lays them out (no stretches: p_jump = p_change = 0, every unit stamped)
static void frame_sh(gen_t *g, uint8_t *p) {
    const int64_t pos0 = g->started ? g->pos : 7 * 1000;
    frame(g, p);
    if (sh_mhz == 0) return;
    int64_t pos = pos0;
    for (int u = 0; u < 2; u++) {
        uint8_t *q = p + 78 + 2 * UR * u;
        for (int i = 0; i < UR; i++) {
            const int64_t at = pos + 168 * (int64_t)(i + i / 8); const double t = (double)(at / 125) / 22.4e6;
            if (t < sh_t) continue;
            const double a = 2 * M_PI * sh_mhz * 1e6 * (t - sh_t), c = cos(a), s = sin(a);
            const double I = (int8_t)q[2 * i], Q = (int8_t)q[2 * i + 1];
            const long li = lrint(I * c - Q * s), lq = lrint(I * s + Q * c);
            q[2 * i] = (uint8_t)(int8_t)(li < -128 ? -128 : li > 127 ? 127 : li); q[2 * i + 1] = (uint8_t)(int8_t)(lq < -128 ? -128 : lq > 127 ? 127 : lq);
        }
        pos += 168 * (int64_t)(UR - 1 + (UR - 1) / 8 + 4);
    }
}
static void feed(run_t *r) {
    uint8_t *b = fbuf[r->nf & 1]; r->c.fno = r->nf++; frame_sh(&r->g, b);
    const uint64_t m64 = aaf_mc64(r->d, r->g.end_mc); r->c.fend = m64 ? (double)m64 : 0;
    if (aaf_frame(r->d, b, FLEN)) { printf("    frame refused\n"); fails++; }
}
static double gen_t_now(const gen_t *g) { return (double)(g->pos / 125) / 22.4e6; }

// tell: 0 untold, 1 at the field's start, 2 early (lead_ms before the move), 3 told and the write lost (told back),
// 4 told and no move at all (the tell dropped after 700 lines), 5 told late (lead_ms after the move: negative lead),
// 6 at the field's start through the count and sum the decoder reads line by line (aaf_set_lo_tell, as the receiver)
static void case_shift(const char *name, int pal, double mhz, int tell, double lead_ms) {
    if (!begin(name)) return;
    run_t r; run_open(&r, pal);
    if (tell == 6) { tl_gen = 0; tl_sum = 0; aaf_set_lo_tell(r.d, &tl_gen, &tl_sum); }
    const double tl = run_until_locked(&r, 1.0);
    check(tl >= 0, "locked (%.2f s)", tl);
    run_for(&r, 0.6);
    aaf_stats_t s0; aaf_stats(r.d, &s0);
    const double H = line_len(pal), fr = (pal ? 625 : 525) * H;
    // the move at a first field's line 14.5, the first frame start 0.2 s on
    const double tf = (floor((gen_t_now(&r.g) + 0.2) / fr) + 1) * fr;
    sh_t = tf + 14.5 * H; sh_mhz = tell == 3 || tell == 4 ? 0 : mhz;
    const double t_tell = tell == 2 || tell == 5 ? sh_t - lead_ms * 1e-3 : sh_t - 0.6e-3;   // (the receiver's write: 700 us before it lands)
    int told = 0;
    while (gen_t_now(&r.g) < sh_t + 0.3) {
        if (!told && tell && gen_t_now(&r.g) >= t_tell) {
            told = 1;
            if (tell == 6) { tl_sum += mhz; __atomic_add_fetch(&tl_gen, 1, __ATOMIC_RELEASE); } else aaf_lo_shift(r.d, mhz, 15);
            if (tell == 3) aaf_lo_shift(r.d, -mhz, -1);                    // (the write failed: the receiver tells it back)
        }
        feed(&r);
    }
    aaf_stats_t s1; aaf_stats(r.d, &s1);
    r.c.keep = 1; while (gen_t_now(&r.g) < sh_t + 0.5) feed(&r);          // (the bars: from the step's carrier, frame_sh)
    const double want = s0.fs_tip_mean + (tell == 3 || tell == 4 ? 0 : mhz);
    printf("    tip %+.3f -> %+.3f MHz (want %+.3f), lock losses %llu, relevels %llu, told %llu\n", s0.fs_tip_mean, s1.fs_tip_mean, want,
           (unsigned long long)(s1.lock_losses - s0.lock_losses), (unsigned long long)(s1.relevel - s0.relevel), (unsigned long long)(s1.lo_shifts - s0.lo_shifts));
    if (tell) {
        check(s1.lock_losses == s0.lock_losses, "no lock lost (%llu)", (unsigned long long)(s1.lock_losses - s0.lock_losses));
        check(s1.relevel == s0.relevel, "no re-levelling (%llu)", (unsigned long long)(s1.relevel - s0.relevel));
        check(fabs(s1.fs_tip_mean - want) < 0.05, "tracked tip %+.3f MHz, want %+.3f", s1.fs_tip_mean, want);
        check_bars(&r.c, pal, 3, 3, 0.05, 6);
    } else {
        // (untold: the decoder finds the move by itself - a lock lost or the levels taken anew; the step itself must
        // end with the levels where the carrier is)
        check(fabs(s1.fs_tip_mean - want) < 0.05, "untold: the tracked tip at %+.3f MHz in the end, want %+.3f", s1.fs_tip_mean, want);
        // (a move within 0.3 of the sync's depth the levels follow line by line here - on the receiver 0.5 MHz moves of a
        // carrier near the windows' top lost the lock too; a larger one costs the lock)
        if (fabs(mhz) >= 1.0) check(s1.lock_losses > s0.lock_losses || s1.relevel > s0.relevel, "untold: the move cost a lock or a re-levelling (as on the receiver before)");
    }
    sh_mhz = 0; sh_t = 1e30;
    end(&r);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) { if (!strcmp(argv[i], "-v")) verbose = 1; else only = argv[i]; }
    use_ref = 1;
    case_shift("PAL +0.5 MHz, told", 1, 0.5, 1, 0);
    case_shift("PAL -0.5 MHz, told", 1, -0.5, 1, 0);
    case_shift("PAL +1.5 MHz (across the notch), told", 1, 1.5, 1, 0);
    case_shift("PAL -3.0 MHz, told", 1, -3.0, 1, 0);
    case_shift("PAL +1.5 MHz, told 3 ms early (the field before)", 1, 1.5, 2, 3.0);
    case_shift("PAL +1.5 MHz, told 12 ms early", 1, 1.5, 2, 12.0);
    case_shift("PAL +1.0 MHz, told and the write lost", 1, 1.0, 3, 0);
    case_shift("PAL +1.0 MHz, told and no move at all", 1, 1.0, 4, 0);
    case_shift("PAL +1.5 MHz, told 1.5 ms late (the move at line ~38)", 1, 1.5, 5, -1.5);
    case_shift("PAL -1.5 MHz, told through the count the decoder reads", 1, -1.5, 6, 0);
    case_shift("NTSC +1.5 MHz, told", 0, 1.5, 1, 0);
    case_shift("NTSC -1.0 MHz, told", 0, -1.0, 1, 0);
    case_shift("PAL +1.5 MHz, untold", 1, 1.5, 0, 0);
    case_shift("PAL -0.5 MHz, untold", 1, -0.5, 0, 0);
    printf("aaf_shift_test: %s (%d failed of %d)\n", fails ? "FAIL" : "ok", fails, cases);
    return fails != 0;
}
