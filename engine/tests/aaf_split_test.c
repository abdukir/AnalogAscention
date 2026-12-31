// SPDX-License-Identifier: GPL-3.0-or-later
// aaf_split_test: the fast decoder on two threads (aaf_set_split, engine/aaf_split.inc: the receivers with two slow cores)
// and the stream of a radio on SDIO that sends both units of a frame in one transfer (header byte 25 bit 7). The synthetic
// stream of aaf_test.c, colour bars, clean and at 14 dB C/N, with the radio's stretches. Checks: the two stages on two
// threads give the fields of the two stages in turn on one, byte for byte; no lock lost; the bars as the decoder on one
// thread has to show them. make splittest.
#define main aaf_test_main
#include "aaf_test.c"
#undef main

typedef struct { uint32_t sum; uint64_t fields, lost; } res_t;
// cpu: -3 one thread, one stage; -2 both stages in turn; -1 on two threads
static res_t go(int pal, int one, double cn, int packs, int cpu, int bars) {
    run_t r; run_open(&r, pal); r.g.one = one; r.g.cn_db = cn; r.g.p_jump = 0.05;
    if (cpu > -3) check(aaf_set_split(r.d, packs, cpu, NULL) == 0, "split, %d units a hand-over", packs);
    run_for(&r, 0.4); aaf_split_sync(r.d); cap_reset(&r.c); run_for(&r, 0.2); aaf_split_sync(r.d);
    aaf_stats_t s; aaf_stats(r.d, &s); const res_t o = {r.c.sum, s.fields, s.lock_losses};
    check(s.locked && s.vlock && s.pal == pal, "locked, %s", s.pal ? "PAL" : "NTSC");
    if (bars) check_bars(&r.c, pal, 1.0, 1.5, 0.04, 0.5);
    aaf_free(r.d); r.d = NULL; free(r.c.au);
    return o;
}
static void case_split(const char *name, int pal, int one, double cn, int packs) {
    if (!begin(name)) return;
    const int bars = cn >= 99;
    const res_t a = go(pal, one, cn, packs, -3, bars), b = go(pal, one, cn, packs, -2, bars), c = go(pal, one, cn, packs, -1, 0);
    check(b.sum == c.sum && b.fields == c.fields, "two threads: %08x, %llu fields; in turn: %08x, %llu", c.sum, (unsigned long long)c.fields, b.sum, (unsigned long long)b.fields);
    check(b.fields + 1 >= a.fields && b.fields <= a.fields + 1, "one stage: %llu fields", (unsigned long long)a.fields);
    check(!a.lost && !b.lost && !c.lost, "no lock lost (%llu, %llu, %llu)", (unsigned long long)a.lost, (unsigned long long)b.lost, (unsigned long long)c.lost);
    if (cur_bad) fails++;
}
int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "-v")) verbose = 1; else only = argv[i];
    use_ref = 0;
    case_split("ntsc, 8 units a hand-over", 0, 0, 99, 8);
    case_split("pal, 4 units a hand-over", 1, 0, 99, 4);
    case_split("ntsc, C/N 14", 0, 0, 14, 8);
    case_split("both units in one transfer, ntsc", 0, 1, 99, 8);
    case_split("both units in one transfer, pal", 1, 1, 99, 8);
    case_split("both units in one transfer, pal, C/N 14", 1, 1, 14, 8);
    printf("aaf_split_test: %s (%d failed of %d)\n", fails ? "FAILED" : "ok", fails, cases);
    return fails ? 1 : 0;
}
