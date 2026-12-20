// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. SIGNAL > Antennas (app/fusionsel.h): when the row shows, when a step restarts the receiver,
// and the exit that sends the mode switch back to today's path when the pair stream does not run.
#include "../fusionsel.h"
#include <stdio.h>
static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
int main(void) {
    /* the row */
    CHECK(fsel_can(1, 1, "1", 0), "built, DMA, the pair image there: shown");
    CHECK(!fsel_can(1, 1, "0", 0) && !fsel_can(1, 1, NULL, 0) && !fsel_can(1, 1, "", 0), "no pair image (or no word from the mode switch): hidden");
    CHECK(!fsel_can(1, 0, "1", 0), "the standard sample path: hidden");
    CHECK(!fsel_can(0, 1, "1", 1), "a build without the pair stream: hidden");
    CHECK(fsel_can(1, 1, NULL, 1), "the pair stream running (started by hand): shown");
    CHECK(!fsel_can(1, 1, "yes", 0), "AA_FUSION_AVAIL other than 1: hidden");
    /* a step */
    CHECK(fsel_restart(1, 0) && fsel_restart(0, 1), "SELECT <-> FUSION against the run: a restart");
    CHECK(!fsel_restart(1, 1) && !fsel_restart(0, 0), "the run as asked: no restart");
    CHECK(fsel_restart(1, 0), "FUSION asked after a fallback to today's path: a restart (tries the pair stream again)");
    /* the fallback */
    CHECK(fsel_exit_code("1", 0) == FSEL_EXIT_NOFUSION && FSEL_EXIT_NOFUSION == 6, "pair image loaded, the pair stream not running: exit 6");
    CHECK(fsel_exit_code("1", 1) == 0, "pair image loaded and running: 0");
    CHECK(fsel_exit_code("0", 0) == 0 && fsel_exit_code(NULL, 0) == 0 && fsel_exit_code("", 0) == 0, "SELECT, or a run by hand: 0");
    printf("fusionsel_test: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
