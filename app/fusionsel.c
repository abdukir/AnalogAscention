// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. SIGNAL > Antennas: see fusionsel.h.
#include "fusionsel.h"
#include <stdlib.h>
static int on(const char *e) { return e && *e && atoi(e) == 1; }
int fsel_can(int built, int dma_path, const char *avail_env, int running) { return built && dma_path && (on(avail_env) || running); }
int fsel_restart(int menu, int running) { return (menu != 0) != (running != 0); }
int fsel_exit_code(const char *loaded_env, int running) { return on(loaded_env) && !running ? FSEL_EXIT_NOFUSION : 0; }
