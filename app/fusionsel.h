// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// SIGNAL > Antennas: SELECT (the standard decoder's antenna choice, today's path) or FUSION (the two-antenna pair
// stream: both antennas read and decoded together, engine/aa_fusion.h, with its own radio image). The radio image is
// loaded by the mode switch (packaging/fpvos/analogascention-ctl pick_image) from the settings file's "fusion", so a
// change of the row restarts the receiver as Sample path does (no reboot); the mode switch tells the receiver
// AA_FUSION_AVAIL (the pair image is installed: the row is shown) and AA_FUSION_LOADED (it loaded that image for this
// run). Where the pair stream does not run although its image was loaded, the receiver ends with exit 6 and the mode
// switch goes on with today's DMA image ("fusionoff") until the next stop or restart. Pure functions, tested on the PC
// (app/tests/fusionsel_test.c).
#ifndef FUSIONSEL_H
#define FUSIONSEL_H
#define FSEL_EXIT_NOFUSION 6
// the row shown: a build with the pair stream, the DMA path, and the pair image installed (AA_FUSION_AVAIL=1) or the
// pair stream running (a run started by hand with AA_FUSION_STREAM=1)
int fsel_can(int built, int dma_path, const char *avail_env, int running);
// a step of the row (menu: the value now, running: the pair stream in this run): 1 = restart the receiver
int fsel_restart(int menu, int running);
// after the engine's start: FSEL_EXIT_NOFUSION where the mode switch loaded the pair image (AA_FUSION_LOADED=1) but the
// pair stream does not run; else 0 (a run by hand, or SELECT)
int fsel_exit_code(const char *loaded_env, int running);
#endif
