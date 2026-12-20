// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* Settings: descriptors (defaults, ranges, names) and the "key: value" settings file. */
#define _POSIX_C_SOURCE 200809L
#include "ui_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>

static const ui_choice_t c_offon[]     = { { 0, "OFF" }, { 1, "ON" } };
static const ui_choice_t c_search[]    = { { 0, "ALL 88" }, { 1, "COMMON 48" } };
static const ui_choice_t c_standard[]  = { { 0, "AUTO" }, { 1, "NTSC" }, { 2, "PAL" } };
static const ui_choice_t c_sharp[]     = { { 0, "OFF" }, { 1, "LOW" }, { 2, "MEDIUM" }, { 3, "HIGH" }, { 4, "PEAK 1" }, { 5, "PEAK 2" },
                                           { 6, "PEAK 3" }, { 7, "PEAK 4" } };
static const ui_choice_t c_aspect[]    = { { 0, "4:3" }, { 1, "16:9" }, { 2, "ZOOM" } };
static const ui_choice_t c_antenna[]   = { { 0, "AUTO" }, { 1, "A" }, { 2, "B" } };
static const ui_choice_t c_banner[]    = { { 0, "OFF" }, { 1, "BRIEF" }, { 2, "ALWAYS" } };
static const ui_choice_t c_readout[]   = { { 0, "BARS" }, { 1, "dB" }, { 2, "BARS + dB" } };
static const ui_choice_t c_nosig[]     = { { 0, "STATIC" }, { 1, "BLACK" }, { 2, "LAST PICTURE" } };
static const ui_choice_t c_display[]   = { { 0, "TEAR-FREE" }, { 2, "LOW DELAY" }, { 1, "LOWEST DELAY" } };
static const ui_choice_t c_quality[]   = { { 4, "4 Mbit/s" }, { 6, "6 Mbit/s" }, { 8, "8 Mbit/s" } };
static const ui_choice_t c_onloss[]    = { { 0, "KEEP" }, { 1, "PAUSE" } };
static const ui_choice_t c_startup[]   = { { 0, "ALWAYS HD" }, { 1, "REMEMBER" } };
static const ui_choice_t c_look[]      = { { 0, "FPVOS" } };
static const ui_choice_t c_side[]      = { { 0, "LEFT" }, { 1, "RIGHT" } };
static const ui_choice_t c_hilite[]    = { { 0, "CUT AT 100" }, { 1, "ROLL OFF" }, { 2, "STRONG" } };
static const ui_choice_t c_fields[]    = { { 2, "STEADY" }, { 0, "STEADY OSD" }, { 1, "STEADY PICTURE" } };
static const ui_choice_t c_slot[]      = { { 1, "1" }, { 2, "2" }, { 3, "3" } };
static const ui_choice_t c_divers[]    = { { 0, "FRAME" }, { 1, "LAST-LINE PROBE" }, { 2, "PER LINE" } };
static const ui_choice_t c_offauto[]   = { { 0, "OFF" }, { 1, "AUTO" } };
static const ui_choice_t c_hold[]      = { { 0, "OFF" }, { 250, "0.25 s" }, { 500, "0.5 s" }, { 1000, "1 s" } };
static const ui_choice_t c_rxlog[]     = { { 0, "OFF" }, { 1, "WITH DVR" }, { 2, "ALWAYS" } };
static const ui_choice_t c_narrow[]    = { { 0, "OFF" }, { 1, "AUTO" }, { 2, "ALWAYS" } };
static const ui_choice_t c_spath[]     = { { 0, "STANDARD" }, { 1, "DMA" } };
static const ui_choice_t c_dmadet[]    = { { 0, "STANDARD" }, { 1, "FINE" }, { 2, "CRISP" } };
static const ui_choice_t c_rsync[]     = { { 2, "AUTO" }, { 1, "ON" }, { 0, "OFF" } };
static const ui_choice_t c_audio[]     = { { 0, "OFF" }, { 1, "ON (6.5 MHz)" }, { 2, "ON (6.0 MHz)" } };
static const ui_choice_t c_fusion[]    = { { 0, "SELECT" }, { 1, "FUSION" } };

#define CH(arr) arr, (int)(sizeof arr / sizeof arr[0])
#define NUM(min, max) min, max, NULL, 0
#define STEP(n) .step = n
#define BIG(n) .big = n
#define DEC(n) .dec = n

/*  key                 name                def   range / choices         wrap auto unit    sign pic */
const ui_setdesc_t ui_setdesc[UI_SET_COUNT] = {
    [UI_SET_FREQ_MHZ]        = { "frequency_mhz",   "Frequency",       5740, NUM(UI_FREQ_MIN_MHZ, UI_FREQ_MAX_MHZ), 0, 0, " MHz", 0, 0 },
    [UI_SET_BAND]            = { "band",            "Band",            3,    NUM(0, UI_BANDS - 1), 0, 0, NULL, 0, 0 },
    [UI_SET_CHANNEL]         = { "channel",         "Channel",         0,    NUM(0, 7),            0, 0, NULL, 0, 0 },
    [UI_SET_FINE_TUNE]       = { "fine_tune",       "Fine tune",       UI_AUTO, NUM(-3, 3),        0, 1, " MHz", 1, 0 },
    [UI_SET_SEARCH_BANDS]    = { "search_bands",    "Search bands",    0, 0, 0, CH(c_search),   1, 0, NULL, 0, 0 },
    [UI_SET_STANDARD]        = { "standard",        "Standard",        0, 0, 0, CH(c_standard), 1, 0, NULL, 0, 0 },
    /* (the picture's adjustments have keys of their own per version: see set_load for what is taken over) */
    [UI_SET_BRIGHTNESS]      = { "brightness_levels", "Brightness",    0,    NUM(-100, 100),       0, 0, NULL, 1, 1, STEP(1), BIG(10) },
    [UI_SET_CONTRAST]        = { "contrast_pct",    "Contrast",        100,  NUM(0, 300),          0, 0, " %", 0, 1, STEP(5), BIG(25) },
    [UI_SET_SATURATION]      = { "saturation_pct",  "Saturation",      100,  NUM(0, 400),          0, 0, " %", 0, 1, STEP(5), BIG(25) },
    [UI_SET_HUE]             = { "hue_deg",         "Hue",             0,    NUM(-180, 180),       0, 0, "\xC2\xB0", 1, 1, STEP(1), BIG(15) },
    [UI_SET_SHARPNESS]       = { "sharpness",       "Sharpness",       2, 0, 0, CH(c_sharp),    1, 0, NULL, 0, 1 },
    [UI_SET_NOISE_REDUCTION] = { "noise_reduction", "Noise reduction", 1, 0, 0, CH(c_offon),    1, 0, NULL, 0, 1 },
    [UI_SET_COLOUR]          = { "colour",          "Colour",          1, 0, 0, CH(c_offon),    1, 0, NULL, 0, 1 },
    [UI_SET_ASPECT]          = { "aspect",          "Aspect",          0, 0, 0, CH(c_aspect),   1, 0, NULL, 0, 1 },
    [UI_SET_MIRROR]          = { "mirror",          "Mirror",          0, 0, 0, CH(c_offon),    1, 0, NULL, 0, 1 },
    [UI_SET_FLIP]            = { "flip",            "Flip",            0, 0, 0, CH(c_offon),    1, 0, NULL, 0, 1 },
    [UI_SET_NEGATIVE]        = { "negative",        "Negative",        0, 0, 0, CH(c_offon),    1, 0, NULL, 0, 1 },
    [UI_SET_ANTENNA]         = { "antenna",         "Antenna",         0, 0, 0, CH(c_antenna),  1, 0, NULL, 0, 0 },
    [UI_SET_GAIN]            = { "gain",            "Gain",            UI_AUTO, NUM(1, 10),        0, 1, NULL, 0, 0 },
    [UI_SET_BANNER]          = { "banner",          "Banner",          1, 0, 0, CH(c_banner),   1, 0, NULL, 0, 0 },
    [UI_SET_READOUT]         = { "signal_readout",  "Signal readout",  2, 0, 0, CH(c_readout),  1, 0, NULL, 0, 0 },
    [UI_SET_NO_SIGNAL]       = { "without_signal",  "Without signal",  0, 0, 0, CH(c_nosig),    1, 0, NULL, 0, 0 },
    [UI_SET_DISPLAY]         = { "display",         "Display",         0, 0, 0, CH(c_display),  1, 0, NULL, 0, 0 },
    [UI_SET_DVR_QUALITY]     = { "dvr_quality",     "Quality",         6, 0, 0, CH(c_quality),  1, 0, NULL, 0, 0 },
    [UI_SET_DVR_ON_LOSS]     = { "dvr_on_loss",     "When signal is lost", 0, 0, 0, CH(c_onloss), 1, 0, NULL, 0, 0 },
    [UI_SET_STARTUP]         = { "startup",         "Start-up",        0, 0, 0, CH(c_startup),  1, 0, NULL, 0, 0 },
    [UI_SET_LOOK]            = { "look",            "Look",            0, 0, 0, CH(c_look),     1, 0, NULL, 0, 0 },
    [UI_SET_MENU_SIDE]       = { "menu_side",       "Menu side",       0, 0, 0, CH(c_side),     1, 0, NULL, 0, 0 },
    [UI_SET_DEBUG_LOG]       = { "debug_log",       "Debug log",       0, 0, 0, CH(c_offon),    1, 0, NULL, 0, 0 },
    [UI_SET_REC_MARK]        = { "rec_mark",        "Recording mark",  1, 0, 0, CH(c_offon),    1, 0, NULL, 0, 0 },
    [UI_SET_OUT_W]           = { "out_w",           "Resolution",      0,    NUM(0, 16384),        0, 0, NULL, 0, 0 },
    [UI_SET_OUT_H]           = { "out_h",           "Resolution",      0,    NUM(0, 16384),        0, 0, NULL, 0, 0 },
    [UI_SET_OUT_MILLIHZ]     = { "out_millihz",     "Refresh rate",    0,    NUM(0, 1000000),      0, 0, NULL, 0, 0 },
    /* (Refresh Sync: ON since settings version 7; the row was hidden before, so a stored OFF was nobody's choice.
        AUTO since version 9 (0.1.0-beta7): on where the screen's EDID says it follows a changing frame length; a stored
        ON, the default before, becomes AUTO, a stored OFF stays) */
    [UI_SET_VSYNC_LOCK]      = { "vsync_lock",      "Refresh Sync",    2, 0, 0, CH(c_rsync),    1, 0, NULL, 0, 0 },
    [UI_SET_BLACK_LEVEL]     = { "black_level",     "Black level",     UI_AUTO, NUM(-50, 200),     0, 1, " IRE", 0, 1, STEP(5), BIG(25), DEC(1) },
    [UI_SET_GAMMA]           = { "gamma",           "Gamma",           100,  NUM(30, 300),         0, 0, NULL, 0, 1, STEP(5), BIG(25), DEC(2) },
    [UI_SET_HIGHLIGHTS]      = { "highlights",      "Highlights",      1, 0, 0, CH(c_hilite),   1, 0, NULL, 0, 1 },
    [UI_SET_PIC_SLOT]        = { "picture_slot",    "Preset slot",     1, 0, 0, CH(c_slot),     1, 0, NULL, 0, 0 },
    [UI_SET_DIVERSITY]       = { "diversity",       "Diversity",       2, 0, 0, CH(c_divers),   1, 0, NULL, 0, 0 },
    /* (Weak signal assist, Fade hold, Narrow filter: the owner's flown settings are the defaults since settings version 6) */
    [UI_SET_WEAK_ASSIST]     = { "weak_assist",     "Weak signal assist", 1, 0, 0, CH(c_offauto), 1, 0, NULL, 0, 0 },
    [UI_SET_FADE_HOLD]       = { "fade_hold_ms",    "Fade hold",       1000, 0, 0, CH(c_hold),  1, 0, NULL, 0, 0 },
    [UI_SET_RXLOG]           = { "reception_log",   "Reception log",   1, 0, 0, CH(c_rxlog),    1, 0, NULL, 0, 0 },
    [UI_SET_NARROW]          = { "narrow_filter",   "Narrow filter",   1, 0, 0, CH(c_narrow),   1, 0, NULL, 0, 0 },
    /* (Sample path: DMA, the default since settings version 8; STANDARD, the default before, was in every file) */
    [UI_SET_SAMPLE_PATH]     = { "sample_path",     "Sample path",     1, 0, 0, CH(c_spath),    1, 0, NULL, 0, 0 },
    [UI_SET_WHITE_LEVEL]     = { "white_level_ire", "White level",     100,  NUM(50, 150),         0, 0, " IRE", 0, 1, STEP(1), BIG(10) },
    [UI_SET_COLOUR_TEMP]     = { "colour_temp",     "Colour temp",     0,    NUM(-50, 50),         0, 0, NULL, 1, 1, STEP(1), BIG(10) },
    [UI_SET_TINT]            = { "tint",            "Tint",            0,    NUM(-50, 50),         0, 0, NULL, 1, 1, STEP(1), BIG(10) },
    /* (Level colour fix: ON since settings version 10 - the refitted model 2 of the fast decoder, fading out on a weak
        signal; a stored OFF of an older file was the default then and moves to ON) */
    [UI_SET_LEVEL_FIX]       = { "level_colour_fix", "Level colour fix", 1, 0, 0, CH(c_offon), 1, 0, NULL, 0, 1 },
    [UI_SET_FIELD_DISPLAY]   = { "field_display",   "Field display",   2, 0, 0, CH(c_fields),   1, 0, NULL, 0, 1 },
    /* (DMA detail: new in the development builds after 0.1.0-beta4; a file without it starts at STANDARD, as before) */
    [UI_SET_DMA_DETAIL]      = { "dma_detail",      "DMA detail",      0, 0, 0, CH(c_dmadet),   1, 0, NULL, 0, 1 },
    /* (Audio: new after 0.1.0-beta4; a file without it starts at OFF, as before) */
    [UI_SET_AUDIO]           = { "audio",           "Audio",           0, 0, 0, CH(c_audio),    1, 0, NULL, 0, 0 },
    /* (USB video: new after 0.1.0-beta5; a file without it starts at OFF) */
    [UI_SET_USB_VIDEO]       = { "usb_video",       "USB video",       0, 0, 0, CH(c_offon),    1, 0, NULL, 0, 0 },
    /* (Antennas: new after 0.1.0-beta9; a file without it starts at SELECT, as before. analogascention-ctl reads it to
        load the pair stream's radio image, by the same rule) */
    [UI_SET_FUSION]          = { "fusion",          "Antennas",        0, 0, 0, CH(c_fusion),   1, 0, NULL, 0, 0 },
    /* (Advanced settings: new after 0.1.0-beta9; a file without it starts at OFF, the everyday menu. No new settings
        version: every other value of an older file is read as before) */
    [UI_SET_ADVANCED]        = { "advanced_settings", "Advanced settings", 0, 0, 0, CH(c_offon), 1, 0, NULL, 0, 0 },
};

const char *ui_setting_key(int id)
{
    if (id < 0 || id >= UI_SET_COUNT) return NULL;
    return ui_setdesc[id].key;
}

static int choice_index(const ui_setdesc_t *d, int v)
{
    for (int i = 0; i < d->nchoices; i++)
        if (d->choices[i].value == v) return i;
    return -1;
}

int set_valid(int id, int v)
{
    const ui_setdesc_t *d = &ui_setdesc[id];
    if (d->choices) return choice_index(d, v) >= 0;
    if (d->has_auto && v == UI_AUTO) return 1;
    return v >= d->min && v <= d->max;
}

int set_step(int id, int v, int up) { return set_step_n(id, v, up, 0); }

int set_step_n(int id, int v, int up, int big)
{
    const ui_setdesc_t *d = &ui_setdesc[id];
    const int st = big && d->big > 0 ? d->big : d->step > 0 ? d->step : 1;
    if (d->choices) {                        /* list drawn top to bottom in order: UP = previous */
        int i = choice_index(d, v);
        if (i < 0) return d->def;
        i += up ? -1 : 1;
        if (i < 0) i = d->wrap ? d->nchoices - 1 : 0;
        if (i >= d->nchoices) i = d->wrap ? 0 : d->nchoices - 1;
        return d->choices[i].value;
    }
    /* numbers: the higher value is drawn above, AUTO sits below the minimum; a big step lands on a multiple of
       itself (from +7, RIGHT gives +10, not +17) */
    if (d->has_auto && v == UI_AUTO) return up ? d->min : UI_AUTO;
    if (st != (d->step > 0 ? d->step : 1)) {
        const int r = ((v % st) + st) % st;             /* (v's distance above the multiple below it) */
        if (up) v = v - r + st;
        else v = r ? v - r : v - st;
        if (v >= d->max) return d->max;
        if (v > d->min) return v;
        return up || !d->has_auto || v == d->min ? d->min : UI_AUTO;
    }
    if (up) return v + st < d->max ? v + st : d->max;
    if (v - st > d->min) return v - st;
    if (v > d->min) return d->min;
    return d->has_auto ? UI_AUTO : d->min;
}

void set_label(int id, int v, char *buf, int n)
{
    const ui_setdesc_t *d = &ui_setdesc[id];
    if (d->choices) {
        int i = choice_index(d, v);
        snprintf(buf, (size_t)n, "%s", i >= 0 ? d->choices[i].label : "?");
        return;
    }
    if (d->has_auto && v == UI_AUTO) {
        snprintf(buf, (size_t)n, "AUTO");
        return;
    }
    if (d->dec > 0) {                        /* tenths / hundredths: 75 -> "7.5", 100 -> "1.00" */
        const int sc = d->dec == 1 ? 10 : 100, a = v < 0 ? -v : v;
        snprintf(buf, (size_t)n, d->dec == 1 ? "%s%d.%01d%s" : "%s%d.%02d%s", v < 0 ? "-" : d->sign && v > 0 ? "+" : "", a / sc, a % sc, d->unit ? d->unit : "");
        return;
    }
    snprintf(buf, (size_t)n, (d->sign && v > 0) ? "+%d%s" : "%d%s", v, d->unit ? d->unit : "");
}

void set_defaults(int *val)
{
    for (int i = 0; i < UI_SET_COUNT; i++) val[i] = ui_setdesc[i].def;
}

/* The picture settings a preset slot holds */
const int ui_slot_ids[UI_SLOT_N] = { UI_SET_BRIGHTNESS, UI_SET_CONTRAST, UI_SET_SATURATION, UI_SET_HUE, UI_SET_GAMMA,
                                     UI_SET_BLACK_LEVEL, UI_SET_WHITE_LEVEL, UI_SET_HIGHLIGHTS, UI_SET_COLOUR_TEMP, UI_SET_TINT,
                                     UI_SET_LEVEL_FIX, UI_SET_SHARPNESS, UI_SET_NOISE_REDUCTION, UI_SET_COLOUR };

static int round_to(long v, int step) { return (int)(v >= 0 ? (v + step / 2) / step * step : -((-v + step / 2) / step * step)); }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

/* Version 3's Gamma (-5..+5, the exponent 2^(-g/10)) as this version's gamma in hundredths (2^(g/10), to steps of 5) */
static const int gamma_v3[11] = { 70, 75, 80, 85, 95, 100, 105, 115, 125, 130, 140 };

/* Unknown keys are skipped. What older files hold for the picture:
 * - version 0.1.0 (no "settings_version"): "brightness", "contrast", "saturation" (0..100, 50 = none) and "hue" set
 *   the display hardware's controls on top of a look tuned to one camera. Left out: the picture starts at the
 *   standard decode with no adjustments.
 * - version 2 (the first colour rework): "pic_brightness" -50..50 levels, "pic_contrast" and "pic_saturation" -50..50
 *   (gain 1 + c / 100, 1 + s / 50), "pic_hue"; "picture_mode" (gone). Taken over, converted and rounded to the steps
 *   of this version, unless the file has the new keys too.
 * - version 3 (0.1.0-beta3): the same keys with narrower ranges, taken over as they are, except "gamma" (-5..+5:
 *   converted, table above) and "black_level" (-1 was AUTO; 0 and 75 stay), in the slots too.
 * - version 4 (test build 0.1.0-beta4-test1): "field_display" 0 / 1 was the only choice there was (STEADY OSD the
 *   default, written to every file): left out, the Field display starts at STEADY (2), the new default.
 * - version 5 (test build 0.1.0-beta4-test2 and the development builds after it): "narrow_filter", "weak_assist" and
 *   "fade_hold_ms" at 0 (OFF, the default then, written to every file) move to the new defaults of version 6
 *   (0.1.0-beta4: AUTO, AUTO, 1 s, the settings the owner flew with, 2026-12-04); another choice is kept.
 *   "narrow_colour", "robust_levels", "click_repair" and "low_signal_sync" are no settings any more (always on).
 * - version 6 (0.1.0-beta4 and the development builds after it): "vsync_lock" 0 (Refresh Sync OFF, the default then,
 *   written to every file while the row was hidden from the menu) moves to the new default of version 7 (ON: the
 *   display held in step with the camera, 13 ms less delay); ON is kept.
 * - version 7 (the development builds up to the one that made DMA the default): "sample_path" 0 (STANDARD, the
 *   default then, written to every file) moves to the new default of version 8 (DMA: the DMA sample path with antenna
 *   diversity; the standard path stays the fallback and a choice); DMA is kept. analogascention-ctl and the
 *   application's start (app/main.c conf_sample_path) read the file by the same rule.
 * - version 8 (0.1.0-beta5, beta6): "vsync_lock" 1 (Refresh Sync ON, the default then, written to every file) moves to
 *   the new default of version 9 (AUTO: on where the screen's EDID says it takes a changing frame length; AR glasses
 *   went blank with it); OFF is kept.
 * - version 9 (0.1.0-beta7 .. beta9 and the development builds after it): "level_colour_fix" 0 (OFF, the default then,
 *   written to every file) moves to the new default of version 10 (ON: the fast decoder's level colour fix, model 2,
 *   which fades out on a weak signal); ON is kept. The classic decoder no longer takes the row (aa_engine.c
 *   aa_set_picture): its own NTSC table stays OFF as before unless ARDSP_CLUT=1.
 * Preset slots: "slotN_<key>" (N = 1..3) for each picture setting a slot holds, "slotN_used: 1". */
static int conv_v3(int id, long v)
{
    if (id == UI_SET_GAMMA) return v >= -5 && v <= 5 ? gamma_v3[v + 5] : ui_setdesc[id].def;
    if (id == UI_SET_BLACK_LEVEL) return v == -1 ? UI_AUTO : (int)v;
    return (int)v;
}

int set_load(const char *path, int *val, ui_slots_t *sl)
{
    if (!path) return -1;
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[256];
    int ver = 1;                             /* (0.1.0's files have no version line) */
    while (fgets(line, sizeof line, f)) if (!strncmp(line, "settings_version:", 17)) ver = atoi(line + 17);
    rewind(f);
    long v2[4] = { 0, 0, 0, 0 }; int have_v2[4] = { 0, 0, 0, 0 }, have_new[4] = { 0, 0, 0, 0 };
    static const char *const k2[4] = { "pic_brightness", "pic_contrast", "pic_saturation", "pic_hue" };
    static const int id4[4] = { UI_SET_BRIGHTNESS, UI_SET_CONTRAST, UI_SET_SATURATION, UI_SET_HUE };
    while (fgets(line, sizeof line, f)) {
        char *colon = strchr(line, ':');
        if (!colon) continue;
        *colon = 0;
        char *k = line;
        while (*k == ' ' || *k == '\t') k++;
        char *e = colon;
        while (e > k && (e[-1] == ' ' || e[-1] == '\t')) *--e = 0;
        char *end;
        long v = strtol(colon + 1, &end, 10);
        if (end == colon + 1) continue;
        for (int m = 0; m < 4; m++) if (!strcmp(k, k2[m])) { v2[m] = v; have_v2[m] = 1; }
        int *dst = val, slot = -1;
        if (!strncmp(k, "slot", 4) && k[4] >= '1' && k[4] <= '0' + UI_SLOTS && k[5] == '_') {
            slot = k[4] - '1'; k += 6;
            if (!strcmp(k, "used")) { if (sl) sl->used[slot] = v != 0; continue; }
            if (!sl) continue;
            dst = sl->val[slot];
        }
        for (int i = 0; i < UI_SET_COUNT; i++) {
            if (ui_setdesc[i].key && strcmp(ui_setdesc[i].key, k) == 0) {
                if (ver < 5 && i == UI_SET_FIELD_DISPLAY) break;
                if (ver < 6 && v == 0 && (i == UI_SET_NARROW || i == UI_SET_WEAK_ASSIST || i == UI_SET_FADE_HOLD)) break;
                if (ver < 7 && v == 0 && i == UI_SET_VSYNC_LOCK) break;
                if (ver < 8 && v == 0 && i == UI_SET_SAMPLE_PATH) break;
                if (ver < 9 && v == 1 && i == UI_SET_VSYNC_LOCK) v = 2;
                if (ver < 10 && v == 0 && i == UI_SET_LEVEL_FIX) break;
                if (ver < 4) v = conv_v3(i, v);
                if (set_valid(i, (int)v)) dst[i] = (int)v;
                if (slot < 0) for (int m = 0; m < 4; m++) if (i == id4[m]) have_new[m] = 1;
                break;
            }
        }
    }
    fclose(f);
    /* version 2's adjustments, converted */
    if (have_v2[0] && !have_new[0]) val[UI_SET_BRIGHTNESS] = clampi((int)v2[0], -100, 100);
    if (have_v2[1] && !have_new[1]) val[UI_SET_CONTRAST] = clampi(round_to(100 + v2[1], 5), 0, 300);
    if (have_v2[2] && !have_new[2]) val[UI_SET_SATURATION] = clampi(round_to(100 + 2 * v2[2], 5), 0, 400);
    if (have_v2[3] && !have_new[3]) val[UI_SET_HUE] = clampi((int)v2[3], -180, 180);
    return 0;
}

int set_save(const char *path, const int *val, const ui_slots_t *sl)
{
    if (!path) return -1;
    size_t n = strlen(path);
    char *tmp = malloc(n + 5);
    if (!tmp) return -1;
    memcpy(tmp, path, n);
    memcpy(tmp + n, ".tmp", 5);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        free(tmp);
        return -1;
    }
    FILE *f = fdopen(fd, "w");
    if (!f) {
        close(fd);
        free(tmp);
        return -1;
    }
    fprintf(f, "# AnalogAscention settings\nsettings_version: 10\n");
    for (int i = 0; i < UI_SET_COUNT; i++)
        if (ui_setdesc[i].key) fprintf(f, "%s: %d\n", ui_setdesc[i].key, val[i]);
    for (int n = 0; sl && n < UI_SLOTS; n++) {
        if (!sl->used[n]) continue;
        fprintf(f, "slot%d_used: 1\n", n + 1);
        for (int m = 0; m < UI_SLOT_N; m++)
            fprintf(f, "slot%d_%s: %d\n", n + 1, ui_setdesc[ui_slot_ids[m]].key, sl->val[n][ui_slot_ids[m]]);
    }
    int ok = fflush(f) == 0;
    ok = ok && fsync(fd) == 0;
    ok = (fclose(f) == 0) && ok;
    if (ok) ok = rename(tmp, path) == 0;
    if (ok) {
        /* make the rename itself durable (a power cut right after a change must not lose it):
         * fsync the directory that holds the file; errors are ignored */
        char *slash = strrchr(tmp, '/');
        if (slash == tmp) slash[1] = 0;
        else if (slash) *slash = 0;
        int dfd = open(slash ? tmp : ".", O_RDONLY | O_DIRECTORY);
        if (dfd >= 0) {
            (void)fsync(dfd);
            close(dfd);
        }
    }
    free(tmp);
    return ok ? 0 : -1;
}
